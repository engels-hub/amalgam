//! The tool of a rib or web (module docs of [`super`]): chains of the picked curves, their walls
//! with the free ends extended, a long sweep of the walls split by the bodies, and the pieces
//! that hold the curves.

use amg_brep::geom::{ProfileEdge2, Tag, ThinProfile};
use amg_brep::{
    BoolOpts, BrepKernel, Classification, OpResult, PrismExtent, PrismOpts, Relation, Shape,
    SubKind, SubShape,
};
use amg_core::{Aabb3, Plane, Point2, Point3, Transform, Vec2, Vec3};
use amg_doc::naming::{NameSource, OperandNaming, Role, TopoKind};
use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    BodyGeom, BodyId, BodyNaming, EntityRef, Expr, FeatureError, FeatureOutput, RecomputeCtx,
    SketchId,
};
use amg_sketch::{Curve2, EntityId, EntityKind, Sketch};

use super::{RibDepth, RibMode, invalid};
use crate::solid::common::{
    BodyOp, OpTarget, ToolBody, finish_naming, input_solid, op_kernel, with_job,
};
use crate::solid::error::kerr;
use crate::solid::extent::ThinSide;
use crate::solid::extrude::sides::{corners, name_sweep};
use crate::solid::extrude::{compound_of, fuse_group};
use crate::solid::profile::{ProfileFace, ProfileSource, Wall, WallBoundary, WallEdge, to_curve2d};

/// Curve end points closer than this are joined, mm (as SOL-18).
const WELD: f64 = 1e-6;

/// How far inside the rib the probe points sit, mm.
const PROBE: f64 = 1e-3;

/// The options shared by `solid.rib` and `solid.web`.
pub(super) struct Spec<'a> {
    pub curves: &'a [EntityRef],
    pub thickness: &'a Expr,
    pub side: ThinSide,
    pub depth: &'a RibDepth,
    pub mode: RibMode,
    pub flip: bool,
    pub participants: &'a [BodyId],
    /// `solid.web` (the field names of its messages).
    pub web: bool,
}

/// A picked curve with its end points.
#[derive(Clone, Debug)]
struct Picked {
    entity: EntityId,
    curve: Curve2,
    /// Point entity and position of the start and end; `None` for a closed curve.
    ends: Option<[(EntityId, Point2); 2]>,
    r: EntityRef,
}

/// One edge of a chain, oriented along it.
#[derive(Clone, Debug)]
struct Link {
    entity: EntityId,
    curve: Curve2,
}

/// An oriented open chain of sketch curves.
#[derive(Clone, Debug)]
struct Chain {
    links: Vec<Link>,
    /// The sketch points at its start and end.
    ends: [EntityId; 2],
    /// Whether each end is free (no other picked curve meets it), so it is extended.
    free: [bool; 2],
    /// The sorted curve ids (its cap name source).
    sources: Vec<EntityId>,
    /// The references of its curves.
    refs: Vec<EntityRef>,
}

fn picked(sketch: &Sketch, entity: EntityId, r: &EntityRef) -> Result<Picked, FeatureError> {
    let gone = || invalid("curves", "a selected sketch curve no longer exists");
    let kind = &sketch.entity(entity).ok_or_else(gone)?.kind;
    let points = match kind {
        EntityKind::Point { .. } => {
            return Err(invalid("curves", "select sketch curves, not points"));
        }
        EntityKind::Circle { .. } | EntityKind::Ellipse { .. } => None,
        EntityKind::Line { start, end }
        | EntityKind::Arc { start, end, .. }
        | EntityKind::EllipticArc { start, end, .. }
        | EntityKind::Conic { start, end, .. } => Some((*start, *end)),
        EntityKind::Spline(d) => Some(d.ends().ok_or_else(gone)?),
    };
    let curve = sketch
        .curve(entity)
        .ok_or_else(|| invalid("curves", "a selected sketch curve can't be evaluated"))?;
    let (t0, t1) = curve.param_range();
    let ends = points.map(|(a, b)| [(a, curve.eval(t0)), (b, curve.eval(t1))]);
    Ok(Picked {
        entity,
        curve,
        ends,
        r: r.clone(),
    })
}

fn sorted_sources(links: &[Link]) -> Vec<EntityId> {
    let mut v: Vec<EntityId> = links.iter().map(|l| l.entity).collect();
    v.sort();
    v.dedup();
    v
}

/// Joins the picked curves into open chains. A node where one curve ends is a free end, two
/// curves continue a chain, three or more end every chain there (a junction). A chain starts
/// at its end on the curve with the lowest id, so nothing depends on the pick order.
///
/// # Errors
/// `Invalid` for a closed curve or closed chain (the reference highlighted).
fn chains(ctx: &RecomputeCtx<'_>, mut curves: Vec<Picked>) -> Result<Vec<Chain>, FeatureError> {
    curves.sort_by_key(|c| c.entity);
    let closed = |ctx: &RecomputeCtx<'_>, refs: Vec<EntityRef>| {
        ctx.highlight(refs);
        invalid(
            "curves",
            "ribs and webs need open curves; a closed loop can't meet the body at its ends",
        )
    };
    let mut nodes: Vec<Point2> = Vec::new();
    let mut at: Vec<[usize; 2]> = Vec::with_capacity(curves.len());
    for c in &curves {
        let Some(e) = c.ends else {
            return Err(closed(ctx, vec![c.r.clone()]));
        };
        let mut node = |p: Point2| match nodes.iter().position(|q| (*q - p).length() <= WELD) {
            Some(i) => i,
            None => {
                nodes.push(p);
                nodes.len() - 1
            }
        };
        at.push([node(e[0].1), node(e[1].1)]);
    }
    let mut degree = vec![0usize; nodes.len()];
    for n in &at {
        degree[n[0]] += 1;
        degree[n[1]] += 1;
    }
    let mut used = vec![false; curves.len()];
    let mut out = Vec::new();
    for start in 0..curves.len() {
        for entry in 0..2 {
            if used[start] || degree[at[start][entry]] == 2 {
                continue;
            }
            let (mut c, mut e) = (start, entry);
            let mut links = Vec::new();
            let mut refs = Vec::new();
            let exit_end;
            loop {
                used[c] = true;
                let p = &curves[c];
                links.push(Link {
                    entity: p.entity,
                    curve: if e == 0 {
                        p.curve.clone()
                    } else {
                        p.curve.reversed()
                    },
                });
                refs.push(p.r.clone());
                let exit = at[c][1 - e];
                let next = (degree[exit] == 2)
                    .then(|| {
                        (0..curves.len())
                            .filter(|d| !used[*d])
                            .find_map(|d| (0..2).find(|k| at[d][*k] == exit).map(|k| (d, k)))
                    })
                    .flatten();
                match next {
                    Some((d, k)) => (c, e) = (d, k),
                    None => {
                        exit_end = (c, 1 - e);
                        break;
                    }
                }
            }
            let point =
                |(c, end): (usize, usize)| curves[c].ends.map_or(curves[c].entity, |x| x[end].0);
            let first_node = at[start][entry];
            let last_node = at[exit_end.0][exit_end.1];
            out.push(Chain {
                ends: [point((start, entry)), point(exit_end)],
                free: [degree[first_node] == 1, degree[last_node] == 1],
                sources: sorted_sources(&links),
                links,
                refs,
            });
        }
    }
    // Curves left over form closed loops.
    let rest: Vec<EntityRef> = curves
        .iter()
        .zip(&used)
        .filter(|(_, u)| !**u)
        .map(|(c, _)| c.r.clone())
        .collect();
    if !rest.is_empty() {
        return Err(closed(ctx, rest));
    }
    out.sort_by(|a, b| a.sources.cmp(&b.sources));
    Ok(out)
}

fn unit(v: Vec2) -> Vec2 {
    let l = v.length();
    if l > 0.0 { v / l } else { Vec2::X }
}

/// Start point and unit tangent at the start of `c`.
fn start_of(c: &Curve2) -> (Point2, Vec2) {
    let (t0, _) = c.param_range();
    (c.eval(t0), unit(c.derivative(t0)))
}

/// End point and unit tangent at the end of `c`.
fn end_of(c: &Curve2) -> (Point2, Vec2) {
    let (_, t1) = c.param_range();
    (c.eval(t1), unit(c.derivative(t1)))
}

fn line(a: Point2, b: Point2) -> Curve2 {
    Curve2::Line(amg_core::Segment2 { a, b })
}

/// The chain's curves with each free end extended tangentially by `e`: a line is lengthened,
/// any other curve gets a tangent line. Each item is the curve and the index of the chain link
/// it continues.
fn extended(chain: &Chain, e: f64) -> Vec<(Curve2, usize)> {
    let n = chain.links.len();
    let mut v: Vec<(Curve2, usize)> = chain
        .links
        .iter()
        .enumerate()
        .map(|(i, l)| (l.curve.clone(), i))
        .collect();
    if chain.free[0] {
        let (p, t) = start_of(&v[0].0);
        match &v[0].0 {
            Curve2::Line(s) => v[0].0 = line(s.a - t * e, s.b),
            _ => v.insert(0, (line(p - t * e, p), 0)),
        }
    }
    if chain.free[1] {
        let last = v.len() - 1;
        let (p, t) = end_of(&v[last].0);
        match &v[last].0 {
            Curve2::Line(s) => v[last].0 = line(s.a, s.b + t * e),
            _ => v.push((line(p, p + t * e), n - 1)),
        }
    }
    v
}

/// The widths left and right of a chain (SOL-18).
fn widths(side: ThinSide, t: f64) -> (f64, f64) {
    match side {
        ThinSide::Side1 => (t, 0.0),
        ThinSide::Side2 => (0.0, t),
        ThinSide::Center => (0.5 * t, 0.5 * t),
    }
}

/// The wall of one chain: the thin face of its extended curves, `left` and `right` wide.
#[allow(
    clippy::too_many_arguments,
    reason = "one chain's wall, unpacked by the caller"
)]
fn wall(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    sketch: SketchId,
    plane: Plane,
    chain: &Chain,
    curves: &[(Curve2, usize)],
    left: f64,
    right: f64,
) -> Result<ProfileFace, FeatureError> {
    let n = curves.len();
    let tag = |i: usize| Tag(i as u64);
    let profile = ThinProfile {
        plane,
        chain: curves
            .iter()
            .enumerate()
            .map(|(i, (c, _))| ProfileEdge2 {
                curve: to_curve2d(c),
                tag: tag(i),
            })
            .collect(),
        closed: false,
        left,
        right,
        end_tags: [tag(n), tag(n + 1)],
    };
    let built = k.make_thin_face(&profile, ctx.tolerance()).map_err(|e| {
        ctx.highlight(chain.refs.clone());
        kerr(e)
    })?;
    let mut edges = Vec::with_capacity(built.build.edge_tags.len());
    for (edge, t) in &built.build.edge_tags {
        let i = usize::try_from(t.0).unwrap_or(usize::MAX);
        let (boundary, source) = if let Some((_, link)) = curves.get(i) {
            let boundary = if built.left.contains(edge) {
                WallBoundary::Inner
            } else {
                WallBoundary::Outer
            };
            let entity = chain.links[*link].entity;
            let source = NameSource::SketchCurve {
                sketch,
                curve: SketchEntityKey(u64::from(entity.0)),
            };
            (boundary, source)
        } else {
            let end = u32::from(i != n);
            let source = NameSource::SketchPoint {
                sketch,
                point: SketchEntityKey(u64::from(chain.ends[end as usize].0)),
            };
            (WallBoundary::End(end), source)
        };
        edges.push(WallEdge {
            edge: *edge,
            boundary,
            source,
        });
    }
    let cap = NameSource::Profile {
        sketch,
        outer: chain
            .sources
            .iter()
            .map(|e| SketchEntityKey(u64::from(e.0)))
            .collect(),
    };
    Ok(ProfileFace {
        face: built.build.face,
        plane,
        edge_tags: Vec::new(),
        source: ProfileSource::Wall(Wall {
            cap,
            edges,
            refs: chain.refs.clone(),
        }),
        group: 0,
    })
}

/// The picked chains of the one sketch.
struct Picks {
    sketch: SketchId,
    plane: Plane,
    chains: Vec<Chain>,
}

fn collect(ctx: &RecomputeCtx<'_>, refs: &[EntityRef]) -> Result<Picks, FeatureError> {
    let mut sketch: Option<SketchId> = None;
    let mut curves: Vec<Picked> = Vec::new();
    for r in refs {
        let EntityRef::SketchCurve { sketch: s, curve } = r else {
            ctx.highlight([r.clone()]);
            return Err(invalid("curves", "select open sketch curves"));
        };
        match sketch {
            None => sketch = Some(*s),
            Some(first) if first != *s => {
                ctx.highlight([r.clone()]);
                return Err(invalid("curves", "select curves of one sketch"));
            }
            Some(_) => {}
        }
        let entity = u32::try_from(curve.0)
            .map(EntityId)
            .map_err(|_| invalid("curves", "unknown sketch curve"))?;
        if curves.iter().any(|c| c.entity == entity) {
            continue;
        }
        let p = picked(&ctx.sketch(*s)?.sketch, entity, r);
        if p.is_err() {
            ctx.highlight([r.clone()]);
        }
        curves.push(p?);
    }
    let Some(sketch) = sketch else {
        return Err(invalid("curves", "select at least one open sketch curve"));
    };
    let plane = ctx.sketch(sketch)?.plane;
    Ok(Picks {
        sketch,
        plane,
        chains: chains(ctx, curves)?,
    })
}

/// The solid bodies the rib meets: the participants, or every solid body of the context
/// component.
fn bodies<'a>(
    ctx: &RecomputeCtx<'a>,
    participants: &[BodyId],
) -> Result<Vec<(BodyId, &'a Shape)>, FeatureError> {
    let mut v = Vec::new();
    if participants.is_empty() {
        for (id, b) in ctx.before().bodies() {
            if b.component != ctx.context() {
                continue;
            }
            if let BodyGeom::Solid(s) = &b.geom
                && let Some(shape) = s.brep()
                && !shape.solids().is_empty()
            {
                v.push((id, shape));
            }
        }
    } else {
        for &id in participants {
            let (shape, _) = input_solid(ctx, id)?;
            if !v.iter().any(|(b, _)| *b == id) {
                v.push((id, shape));
            }
        }
    }
    if v.is_empty() {
        return Err(invalid(
            "bodies",
            "there is no solid body for the rib to meet",
        ));
    }
    Ok(v)
}

/// What one try in one direction gave.
enum Built {
    /// The pieces holding the curves, closed by the bodies.
    Closed(Shape, BodyNaming),
    /// The rib runs past the bodies (it doesn't end on them).
    Open,
}

/// Geometry shared by both tries.
struct Frame<'p> {
    picks: &'p Picks,
    /// The thickness, mm.
    t: f64,
    /// Extension of the free ends and the long depth, mm.
    long: f64,
    /// The region a closed rib stays in, before the depth is added.
    core: Aabb3,
    /// Slack of the containment test, mm.
    slack: f64,
}

impl Frame<'_> {
    fn n(&self) -> Vec3 {
        self.picks.plane.normal.get()
    }

    /// A world point of the sketch plane.
    fn world(&self, p: Point2) -> Point3 {
        self.picks.plane.to_world(p)
    }

    /// A world vector of the sketch plane.
    fn world_vec(&self, v: Vec2) -> Vec3 {
        let pl = &self.picks.plane;
        pl.x.get() * v.x + pl.y.get() * v.y
    }
}

/// Points along the (unextended) chains, with the chain's unit left normal there.
fn chain_samples(picks: &Picks) -> Vec<(Point2, Vec2)> {
    const N: u32 = 8;
    let mut v = Vec::new();
    for c in &picks.chains {
        for l in &c.links {
            let (t0, t1) = l.curve.param_range();
            for i in 0..=N {
                let t = t0 + (t1 - t0) * f64::from(i) / f64::from(N);
                let d = unit(l.curve.derivative(t));
                v.push((l.curve.eval(t), Vec2::new(-d.y, d.x)));
            }
        }
    }
    v
}

/// The middle of every chain link with its unit left normal (the probe points).
fn link_middles(picks: &Picks) -> Vec<(Point2, Vec2)> {
    picks
        .chains
        .iter()
        .flat_map(|c| &c.links)
        .map(|l| {
            let (t0, t1) = l.curve.param_range();
            let t = 0.5 * (t0 + t1);
            let d = unit(l.curve.derivative(t));
            (l.curve.eval(t), Vec2::new(-d.y, d.x))
        })
        .collect()
}

/// One try: the walls swept `depth` in direction `dir` (normal mode: `±n`; parallel mode:
/// `+1` left of the chains, `-1` right), split by the bodies, the pieces at the curves kept.
#[allow(
    clippy::too_many_lines,
    clippy::too_many_arguments,
    reason = "one pass over the walls, the split and the pieces, in one try direction"
)]
fn try_build(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    spec: &Spec<'_>,
    fr: &Frame<'_>,
    bodies: &[(BodyId, &Shape)],
    dir: f64,
    depth: f64,
    out: &mut FeatureOutput,
) -> Result<Built, FeatureError> {
    let picks = fr.picks;
    let n = fr.n();
    let mut parts = Vec::new();
    let mut first_cap = None;
    for chain in &picks.chains {
        ctx.check_cancelled()?;
        let curves = extended(chain, fr.long);
        let r = match spec.mode {
            RibMode::NormalToSketch => {
                let (left, right) = widths(spec.side, fr.t);
                let f = wall(
                    ctx,
                    k,
                    picks.sketch,
                    picks.plane,
                    chain,
                    &curves,
                    left,
                    right,
                )?;
                let r = with_job(ctx, |job| {
                    k.prism(
                        &f.face,
                        &PrismExtent::Vector(n * (dir * depth)),
                        &PrismOpts {
                            taper: 0.0,
                            merge_coplanar: false,
                        },
                        job,
                    )
                })
                .map_err(kerr)?;
                (f, r)
            }
            RibMode::ParallelToSketch => {
                let (left, right) = if dir > 0.0 {
                    (depth, 0.0)
                } else {
                    (0.0, depth)
                };
                let f = wall(
                    ctx,
                    k,
                    picks.sketch,
                    picks.plane,
                    chain,
                    &curves,
                    left,
                    right,
                )?;
                let z0 = match spec.side {
                    ThinSide::Side1 => 0.0,
                    ThinSide::Side2 => -fr.t,
                    ThinSide::Center => -0.5 * fr.t,
                };
                let mut g = f.clone();
                if z0 != 0.0 {
                    g.face = f
                        .face
                        .transformed(&Transform::from_translation(n * z0))
                        .map_err(kerr)?;
                    g.plane.origin += n * z0;
                }
                let r = with_job(ctx, |job| {
                    k.prism(
                        &g.face,
                        &PrismExtent::Vector(n * fr.t),
                        &PrismOpts {
                            taper: 0.0,
                            merge_coplanar: false,
                        },
                        job,
                    )
                })
                .map_err(kerr)?;
                (g, r)
            }
        };
        let (f, r) = r;
        if first_cap.is_none()
            && let ProfileSource::Wall(w) = &f.source
        {
            first_cap = Some(w.cap.clone());
        }
        let naming = name_sweep(ctx, k, &f, 0, &r, out)?;
        parts.push((r.shape, naming));
    }
    let (sweep, sweep_naming) = fuse_group(ctx, k, parts, out)?;
    let tools: Vec<Shape> = bodies.iter().map(|(_, s)| (*s).clone()).collect();
    let split = with_job(ctx, |job| {
        k.split(
            std::slice::from_ref(&sweep),
            &tools,
            &BoolOpts::default(),
            job,
        )
    })
    .map_err(kerr)?;
    let pieces = split.per_solid().map_err(kerr)?;
    // Probe points just inside the rib next to the middle of every curve.
    let tol = ctx.tolerance().linear;
    let probes: Vec<Point3> = link_middles(picks)
        .into_iter()
        .map(|(p, left)| match spec.mode {
            RibMode::NormalToSketch => {
                let (l, r) = widths(spec.side, fr.t);
                fr.world(p + left * (0.5 * (l - r))) + n * (dir * PROBE)
            }
            RibMode::ParallelToSketch => {
                let z = match spec.side {
                    ThinSide::Side1 => 0.5 * fr.t,
                    ThinSide::Side2 => -0.5 * fr.t,
                    ThinSide::Center => 0.0,
                };
                fr.world(p) + fr.world_vec(left * (dir * PROBE)) + n * z
            }
        })
        .collect();
    let mut kept: Vec<&OpResult> = Vec::new();
    for piece in &pieces {
        for p in &probes {
            if k.classify(&piece.shape, *p, tol).map_err(kerr)? == Classification::Inside {
                kept.push(piece);
                break;
            }
        }
    }
    if kept.is_empty() {
        ctx.highlight(spec.curves.iter().cloned());
        return Err(invalid(
            "curves",
            "the curves lie inside the body; draw them where the rib should be",
        ));
    }
    // Closed: every kept piece stays in the bodies' box, the curves and their depth.
    let mut allowed = fr.core;
    if let RibDepth::Distance(_) = spec.depth {
        let shift = match spec.mode {
            RibMode::NormalToSketch => n * (dir * depth),
            RibMode::ParallelToSketch => Vec3::ZERO,
        };
        allowed = allowed.union(&fr.core.transformed(&Transform::from_translation(shift)));
        if spec.mode == RibMode::ParallelToSketch {
            for (p, left) in chain_samples(picks) {
                allowed.include_point(fr.world(p) + fr.world_vec(left * (dir * depth)));
            }
        }
    }
    let allowed = allowed.expanded(fr.slack);
    let inside = |b: &Aabb3| {
        corners(b).iter().all(|c| {
            (0..3).all(|i| {
                let (x, lo, hi) = (
                    c.to_array()[i],
                    allowed.min.to_array()[i],
                    allowed.max.to_array()[i],
                );
                x >= lo && x <= hi
            })
        })
    };
    if kept.iter().any(|p| !inside(&p.shape.bbox())) {
        return Ok(Built::Open);
    }
    let cap = first_cap.unwrap_or(NameSource::Profile {
        sketch: picks.sketch,
        outer: Vec::new(),
    });
    let mut named = Vec::with_capacity(kept.len());
    for piece in kept {
        let mut operands: Vec<(u16, OperandNaming<'_>)> =
            vec![(0, OperandNaming::Named(&sweep_naming))];
        for i in 0..tools.len() {
            operands.push((
                u16::try_from(i + 1).unwrap_or(u16::MAX),
                OperandNaming::Anonymous,
            ));
        }
        let mut b = ctx.naming_builder();
        b.from_history(&operands, &piece.history);
        for face in 0..piece.shape.count(SubKind::Face) {
            let o = SubShape {
                kind: SubKind::Face,
                index: face,
            };
            let from_body = piece.history.sources_of(o).iter().any(|(i, rel)| {
                i.operand >= 1
                    && i.sub.kind == SubKind::Face
                    && matches!(rel, Relation::Modified(_) | Relation::Kept(_))
            });
            if from_body {
                b.generated(
                    TopoKind::Face,
                    face,
                    Role::new("RibBase", 0),
                    Some(cap.clone()),
                );
            }
        }
        let naming = finish_naming(b, k, &piece.shape, out)?;
        named.push((piece.shape.clone(), naming));
    }
    let (shape, naming) = compound_of(ctx, k, named, out)?;
    Ok(Built::Closed(shape, naming))
}

/// The rib or web tool: joined to the bodies it meets.
///
/// # Errors
/// `Invalid` for a bad selection, a non-positive thickness or depth, an arc in parallel mode,
/// curves inside the body or a rib the bodies don't close; kernel failures.
pub(super) fn tool(ctx: &RecomputeCtx<'_>, spec: &Spec<'_>) -> Result<ToolBody, FeatureError> {
    if spec.curves.is_empty() {
        return Err(invalid("curves", "select at least one open sketch curve"));
    }
    let t = ctx.eval_length(spec.thickness)?;
    let tol = ctx.tolerance().linear;
    if !t.is_finite() || t <= 2.0 * tol {
        return Err(invalid("thickness", "the thickness must be positive"));
    }
    let depth = match spec.depth {
        RibDepth::ToNext => None,
        RibDepth::Distance(d) => {
            let d = ctx.eval_length(d)?;
            if !d.is_finite() || d <= 2.0 * tol {
                return Err(invalid("depth", "the depth must be positive"));
            }
            Some(d)
        }
    };
    let picks = collect(ctx, spec.curves)?;
    if spec.mode == RibMode::ParallelToSketch {
        for c in &picks.chains {
            for (l, r) in c.links.iter().zip(&c.refs) {
                if !matches!(l.curve, Curve2::Line(_)) {
                    ctx.highlight([r.clone()]);
                    return Err(invalid(
                        "mode",
                        "a rib parallel to the sketch takes straight lines only; use Normal to \
                         sketch for arcs and splines",
                    ));
                }
            }
        }
    }
    let bodies = bodies(ctx, spec.participants)?;
    let k = op_kernel(ctx);
    // The region a closed rib stays in: the bodies and the curves with their thickness.
    let n = picks.plane.normal.get();
    let mut core = Aabb3::EMPTY;
    for (_, s) in &bodies {
        core = core.union(&s.bbox());
    }
    for (p, left) in chain_samples(&picks) {
        let w = picks.plane.to_world(p);
        let l = picks.plane.x.get() * left.x + picks.plane.y.get() * left.y;
        for q in [w + l * t, w - l * t, w + n * t, w - n * t] {
            core.include_point(q);
        }
    }
    let long = 2.0 * core.diagonal() + depth.unwrap_or(0.0) + 10.0;
    let fr = Frame {
        picks: &picks,
        t,
        long,
        core,
        slack: 1e-3 * long,
    };
    // Directions in the order they are tried.
    let first = match spec.mode {
        RibMode::NormalToSketch => {
            let o = picks.plane.origin;
            let far =
                |d: Vec3| crate::solid::extrude::sides::far_along(&core_bodies(&bodies), o, d);
            if far(-n) > far(n) { -1.0 } else { 1.0 }
        }
        RibMode::ParallelToSketch => 1.0,
    };
    // Naming warnings of a try are not feature warnings (the history is complete by
    // construction); a partial history shows up again in the body operation.
    let mut scratch = FeatureOutput::default();
    let probe = |dir: f64, scratch: &mut FeatureOutput| {
        try_build(ctx, k, spec, &fr, &bodies, dir, long, scratch)
    };
    // The direction "to next" goes: the first one the bodies close.
    let auto = match probe(first, &mut scratch)? {
        Built::Closed(s, nm) => Some((first, Some((s, nm)))),
        Built::Open => match probe(-first, &mut scratch)? {
            Built::Closed(s, nm) => Some((-first, Some((s, nm)))),
            Built::Open => None,
        },
    };
    let what = if spec.web { "web" } else { "rib" };
    let open_err = |flipped: bool| {
        ctx.highlight(spec.curves.iter().cloned());
        let msg = if flipped {
            format!("the {what} doesn't end on a body in the flipped direction; turn off Flip")
        } else {
            format!(
                "the {what} doesn't end on a body in either direction; draw the curves so that \
                 the body closes the {what} at both ends and below"
            )
        };
        invalid("depth", msg)
    };
    let Some((auto_dir, auto_built)) = auto else {
        return Err(open_err(false));
    };
    let (dir, built) = if spec.flip {
        (-auto_dir, None)
    } else {
        (auto_dir, auto_built)
    };
    let built = match (built, depth) {
        (Some(b), None) => Built::Closed(b.0, b.1),
        (_, d) => try_build(
            ctx,
            k,
            spec,
            &fr,
            &bodies,
            dir,
            d.unwrap_or(long),
            &mut scratch,
        )?,
    };
    let (shape, naming) = match built {
        Built::Closed(s, nm) => (s, nm),
        Built::Open if spec.flip && depth.is_none() => return Err(open_err(true)),
        Built::Open => {
            ctx.highlight(spec.curves.iter().cloned());
            return Err(invalid(
                "curves",
                format!("the {what}'s ends don't reach a body; extend the curves towards the body"),
            ));
        }
    };
    Ok(ToolBody {
        shape,
        naming,
        target: OpTarget {
            op: BodyOp::Join,
            participants: bodies.iter().map(|(id, _)| *id).collect(),
        },
    })
}

fn core_bodies(bodies: &[(BodyId, &Shape)]) -> Aabb3 {
    bodies
        .iter()
        .fold(Aabb3::EMPTY, |b, (_, s)| b.union(&s.bbox()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn widths_split_the_thickness() {
        assert_eq!(widths(ThinSide::Side1, 2.0), (2.0, 0.0));
        assert_eq!(widths(ThinSide::Side2, 2.0), (0.0, 2.0));
        assert_eq!(widths(ThinSide::Center, 2.0), (1.0, 1.0));
    }

    fn chain_of(curves: Vec<Curve2>, free: [bool; 2]) -> Chain {
        Chain {
            links: curves
                .into_iter()
                .enumerate()
                .map(|(i, curve)| Link {
                    entity: EntityId(u32::try_from(i).unwrap_or(0)),
                    curve,
                })
                .collect(),
            ends: [EntityId(100), EntityId(101)],
            free,
            sources: Vec::new(),
            refs: Vec::new(),
        }
    }

    #[test]
    fn free_line_ends_are_lengthened_and_arcs_get_tangent_lines() {
        let c = chain_of(
            vec![line(Point2::new(0.0, 0.0), Point2::new(4.0, 0.0))],
            [true, true],
        );
        let e = extended(&c, 10.0);
        assert_eq!(e.len(), 1);
        match &e[0].0 {
            Curve2::Line(s) => {
                assert_eq!(s.a, Point2::new(-10.0, 0.0));
                assert_eq!(s.b, Point2::new(14.0, 0.0));
            }
            other => panic!("{other:?}"),
        }
        // A quarter arc from (5, 0) to (0, 5) (counter-clockwise), only the start free.
        let arc = Curve2::Arc(amg_sketch::Arc2 {
            center: Point2::ZERO,
            radius: 5.0,
            start_angle: 0.0,
            sweep: std::f64::consts::FRAC_PI_2,
        });
        let c = chain_of(vec![arc], [true, false]);
        let e = extended(&c, 3.0);
        assert_eq!(e.len(), 2);
        match &e[0].0 {
            Curve2::Line(s) => {
                assert!((s.a - Point2::new(5.0, -3.0)).length() < 1e-12, "{:?}", s.a);
                assert!((s.b - Point2::new(5.0, 0.0)).length() < 1e-12);
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(e[1].1, 0);
    }
}
