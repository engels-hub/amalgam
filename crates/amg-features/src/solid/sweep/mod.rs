//! `solid.sweep` (S04, SOL-10): profiles swept along a path of sketch curves or body edges,
//! alone, with a guide rail (profile scaling none, scale or stretch) or with a guide surface;
//! a distance (fraction of the path), a taper angle, a twist angle and a perpendicular or
//! parallel orientation.
//!
//! - **Kernel.** `make_wire` + `pipe` (corrected Frenet, fixed for "parallel", guide, support);
//!   rail scaling, and twist with taper, loft placed sections (`rail`, `thru_sections`;
//!   tangent-continuous paths). Each boundary loop of a profile is swept on its own and the
//!   hole sweeps are cut from the outer one.
//! - **Path.** One chain or loop; it starts at its end nearest to the first profile (`path`).
//!   The profile keeps its position relative to the path start.
//! - **Taper.** A linear scale of each loop about the path: the end factor is `1 ± D·tan θ / ρ`
//!   (`+` outer loop, `−` holes; `D` the swept length, `ρ = 2·area / perimeter`). That is the
//!   exact offset by `D·tan θ` for circles and polygons with an inscribed circle centred on the
//!   path, and an approximation for other profiles.
//! - **Laws.** Taper and twist run linearly in arc length, also along splines.
//! - **Self-intersection.** Every swept solid is tessellated and checked for crossing triangles
//!   (not in preview).
//! - **Naming** (naming note §5.2): `Lateral#k` from the profile edge's sketch curve (face
//!   profiles: the body edge's name), `k` the path curve's place in the path's sketch-id order
//!   (body edges: after the sketch curves, in travel order), so a path of one curve gives
//!   `Lateral#0`; `StartCap#0` / `EndCap#0` from `Region(p)` / `Sel(r)`. Path, rail, taper and
//!   twist don't change names.

pub(crate) mod dialog;
pub(crate) mod path;
mod rail;

use std::sync::Arc;

use amg_brep::geom::{CurveSeg, Tag};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, EdgeId, LoftSection, OpResult, OpRole, PipeMode, PipeOpts,
    Relation, Shape, SubKind, SubShape, TessQuality, ThruSectionsOpts, Transition,
};
use amg_doc::naming::{NameSource, OperandNaming, Role};
use amg_doc::{
    BodyNaming, ComputeMode, Dependency, Dim, EntityRef, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, SetPolicy, TopoKind, TopoRef, register_feature,
};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial, SelfIntersectOpts, self_intersections};
use serde::{Deserialize, Serialize};

use super::common::{
    OpTarget, SolidTool, ToolBody, apply_body_op, finish_naming, input_solid, op_kernel,
    resolve_subs, with_job,
};
use super::error::{SolidError, kerr};
use super::extrude::{compound_of, fuse_group};
use super::profile::{
    ProfileFace, ProfileSource, cap_source, face_edge_source, profile_faces, tag_source,
};
use path::{Anchor, Chain, Pick, Seg, invalid, loops, resolve_curves};

/// Taper may not shrink a loop below this factor.
const MIN_FACTOR: f64 = 1e-3;
/// Angles below this (rad) are no taper and no twist.
const NO_ANGLE: f64 = 1e-12;
/// Tessellation of the self-intersection check: relative chord error and angle.
const CHECK_QUALITY: TessQuality = TessQuality {
    linear: 0.002,
    angular: 0.25,
    relative: true,
    min_size: 0.0,
    max_linear_abs: None,
};

/// How the profile follows a guide rail.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RailScaling {
    /// The rail only turns the profile.
    #[default]
    None,
    /// The profile grows with its distance to the rail.
    Scale,
    /// The profile stretches towards the rail only.
    Stretch,
}

/// What guides the sweep.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum SweepMode {
    /// The path alone.
    #[default]
    Path,
    /// Path and a guide rail.
    GuideRail {
        /// Sketch curves or edges forming the rail.
        rail: Vec<EntityRef>,
        /// What the rail does to the profile.
        scaling: RailScaling,
    },
    /// Path (curved edges of the faces' body) and a guide surface the profile stays normal to.
    GuideSurface {
        /// Faces of one body.
        faces: Vec<TopoRef>,
    },
}

/// The profile's orientation along the path.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SweepOrientation {
    /// Keeps its angle to the path.
    #[default]
    Perpendicular,
    /// Stays parallel to itself.
    Parallel,
}

/// `solid.sweep`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sweep {
    /// Profile regions or planar faces.
    pub profiles: Vec<EntityRef>,
    /// Sketch curves or body edges (empty until picked: compute then fails).
    pub path: Vec<EntityRef>,
    /// Chain selection: grow the path over connected sketch curves or tangent edges.
    #[serde(default)]
    pub chain: bool,
    /// Path alone, guide rail or guide surface.
    #[serde(default)]
    pub mode: SweepMode,
    /// Fraction of the path swept, in (0, 1].
    pub distance: Expr,
    /// Taper angle (positive grows the profile).
    pub taper: Expr,
    /// Twist angle from start to end.
    pub twist: Expr,
    /// Perpendicular or parallel.
    #[serde(default)]
    pub orientation: SweepOrientation,
    /// Body operation.
    #[serde(default)]
    pub target: OpTarget,
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// The evaluated guide of a sweep.
enum Guide {
    None,
    Rail {
        chain: Chain,
        scaling: RailScaling,
    },
    Surface {
        /// The picked faces as one shape.
        shell: Shape,
        /// The path edges (shapes of the faces' body), in travel order.
        spine: Shape,
    },
}

/// Everything the sweep of one profile needs besides the profile.
struct Plan {
    path: Chain,
    /// The naming index of each path curve (by position in `path`).
    ranks: Vec<u32>,
    guide: Guide,
    taper: f64,
    twist: f64,
    orientation: SweepOrientation,
}

/// A profile's boundary loops, the outer one first, each curve tagged with its face edge.
pub(crate) fn profile_loops(f: &ProfileFace) -> Result<(Anchor, Vec<Chain>), FeatureError> {
    let mut segs = Vec::new();
    for e in f.face.edges() {
        let (curve, t0, t1) = f
            .face
            .curve(e)
            .ok_or_else(|| invalid("profiles", "a profile edge has no curve"))?;
        segs.push(Seg::new(curve, t0, t1, Tag(u64::from(e.0)), "profiles")?);
    }
    let anchor = Anchor {
        plane: f.plane,
        centre: f.face.bbox().center(),
    };
    let mut l = loops(&segs, &anchor)?;
    let area = |c: &Chain| c.area_perimeter(&f.plane).0.abs();
    l.sort_by(|a, b| area(b).total_cmp(&area(a)));
    Ok((anchor, l))
}

/// The name source of every profile face edge.
pub(crate) fn edge_sources(ctx: &RecomputeCtx<'_>, f: &ProfileFace) -> Vec<(EdgeId, NameSource)> {
    f.edge_tags
        .iter()
        .filter_map(|(e, tag)| {
            let src = match &f.source {
                ProfileSource::Region { sketch, .. } => Some(tag_source(*sketch, *tag)),
                ProfileSource::Face { body, .. } => face_edge_source(ctx, *body, *tag),
                ProfileSource::Wall(_) => None,
            }?;
            Some((*e, src))
        })
        .collect()
}

/// Which tag each edge of a wire built by `make_wire` carries.
pub(crate) fn wire_tags(r: &OpResult) -> Vec<(u32, u64)> {
    r.history
        .tags
        .iter()
        .filter(|(s, _)| s.kind == SubKind::Edge)
        .map(|(s, t)| (s.index, t.0))
        .collect()
}

pub(crate) fn tagged(tags: &[(u32, u64)], edge: u32) -> Option<u64> {
    tags.iter().find(|(e, _)| *e == edge).map(|(_, t)| *t)
}

/// The faces `r` generated from each edge of operand `operand`.
pub(crate) fn generated_faces(r: &OpResult, operand: u16) -> impl Iterator<Item = (u32, u32)> + '_ {
    r.history
        .entries
        .iter()
        .filter_map(move |(input, relation)| match relation {
            Relation::Generated(out)
                if input.operand == operand && input.sub.kind == SubKind::Edge =>
            {
                Some((input.sub.index, out))
            }
            _ => None,
        })
        .flat_map(|(edge, out)| {
            out.iter()
                .filter(|o| o.kind == SubKind::Face)
                .map(move |o| (edge, o.index))
        })
}

/// One face's name.
pub(crate) type FaceName = (u32, Role, Option<NameSource>);

pub(crate) fn named(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    shape: &Shape,
    names: Vec<FaceName>,
    out: &mut FeatureOutput,
) -> Result<BodyNaming, FeatureError> {
    let mut b = ctx.naming_builder();
    for (face, role, from) in names {
        b.generated(TopoKind::Face, face, role, from);
    }
    finish_naming(b, k, shape, out)
}

/// A kernel failure of the sweep itself, with a hint.
pub(crate) fn sweep_error(e: amg_brep::KernelError) -> FeatureError {
    match kerr(e) {
        FeatureError::Kernel(m) => FeatureError::Kernel(format!(
            "{m}. The sweep failed; check that the profile fits the path's bends and the guide."
        )),
        other => other,
    }
}

/// The pipe-shell sweep of one loop (path alone, rail without scaling, guide surface).
#[allow(clippy::too_many_arguments, reason = "one loop of one profile")]
fn pipe_loop(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    boundary: &Chain,
    factor: Option<f64>,
    plan: &Plan,
    cap: &NameSource,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let tol = ctx.tolerance();
    let profile_segs: Vec<CurveSeg> = boundary.segs.iter().map(|s| s.seg.clone()).collect();
    let profile = k.make_wire(&profile_segs, tol).map_err(kerr)?;
    let profile_tags = wire_tags(&profile);
    // The spine and which path position each of its edges is.
    let (spine, spine_map): (Shape, Vec<(u32, u64)>) = match &plan.guide {
        Guide::Surface { spine, .. } => {
            let n = spine.count(SubKind::Edge);
            (spine.clone(), (0..n).map(|i| (i, u64::from(i))).collect())
        }
        Guide::None | Guide::Rail { .. } => {
            let w = k
                .make_wire(&plan.path.kernel_segs(), tol)
                .map_err(sweep_error)?;
            let tags = wire_tags(&w);
            (w.shape, tags)
        }
    };
    let mut operands = vec![profile.shape.clone(), spine];
    let mode = match &plan.guide {
        Guide::None => match plan.orientation {
            SweepOrientation::Perpendicular => PipeMode::CorrectedFrenet,
            SweepOrientation::Parallel => PipeMode::Fixed {
                binormal: f.plane.normal,
            },
        },
        Guide::Rail { chain, .. } => {
            let w = k
                .make_wire(&chain.kernel_segs(), tol)
                .map_err(sweep_error)?;
            operands.push(w.shape);
            PipeMode::Guide {
                wire: 2,
                contact: false,
            }
        }
        Guide::Surface { shell, .. } => {
            operands.push(shell.clone());
            PipeMode::Support { shell: 2 }
        }
    };
    let opts = PipeOpts {
        mode,
        twist: (plan.twist.abs() > NO_ANGLE).then(|| plan.path.arc_law(0.0, plan.twist)),
        scale: factor.map(|x| plan.path.arc_law(1.0, x)),
        solid: true,
        transition: Transition::Transformed,
        tol: None,
    };
    let r = with_job(ctx, |job| k.pipe(&operands, 1, &opts, job)).map_err(sweep_error)?;
    let sources = edge_sources(ctx, f);
    let mut along: Vec<(u32, u32)> = Vec::new();
    for (edge, face) in generated_faces(&r, 1) {
        if let Some(pos) = tagged(&spine_map, edge)
            && let Some(&rank) = usize::try_from(pos).ok().and_then(|p| plan.ranks.get(p))
        {
            along.push((face, rank));
        }
    }
    let mut names: Vec<FaceName> = Vec::new();
    for (edge, face) in generated_faces(&r, 0) {
        let Some(source) = tagged(&profile_tags, edge)
            .and_then(|t| sources.iter().find(|(e, _)| u64::from(e.0) == t))
        else {
            continue;
        };
        let rank = along
            .iter()
            .find(|(g, _)| *g == face)
            .map_or(0, |(_, r)| *r);
        names.push((face, Role::new("Lateral", rank), Some(source.1.clone())));
    }
    for (sub, role) in &r.history.roles {
        let name = match role {
            OpRole::StartCap => "StartCap",
            OpRole::EndCap => "EndCap",
            _ => continue,
        };
        if sub.kind == SubKind::Face {
            names.push((sub.index, Role::new(name, 0), Some(cap.clone())));
        }
    }
    let naming = named(ctx, k, &r.shape, names, out)?;
    Ok((r.shape, naming))
}

/// The sweep of one loop through placed sections: a smooth loft per path curve, fused.
#[allow(clippy::too_many_arguments, reason = "one loop of one profile")]
fn loft_loop(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    boundary: &Chain,
    placements: &[Vec<rail::Placement>],
    plan: &Plan,
    cap: &NameSource,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let tol = ctx.tolerance();
    let sources = edge_sources(ctx, f);
    let opts = ThruSectionsOpts {
        solid: true,
        ruled: false,
        check_compatibility: false,
        smoothing: false,
        max_degree: 3,
    };
    let mut pieces = Vec::with_capacity(placements.len());
    for (i, row) in placements.iter().enumerate() {
        ctx.check_cancelled()?;
        let mut wires = Vec::with_capacity(row.len());
        let mut first_tags = Vec::new();
        for (j, at) in row.iter().enumerate() {
            let segs = boundary
                .segs
                .iter()
                .map(|s| at.segment(&s.seg))
                .collect::<Result<Vec<_>, _>>()?;
            let w = k.make_wire(&segs, tol).map_err(sweep_error)?;
            if j == 0 {
                first_tags = wire_tags(&w);
            }
            wires.push(w.shape);
        }
        let sections: Vec<LoftSection> = (0..wires.len()).map(LoftSection::Wire).collect();
        let r = with_job(ctx, |job| k.thru_sections(&wires, &sections, &opts, job))
            .map_err(sweep_error)?;
        let rank = plan.ranks.get(i).copied().unwrap_or(0);
        let mut names: Vec<FaceName> = Vec::new();
        for (edge, face) in generated_faces(&r, 0) {
            if let Some(source) = tagged(&first_tags, edge)
                .and_then(|t| sources.iter().find(|(e, _)| u64::from(e.0) == t))
            {
                names.push((face, Role::new("Lateral", rank), Some(source.1.clone())));
            }
        }
        let last = u32::try_from(row.len().saturating_sub(1)).unwrap_or(u32::MAX);
        for (sub, role) in &r.history.roles {
            let OpRole::LoftSection { index } = role else {
                continue;
            };
            if sub.kind != SubKind::Face {
                continue;
            }
            // The caps between two pieces vanish in the fuse.
            let name = if *index == 0 && i == 0 {
                Role::new("StartCap", 0)
            } else if *index == last && i + 1 == placements.len() {
                Role::new("EndCap", 0)
            } else {
                let n = u32::try_from(i).unwrap_or(u32::MAX);
                Role::new("Joint", 2 * n + u32::from(*index != 0))
            };
            names.push((sub.index, name, Some(cap.clone())));
        }
        let naming = named(ctx, k, &r.shape, names, out)?;
        pieces.push((r.shape, naming));
    }
    if pieces.len() == 1
        && let Some(p) = pieces.pop()
    {
        return Ok(p);
    }
    let shapes: Vec<Shape> = pieces.iter().map(|(s, _)| s.clone()).collect();
    let r = with_job(ctx, |job| {
        k.boolean(BoolOp::Fuse, &shapes, &[], &BoolOpts::default(), job)
    })
    .map_err(sweep_error)?;
    combined(ctx, k, &r, &pieces, out)
}

/// The result of a boolean of named operands, with their names carried over.
pub(crate) fn combined(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    r: &OpResult,
    operands: &[(Shape, BodyNaming)],
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let named: Vec<(u16, OperandNaming<'_>)> = operands
        .iter()
        .enumerate()
        .map(|(i, (_, n))| {
            (
                u16::try_from(i).unwrap_or(u16::MAX),
                OperandNaming::Named(n),
            )
        })
        .collect();
    let mut b = ctx.naming_builder();
    b.from_history(&named, &r.history);
    let naming = finish_naming(b, k, &r.shape, out)?;
    Ok((r.shape.clone(), naming))
}

/// The self-intersection failure, with its hint.
pub(crate) fn self_intersects() -> FeatureError {
    let e = SolidError::SweepSelfIntersects;
    match amg_core::Diagnostic::hint(&e) {
        Some(h) => FeatureError::Kernel(format!("{e}. {h}")),
        None => e.into(),
    }
}

/// Fails if the tessellated solid has crossing triangles.
pub(crate) fn check_self_intersection(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    shape: &Shape,
) -> Result<(), FeatureError> {
    let mesh = with_job(ctx, |job| k.tessellate(shape, &CHECK_QUALITY, job)).map_err(kerr)?;
    let (positions, tris, _) = mesh.to_indexed_parts();
    let mesh_error = |e: amg_mesh::MeshError| match e {
        amg_mesh::MeshError::Cancelled => FeatureError::Cancelled,
        other => FeatureError::Kernel(format!("self-intersection check: {other}")),
    };
    let mesh = IndexedMesh::new(positions, tris).map_err(mesh_error)?;
    let found = with_job(ctx, |job| {
        let spatial = MeshSpatial::build(Arc::new(mesh), &BvhOpts::default(), job)?;
        self_intersections(&spatial, &SelfIntersectOpts { max_pairs: Some(1) }, job)
    })
    .map_err(mesh_error)?;
    if found.is_empty() {
        Ok(())
    } else {
        Err(self_intersects())
    }
}

/// The swept solid of one profile face.
fn profile_solid(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    plan: &Plan,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let (_, boundaries) = profile_loops(f)?;
    let cap = cap_source(ctx, f)?;
    let scaled_rail = match &plan.guide {
        Guide::Rail { chain, scaling } if *scaling != RailScaling::None => Some(rail::placements(
            &plan.path,
            chain,
            *scaling == RailScaling::Stretch,
            ctx.tolerance().linear,
        )?),
        _ => None,
    };
    let length = plan.path.length();
    let mut solids = Vec::with_capacity(boundaries.len());
    for (i, boundary) in boundaries.iter().enumerate() {
        ctx.check_cancelled()?;
        let factor = if plan.taper.abs() > NO_ANGLE {
            let (area, perimeter) = boundary.area_perimeter(&f.plane);
            let rho = 2.0 * area.abs() / perimeter;
            let grow = length * plan.taper.tan() / rho;
            let x = if i == 0 { 1.0 + grow } else { 1.0 - grow };
            if !(x.is_finite() && x > MIN_FACTOR) {
                return Err(invalid(
                    "taper",
                    "the taper closes the profile before the end of the path; reduce it",
                ));
            }
            Some(x)
        } else {
            None
        };
        // OCCT has no pipe with both a twist and a scale law.
        let both = match factor {
            Some(end) if plan.twist.abs() > NO_ANGLE => {
                Some(rail::twisted(&plan.path, plan.twist, end, f.plane.x.get())?)
            }
            _ => None,
        };
        solids.push(match scaled_rail.as_ref().or(both.as_ref()) {
            Some(p) => loft_loop(ctx, k, f, boundary, p, plan, &cap, out)?,
            None => pipe_loop(ctx, k, f, boundary, factor, plan, &cap, out)?,
        });
    }
    let solid = if solids.len() == 1 {
        solids.pop()
    } else {
        None
    };
    let (shape, naming) = match solid {
        Some(s) => s,
        None => {
            let shapes: Vec<Shape> = solids.iter().map(|(s, _)| s.clone()).collect();
            let (outer, holes) = shapes
                .split_first()
                .ok_or_else(|| invalid("profiles", "a profile has no boundary"))?;
            let r = with_job(ctx, |job| {
                k.boolean(
                    BoolOp::Cut,
                    std::slice::from_ref(outer),
                    holes,
                    &BoolOpts::default(),
                    job,
                )
            })
            .map_err(sweep_error)?;
            combined(ctx, k, &r, &solids, out)?
        }
    };
    if shape.count(SubKind::Face) == 0 {
        return Err(self_intersects());
    }
    if ctx.mode() != ComputeMode::Preview {
        check_self_intersection(ctx, k, &shape)?;
    }
    Ok((shape, naming))
}

/// The naming index of every path curve: sketch curves by (sketch, entity), then edges in
/// travel order.
pub(crate) fn ranks(picks: &[Pick], path: &Chain) -> Vec<u32> {
    let mut keys: Vec<(u8, u64, u64, usize)> = path
        .order
        .iter()
        .enumerate()
        .map(|(pos, &i)| match picks[i].sketch {
            Some((s, e)) => (0, s.0.0, u64::from(e.0), pos),
            None => (1, pos as u64, 0, pos),
        })
        .collect();
    keys.sort_unstable();
    let mut out = vec![0; keys.len()];
    for (rank, key) in (0..).zip(&keys) {
        out[key.3] = rank;
    }
    out
}

impl Sweep {
    /// A sweep of `profiles` along the whole `path` (chain selection on).
    pub fn along(profiles: Vec<EntityRef>, path: Vec<EntityRef>, target: OpTarget) -> Sweep {
        Sweep {
            profiles,
            path,
            chain: true,
            mode: SweepMode::Path,
            distance: inline("1"),
            taper: inline("0 deg"),
            twist: inline("0 deg"),
            orientation: SweepOrientation::Perpendicular,
            target,
        }
    }

    /// The guide surface and its spine: the faces as one shape, the path edges as another.
    fn surface_guide(
        &self,
        ctx: &RecomputeCtx<'_>,
        k: &dyn BrepKernel,
        faces: &[TopoRef],
        picks: &[Pick],
        path: &Chain,
    ) -> Result<Guide, FeatureError> {
        let groups = resolve_subs(ctx, faces, SetPolicy::AllOrError)?;
        let [(body, subs)] = groups.as_slice() else {
            return Err(invalid("faces", "select faces of one body"));
        };
        if subs.iter().any(|(s, _)| s.kind != SubKind::Face) {
            return Err(invalid("faces", "a guide surface is made of faces"));
        }
        let (shape, _) = input_solid(ctx, *body)?;
        let sub = |s: SubShape| shape.sub_shape(s).map_err(kerr);
        let mut parts = Vec::new();
        for (s, _) in subs {
            parts.push(sub(*s)?);
        }
        let shell = k.make_compound(&parts).map_err(kerr)?;
        let mut edges = Vec::new();
        for &i in &path.order {
            match picks[i].edge {
                Some((b, e)) if b == *body => edges.push(sub(SubShape {
                    kind: SubKind::Edge,
                    index: e.0,
                })?),
                _ => {
                    return Err(invalid(
                        "path",
                        "with a guide surface the path must be curved edges of its faces",
                    ));
                }
            }
        }
        let spine = match edges.as_slice() {
            [one] => one.clone(),
            many => k.make_compound(many).map_err(kerr)?,
        };
        Ok(Guide::Surface { shell, spine })
    }

    fn plan(&self, ctx: &RecomputeCtx<'_>, faces: &[ProfileFace]) -> Result<Plan, FeatureError> {
        let first = faces
            .first()
            .ok_or_else(|| invalid("profiles", "select at least one profile"))?;
        let (anchor, _) = profile_loops(first)?;
        let distance = ctx.eval_scalar(&self.distance)?;
        if !(distance.is_finite() && distance > 0.0 && distance <= 1.0) {
            return Err(invalid(
                "distance",
                format!("the distance is a fraction of the path in (0, 1], not {distance}"),
            ));
        }
        let taper = ctx.eval_angle(&self.taper)?;
        let twist = ctx.eval_angle(&self.twist)?;
        if !taper.is_finite() || taper.abs() >= std::f64::consts::FRAC_PI_2 {
            return Err(invalid("taper", "the taper angle must be below 90°"));
        }
        if !twist.is_finite() {
            return Err(invalid("twist", "the twist angle must be finite"));
        }
        let (tapered, twisted) = (taper.abs() > NO_ANGLE, twist.abs() > NO_ANGLE);
        if !matches!(self.mode, SweepMode::Path) {
            if tapered || twisted {
                let field = if tapered { "taper" } else { "twist" };
                return Err(invalid(
                    field,
                    "taper and twist need a sweep without a guide rail or surface",
                ));
            }
            if self.orientation == SweepOrientation::Parallel {
                return Err(invalid(
                    "orientation",
                    "a guided sweep is perpendicular to the path",
                ));
            }
        }
        if twisted && self.orientation == SweepOrientation::Parallel {
            return Err(invalid("twist", "a parallel sweep can't twist"));
        }
        let picks = resolve_curves(ctx, &self.path, self.chain, "path")?;
        let segs: Vec<Seg> = picks.iter().map(|p| p.seg.clone()).collect();
        let whole = Chain::order(&segs, &anchor, "path")
            .inspect_err(|_| ctx.highlight(self.path.iter().cloned()))?;
        let all_ranks = ranks(&picks, &whole);
        let path = if distance < 1.0 {
            if matches!(self.mode, SweepMode::GuideSurface { .. }) {
                return Err(SolidError::NotYet {
                    what: "a partial distance with a guide surface",
                }
                .into());
            }
            whole.head(distance * whole.length(), "path")?
        } else {
            whole
        };
        let ranks = all_ranks[..path.segs.len()].to_vec();
        let guide = match &self.mode {
            SweepMode::Path => Guide::None,
            SweepMode::GuideRail { rail, scaling } => {
                let rail_picks = resolve_curves(ctx, rail, self.chain, "rail")?;
                let segs: Vec<Seg> = rail_picks.iter().map(|p| p.seg.clone()).collect();
                // The rail starts next to the path's start.
                let near = Anchor {
                    plane: anchor.plane,
                    centre: path.point(0.0),
                };
                let chain = Chain::order(&segs, &near, "rail")
                    .inspect_err(|_| ctx.highlight(rail.iter().cloned()))?;
                Guide::Rail {
                    chain,
                    scaling: *scaling,
                }
            }
            SweepMode::GuideSurface { faces } => {
                self.surface_guide(ctx, op_kernel(ctx), faces, &picks, &path)?
            }
        };
        Ok(Plan {
            path,
            ranks,
            guide,
            taper,
            twist,
            orientation: self.orientation,
        })
    }
}

impl SolidTool for Sweep {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let faces = profile_faces(ctx, &self.profiles)?;
        let plan = self.plan(ctx, &faces)?;
        let k = op_kernel(ctx);
        // Naming warnings of the tool are not feature warnings (as in the extrude).
        let mut scratch = FeatureOutput::default();
        let mut groups: Vec<Vec<(Shape, BodyNaming)>> = Vec::new();
        for f in &faces {
            ctx.check_cancelled()?;
            let g = f.group as usize;
            if groups.len() <= g {
                groups.resize_with(g + 1, Vec::new);
            }
            groups[g].push(profile_solid(ctx, k, f, &plan, &mut scratch)?);
        }
        let mut solids = Vec::with_capacity(groups.len());
        for g in groups {
            if !g.is_empty() {
                solids.push(fuse_group(ctx, k, g, &mut scratch)?);
            }
        }
        let (shape, naming) = compound_of(ctx, k, solids, &mut scratch)?;
        Ok(ToolBody {
            shape,
            naming,
            target: self.target.clone(),
        })
    }
}

impl Feature for Sweep {
    fn inputs(&self) -> Vec<Dependency> {
        let rail: &[EntityRef] = match &self.mode {
            SweepMode::GuideRail { rail, .. } => rail,
            _ => &[],
        };
        let mut d: Vec<Dependency> = Vec::new();
        for r in self.profiles.iter().chain(&self.path).chain(rail) {
            d.push(Dependency::Entity(r.clone()));
            if let EntityRef::Profile { sketch, .. } | EntityRef::SketchCurve { sketch, .. } = r {
                let s = Dependency::Sketch(*sketch);
                if !d.contains(&s) {
                    d.push(s);
                }
            }
        }
        if let SweepMode::GuideSurface { faces } = &self.mode {
            d.extend(
                faces
                    .iter()
                    .map(|f| Dependency::Entity(EntityRef::Topo(f.clone()))),
            );
        }
        d.extend(self.target.inputs());
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.distance, &self.taper, &self.twist]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        vec![
            (&mut self.distance, Dim::NONE),
            (&mut self.taper, Dim::ANGLE),
            (&mut self.twist, Dim::ANGLE),
        ]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.profiles.is_empty() {
            return Err(invalid("profiles", "select at least one profile"));
        }
        match &self.mode {
            SweepMode::GuideRail { rail, .. } if rail.is_empty() => {
                Err(invalid("rail", "select a guide rail"))
            }
            SweepMode::GuideSurface { faces } if faces.is_empty() => {
                Err(invalid("faces", "select the guide surface"))
            }
            _ => Ok(()),
        }
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tool = self.tool(ctx)?;
        let mut out = FeatureOutput::default();
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}

register_feature!(Sweep, "solid.sweep", version = 1);
crate::register_tool!(Sweep, "solid.sweep");
