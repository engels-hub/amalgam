//! The hole tool: placement sites, the revolved section of each hole, its names, and the
//! modelled thread groove (BREP-11) fused into it.

use std::f64::consts::TAU;

use amg_brep::geom::{Curve2d, Curve3, Loop2, PlanarProfile, ProfileEdge2, Surface, Tag};
use amg_brep::thread::{Iso68, ThreadEnd, ThreadKind, ThreadSpec, thread_tool};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, EdgeId, FaceId, OpRole, Shape, SubKind, SubShape, VertexId,
};
use amg_core::{Dir3, Line3, Plane, Point2, Point3, Ray3, Vec3};
use amg_doc::naming::{NameSource, OperandNaming, Role};
use amg_doc::{
    BodyGeom, BodyId, BodyNaming, EntityRef, FeatureError, FeatureOutput, RecomputeCtx, TopoKind,
    TopoRef,
};

use super::{DrillPoint, Hole, HolePlacement, HoleType, TapType};
use crate::construct::resolve::resolve_input;
use crate::construct::{RefGeom, RefInput};
use crate::solid::common::{
    BodyOp, OpTarget, ToolBody, finish_naming, input_solid, op_kernel, warning, with_job,
};
use crate::solid::error::{SolidError, kerr};
use crate::solid::extent::{Extent, Target, resolve_target};
use crate::solid::extrude::sides::far_along;
use crate::solid::extrude::{compound_of, fuse_group};
use crate::solid::standards;

// Profile edge tags (the revolved section's edges) and their face roles.
const TOP: u64 = 0;
const CBORE: u64 = 1;
const CBORE_FLOOR: u64 = 2;
const CSINK: u64 = 3;
const BORE: u64 = 4;
const TIP: u64 = 5;
const AXIS: u64 = 6;

/// Taper of a taper-tapped hole: 1:16 on the diameter, so the radius shrinks 1/32 per mm.
pub(crate) const TAPER_PER_MM: f64 = 1.0 / 32.0;

fn role_of_tag(t: u64) -> Role {
    match t {
        TOP => Role::new("HoleTop", 0),
        CBORE => Role::new("CBore", 0),
        CBORE_FLOOR => Role::new("CBoreFloor", 0),
        CSINK => Role::new("CSink", 0),
        BORE => Role::new("Bore", 0),
        _ => Role::new("Tip", 0),
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// One hole position: entry point, unit drilling direction and the name source of its faces.
#[derive(Clone, Debug)]
pub(crate) struct Site {
    pub origin: Point3,
    pub dir: Vec3,
    pub source: NameSource,
}

/// The radial sizes of every hole of the feature (mm, radians).
#[derive(Clone, Debug)]
pub(crate) struct Dims {
    /// Bore radius at the bore's start (clearance included).
    pub bore: f64,
    /// Radius shrink per mm along the bore (taper tapped).
    pub taper: f64,
    /// Counterbore (radius, depth).
    pub cbore: Option<(f64, f64)>,
    /// Countersink (radius at the entry, included angle).
    pub csink: Option<(f64, f64)>,
    /// Drill point included angle; `None` = flat.
    pub tip: Option<f64>,
    /// The modelled thread: profile, offset, length from the bore start (`None` = full).
    pub thread: Option<(Iso68, f64, Option<f64>)>,
}

impl Dims {
    /// Axial position where the bore starts (below a counterbore or countersink).
    fn bore_start(&self) -> f64 {
        if let Some((_, d)) = self.cbore {
            d
        } else if let Some((r, a)) = self.csink {
            (r - self.bore) / (a / 2.0).tan()
        } else {
            0.0
        }
    }
}

fn row_of(size: &standards::ThreadSize) -> Result<&'static standards::ThreadRow, FeatureError> {
    standards::lookup(size)
        .ok_or_else(|| SolidError::UnknownThread(size.designation.clone()).into())
}

/// The radial sizes (§ module docs).
pub(crate) fn dims(ctx: &RecomputeCtx<'_>, h: &Hole) -> Result<Dims, FeatureError> {
    let c = ctx.eval_length(&h.clearance)?;
    if !c.is_finite() || c < 0.0 {
        return Err(invalid("clearance", "the clearance must be 0 or more"));
    }
    let mut taper = 0.0;
    let mut thread = None;
    let r = match &h.tap {
        TapType::Simple { diameter } => ctx.eval_length(diameter)? / 2.0,
        TapType::Clearance { size, fit } => row_of(size)?.clearance[fit.column()] / 2.0,
        TapType::Tapped {
            size,
            modeled,
            thread_depth,
        } => {
            let row = row_of(size)?;
            let p = Iso68 {
                major: row.nominal,
                pitch: row.pitch,
            };
            if *modeled {
                let len = match thread_depth {
                    Some(e) => {
                        let l = ctx.eval_length(e)?;
                        if !(l.is_finite() && l > ctx.tolerance().linear) {
                            return Err(invalid(
                                "thread_depth",
                                "the thread depth must be positive",
                            ));
                        }
                        Some(l)
                    }
                    None => None,
                };
                thread = Some((p, c, len));
            }
            p.minor() / 2.0
        }
        TapType::TaperTapped { size } => {
            let row = row_of(size)?;
            taper = TAPER_PER_MM;
            Iso68 {
                major: row.nominal,
                pitch: row.pitch,
            }
            .minor()
                / 2.0
        }
    } + c;
    if !(r.is_finite() && r > ctx.tolerance().linear) {
        return Err(invalid("diameter", "the hole diameter must be positive"));
    }
    let (cbore, csink) = match &h.hole {
        HoleType::Simple => (None, None),
        HoleType::Counterbore { diameter, depth } => {
            let rc = ctx.eval_length(diameter)? / 2.0 + c;
            let dc = ctx.eval_length(depth)?;
            if !(rc.is_finite() && rc > r + ctx.tolerance().linear) {
                return Err(invalid(
                    "counterbore",
                    "the counterbore must be wider than the hole",
                ));
            }
            if !(dc.is_finite() && dc > ctx.tolerance().linear) {
                return Err(invalid(
                    "counterbore",
                    "the counterbore depth must be positive",
                ));
            }
            (Some((rc, dc)), None)
        }
        HoleType::Countersink { diameter, angle } => {
            let rs = ctx.eval_length(diameter)? / 2.0 + c;
            let a = ctx.eval_angle(angle)?;
            if !(rs.is_finite() && rs > r + ctx.tolerance().linear) {
                return Err(invalid(
                    "countersink",
                    "the countersink must be wider than the hole",
                ));
            }
            if !(a > 1e-3 && a < std::f64::consts::PI - 1e-3) {
                return Err(invalid(
                    "countersink",
                    "the angle must be between 0° and 180°",
                ));
            }
            (None, Some((rs, a)))
        }
    };
    let tip = match (&h.drill_point, &h.extent) {
        (_, Extent::All) | (DrillPoint::Flat, _) => None,
        (DrillPoint::Angle(a), _) => {
            let a = ctx.eval_angle(a)?;
            if !(a > 1e-3 && a < std::f64::consts::PI - 1e-3) {
                return Err(invalid(
                    "drill_point",
                    "the angle must be between 0° and 180°",
                ));
            }
            Some(a)
        }
    };
    Ok(Dims {
        bore: r,
        taper,
        cbore,
        csink,
        tip,
        thread,
    })
}

// ---- sites ------------------------------------------------------------------------------------

fn unit(v: Vec3, field: &'static str) -> Result<Vec3, FeatureError> {
    let l = v.length();
    if l.is_finite() && l > 1e-12 {
        Ok(v / l)
    } else {
        Err(invalid(field, "the direction is degenerate"))
    }
}

fn key_of(t: &TopoRef) -> u32 {
    if t.key == 0 { 1 } else { t.key }
}

/// The planar face `t` with its outward plane, and its box centre.
fn planar_face(ctx: &RecomputeCtx<'_>, t: &TopoRef) -> Result<(Plane, Point3), FeatureError> {
    let res = ctx.resolve(t)?;
    let (shape, _) = input_solid(ctx, res.body)?;
    if res.kind != TopoKind::Face {
        return Err(invalid("face", "select a planar face"));
    }
    let f = FaceId(res.index);
    let Surface::Plane(p) = shape.surface(f) else {
        return Err(invalid("face", "the face must be planar"));
    };
    let plane = if shape.face_reversed(f) {
        p.flipped()
    } else {
        p
    };
    let centre = shape
        .sub_shape(SubShape {
            kind: SubKind::Face,
            index: f.0,
        })
        .map_err(kerr)?
        .bbox()
        .center();
    Ok((plane, centre))
}

/// The straight edge `t` as `(start, unit direction)`.
fn straight_edge(ctx: &RecomputeCtx<'_>, t: &TopoRef) -> Result<(Point3, Vec3), FeatureError> {
    let res = ctx.resolve(t)?;
    let (shape, _) = input_solid(ctx, res.body)?;
    if res.kind != TopoKind::Edge {
        return Err(invalid("refs", "select straight edges"));
    }
    let e = EdgeId(res.index);
    if !matches!(shape.curve(e), Some((Curve3::Line { .. }, _, _))) {
        return Err(invalid("refs", "the reference edges must be straight"));
    }
    let [a, b] = shape.edge_vertices(e).map(|v| shape.vertex_point(v));
    Ok((a, unit(b - a, "refs")?))
}

fn on_face(
    ctx: &RecomputeCtx<'_>,
    face: &TopoRef,
    refs: &[(TopoRef, amg_doc::Expr); 2],
) -> Result<Site, FeatureError> {
    let (plane, centre) = planar_face(ctx, face).inspect_err(|_| {
        ctx.highlight([EntityRef::Topo(face.clone())]);
    })?;
    let n = plane.normal.get();
    let mut lines = Vec::new();
    for (r, d) in refs {
        let (a, t) = straight_edge(ctx, r).inspect_err(|_| {
            ctx.highlight([EntityRef::Topo(r.clone())]);
        })?;
        let a = plane.project(a);
        let t = unit(t - n * t.dot(n), "refs")?;
        let mut m = n.cross(t);
        if (plane.project(centre) - a).dot(m) < 0.0 {
            m = -m;
        }
        lines.push((a + m * ctx.eval_length(d)?, t, m));
    }
    let ((p, t1, _), (q, _, m2)) = (lines[0], lines[1]);
    let den = t1.dot(m2);
    if den.abs() < 1e-9 {
        return Err(invalid("refs", "the two reference edges are parallel"));
    }
    let s = (q - p).dot(m2) / den;
    Ok(Site {
        origin: p + t1 * s,
        dir: -n,
        source: NameSource::Selection { key: key_of(face) },
    })
}

fn sketch_point(
    ctx: &RecomputeCtx<'_>,
    sketch: amg_doc::SketchId,
    key: amg_doc::stub::SketchEntityKey,
) -> Result<Option<(Point3, Vec3)>, FeatureError> {
    let g = ctx.sketch(sketch)?;
    let Ok(id) = u32::try_from(key.0) else {
        return Ok(None);
    };
    Ok(g.sketch
        .point(amg_sketch::EntityId(id))
        .map(|p| (g.plane.to_world(p), -g.plane.normal.get())))
}

fn at_point(
    ctx: &RecomputeCtx<'_>,
    point: &RefInput,
    dir: Option<&RefInput>,
) -> Result<Site, FeatureError> {
    let (origin, default_dir, source) = match point {
        RefInput::Ref(EntityRef::SketchPoint { sketch, point: key }) => {
            let (p, d) = sketch_point(ctx, *sketch, *key)?
                .ok_or_else(|| invalid("point", "the sketch point no longer exists"))?;
            (
                p,
                Some(d),
                NameSource::SketchPoint {
                    sketch: *sketch,
                    point: *key,
                },
            )
        }
        other => {
            let g = resolve_input(ctx, other)?;
            let RefGeom::Point(p) = g.geom else {
                return Err(invalid("point", "select a vertex, sketch point or point"));
            };
            let source = match other {
                RefInput::Ref(EntityRef::Construction(id)) => NameSource::Construction(*id),
                RefInput::Ref(EntityRef::Topo(t)) => NameSource::Selection { key: key_of(t) },
                _ => NameSource::Selection { key: 1 },
            };
            (p, g.context_plane.map(|pl| -pl.normal.get()), source)
        }
    };
    let dir = match dir {
        Some(d) => match resolve_input(ctx, d)?.geom {
            RefGeom::Plane(p) => -p.normal.get(),
            RefGeom::Line(l) => l.dir.get(),
            RefGeom::Segment(s) => unit(s.b - s.a, "direction")?,
            _ => {
                return Err(invalid(
                    "direction",
                    "the direction must be an axis, a straight edge or a plane",
                ));
            }
        },
        None => default_dir.ok_or_else(|| {
            invalid(
                "direction",
                "select a direction (an axis, a straight edge or a plane)",
            )
        })?,
    };
    Ok(Site {
        origin,
        dir,
        source,
    })
}

/// Every hole position, flipped if asked. Deleted sketch points are skipped with a warning.
pub(crate) fn sites(
    ctx: &RecomputeCtx<'_>,
    h: &Hole,
    out: &mut FeatureOutput,
) -> Result<Vec<Site>, FeatureError> {
    let mut v = match &h.placement {
        HolePlacement::SketchPoints { sketch, points } => {
            let mut v = Vec::new();
            let mut missing = 0usize;
            for key in points {
                match sketch_point(ctx, *sketch, *key)? {
                    Some((origin, dir)) => v.push(Site {
                        origin,
                        dir,
                        source: NameSource::SketchPoint {
                            sketch: *sketch,
                            point: *key,
                        },
                    }),
                    None => missing += 1,
                }
            }
            if missing > 0 {
                out.warnings.push(warning(format!(
                    "{missing} sketch point(s) of the hole no longer exist; their holes are left out."
                )));
            }
            v
        }
        HolePlacement::OnFace { face, refs } => vec![on_face(ctx, face, refs)?],
        HolePlacement::AtPoint { point, dir } => vec![at_point(ctx, point, dir.as_ref())?],
    };
    if v.is_empty() {
        return Err(invalid("points", "select at least one point for the hole"));
    }
    for s in &mut v {
        s.dir = unit(s.dir, "direction")?;
        if h.flip {
            s.dir = -s.dir;
        }
    }
    Ok(v)
}

// ---- bodies and depth -------------------------------------------------------------------------

/// The bodies to cut: the participants, or every solid body of the context component.
pub(crate) fn bodies<'a>(
    ctx: &RecomputeCtx<'a>,
    participants: &[BodyId],
) -> Result<Vec<(BodyId, &'a Shape)>, FeatureError> {
    let mut v: Vec<(BodyId, &'a Shape)> = Vec::new();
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
        return Err(invalid("bodies", "there is no solid body to drill"));
    }
    Ok(v)
}

/// The bore depth of the hole at `s` (from the entry to the end of the full-diameter bore).
fn depth(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    h: &Hole,
    s: &Site,
    bodies: &[(BodyId, &Shape)],
) -> Result<f64, FeatureError> {
    let tol = ctx.tolerance().linear;
    let d = match &h.extent {
        Extent::Distance(e) => ctx.eval_length(e)?,
        Extent::All => {
            let far = bodies
                .iter()
                .map(|(_, b)| far_along(&b.bbox(), s.origin, s.dir))
                .fold(f64::NEG_INFINITY, f64::max);
            if !(far.is_finite() && far > tol) {
                return Err(invalid("extent", "there is no body to drill through"));
            }
            far + 1.0
        }
        Extent::ToObject { target, offset, .. } => {
            let off = ctx.eval_length(offset)?;
            let missed = || {
                ctx.highlight([target.clone()]);
                FeatureError::from(SolidError::TargetMissed)
            };
            let ray = |shape: &Shape| -> Result<f64, FeatureError> {
                let start = 10.0 * tol;
                let r = Ray3 {
                    origin: s.origin + s.dir * start,
                    dir: Dir3::new_unchecked(s.dir),
                };
                match k.ray_cast(shape, &r, 1.0e7).map_err(kerr)? {
                    Some(hit) => Ok(hit.t + start),
                    None => Err(missed()),
                }
            };
            let t = match resolve_target(ctx, target, "extent")? {
                Target::Plane { plane, .. } => {
                    let n = plane.normal.get();
                    let den = n.dot(s.dir);
                    if den.abs() < 1e-9 {
                        return Err(missed());
                    }
                    n.dot(plane.origin - s.origin) / den
                }
                Target::Point(p) => (p - s.origin).dot(s.dir),
                Target::Face(f) => ray(&f.sheet()?)?,
                Target::Body { shape } => ray(shape)?,
            };
            t + off
        }
        Extent::Full => return Err(invalid("extent", "a hole has no full-turn extent")),
    };
    if !(d.is_finite() && d > tol) {
        if let Extent::ToObject { target, .. } = &h.extent {
            ctx.highlight([target.clone()]);
        }
        return Err(invalid(
            "extent",
            "the hole has no depth (is the target behind the hole's start?)",
        ));
    }
    Ok(d)
}

// ---- the tool ---------------------------------------------------------------------------------

/// A unit vector at right angles to `u`.
fn perpendicular(u: Vec3) -> Vec3 {
    let a = u.abs();
    let w = if a.x <= a.y && a.x <= a.z {
        Vec3::X
    } else if a.y <= a.z {
        Vec3::Y
    } else {
        Vec3::Z
    };
    u.cross(w).normalize()
}

/// The half section of a hole in `(radius, depth)` with each point's outgoing edge tag, counter-
/// clockwise in (radius, depth).
pub(crate) fn section(dims: &Dims, depth: f64) -> Result<Vec<(Point2, u64)>, FeatureError> {
    let a0 = dims.bore_start();
    if a0 >= depth {
        return Err(invalid(
            "extent",
            "the counterbore or countersink is deeper than the hole",
        ));
    }
    let r0 = dims.bore;
    let r1 = r0 - dims.taper * (depth - a0);
    if r1 <= 0.0 {
        return Err(invalid(
            "extent",
            "the tapered hole closes before its depth",
        ));
    }
    let mut v = vec![(Point2::new(0.0, 0.0), TOP)];
    if let Some((rc, dc)) = dims.cbore {
        v.push((Point2::new(rc, 0.0), CBORE));
        v.push((Point2::new(rc, dc), CBORE_FLOOR));
        v.push((Point2::new(r0, dc), BORE));
    } else if let Some((rs, _)) = dims.csink {
        v.push((Point2::new(rs, 0.0), CSINK));
        v.push((Point2::new(r0, a0), BORE));
    } else {
        v.push((Point2::new(r0, 0.0), BORE));
    }
    v.push((Point2::new(r1, depth), TIP));
    match dims.tip {
        Some(a) => v.push((Point2::new(0.0, depth + r1 / (a / 2.0).tan()), AXIS)),
        None => v.push((Point2::new(0.0, depth), AXIS)),
    }
    Ok(v)
}

/// The hole at `s`, `depth` deep, as a named solid.
fn one_hole(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    dims: &Dims,
    s: &Site,
    depth: f64,
    through: bool,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let x = perpendicular(s.dir);
    let plane = Plane {
        origin: s.origin,
        x: Dir3::new_unchecked(x),
        y: Dir3::new_unchecked(s.dir),
        normal: Dir3::new_unchecked(x.cross(s.dir)),
    };
    let pts = section(dims, depth)?;
    let edges = (0..pts.len())
        .map(|i| ProfileEdge2 {
            curve: Curve2d::Line {
                a: pts[i].0,
                b: pts[(i + 1) % pts.len()].0,
            },
            tag: Tag(pts[i].1),
        })
        .collect();
    let profile = PlanarProfile {
        plane,
        outer: Loop2 { edges },
        holes: Vec::new(),
    };
    let fb = k
        .make_planar_faces(std::slice::from_ref(&profile), ctx.tolerance())
        .map_err(kerr)?
        .into_iter()
        .next()
        .ok_or_else(|| FeatureError::Kernel("the hole section has no face".into()))?;
    let axis = Line3 {
        point: s.origin,
        dir: Dir3::new_unchecked(s.dir),
    };
    let r = with_job(ctx, |j| k.revol(&fb.face, &axis, TAU, j)).map_err(kerr)?;
    let mut b = ctx.naming_builder();
    b.from_history(&[(0, OperandNaming::Anonymous)], &r.history);
    for f in 0..r.shape.count(SubKind::Face) {
        let out_face = SubShape {
            kind: SubKind::Face,
            index: f,
        };
        let tag = r
            .history
            .sources_of(out_face)
            .into_iter()
            .find_map(|(i, _)| {
                (i.operand == 0 && i.sub.kind == SubKind::Edge)
                    .then(|| {
                        fb.edge_tags
                            .iter()
                            .find(|(e, _)| e.0 == i.sub.index)
                            .map(|(_, t)| t.0)
                    })
                    .flatten()
            })
            .unwrap_or(TIP);
        b.generated(TopoKind::Face, f, role_of_tag(tag), Some(s.source.clone()));
    }
    let naming = finish_naming(b, k, &r.shape, out)?;
    let Some((profile, offset, len)) = dims.thread else {
        return Ok((r.shape, naming));
    };
    ctx.check_cancelled()?;
    // The modelled thread: the internal groove from the bore's start, fused into the hole.
    let a0 = dims.bore_start();
    let full = depth - a0;
    let length = len.map_or(full, |l| l.min(full));
    // A thread through everything runs out past the far side; any other ends on its plane.
    let end = if through && len.is_none_or(|l| l >= full) {
        ThreadEnd::Through
    } else {
        ThreadEnd::Blind
    };
    let spec = ThreadSpec {
        axis: Plane {
            origin: s.origin + s.dir * a0,
            x: Dir3::new_unchecked(x),
            y: Dir3::new_unchecked(s.dir.cross(x)),
            normal: Dir3::new_unchecked(s.dir),
        },
        profile,
        length,
        kind: ThreadKind::Internal,
        left_handed: false,
        offset,
        ends: [ThreadEnd::Through, end],
    };
    let groove = with_job(ctx, |j| thread_tool(k, &spec, j)).map_err(kerr)?;
    let mut gb = ctx.naming_builder();
    gb.from_history(&[(0, OperandNaming::Anonymous)], &groove.history);
    for f in 0..groove.shape.count(SubKind::Face) {
        let o = SubShape {
            kind: SubKind::Face,
            index: f,
        };
        let index = match groove.history.role_of(o) {
            Some(OpRole::StartCap) => 4,
            Some(OpRole::EndCap) => 5,
            _ => groove
                .history
                .sources_of(o)
                .into_iter()
                .find_map(|(i, _)| (i.sub.kind == SubKind::Edge).then_some(i.sub.index))
                .unwrap_or(0),
        };
        gb.generated(
            TopoKind::Face,
            f,
            Role::new("Thread", index),
            Some(s.source.clone()),
        );
    }
    let groove_naming = finish_naming(gb, k, &groove.shape, out)?;
    ctx.check_cancelled()?;
    let fused = with_job(ctx, |j| {
        k.boolean(
            BoolOp::Fuse,
            std::slice::from_ref(&r.shape),
            std::slice::from_ref(&groove.shape),
            &BoolOpts::default(),
            j,
        )
    })
    .map_err(kerr)?;
    let mut fb2 = ctx.naming_builder();
    fb2.from_history(
        &[
            (0, OperandNaming::Named(&naming)),
            (1, OperandNaming::Named(&groove_naming)),
        ],
        &fused.history,
    );
    let n = finish_naming(fb2, k, &fused.shape, out)?;
    Ok((fused.shape, n))
}

/// The hole tool of `h`: one named solid per site (fused where holes overlap), cut from the
/// bodies.
pub(crate) fn tool(
    ctx: &RecomputeCtx<'_>,
    h: &Hole,
    out: &mut FeatureOutput,
) -> Result<ToolBody, FeatureError> {
    let k = op_kernel(ctx);
    let dims = dims(ctx, h)?;
    let sites = sites(ctx, h, out)?;
    let bodies = bodies(ctx, &h.participants)?;
    let through = h.extent == Extent::All;
    let mut parts = Vec::new();
    for s in &sites {
        ctx.check_cancelled()?;
        let d = depth(ctx, k, h, s, &bodies)?;
        parts.push(one_hole(ctx, k, &dims, s, d, through, out)?);
    }
    let overlap = parts.iter().enumerate().any(|(i, (a, _))| {
        parts[i + 1..]
            .iter()
            .any(|(b, _)| crate::solid::common::boxes_meet(a, b, ctx.tolerance().linear))
    });
    let (shape, naming) = if overlap {
        fuse_group(ctx, k, parts, out)?
    } else {
        compound_of(ctx, k, parts, out)?
    };
    Ok(ToolBody {
        shape,
        naming,
        target: OpTarget {
            op: BodyOp::Cut,
            participants: bodies.iter().map(|(id, _)| *id).collect(),
        },
    })
}

/// The extent of face `f` along its cylinder or cone axis (its vertices projected), 0 for
/// other surfaces.
pub(crate) fn axial_extent(shape: &Shape, f: FaceId) -> f64 {
    let axis = match shape.surface(f) {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => frame.normal.get(),
        _ => return 0.0,
    };
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &e in shape.face_edges(f) {
        for v in shape.edge_vertices(e) {
            let t = shape.vertex_point(VertexId(v.0)).dot(axis);
            lo = lo.min(t);
            hi = hi.max(t);
        }
    }
    if hi >= lo { hi - lo } else { 0.0 }
}
