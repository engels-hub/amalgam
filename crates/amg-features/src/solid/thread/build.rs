//! Thread sites (face axis, side, size, ends and range) and the modeled thread tool: the BREP-11
//! groove, fused with the blank tool when the face is not at the thread's blank diameter.

use std::f64::consts::TAU;

use amg_brep::geom::{Curve2d, Loop2, PlanarProfile, ProfileEdge2, Surface, Tag};
use amg_brep::thread::{Iso68, ThreadEnd, ThreadKind, ThreadSpec, thread_tool};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, Classification, FaceId, OpRole, Shape, SubKind, SubShape,
    VertexId,
};
use amg_core::{Dir3, Line3, Plane, Point2, Point3, Vec3};
use amg_doc::naming::{NameSource, OperandNaming, Role};
use amg_doc::{BodyId, BodyNaming, FeatureError, FeatureOutput, RecomputeCtx, TopoKind};

use super::Thread;
use crate::solid::common::{
    BodyOp, OpTarget, ToolBody, finish_naming, input_solid, op_kernel, warning, with_job,
};
use crate::solid::error::{SolidError, kerr};
use crate::solid::extrude::{compound_of, fuse_group};
use crate::solid::standards::{self, ThreadRow};

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// A cylindrical face's axis and extent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceAxis {
    /// A point on the axis (the cylinder frame's origin).
    pub origin: Point3,
    /// Unit axis direction (the cylinder frame's normal).
    pub axis: Vec3,
    /// A unit direction perpendicular to the axis.
    pub x: Vec3,
    /// Radius (mm).
    pub radius: f64,
    /// The face's extent along the axis, from `origin` (its vertices projected).
    pub lo: f64,
    /// See `lo`.
    pub hi: f64,
    /// A hole (concave face: the material is outside the cylinder), not a rod.
    pub internal: bool,
}

impl FaceAxis {
    fn at(&self, t: f64) -> Point3 {
        self.origin + self.axis * t
    }
}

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

/// The axis, radius, axial extent and side of the cylindrical face `f` of `shape`.
///
/// # Errors
/// `Invalid { field: "faces" }` when the face is not a cylinder or has no vertices; kernel
/// errors of the surface queries.
pub fn face_axis(k: &dyn BrepKernel, shape: &Shape, f: FaceId) -> Result<FaceAxis, FeatureError> {
    let Surface::Cylinder { frame, radius } = shape.surface(f) else {
        return Err(invalid("faces", "select cylindrical faces"));
    };
    let axis = frame.normal.get();
    let origin = frame.origin;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut probe = None;
    for &e in shape.face_edges(f) {
        for v in shape.edge_vertices(e) {
            let p = shape.vertex_point(VertexId(v.0));
            let t = (p - origin).dot(axis);
            lo = lo.min(t);
            hi = hi.max(t);
            probe.get_or_insert(p);
        }
    }
    let Some(p) = probe.filter(|_| hi > lo) else {
        return Err(invalid("faces", "the cylindrical face has no length"));
    };
    // The face's outward normal against the direction away from the axis: a hole's wall faces
    // the axis.
    let (uv, on) = k.project_point_on_face(shape, f, p).map_err(kerr)?;
    let n = k.eval_surface(shape, f, uv).map_err(kerr)?.normal.get();
    let w = on - origin;
    let radial = w - axis * w.dot(axis);
    Ok(FaceAxis {
        origin,
        axis,
        x: perpendicular(axis),
        radius,
        lo,
        hi,
        internal: n.dot(radial) < 0.0,
    })
}

/// Whether the face's end at axial `t` is free: just past it (along `out`, `delta` mm), the
/// solid has no material within the face's radius (the tip of a rod, a hole's entry), so a
/// thread can run out there.
fn free_end(
    k: &dyn BrepKernel,
    shape: &Shape,
    a: &FaceAxis,
    t: f64,
    out: f64,
    delta: f64,
    tol: f64,
) -> Result<bool, FeatureError> {
    let c = a.at(t + out * delta);
    let y = a.axis.cross(a.x);
    let mut probes = vec![c];
    for frac in [0.5, 0.9] {
        probes.extend([a.x, -a.x, y, -y].map(|d| c + d * (frac * a.radius)));
    }
    for p in probes {
        if k.classify(shape, p, tol).map_err(kerr)? == Classification::Inside {
            return Ok(false);
        }
    }
    Ok(true)
}

/// One thread: where, which size, and the modeled thread's spec.
#[derive(Clone, Debug)]
pub(crate) struct Site {
    pub body: BodyId,
    pub source: NameSource,
    pub axis: FaceAxis,
    pub row: &'static ThreadRow,
    /// The thread's spec (the groove's frame, profile, length, ends, offset, handedness).
    pub spec: ThreadSpec,
    /// Axial range of the blank tool from the spec's start plane, when the face must be turned
    /// to the blank diameter first.
    pub blank: Option<(f64, f64)>,
}

fn key_of(key: u32, i: usize) -> u32 {
    if key == 0 {
        u32::try_from(i + 1).unwrap_or(u32::MAX)
    } else {
        key
    }
}

/// The threads of `t`, one per picked face.
pub(crate) fn sites(
    ctx: &RecomputeCtx<'_>,
    t: &Thread,
    out: &mut FeatureOutput,
) -> Result<Vec<Site>, FeatureError> {
    if t.faces.is_empty() {
        return Err(invalid("faces", "select a cylindrical face"));
    }
    let k = op_kernel(ctx);
    let tol = ctx.tolerance().linear;
    let c = ctx.eval_length(&t.clearance)?;
    if !c.is_finite() || c < 0.0 {
        return Err(invalid("clearance", "the clearance must be 0 or more"));
    }
    let (length, offset) = if t.full_length {
        (None, 0.0)
    } else {
        let l = ctx.eval_length(&t.length)?;
        let o = ctx.eval_length(&t.offset)?;
        if !(l.is_finite() && l > tol) {
            return Err(invalid("length", "the thread length must be positive"));
        }
        if !(o.is_finite() && o >= 0.0) {
            return Err(invalid("offset", "the offset must be 0 or more"));
        }
        (Some(l), o)
    };
    let mut v = Vec::new();
    for (i, r) in t.faces.iter().enumerate() {
        ctx.check_cancelled()?;
        let highlight = || ctx.highlight([amg_doc::EntityRef::Topo(r.clone())]);
        let res = ctx.resolve(r)?;
        if res.kind != TopoKind::Face {
            highlight();
            return Err(invalid("faces", "select cylindrical faces"));
        }
        let (shape, _) = input_solid(ctx, res.body)?;
        let f = FaceId(res.index);
        let axis = face_axis(k, shape, f).inspect_err(|_| highlight())?;
        let diameter = 2.0 * axis.radius;
        let size = match &t.size {
            Some(s) => s.clone(),
            None => standards::infer(diameter, axis.internal, t.standard).ok_or_else(|| {
                highlight();
                invalid(
                    "size",
                    format!(
                        "no {} thread fits the Ø{diameter:.3} mm {}; choose a size",
                        t.standard.map_or("standard", |s| s.label()),
                        if axis.internal { "hole" } else { "cylinder" }
                    ),
                )
            })?,
        };
        let row = standards::lookup(&size).ok_or_else(|| {
            FeatureError::from(SolidError::UnknownThread(size.designation.clone()))
        })?;
        let p = row.pitch;
        let delta = (p / 4.0).max(10.0 * tol);
        let free_lo = free_end(k, shape, &axis, axis.lo, -1.0, delta, tol)?;
        let free_hi = free_end(k, shape, &axis, axis.hi, 1.0, delta, tol)?;
        // Start at the free end (the upper one along the axis when both or neither are free).
        let start_hi = (free_hi || !free_lo) != t.flip;
        let (t0, dir, free_start, free_far) = if start_hi {
            (axis.hi, -1.0, free_hi, free_lo)
        } else {
            (axis.lo, 1.0, free_lo, free_hi)
        };
        let span = axis.hi - axis.lo;
        let (mut from, mut to) = match length {
            None => (0.0, span),
            Some(l) => {
                if offset >= span - tol {
                    highlight();
                    return Err(invalid(
                        "offset",
                        format!("the offset is past the face's end ({span:.3} mm long)"),
                    ));
                }
                if offset + l > span + tol {
                    out.warnings.push(warning(format!(
                        "The thread is longer than the face; it ends at the face's end \
                         ({:.3} mm).",
                        span - offset
                    )));
                }
                (offset, (offset + l).min(span))
            }
        };
        let start_end = if from <= tol && free_start {
            ThreadEnd::Through
        } else {
            if from <= tol {
                from = p / 2.0;
            }
            ThreadEnd::Blind
        };
        let far_end = if to >= span - tol && free_far {
            ThreadEnd::Through
        } else {
            if to >= span - tol {
                to = span - p / 2.0;
            }
            ThreadEnd::Blind
        };
        if to - from <= p / 4.0 {
            highlight();
            return Err(invalid(
                "length",
                "the thread is too short for its pitch on this face",
            ));
        }
        let d = axis.axis * dir;
        let spec = ThreadSpec {
            axis: Plane {
                origin: axis.at(t0 + dir * from),
                x: Dir3::new_unchecked(axis.x),
                y: Dir3::new_unchecked(d.cross(axis.x)),
                normal: Dir3::new_unchecked(d),
            },
            profile: Iso68 {
                major: row.nominal,
                pitch: p,
            },
            length: to - from,
            kind: if axis.internal {
                ThreadKind::Internal
            } else {
                ThreadKind::External
            },
            left_handed: !t.right_handed,
            offset: if axis.internal { c } else { -c },
            ends: [start_end, far_end],
        };
        // Turn the face to the blank diameter where it is too large (rod) or too small (hole).
        let blank_r = spec.blank_radius();
        let needs_blank = if axis.internal {
            axis.radius < blank_r - tol
        } else {
            axis.radius > blank_r + tol
        };
        let run = |e: ThreadEnd| if e == ThreadEnd::Through { p } else { 0.0 };
        let blank = needs_blank.then(|| (-run(start_end), spec.length + run(far_end)));
        v.push(Site {
            body: res.body,
            source: NameSource::Selection {
                key: key_of(r.key, i),
            },
            axis,
            row,
            spec,
            blank,
        });
    }
    Ok(v)
}

// Blank tool section edge tags.
const BLANK_WALL: u64 = 0;

/// The blank tool of `s`: the ring between the blank radius and past the rod's radius (external)
/// or the cylinder up to the blank radius (internal), over `range` from the spec's start plane.
fn blank_tool(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    s: &Site,
    range: (f64, f64),
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let frame = &s.spec.axis;
    let (a0, a1) = range;
    let r = s.spec.blank_radius();
    let (inner, outer) = match s.spec.kind {
        ThreadKind::External => (r, s.axis.radius + s.row.pitch.max(1.0)),
        ThreadKind::Internal => (0.0, r),
    };
    // (radius, axial) in the plane through the axis and `x`, counter-clockwise; the blank's
    // wall (the new crest cylinder) is tagged `BLANK_WALL`: the inner edge of an external
    // ring, the outer edge of an internal cylinder.
    let external = s.spec.kind == ThreadKind::External;
    let pts = [
        (Point2::new(inner, a0), 1),
        (
            Point2::new(outer, a0),
            if external { 2 } else { BLANK_WALL },
        ),
        (Point2::new(outer, a1), 3),
        (
            Point2::new(inner, a1),
            if external { BLANK_WALL } else { 2 },
        ),
    ];
    let edges = (0..pts.len())
        .map(|i| ProfileEdge2 {
            curve: Curve2d::Line {
                a: pts[i].0,
                b: pts[(i + 1) % pts.len()].0,
            },
            tag: Tag(pts[i].1),
        })
        .collect();
    let x = frame.x.get();
    let n = frame.normal.get();
    let profile = PlanarProfile {
        plane: Plane {
            origin: frame.origin,
            x: frame.x,
            y: frame.normal,
            normal: Dir3::new_unchecked(x.cross(n)),
        },
        outer: Loop2 { edges },
        holes: Vec::new(),
    };
    let fb = k
        .make_planar_faces(std::slice::from_ref(&profile), ctx.tolerance())
        .map_err(kerr)?
        .into_iter()
        .next()
        .ok_or_else(|| FeatureError::Kernel("the thread blank section has no face".into()))?;
    let line = Line3 {
        point: frame.origin,
        dir: frame.normal,
    };
    let rv = with_job(ctx, |j| k.revol(&fb.face, &line, TAU, j)).map_err(kerr)?;
    let mut b = ctx.naming_builder();
    b.from_history(&[(0, OperandNaming::Anonymous)], &rv.history);
    for f in 0..rv.shape.count(SubKind::Face) {
        let o = SubShape {
            kind: SubKind::Face,
            index: f,
        };
        let tag = rv
            .history
            .sources_of(o)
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
            .unwrap_or(3);
        b.generated(
            TopoKind::Face,
            f,
            Role::new("ThreadBlank", u32::try_from(tag).unwrap_or(3)),
            Some(s.source.clone()),
        );
    }
    let naming = finish_naming(b, k, &rv.shape, out)?;
    Ok((rv.shape, naming))
}

/// The groove of `s` (named `Thread#k`), fused with its blank tool when it has one.
fn one_thread(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    s: &Site,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let groove = with_job(ctx, |j| thread_tool(k, &s.spec, j)).map_err(kerr)?;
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
    let Some(range) = s.blank else {
        return Ok((groove.shape, groove_naming));
    };
    ctx.check_cancelled()?;
    let (blank, blank_naming) = blank_tool(ctx, k, s, range, out)?;
    let fused = with_job(ctx, |j| {
        k.boolean(
            BoolOp::Fuse,
            std::slice::from_ref(&groove.shape),
            std::slice::from_ref(&blank),
            &BoolOpts::default(),
            j,
        )
    })
    .map_err(kerr)?;
    let mut fb = ctx.naming_builder();
    fb.from_history(
        &[
            (0, OperandNaming::Named(&groove_naming)),
            (1, OperandNaming::Named(&blank_naming)),
        ],
        &fused.history,
    );
    let n = finish_naming(fb, k, &fused.shape, out)?;
    Ok((fused.shape, n))
}

/// One tool of the threads `sites` (fused where they overlap), cut from `bodies`.
fn tool_of(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    sites: &[&Site],
    bodies: Vec<BodyId>,
    out: &mut FeatureOutput,
) -> Result<ToolBody, FeatureError> {
    let mut parts = Vec::new();
    for s in sites {
        ctx.check_cancelled()?;
        parts.push(one_thread(ctx, k, s, out)?);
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
            participants: bodies,
        },
    })
}

/// The modeled thread tool of `t` (pattern and mirror): every face's thread, cut from every
/// threaded body.
pub(crate) fn tool(
    ctx: &RecomputeCtx<'_>,
    t: &Thread,
    out: &mut FeatureOutput,
) -> Result<ToolBody, FeatureError> {
    let k = op_kernel(ctx);
    let sites = sites(ctx, t, out)?;
    let mut bodies: Vec<BodyId> = Vec::new();
    for s in &sites {
        if !bodies.contains(&s.body) {
            bodies.push(s.body);
        }
    }
    let refs: Vec<&Site> = sites.iter().collect();
    tool_of(ctx, k, &refs, bodies, out)
}

/// The modeled thread tools of `t`, one per threaded body: a face's thread cuts only the body
/// of the face (a groove running out past a rod's end never touches a neighbour).
pub(crate) fn tools_per_body(
    ctx: &RecomputeCtx<'_>,
    t: &Thread,
    out: &mut FeatureOutput,
) -> Result<Vec<ToolBody>, FeatureError> {
    let k = op_kernel(ctx);
    let sites = sites(ctx, t, out)?;
    let mut bodies: Vec<BodyId> = Vec::new();
    for s in &sites {
        if !bodies.contains(&s.body) {
            bodies.push(s.body);
        }
    }
    let mut tools = Vec::new();
    for b in bodies {
        let mine: Vec<&Site> = sites.iter().filter(|s| s.body == b).collect();
        tools.push(tool_of(ctx, k, &mine, vec![b], out)?);
    }
    Ok(tools)
}
