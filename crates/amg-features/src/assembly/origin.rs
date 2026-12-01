//! ASM-03: joint origins, frames on geometry (S06 §4, note §5.1).
//!
//! A [`JointOrigin`] names geometry of the component an occurrence path ends in ([`OriginAt`],
//! the Fusion keypoints) and how to align the frame on it ([`Align`]). [`origin_frame`]
//! resolves it inside a recompute, in that component's own space, so it never depends on
//! positions; [`origin_frame_in`] and [`keypoints`] do the same for tools, in world space.
//!
//! **Frame rule.** The origin and z come from the geometry:
//!
//! | `OriginAt` | origin | z |
//! |---|---|---|
//! | `Vertex` (B-rep vertex, sketch / construction / origin point) | the point | `z_hint`, else the sketch plane's normal, else +Z |
//! | `EdgeStart` / `EdgeMid` / `EdgeEnd` | the end, or the arc-length middle | circle / ellipse normal, line direction, else the tangent there |
//! | `CircleCenter` (circular or elliptic edge, sketch circle) | centre | the circle's normal |
//! | `FaceCenter` | planar: area centroid; cylinder / cone: the axis point in the middle of the face's axial extent; sphere / torus: centre; other: the face point nearest the centroid | outward normal (planar, other), axis (rotational), `z_hint` / +Z (sphere) |
//! | `AxisPoint` | the axis point at the start, middle or end of the face's axial extent (cylinder, cone); the centre (sphere, torus) | the axis |
//! | `PointOnFace` | the face at `uv` | the outward normal there |
//! | `Construction` | plane origin, axis point, point, joint-origin frame | normal, direction, `z_hint` / +Z, the frame's own axes |
//! | `ComponentOrigin` | 0 | +Z (the identity frame) |
//!
//! A B-rep circle or ellipse edge's normal is turned to the outward normal of an adjacent
//! planar face parallel to it, so the origin on a hole's rim points out of that face (Fusion).
//! x is the projection of the component's +X onto the plane ⊥ z, or of +Y if that is shorter
//! than 1e-6 (note §5.1); a construction frame keeps its own x. Then [`Align`] applies, in
//! this order: `x_axis` re-aims x along a straight edge or axis (projected), `flip` turns the
//! frame 180° about x, `angle` turns it about z, `offset` moves it along its final axes:
//! `F = F₀ · Rx(π if flip) · Rz(angle) · T(offset)`.
//!
//! References name geometry inside the leaf component directly: an `EntityRef::InContext`
//! is refused (the path says where it is), and a reference into another component is an
//! error.

use std::sync::Arc;

use amg_brep::geom::{Curve3, Surface};
use amg_brep::{BrepKernel, EdgeId, FaceId, Shape, SubKind, SubShape, TessQuality, VertexId};
use amg_core::{Dimension, Mat3, Plane, Point2, Point3, Tolerance, Transform, Vec3};
use amg_doc::naming::{self, Resolved, TopoKind, TopoRef};
use amg_doc::{
    BodyGeom, ComponentId, ConstructionGeom, ConstructionId, Dependency, Design, EntityRef,
    EvalBody, Evaluated, Expr, ExprSrc, FeatureError, OccPath, OccurrenceId, RecomputeCtx,
};
use amg_mesh::{FaceGroupId, IndexedMesh};
use serde::{Deserialize, Serialize};

use super::AsmPrepError;
use crate::construct::resolve::{InspectResolveError, resolve_in, resolve_input};
use crate::construct::{RefGeom, RefInput, ResolvedRef};
use crate::inspect::measure::{MeasureOpts, fit_plane_faces};

/// A frame (S06): see [`amg_doc::joints::Frame`].
pub use amg_doc::joints::Frame;

/// Shorter projections of +X fall back to +Y (note §5.1).
const X_RULE_MIN: f64 = 1e-6;
/// Sample count per edge when looking for a face's axial extent or an arc-length middle.
const EDGE_SAMPLES: u32 = 64;

/// A joint origin: a frame on geometry of the component `path` ends in.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointOrigin {
    /// Occurrence path from the joint's context component (from the root for tools) to the
    /// occurrence whose geometry is used; empty = the context component itself.
    pub path: OccPath,
    /// The snap.
    pub at: OriginAt,
    /// Re-orientation and offsets.
    #[serde(default)]
    pub align: Align,
    /// z for a point (the z of the frame the dialog picked it from), in the leaf component's
    /// space. Unused where the geometry gives z.
    #[serde(default)]
    pub z_hint: Option<Vec3>,
}

impl JointOrigin {
    /// An origin at `at` on the component `path` ends in, with no alignment.
    pub fn new(path: OccPath, at: OriginAt) -> JointOrigin {
        JointOrigin {
            path,
            at,
            align: Align::default(),
            z_hint: None,
        }
    }

    /// Every entity reference of the origin (the snap's and `align.x_axis`).
    pub fn refs(&self) -> Vec<&EntityRef> {
        let mut out = Vec::with_capacity(2);
        match &self.at {
            OriginAt::Vertex(e)
            | OriginAt::EdgeStart(e)
            | OriginAt::EdgeMid(e)
            | OriginAt::EdgeEnd(e)
            | OriginAt::CircleCenter(e)
            | OriginAt::FaceCenter(e)
            | OriginAt::AxisPoint { face: e, .. }
            | OriginAt::PointOnFace { face: e, .. } => out.push(e),
            OriginAt::Construction(_) | OriginAt::ComponentOrigin => {}
        }
        out.extend(self.align.x_axis.as_ref());
        out
    }

    /// What a feature reading this origin lists in `Feature::inputs`: the inner targets, never
    /// an occurrence, so moving an occurrence does not re-run it (note §4).
    pub fn dependencies(&self) -> Vec<Dependency> {
        let mut out: Vec<Dependency> = self
            .refs()
            .into_iter()
            .filter(|e| !matches!(e, EntityRef::Origin(_)))
            .map(|e| match e {
                EntityRef::Construction(c) => Dependency::Construction(*c),
                other => Dependency::Entity(other.clone()),
            })
            .collect();
        if let OriginAt::Construction(c) = &self.at {
            out.push(Dependency::Construction(*c));
        }
        out
    }

    /// The expressions (`align.angle`, then the offsets).
    pub fn exprs(&self) -> Vec<&Expr> {
        let mut out = vec![&self.align.angle];
        out.extend(self.align.offset.iter());
        out
    }

    /// The same, mutable, with their dimensions (they become model parameters).
    pub fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let Align { angle, offset, .. } = &mut self.align;
        let mut out = vec![(angle, Dimension::ANGLE)];
        out.extend(offset.iter_mut().map(|e| (e, Dimension::LENGTH)));
        out
    }

    /// Checks the data: no in-context references, no bodies or profiles, a finite hint.
    ///
    /// # Errors
    /// [`FeatureError::InvalidValue`] naming the field.
    pub fn validate(&self) -> Result<(), FeatureError> {
        let bad = |field, msg: &str| {
            Err(FeatureError::InvalidValue {
                field,
                msg: msg.to_owned(),
            })
        };
        for e in self.refs() {
            match e {
                EntityRef::InContext { .. } => {
                    return bad(
                        "at",
                        "an origin names geometry of its path's component directly, not in context",
                    );
                }
                EntityRef::Body(_) | EntityRef::Profile { .. } => {
                    return bad("at", "a body or profile gives no joint origin");
                }
                _ => {}
            }
        }
        if let OriginAt::PointOnFace { uv, .. } = &self.at
            && !uv.iter().all(|v| v.is_finite())
        {
            return bad("at", "face parameters must be finite");
        }
        if let Some(h) = self.z_hint
            && !(h.is_finite() && h.length() > 1e-12)
        {
            return bad("z_hint", "must be a finite, non-zero vector");
        }
        Ok(())
    }
}

/// Where on the geometry the origin sits (Fusion keypoints; note §5.1).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum OriginAt {
    /// A B-rep vertex, sketch point, construction or origin point.
    Vertex(EntityRef),
    /// The start of an edge or sketch curve (its parameter direction).
    EdgeStart(EntityRef),
    /// The arc-length middle of an edge or sketch curve.
    EdgeMid(EntityRef),
    /// The end of an edge or sketch curve.
    EdgeEnd(EntityRef),
    /// The centre of a circular or elliptic edge or sketch circle.
    CircleCenter(EntityRef),
    /// The centre of a face (see the module table).
    FaceCenter(EntityRef),
    /// A point on the axis of a rotational face.
    AxisPoint {
        /// The face (cylinder, cone, sphere, torus).
        face: EntityRef,
        /// Where along the face's axial extent.
        at: AxisPos,
    },
    /// A picked point on a B-rep face, stored as surface parameters.
    PointOnFace {
        /// The face.
        face: EntityRef,
        /// Surface parameters.
        uv: [f64; 2],
    },
    /// A construction plane, axis, point or joint origin of the leaf component.
    Construction(ConstructionId),
    /// The leaf component's origin (the identity frame).
    ComponentOrigin,
}

/// A position along a rotational face's axial extent.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AxisPos {
    /// The low end (along the axis direction).
    Start,
    /// The middle.
    Mid,
    /// The high end.
    End,
}

/// Re-orientation and offsets of a joint origin; the expressions become model parameters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Align {
    /// Turn the frame 180° about x.
    pub flip: bool,
    /// Rotation about z (angle).
    pub angle: Expr,
    /// Translation along the frame's x, y, z (lengths).
    pub offset: [Expr; 3],
    /// A straight edge or axis to aim x along (projected onto the plane ⊥ z).
    pub x_axis: Option<EntityRef>,
}

impl Default for Align {
    fn default() -> Align {
        let zero = |s: &str| Expr::Inline(ExprSrc(s.to_owned()));
        Align {
            flip: false,
            angle: zero("0 deg"),
            offset: [zero("0 mm"), zero("0 mm"), zero("0 mm")],
            x_axis: None,
        }
    }
}

// ---- sources ----------------------------------------------------------------------------

/// The state an origin is resolved against: a recompute (component space) or an evaluated
/// document (tools).
trait Source {
    fn design(&self) -> &Design;
    /// The component an empty path stands for.
    fn context(&self) -> ComponentId;
    fn topo(&self, r: &TopoRef) -> Result<Resolved, FeatureError>;
    fn body(&self, id: amg_doc::BodyId) -> Option<&Arc<EvalBody>>;
    fn construction(&self, id: ConstructionId) -> Option<ConstructionGeom>;
    /// A sketch, construction or origin reference through CON-03, in its component's space.
    fn other(&self, e: &EntityRef) -> Result<ResolvedRef, FeatureError>;
    fn kernel(&self) -> &dyn BrepKernel;
    fn tolerance(&self) -> Tolerance;
    fn value(&self, e: &Expr, dim: Dimension) -> Result<f64, FeatureError>;
    /// Marks a reference that failed (recompute only).
    fn highlight(&self, _e: &EntityRef) {}
}

struct InRecompute<'c, 'a> {
    ctx: &'c RecomputeCtx<'a>,
}

impl Source for InRecompute<'_, '_> {
    fn design(&self) -> &Design {
        self.ctx.design()
    }
    fn context(&self) -> ComponentId {
        self.ctx.context()
    }
    fn topo(&self, r: &TopoRef) -> Result<Resolved, FeatureError> {
        Ok(self.ctx.resolve(r)?)
    }
    fn body(&self, id: amg_doc::BodyId) -> Option<&Arc<EvalBody>> {
        self.ctx.before().body(id)
    }
    fn construction(&self, id: ConstructionId) -> Option<ConstructionGeom> {
        self.ctx.construction(id).ok().copied()
    }
    fn other(&self, e: &EntityRef) -> Result<ResolvedRef, FeatureError> {
        resolve_input(self.ctx, &RefInput::Ref(e.clone()))
    }
    fn kernel(&self) -> &dyn BrepKernel {
        self.ctx.kernel()
    }
    fn tolerance(&self) -> Tolerance {
        *self.ctx.tolerance()
    }
    fn value(&self, e: &Expr, dim: Dimension) -> Result<f64, FeatureError> {
        if dim == Dimension::ANGLE {
            self.ctx.eval_angle(e)
        } else {
            self.ctx.eval_length(e)
        }
    }
    fn highlight(&self, e: &EntityRef) {
        // CON-03 may have highlighted it already.
        if !self.ctx.highlights().contains(e) {
            self.ctx.highlight([e.clone()]);
        }
    }
}

struct InEvaluated<'a> {
    design: &'a Design,
    eval: &'a Evaluated,
}

impl Source for InEvaluated<'_> {
    fn design(&self) -> &Design {
        self.design
    }
    fn context(&self) -> ComponentId {
        self.design.root()
    }
    fn topo(&self, r: &TopoRef) -> Result<Resolved, FeatureError> {
        let tol = self.design.meta().tolerance;
        let found = naming::resolve(self.eval, naming::default_kernel(), &tol, r).result?;
        found
            .first()
            .copied()
            .ok_or(FeatureError::Resolve(amg_doc::ResolveError::NotFound {
                kind: r.kind,
                removed_by: None,
            }))
    }
    fn body(&self, id: amg_doc::BodyId) -> Option<&Arc<EvalBody>> {
        self.eval.body(id)
    }
    fn construction(&self, id: ConstructionId) -> Option<ConstructionGeom> {
        self.eval.construction(id).copied()
    }
    fn other(&self, e: &EntityRef) -> Result<ResolvedRef, FeatureError> {
        resolve_in(self.eval, self.design, &RefInput::Ref(e.clone())).map_err(|err| match err {
            InspectResolveError::Resolve(r) => FeatureError::Resolve(r),
            other => invalid("at", other.to_string()),
        })
    }
    fn kernel(&self) -> &dyn BrepKernel {
        naming::default_kernel()
    }
    fn tolerance(&self) -> Tolerance {
        self.design.meta().tolerance
    }
    fn value(&self, e: &Expr, dim: Dimension) -> Result<f64, FeatureError> {
        let prefs = &self.design.meta().default_units;
        Ok(self.design.params().resolve(e, dim, prefs)?.value)
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    FeatureError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

// ---- public entry points ----------------------------------------------------------------

/// Frame of `o` in the component space of the leaf of `o.path` (paths from the computing
/// feature's context). Reads no positions: the result depends only on the referenced
/// geometry and the expressions. A reference that fails is highlighted on the node.
///
/// # Errors
/// An invalid path, a reference that does not resolve or is in another component, geometry
/// the snap does not apply to, or a bad expression.
pub fn origin_frame(ctx: &RecomputeCtx<'_>, o: &JointOrigin) -> Result<Frame, FeatureError> {
    frame_of(&InRecompute { ctx }, o)
}

/// [`origin_frame`] for tool previews outside recompute: `o.path` is from the root and the
/// frame is in world space, through the solved placements of `eval`.
///
/// # Errors
/// [`AsmPrepError::Asm`] (`BadPath`) for an invalid path, [`AsmPrepError::Resolve`] for a
/// reference that does not resolve, [`AsmPrepError::Origin`] otherwise.
pub fn origin_frame_in(
    design: &Design,
    eval: &Evaluated,
    o: &JointOrigin,
) -> Result<Frame, AsmPrepError> {
    let src = InEvaluated { design, eval };
    let local = frame_of(&src, o).map_err(prep_error)?;
    let world = eval
        .world_transform(&o.path)
        .ok_or(AsmPrepError::Asm(amg_doc::joints::AsmError::BadPath))?;
    Ok(world * local)
}

/// The keypoints offered while hovering `e` on the occurrence `path` (from the root): every
/// snap that applies to it with its world frame (no alignment), in a fixed order: vertex;
/// edge start, middle, end and centre; face centre, axis start, middle and end.
pub fn keypoints(
    design: &Design,
    eval: &Evaluated,
    path: &[OccurrenceId],
    e: &EntityRef,
) -> Vec<(OriginAt, Frame)> {
    let candidates = [
        OriginAt::Vertex(e.clone()),
        OriginAt::EdgeStart(e.clone()),
        OriginAt::EdgeMid(e.clone()),
        OriginAt::EdgeEnd(e.clone()),
        OriginAt::CircleCenter(e.clone()),
        OriginAt::FaceCenter(e.clone()),
        OriginAt::AxisPoint {
            face: e.clone(),
            at: AxisPos::Start,
        },
        OriginAt::AxisPoint {
            face: e.clone(),
            at: AxisPos::Mid,
        },
        OriginAt::AxisPoint {
            face: e.clone(),
            at: AxisPos::End,
        },
    ];
    let src = InEvaluated { design, eval };
    let Some(world) = eval.world_transform(path) else {
        return Vec::new();
    };
    let Some(leaf) = leaf_of(design, design.root(), path) else {
        return Vec::new();
    };
    let Ok(pick) = pick_entity(&src, leaf, e) else {
        return Vec::new();
    };
    let tol = design.meta().tolerance;
    let mut out = Vec::new();
    for at in candidates {
        // Axis points of a sphere or torus all sit at the centre: offer the middle only.
        if let (OriginAt::AxisPoint { at: pos, .. }, Pick::Rotational { extent: None, .. }) =
            (&at, &pick)
            && *pos != AxisPos::Mid
        {
            continue;
        }
        if let Ok(f) = base_frame(&at, &pick, None, &tol) {
            out.push((at, world * f));
        }
    }
    out
}

fn prep_error(e: FeatureError) -> AsmPrepError {
    match e {
        FeatureError::Resolve(r) => AsmPrepError::Resolve(r),
        other => AsmPrepError::Origin(other.to_string()),
    }
}

// ---- resolution -------------------------------------------------------------------------

/// The component `path` ends in, starting at `from`.
fn leaf_of(design: &Design, from: ComponentId, path: &[OccurrenceId]) -> Option<ComponentId> {
    if !design.is_valid_path(from, path) {
        return None;
    }
    match path.last() {
        None => Some(from),
        Some(o) => design.occurrence(*o).map(|occ| occ.component),
    }
}

fn frame_of(src: &dyn Source, o: &JointOrigin) -> Result<Frame, FeatureError> {
    o.validate()?;
    let leaf = leaf_of(src.design(), src.context(), &o.path).ok_or_else(|| {
        invalid(
            "path",
            "the occurrence path does not lead down from the context component",
        )
    })?;
    let tol = src.tolerance();
    let base = match &o.at {
        OriginAt::ComponentOrigin => Transform::IDENTITY,
        OriginAt::Construction(c) => {
            check_component(src, leaf, &EntityRef::Construction(*c))?;
            let geom = src.construction(*c).ok_or_else(|| {
                FeatureError::MissingInput(Box::new(Dependency::Construction(*c)))
            })?;
            construction_frame(&geom, o.z_hint, &tol)?
        }
        OriginAt::PointOnFace { face, uv } => {
            point_on_face(src, leaf, face, *uv).inspect_err(|_| src.highlight(face))?
        }
        at => {
            let e = o.refs()[0];
            let pick = pick_entity(src, leaf, e).inspect_err(|_| src.highlight(e))?;
            base_frame(at, &pick, o.z_hint, &tol).inspect_err(|_| src.highlight(e))?
        }
    };
    align(src, leaf, base, &o.align, &tol)
}

/// Applies `x_axis`, `flip`, `angle` and `offset` (module docs).
fn align(
    src: &dyn Source,
    leaf: ComponentId,
    base: Frame,
    a: &Align,
    tol: &Tolerance,
) -> Result<Frame, FeatureError> {
    let mut f = base;
    if let Some(e) = &a.x_axis {
        let dir = match pick_entity(src, leaf, e).inspect_err(|_| src.highlight(e))? {
            Pick::Line { dir, .. } => dir,
            Pick::Edge {
                line: Some(dir), ..
            } => dir,
            Pick::Rotational { dir, .. } => dir,
            _ => {
                src.highlight(e);
                return Err(invalid(
                    "x_axis",
                    "the x-axis reference must be a straight edge or an axis",
                ));
            }
        };
        let z = f.matrix3.z_axis;
        let x = dir - z * z.dot(dir);
        if x.length() <= tol.angular.max(1e-9) {
            src.highlight(e);
            return Err(invalid("x_axis", "the x-axis reference is parallel to z"));
        }
        f = frame_from(f.translation, z, x.normalize());
    }
    if a.flip {
        f *= Transform::from_rotation_x(std::f64::consts::PI);
    }
    let angle = src.value(&a.angle, Dimension::ANGLE)?;
    let mut offset = Vec3::ZERO;
    for (i, e) in a.offset.iter().enumerate() {
        offset[i] = src.value(e, Dimension::LENGTH)?;
    }
    Ok(f * Transform::from_rotation_z(angle) * Transform::from_translation(offset))
}

/// The component an entity belongs to must be the leaf component.
fn check_component(src: &dyn Source, leaf: ComponentId, e: &EntityRef) -> Result<(), FeatureError> {
    let design = src.design();
    let owner = |f: amg_doc::FeatureId| design.timeline().node(f).map(|(_, n)| n.context);
    let comp = match e {
        EntityRef::SketchCurve { sketch, .. } | EntityRef::SketchPoint { sketch, .. } => {
            owner(sketch.0)
        }
        EntityRef::Construction(c) => owner(c.0),
        _ => return Ok(()),
    };
    match comp {
        Some(c) if c != leaf => Err(invalid(
            "at",
            format!("the reference is in component {c}, not in the one the path ends in ({leaf})"),
        )),
        _ => Ok(()),
    }
}

/// Geometry of a picked entity, in its component's space, with what the snaps need.
#[derive(Debug)]
enum Pick {
    Point {
        p: Point3,
        normal: Option<Vec3>,
    },
    /// An infinite line (construction or origin axis).
    Line {
        point: Point3,
        dir: Vec3,
    },
    Edge {
        start: (Point3, Vec3),
        mid: (Point3, Vec3),
        end: (Point3, Vec3),
        /// Centre and normal of a circle or ellipse.
        circle: Option<(Point3, Vec3)>,
        /// Direction of a straight edge.
        line: Option<Vec3>,
    },
    Plane {
        /// Area centroid (faces) or the plane origin.
        center: Point3,
        normal: Vec3,
    },
    Rotational {
        point: Point3,
        dir: Vec3,
        /// Axial extent `(lo, hi)` from `point` along `dir`; `None` for spheres and tori
        /// (the centre is `point`).
        extent: Option<(f64, f64)>,
    },
    Surface {
        point: Point3,
        normal: Vec3,
    },
    Frame(Transform),
}

fn pick_entity(src: &dyn Source, leaf: ComponentId, e: &EntityRef) -> Result<Pick, FeatureError> {
    match e {
        EntityRef::Topo(t) => {
            let found = src.topo(t)?;
            let body = src.body(found.body).ok_or_else(|| {
                FeatureError::MissingInput(Box::new(Dependency::Body(found.body)))
            })?;
            if body.component != leaf {
                return Err(invalid(
                    "at",
                    format!(
                        "the reference is on a body of component {}, not of the one the path ends in ({leaf})",
                        body.component
                    ),
                ));
            }
            pick_topo(src, &body.geom, found.kind, found.index)
        }
        EntityRef::Construction(c) => {
            check_component(src, leaf, e)?;
            let geom = src.construction(*c).ok_or_else(|| {
                FeatureError::MissingInput(Box::new(Dependency::Construction(*c)))
            })?;
            Ok(match geom {
                ConstructionGeom::Plane(p) => Pick::Plane {
                    center: p.origin,
                    normal: p.normal.get(),
                },
                ConstructionGeom::Axis(l) => Pick::Line {
                    point: l.point,
                    dir: l.dir.get(),
                },
                ConstructionGeom::Point(p) => Pick::Point { p, normal: None },
                ConstructionGeom::Frame(f) => Pick::Frame(f),
            })
        }
        other => {
            check_component(src, leaf, other)?;
            let r = src.other(other)?;
            pick_ref(&r)
        }
    }
}

/// A CON-03 result (sketch entities, origin entities).
fn pick_ref(r: &ResolvedRef) -> Result<Pick, FeatureError> {
    let plane_normal = r.context_plane.map(|p| p.normal.get());
    Ok(match &r.geom {
        RefGeom::Point(p) => Pick::Point {
            p: *p,
            normal: plane_normal,
        },
        RefGeom::Line(l) => Pick::Line {
            point: l.point,
            dir: l.dir.get(),
        },
        RefGeom::Segment(s) => {
            let dir = (s.b - s.a).normalize();
            Pick::Edge {
                start: (s.a, dir),
                mid: ((s.a + s.b) * 0.5, dir),
                end: (s.b, dir),
                circle: None,
                line: Some(dir),
            }
        }
        RefGeom::Circle {
            center,
            normal,
            radius,
            arc,
        } => {
            let frame = Plane::from_normal(*center, *normal);
            let (t0, t1) = arc.unwrap_or((0.0, std::f64::consts::TAU));
            let at = |t: f64| {
                let p = frame.to_world(Point2::new(radius * t.cos(), radius * t.sin()));
                let d = frame.x.get() * -t.sin() + frame.y.get() * t.cos();
                (p, d)
            };
            Pick::Edge {
                start: at(t0),
                mid: at(0.5 * (t0 + t1)),
                end: at(t1),
                circle: Some((*center, normal.get())),
                line: None,
            }
        }
        RefGeom::Curve(c) => {
            let (t0, t1) = c.range();
            let at = |t: f64| (c.eval(t), c.d1(t).normalize_or_zero());
            let mid = c.param_at_length(0.5 * c.length());
            Pick::Edge {
                start: at(t0),
                mid: at(mid),
                end: at(t1),
                circle: None,
                line: None,
            }
        }
        RefGeom::Plane(p) => Pick::Plane {
            center: p.origin,
            normal: p.normal.get(),
        },
        other => {
            return Err(invalid(
                "at",
                format!("a {} gives no joint origin here", other.kind_name()),
            ));
        }
    })
}

fn brep_of(geom: &BodyGeom) -> Result<&Shape, FeatureError> {
    match geom {
        BodyGeom::Solid(s) => s
            .brep()
            .ok_or_else(|| invalid("at", "the body has no B-rep geometry")),
        _ => Err(invalid(
            "at",
            "only solid bodies have faces, edges and vertices",
        )),
    }
}

fn kernel_err(e: impl std::fmt::Display) -> FeatureError {
    FeatureError::Kernel(e.to_string())
}

fn pick_topo(
    src: &dyn Source,
    geom: &BodyGeom,
    kind: TopoKind,
    index: u32,
) -> Result<Pick, FeatureError> {
    if kind == TopoKind::FaceGroup {
        let BodyGeom::Mesh(mesh) = geom else {
            return Err(invalid("at", "a face group belongs to a mesh body"));
        };
        return mesh_group(mesh, FaceGroupId(index));
    }
    let shape = brep_of(geom)?;
    let sub = kind
        .sub_kind()
        .ok_or_else(|| invalid("at", "unsupported sub-entity"))?;
    if index >= shape.count(sub) {
        return Err(invalid("at", format!("{sub:?} {index} does not exist")));
    }
    match sub {
        SubKind::Vertex => Ok(Pick::Point {
            p: shape.vertex_point(VertexId(index)),
            normal: None,
        }),
        SubKind::Edge => brep_edge(src.kernel(), shape, EdgeId(index)),
        SubKind::Face => brep_face(src.kernel(), shape, FaceId(index)),
    }
}

/// A planar mesh face group: its area centroid and outward (area-weighted) normal.
fn mesh_group(mesh: &IndexedMesh, group: FaceGroupId) -> Result<Pick, FeatureError> {
    let faces: Vec<amg_mesh::FaceId> = mesh.groups.faces_of(group).collect();
    let fit = fit_plane_faces(mesh, &faces)
        .ok_or_else(|| invalid("at", format!("face group {} is empty", group.0)))?;
    let limit = MeasureOpts::default().planar_tolerance;
    if fit.max_deviation > limit {
        return Err(invalid("at", "the face group is not planar"));
    }
    Ok(Pick::Plane {
        center: fit.plane.origin,
        normal: fit.plane.normal.get(),
    })
}

/// `n` turned to the outward normal of a planar face next to edge `e` that is parallel to it.
fn rim_normal(shape: &Shape, e: EdgeId, n: Vec3) -> Vec3 {
    for &f in shape.edge_faces(e) {
        if let Surface::Plane(p) = shape.surface(f) {
            let out = if shape.face_reversed(f) {
                -p.normal.get()
            } else {
                p.normal.get()
            };
            if out.dot(n).abs() > 1.0 - 1e-9 {
                return out;
            }
        }
    }
    n
}

/// Points of edge `e` along its parameter range (end points included).
fn edge_points(
    kernel: &dyn BrepKernel,
    shape: &Shape,
    e: EdgeId,
) -> Result<Vec<Point3>, FeatureError> {
    if let Some((c, t0, t1)) = shape.curve(e)
        && let Some(pts) = (0..=EDGE_SAMPLES)
            .map(|i| c.point_at(t0 + (t1 - t0) * f64::from(i) / f64::from(EDGE_SAMPLES)))
            .collect::<Option<Vec<_>>>()
    {
        return Ok(pts);
    }
    kernel
        .tessellate_edge(shape, e, &TessQuality::export())
        .map_err(kernel_err)
}

/// The point at half the length of a polyline, and the direction there.
fn polyline_mid(pts: &[Point3]) -> (Point3, Vec3) {
    let total: f64 = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
    let mut left = 0.5 * total;
    for w in pts.windows(2) {
        let len = w[0].distance(w[1]);
        if len >= left && len > 0.0 {
            let d = (w[1] - w[0]) / len;
            return (w[0] + d * left, d);
        }
        left -= len;
    }
    let last = pts.last().copied().unwrap_or(Point3::ZERO);
    (last, Vec3::ZERO)
}

fn brep_edge(kernel: &dyn BrepKernel, shape: &Shape, e: EdgeId) -> Result<Pick, FeatureError> {
    let ends = kernel.edge_ends(shape, e).map_err(kernel_err)?;
    let start = (ends.p0, ends.t0.get());
    let end = (ends.p1, ends.t1.get());
    let curve = shape.curve(e);
    match curve {
        Some((Curve3::Line { dir, .. }, _, _)) => {
            let d = dir.get();
            Ok(Pick::Edge {
                start,
                mid: ((ends.p0 + ends.p1) * 0.5, d),
                end,
                circle: None,
                line: Some(d),
            })
        }
        Some((Curve3::Circle { frame, radius }, t0, t1)) => {
            let n = rim_normal(shape, e, frame.normal.get());
            let t = 0.5 * (t0 + t1);
            let mid = frame.to_world(Point2::new(radius * t.cos(), radius * t.sin()));
            let tangent = frame.x.get() * -t.sin() + frame.y.get() * t.cos();
            Ok(Pick::Edge {
                start,
                mid: (mid, tangent),
                end,
                circle: Some((frame.origin, n)),
                line: None,
            })
        }
        Some((Curve3::Ellipse { frame, .. }, _, _)) => {
            let n = rim_normal(shape, e, frame.normal.get());
            let pts = edge_points(kernel, shape, e)?;
            Ok(Pick::Edge {
                start,
                mid: polyline_mid(&pts),
                end,
                circle: Some((frame.origin, n)),
                line: None,
            })
        }
        _ => {
            let pts = edge_points(kernel, shape, e)?;
            Ok(Pick::Edge {
                start,
                mid: polyline_mid(&pts),
                end,
                circle: None,
                line: None,
            })
        }
    }
}

/// `(lo, hi)` of the face's boundary projected on the axis through `point` along `dir`.
fn axial_extent(
    kernel: &dyn BrepKernel,
    shape: &Shape,
    f: FaceId,
    point: Point3,
    dir: Vec3,
) -> Result<(f64, f64), FeatureError> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &e in shape.face_edges(f) {
        for p in edge_points(kernel, shape, e)? {
            let s = dir.dot(p - point);
            lo = lo.min(s);
            hi = hi.max(s);
        }
    }
    if lo > hi {
        return Err(invalid("at", "the face has no boundary"));
    }
    Ok((lo, hi))
}

fn brep_face(kernel: &dyn BrepKernel, shape: &Shape, f: FaceId) -> Result<Pick, FeatureError> {
    let surface = shape.surface(f);
    match surface {
        Surface::Plane(p) => {
            let normal = if shape.face_reversed(f) {
                -p.normal.get()
            } else {
                p.normal.get()
            };
            let centroid = kernel
                .sub_geom(
                    shape,
                    SubShape {
                        kind: SubKind::Face,
                        index: f.0,
                    },
                )
                .map_err(kernel_err)?
                .centroid;
            Ok(Pick::Plane {
                center: p.project(centroid),
                normal,
            })
        }
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
            let dir = frame.normal.get();
            let extent = axial_extent(kernel, shape, f, frame.origin, dir)?;
            Ok(Pick::Rotational {
                point: frame.origin,
                dir,
                extent: Some(extent),
            })
        }
        Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => Ok(Pick::Rotational {
            point: frame.origin,
            dir: frame.normal.get(),
            extent: None,
        }),
        _ => {
            let centroid = kernel
                .sub_geom(
                    shape,
                    SubShape {
                        kind: SubKind::Face,
                        index: f.0,
                    },
                )
                .map_err(kernel_err)?
                .centroid;
            let (uv, point) = kernel
                .project_point_on_face(shape, f, centroid)
                .map_err(kernel_err)?;
            let sp = kernel.eval_surface(shape, f, uv).map_err(kernel_err)?;
            Ok(Pick::Surface {
                point,
                normal: sp.normal.get(),
            })
        }
    }
}

fn point_on_face(
    src: &dyn Source,
    leaf: ComponentId,
    face: &EntityRef,
    uv: [f64; 2],
) -> Result<Frame, FeatureError> {
    let EntityRef::Topo(t) = face else {
        return Err(invalid("at", "a point on a face needs a B-rep face"));
    };
    let found = src.topo(t)?;
    let body = src
        .body(found.body)
        .ok_or_else(|| FeatureError::MissingInput(Box::new(Dependency::Body(found.body))))?;
    if body.component != leaf {
        return Err(invalid(
            "at",
            "the face is not on a body of the component the path ends in",
        ));
    }
    let shape = brep_of(&body.geom)?;
    if found.kind != TopoKind::Face || found.index >= shape.count(SubKind::Face) {
        return Err(invalid("at", "a point on a face needs a B-rep face"));
    }
    let sp = src
        .kernel()
        .eval_surface(shape, FaceId(found.index), Point2::new(uv[0], uv[1]))
        .map_err(kernel_err)?;
    Ok(x_rule_frame(sp.point, sp.normal.get()))
}

// ---- frames -----------------------------------------------------------------------------

/// The frame with origin `p`, axis `z` (unit) and x (unit, ⊥ z).
fn frame_from(p: Point3, z: Vec3, x: Vec3) -> Frame {
    Transform::from_mat3_translation(Mat3::from_cols(x, z.cross(x), z), p)
}

/// The note §5.1 x rule: +X projected onto the plane ⊥ z, else +Y.
fn x_rule_frame(p: Point3, z: Vec3) -> Frame {
    let z = z.normalize();
    let proj = |v: Vec3| v - z * z.dot(v);
    let x = proj(Vec3::X);
    let x = if x.length() >= X_RULE_MIN {
        x
    } else {
        proj(Vec3::Y)
    };
    frame_from(p, z, x.normalize())
}

fn construction_frame(
    geom: &ConstructionGeom,
    hint: Option<Vec3>,
    _tol: &Tolerance,
) -> Result<Frame, FeatureError> {
    Ok(match geom {
        ConstructionGeom::Plane(p) => x_rule_frame(p.origin, p.normal.get()),
        ConstructionGeom::Axis(l) => x_rule_frame(l.point, l.dir.get()),
        ConstructionGeom::Point(p) => x_rule_frame(*p, hint.unwrap_or(Vec3::Z)),
        ConstructionGeom::Frame(f) => *f,
    })
}

/// The frame of snap `at` on `pick`, before alignment.
fn base_frame(
    at: &OriginAt,
    pick: &Pick,
    hint: Option<Vec3>,
    tol: &Tolerance,
) -> Result<Frame, FeatureError> {
    let wrong = |what: &str| -> Result<Frame, FeatureError> {
        Err(invalid("at", format!("{what} (got {})", pick.name())))
    };
    match (at, pick) {
        (OriginAt::Vertex(_), Pick::Point { p, normal }) => {
            Ok(x_rule_frame(*p, hint.or(*normal).unwrap_or(Vec3::Z)))
        }
        // A joint origin (construction frame) keeps its own axes.
        (OriginAt::Vertex(_) | OriginAt::FaceCenter(_), Pick::Frame(f)) => Ok(*f),
        (OriginAt::Vertex(_), _) => wrong("a vertex origin needs a vertex or point"),
        (
            OriginAt::EdgeStart(_) | OriginAt::EdgeMid(_) | OriginAt::EdgeEnd(_),
            Pick::Edge {
                start,
                mid,
                end,
                circle,
                line,
            },
        ) => {
            let (p, tangent) = match at {
                OriginAt::EdgeStart(_) => *start,
                OriginAt::EdgeMid(_) => *mid,
                _ => *end,
            };
            let z = circle.map(|(_, n)| n).or(*line).unwrap_or(tangent);
            if z.length() <= tol.linear {
                return wrong("the edge has no direction there");
            }
            Ok(x_rule_frame(p, z))
        }
        // An infinite axis has no ends: every edge snap is its stored point.
        (
            OriginAt::EdgeStart(_) | OriginAt::EdgeMid(_) | OriginAt::EdgeEnd(_),
            Pick::Line { point, dir },
        ) => Ok(x_rule_frame(*point, *dir)),
        (OriginAt::EdgeStart(_) | OriginAt::EdgeMid(_) | OriginAt::EdgeEnd(_), _) => {
            wrong("an edge origin needs an edge or curve")
        }
        (
            OriginAt::CircleCenter(_),
            Pick::Edge {
                circle: Some((c, n)),
                ..
            },
        ) => Ok(x_rule_frame(*c, *n)),
        (OriginAt::CircleCenter(_), _) => {
            wrong("a centre origin needs a circular or elliptic edge")
        }
        (OriginAt::FaceCenter(_), Pick::Plane { center, normal }) => {
            Ok(x_rule_frame(*center, *normal))
        }
        (OriginAt::FaceCenter(_), Pick::Surface { point, normal }) => {
            Ok(x_rule_frame(*point, *normal))
        }
        (OriginAt::FaceCenter(_), Pick::Rotational { .. }) => axis_frame(pick, AxisPos::Mid, hint),
        (OriginAt::FaceCenter(_), _) => wrong("a face-centre origin needs a face or plane"),
        (OriginAt::AxisPoint { at: pos, .. }, Pick::Rotational { .. }) => {
            axis_frame(pick, *pos, hint)
        }
        (OriginAt::AxisPoint { .. }, _) => {
            wrong("an axis origin needs a cylinder, cone, sphere or torus face")
        }
        (
            OriginAt::Construction(_) | OriginAt::ComponentOrigin | OriginAt::PointOnFace { .. },
            _,
        ) => wrong("not a picked-entity origin"),
    }
}

/// A point on a rotational face's axis.
fn axis_frame(pick: &Pick, pos: AxisPos, hint: Option<Vec3>) -> Result<Frame, FeatureError> {
    let Pick::Rotational { point, dir, extent } = pick else {
        return Err(invalid("at", "not a rotational face"));
    };
    match extent {
        Some((lo, hi)) => {
            let s = match pos {
                AxisPos::Start => *lo,
                AxisPos::Mid => 0.5 * (lo + hi),
                AxisPos::End => *hi,
            };
            Ok(x_rule_frame(*point + *dir * s, *dir))
        }
        // A sphere has no axis of its own: the hint, else +Z; a torus uses its axis. Both
        // are centred.
        None => Ok(x_rule_frame(*point, hint.unwrap_or(*dir))),
    }
}

impl Pick {
    fn name(&self) -> &'static str {
        match self {
            Pick::Point { .. } => "a point",
            Pick::Line { .. } => "an axis",
            Pick::Edge { .. } => "an edge",
            Pick::Plane { .. } => "a plane",
            Pick::Rotational { .. } => "a rotational face",
            Pick::Surface { .. } => "a face",
            Pick::Frame(_) => "a joint origin",
        }
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]
    use super::*;

    #[test]
    fn the_x_rule_projects_x_and_falls_back_to_y() {
        let f = x_rule_frame(Point3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, 2.0));
        assert_eq!(f.matrix3.x_axis, Vec3::X);
        assert_eq!(f.matrix3.y_axis, Vec3::Y);
        assert_eq!(f.translation, Point3::new(1.0, 2.0, 3.0));
        let f = x_rule_frame(Point3::ZERO, Vec3::NEG_X);
        assert_eq!(f.matrix3.x_axis, Vec3::Y);
        assert_eq!(f.matrix3.y_axis, Vec3::NEG_X.cross(Vec3::Y));
        let tilted = Vec3::new(1.0, 0.0, 1.0).normalize();
        let f = x_rule_frame(Point3::ZERO, tilted);
        assert!((f.matrix3.x_axis - Vec3::new(1.0, 0.0, -1.0).normalize()).length() < 1e-15);
        assert!((f.matrix3.determinant() - 1.0).abs() < 1e-15);
    }

    #[test]
    fn polyline_middle_is_at_half_length() {
        let pts = [
            Point3::ZERO,
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 4.0, 0.0),
        ];
        let (p, d) = polyline_mid(&pts);
        assert_eq!(p, Point3::new(2.0, 1.0, 0.0));
        assert_eq!(d, Vec3::Y);
    }

    #[test]
    fn validation_refuses_in_context_refs_and_bad_hints() {
        let inner = EntityRef::Origin(amg_doc::OriginItem::Point);
        let mut o = JointOrigin::new(
            vec![],
            OriginAt::Vertex(EntityRef::InContext {
                path: vec![OccurrenceId(1)],
                target: Box::new(inner.clone()),
            }),
        );
        assert!(o.validate().is_err());
        o.at = OriginAt::Vertex(inner);
        assert!(o.validate().is_ok());
        o.z_hint = Some(Vec3::ZERO);
        assert!(o.validate().is_err());
    }
}
