//! `solid.emboss` (S04, SOL-26): sketch profiles and text raised from (emboss) or sunk into
//! (deboss) a face of a solid by a depth, joined to or cut from the face's body.
//!
//! - **Planar faces.** The profiles are moved along the face normal onto the face (their sketch
//!   must be parallel to it) and extruded by the depth: outwards and joined (emboss), or
//!   inwards and cut (deboss). Project and wrap are the same on a plane.
//! - **Cylinders and cones** (`wrap`): the sketch (parallel to the axis) is unrolled onto the
//!   face, keeping lengths: arc length around the axis, and on a cone the isometric
//!   development. `Project` places it along the sketch normal instead. The solid lies between
//!   the face's surface and its offset by the depth (`wrap` module).
//! - **Placement.** `angle` turns the profiles about their centre (counter-clockwise seen from
//!   outside the face), then `offset` moves them: horizontally (along the sketch x on a plane,
//!   around the axis on cylinders and cones) and vertically (sketch y; along the axis).
//! - **Other faces** (spheres, tori, B-splines) fail with
//!   `NotYet { what: "emboss on freeform faces" }`.
//! - **Naming** (naming note §5.2, the emboss row): `Lateral#0` per glyph curve (from the
//!   sketch curve, as in an extrude), `EmbossFloor#0` the face at the depth (the top of an
//!   emboss, the floor of a deboss) and `StartCap#0` the one on the face (gone after the body
//!   operation), both from `Region(p)`. Depth, angle and offsets don't change names.

pub(crate) mod dialog;
mod wrap;

use amg_brep::geom::{CurveSeg, Surface};
use amg_brep::{
    BrepKernel, FaceId, OpResult, OpRole, PrismExtent, PrismOpts, Relation, Shape, SubKind,
};
use amg_core::{Dir3, Plane, Point2, Point3, Transform, Vec3};
use amg_doc::naming::{NameSource, OperandNaming, Role};
use amg_doc::{
    BodyId, BodyNaming, Dependency, Dim, EntityRef, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, SetPolicy, TopoKind, TopoRef, register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{
    BodyOp, OpTarget, SolidTool, ToolBody, apply_body_op, finish_naming, input_solid, op_kernel,
    resolve_subs, with_job,
};
use super::error::{SolidError, kerr};
use super::extrude::{compound_of, fuse_group};
use super::profile::{
    ProfileFace, ProfileSource, cap_source, face_edge_source, profile_faces, tag_source,
};
use super::sweep::{edge_sources, profile_loops};
use wrap::{Developable, Mapping};

/// Raise or sink.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum EmbossKind {
    /// Raised by the depth, joined to the face's body.
    #[default]
    Emboss,
    /// Sunk by the depth, cut from the face's body.
    Deboss,
}

/// How the profiles reach a curved face.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum EmbossPlacement {
    /// Along the sketch normal.
    Project,
    /// Unrolled onto the face (lengths kept).
    #[default]
    Wrap,
}

/// `solid.emboss`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Emboss {
    /// Profile regions (sketch regions, text glyphs) or planar faces.
    pub profiles: Vec<EntityRef>,
    /// The face to emboss: planar, cylindrical or conical (`None` until picked: compute then
    /// asks for it).
    #[serde(default)]
    pub face: Option<TopoRef>,
    /// Depth, mm (> 0).
    pub depth: Expr,
    /// Emboss or deboss.
    #[serde(default)]
    pub kind: EmbossKind,
    /// Project or wrap (curved faces).
    #[serde(default)]
    pub placement: EmbossPlacement,
    /// Rotation of the profiles about their centre.
    pub angle: Expr,
    /// Horizontal and vertical distance.
    pub offset: [Expr; 2],
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// The resolved target face.
struct Target {
    body: BodyId,
    surface: Surface,
    /// A point of the face's surface and the face's outward normal there.
    probe: Point3,
    outward: Vec3,
}

/// The evaluated placement of the profiles.
#[derive(Copy, Clone, Debug)]
struct Place {
    depth: f64,
    angle: f64,
    offset: [f64; 2],
    /// The profiles' centre (on their sketch plane).
    centre: Point3,
}

/// One face of a built emboss solid, before sewing.
struct Part {
    face: Shape,
    role: Role,
    source: Option<NameSource>,
}

impl Emboss {
    /// An emboss (or deboss) of `profiles` on `face` by `depth` (an expression such as
    /// `"1 mm"`), wrapped, unturned and unmoved.
    pub fn new(profiles: Vec<EntityRef>, face: TopoRef, depth: &str, kind: EmbossKind) -> Emboss {
        Emboss {
            profiles,
            face: Some(face),
            depth: inline(depth),
            kind,
            placement: EmbossPlacement::Wrap,
            angle: inline("0 deg"),
            offset: [inline("0 mm"), inline("0 mm")],
        }
    }

    fn target(&self, ctx: &RecomputeCtx<'_>) -> Result<Target, FeatureError> {
        let Some(r) = &self.face else {
            return Err(invalid("face", "select the face to emboss"));
        };
        if r.kind != TopoKind::Face {
            return Err(invalid("face", "select a face"));
        }
        let groups = resolve_subs(ctx, std::slice::from_ref(r), SetPolicy::AllOrError)?;
        let [(body, subs)] = groups.as_slice() else {
            return Err(invalid("face", "select one face"));
        };
        let [(sub, _)] = subs.as_slice() else {
            return Err(invalid("face", "select one face"));
        };
        if sub.kind != SubKind::Face {
            return Err(invalid("face", "select a face"));
        }
        let (shape, _) = input_solid(ctx, *body)?;
        let face = FaceId(sub.index);
        let surface = shape.surface(face);
        let [u0, u1, v0, v1] = shape.face_uv_bounds(face);
        let at = op_kernel(ctx)
            .eval_surface(shape, face, Point2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1)))
            .map_err(kerr)?;
        Ok(Target {
            body: *body,
            surface,
            probe: at.point,
            outward: at.normal.get(),
        })
    }

    fn place(&self, ctx: &RecomputeCtx<'_>, faces: &[ProfileFace]) -> Result<Place, FeatureError> {
        let depth = ctx.eval_length(&self.depth)?;
        if !(depth.is_finite() && depth > ctx.tolerance().linear) {
            return Err(invalid("depth", "the depth must be larger than zero"));
        }
        let angle = ctx.eval_angle(&self.angle)?;
        let h = ctx.eval_length(&self.offset[0])?;
        let v = ctx.eval_length(&self.offset[1])?;
        if !(angle.is_finite() && h.is_finite() && v.is_finite()) {
            return Err(invalid("angle", "the placement values must be finite"));
        }
        let first = faces
            .first()
            .ok_or_else(|| invalid("profiles", "select at least one profile"))?;
        let mut bbox = first.face.bbox();
        for f in &faces[1..] {
            bbox = bbox.union(&f.face.bbox());
        }
        Ok(Place {
            depth,
            angle,
            offset: [h, v],
            centre: first.plane.project(bbox.center()),
        })
    }

    /// The body operation on the face's body.
    fn op_target(&self, body: BodyId) -> OpTarget {
        OpTarget {
            op: match self.kind {
                EmbossKind::Emboss => BodyOp::Join,
                EmbossKind::Deboss => BodyOp::Cut,
            },
            participants: vec![body],
        }
    }
}

/// The names of the prism of `f` (naming note §5.2): laterals from the profile edge tags, the
/// start cap (on the face) `StartCap#0`, the end cap `EmbossFloor#0`.
fn name_prism(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    r: &OpResult,
    out: &mut FeatureOutput,
) -> Result<BodyNaming, FeatureError> {
    let mut b = ctx.naming_builder();
    b.from_history(&[(0, OperandNaming::Tagged(&f.edge_tags))], &r.history);
    for (_, tag) in &f.edge_tags {
        let src = match &f.source {
            ProfileSource::Region { sketch, .. } => Some(tag_source(*sketch, *tag)),
            ProfileSource::Face { body, .. } => face_edge_source(ctx, *body, *tag),
            ProfileSource::Wall(_) => None,
        };
        if let Some(src) = src {
            b.tag(*tag, src);
        }
    }
    let cap = cap_source(ctx, f)?;
    for (sub, role) in &r.history.roles {
        let role = match role {
            OpRole::StartCap => Role::new("StartCap", 0),
            OpRole::EndCap => Role::new("EmbossFloor", 0),
            _ => continue,
        };
        if sub.kind == SubKind::Face {
            b.generated(TopoKind::Face, sub.index, role, Some(cap.clone()));
        }
    }
    finish_naming(b, k, &r.shape, out)
}

/// The emboss solid of `f` on the plane `plane` (outward normal `n_out`).
#[allow(clippy::too_many_arguments, reason = "one profile of one emboss")]
fn planar_solid(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    kind: EmbossKind,
    place: &Place,
    plane: &Plane,
    n_out: Vec3,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let c = place.centre;
    let turn = Transform::from_translation(c)
        * Transform::from_axis_angle(n_out, place.angle)
        * Transform::from_translation(-c);
    let shift = f.plane.x.get() * place.offset[0] + f.plane.y.get() * place.offset[1];
    let drop = n_out * n_out.dot(plane.origin - c);
    let t = Transform::from_translation(shift + drop) * turn;
    let face = f.face.transformed(&t).map_err(kerr)?;
    let dir = match kind {
        EmbossKind::Emboss => n_out,
        EmbossKind::Deboss => -n_out,
    };
    let r = with_job(ctx, |job| {
        k.prism(
            &face,
            &PrismExtent::Vector(dir * place.depth),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            job,
        )
    })
    .map_err(kerr)?;
    let naming = name_prism(ctx, k, f, &r, out)?;
    Ok((r.shape, naming))
}

/// The emboss solid of `f` on a cylinder or cone.
fn developed_solid(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    f: &ProfileFace,
    kind: EmbossKind,
    place: &Place,
    dev: &Developable,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let (_, loops) = profile_loops(f)?;
    let sources = edge_sources(ctx, f);
    let cap_src = cap_source(ctx, f)?;
    // Sketch coordinates after the turn (about the outward normal) and the offsets.
    let c = dev.sketch_uv(place.centre);
    let turn = place.angle * dev.turn_sign();
    let (sin, cos) = turn.sin_cos();
    let to_sketch = |p: Point3| -> Point2 {
        let d = dev.sketch_uv(p) - c;
        c + Point2::new(d.x * cos - d.y * sin, d.x * sin + d.y * cos)
            + Point2::new(place.offset[0], place.offset[1])
    };
    // Offsets of the two surfaces; index `on` is the one on the face.
    let (ws, on) = match kind {
        EmbossKind::Emboss => ([0.0, place.depth], 0),
        EmbossKind::Deboss => ([-place.depth, 0.0], 1),
    };
    let surfaces = [dev.surface(ws[0])?, dev.surface(ws[1])?];
    let mut parts: Vec<Part> = Vec::new();
    let mut caps: [Vec<Vec<CurveSeg>>; 2] = [Vec::new(), Vec::new()];
    for chain in &loops {
        let mut ring: [Vec<CurveSeg>; 2] = [Vec::new(), Vec::new()];
        for s in &chain.segs {
            ctx.check_cancelled()?;
            let tag = s.seg.tag;
            let pair = wrap::fit_pair(dev, &to_sketch, &s.seg, ws)?;
            parts.push(Part {
                face: wrap::side(k, &wrap::ruled(&pair[0], &pair[1]))?,
                role: Role::new("Lateral", 0),
                source: sources
                    .iter()
                    .find(|(e, _)| u64::from(e.0) == tag.0)
                    .map(|(_, src)| src.clone()),
            });
            for j in 0..2 {
                ring[j].push(wrap::seg_of(&pair[j], tag));
            }
        }
        let [a, b] = ring;
        caps[0].push(a);
        caps[1].push(b);
    }
    for (j, loops) in caps.into_iter().enumerate() {
        let role = if j == on {
            Role::new("StartCap", 0)
        } else {
            Role::new("EmbossFloor", 0)
        };
        parts.push(Part {
            face: wrap::cap(k, &surfaces[j], loops)?,
            role,
            source: Some(cap_src.clone()),
        });
    }
    let shapes: Vec<Shape> = parts.iter().map(|p| p.face.clone()).collect();
    let r =
        with_job(ctx, |job| k.sew(&shapes, &wrap::sew_opts(), job)).map_err(|e| match kerr(e) {
            FeatureError::Kernel(m) => FeatureError::Kernel(format!(
                "{m}. The emboss solid could not be closed; check that the profile has no \
                 self-intersections and fits on the face."
            )),
            other => other,
        })?;
    if r.shape.solids().is_empty() {
        return Err(FeatureError::Kernel(
            "the emboss solid could not be closed".into(),
        ));
    }
    let mut b = ctx.naming_builder();
    for (input, rel) in &r.history.entries {
        if input.sub.kind != SubKind::Face {
            continue;
        }
        let Some(part) = parts.get(usize::from(input.operand)) else {
            continue;
        };
        let outs: Vec<u32> = match rel {
            Relation::Modified(o) | Relation::Generated(o) => o
                .iter()
                .filter(|s| s.kind == SubKind::Face)
                .map(|s| s.index)
                .collect(),
            Relation::Kept(s) if s.kind == SubKind::Face => vec![s.index],
            _ => Vec::new(),
        };
        for o in outs {
            b.generated(TopoKind::Face, o, part.role.clone(), part.source.clone());
        }
    }
    let naming = finish_naming(b, k, &r.shape, out)?;
    Ok((r.shape, naming))
}

impl SolidTool for Emboss {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let faces = profile_faces(ctx, &self.profiles)?;
        let place = self.place(ctx, &faces)?;
        let t = self.target(ctx)?;
        let sketch = faces[0].plane;
        let k = op_kernel(ctx);
        let highlight = || ctx.highlight(self.face.iter().cloned().map(EntityRef::Topo));
        let dev = match &t.surface {
            Surface::Plane(p) => {
                if sketch.normal.get().dot(p.normal.get()).abs() < 1.0 - 1e-9 {
                    return Err(invalid(
                        "profiles",
                        "the sketch plane must be parallel to the face",
                    ));
                }
                None
            }
            s @ (Surface::Cylinder { .. } | Surface::Cone { .. }) => {
                let mapping = match self.placement {
                    EmbossPlacement::Wrap => Mapping::Wrap,
                    EmbossPlacement::Project => Mapping::Project,
                };
                Some(
                    Developable::new(s, &sketch, place.centre, t.probe, t.outward, mapping)
                        .inspect_err(|_| highlight())?,
                )
            }
            _ => {
                highlight();
                return Err(SolidError::NotYet {
                    what: "emboss on freeform faces",
                }
                .into());
            }
        };
        // Naming warnings of the tool are not feature warnings (as in the extrude).
        let mut scratch = FeatureOutput::default();
        let mut groups: Vec<Vec<(Shape, BodyNaming)>> = Vec::new();
        for f in &faces {
            ctx.check_cancelled()?;
            let solid = match (&dev, &t.surface) {
                (Some(d), _) => developed_solid(ctx, k, f, self.kind, &place, d, &mut scratch)?,
                (None, Surface::Plane(p)) => {
                    let n = Dir3::new(t.outward, ctx.tolerance()).map_or(p.normal.get(), Dir3::get);
                    planar_solid(ctx, k, f, self.kind, &place, p, n, &mut scratch)?
                }
                (None, _) => return Err(invalid("face", "select a face")),
            };
            let g = f.group as usize;
            if groups.len() <= g {
                groups.resize_with(g + 1, Vec::new);
            }
            groups[g].push(solid);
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
            target: self.op_target(t.body),
        })
    }
}

impl Feature for Emboss {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        for p in &self.profiles {
            d.push(Dependency::Entity(p.clone()));
            if let EntityRef::Profile { sketch, .. } = p {
                let s = Dependency::Sketch(*sketch);
                if !d.contains(&s) {
                    d.push(s);
                }
            }
        }
        if let Some(f) = &self.face {
            d.push(Dependency::Entity(EntityRef::Topo(f.clone())));
            d.push(Dependency::Body(f.body));
        }
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.depth, &self.angle, &self.offset[0], &self.offset[1]]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let [h, v] = &mut self.offset;
        vec![
            (&mut self.depth, Dim::LENGTH),
            (&mut self.angle, Dim::ANGLE),
            (h, Dim::LENGTH),
            (v, Dim::LENGTH),
        ]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.profiles.is_empty() {
            return Err(invalid("profiles", "select at least one profile"));
        }
        if self.face.as_ref().is_some_and(|f| f.kind != TopoKind::Face) {
            return Err(invalid("face", "select a face"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tool = self.tool(ctx)?;
        let mut out = FeatureOutput::default();
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}

register_feature!(Emboss, "solid.emboss", version = 1);
crate::register_tool!(Emboss, "solid.emboss");
