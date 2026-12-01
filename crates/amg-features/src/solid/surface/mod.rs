//! Surface repair tools (S04 SOL-27, QUESTIONS #1): `solid.patch`, `solid.stitch`,
//! `solid.unstitch` and `solid.reverse_normal`, Fusion's SURFACE ▸ Create ▸ Patch and
//! SURFACE ▸ Modify ▸ Stitch / Unstitch / Reverse Normal.
//!
//! - **Patch** fills a closed boundary (body edges, or sketch curves grown by chain selection)
//!   with one face (`BrepKernel::fill_patch`, R-S04-9). With *Connected* continuity a planar
//!   boundary gives an exact planar face; otherwise an N-sided plate surface
//!   (`BRepOffsetAPI_MakeFilling`), *Tangent* (G1) or *Curvature* (G2) to the faces along the
//!   picked edges. The patch is a new surface body, or with *Merge* it is stitched into the
//!   bodies of the boundary edges (a closed result becomes a solid).
//! - **Stitch** sews surface bodies within a tolerance (`BrepKernel::sew`); when the result
//!   closes it becomes a solid. The first body keeps its id and the others are consumed,
//!   unless *Keep tools* makes the stitched body a new one.
//! - **Unstitch** splits the picked faces off their bodies: each picked face becomes its own
//!   surface body (`BodyId { self, k }`), the rest stays in the original body (an open shell).
//!   When every face of a body is picked, the first stays in the original body.
//! - **Reverse normal** flips the normals of the picked faces (`BrepKernel::reverse_faces`).
//!   A face inside a stitched surface flips its whole shell, so the surface stays consistently
//!   oriented (Fusion flips the surface body); faces of solids are refused.
//!
//! Naming (naming note §5.2, the "boundary fill / patch / stitch" row): the patch face is
//! `Patch#0` from the first boundary pick (`Sel(r)` of an edge, the sketch curve otherwise);
//! sewn, split-off and reversed faces keep their names through the kernel histories.

pub(crate) mod dialog;

use amg_brep::{BrepKernel, Continuity, EdgeId, FaceId, OpResult, SewOpts, Shape, SubKind};
use amg_doc::naming::{NameSource, OperandNaming, Role};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, BodyNaming, Dependency, Dim, EntityRef, Expr,
    ExprSrc, Feature, FeatureError, FeatureOutput, RecomputeCtx, SetPolicy, TopoKind, TopoRef,
    register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{finish_naming, follow, op_kernel, resolve_subs, solid_geom, with_job};
use super::error::{SolidError, kernel_failure, kerr};
use super::face_ops::{emit_modified, face_inputs, picked_faces, remove_faces};

// ---- data -------------------------------------------------------------------------------------

/// How a patch meets the faces along its boundary (Fusion's patch continuity).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PatchContinuity {
    /// Positional (G0): through the boundary; a planar boundary gives a planar face.
    #[default]
    Connected,
    /// Tangent (G1) to the faces along the boundary edges.
    Tangent,
    /// Curvature-continuous (G2) with the faces along the boundary edges.
    Curvature,
}

/// `solid.patch`: a face over a closed boundary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Patch {
    /// Boundary: body edges (`EntityRef::Topo`, kind `Edge`) and sketch curves.
    #[serde(default)]
    pub boundary: Vec<EntityRef>,
    /// Continuity with the faces along the boundary edges.
    #[serde(default)]
    pub continuity: PatchContinuity,
    /// Stitch the patch into the boundary edges' bodies (else a new surface body).
    #[serde(default)]
    pub merge: bool,
}

/// `solid.stitch`: surface bodies sewn into one (a solid when closed).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stitch {
    /// The surface bodies; the first keeps its id.
    #[serde(default)]
    pub bodies: Vec<BodyId>,
    /// Largest gap closed, mm.
    pub tolerance: Expr,
    /// Keep the input bodies and make the stitched body a new one.
    #[serde(default)]
    pub keep_tools: bool,
}

/// `solid.unstitch`: faces split off into their own surface bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Unstitch {
    /// The faces to split off.
    #[serde(default)]
    pub faces: Vec<TopoRef>,
}

/// `solid.reverse_normal`: face normals flipped.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReverseNormal {
    /// The faces to flip (surface bodies).
    #[serde(default)]
    pub faces: Vec<TopoRef>,
}

/// Stitch's default tolerance.
pub const STITCH_TOLERANCE: &str = "0.01 mm";

impl Patch {
    /// A patch over `boundary`, as a new body.
    pub fn new(boundary: Vec<EntityRef>, continuity: PatchContinuity) -> Patch {
        Patch {
            boundary,
            continuity,
            merge: false,
        }
    }
}

impl Stitch {
    /// A stitch of `bodies` with `tolerance` (expression text, e.g. `"0.01 mm"`).
    pub fn new(bodies: Vec<BodyId>, tolerance: &str) -> Stitch {
        Stitch {
            bodies,
            tolerance: Expr::Inline(ExprSrc(tolerance.to_owned())),
            keep_tools: false,
        }
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// Whether every edge of `s` has two faces (or is a seam of its one face): a closed shell.
pub(crate) fn is_closed(s: &Shape) -> bool {
    s.count(SubKind::Face) > 0
        && s.edges().all(|e| match s.edge_faces(e) {
            [_, _] => true,
            [f] => s.is_seam(e, *f),
            _ => false,
        })
}

/// `r` made a solid (history composed) when it is a closed shell without solids; else `r`.
fn solidify(k: &dyn BrepKernel, r: OpResult) -> Result<(OpResult, bool), FeatureError> {
    if !r.shape.solids().is_empty() || !is_closed(&r.shape) {
        return Ok((r, false));
    }
    let s = k.make_solid(&r.shape).map_err(kerr)?;
    let mut warnings = r.warnings;
    warnings.extend(s.warnings);
    Ok((
        OpResult {
            history: r.history.compose(&s.history),
            shape: s.shape,
            warnings,
        },
        true,
    ))
}

// ---- patch --------------------------------------------------------------------------------------

/// The resolved boundary of a patch.
struct Boundary<'a> {
    /// One kernel operand per edge or sketch curve.
    shapes: Vec<Shape>,
    /// The faces along the picked edges.
    support: Vec<(Shape, FaceId)>,
    /// Each picked body edge with its body and the faces along it (for the tangency check).
    edges: Vec<(&'a Shape, EdgeId, Vec<FaceId>)>,
    /// The bodies of the picked edges, in pick order, with their names.
    bodies: Vec<(BodyId, &'a Shape, &'a BodyNaming)>,
    /// Name source of the patch face.
    source: Option<NameSource>,
}

impl Patch {
    fn boundary<'a>(&self, ctx: &RecomputeCtx<'a>) -> Result<Boundary<'a>, FeatureError> {
        if self.boundary.is_empty() {
            return Err(invalid(
                "boundary",
                "select the edges or sketch curves around the opening",
            ));
        }
        let mut out = Boundary {
            shapes: Vec::new(),
            support: Vec::new(),
            edges: Vec::new(),
            bodies: Vec::new(),
            source: None,
        };
        let mut edges: Vec<TopoRef> = Vec::new();
        let mut curves: Vec<EntityRef> = Vec::new();
        for r in &self.boundary {
            match r {
                EntityRef::Topo(t) if t.kind == TopoKind::Edge => edges.push(t.clone()),
                EntityRef::SketchCurve { .. } => curves.push(r.clone()),
                other => {
                    ctx.highlight([other.clone()]);
                    return Err(invalid("boundary", "select body edges or sketch curves"));
                }
            }
        }
        if let Some(EntityRef::SketchCurve { sketch, curve }) = self.boundary.first() {
            out.source = Some(NameSource::SketchCurve {
                sketch: *sketch,
                curve: *curve,
            });
        }
        if !edges.is_empty() {
            for (body, subs) in resolve_subs(ctx, &edges, SetPolicy::AllOrError)? {
                let (shape, naming) = super::common::input_solid(ctx, body)?;
                for (sub, key) in subs {
                    if sub.kind != SubKind::Edge {
                        return Err(invalid("boundary", "select edges"));
                    }
                    if out.source.is_none() {
                        out.source = Some(NameSource::Selection { key });
                    }
                    out.shapes.push(shape.sub_shape(sub).map_err(kerr)?);
                    let along = shape.edge_faces(EdgeId(sub.index));
                    out.edges.push((shape, EdgeId(sub.index), along.to_vec()));
                    for &f in along {
                        if !out.support.iter().any(|(s, g)| s.ptr_eq(shape) && *g == f) {
                            out.support.push((shape.clone(), f));
                        }
                    }
                }
                out.bodies.push((body, shape, naming));
            }
        }
        if !curves.is_empty() {
            let k = op_kernel(ctx);
            let picks = super::sweep::path::resolve_curves(ctx, &curves, true, "boundary")?;
            for p in picks {
                let w = k
                    .make_wire(std::slice::from_ref(&p.seg.seg), ctx.tolerance())
                    .map_err(kerr)?;
                out.shapes.push(w.shape);
            }
        }
        Ok(out)
    }
}

impl Feature for Patch {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        let mut push = |x: Dependency| {
            if !d.contains(&x) {
                d.push(x);
            }
        };
        for r in &self.boundary {
            match r {
                EntityRef::Topo(t) => push(Dependency::Body(t.body)),
                EntityRef::SketchCurve { sketch, .. } => push(Dependency::Sketch(*sketch)),
                _ => {}
            }
            push(Dependency::Entity(r.clone()));
        }
        d
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        super::fillet::lineage_optional(dep)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let b = self.boundary(ctx)?;
        let k = op_kernel(ctx);
        let cont = match self.continuity {
            PatchContinuity::Connected => Continuity::C0,
            PatchContinuity::Tangent => Continuity::G1,
            PatchContinuity::Curvature => Continuity::G2,
        };
        if cont != Continuity::C0 && b.support.is_empty() {
            out.warnings.push(super::common::warning(
                "The boundary has no body edges, so the patch can only be connected to it.".into(),
            ));
        }
        ctx.check_cancelled()?;
        let first = b.bodies.first().map(|(id, _, _)| *id);
        let mut run = with_job(ctx, |job| k.fill_patch(&b.shapes, &b.support, cont, job));
        if cont == Continuity::G2 && matches!(run, Err(amg_brep::KernelError::LocalOpFailed { .. }))
        {
            // OCCT's plate filling has no curvature constraint along edges: tangent instead.
            out.warnings.push(super::common::warning(
                "Curvature (G2) continuity isn't available for this boundary; the patch is \
                 tangent (G1) to the faces along it."
                    .into(),
            ));
            run = with_job(ctx, |job| {
                k.fill_patch(&b.shapes, &b.support, Continuity::G1, job)
            });
        }
        let patch = match run {
            Ok(p) => p,
            // The filling's own failure is a boundary problem: say so and show the boundary.
            Err(amg_brep::KernelError::LocalOpFailed { message, .. }) => {
                ctx.highlight(self.boundary.iter().cloned());
                return Err(invalid(
                    "boundary",
                    format!(
                        "the patch can't be built ({message}); pick edges or curves that form \
                         one closed loop, or try a lower continuity"
                    ),
                ));
            }
            Err(amg_brep::KernelError::InvalidInput {
                what: "boundary",
                reason,
                ..
            }) => {
                ctx.highlight(self.boundary.iter().cloned());
                return Err(invalid("boundary", reason));
            }
            Err(e) => return Err(kernel_failure(ctx, first, e, &mut out)),
        };
        if cont != Continuity::C0
            && let Some(worst) = tangency_gap(k, &b.edges, &patch.shape)
            && worst > TANGENCY_WARN_DEG
        {
            ctx.highlight(self.boundary.iter().cloned());
            out.warnings.push(super::common::warning(format!(
                "The patch meets the faces along its boundary at up to {worst:.1}° instead of \
                 tangentially: the opening is too steep for a smooth patch."
            )));
        }
        let mut nb = ctx.naming_builder();
        nb.generated(TopoKind::Face, 0, Role::new("Patch", 0), b.source.clone());
        let patch_naming = finish_naming(nb, k, &patch.shape, &mut out)?;
        if !self.merge || b.bodies.is_empty() {
            if self.merge {
                out.warnings.push(super::common::warning(
                    "Merge needs boundary edges of a body; the patch is a new body.".into(),
                ));
            }
            out.bodies.push(BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: solid_geom(patch.shape),
                    naming: Some(patch_naming),
                },
            });
            return Ok(out);
        }
        // Merge: the boundary bodies and the patch sewn (the patch is the last operand).
        let mut shapes: Vec<Shape> = b.bodies.iter().map(|(_, s, _)| (*s).clone()).collect();
        shapes.push(patch.shape.clone());
        let mut operands: Vec<(u16, OperandNaming<'_>)> = (0u16..)
            .zip(&b.bodies)
            .map(|(i, (_, _, n))| (i, OperandNaming::Named(n)))
            .collect();
        let last = u16::try_from(b.bodies.len()).unwrap_or(u16::MAX);
        operands.push((last, OperandNaming::Named(&patch_naming)));
        let tol = merge_tolerance(&patch);
        let sewn = with_job(ctx, |job| {
            k.sew(
                &shapes,
                &SewOpts {
                    tol,
                    non_manifold: false,
                    make_solid: false,
                },
                job,
            )
        })
        .map_err(|e| kernel_failure(ctx, first, e, &mut out))?;
        let (r, _) = solidify(k, sewn)?;
        let mut nb = ctx.naming_builder();
        nb.from_history(&operands, &r.history);
        let naming = finish_naming(nb, k, &r.shape, &mut out)?;
        let target = b.bodies[0].0;
        out.bodies.push(BodyChange {
            id: target,
            change: BodyChangeKind::Modified {
                geom: solid_geom(r.shape),
                naming: Some(naming),
            },
        });
        for (id, _, _) in &b.bodies[1..] {
            out.bodies.push(BodyChange {
                id: *id,
                change: BodyChangeKind::Consumed { into: target },
            });
        }
        Ok(out)
    }
}

/// Above this angle (°) between a tangent patch and a face along its boundary, the patch warns.
const TANGENCY_WARN_DEG: f64 = 1.0;

/// The largest angle (°, between normals as lines) between `patch` and the faces along the
/// picked boundary edges, at 8 points per edge; `None` when nothing could be measured.
fn tangency_gap(
    k: &dyn BrepKernel,
    edges: &[(&Shape, EdgeId, Vec<FaceId>)],
    patch: &Shape,
) -> Option<f64> {
    let normal = |s: &Shape, f: FaceId, p: amg_core::Point3| -> Option<amg_core::Vec3> {
        let (uv, _) = k.project_point_on_face(s, f, p).ok()?;
        Some(k.eval_surface(s, f, uv).ok()?.normal.get())
    };
    let mut worst: Option<f64> = None;
    for (body, e, faces) in edges {
        let Some((curve, t0, t1)) = body.curve(*e) else {
            continue;
        };
        for i in 1..=8 {
            let t = t0 + (t1 - t0) * f64::from(i) / 9.0;
            let Some(p) = curve.point_at(t) else { continue };
            let Some(np) = patch.faces().find_map(|f| normal(patch, f, p)) else {
                continue;
            };
            // The patch is tangent to one of the faces along the edge (a free edge has one).
            let best = faces
                .iter()
                .filter_map(|&f| normal(body, f, p))
                .map(|nf| np.dot(nf).abs().min(1.0).acos().to_degrees())
                .fold(None, |m: Option<f64>, a| Some(m.map_or(a, |m| m.min(a))));
            if let Some(a) = best {
                worst = Some(worst.map_or(a, |w: f64| w.max(a)));
            }
        }
    }
    worst
}

/// The sewing tolerance of a merge: the patch's largest edge tolerance, at least 1e-5 mm (a
/// plate surface lies within its approximation tolerance of the boundary).
fn merge_tolerance(patch: &OpResult) -> f64 {
    (2.0 * patch.shape.max_tolerance()).clamp(1e-5, 0.1)
}

register_feature!(Patch, "solid.patch", version = 1);

// ---- stitch -------------------------------------------------------------------------------------

/// A live input body of stitch: B-rep, and names when it has them (imported bodies have none).
struct SheetBody<'a> {
    id: BodyId,
    shape: &'a Shape,
    naming: Option<&'a BodyNaming>,
}

/// Body `id` just before this feature (successors followed), a B-rep of the context component;
/// `None` with a warning when it is gone. Unlike the body operations' participants it may be an
/// imported body without names.
fn sheet_body<'a>(
    ctx: &RecomputeCtx<'a>,
    id: BodyId,
    out: &mut FeatureOutput,
) -> Result<Option<SheetBody<'a>>, FeatureError> {
    let Some(live) = follow(ctx, id) else {
        out.warnings.push(super::common::warning(format!(
            "Body {id:?} no longer exists; it was left out of the stitch."
        )));
        return Ok(None);
    };
    let body = ctx
        .before()
        .body(live)
        .ok_or_else(|| FeatureError::MissingInput(Box::new(Dependency::Body(live))))?;
    if body.component != ctx.context() {
        return Err(SolidError::OtherComponent(live).into());
    }
    let BodyGeom::Solid(s) = &body.geom else {
        return Err(SolidError::WrongBodyKind.into());
    };
    let shape = s.brep().ok_or(SolidError::WrongBodyKind)?;
    Ok(Some(SheetBody {
        id: live,
        shape,
        naming: ctx.naming(live),
    }))
}

impl Feature for Stitch {
    fn inputs(&self) -> Vec<Dependency> {
        self.bodies.iter().map(|b| Dependency::Body(*b)).collect()
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        matches!(dep, Dependency::Body(_))
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.tolerance]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        vec![(&mut self.tolerance, Dim::LENGTH)]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let tol = ctx.eval_length(&self.tolerance)?;
        if !(tol.is_finite() && tol > 0.0) {
            return Err(invalid("tolerance", "the tolerance must be positive"));
        }
        let mut parts: Vec<SheetBody<'_>> = Vec::new();
        for &id in &self.bodies {
            let Some(p) = sheet_body(ctx, id, &mut out)? else {
                continue;
            };
            if parts.iter().any(|q| q.id == p.id) {
                continue;
            }
            if !p.shape.solids().is_empty() {
                ctx.highlight([EntityRef::Body(p.id)]);
                return Err(invalid(
                    "bodies",
                    "a solid body can't be stitched; select surface bodies",
                ));
            }
            parts.push(p);
        }
        if parts.is_empty() {
            return Err(invalid(
                "bodies",
                if self.bodies.is_empty() {
                    "select the surface bodies to stitch"
                } else {
                    "none of the bodies is left to stitch"
                },
            ));
        }
        let k = op_kernel(ctx);
        ctx.check_cancelled()?;
        let shapes: Vec<Shape> = parts.iter().map(|p| p.shape.clone()).collect();
        let first = parts[0].id;
        let sewn = with_job(ctx, |job| {
            k.sew(
                &shapes,
                &SewOpts {
                    tol,
                    non_manifold: false,
                    make_solid: false,
                },
                job,
            )
        })
        .map_err(|e| kernel_failure(ctx, Some(first), e, &mut out))?;
        let (r, _) = solidify(k, sewn)?;
        // Bodies without names (imported ones) get names by operand and face order.
        let fallback: Vec<Option<BodyNaming>> = {
            let mut next = 0u32;
            parts
                .iter()
                .map(|p| match p.naming {
                    Some(_) => Ok(None),
                    None => {
                        let mut nb = ctx.naming_builder();
                        for f in 0..p.shape.count(SubKind::Face) {
                            nb.generated(TopoKind::Face, f, Role::new("StitchInput", next), None);
                            next += 1;
                        }
                        finish_naming(nb, k, p.shape, &mut out).map(Some)
                    }
                })
                .collect::<Result<_, FeatureError>>()?
        };
        let operands: Vec<(u16, OperandNaming<'_>)> = (0u16..)
            .zip(parts.iter().zip(&fallback))
            .map(|(i, (p, own))| {
                let n = p
                    .naming
                    .or(own.as_ref())
                    .map_or(OperandNaming::Anonymous, OperandNaming::Named);
                (i, n)
            })
            .collect();
        let mut nb = ctx.naming_builder();
        nb.from_history(&operands, &r.history);
        let naming = finish_naming(nb, k, &r.shape, &mut out)?;
        if self.keep_tools {
            out.bodies.push(BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: solid_geom(r.shape),
                    naming: Some(naming),
                },
            });
            return Ok(out);
        }
        out.bodies.push(BodyChange {
            id: first,
            change: BodyChangeKind::Modified {
                geom: solid_geom(r.shape),
                naming: Some(naming),
            },
        });
        for p in &parts[1..] {
            out.bodies.push(BodyChange {
                id: p.id,
                change: BodyChangeKind::Consumed { into: first },
            });
        }
        Ok(out)
    }
}

register_feature!(Stitch, "solid.stitch", version = 1);

// ---- unstitch -----------------------------------------------------------------------------------

impl Feature for Unstitch {
    fn inputs(&self) -> Vec<Dependency> {
        face_inputs(&self.faces)
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        super::fillet::lineage_optional(dep)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let groups = picked_faces(ctx, &self.faces)?;
        let k = op_kernel(ctx);
        let mut slot = 0u32;
        for (body, mut faces) in groups {
            ctx.check_cancelled()?;
            let (shape, naming) = super::common::input_solid(ctx, body)?;
            faces.sort_unstable();
            faces.dedup();
            let all: Vec<FaceId> = shape.faces().collect();
            let rest: Vec<FaceId> = all.iter().copied().filter(|f| !faces.contains(f)).collect();
            if rest.is_empty() && faces.len() == 1 {
                out.warnings.push(super::common::warning(
                    "The body has only this face; there is nothing to unstitch.".into(),
                ));
                continue;
            }
            // Every face but `keep` removed: `keep` alone, with its names.
            let alone = |keep: &[FaceId]| -> Result<OpResult, FeatureError> {
                let drop: Vec<FaceId> = all.iter().copied().filter(|f| !keep.contains(f)).collect();
                with_job(ctx, |job| remove_faces(k, shape, &drop, job)).map_err(kerr)
            };
            let (stay, split): (Vec<FaceId>, &[FaceId]) = if rest.is_empty() {
                (vec![faces[0]], &faces[1..])
            } else {
                (rest, &faces[..])
            };
            let r = alone(&stay).inspect_err(|_| {
                ctx.highlight([EntityRef::Body(body)]);
            })?;
            emit_modified(ctx, k, body, naming, r, &mut out)?;
            for &f in split {
                let r = alone(&[f])?;
                let mut nb = ctx.naming_builder();
                nb.from_history(&[(0, OperandNaming::Named(naming))], &r.history);
                let n = finish_naming(nb, k, &r.shape, &mut out)?;
                out.bodies.push(BodyChange {
                    id: ctx.new_body_id(slot),
                    change: BodyChangeKind::CreatedFrom {
                        geom: solid_geom(r.shape),
                        naming: Some(n),
                        derived_from: body,
                    },
                });
                slot += 1;
            }
        }
        Ok(out)
    }
}

register_feature!(Unstitch, "solid.unstitch", version = 1);

// ---- reverse normal -----------------------------------------------------------------------------

impl Feature for ReverseNormal {
    fn inputs(&self) -> Vec<Dependency> {
        face_inputs(&self.faces)
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        super::fillet::lineage_optional(dep)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let groups = picked_faces(ctx, &self.faces)?;
        let k = op_kernel(ctx);
        for (body, faces) in groups {
            ctx.check_cancelled()?;
            let (shape, naming) = super::common::input_solid(ctx, body)?;
            if !shape.solids().is_empty() {
                ctx.highlight([EntityRef::Body(body)]);
                return Err(invalid(
                    "faces",
                    "the faces of a solid can't be reversed; select faces of surface bodies",
                ));
            }
            let r = k
                .reverse_faces(shape, &faces)
                .map_err(|e| kernel_failure(ctx, Some(body), e, &mut out))?;
            emit_modified(ctx, k, body, naming, r, &mut out)?;
        }
        Ok(out)
    }
}

register_feature!(ReverseNormal, "solid.reverse_normal", version = 1);

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::FeatureId;

    fn body(origin: u64) -> BodyId {
        BodyId {
            origin: FeatureId(origin),
            slot: 0,
        }
    }

    fn topo(b: BodyId, kind: TopoKind, key: u32) -> TopoRef {
        TopoRef {
            body: b,
            kind,
            name: amg_doc::naming::TopoName::default(),
            fingerprint: None,
            key,
        }
    }

    #[test]
    fn inputs_list_bodies_once_and_every_pick() {
        let p = Patch::new(
            vec![
                EntityRef::Topo(topo(body(1), TopoKind::Edge, 1)),
                EntityRef::Topo(topo(body(1), TopoKind::Edge, 2)),
            ],
            PatchContinuity::Tangent,
        );
        let d = p.inputs();
        assert_eq!(d.len(), 3, "{d:?}");
        assert_eq!(d[0], Dependency::Body(body(1)));
        let s = Stitch::new(vec![body(1), body(2)], STITCH_TOLERANCE);
        assert_eq!(s.inputs().len(), 2);
        assert_eq!(s.exprs().len(), 1);
        let u = Unstitch {
            faces: vec![topo(body(3), TopoKind::Face, 1)],
        };
        assert_eq!(u.inputs().len(), 2);
    }

    #[test]
    fn empty_selections_validate() {
        // The dialogs build features before anything is picked; compute asks for the picks.
        assert!(
            Patch::new(vec![], PatchContinuity::Connected)
                .validate()
                .is_ok()
        );
        assert!(Stitch::new(vec![], STITCH_TOLERANCE).validate().is_ok());
    }

    #[test]
    fn serde_defaults() {
        let p: Patch = serde_json::from_str(r#"{"boundary":[]}"#).unwrap();
        assert_eq!(p.continuity, PatchContinuity::Connected);
        assert!(!p.merge);
        let s: Stitch = serde_json::from_str(r#"{"tolerance":{"Inline":"0.1 mm"}}"#).unwrap();
        assert!(s.bodies.is_empty() && !s.keep_tools);
    }
}
