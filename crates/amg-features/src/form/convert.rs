//! `form.convert`: a Form body to a mesh (FRM-16) or a B-rep (FRM-06).

use std::sync::Arc;

use amg_brep::SubKind;
use amg_doc::naming::{BodyNaming, OperandNaming, Role};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Feature, FeatureError, FeatureOutput,
    RecomputeCtx, TopoKind,
};
use amg_subd::SubdMesh;
use amg_subd::convert::{BrepOpts, ConversionReport, to_brep};
use serde::{Deserialize, Serialize};

use super::FormFeatureError;
use super::{input_form, mesh_for_export};
use crate::mesh::OutputMode;
use crate::solid::common::{finish_naming, op_kernel, warning, with_job};

/// Role tag of a converted face: `FormFace#<face tag>` with the tag
/// `(root FaceId << 8) | sub` of [`amg_subd::convert::face_tag`] (note §7.5), so a face (and
/// an edge, named by its faces) keeps its name while that cage face exists.
pub const FORM_FACE_ROLE: &str = "FormFace";

/// Default chordal tolerance of [`ConvertTarget::Mesh`], mm.
pub const DEFAULT_CHORD_TOL: f64 = 0.01;

/// What `form.convert` produces.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConvertTarget {
    /// A NURBS B-rep ([`amg_subd::convert::to_brep`], FRM-06): one face per cage quad (n per
    /// n-gon), G1 at extraordinary vertices; a closed form gives a solid, an open one an open
    /// surface body. With `packed` (FRM-11), grids of regular quads become one face each.
    Brep(BrepOpts),
    /// A closed triangle mesh of the limit surface within `chord_tol` mm
    /// ([`amg_subd::SubdMesh::to_mesh_tol`]).
    Mesh {
        /// Chordal tolerance, mm (default [`DEFAULT_CHORD_TOL`]).
        chord_tol: f64,
    },
}

impl Default for ConvertTarget {
    /// `Mesh` at [`DEFAULT_CHORD_TOL`] (S09 Interfaces; Finish Form picks the target, FRM-17).
    fn default() -> Self {
        ConvertTarget::Mesh {
            chord_tol: DEFAULT_CHORD_TOL,
        }
    }
}

/// Converts a Form body. The mesh target goes through [`mesh_for_export`] (cached by cage hash
/// and tolerance); the B-rep target through [`amg_subd::convert::to_brep`]. Both run inside the
/// recompute job: progress and cancellation come from it.
///
/// B-rep face names: `FormFace#<face tag>` per face (see [`FORM_FACE_ROLE`]); edges and
/// vertices are named from their faces, so a fillet on a converted edge keeps its reference
/// while the form is edited elsewhere. A packed face has the name of its lowest cage face.
/// Moving vertices keeps the packed faces, but a change of the cage's faces or creases can
/// regroup them: a reference whose name is gone then matches by geometry, one whose name moved
/// to another face is lost (the feature warns about this).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FormConvertFeature {
    /// The Form body.
    pub body: BodyId,
    /// The output kind.
    pub target: ConvertTarget,
    /// Replace the Form body (default) or add the result as a new body (slot 0).
    pub output: OutputMode,
}

impl FormConvertFeature {
    /// Converts `body` to a mesh at `chord_tol` mm, replacing it.
    pub fn mesh(body: BodyId, chord_tol: f64) -> FormConvertFeature {
        FormConvertFeature {
            body,
            target: ConvertTarget::Mesh { chord_tol },
            output: OutputMode::Replace,
        }
    }

    /// Converts `body` to a B-rep with `opts`, replacing it.
    pub fn brep(body: BodyId, opts: BrepOpts) -> FormConvertFeature {
        FormConvertFeature {
            body,
            target: ConvertTarget::Brep(opts),
            output: OutputMode::Replace,
        }
    }
}

impl Feature for FormConvertFeature {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.body)]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        match self.target {
            ConvertTarget::Mesh { chord_tol } if !(chord_tol.is_finite() && chord_tol > 0.0) => {
                Err(FeatureError::InvalidValue {
                    field: "target",
                    msg: format!("chord_tol must be finite and > 0 mm, got {chord_tol}"),
                })
            }
            ConvertTarget::Brep(o) if !(o.sew_tol.is_finite() && o.sew_tol > 0.0) => {
                Err(FeatureError::InvalidValue {
                    field: "target",
                    msg: format!("sew_tol must be finite and > 0 mm, got {}", o.sew_tol),
                })
            }
            _ => Ok(()),
        }
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let form = input_form(ctx, self.body)?;
        let mut out = FeatureOutput::default();
        let (geom, naming) = match self.target {
            ConvertTarget::Mesh { chord_tol } => {
                let mesh = with_job(ctx, |job| mesh_for_export(&form, chord_tol, job))
                    .map_err(|_| FeatureError::Cancelled)?;
                (BodyGeom::Mesh(Arc::clone(&mesh)), None)
            }
            ConvertTarget::Brep(opts) => {
                let (shape, naming) = brep(ctx, &form, &opts, &mut out)?;
                (
                    BodyGeom::Solid(amg_doc::stub::Shape::from_brep(shape)),
                    Some(naming),
                )
            }
        };
        let change = match self.output {
            OutputMode::Replace => BodyChange {
                id: self.body,
                change: BodyChangeKind::Modified { geom, naming },
            },
            OutputMode::NewBody => BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming },
            },
        };
        out.bodies.push(change);
        Ok(out)
    }
}

/// The B-rep of `form` and its element map; accuracy notes go to `out.warnings`.
fn brep(
    ctx: &RecomputeCtx<'_>,
    form: &SubdMesh,
    opts: &BrepOpts,
    out: &mut FeatureOutput,
) -> Result<(amg_brep::Shape, BodyNaming), FeatureError> {
    let k = op_kernel(ctx);
    let (res, report) = with_job(ctx, |job| to_brep(form, k, opts, job))
        .map_err(|e| FeatureError::from(FormFeatureError::from(e)))?;
    if !form.cage().is_closed() {
        out.warnings.push(warning(
            "the form is open: the result is an open surface body, not a solid".to_owned(),
        ));
    }
    if let Some(w) = accuracy_warning(&report) {
        out.warnings.push(warning(w));
    }
    if report.packed_patches > 0 {
        out.warnings.push(warning(PACKED_WARNING.to_owned()));
    }
    // Names: one fixed role per face from its face tag (history operand = patch index).
    let operands: Vec<(u16, OperandNaming<'_>)> = (0..report.patches)
        .map(|i| {
            (
                u16::try_from(i).unwrap_or(u16::MAX),
                OperandNaming::Anonymous,
            )
        })
        .collect();
    let mut b = ctx.naming_builder();
    b.from_history(&operands, &res.history);
    for (sub, tag) in &res.history.tags {
        if sub.kind == SubKind::Face {
            let index = u32::try_from(tag.0).unwrap_or(u32::MAX);
            b.generated(
                TopoKind::Face,
                sub.index,
                Role::new(FORM_FACE_ROLE, index),
                None,
            );
        }
    }
    let naming = finish_naming(b, k, &res.shape, out)?;
    Ok((res.shape, naming))
}

/// The packed faces' naming limit (note §7.6).
const PACKED_WARNING: &str = "regular faces are merged: if the form's faces or creases change, \
     later features may not find their faces and edges again";

/// A warning when the conversion misses one of its accuracy budgets (S09 FRM-06).
fn accuracy_warning(r: &ConversionReport) -> Option<String> {
    use amg_subd::convert::{DEVIATION_BUDGET_EV, G1_BUDGET_EV};
    let g1 = r.max_g1_angle_ev > G1_BUDGET_EV;
    let dev = r.max_deviation_ev > DEVIATION_BUDGET_EV * r.bbox_diagonal;
    (g1 || dev).then(|| {
        format!(
            "the B-rep misses the conversion accuracy at extraordinary vertices: normals differ \
             by up to {:.3}°, the surface deviates by up to {:.4} mm",
            r.max_g1_angle_ev.to_degrees(),
            r.max_deviation_ev
        )
    })
}

amg_doc::register_feature!(FormConvertFeature, "form.convert", version = 1);
