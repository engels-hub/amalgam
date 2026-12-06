//! `form.convert`: a Form body to a mesh (FRM-16) or a B-rep (FRM-06).

use std::sync::Arc;

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Feature, FeatureError, FeatureOutput,
    RecomputeCtx,
};
use serde::{Deserialize, Serialize};

use super::{input_form, mesh_for_export};
use crate::mesh::OutputMode;

/// Default chordal tolerance of [`ConvertTarget::Mesh`], mm.
pub const DEFAULT_CHORD_TOL: f64 = 0.01;

/// What `form.convert` produces.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConvertTarget {
    /// A NURBS B-rep (FRM-06; packed output FRM-11). Not available yet: the node fails.
    Brep(amg_subd::convert::BrepOpts),
    /// A closed triangle mesh of the limit surface within `chord_tol` mm
    /// ([`amg_subd::SubdMesh::to_mesh_tol`]).
    Mesh {
        /// Chordal tolerance, mm (default [`DEFAULT_CHORD_TOL`]).
        chord_tol: f64,
    },
}

impl Default for ConvertTarget {
    /// `Mesh` at [`DEFAULT_CHORD_TOL`] until FRM-06 makes `Brep` available.
    fn default() -> Self {
        ConvertTarget::Mesh {
            chord_tol: DEFAULT_CHORD_TOL,
        }
    }
}

/// Converts a Form body. The mesh target goes through [`mesh_for_export`] (cached by cage hash
/// and tolerance), inside the recompute job: progress and cancellation come from it.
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
            _ => Ok(()),
        }
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let form = input_form(ctx, self.body)?;
        let geom = match self.target {
            ConvertTarget::Mesh { chord_tol } => {
                let mesh = match ctx.job() {
                    Some(job) => mesh_for_export(&form, chord_tol, job),
                    None => mesh_for_export(&form, chord_tol, &amg_jobs::JobCtx::detached()),
                }
                .map_err(|_| FeatureError::Cancelled)?;
                BodyGeom::Mesh(Arc::clone(&mesh))
            }
            ConvertTarget::Brep(_) => {
                return Err(FeatureError::InvalidValue {
                    field: "target",
                    msg: "conversion of a form to a B-rep is not available in this build yet \
                          (S09 FRM-06); convert to a mesh instead"
                        .to_owned(),
                });
            }
        };
        let change = match self.output {
            OutputMode::Replace => BodyChange {
                id: self.body,
                change: BodyChangeKind::Modified { geom, naming: None },
            },
            OutputMode::NewBody => BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming: None },
            },
        };
        Ok(FeatureOutput {
            bodies: vec![change],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(FormConvertFeature, "form.convert", version = 1);
