//! `form.create`: one Form node in the timeline holding the authored cage.

use std::sync::Arc;

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Feature, FeatureError, FeatureOutput,
    RecomputeCtx,
};
use amg_subd::{SubdCage, SubdMesh};
use serde::{Deserialize, Serialize};

use super::input_form;

/// One Form node in the timeline (Fusion "Form1"). Holds the authored cage; edits inside the
/// form replace the cage via `Command::EditFeature`, one undo step per edit.
///
/// In `design.json` the cage is the base64 of its `AMGS` bytes ([`amg_subd::serde_b64`]), so
/// the node round-trips bit-exactly and keeps its cage hash.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FormFeature {
    /// The authored control cage.
    #[serde(with = "amg_subd::serde_b64")]
    pub cage: Arc<SubdCage>,
    /// `None`: creates body slot 0. `Some(body)`: edits that existing Form body in place
    /// (Fusion "Edit Form" on a body made by an earlier form).
    pub replaces: Option<BodyId>,
}

impl FormFeature {
    /// A node creating a new Form body from `cage`.
    pub fn new(cage: impl Into<Arc<SubdCage>>) -> FormFeature {
        FormFeature {
            cage: cage.into(),
            replaces: None,
        }
    }
}

impl Feature for FormFeature {
    fn inputs(&self) -> Vec<Dependency> {
        self.replaces.map(Dependency::Body).into_iter().collect()
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.cage.face_count() == 0 {
            return Err(FeatureError::InvalidValue {
                field: "cage",
                msg: "a form needs at least one face".to_owned(),
            });
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let geom = BodyGeom::Form(Arc::new(SubdMesh::new(Arc::clone(&self.cage))));
        let change = match self.replaces {
            None => BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming: None },
            },
            Some(body) => {
                input_form(ctx, body)?;
                BodyChange {
                    id: body,
                    change: BodyChangeKind::Modified { geom, naming: None },
                }
            }
        };
        Ok(FeatureOutput {
            bodies: vec![change],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(FormFeature, "form.create", version = 1);
