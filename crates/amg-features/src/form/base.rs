//! Shared plumbing of Form features: input lookup and errors.

use std::sync::Arc;

use amg_doc::{BodyGeom, BodyId, FeatureError, RecomputeCtx};
use amg_subd::SubdMesh;

/// Why a Form feature failed.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum FormFeatureError {
    /// The input body is not a Form body.
    #[error("body is not a Form body")]
    NotAForm,
    /// A subdivision call failed.
    #[error(transparent)]
    Subd(#[from] amg_subd::SubdError),
}

impl amg_core::Diagnostic for FormFeatureError {
    fn is_cancelled(&self) -> bool {
        matches!(self, FormFeatureError::Subd(e) if amg_core::Diagnostic::is_cancelled(e))
    }
}

impl From<FormFeatureError> for FeatureError {
    fn from(e: FormFeatureError) -> FeatureError {
        match e {
            FormFeatureError::Subd(s) if amg_core::Diagnostic::is_cancelled(&s) => {
                FeatureError::Cancelled
            }
            FormFeatureError::NotAForm => FeatureError::InvalidValue {
                field: "body",
                msg: e.to_string(),
            },
            FormFeatureError::Subd(s) => FeatureError::Kernel(s.to_string()),
        }
    }
}

/// The Form body `body` just before the feature.
///
/// # Errors
/// [`FeatureError::MissingInput`] when the body does not exist at this point;
/// [`FormFeatureError::NotAForm`] (as `InvalidValue` on `body`) for another body kind.
pub fn input_form(ctx: &RecomputeCtx<'_>, body: BodyId) -> Result<Arc<SubdMesh>, FeatureError> {
    match ctx.body(body)? {
        BodyGeom::Form(m) => Ok(Arc::clone(m)),
        _ => Err(FormFeatureError::NotAForm.into()),
    }
}
