//! [`ImplicitFeatureError`].

use amg_core::Diagnostic;
use amg_doc::FeatureError;
use amg_implicit::ImplicitError;

/// Why an implicit feature failed (S08 Interfaces).
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ImplicitFeatureError {
    /// An `amg-implicit` call failed (graph validation, encoding, cancellation).
    #[error(transparent)]
    Implicit(#[from] ImplicitError),
    /// The input body has no geometry this feature can read.
    #[error("input body has no geometry this feature can read")]
    UnsupportedInput,
    /// A solid input could not be tessellated (BREP-08).
    #[error("solid input needs tessellation (BREP-08): {0}")]
    Tessellation(String),
    /// A referenced face no longer resolves.
    #[error("referenced face no longer resolves")]
    UnresolvedFace,
}

impl Diagnostic for ImplicitFeatureError {
    fn hint(&self) -> Option<String> {
        match self {
            ImplicitFeatureError::Implicit(e) => e.hint(),
            ImplicitFeatureError::UnsupportedInput => Some(
                "Pick an implicit body, or convert a mesh or solid with Implicit from Body."
                    .to_owned(),
            ),
            _ => None,
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, ImplicitFeatureError::Implicit(e) if e.is_cancelled())
    }
}

impl From<ImplicitFeatureError> for FeatureError {
    fn from(e: ImplicitFeatureError) -> FeatureError {
        match e {
            ImplicitFeatureError::Implicit(ImplicitError::Cancelled(_)) => FeatureError::Cancelled,
            ImplicitFeatureError::Implicit(ImplicitError::InvalidValue { field, msg }) => {
                FeatureError::InvalidValue { field, msg }
            }
            ImplicitFeatureError::Implicit(ImplicitError::NonUniformScale) => {
                FeatureError::InvalidValue {
                    field: "placement",
                    msg: e.to_string(),
                }
            }
            ImplicitFeatureError::Implicit(ImplicitError::Unbounded) => {
                FeatureError::InvalidValue {
                    field: "shape",
                    msg: e.to_string(),
                }
            }
            // IMP-16 leftover: a field expression error is an input error on the expression
            // field, with its span (`ThicknessParam` reports characters, see `params`).
            ImplicitFeatureError::Implicit(ImplicitError::FieldExpr(fe)) => {
                FeatureError::InvalidValue {
                    field: "expression",
                    msg: fe.to_string(),
                }
            }
            ImplicitFeatureError::UnsupportedInput => FeatureError::InvalidValue {
                field: "body",
                msg: e.to_string(),
            },
            ImplicitFeatureError::UnresolvedFace => FeatureError::InvalidValue {
                field: "faces",
                msg: e.to_string(),
            },
            other => FeatureError::Kernel(other.to_string()),
        }
    }
}
