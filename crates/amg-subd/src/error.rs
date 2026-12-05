//! Errors of `amg-subd`.

use amg_core::{Cancelled, Diagnostic};

use crate::cage::{EdgeId, VertId};

/// Errors raised by cage construction, edits, decoding and (later) conversion.
#[derive(Debug, thiserror::Error)]
pub enum SubdError {
    /// More than one fan of faces meets at the vertex, or an edge has more than two faces
    /// (reported at its first vertex).
    #[error("cage is not manifold at vertex {0:?}")]
    NonManifold(VertId),
    /// Two faces traverse the edge in the same direction.
    #[error("faces around edge {0:?} have inconsistent orientation")]
    Orientation(EdgeId),
    /// A face with fewer than three or repeated vertices, a zero-length edge, a non-finite
    /// position, an unused vertex or an empty cage.
    #[error("degenerate element: {0}")]
    Degenerate(String),
    /// The selection or argument does not fit the operation.
    #[error("invalid selection for this operation: {0}")]
    InvalidSelection(String),
    /// An id that is not (or no longer) in the cage.
    #[error("element {0} does not exist in this cage")]
    Missing(String),
    /// `AMGS` bytes that cannot be decoded (bad magic, version, checksum or structure).
    #[error("encoding: {0}")]
    Encoding(String),
    /// A least-squares fit did not converge (FRM-07).
    #[error("solve did not converge (residual {residual:e} mm)")]
    NoConvergence {
        /// Final residual, mm.
        residual: f64,
    },
    /// The B-rep kernel failed (FRM-06).
    #[error(transparent)]
    Kernel(#[from] amg_brep::KernelError),
    /// The job was cancelled.
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
}

impl Diagnostic for SubdError {
    fn hint(&self) -> Option<String> {
        match self {
            SubdError::NonManifold(_) | SubdError::Orientation(_) => Some(
                "Every edge needs one or two faces, every vertex one fan of faces, and all \
                 faces the same winding."
                    .to_owned(),
            ),
            SubdError::Degenerate(_) => {
                Some("Check for zero-length edges or faces that repeat a vertex.".to_owned())
            }
            _ => None,
        }
    }

    fn severity(&self) -> amg_core::Severity {
        match self {
            SubdError::Cancelled(_) => amg_core::Severity::Info,
            _ => amg_core::Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, SubdError::Cancelled(_))
    }
}

/// `Result` with [`SubdError`].
pub type SubdResult<T> = Result<T, SubdError>;
