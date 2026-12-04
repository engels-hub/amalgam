//! The error type of this crate.

use amg_core::{Cancelled, Diagnostic, Severity};
use amg_jobs::gpu::{GpuError, WGPU_BACKEND_ENV};

/// Errors raised by `amg-render`.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum RenderError {
    /// A GPU failure, including device loss.
    #[error(transparent)]
    Gpu(#[from] GpuError),
    /// `egui_glue::install` was given a `Gpu` other than the one egui draws with.
    #[error("the egui device is not the shared Gpu device")]
    DeviceMismatch,
    /// A buffer would exceed the device's `max_buffer_size`.
    #[error("{what} too large: {bytes} bytes exceeds the device limit {limit}")]
    TooLarge {
        /// Which buffer.
        what: &'static str,
        /// Requested size.
        bytes: u64,
        /// The device limit.
        limit: u64,
    },
    /// Input data is malformed (index out of range, non-finite position, bad lengths).
    #[error("invalid mesh data: {0}")]
    InvalidData(String),
    /// A field does not have one value per mesh vertex.
    #[error("field has {got} values, mesh has {expected} vertices")]
    FieldLength {
        /// Values given.
        got: usize,
        /// Vertices of the mesh.
        expected: usize,
    },
    /// The key does not name a live item.
    #[error("unknown {0} key")]
    UnknownKey(&'static str),
    /// The operation was cancelled.
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
    /// A PNG could not be encoded or decoded (RND-09: [`crate::RgbaImage::from_png`]).
    #[error("invalid image: {0}")]
    Image(String),
}

impl Diagnostic for RenderError {
    fn user_message(&self) -> String {
        match self {
            RenderError::Gpu(e) => e.user_message(),
            other => other.to_string(),
        }
    }

    fn hint(&self) -> Option<String> {
        match self {
            RenderError::Gpu(e) => e.hint(),
            RenderError::DeviceMismatch => Some(format!(
                "Update the graphics driver, or set {WGPU_BACKEND_ENV} to try another backend."
            )),
            _ => None,
        }
    }

    fn severity(&self) -> Severity {
        match self {
            RenderError::Gpu(e) => e.severity(),
            RenderError::Cancelled(_) => Severity::Info,
            _ => Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        match self {
            RenderError::Gpu(e) => e.is_cancelled(),
            RenderError::Cancelled(_) => true,
            _ => false,
        }
    }
}
