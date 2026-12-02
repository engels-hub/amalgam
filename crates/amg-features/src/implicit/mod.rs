//! Implicit features (S08, lane C): implicit (SDF) bodies in the timeline.
//!
//! An implicit body is `BodyGeom::Implicit(Arc<SdfGraph>)` in `amg-doc` (ADR-014). Features
//! are serde structs whose numeric fields are `Expr`s (they become model parameters when the
//! feature enters a design); `compute` evaluates them and builds an `amg_implicit::SdfGraph`.
//! The graph holds evaluated f64 values only and is stored in `.amg` files as `AMGI` bytes.
//!
//! This module holds (IMP-11):
//! - [`ImplicitFeatureError`]: why an implicit feature failed, mapped onto `FeatureError`.
//! - [`input_graph`] and [`emit`] / [`emit_created`]: the shared input lookup and result
//!   emission ([`OutputMode`] is the one of the mesh features).
//! - [`ImplicitPrimitiveFeature`] (`implicit.primitive`): a primitive SDF ([`PrimitiveParams`])
//!   placed by [`PlacementParams`], as a new body.
//! - [`mesh_for_export`] / [`cached_mesh`] (IMP-13): the mesh of an implicit body for export
//!   and display, cached by (graph hash, cell size) in [`MeshCache`].
//! - The `implicit.primitive` dialog (UI-05 generic renderer; Design > Solid > Create).
//!
//! The modeling features (IMP-08), lattices (IMP-15) and fields (IMP-16) build on these.
//! Call [`link`] from a binary or test so the registrations are linked in.

mod base;
mod dialog;
mod error;
mod export;
mod primitive;
#[cfg(test)]
mod tests;

pub use crate::mesh::OutputMode;
pub use base::{emit, emit_created, input_graph};
pub use error::ImplicitFeatureError;
pub use export::{
    ExportQuality, MeshCache, MeshCacheStats, MeshPurpose, SHARED_BUDGET, cached_mesh,
    mesh_for_export,
};
pub use primitive::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams, primitive_graph};

/// Forces the registrations of this module to be linked (registry `link()` convention).
pub fn link() {}
