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
//! - IMP-08 modeling features, each with its generic dialog: [`ImplicitFromBodyFeature`]
//!   (`implicit.from_body`, Implicit from Body), [`ImplicitCombineFeature`]
//!   (`implicit.combine`, smooth booleans), [`ImplicitShellFeature`] (`implicit.shell`,
//!   variable thickness), [`ImplicitOffsetFeature`] (`implicit.offset`) and
//!   [`ImplicitToMeshFeature`] (`implicit.to_mesh`, Convert to Mesh). Mesh and solid operands
//!   enter as `MeshSdf` nodes ([`operand_graph`]) and results stay implicit (QUESTIONS #63).
//!   Graded values are [`ThicknessParam`]s (a constant, or a [`RampParams`] of a
//!   [`FieldParam`]).
//!
//! Lattices (IMP-15) build on these.
//! Call [`link`] from a binary or test so the registrations are linked in.

mod base;
mod combine;
mod dialog;
mod error;
mod export;
mod from_body;
mod modeling_dialog;
mod operand;
mod params;
mod primitive;
mod shell;
#[cfg(test)]
mod tests;
mod to_mesh;

pub use crate::mesh::OutputMode;
pub use base::{emit, emit_created, input_graph};
pub use combine::{ImplicitCombineFeature, MAX_IMPLICIT_TOOLS};
pub use error::ImplicitFeatureError;
pub use export::{
    ExportQuality, MeshCache, MeshCacheStats, MeshPurpose, SHARED_BUDGET, cached_mesh,
    mesh_for_export,
};
pub use from_body::ImplicitFromBodyFeature;
pub use operand::{
    Band, MIN_AUTO_BAND, Operand, OperandSource, auto_band, mesh_band, mesh_graph, operand_graph,
};
pub use params::{
    FieldParam, RampParams, ThicknessParam, check_expression, describe_expr_error, parse_expression,
};
pub use primitive::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams, primitive_graph};
pub use shell::{ImplicitOffsetFeature, ImplicitShellFeature};
pub use to_mesh::{ImplicitToMeshFeature, MAX_MESH_CELLS};

/// Forces the registrations of this module to be linked (registry `link()` convention).
pub fn link() {}
