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
//! - IMP-15: [`LatticeFeature`] (`implicit.lattice`, Volumetric Lattice, Design > Solid >
//!   Create): a TPMS or strut lattice inside a solid, mesh or implicit body, with cell size,
//!   rotation, uniform or graded thickness, skin with open faces, solid regions and a
//!   minimum-feature warning; its dialog shows a cell gallery with pictograms generated from
//!   the cell geometry ([`cell_pictogram`]). Faces of mesh and solid bodies are read through
//!   [`prepare`] (cached spatial indexes) and [`resolve_faces`]; graded values can also follow
//!   the distance to picked faces ([`FieldParam::DistanceToFaces`]).
//!
//! - IMP-10: [`ImplicitConnectFeature`] (`implicit.connect`, Automated Modeling in
//!   Design > Solid > Create): tubes routed between two or more picked faces around obstacle
//!   bodies (with a clearance), face pads and smooth unions, as a new implicit body
//!   ([`amg_implicit::connect`]).
//!
//! Call [`link`] from a binary or test so the registrations are linked in.

mod base;
mod combine;
mod connect;
mod connect_dialog;
mod dialog;
mod error;
mod export;
mod faces;
mod from_body;
mod lattice;
mod lattice_dialog;
mod modeling_dialog;
mod operand;
mod params;
mod pictogram;
mod primitive;
mod shell;
#[cfg(test)]
mod tests;
mod to_mesh;

pub use crate::mesh::OutputMode;
pub use base::{emit, emit_created, input_graph};
pub use combine::{ImplicitCombineFeature, MAX_IMPLICIT_TOOLS};
pub use connect::{
    CONNECT_KIND, ConnectValues, DEFAULT_CLEARANCE, DEFAULT_SMOOTHNESS, DEFAULT_TUBE_DIAMETER,
    ImplicitConnectFeature, connect_values,
};
pub use error::ImplicitFeatureError;
pub use export::{
    ExportQuality, MeshCache, MeshCacheStats, MeshPurpose, SHARED_BUDGET, cached_mesh,
    mesh_for_export,
};
pub use faces::{
    FacePick, PreparedBody, clear_prepared_bodies, prepare, resolve_faces, sub_mesh,
    tessellate_grouped,
};
pub use from_body::ImplicitFromBodyFeature;
pub use lattice::{
    AUTO_BAKE_TRIANGLES, BAKE_CELLS_ACROSS, BodyFieldParam, CellSizeParam, ConformalParam,
    ConformalValues, DEFAULT_MIN_FEATURE, LatticeCellParam, LatticeFeature, LatticeValues,
    MAX_AUTO_BAKE_CELL, MAX_CELLS_AROUND, SkinParams, SolidRegionParams, auto_bake_cell,
    conformal_radii, conformal_values, lattice_rotation, lattice_values, min_feature_warnings,
};
pub use lattice_dialog::{LATTICE_KIND, cell_option_ids};
pub use operand::{
    Band, MIN_AUTO_BAND, Operand, OperandSource, auto_band, mesh_band, mesh_graph, operand_graph,
};
pub use params::{
    FieldParam, RampParams, ThicknessParam, check_expression, describe_expr_error, parse_expression,
};
pub use pictogram::{cell_pictogram, mode_pictogram};
pub use primitive::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams, primitive_graph};
pub use shell::{ImplicitOffsetFeature, ImplicitShellFeature};
pub use to_mesh::{ImplicitToMeshFeature, MAX_MESH_CELLS};

/// Forces the registrations of this module to be linked (registry `link()` convention).
pub fn link() {}
