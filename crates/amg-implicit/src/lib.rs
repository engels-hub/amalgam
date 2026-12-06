//! Implicit modeling: SDF expression graph, GPU evaluation, lattices and meshing.
//!
//! Spec: S08. Lane: C. Design note: `docs/notes/implicit-modeling.md`.
//!
//! Implemented so far:
//! - [`graph`] (IMP-01): [`SdfGraph`] built with a [`GraphBuilder`] (primitives, similarity
//!   transforms, sharp and smooth booleans, offsets, shells, mesh SDFs), with conservative
//!   bounds, a Lipschitz bound, a register [`graph::Tape`], CPU f64 point / gradient /
//!   interval evaluation, the `AMGI` binary encoding and a blake3 [`GraphHash`]. It is an
//!   [`amg_mesh::iso::ScalarField`].
//! - [`sdf::MeshSdf`] (IMP-03): exact narrow-band signed distance to a triangle mesh, an
//!   [`amg_mesh::iso::ScalarField`].
//! - [`eval`] (IMP-02): [`sample`] of a graph into sparse f16 bricks ([`SdfBricks`], CMP-02
//!   storage) with tile/brick interval pruning, on the GPU ([`GpuEvaluator`], one WGSL tape
//!   interpreter) or the CPU.
//! - [`meshing`] (IMP-04): [`to_mesh`], dual contouring with one vertex per marching-cubes
//!   patch, QEF sharp features, a MESH-02 check with a MESH-17 fallback, MESH-19
//!   self-intersection relaxation and count, and optional MESH-07 decimation.
//! - [`grid`] (IMP-12): [`SampledGrid`], sparse f16 grids with trilinear values, conservative
//!   intervals and a data-derived Lipschitz bound, baked from any field
//!   ([`SampledGrid::bake`], [`SampledGrid::bake_mesh`]) or given densely
//!   ([`SampledGrid::from_dense`]); [`Node::Grid`] on the CPU and the GPU, and
//!   [`SdfGraph::with_baked_meshes`] for sampling graphs with mesh SDFs on the GPU.
//! - [`lattice`] (IMP-06): TPMS (5 kinds, sheet / network), periodic strut lattices from
//!   [`UnitCell`]s (6 built-ins and custom), explicit [`BeamGraph`]s of round cones with
//!   [`BeamGraph::from_periodic`] clipping, and [`Node::InBody`] (lattice ∩ body, skin with open
//!   faces, solid regions).
//! - [`lattice::conformal`] (IMP-09): conformal lattices through a [`UvwMap`]
//!   ([`CylindricalMap`], [`SphericalMap`], [`SweepMap`]): TPMS through the map
//!   ([`LatticeNode::with_map`]) and strut cells instanced in lattice coordinates
//!   ([`BeamGraph::from_conformal`]).
//! - [`field`] (IMP-16): field nodes ([`FieldNode`]: distance, [`FieldExpr`] expressions,
//!   projected [`GrayImage`]s, sampled grids) that drive offsets, shells and lattice
//!   thickness through a [`Ramp`], with Lipschitz bounds; [`BeamGraph::graded`] per-node strut
//!   radii.
//! - [`preview`] (IMP-05): the viewport ray march of sampled bricks ([`RayMarcher`],
//!   [`PreviewVolume`]) into the S10 external layer.
//! - [`connect`] (IMP-10): automated modeling, a shape that connects chosen faces and keeps a
//!   clearance to obstacles (routed tubes, face pads, smooth unions, obstacle cuts) as a graph.
//!
//! With the `fidget-bench` feature, `tests/fidget_oracle.rs` and `benches/graph_eval.rs`
//! compare the evaluator with [fidget](https://github.com/mkeeter/fidget) (dev only).

#![deny(unsafe_op_in_unsafe_fn)]
#![warn(missing_docs)]

pub mod connect;
pub mod eval;
pub mod field;
pub mod graph;
pub mod grid;
pub mod interval;
pub mod lattice;
pub mod meshing;
pub mod preview;
pub mod sdf;

use amg_core::{Diagnostic, Severity};

pub use connect::{ConnectInput, ConnectParams, Connection, Port, connect};
pub use eval::{GpuEvaluator, SampleRequest, SdfBricks, sample};
pub use field::{FieldExpr, FieldExprError, FieldNode, GrayImage};
pub use graph::{
    GraphBuilder, GraphHash, Node, NodeId, Primitive, Ramp, RampCurve, Scalar, SdfGraph, Similarity,
};
pub use grid::{GridKind, SampledGrid};
pub use interval::Interval;
pub use lattice::{
    Beam, BeamGraph, ConformalMap, CylindricalMap, LatticeKind, LatticeNode, Skin, SolidRegion,
    SphericalMap, StrutCell, SweepMap, TpmsKind, TpmsMode, UnitCell, UvwMap,
};
pub use meshing::{MeshFallback, MeshOpts, MeshReport, to_mesh};
pub use preview::{PreviewVolume, RayMarcher};
pub use sdf::MeshSdf;

/// Errors of the implicit modeling crate.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ImplicitError {
    /// The region `d ≤ 0` has no finite bounding box.
    #[error("graph is unbounded; intersect lattices and half-spaces with a bounded shape")]
    Unbounded,
    /// A transform with non-uniform scale (or shear).
    #[error("non-uniform scale breaks the distance property")]
    NonUniformScale,
    /// A node value is out of its domain, or a node id does not exist.
    #[error("invalid value for {field}: {msg}")]
    InvalidValue {
        /// The offending field.
        field: &'static str,
        /// What is wrong with it.
        msg: String,
    },
    /// The tape needs more registers than the limit.
    #[error("graph needs more than {0} registers")]
    TapeTooLarge(u32),
    /// GPU failure (IMP-02).
    #[error("GPU: {0}")]
    Gpu(String),
    /// Bad or truncated `AMGI` data, or an I/O error while writing it.
    #[error("encoding: {0}")]
    Encoding(String),
    /// A mesh operation failed.
    #[error(transparent)]
    Mesh(#[from] amg_mesh::MeshError),
    /// The operation was cancelled.
    #[error(transparent)]
    Cancelled(#[from] amg_core::Cancelled),
    /// A field expression does not parse (IMP-16); the error carries the byte span.
    #[error("field expression: {0}")]
    FieldExpr(#[from] FieldExprError),
}

/// `Result` with [`ImplicitError`].
pub type ImplicitResult<T> = Result<T, ImplicitError>;

impl Diagnostic for ImplicitError {
    fn hint(&self) -> Option<String> {
        match self {
            ImplicitError::Unbounded => {
                Some("Intersect the lattice or plane with a bounded body.".to_owned())
            }
            ImplicitError::NonUniformScale => {
                Some("Use a uniform scale; stretch the parameters instead.".to_owned())
            }
            ImplicitError::Mesh(e) => e.hint(),
            _ => None,
        }
    }

    fn severity(&self) -> Severity {
        match self {
            ImplicitError::Cancelled(_) => Severity::Info,
            ImplicitError::Mesh(e) => e.severity(),
            _ => Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        match self {
            ImplicitError::Cancelled(_) => true,
            ImplicitError::Mesh(e) => e.is_cancelled(),
            _ => false,
        }
    }
}

/// Where heavy evaluation runs. `Auto` = GPU when a `Gpu` is given, else CPU.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Backend {
    /// GPU when available, else CPU.
    #[default]
    Auto,
    /// Always the CPU (f64 reference).
    Cpu,
    /// Always the GPU.
    Gpu,
}
