//! Catmull-Clark subdivision modeling with creases and SubD to NURBS conversion.
//!
//! Spec: S09. Lane: C. Design: `docs/notes/subd-modeling.md`.
//!
//! - [`SubdCage`]: the polygon control cage (n-gon half-edge mesh, stable never-reused ids,
//!   sharpness and freeze tags, `AMGS` encoding, blake3 content hash). Immutable: edits return
//!   a new cage.
//! - [`SubdOptions`]: OpenSubdiv `Sdc::Options` semantics (boundary interpolation, crease
//!   method, triangle rule).
//! - [`eval`]: uniform Catmull–Clark refinement with OpenSubdiv's smooth / dart / crease /
//!   corner rules, semi-sharp creases and limit masks. OpenSubdiv itself is only a test oracle
//!   (feature `osd-oracle`, fixtures under `testdata/subd/osd/`).
//! - [`SubdMesh`]: the evaluated Form body (`BodyGeom::Form`): a shared cage with lazily built
//!   stencil and patch caches, and triangle meshes of the limit surface (`to_mesh`,
//!   `to_mesh_tol`).
//! - [`serde_b64`]: a cage as base64 `AMGS` text (the `form.create` feature in `design.json`).

#![warn(missing_docs)]

mod cage;
pub mod convert;
mod encode;
mod error;
pub mod eval;
mod mesh;
mod options;
pub(crate) mod rules;
pub mod serde_b64;
pub mod symmetry;

pub use cage::{CageBuilder, EdgeId, FaceId, HalfEdgeId, SubdCage, VertId};
pub use error::{SubdError, SubdResult};
pub use mesh::SubdMesh;
pub use options::{BoundaryInterp, CreaseMethod, SubdOptions, TriangleRule};

/// Sharpness of an infinitely sharp edge or vertex (OpenSubdiv `SHARPNESS_INFINITE`).
/// Sharpness values are `f32` tags in `[0, SHARPNESS_INFINITE]`; `0` is smooth.
pub const SHARPNESS_INFINITE: f32 = 10.0;
