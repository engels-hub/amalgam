//! Triangle meshes: half-edge/indexed storage, repair, remesh, decimate, booleans and analysis.
//!
//! Spec: S07. Lane: C.
//!
//! - [`IndexedMesh`] is the interchange type (flat arrays, tolerates anything a file holds).
//! - [`HalfEdgeMesh`] is a compact directed-edges structure for topology edits.
//! - [`MeshBody`] is the shared body stored by `amg-doc`, with a binary encoding.
//!
//! Positions are f64 millimetres. Indices are `u32`; [`INVALID`] (`u32::MAX`) marks "none".

#![warn(missing_docs)]

mod analysis;
mod attrs;
mod body;
mod boolean;
mod cut;
mod decimate;
mod edges;
mod error;
mod fit;
mod groups;
mod halfedge;
mod hash;
mod holefill;
mod indexed;
pub mod iso;
mod offset;
mod protect;
mod remesh;
mod repair;
mod segment;
mod selfint;
mod smooth;
mod soft;
mod spatial;
mod thickness;
mod weld;

#[cfg(feature = "corpus")]
pub mod corpus;

pub use analysis::{AnalysisReport, AnalyzeOpts, ShellInfo, analyze};
pub use attrs::{MeshAttrs, Rgba8, TriProperty};
pub use body::MeshBody;
pub use boolean::{BoolOp, BoolOpts, BoolReport, boolean, boolean_n};
pub use cut::{
    KeepSide, PlaneCutOpts, PlaneCutResult, Polyline3, erase_and_fill, plane_cut, reverse_normals,
    section, separate_shells,
};
pub use decimate::{
    CHUNK_MIN_FACES, ChunkedDecimateOpts, ChunkedDecimateReport, CollapseFilter, DecimateOpts,
    DecimateReport, DecimateTarget, FINAL_PASS_MAX_FACES, decimate, decimate_chunked,
    decimate_filtered,
};
pub use edges::{EdgeExtractOpts, MeshEdge, MeshEdgeKind, extract_edges};
pub use error::{MeshError, MeshResult, TopoError};
pub use fit::{FitOpts, FitResult, fit_group_primitives, fit_primitive};
pub use groups::{
    DEFAULT_GROUP, FaceGroupId, FaceGroupInfo, FaceGroups, GroupFingerprint, GroupOrigin,
    Primitive, PrimitiveKind, ShellSide,
};
pub use halfedge::{ConversionReport, HalfEdgeMesh, NonManifoldPolicy};
pub use holefill::{Fairing, HoleFillOpts, HoleFillReport, fill_holes, fill_holes_indexed};
pub use indexed::{IndexedMesh, NormalWeighting, Remap, RenderBuffers, WeldOpts};
pub use offset::{
    MAX_STRETCH, NormalOffsetOpts, ShellReport, offset_shell_normal, offset_shell_normal_unchecked,
};
pub use protect::{AutoProtectOpts, auto_protect_faces, faces_inside, or_flags};
pub use remesh::{EdgeLength, RemeshOpts, Sizing, remesh};
pub use repair::{
    RepairOpts, RepairReport, RepairStep, RepairStepKind, SmallShellFilter, UnresolvedIssue,
    orient_consistently, repair,
};
pub use segment::{SegmentOpts, segment_face_groups};
pub use selfint::{
    AutoSelfIntersectionOpts, AutoSelfIntersectionReport, GlobalCandidate, GlobalHealth,
    GlobalSelfIntersectionOpts, GlobalSelfIntersectionReport, RemoveSelfIntersectionsOpts,
    RemoveSelfIntersectionsReport, SelfIntersectOpts, SelfIntersectionMethod, faces_intersect,
    remove_self_intersections, remove_self_intersections_auto, remove_self_intersections_global,
    remove_self_intersections_with, self_intersections,
};
pub use smooth::{LaplacianWeights, SmoothMethod, SmoothOpts, smooth};
pub use soft::{
    Falloff, SOFT_PREVIEW_FACES, SoftPreview, SoftWeights, soft_pivot, soft_transform, soft_weights,
};
pub use spatial::{
    Bvh, BvhNode, BvhNodeKind, BvhOpts, ClosestPoint, DEFAULT_WINDING_BETA, MeshSpatial, RayHit,
    TriFeature,
};
pub use thickness::{
    ComputeBackend, ThicknessField, ThicknessOpts, wall_thickness, wall_thickness_field,
};

/// "No element" marker for `u32` indices.
pub const INVALID: u32 = u32::MAX;

/// Vertex index.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct VertexId(pub u32);

/// Face index.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct FaceId(pub u32);

/// Half-edge index (`3 × face + corner`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct HalfEdgeId(pub u32);
