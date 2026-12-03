//! Solid modeling features (S04, lane A): the shared framework (body operations, tools,
//! profiles, errors) and the features built on it.
//!
//! - [`common`]: [`BodyOp`], [`OpTarget`], [`ToolBody`], [`SolidTool`], [`ToolRegistration`]
//!   ([`register_tool!`](crate::register_tool)), [`apply_body_op`], [`simplify`], input helpers.
//! - [`profile`]: profile regions → planar faces ([`profile_faces`], [`to_curve2d`]).
//! - [`error`]: [`SolidError`] and [`kernel_failure`] (failing sub-shapes highlighted).
//! - [`extent`]: extents and directions.
//! - [`extrude`]: `solid.extrude` (SOL-01 framework, SOL-02 every start, direction and extent).
//! - [`revolve`]: `solid.revolve` (SOL-03).
//! - [`pattern`]: `solid.pattern` and `solid.mirror` (SOL-08).
//! - [`primitive`]: `solid.box`, `solid.cylinder`, `solid.sphere` and `solid.torus` (SOL-04).
//! - [`coil`]: `solid.coil` (SOL-19); [`pipe`]: `solid.pipe` (SOL-19).
//! - [`component`]: "New component", component patterns and mirrors (SOL-24).
//! - [`combine`]: `solid.combine` (SOL-07).
//! - [`split`]: `solid.split_body` and `solid.split_face` (SOL-07).
//! - [`moves`]: `solid.move` and `solid.align` (SOL-09).
//! - [`face_ops`]: `solid.offset_face`, `solid.replace_face`, `solid.delete_face` and the
//!   press-pull dispatch (SOL-09).
//! - [`fillet`]: `solid.fillet` and `solid.chamfer` (SOL-05), and the corpus-harness entry
//!   point [`fillet::harness::run_fillet`].
//! - [`shell`]: `solid.shell` and `solid.thicken` (SOL-06).
//! - [`draft`]: `solid.draft` (SOL-06).
//! - [`transform`]: `solid.scale` (SOL-06).
//! - [`sweep`]: `solid.sweep` (SOL-10).
//! - [`loft`]: `solid.loft` (SOL-11) on S20's loft builder, and the corpus-harness entry point
//!   [`loft::harness::run_loft`].
//! - [`emboss`]: `solid.emboss` (SOL-26).
//! - [`rib`]: `solid.rib` and `solid.web` (SOL-13).
//! - [`surface`]: `solid.patch`, `solid.stitch`, `solid.unstitch` and `solid.reverse_normal`
//!   (SOL-27, the SURFACE tab's repair tools).
//! - [`boundary_fill`]: `solid.boundary_fill` (SOL-14).
//! - [`hole`]: `solid.hole` (SOL-12) and [`cosmetic_threads`]; [`standards`]: the ISO metric
//!   thread and hole tables.
//!
//! Without the `occt` feature every kernel call fails with "geometry kernel is not available
//! in this build", so solid features compute to a clear `Kernel` error.

pub mod boundary_fill;
pub mod coil;
pub mod combine;
pub mod common;
pub mod component;
pub mod draft;
pub mod emboss;
pub mod error;
pub mod extent;
pub mod extrude;
pub mod face_ops;
pub mod fillet;
pub mod hole;
pub mod loft;
pub mod moves;
pub mod pattern;
pub mod pipe;
pub mod primitive;
pub mod profile;
pub mod revolve;
pub mod rib;
pub mod shell;
pub mod split;
pub mod standards;
pub mod surface;
pub mod sweep;
pub mod thread;
pub mod transform;

pub use boundary_fill::{BoundaryFill, CellRef};
pub use coil::{Coil, CoilSection, CoilSize, SectionPosition};
pub use combine::Combine;
pub use common::{
    BodyOp, OpTarget, SolidTool, ToolBody, ToolRegistration, apply_body_op, input_solid, op_kernel,
    resolve_subs, simplify, tangent_blend_faces, tangent_chain_edges, tangent_chain_faces, tool_of,
};
pub use draft::{Draft, DraftSides};
pub use emboss::{Emboss, EmbossKind, EmbossPlacement};
pub use error::{SolidError, kernel_failure};
pub use extent::{Direction, Extent, ExtentSide, Start, ThinSide, ThinSpec};
pub use extrude::Extrude;
pub use face_ops::{DeleteFace, OffsetFace, ReplaceFace};
pub use fillet::{
    BodyEdges, Chamfer, ChamferKind, ChamferSet, CornerSetback, CornerType, Fillet, FilletRadius,
    FilletSet, PlannedEdge, VarRadius,
};
pub use hole::{
    CosmeticThread, DrillPoint, Fit, Hole, HolePlacement, HoleType, TapType, cosmetic_threads,
};
pub use loft::{Loft, LoftEnd, LoftGuide, LoftMapPoint, LoftSection};
pub use moves::{Align, Move, MoveSpec};
pub use pattern::{
    AngleSpan, ComputeType, Mirror, PathOrientation, Pattern, PatternDir, PatternKind,
    PatternObjects, Spacing,
};
pub use pipe::Pipe;
pub use primitive::{BoxPrim, CylinderPrim, PrimitiveFrame, SpherePrim, TorusPrim};
pub use profile::{
    ProfileFace, ProfileSource, Wall, WallBoundary, WallEdge, cap_source, face_edge_source,
    profile_faces, region_source, tag_of, tag_source, to_curve2d,
};
pub use revolve::Revolve;
pub use rib::{Rib, RibDepth, RibMode, Web};
pub use shell::{BodyFaces, PlannedFace, Shell, ShellDirection, Thicken};
pub use split::{SilhouetteSplit, SplitBody, SplitFace, SplitFaceTool};
pub use standards::ThreadSize;
pub use surface::{Patch, PatchContinuity, ReverseNormal, Stitch, Unstitch};
pub use sweep::{RailScaling, Sweep, SweepMode, SweepOrientation};
pub use thread::Thread;
pub use transform::{Scale, ScaleKind};

/// Forces this module's feature, tool and dialog registrations to be linked.
pub fn link() {}
