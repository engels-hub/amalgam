//! Additive manufacturing: build orientation, overhang, supports, packing and slicer hand-off.
//!
//! Spec: S16. Lane: G.
//!
//! AM-01 provides [`machine`] (machine profiles, build volumes, the library and its TOML
//! format) plus the minimal [`place::Placement`] and [`overhang::AnalysisSettings`] types that
//! the print-setup record in `amg-features::am` stores. AM-02 and AM-03 extend those modules.
//! AM-10 adds [`import`] (machine profiles from OrcaSlicer, PrusaSlicer and Chitubox).
//! AM-07 adds [`printability`] (thin walls, small features, layer islands and bridges from a
//! sliced preview). AM-15 adds [`resin`] (suction cups, trapped resin, enclosed cavities with
//! drain-hole suggestions, the per-layer cross-section area and islands at the pixel grid).
//! AM-04 adds [`orient`] (build-orientation optimisation: stable hull poses, normal clusters,
//! Fibonacci candidates, pattern-search refinement, score presets and guards; CPU reference).
//! AM-05 adds [`arrange`] (2D plate packing: convex footprints, spacing, no-fit-polygon
//! bottom-left fill over yaw steps, overflow to new plates).
//! AM-08 adds [`supports`] (tree support preview: support points, downward merging within the
//! α cone, resin tips and raft, preview mesh, volume and contact count, export geometry).

pub mod arrange;
mod error;
pub mod handoff;
pub mod import;
pub mod machine;
pub mod orient;
pub mod overhang;
pub mod place;
pub mod printability;
pub mod resin;
pub mod supports;

pub use error::AmError;
