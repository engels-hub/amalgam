# S14 — Generative design & shape optimization

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P1 (core) / P2 (outcome explorer, extra constraints) |
| **Crates** | `amg-topopt`, `amg-features::sim::generative` (study record, jobs, outcome body), `amg-ui::generative` (Generative workspace) |
| **Lane** | F |
| **Depends on** | S13 (FEM-01 study pattern, FEM-13 load cases, FEM-04/FEM-14 validation FEA); S15 (CMP-01 kernels, CMP-03 coarse Cholesky, CMP-05 multigrid, CMP-08 PCG driver, CMP-04 for GEN-19); S08 (IMP-03 `MeshSdf`, IMP-04 `to_mesh`, IMP-12 `SampledGrid`); S07 (MESH-03 `MeshSpatial`); S02 (BREP-08 tessellation); S01 (DOC-05 `SetExt`, DOC-07 blobs, DOC-08 baked payloads); S16 (AM-02, tests of GEN-06); S17 (MAT-06); S10/S11 (overlays, workspace) |
| **Parity** | `03-fusion-parity.md` §Generative design — Fusion's flagship cloud feature, local here |

Design note: [`docs/notes/generative-design.md`](../notes/generative-design.md) (Fusion behaviour,
grid, voxel FE and multigrid, BC mapping, optimisation, AM filter, conversion, verification,
budgets).

## Summary
Local, GPU-accelerated topology optimization wrapped in Fusion's generative design workflow:
define design space (preserve geometry, obstacle geometry, starting shape, symmetry planes),
load cases, objectives & limits, manufacturing constraints (**additive with build direction
and overhang angle** first), materials; generate multiple outcomes in the background;
explore/compare; convert an outcome into a smooth, watertight, editable body.

## Scope
**In:**
- Generative study as an extension record (`gen.study`), precheck, out-of-date tracking.
- Design-space voxel grid from preserves, obstacles (with offsets), starting shape, bounds,
  axis-aligned symmetry planes.
- S13 load cases (FEM-13) mapped to voxel node constraints and loads; gravity.
- Matrix-free H8 elasticity with geometric-multigrid PCG, GPU (wgpu) and CPU reference.
- SIMP + density filter + Heaviside projection; OC and MMA; max stiffness with a mass target,
  min mass with safety factor and displacement limits; several load cases.
- Additive overhang filter (build direction ±X/±Y/±Z, angle 30°–60°), minimum thickness.
- Outcome storage, background run jobs, live preview; outcome → watertight mesh or implicit body;
  validation FEA of the converted body.
- P2: outcome batches and explorer, robust min/max member size, frequency limit, shape
  optimisation of an existing body. P3: level set, milling/2-axis/casting constraints.

**Out:**
- The FE solver for tets, meshing, result display → S13 (reused for validation).
- Generic GPU kernels, PCG driver, sparse direct solver → S15.
- Implicit modelling, meshing of SDFs → S08 (used for conversion).
- Build orientation optimisation and supports → S16 (S14 only constrains overhang).
- Outcome → SubD/B-rep → S09 later. Arbitrary (non-axis) build directions and tilted symmetry
  planes: six axis directions now (owner, QUESTIONS #91); a rotated grid frame is GEN-20 (P3).
- Fusion's "remove rigid body modes" (inertia relief): later, no WP.

## Design
Full detail and the reasoning are in the design note. Summary:

- **Layering.** `amg-topopt` is document-agnostic, like `amg-fem`: it takes triangle meshes,
  `amg_fem::model::LoadCase`s and target triangles, and returns outcomes. The document side
  (record, BC resolution, jobs, outcome body feature, validation) is
  `amg-features::sim::generative`, a submodule of lane F's `sim` module. `amg-ui::generative` is
  the workspace. No crate or lane change.
- **Discretization:** regular voxel grid, axis-aligned with the world, over the design-space
  bounds (default: bbox of preserves, starting shape and load targets, padded 10 %). Element
  centres classify as `Preserve` (dilated half a cell), `Obstacle` (with offset), `Design` or
  `Void` using `MeshSdf` (IMP-03). Symmetry planes lie on node planes; mirrored elements share a
  variable. Resolution by voxel count (default 1 M for the final run, with a 125 k "quick preview" button; owner, QUESTIONS #92) or size; up to 8 M voxels.
- **Solver:** trilinear H8, one `Ke`, SIMP moduli (`p = 3`, `E_min = 1e-6 E_0`), matrix-free
  node-wise operator (deterministic, no atomics), PCG preconditioned by a geometric-multigrid
  V-cycle (re-discretised coarse levels, Chebyshev–Jacobi smoother, CPU Cholesky at ≤ 40 k DOF).
  GPU kernels are generic over `R: GpuReal` (f64 where the device has `SHADER_F64`, else f32; ADR-004
  note), f64 on the CPU reference. Constraints are per-node projectors (fixed, pin,
  frictionless, symmetry); prescribed non-zero displacement is refused.
- **Method:** density filter (cone up to 4 h, Helmholtz PDE filter beyond), Heaviside projection
  with β continuation 1→16, 100 iterations by default. OC for max stiffness with one mass
  constraint; own MMA (Svanberg) for everything else. Level set is GEN-11 (P3).
- **Objectives / constraints:** max stiffness s.t. mass target (weighted compliance over load
  cases); min mass s.t. per-case stress p-norm (`qp`-relaxed von Mises, `σ_y / SF`) and an
  optional displacement p-norm limit; gravity as a design-dependent load; frequency limit P2.
- **Manufacturing constraints:** Langelaar AM filter (5-cell plus stencil, conservative) along the
  chosen build axis; angles other than 45° by voxel aspect `h_build = h tan α`; minimum thickness
  → filter radius (P1), robust eroded/dilated formulation for guaranteed min/max size (P2);
  milling/casting P3.
- **Outcomes:** one per (material × method), queued one at a time on the GPU, each a cancellable
  job storing a header in the record and a density blob (`AMGGENO1`). Live preview every 5
  iterations. Explorer (thumbnails, scatter, filters, compare, iteration slider) is P2.
- **Post-processing:** density → cubic grid → redistanced SDF → optional smoothing →
  `SampledGrid::from_dense` → smooth union with the exact preserve SDFs, minus offset obstacles →
  `to_mesh` (IMP-04, watertight) → baked `gen.outcome_body` feature (mesh body by default,
  implicit one click away; owner, QUESTIONS #90) → validation FEA with S13 (TET10) on the converted body.
- **Shape optimization (Fusion simulation feature):** the same machinery with the design space
  restricted to an existing body (remove material only), keep regions as preserves and a mass
  target; result shown as a keep/remove overlay (S10 ghost layer), convertible like an outcome.

## Interfaces
Provisional Rust signatures. Names may change during implementation, but these shapes are what
`amg-features`, `amg-ui`, `amg-script` and tests code against. Units are canonical (mm, t, s →
N, MPa). Types from S13 (`amg_fem::model::*`, `amg_features::sim::*`) and S08
(`amg_implicit::*`) are used as declared in those specs.

```rust
// ───────────────────────────── amg_topopt (crate root) ─────────────────────────────
// Deps: amg-core, amg-jobs, amg-compute, amg-fem, amg-implicit, amg-mesh; serde, thiserror (GEN-01); rayon (GEN-02).
// GEN-01 landed (crates/amg-topopt/src/{lib,grid,fe,opt}.rs): `Axis`, `AxisDir`, `TopoptError`,
// `grid::{Resolution, GridFrame, MAX_VOXELS, DEFAULT_VOXELS, PREVIEW_VOXELS}`,
// `fe::{FeSettings, SolveInfo, estimate_bytes, dof_vector_bytes}` and the serialized `opt` types
// (MassTarget, Objective, Limits, Manufacturing, Optimizer, Robust, OptSettings,
// IterationSummary, OutcomeStatus, OutcomeMetrics). Their serde shapes are part of `gen.study`
// v1: changing one needs a record version bump and a `migrate_gen_study` step.
use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::{Gpu, JobCtx};
use std::sync::Arc;

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum Axis { X, Y, Z }
impl Axis {                                      // GEN-01
    pub const ALL: [Axis; 3];
    pub fn index(self) -> usize;                 // X = 0, Y = 1, Z = 2
    pub fn unit(self) -> Vec3;
    pub fn name(self) -> &'static str;           // "X"
}
/// A world axis with a sign: build directions and symmetry normals.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct AxisDir { pub axis: Axis, pub positive: bool }
impl AxisDir {                                   // GEN-01
    pub const PLUS_Z: AxisDir;
    pub const ALL: [AxisDir; 6];                 // Fusion's "all directions": one outcome each
    pub fn unit(self) -> Vec3;
    pub fn label(self) -> String;                // "+Z", "-X"
}

pub mod grid {                                   // GEN-01 (frame, sizing), GEN-02 (rest)
    use super::*;
    /// Axis-aligned element grid. Element (i,j,k) spans origin + (i,j,k)⊙h .. +1; x fastest.
    pub const MAX_VOXELS: u64 = 8_000_000;       // GEN-01: precheck `too-many-voxels`
    pub const DEFAULT_VOXELS: u64 = 1_000_000;   // QUESTIONS #92
    pub const PREVIEW_VOXELS: u64 = 125_000;     // QUESTIONS #92
    pub const MAX_MG_LEVELS: u32 = 12;           // GEN-02
    pub const BOUNDS_PADDING: f64 = 0.1;         // GEN-02: default bounds padding per side
    pub const THIN_PRESERVE_SHARE: f64 = 0.2;    // GEN-02: thin-preserve warning threshold
    pub const NO_OWNER: u16 = u16::MAX;          // GEN-02: `DesignGrid::owner` of free cells
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct GridFrame { pub origin: Point3, pub h: [f64; 3], pub dims: [u32; 3] }
    impl GridFrame {                             // landed in GEN-01
        pub fn elem_count(&self) -> usize;
        pub fn node_count(&self) -> usize;
        pub fn elem_count_u64(&self) -> u64;     // saturating
        pub fn node_count_u64(&self) -> u64;
        pub fn elem_index(&self, ijk: [u32; 3]) -> usize;
        pub fn elem_ijk(&self, e: usize) -> [u32; 3];
        pub fn elem_center(&self, e: usize) -> Point3;
        pub fn elem_at(&self, p: Point3) -> Option<[u32; 3]>;
        pub fn bounds(&self) -> Aabb3;
        /// bounds → h (`Voxels(n)`: cell volume V/n; additive: h_build = h·tan α) → dims =
        /// ceil(size/h). No symmetry or MG rounding (the GEN-01 precheck estimate).
        pub fn plan(bounds: &Aabb3, resolution: Resolution, build: Option<(AxisDir, f64)>) -> Result<GridFrame, TopoptError>;
        // GEN-02 additions:
        pub fn elem_center_ijk(&self, ijk: [u32; 3]) -> Point3;   // origin + (ijk + ½)⊙h
        pub fn node_index(&self, ijk: [u32; 3]) -> usize;         // x fastest, 0..=dims
        pub fn node_ijk(&self, n: usize) -> [u32; 3];
        pub fn node_position(&self, ijk: [u32; 3]) -> Point3;     // origin + ijk⊙h
        pub fn h_min(&self) -> f64;
        /// `plan`'s h on the symmetric hull of `bounds`; each symmetry plane on node plane m
        /// with dims = 2m; dims multiples of 2^(mg_levels−1), extra cells split evenly except
        /// along an additive build axis (grid starts at the build-plate side). Planes returned
        /// in input order. Invalid: bad bounds/planes, mg_levels > MAX_MG_LEVELS, > MAX_VOXELS.
        pub fn plan_aligned(bounds: &Aabb3, resolution: Resolution, build: Option<(AxisDir, f64)>,
                            symmetry: &[(Axis, f64)], mg_levels: u32) -> Result<(GridFrame, Vec<SymmetryPlane>), TopoptError>;
    }
    #[repr(u8)]
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
    pub enum Cell { Void = 0, Design = 1, Preserve = 2, Obstacle = 3 }
    impl Cell {
        pub fn priority(self) -> u8;               // Preserve 3 > Obstacle 2 > Design 1 > Void 0
        pub fn fixed_density(self) -> Option<f32>; // Preserve 1, Obstacle/Void 0, Design None
    }
    /// Symmetry plane on a node plane of the grid (normal = axis); dims[axis] == 2·node_plane.
    #[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub struct SymmetryPlane { pub axis: Axis, pub node_plane: u32 }
    impl SymmetryPlane { pub fn mirror(&self, i: u32) -> u32; }   // 2·node_plane − 1 − i
    /// One closed body of the design space (world frame) with its offset (≥ 0).
    #[derive(Clone, Debug)]
    pub struct SpaceBody { pub sdf: Arc<amg_implicit::MeshSdf>, pub bounds: Aabb3, pub offset: f64, pub label: String }
    impl SpaceBody {
        pub fn new(sdf: Arc<amg_implicit::MeshSdf>, offset: f64, label: impl Into<String>) -> SpaceBody; // bounds = mesh box
        /// MESH-03 BVH + winding tree (cancellable) + MeshSdf (band offset + 2 mm).
        pub fn from_mesh(mesh: Arc<amg_mesh::IndexedMesh>, offset: f64, label: impl Into<String>, ctx: &JobCtx) -> Result<SpaceBody, TopoptError>;
    }
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Resolution { Voxels(u64), Size(f64) }
    impl Default for Resolution { fn default() -> Self; }   // Voxels(DEFAULT_VOXELS)
    impl Resolution { pub fn is_valid(&self) -> bool; }
    #[derive(Clone, Debug)]
    pub struct DesignSpace {
        pub preserves: Vec<SpaceBody>,
        pub obstacles: Vec<SpaceBody>,
        pub starting_shape: Option<SpaceBody>,
        pub restrict_to_starting_shape: bool,
        pub bounds: Option<Aabb3>,                // None = default_bounds
        pub extra_bounds: Vec<Aabb3>,             // load-target boxes from the caller
        /// World planes `x_axis = at`; must be axis-aligned (the caller checks tilt).
        pub symmetry: Vec<(Axis, f64)>,
        pub resolution: Resolution,
        /// Additive studies: build axis and overhang angle set the voxel aspect (note §7.2).
        pub build: Option<(AxisDir, f64 /* α, rad */)>,
        pub mg_levels: u32,                       // dims rounded to multiples of 2^(levels−1)
    }
    impl Default for DesignSpace { fn default() -> Self; }   // empty, default resolution, 1 level
    #[derive(Clone, Debug)]
    pub struct DesignGrid {
        pub frame: GridFrame,
        pub cells: Vec<Cell>,                     // len == elem_count
        pub owner: Vec<u16>,                      // preserve/obstacle index of fixed cells, else NO_OWNER
        pub initial: Vec<f32>,                    // initial x̄ per element (fixed cells included)
        pub symmetry: Vec<SymmetryPlane>,         // DesignSpace::symmetry order
        pub warnings: Vec<amg_fem::FemDiagnostic>, // codes::*
    }
    impl DesignGrid {
        pub fn count(&self, c: Cell) -> usize;
        /// The element mirrored into the lower half across every plane.
        pub fn representative(&self, e: usize) -> usize;
        /// Element → design variable (after symmetry reduction); `u32::MAX` for fixed cells.
        pub fn variable_map(&self) -> (Vec<u32>, usize);
    }
    pub mod codes {                               // DesignGrid::warnings (all Warning)
        pub const THIN_PRESERVE: &str = "thin-preserve";
        pub const PRESERVE_CLIPPED: &str = "preserve-clipped";
        pub const PRESERVE_NO_CELLS: &str = "preserve-no-cells";
        pub const ASYMMETRIC_SPACE: &str = "asymmetric-design-space";
    }
    /// bbox of preserves (+ offsets), starting shape and extra boxes, + BOUNDS_PADDING·max side.
    pub fn default_bounds(space: &DesignSpace) -> Option<Aabb3>;
    /// Errors: PreserveInObstacle (a cell centre inside a preserve and an obstacle body, lowest
    /// pair named), EmptySpace, Invalid, AngleRange, Cancelled.
    pub fn build_grid(space: &DesignSpace, initial_fraction: f64, ctx: &JobCtx) -> Result<DesignGrid, TopoptError>;
}

pub mod bc {                                     // GEN-14 (types, landed), GEN-15 (voxel_case)
    use super::*;
    /// Per-node linear constraint as a projector onto the free subspace (several on one node
    /// combine to the span of their constrained directions).
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub enum NodeConstraint {
        Fixed { axes: u8 /* amg_fem::model::Axes bits, global frame */ },
        /// Remove the component along `n` (frictionless, symmetry); `n` need not be unit.
        Normal { n: Vec3 },
        /// Keep only the component along `t` (pin with radial + tangential fixed).
        Line { t: Vec3 },
    }
    impl NodeConstraint {
        /// `C = I − P` (row-major 3×3); `Invalid` for a zero/non-finite direction or axes > 7.
        pub fn constrained(&self) -> Result<[f64; 9], TopoptError>;   // GEN-14
    }
    #[derive(Clone, Debug, Default)]
    pub struct VoxelCase {
        pub name: String,
        pub constraints: Vec<(u32 /* node */, NodeConstraint)>,
        pub loads: Vec<(u32 /* node */, [f64; 3] /* N */)>,
        pub gravity: Option<Vec3>,                // mm/s², design-dependent body load ρ x̄ V g / 8 per node
        pub weight: f64,                          // compliance weight (1.0)
    }
    impl VoxelCase {
        /// Nodal-load resultant and its moment about the world origin (gravity excluded).
        pub fn resultant(&self, frame: &grid::GridFrame) -> (Vec3, Vec3 /* moment about origin */);   // GEN-14
        /// Hash of the constraint set (GEN-15, optional: `VoxelFe` already shares one MG
        /// hierarchy between cases with equal constraint sets by comparing them).
        pub fn constraint_key(&self) -> [u8; 32];
    }
    /// Maps an S13 load case onto the grid. `tris(target)` returns the world triangles of a
    /// target (FEM-13 `target_triangles`); `patch_info` supplies cylinder axes for pins.
    /// Only nodes of `Preserve` cells receive BCs; anything else is a diagnostic.
    pub fn voxel_case(g: &grid::DesignGrid, case: &amg_fem::model::LoadCase,
                      tris: &dyn Fn(&amg_fem::model::Target) -> Vec<[Point3; 3]>,
                      patch_info: &dyn Fn(&amg_fem::model::Target) -> Option<amg_fem::mesh::PatchInfo>)
        -> (VoxelCase, Vec<amg_fem::FemDiagnostic>);                   // GEN-15
}

pub mod fe {                                     // GEN-14 (CPU, landed), GEN-03 (GPU)
    use super::*;
    pub const DEFAULT_PENAL: f64 = 3.0;          // GEN-14: SIMP p for `g.initial` until set_densities
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct VoxelMaterial { pub e: f64, pub nu: f64, pub density: f64 /* t/mm³ */, pub yield_strength: Option<f64> }
    impl VoxelMaterial {
        pub fn validate(&self) -> Result<(), TopoptError>;   // GEN-14: e > 0, −1 < ν < ½, ρ ≥ 0, yield > 0
        /// GEN-15 (needs FEM's `SolidMaterial`, not in amg-fem yet).
        pub fn from_solid(m: &amg_fem::model::SolidMaterial) -> Result<VoxelMaterial, TopoptError>;
    }
    /// 24×24 stiffness of a unit-modulus hx×hy×hz H8 (2×2×2 Gauss, exact on a box), node order
    /// (000,100,110,010,001,101,111,011), DOF 3a + c; exactly symmetric.
    pub fn h8_stiffness(h: [f64; 3], nu: f64) -> [[f64; 24]; 24];
    #[derive(Clone)]                              // + a manual Debug (Gpu has none)
    /// Gpu (GEN-03): f64 kernels where the device has SHADER_F64, else f32 (tolerances below
    /// 1e-5 through CMP-08 `refine` with an f64 CPU residual); policy from AMG_COMPUTE_PRECISION
    /// (`new`) or explicit (`with_precision`). For 8 M-voxel models create the device with
    /// `GpuConfig { memory_hints: MemoryHints::MemoryUsage, .. }` (note §5.6).
    pub enum Backend { Cpu, Gpu(Arc<amg_jobs::gpu::Gpu>) }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct FeSettings { pub rel_tol: f64 /* 1e-4 in loop */, pub final_tol: f64 /* 1e-6 */, pub max_iter: u32 /* 200 */,
                            pub e_min_ratio: f64 /* 1e-6 */, pub coarse_dofs: u32 /* 40_000 */, pub smoother_sweeps: u32 /* 2 */ }
    impl Default for FeSettings { fn default() -> Self; }
    #[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct SolveInfo { pub iterations: u32, pub rel_residual: f64, pub seconds: f64 }
    /// GEN-01 (note §5.6; constants recalibrated by GEN-03): 13 solver DOF vectors in
    /// `real_bytes` (4 or 8) precision (GEN-03 measured 12.8 at 8 M f32), one warm-start vector
    /// per extra case, 10 f32 element buffers; ≈ 200 MB at 1 M f32 voxels, ≈ 1.6 GB at 8 M.
    pub fn estimate_bytes(g: &grid::GridFrame, cases: usize, real_bytes: u32) -> u64;
    /// One DOF vector, the largest single buffer (checked against the device buffer limit).
    pub fn dof_vector_bytes(g: &grid::GridFrame, real_bytes: u32) -> u64;
    /// Linear elastic voxel model; displacements stay on the backend between calls. Operator
    /// `A = P K P + d (I − P)` per node (note §5.4); `E_e = E (e_min_ratio + x̄^p (1 − e_min_ratio))`
    /// on Design/Preserve cells, 0 on Void/Obstacle cells; nodes with no Design/Preserve cell are
    /// inactive (u = 0). One MG hierarchy per distinct constraint set.
    #[derive(Debug)]
    pub struct VoxelFe { /* frame, engine: Cpu(model, hierarchies) | Gpu(model, device solver) */ }
    impl VoxelFe {
        /// Errors: Invalid (grid/material/settings/no case/node out of range/non-finite load/load
        /// on an inactive node), Unconstrained(case), EmptySpace, NoConvergence (singular coarse
        /// level: rigid-body motion left), Gpu (device failure or loss, unmet precision policy),
        /// OutOfMemory (a vector beyond the device's binding limit), Cancelled. Progress via `ctx`.
        pub fn new(g: &grid::DesignGrid, m: VoxelMaterial, cases: &[bc::VoxelCase], backend: Backend,
                   s: &FeSettings, ctx: &JobCtx) -> Result<VoxelFe, TopoptError>;
        /// GEN-03: `new` with an explicit policy for Backend::Gpu (ignored by Cpu, always f64).
        pub fn with_precision(g: &grid::DesignGrid, m: VoxelMaterial, cases: &[bc::VoxelCase],
                              backend: Backend, policy: amg_compute::precision::PrecisionPolicy,
                              s: &FeSettings, ctx: &JobCtx) -> Result<VoxelFe, TopoptError>;
        /// GEN-03: F64 on Cpu, the resolved device precision on Gpu.
        pub fn precision(&self) -> amg_compute::precision::Precision;
        /// `fe::estimate_bytes(g, cases, 8)` (f64, an upper bound; with a device the precheck
        /// calls `fe::estimate_bytes` with `MemoryBudget::of_gpu(..).real_bytes`).
        pub fn estimate_bytes(g: &grid::GridFrame, cases: usize, s: &FeSettings) -> u64;
        pub fn frame(&self) -> &grid::GridFrame;                                   // GEN-14
        /// Physical densities x̄ per element (fixed cells included), x̄ ∈ [0, 1], p ≥ 1;
        /// re-averages coarse levels, re-estimates smoothers, refactors the coarsest level,
        /// recomputes gravity loads.
        pub fn set_densities(&mut self, xbar: &[f32], penal: f64) -> Result<(), TopoptError>;
        /// Solves case `c`, warm-started from its last solution. NoConvergence at max_iter or
        /// breakdown (the iterate stays as the next warm start).
        pub fn solve(&mut self, c: usize, tol: f64, ctx: &JobCtx) -> Result<SolveInfo, TopoptError>;
        /// Solves K λ = rhs (3 per node, projected) for an adjoint; same operator as case `c`,
        /// warm-started from the case's previous adjoint.
        pub fn solve_adjoint(&mut self, c: usize, rhs: &[f32], tol: f64, ctx: &JobCtx) -> Result<Vec<f32>, TopoptError>;
        pub fn solve_adjoint_f64(&mut self, c: usize, rhs: &[f64], tol: f64, ctx: &JobCtx) -> Result<Vec<f64>, TopoptError>;  // GEN-14
        /// Element strain energy uₑᵀ Ke uₑ (unit modulus) for case `c`.
        pub fn element_energy(&self, c: usize, out: &mut [f32]) -> Result<(), TopoptError>;
        pub fn element_energy_f64(&self, c: usize, out: &mut [f64]) -> Result<(), TopoptError>;  // GEN-14
        /// fᵀu, mJ (0 before the first solve, NaN for a bad index).
        pub fn compliance(&self, c: usize) -> f64;
        /// Centroid von Mises per element (unit relaxation; caller applies x̄^q).
        pub fn element_von_mises(&self, c: usize, out: &mut [f32]) -> Result<(), TopoptError>;
        /// Centroid stress, Voigt (xx, yy, zz, xy, yz, zx), solid modulus (GEN-16 sensitivities).
        pub fn element_stress(&self, c: usize, out: &mut [[f64; 6]]) -> Result<(), TopoptError>;  // GEN-14
        pub fn displacement(&self, c: usize) -> Result<Vec<[f32; 3]>, TopoptError>;
        pub fn displacement_f64(&self, c: usize) -> Result<Vec<f64>, TopoptError>;   // GEN-14: 3 per node
        pub fn level_cells(&self) -> Vec<[u32; 3]>;      // GEN-14: cells per MG level, fine first
        pub fn coarse_dofs(&self, c: usize) -> Option<usize>;   // GEN-14: rows of case c's coarse factor
        pub fn hierarchies(&self) -> usize;              // GEN-14: distinct constraint sets
    }
}

pub mod mma {                                    // GEN-04 (landed)
    /// Svanberg's MMA (1987; 2007 notes) for min f0(x) s.t. fi(x) ≤ 0, lo ≤ x ≤ hi; CPU, f64,
    /// primal-dual interior-point subsolver; results independent of the rayon pool size.
    #[derive(Clone, Debug, PartialEq)]
    pub struct MmaSettings { pub move_limit: f64 /* 0.2 */, pub asy_init: f64 /* 0.5 */, pub asy_incr: f64 /* 1.2 */, pub asy_decr: f64 /* 0.7 */ }
    impl Default for MmaSettings { fn default() -> Self; }
    #[derive(Clone, Debug)]
    pub struct Mma { /* n, m, settings, a0, a, c, d, xold1, xold2, low, upp, iterations */ }
    impl Mma {
        /// Svanberg's defaults a0 = 1, a = 0, c = 1000, d = 1.
        pub fn new(n: usize, m: usize, s: MmaSettings) -> Mma;
        /// Other constants of the artificial variables (`a`, `c`, `d` of length m).
        pub fn with_constants(self, a0: f64, a: &[f64], c: &[f64], d: &[f64]) -> Mma;
        pub fn iterations(&self) -> u32;
        /// (low, upp) of the last update.
        pub fn asymptotes(&self) -> (&[f64], &[f64]);
        /// One outer iteration; `x` is updated in place. `dg[i]` is the gradient of constraint i.
        pub fn update(&mut self, x: &mut [f64], f0: f64, df0: &[f64], g: &[f64], dg: &[&[f64]], lo: &[f64], hi: &[f64]);
    }
}

pub mod opt {                                    // GEN-04, GEN-05, GEN-06, GEN-09, GEN-16, GEN-19
    use super::*;
    // GEN-01 constants: MIN_OVERHANG_DEG 30, MAX_OVERHANG_DEG 60, DEFAULT_OVERHANG_DEG 45,
    // DEFAULT_MIN_THICKNESS 2.0 mm, DEFAULT_SAFETY_FACTOR 2.0.
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum MassTarget { Absolute(f64 /* t */), Fraction(f64 /* of design-space mass */) }
    impl MassTarget { pub fn is_valid(&self) -> bool; }   // absolute > 0, fraction in (0, 1]
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Objective { MaxStiffness { mass_target: MassTarget }, MinMass }
    impl Default for Objective { fn default() -> Self; }  // MinMass (Fusion)
    impl Default for Limits { fn default() -> Self; }     // SF Some(2.0), no other limit
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Limits {
        pub safety_factor: Option<f64>,           // 2.0 default; required for MinMass
        pub max_displacement: Option<f64>,        // mm, p-norm over preserve and loaded nodes
        pub min_frequency_hz: Option<f64>,        // GEN-19 (P2)
    }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Manufacturing {
        Unrestricted { min_thickness: Option<f64> },
        /// Overhang α from horizontal (S16 convention), 30°..60°.
        Additive { build: AxisDir, overhang: f64 /* rad */, min_thickness: f64 /* mm */ },
        // GEN-12 (P3): Milling { .. }, TwoAxis { .. }, DieCasting { .. }
    }
    impl Manufacturing {                         // GEN-01
        pub fn additive_default() -> Manufacturing;         // +Z, 45°, 2 mm
        pub fn build(&self) -> Option<(AxisDir, f64)>;
        pub fn min_thickness(&self) -> Option<f64>;
        pub fn label(&self) -> String;                       // "Additive +Z 45°"
    }
    #[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum Optimizer { Auto, Oc, Mma }          // Auto: OC for unrestricted max stiffness, MMA otherwise and for additive studies (GEN-06)
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct OptSettings {
        pub penal: f64,                           // 3.0
        pub filter_radius: Option<f64>,           // mm; None = max(1.5 h, t_min / 2)
        pub beta_max: f64,                        // 16
        pub beta_every: u32,                      // 20
        pub max_iter: u32,                        // 100
        pub change_tol: f64,                      // 0.01
        pub optimizer: Optimizer,
        pub robust: Option<Robust>,               // GEN-09 (P2)
        pub fe: fe::FeSettings,
        pub preview_every: u32,                   // 5; 0 = no previews
    }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Robust { pub eta_delta: f64 /* 0.1 */, pub max_member: Option<f64> /* mm */ }
    impl Default for OptSettings { fn default() -> Self; }
    // GEN-04: `beta_max ≤ 0` switches the projection off; β doubles every `beta_every`
    // iterations or earlier once the largest change drops below `change_tol`.
    #[derive(Clone, Debug)]
    pub struct Problem {
        pub grid: Arc<grid::DesignGrid>,
        pub material: fe::VoxelMaterial,
        pub cases: Vec<bc::VoxelCase>,
        pub objective: Objective,
        pub limits: Limits,
        pub manufacturing: Manufacturing,
        pub settings: OptSettings,
    }
    impl Problem {
        /// `settings.filter_radius`, else max(1.5 h_min, t_min / 2) (GEN-04).
        pub fn filter_radius(&self) -> f64;
        /// Static checks: BCs present, MinMass has a yield strength, angle in range,
        /// symmetry not perpendicular to the build axis, memory estimate. Codes in `codes`.
        pub fn validate(&self, available_bytes: Option<u64>) -> Vec<amg_fem::FemDiagnostic>;
    }
    /// GEN-04: `FemDiagnostic::code`s of `validate`: errors no-load-case, no-constraints,
    /// no-design-cells, invalid-grid, invalid-material, invalid-settings, invalid-mass-target,
    /// no-safety-factor, material-no-yield, min-mass-pending (until GEN-05), overhang-angle,
    /// overhang-aspect (GEN-06: grid aspect ≠ tan α), symmetry-across-build, memory; warnings
    /// no-loads, limit-pending (GEN-05/16), robust-pending (GEN-09). `overhang-filter-pending`
    /// (the const stays) is no longer emitted since GEN-06.
    pub mod codes { pub const NO_LOAD_CASE: &str = "no-load-case"; /* … one const per code */ }
    /// GEN-04: the density filter and the projection (used inside `optimize`; public for
    /// tests, GEN-06 and GEN-09). Values per element (`frame.elem_count()`), f64.
    pub mod filter {
        pub const CONE_MAX_CELLS: f64 = 4.0;      // cone up to 4 h_min, PDE (Helmholtz) beyond
        #[derive(Copy, Clone, Debug, PartialEq, Eq)]
        pub enum FilterKind { Cone, Pde }
        #[derive(Clone, Debug)]
        pub struct DensityFilter { /* … */ }
        impl DensityFilter {
            /// Over `Design` cells only (others neither give nor receive); kind by radius.
            pub fn new(frame: &grid::GridFrame, cells: &[grid::Cell], radius: f64) -> Result<DensityFilter, TopoptError>;
            pub fn with_kind(frame: &grid::GridFrame, cells: &[grid::Cell], radius: f64, kind: FilterKind) -> Result<DensityFilter, TopoptError>;
            pub fn kind(&self) -> FilterKind;
            pub fn radius(&self) -> f64;
            pub fn stencil_len(&self) -> usize;   // cone weights per cell (0 for PDE)
            pub fn apply(&self, x: &[f64], out: &mut [f64]);
            pub fn apply_adjoint(&self, g: &[f64], out: &mut [f64]);
        }
        pub const ETA: f64 = 0.5;
        /// (tanh(βη) + tanh(β(x − η))) / (tanh(βη) + tanh(β(1 − η))).
        pub fn heaviside(x: f64, beta: f64, eta: f64) -> f64;
        pub fn heaviside_derivative(x: f64, beta: f64, eta: f64) -> f64;
        /// 4/n Σ x̄(1 − x̄) over `Design` cells (Sigmund 2007).
        pub fn grey_measure(xbar: &[f64], cells: &[grid::Cell]) -> f64;
    }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct IterationSummary { pub iter: u32, pub objective: f64, pub mass: f64, pub max_constraint: f64,
                                  pub change: f64, pub beta: f64, pub grey: f64, pub seconds: f64 }
    #[derive(Clone, Debug)]
    pub struct Preview { pub iter: u32, pub xbar: Arc<[f32]> }
    #[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum OutcomeStatus { Converged, IterationLimit, Infeasible { worst: String } }
    #[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct OutcomeMetrics {
        pub mass: f64, pub volume: f64,
        pub compliance: Vec<f64>,                 // per case, mJ
        pub max_von_mises: Vec<f64>,              // per case, voxel model, MPa
        pub min_safety_factor: f64,
        pub max_displacement: Vec<f64>,           // per case, mm
        pub first_frequency_hz: Option<f64>,      // GEN-19
    }
    #[derive(Clone, Debug)]
    pub struct Outcome {
        pub frame: grid::GridFrame,
        pub cells: Arc<[grid::Cell]>,
        pub xbar: Arc<[f32]>,                     // physical density per element
        pub status: OutcomeStatus,
        pub metrics: OutcomeMetrics,
        pub history: Vec<IterationSummary>,
        pub snapshots: Vec<(u32, Arc<[u8]>)>,      // GEN-08: every 10 iterations, x̄ quantised to u8 (empty until GEN-08)
    }
    /// GEN-04: max stiffness, one load case (weights for several: GEN-05). Errors of
    /// `validate` → `TopoptError::Invalid` ("code: message; …"); cancel → `Cancelled`.
    /// GEN-06: additive studies run the AM filter after the projection (x̄ = min(printed, 1)).
    pub fn optimize(p: &Problem, backend: fe::Backend, preview: &mut dyn FnMut(Preview), ctx: &JobCtx)
        -> Result<Outcome, TopoptError>;
}

pub mod am {                                     // GEN-06 (landed: src/am.rs, src/am/gpu.rs; used inside opt)
    use super::*;
    // Langelaar AM filter (note §7): layer sweep from the build-plate side; a `Design` cell
    // prints ξ = smin(x, smax(ξ of the 5-cell plus stencil below)); the first layer and every
    // non-design cell pass through (ξ = x). Values per element, f64 on the CPU.
    pub const SMAX_P: f64 = 40.0;                 // smooth-max exponent P
    pub const SMIN_EPS: f64 = 1e-4;               // smooth-min ε
    pub const XI0: f64 = 0.5;                     // Q = P + ln 5 / ln ξ₀ (≈ 37.678)
    pub const STENCIL: usize = 5;
    pub const ASPECT_TOL: f64 = 1e-6;             // relative, check_aspect
    pub fn smax_q() -> f64;
    pub fn smax(v: &[f64]) -> f64;                // ≤ 5 values, missing ones 0; scaled (no underflow)
    pub fn smin(x: f64, s: f64) -> f64;
    pub fn plane_axes(build: Axis) -> (Axis, Axis);   // in-plane (u fastest, v): Z → (X, Y), X → (Y, Z), Y → (X, Z)
    /// In-plane sizes equal and h_build/h_plane = tan α (ASPECT_TOL); returns atan(h_build/h_plane).
    pub fn check_aspect(f: &grid::GridFrame, build: AxisDir, overhang: f64) -> Result<f64, TopoptError>;
    #[derive(Clone, Debug)]
    pub struct AmFilter { /* layer-major layout, design flags */ }
    impl AmFilter {
        pub fn new(frame: &grid::GridFrame, cells: &[grid::Cell], build: AxisDir) -> Result<AmFilter, TopoptError>;
        pub fn build(&self) -> AxisDir;
        pub fn layers(&self) -> usize;
        pub fn len(&self) -> usize;
        pub fn is_empty(&self) -> bool;
        pub fn apply(&self, x: &[f64], out: &mut [f64]);                       // panics on wrong lengths
        /// ∂f/∂(printed) → ∂f/∂x, given x and the printed field `apply` made from it.
        pub fn apply_adjoint(&self, x: &[f64], printed: &[f64], d_out: &[f64], d_x: &mut [f64]);
    }
    /// One-call forms (layout prepared per call); Invalid on wrong lengths.
    pub fn am_filter(f: &grid::GridFrame, cells: &[grid::Cell], build: AxisDir, x: &[f64], out: &mut [f64]) -> Result<(), TopoptError>;
    pub fn am_filter_adjoint(f: &grid::GridFrame, cells: &[grid::Cell], build: AxisDir, x: &[f64], d_out: &[f64], d_x: &mut [f64]) -> Result<(), TopoptError>;
    pub mod gpu {
        /// f32 layer sweep (WGSL has no f64 exp/log); 1 dispatch per layer forward, 2 per layer
        /// adjoint; the printed field of the last `apply` stays on the device for the adjoint.
        pub struct GpuAmFilter { /* kernels, 7 per-element buffers */ }
        impl GpuAmFilter {
            pub fn new(gpu: Arc<amg_jobs::gpu::Gpu>, frame: &grid::GridFrame, cells: &[grid::Cell], build: AxisDir) -> Result<GpuAmFilter, TopoptError>;
            pub fn host(&self) -> &AmFilter;
            pub fn gpu(&self) -> &Arc<amg_jobs::gpu::Gpu>;
            pub fn apply(&mut self, x: &[f32], out: &mut [f32], ctx: &JobCtx) -> Result<(), TopoptError>;
            pub fn apply_adjoint(&mut self, d_out: &[f32], d_x: &mut [f32], ctx: &JobCtx) -> Result<(), TopoptError>;
            pub fn apply_both(&mut self, x: &[f32], d_out: &[f32], out: &mut [f32], d_x: &mut [f32], ctx: &JobCtx) -> Result<(), TopoptError>;
        }
    }
}

pub mod convert {                                // GEN-07, GEN-21, GEN-22 (landed: src/convert.rs)
    use super::*;
    pub const DEFAULT_SMOOTHING: f64 = 0.5;       // σ = 0.75 h_min
    pub const MAX_SMOOTHING_VOXELS: f64 = 1.5;    // σ at smoothing 1, in h_min
    pub const BAND_CELLS: f64 = 4.0;              // stored distance band, conversion cells
    pub const BRIDGE_VOXELS: f64 = 1.0;           // grid grown by w − |d_P| within w = 1.0 h_min of P
    pub const MAX_SAMPLES: usize;                 // = amg_implicit::grid::MAX_DENSE_SAMPLES (2²⁸)
    pub const PRESERVE_DECIMATE_BAND: f64 = 0.5;  // conversion cells around preserve bodies …
    pub const PRESERVE_DECIMATE_TOLERANCE: f64 = 0.01; // … where decimation keeps |f| ≤ 0.01 mm
    // GEN-21: additive outcomes (support carve + overhang-aware decimation).
    pub const OVERHANG_MARGIN_DEG: f64 = 3.0;     // the carve cuts to α + 3°
    pub const OVERHANG_CARVE_DEPTH: f64 = 2.0;    // deepest cut below the smoothed surface, h_min
    pub const OVERHANG_MESH_MARGIN_DEG: f64 = 0.5; // decimation refuses collapses leaving faces flatter than α + 0.5°
    pub const CARVE_REVERT_FRACTION: f64 = 0.10;  // carve removing > 10 % of the design material is undone
    pub const CARVE_WARN_FRACTION: f64 = 0.05;    // > 5 %: kept, with a warning
    // GEN-22: layered outcomes (additive, h_build ≠ in-plane h, i.e. α ≠ 45°).
    pub const LAYERED_ASPECT_TOLERANCE: f64 = 1e-6;            // |h_build / h_plane − 1| above this = layered
    pub const LAYERED_CELL_FRACTIONS: [f64; 3] = [0.25, 1.0 / 3.0, 0.5]; // default cell, h_min, finest first …
    pub const LAYERED_MAX_SAMPLES: usize = 24_000_000;         // … whose sample grid stays within this
    pub const LAYERED_SMOOTHING_SCALE: f64 = 1.0 / 3.0;        // σ of a layered outcome vs sigma_for's default
    #[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct OverhangLimit { pub build: AxisDir, pub overhang: f64 }   // α rad, 30°..60°
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct CarveReport {
        pub design_volume: f64,                   // mm³ of the smoothed density field before the carve
        pub removed: f64,                         // mm³ the carve removed (also when undone)
        pub reverted: bool,                       // removed > CARVE_REVERT_FRACTION: plain field kept
    }
    impl CarveReport {
        pub fn removed_fraction(&self) -> f64;
        pub fn warning(&self) -> Option<String>;  // reverted, or removed > CARVE_WARN_FRACTION
    }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct ConvertOpts {
        pub iso: f32,                             // 0.5
        pub smoothing: f64,                       // 0..=1 → σ = 0..1.5 h_min (default 0.5)
        pub cell_size: Option<f64>,               // None = h_min / 2 (layered: see cell_for)
        pub blend: Option<f64>,                   // preserve smooth-union radius; None = h_min
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pub overhang: Option<OverhangLimit>,      // GEN-21; None = plain GEN-07 (bit for bit)
    }
    impl Default for ConvertOpts { fn default() -> Self; }
    impl ConvertOpts {
        pub fn validate(&self) -> Result<(), TopoptError>;          // Invalid naming the field
        /// `overhang` from `method.build()` (Additive), `None` otherwise.
        #[must_use] pub fn for_method(self, method: &opt::Manufacturing) -> ConvertOpts;
        /// cell_size, else h_min / 2; layered: the finest LAYERED_CELL_FRACTIONS · h_min within
        /// LAYERED_MAX_SAMPLES (GEN-22).
        pub fn cell_for(&self, f: &grid::GridFrame) -> f64;
        pub fn blend_for(&self, f: &grid::GridFrame) -> f64;
        /// smoothing · 1.5 h_min, × LAYERED_SMOOTHING_SCALE when layered (GEN-22).
        pub fn sigma_for(&self, f: &grid::GridFrame) -> f64;
        /// GEN-22: `overhang` if the outcome on `f` is layered (voxel size along the build axis ≠
        /// the finest in-plane size); such outcomes resample sheared along the plus stencil,
        /// redistance from |φ|/|∇φ| and dilate the carve exactly. `None` = GEN-21 path, bit for bit.
        pub fn layered(&self, f: &grid::GridFrame) -> Option<OverhangLimit>;
    }
    /// Density → cubic resample → redistance (axis crossings + fast sweeping) → volume-preserving
    /// Gaussian → `SampledGrid::from_dense` → `(offset(G, ramp(|d_P|)) ∪_blend P) − (O ⊕ offset)`.
    /// With preserves the preserve cells are left out of G (note §8.2 as built, GEN-07 log).
    pub fn outcome_sdf(o: &opt::Outcome, preserves: &[grid::SpaceBody], obstacles: &[grid::SpaceBody],
                       opts: &ConvertOpts, ctx: &JobCtx) -> Result<amg_implicit::SdfGraph, TopoptError>;
    /// Steps 1–4 alone (the distance grid); `without_preserve_cells` as `outcome_sdf` does with preserves.
    pub fn outcome_grid(o: &opt::Outcome, without_preserve_cells: bool, opts: &ConvertOpts, ctx: &JobCtx)
        -> Result<amg_implicit::SampledGrid, TopoptError>;
    /// GEN-21: the same, with what the support carve did (`None` without `opts.overhang`).
    pub fn outcome_sdf_with_report(o: &opt::Outcome, preserves: &[grid::SpaceBody],
        obstacles: &[grid::SpaceBody], opts: &ConvertOpts, ctx: &JobCtx)
        -> Result<(amg_implicit::SdfGraph, Option<CarveReport>), TopoptError>;
    pub fn outcome_grid_with_report(o: &opt::Outcome, without_preserve_cells: bool, opts: &ConvertOpts,
        ctx: &JobCtx) -> Result<(amg_implicit::SampledGrid, Option<CarveReport>), TopoptError>;
    /// `to_mesh` (IMP-04) at the conversion cell (opts, else the graph's grid cell), sharp features,
    /// decimation to half a cell, finer near `preserves` (the bodies the graph was built with);
    /// with `opts.overhang` no collapse leaves an overhang face outside the plate layer and crossing
    /// slivers left by IMP-04's repair are refilled (MESH-21) (GEN-21);
    /// CPU sampling when the graph has mesh SDFs. Closed, oriented, manifold.
    pub fn outcome_mesh(g: &amg_implicit::SdfGraph, preserves: &[grid::SpaceBody], opts: &ConvertOpts,
                        gpu: Option<&amg_implicit::GpuEvaluator>, ctx: &JobCtx)
        -> Result<(amg_mesh::IndexedMesh, amg_implicit::MeshReport), TopoptError>;
    pub fn grid_cell_size(g: &amg_implicit::SdfGraph) -> Option<f64>;
}

pub mod store {                                  // GEN-18: blob `AMGGENO1` (note §10.2)
    use super::*;
    pub const OUTCOME_FORMAT: u32 = 1;
    pub fn write<W: std::io::Write>(o: &opt::Outcome, w: W) -> Result<(), TopoptError>;
    pub fn read<R: std::io::Read>(r: R) -> Result<opt::Outcome, TopoptError>;
}

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum TopoptError {
    #[error("design space is empty: {0}")] EmptySpace(String),
    #[error("preserve `{preserve}` overlaps obstacle `{obstacle}`")] PreserveInObstacle { preserve: String, obstacle: String },
    #[error("load case `{0}` has no constraint on the grid")] Unconstrained(String),
    #[error("overhang angle {0:.1}° outside 30°..60°")] AngleRange(f64),
    #[error("model needs about {need} bytes, {have} available")] OutOfMemory { need: u64, have: u64 },
    #[error("invalid input: {0}")] Invalid(String),   // GEN-01: bad bounds/resolution in GridFrame::plan
    #[error("solver did not converge: {0}")] NoConvergence(String),
    #[error("GPU: {0}")] Gpu(String),               // device loss, wraps amg_compute errors
    #[error("conversion: {0}")] Convert(String),    // wraps amg_implicit errors
    #[error("outcome file: {0}")] Store(String),
    #[error("operation cancelled")] Cancelled,
}
impl From<amg_core::Cancelled> for TopoptError { fn from(_: amg_core::Cancelled) -> Self { TopoptError::Cancelled } }
impl amg_core::Diagnostic for TopoptError {}
```

```rust
// ─────────── amg_features::sim::generative (GEN-01, GEN-07, GEN-10, GEN-17, GEN-18) ───────────
// GEN-01 as landed: crates/amg-features/src/sim/generative/{mod,precheck}.rs. Call
// `generative::link()` (or `sim::link()`) from binaries so the registration is linked in.
use amg_doc::{BodyId, Command, Design, Evaluated, ExtKey, ExtRecord, ExtRegistration, MigrationError, FeatureId};
use amg_features::sim::{LoadCaseDef, StudyGeometry};
use amg_materials::MaterialId;

pub const GEN_STUDY_KIND: &str = "gen.study";
pub const GEN_STUDY_VERSION: u32 = 1;
pub const MAX_SYMMETRY_PLANES: usize = 3;
pub const BOUNDS_PADDING: f64 = 0.1;            // per side, share of the largest side (note §4.2)
pub fn link();

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SpaceBodyDef { pub body: BodyId, pub offset: f64 /* mm, ≥ 0 */ }
impl SpaceBodyDef { pub fn new(body: BodyId) -> SpaceBodyDef; }   // offset 0
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SymmetryDef { pub axis: amg_topopt::Axis, pub at: f64 /* world coordinate */, pub source: Option<amg_doc::EntityRef> }
impl SymmetryDef {
    /// `at`, or the picked plane's coordinate: `Origin(YZ|XZ|XY plane)` or `Construction(id)`
    /// (a plane or a joint frame's xy plane). Tilted → `Tilted`; deleted, not a plane, other
    /// entity kinds (faces) or normal along another axis → `Unresolved`.
    pub fn resolve(&self, e: &Evaluated) -> Result<f64, SymmetryIssue>;
}
#[derive(Clone, Debug, PartialEq)]
pub enum SymmetryIssue { Tilted, Unresolved(String) }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum GenKind {
    Generative,
    /// GEN-10: design space = this body, keep regions = preserves, remove material only.
    ShapeOptimization { body: BodyId },
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GenStudy {
    pub name: String,
    pub kind: GenKind,
    pub preserves: Vec<SpaceBodyDef>,
    pub obstacles: Vec<SpaceBodyDef>,
    pub starting_shape: Option<BodyId>,
    pub restrict_to_starting_shape: bool,
    pub bounds: Option<amg_core::Aabb3>,
    pub symmetry: Vec<SymmetryDef>,
    pub cases: Vec<LoadCaseDef>,                 // FEM-13; targets must be on preserve bodies
    pub objective: amg_topopt::opt::Objective,
    pub limits: amg_topopt::opt::Limits,
    pub methods: Vec<amg_topopt::opt::Manufacturing>,  // ≥ 1
    pub materials: Vec<MaterialId>,              // ≥ 1; outcomes = materials × methods
    pub resolution: amg_topopt::grid::Resolution,
    pub settings: amg_topopt::opt::OptSettings,
    pub outcomes: Vec<OutcomeHeader>,
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OutcomeHeader {
    pub id: u32,
    pub material: MaterialId,
    pub method: u32,                             // index into `methods`
    pub status: amg_topopt::opt::OutcomeStatus,
    pub metrics: amg_topopt::opt::OutcomeMetrics,
    pub iterations: u32,
    pub inputs_hash: String,                     // hex blake3 (note §10.2)
    pub blob: amg_doc::BlobRef,
    pub blob_hash: String,
    pub validation: Option<ValidationReport>,    // GEN-17
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ValidationReport {
    pub max_von_mises: Vec<f64>, pub min_safety_factor: f64, pub max_displacement: Vec<f64>, pub mass: f64,
    /// (validated − voxel) / voxel per metric, for the explorer.
    pub rel_diff_displacement: Vec<f64>, pub rel_diff_stress: Vec<f64>,
    pub diagnostics: Vec<amg_fem::FemDiagnostic>,
}
/// `Running` and `Failed` are reported by the run queue (GEN-18/GEN-08), never by
/// `GenStudy::outcome_state`, which only knows the record.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OutcomeState { NotGenerated, Running, Done, OutOfDate, Failed(String) }

impl GenStudy {
    /// Fusion defaults: MinMass with SF 2, additive +Z 45° (2 mm), one empty case
    /// ("Load Case 1"), Voxels(1 M), no design space and no material yet.
    pub fn new(name: &str) -> GenStudy;
    pub fn to_record(&self) -> ExtRecord;                         // deterministic JSON; outcome blobs in `blobs`
    /// Kind/version checks, migration, serde, then invariants (no body twice in one role, no
    /// material twice, unique outcome ids, inputs_hash hex) → `Decode`; version > 1 → `TooNew`.
    pub fn from_record(r: &ExtRecord) -> Result<GenStudy, GenError>;
    pub fn command(&self, key: ExtKey) -> Command;                // whole-record SetExt
    pub fn outcome(&self, id: u32) -> Option<&OutcomeHeader>;
    pub fn next_outcome_id(&self) -> u32;                         // max + 1, from 1
    pub fn space_bodies(&self) -> Vec<BodyId>;                    // preserves, obstacles, start, shape-opt body
    pub fn input_bodies(&self) -> Vec<BodyId>;                    // space_bodies + BC target bodies
    pub fn is_preserve(&self, b: BodyId) -> bool;
    /// Explicit bounds, else box of preserves (+offset), starting shape and shape-opt body,
    /// padded BOUNDS_PADDING; stored boxes only (no tessellation).
    pub fn design_bounds(&self, e: &Evaluated) -> Option<Aabb3>;
    /// `GridFrame::plan` over `design_bounds` for one method (an n-voxel cube without bounds).
    pub fn estimate_frame(&self, method: &amg_topopt::opt::Manufacturing, e: &Evaluated) -> Option<amg_topopt::grid::GridFrame>;
    /// Fusion-style precheck for the backend that will run (`gpu`, else the CPU f64 reference);
    /// `precheck_with` takes the budget explicitly. Stable codes in `codes` (one per finding).
    pub fn precheck(&self, d: &Design, e: &Evaluated, gpu: Option<&amg_jobs::gpu::Gpu>) -> Vec<amg_fem::FemDiagnostic>;
    pub fn precheck_with(&self, d: &Design, e: &Evaluated, budget: &MemoryBudget) -> Vec<amg_fem::FemDiagnostic>;
    /// Per outcome, not per study (GEN-01 deviation): canonical JSON without names, outcomes,
    /// materials and methods, plus this method's JSON, the material id + content hash, each
    /// input body's id, body_key and placements, and the resolved symmetry planes. Adding a
    /// material or method keeps existing outcomes current.
    pub fn inputs_hash(&self, material: &MaterialId, method: u32, d: &Design, e: &Evaluated) -> String;
    /// NotGenerated (no header) | OutOfDate (hash differs, or material/method no longer
    /// requested) | Done.
    pub fn outcome_state(&self, id: u32, d: &Design, e: &Evaluated) -> OutcomeState;
    /// (material, method) pairs that have no up-to-date outcome yet, material-major.
    pub fn pending(&self, d: &Design, e: &Evaluated) -> Vec<(MaterialId, u32)>;
}
/// Memory the voxel model may use. `of_gpu`: device buffer limits and precision (8 bytes with
/// SHADER_F64, else 4); total unknown (wgpu reports no memory size) until GEN-03 supplies one
/// via `with_memory` (70 % of it).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemoryBudget { pub total: Option<u64>, pub max_buffer: Option<u64>, pub real_bytes: u32 }
impl MemoryBudget {
    pub const SHARE_PERCENT: u64 = 70;
    pub fn cpu() -> MemoryBudget;                                 // f64, no limits
    pub fn of_gpu(g: &amg_jobs::gpu::Gpu) -> MemoryBudget;
    pub fn with_memory(self, memory_bytes: u64) -> MemoryBudget;
}
/// Precheck codes (all errors): no-preserve, missing-body, unsupported-body, conflicting-roles,
/// invalid-offset, invalid-bounds, no-load-case, no-loads, no-constraints, empty-target,
/// target-not-preserve, unsupported-load, prescribed-displacement, no-material,
/// unknown-material, material-no-elastic, material-no-yield, no-safety-factor, invalid-limit,
/// invalid-mass-target, no-method, overhang-angle, invalid-min-thickness, tilted-symmetry,
/// unresolved-symmetry, duplicate-symmetry, symmetry-across-build, invalid-resolution,
/// too-many-voxels, memory.
pub mod codes { /* pub const NO_PRESERVE: &str = "no-preserve"; ... */ }
pub fn new_gen_study_command(d: &Design, s: &GenStudy) -> (ExtKey, Command);   // AddExt
pub fn next_gen_study_key(d: &Design) -> ExtKey;
pub fn delete_gen_study_command(key: ExtKey) -> Command;
pub fn gen_studies(d: &Design) -> Vec<(ExtKey, Result<GenStudy, GenError>)>;

/// GEN-15 glue: document → amg_topopt problem for one (material, method).
pub fn build_problem(s: &GenStudy, material: MaterialId, method: u32, d: &Design, e: &Evaluated, ctx: &amg_jobs::JobCtx)
    -> Result<(amg_topopt::opt::Problem, ProblemBodies, Vec<amg_fem::FemDiagnostic>), GenError>;
/// Preserve/obstacle SDFs kept for conversion, plus the S13 geometry for validation.
pub struct ProblemBodies { pub preserves: Vec<amg_topopt::grid::SpaceBody>, pub obstacles: Vec<amg_topopt::grid::SpaceBody>,
                           pub geometry: Arc<StudyGeometry> }

/// GEN-18: one outcome as a background job.
pub struct RunOutcome { pub key: ExtKey, pub material: MaterialId, pub method: u32,
                        pub design: amg_doc::DesignSnapshot, pub eval: Arc<Evaluated>,
                        pub backend: amg_topopt::fe::Backend,
                        pub preview: Option<std::sync::mpsc::Sender<amg_topopt::opt::Preview>> }
impl amg_jobs::Job for RunOutcome {
    type Output = OutcomeOutput; type Error = GenError;
    fn label(&self) -> std::borrow::Cow<'static, str>;
    fn run(self, ctx: &amg_jobs::JobCtx) -> Result<OutcomeOutput, GenError>;
}
pub struct OutcomeOutput { pub command: Command /* SetExt with the new header */, pub blob: (amg_doc::BlobRef, Vec<u8>),
                           pub outcome: Arc<amg_topopt::opt::Outcome> }
/// GEN-08: runs `pending()` outcomes one after another; each is its own job.
pub struct OutcomeQueue { /* job handles, order */ }
impl OutcomeQueue {
    pub fn start(key: ExtKey, s: &GenStudy, design: amg_doc::DesignSnapshot, eval: Arc<Evaluated>, jobs: &amg_jobs::JobSystem,
                 backend: amg_topopt::fe::Backend) -> OutcomeQueue;
    pub fn cancel(&self, outcome: (MaterialId, u32));
    pub fn cancel_all(&self);
}
pub fn load_outcome(d: &Design, key: &ExtKey, id: u32, blobs: &dyn amg_doc::BlobSource, ctx: &amg_jobs::JobCtx)
    -> Result<amg_topopt::opt::Outcome, GenError>;

/// GEN-07 (landed: sim/generative/body.rs): `gen.outcome_body` (v1). The body is a baked
/// payload in slot 0; the feature records where it came from so it can be re-converted.
pub const OUTCOME_BODY_KIND: &str = "gen.outcome_body";
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OutcomeBodyFeature {
    pub study: ExtKey,
    pub outcome: u32,
    pub blob_hash: String,
    pub opts: amg_topopt::convert::ConvertOpts,
    pub output: OutcomeBodyKind,
    pub build: Option<amg_topopt::AxisDir>,      // additive outcomes: for S16 pre-orientation
    pub payload: String,                         // payload_hash of the baked body (cache key)
}
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum OutcomeBodyKind { #[default] Mesh, Implicit }
pub fn payload_hash(g: &BodyGeom) -> String;     // hex blake3 of a mesh; graph hash of an implicit body
/// Preserve and obstacle bodies of the study as `SpaceBody`s (FEM-13 `StudyGeometry` surfaces).
pub fn space_bodies(s: &GenStudy, d: &Design, e: &Evaluated, ctx: &amg_jobs::JobCtx)
    -> Result<(Vec<amg_topopt::grid::SpaceBody>, Vec<amg_topopt::grid::SpaceBody>), GenError>;
/// Job: convert → `OutcomeBodyPlan` (AddFeature + baked body, or EditFeature + replaced body).
/// `data` is the outcome (until GEN-18's `load_outcome`); `replace` re-converts an existing feature.
/// GEN-21: converts with `opts.for_method(study method)`; the feature stores those options.
pub struct CreateOutcomeBody { pub key: ExtKey, pub outcome: u32, pub opts: amg_topopt::convert::ConvertOpts,
                               pub output: OutcomeBodyKind, pub design: amg_doc::DesignSnapshot, pub eval: Arc<Evaluated>,
                               pub data: Arc<amg_topopt::opt::Outcome>, pub replace: Option<FeatureId> }
impl amg_jobs::Job for CreateOutcomeBody { type Output = OutcomeBodyPlan; type Error = GenError;
    fn label(&self) -> std::borrow::Cow<'static, str>; fn run(self, ctx: &amg_jobs::JobCtx) -> Result<OutcomeBodyPlan, GenError>; }
pub struct OutcomeBodyPlan { pub label: String, pub command: Command, pub payload: BodyGeom, pub name: String,
                             pub mesh_report: Option<amg_implicit::MeshReport>,
                             pub carve: Option<amg_topopt::convert::CarveReport> }   // GEN-21; UI shows warning()
impl OutcomeBodyPlan {
    pub fn feature(&self) -> Option<&OutcomeBodyFeature>;
    /// One undo entry: `Document::add_feature_baked` (new) or `Document::edit_feature_baked` (re-convert).
    pub fn apply(self, doc: &mut amg_doc::Document) -> Result<FeatureId, GenError>;
}

/// GEN-17: TET10 static FEA of a converted body with the outcome's load cases (note §9).
pub struct ValidateOutcome { pub key: ExtKey, pub outcome: u32, pub body: BodyId,
                             pub design: amg_doc::DesignSnapshot, pub eval: Arc<Evaluated> }
impl amg_jobs::Job for ValidateOutcome { type Output = Command /* SetExt with validation */; type Error = GenError;
    fn label(&self) -> std::borrow::Cow<'static, str>; fn run(self, ctx: &amg_jobs::JobCtx) -> Result<Command, GenError>; }

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum GenError {
    #[error("generative study record is invalid: {0}")] Decode(String),
    #[error("generative study v{0} is newer than supported")] TooNew(u32),
    #[error("study has no preserve geometry")] NoPreserve,
    #[error("load target is not on a preserve body: {0}")] TargetNotPreserve(String),
    #[error("material {0:?} has no yield strength (needed for the safety factor)")] NoYield(MaterialId),
    #[error("symmetry plane is not parallel to an origin plane")] TiltedSymmetry,
    #[error("symmetry plane: {0}")] UnresolvedSymmetry(String),   // GEN-01
    #[error("outcome {0} not found")] NoOutcome(u32),
    #[error(transparent)] Sim(#[from] amg_features::sim::SimError),
    #[error(transparent)] Topopt(#[from] amg_topopt::TopoptError),
    #[error(transparent)] Command(#[from] amg_doc::CommandError),   // GEN-07: applying an outcome body
    #[error("operation cancelled")] Cancelled,
}
impl From<amg_core::Cancelled> for GenError { .. }   impl amg_core::Diagnostic for GenError {}
impl From<SymmetryIssue> for GenError { .. }        // Tilted → TiltedSymmetry
inventory::submit! { ExtRegistration { kind: GEN_STUDY_KIND, version: GEN_STUDY_VERSION, migrate: migrate_gen_study } }
pub fn migrate_gen_study(from: u32, v: serde_json::Value) -> Result<serde_json::Value, MigrationError>;   // 1 → identity
register_feature!(OutcomeBodyFeature, "gen.outcome_body", version = 1);   // GEN-07
```

`amg-ui::generative` exposes no API to other crates. It registers (UI-02) the Generative workspace
and commands `gen.new_study`, `gen.preserve`, `gen.obstacle`, `gen.starting_shape`,
`gen.symmetry`, `gen.bounds`, `gen.objectives`, `gen.manufacturing`, `gen.materials`,
`gen.settings`, `gen.precheck`, `gen.generate`, `gen.cancel`, `gen.explore` (GEN-08),
`gen.create_body`, `gen.validate`; the structural constraint and load commands reuse the S13
dialogs (same lane) on the study's `LoadCaseDef`s. It adds a `BrowserProvider` (study tree:
design space, load cases, objectives, manufacturing, materials, outcomes) and an
`OverlayProvider` (preserve green, obstacle red with offset shell, starting shape yellow,
symmetry planes, BC glyphs, live-preview density surface, GEN-10 keep/remove ghosts). Shape
optimisation (GEN-10) is started from the Simulation workspace (`sim.shape_optimization`,
`amg-ui::sim`, same lane).

**Needed from other specs** (requests, not edits; listed in the refinement log):
- **S13 (same lane):** none new beyond what S13 already lists for S14 (`LoadCaseDef`,
  `study_geometry`, `resolve_load_case`, `target_triangles`, FEM-13; FEM-02/FEM-14/FEM-04 for
  validation). Additive: the FEM-05 BC dialogs take a `&mut LoadCaseDef` plus a target filter
  ("preserve bodies only"), so `amg-ui::generative` can reuse them; GEN-10 adds a
  `sim.shape_optimization` command to `amg-ui::sim`. Noted under S13 Interface changes.
- **S15**: CMP-08 PCG driver (CMP-05 before the S15 re-split) over a caller-supplied matrix-free operator and
  preconditioner on GPU buffers of type `R: GpuReal` (f32 or f64 by device capability) with warm start and a relative-residual stop; CMP-01 typed
  buffers, dispatch and deterministic (fixed-order) reductions; CMP-03 Cholesky with separate
  symbolic and numeric phases (MG coarse level refactored every design iteration). GEN-02 does
  not need CMP-02 (dense arrays only). Noted under S15 Interface changes.
- **S08:** `SampledGrid::from_dense` receives signed distances in mm (negative inside) on a cubic
  grid; it must produce a `GridKind::Distance` grid (or take a `kind` argument). `Node::Grid`,
  smooth `Bool` union with `MeshSdf` nodes, `to_mesh`. Noted under S08 Interface changes.
- **S01:** same requests as S13 (`exts_of_kind`, `Evaluated::body_key`, `BlobSource` and pending
  blobs with `SetExt`, `ExtRegistration`), plus the S12 request "add a feature together with its
  baked payload in one undo entry" (DOC-08 baked bodies). No new item.
- **S16:** none new. GEN-06 tests call `amg_am::overhang::classify_faces` (AM-02) from
  `amg-features` tests; `OutcomeBodyFeature::build` lets AM-01 pre-orient a print setup later
  (optional). Noted under S16 Interface changes.
- **S17:** `Material` yield/density through `SolidMaterial::from_material` (S13). None new.
- **S10/S11:** overlay meshes and the ghost layer (RND-07, viewport-rendering note §ghost), the
  generic selection filter (UI-04), workspace registration (UI-02). None new.
- **S18 (SCR-12):** the Python study API should also wrap `GenStudy`, `OutcomeQueue`,
  `CreateOutcomeBody` (request, not edited; see the refinement log).

## Work packages
WPs are ≈ 1–3 days each. GEN-01..12 keep their IDs and meaning (GEN-01, GEN-05, GEN-07 and
GEN-09 re-scoped; see the refinement log). GEN-13..19 are new. Times are on the reference
machine (RTX 5060 Ti, 8+ cores), release build. "Golden" = `tests/golden/topopt/` with the
targets in note §11.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| GEN-01 | Generative study data model: `GenStudy` record (`gen.study`, v1), `to_record`/`from_record`, `command`, `new_gen_study_command`, `gen_studies`, `inputs_hash`, `outcome_state` (out-of-date), `pending`, `precheck`; `ExtRegistration` + migration stub (workspace UI moved to GEN-13) | FEM-01, FEM-13, DOC-05, DOC-07, MAT-06 | P1 | Done | 1. A study with 2 preserves, 1 obstacle, 1 symmetry plane, 2 load cases, 2 materials and 2 methods round-trips `to_record`/`from_record` and a `.amg` save→load→save with byte-identical `design.json`. 2. `SetExt` edits undo/redo to equal records. 3. Editing a preserve body's upstream feature, a material or a BC flips existing outcomes to `OutOfDate`; renaming the study does not. 4. `precheck` table test: no preserve, a load on a non-preserve face, a material without yield with `MinMass`, a tilted symmetry plane, overhang 70°, a memory estimate above the budget, each a named diagnostic. 5. A v2 record gives `TooNew`, a garbled one `Decode` (no panic). |
| GEN-02 | Design-space voxelisation: `GridFrame`, `build_grid` (bounds default and padding, resolution, symmetry alignment, MG-friendly dims, additive aspect), cell classification from `MeshSdf` with offsets, thin-preserve and overlap diagnostics | IMP-03, MESH-03, BREP-08 | P1 | Done | 1. Box preserve 20 mm and sphere obstacle r = 10 mm with offset 2 at h = 1: every cell state equals the analytic rule of note §4.3 (`d ≤ offset + 0.5 h` for preserves, `d ≤ 12` for the sphere), evaluated in f64 at the cell centres. 2. Symmetry plane x = 0 lies on a node plane and the cell states are mirror-identical. 3. A 0.5 mm plate preserve at h = 1 still gets one cell layer and a thin-preserve warning. 4. Overlapping preserve/obstacle → `PreserveInObstacle` naming both. 5. With `build = (+Z, 55°)`, `hz / hx = tan 55°` within 1e-12. 6. Bench `topopt/voxelize-1m`: 1 M-triangle preserve set into 1 M voxels < 5 s. |
| GEN-14 | Voxel FE CPU reference: `h8_stiffness` (any box aspect), matrix-free node-wise operator (f64, rayon), projector constraints, MG hierarchy (re-discretised coarse levels, trilinear transfers, Chebyshev–Jacobi, CMP-03 coarse Cholesky), `VoxelFe` with `Backend::Cpu`, compliance, element energy, centroid von Mises, adjoint solve | CMP-03 | P1 | Done | 1. `Ke` is symmetric, PSD with exactly 6 zero eigenvalues (1e-10), and equals a 3×3×3-Gauss integration within 1e-12. 2. Patch test (uniform strain on a 4×4×4 block) gives exact stress (1e-10). 3. Cantilever 200×20×20 voxels, tip load: tip deflection within 3 % of Timoshenko. 4. MG-PCG iteration count to 1e-8 grows by < 50 % from 32³ to 128³ (mesh independence). 5. Pin/frictionless/symmetry projectors: a half model with symmetry gives the full model's compliance within 1e-6 relative. 6. Same inputs give bit-identical results across 1/4/16 threads. |
| GEN-03 | GPU voxel FE: WGSL matrix-free H8 operator (generic over `R: GpuReal`, node-wise, no atomics), GPU MG V-cycle (smoother, transfers, coarse level via CPU Cholesky), CMP-08 PCG driver, warm start, `Backend::Gpu`, memory estimate, device-loss handling | GEN-14, CMP-05, CMP-08, CMP-01 | P1 | Done | 1. On 64³ random-density fields (x̄ ∈ [0.001, 1]) GPU displacements match the CPU f64 reference within 1e-4 in the relative energy norm. 2. Bench `budget/topopt-solve-1m`: 1 M voxels (100³ cantilever, SIMP field) from zero to rel. residual 1e-4 < 2 s; iteration counts recorded in note §5.3. 3. (amended 2026-12-04, coordinator; Refinement log) 8 M voxels: device memory measured with wgpu's allocator report (device-local, peak over setup, solve, `set_densities` and a warm solve, above the device's baseline): the model's buffers (allocated bytes) ≤ 1.5 GB on any device configuration, and the allocator's blocks (reserved bytes) ≤ 1.5 GB on a device created with `wgpu::MemoryHints::MemoryUsage` (`GpuConfig::memory_hints`; the reserved figure under the default `Performance` hint is recorded); one solve < 20 s. 4. Two runs are bit-identical. 5. A cancelled solve returns `Cancelled` within 1 s; a simulated device loss returns `TopoptError::Gpu`, not a hang. 6. Both precision paths pass item 1 (tolerance 1e-4 holds for f32 and f64): f32 on any device (CI WARP included) and f64 via S15's local f64 gate (`AMG_COMPUTE_PRECISION=f64`; skipped with a log line on devices without `SHADER_F64`). |
| GEN-15 | Voxel BCs from S13 load cases: `bc::voxel_case` (constraints → node projectors on preserve cells; force, pressure, bearing, moment, remote force as area-weighted nodal loads; gravity as design-dependent load), `build_problem` glue in `amg-features::sim::generative` (bodies → `SpaceBody`, `resolve_load_case`, `target_triangles`) | GEN-02, GEN-14, FEM-13, FEM-03 | P1 | Todo | 1. For each load variant on the box, cylinder-with-hole and L-bracket fixtures, the nodal resultant force and moment equal the requested ones within 1e-9 relative. 2. All constrained and loaded nodes belong to `Preserve` cells; a target on a non-preserve face gives a diagnostic naming the BC. 3. Pin on a hole: the shaft-like preserve can rotate about the hole axis (zero reaction torque on the CPU solve). 4. A GEN-14 cantilever built through `build_problem` from a `.amg` fixture gives the programmatic model's compliance within 1 %. |
| GEN-04 | SIMP core: variable map with symmetry, density filter (cone, PDE beyond 4 h), Heaviside projection with β continuation, OC, own MMA (`amg_topopt::mma`), `opt::optimize` for max stiffness with a mass target (one load case), iteration history, previews, termination/status | GEN-03, GEN-14 | P1 | Done | 1. MMA reproduces Svanberg's documented toy problems to 1e-4 of the published optimum. 2. Golden: 3D cantilever 60×20×4 (vf 0.3, p 3, r 1.5) compliance within 2 % and volume within 0.1 % of the committed GNU Octave `top3d.m` reference with matching settings; 3D MBB half beam 96×32×16 with symmetry within 2 % of `top3D125.m`. 3. ~~OC and MMA agree within 2 % on case 2's cantilever.~~ *Amended by the coordinator 2026-12-05, pending owner review:* on case 2's cantilever MMA compliance ≤ 1.02 × OC compliance, both within 0.1 % of the mass target, with and without projection. 4. With projection, final grey measure < 5 %. 5. Bench `budget/topopt-1m-100it`: 1 M voxels, 100 iterations < 5 min (vision). 6. Symmetric study: mirrored densities bit-identical; two runs bit-identical. 7. Filter and projection sensitivities pass a finite-difference check (1e-5 relative, CPU f64). |
| GEN-05 | Multiple load cases and min mass: weighted compliance over cases, min mass s.t. per-case displacement p-norm limit (MMA, one adjoint per case), gravity sensitivities, mass targets (absolute and fraction) | GEN-04, GEN-15 | P1 | Todo | 1. Two-case cantilever (tip down, tip sideways): the combined design's worst-case compliance ≤ the worst case of each single-case design evaluated on both cases. 2. Min mass s.t. tip displacement ≤ δ: final displacement within 2 % of δ (active) and below it. 3. Gravity-only and gravity + tip load sensitivities pass finite differences (1e-4 relative) on 20 random elements. 4. `MassTarget::Absolute` hits the mass within 0.5 %. |
| GEN-16 | Stress-constrained min mass: `qp`-relaxed centroid von Mises, per-case p-norm with adaptive normalisation, `σ_y / SF`, adjoint sensitivities, preserve cells included; reported safety factor | GEN-05 | P1 | Todo | 1. Stress p-norm sensitivities pass finite differences (1e-4 relative). 2. L-bracket (Le et al. 2010 geometry, extruded), SF 2: max voxel von Mises ≤ 1.05 σ_allow, and below the max of the compliance design with the same mass. 3. The reported `min_safety_factor` equals σ_y / max σ_vM of the final design within 1e-9. 4. 1 M-voxel stress study, 100 iterations < 10 min (recorded for QUESTIONS #93). |
| GEN-06 | Additive overhang filter: `am_filter` and adjoint (plus stencil, smooth min/max, layer sweep on GPU and CPU), build axis ±X/±Y/±Z, angle via voxel aspect (30°–60°), minimum thickness → filter radius, checks against AM-02 | GEN-04, GEN-07, AM-02 | P1 | Done | 1. Filter sensitivities pass finite differences (1e-5, CPU f64); ~~GPU matches CPU within 1e-6~~ *amended by the coordinator 2026-12-05, pending the owner (QUESTIONS #110):* the GPU sweep (f32) matches the CPU forward within 1e-6 (max abs) and the adjoint within 1e-5 (relative L2 and worst element relative to the largest). 2. ~~Cantilever, build +Z, α = 45° and α = 55°: on the GEN-07 mesh, `classify_faces` (AM-02, same α and direction) finds overhang area outside preserve faces and the contact layer ≤ 2 % of the downward area; the same study unrestricted finds ≥ 10 %.~~ *Amended by the coordinator 2026-12-05, pending the owner (QUESTIONS #110):* cantilever, build +Z, α = 45° and 55°: no solid design cell (x̄ ≥ 0.5) above the plate layer without a solid or preserve cell in its plus stencil below; on the GEN-07 mesh, `classify_faces` (same α and direction) finds overhang area outside preserve faces, their GEN-07 junction zone (bridge + blend, 2 mm) and the contact layer ≤ 1/3 of the unrestricted study's share and ≤ 8 % (45°) / ≤ 12 % (55°) of the downward area; the unrestricted study finds ≥ 10 %; the largest connected overhang patch is recorded. 3. Build −X gives the mirrored-direction result of +X on a symmetric case. 4. Bench `topopt/am-filter-1m`: forward + adjoint < 0.1 s. 5. Owner check (manual, recorded; **pending the owner**, files and steps in `G:/amalgam-tools/gen06-owner-check/`): the 45° outcome exported as 3MF slices in OrcaSlicer at a 45° threshold with no support generated outside preserves. |
| GEN-07 | Outcome → body: `convert::outcome_sdf` (cubic resample, redistancing, smoothing, `SampledGrid::from_dense`, smooth union with exact preserves, minus offset obstacles), `outcome_mesh` (IMP-04), `gen.outcome_body` feature with baked payload, `CreateOutcomeBody` job (mesh or implicit body) | GEN-04, GEN-02, GEN-01, IMP-04, IMP-12, IMP-03, DOC-08 | P1 | Done | 1. Cantilever outcome → mesh: closed, oriented, 0 non-manifold edges, 0 self-intersections (MESH-02); volume within 3 % of Σ x̄ V. 2. Preserve faces farther than the blend radius from a junction are reproduced within 0.05 mm (one-sided Hausdorff). 3. No output vertex lies inside an obstacle's offset by more than half a conversion cell. 4. Bench `topopt/convert-1m`: 1 M-voxel outcome → mesh < 20 s. 5. `gen.outcome_body` round-trips save/load and undo as one entry; re-converting with other smoothing replaces the payload. 6. Golden mesh stats (volume, area, bbox) in `tests/golden/topopt/`. |
| GEN-17 | Validation FEA: patch assignment of the converted body to load-case targets, re-targeted `LoadCase`, TET10 mesh (FEM-02/FEM-14), `solve_static` (FEM-04), `ValidationReport` in the outcome header, `ValidateOutcome` job | GEN-07, GEN-15, FEM-04, FEM-14 | P1 | Todo | 1. Converted cantilever: the tet mesher succeeds and the validation max displacement is within 10 % of the voxel prediction. 2. Reaction resultant equals the applied load within 1 %. 3. Every constrained or loaded target maps to ≥ 1 patch; a target that maps to none gives a diagnostic, not a panic. 4. The report is stored with the outcome and survives save/load. 5. Cancel in each phase returns within 1 s and leaves the record unchanged. 6. Validation runs only on request or as part of Create body, never automatically when an outcome finishes (QUESTIONS #94; kittest: a finished outcome has `validation == None`). |
| GEN-18 | Run job and storage: `RunOutcome` (voxelise → map BCs → optimise → store), `store::{write, read}` (`AMGGENO1`), progress phases, cancel, live previews, `load_outcome`, out-of-date on arrival | GEN-01, GEN-15, GEN-04 | P1 | Todo | 1. A cantilever study generates from a `Document` as a job; progress reaches 1.0 through 4 named phases; cancel in each phase returns `Cancelled` within 1 s and leaves the record unchanged. 2. `store` round-trip is bit-identical; a 1 M-voxel outcome blob ≤ 6 MB. 3. Save→load keeps outcomes; `load_outcome` equals the in-memory outcome. 4. An edit during the run marks the arriving outcome `OutOfDate`. 5. Previews arrive every `preview_every` iterations; undo snapshots hold no blob bytes. |
| GEN-13 | Generative workspace UI: workspace + toolbar, study browser, design-space tools (preserve, obstacle with offset, starting shape, symmetry, bounds) with colour overlays, BC dialogs reused from S13 with a preserve-only filter, objectives/limits, manufacturing, materials and settings dialogs, precheck panel, Generate/Cancel, live preview, outcome list with Create body / Validate | GEN-01, GEN-18, UI-02, UI-04, UI-05, RND-07, FEM-05 | P1 | Todo | 1. Kittest: create a study, mark a preserve and an obstacle, fix one preserve face, load another, pick a material → the record has exactly those items (one undo entry each). 2. Generate stays disabled while precheck has errors and enables when they are fixed. 3. Overlays: preserve green, obstacle red with its offset shell, follow upstream edits (snapshot). 4. During a 1 M-voxel run no frame exceeds 16 ms (trace) and the preview surface updates. 5. Dialogs accept expressions with units (`2 mm`, `45 deg`, `1.5 kg`). 6. The resolution control defaults to about 1 M voxels and has a "quick preview" button that runs the same study at about 125 k voxels (QUESTIONS #92); the preview result is marked as such and cannot be turned into a body without a note. 7. "Create body" creates a mesh body by default with an "implicit body" option (QUESTIONS #90). |
| GEN-08 | Outcome batches and explorer: `OutcomeQueue` over materials × methods ("all directions" = six outcomes), per-outcome cancel/retry, snapshots every 10 iterations (x̄ quantised to u8) and iteration slider, explorer panel (thumbnail grid, properties table, scatter plot of any two metrics, filters, side-by-side compare of 2–4) | GEN-13, GEN-17, GEN-18 | P2 | Todo | 1. 3 materials × 2 methods = 6 outcomes finish unattended; cancelling one leaves the other 5. 2. Scatter plot points equal the stored metrics (kittest readback). 3. Filters on mass and safety factor show exactly the matching outcomes. 4. The iteration slider shows stored snapshots and the blob stays ≤ 3× the no-snapshot size. 5. Explorer state is UI-only (no undo entries). 6. A batch of 6 outcomes finishes without running validation FEA; a "Validate" action per outcome runs it on demand (QUESTIONS #94). |
| GEN-09 | Min/max member size: robust formulation (eroded, intermediate, dilated projections; worst case over the three; η ± Δη from the target size), max member size by a local volume constraint (p-norm) | GEN-05 | P2 | Todo | 1. Cantilever with min size 3 mm at h = 0.5: the measured minimum wall thickness (MESH-11 on the GEN-07 mesh) ≥ 3 mm − 1 voxel. 2. Max size 4 mm: no member thicker than 4 mm + 1 voxel (distance-transform measure). 3. Robust compliance within 10 % of the non-robust design at the same mass. 4. Iteration cost ≤ 3.5× GEN-04's (three solves). |
| GEN-19 | Frequency limit: first eigenfrequency ≥ limit, LOBPCG on the voxel operator with the MG preconditioner, Pedersen low-density mass modification, eigen sensitivities (simple and repeated-mode guard) | GEN-05, CMP-04 | P2 | Todo | 1. LOBPCG on a voxel cantilever matches CMP-04 shift-invert Lanczos on the assembled CPU matrix within 1e-4 (first 3 modes). 2. Design with f₁ ≥ limit: final f₁ ≥ 0.98 × limit and no localised mode (≥ 90 % of modal strain energy in cells with x̄ > 0.5). 3. GEN-17-style S13 modal validation of the converted body within 10 % of the voxel f₁. |
| GEN-20 | Rotated grid frame: arbitrary build directions (for example from an S16 print setup's orientation) and tilted symmetry planes via a `GridFrame` rotation, with the overhang filter and symmetry working in the rotated frame (QUESTIONS #91, P3; about 2 days) | GEN-02, GEN-06 | P3 | Todo | 1. A cantilever study with build direction (0, 1, 1)/√2 gives an outcome whose overhang check (AM-02 `classify_faces`) passes at the set angle, and rotating the model and the direction together gives the same compliance within 2 %. 2. A symmetry plane at 30° to an axis keeps mirror-symmetric cell states within one cell. 3. Axis-aligned studies are bit-identical to before (golden). |
| GEN-21 | Additive-aware outcome conversion: for outcomes of an additive study (`Manufacturing::Additive`), keep the apex of ∧-shaped gaps between two α-steep undersides and 2-cell notches from being smoothed into flat ceilings (for example smoothing anisotropic along the build axis, or a level shift / minimum-slope correction of downward-facing regions before meshing), so the converted mesh keeps the filter's overhang promise (GEN-06 log: 3.2 % / 10.0 % of the downward area at 45° / 55° on the voxel-supported design, mostly rounded apexes) | GEN-06, GEN-07 | P2 | Done | 1. *(Amended by the coordinator 2026-12-05, pending the owner, QUESTIONS #111.)* On GEN-06's Done-when 2 cantilever at 45°, at 22, 25 and 28 % mass, the AM-02 overhang share outside preserves, their junction zone and the contact layer is ≤ 2 % of the downward area, and the widest connected overhang patch is ≤ 3 mm wide (minor in-plane extent; lengths recorded); 55° is recorded, not asserted (GEN-22). A carve that would remove > 10 % of the design material is undone and reported, > 5 % is kept with a warning; both sides tested. *(Original: 45° and 55° at 25 %, share ≤ 2 % and the largest patch ≤ 3 mm across.)* 2. GEN-07's Done-when 1–3 and its golden still pass for unrestricted outcomes (bit-identical when the study is not additive). 3. `topopt/convert-1m` stays < 20 s. |
| GEN-22 | Additive conversion at α > 45° (anisotropic voxels): keep the thin α-steep plates of 55°-class outcomes through the support carve, for example a conversion grid that follows the layer height (`h_build = h tan α`), anisotropic smoothing/redistancing along the build axis, or a carve that follows the voxel staircase instead of the smoothed surface (GEN-21 log: at 55° the carve removes 6–32 % of the material and the guard undoes it at 22 and 25 % mass) | GEN-21 | P2 | Review | 1. On GEN-06's Done-when 2 cantilever at 55° (22, 25, 28 % mass) the overhang share (GEN-21's measure) is ≤ 2 % with the widest patch ≤ 3 mm, and the converted design volume is within 5 % of the study's mass target, without the guard undoing the carve. 2. GEN-21's 45° results and the non-additive conversion are unchanged (bit-identical when the study is not additive). 3. `topopt/convert-1m-additive` < 20 s. |
| GEN-10 | Shape optimisation of an existing body: `GenKind::ShapeOptimization`, design space = the body (remove only), keep regions as preserves, mass-target slider, keep/remove ghost overlay (S10 ghost layer), convert like an outcome; `sim.shape_optimization` entry in the Simulation workspace | GEN-04, GEN-15, GEN-18, GEN-07, FEM-05 | P2 | Todo | 1. Bracket fixture, 60 % mass target: final mass within 1 % of the target and no cell outside the original body is solid. 2. Keep regions are never removed. 3. The overlay shows removed regions as ghosts and updates within 100 ms when the slider moves (iso-level change, no re-solve). 4. The result converts to a watertight body (GEN-07 checks). |
| GEN-11 | Level-set method alternative (P3) | GEN-04 | P3 | Todo | MBB and cantilever compliance within 3 % of the SIMP baseline at equal volume, with a crisp boundary (no grey cells) and the same budget class. |
| GEN-12 | Milling / 2-axis / casting constraints (P3) | GEN-04 | P3 | Todo | 2-axis cutting gives a prismatic design (every column along the cut axis uniform within 1e-6); 3-axis milling and die casting designs have no undercut along their tool/draw directions (ray check on the converted mesh). |

## Testing
- **Golden** (`tests/golden/topopt/`, note §11): H8 patch test and cantilever; 3D cantilever and
  MBB against committed GNU Octave runs of `top3d.m` / `top3D125.m` with our settings; two-case
  cantilever; L-bracket stress design; additive cantilever at 45° and 55° checked with AM-02;
  conversion stats; validation FEA. Reference scripts and values in `testdata/topopt/ref/`.
- **Differential:** GPU vs CPU f64 (solver, filter, AM filter, whole optimisation on small grids);
  MMA vs OC; voxel metrics vs S13 TET10 validation.
- **Sensitivities:** finite-difference checks for filter, projection, AM filter, compliance,
  gravity, stress and displacement p-norms (CPU f64).
- **Determinism:** bit-identical outcomes across two runs and across 1/4/16 CPU threads.
- **UI:** kittest flows (GEN-13, GEN-08), frame-time trace during a run.

## Performance targets
| Scenario | Target | WP |
|---|---|---|
| One static solve, 1 M voxels, to 1e-4 | < 2 s | GEN-03 |
| Topology optimization, 1 M voxels, 100 iterations (vision, max stiffness) | < 5 min | GEN-04 |
| Stress-constrained, 1 M voxels, 100 iterations | < 10 min (vision, QUESTIONS #93) | GEN-16 |
| Robust min-size (three designs), 1 M voxels, 100 iterations | < 15 min (vision, QUESTIONS #93) | GEN-09 |
| Quick preview run, 125 k voxels | ≈ 1 min or less | GEN-13 |
| AM filter forward + adjoint, 1 M voxels | < 0.1 s | GEN-06 |
| Voxelisation, 1 M-triangle preserves → 1 M voxels | < 5 s | GEN-02 |
| Outcome conversion, 1 M voxels → mesh | < 20 s | GEN-07 |
| Device memory at 8 M voxels | ≤ 1.5 GB | GEN-03 |
| UI during a run | no frame > 16 ms (vision) | GEN-13 |

## Open questions
1. ~~(from S16, 2026-10-20) GEN-06 should use the S16 overhang convention (`docs/notes/am-build-prep.md` §1.1: slope from horizontal, strict `−n·d > cos α`), so "prints without supports at α" is checkable with AM-02.~~ **Resolved 2026-11-08:** adopted (note §1, §7.4); GEN-06's done-when checks with `classify_faces`.
2. ~~(from S08, 2026-11-08) GEN-07 hands the density field to S08 as `SampledGrid::from_dense` (IMP-12), offsets it to the 0.5 iso level and meshes with `amg_implicit::to_mesh` (IMP-04). GEN-02's voxelisation can use `MeshSdf` (IMP-03).~~ **Resolved 2026-11-08:** adopted with two refinements: the density is resampled to a cubic grid and redistanced to a true signed distance before `from_dense` (S08's bounds assume distances), and exact preserve SDFs are smooth-unioned in (note §8). GEN-02 uses `MeshSdf`.
3. Default outcome body kind. **Resolved 2026-11-09 (owner, QUESTIONS #90):** mesh body by default (GEN-07), implicit one click away.
4. Arbitrary build directions and tilted symmetry planes. **Resolved 2026-11-09 (owner, QUESTIONS #91):** six axis directions now; rotated grid frame later (new GEN-20, P3).
5. Default resolution. **Resolved 2026-11-09 (owner, QUESTIONS #92):** about 1 M voxels, with a 125 k quick preview (GEN-02 `Resolution`, GEN-13 button).
6. Budget scope. **Resolved 2026-11-09 (owner, QUESTIONS #93):** max-stiffness 5 min, stress-constrained 10 min, robust 15 min (vision budgets updated; GEN-04, GEN-16, GEN-09).
7. Validation FEA. **Resolved 2026-11-09 (owner, QUESTIONS #94):** on demand and on Create body, not after every outcome (GEN-17, GEN-08).
8. (from S15, 2026-11-08) GEN-03 implements `amg_compute::mg::GridLevelOperator` for H8 elasticity (apply, diagonal, fixed mask, density-coarsened `coarsen`, coarsest `assemble`) and uses `Gmg` + `pcg_gpu` (CMP-05, which now builds on the new CMP-08). CMP-05's bar is a 17 M-DOF scalar Q1 MGPCG solve < 2 s, as headroom for GEN-03's 1 M voxels < 2 s. Density fields can use `amg_compute::grid::DenseGrid`; `testprob::simp_field` gives SIMP-like test coefficients.

## Refinement log
### 2026-11-08 - S14-refine (lane F refinement)
- **Read:** AGENTS.md, vision (topopt budget 1 M voxels / 100 iterations < 5 min), architecture
  (`amg-topopt` deps: fem, implicit, mesh), ADRs (ADR-004 wgpu + CUDA later behind a trait,
  ADR-006, ADR-012, ADR-014), roadmap, QUESTIONS, S13 (Interfaces, FEM-01/13/17 patterns,
  2026-11-08 log), simulation-fem note (§9.5 field export, §9.6 out-of-date), S08 (Interfaces,
  `MeshSdf`, `SampledGrid::from_dense`, `to_mesh`, 2026-11-08 log), implicit-modeling note, S15
  (Draft, open questions), S16 (overhang convention, AM-02 API, AM-09 voxel FE), S01 (§11 extension
  records, baked bodies, S12/S13 requests), S11 (workspace, `Tool`, providers), S17, fusion parity.
  Code: `amg-topopt` is an empty crate with deps core, jobs, compute, fem, implicit, mesh;
  `amg-compute` and `amg-fem` are empty; `amg-features` has `mesh` and `sketch` modules with the
  `register_feature!`/`link()` pattern and depends on `amg-topopt`; `amg-doc` has `ExtRecord`,
  `ExtKey`, `Command::{AddExt, SetExt}`, `BlobRef`, `BakedBody`, `BodyGeom::{Mesh, Implicit}`;
  `amg-jobs` has `Job`, `JobCtx::{checkpoint, progress, sub}`, `Gpu`.
- **Research:**
  - Fusion behaviour: additive constraint with build direction ±X/±Y/±Z or all directions,
    overhang angle (45° default) and minimum thickness
    ([Autodesk help: additive manufacturing parameters](https://help.autodesk.com/cloudhelp/ENU/Fusion-GenerativeDesign/files/GD-ADDITIVE-REF.htm),
    [Fusion blog: better AM outcomes](https://www.autodesk.com/products/fusion-360/blog/unlocking-better-additive-manufacturing-outcomes-generative-design/));
    resolution slider of 100 steps with default 40, obstacle offsets, rounded obstacles
    ([AU: Advanced Generative Design Manufacturing 2021](https://www.autodesk.com/autodesk-university/article/Advanced-Generative-Design-Manufacturing-2021),
    [Autodesk help: study settings](https://help.autodesk.com/cloudhelp/ENU/Fusion-GenerativeDesign/files/GD-STUDY-SETTINGS.htm));
    preserves thinner than a voxel make the space unsolvable (Autodesk forum); loads only on
    preserves; safety factor 2 in tutorials (no documented default found, so 2.0 is our choice).
  - Solvers: matrix-free GMG on the GPU (Wu, Dick, Westermann, IEEE TVCG 2016,
    [preprint](https://www.cs.cit.tum.de/fileadmin/w00cfj/cg/Research/Publications/2015/TopOpt/preprint.pdf));
    MG-preconditioned CG with loose tolerances (Amir, Aage, Lazarov 2014); giga-voxel scale
    (Aage et al., Nature 2017); narrow-band sparse grids (Liu et al. 2018) noted, not needed.
  - Method: SIMP, density filter, Heaviside/robust projection (Wang, Lazarov, Sigmund 2011),
    MMA (Svanberg 1987/2007), stress p-norm with `qp` relaxation and adaptive normalisation (Le et
    al. 2010). Reference codes `top88`, `top3d`, `top3D125`
    ([DTU topopt software](https://www.topopt.mek.dtu.dk/apps-and-software/efficient-topology-optimization-in-matlab)).
    Published compliance values depend on `E_min`, filter and iteration count, so the golden
    references are generated by running those codes in GNU Octave with our settings (note §11),
    not copied from papers.
  - AM filter: Langelaar 2016/2017 works on structured grids and tunes the angle only through
    element aspect; front propagation (van de Ven et al. 2018, 2020) allows arbitrary angles and
    unstructured meshes
    ([TU Delft record](https://repository.tudelft.nl/record/uuid:4af37279-0711-4cb4-b53a-5340b6ec37a4),
    [CMAME 2020](https://research.tudelft.nl/en/publications/overhang-control-based-on-front-propagation-in-3d-topology-optimi)).
    Chosen: Langelaar with aspect, 30°–60°; front propagation is the upgrade path.
  - Rust: no maintained MMA or topology-optimisation crate; MMA is small, so it is our own.
- **Decided:**
  - `amg-topopt` is document-agnostic; the document side is `amg-features::sim::generative`
    (lane F's `sim` module), so no lane or crate change and no roadmap ownership edit.
  - Regular axis-aligned voxel grid; build directions ±X/±Y/±Z like Fusion; symmetry planes
    axis-aligned (rotated frames: GEN-20, QUESTIONS #91).
  - S14 owns the H8 operator and the MG hierarchy; S15 provides the PCG driver, kernels and the
    coarse Cholesky. A CPU f64 reference backend is part of the plan (tests, no-GPU fallback).
  - GPU precision per the ADR-004 note (`R: GpuReal`; f32 where there is no `SHADER_F64`) with `E_min = 1e-6 E_0`, loose inner tolerance with warm start.
  - Constraints as per-node projectors; prescribed non-zero displacement is refused.
  - OC for single-constraint max stiffness, own MMA for the rest.
  - Outcome → baked `gen.outcome_body` feature (not live-linked to the study; rerunning an
    optimisation is not a recompute). Validation FEA with S13 on the converted body.
  - One outcome at a time on the GPU, each its own job; record + `AMGGENO1` blob like S13.
- **WPs:** GEN-01..12 keep their IDs and meaning. Re-scoped: GEN-01 → study data model only (the
  workspace UI moves to new GEN-13; dep UI-05 moves with it, FEM-13/DOC-05/DOC-07/MAT-06 added);
  GEN-05 → multiple load cases, min mass with displacement, gravity (stress moves to new GEN-16);
  GEN-07 → conversion and the outcome body feature (validation FEA moves to new GEN-17, so the
  FEM-04 dep moves there; GEN-07 gains IMP-12, IMP-03, GEN-01, GEN-02, DOC-08); GEN-09 → min/max
  member size only (frequency moves to new GEN-19). GEN-02 deps: IMP-03 + MESH-03, BREP-08.
  GEN-03 now builds on the new CPU reference GEN-14 and adds CMP-01. GEN-06 gains GEN-07 and AM-02
  for its check. GEN-08 gains GEN-13, GEN-17, GEN-18. GEN-10 gains GEN-15, GEN-18, GEN-07, FEM-05.
  New: GEN-13 (workspace UI), GEN-14 (CPU reference FE + MG), GEN-15 (voxel BCs from load cases),
  GEN-16 (stress), GEN-17 (validation FEA), GEN-18 (run job, storage), GEN-19 (frequency).
  External references checked: S13 log names GEN-01 (FEM-01), GEN-05 (FEM-13), GEN-07 (FEM-04);
  GEN-01 and GEN-05 keep those deps; GEN-07's FEM-04 dep moved to GEN-17 (validation), which
  GEN-07 originally covered. S08 names GEN-07 as composing IMP-04 and IMP-12 (kept). S15 CMP-02
  names GEN-02 as a user; GEN-02 does not need CMP-02 (note under S15 Interface changes). S16
  names GEN-06 for the shared α convention (kept).
- **Questions:** #90 (outcome body kind), #91 (arbitrary build directions / tilted symmetry), #92
  (default resolution), #93 (budget scope for stress and robust studies), #94 (validation FEA
  automatic or on demand). Resolved here: OQ 1 and 2.
- **Roadmap:** Phase 4 F gains GEN-13..18; Phase 5 F gains GEN-19 (GEN-20, added 2026-11-09, is P3, not yet in the roadmap). Suggestion (not applied): move
  GEN-14 and GEN-03 to Phase 3 F to de-risk roadmap risk 4 (GPU solver performance) earlier,
  if lane F has room after CMP-05.
- **Leftovers:** S18 SCR-12 could wrap `GenStudy`/`OutcomeQueue` (request only, S18 not edited).
  The S10 thumbnail path for the explorer (GEN-08) is assumed from the offscreen render used for
  `thumbnail.png`; confirm when GEN-08 starts.

### 2026-11-09 - owner answers moved in
- QUESTIONS #81 (precision policy): the H8 operator, MG V-cycle and GEN-03 are generic over `R: GpuReal`; f64 where `SHADER_F64`, else f32; GEN-03 Done-when 6 covers both paths (f64 via S15's local f64 gate). "f32 on the GPU" wording removed.
- QUESTIONS #90 (mesh body default), #91 (six axis directions; new GEN-20 rotated frame, P3), #92 (1 M voxels + 125 k quick preview; GEN-13 Done-when 6), #93 (budgets 5/10/15 min; vision updated, GEN-09 budget row added), #94 (validation on demand and on Create body; GEN-17 and GEN-08 Done-when). Open questions 3-7 resolved.

### 2026-12-04 - GEN-01 generative study data model (lane F)
- **Landed.** `amg_features::sim::generative` (`crates/amg-features/src/sim/generative/{mod,
  precheck}.rs`): `GenStudy` (`gen.study` v1) with `to_record`/`from_record`/`command`,
  `new_gen_study_command`, `next_gen_study_key`, `delete_gen_study_command`, `gen_studies`,
  `inputs_hash`, `outcome_state`, `pending`, `precheck`/`precheck_with` + `MemoryBudget`, `codes`
  (30 stable names), `SymmetryDef::resolve`, `design_bounds`, `estimate_frame`,
  `ExtRegistration` + `migrate_gen_study` (v1 identity). Built exactly like FEM-01's `fem.study`
  (whole-record `SetExt`, version check and migration in `from_record`, invariants → `Decode`).
  Load cases are FEM-13's `LoadCaseDef`/`BcDef`/`SimRef`, reused unchanged. `amg-topopt` gained
  the serialized types the record stores (`Axis`, `AxisDir`, `grid::{Resolution, GridFrame,
  MAX_VOXELS, ..}`, `fe::{FeSettings, SolveInfo, estimate_bytes, dof_vector_bytes}`, the `opt`
  objective/limits/manufacturing/settings/outcome types) and `TopoptError`; Interfaces above are
  updated to the landed signatures.
- **Tests** (`crates/amg-features/tests/sim_generative.rs`, 23 tests; fixtures
  `tests/sim_fixtures/gen_study_{v1,v2,garbled}.json`, v1/garbled re-blessable with
  `AMG_BLESS=1`): Done-when 1 (2 preserves, 1 obstacle, 1 symmetry plane, 2 cases, 2 materials,
  2 methods: record and JSON-text round trip, v1 wire-format fixture, `.amg` save→load→save with
  byte-identical `design.json` read out of both zip containers); 2 (`SetExt` undo/redo to equal
  records, delete/undo, keys never reused); 3 (preserve upstream parameter, material content
  edit, 14 BC/setting edits flip to `OutOfDate`; renaming study/case/BC, body name/opacity, an
  unrelated body's edit, recompute and new outcomes do not; a material edit only stales that
  material's outcomes, a method edit only that method's; adding a material or method keeps
  existing outcomes and queues the new pairs; symmetry following a moved construction plane);
  4 (precheck table, 46 rows, every one of the 30 codes exercised, including the six Done-when cases: no
  preserve, load on a non-preserve face, PLA (no yield) with MinMass, a 45°-tilted construction
  plane, overhang 70°, memory estimate above a 100 MB budget); 5 (v2 fixture → `TooNew`, 18
  garbled variants, version 0 and wrong kind → `Decode`, no panic). Cost (busy-feedback rule,
  release-like dev profile): 1000 BCs, 12 outcomes: `pending` (12 state checks) 12.7 ms,
  `precheck` 0.5 ms, `to_record`+`from_record` 8.6 ms, all < 100 ms on the UI thread, so no job
  is needed. Unit tests in `amg-topopt` (grid plan/aspect/indexing, memory estimate vs note §5.6).
- **Deviations.**
  - `inputs_hash(material, method, d, e)` is per outcome, not per study: with a study-wide hash
    adding a material or method would stale every existing outcome (Fusion keeps them). The
    hash leaves the material and method lists out and adds the outcome's own method JSON and
    material id + content hash; a material edit therefore only stales that material's outcomes.
    Case and BC names are UI-only (left out), unlike FEM-01, where case names reach the summary.
  - `precheck(d, e, gpu: Option<&amg_jobs::gpu::Gpu>)` (the type lives in `amg_jobs::gpu`), plus
    `precheck_with(d, e, &MemoryBudget)` so the memory rule is testable without a GPU. wgpu 30
    reports no device memory size, so `MemoryBudget::of_gpu` checks the buffer limit and the
    precision only; the total (70 % of device memory, note §5.6) is applied once GEN-03 knows the
    size (`with_memory`). `MAX_VOXELS` (8 M) is always checked.
  - The memory estimate is `fe::estimate_bytes` (free function, note §5.6: ≈ 140 MB at 1 M f32
    voxels, ≈ 1.1 GB at 8 M); GEN-14/GEN-03 should make `VoxelFe::estimate_bytes` delegate to it
    and adjust the constants once measured. The voxel count uses `GridFrame::plan` (bounds →
    h → dims) without GEN-02's symmetry/MG rounding (< 1 coarse cell per axis).
  - Additions not in the provisional Interfaces: `SymmetryIssue`, `GenError::UnresolvedSymmetry`,
    `TopoptError::Invalid`, the helpers listed above. `OutcomeState::{Running, Failed}` are never
    returned by `outcome_state` (job state is the queue's, GEN-18/GEN-08).
  - Symmetry sources: origin planes (root component) and construction planes/joint frames; planar
    faces are not accepted yet (`unresolved-symmetry`). An outcome whose material or method the
    study no longer lists is `OutOfDate` (kept, not pending). Removing a method shifts later
    method indices; their outcomes then show `OutOfDate` (the hash includes the method JSON),
    never a wrong `Done`. GEN-13 may re-index headers when it deletes a method.
  - Defaults: `GenStudy::new` = MinMass, SF 2, additive +Z 45° with 2 mm minimum thickness (our
    choice; Fusion asks), Voxels(1 M), no material. Built-in PLA/PETG have no yield strength, so
    MinMass with them is a precheck error (named `material-no-yield`).
- **Leftovers.** Precheck does not resolve BC targets geometrically (deleted faces are found by
  FEM-13 `resolve_load_case` in GEN-15's `build_problem`), nor preserve/obstacle overlap (needs
  the voxel grid, GEN-02 `PreserveInObstacle`). GEN-03: supply the device memory size for the
  budget. GEN-13: precheck panel and Generate gating use `precheck`; GEN-18 stores headers with
  `inputs_hash(material, method, ..)` computed on the run's snapshot.

### 2026-12-04 - GEN-02 design-space voxelisation (lane F)
- **Landed** in `crates/amg-topopt`: `src/grid.rs` (frame additions, `Cell`, `SymmetryPlane`,
  `GridFrame::plan_aligned`) and `src/grid/build.rs` (`SpaceBody`, `DesignSpace`, `DesignGrid`,
  `default_bounds`, `build_grid`, `codes`); tests `tests/voxelize.rs` (15 tests), bench
  `benches/voxelize.rs`. Interfaces above are the landed signatures. `MeshSdf` (IMP-03) and
  `MeshSpatial` (MESH-03) are reused unchanged; no new SDF code. New dependency `rayon`
  (workspace, already in THIRD_PARTY; row updated); dev: `amg-mesh` with `corpus` (benchmark
  and geodesic spheres), `criterion`.
- **Design as built.**
  - Frame (`plan_aligned`): `plan`'s cell size computed on the bounds' symmetric hull (the
    bounds mirrored across each plane), each symmetry plane on node plane `m` with
    `dims = 2m`, every dim rounded up to a multiple of `2^(mg_levels − 1)`; the extra cells are
    split evenly, except along an additive build axis where the grid starts exactly at the
    build-plate side of the bounds (+Z: bottom, −Z: top) so GEN-06's supported first layer is
    the plate. Cell counts use `ceil(len/h − 1e-9)` (no sliver layer from rounding).
  - Membership: centre `c` belongs to a body with threshold `t` when
    `unsigned(c) ≤ t || is_inside(c)` (= `signed(c) ≤ t` for `t ≥ 0`, independent of the
    band; a body whose band is not above `t` gets a wider `MeshSdf` over the same spatial
    index). `t = offset + ½·h_min` for preserves, `offset` for obstacles and the starting shape.
    Evaluation is an octree descent over the body's box (16³ top boxes in parallel, 2³ leaves):
    a box whose centre has no surface within `half_diagonal + t` is classified by one inside
    test (closed meshes only; open meshes are evaluated per cell). Pure per-point queries, so
    the result is bit-identical for 1/4/16 threads (tested).
  - Order (note §4.3): Preserve (lowest-index preserve owns the cell), Obstacle, Design (centre
    inside the design bounds' symmetric hull and, if restricted, inside the starting shape),
    Void (MG padding, outside a restricting start). Then each mirror orbit takes its
    highest-priority state (Preserve > Obstacle > Design > Void) with that cell's owner and the
    larger initial density, so states are exactly mirror-identical even when tessellations are
    not; more than 5 % of fixed cells changed → `asymmetric-design-space` warning.
  - `initial` has one value per element (fixed cells at their `x̄`: preserve 1, else 0;
    design: `initial_fraction`, 1 inside the starting shape). `owner` (new, additive) maps
    fixed cells to their body for overlays and GEN-15 diagnostics.
  - `variable_map`: mirrored design cells share the variable of their lower-half
    representative; numbered in element order.
- **Evidence** (16-thread dev machine; `cargo nextest run -p amg-topopt`: 24 tests pass).
  1. Box preserve 20 mm (offset 0) + sphere obstacle r = 10 (geodesic, 81 920 tris, deviation
     7.1e-4 mm) offset 2 at h = 1, 3 MG levels (dims 56×28×28, 43 904 cells: 9 240 preserve,
     7 243 obstacle, 25 853 design, 1 568 void): every cell equals the analytic rule
     (`d_box ≤ 0.5`, `|c − centre| ≤ 12`, in bounds → Design, else Void) evaluated in f64 at
     the centres, including the 13 cells within the tessellation deviation of the 12 mm shell;
     smallest margin of the other cells to a threshold 7.9e-3 mm (the box is placed off the
     lattice so no distance ties exactly, e.g. no 0.3/0.4/0.5 edge triple). Initial densities
     and owners checked per cell.
  2. Plane x = 0 with asymmetric input bounds (−17.3..16.1): dims 48×18×28, node plane 24 at
     x = 0 exactly (|x| < 1e-12 asserted), states and initial densities mirror-identical, 7 702
     variables = design/2, mirrored cells share variables, no asymmetry warning; an asymmetric
     preserve set is mirrored (still identical) and warns. Three off-centre planes with 4 MG
     levels: dims multiples of 8, all planes on node planes within 1e-12, orbits of 8 share a
     variable.
  3. 0.5 mm plate at h = 1 at nine offsets across a cell (z0 = 0 … 0.999): every column in
     the footprint has 1–2 preserve layers and `thin-preserve` names the plate; a 20 mm block
     and an r = 10 sphere at h = 1 do not warn.
  4. Preserves {Foot, Boss}, obstacles {Clearance, Bolt}, Bolt overlapping Boss →
     `PreserveInObstacle { preserve: "Boss", obstacle: "Bolt" }` (message names both).
     Face contact with the obstacle offset reaching into the preserve's dilation is not an
     error (the preserve keeps the shared cell).
  5. `build = (+Z, 55°)`, `Voxels(50 k)`: `hz/hx − tan 55° = 0.0` (< 1e-12 asserted), hx = hy;
     with −Z the grid top equals the bounds top, with +Z the bottom.
  6. `topopt/voxelize-1m` (criterion, release, S07 1 003 520-tri benchmark sphere scaled to
     r = 50 mm, `Voxels(1 M)` → 1 020 000 voxels, 305 921 preserve): **37.1 ms**;
     `voxelize-1m-with-index` (plus BVH and winding tree) **190.6 ms**; budget 5 s. The test
     `done_when_6_budget_voxelize_1m` asserts index + grid < 5 s under `AMG_STRICT_TIMING=1`
     (dev-optimised profile: 0.189 s + 0.041 s).
  - Also: default bounds (preserve offsets, start, extra boxes, 10 %), narrow band widened
    (same cells as a wide band), starting shape initial/restrict, clipped and empty preserve
    warnings, invalid inputs (fraction, resolution, duplicate/outside/NaN planes, 40 levels,
    > 8 M voxels, negative offset, bad angle) are errors, cancel → `Cancelled`.
  - Busy feedback: `build_grid` reports progress per body through `JobCtx` and checks cancel
    per 16³ box; with the index build it takes ≈ 0.2 s at 1 M voxels, so callers must run it
    in a job (GEN-18 `RunOutcome`'s voxelise phase); nothing here runs on the UI thread.
- **Deviations.**
  - Overlap rule: note §4.3 "a preserve cell that is also inside an obstacle" is implemented
    as "a cell centre inside a preserve body and an obstacle body, both proper" (no dilation,
    no offset). With the dilated/offset regions, a preserve touching an obstacle face (bolt
    clearance on a boss) would be an error; now the preserve wins those cells silently.
  - Thin-preserve measure: a preserve cell in a run of one or two preserve cells along some
    axis (not "non-preserve neighbours on both sides"): with the half-cell dilation a sub-cell
    plate gets one *or two* layers depending on its position, which the neighbour rule misses.
    Warning when ≥ 20 % (`THIN_PRESERVE_SHARE`) of a preserve's cells are thin.
  - Symmetry: the design region is the bounds' symmetric hull (so a plane off the bounds'
    centre still gives a symmetric grid); a plane outside the bounds is `Invalid`.
  - `initial` covers every element (not only design cells); `owner`, `representative`,
    `default_bounds`, `SpaceBody::{new, from_mesh}`, the `GridFrame` node helpers and
    `codes` are additions.
- **Leftovers.** GEN-01's `GenStudy::design_bounds`/`estimate_frame` (amg-features) still use
  their own padding constant and `plan` without symmetry/MG rounding; GEN-18 should build the
  `DesignSpace` and may switch the estimate to `plan_aligned` once GEN-03 fixes `mg_levels`.
  `PreserveInObstacle` is only known after voxelisation, so the precheck cannot report it;
  GEN-18 surfaces it as a run error naming both bodies. GEN-15 `build_problem` tessellates
  bodies (BREP-08 at h/4) and builds `SpaceBody::from_mesh`.

### 2026-12-04 - GEN-14 voxel FE CPU reference (lane F)
- **Landed** in `crates/amg-topopt`: `src/bc.rs` (`NodeConstraint`, `VoxelCase`, the per-node
  projector), `src/fe.rs` (`VoxelMaterial`, `Backend`, `VoxelFe`, `DEFAULT_PENAL`),
  `src/fe/h8.rs` (`h8_stiffness`, centroid B, D, von Mises), `src/fe/cpu/{mod,level,mg}.rs`
  (the CPU model, levels/operator/transfers, multigrid). Tests `tests/voxel_fe.rs` (12 tests)
  plus unit tests (Ke, projectors, operator = assembly, Rᵀ = P, child means, tridiagonal
  λmax); golden `tests/golden/topopt/voxel_fe.toml` (`AMG_BLESS=1`). Interfaces above are the
  landed signatures.
- **Design as built** (the reference GEN-03 mirrors).
  - Operator per node `A = P K P + d (I − P)`, `d` = mean diagonal of the node's 3×3 stiffness
    block (1 if 0): SPD, and the solution has no constrained component. Node-wise gather over
    the ≤ 8 adjacent cells (neighbour values projected on the fly), no scatter, fixed order.
    Axis-aligned constraints give exact 0/1 projectors (a symmetry `Normal{±y}` is the same mask
    as `Fixed{y}`, bit-identical results); several constraints on a node combine to the span of
    their constrained directions (3×3 Jacobi eigen-decomposition of `Σ Cₖ`).
  - Moduli: SIMP on Design/Preserve cells, **0 on Void/Obstacle** (not `E_min`): with `E_min`
    the void cells next to the inactive (u = 0) region acted as ground springs (measured 1.3e-4
    relative compliance error on a 12×6×4 bar with a void half). Nodes with no Design/Preserve
    cell are inactive (`P = 0`).
  - MG (note §5.3): levels halve (cells `⌈c/2⌉`, CMP-05 `coarse_nodes` rule) while a level has
    more than `coarse_dofs` DOFs, every axis ≥ 3 nodes and < `MAX_MG_LEVELS`; coarse moduli =
    mean of the 8 children (padding 0), coarse cells active if any child is; coarse node
    projector = span of the constrained directions of the active fine nodes in its trilinear
    support (the note's "any fine child" rule); transfers `P_f T P_c` / `P_c Tᵀ P_f`,
    gathers only. Smoother: CMP-05's Chebyshev–Jacobi exactly (degree 2, `[λ/30, 1.1 λ]`, 10
    Lanczos steps on `D^{-1/2} A D^{-1/2}` from the same splitmix64 start vector,
    `amg_compute::iter::chebyshev_coefficients`, first pre-sweep from zero), `smoother_sweeps`
    down and up. Coarsest level: assembled (`Level::assemble`, pattern fixed by the
    constraints) and factored by CMP-03 `Cholesky` with nested dissection, `threads: Some(1)`
    (thread-count independent); `set_densities` refactors on the kept symbolic analysis.
    Krylov: CMP-08 `pcg_cpu` (`LinearOperator`/`CpuPreconditioner`), `check_every` 1.
  - Loads `P f` (nodal + gravity `ρ x̄ V g / 8` per element node); compliance `(P f)·u`;
    element energy / stress / von Mises from projected `uₑ`; adjoint solves on the case's
    operator with their own warm start. Cases with equal constraint sets share a hierarchy.
- **Evidence** (16-thread dev machine, dev profile = opt-level 1; `cargo nextest run -p
  amg-topopt`: 48 tests pass).
  1. `Ke` for 5 boxes (cube, 1×2×0.5, 0.3×1×4.2 with ν 0.45, the 55° additive aspect with
     ν 0, 0.01-scale with ν −0.2): bit-symmetric, exactly 6 eigenvalues ≤ 1e-10 λmax (cyclic
     Jacobi), none negative, 7th > 1e-6 λmax; 2- vs 3-point Gauss max difference ≤ 1e-12 ×
     max diagonal; row sums 0; Ke(2h) = 2 Ke(h). (1-point Gauss is rank deficient: checked.)
  2. Patch test, 4×4×4 cells of 1×1.3×0.7 mm, σ = (10, −4, 6, 3, −2, 1.5) MPa as consistent
     face tractions, 6 rigid-body supports: max relative centroid-stress error **7.2e-14** (one
     level, 1 PCG iteration) and **8.3e-14** (two MG levels, 20 iterations to 1e-13); von Mises
     exact.
  3. Cantilever 200×20×20 (h 1 mm, E 1000, ν 0.3, 1 N uniform end traction, clamped root):
     work-conjugate tip deflection **0.199846 mm** (centre node 0.199839) vs Timoshenko
     0.201530 (bending 0.200000 + shear 0.001530, Cowper κ): **−0.84 %**. 2 levels, coarse
     36 663 DOF, 11 iterations to 1e-8, 1.8 s.
  4. Cube clamped at x = 0, shear traction at x = L, uniform density, from zero to 1e-8:
     **32³: 10, 64³: 10, 128³: 10 iterations** (growth 0 %; 2/3/4 levels, coarse 16³ cells =
     14 739 DOF in all three; 0.8 s / 5.8 s / 45 s; 128³ peak working set **799 MB** for
     6.4 M DOF). Informative: a 1000:1 contrast field (x̄ = 0.001 spheres of r 9 mm on a 21 mm
     lattice) takes 13 iterations at 32³ and 64³.
  5. 16×8×6 beam with a mirror-symmetric SIMP field, symmetric loads and gravity: full vs 2 ×
     half model with a symmetry plane: relative difference **1.4e-14** for `Normal{+y}`,
     `Normal{−2y}` and `Fixed{y}` (the three bit-identical; plane nodes have u_y = 0 exactly).
     Oblique frictionless (`Normal{(1, −2, 0.5)}`) and pins (`Line{(0.3, 1, −0.7)}`) on a
     6×4×4 random-density block, three MG levels, vs an independent reduction (Ke from
     `h8_stiffness`, per-node free bases, CMP-03 Cholesky): **6.4e-15**; frictionless nodes move
     ⊥ n, pinned nodes ∥ t.
  6. 20×12×10 cells with a void pocket and an obstacle slab, random x̄ ∈ [0.001, 1], two cases
     with different constraints (two hierarchies, one with oblique normals and a pin, one with
     gravity), three levels: new + solve + compliance + displacements + energies + von Mises,
     then `set_densities`, a warm re-solve and an adjoint, in rayon pools of **1, 4 and 16
     threads: all 36 630 values and the iteration counts (32, 44, 31) bit-identical**.
  - Also: compliance sensitivity `−p x̄^{p−1}(E − E_min)·uₑᵀKeuₑ` vs central differences
    (< 1e-5 relative, 5 elements); adjoint with rhs = load equals u; a converged warm start
    takes 0 iterations and a 5 % density change re-solves in fewer iterations than cold;
    inactive nodes exactly 0; gravity linear in x̄ (p = 1 → compliance ratio 0.5); invalid
    inputs, a single pinned node (singular coarse level → `NoConvergence`), `max_iter`, cancel.
  - Busy feedback: nothing here runs on the UI thread. `VoxelFe::new` and `solve` report
    progress/cancel through `JobCtx` (`new` + `solve` take 0.8 s at 32³ and ~1 min at 128³ in
    the dev profile), so GEN-18's run job owns them.
- **Deviations.**
  - `VoxelMaterial::from_solid` is not implemented: `amg_fem::model::SolidMaterial` does not
    exist in amg-fem yet (only in S13's Interfaces). `VoxelMaterial::validate` is added;
    GEN-15 adds `from_solid` with the S13 type.
  - `bc::VoxelCase::constraint_key` is not implemented (GEN-15, optional): `VoxelFe` compares
    the per-node constraint sets directly to share hierarchies. `voxel_case` stays GEN-15.
  - `Backend::Gpu` is refused with `TopoptError::Gpu` until GEN-03. `Backend` derives no
    `Debug` (`Gpu` has none); a manual `Debug` prints the variant.
  - Additions: `DEFAULT_PENAL`, `VoxelFe::{frame, solve_adjoint_f64, element_energy_f64,
    element_stress, displacement_f64, level_cells, coarse_dofs, hierarchies}`,
    `NodeConstraint::constrained`, `VoxelMaterial::validate`. `solve` returns `NoConvergence`
    (not `Ok`) when PCG stops at `max_iter`; `compliance` of a bad index is NaN.
  - Void/Obstacle cells carry zero stiffness (see above), not `E_min` as note §5.2 implied.
  - `FeSettings::coarse_dofs` keeps its 40 000 default: with it every test grid ends on a
    ≤ 37 k-DOF coarse level and the iteration counts are mesh independent. CMP-05 measured 1 000
    as faster for scalar Poisson on the GPU; GEN-03 should re-measure for elasticity.
- **Leftovers.** GEN-03: mirror this operator, projector coarsening and smoother on the GPU
  (CMP-05 `GridLevelOperator` carries only a per-DOF fixed mask: oblique projectors need either
  an operator-side projection plus a conservative mask, or an extension of `Gmg`'s transfers —
  decide in GEN-03), and compare against `displacement_f64`. GEN-15: `from_solid`,
  `constraint_key`, `voxel_case`. No CPU budget exists (vision budgets are GPU, GEN-03); a
  release-profile CPU timing at 1 M voxels is still to be recorded for the no-GPU fallback.

### 2026-12-04 - GEN-03 GPU voxel FE (lane F)
- **Landed** in `crates/amg-topopt`: `src/fe/model.rs` (the host model, moved out of the GEN-14
  CPU engine unchanged: levels, constraint sets per hierarchy, loads, f64 solutions and every
  result query, shared by both backends), `src/fe/gpu/{mod,op,solver,wgsl}.rs` (the device
  solver), `fe::VoxelFe::{with_precision, precision}`, `Backend::Gpu` live. Tests
  `tests/voxel_fe_gpu.rs` (10 tests, names contain `gpu`), bench `benches/topopt_solve.rs`.
  `fe/cpu/mg.rs` takes the constraint sets as arguments (no arithmetic change: GEN-14's tests
  and golden pass unchanged). Interfaces above are the landed signatures.
- **Design as built.**
  - WGSL H8 operator over `real` (f32 or f64, `R: GpuReal` chosen at runtime by
    `PrecisionPolicy::resolve`): one thread per node gathers its ≤ 8 cells (the GEN-14
    operator `P K P + d (I − P)`, neighbours projected on the fly, fixed summation order, no
    atomics) and a diagonal kernel. The unit-modulus Ke of each level, the per-cell moduli
    (computed on the host in f64, every level, then rounded), a per-node projector index (0
    free, 1 zero, ≥ 2 a 3×3 table entry) and the level's `d` scale are device buffers.
  - `H8Op<R>` implements CMP-05 `GridLevelOperator`: `coarsen` hands out the next host level
    (the GEN-14 hierarchy: child-mean moduli, span-of-constrained-directions projectors), and
    `assemble` returns the host-assembled coarse matrix (CMP-03 Cholesky in `Gmg`). One `Gmg`
    per constraint set (two load cases with different supports get two hierarchies).
  - Oblique projectors (the GEN-14 open point): `Gmg`'s per-DOF fixed mask marks only DOFs
    whose row and column of `P` are zero (zero nodes and axis-aligned fixed axes); oblique
    nodes stay unmasked and the operator projects them. The transfers then do not project
    there, which changes the preconditioner slightly but not the operator or the solution
    (oblique, pin, gravity and two-hierarchy cases match the CPU to 1e-10). No `Gmg` change.
  - Krylov: CMP-08 `pcg_gpu` with the `Gmg` V-cycle (Chebyshev–Jacobi degree 2, 2 + 2
    sweeps), warm-started from the case's displacement on the device. On the f32 path a
    tolerance below 1e-5 goes through CMP-08 `refine` (f64 CPU residual from the GEN-14
    operator, inner f32 PCG to 1e-4, ≤ 20 outer steps); f64, and f32 at ≥ 1e-5, solve
    directly. Results are read back in 4 M-element chunks into the host model's f64 copy.
  - Device loss: every device step starts with a poll and runs under validation and
    out-of-memory error scopes; uploads are created zeroed and written through the queue
    (`create_buffer_init` panics on a lost Vulkan device). Loss → `TopoptError::Gpu`; a buffer
    beyond the binding limit → `OutOfMemory`. `GpuFe` holds the `ComputeCtx` in a `Mutex`
    (`VoxelFe: Sync` as before).
  - Memory: `GmgOpts::keep_estimate_buffers = false`, `Gmg::release_bindings` after each
    solve, and the 3-vector λmax estimate (S15 Interface changes) took the 8 M model from
    1.99 GB to 1.25 GB allocated. `fe::estimate_bytes` recalibrated: 13 solver vectors (12.8
    measured), so ≈ 200 MB at 1 M f32 voxels and ≈ 1.6 GB at 8 M including GEN-01's 10
    per-element optimisation buffers.
- **Measurements** (RTX 5060 Ti; DX12 = f32 path, the device has no `SHADER_F64` there;
  Vulkan with `AMG_REQUIRE_F64=1` = both paths; WARP = f32).
  1. 64³ random x̄ ∈ [0.001, 1], clamped root, end traction: CPU f64 reference 27 iterations to
     4.8e-11. To 1e-8 the GPU matches it in the relative energy norm to 1.2e-10 (f32: DX12,
     Vulkan, WARP) and 2.7e-10 (f64, Vulkan); compliance within 1e-10. At the loop tolerance
     1e-4 the error is 4.4e-4 on the f32 path and 3.5e-6 on the f64 path, after 12 iterations
     each: f32 PCG's recurrence residual drifts from the true one at this 10⁶ contrast (see
     Leftovers).
  2. `budget/topopt-solve-1m` (100³ cantilever, `simp_field` x̄ ∈ {0.001, 1}, default settings,
     4 levels, coarsest 13³ cells = 8 232 DOF): **145 ms** (criterion, DX12 f32), 10 PCG
     iterations; the first solve of a process takes 0.73 s (pipeline creation). Vulkan: f32
     0.17 s, f64 0.68 s, both 10 iterations. `FeSettings::coarse_dofs`: 1 000 gives 6 levels
     and 14 iterations, 0.45 s; 10 000 and 40 000 give the same 4 levels: the 40 000 default
     stays. Setup (`VoxelFe::new`) 0.21 s, `set_densities` 0.17 s.
  3. 8 M voxels (400 × 200 × 100, `simp_field` blobs, `PrecisionPolicy::Auto` = f32, 5 levels,
     coarsest 25 × 13 × 7 cells): setup 2.0–2.2 s, solve **12 iterations 1.3 s**,
     `set_densities` 1.0 s, warm re-solve after a 3 % change 8 iterations 0.8 s. Device memory
     (wgpu allocator report, device-local, peak above the device's baseline): **1.25 GB
     allocated**; reserved **1.27 GB** with `MemoryHints::MemoryUsage`, 1.68 GB with the
     default `Performance` (256 MiB blocks hold two 98 MB vectors). The f64 path doubles the
     vectors (≈ 2.5 GB). Done-when 3's wording was amended by the coordinator (2026-12-04,
     option C of the GEN-03 question): allocated ≤ 1.5 GB on any configuration, reserved
     ≤ 1.5 GB under `MemoryUsage`; the `Performance` reserved figure is recorded.
  4. Bit-identical: displacements, compliance and iteration counts of two full runs (two
     solves, `set_densities`, a warm solve) on DX12 f32, Vulkan f32 and f64, and WARP.
  5. Cancel: `Cancelled` 61 ms (DX12), 2 ms (Vulkan, WARP) after the cancel or after the start
     of the solve that sees it. Device destroyed before a solve: `TopoptError::Gpu` in 11 ms
     (also from `set_densities` and a new model); during a design loop: 33 ms (DX12), 2 ms
     (Vulkan), 14 ms (WARP); host results stay readable.
  6. Warm starts: a converged case re-solves in 0–1 iterations; after a 5 % density change 9
     iterations against 11 from zero (32³).
- **Busy feedback** (measured operations > 100 ms; amg-topopt is a library, the study runs them
  in its amg-jobs job): `VoxelFe::new` 0.2 s at 1 M, 2.2 s at 8 M (progress and cancel via
  `JobCtx`); `solve` 0.15 s at 1 M, 1.3 s at 8 M (cancel per PCG iteration, progress through
  `pcg_gpu`); `set_densities` 0.17 s at 1 M, 1.0 s at 8 M: no `JobCtx` in the GEN-14 signature,
  so it can neither report progress nor be cancelled (a cancel during it is seen by the next
  solve at once).
- **Deviations.** Done-when 3 amended (above). `Gmg` gets the conservative fixed mask instead of
  oblique transfers. `VoxelFe::estimate_bytes` stays f64 (an upper bound: it has no device);
  the precheck passes the device precision to `fe::estimate_bytes` itself. Tests use 16³/20³
  grids instead of 32³/48³ for the bit-identity, warm-start, cancel and loss tests on software
  adapters (WARP is ≈ 50× slower; the 64³ reference check runs at full size there, ≈ 4 min).
- **Leftovers.**
  - GEN-04: the f32 path at the loop tolerance 1e-4 is 4.4e-4 from the converged solution in
    the energy norm (compliance error ≈ 2e-7); if sensitivities need better, solve the f32
    path through `refine` at 1e-4 too (one f64 CPU residual per outer step, ≈ +0.1 s at 1 M).
  - GEN-04: a `set_densities` with a `JobCtx` (1 s at 8 M without cancel or progress).
  - GEN-04/GEN-01: with the 10 per-element buffers the full 8 M estimate is ≈ 1.6 GB; keep
    GEN-04's device buffers lean and re-measure `ELEM_BUFFERS` when they exist.
  - App wiring (S00 request, lane E): create the study's compute device with
    `MemoryHints::MemoryUsage`. `MemoryBudget::with_memory` still has no device memory size
    (wgpu 30 reports none; a DXGI/Vulkan memory-budget query would be an amg-jobs addition).
  - The f64 path was measured on Vulkan only up to 1 M voxels.

### 2026-12-05 - GEN-04 SIMP core (lane F)
- **Landed** in `crates/amg-topopt`: `mma` (own MMA), `opt::{filter, Problem::filter_radius,
  codes, Preview, Outcome, optimize}` with private `opt::{chain, run}` and a crate-private
  `par` (deterministic chunked reductions), tests `tests/mma.rs` (3) and `tests/opt.rs` (15),
  a chain FD unit test, golden `tests/golden/topopt/opt.toml`, external reference outputs in
  `tests/golden/topopt/ref/` (README there), bench `benches/topopt_opt.rs`. Interfaces above
  are the landed signatures.
- **Design as built.**
  - Chain (note §6.1): variables are one per symmetry orbit of `Design` cells
    (`DesignGrid::variable_map`); element field → density filter → x̃, copied from each
    orbit's representative to its mirrors (mirrored densities bit-identical whatever the
    filter's summation order) → Heaviside (tanh form, η 0.5) → x̄; fixed cells take
    `Cell::fixed_density`. The adjoint folds mirrors onto representatives.
  - Filter over `Design` cells only (preserve/void/border neither give nor receive: zero
    padding, like top3d and top3D125's 'D'). Cone `max(0, r − dist)`, normalised per cell, up
    to r = 4 h_min (stencil ≤ 257 weights at r = 4); beyond, the PDE (Helmholtz) filter of
    Lazarov–Sigmund as a cell-centred finite-volume operator `I + Σ_a k_a L_a`,
    k_a = (r / 2√3)² / h_a², Neumann at non-design cells and the border, solved by
    Jacobi-PCG to 1e-12 (symmetric, so the adjoint is the same solve; conserves Σ x).
  - β continuation: β₀ = min(1, β_max), doubling every `beta_every` iterations or earlier
    when the change drops below `change_tol`, up to β_max; `beta_max ≤ 0` = no projection
    (the reference codes' setting).
  - OC (top3d form: exponent 0.5, move 0.2, x ∈ [0, 1]) with the Lagrange multiplier found by
    geometric bisection (relative 1e-6) on the **physical** design volume, i.e. every probe
    runs the whole chain (filter + projection), bracketed from the previous multiplier. MMA:
    one constraint V/V_t − 1, objective scaled to 10 at the first iteration, Svanberg's
    a0 = 1, a = 0, c = 1000, d = 1, move 0.2. `Optimizer::Auto` = OC for max stiffness, MMA otherwise.
  - Termination (note §6.7): `Converged` when β is at its maximum (or projection is off), the
    change has stayed below `change_tol` for 3 iterations and the volume constraint is
    ≤ 1 %; otherwise `IterationLimit`; `Infeasible` if the final constraint exceeds 5 %.
  - Mass target: `Fraction(f)` → design volume f (V_design + V_preserve) − V_preserve;
    `Absolute(m)` → m/ρ − V_preserve; ≤ 0 or above V_design is `invalid-mass-target`.
  - Gravity loads: the self-weight term 2 ρ g·u V/8 per node is in the compliance
    sensitivity (GEN-05 verifies it by FD).
  - Metrics: compliance from the final solve at `fe.final_tol`; max von Mises with the
    relaxation x̄^0.5 over Design and Preserve cells; min SF = yield / max (0 without a yield
    strength); max displacement over the nodes of cells with x̄ ≥ 0.5.
  - Determinism: every parallel reduction goes through fixed 8 192-element chunks combined in
    order, and parallel maps have `with_min_len(8192)`; CPU results are bit-identical across
    runs and pool sizes.
  - GEN-03 change (same lane, `fe/gpu/solver.rs`): the GPU smoothers' λmax estimate uses 40
    Lanczos steps instead of CMP-05's default 10. With projection (β ≥ 2, 10⁶ contrast) the
    10-step estimate falls below λmax by more than the Chebyshev interval's 1.1 margin, the
    V-cycle stops being SPD and f32 PCG broke down at iteration 21 of the 1 M bench (residual
    9e-4 after 7 iterations; also on Vulkan f64). GEN-03's tests and golden pass unchanged.
    GEN-03's bench re-run on the same machine (DX12 f32, criterion), 10 → 40 steps:
    `budget/topopt-solve-1m` 170 → **153 ms** (10 → 9 PCG iterations; GEN-03 recorded 145 ms,
    budget < 2 s: no regression), `topopt/setup-1m` 290 → 450 ms, `topopt/set-densities-1m`
    245 → 393 ms (the estimates run in `set_densities`: ≈ +15 s per 100 iterations, inside
    the 90.5 s of Done-when 5).
- **Evidence** (CPU f64 unless noted; RTX 5060 Ti DX12 = f32 for the GPU).
  1. MMA, Svanberg's problems: 1987 cantilever beam f = 1.3399565 vs 1.3399564 (SLSQP;
     published 1.340), x within 1e-4 relative of SLSQP's and within the published 4 digits;
     2007 toy problem f = 8.7702461 vs 8.7702459 in 14 iterations, x = (2.0175, 1.7800,
     1.2375). Deterministic across 1 and 3 threads (n = 5 000).
  2. top3d cantilever 60×20×4 (156 iterations, OC, no projection): compliance 2416.9074 vs
     2417.5547 (**−0.027 %**), volume 0.300000 vs 0.299998 (**+0.0005 %**). top3D125 MBB half
     beam 96×32×16 (vf 0.5, 100 iterations): 3347.1838 vs 3346.4876 (**+0.021 %**), volume
     0.500000 vs 0.500136 (top3D125 constrains the mean of the variables). CPU run 84 s.
  3. OC vs MMA (cantilever): without projection, 156 iterations, OC 2416.91 vs MMA 2360.95
     (MMA −2.3 %); run to convergence OC 2415.74 (229 it.) vs MMA 2361.47 (142 it., −2.25 %);
     with the default projection, 100 iterations, OC 1773.03 vs MMA 1722.91 (−2.8 %; 200
     iterations: −2.7 %). Both feasible (volume 0.30000) and at different local optima, MMA
     the stiffer: Done-when 3 was amended by the coordinator (row above, pending the owner's
     review) and the test checks C_MMA ≤ 1.02 C_OC and both volumes within 0.1 %, with and
     without projection.
  4. Default settings (β 1 → 16, 100 iterations): final grey **0.0059** (no projection
     0.268), β 16, volume 0.30000.
  5. `budget/topopt-1m-100it` (200×100×50 cantilever, defaults, `PrecisionPolicy::Auto` = f32,
     `MemoryHints::MemoryUsage`): **90.5 s** end to end (0.87 s per iteration, max 1.04 s),
     grey 0.0007, volume fraction 0.3000. With a CPU-heavy process running alongside: 246.7 s
     (2.4 s per iteration). Per-iteration split under that load: chain forward 0.02 s,
     `set_densities` 0.65 s (includes the 40-step smoother estimates), solve 0.22–0.27 s (7–9
     PCG iterations), element energies 0.065 s, two adjoints 0.06 s, OC 0.7 s (≈ 30 chain
     probes). One cone filter at 1 M: 5.1 ms (12 ms loaded).
  6. Symmetric 32×8×8 beam (planes x = 16 and z = 4, projection, preserve pad, void pocket,
     gravity): 6 144 mirrored pairs bit-identical; four runs (twice, 1 thread, 4 threads)
     bit-identical in x̄ and history. GPU (DX12): two runs bit-identical, mirrors
     bit-identical, compliance −4.8e-5 from the CPU after 12 iterations.
  7. FD (central, 1e-4 step on 25 variables of a mixed grid, J = compliance): cone 3.3e-10,
     cone + projection 6.7e-8, PDE 1.2e-9, PDE + projection 3.9e-9 relative; projection
     derivative 6.2e-8; chain unit test (two symmetry planes, r 1.6 and 5.5, β none/4/16)
     < 1e-5.
  Also: 16×8×4 cantilever reaches `Converged` after 70 iterations; cancel before the start and
  from inside the loop returns `Cancelled` at the next iteration.
- **Busy feedback**: `optimize` is a library call for the GEN-18 job: progress 0–3 % model
  setup, 3–97 % iterations (each solve a sub-range), the final analysis to 100 %; cancel is
  checked every iteration and inside every PCG solve; previews every `preview_every`
  iterations through the callback (x̄ as `Arc<[f32]>`). Measured at 1 M on the GPU: 0.87 s per
  iteration, setup plus final analysis ≈ 3.5 s together; `set_densities` (0.65 s under load)
  still has no `JobCtx`.
- **Deviations.**
  - No GNU Octave on the reference machine: `top3d.m` and `top3D125.m` were ported statement
    by statement to numpy/scipy (headers name the sources and their "educational purposes"
    terms). The ports are kept outside the repository (`G:/amalgam-tools/topopt-ref/`) for
    licence reasons, QUESTIONS #107; their JSON outputs and a README are committed in
    `tests/golden/topopt/ref/` (not `testdata/topopt/ref`). Port changes outside the algorithm: E_min 1e-6 (note §5.5),
    top3D125 with the MBB half-beam BCs, banded Cholesky instead of `chol` (SuperLU took
    > 10 min per solve at 163 k DOF), one extra FE solve of the final design, no plotting.
  - Done-when 3 amended (above).
  - β doubles at the period **or** on a small change (note §6.2 says whichever is later),
    which reaches β_max within 100 iterations as the budget assumes.
  - PDE filter by Jacobi-PCG, not multigrid (not timed at 1 M; the default radius uses the
    cone).
  - OC constrains the physical volume (top3d constrains x̄ too; top3D125 the mean of x).
  - `MinMass`, the limits, the overhang filter and `robust` are refused or warned by
    `validate` (`min-mass-pending`, `limit-pending`, `overhang-filter-pending`,
    `robust-pending`) until GEN-05/16/06/09; `snapshots` stays empty until GEN-08.
  - GEN-03's smoother estimate steps changed (above).
- **Leftovers.**
  - The 40-step smoother estimates add ≈ 0.15 s to every `set_densities` at 1 M. Cheaper
    options if it matters: re-estimate only after large density changes (keep the last λmax
    otherwise), or 10 steps with a larger safety factor than the Chebyshev interval's 1.1
    (that factor lives in `amg-compute`, so it would be an S15 interface change).
  - OC's host cost (≈ 30 full chain probes per iteration; 0.7 s at 1 M under load vs the
    note §12 0.2 s for filter + projection + OC): bisect on a cheaper volume model or warm
    bracket tighter; and a `set_densities` with a `JobCtx` (GEN-03 leftover).
  - Several load cases with weights, min mass, gravity FD (GEN-05).
  - QUESTIONS #107: may the two "educational purposes" ports be committed (the tests only
    read the JSON outputs)?
  - MMA at 1 M variables was not benchmarked (≈ 16 ms per update at n = 5 000 in the dev
    profile).

### 2026-12-05 - GEN-07 outcome → body (lane F)
- **Landed.** `crates/amg-topopt`: `convert` module (`ConvertOpts`, `outcome_sdf`,
  `outcome_grid`, `outcome_mesh`, `grid_cell_size`, constants), tests `tests/convert.rs` (11),
  golden `tests/golden/topopt/convert_truss.toml`, bench `benches/convert.rs`
  (`topopt/convert-1m`, `topopt/convert-1m-sdf`). `crates/amg-features`: `sim::generative::body`
  (`gen.outcome_body` v1 = `OutcomeBodyFeature`, `OutcomeBodyKind`, `payload_hash`,
  `space_bodies`, `CreateOutcomeBody` job, `OutcomeBodyPlan::apply`), `GenError::Command`, test
  `tests/sim_generative_body.rs` (4). `crates/amg-doc` (shared, additive):
  `Document::edit_feature_baked` / `BakedTransaction::edit_feature_baked` (S01 Interface
  changes, 2026-12-05) with a test in `tests/baked_feature.rs`. Interfaces above are the landed
  signatures. No new dependency.
- **Design as built** (note §8, with these choices):
  - Resample: trilinear on the cell-centred x̄ to a cubic grid of cell c = h_min/2 (one extra
    layer, x̄ = 0 outside the grid), so anisotropic voxels convert like cubic ones (test:
    within 1.5 % of the cubic-voxel conversion of the same sphere).
  - Redistance: interface distances at the cells next to the iso crossing from per-axis linear
    crossings (d = 1/√Σ 1/θ²), then fast sweeping (8 orderings, Godunov update), clamped to
    ±`BAND_CELLS`·c. Worst error against the exact distance of a sphere 0.0975 mm within
    1.5 mm of the surface (c = 0.5).
  - Smoothing: separable Gaussian, σ = smoothing · 1.5 h_min (default 0.5 → 0.75 h_min), then
    a level shift found by bisection that keeps the enclosed volume (a gradient-normalised
    smoothed-Heaviside estimate). Sphere r 6: raw 885.2 mm³, smoothing 1 876.7 mm³ after
    meshing; the remaining ≈ 1 % is IMP-04's decimation on curved surfaces (without
    decimation the meshed volumes agree within 0.5 %).
  - Preserves: with exact preserve bodies the preserve cells are left out of the grid (they
    are dilated by half a cell in GEN-02 and would bulge the faces). The design grid is grown
    by w − |d_P| within w = `BRIDGE_VOXELS`·h_min = 1.0 h_min of P so it reaches the preserve
    surface, then smooth-unioned with P (polynomial blend, radius `ConvertOpts::blend`,
    default h_min). A 1.5-voxel bridge made a wider foot (volume +3.15 %, preserve faces
    0.087 mm off with the voxel-accurate measure); 1.0 gives −0.56 % and 0.042 mm (Done-when 2).
  - Obstacles: sharp difference with each obstacle's `MeshSdf` offset by its clearance.
  - Mesh: IMP-04 `to_mesh` at c, sharp features, CPU backend when the graph holds mesh SDFs or
    fields. Decimation to c/2 (= h_min/4): IMP-04's own step without preserves; with
    preserves `outcome_mesh` runs the same MESH-07 chunked decimation itself, with a filter
    that allows only |f| ≤ `PRESERVE_DECIMATE_TOLERANCE` = 0.01 mm at the tested points within
    `PRESERVE_DECIMATE_BAND` = 0.5 c of a preserve body (coordinator decision, option B, see
    Done-when 2). Flat preserve faces still decimate fully; only the fillet edges keep more
    triangles.
  - Feature: no inputs (rerunning a study is not a recompute); the body is baked slot 0.
    The recompute cache key hashes feature data, not baked payloads, so the feature stores
    `payload` (blake3 of the mesh, graph hash of an implicit body) and a re-conversion edits it
    with the payload (`edit_feature_baked`, one undo entry).
- **Evidence** (debug-optimised test profile, machine shared with other workers):
  1. Cantilever (48×16×16, h = 1, two box preserves, one cylinder obstacle with 1 mm
     clearance, 60 SIMP iterations, grey 0.0034): 2 106 triangles (25 376 before decimation),
     0 boundary edges, 0 non-manifold edges, 0 orientation conflicts, 0 self-intersections
     (MESH-02; 3 before IMP-04's repair), one shell. Volume 2 591.8 mm³ vs 2 606.4 mm³ =
     −0.56 %. Reference: Σ x̄ V over design cells plus the exact preserve volumes. The plain
     Σ x̄ V over all cells (2 864.0 mm³, −9.50 %) counts GEN-02's preserve cells, which are
     dilated by half a cell, so it is not the volume of the design the user preserved; the
     test asserts the first and prints both.
  2. **Blend radius of a junction = bridge + blend** (`BRIDGE_VOXELS`·h_min +
     `ConvertOpts::blend`, 2 mm at the defaults): the junction fillet ends there. Preserve
     faces sampled every 0.25 mm; distance to the design material measured on the mesh of the
     design-only grid. One-sided Hausdorff of the samples farther than r from it, r = 2 mm:
     **0.042 mm** (6 103 of 9 406 samples); r = 2.5 mm 0.0058 mm, 3 mm 0.0032 mm (r = 1 mm,
     the blend alone: 0.85 mm, inside the fillet). History: with IMP-04's uniform decimation
     (tolerance h/4) the same check gave 0.106 mm at 2 mm and 0.031 mm at 3 mm, the
     undecimated mesh 0.037 mm at 2 mm: decimation let triangles span the fillet's edge and
     the flat face. Asked the coordinator (accept r + 1 voxel / decimate finer near preserves /
     fail); decision: decimate finer near preserves and assert at bridge + blend, fall back
     only if the bench passed ≈ 15 s or the mesh grew > ≈ 1.5×. Measured settings (band, point
     tolerance → cantilever triangles, error at 2 mm): (1 c, 0.01) 2 342, 0.042; (0.5 c, 0.01)
     **2 106, 0.042** (chosen); (1 c, 0.02) 1 816, 0.049; (0.5 c, 0.02) 1 674, 0.049;
     (0.25 c, 0.01) 1 858, 0.093. Cost: cantilever 1 542 → 2 106 triangles (1.37×), golden
     truss 2 328 → 3 182 (1.37×), 1 M bench 16 118 → 18 028 (1.12×), bench time unchanged
     (below).
  3. Deepest vertex inside an offset obstacle 0.0029 mm (analytic 0.0049), limit c/2 =
     0.25 mm.
  4. `topopt/convert-1m` (release, 200×100×50 synthetic truss with two box preserves and an
     obstacle): **8.75 s** [8.52–9.04] (budget 20 s; 8.81 s before the preserve-aware
     decimation); SDF part 1.85 s; one split run: SDF 2.48 s, mesh 6.88 s of which decimation
     2.86 s, 18 028 triangles (426 180 before decimation), 0 self-intersections.
  5. `tests/sim_generative_body.rs`: Create body is one undo entry ("Create body from Bracket
     outcome 1"), watertight single-shell mesh body named after the outcome, undo/redo,
     save → load keeps feature data and the baked mesh bit for bit (and a second save the same
     design); re-converting with smoothing 0 edits the same feature in one entry
     ("Re-convert …"), new payload and hash, one baked body, undo restores the old body,
     save → load keeps the new one; implicit output round-trips with the same graph hash;
     unknown outcome → `NoOutcome`, re-convert of a foreign feature → `Command`, bad options →
     `Topopt`, cancelled token → `Cancelled`.
  6. Golden `topopt/convert_truss` (48×24×24 synthetic truss): volume 3 958.76 mm³, area
     3 696.62 mm², bbox, 1 551 vertices, 3 182 triangles, Euler −40 (tolerances 1e-4 relative,
     1e-3 mm). Synthetic rather than an optimiser outcome so the golden does not move with
     GEN-04 tuning; Done-when 1–3 use the optimiser.
  Also: redistancing, smoothing volume, anisotropic voxels, determinism (bit-identical meshes),
  cancel, empty/invalid inputs, `ConvertOpts` serde.
- **Busy feedback.** Conversion runs only inside `CreateOutcomeBody` (amg-jobs, progress:
  bodies 0–0.1, SDF to 0.25, mesh to 1.0 with messages; cancel at every stage). Measured:
  small test outcome ≈ 0.3 s, cantilever 0.5–0.8 s, 1 M voxels 8.8 s. Applying the plan is a
  document edit with no geometry work (not timed separately). No UI in this WP: the Create
  body button and its progress are GEN-13.
- **Deviations.** The job takes the outcome in memory (`CreateOutcomeBody::data`) because
  GEN-18 (`load_outcome`, outcome blobs) is not done; the header (blob hash, method) still
  comes from the study record. Preserve/obstacle bodies are built here (`space_bodies`) since
  GEN-15's `build_problem` is not done; GEN-15 should reuse it.
- **Left over.** GEN-13: Create body / Re-convert UI (smoothing slider, mesh/implicit choice).
  GEN-18: switch the job to `load_outcome`. Decimation is the largest mesh cost at 1 M
  (2.9 s). The preserve-aware decimation copies IMP-04's chunked step (with its own filter);
  if S08 later lets `MeshOpts` take a collapse filter or a per-point tolerance, `outcome_mesh`
  can go back to a single `to_mesh` call.

### 2026-12-05 - GEN-06 additive overhang filter (lane F)
- **Landed** in `crates/amg-topopt`: `am` module (`src/am.rs`: `AmFilter`, `am_filter`,
  `am_filter_adjoint`, `smax`, `smin`, `smax_q`, `check_aspect`, `plane_axes`, constants;
  `src/am/gpu.rs`: `GpuAmFilter`, the f32 WGSL layer sweep), the filter in the GEN-04 chain
  (`opt/chain.rs`: projection → AM filter → x̄), `opt::codes::OVERHANG_ASPECT`, tests
  `tests/am_filter.rs` (6) and two unit tests in `src/am.rs` + one in `opt/chain.rs`, bench
  `benches/am_filter.rs`. `crates/amg-features`: test `tests/sim_generative_am.rs` (2; AM-02
  check on the GEN-07 mesh, 3MF export for Done-when 5). Interfaces above are the landed
  signatures. No new dependency.
- **Design as built** (note §7):
  - Langelaar 2017: layer sweep from the build-plate side (`+axis`: low index; `−axis`: high
    index); a `Design` cell prints `ξ = smin(x, smax(ξ_S))` over the 5-cell plus stencil of the
    layer below (out-of-grid neighbours 0), P = 40, ε = 1e-4, Q = P + ln 5/ln 0.5 ≈ 37.678; the
    first layer is plate-supported (ξ = x). Non-design cells pass through (preserve 1,
    void/obstacle 0) and support the cells above them (an overhanging preserve is the user's;
    note §7.3). The smooth maximum is evaluated scaled by the stencil maximum m,
    `m·exp(((P − Q) ln m + ln Σ(ξ/m)^P)/Q)`: no underflow (a plain ξ⁴⁰ is 0 in f32 below
    ξ ≈ 0.11) and a small exponent; integer powers are products.
  - Mirror symmetry by construction: the stencil sum is `c + (l + r) + (f + b)`, so mirroring
    across an in-plane grid plane mirrors the output bit for bit (symmetric studies keep
    bit-identical mirrors; symmetry planes across the build axis stay a `validate` error), and
    building along −X is bit for bit the mirror of +X.
  - Adjoint: reverse layer sweep, gather only (each cell of layer ℓ − 1 collects from the ≤ 5
    cells of layer ℓ whose stencil holds it), fixed order. Layers run in sequence, the cells of a
    layer in parallel (rayon, 512 cells per task). Both CPU and GPU work on a layer-major copy
    (layer, then the first in-plane axis fastest); for +Z that is the grid order and nothing is
    copied.
  - In the loop: x → density filter → x̃ → projection → x̂ → AM filter → printed → x̄ =
    min(printed, 1). The clamp is needed because smin exceeds its smaller argument by up to
    √ε/2 = 0.005 and smax overshoots near 1 (printed up to ≈ 1.004; `VoxelFe::set_densities`
    takes [0, 1]); its derivative is 0 where it clamps.
  - **`Optimizer::Auto` = MMA for additive studies** (OC stays for unrestricted max
    stiffness, so GEN-04's behaviour is unchanged). With OC the 32×4×16 cantilever's objective
    jumped ±40 % from one iteration to the next and ended at 300× the unrestricted compliance
    (grey 0.12); with MMA it ends at +5 % (grey 0.013), as in Langelaar's MMA runs.
  - Angle via voxel aspect (GEN-02 builds `h_build = h tan α`); `validate` now checks it
    (`overhang-aspect`: in-plane sizes equal and h_build/h_plane = tan α within 1e-6 relative)
    instead of warning `overhang-filter-pending` (the constant stays, no longer emitted).
    Minimum thickness → filter radius is GEN-04's `max(1.5 h_min, t_min/2)`, now tested with an
    additive method.
  - GPU: f32 on every device (WGSL has no f64 `exp`/`log`; naga and Vulkan GLSL.std.450 define
    them for f32 only). One dispatch per layer forward, two per layer for the adjoint (cells,
    then the gather into the layer below); 7 per-element buffers (≈ 28 B per element); the
    printed field of the last `apply` stays on the device for `apply_adjoint`; device work
    under GEN-03's error scopes (`fe::gpu::{guarded, gpu_err}` made `pub(crate)`). The loop
    uses the CPU filter (the GEN-04 chain lives on the host); the GPU sweep is there for a
    device-resident chain later.
- **Evidence** (debug-optimised test profile unless noted; RTX 5060 Ti, DX12 for the GPU).
  1. FD (central, step 1e-6, J = Σ a ξ², every design element of a 7×6×8 grid with
     anisotropic voxels, preserve and void cells, all six directions): worst error **2.4e-9**
     relative to the largest sensitivity; the chain with the AM filter (two symmetry planes,
     build ±Y, β none/8) < 1e-5 with mirrored printed densities bit-identical. GPU vs CPU
     (36×28×24 mixed grid, random and design-like fields, six directions): forward max |Δ|
     **8.8e-7**; adjoint relative L2 **3.4e-6** on uniform random densities (0.5e-6–1.4e-6 on
     design-like fields), worst element **6.4e-6** of the largest. f32 rounding of the smooth
     maximum (≈ 1e-7 relative) is amplified up to 1/√ε = 100× by ∂smin/∂x near x = smax, so the
     original 1e-6 is out of reach in f32; the coordinator amended Done-when 1's GPU part
     (forward 1e-6, adjoint 1e-5; pending the owner, QUESTIONS #110). Options declined: an f64
     GPU path with software exp/log (Vulkan only; the default DX12 adapter has no
     `SHADER_F64`).
  2. Cantilever 48 × 12 × 24 mm, h = 1 mm in the build plane, wall pad (clamped, x 0.2–3.3,
     almost full height) and tip pad at the bottom of the free end (loaded −Z), 25 % mass, 80
     iterations, CPU; converted with the GEN-07 defaults; AM-02 `classify_faces` at the same α
     along +Z, contact layer = the first voxel layer (h_z), preserve faces within 0.25 mm of a
     box. Voxel level (solid design cells without a solid or preserve cell in the plus stencil
     below): **0.00 %** at 45° and 55° (unrestricted 6.25 %). Mesh, outside preserve faces,
     their 2 mm junction zone and the contact layer (MMA, as landed): **45°: 3.19 %** of the
     downward area (24.4 of 765.0 mm²; 6.61 % with the junction zones), compliance 8.857
     (−5.6 % against the unrestricted run's 9.382, which uses OC); **55°: 10.04 %** (82.2 of
     818.2 mm²; 12.82 % with junctions), compliance 9.504 (+1.3 %). Unrestricted: 30.67 % at 45°,
     47.31 % at 55° (31.71 % / 47.42 % with junctions). Largest connected overhang patch
     (horizontal extent): additive 9.1 mm (45°) / 11.9 mm (55°), unrestricted 28.8 / 33.2 mm;
     recorded, not asserted (the coordinator asked for a cap only if clearly below ≈ 3 mm; the
     patches follow long α-steep undersides whose faces flip either side of α). Before the
     MMA switch (OC): 8.30 % / 11.17 % without junction exclusion, 5.38 % / 9.81 % with it,
     compliance +9.9 % / +24.1 %. Where the remaining overhang is: the apex of every ∧-shaped
     gap between two α-steep undersides, and 2-cell notches the plus stencil allows (each
     ceiling cell supported diagonally), are rounded by GEN-07's smoothing into short flat
     ceilings (ψ ≈ 20–30°); faces at exactly α flip by ≈ 1°; GEN-07's bridge/blend under
     preserves (excluded with the junction zone). The original ≤ 2 % is not reachable without
     changing the conversion: the coordinator amended Done-when 2 (row above; pending the
     owner, QUESTIONS #110) and filed GEN-21 (additive-aware conversion).
  3. Filter level: −X on x equals the mirror of +X on the mirrored x bit for bit, forward and
     adjoint, on the CPU and on the GPU. Whole optimisation (24×6×12 bridge, both ends clamped,
     mid-span line load, 40 iterations, MMA): mirrored densities max |Δx̄| **4.7e-10**,
     compliance equal to 4.7e-15 relative (the FE sums are not mirror-symmetric, hence not
     bit-identical); the unmirrored designs differ (max |Δx̄| 1.0).
  4. `topopt/am-filter-1m` (release, criterion, 100³ design cells, +Z, forward + adjoint, CPU
     f64, the loop's backend): **28.3 ms** [28.2–28.4] (budget 100 ms); along −X (layer-major
     copies) 39.4 ms; GPU f32 sweep including upload and readbacks (`topopt/am-filter-1m-gpu`,
     DX12) 23.8 ms.
  5. Pending the owner: `G:/amalgam-tools/gen06-owner-check/` holds
     `gen06-cantilever-45deg.3mf` (the 45° outcome of item 2), the unrestricted outcome for
     contrast, and a README with the OrcaSlicer steps (45° support threshold, no support
     expected outside the preserve pads). Re-export: run `sim_generative_am` with
     `AMG_GEN06_OWNER_CHECK_DIR` set.
  Also: smooth min/max values (no underflow, ξ₀ fixed point), unsupported material removed and
  α-steep walls kept on ±Z, fixed cells pass through and support, `validate` aspect checks,
  wrong lengths are `Invalid`, the GPU adjoint before a forward pass is `Invalid`. Existing
  amg-topopt tests and goldens pass; one existing assertion changed (`tests/opt.rs`
  `validate_names_each_problem` expected the now-retired `overhang-filter-pending` warning; it
  now expects `overhang-aspect` for 70° on cubic voxels and no pending warning).
- **Busy feedback.** No UI in this WP. The filter runs inside `optimize` (a job: progress and
  cancel per iteration as in GEN-04); one forward + adjoint is 28 ms at 1 M voxels (two adjoint
  passes and one forward per iteration with MMA ≈ +60 ms per iteration at 1 M; OC probes would
  have cost ≈ 30 forwards). The GPU sweep takes a `JobCtx` (cancel while waiting).
- **Deviations.** Done-when 1 (GPU part) and 2 amended by the coordinator (above; pending the
  owner, QUESTIONS #110). `am_filter`/`am_filter_adjoint` are f64 and return `Result` (the
  chain is f64; provisional signatures were f32 without errors). `Optimizer::Auto` now picks
  MMA for additive studies. The loop uses the CPU filter; the GPU sweep is standalone.
- **Leftovers.** GEN-21 (additive-aware conversion, new). Done-when 5 (owner's OrcaSlicer
  check). A device-resident chain (filter + projection + AM on the GPU) would let the GPU sweep
  replace the host pass; not needed for the budget. The density filter itself does not see the
  build direction (Langelaar's setting); thin overhanging "grey" chains decay only slowly
  (smax of values above ξ₀ sustains them), which the projection before the filter keeps rare.

### 2026-12-05 - GEN-21 additive-aware outcome conversion (lane F)
- **Landed** in `crates/amg-topopt` (`src/convert.rs`): `OverhangLimit`, `ConvertOpts::overhang`
  (serde default, not written when `None`) and `ConvertOpts::for_method`, the support carve
  (step 3b), `CarveReport` with the volume guard, `outcome_sdf_with_report` /
  `outcome_grid_with_report`, overhang-aware decimation in `outcome_mesh`, constants
  `OVERHANG_MARGIN_DEG`, `OVERHANG_CARVE_DEPTH`, `OVERHANG_MESH_MARGIN_DEG`,
  `CARVE_REVERT_FRACTION`, `CARVE_WARN_FRACTION`; tests `tests/convert.rs` (`gen21_*`, 7);
  bench `topopt/convert-1m-additive`. `crates/amg-features`: `CreateOutcomeBody` converts with
  `opts.for_method(method)` and stores those options; `OutcomeBodyPlan::carve`; tests in
  `tests/sim_generative_am.rs` (`gen21_*`, 2). No new dependency.
- **Design as built.**
  - *Support carve* (after step 3, the volume-preserving Gaussian; only with
    `ConvertOpts::overhang`): a layer sweep of the sampled distance φ from the build plate, the
    continuous form of GEN-06's filter. Layers up to the top of the outcome's first voxel layer
    stay (plate-supported). Every later layer becomes `ψ = min(max(φ, S), φ + depth)`, where
    `S` is the layer below, `min(ψ, support)`, dilated in the build plane by
    `r = c / tan(α + 3°)` (first-order Godunov upwind steps of at most c/2, monotone): material
    stays only where material of the layer below lies within r, i.e. where the underside is at
    least α + 3° steep. `depth` = 2 h_min caps the cut, so a member that smoothing thinned does
    not take everything above it along. With exact preserves the preserve cells are not in
    the density field, so `support` is the trilinear preserve-cell field
    `(iso − ρ_P)·h_min`: material on a preserve stays. Then redistance (interface distances +
    fast sweeping) as in step 2. Build axis ±X/±Y/±Z by index mapping (−axis sweeps from the
    high end); +X and −Z agree with +Z on the rotated/mirrored block to 1e-15 mm.
  - *Why a margin*: the filter makes undersides at exactly α; meshed, their faces scatter about
    1° either side, and AM-02's strict test counts the flatter half. Margin 0 left 5.9/5.2/3.7 %
    at 55°; 3° is the smallest margin that brought 45° under 2 % at every mass.
  - *Overhang-aware decimation*: with `overhang` the decimation runs in `outcome_mesh`'s
    MESH-07 pass (as with preserves) and the collapse filter refuses any collapse whose ring
    leaves a face flatter than α + 0.5° outside the plate layer (2 conversion cells above the
    lowest point). Without it, IMP-04's decimation merged the carved ridges' faces back into
    flat ones.
  - *Self-intersections*: the carved ridges are sharp creases; on the 45° / 25 % outcome
    IMP-04's repair left 3 crossing sliver pairs (of 154 raw) where the plain conversion has
    none. Unprotecting them in the decimation did not help (their chunk is reverted), so after
    the decimation an additive mesh with crossings gets MESH-21's local refill
    (`remove_self_intersections_with`, default options), kept only if it has fewer pairs and
    stays watertight and outward. All six cantilever meshes end with 0 (the plain GEN-07
    conversion of 55° / 22 % keeps 3, as before GEN-21; recorded, not this WP's).
  - *Volume guard* (coordinator, 2026-12-05): the carve's removed volume is measured on the
    sampled field (`Samples::volume`, before vs after carve + redistance). Above 10 % of the
    design material the plain field is kept (bit for bit) and `CarveReport::reverted` is set;
    above 5 % the carve stays and `CarveReport::warning` names the loss. 10 % is the
    coordinator's: the 45° cases lose 2.4–5.4 % and stay carved, 55° at 22/25 % loses 31.8 /
    11.7 % and is undone. `CreateOutcomeBody` returns the report in `OutcomeBodyPlan::carve`
    for GEN-13 to show.
  - Without `overhang` nothing of this runs: the golden truss mesh hashes to `0b014426e130840c`
    before and after (FNV-1a over position bits and indices; pinned in
    `gen21_non_additive_conversion_is_bit_identical` on Windows x86-64), and GEN-07's tests and
    golden pass unchanged.
  - Tried and dropped (numbers at 55°, masses 22/25/28 %): a sharpening pass that moved mesh
    vertices toward α-steep normals (folded faces, then self-intersections; removed); a
    conversion cell of 0.25 mm (same shares, 4× the time); no redistance after the carve
    (ridges blunter); a thickness-aware depth cap (κ = 0.5: 12.8/7.6/2.7 %); σ along the build
    axis scaled by h_z/h (2.12/2.08/2.87 % at −28.5/−9.2/−4.7 % volume); designing at 58° and
    checking at 55° (plain 10.8/10.3/6.2 %, carved 1.9/3.4/4.0 % at −41/−17/−8 %).
- **Evidence** (debug-optimised test profile; the GEN-06 cantilever: 48 × 12 × 24 mm, h = 1 mm
  in the build plane, h_z = h tan α, wall and tip box preserves, max stiffness, 80 iterations,
  MMA; AM-02 `classify_faces` at α along +Z, outside preserve faces (0.25 mm), their 2 mm
  junction zone and the contact layer (h_z); widest patch = minor in-plane extent of a
  connected overhang patch, from the principal axes of its corner points; design volume = mesh
  volume − exact preserve boxes, against the study's target `m·(design + preserve cells) −
  preserve cells`).
  1. Done-when 1 (amended): share / widest patch / longest patch / design volume vs target
     (plain GEN-07 conversion in brackets: share, volume):

     | α | 22 % mass | 25 % mass | 28 % mass |
     |---|---|---|---|
     | 45° | **1.71 %** / 1.33 / 4.3 mm / −6.6 % [7.89 %, −1.6 %] | **0.61 %** / 0.98 / 3.8 mm / −3.9 % [3.19 %, −0.4 %] | **0.36 %** / 1.01 / 3.4 mm / −2.7 % [2.39 %, 0.0 %] |
     | 55° | 10.44 % / 3.30 / 8.1 mm / −5.1 % (*undone*, carve −31.8 %) | 9.62 % / 5.45 / 11.4 mm / −1.9 % (*undone*, −11.7 %) | 3.04 % / 2.09 / 7.6 mm / −6.8 % [10.77 %, −0.4 %] |

     Carve removal on the sampled field: 45° 5.35 / 3.53 / 2.41 %, 55° 31.8 / 11.7 / 6.1 %. With
     the carve kept at 55° (before the guard): 2.57 / 1.94 / 3.04 % at −35.5 / −13.5 / −6.8 %
     design volume, widest patch 2.24 / 2.45 / 2.09 mm; the 25 % value was knife-edge (1.94 %),
     the other masses miss 2 %. Unrestricted: 30.67 % (45°) / 47.39 % (55°). Mesh volume at 25 %:
     45° 3118.5 → 3032.9 mm³ (−2.7 %), 55° 3164.8 → 2873.0 mm³ (−9.2 %) with the carve kept.
     The original "largest patch ≤ 3 mm across" is not reachable with this conversion: every
     horizontal gable ridge (and hip, at atan(tan α/√2)) is rounded at cell scale, leaving a
     strip of faces flatter than α along the whole ridge (3.4–4.3 mm long at 45°, 3.9–7.6 mm at
     55°), so the coordinator moved the cap to the width (0.98–1.33 mm at 45°).
     Why 55° fails: the optimum has one-voxel plates at exactly α supported through in-plane
     neighbours; with 1.43 mm layers and σ = 0.75 mm they become wavy staircases after
     smoothing, and the carve's cut accumulates along each plate until it is eaten (GEN-22).
     Mass target at 55° / 22 %: the converted design would miss the study's target by −35.5 %
     with the carve, −5.1 % with the guard's plain conversion.
     All additive meshes: 0 self-intersections (asserted). Conversion time on the cantilever:
     plain 0.3–0.8 s, additive 0.4–1.2 s (incl. the refill on 55° / 22 %).
  2. Done-when 2: non-additive conversion bit-identical (hash above); `for_method` of an
     unrestricted study equals the default options; GEN-07's tests and golden pass unchanged;
     `CreateOutcomeBody` tests (`sim_generative_body`, an additive −X study) pass unchanged.
  3. Done-when 3 (release, criterion, 10 samples): `topopt/convert-1m` **8.78 s**
     [8.64–8.94] (budget 20 s; unchanged code path), `convert-1m-sdf` 2.17 s;
     `topopt/convert-1m-additive` (+Z 45° on the same truss) **11.77 s** [10.79–12.76]: SDF
     3.9 s (carve + second redistance + the guard's copy), decimation 1.7 s. The truss is not
     designed for +Z, so its carve would remove 40.7 % and is undone: the worst case, where the
     plain field's round undersides refuse most collapses (104 688 triangles against 18 028
     plain; on the 25 % cantilevers 2452 vs 1564 triangles at 45°, 3746 vs 1882 at 55°).
  Also: a 2-cell notch's flat ceiling becomes a pointed roof (ceiling slope next to the middle
  28° → 42°, AM-02 overhang at 45° 22.6 → 5.3 mm²); a slab on a preserve keeps its support; a
  thin T loses 48.8 % to the carve and the guard returns the plain field bit for bit; serde of
  pre-GEN-21 options; `validate` refuses 70°; determinism and cancel.
- **Busy feedback.** No UI in this WP. The carve runs inside `outcome_sdf` (the
  `CreateOutcomeBody` job) with its own progress phase ("keeping overhangs printable",
  0.80–0.84 of the SDF part) and cancel checkpoints every 8 layers; measured: the cantilever's
  SDF step 0.1 → 0.2 s, total conversion 0.3 → 0.45 s; at 1 M voxels 8.8 → 11.8 s (item 3),
  inside the job's progress (no new blocking call).
- **Deviations.** Done-when 1 amended by the coordinator (above; pending the owner, QUESTIONS
  #111): 45° asserted over three masses, patch cap on the width, 55° recorded; volume guard
  added. Done-when 1 does not change GEN-06's own test (`done_when_2_*`, plain conversion);
  its owner-check export is now named `-old`.
- **Leftovers.** GEN-22 (α > 45°, new). The owner's OrcaSlicer check (GEN-06 Done-when 5)
  should use the refreshed `gen06-cantilever-45deg.3mf` (`G:/amalgam-tools/gen06-owner-check/`,
  old files kept with `-old`). GEN-13 shows `OutcomeBodyPlan::carve`'s warning.

### 2026-12-05 - GEN-22 additive conversion at α > 45° (layered voxels, lane F)
- **Landed** in `crates/amg-topopt` only: `src/convert.rs` (`ConvertOpts::layered`, layered
  defaults in `cell_for` / `sigma_for`, constants `LAYERED_ASPECT_TOLERANCE`,
  `LAYERED_CELL_FRACTIONS`, `LAYERED_MAX_SAMPLES`, `LAYERED_SMOOTHING_SCALE`, gradient
  interface distances, the exact carve dilation), new private modules `src/convert/shear.rs`
  (layer-sheared resampling) and `src/convert/layer.rs` (in-plane redistance); unit tests in
  both modules (6), `tests/convert.rs` `gen22_*` (5); bench variants
  `topopt/convert-1m-additive-55` and `topopt/convert-200k-additive-55`. `crates/amg-features`
  test only: `tests/sim_generative_am.rs` `gen22_done_when_1_*` replaces GEN-21's 55° record.
  No new dependency.
- **Why 55° failed under GEN-21** (measured on the cached outcomes and on a synthetic 55°
  staircase): GEN-06's plus-stencil filter makes α-steep members as one- and two-cell
  staircases shifting one cell per 1.43 mm layer. (a) Trilinear resampling between layer
  centres pinches one-cell chains to almost nothing at each layer boundary and makes two-cell
  bands wavy (local slope 35°–71°), so the carve cuts them. (b) On a member at exactly α the
  carve has zero slack: every per-layer shortfall is kept by all the layers above. Two
  shortfalls were found: the per-axis interface distance `1/√Σ1/θ²` overestimates by up to
  `1/sin ψ` where an axis crossing lies beyond the neighbour (the plain zero set fluctuates),
  and the first-order upwind dilation falls ≈ 5 % short of `r` on curved contours. On the
  synthetic band the carve's lag grew by 0.034 mm per mm of height.
- **Design as built** (only for *layered* outcomes: `overhang` set and the build-axis voxel size
  ≠ the finest in-plane size by more than 1e-6 relative; 45° / cubic additive and non-additive
  outcomes run GEN-21's code, bit for bit):
  - *Sheared resampling* (`shear::ShearLayers`): between the centres of layers k and k + 1
    (fraction t) the density is the largest of, per plus-stencil shift s, the bilinear pair
    weights `min(ρ_k(A), ρ_{k+1}(A + s))` evaluated at `p − t·s` (each connected pair's
    footprint swept straight from A to A + s), and of the caps `(1 − t)·up_k`, `t·down_{k+1}`
    (cells without a partner, so tops and bottoms end on the cell face). A staircase becomes a
    straight α-band of its cells' thickness, a chain stays a rod (centre value 1 where
    trilinear gives 0.25), posts one cell apart are not bridged. With exact preserves the
    preserve cells are *anchors*: a design cell pairs with them, two anchors do not.
  - *Gradient interface distances*: `|φ| / |∇φ|` (the component across a straddle from the
    straddling pair, otherwise central / one-sided), bounded by the nearest axis crossing:
    exact for any linear field. Used in step 2 and after the carve.
  - *Exact carve dilation* (`layer::layer_signed_distance`): the layer below is redistanced in
    its plane (gradient interface distances + 2D fast sweeping, capped at depth + r + 2c) and r
    subtracted. Measured on the band: the dilation advances exactly r = 0.3501 mm per layer
    (upwind: ≈ 0.33), and at margin 0 the lag stays bounded (0.05–0.07 mm) instead of growing.
  - *Finer cell, less smoothing*: the carve leaves concave creases (gable ridges, hips) that the
    sampled distance rounds over about one cell, flat strips that at 55° are most of what is
    left; the default cell is h_min/4, else h_min/3, else h_min/2, the finest whose sample grid
    stays within 24 M samples; σ = ⅓ of the default (0.25 h_min at smoothing 0.5), since
    0.75 h_min erodes one-voxel members until the carve takes them. The margin stays 3°.
- **Measured alternatives** (55°, 22 / 25 / 28 %: share, design volume vs target, carve
  removal; GEN-21's tried list not repeated): shear alone at c = h/2, σ ×1: 3.21 / 3.45 / 1.97 %,
  carve 29.9 / 8.9 / 3.9 % (22 % reverted); + σ ×⅓: 2.80 / 3.18 / 2.21 %, −18.4 / −5.9 / −1.2 %;
  + exact dilation, c = h/2, σ ×⅓, margin 1° / 2° / 3°: 4.89 / 4.28 / 3.62 %, 4.33 / 3.54 /
  2.34 %, 3.99 / 2.87 / 1.98 % (carve 1–8 %, volume −10 … +0.5 %); c = h/3, margin 3°: 2.51 /
  2.15 / 1.51 %; c = h/4, margin 2°: 1.91 / 1.49 / 1.29 % (widest 4.1 mm at 22 %); σ = 0: worse
  (6.06 / 3.14 / 3.01 % at h/2); a tighter inner decimation tolerance: no change; smoothing to the
  outcome's Σ x̄ V instead of the resampled volume: 22 % went from +1.5 to +4.7 %; dropped.
  Margins below 1° scatter faces 1–3° under α. The remaining flats are the ridge strips (cell
  scale) and short hips at junctions.
- **Evidence** (debug-optimised test profile; the GEN-06/GEN-21 cantilever and measure:
  AM-02 `classify_faces` at α along +Z outside preserve faces, their 2 mm junction zone and the
  contact layer; widest patch = minor in-plane extent; design volume = mesh − exact boxes
  against `m·(design + preserve cells) − preserve cells`).
  1. Done-when 1 (`gen22_done_when_1_additive_55_deg_keeps_its_thin_plates_printable`):

     | 55° | share (plain) | widest / longest patch | design volume vs target | carve |
     |---|---|---|---|---|
     | 22 % | **1.51 %** (10.98 %) | **1.55** / 3.5 mm | **+1.5 %** (2123.3 vs 2091.2 mm³) | 3.43 %, kept |
     | 25 % | **1.24 %** (10.04 %) | **2.31** / 5.6 mm | **+3.2 %** (2591.0 vs 2510.7) | 2.57 %, kept |
     | 28 % | **1.07 %** (10.77 %) | **1.83** / 5.6 mm | **+4.0 %** (3046.9 vs 2930.2) | 1.61 %, kept |

     All three additive meshes have 0 self-intersections (the plain conversion of 22 % keeps
     its 3, as recorded under GEN-21). Conversion time: additive 1.5–1.7 s (GEN-21: 0.4–1.2 s;
     plain 0.3–0.6 s). Owner-check file `G:/amalgam-tools/gen06-owner-check/gen06-cantilever-55deg.3mf`
     (25 %; README updated, optional 55° slicer step).
  2. Done-when 2: `gen22_cubic_additive_conversion_is_bit_identical` pins the 45° additive
     meshes of the golden truss (`336b6bb11f0f3385`) and the notch block (`c0020e2eca1d00ea`),
     both computed with the GEN-21 code (commit 361fecb, a detached worktree) and equal after;
     the non-additive hash `0b014426e130840c` (`gen21_non_additive_conversion_is_bit_identical`),
     GEN-07's tests and golden, and all `gen21_*` tests pass unchanged; GEN-21's 45° Done-when 1
     test passes with the same numbers (1.71 / 0.61 / 0.36 %).
  3. Done-when 3 (release, criterion, 10 samples, budget 20 s): `topopt/convert-1m-additive`
     (+Z 45°, unchanged path) **9.82 s** [9.75–9.90]; `topopt/convert-1m` 8.73 s
     [8.67–8.80], `convert-1m-sdf` 2.06 s. New: `topopt/convert-1m-additive-55` (the truss
     on 200×100×50 layered 55° voxels; cell h/2 by `LAYERED_MAX_SAMPLES`) **13.13 s**
     [12.96–13.24] (SDF 5.6 s, decimation 2.2 s); `topopt/convert-200k-additive-55`
     (100×50×40 voxels, cell h/4, ≈ 18 M samples: the most expensive layered default)
     **14.58 s** [13.98–15.09] (SDF 8.5 s, decimation 2.7 s). The truss is not designed for +Z,
     so both 55° carves are undone (30.6 / 38.1 %), the worst case as in GEN-21.
  Also: a one-voxel 55° chain stays a rod (−0.23 mm at every layer boundary vs −0.036 mm
  trilinear); a three-voxel 55° staircase converts with no underside face flatter than α
  (plain GEN-07: 8.96 of 31.2 mm²), carve 6.4 % kept, volume within 3 % of the plain
  conversion; the layered gate per build axis, cell and σ defaults; determinism and cancel;
  in-plane redistance exact for straight contours, ≤ 0.03 mm (0.11 c) on a circle.
- **Busy feedback.** No UI in this WP; the conversion stays inside the `CreateOutcomeBody` job
  with its phases ("resampling the density", "redistancing", "smoothing", "keeping overhangs
  printable") and cancel checkpoints (the carve every 8 layers). Measured: 55° cantilever
  conversion 0.4–1.2 → 1.5–1.7 s; 1 M layered voxels 13.1 s, the h/4 worst case 14.6 s (item 3).
- **Deviations.** None from Done-when. GEN-21's 55° test (which asserted the guard undoing 22 %)
  is replaced by the GEN-22 test; the guard's undo side stays covered by
  `gen21_guard_undoes_a_carve_that_removes_too_much` (cubic voxels).
- **Leftovers.** Layered outcomes above ≈ 300 k voxels at 55° fall back to h/3 or h/2 cells
  (`LAYERED_MAX_SAMPLES`), where the shares were 2.5 / 2.2 / 1.5 % (h/3) and 4.0 / 2.9 / 2.0 %
  (h/2) on the cantilever; a sample budget by surface instead of bounding box (sparse bricks)
  would lift that. The 2D layer sweeps run sequentially per layer. The owner's slicer check of
  the 55° file is optional (README step 8).

## Interface changes
Requests this spec makes of other specs are listed under Interfaces → "Needed from other specs"
and as short notes in S08, S13, S15 and S16.
### 2026-12-04: GEN-01 (lane F; additive)
- `amg-topopt` (lane F) gained serialized data types and `TopoptError` (see the GEN-01 log);
  new dependencies `serde`, `thiserror` (existing workspace dependencies, generic THIRD_PARTY
  rows; no layering change).
- `amg-features` (shared crate, lane F module `sim` only): `pub mod generative` in
  `sim/mod.rs` (it reuses the private `sim` helpers `body_label`, `hash_u64`, `hash_bytes`);
  dev-dependency `zip` (existing workspace dependency, already used by `amg-doc`; the GEN-01
  test reads `design.json` out of saved containers). No other lane's code and no shared API
  (`amg-core`, `amg-doc`, `amg-jobs`, `amg-fem`) touched.
### 2026-12-04: GEN-02 (lane F; additive)
- `amg-topopt` (lane F) only: new `grid` items listed under Interfaces; new dependency `rayon`
  (workspace; THIRD_PARTY row updated), dev-dependencies `amg-mesh` (`corpus`) and `criterion`.
  No shared crate (`amg-core`, `amg-jobs`, `amg-doc`, `amg-mesh`, `amg-implicit`, `amg-fem`)
  changed.
### 2026-12-04: GEN-14 (lane F; additive)
- `amg-topopt` (lane F): new `bc` module and `fe` items listed under Interfaces;
  dev-dependencies `amg-testkit` and `toml` (workspace; THIRD_PARTY `toml` row updated). No
  new third-party dependency.
- `amg-compute` (S15, same lane; recorded under S15 Interface changes):
  `iter::chebyshev_coefficients` made public and CPU-side (moved out of the GPU-only module,
  unchanged), so the CPU voxel smoother shares CMP-05's coefficients. No other shared crate
  touched.
### 2026-12-04: GEN-03 (lane F; additive)
- `amg-topopt` (lane F): `fe::VoxelFe::{with_precision, precision}`, `Backend::Gpu` live, new
  modules `fe::model` and `fe::gpu` (private), bench `topopt_solve`; `fe::estimate_bytes`
  constants recalibrated (see the GEN-03 log). No new dependency.
- `amg-compute` (S15, same lane; recorded under S15 Interface changes):
  `GmgOpts::keep_estimate_buffers`, `Gmg::release_bindings`, a 3-vector Chebyshev λmax
  estimate (results unchanged).
- `amg-jobs` (S00, lane E; recorded under S00 Interface changes, flagged):
  `GpuConfig::memory_hints` (default `Performance`, unchanged behaviour), and a request that
  the study's compute device use `MemoryUsage`.
### 2026-12-05: GEN-04 (lane F; additive)
- `amg-topopt` (lane F) only: new `mma` module and `opt` items listed under Interfaces
  (`opt::{filter, codes, Problem, Preview, Outcome, optimize}`), private `opt::{chain, run}`
  and `par`, bench `topopt_opt`, dev-dependency `serde_json` (existing workspace dependency;
  reads the reference JSON). GEN-03's GPU smoother λmax estimate now takes 40 Lanczos steps
  (`fe/gpu/solver.rs`, a `GmgOpts::smoother` setting; no `amg-compute` change). No shared
  crate (`amg-core`, `amg-jobs`, `amg-compute`, `amg-fem`) changed.
### 2026-12-05: GEN-07 (lane F; additive)
- `amg-topopt` (lane F) only: new `convert` module (Interfaces), bench `convert`. No new
  dependency. Uses existing public `amg-mesh` (MESH-07 `decimate_chunked`, `CollapseFilter`)
  and `amg_implicit::meshing::{DECIMATE_POINT_FRACTION, DECIMATE_CHUNK_CELLS}`; no S08 or
  MESH change.
- `amg-features` (shared crate, lane F module `sim::generative` only): `body` module
  (`gen.outcome_body` v1 feature, `CreateOutcomeBody` job, `OutcomeBodyPlan`, `space_bodies`,
  `payload_hash`) and the additive `GenError::Command` variant.
- `amg-doc` (shared, **flagged**): additive `Document::edit_feature_baked` and
  `BakedTransaction::edit_feature_baked` to replace a feature's baked payload together with an
  `EditFeature` in one undo entry; recorded in S01 Interface changes (2026-12-05). No format,
  key or event change.
### 2026-12-05: GEN-06 (lane F; additive)
- `amg-topopt` (lane F) only: new `am` module (Interfaces), `opt::codes::OVERHANG_ASPECT`,
  the AM filter in the private chain, `Optimizer::Auto` = MMA for additive studies,
  `fe::gpu` made `pub(crate)` with `guarded`/`gpu_err` `pub(crate)` (crate-internal), bench
  `am_filter`. No new dependency. No shared crate (`amg-core`, `amg-jobs`, `amg-compute`,
  `amg-am`) changed.
- `amg-features` (shared crate, lane F test only): `tests/sim_generative_am.rs` uses the public
  `amg_am::overhang::classify_faces` (AM-02) and `amg_io::export` (3MF); no source change.
### 2026-12-05: GEN-21 (lane F; additive)
- `amg-topopt` (lane F) only (uses the public `amg_mesh::remove_self_intersections_with`,
  MESH-21; no S07 change): `convert` items listed under Interfaces (`OverhangLimit`,
  `CarveReport`, `ConvertOpts::{overhang, for_method}`, `outcome_sdf_with_report`,
  `outcome_grid_with_report`, constants); `ConvertOpts` gained a field (serde default, not
  written when `None`: stored `gen.outcome_body` options read and write unchanged; struct
  literals outside the crate need `overhang`). Bench `topopt/convert-1m-additive`. No new
  dependency.
- `amg-features` (shared crate, lane F module `sim::generative` only): `CreateOutcomeBody`
  converts with `opts.for_method(method)` (additive studies get the carve; the feature stores
  the effective options), additive field `OutcomeBodyPlan::carve`. Test-only:
  `tests/sim_generative_am.rs` gained the GEN-21 tests and renamed GEN-06's owner-check export
  to `-old`. No other lane's code and no shared API touched.
### 2026-12-05: GEN-22 (lane F; additive)
- `amg-topopt` (lane F) only: `convert` items listed under Interfaces
  (`ConvertOpts::layered`, `LAYERED_*` constants; `cell_for` / `sigma_for` return layered
  defaults for layered outcomes), private modules `convert::{shear, layer}`, bench variants. No
  behaviour change for non-additive or cubic-voxel additive outcomes (hashes pinned). No new
  dependency.
- `amg-features` (shared crate, lane F test only): `tests/sim_generative_am.rs` gained the
  GEN-22 test (replacing GEN-21's 55° record). No source change, no other lane's code or shared
  API touched.
