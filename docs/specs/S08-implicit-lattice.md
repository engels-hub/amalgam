# S08 — Implicit (SDF) modeling & volumetric lattices

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P1 (lattice is a key AM differentiator); IMP-03 is P0 (S07 robust shell and wrap) |
| **Crates** | `amg-implicit`, `amg-features::implicit`, `amg-ui::implicit` (owned by lane C, QUESTIONS #61) |
| **Lane** | C |
| **Depends on** | S00 (FND-03 core types, FND-04 jobs, FND-09 `Gpu`), S07 (MESH-02/03/07/16/17/19: mesh types, `MeshSpatial`, `ScalarField`, checks), S15 (CMP-02 brick grids), S01 (DOC-05 features), S10 (RND-03 `ExternalLayer`), S11 (UI-05, UI-20), S02 (BREP-08 tessellation, for solid inputs), S13 (FEM-06, for IMP-07 only) |
| **Parity** | `03-fusion-parity.md` §Volumetric / implicit: volumetric lattice, variable shells / smooth booleans / offsets, automated modeling |

## Summary
nTop-style implicit modeling: bodies defined as signed distance fields built from an
expression graph (primitives, mesh/B-rep SDFs, booleans, smooth blends, offsets, shells,
lattices, field-driven variation), evaluated on the GPU, rendered directly (ray marching
preview) and meshed robustly for export. Also the backbone for robust shelling, "wrap" repair
and generative-design outputs.

The design note [`docs/notes/implicit-modeling.md`](../notes/implicit-modeling.md) has the
prior art, the formulas and the reasoning behind each decision below.

## Scope
**In:**
- `SdfGraph` (evaluated state), its CPU f64 evaluator, interval evaluator, binary encoding and
  hash.
- GPU sampling into a sparse brick grid with interval pruning.
- Mesh SDF, sampled-grid nodes, fields and ramps.
- Dual contouring mesher with a guaranteed-manifold fallback.
- TPMS, periodic strut, stochastic and (later) conformal lattices, with skin, open faces and
  solid regions; explicit beam graphs for 3MF beam lattices.
- Viewport ray-march preview through the S10 `ExternalLayer`.
- Timeline features in `amg-features::implicit` and the Lattice dialog / implicit display in
  `amg-ui::implicit`.

**Out:**
- MESH-17 marching tetrahedra and the S07 robust shell / wrap features (S07; they use IMP-03).
- 3MF beam-lattice reading and writing (S12 IO-18; it converts `BeamGraph`).
- Generative-design density → SDF (S14 GEN-07 composes IMP-04 and IMP-12).
- FEA result computation (S13). S08 consumes a resampled grid.
- A node-graph editor UI. Features build graphs; scripts (S18) can build any graph.

## Design
Summary of the design note; section numbers refer to it.

- **Authored vs evaluated (§1).** Timeline features are serde structs with `Expr` fields. In
  `compute()` they build an `SdfGraph`, which lives in `BodyGeom::Implicit(Arc<SdfGraph>)`
  (ADR-014). A graph holds evaluated f64 values only. Heavy payloads (`MeshSdf`, grids, beam
  graphs) are `Arc`-shared. The hash covers the canonical encoding and payload content hashes.
- **Own evaluator (§2).** fidget (MPL-2.0) is f32, closed-form only and 0.x. It cannot host mesh
  SDFs or sampled fields, and has no GPU path. It becomes a dev-dependency test oracle and
  benchmark behind `fidget-bench`.
- **Graph (§3).** An arena DAG of nodes: primitives (exact SDFs), rigid + uniform-scale transforms,
  booleans and smooth booleans, offset, shell, lattices, mesh SDF, sampled grid, fields. Each
  finished graph has finite bounds and a Lipschitz bound `L`. Lowered once to a register tape
  with "fat" ops; parameter values are in a separate buffer.
- **Evaluation (§4).** 64³ tiles → interval pruning → 8³ bricks → interval pruning → corner
  samples, stored as f16 `d / cell_size` in a CMP-02 brick grid. GPU: one WGSL interpreter
  shader, so no shader compile per graph. CPU fallback: same steps, f64, rayon.
- **Mesh SDF (§5).** Closest point within a band plus fast winding number sign (MESH-03).
  Clamped to `±band` outside, so it stays 1-Lipschitz. Baked to a sampled grid for the GPU.
  Solid bodies come in through the BREP-08 tessellation.
- **Meshing (§6).** Dual contouring on the sparse grid with one vertex per marching-cubes patch
  (DMC/MDC), QEF placement clamped to the cell, sharp features. If the manifold check ever
  fails, the extraction reruns with MESH-17 and the report says so. Self-intersections are
  relaxed once and the rest counted. Optional MESH-07 decimation.
- **Lattices (§7).** TPMS (gyroid, Schwarz P, diamond = Schwarz D, Neovius, Lidinoid) in sheet or
  network mode, with gradient-normalised distance. Periodic struts (cubic, BCC, FCC, octet,
  Kelvin, diamond, custom unit cells) as exact capsules / round cones. Explicit `BeamGraph`s for
  clipped, stochastic and conformal lattices and for 3MF. Skin, open faces and solid regions.
- **Preview (§8).** Ray marching of the brick grid into the S10 `ExternalLayer`, coarse grid
  after each edit and fine grid in the background.
- **Fields (§9).** `Scalar = Const | Field { field, ramp }` drives thickness and offsets. Fields:
  distance to a body or faces, `x, y, z` expressions, projected images, sampled grids (FEA,
  topology optimisation).
- **Cross-type booleans (§10).** Decided (owner, QUESTIONS #63): solid/mesh combined with implicit
  stays implicit (the other operand enters as a `MeshSdf`); meshed only on demand or at export.

### Fusion behaviour we match (Volumetric Lattice, Design Extension)
- One command on a body: cell type from a library, cell size (per axis), rotation, thickness
  (strut diameter or wall thickness), skin thickness on the outer faces, faces without skin, solid
  regions near chosen faces, variable thickness from fields.
- The body stays a lattice (here: an implicit body) in the browser and timeline. It is meshed for
  display and export.
- Beyond Fusion: TPMS sheet/network modes, stochastic and conformal lattices, field-driven
  thickness from expressions, images and FEA, smooth booleans, variable shells, offsets.

### UI (`amg-ui::implicit`)
- **Design workspace, Create panel:** Volumetric Lattice (IMP-15) and the implicit primitives
  (IMP-11). **Modify panel:** Implicit Combine, Shell, Offset, Convert to Mesh (IMP-08). All
  use the S11 generic feature dialog (UI-05) with live preview.
- Display: a `BodyTessellator` for `BodyGeom::Implicit` (IMP-13) and the ray-march layer (IMP-05).
  The ray march is the default while editing; the mesh is used when the layer is unavailable.

## Interfaces
Signatures other crates rely on (`amg-doc`, `amg-features`, `amg-ui`, `amg-io`, `amg-am`,
`amg-topopt`, `amg-script`). Types from `amg-core` (S00): `Point3 = DVec3`, `Vec3`,
`Transform` (`DAffine3`), `Aabb3`. From `amg-jobs`: `JobCtx`, `Gpu` (and `Cancelled`, re-exported from `amg-core`). From `amg-doc`: `BodyId`, `EntityRef`, `Expr`, `ExtKey`, `BlobRef`. From
`amg-mesh`: `IndexedMesh`, `MeshSpatial`, `FaceGroupId`, `ShellSide`, `BoolOp`,
`iso::ScalarField`.

```rust
// ───────────── amg_implicit (crate root) ─────────────
#[derive(Debug, thiserror::Error)]
pub enum ImplicitError {
    #[error("graph is unbounded; intersect lattices and half-spaces with a bounded shape")] Unbounded,
    #[error("non-uniform scale breaks the distance property")] NonUniformScale,
    #[error("invalid value for {field}: {msg}")] InvalidValue { field: &'static str, msg: String },
    #[error("graph needs more than {0} registers")] TapeTooLarge(u32),
    #[error("GPU: {0}")] Gpu(String),
    #[error("encoding: {0}")] Encoding(String),
    #[error(transparent)] Mesh(#[from] amg_mesh::MeshError),
    #[error(transparent)] Cancelled(#[from] amg_core::Cancelled),
}
pub type ImplicitResult<T> = Result<T, ImplicitError>;

/// Where heavy evaluation runs. `Auto` = GPU when a `Gpu` is given, else CPU.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Backend { #[default] Auto, Cpu, Gpu }

/// Closed interval, used by interval evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval { pub lo: f64, pub hi: f64 }

// ───────────── amg_implicit::graph (IMP-01) ─────────────
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(pub u32);
/// blake3 of the canonical encoding (payloads by content hash).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct GraphHash(pub [u8; 32]);

/// Value that is constant or driven by a field node (IMP-16).
#[derive(Clone, Debug, PartialEq)]
pub enum Scalar { Const(f64), Field { field: NodeId, ramp: Ramp } }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ramp { pub input: [f64; 2], pub output: [f64; 2], pub curve: RampCurve }   // output clamped
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RampCurve { Linear, Smoothstep }

#[derive(Clone, Debug, PartialEq)]
pub enum Primitive {
    Sphere { r: f64 },
    Box { half: DVec3, corner_r: f64 },
    Cylinder { r: f64, half_h: f64 },          // axis +Z, centred
    Capsule { a: Point3, b: Point3, r: f64 },
    Cone { r0: f64, r1: f64, h: f64 },         // base at z = 0, top at z = h
    Torus { major: f64, minor: f64 },          // in the XY plane
    HalfSpace { normal: Vec3, offset: f64 },   // d = n·p − offset; unbounded
}
/// Rigid motion plus uniform scale (anything else is refused).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Similarity { pub rigid: Transform, pub scale: f64 }

#[derive(Clone, Debug)]
pub enum Node {
    Prim(Primitive),
    Xform { child: NodeId, xf: Similarity },
    Bool { op: BoolOp, a: NodeId, b: NodeId, blend: f64 /* 0 = sharp; smooth-min radius, mm */ },
    Offset { child: NodeId, distance: Scalar },                      // d − r
    Shell { child: NodeId, thickness: Scalar, side: ShellSide },
    Lattice(LatticeNode),                                            // IMP-06, unbounded
    InBody { lattice: NodeId, body: NodeId, skin: Option<Skin>, solid_regions: Vec<SolidRegion> }, // IMP-06/15
    MeshSdf(Arc<crate::MeshSdf>),                                    // IMP-03 (CPU only)
    Grid(Arc<crate::SampledGrid>),                                   // IMP-12
    Field(FieldNode),                                                // IMP-16; not a distance
}

pub struct GraphBuilder { /* arena */ }
impl GraphBuilder {
    pub fn new() -> Self;
    pub fn add(&mut self, node: Node) -> ImplicitResult<NodeId>;     // children must already exist
    /// Imports another graph's nodes (payloads stay shared); returns its root here.
    pub fn import(&mut self, g: &SdfGraph) -> NodeId;
    pub fn finish(self, root: NodeId) -> ImplicitResult<SdfGraph>;   // bounds, Lipschitz, hash, tape
}

/// Evaluated implicit body: `BodyGeom::Implicit(Arc<SdfGraph>)`. Immutable, `Send + Sync`.
#[derive(Clone, Debug)]
pub struct SdfGraph { /* nodes, root, bounds, lipschitz, hash, OnceLock<Tape> */ }
impl SdfGraph {
    pub fn root(&self) -> NodeId;
    pub fn nodes(&self) -> &[Node];
    pub fn bounds(&self) -> Aabb3;                 // conservative, contains d ≤ 0
    pub fn lipschitz(&self) -> f64;                // upper bound, ≥ 1
    pub fn hash(&self) -> GraphHash;
    pub fn eval(&self, p: Point3) -> f64;          // CPU f64 reference
    pub fn eval_grad(&self, p: Point3) -> (f64, Vec3);
    pub fn eval_batch(&self, ps: &[Point3], out: &mut [f64]);   // rayon inside
    pub fn eval_interval(&self, b: &Aabb3) -> Interval;          // conservative
    pub fn write_binary(&self, w: &mut dyn std::io::Write) -> ImplicitResult<()>;  // versioned "AMGI", checksummed
    pub fn read_binary(bytes: &[u8]) -> ImplicitResult<SdfGraph>;
    // IMP-01 additions:
    pub fn bounds_at(&self, level: f64) -> Aabb3;  // conservative box of d ≤ level (may be infinite)
    pub fn tape(&self) -> &graph::Tape;            // lowered tape, for IMP-02's GPU upload
}
impl amg_mesh::iso::ScalarField for SdfGraph { /* value = eval, values = eval_batch, may_cross via eval_interval */ }
// IMP-01 additions (as built): `Node` is #[non_exhaustive]; IMP-01 provides Prim, Xform, Bool,
// Offset, Shell and MeshSdf (Lattice/InBody: IMP-06, Grid: IMP-12, Field: IMP-16 add theirs).
// `Node::children()`, `GraphBuilder::{len, is_empty}`, `GraphHash::to_hex()`,
// `Similarity::{translation, transform_point}`, `Ramp::{output_range, lipschitz, apply}`.
// `amg_implicit::interval::Interval` (= crate-root `Interval`): EVERYTHING, new, point, contains,
// width, widened, intersect, scale, abs, min, max, and outward-rounded Add/Sub/Neg.
// `amg_implicit::graph::{Tape, TapeOp, OpCode}`: read-only tape (ops, params, meshes,
// scalar_registers, point_registers, output); two register files (points, scalars).

// ───────────── amg_implicit::sdf (IMP-03, IMP-12) ─────────────
/// Exact narrow-band signed distance to a mesh (negative inside, winding number > 0.5).
pub struct MeshSdf { /* Arc<MeshSpatial>, band */ }
impl MeshSdf {
    pub fn new(spatial: Arc<amg_mesh::MeshSpatial>, band: f64) -> Self;   // as expected by S07
    pub fn band(&self) -> f64;
    pub fn signed(&self, p: Point3) -> f64;        // clamped to ±band outside the band
    pub fn unsigned(&self, p: Point3) -> f64;      // clamped to band
    pub fn closest_group(&self, p: Point3) -> Option<amg_mesh::FaceGroupId>;   // None beyond band
    pub fn content_hash(&self) -> u64;             // mesh content hash + band
    // IMP-03 additions:
    pub fn spatial(&self) -> &Arc<amg_mesh::MeshSpatial>;
    pub fn is_closed(&self) -> bool;               // boundary chain empty; only then may_cross prunes
    pub fn is_inside(&self, p: Point3) -> bool;    // winding > 0.5 (β = 1 estimate, β = 2 if ambiguous)
}
impl amg_mesh::iso::ScalarField for MeshSdf { /* values: parallel, Morton order; may_cross: distance + 1-Lipschitz bound on closed meshes */ }

// ───────────── amg_implicit::grid (IMP-12; re-exported at the crate root) ─────────────
/// Narrow-band sparse grid of f16 samples, trilinear. CMP-02 storage (`BrickGrid<f16>`,
/// `BrickLayout::CORNERS`). Value = offset + scale · stored: distance grids store `d / h`
/// (clamped to ±band / h), scalar grids the values normalised to [−1, 1] over their range.
/// Outside the box: distance grids `max(v(pc), face_lo + |p − pc|)` (bounded, Lipschitz
/// max(L, 1)); scalar grids repeat the boundary value.
pub struct SampledGrid { /* brick grid, origin, cell_size, cells, kind, scale/offset, band, L, ranges */ }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GridKind { Distance /* clamped to ±band */, Scalar /* fields: FEA, density, images */ }
impl SampledGrid {
    /// Runs on rayon through `ctx` (progress, cancel → `Cancelled`).
    pub fn bake(f: &dyn amg_mesh::iso::ScalarField, bounds: Aabb3, cell_size: f64, band: f64,
                kind: GridKind, ctx: &JobCtx) -> ImplicitResult<SampledGrid>;
    /// Mesh fast path (same stored values as `bake` of the `MeshSdf`; band = min(band, m.band())).
    pub fn bake_mesh(m: &MeshSdf, bounds: Aabb3, cell_size: f64, band: f64, ctx: &JobCtx)
        -> ImplicitResult<SampledGrid>;
    /// Producer path for S13/S14: values at the corners of a dense box, x fastest;
    /// `dims` = samples per axis (≥ 2). `kind` decided by IMP-12 (S14 Interface change).
    pub fn from_dense(origin: Point3, cell_size: f64, dims: [u32; 3], values: &[f32], kind: GridKind)
        -> ImplicitResult<SampledGrid>;
    pub fn value(&self, p: Point3) -> f64;
    pub fn gradient(&self, p: Point3) -> Vec3;
    pub fn interval(&self, b: &Aabb3) -> Interval;   // conservative
    pub fn kind(&self) -> GridKind;
    pub fn cell_size(&self) -> f64;
    pub fn origin(&self) -> Point3;
    pub fn cells(&self) -> [i32; 3];
    pub fn bounds(&self) -> Aabb3;
    pub fn band(&self) -> f64;
    pub fn lipschitz(&self) -> f64;                  // from the data
    pub fn range(&self) -> Interval;                 // of the stored values
    pub fn brick_count(&self) -> usize;
    pub fn bytes(&self) -> usize;
    pub fn brick_grid(&self) -> &amg_compute::grid::BrickGrid<f16>;
    pub fn content_hash(&self) -> u64;
}
impl amg_mesh::iso::ScalarField for SampledGrid { /* values + may_cross from the brick ranges */ }
impl SdfGraph {
    /// Replace every `MeshSdf` node (except `InBody` bodies with face groups) by a `Grid` node
    /// baked at `cell_size` (box = mesh bounds + band + one cell), so the graph runs on the GPU.
    pub fn with_baked_meshes(&self, cell_size: f64, ctx: &JobCtx) -> ImplicitResult<SdfGraph>;
}
// Tape: `OpCode::Grid` (param indexes `Tape::grids()`); GPU opcode 19, grid data at binding 5.
// AMGI: node tag 8 (file mode: u64 length + `AMGG` v1 bytes; hash mode: the content hash).

// ───────────── amg_implicit::eval (IMP-02) ─────────────
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SampleRequest { pub bounds: Aabb3, pub cell_size: f64, pub band: f64 /* keep bricks that may reach |d| < band */ }
/// Result of sampling: 8³-cell bricks of corner values plus tile/brick inside-outside flags.
pub struct SdfBricks { /* CMP-02 brick grid, origin, cell_size, per-tile classification */ }
impl SdfBricks {
    pub fn cell_size(&self) -> f64;
    pub fn bounds(&self) -> Aabb3;
    pub fn brick_count(&self) -> usize;
    pub fn sample(&self, ijk: [i32; 3]) -> Option<f32>;   // None = pruned (sign known from classification)
    pub fn is_inside(&self, ijk: [i32; 3]) -> bool;
}
/// Shared GPU state: pipelines are created once; graphs only change buffers.
pub struct GpuEvaluator { /* pipelines, buffer pools */ }
impl GpuEvaluator {
    pub fn new(gpu: &Gpu) -> ImplicitResult<Self>;
    pub fn pipelines_created(&self) -> u32;               // test hook: parameter edits create none
}
pub fn sample(g: &SdfGraph, req: &SampleRequest, backend: Backend, gpu: Option<&GpuEvaluator>,
              ctx: &JobCtx) -> ImplicitResult<SdfBricks>;
// IMP-02 as built (amg_implicit::eval; re-exported at the crate root: GpuEvaluator,
// SampleRequest, SdfBricks, sample):
// - `GpuEvaluator::new(gpu: &Arc<Gpu>)` (not `&Gpu`: dispatch contexts keep the shared handle);
//   `GpuEvaluator::{gpu() -> &Arc<Gpu>, supports(&SdfGraph) -> bool,
//   eval_points(&SdfGraph, &[Point3], &JobCtx) -> ImplicitResult<Vec<f32>>}` (raw f32 values,
//   used by the GPU-vs-CPU tests and IMP-12). `GPU_SCALAR_REGS = 32`, `GPU_POINT_REGS = 16`.
// - `SdfBricks::sample` returns mm (stored f16 `d / cell_size` times the cell size); sample
//   `ijk` (0 ..= dims) is `origin + ijk * cell_size`, `origin` = `req.bounds.min`, dims = the
//   request in cells rounded up to whole bricks (so `bounds()` can be a little larger than the
//   request). Values are clamped to `±clamp()` = `±max(band / cell_size, 1)` cells.
//   Additions: `raw(ijk) -> Option<f32>` (d / cell_size), `point(ijk)`, `origin()`,
//   `dims() -> [i32; 3]`, `clamp()`, `grid() -> &BrickGrid<f16>` (CMP-02, index space,
//   `BrickLayout::CORNERS`, Fill0 = outside, Fill1 = inside, canonical order),
//   `backend()` (`Cpu` or `Gpu`: where it ran). `SdfBricks: Clone + Debug`.
// - `Backend::Auto` with an evaluator falls back to the CPU for graphs the GPU cannot run
//   (mesh SDF nodes; tapes over the register files) and on GPU errors other than
//   cancellation. `Backend::Gpu` reports them (`ImplicitError::Gpu`, `TapeTooLarge(32 | 16)`).

// ───────────── amg_implicit::meshing (IMP-04) ─────────────
#[derive(Clone, Debug, PartialEq)]
pub struct MeshOpts {
    pub cell_size: f64,
    pub bounds: Option<Aabb3>,                 // default: graph bounds + 2 cells
    pub sharp_features: bool,                  // QEF placement (default true)
    pub decimate_tolerance: Option<f64>,       // MESH-07 afterwards; default Some(0.5 × cell_size)
    pub backend: Backend,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MeshFallback { NonManifold { edges: usize }, NotClosed { boundary_edges: usize } }
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReport { pub bricks: usize, pub triangles: usize, pub fallback: Option<MeshFallback>,
                        pub self_intersections: usize, pub seconds: f64 }
/// Always closed, oriented (outward) and manifold; possibly empty or multi-shell.
pub fn to_mesh(g: &SdfGraph, opts: &MeshOpts, gpu: Option<&GpuEvaluator>, ctx: &JobCtx)
    -> ImplicitResult<(IndexedMesh, MeshReport)>;
// IMP-04 as built (amg_implicit::meshing; re-exported at the crate root: MeshOpts, MeshReport,
// MeshFallback, to_mesh):
// - `MeshOpts::new(cell_size)` gives the defaults above (bounds None, sharp true, decimate
//   Some(0.5 × cell_size), Backend::Auto). Sample (0, 0, 0) is `bounds.min`; the bounds must
//   span ≥ 1 cell per axis (≤ 2^20); the output lies inside them (caps on the bounds faces).
// - `MeshFallback` is #[non_exhaustive] and adds `NotOriented { conflicts }`;
//   `NonManifold::edges` counts non-manifold edges plus vertices.
// - `MeshReport` adds `self_intersections_raw` (before the relaxation),
//   `faces_before_decimation`, `decimated_to: Option<f64>` (accepted tolerance; None = raw
//   kept) and `flipped_faces` (pinch repair, see the IMP-04 log).
// - `meshing::SECANT_STEPS` (2): regula-falsi steps per edge crossing on the f64 tape.
// IMP-17 (additive): decimation is MESH-07 `decimate_chunked` in chunks of
// `meshing::DECIMATE_CHUNK_CELLS` (32) cells with a level-set `CollapseFilter`: the field stays
// within `meshing::DECIMATE_POINT_FRACTION` (0.5) × tolerance at each collapse's moved vertex,
// edge midpoints and face centroids, inside the bounds; faces still intersecting are kept; no
// intersecting pair is added. `MeshReport` adds `decimation_reverted_chunks` and
// `decimation_seconds`.

// ───────────── amg_implicit::lattice (IMP-06, IMP-09, IMP-14) ─────────────
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum TpmsKind { Gyroid, SchwarzP, Diamond, Neovius, Lidinoid }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum TpmsMode { Sheet, Network, NetworkInverse }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum StrutCell { Cubic, Bcc, Fcc, Octet, Kelvin, Diamond }
/// Custom unit cell: nodes in [0, 1]³, beams as node index pairs.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UnitCell { pub nodes: Vec<Point3>, pub beams: Vec<[u32; 2]> }
impl UnitCell { pub fn builtin(c: StrutCell) -> UnitCell; }

#[derive(Clone, Debug)]
pub enum LatticeKind { Tpms { kind: TpmsKind, mode: TpmsMode }, Strut(Arc<UnitCell>), Beams(Arc<BeamGraph>) }
#[derive(Clone, Debug)]
pub struct LatticeNode {
    pub kind: LatticeKind,
    pub cell: Vec3,                 // cell size per axis, mm (ignored for Beams)
    pub frame: Transform,           // rigid; lattice frame → world
    pub thickness: Scalar,          // wall thickness (TPMS) or strut diameter (struts)
    pub map: Option<Arc<ConformalMap>>, // IMP-09 conformal (TPMS only); None = periodic in `frame`
}
#[derive(Clone, Debug, PartialEq)]
pub struct Skin { pub thickness: Scalar, pub open_groups: Vec<amg_mesh::FaceGroupId> }
#[derive(Clone, Debug, PartialEq)]
pub struct SolidRegion { pub groups: Vec<amg_mesh::FaceGroupId>, pub distance: f64 }

/// Explicit strut lattice; maps 1:1 to a 3MF beam lattice (IO-18).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamGraph { pub nodes: Vec<Point3>, pub beams: Vec<Beam>, pub ball_radius: Option<f64> }
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Beam { pub a: u32, pub b: u32, pub r_a: f64, pub r_b: f64 }   // sphere caps
impl BeamGraph {
    /// Instantiates a periodic strut lattice inside `region` (d ≤ 0), clipping crossing beams.
    pub fn from_periodic(lattice: &LatticeNode, region: &dyn amg_mesh::iso::ScalarField,
                         bounds: Aabb3, ctx: &JobCtx) -> ImplicitResult<BeamGraph>;
    /// IMP-14: jittered-grid Voronoi foam (deterministic for a seed).
    pub fn stochastic(region: &dyn amg_mesh::iso::ScalarField, bounds: Aabb3, mean_cell: f64,
                      radius: f64, seed: u64, ctx: &JobCtx) -> ImplicitResult<BeamGraph>;
    pub fn content_hash(&self) -> u64;
}
// IMP-06 as built (amg_implicit::lattice; re-exported at the crate root: Beam, BeamGraph,
// LatticeKind, LatticeNode, Skin, SolidRegion, StrutCell, TpmsKind, TpmsMode, UnitCell):
// - `Node::Lattice(LatticeNode)` and `Node::InBody { lattice, body, skin, solid_regions }`
//   exist; `AMGI` node tags 6 and 7, no version change (older files decode unchanged).
// - `LatticeNode` is #[non_exhaustive] with pub fields `kind, cell, frame, thickness` (IMP-09
//   added `map`, see "IMP-09 as built"). Build it with `LatticeNode::tpms(kind, mode, cell, thickness)`,
//   `::strut(Arc<UnitCell>, cell, diameter)`, `::beams(Arc<BeamGraph>)`, then
//   `.with_cell(Vec3)` / `.with_frame(Transform)`. Validation: rigid frame, cell > 0 and at
//   most 16 : 1, sheet / strut thickness > 0 everywhere; beams normalise cell to 1 and
//   thickness to `Const(0)` (ignored).
// - TPMS values: `Sheet` `|d̃| − t/2`; `Network` `d̃ − c` with `thickness` = `c` (mm, any
//   sign; `c = 0` is half the volume for gyroid / Schwarz P / diamond); `NetworkInverse`
//   `−d̃ − c`. `d̃`: Newton foot distance near the surface for gyroid, Schwarz P, diamond;
//   first order `f / max(|∇f|, floor)` otherwise and for Neovius, Lidinoid; clamped to
//   ±1.5 / k_min. `TpmsKind::{ALL, lipschitz()}` (cubic-cell bound; ×(k_max/k_min)²).
// - Struts: exact distance to the periodic skeleton minus `thickness / 2`; a field-driven
//   diameter is `skeleton − ramp(field)/2` (IMP-16 kept it for the periodic node and added
//   per-node radii for explicit beam graphs: `BeamGraph::graded`).
//   `StrutCell::ALL`; `UnitCell::builtin` beam counts: cubic 12, BCC 8, FCC 24, octet 36,
//   Kelvin 36, diamond 16.
// - `BeamGraph::{content_hash, len, is_empty}`; `from_periodic` needs a strut lattice with a
//   constant diameter; consts `lattice::{CLIP_TOLERANCE (1e-4), MIN_BEAM_LENGTH (1e-3),
//   MAX_BEAMS (5e7)}`. `lattice::round_cone_distance(p, a, b, r_a, r_b)` (the exact kernel).
// - `InBody`: face groups (open faces, solid regions) need `body` to be a `Node::MeshSdf`
//   node; group lists are sorted and deduplicated; a group without faces is `InvalidValue`.
//   Open faces cut the skin by `max(skin, d_closed − d_open)` (Lipschitz 2).
// - Tape: `OpCode::{Tpms, Strut, Beams, MeshUnsigned}`. Lattice ops run on the CPU only:
//   `GpuEvaluator::supports` is false, `Backend::Auto` falls back, `Backend::Gpu` errors.
// IMP-09 as built (amg_implicit::lattice::conformal; re-exported from `lattice` and the crate
// root: ConformalMap, CylindricalMap, SphericalMap, SweepMap, UvwMap):
/// Lattice-frame point → lattice coordinates (u, v, w) in cells (one cell = 1 per axis).
pub trait UvwMap: Send + Sync + std::fmt::Debug {
    fn map(&self, p: Point3) -> Vec3 { self.map_jacobian(p).0 }
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]);   // rows ∇u, ∇v, ∇w (cells / mm)
    fn unmap(&self, uvw: Vec3) -> Point3;                      // inverse in the domain
    fn period(&self) -> [Option<u32>; 3];                      // cells around each closed axis
    fn excess(&self, p: Point3) -> f64;                        // ≤ 0 in the domain, Lipschitz
    fn excess_lipschitz(&self) -> f64 { 1.0 }
    fn margin(&self) -> f64;                                   // regular band outside the domain
    fn stretch(&self) -> (f64, f64);                           // σ_min, σ_max of J where excess < margin
    fn lipschitz(&self) -> f64 { self.stretch().1 }
    fn cell_range(&self, b: &Aabb3) -> [[i64; 2]; 3];          // cells that may touch b (lattice frame)
    fn content_hash(&self) -> u64;
}
impl CylindricalMap {   // u radial from r_start, v around the frame Z (seam on +X), w = z / c_z
    pub fn new(cells_around: u32, cell_radial: f64, cell_axial: f64, r_start: f64,
               radius: [f64; 2] /* domain [inner, outer], 0 < inner < outer */) -> ImplicitResult<Self>;
    pub fn cells_around(&self) -> u32; pub fn cell_radial(&self) -> f64; pub fn cell_axial(&self) -> f64;
    pub fn r_start(&self) -> f64; pub fn radius(&self) -> [f64; 2]; pub fn cell_around_at(&self, r: f64) -> f64;
}
impl SphericalMap {     // u radial, v around Z, w polar; one polar cell left out at each pole
    pub fn new(cells_around: u32, cells_polar: u32, cell_radial: f64, r_start: f64,
               radius: [f64; 2]) -> ImplicitResult<Self>;
    pub fn cells_around(&self) -> u32; pub fn cells_polar(&self) -> u32; pub fn cell_radial(&self) -> f64;
    pub fn r_start(&self) -> f64; pub fn radius(&self) -> [f64; 2]; pub fn pole_cap(&self) -> f64;
}
impl SweepMap {         // u, v across the path (RMF normal, binormal), w along it
    pub fn new(path: &[Point3], closed: bool, cell: [f64; 3] /* across N, across B, along */,
               radius: f64) -> ImplicitResult<Self>;
    pub fn path(&self) -> &[Point3]; pub fn is_closed(&self) -> bool; pub fn cell(&self) -> [f64; 3];
    pub fn cell_along(&self) -> f64; pub fn radius(&self) -> f64; pub fn length(&self) -> f64;
    pub fn point_at(&self, s: f64) -> Point3;
}
#[derive(Clone, Debug, PartialEq)] #[non_exhaustive]
pub enum ConformalMap { Cylindrical(CylindricalMap), Spherical(SphericalMap), Sweep(Box<SweepMap>) }
impl UvwMap for ConformalMap { .. }   // + From<CylindricalMap | SphericalMap | SweepMap>
impl LatticeNode { pub fn with_map(self, map: impl Into<ConformalMap>) -> Self; }   // TPMS only
impl BeamGraph {
    /// Unit cells instanced in (u, v, w) through `map` (lattice frame `frame`, rigid), nodes merged
    /// on a periodic key and on world position (MERGE_DISTANCE), clipped like `from_periodic`
    /// against `region` ∩ the map's domain.
    pub fn from_conformal(unit: &UnitCell, map: &ConformalMap, frame: &Transform, diameter: f64,
                          region: &dyn amg_mesh::iso::ScalarField, bounds: Aabb3,
                          ctx: &JobCtx) -> ImplicitResult<BeamGraph>;
}
// consts conformal::{MAX_CELLS_AROUND (100 000), MAX_STRETCH_RATIO (16), MAP_LIPSCHITZ_FACTOR
// (1.25), MERGE_DISTANCE (1e-7 mm), DOMAIN_SLACK (1e-6 mm)}.
// - A mapped TPMS evaluates f(2π·map(p)) with gradient 2π Jᵀ∇f, the IMP-06 distance estimate
//   (Newton foot for gyroid / Schwarz P / diamond) in world space; floor, clamp and band use
//   k = 2πσ. Lipschitz = kind.lipschitz() × (σmax/σmin)² × MAP_LIPSCHITZ_FACTOR (+ thickness
//   term), max with the domain term. Outside the domain the lattice is empty:
//   max(TPMS, slope·excess). Tape: `OpCode::{MapTpms, MapEmpty}` (CPU only; the GPU path
//   reports them unsupported, `Backend::Auto` falls back). `AMGI`: lattice kind tag 3 (mapped
//   TPMS; maps rebuilt through their constructors), no version change; unmapped graphs encode
//   byte-identically.
// - `validate_lattice_node` refuses a map on a strut or beam lattice (field `map`) and sets the
//   cell of a mapped TPMS to 1 (the map holds the cell sizes).
// IMP-14 as built (amg_implicit::lattice::stochastic; `BeamGraph::stochastic` as above, signature
// unchanged; a foam is an ordinary `BeamGraph`, so `LatticeNode::beams`, `AMGI` and IO-18 need
// nothing new). `mean_cell` is the mean strut length; seeds are spaced
// `SPACING_PER_MEAN_CELL × mean_cell`. Errors name `mean_cell`, `thickness` (radius) or `bounds`.
pub const JITTER: f64 = 0.8;                  // seed offset per axis within ±JITTER/2 spacing
pub const SPACING_PER_MEAN_CELL: f64 = 2.33;  // measured: mean Voronoi edge = 0.429 × spacing
pub const SEED_MARGIN: f64 = 2.0;             // seed spacings beyond the bounds
pub const MAX_SEEDS: usize = 4_000_000;
pub const NO_TET: u32 = u32::MAX;
pub fn seed_spacing(mean_cell: f64) -> f64;
/// One seed per grid cell (anchored at the world origin) meeting `bounds`; hash of (seed, cell).
pub fn jittered_seeds(bounds: &Aabb3, spacing: f64, seed: u64) -> ImplicitResult<Vec<Point3>>;
#[derive(Clone, Debug)]
pub struct Delaunay {               // Bowyer–Watson, robust::orient3d / insphere, Morton order
    pub points: Vec<Point3>,
    pub tets: Vec<[u32; 4]>,        // robust::orient3d(a, b, c, d) > 0
    pub neighbors: Vec<[u32; 4]>,   // across the face opposite tets[t][i]; NO_TET at the hull
}
impl Delaunay {
    pub fn new(points: Vec<Point3>, ctx: &JobCtx) -> ImplicitResult<Delaunay>;   // duplicates skipped
    pub fn circumcenter(&self, t: usize) -> Point3;
    pub fn voronoi_edges(&self) -> Vec<[u32; 2]>;   // adjacent tet pairs (t < u)
}
// amg_features::implicit (IMP-09): `LatticeFeature.conformal: Option<ConformalParam>`
// (`#[serde(default, skip_serializing_if = "Option::is_none")]`, "implicit.lattice" stays v1):
#[non_exhaustive] #[serde(rename_all = "snake_case")]
pub enum ConformalParam {
    Cylindrical { cells_around: Expr, inner_radius: Expr },   // around the lattice Z through the body centre
    Spherical { cells_around: Expr, inner_radius: Expr },     // polar cells = cells_around / 2 (≥ 3)
    Path { path: Vec<EntityRef>, radius: Expr },              // edges / sketch curves, chained
}
impl ConformalParam { pub fn cylindrical(&str, &str) -> Self; pub fn spherical(&str, &str) -> Self;
                      pub fn path(Vec<EntityRef>, &str) -> Self; }
impl LatticeFeature { pub fn with_conformal(self, c: ConformalParam) -> Self; }
pub enum ConformalValues { Cylindrical { cells_around: u32, inner_radius: f64 },
                           Spherical { cells_around: u32, inner_radius: f64 }, Path { radius: f64 } }
pub fn conformal_values(f: &LatticeFeature, length: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
                        count: &dyn Fn(&Expr) -> Result<f64, FeatureError>)
                        -> Result<Option<ConformalValues>, FeatureError>;
pub fn conformal_radii(cells_around: u32, cell_radial: f64, inner_radius: f64, rmax: f64) -> [f64; 2];
pub const MAX_CELLS_AROUND: u32 = 10_000;   // the feature's limit (the kernel's is 100 000)

// ───────────── amg_implicit::field (IMP-16) ─────────────
#[derive(Clone, Debug)]
pub enum FieldNode {
    Distance { sdf: NodeId },                         // |d| of an SDF node
    Expr(Arc<FieldExpr>),                             // x, y, z in mm, world frame
    Image { image: Arc<GrayImage>, plane_to_world: Transform, size: [f64; 2] },  // projected along local Z
    Grid(Arc<SampledGrid>),                           // GridKind::Scalar (FEA, density)
}
/// Parsed point expression (`+ - * / ^`, sin cos tan sqrt abs min max clamp exp, x y z, numbers).
#[derive(Clone, Debug, PartialEq)]
pub struct FieldExpr { /* postfix program */ }
impl FieldExpr { pub fn parse(src: &str) -> ImplicitResult<FieldExpr>; pub fn eval(&self, p: Point3) -> f64; }
#[derive(Clone, Debug, PartialEq)]
pub struct GrayImage { pub width: u32, pub height: u32, pub pixels: Vec<f32> /* 0..1, row-major */ }
// IMP-16 as built (amg_implicit::field; re-exported at the crate root: FieldExpr,
// FieldExprError, FieldNode, GrayImage):
// - `Node::Field(FieldNode)`; `AMGI` node tag 9 (sub-tags 0 distance, 1 expression as its
//   canonical text + optional domain, 2 image, 3 grid), no version change. A field is not a
//   distance: `GraphBuilder::finish` refuses a field root (`Unbounded`);
//   `GraphBuilder::finish_field(root) -> ImplicitResult<SdfGraph>` finishes a field graph
//   (unbounded allowed) for evaluating or baking a field on its own.
// - Fields are evaluated at the point of the node that uses them (world frame unless that node
//   is under an `Xform`). `Distance { sdf }` lowers to `|d|` (`ShellC` with zero params) and
//   `Grid` to `OpCode::Grid`: both run on the GPU. `Expr` and `Image` are CPU-only tape ops
//   (`OpCode::{FieldExpr, Image}`, `Tape::exprs()`); `Backend::Auto` falls back.
// - `FieldExpr`: `parse(src) -> ImplicitResult<FieldExpr>` (errors:
//   `ImplicitError::FieldExpr(FieldExprError { span: Range<usize> /* bytes */, msg })`),
//   `with_domain(Aabb3) -> ImplicitResult<FieldExpr>` (the point is clamped into the box),
//   `domain()`, `lipschitz()` (∞ when unprovable), `is_constant()`, `eval(p)`,
//   `eval_grad(p) -> (f64, Vec3)`, `interval(&Aabb3) -> Interval`, `Display` (canonical text
//   that parses back to the same program), `impl ScalarField`. Grammar additions: `pi`,
//   `hypot(a, b[, c])`; `^` is right-associative and binds tighter than unary minus. Limits
//   `field::{MAX_EXPR_LEN (16 KiB), MAX_EXPR_DEPTH (64)}`. Constants are folded; a constant
//   that is not finite is a parse error. `GraphBuilder::add` refuses an expression without a
//   finite Lipschitz bound (`InvalidValue`, field "expr").
// - `GrayImage::{new (validates: ≥ 1 pixel, w·h pixels, values in [0, 1], ≤ 2^28 pixels),
//   pixel(i, j), content_hash}`. The image covers `[−size/2, size/2]²` of the plane's local
//   XY, first row at local +Y, pixel centres exact, bilinear between, border values outside;
//   `plane_to_world` must be rigid.
// - `Scalar::range() -> Interval`; `Ramp` and `RampCurve` derive serde (`RampCurve` also Hash).
// - `BeamGraph::graded(&mut self, field: &dyn ScalarField, ramp: &Ramp, ctx: &JobCtx)
//   -> ImplicitResult<()>`: per-node strut radii `ramp.apply(field(node)) / 2` (the ramp
//   gives the diameter). The periodic `Strut` node keeps `skeleton − ramp(field(p))/2`.

// ───────────── amg_implicit::preview (IMP-05) ─────────────
/// Must match `amg-render/shaders/camera.wgsl` (viewport-rendering note §14). Copied, not shared;
/// `amg_ui::implicit::preview::camera_block` converts S10's block (tested field by field).
#[repr(C)] #[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct CameraUniform { pub view_rte: [[f32; 4]; 4], pub proj: [[f32; 4]; 4], pub inv_view_proj_rte: [[f32; 4]; 4],
                           pub eye_hi: [f32; 3], pub _p0: f32, pub eye_lo: [f32; 3], pub _p1: f32,
                           pub size_px: [f32; 2], pub pixel_size_at_1mm: f32, pub ortho: u32 }
impl CameraUniform {
    pub fn eye(&self) -> Point3;
    pub fn perspective(eye: Point3, target: Point3, up: Vec3, fov_y: f64, size_px: [u32; 2], near: f64) -> Self; // tests, benches
    pub fn orthographic(eye: Point3, target: Point3, up: Vec3, height: f64, size_px: [u32; 2], near: f64, far: f64) -> Self;
}
pub enum PreviewLighting { Studio, Matcap, Flat }           // S10 `Lighting`, constants copied (drift-tested)
pub fn shade_reference(l: PreviewLighting, base: [f32; 3], metallic: f32, roughness: f32,
                       n: [f32; 3], v: [f32; 3], up: [f32; 3]) -> [f32; 3];
/// Coarse / fine preview cell sizes of a body (None when unbounded or empty).
pub struct PreviewCells { pub coarse: f64, pub fine: f64 }
pub fn preview_cells(bounds: Aabb3) -> Option<PreviewCells>;
pub fn preview_request(bounds: Aabb3, cell: f64) -> SampleRequest;  // band BAND_CELLS cells
pub fn brick_lipschitz(bricks: &SdfBricks) -> Vec<f32>;            // per-brick gradient bound
pub struct RayMarcher { /* pipelines, scratch */ }
#[derive(Clone)] pub struct PreviewVolume { /* Arc'd GpuBrickGrid + brick bounds, pose, colour */ }
impl PreviewVolume { pub fn cell_size(&self) -> f64; pub fn brick_count(&self) -> usize; pub fn gpu_bytes(&self) -> u64;
                     pub fn world_from_volume(&self) -> Transform; pub fn set_world_from_volume(&mut self, xf: Transform);
                     pub fn color(&self) -> [f32; 4]; pub fn set_color(&mut self, c: [f32; 4]);
                     pub fn set_material(&mut self, metallic: f32, roughness: f32); pub fn world_bounds(&self) -> Aabb3; }
#[derive(Default)] pub struct MarchOptions<'a> { pub lighting: PreviewLighting, pub timestamps: Option<(&'a wgpu::QuerySet, u32)> }
/// Rgba16Float + R32Float storage/sampled textures of one view size.
pub struct PreviewTargets { pub size_px: [u32; 2], pub color: wgpu::Texture, pub depth: wgpu::Texture,
                            pub color_view: wgpu::TextureView, pub depth_view: wgpu::TextureView }
impl PreviewTargets { pub fn new(gpu: &Gpu, size_px: [u32; 2]) -> Self;
                      pub fn read(&self, gpu: &Gpu) -> ImplicitResult<(Vec<[f32; 4]>, Vec<f32>)>; } // blocking
impl RayMarcher {
    pub fn new(gpu: &Arc<Gpu>) -> ImplicitResult<Self>;
    pub fn gpu(&self) -> &Arc<Gpu>;
    pub fn upload(&self, gpu: &Gpu, bricks: &SdfBricks, world_from_volume: Transform, color: [f32; 4]) -> ImplicitResult<PreviewVolume>;
    /// Writes Rgba16Float premultiplied colour and R32Float reversed-Z depth (0 = empty), studio lighting.
    pub fn encode(&self, enc: &mut wgpu::CommandEncoder, cam: &CameraUniform, volumes: &[&PreviewVolume],
                  color: &wgpu::TextureView, depth: &wgpu::TextureView, size_px: [u32; 2]);
    pub fn encode_with(&self, enc: &mut wgpu::CommandEncoder, cam: &CameraUniform, volumes: &[&PreviewVolume],
                       color: &wgpu::TextureView, depth: &wgpu::TextureView, size_px: [u32; 2], opts: &MarchOptions<'_>);
}
// amg_ui::implicit::preview (IMP-05, lane C): RayMarchLayer (DocLayer "implicit.raymarch"),
// RayMarchPreview { sync, stats, shown_level, busy, source }, PreviewSource: amg_render::ExternalLayerSource.

// ───────────── amg_features::implicit (IMP-08, IMP-11, IMP-13, IMP-15) ─────────────
// Registered with `register_feature!`; numeric fields are `Expr`; `OutputMode` is the one from
// `amg_features::mesh`. Kind strings: "implicit.primitive", "implicit.from_body", "implicit.lattice",
// "implicit.combine", "implicit.shell", "implicit.offset", "implicit.to_mesh".
// `*Params` types are plain serde structs/enums of `Expr`s mirroring the amg_implicit types
// (e.g. `RampParams { input: [Expr; 2], output: [Expr; 2], curve: RampCurve }`); IMP-11 fixes them.
pub struct ImplicitPrimitiveFeature { pub shape: PrimitiveParams, pub placement: PlacementParams }
pub struct ImplicitFromBodyFeature  { pub body: BodyId, pub band: Option<Expr>, pub output: OutputMode }
pub struct LatticeFeature {
    pub body: BodyId,                                   // solid, mesh or implicit body
    pub cell: LatticeCellParam,                         // Tpms { kind, mode } | Strut(StrutCell) | Custom(UnitCell) | Stochastic { seed }
    pub cell_size: [Expr; 3],
    pub rotation: [Expr; 3],                            // XYZ angles of the lattice frame
    pub thickness: ThicknessParam,                      // Uniform(Expr) | Graded { field: FieldParam, ramp: RampParams }
    pub skin: Option<SkinParams>,                       // { thickness: Expr, open_faces: Vec<EntityRef> }
    pub solid_regions: Vec<SolidRegionParams>,          // { faces: Vec<EntityRef>, distance: Expr }
    pub min_feature: Expr,                              // warning threshold, default 0.4 mm
    pub output: OutputMode,
}
pub enum FieldParam { DistanceToBody(BodyId), DistanceToFaces(Vec<EntityRef>), Expression(String),
                      Image { blob: BlobRef, plane: PlaneParams, size: [Expr; 2] },
                      StudyResult { study: ExtKey, quantity: String } /* IMP-07 */ }
pub struct ImplicitCombineFeature { pub target: BodyId, pub tools: Vec<BodyId>, pub op: BoolOp, pub blend: Expr, pub keep_tools: bool }
pub struct ImplicitShellFeature   { pub body: BodyId, pub thickness: ThicknessParam, pub side: ShellSide, pub output: OutputMode }
pub struct ImplicitOffsetFeature  { pub body: BodyId, pub distance: ThicknessParam, pub output: OutputMode }
pub struct ImplicitToMeshFeature  { pub body: BodyId, pub cell_size: Expr, pub sharp_features: bool, pub output: OutputMode }

/// IMP-13: the mesh other crates use for an implicit body (export, AM, mesh-only features).
/// Cached by (graph hash, cell size); `ExportQuality` maps to a cell size (Draft 0.4, Normal 0.2, Fine 0.1 mm).
pub fn mesh_for_export(g: &Arc<SdfGraph>, q: ExportQuality, ctx: &JobCtx) -> Result<Arc<IndexedMesh>, ImplicitFeatureError>;
#[derive(Clone, Copy, Debug, PartialEq, Eq)] pub enum ExportQuality { Draft, Normal, Fine }
// IMP-13 as built (additive): ExportQuality also derives Hash + Default (Normal);
//   impl ExportQuality { pub const fn cell_size(self) -> f64; pub fn from_surface_deviation(mm: f64) -> Self }
//   pub enum MeshPurpose { Export /* MeshOpts::new */, Display /* no decimation */ }
//   pub fn cached_mesh(g: &Arc<SdfGraph>, cell: f64, p: MeshPurpose, ctx: &JobCtx) -> Result<Arc<IndexedMesh>, ImplicitFeatureError>;
//   pub struct MeshCache; impl MeshCache { pub fn shared() -> &'static MeshCache; pub fn new(budget: usize) -> Self;
//       pub fn get(..) -> Option<Arc<IndexedMesh>>; pub fn get_or_mesh(..); pub fn stats(&self) -> MeshCacheStats; pub fn clear(&self) }
//   amg_ui::implicit::{ImplicitTessellator, display_cell_size(bounds: Aabb3, q: DisplayQuality) -> f64}

// IMP-11 as built (amg_features::implicit):
//   pub enum PrimitiveParams { Sphere { radius }, Box { size: [Expr; 3], corner_radius },
//       Cylinder { radius, height /* full, centred */ }, Capsule { a: [Expr; 3], b: [Expr; 3], radius },
//       Cone { base_radius, top_radius, height /* base at z = 0 */ }, Torus { major, minor } }
//       // serde snake_case; all lengths; HalfSpace is not offered (unbounded alone)
//   pub struct PlacementParams { pub origin: [Expr; 3], pub rotation: [Expr; 3] } // about world X, then Y, then Z
//   impl PrimitiveParams { pub fn evaluate(&self, ctx: &RecomputeCtx) -> Result<Primitive, FeatureError>; sphere(..), cuboid(..), .. }
//   impl PlacementParams { pub fn evaluate(&self, ctx: &RecomputeCtx) -> Result<Transform, FeatureError>; at(..), rotated(..) }
//   pub fn primitive_graph(p: Primitive, xf: &Transform) -> Result<SdfGraph, ImplicitFeatureError>; // no Xform node for the identity
//   pub fn input_graph(ctx: &RecomputeCtx, body: BodyId) -> Result<Arc<SdfGraph>, FeatureError>;  // implicit only; else UnsupportedInput
//   pub fn emit(ctx, body: BodyId, mode: OutputMode, input: Option<&Arc<SdfGraph>>, graph: SdfGraph, out: &mut FeatureOutput);
//       // same hash as `input` → the input allocation is re-emitted (no change event)
//   pub fn emit_created(ctx, slot: u32, graph: SdfGraph, out: &mut FeatureOutput);
//   impl From<ImplicitFeatureError> for FeatureError; impl amg_core::Diagnostic for ImplicitFeatureError
//   amg_implicit: impl Default for SdfGraph (the empty solid; the legacy `stub:implicit` placeholder)
// IMP-08 as built (amg_features::implicit; all registered, version 1, with UI-05 dialogs in
// Design > Solid > Modify):
//   (every single body field below is Option<BodyId>: None while unpicked)
//   pub struct ImplicitFromBodyFeature { pub body, pub band: Option<Expr> /* None = auto_band */, pub output }
//   pub struct ImplicitCombineFeature { pub target, pub tools, pub op: BoolOp, pub blend: Expr, pub keep_tools }
//       // operands left to right; result replaces the target; tools deleted unless keep_tools
//   pub struct ImplicitShellFeature { pub body, pub thickness: ThicknessParam, pub side: ShellSide, pub output }
//   pub struct ImplicitOffsetFeature { pub body, pub distance: ThicknessParam, pub output }
//   pub struct ImplicitToMeshFeature { pub body, pub cell_size: Expr, pub sharp_features: bool,
//       pub decimate: bool /* serde default true; IMP-08 addition */, pub output }
//   pub enum ThicknessParam { Uniform(Expr), Graded { field: FieldParam, ramp: RampParams } }
//       // fn exprs / exprs_mut / inputs; fn scalar(ctx, &mut GraphBuilder, field, domain) -> Result<Scalar, FeatureError>
//   #[non_exhaustive] pub enum FieldParam { DistanceToBody(BodyId), Expression(String) }
//       // IMP-15 / IMP-07 add DistanceToFaces, Image, StudyResult
//   pub struct RampParams { pub input: [Expr; 2], pub output: [Expr; 2], pub curve: RampCurve }   // lengths, mm
//   pub fn operand_graph(ctx, body, band: Band) -> Result<Operand, FeatureError>;   // implicit as is,
//       // mesh / solid (BREP-08 tessellation) as one MeshSdf node; Operand { graph, source, notes }
//   pub enum Band { Auto { min: f64 }, Fixed(f64) }; pub fn auto_band(&Aabb3) -> f64 /* max(diag / 4, 5 mm) */;
//   pub fn mesh_graph(&Arc<IndexedMesh>, Band, &JobCtx) -> Result<(SdfGraph, Vec<String>), ImplicitFeatureError>;
//   pub fn mesh_band(&SdfGraph) -> Option<f64>;   // smallest MeshSdf band of a graph
//   pub fn parse_expression(&str) -> Result<FieldExpr, FeatureError>;   // InvalidValue on "expression"
//   pub fn check_expression(&str) -> Option<String>; pub fn describe_expr_error(&str, &FieldExprError) -> String;
//   consts MAX_IMPLICIT_TOOLS (255), MAX_MESH_CELLS (4096 per side), MIN_AUTO_BAND (5 mm)
//   From<ImplicitFeatureError> for FeatureError: ImplicitError::FieldExpr -> InvalidValue { field: "expression" }
// IMP-15 as built (amg_features::implicit; "implicit.lattice" version 1, UI-05 dialog in
// Design > Solid > Create, order 91):
//   pub struct LatticeFeature { pub body: Option<BodyId>, pub cell: LatticeCellParam,
//       pub cell_size: CellSizeParam, pub rotation: [Expr; 3] /* about world X, then Y, then Z */,
//       pub thickness: ThicknessParam, pub skin: Option<SkinParams>, pub solid_regions: Vec<SolidRegionParams>,
//       pub min_feature: Expr /* "0.4 mm" */, pub body_field: BodyFieldParam /* serde default Auto */, pub output: OutputMode }
//       // builders: new(body, cell, cell_size, thickness), with_skin, with_solid_region, rotated, with_cell_size, with_thickness
//   #[non_exhaustive] pub enum LatticeCellParam { Tpms { kind: TpmsKind, mode: TpmsMode }, Strut(StrutCell), Custom(UnitCell) }
//       // IMP-14: | Stochastic { seed: u32 }  (Voronoi foam; JSON {"stochastic": {"seed": 3}});
//       // fn is_stochastic(&self) -> bool. A foam: thickness = strut diameter (noun "strut"),
//       // one cell size = mean strut length (per-axis sizes that differ: InvalidValue
//       // `cell_size`), no mapping (InvalidValue `mapping`), rotation ignored; built by
//       // BeamGraph::stochastic in the recompute job (0.9 → 0.98), graded thickness via
//       // BeamGraph::graded. Dialog: family "foam" ("Voronoi foam") + `seed` (FieldKind::Int).
//   pub enum CellSizeParam { Uniform(Expr), PerAxis([Expr; 3]) }
//   pub struct SkinParams { pub thickness: Expr, pub open_faces: Vec<TopoRef> }
//   pub struct SolidRegionParams { pub faces: Vec<TopoRef>, pub distance: Expr }
//   pub enum BodyFieldParam { Auto, Exact, Sampled(Expr) }   // Auto: exact MeshSdf with face picks or
//       // <= AUTO_BAKE_TRIANGLES (100 k), else baked at auto_bake_cell(bounds, skin) (IMP-12 grid)
//   FieldParam gains DistanceToFaces(Vec<TopoRef>)            // B-rep faces of solids, face groups of meshes
//   pub fn lattice_values(&LatticeFeature, length: &dyn Fn(&Expr) -> .., angle: &dyn Fn(&Expr) -> ..)
//       -> Result<LatticeValues, FeatureError>;  pub fn min_feature_warnings(&LatticeCellParam, &LatticeValues) -> Vec<String>;
//   pub fn lattice_rotation([f64; 3]) -> Quat;  pub fn auto_bake_cell(&Aabb3, skin: Option<f64>) -> f64;
//   faces of mesh / solid bodies: pub fn prepare(ctx, body) -> Result<Arc<PreparedBody>, FeatureError>
//       // tessellation (solid: one face group per B-rep face), MeshSpatial + winding, cached for 3 bodies;
//       // PreparedBody { mesh, spatial, source, notes, .. } with sdf(band), bounds(), grid(cell, band, job) (cached bakes)
//   pub fn resolve_faces(ctx, &[TopoRef], field) -> Result<Vec<FacePick>, FeatureError>;  pub struct FacePick { body, group }
//   pub fn sub_mesh(&IndexedMesh, &[FaceGroupId]) -> Result<IndexedMesh, ImplicitFeatureError>;
//   pub fn tessellate_grouped(&amg_brep::Shape, &JobCtx) -> Result<IndexedMesh, FeatureError>;  pub fn clear_prepared_bodies();
//   (`has_lattice` and `MeshPurpose::opts_for`, the IMP-15 "mesh lattices raw" rule, were removed by IMP-17.)
//   pub fn cell_pictogram(&LatticeCellParam) -> Vec<u8>; pub fn mode_pictogram(TpmsMode) -> Vec<u8>;   // 24 px SVG
//   pub const LATTICE_KIND: &str; pub fn cell_option_ids() -> Vec<(&str, &str, LatticeCellParam)>;
// IMP-10 as built (amg_implicit::connect; re-exported at the crate root: ConnectInput,
// ConnectParams, Connection, Port, connect):
//   pub const MAX_CONNECT_FACES: usize = 32;  pub const ROUTE_CELLS: f64 = 96.0;  // auto route cell = longest box side / 96
//   pub const MAX_ROUTE_NODES: usize = 4_000_000;  pub const SMOOTHING_ROUNDS: usize = 2;  // Chaikin rounds after string pulling
//   #[derive(Clone, Copy, Debug, PartialEq)]
//   pub struct ConnectParams { pub radius: f64, pub clearance: f64, pub blend: f64,
//       pub pad: Option<f64> /* face pad thickness, None = tube alone */, pub route_cell: Option<f64> /* None = auto */ }
//   impl ConnectParams { pub fn new(radius, clearance, blend) -> Self /* pad = Some(radius) */;
//       pub fn route_radius(&self) -> f64 /* radius + blend / 4 */; pub fn standoff(&self) -> f64;
//       pub fn min_mesh_band(&self, route_cell: f64) -> f64 /* band a MeshSdf input needs */ }
//   pub struct ConnectInput<'a> { pub faces: &'a [Arc<IndexedMesh>] /* one open mesh per connect face */,
//       pub bodies: &'a [Arc<SdfGraph>] /* the bodies that own the faces: kept out, cut sharp */,
//       pub obstacles: &'a [Arc<SdfGraph>], pub params: ConnectParams }
//   pub struct Port { pub anchor: Point3, pub normal: Vec3, pub standoff: Point3, pub area: f64 }
//   pub struct Connection { pub graph: SdfGraph, pub ports: Vec<Port>, pub chains: Vec<Vec<Point3>>,
//       pub route_cell: f64, pub route_dims: [usize; 3], pub free_fraction: f64, pub notes: Vec<String> }
//   impl Connection { pub fn tube_length(&self) -> f64 }
//   pub fn port(face: &Arc<IndexedMesh>, index: usize, params: &ConnectParams, ctx: &JobCtx) -> ImplicitResult<Port>;
//   pub fn connect(input: &ConnectInput<'_>, ctx: &JobCtx) -> ImplicitResult<Connection>;
//       // progress: ports 0-2 %, free map 2-50 %, Steiner tree 50-80 %, smoothing 80-90 %, graph 90-100 %; cancellable;
//       // errors InvalidValue { field: "faces" | "radius" | "clearance" | "blend" | "pad" | "route_cell", .. }
//   pub fn connect::pad_mesh(face: &IndexedMesh, thickness: f64) -> ImplicitResult<IndexedMesh>;  // closed prism on a face
//   result graph: ((pads) ∪_blend (each chain: ∪ capsules)) −_blend (obstacle_i ⊕ clearance) − body_j (sharp)
// IMP-10 as built (amg_features::implicit; "implicit.connect" version 1, UI-05 dialog "Automated Modeling"
// in Design > Solid > Create, order 92):
//   pub const CONNECT_KIND: &str = "implicit.connect";
//   pub const DEFAULT_CLEARANCE: &str = "2 mm"; DEFAULT_TUBE_DIAMETER = "6 mm"; DEFAULT_SMOOTHNESS = "3 mm";
//   #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
//   pub struct ImplicitConnectFeature { pub faces: Vec<TopoRef> /* B-rep faces of solids, face groups of meshes */,
//       #[serde(default)] pub obstacles: Vec<BodyId> /* any body: implicit, mesh, solid */, pub clearance: Expr,
//       pub tube_diameter: Expr, pub smoothness: Expr, #[serde(default = true)] pub cover_faces: bool }
//   impl ImplicitConnectFeature { pub fn new(faces, obstacles) -> Self /* defaults */;
//       pub fn with_sizes(self, clearance: &str, tube_diameter: &str, smoothness: &str) -> Self }
//   pub struct ConnectValues { pub clearance: f64, pub tube_diameter: f64, pub smoothness: f64 }
//   pub fn connect_values(&ImplicitConnectFeature, length: &dyn Fn(&Expr) -> Result<f64, FeatureError>)
//       -> Result<ConnectValues, FeatureError>;
//   Output: one new implicit body (slot 0); errors name the dialog fields (faces, obstacles, clearance,
//   tube_diameter, smoothness); validate refuses > 32 faces, duplicate obstacles and a face body as obstacle.
#[derive(Debug, thiserror::Error)]
pub enum ImplicitFeatureError {
    #[error(transparent)] Implicit(#[from] amg_implicit::ImplicitError),
    #[error("input body has no geometry this feature can read")] UnsupportedInput,
    #[error("solid input needs tessellation (BREP-08): {0}")] Tessellation(String),
    #[error("referenced face no longer resolves")] UnresolvedFace,
}
```

**Expected from other specs** (owned there; listed so the dependency is explicit):
- **S07:** `amg_mesh::iso::ScalarField`, `extract_isosurface` (MESH-17, Done), `MeshSpatial`
  (MESH-03, Done), `analyze` (MESH-02), `self_intersections` (MESH-19), `decimate` (MESH-07),
  `wall_thickness` (MESH-11, tests only). No change requested: `MeshSdf::new(spatial, band)`,
  `signed`, `unsigned` match S07's expected signatures.
- **S15 (CMP-02):** a sparse brick grid with a CPU and a GPU mirror: `BrickGrid<T>` with brick edge
  8, f16 (`half::f16`) storage, insert/lookup by brick coordinate, and a GPU buffer layout
  (brick table + hash or dense index) that WGSL can read. Requested in S15 open questions.
- **S01 / lane E:** `amg-doc::stub::SdfGraph` becomes `pub use amg_implicit::SdfGraph`; the body
  codec stores implicit bodies with `SdfGraph::write_binary` (IMP-11, as MESH-16 did for meshes).
  Recorded in S01 Interface changes.
- **S10:** `ExternalLayer` and the `Camera` WGSL layout (RND-03, viewport-rendering note §14). No
  change.
- **S11:** `BodyTessellator` and the generic feature dialog (UI-20, UI-05). No change.
- **S12 (IO-18):** converts `BeamGraph` ↔ 3MF beam lattice (sphere caps; balls when
  `ball_radius` is set). Recorded in S12 Interface changes.
- **S13 (FEM-06), S14 (GEN-07):** hand result fields to S08 as `SampledGrid::from_dense`
  (resampled on a regular grid). Requested in S13 and S14 open questions.
- **S16:** implicit build items use `mesh_for_export` (IMP-13). Recorded in S16 Interface changes.

## Work packages
WPs are ≈ 1–3 days each. IMP-01..10 keep their IDs (some re-scoped, see Refinement log);
IMP-11..16 are new. Reference cases R1–R3 are defined under Performance targets. Times are on
the reference machine (vision doc), release build. Golden tests live in `tests/golden/implicit/`.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| IMP-03 | Mesh SDF: `MeshSdf` (narrow-band closest point + fast-winding-number sign, clamped to ±band), `closest_group`, `ScalarField` impl | MESH-03 | P0 | Done | On 10 k random points within the band of corpus watertight models, the absolute signed distance equals brute-force closest distance within 1e-9 mm, and the sign equals the exact winding number's for points ≥ 1 mean edge length off the surface. A property test shows the field is 1-Lipschitz (1e-9 slack) and `may_cross` never returns false for a box where 64³ dense sampling finds a crossing. 2 M signed queries on a 1 M-tri mesh (band 2 mm) < 2 s. Results identical across 1/4/16 threads. |
| IMP-01 | `SdfGraph`: nodes (primitives, similarity transforms, booleans + smooth booleans, offset, shell), `GraphBuilder`, bounds + Lipschitz bound, tape lowering, CPU f64 point/gradient/interval evaluators, `AMGI` binary encoding, blake3 hash, `ScalarField` impl; fidget oracle behind `fidget-bench` | FND-03, MESH-17 | P1 | Done | Primitives match their closed forms within 1e-12 on 10 k points; smooth booleans with blend 0 equal min/max exactly. Interval property test (1 000 random graphs × 100 boxes): every sampled value lies in the box's interval. Finite-difference test: no graph exceeds its Lipschitz bound. Binary round trip is bit-exact and the hash is equal across runs and thread counts. `finish` rejects unbounded graphs and non-uniform scale. With `fidget-bench`, values match fidget within 1e-5 relative on random closed-form graphs. 1 M point evaluations of R1 < 200 ms on 8+ cores. |
| IMP-11 | Implicit bodies in the timeline: swap `amg-doc` `SdfGraph` stub, body codec arm, `amg-features::implicit` base (input lookup, emit, `ImplicitFeatureError`), `ImplicitPrimitiveFeature` (`implicit.primitive`) | IMP-01, DOC-05, MESH-16 | P1 | Done | A primitive feature is undoable (undo/redo restores the exact graph hash), parametric (editing a value recomputes it and its dependents only), hits the cache on unchanged inputs and round-trips through serialization. An implicit body survives `.amg` save/load with an equal graph hash. `cargo nextest run -p amg-doc` still passes. |
| IMP-02 | GPU evaluator: WGSL tape interpreter, tile/brick interval pruning, f16 brick output (`SdfBricks`), `sample()` with CPU fallback | IMP-01, CMP-02, FND-09 | P1 | Done | GPU vs CPU: on 200 random graphs × 10 k points, the difference is ≤ 1e-4 mm plus f16 quantisation. Pruning is conservative: against a dense 128³ CPU reference, no cell with a sign change within the band is pruned. R1 at 512³ effective resolution (band 2 cells) samples in < 1 s on the GPU and < 10 s on the CPU fallback. A parameter-only edit creates no new pipeline (`pipelines_created` unchanged). Tests run on WARP in CI. |
| IMP-12 | Sampled grids: `SampledGrid` (bake, `from_dense`, trilinear value + interval), `Grid` node on CPU and GPU, baked `MeshSdf` for GPU use | IMP-02, IMP-03 | P1 | Done | (Amended 2026-12-02, see Refinement log.) A baked corpus mesh SDF at cell h equals the exact `MeshSdf` at its samples (f16), differs from it by ≤ √3/2 h everywhere inside the band and by ≤ 0.5 h at ≥ 99.9 % of band points; the error at the surface (\|d\| < h) is reported. Grid interval evaluation is conservative (property test). Baking a 1 M-tri, 100 mm part at 0.25 mm, band 1 mm < 5 s. A graph with a `Grid` node gives the same `sample()` result on GPU and CPU within the IMP-02 tolerance. |
| IMP-04 | Dual contouring mesher `to_mesh`: one vertex per MC patch, QEF with mass-point bias clamped to cell, edge refinement on the f64 tape, MESH-02 check with MESH-17 fallback, SI relaxation + count (MESH-19), optional MESH-07 decimation | IMP-02, MESH-02, MESH-07, MESH-17, MESH-19 | P1 | Done | Fuzz over 1 000 random CSG graphs (including surfaces through grid points and touching the bounds): output always closed, oriented and manifold; MESH-17 fallback used in ≤ 1 % of cases. Primitive corpus has 0 self-intersections. Sphere and torus: Hausdorff to analytic ≤ 0.1 cell. 20 mm box at 0.5 mm cells: edges and corners within 0.01 mm. Box via `MeshSdf` (from a tessellated cube): corners within 0.02 mm. Golden tests (volume, area, bbox, Hausdorff). Output identical across thread counts. |
| IMP-05 | Viewport ray-march preview: `RayMarcher` over `SdfBricks` (brick DDA, sphere tracing, bisection, grid normals, S10 lights), `ExternalLayer` output, coarse/fine rebuild; wiring in `amg-ui::implicit` | IMP-02, RND-03, UI-20 | P1 | Done | R2 at 1920×1080: ray-march pass ≤ 8 ms GPU time on the reference machine. Coarse rebuild after a parameter edit < 300 ms. A WARP golden image (S10 §15 thresholds) of R2 passes. Silhouettes of the ray-march and of the IMP-04 mesh drawn by S10 differ in ≤ 0.5 % of pixels. Never blocks the UI thread (rebuilds are jobs). |
| IMP-06 | Lattices: TPMS (5 kinds × sheet/network), periodic struts (6 built-in cells + custom `UnitCell`), round-cone beams, `BeamGraph` + `from_periodic` clipping, `InBody` node (lattice ∩ body + skin + solid regions, open faces) | IMP-02, IMP-04 | P1 | Done | Network mode at `c = 0` for gyroid, Schwarz P and diamond gives volume fraction 0.5 ± 0.005 (1e6 Monte Carlo samples). Sheet wall thickness measured on the mesh (MESH-11) within ±5 % of target or ±1 cell. Strut lattice volume matches Monte Carlo of the explicit capsule union within 1 %. `from_periodic` on a cell-aligned box gives the analytic beam count, and every kept beam end lies in the region within 1e-4 mm. R2 full pipeline (sample + mesh at 0.2 mm) < 30 s; output watertight and manifold. Golden tests for each cell type. |
| IMP-16 | Fields and grading: `FieldNode` (distance, `FieldExpr`, projected image, grid), `Ramp`, field-driven `Scalar` in offset/shell/lattice thickness, Lipschitz bounds for fields | IMP-06, IMP-12 | P1 | Done | A gyroid with thickness ramped linearly in z (0.5 → 1.5 mm over 40 mm): measured wall thickness per 5 mm slab within ±5 % of the ramp. Graded strut radii equal the ramp at the beam end nodes exactly. `FieldExpr` table tests (≥ 60 cases, including errors with spans). Image field equals pixel values at pixel centres. Finite-difference test: no field-driven graph exceeds its Lipschitz bound. |
| IMP-13 | Implicit display and export plumbing: `BodyTessellator` for `BodyGeom::Implicit` in `amg-ui::implicit`, `mesh_for_export` with a (graph hash, cell size) cache | IMP-04, IMP-11, UI-20 | P1 | Done | Implicit bodies show in the viewport at Preview/Normal/Fine quality without blocking the UI (latest-wins). A second `mesh_for_export` call for the same graph and quality returns the cached `Arc` in < 1 ms. An implicit body exported through IO-11 gives a watertight 3MF that the IO-02 reader loads back with the same triangle count. |
| IMP-08 | Implicit modeling features: `implicit.from_body`, `implicit.combine` (smooth booleans), `implicit.shell` (variable thickness), `implicit.offset`, `implicit.to_mesh`; their generic dialogs | IMP-11, IMP-12, IMP-13, IMP-16, UI-05 | P1 | Done | Each is a registered feature: undoable, parametric, serialises round-trip, reports health. Smooth union of two r = 10 mm spheres (blend 2 mm) matches a Monte Carlo volume of the analytic field within 0.5 %. A field-driven shell has measured thickness within ±1 cell of the field. `implicit.to_mesh` gives a watertight `BodyGeom::Mesh`. Golden tests for each. Cross-type inputs (QUESTIONS #63, decided): a solid or mesh combined with an implicit body gives an implicit result (the other operand enters as a `MeshSdf`); test: lattice minus a solid cylinder stays `BodyGeom::Implicit`, no mesh is built until `implicit.to_mesh` or export, and the result volume matches a Monte Carlo reference within 1 %. |
| IMP-15 | Volumetric Lattice feature (`implicit.lattice`) on solid/mesh/implicit bodies: cell library, cell size, rotation, uniform/graded thickness, skin with open faces, solid regions, min-feature warning; Lattice dialog in `amg-ui::implicit` with ray-march preview | IMP-06, IMP-16, IMP-08, IMP-05, BREP-08, UI-05 | P1 | Done | Lattice on a corpus STEP bracket (via BREP-08) and on a corpus mesh: undoable, parametric (cell-size edit recomputes only the lattice and dependents), serialises round-trip. No skin within 1 cell of an open face; solid within `distance` of a solid-region face. A thickness below `min_feature` gives a warning. R3 completes (bake + lattice + mesh) < 45 s, watertight. Golden tests `lattice_*`. |
| IMP-07 | FEA-driven variation: `FieldParam::StudyResult` (von Mises, displacement, safety factor) via `SampledGrid::from_dense`, out-of-date when the study changes | IMP-16, IMP-15, FEM-06 | P2 | Todo | On the S13 plate-with-hole study, strut radius follows the von Mises ramp: in the top-decile stress region the mean measured radius is ≥ 90 % of the ramp maximum, in the bottom decile ≤ 110 % of the ramp minimum. Re-solving the study marks the lattice out of date, and recompute picks up the new field. |
| IMP-14 | Stochastic (Voronoi foam) lattice: jittered-grid seeds, own Bowyer–Watson 3D Delaunay (`robust` predicates), Voronoi edges → `BeamGraph::stochastic`, `LatticeCellParam::Stochastic` | IMP-06, IMP-15 | P2 | Review | Delaunay of 10 k jittered seeds passes the empty-circumsphere check with exact predicates. Same seed gives a bit-identical beam graph. Mean beam length within ±15 % of the target cell size. A 100 mm part at 5 mm mean cell builds its beam graph in < 5 s. Meshed result watertight and manifold. |
| IMP-09 | Conformal lattices: `UvwMap` (cylindrical, spherical, sweep along a curve), strut instancing in UVW → `BeamGraph`, TPMS through the map | IMP-06, IMP-15 | P2 | Review | A cylindrical strut lattice in a tube (r 20–30 mm, 100 mm long, 24 cells around) closes across the seam (shared nodes within 1e-6 mm, no duplicate beams). Measured cell size within ±10 % of target across the wall. A conformal TPMS in the tube is watertight and within the IMP-06 thickness tolerance. Beam graph exports through IO-18 when present. |
| IMP-10 | Automated modeling: connect selected faces with generated shapes that avoid obstacle bodies (approach per QUESTIONS #62: implicit tube heuristic first, small topology-optimisation mode later via S14) | IMP-08 | P2 | Review | On 3 reference cases (2–4 connect faces, 1–2 obstacles): the result touches every connect face (gap ≤ 0.01 mm), keeps the clearance to obstacles (≥ set value − 1 cell), is watertight, and finishes in < 10 s. Approach (owner, QUESTIONS #62): the implicit heuristic (smooth-union tubes between connect faces, obstacles subtracted with a clearance offset, smoothed) ships first; a small topology-optimisation mode (S14 GEN, connect faces as preserves, obstacles as keep-outs, minutes per run) is added later as an option, as a new WP once S13/S14 exist. |
| IMP-17 | Fast decimation for lattice meshes (IMP-06 follow-up): chunked parallel MESH-07 decimation (MESH-10 pattern) or a cheaper first pass inside `to_mesh`, so default options are usable on lattices | IMP-04, IMP-06, MESH-07 | P1 | Done | R2 lattice bracket at 0.2 mm with default `to_mesh` options (decimation on) completes in < 2× the raw mesh time and actually reduces the triangle count by ≥ 30 % within the default tolerance; output stays watertight and manifold; result identical across thread counts. |
| IMP-18 | Automated modeling, topology-optimisation mode (IMP-10 follow-up, QUESTIONS #62): an option of `implicit.connect` that runs a small S14 study instead of the tube heuristic: design space = the routing box of IMP-10, connect faces (their pads) as preserves, obstacles grown by the clearance as keep-outs, a default load case (each face held / loaded in turn) or a user one, coarse voxels for minutes per run; result through GEN-07 `outcome_sdf` as an implicit body, with the same face / clearance checks as IMP-10 | IMP-10, GEN-07, GEN-18 | P3 | Todo | On the 3 IMP-10 reference cases: the topology-optimisation result touches every connect face (gap ≤ 0.01 mm), keeps the clearance (≥ set value − 1 cell), is watertight, finishes in < 5 min per case on the reference machine, runs as a cancellable job with progress, and has a lower compliance than the IMP-10 tube result of equal volume under the default load case. |

## Testing
- **Analytic:** primitive SDFs, booleans, smooth booleans, TPMS formulas and their volume fractions
  by symmetry, strut volume vs Monte Carlo.
- **Property tests (`proptest`):** interval conservativeness, Lipschitz bounds, `may_cross`,
  encode/decode round trip, hash stability.
- **Fuzz:** random CSG graphs through `to_mesh` (always closed, oriented, manifold; fallback rate
  reported).
- **Differential:** GPU vs CPU sampling, fidget vs CPU evaluator (`fidget-bench`), `MeshSdf` vs
  brute force, IMP-04 vs MESH-17 (Hausdorff).
- **Golden geometry (`tests/golden/implicit/`):** volume, area, bbox, Hausdorff to analytic or
  reference meshes for each primitive, each lattice cell type, R2 and R3.
- **Render goldens:** ray-march images on WARP (S10 §15 thresholds).
- **Benchmarks (`criterion`):** R1–R3 at 3 resolutions (0.4, 0.2, 0.1 mm) on CPU and GPU.

## Performance targets
Reference cases (generators and data in `amg-implicit` tests and `testdata/`):
- **R1 "csg-100":** seeded random CSG of 100 primitive nodes (sharp and smooth booleans) in a
  100 mm box.
- **R2 "lattice-bracket":** rounded box 100 × 60 × 40 mm (corner radius 5 mm), gyroid sheet, 8 mm
  cell, 0.8 mm wall, 1.5 mm skin, meshed at 0.2 mm.
- **R3 "mesh-lattice":** a ~1 M-tri watertight corpus model scaled to 100 mm, octet struts,
  6 mm cell, 1.0 mm diameter, 1.0 mm skin, baked SDF at 0.25 mm, meshed at 0.2 mm.

| Scenario | Budget | Ties to |
|---|---|---|
| R1 sample, 512³ effective, GPU / CPU | < 1 s / < 10 s | original IMP-02 target |
| R2 full pipeline to watertight mesh | < 30 s | original IMP-06 target ("lattice of 100 mm part") |
| R3 full pipeline from mesh body | < 45 s | — |
| Ray-march pass, R2, 1080p | ≤ 8 ms GPU (60 fps with the mesh scene) | vision: interactive viewport |
| Coarse preview rebuild after an edit | < 300 ms | vision: recompute < 500 ms |
| `MeshSdf`, 2 M queries, 1 M tris | < 2 s | S07 MESH-10 robust shell < 20 s |
| UI thread | never > 16 ms | vision; all of the above are jobs with progress + cancel |

## Open questions
1. ~~Adopt `fidget` vs own evaluator.~~ **Resolved 2026-11-08:** own evaluator; fidget is a
   dev-dependency oracle and benchmark (`fidget-bench`). Reasons in the design note §2.
2. ~~(from S10, 2026-10-20) IMP-05 writes an `ExternalLayer` and copies the `Camera` WGSL
   layout.~~ **Resolved 2026-11-08:** accepted as is; `CameraUniform` in Interfaces copies it,
   and IMP-05's WARP golden catches drift.
3. ~~(from S12, 2026-10-20) Beam/ball representation for IO-18.~~ **Resolved 2026-11-08:**
   `BeamGraph` (nodes, tapered beams `r_a`/`r_b` with sphere caps, optional uniform ball radius)
   maps 1:1 to 3MF beams and balls. Recorded in S12 Interface changes.
4. Does lane C get an `amg-ui::implicit` module? (QUESTIONS #61.) **Resolved 2026-11-09 (owner):** yes, lane C owns `amg-ui::implicit`.
5. IMP-10 approach: implicit heuristic or topology optimisation? (QUESTIONS #62.) **Resolved 2026-11-09 (owner):** implicit heuristic first, small topology-optimisation mode later.
6. Cross-type booleans with implicit bodies stay implicit instead of meshing? (QUESTIONS #63.) **Resolved 2026-11-09 (owner):** yes, stay implicit.
7. CMP-02 must provide the brick grid shape described under Interfaces (S15 is Draft). If S15
   refinement chooses a different layout, IMP-02 adapts; the `SdfBricks` API does not change.
8. (from S15, 2026-11-08) CMP-02 shape is fixed in S15 Interfaces: `amg_compute::grid::BrickGrid<f16>` with `BrickLayout::CORNERS` (9³ samples per 8³-cell brick), `insert`/`lookup` by `BrickCoord`, fills `Fill0` = outside and `Fill1` = inside (per brick or per 64³-cell tile via `set_tile_fill`, matching IMP-02's tiles), and `GpuBrickGrid` with a two-level dense index (no hash), deterministic `allocate` from a brick mask, and WGSL from `brick_grid_wgsl`. Values are in index space; `SdfBricks`/`SampledGrid` keep origin and cell size. `amg-implicit` needs `amg-compute` in its Cargo.toml.

## Refinement log
### 2026-11-08 - S08-refine (lane C refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs, roadmap, QUESTIONS, S01, S07, S10, S11,
  S12, S13, S14, S15, S16, the viewport-rendering note §14, the mesh-processing note, and the code
  in `crates/amg-implicit` (empty crate: Cargo.toml depends on core, jobs, mesh),
  `crates/amg-features/src/mesh` (feature pattern: serde structs, `register_feature!`,
  `OutputMode`, `input_mesh`/`emit`), `crates/amg-doc` (`BodyGeom::Implicit(Arc<SdfGraph>)`
  stub, `StubBodyCodec` stores implicit as a tag), `crates/amg-mesh/src/iso` (`ScalarField`,
  `IsoOpts`, `extract_isosurface`) and `crates/amg-mesh/src/spatial` (`closest_point`,
  `winding_number`, `signed_distance`), and the layering test (implicit may use mesh and the
  foundation layer, including `amg-compute`).
- **Researched:** Fusion's Volumetric Lattice (Autodesk forum preview thread; AU 2022 class
  CP502032): cell library, cell size, thickness/solidity, skin, offset regions, gradients, mesh for
  export. fidget (MPL-2.0, 0.4.x): JIT, interval tape simplification, own MDC mesher, f32, Windows
  executable-memory path in `fidget-jit`. libfive, Keeter MPR 2020, DC / MDC / DMC, sphere
  tracing, fast winding numbers, TPMS level-set formulas, 3MF beam lattice. Details and sources in
  `docs/notes/implicit-modeling.md`.
- **Decided:**
  - Own evaluator; fidget as oracle (open question 1).
  - `SdfGraph` is evaluated state with f64 values and `Arc` payloads; features stay serde + `Expr`.
  - GPU path is one WGSL interpreter (no per-graph shader compile; parameter edits only touch
    buffers), following MPR.
  - Mesher: DMC/MDC-style dual contouring with a MESH-17 fallback, so "always manifold" is a
    guarantee. S07's robust shell and wrap keep MESH-17.
  - Strut lattices have an explicit `BeamGraph` form that is the 3MF beam lattice (open
    question 3). "Schwarz D" and "diamond" are the same TPMS, so the list has 5 kinds.
  - Preview ray-marches the sampled brick grid rather than the tape (fast and independent of graph
    size); `ExternalLayer` contract accepted as is (open question 2).
  - Field expressions use their own small `FieldExpr` grammar; parameter values are substituted
    by the feature, so `amg-doc` expressions are not evaluated per point.
  - `amg-implicit` has its own `Backend` enum: `amg_mesh::ComputeBackend` (MESH-11) does not
    exist yet, and implicit must not wait on it.
- **WP changes** (IDs that other specs reference keep their meaning: IMP-02, IMP-03, IMP-04,
  IMP-05, IMP-06, IMP-07 are referenced by S07, S10, S12, S14, S15, S16 and the roadmap):
  - IMP-01: re-scoped to the graph core (smooth booleans, offsets, shells at the graph level
    move here; their *features* stay in IMP-08). Adds dep MESH-17 (`ScalarField` trait).
  - IMP-02: unchanged meaning; adds dep FND-09; budget made concrete (R1, GPU and CPU).
  - IMP-03: Done-when made measurable; adds `closest_group`.
  - IMP-04: adds deps MESH-02, MESH-07, MESH-17, MESH-19 (check, decimation, fallback, SI count);
    drops MESH-01 (implied).
  - IMP-05: adds dep UI-20 (it wires the layer in `amg-ui::implicit`).
  - IMP-06: stochastic lattices split out to IMP-14. Strut lattices, `BeamGraph` and skin stay, so
    IO-18 (deps IMP-06) is unchanged. Adds dep IMP-04 (thickness is measured on the mesh).
  - IMP-07: now only FEA-driven grading (the roadmap already calls it "stress-driven lattice
    density"); generic fields moved to IMP-16. Deps IMP-16, IMP-15, FEM-06.
  - IMP-08: now the implicit modeling features; adds deps IMP-11, IMP-12, IMP-13, IMP-16, UI-05.
  - IMP-09: adds dep IMP-15 (feature integration). IMP-10: approach per QUESTIONS #62 (decided 2026-11-09).
  - New: IMP-11 (timeline integration), IMP-12 (sampled grids), IMP-13 (display/export
    plumbing), IMP-14 (stochastic), IMP-15 (Volumetric Lattice feature + dialog), IMP-16 (fields).
- **Roadmap:** Phase 3 C gains IMP-11, IMP-12, IMP-13, IMP-15, IMP-16; Phase 5 C gains IMP-14.
  Every WP is scheduled no earlier than its deps: IMP-11 needs DOC-05/MESH-16 (Phase 1), IMP-02
  needs CMP-02 (Phase 2), IMP-05 needs RND-03/UI-20 (Phase 1), IMP-08/IMP-15 need UI-05 (Phase 2)
  and BREP-08 (Phase 1), IMP-07 needs FEM-06 (Phase 4).
- **Questions for the owner:** QUESTIONS #61 (`amg-ui::implicit` for lane C), #62 (IMP-10
  approach), #63 (cross-type booleans stay implicit).
- **Requests to other specs:** S01 (stub swap + codec), S12 (`BeamGraph` for IO-18), S13 and S14
  (`SampledGrid::from_dense` for result fields), S15 (CMP-02 brick-grid shape), S16
  (`mesh_for_export`). Each is a short dated note in that spec.
- Status set to `Refined`.

### 2026-11-09 - owner answers moved in
- QUESTIONS #61 (`amg-ui::implicit` for lane C; roadmap Lanes row needs the module), #62 (IMP-10: implicit heuristic first, topology-optimisation mode later), #63 (booleans with an implicit body stay implicit; IMP-08 Done-when, design note §10). Open questions 4-6 resolved.

### 2026-11-10 - IMP-03 Mesh SDF (lane C)
- **Landed** in `crates/amg-implicit`: `src/sdf.rs` (`amg_implicit::sdf::MeshSdf`, re-exported
  as `amg_implicit::MeshSdf`), `tests/mesh_sdf.rs`, `tests/common/mod.rs`, `benches/mesh_sdf.rs`.
  Deps: `rayon` (already workspace / THIRD_PARTY); dev: `amg-mesh` with `corpus`, `amg-testkit`,
  `criterion`, `proptest`. No new third-party crate, no `amg-mesh` change.
- `ScalarField` already exists in `amg_mesh::iso` (MESH-17), so IMP-03 did not define a trait;
  IMP-01 implements the same trait for `SdfGraph`. IMP-03 adds none of the crate-root types
  (`ImplicitError`, `Backend`, `Interval`); IMP-01 adds them.
- **Design as built:**
  - `|d|` = MESH-03 `closest_point` within the band, clamped to `band`; `±band` beyond it.
    For an interior (`Face`) closest point the distance is recomputed as the plane distance with
    a normal from the two shortest edges: MESH-03's Gram-determinant kernel loses up to ~2e-9 mm
    on long thin faces (corpus thingi10k-99899: 12 mm × 3 µm faces), which broke the 1e-9 mm
    Done-when. Edge and vertex distances are kept.
  - Sign: winding number > 0.5. On a closed mesh (boundary chain empty, checked by vertex index
    in `new`) the winding number is an integer off the surface, so a β = 1 estimate decides when
    within 0.2 of an integer, otherwise β = 2 (MESH-03 default). Open meshes always use β = 2.
    About 4× cheaper than β = 2 alone near the surface.
  - `values()` evaluates batches of ≥ 4096 points in parallel and in Morton order (scattered
    back; no value changes). On 2 M band points spread at random this goes from 1.73 s to 1.11 s.
  - `may_cross` (closed meshes only): false when no surface lies within `half_diagonal + |iso|`
    of the box centre, or when `|f(centre) − iso| > half_diagonal`; always false for
    `|iso| > band`. On open meshes it returns true for `|iso| ≤ band` (the sign can jump where the
    winding number passes 0.5, away from the surface).
  - `new` builds the winding tree eagerly (detached context; call `MeshSpatial::prepare_winding`
    first to make that cancellable). This also avoids the lazy `OnceLock` initialisation running
    rayon work from inside a parallel query loop.
  - Negative or NaN band → 0; `-0.0` normalised so `content_hash` is equal; NaN points → NaN.
- **Evidence** (16-thread dev machine; release for timings):
  - Brute force (10 k points in the band per model; the oracle uses the plane projection with a
    shortest-edge normal and is independent of the MESH-03 kernel): 5 synthetic closed meshes,
    worst `|d|` error 2.2e-15 mm; 56 watertight committed corpus models (all ≤ 120 k faces, none
    skipped), worst 3.9e-11 mm; 58 002 sign checks ≥ 1 mean edge
    off the surface, all equal to the exact winding number's sign.
  - Proptest: 1-Lipschitz (1e-9 slack) on 48 × 300 pairs straddling the surface and the band
    edge; `may_cross` never false when 64³ dense sampling crosses `iso` (48 boxes).
  - Budget: 2 M signed queries in the band of a 1 003 520-tri mesh (S07 benchmark sphere scaled
    to r = 50 mm), band 2 mm: 1.11 s (criterion `mesh_sdf_1m/signed_2m_band`; 2 M uniform box
    points 0.41 s). Asserted < 2 s by `budget_2m_queries_on_1m_tris` under `AMG_STRICT_TIMING=1`
    (release: 1.036 s, best of 3).
    There is no row for it in the vision budget table, so no `budget/<id>` bench.
  - Bit-identical values, groups, `may_cross` and hash across 1/4/16 threads (120 k-tri torus).
  - MESH-17 extraction of a torus `MeshSdf` (cell 0.25 mm) is closed, manifold, one shell,
    volume within 2 %.
- **Deviations:** no golden geometry test: IMP-03 produces a field, not geometry (IMP-04/IMP-12
  carry goldens). Additive API above the spec: `spatial()`, `is_closed()`, `is_inside()`,
  `FAST_BETA`, `FAST_MARGIN` (Interfaces updated).
- **Leftovers:** (1) MESH-03 `closest_on_tri` precision on high-aspect faces should be fixed in
  `amg-mesh` (a S07 follow-up; `MeshSdf` then no longer needs its plane-distance refinement).
  (2) `may_cross` does no pruning on open meshes (wrap inputs); a winding-number bound per box
  could add it later. (3) The closedness check is by vertex index: unwelded but geometrically
  closed meshes count as open (conservative).

### 2026-12-01 - IMP-01 SdfGraph core (lane C)
- **Landed** in `crates/amg-implicit`: `src/graph/` (`mod.rs` types, `GraphBuilder`, bounds,
  Lipschitz; `prim.rs` exact primitive SDFs; `real.rs` f64 and forward-mode dual numbers;
  `tape.rs` lowering, register allocation and the point / gradient / batch / interval
  interpreters; `codec.rs` `AMGI` encoding and hash input), `src/interval.rs`, crate-root
  `ImplicitError` (with `Diagnostic`), `ImplicitResult`, `Backend`, `Interval`. Tests
  `tests/graph.rs`, `tests/fidget_oracle.rs` (feature `fidget-bench`), generators
  `tests/common/csg.rs` (R1 "csg-100" and the property-test graphs) and
  `tests/common/fidget_tree.rs`; bench `benches/graph_eval.rs`. New deps: `blake3`, `serde`,
  `thiserror` (workspace, already listed); `fidget` 0.5.1 optional, `default-features = false`,
  behind `fidget-bench` (MPL-2.0, dev only; THIRD_PARTY.md row updated; `cargo deny check`
  passes with default and all features). No change in another crate.
- **Design as built:**
  - Arena DAG. `finish` drops nodes the root does not reach (order kept, so the root is last),
    which makes the arena canonical: decode then encode gives the same bytes. `add` normalises
    values: `-0.0` becomes `+0.0`; half-space normals are scaled to unit length unless already
    unit within 1e-12 (so re-validation on decode is the identity); a uniform scale inside
    `Similarity::rigid` moves into `scale`; `MᵀM` must be `c²I` within 1e-9, else
    `NonUniformScale` (reflections are allowed).
  - Semantics: `world = rigid(scale · local)`, value `scale · child(local)`. Smooth booleans
    are Quilez's quadratic polynomial smooth min/max (exactly `min`/`max` at blend 0, bit for
    bit); difference is `max(a, −b)`. `Scalar::Field` drivers are evaluated at the user's
    point, in the user's frame, through the clamped ramp. Any node can drive a field (IMP-16
    adds dedicated `Field` nodes).
  - Bounds: a box of `{d ≤ level}` per node and level. Primitives grow by `level`; a smooth
    union asks its children for `level + k/4`; offsets and shells add their largest scalar;
    transforms map the box exactly; axis-aligned half-spaces are half-bounded. Computed
    iteratively with a memo, so deep chains and shared subgraphs are fine. `bounds()` is level
    0; `bounds_at(level)` is public for IMP-02's band. Not finite: `Unbounded`. An empty solid
    has an empty box.
  - Lipschitz: primitives and mesh SDFs 1; min/max and smooth min/max `max(La, Lb)`; offset
    and shell `L_child + L_scalar`; field scalars `L_field · slope` (× 1.5 for smoothstep);
    reported as `max(1, L)`.
  - Tape: SSA lowering per (node, point context), so a subgraph shared under two placements is
    emitted once per placement. Transforms are point ops (world-to-local affine, 13 params
    including the ball radius factor); booleans, offsets, shells and ramps are scalar ops;
    parameters live in a separate buffer; linear-scan allocation (bigger operand first) over
    two register files. R1 needs 5 scalar and 2 point registers. Limit `u16::MAX` registers
    (`TapeTooLarge`).
  - One generic interpreter runs over `f64` and a dual number (value + gradient), so the value
    from `eval_grad` equals `eval` bit for bit. `eval_batch` runs a 64-lane struct-of-arrays
    interpreter in rayon chunks of 512 points. It does the same f64 operations in the same
    order, so it is bit-identical to `eval` for any thread count; it cut R1 from 195 ms to
    54 ms. Small tapes (≤ 16 scalar and 8 point registers) use stack scratch for single-point
    calls.
  - Interval evaluation propagates a ball (similarities map balls to balls exactly).
    Primitives give `f(c) ± r` (1-Lipschitz) widened for rounding; min/max and smooth min
    (monotone) and the other ops use outward-rounded interval arithmetic; the root result is
    intersected with `f(c) ± L·r`. `may_cross` is "the interval contains `iso`" (true for a NaN
    `iso`).
  - Mesh SDF nodes (IMP-03 `MeshSdf`) are included: value `signed`, gradient from the closest
    point, interval `signed(c) ± r` clamped to the band on closed meshes and
    `±(unsigned(c) + r)` on open ones, bounds = mesh box + level below the band (infinite at or
    beyond it). `AMGI` files embed the mesh (`AMGM` bytes + band) and rebuild it on read; the
    hash uses `MeshSdf::content_hash`.
  - `AMGI` v1: magic, version, payload table, nodes, blake3 checksum (32 B). The hash is blake3
    of the same layout with magic `AMGH` and payloads by content hash. Bad magic, version,
    checksum, truncation and trailing bytes are `Encoding` errors.
- **Evidence** (16-thread dev machine; timings in release):
  - Primitives against closed forms written independently (2D trapezoid distance for the
    cone, clamp-based box and cylinder, segment distance for the capsule): 11 primitive
    variants × 10 k points, worst 3.6e-15 mm (limit 1e-12). Placed versions (rotated, scale
    1.75) within 1e-11.
  - Smooth booleans with blend 0 equal min/max bit for bit (5 k points × 3 ops). With blend `k`
    they stay within `k/4` and equal the sharp result where `|a − b| ≥ k`.
  - Interval property test: 1 000 random graphs (primitives including cones and clipped
    half-spaces, scales, smooth booleans, constant and field-driven offsets and shells) ×
    100 boxes (0.001–25 mm), 21 points per box (8 corners, centre, 12 random): 2 100 000
    values, all inside (proptest with 1 000 cases, plus a deterministic re-run that counts).
  - Lipschitz: the same 1 000 graphs × 200 point pairs (steps 1e-4 to 3 mm): worst
    `|Δf| / (L·|Δp|)` = 0.999997.
  - Round trip (proptest, 300 graphs, plus a mesh-SDF graph): bytes, hash, bounds, Lipschitz
    and values are identical. The reference graph's hash (`c9a37851…0e01`) is asserted as a
    constant, so it is equal across runs; it is also equal with 1, 4 and 16 rayon threads, as
    are the `eval_batch` values and the `AMGI` bytes.
  - `finish` rejects a lone half-space and half-space union or difference (`Unbounded`);
    non-uniform scale and shear give `NonUniformScale`; invalid values give `InvalidValue`.
  - fidget 0.5.1 VM (f32): 300 random closed-form graphs × 200 points, worst relative
    difference 3.2e-6 (limit 1e-5, relative to `max(|d|, 1 mm)`); intervals overlap fidget's.
  - Budget: 1 M point evaluations of R1 (100 primitives including cones, sharp and smooth
    booleans, 100 mm box; 299 nodes, 319 ops): criterion `graph_r1/eval_batch_1m` 56.8 ms
    (16 threads). `budget_r1_1m_points` under `AMG_STRICT_TIMING=1`: 53.8 ms (16 threads) and
    76.9 ms (`RAYON_NUM_THREADS=8`); limit 200 ms on 8+ cores. fidget VM on the cone-free
    variant: 479 ms, ours 53.6 ms. Gradients 47 ms per 100 k points, intervals 58 ms per
    100 k boxes.
  - MESH-17 on a graph (sphere minus a through cylinder, 0.25 mm cells): closed and manifold,
    volume within 1 % of the napkin-ring formula.
- **Deviations:** no golden geometry test (IMP-01 produces a field, not geometry; IMP-04 has
  the goldens). `Node` has only the IMP-01 variants plus `MeshSdf` and is `#[non_exhaustive]`.
  The fidget comparison uses fidget's VM (core only; the JIT is IMP-02's benchmark) and graphs
  without cones (branching formula) and half-spaces. Open-mesh `MeshSdf` nodes report L = 1
  although the sign can jump away from the surface (intervals stay conservative; documented on
  `Node::MeshSdf`). The CPU tape allows up to 65 535 registers; the 32-register GPU cap and
  pass splitting are IMP-02's.
- **Leftovers:** (1) IMP-02: the WGSL interpreter can read `Tape` as is; Xform params hold the
  world-to-local affine plus the ball factor. (2) Per-tile tape shortening (design note §4
  step 4) is not done. (3) `cargo fmt --all` fails on Windows in this worktree with "The
  filename or extension is too long" (os error 206); formatting was checked per package.

### 2026-12-01 - IMP-11 Implicit bodies in the timeline (lane C)
- **Landed:**
  - `amg-doc` (S01 Interface changes 2026-12-01): `stub::SdfGraph` → `pub use
    amg_implicit::SdfGraph`; `StubBodyCodec` stores implicit bodies as `AMGI` bytes
    (`write_binary`) and decodes them with `read_binary`; `stub:implicit` still decodes (empty
    solid). Test `crates/amg-doc/tests/implicit_body.rs`.
  - `amg-implicit`: `impl Default for SdfGraph`, the empty solid (two disjoint unit spheres
    intersected; field > 0 everywhere, empty bounds; built once, clones share it). Test
    `default_graph_is_the_empty_solid` in `tests/graph.rs`.
  - `amg-features::implicit` (new module): `ImplicitFeatureError` (S08 variants, `Diagnostic`,
    `From` into `FeatureError`: cancelled → `Cancelled`, invalid values / non-uniform scale /
    unbounded / unsupported input / unresolved face → `InvalidValue` naming the field, the rest
    → `Kernel`), `input_graph`, `emit` (Replace / NewBody with `OutputMode` from `mesh`;
    re-emits the input `Arc` when the hash is unchanged), `emit_created`, `primitive_graph`,
    `PrimitiveParams`, `PlacementParams` and `ImplicitPrimitiveFeature`
    (`implicit.primitive`, version 1). Tests in `src/implicit/tests.rs` (with a test-only
    downstream feature `test.implicit_offset` standing in for IMP-08).
- **Design as built:**
  - `PrimitiveParams` offers the bounded primitives (sphere, box with corner radius, cylinder,
    capsule, cone, torus); every value is a length `Expr`. Sphere, box, cylinder and torus are
    centred on the local origin (box `size` and cylinder `height` are full extents), the cone
    stands on z = 0, the capsule runs `a`–`b`. Values are checked before the graph is built,
    so errors name the user's field (`radius`, `size_y`, `corner_radius`, ...).
  - `PlacementParams { origin, rotation }`: rotation about world X, then Y, then Z, then the
    translation; an identity placement adds no `Xform` node. Not plane-referenced like the
    `solid.*` primitives: implicit primitives have no topology to reference, and a plane input
    would add a dependency for little gain (a later version can add an optional plane).
  - The primitive has no inputs, so its cache key is its evaluated expressions only; parameter
    edits re-run it and its dependents (DOC-03 keys).
- **Evidence** (debug-optimised test build, 16-thread dev machine):
  - Undo/redo: sphere 10 → 12 mm; undo restores graph hash `h0` exactly, redo `h1`; undo of
    the add removes the body and redo restores `h0`
    (`primitive_is_undoable_and_undo_redo_restore_the_exact_graph_hash`).
  - Parametric + cache: two chains (primitive → offset) × 2. Editing the first sphere's
    radius parameter (`SetParamExpr` 10 → 20 mm) computes exactly `[a, xa]` and serves
    `[b, xb]` from the cache; a placement edit does the same; undoing both computes nothing and
    serves all 4 from the cache; the offset sees the new radius (−21 mm at the centre)
    (`editing_a_value_recomputes_it_and_its_dependents_only_and_unchanged_inputs_hit_the_cache`).
    A downstream result with an unchanged hash keeps the input allocation.
  - Serialization: JSON round trip (value-equal and byte-identical re-serialisation, not
    `UnknownFeature`) for all 6 shapes with a rotated placement; `placement` defaults when
    absent.
  - `.amg`: a history document saved with its cache loads and recomputes nothing (0 features
    computed), the graph hashes are equal; saved compact it recomputes `[a, xa, b]` to equal
    hashes. Baked (Direct mode) implicit bodies load with equal hashes, re-save byte-identical
    archives and evaluate to the same graphs. In `amg-doc`, the codec bytes equal
    `write_binary`, decode to the same hash and re-encode bit-exact; a flipped byte or a
    truncated `AMGI` header is a decode error.
  - Geometry: three placed features (translated sphere; cylinder rotated 90° about X and 30°
    about Z; box rotated 45° about Z) against closed forms on 10 000 points each: worst
    1.07e-14 mm. The rotation order is checked on a capsule (X then Z: local +Z → world +X).
  - `cargo nextest run -p amg-implicit -p amg-doc -p amg-features`: 850 passed, 3 skipped
    (pre-existing skips), including every pre-existing `amg-doc` test unchanged.
    `cargo clippy --workspace --all-targets -- -D warnings` and
    `cargo clippy --workspace -- -D warnings` clean.
- **Deviations:** `SdfGraph` keeps `Default` (S01 request said it would lose it) so the
  existing `SdfGraph::default()` callers in amg-ui and amg-features tests compile unchanged; it
  is the empty solid, which is also what `stub:implicit` decodes to. No golden geometry test:
  IMP-11 produces fields, not meshes (IMP-04 has the goldens); the closed-form test covers the
  geometry. `RampParams` and the other `*Params` types are left to the WPs that use them
  (`amg_implicit::RampCurve` has no serde yet; IMP-16). `cargo fmt --all` still fails on
  Windows with os error 206 (IMP-01 leftover); `cargo fmt -p <pkg> --check` passes for every
  workspace package.
- **Leftovers:** (1) `amg_features::implicit::link()` is not yet called from `amg-app` /
  `amg-script` next to `mesh::link()` (other lanes' crates; a one-line addition when IMP-13 /
  the Create panel wires the primitives in). (2) No dialog / UI registration for
  `implicit.primitive` (IMP-08/IMP-15 with UI-05). (3) `amg_doc::cache::estimate_bytes` does
  not count implicit graphs (small without mesh payloads; IMP-08 `from_body` may add it).
  (4) `input_graph` accepts implicit bodies only; IMP-08 adds solid/mesh inputs as `MeshSdf`.

### 2026-12-01 - IMP-02 GPU evaluator and `sample()` (lane C)
- **Landed** in `crates/amg-implicit`: `src/eval/mod.rs` (`SampleRequest`, `SdfBricks`,
  `sample`, the tile → brick → sample pipeline, the CPU engine and the CMP-02 assembly),
  `src/eval/gpu.rs` (`GpuEvaluator`, the GPU tape rewrite, the GPU engine), the shader
  `src/eval/sdf_eval.wgsl`, tests `tests/sample.rs` (plus unit tests in `eval`), bench
  `benches/sample.rs`, test helpers `common::r1_request` and `csg::union_100`. New deps:
  `amg-compute` (foundation layer, allowed by the layering test) and `bytemuck` (workspace,
  already listed; its THIRD_PARTY row now names `amg-implicit`). No new third-party crate; no
  change in another lane's crate. `graph::OpCode::kinds` became `pub(crate)`.
- **Design as built:**
  - One plan for both backends: `origin = bounds.min`, dims rounded up to whole 8³ bricks,
    tiles of 64³ cells (the CMP-02 `TileBox` of `[0, dims)`). Step 1 classifies every tile
    (cell box clipped to the grid) by interval: `lo > band` outside, `hi < −band` inside, else
    keep (NaN keeps). Step 2 classifies the bricks of kept tiles in the CMP-02 candidate order
    (tile root order, then local Morton order). Step 3 samples the 9³ corners of kept bricks.
    The result is a `BrickGrid<f16>` (`CORNERS`, fills `+clamp` / `−clamp`), with
    `set_tile_fill` / `set_fill(Fill1)` for inside tiles and bricks, then `canonicalize`.
  - CPU engine: `SdfGraph::eval_interval` (f64, with the Lipschitz intersection) for the
    boxes and `eval_batch` per brick (729 points), rayon, chunks of 256 bricks with
    cancellation and progress. Values are `f16::from_f64(clamp(d / h))`; bit-identical for
    1/4/16 threads.
  - GPU: one WGSL module, three entry points / pipelines created in `GpuEvaluator::new`
    (`classify`, `sample_bricks`, `eval_points`) through `amg_compute::gpu::Kernel`. A graph
    uploads two buffers: ops as `[code, dst | a << 16, b, param]` and params as f32. The
    interpreter keeps 32 scalar and 16 point registers in private arrays. Its interval
    version propagates balls through transforms like the CPU, primitives give `f(c) ± r`, and
    every op widens by `4e-6 ×` its operand magnitudes (about 32 f32 ulp); the classification
    band gets `1e-5 · (1 + half extent) + 1e-3 · h` on top. There is no Lipschitz
    intersection on the GPU.
  - Rebasing (design note §3.4): coordinates are relative to the request centre. The tape is
    rewritten in f64 before the f32 conversion: a transform that reads the query point gets
    `t + M·c`, and a primitive that reads it reads an extra register that a prologue op fills
    with `q + c`. Which register holds the query point is tracked op by op, because the
    linear-scan allocator reuses point register 0 once the query point is dead.
  - Samples: one thread per output word (two corners, `pack2x16float`, even sample in the low
    half = CMP-02 `F16Packed`), 8 192 bricks per dispatch, up to 4 readbacks in flight. The
    CPU builds the grid from the downloaded words, so `SdfBricks` is a CPU grid for both
    backends (IMP-05 uploads it with `GpuBrickGrid::upload`). `GpuBrickGrid::allocate` is not
    used.
  - `pipelines_created()` counts the evaluator's pipelines (3). `sample` and `eval_points`
    create none, so neither a parameter edit nor a new graph compiles a shader.
- **Evidence** (RTX 5060 Ti on DX12 + FXC, and WARP; 16-thread CPU; optimised test build
  unless noted):
  - GPU vs CPU: 200 random IMP-01 property-test graphs × 10 000 points in their bounds. The
    graphs use every GPU op (sharp and smooth booleans, constant and field-driven offsets and
    shells, clipped half-spaces, cones, scales); empty-solid graphs are skipped. Worst |Δ| =
    2.88e-5 mm (RTX), 3.07e-5 mm (WARP); limit 1e-4 mm. `sample()` on 20 of them plus R1 at
    64 cells: 771 118 common samples, worst |Δ| 2.58e-3 mm, of which at most 4.1e-6 mm is
    beyond the f16 quantisation of the two values. The GPU never prunes a sample the CPU
    keeps, and extra GPU bricks carry the CPU's inside/outside sign. A sphere placed 2 300 mm
    from the origin: worst 1.1e-6 mm (rebasing).
  - Conservative pruning against a dense CPU reference at 128 cells on the longest axis
    (band 2 cells), on R1 seeds 1 and 4, a sphere, a thin torus and 12 random graphs (10 of
    them with a surface), CPU and GPU. Every cell whose 8 corners change sign has all 8
    corners stored (up to 74 168 such cells per graph). Every pruned corner has the reference
    sign and `|d| > band`. CPU samples equal `f16(clamp(d / h))` bit for bit.
  - Budget (release; the `AMG_STRICT_TIMING=1` test and criterion
    `budget/implicit-*-sample-512-*`): R1 seed 1 at 512³ effective (512 × 496 × 400 cells,
    band 2 cells, 48 bricks): GPU 1.72 ms, CPU 3.40 ms. R1 seed 1 is nearly empty, so two
    denser cases are asserted too. R1 seed 24 (the R1 seed with the most surface among seeds
    1–39; 5 679 bricks): GPU 54.8 ms, CPU 272 ms. `union_100` (100 primitives, unions only;
    8 675 bricks): GPU 74.8 ms, CPU 374 ms. Limits: 1 s GPU, 10 s CPU.
  - Parameter edit: sphere r = 10 → 11 → 12.5 mm, then an R1 graph. `pipelines_created()`
    stays 3, and the sample at `x = r` reads ≈ 0 each time (the edit took effect).
  - Determinism: CPU grids have equal `content_hash` for 1/4/16 threads; two GPU runs give
    equal hashes. Mesh SDF graphs: `Gpu` gives `ImplicitError::Gpu`, `Auto` runs on the CPU.
    A cancelled context gives `Cancelled`; bad requests give `InvalidValue`.
  - WARP: `AMG_WGPU_BACKEND=warp AMG_REQUIRE_GPU=1 cargo nextest run -p amg-implicit -E
    'binary(sample)'`: 12/12 pass in 125 s (slowest test 35 s, under CI's 5-minute limit).
  - `cargo nextest run -p amg-implicit`: 57 passed. `cargo clippy --workspace --all-targets
    -- -D warnings` and `cargo clippy --workspace -- -D warnings` are clean (with
    `AMG_VCPKG_INSTALLED` pointing at a Manifold install), and so is `-p amg-implicit
    --features fidget-bench`. `cargo fmt -p <pkg> --check` passes for every package (`--all`
    still hits os error 206 on Windows).
- **Deviations:** `GpuEvaluator::new` takes `&Arc<Gpu>`. `SdfBricks::sample` returns mm.
  The GPU caps tapes at 32 scalar / 16 point registers and, beyond that, falls back (`Auto`)
  or errors (`Gpu`) instead of splitting passes (R1 needs 5 and 2; the random graphs fit).
  Mesh SDF nodes are CPU only until IMP-12 bakes them. No per-tile tape shortening (design
  note §4 step 4): the budget is met without it. No golden geometry test: IMP-02 produces
  sampled fields; IMP-04 adds the mesh goldens.
- **Leftovers:** (1) R1 seed 1 is almost empty (48 bricks at 512³); a denser reference seed
  would make later budgets (IMP-04/IMP-05) more telling. (2) Buffers are allocated per call
  (no pool); the budget does not need one. (3) Pass splitting for very large tapes, if a
  lattice graph ever exceeds the register files (IMP-06). (4) The GPU path downloads the grid;
  a GPU-resident `SdfBricks` for IMP-05 could skip the round trip.

### 2026-12-01 - IMP-04 Dual contouring mesher `to_mesh` (lane C)
- **Landed** in `crates/amg-implicit`: `src/meshing/mod.rs` (`MeshOpts`, `MeshReport`,
  `MeshFallback`, `to_mesh`: sampling, check and fallback, self-intersections, decimation),
  `src/meshing/dc.rs` (the extraction), `src/meshing/table.rs` (marching-cubes patches per
  sign mask and face rules), `src/meshing/qef.rs` (QEF, 3×3 Jacobi); tests `tests/to_mesh.rs`;
  goldens `tests/golden/implicit/to_mesh_*.toml` (7); bench `benches/to_mesh.rs`. Fix in
  `src/graph/real.rs`: the `MeshSdf` gradient on the surface (closest point within 1e-9
  relative of the query) is the closest face's normal; before, it was the direction of a
  ~1e-15 mm vector, i.e. noise, which cut every corner of a `MeshSdf` box by a cell diagonal.
  No new dependency, no change in `amg-mesh` or another crate (S07 needs no Interface-changes
  entry: `analyze`, `extract_isosurface`, `self_intersections`, `decimate` are used as they are).
- **Design as built:**
  - `sample()` over the domain box `[min, min + n·h]` (`n = floor(size / h)` per axis), band
    one cell. Samples beyond `0 ..= n` count as outside, so a surface cut by the bounds is
    capped on the bounds faces. Cells run `-1 ..= n`: the cells of the stored bricks (corner
    signs read straight from the brick data; a pruned brick has no sign change by the IMP-02
    contract) plus the cells straddling the domain faces (signs from per-face tables built
    with one brick lookup per sample). Inside = `value < 0` (the MESH-17 rule).
  - Patches: the marching-cubes contour traced on the cell faces; each crossed edge joins one
    other per face, the cycles are the patches (one vertex each, DMC/MDC). Ambiguous faces
    keep inside corners separated. Table of 256 masks × 64 face-rule sets, built once.
  - **Pinch repair.** A cell whose single patch uses both segments of an ambiguous face meets
    the neighbour across it twice; if the neighbour does the same, the dual edge has 4 faces.
    Before the repair the fuzz fell back in 22 of 756 non-empty cases (2.9 %), every one
    `NonManifold`. For one cell and face at most one of the two rules joins (the two face
    diagonals would need disjoint paths across the rest of the cube surface; the unit test
    checks all 256 × 64 × 6 cases), so flipping a face both cells join un-joins it on both
    sides and keeps the surface closed. Flips repeat (≤ 16 rounds) while a flip makes a new
    pinch; whatever is left goes to the MESH-02 check and the fallback.
  - Edge crossings: linear interpolation of the samples, then 2 regula-falsi steps with
    `eval_batch` (f64 tape), normal from `eval_grad` (the edge axis if the gradient is zero or
    not finite). Edges to a forced sample cross at their in-domain end with the outward axis
    as normal (flat caps).
  - Vertex: QEF `Σ (n·(x − p))²` around the mass point, eigenvalues below 0.1² of the largest
    dropped (singular-value truncation 0.1), clamped into the cell, then into the domain box;
    `sharp_features = false` uses the mass point. Quads per crossed edge, outward, split along
    the shorter diagonal. Every step is a parallel map over arrays sorted by cell key, merged
    in order, so the output does not depend on the thread count.
  - Check: MESH-02 `analyze`; not closed / manifold / oriented (or inverted) → MESH-17 with the
    same lattice (bounds = domain box, 2 projection steps), and `MeshReport::fallback` says why.
  - Self-intersections: MESH-19 on a `MeshSpatial` of the output; vertices of intersecting
    triangles move to their mass points once, then a recount (reported). Not after a fallback
    (no mass points).
  - Decimation: MESH-07 `MaxError(t)` (feature angle 45°, no group or attribute
    preservation). MESH-07's bound is an RMS per collapse and accumulates (the decimated r = 10
    sphere at the default tolerance of 0.25 mm was 0.63 mm off, as MESH-10 also found), so a
    result is accepted only if it is watertight, inside the bounds (≤ 1e-6 cell, then clamped),
    within `t` of the level set (`|f|` at vertices, edge midpoints and centroids off the caps;
    for blends and other distance bounds `|f|` can underestimate) and has no more
    self-intersections than before; `t`, `t/2`, `t/4`, else the raw mesh.
- **Evidence** (16-thread dev machine, RTX 5060 Ti; optimised test build):
  - Fuzz (`fuzz_1000_random_graphs_are_watertight_with_rare_fallback`): 1 329 graphs, the
    first 1 000 with a non-empty mesh counted: 605 random CSGs with every IMP-01 op (2–11
    primitives, 16–40 cells across), 170 of them cut by bounds inside their box, 225
    grid-aligned unions / differences / intersections of spheres, boxes and cylinders with
    integer sizes at cell 1 and integer bounds (surfaces through grid points, faces on grid
    planes and on the bounds). Every output closed, manifold, oriented, outward and inside the
    bounds. **MESH-17 fallback: 0 of 1 000** (limit 10); 144 faces flipped by the pinch repair.
    34 outputs keep self-intersections after the relaxation (reported in `MeshReport`).
  - Primitive corpus (`primitive_corpus_has_no_self_intersections`): sphere, box, rounded box,
    cylinder, capsule, cone, cone with apex, torus; each plain at 0.5 mm, rotated and shifted at
    0.5 and 0.31 mm, raw and decimated (48 meshes): **0 self-intersections** (MESH-19 recount).
    Before the relaxation the cones had up to 18 pairs and the rotated box 3.
  - Hausdorff to analytic (two-sided; mesh → surface by the exact SDF at corners, edge
    midpoints, centroids and 4 interior points per triangle; surface → mesh from 20 000 surface
    points): sphere r 10 at 0.5 mm 0.0083 mm = **0.017 cell**, off-grid at 0.37 mm 0.013 cell;
    torus 10/3 at 0.5 mm 0.0199 mm = **0.040 cell**, at 0.3 mm 0.024 cell (limit 0.1 cell).
    Default decimation (0.25 mm): 14 940 → 454 triangles (accepted at `t/4`), 0.128 mm = 0.26
    cell, asserted ≤ the tolerance.
  - 20 mm box at 0.5 mm (`box_20mm_at_half_mm_keeps_edges_and_corners`; on the grid, shifted
    by (0.137, −0.291, 0.053) mm and by half a cell; raw and decimated): nearest vertex to
    every corner ≤ 9.3e-15 mm, edge points (201 per edge) to the mesh ≤ 1.1e-14 mm (limit
    0.01 mm); volume 8 000 mm³ within 1e-6; decimated to 22 triangles.
  - Box via `MeshSdf` of a 12-triangle cube (shifted off the grid): corners 3.1e-15 mm raw,
    5.0e-15 mm decimated (44 triangles), edges ≤ 5.4e-15 mm (limit 0.02 mm).
  - Goldens (`tests/golden/implicit/`): sphere raw (with its Hausdorff asserted) and decimated,
    torus raw (Hausdorff asserted), off-grid box, napkin ring (Euler 0), smooth union, sphere
    clipped by the bounds at z = 0 (volume, area, bbox, counts, Euler).
  - Thread counts: a random CSG, R1 seed 24 and a torus at 48 cells across, default options:
    bit-identical positions and triangles for 1/4/16 rayon threads.
  - GPU (`gpu_sampling_meshes_like_the_cpu`, `Backend::Gpu`): sphere and a random CSG give the
    same triangle counts as the CPU and a Hausdorff of 2.2e-3 / 1.2e-3 mm to the CPU mesh.
  - Bench (`benches/to_mesh.rs`, criterion, release, CPU sampling, machine shared with
    another worker): sphere r 10 at 0.1 mm (3 819 bricks, 377 k triangles) raw 174 ms,
    default decimation 3.00 s; `union_100` at 0.25 mm (16 466 bricks, 1.54 M triangles) raw
    2.51 s, decimated 23.5 s; R1 seed 24 at 0.2 mm (6 012 bricks, 572 k triangles) raw
    0.98 s, decimated 9.2 s. Decimation (single-threaded MESH-07, up to three tries, each
    with a MESH-02 and a MESH-19 pass) dominates.
  - `cargo nextest run -p amg-implicit`: 82 passed (15 in `to_mesh`, 10 `meshing` unit
    tests). `cargo clippy --workspace --all-targets -- -D warnings`, `cargo clippy --workspace -- -D warnings` and `-p
    amg-implicit --all-targets --features fidget-bench` are clean; `cargo fmt -p <pkg>
    --check` passes for every package (`--all` still hits os error 206 on Windows).
- **Deviations:** additive API (`MeshOpts::new`, `MeshFallback::NotOriented` and
  `#[non_exhaustive]`, four extra `MeshReport` fields, `SECANT_STEPS`; Interfaces updated). The
  decimation acceptance test and its `t/2`, `t/4` ladder go beyond the spec's "optional MESH-07
  decimation": without them the default tolerance gave a mesh 1.26 cells off. The `MeshSdf`
  gradient fix touches IMP-01 code in the same crate. No fuzz case falls back any more, so the
  fallback path is tested through a private hook that forces it
  (`fallback_path_gives_a_watertight_mesh_and_says_why`: watertight, reason set, sphere volume
  within 3 %) and the reason mapping on open, non-manifold and misoriented meshes.
- **Leftovers:** (1) Rotated boxes: a sharp edge whose QEF point lies outside the cell is
  clamped (spec: clamped to the cell), so a box rotated (0.3, −0.2, 0.5) rad keeps corners
  within 0.099 mm and edges within 0.22 mm at 0.5 mm cells (asserted ≤ 0.25 mm); a cell-local
  constrained QEF or neighbour-cell vertex placement (Schaefer–Warren MDC clustering) would
  tighten it. (2) The self-intersection relaxation is one pass; 3.4 % of the fuzz outputs keep
  some (the count is reported). (3) The GPU path still downloads `SdfBricks`; the mesher reads
  the CPU grid. (4) No vision budget for meshing alone; IMP-06 (R2 < 30 s) and IMP-15 (R3
  < 45 s) will time it inside their pipelines. (5) Decimation is ~10× the extraction on big
  meshes (above); for R2 the MESH-10 chunked parallel decimation pattern (or a cheaper first
  tolerance) is the obvious lever.

### 2026-12-02 - IMP-06 Lattices (lane C)
- **Landed** in `crates/amg-implicit`: `src/lattice/` (`mod.rs` types and constructors,
  `tpms.rs` formulas / distance estimate / Lipschitz constants, `strut.rs` built-in cells and
  the exact periodic skeleton distance, `beams.rs` round cones and the beam grid,
  `periodic.rs` `BeamGraph::from_periodic`); `Node::Lattice` and `Node::InBody` in
  `src/graph/mod.rs` (validation, bounds, Lipschitz, a shared `Node::remap` now used by
  `import` and `finish`), tape ops `Tpms`, `Strut`, `Beams`, `MeshUnsigned` in
  `src/graph/tape.rs` (value, batch, gradient and interval interpreters; `Real::ext_fn` in
  `real.rs`), `AMGI` tags 6 / 7 in `src/graph/codec.rs`, the GPU op table (`eval/gpu.rs`,
  lattice ops unsupported). Tests `tests/lattice.rs` (22, 2 of them ignored measurements; unit tests in `tpms.rs`),
  `common::r2_lattice_bracket`; goldens `tests/golden/implicit/lattice_*.toml` (14); bench
  `benches/lattice.rs`. No new dependency, no change outside `amg-implicit`.
- **Design as built:**
  - TPMS: `u = k ⊙ p` (`k = 2π / cell`) in the lattice frame. Near the surface (first-order
    `|d₁| < 0.5 / k_max`, blended by a smoothstep up to `0.8 / k_max`) the gyroid, Schwarz P
    and diamond use the distance to the foot of 4 damped Newton steps (step ≤ `0.8 / k_max`):
    the first-order `f / |∇f|` made 1.6 mm walls in a 10 mm cell 8–16 % thin, the Newton foot
    reads within 1.5 %. Neovius and Lidinoid stay first order (their Newton foot jumps between
    sheets near critical points: slopes > 100). Gradient floor 0.9 × the smallest surface
    gradient; clamp ±1.5 / k_min. Lipschitz bounds (cubic cells, measured on 3 M random pairs
    plus local refinement, ~15 % margin): gyroid 2.75, Schwarz P 2.45, diamond 3.05, Neovius
    10.5, Lidinoid 18.5; anisotropic cells × (k_max / k_min)² (measured ≤ 1.24 × that).
    Intervals: `v(c) ± L·r` clipped to the clamp. Gradients (mesher normals) by central
    differences of the f64 value (`Real::ext_fn`), values bit-identical to `eval`.
  - Struts: params hold the beams in mm; the own cell's beams give `d`, every neighbour cell
    whose box is closer than `d` is searched (≤ 16 rings), so the value is the exact distance
    to the infinite skeleton. Constant diameter: `SubC(t/2)`; field-driven:
    `skeleton − ramp/2` (L = 1 + L_field/2).
  - Beams: Quilez's exact round cone (a ball when one end ball contains the other), balls of
    `ball_radius` at the nodes, binned into a uniform grid (≈ one cone per cell, ≤ 256 per
    axis); queries search Chebyshev rings until the unvisited cells are farther than the best
    value (exact, any query point).
  - `from_periodic`: cells overlapping the bounds in the lattice frame, nodes merged on a
    2⁻²⁰-cell key, beams deduplicated by node pair, region values in one `values` batch,
    crossing beams bisected in parallel (keep the inside end, so every kept end has `d ≤ 0`),
    unused nodes dropped; deterministic order; progress + cancel through the `JobCtx`.
  - `InBody`: `min(max(L, s), skin, regions)`, skin `max(s, −(s + t))` (the inside shell op);
    with open faces `max(skin, d_closed − d_open)` (unsigned distances to the closed and open
    face sub-meshes, built in lowering with band `2·max(t, distance) + 1`); all faces open = no
    skin. Region `max(d_faces − distance, s)`. Bounds = the body's.
- **Evidence** (16-thread dev machine; optimised test build unless noted):
  - Done-when 1 (`tpms_network_at_zero_offset_fills_half_the_volume`, 1e6 samples over
    3 × 3 × 3 cells, rotated frame): gyroid 0.50016, Schwarz P 0.50008, diamond 0.50058
    (limit 0.5 ± 0.005); `NetworkInverse` never overlaps `Network`.
  - Done-when 2 (`tpms_sheet_wall_thickness_on_the_mesh`, MESH-11 CPU, 9 rays, vertices ≥ a
    wall + 2 cells from the cut faces): 1.6 mm target, 10 mm cell, 0.08 mm mesh cells (tol 5 %
    = 1 cell): gyroid median 1.5805 (p5 1.5766, p95 1.5911), Schwarz P 1.5762, diamond 1.5836,
    100 % of vertices within tolerance. Neovius and Lidinoid, 1.0 mm in a 20 mm cell at 0.1 mm
    (tol 1 cell): 1.0102 and 0.9787, 100 % within. (In a 10 mm cell the first-order Lidinoid
    reads 0.919, 60 % within 1 cell; Neovius at 1.6 mm / 10 mm reads 1.686, +5.3 %.)
  - Done-when 3 (`strut_lattice_matches_explicit_capsules`; 5 mm cell, 1.0 mm struts,
    10 mm box off the grid, rotated frame for 3 cells): value = brute-force min over explicit
    capsules within 1e-12 mm (3 000 points per cell); meshed volume (raw, 0.1 mm) vs a
    1e6-sample Monte Carlo of the explicit capsule union ∩ box: cubic 0.54 %, BCC 0.07 %,
    FCC 0.10 %, octet 0.27 %, Kelvin 0.30 %, diamond 0.05 % (limit 1 %).
  - Done-when 4 (`from_periodic_gives_the_analytic_beam_count_on_a_cell_aligned_box`):
    3 × 2 × 2, 1 × 1 × 1 and 2 × 3 × 1 cells of 4 mm, all 6 cells equal the closed forms
    (e.g. 3 × 2 × 2: cubic 75, BCC 96, FCC 208, octet 352, Kelvin 352, diamond 192), every
    end has `d ≤ 1e-4`, no repeated beam, no unused node. Sphere clip in a rotated lattice
    (`from_periodic_clips_at_the_region_boundary`): every end `d ≤ 0`, cut ends within
    4.9e-5–9.5e-5 mm of the surface, beams ≥ 1e-3 mm, equal content hash on a rerun; the
    clipped octet graph meshes watertight.
  - Done-when 5 (`budget_r2_lattice_bracket_pipeline`, `AMG_STRICT_TIMING=1`, release, CPU
    sampling, raw extraction): R2 at 0.2 mm in **15.5 s** (limit 30 s): 62 744 bricks,
    13.86 M triangles, 6.93 M vertices, closed, manifold, oriented, no fallback, no pinch
    flips, 64 self-intersecting pairs left (reported). Sampling alone 1.21 s. Quarter-scale
    R2 through the default options is watertight in every test run.
  - Done-when 6 (`goldens`): `lattice_strut_{cubic,bcc,fcc,octet,kelvin,diamond}`,
    `lattice_tpms_{gyroid,schwarzp,diamond,neovius,lidinoid}_sheet`,
    `lattice_tpms_gyroid_network` (volume 862.5 of 1 728 mm³ = 0.499), `lattice_beams`,
    `lattice_in_body_skin`; all watertight, no fallback.
  - Exactness and properties: round cone vs a ternary search over the ball family 8.9e-15 mm
    (20 000 cases); beam graphs (150 tapered beams, with and without balls, rotated) equal the
    brute force bit for bit; interval evaluation conservative on 15 lattice graphs (every
    kind, field-driven sheet / strut / skin, the skin graph) × 400 boxes × 21 points; Lipschitz
    ratios ≤ 1 on all of them and on 30 TPMS variants (anisotropic and rotated);
    `eval_batch` / `eval_grad` values equal `eval` bit for bit; meshes bit-identical for 1 and
    4 threads; `AMGI` round trip byte-identical with equal hashes and values, every parameter
    changes the hash; GPU (`gpu_backend_falls_back_to_the_cpu_for_lattices`, RTX 5060 Ti):
    `supports` false, `Auto` samples on the CPU, `Gpu` errors.
  - `InBody` skin graph (20 mm cube mesh, 6 groups, 1.5 mm skin, top open, 3 mm region on −x):
    point checks for skin, open top, the bisector at the top edge and the region; Lipschitz 2
    holds; meshed watertight, 3 066 mm³.
  - `cargo nextest run -p amg-implicit`: 104 passed, 2 skipped (the ignored measurements).
    `cargo clippy --workspace --all-targets -- -D warnings`, `cargo clippy --workspace -- -D
    warnings` (with `AMG_VCPKG_INSTALLED`) and `-p amg-implicit --all-targets --features
    fidget-bench` clean; `cargo fmt -p amg-implicit --check` passes (`--all` still hits
    os error 206 on Windows).
- **Meshing cost / IMP-04 follow-up: needed.** Half-scale R2 (1.73 M triangles): raw 1.38 s,
  default options 18.2 s, and MESH-07 decimation was rejected at all three tolerances (the
  raw mesh was kept), so decimation costs 13× and gains nothing on lattices. Full R2 with
  default options would take minutes. The R2 budget is met with `decimate_tolerance: None`;
  IMP-13 / IMP-15 should mesh lattices raw until IMP-04 gets a cheaper, chunked decimation
  that passes its acceptance test on thin walls (new WP suggested).
- **Deviations:** `LatticeNode` has no `map` field yet (IMP-09) and is #[non_exhaustive] with
  constructors. Network modes read `thickness` as the level offset `c`. TPMS distance is the
  Newton foot near the surface (gyroid, P, diamond), not the design note's first order (which
  missed the 5 % wall tolerance). Field-driven strut diameters use `skeleton − r(p)` rather
  than per-node radii (IMP-16). `InBody` face groups need a direct `MeshSdf` body node.
  Lattice ops have no GPU path.
- **Leftovers:** (1) IMP-04 follow-up above (decimation of lattice meshes). (2) GPU ops for
  TPMS / struts / beams (sampling is 1.2 s of R2's 15.5 s, so not urgent). (3) Neovius and
  Lidinoid walls are first order (accurate for walls ≤ ~5 % of the cell). (4) Sub-meshes for
  open faces and solid regions are rebuilt (BVH + winding) every time a graph is finished or
  decoded. (5) The R2 mesh keeps 64 self-intersecting pairs after the one relaxation pass
  (IMP-04 leftover 2).

### 2026-12-02 - IMP-13 Implicit display and export plumbing (lane C)
- **Landed:**
  - `amg-features::implicit` (`src/implicit/export.rs`): `ExportQuality { Draft, Normal, Fine }`
    (`cell_size()` 0.4 / 0.2 / 0.1 mm, `from_surface_deviation`), `mesh_for_export` (S08
    signature), plus `cached_mesh(g, cell, MeshPurpose, ctx)`, `MeshPurpose { Export, Display }`,
    `MeshCache` (`shared()`, `new(budget)`, `get`, `get_or_mesh`, `stats`, `clear`),
    `MeshCacheStats`, `SHARED_BUDGET` (512 MiB). Key = (graph hash, cell size bits, purpose); LRU
    by bytes; a cancelled or failed run stores nothing; the empty solid gives an empty mesh.
  - `amg-features::implicit` (`src/implicit/dialog.rs`): the `implicit.primitive` generic dialog
    (UI-05; shape chooser, per-shape values, Placement group), command
    `feature.implicit.primitive` in Design > Solid > Create (dropdown), so implicit bodies can
    be made in the app (IMP-11 leftover 2, for the primitive only).
  - `amg-ui::implicit` (new module, registered as UI module `implicit`): `ImplicitTessellator`
    (`depends_on_quality() = true`, no edges, closed) and `display_cell_size`.
  - `amg-features::io::export` (IO lane, additive, S12 Interface changes 2026-12-02): implicit
    bodies export through `mesh_for_export` instead of `UnsupportedBody`.
  - `amg-ui/src/lib.rs`: `pub mod implicit;`; `icons::cmd::FEATURE_SET` gains
    `IMPLICIT_PRIMITIVE` (`assets/icons/cmd/implicit-primitive.svg`) (S11 Interface changes
    2026-12-02).
  - Tests: `crates/amg-features/tests/implicit_export.rs` (5), dialog unit tests (2),
    `crates/amg-ui/tests/implicit_display.rs` (4, one kittest), `implicit::tests` (1).
- **Design as built:**
  - Export meshes use `MeshOpts::new(cell)` (sharp features, decimated to half a cell, IMP-04
    acceptance ladder). Display meshes skip the decimation (it is ~10x the extraction): raw DC,
    flat shaded (smooth vertex normals would round the sharp edges the QEF keeps), CPU sampling.
  - Display cell: the export cell of the matching quality (Preview 0.4, Normal 0.2, Fine 0.1 mm)
    clamped to 32..96 / 64..192 / 128..384 cells on the longest side of the graph bounds, so
    tiny bodies keep a shape and big ones stay interactive.
  - Non-blocking / latest-wins / busy feedback come from the scene adapter as it is: the
    tessellator runs in its "Display body" job (the status-bar activity indicator shows it after
    the grace), a new geometry cancels the pending job, and quality changes re-run only
    quality-dependent bodies. Dialog previews show at Preview quality.
  - Export quality of an implicit body follows its `ExportRefinement` (Low → Draft, Medium →
    Normal, High → Fine; Medium when none is set). No `ExportPrep` field was added.
- **Evidence** (debug-optimised test build, 16-thread dev machine, shared with another worker):
  - DW1: torus 15/4 through `SceneAdapter` + `UiRegistry::build()` tessellators: Preview 0.4 mm
    41 648 triangles, Normal 0.2 mm 169 024, Fine 0.1 mm 680 704; all closed, bounds within one
    cell of the analytic box, worst |d| at vertices 9.7e-3 / 2.5e-3 / 6.5e-4 mm. `change_quality`
    takes 52 / 17 µs on the UI thread, the jobs 158 / 370 ms. Latest-wins: three graphs pushed at
    Fine, slowest `handle_events` 80 µs, 2 jobs superseded, the last graph shown (z within a
    cell). Kittest: the Implicit Primitive dialog (Shape, Radius, Origin X, Rotation Z shown)
    commits a torus 40/12; at Fine it is displayed after 1.25 s (744 624 triangles), slowest UI
    frame 2.3 ms, the status bar showed "Display body".
  - DW2: torus 10/3 at Normal: first `mesh_for_export` 459 ms (1 592 triangles after
    decimation), worst of 1 000 repeated calls 1.1 µs (same `Arc`), a separately built equal
    graph 0.2 µs (same `Arc`); Draft and the display mesh are separate entries.
  - DW3: sphere r 10 + torus 12/3 (rotated, moved) via `scene_from_document` → IO-11 3MF with
    `ValidityPolicy::Require` → strict IO-02 import: Draft 268 + 986 and Normal 1 080 + 1 744
    triangles written and read back with equal counts, both watertight (MESH-02) before and
    after; `check_export` valid; the scene holds the cached `Arc`s.
  - Gates: `cargo nextest run -p amg-implicit -p amg-features -p amg-ui --features
    amg-ui/testing`: 1 234 tests, all pass (3 pre-existing skips) after the pictogram was added
    (the first run failed only `command_icons`, which wants a UI-24 pictogram for every
    command); amg-ui alone 594 passed. `cargo clippy --workspace --all-targets -- -D warnings`
    and `cargo clippy --workspace -- -D warnings` clean (with `AMG_VCPKG_INSTALLED` pointing at
    a Manifold install). `cargo fmt -p <pkg> --check` passes (`--all` still hits os error 206).
- **Deviations:** `mesh_for_export` / `ExportQuality` live in `amg_features::implicit` as the
  Interfaces say; the extra `cached_mesh` / `MeshCache` / `MeshPurpose` are additive. The
  `implicit.primitive` dialog was not in the WP title; it was needed so implicit bodies can be
  created and seen in `cargo app`. Display runs on the CPU (no `Gpu` reaches a tessellator job).
- **Leftovers:** (1) The app always displays at Normal (the framework has no quality setting
  yet; Fine is reachable through `SceneAdapter::change_quality`). (2) GPU sampling for display
  (a `GpuEvaluator` in the tessellator) and the IMP-05 ray-march layer as the editing display.
  (3) Concurrent requests for the same uncached key both mesh (the second insert wins); a
  per-key in-flight table would avoid the double work. (4) `scene_from_document` meshes an
  implicit body before checking that it has a placement in the selection (wasted work only for
  component selections without it). (5) A very large body at Fine export (0.1 mm) is not capped.

### 2026-12-02 - IMP-12 Sampled grids (lane C)
- **Landed** in `crates/amg-implicit`: `src/grid.rs` (`SampledGrid`, `GridKind`, `bake`,
  `bake_mesh` with its `MeshEngine`, `from_dense`, value / gradient / interval, `AMGG`
  encoding, GPU words and params, `SdfGraph::with_baked_meshes`); `Node::Grid` in
  `src/graph/mod.rs` (validation, Lipschitz, `level_bounds`); `OpCode::Grid` and
  `Tape::grids` in `src/graph/tape.rs` (value, batch, gradient, interval); `AMGI` tag 8 in
  `src/graph/codec.rs`; GPU opcode 19 with the grid buffer at binding 5 (`eval/gpu.rs`,
  `eval/sdf_eval.wgsl`); `MeshSdf::unsigned_within` (crate-private) in `src/sdf.rs`;
  `SdfBricks::into_parts` and crate-private reuse of `eval::run` / `Plan` in
  `src/eval/mod.rs`. Tests `tests/grid.rs` (17); goldens
  `tests/golden/implicit/grid_baked_torus_h05.toml`, `grid_dense_sphere_h05.toml`; bench
  `benches/grid.rs`. No new dependency, no change outside `amg-implicit`.
- **Design as built:**
  - Storage: CMP-02 `BrickGrid<f16>` with corner layout, value = offset + scale · stored.
    Distance grids store `d / h` (clamp ±band / h, ≤ 60000); scalar grids are normalised to
    [−1, 1] over the value range. Pruned bricks are fills (±clamp) from the IMP-02 pipeline.
  - Outside the box: distance grids return `max(v(pc), face_lo + |p − pc|)` (`pc` the closest
    box point, `face_lo` the smallest value on the box faces), so the field is continuous,
    bounded (graph bounds stay finite) and `L = max(L_grid, 1)`. Scalar grids repeat the
    boundary value (unbounded as solids; meant as field drivers).
  - Lipschitz bound from the data: `scale / h · max over cells of √(mx² + my² + mz²)` (mx the
    largest corner difference along x in the cell), × (1 + 1e-9). For exact distance data it
    can reach √3 (dense sphere: 1.732); the baked torus gives 1.189.
  - Intervals: a per-brick-coordinate range table (stored min/max or the fill); the union over
    the bricks a ball touches (≤ 4096 on the CPU, ≤ 512 on the GPU, else the global range),
    plus the distance extension outside the box, intersected with `v(c) ± L·r`, widened.
  - Mesh bake (`bake_mesh`): per brick the unsigned distance with a radius cap, samples joined
    by union-find when `max(d₁, d₂) > h` (the empty ball between them carries the sign; closed
    meshes only), one winding query per component at its farthest sample. Open meshes query
    every sample. Same content hash as `bake` of the `MeshSdf` (tested on 5 shapes).
  - Pruning: a box is filled when `!may_cross(b, ±t)` and its centre is beyond
    `t = clamp·h·(1 − 2⁻²⁰)`.
  - Hash: blake3 of the canonical stream (per brick coordinate 0 / 1 / 2 + stored bricks) with
    origin, h, cells, kind, scale, offset and band; equal for 1 / 4 / 16 threads.
  - GPU: per grid a header `[bx, by, bz, index_off, data_off, fill0, fill1, 0]`, then
    `[slot, packed f16 range]` per brick coordinate, then 365 words per stored brick. The op
    carries 15 f32 params (origin rebased to the tape centre in f64, 1/h, cells, scale, offset,
    kind, h, L, range, face_lo). No new pipeline (`pipelines_created` stays 3).
- **Done-when 1 amended (coordinator, 2026-12-02).** The literal "≤ 0.5 h everywhere in the
  band" is not reachable with corner samples and trilinear interpolation: for a 1-Lipschitz
  field the error reaches 0.5 h on a ridge, 0.71 h on a tube axis and 0.87 h (√3/2) at a point
  of the medial axis, and features thinner than a cell are lost. Amended criterion: exact at
  the samples (f16), ≤ √3/2 h everywhere in the band, ≤ 0.5 h at ≥ 99.9 % of band points, and
  the surface error (|d| < h) reported. Measured (h = diag / 128, band 4 h, 10 000
  near-surface + 2 000 box points per model):
  - Corpus, all 56 committed watertight models ≤ 120 k faces: 597 705 band points, worst
    0.679 h, 481 (0.08 %) over 0.5 h; at the surface 276 529 points, worst 0.544 h, 18 over
    0.5 h. The surface cases are cells whose 8 exact corner values share one sign while the
    surface passes through them (slots and walls thinner than a cell; e.g. thingi10k-1181082,
    -94016, -458128, -85799, -49377). The bake is exact at the samples (worst 9.8e-4 h, f16).
  - Synthetic (icosphere, displaced sphere, torus, torus knot, box with holes; diag / 64 and
    diag / 160): 106 407 points, worst 0.641 h (torus knot medial axis), surface worst 0.366 h;
    smooth solids ≤ 0.26 h.
  - `with_baked_meshes` on a mesh ∪ sphere graph at h 0.4: worst 0.087 h at the surface.
- **Done-when 2:** proptest (400 cases × 25 boxes × 21 points) over dense scalar noise grids,
  a dense sphere distance grid and the baked torus, with boxes inside, across and outside the
  grid; plus a deterministic run over the grids and 4 graphs (grid ∪ box smooth, rotated and
  scaled grid minus cylinder, grid-driven offset): 252 000 values, all inside their intervals.
  Finite differences: worst |Δf| / (L |Δp|) = 0.865 over 8 fields.
- **Done-when 3:** 1 003 520-tri sphere (r = 50 mm) at 0.25 mm, band 1 mm, release build:
  test best of 3 1.73 s, criterion 1.96 s (1.83–2.10 s); 21 259 bricks, 32.2 MB. The
  generic `bake` of the same `MeshSdf` takes 7.46 s.
- **Done-when 4:** RTX 5060 Ti (DX12), 5 graphs (baked torus, grid ∪ box, transformed grid −
  cylinder, grid-driven offset, `with_baked_meshes` of box-with-holes ∩ sphere): GPU
  `eval_points` vs CPU `eval` worst 9.7e-6 mm; `sample()` at 64³: 786 655 common samples,
  worst 9.2e-4 mm, at most 1.2e-6 mm beyond the f16 quantisation of both (≤ 1e-4 mm); the GPU
  keeps the same bricks as the CPU and never prunes a CPU sample. A grid graph sampled at
  512³: GPU 0.52 s, CPU 1.27 s (criterion).
- **Goldens:** the baked torus (volume 1750.6 mm³; the polygonal input is smaller than the
  analytic 1776.5) and the dense sphere (within 1 % of 4/3 π 8³), meshed raw at h 0.5,
  watertight.
- **Busy feedback:** baking takes about 2 s on 1 M triangles (more on the generic path); it
  only runs through `JobCtx` (progress, cancel tested). Running it as a UI job with a spinner
  belongs to the callers (IMP-15 / IMP-08 / GEN-07); no UI was added here.
- **Deviations:** `from_dense` takes `kind: GridKind` (the S14 choice, see Interface changes).
  `SampledGrid` lives in `amg_implicit::grid`, not `sdf`. Done-when 1 amended (above). Scalar
  grids have no bounds as solids. The GPU interval of a ball touching > 512 bricks uses the
  global range (looser, still conservative).
- **Leftovers:** (1) Computing the shared apron samples once per brick would cut the mesh bake
  by about 1.4×. (2) Scalar grids are stored densely (fills only where constant). (3) A bake
  that bounds the interpolation error (tricubic, or finer h near medial axes) if 0.5 h must
  hold everywhere. (4) `with_baked_meshes` picks the box per mesh; an explicit region option
  would help with very large meshes.

### 2026-12-02 - IMP-16 Fields and grading (lane C)
- **Landed** in `crates/amg-implicit`: `src/field.rs` (`FieldNode`, `FieldExpr` lexer,
  recursive-descent parser with byte spans and constant folding, postfix evaluator generic over
  f64 / value+gradient / interval / interval+interval-gradient, the interval Lipschitz bound,
  canonical `Display`; `GrayImage` and the crate-private `ImageField`); `Node::Field` in
  `src/graph/mod.rs` (children, remap, validation, Lipschitz, bounds, `finish_field`,
  `Scalar::range`, serde on `Ramp` / `RampCurve`); `OpCode::{FieldExpr, Image}` and
  `Tape::exprs` in `src/graph/tape.rs` (value, batch, gradient, interval); `AMGI` tag 9 in
  `src/graph/codec.rs`; the GPU op table (`eval/gpu.rs`: both ops CPU only);
  `BeamGraph::graded` in `src/lattice/mod.rs`. Tests `tests/field.rs` (11, 1 of them an ignored
  measurement; 3 unit tests in `field.rs`); goldens `tests/golden/implicit/field_*.toml` (6).
  No new dependency, no change outside `amg-implicit`.
- **Design as built:**
  - Field kinds: `Distance { sdf }` = `|d|` (lowered to `ShellC [0, 0]`, so it runs on the
    GPU; L = the node's), `Expr` (CPU), `Image` (CPU), `Grid` (`OpCode::Grid`, GPU). A field
    is evaluated at the user's point in the user's frame (IMP-01 semantics); features place
    them in the world frame.
  - Expression Lipschitz bound: forward-mode interval arithmetic on the gradient
    (`IGrad`: interval value + 3 interval partials; `min`/`max`/`abs` take the hull at ties,
    `hypot` uses `|∂h| ≤ √(a'² + b'²)`), `L = √Σ mag(∂ᵢ)²`. Without a domain: one box = all of
    space (finite for linear / trigonometric expressions, e.g. `0.5 + z/40` → 0.025 exactly).
    With a domain the point is clamped into it (1-Lipschitz), and `L` is the smaller of the
    whole-box bound and the largest bound over 8³ sub-boxes. Unprovable (`x*y` without a
    domain, `sqrt`/`/` touching 0, `tan` poles) is ∞ and refused by `GraphBuilder::add` with a
    hint (`hypot(x, y)` for `√(x² + y²)`). Intervals: outward rounding for `+ − * /`, a
    relative 1e-14 widening for libm functions, exact range reduction for `sin`/`cos`, `0·∞ = 0`
    on bounds, unknown (whole line) on any NaN.
  - Image: `u = x·(w/size_x) + (w/2 − ½)`, `v = (h/2 − ½) − y·(h/size_y)` in the plane frame
    (pixel centres land on integers, so axis-aligned 1 mm pixels are exact), bilinear, clamped.
    L = max over cells of `√((Δx/pₓ)² + (Δy/p_y)²)` with Δ the largest neighbour difference of
    the cell per axis; interval = pixel range ∩ `v(c) ± L·r`.
  - Hash / `AMGI`: expressions are stored as their canonical text (equal programs give equal
    bytes: `2*x + 1` and ` (1+1) * x+1 ` hash equally) plus the domain; images as pixels
    (file) or their content hash (hash input); grids as tag 8.
  - Graded struts: `BeamGraph::graded` sets `r = ramp.apply(field(node)) / 2` at every beam end
    from one `values` batch (the IMP-15 path: `from_periodic` with a placeholder constant, then
    `graded`, then `LatticeKind::Beams`). The periodic `Strut` node keeps
    `skeleton − ramp(field(p))/2` (per-node radii there would need field values at points other
    than the query inside the tape).
- **Evidence** (16-thread dev machine; optimised test build unless noted):
  - Done-when 1 (`graded_gyroid_wall_thickness_follows_the_ramp`): gyroid sheet, 10 mm cell,
    `t = ramp(z)`, 0.5 → 1.5 mm over z ∈ [0, 40] (expression field `z`), 10 × 10 mm column;
    each 5 mm slab meshed raw with 2 mm margins at h = t_mid / 12 (0.047–0.120 mm), MESH-11 on
    vertices inside the slab ≥ 1.5 mm + 2 cells from the side faces, ratio measured / t(z):
    slab medians 1.0002, 1.0000, 1.0000, 0.9999, 0.9999, 0.9997, 0.9997, 0.9986 (worst
    0.14 %, limit 5 %); 100 % of 13 552–98 411 vertices per slab within ±5 %; p5–p95
    0.987–1.010. In an 8 mm cell the top slabs read 0.9835 / 0.9642 (83 % within): the half
    wall (0.72 mm) leaves IMP-06's Newton-foot zone (`0.5/k` = 0.64 mm), a TPMS distance limit,
    not a grading one.
  - Done-when 2 (`graded_strut_radii_equal_the_ramp_at_the_end_nodes`): octet lattice (5 mm
    cell, rotated frame) clipped to a 9 mm sphere, 717 beams, graded by the expression `z`
    (0.4 → 1.2 mm) and by the distance to a capsule through `finish_field` (smoothstep
    1.0 → 0.3 mm): all 1 434 beam-end radii equal `ramp(field(node)) / 2` bit for bit; the
    meshed beam union reads `−r(node)` at every node within 1e-12 mm. Bad ramps and a cancelled
    `JobCtx` leave the graph unchanged.
  - Done-when 3 (`field_expr_table`): 67 value cases at (2, 3, 4) (precedence,
    associativity, unary minus vs `^`, every function, number forms, folding) and 35 error cases
    with exact byte spans (empty, unexpected end / token / character incl. non-ASCII, unclosed
    and unmatched parentheses, missing operator, unknown variable / function, arity, variable
    called as a function, malformed / out-of-range numbers, non-finite constants, nesting > 64,
    > 16 KiB); every value case round-trips through its canonical text to the same program and
    bits. Gradients match central differences on all value cases.
  - Done-when 4 (`image_field_equals_pixels_at_pixel_centres`): 37 × 23 random image; on an
    axis-aligned plane with 1 mm pixels all 851 centres equal their pixel bit for bit at an
    arbitrary depth; on a rotated, translated plane with 0.37 × 0.81 mm pixels and random depths
    (±20 mm) the worst difference is 6.7e-15. Midpoints are the bilinear mean, outside the border
    value; L = 2.746, worst ratio 0.82.
  - Done-when 5 (`field_driven_graphs_respect_their_lipschitz_bounds`): 200 random graphs
    (sphere / rounded box / torus under a scaled rigid placement; every field kind incl.
    domain expressions; offset, shell (3 sides), gyroid sheet, BCC struts, skin; linear and
    smoothstep ramps): 300 000 pairs (steps 1e-4–2 mm), worst `|Δf| / (L·|Δp|)` 0.9988;
    120 000 interval values all inside; batch and gradient values equal `eval` bit for bit.
    Expressions alone on a domain (12 sources incl. `x*x + y*y`, `x^3 − 2xy`, `1/(x² + 1)`,
    `tan`): 48 000 pairs, worst 0.9988, intervals conservative with and without the domain.
  - `AMGI`: 60 random field graphs re-encode to the same bytes, hash, Lipschitz and values;
    expression text, domain, pixels, plane, size and grid each change the hash.
  - GPU (`gpu_runs_distance_and_grid_fields`, RTX 5060 Ti): distance- and grid-driven shells
    are supported, 10 000 points worst |GPU − CPU| 4.0e-7 / 8.8e-7 mm; an expression-driven
    shell samples on the CPU under `Auto` and errors under `Gpu`. No new pipeline or shader.
  - Goldens (raw meshes, watertight, no fallback): `field_gyroid_graded_z` (1 211.5 mm³),
    `field_offset_expr`, `field_offset_grid`, `field_shell_image`, `field_shell_distance`,
    `field_graded_beams`.
  - Existing tests, goldens and `AMGI` round trips unchanged: `cargo nextest run -p
    amg-implicit` 135 passed, 3 skipped (ignored measurements). `cargo clippy --workspace
    --all-targets -- -D warnings`, `cargo clippy --workspace -- -D warnings` and `cargo clippy
    -p amg-implicit --all-targets --features fidget-bench -- -D warnings` clean; `cargo fmt -p
    <pkg> --check` passes for every workspace package (`--all` still hits os error 206).
- **Busy feedback / costs** (release, `measure_field_costs`): 4096² image: `GrayImage::new`
  15 ms, `add` (Lipschitz) 39 ms, `finish` 37 ms (after hashing pixels in one blake3 update:
  was 256 ms), `AMGI` write 75 ms (67 MB), read 114 ms. Expression parse + domain Lipschitz
  0.6 ms; 1 M expression values 17 ms; baking it to a 200³-cell scalar grid
  (`SampledGrid::bake`, `JobCtx` progress + cancel) 0.28 s; grading 480 408 beams 3 ms
  (`graded`: checkpoints + progress, cancel tested). Only the bake and large-image load pass
  100 ms; both already run inside feature compute / document load jobs. No UI was added here:
  the spinner belongs to the IMP-15 / IMP-08 dialogs.
- **Deviations:** `FieldExpr` carries an optional domain (`with_domain`) and the grammar adds
  `pi` and `hypot`; field graphs use `finish_field`; graded per-node radii live on
  `BeamGraph::graded` (periodic strut nodes keep the IMP-06 form); `FieldNode::Grid` accepts
  either grid kind. The graded gyroid uses a 10 mm cell (Done-when names no cell; reason
  above).
- **Leftovers:** (1) GPU ops for expression and image fields (bake to a scalar grid meanwhile).
  (2) `amg_features::implicit` should map `ImplicitError::FieldExpr` to an input error with the
  span (IMP-08 / IMP-15). (3) The image Lipschitz bound and range are computed on `add` and again
  in lowering (≈ 40 ms each at 4096²); cache them if images get larger. (4) Gyroid walls thicker
  than `≈ 1/k` read thin (IMP-06 leftover 3 extends to the gyroid at t / cell > 0.16).

### 2026-12-02 - IMP-05 Viewport ray-march preview (lane C)
- **Landed.** `amg_implicit::preview` (`RayMarcher`, `PreviewVolume`, `PreviewTargets`,
  `CameraUniform`, `preview_cells` / `preview_request`, `brick_lipschitz`, `shade_reference`;
  shaders `preview/raymarch.wgsl`, `preview/resolve.wgsl`) and `amg_ui::implicit::preview`
  (`RayMarchLayer` = doc layer `implicit.raymarch`, `RayMarchPreview`, `PreviewSource`).
  - **March.** Per pixel, an RTE ray from `inv_view_proj_rte`; per volume an f64
    index-from-RTE affine computed each frame on the CPU (so a part 10⁵ mm from the origin
    marches like one at the origin). Slab clip to the grid, brick DDA over the CMP-02 root/tile
    map: empty (Fill0) bricks are skipped, a Fill1 brick is a hit at its entry face, a stored
    brick is sphere-traced with a per-brick Lipschitz bound of the trilinear interpolant
    (`brick_lipschitz`, the largest neighbour difference per axis; step `v / (L |d|)`, at least
    0.05 cell), then 6 bisection steps and one secant step on the sign change. Normals are the
    trilinear grid gradient (±0.5 cell), mapped by `Aᵀ`. Lighting is S10's studio / matcap / flat
    with the constants copied (`shade_reference` equals `amg_render::shade_reference`, tested).
  - **Output.** One compute dispatch per volume into scratch buffers (nearest depth wins,
    order-independent), then a resolve pass into the Rgba16Float premultiplied colour and R32Float
    reversed-Z depth textures that S10's external-layer composite expects. Depth is the view's
    own projection of the hit, so meshes and the layer occlude each other per pixel.
  - **Rebuilds.** Cell sizes from the body bounds: coarse `max(diag/256, ∛(V/16384)/8)`, fine
    `max(diag/768, ∛(V/65536)/8)` (bricks budget 16 k / 64 k), band 2 cells. Per body
    (`BodyId`), a graph-hash change starts a coarse job (Interactive) then a fine job
    (Background); a newer edit cancels the running job (latest wins), and the previous volume
    stays shown until its replacement is uploaded. Jobs are labelled "Implicit preview (coarse)" /
    "(fine)" / "Prepare implicit preview" (pipelines and `GpuEvaluator` are created on a job) and
    show in the status-bar activity indicator.
  - **What is ray-marched.** Implicit bodies of a dialog preview that differ from the committed
    state, and committed implicit bodies without a display mesh (or with an empty one). While the
    ray march is live, `ImplicitTessellator` returns an empty mesh at `DisplayQuality::Preview`,
    so dialog previews are not also meshed; Normal / Fine meshes are unchanged. Without a GPU
    (CPU scene backend) nothing changes: meshes are used.
- **Measured (RTX 5060 Ti, DX12, test profile; `cargo nextest run -p amg-implicit -E 'binary(preview)'`
  and `-p amg-ui --features testing -E 'binary(implicit_raymarch)'`).**
  - Done-when 1, R2 at 1920×1080 on the fine grid (0.193 mm, 70 733 bricks, 104 MB): GPU time
    from timestamp queries over a 60-frame orbit p50 1.45 ms, max 2.45 ms (a second run: p50
    1.64, max 5.03 ms; under `AMG_STRICT_TIMING=1` p50 2.48, max 5.82 ms). `cargo bench -p
    amg-implicit --bench raymarch` (release, 240-frame orbit): GPU p50 1.32 ms, p99 4.84 ms, max
    6.46 ms; criterion wall time per frame (encode + submit + wait) 1.70 ms. The occasional
    3–6 ms frames (a few per orbit) were not attributed further. Budget 8 ms; asserted under
    `AMG_STRICT_TIMING=1` on non-WARP adapters
    (`gpu_r2_raymarch_1080p_gpu_time`). On WARP (480×270, CPU rasteriser) ≈ 40 ms, informational.
  - Done-when 2, coarse rebuild after a wall-thickness edit (CPU sampling, lattice ops have no
    GPU path; 0.482 mm, 5 459 bricks, 8 MB): sample + upload 106–108 ms; through the job system
    until shown 130–168 ms. Fine: 1.7 s (sample + upload) / 3.3 s as a Background job. Asserted
    < 300 ms under `AMG_STRICT_TIMING=1` (passes: 125–173 ms in that run).
  - Done-when 3, WARP goldens `tests/golden/implicit/raymarch_r2.png` and `raymarch_gyroid.png`
    (480×270, 4× MSAA, through `Renderer` with the scene's external source; R2's skin hides its
    lattice, so an open gyroid sphere is a second case): WARP 0 mismatching pixels, RTX 0
    mismatching pixels (worst channel Δ 1). §15 thresholds, `_actual` / `_diff` PNGs to
    `$CARGO_TARGET_DIR/render-diff/`, `AMG_BLESS=1` (refused unless the adapter is WARP).
  - Done-when 4, silhouettes vs the IMP-04 mesh (same coarse grid, both drawn by S10, 1 sample,
    solid background, 960×540): R2 30 px = 0.006 % of the image; open gyroid 261 px = 0.050 %.
    On WARP (480×270): R2 0.002 %, open gyroid 0.054 %. All IMP-05 GPU tests also pass on WARP
    with `AMG_REQUIRE_GPU=1`.
  - Done-when 5, `RayMarchPreview::sync` on the UI thread: slowest 0.57 ms over a first build
    and three edits; two fine builds superseded; no blocking call on the UI thread
    (`amg_jobs::mark_ui_thread`).
  - Accuracy (sphere r = 10 mm, cell 0.2 mm): coverage equals the analytic disc except on the
    silhouette (0 px off it); depth error 3.1 µm where cos θ ≥ 0.3, 40 µm at grazing angles;
    colour error 0.0013 against `shade_reference` with the analytic normal. Far origin
    (1e5 mm): identical depth. Orthographic disc 5 024 px vs 5 027 analytic.
- **Deviations from the Interfaces block (updated above).** `RayMarcher::new` takes
  `&Arc<Gpu>` (it keeps the device for scratch buffers); `upload` returns `ImplicitResult`
  (device loss, oversize grids); `encode_with` + `MarchOptions` add lighting and timestamp queries
  (`encode` = studio, no timestamps); `PreviewVolume` is `Clone` (shared GPU buffers, per-instance
  pose and colour); `PreviewTargets`, `preview_cells`, `preview_request`, `brick_lipschitz`,
  `shade_reference` are new. The Lipschitz bound comes from the data per brick instead of the
  graph's global bound (the grid is clamped and interpolated, so the graph bound is not a bound of
  what is marched). The layer reaches S10 through a new per-view `ExternalLayerSource` hook
  instead of the static `set_external_layer` (S10 Interface changes 2026-12-02): the static layer
  has one size and camera for all views and would lag a frame.
- **Leftovers.** (1) Half resolution while orbiting (not needed at 1.5–2.5 ms; revisit for
  multi-body scenes). (2) Lattice ops have no GPU path, so R2 samples on the CPU; with GPU lattices
  the fine build (1.7 s) would shrink. (3) Picking the layer: it returns `PickId(0)` (no pick);
  hover / select of a ray-marched preview body needs a per-pixel body id (S10 external layer pick
  is one id). (4) Section planes and analysis overlays do not clip / colour the layer. (5) The
  lighting constants are copied from `amg-render`; the drift test catches changes, a shared WGSL
  include would remove the copy. (6) `cargo fmt --all` fails on this Windows machine with
  "filename or extension is too long" (os error 206, rustfmt command line); `cargo fmt -p` per
  crate passes.

## Interface changes
None yet (the spec has not reached `Ready`). IMP-05 (2026-12-02) changed `amg-render` (additive `ExternalLayerSource` per-view hook; recorded in S10) and the `amg-ui` framework (`LayerOut::external_source`, `SceneAdapter::set_external_source`, `SceneOp::SetExternalSource`; recorded in S11). IMP-01 (2026-12-01), IMP-02 (2026-12-01) and IMP-04 (2026-12-01) changed no other lane's code. IMP-13 (2026-12-02) changed `amg-features::io::export` (recorded in S12) and the `amg-ui` framework (module line, one pictogram; recorded in S11). IMP-16 (2026-12-02) changed no other lane's code (additive `amg-implicit` API only; `ImplicitError` gains a `FieldExpr` variant, which `amg_features::implicit`'s `From<ImplicitFeatureError>` maps to `FeatureError::Kernel` until IMP-08 / IMP-15 map it to an input error).

### 2026-12-02 - IMP-08 Implicit modeling features (lane C)
- **Landed** in `crates/amg-features/src/implicit/`: `operand.rs` (any body as an implicit
  operand: implicit as is, mesh or solid (BREP-08 tessellation, `TessQuality::export`) as one
  `MeshSdf` node over `MeshSpatial` + winding numbers; `Band`, `auto_band`, `mesh_band`),
  `params.rs` (`ThicknessParam`, `FieldParam`, `RampParams`, `parse_expression`,
  `describe_expr_error`, `check_expression`), `from_body.rs`, `combine.rs`, `shell.rs`
  (shell + offset), `to_mesh.rs`, `modeling_dialog.rs` (five UI-05 dialogs, Design > Solid >
  Modify, orders 91-95: Implicit from Body, Implicit Combine, Implicit Shell, Implicit
  Offset, Implicit to Mesh); `error.rs` maps `ImplicitError::FieldExpr` to
  `FeatureError::InvalidValue { field: "expression" }` (the IMP-16 leftover). Signatures under
  "IMP-08 as built" in Interfaces. Tests: `crates/amg-features/tests/implicit_modeling.rs`
  (10), unit tests in the modules, `crates/amg-ui/tests/implicit_modeling_dialogs.rs` (5
  kittests); goldens `tests/golden/implicit/imp08_*.toml` (7). In `amg-ui`: five pictograms
  `cmd/implicit-{from-body,combine,shell,offset,to-mesh}.svg` (framework, see Interface
  changes) and a module doc note in `amg_ui::implicit`.
- **Design.** Every feature accepts implicit, mesh and solid bodies (cross-type, QUESTIONS #63):
  non-implicit operands become a `MeshSdf` node inside the feature's graph, so the result stays
  `BodyGeom::Implicit` and no mesh is built until `implicit.to_mesh` or export. The mesh's
  distance band is `max(diag / 4, 5 mm)`, raised to what the feature needs (combine: 2 blend +
  1 mm; shell / offset / distance fields: reach + 1 mm); `implicit.from_body` stores an optional
  fixed band. A shell / offset on an implicit body whose `MeshSdf` band is narrower than its
  reach is an input error naming the band. `implicit.combine` chains `Bool` nodes left to right
  (target op tool1 op tool2 ...), replaces the target and consumes the tools unless
  `keep_tools`. Graded values are `Scalar::Field` through a `Ramp`; formulas are clamped to the
  feature's domain (`FieldExpr::with_domain`). Dialog field errors: a formula is checked while
  typing and the error names the 1-based characters (`unknown variable (characters 9-9: "q")`).
- **Evidence** (debug test build, this machine): smooth union r = 10 + r = 10 at 16 mm, blend 2
  mm: graph vs analytic `smin` sign mismatches 0 / 4 M points; `to_mesh` volume 8141.7 mm³ vs
  Monte Carlo 8164.3 ± 4.6 mm³ (4 M samples), 0.28 % (< 0.5 %). Field-driven shell (sphere r 20,
  inside, 1 -> 3 mm along z, `to_mesh` 0.25 mm undecimated): 98 044 inner-wall vertices, worst
  |measured - t(field)| 0.0013 mm (0.005 cell; ±1 cell required), mean 0.0006 mm. Lattice (cubic
  struts, cell 5, d 1.6, box ±10) minus mesh cylinder r 6: stays implicit, mesh cache untouched,
  MC volume 1073.9 ± 1.4 vs reference 1075.3 ± 1.4 mm³ (0.13 % < 1 %), `to_mesh` 0.25 mm
  watertight, 0.18 % off; the same with an OCCT solid cylinder under `--features occt`.
  From body -> to mesh round trip 0.03 %; uniform +2 mm offset 0.03 %; sharp box bbox exact
  (3.6e-15 mm). Slow steps: from_body of an 81 920-triangle mesh 63 ms; to_mesh of the r 50
  result at 0.5 mm 1.8 s raw (376 764 tris) / 5.0 s decimated (2 122 tris), in the recompute
  job; in the app the status-bar "Recompute" spinner shows 158 ms into a 3.5 s commit with the
  slowest frame 33 ms; dialog previews settle in 0.15-0.9 s with frames <= 25 ms.
- **Deviations.** (1) `ImplicitToMeshFeature` gains `decimate: bool` (serde default `true`):
  the MESH-17 decimation to 0.5 cell is too coarse to measure a wall within a cell
  (decimated round trip 1.4 % off); the dialog shows it as "Reduce triangles". (2)
  `FieldParam` has only `DistanceToBody` and `Expression` (`#[non_exhaustive]`); faces, image
  and study-result fields come with IMP-15 / IMP-07. (3) `implicit.combine` always replaces the
  target (no `output` choice); the tools are kept with `keep_tools`. (4) The raw extraction of
  a thin graded shell can keep a few self-intersecting triangle pairs (IMP-04 behaviour); the
  feature reports them as a Warning ("N intersecting triangle pairs remain; use a smaller cell
  size"), the mesh stays watertight. (5) The to_mesh dialog's preview arrived within the busy
  grace in the kittest, so its busy feedback is the status-bar recompute spinner on commit.
  (6) The single-body fields (`body`, combine `target`) are `Option<BodyId>` (`None` while
  unpicked) so the dialogs build and validate with an empty pick, like solid combine and
  fillet; `compute` reports "select a body". (7) Command names are "Implicit from Body" and
  "Implicit to Mesh" (not "Convert ..."), so the S-key search for "Convert Mesh" still finds
  MESH-13's Convert Mesh first.
- **Leftovers.** GPU baking of `MeshSdf` operands for the interactive preview (CPU only now);
  a self-intersection repair option for thin shells; IMP-15 / IMP-07 add the other
  `FieldParam` variants and their dialog options.

### 2026-12-02 - IMP-15 Volumetric Lattice feature (lane C)
- **Landed** in `crates/amg-features/src/implicit/`: `lattice.rs` (`LatticeFeature`,
  `implicit.lattice` version 1), `faces.rs` (mesh / solid bodies prepared once for face
  work: BREP-08 tessellation with one face group per B-rep face, `MeshSpatial` + winding, cached
  per body geometry with their bakes; face picks resolved to groups), `lattice_dialog.rs`
  (UI-05 dialog "Volumetric Lattice", Design > Solid > Create, order 91, live guides),
  `pictogram.rs` (cell-gallery pictograms generated from the cell geometry: strut cells drawn
  from `UnitCell::builtin` in an isometric view, TPMS cells as a marching-squares slice of the
  same level sets, mode pictograms as a gyroid slice with the solid side filled);
  `params.rs` gains `FieldParam::DistanceToFaces`, offered by the IMP-08 graded-value dialog
  helpers too ("Distance to faces" + "Field faces"); `export.rs` adds `has_lattice` and
  `MeshPurpose::opts_for` (lattices are meshed raw, the IMP-06 recommendation); `to_mesh.rs`
  meshes lattice graphs raw even with `decimate` on. Signatures under "IMP-15 as built" in
  Interfaces. In `amg-ui`: the command pictogram `cmd/implicit-lattice.svg`, icon rows of more
  than four options wrap into balanced rows (framework, see Interface changes), module doc
  note in `amg_ui::implicit`. Tests: `crates/amg-features/tests/implicit_lattice.rs` (11),
  unit tests in `lattice_dialog.rs` (3) and `pictogram.rs` (2),
  `crates/amg-ui/tests/implicit_lattice_dialog.rs` (4 kittests); goldens
  `tests/golden/implicit/lattice_feature_{gyroid_sphere,octet_box,diamond_open_box}.toml`.
- **Design.** The result is `Node::InBody { lattice, body, skin, solid_regions }` over the
  body as a distance field; nothing is meshed until display, `implicit.to_mesh` or export.
  The lattice frame is centred on the body's box and rotated about world X, then Y, then Z
  (the IMP-11 placement convention). Thickness is the sheet wall, the strut diameter or (TPMS
  network modes) the level offset; sizes must stay > 0 everywhere (a graded value is checked
  through its `Scalar::range`), offsets may be 0 or negative. Mesh and solid bodies: with
  open faces or solid regions the body is the exact `MeshSdf` (InBody needs a mesh-SDF body
  for face groups); without picks, meshes over 100 k triangles are baked (IMP-12
  `SampledGrid::bake_mesh`) at a quarter of the skin, at most 0.25 mm, at least diag / 1024,
  with a band of skin / region distance + 2 cells + 1 mm rounded up to whole mm (so small edits
  keep the cached bake); `BodyFieldParam` overrides this (Exact, or Sampled at a cell).
  Preparing (tessellation, BVH, winding numbers) and baking run in the recompute / preview job
  with progress and cancellation and are cached per body geometry (3 bodies, 2 bakes each), so
  the dialog's preview and the commit do them once. Warnings (health, and live under the
  dialog fields): a wall / strut size or a skin below `min_feature` (a graded value names its
  smallest value); network offsets are not checked. Errors name the dialog field
  (`cell_size`, `thickness`, `open_faces`, `solid_faces`, `skin_thickness`, ...). The dialog:
  body; cell family (Surface / Struts) and the gallery of that family as icon rows with the
  generated pictograms; surface mode (Sheet / Network / Inverse network) with pictograms; cell
  size (one value, or per axis); Orientation; thickness uniform or graded (formula, distance to
  a body, distance to faces); skin (on by default, thickness, open faces); solid faces and
  distance; minimum feature; output (orientation, skin, regions and checks are ungrouped so
  the dialog fits a 720 pt screen, UI-25; the Advanced body-field choice shows only when a
  feature uses a non-automatic field, e.g. from a script). A custom cell made by a
  script is kept when the dialog edits it; solid regions beyond the first are kept too. Live
  guides: one lattice cell (12 edges) at the body centre in the lattice frame, the approximate
  cell count, the minimum-feature warnings (≤ 1 ms: expressions and the body box only).
- **Evidence** (this machine; dev build unless "release"). Corpus mesh (Thingi10K 125947
  "Companion Dodecahedron", 13 894 triangles, scaled to 60 mm, segmented into 162 face groups;
  gyroid sheet, 8 mm cell, 0.8 mm wall, 1.2 mm skin, largest group open, second-largest solid
  within 2 mm): lattice health Ok, mesh at 0.6 mm watertight (530 120 triangles, 1.5 s
  release; to_mesh notes 436 intersecting pairs, see R3 below); a
  cell-size edit recomputes exactly [lattice, to_mesh] (1.4 s release), undo / redo restore
  the exact graph hashes and mesh, save / load (.amg) reopens to the same graph hash and an
  equal stored feature. Sampled checks (400 k points): 3 771 points within one cell of the
  open face (nearer to it than to any closed face) all match the bare lattice clipped to the
  body, 2 631 of them empty (no skin); 20 387 skin points (within 0.8 skin of a closed face)
  all solid; 2 947 points within the region distance all solid. Corpus STEP part
  (`filleted_box.step`, 26 B-rep faces, 10 × 20 × 30 mm, imported by `io.import_brep`, filled
  through the BREP-08 tessellation; octet, 3.33 mm cell, 0.8 mm struts, 1 mm skin): health
  Ok, mesh at 0.3 mm watertight (288 696 triangles, 0.63 s release); cell-size edit
  recomputes [lattice, to_mesh]; undo / redo / save / load as above; 101 765 skin points all
  solid. With its faces named (see Deviations): top face open, the -X face solid within 2
  mm: 19 750 open-face points match the bare lattice (8 412 empty), 59 082 skin points and
  75 276 region points all solid. Same checks on a grouped box (diamond, rotated
  0.2 / -0.1 / 0.4 rad, two open faces, one region): 120 026 / 35 900 / 48 097 points, no
  failure. Min-feature: 0.3 mm wall (sheet), 0.25 mm strut, 0.2 mm skin and a graded wall
  down to 0.3 mm each give one warning; 0.8 mm, a 0.2 mm threshold and a network offset of
  0 give none. **R3** (release, `AMG_STRICT_TIMING=1`): Thingi10K 78736 "Almost Impossible
  Heart" (watertight, 7 044 triangles) midpoint-subdivided four times to 1 803 264 triangles
  (same surface) and scaled to 100 mm; octet, 6 mm cell, 1.0 mm struts, 1.0 mm skin, body
  baked at 0.25 mm, `implicit.to_mesh` at 0.2 mm with default settings: prepare + bake +
  lattice 8.6 s, mesh 10.7 s (6 467 200 triangles, watertight), **total 19.3 s** (budget
  45 s); a second run 17.0 s. With MESH-07 decimation (the old `to_mesh` default) the mesh
  step took 89 s for the same 6.47 M triangles, which is why lattices are now meshed raw.
  The to_mesh health is a Warning ("19 intersecting triangle pairs remain"), the IMP-08 note
  for walls a few cells thick; the mesh is watertight. UI (kittests, debug build): the
  gallery wraps the six strut cells into two rows of three; the live guide is one cell (12
  edges); a 0.3 mm strut shows the minimum-feature warning under the fields and in the preview
  banner; a 5 120-triangle body previews in 0.15 s; an 81 920-triangle body with the sampled
  field at 0.5 mm previews in 2.3 s from the command with the busy spinner (slowest frame 9 ms)
  and commits in 72 ms (prepared body and bake reused); the lattice body is then meshed for
  display in the "Display body" job (about 10 s here) with frames <= 30 ms. The prepared-body
  cache keys meshes by allocation or content hash: keyed by allocation only, the commit missed
  the preview's bake (a 0.2 mm bake: 25.5 s instead of 0.09 s).
- **Deviations.** (1) Face references are `TopoRef` (B-rep faces of solids, face groups of
  meshes), not `EntityRef`, like the other face picks. (2) `cell_size` is `CellSizeParam`
  (`Uniform(Expr)` | `PerAxis([Expr; 3])`), not `[Expr; 3]`: a cubic cell is one model
  parameter, so editing "the cell size" changes all three axes. (3) `body` is
  `Option<BodyId>` (IMP-08 convention); `body_field: BodyFieldParam` is an addition (how a
  mesh / solid body becomes a field; Auto keeps R3 inside the budget). (4)
  `LatticeCellParam` has no `Stochastic` yet (`#[non_exhaustive]`; IMP-14). (5) The dialog
  edits one solid region (more are kept from scripts). (6) `implicit.to_mesh` meshes lattice
  graphs raw even with `decimate` on (decimation did not reduce a lattice and cost 8×). (7)
  Imported B-rep bodies carry no naming (`io.import_brep` emits `naming: None`), so faces of
  an imported solid cannot be referenced anywhere (the UI's `topo_ref_at` returns `None`).
  The STEP Done-when runs on the imported body; the open-face / region checks on the same
  part name its faces with a test-only feature that applies `BodyNaming::for_import` (what
  S12 would do). No lane-E code was changed. (8) There is no STEP "bracket" in the corpus; the
  STEP part is `filleted_box.step` (`plate_with_holes.step` is a 330 × 330 × 5 mm plate with
  1 024 holes, a poor lattice target). (9) No committed corpus model has ~1 M triangles
  (armadillo is fetch-only); R3 uses the subdivided heart (1.8 M).
- **Leftovers.** (1) S12: name imported bodies with `BodyNaming::for_import` so their faces
  can be picked (open faces, solid regions, fillets ...); proposed in QUESTIONS. (2)
  `FieldParam::Image` and `StudyResult` (IMP-07). (3) Stochastic cells (IMP-14). (4)
  `InBody` with a baked body and face groups (amg-implicit needs the mesh-SDF body for groups;
  large meshes with picks use the exact field, slower to mesh). (5) Lattice evaluation is CPU
  only (the preview ray-march samples the CPU tape). (6) A self-intersection repair for thin
  lattice walls at coarse cells (IMP-04 / MESH-19).

### 2026-12-02 - IMP-17 Fast decimation for lattice meshes (lane C)
- **Why decimation was rejected on lattices** (measured first, `measure_single_piece_mesh07_on_r2`,
  quarter-scale R2, raw 216 376 triangles, 0 intersecting pairs, raw extraction 0.25 s):
  single-piece MESH-07 `MaxError(t)` reduced 93–96 % and stayed watertight at every
  tolerance, but failed both other acceptance checks of IMP-04. (1) **Deviation:** MESH-07's
  bound is an area-weighted RMS per collapse and accumulates; on the 0.8 mm (4-cell) gyroid
  walls single vertices ended up far off: at t = 0.1 mm the worst vertex was 0.496 mm off
  (5 t), midpoints 0.315, centroids 0.221, 5.5 % of the tested points over t; at t/2 still
  0.29 %, at t/4 0.004 % of the points over t (the check is a maximum, so every rung of the
  t, t/2, t/4 ladder failed). (2) **Self-intersections:** 26 / 6 / 6 new intersecting pairs at
  t, t/2, t/4 (walls folding through each other) against 0 raw. Watertightness and the bounds
  were never the problem. (3) **Cost:** one piece, single-threaded, 0.49 s per try (2× the
  raw extraction; 13× over three tries with their checks).
- **Landed.** `amg-mesh` (additive; S07 Interfaces and Interface changes): `CollapseFilter`
  (a caller test of every collapse after MESH-07's own rules; it sees the moved vertex and its
  ring at output positions), `decimate_filtered`, and `decimate_chunked` with
  `ChunkedDecimateOpts` / `ChunkedDecimateReport` / `CHUNK_MIN_FACES` / `FINAL_PASS_MAX_FACES`
  in `src/decimate/chunked.rs`: the MESH-10 pattern moved into `amg-mesh`, with direct vertex
  locks instead of degenerate faces and colour tags (an internal `run` takes extra locks and
  returns the source vertex of each output vertex and which faces changed; `decimate` is the
  same code path and bit-identical, all MESH-07 tests and goldens unchanged). Faces go by
  centroid into cubic chunks, shared vertices are locked, chunks decimate in parallel and are
  stitched by the locked vertices; a second pass runs on a grid shifted by half a chunk; a
  final one-piece pass only when the result has ≤ 100 k faces (on R2's 0.77 M faces it took
  10 s single-threaded and one new pair reverted all of it). After each pass a MESH-19 check:
  a chunk whose *changed* faces are in an intersecting pair is redone at a quarter of the
  error, then kept as it was; after a redo only faces whose boxes touch the redone chunks are
  checked again (same pairs as a full check). So every output pair was an input pair.
  `FaceCount` / `Ratio` goals hold for the whole run. `amg-implicit::meshing`: step 5 of
  `to_mesh` is `decimate_chunked` in chunks of `DECIMATE_CHUNK_CELLS` = 32 cells, QEM target
  `MaxError(t/2)`, with a `LevelSetBound` filter: the moved vertex stays inside the domain and
  `|f| ≤ DECIMATE_POINT_FRACTION · t` (0.5 t) at the moved vertex, the midpoints of the edges
  from it and the centroids of its faces (cap points skipped as before). Faces still in an
  intersecting pair after the relaxation are protected (without that every chunk near a raw
  pair was reverted: octet struts with 388 raw pairs reduced 14 % instead of 77 %). The
  deviation bound now holds by construction, so the ladder (t, t/2, t/4, raw, each with
  MESH-02 + deviation + MESH-19) is gone; the result is kept if MESH-02 says watertight (always
  in the tests). `MeshReport` adds `decimation_reverted_chunks` and `decimation_seconds`.
  Half of t at the tested points leaves a margin for the points between them: with the full t
  the decimated r = 10 sphere was 0.27 mm off for t = 0.25 mm (dense two-sided Hausdorff).
  `amg-features::implicit`: the IMP-15 special case is removed; `implicit.to_mesh` and
  `mesh_for_export` decimate lattices like any graph (`has_lattice` and
  `MeshPurpose::opts_for` deleted; `cached_mesh` uses `MeshPurpose::opts`). Display meshes stay
  raw (`MeshPurpose::Display`, unchanged).
- **Evidence** (16-thread dev machine shared with another worker; release unless noted):
  - Done-when, R2 at 0.2 mm (`budget_r2_default_options_within_twice_the_raw_time`,
    `AMG_STRICT_TIMING=1`, raw and default back to back in one process): raw **16.75 s**,
    default options **25.61 s = 1.53×** (decimation 9.20 s; an earlier run under heavier load
    20.01 → 26.22 s = 1.31×); **13 862 612 → 794 240 triangles (−94.3 %)**; largest `|f|` at
    vertices, edge midpoints and centroids **0.0984 mm** (tolerance 0.1 mm); closed, manifold,
    oriented; intersecting pairs 64 (= raw 64, the protected raw pairs); 22 of 1 120 + 1 189
    chunks kept raw after demotions; 4 threads vs the whole pool bit-identical. Breakdown: first
    pass 7.6 s (chunk decimation 6.3 s, about half of it the level-set filter: 0.29 µs per graph
    evaluation, ~13 per collapse; batched evaluation is no faster), second pass 0.9 s.
    Criterion (`benches/lattice.rs`, 10 samples): `budget/implicit-r2-lattice-h0.2` (raw) **16.50 s** [15.91, 17.12], `budget/implicit-r2-lattice-h0.2-default` **23.18 s** [22.43, 24.07] = **1.41×**.
  - Quarter-scale R2 (always runs, `r2_quarter_default_options_*`): 216 376 → 14 240 (−93.4 %),
    deviation 0.056 mm, 0 pairs, watertight; bit-identical for 1, 4 and 16 threads; 0.17 →
    0.53 s release (3.1×: only 24 chunks for 16 threads; under 0.4 s absolute).
  - Other lattices (`other_lattices_decimate_with_default_options`): octet struts in a sphere
    256 548 → 59 660 (−77 %), deviation 0.099 mm, 388 pairs = raw; gyroid network cut by the
    mesh bounds 94 548 → 8 464 (−91 %), deviation 0.050 mm, inside the bounds (caps kept).
  - R3 (`budget_r3_lattice_of_a_million_triangle_model`, amg-features, `AMG_STRICT_TIMING=1`):
    `implicit.to_mesh` now decimates: 6.47 M → **0.90 M triangles**, mesh step 13.8 s, total
    **19.7 s** (budget 45 s; IMP-15: 10.7 s raw, 89 s with the old MESH-07), watertight, 19
    intersecting pairs (as before).
  - `amg-mesh` (`tests/decimate_chunked.rs`, 9 tests): displaced sphere (82 k faces, 2.5 mm
    chunks, > 50 chunks) watertight, genus 0, volume within 0.5 %, Hausdorff ≤ 0.2 % of the
    diagonal, identical output and report for 1 / 4 / 13 threads; a 0.02 mm thin shell where
    unchecked chunked decimation makes 504 crossing pairs gives 0 (47 demotions, still −86 %);
    existing pairs never multiply; protected faces bit-identical; the filter bounds every
    collapse (one piece and chunked) although MESH-07's target is 10× looser; an accept-all
    filter equals `decimate` bit for bit, a reject-all one returns the input; a `FaceCount`
    goal is hit within 10 %; errors and cancellation. Sphere (20 k faces, 4 mm chunks): one
    pass 4 692 faces, two passes 3 182, plus the final pass 638, one piece 526.
  - Bench `mesh_decimate` (criterion, loaded machine): 1.31 M → 100 k one piece 2.89 s,
    chunked (1 mm chunks, all passes and MESH-19 checks) **0.32 s**; to a 0.01 mm error 2.83 s
    vs **0.37 s**.
  - Goldens re-blessed (decimation changed: per-collapse bound and chunks instead of the
    whole-mesh ladder; each still passes its own volume / Hausdorff / Monte Carlo checks),
    triangles before → after: `to_mesh_sphere_r10_h05_decimated` 454 → 336 (Hausdorff
    0.130 mm, limit 0.25), `to_mesh_box20_offset_h05` 22 → 16, `to_mesh_napkin_ring_h04`
    928 → 672, `to_mesh_smooth_union_h04` 578 → 408, `to_mesh_sphere_clipped_h05` 10 116 → 430
    (the ladder had rejected every tolerance), `imp08_combine_smooth_union` 2 082 → 1 608
    (Monte Carlo 0.23 %), `imp08_offset_uniform` 26 460 → 168 (volume 0.32 % off exact),
    `imp08_offset_graded_x` 23 108 → 128, `imp08_shell_distance_torus` 3 010 → 2 320,
    `imp08_to_mesh_box_sharp` 26 → 12, and the lattice features (now decimated)
    `lattice_feature_gyroid_sphere` 89 268 → 22 584, `lattice_feature_octet_box` 142 544 →
    66 848, `lattice_feature_diamond_open_box` 211 636 → 87 486 (open-face / skin / region
    checks unchanged).
  - Busy feedback: no new UI operation; decimation runs inside `to_mesh`, i.e. in the
    `implicit.to_mesh` recompute job and the export job, with progress (0.85–0.98 of
    `to_mesh`, per pass) and cancellation (per chunk).
  - `cargo nextest run -p amg-mesh -p amg-implicit`: 508 passed, 6 skipped; `-p amg-features`:
    593 passed, 1 skipped; `cargo clippy --workspace --all-targets -- -D warnings`,
    `cargo clippy --workspace -- -D warnings` and `-p amg-implicit --all-targets --features
    fidget-bench` clean; `cargo fmt -p <pkg> --check` passes for the three packages.
- **Deviations.** (1) The decimation change applies to every graph, not only lattices (one
  algorithm; `decimate_tolerance` now means "the field stays within half of it at the tested
  points", which kept whole triangles within it in the tests); 13 goldens re-blessed, all with
  fewer triangles. (2) Faces of raw intersecting pairs are never decimated (the pairs stay as
  the relaxation left them; the old rule only compared counts). (3) Removed
  `amg_features::implicit::{has_lattice, MeshPurpose::opts_for}` (added by IMP-15 only for the
  raw-lattice rule; no other user). (4) The R2 ratio is measured back to back in one process;
  it varied 1.31–1.53× with the other worker's load.
- **Leftovers.** (1) MESH-10's robust shell keeps its own copy of the chunked decimation
  (`amg-features::mesh::shell`); it could call `amg_mesh::decimate_chunked` (and gain the
  MESH-19 demotion) in a mesh-lane follow-up. (2) Small lattices decimate at 2–3× the raw time
  (quarter R2 0.53 s vs 0.17 s): few chunks for the threads; a chunk size adapted to the face
  count would help. (3) The level-set filter is about half the decimation time (CPU tape,
  ~13 evaluations per collapse). (4) `decimate_chunked` carries no attributes or face groups.
  (5) Raw intersecting pairs are kept (64 on R2; IMP-04 leftover 2).

### 2026-12-05 - IMP-10 Automated modeling (lane C)
- **Landed.** `crates/amg-implicit/src/connect/` (`mod.rs`: `ConnectParams`, `ConnectInput`,
  `Port`, `Connection`, `port`, `connect`; `route.rs`: keep-out field, free-space grid,
  Steiner tree, chains, string pulling, Chaikin smoothing; `pad.rs`: `pad_mesh`), re-exported
  at the crate root. `crates/amg-features/src/implicit/connect.rs` (`ImplicitConnectFeature`,
  `implicit.connect` version 1) and `connect_dialog.rs` (UI-05 dialog "Automated Modeling",
  Design > Solid > Create, order 92). In `amg-ui`: the pictogram `cmd/implicit-connect.svg`
  (`FEATURE_SET` entry, see Interface changes) and a module doc note in `amg_ui::implicit`.
  Signatures under "IMP-10 as built" in Interfaces. Tests: `crates/amg-implicit/tests/connect.rs`
  (8), unit tests in `connect/` (11), `crates/amg-features/tests/implicit_connect.rs` (7), the
  dialog unit test (1), `crates/amg-ui/tests/implicit_connect_dialog.rs` (3 kittests); the
  reference cases live in `crates/amg-implicit/tests/common/connect_cases.rs` (shared by path
  with the feature, kittest and bench); goldens
  `tests/golden/implicit/imp10_connect_{bridge,tripod,bracket}.toml`; bench
  `crates/amg-implicit/benches/connect.rs`.
- **Design as built (QUESTIONS #62: implicit heuristic).** Each connect face gets a port: the
  point of the face nearest its area centroid, the normal of that triangle, and a standoff point
  `pad + radius + blend` in front of it. Keep-out = union of the obstacles (minus the clearance)
  and the face bodies; free space is decided per routing-grid node (threshold
  `route_radius + L·h·√3/2` on the keep-out value), per 8³ block by interval evaluation (rayon,
  deterministic); the grid covers the ports' box (anchors and standoffs) grown by the part of
  the keep-out within reach (box diagonal + 4 route radii) and padded by
  `2 · route_radius + radius`; cell = longest side / 96 unless given, coarser if needed to stay
  under `MAX_ROUTE_NODES`. The tree is a
  Takahashi–Matsuyama Steiner tree over the 26-neighbourhood (multi-source Dijkstra, ties by
  node index, so the result is the same for any thread count); it is split into chains at
  junctions, each chain shortened by string pulling (each shortcut checked by sphere tracing
  the keep-out field) and smoothed by two Chaikin rounds (each corner cut checked the same
  way). Result graph: the face pads (closed prisms on each face, `tube_diameter / 2` thick;
  open-mesh `MeshSdf` intervals never prune, so pads are closed) smooth-unioned (blend =
  smoothness) with the tube chains (each a sharp union of capsules), minus each obstacle offset
  by the clearance (smooth difference: it only removes material, so the clearance holds), minus
  each face body (sharp, so the result meets the faces exactly and stays outside the bodies).
  The feature resolves the faces (B-rep faces of solids, face groups of meshes, through the
  IMP-15 `resolve_faces` / `prepare` / `sub_mesh`), reads face bodies as `MeshSdf` with a band
  ≥ `min_mesh_band` and obstacles through the IMP-08 operand path (any body), and runs
  `connect` in the recompute / preview job with progress (prepare 0–40 %, connect 40–100 %)
  and cancellation; the result is one implicit body (ray-marched while edited, meshed for
  display; `implicit.to_mesh` or export make a mesh). Errors name the dialog fields; a face
  that cannot be reached names it ("face N cannot be reached without passing closer than the
  clearance…"); where the clamped keep-out band would limit the routing a note says so.
- **Evidence** (this machine). All three reference cases (A bridge: 2 faces, 1 cylinder; B
  tripod: 3 post tops, 1 sphere; C bracket: 4 boss faces, 1 cylinder + 1 box; tube 6 mm,
  clearance 2 mm, smoothness 3 mm), meshed by `to_mesh` at 0.5 mm:
  - touches every connect face: largest gap over the faces 0 / 3.5e-7 / 0 mm (A / B / C;
    ≤ 0.01 mm required), with ≥ 3 mesh vertices on each face (4, 12, 3–13);
  - clearance to the obstacles (exact mesh distance, set 2 mm, ≥ 1.5 mm required): A 3.25,
    B 3.26 (3.25 with the sphere as an implicit primitive through the feature), C 3.25 and
    11.5 mm; a cube placed next to a pad (pad cut by the clearance): 2.25 mm;
  - watertight: closed, manifold, consistently oriented, positive volume, one shell, 0
    self-intersections, no meshing fallback (412 / 882 / 1390 triangles); no vertex inside a
    face body beyond one cell;
  - < 10 s: release bench `budget/implicit-connect-{bridge,tripod,bracket}` (connect +
    to_mesh 0.5 mm) 0.47 / 0.53 / 0.77 s; `connect/<case>` alone 0.048 / 0.23 / 0.20 s.
    Through the feature (dev build, prepare + connect + to_mesh) 0.6 / 0.5 / 1.0 s, asserted
    < 10 s with `AMG_STRICT_TIMING=1`.
  - Feature: a clearance edit recomputes exactly [connect, to_mesh] and keeps the new 3 mm;
    undo / redo restore the mesh hashes; save / load reopens to the same mesh; JSON is
    byte-identical after a round trip and files without `obstacles` / `cover_faces` read with
    the defaults. Cancellation stops `connect`; the graph hash is identical for 1, 4 and 16 threads.
  - UI (kittest): the preview of case A settles in 0.36 s with the dialog spinner shown, the
    slowest frame 2.3 ms; OK + recompute + display 1.0 s, slowest frame 2.3 ms; one undo step.
- **Deviations.** (1) The dialog's tube size is a diameter ("Tube diameter") and the faces
  are covered by pads by default ("Cover faces"); without pads the tube alone meets the face
  (tested). (2) Clearance is checked against "set value − 1 cell" of the final mesh as the
  Done-when says; the router keeps `route_radius + clearance` from the obstacles, so the
  measured clearance is about 1.25 mm above the set value on the reference cases. (3) Face
  bodies are kept out with zero clearance (a tube may run along its own body).
- **Leftovers.** (1) Topology-optimisation mode (S14): new WP IMP-18. (2) In the app, a
  viewport click on a mesh triangle becomes a provisional `ui.mesh.triangle` reference
  (`amg_ui::select::naming`), not the body's face-group name (`BodyNaming::groups`), so mesh
  face groups cannot yet be picked as connect faces by clicking (the same holds for the other
  face fields of IMP-08 / IMP-15 on meshes); B-rep faces of solids use the body naming and are
  unaffected. The kittest builds face-group items directly, as `sim_workspace.rs` does.
  Requested from lane D (S11): map a triangle pick under `MESH_FACE_GROUP` to its group's
  name. (3) The prepared-body cache holds 3 bodies (IMP-15); with 4+ face bodies (case C) they
  are re-prepared on each recompute (cheap for these small meshes; the whole case C recompute takes 1.0 s in the dev build). (4) Solid (B-rep) connect
  faces are covered by the shared IMP-15 face path, not by an IMP-10 test of their own.
  (5) The routing is a grid shortest-path tree: it neither minimises material nor considers
  loads (that is IMP-18); tubes have one diameter.

### 2026-12-06 - IMP-09 Conformal lattices (lane C)
- **Landed.** `crates/amg-implicit/src/lattice/conformal.rs`: the `UvwMap` trait, three maps
  (`CylindricalMap`, `SphericalMap`, `SweepMap`), the closed enum `ConformalMap` the graph holds,
  the mapped-TPMS tape kernels and `BeamGraph::from_conformal`. `LatticeNode.map` +
  `with_map`; tape ops `MapTpms` / `MapEmpty` (batch, generic and interval interpreters; the GPU
  path reports them unsupported); `AMGI` lattice kind tag 3. Refactors without behaviour change:
  `tpms::foot_value` (the IMP-06 distance estimate for any `f` and gradient; `tpms::value` calls
  it with the same arithmetic) and `periodic::clip_to_region` (the back half of `from_periodic`,
  shared). Feature: `LatticeFeature.conformal: Option<ConformalParam>` (cylindrical, spherical,
  along path curves) in `amg-features::implicit::lattice`; the dialog gains **Mapping** (Box grid
  / Cylindrical / Spherical / Along path) with **Cells around**, **Inner radius**, **Path
  curves**, **Path radius** (the orientation fields hide for a path) and a guide note with the
  cell size around. To keep the dialog within 1280 × 720 (UI-25 `hit_targets::every_command`
  clipped OK / Cancel by 6 pt with the extra row), the three rotation fields now show behind a
  **Rotate lattice** toggle (on when the feature has a non-zero rotation; off builds no
  rotation): a visible change of the IMP-15 dialog, for the owner's look. Conformal struts are instanced in the recompute job (progress, cancel) and
  graded struts get per-node radii (`BeamGraph::graded`). Signatures under "IMP-09 as built" in
  Interfaces.
- **Tests.** `crates/amg-implicit/tests/conformal.rs` (12 + 1 ignored measurement), goldens
  `tests/golden/implicit/conformal_{tpms_gyroid_tube,struts_octet_tube}.toml`;
  `crates/amg-features/tests/implicit_conformal.rs` (5); dialog unit round trip extended (3
  conformal features); kittest `lattice_dialog_maps_the_cells_conformally` in
  `crates/amg-ui/tests/implicit_lattice_dialog.rs`. Evidence per Done-when:
  - *Seam closure* (tube r 20–30 mm, 100 mm, 24 around): cubic cells 2520 nodes / 6936 beams,
    exactly the analytic closed-ring counts (0.009 s); octet 8856 / 48384; no two nodes within
    0.01 mm (shared nodes are one node; the merge is on an exact periodic key, then world
    positions within 1e-7 mm); no duplicate beams; 105 (cubic) and 688 (octet) beams cross the
    seam; equal per-sector counts.
  - *Cell size across the wall:* measured beam lengths per layer at r 20, 22.5, 25, 27.5, 30 mm:
    radial and axial 1.0000 of target, around 0.9971 (chord vs arc); worst deviation 0.285 %
    (≤ 10 %). Interpretation (recorded here): with 24 whole cells around, the target around is
    the local arc 2πr/24 (5.24 → 7.85 mm across the wall); a single global around size is
    impossible in a closed ring. Radial and axial targets are the cell size X and Z.
  - *Conformal TPMS:* the tube gyroid (24 around, 10 mm cells, 1.0 mm sheet, h 0.5) meshes
    watertight (1 407 008 triangles, no fallback, no self-intersections, 1.5 s). Wall thickness
    (0.8 mm target, h 0.04, IMP-06 tolerance 5 % = 0.04 mm), 100 % of the measured vertices in
    tolerance: gyroid median 0.792 mm, Schwarz P 0.790, diamond 0.782. TPMS cells follow the map
    (48 zero crossings around circles at r 21 / 25 / 29 mm).
  - *IO-18 export:* done by IO-18 (2026-12-06, S12 refinement log). Conformal struts are an
    ordinary `BeamGraph` (a `LatticeNode::beams` node), which IO-18 maps 1:1 to 3MF beams.
  - Extra cases: sphere (792 nodes / 2040 beams analytic; gyroid shell watertight, 1 006 432
    triangles); sweep along an open arc (351 nodes, 566 beams, beams across the path exactly the
    cell size) and a closed ring (2050 nodes, 3650 beams, 73 beams in each 1/50 of the ring;
    gyroid watertight). Map inverses ≤ 4e-13 mm; Jacobians vs central differences 2.5e-9
    (cylinder, sphere), 1e-4 (ring), 1.4e-2 (arc, see leftovers). Lipschitz: worst measured
    |Δf| / (L|Δp|) 0.37 over five graphs (factor 1.25); 2 M pairs per map and kind give at most
    0.47 of the bound without the factor (`measure_conformal_lipschitz`, ignored); every sampled
    value lies in its box's interval. Feature: the tube lattices repeat every 1/24 turn (gyroid
    9.8e-14, struts 6e-5 = the clip bisection tolerance), the tube gyroid meshes watertight
    through `implicit.to_mesh`; JSON of a lattice without a mapping is unchanged (no
    `conformal` key).
- **Deviations.** (1) The node holds a closed enum `ConformalMap` (`Arc<ConformalMap>`), not
  `Arc<dyn UvwMap>`: the `AMGI` codec must store and rebuild maps; the trait stays public for
  kernels and tests. (2) `map` is for TPMS only; conformal struts are a `BeamGraph` built by
  `BeamGraph::from_conformal` (chords between mapped nodes), as the design note §11 planned; a
  map on a strut or beam lattice is refused. (3) A conformal lattice is empty outside the map's
  domain (between the radii; one polar cell left out at each sphere pole, where the cells
  around shrink to nothing; within the path radius); struts are clipped to the same domain.
  (4) The feature places the cylinder / sphere on the lattice Z axis through the body box centre
  (turned by the rotation fields) and takes the outer radius to the farthest body-box corner;
  the cell size X is radial / across the path, Z axial / along it; spherical polar cells = cells
  around / 2. The 16 : 1 cell-ratio limit of IMP-06 applies to the cell sizes over the whole
  domain (`MAX_STRETCH_RATIO`), so a small inner radius with many cells around is refused with a
  hint.
- **Leftovers.** (1) ~~IO-18 export of conformal beam graphs is untested until IO-18 lands.~~
  **Closed by IO-18 (2026-12-06):** the IMP-09 tube struts (960 nodes, 1560 beams) export
  through `scene_from_document` with `ExportPrep::lattice_beams` as 3MF beams, pass lib3mf and
  the consolidated XSD, and read back with the same node count, beam count and bit-identical
  radii (`crates/amg-features/tests/io_lattice_export.rs`; Done-when item 3 of the IO-18 row in
  S12). No `amg-implicit` change was needed. (2) No
  GPU path for mapped TPMS (`Backend::Auto` falls back to the CPU). (3) No bench: the vision
  doc has no IMP-09 budget; the tube lattices build in 0.03 s (struts) and the tube gyroid
  meshes in 1.5 s (h 0.5, CPU). (4) The sweep map's ∇s uses curvature interpolated between path
  samples (continuous, so the Lipschitz bound holds; the earlier per-segment exact form jumped
  between Hermite pieces and broke it 3×); on a tight open arc it is 1.4 % off the finite
  difference Jacobian, which only affects the Newton foot of a TPMS along that path, not its
  bound. (5) The outer radius from the body-box corner is conservative: for a ball it is √3 ×
  the radius, which raises the stretch ratio (a spherical map may need fewer cells around or a
  larger inner radius than the body alone would). (6) Body-conformal maps (volumetric
  parameterisation of an arbitrary body) remain a later note, as planned.

### 2026-12-06 - IMP-14 Stochastic (Voronoi foam) lattice (lane C)
- **Landed.** `crates/amg-implicit/src/lattice/stochastic.rs`: `jittered_seeds` (one seed per
  grid cell, anchored at the world origin, offsets from a SplitMix64 hash of seed and cell index,
  so overlapping bounds share seeds), `Delaunay` (own Bowyer–Watson: enclosing tetrahedron,
  Morton-order insertion, visibility walk with a scan fallback, cavity = the connected
  tetrahedra whose circumsphere strictly contains the point by `robust::insphere`, slot reuse,
  edge-keyed adjacency; exact `robust::orient3d` for the walk) and `BeamGraph::stochastic`
  (seeds `SEED_MARGIN` = 2 spacings beyond the bounds, Voronoi edges = adjacent real
  tetrahedra whose segment box meets the bounds, vertices joined by edges < `MIN_BEAM_LENGTH`
  merged, duplicate edges dropped, then the shared `periodic::clip_to_region`). New dependency
  `robust =1.2.0` in amg-implicit (already used by amg-mesh, MIT / Apache-2.0, ADR-012;
  THIRD_PARTY row extended). Feature: `LatticeCellParam::Stochastic { seed: u32 }` in
  `amg-features::implicit::lattice` (built in the recompute job 0.9 → 0.98 with progress and
  cancel; graded thickness gives per-node radii through `BeamGraph::graded`); the dialog gains a
  third family **Voronoi foam** (pictogram generated from a real foam in a unit cube) with a
  **Seed** field (`FieldKind::Int`, 0 … u32::MAX); for a foam the per-axis sizes, Mapping and
  Rotate lattice hide and are not applied; the live guide draws one foam cell (the seed spacing)
  and notes "Voronoi foam: mean strut … mm, cells about … mm wide, about N cells". Signatures
  under "IMP-14 as built" in Interfaces.
- **Cell size.** The Done-when ties the cell size to the mean beam length, so `mean_cell` is the
  mean strut length and the seeds are spaced `SPACING_PER_MEAN_CELL` = 2.33 × it: on
  `JITTER` = 0.8 grids the mean Voronoi edge is 0.429 × the spacing (8 seeds, 100 mm box,
  0.4247–0.4331; Poisson–Voronoi gives 0.435), measured by the ignored
  `measure_stochastic_edge_ratio`. A foam cell is therefore about 2.3 × the "cell size" wide; the
  tooltip and the guide note say so. Owner question QUESTIONS #114 (keep this, or make the cell
  size the cell width).
- **Evidence** (`crates/amg-implicit/tests/stochastic.rs`, 10 tests + 1 ignored, optimised test
  build):
  - *Done-when 1* (`delaunay_of_10k_jittered_seeds_has_empty_circumspheres`): 10 648 jittered
    seeds (22³, 1 mm spacing) → 70 106 tetrahedra (6.58 per seed) in 0.09 s; every tetrahedron
    positively oriented by exact `orient3d`, adjacency symmetric with matching faces, every seed
    a vertex, no hull face inside the point set; **13 682 094 exact `insphere` tests** (every
    seed within 1.5 circumradii of each tetrahedron, all seeds for ill-conditioned ones), none
    strictly inside. Independent check (`delaunay_passes_an_independent_i128_check_on_quantised_seeds`):
    seeds quantised to 2⁻¹⁶ mm, an i128 determinant written in the test agrees in sign with
    `robust::insphere` on all 1 775 896 tested pairs and finds every sphere empty. Degenerate
    input (`delaunay_of_a_degenerate_grid_is_valid`): a perfect 9³ grid (8 cospherical points per
    cube) gives 3 072 tetrahedra (6 per cube), no flat one, volume exactly the box (1 728 mm³),
    12 288 cospherical tests ≤ 0; a duplicate point is skipped.
  - *Done-when 2* (`same_seed_gives_a_bit_identical_beam_graph`): sphere r 15, 3 mm cell: 458
    nodes, 664 beams; positions and radii equal bit for bit on a rerun and on 1- and 4-thread
    pools, equal `content_hash`; seed 43 gives another hash; every node inside the region. The
    feature (`crates/amg-features/tests/implicit_stochastic.rs`) gives the same graph hash in a
    second document.
  - *Done-when 3* (`mean_beam_length_matches_the_target_cell`, unclipped struts with the midpoint
    in the box): 2 mm cell 0.9865 / 0.9885 of target (8 850 / 8 724 beams), 5 mm 0.9856 / 0.9939,
    8 mm 0.9720 / 0.9731 (limit ±15 %). Clipped to a 100 mm cube the mean over all beams,
    boundary stubs included, is 4.64 mm at 5 mm (reported).
  - *Done-when 4* (`budget_100mm_part_at_5mm_mean_cell`, asserted under `AMG_STRICT_TIMING=1`;
    bench `budget/implicit-stochastic-100mm-5mm` in `benches/stochastic.rs`): a 100 mm cube
    (rounded 5 mm), 5 mm mean cell, seed spacing 11.65 mm: 5 588 nodes, 9 432 beams in
    **0.024 s** (optimised test build; budget 5 s). Bench (release, criterion, 20 samples): **24.3 ms** median
    (23.8–24.8 ms); `implicit/delaunay-10k` 96.3 ms; `implicit/stochastic-100mm-1mm` (552 677 nodes,
    1 066 870 beams) 1.30 s.
  - *Done-when 5* (`stochastic_foam_meshes_watertight_and_manifold`): foam (3 mm cell, 0.9 mm
    struts) in a 24 × 18 × 12 mm box with a 1 mm skin (`InBody`), raw at 0.15 mm: 393 708
    triangles, closed, manifold, oriented, not inverted, no self-intersections, 1.05 s; the bare
    foam in a sphere through the default options (decimated) is watertight too. Feature level: a
    foam in a 30 mm sphere mesh with a 1 mm skin through `implicit.to_mesh` at 0.25 mm is closed,
    manifold and oriented. Golden `tests/golden/implicit/lattice_stochastic_foam.toml` (12 mm box,
    3 mm cell, raw 0.25 mm; 16 804 triangles, watertight).
  - *Feature* (`implicit_stochastic.rs`, 4 tests): seed and cell-size edits change the graph,
    undo / redo restore exact graph hashes; JSON `"cell":{"stochastic":{"seed":3}}` round-trips
    byte-identically; graded foam radii equal the ramp at every node (worst error < 1e-12 mm);
    differing per-axis sizes, a mapping and a 0.001 mm cell (too many seeds) are refused on
    `cell_size` / `mapping`; **3MF export** through IO-18's path (`scene_from_document` with
    `ExportPrep::lattice_beams`): the foam is written as beams (no mesh) and a strict read gives
    the same nodes bit for bit, the same beams and bit-identical radii, sphere caps.
  - *Dialog* (unit tests in `lattice_dialog.rs` and `pictogram.rs`; kittest
    `lattice_dialog_builds_a_voronoi_foam`): the foam family shows Seed and hides the galleries,
    Size per axis, Mapping and Rotate lattice; hidden mapping / per-axis / rotation values are not
    applied; a seed out of range is refused on its field; the guide note and the 12-edge foam cell
    show; the preview of a 5 120-triangle sphere settles in 164 ms (slowest frame 1.1 ms; under
    the busy grace, the foam is built in the preview job like every lattice) and OK commits
    `Stochastic { seed: 5 }` with health Ok. `hit_targets::every_command` still passes (the foam
    shows fewer rows than the strut family). The family icon row is a visible change of the
    IMP-15 dialog, for the owner's look.
- **Deviations.** (1) `LatticeCellParam::Stochastic { seed: u32 }`, not u64: exact in the
  dialog's integer field and in JSON readers limited to 2⁵³; `BeamGraph::stochastic` takes u64.
  (2) `mean_cell` = mean strut length (see Cell size). (3) A foam has one cell size, no mapping,
  and ignores the rotation (an isotropic foam; the seed grid is anchored at the world origin).
  (4) The Delaunay uses a far enclosing tetrahedron, not a symbolic infinite vertex, so very
  flat hull tetrahedra of the seed set can be missing; seeds extend 2 spacings beyond the
  bounds, so no Voronoi edge inside the bounds is affected.
- **Leftovers.** (1) Owner question #114 (cell size meaning). (2) Like `from_periodic`, a beam
  with both ends outside the body is dropped even if it crosses a thin part of the body. (3)
  Short Voronoi edges are kept (only < 1e-3 mm are merged); an optional collapse of struts
  shorter than their diameter would make foams more printable. (4) No GPU path (beam graphs are
  CPU-evaluated, as before).

## Interface changes
None yet (the spec has not reached `Ready`). IMP-01 (2026-12-01), IMP-02 (2026-12-01) and IMP-04 (2026-12-01) changed no other lane's code. IMP-13 (2026-12-02) changed `amg-features::io::export` (recorded in S12) and the `amg-ui` framework (module line, one pictogram; recorded in S11). IMP-16 (2026-12-02) changed no other lane's code (additive `amg-implicit` API only; `ImplicitError` gains a `FieldExpr` variant, which `amg_features::implicit`'s `From<ImplicitFeatureError>` maps to `FeatureError::Kernel` until IMP-08 / IMP-15 map it to an input error). IMP-08 (2026-12-02) maps it to `FeatureError::InvalidValue { field: "expression" }` and changed the `amg-ui` framework additively: five `FEATURE_SET` entries in `crates/amg-ui/src/icons.rs` (`IMPLICIT_COMBINE`, `IMPLICIT_FROM_BODY`, `IMPLICIT_OFFSET`, `IMPLICIT_SHELL`, `IMPLICIT_TO_MESH`) with their SVGs in `assets/icons/cmd/` (recorded in S11); no other lane's code changed. IMP-15 (2026-12-02) changed the `amg-ui` framework additively: one `FEATURE_SET` entry (`IMPLICIT_LATTICE`, `assets/icons/cmd/implicit-lattice.svg`) and `widgets::ChoiceField` button rows of more than `MAX_ROW_BUTTONS` (4) options wrapping into balanced rows (recorded in S11); no other lane's code changed (faces of imported STEP bodies cannot be referenced because `io.import_brep` emits no naming: proposed to S12 in QUESTIONS, not changed). IMP-17 (2026-12-02) changed no other lane's code: additive `amg-mesh` decimation API (lane C; recorded in S07 Interface changes), additive `MeshReport` fields, and the removal of `amg_features::implicit::{has_lattice, MeshPurpose::opts_for}` (lane C, IMP-15 helpers). IMP-10 (2026-12-05) changed the `amg-ui` framework additively: one `FEATURE_SET` entry (`IMPLICIT_CONNECT`, `assets/icons/cmd/implicit-connect.svg`; recorded in S11); no other lane's code changed. IMP-09 (2026-12-06) changed no other lane's code: additive `amg-implicit` lattice API and `amg-features::implicit` / `amg-ui` test changes in lane C modules only; it calls the existing `pub(crate)` `amg_features::solid::pattern::path::resolve_path` (lane B) unchanged. IMP-14 (2026-12-06) changed no other lane's code: additive `amg-implicit` API (`lattice::stochastic`, `BeamGraph::stochastic`) with the new dependency `robust =1.2.0` (THIRD_PARTY row extended), `LatticeCellParam::Stochastic` and dialog fields in `amg-features::implicit`, and a kittest in `crates/amg-ui/tests/implicit_lattice_dialog.rs` (lane C test); no `amg-ui` framework change (the Seed uses the existing `FieldKind::Int`).
### 2026-12-01: IMP-11 (lane C; amg-doc, additive, recorded in S01 Interface changes)
- `amg_doc::stub::SdfGraph` is `pub use amg_implicit::SdfGraph`; `StubBodyCodec` writes implicit
  bodies as `AMGI` (`SdfGraph::write_binary`) and reads them with `read_binary`; the legacy
  `stub:implicit` tag decodes to `SdfGraph::default()` (the empty solid). Doc comment of
  `BodyGeom::Implicit` updated. No other `amg-doc` change.
### 2026-11-08: from the S14 refinement (lane F, additive; needed by GEN-07)
- GEN-07 calls `SampledGrid::from_dense` with signed distances in mm (negative inside) on a cubic
  grid (S14 resamples and redistances the density first, `docs/notes/generative-design.md` §8.1).
  The result must be a `GridKind::Distance` grid, or `from_dense` takes a `kind: GridKind`
  argument (IMP-12 picks one).
- GEN-07 builds a graph `Grid ∪_blend MeshSdf(preserves) − (MeshSdf(obstacles) ⊕ offset)` and
  meshes it with `to_mesh` (IMP-04). No other change.

- Coordinator follow-up (2026-12-01): `amg_features::implicit::link()` is now called from
  `amg-app` (`main.rs`, next to `mesh::link()`) and `amg_script::link()`, one line each, so
  `implicit.primitive` is registered in the app and in scripts (lane D / scripting code, additive).

### 2026-12-02: IMP-12 (lane C; resolves the S14 choice above)
- `SampledGrid::from_dense` takes a `kind: GridKind` argument (`dims` = samples per axis,
  ≥ 2; values at the corners, x fastest). GEN-07 passes `GridKind::Distance` with distances
  in mm. Additive: `bake_mesh`, `with_baked_meshes`, `Node::Grid`, `GridKind`, accessors,
  `Tape::grids`, `OpCode::Grid`, `AMGI` tag 8. No other lane's code changed.

### 2026-12-02: from IO-20 (lane G; test change in `amg-features/tests/implicit_lattice.rs`)
- `io.import_brep` now names imported bodies by index (S12 IO-20, QUESTIONS #106 option a), so
  the IMP-15 test-only feature `NameFaces` (`test.imp15_name_faces`) is removed:
  `lattice_open_faces_and_solid_regions_on_a_step_part` picks the open face and the solid-region
  face straight on the `io.import_brep` body of `filleted_box.step`. No change in
  `amg-features::implicit` or `amg-implicit`; the IMP-15 leftover (1) is done.

### 2026-12-05: IMP-10 (lane C; `amg-ui` framework, one line, additive)
- One UI-24 pictogram in `icons::cmd::FEATURE_SET`: `IMPLICIT_CONNECT`
  (`assets/icons/cmd/implicit-connect.svg`) for Automated Modeling (`implicit.connect`, UI-05
  generic dialog, Design > Solid > Create). Recorded in S11. No other framework change.
- Requested, not changed (lane D): a mesh-triangle pick under the `MESH_FACE_GROUP` filter
  should become the face group's `TopoRef` (`BodyNaming::groups`) instead of the provisional
  `ui.mesh.triangle` reference (IMP-10 leftover 2).

### 2026-12-06: IMP-09 (lane C; no other lane's code changed)
- Additive `amg-implicit` API (lane C): `lattice::conformal` (see "IMP-09 as built"),
  `LatticeNode.map` (the node is `#[non_exhaustive]`, so the new field is not breaking for
  other crates), tape ops `MapTpms` / `MapEmpty`, `AMGI` lattice kind tag 3 (no version
  change). `amg-features::implicit` (lane C): `LatticeFeature.conformal` (serde default; existing
  JSON round-trips byte-identically), `ConformalParam`, `ConformalValues`, `conformal_values`,
  `conformal_radii`, `MAX_CELLS_AROUND`; dialog fields in `lattice_dialog.rs`.
- Uses, unchanged: `amg_features::solid::pattern::path::resolve_path` (lane B, `pub(crate)`) to
  chain the path curves; no `amg-ui` framework change (the Mapping fields use the existing UI-05
  `Choice`, `Expr`, `Selection` kinds with `visible_if`).

### 2026-12-06: IMP-14 (lane C; no other lane's code changed)
- Additive `amg-implicit` API (lane C): `lattice::stochastic` (see "IMP-14 as built"), the
  dependency `robust =1.2.0` (same pin as amg-mesh; THIRD_PARTY row extended).
  `amg-features::implicit` (lane C): `LatticeCellParam::Stochastic { seed }` (the enum is
  `#[non_exhaustive]`; existing JSON is unchanged), `is_stochastic`, the dialog's `foam` family
  and `seed` field, the foam pictogram. No `amg-ui` framework change; the kittest is in the lane C
  test file `crates/amg-ui/tests/implicit_lattice_dialog.rs`.
