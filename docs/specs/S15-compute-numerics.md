# S15 — GPU compute & numerics library

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P1 |
| **Crates** | `amg-compute` (foundation layer) |
| **Lane** | F |
| **Depends on** | S00 (FND-03 core types, FND-04 `JobCtx`, FND-09 `Gpu`, FND-08 bench harness) |
| **Parity** | — (enabler for S08, S13, S14, S16) |

## Summary
Shared numeric building blocks so FEA, topology optimization, implicit modeling and AM
analyses don't each reinvent them: GPU buffer/kernel helpers, reductions/scans, sparse
matrices, iterative and direct solvers, eigen solvers, voxel/brick grids.

The design note [`docs/notes/compute-numerics.md`](../notes/compute-numerics.md) has the GPU
constraints, the precision and determinism policy, the grid layout and the solver choices, with
sources.

## Scope
**In:**
- A thin layer over `amg_jobs::gpu`: typed GPU vectors, a dispatch context, a WGSL prelude,
  timestamps (CMP-07).
- Runtime precision selection (CMP-07): numeric kernels in f64 where the device has wgpu
  `SHADER_F64`, in f32 with f64 iterative refinement on the CPU where it does not (note §2.1,
  ADR-004 note of 2026-11-09). Both paths are tested.
- GPU primitives with CPU references: reduce, dot, scan, compaction, segmented reduce, stable
  radix sort, atomic counters (CMP-01).
- Dense voxel grids and sparse brick grids, CPU and GPU, with generated WGSL accessors (CMP-02).
- Symmetric sparse matrices (upper CSR), CPU SpMV, faer Cholesky / LDLᵀ / LBLᵀ with symbolic
  reuse, memory estimate, pivot report and inertia (CMP-03); nested-dissection ordering (CMP-10).
- Shift-invert Lanczos for vibration and buckling pencils (CMP-04); LOBPCG (CMP-09).
- Operator and preconditioner traits, CPU and GPU PCG, Jacobi / block-Jacobi / Chebyshev,
  mixed-precision refinement (CMP-08); geometric multigrid on structured grids (CMP-05);
  smoothed-aggregation AMG (CMP-11); optional CUDA backend (CMP-06).
- Structured test problems for benchmarks (`testprob`).

**Out:**
- Element formulations, assembly, constraints (S13 `amg-fem`; S14 owns the H8 voxel operator).
- SDF evaluation and its WGSL interpreter (S08); the brick grid is only its storage.
- Rendering kernels (S10).
- Non-symmetric sparse LU (no P1 consumer; faer has it, add when needed — note §5).
- Emulated-double (df64) GPU kernels (note §2.1). Native f64 kernels are in scope where the
  device supports them.

## Design
- **GPU constraints** (note §1): DX12 with FXC by default, so no subgroups and no `f16` shader
  type. f64 exists only where wgpu reports `SHADER_F64`, which in wgpu 30 is Vulkan only (not
  DX12, not WARP, not Metal). Kernels use shared memory and barriers only. f16 data is packed two per `u32`
  (`pack2x16float`/`unpack2x16float`). Bindings stay under the device's storage-binding limit;
  1-D launches fold into 2-D grids past 65 535 workgroups.
- **Precision** (note §2.1; open question 1 as re-resolved on 2026-11-09; ADR-004 note): numeric
  kernels are written once over a WGSL alias `real` and compiled as f64 where the device has
  `SHADER_F64`, as f32 otherwise. The precision is a runtime value (`Precision`), resolved once
  per device from a `PrecisionPolicy` (default `Auto`; `AMG_COMPUTE_PRECISION=auto|f32|f64`
  overrides it for tests and diagnostics). The f64 path solves to the requested tolerance
  directly. The f32 path (the default DX12 device, WARP) gets its accuracy from mixed-precision
  iterative refinement with f64 residuals on the CPU. `solve_gpu` is the one place that picks
  the path; callers build their operator in the resolved precision. Both paths are tested
  (Testing). Every GPU routine has an f64 (or exact integer) CPU reference with the same
  semantics. Integer and storage kernels (scan, compaction, sort, brick grids) do not depend on
  the precision.
- **Determinism** (note §2.2): CPU results are bit-identical across runs and thread counts; GPU
  results are bit-identical across runs on one device. No float atomics; deterministic allocation
  by mark → scan → scatter.
- **Primitives** (note §3): reduce-then-scan (portable; no decoupled look-back), LSD radix sort
  with 8-bit digits, fixed-tree reductions.
- **Grids** (note §4): `BrickGrid<T>` is a fixed two-level tree (dense root over 64³-cell tiles,
  512-slot tile nodes, brick pool), bricks of 8³ cells with an optional apron, two fill codes for
  empty space. GPU mirror with generated WGSL accessors. `DenseGrid<T>` for voxel fields.
- **Direct** (note §5): faer `=0.23.2` (the workspace pin). Upper-triangle CSR is passed to faer
  as lower CSC without a copy. Symbolic analysis is reusable across numeric factorisations
  (shifts, Newton steps).
- **Eigen** (note §6): thick-restart shift-invert Lanczos, vibration and buckling transforms, the
  factorisation as a callback, Sturm-count check for band searches.
- **Iterative** (note §7): PCG generic over a crate-private `VectorBackend` (ADR-004 amendment),
  full-storage `GpuCsr<R>` (f32 or f64 values), Chebyshev–Jacobi smoothers shared with S13's p-multigrid, matrix-free
  geometric multigrid for voxel grids.

## Interfaces
Signatures other crates rely on (`amg-implicit`, `amg-fem`, `amg-topopt`, `amg-am`). Types from
`amg-core`: `Cancelled`, `Diagnostic`, `Severity`, `Point3`. From `amg-jobs`: `JobCtx`, and from
`amg_jobs::gpu`: `Gpu`, `GpuError`, `Readback`, `ComputePipelineDesc`, `wgpu` (re-exported).
New dependencies: `half` (MIT/Apache-2.0, feature `bytemuck`), `faer =0.23.2`
(`std`, `sparse-linalg`), `rayon`, `bytemuck`, `blake3`; `cudarc` behind `cuda`.
Cargo features: `gpu` (default, needs `amg-jobs/gpu`), `cuda` (CMP-06), `metis` (CMP-10, only
if chosen there). Precision is never a Cargo feature: it is chosen at runtime per device
(`amg_compute::precision`). GPU numeric types are generic over `R: GpuReal` (f32 or f64) with
`f32` as the default type parameter, so `dyn GpuOperator` still means the f32 operator.

```rust
// ───────────── amg_compute (crate root) ─────────────
pub use half::f16;

#[derive(Debug, thiserror::Error)]
pub enum ComputeError {
    #[error(transparent)] Gpu(#[from] amg_jobs::gpu::GpuError),
    #[error(transparent)] Cancelled(#[from] amg_core::Cancelled),
    #[error("buffer `{label}` needs {bytes} bytes; the device binding limit is {limit}")]
    TooLarge { label: String, bytes: u64, limit: u64 },
    #[error("invalid matrix: {0}")] InvalidMatrix(String),
    #[error("matrix is not positive definite: pivot {pivot:e} at row {row}")]
    NotPositiveDefinite { row: usize, pivot: f64 },
    #[error("singular matrix at row {row}")] Singular { row: usize },
    #[error("not converged after {iterations} iterations (relative residual {residual:e})")]
    NotConverged { iterations: u32, residual: f64 },
    #[error("invalid shape: {0}")] Shape(String),
    /// E.g. an f64 kernel or `PrecisionPolicy::RequireF64` on a device without `SHADER_F64`.
    #[error("not supported on this device: {0}")] Unsupported(String),
    /// E.g. an unknown `AMG_COMPUTE_PRECISION` value.
    #[error("invalid setting: {0}")] Config(String),
}
impl amg_core::Diagnostic for ComputeError { /* user_message, hint, severity, is_cancelled */ }
pub type ComputeResult<T> = Result<T, ComputeError>;

/// Where a solver runs. `Cuda` exists only with feature `cuda` (CMP-06).
#[derive(Clone, Debug)]
pub enum SolverDevice {
    Cpu,
    Wgpu(std::sync::Arc<amg_jobs::gpu::Gpu>),
    #[cfg(feature = "cuda")] Cuda(std::sync::Arc<cuda::CudaDevice>),
}
impl SolverDevice {
    /// `Cpu` → F64; `Wgpu` → `policy.resolve(gpu)`; `Cuda` → F64 unless `ForceF32`.
    pub fn precision(&self, policy: precision::PrecisionPolicy) -> ComputeResult<precision::Precision>;
}

// ───────────── amg_compute::precision (CMP-07) ─────────────
/// Floating-point precision of GPU numeric kernels.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Precision { F32, F64 }
/// How the precision is chosen for a device.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PrecisionPolicy {
    /// F64 iff the device has `SHADER_F64`, else F32 (the owner's policy; the default).
    #[default] Auto,
    /// The f32 + refinement path on any device (tests both paths on one f64-capable device).
    ForceF32,
    /// Errors with `Unsupported` on a device without `SHADER_F64` (the f64 test gate).
    RequireF64,
}
/// `auto` | `f32` | `f64`, case-insensitive; unset or empty = `Auto`.
pub const PRECISION_ENV: &str = "AMG_COMPUTE_PRECISION";
impl PrecisionPolicy {
    /// Errors with `Config` on any other value.
    pub fn parse(value: Option<&str>) -> ComputeResult<PrecisionPolicy>;
    pub fn from_env() -> ComputeResult<PrecisionPolicy>;
    pub fn resolve(self, gpu: &Gpu) -> ComputeResult<Precision>;
}
/// `Precision::F64` iff `gpu.has(wgpu::Features::SHADER_F64)`.
pub fn device_precision(gpu: &Gpu) -> Precision;
/// Scalars GPU numeric kernels are instantiated for: f32 and f64.
pub trait GpuReal: bytemuck::Pod + std::fmt::Debug + Send + Sync + sealed::Sealed + 'static {
    const PRECISION: Precision;
    /// `"f32"` or `"f64"`: the WGSL type the prelude binds to `real`.
    const WGSL: &'static str;
    fn from_f64(v: f64) -> Self;
    fn to_f64(self) -> f64;
}
impl GpuReal for f32 {} impl GpuReal for f64 {}

// ───────────── amg_compute::gpu (CMP-07) ─────────────
/// Typed storage buffer. Usage always includes STORAGE | COPY_SRC | COPY_DST.
pub struct GpuVec<T: bytemuck::Pod> { /* wgpu::Buffer, len, PhantomData<T> */ }
impl<T: bytemuck::Pod> GpuVec<T> {
    /// Errors with `TooLarge` when `len * size_of::<T>()` exceeds the binding limit.
    pub fn zeroed(gpu: &Gpu, label: &str, len: u64) -> ComputeResult<Self>;
    pub fn from_slice(gpu: &Gpu, label: &str, data: &[T]) -> ComputeResult<Self>;
    pub fn len(&self) -> u64;
    pub fn is_empty(&self) -> bool;
    pub fn buffer(&self) -> &wgpu::Buffer;
    pub fn binding(&self) -> wgpu::BindingResource<'_>;
    pub fn write(&self, gpu: &Gpu, offset: u64, data: &[T]);          // queue.write_buffer
    pub fn read(&self, gpu: &Gpu) -> Readback<T>;                      // whole vector
    pub fn read_range(&self, gpu: &Gpu, range: std::ops::Range<u64>) -> Readback<T>;
}
/// CMP-05 addition (diagnostic): buffers amg-compute created on the calling thread (vectors,
/// uniforms, its own staging buffers; not the transient `amg_jobs` readback staging).
pub fn buffers_created_on_this_thread() -> u64;

/// A compiled kernel: pipeline + workgroup size (from the `WG` override, default 256).
#[derive(Clone)]
pub struct Kernel { /* Arc<wgpu::ComputePipeline>, workgroup: [u32; 3], label */ }
impl Kernel {
    /// Prepends `prelude_wgsl(Precision::F32)` to `wgsl`; cached through `Gpu::compute_pipeline`.
    pub fn new(gpu: &Gpu, label: &str, wgsl: &str, entry: &str, constants: &[(&str, f64)]) -> ComputeResult<Self>;
    /// Same with the prelude for `precision` (`alias real = f64;` for F64). Errors with
    /// `Unsupported` for F64 on a device without `SHADER_F64`. The pipeline cache keys on the
    /// full source, so both variants of one kernel are cached side by side.
    pub fn with_precision(gpu: &Gpu, label: &str, wgsl: &str, entry: &str, constants: &[(&str, f64)],
                          precision: Precision) -> ComputeResult<Self>;
    pub fn precision(&self) -> Precision;
    pub fn workgroup(&self) -> [u32; 3];
    /// `entries[i]` is bound at `@binding(i)` of `@group(group)`.
    pub fn bind_group(&self, gpu: &Gpu, group: u32, entries: &[wgpu::BindingResource<'_>]) -> wgpu::BindGroup;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UniformSlot { pub offset: u64, pub size: u64 }
/// Records dispatches into one encoder; submits in batches. Not Sync; one per job.
pub struct ComputeCtx { /* Arc<Gpu>, Option<wgpu::CommandEncoder>, uniform arena, timestamps */ }
impl ComputeCtx {
    pub fn new(gpu: std::sync::Arc<Gpu>, label: &str) -> Self;
    pub fn gpu(&self) -> &Gpu;
    /// Copies `params` into the uniform arena (256-byte slots); valid until `submit`.
    pub fn uniform<P: bytemuck::Pod>(&mut self, params: &P) -> UniformSlot;
    pub fn uniform_binding(&self, slot: UniformSlot) -> wgpu::BindingResource<'_>;
    pub fn dispatch(&mut self, k: &Kernel, groups: &[&wgpu::BindGroup], workgroups: [u32; 3]);
    /// One thread per element for `n` elements; folds into 2-D past 65 535 workgroups.
    pub fn dispatch_1d(&mut self, k: &Kernel, groups: &[&wgpu::BindGroup], n: u64);
    pub fn copy<T: bytemuck::Pod>(&mut self, src: &GpuVec<T>, dst: &GpuVec<T>);
    pub fn submit(&mut self);
    /// Submits and blocks until the GPU is idle. Job threads only (never the UI thread).
    pub fn finish(&mut self, ctx: &JobCtx) -> ComputeResult<()>;
    /// GPU time per labelled dispatch since the last call; empty without TIMESTAMP_QUERY.
    pub fn take_timings(&mut self) -> Vec<(String, std::time::Duration)>;
    /// CMP-08 addition: GPU start and end per dispatch (same timings as `take_timings`).
    pub fn take_spans(&mut self) -> Vec<DispatchSpan>;
}
/// CMP-08 addition. Times from an arbitrary device epoch (gaps between dispatches measurable).
#[derive(Clone, Debug, PartialEq)]
pub struct DispatchSpan { pub label: String, pub start: std::time::Duration, pub end: std::time::Duration }
/// `amg_linear_id(gid, nwg) -> u32`, `WG` override, `alias real = f32;` (or `f64`), shared constants.
pub fn prelude_wgsl(precision: Precision) -> &'static str;

// ───────────── amg_compute::prim (CMP-01) ─────────────
#[derive(Clone, Copy, Debug, PartialEq, Eq)] pub enum ReduceOp { Sum, Min, Max }
#[derive(Clone, Copy, Debug, PartialEq, Eq)] pub enum ScanKind { Exclusive, Inclusive }
/// Element types the reductions accept: f32, f64 (needs `SHADER_F64`), u32, i32.
pub trait ReduceScalar: bytemuck::Pod + sealed::Sealed {}

/// Cached pipelines for all primitives plus reusable scratch buffers.
pub struct Primitives { /* kernels, scratch pool */ }
impl Primitives {
    /// f64 pipelines are built lazily and only on a device with `SHADER_F64`; an f64 call on
    /// any other device returns `Unsupported`.
    pub fn new(gpu: &Gpu) -> ComputeResult<Self>;
    /// Writes the result to `out[out_index]` (stays on the GPU; no readback).
    pub fn reduce<T: ReduceScalar>(&self, cx: &mut ComputeCtx, op: ReduceOp, input: &GpuVec<T>,
                                   out: &GpuVec<T>, out_index: u64) -> ComputeResult<()>;
    pub fn dot<R: GpuReal>(&self, cx: &mut ComputeCtx, a: &GpuVec<R>, b: &GpuVec<R>,
                           out: &GpuVec<R>, out_index: u64) -> ComputeResult<()>;
    /// `total` (optional) receives the sum of all inputs (the allocation size).
    pub fn scan(&self, cx: &mut ComputeCtx, kind: ScanKind, input: &GpuVec<u32>, output: &GpuVec<u32>,
                total: Option<(&GpuVec<u32>, u64)>) -> ComputeResult<()>;
    /// Keeps `values[i]` where `flags[i] != 0`, in order; `count[0]` = kept count.
    pub fn compact(&self, cx: &mut ComputeCtx, flags: &GpuVec<u32>, values: &GpuVec<u32>,
                   out: &GpuVec<u32>, count: &GpuVec<u32>) -> ComputeResult<()>;
    /// Segment s covers `values[offsets[s]..offsets[s+1]]`; empty segments give the identity.
    pub fn segmented_reduce<R: GpuReal>(&self, cx: &mut ComputeCtx, op: ReduceOp, values: &GpuVec<R>,
                                        offsets: &GpuVec<u32>, out: &GpuVec<R>) -> ComputeResult<()>;
    /// Stable LSD radix sort of the low `key_bits` bits (1..=32). `values` move with keys.
    pub fn sort(&self, cx: &mut ComputeCtx, keys: &mut GpuVec<u32>, values: Option<&mut GpuVec<u32>>,
                key_bits: u32) -> ComputeResult<()>;
}
/// One-element `u32` counter for atomic slot allocation in user kernels (S16 A-buffer).
pub struct AtomicCounter { /* GpuVec<u32> */ }
impl AtomicCounter {
    pub fn new(gpu: &Gpu, label: &str) -> ComputeResult<Self>;
    pub fn reset(&self, cx: &mut ComputeCtx);
    pub fn binding(&self) -> wgpu::BindingResource<'_>;
    pub fn read(&self, gpu: &Gpu) -> Readback<u32>;
}
/// CPU references with identical semantics (f32 and f64 sums use the GPU's tree order).
pub mod cpu {
    pub fn reduce<T: super::ReduceScalar>(op: super::ReduceOp, v: &[T]) -> T;
    pub fn dot<R: GpuReal>(a: &[R], b: &[R]) -> R;
    pub fn scan(kind: super::ScanKind, v: &[u32]) -> (Vec<u32>, u32);
    pub fn compact(flags: &[u32], values: &[u32]) -> Vec<u32>;
    pub fn segmented_reduce<R: GpuReal>(op: super::ReduceOp, values: &[R], offsets: &[u32]) -> Vec<R>;
    pub fn sort(keys: &mut [u32], values: Option<&mut [u32]>, key_bits: u32);
}

// ───────────── amg_compute::grid (CMP-02) ─────────────
/// Cells per brick edge (fixed).
pub const BRICK_EDGE: u32 = 8;
/// Bricks per tile edge (fixed): a tile is 64³ cells.
pub const TILE_EDGE: u32 = 8;

/// Sample values a grid can hold: f16, f32, u8.
pub trait GridValue: bytemuck::Pod + Send + Sync + sealed::Sealed {
    fn to_f32(self) -> f32;
    fn from_f32(v: f32) -> Self;
}
/// Brick coordinate (cell coordinate / 8, floor).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BrickCoord(pub [i32; 3]);
impl BrickCoord {
    pub fn of_cell(ijk: [i32; 3]) -> BrickCoord;
    pub fn morton(self) -> u64;                       // relative to the grid's tile origin
}
/// Samples stored per brick: `(BRICK_EDGE + apron)³`. Apron 1 = 9³ corner samples (S08).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BrickLayout { pub apron: u32 /* 0 or 1 */ }
impl BrickLayout {
    pub const CELLS: BrickLayout = BrickLayout { apron: 0 };      // 512 cell values
    pub const CORNERS: BrickLayout = BrickLayout { apron: 1 };    // 729 corner samples
    pub fn samples_per_axis(self) -> u32;
    pub fn samples(self) -> usize;
}
/// Constant value of an empty region (S08: Fill0 = outside, Fill1 = inside).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)] pub enum Fill { Fill0, Fill1 }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)] pub struct BrickId(pub u32);
pub enum Slot<'a, T> { Brick(BrickId, &'a [T]), Fill(Fill) }

/// Sparse grid in index space: dense root over tiles, 512-slot tile nodes, brick pool.
/// World mapping (origin, cell size) belongs to the caller.
#[derive(Clone)]
pub struct BrickGrid<T: GridValue> { /* layout, fill: [T; 2], tile_origin, tile_dims, root, tiles, data */ }
impl<T: GridValue> BrickGrid<T> {
    /// `cell_box` = inclusive-exclusive cell range the grid may cover; errors with `Shape`
    /// when the root would exceed 2²⁴ tiles.
    pub fn new(layout: BrickLayout, fill: [T; 2], cell_box: ([i32; 3], [i32; 3])) -> ComputeResult<Self>;
    pub fn layout(&self) -> BrickLayout;
    pub fn fill_value(&self, f: Fill) -> T;
    pub fn brick_count(&self) -> usize;
    /// `data.len() == layout.samples()`, x fastest. Replaces an existing brick.
    pub fn insert(&mut self, b: BrickCoord, data: &[T]) -> ComputeResult<BrickId>;
    /// Marks an empty slot (or a whole tile with `set_tile_fill`) as Fill0 or Fill1.
    pub fn set_fill(&mut self, b: BrickCoord, f: Fill) -> ComputeResult<()>;
    pub fn set_tile_fill(&mut self, tile: [i32; 3], f: Fill) -> ComputeResult<()>;
    pub fn remove(&mut self, b: BrickCoord, f: Fill);
    pub fn lookup(&self, b: BrickCoord) -> Slot<'_, T>;
    pub fn brick_mut(&mut self, b: BrickCoord) -> Option<&mut [T]>;
    /// Value at a sample point (cell corner with apron 1, cell centre with apron 0).
    pub fn sample(&self, ijk: [i32; 3]) -> T;
    /// Trilinear in sample units (apron 1 only; one brick per lookup).
    pub fn trilinear(&self, p: [f64; 3]) -> f64;
    /// Copies apron samples from the neighbouring bricks (or the fill value).
    pub fn fill_aprons(&mut self);
    /// Reorders bricks by Morton code. Grids built in any order compare equal afterwards.
    pub fn canonicalize(&mut self);
    pub fn bricks(&self) -> impl Iterator<Item = (BrickCoord, &[T])> + '_;
    pub fn map<U: GridValue>(&self, f: impl Fn(T) -> U + Sync, fill: [U; 2]) -> BrickGrid<U>;
    pub fn bytes(&self) -> usize;
    /// blake3 over layout, fill, and the canonical brick list.
    pub fn content_hash(&self) -> [u8; 32];
}

/// Dense grid, x fastest.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseGrid<T> { pub dims: [u32; 3], pub data: Vec<T> }
impl<T: Copy + Default> DenseGrid<T> {
    pub fn new(dims: [u32; 3]) -> Self;
    pub fn index(&self, ijk: [u32; 3]) -> usize;
    pub fn get(&self, ijk: [u32; 3]) -> T;
    pub fn set(&mut self, ijk: [u32; 3], v: T);
}
impl DenseGrid<f32> { pub fn trilinear(&self, p: [f64; 3]) -> f64; }

/// GPU mirror. Bindings: meta (uniform), root, tiles, data (storage, read-only in user kernels).
pub struct GpuBrickGrid { /* buffers, layout, encoding, tile box, brick_count */ }
#[derive(Clone, Copy, Debug, PartialEq, Eq)] pub enum GpuEncoding { F16Packed, F32, U8Packed }
impl GpuBrickGrid {
    pub fn upload<T: GridValue>(gpu: &Gpu, g: &BrickGrid<T>) -> ComputeResult<Self>;
    pub fn download<T: GridValue>(&self, gpu: &Gpu, ctx: &JobCtx) -> ComputeResult<BrickGrid<T>>;
    /// GPU-side build: `mask[i] != 0` marks candidate brick i of `cell_box` in Morton order.
    /// Allocates bricks by scan (deterministic, same order as `canonicalize`); payloads are
    /// zero until the caller's kernel writes them; unmarked slots get `fill_of_unmarked`.
    pub fn allocate(cx: &mut ComputeCtx, prim: &Primitives, layout: BrickLayout, enc: GpuEncoding,
                    cell_box: ([i32; 3], [i32; 3]), mask: &GpuVec<u32>, fill: [f32; 2],
                    fill_of_unmarked: &GpuVec<u32> /* per tile: 0 = Fill0, 1 = Fill1 */) -> ComputeResult<Self>;
    pub fn brick_count(&self) -> u32;                 // known after `allocate`'s readback
    pub fn layout(&self) -> BrickLayout;
    pub fn encoding(&self) -> GpuEncoding;
    pub fn bindings(&self) -> [wgpu::BindingResource<'_>; 4];
    /// Read-write variant of `data` for the producing kernel.
    pub fn data_mut_binding(&self) -> wgpu::BindingResource<'_>;
}
/// WGSL declarations for the 4 bindings at `@group(group) @binding(first..first+3)` plus
/// `bg_slot(brick: vec3<i32>) -> u32`, `bg_sample(ijk: vec3<i32>) -> f32`,
/// `bg_trilinear(p: vec3<f32>) -> f32`, `bg_store(brick_index: u32, local: u32, v: f32)` (`writable`).
pub fn brick_grid_wgsl(group: u32, first_binding: u32, enc: GpuEncoding, writable: bool) -> String;

// ───────────── amg_compute::sparse (CMP-03) ─────────────
/// Symmetric matrix, upper triangle (diagonal included) in CSR, columns sorted per row.
#[derive(Clone, Debug, PartialEq)]
pub struct SymCsr { /* n, row_ptr: Vec<usize>, cols: Vec<u32>, vals: Vec<f64> */ }
impl SymCsr {
    /// Validates: row_ptr monotone, cols sorted, unique, `col >= row`, `< n`.
    pub fn from_raw(n: usize, row_ptr: Vec<usize>, cols: Vec<u32>, vals: Vec<f64>) -> ComputeResult<Self>;
    pub fn n(&self) -> usize;
    pub fn nnz(&self) -> usize;                       // stored (upper) entries
    pub fn row_ptr(&self) -> &[usize];
    pub fn cols(&self) -> &[u32];
    pub fn vals(&self) -> &[f64];
    pub fn vals_mut(&mut self) -> &mut [f64];         // refill values on a fixed pattern
    pub fn diagonal(&self) -> Vec<f64>;
    /// y = A·x (rayon; deterministic).
    pub fn spmv(&self, x: &[f64], y: &mut [f64]);
    /// self + alpha·other on the union pattern (K − σM).
    pub fn add_scaled(&self, alpha: f64, other: &SymCsr) -> ComputeResult<SymCsr>;
    pub fn same_pattern(&self, other: &SymCsr) -> bool;
}
/// Small/test assembly: sums duplicates, ignores (i, j) with j < i after swapping to upper.
#[derive(Default)]
pub struct TripletBuilder { /* n, entries */ }
impl TripletBuilder {
    pub fn new(n: usize) -> Self;
    pub fn push(&mut self, i: usize, j: usize, v: f64);
    pub fn build(self) -> ComputeResult<SymCsr>;
}

#[derive(Clone, Debug, PartialEq, Eq)]
/// `PartialEq`/`Eq` by hand (coordinates compare bit-wise).
#[derive(Clone, Debug, Default)]
pub enum Ordering { #[default] Amd, Identity, Custom(Vec<u32>),
    /// CMP-10: geometric nested dissection from one position per row.
    NestedDissection { coords: Vec<[f64; 3]> } }
impl Ordering {
    /// Node positions, `dofs_per_node` rows per node (row `dofs·node + c`).
    pub fn nested_dissection(node_coords: &[[f64; 3]], dofs_per_node: usize) -> Self;
}
/// CMP-10: the permutation (`perm[new] = old`) `Ordering::NestedDissection` uses.
pub fn nested_dissection(a: &SymCsr, coords: &[[f64; 3]]) -> ComputeResult<Vec<u32>>;
#[derive(Clone, Debug)]
pub struct FactorOpts {
    pub ordering: Ordering,                           // Amd
    /// Report the row with the smallest d_ii / a_ii below this (relative) threshold.
    pub pivot_warn: f64,                              // 1e-12
    pub threads: Option<usize>,                       // None = rayon pool
}
impl FactorOpts {
    /// CMP-10: the default for mesh problems (nested dissection from node positions).
    pub fn for_mesh(node_coords: &[[f64; 3]], dofs_per_node: usize) -> Self;
}
/// Exact after symbolic analysis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FactorEstimate { pub factor_nnz: u64, pub bytes: u64, pub flops: f64 }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PivotReport { pub min_ratio: f64, pub row: usize, pub below_threshold: bool }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Inertia { pub negative: usize, pub zero: usize, pub positive: usize }

/// Symbolic analysis of a pattern; reuse it for every numeric factorisation on that pattern.
pub struct SymbolicFactor { /* faer symbolic, permutation, n */ }
impl SymbolicFactor {
    pub fn analyze(a: &SymCsr, opts: &FactorOpts) -> ComputeResult<std::sync::Arc<SymbolicFactor>>;
    pub fn estimate(&self) -> FactorEstimate;
    pub fn permutation(&self) -> &[u32];
}
/// `L·Lᵀ`. Errors with `NotPositiveDefinite { row }` (original numbering).
pub struct Cholesky { /* Arc<SymbolicFactor>, faer numeric */ }
impl Cholesky {
    pub fn factor(sym: &std::sync::Arc<SymbolicFactor>, a: &SymCsr, ctx: &JobCtx) -> ComputeResult<Cholesky>;
    pub fn pivots(&self) -> PivotReport;
    pub fn solve_in_place(&self, b: &mut [f64]);
    /// `b` is n × nrhs, column-major.
    pub fn solve_many(&self, b: &mut [f64], nrhs: usize);
}
/// `L·D·Lᵀ` with Bunch–Kaufman pivoting inside supernodes (faer LBLᵀ): indefinite matrices.
pub struct Ldlt { /* Arc<SymbolicFactor>, faer numeric */ }
impl Ldlt {
    pub fn factor(sym: &std::sync::Arc<SymbolicFactor>, a: &SymCsr, ctx: &JobCtx) -> ComputeResult<Ldlt>;
    pub fn inertia(&self) -> Inertia;
    pub fn solve_in_place(&self, b: &mut [f64]);
    pub fn solve_many(&self, b: &mut [f64], nrhs: usize);
}

// ───────────── amg_compute::testprob (CMP-03; used by S13/S14 benches) ─────────────
#[derive(Clone, Copy, Debug)] pub enum Support { Clamped /* x = 0 face */, Free }
/// CMP-10: row positions of the grid problems (`dofs` = 1 or 3).
pub fn grid_coords(nodes: u32, dofs: usize) -> Vec<[f64; 3]>;
/// CMP-10: TET10-pattern L-bracket (stand-in values, SPD); `tet10_bracket(15)` = 492 705 DOF.
pub struct Bracket { pub k: SymCsr, pub f: Vec<f64>, pub coords: Vec<[f64; 3]> }
pub fn tet10_bracket(cells_per_unit: u32) -> Bracket;
/// CMP-11: elasticity on unstructured meshes, x clamped on one end, random node numbering:
/// `q1_elasticity` with nodes moved by ≤ jitter·h, and a thin-walled TET4 L-bracket.
pub struct UnstructuredElasticity { pub k: SymCsr, pub f: Vec<f64>, pub coords: Vec<[f64; 3]> /* per node */ }
pub fn unstructured_elasticity(nodes: u32, nu: f64, jitter: f64, seed: u64) -> UnstructuredElasticity;
pub fn tet4_bracket(cells_per_unit: u32, nu: f64, jitter: f64, seed: u64) -> UnstructuredElasticity;
pub fn q1_poisson(nodes: u32, coeff: Option<&DenseGrid<f32>> /* per cell */) -> (SymCsr, Vec<f64>);
pub fn q1_elasticity(nodes: u32, support: Support, nu: f64) -> (SymCsr, SymCsr /* mass */, Vec<f64> /* load */);
pub fn simp_field(cells: u32, contrast: f32, seed: u64) -> DenseGrid<f32>;

// ───────────── amg_compute::iter (CMP-08; `LinearOperator` + `impl for SymCsr` landed with CMP-04) ─────────────
/// CPU operator in f64.
pub trait LinearOperator: Send + Sync {
    fn dim(&self) -> usize;
    fn apply(&self, x: &[f64], y: &mut [f64]);
}
impl LinearOperator for SymCsr { /* spmv */ }
/// z = M⁻¹ r (SPD for PCG).
pub trait CpuPreconditioner: Send + Sync { fn apply(&self, r: &[f64], z: &mut [f64]); }
/// CMP-08 additions (CPU references and test preconditioners).
pub struct IdentityPreconditioner;                    // Clone, Copy, Debug, Default
pub struct CpuJacobi { /* inverse diagonal */ }       // Clone, Debug
impl CpuJacobi { pub fn new(a: &SymCsr) -> Self; pub fn from_diagonal(diag: &[f64]) -> Self; }
pub struct CpuBlockJacobi3 { /* inverted 3×3 node blocks */ }
impl CpuBlockJacobi3 { pub fn new(a: &SymCsr) -> ComputeResult<Self>; /* Shape if n % 3 != 0 */ }
impl CpuPreconditioner for IdentityPreconditioner {} impl CpuPreconditioner for CpuJacobi {}
impl CpuPreconditioner for CpuBlockJacobi3 {}

/// GPU operator in precision `R` (f32 or f64). `apply` records work into `cx`; it does not submit.
pub trait GpuOperator<R: GpuReal = f32>: Send + Sync {
    fn dim(&self) -> u64;
    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()>;
    /// Diagonal (dim values).
    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()>;
    /// 3×3 node blocks (9·dim/3 values, row-major, node p at 9p); false = not available.
    fn block_diagonal(&self, _cx: &mut ComputeCtx, _out: &GpuVec<R>) -> ComputeResult<bool> { Ok(false) }
}
/// z ≈ A⁻¹ r. S13 plugs its p-multigrid in here; CMP-05 `Gmg` implements it.
pub trait GpuPreconditioner<R: GpuReal = f32>: Send + Sync {
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()>;
}
/// Full (both triangles) storage: `R` values (rounded from the f64 `SymCsr` for f32), u32
/// row offsets and columns. SpMV: `lanes()` threads per row (power of two from the mean row
/// length: 32 for Q1 elasticity, 8 for Q1 Poisson), fixed-order sums, a fixed tree.
pub struct GpuCsr<R: GpuReal = f32> { /* row_ptr, cols: GpuVec<u32>, vals: GpuVec<R>, kernels, bind cache */ }
impl<R: GpuReal> GpuCsr<R> {
    /// `Unsupported` for f64 without `SHADER_F64`; `Shape` past u32 indices; `TooLarge`.
    pub fn upload(gpu: &Gpu, a: &SymCsr) -> ComputeResult<GpuCsr<R>>;
    /// Same pattern (checked by n and stored-entry count): Newton steps, SIMP updates.
    pub fn update_values(&self, gpu: &Gpu, a: &SymCsr) -> ComputeResult<()>;
    pub fn bytes(&self) -> u64;
    pub fn nnz(&self) -> u64;                         // CMP-08 addition: full entries
    pub fn lanes(&self) -> u32;                       // CMP-08 addition
}
impl<R: GpuReal> GpuOperator<R> for GpuCsr<R> { /* block_diagonal when dim % 3 == 0 */ }
pub struct Jacobi<R: GpuReal = f32> { /* inverse diagonal */ }
/// Singular blocks fall back to their inverse diagonal.
pub struct BlockJacobi3<R: GpuReal = f32> { /* inverted 3×3 blocks */ }
/// Chebyshev polynomial of degree `degree` in D⁻¹A on [λmax/ratio, 1.1·λmax];
/// λmax from `estimate_steps` Lanczos steps. Used as smoother (S13 p-MG, CMP-05) or preconditioner.
/// Holds two work vectors: one application at a time per instance.
pub struct Chebyshev<R: GpuReal = f32> { /* operator, inverse diagonal, coefficients, work vectors */ }
/// Setup is recorded into `cx` and submitted (so another context can use the result).
impl<R: GpuReal> Jacobi<R> {
    pub fn new(cx: &mut ComputeCtx, a: &dyn GpuOperator<R>) -> ComputeResult<Self>;
    pub fn inverse_diagonal(&self) -> &GpuVec<R>;     // CMP-08 addition
}
impl<R: GpuReal> BlockJacobi3<R> {
    /// `Shape` if dim % 3 != 0; without `block_diagonal` the blocks are the diagonal.
    pub fn new(cx: &mut ComputeCtx, a: &dyn GpuOperator<R>) -> ComputeResult<Self>;
    pub fn inverse_blocks(&self) -> &GpuVec<R>;       // CMP-08 addition
}
#[derive(Clone, Copy, Debug, PartialEq)]              // Default = { 2, 30.0, 10 }
pub struct ChebyshevOpts { pub degree: u32 /* 2 */, pub ratio: f64 /* 30.0 */, pub estimate_steps: u32 /* 10 */ }
impl<R: GpuReal> Chebyshev<R> {
    /// `Config` for degree 0, ratio ≤ 1 or 0 steps; `InvalidMatrix` for a non-positive λmax.
    pub fn new(cx: &mut ComputeCtx, prim: &Primitives, a: std::sync::Arc<dyn GpuOperator<R>>,
               opts: ChebyshevOpts, ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn bounds(&self) -> (f64, f64);
    pub fn lambda_max(&self) -> f64;                  // CMP-08 addition: the raw estimate
    /// CMP-05 addition: re-reads the diagonal and re-estimates λmax after the operator's values
    /// changed (same steps as `new`, so the same result as a new instance). The first call on an
    /// instance from `new` allocates the estimate's buffers and keeps them; later calls (and
    /// every call on `Gmg`'s smoothers) allocate nothing. `new`'s `prim` is unused since CMP-05.
    pub fn update(&mut self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<()>;
    /// `sweeps` applications as a smoother on x (A·x = b), x updated in place.
    pub fn smooth(&self, cx: &mut ComputeCtx, b: &GpuVec<R>, x: &GpuVec<R>, sweeps: u32) -> ComputeResult<()>;
}
impl<R: GpuReal> GpuPreconditioner<R> for Jacobi<R> {}
impl<R: GpuReal> GpuPreconditioner<R> for BlockJacobi3<R> {}
/// As a preconditioner: the smoother from z = 0 (degree − 1 applications of A; SPD).
impl<R: GpuReal> GpuPreconditioner<R> for Chebyshev<R> {}

#[derive(Clone, Copy, Debug, PartialEq)]              // Default = { 1e-6, 10_000, 8 }
pub struct PcgOpts { pub rel_tol: f64 /* 1e-6 */, pub max_iter: u32 /* 10_000 */, pub check_every: u32 /* 8 */ }
#[derive(Clone, Debug, PartialEq)]
/// `history`: (iteration, ‖r‖/‖b‖) for every iteration from 0. `converged` false at max_iter
/// and on a breakdown (p·Ap ≤ 0 or r·z ≤ 0).
pub struct SolveStats { pub iterations: u32, pub rel_residual: f64, pub converged: bool, pub history: Vec<(u32, f64)> }
/// `x` holds the initial guess on entry. Returns `converged: false` (not an error) at max_iter.
/// Errors: `Shape`, `Config` (rel_tol < 0 or NaN), `Cancelled` (checked every iteration).
pub fn pcg_cpu(a: &dyn LinearOperator, m: &dyn CpuPreconditioner, b: &[f64], x: &mut [f64],
               opts: &PcgOpts, ctx: &JobCtx) -> ComputeResult<SolveStats>;
/// Scalars stay on the device; the state is read asynchronously every `check_every` iterations
/// while the next batch runs; iterations recorded after convergence leave x unchanged, so the
/// result and count are those of the first iteration that met the tolerance (as `pcg_cpu`).
/// `m` may keep work buffers: one solve at a time per preconditioner. Errors: `Shape`,
/// `Config`, `Cancelled` (within ms), `Gpu` on device loss (`DeviceLost`, or `Map` when the
/// backend has not flagged the loss yet), and the errors of `a` and `m`.
pub fn pcg_gpu<R: GpuReal>(cx: &mut ComputeCtx, prim: &Primitives, a: &dyn GpuOperator<R>,
                           m: &dyn GpuPreconditioner<R>, b: &GpuVec<R>, x: &GpuVec<R>, opts: &PcgOpts,
                           ctx: &JobCtx) -> ComputeResult<SolveStats>;

#[derive(Clone, Copy, Debug, PartialEq)]              // Default = { 1e-8, 20, 1e-4 }
pub struct RefineOpts { pub rel_tol: f64 /* 1e-8 */, pub max_outer: u32 /* 20 */, pub inner_rel_tol: f64 /* 1e-4 */ }
#[derive(Clone, Debug, PartialEq)]
pub struct RefineStats { pub outer: u32, pub inner_iterations: u32, pub rel_residual: f64, pub converged: bool }
/// Mixed-precision iterative refinement: r = b − A·x in f64 (CPU), `inner(r) ≈ A⁻¹ r` (any
/// precision, typically `pcg_gpu`), x += d in f64. `inner` gets r scaled to unit norm, d
/// zeroed, and its tolerance `max(inner_rel_tol, ½·rel_tol·‖b‖/‖r‖)`. Errors with
/// `NotConverged { iterations: outer steps }` when a step does not decrease the residual;
/// `converged: false` at max_outer.
pub fn refine(a: &dyn LinearOperator, b: &[f64], x: &mut [f64], opts: &RefineOpts, ctx: &JobCtx,
              inner: &mut dyn FnMut(&[f64], &mut [f64], f64 /* inner tol */) -> ComputeResult<SolveStats>)
              -> ComputeResult<RefineStats>;

/// An operator and preconditioner in the precision the device resolved to. Callers build it
/// with `match policy.resolve(gpu)? { Precision::F32 => GpuSystem::F32 { .. }, Precision::F64 =>
/// GpuSystem::F64 { .. } }`, instantiating their generic operator once per arm.
#[derive(Clone)]
pub enum GpuSystem {
    F32 { a: std::sync::Arc<dyn GpuOperator<f32>>, m: std::sync::Arc<dyn GpuPreconditioner<f32>> },
    F64 { a: std::sync::Arc<dyn GpuOperator<f64>>, m: std::sync::Arc<dyn GpuPreconditioner<f64>> },
}
impl GpuSystem { pub fn precision(&self) -> Precision; pub fn dim(&self) -> u64 /* CMP-08 addition */; }
#[derive(Clone, Copy, Debug, PartialEq)]              // Default = { 1e-8, PcgOpts::default(), RefineOpts::default() }
pub struct GpuSolveOpts {
    pub rel_tol: f64,                                 // 1e-8; on the f64 CPU residual when `cpu_a` is given
    pub pcg: PcgOpts,                                 // max_iter, check_every (its rel_tol is set per path)
    pub refine: RefineOpts,                           // max_outer; inner_rel_tol used on the F32 path only
}
#[derive(Clone, Debug, PartialEq)]
pub struct GpuSolveStats {
    pub precision: Precision,
    pub outer: u32, pub inner_iterations: u32,
    pub rel_residual: f64,                            // f64 CPU residual when `cpu_a` is given
    pub converged: bool,
}
/// The one place that picks the precision path. `b`, `x` are f64 on the CPU (`x` = initial guess).
/// With `cpu_a`: `refine` over `cpu_a` with `pcg_gpu::<R>` as the inner solve; the inner tolerance
/// is `refine.inner_rel_tol` on F32 (several outer steps) and the remaining reduction on F64
/// (one outer step), both capped at ½·rel_tol·‖b‖/‖r‖. Without `cpu_a` (loose solves, e.g. S14
/// topopt at ≥ 1e-5): one `pcg_gpu::<R>` to `rel_tol`.
pub fn solve_gpu(cx: &mut ComputeCtx, prim: &Primitives, sys: &GpuSystem, cpu_a: Option<&dyn LinearOperator>,
                 b: &[f64], x: &mut [f64], opts: &GpuSolveOpts, ctx: &JobCtx) -> ComputeResult<GpuSolveStats>;

// ───────────── amg_compute::mg (CMP-05) ─────────────
/// Nodes of the next coarser level: ⌈(n − 1)/2⌉ + 1 per axis (coarse node c on fine node 2c).
/// An odd cell count is padded by one void cell, so repeated coarsening pads to 2^k·m + 1.
pub fn coarse_nodes(nodes: [u32; 3]) -> [u32; 3];                  // CMP-05 addition
/// One level of a structured (vertex-centred) grid operator, matrix-free on the GPU. DOF c of
/// node (i, j, k) is row dofs_per_node·(i + nx·(j + ny·k)) + c. Fixed DOFs are decoupled rows
/// ((A x)_i = a_ii x_i; free rows ignore fixed columns), so b = 0 there gives x = 0 there.
pub trait GridLevelOperator<R: GpuReal = f32>: GpuOperator<R> {
    fn nodes(&self) -> [u32; 3];
    fn dofs_per_node(&self) -> u32;                   // 1 (scalar) or 3 (elasticity)
    /// Fixed (Dirichlet) DOF mask, one u32 per DOF (0/1).
    fn fixed(&self) -> &GpuVec<u32>;
    /// Next coarser level on `coarse_nodes(self.nodes())` with spacing 2h, re-discretised from
    /// coarsened coefficients (padding cells void); it keeps a reference to this level's
    /// coefficients so `update` can redo the coarsening in place.
    fn coarsen(&self, cx: &mut ComputeCtx) -> ComputeResult<Box<dyn GridLevelOperator<R>>>;
    /// CMP-05 addition: refresh everything derived from the coefficients in place (no
    /// allocation); on a coarsened level, re-average the finer level. `Gmg::update` calls it
    /// fine to coarse.
    fn update(&self, cx: &mut ComputeCtx) -> ComputeResult<()>;
    /// Assembled f64 matrix, fixed DOFs as decoupled rows (coarsest level only).
    fn assemble(&self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<SymCsr>;
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GmgOpts {
    pub max_coarse_dofs: u64,                         // 1_000 (CMP-05 measurement; was 50_000)
    pub pre_smooth: u32, pub post_smooth: u32,        // 2, 2 (equal for a symmetric cycle)
    pub smoother: ChebyshevOpts,
    /// GEN-03 addition: keep each smoother's λmax-estimate buffers (3 vectors per level) between
    /// `update`s (true, default); false allocates them per build/update level and frees them.
    pub keep_estimate_buffers: bool,
}
/// V-cycle preconditioner in precision `R`; coarsest level solved by CMP-03 Cholesky (f64, CPU,
/// nested dissection). Each application waits once for the device (coarse readback, solve,
/// write-back): use a small `PcgOpts::check_every` (1) with it. One application at a time.
pub struct Gmg<R: GpuReal = f32> { /* levels, smoothers, transfer kernels, coarse Cholesky */ }
impl<R: GpuReal> Gmg<R> {
    /// Coarsens while a level has more than `max_coarse_dofs` DOFs and every axis ≥ 3 nodes.
    /// `prim` is unused (kept for the interface). Progress through `ctx`.
    pub fn build(cx: &mut ComputeCtx, prim: &Primitives, fine: std::sync::Arc<dyn GridLevelOperator<R>>,
                 opts: &GmgOpts, ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn levels(&self) -> usize;
    pub fn level_nodes(&self) -> Vec<[u32; 3]>;       // CMP-05 addition
    pub fn opts(&self) -> &GmgOpts;                   // CMP-05 addition
    /// Re-coarsens after the fine coefficients changed (each SIMP iteration): operator
    /// `update`s, smoother re-estimates, coarse refactor on the same analysis. Allocates no GPU
    /// buffer; same preconditioner as a fresh `build`.
    pub fn update(&mut self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<()>;
    /// GEN-03 addition: drop the bind groups cached for the vectors the cycle was applied to
    /// (they keep a finished `pcg_gpu`'s vectors alive); the next cycle re-creates them.
    pub fn release_bindings(&self);
}
impl<R: GpuReal> GpuPreconditioner<R> for Gmg<R> {}
/// Reference operator: variable-coefficient Q1 Poisson (per-cell coefficient), matrix-free
/// 21-point stencil (edge neighbours of Q1 have zero weight), cell side h (1 in `new`).
pub struct Q1Poisson<R: GpuReal = f32> { /* nodes, h, coeff: Arc<GpuVec<R>>, fixed, source level */ }
impl<R: GpuReal> Q1Poisson<R> {
    /// `coeff` one value per cell (nodes − 1 per axis), `fixed` one flag per node.
    pub fn new(gpu: &Gpu, nodes: [u32; 3], coeff: &DenseGrid<f32>, fixed: &DenseGrid<u8>) -> ComputeResult<Self>;
    pub fn with_spacing(gpu: &Gpu, nodes: [u32; 3], coeff: &DenseGrid<f32>, fixed: &DenseGrid<u8>,
                        h: f64) -> ComputeResult<Self>;                          // CMP-05 addition
    /// New coefficients (same dims); follow with `Gmg::update`.
    pub fn set_coefficients(&self, gpu: &Gpu, coeff: &DenseGrid<f32>) -> ComputeResult<()>; // CMP-05 addition
    pub fn coefficients(&self) -> &GpuVec<R>;         // CMP-05 addition
    pub fn spacing(&self) -> f64;                     // CMP-05 addition
}
impl<R: GpuReal> GridLevelOperator<R> for Q1Poisson<R> {}
/// CMP-05 addition: the assembled f64 matrix of `Q1Poisson` (coarse level, CPU reference,
/// `cpu_a` of `solve_gpu`); available without feature `gpu`.
pub fn q1_poisson_csr(coeff: &DenseGrid<f32>, fixed: &DenseGrid<u8>, h: f64) -> ComputeResult<SymCsr>;

// ───────────── amg_compute::mg, smoothed aggregation (CMP-11) ─────────────
/// The vectors the coarse levels must represent (entries at decoupled rows are ignored).
#[derive(Clone, Copy, Debug)]
pub enum NearNullSpace<'a> {
    Constant,                                         // one constant per DOF of a node (scalar problems)
    RigidBody(&'a [[f64; 3]]),                        // 6 modes from one position per node (3 DOFs per node)
    Vectors { values: &'a [f64] /* row-major n × count */, count: usize }, // e.g. rotated node frames
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AmgOpts {
    pub max_coarse_dofs: usize,                       // 1_000
    pub strength: f64,                                // 0.02: ‖A_pq‖ > θ·√(‖A_pp‖‖A_qq‖), halved per level
    pub prolongator_damping: f64,                     // 4/3 (over λmax(D⁻¹A)); 0 = plain aggregation
    pub pre_smooth: u32, pub post_smooth: u32,        // 2, 2 (pre ≥ 1; equal for a symmetric cycle)
    pub smoother: ChebyshevOpts,
}
/// CPU setup in f64 (rayon; independent of the thread count and of the GPU precision). Rows
/// dofs_per_node·p .. of node p, nodes in any order; fixed DOFs as decoupled rows. Does not keep
/// `a`. Errors: `Config`, `Shape`, `InvalidMatrix` (diagonal ≤ 0), `NotPositiveDefinite` (coarsest
/// level, e.g. an unsupported body), `Cancelled`.
pub struct AmgHierarchy { /* prolongators, coarse matrices, coarse Cholesky */ }
impl AmgHierarchy {
    pub fn build(a: &SymCsr, dofs_per_node: usize, near_null: NearNullSpace<'_>, opts: &AmgOpts,
                 ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn levels(&self) -> usize;
    pub fn level_dofs(&self) -> Vec<usize>;
    pub fn dofs_per_node(&self) -> usize;
    pub fn operator_complexity(&self) -> f64;
    pub fn opts(&self) -> &AmgOpts;
    /// The same V-cycle in f64 on the CPU (reference; `pcg_cpu` without a GPU).
    pub fn cpu_cycle<'a>(&'a self, fine: &'a SymCsr, ctx: &JobCtx) -> ComputeResult<CpuAmg<'a>>;
}
impl CpuPreconditioner for CpuAmg<'_> {}
/// V-cycle preconditioner in precision `R`. `fine` is the operator the solve uses (usually the
/// `GpuCsr` of `a`), so the fine matrix is on the device once. As `Gmg`: one wait per application
/// (coarse solve), so `PcgOpts::check_every` 1; one application at a time.
pub struct Amg<R: GpuReal = f32> { /* levels: operator, Chebyshev, block transfers; coarse factor */ }
impl<R: GpuReal> Amg<R> {
    pub fn new(cx: &mut ComputeCtx, fine: std::sync::Arc<dyn GpuOperator<R>>, hierarchy: &AmgHierarchy,
               ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn level_dofs(&self) -> Vec<u64>;
    pub fn opts(&self) -> &AmgOpts;
    pub fn release_bindings(&self);                   // as `Gmg::release_bindings`
}
impl<R: GpuReal> GpuPreconditioner<R> for Amg<R> {}

// ───────────── amg_compute::eigen (CMP-04; CMP-09) ─────────────
/// Solves with (K − σB). Implemented by S13 (own constraints) or by `CholeskyShift`/`LdltShift`.
pub trait ShiftInvert {
    fn shift(&self) -> f64;
    fn solve(&mut self, rhs: &mut [f64]) -> ComputeResult<()>;
    /// `rhs` is n × nrhs, column-major. Default: `solve` per column; the CMP-03 shifts override it.
    fn solve_many(&mut self, rhs: &mut [f64], nrhs: usize) -> ComputeResult<()> { /* per column */ }
    /// Sturm count (negative pivots); `None` when the factorisation cannot report it.
    fn inertia(&self) -> Option<Inertia>;
}
/// K − σB = L·Lᵀ (CMP-03): vibration σ below λ₁ (σ < 0 for free-free), buckling σ = 0.
/// `NotPositiveDefinite` otherwise. Its inertia is all positive.
pub struct CholeskyShift { /* σ, Cholesky */ }
impl CholeskyShift {
    pub fn new(k: &SymCsr, b: &SymCsr, sigma: f64, opts: &FactorOpts, ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn cholesky(&self) -> &Cholesky;
    pub fn pivots(&self) -> PivotReport;
}
/// K − σB = L·B·Lᵀ (CMP-03 Bunch–Kaufman), any σ, with inertia. `Singular` (row 0, unknown)
/// when σ is numerically an eigenvalue (a zero pivot).
pub struct LdltShift { /* σ, Ldlt */ }
impl LdltShift {
    pub fn new(k: &SymCsr, b: &SymCsr, sigma: f64, opts: &FactorOpts, ctx: &JobCtx) -> ComputeResult<Self>;
    pub fn ldlt(&self) -> &Ldlt;
}
impl ShiftInvert for CholeskyShift {} impl ShiftInvert for LdltShift {}
/// One symbolic analysis of the union pattern of K and B, factored at any σ (band re-shifts).
pub struct ShiftFactory<'a> { /* k, b, Arc<SymbolicFactor> */ }
impl<'a> ShiftFactory<'a> {
    pub fn new(k: &'a SymCsr, b: &'a SymCsr, opts: &FactorOpts) -> ComputeResult<Self>;
    pub fn symbolic(&self) -> &std::sync::Arc<SymbolicFactor>;
    pub fn cholesky(&self, sigma: f64, ctx: &JobCtx) -> ComputeResult<CholeskyShift>;
    pub fn ldlt(&self, sigma: f64, ctx: &JobCtx) -> ComputeResult<LdltShift>;
    /// The `reshift` argument of `lanczos`: an `LdltShift` at each σ asked for.
    pub fn reshift(&self, ctx: &JobCtx) -> impl FnMut(f64) -> ComputeResult<Box<dyn ShiftInvert>> + '_;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EigenMode {
    /// K φ = λ M φ, M SPD (or semidefinite); operator (K − σM)⁻¹M; vectors M-orthonormal.
    Vibration,
    /// K φ = λ K_G φ, K SPD, K_G indefinite; operator (K − σK_G)⁻¹K (σ ≠ 0) or K⁻¹K_G (σ = 0);
    /// vectors K-orthonormal.
    Buckling,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Which { Nearest { count: u32 } /* nearest σ of `op` */, Band { lo: f64, hi: f64, max: u32 } }
#[derive(Clone, Copy, Debug)]
pub struct LanczosOpts {
    pub mode: EigenMode, pub which: Which,
    pub tol: f64,                                     // 1e-10: ‖C·x − θ·x‖ ≤ tol·|θ| on the shift-inverted operator C
    pub subspace: Option<u32>,                        // default max(2·count + 10, 30)
    pub max_restarts: u32,                            // 50 per run
    pub seed: u64,                                    // start vector (deterministic)
    pub block: Option<u32>,                           // vectors per step (blocked solve); default 1
}
impl LanczosOpts { pub fn new(mode: EigenMode, which: Which) -> Self; }
#[derive(Clone, Debug)]
pub struct EigenResult {
    pub values: Vec<f64>,                             // ascending (Rayleigh quotients)
    pub vectors: Vec<f64>,                            // n × values.len(), column-major
    pub residuals: Vec<f64>,                          // ‖Kφ − λBφ‖ / (|λ|·‖Bφ‖ + ‖Kφ‖)
    pub restarts: u32, pub solves: u32,
    /// Band mode: Sturm count in [lo, hi] matched the number found.
    pub sturm_checked: bool,
    pub band_count: Option<u32>,                      // Band with Sturm counts: eigenvalues in [lo, hi]
    pub truncated: bool,                              // Band: more than `max`; the `max` lowest returned
}
impl EigenResult { pub fn vector(&self, i: usize) -> &[f64]; pub fn len(&self) -> usize; pub fn is_empty(&self) -> bool; }
/// `b` is M (vibration) or K_G (buckling). Band mode needs `inertia()` and `reshift` (to factor
/// at the band ends and at new σ inside the band; one such factorisation alive at a time);
/// without them it searches from `op` alone and `sturm_checked` is false.
pub fn lanczos(k: &dyn LinearOperator, b: &dyn LinearOperator, op: &mut dyn ShiftInvert,
               reshift: Option<&mut dyn FnMut(f64) -> ComputeResult<Box<dyn ShiftInvert>>>,
               opts: &LanczosOpts, ctx: &JobCtx) -> ComputeResult<EigenResult>;
/// LOBPCG (CMP-09): smallest `count` eigenpairs of K φ = λ M φ with a GPU preconditioner.
pub fn lobpcg<R: GpuReal>(cx: &mut ComputeCtx, prim: &Primitives, k: &dyn GpuOperator<R>, m: &dyn GpuOperator<R>,
                          precond: &dyn GpuPreconditioner<R>, count: u32, opts: &LobpcgOpts,
                          ctx: &JobCtx) -> ComputeResult<EigenResult>;
#[derive(Clone, Copy, Debug)]
pub struct LobpcgOpts { pub tol: f64 /* 1e-6 */, pub max_iter: u32 /* 500 */, pub seed: u64 }
```

**Expected from other specs** (owned there; listed so the dependency is explicit):
- **S00 / lane E (`amg-jobs::gpu`, FND-09, Done):** no change. `Gpu::compute_pipeline`,
  `upload`, `storage`, `readback`, `has`, `GpuError` are used as they are. `GpuConfig` already
  requests `SHADER_F64` as an optional feature, so a Vulkan device gets it without changes. CI
  request (optional, 2026-11-09): a Vulkan software adapter job for the f64 path (Testing).
- **S08:** wraps `BrickGrid<f16>` / `GpuBrickGrid` in `SdfBricks` and `SampledGrid`; S08's
  per-tile classification maps to `set_tile_fill` (Fill0 = outside, Fill1 = inside). Its
  `amg-implicit` Cargo.toml gains `amg-compute` (allowed by the layering test).
- **S13:** uses `SymCsr` (builds the upper pattern itself, then `from_raw`), `SymbolicFactor`,
  `Cholesky`, `Ldlt`, `FactorEstimate`, `PivotReport`, `lanczos` with its own `ShiftInvert`,
  `GpuCsr`, `pcg_gpu`, `Chebyshev`, `refine` (or `solve_gpu`), and implements `GpuPreconditioner`
  for its p-multigrid, generic over `R: GpuReal` so it runs on both precision paths.
- **S14:** implements `GridLevelOperator<R>` for H8 elasticity (density-coarsened), generic over
  `R: GpuReal`, and uses `Gmg`, `pcg_gpu` (or `solve_gpu` without `cpu_a`), `DenseGrid`.
- **S16:** `Primitives::{sort, scan, segmented_reduce, reduce}`, `AtomicCounter` (AM-13).

## Work packages
WPs are ≈ 1–3 days each. CMP-01..06 keep their IDs and meaning; CMP-07..11 are new. Times are
on the reference machine (note §1: Ryzen 7 5700X3D, 32 GB, RTX 5060 Ti 16 GB), release build,
GPU times from timestamps excluding upload and readback. "WARP" = the CI software adapter.
"F32 path" / "F64 path" = the two precision paths (Design, note §2.1). "f64 gate" = the
reference GPU on Vulkan with `AMG_REQUIRE_F64=1` (Testing), the only place the F64 path runs
until CI has a Vulkan adapter. Budget bars apply to the F32 path on the default (DX12) device,
which is what the default Windows build runs; F64-path numbers are recorded beside them.
Benchmarks are criterion benches under `crates/amg-compute/benches/` registered with the FND-08
harness; measured numbers go into the Refinement log.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| CMP-07 | GPU layer: `GpuVec<T>` (binding-limit checks), `Kernel` (incl. `with_precision`), `ComputeCtx` (batched encoder, uniform arena, `dispatch_1d` 2-D folding, timestamps), `prelude_wgsl` (`real` alias), `ComputeError` + `Diagnostic`; precision selection (`Precision`, `PrecisionPolicy`, `AMG_COMPUTE_PRECISION`, `GpuReal`, `device_precision`, `SolverDevice::precision`); WARP test harness with a per-precision test matrix and the f64 skip/require rule; crate deps (`half`, `bytemuck`, `rayon`) and THIRD_PARTY rows | FND-09, FND-05 | P1 | Done | 1. On WARP and the reference GPU, `dispatch_1d` with n ∈ {0, 1, 255, 256, 257, 65 535·256 + 1, 2²⁶ + 3} writes every index exactly once (counter test). 2. `GpuVec::zeroed` past the binding limit returns `TooLarge`, no panic. 3. A destroyed device makes `finish` return `Gpu(DeviceLost)` within 1 s (no hang). 4. Bench: 1 000 empty dispatches recorded and submitted in one `ComputeCtx` cost ≤ 20 µs CPU each. 5. `take_timings` is non-empty on the reference GPU and empty without `TIMESTAMP_QUERY`. 6. `cargo deny` passes; `half` listed in THIRD_PARTY.md. 7. `PrecisionPolicy::resolve`: `Auto` gives F64 exactly when `Gpu::has(SHADER_F64)` (WARP and the reference GPU on DX12 → F32; the reference GPU on Vulkan → F64); `ForceF32` gives F32 on every device; `RequireF64` on WARP returns `Unsupported`, no panic; `parse` accepts `auto`/`f32`/`f64` (any case, empty = `Auto`) and rejects anything else with `Config`. 8. The harness runs each numeric GPU test once per precision. On a device without `SHADER_F64` the f64 case is reported as skipped with the reason (`f64: adapter has no SHADER_F64`), and fails instead when `AMG_REQUIRE_F64=1`. CI (WARP) runs the f32 cases and reports the f64 skips. 9. f64 gate (Testing): `AMG_WGPU_BACKEND=vulkan AMG_REQUIRE_F64=1 cargo nextest run -p amg-compute` on the reference GPU passes, including an f64 kernel (`real` = f64) for test 1 and a bit-exact f64 upload → kernel copy → readback; the run is recorded in the Refinement log before Review. |
| CMP-01 | GPU primitives: reduce (sum/min/max on f32/f64/u32/i32), dot and segmented reduce (f32/f64), exclusive/inclusive scan, compaction, stable radix sort (keys + optional values, `key_bits`), `AtomicCounter`, `cpu` references; benchmarks vs CPU | CMP-07 | P1 | Done | 1. Every primitive equals its `cpu` reference on sizes {0, 1, 255, 256, 257, 65 537, 2²⁰ + 7, 2²⁴} with random data, on WARP and the reference GPU: integers exactly, f32 sums bit-equal to the tree-order reference on the reference GPU and within n·ε₃₂·Σ\|x\| on WARP. The f64 variants (reduce, dot, segmented reduce) pass the same sizes on the f64 gate, bit-equal to the f64 tree-order reference; on WARP they are skipped by the CMP-07 rule, and an f64 call there returns `Unsupported`. 2. Same input → bit-identical output over 3 runs (both precisions). 3. Sort is stable (equal keys keep value order; property test vs `slice::sort_by_key`). 4. Benches (reference GPU, 2²⁶ elements): reduce f32 ≥ 60 % of the measured device-to-device copy bandwidth; scan u32 ≥ 30 %; sort of 2²⁴ key-value pairs ≥ 1 G pairs/s and ≥ 3× rayon `par_sort_by_key` on the CPU; f64 reduce and dot on Vulkan recorded (no bar); numbers recorded. |
| CMP-02 | Grids: `DenseGrid<T>`, `BrickGrid<T>` (two-level tree, `BrickLayout::{CELLS, CORNERS}`, fills, aprons, Morton `canonicalize`, `content_hash`), `GpuBrickGrid` (upload/download, deterministic scan-based `allocate`), `brick_grid_wgsl` | CMP-01 | P1 | Done | 1. Sphere r = 50 at cell 0.5 baked as `d / cell` into `BrickGrid<f16>` (`CORNERS`, band ±4 cells, inside tiles Fill1): CPU `trilinear` error vs the analytic distance ≤ 0.01 cell inside the band; sign correct everywhere in the box (fills). 2. A GPU kernel using `bg_trilinear` at 1 M random points equals CPU `trilinear` within 1e-3 cell (WARP and reference GPU). 3. GPU `allocate` from a mask gives buffers bit-identical over 3 runs and the same brick order as CPU `canonicalize`; upload → download round-trips bit-exactly for f16, f32, u8. 4. Grids built in two insertion orders have equal `content_hash` after `canonicalize`. 5. Sphere r = 100 at cell 0.1: index (root + tiles) ≤ 10 % of brick bytes; bytes recorded. 6. Bench: ≥ 0.5 G `bg_trilinear` samples/s at random in-band points on the reference GPU. 7. A box needing > 2²⁴ root tiles returns `Shape`. |
| CMP-03 | Sparse direct: `SymCsr` (upper CSR, validation, deterministic `spmv`, `add_scaled`), `TripletBuilder`, `SymbolicFactor` (reusable, `estimate`), `Cholesky` and `Ldlt` (faer, LBLᵀ) with multi-RHS, `PivotReport`, `Inertia`; `testprob` generators | FND-03, FND-04 | P1 | Done | (1–3 narrowed by the owner, 2026-11-11: measurements recorded, no bar; the 20 s / 1 M targets move to CMP-10 + FEM-08, see Refinement log.) 1. `q1_elasticity(55, Clamped)` (499 125 DOF): analyse + factor + solve time recorded for AMD and for a geometric nested-dissection ordering, relative residual ≤ 1e-10. 2. `q1_elasticity(70, Clamped)` (1 029 000 DOF): `SymbolicFactor::estimate()` recorded from the analysis alone (AMD and ND); factored only where the estimate fits in RAM. 3. `solve_many` with 6 RHS vs one `solve_in_place`: ratio recorded. 4. `q1_elasticity(_, Free)` gives `NotPositiveDefinite` with a row, or a `PivotReport` with `below_threshold`; never a panic. 5. `Ldlt::inertia` on random diagonal-plus-low-rank matrices equals the dense eigenvalue sign count (proptest). 6. Re-factoring with new values on the same pattern skips analysis (counter). 7. Factor and solve are bit-identical over 2 runs; `spmv` bit-identical across 1, 4, 16 threads. 8. `from_raw` rejects unsorted, lower or out-of-range input with `InvalidMatrix`. |
| CMP-04 | Eigen: thick-restart shift-invert Lanczos (`lanczos`) with full B-reorthogonalisation, `EigenMode::{Vibration, Buckling}`, `Which::{Nearest, Band}` with Sturm check and re-shift, `ShiftInvert` callback, `CholeskyShift`, `LdltShift` | CMP-03 | P1 | Review | 1. 50 random sparse SPD pencils (n ≤ 3 000): the 10 eigenvalues nearest σ match faer's dense generalised solver within 1e-10 relative; ‖ΦᵀBΦ − I‖∞ ≤ 1e-10. 2. Free-free `q1_elasticity(20, Free)` with σ < 0: exactly 6 values with \|λ\| ≤ 1e-8·λ₇, then the next 4 within 1e-9 of dense. 3. Band mode finds every eigenvalue in [lo, hi] on 20 pencils (vs dense), `sturm_checked` true; a band with more than `max` values returns the `max` lowest and says so. 4. Buckling mode on a pencil with known eigenvalues (indefinite K_G) within 1e-9. 5. (Narrowed 2026-12-03 by the coordinator, owner precedent CMP-03 2026-11-11; see Refinement log.) Guard bench: `q1_elasticity(45, Clamped)` (273 375 DOF), 8 modes, including the factorisation, ≤ 40 s. `q1_elasticity(55, Clamped)` (499 125 DOF) is a recorded measurement (84.6 s); larger modal problems go to GPU LOBPCG (CMP-09) / the FEM-08 iterative route (FEM-07 budget 60 s). 6. Cancel during iterations returns `Cancelled` within 1 s after the factorisation ends. |
| CMP-08 | Iterative core: `LinearOperator`, `CpuPreconditioner`, `GpuOperator<R>`, `GpuPreconditioner<R>`; `GpuCsr<R>` (full storage, `update_values`); `Jacobi`, `BlockJacobi3`, `Chebyshev` (Lanczos bounds, `smooth`), all generic over f32/f64; `pcg_cpu`, `pcg_gpu<R>` (async convergence checks) on a crate-private `VectorBackend`; `refine`; `GpuSystem` + `solve_gpu` (precision-path selection) | CMP-01, CMP-03 | P1 | Done | 1. `pcg_gpu` and `pcg_cpu` on `q1_poisson(65)` and `q1_elasticity(40)` reach 1e-5 relative residual with iteration counts within 2 % of each other: f32 on WARP and the reference GPU (DX12), f64 on the f64 gate. 2. (amended 2026-12-04, coordinator; Refinement log) `solve_gpu` with `BlockJacobi3` reaches ‖r‖/‖b‖ ≤ 1e-8 (f64 CPU residual) on both paths: the F32 path on the reference GPU (DX12) and the F64 path on the f64 gate, where it needs exactly one outer step; on the same Vulkan device with `ForceF32` the F32 path meets the same bounds (both paths on one device). On `q1_elasticity(55)` (499 k DOF) both solutions match CMP-03 Cholesky within 1e-7 in relative energy norm; on `q1_elasticity(70)` both reach the residual bound and match a `pcg_cpu` f64 reference solved to 1e-12 within 1e-7 in relative energy norm. An `#[ignore]` test factors `q1_elasticity(70)` with ND for the Cholesky comparison on a machine with ≥ 24 GB free RAM. 3. Bench: `q1_elasticity(70)` with `BlockJacobi3` ≥ 250 PCG iterations/s on the F32 path on the default (DX12) reference device (the budget bar); GPU idle between submissions ≤ 10 % (timestamps). F64-path iterations/s and total `solve_gpu` time on Vulkan recorded next to the F32 numbers (no bar; input to open question 8). 4. Iteration counts and results bit-identical over 3 runs, on each path. 5. `Chebyshev` λmax estimate within 5 % of the dense value on a 3 000-DOF problem (both precisions). 6. Cancel returns `Cancelled` within 100 ms; device loss returns an error. 7. A `GpuSystem` built from `PrecisionPolicy::Auto` takes the F32 path on WARP and the F64 path on the f64 gate (`GpuSolveStats::precision`); building an f64 `GpuCsr` on WARP returns `Unsupported`. |
| CMP-05 | Geometric multigrid for structured grids: `GridLevelOperator<R>`, `Gmg<R>` (Chebyshev–Jacobi smoothing, trilinear transfer, re-discretised coarse levels, padding to `2^k·m + 1`, fixed masks, coarse CPU Cholesky, `update`), `Q1Poisson<R>` reference operator, all generic over f32/f64; MGPCG | CMP-08, CMP-02 | P1 | Done | 1. `Q1Poisson` with a `simp_field` coefficient (contrast 1e3), clamped on one face: MGPCG reaches 1e-6 relative residual in ≤ 25 iterations at 129³ nodes, and the 257³ count is ≤ 1.2× the 129³ count (h-independence); on the F32 path (reference GPU, DX12) and the F64 path (f64 gate). 2. Bench: 257³ nodes (16 974 593 DOF) solve < 2 s on the reference GPU on the F32 path (default DX12 device; headroom for GEN-03's 1 M-voxel elasticity < 2 s). F64-path time on Vulkan recorded (no bar; input to open question 8). 3. Contrast 1e6: iteration counts recorded for both paths (no limit). 4. Non-`2^k·m + 1` dims (e.g. 100³) converge within 1.3× the padded power-of-two case. 5. `update` after a coefficient change reuses all buffers (allocation counter) and gives the same iterations as a fresh `build`. 6. Matches `pcg_cpu` + Cholesky reference within 1e-5 relative on 33³, on both paths (f32 also on WARP). |
| CMP-06 | Optional CUDA backend (`cudarc`, NVRTC at runtime) behind feature `cuda`: `VectorBackend` impl, CSR SpMV, Chebyshev, `SolverDevice::Cuda`, f32 and f64 (precision chosen by `SolverDevice::precision`); Phase 5, started only if the wgpu solver benchmarks miss their budgets (QUESTIONS #80 (b), ADR-004) | CMP-05, CMP-08 | P2 | Todo | Gate: scheduled only if CMP-08 bench 3 or CMP-05 bench 2, or the FEM-08 / GEN-03 budget benches built on them, miss their budgets on wgpu; otherwise it stays Todo. 1. Builds and tests pass with and without `cuda`; without a CUDA driver `SolverDevice::Cuda` creation returns an error, not a crash. 2. CMP-08 test 1 and CMP-05 test 1 pass on CUDA in f32 and f64. 3. Bench table CUDA vs wgpu for CMP-08 bench 3 and CMP-05 bench 2, per precision path, recorded; CUDA becomes the default only if ≥ 1.5× faster than wgpu on the same path (owner decides). |
| CMP-09 | LOBPCG (`lobpcg<R>`): block, preconditioned, GPU operators (f32 or f64), f64 Rayleigh–Ritz on the CPU, soft locking | CMP-08, CMP-04 | P2 | Todo | 1. On `q1_elasticity(40, Clamped)`, 8 smallest eigenvalues within 1e-6 relative of CMP-04 Lanczos, on the F32 path (reference GPU, DX12) and the F64 path (f64 gate). 2. `q1_elasticity(88, Clamped)` (2 044 416 DOF), 8 modes with `BlockJacobi3`, < 120 s on the reference GPU on the F32 path; iterations recorded for both paths. 3. Deterministic over 2 runs. |
| CMP-10 | Nested-dissection ordering: geometric ND from node coordinates (`Ordering::NestedDissection`), or METIS behind `metis` if geometric ND is not enough | CMP-03 | P2 | Done | 1. On `q1_elasticity(55)` and the S13 500 k DOF bracket, factor nnz ≥ 25 % lower than AMD. 2. Becomes the default only if factor time drops ≥ 20 %; numbers recorded either way. Only scheduled if CMP-03 test 1 misses its budget or S13 FEM-04 bench 5 does (CMP-03 missed it; owner, 2026-11-11: CMP-10 goes ahead and takes over the direct-solve targets that fit on 32 GB, with S13 500 k+ cases routed to the GPU iterative solver, FEM-08). |
| CMP-11 | Smoothed-aggregation AMG preconditioner: CPU setup (strength of connection, aggregation, rigid-body near-null space for 3-DOF nodes), GPU V-cycle with `Chebyshev` smoothing, `GpuPreconditioner<R>` (f32 and f64) | CMP-08 | P2 | Review | 1. Unstructured test (`q1_elasticity` with randomly perturbed nodes and a random symmetric renumbering): iterations to 1e-6 ≤ 2× `Gmg` on the unperturbed grid of equal size, on both precision paths. 2. Setup for 1 M DOF < 5 s CPU. 3. Iterations grow ≤ 1.5× from 125 k to 1 M DOF. |
| CMP-12 | AMG as the preconditioner of unstructured tetrahedral systems (follow-up of CMP-11, where it needed 25 iterations against 9 584 of `BlockJacobi3` on a 632 k DOF TET4 part): measure on S13's assembled TET10 matrices `Amg` on the whole system against S13's p-multigrid with `Amg` or Cholesky as its TET4 coarse solve; `AmgHierarchy::update` (new values on the same pattern and aggregates, for Newton steps) | CMP-11, FEM-04 | P2 | Todo | 1. Table of setup time, iterations and solve time to 1e-8 (`solve_gpu`, both paths) on the FEM-04 golden models and a 2 M DOF TET10 part for the three variants; S13 (FEM-08) picks its default from it. 2. `update` after a value change gives the iterations of a fresh `build` within 10 % in ≤ 60 % of its time. |

Status values: `Todo`, `Refining`, `Ready`, `In progress (agent/branch)`, `Review`, `Done`, `Blocked (reason)`.

## Testing
- Every GPU routine has a CPU reference in the crate, and every GPU test runs on WARP in CI
  (FND-05) and on the reference GPU locally. Timing assertions run only on the reference GPU
  (`AMG_BENCH_REFERENCE=1`); WARP checks correctness only.
- **Both precision paths** (owner policy, QUESTIONS #81). Numeric GPU tests are written once,
  generic over `R: GpuReal`, and the CMP-07 harness runs them per precision:
  - **F32 path:** CI on WARP (DX12) and the reference GPU on DX12 (the default device). This
    path is always exercised by CI.
  - **F64 path:** needs a device with `SHADER_F64`, which in wgpu 30 means Vulkan. CI's Windows
    runners have only WARP (DX12), so the F64 path is tested by the **f64 gate**: on the
    reference machine, `AMG_WGPU_BACKEND=vulkan AMG_REQUIRE_F64=1 cargo nextest run -p
    amg-compute`, run by the implementing agent before setting a WP touching numeric kernels to
    `Review`, with the result recorded in the Refinement log. The same Vulkan device also runs
    the F32 path with `AMG_COMPUTE_PRECISION=f32`, so both paths are compared on one device.
  - **Explicit skip:** on a device without `SHADER_F64` every f64 case is reported as skipped
    with its reason (never silently passed), and fails instead when `AMG_REQUIRE_F64=1`.
  - **CI later:** a Mesa lavapipe (software Vulkan) job, installed the way `install-warp` is,
    would run the F64 path in CI if lavapipe reports `shaderFloat64` on the runner (to verify;
    lane E request, open question 9). When it exists it sets `AMG_REQUIRE_F64=1`.
- Property tests (proptest): primitives vs CPU references; `SymCsr` validation; sort stability;
  `Ldlt::inertia` vs dense.
- Solver tests on `testprob` problems with known answers (manufactured solutions for Poisson,
  dense eigen references for n ≤ 3 000).
- Determinism tests: repeated runs bit-identical (CPU across thread counts; GPU on one device).
- Golden: CMP-02's sphere grid (error and byte counts) under `tests/golden/compute/`. No other
  WP produces geometry.

## Performance targets
| Target | Value | Tied to |
|---|---|---|
| Direct solve, 499 k DOF 3-D elasticity (CMP-03 measured; target moved to CMP-10 + FEM-08, owner 2026-11-11) | ≤ 20 s analyse + factor + solve (CMP-03: AMD 413 s under load, ND 42.6 s idle; CMP-10 `NestedDissection`: grid 33.5 s, TET10 bracket 18.4 s) | vision FEA 500 k DOF < 30 s (S13 note §8.1 split) |
| Modal, 8 modes incl. factorisation (CMP-04; narrowed 2026-12-03) | ≤ 40 s at 273 k DOF (guard); 499 k DOF recorded: 84.6 s (factor 37.4 s + Lanczos 45.3 s), larger models to CMP-09 / FEM-08 | FEM-07 < 60 s |
| GPU PCG throughput, 1.03 M DOF elasticity (CMP-08) | ≥ 250 iterations/s | FEM-08 2 M DOF < 60 s |
| MGPCG, 17 M DOF scalar Q1 (CMP-05) | < 2 s, ≤ 25 iterations at 129³ (CMP-05: 0.37–0.49 s and 11 iterations at 257³, 10 at 129³, F32 DX12; F64 Vulkan 1.13 s) | GEN-03 1 M voxels < 2 s; vision topopt 1 M voxels × 100 iterations < 5 min |
| AMG, 1.03 M DOF unstructured elasticity (CMP-11) | CPU setup < 5 s, iterations ≤ 1.5× those at 125 k DOF (CMP-11: 3.1–3.4 s; 12 against 10; solve 0.27 s on F32 DX12) | CMP-12, FEM-08 |
| Primitives (CMP-01) | reduce ≥ 60 %, scan ≥ 30 % of copy bandwidth; sort ≥ 1 G pairs/s | AM-13, IMP-02 |
| Brick lookups (CMP-02) | ≥ 0.5 G trilinear samples/s | IMP-02, IMP-05 |
| UI thread | never blocks: all waits are on job threads (`ComputeCtx::finish`, `Readback::wait`) | vision 16 ms |

GPU solver bars (CMP-08, CMP-05, CMP-09) apply to the F32 path on the default DX12 device; the
F64 path's numbers (Vulkan) are recorded beside them without a bar until open question 8 is
answered.

## Open questions
1. ~~(from S10, 2026-10-20) `SHADER_F64` is Vulkan-only in wgpu 30, so the default DX12 device never has it; plan f32 or emulated-double kernels.~~
   ~~**Resolved 2026-11-08:** f32 kernels only, accuracy through f64 iterative refinement on the
   CPU; no emulated double (WGSL `fma` is not guaranteed fused on DX12, FXC may reorder, and the
   RTX 5060 Ti runs FP64 at 1/64 rate anyway). Note §2.1.~~
   **Re-resolved 2026-11-09 (owner, QUESTIONS #81, the f32-only proposal not accepted):** f64
   kernels where the device has `SHADER_F64`, f32 kernels with f64 CPU iterative refinement as
   the fallback, chosen at runtime; both paths tested. Still no emulated double. Design, note
   §2.1, ADR-004 note.
2. ~~(from S16, 2026-10-20) AM-13 (GPU orientation scoring, Phase 4) depends on CMP-01 and keeps its backend behind `ComputeBackend` with a CPU reference.~~
   **Resolved 2026-11-08:** CMP-01 ships a `cpu` reference for every primitive, so AM-13's CPU
   path can use the same semantics. `ComputeBackend` stays S07/S16's enum; `amg-compute` does
   not define a competing one (it has `SolverDevice` for solvers only).
3. ~~(integration, 2026-10-20) Agreed earlier-wave repoint applied: CMP-01 now depends on FND-09 (`amg-jobs::gpu`) instead of FND-04.~~
   **Resolved 2026-11-08:** the FND-09 dependency now sits on CMP-07 (the new GPU layer); CMP-01
   depends on CMP-07.
4. ~~(from S08, 2026-11-08) IMP-02 and IMP-12 need from CMP-02 a sparse brick grid with brick edge 8, `half::f16` (and f32) storage, insert/lookup by brick coordinate, and a GPU layout (brick table + hash or dense index) that WGSL can read. S08 wraps it as `SdfBricks` / `SampledGrid`, so the CMP-02 type name can still change.~~
   **Resolved 2026-11-08:** `BrickGrid<T>` / `GpuBrickGrid` (Interfaces): edge 8, f16/f32/u8,
   `insert`/`lookup` by `BrickCoord`, `CORNERS` layout for S08's 9³ samples, two fill codes for
   inside/outside, a two-level dense index (not a hash, for deterministic GPU allocation) and
   generated WGSL accessors. Note §4.
5. ~~(from S13, 2026-11-08) S13 lists what FEM needs from CMP-03 (symbolic/numeric Cholesky, multi-RHS, pivot report, memory estimate, LDLᵀ), CMP-04 (shift-invert Lanczos with a factorisation callback) and CMP-05 (f32 CSR PCG with a `Preconditioner` trait for p-multigrid) under Interfaces → "Needed from other specs"; see `docs/notes/simulation-fem.md` §8.~~
   **Resolved 2026-11-08:** all in Interfaces. CMP-03: `SymCsr` (upper), `SymbolicFactor` +
   `Cholesky`/`Ldlt`, `solve_many`, `PivotReport`, `FactorEstimate`, `Inertia`. CMP-04:
   `lanczos` with a `ShiftInvert` callback, `Which::{Nearest, Band}`, B-orthonormal vectors. The
   f32 CSR PCG with the `GpuPreconditioner` trait and Chebyshev–Jacobi is in **CMP-08** (new),
   which CMP-05 now depends on; FEM-08 can depend on CMP-08 instead of CMP-05 if S13 wants it
   earlier (note in S13 open questions).
6. ~~CUDA timing: ADR-004's amendment calls CUDA the first optimisation once wgpu solvers are
   benchmarked, but the roadmap keeps CMP-06 at P3 in Phase 6. (QUESTIONS #80.)~~
   **Resolved 2026-11-09 (owner, QUESTIONS #80 (b)):** CMP-06 moves to Phase 5 at P2 and is
   started only if the wgpu solver benchmarks miss their budgets; CUDA becomes the default only
   if ≥ 1.5× faster. CMP-06 row updated.
7. ~~Accept the no-f64-on-GPU policy (note §2.1) as an ADR-004 note? (QUESTIONS #81.)~~
   **Resolved 2026-11-09 (owner, QUESTIONS #81):** not accepted; the ADR-004 note states the
   owner's policy instead (open question 1).
8. ~~(2026-11-09, QUESTIONS #103) **Default backend and the f64 path.** In
   wgpu 30 only Vulkan reports `SHADER_F64`, and the Windows default device is DX12 (FND-09), so
   with default settings no Windows user ever gets the F64 path. Options: (a) keep DX12 as the
   default; the F64 path runs only with `AMG_WGPU_BACKEND=vulkan` (or a later setting), and the
   budgets bind on the F32 path; (b) make Vulkan the Windows default (an S00/S10 decision that
   also moves rendering); (c) a second, compute-only Vulkan `Gpu` for solvers when the render
   device is DX12 (needs an ADR-004 change: "one device"). Related: the RTX 5060 Ti runs FP64 at
   1/64 of FP32, so compute-bound kernels (matrix-free H8, Chebyshev) may miss GEN-03 / FEM-08
   budgets on the F64 path, while bandwidth-bound CSR SpMV should be about 1.5× slower per
   iteration. Should `Auto` stay "F64 whenever available" for every solver, or may a solver
   pick F32 + refinement on F64 devices when its F64 bench misses budget? *Recommended:* (a) now,
   and decide the second part from the CMP-08 / CMP-05 bench tables (both paths recorded).
   Refinement log 2026-11-09.~~
   **Resolved 2026-11-10 (owner, QUESTIONS #103 (a)):** DX12 stays the Windows default; the F64
   path runs only with `AMG_WGPU_BACKEND=vulkan`, and the budgets bind on the F32 path. Still
   open, decided from the CMP-08 / CMP-05 bench tables: whether a solver may pick F32 +
   refinement on an F64 device when its F64 bench misses budget.
   **CMP-08 numbers (2026-12-04, RTX 5060 Ti, `benches/iterative.rs`, `q1_elasticity(70)`,
   1 029 000 DOF, `BlockJacobi3`, release):**

   | Device, path | PCG it/s | GPU idle | SpMV / it | `solve_gpu` to 1e-8 | outer, inner it |
   |---|---|---|---|---|---|
   | DX12, F32 | 553.9 | 1.35 % | 1.67 ms | 2.91 s (+0.60 s upload/setup) | 3, 1319 |
   | Vulkan, F32 (`ForceF32`) | 544.6 | 2.70 % | 1.68 ms | 3.12 s (+0.32 s) | 3, 1319 |
   | Vulkan, F64 | 374.5 | 2.01 % | 2.41 ms | 2.37 s (+0.49 s) | 1, 625 |

   CSR SpMV is bandwidth-bound: F64 is 1.45× slower per iteration, but its single outer step
   needs fewer than half the iterations (625 vs 1319), so the F64 `solve_gpu` is **1.3× faster**
   than the F32 path to the same 1e-8 residual. For CSR-based PCG, "F64 whenever available"
   costs nothing; the question stays open for compute-bound operators (CMP-05, GEN-03).
   **CMP-05 numbers (2026-12-04, RTX 5060 Ti, `benches/multigrid.rs`, release): MGPCG on
   `Q1Poisson` 257³ (16 974 593 DOF), `simp_field` contrast 1e3, `x = 0` fixed, `Gmg` default
   (6 levels to 9³), `pcg_gpu` to 1e-6, `check_every` 1:**

   | Device, path | iterations | solve (best of 3) | ms / it | GPU busy | `Gmg::build` |
   |---|---|---|---|---|---|
   | DX12, F32 | 11 | 0.366–0.491 s | 33–45 | 337 ms | 0.37–0.65 s |
   | Vulkan, F32 (`ForceF32`) | 11 | 0.365 s | 33 | 340 ms | 0.34 s |
   | Vulkan, F64 | 11 | 1.131 s | 103 | 967 ms | 0.47 s |

   (DX12 range: two runs while another worker used the machine.) The matrix-free stencil is
   compute-heavier than CSR SpMV, so F64 is **3.1× slower** per MGPCG solve to 1e-6 at the same
   iteration count. To 1e-8 with refinement (`solve_gpu` over `q1_poisson_csr`, 129³, Vulkan):
   F32 path 3 outer / 15 inner, 0.45 s; F64 path 1 outer / 13 inner, 0.26 s — the F64 path
   still wins there because each F32 outer step costs a CPU f64 residual and transfers. Data
   for the open part: for loose matrix-free solves (S14 topopt at ≥ 1e-5, no `cpu_a`) F32 is
   about 3× faster; for 1e-8 solves F64 is faster. GEN-03 (H8 elasticity, compute-bound) should
   record its own pair before the owner decides.
9. (2026-11-09, request to lane E / S00) Optional CI job with a Vulkan software adapter (Mesa
   lavapipe) so the F64 path runs in CI; until then the f64 gate is local (Testing).

## Refinement log
### 2026-11-08 - S15-refine (lane F refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs (ADR-004, ADR-006, ADR-012, ADR-014),
  roadmap, QUESTIONS, S00 (FND-09 log), S08 (Interfaces, Interface-changes note for S15, the
  2026-11-08 log), S13 (refined 2026-11-08: Needs from S15, `docs/notes/simulation-fem.md` §7–8),
  S14, S16 (AM-13, AM-09, `am-build-prep.md` §5.4), S10 (`SHADER_F64`), the implicit-modeling
  note §3–5, and the code: `crates/amg-compute` (empty: Cargo.toml depends on core and jobs),
  `crates/amg-jobs/src/gpu` (`Gpu`, `GpuConfig` defaults DX12 + FXC + optional `SHADER_F64 |
  TIMESTAMP_QUERY`, `upload`, `storage`, `readback`, `compute_pipeline` cache with override
  constants, `GpuError` + `Diagnostic`), `JobCtx`, the workspace pins (`wgpu =30.0.1`,
  `faer =0.23.2` in `amg-mesh`/`amg-sketch`, `blake3`, `rayon`), and S07's `ComputeBackend`.
- **Reference machine checked** (owner's machine): Ryzen 7 5700X3D 8 cores, 32 GB RAM, RTX 5060
  Ti 16 GB (driver 617.14). Used for the direct-solver size limits and VRAM budgets.
- **Researched:** wgpu 30 feature support on DX12/FXC (no subgroups, no `f16`, no f64), WGSL
  atomics and packing built-ins, portable scan (Levien 2021; decoupled look-back hazards;
  decoupled fallback 2025), Onesweep and `wgpu_sort`, OpenVDB/NanoVDB, faer's sparse
  factorisations (`=0.23.2` pinned; 0.24.4 on crates.io), CHOLMOD licensing, mixed-precision
  refinement (Carson–Higham), spectral-transformation and thick-restart Lanczos, buckling mode
  (Grimes–Lewis–Simon), LOBPCG, Chebyshev smoothing (Adams et al.), GPU topology-optimisation
  MGPCG (Wu–Dick–Westermann 2016, Aage et al. 2017), smoothed aggregation, AMGCL. Fusion has no
  user-visible behaviour for this spec (its solvers are internal); the parity targets come from
  S13/S14 budgets. Details and sources in `docs/notes/compute-numerics.md`.
- **Decided:**
  - f32-only GPU kernels with f64 CPU refinement; no df64 (open question 1).
  - Kernels target FXC/SM 5.1 (no subgroups); f16 packed in `u32`.
  - Deterministic GPU results on one device: tree reductions, scan-based allocation, no float
    atomics.
  - Reduce-then-scan scan and radix sort (no look-back) for portability.
  - Brick grid: fixed two-level tree with a dense root over 64³-cell tiles (matches S08's
    tiles), not a hash (open question 4).
  - faer only, at the workspace pin; no CHOLMOD unless CMP-03 misses budget by > 2×; LU dropped
    (no consumer); LBLᵀ for indefinite shifts; inertia for Sturm checks.
  - IC(0) dropped (sequential triangular solves; S13 uses p-multigrid). Block Jacobi and
    Chebyshev instead.
  - GPU CSR uses full storage (no float atomics for symmetric SpMV).
  - PCG generic over a crate-private `VectorBackend` (ADR-004 amendment).
  - `amg-compute` defines no `ComputeBackend`; `SolverDevice` covers solvers (open question 2).
- **WP changes** (CMP-01..06 keep their IDs and meaning; CMP-01, CMP-02, CMP-03, CMP-04, CMP-05
  are referenced by S08, S13, S14, S16, the AM note and the roadmap):
  - New CMP-07 (GPU layer) split out of CMP-01; takes the FND-09 dep. CMP-01 keeps reductions,
    scans, sort (and adds compaction, segmented reduce, atomic counters for S16); deps CMP-07.
  - CMP-02: unchanged meaning; Done-when made concrete (was "used by IMP-02, GEN-02", which is
    not checkable inside S15).
  - CMP-03: LU dropped; symbolic reuse, estimate, pivot report, LDLᵀ/LBLᵀ, inertia, `testprob`
    added; adds dep FND-04 (`JobCtx`). The "1 M DOF benchmark" stays (test 2) with the 500 k
    budget as the hard bar.
  - CMP-04: Lanczos with vibration and buckling modes and band search. LOBPCG split out to new
    CMP-09 (P2).
  - New CMP-08 (operator/preconditioner traits, GPU CSR, PCG, Chebyshev, refinement) split out of
    CMP-05. CMP-05 keeps its meaning as the full GPU PCG + matrix-free + multigrid stack by
    depending on CMP-08; its own work is the geometric multigrid. IC(0) dropped. Adds dep CMP-02
    (`DenseGrid`).
  - CMP-06: deps CMP-05 and CMP-08; Done-when added; timing question to the owner (#80).
  - New CMP-10 (nested-dissection ordering, P2, conditional) and CMP-11 (smoothed-aggregation
    AMG, P2; S13 note §8.3 "later step").
- **Roadmap:** Phase 2 F gains CMP-07 (before CMP-01). Phase 3 F gains CMP-08. Phase 5 F gains
  CMP-09, CMP-10, CMP-11. Every WP is scheduled no earlier than its deps: CMP-07 needs FND-09
  and FND-05 (Phase 0), CMP-05 needs CMP-02 (Phase 2) and CMP-08 (Phase 3). Consumers stay
  behind their deps: IMP-02 (Phase 3) after CMP-02, FEM-04 (Phase 4) after CMP-03, AM-13
  (Phase 4) after CMP-01, FEM-08 and GEN-03 (Phase 4) after CMP-05.
- **Questions for the owner:** QUESTIONS #80 (CUDA timing), #81 (no-f64-on-GPU policy as an
  ADR-004 note).
- **Requests to other specs:** S13 (FEM-08 may depend on CMP-08 instead of CMP-05; S13's
  Interfaces name `amg_compute` types), S14 (GEN-03 implements `GridLevelOperator`), S08 (CMP-02
  shape delivered; fill mapping). Each is a short dated note in that spec.
- Status set to `Refined`.

### 2026-11-09 - owner answers QUESTIONS #80, #81 (lane F refinement)
- **Read:** QUESTIONS #80 and #81 (owner answers), ADR-004, this spec, note §1–2 and §7–8, S00
  FND-09 (log: `SHADER_F64` absent on DX12 with the RTX 5060 Ti), `crates/amg-jobs/src/gpu`
  (`GpuConfig::optional_features` = `SHADER_F64 | TIMESTAMP_QUERY`; `backend.rs`: DX12 default
  on Windows, `AMG_WGPU_BACKEND=dx12|vulkan|warp`), `.github/workflows/ci.yml` (all jobs on
  `windows-2025`, GPU tests on WARP with `AMG_REQUIRE_GPU=1`), and the wgpu 30.0.1 / naga 30.0.1
  sources in the cargo registry.
- **#81, owner did not accept f32-only.** Policy: f64 kernels where the device has
  `SHADER_F64`, f32 + f64 CPU iterative refinement as the fallback; both paths tested. Applied:
  - Interfaces: new `amg_compute::precision` (`Precision`, `PrecisionPolicy` with `Auto` /
    `ForceF32` / `RequireF64`, `AMG_COMPUTE_PRECISION`, `GpuReal` for f32/f64,
    `device_precision`), `SolverDevice::precision`, `Kernel::with_precision`, `prelude_wgsl`
    (replaces `PRELUDE_WGSL`; binds `alias real`), `ComputeError::{Unsupported, Config}`. Numeric
    GPU types are generic over `R: GpuReal` with default `f32` (`GpuOperator<R>`,
    `GpuPreconditioner<R>`, `GpuCsr<R>`, `Jacobi<R>`, `BlockJacobi3<R>`, `Chebyshev<R>`,
    `pcg_gpu<R>`, `GridLevelOperator<R>`, `Gmg<R>`, `Q1Poisson<R>`, `lobpcg<R>`); `dot`,
    `segmented_reduce` and the reductions accept f64. New `GpuSystem` + `solve_gpu`: the one
    place that picks the path (F64: PCG to the final tolerance, normally one outer step; F32:
    `refine` with a loose inner f32 PCG).
  - **Generic, not dual, kernels.** WGSL has no generics, so each numeric kernel is one source
    over `alias real`, and the prelude binds it to f32 or f64. The pipeline cache keys on the
    full source, so both variants coexist. Checked in naga 30: f64 needs no `enable` directive
    in WGSL (only the `FLOAT64` capability, which wgpu grants with `SHADER_F64`); f64 literals
    use the `lf` suffix, so kernels write constants as `real(…)` conversions. Atomics stay
    u32/i32 (no float atomics on either path).
  - **How the fallback is chosen:** at runtime, per device, from `Gpu::has(SHADER_F64)` (the
    feature is already requested as optional by FND-09's `GpuConfig`); never a Cargo feature.
    `ForceF32` lets one f64-capable device run both paths.
  - Grids, scan, compaction and sort are integer or storage formats and are unchanged; S08 / S16
    kernels may use `GpuReal` / `Precision` for their own numerics.
  - WP Done-when: CMP-07 (precision tests 7–9, skip/require rule), CMP-01 (f64 reductions),
    CMP-08 (tests on both paths, `solve_gpu` selection test 7), CMP-05, CMP-09, CMP-11 (both
    paths). Budget bars stay on the F32 path on the default device; F64 numbers recorded.
    CMP-02, CMP-03, CMP-04, CMP-10 unchanged (CPU or storage only). No new WP: the precision
    layer fits CMP-07 and the generic kernels are written once inside the existing WPs.
  - **Testing the f64 path:** CI has only WARP (DX12), which never has `SHADER_F64`. So: the
    "f64 gate" on the reference machine (Vulkan, `AMG_REQUIRE_F64=1`), recorded in this log
    before Review; on every other device the f64 cases are skipped with a reason. A lavapipe
    CI job would close the gap (open question 9; lavapipe's `shaderFloat64` on the runner not
    verified here).
- **Does the default backend matter? Yes.** wgpu-hal 30.0.1 sets `SHADER_F64` only in
  `vulkan/adapter.rs` (from `VkPhysicalDeviceFeatures::shaderFloat64`). The DX12 HAL never
  reports it (although D3D12 hardware has `DoublePrecisionFloatShaderOps` and SM 5.1 has
  `double`), and `wgpu-types` documents `SHADER_F64` as "Supported Platforms: Vulkan". Metal never
  reports it: MSL has no double type and naga's MSL backend rejects f64. So the owner's
  "Vulkan/Metal" is in practice Vulkan only; macOS would always run the F32 path. On Windows the
  default device is DX12 (`BackendSelection::platform_default`), so with default settings every
  Windows user runs the F32 path, and the F64 path needs `AMG_WGPU_BACKEND=vulkan`. The
  backend default therefore decides which path users get; S15's code is the same either way
  (precision is per `Gpu`). Options and the FP64-rate concern (RTX 5060 Ti: FP64 at 1/64 of
  ~23.7 TFLOPS FP32 ≈ 0.37 TFLOPS; 448 GB/s; f64 CSR SpMV at ~0.17 flop/byte stays
  bandwidth-bound, about 1.5× slower per iteration than f32 (12 vs 8 bytes per non-zero), while
  compute-bound matrix-free kernels may be much slower) are open question 8 for the owner. Not
  changed here: the DX12 default is S00/S10's, and the kernels must stay FXC-safe for the
  fallback anyway. If a later wgpu reports `SHADER_F64` on DX12, `Auto` picks it up with no
  code change.
- **#80 (b):** CMP-06 moves to Phase 5 at P2, gated on the wgpu solver benchmarks missing their
  budgets (CMP-08 bench 3, CMP-05 bench 2, FEM-08 / GEN-03 budget benches); default only if
  ≥ 1.5× faster on the same precision path. CMP-06 also covers f64 (CUDA devices always have
  it). Note §8 updated.
- **Roadmap (for the coordinator; this refinement does not edit it):** CMP-06 from Phase 6 to
  Phase 5 lane F, with the gate above.
- **Requests to other specs:** S13 (FEM-08 wording "f32 PCG", "wgpu DX12 has no f64"; the
  p-multigrid should be generic over `R: GpuReal`), S14 (GEN-03 "f32" H8 operator; generic over
  `R`), lane E (lavapipe CI job). Listed for the coordinator; not edited here.
- Status stays `Refined`.

### 2026-11-09 - CMP-07 GPU layer and precision selection (lane F implementation)
**Landed** in `crates/amg-compute`: `ComputeError` + `Diagnostic`, `SolverDevice`,
`precision` (`Precision`, `PrecisionPolicy`, `PRECISION_ENV`, `GpuReal`, `device_precision`),
`gpu` (`GpuVec`, `Kernel`, `ComputeCtx`, `UniformSlot`, `prelude_wgsl`); the per-precision harness
in `tests/common` (`gpu_test_per_precision!`, the f64 skip/require rule); `tests/gpu_layer.rs`;
`benches/gpu_layer.rs`. Deps: `half` 2.7.1 (MIT/Apache-2.0, new THIRD_PARTY row), `bytemuck`,
`rayon`, `thiserror`.

**Measured on the reference machine** (RTX 5060 Ti, driver 32.0.16.1714 / 617.14; WARP is
Microsoft Basic Render Driver 10.0.26100.9711). All runs `--no-capture`, `AMG_REQUIRE_GPU=1`,
`AMG_STRICT_TIMING=1`.

| Done-when | DX12 (reference) | WARP | Vulkan (reference) |
|---|---|---|---|
| 1. `dispatch_1d`, n up to 2²⁶ + 3, exactly once | pass, F32; largest n 745 ms | pass, F32; 1.50 s | pass, F32 411 ms and F64 610 ms |
| 2. `zeroed` past the limit (2 147 483 644 bytes) | `TooLarge` | `TooLarge` | `TooLarge` |
| 3. `finish` after `destroy` | `DeviceLost` in 295 µs | 307 µs | 150 µs |
| 5. `take_timings` | 3 entries (1.2–3.0 µs) | 3 entries | 3 entries (1.9 µs) |
| 7. `Auto` resolves to | F32 | F32 | F64 |
| 8. f64 cases | skipped, `f64: adapter has no SHADER_F64` | skipped, same reason | run |

- Done-when 4 (release, DX12, timestamps on): **14.4 µs CPU per empty dispatch** recorded and
  submitted (budget 20 µs; 655 batches of 1 000; criterion 14.5–16.3 ms per 1 000).
- Done-when 5, without `TIMESTAMP_QUERY`: empty, on every device.
- Done-when 6: `cargo deny check` and `cargo deny --all-features check` pass.
- Done-when 7: `RequireF64` on DX12 and WARP returns `Unsupported`, no panic; `parse` unit tests.
- Done-when 8: under `AMG_REQUIRE_F64=1` an f64 case that cannot run fails (`f64_skip_and_require_rule`).
- Done-when 9, f64 gate: `AMG_WGPU_BACKEND=vulkan AMG_REQUIRE_F64=1 cargo nextest run -p
  amg-compute` (also with `AMG_REQUIRE_GPU=1 AMG_STRICT_TIMING=1 AMG_BENCH_REFERENCE=1`):
  ```
  adapter: NVIDIA GeForce RTX 5060 Ti (Vulkan, DiscreteGpu, driver NVIDIA 617.14), SHADER_F64: true, TIMESTAMP_QUERY: true
  n = 16776961: every index written exactly once (F64, 127.8645ms on NVIDIA GeForce RTX 5060 Ti)
  n = 67108867: every index written exactly once (F64, 610.0639ms on NVIDIA GeForce RTX 5060 Ti)
  bit-exact: 1048576 of 1048576 F64 values
  Auto resolved to F64
  Summary [  15.473s] 40 tests run: 40 passed, 0 skipped
  ```
  The same device with `AMG_COMPUTE_PRECISION=f32`: 40 passed; both f64 cases report
  `SKIP: f64: AMG_COMPUTE_PRECISION=f32`.

**Decisions and deviations:**
- Each dispatch is its own compute pass, so timestamps work with plain `TIMESTAMP_QUERY`.
- A batch is submitted automatically at 1 024 dispatches (two timestamps each must fit one query
  set). An automatic submission keeps uniform slots alive; only `submit` releases them.
- `take_timings` keeps the last 256 batches, so a solver that never calls it stays bounded. It
  waits for the timestamps, so it is job-thread only.
- `AMG_COMPUTE_PRECISION=f32` maps to `ForceF32` and `f64` to `RequireF64`. In the harness `f32`
  skips the f64 cases and `f64` requires them, like `AMG_REQUIRE_F64=1`.
- `amg-compute` depends on `amg-jobs` by path with `default-features = false`, so the `gpu`
  feature is real; `--no-default-features` builds.
- `SolverDevice::Cuda` and the `cuda` feature are not added; they arrive with CMP-06.

**Leftovers:**
- f64 skips are printed to stderr, and nextest hides the output of passing tests, so CI needs
  output capture to show them (Interface changes below).
- `GpuVec::read` panics on an empty vector because `Readback` has no zero-length form. CMP-01's
  size-0 cases must not read back, or need the additive `amg-jobs` change below.
- GPU out-of-memory below the binding limit still reaches wgpu's error handler (a panic):
  `ComputeError` has no variant for it. Only the binding limit is checked (Done-when 2).

### 2026-11-10 - CMP-01 GPU primitives (lane F implementation)
Branch `engels-hub/wp-CMP-01-gpu-primitives`; status → `Review`. New module `amg_compute::prim`
(`gpu` feature for the GPU parts, `prim::cpu` always available).

**What landed:**
- `Primitives` (kernel cache + methods on a `ComputeCtx`): `reduce` (sum/min/max on f32/f64/u32/i32),
  `dot`, `segmented_reduce` (f32/f64), `scan` (exclusive/inclusive, optional total), `compact`,
  `sort` (stable LSD radix, keys + optional values, `key_bits` 1..=32), `AtomicCounter`;
  `prim::cpu` has a bit-exact reference of each.
- Determinism: reductions are a fixed tree (256 threads × 8 elements per tile, halving strides,
  one pass per level), mirrored by `cpu::reduce`; no float atomics. `dot` multiplies in its own
  kernel (products rounded to `real`) and then reduces, so there is no FMA contraction and the
  CPU reference is exact. Float min/max use identities ±finite MAX; NaN behaviour is unspecified.
- Scan is reduce-then-scan with recursion on the tile totals; compaction is a flags scan plus a
  scatter; sort is 5-bit-digit LSD passes (7 for 32 bits): per-tile histogram, scan of the
  digit-major histogram, in-tile stable sort (4-way splits of two digit bits on packed
  `digit << 11 | index` words) and a scatter to `offset + rank`.

**Results (reference GPU RTX 5060 Ti, 2²⁶ elements; DX12 unless noted, `AMG_STRICT_TIMING=1` passes):**

| Measure | Result | Bar |
|---|---|---|
| copy (read + write) | 1.446 ms, 371 GB/s | - |
| reduce f32 sum | 0.917 ms, 293 GB/s = 79 % of copy | ≥ 60 % |
| scan u32 exclusive | 2.547 ms, 211 GB/s = 57 % of copy | ≥ 30 % |
| sort 2²⁴ pairs | 13.4 ms = 1.25 G pairs/s (Vulkan 13.4 ms, 1.25 G pairs/s) | ≥ 1 G pairs/s |
| rayon `par_sort_by_key` 2²⁴ pairs | 160 ms (0.10 G pairs/s): GPU 12.0× | ≥ 3× |
| f64 reduce 2²⁵ (Vulkan) | 0.930 ms, 289 GB/s | recorded |
| f64 dot 2²⁵ (Vulkan) | 12.7 ms | recorded |
| f32 dot 2²⁵ (Vulkan) | 7.7 ms | - |

Bandwidth counts the ideal bytes (copy and scan 2 N, reduce N); the copy of the unsorted input
is subtracted from the sort time. Sort tuning history (2²⁴ pairs): 8-bit digits 18-25 ms,
4-bit 19 ms, 6-bit 17.5 ms, 5-bit 13.4 ms; 4 elements per thread beat 2 and 8.

**Test runs:** `cargo nextest run -p amg-compute` passes 63/63 on DX12 hardware, on WARP
(`AMG_WGPU_BACKEND=warp`, 8.5 min: the 2²⁴-element cases are slow there; f32 sums within
n·ε₃₂·Σ|x|) and on the f64 gate (`AMG_WGPU_BACKEND=vulkan AMG_REQUIRE_F64=1`, f64 bit-equal to
the tree-order reference). Sizes {0, 1, 255, 256, 257, 65 537, 2²⁰+7, 2²⁴}; 3-run bit identity;
stability property test vs `sort_by_key`. `amg-jobs` 61/61.

**Findings and deviations:**
- DX12/FXC zero-initialises workgroup memory by unrolling, and the compile time grows about
  quadratically with the array size (13 s for the scan and the sort scatter). Every `prim`
  kernel writes a workgroup word before reading it, so they opt out (Interface changes).
- Scratch buffers (dot products, scan partials, sort temporaries and histograms) are allocated per
  call, not pooled. This makes `dot` slow on large inputs (zero-filling a 2²⁵-element temporary
  per call) and is the first thing to fix if a consumer calls it in a loop.
- `GpuReal` gained the supertrait `ReduceScalar` (sealed) so the generic methods can pick the
  kernel type; `u32`/`i32` implement `Sealed`.
- `GpuVec::zeroed` now allocates at least one element (was: at least 4 bytes). Binding an empty
  f64 vector failed validation (minimum binding size 8).
- The CMP-07 leftover is avoided: size-0 cases never read back.

**Leftovers:**
- Pool the scratch buffers; fuse `dot` into the first reduce pass without FMA contraction.
- Sort supports 32-bit keys with 32-bit values only; 64-bit keys and payload structs need a
  new WP if a consumer wants them (AM-13 needs neither).
- The WARP run takes 8.5 min; the 2²⁴ cases may want a smaller size or an `slow` filter in CI.

### 2026-11-10 - CMP-03 sparse direct solvers (lane F implementation)
- **Landed** (`crates/amg-compute`): `sparse` (`SymCsr` with validated `from_raw`, `diagonal`,
  `get`, deterministic row-parallel `spmv` through a lazily built lower-triangle index,
  `add_scaled`, `same_pattern`; `TripletBuilder`; `Ordering`, `FactorOpts`, `FactorEstimate`,
  `PivotReport`, `Inertia`; `SymbolicFactor` (reusable `Arc`, exact `estimate`, `permutation`);
  `Cholesky` (faer supernodal LLᵀ, `pivots`, `solve_in_place`, `solve_many`); `Ldlt` (faer
  intranode Bunch–Kaufman LBLᵀ, `inertia`, solves)); `testprob` (`q1_poisson`, `q1_elasticity`
  with stiffness + consistent mass + body load, `simp_field`). Tests: 18 in
  `tests/sparse_direct.rs` (2 proptests, 1 ignored large analysis) + unit tests; bench `benches/sparse_direct.rs`.
- **faer details** (0.23.2, workspace pin, now with its `rayon` feature): the analysis always asks
  for the supernodal factorisation (`SupernodalThreshold::FORCE_SUPERNODAL`) so `Ldlt` always
  pivots; faer still picks simplicial when `L` has no off-diagonal entries (diagonal matrices),
  which is handled. faer's `SymmetricOrdering::Identity` ignores `Side::Lower` in the symbolic
  phase, so `Ordering::Identity` is passed as an explicit identity permutation. Indices are
  `usize` (a 1 M DOF factor overflows u32 value offsets), so the column indices are copied once
  per analysis; values are passed without a copy. faer does not report the failing pivot's value:
  `NotPositiveDefinite::pivot` is NaN (row is in the original numbering).
- **Additions beyond the Interfaces block** (additive): `SymCsr::get`, `SymbolicFactor::n`,
  `SymbolicFactor::numeric_factorizations`, `Cholesky::symbolic`, `Ldlt::symbolic`,
  `sparse::analyses_on_this_thread` (Done-when 6 counter; thread-local so parallel tests do not
  interfere), `Support: PartialEq + Eq`.
- **Deviation:** `q1_poisson(nodes, coeff: Option<&[f32]>)` and `simp_field(..) -> Vec<f32>`
  take/return a per-cell slice instead of CMP-02's `DenseGrid<f32>`, which does not exist yet.
  CMP-02 (or its first consumer) switches the signature when `DenseGrid` lands.
- **Dirichlet handling in `testprob`:** constrained DOFs stay in the system (3·55³ = 499 125
  rows) with zero off-diagonals and the assembled diagonal, so Clamped and Free share a pattern.
- **Done-when results** (reference machine, shared with 5 other build workers during the run):
  1. **Not met.** `q1_elasticity(55, Clamped)`, AMD, 16 threads, release: analyse 3.61 s +
     factor 372.7 s + solve 36.9 s (first solve; best of 5 later: 1.56 s) = 413 s vs the 20 s
     bar; relative residual 4.15e-12 (≤ 1e-10 met). Factor: 1.79e9 non-zeros, 17.11 GiB,
     2.53e13 flops (≈ 68 GFLOP/s achieved under load). Peak working set 17.3 GiB. The design
     note's "few hundred million non-zeros at 1 M DOF" was off by ~10× for AMD on a 3-D grid.
     Geometric nested dissection (test helper, estimate only): 8.66e8 non-zeros, 7.71 GiB,
     4.89e12 flops (5.2× fewer) — still ≈ 70 s at the measured rate, so ND alone (CMP-10) does
     not reach 20 s with faer on this machine.
  2. **Not met (not run).** Analysis only: `q1_elasticity(70, Clamped)` AMD estimate 4.29e9
     non-zeros, 40.43 GiB, 8.88e13 flops; above ~28 GB of usable RAM, so per the coordinator the
     1 M case was not factored. ND estimate: 2.32e9 non-zeros, 20.62 GiB, 2.10e13 flops (would
     fit). `estimate().bytes` vs measured storage: not measured at 1 M; at 500 k the estimate
     (17.11 GiB) is 6 % below the whole-process peak private memory sampled from outside
     (18.18 GiB, which also holds K and M, ≈ 0.44 GiB, the vectors and faer's transient
     workspace); the in-process before/after-factor reading needs a bench run.
  3. **Not met** at 500 k: `solve_many(6)` 7.61 s vs `solve_in_place` 1.56 s, ratio 4.87 (bar
     2). Correctness of multi-RHS checked (6 columns, residual ≤ 1e-10; small-problem test).
     faer's supernodal solve is memory-bound per column at this size; a blocked solve would need
     changes in faer.
  4. Met: `q1_elasticity(n, Free)` for n = 2..12 gives `NotPositiveDefinite` with a row or a
     `PivotReport` with `below_threshold`; the clamped matrix on the same analysis does not flag.
  5. Met: proptest (96 cases, n ≤ 59, diagonal + up to 3 signed rank-1 updates) — `inertia`
     equals faer's dense eigenvalue sign counts.
  6. Met: `analyses_on_this_thread` unchanged and `numeric_factorizations` = 3 after three
     re-factorisations (`Cholesky` ×2, `Ldlt`) on one `Arc<SymbolicFactor>`.
  7. Met: factor + solve (Cholesky and LBLᵀ) bit-identical over 2 runs for threads None / 1 / 4;
     `spmv` bit-identical across 1, 4, 16 threads.
  8. Met: unit test + proptest — unsorted, duplicate, lower, out-of-range and malformed
     `row_ptr` input all give `InvalidMatrix`.
- **Gates:** `cargo fmt --all --check`, `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings`, `cargo clippy --workspace --all-targets -- -D warnings`,
  `cargo nextest run -p amg-compute` (89 passed, 1 skipped: the `#[ignore]` large analysis-only
  test `large_analysis_estimates`, which produced the estimates above) all pass. No numeric GPU
  kernel was touched, so the f64 gate does not apply.
- **Leftovers / decisions for the owner:** the 20 s budget for 500 k DOF is out of reach with
  faer + AMD here (≈ 20× over). Options: (a) CMP-10 ND (≈ 5× fewer flops, ≈ 2.2× less memory;
  makes the 1 M case fit), (b) reconsider CHOLMOD/MUMPS-class supernodal (design note: only if
  CMP-03 misses by > 2× — it does), (c) move the S13 500 k path to the iterative solver
  (CMP-08 / FEM-08) and keep direct for smaller models. Re-measure on an idle machine before
  deciding (`AMG_BENCH_1M=1` only with ND).

### 2026-11-11 - CMP-03 owner decision on the missed budgets; ND 500 k measurement
- **Measurement** (`benches/sparse_direct.rs` with `AMG_BENCH_ORDERING=nd`, release, 16 rayon
  threads, idle machine, run once; criterion repeats skipped): `q1_elasticity(55, Clamped)` with
  the geometric nested dissection of the node grid: analyse 1.45 s + factor 40.23 s + solve
  0.93 s = **42.6 s**, residual 3.74e-12. Factor 8.66e8 non-zeros, `estimate().bytes` 7.71 GiB,
  4.89e12 flops (≈ 122 GFLOP/s). Peak working set 8.42 GiB, peak private 8.50 GiB (sampled from
  outside; includes K, f and vectors). `solve_many(6)` 1.97 s vs `solve_in_place` 0.84 s, ratio
  **2.34**. The AMD case was not re-run: its ≈ 18 GiB peak did not fit in the 14 GiB then free.
- **Recorded numbers for CMP-03 Done-when 1–3:** AMD 500 k 413 s on the loaded machine
  (residual 4.15e-12, 17.11 GiB est.); ND 500 k 42.6 s idle; 1 M analysis-only estimate AMD
  40.43 GiB / ND 20.62 GiB (not factored); `solve_many(6)` ratio 4.87 (AMD, loaded) and 2.34
  (ND, idle).
- **Owner decision (2026-11-11):** keep faer for small and medium problems; add nested
  dissection (CMP-10); route S13 cases of 500 k DOF and more to the GPU iterative solver
  (FEM-08). CMP-03 Done-when 1–3 are narrowed to the recorded measurements above. The 20 s
  (500 k) and 1 M-on-32 GB targets move to CMP-10 (ordering, direct path) and FEM-08 (iterative
  path for large models). No CHOLMOD/MUMPS.
- `docs/notes/compute-numerics.md` §5 corrected: the 1 M factor is ≈ 4.3e9 (AMD) / 2.3e9 (ND)
  non-zeros, not "a few hundred million".

### 2026-11-16 - CMP-10 geometric nested dissection (lane F implementation)
- **Landed** (`crates/amg-compute`, pure Rust, no new dependency, no `metis` feature):
  `sparse::nd` with `nested_dissection(a, coords)`; `Ordering::NestedDissection { coords }`
  (one position per row) and `Ordering::nested_dissection(node_coords, dofs_per_node)`;
  `FactorOpts::for_mesh`; `testprob::grid_coords` and `testprob::tet10_bracket` (+ `Bracket`).
  Tests: `tests/nested_dissection.rs` (5 + 1 ignored 500 k analysis), unit tests in `sparse::nd`
  and `testprob`. Bench `benches/sparse_direct.rs`: `AMG_BENCH_ORDERING=nd` now uses the new
  variant (`nd-grid` keeps CMP-03's hand-written grid dissection), plus `AMG_BENCH_BRACKET=1`,
  `AMG_BENCH_ONCE=1`, `AMG_BENCH_GRID=0`. Existing orderings, tests and results unchanged.
- **Algorithm:** recursive median cut along the bounding-box axes whose extent is ≥ 0.7 × the
  largest (all tried, smallest separator wins); the separator is the smaller one-sided boundary
  of the cut in the matrix graph restricted to the subset; halves first, separator last; subsets
  of ≤ 192 rows keep input order. Rows of one node share a position, so they stay together.
  Parallel (`rayon::join`) above 20 000 rows; the permutation is identical for 1, 4 and 16
  threads (test). Analysis time is lower than AMD's (below).
- **S13 bracket stand-in:** FEM-04's meshed 500 k DOF bracket does not exist yet, so
  `tet10_bracket(15)` stands in: a 4 × 2 × 0.5 base plate and 0.5 × 2 × 3 upright with two
  Ø 0.9 holes, voxelised at 15 cells/unit, 6 Kuhn tets per cell, TET10 nodes; 164 235 nodes,
  492 705 DOF, 20.2 M stored entries. The pattern is TET10 elasticity; the values are
  `(L ⊗ B)·h + h³·I` (SPD stand-in), which does not change fill or flops. FEM-04 should re-run
  Done-when 1 on its real mesh with `FactorOpts::for_mesh`.
- **Done-when 1 (met)**, `large_nd_estimates` (analysis only):
  | Problem | AMD factor nnz | ND factor nnz | Reduction | AMD / ND flops |
  |---|---|---|---|---|
  | `q1_elasticity(55)`, 499 125 DOF | 1.792e9 (17.11 GiB) | 8.623e8 (7.68 GiB) | **51.9 %** | 2.53e13 / 4.89e12 |
  | `tet10_bracket(15)`, 492 705 DOF | 8.079e8 (7.07 GiB) | 5.000e8 (4.25 GiB) | **38.1 %** | 3.49e12 / 1.29e12 |
  (The grid result is slightly better than CMP-03's hand-written dissection, 8.66e8.) At small
  sizes the thin-walled bracket gains less: at 12.5 k DOF ND has 6 % more non-zeros than AMD,
  at 38 k DOF 7 % fewer (flops 28 % fewer).
- **Done-when 2 (met; ND made the mesh default):** release bench, 16 rayon threads, one run
  each (`AMG_BENCH_ONCE=1`), machine shared with one other worker:
  - Bracket: AMD analyse 1.99 s + factor **26.60 s** + solve 0.81 s = 29.40 s; ND analyse 1.44 s
    + factor **16.44 s** + solve 0.55 s = **18.43 s** (factor −38 %), residuals 1.97e-11 /
    2.03e-11.
  - Grid `q1_elasticity(55)`: ND analyse 1.83 s + factor **30.84 s** + solve 0.85 s =
    **33.52 s**, residual 3.79e-12; `solve_many(6)` 1.94 s vs `solve_in_place` 0.87 s
    (ratio 2.23). AMD was not re-run: its ≈ 18 GiB peak does not fit in the ≈ 15 GB free
    during this run. Recorded AMD factor: 372.7 s (CMP-03, loaded machine); at the 131 GFLOP/s
    the bracket AMD run reached, its 2.53e13 flops would be ≈ 190 s, so ND's factor time is
    ≥ 80 % lower by any of these readings.
  - Since ND needs positions, `FactorOpts::default()` stays AMD (it has no coordinates and the
    existing behaviour must not change); `FactorOpts::for_mesh(node_coords, dofs)` is the
    default for mesh problems, and FEM-04 / FEM-07 should use it.
- **Budget status:** the 20 s analyse + factor + solve target is met on the bracket (18.4 s)
  but not on the 55³ grid (33.5 s; the cube is the worst case for separators). Large S13 cases
  stay on FEM-08 per the owner's 2026-11-11 decision. METIS not needed (Done-when 1 met by
  geometric ND); the `metis` feature is not added.
- **Gates:** `cargo fmt --all --check`, `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings`, `cargo nextest run -p amg-compute` (99 passed, 2 skipped: the
  `#[ignore]` large analyses) pass. Workspace clippy left to the coordinator.
- **Leftovers:** minimum-degree ordering of the leaves and separator refinement (e.g. greedy
  vertex-cover) could add a few percent on thin parts; 1 M DOF ND factorisation (`AMG_BENCH_1M=1
  AMG_BENCH_ORDERING=nd`, estimate 20.6 GiB) not run here (memory).

### 2026-11-28 - CMP-02 grids (lane F implementation)
Worktree `cmp-02`; status → `Review`. New module `amg_compute::grid` (`DenseGrid`, `BrickGrid`,
`TileBox`, `GridValue` for f16/f32/u8; feature `gpu`: `GpuBrickGrid`, `brick_grid_wgsl`) and
`testprob::sphere_bricks` (narrow-band sphere SDF used by the tests and the bench). Deps:
`blake3` (workspace, already in THIRD_PARTY; row extended); dev-deps `serde`, `toml` (workspace)
for the golden file. `half` was already in use (CMP-07).

**Results** (RTX 5060 Ti, driver 32.0.16.1714; WARP = Microsoft Basic Render Driver
10.0.26100.9818; Vulkan = same GPU, driver 617.14):

| Done-when | Result |
|---|---|
| 1. Sphere r = 50 at cell 0.5 (100 cells), `BrickGrid<f16>`, `CORNERS`, band ±4 | max trilinear error 0.00347 cell over 655 463 band points (bar 0.01); sign correct at 3 095 512 points (1 M random + a 2-cell lattice over the box, \|d\| > 0.01). 4 960 bricks, 56 tile nodes, index 114 944 B, bricks 7 231 680 B (golden `tests/golden/compute/brick_sphere.toml`) |
| 2. `bg_trilinear` at 2²⁰ random points vs CPU `trilinear` | DX12 max 1.39e-6 cell (f16), 1.32e-6 (f32); WARP 2.00e-6 / 2.04e-6; Vulkan 1.39e-6 / 1.32e-6 (bar 1e-3) |
| 3. `allocate` determinism and order; round trips | 3 runs bit-identical (root, tiles, data) and equal to the canonical CPU grid (`download == canonicalize`d CPU build; `upload` of that grid gives the same root/tile buffers), for f16/f32/u8 `CORNERS` and f16/u8 `CELLS`, 48 tiles, 6 633 bricks, on DX12, WARP and Vulkan. `upload` → `download` bit-exact for f16 (incl. NaN/inf bit patterns), f32, u8 (`CORNERS` and `CELLS`) and an empty grid |
| 4. Two insertion orders | reversed and shuffled rebuilds of the r = 50-cell sphere differ before and are `==` with equal `content_hash` after `canonicalize` (hash also order-independent before) |
| 5. Sphere r = 100 at cell 0.1 (1 000 cells) | 492 880 bricks, 5 104 tile nodes, 32 768 root entries: index 10 584 064 B = **1.47 %** of 718 619 040 brick bytes (bar 10 %); golden |
| 6. Bench `benches/grid.rs` | **8.26 G** `bg_trilinear` samples/s (2²⁴ random in-band points, r = 100-cell f16 sphere, 2.03 ms GPU time per dispatch; bar 0.5 G/s, asserted under `AMG_STRICT_TIMING=1`, passed). Recorded: r = 400 cells (115 MB of bricks, beyond L2) 2.34 G/s |
| 7. Box > 2²⁴ root tiles | `ComputeError::Shape` from `BrickGrid::new`, `TileBox::covering` and `GpuBrickGrid::allocate` (also for an `i32::MIN..i32::MAX` box); exactly 2²⁴ tiles is accepted |

**Decisions and deviations:**
- **Canonical / candidate order** is tile-major: root index (x fastest), then the 9-bit Morton
  code of the brick inside its tile (`TileBox::candidate_index`). A single global Morton index
  over a non-cubic box is sparse, so `allocate`'s mask would need a power-of-two cube of
  entries; tile-major keeps it dense (`tile_count * 512` entries) and gives the same locality
  inside a tile. `BrickCoord::morton` is still the plain 3 × 21-bit interleave (callers pass
  coordinates relative to `TileBox::origin_brick`).
- **Slot layout:** a tile node's slot of local brick `(x, y, z)` is `x + 8 y + 64 z`; fill codes
  `0xFFFF_FFFF` (Fill0) / `0xFFFF_FFFE` (Fill1) as in note §4.2. A brick outside the grid reads
  as Fill0. The grid keeps only the tile box (cell box rounded out to 64³ tiles), so bricks may
  be stored anywhere in it.
- **`canonicalize`** also collapses tile nodes without bricks whose slots all hold one fill
  into the root entry, so content equality does not depend on how the fills were written.
  `content_hash` hashes the canonical traversal directly, so it is the same before and after.
- **`trilinear` with apron 0** reads the eight samples one by one (any neighbour brick) instead
  of being apron-1 only; `bg_trilinear` does the same. With apron 1 it reads the brick of
  `floor(p)` and returns that slot's fill for empty slots.
- **GPU layout:** meta uniform (48 B: tile origin, samples per axis, tile dims, words per brick,
  fills as f32, apron, brick count), root, tiles, data as `u32` words; f16 two per word (even
  sample low), u8 four per word, bricks padded to whole words (f16 `CORNERS` 365 words).
- **`bg_store`** on packed encodings uses `atomicAnd` + `atomicOr` on `array<atomic<u32>>`
  (integer atomics only; the result is independent of thread order), so neighbouring samples
  may be written by different threads.
- `allocate` submits `cx` twice (before the count readback and after recording the index
  writes), so a following `download` or kernel sees the index.
- **Additions beyond the Interfaces block** (additive): `TileBox` (`covering`, `tile_count`,
  `candidate_count`, `candidate_index`, `candidate_brick`, `origin_brick`, `cell_box`,
  `root_index`, `tile_of_root`), `TILE_SLOTS`, `MAX_ROOT_TILES`, `FILL0_CODE`, `FILL1_CODE`,
  `Fill::{code, of_code}`, `BrickCoord::min_cell`, `GridValue::ENCODING`,
  `GpuEncoding::{samples_per_word, brick_words}`, `BrickGrid::{tile_box, tile_node_count,
  index_bytes, brick_bytes}`, `BrickGrid: PartialEq + Debug`, `Slot: Clone + Copy + Debug +
  PartialEq`, `DenseGrid::{from_fn, len, is_empty}`, `GpuBrickGrid::{tile_node_count, tile_box,
  index_bytes, data_bytes, buffers}`, WGSL `bg_load`, `bg_candidate_brick`, `BG_FILL0/1`;
  crate-private `Primitives::scan_flags` (scan of `x != 0`, used for the brick mask).
- `DenseGrid<f32>::trilinear` clamps to the grid.

**Leftovers:**
- `allocate` takes one fill per tile for unmarked slots (the Interfaces signature); a producer
  that needs inside/outside per brick slot (e.g. a sphere's interior bricks inside a band tile)
  must mark those slots or fix them afterwards. A per-candidate fill mask would be an additive
  overload if IMP-02 wants it.
- With wgpu's automatic layouts a kernel that does not read a binding drops it; user kernels
  must call `bg_sample`/`bg_trilinear`/`bg_load` and `bg_slot` (documented on
  `brick_grid_wgsl`).
- `testprob::q1_poisson` / `simp_field` still take/return `Vec<f32>` (CMP-03 deviation);
  switching them to `DenseGrid<f32>` would change existing tests, so it is left to CMP-05.
- Gates: `cargo fmt --all --check`, `cargo clippy -p amg-compute --all-targets -- -D warnings`
  (also `--lib --tests --no-default-features`), `cargo nextest run -p amg-compute` 124 passed,
  2 skipped (the existing `#[ignore]` cases); the grid tests also pass on WARP and Vulkan.
  Workspace clippy left to the coordinator.

### 2026-12-03 - CMP-04 shift-invert Lanczos (lane F implementation)
- **Landed** (`crates/amg-compute`, no new dependency): `eigen` (`lanczos`, `EigenMode`, `Which`,
  `LanczosOpts`, `EigenResult`, `ShiftInvert`, `CholeskyShift`, `LdltShift`, `ShiftFactory`) and
  `iter::LinearOperator` with `impl LinearOperator for SymCsr` (the CMP-08 definition, created
  here because `lanczos` takes it; CMP-08 adds the rest of `iter`). Tests: `tests/eigen.rs` (17)
  and unit tests in `eigen::{dense, krylov, band}` and `iter` (7). Bench: `benches/eigen.rs`.
- **Algorithm** (note §6): block Krylov–Schur form of thick-restart Lanczos (Wu–Simon; Stewart):
  `P`-orthonormal basis (P = M in vibration, K in buckling), projection `T` and coupling `E` with
  `C·V = V·T + Q·E`; residual estimates `‖E·y‖`; restarts keep `count + (m − count)/2` Ritz
  vectors. Full re-orthogonalisation against locked vectors and the basis by classical
  Gram–Schmidt twice (DGKS third pass when needed), then modified Gram–Schmidt inside a block in
  the `P` inner product. A numerically rank-deficient new block is refilled with random vectors.
  Vibration starts from `C·random` (range of C; purges infinite eigenvalues of a singular M).
  Buckling uses `(K − σK_G)⁻¹K` (σ ≠ 0, θ = λ/(λ − σ)) or `K⁻¹K_G` (σ = 0, θ = 1/λ), both
  K-self-adjoint. Values are Rayleigh quotients; `residuals` are in the original pencil.
  Tall-skinny kernels reduce over fixed 4096-row chunks summed in order, so results are
  bit-identical for any thread count (unit test) and over runs (test).
- **Block size (deviation from a block default):** `LanczosOpts::block` (default 1) was added.
  Measured solves for 8–10 modes: `q1_elasticity(20)` free/clamped and `(30)` clamped: block 1
  36, block 2 54–58, block 3 72–87, block 4 76–96, block 6 102–228 (subspace 30–60); random
  interior pencils block 1 35–39 vs block 6 96–168. Blocked solves gave no per-column gain at
  499 k DOF on this machine (`solve_many(1/2/4/6)` 0.87 / 2.35 / 2.43 / 4.00 s; CMP-10 had
  1.94 s for 6 under other load), so single-vector steps are the default.
- **Multiplicities:** single-vector Lanczos missed one copy of a double eigenvalue (5.728) of the
  free-free cube. `Which::Nearest` therefore ends with a probe: the converged pairs are locked
  and a fresh random run converges the nearest remaining eigenvalue, first to 1e-2 (a probe Ritz
  value nearer σ than the farthest pair proves a miss: Ritz values interlace), then, only if it
  is nearer (or within 2 % of the boundary), to `tol` from the probe vector; it replaces the
  farthest pair and the probe repeats. Cost: +7 to +13 solves per 8-mode run (+20 with a 1e-4
  look). `Which::Band` relies on its Sturm counts instead.
- **Band search:** spectrum slicing. Sturm counts κ(τ) from `inertia()` (vibration: negative
  pivots; buckling: ±negative pivots by the sign of τ, since they count eigenvalues between 0
  and τ). The lowest interval with fewer values found than κ says gets a run from an end that is
  already factored (above its lower end or below its upper end), deflated against all values
  found; an incomplete interval is split at a new shift halfway between the last value found and
  the next Ritz value. Only one factorisation made by `reshift` is alive at a time (500 k DOF
  factors are ~8 GiB). A shift that hits an eigenvalue (zero pivot) is nudged by 1e-10 of the
  band scale. With more than `max` values the lowest `max` are returned once the intervals below
  them are verified (`truncated`, `band_count`). Without `reshift` or inertia it falls back to
  nearest-σ runs with growing count (`sturm_checked` false).
- **`tol`** applies to the shift-inverted operator (ARPACK's test). The original-pencil residual
  is larger by up to ≈ λmax/λ for stiff models (499 k DOF: up to 1.5e-8 at tol 1e-10); the
  eigenvalues are unaffected (tol 1e-6 changes them by 3.6e-11 relative).
- **Done-when results:**
  1. Met. 50 random sparse SPD pencils, n 60–3000 (5 at n = 3000), half with σ below the
     spectrum (`CholeskyShift`), half inside it (`LdltShift`): the 10 values nearest σ match the
     dense reduction (faer Cholesky of M, `L⁻¹KL⁻ᵀ`, self-adjoint eigenvalues) within 1e-10
     relative; ‖ΦᵀMΦ − I‖∞ ≤ 1.7e-14; residuals ≤ 2.2e-10; 46–118 solves.
  2. Met. `q1_elasticity(20, Free)` (24 000 DOF), σ = −0.05·λ₇: exactly 6 values with
     |λ| ≤ 6e-14 (≤ 2e-14·λ₇), then 3.1550539790 (×2) and 5.7284790863 (×2) within 2.3e-12 of
     dense. The dense reference block-diagonalises the cube by its three mirror planes (8 parity
     sectors of 3 000 DOF, mirror symmetry of K and M asserted), each solved densely. 84 solves
     (including a probe that found the second 5.728).
  3. Met. 20 random pencils, bands of 1–30 values at the bottom and inside the spectrum:
     every value found within 1e-10 of dense, `sturm_checked`, `band_count` exact. A band of 60
     values with `max` 12 returns the 12 lowest with `truncated`. A doubled pencil (every
     eigenvalue twice) returns all 32 values of a 16-value band. Buckling bands on random pencils
     also match.
  4. Met. Pencils `K = Pᵀdiag(k)P`, `K_G = Pᵀdiag(g)P` (sparse unit lower-triangular P, g of both
     signs and some zeros, so the eigenvalues k/g are known), n = 400 / 1 500 / 3 000, σ = 0
     (Cholesky) and σ inside the positive spectrum (LBLᵀ): the 8 nearest within 1e-9 relative,
     ‖ΦᵀKΦ − I‖∞ ≤ 1e-10. Random buckling pencils match dense (nearest and band).
  5. Narrowed (coordinator 2026-12-03, owner precedent CMP-03 2026-11-11; owner to confirm the
     budget). Release bench, 16 rayon threads, ND ordering, σ = 0, default options. Recorded at
     499 125 DOF (`AMG_BENCH_NODES=55`; taken while a full gate and another worker were running,
     CPU load 12–28 %): analyse 1.91 s + factor 37.42 s + Lanczos 45.27 s (49 solves:
     36 main + 13 probe; 0.92 s per solve with orthogonalisation; one solve 0.87 s) =
     **84.6 s**; factor 8.62e8 non-zeros, 7.68 GiB. An earlier run under heavier load: factor
     79.4 s, total 127.4 s. Same factorisation: tol 1e-8 / 1e-6 → 47 / 45 solves (43.1 / 41.2 s),
     block 2 / 4 → 70 / 106 solves (64.7 / 95.6 s). The factorisation alone (31–40 s here) nearly
     uses the 40 s bar, so it is out of reach for this size with the direct path. Guard sizes:
     `q1_elasticity(40)` 192 000 DOF 22.1 s, `q1_elasticity(45)` 273 375 DOF **31.1 s** (analyse
     0.95 + factor 10.57 + Lanczos 19.53 s, 49 solves; CPU load 15 %). The same guard while
     another worker's gate ran (load 33–57 %): 40.6 s and 39.7 s (factor 17–18 s), and 87.4 s at
     72 % load, so the bar is for an idle machine. The bench now defaults to the 273 k guard (bar
     asserted with `AMG_STRICT_TIMING=1`); larger modal problems go to GPU LOBPCG (CMP-09) / the
     FEM-08 iterative route.
  6. Met. Cancellation is checked before and after every blocked solve call and inside
     factorisations. Test (`q1_elasticity(24)`, cancel as the 3rd solve starts): returns
     `Cancelled` after that solve; a cancel arriving during a band re-shift factorisation returns
     4 ms after it ends. Bench at 499 k DOF, cancel as the 5th solve starts (worst case, a whole
     solve still runs): **0.85 s**; 273 k DOF: 0.36 s. A blocked solve call is halved for later
     calls once one call takes over 0.9 s (only matters for `block > 1`).
- **Busy feedback:** `lanczos` reports progress (`converged of count`) and a message through its
  `JobCtx`; no UI here (FEM-07 runs it in a job).
- **Gates:** `cargo fmt -p amg-compute --check`, `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings`, `cargo clippy --workspace --all-targets -- -D warnings` (with
  `AMG_VCPKG_INSTALLED`), `cargo nextest run -p amg-compute` (148 passed, 2 skipped: the existing
  `#[ignore]` cases; GPU tests on WARP) pass. No GPU code touched.
- **Leftovers:** CMP-09 (LOBPCG) should compare against `lanczos` (its Done-when 1). FEM-07:
  use `FactorOpts::for_mesh` and `CholeskyShift` at σ < 0 for free-free models; S13 constraint
  handling plugs in through `ShiftInvert`. A blocked-solve speed-up needs faer changes (CMP-03
  leftover). Possible follow-ups: an option to skip the multiplicity probe (saves ~25 % of the
  solves on models without symmetry).

### 2026-12-04 - CMP-08 iterative core (lane F implementation)
- **Landed** (`crates/amg-compute`, no new dependency): `iter` (`CpuPreconditioner`,
  `IdentityPreconditioner`, `CpuJacobi`, `CpuBlockJacobi3`, `PcgOpts`, `SolveStats`, `pcg_cpu`,
  `refine`; with `gpu`: `GpuOperator<R>`, `GpuPreconditioner<R>`, `GpuCsr<R>`, `Jacobi<R>`,
  `BlockJacobi3<R>`, `Chebyshev<R>`, `pcg_gpu<R>`, `GpuSystem`, `solve_gpu`), crate-private
  `iter::backend::VectorBackend` shared by both PCG drivers. Tests: `tests/iterative.rs` (25, of
  which 5 `#[ignore]` large cases) and unit tests in `iter`, `iter::{backend, cpu, refine}`,
  `iter::gpu::{csr, precond}`, `sparse::csr`. Bench: `benches/iterative.rs`.
- **PCG design:** one loop (`run_pcg`) over a backend with vector ops (`sub`, `axpy`, `xpby`,
  `copy`), fused dot products and a scalar step (Init / Alpha / Beta). On the GPU the scalars
  never leave the device: a one-workgroup kernel reduces the dot partials and applies the step
  (α, β, ‖r‖², status 0 running / 1 converged / 2 breakdown, residual history). After
  convergence it sets α = β = 0, so iterations already queued leave x unchanged and the result
  and count are those of the first converged iteration (as on the CPU). The host copies the
  16-byte state to a staging buffer every `check_every` iterations and maps it asynchronously
  while the next batch runs (one batch in flight), polling in 5 ms slices with a cancel check.
  Dot products: fixed tree (first pass: ≤ 1024 groups over contiguous 256-aligned chunks), so
  results are bit-identical over runs. FXC rejects a barrier inside a loop over pairs whose body
  has a thread-varying loop (X3663), so the fused 1-, 2- and 3-pair kernels are generated unrolled.
- **`GpuCsr`:** full storage (each row: lower entries from the cached `SymCsr::lower` index, then
  the upper ones), u32 indices, `R` values. SpMV with `lanes` threads per row (power of two ≥
  mean row length / 4, capped at 32; a pipeline override constant) and a shared-memory tree per
  row. On `q1_elasticity(70)` (81 M entries, 652 MB f32) SpMV is 1.67 ms (≈ 390 GB/s, near the
  card's 448 GB/s), so PCG is bandwidth-bound.
- **Preconditioners:** `Jacobi`; `BlockJacobi3` (3×3 node blocks from the CSR, inverted on the
  GPU; a block whose determinant is below eps·scale³ (1e-6 for f32, 1e-12 for f64) falls back to
  its inverse diagonal); `Chebyshev` (Saad Alg. 12.1 three-term recurrence in D⁻¹A on
  [λ/ratio, 1.1λ], λ from `estimate_steps` Lanczos steps on D^{-1/2}AD^{-1/2} with GPU vectors,
  tridiagonal eigenvalue with faer). Setup submits its work (other contexts can use the result).
- **`refine` / `solve_gpu`:** the residual is scaled to unit norm before the inner solve (f32
  range); inner tolerance `max(inner_rel_tol, ½·rel_tol·‖b‖/‖r‖)`. The F64 path passes
  `inner_rel_tol = 0`, so its inner solve goes straight to the outer target and one outer step
  suffices (deviation from the Interfaces text "inner_rel_tol on F32 only": stated there now).
  A step that does not decrease the residual returns `NotConverged`.
- **Results (Done-when; RTX 5060 Ti, driver 32.0.16.1714 DX12 / 617.14 Vulkan; WARP = Microsoft
  Basic Render Driver; tests in debug-optimised builds, large cases and bench in release):**
  1. Met. `q1_poisson(65)` Jacobi: CPU 68, GPU 68 iterations on DX12 F32, WARP F32 and Vulkan
     F64. `q1_elasticity(40)` `BlockJacobi3`: CPU 267; GPU 268 (DX12 and WARP F32, +0.37 %),
     267 (Vulkan F64). GPU recursive residuals 7.3e-6 / 9.2e-6 (≤ 1e-5). The f64 true residual
     of an f32 solution is 5e-5 (Poisson) and 2.2e-3 (elasticity): the rounding of A and b to
     f32 times κ, which refinement removes (item 2); the test reports it on F32 and asserts it
     (≤ 1e-5) on F64.
  2. Met (amended, see below). `q1_elasticity(55)`, 499 125 DOF, vs Cholesky: DX12 F32 3 outer /
     1048 inner, residual 4.96e-9, energy error 2.44e-10; Vulkan `ForceF32` the same numbers;
     Vulkan F64 1 outer / 487 inner, 4.65e-9, 1.64e-10. `q1_elasticity(70)`, 1 029 000 DOF, vs
     `pcg_cpu` to 1e-12 (842 iterations, 50 s, 2.5e-11): DX12 F32 3 / 1319, 4.87e-9, 2.25e-10;
     Vulkan `ForceF32` the same; Vulkan F64 1 / 625, 4.71e-9, 1.44e-10. Small case in the
     normal run (`q1_elasticity(20)`): F32 3 outer, energy error 1.07e-9; F64 1 outer, 2.6e-10.
  3. Met. 553.9 it/s on DX12 F32 (bar 250), GPU idle 1.35 % (bar 10 %; union of dispatch
     timestamp intervals over first start .. last end of a 500-iteration run, 4505 dispatches).
     Vulkan numbers next to open question 8.
  4. Met. Three runs each of `pcg_gpu` and `solve_gpu` (fresh context, matrix and
     preconditioner each run) give bit-identical x and counts: DX12 F32 133 / (3, 223), Vulkan
     F64 111 / (1, 132), WARP F32 134 / (3, 234).
  5. Met. `q1_elasticity(10)` (3 000 DOF): λmax(D⁻¹A) 3.084843 vs dense 3.088338 (0.11 %), F32
     and F64. As preconditioner (degree 4) 18 PCG iterations vs Jacobi 61; `smooth` reduces the
     residual.
  6. Met. Cancel during `q1_elasticity(40)` iterations: `Cancelled` after 1.2–2.5 ms (DX12,
     Vulkan), 11 ms (WARP). Device destroyed before a solve: error after 0.3 ms; at the 20th
     preconditioner application: error after 50–430 ms. DX12 reports `DeviceLost`; Vulkan and
     WARP may first fail the state readback (`GpuError::Map`). `pcg_gpu` runs under a validation
     error scope, and its uniform buffers are written through the queue rather than mapped at
     creation (mapping a buffer of a destroyed device panics inside wgpu on Vulkan).
  7. Met. `Auto` → F32 on DX12 (2 outer, 7.4e-9) and WARP (2 outer, 7.3e-9), F64 on the f64
     gate (1 outer, 3.1e-9); `GpuCsr::<f64>::upload` on WARP / DX12 returns `Unsupported`.
- **Done-when 2 amendment (coordinator, 2026-12-04):** the Cholesky reference at
  `q1_elasticity(70)` needs 20.6 GiB for the ND factor (40.4 GiB with AMD; `FactorEstimate`),
  and about 15 GB was free on the 32 GB machine while other workers ran. So the Cholesky
  comparison is at `q1_elasticity(55)` on both paths (plus `ForceF32` on Vulkan), and at 70 the
  residual bound plus energy-norm agreement with a `pcg_cpu` f64 reference solved to 1e-12
  (residual 2.5e-11, four orders below the 1e-8 solutions it is compared with). The
  `#[ignore]` test `gpu_cholesky_1m` (`AMG_TEST_CHOLESKY_1M=1`) does the 70 Cholesky comparison
  on a machine with ≥ 24 GB free; not run here. The 250 it/s bench stays at 70.
- **Deviations / limits:** `update_values` checks the pattern by n and stored-entry count only
  (full pattern comparison would cost a pattern pass per Newton step). A preconditioner instance
  holds work buffers: one application at a time (`Chebyshev`; documented). `GpuCsr` needs
  n·lanes and the full entry count to fit u32 (`Shape` otherwise; ≈ 2 G entries).
- **Busy feedback:** `pcg_cpu`, `pcg_gpu`, `refine` and `solve_gpu` report progress and
  messages through their `JobCtx` and check cancel; `Chebyshev::new` checks cancel per Lanczos
  step (10 steps, milliseconds). Measured over 100 ms at 1 M DOF
  without a `JobCtx` (Interfaces take none): `GpuCsr::upload` 0.5–1.7 s and `BlockJacobi3::new`
  0.3–0.6 s; callers (FEM-08) run them inside the solve job.
- **Gates:** `cargo fmt -p amg-compute --check`, `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings` (also `--no-default-features`), `cargo clippy --workspace
  --all-targets -- -D warnings`, `cargo nextest run -p amg-compute` on DX12, WARP and the f64 gate
  (186 passed, 7 skipped: the `#[ignore]` cases) pass.
- **Leftovers:** CMP-05 (`Gmg` implements `GpuPreconditioner<R>`, uses `Chebyshev::smooth`);
  CMP-09 builds on `GpuOperator<R>`; FEM-08 builds `GpuSystem` per `PrecisionPolicy`. Run
  `gpu_cholesky_1m` once on an idle machine. Open question 8: CSR numbers recorded; the F64 path
  is faster end to end here.

### 2026-12-04 - CMP-05 geometric multigrid (lane F implementation)
- **Landed** (`crates/amg-compute`, no new dependency): `mg` (`coarse_nodes`, `q1_poisson_csr`;
  with `gpu`: `GridLevelOperator<R>`, `GmgOpts`, `Gmg<R>`, `Q1Poisson<R>`), WGSL in
  `mg::wgsl`. Tests: `tests/multigrid.rs` (21: 10 per-precision pairs + `gpu_errors`) and unit
  tests in `mg::assemble`. Bench: `benches/multigrid.rs`. Additions to CMP-08 / CMP-07 code are
  under Interface changes.
- **Operator:** `Q1Poisson` is matrix-free: one thread per node loads its 8 cell coefficients
  and the 20 face/body-diagonal neighbours (the Q1 Laplacian element matrix `h·K̂` has
  `K̂_aa = 1/3`, 0 for edge neighbours and `−1/12` for face and body diagonals, so the stencil
  has 21 points; checked entry by entry against `testprob::q1_poisson`). Fixed nodes are
  decoupled rows (`(Ax)_i = a_ii x_i`, free rows read fixed neighbours as 0), the testprob
  convention. The diagonal is recomputed from the coefficients in each kernel, so the fine
  level has no derived data to refresh.
- **Hierarchy:** coarse nodes `⌈(n − 1)/2⌉ + 1` per axis (`coarse_nodes`): an odd cell count is
  padded by one void cell per level, which is padding to `2^k·m + 1` without a padded copy of
  the fine level. Coarse cell = mean of its 8 children, missing (padding) children as 0 (Wu,
  Dick, Westermann 2016); coarse node `c` is fixed when fine node `min(2c, n − 1)` is (so a
  Dirichlet face on the last node of an odd axis survives padding). Coarsening stops at
  `max_coarse_dofs` or when an axis has < 3 nodes.
- **V-cycle:** Chebyshev–Jacobi smoother per level (first pre-sweep from 0 = the smoother as a
  preconditioner, saving one apply), residual + restriction fused in one kernel,
  `R = (I − F_c) Pᵀ (I − F_f)`, `P` trilinear with the same masks, so the cycle is symmetric
  (tested: `r₂·M r₁ = r₁·M r₂` to 1e-4 (f32) / 1e-11 (f64), positive, 0 at fixed nodes). The
  coarsest level: `assemble` (readback, f64 CPU assembly), CMP-03 Cholesky with CMP-10 nested
  dissection; per cycle the coarse right-hand side is copied to a persistent `MAP_READ` buffer,
  read, solved on the CPU and written back. `cx.submit()` after each level's work lets the GPU
  start while the next level is recorded.
- **Deviation: `max_coarse_dofs` default 1 000 instead of 50 000.** The coarse solve runs once
  per cycle with the GPU idle, so its size is on the critical path. DX12 F32 bench, 257³:
  coarse 33³ (35 937 DOF) 10 iterations, solve 0.54 s, `Gmg::build` 1.24 s; 17³ 11 / 0.39 s /
  0.56 s; 9³ 11 / 0.37 s / 0.37 s. Contrast 1e6: 33³ 12 / 0.58 s / 0.84 s vs 9³ 12 / 0.39 s /
  0.33 s. 129³: 33³ 10 / 0.24 s / 1.01 s vs 9³ 10 / 0.048 s / 0.077 s. Design note §7.2 still
  says "≤ 50 k DOF" (not edited here; lane F to update). GEN-03 (3 DOF per node) should measure
  its own value; the option is per build.
- **Deviation: `GridLevelOperator::update`** (new trait method) and `Gmg::build -> Self` (the
  Interfaces block said `-> Gmg`, i.e. `Gmg<f32>`). `update` is how `Gmg::update` re-coarsens
  without allocating: a coarsened level keeps an `Arc` of the finer level's coefficients.
- **Chebyshev λmax estimate** reworked (CMP-08 code): its buffers (`D^{-1/2}`, three Lanczos
  vectors, a scratch vector, dot partials) live in a workspace, and its dots are a fixed-tree
  two-pass kernel (`dot_partials(1)` of the PCG backend + a plain final pass) instead of
  `Primitives::dot`, which allocates per call. Same algorithm and start vector; the reduction
  order differs, so λmax may differ from CMP-08's in the last bits (all CMP-08 tests pass
  unchanged). `Chebyshev::update` re-estimates in place; `Gmg` keeps the workspaces (five more
  vectors per level), `Chebyshev::new` drops them as before.
- **Results (Done-when; RTX 5060 Ti, driver 32.0.16.1714 DX12 / 617.14 Vulkan; WARP = Microsoft
  Basic Render Driver; tests in debug-optimised builds, bench in release; default `GmgOpts`,
  `pcg_gpu` to 1e-6 with `check_every` 1):**
  1. Met. Contrast 1e3, `x = 0` fixed, unit load: 129³ **10** iterations, 257³ **11** (ratio
     1.10, bar 1.2; ≤ 25) on DX12 F32, Vulkan `ForceF32` and Vulkan F64 alike (6 levels at
     257³: 257, 129, 65, 33, 17, 9). With the 50 000 coarse limit: 10 and 10.
  2. Met. 257³ (16 974 593 DOF) solve on DX12 F32: best of 3 **0.366 s** (another run, machine
     shared: 0.491 s; `AMG_STRICT_TIMING=1` passed), GPU busy 337 ms, bar 2 s; setup
     (`Gmg::build`) 0.37–0.65 s, coefficient upload 0.13–0.26 s. F64 on Vulkan 1.131 s (no
     bar). Table next to open question 8.
  3. Recorded. Contrast 1e6: 129³ 10, 257³ 12 iterations on all three paths.
  4. Met. 100³ (99 cells: 100 → 51 → 26 → 14 → 8 nodes) 10 iterations vs 97³ (96 = 2⁵·3
     cells, no padding) 10 and 101³ 10, on both paths; non-cubic [100, 61, 46] (contrast 1e3
     checkerboard) 10. Small case on every adapter incl. WARP: 33³ vs 35³ 9 / 9.
  5. Met. 65³, three-plus levels: after `set_coefficients` + `Gmg::update`,
     `gpu::buffers_created_on_this_thread` is unchanged (0 created); the next solve takes 6
     iterations, the same as a fresh `Q1Poisson::new` + `Gmg::build` on the new field, with a
     bit-identical solution (DX12 F32, Vulkan F32 and F64; 33³ on WARP). Transient readback
     staging buffers inside `amg_jobs` (Lanczos scalars, coarse assembly) are not counted.
  6. Met. 33³, contrast 1e3, three levels (`max_coarse_dofs` 1 000): `solve_gpu` with
     `cpu_a = q1_poisson_csr` to 1e-9 differs from the Cholesky (ND) solution by 4.7e-13 (DX12
     F32, 3 outer / 14 inner), 3.8e-13 (WARP F32), 5.6e-13 (Vulkan F64, 1 outer / 13 inner),
     and the same from `pcg_cpu` (Jacobi, 1e-12, 222 iterations; references agree to 1e-8);
     bar 1e-5. Plain MGPCG: 9 iterations on every path.
- **Other tests:** `Q1Poisson::apply`/`diagonal` vs `q1_poisson_csr` (odd dims, scattered fixed
  nodes), a coarse level vs the CPU-averaged assembly (odd axis padded), V-cycle symmetry and
  positivity with 4 levels, bit-identical reruns, `Chebyshev::update` bit-identical to `new`
  and allocation-free, errors (`Shape`, `Config`, `Unsupported` for f64 on DX12/WARP), a
  single-level hierarchy (direct solve, ≤ 2 iterations).
- **Busy feedback:** `Gmg::build` and `Gmg::update` report progress through their `JobCtx`
  (coarsening, per-level smoother, coarse factorisation) and check cancel; at 257³ they take
  0.34–0.65 s (measured above), `Q1Poisson::new` 0.07–0.26 s (upload; no `JobCtx` in its
  Interfaces signature, callers run it in their solve job, as `GpuCsr::upload`). The solve is
  `pcg_gpu`, which reports progress and cancels.
- **Gates:** `cargo fmt -p amg-compute --check`, `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings` (also `--lib --tests --no-default-features`), `cargo clippy
  --workspace --all-targets -- -D warnings`, `cargo nextest run -p amg-compute` on DX12 (210
  passed, 7 skipped: the existing `#[ignore]` cases) and on the f64 gate
  (`AMG_WGPU_BACKEND=vulkan AMG_REQUIRE_F64=1`, 210 passed, 7 skipped); `tests/multigrid.rs` and
  `tests/iterative.rs` on WARP (41 passed; 129³+ grids skip on software adapters).
- **Leftovers:** design note §7.2 coarse size (above). The per-cycle coarse wait means
  `check_every` should be 1 with `Gmg` (documented); a GPU coarse solve (dense inverse of a
  ≤ 1 000-DOF level) would remove the wait if GEN-03 needs it. Open question 8: MGPCG numbers
  recorded; GEN-03 to add the H8 pair.

### 2026-12-07 - CMP-11 smoothed-aggregation AMG (lane F implementation)
- **Landed** (`crates/amg-compute`, no new dependency): `mg::{AmgHierarchy, AmgOpts, NearNullSpace,
  CpuAmg}` and, with `gpu`, `mg::Amg<R>` (`src/mg/amg/`: block matrices, aggregation, setup, CPU
  cycle, GPU cycle; kernels in `mg::wgsl`); `testprob::{unstructured_elasticity, tet4_bracket}`.
  Tests: `tests/amg.rs` (11, plus 4 `#[ignore]` large cases) and unit tests in `mg::amg`,
  `testprob`. Bench: `benches/amg.rs`.
- **Interface:** the spec had no signatures for this WP; the block above is new. Setup and cycle
  are two types: `AmgHierarchy` (CPU, f64, no GPU needed, one for both precision paths) and
  `Amg<R>`, which uploads it and shares the fine operator with the solve.
- **Setup:** the matrix in full node blocks; strength by block Frobenius norms; greedy aggregation
  along an advancing front (the candidate touching the most aggregated nodes is the next root),
  so the packing does not depend on the node numbering (26–28 nodes per aggregate on
  the randomly numbered hexahedra, where a 3×3×3 block is 27); the near-null space orthonormalised per aggregate, linearly
  dependent columns (e.g. rotations on two nodes) dropped and their coarse DOFs decoupled; one
  damped-Jacobi smoothing with weak couplings lumped on the diagonal; Galerkin products computed
  for the upper blocks and mirrored, so every level is exactly symmetric. Decoupled (fixed) rows
  are cleared from the near-null space and never receive a coarse correction.
- **Cycle:** CMP-08 `Chebyshev` on every level (the options of `GmgOpts`), coarse matrices as
  `GpuCsr`, the prolongator in blocks with one column index per block; the restriction reads the
  same values through an index by coarse node, so they are on the device once. The coarsest level
  goes through the readback and Cholesky solve of `Gmg` (now shared, `mg::coarse`).
- **Results (Done-when; RTX 5060 Ti, DX12 and Vulkan driver 617.14, Ryzen 7 5700X3D shared with
  another worker; `pcg_gpu` to 1e-6; nodes moved by up to 0.2 h per axis, random numbering):**
  1. Met. Against `Gmg` (default `GmgOpts`) on the undistorted grid of the same size: 33³ nodes
     **10** against 8 iterations, 65³ (823 875 DOF) **13** against 9 (1.25× and 1.44×, bar 2×), the
     same on DX12 F32, Vulkan F32 and Vulkan F64. WARP runs 17³. `Gmg` has no elasticity operator
     in this crate (S14's H8 is above it), so the comparison uses a test operator:
     `q1_elasticity` assembled on every grid, i.e. re-discretised levels.
  2. Met. `AmgHierarchy::build` at 1 029 000 DOF: best of 3 **3.05 s** and 3.41 s in two bench runs
     (worst single setup 3.69 s), bar 5 s; `AMG_STRICT_TIMING=1` passed. It holds about 380 MB.
     Then on the GPU (not CPU setup, no bar): `GpuCsr::upload` 0.9–2.2 s, which any solve needs,
     and `Amg::new` 0.76–1.2 s.
  3. Met. 35³ nodes (128 625 DOF) **10**, 70³ (1 029 000 DOF) **12** iterations (1.2×, bar 1.5×) on
     all three. With nodes moved by up to 0.3 h: 11 and 13 (DX12 F32).
- **Against `BlockJacobi3`** (best of 3 solves to 1e-6; setup = CPU setup + `Amg::new`):

  | Problem, path | AMG setup | AMG solve | `BlockJacobi3` solve |
  |---|---|---|---|
  | Cube, 1 029 k DOF, F32 DX12 | 3.05 + 0.86 s | 12 it, 0.27 s | 917 it, 1.62 s |
  | Cube, 1 029 k DOF, F64 Vulkan | 3.41 + 1.17 s | 12 it, 0.46 s | 917 it, 2.53 s |
  | TET4 bracket, 632 k DOF, F32 DX12 | 1.38 + 0.66 s | 25 it, 0.26 s | 9 584 it, 6.41 s |
  | TET4 bracket, 632 k DOF, F64 Vulkan | 1.41 + 0.56 s | 23 it, 0.36 s | 4 334 it, 4.26 s |

  On the solid cube, the best case for block Jacobi, one solve including the setup is slower with
  AMG; it pays off from the third right-hand side. On the thin-walled tetrahedral part it is
  2.8× (F32) and 1.8× (F64) faster including the setup. No default of `amg-fem` or `amg-topopt` was changed;
  the follow-up is the new **CMP-12**. These are TET4 systems; TET10 was not measured (S13 has
  no assembly yet).
- **Options measured:** `strength` 0.02 against 0: 25 and 38 iterations on the 632 k DOF bracket, 12
  and 14 on the 1 M DOF cube (CPU cycle). `max_coarse_dofs` 5 000 (coarsest level 2 490 DOF) against 1 000
  (72 DOF): 11 and 12 iterations, 0.26 and 0.27 s, so the `Gmg` default stays.
- **Other tests:** GPU cycle against `CpuAmg` (1e-3 f32, 1e-9 f64), symmetry and positivity,
  `solve_gpu` to 1e-8 against Cholesky on the bracket with a bit-identical rerun, coarse levels
  reproduce the rigid-body modes, setup bit-identical for 1 and 5 threads, rotated node frames
  through `Vectors`, per-axis supports with separate and degenerate parts, scalar Poisson,
  diagonal and small matrices, errors, cancel.
- **Limits:** every node has the same number of DOFs, so S13's reduced systems (constrained
  components dropped) keep those DOFs as decoupled rows, or the caller renumbers. A changed matrix
  needs a new `build` (CMP-12). A free body has a singular coarsest level (`NotPositiveDefinite`).
- **Busy feedback:** `AmgHierarchy::build` (3 s at 1 M DOF) and `Amg::new` (about 1 s) report
  progress per level and check cancel through their `JobCtx`; between two checks the setup runs up to about
  1 s at 1 M DOF (one sparse product). No UI code in this WP; callers run both in their solve job.
- **Gates:** `cargo fmt -p amg-compute --check`; `cargo clippy -p amg-compute --all-targets
  --all-features -- -D warnings` (also `--lib --tests --no-default-features`); `cargo clippy
  --workspace --all-targets -- -D warnings`; `cargo nextest run -p amg-compute` on DX12 and on
  the f64 gate (237 passed, 11 skipped each: the `#[ignore]` cases); `tests/amg.rs` and
  `tests/multigrid.rs` on WARP; the 4 large AMG cases in release on DX12 and Vulkan; `cargo nextest run
  -p amg-topopt` (123 passed: its GPU solver runs on the `Gmg` whose coarse solve moved).

## Interface changes
### 2026-12-07: from CMP-11 (lane F; applied, additive)
- **`amg-compute::iter` (CMP-08 code, same lane):** `ChebyshevOpts` is defined in `iter` instead of
  the GPU-only `iter::gpu` (same public path, now also without feature `gpu`, because `AmgOpts`
  holds it); crate-private `tridiagonal_max` moved with it, new crate-private `uniform01` and
  `cpu_dot`, `Chebyshev::build` is `pub(crate)`. No behaviour change.
- **`amg-compute::mg` (CMP-05 code):** the readback and write-back around `Gmg`'s coarse solve moved to
  `mg::coarse::CoarseExchange`, shared with `Amg`. The same steps in the same order; the CMP-05
  and `amg-topopt` tests pass unchanged. No change to other crates or lanes.
### 2026-12-04: from GEN-03 (lane F; applied, additive)
Reason: S14 GEN-03 Done-when 3 (8 M voxels in ≤ 1.5 GB of device memory). Measured on the 8 M
voxel model (RTX 5060 Ti, DX12, f32): 1.99 GB allocated before, 1.25 GB after.
- **`mg::GmgOpts::keep_estimate_buffers: bool`** (default `true`, the CMP-05 behaviour): with
  `false`, `Gmg::build` and `Gmg::update` free each level's λmax-estimate buffers after use
  (crate-private `Chebyshev::release_workspace`). Every existing `GmgOpts` literal uses `..`.
- **`mg::Gmg::release_bindings(&self)`**: clears the bind groups the smoothers, transfers and
  zero kernels cached (crate-private `Chebyshev::release_bindings`, `BindCache::clear`).
  `pcg_gpu` allocates its vectors per call and the caches held the previous solve's alive.
- **Chebyshev's λmax estimate uses 3 work vectors instead of 5**: the new Lanczos direction
  goes through the caller's two scratch vectors (the smoother's `q` and `d`, as before for
  `D^{-1/2} v` and `A D^{-1/2} v`), so `LanczosWork` holds `D^{-1/2}` and two Lanczos vectors.
  The same operations in the same order: the estimate, and every CMP result, is unchanged
  (all 284 amg-compute + amg-jobs tests pass on DX12; the 97 GPU/multigrid tests on the Vulkan
  f64 gate). One ordering subtlety, handled: the start vector is a queue write into a scratch
  vector the diagonal's kernels just used, so the recorded work is submitted first.
### 2026-12-04: from GEN-14 (lane F; applied, additive)
- **`amg-compute::iter`:** `chebyshev_coefficients(lo, hi, degree) -> Vec<(f64, f64)>` moved
  out of the GPU-only `iter::gpu::precond` (where it was `pub(crate)`) into `iter` as a public,
  CPU-side function, unchanged. The GPU `Chebyshev` imports it from there; S14's CPU voxel
  multigrid (GEN-14) uses the same coefficients so its smoother is the f64 twin of CMP-05's.
  No behaviour change; CMP-08's Chebyshev tests pass unchanged.
### 2026-12-04: from CMP-05 (lane F; applied, additive)
- **`amg-compute` (CMP-08 code, same lane):** `Chebyshev::update` (public); the λmax estimate
  uses a kept workspace and its own fixed-tree dots (see the CMP-05 log), `Chebyshev::new`'s
  `prim` is unused; crate-private `Chebyshev::new_keeping_workspace`, `iter::gpu` is
  `pub(crate)` with `uniform`, `bind`, `BindCache`, `check_len` `pub(crate)` (shared by `mg`),
  `backend::{MAX_DOT_GROUPS, DOT_TILE}` `pub(super)`, WGSL `DOT_FINAL_PLAIN`.
- **`amg-compute` (CMP-07 code):** public `gpu::buffers_created_on_this_thread` (thread-local
  counter of buffers created by the crate: `GpuVec`, uniforms, staging, arena and timestamp
  buffers); crate-private `gpu::count_buffer`. Additions beyond the CMP-05 Interfaces block are
  marked "CMP-05 addition" there. No change to `amg-core`, `amg-jobs` or other lanes.
### 2026-12-04: from CMP-08 (lane F; applied, additive)
- **`amg-compute` (CMP-07 code, same lane):** public `gpu::DispatchSpan { label, start, end }`
  and `ComputeCtx::take_spans()` (GPU start and end per dispatch; `take_timings` now derives from
  them, unchanged output); crate-private `ComputeCtx::{copy_buffer, last_submission}`.
- **`amg-compute` (CMP-01 code):** `Primitives::kernel` is now `pub(crate)` (the iterative
  kernels share the primitives' pipeline cache).
- **`amg-compute` (CMP-03 code):** crate-private `SymCsr::{full_row_ptr, full_cols, full_vals}`
  (full storage for `GpuCsr`). Additions beyond the CMP-08 Interfaces block are marked "CMP-08
  addition" there. No change to other crates or lanes.
### 2026-12-03: from CMP-04 (lane F; applied, additive)
- **`amg-compute` (CMP-08 module, same lane):** `amg_compute::iter` created with only
  `LinearOperator` and `impl LinearOperator for SymCsr`, as in the CMP-08 Interfaces; CMP-08 adds
  the rest of the module. Additions beyond the CMP-04 Interfaces block: `ShiftInvert::solve_many`
  (default method), `LanczosOpts::{block, new}`, `EigenResult::{band_count, truncated, len,
  is_empty}`, `ShiftFactory`, `CholeskyShift::{cholesky, pivots}`, `LdltShift::ldlt`. No change
  to other crates or lanes.
### 2026-11-28: from CMP-02 (lane F; applied, additive)
- **`amg-compute` (CMP-01 code, same lane):** crate-private `Primitives::scan_flags` (the
  existing flag-transform scan path, used by `GpuBrickGrid::allocate`). No change to other lanes.
### 2026-11-10: from CMP-03 (lane F; applied, additive)
- **faer feature unification (S03 `amg-sketch`, S07 `amg-mesh`):** `amg-compute` enables faer's
  `rayon` feature (same `=0.23.2` pin). In any build that contains `amg-compute`, faer's global
  parallelism defaults to the rayon pool, so `amg-mesh`'s hole-fill fairing (`sp_cholesky`, which
  uses the global setting) runs in parallel; it stays deterministic for a fixed thread count.
  `amg-sketch` passes `Par::Seq` explicitly and is unaffected. Owners of S07 to review.
### 2026-11-10: from CMP-01 (lane F; applied, additive)
- **`amg-jobs::gpu` (S00):** `ComputePipelineDesc` gains `pub zero_init_workgroup_memory: bool`
  (`new()` sets `true`, the previous behaviour), part of the pipeline cache key and passed to wgpu's
  `zero_initialize_workgroup_memory`. Reason: FXC compile time of large workgroup arrays (see the
  CMP-01 log). Lane owning S00 to review.
- **`amg-compute` (CMP-07 code, same lane):** `ComputeCtx::gpu_arc()`; `Kernel::without_workgroup_zeroing`
  (crate-private); `GpuVec::zeroed` allocates at least one element.
### 2026-11-09: requests from CMP-07 (lane F; not applied)
- **Lane E (`.config/nextest.toml`):** to show the f64 skips in CI (Done-when 8), add an override
  `filter = 'test(/gpu_f64/)'` with `success-output = "immediate"` to `[profile.ci]`, or store
  success output in the JUnit report.
- **`amg-jobs::gpu` (S00), additive, only if CMP-01 wants it:** a zero-length `Readback` so
  `GpuVec::read` can return an empty result for an empty vector.
- **`amg-jobs::gpu` (S00):** `Readback::start` can panic between `Device::destroy` and the
  lost flag being set (`map_async` validation error). `ComputeCtx` guards its own readback with an
  error scope; a user readback in that window is still exposed. Only explicit `destroy` opens the
  window.

### 2026-11-08: from the S14 refinement (lane F; inputs to the S15 refinement)
See `docs/specs/S14-generative-design.md` Interfaces and `docs/notes/generative-design.md` §5.
- CMP-05: a PCG driver over a caller-supplied matrix-free operator and preconditioner on GPU f32
  buffers (S14 owns the H8 operator and the multigrid V-cycle), with warm start, a relative-residual
  stop and cancellation; kept behind the ADR-004 backend trait.
- CMP-01: typed buffers, dispatch, and deterministic fixed-order reductions (dot, norm, max); no
  float atomics, so topology-optimisation runs are bit-identical.
- CMP-03: Cholesky with separate symbolic and numeric phases (the multigrid coarse level, ≤ 40 k
  DOF, is refactored every design iteration). Same request as S13.
- CMP-02: GEN-02 does not need it (dense per-element arrays only); its done-when can drop GEN-02.
- Coordinator, 2026-11-08: this request was written while S15 was being refined and merged after it. S15's Interfaces already cover the CMP-05 point (`GridLevelOperator`, `Gmg`, `pcg_gpu` on CMP-08), the CMP-01 point (fixed-order reductions, no float atomics) and the CMP-03 point (`SymbolicFactor` + `Cholesky`). The CMP-02 point (drop GEN-02 from its Done-when) is for the CMP-02 implementer to check.
