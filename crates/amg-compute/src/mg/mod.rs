//! Multigrid (S15 Interfaces, `amg_compute::mg`): geometric for structured grids (CMP-05;
//! design note §7.2) and algebraic for everything else (CMP-11; §7.3).
//!
//! - [`GridLevelOperator<R>`]: one level of a vertex-centred grid operator, matrix-free on the
//!   GPU, that can re-discretise itself on the next coarser grid ([`coarse_nodes`]: `n → ⌈(n −
//!   1)/2⌉ + 1` per axis, an odd cell count padded by one void cell, so repeated coarsening
//!   pads to `2^k·m + 1`). S14's H8 elasticity implements it; [`Q1Poisson<R>`] is the reference
//!   and template.
//! - [`Gmg<R>`]: the V-cycle (Chebyshev–Jacobi smoothing, trilinear transfers masked by the
//!   fixed DOFs, coarsest level by CMP-03 Cholesky in f64 on the CPU) as a
//!   [`GpuPreconditioner<R>`](crate::iter::GpuPreconditioner): with `pcg_gpu` it is MGPCG.
//!   [`Gmg::update`] re-coarsens in place after a coefficient change.
//! - [`q1_poisson_csr`]: the assembled f64 matrix of `Q1Poisson` (coarse level, CPU
//!   reference).
//! - [`AmgHierarchy`] and [`Amg<R>`]: smoothed aggregation from an assembled matrix and its
//!   near-null space ([`NearNullSpace`]: rigid-body modes for elasticity), for unstructured
//!   meshes; [`CpuAmg`] is the same cycle on the CPU.
//!
//! Everything numeric is generic over `R: GpuReal` (f32 or f64), so both precision paths run
//! the same code.

mod amg;
mod assemble;
#[cfg(feature = "gpu")]
mod coarse;
#[cfg(feature = "gpu")]
mod gmg;
#[cfg(feature = "gpu")]
mod q1;
#[cfg(feature = "gpu")]
mod wgsl;

#[cfg(feature = "gpu")]
pub use amg::Amg;
pub use amg::{AmgHierarchy, AmgOpts, CpuAmg, NearNullSpace};
pub use assemble::{coarse_nodes, q1_poisson_csr};
#[cfg(feature = "gpu")]
pub use gmg::Gmg;
#[cfg(feature = "gpu")]
pub use q1::Q1Poisson;

#[cfg(feature = "gpu")]
pub use gpu_api::*;

#[cfg(feature = "gpu")]
mod gpu_api {
    use amg_jobs::JobCtx;
    use amg_jobs::gpu::{Gpu, wgpu};

    use crate::ComputeResult;
    use crate::gpu::{ComputeCtx, GpuVec, count_buffer};
    use crate::iter::{ChebyshevOpts, GpuOperator};
    use crate::precision::GpuReal;
    use crate::sparse::SymCsr;

    /// One level of a structured (vertex-centred) grid operator, matrix-free on the GPU. DOF
    /// `c` of node `(i, j, k)` is row `dofs_per_node·(i + nx·(j + ny·k)) + c`.
    ///
    /// Fixed (Dirichlet) DOFs must be decoupled rows: `(A x)_i = a_ii x_i` at a fixed DOF, and
    /// free rows ignore fixed columns. Then the solution is 0 at fixed DOFs for a right-hand
    /// side that is 0 there, which [`Gmg`](super::Gmg)'s transfers rely on.
    pub trait GridLevelOperator<R: GpuReal = f32>: GpuOperator<R> {
        /// Nodes per axis.
        fn nodes(&self) -> [u32; 3];
        /// 1 (scalar) or 3 (elasticity).
        fn dofs_per_node(&self) -> u32;
        /// Fixed (Dirichlet) DOF mask, one u32 per DOF (0/1).
        fn fixed(&self) -> &GpuVec<u32>;
        /// Next coarser level on [`coarse_nodes`](super::coarse_nodes)`(self.nodes())` (nodes
        /// `⌈(n − 1)/2⌉ + 1` per axis; padding cells past an odd axis are void), with spacing
        /// `2h`, re-discretised from coarsened coefficients, same DOFs per node. The coarse level
        /// keeps a reference to this level's coefficients, so [`GridLevelOperator::update`]
        /// can redo the coarsening in place. Records into `cx`.
        ///
        /// # Errors
        /// Implementation-defined.
        fn coarsen(&self, cx: &mut ComputeCtx) -> ComputeResult<Box<dyn GridLevelOperator<R>>>;
        /// Refreshes everything derived from the coefficients after they changed, in place (no
        /// allocation): on a level made by `coarsen`, re-averages the finer level's
        /// coefficients. `Gmg::update` calls it from fine to coarse. CMP-05 addition to the
        /// Interfaces block. Records into `cx`.
        ///
        /// # Errors
        /// Implementation-defined.
        fn update(&self, cx: &mut ComputeCtx) -> ComputeResult<()>;
        /// Assembled f64 matrix of this level, fixed DOFs as decoupled rows (coarsest level
        /// only). May finish `cx` and read back.
        ///
        /// # Errors
        /// Implementation-defined; `Cancelled` through `ctx`.
        fn assemble(&self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<SymCsr>;
    }

    /// Options of [`Gmg::build`](super::Gmg::build).
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct GmgOpts {
        /// Coarsen while a level has more DOFs than this; the last level is factored (CPU,
        /// f64) and solved once per cycle while the GPU waits. Default 1 000 (CMP-05
        /// measurement: on 129³ and 257³ Q1 Poisson a 33³ = 35 937-DOF coarse level made the
        /// setup 3–13× and the solve 1.5–5× slower than 9³ for the same iteration count or
        /// one more; S15 Refinement log).
        pub max_coarse_dofs: u64,
        /// Smoothing sweeps before the coarse correction. Default 2.
        pub pre_smooth: u32,
        /// Smoothing sweeps after the coarse correction; equal to `pre_smooth` for a symmetric
        /// cycle (PCG). Default 2.
        pub post_smooth: u32,
        /// The Chebyshev–Jacobi smoother of every level. Default [`ChebyshevOpts::default`].
        pub smoother: ChebyshevOpts,
        /// Keep each smoother's λmax-estimate buffers (three vectors per level) between
        /// [`Gmg::update`](super::Gmg::update) calls, so an update allocates nothing. With
        /// `false` they exist only while one level is estimated (in `build` and `update`), which
        /// saves three fine-level vectors of device memory at the cost of allocating them per
        /// update. Default `true`. GEN-03 addition (S14: 8 M voxels in ≤ 1.5 GB).
        pub keep_estimate_buffers: bool,
    }

    impl Default for GmgOpts {
        fn default() -> Self {
            GmgOpts {
                max_coarse_dofs: 1_000,
                pre_smooth: 2,
                post_smooth: 2,
                smoother: ChebyshevOpts::default(),
                keep_estimate_buffers: true,
            }
        }
    }

    /// A 32-byte uniform buffer with eight parameter words, written through the queue.
    pub(super) fn uniform8(gpu: &Gpu, label: &str, words: [u32; 8]) -> wgpu::Buffer {
        count_buffer();
        let buffer = gpu.device().create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: 32,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        gpu.queue()
            .write_buffer(&buffer, 0, bytemuck::cast_slice(&words));
        buffer
    }
}
