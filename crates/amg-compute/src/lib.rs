//! GPU kernel helpers, voxel/brick grids, sparse matrices and iterative/direct/eigen solvers.
//!
//! Spec: S15. Lane: F. Design note: `docs/notes/compute-numerics.md`.
//!
//! Today this crate has the GPU layer (CMP-07), the GPU primitives (CMP-01), the grids (CMP-02),
//! the sparse direct solvers (CMP-03), the Lanczos eigen solver (CMP-04) and the iterative
//! solvers (CMP-08) and the structured-grid multigrid (CMP-05):
//! - [`precision`]: which floating-point precision GPU numeric kernels run in on a device.
//! - [`gpu`] (feature `gpu`): typed buffers, kernels, the dispatch context and the WGSL prelude.
//! - [`prim`]: reduce, dot, segmented reduce, scan, compaction, radix sort and `AtomicCounter`
//!   (feature `gpu`), plus their CPU references in `prim::cpu`.
//! - [`grid`]: `DenseGrid`, the sparse `BrickGrid` and (feature `gpu`) its GPU mirror
//!   `GpuBrickGrid` with generated WGSL accessors (CMP-02).
//! - [`sparse`]: `SymCsr`, symbolic analysis, Cholesky and Bunch–Kaufman LDLᵀ on faer.
//! - [`eigen`]: thick-restart shift-invert block Lanczos for vibration and buckling pencils,
//!   with nearest-σ and Sturm-checked band searches (CMP-04).
//! - [`iter`]: operators and preconditioners (CPU f64; GPU f32/f64: `GpuCsr`, Jacobi, block
//!   Jacobi, Chebyshev), `pcg_cpu`, `pcg_gpu`, mixed-precision `refine` and `solve_gpu`, the
//!   one place that picks the precision path (CMP-08).
//! - [`mg`]: geometric multigrid for structured grids (`GridLevelOperator`, the `Gmg` V-cycle
//!   preconditioner for MGPCG, the `Q1Poisson` reference operator) (CMP-05), and
//!   smoothed-aggregation algebraic multigrid for unstructured meshes (`AmgHierarchy`, the
//!   `Amg` V-cycle preconditioner) (CMP-11).
//! - [`testprob`]: structured Q1 Poisson and elasticity problems, unstructured elasticity (moved
//!   and renumbered hexahedra, a TET4 bracket) and a TET10-pattern bracket for tests and benches.
//!
//! Numeric kernels are written once over the WGSL alias `real`, which the prelude binds to f64
//! on a device with `SHADER_F64` and to f32 elsewhere (ADR-004 note of 2026-11-09).

pub mod eigen;
mod error;
pub mod grid;
pub mod iter;
pub mod mg;
pub mod precision;
pub mod prim;
pub mod sparse;
pub mod testprob;

#[cfg(feature = "gpu")]
pub mod gpu;

pub use error::{ComputeError, ComputeResult};
pub use half::f16;

use precision::{Precision, PrecisionPolicy};

/// Seals the scalar traits of this crate: the kernels only exist for these types.
mod sealed {
    pub trait Sealed {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}
    impl Sealed for u32 {}
    impl Sealed for i32 {}
    impl Sealed for u8 {}
    impl Sealed for half::f16 {}
}

/// Where a solver runs.
#[derive(Clone, Debug)]
pub enum SolverDevice {
    /// The CPU, always in f64.
    Cpu,
    /// A wgpu device.
    #[cfg(feature = "gpu")]
    Wgpu(std::sync::Arc<amg_jobs::gpu::Gpu>),
}

impl SolverDevice {
    /// The precision a solver runs in on this device: `Cpu` is always F64, `Wgpu` is
    /// `policy.resolve(gpu)`.
    ///
    /// # Errors
    /// As [`PrecisionPolicy::resolve`].
    #[cfg_attr(
        not(feature = "gpu"),
        allow(unused_variables, reason = "only the GPU arm reads the policy")
    )]
    pub fn precision(&self, policy: PrecisionPolicy) -> ComputeResult<Precision> {
        match self {
            SolverDevice::Cpu => Ok(Precision::F64),
            #[cfg(feature = "gpu")]
            SolverDevice::Wgpu(gpu) => policy.resolve(gpu),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpu_is_always_f64() {
        for policy in [
            PrecisionPolicy::Auto,
            PrecisionPolicy::ForceF32,
            PrecisionPolicy::RequireF64,
        ] {
            assert_eq!(
                SolverDevice::Cpu.precision(policy).unwrap(),
                Precision::F64,
                "{policy:?}"
            );
        }
    }

    #[test]
    fn f16_is_reexported_with_bytemuck_support() {
        let v = [f16::from_f32(1.5)];
        assert_eq!(bytemuck::cast_slice::<f16, u8>(&v).len(), 2);
    }
}
