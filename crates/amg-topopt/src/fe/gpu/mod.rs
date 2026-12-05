//! The GPU backend of [`VoxelFe`](super::VoxelFe) (GEN-03, note §5).
//!
//! The host [`Model`] (shared with the CPU reference) holds levels, constraints, loads and the
//! f64 copy of every solution, so result queries are the reference's code. The device holds,
//! per precision ([`GpuSolver<R>`](solver::GpuSolver), `R` = f32 or f64 chosen at runtime from
//! the device and the [`PrecisionPolicy`], ADR-004 note): the matrix-free H8 operator of every
//! level ([`op::H8Op`], WGSL in [`wgsl`]), one CMP-05 `Gmg` V-cycle per constraint set, the
//! loads and the displacements (warm starts). Solves are CMP-08 `pcg_gpu`.
//!
//! Every device operation runs under a validation error scope and starts with a device poll,
//! so device loss surfaces as [`TopoptError::Gpu`] (never a panic or a hang), and a buffer
//! beyond the device's binding limit as [`TopoptError::OutOfMemory`].

mod op;
mod solver;
mod wgsl;

use std::sync::{Arc, Mutex, PoisonError};

use amg_compute::ComputeError;
use amg_compute::precision::{Precision, PrecisionPolicy};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuError, wgpu};

use self::solver::GpuSolver;
use super::model::Model;
use super::{FeSettings, SolveInfo, VoxelMaterial};
use crate::TopoptError;
use crate::bc::VoxelCase;
use crate::grid::DesignGrid;

/// Maps an amg-compute error of the GPU path.
pub(crate) fn gpu_err(e: ComputeError) -> TopoptError {
    match e {
        ComputeError::Cancelled(_) | ComputeError::Gpu(GpuError::Cancelled(_)) => {
            TopoptError::Cancelled
        }
        ComputeError::NotPositiveDefinite { .. } | ComputeError::Singular { .. } => {
            TopoptError::NoConvergence(
                "the coarse voxel model is singular: the constraints do not stop every \
                 rigid-body motion"
                    .to_owned(),
            )
        }
        ComputeError::TooLarge { bytes, limit, .. } => TopoptError::OutOfMemory {
            need: bytes,
            have: limit,
        },
        ComputeError::NotConverged { .. } => TopoptError::NoConvergence(e.to_string()),
        e => TopoptError::Gpu(e.to_string()),
    }
}

/// Pops `scope` (native wgpu resolves it immediately) and returns its error, if any.
fn pop_scope(scope: wgpu::ErrorScopeGuard) -> Option<wgpu::Error> {
    let mut fut = std::pin::pin!(scope.pop());
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    match fut.as_mut().poll(&mut cx) {
        std::task::Poll::Ready(e) => e,
        std::task::Poll::Pending => None,
    }
}

fn lost(e: GpuError) -> TopoptError {
    TopoptError::Gpu(e.to_string())
}

/// Runs `f` after a device poll (a lost device fails here, before any work is recorded) under
/// validation and out-of-memory error scopes: wgpu reports a destroyed or lost device as
/// validation errors first, and those must not reach the default handler, which panics.
pub(crate) fn guarded<T>(
    gpu: &Gpu,
    f: impl FnOnce() -> Result<T, TopoptError>,
) -> Result<T, TopoptError> {
    gpu.poll().map_err(lost)?;
    let oom = gpu
        .device()
        .push_error_scope(wgpu::ErrorFilter::OutOfMemory);
    let validation = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
    let result = f();
    let invalid = pop_scope(validation);
    let out_of_memory = pop_scope(oom);
    if let Some(e) = out_of_memory {
        return Err(TopoptError::Gpu(format!(
            "the device ran out of memory: {e}"
        )));
    }
    match invalid {
        None => result,
        Some(e) => {
            gpu.poll().map_err(lost)?;
            match result {
                Err(err) => Err(err),
                Ok(_) => Err(TopoptError::Gpu(format!(
                    "the device rejected the work: {e}"
                ))),
            }
        }
    }
}

/// The solver in the precision the device resolved to.
enum Solver {
    F32(GpuSolver<f32>),
    F64(GpuSolver<f64>),
}

/// The GPU voxel model.
pub(crate) struct GpuFe {
    pub model: Model,
    gpu: Arc<Gpu>,
    /// `Mutex` only to keep `VoxelFe: Sync` (`ComputeCtx` is not); every use is `&mut self`.
    solver: Mutex<Solver>,
}

impl GpuFe {
    #[allow(
        clippy::too_many_arguments,
        reason = "VoxelFe::new's arguments plus the device"
    )]
    pub fn new(
        g: &DesignGrid,
        m: VoxelMaterial,
        cases: &[VoxelCase],
        s: &FeSettings,
        penal: f64,
        gpu: Arc<Gpu>,
        policy: PrecisionPolicy,
        ctx: &JobCtx,
    ) -> Result<GpuFe, TopoptError> {
        let precision = policy.resolve(&gpu).map_err(gpu_err)?;
        let model = Model::new(g, m, cases, s, penal, &ctx.sub(0.0, 0.2))?;
        let sub = ctx.sub(0.2, 1.0);
        let solver = guarded(&gpu, || {
            Ok(match precision {
                Precision::F32 => Solver::F32(GpuSolver::new(Arc::clone(&gpu), &model, &sub)?),
                Precision::F64 => Solver::F64(GpuSolver::new(Arc::clone(&gpu), &model, &sub)?),
            })
        })?;
        ctx.progress_msg(1.0, "voxel model ready");
        Ok(GpuFe {
            model,
            gpu,
            solver: Mutex::new(solver),
        })
    }

    /// The precision of the device kernels.
    pub fn precision(&self) -> Precision {
        match &*self.solver.lock().unwrap_or_else(PoisonError::into_inner) {
            Solver::F32(_) => Precision::F32,
            Solver::F64(_) => Precision::F64,
        }
    }

    pub fn set_densities(&mut self, xbar: &[f32], penal: f64) -> Result<(), TopoptError> {
        self.model.set_densities(xbar, penal)?;
        let ctx = JobCtx::detached();
        let gpu = Arc::clone(&self.gpu);
        let solver = self
            .solver
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        let model = &self.model;
        guarded(&gpu, || match solver {
            Solver::F32(s) => s.set_densities(model, &ctx),
            Solver::F64(s) => s.set_densities(model, &ctx),
        })
    }

    pub fn solve(&mut self, c: usize, tol: f64, ctx: &JobCtx) -> Result<SolveInfo, TopoptError> {
        self.model.check_case(c)?;
        Model::check_tol(tol)?;
        let gpu = Arc::clone(&self.gpu);
        let solver = self
            .solver
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        let model = &mut self.model;
        let r = guarded(&gpu, || match solver {
            Solver::F32(s) => s.solve(model, c, tol, ctx),
            Solver::F64(s) => s.solve(model, c, tol, ctx),
        });
        r.map_err(|e| match e {
            TopoptError::NoConvergence(m) => {
                TopoptError::NoConvergence(format!("load case `{}`: {m}", self.model.cases[c].name))
            }
            e => e,
        })
    }

    pub fn solve_adjoint(
        &mut self,
        c: usize,
        rhs: &[f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<Vec<f64>, TopoptError> {
        let b = self.model.adjoint_rhs(c, rhs)?;
        Model::check_tol(tol)?;
        let gpu = Arc::clone(&self.gpu);
        let solver = self
            .solver
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        let model = &mut self.model;
        let x = guarded(&gpu, || match solver {
            Solver::F32(s) => s.solve_adjoint(model, c, &b, tol, ctx),
            Solver::F64(s) => s.solve_adjoint(model, c, &b, tol, ctx),
        })?;
        Ok(self.model.projected(self.model.cases[c].group, &x))
    }

    /// Rows of the coarse factorisation of case `c`'s hierarchy (`Gmg` ends on the host
    /// model's last level, checked when it is built).
    pub fn coarse_dofs(&self, c: usize) -> Option<usize> {
        self.model.cases.get(c)?;
        self.model.levels.last().map(|l| l.dofs())
    }
}
