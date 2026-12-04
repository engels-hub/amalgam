//! GPU operators, preconditioners and solvers of `amg_compute::iter` (feature `gpu`).

mod backend;
mod csr;
mod precond;
mod wgsl;

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

use super::refine::{RefineOpts, refine};
use super::{LinearOperator, PcgOpts, SolveStats, check_lengths};
use crate::gpu::{ComputeCtx, GpuVec};
use crate::precision::{GpuReal, Precision};
use crate::prim::Primitives;
use crate::{ComputeError, ComputeResult};

pub use csr::GpuCsr;
pub use precond::{BlockJacobi3, Chebyshev, ChebyshevOpts, Jacobi};

/// GPU operator in precision `R` (f32 or f64). `apply` records work into `cx`; it does not
/// submit.
pub trait GpuOperator<R: GpuReal = f32>: Send + Sync {
    /// Rows (= columns).
    fn dim(&self) -> u64;
    /// `y = A·x`; `x` and `y` are different vectors of [`GpuOperator::dim`] elements.
    ///
    /// # Errors
    /// Implementation-defined; `Shape` for wrong lengths is the convention.
    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()>;
    /// Writes the diagonal (`dim` values) to `out`.
    ///
    /// # Errors
    /// Implementation-defined.
    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()>;
    /// Writes the 3×3 node blocks (`9·dim/3` values, row-major, block of node `p` at `9p`) for
    /// block Jacobi and returns true; the default returns false (not available).
    ///
    /// # Errors
    /// Implementation-defined.
    fn block_diagonal(&self, _cx: &mut ComputeCtx, _out: &GpuVec<R>) -> ComputeResult<bool> {
        Ok(false)
    }
}

/// `z ≈ A⁻¹ r`, symmetric positive definite for PCG. S13 plugs its p-multigrid in here; CMP-05
/// `Gmg` implements it.
pub trait GpuPreconditioner<R: GpuReal = f32>: Send + Sync {
    /// `z = M⁻¹ r`; `r` and `z` are different vectors. Records into `cx`.
    ///
    /// # Errors
    /// Implementation-defined.
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()>;
}

/// A 16-byte uniform buffer with four parameter words. Written through the queue rather than
/// mapped at creation: mapping a buffer of a destroyed device panics inside wgpu, while a
/// queue write only raises an error the solver's error scope captures.
pub(crate) fn uniform(gpu: &Gpu, label: &str, words: [u32; 4]) -> wgpu::Buffer {
    crate::gpu::count_buffer();
    let buffer = gpu.device().create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: 16,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    gpu.queue()
        .write_buffer(&buffer, 0, bytemuck::cast_slice(&words));
    buffer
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

/// Bind group 0 of `k`: `uniform` at binding 0, then `res` from binding 1.
pub(crate) fn bind(
    gpu: &Gpu,
    k: &crate::gpu::Kernel,
    uniform: &wgpu::Buffer,
    res: &[wgpu::BindingResource<'_>],
) -> wgpu::BindGroup {
    let mut entries = Vec::with_capacity(res.len() + 1);
    entries.push(uniform.as_entire_binding());
    entries.extend(res.iter().cloned());
    k.bind_group(gpu, 0, &entries)
}

/// Bind groups of the last few vector combinations an operator or preconditioner was applied
/// to. Keys are the buffers (which compare by identity); a cached entry keeps its buffers
/// alive, so the cache is small.
pub(crate) struct BindCache {
    entries: Mutex<VecDeque<(Vec<wgpu::Buffer>, wgpu::BindGroup)>>,
}

/// Entries per [`BindCache`].
const BIND_CACHE: usize = 6;

impl BindCache {
    pub(crate) fn new() -> Self {
        BindCache {
            entries: Mutex::new(VecDeque::new()),
        }
    }

    pub(crate) fn get(
        &self,
        key: &[&wgpu::Buffer],
        make: impl FnOnce() -> wgpu::BindGroup,
    ) -> wgpu::BindGroup {
        let mut entries = self
            .entries
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some((_, g)) = entries
            .iter()
            .find(|(k, _)| k.len() == key.len() && k.iter().zip(key).all(|(a, b)| a == *b))
        {
            return g.clone();
        }
        let g = make();
        if entries.len() == BIND_CACHE {
            entries.pop_front();
        }
        entries.push_back((key.iter().map(|b| (*b).clone()).collect(), g.clone()));
        g
    }
}

impl BindCache {
    /// Drops every cached bind group (and with it the references to its buffers).
    pub(crate) fn clear(&self) {
        self.entries
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clear();
    }
}

impl std::fmt::Debug for BindCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BindCache").finish_non_exhaustive()
    }
}

/// Checks that `v` has `n` elements.
pub(crate) fn check_len<T: bytemuck::Pod>(what: &str, v: &GpuVec<T>, n: u64) -> ComputeResult<()> {
    if v.len() != n {
        return Err(ComputeError::Shape(format!(
            "{what}: vector of {} elements, expected {n}",
            v.len()
        )));
    }
    Ok(())
}

/// Preconditioned conjugate gradients on the GPU in precision `R`. `x` holds the initial guess
/// on entry and the solution on return (on the GPU; nothing is read back but the state).
///
/// The scalars stay on the device; the state is read asynchronously every
/// `opts.check_every` iterations while the next batch runs, and iterations recorded after
/// convergence leave `x` unchanged. Returns `converged: false` (not an error) at `max_iter` or
/// on a breakdown (`p·Ap ≤ 0`, `r·z ≤ 0`). `rel_residual` and `history` are the f`R`
/// recursive residuals.
///
/// `m` may keep work buffers of its own: one solve at a time per preconditioner instance.
///
/// # Errors
/// [`ComputeError::Shape`] for mismatched lengths, [`ComputeError::Config`] for a bad
/// `rel_tol`, `Cancelled` through `ctx` (noticed within a few milliseconds; work already
/// submitted still runs), [`ComputeError::Gpu`] on device loss, and the errors of `a` and `m`.
#[allow(clippy::too_many_arguments, reason = "the S15 interface")]
pub fn pcg_gpu<R: GpuReal>(
    cx: &mut ComputeCtx,
    prim: &Primitives,
    a: &dyn GpuOperator<R>,
    m: &dyn GpuPreconditioner<R>,
    b: &GpuVec<R>,
    x: &GpuVec<R>,
    opts: &PcgOpts,
    ctx: &JobCtx,
) -> ComputeResult<SolveStats> {
    let n = a.dim();
    check_len("pcg_gpu b", b, n)?;
    check_len("pcg_gpu x", x, n)?;
    cx.gpu().poll()?;
    ctx.checkpoint()?;
    if n == 0 {
        return Ok(SolveStats {
            iterations: 0,
            rel_residual: 0.0,
            converged: true,
            history: vec![(0, 0.0)],
        });
    }
    let gpu = cx.gpu_arc();
    // A device destroyed or lost during the solve makes wgpu raise validation errors before
    // the loss is reported (on Vulkan, also on the first call after `destroy`); they must not
    // reach the default handler, which panics.
    let scope = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
    let result = backend::GpuBackend::new(cx, prim, a, m, b, x, opts)
        .and_then(|mut be| super::backend::run_pcg(&mut be, opts, ctx));
    let captured = pop_scope(scope);
    match (result, captured) {
        (r, None) => r,
        (r, Some(e)) => {
            if let Err(lost) = gpu.poll() {
                return Err(lost.into());
            }
            match r {
                Err(err) => Err(err),
                Ok(_) => Err(amg_jobs::gpu::GpuError::Poll(format!(
                    "the device rejected the solve: {e}"
                ))
                .into()),
            }
        }
    }
}

/// An operator and preconditioner in the precision the device resolved to. Callers build it
/// with `match policy.resolve(gpu)? { Precision::F32 => GpuSystem::F32 { .. },
/// Precision::F64 => GpuSystem::F64 { .. } }`, instantiating their generic operator once per
/// arm.
#[derive(Clone)]
pub enum GpuSystem {
    /// The f32 path (f64 refinement on the CPU).
    F32 {
        /// The operator.
        a: Arc<dyn GpuOperator<f32>>,
        /// The preconditioner.
        m: Arc<dyn GpuPreconditioner<f32>>,
    },
    /// The f64 path.
    F64 {
        /// The operator.
        a: Arc<dyn GpuOperator<f64>>,
        /// The preconditioner.
        m: Arc<dyn GpuPreconditioner<f64>>,
    },
}

impl GpuSystem {
    /// The precision of the system's kernels.
    pub fn precision(&self) -> Precision {
        match self {
            GpuSystem::F32 { .. } => Precision::F32,
            GpuSystem::F64 { .. } => Precision::F64,
        }
    }

    /// Rows of the operator.
    pub fn dim(&self) -> u64 {
        match self {
            GpuSystem::F32 { a, .. } => a.dim(),
            GpuSystem::F64 { a, .. } => a.dim(),
        }
    }
}

impl std::fmt::Debug for GpuSystem {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuSystem")
            .field("precision", &self.precision())
            .field("dim", &self.dim())
            .finish_non_exhaustive()
    }
}

/// Options of [`solve_gpu`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpuSolveOpts {
    /// Target `‖b − A·x‖ / ‖b‖`: the f64 CPU residual when `cpu_a` is given, else the GPU
    /// recursive residual.
    pub rel_tol: f64,
    /// `max_iter` and `check_every` of every inner PCG (its `rel_tol` is set per path).
    pub pcg: PcgOpts,
    /// `max_outer`; `inner_rel_tol` is used on the F32 path only.
    pub refine: RefineOpts,
}

impl Default for GpuSolveOpts {
    fn default() -> Self {
        GpuSolveOpts {
            rel_tol: 1e-8,
            pcg: PcgOpts::default(),
            refine: RefineOpts::default(),
        }
    }
}

/// What [`solve_gpu`] did.
#[derive(Clone, Debug, PartialEq)]
pub struct GpuSolveStats {
    /// The path taken (the precision of the system).
    pub precision: Precision,
    /// Refinement steps (inner PCG solves); 1 without `cpu_a`.
    pub outer: u32,
    /// PCG iterations over all inner solves.
    pub inner_iterations: u32,
    /// f64 CPU residual `‖b − A·x‖ / ‖b‖` when `cpu_a` is given, else the PCG residual.
    pub rel_residual: f64,
    /// True when `rel_residual ≤ rel_tol`.
    pub converged: bool,
}

/// The one place that picks the precision path. `b`, `x` are f64 on the CPU (`x` = initial
/// guess).
///
/// With `cpu_a`: [`refine`] over `cpu_a` with `pcg_gpu::<R>` as the inner solve. On the F32
/// path each inner solve runs to `refine.inner_rel_tol` (several outer steps); on the F64 path
/// to the remaining reduction (normally one outer step). Each step asks for at most half the
/// remaining reduction (`max(inner_rel_tol, ½·rel_tol·‖b‖/‖r‖)`), so the last step lands below
/// `rel_tol` despite the difference between the GPU's recursive residual and the f64 one.
/// Without `cpu_a` (loose solves, e.g. S14 topology optimisation at ≥ 1e-5): one
/// `pcg_gpu::<R>` to `rel_tol`.
///
/// # Errors
/// [`ComputeError::Shape`] for mismatched lengths, [`ComputeError::NotConverged`] when
/// refinement stagnates, and the errors of [`pcg_gpu`] and [`refine`].
#[allow(clippy::too_many_arguments, reason = "the S15 interface")]
pub fn solve_gpu(
    cx: &mut ComputeCtx,
    prim: &Primitives,
    sys: &GpuSystem,
    cpu_a: Option<&dyn LinearOperator>,
    b: &[f64],
    x: &mut [f64],
    opts: &GpuSolveOpts,
    ctx: &JobCtx,
) -> ComputeResult<GpuSolveStats> {
    let n = usize::try_from(sys.dim())
        .map_err(|_| ComputeError::Shape("solve_gpu: dimension exceeds usize".to_owned()))?;
    check_lengths("solve_gpu", n, b.len(), x.len())?;
    if let Some(c) = cpu_a {
        check_lengths("solve_gpu cpu_a", c.dim(), n, n)?;
    }
    match sys {
        GpuSystem::F32 { a, m } => {
            solve_path::<f32>(cx, prim, a.as_ref(), m.as_ref(), cpu_a, b, x, opts, ctx)
        }
        GpuSystem::F64 { a, m } => {
            solve_path::<f64>(cx, prim, a.as_ref(), m.as_ref(), cpu_a, b, x, opts, ctx)
        }
    }
}

#[allow(
    clippy::too_many_arguments,
    reason = "solve_gpu's arguments, per precision"
)]
fn solve_path<R: GpuReal>(
    cx: &mut ComputeCtx,
    prim: &Primitives,
    a: &dyn GpuOperator<R>,
    m: &dyn GpuPreconditioner<R>,
    cpu_a: Option<&dyn LinearOperator>,
    b: &[f64],
    x: &mut [f64],
    opts: &GpuSolveOpts,
    ctx: &JobCtx,
) -> ComputeResult<GpuSolveStats> {
    let gpu = cx.gpu_arc();
    let n = b.len() as u64;
    let to_r = |v: &[f64]| v.iter().map(|&e| R::from_f64(e)).collect::<Vec<R>>();
    let Some(cpu_a) = cpu_a else {
        let bv = GpuVec::from_slice(&gpu, "solve_gpu b", &to_r(b))?;
        let xv = GpuVec::from_slice(&gpu, "solve_gpu x", &to_r(x))?;
        let pcg = PcgOpts {
            rel_tol: opts.rel_tol,
            ..opts.pcg
        };
        let s = pcg_gpu(cx, prim, a, m, &bv, &xv, &pcg, ctx)?;
        if n > 0 {
            cx.submit();
            for (xi, v) in x.iter_mut().zip(xv.read(&gpu).wait()?) {
                *xi = v.to_f64();
            }
        }
        return Ok(GpuSolveStats {
            precision: R::PRECISION,
            outer: 1,
            inner_iterations: s.iterations,
            rel_residual: s.rel_residual,
            converged: s.converged,
        });
    };
    let rhs = GpuVec::<R>::zeroed(&gpu, "solve_gpu residual", n)?;
    let dv = GpuVec::<R>::zeroed(&gpu, "solve_gpu correction", n)?;
    let zeros = vec![R::from_f64(0.0); b.len()];
    let refine_opts = RefineOpts {
        rel_tol: opts.rel_tol,
        max_outer: opts.refine.max_outer,
        // F64: only the remaining reduction (normally reached in one step).
        inner_rel_tol: match R::PRECISION {
            Precision::F32 => opts.refine.inner_rel_tol,
            Precision::F64 => 0.0,
        },
    };
    let mut inner = |r: &[f64], d: &mut [f64], tol: f64| -> ComputeResult<SolveStats> {
        rhs.write(&gpu, 0, &to_r(r));
        dv.write(&gpu, 0, &zeros);
        let pcg = PcgOpts {
            rel_tol: tol,
            ..opts.pcg
        };
        let s = pcg_gpu(cx, prim, a, m, &rhs, &dv, &pcg, ctx)?;
        if !d.is_empty() {
            cx.submit();
            for (di, v) in d.iter_mut().zip(dv.read(&gpu).wait()?) {
                *di = v.to_f64();
            }
        }
        Ok(s)
    };
    let s = refine(cpu_a, b, x, &refine_opts, ctx, &mut inner)?;
    Ok(GpuSolveStats {
        precision: R::PRECISION,
        outer: s.outer,
        inner_iterations: s.inner_iterations,
        rel_residual: s.rel_residual,
        converged: s.converged,
    })
}
