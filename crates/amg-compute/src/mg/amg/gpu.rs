//! `Amg<R>`: the smoothed-aggregation V-cycle on the GPU.

use std::sync::{Arc, Mutex, PoisonError};

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

use super::super::coarse::CoarseExchange;
use super::super::wgsl;
use super::{AmgHierarchy, AmgOpts, setup::Step};
use crate::gpu::{ComputeCtx, GpuVec, Kernel};
use crate::iter::gpu::{BindCache, bind, check_len, uniform};
use crate::iter::{Chebyshev, GpuCsr, GpuOperator, GpuPreconditioner};
use crate::precision::GpuReal;
use crate::sparse::Cholesky;
use crate::{ComputeError, ComputeResult};

/// The prolongator between two levels in `br × k` blocks. The restriction reads the same
/// values through an index by coarse node, so they are stored once.
struct Transfer<R: GpuReal> {
    ptr: GpuVec<u32>,
    cols: GpuVec<u32>,
    vals: GpuVec<R>,
    /// Per coarse node: offsets into `by_coarse`, pairs (fine node, block index).
    coarse_ptr: GpuVec<u32>,
    by_coarse: GpuVec<u32>,
    prolong: Kernel,
    restrict: Kernel,
    prolong_params: wgpu::Buffer,
    restrict_params: wgpu::Buffer,
    binds: BindCache,
    fine: u64,
    coarse: u64,
}

/// One level above the coarsest.
struct Level<R: GpuReal> {
    a: Arc<dyn GpuOperator<R>>,
    smoother: Chebyshev<R>,
    /// `A·x`, the residual input of the restriction.
    ax: GpuVec<R>,
    transfer: Transfer<R>,
    /// Right-hand side and solution of the next level.
    rhs: GpuVec<R>,
    sol: GpuVec<R>,
}

/// V-cycle preconditioner in precision `R` on a smoothed-aggregation hierarchy (S15 CMP-11,
/// design note §7.3): [`Chebyshev`] smoothing on every level, the prolongators and Galerkin
/// matrices of an [`AmgHierarchy`], the coarsest level solved by its Cholesky factor in f64 on
/// the CPU.
///
/// With `pre_smooth == post_smooth` the cycle is symmetric positive definite, so it serves as
/// the preconditioner of [`pcg_gpu`](crate::iter::pcg_gpu) and of `GpuSystem`. As with
/// [`Gmg`](crate::mg::Gmg), each application waits once for the device (the coarse solve), so
/// use `PcgOpts::check_every` 1.
///
/// One application at a time per instance (the levels hold work vectors).
pub struct Amg<R: GpuReal = f32> {
    n: u64,
    levels: Vec<Level<R>>,
    opts: AmgOpts,
    coarse: Arc<Cholesky>,
    exchange: Mutex<CoarseExchange<R>>,
}

impl<R: GpuReal> std::fmt::Debug for Amg<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Amg")
            .field("precision", &R::PRECISION)
            .field("level_dofs", &self.level_dofs())
            .field("opts", &self.opts)
            .finish_non_exhaustive()
    }
}

impl<R: GpuReal> Amg<R> {
    /// Uploads `hierarchy` (which can be dropped afterwards) and sets up a [`Chebyshev`] smoother per level. `fine` is the
    /// operator of the matrix the hierarchy was built from: usually its [`GpuCsr`], which the
    /// solve shares, so the fine matrix is on the device once. Reports progress through `ctx`.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] when `fine` has another size or a level exceeds the u32 indices of
    /// the kernels; [`ComputeError::Unsupported`] for f64 without `SHADER_F64`;
    /// [`ComputeError::TooLarge`] when a buffer exceeds the binding limit; `Cancelled` through
    /// `ctx`; GPU errors.
    pub fn new(
        cx: &mut ComputeCtx,
        fine: Arc<dyn GpuOperator<R>>,
        hierarchy: &AmgHierarchy,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        let n = hierarchy.n as u64;
        if fine.dim() != n {
            return Err(ComputeError::Shape(format!(
                "Amg: operator of dimension {}, hierarchy built for {n}",
                fine.dim()
            )));
        }
        let gpu = cx.gpu_arc();
        let opts = hierarchy.opts;
        let count = hierarchy.steps.len();
        let mut a = fine;
        let mut levels = Vec::with_capacity(count);
        for (l, step) in hierarchy.steps.iter().enumerate() {
            ctx.checkpoint()?;
            ctx.progress_msg(
                l as f32 / count as f32,
                &format!("algebraic multigrid: uploading level {l}"),
            );
            let transfer = Transfer::new(&gpu, step)?;
            let smoother = Chebyshev::build(cx, Arc::clone(&a), opts.smoother, ctx, false)?;
            let (nf, nc) = (transfer.fine, transfer.coarse);
            // The coarsest matrix is only needed as its factor.
            let next: Option<Arc<dyn GpuOperator<R>>> = if l + 1 < count {
                Some(Arc::new(GpuCsr::<R>::upload(&gpu, &step.a)?))
            } else {
                None
            };
            levels.push(Level {
                a: Arc::clone(&a),
                smoother,
                ax: GpuVec::zeroed(&gpu, "amg A x", nf)?,
                transfer,
                rhs: GpuVec::zeroed(&gpu, "amg rhs", nc)?,
                sol: GpuVec::zeroed(&gpu, "amg solution", nc)?,
            });
            if let Some(next) = next {
                a = next;
            }
        }
        let coarse = hierarchy.steps.last().map_or(hierarchy.n, |s| s.a.n());
        ctx.progress_msg(1.0, "algebraic multigrid ready");
        Ok(Amg {
            n,
            levels,
            opts,
            coarse: Arc::clone(&hierarchy.coarse),
            exchange: Mutex::new(CoarseExchange::new(&gpu, "amg coarse readback", coarse)),
        })
    }

    /// DOFs of every level, fine first.
    pub fn level_dofs(&self) -> Vec<u64> {
        std::iter::once(self.n)
            .chain(self.levels.iter().map(|l| l.transfer.coarse))
            .collect()
    }

    /// The options of the hierarchy.
    pub fn opts(&self) -> &AmgOpts {
        &self.opts
    }

    /// Drops the bind groups cached for the vectors the cycle was applied to, which keep those
    /// vectors alive (`pcg_gpu` allocates new ones per solve); the next cycle re-creates them.
    /// As [`Gmg::release_bindings`](crate::mg::Gmg::release_bindings).
    pub fn release_bindings(&self) {
        for l in &self.levels {
            l.smoother.release_bindings();
            l.transfer.binds.clear();
        }
    }

    /// One V-cycle on level `l`: `x ≈ A_l⁻¹ b` (x is overwritten).
    fn cycle(
        &self,
        cx: &mut ComputeCtx,
        l: usize,
        b: &GpuVec<R>,
        x: &GpuVec<R>,
    ) -> ComputeResult<()> {
        let Some(level) = self.levels.get(l) else {
            return self
                .exchange
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .solve(cx, &self.coarse, b, x);
        };
        let opts = &self.opts;
        let s = &level.smoother;
        // The first sweep from x = 0 is the smoother as a preconditioner.
        s.apply(cx, b, x)?;
        s.smooth(cx, b, x, opts.pre_smooth - 1)?;
        level.a.apply(cx, x, &level.ax)?;
        level.transfer.restrict(cx, b, &level.ax, &level.rhs);
        // Let the GPU start on this level while the coarser ones are recorded.
        cx.submit();
        self.cycle(cx, l + 1, &level.rhs, &level.sol)?;
        level.transfer.prolong(cx, &level.sol, x);
        s.smooth(cx, b, x, opts.post_smooth)?;
        cx.submit();
        Ok(())
    }
}

impl<R: GpuReal> GpuPreconditioner<R> for Amg<R> {
    /// One V-cycle from `z = 0`. Waits once for the device (the coarse solve).
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        check_len("Amg r", r, self.n)?;
        check_len("Amg z", z, self.n)?;
        self.cycle(cx, 0, r, z)
    }
}

impl<R: GpuReal> Transfer<R> {
    fn new(gpu: &Gpu, step: &Step) -> ComputeResult<Self> {
        let p = &step.p;
        let block = p.br * p.bc;
        let (fine, coarse) = (p.nrows * p.br, p.ncols * p.bc);
        if [p.blocks() * block, fine, coarse]
            .iter()
            .any(|&v| u32::try_from(v).is_err())
        {
            return Err(ComputeError::Shape(format!(
                "Amg: a prolongator of {} {}×{} blocks exceeds the u32 indices of the kernels",
                p.blocks(),
                p.br,
                p.bc
            )));
        }
        let consts = [("BR", p.br as f64), ("K", p.bc as f64)];
        let kernel = |label: &str, src: &str| {
            Kernel::with_precision(gpu, label, src, "main", &consts, R::PRECISION)
        };
        // Kernels first: f64 on an f32-only device fails before any upload.
        let prolong = kernel("amg prolong", wgsl::AMG_PROLONG)?;
        let restrict = kernel("amg restrict", wgsl::AMG_RESTRICT)?;
        let (ptr, cols, vals) = p.flatten(R::from_f64);
        let by_coarse: Vec<u32> = step
            .index
            .entries
            .iter()
            .flat_map(|&[node, pos]| [node, ptr[node as usize] + pos])
            .collect();
        Ok(Transfer {
            ptr: GpuVec::from_slice(gpu, "amg P row_ptr", &ptr)?,
            cols: GpuVec::from_slice(gpu, "amg P cols", &cols)?,
            vals: GpuVec::from_slice(gpu, "amg P vals", &vals)?,
            coarse_ptr: GpuVec::from_slice(gpu, "amg R row_ptr", &step.index.ptr)?,
            by_coarse: GpuVec::from_slice(gpu, "amg R blocks", &by_coarse)?,
            prolong,
            restrict,
            prolong_params: uniform(gpu, "amg prolong params", [fine as u32, 0, 0, 0]),
            restrict_params: uniform(gpu, "amg restrict params", [coarse as u32, 0, 0, 0]),
            binds: BindCache::new(),
            fine: fine as u64,
            coarse: coarse as u64,
        })
    }

    /// `bc = Pᵀ (rhs − ax)`.
    fn restrict(&self, cx: &mut ComputeCtx, rhs: &GpuVec<R>, ax: &GpuVec<R>, bc: &GpuVec<R>) {
        let gpu = cx.gpu_arc();
        let key = [
            &self.restrict_params,
            rhs.buffer(),
            ax.buffer(),
            bc.buffer(),
        ];
        let g = self.binds.get(&key, || {
            bind(
                &gpu,
                &self.restrict,
                &self.restrict_params,
                &[
                    self.coarse_ptr.binding(),
                    self.by_coarse.binding(),
                    self.vals.binding(),
                    rhs.binding(),
                    ax.binding(),
                    bc.binding(),
                ],
            )
        });
        cx.dispatch_1d(&self.restrict, &[&g], self.coarse);
    }

    /// `x += P xc`.
    fn prolong(&self, cx: &mut ComputeCtx, xc: &GpuVec<R>, x: &GpuVec<R>) {
        let gpu = cx.gpu_arc();
        let key = [&self.prolong_params, xc.buffer(), x.buffer()];
        let g = self.binds.get(&key, || {
            bind(
                &gpu,
                &self.prolong,
                &self.prolong_params,
                &[
                    self.ptr.binding(),
                    self.cols.binding(),
                    self.vals.binding(),
                    xc.binding(),
                    x.binding(),
                ],
            )
        });
        cx.dispatch_1d(&self.prolong, &[&g], self.fine);
    }
}
