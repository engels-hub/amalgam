//! `Gmg<R>`: the geometric-multigrid V-cycle over a `GridLevelOperator` hierarchy, used as the
//! preconditioner of `pcg_gpu` (MGPCG).

use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuError, wgpu};

use super::assemble::{coarse_nodes, node_coords};
use super::{GmgOpts, GridLevelOperator, uniform8, wgsl};
use crate::gpu::{ComputeCtx, GpuVec, Kernel, count_buffer};
use crate::iter::gpu::{BindCache, bind, check_len, uniform};
use crate::iter::{Chebyshev, GpuOperator, GpuPreconditioner};
use crate::precision::GpuReal;
use crate::sparse::{Cholesky, FactorOpts, SymCsr, SymbolicFactor};
use crate::{ComputeError, ComputeResult};

/// Levels at most (a 2³²-node axis needs 32 coarsenings).
const MAX_LEVELS: usize = 32;
/// Longest single wait for the coarse residual: bounds how late device loss is noticed.
const WAIT_SLICE: Duration = Duration::from_millis(5);

const PENDING: u8 = 0;
const MAPPED: u8 = 1;
const FAILED: u8 = 2;

/// Restriction and prolongation between level `l` and `l + 1`.
struct Transfer {
    restrict: Kernel,
    prolong: Kernel,
    restrict_params: wgpu::Buffer,
    prolong_params: wgpu::Buffer,
    binds: BindCache,
    fine_dofs: u64,
    coarse_dofs: u64,
}

/// The coarsest level: its f64 factorisation and the host side of the per-cycle solve.
struct Coarse<R: GpuReal> {
    chol: Cholesky,
    matrix: SymCsr,
    /// `MAP_READ` copy of the coarse right-hand side.
    staging: wgpu::Buffer,
    host: Vec<f64>,
    out: Vec<R>,
}

/// V-cycle preconditioner in precision `R` on a hierarchy of structured-grid levels
/// (S15 CMP-05, design note §7.2): Chebyshev–Jacobi smoothing ([`Chebyshev`], `pre_smooth`
/// sweeps down and `post_smooth` up), trilinear prolongation `P`, restriction `Pᵀ`, both
/// masked by the levels' fixed DOFs, coarse levels re-discretised by
/// [`GridLevelOperator::coarsen`], and the coarsest level solved exactly by a CMP-03
/// Cholesky factorisation in f64 on the CPU.
///
/// With `pre_smooth == post_smooth` the cycle is symmetric positive definite, so it serves as
/// the preconditioner of [`pcg_gpu`](crate::iter::pcg_gpu) (MGPCG) and of `GpuSystem`.
///
/// Each application waits once for the device: the coarse right-hand side is read back, solved
/// on the CPU and written back while the GPU is idle. `pcg_gpu` records `check_every`
/// iterations ahead of its convergence check, and every one of them costs a V-cycle, so use a
/// small `check_every` (1 or 2) with `Gmg`; the wait in each cycle already synchronises.
///
/// One application at a time per instance (the levels hold work vectors).
pub struct Gmg<R: GpuReal = f32> {
    /// `ops[0]` is the fine level, `ops[L]` the coarsest.
    ops: Vec<Arc<dyn GridLevelOperator<R>>>,
    /// Smoothers of levels `0..L`.
    smoothers: Vec<Chebyshev<R>>,
    /// `A·x` of levels `0..L` (the residual input of the restriction).
    ax: Vec<GpuVec<R>>,
    /// Right-hand sides and solutions of levels `1..=L` (index `l − 1`).
    rhs: Vec<GpuVec<R>>,
    sol: Vec<GpuVec<R>>,
    transfers: Vec<Transfer>,
    zero: Kernel,
    zero_params: Vec<wgpu::Buffer>,
    zero_binds: BindCache,
    coarse: Mutex<Coarse<R>>,
    opts: GmgOpts,
}

impl<R: GpuReal> std::fmt::Debug for Gmg<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Gmg")
            .field("precision", &R::PRECISION)
            .field(
                "levels",
                &self.ops.iter().map(|o| o.nodes()).collect::<Vec<_>>(),
            )
            .field("opts", &self.opts)
            .finish_non_exhaustive()
    }
}

fn to_usize(v: u64, what: &str) -> ComputeResult<usize> {
    usize::try_from(v).map_err(|_| ComputeError::Shape(format!("{what}: {v} exceeds usize")))
}

impl<R: GpuReal> Gmg<R> {
    /// Builds the hierarchy: coarsens `fine` while it has more than `opts.max_coarse_dofs`
    /// DOFs and every axis has at least 3 nodes, sets up a [`Chebyshev`] smoother per level
    /// (Lanczos λmax estimates), and assembles and factors the coarsest level. Reports progress
    /// through `ctx`.
    ///
    /// # Errors
    /// [`ComputeError::Config`] for `max_coarse_dofs == 0` or invalid smoother options;
    /// [`ComputeError::Shape`] when an operator is inconsistent (fixed-mask length, coarse
    /// dims other than [`coarse_nodes`]); `NotPositiveDefinite` from the coarse factorisation;
    /// `Cancelled` through `ctx`; GPU errors and those of the operators.
    pub fn build(
        cx: &mut ComputeCtx,
        _prim: &crate::prim::Primitives,
        fine: Arc<dyn GridLevelOperator<R>>,
        opts: &GmgOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        if opts.max_coarse_dofs == 0 {
            return Err(ComputeError::Config(
                "Gmg: max_coarse_dofs must be positive".to_owned(),
            ));
        }
        let gpu = cx.gpu_arc();
        ctx.progress_msg(0.0, "multigrid: coarsening");
        let mut ops = vec![fine];
        loop {
            let last = &ops[ops.len() - 1];
            check_level(last.as_ref())?;
            let nodes = last.nodes();
            if last.dim() <= opts.max_coarse_dofs
                || nodes.iter().any(|&n| n < 3)
                || ops.len() == MAX_LEVELS
            {
                break;
            }
            ctx.checkpoint()?;
            let coarse: Arc<dyn GridLevelOperator<R>> = Arc::from(last.coarsen(cx)?);
            if coarse.nodes() != coarse_nodes(nodes)
                || coarse.dofs_per_node() != last.dofs_per_node()
            {
                return Err(ComputeError::Shape(format!(
                    "Gmg: coarsening {nodes:?} gave {:?} nodes with {} DOFs each, expected {:?} with {}",
                    coarse.nodes(),
                    coarse.dofs_per_node(),
                    coarse_nodes(nodes),
                    last.dofs_per_node()
                )));
            }
            ops.push(coarse);
        }
        cx.submit();
        let levels = ops.len();
        let mut smoothers = Vec::with_capacity(levels - 1);
        for (l, op) in ops[..levels - 1].iter().enumerate() {
            ctx.progress_msg(
                0.1 + 0.6 * l as f32 / levels as f32,
                &format!("multigrid: smoother of level {l} ({:?} nodes)", op.nodes()),
            );
            let a: Arc<dyn GpuOperator<R>> = op.clone();
            let mut s = Chebyshev::new_keeping_workspace(cx, a, opts.smoother, ctx)?;
            if !opts.keep_estimate_buffers {
                // Done with this level's estimate before the next level allocates its own.
                cx.submit();
                s.release_workspace();
            }
            smoothers.push(s);
        }
        let zeroed = |label: &str, n: u64| GpuVec::<R>::zeroed(&gpu, label, n);
        let mut ax = Vec::new();
        let mut transfers = Vec::new();
        for l in 0..levels - 1 {
            ax.push(zeroed("gmg A x", ops[l].dim())?);
            transfers.push(Transfer::new::<R>(
                &gpu,
                ops[l].as_ref(),
                ops[l + 1].as_ref(),
            )?);
        }
        let mut rhs = Vec::new();
        let mut sol = Vec::new();
        for op in &ops[1..] {
            rhs.push(zeroed("gmg rhs", op.dim())?);
            sol.push(zeroed("gmg solution", op.dim())?);
        }
        let zero = Kernel::with_precision(&gpu, "gmg zero", wgsl::ZERO, "main", &[], R::PRECISION)?;
        let zero_params = ops
            .iter()
            .map(|op| uniform(&gpu, "gmg zero params", [op.dim() as u32, 0, 0, 0]))
            .collect();
        ctx.progress_msg(0.7, "multigrid: coarse factorisation");
        let coarse = Coarse::new(cx, ops[levels - 1].as_ref(), ctx)?;
        ctx.progress_msg(1.0, "multigrid ready");
        Ok(Gmg {
            ops,
            smoothers,
            ax,
            rhs,
            sol,
            transfers,
            zero,
            zero_params,
            zero_binds: BindCache::new(),
            coarse: Mutex::new(coarse),
            opts: *opts,
        })
    }

    /// Number of levels (1 when the fine level is already small enough for the direct solve).
    pub fn levels(&self) -> usize {
        self.ops.len()
    }

    /// Nodes per axis of every level, fine first (CMP-05 addition).
    pub fn level_nodes(&self) -> Vec<[u32; 3]> {
        self.ops.iter().map(|o| o.nodes()).collect()
    }

    /// The options the hierarchy was built with (CMP-05 addition).
    pub fn opts(&self) -> &GmgOpts {
        &self.opts
    }

    /// Re-coarsens after the fine coefficients changed (each SIMP iteration): calls
    /// [`GridLevelOperator::update`] from fine to coarse, re-estimates every smoother
    /// ([`Chebyshev::update`]) and refactors the coarsest level on its existing symbolic
    /// analysis. Reuses every GPU buffer (nothing is allocated; see
    /// [`buffers_created_on_this_thread`](crate::gpu::buffers_created_on_this_thread)), and
    /// gives the same preconditioner as a fresh [`Gmg::build`] on the changed operator.
    ///
    /// # Errors
    /// As [`Gmg::build`].
    pub fn update(&mut self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<()> {
        let levels = self.ops.len();
        for op in &self.ops {
            ctx.checkpoint()?;
            op.update(cx)?;
        }
        cx.submit();
        for (l, s) in self.smoothers.iter_mut().enumerate() {
            ctx.progress_msg(
                0.7 * l as f32 / levels as f32,
                &format!("multigrid: smoother of level {l}"),
            );
            s.update(cx, ctx)?;
            if !self.opts.keep_estimate_buffers {
                cx.submit();
                s.release_workspace();
            }
        }
        ctx.progress_msg(0.7, "multigrid: coarse factorisation");
        let coarse = self
            .coarse
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        coarse.refactor(cx, self.ops[levels - 1].as_ref(), ctx)?;
        ctx.progress_msg(1.0, "multigrid ready");
        Ok(())
    }

    /// Drops the bind groups the cycle cached for the vectors it was applied to. They keep
    /// those vectors alive, and `pcg_gpu` allocates new ones per solve, so a caller that solves
    /// repeatedly near the device's memory limit calls this after each solve (the next cycle
    /// re-creates the few bind groups it needs). The level operators' own caches are theirs
    /// to clear. GEN-03 addition (S14: 8 M voxels in ≤ 1.5 GB).
    pub fn release_bindings(&self) {
        for s in &self.smoothers {
            s.release_bindings();
        }
        for t in &self.transfers {
            t.binds.clear();
        }
        self.zero_binds.clear();
    }

    /// `x = 0` on level `l`.
    fn zero(&self, cx: &mut ComputeCtx, l: usize, x: &GpuVec<R>) {
        let gpu = cx.gpu_arc();
        let g = self
            .zero_binds
            .get(&[&self.zero_params[l], x.buffer()], || {
                bind(&gpu, &self.zero, &self.zero_params[l], &[x.binding()])
            });
        cx.dispatch_1d(&self.zero, &[&g], self.ops[l].dim());
    }

    /// One V-cycle on level `l`: `x ≈ A_l⁻¹ b` (x is overwritten).
    fn cycle(
        &self,
        cx: &mut ComputeCtx,
        l: usize,
        b: &GpuVec<R>,
        x: &GpuVec<R>,
    ) -> ComputeResult<()> {
        if l + 1 == self.ops.len() {
            return self.coarse_solve(cx, b, x);
        }
        let s = &self.smoothers[l];
        if self.opts.pre_smooth == 0 {
            self.zero(cx, l, x);
        } else {
            // The first sweep from x = 0 is the smoother as a preconditioner.
            s.apply(cx, b, x)?;
            s.smooth(cx, b, x, self.opts.pre_smooth - 1)?;
        }
        self.ops[l].apply(cx, x, &self.ax[l])?;
        let t = &self.transfers[l];
        let (fine, coarse) = (&self.ops[l], &self.ops[l + 1]);
        let (bc, xc) = (&self.rhs[l], &self.sol[l]);
        t.restrict(cx, b, &self.ax[l], fine.fixed(), coarse.fixed(), bc);
        // Let the GPU start on this level while the coarser ones are recorded.
        cx.submit();
        self.cycle(cx, l + 1, bc, xc)?;
        t.prolong(cx, xc, fine.fixed(), coarse.fixed(), x);
        s.smooth(cx, b, x, self.opts.post_smooth)?;
        cx.submit();
        Ok(())
    }

    /// `x = A_L⁻¹ b` on the coarsest level: read `b` back, solve in f64, write `x`.
    fn coarse_solve(&self, cx: &mut ComputeCtx, b: &GpuVec<R>, x: &GpuVec<R>) -> ComputeResult<()> {
        let mut guard = self.coarse.lock().unwrap_or_else(PoisonError::into_inner);
        let c = &mut *guard;
        let n = c.host.len();
        if n == 0 {
            return Ok(());
        }
        let bytes = (n * size_of::<R>()) as u64;
        cx.copy_buffer(b.buffer(), 0, &c.staging, 0, bytes);
        cx.submit();
        let gpu = cx.gpu_arc();
        let flag = Arc::new(AtomicU8::new(PENDING));
        {
            // On a device lost since the last poll, mapping raises a validation error (a panic
            // in the default handler); the scope discards it and the poll below reports the loss.
            let _scope = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
            let done = Arc::clone(&flag);
            c.staging.map_async(wgpu::MapMode::Read, ..bytes, move |r| {
                done.store(if r.is_ok() { MAPPED } else { FAILED }, Ordering::Release);
            });
        }
        let submission = cx.last_submission();
        loop {
            match flag.load(Ordering::Acquire) {
                MAPPED => break,
                FAILED => {
                    gpu.poll()?;
                    return Err(GpuError::Map(wgpu::BufferAsyncError).into());
                }
                _ => {}
            }
            gpu.poll()?;
            if flag.load(Ordering::Acquire) != PENDING {
                continue;
            }
            match gpu.device().poll(wgpu::PollType::Wait {
                submission_index: submission.clone(),
                timeout: Some(WAIT_SLICE),
            }) {
                Ok(_) | Err(wgpu::PollError::Timeout) => {}
                Err(e) => return Err(GpuError::Poll(e.to_string()).into()),
            }
        }
        {
            let view = c
                .staging
                .get_mapped_range(..bytes)
                .map_err(|_| GpuError::Map(wgpu::BufferAsyncError))?;
            let vals: &[R] = bytemuck::cast_slice(&view);
            for (h, v) in c.host.iter_mut().zip(vals) {
                *h = v.to_f64();
            }
        }
        c.staging.unmap();
        c.chol.solve_in_place(&mut c.host);
        for (o, &h) in c.out.iter_mut().zip(&c.host) {
            *o = R::from_f64(h);
        }
        x.write(&gpu, 0, &c.out);
        Ok(())
    }
}

impl<R: GpuReal> GpuPreconditioner<R> for Gmg<R> {
    /// One V-cycle from `z = 0`. Waits once for the device (the coarse solve).
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        let n = self.ops[0].dim();
        check_len("Gmg r", r, n)?;
        check_len("Gmg z", z, n)?;
        self.cycle(cx, 0, r, z)
    }
}

/// Checks the fixed-mask length and the u32 index range of a level.
fn check_level<R: GpuReal>(op: &dyn GridLevelOperator<R>) -> ComputeResult<()> {
    let nodes = op.nodes();
    let count: u64 = nodes.iter().map(|&n| u64::from(n)).product();
    let dpn = u64::from(op.dofs_per_node());
    if dpn == 0 || count * dpn != op.dim() || op.fixed().len() != op.dim() {
        return Err(ComputeError::Shape(format!(
            "Gmg: level with {nodes:?} nodes, {dpn} DOFs per node, dimension {} and {} fixed flags",
            op.dim(),
            op.fixed().len()
        )));
    }
    if op.dim() > u64::from(u32::MAX) {
        return Err(ComputeError::Shape(format!(
            "Gmg: dimension {} exceeds the u32 index range",
            op.dim()
        )));
    }
    Ok(())
}

impl Transfer {
    fn new<R: GpuReal>(
        gpu: &Gpu,
        fine: &dyn GridLevelOperator<R>,
        coarse: &dyn GridLevelOperator<R>,
    ) -> ComputeResult<Self> {
        let (f, c) = (fine.nodes(), coarse.nodes());
        let dpn = fine.dofs_per_node();
        let words = |count: u64| [f[0], f[1], f[2], dpn, c[0], c[1], c[2], count as u32];
        Ok(Transfer {
            restrict: Kernel::with_precision(
                gpu,
                "gmg restrict",
                &wgsl::restrict(),
                "main",
                &[],
                R::PRECISION,
            )?,
            prolong: Kernel::with_precision(
                gpu,
                "gmg prolong",
                &wgsl::prolong(),
                "main",
                &[],
                R::PRECISION,
            )?,
            restrict_params: uniform8(gpu, "gmg restrict params", words(coarse.dim())),
            prolong_params: uniform8(gpu, "gmg prolong params", words(fine.dim())),
            binds: BindCache::new(),
            fine_dofs: fine.dim(),
            coarse_dofs: coarse.dim(),
        })
    }

    /// `bc = (I − F_c) Pᵀ (I − F_f) (rhs − ax)`.
    #[allow(clippy::too_many_arguments, reason = "the vectors of one restriction")]
    fn restrict<R: GpuReal>(
        &self,
        cx: &mut ComputeCtx,
        rhs: &GpuVec<R>,
        ax: &GpuVec<R>,
        ffixed: &GpuVec<u32>,
        cfixed: &GpuVec<u32>,
        bc: &GpuVec<R>,
    ) {
        let gpu = cx.gpu_arc();
        let key = [
            &self.restrict_params,
            rhs.buffer(),
            ax.buffer(),
            ffixed.buffer(),
            cfixed.buffer(),
            bc.buffer(),
        ];
        let g = self.binds.get(&key, || {
            bind(
                &gpu,
                &self.restrict,
                &self.restrict_params,
                &[
                    rhs.binding(),
                    ax.binding(),
                    ffixed.binding(),
                    cfixed.binding(),
                    bc.binding(),
                ],
            )
        });
        cx.dispatch_1d(&self.restrict, &[&g], self.coarse_dofs);
    }

    /// `x += (I − F_f) P (I − F_c) xc`.
    fn prolong<R: GpuReal>(
        &self,
        cx: &mut ComputeCtx,
        xc: &GpuVec<R>,
        ffixed: &GpuVec<u32>,
        cfixed: &GpuVec<u32>,
        x: &GpuVec<R>,
    ) {
        let gpu = cx.gpu_arc();
        let key = [
            &self.prolong_params,
            xc.buffer(),
            ffixed.buffer(),
            cfixed.buffer(),
            x.buffer(),
        ];
        let g = self.binds.get(&key, || {
            bind(
                &gpu,
                &self.prolong,
                &self.prolong_params,
                &[
                    xc.binding(),
                    ffixed.binding(),
                    cfixed.binding(),
                    x.binding(),
                ],
            )
        });
        cx.dispatch_1d(&self.prolong, &[&g], self.fine_dofs);
    }
}

impl<R: GpuReal> Coarse<R> {
    fn new(
        cx: &mut ComputeCtx,
        op: &dyn GridLevelOperator<R>,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        let matrix = op.assemble(cx, ctx)?;
        let n = to_usize(op.dim(), "Gmg coarse level")?;
        if matrix.n() != n {
            return Err(ComputeError::Shape(format!(
                "Gmg: the coarsest level assembled {} rows, its dimension is {n}",
                matrix.n()
            )));
        }
        let fopts = FactorOpts::for_mesh(&node_coords(op.nodes()), op.dofs_per_node() as usize);
        let sym = SymbolicFactor::analyze(&matrix, &fopts)?;
        let chol = Cholesky::factor(&sym, &matrix, ctx)?;
        count_buffer();
        let staging = cx.gpu().device().create_buffer(&wgpu::BufferDescriptor {
            label: Some("gmg coarse readback"),
            size: ((n * size_of::<R>()) as u64).max(4).next_multiple_of(4),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Ok(Coarse {
            chol,
            matrix,
            staging,
            host: vec![0.0; n],
            out: vec![R::from_f64(0.0); n],
        })
    }

    /// Re-assembles and refactors on the existing analysis (a new analysis only if the
    /// operator changed its pattern).
    fn refactor(
        &mut self,
        cx: &mut ComputeCtx,
        op: &dyn GridLevelOperator<R>,
        ctx: &JobCtx,
    ) -> ComputeResult<()> {
        let matrix = op.assemble(cx, ctx)?;
        let sym = if matrix.same_pattern(&self.matrix) {
            Arc::clone(self.chol.symbolic())
        } else {
            if matrix.n() != self.host.len() {
                return Err(ComputeError::Shape(format!(
                    "Gmg::update: the coarsest level assembled {} rows, built with {}",
                    matrix.n(),
                    self.host.len()
                )));
            }
            let fopts = FactorOpts::for_mesh(&node_coords(op.nodes()), op.dofs_per_node() as usize);
            SymbolicFactor::analyze(&matrix, &fopts)?
        };
        self.chol = Cholesky::factor(&sym, &matrix, ctx)?;
        self.matrix = matrix;
        Ok(())
    }
}
