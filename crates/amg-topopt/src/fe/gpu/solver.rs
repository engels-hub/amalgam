//! `GpuSolver<R>`: the device side of the GPU voxel model in one precision: per-level moduli,
//! one [`Gmg`] hierarchy per constraint set over [`H8Op`] levels, and per load case the load
//! vector and the displacement (the warm start of the next solve), all on the device.
//!
//! Solves are CMP-08 `pcg_gpu` preconditioned by one CMP-05 V-cycle. On the f32 path a
//! tolerance below [`F32_DIRECT_TOL`] is reached by CMP-08 mixed-precision refinement
//! (`amg_compute::iter::refine`: f64 residual on the CPU with the reference operator, f32
//! correction on the GPU; ADR-004 note), because the f32 recursive residual of a
//! high-contrast SIMP field stops meaning anything near the f32 rounding of `A` times its
//! condition number.

use std::sync::Arc;
use std::time::Instant;

use amg_compute::gpu::{ComputeCtx, GpuVec};
use amg_compute::iter::{ChebyshevOpts, PcgOpts, RefineOpts, SolveStats, pcg_gpu, refine};
use amg_compute::mg::{Gmg, GmgOpts, GridLevelOperator};
use amg_compute::precision::{GpuReal, Precision};
use amg_compute::prim::Primitives;
use amg_compute::{ComputeError, ComputeResult};
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;

use super::super::SolveInfo;
use super::super::cpu::mg::LevelOp;
use super::super::model::Model;
use super::gpu_err;
use super::op::{H8Op, Hier, LevelData, upload};
use crate::TopoptError;

/// On the f32 path, tolerances at or above this run one f32 PCG; tighter ones go through f64
/// refinement. 1e-5 keeps the optimisation loop's 1e-4 (note §5.5) on the plain path.
pub(crate) const F32_DIRECT_TOL: f64 = 1e-5;

/// Lanczos steps of each smoother's `λmax(D⁻¹A)` estimate (CMP-05 default 10). GEN-04: on
/// the crisp fields of a projected optimisation (β ≥ 2, 10⁶ modulus contrast) 10 steps
/// underestimate λmax by more than the Chebyshev interval's 1.1 margin, the V-cycle stops
/// being positive definite and PCG breaks down (1 M-voxel cantilever, iteration 21: residual
/// 9e-4 after 7 iterations). 40 steps hold through the 100 iterations of
/// `budget/topopt-1m-100it` (cost included in its time).
const ESTIMATE_STEPS: u32 = 40;

/// Outer steps of the refinement at most.
const MAX_OUTER: u32 = 20;

/// Relative tolerance of each inner f32 solve of the refinement.
const INNER_TOL: f64 = 1e-4;

/// One hierarchy (distinct constraint set).
struct Group<R: GpuReal> {
    hier: Arc<Hier<R>>,
    fine: Arc<H8Op<R>>,
    gmg: Gmg<R>,
}

/// Device vectors of one load case.
struct CaseBufs<R: GpuReal> {
    /// Projected load.
    b: GpuVec<R>,
    /// Displacement: the last solution and the next warm start.
    u: GpuVec<R>,
    /// Adjoint right-hand side and solution (allocated by the first adjoint solve).
    adjoint: Option<(GpuVec<R>, GpuVec<R>)>,
}

/// The device side of the model in precision `R`.
pub(super) struct GpuSolver<R: GpuReal> {
    gpu: Arc<Gpu>,
    cx: ComputeCtx,
    prim: Primitives,
    moduli: Vec<Arc<GpuVec<R>>>,
    groups: Vec<Group<R>>,
    cases: Vec<CaseBufs<R>>,
}

fn to_r<R: GpuReal>(v: &[f64]) -> Vec<R> {
    v.iter().map(|&x| R::from_f64(x)).collect()
}

/// Elements per readback chunk: bounds the host-visible staging of a readback (an 8 M-voxel
/// displacement is 98 MB in f32).
const READ_CHUNK: u64 = 1 << 22;

/// Reads `v` back in f64, in chunks of [`READ_CHUNK`].
fn read<R: GpuReal>(gpu: &Gpu, cx: &mut ComputeCtx, v: &GpuVec<R>) -> ComputeResult<Vec<f64>> {
    cx.submit();
    let n = v.len();
    let mut out = Vec::with_capacity(n as usize);
    let mut start = 0;
    while start < n {
        let end = (start + READ_CHUNK).min(n);
        out.extend(
            v.read_range(gpu, start..end)
                .wait()?
                .into_iter()
                .map(GpuReal::to_f64),
        );
        start = end;
    }
    Ok(out)
}

/// Drops the bind groups a solve cached: `pcg_gpu` allocates its vectors per call, and the
/// cached groups would keep the previous solve's alive next to the new ones.
fn release<R: GpuReal>(grp: &Group<R>) {
    grp.gmg.release_bindings();
    grp.fine.release_bindings();
}

/// What one solve did (before it becomes a [`SolveInfo`] or an error).
struct Outcome {
    iterations: u32,
    rel_residual: f64,
    converged: bool,
}

impl<R: GpuReal> GpuSolver<R> {
    /// Uploads the model and builds one `Gmg` hierarchy per constraint set (progress and
    /// cancel through `ctx`).
    pub fn new(gpu: Arc<Gpu>, model: &Model, ctx: &JobCtx) -> Result<Self, TopoptError> {
        let mut cx = ComputeCtx::new(Arc::clone(&gpu), "voxel fe");
        let prim = Primitives::new(&gpu).map_err(gpu_err)?;
        let moduli = model
            .levels
            .iter()
            .map(|l| upload(&gpu, "h8 moduli", &to_r::<R>(&l.moduli)).map(Arc::new))
            .collect::<ComputeResult<Vec<_>>>()
            .map_err(gpu_err)?;
        let last = model.levels.len() - 1;
        let s = &model.settings;
        let opts = GmgOpts {
            // The host already stopped coarsening by the CPU rule (which also caps the level
            // count); `Gmg` applies the same size rule, so it ends on the same level.
            max_coarse_dofs: u64::from(s.coarse_dofs).max(model.levels[last].dofs() as u64),
            pre_smooth: s.smoother_sweeps,
            post_smooth: s.smoother_sweeps,
            // Five fine-level vectors less (S14 GEN-03 Done-when 3: 8 M voxels in 1.5 GB).
            keep_estimate_buffers: false,
            smoother: ChebyshevOpts {
                estimate_steps: ESTIMATE_STEPS,
                ..ChebyshevOpts::default()
            },
        };
        let count = model.cons.len();
        let mut groups = Vec::with_capacity(count);
        for (g, cons) in model.cons.iter().enumerate() {
            ctx.checkpoint()?;
            let levels = model
                .levels
                .iter()
                .zip(cons)
                .zip(&moduli)
                .map(|((l, c), m)| LevelData::new(&gpu, l, c, Arc::clone(m)))
                .collect::<ComputeResult<Vec<_>>>()
                .map_err(gpu_err)?;
            let coarse = model.levels[last].assemble(&cons[last])?;
            let hier = Arc::new(Hier::new(&gpu, levels, coarse).map_err(gpu_err)?);
            let fine = Arc::new(H8Op::new(Arc::clone(&gpu), Arc::clone(&hier), 0));
            let sub = ctx.sub(g as f32 / count as f32, (g + 1) as f32 / count as f32);
            let op: Arc<dyn GridLevelOperator<R>> = fine.clone();
            let gmg = Gmg::build(&mut cx, &prim, op, &opts, &sub).map_err(gpu_err)?;
            if gmg.levels() != model.levels.len() {
                return Err(TopoptError::Gpu(format!(
                    "multigrid built {} levels, the voxel model has {}",
                    gmg.levels(),
                    model.levels.len()
                )));
            }
            groups.push(Group { hier, fine, gmg });
        }
        let n = model.levels[0].dofs() as u64;
        let cases = model
            .cases
            .iter()
            .map(|c| {
                Ok(CaseBufs {
                    b: upload(&gpu, "voxel load", &to_r::<R>(&c.load))?,
                    u: GpuVec::<R>::zeroed(&gpu, "voxel displacement", n)?,
                    adjoint: None,
                })
            })
            .collect::<ComputeResult<Vec<_>>>()
            .map_err(gpu_err)?;
        cx.submit();
        Ok(GpuSolver {
            gpu,
            cx,
            prim,
            moduli,
            groups,
            cases,
        })
    }

    /// Uploads the model's new moduli and loads, then refreshes every hierarchy
    /// (`Gmg::update`: smoother estimates, coarse refactorisation).
    pub fn set_densities(&mut self, model: &Model, ctx: &JobCtx) -> Result<(), TopoptError> {
        for (l, m) in model.levels.iter().zip(&self.moduli) {
            m.write(&self.gpu, 0, &to_r::<R>(&l.moduli));
        }
        for (c, bufs) in model.cases.iter().zip(&self.cases) {
            bufs.b.write(&self.gpu, 0, &to_r::<R>(&c.load));
        }
        // Let the uploads land and their staging go before the smoother estimates allocate.
        self.cx.finish(ctx).map_err(gpu_err)?;
        let last = model.levels.len() - 1;
        for (grp, cons) in self.groups.iter_mut().zip(&model.cons) {
            ctx.checkpoint()?;
            grp.hier
                .set_coarse(model.levels[last].assemble(&cons[last])?);
            grp.gmg.update(&mut self.cx, ctx).map_err(gpu_err)?;
        }
        Ok(())
    }

    /// Solves case `c` to `tol`, warm-started from its device displacement, and copies the
    /// solution into `model.cases[c].u`.
    pub fn solve(
        &mut self,
        model: &mut Model,
        c: usize,
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<SolveInfo, TopoptError> {
        let start = Instant::now();
        let group = model.cases[c].group;
        let mut x = std::mem::take(&mut model.cases[c].u);
        let bufs = &self.cases[c];
        let r = run(
            &self.gpu,
            &mut self.cx,
            &self.prim,
            &self.groups[group],
            model,
            group,
            (&bufs.b, &bufs.u),
            (&model.cases[c].load, &mut x),
            tol,
            ctx,
        );
        model.cases[c].u = x;
        finish(r?, tol, start)
    }

    /// Solves `A λ = rhs` (projected) with case `c`'s operator, warm-started from the case's
    /// previous adjoint; returns `λ` (unprojected; the caller projects).
    pub fn solve_adjoint(
        &mut self,
        model: &mut Model,
        c: usize,
        rhs: &[f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<Vec<f64>, TopoptError> {
        let start = Instant::now();
        let group = model.cases[c].group;
        let n = rhs.len() as u64;
        let bufs = &mut self.cases[c];
        if bufs.adjoint.is_none() {
            bufs.adjoint = Some((
                GpuVec::<R>::zeroed(&self.gpu, "voxel adjoint rhs", n).map_err(gpu_err)?,
                GpuVec::<R>::zeroed(&self.gpu, "voxel adjoint", n).map_err(gpu_err)?,
            ));
        }
        let Some((b, u)) = &bufs.adjoint else {
            return Err(TopoptError::Gpu("adjoint buffers missing".to_owned()));
        };
        b.write(&self.gpu, 0, &to_r::<R>(rhs));
        let mut x = std::mem::take(&mut model.cases[c].adjoint);
        if x.len() != rhs.len() {
            x = vec![0.0; rhs.len()];
        }
        let r = run(
            &self.gpu,
            &mut self.cx,
            &self.prim,
            &self.groups[group],
            model,
            group,
            (b, u),
            (rhs, &mut x),
            tol,
            ctx,
        );
        let out = x.clone();
        model.cases[c].adjoint = x;
        finish(r?, tol, start)?;
        Ok(out)
    }
}

fn finish(o: Outcome, tol: f64, start: Instant) -> Result<SolveInfo, TopoptError> {
    let info = SolveInfo {
        iterations: o.iterations,
        rel_residual: o.rel_residual,
        seconds: start.elapsed().as_secs_f64(),
    };
    if !o.converged {
        return Err(TopoptError::NoConvergence(format!(
            "GPU PCG stopped after {} iterations at relative residual {:.3e} (tolerance {tol:.1e})",
            info.iterations, info.rel_residual
        )));
    }
    Ok(info)
}

/// One solve of hierarchy `group`: device `(b, u)` with `u` the warm start and result, host
/// `(b, x)` the same vectors in f64 (`x` is the warm start of the refinement path and receives
/// the result on both paths).
#[allow(clippy::too_many_arguments, reason = "the pieces of one solve")]
fn run<R: GpuReal>(
    gpu: &Arc<Gpu>,
    cx: &mut ComputeCtx,
    prim: &Primitives,
    grp: &Group<R>,
    model: &Model,
    group: usize,
    dev: (&GpuVec<R>, &GpuVec<R>),
    host: (&[f64], &mut Vec<f64>),
    tol: f64,
    ctx: &JobCtx,
) -> Result<Outcome, TopoptError> {
    Model::check_tol(tol)?;
    let (b, u) = dev;
    let (bh, x) = host;
    let max_iter = model.settings.max_iter;
    if R::PRECISION == Precision::F64 || tol >= F32_DIRECT_TOL {
        let opts = PcgOpts {
            rel_tol: tol,
            max_iter,
            check_every: 1,
        };
        let s = pcg_gpu(cx, prim, grp.fine.as_ref(), &grp.gmg, b, u, &opts, ctx);
        release(grp);
        let s = s.map_err(gpu_err)?;
        *x = read(gpu, cx, u).map_err(gpu_err)?;
        return Ok(Outcome {
            iterations: s.iterations,
            rel_residual: s.rel_residual,
            converged: s.converged,
        });
    }
    // f32 with f64 refinement: residuals with the CPU reference operator.
    let op = LevelOp {
        level: &model.levels[0],
        cons: &model.cons[group][0],
    };
    let n = b.len();
    let rhs = GpuVec::<R>::zeroed(gpu, "refine residual", n).map_err(gpu_err)?;
    let dv = GpuVec::<R>::zeroed(gpu, "refine correction", n).map_err(gpu_err)?;
    let zeros = vec![R::from_f64(0.0); n as usize];
    let mut inner = |r: &[f64], d: &mut [f64], t: f64| -> ComputeResult<SolveStats> {
        rhs.write(gpu, 0, &to_r::<R>(r));
        dv.write(gpu, 0, &zeros);
        let opts = PcgOpts {
            rel_tol: t,
            max_iter,
            check_every: 1,
        };
        let s = pcg_gpu(cx, prim, grp.fine.as_ref(), &grp.gmg, &rhs, &dv, &opts, ctx)?;
        for (di, v) in d.iter_mut().zip(read(gpu, cx, &dv)?) {
            *di = v;
        }
        Ok(s)
    };
    let opts = RefineOpts {
        rel_tol: tol,
        max_outer: MAX_OUTER,
        inner_rel_tol: INNER_TOL,
    };
    let r = refine(&op, bh, x, &opts, ctx, &mut inner);
    release(grp);
    // The refined f64 iterate is the device warm start of the next solve.
    u.write(gpu, 0, &to_r::<R>(x));
    match r {
        Ok(s) => Ok(Outcome {
            iterations: s.inner_iterations,
            rel_residual: s.rel_residual,
            converged: s.converged,
        }),
        Err(ComputeError::NotConverged {
            iterations,
            residual,
        }) => Ok(Outcome {
            iterations,
            rel_residual: residual,
            converged: false,
        }),
        Err(e) => Err(gpu_err(e)),
    }
}
