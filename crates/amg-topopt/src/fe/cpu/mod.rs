//! The CPU f64 reference backend of [`VoxelFe`](super::VoxelFe) (GEN-14, note §5).
//!
//! The host [`Model`] holds the levels, constraints and load cases (shared with the GPU
//! backend); each distinct constraint set gets its own multigrid [`Hierarchy`](mg::Hierarchy)
//! (smoothers, coarse factorisation). Solves run CMP-08's [`pcg_cpu`] with one V-cycle as the
//! preconditioner. Everything is deterministic: node-wise gathers, fixed-chunk dot products
//! and a sequential coarse factorisation, so the results are bit-identical for any rayon
//! thread count.

pub(crate) mod level;
pub(crate) mod mg;

use std::time::Instant;

use amg_compute::ComputeError;
use amg_compute::iter::{PcgOpts, pcg_cpu};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use self::mg::{Hierarchy, LevelOp, Vcycle};
use super::model::Model;
use super::{FeSettings, SolveInfo, VoxelMaterial};
use crate::TopoptError;
use crate::bc::VoxelCase;
use crate::grid::DesignGrid;

/// Entries per task of the dot products (sums of fixed chunks in order: thread-count
/// independent, like amg-compute's CPU PCG).
const CHUNK: usize = 4096;

/// `a·b`, bit-identical for any thread count.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    let partials: Vec<f64> = a
        .par_chunks(CHUNK)
        .zip(b.par_chunks(CHUNK))
        .map(|(x, y)| x.iter().zip(y).map(|(p, q)| p * q).sum::<f64>())
        .collect();
    partials.iter().sum()
}

/// Maps an amg-compute error.
pub(crate) fn compute_err(e: ComputeError) -> TopoptError {
    match e {
        ComputeError::Cancelled(_) => TopoptError::Cancelled,
        e => TopoptError::NoConvergence(e.to_string()),
    }
}

/// The CPU voxel model.
pub(crate) struct CpuFe {
    pub model: Model,
    groups: Vec<Hierarchy>,
}

impl CpuFe {
    pub fn new(
        g: &DesignGrid,
        m: VoxelMaterial,
        cases: &[VoxelCase],
        s: &FeSettings,
        penal: f64,
        ctx: &JobCtx,
    ) -> Result<CpuFe, TopoptError> {
        let model = Model::new(g, m, cases, s, penal, ctx)?;
        let count = model.cons.len();
        let mut groups = Vec::with_capacity(count);
        for (i, cons) in model.cons.iter().enumerate() {
            ctx.progress_msg(
                0.2 + 0.8 * i as f32 / count as f32,
                "voxel model: multigrid hierarchy",
            );
            groups.push(Hierarchy::new(&model.levels, cons, ctx)?);
        }
        ctx.progress_msg(1.0, "voxel model ready");
        Ok(CpuFe { model, groups })
    }

    pub fn set_densities(&mut self, xbar: &[f32], penal: f64) -> Result<(), TopoptError> {
        self.model.set_densities(xbar, penal)?;
        let ctx = JobCtx::detached();
        for (h, cons) in self.groups.iter_mut().zip(&self.model.cons) {
            h.update(&self.model.levels, cons, &ctx)?;
        }
        Ok(())
    }

    /// PCG with the case's V-cycle; `x` is the warm start and the result.
    fn pcg(
        &self,
        group: usize,
        b: &[f64],
        x: &mut [f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<SolveInfo, TopoptError> {
        Model::check_tol(tol)?;
        let start = Instant::now();
        let h = &self.groups[group];
        let cons = &self.model.cons[group];
        let op = LevelOp {
            level: &self.model.levels[0],
            cons: &cons[0],
        };
        let pre = Vcycle {
            levels: &self.model.levels,
            cons,
            hierarchy: h,
            sweeps: self.model.settings.smoother_sweeps,
        };
        let opts = PcgOpts {
            rel_tol: tol,
            max_iter: self.model.settings.max_iter,
            check_every: 1,
        };
        let stats = pcg_cpu(&op, &pre, b, x, &opts, ctx).map_err(compute_err)?;
        let info = SolveInfo {
            iterations: stats.iterations,
            rel_residual: stats.rel_residual,
            seconds: start.elapsed().as_secs_f64(),
        };
        if !stats.converged {
            return Err(TopoptError::NoConvergence(format!(
                "PCG stopped after {} iterations at relative residual {:.3e} (tolerance {tol:.1e})",
                info.iterations, info.rel_residual
            )));
        }
        Ok(info)
    }

    pub fn solve(&mut self, c: usize, tol: f64, ctx: &JobCtx) -> Result<SolveInfo, TopoptError> {
        self.model.check_case(c)?;
        let case = &mut self.model.cases[c];
        let mut u = std::mem::take(&mut case.u);
        let group = case.group;
        let load = std::mem::take(&mut case.load);
        let r = self.pcg(group, &load, &mut u, tol, ctx);
        let case = &mut self.model.cases[c];
        case.u = u;
        case.load = load;
        r.map_err(|e| match e {
            TopoptError::NoConvergence(m) => {
                TopoptError::NoConvergence(format!("load case `{}`: {m}", case.name))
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
        let n = b.len();
        let group = self.model.cases[c].group;
        let mut x = std::mem::take(&mut self.model.cases[c].adjoint);
        if x.len() != n {
            x = vec![0.0; n];
        }
        let r = self.pcg(group, &b, &mut x, tol, ctx);
        let out = self.model.projected(group, &x);
        self.model.cases[c].adjoint = x;
        r.map(|_| out)
    }

    /// Rows of the coarse factorisation of case `c`'s hierarchy.
    pub fn coarse_dofs(&self, c: usize) -> Option<usize> {
        self.model
            .cases
            .get(c)
            .map(|k| self.groups[k.group].coarse_dofs())
    }
}
