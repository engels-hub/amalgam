//! The V-cycle in f64 on the CPU: the reference of the GPU cycle.

use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::{AmgHierarchy, setup};
use crate::iter::{CpuPreconditioner, chebyshev_coefficients};
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// Chebyshev–Jacobi smoother of one level.
struct Smoother {
    inv: Vec<f64>,
    coef: Vec<(f64, f64)>,
}

/// The V-cycle of an [`AmgHierarchy`] in f64 on the CPU, for
/// [`pcg_cpu`](crate::iter::pcg_cpu): the same smoother, transfers and coarse solve as
/// `Amg<R>`.
pub struct CpuAmg<'a> {
    fine: &'a SymCsr,
    h: &'a AmgHierarchy,
    smoothers: Vec<Smoother>,
}

impl std::fmt::Debug for CpuAmg<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CpuAmg")
            .field("hierarchy", self.h)
            .finish_non_exhaustive()
    }
}

impl AmgHierarchy {
    /// The CPU V-cycle for `fine`, the matrix the hierarchy was built from.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] when `fine` has another size; `InvalidMatrix` when a smoother's
    /// eigenvalue estimate fails; `Cancelled` through `ctx`.
    pub fn cpu_cycle<'a>(&'a self, fine: &'a SymCsr, ctx: &JobCtx) -> ComputeResult<CpuAmg<'a>> {
        if fine.n() != self.n {
            return Err(ComputeError::Shape(format!(
                "AMG: matrix of {} rows, hierarchy built for {}",
                fine.n(),
                self.n
            )));
        }
        let o = self.opts.smoother;
        let smoothers = (0..self.steps.len())
            .map(|l| {
                let a = if l == 0 { fine } else { &self.steps[l - 1].a };
                let diag = a.diagonal();
                let hi = setup::lambda_max(&diag, o.estimate_steps, &|x, y| a.spmv(x, y), ctx)?;
                Ok(Smoother {
                    inv: diag.iter().map(|d| 1.0 / d).collect(),
                    coef: chebyshev_coefficients(hi / o.ratio, 1.1 * hi, o.degree),
                })
            })
            .collect::<ComputeResult<_>>()?;
        Ok(CpuAmg {
            fine,
            h: self,
            smoothers,
        })
    }
}

impl CpuAmg<'_> {
    fn matrix(&self, l: usize) -> &SymCsr {
        if l == 0 {
            self.fine
        } else {
            &self.h.steps[l - 1].a
        }
    }

    fn smooth(&self, l: usize, b: &[f64], x: &mut [f64], sweeps: u32) {
        let (a, s) = (self.matrix(l), &self.smoothers[l]);
        let mut d = vec![0.0; b.len()];
        let mut q = vec![0.0; b.len()];
        for _ in 0..sweeps {
            for (k, &(c1, c2)) in s.coef.iter().enumerate() {
                a.spmv(x, &mut q);
                for i in 0..b.len() {
                    let r = c2 * s.inv[i] * (b[i] - q[i]);
                    d[i] = if k == 0 { r } else { c1 * d[i] + r };
                    x[i] += d[i];
                }
            }
        }
    }

    /// `x ≈ A_l⁻¹ b` (x is overwritten).
    fn cycle(&self, l: usize, b: &[f64], x: &mut [f64]) {
        let Some(step) = self.h.steps.get(l) else {
            x.copy_from_slice(b);
            self.h.coarse.solve_in_place(x);
            return;
        };
        x.fill(0.0);
        self.smooth(l, b, x, self.h.opts.pre_smooth);
        let mut r = vec![0.0; b.len()];
        self.matrix(l).spmv(x, &mut r);
        for (r, b) in r.iter_mut().zip(b) {
            *r = b - *r;
        }
        let p = &step.p;
        let (br, k) = (p.br, p.bc);
        let mut bc = vec![0.0; p.ncols * k];
        bc.par_chunks_mut(k).enumerate().for_each(|(j, out)| {
            for &[i, pos] in step.index.col(j) {
                let v = &p.row(i as usize).1[pos as usize * br * k..][..br * k];
                for (row, ri) in v.chunks_exact(k).zip(&r[i as usize * br..]) {
                    out.iter_mut().zip(row).for_each(|(o, v)| *o += v * ri);
                }
            }
        });
        let mut xc = vec![0.0; bc.len()];
        self.cycle(l + 1, &bc, &mut xc);
        p.spmv(&xc, &mut r);
        x.iter_mut().zip(&r).for_each(|(x, c)| *x += c);
        self.smooth(l, b, x, self.h.opts.post_smooth);
    }
}

impl CpuPreconditioner for CpuAmg<'_> {
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        self.cycle(0, r, z);
    }
}
