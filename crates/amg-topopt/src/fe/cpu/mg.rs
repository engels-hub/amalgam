//! The CPU geometric-multigrid V-cycle (note §5.3), the f64 twin of CMP-05's `Gmg`: the same
//! Chebyshev–Jacobi smoother (degree 2 on `[λmax/30, 1.1·λmax]`, λmax from 10 Lanczos steps on
//! `D^{-1/2} A D^{-1/2}` from the same start vector, coefficients from
//! [`amg_compute::iter::chebyshev_coefficients`]), the same cycle (first pre-smoothing sweep
//! from zero, `sweeps` down and up), trilinear transfers masked by the constraint projectors,
//! and the coarsest level solved by a CMP-03 Cholesky factorisation.

use std::sync::{Arc, Mutex, PoisonError};

use amg_compute::iter::{CpuPreconditioner, LinearOperator, chebyshev_coefficients};
use amg_compute::sparse::{Cholesky, FactorOpts, SymCsr, SymbolicFactor};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::level::{Cons, Level, prolong_add, restrict};
use super::{compute_err, dot};
use crate::TopoptError;

/// Chebyshev degree (CMP-05 `ChebyshevOpts::default`).
pub(crate) const CHEB_DEGREE: u32 = 2;
/// The smoothing interval is `[λmax / CHEB_RATIO, 1.1·λmax]`.
pub(crate) const CHEB_RATIO: f64 = 30.0;
/// Lanczos steps of the λmax estimate.
pub(crate) const CHEB_ESTIMATE_STEPS: u32 = 10;

/// Chebyshev–Jacobi smoother of one level.
pub(crate) struct Smoother {
    inv: Vec<f64>,
    coef: Vec<(f64, f64)>,
}

/// The fine operator of a level with its constraints, as an amg-compute `LinearOperator`.
pub(crate) struct LevelOp<'a> {
    pub level: &'a Level,
    pub cons: &'a Cons,
}

impl LinearOperator for LevelOp<'_> {
    fn dim(&self) -> usize {
        self.level.dofs()
    }

    fn apply(&self, x: &[f64], y: &mut [f64]) {
        self.level.apply(self.cons, x, y);
    }
}

impl Smoother {
    /// Inverse diagonal, λmax estimate and coefficients for `A` of `level` under `cons`.
    fn new(level: &Level, cons: &Cons, ctx: &JobCtx) -> Result<Smoother, TopoptError> {
        let diag = level.diagonal(cons);
        let inv: Vec<f64> = diag
            .par_iter()
            .map(|&d| if d != 0.0 { 1.0 / d } else { 0.0 })
            .collect();
        let lambda_max = lambda_max(level, cons, &diag, CHEB_ESTIMATE_STEPS, ctx)?;
        if lambda_max <= 0.0 || !lambda_max.is_finite() {
            return Err(TopoptError::NoConvergence(format!(
                "multigrid smoother: λmax(D⁻¹A) estimate {lambda_max} is not positive"
            )));
        }
        let coef = chebyshev_coefficients(lambda_max / CHEB_RATIO, 1.1 * lambda_max, CHEB_DEGREE);
        Ok(Smoother { inv, coef })
    }

    /// One step `k`: `res = rhs − q` (or `rhs`), `d = c1_k d + c2_k D⁻¹ res`, `x = d` or
    /// `x += d` (CMP-08's `CHEB_STEP` kernel, element by element).
    fn step(
        &self,
        k: usize,
        rhs: &[f64],
        q: Option<&[f64]>,
        d: &mut [f64],
        x: &mut [f64],
        assign: bool,
    ) {
        let (c1, c2) = self.coef[k];
        x.par_iter_mut()
            .zip(d.par_iter_mut())
            .enumerate()
            .for_each(|(i, (x, d))| {
                let res = match q {
                    Some(q) => rhs[i] - q[i],
                    None => rhs[i],
                };
                let mut dn = c2 * self.inv[i] * res;
                if k > 0 {
                    dn += c1 * *d;
                }
                *d = dn;
                if assign {
                    *x = dn;
                } else {
                    *x += dn;
                }
            });
    }

    /// `z = p(D⁻¹A) D⁻¹ r`: the smoother from `z = 0` (`degree − 1` applications of `A`).
    fn apply(&self, op: &LevelOp<'_>, r: &[f64], z: &mut [f64], q: &mut [f64], d: &mut [f64]) {
        self.step(0, r, None, d, z, true);
        for k in 1..self.coef.len() {
            op.apply(z, q);
            self.step(k, r, Some(q), d, z, false);
        }
    }

    /// `sweeps` smoothing sweeps on `x` for `A x = b`.
    #[allow(clippy::too_many_arguments, reason = "the vectors of one sweep")]
    fn smooth(
        &self,
        op: &LevelOp<'_>,
        b: &[f64],
        x: &mut [f64],
        sweeps: u32,
        q: &mut [f64],
        d: &mut [f64],
    ) {
        for _ in 0..sweeps {
            for k in 0..self.coef.len() {
                op.apply(x, q);
                self.step(k, b, Some(q), d, x, false);
            }
        }
    }
}

/// `λmax(D⁻¹A)` by `steps` Lanczos steps on `D^{-1/2} A D^{-1/2}` without reorthogonalisation,
/// from the splitmix64 start vector in `[0.5, 1.5)` CMP-05's GPU estimate uses.
fn lambda_max(
    level: &Level,
    cons: &Cons,
    diag: &[f64],
    steps: u32,
    ctx: &JobCtx,
) -> Result<f64, TopoptError> {
    let n = diag.len();
    let dis: Vec<f64> = diag
        .par_iter()
        .map(|&d| if d > 0.0 { 1.0 / d.sqrt() } else { 0.0 })
        .collect();
    let mut state = 0x5eed_cafe_f00d_u64;
    let mut v: Vec<f64> = (0..n)
        .map(|_| {
            state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            0.5 + ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
        })
        .collect();
    let norm = dot(&v, &v).sqrt();
    v.par_iter_mut().for_each(|x| *x /= norm);
    let mut prev = vec![0.0; n];
    let mut u = vec![0.0; n];
    let mut w = vec![0.0; n];
    let mut alpha = Vec::new();
    let mut beta: Vec<f64> = Vec::new();
    for _ in 0..steps {
        ctx.checkpoint()?;
        u.par_iter_mut()
            .zip(&dis)
            .zip(&v)
            .for_each(|((u, s), v)| *u = s * v);
        level.apply(cons, &u, &mut w);
        w.par_iter_mut().zip(&dis).for_each(|(w, s)| *w *= s);
        let al = dot(&w, &v);
        alpha.push(al);
        let b_prev = beta.last().copied().unwrap_or(0.0);
        w.par_iter_mut()
            .zip(&v)
            .zip(&prev)
            .for_each(|((w, v), p)| *w = *w - al * v - b_prev * p);
        let b = dot(&w, &w).sqrt();
        if b.is_nan() || b <= 1e-10 * al.abs() {
            break;
        }
        beta.push(b);
        std::mem::swap(&mut prev, &mut v);
        v.par_iter_mut().zip(&w).for_each(|(v, w)| *v = w / b);
    }
    beta.truncate(alpha.len().saturating_sub(1));
    Ok(tridiagonal_max(&alpha, &beta))
}

/// Largest eigenvalue of the symmetric tridiagonal matrix (`alpha` diagonal, `beta`
/// off-diagonal) by Sturm-sequence bisection on the Gershgorin interval.
pub(crate) fn tridiagonal_max(alpha: &[f64], beta: &[f64]) -> f64 {
    let m = alpha.len();
    if m == 0 {
        return 0.0;
    }
    let off = |i: usize| -> f64 {
        let l = if i > 0 { beta[i - 1].abs() } else { 0.0 };
        let r = if i < beta.len() { beta[i].abs() } else { 0.0 };
        l + r
    };
    let mut lo = (0..m)
        .map(|i| alpha[i] - off(i))
        .fold(f64::INFINITY, f64::min);
    let mut hi = (0..m)
        .map(|i| alpha[i] + off(i))
        .fold(f64::NEG_INFINITY, f64::max);
    // Number of eigenvalues below x.
    let below = |x: f64| -> usize {
        let mut count = 0;
        let mut q = 1.0;
        for i in 0..m {
            let b2 = if i > 0 {
                beta[i - 1] * beta[i - 1]
            } else {
                0.0
            };
            q = alpha[i] - x - if i > 0 { b2 / q } else { 0.0 };
            if q == 0.0 {
                q = -f64::EPSILON * (x.abs() + 1.0);
            }
            if q < 0.0 {
                count += 1;
            }
        }
        count
    };
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if mid <= lo || mid >= hi {
            break;
        }
        if below(mid) == m {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

/// Work vectors of one level of the cycle.
#[derive(Default)]
struct LevelWork {
    ax: Vec<f64>,
    q: Vec<f64>,
    d: Vec<f64>,
    /// Right-hand side and solution of a coarse level (unused on the fine level).
    rhs: Vec<f64>,
    sol: Vec<f64>,
}

/// The coarsest level's factorisation.
struct Coarse {
    chol: Cholesky,
    matrix: SymCsr,
}

/// The multigrid hierarchy of one constraint set: constraints per level, smoothers of all but
/// the coarsest level, and the coarse factorisation.
pub(crate) struct Hierarchy {
    pub cons: Vec<Cons>,
    smoothers: Vec<Smoother>,
    coarse: Coarse,
    work: Mutex<Vec<LevelWork>>,
}

/// Coarse factorisation options: nested dissection on the node positions, sequential, so the
/// factor is the same for any thread count.
fn factor_opts(level: &Level) -> FactorOpts {
    let [nx, ny, nz] = level.nodes;
    let mut coords = Vec::with_capacity(nx * ny * nz);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                coords.push([i as f64, j as f64, k as f64]);
            }
        }
    }
    FactorOpts {
        threads: Some(1),
        ..FactorOpts::for_mesh(&coords, 3)
    }
}

fn factor(sym: &Arc<SymbolicFactor>, a: &SymCsr, ctx: &JobCtx) -> Result<Cholesky, TopoptError> {
    Cholesky::factor(sym, a, ctx).map_err(|e| match e {
        amg_compute::ComputeError::NotPositiveDefinite { .. } => TopoptError::NoConvergence(
            "the coarse voxel model is singular: the constraints do not stop every rigid-body \
             motion"
                .to_owned(),
        ),
        e => compute_err(e),
    })
}

impl Hierarchy {
    /// Builds the hierarchy for `levels` with fine constraints `fine`.
    pub fn new(levels: &[Level], fine: Cons, ctx: &JobCtx) -> Result<Hierarchy, TopoptError> {
        let mut cons = vec![fine];
        for l in 1..levels.len() {
            cons.push(cons[l - 1].coarsen(&levels[l - 1], &levels[l]));
        }
        let last = levels.len() - 1;
        let smoothers = (0..last)
            .map(|l| Smoother::new(&levels[l], &cons[l], ctx))
            .collect::<Result<Vec<_>, _>>()?;
        let matrix = levels[last].assemble(&cons[last])?;
        let sym =
            SymbolicFactor::analyze(&matrix, &factor_opts(&levels[last])).map_err(compute_err)?;
        let chol = factor(&sym, &matrix, ctx)?;
        let work = levels
            .iter()
            .enumerate()
            .map(|(l, lv)| {
                let n = lv.dofs();
                let z = || vec![0.0; n];
                LevelWork {
                    ax: if l < last { z() } else { Vec::new() },
                    q: if l < last { z() } else { Vec::new() },
                    d: if l < last { z() } else { Vec::new() },
                    rhs: if l > 0 { z() } else { Vec::new() },
                    sol: if l > 0 { z() } else { Vec::new() },
                }
            })
            .collect();
        Ok(Hierarchy {
            cons,
            smoothers,
            coarse: Coarse { chol, matrix },
            work: Mutex::new(work),
        })
    }

    /// Refreshes the smoothers and refactors the coarsest level after the moduli of `levels`
    /// changed (same symbolic analysis: the pattern depends on the constraints only).
    pub fn update(&mut self, levels: &[Level], ctx: &JobCtx) -> Result<(), TopoptError> {
        let last = levels.len() - 1;
        for ((s, level), cons) in self.smoothers.iter_mut().zip(levels).zip(&self.cons) {
            *s = Smoother::new(level, cons, ctx)?;
        }
        let matrix = levels[last].assemble(&self.cons[last])?;
        let sym = Arc::clone(self.coarse.chol.symbolic());
        debug_assert!(matrix.same_pattern(&self.coarse.matrix));
        self.coarse.chol = factor(&sym, &matrix, ctx)?;
        self.coarse.matrix = matrix;
        Ok(())
    }

    /// Coarse-level size (rows) of the factorisation.
    pub fn coarse_dofs(&self) -> usize {
        self.coarse.matrix.n()
    }
}

/// The V-cycle of a hierarchy as an amg-compute `CpuPreconditioner` (one V-cycle from zero).
pub(crate) struct Vcycle<'a> {
    pub levels: &'a [Level],
    pub hierarchy: &'a Hierarchy,
    pub sweeps: u32,
}

impl Vcycle<'_> {
    fn cycle(&self, l: usize, b: &[f64], x: &mut [f64], work: &mut [LevelWork]) {
        let h = self.hierarchy;
        if l + 1 == self.levels.len() {
            x.copy_from_slice(b);
            h.coarse.chol.solve_in_place(x);
            return;
        }
        // One work entry per level by construction.
        let Some((w, rest)) = work.split_first_mut() else {
            return;
        };
        let op = LevelOp {
            level: &self.levels[l],
            cons: &h.cons[l],
        };
        let s = &h.smoothers[l];
        if self.sweeps == 0 {
            x.fill(0.0);
        } else {
            s.apply(&op, b, x, &mut w.q, &mut w.d);
            s.smooth(&op, b, x, self.sweeps - 1, &mut w.q, &mut w.d);
        }
        op.apply(x, &mut w.ax);
        w.ax.par_iter_mut().zip(b).for_each(|(a, b)| *a = b - *a);
        let next = &mut rest[0];
        restrict(
            &self.levels[l],
            &h.cons[l],
            &self.levels[l + 1],
            &h.cons[l + 1],
            &w.ax,
            &mut next.rhs,
        );
        let rhs = std::mem::take(&mut next.rhs);
        let mut sol = std::mem::take(&mut next.sol);
        self.cycle(l + 1, &rhs, &mut sol, rest);
        prolong_add(
            &self.levels[l],
            &h.cons[l],
            &self.levels[l + 1],
            &h.cons[l + 1],
            &sol,
            x,
        );
        rest[0].rhs = rhs;
        rest[0].sol = sol;
        s.smooth(&op, b, x, self.sweeps, &mut w.q, &mut w.d);
    }
}

impl CpuPreconditioner for Vcycle<'_> {
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        let mut work = self
            .hierarchy
            .work
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        self.cycle(0, r, z, &mut work);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tridiagonal_max_matches_known_spectra() {
        // [[2, 1], [1, 2]]: eigenvalues 1 and 3.
        assert!((tridiagonal_max(&[2.0, 2.0], &[1.0]) - 3.0).abs() < 1e-12);
        // 1D Laplacian of size 5: 2 − 2 cos(kπ/6), max 2 + √3.
        let lap = tridiagonal_max(&[2.0; 5], &[-1.0; 4]);
        assert!((lap - (2.0 + 3f64.sqrt())).abs() < 1e-12, "{lap}");
        assert!((tridiagonal_max(&[4.5], &[]) - 4.5).abs() < 1e-12);
    }
}
