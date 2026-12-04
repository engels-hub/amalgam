//! Mixed-precision iterative refinement (design note §2.1; Carson–Higham).

use amg_jobs::JobCtx;

use super::cpu::dot;
use super::{LinearOperator, SolveStats, check_lengths};
use crate::{ComputeError, ComputeResult};

/// The inner solve of each step targets this fraction of the reduction still needed, so the
/// last step does not stop just above the outer tolerance (the f64 residual of the update
/// differs slightly from the inner solver's recursive residual).
pub(crate) const SAFETY: f64 = 0.5;

/// Options of [`refine`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RefineOpts {
    /// Stop when the f64 residual `‖b − A·x‖ ≤ rel_tol·‖b‖`.
    pub rel_tol: f64,
    /// Outer steps (inner solves) at most; reaching it returns `converged: false`.
    pub max_outer: u32,
    /// Relative tolerance of each inner solve. A step never asks for more than the remaining
    /// reduction (times a safety factor of ½): `max(inner_rel_tol, ½·rel_tol·‖b‖ / ‖r‖)`.
    pub inner_rel_tol: f64,
}

impl Default for RefineOpts {
    fn default() -> Self {
        RefineOpts {
            rel_tol: 1e-8,
            max_outer: 20,
            inner_rel_tol: 1e-4,
        }
    }
}

/// What [`refine`] did.
#[derive(Clone, Debug, PartialEq)]
pub struct RefineStats {
    /// Outer steps, i.e. inner solves.
    pub outer: u32,
    /// Inner iterations over all steps.
    pub inner_iterations: u32,
    /// `‖b − A·x‖ / ‖b‖` in f64 on the CPU (0 for `b = 0`).
    pub rel_residual: f64,
    /// True when `rel_residual ≤ rel_tol`.
    pub converged: bool,
}

/// Mixed-precision iterative refinement: `r = b − A·x` in f64 (CPU), `inner(r) ≈ A⁻¹ r` (any
/// precision, typically `pcg_gpu`), `x += d` in f64. `x` holds the initial guess on entry.
///
/// `inner(r, d, tol)` gets `r` scaled to unit norm (so an f32 inner solve never sees tiny
/// values), `d` zeroed, and its relative tolerance; it overwrites `d`.
///
/// # Errors
/// [`ComputeError::NotConverged`] (`iterations` = outer steps) when a step does not decrease
/// the residual; [`ComputeError::Shape`] for mismatched lengths; `Cancelled` through `ctx`
/// (checked before each step); and whatever `inner` returns.
#[allow(clippy::type_complexity, reason = "the S15 interface")]
pub fn refine(
    a: &dyn LinearOperator,
    b: &[f64],
    x: &mut [f64],
    opts: &RefineOpts,
    ctx: &JobCtx,
    inner: &mut dyn FnMut(&[f64], &mut [f64], f64) -> ComputeResult<SolveStats>,
) -> ComputeResult<RefineStats> {
    check_lengths("refine", a.dim(), b.len(), x.len())?;
    let n = b.len();
    let b_norm = dot(b, b).sqrt();
    if b_norm == 0.0 {
        // The solution of A·x = 0 is 0.
        x.fill(0.0);
        return Ok(RefineStats {
            outer: 0,
            inner_iterations: 0,
            rel_residual: 0.0,
            converged: true,
        });
    }
    let mut r = vec![0.0; n];
    let mut d = vec![0.0; n];
    let residual = |x: &[f64], r: &mut [f64]| {
        a.apply(x, r);
        for (ri, bi) in r.iter_mut().zip(b) {
            *ri = bi - *ri;
        }
        dot(r, r).sqrt()
    };
    let mut r_norm = residual(x, &mut r);
    let mut stats = RefineStats {
        outer: 0,
        inner_iterations: 0,
        rel_residual: r_norm / b_norm,
        converged: false,
    };
    loop {
        if stats.rel_residual <= opts.rel_tol {
            stats.converged = true;
            return Ok(stats);
        }
        if stats.outer >= opts.max_outer {
            return Ok(stats);
        }
        ctx.checkpoint()?;
        let inner_tol = opts
            .inner_rel_tol
            .max(SAFETY * opts.rel_tol / stats.rel_residual)
            .min(1.0);
        let scale = 1.0 / r_norm;
        r.iter_mut().for_each(|v| *v *= scale);
        d.fill(0.0);
        let s = inner(&r, &mut d, inner_tol)?;
        stats.inner_iterations += s.iterations;
        stats.outer += 1;
        for (xi, di) in x.iter_mut().zip(&d) {
            *xi += r_norm * di;
        }
        let new_norm = residual(x, &mut r);
        let rel = new_norm / b_norm;
        ctx.progress_msg(
            (rel.ln() / opts.rel_tol.max(1e-300).ln()).clamp(0.0, 1.0) as f32,
            &format!("refinement step {}: residual {rel:.2e}", stats.outer),
        );
        if rel.is_nan() || rel >= stats.rel_residual {
            return Err(ComputeError::NotConverged {
                iterations: stats.outer,
                residual: rel,
            });
        }
        stats.rel_residual = rel;
        r_norm = new_norm;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iter::{CpuJacobi, PcgOpts, pcg_cpu};
    use crate::testprob::q1_poisson;

    #[test]
    fn refine_with_a_loose_inner_solver_reaches_the_tolerance() {
        let (a, b) = q1_poisson(10, None);
        let m = CpuJacobi::new(&a);
        let job = JobCtx::detached();
        let mut x = vec![0.0; a.n()];
        let mut tols = Vec::new();
        let s = refine(
            &a,
            &b,
            &mut x,
            &RefineOpts {
                rel_tol: 1e-12,
                max_outer: 20,
                inner_rel_tol: 1e-3,
            },
            &job,
            &mut |r, d, tol| {
                tols.push(tol);
                let opts = PcgOpts {
                    rel_tol: tol,
                    ..PcgOpts::default()
                };
                pcg_cpu(&a, &m, r, d, &opts, &job)
            },
        )
        .unwrap();
        assert!(s.converged && s.rel_residual <= 1e-12, "{s:?}");
        assert!((4..=6).contains(&s.outer), "{s:?} {tols:?}");
        assert_eq!(tols.len(), s.outer as usize);
        assert!(tols.iter().all(|&t| t >= 1e-3));
    }

    #[test]
    fn refine_errors_when_the_residual_stops_decreasing() {
        let (a, b) = q1_poisson(6, None);
        let mut x = vec![0.0; a.n()];
        let e = refine(
            &a,
            &b,
            &mut x,
            &RefineOpts::default(),
            &JobCtx::detached(),
            &mut |_, d, _| {
                d.fill(0.0);
                Ok(SolveStats {
                    iterations: 1,
                    rel_residual: 1.0,
                    converged: false,
                    history: Vec::new(),
                })
            },
        )
        .unwrap_err();
        assert!(
            matches!(e, ComputeError::NotConverged { iterations: 1, .. }),
            "{e:?}"
        );
    }

    #[test]
    fn refine_of_a_zero_rhs_is_zero() {
        let (a, _) = q1_poisson(4, None);
        let mut x = vec![1.0; a.n()];
        let s = refine(
            &a,
            &vec![0.0; a.n()],
            &mut x,
            &RefineOpts::default(),
            &JobCtx::detached(),
            &mut |_, _, _| unreachable!(),
        )
        .unwrap();
        assert!(s.converged && s.outer == 0 && x.iter().all(|&v| v == 0.0));
    }
}
