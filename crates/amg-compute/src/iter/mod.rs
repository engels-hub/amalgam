//! Iterative solvers (CMP-08; S15 Interfaces, `amg_compute::iter`; design note §7.1).
//!
//! - Operators: the CPU [`LinearOperator`] (f64) and, with feature `gpu`, [`GpuOperator<R>`]
//!   in precision `R` (f32 or f64), with [`GpuCsr<R>`] (full storage) as the stock one.
//! - Preconditioners: [`CpuPreconditioner`] ([`CpuJacobi`], [`CpuBlockJacobi3`],
//!   [`IdentityPreconditioner`]) and [`GpuPreconditioner<R>`] ([`Jacobi`], [`BlockJacobi3`],
//!   [`Chebyshev`], which is also the smoother of S13's p-multigrid and of CMP-05).
//! - Solvers: [`pcg_cpu`] and [`pcg_gpu`] are one PCG loop over a crate-private vector backend.
//!   On the GPU the scalars stay on the device and the host reads the state asynchronously
//!   every `check_every` iterations; iterations recorded after convergence do nothing, so the
//!   result and the iteration count are those of the first iteration that met the tolerance.
//!   [`refine`] is mixed-precision iterative refinement with f64 residuals on the CPU, and
//!   [`solve_gpu`] is the one place that picks the precision path ([`GpuSystem`]).
//!
//! Determinism: CPU results are bit-identical for any thread count (fixed-chunk dots, the
//! deterministic `SymCsr::spmv`); GPU results are bit-identical over runs on one device (fixed
//! reduction trees, no float atomics).

mod backend;
mod cpu;
mod refine;

#[cfg(feature = "gpu")]
pub(crate) mod gpu;

use amg_jobs::JobCtx;

use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

pub(crate) use cpu::dot as cpu_dot;
pub use cpu::{CpuBlockJacobi3, CpuJacobi, IdentityPreconditioner};
pub use refine::{RefineOpts, RefineStats, refine};

#[cfg(feature = "gpu")]
pub use gpu::{
    BlockJacobi3, Chebyshev, GpuCsr, GpuOperator, GpuPreconditioner, GpuSolveOpts, GpuSolveStats,
    GpuSystem, Jacobi, pcg_gpu, solve_gpu,
};

/// `(c1_k, c2_k)` of the Chebyshev steps on `[lo, hi]`: step 0 is `d = res / θ`, step
/// `k ≥ 1` is `d = ρ_k ρ_{k−1} d + (2ρ_k / δ) res` with `θ = (hi + lo)/2`, `δ = (hi − lo)/2`,
/// `σ = θ/δ`, `ρ_0 = 1/σ`, `ρ_k = 1/(2σ − ρ_{k−1})` (Saad, Alg. 12.1).
///
/// The GPU `Chebyshev` smoother and S14's CPU voxel multigrid (GEN-14) share these
/// coefficients (public and CPU-side since GEN-14; S15 Interface changes).
pub fn chebyshev_coefficients(lo: f64, hi: f64, degree: u32) -> Vec<(f64, f64)> {
    let theta = 0.5 * (hi + lo);
    let delta = 0.5 * (hi - lo);
    let sigma = theta / delta;
    let mut rho = 1.0 / sigma;
    let mut out = vec![(0.0, 1.0 / theta)];
    for _ in 1..degree {
        let next = 1.0 / (2.0 * sigma - rho);
        out.push((next * rho, 2.0 * next / delta));
        rho = next;
    }
    out
}

/// Options of the Chebyshev–Jacobi smoother (`Chebyshev` on the GPU, and the CPU cycle of
/// `mg::CpuAmg`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChebyshevOpts {
    /// Steps per application (applications of `A` as a smoother; `degree − 1` as a
    /// preconditioner, which starts from 0).
    pub degree: u32,
    /// The interval is `[λmax / ratio, 1.1·λmax]`.
    pub ratio: f64,
    /// Lanczos steps for the `λmax` estimate of `D⁻¹A`.
    pub estimate_steps: u32,
}

impl Default for ChebyshevOpts {
    fn default() -> Self {
        ChebyshevOpts {
            degree: 2,
            ratio: 30.0,
            estimate_steps: 10,
        }
    }
}

/// The largest eigenvalue of the symmetric tridiagonal matrix with diagonal `alpha` and
/// off-diagonal `beta` (`beta.len() + 1 == alpha.len()`).
pub(crate) fn tridiagonal_max(alpha: &[f64], beta: &[f64]) -> f64 {
    let m = alpha.len();
    let t = faer::Mat::<f64>::from_fn(m, m, |i, j| {
        if i == j {
            alpha[i]
        } else if i == j + 1 {
            beta[j]
        } else if j == i + 1 {
            beta[i]
        } else {
            0.0
        }
    });
    t.self_adjoint_eigenvalues(faer::Side::Lower)
        .map(|ev| ev.into_iter().fold(f64::MIN, f64::max))
        .unwrap_or(f64::NAN)
}

/// The next value of a splitmix64 stream in `[0, 1)`.
pub(crate) fn uniform01(state: &mut u64) -> f64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
}

/// A symmetric CPU operator in f64 (`y = A·x`).
pub trait LinearOperator: Send + Sync {
    /// Rows (= columns).
    fn dim(&self) -> usize;
    /// `y = A·x`; `y` is overwritten. Both slices have [`LinearOperator::dim`] entries.
    fn apply(&self, x: &[f64], y: &mut [f64]);
}

impl LinearOperator for SymCsr {
    fn dim(&self) -> usize {
        self.n()
    }

    fn apply(&self, x: &[f64], y: &mut [f64]) {
        self.spmv(x, y);
    }
}

/// A CPU preconditioner: `z ≈ A⁻¹ r` (symmetric positive definite for PCG).
pub trait CpuPreconditioner: Send + Sync {
    /// `z = M⁻¹ r`; `z` is overwritten.
    fn apply(&self, r: &[f64], z: &mut [f64]);
}

/// Options of [`pcg_cpu`] and [`pcg_gpu`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PcgOpts {
    /// Stop when `‖r‖ ≤ rel_tol·‖b‖` (the recursively updated residual).
    pub rel_tol: f64,
    /// Iteration limit; reaching it returns `converged: false`, not an error.
    pub max_iter: u32,
    /// GPU: iterations recorded between two (asynchronous) reads of the state. The CPU reads
    /// it after every iteration.
    pub check_every: u32,
}

impl Default for PcgOpts {
    fn default() -> Self {
        PcgOpts {
            rel_tol: 1e-6,
            max_iter: 10_000,
            check_every: 8,
        }
    }
}

/// What a PCG solve did.
#[derive(Clone, Debug, PartialEq)]
pub struct SolveStats {
    /// Iterations until the tolerance was met (or `max_iter`, or the breakdown).
    pub iterations: u32,
    /// `‖r‖ / ‖b‖` of the returned iterate (recursive residual; 0 for `b = 0`).
    pub rel_residual: f64,
    /// True when the tolerance was met. False at `max_iter`, and on a breakdown (`p·Ap ≤ 0` or
    /// `r·z ≤ 0`: the operator or the preconditioner is not positive definite).
    pub converged: bool,
    /// `(iteration, ‖r‖ / ‖b‖)` for every iteration from 0.
    pub history: Vec<(u32, f64)>,
}

/// Preconditioned conjugate gradients in f64 on the CPU. `x` holds the initial guess on entry
/// and the solution on return. Returns `converged: false` (not an error) at `max_iter`.
///
/// # Errors
/// [`ComputeError::Shape`] when the lengths of `b`, `x` and the operator differ;
/// [`ComputeError::Config`] for a negative or NaN `rel_tol`; `Cancelled` through `ctx`
/// (checked every iteration).
pub fn pcg_cpu(
    a: &dyn LinearOperator,
    m: &dyn CpuPreconditioner,
    b: &[f64],
    x: &mut [f64],
    opts: &PcgOpts,
    ctx: &JobCtx,
) -> ComputeResult<SolveStats> {
    check_lengths("pcg_cpu", a.dim(), b.len(), x.len())?;
    let mut be = cpu::CpuBackend::new(a, m, b, x, opts.rel_tol);
    let stats = backend::run_pcg(&mut be, opts, ctx)?;
    x.copy_from_slice(&be.v[backend::V::X as usize]);
    Ok(stats)
}

fn check_lengths(what: &str, n: usize, b: usize, x: usize) -> ComputeResult<()> {
    if b != n || x != n {
        return Err(ComputeError::Shape(format!(
            "{what}: operator of dimension {n}, b of {b}, x of {x}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sparse::TripletBuilder;
    use crate::testprob::{Support, q1_elasticity, q1_poisson};

    #[test]
    fn symcsr_is_an_operator() {
        let mut t = TripletBuilder::new(2);
        t.push(0, 0, 2.0);
        t.push(0, 1, 1.0);
        t.push(1, 1, 3.0);
        let a = t.build().unwrap();
        let op: &dyn LinearOperator = &a;
        let mut y = [0.0; 2];
        op.apply(&[1.0, 1.0], &mut y);
        assert_eq!(op.dim(), 2);
        assert_eq!(y.map(f64::to_bits), [3.0f64, 4.0].map(f64::to_bits));
    }

    fn residual(a: &SymCsr, b: &[f64], x: &[f64]) -> f64 {
        let mut ax = vec![0.0; b.len()];
        a.spmv(x, &mut ax);
        let r: f64 = ax.iter().zip(b).map(|(p, q)| (q - p).powi(2)).sum();
        (r / cpu::dot(b, b)).sqrt()
    }

    #[test]
    fn pcg_cpu_solves_poisson_with_every_preconditioner() {
        let (a, b) = q1_poisson(12, None);
        let job = JobCtx::detached();
        let opts = PcgOpts {
            rel_tol: 1e-10,
            ..PcgOpts::default()
        };
        let jacobi = CpuJacobi::new(&a);
        let mut its = Vec::new();
        for m in [&IdentityPreconditioner as &dyn CpuPreconditioner, &jacobi] {
            let mut x = vec![0.0; a.n()];
            let s = pcg_cpu(&a, m, &b, &mut x, &opts, &job).unwrap();
            assert!(s.converged, "{s:?}");
            assert!(s.rel_residual <= 1e-10);
            assert!(residual(&a, &b, &x) <= 1e-9, "{}", residual(&a, &b, &x));
            assert_eq!(s.history.len(), s.iterations as usize + 1);
            assert_eq!(s.history[0], (0, 1.0));
            its.push(s.iterations);
        }
        // q1_poisson keeps the boundary rows with their assembled diagonal, so Jacobi helps.
        assert!(its[1] <= its[0], "{its:?}");
    }

    #[test]
    fn pcg_cpu_block_jacobi_beats_jacobi_on_elasticity() {
        let (k, _, f) = q1_elasticity(8, Support::Clamped, 0.3);
        let job = JobCtx::detached();
        let opts = PcgOpts {
            rel_tol: 1e-8,
            ..PcgOpts::default()
        };
        let run = |m: &dyn CpuPreconditioner| {
            let mut x = vec![0.0; k.n()];
            let s = pcg_cpu(&k, m, &f, &mut x, &opts, &job).unwrap();
            assert!(s.converged && residual(&k, &f, &x) <= 1e-7, "{s:?}");
            s.iterations
        };
        let jac = run(&CpuJacobi::new(&k));
        let block = run(&CpuBlockJacobi3::new(&k).unwrap());
        assert!(block < jac, "block {block} vs Jacobi {jac}");
    }

    #[test]
    fn pcg_cpu_edge_cases() {
        let (a, b) = q1_poisson(6, None);
        let job = JobCtx::detached();
        let m = CpuJacobi::new(&a);
        // Zero right-hand side: converged at iteration 0 with x unchanged at 0.
        let mut x = vec![0.0; a.n()];
        let s = pcg_cpu(&a, &m, &vec![0.0; a.n()], &mut x, &PcgOpts::default(), &job).unwrap();
        assert!(s.converged && s.iterations == 0 && s.rel_residual == 0.0);
        // max_iter: not converged, not an error.
        let opts = PcgOpts {
            rel_tol: 1e-14,
            max_iter: 3,
            ..PcgOpts::default()
        };
        let s = pcg_cpu(&a, &m, &b, &mut x, &opts, &job).unwrap();
        assert!(!s.converged && s.iterations == 3, "{s:?}");
        // Exact initial guess: converged at 0.
        let s = pcg_cpu(
            &a,
            &m,
            &b,
            &mut x,
            &PcgOpts {
                rel_tol: 1e-14,
                ..PcgOpts::default()
            },
            &job,
        )
        .unwrap();
        let mut again = x.clone();
        let s2 = pcg_cpu(&a, &m, &b, &mut again, &PcgOpts::default(), &job).unwrap();
        assert!(s.converged && s2.converged && s2.iterations == 0, "{s2:?}");
        // Shape and config errors.
        let mut short = vec![0.0; 3];
        assert!(matches!(
            pcg_cpu(&a, &m, &b, &mut short, &PcgOpts::default(), &job),
            Err(ComputeError::Shape(_))
        ));
        let nan = PcgOpts {
            rel_tol: f64::NAN,
            ..PcgOpts::default()
        };
        assert!(matches!(
            pcg_cpu(&a, &m, &b, &mut x, &nan, &job),
            Err(ComputeError::Config(_))
        ));
    }

    #[test]
    fn pcg_cpu_reports_a_breakdown_on_an_indefinite_matrix() {
        let mut t = TripletBuilder::new(2);
        t.push(0, 0, 1.0);
        t.push(1, 1, -1.0);
        let a = t.build().unwrap();
        let mut x = vec![0.0; 2];
        let s = pcg_cpu(
            &a,
            &IdentityPreconditioner,
            &[1.0, 1.0],
            &mut x,
            &PcgOpts::default(),
            &JobCtx::detached(),
        )
        .unwrap();
        assert!(!s.converged, "{s:?}");
        assert!(x.iter().all(|v| v.is_finite()));
    }

    #[test]
    fn pcg_cpu_is_cancellable_and_deterministic() {
        let (a, b) = q1_poisson(10, None);
        let m = CpuJacobi::new(&a);
        let token = amg_jobs::CancelToken::new();
        token.cancel();
        let mut x = vec![0.0; a.n()];
        let e = pcg_cpu(
            &a,
            &m,
            &b,
            &mut x,
            &PcgOpts::default(),
            &JobCtx::with_token(token),
        )
        .unwrap_err();
        assert!(matches!(e, ComputeError::Cancelled(_)), "{e:?}");
        let solve = |threads| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .unwrap()
                .install(|| {
                    let mut x = vec![0.0; a.n()];
                    let s = pcg_cpu(&a, &m, &b, &mut x, &PcgOpts::default(), &JobCtx::detached())
                        .unwrap();
                    (
                        s.iterations,
                        x.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                    )
                })
        };
        assert_eq!(solve(1), solve(5));
    }

    #[test]
    fn tridiagonal_max_of_a_known_matrix() {
        // [[2, 1], [1, 2]] has eigenvalues 1 and 3.
        assert!((tridiagonal_max(&[2.0, 2.0], &[1.0]) - 3.0).abs() < 1e-12);
        assert!((tridiagonal_max(&[5.0], &[]) - 5.0).abs() < 1e-12);
    }
}
