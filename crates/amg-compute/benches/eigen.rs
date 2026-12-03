//! CMP-04 Done-when 5 (narrowed 2026-12-03, see the S15 Refinement log): modal analysis of
//! `q1_elasticity(45, Clamped)` (273 375 DOF), 8 modes, including the factorisation, ≤ 40 s
//! (the guard). The 499 125 DOF case of the original bar (`AMG_BENCH_NODES=55`) is a recorded
//! measurement only (≈ 85 s); larger modal problems go to GPU LOBPCG (CMP-09) or the FEM-08
//! iterative route.
//!
//! One timed run: analysis (geometric nested dissection, CMP-10), Cholesky of `K − σM` at
//! σ = 0, then `lanczos` for the 8 lowest modes with the default options. Then the same
//! factorisation is reused for Done-when 6 at full size: a solve callback cancels the job as its
//! 5th solve starts and the time until `lanczos` returns is printed (and must be < 1 s). Not run
//! in CI.
//!
//! - `AMG_BENCH_NODES` (default 45): grid size; 55 for the 499 k DOF measurement.
//! - `AMG_BENCH_MODES` (default 8): modes.
//! - `AMG_BENCH_SWEEP=1`: also time `solve_many` for 1, 2, 4, 6 right-hand sides and
//!   `lanczos` with other block sizes and tolerances on the same factorisation.
//! - `AMG_STRICT_TIMING=1`: assert the 40 s bar (release build, idle machine).

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

use std::time::{Duration, Instant};

use amg_compute::ComputeError;
use amg_compute::eigen::{EigenMode, LanczosOpts, ShiftFactory, ShiftInvert, Which, lanczos};
use amg_compute::sparse::{FactorOpts, Inertia, Ordering};
use amg_compute::testprob::{Support, grid_coords, q1_elasticity};
use amg_jobs::{CancelToken, JobCtx};

fn env_u32(name: &str, default: u32) -> u32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Cancels `token` as solve call `at` starts (the worst case: a whole solve still runs).
struct CancelAfter<'a> {
    inner: &'a mut dyn ShiftInvert,
    calls: usize,
    at: usize,
    token: CancelToken,
    when: Option<Instant>,
}

impl ShiftInvert for CancelAfter<'_> {
    fn shift(&self) -> f64 {
        self.inner.shift()
    }
    fn solve(&mut self, rhs: &mut [f64]) -> amg_compute::ComputeResult<()> {
        self.solve_many(rhs, 1)
    }
    fn solve_many(&mut self, rhs: &mut [f64], nrhs: usize) -> amg_compute::ComputeResult<()> {
        self.calls += 1;
        // Worst case: the cancel arrives just as a solve starts.
        if self.calls == self.at {
            self.token.cancel();
            self.when = Some(Instant::now());
        }
        self.inner.solve_many(rhs, nrhs)?;
        Ok(())
    }
    fn inertia(&self) -> Option<Inertia> {
        self.inner.inertia()
    }
}

fn main() {
    let nodes = env_u32("AMG_BENCH_NODES", 45);
    let modes = env_u32("AMG_BENCH_MODES", 8);
    let ctx = JobCtx::detached();
    let (k, m, _) = q1_elasticity(nodes, Support::Clamped, 0.3);
    eprintln!(
        "q1_elasticity({nodes}, Clamped): {} DOF, {} stored entries, {} rayon threads",
        k.n(),
        k.nnz(),
        rayon::current_num_threads()
    );
    let opts = FactorOpts {
        ordering: Ordering::NestedDissection {
            coords: grid_coords(nodes, 3),
        },
        ..FactorOpts::default()
    };

    let t0 = Instant::now();
    let factory = ShiftFactory::new(&k, &m, &opts).unwrap();
    let t_analyse = t0.elapsed();
    let est = factory.symbolic().estimate();
    let t1 = Instant::now();
    let mut op = factory.cholesky(0.0, &ctx).unwrap();
    let t_factor = t1.elapsed();
    let t2 = Instant::now();
    let lopts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: modes });
    let res = lanczos(&k, &m, &mut op, None, &lopts, &ctx).unwrap();
    let t_eigen = t2.elapsed();
    let total = t0.elapsed();
    eprintln!(
        "factor: {:.3e} non-zeros, {:.2} GiB, {:.2e} flops",
        est.factor_nnz as f64,
        est.bytes as f64 / f64::from(1u32 << 30),
        est.flops
    );
    eprintln!(
        "analyse {:.2} s + factor {:.2} s + lanczos {:.2} s ({} solves, {} restarts, {:.3} s/solve incl. orthogonalisation) = {:.2} s",
        t_analyse.as_secs_f64(),
        t_factor.as_secs_f64(),
        t_eigen.as_secs_f64(),
        res.solves,
        res.restarts,
        t_eigen.as_secs_f64() / f64::from(res.solves.max(1)),
        total.as_secs_f64()
    );
    eprintln!("values {:?}", res.values);
    let worst = res.residuals.iter().fold(0.0f64, |a, &b| a.max(b));
    eprintln!("max residual {worst:.2e}");
    assert_eq!(res.len(), modes as usize);
    // `tol` bounds the residual of the shift-inverted operator; the residual in the original
    // pencil is larger by up to about λmax/λ (stiff high modes), the eigenvalues are not.
    assert!(worst <= 1e-6, "residuals {:?}", res.residuals);

    if std::env::var("AMG_BENCH_SWEEP").is_ok_and(|v| v == "1") {
        // Blocked solve cost.
        for nrhs in [1, 2, 4, 6] {
            let mut rhs = vec![1.0; k.n() * nrhs];
            let t = Instant::now();
            op.solve_many(&mut rhs, nrhs).unwrap();
            eprintln!("solve_many({nrhs}): {:.3} s", t.elapsed().as_secs_f64());
        }
        // Block size and tolerance against solves and time, same factorisation.
        for (block, tol) in [(1, 1e-8), (1, 1e-6), (2, 1e-10), (4, 1e-10)] {
            let mut o = lopts;
            o.block = Some(block);
            o.tol = tol;
            let t = Instant::now();
            let r = lanczos(&k, &m, &mut op, None, &o, &ctx).unwrap();
            let rel = r
                .values
                .iter()
                .zip(&res.values)
                .map(|(a, b)| ((a - b) / b).abs())
                .fold(0.0f64, f64::max);
            eprintln!(
                "block {block}, tol {tol:e}: lanczos {:.2} s, {} solves, max rel. change of the values {rel:.1e}",
                t.elapsed().as_secs_f64(),
                r.solves
            );
        }
    }

    // Done-when 6 at full size: cancel during the iterations.
    let token = CancelToken::new();
    let cctx = JobCtx::with_token(token.clone());
    let mut cancel = CancelAfter {
        inner: &mut op,
        calls: 0,
        at: 5,
        token,
        when: None,
    };
    let r = lanczos(&k, &m, &mut cancel, None, &lopts, &cctx);
    let latency = cancel.when.unwrap().elapsed();
    assert!(matches!(r, Err(ComputeError::Cancelled(_))));
    eprintln!(
        "cancel during iterations: Cancelled {:.3} s after the cancel",
        latency.as_secs_f64()
    );
    assert!(latency < Duration::from_secs(1), "{latency:?}");

    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(
            total <= Duration::from_secs(40),
            "{modes} modes took {total:?} (bar 40 s)"
        );
    }
}
