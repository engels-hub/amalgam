//! GEN-04 Done-when 1: `amg_topopt::mma` reproduces Svanberg's documented test problems to
//! 1e-4 of the published optimum.
//!
//! 1. The cantilever beam of five hollow square segments, Svanberg (1987) §5.1: minimise
//!    `0.0624 Σ x_j` s.t. `61/x1³ + 37/x2³ + 19/x3³ + 7/x4³ + 1/x5³ ≤ 1`. Published optimum
//!    `x = (6.016, 5.309, 4.494, 3.502, 2.153)`, `f = 1.340`.
//! 2. The toy problem of Svanberg's 2007 notes ("MMA and GCMMA – two methods for nonlinear
//!    optimization", §"a toy problem"): minimise `x1² + x2² + x3²` s.t.
//!    `(x1 − 5)² + (x2 − 2)² + (x3 − 1)² ≤ 9`, `(x1 − 3)² + (x2 − 4)² + (x3 − 3)² ≤ 9`,
//!    `0 ≤ x ≤ 5`, from `(4, 3, 2)`. Published optimum `x = (2.0175, 1.7800, 1.2375)`,
//!    both constraints active.
//!
//! The published values carry 4–5 significant digits, so the objective is checked to 1e-4
//! relative against them and, for the digits beyond, against the same optima solved to
//! 1e-15 with SciPy SLSQP (values below, `tests/golden/topopt/ref/README.md`).

#![allow(clippy::unwrap_used, reason = "test code")]

use amg_topopt::mma::{Mma, MmaSettings};

/// Runs MMA until the largest step is below 1e-10 (at most `max` iterations).
fn run(
    x: &mut [f64],
    lo: &[f64],
    hi: &[f64],
    m: usize,
    max: u32,
    eval: impl Fn(&[f64]) -> (f64, Vec<f64>, Vec<f64>, Vec<Vec<f64>>),
) -> u32 {
    let mut mma = Mma::new(x.len(), m, MmaSettings::default());
    for it in 1..=max {
        let (f0, df0, g, dg) = eval(x);
        let old = x.to_vec();
        let dgr: Vec<&[f64]> = dg.iter().map(Vec::as_slice).collect();
        mma.update(x, f0, &df0, &g, &dgr, lo, hi);
        let step = x
            .iter()
            .zip(&old)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        if step < 1e-10 {
            return it;
        }
    }
    max
}

#[test]
fn done_when_1_svanberg_1987_cantilever_beam() {
    const C1: f64 = 0.0624;
    const K: [f64; 5] = [61.0, 37.0, 19.0, 7.0, 1.0];
    let eval = |x: &[f64]| {
        let f0 = C1 * x.iter().sum::<f64>();
        let g = K.iter().zip(x).map(|(k, x)| k / x.powi(3)).sum::<f64>() - 1.0;
        let dg: Vec<f64> = K.iter().zip(x).map(|(k, x)| -3.0 * k / x.powi(4)).collect();
        (f0, vec![C1; 5], vec![g], vec![dg])
    };
    let mut x = [5.0; 5];
    let iters = run(&mut x, &[1.0; 5], &[10.0; 5], 1, 500, eval);
    let (f, _, g, _) = eval(&x);
    eprintln!(
        "beam: {iters} iterations, x = {x:?}, f = {f:.10}, g = {:.3e}",
        g[0]
    );
    let published = ([6.016, 5.309, 4.494, 3.502, 2.153], 1.340);
    let precise = (
        [
            6.016_015_91,
            5.309_173_86,
            4.494_329_60,
            3.501_474_95,
            2.152_665_31,
        ],
        1.339_956_360_6,
    );
    assert!(g[0] <= 1e-6, "feasible: {}", g[0]);
    assert!(((f - published.1) / published.1).abs() < 1e-4, "f = {f}");
    assert!(
        ((f - precise.1) / precise.1).abs() < 1e-4,
        "f = {f} vs {}",
        precise.1
    );
    for (j, ((xj, pub_j), pre_j)) in x.iter().zip(published.0).zip(precise.0).enumerate() {
        // Published x to 4 digits: within half a unit of the last digit plus 1e-4 relative.
        assert!((xj - pub_j).abs() <= 5e-4 + 1e-4 * pub_j, "x{j} = {xj}");
        assert!(((xj - pre_j) / pre_j).abs() < 1e-4, "x{j} = {xj}");
    }
}

#[test]
fn done_when_1_svanberg_2007_toy_problem() {
    let eval = |x: &[f64]| {
        let f0 = x.iter().map(|v| v * v).sum::<f64>();
        let df0: Vec<f64> = x.iter().map(|v| 2.0 * v).collect();
        let c1 = [5.0, 2.0, 1.0];
        let c2 = [3.0, 4.0, 3.0];
        let g = |c: [f64; 3]| (0..3).map(|j| (x[j] - c[j]).powi(2)).sum::<f64>() - 9.0;
        let dg = |c: [f64; 3]| (0..3).map(|j| 2.0 * (x[j] - c[j])).collect::<Vec<_>>();
        (f0, df0, vec![g(c1), g(c2)], vec![dg(c1), dg(c2)])
    };
    let mut x = [4.0, 3.0, 2.0];
    let iters = run(&mut x, &[0.0; 3], &[5.0; 3], 2, 500, eval);
    let (f, _, g, _) = eval(&x);
    eprintln!("toy: {iters} iterations, x = {x:?}, f = {f:.10}, g = {g:?}");
    let published = [2.0175, 1.7800, 1.2375];
    let precise = ([2.017_518_59, 1.780_011_44, 1.237_507_15], 8.770_245_902_8);
    assert!(g.iter().all(|g| *g <= 1e-6), "feasible: {g:?}");
    assert!(
        g.iter().all(|g| *g > -1e-4),
        "both constraints active: {g:?}"
    );
    assert!(((f - precise.1) / precise.1).abs() < 1e-4, "f = {f}");
    let f_pub: f64 = published.iter().map(|v| v * v).sum();
    assert!(
        ((f - f_pub) / f_pub).abs() < 1e-4,
        "f = {f} vs published {f_pub}"
    );
    for j in 0..3 {
        assert!(
            ((x[j] - published[j]) / published[j]).abs() < 1e-4,
            "x{j} = {}",
            x[j]
        );
        assert!(
            ((x[j] - precise.0[j]) / precise.0[j]).abs() < 1e-4,
            "x{j} = {}",
            x[j]
        );
    }
}

/// Bounds are respected and two runs are bit-identical.
#[test]
fn mma_is_deterministic_and_in_bounds() {
    let eval = |x: &[f64]| {
        // Scaled like a topology objective: f0 = O(1), gradients O(1/n).
        let nf = x.len() as f64;
        let f0: f64 = x.iter().map(|v| (v - 0.7).powi(2)).sum::<f64>() / nf;
        let df0: Vec<f64> = x.iter().map(|v| 2.0 * (v - 0.7) / nf).collect();
        let s: f64 = x.iter().sum();
        (
            f0,
            df0,
            vec![s / x.len() as f64 - 0.3],
            vec![vec![1.0 / x.len() as f64; x.len()]],
        )
    };
    let n = 5_000;
    let lo = vec![0.0; n];
    let hi = vec![1.0; n];
    let go = || {
        let mut x: Vec<f64> = (0..n).map(|i| (i % 97) as f64 / 97.0).collect();
        let mut mma = Mma::new(n, 1, MmaSettings::default());
        for _ in 0..30 {
            let (f0, df0, g, dg) = eval(&x);
            mma.update(&mut x, f0, &df0, &g, &[&dg[0]], &lo, &hi);
            assert!(x.iter().all(|v| (0.0..=1.0).contains(v)));
        }
        x
    };
    let t = std::time::Instant::now();
    let a = go();
    eprintln!(
        "30 MMA updates, n = {n}: {:.3} s",
        t.elapsed().as_secs_f64()
    );
    let b = rayon::ThreadPoolBuilder::new()
        .num_threads(3)
        .build()
        .unwrap()
        .install(go);
    assert!(a.iter().zip(&b).all(|(a, b)| a.to_bits() == b.to_bits()));
    // Optimum of the separable problem: mean 0.3 → every x = 0.3.
    assert!(a.iter().all(|v| (v - 0.3).abs() < 1e-4), "{}", a[0]);
}
