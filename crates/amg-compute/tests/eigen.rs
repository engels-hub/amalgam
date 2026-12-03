//! CMP-04: shift-invert Lanczos (`amg_compute::eigen`) against dense references.
//!
//! Done-when 1–4 and 6 are here; 5 (the 500 k DOF modal budget) is `benches/eigen.rs`.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::time::{Duration, Instant};

use amg_compute::ComputeError;
use amg_compute::eigen::{
    CholeskyShift, EigenMode, EigenResult, LanczosOpts, LdltShift, ShiftFactory, ShiftInvert,
    Which, lanczos,
};
use amg_compute::iter::LinearOperator;
use amg_compute::sparse::{FactorOpts, Inertia, SymCsr, TripletBuilder};
use amg_compute::testprob::{Support, q1_elasticity};
use amg_jobs::{CancelToken, JobCtx};
use faer::linalg::triangular_solve::solve_lower_triangular_in_place;
use faer::{Mat, Par, Side};

fn job() -> JobCtx {
    JobCtx::detached()
}

/// SplitMix64 for test data.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

/// A random sparse symmetric matrix, diagonally dominant with the given off-diagonal scale and
/// a random diagonal surplus in `[dlo, dhi]` (so SPD when `dlo > 0`).
fn random_sym(n: usize, per_row: usize, off: f64, dlo: f64, dhi: f64, rng: &mut Rng) -> SymCsr {
    let mut t = TripletBuilder::new(n);
    let mut rowsum = vec![0.0; n];
    for i in 0..n {
        for _ in 0..per_row {
            let j = rng.below(n);
            if j == i {
                continue;
            }
            let v = off * rng.range(-1.0, 1.0);
            t.push(i, j, v);
            rowsum[i] += v.abs();
            rowsum[j] += v.abs();
        }
    }
    for (i, s) in rowsum.iter().enumerate() {
        t.push(i, i, s + rng.range(dlo, dhi));
    }
    t.build().unwrap()
}

/// A random SPD pencil `(K, M)`: K with a spread spectrum, M well conditioned.
fn spd_pencil(n: usize, seed: u64) -> (SymCsr, SymCsr) {
    let mut rng = Rng(seed);
    let k = random_sym(n, 3, 1.0, 0.05, 20.0, &mut rng);
    let m = random_sym(n, 2, 0.1, 0.5, 1.5, &mut rng);
    (k, m)
}

fn dense(a: &SymCsr) -> Mat<f64> {
    let n = a.n();
    let mut d = Mat::<f64>::zeros(n, n);
    for i in 0..n {
        for idx in a.row_ptr()[i]..a.row_ptr()[i + 1] {
            let j = a.cols()[idx] as usize;
            d[(i, j)] = a.vals()[idx];
            d[(j, i)] = a.vals()[idx];
        }
    }
    d
}

/// Eigenvalues of `L⁻¹ A L⁻ᵀ` with `P = L·Lᵀ` (dense symmetric-definite reduction): the
/// eigenvalues of `A x = ν P x`, ascending.
fn dense_reduced(a: Mat<f64>, p: Mat<f64>) -> Vec<f64> {
    let l = p.llt(Side::Lower).expect("SPD").L().to_owned();
    let mut x = a;
    solve_lower_triangular_in_place(l.as_ref(), x.as_mut(), Par::rayon(0));
    let mut y = x.transpose().to_owned();
    solve_lower_triangular_in_place(l.as_ref(), y.as_mut(), Par::rayon(0));
    let mut ev = y.self_adjoint_eigenvalues(Side::Lower).unwrap();
    ev.sort_by(f64::total_cmp);
    ev
}

/// All eigenvalues of `K φ = λ M φ` (M SPD), ascending.
fn dense_vibration(k: &SymCsr, m: &SymCsr) -> Vec<f64> {
    dense_reduced(dense(k), dense(m))
}

/// All finite eigenvalues of `K φ = λ K_G φ` (K SPD), ascending.
fn dense_buckling(k: &SymCsr, kg: &SymCsr) -> Vec<f64> {
    let nu = dense_reduced(dense(kg), dense(k));
    let max = nu.iter().fold(0.0f64, |a, v| a.max(v.abs()));
    let mut l: Vec<f64> = nu
        .into_iter()
        .filter(|v| v.abs() > 1e-13 * max)
        .map(|v| 1.0 / v)
        .collect();
    l.sort_by(f64::total_cmp);
    l
}

/// The `count` values of `all` nearest σ, ascending.
fn nearest(all: &[f64], sigma: f64, count: usize) -> Vec<f64> {
    let mut v = all.to_vec();
    v.sort_by(|a, b| (a - sigma).abs().total_cmp(&(b - sigma).abs()));
    v.truncate(count);
    v.sort_by(f64::total_cmp);
    v
}

/// `max_ij |(ΦᵀPΦ − I)_ij|` summed per row (∞-norm).
fn orthonormality(res: &EigenResult, p: &dyn LinearOperator) -> f64 {
    let n = p.dim();
    let k = res.len();
    let mut pv = vec![0.0; n * k];
    for i in 0..k {
        p.apply(res.vector(i), &mut pv[i * n..(i + 1) * n]);
    }
    (0..k)
        .map(|i| {
            (0..k)
                .map(|j| {
                    let d: f64 = res
                        .vector(i)
                        .iter()
                        .zip(&pv[j * n..(j + 1) * n])
                        .map(|(a, b)| a * b)
                        .sum();
                    (d - if i == j { 1.0 } else { 0.0 }).abs()
                })
                .sum::<f64>()
        })
        .fold(0.0, f64::max)
}

fn assert_values(got: &[f64], want: &[f64], rel: f64, what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: count {got:?} vs {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!(
            (g - w).abs() <= rel * w.abs(),
            "{what}: {g} vs dense {w} (rel {:.2e})\n got  {got:?}\n want {want:?}",
            (g - w).abs() / w.abs()
        );
    }
}

/// σ halfway between dense eigenvalues `i` and `i + 1`, moved so the `count` nearest are
/// unambiguous.
fn interior_shift(all: &[f64], i: usize, count: usize) -> f64 {
    let mut sigma = 0.5 * (all[i] + all[i + 1]);
    for _ in 0..20 {
        let mut d: Vec<f64> = all.iter().map(|v| (v - sigma).abs()).collect();
        d.sort_by(f64::total_cmp);
        if d[count] - d[count - 1] > 1e-6 * d[count] {
            break;
        }
        sigma += 0.1 * (all[i + 1] - all[i]);
    }
    sigma
}

/// Done-when 1 for pencils `first..first + 10`.
fn nearest_on_random_pencils(first: u64) {
    for case in first..first + 10 {
        // Sizes spread over 60..3000, every tenth case at 3 000.
        let n = if case % 10 == 9 {
            3000
        } else {
            60 + (case as usize * 613) % 2400
        };
        let (k, m) = spd_pencil(n, 1000 + case);
        let all = dense_vibration(&k, &m);
        let count = 10;
        let interior = case % 2 == 1;
        let (sigma, mut op): (f64, Box<dyn ShiftInvert>) = if interior {
            let sigma = interior_shift(&all, n / 3, count);
            let op = LdltShift::new(&k, &m, sigma, &FactorOpts::default(), &job()).unwrap();
            (sigma, Box::new(op))
        } else {
            let sigma = all[0] - 0.5 * (all[1] - all[0]).max(1e-3);
            let op = CholeskyShift::new(&k, &m, sigma, &FactorOpts::default(), &job()).unwrap();
            (sigma, Box::new(op))
        };
        let opts = LanczosOpts::new(
            EigenMode::Vibration,
            Which::Nearest {
                count: count as u32,
            },
        );
        let res = lanczos(&k, &m, op.as_mut(), None, &opts, &job()).unwrap();
        let what = format!("case {case}, n {n}, sigma {sigma}");
        assert_values(&res.values, &nearest(&all, sigma, count), 1e-10, &what);
        let orth = orthonormality(&res, &m);
        assert!(orth <= 1e-10, "{what}: ‖ΦᵀMΦ − I‖∞ = {orth:e}");
        assert!(
            res.residuals.iter().all(|&r| r <= 1e-9),
            "{what}: residuals {:?}",
            res.residuals
        );
        eprintln!(
            "{what}: solves {}, restarts {}, max residual {:.1e}, orth {orth:.1e}",
            res.solves,
            res.restarts,
            res.residuals.iter().fold(0.0f64, |a, &b| a.max(b))
        );
    }
}

#[test]
fn nearest_matches_dense_pencils_00_09() {
    nearest_on_random_pencils(0);
}

#[test]
fn nearest_matches_dense_pencils_10_19() {
    nearest_on_random_pencils(10);
}

#[test]
fn nearest_matches_dense_pencils_20_29() {
    nearest_on_random_pencils(20);
}

#[test]
fn nearest_matches_dense_pencils_30_39() {
    nearest_on_random_pencils(30);
}

#[test]
fn nearest_matches_dense_pencils_40_49() {
    nearest_on_random_pencils(40);
}

/// Dense reference for the free-free cube, block-diagonalised by its three mirror planes.
///
/// With `m` even no node lies on a mirror plane, so the 8 parity sectors (even/odd under each
/// mirror) have `n / 8` DOFs each. Mirror `a` maps node index `i_a → m − 1 − i_a` and flips the
/// sign of displacement component `a`. Sector basis vectors (orthonormal) are
/// `Σ_g χ_s(g)·(±1)·e_{g(d)} / √8` over the 8 group elements `g`; `Qᵀ K Q` is block diagonal.
fn cube_sector_eigenvalues(k: &SymCsr, mm: &SymCsr, m: usize) -> Vec<f64> {
    let h = m / 2;
    let size = 3 * h * h * h;
    // DOF → (sector-basis index, group element bits).
    let map = |d: usize| {
        let (p, c) = (d / 3, d % 3);
        let idx = [p % m, (p / m) % m, p / (m * m)];
        let mut rep = [0; 3];
        let mut g = 0;
        for a in 0..3 {
            if idx[a] >= h {
                rep[a] = m - 1 - idx[a];
                g |= 1 << a;
            } else {
                rep[a] = idx[a];
            }
        }
        (c + 3 * (rep[0] + h * (rep[1] + h * rep[2])), g, c)
    };
    // Coefficient of a DOF in sector `s`.
    let coef = |s: usize, g: usize, c: usize| {
        let parity = (s & g).count_ones() + ((g >> c) & 1) as u32;
        if parity.is_multiple_of(2) { 1.0 } else { -1.0 }
    };
    // Mirror symmetry of K and M (else the sector reduction would drop couplings).
    for a in [k, mm] {
        let scale = a.vals().iter().fold(0.0f64, |s, v| s.max(v.abs()));
        for r in 0..a.n() {
            for idx in a.row_ptr()[r]..a.row_ptr()[r + 1] {
                let col = a.cols()[idx] as usize;
                for axis in 0..3 {
                    let mirror = |d: usize| {
                        let (p, c) = (d / 3, d % 3);
                        let mut ix = [p % m, (p / m) % m, p / (m * m)];
                        ix[axis] = m - 1 - ix[axis];
                        let sign = if c == axis { -1.0 } else { 1.0 };
                        (3 * (ix[0] + m * (ix[1] + m * ix[2])) + c, sign)
                    };
                    let ((r2, s1), (c2, s2)) = (mirror(r), mirror(col));
                    let v = a.vals()[idx];
                    let w = a.get(r2, c2) * s1 * s2;
                    assert!((v - w).abs() <= 1e-12 * scale, "not mirror symmetric");
                }
            }
        }
    }
    let mut all = Vec::with_capacity(k.n());
    for s in 0..8 {
        let reduce = |a: &SymCsr| {
            let mut d = Mat::<f64>::zeros(size, size);
            for r in 0..a.n() {
                let (ir, gr, cr) = map(r);
                for idx in a.row_ptr()[r]..a.row_ptr()[r + 1] {
                    let col = a.cols()[idx] as usize;
                    let (ic, gc, cc) = map(col);
                    let v = a.vals()[idx] * coef(s, gr, cr) * coef(s, gc, cc) / 8.0;
                    d[(ir, ic)] += v;
                    if r != col {
                        d[(ic, ir)] += v;
                    }
                }
            }
            d
        };
        all.extend(dense_reduced(reduce(k), reduce(mm)));
    }
    all.sort_by(f64::total_cmp);
    all
}

/// Done-when 2: free-free `q1_elasticity(20, Free)`, σ < 0.
#[test]
fn free_free_cube_has_six_rigid_modes() {
    let m = 20;
    let (k, mm, _) = q1_elasticity(m as u32, Support::Free, 0.3);
    let all = cube_sector_eigenvalues(&k, &mm, m);
    let sigma = -0.05 * all[6];
    let mut op = CholeskyShift::new(&k, &mm, sigma, &FactorOpts::default(), &job()).unwrap();
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 10 });
    let res = lanczos(&k, &mm, &mut op, None, &opts, &job()).unwrap();
    eprintln!(
        "free-free n {}: values {:?}, solves {}, restarts {}, dense lowest 10 {:?}",
        k.n(),
        res.values,
        res.solves,
        res.restarts,
        &all[..10]
    );
    let l7 = res.values[6];
    let rigid = res.values.iter().filter(|v| v.abs() <= 1e-8 * l7).count();
    assert_eq!(rigid, 6, "values {:?}", res.values);
    assert!(res.values[..6].iter().all(|v| v.abs() <= 1e-8 * l7));
    assert_values(&res.values[6..], &all[6..10], 1e-9, "elastic modes 7-10");
    let orth = orthonormality(&res, &mm);
    assert!(orth <= 1e-10, "‖ΦᵀMΦ − I‖∞ = {orth:e}");
}

/// Band boundaries halfway between dense eigenvalues `i − 1, i` and `j, j + 1`.
fn band_between(all: &[f64], i: usize, j: usize) -> (f64, f64) {
    let lo = if i == 0 {
        all[0] - 1.0
    } else {
        0.5 * (all[i - 1] + all[i])
    };
    (lo, 0.5 * (all[j] + all[j + 1]))
}

fn band_case(k: &SymCsr, m: &SymCsr, all: &[f64], i: usize, j: usize, max: u32, what: &str) {
    let (lo, hi) = band_between(all, i, j);
    let factory = ShiftFactory::new(k, m, &FactorOpts::default()).unwrap();
    let mut op = factory.ldlt(lo, &job()).unwrap();
    let mut reshift = factory.reshift(&job());
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Band { lo, hi, max });
    let res = lanczos(k, m, &mut op, Some(&mut reshift), &opts, &job()).unwrap();
    let inside = &all[i..=j];
    let want = &inside[..inside.len().min(max as usize)];
    assert_values(&res.values, want, 1e-10, what);
    assert!(res.sturm_checked, "{what}: not Sturm checked");
    assert_eq!(res.band_count, Some(inside.len() as u32), "{what}");
    assert_eq!(res.truncated, inside.len() > max as usize, "{what}");
    let orth = orthonormality(&res, m);
    assert!(orth <= 1e-10, "{what}: orth {orth:e}");
    eprintln!(
        "{what}: {} values, solves {}, restarts {}",
        res.len(),
        res.solves,
        res.restarts
    );
}

/// Done-when 3: band mode on 20 pencils.
#[test]
fn band_finds_every_eigenvalue_on_20_pencils() {
    for case in 0..20u64 {
        let n = 80 + (case as usize * 271) % 1400;
        let (k, m) = spd_pencil(n, 5000 + case);
        let all = dense_vibration(&k, &m);
        // 1..=30 values, from the bottom or the interior of the spectrum.
        let width = 1 + (case as usize * 7) % 30;
        let i = if case % 3 == 0 {
            0
        } else {
            n / 4 + case as usize
        };
        let j = (i + width - 1).min(n - 2);
        band_case(
            &k,
            &m,
            &all,
            i,
            j,
            1000,
            &format!("band case {case}, n {n}"),
        );
    }
}

/// Done-when 3: more than `max` values in the band.
#[test]
fn band_with_more_than_max_values_returns_the_lowest() {
    let n = 600;
    let (k, m) = spd_pencil(n, 77);
    let all = dense_vibration(&k, &m);
    band_case(&k, &m, &all, 100, 159, 12, "truncated band");
}

/// Two uncoupled copies of a pencil: every eigenvalue is double. The band search must find
/// both copies (the Sturm count sees them).
#[test]
fn band_finds_double_eigenvalues() {
    let half = 300;
    let (k1, m1) = spd_pencil(half, 99);
    let double = |a: &SymCsr| {
        let mut t = TripletBuilder::new(2 * half);
        for r in 0..half {
            for idx in a.row_ptr()[r]..a.row_ptr()[r + 1] {
                let c = a.cols()[idx] as usize;
                t.push(r, c, a.vals()[idx]);
                t.push(r + half, c + half, a.vals()[idx]);
            }
        }
        t.build().unwrap()
    };
    let (k, m) = (double(&k1), double(&m1));
    let one = dense_vibration(&k1, &m1);
    let mut all: Vec<f64> = one.iter().flat_map(|&v| [v, v]).collect();
    all.sort_by(f64::total_cmp);
    // Values 40..=55 of `one`, twice each.
    let (lo, hi) = (0.5 * (one[39] + one[40]), 0.5 * (one[55] + one[56]));
    let factory = ShiftFactory::new(&k, &m, &FactorOpts::default()).unwrap();
    let mut op = factory.ldlt(lo, &job()).unwrap();
    let mut reshift = factory.reshift(&job());
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Band { lo, hi, max: 1000 });
    let res = lanczos(&k, &m, &mut op, Some(&mut reshift), &opts, &job()).unwrap();
    assert!(res.sturm_checked);
    assert_values(&res.values, &all[80..112], 1e-10, "double band");
}

/// Without `reshift` the band is searched from `op` alone and not Sturm checked.
#[test]
fn band_without_reshift_is_unchecked() {
    let n = 300;
    let (k, m) = spd_pencil(n, 31);
    let all = dense_vibration(&k, &m);
    let (lo, hi) = band_between(&all, 20, 27);
    let mut op = LdltShift::new(&k, &m, 0.5 * (lo + hi), &FactorOpts::default(), &job()).unwrap();
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Band { lo, hi, max: 100 });
    let res = lanczos(&k, &m, &mut op, None, &opts, &job()).unwrap();
    assert!(!res.sturm_checked);
    assert_eq!(res.band_count, None);
    assert_values(&res.values, &all[20..=27], 1e-10, "unchecked band");
}

/// `K = Pᵀ diag(k) P`, `K_G = Pᵀ diag(g) P` with a sparse unit lower-triangular `P`: the
/// buckling eigenvalues are exactly `k_i / g_i` (∞ where `g_i = 0`).
fn known_buckling(n: usize, seed: u64) -> (SymCsr, SymCsr, Vec<f64>) {
    let mut rng = Rng(seed);
    // P rows: (column, value) with the unit diagonal.
    let rows: Vec<Vec<(usize, f64)>> = (0..n)
        .map(|i| {
            let mut r = vec![(i, 1.0)];
            for d in [1, 2, 5] {
                if i >= d && rng.unit() < 0.7 {
                    r.push((i - d, rng.range(-0.5, 0.5)));
                }
            }
            r
        })
        .collect();
    let kd: Vec<f64> = (0..n).map(|_| rng.range(1.0, 10.0)).collect();
    let gd: Vec<f64> = (0..n)
        .map(|i| {
            if i % 7 == 3 {
                0.0
            } else {
                rng.range(-1.0, 1.0)
            }
        })
        .collect();
    let congruence = |d: &[f64]| {
        let mut t = TripletBuilder::new(n);
        for (i, r) in rows.iter().enumerate() {
            for &(a, pa) in r {
                for &(b, pb) in r {
                    if a <= b {
                        t.push(a, b, pa * d[i] * pb);
                    }
                }
            }
        }
        t.build().unwrap()
    };
    let mut known: Vec<f64> = kd
        .iter()
        .zip(&gd)
        .filter(|(_, g)| **g != 0.0)
        .map(|(k, g)| k / g)
        .collect();
    known.sort_by(f64::total_cmp);
    (congruence(&kd), congruence(&gd), known)
}

/// Done-when 4: buckling mode on pencils with known eigenvalues (indefinite K_G).
#[test]
fn buckling_matches_known_eigenvalues() {
    for (n, seed) in [(400, 1), (1500, 2), (3000, 3)] {
        let (k, kg, known) = known_buckling(n, seed);
        // σ = 0 (Cholesky of K) and σ inside the positive spectrum (LBLᵀ).
        let pos: Vec<f64> = known.iter().copied().filter(|&l| l > 0.0).collect();
        let sigma_in = interior_shift(&known, known.len() - pos.len() + 20, 8);
        for sigma in [0.0, sigma_in] {
            let mut op: Box<dyn ShiftInvert> = if sigma == 0.0 {
                Box::new(CholeskyShift::new(&k, &kg, 0.0, &FactorOpts::default(), &job()).unwrap())
            } else {
                Box::new(LdltShift::new(&k, &kg, sigma, &FactorOpts::default(), &job()).unwrap())
            };
            let opts = LanczosOpts::new(EigenMode::Buckling, Which::Nearest { count: 8 });
            let res = lanczos(&k, &kg, op.as_mut(), None, &opts, &job()).unwrap();
            let what = format!("buckling n {n}, sigma {sigma}");
            assert_values(&res.values, &nearest(&known, sigma, 8), 1e-9, &what);
            let orth = orthonormality(&res, &k);
            assert!(orth <= 1e-10, "{what}: ‖ΦᵀKΦ − I‖∞ = {orth:e}");
            eprintln!("{what}: solves {}, restarts {}", res.solves, res.restarts);
        }
    }
}

/// Buckling on random pencils (K SPD, K_G indefinite) against dense, Nearest and Band.
#[test]
fn buckling_matches_dense_on_random_pencils() {
    for case in 0..4u64 {
        let n = 300 + 400 * case as usize;
        let mut rng = Rng(7000 + case);
        let k = random_sym(n, 3, 1.0, 0.5, 10.0, &mut rng);
        let kg = random_sym(n, 2, 0.5, -3.0, 3.0, &mut rng);
        let all = dense_buckling(&k, &kg);
        let what = format!("random buckling {case}, n {n}");
        let mut op = CholeskyShift::new(&k, &kg, 0.0, &FactorOpts::default(), &job()).unwrap();
        let opts = LanczosOpts::new(EigenMode::Buckling, Which::Nearest { count: 6 });
        let res = lanczos(&k, &kg, &mut op, None, &opts, &job()).unwrap();
        assert_values(&res.values, &nearest(&all, 0.0, 6), 1e-9, &what);
        // Band of the first 10 positive load factors, Sturm checked.
        let first = all.iter().position(|&l| l > 0.0).unwrap();
        let (lo, hi) = (0.5 * all[first], 0.5 * (all[first + 9] + all[first + 10]));
        let factory = ShiftFactory::new(&k, &kg, &FactorOpts::default()).unwrap();
        let mut op = factory.ldlt(lo, &job()).unwrap();
        let mut reshift = factory.reshift(&job());
        let opts = LanczosOpts::new(EigenMode::Buckling, Which::Band { lo, hi, max: 100 });
        let res = lanczos(&k, &kg, &mut op, Some(&mut reshift), &opts, &job()).unwrap();
        assert!(res.sturm_checked, "{what}");
        assert_values(&res.values, &all[first..first + 10], 1e-9, &what);
    }
}

/// A [`ShiftInvert`] that cancels `token` as its `at`-th solve call starts and records when.
struct CancelAt<S> {
    inner: S,
    calls: usize,
    at: usize,
    token: CancelToken,
    when: Option<Instant>,
}

impl<S: ShiftInvert> ShiftInvert for CancelAt<S> {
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

/// Done-when 6: cancel during the iterations returns `Cancelled` within 1 s.
#[test]
fn cancel_during_iterations_returns_quickly() {
    let (k, m, _) = q1_elasticity(24, Support::Clamped, 0.3);
    let token = CancelToken::new();
    let ctx = JobCtx::with_token(token.clone());
    let inner = CholeskyShift::new(&k, &m, 0.0, &FactorOpts::default(), &job()).unwrap();
    let mut op = CancelAt {
        inner,
        calls: 0,
        at: 3,
        token,
        when: None,
    };
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 30 });
    let res = lanczos(&k, &m, &mut op, None, &opts, &ctx);
    let latency = op.when.expect("cancelled during iterations").elapsed();
    assert!(matches!(res, Err(ComputeError::Cancelled(_))), "{res:?}");
    eprintln!("cancel latency during iterations: {latency:?}");
    assert!(latency < Duration::from_secs(1), "{latency:?}");
}

/// Done-when 6: a cancel that arrives while a band re-shift factorises is honoured as soon as
/// the factorisation ends.
#[test]
fn cancel_during_a_reshift_factorisation_returns_after_it() {
    let (k, m, _) = q1_elasticity(16, Support::Clamped, 0.3);
    let token = CancelToken::new();
    let ctx = JobCtx::with_token(token.clone());
    let factory = ShiftFactory::new(&k, &m, &FactorOpts::default()).unwrap();
    let mut op = factory.ldlt(0.0, &job()).unwrap();
    let factored = Arc::new(AtomicBool::new(false));
    let mut ended: Option<Instant> = None;
    let mut calls = 0;
    let res = {
        let mut reshift = |sigma: f64| -> amg_compute::ComputeResult<Box<dyn ShiftInvert>> {
            calls += 1;
            // The cancel arrives while this (uncancellable) factorisation runs.
            let f = factory.ldlt(sigma, &job())?;
            if calls == 2 {
                token.cancel();
                factored.store(true, AtomicOrdering::SeqCst);
                ended = Some(Instant::now());
            }
            Ok(Box::new(f))
        };
        let opts = LanczosOpts::new(
            EigenMode::Vibration,
            Which::Band {
                lo: 0.0,
                hi: 1e3,
                max: 40,
            },
        );
        lanczos(&k, &m, &mut op, Some(&mut reshift), &opts, &ctx)
    };
    assert!(factored.load(AtomicOrdering::SeqCst));
    let latency = ended.unwrap().elapsed();
    assert!(matches!(res, Err(ComputeError::Cancelled(_))), "{res:?}");
    eprintln!("cancel latency after a factorisation: {latency:?}");
    assert!(latency < Duration::from_secs(1), "{latency:?}");
}

#[test]
fn results_are_bit_identical_over_runs() {
    let (k, m) = spd_pencil(2000, 4242);
    let run = || {
        let mut op = CholeskyShift::new(&k, &m, 0.0, &FactorOpts::default(), &job()).unwrap();
        let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 12 });
        let r = lanczos(&k, &m, &mut op, None, &opts, &job()).unwrap();
        r.values
            .iter()
            .chain(&r.vectors)
            .map(|v| v.to_bits())
            .collect::<Vec<_>>()
    };
    assert_eq!(run(), run());
}

#[test]
fn tiny_pencils_and_invalid_input() {
    // The whole space: every eigenvalue, exactly.
    let (k, m) = spd_pencil(9, 3);
    let all = dense_vibration(&k, &m);
    let mut op = CholeskyShift::new(&k, &m, -1.0, &FactorOpts::default(), &job()).unwrap();
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 9 });
    let res = lanczos(&k, &m, &mut op, None, &opts, &job()).unwrap();
    assert_values(&res.values, &all, 1e-10, "whole space");
    // Zero requested.
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 0 });
    assert!(
        lanczos(&k, &m, &mut op, None, &opts, &job())
            .unwrap()
            .is_empty()
    );
    // Too many requested.
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 10 });
    assert!(matches!(
        lanczos(&k, &m, &mut op, None, &opts, &job()),
        Err(ComputeError::Shape(_))
    ));
    // Mismatched sizes.
    let (k2, _) = spd_pencil(10, 3);
    let opts = LanczosOpts::new(EigenMode::Vibration, Which::Nearest { count: 2 });
    assert!(matches!(
        lanczos(&k2, &m, &mut op, None, &opts, &job()),
        Err(ComputeError::Shape(_))
    ));
    assert!(matches!(
        CholeskyShift::new(&k2, &m, 0.0, &FactorOpts::default(), &job()),
        Err(ComputeError::Shape(_))
    ));
    // Inverted band.
    let opts = LanczosOpts::new(
        EigenMode::Vibration,
        Which::Band {
            lo: 2.0,
            hi: 1.0,
            max: 5,
        },
    );
    assert!(matches!(
        lanczos(&k, &m, &mut op, None, &opts, &job()),
        Err(ComputeError::Shape(_))
    ));
    // Cholesky above the first eigenvalue fails; LBLᵀ at an exact eigenvalue of a diagonal
    // pencil reports a singular shift.
    assert!(matches!(
        CholeskyShift::new(&k, &m, all[3], &FactorOpts::default(), &job()),
        Err(ComputeError::NotPositiveDefinite { .. })
    ));
    let mut t = TripletBuilder::new(3);
    for i in 0..3 {
        t.push(i, i, (i + 1) as f64);
    }
    let d = t.build().unwrap();
    let mut t = TripletBuilder::new(3);
    for i in 0..3 {
        t.push(i, i, 1.0);
    }
    let id = t.build().unwrap();
    assert!(matches!(
        LdltShift::new(&d, &id, 2.0, &FactorOpts::default(), &job()),
        Err(ComputeError::Singular { .. })
    ));
}

/// The Sturm count of a vibration pencil from `LdltShift::inertia`.
#[test]
fn ldlt_shift_inertia_counts_eigenvalues_below_the_shift() {
    let (k, m) = spd_pencil(200, 8);
    let all = dense_vibration(&k, &m);
    let factory = ShiftFactory::new(&k, &m, &FactorOpts::default()).unwrap();
    for i in [0, 5, 77, 199] {
        let tau = if i == 199 {
            all[199] + 1.0
        } else {
            0.5 * (all[i] + all[i + 1])
        };
        let below = all.iter().filter(|&&v| v < tau).count();
        assert_eq!(
            factory
                .ldlt(tau, &job())
                .unwrap()
                .inertia()
                .unwrap()
                .negative,
            below
        );
    }
}
