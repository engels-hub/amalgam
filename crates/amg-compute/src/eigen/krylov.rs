//! One thick-restart block Lanczos run at a fixed shift (block Krylov–Schur form).
//!
//! The operator is `C = (K − σB)⁻¹·R`, self-adjoint in the `P` inner product:
//!
//! | mode | σ | R | P | θ ↔ λ |
//! |---|---|---|---|---|
//! | vibration | any | B (= M) | M | θ = 1 / (λ − σ) |
//! | buckling | 0 | B (= K_G) | K | θ = 1 / λ |
//! | buckling | ≠ 0 | K | K | θ = λ / (λ − σ) (Grimes, Lewis and Simon 1994) |
//!
//! State: a `P`-orthonormal active basis `V` (`j` columns), a pending block `Q` (`P`-orthonormal
//! to `V`), the projection `T = Vᵀ·P·C·V` and the coupling `E`, with `C·V = V·T + Q·E`. Each
//! step solves for `C·Q`, orthogonalises it twice (classical Gram–Schmidt, DGKS) against the
//! locked vectors, `V` and `Q`, and appends `Q` to `V`. A Ritz pair `(θ, V·y)` has the residual
//! norm `‖E·y‖`. A restart keeps the best Ritz vectors (`V ← V·Y`, `T ← Θ`, `E ← E·Y`), as in
//! Wu and Simon's thick restart and Stewart's Krylov–Schur. A rank-deficient new block (an
//! invariant subspace) is refilled with random vectors, so the iteration goes on until the
//! space is exhausted.

use std::time::{Duration, Instant};

use amg_jobs::JobCtx;
use faer::{Mat, Side as FaerSide};

use super::dense::{Rng, gram, mul, norm, scale, sub_mul};
use super::{EigenMode, ShiftInvert};
use crate::iter::LinearOperator;
use crate::{ComputeError, ComputeResult};

/// The pencil and its inner product.
pub(crate) struct Problem<'a> {
    pub(crate) k: &'a dyn LinearOperator,
    pub(crate) b: &'a dyn LinearOperator,
    pub(crate) mode: EigenMode,
    pub(crate) n: usize,
}

impl Problem<'_> {
    /// The inner-product matrix: M (vibration) or K (buckling).
    pub(crate) fn p(&self) -> &dyn LinearOperator {
        match self.mode {
            EigenMode::Vibration => self.b,
            EigenMode::Buckling => self.k,
        }
    }
}

/// The spectral transformation at one shift.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Transform {
    Vibration { sigma: f64 },
    BucklingInverse,
    Buckling { sigma: f64 },
}

impl Transform {
    pub(crate) fn new(mode: EigenMode, sigma: f64) -> Self {
        match mode {
            EigenMode::Vibration => Transform::Vibration { sigma },
            EigenMode::Buckling if sigma == 0.0 => Transform::BucklingInverse,
            EigenMode::Buckling => Transform::Buckling { sigma },
        }
    }

    /// λ of a Ritz value θ (±∞ for the infinite eigenvalues).
    pub(crate) fn lambda(self, theta: f64) -> f64 {
        match self {
            Transform::Vibration { sigma } => sigma + 1.0 / theta,
            Transform::BucklingInverse => 1.0 / theta,
            Transform::Buckling { sigma } => sigma * theta / (theta - 1.0),
        }
    }

    /// True when `R = P`, so the right-hand side of a step is the stored `P·q`.
    fn rhs_is_p(self) -> bool {
        !matches!(self, Transform::BucklingInverse)
    }
}

/// Which Ritz values a run converges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Side {
    /// The `count` nearest σ.
    Nearest,
    /// The `count` lowest with λ ≥ σ.
    Above,
    /// The `count` highest with λ ≤ σ.
    Below,
}

/// Converged eigenvectors from earlier runs (band search), `P`-orthonormal; runs work in their
/// `P`-orthogonal complement.
#[derive(Debug, Default)]
pub(crate) struct Locked {
    pub(crate) x: Vec<f64>,
    pub(crate) px: Vec<f64>,
    pub(crate) cols: usize,
}

impl Locked {
    pub(crate) fn push(&mut self, x: &[f64], px: &[f64]) {
        self.x.extend_from_slice(x);
        self.px.extend_from_slice(px);
        self.cols += 1;
    }
}

/// A converged Ritz pair.
#[derive(Debug)]
pub(crate) struct Pair {
    pub(crate) lambda: f64,
    pub(crate) x: Vec<f64>,
    pub(crate) px: Vec<f64>,
}

#[derive(Debug, Default)]
pub(crate) struct RunOut {
    /// The wanted pairs, all converged (fewer than `count` only when the space is exhausted).
    pub(crate) pairs: Vec<Pair>,
    /// Every Ritz value λ of the final projection (the band search places new shifts with it).
    pub(crate) ritz: Vec<f64>,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RunCfg {
    pub(crate) count: usize,
    pub(crate) subspace: usize,
    pub(crate) block: usize,
    pub(crate) tol: f64,
    pub(crate) max_restarts: u32,
    pub(crate) seed: u64,
}

/// Longest time one blocked solve call may take before the block is split (cancellation is
/// checked between calls).
const SOLVE_LATENCY: Duration = Duration::from_millis(900);

/// Counters shared by all runs of one `lanczos` call, and the blocked-solve width.
#[derive(Debug)]
pub(crate) struct Stats {
    pub(crate) solves: u32,
    pub(crate) restarts: u32,
    /// Columns per `solve_many` call; halved while a call takes longer than `SOLVE_LATENCY`.
    chunk: usize,
}

impl Default for Stats {
    fn default() -> Self {
        Self {
            solves: 0,
            restarts: 0,
            chunk: usize::MAX,
        }
    }
}

impl Stats {
    fn solve(
        &mut self,
        op: &mut dyn ShiftInvert,
        w: &mut [f64],
        n: usize,
        cols: usize,
        ctx: &JobCtx,
    ) -> ComputeResult<()> {
        let mut done = 0;
        while done < cols {
            ctx.checkpoint()?;
            let c = self.chunk.min(cols - done);
            let t0 = Instant::now();
            op.solve_many(&mut w[done * n..(done + c) * n], c)?;
            if c > 1 && t0.elapsed() > SOLVE_LATENCY {
                self.chunk = c.div_ceil(2);
            }
            done += c;
            self.solves += u32::try_from(c).unwrap_or(u32::MAX);
        }
        ctx.checkpoint()?;
        Ok(())
    }
}

/// `P`-orthonormal basis columns `[V | Q]` with `P·V`, `P·Q`.
struct Basis {
    n: usize,
    v: Vec<f64>,
    pv: Vec<f64>,
}

impl Basis {
    fn cols(&self) -> usize {
        self.v.len().checked_div(self.n).unwrap_or(0)
    }
}

/// Result of orthogonalising a block `W` against the locked vectors and a basis.
struct Orth {
    /// Coefficients against the basis, `kv × kw`.
    c: Vec<f64>,
    /// New `P`-orthonormal columns and their `P` images.
    q: Vec<f64>,
    pq: Vec<f64>,
    /// `kq × kw`: `W = basis·c + q·r` (deflated columns get a random `q` with a zero row).
    r: Vec<f64>,
    kq: usize,
}

struct Ctx<'a, 'p> {
    prob: &'a Problem<'p>,
    locked: &'a Locked,
}

impl Ctx<'_, '_> {
    /// Two (or three) classical Gram–Schmidt passes of the block `w` (`n × kw`) against the
    /// locked vectors and `basis` (`kv` columns); returns the summed basis coefficients.
    fn cgs(&self, basis: &Basis, kv: usize, w: &mut [f64], kw: usize) -> Vec<f64> {
        let n = self.prob.n;
        let l = self.locked;
        let mut c = vec![0.0; kv * kw];
        let mut prev: Vec<f64> = (0..kw).map(|q| norm(&w[q * n..(q + 1) * n])).collect();
        for pass in 0..3 {
            let cl = gram(n, &l.px, l.cols, w, kw);
            sub_mul(n, w, kw, &l.x, l.cols, &cl);
            let cv = gram(n, &basis.pv, kv, w, kw);
            sub_mul(n, w, kw, &basis.v, kv, &cv);
            for (ci, vi) in c.iter_mut().zip(&cv) {
                *ci += vi;
            }
            let now: Vec<f64> = (0..kw).map(|q| norm(&w[q * n..(q + 1) * n])).collect();
            // DGKS: a third pass only when the second one still removed a large part.
            let again = now.iter().zip(&prev).any(|(a, b)| *a < 0.5 * b);
            prev = now;
            if pass >= 1 && !again {
                break;
            }
        }
        c
    }

    /// Orthonormalises `w` (`n × kw`) against the locked vectors and `basis` (`kv` columns),
    /// then within itself in the `P` inner product (modified Gram–Schmidt, twice).
    fn orth(&self, basis: &Basis, kv: usize, mut w: Vec<f64>, kw: usize, rng: &mut Rng) -> Orth {
        let n = self.prob.n;
        let norms0: Vec<f64> = (0..kw).map(|q| norm(&w[q * n..(q + 1) * n])).collect();
        let c = self.cgs(basis, kv, &mut w, kw);
        let mut q: Vec<f64> = Vec::with_capacity(n * kw);
        let mut pq: Vec<f64> = Vec::with_capacity(n * kw);
        let mut r = vec![0.0; kw * kw];
        let mut kq = 0;
        let mut px = vec![0.0; n];
        for col in 0..kw {
            let x = &mut w[col * n..(col + 1) * n];
            for _ in 0..2 {
                let cq = gram(n, &pq, kq, x, 1);
                sub_mul(n, x, 1, &q, kq, &cq);
                for (i, ci) in cq.iter().enumerate() {
                    r[i + kw * col] += ci;
                }
            }
            if norm(x) > 1e-12 * norms0[col] {
                self.prob.p().apply(x, &mut px);
                let nrm = super::dense::dot(x, &px).sqrt();
                if nrm.is_finite() && nrm > 0.0 {
                    scale(x, 1.0 / nrm);
                    scale(&mut px, 1.0 / nrm);
                    q.extend_from_slice(x);
                    pq.extend_from_slice(&px);
                    r[kq + kw * col] = nrm;
                    kq += 1;
                    continue;
                }
            }
            // Numerically in the span already: continue with a random direction instead.
            if let Some((x, px)) = self.random_direction(basis, kv, &q, &pq, kq, rng) {
                q.extend_from_slice(&x);
                pq.extend_from_slice(&px);
                kq += 1;
            }
        }
        // `r` rows beyond `kq` are zero; keep `kq × kw`.
        let r = (0..kw)
            .flat_map(|col| r[kw * col..kw * col + kq].to_vec())
            .collect();
        Orth { c, q, pq, r, kq }
    }

    /// A random unit vector `P`-orthogonal to everything so far, or `None` when the space is
    /// exhausted.
    fn random_direction(
        &self,
        basis: &Basis,
        kv: usize,
        q: &[f64],
        pq: &[f64],
        kq: usize,
        rng: &mut Rng,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let n = self.prob.n;
        for _ in 0..3 {
            let mut x = vec![0.0; n];
            rng.fill(&mut x);
            let n0 = norm(&x);
            self.cgs(basis, kv, &mut x, 1);
            for _ in 0..2 {
                let cq = gram(n, pq, kq, &x, 1);
                sub_mul(n, &mut x, 1, q, kq, &cq);
            }
            if norm(&x) <= 1e-8 * n0 {
                continue;
            }
            let mut px = vec![0.0; n];
            self.prob.p().apply(&x, &mut px);
            let nrm = super::dense::dot(&x, &px).sqrt();
            if nrm.is_finite() && nrm > 0.0 {
                scale(&mut x, 1.0 / nrm);
                scale(&mut px, 1.0 / nrm);
                return Some((x, px));
            }
        }
        None
    }
}

/// Order of the Ritz values: the wanted group first (in priority order), then the others by
/// distance to σ. Returns `(order, wanted group size)`.
fn priority(side: Side, sigma: f64, lambda: &[f64]) -> (Vec<usize>, usize) {
    let dist = |i: usize| {
        let d = (lambda[i] - sigma).abs();
        if d.is_nan() { f64::INFINITY } else { d }
    };
    let by_dist = |a: &usize, b: &usize| dist(*a).total_cmp(&dist(*b)).then(a.cmp(b));
    let (mut group, mut rest): (Vec<usize>, Vec<usize>) = match side {
        Side::Nearest => ((0..lambda.len()).collect(), Vec::new()),
        Side::Above => (0..lambda.len()).partition(|&i| lambda[i] >= sigma),
        Side::Below => (0..lambda.len()).partition(|&i| lambda[i] <= sigma),
    };
    group.sort_by(by_dist);
    rest.sort_by(by_dist);
    let g = group.len();
    group.extend(rest);
    (group, g)
}

/// Eigen-decomposition of the symmetric `j × j` matrix `t` (column-major): ascending values,
/// eigenvectors column-major.
fn small_eig(t: &[f64], j: usize) -> ComputeResult<(Vec<f64>, Vec<f64>)> {
    let m = Mat::<f64>::from_fn(j, j, |r, c| t[r + j * c]);
    // faer's tridiagonal QR only fails to converge on non-finite input.
    let e = m
        .self_adjoint_eigen(FaerSide::Lower)
        .map_err(|_| ComputeError::NotConverged {
            iterations: 0,
            residual: f64::NAN,
        })?;
    let s = e.S().column_vector();
    let u = e.U();
    let vals = (0..j).map(|i| s[i]).collect();
    let vecs = (0..j)
        .flat_map(|c| (0..j).map(move |r| (r, c)))
        .map(|(r, c)| u[(r, c)])
        .collect();
    Ok((vals, vecs))
}

/// Runs thick-restart block Lanczos at `op`'s shift until the `cfg.count` wanted Ritz pairs
/// have `‖C·x − θ·x‖_P ≤ tol·|θ|`. `start` (optional) replaces the first random start vector.
#[allow(
    clippy::too_many_arguments,
    reason = "crate-private driver shared by the nearest, probe and band searches"
)]
pub(crate) fn run(
    prob: &Problem<'_>,
    op: &mut dyn ShiftInvert,
    locked: &Locked,
    side: Side,
    cfg: &RunCfg,
    start: Option<&[f64]>,
    stats: &mut Stats,
    ctx: &JobCtx,
) -> ComputeResult<RunOut> {
    let n = prob.n;
    let sigma = op.shift();
    let tr = Transform::new(prob.mode, sigma);
    let free = n.saturating_sub(locked.cols);
    let count = cfg.count.min(free);
    if count == 0 {
        return Ok(RunOut::default());
    }
    let p = cfg.block.clamp(1, free);
    let m = cfg.subspace.max(count + 2 * p).min(free);
    let cx = Ctx { prob, locked };
    let mut rng = Rng::new(cfg.seed);

    // Start block: random, mapped through C once in vibration mode so it lies in range(C)
    // (purges the infinite eigenvalues of a singular M; Ericsson and Ruhe 1980).
    let mut x0 = vec![0.0; n * p];
    rng.fill(&mut x0);
    if let Some(v) = start {
        x0[..n].copy_from_slice(v);
    }
    if prob.mode == EigenMode::Vibration {
        let mut rhs = vec![0.0; n * p];
        for (x, y) in x0.chunks(n).zip(rhs.chunks_mut(n)) {
            prob.b.apply(x, y);
        }
        stats.solve(op, &mut rhs, n, p, ctx)?;
        x0 = rhs;
    }
    let empty = Basis {
        n,
        v: Vec::new(),
        pv: Vec::new(),
    };
    let start = cx.orth(&empty, 0, x0, p, &mut rng);
    let mut basis = Basis {
        n,
        v: start.q,
        pv: start.pq,
    };
    let mut j = 0; // active columns; pending = basis.cols() − j
    let mut t: Vec<f64> = Vec::new(); // j × j
    let mut e: Vec<f64> = Vec::new(); // pending × j
    let mut restarts = 0u32;

    loop {
        ctx.checkpoint()?;
        let pc = basis.cols() - j;
        let (theta, y, jn, kq);
        if pc > 0 {
            // Expand: W = C·Q.
            let mut w = if tr.rhs_is_p() {
                basis.pv[j * n..(j + pc) * n].to_vec()
            } else {
                let mut w = vec![0.0; n * pc];
                for (x, y) in basis.v[j * n..].chunks(n).zip(w.chunks_mut(n)) {
                    prob.b.apply(x, y);
                }
                w
            };
            stats.solve(op, &mut w, n, pc, ctx)?;
            let kv = j + pc;
            let o = cx.orth(&basis, kv, w, pc, &mut rng);
            jn = kv;
            let mut tn = vec![0.0; jn * jn];
            for c in 0..j {
                tn[c * jn..c * jn + j].copy_from_slice(&t[c * j..(c + 1) * j]);
            }
            for q in 0..pc {
                for i in 0..j {
                    let v = 0.5 * (o.c[i + kv * q] + e[q + pc * i]);
                    tn[i + jn * (j + q)] = v;
                    tn[(j + q) + jn * i] = v;
                }
                for r in 0..pc {
                    let v = 0.5 * (o.c[(j + q) + kv * r] + o.c[(j + r) + kv * q]);
                    tn[(j + q) + jn * (j + r)] = v;
                }
            }
            t = tn;
            kq = o.kq;
            e = vec![0.0; kq * jn];
            for col in 0..pc {
                for i in 0..kq {
                    e[i + kq * (j + col)] = o.r[i + kq * col];
                }
            }
            basis.v.extend_from_slice(&o.q);
            basis.pv.extend_from_slice(&o.pq);
            j = jn;
        } else {
            jn = j;
            kq = 0;
        }
        (theta, y) = small_eig(&t, jn)?;
        let lambda: Vec<f64> = theta.iter().map(|&th| tr.lambda(th)).collect();
        let (order, group) = priority(side, sigma, &lambda);
        let want = group.min(count);
        // Residual estimates ‖E·y_i‖ for the wanted pairs.
        let resid = |i: usize| -> f64 {
            let yi = &y[i * jn..(i + 1) * jn];
            (0..kq)
                .map(|r| {
                    let s: f64 = (0..jn).map(|a| e[r + kq * a] * yi[a]).sum();
                    s * s
                })
                .sum::<f64>()
                .sqrt()
        };
        let conv = |i: usize| resid(i) <= cfg.tol * theta[i].abs();
        let nconv = order[..want].iter().filter(|&&i| conv(i)).count();
        ctx.progress_msg(
            nconv as f32 / count as f32,
            &format!("Lanczos: {nconv} of {count} eigenvalues converged"),
        );
        let exhausted = kq == 0;
        if exhausted || (want == count && nconv == count) {
            let sel = &order[..want];
            let ys: Vec<f64> = sel
                .iter()
                .flat_map(|&i| y[i * jn..(i + 1) * jn].to_vec())
                .collect();
            let xs = mul(n, &basis.v, jn, &ys, sel.len());
            let pxs = mul(n, &basis.pv, jn, &ys, sel.len());
            let pairs = sel
                .iter()
                .enumerate()
                .map(|(s, &i)| Pair {
                    lambda: lambda[i],
                    x: xs[s * n..(s + 1) * n].to_vec(),
                    px: pxs[s * n..(s + 1) * n].to_vec(),
                })
                .collect();
            stats.restarts += restarts;
            return Ok(RunOut {
                pairs,
                ritz: lambda.into_iter().filter(|l| l.is_finite()).collect(),
            });
        }
        if jn + kq > m {
            restarts += 1;
            if restarts > cfg.max_restarts {
                stats.restarts += restarts;
                let worst = order[..want]
                    .iter()
                    .map(|&i| resid(i) / theta[i].abs())
                    .fold(0.0f64, f64::max);
                return Err(ComputeError::NotConverged {
                    iterations: restarts,
                    residual: worst,
                });
            }
            let keep = (count + (m - count) / 2)
                .min(m.saturating_sub(kq))
                .max(count.min(jn))
                .min(jn);
            let sel = &order[..keep];
            let ys: Vec<f64> = sel
                .iter()
                .flat_map(|&i| y[i * jn..(i + 1) * jn].to_vec())
                .collect();
            let mut v = mul(n, &basis.v, jn, &ys, keep);
            let mut pv = mul(n, &basis.pv, jn, &ys, keep);
            v.extend_from_slice(&basis.v[jn * n..]);
            pv.extend_from_slice(&basis.pv[jn * n..]);
            basis.v = v;
            basis.pv = pv;
            t = vec![0.0; keep * keep];
            let mut en = vec![0.0; kq * keep];
            for (s, &i) in sel.iter().enumerate() {
                t[s + keep * s] = theta[i];
                for r in 0..kq {
                    en[r + kq * s] = (0..jn).map(|a| e[r + kq * a] * y[a + jn * i]).sum();
                }
            }
            e = en;
            j = keep;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transforms_invert() {
        for (mode, sigma) in [
            (EigenMode::Vibration, -2.0),
            (EigenMode::Vibration, 3.0),
            (EigenMode::Buckling, 0.0),
            (EigenMode::Buckling, 1.5),
            (EigenMode::Buckling, -0.7),
        ] {
            let tr = Transform::new(mode, sigma);
            for lambda in [-5.0, 0.25, 4.0, 100.0] {
                let theta = match tr {
                    Transform::Vibration { sigma } => 1.0 / (lambda - sigma),
                    Transform::BucklingInverse => 1.0 / lambda,
                    Transform::Buckling { sigma } => lambda / (lambda - sigma),
                };
                assert!((tr.lambda(theta) - lambda).abs() <= 1e-12 * lambda.abs());
            }
        }
    }

    #[test]
    fn priority_orders_by_side() {
        let l = [5.0, 1.0, 2.5, 3.5, -1.0];
        assert_eq!(priority(Side::Nearest, 3.0, &l), (vec![2, 3, 0, 1, 4], 5));
        assert_eq!(priority(Side::Above, 3.0, &l), (vec![3, 0, 2, 1, 4], 2));
        assert_eq!(priority(Side::Below, 3.0, &l), (vec![2, 1, 4, 3, 0], 3));
    }
}
