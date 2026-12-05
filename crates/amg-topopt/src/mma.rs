//! The method of moving asymptotes (note §6.3): Svanberg, "The method of moving asymptotes —
//! a new method for structural optimization", IJNME 24 (1987), with the asymptote rules, the
//! artificial variables and the primal-dual interior-point subproblem solver of Svanberg's
//! 2007 notes "MMA and GCMMA – two methods for nonlinear optimization". Own implementation
//! (no maintained Rust crate), CPU, f64; loops over the `n` design variables run on rayon with
//! fixed-order reductions, so results do not depend on the thread count.
//!
//! Problem: minimise `f0(x)` subject to `f_i(x) ≤ 0` (i = 1..m) and `lo ≤ x ≤ hi`, written as
//! Svanberg's
//! `min f0 + a0 z + Σ (c_i y_i + ½ d_i y_i²)  s.t.  f_i − a_i z − y_i ≤ 0,  y ≥ 0, z ≥ 0`
//! with `a0 = 1`, `a_i = 0`, `c_i = 1000`, `d_i = 1` by default ([`Mma::with_constants`]):
//! the artificial `y_i` make every subproblem feasible and vanish at a feasible optimum.

use crate::par;

/// MMA step and asymptote parameters (Svanberg's defaults except the move limit).
#[derive(Clone, Debug, PartialEq)]
pub struct MmaSettings {
    /// Largest step per iteration as a share of `hi − lo` (0.2).
    pub move_limit: f64,
    /// Initial asymptote distance as a share of `hi − lo` (0.5).
    pub asy_init: f64,
    /// Asymptote widening factor when a variable keeps its direction (1.2).
    pub asy_incr: f64,
    /// Asymptote narrowing factor when a variable oscillates (0.7).
    pub asy_decr: f64,
}

impl Default for MmaSettings {
    fn default() -> Self {
        MmaSettings {
            move_limit: 0.2,
            asy_init: 0.5,
            asy_incr: 1.2,
            asy_decr: 0.7,
        }
    }
}

/// `albefa`: the subproblem bounds stay this share away from the asymptotes.
const ALBEFA: f64 = 0.1;
/// `raa0`: regularisation of the approximations.
const RAA0: f64 = 1e-5;
/// Interior-point continuation stops below this barrier parameter.
const EPSI_MIN: f64 = 1e-7;

/// MMA state: asymptotes and the two previous iterates.
#[derive(Clone, Debug)]
pub struct Mma {
    n: usize,
    m: usize,
    s: MmaSettings,
    iter: u32,
    xold1: Vec<f64>,
    xold2: Vec<f64>,
    low: Vec<f64>,
    upp: Vec<f64>,
    a0: f64,
    a: Vec<f64>,
    c: Vec<f64>,
    d: Vec<f64>,
}

impl Mma {
    /// `n` design variables, `m` constraints, the standard constants (`a0 = 1`, `a = 0`,
    /// `c = 1000`, `d = 1`).
    pub fn new(n: usize, m: usize, s: MmaSettings) -> Mma {
        Mma {
            n,
            m,
            s,
            iter: 0,
            xold1: Vec::new(),
            xold2: Vec::new(),
            low: vec![0.0; n],
            upp: vec![0.0; n],
            a0: 1.0,
            a: vec![0.0; m],
            c: vec![1000.0; m],
            d: vec![1.0; m],
        }
    }

    /// Replaces Svanberg's constants `a0`, `a_i`, `c_i`, `d_i` (GEN-04 addition; each slice of
    /// length `m`).
    ///
    /// # Panics
    /// If a slice length is not `m`.
    pub fn with_constants(mut self, a0: f64, a: &[f64], c: &[f64], d: &[f64]) -> Mma {
        assert!(
            a.len() == self.m && c.len() == self.m && d.len() == self.m,
            "MMA constants need m = {} entries",
            self.m
        );
        self.a0 = a0;
        self.a = a.to_vec();
        self.c = c.to_vec();
        self.d = d.to_vec();
        self
    }

    /// Outer iterations done so far.
    pub fn iterations(&self) -> u32 {
        self.iter
    }

    /// The current asymptotes `(low, upp)` (after the last update).
    pub fn asymptotes(&self) -> (&[f64], &[f64]) {
        (&self.low, &self.upp)
    }

    /// One outer iteration: builds the convex separable approximation at `x` from the
    /// objective gradient `df0`, the constraint values `g` (`g_i ≤ 0` is feasible) and their
    /// gradients `dg[i]`, solves it, and writes the new iterate into `x`. `f0` itself does not
    /// enter the update (the approximation's constant term) and is accepted for symmetry with
    /// the callers' bookkeeping.
    ///
    /// # Panics
    /// On inconsistent lengths (`x`, `df0`, `lo`, `hi`, each `dg[i]`: `n`; `g`, `dg`: `m`).
    #[allow(
        clippy::too_many_arguments,
        reason = "Svanberg's mmasub signature (S14 Interfaces)"
    )]
    pub fn update(
        &mut self,
        x: &mut [f64],
        f0: f64,
        df0: &[f64],
        g: &[f64],
        dg: &[&[f64]],
        lo: &[f64],
        hi: &[f64],
    ) {
        let _ = f0;
        let (n, m) = (self.n, self.m);
        assert!(
            x.len() == n && df0.len() == n && lo.len() == n && hi.len() == n,
            "MMA: vectors of length n = {n}"
        );
        assert!(g.len() == m && dg.len() == m, "MMA: {m} constraints");
        assert!(
            dg.iter().all(|r| r.len() == n),
            "MMA: gradients of length n"
        );
        self.iter += 1;
        let s = &self.s;
        // Asymptotes.
        if self.iter < 3 {
            for j in 0..n {
                let w = hi[j] - lo[j];
                self.low[j] = x[j] - s.asy_init * w;
                self.upp[j] = x[j] + s.asy_init * w;
            }
        } else {
            for j in 0..n {
                let w = hi[j] - lo[j];
                let zzz = (x[j] - self.xold1[j]) * (self.xold1[j] - self.xold2[j]);
                let factor = if zzz > 0.0 {
                    s.asy_incr
                } else if zzz < 0.0 {
                    s.asy_decr
                } else {
                    1.0
                };
                let low = x[j] - factor * (self.xold1[j] - self.low[j]);
                let upp = x[j] + factor * (self.upp[j] - self.xold1[j]);
                self.low[j] = low.max(x[j] - 10.0 * w).min(x[j] - 0.01 * w);
                self.upp[j] = upp.min(x[j] + 10.0 * w).max(x[j] + 0.01 * w);
            }
        }
        // Subproblem bounds and approximation coefficients.
        let mut sub = Sub {
            n,
            m,
            low: self.low.clone(),
            upp: self.upp.clone(),
            alfa: vec![0.0; n],
            beta: vec![0.0; n],
            p0: vec![0.0; n],
            q0: vec![0.0; n],
            p: vec![vec![0.0; n]; m],
            q: vec![vec![0.0; n]; m],
            a0: self.a0,
            a: self.a.clone(),
            b: vec![0.0; m],
            c: self.c.clone(),
            d: self.d.clone(),
        };
        for j in 0..n {
            let w = hi[j] - lo[j];
            sub.alfa[j] = (sub.low[j] + ALBEFA * (x[j] - sub.low[j]))
                .max(x[j] - s.move_limit * w)
                .max(lo[j]);
            sub.beta[j] = (sub.upp[j] - ALBEFA * (sub.upp[j] - x[j]))
                .min(x[j] + s.move_limit * w)
                .min(hi[j]);
            let xmamiinv = 1.0 / w.max(1e-5);
            let ux1 = sub.upp[j] - x[j];
            let xl1 = x[j] - sub.low[j];
            let (ux2, xl2) = (ux1 * ux1, xl1 * xl1);
            let coef = |df: f64| {
                let (pp, qq) = (df.max(0.0), (-df).max(0.0));
                let pq = 0.001 * (pp + qq) + RAA0 * xmamiinv;
                ((pp + pq) * ux2, (qq + pq) * xl2)
            };
            (sub.p0[j], sub.q0[j]) = coef(df0[j]);
            for ((p, q), dg) in sub.p.iter_mut().zip(&mut sub.q).zip(dg) {
                (p[j], q[j]) = coef(dg[j]);
            }
        }
        let sums = par::sum_vec(n, m, |j, acc| {
            let (uxinv, xlinv) = (1.0 / (sub.upp[j] - x[j]), 1.0 / (x[j] - sub.low[j]));
            for ((a, p), q) in acc.iter_mut().zip(&sub.p).zip(&sub.q) {
                *a += p[j] * uxinv + q[j] * xlinv;
            }
        });
        for i in 0..m {
            sub.b[i] = sums[i] - g[i];
        }
        let xnew = sub.solve();
        self.xold2 = std::mem::replace(&mut self.xold1, x.to_vec());
        if self.xold2.is_empty() {
            self.xold2 = self.xold1.clone();
        }
        x.copy_from_slice(&xnew);
    }
}

/// The convex subproblem of one MMA iteration (Svanberg's `subsolv` inputs).
struct Sub {
    n: usize,
    m: usize,
    low: Vec<f64>,
    upp: Vec<f64>,
    alfa: Vec<f64>,
    beta: Vec<f64>,
    p0: Vec<f64>,
    q0: Vec<f64>,
    p: Vec<Vec<f64>>,
    q: Vec<Vec<f64>>,
    a0: f64,
    a: Vec<f64>,
    b: Vec<f64>,
    c: Vec<f64>,
    d: Vec<f64>,
}

/// Primal-dual point of the subproblem.
#[derive(Clone)]
struct Point {
    x: Vec<f64>,
    y: Vec<f64>,
    z: f64,
    lam: Vec<f64>,
    xsi: Vec<f64>,
    eta: Vec<f64>,
    mu: Vec<f64>,
    zet: f64,
    s: Vec<f64>,
}

impl Point {
    /// `self + t · d`.
    fn step(&self, d: &Point, t: f64) -> Point {
        let ax = |a: &[f64], b: &[f64]| -> Vec<f64> {
            a.iter().zip(b).map(|(a, b)| a + t * b).collect()
        };
        Point {
            x: ax(&self.x, &d.x),
            y: ax(&self.y, &d.y),
            z: self.z + t * d.z,
            lam: ax(&self.lam, &d.lam),
            xsi: ax(&self.xsi, &d.xsi),
            eta: ax(&self.eta, &d.eta),
            mu: ax(&self.mu, &d.mu),
            zet: self.zet + t * d.zet,
            s: ax(&self.s, &d.s),
        }
    }
}

impl Sub {
    /// `p_j + Σ_i P_ij λ_i` and `q_j + Σ_i Q_ij λ_i`.
    fn plam_qlam(&self, j: usize, lam: &[f64]) -> (f64, f64) {
        let (mut pl, mut ql) = (self.p0[j], self.q0[j]);
        for ((p, q), l) in self.p.iter().zip(&self.q).zip(lam) {
            pl += p[j] * l;
            ql += q[j] * l;
        }
        (pl, ql)
    }

    /// Squared norm and max-norm of the KKT residual at `pt` for barrier `epsi`.
    fn residual(&self, pt: &Point, epsi: f64) -> (f64, f64) {
        let m = self.m;
        // n-part: [Σ rex² + rexsi² + reeta², max |.|, gvec_1..m]
        let acc = par::fold(
            self.n,
            || vec![0.0; 2 + m],
            |j, acc| {
                let x = pt.x[j];
                let (ux1, xl1) = (self.upp[j] - x, x - self.low[j]);
                let (pl, ql) = self.plam_qlam(j, &pt.lam);
                let rex = pl / (ux1 * ux1) - ql / (xl1 * xl1) - pt.xsi[j] + pt.eta[j];
                let rexsi = pt.xsi[j] * (x - self.alfa[j]) - epsi;
                let reeta = pt.eta[j] * (self.beta[j] - x) - epsi;
                acc[0] += rex * rex + rexsi * rexsi + reeta * reeta;
                acc[1] = acc[1].max(rex.abs()).max(rexsi.abs()).max(reeta.abs());
                for i in 0..m {
                    acc[2 + i] += self.p[i][j] / ux1 + self.q[i][j] / xl1;
                }
            },
            |o, p| {
                o[0] += p[0];
                o[1] = o[1].max(p[1]);
                for i in 2..o.len() {
                    o[i] += p[i];
                }
            },
        );
        let (mut sq, mut mx) = (acc[0], acc[1]);
        let mut add = |r: f64| {
            sq += r * r;
            mx = mx.max(r.abs());
        };
        let mut alam = 0.0;
        for i in 0..m {
            add(self.c[i] + self.d[i] * pt.y[i] - pt.mu[i] - pt.lam[i]);
            add(acc[2 + i] - self.a[i] * pt.z - pt.y[i] + pt.s[i] - self.b[i]);
            add(pt.mu[i] * pt.y[i] - epsi);
            add(pt.lam[i] * pt.s[i] - epsi);
            alam += self.a[i] * pt.lam[i];
        }
        add(self.a0 - pt.zet - alam);
        add(pt.zet * pt.z - epsi);
        (sq, mx)
    }

    /// Svanberg's `subsolv`: primal-dual Newton with barrier continuation; returns `x`.
    fn solve(&self) -> Vec<f64> {
        let (n, m) = (self.n, self.m);
        let x: Vec<f64> = (0..n)
            .map(|j| 0.5 * (self.alfa[j] + self.beta[j]))
            .collect();
        let mut pt = Point {
            xsi: (0..n)
                .map(|j| (1.0 / (x[j] - self.alfa[j])).max(1.0))
                .collect(),
            eta: (0..n)
                .map(|j| (1.0 / (self.beta[j] - x[j])).max(1.0))
                .collect(),
            x,
            y: vec![1.0; m],
            z: 1.0,
            lam: vec![1.0; m],
            mu: self.c.iter().map(|c| (0.5 * c).max(1.0)).collect(),
            zet: 1.0,
            s: vec![1.0; m],
        };
        let mut epsi = 1.0;
        while epsi > EPSI_MIN {
            let (mut sq, mut mx) = self.residual(&pt, epsi);
            let mut it = 0;
            while mx > 0.9 * epsi && it < 200 {
                it += 1;
                let Some(dir) = self.newton(&pt, epsi) else {
                    break;
                };
                // Largest step keeping every positive variable positive (1.01 margin).
                let mut stm: f64 = 1.0;
                let mut take = |v: f64, dv: f64| stm = stm.max(-1.01 * dv / v);
                for i in 0..m {
                    take(pt.y[i], dir.y[i]);
                    take(pt.lam[i], dir.lam[i]);
                    take(pt.mu[i], dir.mu[i]);
                    take(pt.s[i], dir.s[i]);
                }
                take(pt.z, dir.z);
                take(pt.zet, dir.zet);
                let stm_n = par::max(n, |j| {
                    let mut v =
                        (-1.01 * dir.xsi[j] / pt.xsi[j]).max(-1.01 * dir.eta[j] / pt.eta[j]);
                    v = v.max(-1.01 * dir.x[j] / (pt.x[j] - self.alfa[j]));
                    v.max(1.01 * dir.x[j] / (self.beta[j] - pt.x[j]))
                });
                let mut steg = 1.0 / stm.max(stm_n);
                // Backtracking on the residual norm.
                let old = pt.clone();
                let mut new_sq = 2.0 * sq;
                let mut itto = 0;
                while new_sq > sq && itto < 50 {
                    itto += 1;
                    pt = old.step(&dir, steg);
                    (new_sq, mx) = self.residual(&pt, epsi);
                    steg /= 2.0;
                }
                sq = new_sq;
            }
            epsi *= 0.1;
        }
        pt.x
    }

    /// The Newton direction at `pt` (reduced to an (m+1)- or (n+1)-dimensional dense system);
    /// `None` if that system is singular.
    fn newton(&self, pt: &Point, epsi: f64) -> Option<Point> {
        let (n, m) = (self.n, self.m);
        // Per variable: delx, diagx and the m entries of GG (column j).
        let mut delx = vec![0.0; n];
        let mut diagx = vec![0.0; n];
        {
            use rayon::prelude::*;
            delx.par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(diagx.par_iter_mut().with_min_len(par::CHUNK))
                .enumerate()
                .for_each(|(j, (dx, dg))| {
                    let x = pt.x[j];
                    let (ux1, xl1) = (self.upp[j] - x, x - self.low[j]);
                    let (ux2, xl2) = (ux1 * ux1, xl1 * xl1);
                    let (pl, ql) = self.plam_qlam(j, &pt.lam);
                    let (xa, bx) = (x - self.alfa[j], self.beta[j] - x);
                    *dx = pl / ux2 - ql / xl2 - epsi / xa + epsi / bx;
                    *dg = 2.0 * (pl / (ux2 * ux1) + ql / (xl2 * xl1))
                        + pt.xsi[j] / xa
                        + pt.eta[j] / bx;
                });
        }
        // GG (m × n): ∂g_i/∂x_j of the approximation.
        let gg: Vec<Vec<f64>> = (0..m)
            .map(|i| {
                use rayon::prelude::*;
                (0..n)
                    .into_par_iter()
                    .with_min_len(par::CHUNK)
                    .map(|j| {
                        let x = pt.x[j];
                        let (ux1, xl1) = (self.upp[j] - x, x - self.low[j]);
                        self.p[i][j] / (ux1 * ux1) - self.q[i][j] / (xl1 * xl1)
                    })
                    .collect()
            })
            .collect();
        // gvec, GG·(delx/diagx), GG diag(1/diagx) GGᵀ.
        let w = m + m + m * m;
        let acc = par::sum_vec(n, w, |j, acc| {
            let x = pt.x[j];
            let (ux1, xl1) = (self.upp[j] - x, x - self.low[j]);
            let r = delx[j] / diagx[j];
            for i in 0..m {
                acc[i] += self.p[i][j] / ux1 + self.q[i][j] / xl1;
                acc[m + i] += gg[i][j] * r;
                for k in 0..m {
                    acc[2 * m + i * m + k] += gg[i][j] * gg[k][j] / diagx[j];
                }
            }
        });
        let alam: f64 = (0..m).map(|i| self.a[i] * pt.lam[i]).sum();
        let dely: Vec<f64> = (0..m)
            .map(|i| self.c[i] + self.d[i] * pt.y[i] - pt.lam[i] - epsi / pt.y[i])
            .collect();
        let delz = self.a0 - alam - epsi / pt.z;
        let dellam: Vec<f64> = (0..m)
            .map(|i| acc[i] - self.a[i] * pt.z - pt.y[i] - self.b[i] + epsi / pt.lam[i])
            .collect();
        let diagy: Vec<f64> = (0..m).map(|i| self.d[i] + pt.mu[i] / pt.y[i]).collect();
        let diaglamyi: Vec<f64> = (0..m)
            .map(|i| pt.s[i] / pt.lam[i] + 1.0 / diagy[i])
            .collect();
        let (dx, dlam, dz) = if m < n {
            // (m+1) system in (dλ, dz).
            let k = m + 1;
            let mut aa = vec![0.0; k * k];
            let mut bb = vec![0.0; k];
            for i in 0..m {
                for l in 0..m {
                    aa[i * k + l] = acc[2 * m + i * m + l];
                }
                aa[i * k + i] += diaglamyi[i];
                aa[i * k + m] = self.a[i];
                aa[m * k + i] = self.a[i];
                bb[i] = dellam[i] + dely[i] / diagy[i] - acc[m + i];
            }
            aa[m * k + m] = -pt.zet / pt.z;
            bb[m] = delz;
            let sol = dense_solve(aa, bb)?;
            let dlam = sol[..m].to_vec();
            let dx: Vec<f64> = (0..n)
                .map(|j| {
                    let gd: f64 = (0..m).map(|i| gg[i][j] * dlam[i]).sum();
                    -delx[j] / diagx[j] - gd / diagx[j]
                })
                .collect();
            (dx, dlam, sol[m])
        } else {
            // (n+1) system in (dx, dz).
            let k = n + 1;
            let dellamyi: Vec<f64> = (0..m).map(|i| dellam[i] + dely[i] / diagy[i]).collect();
            let mut aa = vec![0.0; k * k];
            let mut bb = vec![0.0; k];
            let mut azz = pt.zet / pt.z;
            let mut bz = delz;
            for i in 0..m {
                azz += self.a[i] * self.a[i] / diaglamyi[i];
                bz -= self.a[i] * dellamyi[i] / diaglamyi[i];
            }
            for j in 0..n {
                aa[j * k + j] = diagx[j];
                let mut axz = 0.0;
                let mut bx = delx[j];
                for i in 0..m {
                    axz -= gg[i][j] * self.a[i] / diaglamyi[i];
                    bx += gg[i][j] * dellamyi[i] / diaglamyi[i];
                    for l in 0..n {
                        aa[j * k + l] += gg[i][j] * gg[i][l] / diaglamyi[i];
                    }
                }
                aa[j * k + n] = axz;
                aa[n * k + j] = axz;
                bb[j] = -bx;
            }
            aa[n * k + n] = azz;
            bb[n] = -bz;
            let sol = dense_solve(aa, bb)?;
            let dx = sol[..n].to_vec();
            let dz = sol[n];
            let dlam = (0..m)
                .map(|i| {
                    let gdx: f64 = (0..n).map(|j| gg[i][j] * dx[j]).sum();
                    gdx / diaglamyi[i] - dz * self.a[i] / diaglamyi[i] + dellamyi[i] / diaglamyi[i]
                })
                .collect();
            (dx, dlam, dz)
        };
        let dy: Vec<f64> = (0..m).map(|i| (-dely[i] + dlam[i]) / diagy[i]).collect();
        let dxsi = (0..n)
            .map(|j| {
                let xa = pt.x[j] - self.alfa[j];
                -pt.xsi[j] + epsi / xa - pt.xsi[j] * dx[j] / xa
            })
            .collect();
        let deta = (0..n)
            .map(|j| {
                let bx = self.beta[j] - pt.x[j];
                -pt.eta[j] + epsi / bx + pt.eta[j] * dx[j] / bx
            })
            .collect();
        let dmu = (0..m)
            .map(|i| -pt.mu[i] + epsi / pt.y[i] - pt.mu[i] * dy[i] / pt.y[i])
            .collect();
        let dzet = -pt.zet + epsi / pt.z - pt.zet * dz / pt.z;
        let ds = (0..m)
            .map(|i| -pt.s[i] + epsi / pt.lam[i] - pt.s[i] * dlam[i] / pt.lam[i])
            .collect();
        Some(Point {
            x: dx,
            y: dy,
            z: dz,
            lam: dlam,
            xsi: dxsi,
            eta: deta,
            mu: dmu,
            zet: dzet,
            s: ds,
        })
    }
}

/// Gaussian elimination with partial pivoting of the row-major `k × k` system; `None` if
/// singular.
fn dense_solve(mut a: Vec<f64>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let k = b.len();
    for col in 0..k {
        let piv =
            (col..k).max_by(|&r, &s| a[r * k + col].abs().total_cmp(&a[s * k + col].abs()))?;
        if a[piv * k + col] == 0.0 || !a[piv * k + col].is_finite() {
            return None;
        }
        if piv != col {
            for c in 0..k {
                a.swap(piv * k + c, col * k + c);
            }
            b.swap(piv, col);
        }
        for r in col + 1..k {
            let f = a[r * k + col] / a[col * k + col];
            if f != 0.0 {
                for c in col..k {
                    a[r * k + c] -= f * a[col * k + c];
                }
                b[r] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; k];
    for r in (0..k).rev() {
        let mut s = b[r];
        for c in r + 1..k {
            s -= a[r * k + c] * x[c];
        }
        x[r] = s / a[r * k + r];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dense_solve_pivots() {
        let x = dense_solve(vec![0.0, 2.0, 3.0, 1.0], vec![4.0, 5.0]).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-15 && (x[1] - 2.0).abs() < 1e-15);
        assert!(dense_solve(vec![1.0, 2.0, 2.0, 4.0], vec![1.0, 2.0]).is_none());
    }

    /// m ≥ n branch: min x² s.t. 1 − x ≤ 0, 0.5 − x ≤ 0 on [0, 3] → x = 1.
    #[test]
    fn more_constraints_than_variables() {
        let mut mma = Mma::new(1, 2, MmaSettings::default());
        let mut x = [2.5];
        for _ in 0..60 {
            let v = x[0];
            let g = [1.0 - v, 0.5 - v];
            mma.update(
                &mut x,
                v * v,
                &[2.0 * v],
                &g,
                &[&[-1.0], &[-1.0]],
                &[0.0],
                &[3.0],
            );
        }
        assert!((x[0] - 1.0).abs() < 1e-6, "{x:?}");
    }
}
