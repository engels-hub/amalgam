//! Density filter and Heaviside projection (note §6.2).
//!
//! - Cone density filter (Bruns & Tortorelli 2001; Bourdin 2001):
//!   `x̃_i = Σ_j w_ij x_j / Σ_j w_ij`, `w_ij = max(0, r − ‖c_i − c_j‖)` over the `Design` cells
//!   (fixed cells neither contribute nor receive; zero padding at the grid border, like
//!   `top88`/`top3d`), an explicit stencil for `r ≤ 4 h_min` (≤ 257 neighbours on cubic
//!   cells).
//! - Helmholtz PDE filter (Lazarov & Sigmund 2011) for larger radii:
//!   `(I + Σ_a k_a L_a) x̃ = x` on the `Design` cells, `L_a` the cell-centred second
//!   difference along axis `a` with zero flux to non-design cells and the border,
//!   `k_a = r_pde² / h_a²`, `r_pde = r / (2√3)` (the cone-equivalent length scale). The
//!   operator is symmetric with unit column sums, so the filter conserves `Σ x` and its
//!   adjoint is the same solve. Solved by Jacobi-preconditioned CG to a relative residual of
//!   1e-12 with fixed-order reductions (cond ≤ 1 + 4 Σ k_a, a few dozen iterations).
//! - Heaviside projection (Wang, Lazarov & Sigmund 2011):
//!   `x̄ = (tanh βη + tanh β(x̃ − η)) / (tanh βη + tanh β(1 − η))`.
//!
//! Vectors are per element (`GridFrame::elem_count`); entries of non-design cells are ignored
//! on input and written as 0.

use rayon::prelude::*;

use crate::TopoptError;
use crate::grid::{Cell, GridFrame};
use crate::par;

/// Largest cone radius in cells of the smallest size: beyond it the PDE filter is used.
pub const CONE_MAX_CELLS: f64 = 4.0;

/// Relative residual of the PDE filter's CG solve.
const PDE_TOL: f64 = 1e-12;

/// Which filter a [`DensityFilter`] applies.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FilterKind {
    /// Explicit linear cone stencil.
    Cone,
    /// Helmholtz PDE filter.
    Pde,
}

/// The linear density filter of one grid (see the module docs).
#[derive(Clone, Debug)]
pub struct DensityFilter {
    kind: FilterKind,
    radius: f64,
    dims: [usize; 3],
    design: Vec<bool>,
    /// Cone: stencil offsets and weights.
    stencil: Vec<([i32; 3], f64)>,
    /// Cone: `Σ_j w_ij` per design element (1 elsewhere).
    wsum: Vec<f64>,
    /// PDE: `k_a`.
    k: [f64; 3],
}

impl DensityFilter {
    /// The filter of radius `radius` (mm) on `frame`'s `Design` cells: a cone for
    /// `radius ≤ 4 h_min`, the PDE filter beyond.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for a non-positive or non-finite radius or a cell list of the
    /// wrong length.
    pub fn new(
        frame: &GridFrame,
        cells: &[Cell],
        radius: f64,
    ) -> Result<DensityFilter, TopoptError> {
        let kind = if radius <= CONE_MAX_CELLS * frame.h_min() {
            FilterKind::Cone
        } else {
            FilterKind::Pde
        };
        Self::with_kind(frame, cells, radius, kind)
    }

    /// [`DensityFilter::new`] with an explicit kind (tests compare both).
    ///
    /// # Errors
    /// As [`DensityFilter::new`]; a cone wider than 16 cells along an axis is refused.
    pub fn with_kind(
        frame: &GridFrame,
        cells: &[Cell],
        radius: f64,
        kind: FilterKind,
    ) -> Result<DensityFilter, TopoptError> {
        if !(radius.is_finite() && radius > 0.0) {
            return Err(TopoptError::Invalid(format!("filter radius {radius}")));
        }
        if cells.len() != frame.elem_count() {
            return Err(TopoptError::Invalid(format!(
                "{} cells for {} elements",
                cells.len(),
                frame.elem_count()
            )));
        }
        let dims = frame.dims.map(|d| d as usize);
        let design: Vec<bool> = cells.iter().map(|c| *c == Cell::Design).collect();
        let mut f = DensityFilter {
            kind,
            radius,
            dims,
            design,
            stencil: Vec::new(),
            wsum: Vec::new(),
            k: [0.0; 3],
        };
        match kind {
            FilterKind::Cone => {
                let reach = frame.h.map(|h| ((radius / h).ceil() as i64 - 1).max(0));
                if reach.iter().any(|r| *r > 16) {
                    return Err(TopoptError::Invalid(format!(
                        "cone filter of radius {radius} spans more than 16 cells"
                    )));
                }
                let reach = reach.map(|r| r as i32);
                for dk in -reach[2]..=reach[2] {
                    for dj in -reach[1]..=reach[1] {
                        for di in -reach[0]..=reach[0] {
                            let d = [di, dj, dk];
                            let dist = (0..3)
                                .map(|a| (f64::from(d[a]) * frame.h[a]).powi(2))
                                .sum::<f64>()
                                .sqrt();
                            let w = radius - dist;
                            if w > 0.0 {
                                f.stencil.push((d, w));
                            }
                        }
                    }
                }
                let ones: Vec<f64> = vec![1.0; f.design.len()];
                let mut wsum = vec![0.0; ones.len()];
                f.cone_gather(&ones, &mut wsum);
                for (w, d) in wsum.iter_mut().zip(&f.design) {
                    if !*d {
                        *w = 1.0;
                    }
                }
                f.wsum = wsum;
            }
            FilterKind::Pde => {
                let r_pde = radius / (2.0 * 3f64.sqrt());
                f.k = frame.h.map(|h| (r_pde / h).powi(2));
            }
        }
        Ok(f)
    }

    /// The filter kind.
    pub fn kind(&self) -> FilterKind {
        self.kind
    }

    /// The radius, mm.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Cone stencil size (0 for the PDE filter).
    pub fn stencil_len(&self) -> usize {
        self.stencil.len()
    }

    /// `x̃ = F x`.
    ///
    /// # Panics
    /// If a slice length differs from the element count.
    pub fn apply(&self, x: &[f64], out: &mut [f64]) {
        self.check(x, out);
        match self.kind {
            FilterKind::Cone => {
                self.cone_gather(x, out);
                out.par_iter_mut()
                    .with_min_len(par::CHUNK)
                    .zip(&self.wsum)
                    .for_each(|(o, w)| *o /= w);
            }
            FilterKind::Pde => self.pde_solve(x, out),
        }
    }

    /// `g_x = Fᵀ g`: maps `∂f/∂x̃` to `∂f/∂x`.
    ///
    /// # Panics
    /// If a slice length differs from the element count.
    pub fn apply_adjoint(&self, g: &[f64], out: &mut [f64]) {
        self.check(g, out);
        match self.kind {
            FilterKind::Cone => {
                let scaled: Vec<f64> = g
                    .par_iter()
                    .with_min_len(par::CHUNK)
                    .zip(&self.wsum)
                    .zip(&self.design)
                    .map(|((g, w), d)| if *d { g / w } else { 0.0 })
                    .collect();
                // The weights are symmetric, so Fᵀ g = W ⊙ ... gathered the same way.
                self.cone_gather(&scaled, out);
            }
            FilterKind::Pde => self.pde_solve(g, out),
        }
    }

    fn check(&self, a: &[f64], b: &[f64]) {
        let n = self.design.len();
        assert!(
            a.len() == n && b.len() == n,
            "filter vectors of {} and {} entries for {n} elements",
            a.len(),
            b.len()
        );
    }

    /// `out_i = Σ_{j ∈ N(i), design} w_ij x_j` for design `i`, 0 elsewhere.
    fn cone_gather(&self, x: &[f64], out: &mut [f64]) {
        let [nx, ny, nz] = self.dims;
        out.par_iter_mut()
            .with_min_len(par::CHUNK)
            .enumerate()
            .for_each(|(e, o)| {
                if !self.design[e] {
                    *o = 0.0;
                    return;
                }
                let (i, j, k) = (e % nx, (e / nx) % ny, e / (nx * ny));
                let mut s = 0.0;
                for (d, w) in &self.stencil {
                    let (ii, jj, kk) = (
                        i as i64 + i64::from(d[0]),
                        j as i64 + i64::from(d[1]),
                        k as i64 + i64::from(d[2]),
                    );
                    if ii < 0
                        || jj < 0
                        || kk < 0
                        || ii >= nx as i64
                        || jj >= ny as i64
                        || kk >= nz as i64
                    {
                        continue;
                    }
                    let f = ii as usize + nx * (jj as usize + ny * kk as usize);
                    if self.design[f] {
                        s += w * x[f];
                    }
                }
                *o = s;
            });
    }

    /// `out = (I + Σ k_a L_a) x` on design cells.
    fn pde_op(&self, x: &[f64], out: &mut [f64]) {
        let [nx, ny, nz] = self.dims;
        let stride = [1, nx, nx * ny];
        let n_of = [nx, ny, nz];
        out.par_iter_mut()
            .with_min_len(par::CHUNK)
            .enumerate()
            .for_each(|(e, o)| {
                if !self.design[e] {
                    *o = 0.0;
                    return;
                }
                let ijk = [e % nx, (e / nx) % ny, e / (nx * ny)];
                let mut s = x[e];
                for a in 0..3 {
                    if self.k[a] == 0.0 {
                        continue;
                    }
                    if ijk[a] > 0 && self.design[e - stride[a]] {
                        s += self.k[a] * (x[e] - x[e - stride[a]]);
                    }
                    if ijk[a] + 1 < n_of[a] && self.design[e + stride[a]] {
                        s += self.k[a] * (x[e] - x[e + stride[a]]);
                    }
                }
                *o = s;
            });
    }

    /// Diagonal of the PDE operator.
    fn pde_diag(&self) -> Vec<f64> {
        let [nx, ny, nz] = self.dims;
        let stride = [1, nx, nx * ny];
        let n_of = [nx, ny, nz];
        (0..self.design.len())
            .into_par_iter()
            .with_min_len(par::CHUNK)
            .map(|e| {
                if !self.design[e] {
                    return 1.0;
                }
                let ijk = [e % nx, (e / nx) % ny, e / (nx * ny)];
                let mut d = 1.0;
                for a in 0..3 {
                    if ijk[a] > 0 && self.design[e - stride[a]] {
                        d += self.k[a];
                    }
                    if ijk[a] + 1 < n_of[a] && self.design[e + stride[a]] {
                        d += self.k[a];
                    }
                }
                d
            })
            .collect()
    }

    /// Jacobi-PCG for `A out = b` (design cells), from zero, fixed-order reductions.
    fn pde_solve(&self, b: &[f64], out: &mut [f64]) {
        let n = b.len();
        let dinv: Vec<f64> = self.pde_diag().iter().map(|d| 1.0 / d).collect();
        let mask = |i: usize, v: f64| if self.design[i] { v } else { 0.0 };
        let mut r: Vec<f64> = (0..n).map(|i| mask(i, b[i])).collect();
        out.iter_mut().for_each(|v| *v = 0.0);
        let bnorm = par::sum(n, |i| r[i] * r[i]).sqrt();
        if bnorm == 0.0 {
            return;
        }
        let mut z: Vec<f64> = r
            .par_iter()
            .with_min_len(par::CHUNK)
            .zip(&dinv)
            .map(|(r, d)| r * d)
            .collect();
        let mut p = z.clone();
        let mut q = vec![0.0; n];
        let mut rz = par::sum(n, |i| r[i] * z[i]);
        for _ in 0..10_000 {
            self.pde_op(&p, &mut q);
            let pq = par::sum(n, |i| p[i] * q[i]);
            if pq <= 0.0 {
                break;
            }
            let alpha = rz / pq;
            out.par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(&p)
                .for_each(|(x, p)| *x += alpha * p);
            r.par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(&q)
                .for_each(|(r, q)| *r -= alpha * q);
            let rnorm = par::sum(n, |i| r[i] * r[i]).sqrt();
            if rnorm <= PDE_TOL * bnorm {
                break;
            }
            z.par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(&r)
                .zip(&dinv)
                .for_each(|((z, r), d)| *z = r * d);
            let rz_new = par::sum(n, |i| r[i] * z[i]);
            let beta = rz_new / rz;
            rz = rz_new;
            p.par_iter_mut()
                .with_min_len(par::CHUNK)
                .zip(&z)
                .for_each(|(p, z)| *p = z + beta * *p);
        }
    }
}

/// Threshold of the Heaviside projection.
pub const ETA: f64 = 0.5;

/// Heaviside projection `x̄(x̃)` with sharpness `beta > 0` and threshold `eta`.
pub fn heaviside(x: f64, beta: f64, eta: f64) -> f64 {
    let te = (beta * eta).tanh();
    (te + (beta * (x - eta)).tanh()) / (te + (beta * (1.0 - eta)).tanh())
}

/// `dx̄/dx̃` of [`heaviside`].
pub fn heaviside_derivative(x: f64, beta: f64, eta: f64) -> f64 {
    let t = (beta * (x - eta)).tanh();
    beta * (1.0 - t * t) / ((beta * eta).tanh() + (beta * (1.0 - eta)).tanh())
}

/// Grey measure `M_nd = 4/n Σ x̄ (1 − x̄)` over the `Design` cells (Sigmund 2007; 0 for a
/// black-and-white design, 1 for all 0.5).
pub fn grey_measure(xbar: &[f64], cells: &[Cell]) -> f64 {
    let [s, n] = par::sum_k(xbar.len(), |e| {
        if cells[e] == Cell::Design {
            [xbar[e] * (1.0 - xbar[e]), 1.0]
        } else {
            [0.0, 0.0]
        }
    });
    if n == 0.0 { 0.0 } else { 4.0 * s / n }
}
