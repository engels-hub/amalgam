//! Additive overhang filter (GEN-06, note §7): Langelaar's AM filter along one of the six axis
//! build directions, its adjoint, and a GPU layer sweep ([`gpu::GpuAmFilter`]).
//!
//! **Filter.** The grid is swept layer by layer from the build-plate side (`+axis`: the low
//! index end; `−axis`: the high end). A `Design` cell's printed density is
//! `ξ = smin(x, smax(ξ_S))`, where `S` is the 5-cell "plus" stencil of the layer below: the cell
//! directly below and its 4 in-plane face neighbours (missing neighbours outside the grid
//! count as 0). The first layer is supported by the plate (`ξ = x`). Other cells (`Preserve`,
//! `Void`, `Obstacle`) pass through unchanged (`ξ = x`, their fixed density), and they support
//! the cells above them: an overhanging preserve is the user's to support (note §7.3).
//!
//! Smooth maximum and minimum (Langelaar 2017, SMO 55):
//! `smax(ξ) = (Σ ξᵢᴾ)^(1/Q)`, `Q = P + ln 5 / ln ξ₀` (so 5 equal values `ξ₀ = 0.5` give
//! `ξ₀`), `smin(x, s) = ½ (x + s − √((x − s)² + ε) + √ε)`, with [`SMAX_P`] = 40,
//! [`SMIN_EPS`] = 1e-4. The maximum is evaluated scaled by the largest stencil value `m`,
//! `smax = m · exp(((P − Q) ln m + ln Σ (ξᵢ/m)ᴾ) / Q)`, so nothing underflows (in f32 a plain
//! `ξᴾ` is 0 below ξ ≈ 0.11) and the exponent stays small. Integer powers are products.
//!
//! **Angle.** The stencil lets a wall step out one in-plane cell per layer, so the
//! self-supporting slope is `atan(h_build / h_plane)`; studies at α ≠ 45° get
//! `h_build = h · tan α` from the grid (GEN-02, note §7.2), and [`check_aspect`] checks it.
//!
//! **Symmetry.** The five stencil terms are summed as `c + (l + r) + (f + b)` (centre,
//! left/right along the first in-plane axis, front/back along the second), so mirroring the
//! input across an in-plane grid plane mirrors the output bit for bit, and building along
//! `−axis` gives bit for bit the mirror image of building the mirrored input along `+axis`.
//!
//! **Adjoint.** The reverse layer sweep: with `λ` = ∂f/∂ξ completed for layer ℓ (its own term
//! plus the terms of the cells above that it supports), `∂f/∂x = λ ∂smin/∂x` on design cells,
//! and every cell `q` of layer ℓ − 1 gathers `Σₑ λₑ ∂smin/∂s ∂smaxₑ/∂ξ_q` from the (up to 5)
//! cells `e` of layer ℓ whose stencil contains it. No scatter, fixed summation order.
//!
//! Layers are sequential; the cells of one layer run in parallel (rayon on the CPU, one
//! dispatch per layer on the GPU). Both work on a layer-major copy of the field (layer, then
//! the first in-plane axis fastest); for `+Z` that is the grid's own order and nothing is
//! copied.

pub mod gpu;

use rayon::prelude::*;

use crate::grid::{Cell, GridFrame};
use crate::{Axis, AxisDir, TopoptError};

/// Exponent `P` of the smooth maximum (Langelaar 2017).
pub const SMAX_P: f64 = 40.0;
/// `ε` of the smooth minimum (Langelaar 2017).
pub const SMIN_EPS: f64 = 1e-4;
/// The density `ξ₀` that five equal stencil values reproduce exactly.
pub const XI0: f64 = 0.5;
/// Cells of the support stencil (below + 4 in-plane neighbours).
pub const STENCIL: usize = 5;
/// Relative tolerance of [`check_aspect`].
pub const ASPECT_TOL: f64 = 1e-6;

/// Cells per rayon task inside one layer (no reductions, so any split is deterministic).
const MIN_LEN: usize = 512;

/// `Q = P + ln 5 / ln ξ₀` (≈ 37.678).
pub fn smax_q() -> f64 {
    SMAX_P + (STENCIL as f64).ln() / XI0.ln()
}

#[inline]
fn pow40(t: f64) -> f64 {
    let t2 = t * t;
    let t4 = t2 * t2;
    let t8 = t4 * t4;
    let t16 = t8 * t8;
    let t32 = t16 * t16;
    t32 * t8
}

#[inline]
fn pow39(t: f64) -> f64 {
    let t2 = t * t;
    let t4 = t2 * t2;
    let t8 = t4 * t4;
    let t16 = t8 * t8;
    let t32 = t16 * t16;
    ((t32 * t4) * t2) * t
}

/// The stencil values of a cell: centre, left, right, front, back.
type Stencil = [f64; 5];

/// Smooth maximum of the stencil values with its scale: `(smax, m, Σ (ξᵢ/m)ᴾ)`; `(0, 0, 0)` when
/// every value is ≤ 0.
#[inline]
fn smax_parts(v: &Stencil, q: f64) -> (f64, f64, f64) {
    let [c, l, r, f, b] = *v;
    let m = c.max(l).max(r).max(f).max(b);
    if m.is_nan() || m <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let s = pow40(c / m) + (pow40(l / m) + pow40(r / m)) + (pow40(f / m) + pow40(b / m));
    let smax = m * (((SMAX_P - q) * m.ln() + s.ln()) / q).exp();
    (smax, m, s)
}

/// Langelaar's smooth maximum of up to [`STENCIL`] values (missing ones as 0).
pub fn smax(v: &[f64]) -> f64 {
    let mut s = [0.0; 5];
    for (o, x) in s.iter_mut().zip(v) {
        *o = *x;
    }
    smax_parts(&s, smax_q()).0
}

/// Langelaar's smooth minimum `½ (x + s − √((x − s)² + ε) + √ε)`.
pub fn smin(x: f64, s: f64) -> f64 {
    0.5 * (x + s - ((x - s) * (x - s) + SMIN_EPS).sqrt() + SMIN_EPS.sqrt())
}

/// `(∂smin/∂x, ∂smin/∂s)`.
#[inline]
fn smin_grad(x: f64, s: f64) -> (f64, f64) {
    let d = x - s;
    let t = d / (d * d + SMIN_EPS).sqrt();
    (0.5 * (1.0 - t), 0.5 * (1.0 + t))
}

/// The two in-plane axes of a build axis, in increasing order: `u` (fastest) and `v`.
pub fn plane_axes(build: Axis) -> (Axis, Axis) {
    match build {
        Axis::X => (Axis::Y, Axis::Z),
        Axis::Y => (Axis::X, Axis::Z),
        Axis::Z => (Axis::X, Axis::Y),
    }
}

/// Checks the voxel aspect of an additive grid (note §7.2): both in-plane sizes equal and
/// `h_build / h_plane = tan α`, each within [`ASPECT_TOL`] relative. Returns the slope the
/// stencil enforces, `atan(h_build / h_plane)`, in radians.
///
/// # Errors
/// [`TopoptError::Invalid`] naming the sizes when either check fails.
pub fn check_aspect(f: &GridFrame, build: AxisDir, overhang: f64) -> Result<f64, TopoptError> {
    let (u, v) = plane_axes(build.axis);
    let (hb, hu, hv) = (f.h[build.axis.index()], f.h[u.index()], f.h[v.index()]);
    let slope = (hb / hu).atan();
    let rel = |a: f64, b: f64| (a - b).abs() / b.abs().max(f64::MIN_POSITIVE);
    if rel(hv, hu) > ASPECT_TOL {
        return Err(TopoptError::Invalid(format!(
            "in-plane voxel sizes {hu} and {hv} differ (build {})",
            build.label()
        )));
    }
    if rel(hb / hu, overhang.tan()) > ASPECT_TOL {
        return Err(TopoptError::Invalid(format!(
            "voxel aspect h_build/h_plane = {:.6} enforces {:.2}°, not the overhang angle {:.2}° \
             (tan α = {:.6}; build the grid with the additive angle)",
            hb / hu,
            slope.to_degrees(),
            overhang.to_degrees(),
            overhang.tan()
        )));
    }
    Ok(slope)
}

/// The AM filter of one grid and build direction (cell layout precomputed).
#[derive(Clone, Debug)]
pub struct AmFilter {
    build: AxisDir,
    /// Layers along the build axis.
    layers: usize,
    /// Cells along the first (`u`) and second (`v`) in-plane axis.
    nu: usize,
    nv: usize,
    /// Layer-major position → element and back; `None` when they coincide (`+Z`).
    perm: Option<(Vec<u32>, Vec<u32>)>,
    /// `Design` flag per layer-major position.
    design: Vec<bool>,
    q: f64,
}

impl AmFilter {
    /// Prepares the filter for `frame` and its `cells` along `build`.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] when `cells` does not match the grid or the grid is empty.
    pub fn new(frame: &GridFrame, cells: &[Cell], build: AxisDir) -> Result<AmFilter, TopoptError> {
        let n = frame.elem_count();
        if n == 0 || cells.len() != n || n > u32::MAX as usize {
            return Err(TopoptError::Invalid(format!(
                "AM filter: {} cells for a grid of {n} elements",
                cells.len()
            )));
        }
        let a = build.axis.index();
        let (u, v) = plane_axes(build.axis);
        let d = frame.dims.map(|x| x as usize);
        let (layers, nu, nv) = (d[a], d[u.index()], d[v.index()]);
        let identity = build == AxisDir::PLUS_Z;
        let perm = (!identity).then(|| {
            let mut to_elem = vec![0u32; n];
            let mut to_pos = vec![0u32; n];
            for (p, slot) in to_elem.iter_mut().enumerate() {
                let (layer, rest) = (p / (nu * nv), p % (nu * nv));
                let mut ijk = [0u32; 3];
                ijk[a] = if build.positive {
                    layer as u32
                } else {
                    (layers - 1 - layer) as u32
                };
                ijk[u.index()] = (rest % nu) as u32;
                ijk[v.index()] = (rest / nu) as u32;
                let e = frame.elem_index(ijk);
                *slot = e as u32;
                to_pos[e] = p as u32;
            }
            (to_elem, to_pos)
        });
        let design = match &perm {
            None => cells.iter().map(|c| *c == Cell::Design).collect(),
            Some((to_elem, _)) => to_elem
                .iter()
                .map(|e| cells[*e as usize] == Cell::Design)
                .collect(),
        };
        Ok(AmFilter {
            build,
            layers,
            nu,
            nv,
            perm,
            design,
            q: smax_q(),
        })
    }

    /// The build direction.
    pub fn build(&self) -> AxisDir {
        self.build
    }

    /// Layers along the build axis.
    pub fn layers(&self) -> usize {
        self.layers
    }

    /// Elements of the grid.
    pub fn len(&self) -> usize {
        self.design.len()
    }

    /// Always false (an empty grid is refused by [`AmFilter::new`]).
    pub fn is_empty(&self) -> bool {
        self.design.is_empty()
    }

    /// Element → layer-major copy.
    fn gather(&self, x: &[f64]) -> Vec<f64> {
        match &self.perm {
            None => x.to_vec(),
            Some((to_elem, _)) => to_elem
                .par_iter()
                .with_min_len(MIN_LEN)
                .map(|e| x[*e as usize])
                .collect(),
        }
    }

    /// Layer-major copy → element order.
    fn scatter(&self, lm: &[f64], out: &mut [f64]) {
        match &self.perm {
            None => out.copy_from_slice(lm),
            Some((_, to_pos)) => out
                .par_iter_mut()
                .with_min_len(MIN_LEN)
                .zip(to_pos)
                .for_each(|(o, p)| *o = lm[*p as usize]),
        }
    }

    /// The stencil of in-plane position `p` in the layer `below`.
    #[inline]
    fn stencil(&self, below: &[f64], p: usize) -> Stencil {
        let (nu, nv) = (self.nu, self.nv);
        let (iu, iv) = (p % nu, p / nu);
        [
            below[p],
            if iu > 0 { below[p - 1] } else { 0.0 },
            if iu + 1 < nu { below[p + 1] } else { 0.0 },
            if iv > 0 { below[p - nu] } else { 0.0 },
            if iv + 1 < nv { below[p + nu] } else { 0.0 },
        ]
    }

    /// Forward sweep on layer-major data.
    fn forward_lm(&self, x: &[f64], xi: &mut [f64]) {
        let l = self.nu * self.nv;
        xi[..l].copy_from_slice(&x[..l]);
        for layer in 1..self.layers {
            let (done, rest) = xi.split_at_mut(layer * l);
            let below = &done[(layer - 1) * l..];
            let cur = &mut rest[..l];
            let xs = &x[layer * l..(layer + 1) * l];
            let des = &self.design[layer * l..(layer + 1) * l];
            cur.par_iter_mut()
                .with_min_len(MIN_LEN)
                .enumerate()
                .for_each(|(p, o)| {
                    *o = if des[p] {
                        smin(xs[p], smax_parts(&self.stencil(below, p), self.q).0)
                    } else {
                        xs[p]
                    };
                });
        }
    }

    /// Adjoint sweep on layer-major data.
    fn adjoint_lm(&self, x: &[f64], xi: &[f64], d_xi: &[f64], d_x: &mut [f64]) {
        let (nu, nv) = (self.nu, self.nv);
        let l = nu * nv;
        let top = self.layers - 1;
        let mut lam = d_xi[top * l..].to_vec();
        let mut lam_below = vec![0.0; l];
        let mut coef = vec![0.0; l];
        let mut scale = vec![0.0; l];
        let pq = SMAX_P / self.q;
        for layer in (1..self.layers).rev() {
            let xs = &x[layer * l..(layer + 1) * l];
            let des = &self.design[layer * l..(layer + 1) * l];
            let below = &xi[(layer - 1) * l..layer * l];
            // ∂f/∂x of this layer, and each design cell's weight on its stencil.
            d_x[layer * l..(layer + 1) * l]
                .par_iter_mut()
                .with_min_len(MIN_LEN)
                .zip(coef.par_iter_mut())
                .zip(scale.par_iter_mut())
                .enumerate()
                .for_each(|(p, ((dx, c), m))| {
                    if !des[p] {
                        *dx = lam[p];
                        *c = 0.0;
                        *m = 0.0;
                        return;
                    }
                    let (s, mm, ssum) = smax_parts(&self.stencil(below, p), self.q);
                    let (gx, gs) = smin_grad(xs[p], s);
                    *dx = lam[p] * gx;
                    *c = if mm > 0.0 {
                        lam[p] * gs * pq * s / (mm * ssum)
                    } else {
                        0.0
                    };
                    *m = mm;
                });
            // λ of the layer below: own term + the cells above whose stencil holds it.
            let d_below = &d_xi[(layer - 1) * l..layer * l];
            let (coef, scale) = (&coef, &scale);
            lam_below
                .par_iter_mut()
                .with_min_len(MIN_LEN)
                .enumerate()
                .for_each(|(q, o)| {
                    let xq = below[q];
                    let (iu, iv) = (q % nu, q / nu);
                    let term = |e: usize| {
                        let c = coef[e];
                        if c == 0.0 {
                            0.0
                        } else {
                            c * pow39(xq / scale[e])
                        }
                    };
                    let mut acc = term(q);
                    if iu > 0 {
                        acc += term(q - 1);
                    }
                    if iu + 1 < nu {
                        acc += term(q + 1);
                    }
                    if iv > 0 {
                        acc += term(q - nu);
                    }
                    if iv + 1 < nv {
                        acc += term(q + nu);
                    }
                    *o = d_below[q] + acc;
                });
            std::mem::swap(&mut lam, &mut lam_below);
        }
        // The first layer is supported: ξ = x.
        d_x[..l].copy_from_slice(&lam);
    }

    /// Printed densities `out` of the (physical) densities `x`, both per element.
    ///
    /// # Panics
    /// If a slice length differs from [`AmFilter::len`].
    pub fn apply(&self, x: &[f64], out: &mut [f64]) {
        let n = self.len();
        assert!(x.len() == n && out.len() == n, "AM filter: field lengths");
        if self.perm.is_none() {
            self.forward_lm(x, out);
            return;
        }
        let xl = self.gather(x);
        let mut xi = vec![0.0; n];
        self.forward_lm(&xl, &mut xi);
        self.scatter(&xi, out);
    }

    /// Adjoint: maps `d_out` = ∂f/∂(printed) to `d_x` = ∂f/∂x, given the input `x` and the
    /// `printed` densities [`AmFilter::apply`] made from it (all per element).
    ///
    /// # Panics
    /// If a slice length differs from [`AmFilter::len`].
    pub fn apply_adjoint(&self, x: &[f64], printed: &[f64], d_out: &[f64], d_x: &mut [f64]) {
        let n = self.len();
        assert!(
            x.len() == n && printed.len() == n && d_out.len() == n && d_x.len() == n,
            "AM filter adjoint: field lengths"
        );
        if self.perm.is_none() {
            self.adjoint_lm(x, printed, d_out, d_x);
            return;
        }
        let (xl, pl, dl) = (self.gather(x), self.gather(printed), self.gather(d_out));
        let mut dx = vec![0.0; n];
        self.adjoint_lm(&xl, &pl, &dl, &mut dx);
        self.scatter(&dx, d_x);
    }

    /// The layer-major order and design flags (for the GPU sweep).
    pub(crate) fn layout(&self) -> (usize, usize, usize, &[bool]) {
        (self.layers, self.nu, self.nv, &self.design)
    }

    /// Element → layer-major copy of an f32 field.
    pub(crate) fn gather_f32(&self, x: &[f32]) -> Vec<f32> {
        match &self.perm {
            None => x.to_vec(),
            Some((to_elem, _)) => to_elem.iter().map(|e| x[*e as usize]).collect(),
        }
    }

    /// Layer-major copy → element order of an f32 field.
    pub(crate) fn scatter_f32(&self, lm: &[f32], out: &mut [f32]) {
        match &self.perm {
            None => out.copy_from_slice(lm),
            Some((_, to_pos)) => out
                .iter_mut()
                .zip(to_pos)
                .for_each(|(o, p)| *o = lm[*p as usize]),
        }
    }
}

/// [`AmFilter::apply`] in one call (prepares the layout each time; keep an [`AmFilter`] in
/// loops).
///
/// # Errors
/// As [`AmFilter::new`], and [`TopoptError::Invalid`] for fields of the wrong length.
pub fn am_filter(
    f: &GridFrame,
    cells: &[Cell],
    build: AxisDir,
    x: &[f64],
    out: &mut [f64],
) -> Result<(), TopoptError> {
    let a = AmFilter::new(f, cells, build)?;
    check_len(&a, &[x.len(), out.len()])?;
    a.apply(x, out);
    Ok(())
}

/// [`AmFilter::apply_adjoint`] in one call: maps ∂f/∂(printed) to ∂f/∂x (recomputes the
/// printed densities of `x`).
///
/// # Errors
/// As [`am_filter`].
pub fn am_filter_adjoint(
    f: &GridFrame,
    cells: &[Cell],
    build: AxisDir,
    x: &[f64],
    d_out: &[f64],
    d_x: &mut [f64],
) -> Result<(), TopoptError> {
    let a = AmFilter::new(f, cells, build)?;
    check_len(&a, &[x.len(), d_out.len(), d_x.len()])?;
    let mut printed = vec![0.0; a.len()];
    a.apply(x, &mut printed);
    a.apply_adjoint(x, &printed, d_out, d_x);
    Ok(())
}

fn check_len(a: &AmFilter, lens: &[usize]) -> Result<(), TopoptError> {
    if lens.iter().any(|l| *l != a.len()) {
        return Err(TopoptError::Invalid(format!(
            "AM filter: field lengths {lens:?} for {} elements",
            a.len()
        )));
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact pass-through values")]
mod tests {
    use super::*;
    use amg_core::Point3;

    fn frame(dims: [u32; 3]) -> GridFrame {
        GridFrame {
            origin: Point3::ZERO,
            h: [1.0; 3],
            dims,
        }
    }

    fn field(n: usize, seed: f64) -> Vec<f64> {
        (0..n)
            .map(|e| 0.05 + 0.9 * ((e as f64 + seed) * 0.754_877_666).fract())
            .collect()
    }

    #[test]
    fn smooth_max_and_min_basics() {
        assert!((smax(&[0.5; 5]) - 0.5).abs() < 1e-14);
        assert_eq!(smax(&[0.0; 5]), 0.0);
        // Tiny values do not underflow (plain ξ⁴⁰ would).
        let s = smax(&[0.01, 0.0, 0.0, 0.0, 0.0]);
        assert!((s - 0.01_f64.powf(SMAX_P / smax_q())).abs() < 1e-15, "{s}");
        assert!((smin(0.3, 0.3) - 0.3).abs() < 1e-15);
        assert_eq!(smin(0.0, 0.0), 0.0);
        // Far apart, smin is the smaller value plus about √ε/2 = 0.005.
        assert!(smin(1.0, 0.0) < 0.006 && (smin(0.2, 1.0) - 0.205).abs() < 1e-4);
        let scaled = smax_parts(&[0.9, 0.2, 0.7, 0.0, 0.4], smax_q()).0;
        let plain = (0.9f64.powi(40) + 0.2f64.powi(40) + 0.7f64.powi(40) + 0.4f64.powi(40))
            .powf(1.0 / smax_q());
        assert!((scaled - plain).abs() < 1e-14, "{scaled} vs {plain}");
    }

    #[test]
    fn unsupported_material_is_removed_and_walls_at_the_stencil_slope_stay() {
        // A single column at x = 3 (supported) and a cell floating at layer 3 with nothing
        // below: the column stays, the floating cell goes.
        let f = frame([8, 1, 6]);
        let cells = vec![Cell::Design; f.elem_count()];
        let mut x = vec![0.0; f.elem_count()];
        for k in 0..6 {
            x[f.elem_index([3, 0, k])] = 1.0;
        }
        x[f.elem_index([6, 0, 3])] = 1.0;
        // A 45° staircase from the column: one cell further per layer.
        for k in 1..4 {
            x[f.elem_index([3 - k, 0, k])] = 1.0;
        }
        let mut out = vec![0.0; x.len()];
        am_filter(&f, &cells, AxisDir::PLUS_Z, &x, &mut out).unwrap();
        for k in 0..6 {
            assert!(out[f.elem_index([3, 0, k])] > 0.99);
        }
        for k in 1..4 {
            assert!(
                out[f.elem_index([3 - k, 0, k])] > 0.99,
                "staircase layer {k}"
            );
        }
        assert!(out[f.elem_index([6, 0, 3])] < 0.01);
        // −Z: the plate is at the top; the column stays, the staircase hangs.
        am_filter(&f, &cells, AxisDir::ALL[5], &x, &mut out).unwrap();
        assert!(out[f.elem_index([3, 0, 0])] > 0.99);
        assert!(out[f.elem_index([1, 0, 2])] < 0.02);
    }

    #[test]
    fn fixed_cells_pass_through_and_support() {
        let f = frame([3, 3, 3]);
        let mut cells = vec![Cell::Design; 27];
        // A preserve floating in the middle layer supports the cell above it.
        cells[f.elem_index([1, 1, 1])] = Cell::Preserve;
        cells[f.elem_index([0, 0, 1])] = Cell::Void;
        let mut x = vec![0.0; 27];
        x[f.elem_index([1, 1, 1])] = 1.0;
        x[f.elem_index([1, 1, 2])] = 1.0;
        let mut out = vec![0.0; 27];
        am_filter(&f, &cells, AxisDir::PLUS_Z, &x, &mut out).unwrap();
        assert_eq!(out[f.elem_index([1, 1, 1])], 1.0);
        assert!(out[f.elem_index([1, 1, 2])] > 0.99);
        assert_eq!(out[f.elem_index([0, 0, 1])], 0.0);
    }

    /// Done-when 1 (CPU part): adjoint against central differences, every direction.
    #[test]
    fn adjoint_matches_finite_differences() {
        let f = GridFrame {
            origin: Point3::ZERO,
            h: [1.0; 3],
            dims: [5, 4, 6],
        };
        let n = f.elem_count();
        let mut cells = vec![Cell::Design; n];
        cells[7] = Cell::Preserve;
        cells[31] = Cell::Void;
        let mut x = field(n, 0.3);
        x[7] = 1.0;
        x[31] = 0.0;
        let a: Vec<f64> = (0..n)
            .map(|e| ((e as f64 * 0.618_034).fract() - 0.4) * 2.0)
            .collect();
        for build in AxisDir::ALL {
            let filt = AmFilter::new(&f, &cells, build).unwrap();
            let j = |x: &[f64]| {
                let mut o = vec![0.0; n];
                filt.apply(x, &mut o);
                o.iter().zip(&a).map(|(o, a)| a * o * o).sum::<f64>()
            };
            let mut printed = vec![0.0; n];
            filt.apply(&x, &mut printed);
            let d: Vec<f64> = printed.iter().zip(&a).map(|(o, a)| 2.0 * a * o).collect();
            let mut g = vec![0.0; n];
            filt.apply_adjoint(&x, &printed, &d, &mut g);
            let gmax = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            for e in 0..n {
                if cells[e] != Cell::Design {
                    continue;
                }
                let h = 1e-6;
                let mut xp = x.clone();
                xp[e] += h;
                let mut xm = x.clone();
                xm[e] -= h;
                let fd = (j(&xp) - j(&xm)) / (2.0 * h);
                let rel = (fd - g[e]).abs() / gmax;
                assert!(
                    rel < 1e-5,
                    "{} elem {e}: fd {fd} vs {} ({rel:e})",
                    build.label(),
                    g[e]
                );
            }
        }
    }

    #[test]
    fn aspect_check() {
        let mut f = frame([4, 4, 4]);
        assert!(
            (check_aspect(&f, AxisDir::PLUS_Z, 45f64.to_radians()).unwrap() - 0.785).abs() < 1e-3
        );
        assert!(check_aspect(&f, AxisDir::PLUS_Z, 55f64.to_radians()).is_err());
        f.h[2] = 55f64.to_radians().tan();
        assert!(check_aspect(&f, AxisDir::PLUS_Z, 55f64.to_radians()).is_ok());
        // Build along X: h_x is the build size, y/z must agree.
        assert!(check_aspect(&f, AxisDir::ALL[0], 45f64.to_radians()).is_err());
        assert!(matches!(
            AmFilter::new(&f, &[Cell::Design; 3], AxisDir::PLUS_Z),
            Err(TopoptError::Invalid(_))
        ));
    }
}
