//! GEN-22: layer-sheared resampling of an additive outcome's density (anisotropic voxels).
//!
//! GEN-06's filter lets a cell of layer `k + 1` rest on any cell of its plus stencil in layer
//! `k`, so the optimum's α-steep members are staircases that shift one cell per layer. At
//! α ≠ 45° the layers are `h tan α` tall and trilinear interpolation between layer centres
//! reconstructs such a staircase badly: a one-cell chain pinches to zero thickness at every
//! layer boundary (its cells only touch along an edge) and a two-cell band gets a wavy
//! underside whose local slope swings between about 35° and 70° at 55°. The support carve
//! then cuts every flat part, and since the band is exactly at α the cuts never recover.
//!
//! Here the value between the centres of layers `k` and `k + 1` (fraction `t`) is the largest
//! of
//! - for each plus-stencil shift `s` (none, ±u, ±v), the in-plane bilinear interpolation of
//!   the pair weights `min(ρ_k(A), ρ_{k+1}(A + s))` (located at `A`), evaluated at `p − t·s`:
//!   every pair of connected cells contributes its footprint swept linearly from `A` to
//!   `A + s`, so a staircase becomes a straight α-steep band and a chain stays as thick as
//!   its cells (`s = 0` is the vertical overlap);
//! - the *caps*: `(1 − t)` times the bilinear weight of cells of layer `k` with no partner in
//!   layer `k + 1` (`min(ρ_k(A), 1 − max_s ρ_{k+1}(A + s))`), and `t` times the same for
//!   layer `k + 1` looking down. A top or bottom face then lies on the cell face, as with
//!   trilinear interpolation.
//!
//! Every swept footprint lies in the Minkowski combination `(1 − t) F_k + t F_{k+1}` of the
//! two layers' footprints, so nothing is added outside the local convex morph, and a pair is
//! formed only by stencil neighbours that are both solid: two posts one cell apart are not
//! bridged. The relation is symmetric in the two layers, so the field does not depend on the
//! sign of the build direction.

use amg_core::Point3;

use crate::grid::GridFrame;

/// In-plane shifts of GEN-06's plus stencil, in cells along `(u, v)`.
const SHIFTS: [(i64, i64); 5] = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)];

/// Pair and cap weights of every pair of adjacent layers along the build axis.
pub(super) struct ShearLayers {
    origin: Point3,
    h: [f64; 3],
    /// Build axis and the two in-plane axes (`u < v`).
    axes: [usize; 3],
    nu: usize,
    nv: usize,
    na: usize,
    /// `pairs[k][s]`: weights of the pairs (layer `k`, layer `k + 1`) for shift `s`, per cell
    /// of layer `k` (`iu + nu · iv`), `k < na − 1`.
    pairs: Vec<[Vec<f32>; 5]>,
    /// `up[k]`: cells of layer `k` with no partner in layer `k + 1` (all of the top layer).
    up: Vec<Vec<f32>>,
    /// `down[k]`: cells of layer `k` with no partner in layer `k − 1` (all of the first layer).
    down: Vec<Vec<f32>>,
}

impl ShearLayers {
    /// Weights of `density` (per element, the frame's x-fastest order) for layers along
    /// `axis`.
    /// `anchor` marks cells left out of `density` that still carry material (the preserve
    /// cells when exact preserve bodies are given): a design cell pairs with them, so a member
    /// leaving a preserve diagonally is swept from the preserve cell, but two anchor cells
    /// make no pair.
    pub(super) fn new(
        frame: &GridFrame,
        density: &[f32],
        anchor: Option<&[bool]>,
        axis: usize,
    ) -> ShearLayers {
        let (u, v) = match axis {
            0 => (1, 2),
            1 => (0, 2),
            _ => (0, 1),
        };
        let dims = frame.dims.map(|d| d as usize);
        let (nu, nv, na) = (dims[u], dims[v], dims[axis]);
        let n = nu * nv;
        let elem = |iu: i64, iv: i64, k: usize| -> Option<usize> {
            if iu < 0 || iv < 0 || iu >= nu as i64 || iv >= nv as i64 {
                return None;
            }
            let mut ijk = [0usize; 3];
            ijk[u] = iu as usize;
            ijk[v] = iv as usize;
            ijk[axis] = k;
            Some(ijk[0] + dims[0] * (ijk[1] + dims[1] * ijk[2]))
        };
        let rho =
            |iu: i64, iv: i64, k: usize| -> f32 { elem(iu, iv, k).map_or(0.0, |e| density[e]) };
        let is_anchor = |iu: i64, iv: i64, k: usize| -> bool {
            anchor.is_some_and(|a| elem(iu, iv, k).is_some_and(|e| a[e]))
        };
        // A partner's weight: its density, or 1 for an anchor cell.
        let solid = |iu: i64, iv: i64, k: usize| -> f32 {
            if is_anchor(iu, iv, k) {
                1.0
            } else {
                rho(iu, iv, k)
            }
        };
        // Weight of the pair (A in layer k, B in layer k2): both solid, not both anchors.
        let pair = |a: (i64, i64), k: usize, b: (i64, i64), k2: usize| -> f32 {
            match (is_anchor(a.0, a.1, k), is_anchor(b.0, b.1, k2)) {
                (true, true) => 0.0,
                (true, false) => rho(b.0, b.1, k2),
                (false, true) => rho(a.0, a.1, k),
                (false, false) => rho(a.0, a.1, k).min(rho(b.0, b.1, k2)),
            }
        };
        let layer = |k: usize| -> Vec<f32> {
            (0..n)
                .map(|c| rho((c % nu) as i64, (c / nu) as i64, k))
                .collect()
        };
        // Most a cell touches in layer `other` through the stencil.
        let partner = |other: usize| -> Vec<f32> {
            (0..n)
                .map(|c| {
                    let (iu, iv) = ((c % nu) as i64, (c / nu) as i64);
                    SHIFTS
                        .iter()
                        .map(|&(du, dv)| solid(iu + du, iv + dv, other))
                        .fold(0.0f32, f32::max)
                })
                .collect()
        };
        let cap = |own: Vec<f32>, partner: Option<Vec<f32>>| -> Vec<f32> {
            match partner {
                None => own,
                Some(p) => own.iter().zip(&p).map(|(&a, &b)| a.min(1.0 - b)).collect(),
            }
        };
        let mut pairs = Vec::with_capacity(na.saturating_sub(1));
        for k in 0..na.saturating_sub(1) {
            pairs.push(SHIFTS.map(|(du, dv)| {
                (0..n)
                    .map(|c| {
                        let (iu, iv) = ((c % nu) as i64, (c / nu) as i64);
                        pair((iu, iv), k, (iu + du, iv + dv), k + 1)
                    })
                    .collect::<Vec<f32>>()
            }));
        }
        let up = (0..na)
            .map(|k| cap(layer(k), (k + 1 < na).then(|| partner(k + 1))))
            .collect();
        let down = (0..na)
            .map(|k| cap(layer(k), (k > 0).then(|| partner(k - 1))))
            .collect();
        ShearLayers {
            origin: frame.origin,
            h: frame.h,
            axes: [axis, u, v],
            nu,
            nv,
            na,
            pairs,
            up,
            down,
        }
    }

    /// Bilinear value of the cell-centred layer array `w` at centre coordinates `(x, y)`; 0
    /// outside.
    fn bilinear(&self, w: &[f32], x: f64, y: f64) -> f64 {
        let (fx, fy) = (x.floor(), y.floor());
        let (tx, ty) = (x - fx, y - fy);
        let (i0, j0) = (fx as i64, fy as i64);
        let at = |i: i64, j: i64| -> f64 {
            if i < 0 || j < 0 || i >= self.nu as i64 || j >= self.nv as i64 {
                0.0
            } else {
                f64::from(w[i as usize + self.nu * j as usize])
            }
        };
        (1.0 - ty) * ((1.0 - tx) * at(i0, j0) + tx * at(i0 + 1, j0))
            + ty * ((1.0 - tx) * at(i0, j0 + 1) + tx * at(i0 + 1, j0 + 1))
    }

    /// The sheared density at `p` (0 outside the grid's reach).
    pub(super) fn at(&self, p: Point3) -> f32 {
        let [a, u, v] = self.axes;
        let w = (p[a] - self.origin[a]) / self.h[a] - 0.5;
        let x = (p[u] - self.origin[u]) / self.h[u] - 0.5;
        let y = (p[v] - self.origin[v]) / self.h[v] - 0.5;
        let kf = w.floor();
        let t = w - kf;
        let k = kf as i64;
        let na = self.na as i64;
        let mut best = 0.0f64;
        if k >= 0 && k + 1 < na {
            let k = k as usize;
            for (s, &(du, dv)) in SHIFTS.iter().enumerate() {
                let val = self.bilinear(&self.pairs[k][s], x - t * du as f64, y - t * dv as f64);
                best = best.max(val);
            }
        }
        if k >= 0 && k < na {
            best = best.max((1.0 - t) * self.bilinear(&self.up[k as usize], x, y));
        }
        if k + 1 >= 0 && k + 1 < na {
            best = best.max(t * self.bilinear(&self.down[(k + 1) as usize], x, y));
        }
        best as f32
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact weights; index ↔ coordinates")]
mod tests {
    use super::*;

    fn frame(dims: [u32; 3]) -> GridFrame {
        GridFrame {
            origin: Point3::ZERO,
            h: [1.0, 1.0, 55f64.to_radians().tan()],
            dims,
        }
    }

    fn idx(f: &GridFrame, [i, j, k]: [u32; 3]) -> usize {
        (i + f.dims[0] * (j + f.dims[1] * k)) as usize
    }

    /// A one-cell staircase (cell `(2 + k, 2, k)` in layer `k`) is swept into a straight rod:
    /// between two layer centres the value stays 1 along the line joining the cell centres,
    /// and it is 0 half a cell beside it.
    #[test]
    fn staircase_is_swept_along_its_axis() {
        let f = frame([8, 5, 4]);
        let mut d = vec![0.0f32; f.elem_count()];
        for k in 0..4 {
            d[idx(&f, [2 + k, 2, k])] = 1.0;
        }
        let s = ShearLayers::new(&f, &d, None, 2);
        let hz = f.h[2];
        for k in 0..3u32 {
            for t in [0.0, 0.25, 0.5, 0.75] {
                let x = 2.5 + f64::from(k) + t;
                let z = (f64::from(k) + 0.5 + t) * hz;
                assert!(
                    (s.at(Point3::new(x, 2.5, z)) - 1.0).abs() < 1e-6,
                    "k {k} t {t}"
                );
                assert!(s.at(Point3::new(x - 1.0, 2.5, z)) < 1e-6, "k {k} t {t}");
                assert!(s.at(Point3::new(x + 1.0, 2.5, z)) < 1e-6, "k {k} t {t}");
            }
        }
        // Trilinear interpolation would give 0.25 at the midpoint between two steps.
        let mid = Point3::new(3.0, 2.5, hz);
        assert_eq!(s.at(mid), 1.0);
    }

    /// Two posts one cell apart in the plane are not bridged, and a top cap ends on the cell
    /// face (value 0.5 at the face).
    #[test]
    fn separate_posts_stay_separate_and_caps_end_on_faces() {
        let f = frame([7, 3, 3]);
        let mut d = vec![0.0f32; f.elem_count()];
        for k in 0..3 {
            d[idx(&f, [1, 1, k])] = 1.0;
            d[idx(&f, [3, 1, k])] = 1.0;
        }
        let s = ShearLayers::new(&f, &d, None, 2);
        let hz = f.h[2];
        for z in [0.6, 1.0, 1.5, 2.0] {
            assert!(
                s.at(Point3::new(2.5, 1.5, z * hz)) < 0.5,
                "bridged at z {z}"
            );
            assert!(s.at(Point3::new(1.5, 1.5, z * hz)) > 0.99);
        }
        assert!((s.at(Point3::new(1.5, 1.5, 3.0 * hz)) - 0.5).abs() < 1e-6);
    }

    /// Anchor cells (preserve cells left out of the density) pair with design cells, not
    /// with each other.
    #[test]
    fn anchors_pair_with_design_cells_only() {
        let f = frame([6, 3, 2]);
        let mut d = vec![0.0f32; f.elem_count()];
        let mut anchor = vec![false; f.elem_count()];
        anchor[idx(&f, [1, 1, 0])] = true;
        d[idx(&f, [2, 1, 1])] = 1.0;
        anchor[idx(&f, [4, 1, 0])] = true;
        anchor[idx(&f, [4, 1, 1])] = true;
        let s = ShearLayers::new(&f, &d, Some(&anchor), 2);
        let hz = f.h[2];
        // The design cell leaving the anchor diagonally is swept from it.
        assert!((s.at(Point3::new(2.0, 1.5, hz)) - 1.0).abs() < 1e-6);
        // The anchor column adds nothing by itself.
        assert!(s.at(Point3::new(4.5, 1.5, hz)) < 1e-6);
    }
}
