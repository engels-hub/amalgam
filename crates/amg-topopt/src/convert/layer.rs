//! GEN-22: exact in-plane dilation of one layer of the support carve.
//!
//! GEN-21's carve dilates the layer below by first-order upwind steps of the 3D distance. That
//! is exact only where the field is linear across a sample; next to a thin plate or after
//! smoothing the slope changes from one sample to the next, the dilation falls a few per cent
//! short, and on a plate at exactly the overhang angle every shortfall is kept by the next
//! layer: the cut ratchets up the plate. Here the layer's zero contour is redistanced in the
//! plane instead (interface distances from the gradient, then 2D fast sweeping), so the
//! dilation by `r` is a subtraction and exact for straight contours.

use rayon::prelude::*;

/// Signed in-plane distance (negative inside) to the zero contour of the layer `f`
/// (`nu × nv` samples of spacing `c`, `u` fastest), capped at `cap`.
pub(super) fn layer_signed_distance(f: &[f32], nu: usize, nv: usize, c: f64, cap: f64) -> Vec<f32> {
    let n = nu * nv;
    #[allow(clippy::cast_possible_truncation, reason = "cap of a few mm in f32")]
    let capf = cap as f32;
    // Interface samples: |f| / |∇f| bounded by the axis crossings.
    let mut d: Vec<f32> = (0..n)
        .into_par_iter()
        .with_min_len(4096)
        .map(|k| {
            let (iu, iv) = (k % nu, k / nu);
            let p = f64::from(f[k]);
            if p == 0.0 {
                return 0.0;
            }
            let mut theta_min = f64::INFINITY;
            let mut g2 = 0.0;
            for (lo, hi) in [
                ((iu > 0).then(|| k - 1), (iu + 1 < nu).then(|| k + 1)),
                ((iv > 0).then(|| k - nu), (iv + 1 < nv).then(|| k + nu)),
            ] {
                let lo = lo.map(|i| f64::from(f[i]));
                let hi = hi.map(|i| f64::from(f[i]));
                let mut best: Option<(f64, f64)> = None;
                for (q, sign) in [(lo, -1.0), (hi, 1.0)] {
                    if let Some(q) = q
                        && (p < 0.0) != (q < 0.0)
                    {
                        let theta = c * p / (p - q);
                        if best.is_none_or(|(t, _)| theta < t) {
                            best = Some((theta, sign * (q - p) / c));
                        }
                    }
                }
                let g = match (best, lo, hi) {
                    (Some((theta, g)), _, _) => {
                        theta_min = theta_min.min(theta);
                        g
                    }
                    (None, Some(l), Some(h)) => (h - l) / (2.0 * c),
                    (None, Some(l), None) => (p - l) / c,
                    (None, None, Some(h)) => (h - p) / c,
                    (None, None, None) => 0.0,
                };
                g2 += g * g;
            }
            if theta_min.is_finite() {
                let v = if g2 > 0.0 {
                    (p.abs() / g2.sqrt()).min(theta_min)
                } else {
                    theta_min
                };
                #[allow(clippy::cast_possible_truncation, reason = "distance ≤ c")]
                let v = v as f32;
                v
            } else {
                f32::INFINITY
            }
        })
        .collect();
    let fixed: Vec<bool> = d.iter().map(|v| v.is_finite()).collect();
    if !fixed.iter().any(|&x| x) {
        // No contour in this layer: all inside or all outside.
        return f
            .iter()
            .map(|&v| if v < 0.0 { -capf } else { capf })
            .collect();
    }
    for v in &mut d {
        if !v.is_finite() {
            *v = capf;
        }
    }
    // 2D fast sweeping, 4 orderings, Godunov upwind.
    let h = c;
    for dir in 0..4u32 {
        let (fu, fv) = (dir & 1 == 0, dir & 2 == 0);
        for vv in 0..nv {
            let iv = if fv { vv } else { nv - 1 - vv };
            for uu in 0..nu {
                let iu = if fu { uu } else { nu - 1 - uu };
                let k = iu + nu * iv;
                if fixed[k] {
                    continue;
                }
                let a = f64::from((if iu > 0 { d[k - 1] } else { capf }).min(if iu + 1 < nu {
                    d[k + 1]
                } else {
                    capf
                }));
                let b = f64::from((if iv > 0 { d[k - nu] } else { capf }).min(if iv + 1 < nv {
                    d[k + nu]
                } else {
                    capf
                }));
                let (a, b) = if a <= b { (a, b) } else { (b, a) };
                let mut u = a + h;
                if u > b {
                    let disc = 2.0 * h * h - (a - b) * (a - b);
                    u = 0.5 * (a + b + disc.max(0.0).sqrt());
                }
                #[allow(clippy::cast_possible_truncation, reason = "distance")]
                let u = u as f32;
                if u < d[k] {
                    d[k] = u;
                }
            }
        }
    }
    d.iter()
        .zip(f)
        .map(|(&dist, &v)| if v < 0.0 { -dist } else { dist })
        .collect()
}

#[cfg(test)]
#[allow(
    clippy::float_cmp,
    clippy::needless_range_loop,
    reason = "exact distances and capped values; index ↔ coordinates"
)]
mod tests {
    use super::*;

    /// A circle's signed distance is reproduced from a non-distance field with the same zero
    /// contour (`|p|² − r²` scaled) within the reach the carve uses (a few cells), to a fraction
    /// of a cell (first-order fast sweeping on a curved front).
    #[test]
    fn circle_contour_is_redistanced() {
        let (nu, nv, c) = (64usize, 48usize, 0.25);
        let (cx, cy, r) = (7.9, 6.1, 3.3);
        let f: Vec<f32> = (0..nu * nv)
            .map(|k| {
                let (x, y) = ((k % nu) as f64 * c - cx, (k / nu) as f64 * c - cy);
                #[allow(clippy::cast_possible_truncation, reason = "test field")]
                let v = (0.3 * (x * x + y * y - r * r)) as f32;
                v
            })
            .collect();
        let d = layer_signed_distance(&f, nu, nv, c, 4.0);
        let mut worst = 0.0f64;
        for k in 0..nu * nv {
            let (x, y) = ((k % nu) as f64 * c - cx, (k / nu) as f64 * c - cy);
            let exact = (x * x + y * y).sqrt() - r;
            if exact.abs() < 4.0 * c {
                worst = worst.max((f64::from(d[k]) - exact).abs());
            }
        }
        eprintln!("circle: worst error {worst:.4} mm at cell {c}");
        assert!(worst < 0.15 * c, "worst error {worst} mm");
    }

    /// A straight contour at any angle from a linear non-distance field: the distance is exact up
    /// to f32 (gradient initialisation and Godunov are exact for planes), so subtracting `r`
    /// moves it by exactly `r`.
    #[test]
    fn straight_contour_is_exact() {
        let (nu, nv, c) = (40usize, 40usize, 0.5);
        for deg in [0.0f64, 17.0, 45.0, 62.0] {
            let (s, co) = deg.to_radians().sin_cos();
            let f: Vec<f32> = (0..nu * nv)
                .map(|k| {
                    let (x, y) = ((k % nu) as f64 * c, (k / nu) as f64 * c);
                    #[allow(clippy::cast_possible_truncation, reason = "test field")]
                    let v = (0.7 * (x * co + y * s - 9.3)) as f32;
                    v
                })
                .collect();
            let d = layer_signed_distance(&f, nu, nv, c, 6.0);
            for k in 0..nu * nv {
                let (x, y) = ((k % nu) as f64 * c, (k / nu) as f64 * c);
                let exact = x * co + y * s - 9.3;
                // Where the layer's edge is farther than the contour (a missing neighbour makes
                // Godunov one-sided there, and that error travels inward; the carve's layers have
                // empty padding around the material).
                let (xm, ym) = ((nu - 1) as f64 * c, (nv - 1) as f64 * c);
                let edge = x.min(y).min(xm - x).min(ym - y);
                if edge > exact.abs() + 2.0 * c && exact.abs() < 4.0 {
                    assert!(
                        (f64::from(d[k]) - exact).abs() < 1e-4,
                        "{deg}°: {} vs {exact} at ({x}, {y})",
                        d[k]
                    );
                }
            }
        }
    }

    #[test]
    fn layer_without_contour_is_capped() {
        let inside = vec![-1.0f32; 12];
        assert!(
            layer_signed_distance(&inside, 4, 3, 1.0, 2.5)
                .iter()
                .all(|&v| v == -2.5)
        );
        let outside = vec![1.0f32; 12];
        assert!(
            layer_signed_distance(&outside, 4, 3, 1.0, 2.5)
                .iter()
                .all(|&v| v == 2.5)
        );
    }
}
