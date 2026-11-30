//! Quality checks for skins and fits (KH-14): boundary continuity between surfaces and
//! curve-to-surface / curve-to-curve deviation.
//!
//! All checks sample deterministically (`samples` equally spaced parameters including both
//! ends, at least 2) and use the certified global closest point of KH-13, so they are slow
//! (tens of µs to a fraction of a ms per sample) and meant for tests, validation and
//! diagnostics rather than inner loops.

use crate::{NurbsCurve3, NurbsSurface3, Side, Tolerance, Vec3};

/// Continuity measured along a shared boundary.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ContinuityReport {
    /// Largest gap between the boundaries, mm.
    pub g0_max: f64,
    /// Largest angle between the surface normals, rad (orientation ignored, in `[0, π/2]`).
    pub g1_max_angle: f64,
    /// Largest relative jump of the normal curvature across the boundary,
    /// `|κ_a − κ_b| / max(|κ_a|, |κ_b|, 1/D)` with `D` the bounding-box diagonal of both
    /// surfaces; `None` if no sample had well-defined curvatures.
    pub g2_max_rel: Option<f64>,
    /// Number of boundary samples.
    pub samples: usize,
}

/// Parameters `samples.max(2)` equally spaced over `(a, b)`, both ends included.
fn params((a, b): (f64, f64), samples: usize) -> impl Iterator<Item = f64> {
    let n = samples.max(2);
    (0..n).map(move |i| {
        if i + 1 == n {
            b
        } else {
            a + (b - a) * (i as f64 / (n - 1) as f64)
        }
    })
}

/// Surface parameters of boundary parameter `t` on `side`.
fn on_side(s: &NurbsSurface3, side: Side, t: f64) -> (f64, f64) {
    let [(u0, u1), (v0, v1)] = s.domain();
    match side {
        Side::UMin => (u0, t),
        Side::UMax => (u1, t),
        Side::VMin => (t, v0),
        Side::VMax => (t, v1),
    }
}

/// Unit normal and normal curvature in direction `d` (tangent to the surface) at `(u, v)`.
fn normal_and_curvature(
    s: &NurbsSurface3,
    u: f64,
    v: f64,
    d: Option<Vec3>,
) -> Option<(Vec3, Option<f64>)> {
    let sd = s.derivs(u, v, 2);
    let (su, sv) = (sd.d[1][0], sd.d[0][1]);
    let c = su.cross(sv);
    let scale = su.length() * sv.length();
    if !(c.length() > 1e-14 * scale && scale > 0.0) {
        return None;
    }
    let n = c.normalize();
    let Some(d) = d else {
        return Some((n, None));
    };
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = e * g - f * f;
    if det.is_nan() || det <= 0.0 {
        return Some((n, None));
    }
    let (bu, bv) = (d.dot(su), d.dot(sv));
    let alpha = (g * bu - f * bv) / det;
    let beta = (e * bv - f * bu) / det;
    let (l, m, nn) = (sd.d[2][0].dot(n), sd.d[1][1].dot(n), sd.d[0][2].dot(n));
    let first = alpha * alpha * e + 2.0 * alpha * beta * f + beta * beta * g;
    if first.is_nan() || first <= 0.0 {
        return Some((n, None));
    }
    let second = alpha * alpha * l + 2.0 * alpha * beta * m + beta * beta * nn;
    Some((n, Some(second / first)))
}

/// Continuity across the boundary `sa` of `a` and `sb` of `b`.
///
/// Every sample of `a`'s boundary is matched to the closest point of `b`'s boundary (so the
/// two may run in opposite directions or with different parametrisations). G1 compares the
/// unit normals, G2 the normal curvatures in the cross-boundary direction (in `a`'s tangent
/// plane, perpendicular to the boundary; `b`'s normal is aligned with `a`'s first). Samples
/// with a degenerate normal (collapsed edge, apex) are left out of G1 and G2.
pub fn boundary_continuity(
    a: &NurbsSurface3,
    sa: Side,
    b: &NurbsSurface3,
    sb: Side,
    samples: usize,
) -> ContinuityReport {
    let tol = Tolerance::DEFAULT;
    let ca = a.boundary(sa);
    let cb = b.boundary(sb);
    let diag = {
        let ba = a.bbox();
        let bb = b.bbox();
        ba.union(&bb).diagonal()
    };
    let inv_d = if diag > 0.0 { 1.0 / diag } else { 0.0 };
    let mut g0 = 0.0f64;
    let mut g1 = 0.0f64;
    let mut g2: Option<f64> = None;
    let mut n_samples = 0;
    for t in params(ca.domain(), samples) {
        n_samples += 1;
        let pa = ca.eval(t);
        let foot = cb.closest_point(pa, &tol);
        g0 = g0.max(foot.distance);
        let (ua, va) = on_side(a, sa, t);
        let (ub, vb) = on_side(b, sb, foot.t);
        let tangent = ca.derivs(t, 1)[1];
        let Some((na, _)) = normal_and_curvature(a, ua, va, None) else {
            continue;
        };
        let cross = na.cross(tangent);
        let dir = (cross.length() > 0.0).then(|| cross.normalize());
        let (Some((na, ka)), Some((nb, kb))) = (
            normal_and_curvature(a, ua, va, dir),
            normal_and_curvature(b, ub, vb, dir),
        ) else {
            continue;
        };
        let dot = na.dot(nb);
        let ang = na.cross(nb).length().atan2(dot.abs());
        g1 = g1.max(ang);
        if let (Some(ka), Some(kb)) = (ka, kb) {
            let kb = if dot < 0.0 { -kb } else { kb };
            let den = ka.abs().max(kb.abs()).max(inv_d);
            if den > 0.0 {
                let r = (ka - kb).abs() / den;
                g2 = Some(g2.map_or(r, |x: f64| x.max(r)));
            }
        }
    }
    ContinuityReport {
        g0_max: g0,
        g1_max_angle: g1,
        g2_max_rel: g2,
        samples: n_samples,
    }
}

/// Largest distance from `c` (at `samples` parameters) to the surface `s`, mm.
pub fn curve_surface_deviation(
    c: &NurbsCurve3,
    s: &NurbsSurface3,
    samples: usize,
    tol: &Tolerance,
) -> f64 {
    let mut worst = 0.0f64;
    let mut seed = None;
    for t in params(c.domain(), samples) {
        let f = s.closest_point(c.eval(t), seed, tol);
        seed = Some((f.u, f.v));
        worst = worst.max(f.distance);
    }
    worst
}

/// Two-sided deviation of `a` and `b`, mm: the larger of the largest distance from `a`'s
/// samples to `b` and from `b`'s samples to `a` (a sampled Hausdorff distance).
pub fn curve_curve_deviation(
    a: &NurbsCurve3,
    b: &NurbsCurve3,
    samples: usize,
    tol: &Tolerance,
) -> f64 {
    let one = |x: &NurbsCurve3, y: &NurbsCurve3| -> f64 {
        params(x.domain(), samples)
            .map(|t| y.closest_point(x.eval(t), tol).distance)
            .fold(0.0, f64::max)
    };
    one(a, b).max(one(b, a))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Plane, Point3, analytic};

    #[test]
    fn coplanar_patches_are_g2() {
        let a = analytic::plane_patch(&Plane::XY, (0.0, 1.0), (0.0, 1.0));
        let b = analytic::plane_patch(&Plane::XY, (1.0, 2.0), (0.0, 1.0));
        let r = boundary_continuity(&a, Side::UMax, &b, Side::UMin, 20);
        assert!(r.g0_max < 1e-12 && r.g1_max_angle < 1e-12);
        assert_eq!(r.samples, 20);
        assert!(r.g2_max_rel.is_some_and(|x| x < 1e-12));
    }

    #[test]
    fn offset_line_deviation() {
        let a = analytic::line(Point3::ZERO, Point3::X);
        let b = analytic::line(Point3::new(0.0, 0.5, 0.0), Point3::new(1.0, 0.5, 0.0));
        let d = curve_curve_deviation(&a, &b, 10, &Tolerance::DEFAULT);
        assert!((d - 0.5).abs() < 1e-12);
        let s = analytic::plane_patch(&Plane::XY, (0.0, 2.0), (0.0, 2.0));
        let lifted = analytic::line(Point3::new(0.5, 0.5, 0.25), Point3::new(1.0, 1.0, 0.25));
        let d = curve_surface_deviation(&lifted, &s, 10, &Tolerance::DEFAULT);
        assert!((d - 0.25).abs() < 1e-12);
    }
}
