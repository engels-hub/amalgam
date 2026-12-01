//! Exact signed distance functions of the primitives (Quilez's formulas), generic over
//! [`Real`] so the value and gradient evaluators share one implementation.
//!
//! Every function takes the parameter slice the tape stores for its primitive (layout below)
//! and a point in the primitive's local frame. All are exact Euclidean distances, hence
//! 1-Lipschitz.

use super::real::Real;

#[inline(always)]
fn len2<T: Real>(x: T, y: T) -> T {
    (x * x + y * y).sqrt()
}

#[inline(always)]
fn len3<T: Real>(x: T, y: T, z: T) -> T {
    (x * x + y * y + z * z).sqrt()
}

/// Params `[r]`.
#[inline(always)]
pub(crate) fn sphere<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    len3(p[0], p[1], p[2]) - T::c(k[0])
}

/// Params `[hx, hy, hz, corner_r]`: the box `[-h, h]` with edges and corners rounded by
/// `corner_r` (≤ min h).
#[inline(always)]
pub(crate) fn rounded_box<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    let cr = k[3];
    let z = T::c(0.0);
    let q = [
        p[0].abs() - T::c(k[0] - cr),
        p[1].abs() - T::c(k[1] - cr),
        p[2].abs() - T::c(k[2] - cr),
    ];
    let outside = len3(q[0].max(z), q[1].max(z), q[2].max(z));
    let inside = q[0].max(q[1].max(q[2])).min(z);
    outside + inside - T::c(cr)
}

/// Params `[r, half_h]`: capped cylinder on the Z axis, centred.
#[inline(always)]
pub(crate) fn cylinder<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    let z = T::c(0.0);
    let dx = len2(p[0], p[1]) - T::c(k[0]);
    let dy = p[2].abs() - T::c(k[1]);
    dx.max(dy).min(z) + len2(dx.max(z), dy.max(z))
}

/// Params `[ax, ay, az, bx, by, bz, r]`.
#[inline(always)]
pub(crate) fn capsule<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    let pa = [p[0] - T::c(k[0]), p[1] - T::c(k[1]), p[2] - T::c(k[2])];
    let ba = [k[3] - k[0], k[4] - k[1], k[5] - k[2]];
    let bb = ba[0] * ba[0] + ba[1] * ba[1] + ba[2] * ba[2];
    let h = if bb > 0.0 {
        (pa[0] * T::c(ba[0]) + pa[1] * T::c(ba[1]) + pa[2] * T::c(ba[2]))
            .div_c(bb)
            .clamp01()
    } else {
        T::c(0.0)
    };
    len3(
        pa[0] - T::c(ba[0]) * h,
        pa[1] - T::c(ba[1]) * h,
        pa[2] - T::c(ba[2]) * h,
    ) - T::c(k[6])
}

/// Params `[r0, r1, h]`: capped cone on the Z axis, radius `r0` at z = 0 and `r1` at z = h.
#[inline(always)]
pub(crate) fn cone<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    let (r1, r2, hh) = (k[0], k[1], 0.5 * k[2]);
    let qx = len2(p[0], p[1]);
    let qy = p[2] - T::c(hh);
    // k1 = (r2, hh), k2 = (r2 − r1, 2 hh).
    let (k2x, k2y) = (r2 - r1, 2.0 * hh);
    let rr = if qy.val() < 0.0 { r1 } else { r2 };
    let cax = qx - qx.min(T::c(rr));
    let cay = qy.abs() - T::c(hh);
    let t = ((T::c(r2) - qx) * T::c(k2x) + (T::c(hh) - qy) * T::c(k2y))
        .div_c(k2x * k2x + k2y * k2y)
        .clamp01();
    let cbx = qx - T::c(r2) + T::c(k2x) * t;
    let cby = qy - T::c(hh) + T::c(k2y) * t;
    let d = (cax * cax + cay * cay).min(cbx * cbx + cby * cby).sqrt();
    if cbx.val() < 0.0 && cay.val() < 0.0 {
        -d
    } else {
        d
    }
}

/// Params `[major, minor]`: torus in the XY plane.
#[inline(always)]
pub(crate) fn torus<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    let qx = len2(p[0], p[1]) - T::c(k[0]);
    len2(qx, p[2]) - T::c(k[1])
}

/// Params `[nx, ny, nz, offset]` with a unit normal: `n·p − offset`.
#[inline(always)]
pub(crate) fn half_space<T: Real>(k: &[f64], p: &[T; 3]) -> T {
    p[0] * T::c(k[0]) + p[1] * T::c(k[1]) + p[2] * T::c(k[2]) - T::c(k[3])
}

/// Quadratic polynomial smooth minimum (Quilez) with blend radius `k > 0`. Equals `min` when
/// `|a − b| ≥ k`; never below `min − k/4`; partial derivatives in `[0, 1]` summing to 1.
#[inline(always)]
pub(crate) fn smin<T: Real>(a: T, b: T, k: f64) -> T {
    let h = (T::c(k) - (a - b).abs()).max(T::c(0.0)).div_c(k);
    a.min(b) - h * h * T::c(0.25 * k)
}

/// Ramp `[i0, i1, o0, o1, curve]` (curve 0 = linear, 1 = smoothstep); output clamped.
#[inline(always)]
pub(crate) fn ramp<T: Real>(k: &[f64], x: T) -> T {
    let u = (x - T::c(k[0])).div_c(k[1] - k[0]).clamp01();
    let u = if k[4] != 0.0 {
        u * u * (T::c(3.0) - u - u)
    } else {
        u
    };
    T::c(k[2]) + u * T::c(k[3] - k[2])
}
