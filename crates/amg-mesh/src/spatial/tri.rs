//! Exact-ish f64 triangle kernels: watertight ray test, closest point, solid angle.

use amg_core::{Point3, Vec3};

/// Which part of a triangle a closest point lies on. Vertex `i` is corner `i` of the face;
/// edge `i` runs from corner `i` to corner `(i + 1) % 3`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TriFeature {
    /// Corner 0, 1 or 2.
    Vertex(u8),
    /// Edge 0 (a-b), 1 (b-c) or 2 (c-a).
    Edge(u8),
    /// Interior of the face.
    Face,
}

/// Precomputed per-ray constants for the watertight test (Woop, Benthin & Wald 2013).
#[derive(Clone, Copy, Debug)]
pub(crate) struct RayPre {
    pub origin: Point3,
    kx: usize,
    ky: usize,
    kz: usize,
    sx: f64,
    sy: f64,
    sz: f64,
}

impl RayPre {
    pub fn new(origin: Point3, dir: Vec3) -> Self {
        let a = dir.abs();
        let kz = if a.x >= a.y && a.x >= a.z {
            0
        } else if a.y >= a.z {
            1
        } else {
            2
        };
        let mut kx = (kz + 1) % 3;
        let mut ky = (kx + 1) % 3;
        if dir[kz] < 0.0 {
            std::mem::swap(&mut kx, &mut ky);
        }
        let sz = 1.0 / dir[kz];
        Self {
            origin,
            kx,
            ky,
            kz,
            sx: dir[kx] * sz,
            sy: dir[ky] * sz,
            sz,
        }
    }

    /// Intersects the triangle; returns `(t, bary)` with `bary` the weights of `a, b, c`.
    /// Both faces are hit. Hits on a shared edge are reported for (at least) one of the two
    /// triangles; degenerate triangles are never hit.
    #[inline]
    pub fn hit(&self, a: Point3, b: Point3, c: Point3) -> Option<(f64, Vec3)> {
        let (kx, ky, kz) = (self.kx, self.ky, self.kz);
        let pa = a - self.origin;
        let pb = b - self.origin;
        let pc = c - self.origin;
        let ax = pa[kx] - self.sx * pa[kz];
        let ay = pa[ky] - self.sy * pa[kz];
        let bx = pb[kx] - self.sx * pb[kz];
        let by = pb[ky] - self.sy * pb[kz];
        let cx = pc[kx] - self.sx * pc[kz];
        let cy = pc[ky] - self.sy * pc[kz];
        let u = cx * by - cy * bx;
        let v = ax * cy - ay * cx;
        let w = bx * ay - by * ax;
        if (u < 0.0 || v < 0.0 || w < 0.0) && (u > 0.0 || v > 0.0 || w > 0.0) {
            return None;
        }
        let det = u + v + w;
        if det == 0.0 || !det.is_finite() {
            return None;
        }
        let t = (u * self.sz * pa[kz] + v * self.sz * pb[kz] + w * self.sz * pc[kz]) / det;
        if !t.is_finite() || t < 0.0 {
            return None;
        }
        let inv = 1.0 / det;
        Some((t, Vec3::new(u * inv, v * inv, w * inv)))
    }
}

/// Closest point on triangle `abc` to `p` (Ericson, *Real-Time Collision Detection* §5.1.5).
/// Returns `(point, bary, feature)`. Degenerate triangles fall back to the closest of their
/// edges/vertices.
pub(crate) fn closest_on_tri(
    p: Point3,
    a: Point3,
    b: Point3,
    c: Point3,
) -> (Point3, Vec3, TriFeature) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, Vec3::X, TriFeature::Vertex(0));
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, Vec3::Y, TriFeature::Vertex(1));
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let den = d1 - d3;
        let v = if den != 0.0 { d1 / den } else { 0.0 };
        return (a + ab * v, Vec3::new(1.0 - v, v, 0.0), TriFeature::Edge(0));
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, Vec3::Z, TriFeature::Vertex(2));
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let den = d2 - d6;
        let w = if den != 0.0 { d2 / den } else { 0.0 };
        return (a + ac * w, Vec3::new(1.0 - w, 0.0, w), TriFeature::Edge(2));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let den = (d4 - d3) + (d5 - d6);
        let w = if den != 0.0 { (d4 - d3) / den } else { 0.0 };
        return (
            b + (c - b) * w,
            Vec3::new(0.0, 1.0 - w, w),
            TriFeature::Edge(1),
        );
    }
    let den = va + vb + vc;
    if den == 0.0 || !den.is_finite() {
        return (a, Vec3::X, TriFeature::Vertex(0));
    }
    let inv = 1.0 / den;
    let (v, w) = (vb * inv, vc * inv);
    (
        a + ab * v + ac * w,
        Vec3::new(1.0 - v - w, v, w),
        TriFeature::Face,
    )
}

/// Triangles with `(2·area)² <= SLIVER_RATIO · L⁴` (`L` the longest edge, i.e. height at most
/// 0.01 `L`) use [`closest_on_tri_robust`]: the Gram-determinant form of [`closest_on_tri`]
/// loses about `eps · L⁴ / (2·area)²` relative accuracy in its barycentrics (MESH-30). Above
/// the threshold that is ≤ ~1e-11 relative, far inside 1e-9 mm. The threshold is kept low so
/// only true slivers change path: results on ordinary faces (and everything built on them,
/// e.g. the MESH-18 wrap goldens) stay bit-identical to MESH-03.
const SLIVER_RATIO: f64 = 1e-4;

/// True when `abc` is a sliver, a needle or degenerate (see [`SLIVER_RATIO`]); also true for
/// non-finite corners. Decided once per face at build time.
pub(crate) fn is_sliver(a: Point3, b: Point3, c: Point3) -> bool {
    let (ab, bc, ca) = (b - a, c - b, a - c);
    let l2 = ab
        .length_squared()
        .max(bc.length_squared())
        .max(ca.length_squared());
    let n2 = ab.cross(a - c).length_squared();
    // NaN (non-finite corners) and 0 > 0 (a point) count as slivers.
    n2.partial_cmp(&(SLIVER_RATIO * l2 * l2)) != Some(std::cmp::Ordering::Greater)
}

/// Closest point on triangle `abc` to `p`, well conditioned on slivers, needles and
/// degenerate triangles (MESH-30). The plane normal is the cross product of the two shortest
/// edges (the edges at the corner opposite the longest one), which is the best-conditioned
/// choice; `p` is projected along it and the barycentrics of the projection are signed areas
/// against that normal. Projections outside the triangle (and degenerate triangles) take the
/// closest of the three edges (clamped segment projection). Same return value and feature
/// convention as [`closest_on_tri`].
pub(crate) fn closest_on_tri_robust(
    p: Point3,
    a: Point3,
    b: Point3,
    c: Point3,
) -> (Point3, Vec3, TriFeature) {
    let (lab, lbc, lca) = (
        (b - a).length_squared(),
        (c - b).length_squared(),
        (a - c).length_squared(),
    );
    // Corner opposite the longest edge, then the other two in counter-clockwise order, so
    // `n` points the same way as `(b - a) × (c - a)`.
    let (o, x, y) = if lbc >= lab && lbc >= lca {
        (a, b, c)
    } else if lca >= lab {
        (b, c, a)
    } else {
        (c, a, b)
    };
    let n = (x - o).cross(y - o);
    let nn = n.length_squared();
    if nn > 0.0 && nn.is_finite() {
        let q = p - n * ((p - o).dot(n) / nn);
        let la = n.dot((b - q).cross(c - q));
        let lb = n.dot((c - q).cross(a - q));
        let lc = n.dot((a - q).cross(b - q));
        if la >= 0.0 && lb >= 0.0 && lc >= 0.0 {
            let s = la + lb + lc;
            if s > 0.0 {
                return (q, Vec3::new(la / s, lb / s, lc / s), TriFeature::Face);
            }
        }
    }
    // On the boundary: the closest of the three clamped segment projections (lowest edge
    // index on ties).
    let mut best: Option<(f64, Point3, Vec3, TriFeature)> = None;
    for (e, (s, t)) in [(a, b), (b, c), (c, a)].into_iter().enumerate() {
        let d = t - s;
        let l2 = d.length_squared();
        let u = if l2 > 0.0 {
            ((p - s).dot(d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (pt, feature) = if u <= 0.0 {
            (s, TriFeature::Vertex(e as u8))
        } else if u >= 1.0 {
            (t, TriFeature::Vertex(((e + 1) % 3) as u8))
        } else {
            (s + d * u, TriFeature::Edge(e as u8))
        };
        let dist = (p - pt).length_squared();
        if best.is_none_or(|(bd, ..)| dist < bd) {
            let mut w = [0.0; 3];
            w[e] = 1.0 - u;
            w[(e + 1) % 3] = u;
            best = Some((dist, pt, Vec3::from_array(w), feature));
        }
    }
    let (_, pt, bary, feature) = best.unwrap_or((f64::INFINITY, a, Vec3::X, TriFeature::Vertex(0)));
    // Vertex features carry exact unit weights.
    let bary = match feature {
        TriFeature::Vertex(0) => Vec3::X,
        TriFeature::Vertex(1) => Vec3::Y,
        TriFeature::Vertex(_) => Vec3::Z,
        _ => bary,
    };
    (pt, bary, feature)
}

/// Signed solid angle of `abc` seen from `q` divided by 4π (Van Oosterom & Strackee 1983).
/// Positive when `q` is on the inner side of a counter-clockwise (outward) triangle.
#[inline]
pub(crate) fn solid_angle_over_4pi(q: Point3, a: Point3, b: Point3, c: Point3) -> f64 {
    let (a, b, c) = (a - q, b - q, c - q);
    let (la, lb, lc) = (a.length(), b.length(), c.length());
    let num = a.dot(b.cross(c));
    let den = la * lb * lc + a.dot(b) * lc + a.dot(c) * lb + b.dot(c) * la;
    2.0 * num.atan2(den) / (4.0 * std::f64::consts::PI)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An orthonormal frame turned off the axes, so coordinates are not exactly representable.
    fn frame() -> (Vec3, Vec3, Vec3) {
        let u = Vec3::new(0.48, -0.6, 0.64).normalize();
        let v0 = Vec3::new(0.3, 0.9, 0.2);
        let v = (v0 - u * v0.dot(u)).normalize();
        (u, v, u.cross(v))
    }

    /// 12 mm × 3 µm slivers (needle and cap) at an offset origin: points above the interior
    /// at heights from 1 nm to 1 mm must give the height to 1e-12 mm, and points beside the
    /// long edges must give the in-plane/out-of-plane hypotenuse.
    #[test]
    fn robust_kernel_is_exact_on_slivers() {
        let (u, v, w) = frame();
        let o = Point3::new(37.25, -12.5, 81.0);
        let at = |s: f64, t: f64, h: f64| o + u * s + v * t + w * h;
        // needle: short edge 3 µm at s = 0; cap: apex at mid-length 3 µm off the base.
        let tris = [
            [
                at(0.0, 0.0, 0.0),
                at(12.0, 0.0015, 0.0),
                at(0.0, 0.003, 0.0),
            ],
            [at(0.0, 0.0, 0.0), at(12.0, 0.0, 0.0), at(6.0, 0.003, 0.0)],
        ];
        let (mut worst_robust, mut worst_ericson) = (0.0f64, 0.0f64);
        for [a, b, c] in tris {
            assert!(is_sliver(a, b, c));
            for h in [1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 0.1, 1.0] {
                for [x, y, z] in [
                    [0.3, 0.3, 0.4],
                    [0.1, 0.8, 0.1],
                    [0.45, 0.1, 0.45],
                    [0.05, 0.05, 0.9],
                    [0.9, 0.05, 0.05],
                ] {
                    for sign in [1.0, -1.0] {
                        let p = a * x + b * y + c * z + w * (sign * h);
                        let (q, bary, f) = closest_on_tri_robust(p, a, b, c);
                        assert_eq!(f, TriFeature::Face);
                        let d = (q - p).length();
                        worst_robust = worst_robust.max((d - h).abs());
                        let (qe, _, _) = closest_on_tri(p, a, b, c);
                        worst_ericson = worst_ericson.max(((qe - p).length() - h).abs());
                        let back = a * bary.x + b * bary.y + c * bary.z;
                        assert!((back - q).length() < 1e-11, "{back:?} vs {q:?}");
                    }
                }
            }
            // beside the triangle: 2 µm outside edge a-b (in the plane), 1 µm up
            let e = (b - a).normalize();
            let mut out = w.cross(e);
            if out.dot(c - a) > 0.0 {
                out = -out;
            }
            let p = a + (b - a) * 0.25 + out * 0.002 + w * 0.001;
            let (q, _, f) = closest_on_tri_robust(p, a, b, c);
            assert!(matches!(f, TriFeature::Edge(_)));
            let want = (0.002f64 * 0.002 + 0.001 * 0.001).sqrt();
            assert!(((q - p).length() - want).abs() < 1e-12);
        }
        eprintln!(
            "sliver distance error: robust {worst_robust:e} mm, Gram form {worst_ericson:e} mm"
        );
        assert!(worst_robust < 1e-12, "{worst_robust:e}");
    }

    #[test]
    fn robust_kernel_agrees_with_ericson_on_good_triangles() {
        let (a, b, c) = (
            Point3::new(0.1, 0.2, 0.3),
            Point3::new(2.0, 0.1, -0.4),
            Point3::new(0.7, 1.9, 0.5),
        );
        assert!(!is_sliver(a, b, c));
        let mut seed = 7u64;
        let mut r = || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            ((seed >> 11) as f64 / (1u64 << 53) as f64) * 8.0 - 4.0
        };
        for _ in 0..20_000 {
            let p = Point3::new(r(), r(), r());
            let (q0, _, _) = closest_on_tri(p, a, b, c);
            let (q1, b1, _) = closest_on_tri_robust(p, a, b, c);
            assert!((q0 - q1).length() < 1e-12, "{p:?}: {q0:?} vs {q1:?}");
            assert!(((q0 - p).length() - (q1 - p).length()).abs() < 1e-12);
            assert!((a * b1.x + b * b1.y + c * b1.z - q1).length() < 1e-12);
        }
    }

    #[test]
    fn robust_kernel_on_degenerate_triangles() {
        let p = Point3::new(1.0, 1.0, 0.0);
        // collinear
        let (q, _, f) = closest_on_tri_robust(p, Point3::ZERO, Point3::X * 2.0, Point3::X);
        assert_eq!(q, Point3::new(1.0, 0.0, 0.0));
        assert!(matches!(f, TriFeature::Edge(_) | TriFeature::Vertex(_)));
        // a point
        let (q, bary, f) = closest_on_tri_robust(p, Point3::X, Point3::X, Point3::X);
        assert_eq!((q, bary, f), (Point3::X, Vec3::X, TriFeature::Vertex(0)));
        assert!(is_sliver(Point3::X, Point3::X, Point3::X));
        assert!(is_sliver(Point3::ZERO, Point3::NAN, Point3::X));
    }
}
