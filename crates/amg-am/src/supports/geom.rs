//! Distance helpers for the support collision tests (f64, Ericson, *Real-Time Collision
//! Detection*, §5.1). The final check of a preview is the exact MESH-19 test; these only have
//! to be right up to rounding, and every caller keeps a positive margin.

use amg_core::glam::DVec3;

/// Closest point on the closed triangle `abc` to `p` (Ericson §5.1.5).
pub(crate) fn closest_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> DVec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = va + vb + vc;
    if denom.abs() <= f64::MIN_POSITIVE {
        // Degenerate triangle: the closest of its edges.
        let e = [(a, b), (b, c), (c, a)];
        return e
            .iter()
            .map(|&(s, t)| closest_on_segment(p, s, t))
            .min_by(|x, y| {
                (*x - p)
                    .length_squared()
                    .total_cmp(&(*y - p).length_squared())
            })
            .unwrap_or(a);
    }
    let v = vb / denom;
    let w = vc / denom;
    a + ab * v + ac * w
}

/// Closest point on segment `ab` to `p`.
pub(crate) fn closest_on_segment(p: DVec3, a: DVec3, b: DVec3) -> DVec3 {
    let ab = b - a;
    let l2 = ab.length_squared();
    if l2 <= 0.0 {
        return a;
    }
    a + ab * ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
}

/// Squared distance between segments `p1q1` and `p2q2` (Ericson §5.1.9).
pub(crate) fn seg_seg_dist2(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> f64 {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.length_squared();
    let e = d2.length_squared();
    let f = d2.dot(r);
    let eps = 1e-300;
    let (s, t);
    if a <= eps && e <= eps {
        return r.length_squared();
    }
    if a <= eps {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= eps {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s0 = if denom > 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1 - c2).length_squared()
}

/// Whether segment `pq` crosses the triangle `abc` (Möller–Trumbore, closed bounds; parallel
/// segments never cross: the edge distances cover them).
pub(crate) fn seg_crosses_tri(p: DVec3, q: DVec3, a: DVec3, b: DVec3, c: DVec3) -> bool {
    let dir = q - p;
    let e1 = b - a;
    let e2 = c - a;
    let h = dir.cross(e2);
    let det = e1.dot(h);
    let scale = e1.length() * e2.length() * dir.length();
    if det.abs() <= 1e-14 * scale || scale <= 0.0 {
        return false;
    }
    let inv = 1.0 / det;
    let s = p - a;
    let u = s.dot(h) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qv = s.cross(e1);
    let v = dir.dot(qv) * inv;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = e2.dot(qv) * inv;
    (0.0..=1.0).contains(&t)
}

/// Squared distance between segment `pq` and the closed triangle `abc`.
pub(crate) fn seg_tri_dist2(p: DVec3, q: DVec3, t: [DVec3; 3]) -> f64 {
    let [a, b, c] = t;
    if seg_crosses_tri(p, q, a, b, c) {
        return 0.0;
    }
    let dp = (closest_on_triangle(p, a, b, c) - p).length_squared();
    let dq = (closest_on_triangle(q, a, b, c) - q).length_squared();
    dp.min(dq)
        .min(seg_seg_dist2(p, q, a, b))
        .min(seg_seg_dist2(p, q, b, c))
        .min(seg_seg_dist2(p, q, c, a))
}

/// Squared distance between two closed triangles (0 when they intersect).
pub(crate) fn tri_tri_dist2(s: [DVec3; 3], t: [DVec3; 3]) -> f64 {
    let mut d = f64::INFINITY;
    for k in 0..3 {
        d = d.min(seg_tri_dist2(s[k], s[(k + 1) % 3], t));
        if d <= 0.0 {
            return 0.0;
        }
        d = d.min(seg_tri_dist2(t[k], t[(k + 1) % 3], s));
        if d <= 0.0 {
            return 0.0;
        }
    }
    d
}

/// A unit vector perpendicular to the unit vector `n` (deterministic).
pub(crate) fn any_perpendicular(n: DVec3) -> DVec3 {
    let helper = if n.x.abs() < 0.6 {
        DVec3::X
    } else if n.y.abs() < 0.6 {
        DVec3::Y
    } else {
        DVec3::Z
    };
    n.cross(helper).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: [DVec3; 3] = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(0.0, 1.0, 0.0),
    ];

    #[test]
    fn closest_point_regions() {
        let [a, b, c] = T;
        let q = closest_on_triangle(DVec3::new(0.2, 0.2, 3.0), a, b, c);
        assert!((q - DVec3::new(0.2, 0.2, 0.0)).length() < 1e-15);
        assert_eq!(closest_on_triangle(DVec3::new(-1.0, -1.0, 0.0), a, b, c), a);
        let q = closest_on_triangle(DVec3::new(1.0, 1.0, 0.0), a, b, c);
        assert!((q - DVec3::new(0.5, 0.5, 0.0)).length() < 1e-15);
        let q = closest_on_triangle(DVec3::new(0.5, -2.0, 1.0), a, b, c);
        assert!((q - DVec3::new(0.5, 0.0, 0.0)).length() < 1e-15);
    }

    #[test]
    fn segment_triangle_distance() {
        // Crossing.
        let d = seg_tri_dist2(DVec3::new(0.2, 0.2, -1.0), DVec3::new(0.2, 0.2, 1.0), T);
        assert!(d.abs() < 1e-24, "{d}");
        // Above, parallel.
        let d = seg_tri_dist2(DVec3::new(0.1, 0.1, 2.0), DVec3::new(0.3, 0.1, 2.0), T);
        assert!((d - 4.0).abs() < 1e-12);
        // Passing beside the hypotenuse, at distance 1 from the edge.
        let off = DVec3::new(1.0, 1.0, 0.0).normalize();
        let p = DVec3::new(0.5, 0.5, -1.0) + off;
        let d = seg_tri_dist2(p, p + DVec3::Z * 2.0, T);
        assert!((d - 1.0).abs() < 1e-12, "{d}");
        // Skew segments.
        let d = seg_seg_dist2(
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(0.5, -1.0, 1.0),
            DVec3::new(0.5, 1.0, 1.0),
        );
        assert!((d - 1.0).abs() < 1e-12);
    }

    #[test]
    fn triangle_distance() {
        let up = T.map(|p| p + DVec3::Z * 0.5);
        assert!((tri_tri_dist2(T, up) - 0.25).abs() < 1e-12);
        let cross = [
            DVec3::new(0.2, 0.2, -1.0),
            DVec3::new(0.3, 0.2, 1.0),
            DVec3::new(0.2, 0.3, 1.0),
        ];
        assert!(tri_tri_dist2(T, cross) < 1e-24);
        let n = DVec3::new(0.3, -0.4, 0.86).normalize();
        let u = any_perpendicular(n);
        assert!(u.dot(n).abs() < 1e-15 && (u.length() - 1.0).abs() < 1e-15);
    }
}
