//! Self-interference of the own engine's skin (KH-08), in Rust on the NURBS patches.
//!
//! OCCT's `BOPAlgo_ArgumentAnalyzer` takes about 400 ms on a typical 6 × 8 loft (its
//! face/face intersections between neighbouring B-spline faces), which alone breaks the
//! 300 ms budget of a validated loft. The own engine knows its patches, so it checks them
//! directly:
//!
//! 1. Every patch is sampled on a grid (each knot span in [`PER_SPAN`] steps, at least
//!    [`MIN_STEPS`] per direction; v at the union of all patches' v-knots, so neighbouring
//!    patches share their boundary samples) and split into triangles. Samples are merged by
//!    position, so triangles of neighbouring patches that meet on a shared boundary (or at an
//!    apex, or across the seam of a closed loft) share vertices.
//! 2. Triangle pairs whose boxes overlap (sweep and prune along x) and that share no vertex are
//!    tested exactly: an edge of one crossing the interior of the other is an interference.
//! 3. Each cap (a planar polygon through the boundary samples of its section) is crossed by no
//!    lateral triangle edge that does not touch the cap's boundary.
//!
//! The test sees crossings deeper than the sampling's chord error; touching or nearly touching
//! sheets closer than that are not reported (and a crossing narrower than a triangle may be
//! missed).
//!
//! The results of the OCCT engines get the same crossing test on OCCT's tessellation
//! ([`mesh_interference`]; shared edges are discretised once, so neighbouring faces share
//! their boundary vertices). OCCT's own `BOPAlgo_ArgumentAnalyzer` is not used: besides its
//! cost it flags every closed one-face lateral (a face meeting itself at its seam) and ran for
//! more than ten minutes on 14-patch random stacks (KH-08 log).

use std::collections::HashMap;

use amg_core::{Point3, Vec3};
use amg_nurbs::{NurbsSurface3, UV};

/// Samples per knot span.
const PER_SPAN: usize = 4;
/// Minimum steps per direction and patch.
const MIN_STEPS: usize = 8;
/// At most this many interference points are reported.
const MAX_POINTS: usize = 32;

/// A planar cap: its boundary polygon (closed, in order) on a plane.
pub(crate) struct Cap {
    /// Boundary points in order.
    pub boundary: Vec<Point3>,
}

/// Points where the patches (and caps) interfere; empty when they do not.
pub(crate) fn interference(patches: &[NurbsSurface3], caps: &[Cap]) -> Vec<Point3> {
    let Some(mesh) = Mesh::of(patches) else {
        return Vec::new();
    };
    let mut hits = mesh.crossings();
    for cap in caps {
        if hits.len() >= MAX_POINTS {
            break;
        }
        hits.extend(mesh.cap_crossings(cap));
    }
    hits.truncate(MAX_POINTS);
    hits
}

/// Points where the triangles of a welded mesh (`positions`, `tris` with shared vertices on
/// shared edges, such as [`crate::TessMesh::to_indexed_parts`]) cross, triangles within
/// [`MESH_RINGS`] edges of each other excepted. Used for the results of the OCCT engines
/// (KH-08).
pub(crate) fn mesh_interference(points: Vec<Point3>, tris: Vec<[u32; 3]>) -> Vec<Point3> {
    let (lo, hi) = points.iter().fold(
        (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), p| (lo.min(*p), hi.max(*p)),
    );
    let size = (hi - lo).length();
    if !size.is_finite() || size <= 0.0 {
        return Vec::new();
    }
    Mesh {
        points,
        tris,
        size,
        rings: MESH_RINGS,
    }
    .crossings()
}

/// Triangles of an OCCT mesh this close (in edges) are never reported: OCCT's tessellation
/// folds locally next to apexes and in tight twists, at places that move or vanish with the
/// mesh quality (KH-08 log), while a real interference meets parts of the surface far apart.
const MESH_RINGS: usize = 2;

/// Parameters of one direction: every knot span in [`PER_SPAN`] steps, at least [`MIN_STEPS`]
/// in all.
fn params(knots: &[f64], domain: (f64, f64)) -> Vec<f64> {
    let mut breaks: Vec<f64> = knots
        .iter()
        .copied()
        .filter(|k| *k >= domain.0 && *k <= domain.1)
        .collect();
    breaks.dedup();
    let spans = breaks.len().saturating_sub(1).max(1);
    let per = PER_SPAN.max(MIN_STEPS.div_ceil(spans));
    let mut out = Vec::with_capacity(spans * per + 1);
    for w in breaks.windows(2) {
        for i in 0..per {
            #[allow(clippy::cast_precision_loss, reason = "small counts")]
            out.push(w[0] + (w[1] - w[0]) * i as f64 / per as f64);
        }
    }
    out.push(domain.1);
    out
}

struct Mesh {
    points: Vec<Point3>,
    tris: Vec<[u32; 3]>,
    /// Diagonal of the whole box (scales the tolerances).
    size: f64,
    /// Triangles whose vertices are this many edges apart or closer are not tested (0: only
    /// triangles that share a vertex are skipped).
    rings: usize,
}

impl Mesh {
    fn of(patches: &[NurbsSurface3]) -> Option<Mesh> {
        let first = patches.first()?;
        // One v sampling for all patches: the union of their v-knots.
        let mut vknots: Vec<f64> = patches
            .iter()
            .flat_map(|p| p.knots(UV::V).as_slice().to_vec())
            .collect();
        vknots.sort_by(f64::total_cmp);
        let vs = params(&vknots, first.domain()[1]);
        let mut grids: Vec<(Vec<f64>, Vec<Point3>)> = Vec::with_capacity(patches.len());
        let mut lo = Vec3::splat(f64::INFINITY);
        let mut hi = Vec3::splat(f64::NEG_INFINITY);
        for p in patches {
            let us = params(p.knots(UV::U).as_slice(), p.domain()[0]);
            let mut pts = Vec::with_capacity(us.len() * vs.len());
            for &u in &us {
                for &v in &vs {
                    let q = p.eval(u, v);
                    lo = lo.min(q);
                    hi = hi.max(q);
                    pts.push(q);
                }
            }
            grids.push((us, pts));
        }
        let size = (hi - lo).length().max(1e-9);
        // Merge samples by position (quantised to 1e-9 of the size).
        let quantum = 1e-9 * size;
        let mut index: HashMap<[i64; 3], u32> = HashMap::new();
        let mut points: Vec<Point3> = Vec::new();
        let mut id = |q: Point3| {
            #[allow(clippy::cast_possible_truncation, reason = "quantised coordinates")]
            let key = [
                (q.x / quantum).round() as i64,
                (q.y / quantum).round() as i64,
                (q.z / quantum).round() as i64,
            ];
            *index.entry(key).or_insert_with(|| {
                #[allow(clippy::cast_possible_truncation, reason = "far fewer than 2^32")]
                let n = points.len() as u32;
                points.push(q);
                n
            })
        };
        let nv = vs.len();
        let mut tris = Vec::new();
        for (us, pts) in &grids {
            let ids: Vec<u32> = pts.iter().map(|q| id(*q)).collect();
            for i in 0..us.len() - 1 {
                for j in 0..nv - 1 {
                    let a = ids[i * nv + j];
                    let b = ids[(i + 1) * nv + j];
                    let c = ids[(i + 1) * nv + j + 1];
                    let d = ids[i * nv + j + 1];
                    for t in [[a, b, c], [a, c, d]] {
                        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                            tris.push(t);
                        }
                    }
                }
            }
        }
        Some(Mesh {
            points,
            tris,
            size,
            rings: 0,
        })
    }

    fn tri(&self, t: [u32; 3]) -> [Point3; 3] {
        t.map(|i| self.points[i as usize])
    }

    /// Crossings between triangles that share no vertex.
    fn crossings(&self) -> Vec<Point3> {
        let eps = 1e-9 * self.size;
        let boxes: Vec<(Vec3, Vec3)> = self
            .tris
            .iter()
            .map(|t| {
                let [a, b, c] = self.tri(*t);
                (
                    a.min(b).min(c) - Vec3::splat(eps),
                    a.max(b).max(c) + Vec3::splat(eps),
                )
            })
            .collect();
        // Vertex neighbours, for the ring exclusion.
        let mut adjacent: Vec<Vec<u32>> = vec![Vec::new(); self.points.len()];
        if self.rings > 0 {
            for t in &self.tris {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    adjacent[a as usize].push(b);
                    adjacent[b as usize].push(a);
                }
            }
        }
        let near = |ti: [u32; 3], tj: [u32; 3]| {
            let mut ring: Vec<u32> = ti.to_vec();
            let mut frontier = ring.clone();
            for _ in 0..self.rings {
                let mut next = Vec::new();
                for v in &frontier {
                    for w in &adjacent[*v as usize] {
                        if !ring.contains(w) {
                            ring.push(*w);
                            next.push(*w);
                        }
                    }
                }
                frontier = next;
            }
            tj.iter().any(|v| ring.contains(v))
        };
        let mut order: Vec<usize> = (0..self.tris.len()).collect();
        order.sort_by(|&i, &j| boxes[i].0.x.total_cmp(&boxes[j].0.x));
        let mut hits = Vec::new();
        for (n, &i) in order.iter().enumerate() {
            let (lo_i, hi_i) = boxes[i];
            for &j in &order[n + 1..] {
                let (lo_j, hi_j) = boxes[j];
                if lo_j.x > hi_i.x {
                    break;
                }
                if lo_j.y > hi_i.y || hi_j.y < lo_i.y || lo_j.z > hi_i.z || hi_j.z < lo_i.z {
                    continue;
                }
                let (ti, tj) = (self.tris[i], self.tris[j]);
                if ti.iter().any(|v| tj.contains(v)) {
                    continue;
                }
                let Some(p) = tri_tri(self.tri(ti), self.tri(tj), eps) else {
                    continue;
                };
                if !near(ti, tj) {
                    hits.push(p);
                    if hits.len() >= MAX_POINTS {
                        return hits;
                    }
                }
            }
        }
        hits
    }

    /// Lateral triangle edges that cross the inside of `cap` away from its boundary.
    fn cap_crossings(&self, cap: &Cap) -> Vec<Point3> {
        let n = cap.boundary.len();
        if n < 3 {
            return Vec::new();
        }
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        let c = cap.boundary.iter().fold(Vec3::ZERO, |s, p| s + *p) / n as f64;
        let mut normal = Vec3::ZERO;
        for i in 0..n {
            normal += (cap.boundary[i] - c).cross(cap.boundary[(i + 1) % n] - c);
        }
        let Some(normal) = normal.try_normalize() else {
            return Vec::new();
        };
        let x = normal.any_orthonormal_vector();
        let y = normal.cross(x);
        let to2 = |p: Point3| {
            let d = p - c;
            (d.dot(x), d.dot(y))
        };
        let poly: Vec<(f64, f64)> = cap.boundary.iter().map(|p| to2(*p)).collect();
        // Triangles touching the cap's boundary are its neighbours: skip them. A tolerance
        // band of a few chord heights keeps the boundary row out.
        let band = 1e-6 * self.size;
        let on_cap = |p: Point3| (p - c).dot(normal).abs() <= band;
        let mut hits = Vec::new();
        for t in &self.tris {
            let pts = self.tri(*t);
            if pts.iter().any(|p| on_cap(*p)) {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (pts[k], pts[(k + 1) % 3]);
                let (da, db) = ((a - c).dot(normal), (b - c).dot(normal));
                if da * db >= 0.0 {
                    continue;
                }
                let p = a + (b - a) * (da / (da - db));
                if inside(&poly, to2(p)) {
                    hits.push(p);
                    if hits.len() >= MAX_POINTS {
                        return hits;
                    }
                    break;
                }
            }
        }
        hits
    }
}

/// Even-odd point-in-polygon.
fn inside(poly: &[(f64, f64)], (px, py): (f64, f64)) -> bool {
    let mut odd = false;
    let n = poly.len();
    for i in 0..n {
        let (ax, ay) = poly[i];
        let (bx, by) = poly[(i + 1) % n];
        if (ay > py) != (by > py) {
            let x = ax + (py - ay) / (by - ay) * (bx - ax);
            if x > px {
                odd = !odd;
            }
        }
    }
    odd
}

/// A point where triangles `s` and `t` cross (an edge of one through the interior of the
/// other), if they do.
fn tri_tri(s: [Point3; 3], t: [Point3; 3], eps: f64) -> Option<Point3> {
    for k in 0..3 {
        if let Some(p) = seg_tri(s[k], s[(k + 1) % 3], t, eps) {
            return Some(p);
        }
        if let Some(p) = seg_tri(t[k], t[(k + 1) % 3], s, eps) {
            return Some(p);
        }
    }
    None
}

/// The point where segment `ab` crosses triangle `t` strictly inside (Möller–Trumbore with
/// margins), if it does.
fn seg_tri(a: Point3, b: Point3, t: [Point3; 3], eps: f64) -> Option<Point3> {
    let d = b - a;
    let e1 = t[1] - t[0];
    let e2 = t[2] - t[0];
    let p = d.cross(e2);
    let det = e1.dot(p);
    let scale = e1.length() * e2.length() * d.length();
    if det.abs() <= 1e-12 * scale {
        return None; // parallel or coplanar
    }
    let inv = 1.0 / det;
    let s = a - t[0];
    let u = s.dot(p) * inv;
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    let w = d.length();
    let tt = e2.dot(q) * inv;
    // Strictly inside the triangle and the segment (margins of `eps` in length units).
    let m_seg = eps / w.max(1e-300);
    let m_tri = 1e-9;
    if u > m_tri && v > m_tri && u + v < 1.0 - m_tri && tt > m_seg && tt < 1.0 - m_seg {
        Some(a + d * tt)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_triangles_are_found_and_touching_ones_not() {
        let t = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let through = [
            Point3::new(0.5, 0.5, -1.0),
            Point3::new(0.5, 0.5, 1.0),
            Point3::new(3.0, 3.0, 0.5),
        ];
        assert!(tri_tri(t, through, 1e-12).is_some());
        let above = through.map(|p| p + Vec3::new(0.0, 0.0, 2.0));
        assert!(tri_tri(t, above, 1e-12).is_none());
        let polygon = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        assert!(inside(&polygon, (0.5, 0.5)));
        assert!(!inside(&polygon, (1.5, 0.5)));
    }
}
