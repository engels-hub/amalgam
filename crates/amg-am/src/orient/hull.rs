//! 3D convex hull (quickhull) and the stable poses of note §5.2 step 1.
//!
//! The hull is built sequentially in a fixed order (points by index, faces by creation), so it
//! is deterministic. Visibility uses a distance tolerance proportional to the point cloud's
//! size; a point whose horizon is not a simple loop (numerical trouble) is dropped, which
//! keeps the hull valid at the cost of a slightly smaller hull.

use std::collections::BTreeMap;

use amg_core::glam::{DVec2, DVec3};
use amg_jobs::JobCtx;

use crate::AmError;
use crate::place::{monotone_chain, point_in_polygon};

/// Relative distance tolerance of the hull (× the bounding-box diagonal).
const REL_EPS: f64 = 1e-9;
/// Hull triangles whose normals are within this angle of a facet's seed merge into it (rad).
pub(crate) const MERGE_ANGLE: f64 = 0.5 * std::f64::consts::PI / 180.0;

/// A convex hull: triangles over point indices, CCW seen from outside.
#[derive(Clone, Debug, Default)]
pub(crate) struct Hull {
    /// Hull triangles (indices into the input points), outward oriented.
    pub(crate) tris: Vec<[u32; 3]>,
    /// Neighbour across edge `(v[i], v[i+1])` of each triangle (index into `tris`).
    pub(crate) adj: Vec<[u32; 3]>,
    /// Indices of the hull vertices, ascending.
    pub(crate) verts: Vec<u32>,
}

struct Face {
    v: [u32; 3],
    n: DVec3,
    off: f64,
    nb: [u32; 3],
    alive: bool,
    outside: Vec<u32>,
}

impl Face {
    fn new(v: [u32; 3], p: &[DVec3]) -> Face {
        let [a, b, c] = v.map(|i| p[i as usize]);
        let n = (b - a).cross(c - a).normalize_or_zero();
        Face {
            v,
            n,
            off: n.dot(a),
            nb: [u32::MAX; 3],
            alive: true,
            outside: Vec::new(),
        }
    }

    #[inline]
    fn dist(&self, q: DVec3) -> f64 {
        self.n.dot(q) - self.off
    }
}

/// Convex hull of `points` (non-finite points are ignored). `None` if the points span less
/// than a tetrahedron (empty, collinear or coplanar input).
///
/// # Errors
/// [`AmError::Cancelled`].
pub(crate) fn convex_hull(points: &[DVec3], ctx: &JobCtx) -> Result<Option<Hull>, AmError> {
    let idx: Vec<u32> = (0..points.len() as u32)
        .filter(|&i| points[i as usize].is_finite())
        .collect();
    if idx.len() < 4 {
        return Ok(None);
    }
    let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    let mut ext = [idx[0]; 6];
    for &i in &idx {
        let q = points[i as usize];
        for k in 0..3 {
            if q[k] < points[ext[2 * k] as usize][k] {
                ext[2 * k] = i;
            }
            if q[k] > points[ext[2 * k + 1] as usize][k] {
                ext[2 * k + 1] = i;
            }
        }
        lo = lo.min(q);
        hi = hi.max(q);
    }
    let eps = REL_EPS * (hi - lo).length().max(f64::MIN_POSITIVE) * 4.0;
    let p = |i: u32| points[i as usize];
    // Initial simplex: the farthest pair of extreme points, the point farthest from their
    // line, the point farthest from that plane.
    let mut best = (0.0, ext[0], ext[1]);
    for a in 0..6 {
        for b in a + 1..6 {
            let d = (p(ext[a]) - p(ext[b])).length_squared();
            if d > best.0 {
                best = (d, ext[a], ext[b]);
            }
        }
    }
    let (i0, i1) = (best.1, best.2);
    if best.0.sqrt() <= eps {
        return Ok(None);
    }
    let dir = (p(i1) - p(i0)).normalize();
    let mut i2 = (0.0, u32::MAX);
    for &i in &idx {
        let v = p(i) - p(i0);
        let d = (v - dir * v.dot(dir)).length();
        if d > i2.0 {
            i2 = (d, i);
        }
    }
    if i2.0 <= eps {
        return Ok(None);
    }
    let i2 = i2.1;
    let n0 = (p(i1) - p(i0)).cross(p(i2) - p(i0)).normalize();
    let mut i3 = (0.0, u32::MAX);
    for &i in &idx {
        let d = (p(i) - p(i0)).dot(n0).abs();
        if d > i3.0 {
            i3 = (d, i);
        }
    }
    if i3.0 <= eps {
        return Ok(None);
    }
    let i3 = i3.1;
    // Orient the tetrahedron outward: i3 must be below face (i0, i1, i2).
    let (a, b, c, d) = if (p(i3) - p(i0)).dot(n0) > 0.0 {
        (i0, i2, i1, i3)
    } else {
        (i0, i1, i2, i3)
    };
    let mut faces = vec![
        Face::new([a, b, c], points),
        Face::new([a, d, b], points),
        Face::new([b, d, c], points),
        Face::new([c, d, a], points),
    ];
    // Neighbours: match directed edges with their reverse.
    link_all(&mut faces, &[0, 1, 2, 3]);
    for &i in &idx {
        if [a, b, c, d].contains(&i) {
            continue;
        }
        let q = p(i);
        if let Some(f) = faces.iter_mut().find(|f| f.dist(q) > eps) {
            f.outside.push(i);
        }
    }
    let mut stack: Vec<u32> = (0..4).rev().collect();
    let mut stamp = vec![0u32; faces.len()];
    let mut round = 0u32;
    let mut iter = 0usize;
    while let Some(fi) = stack.pop() {
        let f = fi as usize;
        if !faces[f].alive || faces[f].outside.is_empty() {
            continue;
        }
        iter += 1;
        if iter.is_multiple_of(256) {
            ctx.checkpoint()?;
        }
        // Farthest outside point (ties: lowest index; the list is in index order).
        let mut eye = (f64::NEG_INFINITY, u32::MAX, 0usize);
        for (k, &i) in faces[f].outside.iter().enumerate() {
            let dd = faces[f].dist(p(i));
            if dd > eye.0 {
                eye = (dd, i, k);
            }
        }
        let (eye_i, eye_pos) = (eye.1, eye.2);
        let q = p(eye_i);
        // Visible faces: flood from f over neighbours that see the eye.
        round += 1;
        if stamp.len() < faces.len() {
            stamp.resize(faces.len(), 0);
        }
        let mut visible = vec![fi];
        stamp[f] = round;
        let mut k = 0;
        while k < visible.len() {
            let g = visible[k] as usize;
            k += 1;
            for &h in &faces[g].nb {
                let hh = h as usize;
                if stamp[hh] != round && faces[hh].alive && faces[hh].dist(q) > eps {
                    stamp[hh] = round;
                    visible.push(h);
                }
            }
        }
        // Horizon edges (a → b as in the visible face) with the face beyond.
        let mut horizon: Vec<(u32, u32, u32)> = Vec::new();
        for &g in &visible {
            let fg = &faces[g as usize];
            for e in 0..3 {
                let h = fg.nb[e];
                if stamp[h as usize] != round {
                    horizon.push((fg.v[e], fg.v[(e + 1) % 3], h));
                }
            }
        }
        // The horizon must be one simple loop: every start vertex once.
        let mut starts = BTreeMap::new();
        let simple = horizon
            .iter()
            .enumerate()
            .all(|(k, &(a, _, _))| starts.insert(a, k).is_none())
            && horizon.iter().all(|&(_, b, _)| starts.contains_key(&b));
        if !simple || horizon.len() < 3 {
            faces[f].outside.swap_remove(eye_pos);
            stack.push(fi);
            continue;
        }
        // New faces (a, b, eye).
        let first = faces.len() as u32;
        let mut new_ids = Vec::with_capacity(horizon.len());
        for &(a, b, beyond) in &horizon {
            let id = faces.len() as u32;
            let mut nf = Face::new([a, b, eye_i], points);
            nf.nb[0] = beyond;
            let fb = &mut faces[beyond as usize];
            for e in 0..3 {
                if fb.v[e] == b && fb.v[(e + 1) % 3] == a {
                    fb.nb[e] = id;
                }
            }
            faces.push(nf);
            new_ids.push(id);
        }
        for (k, &(_, b, _)) in horizon.iter().enumerate() {
            let me = first + k as u32;
            let next = first + starts[&b] as u32;
            faces[me as usize].nb[1] = next;
            faces[next as usize].nb[2] = me;
        }
        // Re-assign the outside points of the visible faces.
        let mut orphans = Vec::new();
        for &g in &visible {
            let fg = &mut faces[g as usize];
            fg.alive = false;
            orphans.append(&mut fg.outside);
        }
        orphans.sort_unstable();
        for i in orphans {
            if i == eye_i {
                continue;
            }
            let qi = p(i);
            for &nid in &new_ids {
                let nf = &mut faces[nid as usize];
                if nf.dist(qi) > eps {
                    nf.outside.push(i);
                    break;
                }
            }
        }
        for &nid in new_ids.iter().rev() {
            if !faces[nid as usize].outside.is_empty() {
                stack.push(nid);
            }
        }
        // Faces created without outside points are final; nothing to push.
    }
    let mut map = vec![u32::MAX; faces.len()];
    let mut tris = Vec::new();
    for (k, f) in faces.iter().enumerate() {
        if f.alive {
            map[k] = tris.len() as u32;
            tris.push(f.v);
        }
    }
    let adj = faces
        .iter()
        .filter(|f| f.alive)
        .map(|f| f.nb.map(|n| map[n as usize]))
        .collect();
    let mut verts: Vec<u32> = tris.iter().flatten().copied().collect();
    verts.sort_unstable();
    verts.dedup();
    Ok(Some(Hull { tris, adj, verts }))
}

/// Links the neighbours of `ids` among themselves (directed edge ↔ reverse edge).
fn link_all(faces: &mut [Face], ids: &[usize]) {
    let mut edges = BTreeMap::new();
    for &f in ids {
        for e in 0..3 {
            edges.insert((faces[f].v[e], faces[f].v[(e + 1) % 3]), (f, e));
        }
    }
    for &f in ids {
        for e in 0..3 {
            let (a, b) = (faces[f].v[e], faces[f].v[(e + 1) % 3]);
            if let Some(&(g, _)) = edges.get(&(b, a)) {
                faces[f].nb[e] = g as u32;
            }
        }
    }
}

/// A merged hull facet: coplanar hull triangles (within [`MERGE_ANGLE`] of the seed).
#[derive(Clone, Debug)]
pub(crate) struct Facet {
    /// Area-weighted outward normal, unit.
    pub(crate) normal: DVec3,
    /// Area, mm².
    pub(crate) area: f64,
    /// The volume centroid projects inside the facet (the part rests on it).
    pub(crate) stable: bool,
}

/// Merges hull triangles into facets by region growing from the largest triangle, each region
/// keeping the triangles within [`MERGE_ANGLE`] of its seed's normal (so a finely tessellated
/// curved hull does not merge into one facet). `centroid` decides stability. Facets are
/// returned by area, largest first (ties: seed order).
pub(crate) fn facets(h: &Hull, points: &[DVec3], centroid: DVec3) -> Vec<Facet> {
    let n = h.tris.len();
    let tri = |k: usize| h.tris[k].map(|i| points[i as usize]);
    let (normals, areas): (Vec<DVec3>, Vec<f64>) = (0..n)
        .map(|k| {
            let [a, b, c] = tri(k);
            let raw = (b - a).cross(c - a);
            (raw.normalize_or_zero(), 0.5 * raw.length())
        })
        .unzip();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| areas[b].total_cmp(&areas[a]).then(a.cmp(&b)));
    let cos_merge = MERGE_ANGLE.cos();
    let mut region = vec![u32::MAX; n];
    let mut out: Vec<(Facet, usize)> = Vec::new();
    for &seed in &order {
        if region[seed] != u32::MAX || areas[seed] <= 0.0 {
            continue;
        }
        let rid = out.len() as u32;
        let ns = normals[seed];
        let mut members = vec![seed];
        region[seed] = rid;
        let mut k = 0;
        while k < members.len() {
            let t = members[k];
            k += 1;
            for &nb in &h.adj[t] {
                let nb = nb as usize;
                if nb < n
                    && region[nb] == u32::MAX
                    && areas[nb] > 0.0
                    && normals[nb].dot(ns) >= cos_merge
                {
                    region[nb] = rid;
                    members.push(nb);
                }
            }
        }
        let mut area = 0.0;
        let mut nsum = DVec3::ZERO;
        let mut vids: Vec<u32> = Vec::new();
        for &t in &members {
            area += areas[t];
            nsum += normals[t] * areas[t];
            vids.extend_from_slice(&h.tris[t]);
        }
        vids.sort_unstable();
        vids.dedup();
        let normal = nsum.normalize_or_zero();
        if normal == DVec3::ZERO {
            continue;
        }
        // Centroid projected onto the facet plane, tested in a 2D basis of the plane.
        let (u, v) = basis(normal);
        let poly: Vec<DVec2> = vids
            .iter()
            .map(|&i| {
                let q = points[i as usize];
                DVec2::new(q.dot(u), q.dot(v))
            })
            .collect();
        let hull2 = monotone_chain(poly);
        let c2 = DVec2::new(centroid.dot(u), centroid.dot(v));
        let stable = hull2.len() >= 3 && point_in_polygon(c2, &hull2);
        out.push((
            Facet {
                normal,
                area,
                stable,
            },
            seed,
        ));
    }
    out.sort_by(|a, b| b.0.area.total_cmp(&a.0.area).then(a.1.cmp(&b.1)));
    out.into_iter().map(|(f, _)| f).collect()
}

/// A right-handed orthonormal basis `(u, v)` of the plane with unit normal `n`
/// (deterministic).
pub(crate) fn basis(n: DVec3) -> (DVec3, DVec3) {
    let a = if n.x.abs() <= n.y.abs() && n.x.abs() <= n.z.abs() {
        DVec3::X
    } else if n.y.abs() <= n.z.abs() {
        DVec3::Y
    } else {
        DVec3::Z
    };
    let u = n.cross(a).normalize();
    (u, n.cross(u))
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::unwrap_used, reason = "test")]
mod tests {
    use super::*;

    fn cube_points() -> Vec<DVec3> {
        let mut p = Vec::new();
        for i in 0..8 {
            p.push(DVec3::new(
                f64::from(i & 1) * 10.0,
                f64::from((i >> 1) & 1) * 20.0,
                f64::from((i >> 2) & 1) * 30.0,
            ));
        }
        // Interior and face points that must not become hull vertices.
        p.push(DVec3::new(5.0, 10.0, 15.0));
        p.push(DVec3::new(5.0, 10.0, 0.0));
        p.push(DVec3::new(0.0, 3.0, 7.0));
        p
    }

    #[test]
    fn hull_of_a_box_has_six_facets() {
        let p = cube_points();
        let h = convex_hull(&p, &JobCtx::detached()).unwrap().unwrap();
        // Every hull vertex is a corner (face points may only lie on facets).
        assert!(h.verts.iter().all(|&v| v < 8 || v == 9 || v == 10));
        // Closed: every directed edge has its reverse.
        let mut e = std::collections::BTreeSet::new();
        for t in &h.tris {
            for k in 0..3 {
                assert!(e.insert((t[k], t[(k + 1) % 3])));
            }
        }
        assert!(e.iter().all(|&(a, b)| e.contains(&(b, a))));
        let f = facets(&h, &p, DVec3::new(5.0, 10.0, 15.0));
        assert_eq!(f.len(), 6);
        assert!((f[0].area - 600.0).abs() < 1e-9);
        assert!(f.iter().all(|x| x.stable));
        let total: f64 = f.iter().map(|x| x.area).sum();
        assert!((total - 2.0 * (200.0 + 300.0 + 600.0)).abs() < 1e-9);
    }

    #[test]
    fn flat_input_has_no_hull() {
        let p: Vec<DVec3> = (0..20)
            .map(|i| DVec3::new(f64::from(i % 5), f64::from(i / 5), 0.0))
            .collect();
        assert!(convex_hull(&p, &JobCtx::detached()).unwrap().is_none());
    }

    #[test]
    fn hull_of_sphere_points_contains_every_point() {
        // Fibonacci points on a sphere plus jitter inside: all outer points are hull vertices.
        let n = 2000;
        let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
        let mut p = Vec::new();
        for i in 0..n {
            let z = 1.0 - (2.0 * f64::from(i) + 1.0) / f64::from(n);
            let r = (1.0 - z * z).sqrt();
            let phi = f64::from(i) * golden;
            p.push(DVec3::new(r * phi.cos(), r * phi.sin(), z) * 10.0);
            p.push(DVec3::new(r * phi.cos(), r * phi.sin(), z) * 5.0);
        }
        let h = convex_hull(&p, &JobCtx::detached()).unwrap().unwrap();
        assert_eq!(h.verts.len(), n as usize);
        for t in &h.tris {
            let [a, b, c] = t.map(|i| p[i as usize]);
            let nrm = (b - a).cross(c - a);
            for q in &p {
                assert!(nrm.dot(*q - a) <= 1e-6, "point outside the hull");
            }
        }
    }

    #[test]
    fn a_leaning_tower_does_not_stand_on_its_base() {
        // Base 1 × 1 at z = 0, top 1 × 1 shifted 5 mm in x at z = 10: the centroid (x = 3)
        // is outside the base, so the base is not a stable pose; the long sides are.
        let mut p = Vec::new();
        for (dx, z) in [(0.0, 0.0), (5.0, 10.0)] {
            for (x, y) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
                p.push(DVec3::new(x + dx, y, z));
            }
        }
        let centroid = DVec3::new(3.0, 0.5, 5.0);
        let h = convex_hull(&p, &JobCtx::detached()).unwrap().unwrap();
        let f = facets(&h, &p, centroid);
        assert_eq!(f.len(), 6);
        let base = f
            .iter()
            .find(|x| x.normal.dot(DVec3::NEG_Z) > 0.999)
            .unwrap();
        assert!(!base.stable);
        let side = f
            .iter()
            .find(|x| x.normal.dot(DVec3::NEG_Y) > 0.999)
            .unwrap();
        assert!(side.stable);
    }
}
