//! Preview mesh, segment list and raft outline (module docs steps 4–5).

use amg_core::glam::{DVec2, DVec3};
use amg_mesh::IndexedMesh;

use super::geom::any_perpendicular;
use super::{Foot, Segment, SegmentKind, SupportTree};
use crate::place::{monotone_chain, signed_area};

/// Segments emitted along with the nodes at their ends (`u32::MAX`: not a node, i.e. on the
/// part or the ground).
struct Seg {
    s: Segment,
    ends: [u32; 2],
}

/// Latitude bands of the joint spheres.
const SPHERE_BANDS: usize = 4;
/// Directions closer than this (cosine) are one straight branch: no joint sphere.
const STRAIGHT: f64 = 0.999_85; // ≈ 1°
/// Points of the raft's rounded outline per foot.
const RAFT_SEGMENTS: usize = 16;

fn collect(t: &SupportTree, off: f64) -> Vec<Seg> {
    let o = &t.opts;
    let n = t.nodes.len();
    let mut out = Vec::new();
    for p in &t.points {
        let node = &t.nodes[p.node as usize];
        out.push(Seg {
            s: Segment {
                a: p.contact + p.axis * off,
                b: node.position,
                ra: o.tip_radius,
                rb: node.radius,
                kind: SegmentKind::Tip,
            },
            ends: [u32::MAX, p.node],
        });
    }
    let mut indeg = vec![0u32; n];
    let mut parent = vec![u32::MAX; n];
    for (i, node) in t.nodes.iter().enumerate() {
        if let Some(d) = node.down {
            indeg[d as usize] += 1;
            parent[d as usize] = i as u32;
        }
    }
    // A node inside a straight vertical run of equal radius is merged into one segment.
    let same_xy = |a: DVec3, b: DVec3| (a.truncate() - b.truncate()).length_squared() <= 1e-24;
    let absorbed = |i: usize| -> bool {
        let node = &t.nodes[i];
        if indeg[i] != 1 || node.foot.is_some() {
            return false;
        }
        let (Some(d), p) = (node.down, parent[i]) else {
            return false;
        };
        let (pn, dn) = (&t.nodes[p as usize], &t.nodes[d as usize]);
        same_xy(pn.position, node.position)
            && same_xy(node.position, dn.position)
            && pn.radius.to_bits() == node.radius.to_bits()
            && dn.radius.to_bits() == node.radius.to_bits()
    };
    for i in 0..n {
        let node = &t.nodes[i];
        let Some(mut end) = node.down else { continue };
        if absorbed(i) {
            continue;
        }
        while absorbed(end as usize) {
            match t.nodes[end as usize].down {
                Some(d) => end = d,
                None => break,
            }
        }
        let e = &t.nodes[end as usize];
        out.push(Seg {
            s: Segment {
                a: node.position,
                b: e.position,
                ra: node.radius,
                rb: e.radius,
                kind: SegmentKind::Branch,
            },
            ends: [i as u32, end],
        });
    }
    for (i, node) in t.nodes.iter().enumerate() {
        match node.foot {
            Some(Foot::Plate { base_radius }) if node.position.z > t.ground + 1e-9 => {
                out.push(Seg {
                    s: Segment {
                        a: node.position,
                        b: DVec3::new(node.position.x, node.position.y, t.ground),
                        ra: node.radius,
                        rb: base_radius,
                        kind: SegmentKind::Base,
                    },
                    ends: [i as u32, u32::MAX],
                });
            }
            Some(Foot::Part { point, normal, .. }) => {
                out.push(Seg {
                    s: Segment {
                        a: node.position,
                        b: point + normal * off,
                        ra: node.radius,
                        rb: o.tip_radius,
                        kind: SegmentKind::FootTip,
                    },
                    ends: [i as u32, u32::MAX],
                });
            }
            _ => {}
        }
    }
    out
}

/// Every frustum of the support, with the tips `off` mm out of the part (negative: into it).
pub(crate) fn segments(t: &SupportTree, off: f64) -> Vec<Segment> {
    collect(t, off).into_iter().map(|s| s.s).collect()
}

/// The support mesh with the tips `off` mm out of the part; also returns the volume
/// (frustums + raft) and the raft volume.
pub(crate) fn build(t: &SupportTree, off: f64) -> (IndexedMesh, f64, f64) {
    let sides = t.opts.sides as usize;
    let segs = collect(t, off);
    let mut b = Builder::default();
    let mut volume = 0.0;
    // Directions of the segments meeting at each node, for the joint spheres.
    let mut dirs: Vec<Vec<DVec3>> = vec![Vec::new(); t.nodes.len()];
    for s in &segs {
        b.frustum(s.s.a, s.s.ra, s.s.b, s.s.rb, sides);
        volume += frustum_volume(s.s.a, s.s.ra, s.s.b, s.s.rb, sides);
        let d = (s.s.b - s.s.a).normalize_or_zero();
        for &e in &s.ends {
            if e != u32::MAX {
                dirs[e as usize].push(d);
            }
        }
    }
    for (i, d) in dirs.iter().enumerate() {
        let bent = d
            .iter()
            .enumerate()
            .any(|(k, x)| d[k + 1..].iter().any(|y| x.dot(*y).abs() < STRAIGHT));
        if bent || d.len() > 2 {
            let node = &t.nodes[i];
            b.sphere(node.position, node.radius, sides);
        }
    }
    let mut raft_volume = 0.0;
    if let Some(poly) = &t.raft {
        b.prism(poly, 0.0, t.ground);
        raft_volume = signed_area(poly).abs() * t.ground;
        volume += raft_volume;
    }
    (b.finish(), volume, raft_volume)
}

/// Volume of the `sides`-gon frustum the mesh draws.
fn frustum_volume(a: DVec3, ra: f64, b: DVec3, rb: f64, sides: usize) -> f64 {
    let k = sides as f64;
    let area = |r: f64| 0.5 * k * r * r * (std::f64::consts::TAU / k).sin();
    let (a0, a1) = (area(ra), area(rb));
    (b - a).length() / 3.0 * (a0 + a1 + (a0 * a1).sqrt())
}

/// Convex outline around the foot positions, `reach` mm out.
pub(crate) fn raft_outline(feet: impl Iterator<Item = DVec2>, reach: f64) -> Vec<DVec2> {
    let mut pts = Vec::new();
    for f in feet {
        for k in 0..RAFT_SEGMENTS {
            let a = std::f64::consts::TAU * k as f64 / RAFT_SEGMENTS as f64;
            pts.push(f + DVec2::from_angle(a) * reach);
        }
    }
    monotone_chain(pts)
}

/// Triangles of one closed frustum, as the mesh draws it (for the tip collision tests).
pub(crate) fn frustum_tris(a: DVec3, ra: f64, b: DVec3, rb: f64, sides: u32) -> Vec<[DVec3; 3]> {
    let mut bl = Builder::default();
    bl.frustum(a, ra, b, rb, sides as usize);
    bl.tris
        .iter()
        .map(|t| t.map(|i| bl.pos[i as usize]))
        .collect()
}

/// Triangles of a joint sphere, as the mesh draws it.
pub(crate) fn sphere_tris(c: DVec3, r: f64, sides: u32) -> Vec<[DVec3; 3]> {
    let mut bl = Builder::default();
    bl.sphere(c, r, sides as usize);
    bl.tris
        .iter()
        .map(|t| t.map(|i| bl.pos[i as usize]))
        .collect()
}

#[derive(Default)]
struct Builder {
    pos: Vec<DVec3>,
    tris: Vec<[u32; 3]>,
}

impl Builder {
    fn ring(&mut self, c: DVec3, u: DVec3, v: DVec3, r: f64, sides: usize) -> u32 {
        let base = self.pos.len() as u32;
        for k in 0..sides {
            let (s, co) = (std::f64::consts::TAU * k as f64 / sides as f64).sin_cos();
            self.pos.push(c + (u * co + v * s) * r);
        }
        base
    }

    /// Closed frustum from `a` (radius `ra`) to `b` (radius `rb`), outward normals.
    fn frustum(&mut self, a: DVec3, ra: f64, b: DVec3, rb: f64, sides: usize) {
        let w = (b - a).normalize_or_zero();
        if w == DVec3::ZERO {
            return;
        }
        let u = any_perpendicular(w);
        let v = w.cross(u);
        let r0 = self.ring(a, u, v, ra, sides);
        let r1 = self.ring(b, u, v, rb, sides);
        let c0 = self.pos.len() as u32;
        self.pos.push(a);
        let c1 = c0 + 1;
        self.pos.push(b);
        let n = sides as u32;
        for k in 0..n {
            let k1 = (k + 1) % n;
            self.tris.push([r0 + k, r0 + k1, r1 + k1]);
            self.tris.push([r0 + k, r1 + k1, r1 + k]);
            self.tris.push([c0, r0 + k1, r0 + k]);
            self.tris.push([c1, r1 + k, r1 + k1]);
        }
    }

    /// Closed UV sphere.
    fn sphere(&mut self, c: DVec3, r: f64, sides: usize) {
        let top = self.pos.len() as u32;
        self.pos.push(c + DVec3::Z * r);
        let mut rings = Vec::new();
        for j in 1..SPHERE_BANDS {
            let phi = std::f64::consts::PI * j as f64 / SPHERE_BANDS as f64;
            let (s, co) = phi.sin_cos();
            rings.push(self.ring(c + DVec3::Z * (r * co), DVec3::X, DVec3::Y, r * s, sides));
        }
        let bottom = self.pos.len() as u32;
        self.pos.push(c - DVec3::Z * r);
        let n = sides as u32;
        for k in 0..n {
            let k1 = (k + 1) % n;
            self.tris.push([top, rings[0] + k, rings[0] + k1]);
            for w in rings.windows(2) {
                let (a, b) = (w[0], w[1]);
                self.tris.push([a + k, b + k, b + k1]);
                self.tris.push([a + k, b + k1, a + k1]);
            }
            let last = rings[rings.len() - 1];
            self.tris.push([bottom, last + k1, last + k]);
        }
    }

    /// Closed prism over the CCW polygon `poly` between `z0` and `z1`.
    fn prism(&mut self, poly: &[DVec2], z0: f64, z1: f64) {
        let n = poly.len() as u32;
        if n < 3 || z1 <= z0 {
            return;
        }
        let lo = self.pos.len() as u32;
        for p in poly {
            self.pos.push(p.extend(z0));
        }
        let hi = self.pos.len() as u32;
        for p in poly {
            self.pos.push(p.extend(z1));
        }
        for k in 1..n - 1 {
            self.tris.push([lo, lo + k + 1, lo + k]);
            self.tris.push([hi, hi + k, hi + k + 1]);
        }
        for k in 0..n {
            let k1 = (k + 1) % n;
            self.tris.push([lo + k, lo + k1, hi + k1]);
            self.tris.push([lo + k, hi + k1, hi + k]);
        }
    }

    fn finish(self) -> IndexedMesh {
        IndexedMesh::new(self.pos, self.tris).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh(b: Builder) -> IndexedMesh {
        b.finish()
    }

    #[test]
    fn primitives_are_closed_and_outward() {
        let mut b = Builder::default();
        b.frustum(
            DVec3::new(1.0, 2.0, 10.0),
            0.2,
            DVec3::new(2.0, 2.0, 5.0),
            1.0,
            8,
        );
        let m = mesh(b);
        let v = frustum_volume(
            DVec3::new(1.0, 2.0, 10.0),
            0.2,
            DVec3::new(2.0, 2.0, 5.0),
            1.0,
            8,
        );
        assert!(
            (m.signed_volume() - v).abs() < 1e-9 * v,
            "{} {v}",
            m.signed_volume()
        );

        let mut b = Builder::default();
        b.sphere(DVec3::new(0.0, 0.0, 3.0), 2.0, 8);
        let m = mesh(b);
        assert!(m.signed_volume() > 0.0);

        let mut b = Builder::default();
        let sq = [
            DVec2::new(0.0, 0.0),
            DVec2::new(4.0, 0.0),
            DVec2::new(4.0, 3.0),
            DVec2::new(0.0, 3.0),
        ];
        b.prism(&sq, 0.0, 1.5);
        let m = mesh(b);
        assert!((m.signed_volume() - 18.0).abs() < 1e-12);
    }

    #[test]
    fn raft_outline_surrounds_the_feet() {
        let o = raft_outline([DVec2::ZERO, DVec2::new(10.0, 0.0)].into_iter(), 2.0);
        assert!(signed_area(&o) > 0.0);
        let (lo, hi) = o
            .iter()
            .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(l, h), p| {
                (l.min(*p), h.max(*p))
            });
        assert!((lo.x + 2.0).abs() < 1e-12 && (hi.x - 12.0).abs() < 1e-12);
        assert!((lo.y + 2.0).abs() < 1e-9 && (hi.y - 2.0).abs() < 1e-9);
    }
}
