//! The three IMP-10 reference cases (S08 IMP-10 Done-when: 2–4 connect faces, 1–2 obstacles),
//! shared by `amg-implicit` (`tests/connect.rs`, `benches/connect.rs`) and `amg-features`
//! (`tests/implicit_connect.rs`, included by path). Plain geometry: closed meshes with one face
//! group per box side, so the connect faces are face groups.
//!
//! - **A "bridge"** (2 faces, 1 obstacle): two blocks 80 mm apart with their facing sides as
//!   connect faces; a vertical cylinder (r 10 mm) stands on the straight line between them.
//! - **B "tripod"** (3 faces, 1 obstacle): three posts on a 35 mm circle, their top faces
//!   connected; a sphere (r 12 mm) floats above the centre, where the junction would be.
//! - **C "bracket"** (4 faces, 2 obstacles): two bosses on a wall (faces +X) and two on the
//!   floor (faces +Z); a horizontal pipe (r 6 mm) runs between wall and floor bosses, and a
//!   box sits on the floor between the floor bosses.
//!
//! All cases: tube diameter 6 mm (radius 3), clearance 2 mm, smoothness 3 mm.

#![allow(dead_code, reason = "each user takes what it needs")]

use amg_core::{Point3, Vec3};
use amg_mesh::{FaceGroupId, FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh};

/// Side of a box (the face-group order of [`grouped_box`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// −Z.
    Bottom = 0,
    /// +Z.
    Top = 1,
    /// −Y.
    Front = 2,
    /// +Y.
    Back = 3,
    /// −X.
    Left = 4,
    /// +X.
    Right = 5,
}

/// A box mesh `min..max` with one face group per side (z−, z+, y−, y+, x−, x+).
pub fn grouped_box(min: Point3, max: Point3) -> (IndexedMesh, [FaceGroupId; 6]) {
    let corner = |i: u32| {
        Point3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let tris = quads
        .iter()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
        .collect();
    let mut mesh = IndexedMesh::new((0..8).map(corner).collect(), tris).expect("box");
    let ids = std::array::from_fn(|side| {
        let g = mesh.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
        let first = side as u32 * 2;
        mesh.groups.set(FaceId(first), g);
        mesh.groups.set(FaceId(first + 1), g);
        g
    });
    (mesh, ids)
}

/// A closed cylinder from `a` to `b` of radius `r` with `n` sides (outward).
pub fn cylinder(a: Point3, b: Point3, r: f64, n: u32) -> IndexedMesh {
    let axis = (b - a).normalize();
    let u = if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = (u - axis * u.dot(axis)).normalize();
    let v = axis.cross(u);
    let mut pos = Vec::with_capacity(2 * n as usize + 2);
    for end in [a, b] {
        for i in 0..n {
            let t = std::f64::consts::TAU * f64::from(i) / f64::from(n);
            pos.push(end + (u * t.cos() + v * t.sin()) * r);
        }
    }
    let (ca, cb) = (2 * n, 2 * n + 1);
    pos.push(a);
    pos.push(b);
    let mut tris = Vec::with_capacity(4 * n as usize);
    for i in 0..n {
        let j = (i + 1) % n;
        tris.push([i, j, n + j]);
        tris.push([i, n + j, n + i]);
        tris.push([ca, j, i]);
        tris.push([cb, n + i, n + j]);
    }
    IndexedMesh::new(pos, tris).expect("cylinder")
}

/// A closed UV sphere of radius `r` at `c` (outward).
pub fn sphere(c: Point3, r: f64, rings: u32, segs: u32) -> IndexedMesh {
    let mut pos = vec![c + Vec3::Z * r];
    for i in 1..rings {
        let th = std::f64::consts::PI * f64::from(i) / f64::from(rings);
        for j in 0..segs {
            let ph = std::f64::consts::TAU * f64::from(j) / f64::from(segs);
            pos.push(c + Vec3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), th.cos()) * r);
        }
    }
    pos.push(c - Vec3::Z * r);
    let south = (pos.len() - 1) as u32;
    let at = |i: u32, j: u32| 1 + (i - 1) * segs + (j % segs);
    let mut tris = Vec::new();
    for j in 0..segs {
        tris.push([0, at(1, j), at(1, j + 1)]);
        tris.push([south, at(rings - 1, j + 1), at(rings - 1, j)]);
    }
    for i in 1..rings - 1 {
        for j in 0..segs {
            tris.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            tris.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    IndexedMesh::new(pos, tris).expect("sphere")
}

/// One reference case.
pub struct ConnectCase {
    /// Short name (goldens `imp10_<name>`).
    pub name: &'static str,
    /// Bodies the connect faces lie on (closed meshes, one face group per box side).
    pub bodies: Vec<IndexedMesh>,
    /// Connect faces: (body index, face group).
    pub faces: Vec<(usize, FaceGroupId)>,
    /// Obstacles (closed meshes).
    pub obstacles: Vec<IndexedMesh>,
    /// Tube diameter, mm.
    pub diameter: f64,
    /// Clearance to the obstacles, mm.
    pub clearance: f64,
    /// Smoothness (blend radius), mm.
    pub smoothness: f64,
}

fn bx(min: [f64; 3], max: [f64; 3]) -> (IndexedMesh, [FaceGroupId; 6]) {
    grouped_box(Point3::from_array(min), Point3::from_array(max))
}

/// Case A "bridge": 2 faces, 1 obstacle.
pub fn bridge() -> ConnectCase {
    let (l, lg) = bx([-50.0, -10.0, 0.0], [-40.0, 10.0, 20.0]);
    let (r, rg) = bx([40.0, -10.0, 0.0], [50.0, 10.0, 20.0]);
    ConnectCase {
        name: "bridge",
        bodies: vec![l, r],
        faces: vec![(0, lg[Side::Right as usize]), (1, rg[Side::Left as usize])],
        obstacles: vec![cylinder(
            Point3::new(0.0, 0.0, -5.0),
            Point3::new(0.0, 0.0, 40.0),
            10.0,
            48,
        )],
        diameter: 6.0,
        clearance: 2.0,
        smoothness: 3.0,
    }
}

/// Case B "tripod": 3 faces, 1 obstacle.
pub fn tripod() -> ConnectCase {
    let mut bodies = Vec::new();
    let mut faces = Vec::new();
    for (i, deg) in [90.0f64, 210.0, 330.0].into_iter().enumerate() {
        let (s, c) = deg.to_radians().sin_cos();
        let (x, y) = (35.0 * c, 35.0 * s);
        let (m, g) = bx([x - 5.0, y - 5.0, 0.0], [x + 5.0, y + 5.0, 10.0]);
        bodies.push(m);
        faces.push((i, g[Side::Top as usize]));
    }
    ConnectCase {
        name: "tripod",
        bodies,
        faces,
        obstacles: vec![sphere(Point3::new(0.0, 0.0, 22.0), 12.0, 24, 48)],
        diameter: 6.0,
        clearance: 2.0,
        smoothness: 3.0,
    }
}

/// Case C "bracket": 4 faces, 2 obstacles.
pub fn bracket() -> ConnectCase {
    let (w1, g1) = bx([0.0, -25.0, 40.0], [8.0, -17.0, 48.0]);
    let (w2, g2) = bx([0.0, 17.0, 40.0], [8.0, 25.0, 48.0]);
    let (f1, g3) = bx([50.0, -25.0, 0.0], [58.0, -17.0, 8.0]);
    let (f2, g4) = bx([50.0, 17.0, 0.0], [58.0, 25.0, 8.0]);
    let (block, _) = bx([20.0, -8.0, 0.0], [40.0, 8.0, 12.0]);
    ConnectCase {
        name: "bracket",
        bodies: vec![w1, w2, f1, f2],
        faces: vec![
            (0, g1[Side::Right as usize]),
            (1, g2[Side::Right as usize]),
            (2, g3[Side::Top as usize]),
            (3, g4[Side::Top as usize]),
        ],
        obstacles: vec![
            cylinder(
                Point3::new(28.0, -40.0, 24.0),
                Point3::new(28.0, 40.0, 24.0),
                6.0,
                48,
            ),
            block,
        ],
        diameter: 6.0,
        clearance: 2.0,
        smoothness: 3.0,
    }
}

/// The three cases in order A, B, C.
pub fn all() -> Vec<ConnectCase> {
    vec![bridge(), tripod(), bracket()]
}

/// The triangles of `group` of `mesh` as an open mesh (vertices compacted).
pub fn face_mesh(mesh: &IndexedMesh, group: FaceGroupId) -> IndexedMesh {
    let per_face = mesh.groups.per_face();
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut pos = Vec::new();
    let mut tris = Vec::new();
    for (t, tri) in mesh.tris.iter().enumerate() {
        if per_face[t] != group {
            continue;
        }
        let mut out = [0u32; 3];
        for (k, &v) in tri.iter().enumerate() {
            if remap[v as usize] == u32::MAX {
                remap[v as usize] = pos.len() as u32;
                pos.push(mesh.positions[v as usize]);
            }
            out[k] = remap[v as usize];
        }
        tris.push(out);
    }
    IndexedMesh::new(pos, tris).expect("face")
}

/// Distance from `p` to triangle `abc` (Ericson, closest point on a triangle).
pub fn point_triangle_distance(p: Point3, a: Point3, b: Point3, c: Point3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (p - a).length();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (p - b).length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).length();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (p - c).length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (p - (a + ab * v + ac * w)).length()
}

/// Smallest distance from any vertex of `m` to the triangles of `face`, and how many vertices
/// lie within `tol` of it (the contact patch). Brute force (faces have few triangles).
pub fn face_gap(m: &IndexedMesh, face: &IndexedMesh, tol: f64) -> (f64, usize) {
    let mut best = f64::INFINITY;
    let mut near = 0;
    for &p in &m.positions {
        let d = face
            .tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| face.positions[i as usize]);
                point_triangle_distance(p, a, b, c)
            })
            .fold(f64::INFINITY, f64::min);
        best = best.min(d);
        if d <= tol {
            near += 1;
        }
    }
    (best, near)
}
