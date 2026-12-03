//! Programmatic analysis surfaces with exact patches (boxes, cylinders, extrusions) for the
//! FEM-02 meshing tests and the corpus.

#![allow(dead_code, reason = "shared by several test binaries")]

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use amg_core::{Point3, Vec3};
use amg_fem::mesh::{PatchInfo, SurfaceBody};
use amg_fem::{BodyIx, PatchId};

/// Builds a surface from polygons (each fanned or given as triangles) with welded vertices.
#[derive(Default)]
pub struct Builder {
    pub positions: Vec<Point3>,
    index: BTreeMap<[u64; 3], u32>,
    pub tris: Vec<[u32; 3]>,
    pub patch: Vec<PatchId>,
    pub info: BTreeMap<PatchId, PatchInfo>,
}

impl Builder {
    pub fn vertex(&mut self, p: Point3) -> u32 {
        // Weld on coordinates rounded to 1e-9 mm.
        let key = p.to_array().map(|c| (c * 1e9).round() as i64 as u64);
        if let Some(&i) = self.index.get(&key) {
            return i;
        }
        let i = self.positions.len() as u32;
        self.positions.push(p);
        self.index.insert(key, i);
        i
    }

    pub fn tri(&mut self, a: Point3, b: Point3, c: Point3, patch: u32) {
        let t = [self.vertex(a), self.vertex(b), self.vertex(c)];
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
            self.tris.push(t);
            self.patch.push(PatchId(patch));
        }
    }

    /// Quad a-b-c-d (counter-clockwise seen from outside).
    pub fn quad(&mut self, a: Point3, b: Point3, c: Point3, d: Point3, patch: u32) {
        self.tri(a, b, c, patch);
        self.tri(a, c, d, patch);
    }

    pub fn info(&mut self, patch: u32, info: PatchInfo) {
        self.info.insert(PatchId(patch), info);
    }

    pub fn body(self, body: u16) -> SurfaceBody {
        SurfaceBody {
            body: BodyIx(body),
            positions: self.positions,
            tris: self.tris,
            patch: self.patch,
            patch_info: self.info,
        }
    }
}

/// Axis-aligned box `[lo, hi]`, one patch per face (0..6: −x, +x, −y, +y, −z, +z), each face
/// split into `n × n` quads.
pub fn box_body(lo: Point3, hi: Point3, n: usize, body: u16) -> SurfaceBody {
    let mut b = Builder::default();
    let s = hi - lo;
    // For each face: origin corner, two in-plane axes (u × v = outward normal), patch.
    let faces: [(Point3, Vec3, Vec3, u32, Vec3); 6] = [
        (
            lo,
            Vec3::new(0.0, 0.0, s.z),
            Vec3::new(0.0, s.y, 0.0),
            0,
            -Vec3::X,
        ),
        (
            Point3::new(hi.x, lo.y, lo.z),
            Vec3::new(0.0, s.y, 0.0),
            Vec3::new(0.0, 0.0, s.z),
            1,
            Vec3::X,
        ),
        (
            lo,
            Vec3::new(s.x, 0.0, 0.0),
            Vec3::new(0.0, 0.0, s.z),
            2,
            -Vec3::Y,
        ),
        (
            Point3::new(lo.x, hi.y, lo.z),
            Vec3::new(0.0, 0.0, s.z),
            Vec3::new(s.x, 0.0, 0.0),
            3,
            Vec3::Y,
        ),
        (
            lo,
            Vec3::new(0.0, s.y, 0.0),
            Vec3::new(s.x, 0.0, 0.0),
            4,
            -Vec3::Z,
        ),
        (
            Point3::new(lo.x, lo.y, hi.z),
            Vec3::new(s.x, 0.0, 0.0),
            Vec3::new(0.0, s.y, 0.0),
            5,
            Vec3::Z,
        ),
    ];
    let n = n.max(1);
    for (o, u, v, patch, normal) in faces {
        for i in 0..n {
            for j in 0..n {
                let (a0, a1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                let (b0, b1) = (j as f64 / n as f64, (j + 1) as f64 / n as f64);
                b.quad(
                    o + u * a0 + v * b0,
                    o + u * a1 + v * b0,
                    o + u * a1 + v * b1,
                    o + u * a0 + v * b1,
                    patch,
                );
            }
        }
        b.info(patch, PatchInfo::Plane { origin: o, normal });
    }
    b.body(body)
}

/// Closed polygon profile (counter-clockwise in xy, star-shaped around its vertex centroid)
/// extruded from z0 to z1. Patches: 0 bottom, 1 top, 2.. one per profile edge. Caps are fans
/// from the centroid.
pub fn extrusion(outer: &[[f64; 2]], z0: f64, z1: f64, body: u16) -> SurfaceBody {
    let mut b = Builder::default();
    let n = outer.len();
    let c = outer
        .iter()
        .fold([0.0, 0.0], |a, p| [a[0] + p[0], a[1] + p[1]]);
    let c = Point3::new(c[0] / n as f64, c[1] / n as f64, 0.0);
    for i in 0..n {
        let p = outer[i];
        let q = outer[(i + 1) % n];
        let (p0, q0) = (Point3::new(p[0], p[1], z0), Point3::new(q[0], q[1], z0));
        let (p1, q1) = (Point3::new(p[0], p[1], z1), Point3::new(q[0], q[1], z1));
        let patch = 2 + i as u32;
        b.quad(p0, q0, q1, p1, patch);
        let e = q0 - p0;
        b.info(
            patch,
            PatchInfo::Plane {
                origin: p0,
                normal: Vec3::new(e.y, -e.x, 0.0).normalize(),
            },
        );
        // Caps: fan from the centroid.
        b.tri(Point3::new(c.x, c.y, z0), q0, p0, 0);
        b.tri(Point3::new(c.x, c.y, z1), p1, q1, 1);
    }
    b.info(
        0,
        PatchInfo::Plane {
            origin: Point3::new(c.x, c.y, z0),
            normal: -Vec3::Z,
        },
    );
    b.info(
        1,
        PatchInfo::Plane {
            origin: Point3::new(c.x, c.y, z1),
            normal: Vec3::Z,
        },
    );
    b.body(body)
}

/// Solid of revolution about z of a closed profile in (r, z) given counter-clockwise (r ≥ 0;
/// points with r = 0 lie on the axis), `seg` segments. Patch per profile edge (cylinders,
/// planes or cones by geometry).
pub fn revolve(profile: &[[f64; 2]], seg: usize, body: u16) -> SurfaceBody {
    let mut b = Builder::default();
    let n = profile.len();
    let at = |rz: [f64; 2], k: usize| {
        let a = TAU * (k % seg) as f64 / seg as f64;
        Point3::new(rz[0] * a.cos(), rz[0] * a.sin(), rz[1])
    };
    for i in 0..n {
        let p = profile[i];
        let q = profile[(i + 1) % n];
        let patch = i as u32;
        for k in 0..seg {
            // Profile counter-clockwise in (r, z) → outward normals with this winding.
            b.quad(at(p, k), at(p, k + 1), at(q, k + 1), at(q, k), patch);
        }
        let info = if (p[0] - q[0]).abs() < 1e-12 && p[0] > 0.0 {
            PatchInfo::Cylinder {
                origin: Point3::ZERO,
                axis: Vec3::Z,
                radius: p[0],
            }
        } else if (p[1] - q[1]).abs() < 1e-12 {
            let up = if q[0] < p[0] { 1.0 } else { -1.0 };
            PatchInfo::Plane {
                origin: Point3::new(0.0, 0.0, p[1]),
                normal: Vec3::Z * up,
            }
        } else {
            PatchInfo::Other
        };
        b.info(patch, info);
    }
    b.body(body)
}

/// Cylinder of radius `r`, height `h`, base at the origin: patches 0 side, 1 top, 2 bottom.
pub fn cylinder(r: f64, h: f64, seg: usize, body: u16) -> SurfaceBody {
    // Profile (r, z) counter-clockwise: axis bottom → rim bottom → rim top → axis top.
    let mut s = revolve(&[[0.0, 0.0], [r, 0.0], [r, h], [0.0, h]], seg, body);
    // Renumber: revolve gives 0 bottom, 1 side, 2 top, 3 (axis, empty).
    for p in &mut s.patch {
        p.0 = match p.0 {
            1 => 0,
            2 => 1,
            _ => 2,
        };
    }
    let mut info = BTreeMap::new();
    info.insert(
        PatchId(0),
        PatchInfo::Cylinder {
            origin: Point3::ZERO,
            axis: Vec3::Z,
            radius: r,
        },
    );
    info.insert(
        PatchId(1),
        PatchInfo::Plane {
            origin: Point3::new(0.0, 0.0, h),
            normal: Vec3::Z,
        },
    );
    info.insert(
        PatchId(2),
        PatchInfo::Plane {
            origin: Point3::ZERO,
            normal: -Vec3::Z,
        },
    );
    s.patch_info = info;
    s
}

/// Exact volume of the cylinder polygon approximation (`seg` sides).
pub fn polygon_cylinder_volume(r: f64, h: f64, seg: usize) -> f64 {
    0.5 * seg as f64 * r * r * (TAU / seg as f64).sin() * h
}
