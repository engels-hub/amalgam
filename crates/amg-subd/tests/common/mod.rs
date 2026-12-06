//! Reference cages of S09 §Performance targets, shared by tests and benches.
//!
//! - **C1**: 6×6×6 box form with 8 creased edges (216 faces).
//! - **C2**: organic character-like cage, 2 000 faces, 24 extraordinary vertices, 2 semi-sharp
//!   loops: a quadball (18×18 per side, 8 valence-3 vertices) with two 7-segment limbs
//!   extruded from single faces (each adds four valence-5 and four valence-3 vertices); the
//!   limb base loops have sharpness 1.5 and 2.5; positions get fixed-seed noise.

#![allow(
    dead_code,
    clippy::expect_used,
    reason = "test fixtures: each test binary uses a subset; bad fixtures panic"
)]

use std::collections::HashMap;

use amg_core::{Point3, Tolerance, Vec3};
use amg_subd::{CageBuilder, SHARPNESS_INFINITE, SubdCage, SubdOptions, VertId};

/// Box surface with `n × n` quads per side: lattice coordinates per vertex and CCW faces.
pub fn lattice_box(n: u32) -> (Vec<[u32; 3]>, Vec<Vec<u32>>) {
    let mut index: HashMap<[u32; 3], u32> = HashMap::new();
    let mut lat = Vec::new();
    let mut faces = Vec::new();
    for a in 0..3 {
        for side in [0, n] {
            let (u, w) = if side == n {
                ((a + 1) % 3, (a + 2) % 3)
            } else {
                ((a + 2) % 3, (a + 1) % 3)
            };
            for p in 0..n {
                for r in 0..n {
                    let mut f = Vec::with_capacity(4);
                    for (du, dw) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
                        let mut c = [0u32; 3];
                        c[a] = side;
                        c[u] = p + du;
                        c[w] = r + dw;
                        let id = *index.entry(c).or_insert_with(|| {
                            lat.push(c);
                            (lat.len() - 1) as u32
                        });
                        f.push(id);
                    }
                    faces.push(f);
                }
            }
        }
    }
    (lat, faces)
}

/// C1: 6×6×6 box form (60 mm cube) with 8 infinitely sharp edges along two cube edges.
pub fn c1() -> SubdCage {
    let n = 6;
    let (lat, faces) = lattice_box(n);
    let mut b = CageBuilder::new(SubdOptions::default());
    for c in &lat {
        b.vertex(Point3::new(
            10.0 * f64::from(c[0]),
            10.0 * f64::from(c[1]),
            10.0 * f64::from(c[2]),
        ));
    }
    for f in &faces {
        let ids: Vec<VertId> = f.iter().map(|&i| VertId(i)).collect();
        b.face(&ids).expect("C1 face");
    }
    let at = |c: [u32; 3]| VertId(lat.iter().position(|&l| l == c).expect("lattice") as u32);
    for i in 0..n {
        b.crease(at([i, 0, 0]), at([i + 1, 0, 0]), SHARPNESS_INFINITE)
            .expect("crease");
    }
    for k in 0..2 {
        b.crease(at([0, 0, k]), at([0, 0, k + 1]), SHARPNESS_INFINITE)
            .expect("crease");
    }
    b.finish(&Tolerance::DEFAULT).expect("C1")
}

/// Deterministic pseudo-random numbers in [0, 1) (64-bit LCG, fixed seed).
pub struct Lcg(pub u64);

impl Lcg {
    pub fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// C2 (see the module docs). Radius 50 mm.
pub fn c2() -> SubdCage {
    let n = 18;
    let r = 50.0;
    let (lat, mut faces) = lattice_box(n);
    let mut pos: Vec<Point3> = lat
        .iter()
        .map(|c| {
            let v = Vec3::new(
                f64::from(c[0]) / f64::from(n) - 0.5,
                f64::from(c[1]) / f64::from(n) - 0.5,
                f64::from(c[2]) / f64::from(n) - 0.5,
            );
            v.normalize() * r
        })
        .collect();
    // Two limbs: faces in the middle of the +x and +z sides.
    let mid = |a: usize, u: usize, w: usize| {
        faces
            .iter()
            .position(|f| {
                f.iter().all(|&v| lat[v as usize][a] == n)
                    && f.iter()
                        .any(|&v| lat[v as usize][u] == n / 2 && lat[v as usize][w] == n / 2)
                    && f.iter()
                        .all(|&v| lat[v as usize][u] >= n / 2 && lat[v as usize][w] >= n / 2)
            })
            .expect("limb face")
    };
    let limb_faces = [mid(0, 1, 2), mid(2, 0, 1)];
    let mut loops = Vec::new();
    let mut new_faces = Vec::new();
    for &fi in &limb_faces {
        let base = faces[fi].clone();
        let centre = base.iter().map(|&v| pos[v as usize]).sum::<Point3>() / 4.0;
        let normal = centre.normalize();
        loops.push(base.clone());
        let mut prev = base.clone();
        for k in 1..=7 {
            let ring: Vec<u32> = base
                .iter()
                .map(|&v| {
                    let p = pos[v as usize];
                    let shrink = 1.0 - 0.06 * f64::from(k);
                    pos.push(centre + (p - centre) * shrink + normal * (4.0 * f64::from(k)));
                    (pos.len() - 1) as u32
                })
                .collect();
            for i in 0..4 {
                let j = (i + 1) % 4;
                new_faces.push(vec![prev[i], prev[j], ring[j], ring[i]]);
            }
            prev = ring;
        }
        new_faces.push(prev);
    }
    let mut keep: Vec<Vec<u32>> = faces
        .drain(..)
        .enumerate()
        .filter(|(i, _)| !limb_faces.contains(i))
        .map(|(_, f)| f)
        .collect();
    keep.extend(new_faces);
    let mut rng = Lcg(0x5EED_C2C2);
    for p in &mut pos {
        *p += Vec3::new(rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5) * 0.8;
    }
    let mut b = CageBuilder::new(SubdOptions::default());
    for &p in &pos {
        b.vertex(p);
    }
    for f in &keep {
        let ids: Vec<VertId> = f.iter().map(|&i| VertId(i)).collect();
        b.face(&ids).expect("C2 face");
    }
    for (lp, s) in loops.iter().zip([1.5f32, 2.5]) {
        for i in 0..4 {
            b.crease(VertId(lp[i]), VertId(lp[(i + 1) % 4]), s)
                .expect("loop crease");
        }
    }
    b.finish(&Tolerance::DEFAULT).expect("C2")
}

/// Number of vertices whose valence is not the regular one (4 inside, 3 on a boundary).
pub fn extraordinary_count(c: &SubdCage) -> usize {
    c.vertices()
        .filter(|&v| {
            let regular = if c.is_boundary_vertex(v) { 3 } else { 4 };
            c.valence(v) != regular
        })
        .count()
}

// ----- primitive cages (FRM-06 tests; FRM-02 primitives do not exist yet) -----------------

/// A cage from positions and CCW faces (default options, no creases).
pub fn from_polygons(pos: &[Point3], faces: &[Vec<u32>]) -> SubdCage {
    SubdCage::from_polygons(pos, faces, SubdOptions::default(), &Tolerance::DEFAULT)
        .expect("primitive cage")
}

/// Box form: `n × n` quads per side of a `size` cube (Fusion box, no creases).
pub fn prim_box(n: u32, size: f64) -> SubdCage {
    let (lat, faces) = lattice_box(n);
    let s = size / f64::from(n);
    let pos: Vec<Point3> = lat
        .iter()
        .map(|c| {
            Point3::new(
                f64::from(c[0]) * s,
                f64::from(c[1]) * s,
                f64::from(c[2]) * s,
            )
        })
        .collect();
    from_polygons(&pos, &faces)
}

/// Quadball: an `n × n`-per-side box projected onto a sphere of radius `r`.
pub fn prim_quadball(n: u32, r: f64) -> SubdCage {
    let (lat, faces) = lattice_box(n);
    let pos: Vec<Point3> = lat
        .iter()
        .map(|c| {
            Vec3::new(
                f64::from(c[0]) / f64::from(n) - 0.5,
                f64::from(c[1]) / f64::from(n) - 0.5,
                f64::from(c[2]) / f64::from(n) - 0.5,
            )
            .normalize()
                * r
        })
        .collect();
    from_polygons(&pos, &faces)
}

/// Ring of `around` points of radius `r` at height `z`.
fn ring(around: u32, r: f64, z: f64) -> Vec<Point3> {
    (0..around)
        .map(|i| {
            let a = std::f64::consts::TAU * f64::from(i) / f64::from(around);
            Point3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

/// Quad strips between consecutive rings (`rings` rings of `around` points, CCW from outside
/// for rings stacked along +z).
fn tube_faces(around: u32, rings: u32, closed: bool) -> Vec<Vec<u32>> {
    let mut faces = Vec::new();
    let strips = if closed { rings } else { rings - 1 };
    for k in 0..strips {
        let k2 = (k + 1) % rings;
        for i in 0..around {
            let j = (i + 1) % around;
            faces.push(vec![
                k * around + i,
                k * around + j,
                k2 * around + j,
                k2 * around + i,
            ]);
        }
    }
    faces
}

/// Cylinder form: `around` faces around, `height_faces` along the axis, radius `r`, height
/// `h`, closed by two n-gon caps (or open).
pub fn prim_cylinder(around: u32, height_faces: u32, r: f64, h: f64, caps: bool) -> SubdCage {
    let mut pos = Vec::new();
    for k in 0..=height_faces {
        pos.extend(ring(around, r, h * f64::from(k) / f64::from(height_faces)));
    }
    let mut faces = tube_faces(around, height_faces + 1, false);
    if caps {
        faces.push((0..around).rev().collect());
        faces.push((0..around).map(|i| height_faces * around + i).collect());
    }
    from_polygons(&pos, &faces)
}

/// Sphere form: `lon` faces around, `lat` faces pole to pole (triangle fans at the poles).
pub fn prim_sphere(lon: u32, lat: u32, r: f64) -> SubdCage {
    let mut pos = vec![Point3::new(0.0, 0.0, -r)];
    for k in 1..lat {
        let phi =
            std::f64::consts::PI * f64::from(k) / f64::from(lat) - std::f64::consts::FRAC_PI_2;
        pos.extend(ring(lon, r * phi.cos(), r * phi.sin()));
    }
    let top = pos.len() as u32;
    pos.push(Point3::new(0.0, 0.0, r));
    let at = |k: u32, i: u32| 1 + k * lon + i % lon;
    let mut faces = Vec::new();
    for i in 0..lon {
        faces.push(vec![0, at(0, i + 1), at(0, i)]);
        faces.push(vec![top, at(lat - 2, i), at(lat - 2, i + 1)]);
    }
    for k in 0..lat - 2 {
        for i in 0..lon {
            faces.push(vec![at(k, i), at(k, i + 1), at(k + 1, i + 1), at(k + 1, i)]);
        }
    }
    from_polygons(&pos, &faces)
}

/// Torus form: `around` × `tube` quads, all regular.
pub fn prim_torus(around: u32, tube: u32, major: f64, minor: f64) -> SubdCage {
    let mut pos = Vec::new();
    for i in 0..around {
        let a = std::f64::consts::TAU * f64::from(i) / f64::from(around);
        for j in 0..tube {
            let b = std::f64::consts::TAU * f64::from(j) / f64::from(tube);
            let rr = major + minor * b.cos();
            pos.push(Point3::new(rr * a.cos(), rr * a.sin(), minor * b.sin()));
        }
    }
    let at = |i: u32, j: u32| (i % around) * tube + j % tube;
    let mut faces = Vec::new();
    for i in 0..around {
        for j in 0..tube {
            faces.push(vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    from_polygons(&pos, &faces)
}

/// Plane form: open `nx × ny` grid of `size` × `size` mm.
pub fn prim_plane(nx: u32, ny: u32, size: f64) -> SubdCage {
    let mut pos = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            pos.push(Point3::new(
                size * f64::from(i) / f64::from(nx),
                size * f64::from(j) / f64::from(ny),
                2.0 * ((f64::from(i) * 0.7).sin() + (f64::from(j) * 0.5).cos()),
            ));
        }
    }
    let at = |i: u32, j: u32| j * (nx + 1) + i;
    let mut faces = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            faces.push(vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    from_polygons(&pos, &faces)
}

/// Face form: one quad.
pub fn prim_face() -> SubdCage {
    let pos = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(20.0, 0.0, 1.0),
        Point3::new(22.0, 18.0, 0.0),
        Point3::new(-1.0, 20.0, 2.0),
    ];
    from_polygons(&pos, &[vec![0, 1, 2, 3]])
}

/// Pipe form: an open tube of `around` faces along a bent path of `segments` steps.
pub fn prim_pipe(around: u32, segments: u32, r: f64) -> SubdCage {
    let mut pos = Vec::new();
    for k in 0..=segments {
        let t = f64::from(k) / f64::from(segments);
        let bend = 0.8 * t;
        let centre = Point3::new(30.0 * bend.sin(), 0.0, 30.0 * t);
        for p in ring(around, r, 0.0) {
            // Rotate the ring about y by `bend`, then move it to the centre.
            let (s, c) = bend.sin_cos();
            pos.push(centre + Vec3::new(p.x * c, p.y, -p.x * s));
        }
    }
    from_polygons(&pos, &tube_faces(around, segments + 1, false))
}
