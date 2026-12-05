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
