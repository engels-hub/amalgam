//! Synthetic shapes for the AM-15 resin tests: closed, outward-oriented surfaces of revolution
//! about +Z (cylinders, cups, spheres) and hollow spheres (outer shell + inward inner shell).

#![allow(dead_code, clippy::cast_precision_loss, reason = "test helpers")]

use std::f64::consts::PI;

use amg_core::glam::DVec3;
use amg_mesh::IndexedMesh;

/// Revolves the closed profile `(r, z)` (first and last point on the axis, `r = 0`) about +Z
/// with `segs` segments, centred at `(cx, cy)`. The result is flipped if needed so that it is
/// outward-oriented (positive volume).
pub fn revolve(profile: &[(f64, f64)], segs: usize, cx: f64, cy: f64) -> IndexedMesh {
    assert!(profile.len() >= 3);
    assert!(profile[0].0 == 0.0 && profile[profile.len() - 1].0 == 0.0);
    let mut pos = Vec::new();
    // Ring index of every profile point: a pole (one vertex) or `segs` vertices.
    let mut rings: Vec<(usize, bool)> = Vec::new();
    for &(r, z) in profile {
        let start = pos.len();
        if r == 0.0 {
            pos.push(DVec3::new(cx, cy, z));
            rings.push((start, true));
        } else {
            for k in 0..segs {
                let a = 2.0 * PI * k as f64 / segs as f64;
                pos.push(DVec3::new(cx + r * a.cos(), cy + r * a.sin(), z));
            }
            rings.push((start, false));
        }
    }
    let at = |ring: (usize, bool), k: usize| -> u32 {
        if ring.1 {
            ring.0 as u32
        } else {
            (ring.0 + k % segs) as u32
        }
    };
    let mut tris = Vec::new();
    for w in rings.windows(2) {
        let (a, b) = (w[0], w[1]);
        for k in 0..segs {
            let (a0, a1, b0, b1) = (at(a, k), at(a, k + 1), at(b, k), at(b, k + 1));
            match (a.1, b.1) {
                (true, true) => {}
                (true, false) => tris.push([a0, b1, b0]),
                (false, true) => tris.push([a0, a1, b0]),
                (false, false) => {
                    tris.push([a0, a1, b1]);
                    tris.push([a0, b1, b0]);
                }
            }
        }
    }
    let m = IndexedMesh::new(pos, tris).expect("valid revolve");
    if m.signed_volume() < 0.0 { flip(&m) } else { m }
}

/// The same surface with reversed orientation.
pub fn flip(m: &IndexedMesh) -> IndexedMesh {
    let tris = m.tris.iter().map(|t| [t[0], t[2], t[1]]).collect();
    IndexedMesh::new(m.positions.clone(), tris).expect("valid flip")
}

/// Disjoint union of meshes (no welding).
pub fn concat(parts: &[IndexedMesh]) -> IndexedMesh {
    let mut pos = Vec::new();
    let mut tris = Vec::new();
    for p in parts {
        let o = pos.len() as u32;
        pos.extend_from_slice(&p.positions);
        tris.extend(p.tris.iter().map(|t| t.map(|v| v + o)));
    }
    IndexedMesh::new(pos, tris).expect("valid concat")
}

/// Solid cylinder of radius `r` from `z0` to `z1`.
pub fn cylinder(r: f64, z0: f64, z1: f64, segs: usize) -> IndexedMesh {
    revolve(&[(0.0, z0), (r, z0), (r, z1), (0.0, z1)], segs, 0.0, 0.0)
}

/// A cup standing on its floor, open at the top: outer radius `r_out`, inner `r_in`, height
/// `h`, floor thickness `floor`. Its cavity is `π r_in² (h − floor)`.
pub fn cup(r_out: f64, r_in: f64, h: f64, floor: f64, segs: usize) -> IndexedMesh {
    revolve(
        &[
            (0.0, 0.0),
            (r_out, 0.0),
            (r_out, h),
            (r_in, h),
            (r_in, floor),
            (0.0, floor),
        ],
        segs,
        0.0,
        0.0,
    )
}

/// Profile of a sphere of radius `r` about `z = 0` with `n` latitude steps (pole to pole).
fn sphere_profile(r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..=n)
        .map(|i| {
            let th = PI * i as f64 / n as f64; // from the south pole
            if i == 0 || i == n {
                (0.0, -r * th.cos())
            } else {
                (r * th.sin(), -r * th.cos())
            }
        })
        .collect()
}

/// Closed sphere.
pub fn sphere(r: f64, n_lat: usize, segs: usize) -> IndexedMesh {
    revolve(&sphere_profile(r, n_lat), segs, 0.0, 0.0)
}

/// A hollow sphere: outer radius `r_out` (outward) and an inner shell of radius `r_in`
/// (facing the cavity). Its cavity is `4/3 π r_in³`.
pub fn hollow_sphere(r_out: f64, r_in: f64, n_lat: usize, segs: usize) -> IndexedMesh {
    concat(&[sphere(r_out, n_lat, segs), flip(&sphere(r_in, n_lat, segs))])
}

/// Volume of a revolved polygon of `segs` sides inscribed in radius `r`: `segs/2 r² sin(2π/segs)`
/// per unit height (the exact cross-section of the tessellated cylinder).
pub fn polygon_area(r: f64, segs: usize) -> f64 {
    0.5 * segs as f64 * r * r * (2.0 * PI / segs as f64).sin()
}
