//! MESH-33 fixtures (shared with `amg-features/tests/mesh_protect.rs` through `#[path]`):
//! a tessellated plate with four drilled holes, an icosphere to reduce next to it, a box
//! blocker, and the measurements of the Done-when.
#![allow(
    dead_code,
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation
)]

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

use amg_core::Point3;
use amg_mesh::IndexedMesh;

/// Half the size of one plate tile, mm.
pub const TILE: f64 = 10.0;
/// Hole radius, mm.
pub const HOLE_R: f64 = 4.0;
/// Plate thickness, mm.
pub const THICK: f64 = 5.0;
/// Hole centres (the four corner tiles of a 3 x 3 tile plate centred on the origin).
pub const HOLES: [(f64, f64); 4] = [(-20.0, -20.0), (20.0, -20.0), (-20.0, 20.0), (20.0, 20.0)];
/// The plate spans `-HALF..HALF` in x and y.
pub const HALF: f64 = 30.0;

/// A 60 x 60 x 5 mm plate with four 8 mm through holes, closed, outward oriented and welded.
/// Every tile edge has `per` segments; hole tiles have `4 per` facets on the hole and `rings`
/// rings between the hole and the tile border; walls have `layers` rows. Plain tiles are a
/// `per x per` grid, or with `coarse` a fan from the tile centre (like a CAD STL export: few
/// large triangles on flat faces, many on the holes).
pub fn plate(per: u32, rings: u32, layers: u32, coarse: bool) -> IndexedMesh {
    let mut p2: Vec<(f64, f64)> = Vec::new();
    let mut look: HashMap<(i64, i64), u32> = HashMap::new();
    let mut v2 = |x: f64, y: f64| -> u32 {
        let k = ((x * 1e6).round() as i64, (y * 1e6).round() as i64);
        *look.entry(k).or_insert_with(|| {
            p2.push((x, y));
            (p2.len() - 1) as u32
        })
    };
    let mut t2: Vec<[u32; 3]> = Vec::new();
    // Grid coordinate k of a tile edge: the border points of a hole tile at uniform angles.
    let u = |k: u32| -> f64 {
        if k == 0 {
            -TILE
        } else if k == per {
            TILE
        } else {
            TILE * (-FRAC_PI_4 + FRAC_PI_2 * f64::from(k) / f64::from(per)).tan()
        }
    };
    let m = 4 * per;
    // Border point `j` of the tile at `(cx, cy)`, counter-clockwise from the corner at -45 deg.
    let outer = |cx: f64, cy: f64, j: u32| -> (f64, f64) {
        let (s, k) = ((j % m) / per, (j % m) % per);
        let (x, y) = match s {
            0 => (TILE, u(k)),
            1 => (-u(k), TILE),
            2 => (-TILE, -u(k)),
            _ => (u(k), -TILE),
        };
        (cx + x, cy + y)
    };
    for ty in -1i32..=1 {
        for tx in -1i32..=1 {
            let (cx, cy) = (f64::from(tx) * 2.0 * TILE, f64::from(ty) * 2.0 * TILE);
            if tx != 0 && ty != 0 {
                let inner = |j: u32| -> (f64, f64) {
                    let th = -FRAC_PI_4 + TAU * f64::from(j % m) / f64::from(m);
                    (cx + HOLE_R * th.cos(), cy + HOLE_R * th.sin())
                };
                let at = |i: u32, j: u32| -> (f64, f64) {
                    let (a, b) = (inner(j), outer(cx, cy, j));
                    if i == 0 {
                        a
                    } else if i == rings {
                        b
                    } else {
                        let t = f64::from(i) / f64::from(rings);
                        (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
                    }
                };
                for i in 0..rings {
                    for j in 0..m {
                        let q = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]
                            .map(|(x, y)| v2(x, y));
                        t2.push([q[0], q[1], q[2]]);
                        t2.push([q[0], q[2], q[3]]);
                    }
                }
            } else if coarse {
                let c = v2(cx, cy);
                for j in 0..m {
                    let (a, b) = (outer(cx, cy, j), outer(cx, cy, j + 1));
                    t2.push([c, v2(a.0, a.1), v2(b.0, b.1)]);
                }
            } else {
                for i in 0..per {
                    for j in 0..per {
                        let q = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
                            .map(|(a, b)| v2(cx + u(a), cy + u(b)));
                        t2.push([q[0], q[1], q[2]]);
                        t2.push([q[0], q[2], q[3]]);
                    }
                }
            }
        }
    }
    // Extrude: top at z = THICK, bottom at z = 0, walls along the 2-D boundary edges.
    let mut pos: Vec<Point3> = Vec::new();
    let mut ids: HashMap<(u32, u32), u32> = HashMap::new();
    let mut v3 = |v: u32, l: u32| -> u32 {
        *ids.entry((v, l)).or_insert_with(|| {
            let (x, y) = p2[v as usize];
            pos.push(Point3::new(x, y, THICK * f64::from(l) / f64::from(layers)));
            (pos.len() - 1) as u32
        })
    };
    let mut tris = Vec::new();
    let mut count: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &t2 {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *count.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    for t in &t2 {
        tris.push(t.map(|v| v3(v, layers)));
        tris.push([v3(t[0], 0), v3(t[2], 0), v3(t[1], 0)]);
    }
    for t in &t2 {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if count[&(a.min(b), a.max(b))] == 1 {
                for l in 0..layers {
                    let (a0, b0, a1, b1) = (v3(a, l), v3(b, l), v3(a, l + 1), v3(b, l + 1));
                    tris.push([a0, b0, b1]);
                    tris.push([a0, b1, a1]);
                }
            }
        }
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// `a` then `b` as one mesh (face ids of `b` follow those of `a`).
pub fn merge(a: &IndexedMesh, b: &IndexedMesh) -> IndexedMesh {
    let off = a.positions.len() as u32;
    let mut pos = a.positions.clone();
    pos.extend_from_slice(&b.positions);
    let mut tris = a.tris.clone();
    tris.extend(b.tris.iter().map(|t| t.map(|v| v + off)));
    IndexedMesh::new(pos, tris).unwrap()
}

/// Icosphere above the plate (freeform for a reduce: neither plane nor cylinder).
pub fn sphere(sub: u32) -> IndexedMesh {
    let s = amg_testkit::shapes::icosphere(Point3::new(0.0, 0.0, 30.0), 15.0, sub);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

/// Closed axis-aligned box, outward oriented.
pub fn box_mesh(min: Point3, max: Point3) -> IndexedMesh {
    let c = |i: u32| {
        Point3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let pos: Vec<Point3> = (0..8).map(c).collect();
    let quads = [
        [0, 2, 3, 1], // z min
        [4, 5, 7, 6], // z max
        [0, 1, 5, 4], // y min
        [2, 6, 7, 3], // y max
        [0, 4, 6, 2], // x min
        [1, 3, 7, 5], // x max
    ];
    let mut tris = Vec::new();
    for q in quads {
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }
    IndexedMesh::new(pos, tris).unwrap()
}

type TriKey = [[u64; 3]; 3];

/// Bit pattern of a triangle, rotated so the smallest corner comes first (orientation kept).
pub fn tri_key(m: &IndexedMesh, t: [u32; 3]) -> TriKey {
    let k = t.map(|v| {
        let p = m.positions[v as usize];
        [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
    });
    let i = (0..3).min_by_key(|&i| k[i]).unwrap();
    [k[i], k[(i + 1) % 3], k[(i + 2) % 3]]
}

/// Input faces flagged in `which` that are not in `output` bit for bit.
pub fn missing_faces(input: &IndexedMesh, which: &[bool], output: &IndexedMesh) -> usize {
    let have: HashSet<TriKey> = output.tris.iter().map(|&t| tri_key(output, t)).collect();
    input
        .tris
        .iter()
        .zip(which)
        .filter(|(t, w)| **w && !have.contains(&tri_key(input, **t)))
        .count()
}

/// Closed two-manifold: every directed edge once, and its reverse once.
pub fn watertight(m: &IndexedMesh) -> bool {
    let mut e: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &m.tris {
        for k in 0..3 {
            *e.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    e.iter()
        .all(|(&(a, b), &n)| n == 1 && e.get(&(b, a)) == Some(&1))
}

/// Measurements of the plate part of a mesh (faces with a centroid below `THICK + 1`).
#[derive(Debug, Default, Clone, Copy)]
pub struct PlateShape {
    /// Largest distance (mm) of a vertex of a flat face (normal within 2.6 degrees of an axis)
    /// from the plane it belongs to; infinite if a plate face is neither flat nor on a hole
    /// wall.
    pub plane_dev: f64,
    /// Largest radial distance of a hole wall face (its corners, edge midpoints and centroid)
    /// from the input hole (the regular `facets`-gon of radius `HOLE_R`), relative to `HOLE_R`.
    pub radius_dev: f64,
    /// Faces of the plate part.
    pub faces: usize,
}

/// Radius of the input hole polygon (`facets` facets, corners at `-pi/4 + 2 pi j / facets`)
/// in direction `phi`.
fn hole_polygon_radius(phi: f64, facets: u32) -> f64 {
    let d = TAU / f64::from(facets);
    let t = (phi + FRAC_PI_4).rem_euclid(TAU);
    let mid = ((t / d).floor() + 0.5) * d;
    HOLE_R * (0.5 * d).cos() / (t - mid).cos()
}

/// Measures the plate part of `m`; the input holes have `facets` facets (`4 per`).
pub fn plate_shape(m: &IndexedMesh, facets: u32) -> PlateShape {
    let mut s = PlateShape::default();
    for t in &m.tris {
        let [a, b, c] = t.map(|v| m.positions[v as usize]);
        let cen = (a + b + c) / 3.0;
        if cen.z > THICK + 1.0 {
            continue;
        }
        s.faces += 1;
        let n = (b - a).cross(c - a).normalize();
        let hole = HOLES
            .iter()
            .find(|(hx, hy)| (cen.x - hx).hypot(cen.y - hy) < 1.5 * HOLE_R);
        if n.z.abs() > 0.999 {
            let plane = if cen.z > THICK / 2.0 { THICK } else { 0.0 };
            for p in [a, b, c] {
                s.plane_dev = s.plane_dev.max((p.z - plane).abs());
            }
        } else if n.x.abs() > 0.999 && cen.x.abs() > HALF - 1.0 {
            for p in [a, b, c] {
                s.plane_dev = s.plane_dev.max((p.x.abs() - HALF).abs());
            }
        } else if n.y.abs() > 0.999 && cen.y.abs() > HALF - 1.0 {
            for p in [a, b, c] {
                s.plane_dev = s.plane_dev.max((p.y.abs() - HALF).abs());
            }
        } else if let Some((hx, hy)) = hole
            && n.z.abs() < 0.5
        {
            let samples = [a, b, c, (a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5, cen];
            for p in samples {
                let (dx, dy) = (p.x - hx, p.y - hy);
                let want = hole_polygon_radius(dy.atan2(dx), facets);
                s.radius_dev = s.radius_dev.max((dx.hypot(dy) - want).abs() / HOLE_R);
            }
        } else {
            s.plane_dev = f64::INFINITY;
        }
    }
    s
}
