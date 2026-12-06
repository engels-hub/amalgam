//! FRM-15 Done-when 3: `PatchTable::closest_point` of 10 k random points within 5 mm of C2
//! agrees with a dense-sampling brute force within 1e-6 mm; plus `ray_cast` checks.
//!
//! The brute force does not use the BVH or Newton: it samples every root face of C2 on a
//! 17 × 17 parameter grid, takes every face with a sample near the nearest one, and refines
//! the best sample of each such face by a derivative-free pattern search on `eval`.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "tests")]

mod common;

use std::collections::HashMap;

use amg_core::{Dir3, Point3, Ray3, Tolerance};
use amg_subd::FaceId;
use amg_subd::eval::{DEFAULT_ISOLATION_LEVEL, PatchTable};
use common::Lcg;
use rayon::prelude::*;

const GRID: usize = 16;
const CELL: f64 = 1.0;

struct Samples {
    pts: Vec<(Point3, FaceId, [f64; 2])>,
    grid: HashMap<(i64, i64, i64), Vec<u32>>,
}

fn key(p: Point3) -> (i64, i64, i64) {
    (
        (p.x / CELL).floor() as i64,
        (p.y / CELL).floor() as i64,
        (p.z / CELL).floor() as i64,
    )
}

fn samples(pt: &PatchTable, faces: &[FaceId]) -> Samples {
    let pts: Vec<(Point3, FaceId, [f64; 2])> = faces
        .par_iter()
        .flat_map_iter(|&f| {
            (0..(GRID + 1) * (GRID + 1)).map(move |i| {
                let uv = [
                    (i % (GRID + 1)) as f64 / GRID as f64,
                    (i / (GRID + 1)) as f64 / GRID as f64,
                ];
                (pt.eval(f, 0, uv).point, f, uv)
            })
        })
        .collect();
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for (i, s) in pts.iter().enumerate() {
        grid.entry(key(s.0)).or_default().push(i as u32);
    }
    Samples { pts, grid }
}

/// Derivative-free refinement of `|X(uv) − p|` on one root face from a starting parameter.
fn pattern_search(pt: &PatchTable, f: FaceId, p: Point3, mut uv: [f64; 2]) -> f64 {
    let mut best = pt.eval(f, 0, uv).point.distance(p);
    let mut h = 1.0 / GRID as f64;
    while h > 1e-11 {
        let mut moved = false;
        for (du, dv) in [
            (1.0, 0.0),
            (-1.0, 0.0),
            (0.0, 1.0),
            (0.0, -1.0),
            (1.0, 1.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ] {
            let c = [
                (uv[0] + du * h).clamp(0.0, 1.0),
                (uv[1] + dv * h).clamp(0.0, 1.0),
            ];
            let d = pt.eval(f, 0, c).point.distance(p);
            if d < best {
                best = d;
                uv = c;
                moved = true;
            }
        }
        if !moved {
            h *= 0.5;
        }
    }
    best
}

/// Brute-force distance from `p` to the limit surface (see the module docs).
fn brute_force(pt: &PatchTable, s: &Samples, p: Point3, reach: f64) -> f64 {
    let (x, y, z) = key(p);
    let r = (reach / CELL).ceil() as i64;
    let mut near: Vec<(f64, u32)> = Vec::new();
    for dx in -r..=r {
        for dy in -r..=r {
            for dz in -r..=r {
                if let Some(c) = s.grid.get(&(x + dx, y + dy, z + dz)) {
                    near.extend(c.iter().map(|&i| (s.pts[i as usize].0.distance(p), i)));
                }
            }
        }
    }
    let ds = near.iter().map(|n| n.0).fold(f64::INFINITY, f64::min);
    assert!(ds.is_finite(), "no sample within {reach} mm of {p:?}");
    // Every face with a sample within the nearest distance plus a margin larger than the
    // sample spacing; start from its best sample.
    let mut start: HashMap<FaceId, (f64, [f64; 2])> = HashMap::new();
    for &(d, i) in &near {
        if d <= ds + 1.0 {
            let (_, f, uv) = s.pts[i as usize];
            let e = start.entry(f).or_insert((d, uv));
            if d < e.0 {
                *e = (d, uv);
            }
        }
    }
    start
        .iter()
        .map(|(&f, &(_, uv))| pattern_search(pt, f, p, uv))
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn closest_point_matches_brute_force_on_c2() {
    let cage = common::c2();
    let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
    let faces: Vec<FaceId> = cage.faces().collect();
    let s = samples(&pt, &faces);
    let mut rng = Lcg(0xC105_E5E7);
    let queries: Vec<Point3> = (0..10_000)
        .map(|_| {
            let f = faces[(rng.next() * faces.len() as f64) as usize];
            let uv = [rng.next(), rng.next()];
            let e = pt.eval(f, 0, uv);
            let n = e.normal().expect("normal");
            let jitter = Point3::new(rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5) * 0.1;
            e.point + n * ((2.0 * rng.next() - 1.0) * 4.9) + jitter
        })
        .collect();
    let results: Vec<(f64, f64)> = queries
        .par_iter()
        .map(|&p| {
            let cp = pt.closest_point(p, 6.0).expect("closest point within 6 mm");
            // The reported point is the surface at the reported parameter.
            let at = pt.eval(cp.face, cp.sub, cp.uv).point;
            assert!(at.distance(cp.point) < 1e-9, "point/parameter mismatch");
            assert!((cp.point.distance(p) - cp.distance).abs() < 1e-12);
            (cp.distance, brute_force(&pt, &s, p, 6.0))
        })
        .collect();
    let mut worst = 0.0f64;
    for (i, &(d, b)) in results.iter().enumerate() {
        let diff = (d - b).abs();
        assert!(
            diff <= 1e-6,
            "query {i} {:?}: closest_point {d} vs brute force {b} (diff {diff:e} mm)",
            queries[i]
        );
        assert!(d <= 5.0 + 1e-9, "query {i} farther than 5 mm: {d}");
        worst = worst.max(diff);
    }
    eprintln!("10000 queries, max |closest_point - brute force| = {worst:.3e} mm");
}

#[test]
fn closest_point_respects_max_dist() {
    let cage = common::c1();
    let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
    // C1 is the cube [0, 60]³; a point 10 mm above the top face centre.
    let p = Point3::new(30.0, 30.0, 70.0);
    assert!(pt.closest_point(p, 5.0).is_none());
    let cp = pt.closest_point(p, 20.0).expect("within 20 mm");
    assert!(cp.distance > 9.0 && cp.distance < 20.0, "{}", cp.distance);
}

#[test]
fn ray_cast_hits_the_limit_surface() {
    let cage = common::c2();
    let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
    let faces: Vec<FaceId> = cage.faces().collect();
    let mut rng = Lcg(0x0000_5EED_4A75);
    let mut hits = 0;
    for _ in 0..500 {
        let f = faces[(rng.next() * faces.len() as f64) as usize];
        let uv = [rng.next(), rng.next()];
        let e = pt.eval(f, 0, uv);
        let n = e.normal().expect("normal");
        // Short ray along −n from just outside: must hit at the sampled point.
        let o = e.point + n * 0.5;
        let ray = Ray3 {
            origin: o,
            dir: Dir3::new(-n, &Tolerance::DEFAULT).expect("dir"),
        };
        let (t, hit) = pt.ray_cast(&ray, 10.0).expect("hit");
        assert!(
            (t - 0.5).abs() < 1e-7 && hit.point.distance(e.point) < 1e-7,
            "t {t}, miss {:e}",
            hit.point.distance(e.point)
        );
        // Oblique ray from farther away towards the same point: the first hit is no farther
        // than the point and lies on the surface and on the ray.
        let side = n.any_orthonormal_vector();
        let o2 = e.point + (n + side * (rng.next() - 0.5)) * 15.0;
        let to = e.point - o2;
        let ray2 = Ray3 {
            origin: o2,
            dir: Dir3::new(to, &Tolerance::DEFAULT).expect("dir"),
        };
        let (t2, hit2) = pt.ray_cast(&ray2, 100.0).expect("oblique hit");
        assert!(t2 <= to.length() + 1e-6, "first hit beyond the target");
        assert!(ray2.at(t2).distance(hit2.point) < 1e-7);
        let back = pt.eval(hit2.face, hit2.sub, hit2.uv).point;
        assert!(back.distance(hit2.point) < 1e-9);
        hits += 1;
    }
    assert_eq!(hits, 500);
    // A ray pointing away from the form misses.
    let away = Ray3 {
        origin: Point3::new(0.0, 0.0, 200.0),
        dir: Dir3::Z,
    };
    assert!(pt.ray_cast(&away, 1e3).is_none());
}
