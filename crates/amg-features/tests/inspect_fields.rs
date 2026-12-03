//! INS-05: mesh analysis fields (draft, accessibility, curvature) against analytic values and
//! a brute-force ray-cast ground truth, determinism across thread counts, and the 1 M-vertex
//! timings (asserted only under `AMG_STRICT_TIMING=1`; the numbers are printed).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stderr,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::time::Instant;

use amg_core::{Dir3, Point3, Quat, Ray3, Transform, Vec3};
use amg_features::inspect::fields::{
    CurvatureKind, DraftClass, DraftStats, accessibility, accessibility_ray,
    accessibility_with_normals, curvatures, curvatures_from_normals, draft_angle, draft_class,
    draft_field, draft_from_normals, finite_range, mesh_curvature, quantile_range, vertex_normals,
};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::geodesic_sphere;
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use amg_testkit::shapes;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn in_pool<T: Send>(threads: usize, f: impl FnOnce() -> T + Send) -> T {
    rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .unwrap()
        .install(f)
}

fn deg(r: f64) -> f64 {
    r.to_degrees()
}

/// A closed surface of revolution about +Z: rings `(r, z)` (bottom to top) with `n` segments,
/// flat caps with a centre vertex. Outward, counter-clockwise. Returns the mesh and the ring of
/// every vertex (`usize::MAX` for the cap centres).
fn revolved(profile: &[(f64, f64)], n: u32) -> (IndexedMesh, Vec<usize>) {
    let mut pos = Vec::new();
    let mut ring = Vec::new();
    for (k, &(r, z)) in profile.iter().enumerate() {
        for j in 0..n {
            let phi = TAU * f64::from(j) / f64::from(n);
            pos.push(Point3::new(r * phi.cos(), r * phi.sin(), z));
            ring.push(k);
        }
    }
    let id = |k: usize, j: u32| (k as u32) * n + (j % n);
    let mut tris = Vec::new();
    for k in 0..profile.len() - 1 {
        for j in 0..n {
            let (a, b, c, d) = (id(k, j), id(k, j + 1), id(k + 1, j + 1), id(k + 1, j));
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }
    }
    let bottom = pos.len() as u32;
    pos.push(Point3::new(0.0, 0.0, profile[0].1));
    ring.push(usize::MAX);
    let top = pos.len() as u32;
    pos.push(Point3::new(0.0, 0.0, profile[profile.len() - 1].1));
    ring.push(usize::MAX);
    let last = profile.len() - 1;
    for j in 0..n {
        tris.push([bottom, id(0, j + 1), id(0, j)]);
        tris.push([top, id(last, j), id(last, j + 1)]);
    }
    (IndexedMesh::new(pos, tris).unwrap(), ring)
}

fn rigid() -> Transform {
    Transform::from_rotation_translation(
        Quat::from_axis_angle(Vec3::new(1.0, -2.0, 0.5).normalize(), 0.9),
        Vec3::new(120.0, -40.0, 7.5),
    )
}

fn world_dir(t: &Transform, d: Vec3) -> Dir3 {
    Dir3::new(t.transform_vector3(d), &amg_core::Tolerance::DEFAULT).unwrap()
}

// ---- draft ------------------------------------------------------------------------------------

/// Done-when 1a: draft on a cylinder wall along its axis is 0 ± 1e-9 rad (vertices of the
/// interior rings; the rims share normals with the caps), placed at identity and rotated.
#[test]
fn draft_on_a_cylinder_wall_along_its_axis_is_zero() {
    let profile: Vec<(f64, f64)> = (0..=4).map(|k| (5.0, 5.0 * f64::from(k))).collect();
    let (m, ring) = revolved(&profile, 64);
    for (t, pull) in [
        (Transform::IDENTITY, Dir3::Z),
        (Transform::IDENTITY, Dir3::NEG_Z),
        (rigid(), world_dir(&rigid(), Vec3::Z)),
    ] {
        let d = draft_angle(&m, &t, pull);
        assert_eq!(d.len(), m.positions.len());
        let mut worst: f64 = 0.0;
        for (v, &b) in d.iter().enumerate() {
            if (1..=3).contains(&ring[v]) {
                worst = worst.max(b.abs());
            }
        }
        eprintln!("cylinder wall: max |draft| = {worst:e} rad");
        assert!(worst <= 1e-9, "{worst}");
        // Caps: ±90°.
        let caps: Vec<f64> = (0..d.len())
            .filter(|&v| ring[v] == usize::MAX)
            .map(|v| d[v])
            .collect();
        assert!((caps[0].abs() - PI / 2.0).abs() < 1e-12);
    }
}

/// Done-when 1b: a 5° tapered frustum gives 5° ± 0.01° away from its edges (positive for the
/// pull the walls face, negative for the opposite pull), for every vertex of the interior
/// rings, also under a rigid placement.
#[test]
fn draft_on_a_5_degree_frustum_is_5_degrees() {
    let taper = 5f64.to_radians();
    let profile: Vec<(f64, f64)> = (0..=4)
        .map(|k| {
            let z = 5.0 * f64::from(k);
            (10.0 - z * taper.tan(), z)
        })
        .collect();
    for n in [24, 256] {
        let (m, ring) = revolved(&profile, n);
        for (t, local) in [(Transform::IDENTITY, 1.0), (rigid(), 1.0), (rigid(), -1.0)] {
            let pull = world_dir(&t, Vec3::Z * local);
            let d = draft_angle(&m, &t, pull);
            let mut worst: f64 = 0.0;
            for (v, &b) in d.iter().enumerate() {
                if (1..=3).contains(&ring[v]) {
                    worst = worst.max((deg(b) - 5.0 * local).abs());
                }
            }
            eprintln!("frustum n = {n}: max |draft − 5°| = {worst:e}°");
            assert!(worst <= 0.01, "n = {n}: {worst}°");
        }
    }
}

/// Classes and given normals: `draft_from_normals` with the exact normals of the frustum, and
/// the ±θ classes of the RND-08 rule.
#[test]
fn draft_classes_and_given_normals() {
    let taper = 5f64.to_radians();
    let n: Vec<Vec3> = (0..8)
        .map(|j| {
            let phi = TAU * f64::from(j) / 8.0;
            Vec3::new(
                phi.cos() * taper.cos(),
                phi.sin() * taper.cos(),
                taper.sin(),
            )
        })
        .collect();
    let d = draft_from_normals(&n, &Transform::IDENTITY, Dir3::Z);
    for b in &d {
        assert!((b - taper).abs() < 1e-12);
    }
    let theta = 1f64.to_radians();
    assert_eq!(draft_class(taper, theta), Some(DraftClass::Positive));
    assert_eq!(draft_class(-taper, theta), Some(DraftClass::Negative));
    assert_eq!(
        draft_class(0.5 * theta, theta),
        Some(DraftClass::Insufficient)
    );
    assert_eq!(
        draft_class(-0.5 * theta, theta),
        Some(DraftClass::Insufficient)
    );
    assert_eq!(draft_class(f64::NAN, theta), None);
    let s = DraftStats::of(&[taper, -taper, 0.0, f64::NAN, 0.2], theta);
    assert_eq!(
        (s.positive, s.negative, s.insufficient, s.undefined),
        (2, 1, 1, 1)
    );
    assert_eq!(s.total(), 5);
    // A zero normal is NaN, a scaled placement keeps the sign (normals use M⁻ᵀ).
    let squash = Transform::from_scale(Vec3::new(1.0, 1.0, 0.25));
    let d = draft_from_normals(&[Vec3::ZERO, n[0]], &squash, Dir3::Z);
    assert!(d[0].is_nan());
    assert!(d[1] > taper);
}

// ---- accessibility ----------------------------------------------------------------------------

/// A watertight voxel solid: `cells` (x, y, z) solid when `solid` says so, cell size `h`, every
/// boundary face split into `s × s` quads on a shared lattice (2 triangles each). Outward.
fn voxels(n: [i32; 3], h: f64, s: i32, solid: impl Fn(i32, i32, i32) -> bool) -> IndexedMesh {
    let inside = |c: [i32; 3]| (0..3).all(|k| c[k] >= 0 && c[k] < n[k]) && solid(c[0], c[1], c[2]);
    let mut ids: HashMap<[i32; 3], u32> = HashMap::new();
    let mut pos = Vec::new();
    let mut vid = |p: [i32; 3], pos: &mut Vec<Point3>| -> u32 {
        *ids.entry(p).or_insert_with(|| {
            pos.push(Point3::new(
                f64::from(p[0]) * h / f64::from(s),
                f64::from(p[1]) * h / f64::from(s),
                f64::from(p[2]) * h / f64::from(s),
            ));
            (pos.len() - 1) as u32
        })
    };
    let mut tris = Vec::new();
    for x in 0..n[0] {
        for y in 0..n[1] {
            for z in 0..n[2] {
                let c = [x, y, z];
                if !inside(c) {
                    continue;
                }
                for k in 0..3 {
                    for side in [1, -1] {
                        let mut o = c;
                        o[k] += side;
                        if inside(o) {
                            continue;
                        }
                        let (u, w) = ((k + 1) % 3, (k + 2) % 3);
                        let plane = (c[k] + i32::from(side > 0)) * s;
                        for a in 0..s {
                            for b in 0..s {
                                let corner = |du: i32, dw: i32| {
                                    let mut p = [0; 3];
                                    p[k] = plane;
                                    p[u] = c[u] * s + a + du;
                                    p[w] = c[w] * s + b + dw;
                                    p
                                };
                                let q = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)]
                                    .map(|p| vid(p, &mut pos));
                                if side > 0 {
                                    tris.push([q[0], q[1], q[2]]);
                                    tris.push([q[0], q[2], q[3]]);
                                } else {
                                    tris.push([q[0], q[2], q[1]]);
                                    tris.push([q[0], q[3], q[2]]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// 50 × 30 × 40 mm block with a blind pocket from the top (x 10–30, y 10–20, floor z = 10) and
/// an undercut slot off the pocket (x 30–40, y 10–20, z 20–30) under the top material.
fn pocket_block() -> IndexedMesh {
    voxels([5, 3, 4], 10.0, 4, |x, y, z| {
        let pocket = (1..=2).contains(&x) && y == 1 && z >= 1;
        let slot = x == 3 && y == 1 && z == 2;
        !(pocket || slot)
    })
}

/// Möller–Trumbore in f64, `t > 0`.
fn ray_tri(r: &Ray3, p: [Point3; 3]) -> Option<f64> {
    let d = r.dir.get();
    let (e1, e2) = (p[1] - p[0], p[2] - p[0]);
    let q = d.cross(e2);
    let det = e1.dot(q);
    if det.abs() < 1e-300 {
        return None;
    }
    let s = r.origin - p[0];
    let u = s.dot(q) / det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qq = s.cross(e1);
    let v = d.dot(qq) / det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(qq) / det;
    (t > 0.0).then_some(t)
}

/// The brute-force ground truth: the same rays against every triangle.
fn brute_access(m: &IndexedMesh, to_world: &Transform, from: Dir3) -> Vec<f64> {
    let normals = vertex_normals(m, &ctx()).unwrap();
    (0..m.positions.len())
        .map(
            |v| match accessibility_ray(m, normals[v], v, to_world, from) {
                None => 0.0,
                Some(r) => {
                    let hit = m
                        .tris
                        .iter()
                        .any(|t| ray_tri(&r, t.map(|i| m.positions[i as usize])).is_some());
                    if hit { 0.0 } else { 1.0 }
                }
            },
        )
        .collect()
}

/// Vertices strictly inside the axis-aligned rectangle `lo..hi` (one coordinate fixed).
fn inside_rect(m: &IndexedMesh, lo: Point3, hi: Point3) -> Vec<usize> {
    let e = 1e-9;
    (0..m.positions.len())
        .filter(|&v| {
            let p = m.positions[v];
            (0..3).all(|k| {
                if (hi[k] - lo[k]).abs() < e {
                    (p[k] - lo[k]).abs() < e
                } else {
                    p[k] > lo[k] + e && p[k] < hi[k] - e
                }
            })
        })
        .collect()
}

/// Done-when 2: accessibility from +Z of a box with a blind pocket and an undercut slot: the
/// pocket floor is accessible, the undercut slot's faces are not, and every vertex matches the
/// brute-force ray cast exactly; the same under a rigid placement.
#[test]
fn accessibility_of_a_pocket_and_an_undercut_matches_ray_cast_ground_truth() {
    let m = pocket_block();
    let s =
        MeshSpatial::build(std::sync::Arc::new(m.clone()), &BvhOpts::default(), &ctx()).unwrap();
    for t in [Transform::IDENTITY, rigid()] {
        let from = world_dir(&t, Vec3::Z);
        let a = accessibility(&s, &t, from, &ctx()).unwrap();
        let truth = brute_access(&m, &t, from);
        let differ = a.iter().zip(&truth).filter(|(x, y)| x != y).count();
        let accessible = a.iter().filter(|&&x| x == 1.0).count();
        eprintln!(
            "pocket block: {} vertices, {accessible} accessible, {differ} differ from the brute force",
            a.len()
        );
        assert_eq!(differ, 0);
        assert!(a.iter().all(|&x| x == 0.0 || x == 1.0));
        let all = |pts: Vec<usize>, want: f64, what: &str| {
            assert!(!pts.is_empty(), "{what}: no vertex");
            for v in pts {
                assert_eq!(a[v], want, "{what}: vertex {v} at {:?}", m.positions[v]);
            }
        };
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        all(
            inside_rect(&m, p(10.0, 10.0, 10.0), p(30.0, 20.0, 10.0)),
            1.0,
            "pocket floor",
        );
        all(
            inside_rect(&m, p(0.0, 0.0, 40.0), p(50.0, 30.0, 40.0)),
            1.0,
            "top face",
        );
        all(
            inside_rect(&m, p(30.0, 10.0, 20.0), p(40.0, 20.0, 20.0)),
            0.0,
            "slot floor",
        );
        all(
            inside_rect(&m, p(30.0, 10.0, 30.0), p(40.0, 20.0, 30.0)),
            0.0,
            "slot ceiling",
        );
        all(
            inside_rect(&m, p(40.0, 10.0, 20.0), p(40.0, 20.0, 30.0)),
            0.0,
            "slot back wall",
        );
        all(
            inside_rect(&m, p(30.0, 10.0, 20.0), p(40.0, 10.0, 30.0)),
            0.0,
            "slot side wall",
        );
        all(
            inside_rect(&m, p(0.0, 0.0, 0.0), p(50.0, 30.0, 0.0)),
            0.0,
            "bottom",
        );
    }
    // From −X the slot's back wall is hidden by the block's own −X side; from +X... the
    // ground truth still agrees in every direction.
    for d in [
        Vec3::X,
        Vec3::NEG_X,
        Vec3::new(1.0, 0.3, 1.0),
        Vec3::new(-0.2, 0.1, 1.0),
    ] {
        let from = Dir3::new(d, &amg_core::Tolerance::DEFAULT).unwrap();
        let a = accessibility(&s, &Transform::IDENTITY, from, &ctx()).unwrap();
        let truth = brute_access(&m, &Transform::IDENTITY, from);
        assert_eq!(a, truth, "direction {d:?}");
    }
    // Given normals of the wrong length are rejected; cancellation is reported.
    assert!(
        accessibility_with_normals(&s, Some(&[Vec3::Z]), &Transform::IDENTITY, Dir3::Z, &ctx())
            .is_err()
    );
    let token = CancelToken::new();
    token.cancel();
    assert!(
        accessibility(
            &s,
            &Transform::IDENTITY,
            Dir3::Z,
            &JobCtx::with_token(token)
        )
        .is_err()
    );
}

// ---- curvature --------------------------------------------------------------------------------

fn icosphere(r: f64, level: u32) -> IndexedMesh {
    let s = shapes::icosphere(Point3::ZERO, r, level);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

/// Done-when 3a: on an icosphere r = 10 (level 6) the mean curvature is 0.1 ± 2 % and the
/// Gaussian curvature 0.01 ± 3 % at every vertex; the principal curvatures are both ≈ 0.1.
#[test]
fn curvature_on_an_icosphere_r10_level6() {
    let m = icosphere(10.0, 6);
    assert_eq!(m.positions.len(), 40_962);
    let c = curvatures(&m, &ctx()).unwrap();
    let rel = |v: f64, want: f64| (v - want).abs() / want;
    let worst_h = c.mean.iter().map(|&h| rel(h, 0.1)).fold(0.0, f64::max);
    let worst_k = c.gaussian.iter().map(|&k| rel(k, 0.01)).fold(0.0, f64::max);
    let avg_h = c.mean.iter().sum::<f64>() / c.len() as f64;
    let avg_k = c.gaussian.iter().sum::<f64>() / c.len() as f64;
    eprintln!(
        "icosphere r = 10, level 6: mean H {avg_h:.6} (worst {:.3} %), mean K {avg_k:.7} (worst {:.3} %)",
        100.0 * worst_h,
        100.0 * worst_k
    );
    assert!(worst_h <= 0.02, "H off by {} %", 100.0 * worst_h);
    assert!(worst_k <= 0.03, "K off by {} %", 100.0 * worst_k);
    for kind in [CurvatureKind::Min, CurvatureKind::Max] {
        let v = mesh_curvature(&m, kind, &ctx()).unwrap();
        let worst = v.iter().map(|&x| rel(x, 0.1)).fold(0.0, f64::max);
        eprintln!("  {kind:?}: worst {:.3} %", 100.0 * worst);
        assert!(worst <= 0.05, "{kind:?}");
    }
    // Inward normals flip the mean curvature, not the Gaussian one.
    let mut flipped = m.clone();
    for t in &mut flipped.tris {
        t.swap(1, 2);
    }
    let f = curvatures(&flipped, &ctx()).unwrap();
    assert!(f.mean.iter().all(|&h| h < 0.0));
    assert!(f.gaussian.iter().all(|&k| k > 0.0));
}

/// Done-when 3b: a plane has curvature 0 ± 1e-9 at interior vertices; boundary vertices are
/// NaN.
#[test]
fn curvature_of_a_plane_is_zero_and_boundaries_are_nan() {
    let n = 21u32;
    let mut pos = Vec::new();
    for j in 0..n {
        for i in 0..n {
            // A tilted, shifted plane with an irregular in-plane jitter.
            let (x, y) = (
                f64::from(i) + 0.2 * (f64::from(i * 7 + j * 3) * 0.37).sin(),
                f64::from(j) + 0.2 * (f64::from(i * 5 + j * 11) * 0.23).cos(),
            );
            pos.push(Point3::new(x, y, 0.3 * x - 0.2 * y + 5.0));
        }
    }
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = j * n + i;
            tris.push([a, a + 1, a + n + 1]);
            tris.push([a, a + n + 1, a + n]);
        }
    }
    let m = IndexedMesh::new(pos, tris).unwrap();
    let c = curvatures(&m, &ctx()).unwrap();
    let mut worst: f64 = 0.0;
    for j in 0..n {
        for i in 0..n {
            let v = (j * n + i) as usize;
            let boundary = i == 0 || j == 0 || i == n - 1 || j == n - 1;
            for kind in CurvatureKind::ALL {
                let x = c.value(kind, v);
                if boundary {
                    assert!(x.is_nan(), "boundary vertex {v} {kind:?}");
                } else {
                    worst = worst.max(x.abs());
                }
            }
        }
    }
    eprintln!("plane: max |curvature| = {worst:e}");
    assert!(worst <= 1e-9);
}

/// Solid tessellations: curvature from exact vertex normals on face patches without interior
/// vertices (a two-ring cylinder strip, a UV sphere band, a box with split corners).
#[test]
fn curvature_from_exact_normals_on_face_patches() {
    // Cylinder r = 5, one strip (only boundary vertices, like an OCCT face).
    let (r, n) = (5.0, 48u32);
    let mut pos = Vec::new();
    let mut nor = Vec::new();
    for z in [0.0, 12.0] {
        for j in 0..n {
            let phi = TAU * f64::from(j) / f64::from(n);
            pos.push(Point3::new(r * phi.cos(), r * phi.sin(), z));
            nor.push(Vec3::new(phi.cos(), phi.sin(), 0.0) * 3.0);
        }
    }
    let mut tris = Vec::new();
    for j in 0..n {
        let (a, b) = (j, (j + 1) % n);
        tris.push([a, b, b + n]);
        tris.push([a, b + n, a + n]);
    }
    let m = IndexedMesh::new(pos, tris).unwrap();
    let c = curvatures_from_normals(&m, &nor, &ctx()).unwrap();
    for v in 0..m.positions.len() {
        assert!((c.value(CurvatureKind::Mean, v) - 0.1).abs() < 1e-9, "{v}");
        assert!(c.value(CurvatureKind::Gaussian, v).abs() < 1e-9);
        assert!((c.value(CurvatureKind::Max, v) - 0.2).abs() < 1e-9);
        assert!(c.value(CurvatureKind::Min, v).abs() < 1e-7);
    }
    // Sphere band r = 8 between ±60° latitude, exact normals.
    let r = 8.0;
    let (nl, nu) = (12u32, 40u32);
    let mut pos = Vec::new();
    let mut nor = Vec::new();
    for i in 0..=nl {
        let lat = -PI / 3.0 + (2.0 * PI / 3.0) * f64::from(i) / f64::from(nl);
        for j in 0..nu {
            let lon = TAU * f64::from(j) / f64::from(nu);
            let d = Vec3::new(lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin());
            pos.push(Point3::ZERO + r * d);
            nor.push(d);
        }
    }
    let mut tris = Vec::new();
    for i in 0..nl {
        for j in 0..nu {
            let a = i * nu + j;
            let b = i * nu + (j + 1) % nu;
            tris.push([a, b, b + nu]);
            tris.push([a, b + nu, a + nu]);
        }
    }
    let m = IndexedMesh::new(pos, tris).unwrap();
    let c = curvatures_from_normals(&m, &nor, &ctx()).unwrap();
    for v in 0..m.positions.len() {
        assert!(
            (c.mean[v] - 1.0 / r).abs() < 1e-9 / r,
            "H at {v}: {}",
            c.mean[v]
        );
        assert!((c.gaussian[v] - 1.0 / (r * r)).abs() < 1e-9 / (r * r));
    }
    // A box whose faces are separate patches (split vertices) is flat everywhere.
    let cube = shapes::cube(Point3::ZERO, 10.0);
    let mut pos = Vec::new();
    let mut nor = Vec::new();
    let mut tris = Vec::new();
    for t in &cube.triangles {
        let p = t.map(|i| cube.positions[i as usize]);
        let nf = (p[1] - p[0]).cross(p[2] - p[0]).normalize();
        let base = pos.len() as u32;
        pos.extend(p);
        nor.extend([nf; 3]);
        tris.push([base, base + 1, base + 2]);
    }
    let m = IndexedMesh::new(pos, tris).unwrap();
    let c = curvatures_from_normals(&m, &nor, &ctx()).unwrap();
    assert!(c.mean.iter().chain(&c.gaussian).all(|&x| x == 0.0));
    assert!(curvatures_from_normals(&m, &nor[..3], &ctx()).is_err());
}

// ---- ranges, determinism, timing ----------------------------------------------------------------

#[test]
fn colour_ranges_skip_nan_and_outliers() {
    let mut v: Vec<f64> = (0..1000).map(f64::from).collect();
    v.push(f64::NAN);
    v.push(1e9);
    assert_eq!(finite_range(&v), Some((0.0, 1e9)));
    let (a, b) = quantile_range(&v, 0.01, 0.99).unwrap();
    assert!(
        (9.0..=11.0).contains(&a) && (988.0..=991.0).contains(&b),
        "{a} {b}"
    );
    assert_eq!(finite_range(&[f64::NAN]), None);
    assert_eq!(quantile_range(&[], 0.0, 1.0), None);
}

/// Every field is bit-identical with 1, 3 and 8 threads (more vertices than one chunk).
#[test]
fn fields_are_bit_identical_across_thread_counts() {
    let m = std::sync::Arc::new(geodesic_sphere(48, 20.0, None));
    assert!(m.positions.len() > 20_000);
    let t = rigid();
    let pull = world_dir(&t, Vec3::new(0.3, 0.1, 1.0).normalize());
    let run = || {
        let s = MeshSpatial::build(std::sync::Arc::clone(&m), &BvhOpts::default(), &ctx()).unwrap();
        let nor = vertex_normals(&m, &ctx()).unwrap();
        (
            draft_field(&m, &t, pull, &ctx()).unwrap(),
            accessibility(&s, &t, pull, &ctx()).unwrap(),
            curvatures(&m, &ctx()).unwrap(),
            curvatures_from_normals(&m, &nor, &ctx()).unwrap(),
        )
    };
    let bits = |r: &(Vec<f64>, Vec<f64>, _, _)| -> Vec<u64> {
        r.0.iter().chain(&r.1).map(|x| x.to_bits()).collect()
    };
    let reference = in_pool(1, run);
    for threads in [3, 8] {
        let r = in_pool(threads, run);
        assert_eq!(bits(&r), bits(&reference), "{threads} threads");
        assert_eq!(format!("{:?}", r.2), format!("{:?}", reference.2));
        assert_eq!(format!("{:?}", r.3), format!("{:?}", reference.3));
    }
}

/// Budgets (S05 §Performance targets): draft and curvature fields of 1 M vertices < 200 ms,
/// accessibility of 1 M vertices < 1 s (spatial index already built). Printed; asserted only
/// under `AMG_STRICT_TIMING=1` (release build on the reference machine). The criterion bench
/// `inspect_fields` gives the reference numbers.
#[test]
fn one_million_vertex_timings() {
    // 10·316² + 2 = 998 562 vertices.
    let m = std::sync::Arc::new(geodesic_sphere(316, 50.0, None));
    eprintln!("{} vertices, {} faces", m.positions.len(), m.tris.len());
    let s = MeshSpatial::build(std::sync::Arc::clone(&m), &BvhOpts::default(), &ctx()).unwrap();
    let time = |label: &str, f: &mut dyn FnMut()| {
        f();
        let t0 = Instant::now();
        f();
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        eprintln!("{label}: {ms:.1} ms");
        ms
    };
    let curv = time("curvature (mean + Gaussian)", &mut || {
        curvatures(&m, &ctx()).unwrap();
    });
    let draft = time("draft", &mut || {
        draft_field(&m, &Transform::IDENTITY, Dir3::Z, &ctx()).unwrap();
    });
    let acc = time("accessibility from +Z", &mut || {
        accessibility(&s, &Transform::IDENTITY, Dir3::Z, &ctx()).unwrap();
    });
    if strict_timing() {
        assert!(curv < 200.0 && draft < 200.0 && acc < 1000.0);
    }
}
