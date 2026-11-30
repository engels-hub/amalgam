//! MESH-15: soft transform (radial / geodesic falloff). Manifold and self-intersection checks
//! for displacements up to falloff radius / 2, weight profiles, the drag-preview proxy.

#![allow(
    clippy::expect_used,
    clippy::indexing_slicing,
    clippy::float_cmp,
    clippy::needless_range_loop
)]

#[path = "common/mod.rs"]
mod common;

use std::sync::Arc;

use amg_core::{Point3, Transform, Vec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere, geodesic_sphere};
use amg_mesh::{
    AnalyzeOpts, BvhOpts, FaceId, Falloff, IndexedMesh, MeshError, MeshSpatial, SelfIntersectOpts,
    SoftPreview, analyze, self_intersections, soft_pivot, soft_transform, soft_weights,
};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

/// A closed `w × w × h` plate (outward), `n × n` cells on top and bottom, `n` per side edge.
fn plate(w: f64, h: f64, n: u32) -> IndexedMesh {
    let side = n + 1;
    let mut p = Vec::new();
    for z in [0.0, h] {
        for j in 0..side {
            for i in 0..side {
                p.push(Point3::new(
                    w * f64::from(i) / f64::from(n),
                    w * f64::from(j) / f64::from(n),
                    z,
                ));
            }
        }
    }
    let id = |layer: u32, i: u32, j: u32| layer * side * side + j * side + i;
    let mut t = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (a, b, c, d) = (
                id(1, i, j),
                id(1, i + 1, j),
                id(1, i + 1, j + 1),
                id(1, i, j + 1),
            );
            t.push([a, b, c]);
            t.push([a, c, d]);
            let (a, b, c, d) = (
                id(0, i, j),
                id(0, i + 1, j),
                id(0, i + 1, j + 1),
                id(0, i, j + 1),
            );
            t.push([a, c, b]);
            t.push([a, d, c]);
        }
    }
    let mut ring = Vec::new();
    ring.extend((0..n).map(|i| (i, 0)));
    ring.extend((0..n).map(|j| (n, j)));
    ring.extend((0..n).map(|i| (n - i, n)));
    ring.extend((0..n).map(|j| (0, n - j)));
    for k in 0..ring.len() {
        let (i0, j0) = ring[k];
        let (i1, j1) = ring[(k + 1) % ring.len()];
        let (b0, b1, t0, t1) = (id(0, i0, j0), id(0, i1, j1), id(1, i0, j0), id(1, i1, j1));
        t.push([b0, b1, t1]);
        t.push([b0, t1, t0]);
    }
    IndexedMesh::new(p, t).expect("plate")
}

/// Faces whose centroid is within `r` of `c` and whose normal is within 30° of `n`.
fn patch(m: &IndexedMesh, c: Point3, r: f64, n: Vec3) -> Vec<FaceId> {
    (0..m.face_count() as u32)
        .map(FaceId)
        .filter(|&f| {
            let [a, b, d] = m.triangle(f);
            ((a + b + d) / 3.0).distance(c) < r && m.face_normal(f).dot(n) > 0.85
        })
        .collect()
}

fn si_pairs(m: &IndexedMesh) -> usize {
    let s = MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx()).expect("bvh");
    self_intersections(&s, &SelfIntersectOpts::default(), &ctx())
        .expect("si")
        .len()
}

/// Same connectivity, closed and manifold as before, no self-intersection.
fn assert_clean(before: &IndexedMesh, after: &IndexedMesh, what: &str) {
    assert_eq!(before.tris, after.tris, "{what}: connectivity changed");
    let r = analyze(after, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(r.is_manifold, "{what}: not manifold");
    assert!(r.is_closed, "{what}: not closed");
    assert!(r.is_oriented, "{what}: orientation");
    assert!(r.degenerate_faces.is_empty(), "{what}: degenerate faces");
    assert_eq!(si_pairs(after), 0, "{what}: self-intersections");
}

fn directions(normal: Vec3) -> Vec<Vec3> {
    let t = normal.any_orthonormal_vector();
    let b = normal.cross(t);
    let mut v = vec![normal, -normal, t, -t, b, -b];
    v.extend([
        (normal + t).normalize(),
        (normal - b).normalize(),
        (-normal + t + b).normalize(),
    ]);
    v
}

fn falloffs(r: f64) -> [Falloff; 3] {
    [
        Falloff::Linear { radius: r },
        Falloff::Smooth { radius: r },
        Falloff::Geodesic { radius: r },
    ]
}

/// Sweeps translations of `|D| ∈ {r/4, r/2}` in 9 directions and rotations of 20° about the
/// pivot, for every falloff; returns the number of cases.
fn sweep(m: &IndexedMesh, faces: &[FaceId], normal: Vec3, r: f64, what: &str) -> usize {
    assert_eq!(si_pairs(m), 0, "{what}: fixture intersects itself");
    let pivot = soft_pivot(m, faces).expect("pivot");
    let mut cases = 0;
    for fo in falloffs(r) {
        let mut moves: Vec<(String, Transform)> = Vec::new();
        for (k, d) in directions(normal).into_iter().enumerate() {
            for frac in [0.25, 0.5] {
                moves.push((
                    format!("dir {k} x {frac}r"),
                    Transform::from_translation(d * (r * frac)),
                ));
            }
        }
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let rot = Transform::from_translation(pivot)
                * Transform::from_axis_angle(axis, 20f64.to_radians())
                * Transform::from_translation(-pivot);
            moves.push((format!("rot 20° about {axis}"), rot));
        }
        for (name, t) in moves {
            let out = soft_transform(m, faces, &t, fo, &ctx()).expect("soft transform");
            assert_clean(m, &out, &format!("{what}, {fo:?}, {name}"));
            cases += 1;
        }
    }
    cases
}

#[test]
fn moving_a_patch_of_a_plate_up_to_half_the_radius_stays_manifold_and_si_free() {
    // 60 x 60 x 12 mm plate, 1.5 mm cells; a 10 mm top patch, radius 16 mm (thicker than r/2
    // so the top never reaches the bottom, as for real parts).
    let m = plate(60.0, 12.0, 40);
    let faces = patch(&m, Point3::new(30.0, 30.0, 12.0), 10.0, Vec3::Z);
    assert!(faces.len() > 50);
    let n = sweep(&m, &faces, Vec3::Z, 16.0, "plate");
    assert_eq!(n, 3 * (9 * 2 + 3));
}

#[test]
fn moving_a_cap_of_a_sphere_up_to_half_the_radius_stays_manifold_and_si_free() {
    let m = geodesic_sphere(24, 20.0, None);
    let c = Point3::new(0.0, 0.0, 20.0);
    let faces = patch(&m, c, 5.0, Vec3::Z);
    assert!(faces.len() > 20);
    sweep(&m, &faces, Vec3::Z, 10.0, "sphere cap");
}

#[test]
fn moving_a_patch_of_a_scan_like_torus_stays_manifold_and_si_free() {
    // Displaced-relief sphere (the S07 benchmark input at 100 k faces) and a smooth torus.
    let scan = benchmark_sphere(BenchSize::K100, 7);
    let c = Point3::new(10.0, 0.0, 0.0);
    let faces = patch(&scan, c, 1.5, Vec3::X);
    assert!(faces.len() > 100);
    sweep(&scan, &faces, Vec3::X, 4.0, "scan sphere");
    let torus = common::torus(96, 48, 30.0, 10.0);
    let faces = patch(&torus, Point3::new(40.0, 0.0, 0.0), 4.0, Vec3::X);
    assert!(faces.len() > 10);
    sweep(&torus, &faces, Vec3::X, 8.0, "torus");
}

#[test]
fn selected_corners_move_rigidly_and_vertices_beyond_the_radius_stay_bit_identical() {
    let m = plate(60.0, 12.0, 40);
    let faces = patch(&m, Point3::new(30.0, 30.0, 12.0), 10.0, Vec3::Z);
    let t = Transform::from_translation(Vec3::new(1.0, -2.0, 3.0));
    let r = 8.0;
    for fo in falloffs(r).into_iter().chain([Falloff::None]) {
        let out = soft_transform(&m, &faces, &t, fo, &ctx()).expect("soft");
        let mut sel = vec![false; m.vertex_count()];
        for f in &faces {
            for v in m.tris[f.0 as usize] {
                sel[v as usize] = true;
            }
        }
        let sel_pts: Vec<Point3> = (0..sel.len())
            .filter(|&v| sel[v])
            .map(|v| m.positions[v])
            .collect();
        for v in 0..m.vertex_count() {
            let (p, q) = (m.positions[v], out.positions[v]);
            if sel[v] {
                assert!((q - t.transform_point3(p)).length() < 1e-12, "{fo:?} {v}");
                continue;
            }
            let d = sel_pts
                .iter()
                .map(|s| s.distance(p))
                .fold(f64::INFINITY, f64::min);
            if d >= r || fo == Falloff::None {
                assert_eq!(p, q, "{fo:?}: vertex {v} at {d} mm moved");
            } else {
                // Moved by w x (1, -2, 3) with 0 <= w < 1.
                let w = (q - p).dot(Vec3::new(1.0, -2.0, 3.0)) / 14.0;
                assert!((0.0..1.0).contains(&w), "{fo:?}: weight {w}");
            }
        }
    }
}

#[test]
fn weight_profiles() {
    let lin = Falloff::Linear { radius: 10.0 };
    let smo = Falloff::Smooth { radius: 10.0 };
    assert_eq!(lin.weight(0.0), 1.0);
    assert_eq!(lin.weight(5.0), 0.5);
    assert_eq!(lin.weight(10.0), 0.0);
    assert_eq!(smo.weight(5.0), 0.5);
    assert!((smo.weight(2.5) - (1.0 - 0.0625 * 2.5)).abs() < 1e-12);
    assert_eq!(smo.weight(12.0), 0.0);
    assert_eq!(Falloff::None.weight(0.1), 0.0);
    // Monotone and within the slope bound used in the fold argument (|w'| <= 1.5 / r).
    let mut prev = 1.0;
    for i in 1..=1000 {
        let d = f64::from(i) * 0.01;
        let w = smo.weight(d);
        assert!(w <= prev);
        assert!((prev - w) / 0.01 <= 1.5 / 10.0 + 1e-9);
        prev = w;
    }
}

#[test]
fn geodesic_falloff_leaves_the_other_side_of_a_thin_wall_alone() {
    // 2 mm plate: the bottom is 2 mm from the top in space but far along the surface.
    let m = plate(60.0, 2.0, 40);
    let faces = patch(&m, Point3::new(30.0, 30.0, 2.0), 6.0, Vec3::Z);
    let t = Transform::from_translation(Vec3::Z * 3.0);
    let radial = soft_weights(&m, &faces, Falloff::Smooth { radius: 8.0 }, &ctx()).expect("w");
    let geo = soft_weights(&m, &faces, Falloff::Geodesic { radius: 8.0 }, &ctx()).expect("w");
    let bottom_moves = |w: &amg_mesh::SoftWeights| {
        w.vertices()
            .iter()
            .filter(|&&v| m.positions[v as usize].z == 0.0)
            .count()
    };
    assert!(bottom_moves(&radial) > 0, "radial reaches through the wall");
    assert_eq!(bottom_moves(&geo), 0, "geodesic stays on the top");
    let out = soft_transform(&m, &faces, &t, Falloff::Geodesic { radius: 8.0 }, &ctx()).expect("s");
    assert_clean(&m, &out, "thin plate geodesic");
    // Geodesic distance >= straight distance, so geodesic weights never exceed radial ones
    // on the same profile.
    for (&v, &w) in geo.vertices().iter().zip(geo.weights()) {
        assert!(w <= radial.weight_of(v) + 1e-12);
    }
}

#[test]
fn weights_are_deterministic_and_independent_of_the_thread_count() {
    let m = benchmark_sphere(BenchSize::K100, 3);
    let faces = patch(&m, Point3::new(0.0, 0.0, 10.0), 2.0, Vec3::Z);
    for fo in falloffs(3.0) {
        let a = soft_weights(&m, &faces, fo, &ctx()).expect("w");
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(1)
            .build()
            .expect("pool");
        let b = pool.install(|| soft_weights(&m, &faces, fo, &ctx()).expect("w"));
        assert_eq!(a, b, "{fo:?}");
    }
}

#[test]
fn invalid_input_is_rejected_and_cancellation_is_honoured() {
    let m = plate(10.0, 2.0, 4);
    let t = Transform::IDENTITY;
    let bad = |r| {
        matches!(
            soft_transform(&m, &[FaceId(0)], &t, Falloff::Smooth { radius: r }, &ctx()),
            Err(MeshError::InvalidOption { .. })
        )
    };
    assert!(bad(0.0) && bad(-1.0) && bad(f64::NAN) && bad(f64::INFINITY));
    assert!(matches!(
        soft_transform(&m, &[FaceId(10_000)], &t, Falloff::None, &ctx()),
        Err(MeshError::InvalidOption { name: "faces", .. })
    ));
    let mirror = Transform::from_scale(Vec3::new(-1.0, 1.0, 1.0));
    assert!(matches!(
        soft_transform(&m, &[FaceId(0)], &mirror, Falloff::None, &ctx()),
        Err(MeshError::InvalidOption {
            name: "transform",
            ..
        })
    ));
    // Empty selection: nothing moves.
    let out = soft_transform(
        &m,
        &[],
        &Transform::from_translation(Vec3::X),
        Falloff::Smooth { radius: 5.0 },
        &ctx(),
    )
    .expect("empty");
    assert_eq!(out, m);
    let token = CancelToken::new();
    token.cancel();
    let big = benchmark_sphere(BenchSize::K100, 1);
    let faces: Vec<FaceId> = (0..100).map(FaceId).collect();
    assert!(matches!(
        soft_weights(
            &big,
            &faces,
            Falloff::Geodesic { radius: 5.0 },
            &JobCtx::with_token(token)
        ),
        Err(MeshError::Cancelled)
    ));
}

#[test]
fn vertex_normals_are_recomputed_when_present() {
    let mut m = geodesic_sphere(8, 10.0, None);
    m.attrs.vertex_normals = Some(m.vertex_normals(amg_mesh::NormalWeighting::Angle));
    let faces = patch(&m, Point3::new(0.0, 0.0, 10.0), 3.0, Vec3::Z);
    let t = Transform::from_translation(Vec3::Z * 2.0);
    let out = soft_transform(&m, &faces, &t, Falloff::Smooth { radius: 6.0 }, &ctx()).expect("s");
    assert_eq!(
        out.attrs.vertex_normals,
        Some(out.vertex_normals(amg_mesh::NormalWeighting::Angle))
    );
}

#[test]
fn preview_update_equals_the_soft_transform_on_the_region() {
    let m = geodesic_sphere(40, 20.0, None);
    let faces = patch(&m, Point3::new(0.0, 0.0, 20.0), 4.0, Vec3::Z);
    let fo = Falloff::Smooth { radius: 8.0 };
    let t = Transform::from_translation(Vec3::new(0.5, 0.0, 3.0))
        * Transform::from_axis_angle(Vec3::X, 0.1);
    let p = SoftPreview::build(&m, &faces, fo, 1_000_000, &ctx()).expect("preview");
    assert!(!p.decimated);
    assert!(p.mesh.face_count() < m.face_count());
    assert_eq!(p.region_faces, p.mesh.face_count());
    let full = soft_transform(&m, &faces, &t, fo, &ctx()).expect("soft");
    let mut out = Vec::new();
    p.update(&t, &mut out);
    // Every region vertex is a vertex of the input: match by rest position.
    let index: std::collections::HashMap<[u64; 3], usize> = m
        .positions
        .iter()
        .enumerate()
        .map(|(i, q)| ([q.x.to_bits(), q.y.to_bits(), q.z.to_bits()], i))
        .collect();
    for (v, rest) in p.mesh.positions.iter().enumerate() {
        let i = index[&[rest.x.to_bits(), rest.y.to_bits(), rest.z.to_bits()]];
        assert!((out[v] - full.positions[i]).length() < 1e-12);
    }
    // The outline is the region's rim: closed loops (every vertex has even degree).
    let mut deg = vec![0u32; p.mesh.vertex_count()];
    for e in &p.outline {
        deg[e[0] as usize] += 1;
        deg[e[1] as usize] += 1;
    }
    assert!(!p.outline.is_empty());
    assert!(deg.iter().all(|d| d % 2 == 0));
}

#[test]
fn preview_of_a_large_region_is_decimated_to_the_budget() {
    let m = benchmark_sphere(BenchSize::K100, 5);
    let faces = patch(&m, Point3::new(0.0, 0.0, 10.0), 3.0, Vec3::Z);
    let fo = Falloff::Smooth { radius: 12.0 };
    let p = SoftPreview::build(&m, &faces, fo, 20_000, &ctx()).expect("preview");
    assert!(p.decimated);
    assert!(p.region_faces > 50_000, "{}", p.region_faces);
    assert!(p.mesh.face_count() <= 20_000, "{}", p.mesh.face_count());
    assert!(p.moving_count() > 0);
    // Weights transfer: the top moves fully, the bottom (z < -9) not at all for |D| along z.
    let t = Transform::from_translation(Vec3::Z * 2.0);
    let mut out = Vec::new();
    p.update(&t, &mut out);
    for (rest, q) in p.mesh.positions.iter().zip(&out) {
        let dz = q.z - rest.z;
        assert!((-1e-12..=2.0 + 1e-12).contains(&dz));
        if rest.z > 9.9 {
            assert!(dz > 1.9, "{rest:?} moved {dz}");
        }
    }
}

#[test]
fn the_checks_catch_folds_beyond_the_bound() {
    // Control: a tangential move of 2 x radius folds the linear ramp (Jacobian 1 - 2 < 0), and
    // the same checks report it, so the sweeps above are not vacuous.
    let m = plate(60.0, 12.0, 40);
    let faces = patch(&m, Point3::new(30.0, 30.0, 12.0), 10.0, Vec3::Z);
    let t = Transform::from_translation(Vec3::X * 16.0);
    let out = soft_transform(&m, &faces, &t, Falloff::Linear { radius: 8.0 }, &ctx()).expect("s");
    assert!(si_pairs(&out) > 0);
}

fn soup(m: &IndexedMesh) -> amg_testkit::TriSoup<'_> {
    amg_testkit::TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

#[test]
fn golden_soft_moves() {
    let m = plate(60.0, 12.0, 40);
    let faces = patch(&m, Point3::new(30.0, 30.0, 12.0), 10.0, Vec3::Z);
    let t = Transform::from_translation(Vec3::new(2.0, 0.0, 6.0));
    let out = soft_transform(&m, &faces, &t, Falloff::Smooth { radius: 16.0 }, &ctx()).expect("s");
    amg_testkit::assert_golden!("mesh", "soft_plate_smooth", soup(&out));
    let s = geodesic_sphere(24, 20.0, None);
    let faces = patch(&s, Point3::new(0.0, 0.0, 20.0), 5.0, Vec3::Z);
    let pivot = soft_pivot(&s, &faces).expect("pivot");
    let t = Transform::from_translation(pivot + Vec3::Z * 3.0)
        * Transform::from_axis_angle(Vec3::X, 0.3)
        * Transform::from_translation(-pivot);
    let out =
        soft_transform(&s, &faces, &t, Falloff::Geodesic { radius: 10.0 }, &ctx()).expect("s");
    amg_testkit::assert_golden!("mesh", "soft_sphere_geodesic", soup(&out));
}
