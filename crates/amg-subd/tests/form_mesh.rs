//! FRM-16: `SubdMesh` caches, `to_mesh`, `to_mesh_tol` (chordal error against the exact
//! limit surface), cancellation and `serde_b64`.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "tests")]

mod common;

use std::sync::Arc;

use amg_core::Point3;
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{AnalyzeOpts, FaceGroupId, IndexedMesh, analyze};
use amg_subd::{SubdCage, SubdMesh, eval};
use common::{Lcg, c1, c2};

/// Largest distance from `samples` random points on the triangles of `m` (area-uniform within
/// a triangle, triangles picked uniformly) to the limit surface ([`eval::PatchTable::closest_point`]).
fn max_distance_to_limit(sm: &SubdMesh, m: &IndexedMesh, samples: usize, seed: u64) -> f64 {
    let pt = sm.patches();
    let mut rng = Lcg(seed);
    let mut worst = 0.0f64;
    for _ in 0..samples {
        let t = ((rng.next() * m.tris.len() as f64) as usize).min(m.tris.len() - 1);
        let [a, b, c] = m.tris[t].map(|i| m.positions[i as usize]);
        let (mut r1, mut r2) = (rng.next(), rng.next());
        if r1 + r2 > 1.0 {
            r1 = 1.0 - r1;
            r2 = 1.0 - r2;
        }
        let p: Point3 = a + (b - a) * r1 + (c - a) * r2;
        let cp = pt
            .closest_point(p, 1.0)
            .expect("a mesh point is near the surface");
        worst = worst.max(cp.distance);
    }
    worst
}

fn assert_clean(m: &IndexedMesh) {
    let r = analyze(m, &AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert!(r.is_watertight(), "closed, manifold, oriented: {r:?}");
    assert!(!r.is_inverted, "outward");
    assert_eq!(r.shells.len(), 1);
    assert!(r.degenerate_faces.is_empty(), "degenerate faces");
    assert!(r.duplicate_faces.is_empty(), "duplicate faces");
    assert_eq!(r.unreferenced_vertices, 0);
    assert_eq!(r.unwelded_boundary_edges, 0);
}

#[test]
fn caches_are_built_once_and_shared_by_clones() {
    let m = SubdMesh::new(Arc::new(c1()));
    let s = Arc::clone(m.stencils(2));
    assert!(Arc::ptr_eq(&s, m.stencils(2)));
    assert_eq!(s.level(), 2);
    assert_eq!(m.stencils(9).level(), eval::MAX_LEVEL, "clamped");
    let p = Arc::clone(m.patches());
    let copy = m.clone();
    assert!(Arc::ptr_eq(&p, copy.patches()), "clone shares built tables");
    assert!(Arc::ptr_eq(&s, copy.stencils(2)));
    assert!(Arc::ptr_eq(m.cage(), copy.cage()));
    assert_eq!(m.content_hash(), m.cage().content_hash());
    // Stencil output equals refine (the cache is the same function of the cage).
    let mut lm = eval::refine(m.cage(), 2);
    let want = lm.positions.clone();
    s.apply(m.cage(), &mut lm);
    for (a, b) in lm.positions.iter().zip(&want) {
        assert!(a.distance(*b) <= 1e-12 * 60.0);
    }
    let dbg = format!("{m:?}");
    assert!(dbg.contains("stencil_levels: [2, 6]"), "{dbg}");
}

#[test]
fn to_mesh_is_closed_with_one_group_per_root_face() {
    let cage = c1();
    let m = SubdMesh::new(Arc::new(cage.clone()));
    for level in 0..=3u8 {
        let mesh = m.to_mesh(level);
        assert_eq!(mesh.face_count(), 216 * 2 * 4usize.pow(u32::from(level)));
        assert_clean(&mesh);
        let lm = eval::refine(&cage, level);
        assert_eq!(mesh.positions, lm.positions, "limit positions");
        // Groups numbered by FaceId; every root face's group holds its 2·4^level triangles.
        for f in cage.faces() {
            let n = mesh.groups.faces_of(FaceGroupId(f.0)).count();
            assert_eq!(n, 2 * 4usize.pow(u32::from(level)), "{f:?}");
        }
        assert_eq!(
            mesh.attrs.vertex_normals.as_ref().map(Vec::len),
            Some(mesh.vertex_count())
        );
    }
    // Deterministic: same bytes twice.
    assert_eq!(m.to_mesh(2).content_hash(), m.to_mesh(2).content_hash());
}

#[test]
fn to_mesh_of_a_cage_with_ngons_and_an_open_boundary() {
    // A pentagon fan around a centre (open disc with triangles and a pentagon hole filled).
    let mut pos = vec![Point3::new(0.0, 0.0, 0.0)];
    for i in 0..5 {
        let a = std::f64::consts::TAU * f64::from(i) / 5.0;
        pos.push(Point3::new(10.0 * a.cos(), 10.0 * a.sin(), (i % 2) as f64));
    }
    let faces: Vec<Vec<u32>> = (0..5u32).map(|i| vec![0, 1 + i, 1 + (i + 1) % 5]).collect();
    let cage =
        SubdCage::from_polygons(&pos, &faces, Default::default(), &Default::default()).unwrap();
    let m = SubdMesh::new(Arc::new(cage));
    let mesh = m.to_mesh(0);
    // Level 0 of a cage with triangles is level 1: 3 quads per triangle.
    assert_eq!(mesh.face_count(), 5 * 3 * 2);
    let r = analyze(&mesh, &AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert!(r.is_manifold && r.is_oriented);
    assert_eq!(r.boundary_loops.len(), 1);
    let (tol_mesh, level) = m.to_mesh_tol_level(0.05, &JobCtx::detached()).unwrap();
    assert!(level >= 1);
    let d = max_distance_to_limit(&m, &tol_mesh, 2000, 7);
    assert!(d <= 0.05, "max distance {d:e}");
}

#[test]
fn chord_error_falls_with_each_level() {
    let m = SubdMesh::new(Arc::new(c1()));
    let e: Vec<f64> = (1..=4).map(|l| m.chord_error(l)).collect();
    eprintln!("C1 chord error per level 1..=4: {e:?}");
    for w in e.windows(2) {
        let r = w[0] / w[1];
        // h² convergence gives 4 on smooth regions; the ends of C1's crease lines (where the
        // surface is less smooth) dominate at these levels and give about 3.
        assert!((2.5..5.0).contains(&r), "ratio {r} in {e:?}");
    }
}

/// The chosen level is the smallest one within the tolerance, and the mesh it gives is within
/// the tolerance of the limit surface on random samples (FRM-15 `closest_point`).
#[test]
fn to_mesh_tol_picks_the_smallest_level_within_tolerance() {
    for (name, cage, tol) in [("C1", c1(), 0.01), ("C1", c1(), 0.1), ("C2", c2(), 0.05)] {
        let m = SubdMesh::new(Arc::new(cage));
        let (mesh, level) = m.to_mesh_tol_level(tol, &JobCtx::detached()).unwrap();
        let est = m.chord_error(level);
        assert!(est <= tol, "{name}: level {level} estimate {est:e} > {tol}");
        if level > 0 {
            let below = m.chord_error(level - 1);
            assert!(
                below > tol,
                "{name}: level {} already fits ({below:e})",
                level - 1
            );
        }
        assert_eq!(mesh.content_hash(), m.to_mesh(level).content_hash());
        assert_clean(&mesh);
        let d = max_distance_to_limit(&m, &mesh, 10_000, 0xF16);
        eprintln!(
            "{name} tol {tol}: level {level}, {} triangles, estimate {est:.3e}, sampled max distance {d:.3e}",
            mesh.face_count()
        );
        assert!(d <= tol, "{name}: sampled distance {d:e} > {tol}");
    }
}

#[test]
fn to_mesh_tol_extremes() {
    let m = SubdMesh::new(Arc::new(c1()));
    let ctx = JobCtx::detached();
    // A huge tolerance takes level 0, a non-positive one level 6 (not run: only the level).
    let (_, l) = m.to_mesh_tol_level(1e9, &ctx).unwrap();
    assert_eq!(l, 0);
    let small = SubdMesh::new(Arc::new(
        SubdCage::from_polygons(
            &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ],
            &[vec![0, 1, 2, 3]],
            Default::default(),
            &Default::default(),
        )
        .unwrap(),
    ));
    let (mesh, l) = small.to_mesh_tol_level(f64::NAN, &ctx).unwrap();
    assert_eq!(l, eval::MAX_LEVEL);
    assert_eq!(mesh.face_count(), 2 * 4usize.pow(6));
}

#[test]
fn to_mesh_tol_is_cancellable() {
    let m = SubdMesh::new(Arc::new(c2()));
    let token = CancelToken::new();
    token.cancel();
    let ctx = JobCtx::with_token(token);
    assert!(m.to_mesh_tol(0.001, &ctx).is_err());
}

#[test]
fn serde_b64_round_trips_bit_exactly() {
    let cage = c2();
    let text = amg_subd::serde_b64::encode(&cage);
    let back = amg_subd::serde_b64::decode(&text).unwrap();
    assert_eq!(back, cage);
    assert_eq!(back.content_hash(), cage.content_hash());
    assert_eq!(amg_subd::serde_b64::encode(&back), text);
    let mut bytes = Vec::new();
    cage.write_binary(&mut bytes).unwrap();
    use base64::Engine as _;
    assert_eq!(
        base64::engine::general_purpose::STANDARD
            .decode(&text)
            .unwrap(),
        bytes
    );
    assert!(amg_subd::serde_b64::decode("not base64!").is_err());
    let damaged = {
        let mut b = bytes.clone();
        b[20] ^= 1;
        base64::engine::general_purpose::STANDARD.encode(b)
    };
    assert!(amg_subd::serde_b64::decode(&damaged).is_err());
}
