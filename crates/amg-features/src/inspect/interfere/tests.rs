//! Unit tests of the interference building blocks (geometric decisions that do not need the
//! Manifold or OCCT backends). The Done-when cases are in `tests/inspect_interference.rs`.

use std::sync::Arc;

use amg_core::{Aabb3, Point3, Tolerance, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, MeshBody};

use super::mesh::edge_crosses_face;
use super::*;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// Axis-aligned box mesh, outward counter-clockwise.
fn cuboid(min: Point3, max: Point3) -> MeshBody {
    let c = |i: usize| {
        p(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let positions = (0..8).map(c).collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    MeshBody::from_arc(Arc::new(IndexedMesh::new(positions, tris).unwrap()))
}

fn geometric() -> InterferenceOpts {
    InterferenceOpts {
        include_coincident: true,
        compute_volume: false,
        ..InterferenceOpts::default()
    }
}

fn run2(a: MeshBody, ta: Transform, b: MeshBody, tb: Transform) -> Vec<InterferencePair> {
    let bodies = [InterferenceBody::Mesh(a, ta), InterferenceBody::Mesh(b, tb)];
    interference(&bodies, &geometric(), &JobCtx::detached()).unwrap()
}

#[test]
fn the_cube_is_closed_and_outward() {
    let c = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    assert!((c.mesh().signed_volume() - 1000.0).abs() < 1e-9);
}

#[test]
fn crossing_needs_both_ends_off_the_plane_and_an_inner_point() {
    let s = [p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(0.0, 10.0, 0.0)];
    let through = [p(2.0, 2.0, -1.0), p(2.0, 2.0, 1.0), p(3.0, 2.0, 1.0)];
    assert!(edge_crosses_face(&through, &s, 1e-6));
    // An edge ending on the plane only touches it.
    let resting = [p(2.0, 2.0, 0.0), p(2.0, 2.0, 1.0), p(3.0, 2.0, 1.0)];
    assert!(!edge_crosses_face(&resting, &s, 1e-6));
    // Through the plane but outside the triangle, or exactly on its edge.
    let outside = [p(8.0, 8.0, -1.0), p(8.0, 8.0, 1.0), p(9.0, 8.0, 1.0)];
    assert!(!edge_crosses_face(&outside, &s, 1e-6));
    let on_edge = [p(5.0, 0.0, -1.0), p(5.0, 0.0, 1.0), p(6.0, 0.0, 1.0)];
    assert!(!edge_crosses_face(&on_edge, &s, 1e-6));
    // Coplanar triangles never cross.
    let coplanar = [p(1.0, 1.0, 0.0), p(4.0, 1.0, 0.0), p(1.0, 4.0, 0.0)];
    assert!(!edge_crosses_face(&coplanar, &s, 1e-6));
}

#[test]
fn broad_phase_matches_all_pairs() {
    let mut boxes = Vec::new();
    let mut seed = 17_u64;
    let mut next = || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        #[allow(clippy::cast_precision_loss)]
        let u = (seed >> 11) as f64 / (1u64 << 53) as f64;
        u
    };
    for _ in 0..200 {
        let c = p(next() * 100.0, next() * 100.0, next() * 100.0);
        let h = Vec3::new(next(), next(), next()) * 8.0;
        boxes.push(Aabb3::new(c - h, c + h));
    }
    boxes.push(Aabb3::EMPTY);
    let t = Tolerance::DEFAULT;
    let mut want = Vec::new();
    for i in 0..boxes.len() {
        for j in i + 1..boxes.len() {
            if boxes[i].intersects(&boxes[j], &t) {
                want.push((i, j));
            }
        }
    }
    assert!(!want.is_empty());
    assert_eq!(broad_phase(&boxes, t.linear), want);
}

#[test]
fn disjoint_cubes_are_omitted() {
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let b = cuboid(p(10.5, 0.0, 0.0), p(20.5, 10.0, 10.0));
    assert!(run2(a, Transform::IDENTITY, b, Transform::IDENTITY).is_empty());
}

#[test]
fn face_touching_cubes_touch_without_a_volume() {
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let b = cuboid(p(10.0, 0.0, 0.0), p(20.0, 10.0, 10.0));
    let r = run2(
        a.clone(),
        Transform::IDENTITY,
        b.clone(),
        Transform::IDENTITY,
    );
    assert_eq!(r.len(), 1);
    assert_eq!(r[0].contact, Contact::Touching);
    assert!(r[0].at.is_some());
    // Edge and corner contacts too, and the same when both are moved together.
    let edge = cuboid(p(10.0, 10.0, 0.0), p(20.0, 20.0, 10.0));
    let corner = cuboid(p(10.0, 10.0, 10.0), p(20.0, 20.0, 20.0));
    let rot = Transform::from_rotation_translation(
        amg_core::Quat::from_axis_angle(Vec3::new(1.0, 2.0, 3.0).normalize(), 0.7),
        Vec3::new(3.0, -4.0, 5.0),
    );
    for other in [b, edge, corner] {
        let r = run2(a.clone(), rot, other, rot);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].contact, Contact::Touching, "{r:?}");
    }
    // Without include-coincident they are omitted.
    let bodies = [
        InterferenceBody::Mesh(a.clone(), Transform::IDENTITY),
        InterferenceBody::Mesh(
            cuboid(p(10.0, 0.0, 0.0), p(20.0, 10.0, 10.0)),
            Transform::IDENTITY,
        ),
    ];
    let opts = InterferenceOpts {
        compute_volume: false,
        ..InterferenceOpts::default()
    };
    assert!(
        interference(&bodies, &opts, &JobCtx::detached())
            .unwrap()
            .is_empty()
    );
}

#[test]
fn overlaps_are_found_without_a_volume() {
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    // Aligned 2 mm overlap: no edge crosses a face inside; the inner-point test finds it.
    let aligned = cuboid(p(8.0, 0.0, 0.0), p(18.0, 10.0, 10.0));
    // A generic overlap (edges cross faces).
    let generic = cuboid(p(8.0, 3.0, -2.0), p(18.0, 7.0, 4.0));
    // The same cube twice.
    let same = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    for other in [aligned, generic, same] {
        let r = run2(a.clone(), Transform::IDENTITY, other, Transform::IDENTITY);
        assert_eq!(r.len(), 1);
        assert!(
            matches!(
                r[0].contact,
                Contact::Interfering {
                    volume: None,
                    exactness: Exactness::Exact
                }
            ),
            "{r:?}"
        );
        assert_eq!(r[0].no_volume.as_deref(), Some("volume not requested"));
    }
}

#[test]
fn a_nested_cube_interferes_with_its_volume() {
    let outer = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let inner = cuboid(p(2.0, 3.0, 4.0), p(5.0, 6.0, 7.0));
    let bodies = [
        InterferenceBody::Mesh(inner.clone(), Transform::IDENTITY),
        InterferenceBody::Mesh(outer.clone(), Transform::IDENTITY),
    ];
    let r = interference(&bodies, &InterferenceOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(r.len(), 1);
    assert_eq!((r[0].a, r[0].b), (0, 1));
    assert!((r[0].contact.volume().unwrap() - 27.0).abs() < 1e-12);
    assert!(r[0].region.is_some());
    // A mirrored placement of the inner one keeps the positive volume.
    let mirror = Transform::from_mat3_translation(
        amg_core::Mat3::from_diagonal(Vec3::new(-1.0, 1.0, 1.0)),
        Vec3::new(10.0, 0.0, 0.0),
    );
    let bodies = [
        InterferenceBody::Mesh(inner, mirror),
        InterferenceBody::Mesh(outer, Transform::IDENTITY),
    ];
    let r = interference(&bodies, &InterferenceOpts::default(), &JobCtx::detached()).unwrap();
    assert!((r[0].contact.volume().unwrap() - 27.0).abs() < 1e-12);
}

#[test]
fn an_open_mesh_crossing_a_cube_interferes_without_volume() {
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let sheet = IndexedMesh::new(
        vec![
            p(-5.0, -5.0, 5.0),
            p(15.0, -5.0, 5.0),
            p(15.0, 15.0, 5.0),
            p(-5.0, 15.0, 5.0),
        ],
        vec![[0, 1, 2], [0, 2, 3]],
    )
    .unwrap();
    let bodies = [
        InterferenceBody::Mesh(a, Transform::IDENTITY),
        InterferenceBody::Mesh(MeshBody::from_arc(Arc::new(sheet)), Transform::IDENTITY),
    ];
    let r = interference(&bodies, &InterferenceOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(r.len(), 1);
    assert!(r[0].contact.is_interfering());
    assert_eq!(r[0].contact.volume(), None);
    assert!(r[0].no_volume.as_deref().unwrap().contains("closed"));
}

#[test]
fn a_solid_without_the_kernel_fails_only_its_pairs() {
    if amg_brep::OCCT_BACKEND {
        return;
    }
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let b = cuboid(p(5.0, 0.0, 0.0), p(15.0, 10.0, 10.0));
    let bodies = [
        InterferenceBody::Mesh(a, Transform::IDENTITY),
        InterferenceBody::Mesh(b, Transform::IDENTITY),
    ];
    let r = interference_report(&bodies, &geometric(), &JobCtx::detached()).unwrap();
    assert_eq!(r.pairs.len(), 1);
    assert!(r.failed.is_empty());
    assert_eq!((r.candidates, r.total_pairs), (1, 1));
}

#[test]
fn cancellation_is_reported() {
    let a = cuboid(Point3::ZERO, p(10.0, 10.0, 10.0));
    let b = cuboid(p(5.0, 0.0, 0.0), p(15.0, 10.0, 10.0));
    let bodies = [
        InterferenceBody::Mesh(a, Transform::IDENTITY),
        InterferenceBody::Mesh(b, Transform::IDENTITY),
    ];
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let ctx = JobCtx::with_token(token);
    assert!(matches!(
        interference_report(&bodies, &geometric(), &ctx),
        Err(InspectError::Cancelled)
    ));
}
