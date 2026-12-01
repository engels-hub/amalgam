//! R-S04-9 (used by S04 SOL-27): `fill_patch` (planar and `BRepOffsetAPI_MakeFilling` patches)
//! and `reverse_faces`, with their histories and input checks.
#![cfg(feature = "occt")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use amg_brep::{
    BrepKernel, CheckOpts, Continuity, EdgeId, FaceId, InputSub, JobCtx, KernelConfig, KernelError,
    OcctKernel, Point3, Relation, Shape, SubKind, SubShape, Tolerance, Validate,
};

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Always,
        ..KernelConfig::default()
    })
}

/// A 40 × 30 plate with a 10 × 10 hole, on XY.
fn holed_plate(k: &OcctKernel) -> Shape {
    let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
    let outer = [p(0.0, 0.0), p(40.0, 0.0), p(40.0, 30.0), p(0.0, 30.0)];
    let hole = vec![p(15.0, 10.0), p(25.0, 10.0), p(25.0, 20.0), p(15.0, 20.0)];
    k.make_planar_polygon(&outer, &[hole], &Tolerance::default())
        .unwrap()
}

/// The hole's edges (those inside the outer rectangle).
fn hole_edges(s: &Shape) -> Vec<EdgeId> {
    s.edges()
        .filter(|&e| {
            let (c, t0, t1) = s.curve(e).unwrap();
            let m = c.point_at(0.5 * (t0 + t1)).unwrap();
            m.x > 10.0 && m.x < 30.0 && m.y > 5.0 && m.y < 25.0
        })
        .collect()
}

#[test]
fn a_planar_loop_gives_an_exact_planar_face_with_history() {
    let k = kernel();
    let plate = holed_plate(&k);
    let edges = hole_edges(&plate);
    assert_eq!(edges.len(), 4);
    let boundary: Vec<Shape> = edges
        .iter()
        .map(|e| {
            plate
                .sub_shape(SubShape {
                    kind: SubKind::Edge,
                    index: e.0,
                })
                .unwrap()
        })
        .collect();
    let r = k
        .fill_patch(&boundary, &[], Continuity::C0, &JobCtx::detached())
        .unwrap();
    assert!(k.check(&r.shape, &CheckOpts::default()).valid);
    assert_eq!(r.shape.count(SubKind::Face), 1);
    assert!(matches!(
        r.shape.surface(FaceId(0)),
        amg_brep::geom::Surface::Plane(_)
    ));
    let area = k.mass_props(&r.shape).unwrap().area;
    assert!((area - 100.0).abs() < 1e-9, "{area}");
    // Each boundary edge: Modified into a patch edge, Generated into the face.
    for o in 0..4u16 {
        let input = InputSub {
            operand: o,
            sub: SubShape {
                kind: SubKind::Edge,
                index: 0,
            },
        };
        let rels: Vec<&Relation> = r.history.of_input(input).collect();
        assert!(
            rels.iter().any(
                |r| matches!(r, Relation::Modified(v) if v.iter().all(|s| s.kind == SubKind::Edge))
            ),
            "operand {o}: {rels:?}"
        );
        assert!(
            rels.iter().any(
                |r| matches!(r, Relation::Generated(v) if v.iter().any(|s| s.kind == SubKind::Face))
            ),
            "operand {o}: {rels:?}"
        );
    }
}

#[test]
fn a_tangent_patch_uses_its_support_faces_and_an_open_loop_fails() {
    let k = kernel();
    // The plate's hole, G1 to the plate itself: a flat patch through the plate's plane.
    let plate = holed_plate(&k);
    let rim: Vec<Shape> = hole_edges(&plate)
        .iter()
        .map(|e| {
            plate
                .sub_shape(SubShape {
                    kind: SubKind::Edge,
                    index: e.0,
                })
                .unwrap()
        })
        .collect();
    let r = k
        .fill_patch(
            &rim,
            &[(plate.clone(), FaceId(0))],
            Continuity::G1,
            &JobCtx::detached(),
        )
        .unwrap();
    assert!(k.check(&r.shape, &CheckOpts::default()).valid);
    assert_eq!(r.shape.count(SubKind::Face), 1);
    let bb = r.shape.bbox();
    assert!(bb.min.z.abs() < 1e-6 && bb.max.z.abs() < 1e-6, "{bb:?}");
    let area = k.mass_props(&r.shape).unwrap().area;
    assert!((area - 100.0).abs() < 1e-3, "{area}");

    // An open loop: three sides of the plate's hole.
    let open = &rim[..3];
    let e = k
        .fill_patch(open, &[], Continuity::C0, &JobCtx::detached())
        .unwrap_err();
    assert!(
        matches!(
            e,
            KernelError::InvalidInput {
                what: "boundary",
                ..
            }
        ),
        "{e:?}"
    );
    let e = k
        .fill_patch(&[], &[], Continuity::C0, &JobCtx::detached())
        .unwrap_err();
    assert!(
        matches!(
            e,
            KernelError::InvalidInput {
                what: "boundary",
                ..
            }
        ),
        "{e:?}"
    );
    let e = k
        .fill_patch(
            &rim,
            &[(plate.clone(), FaceId(99))],
            Continuity::G1,
            &JobCtx::detached(),
        )
        .unwrap_err();
    assert!(
        matches!(
            e,
            KernelError::InvalidInput {
                what: "support",
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn reverse_faces_flips_sheets_and_refuses_solids() {
    let k = kernel();
    let plate = holed_plate(&k);
    let r = k.reverse_faces(&plate, &[FaceId(0)]).unwrap();
    assert_ne!(
        r.shape.face_reversed(FaceId(0)),
        plate.face_reversed(FaceId(0))
    );
    assert!(k.check(&r.shape, &CheckOpts::default()).valid);
    // Everything Modified 1:1 onto the same index; the input is untouched.
    for kind in [SubKind::Face, SubKind::Edge, SubKind::Vertex] {
        assert_eq!(r.shape.count(kind), plate.count(kind));
        for index in 0..plate.count(kind) {
            let sub = SubShape { kind, index };
            let rels: Vec<&Relation> = r.history.of_input(InputSub { operand: 0, sub }).collect();
            assert!(
                matches!(rels.as_slice(), [Relation::Modified(v)] if v.as_slice() == [sub]),
                "{sub:?}: {rels:?}"
            );
        }
    }
    let again = k.reverse_faces(&r.shape, &[FaceId(0)]).unwrap();
    assert_eq!(
        again.shape.face_reversed(FaceId(0)),
        plate.face_reversed(FaceId(0))
    );

    let b = k
        .make_box(&amg_brep::Plane::XY, amg_brep::Vec3::new(1.0, 2.0, 3.0))
        .unwrap()
        .shape;
    let e = k.reverse_faces(&b, &[FaceId(0)]).unwrap_err();
    assert!(
        matches!(e, KernelError::InvalidInput { what: "faces", .. }),
        "{e:?}"
    );
    let e = k.reverse_faces(&plate, &[]).unwrap_err();
    assert!(matches!(e, KernelError::InvalidInput { what: "faces", .. }));
    let e = k.reverse_faces(&plate, &[FaceId(3)]).unwrap_err();
    assert!(matches!(e, KernelError::InvalidInput { what: "faces", .. }));
}
