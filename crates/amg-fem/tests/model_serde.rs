//! FEM-13 Done-when 1: every constraint, load, target and contact variant round-trips serde
//! (proptest), bit-exact; plus the `Target::union` canonical form and `constraint_key`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

use amg_core::glam::DMat3;
use amg_core::{Point3, Vec3};
use amg_fem::model::{
    Axes, Constraint, ContactKind, ContactPair, Direction, Frame, Load, LoadCase, Target,
};
use amg_fem::{BodyIx, PatchId};
use proptest::prelude::*;

// ---- strategies ----------------------------------------------------------------------------

/// Any finite f64, including subnormals, both zeros and the extremes (JSON has no NaN/inf).
fn real() -> impl Strategy<Value = f64> {
    prop_oneof![
        proptest::num::f64::NORMAL | proptest::num::f64::SUBNORMAL | proptest::num::f64::ZERO,
        -1.0e4..1.0e4,
        Just(f64::MAX),
        Just(f64::MIN_POSITIVE),
        Just(-0.0),
    ]
}

fn vec3() -> impl Strategy<Value = Vec3> {
    (real(), real(), real()).prop_map(|(x, y, z)| Vec3::new(x, y, z))
}

fn body() -> impl Strategy<Value = BodyIx> {
    any::<u16>().prop_map(BodyIx)
}

fn patch() -> impl Strategy<Value = PatchId> {
    any::<u32>().prop_map(PatchId)
}

fn simple_target() -> impl Strategy<Value = Target> {
    prop_oneof![
        prop::collection::vec((body(), patch()), 0..5).prop_map(Target::Faces),
        (body(), patch(), patch()).prop_map(|(body, a, b)| Target::Edge { body, a, b }),
        (body(), vec3()).prop_map(|(body, at)| Target::Vertex { body, at }),
        prop::collection::vec(body(), 0..4).prop_map(Target::Bodies),
    ]
}

fn target() -> impl Strategy<Value = Target> {
    prop_oneof![
        3 => simple_target(),
        1 => prop::collection::vec(simple_target(), 2..4).prop_map(Target::Union),
    ]
}

fn frame() -> impl Strategy<Value = Frame> {
    prop_oneof![
        Just(Frame::Global),
        prop::array::uniform9(real()).prop_map(|m| Frame::Custom(DMat3::from_cols_array(&m))),
    ]
}

fn constraint() -> impl Strategy<Value = Constraint> {
    prop_oneof![
        (target(), any::<u8>(), frame()).prop_map(|(target, axes, frame)| Constraint::Fixed {
            target,
            axes: Axes(axes),
            frame,
        }),
        (target(), any::<bool>(), any::<bool>(), any::<bool>()).prop_map(
            |(target, radial, tangential, axial)| Constraint::Pin {
                target,
                radial,
                tangential,
                axial,
            }
        ),
        target().prop_map(|target| Constraint::Frictionless { target }),
        target().prop_map(|target| Constraint::Symmetry { target }),
        (
            target(),
            frame(),
            prop::array::uniform3(prop::option::of(real()))
        )
            .prop_map(|(target, frame, value)| Constraint::Prescribed {
                target,
                frame,
                value,
            }),
    ]
}

fn direction() -> impl Strategy<Value = Direction> {
    prop_oneof![Just(Direction::Normal), vec3().prop_map(Direction::Vector)]
}

fn load() -> impl Strategy<Value = Load> {
    prop_oneof![
        (target(), real(), direction()).prop_map(|(target, total, dir)| Load::Force {
            target,
            total,
            dir,
        }),
        (target(), real()).prop_map(|(target, p)| Load::Pressure { target, p }),
        (target(), real(), vec3()).prop_map(|(target, total, dir)| Load::Bearing {
            target,
            total,
            dir,
        }),
        (target(), vec3(), vec3(), vec3()).prop_map(|(target, point, force, moment)| {
            Load::RemoteForce {
                target,
                point,
                force,
                moment,
            }
        }),
        (target(), vec3()).prop_map(|(target, moment)| Load::Moment { target, moment }),
        vec3().prop_map(|accel| Load::Gravity { accel }),
        vec3().prop_map(|accel| Load::LinearAccel { accel }),
        (vec3(), vec3(), real(), real()).prop_map(|(origin, axis, omega, alpha)| {
            Load::Rotation {
                origin,
                axis,
                omega,
                alpha,
            }
        }),
        (prop::collection::vec(body(), 0..4), real())
            .prop_map(|(bodies, delta)| Load::Temperature { bodies, delta }),
    ]
}

fn contact_kind() -> impl Strategy<Value = ContactKind> {
    prop_oneof![
        Just(ContactKind::Bonded),
        Just(ContactKind::Separation),
        Just(ContactKind::Sliding),
        real().prop_map(|mu| ContactKind::Frictional { mu }),
    ]
}

fn load_case() -> impl Strategy<Value = LoadCase> {
    (
        "[ -~]{0,12}",
        prop::collection::vec(constraint(), 0..6),
        prop::collection::vec(load(), 0..10),
    )
        .prop_map(|(name, constraints, loads)| LoadCase {
            name,
            constraints,
            loads,
        })
}

/// JSON round trip that must give an equal value and re-encode to the same text (bit-exact
/// floats, including the sign of zero).
fn round_trip<T>(v: &T)
where
    T: serde::Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug,
{
    let json = serde_json::to_string(v).unwrap();
    let back: T = serde_json::from_str(&json).unwrap();
    assert_eq!(&back, v);
    assert_eq!(serde_json::to_string(&back).unwrap(), json);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn constraints_round_trip(c in constraint()) {
        round_trip(&c);
    }

    #[test]
    fn loads_round_trip(l in load()) {
        round_trip(&l);
    }

    #[test]
    fn targets_round_trip(t in target()) {
        round_trip(&t);
    }

    #[test]
    fn contacts_round_trip(a in target(), b in target(), kind in contact_kind()) {
        round_trip(&ContactPair { a, b, kind });
    }

    #[test]
    fn load_cases_round_trip(c in load_case()) {
        round_trip(&c);
    }

    /// The canonical form is idempotent and keeps exactly the parts' coverage.
    #[test]
    fn union_is_canonical(parts in prop::collection::vec(target(), 0..5)) {
        let u = Target::union(parts.clone());
        prop_assert_eq!(Target::union([u.clone()]), u.clone());
        let mut want_bodies: Vec<BodyIx> = parts.iter().flat_map(Target::bodies).collect();
        // Empty face/body lists touch no body; edges and vertices always do.
        want_bodies.sort_unstable();
        want_bodies.dedup();
        prop_assert_eq!(u.bodies(), want_bodies);
        let mut want_patches: Vec<(BodyIx, PatchId)> =
            parts.iter().flat_map(Target::patches).collect();
        want_patches.sort_unstable();
        want_patches.dedup();
        prop_assert_eq!(u.patches(), want_patches);
        if let Target::Union(m) = &u {
            prop_assert!(m.len() >= 2);
            prop_assert!(m.iter().all(|t| !matches!(t, Target::Union(_)) && !t.is_empty()));
        }
        prop_assert_eq!(u.is_empty(), parts.iter().all(Target::is_empty));
    }

    /// The key depends on the constraints only.
    #[test]
    fn constraint_key_ignores_name_and_loads(c in load_case(), loads in prop::collection::vec(load(), 0..4)) {
        let mut other = c.clone();
        other.name.push_str(" (copy)");
        other.loads = loads;
        prop_assert_eq!(c.constraint_key(), other.constraint_key());
    }
}

// ---- examples ------------------------------------------------------------------------------

fn faces(v: &[(u16, u32)]) -> Target {
    Target::Faces(v.iter().map(|&(b, p)| (BodyIx(b), PatchId(p))).collect())
}

#[test]
fn union_examples() {
    assert_eq!(Target::union([]), Target::unresolved());
    assert!(Target::union([]).is_empty());
    // Faces merge, sort and drop duplicates; one kind stays plain.
    assert_eq!(
        Target::union([faces(&[(0, 5), (0, 2)]), faces(&[(0, 2), (1, 0)])]),
        faces(&[(0, 2), (0, 5), (1, 0)])
    );
    // The same edge picked from either side is one edge; two edges make a union.
    let e = |a, b| Target::Edge {
        body: BodyIx(0),
        a: PatchId(a),
        b: PatchId(b),
    };
    assert_eq!(Target::union([e(3, 1), e(1, 3)]), e(1, 3));
    let two = Target::union([e(4, 2), e(1, 3)]);
    assert_eq!(two, Target::Union(vec![e(1, 3), e(2, 4)]));
    assert_eq!(two.members().len(), 2);
    assert_eq!(
        two.patches(),
        [1, 2, 3, 4].map(|p| (BodyIx(0), PatchId(p))).to_vec()
    );
    // Mixed kinds: faces first, then bodies, edges, vertices; empty parts vanish.
    let v = Target::Vertex {
        body: BodyIx(2),
        at: Point3::new(1.0, 2.0, 3.0),
    };
    let mixed = Target::union([
        v.clone(),
        Target::Bodies(vec![BodyIx(1)]),
        Target::unresolved(),
        e(1, 3),
        faces(&[(0, 9)]),
    ]);
    assert_eq!(
        mixed,
        Target::Union(vec![
            faces(&[(0, 9)]),
            Target::Bodies(vec![BodyIx(1)]),
            e(1, 3),
            v
        ])
    );
    assert_eq!(mixed.bodies(), vec![BodyIx(0), BodyIx(1), BodyIx(2)]);
    assert!(!mixed.is_empty());
    assert_eq!(faces(&[(0, 1)]).members(), &[faces(&[(0, 1)])]);
}

#[test]
fn constraint_key_tracks_constraints() {
    let fixed = |p| Constraint::Fixed {
        target: faces(&[(0, p)]),
        axes: Axes::ALL,
        frame: Frame::Global,
    };
    let case = |cs: Vec<Constraint>| LoadCase {
        name: "Case".into(),
        constraints: cs,
        loads: vec![Load::Gravity {
            accel: Vec3::new(0.0, 0.0, -Load::STANDARD_GRAVITY),
        }],
    };
    let k = case(vec![fixed(1)]).constraint_key();
    assert_eq!(k, case(vec![fixed(1)]).constraint_key());
    assert_ne!(k, case(vec![fixed(2)]).constraint_key());
    assert_ne!(k, case(vec![fixed(1), fixed(2)]).constraint_key());
    assert_ne!(k, case(Vec::new()).constraint_key());
    let pin = Constraint::Pin {
        target: faces(&[(0, 1)]),
        radial: true,
        tangential: false,
        axial: true,
    };
    assert_ne!(k, case(vec![pin]).constraint_key());
}
