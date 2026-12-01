//! ASM-03: joint data in `amg-doc::joints`: joint values of all seven joint types, the note
//! §5.2 residual rows, the closed-form snap and the cache codec of joint outputs.
//!
//! Prints the measured worst errors (`--nocapture`) for the WP report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::f64::consts::{PI, TAU};

use amg_core::{Quat, Transform, Vec3};
use amg_doc::io::{OutputCodec, StubOutputCodec};
use amg_doc::joints::{
    AsmError, AsmItem, JointAxis, JointEval, JointKind, JointState, Limits, ValueSel,
    joint_transform, joint_values, residuals, snap_placement,
};
use amg_doc::{
    Command, ComponentId, ConstructionGeom, CreatedId, Document, FeatureOutput, OccurrenceId,
};
use amg_jobs::{JobSystem, JobSystemConfig};

/// splitmix64: a small deterministic generator (no extra dependency).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in `[lo, hi)`.
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        #[allow(clippy::cast_precision_loss, reason = "53 random bits")]
        let u = (self.next() >> 11) as f64 / (1u64 << 53) as f64;
        lo + (hi - lo) * u
    }
    fn frame(&mut self, reach: f64) -> Transform {
        let q = Quat::from_xyzw(
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
        )
        .normalize();
        let t = Vec3::new(
            self.range(-reach, reach),
            self.range(-reach, reach),
            self.range(-reach, reach),
        );
        Transform::from_rotation_translation(q, t)
    }
}

fn joint(kind: JointKind, motion: JointAxis, slide: Option<JointAxis>) -> JointEval {
    JointEval {
        kind,
        motion_axis: motion,
        slide_axis: slide,
        a_path: Vec::new(),
        a: Transform::IDENTITY,
        b_path: Vec::new(),
        b: Transform::IDENTITY,
        limits: Vec::new(),
    }
}

/// Every (kind, motion axis, slide axis) combination.
fn variants() -> Vec<JointEval> {
    let axes = [JointAxis::X, JointAxis::Y, JointAxis::Z];
    let mut out = Vec::new();
    for kind in JointKind::ALL {
        for m in axes {
            if kind == JointKind::PinSlot {
                for s in axes.into_iter().filter(|s| *s != m) {
                    out.push(joint(kind, m, Some(s)));
                }
            } else {
                out.push(joint(kind, m, None));
            }
        }
    }
    out
}

fn random_values(rng: &mut Rng, kind: JointKind) -> JointState {
    JointState {
        values: kind
            .values()
            .iter()
            .map(|&s| {
                let v = match s {
                    ValueSel::Pitch => rng.range(-1.5, 1.5),
                    s if s.is_angle() => rng.range(-3.1, 3.1),
                    _ => rng.range(-40.0, 40.0),
                };
                (s, v)
            })
            .collect(),
    }
}

/// `B` for `A` and the joint values: `B·Q = A·Q·J`.
fn b_for(j: &JointEval, a: &Transform, values: &JointState) -> Transform {
    let q = j.motion_axis.turn();
    *a * q * joint_transform(j, values) * q.inverse()
}

fn max_abs(v: &[f64]) -> f64 {
    v.iter().fold(0.0, |m, x| m.max(x.abs()))
}

#[test]
fn kinds_have_the_fusion_dof_table() {
    let dof: Vec<u32> = JointKind::ALL.iter().map(|k| k.dof()).collect();
    assert_eq!(dof, [0, 1, 1, 2, 2, 3, 3]);
    for k in JointKind::ALL {
        assert_eq!(k.values().len(), k.dof() as usize);
        let rows = residuals(
            &joint(
                k,
                JointAxis::Z,
                (k == JointKind::PinSlot).then_some(JointAxis::X),
            ),
            &Transform::IDENTITY,
            &Transform::IDENTITY,
            1.0,
        );
        assert_eq!(rows.len(), 6 - k.dof() as usize, "{k:?}");
    }
}

/// Done-when 2: for all 7 joint types (every motion axis, every pin-slot slide axis),
/// `joint_values` recovers the values of a constructed relative pose within 1e-12 and the
/// note §5.2 rows are zero on it.
#[test]
fn joint_values_round_trip_and_the_rows_vanish_for_every_type() {
    let mut rng = Rng(0x5eed_a503);
    let mut worst_value = 0.0f64;
    let mut worst_row = 0.0f64;
    let mut cases = 0;
    for j in variants() {
        for _ in 0..200 {
            let values = random_values(&mut rng, j.kind);
            let a = rng.frame(50.0);
            let b = b_for(&j, &a, &values);
            let got = joint_values(&j, &a, &b, None);
            assert_eq!(got.values.len(), values.values.len());
            for ((s0, v0), (s1, v1)) in values.values.iter().zip(&got.values) {
                assert_eq!(s0, s1);
                let err = (v0 - v1).abs();
                worst_value = worst_value.max(err);
                assert!(err < 1e-12, "{j:?} {s0:?}: {v0} vs {v1}");
            }
            let rows = residuals(&j, &a, &b, 100.0);
            assert_eq!(rows.len(), 6 - j.kind.dof() as usize);
            worst_row = worst_row.max(max_abs(&rows));
            assert!(max_abs(&rows) < 1e-12, "{j:?}: {rows:?}");
            cases += 1;
        }
    }
    println!(
        "ASM-03 DW2: {cases} poses, worst value error {worst_value:e}, worst row {worst_row:e}"
    );
}

/// Each constrained direction shows in the rows: a small motion the joint does not allow gives
/// a non-zero row, one it allows keeps them at zero.
#[test]
fn rows_see_forbidden_motion_and_ignore_free_motion() {
    let mut rng = Rng(7);
    for j in variants() {
        let values = random_values(&mut rng, j.kind);
        let a = rng.frame(20.0);
        let q = j.motion_axis.turn();
        let b = b_for(&j, &a, &values);
        // In B' axes: a tilt about x' (never free except for the ball), a shift along z'.
        let tilt = b * q * Transform::from_rotation_x(1e-3) * q.inverse();
        let rows = residuals(&j, &a, &tilt, 1.0);
        if j.kind == JointKind::Ball {
            assert!(max_abs(&rows) < 1e-12, "{j:?}");
        } else {
            assert!(max_abs(&rows) > 1e-4, "{j:?}: {rows:?}");
        }
        // A shift along A's z: free for slider and cylindrical joints only.
        let lift = Transform::from_translation((a * q).matrix3.z_axis * 1e-3) * b;
        let rows = residuals(&j, &a, &lift, 1.0);
        let free = matches!(j.kind, JointKind::Slider | JointKind::Cylindrical);
        assert_eq!(max_abs(&rows) < 1e-12, free, "{j:?}: {rows:?}");
    }
}

#[test]
fn angles_unwrap_to_the_seed_and_wrap_without_one() {
    let j = joint(JointKind::Cylindrical, JointAxis::Z, None);
    let a = Transform::from_translation(Vec3::new(1.0, 2.0, 3.0));
    let state = |r: f64, d: f64| JointState {
        values: vec![(ValueSel::Rotation, r), (ValueSel::Slide, d)],
    };
    // 2.5 turns + 0.3 rad from a seed near 5π.
    let b = b_for(&j, &a, &state(0.3 + 5.0 * PI, 4.0));
    let got = joint_values(&j, &a, &b, Some(&state(5.0 * PI, 0.0)));
    assert!(
        (got.values[0].1 - (0.3 + 5.0 * PI)).abs() < 1e-12,
        "{got:?}"
    );
    assert!((got.values[1].1 - 4.0).abs() < 1e-12);
    // Without a seed: (−π, π].
    let got = joint_values(&j, &a, &b, None);
    assert!((got.values[0].1 - (0.3 - PI)).abs() < 1e-12, "{got:?}");
    // −720°..720°: a seed two turns back picks that turn.
    let b = b_for(&j, &a, &state(-0.2, 0.0));
    let got = joint_values(&j, &a, &b, Some(&state(-2.0 * TAU, 0.0)));
    assert!(
        (got.values[0].1 - (-0.2 - 2.0 * TAU)).abs() < 1e-12,
        "{got:?}"
    );
}

fn jobs() -> JobSystem {
    JobSystem::new(JobSystemConfig::default()).unwrap()
}

fn new_component(
    doc: &mut Document,
    parent: ComponentId,
    t: Transform,
) -> (ComponentId, OccurrenceId) {
    let out = doc
        .apply(Command::NewComponent {
            parent,
            name: "C".to_owned(),
            transform: t,
        })
        .unwrap();
    let mut c = None;
    let mut o = None;
    for id in &out.created {
        match id {
            CreatedId::Component(x) => c = Some(*x),
            CreatedId::Occurrence(x) => o = Some(*x),
            _ => {}
        }
    }
    (c.unwrap(), o.unwrap())
}

/// Done-when 3 (the math): the snap of a tree joint whose "from" side sits one level down
/// satisfies the joint at the requested values, everything else staying put.
#[test]
fn snap_placement_satisfies_the_joint_at_the_requested_values() {
    let js = jobs();
    let mut rng = Rng(42);
    let mut doc = Document::new("snap");
    let root = doc.design().root();
    let (_, oa) = new_component(&mut doc, root, rng.frame(30.0));
    let (cb, ob) = new_component(&mut doc, root, rng.frame(30.0));
    let (_, oc) = new_component(&mut doc, cb, rng.frame(30.0));
    doc.recompute_blocking(&js).unwrap();
    let mut worst = 0.0f64;
    for (n, mut j) in variants().into_iter().enumerate() {
        j.a_path = vec![oa];
        j.a = rng.frame(10.0);
        j.b_path = vec![ob, oc];
        j.b = rng.frame(10.0);
        let values = random_values(&mut rng, j.kind);
        let p = doc.evaluated().placements().clone();
        let local = snap_placement(&j, &p, &values).unwrap();
        doc.apply(Command::SetOccurrenceTransforms {
            moves: vec![(ob, local)],
        })
        .unwrap();
        doc.recompute_blocking(&js).unwrap();
        let eval = doc.evaluated();
        let aw = eval.world_transform(&[oa]).unwrap() * j.a;
        let bw = eval.world_transform(&[ob, oc]).unwrap() * j.b;
        let rows = residuals(&j, &aw, &bw, 100.0);
        worst = worst.max(max_abs(&rows));
        assert!(max_abs(&rows) < 1e-9, "case {n} {j:?}: {rows:?}");
        let got = joint_values(&j, &aw, &bw, Some(&values));
        for ((_, v0), (_, v1)) in values.values.iter().zip(&got.values) {
            assert!((v0 - v1).abs() < 1e-9, "case {n}: {values:?} vs {got:?}");
        }
        // The "to" side did not move.
        assert_eq!(eval.placements().local(oa), p.local(oa));
    }
    println!("ASM-03 snap (amg-doc): worst row after the snap {worst:e} mm");
}

#[test]
fn snap_placement_refuses_joints_it_cannot_place() {
    let js = jobs();
    let mut doc = Document::new("bad");
    let root = doc.design().root();
    let (ca, oa) = new_component(&mut doc, root, Transform::IDENTITY);
    let (_, ob) = new_component(&mut doc, root, Transform::IDENTITY);
    let (_, inner) = new_component(&mut doc, ca, Transform::IDENTITY);
    doc.recompute_blocking(&js).unwrap();
    let p = doc.evaluated().placements().clone();
    let zero = JointState::default();
    let mut j = joint(JointKind::Revolute, JointAxis::Z, None);
    // The "from" side is the context itself.
    j.a_path = vec![oa];
    assert_eq!(snap_placement(&j, &p, &zero), Err(AsmError::BadPath));
    // Both sides start in the same occurrence.
    j.b_path = vec![oa, inner];
    assert_eq!(snap_placement(&j, &p, &zero), Err(AsmError::BadPath));
    // The paths start in different components.
    j.a_path = vec![inner];
    j.b_path = vec![ob];
    assert_eq!(snap_placement(&j, &p, &zero), Err(AsmError::BadPath));
    // An occurrence that does not exist.
    j.a_path = vec![];
    j.b_path = vec![OccurrenceId(999)];
    assert_eq!(snap_placement(&j, &p, &zero), Err(AsmError::BadPath));
    // The context itself as the "to" side is fine.
    j.b_path = vec![ob];
    assert!(snap_placement(&j, &p, &zero).is_ok());
}

/// Joint origins persist in the geometry cache; assembly items are left out so the joint
/// recomputes on open (cheap), and older entries still decode.
#[test]
fn cache_codec_keeps_frames_and_skips_assembly_items() {
    let frame = Transform::from_rotation_translation(
        Quat::from_axis_angle(Vec3::new(1.0, 2.0, 3.0).normalize(), 0.7),
        Vec3::new(4.0, 5.0, 6.0),
    );
    let out = FeatureOutput {
        construction: Some(ConstructionGeom::Frame(frame)),
        ..FeatureOutput::default()
    };
    let bytes = StubOutputCodec.encode(&out).unwrap();
    let back = StubOutputCodec.decode(&bytes).unwrap();
    assert_eq!(back.construction, Some(ConstructionGeom::Frame(frame)));
    assert!(back.assembly.is_none());

    let joint_out = FeatureOutput {
        assembly: Some(AsmItem::Joint(JointEval {
            limits: vec![(ValueSel::Rotation, Limits::default())],
            ..joint(JointKind::Revolute, JointAxis::Z, None)
        })),
        ..FeatureOutput::default()
    };
    assert!(StubOutputCodec.encode(&joint_out).is_err());

    // An entry written before ASM-03 (no Frame variant in use) still decodes.
    let old =
        br#"{"bodies":[],"sketch":false,"construction":{"Point":[1.0,2.0,3.0]},"warnings":[]}"#;
    let back = StubOutputCodec.decode(old).unwrap();
    assert_eq!(
        back.construction,
        Some(ConstructionGeom::Point(Vec3::new(1.0, 2.0, 3.0)))
    );
}
