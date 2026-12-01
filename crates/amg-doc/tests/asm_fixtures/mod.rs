//! Mechanism fixtures for the ASM-04 joint-solver tests and benches (`test.joint` items, no
//! OCCT). Included with `#[path]` by `tests/joint_solver.rs` and `benches/joints.rs`.

#![allow(
    dead_code,
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "shared test fixtures"
)]

use amg_core::{Transform, Vec3};
use amg_doc::joints::{AsmItem, JointAxis, JointEval, JointKind, Limits, ValueSel};
use amg_doc::testing::TestJoint;
use amg_doc::{Command, ComponentId, CreatedId, Document, FeatureBox, FeatureId, OccurrenceId};
use amg_jobs::{JobSystem, JobSystemConfig};

pub fn jobs() -> JobSystem {
    JobSystem::new(JobSystemConfig::default()).unwrap()
}

/// A new component placed once in `parent` at `t`.
pub fn new_occ(
    doc: &mut Document,
    parent: ComponentId,
    t: Transform,
) -> (ComponentId, OccurrenceId) {
    let out = doc
        .apply(Command::NewComponent {
            parent,
            name: "Part".to_owned(),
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

/// Adds a `test.joint` node for `item` in `ctx`.
pub fn add_item(doc: &mut Document, ctx: ComponentId, item: &AsmItem) -> FeatureId {
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(TestJoint::new(item)),
            context: ctx,
            name: None,
        })
        .unwrap();
    match out.created.first() {
        Some(CreatedId::Feature(f)) => *f,
        other => panic!("{other:?}"),
    }
}

/// Replaces the item of a `test.joint` node.
pub fn edit_item(doc: &mut Document, f: FeatureId, item: &AsmItem) {
    doc.apply(Command::EditFeature {
        id: f,
        feature: FeatureBox::new(TestJoint::new(item)),
    })
    .unwrap();
}

pub fn joint(
    kind: JointKind,
    a_path: Vec<OccurrenceId>,
    a: Transform,
    b_path: Vec<OccurrenceId>,
    b: Transform,
) -> JointEval {
    JointEval {
        kind,
        motion_axis: JointAxis::Z,
        slide_axis: None,
        a_path,
        a,
        b_path,
        b,
        limits: Vec::new(),
    }
}

pub fn at(x: f64, y: f64, z: f64) -> Transform {
    Transform::from_translation(Vec3::new(x, y, z))
}

pub fn planar(x: f64, y: f64, angle: f64) -> Transform {
    Transform::from_translation(Vec3::new(x, y, 0.0)) * Transform::from_rotation_z(angle)
}

pub fn lock(j: &mut JointEval, sel: ValueSel, v: f64) {
    j.limits.retain(|(s, _)| *s != sel);
    j.limits.push((
        sel,
        Limits {
            min: Some(v),
            max: Some(v),
            rest: None,
        },
    ));
}

/// Rotation angle of a transform about z (planar poses).
pub fn angle_z(t: &Transform) -> f64 {
    t.matrix3.x_axis.y.atan2(t.matrix3.x_axis.x)
}

/// Difference of two angles, wrapped to (−π, π].
pub fn dangle(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI {
        d - std::f64::consts::TAU
    } else {
        d
    }
}

// ---- planar 4-bar (crank-rocker, Grashof) --------------------------------------------------

pub const CRANK: f64 = 20.0;
pub const COUPLER: f64 = 60.0;
pub const ROCKER: f64 = 50.0;
pub const GROUND: f64 = 70.0;

/// Closed-form 4-bar position: crank tip `a`, coupler/rocker pin `b`, coupler angle θ3 and
/// rocker angle θ4 for crank angle θ2 on branch `s` (±1).
pub fn four_bar_pose(theta2: f64, s: f64) -> (Vec3, Vec3, f64, f64) {
    let a = Vec3::new(CRANK * theta2.cos(), CRANK * theta2.sin(), 0.0);
    let o4 = Vec3::new(GROUND, 0.0, 0.0);
    let d = o4 - a;
    let e = d.length();
    let u = d / e;
    let along = (COUPLER * COUPLER - ROCKER * ROCKER + e * e) / (2.0 * e);
    let h = (COUPLER * COUPLER - along * along).sqrt();
    let perp = Vec3::new(-u.y, u.x, 0.0);
    let b = a + u * along + perp * (s * h);
    let t3 = (b.y - a.y).atan2(b.x - a.x);
    let t4 = b.y.atan2(b.x - GROUND);
    (a, b, t3, t4)
}

/// Local transforms of crank, coupler, rocker at θ2 on branch `s`.
pub fn four_bar_locals(theta2: f64, s: f64) -> [Transform; 3] {
    let (a, _, t3, t4) = four_bar_pose(theta2, s);
    [
        planar(0.0, 0.0, theta2),
        planar(a.x, a.y, t3),
        planar(GROUND, 0.0, t4),
    ]
}

pub struct FourBar {
    pub doc: Document,
    pub ctx: ComponentId,
    /// crank, coupler, rocker
    pub occ: [OccurrenceId; 3],
    /// ground–crank, crank–coupler, rocker–coupler, ground–rocker
    pub joints: [FeatureId; 4],
    pub items: [JointEval; 4],
}

/// The 4-bar in the root at θ2 on branch `s`, all joints revolute about z.
pub fn four_bar(theta2: f64, s: f64) -> FourBar {
    let mut doc = Document::new("four-bar");
    let root = doc.design().root();
    let l = four_bar_locals(theta2, s);
    let (_, crank) = new_occ(&mut doc, root, l[0]);
    let (_, coupler) = new_occ(&mut doc, root, l[1]);
    let (_, rocker) = new_occ(&mut doc, root, l[2]);
    let items = [
        joint(
            JointKind::Revolute,
            vec![],
            at(0.0, 0.0, 0.0),
            vec![crank],
            at(0.0, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![crank],
            at(CRANK, 0.0, 0.0),
            vec![coupler],
            at(0.0, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![rocker],
            at(ROCKER, 0.0, 0.0),
            vec![coupler],
            at(COUPLER, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![],
            at(GROUND, 0.0, 0.0),
            vec![rocker],
            at(0.0, 0.0, 0.0),
        ),
    ];
    let joints = [0, 1, 2, 3].map(|i| add_item(&mut doc, root, &AsmItem::Joint(items[i].clone())));
    FourBar {
        doc,
        ctx: root,
        occ: [crank, coupler, rocker],
        joints,
        items,
    }
}

// ---- generic planar chains for the budget benches --------------------------------------------

/// A joint of `kind` between nodes with context poses `pa`, `pb` (None: the context), whose
/// frames coincide at the point `p` (context space) with z up: it holds at the seed.
pub fn joint_at(
    kind: JointKind,
    motion_axis: JointAxis,
    a: (Vec<OccurrenceId>, Transform),
    b: (Vec<OccurrenceId>, Transform),
    p: Transform,
) -> JointEval {
    JointEval {
        kind,
        motion_axis,
        slide_axis: (kind == JointKind::PinSlot).then_some(JointAxis::X),
        a: a.1.inverse() * p,
        a_path: a.0,
        b: b.1.inverse() * p,
        b_path: b.0,
        limits: Vec::new(),
    }
}

/// 50 occurrences, 60 joints incl. one closed loop (note §9 row 1): a 4-bar with one part
/// rigidly attached (5 joints, 4 occurrences), 11 planar chains of 4 occurrences with 5 joints
/// each (revolute, slider, cylindrical, revolute, planar back to the ground) and 2 free parts.
pub fn assembly_50() -> (Document, Vec<OccurrenceId>, Vec<FeatureId>) {
    let mut doc = Document::new("asm-50");
    let root = doc.design().root();
    let mut occs = Vec::new();
    let mut feats = Vec::new();
    let l = four_bar_locals(0.4, 1.0);
    let (_, crank) = new_occ(&mut doc, root, l[0]);
    let (_, coupler) = new_occ(&mut doc, root, l[1]);
    let (_, rocker) = new_occ(&mut doc, root, l[2]);
    let (_, plate) = new_occ(&mut doc, root, l[2] * at(10.0, 5.0, 0.0));
    occs.extend([crank, coupler, rocker, plate]);
    let fb = [
        joint(
            JointKind::Revolute,
            vec![],
            at(0.0, 0.0, 0.0),
            vec![crank],
            at(0.0, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![crank],
            at(CRANK, 0.0, 0.0),
            vec![coupler],
            at(0.0, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![rocker],
            at(ROCKER, 0.0, 0.0),
            vec![coupler],
            at(COUPLER, 0.0, 0.0),
        ),
        joint(
            JointKind::Revolute,
            vec![],
            at(GROUND, 0.0, 0.0),
            vec![rocker],
            at(0.0, 0.0, 0.0),
        ),
        joint(
            JointKind::Rigid,
            vec![rocker],
            at(10.0, 5.0, 0.0),
            vec![plate],
            at(0.0, 0.0, 0.0),
        ),
    ];
    for j in fb {
        feats.push(add_item(&mut doc, root, &AsmItem::Joint(j)));
    }
    for m in 0..11 {
        #[allow(clippy::cast_precision_loss, reason = "small")]
        let base = 200.0 * (m + 1) as f64;
        let poses: Vec<Transform> = (0..4)
            .map(|i| {
                #[allow(clippy::cast_precision_loss, reason = "small")]
                let i = i as f64;
                planar(base + 30.0 * i, 10.0 * i, 0.3 * i)
            })
            .collect();
        let o: Vec<OccurrenceId> = poses
            .iter()
            .map(|p| new_occ(&mut doc, root, *p).1)
            .collect();
        occs.extend(&o);
        let g = (Vec::new(), Transform::IDENTITY);
        let n = |i: usize| (vec![o[i]], poses[i]);
        let js = [
            joint_at(
                JointKind::Revolute,
                JointAxis::Z,
                g.clone(),
                n(0),
                planar(base, 0.0, 0.0),
            ),
            joint_at(
                JointKind::Slider,
                JointAxis::X,
                n(0),
                n(1),
                planar(base + 15.0, 5.0, 0.1),
            ),
            joint_at(
                JointKind::Cylindrical,
                JointAxis::Z,
                n(1),
                n(2),
                planar(base + 45.0, 15.0, 0.0),
            ),
            joint_at(
                JointKind::Revolute,
                JointAxis::Z,
                n(2),
                n(3),
                planar(base + 75.0, 25.0, 0.0),
            ),
            joint_at(
                JointKind::Planar,
                JointAxis::Z,
                g,
                n(3),
                planar(base + 90.0, 30.0, 0.0),
            ),
        ];
        for j in js {
            feats.push(add_item(&mut doc, root, &AsmItem::Joint(j)));
        }
    }
    for i in 0..2 {
        #[allow(clippy::cast_precision_loss, reason = "small")]
        let x = -100.0 - 50.0 * i as f64;
        occs.push(new_occ(&mut doc, root, at(x, 0.0, 0.0)).1);
    }
    (doc, occs, feats)
}

/// 500 occurrences, mostly grounded or rigid (note §9 row 2): 100 grounded bases, 350 parts
/// rigidly joined in chains to them, 50 parts on revolutes to the bases.
pub fn assembly_500() -> (Document, Vec<OccurrenceId>, Vec<FeatureId>) {
    let mut doc = Document::new("asm-500");
    let root = doc.design().root();
    let mut occs = Vec::new();
    let mut feats = Vec::new();
    let mut base = Vec::new();
    for b in 0..100 {
        #[allow(clippy::cast_precision_loss, reason = "small")]
        let p = planar(100.0 * (b % 10) as f64, 100.0 * (b / 10) as f64, 0.0);
        let (_, o) = new_occ(&mut doc, root, p);
        doc.apply(Command::SetOccurrenceGrounded {
            occ: o,
            grounded: true,
        })
        .unwrap();
        base.push((o, p));
        occs.push(o);
    }
    for (b, (bo, bp)) in base.iter().enumerate() {
        // 3.5 rigid parts per base on average: chains of 3 or 4.
        let len = if b % 2 == 0 { 3 } else { 4 };
        let mut prev = (*bo, *bp);
        for k in 0..len {
            #[allow(clippy::cast_precision_loss, reason = "small")]
            let p = *bp * planar(5.0 * (k + 1) as f64, 2.0, 0.1);
            let (_, o) = new_occ(&mut doc, root, p);
            let j = joint_at(
                JointKind::Rigid,
                JointAxis::Z,
                (vec![prev.0], prev.1),
                (vec![o], p),
                *bp * at(3.0, 1.0, 0.0),
            );
            feats.push(add_item(&mut doc, root, &AsmItem::Joint(j)));
            occs.push(o);
            prev = (o, p);
        }
        if b % 2 == 0 {
            let p = *bp * planar(0.0, 40.0, 0.2);
            let (_, o) = new_occ(&mut doc, root, p);
            let j = joint_at(
                JointKind::Revolute,
                JointAxis::Z,
                (vec![*bo], *bp),
                (vec![o], p),
                *bp * at(0.0, 30.0, 0.0),
            );
            feats.push(add_item(&mut doc, root, &AsmItem::Joint(j)));
            occs.push(o);
        }
    }
    (doc, occs, feats)
}
