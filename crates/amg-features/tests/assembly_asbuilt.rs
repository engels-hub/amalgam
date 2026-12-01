//! ASM-05: as-built joints and rigid groups (`assembly.as_built_joint`, `assembly.rigid_group`)
//! with the ASM-04 solver and drag. Origins sit at component origins with alignment offsets,
//! so no kernel is needed.
//!
//! Done-when coverage:
//! 1. `dw1_an_as_built_revolute_moves_nothing_then_a_drag_rotates_about_the_picked_axis_only`
//! 2. `dw2_a_rigid_group_of_three_moves_as_one_and_the_stats_show_the_cluster` (drag, Move-tool
//!    pending move of a non-root member, a jointed group)
//! 3. `dw3_a_rigid_group_contradicting_a_rigid_joint_is_overconstrained` (both orders)
//!
//! Measured worst errors are printed (`--nocapture`) for the WP report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "tests"
)]

#[allow(unused_imports, reason = "shared test module")]
mod solid_common;

use amg_core::{Transform, Vec3};
use amg_doc::joints::{AsmDrag, AsmIssue, AsmItem, DragTarget, JointKind, ValueSel, residuals};
use amg_doc::{
    Command, ComponentId, CreatedId, Document, Expr, ExprSrc, FeatureBox, FeatureId, Health,
    OccurrenceId, SaveOptions, load, save,
};
use amg_features::assembly::{
    Align, AsmPrepError, JointFeature, JointOrigin, OriginAt, RigidGroupFeature, as_built_joint,
    rigid_group,
};
use solid_common::*;

fn expr(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn new_doc(name: &str) -> Document {
    amg_features::assembly::link();
    Document::new(name)
}

fn add_in(doc: &mut Document, f: FeatureBox, context: ComponentId) -> FeatureId {
    let o = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context,
            name: None,
        })
        .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    created_feature(&o)
}

fn new_component(doc: &mut Document, transform: Transform) -> OccurrenceId {
    let out = doc
        .apply(Command::NewComponent {
            parent: doc.design().root(),
            name: "Part".to_owned(),
            transform,
        })
        .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    out.created
        .iter()
        .find_map(|id| match id {
            CreatedId::Occurrence(o) => Some(*o),
            _ => None,
        })
        .unwrap()
}

fn ground(doc: &mut Document, occ: OccurrenceId) {
    doc.apply(Command::SetOccurrenceGrounded {
        occ,
        grounded: true,
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
}

fn max_diff(a: &Transform, b: &Transform) -> f64 {
    a.to_cols_array()
        .iter()
        .zip(b.to_cols_array())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

fn world(doc: &Document, o: OccurrenceId) -> Transform {
    doc.evaluated().placements().world(&[o]).unwrap()
}

fn oblique(t: [f64; 3], axis: [f64; 3], angle: f64) -> Transform {
    Transform::from_translation(Vec3::from(t))
        * Transform::from_axis_angle(Vec3::from(axis).normalize(), angle)
}

/// An origin on `o`'s component origin, turned and offset so the picked axis is not a
/// coordinate axis.
fn picked_origin(o: OccurrenceId) -> JointOrigin {
    let mut origin = JointOrigin::new(vec![o], OriginAt::ComponentOrigin);
    origin.align = Align {
        flip: false,
        angle: expr("30 deg"),
        offset: [expr("5 mm"), expr("-3 mm"), expr("2 mm")],
        x_axis: None,
    };
    origin
}

fn warnings(doc: &Document, f: FeatureId) -> Vec<String> {
    match health(doc, f) {
        Health::Warning(d) => d.into_iter().map(|d| d.message).collect(),
        _ => Vec::new(),
    }
}

/// Every occurrence's placement in `doc` (id order).
fn placements(doc: &Document) -> Vec<(OccurrenceId, Transform)> {
    let p = doc.evaluated().placements();
    doc.design()
        .occurrences()
        .map(|(o, _)| (o, p.local(o).unwrap()))
        .collect()
}

fn worst_change(a: &[(OccurrenceId, Transform)], b: &[(OccurrenceId, Transform)]) -> f64 {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b)
        .map(|((oa, ta), (ob, tb))| {
            assert_eq!(oa, ob);
            max_diff(ta, tb)
        })
        .fold(0.0, f64::max)
}

// ---- Done-when 1 ----------------------------------------------------------------------------

#[test]
fn dw1_an_as_built_revolute_moves_nothing_then_a_drag_rotates_about_the_picked_axis_only() {
    let mut doc = new_doc("as-built");
    let root = doc.design().root();
    let a = new_component(&mut doc, oblique([10.0, -4.0, 3.0], [0.3, 1.0, 0.2], 0.7));
    let b = new_component(&mut doc, oblique([-30.0, 25.0, 8.0], [1.0, -0.4, 0.5], 1.1));
    ground(&mut doc, a);
    let before = placements(&doc);
    let origin = picked_origin(a);
    let axis_world =
        amg_features::assembly::origin_frame_in(doc.design(), doc.evaluated(), &origin).unwrap();

    let f = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Revolute,
        &origin,
        &[b],
    )
    .unwrap();
    assert_eq!(f.origin.path, vec![a]);
    assert_eq!(f.other, vec![b]);
    let joint = add_in(&mut doc, FeatureBox::new(f.clone()), root);
    assert_eq!(health(&doc, joint), Health::Ok);
    let after = placements(&doc);
    let moved = worst_change(&before, &after);
    assert!(moved <= 1e-12, "creation moved a placement by {moved:e}");
    let Some(AsmItem::Joint(j)) = doc.evaluated().asm_item(joint).cloned() else {
        panic!("no joint item")
    };
    let rows = residuals(&j, &(world(&doc, a) * j.a), &(world(&doc, b) * j.b), 1.0);
    let row = rows.iter().fold(0.0f64, |m, r| m.max(r.abs()));
    let state = doc
        .evaluated()
        .joint_state(joint)
        .cloned()
        .unwrap_or_default();
    let theta0 = state
        .values
        .iter()
        .find(|(v, _)| *v == ValueSel::Rotation)
        .map_or(0.0, |(_, x)| *x);
    assert!(theta0.abs() < 1e-12, "rotation at creation {theta0}");
    println!(
        "ASM-05 DW1: creation moved placements by {moved:e} (budget 1e-12), joint rows {row:e} mm, rotation {theta0:e} rad"
    );

    // Drag B: every frame is a rotation of B about the picked axis (point on it fixed, axis
    // direction fixed), by a real angle.
    let p0 = axis_world.translation;
    let z = axis_world.matrix3.z_axis;
    let b0 = world(&doc, b);
    let grab = b0.translation + Vec3::new(4.0, 1.0, -2.0);
    let mut drag = AsmDrag::start(doc.design(), doc.evaluated(), &[b], grab).unwrap();
    assert_eq!(drag.dof(), 1, "one rotation left");
    let mut worst_axis = 0.0f64;
    let mut worst_point = 0.0f64;
    let mut worst_a = 0.0f64;
    let mut turned = 0.0f64;
    // Pull the grab point around the picked axis (a quarter turn per 6 frames), with an
    // off-axis wobble the joint must ignore.
    for k in 1..=24 {
        let t = f64::from(k) * std::f64::consts::FRAC_PI_2 / 6.0;
        let about = Transform::from_translation(p0)
            * Transform::from_axis_angle(z, t)
            * Transform::from_translation(-p0);
        let target = about.transform_point3(grab) + z * (3.0 * t.sin());
        let frame = drag.update(DragTarget::Point(target));
        let b_now = frame.placements.world(&[b]).unwrap();
        let motion = b_now * b0.inverse();
        worst_point = worst_point.max((motion.transform_point3(p0) - p0).length());
        worst_axis = worst_axis.max((motion.transform_vector3(z) - z).length());
        worst_a = worst_a.max(max_diff(
            &frame.placements.world(&[a]).unwrap(),
            &world(&doc, a),
        ));
        let m = motion.matrix3.to_cols_array();
        let cos = ((m[0] + m[4] + m[8] - 1.0) / 2.0).clamp(-1.0, 1.0);
        turned = turned.max(cos.acos());
    }
    assert!(
        worst_point < 1e-9,
        "the axis point moved by {worst_point:e}"
    );
    assert!(worst_axis < 1e-9, "the axis turned by {worst_axis:e}");
    assert_eq!(worst_a, 0.0, "the grounded side stays");
    assert!(turned > 0.5, "the drag turned B (max {turned} rad)");
    let commit = drag.finish();
    assert!(matches!(commit, Command::SetPendingPositions { .. }));
    println!(
        "ASM-05 DW1: drag 24 frames, axis point drift {worst_point:e} mm, axis direction drift {worst_axis:e}, max turn {turned:.3} rad"
    );
}

#[test]
fn an_as_built_joint_on_the_other_component_and_every_type_moves_nothing() {
    let mut worst = 0.0f64;
    for kind in JointKind::ALL {
        let mut doc = new_doc("as-built-kinds");
        let root = doc.design().root();
        let a = new_component(&mut doc, oblique([1.0, 2.0, 3.0], [0.0, 0.3, 1.0], 0.4));
        let b = new_component(&mut doc, oblique([-7.0, 5.0, 1.0], [1.0, 1.0, 0.0], 2.0));
        let before = placements(&doc);
        // The origin on B this time: B is "to", A "from"; nothing is grounded.
        let f = as_built_joint(
            doc.design(),
            doc.evaluated(),
            root,
            kind,
            &picked_origin(b),
            &[a],
        )
        .unwrap();
        let joint = add_in(&mut doc, FeatureBox::new(f), root);
        assert_eq!(health(&doc, joint), Health::Ok, "{kind:?}");
        worst = worst.max(worst_change(&before, &placements(&doc)));
    }
    assert!(worst <= 1e-12, "{worst:e}");
    println!("ASM-05: 7 as-built types, origin on the 'to' side: worst creation move {worst:e}");
}

#[test]
fn as_built_joints_refuse_bad_input_and_save_and_load() {
    let mut doc = new_doc("as-built-io");
    let root = doc.design().root();
    let a = new_component(&mut doc, Transform::from_translation(Vec3::X * 10.0));
    let b = new_component(&mut doc, Transform::IDENTITY);
    // Both sides on one occurrence.
    let same = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Revolute,
        &picked_origin(a),
        &[a],
    );
    assert!(matches!(same, Err(AsmPrepError::Invalid(_))), "{same:?}");
    // A path that is not placed.
    let bad = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Revolute,
        &picked_origin(a),
        &[OccurrenceId(9999)],
    );
    assert!(matches!(bad, Err(AsmPrepError::Asm(_))), "{bad:?}");
    // A captured frame that is not rigid fails validation.
    let mut f = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Slider,
        &picked_origin(a),
        &[b],
    )
    .unwrap();
    let mut scaled = f.clone();
    scaled.captured = Transform::from_scale(Vec3::splat(2.0));
    assert!(amg_doc::Feature::validate(&scaled).is_err());
    f.limits = vec![(
        ValueSel::Slide,
        amg_features::assembly::LimitSpec {
            min: Some(expr("-5 mm")),
            max: Some(expr("5 mm")),
            rest: None,
        },
    )];
    let id = add_in(&mut doc, FeatureBox::new(f), root);
    assert_eq!(health(&doc, id), Health::Ok);
    // The limits evaluate and are model parameters.
    let Some(AsmItem::Joint(j)) = doc.evaluated().asm_item(id).cloned() else {
        panic!()
    };
    assert_eq!(j.limits_of(ValueSel::Slide).unwrap().max, Some(5.0));

    let group = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a], vec![b]]).unwrap();
    let g = add_in(&mut doc, FeatureBox::new(group), root);
    // (Over-constrained against the slider is fine here: we only check save / load.)
    let _ = g;
    let path = std::env::temp_dir().join(format!("amg-asm05-{}.amg", std::process::id()));
    save(&path, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut back = load(&path).unwrap().into_document();
    let _ = std::fs::remove_file(&path);
    back.recompute_blocking(jobs()).unwrap();
    let kinds: Vec<&str> = back
        .design()
        .timeline()
        .nodes()
        .map(|n| n.feature.kind())
        .collect();
    assert!(kinds.contains(&"assembly.as_built_joint"), "{kinds:?}");
    assert!(kinds.contains(&"assembly.rigid_group"), "{kinds:?}");
    assert_eq!(
        back.evaluated().asm_item(id),
        doc.evaluated().asm_item(id),
        "the as-built joint evaluates the same after load"
    );
    assert_eq!(back.evaluated().asm_item(g), doc.evaluated().asm_item(g));
}

#[test]
fn moving_an_occurrence_does_not_rerun_as_built_joints_or_groups() {
    let mut doc = new_doc("no-rerun");
    let root = doc.design().root();
    let a = new_component(&mut doc, Transform::from_translation(Vec3::X * 10.0));
    let b = new_component(&mut doc, Transform::IDENTITY);
    let c = new_component(&mut doc, Transform::from_translation(Vec3::Y * 10.0));
    let j = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Revolute,
        &picked_origin(a),
        &[b],
    )
    .unwrap();
    add_in(&mut doc, FeatureBox::new(j), root);
    let g = rigid_group(doc.design(), doc.evaluated(), root, &[vec![b], vec![c]]).unwrap();
    add_in(&mut doc, FeatureBox::new(g), root);
    let total = doc.design().timeline().len();
    doc.apply(Command::SetPendingPositions {
        moves: vec![(c, Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)))],
        joint_states: Vec::new(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let run = doc.last_run().unwrap();
    assert!(run.computed.is_empty(), "computed {:?}", run.computed);
    assert_eq!(run.cached.len(), total);
}

// ---- Done-when 2 ----------------------------------------------------------------------------

/// Relative transforms of `members` to the first, in `p`.
fn relatives(p: &amg_doc::Placements, members: &[OccurrenceId]) -> Vec<Transform> {
    let w0 = p.world(&[members[0]]).unwrap().inverse();
    members
        .iter()
        .map(|m| w0 * p.world(&[*m]).unwrap())
        .collect()
}

fn worst_relative(a: &[Transform], b: &[Transform]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| max_diff(x, y))
        .fold(0.0, f64::max)
}

#[test]
fn dw2_a_rigid_group_of_three_moves_as_one_and_the_stats_show_the_cluster() {
    let mut doc = new_doc("rigid-group");
    let root = doc.design().root();
    let m = [
        new_component(&mut doc, oblique([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.2)),
        new_component(&mut doc, oblique([30.0, 5.0, 0.0], [1.0, 0.0, 1.0], 0.9)),
        new_component(&mut doc, oblique([10.0, 40.0, -6.0], [0.2, 1.0, 0.0], 2.3)),
    ];
    let stats_before = doc.evaluated().asm_stats();
    let before = placements(&doc);
    let rel0 = relatives(doc.evaluated().placements(), &m);
    let members: Vec<Vec<OccurrenceId>> = m.iter().map(|o| vec![*o]).collect();
    let f = rigid_group(doc.design(), doc.evaluated(), root, &members).unwrap();
    assert_eq!(f.relative[0], Transform::IDENTITY);
    let group = add_in(&mut doc, FeatureBox::new(f), root);
    assert_eq!(health(&doc, group), Health::Ok);
    let moved = worst_change(&before, &placements(&doc));
    assert!(moved <= 1e-12, "creating the group moved {moved:e}");
    let stats = doc.evaluated().asm_stats();
    assert_eq!(stats_before.clusters, 0);
    assert_eq!(stats.clusters, 1, "{stats:?}");
    println!("ASM-05 DW2: stats before {stats_before:?}, with the group {stats:?}");

    // A viewport drag of the last member moves all three.
    let w2 = world(&doc, m[2]);
    let grab = w2.translation;
    let mut drag = AsmDrag::start(doc.design(), doc.evaluated(), &[m[2]], grab).unwrap();
    assert_eq!(drag.moving(), {
        let mut v = m.to_vec();
        v.sort_unstable();
        v
    });
    let frame = drag.update(DragTarget::Pose(
        oblique([5.0, -7.0, 12.0], [1.0, 2.0, 3.0], 0.8) * w2,
    ));
    let drag_rel = worst_relative(&relatives(&frame.placements, &m), &rel0);
    for o in m {
        assert!(
            max_diff(
                &frame.placements.world(&[o]).unwrap(),
                &doc.evaluated().placements().world(&[o]).unwrap()
            ) > 1.0,
            "member {o} moved"
        );
    }
    assert!(drag_rel <= 1e-12, "{drag_rel:e}");
    let commit = drag.finish();
    doc.apply(commit).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let after_drag = worst_relative(&relatives(doc.evaluated().placements(), &m), &rel0);
    assert!(after_drag <= 1e-12, "{after_drag:e}");

    // The Move tool moves one member that is not the cluster's root: the group follows it.
    let target =
        Transform::from_translation(Vec3::new(-20.0, 3.0, 9.0)) * Transform::from_rotation_z(0.6);
    doc.apply(Command::SetPendingPositions {
        moves: vec![(m[1], target)],
        joint_states: Vec::new(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let p = doc.evaluated().placements();
    let at = max_diff(&p.local(m[1]).unwrap(), &target);
    let move_rel = worst_relative(&relatives(p, &m), &rel0);
    assert!(
        at <= 1e-12,
        "the moved member stays where it was put ({at:e})"
    );
    assert!(move_rel <= 1e-12, "{move_rel:e}");
    println!(
        "ASM-05 DW2: relative transforms after a drag frame {drag_rel:e}, after the drag commit {after_drag:e}, after a Move of a non-root member {move_rel:e} (moved member off by {at:e}); budget 1e-12"
    );
}

#[test]
fn dw2_a_jointed_rigid_group_turns_as_one_cluster() {
    let mut doc = new_doc("rigid-group-jointed");
    let root = doc.design().root();
    let g0 = new_component(&mut doc, Transform::IDENTITY);
    ground(&mut doc, g0);
    let m = [
        new_component(&mut doc, oblique([20.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.3)),
        new_component(&mut doc, oblique([35.0, 10.0, 2.0], [1.0, 0.0, 0.0], 0.5)),
        new_component(&mut doc, oblique([25.0, -15.0, 4.0], [0.0, 1.0, 0.0], 1.0)),
    ];
    // m[0] turns about the ground's z axis.
    let j = as_built_joint(
        doc.design(),
        doc.evaluated(),
        root,
        JointKind::Revolute,
        &JointOrigin::new(vec![g0], OriginAt::ComponentOrigin),
        &[m[0]],
    )
    .unwrap();
    add_in(&mut doc, FeatureBox::new(j), root);
    let without = doc.evaluated().asm_stats();
    let rel0 = relatives(doc.evaluated().placements(), &m);
    let members: Vec<Vec<OccurrenceId>> = m.iter().map(|o| vec![*o]).collect();
    let f = rigid_group(doc.design(), doc.evaluated(), root, &members).unwrap();
    add_in(&mut doc, FeatureBox::new(f), root);
    let with = doc.evaluated().asm_stats();
    assert_eq!(
        with.clusters,
        without.clusters + 1,
        "{without:?} → {with:?}"
    );
    assert_eq!(doc.evaluated().asm_dof(), &[(root, 1)]);
    // Grab m[2] (not jointed itself): the whole group turns about z.
    let grab = world(&doc, m[2]).translation;
    let mut drag = AsmDrag::start(doc.design(), doc.evaluated(), &[m[2]], grab).unwrap();
    assert_eq!(drag.dof(), 1);
    let frame = drag.update(DragTarget::Point(
        Transform::from_rotation_z(0.7).transform_point3(grab),
    ));
    let rel = worst_relative(&relatives(&frame.placements, &m), &rel0);
    let turn = frame.placements.world(&[m[0]]).unwrap() * world(&doc, m[0]).inverse();
    let about_z = max_diff(
        &turn,
        &Transform::from_rotation_z(turn.matrix3.x_axis.y.atan2(turn.matrix3.x_axis.x)),
    );
    assert!(rel <= 1e-12, "{rel:e}");
    assert!(about_z <= 1e-9, "{about_z:e}");
    println!(
        "ASM-05 DW2 (jointed): stats {without:?} → {with:?}; drag keeps relatives within {rel:e}, motion is a turn about z within {about_z:e}"
    );
}

// ---- Done-when 3 ----------------------------------------------------------------------------

/// A rigid joint between two component origins (face to face), not where they are now.
fn rigid_joint(a: OccurrenceId, b: OccurrenceId) -> JointFeature {
    JointFeature::new(
        JointKind::Rigid,
        JointOrigin::new(vec![b], OriginAt::ComponentOrigin),
        JointOrigin::new(vec![a], OriginAt::ComponentOrigin),
    )
}

#[test]
fn dw3_a_rigid_group_contradicting_a_rigid_joint_is_overconstrained() {
    // Order 1: the joint first, then a group captured before the joint existed.
    let mut doc = new_doc("contradiction");
    let root = doc.design().root();
    let a = new_component(
        &mut doc,
        Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)),
    );
    let b = new_component(
        &mut doc,
        Transform::from_translation(Vec3::new(0.0, 20.0, 5.0)),
    );
    ground(&mut doc, a);
    let early = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a], vec![b]]).unwrap();
    let joint = add_in(&mut doc, FeatureBox::new(rigid_joint(a, b)), root);
    assert_eq!(health(&doc, joint), Health::Ok);
    let held = placements(&doc);
    let group = add_in(&mut doc, FeatureBox::new(early), root);
    let issues: Vec<&AsmIssue> = doc
        .evaluated()
        .asm_diagnostics()
        .iter()
        .filter(|d| d.feature == group)
        .map(|d| &d.issue)
        .collect();
    let residual = match issues.as_slice() {
        [AsmIssue::Overconstrained { residual }] => *residual,
        other => panic!("expected Overconstrained on the group, got {other:?}"),
    };
    let w = warnings(&doc, group);
    assert!(w.iter().any(|m| m.contains("over-constrained")), "{w:?}");
    assert_eq!(health(&doc, joint), Health::Ok, "the earlier joint is fine");
    let kept = worst_change(&held, &placements(&doc));
    assert!(kept <= 1e-12, "the joint's result stays ({kept:e})");
    println!(
        "ASM-05 DW3: group after joint: Overconstrained (residual {residual:.3} mm), earlier result kept within {kept:e}"
    );

    // Order 2: the group first, then a contradicting rigid joint.
    let mut doc = new_doc("contradiction-2");
    let root = doc.design().root();
    let a = new_component(
        &mut doc,
        Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)),
    );
    let b = new_component(
        &mut doc,
        Transform::from_translation(Vec3::new(0.0, 20.0, 5.0)),
    );
    ground(&mut doc, a);
    let g = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a], vec![b]]).unwrap();
    let group = add_in(&mut doc, FeatureBox::new(g), root);
    let held = placements(&doc);
    let joint = add_in(&mut doc, FeatureBox::new(rigid_joint(a, b)), root);
    assert!(
        doc.evaluated()
            .asm_diagnostics()
            .iter()
            .any(|d| d.feature == joint && matches!(d.issue, AsmIssue::Overconstrained { .. })),
        "{:?}",
        doc.evaluated().asm_diagnostics()
    );
    assert_eq!(health(&doc, group), Health::Ok);
    assert!(worst_change(&held, &placements(&doc)) <= 1e-12);

    // A consistent group (captured where the joint holds) is not reported.
    let consistent = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a], vec![b]]).unwrap();
    let ok = add_in(&mut doc, FeatureBox::new(consistent), root);
    assert_eq!(health(&doc, ok), Health::Ok);
}

#[test]
fn rigid_groups_refuse_bad_members() {
    let mut doc = new_doc("bad-groups");
    let root = doc.design().root();
    let a = new_component(&mut doc, Transform::IDENTITY);
    let one = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a]]);
    assert!(matches!(one, Err(AsmPrepError::Invalid(_))), "{one:?}");
    let twice = rigid_group(doc.design(), doc.evaluated(), root, &[vec![a], vec![a]]);
    assert!(matches!(twice, Err(AsmPrepError::Invalid(_))), "{twice:?}");
    let ghost = rigid_group(
        doc.design(),
        doc.evaluated(),
        root,
        &[vec![a], vec![OccurrenceId(4242)]],
    );
    assert!(matches!(ghost, Err(AsmPrepError::Asm(_))), "{ghost:?}");
    let bad = RigidGroupFeature {
        members: vec![vec![a], vec![]],
        relative: vec![Transform::IDENTITY; 2],
    };
    assert!(amg_doc::Feature::validate(&bad).is_err());
}
