//! ASM-05: the As-built Joint and Rigid Group dialogs (`amg_ui::assembly::as_built`) in the real
//! app (`AppHarness`, kittest, CPU scene backend and pick service), with the ASM-12 viewport
//! drag afterwards.
//!
//! Components are thin mesh bars picked with the pointer; the joint position sits at a
//! component origin (no kernel needed). Done-when coverage:
//! 1. `dw1_an_as_built_revolute_from_the_dialog_moves_nothing_then_a_drag_rotates_about_its_axis`
//! 2. `dw2_a_rigid_group_from_the_dialog_moves_as_one_and_shows_its_cluster`
//! 3. `dw3_a_rigid_group_contradicting_a_rigid_joint_is_reported_and_editing_it_clears_that`
//!
//! Measured numbers are printed (`--nocapture`) for the report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "test code"
)]

use std::sync::Arc;

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_doc::joints::{AsmIssue, JointKind, ValueSel};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, Command, Dependency, Design, Feature, FeatureBox,
    FeatureError, FeatureId, FeatureOutput, Health, OccurrenceId, RecomputeCtx, register_feature,
};
use amg_features::assembly::{
    AS_BUILT_JOINT_KIND, AsBuiltJointFeature, JointFeature, JointOrigin, OriginAt,
    RIGID_GROUP_KIND, RigidGroupFeature,
};
use amg_mesh::IndexedMesh;
use amg_render::{Camera, Projection};
use amg_ui::CommitBatch;
use amg_ui::assembly::as_built::labels;
use amg_ui::assembly::{AsBuiltJointTool, AsBuiltSel, RigidGroupTool, Snap, cmd};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use amg_ui::tool::FinishReason;
use serde::{Deserialize, Serialize};

// ---- fixtures ---------------------------------------------------------------------------------

/// A bar mesh body along +x: `[0, len] × [−2, 2] × [−1, 1]` (component space, mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Bar {
    len: f64,
}

impl Feature for Bar {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut pts = Vec::new();
        for k in 0..8u32 {
            let x = if k & 1 == 0 { 0.0 } else { self.len };
            let y = if k & 2 == 0 { -2.0 } else { 2.0 };
            let z = if k & 4 == 0 { -1.0 } else { 1.0 };
            pts.push(Point3::new(x, y, z));
        }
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
        let mesh = IndexedMesh::new(pts, tris).unwrap();
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(mesh)),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

register_feature!(Bar, "uitest.asm05_bar", version = 1);

fn harness() -> AppHarness {
    amg_features::assembly::link();
    let mut h = AppHarness::new();
    h.drive_until_idle();
    h
}

fn commit(h: &mut AppHarness, commands: Vec<Command>) {
    h.app_mut().submit(CommitBatch {
        label: "Fixture".into(),
        commands,
    });
    h.drive_until_idle();
}

fn design(h: &AppHarness) -> &Design {
    h.document().design()
}

fn planar(x: f64, y: f64, angle: f64) -> Transform {
    Transform::from_translation(Vec3::new(x, y, 0.0)) * Transform::from_rotation_z(angle)
}

/// A component `name` in the root at `t` holding a bar of `len`; returns its occurrence.
fn part(h: &mut AppHarness, name: &str, t: Transform, len: f64) -> OccurrenceId {
    let root = design(h).root();
    commit(
        h,
        vec![Command::NewComponent {
            parent: root,
            name: name.into(),
            transform: t,
        }],
    );
    let (o, c) = design(h)
        .occurrences()
        .find(|(_, o)| {
            design(h)
                .component(o.component)
                .is_some_and(|c| c.name == name)
        })
        .map(|(id, o)| (id, o.component))
        .unwrap();
    commit(
        h,
        vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Bar { len }),
            context: c,
            name: None,
        }],
    );
    o
}

fn look_down(h: &mut AppHarness, target: Point3, dist: f64) {
    h.app_mut().active_document_mut().camera = Camera {
        eye: target + Vec3::Z * dist,
        target,
        up: Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();
}

fn world(h: &AppHarness, o: OccurrenceId) -> Transform {
    h.document().evaluated().placements().world(&[o]).unwrap()
}

fn local(h: &AppHarness, o: OccurrenceId) -> Transform {
    h.document().evaluated().placements().local(o).unwrap()
}

fn max_diff(a: &Transform, b: &Transform) -> f64 {
    a.to_cols_array()
        .iter()
        .zip(b.to_cols_array())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// Every occurrence's solved local transform, id order.
fn all_locals(h: &AppHarness) -> Vec<(OccurrenceId, Transform)> {
    design(h)
        .occurrences()
        .map(|(o, _)| (o, local(h, o)))
        .collect()
}

fn worst_change(a: &[(OccurrenceId, Transform)], b: &[(OccurrenceId, Transform)]) -> f64 {
    a.iter()
        .zip(b)
        .map(|((oa, ta), (ob, tb))| {
            assert_eq!(oa, ob);
            max_diff(ta, tb)
        })
        .fold(0.0, f64::max)
}

fn undo_depth(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

/// The newest undo entry: label and command kinds.
fn last_entry(h: &AppHarness) -> (String, Vec<String>) {
    let e = h
        .document()
        .history()
        .stack()
        .entries()
        .take(undo_depth(h))
        .last()
        .expect("an undo entry");
    let kinds = e
        .commands
        .iter()
        .map(|c| {
            serde_json::to_value(c)
                .unwrap()
                .as_object()
                .and_then(|o| o.keys().next().cloned())
                .unwrap_or_default()
        })
        .collect();
    (e.label.clone(), kinds)
}

/// A point on the top face of `o`'s bar, `x` mm along it.
fn on_bar(h: &AppHarness, o: OccurrenceId, x: f64) -> Point3 {
    world(h, o).transform_point3(Point3::new(x, 0.0, 1.0))
}

fn click_bar(h: &mut AppHarness, o: OccurrenceId, x: f64) {
    let p = on_bar(h, o, x);
    h.click_world(p);
    h.drive_until_idle();
}

fn ok(h: &mut AppHarness) {
    h.app_mut().finish_tool(FinishReason::Commit);
    h.drive_until_idle();
}

fn click_label(h: &mut AppHarness, label: &str) {
    h.kittest().get_by_label(label).click();
    h.drive_until_idle();
}

fn shows(h: &mut AppHarness, text: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

fn as_built_tool(h: &mut AppHarness) -> &mut AsBuiltJointTool {
    h.app_mut()
        .active_tool_as::<AsBuiltJointTool>()
        .expect("the As-built Joint tool")
}

fn group_tool(h: &mut AppHarness) -> &mut RigidGroupTool {
    h.app_mut()
        .active_tool_as::<RigidGroupTool>()
        .expect("the Rigid Group tool")
}

/// A snap at the component origin of `o` (a root child).
fn origin_snap(h: &AppHarness, o: OccurrenceId) -> Snap {
    Snap {
        path: vec![o],
        at: OriginAt::ComponentOrigin,
        frame: world(h, o),
    }
}

fn nodes_of<T: Feature + Clone>(h: &AppHarness) -> Vec<(FeatureId, T)> {
    design(h)
        .timeline()
        .nodes()
        .filter_map(|n| Some((n.id, n.feature.downcast_ref::<T>()?.clone())))
        .collect()
}

fn health(h: &AppHarness, f: FeatureId) -> Health {
    h.document().evaluated().node(f).unwrap().health.clone()
}

// ---- Done-when 1 ------------------------------------------------------------------------------

/// The pivot (A, grounded, turned 0.3 rad) and an arm (B) beside it; the joint position is A's
/// component origin, so the picked axis is world z through the origin.
fn pivot_and_arm(h: &mut AppHarness) -> (OccurrenceId, OccurrenceId) {
    let a = part(h, "Pivot", planar(0.0, 0.0, 0.3), 20.0);
    let b = part(h, "Arm", planar(25.0, -12.0, -0.2), 30.0);
    commit(
        h,
        vec![Command::SetOccurrenceGrounded {
            occ: a,
            grounded: true,
        }],
    );
    look_down(h, Point3::new(20.0, 0.0, 0.0), 160.0);
    (a, b)
}

#[test]
fn dw1_an_as_built_revolute_from_the_dialog_moves_nothing_then_a_drag_rotates_about_its_axis() {
    let mut h = harness();
    let (a, b) = pivot_and_arm(&mut h);
    let before = all_locals(&h);
    let depth = undo_depth(&h);

    h.run_command(cmd::AS_BUILT_JOINT);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(cmd::AS_BUILT_JOINT));
    for l in [
        labels::COMPONENTS,
        amg_ui::assembly::joint::labels::COMPONENT_1,
        amg_ui::assembly::joint::labels::COMPONENT_2,
        labels::POSITION,
        labels::MOTION,
        labels::LIMITS,
        amg_ui::assembly::joint::labels::ANIMATE,
        "Revolute",
    ] {
        assert!(shows(&mut h, l), "{l} is in the dialog");
    }
    // Fusion's order: Component 1, Component 2 (pointer clicks on the bars), then Position.
    assert_eq!(
        as_built_tool(&mut h).active(),
        Some(AsBuiltSel::Component(0))
    );
    click_bar(&mut h, b, 20.0);
    assert_eq!(as_built_tool(&mut h).component(0), Some(&vec![b]));
    click_bar(&mut h, a, 10.0);
    assert_eq!(as_built_tool(&mut h).component(1), Some(&vec![a]));
    assert_eq!(as_built_tool(&mut h).active(), Some(AsBuiltSel::Position));
    let snap = origin_snap(&h, a);
    as_built_tool(&mut h).set_position(&snap);
    click_label(&mut h, "Revolute");
    assert_eq!(as_built_tool(&mut h).kind(), JointKind::Revolute);
    ok(&mut h);

    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "As-built Joint");
    assert_eq!(kinds, vec!["AddFeature".to_owned()]);
    let (id, f) = nodes_of::<AsBuiltJointFeature>(&h).pop().unwrap();
    assert_eq!(f.kind, JointKind::Revolute);
    assert_eq!((f.origin.path.clone(), f.other.clone()), (vec![a], vec![b]));
    assert_eq!(health(&h, id), Health::Ok);
    let moved = worst_change(&before, &all_locals(&h));
    assert!(moved <= 1e-12, "creating the joint moved {moved:e}");
    assert!(!design(&h).has_pending_positions());
    eprintln!("ASM-05 DW1 (dialog): creation moved placements by {moved:e} (budget 1e-12)");

    // Grab the arm's far end with the pointer and swing it: it turns about world z through the
    // origin only.
    let b0 = world(&h, b);
    let grab = on_bar(&h, b, 28.0);
    let swing = Transform::from_rotation_z(0.9).transform_point3(grab);
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(swing);
    h.drag(
        egui::PointerButton::Primary,
        egui::Modifiers::NONE,
        from,
        to,
        30,
    );
    h.drive_until_idle();
    let (label, _) = last_entry(&h);
    assert_eq!(label, "Drag");
    let b1 = world(&h, b);
    let motion = b1 * b0.inverse();
    let point = motion.transform_point3(Point3::ZERO).length();
    let axis = (motion.transform_vector3(Vec3::Z) - Vec3::Z).length();
    let turn = motion.matrix3.x_axis.y.atan2(motion.matrix3.x_axis.x);
    assert!(point < 1e-9, "the axis point moved {point:e}");
    assert!(axis < 1e-9, "the axis turned {axis:e}");
    assert!(turn.abs() > 0.3, "the arm turned ({turn} rad)");
    assert_eq!(
        max_diff(&world(&h, a), &before[0].1),
        0.0,
        "the pivot stays"
    );
    let state = h
        .document()
        .evaluated()
        .joint_state(id)
        .cloned()
        .unwrap_or_default();
    let theta = state
        .values
        .iter()
        .find(|(v, _)| *v == ValueSel::Rotation)
        .map_or(f64::NAN, |(_, x)| *x);
    assert!(
        (theta - turn).abs() < 1e-9,
        "joint value {theta} vs turn {turn}"
    );
    eprintln!(
        "ASM-05 DW1 (viewport drag): turned {turn:.4} rad about the picked axis; axis point drift {point:e} mm, axis direction drift {axis:e}; joint value {theta:.4}"
    );
}

#[test]
fn as_built_ok_is_disabled_until_the_selections_fit_and_preselection_fills_components() {
    let mut h = harness();
    let (a, b) = pivot_and_arm(&mut h);
    let c = part(&mut h, "Third", planar(0.0, 30.0, 0.0), 10.0);
    let depth = undo_depth(&h);
    h.run_command(cmd::AS_BUILT_JOINT);
    h.drive_until_idle();
    ok(&mut h);
    assert_eq!(undo_depth(&h), depth, "nothing to commit");

    h.run_command(cmd::AS_BUILT_JOINT);
    h.drive_until_idle();
    as_built_tool(&mut h).set_component(0, vec![b]);
    as_built_tool(&mut h).set_component(1, vec![b]);
    let snap = origin_snap(&h, b);
    as_built_tool(&mut h).set_position(&snap);
    h.drive_until_idle();
    assert!(
        shows(&mut h, "two different components"),
        "the dialog says why"
    );
    as_built_tool(&mut h).set_component(1, vec![a]);
    let off = origin_snap(&h, c);
    as_built_tool(&mut h).set_position(&off);
    h.drive_until_idle();
    assert!(shows(
        &mut h,
        "Pick the position on Component 1 or Component 2"
    ));
    ok(&mut h);
    assert_eq!(undo_depth(&h), depth, "still nothing");

    // Two preselected components fill the selections; Position is next.
    let items = [b, a]
        .into_iter()
        .map(|o| SelItem {
            target: PickTarget::Occurrence(o),
            entity: amg_doc::EntityRef::InContext {
                path: vec![o],
                target: Box::new(amg_doc::EntityRef::Body(
                    h.document().evaluated().bodies().next().unwrap().0,
                )),
            },
        })
        .collect();
    h.app_mut().active_document_mut().selection.set(items);
    h.run_command(cmd::AS_BUILT_JOINT);
    h.drive_until_idle();
    assert_eq!(as_built_tool(&mut h).component(0), Some(&vec![b]));
    assert_eq!(as_built_tool(&mut h).component(1), Some(&vec![a]));
    assert_eq!(as_built_tool(&mut h).active(), Some(AsBuiltSel::Position));
    // The position on Component 1 works too (it becomes the joint's "to" side).
    let on_b = origin_snap(&h, b);
    as_built_tool(&mut h).set_position(&on_b);
    ok(&mut h);
    let (_, f) = nodes_of::<AsBuiltJointFeature>(&h).pop().unwrap();
    assert_eq!((f.origin.path, f.other), (vec![b], vec![a]));
}

#[test]
fn as_built_animate_turns_the_free_side_and_editing_the_type_keeps_the_capture() {
    let mut h = harness();
    let (a, b) = pivot_and_arm(&mut h);
    h.run_command(cmd::AS_BUILT_JOINT);
    h.drive_until_idle();
    as_built_tool(&mut h).set_component(0, vec![b]);
    as_built_tool(&mut h).set_component(1, vec![a]);
    let snap = origin_snap(&h, a);
    as_built_tool(&mut h).set_position(&snap);
    as_built_tool(&mut h).set_kind(JointKind::Revolute);
    as_built_tool(&mut h).set_limit(ValueSel::Rotation, 0, Some("0 deg"));
    as_built_tool(&mut h).set_limit(ValueSel::Rotation, 1, Some("90 deg"));
    // Phase ¼ of a 0..90° cycle is 45°.
    as_built_tool(&mut h).set_animation_phase(0.25);
    h.drive_until_idle();
    let shown = as_built_tool(&mut h)
        .preview_placements()
        .cloned()
        .expect("an animation preview");
    let turned = shown.world(&[b]).unwrap() * world(&h, b).inverse();
    let want = Transform::from_rotation_z(std::f64::consts::FRAC_PI_4);
    let err = max_diff(&turned, &want);
    assert!(err < 1e-12, "{err:e}");
    as_built_tool(&mut h).stop_animation();
    h.drive_until_idle();
    assert!(as_built_tool(&mut h).preview_placements().is_none());
    ok(&mut h);
    let (id, old) = nodes_of::<AsBuiltJointFeature>(&h).pop().unwrap();
    assert_eq!(old.limits.len(), 1);
    let depth = undo_depth(&h);

    // Edit: the dialog loads the joint; Slider keeps origin, other side and the capture.
    h.app_mut().edit_feature(id);
    h.drive_until_idle();
    assert_eq!(as_built_tool(&mut h).kind(), JointKind::Revolute);
    assert_eq!(as_built_tool(&mut h).component(0), Some(&vec![b]));
    assert_eq!(as_built_tool(&mut h).component(1), Some(&vec![a]));
    assert!(shows(&mut h, "Edit As-built Joint"));
    click_label(&mut h, "Slider");
    ok(&mut h);
    assert_eq!(undo_depth(&h), depth + 1);
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Edit As-built Joint");
    assert_eq!(kinds, vec!["EditFeature".to_owned()]);
    let (id2, new) = nodes_of::<AsBuiltJointFeature>(&h).pop().unwrap();
    assert_eq!(id2, id);
    assert_eq!(new.kind, JointKind::Slider);
    assert_eq!(new.origin, old.origin);
    assert_eq!(new.other, old.other);
    assert_eq!(new.captured, old.captured, "not re-captured");
    assert!(new.limits.is_empty(), "a slider has no rotation limit");
    assert_eq!(health(&h, id), Health::Ok);
    eprintln!("ASM-05 animate: 45° preview error {err:e}");
}

// ---- Done-when 2 ------------------------------------------------------------------------------

fn three_bars(h: &mut AppHarness) -> [OccurrenceId; 3] {
    let m = [
        part(h, "One", planar(0.0, 0.0, 0.0), 20.0),
        part(h, "Two", planar(0.0, 15.0, 0.4), 20.0),
        part(h, "Three", planar(30.0, -8.0, 1.0), 15.0),
    ];
    look_down(h, Point3::new(15.0, 5.0, 0.0), 160.0);
    m
}

fn relatives(p: &amg_doc::Placements, m: &[OccurrenceId]) -> Vec<Transform> {
    let w0 = p.world(&[m[0]]).unwrap().inverse();
    m.iter().map(|o| w0 * p.world(&[*o]).unwrap()).collect()
}

fn worst_relative(a: &[Transform], b: &[Transform]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| max_diff(x, y))
        .fold(0.0, f64::max)
}

#[test]
fn dw2_a_rigid_group_from_the_dialog_moves_as_one_and_shows_its_cluster() {
    let mut h = harness();
    let m = three_bars(&mut h);
    let before = all_locals(&h);
    let rel0 = relatives(h.document().evaluated().placements(), &m);
    let clusters_before = h.document().evaluated().asm_stats().clusters;
    let depth = undo_depth(&h);

    h.run_command(cmd::RIGID_GROUP);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(cmd::RIGID_GROUP));
    assert!(shows(&mut h, labels::COMPONENTS));
    // Pointer clicks toggle components: three in, one out and in again.
    for (o, x) in [
        (m[0], 10.0),
        (m[1], 10.0),
        (m[2], 7.0),
        (m[1], 5.0),
        (m[1], 15.0),
    ] {
        click_bar(&mut h, o, x);
    }
    let members = group_tool(&mut h).members().to_vec();
    assert_eq!(members, vec![vec![m[0]], vec![m[2]], vec![m[1]]]);
    assert!(shows(&mut h, &format!("{} Two", labels::REMOVE)));
    ok(&mut h);

    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Rigid Group");
    assert_eq!(kinds, vec!["AddFeature".to_owned()]);
    let (gid, g) = nodes_of::<RigidGroupFeature>(&h).pop().unwrap();
    assert_eq!(g.members.len(), 3);
    assert_eq!(health(&h, gid), Health::Ok);
    let moved = worst_change(&before, &all_locals(&h));
    assert!(moved <= 1e-12, "{moved:e}");
    let stats = h.document().evaluated().asm_stats();
    assert_eq!(stats.clusters, clusters_before + 1, "{stats:?}");

    // Drag the third bar in the viewport: all three move, rigidly.
    let grab = on_bar(&h, m[2], 10.0);
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(grab + Vec3::new(-12.0, 18.0, 0.0));
    h.drag(
        egui::PointerButton::Primary,
        egui::Modifiers::NONE,
        from,
        to,
        20,
    );
    h.drive_until_idle();
    let (label, _) = last_entry(&h);
    assert_eq!(label, "Drag");
    let p = Arc::clone(h.document().evaluated().placements());
    for o in m {
        let d = max_diff(
            &p.local(o).unwrap(),
            &before.iter().find(|(x, _)| *x == o).unwrap().1,
        );
        assert!(d > 1.0, "{o} moved ({d})");
    }
    let rel = worst_relative(&relatives(&p, &m), &rel0);
    assert!(rel <= 1e-12, "{rel:e}");
    eprintln!(
        "ASM-05 DW2 (dialog): clusters {clusters_before} → {}; stats {stats:?}; after a viewport drag of one member all 3 moved, relative transforms within {rel:e} (budget 1e-12)",
        stats.clusters
    );
}

// ---- Done-when 3 ------------------------------------------------------------------------------

#[test]
fn dw3_a_rigid_group_contradicting_a_rigid_joint_is_reported_and_editing_it_clears_that() {
    let mut h = harness();
    let m = three_bars(&mut h);
    h.run_command(cmd::RIGID_GROUP);
    h.drive_until_idle();
    group_tool(&mut h).toggle(vec![m[0]]);
    group_tool(&mut h).toggle(vec![m[1]]);
    ok(&mut h);
    let (gid, _) = nodes_of::<RigidGroupFeature>(&h).pop().unwrap();
    let held = all_locals(&h);
    // A rigid joint that puts Two face to face on One's origin: not where the group holds it.
    let root = design(&h).root();
    commit(
        &mut h,
        vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(JointFeature::new(
                JointKind::Rigid,
                JointOrigin::new(vec![m[1]], OriginAt::ComponentOrigin),
                JointOrigin::new(vec![m[0]], OriginAt::ComponentOrigin),
            )),
            context: root,
            name: None,
        }],
    );
    let jid = design(&h).timeline().nodes().last().unwrap().id;
    let issue = h
        .document()
        .evaluated()
        .asm_diagnostics()
        .iter()
        .find(|d| d.feature == jid)
        .map(|d| d.issue.clone());
    let Some(AsmIssue::Overconstrained { residual }) = issue else {
        panic!("expected Overconstrained, got {issue:?}")
    };
    assert!(
        matches!(health(&h, jid), Health::Warning(ref d) if d.iter().any(|d| d.message.contains("over-constrained")))
    );
    assert_eq!(health(&h, gid), Health::Ok);
    let kept = worst_change(&held, &all_locals(&h));
    assert!(kept <= 1e-12, "the group's result stays ({kept:e})");

    // Edit the group from the timeline: swap Two for Three. The contradiction is gone.
    h.app_mut().edit_feature(gid);
    h.drive_until_idle();
    assert_eq!(group_tool(&mut h).members().len(), 2);
    assert!(shows(&mut h, "Edit Rigid Group"));
    click_label(&mut h, &format!("{} Two", labels::REMOVE));
    group_tool(&mut h).toggle(vec![m[2]]);
    ok(&mut h);
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Edit Rigid Group");
    assert_eq!(kinds, vec!["EditFeature".to_owned()]);
    assert_eq!(health(&h, jid), Health::Ok, "no conflict any more");
    assert!(
        h.document()
            .evaluated()
            .asm_diagnostics()
            .iter()
            .all(|d| !matches!(d.issue, AsmIssue::Overconstrained { .. }))
    );
    eprintln!(
        "ASM-05 DW3 (dialog): Overconstrained on the later rigid joint (residual {residual:.3} mm), group result kept within {kept:e}; editing the group clears it"
    );
}

#[test]
fn as_built_and_rigid_group_nodes_have_their_timeline_icon_and_editor() {
    let reg = amg_ui::registry::UiRegistry::build();
    for (kind, icon, name) in [
        (
            AS_BUILT_JOINT_KIND,
            amg_ui::icons::cmd::ASSEMBLY_AS_BUILT_JOINT,
            "As-built Joint",
        ),
        (
            RIGID_GROUP_KIND,
            amg_ui::icons::cmd::ASSEMBLY_RIGID_GROUP,
            "Rigid Group",
        ),
    ] {
        let info = reg.feature_ui(kind).expect("timeline info");
        assert_eq!(info.icon, icon);
        assert_eq!(info.display_name, name);
        assert!(matches!(
            info.edit,
            amg_ui::timeline::EditAction::StartTool(_)
        ));
    }
    for c in [cmd::AS_BUILT_JOINT, cmd::RIGID_GROUP] {
        assert!(reg.commands().any(|d| d.id == c), "{c:?} is registered");
    }
}
