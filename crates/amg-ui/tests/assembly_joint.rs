//! ASM-11: the Joint and Joint Origin dialogs, editing a joint and the joint glyphs
//! (`amg_ui::assembly::{joint, snap, glyphs}`) in the real app (`AppHarness`, kittest, CPU
//! scene backend and pick service).
//!
//! The default tests place joint origins at component origins (no geometry needed). The
//! `occt` module picks a pin's circular edge and a hole's rim on real B-rep solids with the
//! pointer (Done-when 1 and 2). Measured numbers are printed (`--nocapture`) for the report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI};
use std::time::{Duration, Instant};

use amg_core::{Transform, Vec3};
use amg_doc::joints::{AsmItem, JointKind, ValueSel, joint_values};
use amg_doc::{Command, ComponentId, Design, Expr, ExprSrc, FeatureBox, FeatureId, OccurrenceId};
use amg_features::assembly::{
    JOINT_KIND, JOINT_ORIGIN_KIND, JointFeature, JointOrigin, JointOriginFeature, LimitSpec,
    OriginAt,
};
use amg_ui::CommitBatch;
use amg_ui::assembly::glyphs::JointGlyph;
use amg_ui::assembly::joint::labels;
use amg_ui::assembly::{
    AssemblyLayer, JointOriginTool, JointTab, JointTool, PositionPrompt, Snap, cmd, position_labels,
};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use amg_ui::tool::FinishReason;
use egui::accesskit::Role;

// ---- fixtures ---------------------------------------------------------------------------------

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

fn expr(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// Adds component `name` in the root at `transform`; returns it and its occurrence.
fn component(h: &mut AppHarness, name: &str, transform: Transform) -> (ComponentId, OccurrenceId) {
    let parent = design(h).root();
    commit(
        h,
        vec![Command::NewComponent {
            parent,
            name: name.into(),
            transform,
        }],
    );
    design(h)
        .occurrences()
        .find(|(_, o)| {
            design(h)
                .component(o.component)
                .is_some_and(|c| c.name == name)
        })
        .map(|(id, o)| (o.component, id))
        .expect("the new component")
}

fn undo_depth(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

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

fn world(h: &AppHarness, path: &[OccurrenceId]) -> Transform {
    h.document()
        .evaluated()
        .placements()
        .world(path)
        .expect("a valid path")
}

fn max_diff(a: &Transform, b: &Transform) -> f64 {
    a.to_cols_array()
        .iter()
        .zip(b.to_cols_array())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// A snap at the component origin of occurrence `o` (a root child).
fn origin_snap(h: &AppHarness, o: OccurrenceId) -> Snap {
    Snap {
        path: vec![o],
        at: OriginAt::ComponentOrigin,
        frame: world(h, &[o]),
    }
}

fn start_joint(h: &mut AppHarness) {
    h.run_command(cmd::JOINT);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(cmd::JOINT), "Joint started");
}

fn joint_tool(h: &mut AppHarness) -> &mut JointTool {
    h.app_mut()
        .active_tool_as::<JointTool>()
        .expect("the joint tool")
}

fn ok(h: &mut AppHarness) {
    h.app_mut().finish_tool(FinishReason::Commit);
    h.drive_until_idle();
}

fn click_label(h: &mut AppHarness, label: &str) {
    h.kittest().get_by_label(label).click();
    h.drive_until_idle();
}

/// The joint features of the timeline, in order.
fn joints(h: &AppHarness) -> Vec<(FeatureId, JointFeature)> {
    design(h)
        .timeline()
        .nodes()
        .filter_map(|n| Some((n.id, n.feature.downcast_ref::<JointFeature>()?.clone())))
        .collect()
}

fn add_joint(h: &mut AppHarness, f: JointFeature) -> FeatureId {
    let context = design(h).root();
    commit(
        h,
        vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(f),
            context,
            name: None,
        }],
    );
    design(h).timeline().nodes().last().unwrap().id
}

fn joint_between(kind: JointKind, from: OccurrenceId, to: OccurrenceId) -> JointFeature {
    JointFeature::new(
        kind,
        JointOrigin::new(vec![from], OriginAt::ComponentOrigin),
        JointOrigin::new(vec![to], OriginAt::ComponentOrigin),
    )
}

/// Two components: A (stays) at an oblique place, B (moves) elsewhere.
fn two_components(h: &mut AppHarness) -> (OccurrenceId, OccurrenceId) {
    let ta = Transform::from_translation(Vec3::new(10.0, -4.0, 3.0))
        * Transform::from_axis_angle(Vec3::new(0.3, 1.0, 0.2).normalize(), 0.7);
    let (_, a) = component(h, "A", ta);
    let tb =
        Transform::from_translation(Vec3::new(-30.0, 25.0, 8.0)) * Transform::from_rotation_y(1.1);
    let (_, b) = component(h, "B", tb);
    (a, b)
}

// ---- Done-when 1 (scripted picks) ---------------------------------------------------------------

/// The joint snaps B onto A's aligned origin (face to face) in the preview; OK gives one undo
/// entry with `AddFeature` + `SetOccurrenceTransforms`, and B's pending move is gone.
#[test]
fn dw1_ok_adds_the_joint_and_the_snap_in_one_undo_entry_and_leaves_nothing_pending() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    // B has an uncaptured move: the joint's snap replaces it.
    commit(
        &mut h,
        vec![Command::SetPendingPositions {
            moves: vec![(b, Transform::from_translation(Vec3::new(-31.0, 25.0, 8.0)))],
            joint_states: Vec::new(),
        }],
    );
    assert!(design(&h).has_pending_positions());
    let depth = undo_depth(&h);
    let nodes = design(&h).timeline().nodes().count();

    start_joint(&mut h);
    assert_eq!(
        joint_tool(&mut h).active_side(),
        Some(0),
        "Component 1 first"
    );
    assert_eq!(
        joint_tool(&mut h).kind(),
        JointKind::Rigid,
        "Fusion's default"
    );
    let sb = origin_snap(&h, b);
    let sa = origin_snap(&h, a);
    joint_tool(&mut h).set_side(0, &sb);
    assert_eq!(
        joint_tool(&mut h).active_side(),
        Some(1),
        "then Component 2"
    );
    joint_tool(&mut h).set_side(1, &sa);
    joint_tool(&mut h).set_align("30 deg", ["0 mm", "0 mm", "5 mm"], false);
    h.drive_until_idle();

    // Expected: A' = A · Rz(30°) · T(0, 0, 5), and B's frame turned over lies on it.
    let a_prime = world(&h, &[a])
        * Transform::from_rotation_z(FRAC_PI_6)
        * Transform::from_translation(Vec3::new(0.0, 0.0, 5.0));
    let want = a_prime * Transform::from_rotation_x(PI);
    let preview = joint_tool(&mut h)
        .preview_placements()
        .cloned()
        .expect("a preview");
    let err = max_diff(&preview.world(&[b]).unwrap(), &want);
    eprintln!("ASM-11 dw1 scripted: preview snap error {err:e}");
    assert!(err < 1e-12, "preview snaps B onto A");
    assert!(
        max_diff(&world(&h, &[a]), &preview.world(&[a]).unwrap()) == 0.0,
        "A stays"
    );
    assert_eq!(
        design(&h).timeline().nodes().count(),
        nodes,
        "the preview adds nothing"
    );

    ok(&mut h);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Joint");
    assert_eq!(kinds, ["AddFeature", "SetOccurrenceTransforms"]);
    assert!(!design(&h).has_pending_positions(), "nothing pending");
    let err = max_diff(&world(&h, &[b]), &want);
    eprintln!("ASM-11 dw1 scripted: committed placement error {err:e}");
    assert!(err < 1e-12, "B is placed at the snap");
    let (id, f) = joints(&h).pop().expect("the joint");
    assert_eq!(f.kind, JointKind::Rigid);
    assert_eq!(f.from.path, vec![b]);
    assert_eq!(f.to.path, vec![a]);
    assert!(
        h.document().evaluated().asm_item(id).is_some(),
        "the joint evaluates"
    );
    // The committed joint holds at the committed placements.
    let Some(AsmItem::Joint(j)) = h.document().evaluated().asm_item(id).cloned() else {
        panic!("a joint item")
    };
    let rows =
        amg_doc::joints::residuals(&j, &(world(&h, &[a]) * j.a), &(world(&h, &[b]) * j.b), 1.0);
    let worst = rows.iter().fold(0.0_f64, |m, r| m.max(r.abs()));
    eprintln!("ASM-11 dw1 scripted: joint rows after commit {worst:e}");
    assert!(worst < 1e-9);

    // One undo takes back both the joint and the placement.
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert!(joints(&h).is_empty());
    assert!(
        design(&h).has_pending_positions(),
        "B's pending move is back"
    );
}

#[test]
fn a_grounded_component_1_snaps_the_other_way() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    commit(
        &mut h,
        vec![Command::SetOccurrenceGrounded {
            occ: b,
            grounded: true,
        }],
    );
    let wb = world(&h, &[b]);
    start_joint(&mut h);
    let (sb, sa) = (origin_snap(&h, b), origin_snap(&h, a));
    joint_tool(&mut h).set_side(0, &sb);
    joint_tool(&mut h).set_side(1, &sa);
    h.drive_until_idle();
    ok(&mut h);
    assert!(max_diff(&world(&h, &[b]), &wb) == 0.0, "B stays");
    let want = wb * Transform::from_rotation_x(PI);
    let err = max_diff(&world(&h, &[a]), &want);
    assert!(err < 1e-12, "A moved onto B: {err:e}");
}

#[test]
fn ok_is_disabled_until_both_origins_are_picked_and_the_dialog_has_its_tabs() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    start_joint(&mut h);
    for l in [
        labels::POSITION,
        labels::MOTION,
        labels::LIMITS,
        labels::COMPONENT_1,
        labels::COMPONENT_2,
        labels::ANGLE,
        labels::OFFSET_Z,
        labels::ANIMATE,
    ] {
        assert!(
            h.kittest().query_all_by_label(l).next().is_some(),
            "{l} is in the dialog"
        );
    }
    let depth = undo_depth(&h);
    ok(&mut h);
    assert_eq!(undo_depth(&h), depth, "nothing to commit");
    assert!(joints(&h).is_empty());

    start_joint(&mut h);
    let sb = origin_snap(&h, b);
    joint_tool(&mut h).set_side(0, &sb);
    joint_tool(&mut h).set_side(1, &sb);
    h.drive_until_idle();
    assert!(
        h.kittest()
            .query_all_by_label_contains("same occurrence")
            .next()
            .is_some(),
        "the dialog says why"
    );
    let sa = origin_snap(&h, a);
    joint_tool(&mut h).set_side(1, &sa);
    // The Motion tab lists the seven types with their pictograms.
    h.drive_until_idle();
    click_label(&mut h, labels::MOTION);
    assert_eq!(joint_tool(&mut h).tab(), JointTab::Motion);
    for k in JointKind::ALL {
        let name = amg_ui::assembly::joint::kind_label(k);
        assert!(
            h.kittest().query_all_by_label(name).next().is_some(),
            "{name}"
        );
    }
    click_label(&mut h, "Revolute");
    assert_eq!(joint_tool(&mut h).kind(), JointKind::Revolute);
    click_label(&mut h, labels::LIMITS);
    assert!(
        h.kittest()
            .query_all_by_label("Maximum Rotation")
            .next()
            .is_some()
    );
    ok(&mut h);
    assert_eq!(joints(&h).len(), 1);
}

// ---- Done-when 4 ------------------------------------------------------------------------------

#[test]
fn dw4_editing_a_joint_from_revolute_to_slider_keeps_its_origins() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    let mut f = joint_between(JointKind::Revolute, b, a);
    f.to.align.offset[2] = expr("4 mm");
    f.to.align.angle = expr("15 deg");
    f.limits = vec![(
        ValueSel::Rotation,
        LimitSpec {
            min: Some(expr("0 deg")),
            max: Some(expr("90 deg")),
            rest: None,
        },
    )];
    let id = add_joint(&mut h, f);
    let old = joints(&h).pop().unwrap().1;
    assert!(
        matches!(old.to.align.angle, Expr::Param(_)),
        "expressions became model parameters"
    );
    let depth = undo_depth(&h);

    h.app_mut().edit_feature(id);
    h.drive_until_idle();
    assert_eq!(
        h.app().active_tool(),
        Some(amg_ui::timeline::EDIT_TOOL_CMD),
        "the joint's own editor"
    );
    assert_eq!(joint_tool(&mut h).kind(), JointKind::Revolute);
    assert_eq!(
        joint_tool(&mut h).side(0).map(|o| o.path.clone()),
        Some(vec![b])
    );
    assert!(
        h.kittest().query_by_label("Edit Joint").is_some()
            || h.kittest().query_by_label_contains("Edit Joint").is_some()
    );
    click_label(&mut h, labels::MOTION);
    click_label(&mut h, "Slider");
    assert_eq!(joint_tool(&mut h).kind(), JointKind::Slider);
    ok(&mut h);

    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Edit Joint");
    assert_eq!(kinds.first().map(String::as_str), Some("EditFeature"));
    let (id2, new) = joints(&h).pop().unwrap();
    assert_eq!(id2, id, "the same node");
    assert_eq!(new.kind, JointKind::Slider);
    assert_eq!(new.from, old.from, "Component 1's origin is kept");
    assert_eq!(
        new.to, old.to,
        "Component 2's origin is kept (with its parameters)"
    );
    assert!(new.limits.is_empty(), "a slider has no rotation limit");
    assert_eq!(
        h.document()
            .evaluated()
            .node(id)
            .map(|n| matches!(n.health, amg_doc::Health::Ok)),
        Some(true)
    );
}

#[test]
fn editing_an_offset_sets_its_parameter_and_moves_the_component() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    let mut f = joint_between(JointKind::Rigid, b, a);
    f.to.align.offset[2] = expr("4 mm");
    let id = add_joint(&mut h, f);
    let old = joints(&h).pop().unwrap().1;
    let Expr::Param(p) = old.to.align.offset[2] else {
        panic!("a parameter")
    };
    h.app_mut().edit_feature(id);
    h.drive_until_idle();
    joint_tool(&mut h).set_align("0 deg", ["0 mm", "0 mm", "9 mm"], false);
    h.drive_until_idle();
    ok(&mut h);
    let (_, kinds) = last_entry(&h);
    assert_eq!(kinds, ["SetParamExpr", "SetOccurrenceTransforms"]);
    assert_eq!(design(&h).params().get(p).unwrap().expr.0, "9 mm");
    let want = world(&h, &[a])
        * Transform::from_translation(Vec3::new(0.0, 0.0, 9.0))
        * Transform::from_rotation_x(PI);
    assert!(max_diff(&world(&h, &[b]), &want) < 1e-12);
}

// ---- Done-when 3 ------------------------------------------------------------------------------

fn glyphs(h: &AppHarness) -> Vec<JointGlyph> {
    h.app()
        .doc_layer::<AssemblyLayer>()
        .expect("the assembly layer")
        .joint_glyphs()
        .to_vec()
}

#[test]
fn dw3_each_joint_shows_one_glyph_at_its_origin_with_its_type() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    let (_, c) = component(
        &mut h,
        "C",
        Transform::from_translation(Vec3::new(40.0, 0.0, 0.0)),
    );
    let (_, d) = component(
        &mut h,
        "D",
        Transform::from_translation(Vec3::new(0.0, 60.0, 0.0)),
    );
    let before = h.app().view_overlays().primitive_count();
    assert!(glyphs(&h).is_empty());

    let mut revolute = joint_between(JointKind::Revolute, b, a);
    revolute.to.align.offset[0] = expr("3 mm");
    let j1 = add_joint(&mut h, revolute);
    let mut slider = joint_between(JointKind::Slider, c, a);
    slider.motion_axis = amg_doc::joints::JointAxis::X;
    let j2 = add_joint(&mut h, slider);
    let j3 = add_joint(&mut h, joint_between(JointKind::Ball, d, b));
    h.drive_until_idle();

    let g = glyphs(&h);
    let summary: Vec<(FeatureId, JointKind)> = g.iter().map(|g| (g.feature, g.kind)).collect();
    assert_eq!(
        summary,
        vec![
            (j1, JointKind::Revolute),
            (j2, JointKind::Slider),
            (j3, JointKind::Ball)
        ],
        "one glyph per joint, with its type"
    );
    let at = [
        world(&h, &[a]) * Transform::from_translation(Vec3::new(3.0, 0.0, 0.0)),
        world(&h, &[a]),
        world(&h, &[b]),
    ];
    let mut worst = 0.0_f64;
    for (g, want) in g.iter().zip(at) {
        worst = worst.max(max_diff(&g.frame, &want));
    }
    eprintln!("ASM-11 dw3: glyph frame error {worst:e}");
    assert!(worst < 1e-12, "each glyph sits at its joint's origin");
    let drawn = h.app().view_overlays().primitive_count() - before;
    let want: usize = [JointKind::Revolute, JointKind::Slider, JointKind::Ball]
        .into_iter()
        .map(JointGlyph::primitives)
        .sum();
    eprintln!("ASM-11 dw3: 3 joints draw {drawn} overlay primitives (want {want})");
    assert_eq!(drawn, want, "the glyphs are in the view's overlay list");

    // A suppressed joint has no glyph; deleting one removes its glyph.
    commit(
        &mut h,
        vec![Command::SetSuppressed {
            ids: vec![j2],
            suppressed: true,
        }],
    );
    assert_eq!(glyphs(&h).len(), 2);
    commit(&mut h, vec![Command::DeleteFeatures { ids: vec![j3] }]);
    assert_eq!(
        glyphs(&h).iter().map(|g| g.feature).collect::<Vec<_>>(),
        vec![j1]
    );
    assert_eq!(
        h.app().view_overlays().primitive_count() - before,
        JointGlyph::primitives(JointKind::Revolute)
    );
}

// ---- animate, limits, joint origin ----------------------------------------------------------

#[test]
fn animate_drives_the_preview_through_the_limits_and_stops() {
    let mut h = harness();
    let (a, b) = two_components(&mut h);
    start_joint(&mut h);
    let (sb, sa) = (origin_snap(&h, b), origin_snap(&h, a));
    joint_tool(&mut h).set_side(0, &sb);
    joint_tool(&mut h).set_side(1, &sa);
    joint_tool(&mut h).set_kind(JointKind::Revolute);
    joint_tool(&mut h).set_limit(ValueSel::Rotation, 0, Some("0 deg"));
    joint_tool(&mut h).set_limit(ValueSel::Rotation, 1, Some("90 deg"));
    let eval = amg_doc::joints::JointEval {
        kind: JointKind::Revolute,
        motion_axis: amg_doc::joints::JointAxis::Z,
        slide_axis: None,
        a_path: vec![a],
        a: Transform::IDENTITY,
        b_path: vec![b],
        b: Transform::from_rotation_x(PI),
        limits: Vec::new(),
    };
    let mut worst = 0.0_f64;
    for (phase, want) in [(0.0, 0.0), (0.25, FRAC_PI_2 / 2.0), (0.5, FRAC_PI_2)] {
        joint_tool(&mut h).set_animation_phase(phase);
        h.drive_until_idle();
        let p = joint_tool(&mut h).preview_placements().cloned().unwrap();
        let wa = p.world(&[a]).unwrap() * eval.a;
        let wb = p.world(&[b]).unwrap() * eval.b;
        let v = joint_values(&eval, &wa, &wb, None).values[0].1;
        worst = worst.max((v - want).abs());
        assert!((v - want).abs() < 1e-12, "phase {phase}: {v} vs {want}");
    }
    eprintln!("ASM-11 animate: joint value error {worst:e} (limits 0..90 deg)");

    // Playing advances the phase in real time; Stop returns to the snap.
    joint_tool(&mut h).start_animation();
    let t0 = Instant::now();
    while joint_tool(&mut h).animation_phase().unwrap_or(0.0) <= 0.0 {
        h.kittest().step();
        std::thread::sleep(Duration::from_millis(5));
        assert!(t0.elapsed() < Duration::from_secs(10), "the animation runs");
    }
    click_label(&mut h, labels::STOP);
    assert!(!joint_tool(&mut h).animating());
    h.drive_until_idle();
    let p = joint_tool(&mut h).preview_placements().cloned().unwrap();
    let v = joint_values(
        &eval,
        &(p.world(&[a]).unwrap() * eval.a),
        &(p.world(&[b]).unwrap() * eval.b),
        None,
    )
    .values[0]
        .1;
    assert!(v.abs() < 1e-12, "stopped at the snap: {v}");
    h.app_mut().finish_tool(FinishReason::Cancel);
    h.drive_until_idle();
    assert!(joints(&h).is_empty(), "cancel adds nothing");
    assert!(
        max_diff(&world(&h, &[b]), &sb.frame) == 0.0,
        "cancel leaves B where it was"
    );
}

#[test]
fn joint_origin_dialog_adds_an_aligned_origin_and_edits_it() {
    let mut h = harness();
    let (a, _) = two_components(&mut h);
    h.run_command(cmd::JOINT_ORIGIN);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(cmd::JOINT_ORIGIN));
    assert!(
        h.kittest().query_all_by_label(labels::ORIGIN).count() >= 2,
        "the Origin selection"
    );
    let s = origin_snap(&h, a);
    {
        let t = h.app_mut().active_tool_as::<JointOriginTool>().unwrap();
        t.set_origin(&s);
        t.set_align("90 deg", ["1 mm", "2 mm", "3 mm"], true);
    }
    h.drive_until_idle();
    ok(&mut h);
    let node = design(&h).timeline().nodes().last().unwrap();
    assert_eq!(node.feature.kind(), JOINT_ORIGIN_KIND);
    assert_eq!(node.context, design(&h).root());
    let id = node.id;
    let f = node
        .feature
        .downcast_ref::<JointOriginFeature>()
        .unwrap()
        .clone();
    assert_eq!(f.origin.path, vec![a]);
    assert!(f.origin.align.flip);
    let want = world(&h, &[a])
        * Transform::from_rotation_x(PI)
        * Transform::from_rotation_z(FRAC_PI_2)
        * Transform::from_translation(Vec3::new(1.0, 2.0, 3.0));
    let Some(amg_doc::ConstructionGeom::Frame(got)) = h
        .document()
        .evaluated()
        .construction(amg_doc::ConstructionId(id))
        .copied()
    else {
        panic!("a frame")
    };
    let err = max_diff(&got, &want);
    eprintln!("ASM-11 joint origin: frame error {err:e}");
    assert!(err < 1e-12);

    // Edit: the origin is kept, the offset's parameter is set.
    h.app_mut().edit_feature(id);
    h.drive_until_idle();
    {
        let t = h.app_mut().active_tool_as::<JointOriginTool>().unwrap();
        assert_eq!(t.origin().map(|o| o.path.clone()), Some(vec![a]));
        t.set_align("90 deg", ["1 mm", "2 mm", "7 mm"], true);
    }
    ok(&mut h);
    let (label, kinds) = last_entry(&h);
    assert_eq!(label, "Edit Joint Origin");
    assert_eq!(kinds, ["SetParamExpr"]);
}

fn prompt_shown(h: &mut AppHarness) -> bool {
    h.app().dialog::<PositionPrompt>().is_some()
        && h.kittest()
            .query_all_by_role_and_label(Role::Button, position_labels::CANCEL)
            .next()
            .is_some()
}

#[test]
fn joint_origin_with_a_pending_move_asks_first() {
    let mut h = harness();
    let (_, b) = two_components(&mut h);
    commit(
        &mut h,
        vec![Command::SetPendingPositions {
            moves: vec![(b, Transform::IDENTITY)],
            joint_states: Vec::new(),
        }],
    );
    h.run_command(cmd::JOINT_ORIGIN);
    h.drive_until_idle();
    assert!(prompt_shown(&mut h), "Joint Origin asks first");
    assert_eq!(h.app().active_tool(), None);
    h.kittest()
        .get_by_role_and_label(Role::Button, position_labels::REVERT)
        .click();
    h.drive_until_idle();
    assert!(!design(&h).has_pending_positions());
    assert_eq!(
        h.app().active_tool(),
        Some(cmd::JOINT_ORIGIN),
        "then it runs"
    );
}

#[test]
fn joint_and_joint_origin_nodes_have_their_timeline_icon_and_editor() {
    let reg = amg_ui::registry::UiRegistry::build();
    for (kind, icon) in [
        (JOINT_KIND, amg_ui::icons::cmd::ASSEMBLY_JOINT),
        (JOINT_ORIGIN_KIND, amg_ui::icons::cmd::ASSEMBLY_JOINT_ORIGIN),
    ] {
        let info = reg.feature_ui(kind).expect("timeline info");
        assert_eq!(info.icon, icon);
        assert!(matches!(
            info.edit,
            amg_ui::timeline::EditAction::StartTool(_)
        ));
    }
    for k in JointKind::ALL {
        assert!(
            reg.has_icon(amg_ui::assembly::joint::kind_icon(k)),
            "{k:?} has its pictogram"
        );
    }
}

// ---- Done-when 1 and 2 on B-rep solids (pointer picks) -----------------------------------------

#[cfg(feature = "occt")]
mod occt {
    use super::*;
    use amg_core::Point3;
    use amg_doc::BodyId;
    use amg_features::solid::{BodyOp, BoxPrim, CylinderPrim, OpTarget, PrimitiveFrame};
    use amg_render::{Camera, Projection};

    const HOLE: (f64, f64, f64) = (15.0, 12.0, 6.0);

    struct Fixture {
        plate: OccurrenceId,
        pin: OccurrenceId,
    }

    fn add_in(h: &mut AppHarness, c: ComponentId, f: FeatureBox) -> FeatureId {
        commit(
            h,
            vec![Command::AddFeature {
                at: None,
                feature: f,
                context: c,
                name: None,
            }],
        );
        let id = design(h).timeline().nodes().last().unwrap().id;
        assert_eq!(
            h.document()
                .evaluated()
                .node(id)
                .map(|n| matches!(n.health, amg_doc::Health::Ok)),
            Some(true),
            "{id:?} computes"
        );
        id
    }

    fn plate_place() -> Transform {
        Transform::from_rotation_z(0.3)
    }

    fn pin_place() -> Transform {
        Transform::from_translation(Vec3::new(75.0, 10.0, 0.0))
    }

    /// A 40 × 30 × 10 plate with a Ø12 through hole at (15, 12) in component "plate"; a Ø12 ×
    /// 20 pin standing at (75, 10) in component "pin" (B-rep primitives).
    fn fixture(h: &mut AppHarness) -> Fixture {
        amg_features::solid::link();
        let (pc, plate) = component(h, "plate", plate_place());
        let (qc, pin) = component(h, "pin", pin_place());
        let boxed = add_in(
            h,
            pc,
            FeatureBox::new(BoxPrim::new(
                PrimitiveFrame::xy(),
                ["40 mm", "30 mm", "10 mm"],
                OpTarget::default(),
            )),
        );
        let body = BodyId {
            origin: boxed,
            slot: 0,
        };
        let mut frame = PrimitiveFrame::xy();
        frame.u = expr(&format!("{} mm", HOLE.0));
        frame.v = expr(&format!("{} mm", HOLE.1));
        add_in(
            h,
            pc,
            FeatureBox::new(CylinderPrim::new(
                frame,
                &format!("{} mm", HOLE.2),
                "10 mm",
                OpTarget {
                    op: BodyOp::Cut,
                    participants: vec![body],
                },
            )),
        );
        add_in(
            h,
            qc,
            FeatureBox::new(CylinderPrim::new(
                PrimitiveFrame::xy(),
                &format!("{} mm", HOLE.2),
                "20 mm",
                OpTarget::default(),
            )),
        );
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(30.0, -110.0, 70.0),
            target: Point3::new(40.0, 15.0, 5.0),
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        h.drive_until_idle();
        Fixture { plate, pin }
    }

    fn big_harness() -> AppHarness {
        amg_features::assembly::link();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        h.drive_until_idle();
        h
    }

    /// A point on the pin's bottom rim facing the camera, a hair above it on the side face.
    fn pin_rim_point() -> Point3 {
        pin_place().transform_point3(Point3::new(0.0, -HOLE.2, 0.12))
    }

    /// A point on the plate's top face just outside the hole's rim, facing the camera.
    fn hole_rim_point() -> Point3 {
        plate_place().transform_point3(Point3::new(HOLE.0, HOLE.1 - HOLE.2 - 0.12, 10.0))
    }

    /// The hovered rim offers its centre as the snap.
    fn centre_offered(h: &mut AppHarness) -> bool {
        let picker = joint_tool(h).picker();
        picker
            .chosen()
            .is_some_and(|(at, _)| matches!(at, OriginAt::CircleCenter(_)))
            && picker.keypoints().len() >= 2
    }

    /// Done-when 2: hovering an entity lists its keypoints in the frame the hover answer
    /// arrives; the framework's hover and the tool's keypoints never disagree.
    #[test]
    fn dw2_hover_keypoints_follow_the_hover_within_one_frame() {
        let mut h = big_harness();
        let _fx = fixture(&mut h);
        start_joint(&mut h);
        let mut lags = Vec::new();
        let mut timings = Vec::new();
        for (round, p) in [pin_rim_point(), hole_rim_point(), pin_rim_point()]
            .into_iter()
            .enumerate()
        {
            let pos = h.world_to_screen(p);
            let computed = joint_tool(&mut h).picker().computed();
            let t0 = Instant::now();
            h.hover_at(pos);
            // Frames after the pointer move until the framework's hover shows the new target,
            // and until the tool's keypoints do.
            let mut hover_frame = None;
            let mut tool_frame = None;
            for n in 0_usize..6 {
                let hover = h.app().hover().map(|x| x.item.target);
                let t = joint_tool(&mut h);
                let mine = t.picker().hovered_target();
                if hover_frame.is_none() && hover.is_some() && t.picker().computed() > computed {
                    hover_frame = Some(n);
                }
                if tool_frame.is_none() && mine.is_some() && mine == hover {
                    tool_frame = Some(n);
                }
                if hover_frame.is_some() && tool_frame.is_some() {
                    break;
                }
                h.kittest().step();
            }
            timings.push(t0.elapsed());
            let (hf, tf) = (
                hover_frame.expect("a hover"),
                tool_frame.expect("keypoints"),
            );
            lags.push(tf.saturating_sub(hf));
            assert!(
                tf <= hf + 1,
                "round {round}: hover at frame {hf}, keypoints at {tf}"
            );
            assert!(
                centre_offered(&mut h),
                "round {round}: the rim's centre is offered"
            );
            let n = joint_tool(&mut h).picker().keypoints().len();
            eprintln!(
                "ASM-11 dw2 round {round}: hover answer frame {hf}, keypoints frame {tf}, {n} keypoints, {:?}",
                timings[round]
            );
        }
        eprintln!("ASM-11 dw2: keypoint lag behind the hover answer (frames): {lags:?}");
        assert!(lags.iter().all(|l| *l <= 1));
    }

    /// Done-when 1: click the pin's circular edge, then the hole's: the preview stands the pin
    /// in the hole (rim centre on rim centre, axes aligned); OK is one undo entry with
    /// `AddFeature` + `SetOccurrenceTransforms` and nothing pending.
    #[test]
    fn dw1_picking_the_pin_rim_then_the_hole_rim_snaps_and_commits_once() {
        let mut h = big_harness();
        let fx = fixture(&mut h);
        let depth = undo_depth(&h);
        start_joint(&mut h);
        joint_tool(&mut h).set_kind(JointKind::Revolute);

        for p in [pin_rim_point(), hole_rim_point()] {
            let pos = h.world_to_screen(p);
            h.hover_at(pos);
            h.drive_until_idle();
            h.click_at(pos, egui::PointerButton::Primary, egui::Modifiers::NONE);
            h.drive_until_idle();
        }
        let t = joint_tool(&mut h);
        let from = t.side(0).cloned().expect("Component 1 picked");
        let to = t.side(1).cloned().expect("Component 2 picked");
        assert_eq!(from.path, vec![fx.pin]);
        assert_eq!(to.path, vec![fx.plate]);
        assert!(
            matches!(from.at, OriginAt::CircleCenter(_)),
            "{:?}",
            from.at
        );
        assert!(matches!(to.at, OriginAt::CircleCenter(_)), "{:?}", to.at);
        assert_eq!(t.active_side(), None);
        let preview = t.preview_placements().cloned().expect("a preview");

        // Pin bottom centre on the hole's top centre, pin axis along the plate's z.
        let check = |placed: &Transform, what: &str| {
            let hole_top = plate_place().transform_point3(Point3::new(HOLE.0, HOLE.1, 10.0));
            let pin_bottom = placed.transform_point3(Point3::ZERO);
            let gap = pin_bottom.distance(hole_top);
            let axis = placed.transform_vector3(Vec3::Z);
            let tilt = axis.angle_between(plate_place().transform_vector3(Vec3::Z));
            eprintln!("ASM-11 dw1 ({what}): centre gap {gap:e} mm, axis angle {tilt:e} rad");
            assert!(gap < 1e-9, "{what}: centre on centre");
            assert!(tilt < 1e-9, "{what}: the pin stands on the plate");
        };
        check(&preview.world(&[fx.pin]).unwrap(), "preview");

        ok(&mut h);
        assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
        let (label, kinds) = last_entry(&h);
        assert_eq!(label, "Joint");
        assert_eq!(kinds, ["AddFeature", "SetOccurrenceTransforms"]);
        assert!(!design(&h).has_pending_positions(), "nothing pending");
        check(&world(&h, &[fx.pin]), "committed");
        let (id, f) = joints(&h).pop().unwrap();
        assert_eq!(f.kind, JointKind::Revolute);
        assert!(h.document().evaluated().asm_item(id).is_some());
        assert_eq!(glyphs(&h).len(), 1, "the new joint shows its glyph");
    }
}
