//! ASM-06: the Motion Link, Drive Joints and Motion Study tools (`amg_ui::assembly::{motion,
//! study}`) in the real app (`AppHarness`, kittest, CPU scene backend and pick service).
//!
//! The mechanisms are built from real `assembly.joint` features (origins at component origins
//! with offsets, no kernel needed) and thin mesh bars. Done-when coverage (1, 2, 4 and 5 are in
//! `amg-features/tests/assembly_motion.rs`):
//! 3. `dw3_drive_joints_sets_45_degrees_exactly_in_one_pending_move` and
//!    `dw3_use_this_frame_commits_one_pending_move_for_that_frame`
//!
//! Also: long drives and studies are jobs that can be stopped (the longest UI frame meanwhile
//! is printed, and < 100 ms always), limits say why, glyph picks, link edit, the player, and
//! the browser rows.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "test code"
)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_doc::joints::{JointKind, Stop, ValueSel};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, Command, Dependency, Design, Expr, ExprSrc, Feature,
    FeatureBox, FeatureError, FeatureId, FeatureOutput, OccurrenceId, RecomputeCtx,
    RecomputeStatus, register_feature,
};
use amg_features::assembly::motion::{MotionStudy, joint_value, studies};
use amg_features::assembly::{
    JointFeature, JointOrigin, LimitSpec, MOTION_LINK_KIND, MotionLinkFeature, OriginAt,
};
use amg_mesh::IndexedMesh;
use amg_render::{Camera, Projection};
use amg_ui::assembly::motion::labels as link_labels;
use amg_ui::assembly::study::labels as study_labels;
use amg_ui::assembly::{
    AssemblyLayer, DRIVE_CMD, DRIVE_LABEL, DriveJointsTool, LoopMode, MOTION_LINK_CMD,
    MOTION_STUDY_CMD, MotionLinkTool, MotionStudyTool, USE_FRAME_LABEL,
};
use amg_ui::scene::CpuSceneBackend;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable as _};
use amg_ui::{CommitBatch, FinishReason};
use egui::accesskit::Role;
use serde::{Deserialize, Serialize};

// ---- fixtures ---------------------------------------------------------------------------------

/// A bar mesh body along +x: `[0, len] × [−2, 2] × [z − 1, z + 1]` (component space, mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Bar {
    len: f64,
    z: f64,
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
            let z = if k & 4 == 0 {
                self.z - 1.0
            } else {
                self.z + 1.0
            };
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

register_feature!(Bar, "uitest.asm06_bar", version = 1);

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

/// A component `name` in the root at `t` holding a bar; returns its occurrence.
fn part(h: &mut AppHarness, name: &str, t: Transform, len: f64, z: f64) -> OccurrenceId {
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
            feature: FeatureBox::new(Bar { len, z }),
            context: c,
            name: None,
        }],
    );
    o
}

/// A joint origin at `x` mm along the component x axis of `path`'s component (empty: the
/// root). `flip` mates the moving side's frame with its own z (planar mechanisms).
fn origin(path: Vec<OccurrenceId>, x: f64, flip: bool) -> JointOrigin {
    let mut o = JointOrigin::new(path, OriginAt::ComponentOrigin);
    o.align.flip = flip;
    o.align.offset[0] = expr(&format!("{x} mm"));
    o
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

/// A revolute about z: `from` (moves) at x = `fx` on `from_path`, `to` at x = `tx`.
fn revolute(from_path: OccurrenceId, fx: f64, to: Vec<OccurrenceId>, tx: f64) -> JointFeature {
    JointFeature::new(
        JointKind::Revolute,
        origin(vec![from_path], fx, true),
        origin(to, tx, false),
    )
}

// ---- planar 4-bar (the ASM-04 fixture: crank-rocker 20/60/50/70, branch +1) -----------------

const CRANK: f64 = 20.0;
const COUPLER: f64 = 60.0;
const ROCKER: f64 = 50.0;
const GROUND: f64 = 70.0;
/// Bar heights: the coupler lies on top, so a view from +z grabs it first.
const COUPLER_Z: f64 = 3.0;

fn four_bar_pose(theta2: f64, s: f64) -> (Vec3, Vec3, f64, f64) {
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

fn planar(x: f64, y: f64, angle: f64) -> Transform {
    Transform::from_translation(Vec3::new(x, y, 0.0)) * Transform::from_rotation_z(angle)
}

/// Local transforms of crank, coupler, rocker at θ2 on branch +1.
fn four_bar_locals(theta2: f64) -> [Transform; 3] {
    let (a, _, t3, t4) = four_bar_pose(theta2, 1.0);
    [
        planar(0.0, 0.0, theta2),
        planar(a.x, a.y, t3),
        planar(GROUND, 0.0, t4),
    ]
}

fn angle_z(t: &Transform) -> f64 {
    t.matrix3.x_axis.y.atan2(t.matrix3.x_axis.x)
}

fn dangle(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(TAU);
    if d > PI { d - TAU } else { d }
}

struct FourBar {
    /// crank, coupler, rocker
    occ: [OccurrenceId; 3],
    /// ground–crank, crank–coupler, rocker–coupler, ground–rocker
    joints: [FeatureId; 4],
}

fn four_bar(h: &mut AppHarness) -> FourBar {
    let l = four_bar_locals(0.0);
    let crank = part(h, "Crank", l[0], CRANK, 0.0);
    let coupler = part(h, "Coupler", l[1], COUPLER, COUPLER_Z);
    let rocker = part(h, "Rocker", l[2], ROCKER, 0.0);
    let joints = [
        add_joint(h, revolute(crank, 0.0, vec![], 0.0)),
        add_joint(h, revolute(coupler, 0.0, vec![crank], CRANK)),
        add_joint(
            h,
            JointFeature::new(
                JointKind::Revolute,
                origin(vec![coupler], COUPLER, true),
                origin(vec![rocker], ROCKER, false),
            ),
        ),
        add_joint(h, revolute(rocker, 0.0, vec![], GROUND)),
    ];
    let eval = h.document().evaluated();
    assert!(
        eval.asm_diagnostics()
            .iter()
            .all(|d| d.issue == amg_doc::joints::AsmIssue::Redundant),
        "{:?}",
        eval.asm_diagnostics()
    );
    assert_eq!(
        eval.asm_dof(),
        &[(design(h).root(), 1)],
        "a 1-DOF mechanism"
    );
    for (o, want) in [crank, coupler, rocker].iter().zip(l) {
        assert!(local(h, *o).abs_diff_eq(want, 1e-9), "the fixture holds");
    }
    FourBar {
        occ: [crank, coupler, rocker],
        joints,
    }
}

fn local(h: &AppHarness, o: OccurrenceId) -> Transform {
    h.document().evaluated().placements().local(o).unwrap()
}

/// Looks straight down −z at `target`.
fn look_down(h: &mut AppHarness, target: Point3, dist: f64) {
    h.app_mut().active_document_mut().camera = Camera {
        eye: target + Vec3::Z * dist,
        target,
        up: Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();
}

fn undo_depth(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

/// The commands of the newest undo entry and its label.
fn last_entry(h: &AppHarness) -> (String, Vec<Command>) {
    let e = h
        .document()
        .history()
        .stack()
        .entries()
        .take(undo_depth(h))
        .last()
        .expect("an undo entry");
    (e.label.clone(), e.commands.clone())
}

fn click_button(h: &mut AppHarness, label: &str) {
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.drive_until_idle();
}

fn has_text(h: &mut AppHarness, text: &str) -> bool {
    h.kittest().step();
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

/// Steps until no job runs and the document is evaluated, then a few frames more. (A focused
/// text field blinks its cursor, so the app never gets idle.)
fn settle(h: &mut AppHarness) {
    let start = Instant::now();
    let mut quiet = 0;
    while quiet < 4 {
        h.kittest().step();
        let idle = h.app().jobs().jobs().is_empty()
            && h.document().recompute_status() == RecomputeStatus::Idle;
        quiet = if idle { quiet + 1 } else { 0 };
        assert!(start.elapsed() < Duration::from_secs(60), "still busy");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Focuses the expression field `label` (not by a click: the completion list of the field above
/// may cover it) and replaces its text by typing.
fn type_only(h: &mut AppHarness, label: &str, text: &str) {
    h.kittest()
        .get_by_role_and_label(Role::TextInput, label)
        .focus();
    h.kittest().run_steps(2);
    h.kittest()
        .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    h.kittest().run_steps(1);
    h.kittest()
        .get_by_role_and_label(Role::TextInput, label)
        .type_text(text);
}

/// [`type_only`], then waits for the result.
fn type_into(h: &mut AppHarness, label: &str, text: &str) {
    type_only(h, label, text);
    settle(h);
}

fn undo(h: &mut AppHarness) {
    let id = h.app().active_document().id;
    h.app_mut().request_undo(id);
    h.drive_until_idle();
}

/// Runs `f` on the active tool `T` with the document's environment.
fn with_tool<T: 'static, R>(h: &mut AppHarness, f: impl FnOnce(&mut T) -> R) -> R {
    f(h.app_mut()
        .active_tool_as::<T>()
        .expect("the tool is active"))
}

/// The displayed value of a joint.
fn value(h: &AppHarness, j: FeatureId, v: ValueSel) -> f64 {
    joint_value(design(h), h.document().evaluated(), j, v).unwrap()
}

/// Where the scene shows the (only) body of occurrence `o`.
fn shown(h: &AppHarness, o: OccurrenceId) -> Transform {
    let component = design(h).occurrence(o).unwrap().component;
    let body = h
        .document()
        .evaluated()
        .bodies()
        .find(|(_, b)| b.component == component)
        .unwrap()
        .0;
    let scene = h.scene();
    let cpu = scene
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .unwrap();
    let keys = scene.pick_map().body_keys(body);
    cpu.instances()
        .find(|(_, d)| keys.contains(&d.key))
        .map(|(_, d)| d.transform)
        .expect("the body is in the scene")
}

/// Picks a joint in a tool by a click on its glyph.
fn click_glyph(h: &mut AppHarness, j: FeatureId) {
    let p = h
        .app()
        .doc_layer::<AssemblyLayer>()
        .unwrap()
        .joint_glyphs()
        .iter()
        .find(|g| g.feature == j)
        .unwrap()
        .frame
        .translation;
    let pos = h.world_to_screen(p);
    h.click_at(pos, egui::PointerButton::Primary, egui::Modifiers::NONE);
    h.drive_until_idle();
}

/// Steps frames until `done`, and returns the longest frame.
fn step_until(
    h: &mut AppHarness,
    what: &str,
    mut done: impl FnMut(&mut AppHarness) -> bool,
) -> Duration {
    let start = Instant::now();
    let mut worst = Duration::ZERO;
    loop {
        let t = Instant::now();
        h.kittest().step();
        worst = worst.max(t.elapsed());
        if done(h) {
            return worst;
        }
        assert!(start.elapsed() < Duration::from_secs(60), "{what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// An arm on a revolute about z at the origin.
fn arm(h: &mut AppHarness) -> (OccurrenceId, FeatureId) {
    let o = part(h, "Arm", Transform::IDENTITY, 30.0, 0.0);
    let j = add_joint(h, revolute(o, 0.0, vec![], 0.0));
    (o, j)
}

// ---- Done-when 3 ------------------------------------------------------------------------------

#[test]
fn dw3_drive_joints_sets_45_degrees_exactly_in_one_pending_move() {
    let mut h = harness();
    let (o, j) = arm(&mut h);
    let depth = undo_depth(&h);
    let eval = Arc::clone(h.document().evaluated());

    h.run_command(DRIVE_CMD);
    h.drive_until_idle();
    assert_eq!(
        with_tool(&mut h, |t: &mut DriveJointsTool| t.joint()),
        Some(j),
        "the only joint is picked"
    );
    type_into(&mut h, "Rotation", "45 deg");
    let shown = with_tool(&mut h, |t: &mut DriveJointsTool| {
        t.placements().unwrap().local(o).unwrap()
    });
    assert!(shown.abs_diff_eq(Transform::from_rotation_z(FRAC_PI_4), 1e-12));
    assert!(
        Arc::ptr_eq(&eval, h.document().evaluated()),
        "the preview does not recompute"
    );
    assert_eq!(undo_depth(&h), depth);

    click_button(&mut h, "OK");
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, commands) = last_entry(&h);
    assert_eq!(label, DRIVE_LABEL);
    let [
        Command::SetPendingPositions {
            moves,
            joint_states,
        },
    ] = commands.as_slice()
    else {
        panic!("{commands:?}");
    };
    assert_eq!(moves.len(), 1);
    assert_eq!(moves[0].0, o);
    let state = &joint_states.iter().find(|(f, _)| *f == j).unwrap().1;
    assert_eq!(state.values, vec![(ValueSel::Rotation, FRAC_PI_4)], "exact");
    assert_eq!(value(&h, j, ValueSel::Rotation), FRAC_PI_4);
    assert!(local(&h, o).abs_diff_eq(Transform::from_rotation_z(FRAC_PI_4), 1e-12));
    assert!(design(&h).has_pending_positions());

    undo(&mut h);
    assert!(!design(&h).has_pending_positions());
    assert_eq!(local(&h, o), Transform::IDENTITY);
}

#[test]
fn dw3_use_this_frame_commits_one_pending_move_for_that_frame() {
    let mut h = harness();
    let m = four_bar(&mut h);
    let depth = undo_depth(&h);

    h.run_command(MOTION_STUDY_CMD);
    h.drive_until_idle();
    look_down(&mut h, Point3::new(35.0, 10.0, 0.0), 200.0);
    click_glyph(&mut h, m.joints[0]);
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        assert_eq!(t.study().tracks.len(), 1, "the click added the crank joint");
        t.set_steps(360);
        t.set_point(0, 0.0, "0 deg");
        t.set_point(0, 360.0, "360 deg");
    });
    h.drive_until_idle();
    with_tool(&mut h, |t: &mut MotionStudyTool| t.set_step(90));
    h.drive_until_idle();
    let frame = with_tool(&mut h, |t: &mut MotionStudyTool| {
        let p = t.playback().expect("computed");
        assert_eq!(p.frames.len(), 361);
        assert!(p.stops.is_empty(), "{:?}", p.stops);
        Arc::clone(&p.frames[90])
    });
    assert_eq!(undo_depth(&h), depth, "playing changes nothing");

    click_button(&mut h, study_labels::USE_FRAME);
    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, commands) = last_entry(&h);
    assert_eq!(label, USE_FRAME_LABEL);
    let [
        Command::SetPendingPositions {
            moves,
            joint_states,
        },
    ] = commands.as_slice()
    else {
        panic!("{commands:?}");
    };
    assert_eq!(moves.len(), 3, "crank, coupler and rocker");
    let state = &joint_states
        .iter()
        .find(|(f, _)| *f == m.joints[0])
        .unwrap()
        .1;
    assert_eq!(state.values, vec![(ValueSel::Rotation, FRAC_PI_2)], "exact");
    for (o, want) in m.occ.iter().zip(four_bar_locals(FRAC_PI_2)) {
        let stored = moves.iter().find(|(id, _)| id == o).unwrap().1;
        assert_eq!(Some(stored), frame.local(*o), "the shown frame");
        assert!(stored.abs_diff_eq(want, 1e-9));
        assert!(local(&h, *o).abs_diff_eq(stored, 1e-12), "evaluated there");
    }

    // The dialog is still open, its frames start from the new place and the same frame has
    // nothing left to move.
    assert_eq!(h.app().active_tool(), Some(MOTION_STUDY_CMD));
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        assert!(t.playback().is_some());
        assert_eq!(
            t.use_frame_problem(),
            Some("The components are already there")
        );
    });
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), depth + 2, "the study is its own undo entry");
    assert_eq!(studies(design(&h)).len(), 1);
    assert!(
        dangle(angle_z(&local(&h, m.occ[0])), FRAC_PI_2).abs() < 1e-12,
        "the used frame stays"
    );
    undo(&mut h);
    undo(&mut h);
    assert!(!design(&h).has_pending_positions());
    assert!(studies(design(&h)).is_empty());
}

// ---- Drive Joints -----------------------------------------------------------------------------

#[test]
fn a_drive_stops_at_a_limit_says_why_and_cancel_puts_the_parts_back() {
    let mut h = harness();
    let o = part(&mut h, "Arm", Transform::IDENTITY, 30.0, 0.0);
    let mut f = revolute(o, 0.0, vec![], 0.0);
    f.limits = vec![(
        ValueSel::Rotation,
        LimitSpec {
            min: Some(expr("0 deg")),
            max: Some(expr("90 deg")),
            rest: None,
        },
    )];
    let j = add_joint(&mut h, f);
    let depth = undo_depth(&h);
    h.run_command(DRIVE_CMD);
    h.drive_until_idle();
    type_into(&mut h, "Rotation", "120 deg");
    with_tool(&mut h, |t: &mut DriveJointsTool| {
        assert_eq!(t.stopped(), Some(&Stop::Limit(j, ValueSel::Rotation)));
    });
    assert!(has_text(&mut h, "reached its maximum rotation (90 deg)"));
    assert!(shown(&h, o).abs_diff_eq(Transform::from_rotation_z(FRAC_PI_2), 1e-12));
    h.app_mut().finish_tool(FinishReason::Cancel);
    h.drive_until_idle();
    assert_eq!(undo_depth(&h), depth);
    assert_eq!(local(&h, o), Transform::IDENTITY);
    assert_eq!(shown(&h, o), Transform::IDENTITY);
}

#[test]
fn a_long_drive_is_a_job_that_can_be_stopped() {
    let mut h = harness();
    let m = four_bar(&mut h);
    let depth = undo_depth(&h);
    h.run_command(DRIVE_CMD);
    h.drive_until_idle();
    look_down(&mut h, Point3::new(35.0, 10.0, 0.0), 200.0);
    click_glyph(&mut h, m.joints[0]);

    // Ten turns: in the background, and the turns are counted.
    type_into(&mut h, "Rotation", "3600 deg + 45 deg");
    with_tool(&mut h, |t: &mut DriveJointsTool| {
        assert!(!t.busy());
        assert_eq!(t.stopped(), None);
    });

    // Far too many: the dialog shows a bar and a stop button, frames stay short, OK waits.
    type_only(&mut h, "Rotation", "36000000 deg");
    let worst = step_until(&mut h, "no stop button", |h| {
        h.kittest()
            .query_by_role_and_label(Role::Button, link_labels::STOP_JOB)
            .is_some()
    });
    eprintln!("ASM-06 long drive: longest UI frame {worst:?}");
    assert!(worst < Duration::from_millis(100), "{worst:?}");
    assert!(with_tool(&mut h, |t: &mut DriveJointsTool| t.busy()));
    h.kittest()
        .get_by_role_and_label(Role::Button, link_labels::STOP_JOB)
        .click();
    settle(&mut h);
    assert!(!with_tool(&mut h, |t: &mut DriveJointsTool| t.busy()));
    assert!(has_text(&mut h, "The drive was stopped"));

    type_into(&mut h, "Rotation", "3645 deg");
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), depth + 1);
    let want = 3645.0 * PI / 180.0;
    assert!((value(&h, m.joints[0], ValueSel::Rotation) - want).abs() < 1e-12);
    for (o, want) in m.occ.iter().zip(four_bar_locals(FRAC_PI_4)) {
        assert!(local(&h, *o).abs_diff_eq(want, 1e-9));
    }
}

// ---- Motion Link ------------------------------------------------------------------------------

/// Two arms on revolutes at x = 0 and x = 50.
fn two_arms(h: &mut AppHarness) -> ([OccurrenceId; 2], [FeatureId; 2]) {
    let a = part(h, "Gear A", Transform::IDENTITY, 20.0, 0.0);
    let b = part(
        h,
        "Gear B",
        Transform::from_translation(Vec3::new(50.0, 0.0, 0.0)),
        20.0,
        0.0,
    );
    let ja = add_joint(h, revolute(a, 0.0, vec![], 0.0));
    let jb = add_joint(h, revolute(b, 0.0, vec![], 50.0));
    ([a, b], [ja, jb])
}

#[test]
fn a_motion_link_is_made_from_two_glyph_clicks_previewed_and_edited() {
    let mut h = harness();
    let ([_, b], [ja, jb]) = two_arms(&mut h);
    look_down(&mut h, Point3::new(25.0, 0.0, 0.0), 200.0);
    let depth = undo_depth(&h);
    h.run_command(MOTION_LINK_CMD);
    h.drive_until_idle();
    assert!(
        has_text(&mut h, "Select two joints"),
        "OK says what is missing"
    );
    click_glyph(&mut h, ja);
    click_glyph(&mut h, jb);
    with_tool(&mut h, |t: &mut MotionLinkTool| {
        assert_eq!(t.picked(0), Some((ja, ValueSel::Rotation)));
        assert_eq!(t.picked(1), Some((jb, ValueSel::Rotation)));
    });
    type_into(&mut h, link_labels::AMOUNT[1], "180 deg");

    // Animate: frames show the linked motion, nothing is recomputed or committed.
    let eval = Arc::clone(h.document().evaluated());
    click_playing(&mut h, "Animate");
    let mut turned = 0.0f64;
    step_until(&mut h, "the second gear does not turn", |h| {
        let p = with_tool(h, |t: &mut MotionLinkTool| t.preview_placements().cloned());
        if let Some(p) = p {
            let a = angle_z(&p.local(design(h).occurrences().next().unwrap().0).unwrap());
            let b = angle_z(&p.local(b).unwrap());
            assert!(dangle(a, 2.0 * b).abs() < 1e-9, "linked 2:1");
            turned = turned.max(b.abs());
        }
        turned > 0.1
    });
    assert!(Arc::ptr_eq(&eval, h.document().evaluated()));
    click_playing(&mut h, "Stop");
    h.drive_until_idle();
    assert_eq!(shown(&h, b), local(&h, b), "the parts go back");

    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), depth + 1);
    let node = design(&h).timeline().nodes().last().unwrap().clone();
    assert_eq!(node.feature.kind(), MOTION_LINK_KIND);
    assert_eq!(
        h.document().evaluated().asm_dof(),
        &[(design(&h).root(), 1)]
    );
    assert_eq!(local(&h, b).translation, Vec3::new(50.0, 0.0, 0.0));

    // Driving one joint turns the other.
    drive(&mut h, ja, "90 deg");
    assert!((value(&h, jb, ValueSel::Rotation) - FRAC_PI_4).abs() < 1e-12);
    undo(&mut h);

    // Edit: Reverse. The captured values stay.
    let before = node
        .feature
        .downcast_ref::<MotionLinkFeature>()
        .unwrap()
        .clone();
    h.app_mut().edit_feature(node.id);
    h.drive_until_idle();
    assert_eq!(
        with_tool(&mut h, |t: &mut MotionLinkTool| t.picked(1)),
        Some((jb, ValueSel::Rotation)),
        "the link's own editor"
    );
    let n = undo_depth(&h);
    h.kittest().get_by_label(link_labels::REVERSE).click();
    h.drive_until_idle();
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), n + 1);
    let (_, now) = design(&h).timeline().node(node.id).unwrap();
    let now = now
        .feature
        .downcast_ref::<MotionLinkFeature>()
        .unwrap()
        .clone();
    assert!(now.reverse && !before.reverse);
    assert_eq!((now.v_a0, now.v_b0), (before.v_a0, before.v_b0));
    drive(&mut h, ja, "90 deg");
    assert!((value(&h, jb, ValueSel::Rotation) + FRAC_PI_4).abs() < 1e-12);
}

/// Clicks a button and steps once or twice (an animation never gets idle).
fn click_playing(h: &mut AppHarness, label: &str) {
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.kittest().run_steps(3);
}

/// Drive Joints: `j`'s rotation to `text`, OK.
fn drive(h: &mut AppHarness, j: FeatureId, text: &str) {
    h.run_command(DRIVE_CMD);
    h.drive_until_idle();
    click_glyph(h, j);
    type_into(h, "Rotation", text);
    click_button(h, "OK");
}

#[test]
fn one_cylindrical_joint_links_to_itself_as_a_screw() {
    let mut h = harness();
    let nut = part(&mut h, "Nut", Transform::IDENTITY, 10.0, 0.0);
    let j = add_joint(
        &mut h,
        JointFeature::new(
            JointKind::Cylindrical,
            origin(vec![nut], 0.0, true),
            origin(vec![], 0.0, false),
        ),
    );
    h.run_command(MOTION_LINK_CMD);
    h.drive_until_idle();
    with_tool(&mut h, |t: &mut MotionLinkTool| {
        t.set_joint(0, j);
        t.set_joint(1, j);
        let (a, b) = (t.picked(0).unwrap(), t.picked(1).unwrap());
        assert_eq!((a.0, b.0), (j, j));
        assert_ne!(a.1, b.1, "its other motion");
        let slide = usize::from(a.1.is_angle());
        t.set_amount(slide, "1.5 mm");
    });
    h.drive_until_idle();
    click_button(&mut h, "OK");
    let depth = undo_depth(&h);
    drive(&mut h, j, "720 deg");
    assert_eq!(undo_depth(&h), depth + 1);
    assert!((value(&h, j, ValueSel::Rotation) - 2.0 * TAU).abs() < 1e-12);
    assert!((value(&h, j, ValueSel::Slide).abs() - 3.0).abs() < 1e-9);

    // Either value drives: the last one set, the other follows and its field shows it.
    h.run_command(DRIVE_CMD);
    h.drive_until_idle();
    type_into(&mut h, "Rotation", "360 deg");
    type_into(&mut h, "Slide", "0 mm");
    with_tool(&mut h, |t: &mut DriveJointsTool| {
        assert_eq!(t.stopped(), None);
        assert_eq!(t.field_text(ValueSel::Rotation), Some("0 deg"));
    });
    click_button(&mut h, "OK");
    assert!(value(&h, j, ValueSel::Rotation).abs() < 1e-9);
}

// ---- Motion Study -----------------------------------------------------------------------------

/// Opens the tool with a track 0 → 360° over `steps` on `j`.
fn open_study(h: &mut AppHarness, j: FeatureId, steps: u32) {
    h.run_command(MOTION_STUDY_CMD);
    h.drive_until_idle();
    look_down(h, Point3::new(35.0, 10.0, 0.0), 200.0);
    click_glyph(h, j);
    with_tool(h, |t: &mut MotionStudyTool| {
        t.set_steps(steps);
        t.set_point(0, f64::from(steps), "360 deg");
    });
}

#[test]
fn the_player_plays_pauses_and_stops_at_the_end() {
    let mut h = harness();
    let m = four_bar(&mut h);
    open_study(&mut h, m.joints[0], 20);
    h.drive_until_idle();
    let eval = Arc::clone(h.document().evaluated());
    click_playing(&mut h, study_labels::PLAY);
    let mut seen = std::collections::BTreeSet::new();
    step_until(&mut h, "the player does not stop", |h| {
        let (step, playing) = with_tool(h, |t: &mut MotionStudyTool| (t.step(), t.playing()));
        seen.insert(step);
        let a = angle_z(&shown(h, m.occ[0]));
        assert!(
            (0..=20).any(|s| dangle(a, f64::from(s) * TAU / 20.0).abs() < 1e-9),
            "only computed frames are shown"
        );
        !playing
    });
    assert!(seen.len() > 5, "{seen:?}");
    assert_eq!(with_tool(&mut h, |t: &mut MotionStudyTool| t.step()), 20);
    assert!(Arc::ptr_eq(&eval, h.document().evaluated()), "no recompute");

    // Loop goes on past the end; Pause stops it.
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        t.set_loop_mode(LoopMode::Loop)
    });
    click_playing(&mut h, study_labels::PLAY);
    let mut wrapped = (false, false);
    step_until(&mut h, "no second round", |h| {
        let s = with_tool(h, |t: &mut MotionStudyTool| t.step());
        wrapped.0 |= s > 10;
        wrapped.1 |= wrapped.0 && s < 10;
        wrapped.1
    });
    click_playing(&mut h, study_labels::PAUSE);
    h.drive_until_idle();
    assert!(!with_tool(&mut h, |t: &mut MotionStudyTool| t.playing()));

    // Cancel: nothing saved, the parts are back.
    click_button(&mut h, "Cancel");
    assert!(studies(design(&h)).is_empty());
    assert_eq!(shown(&h, m.occ[0]), local(&h, m.occ[0]));
}

#[test]
fn a_long_study_shows_progress_never_blocks_a_frame_and_can_be_stopped() {
    let mut h = harness();
    let m = four_bar(&mut h);
    open_study(&mut h, m.joints[0], 10_000);
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        t.set_point(0, 10_000.0, "36000000 deg");
    });
    let worst = step_until(&mut h, "no stop button", |h| {
        h.kittest()
            .query_by_role_and_label(Role::Button, link_labels::STOP_JOB)
            .is_some()
    });
    eprintln!("ASM-06 long study: longest UI frame {worst:?}");
    assert!(worst < Duration::from_millis(100), "{worst:?}");
    assert_eq!(
        with_tool(&mut h, |t: &mut MotionStudyTool| t.use_frame_problem()),
        Some("The motion is being computed")
    );
    h.kittest()
        .get_by_role_and_label(Role::Button, link_labels::STOP_JOB)
        .click();
    settle(&mut h);
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        assert!(!t.busy());
        assert!(t.playback().is_none());
    });
    assert!(has_text(&mut h, "Play computes the motion again"));
    // A change computes again.
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        t.set_point(0, 10_000.0, "360 deg");
        t.set_steps(10_000);
    });
    let t0 = Instant::now();
    let worst = step_until(&mut h, "not computed", |h| {
        with_tool(h, |t: &mut MotionStudyTool| t.playback().is_some())
    });
    eprintln!(
        "ASM-06 10 000 steps of the 4-bar: {:?}, longest UI frame {worst:?}",
        t0.elapsed()
    );
    assert!(worst < Duration::from_millis(100), "{worst:?}");
}

#[test]
fn a_study_is_saved_listed_renamed_edited_and_deleted_one_undo_step_each() {
    let mut h = harness();
    let m = four_bar(&mut h);
    let get = |h: &AppHarness| -> Option<MotionStudy> {
        studies(design(h))
            .into_iter()
            .next()
            .map(|(_, s)| s.unwrap())
    };
    open_study(&mut h, m.joints[0], 36);
    h.drive_until_idle();
    let n = undo_depth(&h);
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), n + 1);
    let saved = get(&h).unwrap();
    assert_eq!((saved.name.as_str(), saved.steps), ("Motion Study 1", 36));
    assert_eq!(saved.tracks[0].keys.len(), 2);
    assert!(!design(&h).has_pending_positions(), "saving moves nothing");
    click_button(&mut h, "Expand Motion Studies");

    h.kittest()
        .get_by_role_and_label(Role::Label, "Motion Study 1")
        .click_secondary();
    h.drive_until_idle();
    click_menu(&mut h, "Rename");
    h.kittest()
        .get_by_role(Role::TextInput)
        .type_text("Full turn");
    h.kittest().run_steps(2);
    h.kittest().key_press(egui::Key::Enter);
    h.drive_until_idle();
    assert_eq!(undo_depth(&h), n + 2);
    assert_eq!(get(&h).unwrap().name, "Full turn");

    h.kittest()
        .get_by_role_and_label(Role::Label, "Full turn")
        .click_secondary();
    h.drive_until_idle();
    click_menu(&mut h, study_labels::EDIT);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(MOTION_STUDY_CMD));
    assert_eq!(
        with_tool(&mut h, |t: &mut MotionStudyTool| t.study()),
        get(&h).unwrap()
    );
    type_into(&mut h, "Joint1 Rotation point 2", "180 deg");
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), n + 3);
    let now = get(&h).unwrap();
    assert_eq!(now.name, "Full turn");
    assert_eq!(now.tracks[0].keys[1].1, expr("180 deg"));
    undo(&mut h);
    assert_eq!(get(&h).unwrap().tracks[0].keys[1].1, expr("360 deg"));

    // OK without a change commits nothing.
    let n = undo_depth(&h);
    h.kittest()
        .get_by_role_and_label(Role::Label, "Full turn")
        .click_secondary();
    h.drive_until_idle();
    click_menu(&mut h, study_labels::EDIT);
    h.drive_until_idle();
    click_button(&mut h, "OK");
    assert_eq!(undo_depth(&h), n);

    h.kittest()
        .get_by_role_and_label(Role::Label, "Full turn")
        .click_secondary();
    h.drive_until_idle();
    click_menu(&mut h, "Delete");
    h.drive_until_idle();
    assert!(get(&h).is_none());
    assert!(!has_text(&mut h, "Motion Studies"));
    undo(&mut h);
    assert_eq!(get(&h).unwrap().name, "Full turn");
}

fn click_menu(h: &mut AppHarness, label: &str) {
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.kittest().run_steps(3);
}

#[test]
fn bad_points_disable_ok_and_say_why() {
    let mut h = harness();
    let (_, j) = arm(&mut h);
    h.run_command(MOTION_STUDY_CMD);
    h.drive_until_idle();
    let ok_disabled = |h: &mut AppHarness| {
        h.kittest()
            .get_by_role_and_label(Role::Button, "OK")
            .accesskit_node()
            .is_disabled()
    };
    assert!(ok_disabled(&mut h));
    assert!(has_text(&mut h, "Add a joint"));
    look_down(&mut h, Point3::new(15.0, 0.0, 0.0), 150.0);
    click_glyph(&mut h, j);
    assert!(!ok_disabled(&mut h));
    type_into(&mut h, "Joint1 Rotation point 1", "12 mm");
    assert!(ok_disabled(&mut h));
    type_into(&mut h, "Joint1 Rotation point 1", "12 deg");
    assert!(!ok_disabled(&mut h));
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        t.set_point(0, 500.0, "1 deg")
    });
    settle(&mut h);
    assert!(ok_disabled(&mut h));
    assert!(has_text(&mut h, "outside the steps 0 to 100"));
    with_tool(&mut h, |t: &mut MotionStudyTool| {
        assert_eq!(t.study().tracks[0].keys[1].0, 500.0, "kept as it is");
        t.set_steps(500);
    });
    settle(&mut h);
    assert!(!ok_disabled(&mut h));
}

#[test]
fn the_commands_need_a_joint_that_can_move() {
    let mut h = harness();
    for c in [MOTION_LINK_CMD, DRIVE_CMD, MOTION_STUDY_CMD] {
        h.run_command(c);
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), None, "{c:?}");
    }
}
