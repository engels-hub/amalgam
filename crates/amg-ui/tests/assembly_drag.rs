//! ASM-12: joint-aware drag in the viewport (`amg_ui::assembly::drag`) in the real app
//! (`AppHarness`, kittest, CPU scene backend and pick service).
//!
//! The mechanisms are built from real `assembly.joint` features (origins at component origins
//! with offsets, no kernel needed) and thin mesh bars to grab. Done-when coverage:
//! 1. `dw1_dragging_the_coupler_moves_crank_and_rocker_and_commits_one_pending_move` (pointer
//!    drag, pending command, Capture Position, Revert) and
//!    `dw1_a_scripted_coupler_drag_follows_the_asm04_golden` (`tests/golden/asm/four_bar.json`)
//! 2. `dw2_a_revolute_limited_to_0_90_stops_at_90_and_the_status_bar_says_why`
//! 3. `dw3_a_joint_with_a_rest_value_returns_to_it_on_release`
//! 4. `dw1_…` counts evaluated-state swaps per drag frame (0) and times `amg_ui.frame`;
//!    `dw4_frame_time_while_dragging_the_four_bar` repeats it over 120 frames. The < 16 ms
//!    assertion runs under `AMG_STRICT_TIMING=1`; the numbers are always printed.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "test code"
)]

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_doc::joints::{JointKind, Stop, ValueSel};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, CapturePositionFeature, Command, Dependency, Design,
    Expr, ExprSrc, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, OccurrenceId,
    Placements, RecomputeCtx, register_feature,
};
use amg_features::assembly::{JointFeature, JointOrigin, LimitSpec, OriginAt};
use amg_mesh::IndexedMesh;
use amg_render::{Camera, Projection};
use amg_ui::CommitBatch;
use amg_ui::assembly::{
    AssemblyLayer, DRAG_CMD, DRAG_LABEL, DragTool, JointGlyph, position_labels,
};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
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

register_feature!(Bar, "uitest.asm12_bar", version = 1);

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
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI {
        d - std::f64::consts::TAU
    } else {
        d
    }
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

fn drag_tool(h: &mut AppHarness) -> &mut DragTool {
    h.app_mut()
        .active_tool_as::<DragTool>()
        .expect("the drag tool is active")
}

fn click_button(h: &mut AppHarness, label: &str) {
    h.kittest()
        .get_by_role_and_label(Role::Button, label)
        .click();
    h.drive_until_idle();
}

/// Records how long each `amg_ui.frame` span was entered (the UI thread's frame time).
#[derive(Clone, Default)]
struct FrameTimes(Arc<Mutex<Vec<Duration>>>);

struct Entered(Instant);

impl<S> tracing_subscriber::Layer<S> for FrameTimes
where
    S: tracing::Subscriber + for<'a> tracing_subscriber::registry::LookupSpan<'a>,
{
    fn on_enter(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && span.name() == "amg_ui.frame"
        {
            span.extensions_mut().replace(Entered(Instant::now()));
        }
    }

    fn on_exit(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && let Some(Entered(t)) = span.extensions().get::<Entered>()
        {
            self.0.lock().unwrap().push(t.elapsed());
        }
    }
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

/// What a pointer drag saw frame by frame.
#[derive(Debug, Default)]
struct DragRun {
    /// Frames in which the evaluated state was replaced (a recompute landed).
    recomputes: u32,
    /// `amg_ui.frame` times of the pointer-move frames.
    frame_times: Vec<Duration>,
}

/// Hovers `from` until the hover answer is there, presses, moves the pointer to `to` in
/// `steps` frames (one move per frame) and stops before the release. Counts evaluated-state
/// swaps and times every frame.
fn press_and_move(h: &mut AppHarness, from: egui::Pos2, to: egui::Pos2, steps: u32) -> DragRun {
    use tracing_subscriber::layer::SubscriberExt as _;

    h.hover_at(from);
    h.drive_until_idle();
    assert!(h.app().hover().is_some(), "something is under the pointer");
    h.button(
        from,
        egui::PointerButton::Primary,
        true,
        egui::Modifiers::NONE,
    );
    let mut run = DragRun::default();
    let mut eval = Arc::clone(h.document().evaluated());
    let times = FrameTimes::default();
    let subscriber = tracing_subscriber::registry().with(times.clone());
    let guard = tracing::subscriber::set_default(subscriber);
    for i in 1..=steps {
        #[allow(clippy::cast_precision_loss, reason = "small step counts")]
        let t = i as f32 / steps as f32;
        h.kittest()
            .event(egui::Event::PointerMoved(from + (to - from) * t));
        h.kittest().step();
        let now = h.document().evaluated();
        if !Arc::ptr_eq(now, &eval) {
            run.recomputes += 1;
            eval = Arc::clone(now);
        }
    }
    drop(guard);
    run.frame_times = times.0.lock().unwrap().clone();
    run
}

fn release(h: &mut AppHarness, at: egui::Pos2) {
    h.button(
        at,
        egui::PointerButton::Primary,
        false,
        egui::Modifiers::NONE,
    );
    h.drive_until_idle();
}

fn report_times(what: &str, mut t: Vec<Duration>) {
    t.sort();
    let max = *t.last().unwrap();
    let p50 = t[t.len() / 2];
    let p95 = t[(t.len() * 95).div_ceil(100) - 1];
    let over = t.iter().filter(|d| **d > Duration::from_millis(16)).count();
    eprintln!(
        "ASM-12 {what}: {} frames, amg_ui.frame p50 {p50:?}, p95 {p95:?}, max {max:?}, {over} over 16 ms",
        t.len()
    );
    if strict_timing() {
        assert!(max < Duration::from_millis(16), "max frame {max:?}");
    }
}

fn assert_four_bar_consistent(p: &Placements, fb: &FourBar, what: &str) -> f64 {
    let [crank, coupler, rocker] = fb.occ;
    let th = angle_z(&p.local(crank).unwrap());
    let want = four_bar_locals(th);
    let mut worst = 0.0f64;
    for (o, w) in [crank, coupler, rocker].iter().zip(want) {
        let got = p.local(*o).unwrap();
        let e = (got.translation - w.translation)
            .length()
            .max(dangle(angle_z(&got), angle_z(&w)).abs());
        worst = worst.max(e);
        assert!(e < 1e-9, "{what}: {o} off by {e:e} at crank {th}");
    }
    worst
}

fn golden_four_bar() -> Vec<Vec<f64>> {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/golden/asm/four_bar.json");
    let text = std::fs::read_to_string(&path).unwrap();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    serde_json::from_value(v["rows"].clone()).unwrap()
}

// ---- Done-when 1 (and 4) ----------------------------------------------------------------------

/// A pointer drag of the coupler: the crank and the rocker follow consistently (closed form
/// within 1e-9) in every frame without a recompute; the release is one `SetPendingPositions`
/// with the three moved occurrences and the four joint states; Capture Position stores the
/// same values; Revert puts the mechanism back.
#[test]
fn dw1_dragging_the_coupler_moves_crank_and_rocker_and_commits_one_pending_move() {
    let mut h = harness();
    let fb = four_bar(&mut h);
    let [crank, coupler, rocker] = fb.occ;
    look_down(&mut h, Point3::new(35.0, 20.0, 0.0), 300.0);
    let before: Vec<Transform> = fb.occ.iter().map(|o| local(&h, *o)).collect();

    // Grab the coupler's middle on its top face; pull it to where it is at crank 60°.
    let top = COUPLER_Z + 1.0;
    let grab_local = Vec3::new(COUPLER / 2.0, 0.0, top);
    let grab = local(&h, coupler).transform_point3(grab_local);
    let at60 = four_bar_locals(60f64.to_radians())[1].transform_point3(grab_local);
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(at60);
    let depth = undo_depth(&h);
    let run = press_and_move(&mut h, from, to, 30);

    assert_eq!(h.app().active_tool(), Some(DRAG_CMD), "the drag took over");
    let (frames, moving, path, p, dof_glyphs) = {
        let t = drag_tool(&mut h);
        (
            t.frames(),
            t.moving().to_vec(),
            t.path().to_vec(),
            Arc::clone(t.placements().expect("a frame")),
            t.dof_glyphs(),
        )
    };
    assert_eq!(path, vec![coupler]);
    assert_eq!(moving, vec![crank, coupler, rocker]);
    assert!(frames >= 20, "one solve per pointer move: {frames}");
    assert_eq!(run.recomputes, 0, "no recompute during the drag");
    assert_eq!(undo_depth(&h), depth, "nothing committed while dragging");
    let worst = assert_four_bar_consistent(&p, &fb, "drag frame");
    let th = angle_z(&p.local(crank).unwrap());
    assert!(
        (th - 60f64.to_radians()).abs() < 2f64.to_radians(),
        "the crank followed the pointer to about 60°: {}°",
        th.to_degrees()
    );
    eprintln!(
        "ASM-12 DW1: {frames} drag frames, {} recomputes, crank at {:.3}°, worst closed-form error {worst:e}",
        run.recomputes,
        th.to_degrees()
    );
    report_times("DW1 coupler drag", run.frame_times);
    // DOF arrows on the four dragged joints (two per free rotation), and the glyphs follow.
    assert_eq!(dof_glyphs.len(), 4);
    assert!(dof_glyphs.iter().all(|(_, stopped)| stopped.is_none()));
    // The tool's DOF arrows, then the layer's four glyphs.
    assert_eq!(
        h.app().tool_overlays().primitive_count(),
        4 * JointGlyph::dof_primitives(JointKind::Revolute)
            + 4 * JointGlyph::primitives(JointKind::Revolute)
    );
    // The layers run in the frame's logic pass, before that frame's pointer input: one more
    // frame (button still held, pointer still) and the glyphs show the newest drag frame.
    h.kittest().step();
    let crank_tip = p.world(&[crank]).unwrap().transform_point3(Vec3::X * CRANK);
    let glyphs = h
        .app()
        .doc_layer::<AssemblyLayer>()
        .unwrap()
        .joint_glyphs()
        .to_vec();
    let j2 = glyphs.iter().find(|g| g.feature == fb.joints[1]).unwrap();
    assert!(
        j2.frame.translation.distance(crank_tip) < 1e-9,
        "the crank–coupler glyph follows the drag"
    );

    // Release: one pending move.
    release(&mut h, to);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let (label, commands) = last_entry(&h);
    assert_eq!(label, DRAG_LABEL);
    let [
        Command::SetPendingPositions {
            moves,
            joint_states,
        },
    ] = commands.as_slice()
    else {
        panic!("{commands:?}")
    };
    let moved: Vec<OccurrenceId> = moves.iter().map(|(o, _)| *o).collect();
    assert_eq!(
        moved,
        vec![crank, coupler, rocker],
        "every moved occurrence"
    );
    let states: Vec<FeatureId> = joint_states.iter().map(|(f, _)| *f).collect();
    assert_eq!(states, fb.joints.to_vec(), "every joint state");
    for (o, t) in moves {
        assert!(t.abs_diff_eq(p.local(*o).unwrap(), 1e-12), "{o}");
    }
    // The evaluation lands where the drag left it.
    for o in fb.occ {
        assert!(local(&h, o).abs_diff_eq(p.local(o).unwrap(), 1e-9), "{o}");
    }
    let crank_state = joint_states[0].1.values[0].1;
    assert!(
        (dangle(crank_state, th)).abs() < 1e-9,
        "the crank state is its angle"
    );

    // Capture Position stores the same values.
    let pending: Vec<(OccurrenceId, Transform)> = design(&h).pending_positions().moves().collect();
    let pending_states: Vec<(FeatureId, amg_doc::joints::JointState)> = design(&h)
        .pending_positions()
        .joint_states()
        .map(|(f, s)| (f, s.clone()))
        .collect();
    assert_eq!(pending.len(), 3);
    click_button(&mut h, position_labels::CAPTURE);
    assert!(!design(&h).has_pending_positions());
    let node = design(&h).timeline().nodes().last().unwrap();
    let cap = node
        .feature
        .downcast_ref::<CapturePositionFeature>()
        .expect("a capture node");
    let mut worst_capture = 0.0f64;
    for (o, t) in &pending {
        let (_, c) = cap.moves.iter().find(|(x, _)| x == o).expect("captured");
        let e = t
            .to_cols_array()
            .iter()
            .zip(c.to_cols_array())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        worst_capture = worst_capture.max(e);
        assert!(e < 1e-12, "{o}: captured {c:?} vs pending {t:?}");
    }
    for (f, s) in &pending_states {
        let (_, c) = cap
            .joint_states
            .iter()
            .find(|(x, _)| x == f)
            .expect("state captured");
        for ((sa, va), (sb, vb)) in s.values.iter().zip(&c.values) {
            assert_eq!(sa, sb);
            worst_capture = worst_capture.max((va - vb).abs());
            assert!((va - vb).abs() < 1e-12, "{f}: {va} vs {vb}");
        }
    }
    eprintln!("ASM-12 DW1: capture vs pending worst difference {worst_capture:e}");

    // Undo the capture (pending again), then Revert: back to the pre-drag placements.
    let id = h.app().active_document().id;
    h.app_mut().request_undo(id);
    h.drive_until_idle();
    assert!(design(&h).has_pending_positions());
    click_button(&mut h, position_labels::REVERT);
    assert!(!design(&h).has_pending_positions());
    let mut worst_revert = 0.0f64;
    for (o, b) in fb.occ.iter().zip(&before) {
        let now = local(&h, *o);
        let e = now
            .to_cols_array()
            .iter()
            .zip(b.to_cols_array())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        worst_revert = worst_revert.max(e);
        assert!(e < 1e-12, "{o}: reverted {now:?} vs {b:?}");
    }
    eprintln!("ASM-12 DW1: revert vs pre-drag worst difference {worst_revert:e}");
}

/// The same mechanism dragged by the coupler through a full crank turn in 1° steps with exact
/// world targets: at every 10° the rocker matches `tests/golden/asm/four_bar.json` (ASM-04,
/// branch +1) within 1e-9 rad, and every frame matches the closed form.
#[test]
fn dw1_a_scripted_coupler_drag_follows_the_asm04_golden() {
    let mut h = harness();
    let fb = four_bar(&mut h);
    let [crank, coupler, rocker] = fb.occ;
    look_down(&mut h, Point3::new(35.0, 20.0, 0.0), 300.0);
    let grab = local(&h, coupler).transform_point3(Vec3::new(30.0, 0.0, COUPLER_Z + 1.0));
    let from = h.world_to_screen(grab);
    let to = from + egui::vec2(6.0, 0.0);
    let _ = press_and_move(&mut h, from, to, 2);
    // The grabbed point in the coupler's space, as the drag tool holds it.
    let grab_world = drag_tool(&mut h).grab_point();
    let grab_local = four_bar_locals(0.0)[1]
        .inverse()
        .transform_point3(grab_world);
    let golden = golden_four_bar();
    let mut worst_golden = 0.0f64;
    let mut worst_frame = 0.0f64;
    let mut checked = 0;
    let mut times = Vec::new();
    for step in 1..=360 {
        let th = f64::from(step).to_radians();
        let target = four_bar_locals(th)[1].transform_point3(grab_local);
        let t0 = Instant::now();
        drag_tool(&mut h).drag_to(target);
        times.push(t0.elapsed());
        let p = Arc::clone(drag_tool(&mut h).placements().unwrap());
        assert!(drag_tool(&mut h).stopped().is_none());
        let crank_err = dangle(angle_z(&p.local(crank).unwrap()), th).abs();
        assert!(crank_err < 1e-9, "step {step}: crank off by {crank_err:e}");
        worst_frame = worst_frame.max(assert_four_bar_consistent(&p, &fb, "scripted"));
        if step % 10 == 0 && step < 360 {
            let row = golden
                .iter()
                .find(|r| r[0] == 1.0 && (r[1] - th).abs() < 1e-12)
                .expect("a golden row");
            let e = dangle(angle_z(&p.local(rocker).unwrap()), row[2]).abs();
            worst_golden = worst_golden.max(e);
            assert!(e < 1e-9, "θ {step}°: rocker vs golden {e:e}");
            checked += 1;
        }
    }
    times.sort();
    eprintln!(
        "ASM-12 DW1 golden: {checked} golden rows, worst rocker error {worst_golden:e} rad, worst frame error {worst_frame:e}; drag_to p50 {:?}, p95 {:?}",
        times[times.len() / 2],
        times[times.len() * 95 / 100]
    );
    assert_eq!(checked, 35);
    // Esc cancels: nothing committed, the overlay goes.
    let depth = undo_depth(&h);
    h.key(egui::Key::Escape);
    release(&mut h, to);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth);
    assert!(!design(&h).has_pending_positions());
}

// ---- Done-when 2 and 3 ------------------------------------------------------------------------

/// An arm on a revolute to the root at the origin, limited to `min..max` (deg) with an
/// optional rest value.
fn limited_arm(h: &mut AppHarness, rest: Option<&str>) -> (OccurrenceId, FeatureId) {
    let arm = part(h, "Arm", Transform::IDENTITY, 40.0, 0.0);
    let mut j = revolute(arm, 0.0, vec![], 0.0);
    j.limits = vec![(
        ValueSel::Rotation,
        LimitSpec {
            min: Some(expr("0 deg")),
            max: Some(expr("90 deg")),
            rest: rest.map(expr),
        },
    )];
    let f = add_joint(h, j);
    assert!(h.document().evaluated().asm_diagnostics().is_empty());
    look_down(h, Point3::new(0.0, 15.0, 0.0), 250.0);
    (arm, f)
}

/// Pulls the arm's tip (35 mm out, on its top face) toward the angle `deg` without releasing.
fn pull_arm(h: &mut AppHarness, arm: OccurrenceId, deg: f64) -> (egui::Pos2, DragRun) {
    let grab = local(h, arm).transform_point3(Vec3::new(35.0, 0.0, 1.0));
    let a = deg.to_radians();
    let target = Point3::new(35.0 * a.cos(), 35.0 * a.sin(), 1.0);
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(target);
    let run = press_and_move(h, from, to, 30);
    (to, run)
}

#[test]
fn dw2_a_revolute_limited_to_0_90_stops_at_90_and_the_status_bar_says_why() {
    let mut h = harness();
    let (arm, f) = limited_arm(&mut h, None);
    let (to, run) = pull_arm(&mut h, arm, 130.0);
    assert_eq!(run.recomputes, 0);
    let (stopped, p, text, glyphs) = {
        let t = drag_tool(&mut h);
        (
            t.stopped().cloned(),
            Arc::clone(t.placements().unwrap()),
            t.status_text(),
            t.dof_glyphs(),
        )
    };
    assert_eq!(stopped, Some(Stop::Limit(f, ValueSel::Rotation)));
    let angle = angle_z(&p.local(arm).unwrap());
    let err = (angle - 90f64.to_radians()).abs();
    assert!(err < 1e-9, "stopped at 90°: {}°", angle.to_degrees());
    assert_eq!(
        text,
        "Stopped: Joint1 reached its maximum rotation (90 deg)"
    );
    // The status bar shows it, and the stopped value's DOF arrows are red.
    assert!(
        h.kittest().query_all_by_label(&text).next().is_some(),
        "the status bar says why"
    );
    assert_eq!(glyphs.len(), 1);
    assert_eq!(glyphs[0].1, Some(ValueSel::Rotation));
    assert_eq!(
        h.app().tool_overlays().primitive_count(),
        JointGlyph::dof_primitives(JointKind::Revolute)
            + JointGlyph::primitives(JointKind::Revolute),
        "two DOF arrows and the glyph"
    );
    eprintln!(
        "ASM-12 DW2: pulled to 130°, stopped at {:.12}° (error {err:e} rad); status \"{text}\"",
        angle.to_degrees()
    );
    report_times("DW2 limited drag", run.frame_times);
    release(&mut h, to);
    // The release keeps the stop: pending at 90°, the joint state too.
    let pending = design(&h).pending_positions().get(arm).expect("pending");
    assert!((angle_z(&pending) - 90f64.to_radians()).abs() < 1e-9);
    let st = design(&h).joint_state(f).expect("a joint state");
    assert!((st.values[0].1 - 90f64.to_radians()).abs() < 1e-9, "{st:?}");
}

#[test]
fn dw3_a_joint_with_a_rest_value_returns_to_it_on_release() {
    let mut h = harness();
    let (arm, f) = limited_arm(&mut h, Some("30 deg"));
    let (to, _) = pull_arm(&mut h, arm, 60.0);
    let during = angle_z(&drag_tool(&mut h).placements().unwrap().local(arm).unwrap());
    assert!(
        (during - 60f64.to_radians()).abs() < 2f64.to_radians(),
        "followed the pointer: {}°",
        during.to_degrees()
    );
    let depth = undo_depth(&h);
    release(&mut h, to);
    assert_eq!(undo_depth(&h), depth + 1);
    let pending = design(&h).pending_positions().get(arm).expect("pending");
    let rest_err = (angle_z(&pending) - 30f64.to_radians()).abs();
    assert!(rest_err < 1e-9, "rest: {}°", angle_z(&pending).to_degrees());
    let st = design(&h).joint_state(f).expect("a joint state");
    assert!((st.values[0].1 - 30f64.to_radians()).abs() < 1e-9, "{st:?}");
    let shown = angle_z(&local(&h, arm));
    assert!(
        (shown - 30f64.to_radians()).abs() < 1e-9,
        "evaluated at rest"
    );
    eprintln!(
        "ASM-12 DW3: dragged to {:.3}°, released at rest {:.12}° (error {rest_err:e} rad)",
        during.to_degrees(),
        angle_z(&pending).to_degrees()
    );
}

// ---- Done-when 4 ------------------------------------------------------------------------------

#[test]
fn dw4_frame_time_while_dragging_the_four_bar() {
    let mut h = harness();
    let fb = four_bar(&mut h);
    look_down(&mut h, Point3::new(35.0, 20.0, 0.0), 300.0);
    let grab = local(&h, fb.occ[1]).transform_point3(Vec3::new(30.0, 0.0, COUPLER_Z + 1.0));
    let far = four_bar_locals(150f64.to_radians())[1].transform_point3(Vec3::new(
        30.0,
        0.0,
        COUPLER_Z + 1.0,
    ));
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(far);
    let run = press_and_move(&mut h, from, to, 120);
    let frames = drag_tool(&mut h).frames();
    assert_eq!(run.recomputes, 0, "no recompute during the drag");
    assert!(frames >= 100, "{frames} drag frames");
    let p = Arc::clone(drag_tool(&mut h).placements().unwrap());
    assert_four_bar_consistent(&p, &fb, "after 120 frames");
    eprintln!(
        "ASM-12 DW4: {frames} drag frames, {} recomputes",
        run.recomputes
    );
    report_times("DW4 4-bar drag", run.frame_times);
    release(&mut h, to);
}

// ---- other behaviour --------------------------------------------------------------------------

#[test]
fn a_grounded_component_does_not_move_and_the_status_bar_says_why() {
    let mut h = harness();
    let (arm, _) = limited_arm(&mut h, None);
    commit(
        &mut h,
        vec![Command::SetOccurrenceGrounded {
            occ: arm,
            grounded: true,
        }],
    );
    let before = local(&h, arm);
    let depth = undo_depth(&h);
    let (to, _) = pull_arm(&mut h, arm, 45.0);
    let text = drag_tool(&mut h).status_text();
    assert_eq!(text, "Arm is grounded and cannot be moved");
    assert!(h.kittest().query_all_by_label(&text).next().is_some());
    release(&mut h, to);
    assert_eq!(undo_depth(&h), depth);
    assert!(local(&h, arm).abs_diff_eq(before, 0.0));
}

#[test]
fn a_drag_on_empty_space_is_still_a_selection_box() {
    let mut h = harness();
    let (arm, _) = limited_arm(&mut h, None);
    let empty = h.world_to_screen(Point3::new(-60.0, -40.0, 0.0));
    let past = h.world_to_screen(Point3::new(60.0, 40.0, 0.0));
    let depth = undo_depth(&h);
    h.drag(
        egui::PointerButton::Primary,
        egui::Modifiers::NONE,
        empty,
        past,
        8,
    );
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth);
    assert!(local(&h, arm).abs_diff_eq(Transform::IDENTITY, 0.0));
    assert!(
        !h.app().active_document().selection.is_empty(),
        "the window box selected the arm"
    );
}
