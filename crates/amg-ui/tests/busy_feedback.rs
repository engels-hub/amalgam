//! UI-29 tests: busy feedback, kittest on the real app (`AppHarness`, no GPU).
//!
//! - Done-when 1: a 2 s fake job shows the status-bar spinner in the first frame after the
//!   150 ms grace (not before), the determinate bar shows its progress within 1 %, a click opens
//!   the job panel, and the indicator is gone in the first frame after the job finished. Instant
//!   work never shows it, and the app is idle again afterwards.
//! - Done-when 2: a feature dialog whose preview takes 500 ms (a test feature that sleeps)
//!   shows the shared spinner and an OK button reading `Computing…` until the preview is ready;
//!   every UI frame is timed (< 16 ms asserted under `AMG_STRICT_TIMING=1`, < 100 ms always).
//! - Done-when 3: the timeline node being recomputed (a slow test feature between two fast
//!   ones) shows the progress ring; the busy cursor is set over the viewport meanwhile.
//! - Done-when 4 (audit, `occt`): the M6×20 thread (BREP-11, ~0.5 s) recomputes in a job: no UI
//!   frame blocks for it, the ring, the status bar and the busy cursor show while it runs.
//!
//! Every test prints its measurements (`--no-capture`) for the UI-29 report.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::borrow::Cow;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

use amg_core::Point3;
use amg_doc::stub::IndexedMesh;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, Command, CreatedId, Dependency, Design, Document,
    Evaluated, Expr, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx,
};
use amg_features::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, FieldErrors, FieldKind, FieldSpec,
    FieldValue, FieldValues, ManipAnchor,
};
use amg_jobs::{Job, JobCtx, SpawnOptions};
use amg_ui::busy::{BUSY_GRACE, COMPUTING_OK};
use amg_ui::command::CmdId;
use amg_ui::feature_dialog::GenericFeatureTool;
use amg_ui::preview::PreviewState;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;
use serde::{Deserialize, Serialize};

const SLOW_CMD: CmdId = CmdId("feature.uitest.ui29_slow");
/// How long the slow test feature computes.
const SLOW: Duration = Duration::from_millis(500);
/// The UI-thread budget of the audit (owner rule: > 100 ms must be a job with feedback).
const AUDIT_BUDGET: Duration = Duration::from_millis(100);
/// A frame budget at 60 Hz.
const FRAME_BUDGET: Duration = Duration::from_millis(16);

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

/// Frame times of a run, for the report.
#[derive(Default)]
struct Frames(Vec<Duration>);

impl Frames {
    fn step(&mut self, h: &mut AppHarness) {
        let t = Instant::now();
        h.kittest().step();
        self.0.push(t.elapsed());
    }

    fn max(&self) -> Duration {
        self.0.iter().copied().max().unwrap_or_default()
    }

    fn median(&self) -> Duration {
        let mut v = self.0.clone();
        v.sort();
        v.get(v.len() / 2).copied().unwrap_or_default()
    }

    /// Prints and checks the frame times: always < [`AUDIT_BUDGET`], < 16 ms under
    /// `AMG_STRICT_TIMING=1`.
    fn check(&self, what: &str) {
        eprintln!(
            "{what}: {} frames, median {:.2} ms, max {:.2} ms",
            self.0.len(),
            self.median().as_secs_f64() * 1e3,
            self.max().as_secs_f64() * 1e3
        );
        assert!(self.max() < AUDIT_BUDGET, "{what}: frame {:?}", self.max());
        if strict_timing() {
            assert!(self.max() < FRAME_BUDGET, "{what}: frame {:?}", self.max());
        }
    }
}

// ---- Done-when 1: the status-bar indicator ---------------------------------------------------

/// Runs up to 2 s (or until `finish`), reporting the progress the test sets (0: none).
struct Fake {
    progress: Arc<AtomicU32>,
    finish: Arc<AtomicBool>,
}

const FAKE_LABEL: &str = "UI-29 test job";

impl Job for Fake {
    type Output = ();
    type Error = amg_core::Error;
    fn label(&self) -> Cow<'static, str> {
        FAKE_LABEL.into()
    }
    fn run(self, ctx: &JobCtx) -> Result<(), amg_core::Error> {
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(2) && !self.finish.load(Ordering::SeqCst) {
            ctx.checkpoint()?;
            let p = f32::from_bits(self.progress.load(Ordering::SeqCst));
            if p > 0.0 {
                ctx.progress(p);
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        Ok(())
    }
}

/// Sleeps `ms`, then ends.
struct Quick(u64);

impl Job for Quick {
    type Output = ();
    type Error = amg_core::Error;
    fn label(&self) -> Cow<'static, str> {
        "Quick test job".into()
    }
    fn run(self, _ctx: &JobCtx) -> Result<(), amg_core::Error> {
        std::thread::sleep(Duration::from_millis(self.0));
        Ok(())
    }
}

fn indicator_shown(h: &mut AppHarness) -> bool {
    h.kittest()
        .query_by_label(&format!("Busy: {FAKE_LABEL}"))
        .is_some()
}

#[test]
fn dw1_status_bar_spinner_after_the_grace_bar_with_progress_hidden_when_done() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    assert!(h.app().activity().is_none());
    assert!(h.kittest().query_by_label("Activity").is_none());

    let progress = Arc::new(AtomicU32::new(0f32.to_bits()));
    let finish = Arc::new(AtomicBool::new(false));
    let job = Fake {
        progress: Arc::clone(&progress),
        finish: Arc::clone(&finish),
    };
    h.app_mut()
        .spawn_tracked(job, SpawnOptions::default(), |_, _| {});
    let mut frames = Frames::default();
    frames.step(&mut h);
    // The gate's busy period starts no later than the end of this first frame.
    let first = Instant::now();
    assert!(h.app().activity().is_none(), "nothing during the grace");

    // Before the grace: hidden. The first frame that starts after it: shown.
    let shown_at = loop {
        let start = first.elapsed();
        frames.step(&mut h);
        let shown = h.app().activity().is_some();
        if start >= BUSY_GRACE {
            assert!(
                shown,
                "not shown in the first frame after the grace ({start:?})"
            );
            break start;
        }
        // `first` is at or after the gate's start, so `first.elapsed()` here bounds it.
        if first.elapsed() < BUSY_GRACE - Duration::from_millis(1) && shown {
            // Only possible if the gate started earlier than `first`; it may not show before
            // the grace measured from the spawn either.
            panic!("shown {start:?} after the first frame, before the grace");
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    eprintln!("status-bar indicator shown {shown_at:?} after the first frame");
    let a = h.app().activity().cloned().unwrap();
    assert_eq!(a.label, FAKE_LABEL);
    assert_eq!(a.progress, None, "no progress yet: a spinner");
    assert!(indicator_shown(&mut h));
    assert!(
        h.kittest().query_by_label("Activity").is_some(),
        "the spinner is drawn"
    );

    // Progress → a determinate bar with the value.
    progress.store(0.42f32.to_bits(), Ordering::SeqCst);
    let t = Instant::now();
    while h.app().activity().and_then(|a| a.progress).is_none() {
        assert!(t.elapsed() < Duration::from_secs(1), "no progress shown");
        std::thread::sleep(Duration::from_millis(5));
        frames.step(&mut h);
    }
    let p = h.app().activity().and_then(|a| a.progress).unwrap();
    assert!((p - 0.42).abs() < 0.01, "bar value {p}");
    assert!(h.kittest().query_by_label("42 %").is_some(), "bar text");
    assert!(
        h.kittest().query_by_label("Activity").is_none(),
        "the bar replaces the spinner"
    );

    // A click on the indicator opens the job panel.
    assert!(!h.app().jobs_panel_open());
    h.kittest()
        .get_by_label(&format!("Busy: {FAKE_LABEL}"))
        .click();
    frames.step(&mut h);
    frames.step(&mut h);
    assert!(h.app().jobs_panel_open());
    h.app_mut().set_jobs_panel_open(false);

    // Finished → gone in the next frame.
    finish.store(true, Ordering::SeqCst);
    let t = Instant::now();
    while !h.app().jobs().jobs().is_empty() {
        assert!(t.elapsed() < Duration::from_secs(2), "the job did not end");
        std::thread::sleep(Duration::from_millis(1));
    }
    frames.step(&mut h);
    assert!(
        h.app().activity().is_none(),
        "hidden in the first frame after"
    );
    assert!(!indicator_shown(&mut h));
    assert!(h.kittest().query_by_label("Activity").is_none());
    frames.check("dw1 status bar");
    // Idle again: no repaint loop is left behind (drive_until_idle needs no repaint request).
    h.drive_until_idle();
}

#[test]
fn instant_work_never_shows_the_indicator() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    for _ in 0..5 {
        h.app_mut()
            .spawn_tracked(Quick(20), SpawnOptions::default(), |_, _| {});
        let t = Instant::now();
        while !h.app().jobs().jobs().is_empty() || t.elapsed() < Duration::from_millis(40) {
            h.kittest().step();
            assert!(h.app().activity().is_none(), "flicker at {:?}", t.elapsed());
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    h.drive_until_idle();
    assert!(h.app().activity().is_none());
}

// ---- test features: fast, and slow (500 ms) with a dialog ------------------------------------

fn square(ctx: &mut RecomputeCtx<'_>, size: f64) -> FeatureOutput {
    let mesh = IndexedMesh::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(size, 0.0, 0.0),
            Point3::new(size, size, 0.0),
            Point3::new(0.0, size, 0.0),
        ],
        vec![[0, 1, 2], [0, 2, 3]],
    )
    .expect("valid square");
    FeatureOutput {
        bodies: vec![BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created {
                geom: BodyGeom::Mesh(Arc::new(mesh)),
                naming: None,
            },
        }],
        ..FeatureOutput::default()
    }
}

/// Computes in no time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Ui29Fast;

impl Feature for Ui29Fast {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, _ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput::default())
    }
}

amg_doc::register_feature!(Ui29Fast, "uitest.ui29_fast", version = 1);

/// Sleeps [`SLOW`] (in checkpointed steps), then outputs a square of `size`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Ui29Slow {
    size: Expr,
}

impl Feature for Ui29Slow {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let t = Instant::now();
        while t.elapsed() < SLOW {
            ctx.check_cancelled()?;
            std::thread::sleep(Duration::from_millis(5));
        }
        let size = ctx.eval_length(&self.size)?;
        Ok(square(ctx, size))
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.size]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, amg_core::Dimension)> {
        vec![(&mut self.size, amg_core::Dimension::LENGTH)]
    }
}

amg_doc::register_feature!(Ui29Slow, "uitest.ui29_slow", version = 1);

fn slow_schema() -> &'static DialogSchema {
    static S: std::sync::OnceLock<DialogSchema> = std::sync::OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "uitest.ui29_slow",
        title: "UI29 Slow".into(),
        help: None,
        fields: vec![FieldSpec::new(
            "size",
            "Size",
            FieldKind::Expr {
                dim: amg_doc::Dim::LENGTH,
                default: "10 mm",
            },
        )],
    })
}

fn slow_defaults(_: &DialogInit<'_>) -> FieldValues {
    FieldValues::default()
}

fn slow_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let s = f.as_any().downcast_ref::<Ui29Slow>()?;
    Some(FieldValues::default().with("size", FieldValue::from_expr(&s.size, design)))
}

fn slow_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    Ok(FeatureBox::new(Ui29Slow {
        size: v.expr("size").map_err(FieldErrors::from)?,
    }))
}

fn slow_anchors(_: &dyn Feature, _: &Design, _: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "uitest.ui29_slow",
        schema: slow_schema,
        defaults: slow_defaults,
        read: slow_read,
        build: slow_build,
        anchors: slow_anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 902,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &[],
        },
        new_component: None,
    }
}

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

// ---- Done-when 2: the feature dialog while its preview computes ------------------------------

#[test]
fn dw2_dialog_shows_a_spinner_and_computing_ok_while_the_preview_computes() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    h.app_mut().request_command(SLOW_CMD);
    let mut frames = Frames::default();
    let t0 = Instant::now();
    let mut busy_frames = 0usize;
    let mut first_busy: Option<Duration> = None;
    let mut last_busy: Option<Duration> = None;
    loop {
        frames.step(&mut h);
        let at = t0.elapsed();
        let state = h.app_mut().preview_driver().state().clone();
        let Some(tool) = h.app_mut().active_tool_as::<GenericFeatureTool>() else {
            // The command starts the tool in its first frame.
            assert!(at < Duration::from_secs(1), "the dialog never opened");
            continue;
        };
        let busy = tool.busy_shown();
        let ok = h.kittest().query_by_label("OK").is_some();
        let computing_ok = h.kittest().query_by_label(COMPUTING_OK).is_some();
        let label = h.kittest().query_by_label("Computing preview…").is_some();
        let spinners = h.kittest().query_all_by_label("Working").count();
        if busy {
            busy_frames += 1;
            first_busy.get_or_insert(at);
            last_busy = Some(at);
            assert!(
                computing_ok && !ok,
                "OK reads Computing… while busy ({at:?})"
            );
            assert!(label, "the dialog says what it computes");
            assert!(spinners >= 1, "the shared spinner is drawn");
            assert!(
                matches!(state, PreviewState::Computing),
                "busy only while the job runs: {state:?}"
            );
        } else {
            // (The window is laid out invisibly in its first frame, so OK may not exist yet.)
            assert!(!computing_ok, "OK reads OK when not busy ({at:?})");
            assert!(!label);
        }
        let _ = ok;
        if matches!(state, PreviewState::Ready(_)) {
            break;
        }
        assert!(
            at < Duration::from_secs(10),
            "the preview never finished: {state:?}"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
    let (first, last) = (first_busy.unwrap(), last_busy.unwrap());
    eprintln!(
        "dw2: busy from {first:?} to {last:?} ({busy_frames} frames); preview ready at {:?}",
        t0.elapsed()
    );
    assert!(busy_frames > 10, "busy feedback over many frames");
    // Debounce (150 ms) + grace (150 ms) ≤ first; the 500 ms preview keeps it until ~650 ms.
    assert!(
        last - first > Duration::from_millis(250),
        "{first:?}..{last:?}"
    );
    // Ready: the feedback is gone in the same frame.
    assert!(h.kittest().query_by_label("OK").is_some());
    assert!(h.kittest().query_by_label(COMPUTING_OK).is_none());
    frames.check("dw2 dialog preview (500 ms)");
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
    assert_eq!(h.document().design().timeline().len(), 1, "committed");
}

// ---- Done-when 3: the progress ring on the recomputed node, the busy cursor ------------------

#[test]
fn dw3_the_recomputing_node_shows_the_ring_and_the_viewport_a_busy_cursor() {
    let mut doc = Document::new("ui29");
    let fast1 = add(&mut doc, FeatureBox::new(Ui29Fast));
    let slow = add(
        &mut doc,
        FeatureBox::new(Ui29Slow {
            size: Expr::Inline("10 mm".into()),
        }),
    );
    let fast2 = add(&mut doc, FeatureBox::new(Ui29Fast));
    let mut h = AppHarness::builder()
        .size(egui::vec2(1280.0, 800.0))
        .build();
    h.drive_until_idle();
    // Over the viewport (right of the browser, between the toolbar and the timeline).
    let over_viewport = egui::pos2(760.0, 360.0);
    h.hover_at(over_viewport);
    let id = h.app_mut().add_document("ui29".into(), doc);
    h.app_mut().activate(id);

    let mut frames = Frames::default();
    let t0 = Instant::now();
    let (mut ring_frames, mut cursor_frames, mut status_frames) = (0, 0, 0);
    let mut ring_at = 0;
    loop {
        h.hover_at(over_viewport);
        frames.step(&mut h);
        let running = matches!(
            h.document().recompute_status(),
            amg_doc::RecomputeStatus::Running { .. }
        );
        let tl = h.app().timeline();
        let ring_on = |f| tl.drawn_node(f).is_some_and(|n| n.computing);
        let (r_fast1, r_slow, r_fast2) = (ring_on(fast1), ring_on(slow), ring_on(fast2));
        // A frame can catch a fast node while it computes: the ring is on one node at a time
        // and only moves forward.
        let on: Vec<usize> = [r_fast1, r_slow, r_fast2]
            .iter()
            .enumerate()
            .filter_map(|(i, &r)| r.then_some(i))
            .collect();
        assert!(on.len() <= 1, "the ring is only on the node computing");
        if let Some(&i) = on.first() {
            assert!(i >= ring_at, "the ring went back from {ring_at} to {i}");
            ring_at = i;
        }
        if r_slow {
            ring_frames += 1;
            assert!(running);
        }
        let cursor = h.app().busy_cursor();
        if cursor {
            cursor_frames += 1;
            assert!(running);
            assert_eq!(
                h.kittest().output().platform_output.cursor_icon,
                egui::CursorIcon::Progress
            );
        }
        if h.app().activity().is_some() {
            status_frames += 1;
        }
        if h.document().is_evaluated() && !running {
            break;
        }
        assert!(t0.elapsed() < Duration::from_secs(10), "recompute stuck");
        std::thread::sleep(Duration::from_millis(5));
    }
    eprintln!(
        "dw3: recompute {:?}; ring {ring_frames} frames, busy cursor {cursor_frames}, status bar {status_frames}",
        t0.elapsed()
    );
    assert!(
        ring_frames > 10,
        "the ring shows while the slow node computes"
    );
    assert!(cursor_frames > 5, "the busy cursor shows over the viewport");
    assert!(status_frames > 5, "the status bar shows the recompute");
    h.hover_at(over_viewport);
    frames.step(&mut h);
    assert!(!h.app().busy_cursor());
    assert_ne!(
        h.kittest().output().platform_output.cursor_icon,
        egui::CursorIcon::Progress
    );
    frames.check("dw3 recompute (500 ms node)");
    // Idle again: no repaint loop is left behind; late work (tessellation, the hover pick)
    // may still wake a few frames. (Not `drive_until_idle`: the stub pick service keeps the
    // hover pick over the viewport pending in tests.)
    let t = Instant::now();
    loop {
        h.kittest().step();
        if !h.kittest().ctx.has_requested_repaint() {
            break;
        }
        assert!(
            t.elapsed() < Duration::from_secs(2),
            "the app never went idle"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
}

// ---- Done-when 4: the audit's reference case, the M6×20 thread (BREP-11) ----------------------

#[cfg(feature = "occt")]
mod thread_audit {
    use amg_brep::thread::{ThreadKind, ThreadSpec, cut_thread};
    use amg_brep::{BoolOpts, BrepKernel, KernelConfig, OcctKernel, Plane};

    use super::*;

    /// An M6×20 external thread cut into its blank rod (BREP-11's benchmark case).
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    struct Ui29Thread;

    impl Feature for Ui29Thread {
        fn inputs(&self) -> Vec<Dependency> {
            Vec::new()
        }

        fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
            let k = OcctKernel::new(KernelConfig::default());
            let spec =
                ThreadSpec::iso_coarse(Plane::XY, 6.0, 20.0, ThreadKind::External).expect("M6");
            let jc = JobCtx::detached();
            let rod = k
                .make_cylinder(
                    &spec.axis,
                    spec.blank_radius(),
                    spec.length,
                    std::f64::consts::TAU,
                )
                .expect("rod")
                .shape;
            let t = Instant::now();
            let cut = cut_thread(&k, &rod, &spec, &BoolOpts::default(), &jc).expect("thread");
            THREAD_MS.store(
                u32::try_from(t.elapsed().as_millis()).unwrap_or(u32::MAX),
                Ordering::SeqCst,
            );
            Ok(FeatureOutput {
                bodies: vec![BodyChange {
                    id: ctx.new_body_id(0),
                    change: BodyChangeKind::Created {
                        geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(cut.shape)),
                        naming: None,
                    },
                }],
                ..FeatureOutput::default()
            })
        }
    }

    amg_doc::register_feature!(Ui29Thread, "uitest.ui29_thread", version = 1);

    static THREAD_MS: AtomicU32 = AtomicU32::new(0);

    #[test]
    fn dw4_the_m6x20_thread_recomputes_in_a_job_with_feedback() {
        let mut doc = Document::new("ui29");
        let _fast = add(&mut doc, FeatureBox::new(Ui29Fast));
        let thread = add(&mut doc, FeatureBox::new(Ui29Thread));
        let mut h = AppHarness::builder()
            .size(egui::vec2(1280.0, 800.0))
            .build();
        h.drive_until_idle();
        let over_viewport = egui::pos2(760.0, 360.0);
        let id = h.app_mut().add_document("ui29-thread".into(), doc);
        h.app_mut().activate(id);
        let mut frames = Frames::default();
        let t0 = Instant::now();
        let (mut ring, mut cursor, mut status) = (0, 0, 0);
        loop {
            h.hover_at(over_viewport);
            frames.step(&mut h);
            if h.app()
                .timeline()
                .drawn_node(thread)
                .is_some_and(|n| n.computing)
            {
                ring += 1;
            }
            cursor += usize::from(h.app().busy_cursor());
            status += usize::from(h.app().activity().is_some());
            let running = matches!(
                h.document().recompute_status(),
                amg_doc::RecomputeStatus::Running { .. }
            );
            if h.document().is_evaluated() && !running && h.scene().pending() == 0 {
                break;
            }
            assert!(
                t0.elapsed() < Duration::from_secs(60),
                "thread recompute stuck"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        let ms = THREAD_MS.load(Ordering::SeqCst);
        eprintln!(
            "dw4: M6x20 thread {ms} ms in the recompute job, whole recompute + tessellation {:?}; \
             ring {ring} frames, busy cursor {cursor}, status bar {status}",
            t0.elapsed()
        );
        assert!(ms > 0, "the thread was built");
        assert!(
            ring > 0 && cursor > 0 && status > 0,
            "feedback while it ran"
        );
        frames.check("dw4 M6x20 thread recompute");
        assert!(
            h.document()
                .evaluated()
                .node(thread)
                .is_some_and(|n| matches!(n.health, amg_doc::Health::Ok)),
            "the thread feature is healthy"
        );
    }
}
