//! UI-30: clean shutdown with running jobs.
//!
//! A process that ends while a job is still inside OCCT crashes (0xC0000005) when the C
//! runtime destroys OCCT's statics under that job. The app's quit path therefore cancels every
//! job and waits for them behind a "Finishing…" spinner without blocking frames, and dropping
//! an `AppHarness` (or the last `JobSystem` handle) cancels and joins the jobs.
//!
//! - Framework tests (any build): the quit waits for a slow-to-cancel job while frames keep
//!   coming, a stuck job closes the window after `QUIT_GRACE`, an idle app closes at once, and
//!   dropping the harness joins its jobs.
//! - `occt`: the test binary re-runs itself as a child that quits (window close, or harness
//!   drop at the end of the test) while the INS-03 mass-properties job or a SOL-21 setback
//!   fillet preview runs inside OCCT; every child must exit cleanly. `AMG_UI30_RUNS` sets the
//!   runs per job kind (default 50).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_jobs::{Cancelled, SpawnOptions};
use amg_ui::file::{CloseState, FINISHING_LABEL, QUIT_GRACE};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;

// ---- helpers ------------------------------------------------------------------------------

/// The window manager asks the window to close (eframe sets `close_requested`), and one frame
/// runs. Returns the viewport commands of that frame.
fn request_window_close(h: &mut AppHarness) -> Vec<egui::ViewportCommand> {
    h.kittest()
        .input_mut()
        .viewports
        .entry(egui::ViewportId::ROOT)
        .or_default()
        .events
        .push(egui::ViewportEvent::Close);
    h.kittest().step();
    sent_commands(h)
}

/// The viewport commands the last frame sent.
fn sent_commands(h: &mut AppHarness) -> Vec<egui::ViewportCommand> {
    h.kittest()
        .output()
        .viewport_output
        .get(&egui::ViewportId::ROOT)
        .map(|v| v.commands.clone())
        .unwrap_or_default()
}

fn has(cmds: &[egui::ViewportCommand], c: &egui::ViewportCommand) -> bool {
    cmds.contains(c)
}

/// The quit as eframe runs it: a close request, then frames until the app lets the window
/// close (its `Close` command comes back as a close request that is not cancelled). Returns
/// the time from the request to the close and every frame's duration.
fn quit(h: &mut AppHarness) -> (Duration, Vec<Duration>) {
    let t0 = Instant::now();
    let mut frames = Vec::new();
    let f0 = Instant::now();
    let mut cmds = request_window_close(h);
    frames.push(f0.elapsed());
    let mut prompt_frames = 0;
    loop {
        if matches!(h.app().close_state(), CloseState::Prompting(_)) {
            // A dirty document: "Don't save", once the modal has a real position (a fresh
            // modal is laid out invisibly first; a click then lands outside and cancels).
            prompt_frames += 1;
            if prompt_frames == 4 {
                h.kittest().get_by_label("Don't save").click();
            }
        } else {
            prompt_frames = 0;
        }
        if has(&cmds, &egui::ViewportCommand::Close) {
            // eframe turns `Close` into a close request on the next frame; the app lets it
            // through (no `CancelClose`) and the window goes.
            let f0 = Instant::now();
            let next = request_window_close(h);
            frames.push(f0.elapsed());
            assert!(
                !has(&next, &egui::ViewportCommand::CancelClose),
                "the app's own Close goes through"
            );
            return (t0.elapsed(), frames);
        }
        assert!(
            t0.elapsed() < Duration::from_secs(10),
            "the window never closed"
        );
        std::thread::sleep(Duration::from_millis(2));
        let f0 = Instant::now();
        h.kittest().step();
        frames.push(f0.elapsed());
        cmds = sent_commands(h);
    }
}

fn p95(v: &[Duration]) -> Duration {
    let mut v = v.to_vec();
    v.sort();
    v[((v.len() as f64 * 0.95).ceil() as usize).clamp(1, v.len()) - 1]
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

/// `n` frames 2 ms apart, timed.
fn frames(h: &mut AppHarness, n: usize) -> Vec<Duration> {
    (0..n)
        .map(|_| {
            std::thread::sleep(Duration::from_millis(2));
            let t = Instant::now();
            h.kittest().step();
            t.elapsed()
        })
        .collect()
}

/// A job that notices a cancel only every `poll` (like a kernel call between checkpoints) and
/// otherwise runs `length`; `ended` is set when it returns.
fn slow_job(h: &AppHarness, length: Duration, poll: Duration, ended: Arc<AtomicBool>) {
    let handle = h
        .app()
        .jobs()
        .spawn_fn("Slow job", SpawnOptions::default(), move |ctx| {
            let t0 = Instant::now();
            let r = loop {
                if t0.elapsed() >= length {
                    break Ok(());
                }
                std::thread::sleep(poll.min(length));
                if ctx.is_cancelled() {
                    break Err(Cancelled);
                }
            };
            ended.store(true, Ordering::SeqCst);
            r
        });
    drop(handle);
}

fn wait_running(h: &mut AppHarness) {
    let t0 = Instant::now();
    while !h
        .app()
        .jobs()
        .jobs()
        .iter()
        .any(|j| matches!(j.state, amg_jobs::JobState::Running(_)))
    {
        assert!(t0.elapsed() < Duration::from_secs(10), "the job never ran");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// ---- framework ------------------------------------------------------------------------------

/// Done-when 2 and 4 (framework): a job that takes 400 ms to notice the cancel. The close is
/// cancelled, the app shows "Finishing…" and keeps drawing frames, then closes the window when
/// the job stopped, well inside `QUIT_GRACE`.
#[test]
fn quit_waits_for_a_cancelled_job_behind_a_finishing_spinner_without_blocking_frames() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let before = frames(&mut h, 40);
    let ended = Arc::new(AtomicBool::new(false));
    slow_job(
        &h,
        Duration::from_secs(30),
        Duration::from_millis(400),
        Arc::clone(&ended),
    );
    wait_running(&mut h);
    let busy = frames(&mut h, 40);

    let cmds = request_window_close(&mut h);
    assert!(
        has(&cmds, &egui::ViewportCommand::CancelClose),
        "a running job holds the close: {cmds:?}"
    );
    assert_eq!(h.app().close_state(), CloseState::Finishing);
    assert!(h.app().jobs().is_shutting_down());
    // Frames keep coming; after the busy grace the spinner shows.
    let mut during = Vec::new();
    let mut saw_spinner = false;
    let t0 = Instant::now();
    while h.app().close_state() == CloseState::Finishing {
        std::thread::sleep(Duration::from_millis(2));
        let f = Instant::now();
        h.kittest().step();
        during.push(f.elapsed());
        if h.kittest()
            .query_all_by_label_contains(FINISHING_LABEL)
            .next()
            .is_some()
        {
            saw_spinner = true;
        }
        assert!(t0.elapsed() < Duration::from_secs(5), "still finishing");
    }
    let waited = t0.elapsed();
    assert!(
        ended.load(Ordering::SeqCst),
        "the job stopped before the close"
    );
    assert_eq!(h.app().close_state(), CloseState::Closing);
    assert!(
        has(&sent_commands(&mut h), &egui::ViewportCommand::Close),
        "the app closes the window once the job stopped"
    );
    assert!(saw_spinner, "a 400 ms wait shows the Finishing… spinner");
    assert!(
        waited < QUIT_GRACE,
        "the job stopped, no grace needed: {waited:?}"
    );
    let (pb, pr, pd) = (p95(&before), p95(&busy), p95(&during));
    println!(
        "UI-30 quit: finishing {:.0} ms over {} frames; frame p95 idle {:.2} ms, job running \
         {:.2} ms, finishing {:.2} ms, max finishing {:.2} ms",
        ms(waited),
        during.len(),
        ms(pb),
        ms(pr),
        ms(pd),
        ms(*during.iter().max().unwrap())
    );
    // Done-when 4: the quit adds no UI-thread blocking.
    let reference = pb.max(pr);
    assert!(
        pd <= reference * 2 + Duration::from_millis(4),
        "frame p95 while finishing {pd:?} vs {reference:?} before"
    );
    assert!(*during.iter().max().unwrap() < Duration::from_millis(100));
}

/// Done-when 2 (framework): a job that never notices the cancel (an uncancellable kernel
/// call). The window still closes after `QUIT_GRACE`, frames never block, and jobs spawned
/// meanwhile are cancelled at once.
#[test]
fn quit_with_a_stuck_job_closes_after_the_grace_period() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let ended = Arc::new(AtomicBool::new(false));
    slow_job(
        &h,
        QUIT_GRACE + Duration::from_millis(800),
        QUIT_GRACE + Duration::from_millis(800),
        Arc::clone(&ended),
    );
    wait_running(&mut h);
    let (took, frames) = quit(&mut h);
    assert!(!ended.load(Ordering::SeqCst), "still stuck at the close");
    assert!(
        took >= QUIT_GRACE && took < QUIT_GRACE + Duration::from_millis(300),
        "closed after the grace: {took:?}"
    );
    let max = frames.iter().max().copied().unwrap();
    println!(
        "UI-30 stuck job: window closed after {:.0} ms, {} frames, p95 {:.2} ms, max {:.2} ms",
        ms(took),
        frames.len(),
        ms(p95(&frames)),
        ms(max)
    );
    assert!(
        max < Duration::from_millis(100),
        "no frame blocked: {max:?}"
    );
    // Later jobs are cancelled at spawn.
    let late = h
        .app()
        .jobs()
        .spawn_fn("late", SpawnOptions::default(), |_| Ok::<_, Cancelled>(()));
    assert!(matches!(
        late.wait_blocking(),
        Err(amg_jobs::JobError::Cancelled)
    ));
    // The harness drop joins the stuck job (it ends by itself).
    let t = Instant::now();
    drop(h);
    assert!(ended.load(Ordering::SeqCst), "the drop waited for the job");
    println!(
        "UI-30 stuck job: harness drop waited {:.0} ms",
        ms(t.elapsed())
    );
}

/// Without jobs the close goes through in the same frame (as before UI-30).
#[test]
fn quit_without_jobs_closes_at_once() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    assert_eq!(h.app().jobs().unfinished_count(), 0);
    let cmds = request_window_close(&mut h);
    assert!(!has(&cmds, &egui::ViewportCommand::CancelClose), "{cmds:?}");
    assert_eq!(h.app().close_state(), CloseState::Closing);
    assert!(!h.app().jobs().is_shutting_down());
}

/// Done-when 1 (framework): dropping the harness cancels its jobs and waits for them.
#[test]
fn dropping_the_harness_cancels_and_joins_jobs() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let ended = Arc::new(AtomicBool::new(false));
    slow_job(
        &h,
        Duration::from_secs(30),
        Duration::from_millis(200),
        Arc::clone(&ended),
    );
    wait_running(&mut h);
    let jobs = Arc::clone(h.app().jobs());
    let t = Instant::now();
    drop(h);
    let took = t.elapsed();
    assert!(ended.load(Ordering::SeqCst), "joined");
    assert_eq!(jobs.unfinished_count(), 0);
    assert!(
        took < Duration::from_secs(2),
        "cancelled, not run out: {took:?}"
    );
    println!(
        "UI-30 harness drop: joined a cancelled job in {:.0} ms",
        ms(took)
    );
}

// ---- OCCT ---------------------------------------------------------------------------------

#[cfg(feature = "occt")]
mod occt {
    use std::io::{BufRead as _, BufReader};
    use std::process::{Command as Process, Stdio};

    use amg_core::{Plane, Point3, Vec3};
    use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::{
        BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Document, EntityRef,
        Expr, ExprSrc, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx,
        TopoKind,
    };
    use amg_features::dialog::{FieldKey, FieldValue};
    use amg_features::solid::{Coil, CoilSize, OpTarget, PrimitiveFrame};
    use amg_jobs::JobState;
    use amg_ui::feature_dialog::{self, GenericFeatureTool};
    use amg_ui::inspect::{PROPERTIES_CMD, PROPERTIES_JOB};
    use amg_ui::pick::PickTarget;
    use amg_ui::preview::PreviewState;
    use amg_ui::select::SelItem;
    use serde::{Deserialize, Serialize};

    use super::*;

    const MODE_ENV: &str = "AMG_UI30_CHILD";
    const RUNS_ENV: &str = "AMG_UI30_RUNS";
    const CHILD: &str = "occt::quit_child";
    const CHILD_OK: &str = "UI30 child ok";

    /// A box with faces named by their normal (the SOL-21 kittest's box), for the fillet.
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    struct Ui30Box {
        size: [f64; 3],
    }

    impl Feature for Ui30Box {
        fn inputs(&self) -> Vec<amg_doc::Dependency> {
            Vec::new()
        }

        fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
            use amg_brep::{SubKind, SubShape};
            let kerr = |e: amg_brep::KernelError| FeatureError::Kernel(e.to_string());
            let k = ctx.kernel();
            let r = k
                .make_box(&Plane::XY, Vec3::from_array(self.size))
                .map_err(kerr)?;
            let mut b = ctx.naming_builder();
            b.from_history(&[], &r.history);
            for f in 0..r.shape.count(SubKind::Face) {
                let g = k
                    .sub_geom(
                        &r.shape,
                        SubShape {
                            kind: SubKind::Face,
                            index: f,
                        },
                    )
                    .map_err(kerr)?;
                let a = g.axis.unwrap_or(Vec3::ZERO).to_array();
                let (i, v) = a
                    .into_iter()
                    .enumerate()
                    .max_by(|x, y| x.1.abs().total_cmp(&y.1.abs()))
                    .unwrap();
                let tag =
                    ["XMin", "XMax", "YMin", "YMax", "ZMin", "ZMax"][2 * i + usize::from(v > 0.0)];
                b.generated(TopoKind::Face, f, amg_doc::naming::Role::new(tag, 0), None);
            }
            let (naming, _) = b
                .finish_report(k, &r.shape)
                .map_err(|e| FeatureError::Kernel(e.to_string()))?;
            Ok(FeatureOutput {
                bodies: vec![BodyChange {
                    id: ctx.new_body_id(0),
                    change: BodyChangeKind::Created {
                        geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(r.shape)),
                        naming: Some(naming),
                    },
                }],
                ..FeatureOutput::default()
            })
        }
    }

    amg_doc::register_feature!(Ui30Box, "uitest.ui30_box", version = 1);

    fn doc_with(feature: FeatureBox) -> (Document, FeatureId) {
        let mut doc = Document::new("ui30");
        let root = doc.design().root();
        let out = doc
            .apply(Command::AddFeature {
                at: None,
                feature,
                context: root,
                name: None,
            })
            .unwrap();
        let f = out
            .created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap();
        (doc, f)
    }

    fn harness(doc: Document) -> AppHarness {
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 1000.0))
            .build();
        let id = h.app_mut().add_document("ui30".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h
    }

    /// The edge of `body` whose centroid is nearest `p`.
    fn edge_item(doc: &Document, body: BodyId, p: [f64; 3]) -> SelItem {
        let ev = doc.evaluated();
        let geom = KernelGeom::new(&**ev, default_kernel());
        let p = Point3::from_array(p);
        let (i, _) = GeomSource::all(&geom, body, TopoKind::Edge)
            .into_iter()
            .min_by(|a, b| {
                (a.1.centroid - p)
                    .length()
                    .total_cmp(&(b.1.centroid - p).length())
            })
            .unwrap();
        SelItem {
            target: PickTarget::Body {
                body,
                instance: 0,
                sub: Some((TopoKind::Edge, i)),
            },
            entity: EntityRef::Topo(
                topo_ref_at(&**ev, default_kernel(), body, TopoKind::Edge, i).unwrap(),
            ),
        }
    }

    /// Steps until a job labelled `label` (any, if `None`) is running; returns its label.
    fn step_until_running(h: &mut AppHarness, label: Option<&str>) -> String {
        let t0 = Instant::now();
        loop {
            h.kittest().step();
            if let Some(j) = h.app().jobs().jobs().into_iter().find(|j| {
                matches!(j.state, JobState::Running(_)) && label.is_none_or(|l| j.label == l)
            }) {
                return j.label.to_string();
            }
            assert!(
                t0.elapsed() < Duration::from_secs(60),
                "no running job {label:?}"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// A 100-turn coil (Ø20 mm, 400 mm high, Ø2 mm section, 102 faces): one long helical
    /// sweep, so OCCT's mass-property integration takes a while (~0.7 s, debug build).
    fn coil() -> FeatureBox {
        let e = |s: &str| Expr::Inline(ExprSrc(s.to_owned()));
        FeatureBox::new(Coil::new(
            PrimitiveFrame::xy(),
            "20 mm",
            CoilSize::RevolutionsHeight {
                revolutions: e(COIL_TURNS),
                height: e("400 mm"),
            },
            "2 mm",
            OpTarget::default(),
        ))
    }

    /// Turns of the mass-properties coil.
    const COIL_TURNS: &str = "100";

    /// Mass properties of the coil (nothing selected: every body): the INS-03 job, inside OCCT.
    fn start_mass_properties() -> (AppHarness, String) {
        amg_features::solid::link();
        amg_features::construct::link();
        let (doc, _) = doc_with(coil());
        let mut h = harness(doc);
        // Not `run_command`: it drives until the job is done.
        h.app_mut().request_command(PROPERTIES_CMD);
        let label = step_until_running(&mut h, Some(PROPERTIES_JOB));
        (h, label)
    }

    /// A setback fillet preview of three corner edges of a 40 mm box (SOL-21, ~0.3 s of OCCT).
    fn start_fillet_preview() -> (AppHarness, String) {
        let (mut doc, f) = doc_with(FeatureBox::new(Ui30Box {
            size: [40.0, 40.0, 40.0],
        }));
        doc.recompute_blocking(&amg_jobs::JobSystem::new(Default::default()).unwrap())
            .unwrap();
        let body = BodyId { origin: f, slot: 0 };
        let items: Vec<SelItem> = [[20.0, 0.0, 40.0], [40.0, 20.0, 40.0], [40.0, 0.0, 20.0]]
            .iter()
            .map(|p| edge_item(&doc, body, *p))
            .collect();
        let mut h = harness(doc);
        h.app_mut().active_document_mut().selection.set(items);
        h.drive_until_idle();
        h.run_command(feature_dialog::command_id("solid.fillet"));
        {
            let tool = h
                .app_mut()
                .active_tool_as::<GenericFeatureTool>()
                .expect("the fillet dialog");
            let v = tool.values_mut();
            v.0.insert(FieldKey("radius"), FieldValue::expr("5 mm"));
            v.0.insert(FieldKey("corner_type"), FieldValue::Choice("setback"));
        }
        let t0 = Instant::now();
        while !matches!(
            h.app_mut().preview_driver().state(),
            PreviewState::Computing
        ) {
            h.kittest().step();
            assert!(t0.elapsed() < Duration::from_secs(60), "no preview job");
            std::thread::sleep(Duration::from_millis(1));
        }
        let label = step_until_running(&mut h, None);
        (h, label)
    }

    /// The child process: starts the OCCT job named by `AMG_UI30_CHILD`
    /// (`props|fillet`:`close|drop`), quits while it runs, and returns; the process then ends.
    #[test]
    #[ignore = "child process of `quitting_during_occt_jobs_exits_cleanly`"]
    fn quit_child() {
        let Ok(mode) = std::env::var(MODE_ENV) else {
            return;
        };
        let (job, how) = mode.split_once(':').expect("job:how");
        let (mut h, label) = match job {
            "props" => start_mass_properties(),
            "fillet" => start_fillet_preview(),
            other => panic!("unknown job {other}"),
        };
        let running = h.app().jobs().unfinished_count();
        assert!(running > 0, "a job runs at the quit");
        let t0 = Instant::now();
        let mut close = String::from("no window close");
        if how == "close" {
            let (took, frames) = quit(&mut h);
            // Still shutting down: the job was running when the quit began and was cancelled.
            close = format!(
                "window close {:.0} ms (max frame {:.1} ms, waited for jobs: {})",
                ms(took),
                ms(frames.into_iter().max().unwrap()),
                h.app().jobs().is_shutting_down()
            );
        }
        let t1 = Instant::now();
        if how == "forget" {
            // Baseline (before UI-30): nothing joins the job; the process ends under it.
            println!("{CHILD_OK}: {mode}; `{label}` running ({running} unfinished); forgotten");
            std::mem::forget(h);
            return;
        }
        drop(h);
        println!(
            "{CHILD_OK}: {mode}; `{label}` running ({running} unfinished); {close}; \
             harness drop {:.0} ms; total {:.0} ms",
            ms(t1.elapsed()),
            ms(t0.elapsed())
        );
    }

    fn runs() -> usize {
        std::env::var(RUNS_ENV)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(50)
    }

    /// Before UI-30 (no join: the harness is forgotten while the OCCT job runs): how many of
    /// `AMG_UI30_RUNS` children per job kind crash at exit. Evidence for the root cause, not a
    /// gate (it crashes processes on purpose).
    #[test]
    #[ignore = "baseline that crashes child processes on purpose; run by hand"]
    fn baseline_without_join_crashes_at_exit() {
        let n = runs();
        let mut modes = Vec::new();
        for _ in 0..n {
            modes.push("props:forget");
            modes.push("fillet:forget");
        }
        let results = run_children(&modes);
        for job in ["props", "fillet"] {
            let crashed: Vec<String> = results
                .iter()
                .filter(|(m, s, _)| m.starts_with(job) && !s.success())
                .map(|(_, s, _)| format!("{s}"))
                .collect();
            println!(
                "UI-30 baseline {job}: {}/{n} crashed at exit {:?}",
                crashed.len(),
                crashed.first()
            );
        }
    }

    /// Runs the child once per mode in `modes`, four at a time. Returns (mode, exit status,
    /// child line) per run.
    fn run_children(modes: &[&str]) -> Vec<(String, std::process::ExitStatus, String)> {
        let exe = std::env::current_exe().unwrap();
        let mut out = Vec::new();
        for batch in modes.chunks(4) {
            let kids: Vec<_> = batch
                .iter()
                .map(|mode| {
                    let child = Process::new(&exe)
                        .args([CHILD, "--exact", "--ignored", "--nocapture"])
                        .args(["--test-threads", "1"])
                        .env(MODE_ENV, mode)
                        .env_remove("NEXTEST_TEST_THREADS")
                        .stdout(Stdio::piped())
                        .stderr(Stdio::piped())
                        .spawn()
                        .unwrap();
                    ((*mode).to_owned(), child)
                })
                .collect();
            for (mode, mut child) in kids {
                let stdout = child.stdout.take().unwrap();
                let stderr = child.stderr.take().unwrap();
                let err = std::thread::spawn(move || {
                    BufReader::new(stderr)
                        .lines()
                        .map_while(Result::ok)
                        .collect::<Vec<_>>()
                });
                // Read to the end: a closed pipe would fail the child's own test output.
                let line = BufReader::new(stdout).lines().map_while(Result::ok).fold(
                    String::new(),
                    |found, l| {
                        if found.is_empty() && l.contains(CHILD_OK) {
                            l
                        } else {
                            found
                        }
                    },
                );
                let status = child.wait().unwrap();
                let err = err.join().unwrap();
                if !status.success() {
                    eprintln!("child `{mode}` failed ({status}):\n{}", err.join("\n"));
                }
                out.push((mode, status, line));
            }
        }
        out
    }

    /// Done-when 1: quitting while an OCCT job runs (INS-03 mass properties, SOL-21 setback
    /// fillet preview), through the window close and through the harness drop at the end of
    /// the test, exits cleanly every time (`AMG_UI30_RUNS` per job kind, default 50).
    #[test]
    fn quitting_during_occt_jobs_exits_cleanly() {
        let n = runs();
        let mut modes = Vec::new();
        for i in 0..n {
            let how = if i % 2 == 0 { "close" } else { "drop" };
            modes.push(format!("props:{how}"));
            modes.push(format!("fillet:{how}"));
        }
        let modes: Vec<&str> = modes.iter().map(String::as_str).collect();
        let t0 = Instant::now();
        let results = run_children(&modes);
        let mut failed = Vec::new();
        for (mode, status, line) in &results {
            if !status.success() || line.is_empty() {
                failed.push(format!("{mode}: {status}"));
            }
        }
        for job in ["props", "fillet"] {
            let ok = results
                .iter()
                .filter(|(m, s, l)| m.starts_with(job) && s.success() && !l.is_empty())
                .count();
            println!("UI-30 {job}: {ok}/{n} clean exits");
        }
        for (_, _, line) in results.iter().take(8) {
            println!("  {line}");
        }
        println!(
            "UI-30: {} children in {:.1} s",
            results.len(),
            t0.elapsed().as_secs_f64()
        );
        assert!(failed.is_empty(), "unclean exits: {failed:?}");
    }
}
