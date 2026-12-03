//! UI-29 Done-when 4: the audit of UI-thread work. Every registered command runs on a corpus
//! mesh body (the largest fetched corpus mesh ≤ 1 M faces, else a 98 k-face geodesic sphere),
//! with the body selected, and every UI frame from the click until its jobs are done is timed;
//! a command that leaves a tool active is then committed with its defaults (the OK path), and
//! that commit plus the frames until its recompute and jobs end are timed too.
//! The table goes to stderr (`--no-capture`) and into the S11 Refinement log; a command whose
//! frame exceeds 100 ms fails the test (the owner rule: such work is a job with feedback).
//!
//! The file commands (UI-19 measures its own open/save frames, Done-when 4 there) and commands
//! that close the document or the app are skipped. Un-fetched git-LFS corpus files are skipped
//! unless `AMG_REQUIRE_TESTDATA=1`.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, Feature,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_mesh::IndexedMesh;
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, read_mesh};
use amg_ui::testing::{AppHarness, FakeFileDialog};
use amg_ui::{CommitBatch, FinishReason, PickTarget, SelItem};
use serde::{Deserialize, Serialize};

/// The audit's threshold.
const BUDGET: Duration = Duration::from_millis(100);

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

/// A mesh body from [`MESHES`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct AuditMesh {
    key: usize,
}

impl Feature for AuditMesh {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let m = Arc::clone(&MESHES.lock().unwrap()[self.key]);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(m),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(AuditMesh, "uitest.ui29_audit_mesh", version = 1);

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").as_deref() == Ok("1")
}

/// The largest fetched corpus mesh with at most `max_faces` faces.
fn corpus_mesh(max_faces: usize) -> Option<(String, IndexedMesh)> {
    let manifest = Manifest::load().expect("corpus.toml");
    let root = corpus_root();
    let mut entries: Vec<_> = manifest
        .meshes
        .iter()
        .filter(|e| e.faces <= max_faces)
        .collect();
    entries.sort_by_key(|e| std::cmp::Reverse(e.faces));
    for e in entries {
        match e.locate(&root) {
            FileStatus::Ready(p) => {
                if let Ok(m) = read_mesh(&p) {
                    return Some((e.id.clone(), m));
                }
            }
            FileStatus::LfsPointer(p) => assert!(
                !require_testdata(),
                "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                p.display()
            ),
            FileStatus::NotFetched(_) => {}
            FileStatus::Missing(p) => panic!("committed corpus file {} is missing", p.display()),
        }
    }
    None
}

fn mesh_body(ev: &Evaluated) -> Option<BodyId> {
    ev.bodies()
        .filter(|(_, b)| matches!(b.geom, BodyGeom::Mesh(_)))
        .map(|(id, _)| id)
        .max()
}

fn add_mesh(h: &mut AppHarness, key: usize) -> BodyId {
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Mesh".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(AuditMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    mesh_body(h.document().evaluated()).expect("a mesh body")
}

fn select(h: &mut AppHarness, body: BodyId) {
    let item = SelItem::from_target(PickTarget::Body {
        body,
        instance: 0,
        sub: None,
    })
    .unwrap();
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    sel.add(item);
}

/// Commands not run by the audit, with the reason.
fn skipped(id: &str) -> Option<&'static str> {
    if id.starts_with("file.") {
        return Some("file operation (UI-19 Done-when 4 times its frames)");
    }
    if id.contains("quit") || id.contains("exit") || id.contains("close") {
        return Some("closes the document or the app");
    }
    None
}

struct Row {
    id: &'static str,
    label: String,
    enabled: bool,
    frames: usize,
    max: Duration,
    jobs: bool,
    busy_for: Duration,
    /// Max UI-thread time of committing the tool (OK) and the frames after it.
    commit: Option<Duration>,
}

#[test]
fn audit_every_command_frame_time_on_a_corpus_mesh() {
    amg_features::mesh::link();
    amg_features::io::link();
    amg_features::solid::link();
    amg_features::sketch::link();
    amg_features::construct::link();
    amg_features::assembly::link();
    amg_features::am::link();
    amg_features::implicit::link();
    let (name, mesh) = corpus_mesh(1_000_000).unwrap_or_else(|| {
        eprintln!("SKIP corpus: no fetched corpus mesh; using a 98 k-face geodesic sphere");
        (
            "geodesic_sphere_k70".to_owned(),
            amg_mesh::corpus::bench::geodesic_sphere(70, 25.0, None),
        )
    });
    let faces = mesh.tris.len();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(mesh));
        t.len() - 1
    };
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 900.0))
        .build();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake);
    h.drive_until_idle();
    let mut body = add_mesh(&mut h, key);
    let home = h.app().documents()[0].id;

    let mut ids: Vec<(&'static str, String)> = h
        .app()
        .registry()
        .commands()
        .map(|c| (c.id.0, c.label.to_string()))
        .collect();
    ids.sort();
    let mut rows = Vec::new();
    let mut skips = Vec::new();
    for (id, label) in ids {
        if let Some(why) = skipped(id) {
            skips.push((id, why));
            continue;
        }
        select(&mut h, body);
        h.kittest().step();
        let enabled = h
            .app()
            .command_enablement(amg_ui::CmdId(id))
            .is_some_and(|e| e.is_enabled());
        h.app_mut().request_command(amg_ui::CmdId(id));
        let t0 = Instant::now();
        let mut max = Duration::ZERO;
        let mut frames = 0usize;
        let mut jobs = false;
        let mut busy_for = Duration::ZERO;
        // At least 10 frames, then until the jobs it started are done (cap 20 s).
        loop {
            let t = Instant::now();
            h.kittest().step();
            max = max.max(t.elapsed());
            frames += 1;
            let running = !h.app().jobs().jobs().is_empty();
            if running {
                jobs = true;
                busy_for = t0.elapsed();
            }
            if frames >= 10 && !running {
                break;
            }
            if t0.elapsed() > Duration::from_secs(20) {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        // OK path: commit the tool with its defaults (the commit is UI-thread work in the
        // frame it happens in), then frames until its recompute and jobs are done.
        let mut commit = None;
        if h.app().active_tool().is_some() {
            let t = Instant::now();
            h.app_mut().finish_tool(FinishReason::Commit);
            let finish = t.elapsed();
            let mut cmax = finish;
            let t1 = Instant::now();
            let mut n = 0usize;
            loop {
                let t = Instant::now();
                h.kittest().step();
                cmax = cmax.max(t.elapsed());
                n += 1;
                let running = !h.app().jobs().jobs().is_empty()
                    || h.app().documents().iter().any(|d| {
                        matches!(
                            d.document.recompute_status(),
                            amg_doc::RecomputeStatus::Running { .. }
                                | amg_doc::RecomputeStatus::Stale
                        )
                    });
                if (n >= 5 && !running) || t1.elapsed() > Duration::from_secs(20) {
                    break;
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            if cmax > Duration::from_millis(16) {
                eprintln!(
                    "OK path of `{id}`: finish_tool {:.1} ms, max frame after it {:.1} ms",
                    finish.as_secs_f64() * 1e3,
                    cmax.as_secs_f64() * 1e3
                );
            }
            commit = Some(cmax);
        }
        rows.push(Row {
            id,
            label,
            enabled,
            frames,
            max,
            jobs,
            busy_for,
            commit,
        });
        // Clean up: end the tool, close popups, drop toasts, back to the mesh document.
        if h.app().active_tool().is_some() {
            h.app_mut().finish_tool(FinishReason::Cancel);
        }
        for _ in 0..3 {
            h.key(egui::Key::Escape);
        }
        let toasts: Vec<u64> = h
            .app()
            .notifications()
            .items()
            .iter()
            .map(|t| t.id)
            .collect();
        for t in toasts {
            h.app_mut().dismiss_notification(t);
        }
        if h.app().documents().iter().any(|d| d.id == home) {
            h.app_mut().activate(home);
        }
        for _ in 0..3 {
            h.kittest().step();
        }
        match mesh_body(h.document().evaluated()) {
            Some(b) => body = b,
            None => body = add_mesh(&mut h, key),
        }
    }

    eprintln!("UI-29 audit on {name} ({faces} faces); frame = UI thread, debug build");
    eprintln!("| command | label | enabled | frames | max frame ms | job | busy ms | OK max ms |");
    eprintln!("|---|---|---|---|---|---|---|---|");
    for r in &rows {
        eprintln!(
            "| `{}` | {} | {} | {} | {:.1} | {} | {:.0} | {} |",
            r.id,
            r.label,
            if r.enabled { "yes" } else { "no" },
            r.frames,
            r.max.as_secs_f64() * 1e3,
            if r.jobs { "yes" } else { "-" },
            r.busy_for.as_secs_f64() * 1e3,
            r.commit.map_or_else(
                || "-".to_owned(),
                |c| format!("{:.1}", c.as_secs_f64() * 1e3)
            )
        );
    }
    for (id, why) in &skips {
        eprintln!("skipped `{id}`: {why}");
    }
    let over: Vec<String> = rows
        .iter()
        .filter(|r| r.max.max(r.commit.unwrap_or_default()) >= BUDGET)
        .map(|r| format!("{} ({:.0} ms)", r.id, r.max.as_secs_f64() * 1e3))
        .collect();
    eprintln!(
        "{} commands run, {} skipped, {} over {BUDGET:?}: {over:?}",
        rows.len(),
        skips.len(),
        over.len()
    );
    assert!(rows.len() > 50, "the registry's commands were audited");
    assert!(over.is_empty(), "UI-thread work over {BUDGET:?}: {over:?}");

    // UI-30: end as INS-05's crashing variant did, with the INS-03 mass-properties job still
    // running (every body; under `occt` the audit's solids are measured inside OCCT). No drain:
    // dropping the harness cancels and joins it before the process tears down OCCT's statics.
    h.app_mut().request_command(amg_ui::inspect::PROPERTIES_CMD);
    h.kittest().step();
    let running: Vec<String> = h
        .app()
        .jobs()
        .jobs()
        .iter()
        .map(|j| format!("{} ({:?})", j.label, j.state))
        .collect();
    eprintln!("UI-30: jobs running when the audit ends: {running:?}");
}
