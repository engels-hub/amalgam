//! AM-08: the support preview of the Manufacture workspace (`AppHarness`, kittest).
//!
//! - Support Preview runs `amg_am::supports` for the plate as a job: the Plate panel gets a
//!   Supports block (points, unsupported by reason, branches, material volume next to the
//!   AM-02 estimate, raft for resin, time); the plate shows the trees as shaded geometry and
//!   markers where support is missing; turning it off removes them;
//! - resin: Export with supports writes each item's tree and raft into its object;
//! - the budget: a 100 k-tri sphere is previewed as a job with the busy spinner in the panel
//!   and short frames; a move while it runs supersedes it and the result is for the newest
//!   placement.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "test code"
)]

#[path = "../../amg-am/tests/overhang_shapes/mod.rs"]
mod overhang_shapes;

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_am::machine::MachineKey;
use amg_am::supports::Unsupported;
use amg_core::glam::DVec3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, ExtKey,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_features::am::setups;
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::am::settings::{self, AmSettings};
use amg_ui::am::supports::{self, MAX_PREVIEW_TRIS};
use amg_ui::am::{
    AM, AmLayer, EXPORT_3MF, ItemStatus, MOVE_ROTATE, MoveRotateDialog, NEW_SETUP, NewSetupDialog,
    SUPPORTS_TOGGLE,
};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use amg_ui::testing::{AppHarness, FakeFileDialog};
use overhang_shapes::box_union;
use serde::{Deserialize, Serialize};

const MARS: &str = "builtin:elegoo/mars-3-pro";
const KE: &str = "builtin:creality/ender-3-v3-ke";

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TestMesh {
    key: usize,
}

impl amg_doc::Feature for TestMesh {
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

amg_doc::register_feature!(TestMesh, "uitest.am08_source", version = 1);

fn link() {
    amg_features::mesh::link();
    amg_features::io::link();
    amg_features::am::link();
}

fn newest_mesh_body(ev: &Evaluated) -> Option<BodyId> {
    ev.bodies()
        .filter(|(_, b)| matches!(b.geom, BodyGeom::Mesh(_)))
        .map(|(id, _)| id)
        .max()
}

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Mesh".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(TestMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    newest_mesh_body(h.document().evaluated()).expect("a mesh body")
}

fn temp_dir(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("amg-am08-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn configure(dir: &Path) {
    settings::set_settings_path(Some(dir.join("am-settings.json")));
    settings::save(AmSettings {
        slicer: None,
        handoff_dir: Some(dir.join("handoff")),
        machines_dir: Some(dir.join("machines")),
    });
}

fn select(h: &mut AppHarness, bodies: &[BodyId]) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    for b in bodies {
        sel.add(
            SelItem::from_target(PickTarget::Body {
                body: *b,
                instance: 0,
                sub: None,
            })
            .unwrap(),
        );
    }
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
    h.drive_until_idle();
}

fn new_setup(h: &mut AppHarness, bodies: &[BodyId], machine: &str) -> ExtKey {
    select(h, bodies);
    h.run_command(NEW_SETUP);
    h.kittest().step();
    {
        let d = h.app_mut().dialog_mut::<NewSetupDialog>().expect("dialog");
        d.machine = MachineKey(machine.to_owned());
    }
    click(h, "OK");
    setups(h.document().design()).last().unwrap().0.clone()
}

fn enter(h: &mut AppHarness) {
    h.app_mut().set_workspace(AM);
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
}

fn layer(h: &AppHarness) -> &AmLayer {
    h.app().doc_layer::<AmLayer>().expect("plate layer")
}

fn status(h: &AppHarness, body: BodyId) -> ItemStatus {
    layer(h)
        .status()
        .iter()
        .find(|s| s.body == body)
        .cloned()
        .expect("item status")
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

/// Steps frames like a continuously repainting event loop until the app is idle.
fn step_until_idle(h: &mut AppHarness) {
    let t0 = Instant::now();
    loop {
        h.kittest().step();
        let app = h.app();
        let idle = app.jobs().jobs().is_empty()
            && app.scene().pending() == 0
            && !app.input_busy()
            && matches!(
                app.active_document().document.recompute_status(),
                amg_doc::RecomputeStatus::Idle
            )
            && app.doc_layer::<AmLayer>().is_none_or(|l| !l.busy());
        if idle {
            h.kittest().step();
            h.kittest().step();
            return;
        }
        assert!(t0.elapsed() < Duration::from_secs(300), "did not settle");
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// A shelf (top plate on a corner post) with a thin rib under the top plate next to the post,
/// so a few support points have no room for a tip.
fn test_part() -> IndexedMesh {
    box_union(&[
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(30.0, 30.0, 5.0)),
        (DVec3::new(0.0, 0.0, 5.0), DVec3::new(5.0, 5.0, 20.0)),
        (DVec3::new(0.0, 0.0, 20.0), DVec3::new(30.0, 30.0, 23.0)),
        (DVec3::new(5.0, 0.0, 18.8), DVec3::new(30.0, 0.6, 20.0)),
    ])
}

const PANEL_ROWS: [&str; 5] = [
    "Support points",
    "Unsupported",
    "Branches",
    "Support volume",
    "Time",
];

#[test]
fn support_preview_draws_trees_and_missing_points_and_fills_the_panel() {
    configure(&temp_dir("toggle"));
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, test_part());
    new_setup(&mut h, &[body], KE);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;
    h.kittest().step();
    let base = h.app().tool_overlays().primitive_count();
    assert!(layer(&h).supports().results().is_empty(), "no job before");
    assert_eq!(layer(&h).supports().counters().spawned, 0);
    assert!(h.kittest().query_by_label("Support points").is_none());

    h.run_command(SUPPORTS_TOGGLE);
    step_until_idle(&mut h);
    let r = layer(&h)
        .supports()
        .result(item)
        .expect("a support preview")
        .clone();
    for (l, v) in supports::report_rows(&r) {
        eprintln!("{l}: {v}");
    }
    let s = &r.tree.stats;
    assert!(s.points >= 50, "{s:?}");
    // Everything under the top plate stands on the base (the part).
    assert!(s.part_feet >= 1 && s.merges >= 1, "{s:?}");
    assert!(s.volume > 0.0);
    let est = r.estimate.expect("AM-02 estimate");
    assert!(est > 0.0);
    // FFF: no raft; the tree is shaded in bands and every unsupported point has a marker.
    assert!(r.tree.raft.is_none());
    assert!(r.view.lines.is_empty() && r.view.bands.len() >= 2);
    assert_eq!(r.view.missing.len(), s.unsupported);
    let tris: usize = r.view.bands.iter().map(|b| b.1.tris.len()).sum();
    assert_eq!(tris, r.tree.mesh.tris.len());
    assert_eq!(layer(&h).supports_shown().len(), 1);
    h.kittest().step();
    let with = h.app().tool_overlays().primitive_count();
    let kinds = [Unsupported::NoRoomForTip, Unsupported::Blocked]
        .iter()
        .filter(|k| r.view.missing.iter().any(|m| m.1 == **k))
        .count();
    assert!(
        with >= base + r.view.bands.len() + kinds,
        "{with} vs {base} + {} bands + {kinds} marker sets",
        r.view.bands.len()
    );
    for l in PANEL_ROWS {
        assert!(h.kittest().query_by_label(l).is_some(), "panel row {l}");
    }
    assert!(
        h.kittest().query_by_label("Raft").is_none(),
        "FFF: no raft row"
    );
    assert!(
        h.kittest().query_by_label("Export with supports").is_none(),
        "FFF: no export option"
    );
    if s.unsupported > 0 {
        assert!(
            h.kittest()
                .query_by_label_contains("red = no room for a contact tip")
                .is_some()
        );
    }

    // Off: no trees or markers, no rows.
    h.run_command(SUPPORTS_TOGGLE);
    step_until_idle(&mut h);
    h.kittest().step();
    assert_eq!(h.app().tool_overlays().primitive_count(), base);
    assert!(h.kittest().query_by_label("Support points").is_none());
    supports::set_preview_enabled(false);
}

#[test]
fn resin_preview_has_a_raft_and_export_with_supports_writes_the_trees() {
    let dir = temp_dir("resin");
    configure(&dir);
    let mut h = AppHarness::new();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    let part = test_part();
    let part_tris = part.tris.len();
    let body = add_mesh(&mut h, part);
    new_setup(&mut h, &[body], MARS);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;

    h.run_command(SUPPORTS_TOGGLE);
    step_until_idle(&mut h);
    let r = layer(&h).supports().result(item).expect("preview").clone();
    for (l, v) in supports::report_rows(&r) {
        eprintln!("{l}: {v}");
    }
    // Lifted 5 mm (the Mars default): a raft, and the bottom is supported too.
    assert!(r.tree.elevated && r.tree.raft.is_some());
    assert!(r.tree.stats.raft_volume > 0.0);
    h.kittest().step();
    assert!(h.kittest().query_by_label("Raft").is_some());

    // Without the option the export holds the part only.
    let target = dir.join("plain");
    fake.answer(Some(target.clone()));
    h.run_command(EXPORT_3MF);
    step_until_idle(&mut h);
    let plain = layer(&h).last_output().cloned().expect("exported");
    assert_eq!(plain.triangles, part_tris);

    // With it: part + tree + raft in the item's object.
    click(&mut h, "Export with supports");
    assert!(supports::export_with_supports());
    let target = dir.join("with");
    fake.answer(Some(target.clone()));
    h.run_command(EXPORT_3MF);
    step_until_idle(&mut h);
    let out = layer(&h).last_output().cloned().expect("exported");
    assert_eq!(out.path, target.with_extension("3mf"));
    assert_eq!(out.objects, 1);
    let tree_tris = r.tree.export_mesh().tris.len();
    assert_eq!(out.triangles, part_tris + tree_tris);
    eprintln!(
        "export: {} → {} triangles ({} support)",
        plain.triangles, out.triangles, tree_tris
    );
    supports::set_export_with_supports(false);
    supports::set_preview_enabled(false);
}

#[test]
fn timing_support_preview_of_a_100k_sphere_is_a_job_with_a_spinner_and_short_frames() {
    configure(&temp_dir("timing"));
    // App-sized job pools (the harness default is 2 + 1 threads).
    let mut h = AppHarness::builder().job_threads(0, 0).build();
    // The MESH-28 benchmark sphere (100 820 tris) scaled to r = 30 mm.
    let m = amg_mesh::corpus::bench::benchmark_sphere(amg_mesh::corpus::bench::BenchSize::K100, 3);
    let m = IndexedMesh::new(m.positions.iter().map(|p| *p * 3.0).collect(), m.tris).unwrap();
    let body = add_mesh(&mut h, m);
    new_setup(&mut h, &[body], MARS);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;

    let t0 = Instant::now();
    h.app_mut().request_command(SUPPORTS_TOGGLE);
    let mut frames = Vec::new();
    let mut spinner = false;
    loop {
        let f = Instant::now();
        h.kittest().step();
        frames.push(f.elapsed());
        if layer(&h).supports().busy()
            && h.kittest()
                .query_by_label_contains("Generating supports…")
                .is_some()
        {
            spinner = true;
        }
        if layer(&h).supports().result(item).is_some() {
            break;
        }
        assert!(t0.elapsed() < Duration::from_secs(120), "no result");
        std::thread::sleep(Duration::from_millis(2));
    }
    let total = t0.elapsed();
    let r = layer(&h).supports().result(item).unwrap().clone();
    // Frames while the tree is shown.
    let mut shown = Vec::new();
    for _ in 0..60 {
        let f = Instant::now();
        h.kittest().step();
        shown.push(f.elapsed());
    }
    let stats = |v: &mut Vec<Duration>| {
        v.sort();
        (
            v[v.len() / 2].as_secs_f64() * 1e3,
            v[v.len() * 99 / 100].as_secs_f64() * 1e3,
            v.last().unwrap().as_secs_f64() * 1e3,
        )
    };
    let (p50, p99, max) = stats(&mut frames);
    let (s50, s99, smax) = stats(&mut shown);
    let s = &r.tree.stats;
    let tree_time: Duration = s.timings.iter().sum();
    eprintln!(
        "AM-08 100k sphere r = 30 mm (resin): preview after {:.2} s (job {:.2} s, tree {:.3} s: points {:.3}, tree {:.3}, mesh {:.3}; {} points, {} unsupported, {} tris); {} frames while generating: p50 {p50:.2} ms, p99 {p99:.2} ms, max {max:.2} ms; with the tree drawn: p50 {s50:.2} ms, p99 {s99:.2} ms, max {smax:.2} ms; spinner seen {spinner}",
        total.as_secs_f64(),
        r.elapsed.as_secs_f64(),
        tree_time.as_secs_f64(),
        s.timings[0].as_secs_f64(),
        s.timings[1].as_secs_f64(),
        s.timings[2].as_secs_f64(),
        s.points,
        s.unsupported,
        s.triangles,
        frames.len(),
    );
    assert!(s.points > 0 && s.triangles <= MAX_PREVIEW_TRIS);
    assert!(
        spinner || r.elapsed < Duration::from_millis(100),
        "the panel shows the busy spinner while the preview runs"
    );
    if strict_timing() {
        assert!(tree_time < Duration::from_secs(3), "{tree_time:?}");
        assert!(s99 < 16.0, "frames with the tree: p99 {s99:.2} ms");
    }
    step_until_idle(&mut h);
    let c0 = layer(&h).supports().counters();

    // A move (Move/Rotate live preview): a new preview; a second move while it runs
    // supersedes it.
    select(&mut h, &[body]);
    h.app_mut().request_command(MOVE_ROTATE);
    step_until_idle(&mut h);
    let set_tilt = |h: &mut AppHarness, deg: f64| {
        h.app_mut()
            .dialog_mut::<MoveRotateDialog>()
            .expect("dialog")
            .fields
            .tilt_x = deg;
    };
    set_tilt(&mut h, 30.0);
    let t1 = Instant::now();
    loop {
        h.kittest().step();
        if layer(&h).supports().busy() {
            break;
        }
        assert!(
            t1.elapsed() < Duration::from_secs(30),
            "no preview after the move"
        );
    }
    set_tilt(&mut h, 50.0);
    h.kittest().step();
    h.kittest().step();
    let c1 = layer(&h).supports().counters();
    assert!(c1.superseded > c0.superseded, "{c0:?} → {c1:?}");
    step_until_idle(&mut h);
    let fin = h
        .app()
        .dialog::<MoveRotateDialog>()
        .map(|d| d.placement())
        .unwrap();
    let r2 = layer(&h).supports().result(item).unwrap();
    assert_eq!(r2.placement, fin, "the result is for the newest placement");
    eprintln!(
        "AM-08 move: {c0:?} → {:?}; re-preview {:.2} s",
        layer(&h).supports().counters(),
        r2.elapsed.as_secs_f64()
    );
    supports::set_preview_enabled(false);
}
