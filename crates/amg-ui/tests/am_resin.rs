//! AM-15: the resin checks of the Manufacture workspace (`AppHarness`, kittest).
//!
//! - on a resin machine, Printability Check also runs `amg_am::resin` for the plate as a job:
//!   the Plate panel gets a Resin block (suction cups, trapped resin, cavities with drain
//!   suggestions, peak cross-section, islands) and the cross-section plot; the plate shows the
//!   pocket highlights, drain/vent markers with labels and the peak outline; turning it off
//!   removes them; an FFF machine runs no resin job;
//! - the budget: a hollowed 1 M-tri sphere (2 M triangles with its inner shell) is checked as a
//!   job with the busy spinner in the panel and short frames; a move during the check
//!   supersedes it and the result is for the newest placement.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "test code"
)]

#[path = "../../amg-am/tests/resin_shapes/mod.rs"]
mod resin_shapes;

use std::f64::consts::PI;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_am::machine::MachineKey;
use amg_core::glam::DVec3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, ExtKey,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_features::am::setups;
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::am::printability;
use amg_ui::am::resin::{self, PLOT_POINTS};
use amg_ui::am::settings::{self, AmSettings};
use amg_ui::am::{
    AM, AmLayer, ItemStatus, MOVE_ROTATE, MoveRotateDialog, NEW_SETUP, NewSetupDialog,
    PRINTABILITY_TOGGLE,
};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use resin_shapes::{concat, cup, flip, hollow_sphere};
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

amg_doc::register_feature!(TestMesh, "uitest.am15_source", version = 1);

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
    let d = std::env::temp_dir().join(format!("amg-am15-{tag}-{}", std::process::id()));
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

fn translated(m: &IndexedMesh, d: DVec3) -> IndexedMesh {
    IndexedMesh::new(m.positions.iter().map(|p| *p + d).collect(), m.tris.clone()).unwrap()
}

/// An upside-down cup (opening towards the plate: trapped resin) beside a hollow sphere (an
/// enclosed cavity), one body.
fn test_part() -> IndexedMesh {
    let c = cup(12.0, 10.0, 20.0, 2.0, 192);
    // Upside down: z → 25 − z, y → −y (a half turn about X keeps the orientation).
    let down = IndexedMesh::new(
        c.positions
            .iter()
            .map(|p| DVec3::new(p.x, -p.y, 25.0 - p.z))
            .collect(),
        c.tris.clone(),
    )
    .unwrap();
    concat(&[
        down,
        translated(
            &hollow_sphere(10.0, 8.0, 96, 192),
            DVec3::new(40.0, 0.0, 15.0),
        ),
    ])
}

#[test]
fn resin_check_highlights_pockets_marks_drains_and_plots_the_layers() {
    configure(&temp_dir("toggle"));
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, test_part());
    new_setup(&mut h, &[body], MARS);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;
    h.kittest().step();
    let base = h.app().tool_overlays().primitive_count();
    let base_labels = h.app().tool_overlays().label_count();
    assert!(layer(&h).resin().results().is_empty(), "no job before");

    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    let r = layer(&h)
        .resin()
        .result(item)
        .expect("a resin result")
        .clone();
    let rep = &r.report;
    for (l, v) in resin::report_rows(rep) {
        eprintln!("{l}: {v}");
    }
    eprintln!("resin check {:.3} s", r.elapsed.as_secs_f64());
    // Elevated by the Mars default (5 mm): the cup's resin is trapped, the sphere is a cavity.
    assert!(!rep.on_plate);
    assert_eq!(rep.trapped.len(), 1, "{:?}", rep.trapped);
    let want = PI * 100.0 * 18.0;
    assert!((rep.trapped[0].volume - want).abs() / want < 0.02);
    assert_eq!(rep.cavities.len(), 1);
    let d = rep.cavities[0].drain.as_ref().expect("drain");
    assert_eq!(d.direction, DVec3::NEG_Z);
    assert!((d.position.z - rep.cavities[0].lowest.z).abs() < 1e-9);
    assert!(rep.cavities[0].vent.is_some());
    // The sphere seals against the film while it prints.
    assert_eq!(rep.suction_cups.len(), 1);
    assert!(rep.peak.is_some());
    // The highlight: trapped (cup inside) and cavity (inner shell), no overlap with suction.
    let hl = &r.highlight;
    assert!(!hl.trapped.tris.is_empty() && !hl.cavity.tris.is_empty());
    assert!(
        hl.suction.tris.is_empty(),
        "the sphere's inner shell shows as a cavity"
    );
    assert!(!hl.plot.is_empty() && hl.plot.len() <= PLOT_POINTS);
    assert_eq!(layer(&h).resin_shown().len(), 1);
    let (drains, vents, _) = resin::markers(rep);
    assert_eq!((drains.len(), vents.len()), (1, 1));
    // The AM-07 check ran too.
    assert!(layer(&h).printability().result(item).is_some());
    // The plate: highlights, peak outline, markers and the drain / vent labels.
    h.kittest().step();
    let o = h.app().tool_overlays();
    assert!(
        o.primitive_count() >= base + 3 + 2 + 2,
        "{} vs {base}",
        o.primitive_count()
    );
    assert!(o.label_count() >= base_labels + 2);
    // The Plate panel: the Resin block and the plot.
    for l in [
        "Suction cups",
        "Trapped resin",
        "Enclosed cavities",
        "Peak cross-section",
        "Islands",
        "Cross-section per layer",
    ] {
        assert!(h.kittest().query_by_label(l).is_some(), "panel row {l}");
    }
    assert!(
        h.kittest()
            .query_by_label_contains("drain Ø3.0 mm")
            .is_some()
    );

    // Off: no highlights or markers.
    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    h.kittest().step();
    assert_eq!(h.app().tool_overlays().primitive_count(), base);
    assert!(h.kittest().query_by_label("Trapped resin").is_none());
    printability::set_check_enabled(false);
}

#[test]
fn an_fff_machine_runs_no_resin_check() {
    configure(&temp_dir("fff"));
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, test_part());
    new_setup(&mut h, &[body], KE);
    enter(&mut h);
    step_until_idle(&mut h);
    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    let item = status(&h, body).item;
    assert!(layer(&h).printability().result(item).is_some());
    assert!(layer(&h).resin().results().is_empty());
    assert_eq!(layer(&h).resin().counters().spawned, 0);
    h.kittest().step();
    assert!(h.kittest().query_by_label("Trapped resin").is_none());
    printability::set_check_enabled(false);
}

#[test]
fn timing_resin_check_of_a_hollowed_1m_sphere_is_a_job_with_a_spinner_and_short_frames() {
    configure(&temp_dir("timing"));
    // App-sized job pools (the harness default is 2 + 1 threads).
    let mut h = AppHarness::builder().job_threads(0, 0).build();
    let outer =
        amg_mesh::corpus::bench::benchmark_sphere(amg_mesh::corpus::bench::BenchSize::M1, 3);
    let c = {
        let b = outer.aabb();
        (b.min + b.max) * 0.5
    };
    let inner = IndexedMesh::new(
        outer.positions.iter().map(|p| c + (*p - c) * 0.8).collect(),
        outer.tris.clone(),
    )
    .unwrap();
    let body = add_mesh(&mut h, concat(&[outer, flip(&inner)]));
    new_setup(&mut h, &[body], MARS);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;

    let t0 = Instant::now();
    h.app_mut().request_command(PRINTABILITY_TOGGLE);
    let mut frames = Vec::new();
    let mut spinner = false;
    loop {
        let f = Instant::now();
        h.kittest().step();
        frames.push(f.elapsed());
        if layer(&h).resin().busy()
            && h.kittest()
                .query_by_label_contains("Resin check…")
                .is_some()
        {
            spinner = true;
        }
        if layer(&h).resin().result(item).is_some() {
            break;
        }
        assert!(t0.elapsed() < Duration::from_secs(120), "no result");
        std::thread::sleep(Duration::from_millis(2));
    }
    let total = t0.elapsed();
    let r = layer(&h).resin().result(item).unwrap().clone();
    // Frames while the highlight is shown.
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
    let hl = &r.highlight;
    eprintln!(
        "AM-15 hollow 1M sphere ({} tris): resin result after {:.2} s (job {:.2} s: slice {:.2} s, grid+floods {:.2} s, rest {:.2} s; {} layers, cell {:.3} mm); {} frames while checking: p50 {p50:.2} ms, p99 {p99:.2} ms, max {max:.2} ms; with highlights ({} + {} + {} tris, thinned {}): p50 {s50:.2} ms, p99 {s99:.2} ms, max {smax:.2} ms; spinner seen {spinner}",
        2 * 1_003_520,
        total.as_secs_f64(),
        r.elapsed.as_secs_f64(),
        r.report.timings[0].as_secs_f64(),
        r.report.timings[1].as_secs_f64(),
        r.report.timings[2].as_secs_f64(),
        r.report.layers.len(),
        r.report.grid.cell,
        frames.len(),
        hl.cavity.tris.len(),
        hl.suction.tris.len(),
        hl.trapped.tris.len(),
        hl.thinned,
    );
    assert_eq!(r.report.cavities.len(), 1);
    assert!(
        spinner,
        "the panel shows the busy spinner while the check runs"
    );
    if strict_timing() {
        assert!(total < Duration::from_secs(15), "{total:?}");
        assert!(s99 < 16.0, "frames with the highlight: p99 {s99:.2} ms");
    }
    step_until_idle(&mut h);
    let c0 = layer(&h).resin().counters();
    assert_eq!(c0.index_builds, 1);

    // A move (Move/Rotate live preview): a new check that reuses the index; a second move
    // while it runs supersedes it.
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
        if layer(&h).resin().busy() {
            break;
        }
        assert!(
            t1.elapsed() < Duration::from_secs(30),
            "no check after the move"
        );
    }
    set_tilt(&mut h, 50.0);
    h.kittest().step();
    h.kittest().step();
    let c1 = layer(&h).resin().counters();
    assert!(c1.superseded > c0.superseded, "{c0:?} → {c1:?}");
    step_until_idle(&mut h);
    let fin = h
        .app()
        .dialog::<MoveRotateDialog>()
        .map(|d| d.placement())
        .unwrap();
    let r2 = layer(&h).resin().result(item).unwrap();
    assert_eq!(r2.placement, fin, "the result is for the newest placement");
    assert_eq!(
        layer(&h).resin().counters().index_builds,
        1,
        "index cached per mesh"
    );
    eprintln!(
        "AM-15 move: {c0:?} → {:?}; re-check {:.2} s",
        layer(&h).resin().counters(),
        r2.elapsed.as_secs_f64()
    );
    printability::set_check_enabled(false);
}
