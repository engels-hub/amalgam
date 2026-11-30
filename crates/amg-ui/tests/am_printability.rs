//! AM-07: the Printability Check of the Manufacture workspace (`AppHarness`, kittest).
//!
//! - the toggle runs `amg_am::printability` for the plate as a job, shows the MESH-11
//!   wall-thickness field overlay (thin walls red), lists thin walls, small features, layer
//!   islands and the longest bridge per item in the Plate panel and marks islands, small
//!   features and bridges on the plate; turning it off restores the material;
//! - moving an item re-slices without recomputing the thickness field, and a move while a check
//!   runs cancels it;
//! - the 1 M-tri budget: toggling the check on a 1 M-tri item gives the report within 10 s
//!   (asserted under `AMG_STRICT_TIMING=1`) while frames stay short.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    missing_docs,
    reason = "test code"
)]

#[path = "../../amg-am/tests/overhang_shapes/mod.rs"]
mod overhang_shapes;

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
use amg_render::{OutOfRange, Shading};
use amg_ui::CommitBatch;
use amg_ui::am::printability::{self, report_rows};
use amg_ui::am::settings::{self, AmSettings};
use amg_ui::am::{
    AM, AmLayer, ItemStatus, MOVE_ROTATE, MoveRotateDialog, NEW_SETUP, NewSetupDialog,
    PRINTABILITY_TOGGLE, command_ids,
};
use amg_ui::mesh::thickness::THIN_COLOR;
use amg_ui::pick::PickTarget;
use amg_ui::scene::{CpuSceneBackend, InstanceDesc};
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use overhang_shapes::box_union;
use serde::{Deserialize, Serialize};

const KCM: &str = "builtin:creality/ender-3-v3-ke-kcm";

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

amg_doc::register_feature!(TestMesh, "uitest.am07_source", version = 1);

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
    let d = std::env::temp_dir().join(format!("amg-am07-{tag}-{}", std::process::id()));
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

fn new_setup(h: &mut AppHarness, bodies: &[BodyId]) -> ExtKey {
    select(h, bodies);
    h.run_command(NEW_SETUP);
    h.kittest().step();
    {
        let d = h.app_mut().dialog_mut::<NewSetupDialog>().expect("dialog");
        d.machine = MachineKey(KCM.to_owned());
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

fn cpu_backend(h: &AppHarness) -> &CpuSceneBackend {
    h.scene()
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .unwrap()
}

fn instance_of(h: &AppHarness, body: BodyId) -> InstanceDesc {
    let scene = h.scene();
    let keys = scene.pick_map().body_keys(body);
    cpu_backend(h)
        .instances()
        .find(|(_, i)| keys.contains(&i.key))
        .map(|(_, i)| i.clone())
        .expect("instance in the scene")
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

fn h_mesh(h: &AppHarness, body: BodyId) -> Arc<IndexedMesh> {
    match &h.document().evaluated().body(body).expect("body").geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        other => panic!("{other:?}"),
    }
}

fn b(min: [f64; 3], max: [f64; 3]) -> (DVec3, DVec3) {
    (DVec3::from(min), DVec3::from(max))
}

/// One body with every finding: a 30 mm bridge (pillars + deck), a block floating from z = 10,
/// a 0.6 mm fin (tiled so the thickness rays see its interior) and a 0.3 mm pin.
fn test_part() -> IndexedMesh {
    let mut boxes = vec![
        b([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
        b([40.0, 0.0, 0.0], [50.0, 10.0, 10.0]),
        b([0.0, 0.0, 10.0], [50.0, 10.0, 12.0]),
        b([60.0, 0.0, 10.0], [70.0, 10.0, 15.0]),
        b([0.0, 20.0, 0.0], [20.0, 30.0, 2.0]),
        b([30.0, 20.0, 0.0], [40.0, 30.0, 2.0]),
        b([32.0, 22.0, 2.0], [32.3, 22.3, 5.0]),
    ];
    for i in 0..20 {
        for k in 0..6 {
            let (x, z) = (f64::from(i), 2.0 + f64::from(k));
            boxes.push(b([x, 24.7, z], [x + 1.0, 25.3, z + 1.0]));
        }
    }
    box_union(&boxes)
}

#[test]
fn printability_check_reports_overlays_the_thickness_and_marks_findings() {
    configure(&temp_dir("toggle"));
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, test_part());
    new_setup(&mut h, &[body]);
    enter(&mut h);
    step_until_idle(&mut h);
    assert!(command_ids().contains(&PRINTABILITY_TOGGLE));
    assert!(
        layer(&h).printability().results().is_empty(),
        "no job before"
    );
    assert_eq!(cpu_backend(&h).field_count(), 0);

    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    assert!(printability::check_enabled());
    let item = status(&h, body).item;
    let r = layer(&h)
        .printability()
        .result(item)
        .expect("a printability result")
        .clone();
    let rep = &r.report;
    let rows = report_rows(rep);
    for (l, v) in &rows {
        eprintln!("{l}: {v}");
    }
    // Thin walls: the 0.6 mm fin (KCM: 0.4 mm nozzle, k = 2 → 0.8 mm).
    assert!(rep.thin_walls.flagged());
    assert!((rep.thin_walls.threshold - 0.8).abs() < 1e-9);
    // The thinnest is the 0.3 mm pin (its cone rays read ≈ 0.35 mm); the fin reads 0.6 mm.
    assert!(
        rep.thin_walls.min.unwrap() < 0.6 + 0.02,
        "{:?}",
        rep.thin_walls
    );
    let fin = rep
        .thickness
        .values
        .iter()
        .zip(&h_mesh(&h, body).positions)
        .filter(|(_, p)| {
            (p.y - 25.0).abs() < 0.31 && p.z > 2.5 && p.z < 7.5 && p.x > 1.0 && p.x < 19.0
        })
        .map(|(t, _)| *t)
        .fold(f64::INFINITY, f64::min);
    assert!((fin - 0.6).abs() <= 0.02, "fin interior reads {fin}");
    // The floating block: one island at the layer of z = 10 (± 1).
    assert_eq!(rep.islands.len(), 1, "{:?}", rep.islands);
    let first = rep.z_range.0;
    let expect = ((10.0 - first) / r.opts.layer_height).round() as i64;
    assert!(
        (i64::from(rep.islands[0].layer) - expect).abs() <= 1,
        "{:?}",
        rep.islands
    );
    // The bridge: 30 mm within a line width.
    let mb = rep.max_bridge().expect("a bridge");
    assert!((mb.length - 30.0).abs() <= r.opts.nozzle, "{}", mb.length);
    // The pin: one small feature.
    assert_eq!(rep.small_features.len(), 1, "{:?}", rep.small_features);
    assert!(
        rows.iter()
            .any(|(l, v)| *l == "Longest bridge" && v.starts_with("30.0 mm"))
    );

    // The overlay: the MESH-11 field with thin walls red, bound to the item's instance.
    let fields = h.scene().body_fields().cloned().expect("field overlay");
    let f = fields.get(&body).expect("the item's field");
    assert_eq!(f.binding.below, OutOfRange::Color(THIN_COLOR));
    assert!((f.binding.range.0 - 0.8).abs() < 1e-6);
    let n = h
        .document()
        .evaluated()
        .body(body)
        .map(|b| match &b.geom {
            BodyGeom::Mesh(m) => m.vertex_count(),
            _ => 0,
        })
        .unwrap();
    assert_eq!(f.upload.len() as usize, n);
    assert!(matches!(instance_of(&h, body).shading, Shading::Field(_)));
    assert_eq!(cpu_backend(&h).field_count(), 1);
    // Markers for the item at its shown placement.
    let shown = layer(&h).printability_shown();
    assert_eq!(shown.len(), 1);
    let (islands, smalls, bridges) = printability::markers(&shown[0].1);
    assert_eq!((islands.len(), smalls.len()), (1, 1));
    assert!(!bridges.is_empty());
    // The Plate panel lists it.
    h.kittest().step();
    assert!(h.kittest().query_by_label("Longest bridge").is_some());
    assert!(h.kittest().query_by_label("Layer islands").is_some());
    let c = layer(&h).printability().counters();
    assert_eq!(c.thickness_runs, 1);

    // Off: material again, no field, no markers.
    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    assert!(!printability::check_enabled());
    assert!(!matches!(instance_of(&h, body).shading, Shading::Field(_)));
    assert_eq!(cpu_backend(&h).field_count(), 0);
    // On again: the cached field is uploaded again, nothing is recomputed.
    h.run_command(PRINTABILITY_TOGGLE);
    step_until_idle(&mut h);
    assert!(matches!(instance_of(&h, body).shading, Shading::Field(_)));
    assert_eq!(layer(&h).printability().counters().thickness_runs, 1);
    printability::set_check_enabled(false);
}

#[test]
fn moving_an_item_reslices_without_recomputing_the_thickness_and_supersedes_a_running_check() {
    configure(&temp_dir("move"));
    // App-sized job pools (the harness default is 2 + 1 threads).
    let mut h = AppHarness::builder().job_threads(0, 0).build();
    let mut m =
        amg_mesh::corpus::bench::benchmark_sphere(amg_mesh::corpus::bench::BenchSize::M1, 3);
    for p in &mut m.positions {
        *p *= DVec3::new(2.0, 1.0, 0.6);
    }
    let body = add_mesh(&mut h, m);
    new_setup(&mut h, &[body]);
    enter(&mut h);
    step_until_idle(&mut h);
    let item = status(&h, body).item;

    // The 1 M budget: from the toggle to the report, as a job, with short frames.
    let t0 = Instant::now();
    h.app_mut().request_command(PRINTABILITY_TOGGLE);
    let mut frames = Vec::new();
    loop {
        let f = Instant::now();
        h.kittest().step();
        frames.push(f.elapsed());
        if layer(&h).printability().result(item).is_some() {
            break;
        }
        assert!(t0.elapsed() < Duration::from_secs(120), "no result");
        std::thread::sleep(Duration::from_millis(2));
    }
    let total = t0.elapsed();
    let r = layer(&h).printability().result(item).unwrap().clone();
    let slowest = frames
        .iter()
        .enumerate()
        .max_by_key(|(_, d)| **d)
        .map(|(i, _)| i)
        .unwrap();
    eprintln!("slowest frame: #{slowest} of {}", frames.len());
    frames.sort();
    let p99 = frames[frames.len() * 99 / 100];
    eprintln!(
        "AM-07 1 M tris: report after {:.2} s ({} layers; job {:.2} s: thickness {:.2} s, slice {:.2} s, layers {:.2} s); {} frames, p50 {:.2} ms, p99 {:.2} ms, max {:.2} ms",
        total.as_secs_f64(),
        r.report.layer_count,
        r.elapsed.as_secs_f64(),
        r.report.timings[0].as_secs_f64(),
        r.report.timings[1].as_secs_f64(),
        r.report.timings[2].as_secs_f64(),
        frames.len(),
        frames[frames.len() / 2].as_secs_f64() * 1e3,
        p99.as_secs_f64() * 1e3,
        frames.last().unwrap().as_secs_f64() * 1e3
    );
    if strict_timing() {
        assert!(total < Duration::from_secs(10), "{total:?}");
    }
    step_until_idle(&mut h);
    let c0 = layer(&h).printability().counters();
    assert_eq!(c0.thickness_runs, 1);

    // Move (Move/Rotate live preview): a new check that reuses the field.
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
        if layer(&h).printability().busy() {
            break;
        }
        assert!(
            t1.elapsed() < Duration::from_secs(30),
            "no check after the move"
        );
    }
    // Move again while it runs: the check is cancelled.
    set_tilt(&mut h, 50.0);
    h.kittest().step();
    h.kittest().step();
    let c1 = layer(&h).printability().counters();
    assert!(c1.superseded > c0.superseded, "{c0:?} → {c1:?}");
    step_until_idle(&mut h);
    let fin = h
        .app()
        .dialog::<MoveRotateDialog>()
        .map(|d| d.placement())
        .unwrap();
    let r2 = layer(&h).printability().result(item).unwrap();
    assert_eq!(r2.placement, fin, "the result is for the newest placement");
    let c2 = layer(&h).printability().counters();
    assert_eq!(c2.thickness_runs, 1, "the field is cached per mesh");
    assert!(Arc::ptr_eq(&r2.report.thickness, &r.report.thickness));
    eprintln!(
        "AM-07 move: {c0:?} → {c2:?}; re-check {:.2} s",
        r2.elapsed.as_secs_f64()
    );
    printability::set_check_enabled(false);
}
