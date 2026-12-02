//! IMP-13: implicit bodies in the viewport. The `amg-ui::implicit` tessellator displays them at
//! Preview / Normal / Fine through the scene adapter's jobs (latest-wins, never on the UI
//! thread); in the app the Implicit Primitive dialog creates one, the status bar shows the
//! display job, and the body is shown.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Aabb3, Point3};
use amg_doc::{BodyGeom, BodyId, Command, CreatedId, Document, FeatureBox, FeatureId};
use amg_features::implicit::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_ui::implicit::{ImplicitTessellator, display_cell_size};
use amg_ui::scene::{BodyTessellator, CpuSceneBackend, DisplayMesh, DisplayQuality, SceneAdapter};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;

fn jobs() -> JobSystem {
    JobSystem::new(JobSystemConfig::default()).unwrap()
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

fn adapter() -> SceneAdapter {
    SceneAdapter::new(
        Box::new(CpuSceneBackend::new()),
        amg_ui::UiRegistry::build().tessellators(),
    )
}

fn wait_idle(scene: &mut SceneAdapter) {
    let start = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        assert!(start.elapsed() < Duration::from_secs(300), "display hangs");
        std::thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(scene.take_failures(), Vec::new());
}

/// Recomputes and hands the events to the scene; returns how long `handle_events` took on
/// this (the UI) thread.
fn push(doc: &mut Document, scene: &mut SceneAdapter, jobs: &JobSystem) -> Duration {
    doc.recompute_blocking(jobs).unwrap();
    let events = doc.drain_events();
    let t = Instant::now();
    scene.handle_events(&events, doc.design(), doc.evaluated(), jobs);
    t.elapsed()
}

/// World-space bounds of a display mesh.
fn world_bounds(m: &DisplayMesh) -> Aabb3 {
    Aabb3::from_points(
        m.data.positions.iter().map(|p| {
            m.data.origin + Point3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
        }),
    )
}

fn torus_feature(minor: &str) -> FeatureBox {
    FeatureBox::new(ImplicitPrimitiveFeature::placed(
        PrimitiveParams::torus("15 mm", minor),
        PlacementParams::at(["5 mm", "-3 mm", "2 mm"]),
    ))
}

/// Done-when 1: an implicit body shows at Preview, Normal and Fine; each is a closed mesh on
/// the analytic surface, finer is denser, and the work runs as jobs.
#[test]
fn implicit_bodies_show_at_every_display_quality() {
    amg_features::implicit::link();
    let jobs = jobs();
    let mut doc = Document::new("imp13");
    let f = add(&mut doc, torus_feature("4 mm"));
    let body = BodyId { origin: f, slot: 0 };
    let mut scene = adapter();
    scene.set_quality(DisplayQuality::Preview);
    push(&mut doc, &mut scene, &jobs);
    wait_idle(&mut scene);
    let mut counts = Vec::new();
    for q in [
        DisplayQuality::Preview,
        DisplayQuality::Normal,
        DisplayQuality::Fine,
    ] {
        if q != DisplayQuality::Preview {
            let t = Instant::now();
            scene.change_quality(q, &jobs);
            let t_ui = t.elapsed();
            assert!(scene.pending() > 0, "{q:?}: re-tessellated on a job");
            assert!(
                t_ui < Duration::from_millis(16),
                "{q:?}: UI thread {t_ui:?}"
            );
            let t = Instant::now();
            wait_idle(&mut scene);
            println!(
                "IMP-13 DW1 {q:?}: change_quality on the UI thread {t_ui:?}, job {:?}",
                t.elapsed()
            );
        }
        let m = Arc::clone(scene.display_mesh(body).expect("the body is displayed"));
        assert!(m.data.closed, "{q:?}");
        assert!(m.face_ranges.is_empty());
        let BodyGeom::Implicit(g) = &doc.evaluated().body(body).unwrap().geom else {
            panic!("implicit")
        };
        let cell = display_cell_size(g.bounds(), q);
        // Every vertex lies on the torus within a cell (f32 positions, raw DC mesh).
        let mut worst = 0.0f64;
        for p in &m.data.positions {
            let w = m.data.origin + Point3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
            worst = worst.max(g.eval(w).abs());
        }
        assert!(
            worst < 0.5 * cell,
            "{q:?}: vertex off the surface by {worst} (cell {cell})"
        );
        let b = world_bounds(&m);
        let want = Aabb3::new(
            Point3::new(-14.0, -22.0, -2.0),
            Point3::new(24.0, 16.0, 6.0),
        );
        assert!(
            (b.min - want.min).abs().max_element() < cell,
            "{q:?}: {b:?}"
        );
        assert!(
            (b.max - want.max).abs().max_element() < cell,
            "{q:?}: {b:?}"
        );
        println!(
            "IMP-13 DW1 {q:?}: cell {cell:.4} mm, {} triangles, worst |d| at vertices {worst:.2e} mm",
            m.triangle_count()
        );
        counts.push(m.triangle_count());
    }
    assert!(counts[0] < counts[1] && counts[1] < counts[2], "{counts:?}");
    assert_eq!(scene.stats().failed, 0);
}

/// Done-when 1, latest-wins and non-blocking: edits arrive while the display job runs; the
/// UI thread only spawns (< 16 ms), the stale job is superseded and the latest graph is shown.
#[test]
fn display_is_latest_wins_and_never_blocks_the_ui_thread() {
    amg_features::implicit::link();
    let jobs = jobs();
    let mut doc = Document::new("imp13-latest");
    let f = add(&mut doc, torus_feature("4 mm"));
    let body = BodyId { origin: f, slot: 0 };
    let mut scene = adapter();
    scene.set_quality(DisplayQuality::Fine);
    let mut worst_ui = push(&mut doc, &mut scene, &jobs);
    for minor in ["4.5 mm", "5 mm"] {
        doc.apply(Command::EditFeature {
            id: f,
            feature: torus_feature(minor),
        })
        .unwrap();
        worst_ui = worst_ui.max(push(&mut doc, &mut scene, &jobs));
    }
    let t = Instant::now();
    wait_idle(&mut scene);
    let stats = scene.stats();
    println!(
        "IMP-13 DW1 latest-wins: 3 graphs at Fine, slowest handle_events {worst_ui:?}, \
         superseded {}, tessellations {}, last job done after {:?}",
        stats.superseded,
        stats.tessellations,
        t.elapsed()
    );
    assert!(
        worst_ui < Duration::from_millis(16),
        "UI thread {worst_ui:?}"
    );
    assert!(stats.superseded >= 1, "{stats:?}");
    let m = scene.display_mesh(body).unwrap();
    let b = world_bounds(m);
    // Minor radius 5: z from -3 to 7.
    let cell = display_cell_size(b, DisplayQuality::Fine);
    assert!(
        (b.min.z + 3.0).abs() < cell && (b.max.z - 7.0).abs() < cell,
        "{b:?}"
    );
}

#[test]
fn the_registry_routes_implicit_bodies_to_the_implicit_tessellator() {
    let reg = amg_ui::UiRegistry::build();
    assert!(reg.modules().contains(&"implicit"));
    let geom = BodyGeom::Implicit(Arc::new(amg_doc::stub::SdfGraph::default()));
    assert!(reg.tessellators().iter().any(|t| t.handles(&geom)));
    assert!(ImplicitTessellator.depends_on_quality());
    // The empty solid displays as nothing (no failure).
    let m = ImplicitTessellator
        .tessellate(&geom, DisplayQuality::Normal, &amg_jobs::JobCtx::detached())
        .unwrap();
    assert_eq!(m.triangle_count(), 0);
}

/// In the app: Design > Solid > Create > Implicit Primitive previews and commits a sphere; the
/// display runs as a job with the status-bar busy indicator while the UI keeps drawing, and the
/// committed body is shown in the viewport.
#[test]
fn implicit_primitive_dialog_creates_a_body_that_is_displayed() {
    amg_features::implicit::link();
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 1000.0))
        .build();
    let id = h
        .app_mut()
        .add_document("imp13".into(), Document::new("imp13"));
    h.app_mut().activate(id);
    h.drive_until_idle();
    let cmd = amg_ui::feature_dialog::command_id("implicit.primitive");
    h.run_command(cmd);
    for _ in 0..5 {
        h.kittest().step();
    }
    for label in ["Shape", "Radius", "Origin X", "Rotation Z"] {
        assert!(
            h.kittest()
                .query_all_by_label_contains(label)
                .next()
                .is_some(),
            "{label} is shown"
        );
    }
    // A big torus at Fine quality: displaying it takes longer than the busy grace.
    {
        let tool = h
            .app_mut()
            .active_tool_as::<amg_ui::feature_dialog::GenericFeatureTool>()
            .expect("the generic dialog is active");
        let v = tool.values_mut();
        use amg_features::dialog::{FieldKey, FieldValue};
        v.0.insert(FieldKey("shape"), FieldValue::Choice("torus"));
        v.0.insert(FieldKey("major"), FieldValue::expr("40 mm"));
        v.0.insert(FieldKey("minor"), FieldValue::expr("12 mm"));
    }
    h.app_mut().scene_mut().set_quality(DisplayQuality::Fine);
    h.kittest().step();
    h.kittest().get_by_label("OK").click();
    let t0 = Instant::now();
    let mut slowest = Duration::ZERO;
    let mut busy_label = None;
    let body = loop {
        let f0 = Instant::now();
        h.kittest().step();
        slowest = slowest.max(f0.elapsed());
        if let Some(a) = h.app().activity() {
            busy_label.get_or_insert_with(|| a.label.clone());
        }
        let found = h
            .document()
            .evaluated()
            .bodies()
            .map(|(id, _)| id)
            .find(|id| {
                h.scene()
                    .display_mesh(*id)
                    .is_some_and(|m| m.triangle_count() > 0)
            });
        if let Some(b) = found
            && h.scene().pending() == 0
        {
            break b;
        }
        assert!(
            t0.elapsed() < Duration::from_secs(120),
            "the body is never displayed"
        );
        std::thread::sleep(Duration::from_millis(1));
    };
    let t_shown = t0.elapsed();
    let m = Arc::clone(h.scene().display_mesh(body).unwrap());
    println!(
        "IMP-13 app: torus 40/12 at Fine shown after {t_shown:?} ({} triangles), slowest UI \
         frame {slowest:?}, status bar showed {busy_label:?}",
        m.triangle_count()
    );
    assert!(m.data.closed);
    assert!(
        t_shown < amg_ui::busy::BUSY_GRACE || busy_label.is_some(),
        "the status bar shows the display job"
    );
    let BodyGeom::Implicit(_) = &h.document().evaluated().body(body).unwrap().geom else {
        panic!("implicit body")
    };
    assert_eq!(h.document().design().timeline().nodes().count(), 1);
}
