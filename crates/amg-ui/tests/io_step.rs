//! IO-21: STEP in the `amg-ui::io` import / export UI, in the real app (`AppHarness`,
//! egui_kittest, `NullViewport` with the CPU pick service). Drag and drop is simulated through
//! egui's dropped-files input. The STEP files are the BREP-13 corpus in `testdata/brep/step/`
//! (an un-fetched git-LFS pointer is skipped unless `AMG_REQUIRE_TESTDATA=1`).
//!
//! - Done-when 1 (`occt`): `dw1_drop_assembly_shows_the_tree_and_inserts_components_in_one_undo`
//!   (body count, tree, names, colours, unit; OK is one undo entry of `io.import_brep`
//!   features, components and occurrences; the faces of the inserted parts are pickable),
//!   `dw1_bodies_choice_is_one_feature_and_an_imported_edge_is_filleted_from_the_ui` (one
//!   `io.import_brep` feature; Fillet ▸ click an imported edge ▸ 2 mm ▸ OK),
//!   `dw1_inch_file_shows_its_unit_and_size`.
//! - Done-when 2 (`occt`): `dw2_largest_corpus_step_keeps_frames_short_and_cancels`
//!   (`plate_with_holes.step`, 4 MB, 1030 faces: frame p95 and max over the whole import, the
//!   busy spinner, Cancel latency). The 33 ms p95 and 500 ms cancel bounds are asserted under
//!   `AMG_STRICT_TIMING=1` (as IO-15), the numbers are printed always.
//! - Done-when 3 (`occt`): `dw3_export_selected_body_to_step_round_trips`,
//!   `dw3_export_design_with_components_to_step_in_ap214`.
//! - Done-when 4: `dw4_meshes_keep_the_mesh_dialog`, `dw4_import_command_routes_by_format`;
//!   also, without a kernel, `step_without_kernel_shows_the_error`.
//!
//! IO-07 (IGES through the same dialogs): `iges_drop_opens_the_iges_dialog` (any build: the
//! dialog is "Insert IGES"; without a kernel the read ends in the kernel error), and with the
//! kernel `io07_iges_drop_inserts_named_bodies` (a dropped IGES file becomes one
//! `io.import_brep` feature whose faces are picked as named references; the public samples
//! too), `io07_iges_import_cancels` and `io07_export_selected_body_to_iges_round_trips`.

#![allow(
    clippy::unwrap_used,
    clippy::float_cmp,
    clippy::expect_used,
    clippy::print_stdout,
    missing_docs,
    reason = "test code"
)]

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_io::{Format, Scene, SceneNode, SceneObject, Sink};
use amg_mesh::IndexedMesh;
use amg_ui::io::{BrepImportDialog, IMPORT_CMD, INSERT_MESH_CMD, ImportDialog, set_prefs_path};
use amg_ui::testing::{AppHarness, FakeFileDialog};

// ---- helpers ------------------------------------------------------------------------------

/// The prefs store is process-wide: serialise the tests of one process (`cargo test`).
static SERIAL: Mutex<()> = Mutex::new(());

struct Env {
    _guard: std::sync::MutexGuard<'static, ()>,
    dir: PathBuf,
}

impl Drop for Env {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn env(tag: &str) -> Env {
    let guard = SERIAL
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("amg-io21-{tag}-{}-{nanos}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    set_prefs_path(Some(dir.join("io-prefs.json")));
    amg_features::io::link();
    amg_features::mesh::link();
    amg_features::solid::link();
    amg_features::assembly::link();
    Env { _guard: guard, dir }
}

fn harness() -> (AppHarness, Arc<FakeFileDialog>) {
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 900.0))
        .build();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    h.drive_until_idle();
    (h, fake)
}

#[derive(Debug)]
struct Dropped(PathBuf);

impl egui::DroppedFile for Dropped {
    fn path(&self) -> &Path {
        &self.0
    }
    fn bytes(&self) -> Result<Vec<u8>, String> {
        std::fs::read(&self.0).map_err(|e| e.to_string())
    }
}

/// Drops `path` onto the window (one frame with the dropped-files input).
fn drop_file(h: &mut AppHarness, path: &Path) {
    h.kittest()
        .input_mut()
        .dropped_files
        .push(Arc::new(Dropped(path.to_owned())));
    h.kittest().step();
}

/// Steps frames until `f` holds (a repaint loop), panics after `secs`.
fn wait(h: &mut AppHarness, secs: u64, what: &str, mut f: impl FnMut(&mut AppHarness) -> bool) {
    let t = Instant::now();
    loop {
        h.kittest().step();
        if f(h) {
            return;
        }
        assert!(t.elapsed() < Duration::from_secs(secs), "timed out: {what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn click(h: &mut AppHarness, label: &str) {
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
}

#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn shown(h: &mut AppHarness, text: &str) -> bool {
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;
    h.kittest().query_by_label_contains(text).is_some()
}

fn timeline_kinds(h: &AppHarness) -> Vec<String> {
    h.document()
        .design()
        .timeline()
        .nodes()
        .map(|n| n.feature.kind().to_owned())
        .collect()
}

fn mesh_bodies(h: &AppHarness) -> usize {
    h.document()
        .evaluated()
        .bodies()
        .filter(|(_, b)| matches!(b.geom, amg_doc::BodyGeom::Mesh(_)))
        .count()
}

fn sphere() -> IndexedMesh {
    amg_mesh::corpus::bench::geodesic_sphere(3, 10.0, None)
}

fn write_stl(path: &Path) {
    let mut o = SceneObject::new(Arc::new(sphere()));
    o.name = Some("sphere".into());
    let scene = Scene {
        objects: vec![o],
        roots: vec![SceneNode::mesh(0, amg_core::Transform::IDENTITY)],
        ..Scene::default()
    };
    amg_io::export(
        &scene,
        Sink::Path(path),
        Format::Stl,
        &amg_io::ExportOptions::default(),
        &amg_jobs::JobCtx::detached(),
    )
    .unwrap();
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").as_deref() == Ok("1")
}

/// `testdata/brep/step/<name>.step`, or `None` (with a SKIP line) for an un-fetched git-LFS
/// pointer, unless `AMG_REQUIRE_TESTDATA=1`.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn corpus_step(name: &str) -> Option<PathBuf> {
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../testdata/brep/step")
        .join(format!("{name}.step"));
    let head = std::fs::read(&p)
        .map(|b| b.into_iter().take(64).collect::<Vec<u8>>())
        .unwrap_or_default();
    if head.starts_with(b"version https://git-lfs") || head.is_empty() {
        assert!(
            !require_testdata(),
            "{} is not fetched (git lfs pull)",
            p.display()
        );
        eprintln!("SKIP {name}: un-fetched git-LFS pointer");
        return None;
    }
    Some(p)
}

#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn brep_ready(h: &AppHarness) -> bool {
    h.app()
        .dialog::<BrepImportDialog>()
        .is_some_and(BrepImportDialog::is_ready)
}

#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

// ---- Done-when 4: meshes keep their path ---------------------------------------------------

#[test]
fn dw4_meshes_keep_the_mesh_dialog() {
    let e = env("mesh");
    let file = e.dir.join("ball.stl");
    write_stl(&file);
    let (mut h, _) = harness();
    drop_file(&mut h, &file);
    wait(&mut h, 60, "mesh dialog ready", |h| {
        h.app()
            .dialog::<ImportDialog>()
            .is_some_and(ImportDialog::is_ready)
    });
    assert!(h.app().dialog::<BrepImportDialog>().is_none());
    assert!(h.app().dialog_titles().iter().any(|t| t == "Insert Mesh"));
    click(&mut h, "OK");
    wait(&mut h, 60, "inserted", |h| {
        h.app().dialog::<ImportDialog>().is_none() && h.document().is_evaluated()
    });
    h.drive_until_idle();
    assert_eq!(mesh_bodies(&h), 1);
    assert_eq!(timeline_kinds(&h), ["io.import_mesh"]);
    assert_eq!(h.document().undo_label(), Some("Insert ball.stl"));
}

#[test]
fn dw4_import_command_routes_by_format() {
    let e = env("route");
    let stl = e.dir.join("ball.stl");
    write_stl(&stl);
    let (mut h, fake) = harness();
    // File ▸ Import ▸ Import… with a mesh file: the unchanged mesh dialog.
    fake.answer(Some(stl.clone()));
    h.app_mut().request_command(IMPORT_CMD);
    wait(&mut h, 60, "mesh dialog", |h| {
        h.app()
            .dialog::<ImportDialog>()
            .is_some_and(ImportDialog::is_ready)
    });
    let req = fake.requests();
    assert_eq!(req.len(), 1);
    assert_eq!(req[0].kind, amg_ui::file::FileDialogKind::Open);
    let all = &req[0].filters[0].extensions;
    for ext in ["stl", "3mf", "obj", "ply", "step", "stp"] {
        assert!(all.iter().any(|e| e == ext), "{ext} in {all:?}");
    }
    click(&mut h, "Cancel");
    h.drive_until_idle();
    assert!(h.app().dialog::<ImportDialog>().is_none());

    // Insert Mesh keeps its mesh-only filter.
    fake.answer(None);
    h.app_mut().request_command(INSERT_MESH_CMD);
    h.drive_until_idle();
    let req = fake.requests();
    let mesh = &req.last().unwrap().filters[0];
    assert_eq!(mesh.name, "All mesh files");
    assert!(!mesh.extensions.iter().any(|e| e == "step"));

    // A STEP file through the same command: the STEP dialog.
    let step = e.dir.join("part.stp");
    std::fs::write(
        &step,
        "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n",
    )
    .unwrap();
    fake.answer(Some(step.clone()));
    h.app_mut().request_command(IMPORT_CMD);
    wait(&mut h, 30, "STEP dialog", |h| {
        h.app().dialog::<BrepImportDialog>().is_some()
            || !h.app().notifications().items().is_empty()
    });
    // (The empty file then fails to read: an error toast, no dialog left, no feature.)
    wait(&mut h, 60, "read finished", |h| {
        h.app().dialog::<BrepImportDialog>().is_none()
    });
    assert!(timeline_kinds(&h).is_empty());
    assert!(!h.app().notifications().items().is_empty());
}

/// `testdata/<rel>` (an IGES file), or `None` (with a SKIP line) for an un-fetched git-LFS
/// pointer, unless `AMG_REQUIRE_TESTDATA=1`.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn corpus_iges(rel: &str) -> Option<PathBuf> {
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../testdata")
        .join(rel);
    let head = std::fs::read(&p)
        .map(|b| b.into_iter().take(64).collect::<Vec<u8>>())
        .unwrap_or_default();
    if head.starts_with(b"version https://git-lfs") || head.is_empty() {
        assert!(
            !require_testdata(),
            "{} is not fetched (git lfs pull)",
            p.display()
        );
        eprintln!("SKIP {rel}: un-fetched git-LFS pointer");
        return None;
    }
    Some(p)
}

/// IO-07: a dropped IGES file opens the B-rep dialog titled "Insert IGES" (the read job
/// starts at once). Without the kernel the read ends in an error toast that says so and the
/// document is unchanged.
#[test]
fn iges_drop_opens_the_iges_dialog() {
    let e = env("iges");
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/brep/iges/box_iges.igs");
    let file = e.dir.join("part.igs");
    std::fs::copy(&src, &file).unwrap();
    let (mut h, _) = harness();
    drop_file(&mut h, &file);
    let d = h
        .app()
        .dialog::<BrepImportDialog>()
        .expect("the B-rep dialog");
    assert_eq!(d.format(), Format::Iges);
    assert!(
        h.app()
            .dialog_titles()
            .iter()
            .any(|t| t == amg_ui::io::IGES_IMPORT_TITLE),
        "{:?}",
        h.app().dialog_titles()
    );
    if cfg!(feature = "occt") {
        wait(&mut h, 60, "IGES plan", |h| brep_ready(h));
        click(&mut h, "Cancel");
        h.drive_until_idle();
        assert!(h.app().dialog::<BrepImportDialog>().is_none());
    } else {
        wait(&mut h, 30, "error toast", |h| {
            h.app().dialog::<BrepImportDialog>().is_none()
                && !h.app().notifications().items().is_empty()
        });
        let n = &h.app().notifications().items()[0].notification;
        assert_eq!(n.severity, amg_core::Severity::Error);
        assert!(n.body.contains("geometry kernel"), "{}", n.body);
    }
    assert!(timeline_kinds(&h).is_empty());
}

#[cfg(not(feature = "occt"))]
#[test]
fn step_without_kernel_shows_the_error() {
    let e = env("nokernel");
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/brep/step/box_ap242.step");
    let file = e.dir.join("box.step");
    std::fs::copy(&src, &file).unwrap();
    let (mut h, _) = harness();
    drop_file(&mut h, &file);
    wait(&mut h, 30, "error toast", |h| {
        h.app().dialog::<BrepImportDialog>().is_none()
            && !h.app().notifications().items().is_empty()
    });
    assert!(timeline_kinds(&h).is_empty());
}

// ---- With the geometry kernel ----------------------------------------------------------------

#[cfg(feature = "occt")]
mod kernel {
    use super::*;

    use amg_core::Point3;
    use amg_doc::{BodyGeom, BodyId, EntityRef};
    use amg_features::io::ImportBrepFeature;
    use amg_features::solid::Fillet;
    use amg_render::{Camera, Projection};
    use amg_ui::feature_dialog::GenericFeatureTool;
    use amg_ui::io::{EXPORT_CMD, ExportDialog, StepSchemaPref};
    use amg_ui::pick::PickTarget;
    use amg_ui::select::SelItem;
    use amg_ui::testing::egui_kittest::kittest::Queryable as _;

    const FILLET: amg_ui::CmdId = amg_ui::CmdId("feature.solid.fillet");

    fn solid(b: &amg_doc::EvalBody) -> Option<amg_brep::Shape> {
        match &b.geom {
            BodyGeom::Solid(s) => s.brep().cloned(),
            _ => None,
        }
    }

    fn solids(h: &AppHarness) -> Vec<(BodyId, amg_brep::Shape)> {
        h.document()
            .evaluated()
            .bodies()
            .filter_map(|(id, b)| Some((id, solid(b)?)))
            .collect()
    }

    fn volume(s: &amg_brep::Shape) -> f64 {
        s.volume_adaptive(1e-12).unwrap()
    }

    fn applied(h: &AppHarness) -> usize {
        h.document().history().stack().applied()
    }

    /// Drops `path`, waits for the plan, returns the frames until it was ready.
    fn drop_until_ready(h: &mut AppHarness, path: &Path) {
        drop_file(h, path);
        wait(h, 120, "STEP plan", |h| brep_ready(h));
        h.kittest().step();
    }

    /// Presses OK and waits until the import is in the document and computed.
    fn ok_and_wait(h: &mut AppHarness) {
        click(h, "OK");
        wait(h, 300, "inserted", |h| {
            h.app().dialog::<BrepImportDialog>().is_none()
                && h.document().is_evaluated()
                && h.app().jobs().jobs().is_empty()
        });
        h.drive_until_idle();
    }

    fn look_down(h: &mut AppHarness, x: f64, y: f64, height: f64) {
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(x, y, height),
            target: Point3::new(x, y, 0.0),
            up: amg_core::Dir3::Y,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        h.drive_until_idle();
    }

    fn click_world(h: &mut AppHarness, p: Point3) {
        h.click_world(p);
        h.drive_until_idle();
    }

    /// The name of the root component (the dialog's "Bodies in <name>").
    fn root_name(h: &AppHarness) -> String {
        let d = h.document().design();
        d.component(d.root()).unwrap().name.clone()
    }

    /// The face pick at `p` in the selection (face priority, as the selection filter sets it): a
    /// persistent `Topo` reference on an imported body.
    fn assert_face_pick(h: &mut AppHarness, p: Point3) -> BodyId {
        let sel = &mut h.app_mut().active_document_mut().selection;
        sel.set_priority(amg_ui::select::SelectPriority::Face);
        sel.clear();
        click_world(h, p);
        let items: Vec<SelItem> = h.app().active_document().selection.items().to_vec();
        assert_eq!(items.len(), 1, "one pick at {p:?}: {items:?}");
        let PickTarget::Body { body, sub, .. } = items[0].target else {
            panic!("a body pick: {items:?}");
        };
        assert!(
            matches!(sub, Some((amg_doc::TopoKind::Face, _))),
            "a face: {items:?}"
        );
        assert!(
            matches!(&items[0].entity, EntityRef::Topo(_)),
            "a named face reference: {items:?}"
        );
        body
    }

    #[test]
    fn dw1_drop_assembly_shows_the_tree_and_inserts_components_in_one_undo() {
        let e = env("dw1-asm");
        let Some(file) = corpus_step("bolt_pattern") else {
            return;
        };
        let (mut h, _) = harness();
        let before = applied(&h);
        drop_until_ready(&mut h, &file);
        {
            let d = h.app().dialog::<BrepImportDialog>().unwrap();
            let s = &d.loaded().unwrap().summary;
            assert_eq!(s.bodies, 5, "base + 4 bolts");
            assert_eq!(s.parts, 2, "the bolt is one shared part");
            assert_eq!(s.assemblies, 1);
            assert_eq!(s.faces, 6 + 4 * 3);
            let size = s.size_mm.unwrap();
            assert!(
                (size[0] - 50.0).abs() < 1e-3 && (size[2] - 20.0).abs() < 1e-3,
                "{size:?}"
            );
            assert!(
                d.has_assemblies() && d.as_components(),
                "components by default"
            );
            assert_eq!(d.reads(), 1);
        }
        // The plan as the user sees it.
        assert!(shown(&mut h, "5 bodies · 2 parts · 1 assembly · 18 faces"));
        assert!(shown(&mut h, "Unit: Millimetres (mm) (from the file)"));
        assert!(shown(&mut h, "Components (keep the assembly tree)"));
        assert!(shown(&mut h, "▣ bolt_pattern (5 items)"));
        assert!(shown(&mut h, "base (6 faces)"));
        for i in 1..=4 {
            assert!(
                shown(&mut h, &format!("bolt_{i} · part bolt (3 faces)")),
                "bolt_{i}"
            );
        }
        // A choice re-reads nothing.
        h.app_mut()
            .dialog_mut::<BrepImportDialog>()
            .unwrap()
            .set_as_components(false);
        h.kittest().step();
        h.app_mut()
            .dialog_mut::<BrepImportDialog>()
            .unwrap()
            .set_as_components(true);
        h.kittest().step();
        assert_eq!(h.app().dialog::<BrepImportDialog>().unwrap().reads(), 1);

        ok_and_wait(&mut h);
        assert_eq!(applied(&h), before + 1, "one undo entry");
        assert_eq!(h.document().undo_label(), Some("Insert bolt_pattern.step"));
        let kinds = timeline_kinds(&h);
        assert!(kinds.iter().all(|k| k == "io.import_brep"), "{kinds:?}");
        // base, bolt, and the bolt with its own colour (IO-06 deviation 3).
        assert_eq!(kinds.len(), 3, "{kinds:?}");
        let design = h.document().design();
        let names: Vec<String> = design.components().map(|(_, c)| c.name.clone()).collect();
        assert!(names.contains(&"bolt_pattern".to_owned()), "{names:?}");
        assert!(names.contains(&"base".to_owned()) && names.contains(&"bolt".to_owned()));
        assert_eq!(
            design.occurrences().count(),
            6,
            "the assembly + 5 part instances"
        );
        let n = solids(&h).len();
        assert_eq!(n, 3, "one body per part component");
        // Colours: the base is grey, one bolt yellow.
        let colours: Vec<_> = h
            .document()
            .design()
            .timeline()
            .nodes()
            .filter_map(|n| n.feature.downcast_ref::<ImportBrepFeature>())
            .flat_map(|f| f.colors.clone())
            .collect();
        assert!(colours.len() >= 2, "{colours:?}");

        // The faces of the inserted parts are pickable, through the occurrences: a bolt's top
        // face (bolt_3 stands at (20, 20), 15 mm tall, on the base top at z = 0).
        look_down(&mut h, 0.0, 0.0, 140.0);
        assert_face_pick(&mut h, Point3::new(20.0, 20.0, 15.0));
        assert_face_pick(&mut h, Point3::new(0.0, 0.0, 0.0));

        // One undo removes everything.
        let doc = h.app().active_document().id;
        h.app_mut().request_undo(doc);
        h.drive_until_idle();
        assert!(timeline_kinds(&h).is_empty());
        assert_eq!(h.document().design().occurrences().count(), 0);
        assert!(solids(&h).is_empty());
        drop(e);
    }

    #[test]
    fn dw1_bodies_choice_is_one_feature_and_an_imported_edge_is_filleted_from_the_ui() {
        let e = env("dw1-fillet");
        let Some(file) = corpus_step("bolt_pattern") else {
            return;
        };
        let (mut h, _) = harness();
        drop_until_ready(&mut h, &file);
        let label = format!("Bodies in {} (one feature)", root_name(&h));
        click(&mut h, &label);
        assert!(
            !h.app()
                .dialog::<BrepImportDialog>()
                .unwrap()
                .as_components()
        );
        ok_and_wait(&mut h);
        assert_eq!(
            timeline_kinds(&h),
            ["io.import_brep"],
            "exactly one feature"
        );
        assert_eq!(h.document().design().occurrences().count(), 0);
        let bodies = solids(&h);
        assert_eq!(bodies.len(), 5);
        let (_, base_shape) = bodies
            .iter()
            .find(|(_, s)| s.count(amg_brep::SubKind::Face) == 6)
            .cloned()
            .expect("the base");
        let v0 = volume(&base_shape);
        assert!((v0 - 12_500.0).abs() < 1e-6, "{v0}");
        // The choice is remembered for STEP.
        assert!(amg_ui::io::prefs::load().import_for(Format::Step).merge);

        // Fillet ▸ click the base's front top edge (y = -25, z = 0, 50 mm) ▸ 2 mm ▸ OK.
        look_down(&mut h, 0.0, -15.0, 120.0);
        h.run_command(FILLET);
        h.drive_until_idle();
        click_world(&mut h, Point3::new(0.0, -24.92, 0.0));
        let edges = h
            .app_mut()
            .active_tool_as::<GenericFeatureTool>()
            .expect("the Fillet dialog")
            .values()
            .get("edges")
            .cloned();
        let Some(amg_features::dialog::FieldValue::Selection(edges)) = edges else {
            panic!("edges: {edges:?}");
        };
        assert_eq!(edges.len(), 1, "{edges:?}");
        assert!(
            matches!(&edges[0], EntityRef::Topo(t) if t.kind == amg_doc::TopoKind::Edge),
            "a named edge of the imported body: {edges:?}"
        );
        // Radius 2 mm, typed in the dialog.
        h.kittest().get_by_label("Radius").focus();
        h.kittest().step();
        h.kittest()
            .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
        h.kittest().step();
        h.kittest().get_by_label("Radius").type_text("2 mm");
        h.kittest().step();
        let ctx = h.kittest().ctx.clone();
        ctx.memory_mut(|m| {
            if let Some(id) = m.focused() {
                m.surrender_focus(id);
            }
        });
        h.drive_until_idle();
        let before = applied(&h);
        wait(&mut h, 60, "OK enabled", |h| {
            use amg_ui::testing::egui_kittest::kittest::NodeT as _;
            !h.kittest()
                .get_by_label("OK")
                .accesskit_node()
                .is_disabled()
        });
        click(&mut h, "OK");
        wait(&mut h, 120, "fillet computed", |h| {
            h.app().active_tool().is_none() && h.document().is_evaluated()
        });
        h.drive_until_idle();
        assert_eq!(applied(&h), before + 1);
        assert_eq!(timeline_kinds(&h), ["io.import_brep", "solid.fillet"]);
        let f = h
            .document()
            .design()
            .timeline()
            .nodes()
            .last()
            .unwrap()
            .feature
            .downcast_ref::<Fillet>()
            .cloned()
            .unwrap();
        assert_eq!(f.sets[0].edges.len(), 1);
        let filleted = solids(&h)
            .into_iter()
            .find(|(_, s)| s.count(amg_brep::SubKind::Face) == 7)
            .map(|(_, s)| s)
            .expect("the base with one fillet face");
        let want = 12_500.0 - (1.0 - std::f64::consts::FRAC_PI_4) * 4.0 * 50.0;
        let v = volume(&filleted);
        println!("IO-21 fillet 2 mm on an imported edge from the UI: volume {v} (want {want})");
        assert!((v - want).abs() / want < 1e-9, "{v} vs {want}");
        drop(e);
    }

    #[test]
    fn dw1_inch_file_shows_its_unit_and_size() {
        let e = env("dw1-inch");
        let Some(file) = corpus_step("inch_block") else {
            return;
        };
        let (mut h, _) = harness();
        drop_until_ready(&mut h, &file);
        assert!(shown(
            &mut h,
            "Unit: Inches (in) (from the file, converted to mm)"
        ));
        assert!(shown(&mut h, "Size: 25.400 × 50.800 × 76.200 mm"));
        assert!(shown(&mut h, "(1.000 × 2.000 × 3.000 in)"));
        let label = format!("1 body into {} (one feature)", root_name(&h));
        assert!(shown(&mut h, &label), "{label}");
        ok_and_wait(&mut h);
        let s = solids(&h);
        assert_eq!(s.len(), 1);
        let size = s[0].1.bbox().size();
        assert!((size.z - 76.2).abs() < 1e-6, "{size:?}");
        drop(e);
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

    fn stats(mut v: Vec<Duration>) -> (usize, Duration, Duration, Duration, usize) {
        v.sort();
        let n = v.len();
        let p = |q: f64| v[((n as f64 * q).ceil() as usize).clamp(1, n) - 1];
        let over = v.iter().filter(|d| **d > Duration::from_millis(33)).count();
        (n, p(0.5), p(0.95), *v.last().unwrap(), over)
    }

    #[test]
    fn dw2_largest_corpus_step_keeps_frames_short_and_cancels() {
        use tracing_subscriber::layer::SubscriberExt as _;
        let e = env("dw2");
        let Some(file) = corpus_step("plate_with_holes") else {
            return;
        };
        let bytes = std::fs::metadata(&file).unwrap().len();
        let times = FrameTimes::default();
        let subscriber = tracing_subscriber::registry().with(times.clone());
        let _guard = tracing::subscriber::set_default(subscriber);

        // 1. Drop → plan → OK → in the document, computed and drawn: every frame on the way.
        let (mut h, _) = harness();
        times.0.lock().unwrap().clear();
        let t0 = Instant::now();
        drop_file(&mut h, &file);
        let mut spinner = false;
        let mut progress = Vec::new();
        wait(&mut h, 300, "plan", |h| {
            if let Some(d) = h.app().dialog::<BrepImportDialog>()
                && d.is_reading()
            {
                if let Some(j) = h.app().jobs().jobs().first()
                    && let amg_jobs::JobState::Running(p) = &j.state
                {
                    progress.push(p.fraction);
                }
                spinner |= h
                    .kittest()
                    .query_by_label(amg_ui::io::brep_import::BREP_IMPORT_BUSY)
                    .is_some();
            }
            brep_ready(h)
        });
        let read = t0.elapsed();
        let read_frames = times.0.lock().unwrap().clone();
        assert!(spinner, "the dialog shows the busy spinner while reading");
        assert!(
            progress.windows(2).all(|w| w[0] <= w[1]),
            "monotone progress"
        );
        let t1 = Instant::now();
        click(&mut h, "OK");
        wait(&mut h, 600, "inserted and computed", |h| {
            h.app().dialog::<BrepImportDialog>().is_none()
                && h.document().is_evaluated()
                && h.app().jobs().jobs().is_empty()
        });
        h.drive_until_idle();
        let insert = t1.elapsed();
        let total = t0.elapsed();
        let all = times.0.lock().unwrap().clone();
        assert_eq!(timeline_kinds(&h), ["io.import_brep"]);
        let s = solids(&h);
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].1.count(amg_brep::SubKind::Face), 1030);
        let (n_read, p50_r, p95_r, max_r, over_r) = stats(read_frames);
        let (n, p50, p95, max, over) = stats(all);
        println!(
            "IO-21 import of plate_with_holes.step ({bytes} B, 1030 faces): read+plan {read:?} \
             ({n_read} frames, p50 {p50_r:?}, p95 {p95_r:?}, max {max_r:?}, {over_r} over 33 ms); \
             OK→computed {insert:?}; whole import {total:?}: {n} frames, p50 {p50:?}, \
             p95 {p95:?}, max {max:?}, {over} over 33 ms; {} progress samples",
            progress.len()
        );
        assert!(n > 10, "the import spans many frames");
        if strict_timing() {
            assert!(p95 <= Duration::from_millis(33), "frame p95 {p95:?}");
        }
        drop(h);

        // 2. Cancel while reading: from the click until the job and the dialog are gone.
        let (mut h, _) = harness();
        drop_file(&mut h, &file);
        wait(&mut h, 120, "reading", |h| {
            h.app()
                .jobs()
                .jobs()
                .iter()
                .any(|j| matches!(&j.state, amg_jobs::JobState::Running(p) if p.fraction > 0.05))
        });
        let t = Instant::now();
        click(&mut h, "Cancel");
        while !(h.app().dialog::<BrepImportDialog>().is_none() && h.app().jobs().jobs().is_empty())
        {
            h.kittest().step();
            assert!(
                t.elapsed() < Duration::from_secs(30),
                "cancel did not stop the read"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        let cancel = t.elapsed();
        println!("IO-21 cancel of the plate_with_holes.step read: {cancel:?}");
        assert!(
            h.app().notifications().items().is_empty(),
            "a cancel shows no error"
        );
        assert!(timeline_kinds(&h).is_empty());
        if strict_timing() {
            assert!(
                cancel <= Duration::from_millis(500),
                "cancel took {cancel:?}"
            );
        }
        drop(e);
    }

    fn select_body(h: &mut AppHarness, body: BodyId) {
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

    fn export_gone(h: &mut AppHarness) -> bool {
        h.app().dialog::<ExportDialog>().is_none()
    }

    fn read_back(path: &Path) -> amg_io::brep::BrepScene {
        amg_io::brep::import_step(path, &amg_jobs::JobCtx::detached())
            .unwrap()
            .0
    }

    #[test]
    fn dw3_export_selected_body_to_step_round_trips() {
        let e = env("dw3-sel");
        let (Some(fillet), Some(boxf)) = (corpus_step("filleted_box"), corpus_step("box_ap242"))
        else {
            return;
        };
        let (mut h, fake) = harness();
        drop_until_ready(&mut h, &fillet);
        ok_and_wait(&mut h);
        drop_until_ready(&mut h, &boxf);
        ok_and_wait(&mut h);
        let bodies = solids(&h);
        assert_eq!(bodies.len(), 2);
        let (id, shape) = bodies
            .iter()
            .find(|(_, s)| s.count(amg_brep::SubKind::Face) == 26)
            .cloned()
            .expect("the filleted box");
        select_body(&mut h, id);
        let out = e.dir.join("selected");
        fake.answer(Some(out.clone()));
        h.app_mut().request_command(EXPORT_CMD);
        h.kittest().step();
        h.kittest().step();
        {
            let d = h.app_mut().dialog_mut::<ExportDialog>().unwrap();
            d.set_format(Format::Step);
            d.set_selection_only(true);
        }
        h.kittest().step();
        assert!(shown(&mut h, "Unit: millimetres"));
        assert!(shown(&mut h, "AP242"));
        assert!(
            h.kittest().query_by_label("Refinement").is_none(),
            "no tessellation"
        );
        click(&mut h, "OK");
        wait(&mut h, 120, "exported", export_gone);
        let file = out.with_extension("step");
        assert!(file.exists(), "{}", file.display());
        let toast = &h.app().notifications().items()[0].notification;
        assert_eq!(toast.title, "Exported", "{toast:?}");
        let back = read_back(&file);
        assert_eq!(back.instances().len(), 1, "only the selected body");
        let (v0, v1) = (volume(&shape), volume(&back.objects[0].shape));
        let rel = (v1 - v0).abs() / v0;
        println!("IO-21 STEP export of the selected body: volume {v0} → {v1} ({rel:e} relative)");
        assert!(rel <= 1e-6, "{v0} vs {v1}");
        assert_eq!(back.objects[0].shape.count(amg_brep::SubKind::Face), 26);
        let p = amg_ui::io::prefs::load();
        assert_eq!(p.last_export_format, Some(Format::Step));
        assert!(p.export_for(Format::Step).selection_only);
        drop(e);
    }

    // ---- IO-07: IGES ------------------------------------------------------------------------

    fn io_import_brep_bodies(h: &AppHarness) -> Vec<usize> {
        h.document()
            .design()
            .timeline()
            .nodes()
            .filter_map(|n| n.feature.downcast_ref::<ImportBrepFeature>())
            .map(|f| f.bodies.len())
            .collect()
    }

    /// IO-07 (with IO-20): a dropped IGES file shows the plan in "Insert IGES" (bodies, unit,
    /// no assembly choice), OK inserts exactly one `io.import_brep` feature in one undo entry,
    /// and a face of the imported body is picked as a named `Topo` reference. The public
    /// samples take the same path.
    #[test]
    fn io07_iges_drop_inserts_named_bodies() {
        let e = env("io07-drop");
        let Some(file) = corpus_iges("brep/iges/filleted_box_iges.igs") else {
            return;
        };
        let (mut h, _) = harness();
        let before = applied(&h);
        let t = Instant::now();
        drop_until_ready(&mut h, &file);
        let read = t.elapsed();
        assert!(
            h.app()
                .dialog_titles()
                .iter()
                .any(|t| t == amg_ui::io::IGES_IMPORT_TITLE)
        );
        assert!(shown(&mut h, "Format: IGES"));
        assert!(shown(&mut h, "Unit: Millimetres (mm) (from the file)"));
        let label = format!("1 body into {} (one feature)", root_name(&h));
        assert!(shown(&mut h, &label), "{label}");
        assert!(!shown(&mut h, "Components (keep the assembly tree)"));
        let t = Instant::now();
        ok_and_wait(&mut h);
        println!(
            "IO-07 UI: filleted_box_iges.igs read + plan {:.0} ms, insert + recompute {:.0} ms",
            read.as_secs_f64() * 1e3,
            t.elapsed().as_secs_f64() * 1e3
        );
        assert_eq!(timeline_kinds(&h), ["io.import_brep"]);
        assert_eq!(io_import_brep_bodies(&h), [1]);
        assert_eq!(applied(&h), before + 1, "one undo entry");
        assert_eq!(
            h.document().undo_label(),
            Some("Insert filleted_box_iges.igs")
        );
        let s = solids(&h);
        assert_eq!(s.len(), 1);
        let bb = s[0].1.bbox();
        let (cx, cy) = (0.5 * (bb.min.x + bb.max.x), 0.5 * (bb.min.y + bb.max.y));
        look_down(&mut h, cx, cy, bb.max.z + 150.0);
        let body = assert_face_pick(&mut h, Point3::new(cx, cy, bb.max.z));
        assert_eq!(body, s[0].0);
        let doc = h.app().active_document().id;
        h.app_mut().request_undo(doc);
        h.drive_until_idle();
        assert!(timeline_kinds(&h).is_empty(), "undo removes the import");

        // The public samples through the same dialog (bodies only, one feature each).
        for name in ["example_45_faces.iges", "D150WithGuides_wing.igs"] {
            let Some(file) = corpus_iges(&format!("io/iges/{name}")) else {
                continue;
            };
            let (mut h, _) = harness();
            let t = Instant::now();
            drop_until_ready(&mut h, &file);
            let n = h
                .app()
                .dialog::<BrepImportDialog>()
                .and_then(BrepImportDialog::loaded)
                .map(|l| l.summary.bodies)
                .unwrap();
            ok_and_wait(&mut h);
            assert_eq!(timeline_kinds(&h), ["io.import_brep"], "{name}");
            assert_eq!(io_import_brep_bodies(&h), [n], "{name}");
            let bodies = h.document().evaluated().bodies().count();
            assert_eq!(bodies, n, "{name}");
            println!(
                "IO-07 UI: {name}: {n} bodies inserted in {:.2} s",
                t.elapsed().as_secs_f64()
            );
        }
        drop(e);
    }

    /// IO-07: the IGES read is a job with the busy spinner and Cancel; Cancel closes the
    /// dialog and inserts nothing.
    #[test]
    fn io07_iges_import_cancels() {
        let e = env("io07-cancel");
        let Some(file) = corpus_iges("io/iges/D150WithGuides_fuselage.igs") else {
            return;
        };
        let (mut h, _) = harness();
        drop_file(&mut h, &file);
        wait(&mut h, 30, "reading", |h| {
            h.app()
                .dialog::<BrepImportDialog>()
                .is_some_and(BrepImportDialog::is_reading)
        });
        h.kittest().step();
        assert!(
            h.kittest()
                .query_by_label(amg_ui::io::brep_import::IGES_IMPORT_BUSY)
                .is_some(),
            "the busy spinner"
        );
        let t = Instant::now();
        click(&mut h, "Cancel");
        wait(&mut h, 30, "cancelled", |h| {
            h.app().dialog::<BrepImportDialog>().is_none() && h.app().jobs().jobs().is_empty()
        });
        let latency = t.elapsed();
        println!(
            "IO-07 UI: IGES read cancelled, dialog and job gone {:.1} ms after the click",
            latency.as_secs_f64() * 1e3
        );
        if strict_timing() {
            assert!(latency < Duration::from_millis(500), "{latency:?}");
        }
        assert!(timeline_kinds(&h).is_empty());
        assert!(h.app().notifications().items().is_empty(), "no toast");
        drop(e);
    }

    /// IO-07: Export ▸ IGES of the selected imported body round-trips (volume within 1e-6).
    #[test]
    fn io07_export_selected_body_to_iges_round_trips() {
        let e = env("io07-export");
        let (Some(fillet), Some(boxf)) = (corpus_step("filleted_box"), corpus_step("box_ap242"))
        else {
            return;
        };
        let (mut h, fake) = harness();
        drop_until_ready(&mut h, &fillet);
        ok_and_wait(&mut h);
        drop_until_ready(&mut h, &boxf);
        ok_and_wait(&mut h);
        let bodies = solids(&h);
        let (id, shape) = bodies
            .iter()
            .find(|(_, s)| s.count(amg_brep::SubKind::Face) == 26)
            .cloned()
            .expect("the filleted box");
        select_body(&mut h, id);
        assert!(amg_ui::io::dialog_formats().contains(&Format::Iges));
        let out = e.dir.join("selected");
        fake.answer(Some(out.clone()));
        h.app_mut().request_command(EXPORT_CMD);
        h.kittest().step();
        h.kittest().step();
        {
            let d = h.app_mut().dialog_mut::<ExportDialog>().unwrap();
            d.set_format(Format::Iges);
            d.set_selection_only(true);
        }
        h.kittest().step();
        assert!(shown(&mut h, "Unit: millimetres"));
        assert!(shown(&mut h, "IGES 5.3 B-rep solids"));
        assert!(
            h.kittest().query_by_label("Refinement").is_none(),
            "no tessellation"
        );
        click(&mut h, "OK");
        let t = Instant::now();
        wait(&mut h, 120, "exported", export_gone);
        let file = out.with_extension("iges");
        assert!(file.exists(), "{}", file.display());
        let toast = &h.app().notifications().items()[0].notification;
        assert_eq!(toast.title, "Exported", "{toast:?}");
        assert!(!toast.body.contains("triangles"), "{toast:?}");
        let back = amg_io::brep::import_iges(&file, &amg_jobs::JobCtx::detached())
            .unwrap()
            .0;
        assert_eq!(back.instances().len(), 1, "only the selected body");
        let (v0, v1) = (volume(&shape), volume(&back.objects[0].shape));
        let rel = (v1 - v0).abs() / v0;
        println!(
            "IO-07 UI: IGES export of the selected body in {:.0} ms: volume {v0} → {v1} \
             ({rel:e} relative)",
            t.elapsed().as_secs_f64() * 1e3
        );
        assert!(rel <= 1e-6, "{v0} vs {v1}");
        assert_eq!(back.objects[0].shape.count(amg_brep::SubKind::Face), 26);
        let p = amg_ui::io::prefs::load();
        assert_eq!(p.last_export_format, Some(Format::Iges));
        // The exported file comes back in through the IGES dialog.
        drop_until_ready(&mut h, &file);
        ok_and_wait(&mut h);
        assert_eq!(solids(&h).len(), 3);
        drop(e);
    }

    #[test]
    fn dw3_export_design_with_components_to_step_in_ap214() {
        let e = env("dw3-asm");
        let Some(file) = corpus_step("bolt_pattern") else {
            return;
        };
        let (mut h, fake) = harness();
        drop_until_ready(&mut h, &file);
        ok_and_wait(&mut h);
        let out = e.dir.join("assembly.stp");
        fake.answer(Some(out.clone()));
        h.app_mut().request_command(EXPORT_CMD);
        h.kittest().step();
        h.kittest().step();
        {
            let d = h.app_mut().dialog_mut::<ExportDialog>().unwrap();
            d.set_format(Format::Step);
            d.set_selection_only(false);
            d.set_step_schema(StepSchemaPref::Ap214);
        }
        click(&mut h, "OK");
        wait(&mut h, 120, "exported", export_gone);
        assert!(out.exists());
        let text = std::fs::read_to_string(&out).unwrap();
        assert!(text.contains("AUTOMOTIVE_DESIGN"), "AP214 header");
        let back = read_back(&out);
        let original = read_back(&file);
        assert!(back.has_assemblies());
        assert_eq!(back.instances().len(), 5);
        let total = |s: &amg_io::brep::BrepScene| -> f64 {
            s.instances()
                .iter()
                .map(|(o, _, _)| volume(&s.objects[*o as usize].shape))
                .sum()
        };
        let (v0, v1) = (total(&original), total(&back));
        assert!((v1 - v0).abs() / v0 <= 1e-6, "{v0} vs {v1}");
        let mut names: Vec<String> = back
            .instances()
            .iter()
            .filter_map(|(_, _, n)| n.map(str::to_owned))
            .collect();
        names.sort();
        assert_eq!(names, ["base", "bolt_1", "bolt_2", "bolt_3", "bolt_4"]);
        assert_eq!(
            amg_ui::io::prefs::load()
                .export_for(Format::Step)
                .step_schema,
            StepSchemaPref::Ap214
        );
        drop(e);
    }
}
