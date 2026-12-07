//! FRM-17: the Form environment in the real app (`AppHarness`).
//!
//! - Done-when 1: Create Form shows the FORM tab and Finish hides it; Esc leaves no node.
//! - Done-when 2: Finish adds exactly one `form.convert`, also after re-entering.
//! - Done-when 3: Ctrl+1/2/3 switch the display mode; `gpu_display_mode_snapshots` compares each
//!   mode, drawn by the app's own viewport on WARP, with `tests/snapshots/form_*.png`
//!   (bless with `UPDATE_SNAPSHOTS=1`; skipped without a software adapter).
//! - Done-when 4: a C2 body is tessellated in jobs, latest wins, and no UI frame waits for it
//!   (< 16 ms asserted under `AMG_STRICT_TIMING=1`, < 100 ms always).
//! - Done-when 5: every face of C1 maps from its `FaceId` to its triangles and back.
//! - Also: rollback while editing, undo out of a session, saving in a session, the preference.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[path = "../../amg-subd/tests/common/mod.rs"]
mod cages;

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Point3, Vec3};
use amg_doc::{BodyId, Command, CreatedId, Document, FeatureBox, FeatureId, TopoKind};
use amg_features::form::{ConvertTarget, FormConvertFeature, FormFeature};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{JobCtx, SpawnOptions};
use amg_render::{Camera, Projection, RendererConfig, ViewId, egui_glue, wgpu};
use amg_subd::{SubdCage, SubdMesh};
use amg_ui::CommitBatch;
use amg_ui::form::{
    CREATE_FORM_CMD, CageTessellator, DISPLAY_BOX_CMD, DISPLAY_SMOOTH_CMD, FINISH_FORM_CMD,
    FORM_CONTEXT, FORM_SELECT_CMD, FORM_TAB, FormDisplay, FormLayer, FormSession, FormTessellator,
    starter_cage,
};
use amg_ui::pick::PickTarget;
use amg_ui::scene::{
    BodyTessellator, DisplayGeometry, DisplayQuality, GpuSceneBackend, RenderSub, RenderSubKind,
};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;
use amg_ui::testing::egui_kittest::{SnapshotOptions, image_snapshot_options};
use amg_ui::viewport::RenderViewport;

// ---- support -----------------------------------------------------------------------------------

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let context = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn body_of(form: FeatureId) -> BodyId {
    BodyId {
        origin: form,
        slot: 0,
    }
}

/// The app on a document with one form.
fn with_form(cage: SubdCage) -> (AppHarness, FeatureId) {
    let mut doc = Document::new("form");
    let id = add(&mut doc, FeatureBox::new(FormFeature::new(cage)));
    let mut h = AppHarness::with_document(doc);
    h.drive_until_idle();
    (h, id)
}

fn kinds(h: &AppHarness) -> Vec<String> {
    h.document()
        .design()
        .timeline()
        .nodes()
        .map(|n| n.feature.kind().to_owned())
        .collect()
}

fn marker(h: &AppHarness) -> usize {
    h.document().design().timeline().marker()
}

fn applied(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn layer(h: &AppHarness) -> &FormLayer {
    h.app().doc_layer::<FormLayer>().expect("form layer")
}

fn session(h: &AppHarness) -> Option<&FormSession> {
    layer(h).session()
}

fn in_context(h: &AppHarness) -> bool {
    h.app().active_document().contexts.contains(&FORM_CONTEXT)
}

fn create_form(h: &mut AppHarness) -> FeatureId {
    h.run_command(CREATE_FORM_CMD);
    h.drive_until_idle();
    session(h).expect("an open form").feature
}

fn edit(h: &mut AppHarness, id: FeatureId) {
    h.app_mut().edit_feature(id);
    h.drive_until_idle();
}

fn finish(h: &mut AppHarness) {
    h.run_command(FINISH_FORM_CMD);
    h.drive_until_idle();
}

fn undo(h: &mut AppHarness) {
    h.app_mut().with_cx(|cx| cx.undo());
    h.drive_until_idle();
}

fn submit(h: &mut AppHarness, command: Command) {
    h.app_mut().submit(CommitBatch {
        label: "Test edit".into(),
        commands: vec![command],
    });
    h.drive_until_idle();
}

/// Moves one cage vertex of form `id`, as the Form tools will: one `EditFeature`.
fn edit_cage(h: &mut AppHarness, id: FeatureId) {
    let (_, node) = h.document().design().timeline().node(id).unwrap();
    let f = node.feature.get().as_any();
    let cage = &f.downcast_ref::<FormFeature>().unwrap().cage;
    let v = cage.vertices().next().unwrap();
    let moved = cage.with_positions(&[(v, cage.position(v) * 1.5)]).unwrap();
    submit(
        h,
        Command::EditFeature {
            id,
            feature: FeatureBox::new(FormFeature::new(moved)),
        },
    );
}

fn ctrl(h: &mut AppHarness, key: egui::Key) {
    h.kittest()
        .key_press_modifiers(egui::Modifiers::COMMAND, key);
    h.kittest().step();
    h.drive_until_idle();
}

fn smooth(cage: &SubdCage, q: DisplayQuality) -> DisplayGeometry {
    let geom = amg_doc::BodyGeom::Form(Arc::new(SubdMesh::new(Arc::new(cage.clone()))));
    FormTessellator
        .tessellate_display(&geom, q, &JobCtx::detached())
        .unwrap()
}

fn boxed(cage: &SubdCage) -> DisplayGeometry {
    let geom = amg_doc::BodyGeom::Form(Arc::new(SubdMesh::new(Arc::new(cage.clone()))));
    CageTessellator
        .tessellate_display(&geom, DisplayQuality::Normal, &JobCtx::detached())
        .unwrap()
}

// ---- Done-when 1 -------------------------------------------------------------------------------

#[test]
fn create_form_shows_the_form_tab_and_finish_hides_it() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    assert!(h.kittest().query_by_label("FORM").is_none());
    let form = create_form(&mut h);
    assert_eq!(kinds(&h), ["form.create"]);
    assert!(in_context(&h));
    assert_eq!(h.app().active_tab(), Some(FORM_TAB), "the tab has focus");
    assert_eq!(h.app().active_tool(), Some(FORM_SELECT_CMD));
    for label in [
        "FORM",
        "CREATE ⏷",
        "MODIFY ⏷",
        "SYMMETRY ⏷",
        "UTILITIES ⏷",
        "FINISH FORM ⏷",
    ] {
        assert!(h.kittest().query_by_label(label).is_some(), "{label}");
    }
    let body = body_of(form);
    assert!(h.scene().display_mesh(body).is_some(), "the body is shown");

    finish(&mut h);
    assert!(!in_context(&h));
    assert!(session(&h).is_none());
    assert!(h.kittest().query_by_label("FORM").is_none());
    assert_eq!(h.app().active_tool(), None);
}

#[test]
fn esc_cancels_create_form_and_leaves_no_node() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    create_form(&mut h);
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert!(kinds(&h).is_empty());
    assert_eq!(applied(&h), 0, "no undo entry either");
    assert!(!in_context(&h) && session(&h).is_none());
    assert!(h.kittest().query_by_label("FORM").is_none());
    assert_eq!(h.app().active_tool(), None);
}

#[test]
fn esc_keeps_a_changed_form_open_and_enter_does_not_leave() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let form = create_form(&mut h);
    edit_cage(&mut h, form);
    h.key(egui::Key::Escape);
    h.key(egui::Key::Enter);
    h.drive_until_idle();
    assert_eq!(session(&h).map(|s| s.feature), Some(form));
    assert_eq!(kinds(&h), ["form.create"]);
    // The change undone: Esc cancels again.
    undo(&mut h);
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert!(session(&h).is_none() && kinds(&h).is_empty());
}

#[test]
fn undoing_create_form_ends_the_session() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    create_form(&mut h);
    undo(&mut h);
    assert!(kinds(&h).is_empty());
    assert!(session(&h).is_none() && !in_context(&h));
}

// ---- Done-when 2 -------------------------------------------------------------------------------

#[test]
fn finish_adds_one_convert_also_after_re_entering() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let form = create_form(&mut h);
    let before = applied(&h);
    finish(&mut h);
    assert_eq!(kinds(&h), ["form.create", "form.convert"]);
    assert_eq!(marker(&h), 2);
    assert_eq!(applied(&h), before + 1, "one undo entry");
    let t = h.document().design().timeline();
    let f = t.node_at(1).unwrap().feature.get().as_any();
    let convert = f.downcast_ref::<FormConvertFeature>().unwrap();
    assert_eq!(convert.body, body_of(form));
    assert!(matches!(convert.target, ConvertTarget::Brep(_)));

    // Re-entering rolls back to the form, finishing restores the marker and adds nothing.
    for _ in 0..2 {
        edit(&mut h, form);
        assert_eq!(session(&h).map(|s| s.feature), Some(form));
        assert!(in_context(&h));
        assert_eq!(marker(&h), 1, "rolled back to the form");
        edit_cage(&mut h, form);
        finish(&mut h);
        assert_eq!(kinds(&h), ["form.create", "form.convert"]);
        assert_eq!(marker(&h), 2);
    }
}

#[test]
fn finish_converts_the_form_before_later_features_and_keeps_the_rollback_marker() {
    // form, other form, other form | other form (rolled back).
    let mut doc = Document::new("order");
    let ids: Vec<FeatureId> = (0..4)
        .map(|_| {
            add(
                &mut doc,
                FeatureBox::new(FormFeature::new(starter_cage().unwrap())),
            )
        })
        .collect();
    doc.apply(Command::SetMarker { index: 3 }).unwrap();
    let mut h = AppHarness::with_document(doc);
    h.drive_until_idle();
    edit(&mut h, ids[0]);
    assert_eq!(marker(&h), 1);
    finish(&mut h);
    let t = h.document().design().timeline();
    assert_eq!(
        kinds(&h),
        [
            "form.create",
            "form.convert",
            "form.create",
            "form.create",
            "form.create"
        ]
    );
    assert_eq!(t.marker(), 4);
    assert_eq!(t.node(ids[3]).unwrap().0, 4, "still rolled back");
}

#[test]
fn a_conversion_that_keeps_the_form_body_stays_valid() {
    let (mut h, form) = with_form(starter_cage().unwrap());
    let mut keep = FormConvertFeature::mesh(body_of(form), 0.1);
    keep.output = amg_features::mesh::OutputMode::NewBody;
    let root = h.document().design().root();
    submit(
        &mut h,
        Command::AddFeature {
            at: None,
            feature: FeatureBox::new(keep),
            context: root,
            name: None,
        },
    );
    edit(&mut h, form);
    finish(&mut h);
    // The B-rep conversion replaces the Form body, so it comes after the one that reads it.
    let t = h.document().design().timeline();
    let targets: Vec<bool> = t
        .nodes()
        .filter_map(|n| {
            n.feature
                .get()
                .as_any()
                .downcast_ref::<FormConvertFeature>()
        })
        .map(|c| matches!(c.target, ConvertTarget::Brep(_)))
        .collect();
    assert_eq!(targets, [false, true]);
    assert_eq!(marker(&h), 3);
}

#[test]
fn the_subd_preference_keeps_the_form_body() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let mut prefs = h.app().prefs().clone();
    prefs
        .module_mut("form")
        .insert("finish_output".into(), "subd".into());
    h.app_mut().set_prefs(prefs);
    let form = create_form(&mut h);
    finish(&mut h);
    assert_eq!(kinds(&h), ["form.create"]);
    assert!(session(&h).is_none());
    let eval = h.document().evaluated();
    assert!(matches!(
        eval.body(body_of(form)).unwrap().geom,
        amg_doc::BodyGeom::Form(_)
    ));
    // Back to the default for tests that share the process (plain `cargo test`).
    h.app_mut().set_prefs(amg_ui::prefs::Prefs::default());
}

// ---- leaving a re-entered form -----------------------------------------------------------------

#[test]
fn esc_or_undo_after_re_entering_restores_the_timeline() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let form = create_form(&mut h);
    finish(&mut h);
    let before = applied(&h);
    edit(&mut h, form);
    assert!(session(&h).unwrap().is_rolled_back());
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert!(session(&h).is_none() && !in_context(&h));
    assert_eq!((marker(&h), applied(&h)), (2, before));

    edit(&mut h, form);
    undo(&mut h);
    assert!(session(&h).is_none() && !in_context(&h));
    assert_eq!((marker(&h), applied(&h)), (2, before));
}

#[test]
fn deleting_the_open_form_rolls_forward_again() {
    let mut doc = Document::new("delete");
    let a = add(
        &mut doc,
        FeatureBox::new(FormFeature::new(starter_cage().unwrap())),
    );
    let b = add(
        &mut doc,
        FeatureBox::new(FormFeature::new(starter_cage().unwrap())),
    );
    let mut h = AppHarness::with_document(doc);
    h.drive_until_idle();
    edit(&mut h, a);
    assert_eq!(marker(&h), 1);
    submit(&mut h, Command::DeleteFeatures { ids: vec![a] });
    assert!(session(&h).is_none() && !in_context(&h));
    assert!(h.document().design().timeline().contains(b));
    assert_eq!(marker(&h), 1, "the other form is computed");
}

#[test]
fn saving_in_a_session_writes_the_restored_marker() {
    use amg_ui::layer::DocLayer as _;

    let mut h = AppHarness::new();
    h.drive_until_idle();
    let form = create_form(&mut h);
    finish(&mut h);
    edit(&mut h, form);
    let mut snap = h.document().snapshot();
    layer(&h).prepare_save(&mut snap);
    assert_eq!(snap.timeline().marker(), 2);
    assert_eq!(marker(&h), 1, "the open document stays rolled back");
}

// ---- Done-when 3 -------------------------------------------------------------------------------

#[test]
fn ctrl_1_2_3_switch_the_display_mode() {
    let (mut h, form) = with_form(cages::c1());
    let body = body_of(form);
    // Outside the environment the shortcuts do nothing.
    ctrl(&mut h, egui::Key::Num1);
    assert_eq!(layer(&h).display(), FormDisplay::Smooth);
    edit(&mut h, form);
    let tris = |h: &AppHarness| h.scene().display_mesh(body).unwrap().triangle_count();
    let overlays = |h: &AppHarness| h.app().tool_overlays().primitive_count();
    let (smooth_tris, plain) = (tris(&h), overlays(&h));
    assert_eq!(smooth_tris, 216 * 16 * 2);

    ctrl(&mut h, egui::Key::Num1);
    assert_eq!(layer(&h).display(), FormDisplay::Box);
    assert_eq!(tris(&h), 216 * 2, "the flat cage");
    assert_eq!(overlays(&h), plain + 1, "the vertices");

    ctrl(&mut h, egui::Key::Num2);
    assert_eq!(layer(&h).display(), FormDisplay::ControlFrame);
    assert_eq!(tris(&h), smooth_tris);
    assert_eq!(overlays(&h), plain + 432 + 1, "the edges and the vertices");

    ctrl(&mut h, egui::Key::Num3);
    assert_eq!(layer(&h).display(), FormDisplay::Smooth);
    assert_eq!((tris(&h), overlays(&h)), (smooth_tris, plain));

    // The toolbar commands do the same; choosing the active mode again keeps it. Leaving the
    // environment shows the body smooth.
    h.run_command(DISPLAY_BOX_CMD);
    h.run_command(DISPLAY_BOX_CMD);
    h.drive_until_idle();
    assert_eq!(layer(&h).display(), FormDisplay::Box);
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert!(session(&h).is_none());
    assert_eq!((tris(&h), overlays(&h)), (smooth_tris, plain));
    h.run_command(DISPLAY_SMOOTH_CMD);
    assert_eq!(layer(&h).display(), FormDisplay::Box, "disabled outside");
}

/// The software adapter (WARP on Windows), as in CI.
fn warp() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let cfg = GpuConfig {
        force_fallback_adapter: true,
        ..GpuConfig::default()
    };
    match Gpu::new_blocking(&cfg) {
        Ok(gpu) => Some(gpu),
        Err(e) => {
            assert!(
                std::env::var("AMG_REQUIRE_GPU").as_deref() != Ok("1"),
                "no software adapter: {e}"
            );
            eprintln!("skipping: no software adapter ({e})");
            None
        }
    }
}

fn render_state(gpu: &Gpu) -> egui_wgpu::RenderState {
    let format = wgpu::TextureFormat::Rgba8Unorm;
    egui_wgpu::RenderState {
        adapter: gpu.adapter().clone(),
        available_adapters: vec![gpu.adapter().clone()],
        instance: gpu.instance().clone(),
        device: gpu.device().clone(),
        queue: gpu.queue().clone(),
        target_format: format,
        renderer: Arc::new(egui::mutex::RwLock::new(egui_wgpu::Renderer::new(
            gpu.device(),
            format,
            egui_wgpu::RendererOptions::default(),
        ))),
        surface_config: egui_wgpu::SurfaceConfig::HIGH_THROUGHPUT,
    }
}

fn capture(rs: &egui_wgpu::RenderState, view: ViewId) -> image::RgbaImage {
    let img = egui_glue::with_renderer(rs, |r| {
        r.set_view_size(view, [480, 360]);
        assert!(r.prepare_view(view), "pipeline variants did not finish");
        r.capture(view).unwrap()
    })
    .unwrap()
    .wait()
    .unwrap();
    image::RgbaImage::from_raw(img.size[0], img.size[1], img.pixels).unwrap()
}

#[test]
fn gpu_display_mode_snapshots() {
    let Some(gpu) = warp() else {
        return;
    };
    let rs = render_state(&gpu);
    egui_glue::install(&rs, Arc::clone(&gpu), &RendererConfig::default(), 1).unwrap();
    let view = egui_glue::with_renderer(&rs, |r| r.create_view([4, 4])).unwrap();
    let mut h = AppHarness::builder()
        .viewport(Box::new(RenderViewport::new(rs.clone(), view)))
        .build();
    h.app_mut()
        .set_scene_backend(Box::new(GpuSceneBackend::egui(rs.clone()).unwrap()));
    let mut doc = Document::new("snapshot");
    let form = add(&mut doc, FeatureBox::new(FormFeature::new(cages::c1())));
    let tab = h.app_mut().add_document("snapshot".into(), doc);
    h.app_mut().activate(tab);
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(-70.0, -110.0, 115.0),
        target: Point3::new(30.0, 30.0, 27.0),
        up: amg_core::Dir3::Z,
        projection: Projection::Perspective { fov_y: 0.6 },
    };
    h.drive_until_idle();
    edit(&mut h, form);
    // WARP rasterises identically run to run; the tolerance covers driver updates.
    let opts = SnapshotOptions::new().threshold(0.6).max_failed_pixels(64);
    let mut images = Vec::new();
    for (key, mode, name) in [
        (egui::Key::Num1, FormDisplay::Box, "form_box"),
        (
            egui::Key::Num2,
            FormDisplay::ControlFrame,
            "form_control_frame",
        ),
        (egui::Key::Num3, FormDisplay::Smooth, "form_smooth"),
    ] {
        ctrl(&mut h, key);
        assert_eq!(layer(&h).display(), mode);
        let img = capture(&rs, view);
        image_snapshot_options(&img, name, &opts);
        images.push(img);
    }
    assert!(images[0] != images[1] && images[1] != images[2] && images[0] != images[2]);
}

// ---- Done-when 4 -------------------------------------------------------------------------------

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

#[test]
fn a_c2_form_is_displayed_from_jobs_without_blocking_a_frame() {
    use tracing_subscriber::layer::SubscriberExt as _;

    let cage = cages::c2();
    assert_eq!(cage.face_count(), 2000);
    for q in [
        DisplayQuality::Preview,
        DisplayQuality::Normal,
        DisplayQuality::Fine,
    ] {
        let t = Instant::now();
        let g = smooth(&cage, q);
        eprintln!(
            "FRM-17 C2 {q:?}: {} triangles in {:?}",
            g.mesh.triangle_count(),
            t.elapsed()
        );
    }

    // A first form warms up fonts, layout and the panels, so the frames measured are steady.
    let (mut h, form) = with_form(starter_cage().unwrap());
    edit(&mut h, form);
    ctrl(&mut h, egui::Key::Num2);
    let body = body_of(form);
    assert_eq!(h.scene().quality(), DisplayQuality::Normal);
    let started = h.scene().stats();
    let times = FrameTimes::default();
    let subscriber = tracing_subscriber::registry().with(times.clone());
    let last = tracing::subscriber::with_default(subscriber, || {
        // Ten edits, one per frame, as a drag makes them: the newest is what ends up shown.
        let mut last = cage.clone();
        for i in 1..=10 {
            let v = last.vertices().next().unwrap();
            let p = last.position(v) + Vec3::X * f64::from(i);
            last = last.with_positions(&[(v, p)]).unwrap();
            h.app_mut().submit(CommitBatch {
                label: "Edit".into(),
                commands: vec![Command::EditFeature {
                    id: form,
                    feature: FeatureBox::new(FormFeature::new(last.clone())),
                }],
            });
            h.kittest().step();
        }
        h.drive_until_idle();
        for key in [egui::Key::Num1, egui::Key::Num2, egui::Key::Num3] {
            ctrl(&mut h, key);
        }
        // Mode changes while the job threads are busy: each replaces the tessellation that
        // waits, so one mesh is built and it is the last mode's.
        let superseded = h.scene().stats().superseded;
        let release = Arc::new(AtomicBool::new(false));
        let blockers: Vec<_> = (0..2)
            .map(|_| {
                let release = Arc::clone(&release);
                h.app()
                    .jobs()
                    .spawn_fn("Occupy a thread", SpawnOptions::default(), move |_| {
                        while !release.load(Ordering::SeqCst) {
                            std::thread::sleep(Duration::from_millis(1));
                        }
                        Ok::<_, amg_core::Error>(())
                    })
            })
            .collect();
        for mode in [
            DISPLAY_BOX_CMD,
            DISPLAY_SMOOTH_CMD,
            DISPLAY_BOX_CMD,
            DISPLAY_SMOOTH_CMD,
        ] {
            h.app_mut().request_command(mode);
            // The command runs at the end of one frame, the layer shows it in the next.
            h.kittest().step();
            h.kittest().step();
        }
        assert_eq!(h.scene().stats().superseded - superseded, 3);
        let old = h.scene().display_mesh(body).unwrap();
        assert_eq!(old.triangle_count(), 64_000, "still shown meanwhile");
        release.store(true, Ordering::SeqCst);
        h.drive_until_idle();
        drop(blockers);
        last
    });
    let stats = h.scene().stats();
    let mut t = times.0.lock().unwrap().clone();
    t.sort();
    let (p50, max) = (t[t.len() / 2], t[t.len() - 1]);
    let over = t.iter().filter(|d| **d > Duration::from_millis(16)).count();
    eprintln!(
        "FRM-17 C2 in the app, 10 edits and 3 display modes: {} frames, p50 {p50:?}, max {max:?}, \
         {over} over 16 ms; {} tessellations, {} superseded",
        t.len(),
        stats.tessellations - started.tessellations,
        stats.superseded - started.superseded
    );
    assert_eq!(stats.failed, started.failed);
    let shown = h.scene().display_mesh(body).unwrap();
    let want = smooth(&last, DisplayQuality::Normal).mesh;
    assert_eq!(shown.triangle_count(), 2000 * 16 * 2);
    assert_eq!(shown.data.positions, want.data.positions, "the latest edit");
    assert!(max < Duration::from_millis(100), "{max:?}");
    if std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1") {
        assert!(max < Duration::from_millis(16), "{max:?}");
    }
}

// ---- with the solid kernel (`--features testing,occt`) ------------------------------------------

/// Finish Form on C2 takes seconds in the kernel: the recompute job does it, the status bar shows
/// it, no frame waits, and the result is one solid in place of the form. Editing the form again
/// updates that solid through the same node.
#[cfg(feature = "occt")]
#[test]
fn finishing_a_c2_form_gives_a_solid_without_blocking_a_frame() {
    let (mut h, form) = with_form(cages::c2());
    let body = body_of(form);
    // The conversion, then the same node again after an edit of the re-entered form.
    for round in ["first", "after an edit"] {
        edit(&mut h, form);
        if round != "first" {
            edit_cage(&mut h, form);
        }
        let mut frames = Vec::new();
        let mut shown = 0;
        let t0 = Instant::now();
        h.app_mut().request_command(FINISH_FORM_CMD);
        loop {
            let t = Instant::now();
            h.kittest().step();
            frames.push(t.elapsed());
            shown += usize::from(h.app().activity().is_some());
            let solid = h
                .document()
                .evaluated()
                .body(body)
                .is_some_and(|b| matches!(b.geom, amg_doc::BodyGeom::Solid(_)));
            let idle = matches!(
                h.document().recompute_status(),
                amg_doc::RecomputeStatus::Idle
            );
            if solid && idle && session(&h).is_none() && h.scene().pending() == 0 {
                break;
            }
            assert!(t0.elapsed() < Duration::from_secs(120), "no solid");
            std::thread::sleep(Duration::from_millis(5));
        }
        let total = t0.elapsed();
        frames.sort();
        let max = frames[frames.len() - 1];
        eprintln!(
            "FRM-17 Finish Form on C2 ({round}): solid displayed after {total:?}; {} frames,              max {max:?}, activity shown in {shown}",
            frames.len()
        );
        assert_eq!(kinds(&h), ["form.create", "form.convert"]);
        let t = h.document().design().timeline();
        let convert = t.node_at(1).unwrap().id;
        let health = &h.document().evaluated().node(convert).unwrap().health;
        assert!(matches!(health, amg_doc::Health::Ok), "{health:?}");
        assert!(shown > 0, "the status bar shows the conversion");
        assert!(max < Duration::from_millis(100), "{max:?}");
        h.drive_until_idle();
    }
}

// ---- Done-when 5 -------------------------------------------------------------------------------

#[test]
fn every_face_of_c1_round_trips_through_the_pick_map() {
    let cage = cages::c1();
    let (mut h, form) = with_form(cage.clone());
    let body = body_of(form);
    edit(&mut h, form);
    for key in [egui::Key::Num1, egui::Key::Num3] {
        ctrl(&mut h, key);
        let mesh = Arc::clone(h.scene().display_mesh(body).unwrap());
        let map = h.scene().pick_map();
        let mut seen = 0;
        for f in cage.faces() {
            let target = PickTarget::Body {
                body,
                instance: 0,
                sub: Some((TopoKind::Face, f.0)),
            };
            let (key, sub) = map.render(&target).expect("displayed");
            let want = RenderSub {
                kind: RenderSubKind::Face,
                index: f.0,
            };
            assert_eq!(sub, Some(want));
            assert_eq!(map.target(key, sub), Some(target));
            // The triangles with that sub-id are the face's: they lie near its corners' centre.
            let range = mesh.face_ranges[f.0 as usize].clone();
            assert!(!range.is_empty());
            let centre = cage
                .face_vertices(f)
                .iter()
                .map(|&v| cage.position(v))
                .sum::<Point3>()
                / 4.0;
            for t in range {
                assert_eq!(mesh.face_of_triangle(t), Some(f.0));
                for &i in &mesh.data.indices[t as usize * 3..][..3] {
                    let p = mesh.data.positions[i as usize].map(f64::from);
                    let d = (mesh.data.origin + Vec3::from_array(p)).distance(centre);
                    assert!(d < 12.0, "{f:?}: {d} mm from its 10 mm face");
                }
                seen += 1;
            }
        }
        assert_eq!(seen, mesh.triangle_count(), "no triangle without a face");
        // Edges: the same for every `EdgeId`.
        for e in cage.edges() {
            let target = PickTarget::Body {
                body,
                instance: 0,
                sub: Some((TopoKind::Edge, e.0)),
            };
            let (key, sub) = map.render(&target).expect("displayed");
            assert_eq!(map.target(key, sub), Some(target));
        }
    }
}

// ---- the tessellators --------------------------------------------------------------------------

/// No vertex belongs to two faces (the face id is a vertex attribute), normals are unit length and
/// agree with the triangles.
fn check_mesh(cage: &SubdCage, g: &DisplayGeometry, min_dot: f64) {
    let m = &g.mesh;
    assert_eq!(m.face_ranges.len(), cage.id_counters()[2] as usize);
    let mut owner = vec![None; m.data.positions.len()];
    for t in 0..m.triangle_count() {
        let f = m.face_of_triangle(t).unwrap();
        let tri = &m.data.indices[t as usize * 3..][..3];
        let p: Vec<Vec3> = tri
            .iter()
            .map(|&i| Vec3::from_array(m.data.positions[i as usize].map(f64::from)))
            .collect();
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize();
        for &i in tri {
            assert!(owner[i as usize].is_none_or(|o| o == f));
            owner[i as usize] = Some(f);
            let v = Vec3::from_array(m.data.normals[i as usize].map(f64::from));
            assert!((v.length() - 1.0).abs() < 1e-5);
            assert!(v.dot(n) > min_dot, "face {f}: {v} against {n}");
        }
    }
    let (edges, ids) = (g.edges.as_ref().unwrap(), g.edge_ids.as_ref().unwrap());
    let want: Vec<u32> = cage.edges().map(|e| e.0).collect();
    assert_eq!(*ids, want);
    assert_eq!(edges.polylines.len(), ids.len());
}

#[test]
fn smooth_meshes_are_shaded_one_sided_at_creases_and_follow_the_cage_edges() {
    let c1 = cages::c1();
    for (q, level) in [
        (DisplayQuality::Preview, 1),
        (DisplayQuality::Normal, 2),
        (DisplayQuality::Fine, 3),
    ] {
        let g = smooth(&c1, q);
        assert_eq!(g.mesh.triangle_count(), 216 * 4u32.pow(level) * 2);
        // Coarse triangles turn fast where a crease runs out; everywhere else they follow.
        check_mesh(&c1, &g, 0.6);
        // Along a 90° crease each side has its own normal; a shared one would be 45° off.
        let corner = |x: f64| {
            let p = Point3::new(x, 0.0, 0.0);
            c1.vertices().find(|&v| c1.position(v) == p).unwrap()
        };
        let crease = c1.find_edge(corner(20.0), corner(30.0)).unwrap();
        let [a, b] = c1.edge_faces(crease).map(|f| {
            let (f, m) = (f.unwrap(), &g.mesh);
            let tris = m.face_ranges[f.0 as usize].clone();
            let on_crease = (tris.start * 3..tris.end * 3)
                .map(|i| m.data.indices[i as usize] as usize)
                .filter(|&v| {
                    let p = m.data.positions[v].map(f64::from);
                    let edges = g.edges.as_ref().unwrap();
                    let i = c1.edges().position(|e| e == crease).unwrap();
                    let line = &edges.polylines[i];
                    (line.first..line.first + line.len).any(|k| {
                        Vec3::from_array(edges.points[k as usize].map(f64::from))
                            .distance(Vec3::from_array(p))
                            < 1e-4
                    })
                })
                .collect::<BTreeSet<_>>();
            assert_eq!(on_crease.len(), (1 << level) + 1);
            on_crease
                .iter()
                .map(|&v| Vec3::from_array(m.data.normals[v].map(f64::from)))
                .sum::<Vec3>()
                .normalize()
        });
        eprintln!("FRM-17 C1 {q:?}: crease normals {a} and {b}");
        assert!(a.dot(b) < 0.3, "{a} and {b}");
        // Each edge's curve starts and ends at the limit points of the edge's vertices.
        let limit = amg_subd::eval::limit_of_vertices(&c1);
        let at: std::collections::HashMap<_, _> = c1.vertices().zip(&limit).collect();
        let edges = g.edges.as_ref().unwrap();
        for (e, line) in c1.edges().zip(&edges.polylines) {
            assert_eq!(line.len, (1 << level) + 1);
            let point = |i: u32| {
                edges.origin
                    + Vec3::from_array(edges.points[(line.first + i) as usize].map(f64::from))
            };
            for (v, i) in c1.edge_vertices(e).into_iter().zip([0, line.len - 1]) {
                // Where a crease ends inside the surface, OpenSubdiv's limit mask depends on the
                // level it is applied at.
                let sharp = c1.vertex_edges(v);
                let sharp = sharp.iter().filter(|&&e| c1.edge_sharpness(e) > 0.0);
                if sharp.count() != 1 {
                    assert!(point(i).distance(at[&v].point) < 1e-4, "{e:?} {v:?}");
                }
            }
            for i in 1..line.len {
                assert!(point(i).distance(point(i - 1)) < 12.0 / f64::from(1 << level) * 1.5);
            }
        }
    }
}

#[test]
fn faces_that_are_not_quads_and_open_cages_tessellate() {
    // A pentagonal prism without its top: one pentagon, five quads, five boundary edges.
    let ring = |z: f64| {
        (0..5).map(move |i| {
            let a = f64::from(i) * std::f64::consts::TAU / 5.0;
            Point3::new(10.0 * a.cos(), 10.0 * a.sin(), z)
        })
    };
    let pos: Vec<Point3> = ring(0.0).chain(ring(10.0)).collect();
    let mut faces = vec![vec![4, 3, 2, 1, 0]];
    faces.extend((0..5).map(|i| vec![i, (i + 1) % 5, 5 + (i + 1) % 5, 5 + i]));
    let cage = cages::from_polygons(&pos, &faces);
    let g = smooth(&cage, DisplayQuality::Normal);
    assert_eq!(g.mesh.triangle_count(), (5 + 5 * 4) * 4 * 2);
    assert!(!g.mesh.data.closed);
    check_mesh(&cage, &g, 0.5);
    let b = boxed(&cage);
    assert_eq!(b.mesh.triangle_count(), 5 + 5 * 2);
    check_mesh(&cage, &b, 0.999);
}

#[test]
fn the_starter_cage_is_a_closed_box_facing_out() {
    let cage = starter_cage().unwrap();
    assert_eq!((cage.vertex_count(), cage.face_count()), (26, 24));
    assert!(cage.is_closed());
    let b = cage.bbox();
    assert_eq!((b.min, b.max), (Point3::splat(-10.0), Point3::splat(10.0)));
    let g = boxed(&cage);
    let m = &g.mesh.data;
    let sides: BTreeSet<[i32; 3]> = m.normals.iter().map(|n| n.map(|c| c as i32)).collect();
    assert_eq!(sides.len(), 6);
    for (p, n) in m.positions.iter().zip(&m.normals) {
        let out: f32 = p.iter().zip(n).map(|(a, b)| a * b).sum();
        assert!((out - 10.0).abs() < 1e-5);
    }
}
