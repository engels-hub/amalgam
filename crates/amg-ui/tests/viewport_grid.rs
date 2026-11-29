//! RND-17 on the real viewport backend ([`RenderViewport`]): the ground grid is drawn by
//! default in an empty scene and around a body, in both themes, and the nav bar's "Grid" toggle
//! hides and shows it and is remembered in the view preferences across a restart. Headless egui
//! frames over a real device; `gpu_*` tests skip without an adapter.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::path::{Path, PathBuf};
use std::sync::Arc;

use amg_core::{Point3, Transform};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::egui_glue::{self, CameraAction};
use amg_render::{
    Camera, Instance, MeshData, OverlayList, Projection, RendererConfig, RgbaImage, ViewId,
    upload_mesh, wgpu,
};
use amg_ui::app::DocTabId;
use amg_ui::theme::ThemeTokens;
use amg_ui::view_prefs::ViewPrefs;
use amg_ui::viewport::{RenderViewport, ViewportBackend, ViewportFrame};
use egui::mutex::RwLock;
use egui_wgpu::RenderState;

const SIZE: [u32; 2] = [400, 300];

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    Some(Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens"))
}

fn render_state(gpu: &Gpu) -> RenderState {
    let format = wgpu::TextureFormat::Rgba8Unorm;
    RenderState {
        adapter: gpu.adapter().clone(),
        available_adapters: vec![gpu.adapter().clone()],
        instance: gpu.instance().clone(),
        device: gpu.device().clone(),
        queue: gpu.queue().clone(),
        target_format: format,
        renderer: Arc::new(RwLock::new(egui_wgpu::Renderer::new(
            gpu.device(),
            format,
            egui_wgpu::RendererOptions::default(),
        ))),
        surface_config: egui_wgpu::SurfaceConfig::HIGH_THROUGHPUT,
    }
}

/// A fresh preferences file path in the temporary folder.
fn prefs_file(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("amg-grid-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir.join("view-prefs.json")
}

/// One run of the app's viewport: its own egui context and renderer.
struct Harness {
    gpu: Arc<Gpu>,
    rs: RenderState,
    view: ViewId,
    ctx: egui::Context,
    viewport: RenderViewport,
    tokens: ThemeTokens,
    time: f64,
}

impl Harness {
    fn start(gpu: &Arc<Gpu>, prefs: &Path) -> Harness {
        let rs = render_state(gpu);
        egui_glue::install(&rs, Arc::clone(gpu), &RendererConfig::default(), 1).unwrap();
        let view = egui_glue::with_renderer(&rs, |r| r.create_view([4, 4])).unwrap();
        Harness {
            gpu: Arc::clone(gpu),
            rs: rs.clone(),
            view,
            ctx: egui::Context::default(),
            viewport: RenderViewport::new(rs, view).with_prefs_path(Some(prefs.to_owned())),
            tokens: ThemeTokens::dark(),
            time: 0.0,
        }
    }

    /// One frame; returns the centre of each text drawn.
    fn frame(&mut self, events: Vec<egui::Event>) -> Vec<(String, egui::Pos2)> {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(800.0, 600.0),
            )),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let camera = Camera {
            eye: Point3::new(0.0, -200.0, 100.0),
            target: Point3::ZERO,
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        let overlays = OverlayList::default();
        let frame = ViewportFrame {
            tokens: &self.tokens,
            doc: DocTabId(1),
            camera: &camera,
            overlays: &overlays,
            sections: &[],
        };
        let viewport = &mut self.viewport;
        let mut out = self.ctx.run_ui(input, |ui| {
            viewport.show(ui, &frame);
        });
        let texts = out
            .shapes
            .iter()
            .filter_map(|c| match &c.shape {
                egui::Shape::Text(t) => Some((
                    t.galley.text().to_owned(),
                    t.visual_bounding_rect().center(),
                )),
                _ => None,
            })
            .collect();
        out.shapes.clear();
        out.drop_without_applying_deltas();
        texts
    }

    /// Where the nav bar's "Grid" toggle is.
    fn toggle(&mut self) -> egui::Pos2 {
        self.frame(Vec::new());
        self.frame(Vec::new())
            .into_iter()
            .find(|(t, _)| t == "Grid")
            .expect("the Grid toggle")
            .1
    }

    fn click(&mut self, pos: egui::Pos2) {
        let button = |pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::default(),
        };
        self.frame(vec![egui::Event::PointerMoved(pos)]);
        self.frame(vec![button(true)]);
        self.frame(vec![button(false)]);
        self.frame(Vec::new());
    }

    /// The view as the renderer draws it now.
    fn image(&self) -> RgbaImage {
        let view = self.view;
        egui_glue::with_renderer(&self.rs, |r| {
            r.set_view_size(view, SIZE);
            assert!(r.prepare_view(view), "pipeline variants did not finish");
            r.capture(view).unwrap()
        })
        .unwrap()
        .wait()
        .unwrap()
    }

    /// Pixels the ground grid contributes to the view as the viewport set it up.
    fn grid_pixels(&self) -> usize {
        let view = self.view;
        let set = |on: bool| {
            egui_glue::with_renderer(&self.rs, |r| {
                r.view_mut(view).unwrap().style.ground_grid = on;
            });
        };
        let shown = egui_glue::with_renderer(&self.rs, |r| r.view(view).unwrap().style.ground_grid)
            .unwrap();
        let drawn = self.image();
        set(false);
        let without = self.image();
        set(shown);
        drawn
            .pixels
            .chunks_exact(4)
            .zip(without.pixels.chunks_exact(4))
            .filter(|(a, b)| a != b)
            .count()
    }

    fn add_body(&self) {
        let p = |x: f32, y: f32| [x, y, 10.0];
        let data = MeshData {
            origin: Point3::ZERO,
            positions: vec![
                p(-30.0, -30.0),
                p(30.0, -30.0),
                p(30.0, 30.0),
                p(-30.0, 30.0),
            ],
            normals: Vec::new(),
            indices: vec![0, 1, 2, 0, 2, 3],
            closed: false,
        };
        let mesh = upload_mesh(&self.gpu, &data, &JobCtx::detached()).unwrap();
        egui_glue::with_renderer(&self.rs, |r| {
            let key = r.scene_mut().insert_mesh(mesh);
            r.scene_mut()
                .add_instance(Instance::new(key, Transform::IDENTITY));
        });
    }
}

#[test]
fn gpu_ground_grid_is_on_by_default_empty_and_with_a_body() {
    let Some(gpu) = gpu() else { return };
    let prefs = prefs_file("default");
    let mut h = Harness::start(&gpu, &prefs);
    for tokens in [ThemeTokens::dark(), ThemeTokens::light()] {
        h.tokens = tokens;
        h.frame(Vec::new());
        assert!(h.viewport.ground_grid_shown());
        let empty = h.grid_pixels();
        assert!(empty > 3000, "{empty} grid pixels in an empty design");
    }
    let empty = h.grid_pixels();
    h.add_body();
    h.frame(Vec::new());
    let with_body = h.grid_pixels();
    assert!(
        with_body > 1000 && with_body < empty,
        "around the body, hidden behind it: {with_body} of {empty}"
    );
    assert!(
        !prefs.exists(),
        "nothing is written until a setting changes"
    );
}

#[test]
fn gpu_grid_toggle_hides_and_shows_and_survives_a_restart() {
    let Some(gpu) = gpu() else { return };
    let prefs = prefs_file("toggle");
    {
        let mut h = Harness::start(&gpu, &prefs);
        let toggle = h.toggle();
        assert!(
            h.viewport
                .input_exclusions()
                .iter()
                .any(|r| r.contains(toggle)),
            "a press on the toggle is not viewport input"
        );
        assert!(h.grid_pixels() > 3000);
        h.click(toggle);
        assert!(!h.viewport.ground_grid_shown());
        assert_eq!(h.grid_pixels(), 0);
        assert!(
            !h.viewport
                .take_camera_actions()
                .iter()
                .any(|a| matches!(a, CameraAction::SetGroundGrid(_))),
            "the viewport applies it itself"
        );
    }
    assert!(!ViewPrefs::load(&prefs).ground_grid);
    // A restart: a new viewport over the same preferences.
    {
        let mut h = Harness::start(&gpu, &prefs);
        assert!(!h.viewport.ground_grid_shown());
        let toggle = h.toggle();
        assert_eq!(h.grid_pixels(), 0);
        h.click(toggle);
        assert!(h.viewport.ground_grid_shown());
        assert!(h.grid_pixels() > 3000);
    }
    let h = Harness::start(&gpu, &prefs);
    assert!(h.viewport.ground_grid_shown());
    std::fs::remove_dir_all(prefs.parent().unwrap()).unwrap();
}
