//! RND-15 in the app: [`RenderViewport`] puts the hovered view-cube region into the view it
//! draws, and a tool's cursor gives way to the backend's own widgets. Headless egui frames; the
//! `gpu_*` test uses a real device and skips without an adapter.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::borrow::Cow;
use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::egui_glue::{self, CameraAction};
use amg_render::nav::{self, CubeRegion, StandardView, ViewCube};
use amg_render::{Camera, OverlayList, Projection, RendererConfig, RgbaImage, ViewId, wgpu};
use amg_ui::CommitBatch;
use amg_ui::app::DocTabId;
use amg_ui::command::{CmdAction, CmdId, CommandDef};
use amg_ui::input::ViewportEvent;
use amg_ui::module::{Registrar, UiModule};
use amg_ui::testing::AppHarness;
use amg_ui::theme::ThemeTokens;
use amg_ui::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use amg_ui::viewport::{NullViewport, RenderViewport, ViewportBackend, ViewportFrame};
use egui::mutex::RwLock;
use egui_wgpu::RenderState;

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

/// The app's viewport at 1 px per point.
struct Harness {
    rs: RenderState,
    view: ViewId,
    ctx: egui::Context,
    viewport: RenderViewport,
    tokens: ThemeTokens,
    camera: Camera,
    time: f64,
    rect: egui::Rect,
    cursor: egui::CursorIcon,
}

impl Harness {
    fn new(gpu: &Arc<Gpu>) -> Harness {
        let rs = render_state(gpu);
        egui_glue::install(&rs, Arc::clone(gpu), &RendererConfig::default(), 1).unwrap();
        let view = egui_glue::with_renderer(&rs, |r| r.create_view([4, 4])).unwrap();
        Harness {
            rs: rs.clone(),
            view,
            ctx: egui::Context::default(),
            viewport: RenderViewport::new(rs, view),
            tokens: ThemeTokens::dark(),
            camera: Camera {
                eye: Point3::ZERO + StandardView::Home.eye_direction() * 200.0,
                target: Point3::ZERO,
                up: amg_core::Dir3::Z,
                projection: Projection::Perspective { fov_y: 0.8 },
            },
            time: 0.0,
            rect: egui::Rect::NOTHING,
            cursor: egui::CursorIcon::Default,
        }
    }

    fn frame(&mut self, events: Vec<egui::Event>) {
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
        let overlays = OverlayList::default();
        let frame = ViewportFrame {
            tokens: &self.tokens,
            doc: DocTabId(1),
            camera: &self.camera,
            overlays: &overlays,
            sections: &[],
        };
        let viewport = &mut self.viewport;
        let mut rect = egui::Rect::NOTHING;
        let mut out = self.ctx.run_ui(input, |ui| {
            rect = viewport.show(ui, &frame).rect;
        });
        self.rect = rect;
        self.cursor = out.platform_output.cursor_icon;
        out.shapes.clear();
        out.drop_without_applying_deltas();
    }

    fn size_px(&self) -> [u32; 2] {
        [
            self.rect.width().round() as u32,
            self.rect.height().round() as u32,
        ]
    }

    /// Where the cube-surface point `p` is, as a view pixel.
    fn cube_pixel(&self, p: Vec3) -> [f64; 2] {
        let [x, y, w, _] = ViewCube::for_scale(1.0).rect_px(self.size_px());
        let q = nav::view_cube_camera(&self.camera)
            .project(p, [w, w])
            .unwrap();
        [f64::from(x) + q[0], f64::from(y) + q[1]]
    }

    fn pos(&self, px: [f64; 2]) -> egui::Pos2 {
        self.rect.min + egui::vec2(px[0] as f32, px[1] as f32)
    }

    fn move_to(&mut self, pos: egui::Pos2) {
        self.frame(vec![egui::Event::PointerMoved(pos)]);
        self.frame(Vec::new());
    }

    /// The hovered region of the view as the renderer will draw it.
    fn hovered(&self) -> Option<CubeRegion> {
        egui_glue::with_renderer(&self.rs, |r| r.view(self.view).unwrap().view_cube.hover).unwrap()
    }

    fn image(&self) -> RgbaImage {
        let (view, size) = (self.view, self.size_px());
        egui_glue::with_renderer(&self.rs, |r| {
            r.set_view_size(view, size);
            assert!(r.prepare_view(view), "pipeline variants did not finish");
            r.capture(view).unwrap()
        })
        .unwrap()
        .wait()
        .unwrap()
    }
}

/// RND-15: the real viewport backend draws the highlight under the cursor only.
#[test]
fn gpu_hovering_the_cube_tints_the_region_and_a_click_goes_to_it() {
    let Some(gpu) = gpu() else { return };
    let mut h = Harness::new(&gpu);
    h.frame(Vec::new());
    h.frame(Vec::new());
    assert_eq!(h.hovered(), None, "no cursor, no highlight");
    // A point on two of the faces Home shows, off the face letters.
    let front = h.cube_pixel(Vec3::new(-0.45, -1.0, -0.45));
    let top = h.cube_pixel(Vec3::new(-0.45, 0.45, 1.0));
    let blue = |img: &RgbaImage, p: [f64; 2]| {
        let c = img.pixel(p[0] as u32, p[1] as u32);
        i32::from(c[2]) - i32::from(c[0])
    };
    let plain = h.image();
    assert!(blue(&plain, front) < 40 && blue(&plain, top) < 40);

    let at = h.pos(front);
    h.move_to(at);
    let region = CubeRegion::Face(StandardView::Front);
    assert_eq!(h.hovered(), Some(region));
    assert_eq!(h.cursor, egui::CursorIcon::PointingHand);
    let img = h.image();
    assert!(blue(&img, front) > 60, "front tint {}", blue(&img, front));
    assert!(blue(&img, top) < 40, "top stays plain");

    let button = |pressed| egui::Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::default(),
    };
    h.viewport.take_camera_actions();
    h.frame(vec![button(true)]);
    h.frame(vec![button(false)]);
    assert_eq!(
        h.viewport.take_camera_actions(),
        [CameraAction::Region(region)]
    );

    // Away from the cube the highlight goes.
    let centre = h.rect.center();
    h.move_to(centre);
    assert_eq!(h.hovered(), None);
    assert_eq!(h.cursor, egui::CursorIcon::Default);
    assert!(blue(&h.image(), front) < 40);
}

const CROSS: CmdId = CmdId("cubetest.cross");

/// A tool that asks for a crosshair every frame.
struct CrossTool;

impl Tool for CrossTool {
    fn id(&self) -> CmdId {
        CROSS
    }

    fn label(&self) -> Cow<'static, str> {
        "Cross".into()
    }

    fn input(&mut self, _: &ViewportEvent, _: &mut ToolCx<'_>) -> InputResult {
        InputResult::Ignored
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        cx.set_cursor(egui::CursorIcon::Crosshair);
    }

    fn finish(&mut self, _reason: FinishReason, _cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        None
    }
}

fn start_cross_tool(_: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(CrossTool)
}

fn register(r: &mut Registrar<'_>) {
    r.command(CommandDef::new(
        CROSS.0,
        "Cross",
        CmdAction::StartTool(start_cross_tool),
    ));
}

inventory::submit! { UiModule { id: "cubetest", register } }

/// `NullViewport` with a widget of its own in the top-left corner, which sets its cursor.
#[derive(Default)]
struct CornerWidget {
    rect: Option<egui::Rect>,
}

impl ViewportBackend for CornerWidget {
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
        let response = NullViewport.show(ui, frame);
        let rect = egui::Rect::from_min_size(response.rect.min, egui::vec2(80.0, 80.0));
        if ui.rect_contains_pointer(rect) {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        self.rect = Some(rect);
        response
    }

    fn input_exclusions(&self) -> Vec<egui::Rect> {
        self.rect.into_iter().collect()
    }
}

#[test]
fn a_tool_cursor_gives_way_to_the_viewport_widgets() {
    let mut h = AppHarness::builder()
        .viewport(Box::<CornerWidget>::default())
        .build();
    h.drive_until_idle();
    h.run_command(CROSS);
    let rect = h.camera_view().rect;
    let mut cursor_at = |pos: egui::Pos2| {
        h.hover_at(pos);
        h.hover_at(pos);
        h.kittest().output().platform_output.cursor_icon
    };
    assert_eq!(cursor_at(rect.center()), egui::CursorIcon::Crosshair);
    assert_eq!(
        // Below the shell's own overlay at the viewport's top edge (24 pt tall since UI-25).
        cursor_at(rect.min + egui::vec2(40.0, 70.0)),
        egui::CursorIcon::PointingHand
    );
    assert_eq!(cursor_at(rect.center()), egui::CursorIcon::Crosshair);
}
