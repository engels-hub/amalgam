//! The viewport tab: a backend draws the 3D view of the active document.
//!
//! The app uses [`RenderViewport`] (S10 `egui_glue`, shared device); tests use
//! [`NullViewport`], which paints only the theme's background so no GPU is needed.
//!
//! UI-03: the frame carries the document's camera, which [`RenderViewport`] writes into its S10
//! view; it also draws the view cube and the nav bar and hands their [`CameraAction`]s to the
//! router, and supplies a [`GpuPickService`] for its view.
//!
//! RND-17: [`RenderViewport`] draws the ground grid (on unless the user turned it off) in the
//! theme's grid colour; the nav bar's "Grid" toggle is remembered in the user's view
//! preferences ([`crate::view_prefs`]).
//!
//! UI-31: the document's x-ray flag reaches [`RenderViewport`] through
//! [`ViewportBackend::set_xray`] and becomes RND-05's `ViewStyle::xray`; the nav bar's Visual
//! Style menu shows it and returns `CameraAction::SetXRay`, which the router applies.
//!
//! RND-13: after a device loss only the renderer's placeholder is drawn (no view widgets), and a
//! "Stats" toggle in the top-left corner shows the diagnostics overlay (off by default).

use amg_render::egui_glue::{self, CameraAction, Viewport};
use amg_render::nav::NavMode;
use amg_render::{Background, Camera, ViewId};
use egui_wgpu::RenderState;
use std::path::PathBuf;

use crate::app::DocTabId;
use crate::pick::{GpuPickService, PickService};
use crate::theme::ThemeTokens;
use crate::view_prefs::ViewPrefs;

/// Nominal width of the nav bar, points.
const NAV_BAR_PT: f32 = 410.0;

/// What the shell hands the viewport backend each frame.
#[derive(Debug)]
pub struct ViewportFrame<'a> {
    /// Current theme colours (background, highlights).
    pub tokens: &'a ThemeTokens,
    /// The document shown.
    pub doc: DocTabId,
    /// The document's camera (UI-03).
    pub camera: &'a Camera,
    /// The active tool's overlays to draw this frame (RND-07; additive, INS-08).
    pub overlays: &'a amg_render::OverlayList,
    /// The view's section planes (RND-06; additive, INS-09: section analyses).
    pub sections: &'a [amg_render::SectionPlane],
}

/// Draws the 3D view into the viewport tab.
pub trait ViewportBackend: 'static {
    /// Fills `ui`'s available rect with the view.
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response;
    /// True if the GPU device was lost (status bar banner, UI-10).
    fn device_lost(&self) -> bool {
        false
    }
    /// The navigation mode of the shown document, handed over before each
    /// [`ViewportBackend::show`] so the nav bar can draw its button selected (additive,
    /// RND-16).
    fn set_nav_mode(&mut self, _mode: Option<NavMode>) {}
    /// Whether the shown document is in x-ray (the `view.xray` view flag), handed over before
    /// each [`ViewportBackend::show`] (additive, UI-31: RND-05 `ViewStyle::xray`).
    fn set_xray(&mut self, _on: bool) {}
    /// View-cube and nav-bar actions since the last call (UI-03; the router applies them).
    fn take_camera_actions(&mut self) -> Vec<CameraAction> {
        Vec::new()
    }
    /// Areas of the viewport covered by the backend's own widgets (view cube, nav bar), in
    /// points: presses there are not viewport input.
    fn input_exclusions(&self) -> Vec<egui::Rect> {
        Vec::new()
    }
    /// The pick service for this backend's view (`None`: the app uses `CpuPickService`).
    /// Called once by `AmalgamApp::new`.
    fn pick_service(&mut self) -> Option<Box<dyn PickService>> {
        None
    }
    /// After the frame's layout and end-of-frame work (headless backends render here; egui
    /// paints the real one through its callback).
    fn after_frame(&mut self) {}
}

/// A viewport that paints the theme's background gradient and nothing else (tests, kittest).
#[derive(Debug, Default)]
pub struct NullViewport;

impl ViewportBackend for NullViewport {
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
        let (rect, response) =
            ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        paint_gradient(
            ui.painter(),
            rect,
            frame.tokens.background_top,
            frame.tokens.background_bottom,
        );
        response
            .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Other, true, "Viewport"));
        response
    }
}

/// Paints a vertical gradient.
pub fn paint_gradient(
    painter: &egui::Painter,
    rect: egui::Rect,
    top: egui::Color32,
    bottom: egui::Color32,
) {
    let mut mesh = egui::Mesh::default();
    mesh.colored_vertex(rect.left_top(), top);
    mesh.colored_vertex(rect.right_top(), top);
    mesh.colored_vertex(rect.right_bottom(), bottom);
    mesh.colored_vertex(rect.left_bottom(), bottom);
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(0, 2, 3);
    painter.add(egui::Shape::mesh(mesh));
}

/// The real viewport: S10's renderer drawn through `egui_glue` on egui's own device.
pub struct RenderViewport {
    rs: RenderState,
    view: ViewId,
    /// The scene's section planes this viewport put there (INS-09), in frame order.
    sections: Vec<amg_render::SectionKey>,
    background: Option<[f32; 3]>,
    lost: bool,
    /// The diagnostics overlay is shown (RND-13).
    diagnostics: bool,
    /// The user's view preferences (RND-17: the ground grid).
    prefs: ViewPrefs,
    /// Where `prefs` is saved (`None`: not remembered).
    prefs_path: Option<PathBuf>,
    actions: Vec<CameraAction>,
    exclusions: Vec<egui::Rect>,
    /// The navigation mode the nav bar shows as selected (RND-16).
    nav_mode: Option<NavMode>,
    /// The shown document is in x-ray (UI-31).
    xray: bool,
}

impl std::fmt::Debug for RenderViewport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RenderViewport")
            .field("view", &self.view)
            .field("lost", &self.lost)
            .finish_non_exhaustive()
    }
}

impl RenderViewport {
    /// Wraps an installed renderer (`egui_glue::install`) and one of its views.
    pub fn new(rs: RenderState, view: ViewId) -> RenderViewport {
        RenderViewport {
            rs,
            view,
            sections: Vec::new(),
            background: None,
            lost: false,
            diagnostics: false,
            prefs: ViewPrefs::default(),
            prefs_path: None,
            actions: Vec::new(),
            exclusions: Vec::new(),
            nav_mode: None,
            xray: false,
        }
    }

    /// Remembers the view preferences in `path` (RND-17): loads them now (a missing or damaged
    /// file gives the defaults) and saves every change. `None` keeps them in memory only.
    #[must_use]
    pub fn with_prefs_path(mut self, path: Option<PathBuf>) -> RenderViewport {
        self.prefs = path.as_deref().map(ViewPrefs::load).unwrap_or_default();
        self.prefs_path = path;
        self
    }

    /// Whether the ground grid is drawn.
    pub fn ground_grid_shown(&self) -> bool {
        self.prefs.ground_grid
    }

    /// Shows or hides the ground grid and remembers the choice (the nav bar's "Grid" toggle
    /// does the same).
    pub fn show_ground_grid(&mut self, shown: bool) {
        if self.prefs.ground_grid == shown {
            return;
        }
        self.prefs.ground_grid = shown;
        if let Some(path) = &self.prefs_path
            && let Err(e) = self.prefs.save(path)
        {
            tracing::warn!("cannot save {}: {e}", path.display());
        }
    }

    /// The view drawn.
    pub fn view(&self) -> ViewId {
        self.view
    }

    /// Whether the diagnostics overlay is shown.
    pub fn diagnostics_shown(&self) -> bool {
        self.diagnostics
    }

    /// Shows or hides the diagnostics overlay (the "Stats" toggle does the same).
    pub fn show_diagnostics(&mut self, shown: bool) {
        self.diagnostics = shown;
    }

    /// The overlay (when on) and its toggle, in the viewport's top-left corner.
    fn diagnostics_ui(&mut self, ui: &mut egui::Ui, out: &egui_glue::ViewportResponse) {
        let toggle = egui::Rect::from_min_size(
            out.rect.min + egui::vec2(8.0, 8.0),
            egui::vec2(48.0, crate::theme::MIN_TARGET_PT),
        );
        self.exclusions.push(toggle);
        let mut toggle_ui = ui.new_child(egui::UiBuilder::new().max_rect(toggle));
        toggle_ui
            .toggle_value(&mut self.diagnostics, "Stats")
            .on_hover_text("Show render diagnostics");
        if self.diagnostics {
            let view = self.view;
            if let Some(d) = egui_glue::with_renderer(&self.rs, |r| r.diagnostics(view)).flatten() {
                egui_glue::paint_diagnostics(ui, out, &d);
            }
        }
    }

    /// Makes the scene's section planes equal `planes` (INS-09): existing keys are rewritten in
    /// place (no reallocation while a slider drags), extra ones removed, missing ones added.
    fn sync_sections(&mut self, planes: &[amg_render::SectionPlane]) {
        let keys = &mut self.sections;
        egui_glue::with_renderer(&self.rs, |r| {
            let scene = r.scene_mut();
            while keys.len() > planes.len() {
                if let Some(k) = keys.pop() {
                    scene.remove_section(k);
                }
            }
            for (i, p) in planes.iter().enumerate() {
                match keys.get(i).and_then(|k| scene.section_mut(*k)) {
                    Some(s) => {
                        if s != p {
                            *s = *p;
                        }
                    }
                    None => {
                        let k = scene.add_section(*p);
                        if i < keys.len() {
                            keys[i] = k;
                        } else {
                            keys.push(k);
                        }
                    }
                }
            }
        });
    }
}

impl ViewportBackend for RenderViewport {
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
        let bg = frame.tokens.background_linear();
        let set_bg = self.background != Some(bg);
        let view = self.view;
        let camera = *frame.camera;
        let ppp = ui.ctx().pixels_per_point();
        let grid = self.prefs.ground_grid;
        let xray = self.xray;
        let grid_color = egui::Rgba::from(frame.tokens.grid);
        // A short write lock on egui's renderer: the camera of this frame, the cube layout and
        // (on theme change) the background.
        let style = egui_glue::with_renderer(&self.rs, |r| {
            let v = r.view_mut(view)?;
            v.camera = camera;
            v.show_view_cube = true;
            v.view_cube = amg_render::nav::ViewCube::for_scale(ppp);
            if set_bg {
                v.style.background = Background::Solid(bg);
            }
            v.style.ground_grid = grid;
            v.style.xray = xray;
            v.style.ground_grid_color = [grid_color.r(), grid_color.g(), grid_color.b()];
            let style = v.style;
            // The tool's immediate-mode overlays (INS-08): replaced every frame.
            r.scene_mut().begin_overlays().clone_from(frame.overlays);
            Some(style)
        })
        .flatten();
        self.sync_sections(frame.sections);
        self.background = Some(bg);
        let out = Viewport { view: self.view }.show(ui, &self.rs);
        out.response
            .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Other, true, "Viewport"));
        if out.lost && !self.lost {
            // The shell's banner reads `device_lost` before this tab is drawn.
            ui.ctx().request_repaint();
        }
        self.lost = out.lost;
        if out.lost {
            // The placeholder stands alone: nothing of the view is left to label or navigate.
            self.exclusions.clear();
            self.actions.clear();
            return out.response;
        }
        let labels =
            egui_glue::with_renderer(&self.rs, |r| r.project_labels(view)).unwrap_or_default();
        egui_glue::paint_labels(ui, &out, &labels);
        self.exclusions.clear();
        let cube = egui_glue::view_cube_rect(&out);
        self.exclusions.push(cube);
        let cube = egui_glue::view_cube_with_hover(ui, &out, &camera);
        self.actions.extend(cube.action);
        // The 3D passes are recorded after the UI pass, so this frame shows the highlight
        // (RND-15); the layout set above starts each frame without one.
        egui_glue::with_renderer(&self.rs, |r| {
            if let Some(v) = r.view_mut(view) {
                v.view_cube.hover = cube.hover;
            }
        });
        if let Some(style) = style {
            let bar = egui::Rect::from_center_size(
                egui::pos2(out.rect.center().x, out.rect.bottom() - 18.0),
                egui::vec2(NAV_BAR_PT, 28.0),
            );
            let mut bar_ui = ui.new_child(egui::UiBuilder::new().max_rect(bar));
            let action = egui_glue::nav_bar_with_mode(&mut bar_ui, &style, &camera, self.nav_mode);
            // The bar can be wider than its nominal rectangle (long style names).
            self.exclusions.push(bar.union(bar_ui.min_rect()));
            match action {
                // The visual style belongs to the view, not the camera: applied here.
                Some(CameraAction::SetVisualStyle(vs)) => {
                    egui_glue::with_renderer(&self.rs, |r| {
                        if let Some(v) = r.view_mut(view) {
                            v.style.visual = vs;
                        }
                    });
                }
                // So does the ground grid, which the user's preferences remember.
                Some(CameraAction::SetGroundGrid(shown)) => {
                    self.show_ground_grid(shown);
                    ui.ctx().request_repaint();
                }
                Some(a) => self.actions.push(a),
                None => {}
            }
        }
        self.diagnostics_ui(ui, &out);
        out.response
    }

    fn device_lost(&self) -> bool {
        self.lost
    }

    fn set_nav_mode(&mut self, mode: Option<NavMode>) {
        self.nav_mode = mode;
    }

    fn set_xray(&mut self, on: bool) {
        self.xray = on;
    }

    fn take_camera_actions(&mut self) -> Vec<CameraAction> {
        std::mem::take(&mut self.actions)
    }

    fn input_exclusions(&self) -> Vec<egui::Rect> {
        self.exclusions.clone()
    }

    fn pick_service(&mut self) -> Option<Box<dyn PickService>> {
        Some(Box::new(GpuPickService::egui(self.rs.clone(), self.view)))
    }
}
