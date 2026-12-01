//! Wall Thickness (MESH-11): the per-vertex wall thickness of a mesh body as an RND-08
//! scalar-field overlay with a legend.
//!
//! - [`ThicknessLayer`] (a document layer) owns the computation: a cancellable "Wall
//!   thickness" job (progress in the jobs panel) builds the MESH-03 index, runs
//!   [`amg_mesh::wall_thickness_field`] on the renderer's GPU when there is one (CPU otherwise)
//!   and uploads the values with the scene's uploader, all off the UI thread. The overlay goes
//!   to the scene through [`LayerOut::body_fields`] while the panel is shown.
//! - [`ThicknessPanel`] picks the body (selection, else the first mesh body), edits the
//!   settings and shows the result and the legend. Changing the minimum or the range only
//!   rebinds the overlay; the ray settings recompute.
//!
//! Colours: values at or above the minimum run through Viridis up to the range maximum
//! (default: the thickest finite value); thinner walls are [`THIN_COLOR`]; vertices without an
//! opposite wall within the ray length are NaN (RND-08's grey).

use std::sync::Arc;
use std::time::Instant;

use amg_core::Dimension;
use amg_doc::BodyId;
use amg_jobs::{JobCtx, JobHandle, SpawnOptions};
use amg_mesh::{
    BvhOpts, ComputeBackend, IndexedMesh, MeshError, MeshSpatial, ThicknessField, ThicknessOpts,
};
use amg_render::{ColorMap, FieldBinding, Legend, OutOfRange, RenderError};

use super::analysis::{body_label, mesh_of, target_body};
use crate::app::AppCx;
use crate::command::CmdId;
use crate::layer::{DocLayer, LayerOut};
use crate::module::PanelId;
use crate::panel::Panel;
use crate::scene::{BodyField, BodyFields, FieldUpload, MeshUploader};
use crate::widgets::NumberField;

/// Opens the Wall Thickness panel.
pub const THICKNESS_CMD: CmdId = CmdId("mesh.wall_thickness");
/// The panel id.
pub const THICKNESS_PANEL: PanelId = PanelId("mesh.wall_thickness");
/// The document layer id.
pub const THICKNESS_LAYER: &str = "mesh.wall_thickness";
/// Linear RGBA of walls thinner than the minimum.
pub const THIN_COLOR: [f32; 4] = [0.9, 0.05, 0.05, 1.0];
/// Default minimum wall, mm (a common FDM / SLS floor).
pub const DEFAULT_MIN_THICKNESS: f64 = 1.0;
/// Layer updates without a panel frame after which the overlay is hidden (the panel was
/// closed or its tab is not shown).
const PANEL_GRACE: u32 = 3;

/// What the panel edits.
#[derive(Clone, Debug, PartialEq)]
pub struct ThicknessSettings {
    /// Walls thinner than this are [`THIN_COLOR`], mm.
    pub min_thickness: f64,
    /// Top of the colour range, mm; `None`: the thickest finite value.
    pub range_max: Option<f64>,
    /// Ray settings (recompute when changed).
    pub opts: ThicknessOpts,
    /// Draw the overlay on the model.
    pub show: bool,
}

impl Default for ThicknessSettings {
    fn default() -> Self {
        ThicknessSettings {
            min_thickness: DEFAULT_MIN_THICKNESS,
            range_max: None,
            opts: ThicknessOpts::default(),
            show: true,
        }
    }
}

/// A finished computation.
#[derive(Debug)]
pub struct ThicknessResult {
    /// The body.
    pub body: BodyId,
    /// The mesh it was computed on.
    pub mesh: Arc<IndexedMesh>,
    /// The options it was computed with.
    pub opts: ThicknessOpts,
    /// Thickness per vertex and the backend used.
    pub field: ThicknessField,
    /// The values as uploaded (`NaN` where no wall was found).
    pub values: Arc<[f32]>,
    /// Wall time of the thickness pass (without the index build and the upload), seconds.
    pub seconds: f64,
}

impl ThicknessResult {
    /// The colour binding for `s`: `[min_thickness, range max]` through Viridis, thinner walls
    /// in [`THIN_COLOR`].
    pub fn binding(&self, s: &ThicknessSettings) -> FieldBinding {
        let lo = s.min_thickness.max(0.0);
        let mut hi = s.range_max.or_else(|| self.field.max()).unwrap_or(lo + 1.0);
        if hi.partial_cmp(&lo) != Some(std::cmp::Ordering::Greater) {
            hi = lo + lo.max(1.0);
        }
        FieldBinding {
            map: ColorMap::Viridis,
            below: OutOfRange::Color(THIN_COLOR),
            above: OutOfRange::Clamp,
            ..FieldBinding::new(None, (lo as f32, hi as f32))
        }
    }

    /// Vertices thinner than the minimum.
    pub fn thin_vertices(&self, s: &ThicknessSettings) -> usize {
        self.field.count_below(s.min_thickness)
    }
}

/// Values per vertex as uploaded: `NaN` where no wall was found.
fn display_values(f: &ThicknessField) -> Arc<[f32]> {
    f.values
        .iter()
        .map(|&v| if v.is_finite() { v as f32 } else { f32::NAN })
        .collect()
}

fn render_err(e: RenderError) -> MeshError {
    match e {
        RenderError::Cancelled(_) => MeshError::Cancelled,
        other => MeshError::Gpu(other.to_string()),
    }
}

/// The job: index, thickness, upload.
fn compute(
    body: BodyId,
    mesh: Arc<IndexedMesh>,
    opts: ThicknessOpts,
    uploader: &dyn MeshUploader,
    ctx: &JobCtx,
) -> Result<(Arc<ThicknessResult>, Arc<FieldUpload>), MeshError> {
    ctx.progress_msg(0.0, "Building the spatial index");
    let s = MeshSpatial::build(Arc::clone(&mesh), &BvhOpts::default(), &ctx.sub(0.0, 0.15))?;
    let gpu = uploader.gpu();
    let t0 = Instant::now();
    let field = amg_mesh::wall_thickness_field(&s, &opts, gpu.as_deref(), &ctx.sub(0.15, 0.95))?;
    let seconds = t0.elapsed().as_secs_f64();
    let values = display_values(&field);
    ctx.progress_msg(0.95, "Uploading the field");
    let up = uploader.upload_field(&values, ctx).map_err(render_err)?;
    Ok((
        Arc::new(ThicknessResult {
            body,
            mesh,
            opts,
            field,
            values,
            seconds,
        }),
        Arc::new(FieldUpload::new(up)),
    ))
}

/// Body, mesh identity and options of a computation.
type JobKey = (BodyId, usize, ThicknessOpts);

type ComputeJob = JobHandle<(Arc<ThicknessResult>, Arc<FieldUpload>), MeshError>;
type UploadJob = JobHandle<Arc<FieldUpload>, MeshError>;

/// The document layer: runs the jobs and hands the overlay to the scene.
pub struct ThicknessLayer {
    settings: ThicknessSettings,
    /// The body the panel shows, and its mesh.
    target: Option<(BodyId, Arc<IndexedMesh>)>,
    panel_age: u32,
    job: Option<ComputeJob>,
    /// The body, mesh and options of the running job.
    job_for: Option<JobKey>,
    /// What the user cancelled: not restarted until the body, mesh or options change.
    cancelled_for: Option<JobKey>,
    upload_job: Option<UploadJob>,
    result: Option<Arc<ThicknessResult>>,
    upload: Option<Arc<FieldUpload>>,
    error: Option<String>,
    shown: Option<Arc<BodyFields>>,
    computes: u64,
}

impl Default for ThicknessLayer {
    fn default() -> Self {
        ThicknessLayer {
            settings: ThicknessSettings::default(),
            target: None,
            panel_age: u32::MAX,
            job: None,
            job_for: None,
            cancelled_for: None,
            upload_job: None,
            result: None,
            upload: None,
            error: None,
            shown: None,
            computes: 0,
        }
    }
}

impl std::fmt::Debug for ThicknessLayer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ThicknessLayer")
            .field("target", &self.target.as_ref().map(|t| t.0))
            .field("busy", &self.busy())
            .field("done", &self.result.is_some())
            .finish_non_exhaustive()
    }
}

/// Creates the layer (`DocLayerDef::create`).
pub(crate) fn create_layer() -> Box<dyn DocLayer> {
    Box::new(ThicknessLayer::default())
}

impl ThicknessLayer {
    /// The settings.
    pub fn settings(&self) -> &ThicknessSettings {
        &self.settings
    }

    /// Mutable settings (the next update recomputes or rebinds as needed).
    pub fn settings_mut(&mut self) -> &mut ThicknessSettings {
        &mut self.settings
    }

    /// The last finished result (possibly for an older mesh while a new one computes).
    pub fn result(&self) -> Option<&Arc<ThicknessResult>> {
        self.result.as_ref()
    }

    /// A computation or an upload is running.
    pub fn busy(&self) -> bool {
        self.job.is_some() || self.upload_job.is_some()
    }

    /// Progress of the running computation.
    pub fn progress(&self) -> Option<f32> {
        self.job.as_ref().map(|j| j.progress().fraction)
    }

    /// The last error, if the last computation failed.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Computations started so far (tests).
    pub fn computes(&self) -> u64 {
        self.computes
    }

    /// The body the panel shows.
    pub fn target(&self) -> Option<BodyId> {
        self.target.as_ref().map(|t| t.0)
    }

    /// The overlay handed to the scene this frame, if any.
    pub fn shown(&self) -> Option<&Arc<BodyFields>> {
        self.shown.as_ref()
    }

    /// The binding and legend of the current result.
    pub fn legend(&self) -> Option<(FieldBinding, Legend)> {
        let r = self.result.as_ref()?;
        let b = r.binding(&self.settings);
        let l = amg_render::legend(&b, 6);
        Some((b, l))
    }

    /// Stops the running computation; it is not restarted until the body, its mesh or the ray
    /// settings change.
    pub fn cancel(&mut self) {
        if let Some(j) = self.job.take() {
            j.cancel();
        }
        self.cancelled_for = self.job_for.take();
    }

    /// Called by the panel every frame it is shown.
    fn panel_frame(&mut self, target: Option<(BodyId, Arc<IndexedMesh>)>) {
        self.panel_age = 0;
        self.target = target;
    }

    fn current(&self) -> bool {
        match (&self.result, &self.target) {
            (Some(r), Some((b, m))) => {
                r.body == *b && Arc::ptr_eq(&r.mesh, m) && r.opts == self.settings.opts
            }
            _ => false,
        }
    }

    fn sync(&mut self, cx: &mut AppCx<'_>, uploader: &Arc<dyn MeshUploader>) {
        let panel = self.panel_age <= PANEL_GRACE;
        self.panel_age = self.panel_age.saturating_add(1);
        // Collect finished jobs.
        if let Some(j) = &mut self.job
            && let Some(r) = j.try_take()
        {
            self.job = None;
            self.job_for = None;
            match r {
                Ok((res, up)) => {
                    self.result = Some(res);
                    self.upload = Some(up);
                    self.error = None;
                }
                Err(amg_jobs::JobError::Cancelled) => {}
                Err(e) => self.error = Some(e.to_string()),
            }
        }
        if let Some(j) = &mut self.upload_job
            && let Some(r) = j.try_take()
        {
            self.upload_job = None;
            if let Ok(up) = r {
                self.upload = Some(up);
            }
        }
        // (Re)compute when the panel shows a body whose result is missing or stale.
        if panel
            && !self.current()
            && let Some((body, mesh)) = self.target.clone()
        {
            let key = (
                body,
                Arc::as_ptr(&mesh) as usize,
                self.settings.opts.clone(),
            );
            if self.job_for.as_ref() != Some(&key) && self.cancelled_for.as_ref() != Some(&key) {
                if let Some(j) = self.job.take() {
                    j.cancel();
                }
                let opts = self.settings.opts.clone();
                let up = Arc::clone(uploader);
                self.job = Some(cx.jobs().spawn_fn(
                    "Wall thickness",
                    SpawnOptions::default(),
                    move |ctx: &JobCtx| compute(body, mesh, opts, up.as_ref(), ctx),
                ));
                self.job_for = Some(key);
                self.computes += 1;
            }
        }
        if self.busy() {
            cx.request_repaint_after(std::time::Duration::from_millis(50));
        }
        // The overlay: shown with the panel, for the current result.
        let want = panel && self.settings.show && self.result.is_some();
        if !want {
            // The scene drops the field with the overlay; it is uploaded again when shown.
            if self.shown.take().is_some() {
                self.upload = None;
            }
            return;
        }
        let Some(r) = self.result.clone() else {
            return;
        };
        let Some(up) = self.upload.clone() else {
            if self.upload_job.is_none() {
                let values = Arc::clone(&r.values);
                let uploader = Arc::clone(uploader);
                self.upload_job = Some(cx.jobs().spawn_fn(
                    "Wall thickness upload",
                    SpawnOptions::default(),
                    move |ctx: &JobCtx| {
                        let f = uploader.upload_field(&values, ctx).map_err(render_err)?;
                        Ok::<_, MeshError>(Arc::new(FieldUpload::new(f)))
                    },
                ));
            }
            return;
        };
        let field = BodyField {
            upload: up,
            binding: r.binding(&self.settings),
        };
        let same = self
            .shown
            .as_ref()
            .and_then(|s| s.get(&r.body))
            .is_some_and(|f| *f == field);
        if !same {
            self.shown = Some(Arc::new(BodyFields::from([(r.body, field)])));
        }
    }
}

impl DocLayer for ThicknessLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        let uploader = out.scene.uploader();
        self.sync(cx, &uploader);
        if let Some(f) = &self.shown {
            *out.body_fields = Some(Arc::clone(f));
        }
    }
}

/// The Wall Thickness panel.
#[derive(Debug, Default)]
pub struct ThicknessPanel {
    body: Option<BodyId>,
}

/// Creates the panel (`PanelDef::create`).
pub(crate) fn create_panel() -> Box<dyn Panel> {
    Box::new(ThicknessPanel::default())
}

fn fmt_mm(v: f64) -> String {
    format!("{v:.3} mm")
}

impl Panel for ThicknessPanel {
    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let target = {
            let env = cx.env();
            let body = target_body(&env, self.body);
            body.and_then(|b| mesh_of(env.evaluated, b).map(|m| (b, m)))
        };
        self.body = target.as_ref().map(|t| t.0);
        let Some(layer) = cx.doc_layer::<ThicknessLayer>() else {
            ui.label("Wall thickness is not available for this document.");
            return;
        };
        layer.panel_frame(target);
        let Some(body) = self.body else {
            ui.label("No mesh body in the design.");
            return;
        };
        ui.heading(format!("Body {}", body_label(body)));
        if layer.job.is_some() {
            let p = layer.progress().unwrap_or(0.0);
            ui.horizontal(|ui| {
                crate::busy::spinner(ui);
                ui.label(format!("Computing… {:.0} %", p * 100.0));
            });
            if ui.button("Cancel wall thickness").clicked() {
                layer.cancel();
            }
        }
        let s = &mut layer.settings;
        egui::Grid::new("mesh_thickness_settings")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Minimum thickness");
                NumberField::new(&mut s.min_thickness)
                    .dimension(Dimension::LENGTH)
                    .range(0.0..=1000.0)
                    .suffix(" mm")
                    .show(ui);
                ui.end_row();
                ui.label("Range maximum");
                ui.horizontal(|ui| {
                    let mut auto = s.range_max.is_none();
                    if ui.checkbox(&mut auto, "Auto").changed() {
                        s.range_max = if auto {
                            None
                        } else {
                            Some(s.min_thickness * 4.0)
                        };
                    }
                    if let Some(v) = &mut s.range_max {
                        NumberField::new(v)
                            .dimension(Dimension::LENGTH)
                            .range(0.0..=10_000.0)
                            .suffix(" mm")
                            .show(ui);
                    }
                });
                ui.end_row();
                ui.label("Rays per vertex");
                NumberField::new(&mut s.opts.rays_per_vertex)
                    .range(1..=64)
                    .show(ui);
                ui.end_row();
                ui.label("Cone half-angle");
                let mut deg = s.opts.cone_half_angle.to_degrees();
                if NumberField::new(&mut deg)
                    .dimension(Dimension::ANGLE)
                    .range(0.0..=80.0)
                    .suffix("°")
                    .show(ui)
                    .changed()
                {
                    s.opts.cone_half_angle = deg.to_radians();
                }
                ui.end_row();
                ui.label("Compute on");
                egui::ComboBox::from_id_salt("mesh_thickness_backend")
                    .selected_text(backend_label(s.opts.backend))
                    .show_ui(ui, |ui| {
                        for b in [
                            ComputeBackend::Auto,
                            ComputeBackend::Gpu,
                            ComputeBackend::Cpu,
                        ] {
                            ui.selectable_value(&mut s.opts.backend, b, backend_label(b));
                        }
                    });
                ui.end_row();
            });
        ui.checkbox(&mut s.show, "Show on model");
        if let Some(e) = layer.error() {
            ui.colored_label(ui.visuals().error_fg_color, e.to_owned());
        }
        let Some(r) = layer.result().cloned() else {
            return;
        };
        if r.body != body {
            return;
        }
        let settings = layer.settings.clone();
        let thin = r.thin_vertices(&settings);
        let n = r.values.len().max(1);
        ui.separator();
        ui.label(format!(
            "Thinnest: {}",
            r.field.min().map_or_else(|| "–".to_owned(), fmt_mm)
        ));
        ui.label(format!(
            "Thickest: {}",
            r.field.max().map_or_else(|| "–".to_owned(), fmt_mm)
        ));
        let text = format!(
            "Below minimum: {thin} vertices ({:.1} %)",
            100.0 * thin as f64 / n as f64
        );
        if thin > 0 {
            ui.colored_label(ui.visuals().warn_fg_color, text);
        } else {
            ui.label(text);
        }
        ui.weak(format!(
            "Computed on the {} in {:.2} s",
            match r.field.backend {
                ComputeBackend::Gpu => "GPU",
                _ => "CPU",
            },
            r.seconds
        ));
        if let Some((_, legend)) = layer.legend() {
            legend_ui(ui, &legend, settings.min_thickness);
        }
    }
}

fn backend_label(b: ComputeBackend) -> &'static str {
    match b {
        ComputeBackend::Auto => "GPU if available",
        ComputeBackend::Gpu => "GPU",
        ComputeBackend::Cpu => "CPU",
    }
}

fn color32(rgb: [f32; 3]) -> egui::Color32 {
    egui::Color32::from(egui::Rgba::from_rgb(rgb[0], rgb[1], rgb[2]))
}

/// The colour bar with its ticks, then swatches for thin walls and for no wall found.
pub(crate) fn legend_ui(ui: &mut egui::Ui, legend: &Legend, min_thickness: f64) {
    ui.separator();
    ui.label("Legend");
    let (rect, _) = ui.allocate_exact_size(egui::vec2(200.0, 14.0), egui::Sense::hover());
    let steps = 64;
    let w = rect.width() / steps as f32;
    for i in 0..steps {
        let t = (i as f32 + 0.5) / steps as f32;
        let c = color32(amg_render::colormap_rgb(legend.map, t));
        let r = egui::Rect::from_min_size(
            egui::pos2(rect.left() + i as f32 * w, rect.top()),
            egui::vec2(w + 0.5, rect.height()),
        );
        ui.painter().rect_filled(r, 0.0, c);
    }
    let span = legend.max - legend.min;
    for &v in &legend.ticks {
        let x = if span > 0.0 {
            rect.left() + rect.width() * (v - legend.min) / span
        } else {
            rect.left()
        };
        ui.painter().line_segment(
            [
                egui::pos2(x, rect.bottom()),
                egui::pos2(x, rect.bottom() + 4.0),
            ],
            (1.0, ui.visuals().text_color()),
        );
    }
    let ticks: Vec<String> = legend.ticks.iter().map(|v| format!("{v:.3}")).collect();
    ui.label(format!("{} mm", ticks.join("  ")));
    let swatch = |ui: &mut egui::Ui, c: egui::Color32, text: String| {
        ui.horizontal(|ui| {
            let (r, _) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::hover());
            ui.painter().rect_filled(r, 2.0, c);
            ui.label(text);
        });
    };
    swatch(
        ui,
        color32([THIN_COLOR[0], THIN_COLOR[1], THIN_COLOR[2]]),
        format!("Thinner than {min_thickness:.2} mm"),
    );
    swatch(
        ui,
        color32(amg_render::NAN_COLOR),
        "No opposite wall found".to_owned(),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    fn result(values: Vec<f64>) -> ThicknessResult {
        let field = ThicknessField {
            values,
            backend: ComputeBackend::Cpu,
        };
        ThicknessResult {
            body: BodyId {
                origin: amg_doc::FeatureId(1),
                slot: 0,
            },
            mesh: Arc::new(IndexedMesh::default()),
            opts: ThicknessOpts::default(),
            values: display_values(&field),
            field,
            seconds: 0.0,
        }
    }

    #[test]
    fn the_binding_runs_from_the_minimum_to_the_thickest_wall() {
        let r = result(vec![0.5, 2.0, 3.0, f64::INFINITY]);
        let s = ThicknessSettings::default();
        let b = r.binding(&s);
        assert_eq!(b.range, (1.0, 3.0));
        assert_eq!(b.below, OutOfRange::Color(THIN_COLOR));
        assert_eq!(r.thin_vertices(&s), 1);
        assert!(r.values[3].is_nan());
        let s = ThicknessSettings {
            range_max: Some(5.0),
            ..ThicknessSettings::default()
        };
        assert_eq!(r.binding(&s).range, (1.0, 5.0));
    }

    #[test]
    fn a_degenerate_range_still_has_width() {
        let r = result(vec![0.2, 0.3]);
        let b = r.binding(&ThicknessSettings::default());
        assert!(b.range.1 > b.range.0);
        let r = result(vec![f64::INFINITY]);
        let b = r.binding(&ThicknessSettings::default());
        assert!(b.range.1 > b.range.0);
    }
}
