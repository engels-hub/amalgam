//! The Canvas dialogs (S12 §11, IO-10), like Fusion's Insert ▸ Canvas and Calibrate.
//!
//! **[`CanvasTool`]** (Insert ▸ Canvas…, or Edit Canvas from the browser):
//! - *Image*: a new canvas opens the file dialog at once (PNG, JPEG); a job reads the file,
//!   decodes it, makes the display copy and uploads it ([`super::canvas::prepare_picture`]), so
//!   even a 20 MP photo never stalls a frame. "Select image…" replaces the picture.
//! - *Plane*: the XY / XZ / YZ origin planes, or *Pick plane* and a click on an origin or
//!   construction plane or a planar face (a preselected plane is used at once). Origin and
//!   construction planes are followed when they move.
//! - *Position*: X / Y of the picture's middle on the plane, rotation, width (the height
//!   follows the picture's aspect), flip horizontally / vertically.
//! - *Opacity* (Fusion's default 50 %) and *Display through*.
//! - The draft is shown live through [`CanvasLayer::set_preview`]. **OK** adds the record
//!   (`Command::AddExt`, the picture stored with it) or replaces the edited one: one undo step.
//!   Cancel / Esc changes nothing.
//!
//! **[`CalibrateTool`]** (Calibrate from the browser row, or the command): click a canvas (unless
//! it was named), then two points on its picture, then type their real distance. OK scales the
//! canvas about the first point (`Canvas::calibrate`): one undo step.
//!
//! Tests read the dialogs through [`AmalgamApp::active_tool_as`](crate::AmalgamApp) and the
//! accessors here.

use std::borrow::Cow;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::Receiver;

use amg_core::{Dimension, Plane, Point3};
use amg_doc::{BlobRef, Design, EntityRef, Evaluated, ExtKey, OriginItem, TopoKind};
use amg_features::inspect::InspectError;
use amg_features::inspect::doc::base::{is_construction, resolve_base};
use amg_features::io::canvas::{Canvas, CanvasImage, blob_ref, mm_per_px_for, next_name};
use amg_jobs::{JobCtx, JobError, JobHandle, SpawnOptions};
use amg_render::{DepthMode, LabelStyle, LineStyle, PointStyle};

use super::canvas::{
    CALIBRATE_CMD, CANVAS_CMD, CanvasLayer, PictureError, Prepared, Preview, plane_of,
    prepare_picture,
};
use crate::app::CommitBatch;
use crate::command::{CmdId, Enablement};
use crate::file::{FileDialogKind, FileDialogRequest, FileFilter};
use crate::input::ViewportEvent;
use crate::pick::{PickHitUi, PickMode, PickTarget, PickTicket};
use crate::select::{EntityFilter, SelItem};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{ChoiceField, DialogAction, DialogFrame, ExprInput, NumberField, toggle};

/// Label of the job that reads a picture file.
pub const READ_JOB: &str = "Read canvas picture";

/// Which plane the dialog uses.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PlaneChoice {
    /// An origin plane.
    Origin(OriginItem),
    /// The picked construction plane or face.
    Picked,
}

const PLANES: [(PlaneChoice, &str); 4] = [
    (PlaneChoice::Origin(OriginItem::XYPlane), "XY"),
    (PlaneChoice::Origin(OriginItem::XZPlane), "XZ"),
    (PlaneChoice::Origin(OriginItem::YZPlane), "YZ"),
    (PlaneChoice::Picked, "Picked"),
];

/// The world plane of an origin plane.
fn origin_plane(o: OriginItem) -> Plane {
    match o {
        OriginItem::YZPlane => Plane::YZ,
        OriginItem::XZPlane => Plane::XZ,
        _ => Plane::XY,
    }
}

/// A picture file read, hashed, decoded and uploaded.
#[derive(Clone, Debug)]
pub struct LoadedPicture {
    /// The file's bytes (the blob payload).
    pub bytes: Arc<[u8]>,
    /// Its container path.
    pub blob: BlobRef,
    /// File name (display).
    pub file_name: String,
    /// Decoded and uploaded.
    pub prepared: Prepared,
}

/// Reads `path` and prepares its picture. Job threads.
fn read_picture(
    path: &std::path::Path,
    uploader: &dyn crate::scene::MeshUploader,
    ctx: &JobCtx,
) -> Result<LoadedPicture, PictureError> {
    ctx.checkpoint()?;
    let bytes: Arc<[u8]> = std::fs::read(path)
        .map_err(|source| PictureError::Read {
            path: path.to_owned(),
            source,
        })?
        .into();
    let prepared = prepare_picture(&bytes, uploader, ctx)?;
    let blob = blob_ref(&bytes, prepared.format.into());
    Ok(LoadedPicture {
        file_name: path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default(),
        bytes,
        blob,
        prepared,
    })
}

/// The base of the planar solid face `entity`.
fn face_plane(
    eval: &Evaluated,
    design: &Design,
    entity: EntityRef,
    ctx: &JobCtx,
) -> Result<(EntityRef, Plane), InspectError> {
    ctx.checkpoint()?;
    let base =
        resolve_base(eval, design, &entity).map_err(|e| InspectError::Resolve(e.to_string()))?;
    Ok((entity, base.plane))
}

/// The reference and world plane of a picked origin or construction plane.
fn plane_target(env: &crate::app::CmdEnv<'_>, t: PickTarget) -> Option<(EntityRef, Plane)> {
    let entity = match t {
        PickTarget::Origin(o) if o.is_plane() => EntityRef::Origin(o),
        PickTarget::Construction(c) => crate::construct::world_ref(env.design, c),
        _ => return None,
    };
    let plane = crate::construct::base_plane(env.design, env.evaluated, &entity)?;
    Some((entity, plane))
}

// ---- insert / edit --------------------------------------------------------------------------

/// The Canvas dialog (see the module docs).
pub struct CanvasTool {
    editing: Option<ExtKey>,
    draft: Option<Canvas>,
    plane: PlaneChoice,
    /// The picked plane and its reference (`None`: a free plane of an edited canvas).
    picked: Option<(Option<EntityRef>, Plane)>,
    picking: bool,
    want_file: bool,
    click: Option<PickTicket>,
    face_job: Option<JobHandle<(EntityRef, Plane), InspectError>>,
    file: Option<Receiver<Option<PathBuf>>>,
    reading: Option<JobHandle<LoadedPicture, PictureError>>,
    /// The picture of the draft, while the dialog runs (its payload is in the document's blob
    /// store from the moment it was read).
    loaded: Option<LoadedPicture>,
    error: Option<String>,
    started: bool,
}

impl std::fmt::Debug for CanvasTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CanvasTool")
            .field("editing", &self.editing)
            .field("draft", &self.draft)
            .finish_non_exhaustive()
    }
}

impl CanvasTool {
    /// A new canvas on the XY plane, or on the preselected origin / construction plane.
    pub fn new(init: &ToolInit<'_>) -> CanvasTool {
        let picked = init
            .preselection
            .iter()
            .find_map(|i| plane_target(&init.env, i.target))
            .map(|(e, p)| (Some(e), p));
        CanvasTool {
            editing: None,
            draft: None,
            plane: if picked.is_some() {
                PlaneChoice::Picked
            } else {
                PlaneChoice::Origin(OriginItem::XYPlane)
            },
            picked,
            picking: false,
            want_file: false,
            click: None,
            face_job: None,
            file: None,
            reading: None,
            loaded: None,
            error: None,
            started: false,
        }
    }

    /// The draft (`None` until a picture is read).
    pub fn draft(&self) -> Option<&Canvas> {
        self.draft.as_ref()
    }

    /// The draft, for tests and scripts that set values the way the dialog does.
    pub fn draft_mut(&mut self) -> Option<&mut Canvas> {
        self.draft.as_mut()
    }

    /// The record being edited (`None`: a new canvas).
    pub fn editing(&self) -> Option<&ExtKey> {
        self.editing.as_ref()
    }

    /// Whether a picture file is being read.
    pub fn is_reading(&self) -> bool {
        self.reading.is_some()
    }

    /// Whether the file dialog is open.
    pub fn is_choosing_file(&self) -> bool {
        self.file.is_some()
    }

    /// The last error.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Reads `path` as the picture (what the file dialog's answer does).
    pub fn read_file(&mut self, path: PathBuf, cx: &mut ToolCx<'_>) {
        if let Some(j) = self.reading.take() {
            j.cancel();
        }
        let uploader = cx.scene().uploader();
        self.reading = Some(cx.app().jobs().spawn_fn(
            READ_JOB,
            SpawnOptions::default(),
            move |ctx: &JobCtx| read_picture(&path, uploader.as_ref(), ctx),
        ));
        self.error = None;
    }

    fn ask_file(&mut self, cx: &mut ToolCx<'_>) {
        self.file = Some(cx.app().pick_file(FileDialogRequest {
            kind: FileDialogKind::Open,
            title: "Insert Canvas".to_owned(),
            filters: vec![FileFilter {
                name: "Images (PNG, JPEG)".to_owned(),
                extensions: ["png", "jpg", "jpeg"].map(str::to_owned).to_vec(),
            }],
            directory: None,
            file_name: None,
        }));
    }

    /// The current plane and its reference.
    fn plane_now(&self) -> Option<(Option<EntityRef>, Plane)> {
        match self.plane {
            PlaneChoice::Origin(o) => Some((Some(EntityRef::Origin(o)), origin_plane(o))),
            PlaneChoice::Picked => self.picked.clone(),
        }
    }

    fn sync_plane(&mut self) {
        let Some((reference, plane)) = self.plane_now() else {
            return;
        };
        if let Some(d) = &mut self.draft {
            d.plane = plane;
            d.reference = reference;
        }
    }

    fn on_loaded(&mut self, pic: LoadedPicture, cx: &mut ToolCx<'_>) {
        cx.app().add_blob(pic.blob.clone(), Arc::clone(&pic.bytes));
        if let Some(l) = cx.app().doc_layer::<CanvasLayer>() {
            l.provide_picture(pic.blob.clone(), Arc::clone(&pic.prepared.upload));
        }
        let image = CanvasImage {
            blob: pic.blob.clone(),
            format: pic.prepared.format.into(),
            width: pic.prepared.width,
            height: pic.prepared.height,
            file_name: pic.file_name.clone(),
        };
        let mm = mm_per_px_for(pic.prepared.dpi);
        match &mut self.draft {
            // A new picture keeps the placement; its size comes from its own resolution.
            Some(d) => {
                d.image = image;
                d.mm_per_px = mm;
                d.calibration = None;
            }
            None => {
                let (reference, plane) = self
                    .plane_now()
                    .unwrap_or((Some(EntityRef::Origin(OriginItem::XYPlane)), Plane::XY));
                let name = next_name(cx.env().design, &pic.file_name);
                self.draft = Some(Canvas::new(name, plane, reference, image, mm));
            }
        }
        self.loaded = Some(pic);
    }

    fn poll(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(rx) = &self.file {
            match rx.try_recv() {
                Ok(Some(path)) => {
                    self.file = None;
                    self.read_file(path, cx);
                }
                Ok(None) | Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.file = None;
                    // Cancelled before any picture: nothing to insert.
                    if self.draft.is_none() {
                        cx.request_finish(FinishReason::Cancel);
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
        if let Some(j) = &mut self.reading
            && let Some(r) = j.try_take()
        {
            self.reading = None;
            match r {
                Ok(pic) => self.on_loaded(pic, cx),
                Err(JobError::Cancelled | JobError::Failed(PictureError::Cancelled)) => {}
                Err(JobError::Failed(e)) => {
                    self.error = Some(amg_core::Diagnostic::user_message(&e));
                    cx.app().notify_error(&e);
                }
                Err(e) => self.error = Some(e.to_string()),
            }
        }
        if let Some(j) = &mut self.face_job
            && let Some(r) = j.try_take()
        {
            self.face_job = None;
            match r {
                Ok((e, p)) => {
                    self.picked = Some((Some(e), p));
                    self.plane = PlaneChoice::Picked;
                    self.error = None;
                }
                Err(JobError::Cancelled) => {}
                Err(e) => self.error = Some(e.to_string()),
            }
        }
    }

    fn on_hits(&mut self, hits: &[PickHitUi], cx: &mut ToolCx<'_>) {
        for t in hits.iter().map(|h| h.target) {
            if let Some((e, p)) = plane_target(&cx.env(), t) {
                self.picked = Some((Some(e), p));
                self.plane = PlaneChoice::Picked;
                self.picking = false;
                self.error = None;
                return;
            }
            if let PickTarget::Body {
                instance,
                sub: Some((TopoKind::Face, _)),
                ..
            } = t
            {
                let path = cx
                    .scene()
                    .occurrence_path(instance)
                    .cloned()
                    .unwrap_or_default();
                let (eval, design) = {
                    let env = cx.env();
                    (Arc::clone(env.evaluated), env.design.clone())
                };
                let Some(item) = SelItem::resolve(t, &eval) else {
                    self.error = Some("this face has no persistent reference".to_owned());
                    return;
                };
                let entity = if path.is_empty() {
                    item.entity
                } else {
                    EntityRef::InContext {
                        path: path.to_vec(),
                        target: Box::new(item.entity),
                    }
                };
                if let Some(j) = self.face_job.take() {
                    j.cancel();
                }
                self.face_job = Some(cx.app().jobs().spawn_fn(
                    "Canvas plane",
                    SpawnOptions::default(),
                    move |ctx: &JobCtx| face_plane(&eval, &design, entity, ctx),
                ));
                self.picking = false;
                return;
            }
        }
    }

    fn push_preview(&self, cx: &mut ToolCx<'_>) {
        let p = self.draft.clone().map(|canvas| Preview {
            key: self.editing.clone(),
            canvas,
        });
        if let Some(l) = cx.app().doc_layer::<CanvasLayer>() {
            l.set_preview(p);
        }
    }

    fn body_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Image");
            match &self.draft {
                Some(d) => {
                    ui.strong(&d.image.file_name);
                    ui.weak(format!("{} × {} px", d.image.width, d.image.height));
                }
                None => {
                    ui.weak("none");
                }
            }
        });
        let select = ui.button("Select image…");
        if select.clicked() {
            self.want_file = true;
            self.error = None;
        }
        if self.reading.is_some() {
            ui.horizontal(|ui| {
                crate::busy::spinner(ui);
                ui.weak("Reading the picture…");
            });
        }
        ui.horizontal(|ui| {
            let can_pick = self.picked.is_some();
            let before = self.plane;
            ChoiceField::new("Plane", &mut self.plane, &PLANES)
                .buttons()
                .show(ui);
            if self.plane == PlaneChoice::Picked && !can_pick {
                self.plane = before;
                self.picking = true;
            }
        });
        ui.horizontal(|ui| {
            if ui
                .add(egui::Button::new("Pick plane").selected(self.picking))
                .on_hover_text("Click an origin or construction plane, or a planar face")
                .clicked()
            {
                self.picking = !self.picking;
            }
            if self.picking {
                ui.weak("Click a plane or planar face in the viewport…");
            } else if self.face_job.is_some() {
                crate::busy::spinner(ui);
            }
        });
        self.sync_plane();
        let Some(d) = &mut self.draft else {
            if let Some(e) = &self.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
            return;
        };
        ui.horizontal(|ui| {
            let l = ui.label("Name");
            ui.add(crate::theme::singleline(&mut d.name))
                .labelled_by(l.id);
        });
        for (i, label) in ["X", "Y"].into_iter().enumerate() {
            ui.horizontal(|ui| {
                let l = ui.label(label);
                NumberField::new(&mut d.center[i])
                    .dimension(Dimension::LENGTH)
                    .suffix(" mm")
                    .show(ui)
                    .labelled_by(l.id);
            });
        }
        ui.horizontal(|ui| {
            let l = ui.label("Angle");
            let mut deg = d.angle.to_degrees();
            if NumberField::new(&mut deg)
                .dimension(Dimension::ANGLE)
                .range(-360.0..=360.0)
                .suffix("°")
                .show(ui)
                .labelled_by(l.id)
                .changed()
            {
                d.angle = deg.to_radians();
            }
        });
        ui.horizontal(|ui| {
            let l = ui.label("Width");
            let mut w = d.size_mm()[0];
            if NumberField::new(&mut w)
                .dimension(Dimension::LENGTH)
                .range(1e-3..=1e7)
                .suffix(" mm")
                .show(ui)
                .labelled_by(l.id)
                .changed()
                && w > 0.0
            {
                d.mm_per_px = w / f64::from(d.image.width);
                d.calibration = None;
            }
            ui.weak(format!("Height {:.3} mm", d.size_mm()[1]));
        });
        ui.horizontal(|ui| {
            crate::widgets::flip(ui, "Flip horizontal", &mut d.flip_h);
            crate::widgets::flip(ui, "Flip vertical", &mut d.flip_v);
        });
        ui.horizontal(|ui| {
            let mut pct = d.opacity * 100.0;
            if ui
                .add(
                    egui::Slider::new(&mut pct, 0.0..=100.0)
                        .suffix(" %")
                        .text("Opacity"),
                )
                .changed()
            {
                d.opacity = (pct / 100.0).clamp(0.0, 1.0);
            }
        });
        toggle(ui, "Display through", &mut d.display_through)
            .on_hover_text("Show the canvas through bodies (drawn depth-tested for now)");
        if let Some(c) = &d.calibration {
            ui.weak(format!(
                "Calibrated: {:.4} mm between two picture points",
                c.distance
            ));
        }
        if let Some(e) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
    }
}

impl Tool for CanvasTool {
    fn id(&self) -> CmdId {
        CANVAS_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.editing.is_some() {
            "Edit Canvas".into()
        } else {
            "Canvas".into()
        }
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.started = true;
        let edit = cx
            .app()
            .doc_layer::<CanvasLayer>()
            .and_then(CanvasLayer::take_edit);
        if let Some(key) = edit {
            let rec = cx
                .env()
                .design
                .ext(&key)
                .and_then(|r| Canvas::from_record(r).ok());
            if let Some(c) = rec {
                self.plane = match &c.reference {
                    Some(EntityRef::Origin(o)) if o.is_plane() => PlaneChoice::Origin(*o),
                    // A construction plane, a face or a free plane: kept as the picked one.
                    r => {
                        self.picked = Some((r.clone(), plane_of(&cx.env(), &c)));
                        PlaneChoice::Picked
                    }
                };
                self.draft = Some(c);
                self.editing = Some(key);
                self.push_preview(cx);
                return;
            }
        }
        self.ask_file(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } if self.picking => {
                self.click = Some(cx.pick_point(*pos, PickMode::Nearest));
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(t) = self.click
            && let Some(hits) = cx.poll_pick(t)
        {
            self.click = None;
            self.on_hits(&hits, cx);
        }
        self.poll(cx);
        // A picked construction plane moves with its feature.
        if let Some((Some(e), _)) = &self.picked
            && is_construction(e)
        {
            let env = cx.env();
            if let Some(p) = crate::construct::base_plane(env.design, env.evaluated, e) {
                let e = e.clone();
                self.picked = Some((Some(e), p));
            }
        }
        self.sync_plane();
        self.push_preview(cx);
        if self.reading.is_some() || self.face_job.is_some() || self.click.is_some() {
            cx.app()
                .request_repaint_after(std::time::Duration::from_millis(30));
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let title = if self.editing.is_some() {
            "Edit Canvas"
        } else {
            "Canvas"
        };
        let ok = match &self.draft {
            None => Enablement::disabled("Select an image"),
            Some(_) if self.reading.is_some() => Enablement::disabled("Reading the picture"),
            Some(d) => match d.validate() {
                Ok(()) => Enablement::Enabled,
                Err(e) => Enablement::Disabled(e.to_string().into()),
            },
        };
        let action = DialogFrame::new(title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| self.body_ui(ui));
        if std::mem::take(&mut self.want_file) {
            self.ask_file(cx);
        }
        self.push_preview(cx);
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        if self.picking {
            EntityFilter::FACE.union(EntityFilter::CONSTRUCTION)
        } else {
            EntityFilter::NONE
        }
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(if self.picking {
            "Canvas: click an origin or construction plane or a planar face; Esc cancels".into()
        } else {
            "Canvas: place the picture; Enter applies, Esc cancels".into()
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        for j in [self.reading.take()].into_iter().flatten() {
            j.cancel();
        }
        if let Some(j) = self.face_job.take() {
            j.cancel();
        }
        if let Some(l) = cx.app().doc_layer::<CanvasLayer>() {
            l.set_preview(None);
        }
        if reason != FinishReason::Commit {
            return None;
        }
        self.sync_plane();
        let mut d = self.draft.take()?;
        if d.validate().is_err() {
            return None;
        }
        let name = d.name.trim().to_owned();
        d.name = if name.is_empty() {
            next_name(cx.env().design, &d.image.file_name)
        } else {
            name
        };
        Some(match self.editing.clone() {
            Some(key) => CommitBatch {
                label: "Edit Canvas".into(),
                commands: vec![d.command(key)],
            },
            None => CommitBatch {
                label: "Canvas".into(),
                commands: vec![d.add_command()],
            },
        })
    }
}

// ---- calibrate --------------------------------------------------------------------------------

/// Colour of the calibration points and line, linear RGBA.
const CALIBRATE_COLOR: [f32; 4] = [0.95, 0.35, 0.1, 1.0];

/// The Calibrate dialog (see the module docs).
pub struct CalibrateTool {
    key: Option<ExtKey>,
    canvas: Option<Canvas>,
    plane: Plane,
    a: Option<[f64; 2]>,
    b: Option<[f64; 2]>,
    hover: Option<[f64; 2]>,
    distance_text: String,
    distance: Option<f64>,
    error: Option<String>,
}

impl std::fmt::Debug for CalibrateTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CalibrateTool")
            .field("key", &self.key)
            .field("a", &self.a)
            .field("b", &self.b)
            .finish_non_exhaustive()
    }
}

impl CalibrateTool {
    /// A calibration of the requested canvas, or of the only one, or of the one clicked first.
    pub fn new(_init: &ToolInit<'_>) -> CalibrateTool {
        CalibrateTool {
            key: None,
            canvas: None,
            plane: Plane::XY,
            a: None,
            b: None,
            hover: None,
            distance_text: String::new(),
            distance: None,
            error: None,
        }
    }

    /// The canvas being calibrated.
    pub fn target(&self) -> Option<&ExtKey> {
        self.key.as_ref()
    }

    /// The picked picture points, pixels.
    pub fn points(&self) -> (Option<[f64; 2]>, Option<[f64; 2]>) {
        (self.a, self.b)
    }

    /// The distance text of the dialog.
    pub fn distance_text(&self) -> &str {
        &self.distance_text
    }

    /// Sets the distance text (what typing in the field does); evaluated with the design's
    /// parameters and units.
    pub fn set_distance_text(&mut self, text: &str, design: &Design) {
        text.clone_into(&mut self.distance_text);
        self.distance = design
            .params()
            .try_eval(text, Some(Dimension::LENGTH), &design.meta().default_units)
            .ok()
            .map(|q| q.value);
    }

    /// The last error.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    fn choose(&mut self, key: ExtKey, cx: &mut ToolCx<'_>) {
        let env = cx.env();
        let Some(c) = env
            .design
            .ext(&key)
            .and_then(|r| Canvas::from_record(r).ok())
        else {
            return;
        };
        self.plane = plane_of(&env, &c);
        self.canvas = Some(c);
        self.key = Some(key);
        self.a = None;
        self.b = None;
    }

    /// The picture point under `ray` on the target canvas (or `None` off the picture).
    fn px_under(&self, ray: &amg_core::Ray3) -> Option<[f64; 2]> {
        let c = self.canvas.as_ref()?;
        let n = self.plane.normal.get();
        let denom = n.dot(ray.dir.get());
        if denom.abs() < 1e-12 {
            return None;
        }
        let t = n.dot(self.plane.origin - ray.origin) / denom;
        if t < 0.0 {
            return None;
        }
        let px = c.px_of_world(&self.plane, ray.at(t));
        c.contains_px(px).then_some(px)
    }

    fn click(&mut self, ray: &amg_core::Ray3, cx: &mut ToolCx<'_>) {
        if self.canvas.is_none() {
            // Choose the front-most canvas under the cursor.
            let hit = cx.app().doc_layer::<CanvasLayer>().and_then(|l| {
                l.shown()
                    .iter()
                    .filter(|s| s.canvas.visible)
                    .filter_map(|s| {
                        let n = s.plane.normal.get();
                        let denom = n.dot(ray.dir.get());
                        if denom.abs() < 1e-12 {
                            return None;
                        }
                        let t = n.dot(s.plane.origin - ray.origin) / denom;
                        let px = s.canvas.px_of_world(&s.plane, ray.at(t));
                        (t >= 0.0 && s.canvas.contains_px(px)).then(|| (t, s.key.clone()))
                    })
                    .min_by(|x, y| x.0.total_cmp(&y.0))
                    .and_then(|(_, k)| k)
            });
            match hit {
                Some(k) => self.choose(k, cx),
                None => self.error = Some("Click a canvas".into()),
            }
            return;
        }
        let Some(px) = self.px_under(ray) else {
            self.error = Some("Click on the picture".into());
            return;
        };
        self.error = None;
        match (self.a, self.b) {
            (None, _) => self.a = Some(px),
            (Some(_), None) => {
                self.b = Some(px);
                self.fill_distance(cx);
            }
            // A third click starts over.
            (Some(_), Some(_)) => {
                self.a = Some(px);
                self.b = None;
            }
        }
    }

    /// Fills the distance field with the current distance of the two points.
    fn fill_distance(&mut self, cx: &mut ToolCx<'_>) {
        let (Some(c), Some(a), Some(b)) = (&self.canvas, self.a, self.b) else {
            return;
        };
        let d = c.distance_mm(a, b);
        let env = cx.env();
        let text = crate::manip::field_text(d, Dimension::LENGTH, &env.design.meta().default_units);
        self.distance_text = text;
        self.distance = Some(d);
    }

    fn world(&self, px: [f64; 2]) -> Option<Point3> {
        Some(self.canvas.as_ref()?.world_of(&self.plane, px))
    }
}

impl Tool for CalibrateTool {
    fn id(&self) -> CmdId {
        CALIBRATE_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Calibrate Canvas".into()
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        let asked = cx
            .app()
            .doc_layer::<CanvasLayer>()
            .and_then(CanvasLayer::take_calibrate);
        let key = asked.or_else(|| {
            let list = amg_features::io::canvas::canvases(cx.env().design);
            let ok: Vec<ExtKey> = list
                .into_iter()
                .filter(|(_, r)| r.is_ok())
                .map(|(k, _)| k)
                .collect();
            (ok.len() == 1).then(|| ok[0].clone())
        });
        if let Some(k) = key {
            self.choose(k, cx);
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                ray,
                ..
            } => {
                self.click(ray, cx);
                InputResult::Consumed
            }
            ViewportEvent::Hover { ray, .. } => {
                self.hover = self.px_under(ray);
                InputResult::Ignored
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        // The canvas plane follows its origin / construction plane.
        if let Some(c) = &self.canvas {
            self.plane = plane_of(&cx.env(), c);
        }
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, _cx: &ToolCx<'_>) {
        let pts: Vec<Point3> = [self.a, self.b]
            .into_iter()
            .flatten()
            .filter_map(|p| self.world(p))
            .collect();
        out.points(
            &pts,
            PointStyle {
                size_px: 9.0,
                color: CALIBRATE_COLOR,
                depth: DepthMode::AlwaysOnTop,
            },
            None,
        );
        let end = self.b.or(self.hover);
        if let (Some(a), Some(e)) = (self.a, end)
            && let (Some(pa), Some(pe)) = (self.world(a), self.world(e))
        {
            out.polyline(
                &[pa, pe],
                LineStyle {
                    width_px: 2.0,
                    color: CALIBRATE_COLOR,
                    dash: self.b.is_none().then_some((6.0, 4.0)),
                    depth: DepthMode::AlwaysOnTop,
                },
                None,
            );
            if let Some(c) = &self.canvas {
                out.label(
                    pa.lerp(pe, 0.5),
                    format!("{:.3} mm", c.distance_mm(a, e)),
                    LabelStyle {
                        offset_px: [0.0, -14.0],
                        background: Some([0.0, 0.0, 0.0, 0.6]),
                        ..LabelStyle::default()
                    },
                );
            }
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let ready = self.a.is_some()
            && self.b.is_some()
            && self.distance.is_some_and(|d| d.is_finite() && d > 0.0);
        let ok = if ready {
            Enablement::Enabled
        } else if self.b.is_none() {
            Enablement::disabled("Click two points on the picture")
        } else {
            Enablement::disabled("Enter the real distance")
        };
        let (params, prefs) = {
            let env = cx.env();
            (
                env.design.params().clone(),
                env.design.meta().default_units.clone(),
            )
        };
        let action = DialogFrame::new("Calibrate Canvas")
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                match &self.canvas {
                    Some(c) => ui.label(format!("Canvas: {}", c.name)),
                    None => ui.weak("Click the canvas to calibrate"),
                };
                let step = match (self.canvas.is_some(), self.a, self.b) {
                    (false, _, _) => "",
                    (true, None, _) => "Click the first point on the picture",
                    (true, Some(_), None) => "Click the second point",
                    (true, Some(_), Some(_)) => "Enter the real distance between the points",
                };
                if !step.is_empty() {
                    ui.weak(step);
                }
                if self.b.is_some() {
                    let r =
                        ExprInput::new(&mut self.distance_text, Dimension::LENGTH, &params, &prefs)
                            .label("Distance")
                            .id_salt("canvas_calibrate_distance")
                            .show(ui);
                    if r.changed || r.committed {
                        self.distance = r.value.ok().map(|q| q.value);
                    }
                    if ui.button("Pick points again").clicked() {
                        self.a = None;
                        self.b = None;
                    }
                }
                if let Some(e) = &self.error {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                }
            });
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(match (self.canvas.is_some(), self.a, self.b) {
            (false, _, _) => "Calibrate: click the canvas; Esc cancels".into(),
            (true, None, _) => "Calibrate: click the first point on the picture".into(),
            (true, Some(_), None) => "Calibrate: click the second point".into(),
            (true, Some(_), Some(_)) => "Calibrate: enter the distance; Enter applies".into(),
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, _cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if reason != FinishReason::Commit {
            return None;
        }
        let (Some(key), Some(mut c), Some(a), Some(b), Some(d)) = (
            self.key.clone(),
            self.canvas.take(),
            self.a,
            self.b,
            self.distance,
        ) else {
            return None;
        };
        if let Err(e) = c.calibrate(a, b, d) {
            self.error = Some(e.to_string());
            return None;
        }
        Some(CommitBatch {
            label: "Calibrate Canvas".into(),
            commands: vec![c.command(key)],
        })
    }
}
