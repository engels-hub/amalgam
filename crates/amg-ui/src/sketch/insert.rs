//! The UI-18 sketch Insert tools: Insert DXF and Insert SVG on S03 SK-11
//! (`amg_sketch::import`), and the Canvas command (S12 IO-10).
//!
//! **Insert DXF / Insert SVG** (Fusion's INSERT ▸ Insert DXF / Insert SVG, here in the SKETCH
//! tab's Insert group, into the open sketch):
//! 1. The tool opens the file dialog. Cancel leaves the tool.
//! 2. A background job reads the file and imports it into a scratch sketch: the dialog shows
//!    the curve count, the size and where the scale came from (declared units, assumed mm, or
//!    the override), and the view previews the curves.
//! 3. *Units* (from the file, or read as mm / cm / m / in / ft) and *Scale* re-run the
//!    scratch import. A click in the view moves the file's origin there (default: the sketch
//!    origin).
//! 4. OK imports into the sketch (one undo entry, "Insert DXF" / "Insert SVG") and closes the
//!    tool; Cancel or Esc leaves the sketch unchanged. Near-coincident ends are joined with
//!    `Coincident` constraints and hidden DXF layers become construction geometry (SK-11
//!    defaults).
//!
//! The commit imports the file's bytes, already in memory, again on the UI thread inside the
//! session's edit (parsing a sketch-sized file takes milliseconds); file reading and the
//! preview import run in the job.
//!
//! **Canvas** (`sketch.canvas`): a calibrated reference image needs S12 IO-10's `io.canvas`
//! record, which does not exist yet. The command is registered (toolbar, S-key search) and
//! disabled with that reason until IO-10 lands and connects it.

use std::borrow::Cow;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::Receiver;

use amg_core::{LengthUnit, Point2};
use amg_jobs::{Cancelled, JobCtx, JobError, JobHandle, Priority, SpawnOptions};
use amg_render::{DepthMode, LineStyle, OverlayList, PointStyle};
use amg_sketch::import::{
    ImportError, ImportOptions, ImportReport, UnitSource, import_dxf, import_svg,
};
use amg_sketch::{EditResult, EntityId, EntityKind, Sketch, SketchError};

use super::infer::{InferInput, SNAP_RADIUS_PT, infer};
use super::session::{Inferred, with_session};
use super::shapes::ToolDef;
use super::tools::{Cached, cursor_on, mods_ctrl};
use super::view::{self, colors};
use crate::app::CommitBatch;
use crate::command::{CmdId, Enablement};
use crate::file::{FileDialogKind, FileDialogRequest, FileFilter};
use crate::icons::cmd;
use crate::input::ViewportEvent;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, NumberField};

/// A sketch insert tool.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum InsertKind {
    /// Insert DXF.
    Dxf,
    /// Insert SVG.
    Svg,
}

/// The Canvas command (waits for S12 IO-10).
pub const CANVAS_DEF: &ToolDef = &ToolDef {
    id: CmdId("sketch.canvas"),
    label: "Canvas",
    tooltip: "Place a calibrated reference image on a plane",
    icon: cmd::SKETCH_CANVAS,
    keywords: &[
        "sketch",
        "canvas",
        "image",
        "picture",
        "reference",
        "trace",
        "photo",
    ],
    shortcut: None,
    pinned: false,
};

/// Why Canvas is disabled.
pub const CANVAS_PENDING: &str = "Canvas needs the canvas image record (S12 IO-10), not built yet";

impl InsertKind {
    /// Both tools, in menu order.
    pub const ALL: [InsertKind; 2] = [InsertKind::Dxf, InsertKind::Svg];

    /// The command data.
    pub fn def(self) -> &'static ToolDef {
        match self {
            InsertKind::Dxf => &ToolDef {
                id: CmdId("sketch.insert_dxf"),
                label: "Insert DXF",
                tooltip: "Insert the curves of a DXF file into the sketch, at its units or a \
                          chosen one",
                icon: cmd::SKETCH_INSERT_DXF,
                keywords: &[
                    "sketch", "insert", "import", "dxf", "dwg", "autocad", "drawing",
                ],
                shortcut: None,
                pinned: false,
            },
            InsertKind::Svg => &ToolDef {
                id: CmdId("sketch.insert_svg"),
                label: "Insert SVG",
                tooltip: "Insert the paths of an SVG file into the sketch as lines, arcs and \
                          splines",
                icon: cmd::SKETCH_INSERT_SVG,
                keywords: &[
                    "sketch", "insert", "import", "svg", "vector", "logo", "path",
                ],
                shortcut: None,
                pinned: false,
            },
        }
    }

    /// The tool of a command id.
    pub fn from_id(id: CmdId) -> Option<InsertKind> {
        Self::ALL.into_iter().find(|k| k.def().id == id)
    }

    fn extension(self) -> &'static str {
        match self {
            InsertKind::Dxf => "dxf",
            InsertKind::Svg => "svg",
        }
    }
}

/// Imports `bytes` of `kind` into `sk`.
///
/// # Errors
/// [`ImportError`] (unreadable file or bad options).
pub fn import_bytes(
    kind: InsertKind,
    sk: &mut Sketch,
    bytes: &[u8],
    opts: &ImportOptions,
) -> Result<ImportReport, ImportError> {
    match kind {
        InsertKind::Dxf => import_dxf(sk, bytes, opts),
        InsertKind::Svg => {
            let text = std::str::from_utf8(bytes)
                .map_err(|e| ImportError::Svg(format!("not UTF-8 text: {e}")))?;
            import_svg(sk, text, opts)
        }
    }
}

/// Moves every point entity created after `before` (entity ids grow) by `offset`.
fn translate_new(sk: &mut Sketch, before: Option<EntityId>, offset: amg_core::Vec2) {
    if offset.length() == 0.0 {
        return;
    }
    let points: Vec<_> = sk
        .entities()
        .filter(|(id, _)| before.is_none_or(|b| *id > b))
        .filter_map(|(_, e)| match e.kind {
            EntityKind::Point { x, y } => Some((x, y)),
            _ => None,
        })
        .collect();
    let params = sk.params_mut();
    for (x, y) in points {
        params.set(x, params.get(x) + offset.x);
        params.set(y, params.get(y) + offset.y);
    }
}

/// The Units choice of the dialog (`None`: the file's own).
const UNIT_CHOICES: [(Option<LengthUnit>, &str); 6] = [
    (None, "From file"),
    (Some(LengthUnit::Millimetre), "mm"),
    (Some(LengthUnit::Centimetre), "cm"),
    (Some(LengthUnit::Metre), "m"),
    (Some(LengthUnit::Inch), "in"),
    (Some(LengthUnit::Foot), "ft"),
];

/// What the preview import found.
#[derive(Clone, Debug)]
pub struct InsertSummary {
    /// Curves the import creates.
    pub curves: usize,
    /// Ends joined with `Coincident` constraints.
    pub merged: usize,
    /// Size of the curves, mm (width, height); zero when empty.
    pub size: (f64, f64),
    /// Lower-left corner of the curves, mm (before the placement offset).
    pub min: Point2,
    /// Where the scale came from.
    pub unit_source: UnitSource,
    /// File units to mm, scale included.
    pub scale_to_mm: f64,
    /// Skipped inputs by kind.
    pub skipped: Vec<(String, usize)>,
    /// Import notes.
    pub warnings: Vec<String>,
}

impl InsertSummary {
    /// The one-line text the dialog shows.
    pub fn text(&self) -> String {
        let source = match self.unit_source {
            UnitSource::Declared => "units from the file",
            UnitSource::Override => "units as chosen",
            UnitSource::AssumedMm => "no units in the file: read as mm",
            UnitSource::SvgPixels => "SVG pixels at 96 dpi",
        };
        format!(
            "{} curves · {:.2} × {:.2} mm · {source}",
            self.curves, self.size.0, self.size.1
        )
    }
}

#[derive(Debug, thiserror::Error)]
enum InsertJobError {
    #[error(transparent)]
    Import(#[from] ImportError),
    #[error("cancelled")]
    Cancelled(#[from] Cancelled),
}

type Loaded = (Arc<Vec<u8>>, Sketch, Vec<EntityId>, InsertSummary);

/// An Insert DXF / Insert SVG tool (see the [module docs](self)).
pub struct InsertTool {
    kind: InsertKind,
    cache: Cached,
    dialog: Option<Receiver<Option<PathBuf>>>,
    path: Option<PathBuf>,
    job: Option<(ImportOptions, JobHandle<Loaded, InsertJobError>)>,
    /// The file's bytes, the scratch import (preview) and its options.
    loaded: Option<(ImportOptions, Loaded)>,
    unit: Option<LengthUnit>,
    scale: f64,
    offset: Point2,
    cursor: Option<Point2>,
    ctrl: bool,
    problem: Option<String>,
    inserted: Option<usize>,
}

impl std::fmt::Debug for InsertTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("InsertTool")
            .field("kind", &self.kind)
            .field("path", &self.path)
            .field("summary", &self.summary())
            .field("offset", &self.offset)
            .finish_non_exhaustive()
    }
}

impl InsertTool {
    /// A new tool of `kind`.
    pub fn new(kind: InsertKind, _init: &ToolInit<'_>) -> InsertTool {
        InsertTool {
            kind,
            cache: Cached::default(),
            dialog: None,
            path: None,
            job: None,
            loaded: None,
            unit: None,
            scale: 1.0,
            offset: Point2::ZERO,
            cursor: None,
            ctrl: false,
            problem: None,
            inserted: None,
        }
    }

    /// The tool kind.
    pub fn kind(&self) -> InsertKind {
        self.kind
    }

    /// The chosen file.
    pub fn path(&self) -> Option<&std::path::Path> {
        self.path.as_deref()
    }

    /// The preview import's summary (what the dialog shows).
    pub fn summary(&self) -> Option<&InsertSummary> {
        self.loaded.as_ref().map(|l| &l.1.3)
    }

    /// Where the file origin goes, sketch coordinates.
    pub fn offset(&self) -> Point2 {
        self.offset
    }

    /// Sets the Units override (`None`: the file's units) and the scale.
    pub fn set_units(&mut self, unit: Option<LengthUnit>, scale: f64) {
        self.unit = unit;
        self.scale = scale;
    }

    /// Curves inserted by OK (once committed).
    pub fn inserted(&self) -> Option<usize> {
        self.inserted
    }

    /// The import or preview job is running, or the file dialog is open.
    pub fn is_working(&self) -> bool {
        self.dialog.is_some() || self.job.is_some()
    }

    fn options(&self) -> ImportOptions {
        ImportOptions {
            unit: self.unit,
            scale: self.scale,
            ..ImportOptions::default()
        }
    }

    fn start_job(&mut self, cx: &mut ToolCx<'_>) {
        let (Some(path), Some(plane)) = (self.path.clone(), self.cache.plane) else {
            return;
        };
        let opts = self.options();
        if self.loaded.as_ref().is_some_and(|l| l.0 == opts)
            || self.job.as_ref().is_some_and(|j| j.0 == opts)
        {
            return;
        }
        if let Some((_, h)) = self.job.take() {
            h.cancel();
        }
        let bytes = self.loaded.as_ref().map(|l| Arc::clone(&l.1.0));
        let (kind, job_opts) = (self.kind, opts.clone());
        let name = path.file_name().map_or_else(
            || path.display().to_string(),
            |n| n.to_string_lossy().into(),
        );
        let h = cx.app().jobs().spawn_fn(
            format!("{}: reading {name}", kind.def().label),
            SpawnOptions {
                priority: Priority::Interactive,
                hidden: true,
            },
            move |ctx: &JobCtx| -> Result<Loaded, InsertJobError> {
                ctx.checkpoint()?;
                let bytes = match bytes {
                    Some(b) => b,
                    None => Arc::new(std::fs::read(&path).map_err(|e| ImportError::Io {
                        path: path.display().to_string(),
                        message: e.to_string(),
                    })?),
                };
                ctx.checkpoint()?;
                let mut scratch = Sketch::new(plane);
                let r = import_bytes(kind, &mut scratch, &bytes, &job_opts)?;
                let (min, size) = if r.bbox.is_empty() {
                    (Point2::ZERO, (0.0, 0.0))
                } else {
                    let s = r.bbox.max - r.bbox.min;
                    (r.bbox.min, (s.x, s.y))
                };
                let summary = InsertSummary {
                    curves: r.entities.len(),
                    merged: r.merged,
                    size,
                    min,
                    unit_source: r.unit.source,
                    scale_to_mm: r.unit.scale_to_mm,
                    skipped: r.skipped.into_iter().collect(),
                    warnings: r.warnings,
                };
                Ok((bytes, scratch, r.entities, summary))
            },
        );
        self.job = Some((opts, h));
    }

    fn poll(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(rx) = &self.dialog
            && let Ok(answer) = rx.try_recv()
        {
            self.dialog = None;
            match answer {
                Some(p) => self.path = Some(p),
                None => {
                    cx.request_finish(FinishReason::Cancel);
                    return;
                }
            }
        }
        if let Some((_, h)) = &mut self.job
            && let Some(r) = h.try_take()
            && let Some((opts, _)) = self.job.take()
        {
            match r {
                Ok(loaded) => {
                    self.problem = None;
                    self.loaded = Some((opts, loaded));
                }
                Err(JobError::Cancelled | JobError::Failed(InsertJobError::Cancelled(_))) => {}
                Err(JobError::Failed(InsertJobError::Import(e))) => {
                    self.problem = Some(e.to_string());
                    // The options that failed are not retried until they change.
                    if let Some(l) = &mut self.loaded {
                        l.0 = opts;
                    }
                }
                Err(e) => self.problem = Some(e.to_string()),
            }
        }
        if self.problem.is_none() || self.loaded.is_some() {
            self.start_job(cx);
        }
        if self.is_working() {
            cx.app().request_repaint();
        }
    }

    fn not_ready(&self) -> Option<String> {
        if self.path.is_none() {
            return Some("choose a file".to_owned());
        }
        if let Some(p) = &self.problem {
            return Some(p.clone());
        }
        match self.summary() {
            None => Some("reading the file…".to_owned()),
            Some(s) if s.curves == 0 => Some("the file has no curves to insert".to_owned()),
            Some(_) if self.job.is_some() => Some("reading the file…".to_owned()),
            Some(_) => None,
        }
    }

    /// Inserts the file into the sketch (one undo entry). Returns whether it was added.
    fn commit(&mut self, cx: &mut ToolCx<'_>) -> bool {
        if self.not_ready().is_some() {
            return false;
        }
        let Some((opts, (bytes, ..))) = self.loaded.clone() else {
            return false;
        };
        let (kind, offset) = (self.kind, self.offset - Point2::ZERO);
        let mut curves = 0;
        let res = with_session(cx.app(), |s, app| {
            s.commit_op(
                app,
                kind.def().label,
                |f| {
                    f.edit_sketch(|sk| {
                        let last = sk.entities().map(|(id, _)| id).last();
                        let r = import_bytes(kind, sk, &bytes, &opts).map_err(import_error)?;
                        translate_new(sk, last, offset);
                        curves = r.entities.len();
                        let created = sk
                            .entities()
                            .map(|(id, _)| id)
                            .filter(|id| last.is_none_or(|b| *id > b))
                            .collect();
                        Ok(EditResult {
                            created,
                            constraints_added: r.constraints,
                            ..EditResult::default()
                        })
                    })
                },
                |_, _| Inferred::default(),
            )
        });
        match res {
            Some(Ok(_)) => {
                self.inserted = Some(curves);
                true
            }
            Some(Err(e)) => {
                self.problem = Some(e.to_string());
                false
            }
            None => false,
        }
    }
}

fn import_error(e: ImportError) -> SketchError {
    match e {
        ImportError::Sketch(e) => e,
        _ => SketchError::NotApplicable("the file cannot be imported"),
    }
}

impl Tool for InsertTool {
    fn id(&self) -> CmdId {
        self.kind.def().id
    }

    fn label(&self) -> Cow<'static, str> {
        self.kind.def().label.into()
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.cache.refresh(cx);
        let ext = self.kind.extension();
        self.dialog = Some(cx.app().pick_file(FileDialogRequest {
            kind: FileDialogKind::Open,
            title: self.kind.def().label.to_owned(),
            filters: vec![FileFilter {
                name: format!("{} files", ext.to_ascii_uppercase()),
                extensions: vec![ext.to_owned()],
            }],
            directory: None,
            file_name: None,
        }));
        cx.app().request_repaint();
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        let step = self
            .not_ready()
            .unwrap_or_else(|| "click to place the file origin, OK inserts the curves".to_owned());
        Some(
            format!(
                "{} · {}: {step}",
                self.cache.dof_text(),
                self.kind.def().label
            )
            .into(),
        )
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if !self.cache.refresh(cx) {
            cx.request_finish(FinishReason::Cancel);
            return;
        }
        self.poll(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.ctrl = mods_ctrl(cx.modifiers());
        let (Some(plane), Some(sketch)) = (self.cache.plane, self.cache.sketch.clone()) else {
            return InputResult::Ignored;
        };
        let at = |ray: &amg_core::Ray3, ctrl: bool| {
            let (p, mmpp) = cursor_on(&plane, cx.camera(), ray)?;
            let inf = infer(
                &sketch,
                p,
                &InferInput {
                    anchor: None,
                    radius: mmpp * SNAP_RADIUS_PT,
                    suppress: ctrl,
                    grid: None,
                    exclude: &[],
                },
            );
            Some(inf.point)
        };
        match ev {
            ViewportEvent::Hover { ray, .. } => {
                self.cursor = at(ray, self.ctrl);
                InputResult::Consumed
            }
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                ray,
                ..
            } => {
                if let Some(p) = at(ray, self.ctrl) {
                    self.offset = p;
                }
                InputResult::Consumed
            }
            ViewportEvent::Key {
                key: egui::Key::Enter,
                pressed: true,
                ..
            } => {
                if self.commit(cx) {
                    cx.request_finish(FinishReason::Commit);
                }
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let ok = match self.not_ready() {
            None => Enablement::Enabled,
            Some(why) => Enablement::Disabled(why.into()),
        };
        let file = self.path.as_ref().map_or_else(
            || "…".to_owned(),
            |p| {
                p.file_name()
                    .map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into())
            },
        );
        let summary = self.summary().map(InsertSummary::text);
        let (mut unit, mut scale) = (self.unit, self.scale);
        let offset = self.offset;
        let action = DialogFrame::new(self.kind.def().label)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.label(format!("File: {file}"));
                ui.horizontal(|ui| {
                    ui.label("Units");
                    let shown = UNIT_CHOICES
                        .iter()
                        .find(|c| c.0 == unit)
                        .map_or("From file", |c| c.1);
                    egui::ComboBox::from_id_salt("amg_sketch_insert_units")
                        .selected_text(shown)
                        .show_ui(ui, |ui| {
                            for (u, name) in UNIT_CHOICES {
                                ui.selectable_value(&mut unit, u, name);
                            }
                        });
                });
                ui.horizontal(|ui| {
                    ui.label("Scale");
                    NumberField::new(&mut scale)
                        .range(1e-6..=1e6)
                        .max_decimals(6)
                        .show(ui);
                });
                ui.label(format!(
                    "Origin at ({:.2}, {:.2}) mm: click in the view to move it",
                    offset.x, offset.y
                ));
                if let Some(s) = &summary {
                    ui.label(s);
                }
            });
        if unit != self.unit || scale.to_bits() != self.scale.to_bits() {
            self.set_units(unit, scale);
            self.problem = None;
        }
        match action {
            DialogAction::Ok => {
                if self.commit(cx) {
                    cx.request_finish(FinishReason::Commit);
                }
            }
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn overlay(&mut self, out: &mut OverlayList, _cx: &ToolCx<'_>) {
        let Some(plane) = self.cache.plane else {
            return;
        };
        let style = LineStyle {
            width_px: view::CURVE_PX,
            color: colors::PREVIEW,
            dash: None,
            depth: DepthMode::AlwaysOnTop,
        };
        let offset = self.offset - Point2::ZERO;
        if let Some((_, (_, scratch, curves, _))) = &self.loaded {
            for c in curves {
                if let Some(c) = scratch.curve(*c) {
                    let pts: Vec<Point2> =
                        view::sample(&c).into_iter().map(|p| p + offset).collect();
                    view::polyline(out, &plane, &pts, style);
                }
            }
        }
        let mut marks = vec![plane.to_world(self.offset)];
        if let Some(c) = self.cursor {
            marks.push(plane.to_world(c));
        }
        out.points(
            &marks,
            PointStyle {
                size_px: view::POINT_PX,
                color: colors::PREVIEW,
                depth: DepthMode::AlwaysOnTop,
            },
            None,
        );
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, _reason: FinishReason, _cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if let Some((_, h)) = self.job.take() {
            h.cancel();
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::Plane;

    #[test]
    fn commands_are_unique_and_found_by_id() {
        let mut ids = std::collections::BTreeSet::new();
        for k in InsertKind::ALL {
            assert!(ids.insert(k.def().id.0), "{k:?}");
            assert_eq!(InsertKind::from_id(k.def().id), Some(k));
        }
        assert!(ids.insert(CANVAS_DEF.id.0));
    }

    #[test]
    fn new_points_move_by_the_offset() {
        let mut s = Sketch::new(Plane::XY);
        let old = s.add_point(Point2::new(1.0, 1.0)).unwrap();
        let last = s.entities().map(|(id, _)| id).last();
        let new = s.add_point(Point2::new(2.0, 3.0)).unwrap();
        translate_new(&mut s, last, amg_core::Vec2::new(10.0, -1.0));
        assert_eq!(s.point(old), Some(Point2::new(1.0, 1.0)));
        assert_eq!(s.point(new), Some(Point2::new(12.0, 2.0)));
    }
}
