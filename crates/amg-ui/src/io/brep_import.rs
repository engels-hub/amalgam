//! The STEP / IGES import dialog (S12 §8, IO-21, IO-07): Fusion's Open / Insert of a STEP or
//! IGES file.
//!
//! The file is read **once**, on a job ([`amg_io::brep::import_step_with`] or
//! [`amg_io::brep::import_iges_with`]: parse, transfer,
//! healing and the check, with progress and Cancel), and hashed for the feature's source. The
//! dialog then shows the plan before anything enters the document:
//!
//! - the product tree (assemblies, part instances, names, colour swatches, face counts);
//! - body, part and assembly counts;
//! - the unit the file declares (STEP and IGES units always apply: the geometry is already mm)
//!   and the
//!   overall size in mm and inches;
//! - the structure: *Components* keeps the assembly tree (one component per assembly and part,
//!   ASM-01), *Bodies* puts every part instance as a body into the active component (one
//!   `io.import_brep` feature);
//! - the health report (parts healing fixed, parts that are still invalid) and the reader's
//!   warnings.
//!
//! OK builds the plan on a second job ([`amg_features::io::import_brep_commands`]) and applies
//! it as one undo entry ("Insert <file>"). IGES (`.iges`, `.igs`, IO-07) takes the same path:
//! it has no assemblies, so every part becomes a body of one `io.import_brep` feature.
//!
//! [`ImportPicker`] is File ▸ Import ▸ Import…: one Open dialog for every importable format,
//! which hands a mesh file to the unchanged mesh dialog ([`super::ImportDialog`]) and a STEP or
//! IGES file to [`BrepImportDialog`]. [`brep_format`] decides, for drag and drop too.

use std::borrow::Cow;
use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, TryRecvError};

use amg_brep::SubKind;
use amg_core::Aabb3;
use amg_core::units::LengthUnit;
use amg_features::io::{
    BrepImportPlan, ImportChoices, ImportPrepError, ImportSource, import_brep_commands,
};
use amg_io::brep::{BrepContent, BrepImport, BrepImportOptions, BrepNode, BrepScene};
use amg_io::{Format, GeometryKind, IoError, scale_to_mm};
use amg_jobs::{JobCtx, JobHandle, Priority, SpawnOptions};
use amg_mesh::Rgba8;

use super::import::{BACKGROUND_THRESHOLD, ImportDialog, IoJobError, fmt_size, unit_name};
use super::prefs::{self, ImportPref};
use crate::app::AppCx;
use crate::busy::{PROGRESS_REFRESH, spinner_labeled};
use crate::command::Enablement;
use crate::dialog::AppDialog;
use crate::file::{FileDialogKind, FileDialogRequest, FileFilter};
use crate::notify::Notification;
use crate::widgets::{DialogAction, DialogFrame};

/// Title of the dialog and its progress window (STEP; IGES: [`IGES_IMPORT_TITLE`]).
pub const BREP_IMPORT_TITLE: &str = "Insert STEP";

/// Accessible label of the dialog's spinner while a job runs (STEP; IGES:
/// [`IGES_IMPORT_BUSY`]).
pub const BREP_IMPORT_BUSY: &str = "Reading STEP file";

/// Title of the dialog and its progress window for an IGES file (IO-07).
pub const IGES_IMPORT_TITLE: &str = "Insert IGES";

/// Accessible label of the dialog's spinner while an IGES job runs (IO-07).
pub const IGES_IMPORT_BUSY: &str = "Reading IGES file";

/// The dialog title for a B-rep `format`.
pub fn brep_import_title(format: Format) -> &'static str {
    match format {
        Format::Iges => IGES_IMPORT_TITLE,
        _ => BREP_IMPORT_TITLE,
    }
}

/// The spinner label for a B-rep `format`.
fn brep_import_busy(format: Format) -> &'static str {
    match format {
        Format::Iges => IGES_IMPORT_BUSY,
        _ => BREP_IMPORT_BUSY,
    }
}

/// Rows a group shows before "… and N more" (a huge assembly must not cost a long frame).
const MAX_ROWS_PER_GROUP: usize = 200;

/// Reader warnings shown before "… and N more".
const MAX_WARNINGS: usize = 8;

/// The B-rep format of `path`, if it is one the B-rep dialog takes: by extension (`.step`,
/// `.stp`, `.iges`, `.igs`), and for a file whose extension names no format by the content of
/// its first 4 KiB (a STEP file saved as `.txt`). A mesh extension always stays a mesh, so mesh
/// files keep their path.
pub fn brep_format(path: &Path) -> Option<Format> {
    let by_ext = path
        .extension()
        .and_then(|e| e.to_str())
        .and_then(Format::from_extension);
    match by_ext {
        Some(f) if f.info().kind == GeometryKind::Brep => Some(f),
        Some(_) => None,
        None => {
            let mut head = Vec::with_capacity(4096);
            let file = std::fs::File::open(path).ok()?;
            let len = file.metadata().map_or(0, |m| m.len());
            file.take(4096).read_to_end(&mut head).ok()?;
            Format::sniff(&head, len).filter(|f| f.info().kind == GeometryKind::Brep)
        }
    }
}

/// Counts and extents of a read file, computed on the read job.
#[derive(Clone, Debug, PartialEq)]
pub struct BrepSummary {
    /// Part instances: the bodies the import places.
    pub bodies: usize,
    /// Distinct parts (shared parts count once).
    pub parts: usize,
    /// Assembly nodes (groups).
    pub assemblies: usize,
    /// Faces of every placed instance.
    pub faces: u64,
    /// Size of all placed instances in mm (`None` for an empty file).
    pub size_mm: Option<[f64; 3]>,
    /// Faces of each part (object order).
    pub part_faces: Vec<u32>,
    /// Solids of each part (object order).
    pub part_solids: Vec<u32>,
}

impl BrepSummary {
    /// Counts the tree and measures every placed instance (bounding boxes are cached by the
    /// shape). Runs on the read job.
    ///
    /// # Errors
    /// [`amg_core::Cancelled`] when the job is cancelled.
    pub fn of(scene: &BrepScene, ctx: &JobCtx) -> Result<BrepSummary, amg_core::Cancelled> {
        fn groups(n: &BrepNode) -> usize {
            match &n.content {
                BrepContent::Shape(_) => 0,
                BrepContent::Group(c) => 1 + c.iter().map(groups).sum::<usize>(),
            }
        }
        let part_faces: Vec<u32> = scene
            .objects
            .iter()
            .map(|o| o.shape.count(SubKind::Face))
            .collect();
        let part_solids: Vec<u32> = scene
            .objects
            .iter()
            .map(|o| u32::try_from(o.shape.solids().len()).unwrap_or(u32::MAX))
            .collect();
        let instances = scene.instances();
        let mut bbox: Option<Aabb3> = None;
        let mut faces = 0u64;
        for (object, t, _) in &instances {
            ctx.checkpoint()?;
            let Some(o) = scene.objects.get(*object as usize) else {
                continue;
            };
            faces += u64::from(part_faces[*object as usize]);
            let b = o.shape.bbox();
            if b.is_empty() {
                continue;
            }
            let b = b.transformed(t);
            bbox = Some(bbox.map_or(b, |a| a.union(&b)));
        }
        Ok(BrepSummary {
            bodies: instances.len(),
            parts: scene.objects.len(),
            assemblies: scene.roots.iter().map(groups).sum(),
            faces,
            size_mm: bbox.map(|b| {
                let s = b.size();
                [s.x, s.y, s.z]
            }),
            part_faces,
            part_solids,
        })
    }
}

/// What the read job produced.
#[derive(Debug)]
pub struct BrepLoaded {
    /// The scene, the reader's report and the health report.
    pub import: BrepImport,
    /// Hash and name of the file.
    pub source: ImportSource,
    /// File size in bytes.
    pub bytes: u64,
    /// Counts and size.
    pub summary: BrepSummary,
}

enum Stage {
    Reading(JobHandle<BrepLoaded, IoJobError>),
    Ready(Box<BrepLoaded>),
    Inserting(JobHandle<BrepImportPlan, IoJobError>, Vec<String>),
    /// The plan was handed to the document; the dialog closes on the next poll.
    Done,
}

/// The STEP / IGES import dialog.
pub struct BrepImportDialog {
    path: Option<PathBuf>,
    format: Format,
    stage: Stage,
    /// Keep the assembly tree as components (else bodies in the active component).
    as_components: bool,
    reads: u32,
}

impl std::fmt::Debug for BrepImportDialog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BrepImportDialog")
            .field("path", &self.path)
            .field("format", &self.format)
            .field("as_components", &self.as_components)
            .field("reads", &self.reads)
            .finish_non_exhaustive()
    }
}

impl BrepImportDialog {
    /// A dialog for `path` (drag and drop, File ▸ Import, tests): starts reading at once.
    pub fn for_path(cx: &mut AppCx<'_>, path: &Path, format: Format) -> BrepImportDialog {
        let mut d = BrepImportDialog {
            path: None,
            format,
            stage: Stage::Done,
            as_components: true,
            reads: 0,
        };
        d.start_read(cx, path.to_owned());
        d
    }

    fn start_read(&mut self, cx: &mut AppCx<'_>, path: PathBuf) {
        let size = std::fs::metadata(&path).map_or(0, |m| m.len());
        let priority = if size >= BACKGROUND_THRESHOLD {
            Priority::Background
        } else {
            Priority::Interactive
        };
        let label = format!("Read {}", file_name(&path));
        let job_path = path.clone();
        let format = self.format;
        self.reads += 1;
        let handle = cx.jobs().spawn_fn(
            label,
            SpawnOptions {
                priority,
                hidden: false,
            },
            move |ctx| read_brep(&job_path, format, ctx),
        );
        self.path = Some(path);
        self.stage = Stage::Reading(handle);
    }

    /// The file this dialog imports.
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// The format being read (STEP or IGES).
    pub fn format(&self) -> Format {
        self.format
    }

    /// How many times the file was read (changing a choice must not add one).
    pub fn reads(&self) -> u32 {
        self.reads
    }

    /// True once the file is read and the plan is shown.
    pub fn is_ready(&self) -> bool {
        matches!(self.stage, Stage::Ready(_))
    }

    /// True while the file is being read.
    pub fn is_reading(&self) -> bool {
        matches!(self.stage, Stage::Reading(_))
    }

    /// True while the plan is being built after OK.
    pub fn is_inserting(&self) -> bool {
        matches!(self.stage, Stage::Inserting(..))
    }

    /// The read result, once ready.
    pub fn loaded(&self) -> Option<&BrepLoaded> {
        match &self.stage {
            Stage::Ready(l) => Some(l),
            _ => None,
        }
    }

    /// Whether the file has an assembly structure (the Structure choice is offered).
    pub fn has_assemblies(&self) -> bool {
        self.loaded()
            .is_some_and(|l| l.import.scene.has_assemblies())
    }

    /// Keep the assembly tree as components.
    pub fn as_components(&self) -> bool {
        self.as_components
    }

    /// Chooses components (true) or bodies in the active component (false).
    pub fn set_as_components(&mut self, on: bool) {
        self.as_components = on;
    }

    /// Whether OK creates components: the choice, for a file that has assemblies.
    pub fn creates_components(&self) -> bool {
        self.as_components && self.has_assemblies()
    }

    /// Cancels the running read or insert job (the Cancel button does the same).
    pub fn cancel(&self) {
        match &self.stage {
            Stage::Reading(h) => h.cancel(),
            Stage::Inserting(h, _) => h.cancel(),
            _ => {}
        }
    }

    fn ready(&mut self, l: BrepLoaded) {
        // The structure choice is remembered per format (`merge` = bodies, not components).
        self.as_components = !prefs::load().import_for(self.format).merge;
        self.stage = Stage::Ready(Box::new(l));
    }

    fn remember(&self) {
        let format = self.format;
        let merge = !self.as_components;
        let dir = self
            .path
            .as_deref()
            .and_then(Path::parent)
            .map(Path::to_owned);
        prefs::update(|p| {
            p.import.insert(
                format,
                ImportPref {
                    merge,
                    ..ImportPref::default()
                },
            );
            if dir.is_some() {
                p.last_dir = dir;
            }
        });
    }

    /// OK: builds the "Insert <file>" plan on a job; the dialog applies it as one undo entry
    /// when the job is done.
    pub fn insert(&mut self, cx: &mut AppCx<'_>) {
        if !self.is_ready() {
            return;
        }
        self.remember();
        let Stage::Ready(loaded) = std::mem::replace(&mut self.stage, Stage::Done) else {
            return;
        };
        let BrepLoaded { import, source, .. } = *loaded;
        let warnings = warning_lines(&import);
        let target = cx.doc_tab().document.active_component();
        let choices = ImportChoices {
            as_components: self.as_components,
            ..ImportChoices::new(target)
        };
        let label = format!("Insert {}", source.file_name);
        let handle = cx
            .jobs()
            .spawn_fn(label, SpawnOptions::default(), move |ctx| {
                ctx.progress_msg(0.0, "Building the components and bodies");
                ctx.checkpoint()?;
                let plan = import_brep_commands(import, source, &choices)?;
                ctx.checkpoint()?;
                Ok(plan)
            });
        self.stage = Stage::Inserting(handle, warnings);
    }

    /// Polls the running stage. Returns false if the dialog is finished.
    fn poll(&mut self, cx: &mut AppCx<'_>) -> bool {
        match &mut self.stage {
            Stage::Reading(h) => {
                if let Some(result) = h.try_take() {
                    match result {
                        Ok(loaded) => self.ready(loaded),
                        Err(e) => {
                            cx.notify_error(&e);
                            return false;
                        }
                    }
                }
            }
            Stage::Inserting(h, warnings) => {
                if let Some(result) = h.try_take() {
                    let warnings = std::mem::take(warnings);
                    self.stage = Stage::Done;
                    match result {
                        Ok(plan) => {
                            let label = plan.label.clone();
                            let target = cx.doc_tab().document.active_component();
                            cx.apply_document(label, move |doc| {
                                plan.apply(doc, target).map(|_| ()).map_err(|e| match e {
                                    ImportPrepError::Command(c) => c,
                                    other => amg_doc::CommandError::Invalid(other.to_string()),
                                })
                            });
                            if !warnings.is_empty() {
                                cx.notify(Notification::warning(
                                    "Imported with warnings",
                                    warnings.join("\n"),
                                ));
                            }
                        }
                        Err(e) => cx.notify_error(&e),
                    }
                    return false;
                }
            }
            Stage::Ready(_) => {}
            Stage::Done => return false,
        }
        true
    }

    fn file_title(&self) -> String {
        self.path.as_deref().map(file_name).unwrap_or_default()
    }

    /// The window of a running job: spinner, progress, Cancel.
    fn progress_ui(&self, ctx: &egui::Context, what: &str) {
        let (fraction, message) = match &self.stage {
            Stage::Reading(h) => {
                let p = h.progress();
                (p.fraction, p.message)
            }
            Stage::Inserting(h, _) => {
                let p = h.progress();
                (p.fraction, p.message)
            }
            _ => (0.0, None),
        };
        let mut cancel = false;
        egui::Window::new(brep_import_title(self.format))
            .id(egui::Id::new("amg_io_brep_import_window"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    spinner_labeled(ui, brep_import_busy(self.format));
                    ui.label(format!("{what} {}", self.file_title()));
                });
                ui.add(
                    egui::ProgressBar::new(fraction.clamp(0.0, 1.0))
                        .desired_width(300.0)
                        .text(format!("{:.0} %", fraction * 100.0)),
                );
                if let Some(m) = message {
                    ui.weak(m.as_ref());
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
        ctx.request_repaint_after(PROGRESS_REFRESH);
        if cancel {
            self.cancel();
        }
    }

    fn plan_ui(&mut self, ui: &mut egui::Ui, target_name: &str) {
        let Stage::Ready(loaded) = &self.stage else {
            return;
        };
        let BrepLoaded {
            import,
            bytes,
            summary,
            ..
        } = &**loaded;
        let scene = &import.scene;
        ui.label(format!("File: {}", self.file_title()));
        ui.label(format!(
            "Format: {} · {}",
            self.format.info().name,
            fmt_bytes(*bytes)
        ));
        ui.strong(plan_counts(summary));
        ui.separator();

        // Unit and size: STEP and IGES units always apply, the geometry is already mm.
        let unit = match import.report.declared_unit {
            Some(u) if u != LengthUnit::Millimetre => {
                format!("Unit: {} (from the file, converted to mm)", unit_name(u))
            }
            Some(u) => format!("Unit: {} (from the file)", unit_name(u)),
            None => "Unit: millimetres (the file declares none)".to_owned(),
        };
        ui.label(unit);
        if let Some(e) = summary.size_mm {
            ui.label(format!("Size: {} mm", fmt_size(e)));
            let inch = scale_to_mm(1.0, LengthUnit::Inch);
            ui.weak(format!("({} in)", fmt_size(e.map(|v| v / inch))));
        }
        ui.separator();

        // Structure.
        let has_assemblies = scene.has_assemblies();
        if has_assemblies {
            ui.label("Structure");
            ui.radio_value(
                &mut self.as_components,
                true,
                "Components (keep the assembly tree)",
            );
            ui.radio_value(
                &mut self.as_components,
                false,
                format!("Bodies in {target_name} (one feature)"),
            );
        } else {
            ui.label(format!(
                "{} into {target_name} (one feature)",
                plural(summary.bodies, "body", "bodies")
            ));
        }

        // The product tree.
        ui.separator();
        ui.label("Product tree");
        egui::ScrollArea::vertical()
            .id_salt("amg_io_brep_tree")
            .max_height(260.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                for (i, root) in scene.roots.iter().enumerate() {
                    tree_node(ui, scene, summary, root, None, &[i]);
                }
            });

        // Health and warnings (a part that is still invalid after healing is a reader warning
        // too, `IoWarning::ShapeInvalid`).
        let fixed = import.health.fixed().count();
        if fixed > 0 || !import.report.warnings.is_empty() {
            ui.separator();
        }
        if fixed > 0 {
            ui.weak(format!(
                "Healing fixed {}; every part is checked",
                plural(fixed, "part", "parts")
            ));
        }
        let warnings = &import.report.warnings;
        for w in warnings.iter().take(MAX_WARNINGS) {
            ui.colored_label(ui.visuals().warn_fg_color, format!("⚠ {}", w.message()));
        }
        if warnings.len() > MAX_WARNINGS {
            ui.weak(format!("… and {} more", warnings.len() - MAX_WARNINGS));
        }
    }
}

impl AppDialog for BrepImportDialog {
    fn title(&self) -> Cow<'static, str> {
        brep_import_title(self.format).into()
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        if !self.poll(cx) {
            return false;
        }
        match &self.stage {
            Stage::Reading(_) => {
                self.progress_ui(ctx, "Reading");
                true
            }
            Stage::Inserting(..) => {
                self.progress_ui(ctx, "Inserting");
                true
            }
            Stage::Ready(_) => {
                let target_name = {
                    let doc = &cx.doc_tab().document;
                    let design = doc.design();
                    design
                        .component(doc.active_component())
                        .map_or_else(|| "the active component".to_owned(), |c| c.name.clone())
                };
                let title = self.title();
                let action = DialogFrame::new(&title)
                    .ok_enabled(Enablement::Enabled)
                    .show(ctx, |ui| self.plan_ui(ui, &target_name));
                match action {
                    DialogAction::Ok => {
                        self.insert(cx);
                        true
                    }
                    DialogAction::Cancel => false,
                    DialogAction::None => true,
                }
            }
            Stage::Done => false,
        }
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// One row of the product tree (recursive; a group is a collapsing header, open at the top).
fn tree_node(
    ui: &mut egui::Ui,
    scene: &BrepScene,
    summary: &BrepSummary,
    node: &BrepNode,
    inherited: Option<Rgba8>,
    path: &[usize],
) {
    let color = node.color.or(inherited);
    match &node.content {
        BrepContent::Group(children) => {
            let name = node.name.as_deref().unwrap_or("(unnamed assembly)");
            let id = ui.make_persistent_id(("amg_io_brep_node", path));
            egui::collapsing_header::CollapsingState::load_with_default_open(
                ui.ctx(),
                id,
                path.len() <= 2,
            )
            .show_header(ui, |ui| {
                ui.label(format!(
                    "▣ {name} ({})",
                    plural(children.len(), "item", "items")
                ));
            })
            .body(|ui| {
                let mut child = path.to_vec();
                for (i, c) in children.iter().take(MAX_ROWS_PER_GROUP).enumerate() {
                    child.push(i);
                    tree_node(ui, scene, summary, c, color, &child);
                    child.pop();
                }
                if children.len() > MAX_ROWS_PER_GROUP {
                    ui.weak(format!(
                        "… and {} more",
                        children.len() - MAX_ROWS_PER_GROUP
                    ));
                }
            });
        }
        BrepContent::Shape(o) => {
            let Some(obj) = scene.objects.get(*o as usize) else {
                return;
            };
            let color = color.or(obj.color);
            let name = node
                .name
                .as_deref()
                .or(obj.name.as_deref())
                .unwrap_or("(unnamed part)");
            let part = obj
                .name
                .as_deref()
                .filter(|p| Some(*p) != node.name.as_deref())
                .map(|p| format!(" · part {p}"))
                .unwrap_or_default();
            let faces = summary.part_faces.get(*o as usize).copied().unwrap_or(0);
            let solids = summary.part_solids.get(*o as usize).copied().unwrap_or(0);
            ui.horizontal(|ui| {
                swatch(ui, color);
                let what = if solids == 0 { "no solid, " } else { "" };
                ui.label(format!(
                    "{name}{part} ({what}{})",
                    plural(faces as usize, "face", "faces")
                ));
            });
        }
    }
}

/// A small colour square (a hollow one for "no colour").
fn swatch(ui: &mut egui::Ui, color: Option<Rgba8>) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
    match color {
        Some(Rgba8([r, g, b, _])) => {
            ui.painter()
                .rect_filled(rect, 2.0, egui::Color32::from_rgb(r, g, b));
        }
        None => {
            ui.painter().rect_stroke(
                rect,
                2.0,
                egui::Stroke::new(1.0, ui.visuals().weak_text_color()),
                egui::StrokeKind::Inside,
            );
        }
    }
}

/// "5 bodies · 2 parts · 1 assembly · 42 faces".
pub fn plan_counts(s: &BrepSummary) -> String {
    let mut t = format!(
        "{} · {}",
        plural(s.bodies, "body", "bodies"),
        plural(s.parts, "part", "parts")
    );
    if s.assemblies > 0 {
        t.push_str(&format!(
            " · {}",
            plural(s.assemblies, "assembly", "assemblies")
        ));
    }
    t.push_str(&format!(
        " · {}",
        plural(
            usize::try_from(s.faces).unwrap_or(usize::MAX),
            "face",
            "faces"
        )
    ));
    t
}

fn plural(n: usize, one: &str, many: &str) -> String {
    if n == 1 {
        format!("1 {one}")
    } else {
        format!("{n} {many}")
    }
}

fn fmt_bytes(b: u64) -> String {
    #[allow(clippy::cast_precision_loss, reason = "display only")]
    let f = b as f64;
    if b >= 1 << 20 {
        format!("{:.1} MB", f / f64::from(1u32 << 20))
    } else if b >= 1 << 10 {
        format!("{:.0} KB", f / 1024.0)
    } else {
        format!("{b} bytes")
    }
}

fn file_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

/// The toast lines of an import: the reader's warnings and the parts that are not valid.
fn warning_lines(import: &BrepImport) -> Vec<String> {
    let mut v: Vec<String> = import
        .report
        .warnings
        .iter()
        .map(amg_io::IoWarning::message)
        .collect();
    v.truncate(MAX_WARNINGS);
    v
}

/// The read job: the B-rep scene with its health report, the source hash, the summary.
/// Progress: the read (parse, transfer, healing, check) takes 90 %, the hash 5 %, the summary
/// the rest.
fn read_brep(path: &Path, format: Format, ctx: &JobCtx) -> Result<BrepLoaded, IoJobError> {
    let bytes = std::fs::metadata(path)
        .map_err(|source| IoError::Read {
            path: path.to_owned(),
            source,
        })?
        .len();
    let import = match format {
        Format::Step => {
            amg_io::brep::import_step_with(path, &BrepImportOptions::default(), &ctx.sub(0.0, 0.9))?
        }
        Format::Iges => {
            amg_io::brep::import_iges_with(path, &BrepImportOptions::default(), &ctx.sub(0.0, 0.9))?
        }
        _ => {
            return Err(IoError::Unsupported {
                format,
                direction: "import",
                reason: "this format cannot be read as B-rep; save the part as STEP instead",
            }
            .into());
        }
    };
    let source = ImportSource::from_path(
        path,
        format,
        import.report.declared_unit,
        &ctx.sub(0.9, 0.95),
    )?;
    ctx.progress_msg(0.95, "Measuring the parts");
    let summary = BrepSummary::of(&import.scene, ctx)?;
    ctx.progress(1.0);
    Ok(BrepLoaded {
        import,
        source,
        bytes,
        summary,
    })
}

// ---------------------------------------------------------------- File ▸ Import ▸ Import…

/// File ▸ Import ▸ Import…: the Open dialog for every importable format; the chosen file goes
/// to the mesh dialog or the STEP / IGES dialog, which opens in its place.
pub struct ImportPicker {
    rx: Receiver<Option<PathBuf>>,
}

impl std::fmt::Debug for ImportPicker {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ImportPicker").finish_non_exhaustive()
    }
}

/// The Open dialog's filters: every supported file, B-rep formats, mesh formats, then each
/// format on its own.
pub fn import_filters() -> Vec<FileFilter> {
    let formats: Vec<_> = amg_io::registry()
        .iter()
        .filter(|f| f.can_import && matches!(f.kind, GeometryKind::Mesh | GeometryKind::Brep))
        .collect();
    let exts = |kind: Option<GeometryKind>| -> Vec<String> {
        formats
            .iter()
            .filter(|f| kind.is_none_or(|k| f.kind == k))
            .flat_map(|f| f.extensions.iter().map(|e| (*e).to_owned()))
            .collect()
    };
    let mut filters = vec![FileFilter {
        name: "All supported files".to_owned(),
        extensions: exts(None),
    }];
    let cad = exts(Some(GeometryKind::Brep));
    if !cad.is_empty() {
        filters.push(FileFilter {
            name: "CAD files (STEP, IGES)".to_owned(),
            extensions: cad,
        });
    }
    filters.push(FileFilter {
        name: "Mesh files".to_owned(),
        extensions: exts(Some(GeometryKind::Mesh)),
    });
    filters.extend(formats.iter().map(|f| FileFilter {
        name: f.name.to_owned(),
        extensions: f.extensions.iter().map(|e| (*e).to_owned()).collect(),
    }));
    filters
}

impl ImportPicker {
    /// Opens the native Open dialog.
    pub fn new(cx: &mut AppCx<'_>) -> ImportPicker {
        let prefs = prefs::load();
        ImportPicker {
            rx: cx.pick_file(FileDialogRequest {
                kind: FileDialogKind::Open,
                title: "Import".to_owned(),
                filters: import_filters(),
                directory: prefs.last_dir,
                file_name: None,
            }),
        }
    }
}

/// Opens the dialog that imports `path`: the STEP / IGES dialog for a B-rep file
/// ([`brep_format`]), else the unchanged mesh dialog (which sniffs the format and reports a
/// file it cannot read).
pub fn open_import(cx: &mut AppCx<'_>, path: &Path) {
    match brep_format(path) {
        Some(format) => {
            let dialog = BrepImportDialog::for_path(cx, path, format);
            cx.open_dialog(Box::new(dialog));
        }
        None => {
            let dialog = ImportDialog::for_path(cx, path);
            cx.open_dialog(Box::new(dialog));
        }
    }
}

impl AppDialog for ImportPicker {
    fn title(&self) -> Cow<'static, str> {
        "Import".into()
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        match self.rx.try_recv() {
            Ok(Some(path)) => {
                open_import(cx, &path);
                false
            }
            Ok(None) | Err(TryRecvError::Disconnected) => false,
            Err(TryRecvError::Empty) => {
                ctx.request_repaint_after(PROGRESS_REFRESH);
                true
            }
        }
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_text() {
        let s = BrepSummary {
            bodies: 5,
            parts: 2,
            assemblies: 1,
            faces: 21,
            size_mm: None,
            part_faces: vec![3, 6],
            part_solids: vec![1, 1],
        };
        assert_eq!(
            plan_counts(&s),
            "5 bodies · 2 parts · 1 assembly · 21 faces"
        );
        let one = BrepSummary {
            bodies: 1,
            parts: 1,
            assemblies: 0,
            faces: 6,
            ..s
        };
        assert_eq!(plan_counts(&one), "1 body · 1 part · 6 faces");
    }

    #[test]
    fn bytes_text() {
        assert_eq!(fmt_bytes(512), "512 bytes");
        assert_eq!(fmt_bytes(15_386), "15 KB");
        assert_eq!(fmt_bytes(4_070_145), "3.9 MB");
    }

    #[test]
    fn brep_extensions_route_to_the_brep_dialog_and_mesh_ones_do_not() {
        let dir = std::env::temp_dir().join(format!("amg-io21-route-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let step = "ISO-10303-21;\nHEADER;\nENDSEC;\n";
        let write = |name: &str, text: &str| {
            let p = dir.join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        assert_eq!(brep_format(&write("a.step", step)), Some(Format::Step));
        assert_eq!(brep_format(&write("a.STP", step)), Some(Format::Step));
        assert_eq!(brep_format(&write("a.igs", "x")), Some(Format::Iges));
        // No known extension: the content decides.
        assert_eq!(brep_format(&write("a.txt", step)), Some(Format::Step));
        assert_eq!(brep_format(&write("b.txt", "hello")), None);
        // A mesh extension stays a mesh even with STEP content (the mesh path is unchanged).
        assert_eq!(brep_format(&write("a.stl", step)), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn filters_list_step_with_the_brep_feature() {
        let f = import_filters();
        assert_eq!(f[0].name, "All supported files");
        assert!(f[0].extensions.iter().any(|e| e == "stl"));
        assert!(f[0].extensions.iter().any(|e| e == "step"));
        assert!(f[0].extensions.iter().any(|e| e == "stp"));
        assert!(f.iter().any(|f| f.name == "Mesh files"));
        // IGES (IO-07) is listed with STEP, in "all supported" and in the CAD filter.
        assert!(f[0].extensions.iter().any(|e| e == "igs"));
        assert!(f[0].extensions.iter().any(|e| e == "iges"));
        let cad = f
            .iter()
            .find(|f| f.name == "CAD files (STEP, IGES)")
            .unwrap();
        assert_eq!(cad.extensions, ["step", "stp", "iges", "igs"]);
        assert!(f.iter().any(|f| f.name == "IGES"));
    }

    #[test]
    fn titles_follow_the_format() {
        assert_eq!(brep_import_title(Format::Step), BREP_IMPORT_TITLE);
        assert_eq!(brep_import_title(Format::Iges), IGES_IMPORT_TITLE);
        assert_eq!(brep_import_busy(Format::Iges), IGES_IMPORT_BUSY);
    }
}
