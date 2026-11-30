//! The Manufacture dialogs: New Setup (machine picker), Add Bodies, Move/Rotate and Overhang
//! Settings (AM-12).
//!
//! They are module dialogs ([`AppDialog`]) hand-built on the framework API; UI-05's generic
//! renderer replaces them in Phase 2. Each OK submits one `CommitBatch` (one undo entry).

use std::borrow::Cow;
use std::path::PathBuf;

use amg_am::machine::{
    BedShape, LoadWarning, Machine, MachineKey, MachineLibrary, MachineSource, ProcessParams,
    Technology,
};
use amg_am::overhang::AnalysisSettings;
use amg_am::place::{Placement, ZMode};
use amg_core::Dimension;
use amg_core::glam::{DQuat, DVec2};
use amg_doc::{BodyId, ExtKey};
use amg_features::am::{ItemId, PrintSetup, next_setup_key, setups};

use super::layer::AmLayer;
use super::machine_edit::MachineEditor;
use super::{
    active_items, add_bodies, current_setup, initial_placement, mesh_of, selected_bodies, settings,
    submit_setup, targeted_items,
};
use crate::app::{AppCx, CommitBatch};
use crate::dialog::AppDialog;
use crate::widgets::{DialogAction, DialogFrame, NumberField};

/// The machine the New Setup dialog selects first: the owner's Ender-3 V3 KE KCM.
pub const DEFAULT_MACHINE: &str = "builtin:creality/ender-3-v3-ke-kcm";

/// Label of the machine picker's button that keeps a copy of a machine in the user folder.
pub const SAVE_AS_USER_PROFILE: &str = "Save as User Profile";

/// Label of the machine picker's button that edits the selected machine (AM-16).
pub const EDIT_MACHINE_SETTINGS: &str = "Edit Machine Settings…";

/// One-line description of a machine ("220 × 220 × 240 mm, FFF, 4 filament slots").
pub fn machine_summary(m: &Machine) -> String {
    let v = &m.volume;
    let bed = match &v.bed {
        BedShape::Rect { size } => format!("{} × {}", fmt_mm(size.x), fmt_mm(size.y)),
        BedShape::Circle { diameter } => format!("Ø {}", fmt_mm(*diameter)),
        BedShape::Polygon { .. } => {
            let (lo, hi) = v.bed_rect();
            format!("{} × {} (shaped)", fmt_mm(hi.x - lo.x), fmt_mm(hi.y - lo.y))
        }
    };
    let tech = match m.technology {
        Technology::Fff => "FFF",
        Technology::Msla => "MSLA",
        Technology::Sla => "SLA",
        Technology::Sls => "SLS",
        Technology::Mpbf => "metal PBF",
    };
    let extra = match &m.process {
        ProcessParams::Fff(f) if f.filament_slots > 1 => {
            format!(", {} filament slots", f.filament_slots)
        }
        ProcessParams::Resin(r) => format!(", {} × {} px", r.resolution[0], r.resolution[1]),
        _ => String::new(),
    };
    format!("{bed} × {} mm, {tech}{extra}", fmt_mm(v.height))
}

fn fmt_mm(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// The machine library: built-ins plus the user machine folder, with load warnings.
pub fn load_library() -> (MachineLibrary, Vec<LoadWarning>) {
    let mut lib = MachineLibrary::builtin();
    let warnings = match settings::load().machines_dir() {
        Some(dir) if dir.is_dir() => lib.load_user_dir(&dir),
        _ => Vec::new(),
    };
    (lib, warnings)
}

// ---- New Setup ---------------------------------------------------------------------------

/// New Setup: pick a machine from the library (built-in + user folder) and a name. Selected
/// mesh bodies are added to the new setup's plate.
pub struct NewSetupDialog {
    library: MachineLibrary,
    warnings: Vec<LoadWarning>,
    /// The selected machine.
    pub machine: MachineKey,
    /// Setup name.
    pub name: String,
    /// Bodies to add (the selection's mesh bodies when the dialog opened).
    pub bodies: Vec<BodyId>,
    saved: Option<Result<String, String>>,
    /// The machine editor, shown instead of the picker while open (AM-16).
    editor: Option<MachineEditor>,
}

impl std::fmt::Debug for NewSetupDialog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NewSetupDialog")
            .field("machine", &self.machine)
            .field("name", &self.name)
            .field("bodies", &self.bodies)
            .finish_non_exhaustive()
    }
}

impl NewSetupDialog {
    /// The dialog for the document behind `cx`.
    pub fn new(cx: &AppCx<'_>) -> NewSetupDialog {
        let (library, warnings) = load_library();
        let machine = library
            .get(&MachineKey(DEFAULT_MACHINE.to_owned()))
            .or_else(|| library.iter().next())
            .map(|m| m.key.clone())
            .unwrap_or_else(|| MachineKey(DEFAULT_MACHINE.to_owned()));
        let env = cx.env();
        let n = setups(env.design).len() + 1;
        let bodies = selected_bodies(cx)
            .into_iter()
            .filter(|b| mesh_of(env.evaluated, *b).is_some())
            .collect();
        NewSetupDialog {
            library,
            warnings,
            machine,
            name: format!("Setup {n}"),
            bodies,
            saved: None,
            editor: None,
        }
    }

    /// The machines offered, in library order.
    pub fn machines(&self) -> impl Iterator<Item = &Machine> + '_ {
        self.library.iter()
    }

    /// Problems with files of the user machine folder.
    pub fn warnings(&self) -> &[LoadWarning] {
        &self.warnings
    }

    /// Adds machines (such as imported slicer profiles) to the ones offered. Invalid ones are
    /// skipped.
    pub fn offer(&mut self, machines: impl IntoIterator<Item = Machine>) {
        for m in machines {
            let _ = self.library.insert(m);
        }
    }

    /// Copies the selected machine into the user machine folder (AM-10) and selects the copy.
    /// An existing profile file is never replaced.
    ///
    /// # Errors
    /// A message when there is no user folder or the file cannot be written.
    pub fn save_as_user_profile(&mut self) -> Result<PathBuf, String> {
        let dir = settings::load()
            .machines_dir()
            .ok_or("There is no folder for user machine profiles.")?;
        let (key, path) = self
            .library
            .save_user_new(&self.machine, &dir)
            .map_err(|e| e.to_string())?;
        self.warnings = self.library.load_user_dir(&dir);
        if self.library.get(&key).is_some() {
            self.machine = key;
        }
        Ok(path)
    }

    /// Opens the editor on the selected machine (AM-16).
    pub fn edit_machine(&mut self) {
        self.editor = self
            .library
            .get(&self.machine)
            .cloned()
            .map(MachineEditor::new);
    }

    /// The open machine editor.
    pub fn editor_mut(&mut self) -> Option<&mut MachineEditor> {
        self.editor.as_mut()
    }

    /// Draws the editor; OK saves the user profile, selects it and returns to the picker.
    fn show_editor(&mut self, ctx: &egui::Context) {
        let Some(editor) = &mut self.editor else {
            return;
        };
        match editor.show(ctx) {
            DialogAction::Ok => {
                // On an error the editor stays open and shows it.
                let Ok(saved) = editor.save() else { return };
                self.editor = None;
                if let Some(m) = saved {
                    if let MachineSource::User { path } = &m.source {
                        self.saved = Some(Ok(format!("Saved to {}", path.display())));
                    }
                    self.machine = m.key.clone();
                    self.offer([m]);
                }
            }
            DialogAction::Cancel => self.editor = None,
            DialogAction::None => {}
        }
    }

    /// The outcome of the last "Save as User Profile" click: a message, or the error.
    pub fn save_message(&self) -> Option<&Result<String, String>> {
        self.saved.as_ref()
    }

    /// Creates the setup (one undo entry) and makes it active. Returns its key.
    pub fn create(&self, cx: &mut AppCx<'_>) -> Option<ExtKey> {
        let m = self.library.get(&self.machine)?.clone();
        let name = if self.name.trim().is_empty() {
            "Setup"
        } else {
            self.name.trim()
        };
        let mut s = PrintSetup::new(name, m);
        let place = initial_placement(&s);
        let plate = s.active_plate;
        for b in &self.bodies {
            s.add_body(plate, *b, place);
        }
        let key = next_setup_key(cx.env().design);
        cx.submit(CommitBatch {
            label: "New Print Setup".to_owned(),
            commands: vec![s.add_command()],
        });
        if let Some(l) = cx.doc_layer::<AmLayer>() {
            l.set_active(Some(key.clone()));
        }
        Some(key)
    }

    fn form(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Name");
            ui.add(crate::theme::singleline(&mut self.name));
        });
        ui.label(egui::RichText::new("Machine").strong());
        egui::ScrollArea::vertical()
            .max_height(220.0)
            .show(ui, |ui| {
                for m in self.library.iter() {
                    let source = match m.key.0.split(':').next() {
                        Some("builtin") => "built-in",
                        Some("user") => "user",
                        _ => "imported",
                    };
                    ui.radio_value(
                        &mut self.machine,
                        m.key.clone(),
                        format!("{} ({source})", m.name),
                    );
                }
            });
        if let Some(m) = self.library.get(&self.machine) {
            ui.weak(machine_summary(m));
        }
        let is_user = self.machine.0.starts_with("user:");
        ui.horizontal(|ui| {
            if ui.button(EDIT_MACHINE_SETTINGS).clicked() {
                self.saved = None;
                self.edit_machine();
            }
            if ui
                .add_enabled(!is_user, egui::Button::new(SAVE_AS_USER_PROFILE))
                .on_disabled_hover_text("This is a user profile already")
                .clicked()
            {
                self.saved = Some(
                    self.save_as_user_profile()
                        .map(|p| format!("Saved to {}", p.display())),
                );
            }
        });
        match &self.saved {
            Some(Ok(message)) => {
                ui.weak(message);
            }
            Some(Err(message)) => {
                ui.colored_label(ui.visuals().error_fg_color, message);
            }
            None => {}
        }
        for w in &self.warnings {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!("{}: {}", w.file.display(), w.message),
            );
        }
        if !self.bodies.is_empty() {
            ui.weak(format!(
                "{} selected mesh bod{} will be added to the plate.",
                self.bodies.len(),
                if self.bodies.len() == 1 { "y" } else { "ies" }
            ));
        }
    }
}

impl AppDialog for NewSetupDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("New Print Setup")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        if self.editor.is_some() {
            self.show_editor(ctx);
            return true;
        }
        let action = DialogFrame::new("New Print Setup").show(ctx, |ui| self.form(ui));
        match action {
            DialogAction::Ok => {
                self.create(cx);
                false
            }
            DialogAction::Cancel => false,
            DialogAction::None => true,
        }
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---- Add Bodies --------------------------------------------------------------------------

/// Add Bodies without a selection: tick the mesh bodies to put on the active plate.
#[derive(Debug)]
pub struct AddBodiesDialog {
    key: ExtKey,
    /// Candidate bodies (mesh bodies not on the plate) and whether each is ticked.
    pub bodies: Vec<(BodyId, String, bool)>,
}

impl AddBodiesDialog {
    /// The dialog for setup `key`.
    pub fn new(cx: &AppCx<'_>, key: ExtKey, s: &PrintSetup) -> AddBodiesDialog {
        let env = cx.env();
        let on_plate: Vec<BodyId> = active_items(s).iter().map(|i| i.body).collect();
        let bodies = env
            .evaluated
            .bodies()
            .filter(|(id, _)| !on_plate.contains(id) && mesh_of(env.evaluated, *id).is_some())
            .map(|(id, _)| {
                let name = env
                    .design
                    .body_props(id)
                    .name
                    .clone()
                    .unwrap_or_else(|| format!("Body {}.{}", id.origin.0, id.slot));
                (id, name, false)
            })
            .collect();
        AddBodiesDialog { key, bodies }
    }
}

impl AppDialog for AddBodiesDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("Add Bodies")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        let any = self.bodies.iter().any(|b| b.2);
        let action = DialogFrame::new("Add Bodies")
            .ok_enabled(if any {
                crate::command::Enablement::Enabled
            } else {
                crate::command::Enablement::disabled("Tick at least one body")
            })
            .show(ctx, |ui| {
                if self.bodies.is_empty() {
                    ui.weak("Every mesh body is already on the plate.");
                }
                for (_, name, on) in &mut self.bodies {
                    ui.checkbox(on, name.as_str());
                }
            });
        match action {
            DialogAction::Ok => {
                let picked: Vec<BodyId> = self.bodies.iter().filter(|b| b.2).map(|b| b.0).collect();
                if let Some((k, s)) = current_setup(cx)
                    && k == self.key
                {
                    add_bodies(cx, k, s, &picked);
                }
                false
            }
            DialogAction::Cancel => false,
            DialogAction::None => true,
        }
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---- Move/Rotate -------------------------------------------------------------------------

/// The numeric fields of Move/Rotate. Position is absolute (the footprint centre on the
/// plate); rotations are applied to the item's current rotation in the order tilt Y, tilt X,
/// then rotate Z (all about plate axes), so rotate Z alone spins the item in place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoveRotateFields {
    /// Footprint centre x, mm.
    pub x: f64,
    /// Footprint centre y, mm.
    pub y: f64,
    /// Lowest point above the plate (on-plate items) or the fixed z offset, mm.
    pub z: f64,
    /// Spin about the build axis, degrees.
    pub rotate_z: f64,
    /// Tilt about plate X, degrees.
    pub tilt_x: f64,
    /// Tilt about plate Y, degrees.
    pub tilt_y: f64,
}

/// Move/Rotate: numeric placement of one item with a live preview in the plate scene.
#[derive(Debug)]
pub struct MoveRotateDialog {
    key: ExtKey,
    item: ItemId,
    base: Placement,
    /// The fields.
    pub fields: MoveRotateFields,
}

impl MoveRotateDialog {
    /// The dialog on the selected item, or the only item of the plate.
    ///
    /// # Errors
    /// A message when there is no setup or no single item to work on.
    pub fn new(cx: &mut AppCx<'_>) -> Result<MoveRotateDialog, &'static str> {
        let Some((key, s)) = current_setup(cx) else {
            return Err("Create a print setup first (New Setup).");
        };
        let ids = targeted_items(cx, &s, false);
        let item = match (ids.as_slice(), active_items(&s)) {
            ([one], _) => *one,
            ([], [only]) => only.id,
            ([], _) => return Err("Select the item to move (one item)."),
            _ => return Err("Select one item: Move/Rotate works on one item at a time."),
        };
        let base = active_items(&s)
            .iter()
            .find(|i| i.id == item)
            .map(|i| i.placement)
            .ok_or("The item is not on the active plate.")?;
        let z = match base.z {
            ZMode::OnPlate { elevation } => elevation,
            ZMode::Fixed { z } => z,
        };
        Ok(MoveRotateDialog {
            key,
            item,
            base,
            fields: MoveRotateFields {
                x: base.xy.x,
                y: base.xy.y,
                z,
                rotate_z: 0.0,
                tilt_x: 0.0,
                tilt_y: 0.0,
            },
        })
    }

    /// The item being placed.
    pub fn item(&self) -> ItemId {
        self.item
    }

    /// The placement the fields describe.
    pub fn placement(&self) -> Placement {
        let f = &self.fields;
        let r = DQuat::from_rotation_z(f.rotate_z.to_radians())
            * DQuat::from_rotation_x(f.tilt_x.to_radians())
            * DQuat::from_rotation_y(f.tilt_y.to_radians())
            * self.base.rotation;
        let z = match self.base.z {
            ZMode::OnPlate { .. } => ZMode::OnPlate {
                elevation: f.z.max(0.0),
            },
            ZMode::Fixed { .. } => ZMode::Fixed { z: f.z },
        };
        Placement {
            rotation: r,
            xy: DVec2::new(f.x, f.y),
            z,
        }
        .normalized()
    }

    fn set_preview(&self, cx: &mut AppCx<'_>, on: bool) {
        let p = self.placement();
        if let Some(l) = cx.doc_layer::<AmLayer>() {
            l.preview = on.then_some((self.item, p));
        }
    }

    /// Applies the fields (one undo entry).
    pub fn apply(&self, cx: &mut AppCx<'_>) {
        self.set_preview(cx, false);
        let Some((k, mut s)) = current_setup(cx) else {
            return;
        };
        if k != self.key {
            return;
        }
        let p = self.placement();
        match s.item_mut(self.item) {
            Some(it) if it.placement != p => it.placement = p,
            _ => return,
        }
        submit_setup(cx, "Move/Rotate", k, &s);
    }

    fn form(&mut self, ui: &mut egui::Ui) {
        let row = |ui: &mut egui::Ui, label: &str, v: &mut f64, suffix: &str| {
            let dim = if suffix == "°" {
                Dimension::ANGLE
            } else {
                Dimension::LENGTH
            };
            ui.horizontal(|ui| {
                ui.label(label);
                NumberField::new(v).dimension(dim).suffix(suffix).show(ui);
            });
        };
        ui.label(egui::RichText::new("Position (footprint centre)").strong());
        row(ui, "X", &mut self.fields.x, " mm");
        row(ui, "Y", &mut self.fields.y, " mm");
        let zl = match self.base.z {
            ZMode::OnPlate { .. } => "Elevation",
            ZMode::Fixed { .. } => "Z",
        };
        row(ui, zl, &mut self.fields.z, " mm");
        ui.label(egui::RichText::new("Rotation (from the current one)").strong());
        row(ui, "Rotate Z", &mut self.fields.rotate_z, "°");
        row(ui, "Tilt X", &mut self.fields.tilt_x, "°");
        row(ui, "Tilt Y", &mut self.fields.tilt_y, "°");
    }
}

impl AppDialog for MoveRotateDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("Move/Rotate")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        let action = DialogFrame::new("Move/Rotate").show(ctx, |ui| self.form(ui));
        match action {
            DialogAction::Ok => {
                self.apply(cx);
                false
            }
            DialogAction::Cancel => {
                self.set_preview(cx, false);
                false
            }
            DialogAction::None => {
                self.set_preview(cx, true);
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

// ---- Overhang Settings (AM-12) ------------------------------------------------------------

/// The fields of [`OverhangSettingsDialog`] (degrees and mm, as shown).
#[derive(Clone, Debug, PartialEq)]
pub struct OverhangFields {
    /// Critical overhang angle α from the horizontal, degrees, (0, 90].
    pub critical_deg: f64,
    /// Use the machine's contact tolerance.
    pub auto_tolerance: bool,
    /// Contact tolerance, mm (used when not automatic).
    pub tolerance: f64,
    /// Support-estimate cell, mm.
    pub support_cell: f64,
    /// Ray budget of the fine estimate.
    pub max_rays: u32,
}

/// Overhang Settings: α, contact tolerance and the support-estimate resolution of the active
/// setup, with a live preview (colours at once, coarse metrics while editing, fine on hold);
/// OK is one undo entry.
#[derive(Debug)]
pub struct OverhangSettingsDialog {
    key: ExtKey,
    machine_tolerance: f64,
    /// The fields.
    pub fields: OverhangFields,
}

impl OverhangSettingsDialog {
    /// The dialog on the active setup.
    ///
    /// # Errors
    /// A message when there is no setup.
    pub fn new(cx: &mut AppCx<'_>) -> Result<OverhangSettingsDialog, &'static str> {
        let Some((key, s)) = current_setup(cx) else {
            return Err("Create a print setup first (New Setup).");
        };
        let base = s.settings.clone();
        let machine_tolerance = s.machine.default_contact_tolerance();
        Ok(OverhangSettingsDialog {
            key,
            fields: OverhangFields {
                critical_deg: base.critical_angle.to_degrees(),
                auto_tolerance: base.contact_tolerance.is_none(),
                tolerance: base.contact_tolerance.unwrap_or(machine_tolerance),
                support_cell: base.support_cell,
                max_rays: base.max_rays,
            },
            machine_tolerance,
        })
    }

    /// The settings the fields describe (clamped to valid values).
    pub fn settings(&self) -> AnalysisSettings {
        let f = &self.fields;
        AnalysisSettings {
            critical_angle: f.critical_deg.clamp(0.1, 90.0).to_radians(),
            contact_tolerance: (!f.auto_tolerance).then_some(f.tolerance.max(0.0)),
            support_cell: f.support_cell.max(0.01),
            max_rays: f.max_rays.max(1),
        }
    }

    fn set_preview(&self, cx: &mut AppCx<'_>, on: bool) {
        let s = self.settings();
        if let Some(l) = cx.doc_layer::<AmLayer>() {
            l.settings_preview = on.then_some(s);
        }
    }

    /// Applies the fields (one undo entry).
    pub fn apply(&self, cx: &mut AppCx<'_>) {
        self.set_preview(cx, false);
        let Some((k, mut s)) = current_setup(cx) else {
            return;
        };
        if k != self.key {
            return;
        }
        let new = self.settings();
        if s.settings == new {
            return;
        }
        s.settings = new;
        submit_setup(cx, "Overhang Settings", k, &s);
    }

    fn form(&mut self, ui: &mut egui::Ui) {
        let f = &mut self.fields;
        ui.horizontal(|ui| {
            ui.label("Critical angle α");
            NumberField::new(&mut f.critical_deg)
                .dimension(Dimension::ANGLE)
                .range(0.1..=90.0)
                .suffix("°")
                .show(ui);
        });
        ui.weak(
            "Downward faces within α of the horizontal need support (45° is the usual rule;              a larger α flags more faces).",
        );
        ui.checkbox(
            &mut f.auto_tolerance,
            format!(
                "Machine contact tolerance ({:.3} mm)",
                self.machine_tolerance
            ),
        );
        ui.add_enabled_ui(!f.auto_tolerance, |ui| {
            ui.horizontal(|ui| {
                ui.label("Contact tolerance");
                NumberField::new(&mut f.tolerance)
                    .dimension(Dimension::LENGTH)
                    .range(0.0..=10.0)
                    .suffix(" mm")
                    .show(ui);
            });
        });
        ui.horizontal(|ui| {
            ui.label("Support cell");
            NumberField::new(&mut f.support_cell)
                .dimension(Dimension::LENGTH)
                .range(0.01..=10.0)
                .suffix(" mm")
                .show(ui);
        });
        ui.horizontal(|ui| {
            ui.label("Max rays");
            NumberField::new(&mut f.max_rays)
                .range(1..=4_194_304)
                .show(ui);
        });
    }
}

impl AppDialog for OverhangSettingsDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("Overhang Settings")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        let action = DialogFrame::new("Overhang Settings").show(ctx, |ui| self.form(ui));
        match action {
            DialogAction::Ok => {
                self.apply(cx);
                false
            }
            DialogAction::Cancel => {
                self.set_preview(cx, false);
                false
            }
            DialogAction::None => {
                self.set_preview(cx, true);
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
    fn summaries_of_the_built_in_machines() {
        let lib = MachineLibrary::builtin();
        let kcm = lib
            .get(&MachineKey(DEFAULT_MACHINE.to_owned()))
            .map(machine_summary);
        assert_eq!(
            kcm.as_deref(),
            Some("220 × 220 × 240 mm, FFF, 4 filament slots")
        );
        for m in lib.iter() {
            assert!(!machine_summary(m).is_empty());
        }
        assert_eq!(fmt_mm(143.43), "143.43");
        assert_eq!(fmt_mm(220.0), "220");
    }
}
