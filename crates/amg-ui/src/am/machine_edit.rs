//! Edit Machine (AM-16): build volume, bed origin and filament slots of a machine, saved as a
//! user profile. Built-in and imported profiles are never written; editing one saves a copy.
//!
//! [`MachineEditor`] holds the typed text of the fields and validates it. The New Setup machine
//! picker shows it for the selected machine, and [`EditMachineDialog`] (command
//! `am.edit_machine`) for the machine of the active setup, whose snapshot it replaces.

use std::borrow::Cow;
use std::path::PathBuf;

use amg_am::machine::{
    BedShape, MAX_EDIT_MM, Machine, MachineEdit, ProcessParams, profile_to_update,
    save_edited_profile,
};
use amg_core::Dimension;
use amg_core::glam::DVec2;
use amg_doc::ExtKey;
use amg_features::am::{PrintSetup, setups};

use super::{current_setup, settings, submit_setup};
use crate::app::AppCx;
use crate::command::Enablement;
use crate::dialog::AppDialog;
use crate::widgets::{DialogAction, DialogFrame, NumberText, ScrubLimits};

/// Title of the editor window.
pub const EDIT_MACHINE_TITLE: &str = "Edit Machine";

/// The typed text of the editable settings of one machine (lengths in mm).
#[derive(Clone, Debug, PartialEq)]
pub struct MachineFields {
    /// Bed width (x); the diameter of a round bed; unused for a shaped bed.
    pub bed_x: String,
    /// Bed depth (y) of a rectangular bed.
    pub bed_y: String,
    /// Build height (z).
    pub height: String,
    /// Plate x of the slicer origin.
    pub origin_x: String,
    /// Plate y of the slicer origin.
    pub origin_y: String,
    /// Filament slots (FFF).
    pub slots: String,
}

fn number(label: &str, text: &str) -> Result<f64, String> {
    match text.trim().parse::<f64>() {
        Ok(v) if v.is_finite() => Ok(v),
        _ => Err(format!(
            "{label}: \"{}\" is not a number (use . for decimals)",
            text.trim()
        )),
    }
}

fn size(label: &str, text: &str) -> Result<f64, String> {
    let v = number(label, text)?;
    if v <= 0.0 {
        Err(format!("{label} must be greater than 0 mm"))
    } else if v > MAX_EDIT_MM {
        Err(format!("{label} must be at most {MAX_EDIT_MM} mm"))
    } else {
        Ok(v)
    }
}

fn offset(label: &str, text: &str) -> Result<f64, String> {
    let v = number(label, text)?;
    if v.abs() > MAX_EDIT_MM {
        Err(format!("{label} must be within ±{MAX_EDIT_MM} mm"))
    } else {
        Ok(v)
    }
}

/// The editor of one machine's settings.
#[derive(Debug)]
pub struct MachineEditor {
    base: Machine,
    /// The fields, as typed.
    pub fields: MachineFields,
    /// The highest filament slot a plate item uses (the slot count cannot go below it).
    used_slots: u8,
    /// The user profile file that saving rewrites (`None`: a new copy is written).
    updates: Option<PathBuf>,
    error: Option<String>,
}

impl MachineEditor {
    /// The editor over `base`.
    pub fn new(base: Machine) -> MachineEditor {
        let e = MachineEdit::of(&base);
        let (bed_x, bed_y) = match &e.bed {
            BedShape::Rect { size } => (size.x.to_string(), size.y.to_string()),
            BedShape::Circle { diameter } => (diameter.to_string(), String::new()),
            BedShape::Polygon { .. } => (String::new(), String::new()),
        };
        let updates = settings::load()
            .machines_dir()
            .and_then(|d| profile_to_update(&base, &d));
        MachineEditor {
            fields: MachineFields {
                bed_x,
                bed_y,
                height: e.height.to_string(),
                origin_x: e.slicer_origin.x.to_string(),
                origin_y: e.slicer_origin.y.to_string(),
                slots: e.filament_slots.map(|n| n.to_string()).unwrap_or_default(),
            },
            base,
            used_slots: 0,
            updates,
            error: None,
        }
    }

    /// The machine being edited, as it was.
    pub fn base(&self) -> &Machine {
        &self.base
    }

    /// Why the last save failed.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// The machine the fields describe (key and source still those of the base).
    ///
    /// # Errors
    /// A message naming the first field that is not a number or out of range.
    pub fn machine(&self) -> Result<Machine, String> {
        let f = &self.fields;
        let bed = match &self.base.volume.bed {
            BedShape::Rect { .. } => BedShape::Rect {
                size: DVec2::new(size("Bed X", &f.bed_x)?, size("Bed Y", &f.bed_y)?),
            },
            BedShape::Circle { .. } => BedShape::Circle {
                diameter: size("Bed diameter", &f.bed_x)?,
            },
            shaped @ BedShape::Polygon { .. } => shaped.clone(),
        };
        let height = size("Height (Z)", &f.height)?;
        let slicer_origin = DVec2::new(
            offset("Origin X", &f.origin_x)?,
            offset("Origin Y", &f.origin_y)?,
        );
        let filament_slots = match &self.base.process {
            ProcessParams::Fff(p) => {
                let nozzles = u8::try_from(p.nozzle_diameters.len()).unwrap_or(u8::MAX);
                let min = nozzles.max(self.used_slots).max(1);
                let n = f.slots.trim().parse::<u8>().ok().filter(|n| *n >= min);
                Some(n.ok_or_else(|| {
                    let why = if self.used_slots > nozzles {
                        " (a plate item uses that slot)"
                    } else if nozzles > 1 {
                        " (one per nozzle)"
                    } else {
                        ""
                    };
                    format!(
                        "Filament slots must be a whole number from {min} to {}{why}",
                        u8::MAX
                    )
                })?)
            }
            _ => None,
        };
        self.base
            .edited(&MachineEdit {
                bed,
                height,
                slicer_origin,
                filament_slots,
            })
            .map_err(|e| e.to_string())
    }

    /// Saves the edited machine as a user profile and returns it; `None` if nothing changed
    /// (nothing is written).
    ///
    /// # Errors
    /// A message when a field is invalid, there is no user folder or the file cannot be
    /// written; it is also kept for [`Self::error`].
    pub fn save(&mut self) -> Result<Option<Machine>, String> {
        let result = self.machine().and_then(|edited| {
            if edited == self.base {
                return Ok(None);
            }
            let dir = settings::load()
                .machines_dir()
                .ok_or("There is no folder for user machine profiles.")?;
            save_edited_profile(&self.base, &edited, &dir)
                .map(|(m, _)| Some(m))
                .map_err(|e| e.to_string())
        });
        self.error = result.as_ref().err().cloned();
        result
    }

    fn form(&mut self, ui: &mut egui::Ui) {
        ui.label(egui::RichText::new(&self.base.name).strong());
        let row = |ui: &mut egui::Ui,
                   label: &str,
                   text: &mut String,
                   suffix: &str,
                   limits: ScrubLimits| {
            let id = ui.label(label).id;
            ui.horizontal(|ui| {
                NumberText::new(text)
                    .dimension(if suffix.is_empty() {
                        Dimension::NONE
                    } else {
                        Dimension::LENGTH
                    })
                    .limits(limits)
                    .desired_width(90.0)
                    .show(ui)
                    .labelled_by(id);
                ui.label(suffix);
            });
            ui.end_row();
        };
        let size = ScrubLimits::at_least(1.0);
        let any = ScrubLimits::default();
        let slots = ScrubLimits::range(1.0, f64::from(u8::MAX)).integer();
        let f = &mut self.fields;
        egui::Grid::new("am.edit_machine")
            .num_columns(2)
            .show(ui, |ui| {
                match &self.base.volume.bed {
                    BedShape::Rect { .. } => {
                        row(ui, "Bed X", &mut f.bed_x, "mm", size);
                        row(ui, "Bed Y", &mut f.bed_y, "mm", size);
                    }
                    BedShape::Circle { .. } => row(ui, "Bed diameter", &mut f.bed_x, "mm", size),
                    BedShape::Polygon { .. } => {}
                }
                row(ui, "Height (Z)", &mut f.height, "mm", size);
                row(ui, "Origin X", &mut f.origin_x, "mm", any);
                row(ui, "Origin Y", &mut f.origin_y, "mm", any);
                if matches!(self.base.process, ProcessParams::Fff(_)) {
                    row(ui, "Filament slots", &mut f.slots, "", slots);
                }
            });
        if matches!(self.base.volume.bed, BedShape::Polygon { .. }) {
            ui.weak("The shaped bed outline cannot be edited here.");
        }
        ui.weak("Origin: where the slicer's (0, 0) lies, from the plate's front-left corner.");
        match &self.updates {
            Some(p) => ui.weak(format!("OK updates {}", p.display())),
            None => ui.weak("OK saves a user profile copy; this profile stays unchanged."),
        };
        if let Some(e) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
    }

    /// Draws the editor window. OK is disabled, with the reason shown, while a field is invalid.
    pub(crate) fn show(&mut self, ctx: &egui::Context) -> DialogAction {
        let ok = match self.machine() {
            Ok(_) => Enablement::Enabled,
            Err(why) => Enablement::disabled(why),
        };
        DialogFrame::new(EDIT_MACHINE_TITLE)
            .ok_enabled(ok)
            .show(ctx, |ui| self.form(ui))
    }
}

/// The highest filament slot used by an item of `s`.
fn used_slots(s: &PrintSetup) -> u8 {
    s.plates
        .iter()
        .flat_map(|p| &p.items)
        .filter_map(|i| i.filament)
        .max()
        .unwrap_or(0)
}

/// Edit Machine on a print setup: OK saves the user profile and makes the setup use it (one
/// undo entry; undo restores the setup, the saved file stays).
#[derive(Debug)]
pub struct EditMachineDialog {
    key: ExtKey,
    /// The editor.
    pub editor: MachineEditor,
}

impl EditMachineDialog {
    /// The dialog on the active setup's machine.
    ///
    /// # Errors
    /// A message when there is no setup.
    pub fn new(cx: &mut AppCx<'_>) -> Result<EditMachineDialog, &'static str> {
        let Some((key, s)) = current_setup(cx) else {
            return Err("Create a print setup first (New Setup).");
        };
        let used = used_slots(&s);
        let mut editor = MachineEditor::new(s.machine);
        editor.used_slots = used;
        Ok(EditMachineDialog { key, editor })
    }

    /// Saves and applies the fields. Returns false if saving failed (the dialog stays open).
    pub fn apply(&mut self, cx: &mut AppCx<'_>) -> bool {
        let machine = match self.editor.save() {
            Ok(Some(m)) => m,
            Ok(None) => return true,
            Err(_) => return false,
        };
        let found = setups(cx.env().design)
            .into_iter()
            .find(|(k, _)| *k == self.key);
        if let Some((key, Ok(mut s))) = found {
            s.machine = machine;
            submit_setup(cx, EDIT_MACHINE_TITLE, key, &s);
        }
        true
    }
}

impl AppDialog for EditMachineDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed(EDIT_MACHINE_TITLE)
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        match self.editor.show(ctx) {
            DialogAction::Ok => !self.apply(cx),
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
