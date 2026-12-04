//! The New Study and Study Materials dialogs.

use std::borrow::Cow;
use std::sync::Arc;

use amg_doc::{BodyGeom, BodyId, Command, EntityRef, ExtKey};
use amg_features::sim::{Study, StudyType, new_study_command, studies};
use amg_materials::{LibrarySet, Material, MaterialId};

use super::layer::SimLayer;
use super::{body_name, current_study, type_label};
use crate::app::{AppCx, CommitBatch};
use crate::command::Enablement;
use crate::dialog::AppDialog;
use crate::widgets::{ChoiceField, DialogAction, DialogFrame};

/// The study types the New Study dialog offers now (the rest come with later work packages).
pub const OFFERED_TYPES: [StudyType; 2] = [StudyType::Static, StudyType::Modal];

/// New Study: type, name and bodies. OK adds the study (one undo entry) and makes it active.
#[derive(Debug)]
pub struct NewStudyDialog {
    /// The study type.
    pub kind: StudyType,
    /// The name; follows the type until the user edits it.
    pub name: String,
    name_edited: bool,
    /// Analysable visible bodies: (body, name, in the study).
    pub bodies: Vec<(BodyId, String, bool)>,
    number: usize,
}

fn default_name(n: usize, kind: StudyType) -> String {
    format!("Study {n} - {}", type_label(kind))
}

impl NewStudyDialog {
    /// The dialog for the document behind `cx`: every visible solid or mesh body ticked, or
    /// only the selected ones if bodies are selected.
    pub fn new(cx: &mut AppCx<'_>) -> NewStudyDialog {
        let selected: Vec<BodyId> = cx
            .selection()
            .items()
            .iter()
            .filter_map(|i| match &i.entity {
                EntityRef::Body(b) => Some(*b),
                _ => i.target.body(),
            })
            .collect();
        let env = cx.env();
        let mut bodies: Vec<(BodyId, String, bool)> = env
            .evaluated
            .bodies()
            .filter(|(id, b)| {
                env.design.body_props(*id).visible
                    && matches!(b.geom, BodyGeom::Solid(_) | BodyGeom::Mesh(_))
            })
            .map(|(id, _)| (id, body_name(env.design, id), true))
            .collect();
        bodies.sort_by_key(|b| b.0);
        if bodies.iter().any(|b| selected.contains(&b.0)) {
            for b in &mut bodies {
                b.2 = selected.contains(&b.0);
            }
        }
        let number = studies(env.design).len() + 1;
        NewStudyDialog {
            kind: StudyType::Static,
            name: default_name(number, StudyType::Static),
            name_edited: false,
            bodies,
            number,
        }
    }

    /// The study the dialog describes (`bodies` empty when every body is ticked: the study then
    /// follows the visible bodies, as Fusion does).
    pub fn study(&self) -> Study {
        let mut s = Study::new(self.name.trim(), self.kind);
        if self.bodies.iter().any(|b| !b.2) {
            s.bodies = self.bodies.iter().filter(|b| b.2).map(|b| b.0).collect();
        }
        s
    }

    fn ok(&self) -> Enablement {
        if self.name.trim().is_empty() {
            Enablement::disabled("Enter a name")
        } else if !self.bodies.iter().any(|b| b.2) {
            Enablement::disabled("The study needs at least one solid or mesh body")
        } else {
            Enablement::Enabled
        }
    }

    fn form(&mut self, ui: &mut egui::Ui) {
        let types: Vec<(StudyType, &str)> =
            OFFERED_TYPES.iter().map(|t| (*t, type_label(*t))).collect();
        let before = self.kind;
        ChoiceField::new("Study type", &mut self.kind, &types).show(ui);
        if self.kind != before && !self.name_edited {
            self.name = default_name(self.number, self.kind);
        }
        ui.weak("Thermal, buckling, nonlinear and event studies come later.");
        ui.horizontal(|ui| {
            ui.label("Name");
            if ui.add(crate::theme::singleline(&mut self.name)).changed() {
                self.name_edited = true;
            }
        });
        ui.separator();
        ui.label("Bodies");
        if self.bodies.is_empty() {
            ui.weak("No visible solid or mesh body.");
        }
        egui::ScrollArea::vertical()
            .max_height(200.0)
            .id_salt("sim_new_study_bodies")
            .show(ui, |ui| {
                for (_, name, on) in &mut self.bodies {
                    ui.checkbox(on, name.as_str());
                }
            });
    }
}

impl AppDialog for NewStudyDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("New Study")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        let action = DialogFrame::new("New Study")
            .ok_enabled(self.ok())
            .show(ctx, |ui| self.form(ui));
        match action {
            DialogAction::Ok => {
                if self.ok() != Enablement::Enabled {
                    return true;
                }
                let s = self.study();
                let (key, cmd) = new_study_command(cx.env().design, &s);
                cx.submit(CommitBatch {
                    label: "New Study".to_owned(),
                    commands: vec![cmd],
                });
                if let Some(l) = cx.doc_layer::<SimLayer>() {
                    l.set_active(Some(key));
                }
                cx.invalidate_browser();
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

/// One body row of the Study Materials dialog.
#[derive(Clone, Debug)]
pub struct MaterialRow {
    /// The body.
    pub body: BodyId,
    /// Its name.
    pub name: String,
    /// Its model (design) material's name.
    pub model: String,
    /// The study material: `None` = same as the model.
    pub choice: Option<MaterialId>,
}

/// Study Materials: per study body, the material the study uses ("Same as Model" or another
/// one from the design or the material library). OK writes the overrides (and copies library
/// materials into the design) in one undo entry.
#[derive(Debug)]
pub struct StudyMaterialsDialog {
    key: ExtKey,
    /// The rows.
    pub rows: Vec<MaterialRow>,
    /// The materials offered: the design's, then the built-in library's (by name).
    pub offered: Vec<Arc<Material>>,
}

impl StudyMaterialsDialog {
    /// The dialog on the active study.
    ///
    /// # Errors
    /// No study, or the study has no bodies.
    pub fn new(cx: &mut AppCx<'_>) -> Result<StudyMaterialsDialog, String> {
        let (key, s) = current_study(cx).ok_or("Create a study first (New Study).")?;
        let env = cx.env();
        let bodies = s.study_bodies(env.design, env.evaluated);
        if bodies.is_empty() {
            return Err("The study has no solid or mesh bodies.".to_owned());
        }
        let rows = bodies
            .iter()
            .map(|b| MaterialRow {
                body: *b,
                name: body_name(env.design, *b),
                model: env
                    .design
                    .body_material(*b)
                    .map_or_else(|| "No material".to_owned(), |m| m.name.clone()),
                choice: s.materials.get(b).cloned(),
            })
            .collect();
        let mut offered: Vec<Arc<Material>> = env.design.materials().cloned().collect();
        offered.sort_by(|a, b| a.name.cmp(&b.name));
        let libs = LibrarySet::builtin_only();
        let mut lib: Vec<Arc<Material>> = libs
            .libraries()
            .flat_map(|l| l.materials().cloned())
            .filter(|m| !offered.iter().any(|o| o.id == m.id))
            .collect();
        lib.sort_by(|a, b| a.name.cmp(&b.name));
        offered.extend(lib);
        Ok(StudyMaterialsDialog { key, rows, offered })
    }

    fn label_of(&self, id: Option<&MaterialId>) -> String {
        match id {
            None => "Same as Model".to_owned(),
            Some(id) => self
                .offered
                .iter()
                .find(|m| m.id == *id)
                .map_or_else(|| id.as_str().to_owned(), |m| m.name.clone()),
        }
    }

    /// The commands OK submits: missing materials copied into the design, then the study.
    pub fn commands(&self, cx: &mut AppCx<'_>) -> Option<Vec<Command>> {
        let (k, mut s) = super::study_by_key(cx.env().design, &self.key)?;
        let mut cmds = Vec::new();
        s.materials.clear();
        for r in &self.rows {
            let Some(id) = &r.choice else { continue };
            if cx.env().design.material(id).is_none()
                && let Some(m) = self.offered.iter().find(|m| m.id == *id)
                && !cmds
                    .iter()
                    .any(|c| matches!(c, Command::SetMaterial { material } if material.id == *id))
            {
                cmds.push(Command::SetMaterial {
                    material: Arc::clone(m),
                });
            }
            s.materials.insert(r.body, id.clone());
        }
        cmds.push(s.command(k));
        Some(cmds)
    }
}

impl AppDialog for StudyMaterialsDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed("Study Materials")
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        let action = DialogFrame::new("Study Materials").show(ctx, |ui| {
            egui::Grid::new("sim_study_materials")
                .num_columns(3)
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Body");
                    ui.strong("Model material");
                    ui.strong("Study material");
                    ui.end_row();
                    for i in 0..self.rows.len() {
                        ui.label(&self.rows[i].name);
                        ui.label(&self.rows[i].model);
                        let current = self.label_of(self.rows[i].choice.as_ref());
                        let mut choice = self.rows[i].choice.clone();
                        egui::ComboBox::from_id_salt(("sim_study_material", i))
                            .selected_text(current)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut choice, None, "Same as Model");
                                ui.separator();
                                for m in &self.offered {
                                    ui.selectable_value(&mut choice, Some(m.id.clone()), &m.name);
                                }
                            });
                        self.rows[i].choice = choice;
                        ui.end_row();
                    }
                });
        });
        match action {
            DialogAction::Ok => {
                if let Some(commands) = self.commands(cx) {
                    cx.submit(CommitBatch {
                        label: "Study Materials".to_owned(),
                        commands,
                    });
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
