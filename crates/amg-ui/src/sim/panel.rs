//! The Study panel: the study and load-case switchers, status, the FEM-01 pre-check findings
//! and the glyph job's spinner.

use amg_doc::ExtKey;
use amg_features::sim::{StudyStatus, studies};
use amg_fem::FemDiagnostic;
use amg_fem::Severity;

use super::browser::status_text;
use super::layer::SimLayer;
use super::{NEW_LOAD_CASE, NEW_STUDY, case_index, current_study, submit_study, type_label};
use crate::app::AppCx;
use crate::panel::Panel;

/// The Study panel (see the module docs).
#[derive(Debug, Default)]
pub struct StudyPanel {
    /// The study the cached status and findings belong to.
    cached_for: Option<ExtKey>,
    dirty: bool,
    status: Option<StudyStatus>,
    findings: Vec<FemDiagnostic>,
}

pub(crate) fn create() -> Box<dyn Panel> {
    Box::new(StudyPanel {
        dirty: true,
        ..StudyPanel::default()
    })
}

fn severity_color(ui: &egui::Ui, s: Severity) -> egui::Color32 {
    match s {
        Severity::Error => ui.visuals().error_fg_color,
        Severity::Warning => ui.visuals().warn_fg_color,
        _ => ui.visuals().weak_text_color(),
    }
}

impl Panel for StudyPanel {
    fn on_doc_events(&mut self, events: &[amg_doc::DocEvent], _env: &crate::app::CmdEnv<'_>) {
        if !events.is_empty() {
            self.dirty = true;
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let Some((key, s)) = current_study(cx) else {
            ui.weak("No study yet.");
            if ui.button("New Study…").clicked() {
                cx.run_command(NEW_STUDY);
            }
            return;
        };
        // Study switcher.
        let all: Vec<(ExtKey, String)> = studies(cx.env().design)
            .into_iter()
            .filter_map(|(k, s)| s.ok().map(|s| (k, s.name)))
            .collect();
        let mut chosen = key.clone();
        egui::ComboBox::from_label("Study")
            .selected_text(&s.name)
            .show_ui(ui, |ui| {
                for (k, name) in &all {
                    ui.selectable_value(&mut chosen, k.clone(), name);
                }
            });
        if chosen != key {
            if let Some(l) = cx.doc_layer::<SimLayer>() {
                l.set_active(Some(chosen));
            }
            cx.invalidate_browser();
            self.dirty = true;
            return;
        }
        ui.weak(type_label(s.kind));

        // Load-case switcher.
        let layer = cx.doc_layer::<SimLayer>().map(|l| &*l);
        let active = case_index(layer, &key, &s);
        let mut case = active;
        ui.horizontal(|ui| {
            egui::ComboBox::from_label("Load case")
                .selected_text(s.cases.get(active).map_or("", |c| c.name.as_str()))
                .show_ui(ui, |ui| {
                    for (i, c) in s.cases.iter().enumerate() {
                        ui.selectable_value(&mut case, i, &c.name);
                    }
                });
        });
        ui.horizontal(|ui| {
            if ui
                .button("New Case")
                .on_hover_text("New load case (a copy of the active one)")
                .clicked()
            {
                cx.run_command(NEW_LOAD_CASE);
            }
            if ui
                .add_enabled(s.cases.len() > 1, egui::Button::new("Delete Case"))
                .on_hover_text("Delete the active load case")
                .on_disabled_hover_text("A study keeps at least one load case")
                .clicked()
            {
                let mut s2 = s.clone();
                s2.cases.remove(active);
                submit_study(cx, "Delete Load Case", key.clone(), &s2);
                case = active.saturating_sub(1);
            }
        });
        if case != active {
            if let Some(l) = cx.doc_layer::<SimLayer>() {
                l.set_case(&key, case);
            }
            cx.invalidate_browser();
        }
        if let Some(c) = s.cases.get(active) {
            let n_c = c.constraints.iter().filter(|x| !x.suppressed).count();
            let n_l = c.loads.iter().filter(|x| !x.suppressed).count();
            ui.weak(format!("{n_c} constraint(s), {n_l} load(s) active"));
        }
        ui.separator();

        // Status and pre-check (recomputed on document events and study switches).
        if self.dirty || self.cached_for.as_ref() != Some(&key) {
            let env = cx.env();
            self.status = Some(s.status(env.design, env.evaluated));
            self.findings = s.precheck(env.design, env.evaluated);
            self.cached_for = Some(key.clone());
            self.dirty = false;
        }
        if let Some(st) = &self.status {
            let text = status_text(st);
            if matches!(st, StudyStatus::OutOfDate) {
                ui.colored_label(ui.visuals().warn_fg_color, format!("Status: {text}"));
            } else {
                ui.label(format!("Status: {text}"));
            }
        }
        if self.findings.is_empty() {
            ui.weak("Pre-check: ready to solve.");
        } else {
            ui.label("Pre-check:");
            for f in &self.findings {
                ui.colored_label(severity_color(ui, f.severity), format!("• {}", f.message));
            }
        }
        if let Some(l) = cx.doc_layer::<SimLayer>() {
            if l.busy() {
                crate::busy::busy_label(ui, "Updating glyphs…");
            } else if let Some(e) = l.error() {
                ui.colored_label(ui.visuals().warn_fg_color, format!("Glyphs: {e}"));
            }
        }
    }
}
