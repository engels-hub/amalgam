//! The dialogs of the surface analyses (S05 §6, INS-05): Draft Analysis, Curvature Map Analysis
//! and Accessibility Analysis, one tool for the three kinds ([`AnalysisTool`]).
//!
//! - **Bodies:** picked in the view or the browser, or preselected; with none, every mesh and
//!   solid body.
//! - **Draft:** direction (X / Y / Z or the current view direction) with Flip, the required
//!   draft angle θ and the gradient range. **Accessibility:** the direction the part is seen
//!   or reached from, with Flip. **Curvature:** the type (mean, Gaussian, minimum, maximum),
//!   an automatic or typed colour range, gradient or bands.
//! - The analysis shows live while the dialog is open (the [`FieldLayer`] preview, which stands
//!   in for the analysis being edited); computations run as jobs with a spinner, progress and
//!   "Cancel analysis" in the dialog. OK adds it to the browser "Analysis" folder (or replaces
//!   the edited one); its row's context menu shows the Analysis Legend panel. Cancel drops the
//!   preview. Nothing goes into the document (analyses are view state).

use std::borrow::Cow;

use amg_core::{Dimension, Dir3};
use amg_doc::BodyId;
use amg_features::inspect::fields::CurvatureKind;

use super::analysis::{
    AnalysisKind, Axis, Direction, FieldAnalysis, FieldLayer, busy_ui, legend_ui,
};
use crate::app::CommitBatch;
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::pick::PickTarget;
use crate::select::{EntityFilter, SelItem, SelectTool};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{
    ChoiceField, DialogAction, DialogFrame, NumberField, SelectionField, flip, toggle,
};

/// The direction choices of the dialog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DirChoice {
    X,
    Y,
    Z,
    View,
}

const DIR_CHOICES: [(DirChoice, &str); 4] = [
    (DirChoice::X, "X axis"),
    (DirChoice::Y, "Y axis"),
    (DirChoice::Z, "Z axis"),
    (DirChoice::View, "View direction"),
];

const CURVATURE_CHOICES: [(CurvatureKind, &str); 4] = [
    (CurvatureKind::Mean, "Mean"),
    (CurvatureKind::Gaussian, "Gaussian"),
    (CurvatureKind::Min, "Minimum"),
    (CurvatureKind::Max, "Maximum"),
];

/// The Draft / Curvature Map / Accessibility Analysis tool.
pub struct AnalysisTool {
    kind: AnalysisKind,
    /// The analysis being edited.
    editing: Option<u32>,
    draft: FieldAnalysis,
    objects: Vec<SelItem>,
    objects_active: bool,
    picker: SelectTool,
    started: bool,
}

impl std::fmt::Debug for AnalysisTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AnalysisTool")
            .field("kind", &self.kind)
            .field("editing", &self.editing)
            .field("draft", &self.draft)
            .finish_non_exhaustive()
    }
}

fn body_item(b: BodyId) -> Option<SelItem> {
    SelItem::from_target(PickTarget::Body {
        body: b,
        instance: 0,
        sub: None,
    })
}

impl AnalysisTool {
    /// The tool for `kind`, taking the preselected bodies.
    pub fn new(kind: AnalysisKind, init: &ToolInit<'_>) -> AnalysisTool {
        let objects = init
            .preselection
            .iter()
            .filter(|i| matches!(i.target, PickTarget::Body { sub: None, .. }))
            .cloned()
            .collect();
        AnalysisTool {
            kind,
            editing: None,
            draft: FieldAnalysis::new(kind, kind.short()),
            objects,
            objects_active: true,
            picker: SelectTool::default(),
            started: false,
        }
    }

    /// The analysis as the dialog edits it (tests and scripting).
    pub fn draft(&self) -> &FieldAnalysis {
        &self.draft
    }

    /// Mutable access to the edited analysis (tests and scripting); the bodies follow the
    /// dialog's selection field.
    pub fn draft_mut(&mut self) -> &mut FieldAnalysis {
        &mut self.draft
    }

    /// The analysis being edited, if any.
    pub fn editing(&self) -> Option<u32> {
        self.editing
    }

    fn sync_bodies(&mut self) {
        let mut bodies: Vec<BodyId> = self
            .objects
            .iter()
            .filter_map(|i| i.target.body())
            .collect();
        bodies.sort_unstable();
        bodies.dedup();
        self.draft.bodies = bodies;
    }

    fn push_preview(&mut self, cx: &mut ToolCx<'_>) {
        self.sync_bodies();
        let (editing, draft) = (self.editing, self.draft.clone());
        if let Some(l) = cx.app().doc_layer::<FieldLayer>() {
            l.set_preview(editing, draft);
        }
    }

    /// The fields of the analysis.
    fn settings_ui(&mut self, ui: &mut egui::Ui, view_dir: Option<Dir3>) {
        let a = &mut self.draft;
        if matches!(a.kind, AnalysisKind::Draft | AnalysisKind::Accessibility) {
            let mut choice = match a.direction {
                Direction::Axis(Axis::X) => DirChoice::X,
                Direction::Axis(Axis::Y) => DirChoice::Y,
                Direction::Axis(Axis::Z) => DirChoice::Z,
                Direction::Custom(_) => DirChoice::View,
            };
            let label = if a.kind == AnalysisKind::Draft {
                "Pull direction"
            } else {
                "Direction"
            };
            ui.horizontal(|ui| {
                if ChoiceField::new(label, &mut choice, &DIR_CHOICES)
                    .show(ui)
                    .changed()
                {
                    a.direction = match choice {
                        DirChoice::X => Direction::Axis(Axis::X),
                        DirChoice::Y => Direction::Axis(Axis::Y),
                        DirChoice::Z => Direction::Axis(Axis::Z),
                        DirChoice::View => match view_dir {
                            Some(d) => {
                                a.flip = false;
                                Direction::Custom(d)
                            }
                            None => a.direction,
                        },
                    };
                }
                flip(ui, "Flip", &mut a.flip);
            });
            if choice == DirChoice::View
                && ui.button("Use current view").clicked()
                && let Some(d) = view_dir
            {
                a.direction = Direction::Custom(d);
                a.flip = false;
            }
        }
        match a.kind {
            AnalysisKind::Draft => {
                egui::Grid::new("inspect_draft_settings")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label("Draft angle");
                        let mut deg = a.draft_angle.to_degrees();
                        if NumberField::new(&mut deg)
                            .dimension(Dimension::ANGLE)
                            .range(0.0..=89.0)
                            .suffix("°")
                            .show(ui)
                            .changed()
                        {
                            a.draft_angle = deg.to_radians();
                        }
                        ui.end_row();
                        ui.label("Gradient range");
                        let mut deg = a.draft_range.to_degrees();
                        if NumberField::new(&mut deg)
                            .dimension(Dimension::ANGLE)
                            .range(0.1..=90.0)
                            .suffix("°")
                            .show(ui)
                            .changed()
                        {
                            a.draft_range = deg.to_radians();
                        }
                        ui.end_row();
                    });
            }
            AnalysisKind::Curvature => {
                ChoiceField::new("Type", &mut a.curvature, &CURVATURE_CHOICES).show(ui);
                let mut auto = a.range.is_none();
                if toggle(ui, "Automatic range", &mut auto).changed() {
                    a.range = if auto { None } else { Some((-0.1, 0.1)) };
                }
                if let Some((lo, hi)) = &mut a.range {
                    egui::Grid::new("inspect_curvature_range")
                        .num_columns(2)
                        .show(ui, |ui| {
                            ui.label("Minimum");
                            NumberField::new(lo).range(-1e6..=1e6).show(ui);
                            ui.end_row();
                            ui.label("Maximum");
                            NumberField::new(hi).range(-1e6..=1e6).show(ui);
                            ui.end_row();
                        });
                }
                toggle(ui, "Bands", &mut a.banded);
            }
            AnalysisKind::Accessibility => {}
        }
    }
}

impl Tool for AnalysisTool {
    fn id(&self) -> CmdId {
        self.kind.cmd()
    }

    fn label(&self) -> Cow<'static, str> {
        if self.editing.is_some() {
            format!("Edit {}", self.kind.title()).into()
        } else {
            self.kind.title().into()
        }
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.started = true;
        let loaded = cx.app().doc_layer::<FieldLayer>().and_then(|l| {
            let id = l.take_edit()?;
            let a = l.get(id)?.clone();
            Some((id, a, l.next_name(self.kind)))
        });
        match loaded {
            Some((id, a, _)) if a.kind == self.kind => {
                self.objects = a.bodies.iter().filter_map(|b| body_item(*b)).collect();
                self.editing = Some(id);
                self.draft = a;
                self.draft.visible = true;
            }
            _ => {
                if let Some(l) = cx.app().doc_layer::<FieldLayer>() {
                    self.draft.name = l.next_name(self.kind);
                }
            }
        }
        self.push_preview(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.picker.input(ev, cx)
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if !self.started {
            self.start(cx);
        }
        self.push_preview(cx);
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let view_dir = cx.camera().map(|c| -c.camera.forward());
        let legend = cx
            .app()
            .doc_layer::<FieldLayer>()
            .and_then(|l| l.preview_legend().cloned());
        let busy = legend.as_ref().is_some_and(|l| l.busy());
        let title = self.kind.title();
        let mut cancel = false;
        let mut objects = std::mem::take(&mut self.objects);
        let action = DialogFrame::new(title)
            .ok_enabled(Enablement::Enabled)
            .busy(busy)
            .show_inside(ui, |ui| {
                SelectionField::new(
                    "Bodies",
                    &mut objects,
                    EntityFilter::BODY,
                    &mut self.objects_active,
                )
                .limits(0, None)
                .mirror(cx.selection_mut())
                .show(ui);
                if objects.is_empty() {
                    ui.weak("Nothing selected: every mesh and solid body is analysed.");
                }
                self.settings_ui(ui, view_dir);
                ui.separator();
                if let Some(l) = &legend {
                    cancel = busy_ui(ui, l);
                    legend_ui(ui, l);
                }
            });
        self.objects = objects;
        if cancel && let Some(l) = cx.app().doc_layer::<FieldLayer>() {
            l.cancel();
        }
        self.push_preview(cx);
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::BODY
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(
            format!(
                "{}: pick bodies (none = all), set the options, OK keeps it under Analysis",
                self.kind.title()
            )
            .into(),
        )
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        self.sync_bodies();
        let (editing, draft) = (self.editing, self.draft.clone());
        let app = cx.app();
        match reason {
            FinishReason::Commit => {
                if let Some(l) = app.doc_layer::<FieldLayer>() {
                    l.commit(editing, draft);
                }
                app.invalidate_browser();
            }
            _ => {
                if let Some(l) = app.doc_layer::<FieldLayer>() {
                    l.clear_preview();
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn choices_cover_every_curvature_kind() {
        for k in CurvatureKind::ALL {
            assert!(CURVATURE_CHOICES.iter().any(|(c, _)| *c == k));
        }
        assert_eq!(DIR_CHOICES.len(), 4);
    }
}
