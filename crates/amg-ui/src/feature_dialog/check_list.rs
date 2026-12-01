//! A dialog's check list (S04 SOL-14, [`CheckListRegistration`]): Boundary Fill's cells.
//!
//! The items are listed in a job (they come from kernel operations) whenever one of the
//! registration's input fields changes; a newer listing cancels the one in flight. The list
//! is drawn in place of the registration's storage field: a check box per item, hovering a row
//! highlights its outline in the viewport. Checked items are drawn bright, the others thin and
//! dashed, all through the model (x-ray), while the dialog is open.

use amg_core::Cancelled;
use amg_doc::FeatureId;
use amg_features::dialog::{CheckItem, CheckListRegistration, FieldKey, FieldValues};
use amg_jobs::{JobError, JobHandle, SpawnOptions};

use crate::app::CmdEnv;

/// Checked items, linear RGBA.
const CHECKED_COLOR: [f32; 4] = [0.10, 0.55, 1.0, 1.0];
/// Unchecked items.
const UNCHECKED_COLOR: [f32; 4] = [0.55, 0.58, 0.62, 0.9];
/// The row under the pointer.
const HOVER_COLOR: [f32; 4] = [1.0, 0.55, 0.05, 1.0];

type Listing = Result<Vec<CheckItem>, String>;

/// The state of one dialog's check list.
pub(crate) struct CheckListState {
    reg: &'static CheckListRegistration,
    /// The input values the items are (being) listed for.
    inputs: Option<FieldValues>,
    job: Option<JobHandle<Listing, Cancelled>>,
    items: Option<Listing>,
    hovered: Option<usize>,
}

impl std::fmt::Debug for CheckListState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CheckListState")
            .field("kind", &self.reg.kind)
            .field("listing", &self.job.is_some())
            .finish_non_exhaustive()
    }
}

impl CheckListState {
    /// The check list of feature kind `kind`, if it registers one.
    pub(crate) fn new(kind: &str) -> Option<CheckListState> {
        amg_features::dialog::check_list(kind).map(|reg| CheckListState {
            reg,
            inputs: None,
            job: None,
            items: None,
            hovered: None,
        })
    }

    /// The storage field the list is drawn in place of.
    pub(crate) fn field(&self) -> FieldKey {
        FieldKey(self.reg.field)
    }

    fn inputs_of(&self, values: &FieldValues) -> FieldValues {
        FieldValues(
            values
                .0
                .iter()
                .filter(|(k, _)| self.reg.inputs.contains(&k.0))
                .map(|(k, v)| (*k, v.clone()))
                .collect(),
        )
    }

    /// Once per frame: starts a listing when the inputs changed, collects a finished one.
    /// True when the items changed.
    pub(crate) fn update(
        &mut self,
        env: &CmdEnv<'_>,
        values: &FieldValues,
        editing: Option<FeatureId>,
    ) -> bool {
        let inputs = self.inputs_of(values);
        if self.inputs.as_ref() != Some(&inputs) {
            if let Some(h) = self.job.take() {
                h.cancel();
            }
            let reg = self.reg;
            let design = env.design.clone();
            let eval = std::sync::Arc::clone(env.evaluated);
            let context = env.active_component;
            let v = values.clone();
            self.job = Some(env.jobs.spawn_fn(
                format!("List {}", reg.title.to_lowercase()),
                SpawnOptions::default(),
                move |job| {
                    job.checkpoint()?;
                    Ok::<_, Cancelled>((reg.items)(&v, &design, &eval, context, editing, job))
                },
            ));
            self.inputs = Some(inputs);
        }
        let Some(h) = &mut self.job else {
            return false;
        };
        let Some(r) = h.try_take() else {
            return false;
        };
        self.job = None;
        match r {
            Ok(items) => self.items = Some(items),
            Err(JobError::Cancelled) => return false,
            Err(e) => self.items = Some(Err(e.to_string())),
        }
        self.hovered = None;
        true
    }

    /// The listed items (`None` before the first listing or after a failed one).
    pub(crate) fn items(&self) -> Option<&[CheckItem]> {
        match &self.items {
            Some(Ok(v)) => Some(v),
            _ => None,
        }
    }

    /// Whether a listing runs.
    pub(crate) fn is_listing(&self) -> bool {
        self.job.is_some()
    }

    /// Which items `values` check.
    pub(crate) fn flags(&self, values: &FieldValues) -> Vec<bool> {
        self.items()
            .map(|items| (self.reg.checked)(values, items))
            .unwrap_or_default()
    }

    /// Checks or unchecks item `index` in `values`; false without such an item.
    pub(crate) fn set(&self, values: &mut FieldValues, index: usize, on: bool) -> bool {
        match self.items() {
            Some(items) if index < items.len() => {
                (self.reg.set)(values, items, index, on);
                true
            }
            _ => false,
        }
    }

    /// OK's disabled reason: listed items, none checked.
    pub(crate) fn none_checked(&self, values: &FieldValues) -> Option<&'static str> {
        match self.items() {
            Some(items) if !items.is_empty() && !self.flags(values).contains(&true) => {
                Some(self.reg.none_checked)
            }
            _ => None,
        }
    }

    /// The list: title, then a check box per item (or the listing state).
    pub(crate) fn ui(&mut self, ui: &mut egui::Ui, values: &mut FieldValues) {
        ui.label(egui::RichText::new(self.reg.title).strong());
        if self.is_listing() {
            ui.horizontal(|ui| {
                crate::busy::spinner(ui);
                ui.label(format!("Finding {}…", self.reg.title.to_lowercase()));
            });
            return;
        }
        let items = match &self.items {
            None => return,
            Some(Err(m)) => {
                ui.colored_label(ui.visuals().error_fg_color, m.as_str());
                return;
            }
            Some(Ok(items)) => items.clone(),
        };
        if items.is_empty() {
            ui.label(format!("No {} found.", self.reg.title.to_lowercase()));
            return;
        }
        let mut flags = (self.reg.checked)(values, &items);
        let mut hovered = None;
        egui::ScrollArea::vertical()
            .id_salt(("amg_check_list", self.reg.field))
            .max_height(220.0)
            .show(ui, |ui| {
                for (i, item) in items.iter().enumerate() {
                    let Some(on) = flags.get_mut(i) else {
                        break;
                    };
                    let r = ui.checkbox(on, item.label.as_str());
                    if r.changed() {
                        (self.reg.set)(values, &items, i, *on);
                    }
                    if r.hovered() {
                        hovered = Some(i);
                    }
                }
            });
        self.hovered = hovered;
    }

    /// Every item's outline: checked bright, hovered orange, the others thin and dashed.
    pub(crate) fn overlay(&self, out: &mut amg_render::OverlayList, values: &FieldValues) {
        let Some(items) = self.items() else {
            return;
        };
        let flags = (self.reg.checked)(values, items);
        for (i, item) in items.iter().enumerate() {
            let on = flags.get(i).copied().unwrap_or(false);
            let style = if self.hovered == Some(i) {
                amg_render::LineStyle {
                    width_px: 3.0,
                    color: HOVER_COLOR,
                    dash: None,
                    depth: amg_render::DepthMode::AlwaysOnTop,
                }
            } else if on {
                amg_render::LineStyle {
                    width_px: 2.5,
                    color: CHECKED_COLOR,
                    dash: None,
                    depth: amg_render::DepthMode::XRay { hidden_alpha: 0.4 },
                }
            } else {
                amg_render::LineStyle {
                    width_px: 1.0,
                    color: UNCHECKED_COLOR,
                    dash: Some((4.0, 3.0)),
                    depth: amg_render::DepthMode::XRay { hidden_alpha: 0.3 },
                }
            };
            for line in &item.outline {
                if line.len() >= 2 {
                    out.polyline(line, style, None);
                }
            }
        }
    }
}
