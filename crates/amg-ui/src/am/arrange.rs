//! Arrange (AM-05): packs the items of the active plate with `amg_am::arrange`.
//!
//! - **Scope.** Every mesh item of the active plate, or only the selected ones (the default
//!   when some but not all are selected); the others stay where they are and are kept clear.
//!   Items that are not meshes stay where they are.
//! - **Options** (remembered for the session): spacing between items, distance from the bed
//!   edges and keep-out areas, rotation about Z in 15° / 30° / 45° / 90° steps (or none),
//!   alignment (centred on the bed, like slicers, or packed into the front-left corner), and
//!   whether items that do not fit go to new plates. Items only ever turn about the build axis,
//!   so the orientation chosen by Auto-Orient is kept.
//! - **Live result.** The arrangement is computed as an `amg-jobs` job as soon as the dialog
//!   opens and again after each option change (a running one is cancelled), with a progress bar,
//!   its message and *Stop*; the UI thread never waits on it. The result is previewed on the
//!   plate (items that would move to new plates are not drawn) with a summary: items per plate,
//!   new plates, utilisation, and items that fit no plate.
//! - **OK** applies the arrangement as one undo entry ("Arrange"): new placements, new plates
//!   for the overflow (named "Plate N") and the moved items. Cancel drops the preview.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};

use amg_am::AmError;
use amg_am::arrange::{Align, ArrangeItem, ArrangeOpts, arrange};
use amg_am::machine::BuildVolume;
use amg_am::place::Placement;
use amg_core::Dimension;
use amg_doc::ExtKey;
use amg_features::am::{ItemId, PlateId, PrintSetup};
use amg_jobs::{JobError, JobHandle, SpawnOptions};
use amg_mesh::IndexedMesh;

use super::layer::{AmLayer, ArrangePreview};
use super::{active_items, current_setup, mesh_of, submit_setup, targeted_items};
use crate::app::AppCx;
use crate::command::Enablement;
use crate::dialog::AppDialog;
use crate::widgets::{DialogAction, DialogFrame, NumberField};

/// The dialog's title (and the undo entry's label).
pub const ARRANGE_TITLE: &str = "Arrange";
/// The accessible label of the progress bar.
pub const ARRANGE_PROGRESS: &str = "Arrange progress";
/// The button that stops a running arrangement.
pub const STOP_ARRANGE: &str = "Stop";
/// The button that computes the arrangement again (after *Stop*).
pub const ARRANGE_AGAIN: &str = "Arrange again";
/// The checkbox that limits the arrangement to the selected items.
pub const SELECTED_ONLY: &str = "Only the selected items";
/// The checkbox that allows turning items about Z.
pub const ALLOW_ROTATION: &str = "Rotate about Z";
/// The checkbox that sends items that do not fit to new plates.
pub const OVERFLOW: &str = "Put items that do not fit on new plates";
/// Yaw steps offered, degrees.
pub const ROTATION_STEPS: [f64; 4] = [15.0, 30.0, 45.0, 90.0];

/// The fields of [`ArrangeDialog`] (mm and degrees, as shown).
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeFields {
    /// Distance between items, mm.
    pub spacing: f64,
    /// Distance from the bed edges and keep-out areas, mm.
    pub margin: f64,
    /// Turn items about Z.
    pub rotate: bool,
    /// Yaw step, degrees (one of [`ROTATION_STEPS`]).
    pub step_deg: f64,
    /// Where the packed items end up.
    pub align: Align,
    /// Items that do not fit go to new plates.
    pub overflow: bool,
    /// Arrange only the selected items.
    pub selected_only: bool,
}

impl ArrangeFields {
    /// The library options of the fields (clamped to valid values).
    pub fn opts(&self) -> ArrangeOpts {
        ArrangeOpts {
            spacing: self.spacing.clamp(0.0, 100.0),
            margin: self.margin.clamp(0.0, 100.0),
            rotation_step: self
                .rotate
                .then(|| self.step_deg.clamp(1.0, 180.0).to_radians()),
            overflow: self.overflow,
            align: self.align,
            ..ArrangeOpts::default()
        }
    }
}

/// The options of the last OK, for the session (selection scope excluded).
static LAST_FIELDS: Mutex<Option<ArrangeFields>> = Mutex::new(None);

/// One arranged item.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ItemMove {
    /// The item.
    pub item: ItemId,
    /// 0 = the active plate, k = the k-th new plate.
    pub plate: usize,
    /// Its new placement.
    pub placement: Placement,
}

/// What the arrange job returns.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeOutcome {
    /// Every arranged item that found a place.
    pub moves: Vec<ItemMove>,
    /// Items that fit no plate (they stay where they are).
    pub unplaced: Vec<ItemId>,
    /// Plates used: the active plate plus the new ones.
    pub plates: usize,
    /// Footprint area over the area used (see `amg_am::arrange::ArrangeResult`).
    pub utilisation: f64,
    /// Wall time of the job, ms.
    pub millis: u64,
}

impl ArrangeOutcome {
    /// Items that go to new plates.
    pub fn new_plate_items(&self) -> usize {
        self.moves.iter().filter(|m| m.plate > 0).count()
    }
}

type Entry = (ItemId, Arc<IndexedMesh>, Placement);

/// Arrange: packing options, a live preview of the arrangement and apply as one undo entry.
pub struct ArrangeDialog {
    key: ExtKey,
    plate_name: String,
    /// The mesh items of the active plate.
    items: Vec<Entry>,
    /// The selected items among them.
    selected: Vec<ItemId>,
    /// Items of the plate that are not meshes (left in place).
    skipped: usize,
    names: BTreeMap<ItemId, String>,
    volume: BuildVolume,
    /// The options.
    pub fields: ArrangeFields,
    job: Option<(ArrangeFields, JobHandle<ArrangeOutcome, AmError>)>,
    outcome: Option<(ArrangeFields, Result<ArrangeOutcome, String>)>,
    /// Options whose run was stopped (not restarted until they change or *Arrange again*).
    stopped: Option<ArrangeFields>,
    note: Option<String>,
}

impl std::fmt::Debug for ArrangeDialog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ArrangeDialog")
            .field("items", &self.items.len())
            .field("selected", &self.selected.len())
            .field("fields", &self.fields)
            .field("running", &self.job.is_some())
            .finish_non_exhaustive()
    }
}

impl ArrangeDialog {
    /// The dialog on the active plate.
    ///
    /// # Errors
    /// A message when there is no setup or the plate has no mesh item.
    pub fn new(cx: &mut AppCx<'_>) -> Result<ArrangeDialog, &'static str> {
        let Some((key, s)) = current_setup(cx) else {
            return Err("Create a print setup first (New Setup).");
        };
        let plate_items = active_items(&s);
        if plate_items.is_empty() {
            return Err("The plate has no items (Add Bodies).");
        }
        let ev = Arc::clone(cx.env().evaluated);
        let design = cx.env().design;
        let mut items = Vec::new();
        let mut names = BTreeMap::new();
        let mut skipped = 0;
        for it in plate_items {
            let Some(mesh) = mesh_of(&ev, it.body) else {
                skipped += 1;
                continue;
            };
            let name = design
                .body_props(it.body)
                .name
                .clone()
                .unwrap_or_else(|| format!("Body {}", it.body.origin.0));
            names.insert(it.id, name);
            items.push((it.id, mesh, it.placement));
        }
        if items.is_empty() {
            return Err("The plate has no mesh items to arrange.");
        }
        let selected: Vec<ItemId> = targeted_items(cx, &s, false)
            .into_iter()
            .filter(|id| names.contains_key(id))
            .collect();
        let partial = !selected.is_empty() && selected.len() < items.len();
        let mut fields = LAST_FIELDS
            .lock()
            .ok()
            .and_then(|g| g.clone())
            .unwrap_or_else(|| default_fields(&s));
        fields.selected_only = partial;
        let plate_name = s
            .plates
            .iter()
            .find(|p| p.id == s.active_plate)
            .map_or_else(|| "the plate".to_owned(), |p| p.name.clone());
        Ok(ArrangeDialog {
            key,
            plate_name,
            items,
            selected,
            skipped,
            names,
            volume: s.machine.volume.clone(),
            fields,
            job: None,
            outcome: None,
            stopped: None,
            note: None,
        })
    }

    /// Whether the arrangement job runs.
    pub fn running(&self) -> bool {
        self.job.is_some()
    }

    /// The finished arrangement for the current options (`None` while it runs or is stale).
    pub fn outcome(&self) -> Option<&Result<ArrangeOutcome, String>> {
        self.outcome
            .as_ref()
            .filter(|(f, _)| *f == self.fields)
            .map(|(_, o)| o)
    }

    /// The items the options arrange (the rest of the plate stays in place).
    pub fn targets(&self) -> Vec<ItemId> {
        let sel = self.fields.selected_only && !self.selected.is_empty();
        self.items
            .iter()
            .map(|e| e.0)
            .filter(|id| !sel || self.selected.contains(id))
            .collect()
    }

    /// Starts the arrangement for the current options (cancels a running one).
    pub fn run(&mut self, cx: &mut AppCx<'_>) {
        if let Some((_, h)) = self.job.take() {
            h.cancel();
        }
        let fields = self.fields.clone();
        let opts = fields.opts();
        let targets = self.targets();
        let (moving, fixed): (Vec<Entry>, Vec<Entry>) = self
            .items
            .iter()
            .cloned()
            .partition(|e| targets.contains(&e.0));
        let volume = self.volume.clone();
        let handle = cx.jobs().spawn_fn(
            ARRANGE_TITLE,
            SpawnOptions::default(),
            move |ctx| -> Result<ArrangeOutcome, AmError> {
                let t0 = std::time::Instant::now();
                ctx.progress_msg(0.0, "Measuring footprints");
                let items: Vec<ArrangeItem> = moving
                    .iter()
                    .map(|(id, m, p)| ArrangeItem::from_mesh(u64::from(id.0), m, p))
                    .collect();
                ctx.checkpoint()?;
                let fixed_hulls: Vec<_> = fixed
                    .iter()
                    .map(|(_, m, p)| ArrangeItem::from_mesh(0, m, p).hull)
                    .collect();
                ctx.progress_msg(0.1, "Packing");
                let r = arrange(&items, &volume, &fixed_hulls, &opts, &ctx.sub(0.1, 1.0))?;
                let base: BTreeMap<u64, Placement> = moving
                    .iter()
                    .map(|(id, _, p)| (u64::from(id.0), *p))
                    .collect();
                let moves = r
                    .placed
                    .iter()
                    .filter_map(|p| {
                        let b = base.get(&p.key)?;
                        Some(ItemMove {
                            item: ItemId(u32::try_from(p.key).ok()?),
                            plate: p.plate,
                            placement: p.placement(b),
                        })
                    })
                    .collect();
                let unplaced = r
                    .unplaced
                    .iter()
                    .filter_map(|k| u32::try_from(*k).ok().map(ItemId))
                    .collect();
                Ok(ArrangeOutcome {
                    moves,
                    unplaced,
                    plates: r.plates,
                    utilisation: r.utilisation,
                    millis: u64::try_from(t0.elapsed().as_millis()).unwrap_or(u64::MAX),
                })
            },
        );
        self.job = Some((fields, handle));
        self.stopped = None;
        self.note = None;
    }

    /// Stops a running arrangement.
    pub fn stop(&mut self) {
        if let Some((f, h)) = self.job.take() {
            h.cancel();
            self.stopped = Some(f);
            self.note = Some("Arrange stopped.".to_owned());
        }
    }

    fn poll(&mut self) {
        let Some((_, h)) = &mut self.job else {
            return;
        };
        let Some(r) = h.try_take() else {
            return;
        };
        let Some((fields, _)) = self.job.take() else {
            return;
        };
        match r {
            Ok(o) => self.outcome = Some((fields, Ok(o))),
            Err(JobError::Cancelled) => {
                self.stopped = Some(fields);
                self.note = Some("Arrange stopped.".to_owned());
            }
            Err(e) => self.outcome = Some((fields, Err(e.to_string()))),
        }
    }

    /// Starts a run when the options changed (not after *Stop* until they change again).
    fn auto_run(&mut self, cx: &mut AppCx<'_>) {
        let current = self
            .outcome
            .as_ref()
            .is_some_and(|(f, _)| *f == self.fields);
        let running_current = self.job.as_ref().is_some_and(|(f, _)| *f == self.fields);
        let stopped = self.stopped.as_ref() == Some(&self.fields);
        if !current && !running_current && !stopped {
            self.run(cx);
        }
    }

    fn set_preview(&self, cx: &mut AppCx<'_>, on: bool) {
        let p = match (on, self.outcome()) {
            (true, Some(Ok(o))) => Some(ArrangePreview {
                placements: o
                    .moves
                    .iter()
                    .filter(|m| m.plate == 0)
                    .map(|m| (m.item, m.placement))
                    .collect(),
                hidden: o
                    .moves
                    .iter()
                    .filter(|m| m.plate > 0)
                    .map(|m| m.item)
                    .collect::<BTreeSet<_>>(),
            }),
            _ => None,
        };
        if let Some(l) = cx.doc_layer::<AmLayer>() {
            l.arrange_preview = p;
        }
    }

    /// Applies the arrangement (one undo entry).
    pub fn apply(&mut self, cx: &mut AppCx<'_>) {
        self.set_preview(cx, false);
        let Some(Ok(o)) = self.outcome().cloned() else {
            return;
        };
        if let Ok(mut g) = LAST_FIELDS.lock() {
            *g = Some(self.fields.clone());
        }
        let Some((k, mut s)) = current_setup(cx) else {
            return;
        };
        if k != self.key {
            return;
        }
        if apply_to(&mut s, &o) {
            submit_setup(cx, ARRANGE_TITLE, k, &s);
        }
    }

    fn ok_state(&self) -> Enablement {
        match self.outcome() {
            Some(Ok(o)) if !o.moves.is_empty() => Enablement::Enabled,
            Some(Ok(_)) => Enablement::disabled("Nothing fits on a plate"),
            Some(Err(_)) => Enablement::disabled("Arrange failed"),
            None if self.job.is_some() => Enablement::disabled("Arranging"),
            None => Enablement::disabled("Arrange first"),
        }
    }

    fn form(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let n = self.targets().len();
        let total = self.items.len();
        let scope = if n == total {
            format!(
                "{n} item{} on {}",
                if n == 1 { "" } else { "s" },
                self.plate_name
            )
        } else {
            format!(
                "{n} selected item{} (the other {} stay in place)",
                if n == 1 { "" } else { "s" },
                total - n
            )
        };
        ui.label(egui::RichText::new(scope).strong());
        if !self.selected.is_empty() && self.selected.len() < total {
            ui.checkbox(&mut self.fields.selected_only, SELECTED_ONLY);
        }
        if self.skipped > 0 {
            ui.weak(format!(
                "{} item{} that {} not meshes stay where they are.",
                self.skipped,
                if self.skipped == 1 { "" } else { "s" },
                if self.skipped == 1 { "is" } else { "are" }
            ));
        }
        ui.add_space(4.0);
        egui::Grid::new("am_arrange_opts")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Spacing");
                NumberField::new(&mut self.fields.spacing)
                    .dimension(Dimension::LENGTH)
                    .range(0.0..=100.0)
                    .suffix(" mm")
                    .show(ui)
                    .on_hover_text("Smallest distance between two items");
                ui.end_row();
                ui.label("Edge distance");
                NumberField::new(&mut self.fields.margin)
                    .dimension(Dimension::LENGTH)
                    .range(0.0..=100.0)
                    .suffix(" mm")
                    .show(ui)
                    .on_hover_text("Smallest distance from the bed edges and keep-out areas");
                ui.end_row();
                ui.label("Rotation");
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.fields.rotate, ALLOW_ROTATION)
                        .on_hover_text(
                            "Turn items about the build axis to pack them tighter (the build orientation is kept)",
                        );
                    ui.add_enabled_ui(self.fields.rotate, |ui| {
                        egui::ComboBox::from_id_salt("am_arrange_step")
                            .selected_text(format!("{:.0}° steps", self.fields.step_deg))
                            .width(100.0)
                            .show_ui(ui, |ui| {
                                for s in ROTATION_STEPS {
                                    ui.selectable_value(
                                        &mut self.fields.step_deg,
                                        s,
                                        format!("{s:.0}° steps"),
                                    );
                                }
                            });
                    });
                });
                ui.end_row();
                ui.label("Alignment");
                egui::ComboBox::from_id_salt("am_arrange_align")
                    .selected_text(align_label(self.fields.align))
                    .width(160.0)
                    .show_ui(ui, |ui| {
                        for a in [Align::Centre, Align::FrontLeft] {
                            ui.selectable_value(&mut self.fields.align, a, align_label(a));
                        }
                    });
                ui.end_row();
                ui.label("");
                ui.checkbox(&mut self.fields.overflow, OVERFLOW);
                ui.end_row();
            });
        ui.add_space(6.0);
        if let Some((_, h)) = &self.job {
            let p = h.progress();
            ui.horizontal(|ui| {
                crate::busy::spinner_labeled(ui, ARRANGE_PROGRESS);
                let text = format!(
                    "{} {}",
                    p.message.as_deref().unwrap_or("Arranging"),
                    crate::busy::Activity::percent_text(p.fraction)
                );
                ui.add(
                    egui::ProgressBar::new(p.fraction)
                        .desired_width(220.0)
                        .text(text),
                );
                if ui.button(STOP_ARRANGE).clicked() {
                    self.stop();
                }
            });
        } else if self.outcome().is_none()
            && ui
                .button(ARRANGE_AGAIN)
                .on_hover_text("Compute the arrangement with these options")
                .clicked()
        {
            self.run(cx);
        }
        if let Some(n) = &self.note {
            ui.weak(n.as_str());
        }
        match self.outcome().cloned() {
            None => {}
            Some(Err(e)) => {
                ui.colored_label(ui.visuals().error_fg_color, format!("Arrange failed: {e}"));
            }
            Some(Ok(o)) => self.summary(ui, &o),
        }
        ui.add_space(2.0);
        ui.weak("Items only turn about Z: their build orientation is kept.");
    }

    fn summary(&self, ui: &mut egui::Ui, o: &ArrangeOutcome) {
        ui.separator();
        let here = o.moves.iter().filter(|m| m.plate == 0).count();
        let moved = o.new_plate_items();
        let new_plates = o.plates.saturating_sub(1);
        let line = if moved == 0 {
            format!(
                "{here} item{} on {}",
                if here == 1 { "" } else { "s" },
                self.plate_name
            )
        } else {
            format!(
                "{here} on {}, {moved} on {new_plates} new plate{}",
                self.plate_name,
                if new_plates == 1 { "" } else { "s" }
            )
        };
        ui.label(line);
        ui.weak(format!(
            "Plate utilisation {:.0} % · computed in {} ms",
            o.utilisation * 100.0,
            o.millis
        ));
        if !o.unplaced.is_empty() {
            let names: Vec<&str> = o
                .unplaced
                .iter()
                .filter_map(|id| self.names.get(id).map(String::as_str))
                .take(5)
                .collect();
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "{} item{} {} not fit on {} and stay{} where {}: {}",
                    o.unplaced.len(),
                    if o.unplaced.len() == 1 { "" } else { "s" },
                    if o.unplaced.len() == 1 { "does" } else { "do" },
                    if self.fields.overflow {
                        "an empty plate"
                    } else {
                        "the plate"
                    },
                    if o.unplaced.len() == 1 { "s" } else { "" },
                    if o.unplaced.len() == 1 {
                        "it is"
                    } else {
                        "they are"
                    },
                    names.join(", ")
                ),
            );
        }
    }
}

fn align_label(a: Align) -> &'static str {
    match a {
        Align::Centre => "Centre on the bed",
        Align::FrontLeft => "Front-left corner",
    }
}

/// The defaults for the setup's machine.
fn default_fields(s: &PrintSetup) -> ArrangeFields {
    let o = ArrangeOpts::for_machine(&s.machine);
    ArrangeFields {
        spacing: o.spacing,
        margin: o.margin,
        rotate: o.rotation_step.is_some(),
        step_deg: o.rotation_step.map_or(15.0, f64::to_degrees),
        align: o.align,
        overflow: o.overflow,
        selected_only: false,
    }
}

/// Applies `o` to `s`: new placements, new plates for the overflow, moved items. True if
/// anything changed.
pub fn apply_to(s: &mut PrintSetup, o: &ArrangeOutcome) -> bool {
    let mut changed = false;
    let mut new_plates: BTreeMap<usize, PlateId> = BTreeMap::new();
    for m in &o.moves {
        let Some(it) = s.item_mut(m.item) else {
            continue;
        };
        if it.placement != m.placement {
            it.placement = m.placement;
            changed = true;
        }
        if m.plate > 0 {
            let plate = match new_plates.get(&m.plate) {
                Some(p) => *p,
                None => {
                    let name = format!("Plate {}", s.plates.len() + 1);
                    let p = s.add_plate(&name);
                    new_plates.insert(m.plate, p);
                    p
                }
            };
            changed |= s.move_item(m.item, plate);
        }
    }
    changed
}

impl AppDialog for ArrangeDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed(ARRANGE_TITLE)
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        self.poll();
        self.auto_run(cx);
        if self.job.is_some() {
            ctx.request_repaint_after(crate::busy::PROGRESS_REFRESH);
        }
        let ok = self.ok_state();
        let busy = self.job.is_some();
        let action = DialogFrame::new(ARRANGE_TITLE)
            .ok_enabled(ok)
            .busy(busy)
            .show(ctx, |ui| self.form(ui, cx));
        match action {
            DialogAction::Ok => {
                self.apply(cx);
                false
            }
            DialogAction::Cancel => {
                if let Some((_, h)) = self.job.take() {
                    h.cancel();
                }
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
    #![allow(clippy::float_cmp, reason = "exact values set by the test")]

    use super::*;

    #[test]
    fn fields_map_to_library_options() {
        let f = ArrangeFields {
            spacing: 4.0,
            margin: -1.0,
            rotate: true,
            step_deg: 30.0,
            align: Align::FrontLeft,
            overflow: false,
            selected_only: false,
        };
        let o = f.opts();
        assert_eq!(o.spacing, 4.0);
        assert_eq!(o.margin, 0.0);
        assert_eq!(o.yaws().len(), 12);
        assert_eq!(o.align, Align::FrontLeft);
        assert!(!o.overflow);
        let o = ArrangeFields { rotate: false, ..f }.opts();
        assert_eq!(o.rotation_step, None);
    }
}
