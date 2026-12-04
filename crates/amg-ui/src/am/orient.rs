//! Auto-Orient (AM-04): the orientation optimiser of `amg_am::orient` on one plate item.
//!
//! The dialog works on the selected item (or the only item of the plate):
//! - **Goal**: the score preset ([`OrientPreset`], default from the machine: resin machines
//!   get *Resin*), and *Thorough search* (4 096 instead of 1 024 sphere candidates).
//! - **Cosmetic faces**: the item's face groups whose finish matters. *Mark selected faces*
//!   adds the groups of the selected faces of the item's body, *Clear* removes them all. They
//!   are stored on the item (print-setup record v2) when the dialog applies.
//! - **Find orientations** runs the search as an `amg-jobs` job with a progress bar, its stage
//!   message and *Stop* (the UI thread never waits on it); the item's current orientation is
//!   scored by the same job for comparison.
//! - **Results**: the best 5, ranked, with the score, the change against the current
//!   orientation, where the candidate came from, a bar per weighted score term and the AM-02
//!   metrics (support volume, height, overhang area, bed contact, stability). Choosing one
//!   previews it on the plate (the plate layer's preview placement); OK applies it as one
//!   undo entry ("Auto-Orient"), keeping the item's position, elevation and the yaw not
//!   involved in the turn. Cancel drops the preview.

use std::borrow::Cow;
use std::sync::Arc;

use amg_am::AmError;
use amg_am::machine::Machine;
use amg_am::orient::{
    OrientOpts, OrientPreset, OrientResult, optimize_orientation, rotation_keeping_yaw,
    score_orientation,
};
use amg_am::overhang::AnalysisSettings;
use amg_am::place::{Placement, ZMode};
use amg_doc::{BodyGeom, BodyId, EntityRef, ExtKey, TopoKind};
use amg_features::am::{ItemId, PrintSetup, resolve_cosmetic};
use amg_features::mesh::MeshEntityRef;
use amg_jobs::{JobError, JobHandle, SpawnOptions};
use amg_mesh::{BvhOpts, FaceGroupId, FaceId, IndexedMesh, MeshSpatial};

use super::layer::AmLayer;
use super::{active_items, current_setup, mesh_of, submit_setup, targeted_items};
use crate::app::AppCx;
use crate::command::Enablement;
use crate::dialog::AppDialog;
use crate::pick::PickTarget;
use crate::widgets::{DialogAction, DialogFrame};

/// The dialog's title.
pub const AUTO_ORIENT_TITLE: &str = "Auto-Orient";
/// The button that starts the search.
pub const FIND_ORIENTATIONS: &str = "Find orientations";
/// The button that stops a running search.
pub const STOP_SEARCH: &str = "Stop";
/// The button that marks the selected faces as cosmetic.
pub const MARK_COSMETIC: &str = "Mark selected faces";
/// The button that clears the cosmetic faces.
pub const CLEAR_COSMETIC: &str = "Clear cosmetic faces";
/// The accessible label of the search progress bar.
pub const SEARCH_PROGRESS: &str = "Search progress";

/// What the search job returns: the item's current orientation scored, and the results.
#[derive(Clone, Debug)]
pub struct OrientOutcome {
    /// The current orientation, scored the same way.
    pub current: OrientResult,
    /// Up to five results, best first.
    pub results: Vec<OrientResult>,
}

/// Auto-Orient: ranked orientations of one item with a score breakdown, preview and apply.
pub struct AutoOrientDialog {
    key: ExtKey,
    item: ItemId,
    body: BodyId,
    name: String,
    mesh: Arc<IndexedMesh>,
    base: Placement,
    machine: Machine,
    settings: AnalysisSettings,
    /// The goal.
    pub preset: OrientPreset,
    /// Thorough search (4 096 sphere candidates).
    pub thorough: bool,
    cosmetic: Vec<MeshEntityRef>,
    cosmetic_faces: usize,
    spatial: Option<Arc<MeshSpatial>>,
    job: Option<JobHandle<(Arc<MeshSpatial>, OrientOutcome), AmError>>,
    outcome: Option<Result<OrientOutcome, String>>,
    /// The options changed since the shown results were computed.
    stale: bool,
    chosen: Option<usize>,
    note: Option<String>,
}

impl std::fmt::Debug for AutoOrientDialog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AutoOrientDialog")
            .field("item", &self.item)
            .field("preset", &self.preset)
            .field("thorough", &self.thorough)
            .field("running", &self.job.is_some())
            .field("chosen", &self.chosen)
            .finish_non_exhaustive()
    }
}

impl AutoOrientDialog {
    /// The dialog on the selected item, or the only item of the plate.
    ///
    /// # Errors
    /// A message when there is no setup, no single item, or the item is not a mesh body.
    pub fn new(cx: &mut AppCx<'_>) -> Result<AutoOrientDialog, &'static str> {
        let Some((key, s)) = current_setup(cx) else {
            return Err("Create a print setup first (New Setup).");
        };
        let ids = targeted_items(cx, &s, false);
        let item = match (ids.as_slice(), active_items(&s)) {
            ([one], _) => *one,
            ([], [only]) => only.id,
            ([], []) => return Err("The plate has no items (Add Bodies)."),
            ([], _) => return Err("Select the item to orient (one item)."),
            _ => return Err("Select one item: Auto-Orient works on one item at a time."),
        };
        let it = active_items(&s)
            .iter()
            .find(|i| i.id == item)
            .ok_or("The item is not on the active plate.")?
            .clone();
        let ev = Arc::clone(cx.env().evaluated);
        let mesh = mesh_of(&ev, it.body).ok_or("The item is not a mesh body.")?;
        let name = cx
            .env()
            .design
            .body_props(it.body)
            .name
            .clone()
            .unwrap_or_else(|| format!("Body {}", it.body.origin.0));
        let cosmetic_faces = resolve_cosmetic(&it, &mesh).faces.len();
        Ok(AutoOrientDialog {
            key,
            item,
            body: it.body,
            name,
            mesh,
            base: it.placement,
            preset: OrientPreset::default_for(&s.machine),
            machine: s.machine.clone(),
            settings: s.settings.clone(),
            thorough: false,
            cosmetic: it.cosmetic.clone(),
            cosmetic_faces,
            spatial: None,
            job: None,
            outcome: None,
            stale: false,
            chosen: None,
            note: None,
        })
    }

    /// The item being oriented.
    pub fn item(&self) -> ItemId {
        self.item
    }

    /// The search options of the dialog's fields.
    pub fn opts(&self) -> OrientOpts {
        let mut o = OrientOpts::for_machine(&self.machine, &self.settings, self.preset);
        if self.thorough {
            o = o.thorough();
        }
        if let ZMode::OnPlate { elevation } = self.base.z {
            o.elevation = elevation.max(0.0);
        }
        o.cosmetic_faces = self.cosmetic_face_ids();
        o
    }

    fn cosmetic_face_ids(&self) -> Vec<FaceId> {
        let probe = amg_features::am::PlateItem {
            id: self.item,
            body: self.body,
            placement: self.base,
            filament: None,
            cosmetic: self.cosmetic.clone(),
        };
        resolve_cosmetic(&probe, &self.mesh).faces
    }

    /// The cosmetic face groups (stored on the item when the dialog applies).
    pub fn cosmetic(&self) -> &[MeshEntityRef] {
        &self.cosmetic
    }

    /// Whether the search job runs.
    pub fn running(&self) -> bool {
        self.job.is_some()
    }

    /// The finished search: the current orientation and the results, or the error message.
    pub fn outcome(&self) -> Option<&Result<OrientOutcome, String>> {
        self.outcome.as_ref()
    }

    /// The result chosen for preview and apply.
    pub fn chosen(&self) -> Option<usize> {
        self.chosen
    }

    /// Chooses result `i` (preview on the next frame).
    pub fn choose(&mut self, i: usize) {
        if self.results().is_some_and(|r| i < r.len()) {
            self.chosen = Some(i);
        }
    }

    fn results(&self) -> Option<&[OrientResult]> {
        match &self.outcome {
            Some(Ok(o)) => Some(&o.results),
            _ => None,
        }
    }

    /// The placement of result `r`: the item's placement turned so that the result's build
    /// direction points up, by the shortest arc from the current rotation.
    pub fn placement_of(&self, r: &OrientResult) -> Placement {
        Placement {
            rotation: rotation_keeping_yaw(self.base.rotation, r.build_dir),
            ..self.base
        }
        .normalized()
    }

    /// Starts the search (cancels a running one).
    pub fn run(&mut self, cx: &mut AppCx<'_>) {
        if let Some(h) = self.job.take() {
            h.cancel();
        }
        let opts = self.opts();
        let mesh = Arc::clone(&self.mesh);
        let spatial = self.spatial.clone();
        let current = self.base.rotation;
        let label = format!("Auto-Orient {}", self.name);
        self.job = Some(cx.jobs().spawn_fn(
            label,
            SpawnOptions::default(),
            move |ctx| -> Result<(Arc<MeshSpatial>, OrientOutcome), AmError> {
                let spatial = match spatial {
                    Some(s) => s,
                    None => {
                        ctx.progress_msg(0.0, "Indexing the mesh");
                        Arc::new(MeshSpatial::build(
                            mesh,
                            &BvhOpts::default(),
                            &ctx.sub(0.0, 0.05),
                        )?)
                    }
                };
                let results = optimize_orientation(&spatial, &opts, None, &ctx.sub(0.05, 0.95))?;
                ctx.progress_msg(0.95, "Scoring the current orientation");
                let current = score_orientation(&spatial, current, &opts, &ctx.sub(0.95, 1.0))?;
                Ok((spatial, OrientOutcome { current, results }))
            },
        ));
        self.stale = false;
        self.note = None;
    }

    /// Stops a running search (the shown results stay).
    pub fn stop(&mut self) {
        if let Some(h) = self.job.take() {
            h.cancel();
            self.note = Some("Search stopped.".to_owned());
        }
    }

    fn poll(&mut self) {
        let Some(h) = &mut self.job else {
            return;
        };
        let Some(r) = h.try_take() else {
            return;
        };
        self.job = None;
        match r {
            Ok((spatial, o)) => {
                self.spatial = Some(spatial);
                self.chosen = (!o.results.is_empty()).then_some(0);
                self.outcome = Some(Ok(o));
            }
            Err(JobError::Cancelled) => self.note = Some("Search stopped.".to_owned()),
            Err(e) => self.outcome = Some(Err(e.to_string())),
        }
    }

    /// Adds the face groups of the selected faces of the item's body to the cosmetic faces.
    /// Returns how many groups were added.
    pub fn mark_selected(&mut self, cx: &AppCx<'_>) -> usize {
        let ev = Arc::clone(cx.env().evaluated);
        let Some(BodyGeom::Mesh(m)) = ev.body(self.body).map(|b| &b.geom) else {
            return 0;
        };
        let mut groups: Vec<FaceGroupId> = Vec::new();
        for it in cx.selection().items() {
            let PickTarget::Body {
                body,
                sub: Some((kind, index)),
                ..
            } = it.target
            else {
                if let EntityRef::Topo(t) = &it.entity
                    && t.body == self.body
                {
                    self.note = Some("Pick faces of the item, not edges or vertices.".into());
                }
                continue;
            };
            if body != self.body {
                continue;
            }
            let g = match kind {
                TopoKind::Face if (index as usize) < m.tris.len() => {
                    m.groups.group_of(FaceId(index))
                }
                TopoKind::FaceGroup => FaceGroupId(index),
                _ => continue,
            };
            if !groups.contains(&g) {
                groups.push(g);
            }
        }
        let mut added = 0;
        for g in groups {
            let Some(r) = MeshEntityRef::new(m, g) else {
                continue;
            };
            if !self.cosmetic.iter().any(|c| c.group == r.group) {
                self.cosmetic.push(r);
                added += 1;
            }
        }
        if added > 0 {
            self.cosmetic_changed();
        } else if self.note.is_none() {
            self.note = Some("Select faces of the item first.".into());
        }
        added
    }

    /// Clears the cosmetic faces.
    pub fn clear_cosmetic(&mut self) {
        if !self.cosmetic.is_empty() {
            self.cosmetic.clear();
            self.cosmetic_changed();
        }
    }

    fn cosmetic_changed(&mut self) {
        self.cosmetic_faces = self.cosmetic_face_ids().len();
        self.stale = self.outcome.is_some();
        self.note = None;
    }

    fn set_preview(&self, cx: &mut AppCx<'_>, on: bool) {
        let p = self
            .chosen
            .and_then(|i| self.results().and_then(|r| r.get(i)))
            .map(|r| self.placement_of(r));
        if let Some(l) = cx.doc_layer::<AmLayer>() {
            l.preview = if on { p.map(|p| (self.item, p)) } else { None };
        }
    }

    /// Applies the chosen result and the cosmetic faces (one undo entry).
    pub fn apply(&mut self, cx: &mut AppCx<'_>) {
        self.stop();
        self.set_preview(cx, false);
        let Some((k, mut s)) = current_setup(cx) else {
            return;
        };
        if k != self.key {
            return;
        }
        let p = self
            .chosen
            .and_then(|i| self.results().and_then(|r| r.get(i)))
            .map(|r| self.placement_of(r));
        let changed = apply_to(&mut s, self.item, p, &self.cosmetic);
        if changed {
            submit_setup(cx, AUTO_ORIENT_TITLE, k, &s);
        }
    }

    fn ok_state(&self) -> Enablement {
        if self.chosen.is_some() {
            Enablement::Enabled
        } else if self.job.is_some() {
            Enablement::disabled("The search is running")
        } else {
            Enablement::disabled("Find orientations first")
        }
    }

    fn form(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        ui.label(egui::RichText::new(format!("Item: {}", self.name)).strong());
        ui.add_space(4.0);
        egui::Grid::new("am_orient_opts")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Goal");
                let before = (self.preset, self.thorough);
                egui::ComboBox::from_id_salt("am_orient_goal")
                    .selected_text(self.preset.label())
                    .width(200.0)
                    .show_ui(ui, |ui| {
                        for p in OrientPreset::ALL {
                            ui.selectable_value(&mut self.preset, p, p.label())
                                .on_hover_text(p.description());
                        }
                    });
                ui.end_row();
                ui.label("");
                ui.weak(self.preset.description());
                ui.end_row();
                ui.label("");
                ui.checkbox(&mut self.thorough, "Thorough search (slower)")
                    .on_hover_text("Scores 4 096 instead of 1 024 directions on the sphere");
                ui.end_row();
                if before != (self.preset, self.thorough) {
                    self.stale = self.outcome.is_some();
                }
                ui.label("Cosmetic faces");
                ui.horizontal(|ui| {
                    if self.cosmetic.is_empty() {
                        ui.weak("None");
                    } else {
                        ui.label(format!(
                            "{} group{} ({} faces)",
                            self.cosmetic.len(),
                            if self.cosmetic.len() == 1 { "" } else { "s" },
                            self.cosmetic_faces
                        ));
                    }
                });
                ui.end_row();
                ui.label("");
                ui.horizontal(|ui| {
                    if ui
                        .button(MARK_COSMETIC)
                        .on_hover_text("Keep support off the selected faces of the item")
                        .clicked()
                    {
                        self.mark_selected(cx);
                    }
                    if ui
                        .add_enabled(!self.cosmetic.is_empty(), egui::Button::new(CLEAR_COSMETIC))
                        .clicked()
                    {
                        self.clear_cosmetic();
                    }
                });
                ui.end_row();
            });
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            if let Some(h) = &self.job {
                let p = h.progress();
                crate::busy::spinner_labeled(ui, SEARCH_PROGRESS);
                let text = format!(
                    "{} {}",
                    p.message.as_deref().unwrap_or("Searching"),
                    crate::busy::Activity::percent_text(p.fraction)
                );
                ui.add(
                    egui::ProgressBar::new(p.fraction)
                        .desired_width(220.0)
                        .text(text),
                );
                if ui.button(STOP_SEARCH).clicked() {
                    self.stop();
                }
            } else {
                let label = if self.outcome.is_some() {
                    "Find again"
                } else {
                    FIND_ORIENTATIONS
                };
                if ui
                    .button(label)
                    .on_hover_text(
                        "Search the build orientations of the item (runs in the background)",
                    )
                    .clicked()
                {
                    self.run(cx);
                }
            }
        });
        if self.stale {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "The options changed: find again to update the results.",
            );
        }
        if let Some(n) = &self.note {
            ui.weak(n.as_str());
        }
        match &self.outcome {
            None => {}
            Some(Err(e)) => {
                ui.colored_label(ui.visuals().error_fg_color, format!("Search failed: {e}"));
            }
            Some(Ok(o)) => {
                let o = o.clone();
                self.results_ui(ui, &o);
            }
        }
    }

    fn results_ui(&mut self, ui: &mut egui::Ui, o: &OrientOutcome) {
        ui.separator();
        if o.results.is_empty() {
            ui.weak("No orientation found.");
            return;
        }
        let w = self.opts().weights;
        ui.label(egui::RichText::new("Results (lower score is better)").strong());
        egui::Grid::new("am_orient_results")
            .num_columns(4)
            .striped(true)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.weak("");
                ui.weak("Score");
                ui.weak("vs current");
                ui.weak("Found as");
                ui.end_row();
                for (i, r) in o.results.iter().enumerate() {
                    let label = format!("#{}", i + 1);
                    if ui
                        .selectable_label(self.chosen == Some(i), label)
                        .on_hover_text("Preview this orientation")
                        .clicked()
                    {
                        self.chosen = Some(i);
                    }
                    ui.label(format!("{:.3}", r.score));
                    ui.label(change_text(r.score, o.current.score));
                    ui.label(r.source.label());
                    ui.end_row();
                }
                ui.weak("Current");
                ui.weak(format!("{:.3}", o.current.score));
                ui.weak("");
                ui.weak("");
                ui.end_row();
            });
        let Some(r) = self.chosen.and_then(|i| o.results.get(i)) else {
            return;
        };
        ui.add_space(4.0);
        ui.label(egui::RichText::new("Score breakdown").strong());
        let parts = r.terms.breakdown(&w);
        let max = parts
            .iter()
            .map(|(_, v)| *v)
            .fold(o.current.score.max(r.score), f64::max)
            .max(1e-9);
        egui::Grid::new("am_orient_breakdown")
            .num_columns(3)
            .spacing([8.0, 2.0])
            .show(ui, |ui| {
                for (label, v) in parts {
                    ui.label(label);
                    let frac = (v / max).clamp(0.0, 1.0) as f32;
                    ui.add(egui::ProgressBar::new(frac).desired_width(140.0));
                    ui.label(format!("{v:.3}"));
                    ui.end_row();
                }
            });
        ui.add_space(4.0);
        ui.label(egui::RichText::new("Metrics").strong());
        let m = &r.metrics;
        egui::Grid::new("am_orient_metrics")
            .num_columns(2)
            .spacing([12.0, 2.0])
            .show(ui, |ui| {
                let support = m.support.as_ref().map_or(0.0, |s| s.volume);
                let row = |ui: &mut egui::Ui, l: &str, now: String, was: String| {
                    ui.label(l);
                    ui.label(format!("{now}  (now {was})"));
                    ui.end_row();
                };
                let c = &o.current.metrics;
                let csupport = c.support.as_ref().map_or(0.0, |s| s.volume);
                row(
                    ui,
                    "Support volume",
                    format!("{support:.0} mm³"),
                    format!("{csupport:.0}"),
                );
                row(
                    ui,
                    "Height",
                    format!("{:.1} mm", m.height),
                    format!("{:.1}", c.height),
                );
                row(
                    ui,
                    "Overhang area",
                    format!("{:.0} mm²", m.overhang_area),
                    format!("{:.0}", c.overhang_area),
                );
                row(
                    ui,
                    "Bed contact",
                    format!("{:.0} mm²", m.contact_area),
                    format!("{:.0}", c.contact_area),
                );
                let stable = |s: Option<bool>| match s {
                    Some(true) => "stable",
                    Some(false) => "tips over",
                    None => "–",
                };
                row(
                    ui,
                    "Stability",
                    stable(m.stable).to_owned(),
                    stable(c.stable).to_owned(),
                );
            });
    }
}

/// Sets `item`'s placement to `p` (if given) and its cosmetic groups; true if anything changed.
fn apply_to(
    s: &mut PrintSetup,
    item: ItemId,
    p: Option<Placement>,
    cosmetic: &[MeshEntityRef],
) -> bool {
    let Some(it) = s.item_mut(item) else {
        return false;
    };
    let mut changed = false;
    if let Some(p) = p
        && it.placement != p
    {
        it.placement = p;
        changed = true;
    }
    if it.cosmetic != cosmetic {
        it.cosmetic = cosmetic.to_vec();
        changed = true;
    }
    changed
}

/// "−42 %" / "+3 %" / "same".
fn change_text(score: f64, current: f64) -> String {
    if current <= 0.0 || !current.is_finite() || !score.is_finite() {
        return "–".to_owned();
    }
    let pct = (score - current) / current * 100.0;
    if pct.abs() < 0.5 {
        "same".to_owned()
    } else if pct < 0.0 {
        format!("−{:.0} %", -pct)
    } else {
        format!("+{pct:.0} %")
    }
}

impl AppDialog for AutoOrientDialog {
    fn title(&self) -> Cow<'static, str> {
        Cow::Borrowed(AUTO_ORIENT_TITLE)
    }

    fn show(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) -> bool {
        self.poll();
        if self.job.is_some() {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }
        let ok = self.ok_state();
        let busy = self.job.is_some();
        let action = DialogFrame::new(AUTO_ORIENT_TITLE)
            .ok_enabled(ok)
            .busy(busy)
            .show(ctx, |ui| self.form(ui, cx));
        match action {
            DialogAction::Ok => {
                self.apply(cx);
                false
            }
            DialogAction::Cancel => {
                self.stop();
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
    fn change_text_reads_as_a_percentage() {
        assert_eq!(change_text(0.5, 1.0), "−50 %");
        assert_eq!(change_text(1.2, 1.0), "+20 %");
        assert_eq!(change_text(1.001, 1.0), "same");
        assert_eq!(change_text(1.0, 0.0), "–");
    }
}
