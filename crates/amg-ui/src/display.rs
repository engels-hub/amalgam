//! Transparency controls (S11 UI-31, RND-05 leftover): X-ray, Opacity Control and Ghost.
//!
//! - **X-ray** is view state of a document: the view flag [`XRAY_FLAG`], toggled by
//!   [`XRAY_CMD`] (S-key search) and by the "X-ray" entry of the nav bar's Visual Style menu
//!   (`CameraAction::SetXRay`, which the router turns into the flag). The shell hands it to the
//!   viewport backend every frame ([`ViewportBackend::set_xray`]), which sets RND-05's
//!   `ViewStyle::xray`. Not saved, not undoable (like the visual style).
//! - **Opacity** (0–100 %) of a body is `BodyProps::opacity` (S01; one value for every instance
//!   of the body, written with `SetBodyProps`), of a component occurrence the `opacity` map of
//!   the [`DISPLAY_KIND`] record (per occurrence). The opacities **multiply**: a body instance is
//!   drawn at material opacity × body opacity × the opacity of every occurrence on its path
//!   (RND-05 `Material::base_color[3]`).
//! - **Ghost** marks occurrences in the record's `ghost` list: every body instance under a
//!   ghosted occurrence is drawn on RND-05's `Layer::Ghost` (translucent, never picked).
//! - The record is one `ExtRecord` per design, kind [`DISPLAY_KIND`], written through `AddExt` /
//!   `SetExt` (`None` once empty), so every change is one undo step and is saved with the
//!   document; designs without it (every file written before UI-31) draw everything opaque.
//! - [`OPACITY_CMD`] opens the Opacity Control dialog ([`OpacityTool`]) for the selected bodies
//!   and occurrences (viewport context menu, browser row menu, S-key search); the slider previews
//!   live without touching the undo stack and OK commits one batch. The Properties panel shows
//!   the same slider for the selection ([`opacity_row`]), committing on release.
//! - [`DisplayLayer`] (a framework document layer) reads the record (only when it changed) and
//!   the live slider value into the scene adapter's [`DisplayOverrides`]; with nothing set the
//!   adapter gets `None`, so a design without overrides sends exactly what it sent before.
//!
//! [`ViewportBackend::set_xray`]: crate::viewport::ViewportBackend::set_xray

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use amg_doc::{BodyId, BodyProps, Command, Design, ExtKey, ExtRecord, OccurrenceId};
use serde::{Deserialize, Serialize};

use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler};
use crate::input::ViewportEvent;
use crate::layer::{DocLayer, DocLayerDef, LayerOut};
use crate::marking::{ContextMenuProvider, ContextTarget};
use crate::module::Registrar;
use crate::pick::PickTarget;
use crate::scene::DisplayOverrides;
use crate::select::SelItem;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame};

/// Toggles the document's x-ray view.
pub const XRAY_CMD: CmdId = CmdId("view.xray");
/// The view flag that is on while the document is shown in x-ray.
pub const XRAY_FLAG: &str = "view.xray";
/// Opens the Opacity Control dialog for the selected bodies and components.
pub const OPACITY_CMD: CmdId = CmdId("view.opacity");
/// Ghosts (or shows normally again) the selected components.
pub const GHOST_CMD: CmdId = CmdId("view.ghost");
/// Extension kind of the record.
pub const DISPLAY_KIND: &str = "ui.display";
/// Schema version of the record's `data`.
pub const DISPLAY_VERSION: u32 = 1;
/// Id of the document layer.
pub const LAYER_ID: &str = "view.display";
/// Undo label of an opacity change.
pub const OPACITY_LABEL: &str = "Opacity";
/// Undo label of ghosting.
pub const GHOST_LABEL: &str = "Ghost";
/// Undo label of un-ghosting.
pub const UNGHOST_LABEL: &str = "Unghost";

// ---- the record --------------------------------------------------------------------------------

/// `data` of the record. Both fields are omitted while empty.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Data {
    /// Opacity by occurrence id, in `0..1`, whole percent (an opaque occurrence is not
    /// listed). f64, so `0.4` is written as `0.4`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    opacity: BTreeMap<u64, f64>,
    /// Ghosted occurrence ids.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    ghost: BTreeSet<u64>,
}

impl Data {
    fn is_empty(&self) -> bool {
        self.opacity.is_empty() && self.ghost.is_empty()
    }
}

/// Key of the design's display record, if it has one.
pub fn display_key(design: &Design) -> Option<ExtKey> {
    design
        .exts_of_kind(DISPLAY_KIND)
        .next()
        .map(|(k, _)| k.clone())
}

/// The record's raw `data`, if the design has one.
fn raw(design: &Design) -> Option<&serde_json::Value> {
    design
        .exts_of_kind(DISPLAY_KIND)
        .next()
        .map(|(_, r)| &r.data)
}

/// The record's content. A record that does not parse (a newer or damaged file) reads as empty,
/// so the design is drawn opaque; values outside `0..=1` are clamped, non-finite ones dropped.
fn data(design: &Design) -> Data {
    let mut d = raw(design)
        .and_then(|v| serde_json::from_value::<Data>(v.clone()).ok())
        .unwrap_or_default();
    d.opacity.retain(|_, a| a.is_finite());
    for a in d.opacity.values_mut() {
        *a = a.clamp(0.0, 1.0);
    }
    d
}

/// The stored form of opacity `a`: whole percent, as f64.
fn stored(a: f32) -> f64 {
    (f64::from(a.clamp(0.0, 1.0)) * 100.0).round() / 100.0
}

/// An opacity read from the record.
#[allow(clippy::cast_possible_truncation, reason = "0..=1")]
fn read(a: f64) -> f32 {
    a as f32
}

/// The command that writes `new` (`None` if it equals `before`). Entries of occurrences that no
/// longer exist are dropped.
fn write_command(design: &Design, before: &Data, mut new: Data) -> Option<Command> {
    new.opacity
        .retain(|o, a| *a < 1.0 && design.occurrence(OccurrenceId(*o)).is_some());
    new.ghost
        .retain(|o| design.occurrence(OccurrenceId(*o)).is_some());
    if new == *before {
        return None;
    }
    let key = display_key(design);
    if new.is_empty() {
        return key.map(|key| Command::SetExt { key, record: None });
    }
    let record = ExtRecord {
        kind: DISPLAY_KIND.to_owned(),
        version: DISPLAY_VERSION,
        data: serde_json::to_value(new).ok()?,
        blobs: Vec::new(),
    };
    Some(match key {
        Some(key) => Command::SetExt {
            key,
            record: Some(record),
        },
        None => Command::AddExt { record },
    })
}

/// The stored overrides of `design`: occurrence opacities and ghosted occurrences.
pub fn stored_overrides(design: &Design) -> DisplayOverrides {
    let d = data(design);
    DisplayOverrides {
        occurrence_opacity: d
            .opacity
            .into_iter()
            .map(|(o, a)| (OccurrenceId(o), read(a)))
            .collect(),
        ghosted: d.ghost.into_iter().map(OccurrenceId).collect(),
        body_opacity: BTreeMap::new(),
    }
}

/// The stored opacity of occurrence `occ` (1 when not set).
pub fn occurrence_opacity(design: &Design, occ: OccurrenceId) -> f32 {
    data(design).opacity.get(&occ.0).copied().map_or(1.0, read)
}

/// Whether occurrence `occ` is ghosted.
pub fn is_ghosted(design: &Design, occ: OccurrenceId) -> bool {
    data(design).ghost.contains(&occ.0)
}

// ---- targets ---------------------------------------------------------------------------------

/// Something whose opacity can be set.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum DisplayTarget {
    /// A body (every instance of it).
    Body(BodyId),
    /// One component occurrence (everything under it).
    Occurrence(OccurrenceId),
}

/// The stored opacity of `t` (1 for a body or occurrence that no longer exists).
pub fn opacity_of(design: &Design, t: DisplayTarget) -> f32 {
    match t {
        DisplayTarget::Body(b) => design.body_props(b).opacity,
        DisplayTarget::Occurrence(o) => occurrence_opacity(design, o),
    }
}

/// The opacity target of a selected item: a body (also for one of its faces, edges or vertices)
/// or an occurrence that exists.
pub fn target_of(env: &CmdEnv<'_>, item: &SelItem) -> Option<DisplayTarget> {
    match item.target {
        PickTarget::Body { body, .. } => {
            env.evaluated.body(body).map(|_| DisplayTarget::Body(body))
        }
        PickTarget::Occurrence(o) => env
            .design
            .occurrence(o)
            .map(|_| DisplayTarget::Occurrence(o)),
        _ => None,
    }
}

fn dedup(mut v: Vec<DisplayTarget>) -> Vec<DisplayTarget> {
    let mut seen = BTreeSet::new();
    v.retain(|t| seen.insert(*t));
    v
}

/// The opacity targets of `items`, in order, without duplicates.
pub fn targets_of(env: &CmdEnv<'_>, items: &[SelItem]) -> Vec<DisplayTarget> {
    dedup(items.iter().filter_map(|i| target_of(env, i)).collect())
}

/// What the opacity command acts on: the targets handed over by a browser row menu, else the
/// selection's.
pub fn opacity_targets(env: &CmdEnv<'_>) -> Vec<DisplayTarget> {
    if let Some(p) = env
        .doc_layer::<DisplayLayer>()
        .and_then(|l| l.pending.clone())
    {
        return p;
    }
    targets_of(env, env.selection.items())
}

/// The occurrences the Ghost command acts on: the selected occurrences, and for a selected body
/// instance the occurrence it is placed by (the innermost one on its path).
pub fn ghost_targets(env: &CmdEnv<'_>) -> Vec<OccurrenceId> {
    let mut out = Vec::new();
    for item in env.selection.items() {
        let occ = match item.target {
            PickTarget::Occurrence(o) => Some(o),
            PickTarget::Body { instance, .. } => env
                .instance_paths
                .get(instance as usize)
                .and_then(|p| p.last().copied()),
            _ => None,
        };
        if let Some(o) = occ
            && env.design.occurrence(o).is_some()
            && !out.contains(&o)
        {
            out.push(o);
        }
    }
    out
}

/// The commands that give every target opacity `value` (`0..=1`; empty if nothing changes).
/// Bodies get `SetBodyProps`, occurrences one write of the display record.
pub fn opacity_commands(design: &Design, targets: &[DisplayTarget], value: f32) -> Vec<Command> {
    let value = value.clamp(0.0, 1.0);
    let mut out = Vec::new();
    let before = data(design);
    let mut new = before.clone();
    for t in targets {
        match *t {
            DisplayTarget::Body(body) => {
                let props = design.body_props(body);
                // Exactly the stored value: nothing to write.
                if props.opacity.to_bits() != value.to_bits() {
                    out.push(Command::SetBodyProps {
                        body,
                        props: BodyProps {
                            opacity: value,
                            ..props
                        },
                    });
                }
            }
            DisplayTarget::Occurrence(o) => {
                if value < 1.0 {
                    new.opacity.insert(o.0, stored(value));
                } else {
                    new.opacity.remove(&o.0);
                }
            }
        }
    }
    out.extend(write_command(design, &before, new));
    out
}

/// The command that ghosts (`on`) or un-ghosts `occs` (`None` if nothing changes).
pub fn ghost_command(design: &Design, occs: &[OccurrenceId], on: bool) -> Option<Command> {
    let before = data(design);
    let mut new = before.clone();
    for o in occs {
        if on {
            new.ghost.insert(o.0);
        } else {
            new.ghost.remove(&o.0);
        }
    }
    write_command(design, &before, new)
}

/// Submits the ghost change of `occs` as one undo step (nothing if nothing changes).
pub fn set_ghosted(cx: &mut AppCx<'_>, occs: &[OccurrenceId], on: bool) {
    let cmd = ghost_command(cx.env().design, occs, on);
    if let Some(cmd) = cmd {
        cx.submit(CommitBatch {
            label: if on { GHOST_LABEL } else { UNGHOST_LABEL }.to_owned(),
            commands: vec![cmd],
        });
    }
}

/// Opacity as a whole percentage, for display.
pub fn percent(opacity: f32) -> f64 {
    (f64::from(opacity.clamp(0.0, 1.0)) * 100.0).round()
}

/// The opacity of a percentage (rounded to whole percent, clamped to `0..=100`).
pub fn opacity_of_percent(p: f64) -> f32 {
    #[allow(clippy::cast_possible_truncation, reason = "0..=100 / 100 fits an f32")]
    let v = (p.clamp(0.0, 100.0).round() / 100.0) as f32;
    v
}

/// "Body3", "Component1:1", "2 bodies, 1 component".
pub fn targets_label(design: &Design, targets: &[DisplayTarget]) -> String {
    let bodies = targets
        .iter()
        .filter(|t| matches!(t, DisplayTarget::Body(_)))
        .count();
    let occs = targets.len() - bodies;
    match targets {
        [] => "Nothing selected".to_owned(),
        [DisplayTarget::Body(b)] => design
            .body_props(*b)
            .name
            .unwrap_or_else(|| format!("Body {}.{}", b.origin.0, b.slot)),
        [DisplayTarget::Occurrence(o)] => {
            amg_features::inspect::doc::assembly::occurrence_name(design, *o)
        }
        _ => {
            let count = |n: usize, one: &str, many: &str| {
                format!("{n} {}", if n == 1 { one } else { many })
            };
            let mut parts = Vec::new();
            if bodies > 0 {
                parts.push(count(bodies, "body", "bodies"));
            }
            if occs > 0 {
                parts.push(count(occs, "component", "components"));
            }
            parts.join(", ")
        }
    }
}

// ---- the document layer ------------------------------------------------------------------------

/// A slider being dragged: the targets and the value shown (not in the document yet).
#[derive(Clone, Debug, PartialEq)]
pub struct OpacityPreview {
    /// What the slider edits.
    pub targets: Vec<DisplayTarget>,
    /// The value shown, `0..=1`.
    pub opacity: f32,
}

/// Per-document display state: the overrides the scene shows, the live slider value and the
/// targets a browser row menu hands to the Opacity Control dialog.
#[derive(Debug, Default)]
pub struct DisplayLayer {
    /// A slider being dragged (dialog or Properties panel).
    pub preview: Option<OpacityPreview>,
    /// Targets for the next Opacity Control dialog (set by a browser row menu, taken when the
    /// dialog starts; cleared by the next frame's update otherwise).
    pub(crate) pending: Option<Vec<DisplayTarget>>,
    /// The record data and preview the overrides were built from.
    seen: Option<(Option<serde_json::Value>, Option<OpacityPreview>)>,
    /// What the scene shows (`None`: nothing overridden).
    overrides: Option<Arc<DisplayOverrides>>,
}

impl DisplayLayer {
    /// The overrides for the scene (`None`: nothing overridden), as of the last update.
    pub fn overrides(&self) -> Option<&Arc<DisplayOverrides>> {
        self.overrides.as_ref()
    }

    /// Rebuilds the overrides if the record or the preview changed (a comparison of the small
    /// record and the preview otherwise).
    fn refresh(&mut self, design: &Design) {
        let record = raw(design);
        let same = self
            .seen
            .as_ref()
            .is_some_and(|(r, p)| r.as_ref() == record && *p == self.preview);
        if same {
            return;
        }
        let mut o = stored_overrides(design);
        if let Some(p) = &self.preview {
            for t in &p.targets {
                match *t {
                    DisplayTarget::Body(b) => {
                        o.body_opacity.insert(b, p.opacity);
                    }
                    DisplayTarget::Occurrence(occ) => {
                        if p.opacity < 1.0 {
                            o.occurrence_opacity.insert(occ, p.opacity);
                        } else {
                            o.occurrence_opacity.remove(&occ);
                        }
                    }
                }
            }
        }
        self.overrides = (!o.is_empty()).then(|| Arc::new(o));
        self.seen = Some((record.cloned(), self.preview.clone()));
    }
}

impl DocLayer for DisplayLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, _out: &mut LayerOut<'_>) {
        // Handed over at the end of the frame that set it; never kept for a later dialog.
        self.pending = None;
        self.refresh(cx.env().design);
    }
}

fn create_layer() -> Box<dyn DocLayer> {
    Box::new(DisplayLayer::default())
}

/// Sets (or with `None` clears) the live slider value of the active document.
fn set_preview(cx: &mut AppCx<'_>, preview: Option<OpacityPreview>) {
    if let Some(l) = cx.doc_layer::<DisplayLayer>()
        && l.preview != preview
    {
        l.preview = preview;
        cx.request_repaint();
    }
}

// ---- commands and menus ------------------------------------------------------------------------

fn xray_on(env: &CmdEnv<'_>) -> bool {
    env.view_flags.contains(XRAY_FLAG)
}

fn set_xray(cx: &mut AppCx<'_>, on: bool) {
    cx.set_view_flag(XRAY_FLAG, on);
}

fn opacity_enabled(env: &CmdEnv<'_>) -> Enablement {
    if opacity_targets(env).is_empty() {
        Enablement::disabled("Select bodies or components")
    } else {
        Enablement::Enabled
    }
}

fn ghost_enabled(env: &CmdEnv<'_>) -> Enablement {
    if ghost_targets(env).is_empty() {
        Enablement::disabled("Select components, or bodies inside a component")
    } else {
        Enablement::Enabled
    }
}

fn ghost_on(env: &CmdEnv<'_>) -> bool {
    let occs = ghost_targets(env);
    let d = data(env.design);
    !occs.is_empty() && occs.iter().all(|o| d.ghost.contains(&o.0))
}

fn set_ghost(cx: &mut AppCx<'_>, on: bool) {
    let occs = ghost_targets(&cx.env());
    set_ghosted(cx, &occs, on);
}

/// Adds Opacity Control and Ghost to the viewport context menu (the marking menu's overflow
/// list) when the selection has something they act on. The browser rows have their own entries
/// ([`browser_menu`]).
#[derive(Debug)]
struct DisplayMenu;

impl ContextMenuProvider for DisplayMenu {
    fn fill(&self, env: &CmdEnv<'_>, target: &ContextTarget<'_>, out: &mut Vec<CmdId>) {
        if !matches!(target, ContextTarget::Viewport(_)) {
            return;
        }
        if !targets_of(env, env.selection.items()).is_empty() {
            out.push(OPACITY_CMD);
        }
        if !ghost_targets(env).is_empty() {
            out.push(GHOST_CMD);
        }
    }
}

/// Registers the commands, the context-menu entries and the document layer.
pub(crate) fn register(r: &mut Registrar<'_>) {
    r.doc_layer(DocLayerDef {
        id: LAYER_ID,
        create: create_layer,
    });
    r.command(
        CommandDef::new(
            XRAY_CMD.0,
            "X-ray",
            CmdAction::Toggle {
                get: xray_on,
                set: set_xray,
            },
        )
        .with_tooltip(
            "See through the bodies: draw them translucent, with their hidden edges (shaded \
             visual styles)",
        )
        .with_icon(crate::icons::cmd::VIEW_XRAY)
        .with_keywords(&[
            "xray",
            "x-ray",
            "see through",
            "transparent",
            "translucent",
            "visual style",
        ]),
    );
    r.command(
        CommandDef::new(
            OPACITY_CMD.0,
            "Opacity Control…",
            CmdAction::StartTool(start_opacity_tool),
        )
        .with_tooltip("Make the selected bodies or components translucent (0–100 %)")
        .with_icon(crate::icons::cmd::VIEW_OPACITY)
        .with_keywords(&[
            "opacity",
            "transparency",
            "translucent",
            "see through",
            "alpha",
        ])
        .with_enabler(Enabler::When(opacity_enabled)),
    );
    r.command(
        CommandDef::new(
            GHOST_CMD.0,
            "Ghost",
            CmdAction::Toggle {
                get: ghost_on,
                set: set_ghost,
            },
        )
        .with_tooltip(
            "Draw the selected components as translucent ghosts that cannot be selected in the \
             canvas (the browser still can)",
        )
        .with_icon(crate::icons::cmd::VIEW_GHOST)
        .with_keywords(&["ghost", "ghosting", "translucent", "context", "component"])
        .with_enabler(Enabler::When(ghost_enabled)),
    );
    r.context_menu(Box::new(DisplayMenu));
}

// ---- the Opacity Control dialog ----------------------------------------------------------------

/// The Opacity Control dialog (Fusion's "Opacity Control"): one slider for the bodies and
/// components it was opened on. Dragging previews (no undo entry); OK commits one batch
/// ("Opacity"), Cancel / Esc restores the view.
#[derive(Debug)]
pub struct OpacityTool {
    targets: Vec<DisplayTarget>,
    percent: f64,
    /// The targets had different opacities when the dialog opened.
    mixed: bool,
}

impl OpacityTool {
    /// The dialog for `init`'s targets ([`opacity_targets`]), starting at the first target's
    /// opacity.
    pub fn new(init: &ToolInit<'_>) -> OpacityTool {
        let env = &init.env;
        let targets = env
            .doc_layer::<DisplayLayer>()
            .and_then(|l| l.pending.clone())
            .unwrap_or_else(|| targets_of(env, init.preselection));
        let values: Vec<f32> = targets.iter().map(|t| opacity_of(env.design, *t)).collect();
        let first = values.first().copied().unwrap_or(1.0);
        OpacityTool {
            mixed: values.iter().any(|v| v.to_bits() != first.to_bits()),
            percent: percent(first),
            targets,
        }
    }

    /// What the dialog edits.
    pub fn targets(&self) -> &[DisplayTarget] {
        &self.targets
    }

    /// The slider value, percent.
    pub fn percent(&self) -> f64 {
        self.percent
    }

    /// Sets the slider value (tests and scripts; the view previews it from the next frame).
    pub fn set_percent(&mut self, p: f64) {
        self.percent = p.clamp(0.0, 100.0).round();
    }

    fn preview(&self) -> OpacityPreview {
        OpacityPreview {
            targets: self.targets.clone(),
            opacity: opacity_of_percent(self.percent),
        }
    }
}

fn start_opacity_tool(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(OpacityTool::new(init))
}

impl Tool for OpacityTool {
    fn id(&self) -> CmdId {
        OPACITY_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Opacity Control".into()
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(l) = cx.app().doc_layer::<DisplayLayer>() {
            l.pending = None;
        }
    }

    fn input(&mut self, _ev: &ViewportEvent, _cx: &mut ToolCx<'_>) -> InputResult {
        // The canvas stays navigable; the targets are fixed when the dialog opens.
        InputResult::Ignored
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        let preview = self.preview();
        set_preview(cx.app(), Some(preview));
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let (label, ok) = {
            let env = cx.env();
            let label = targets_label(env.design, &self.targets);
            let ok = if self.targets.is_empty() {
                Enablement::disabled("Select bodies or components first")
            } else {
                Enablement::Enabled
            };
            (label, ok)
        };
        let mixed = self.mixed;
        let mut percent = self.percent;
        let action = DialogFrame::new("Opacity Control")
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.label(label);
                slider(ui, &mut percent);
                if mixed {
                    ui.weak("The selection had different opacities; OK gives them all this one.");
                }
            });
        if percent.to_bits() != self.percent.to_bits() {
            self.set_percent(percent);
            self.mixed = false;
            let preview = self.preview();
            set_preview(cx.app(), Some(preview));
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some("Opacity Control: drag the slider, then OK (Enter) or Esc".into())
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        set_preview(cx.app(), None);
        if reason != FinishReason::Commit {
            return None;
        }
        let commands = opacity_commands(
            cx.env().design,
            &self.targets,
            opacity_of_percent(self.percent),
        );
        (!commands.is_empty()).then(|| CommitBatch {
            label: OPACITY_LABEL.to_owned(),
            commands,
        })
    }
}

/// The "Opacity" slider row (0–100 %, whole percent, with its number field). Returns the
/// slider's response.
fn slider(ui: &mut egui::Ui, percent: &mut f64) -> egui::Response {
    ui.horizontal(|ui| {
        let label = ui.label("Opacity");
        ui.add(
            egui::Slider::new(percent, 0.0..=100.0)
                .step_by(1.0)
                .fixed_decimals(0)
                .suffix(" %"),
        )
        .labelled_by(label.id)
        .on_hover_text("100 % is opaque, 0 % invisible")
    })
    .inner
}

// ---- Properties panel row and browser entries ----------------------------------------------------

/// The opacity slider for the selected bodies and components (the Properties panel, UI-31):
/// nothing without such a selection. Dragging previews; the release commits one undo step.
pub fn opacity_row(ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
    let (targets, stored) = {
        let env = cx.env();
        let targets = targets_of(&env, env.selection.items());
        let stored = targets.first().map(|t| opacity_of(env.design, *t));
        (targets, stored)
    };
    let Some(stored) = stored else {
        return;
    };
    let live = cx
        .doc_layer::<DisplayLayer>()
        .and_then(|l| l.preview.clone())
        .filter(|p| p.targets == targets);
    let mut value = percent(live.as_ref().map_or(stored, |p| p.opacity));
    let r = slider(ui, &mut value);
    if r.changed() {
        set_preview(
            cx,
            Some(OpacityPreview {
                targets: targets.clone(),
                opacity: opacity_of_percent(value),
            }),
        );
    }
    // One undo step per gesture: a drag or a click commits on release, a typed value or an
    // arrow key at once (no button is down).
    let pointer_down = ui.input(|i| i.pointer.any_down());
    let released = r.drag_stopped() || r.clicked();
    let done = released || (r.changed() && !pointer_down);
    if done {
        let commands = opacity_commands(cx.env().design, &targets, opacity_of_percent(value));
        set_preview(cx, None);
        if !commands.is_empty() {
            cx.submit(CommitBatch {
                label: OPACITY_LABEL.to_owned(),
                commands,
            });
        }
    }
}

/// The opacity target of a browser row (`kind`/`rest` of its key: `body/<feature>:<slot>`,
/// `occ/<id>`).
fn row_target(
    env: &CmdEnv<'_>,
    kind: &str,
    body: Option<BodyId>,
    occ: Option<OccurrenceId>,
) -> Option<DisplayTarget> {
    match kind {
        "body" => body
            .filter(|b| env.evaluated.body(*b).is_some())
            .map(DisplayTarget::Body),
        "occ" => occ
            .filter(|o| env.design.occurrence(*o).is_some())
            .map(DisplayTarget::Occurrence),
        _ => None,
    }
}

/// Entries of a body or occurrence row's context menu: "Opacity Control…" (for the selection if
/// the row is in it, else for the row) and, on an occurrence, the "Ghost" check. `body` / `occ`
/// is the row's parsed id.
pub(crate) fn browser_menu(
    kind: &str,
    body: Option<BodyId>,
    occ: Option<OccurrenceId>,
    ui: &mut egui::Ui,
    cx: &mut AppCx<'_>,
) {
    let (targets, ghost) = {
        let env = cx.env();
        let Some(row) = row_target(&env, kind, body, occ) else {
            return;
        };
        let selected = targets_of(&env, env.selection.items());
        let targets = if selected.contains(&row) {
            selected
        } else {
            vec![row]
        };
        let ghost = occ
            .filter(|_| kind == "occ")
            .map(|o| (o, is_ghosted(env.design, o)));
        (targets, ghost)
    };
    ui.separator();
    if ui
        .button("Opacity Control…")
        .on_hover_text("Make it translucent (0–100 %)")
        .clicked()
    {
        if let Some(l) = cx.doc_layer::<DisplayLayer>() {
            l.pending = Some(targets);
        }
        cx.run_command(OPACITY_CMD);
        ui.close();
    }
    if let Some((o, on)) = ghost {
        let mut checked = on;
        if ui
            .checkbox(&mut checked, "Ghost")
            .on_hover_text("Draw it as a translucent ghost that cannot be selected in the canvas")
            .clicked()
        {
            set_ghosted(cx, &[o], checked);
            ui.close();
        }
    }
}

/// Row marks: a ghosted occurrence and a translucent body or occurrence get a mark after the
/// label (with the value as tooltip).
pub(crate) fn decorate(
    env: &CmdEnv<'_>,
    kind: &str,
    body: Option<BodyId>,
    occ: Option<OccurrenceId>,
    out: &mut crate::browser::RowDecoration,
) {
    use crate::browser::{RowItem, RowItemKind};
    let Some(t) = row_target(env, kind, body, occ) else {
        return;
    };
    if let DisplayTarget::Occurrence(o) = t
        && is_ghosted(env.design, o)
    {
        out.items.push(RowItem {
            id: "view.ghosted",
            icon: crate::icons::cmd::VIEW_GHOST,
            fallback: "◌",
            label: "Ghosted".to_owned(),
            kind: RowItemKind::Mark,
        });
    }
    let a = opacity_of(env.design, t);
    if a < 1.0 {
        out.items.push(RowItem {
            id: "view.opacity",
            icon: crate::icons::cmd::VIEW_OPACITY,
            fallback: "◐",
            label: format!("Opacity {} %", percent(a)),
            kind: RowItemKind::Mark,
        });
    }
}

#[cfg(test)]
mod tests {
    #![allow(
        clippy::unwrap_used,
        clippy::float_cmp,
        reason = "test code, exact values"
    )]
    use super::*;
    use amg_core::Transform;
    use amg_doc::Document;

    fn doc_with_occurrences(n: usize) -> (Document, Vec<OccurrenceId>) {
        let mut doc = Document::new("d");
        let root = doc.design().root();
        for i in 0..n {
            doc.apply(Command::NewComponent {
                parent: root,
                name: format!("C{i}"),
                transform: Transform::IDENTITY,
            })
            .unwrap();
        }
        let occs = doc.design().occurrences().map(|(id, _)| id).collect();
        (doc, occs)
    }

    #[test]
    fn opacity_and_ghost_write_one_record_and_remove_it_when_back_to_default() {
        let (mut doc, occs) = doc_with_occurrences(2);
        let t = [DisplayTarget::Occurrence(occs[0])];
        let cmds = opacity_commands(doc.design(), &t, 0.4);
        assert!(matches!(cmds[..], [Command::AddExt { .. }]));
        for c in cmds {
            doc.apply(c).unwrap();
        }
        assert_eq!(occurrence_opacity(doc.design(), occs[0]), 0.4);
        assert_eq!(occurrence_opacity(doc.design(), occs[1]), 1.0);
        assert!(
            opacity_commands(doc.design(), &t, 0.4).is_empty(),
            "no change"
        );
        let g = ghost_command(doc.design(), &[occs[1]], true).unwrap();
        assert!(matches!(
            g,
            Command::SetExt {
                record: Some(_),
                ..
            }
        ));
        doc.apply(g).unwrap();
        assert!(is_ghosted(doc.design(), occs[1]));
        let o = stored_overrides(doc.design());
        assert_eq!(o.path(&[occs[0]]), (0.4, false));
        assert_eq!(o.path(&[occs[1]]), (1.0, true));
        // Back to the defaults: the record goes away.
        for c in opacity_commands(doc.design(), &t, 1.0) {
            doc.apply(c).unwrap();
        }
        doc.apply(ghost_command(doc.design(), &[occs[1]], false).unwrap())
            .unwrap();
        assert!(display_key(doc.design()).is_none());
        assert!(stored_overrides(doc.design()).is_empty());
    }

    #[test]
    fn records_read_robustly_and_write_compactly() {
        let d: Data = serde_json::from_str(r#"{"opacity":{"5":0.4}}"#).unwrap();
        assert_eq!(d.opacity[&5], 0.4);
        assert!(d.ghost.is_empty());
        assert_eq!(
            serde_json::to_string(&d).unwrap(),
            r#"{"opacity":{"5":0.4}}"#
        );
        // Through a JSON value (as the record stores it) the value stays short.
        let mut v = Data::default();
        v.opacity.insert(5, stored(0.4_f32));
        let text = serde_json::to_value(&v).unwrap().to_string();
        assert_eq!(text, r#"{"opacity":{"5":0.4}}"#);
        let g: Data = serde_json::from_str(r#"{"ghost":[3]}"#).unwrap();
        assert_eq!(serde_json::to_string(&g).unwrap(), r#"{"ghost":[3]}"#);
        // A newer or damaged record reads as empty.
        assert!(serde_json::from_str::<Data>(r#"{"opacity":"x"}"#).is_err());
    }

    #[test]
    fn paths_multiply_and_percent_rounds() {
        let o = DisplayOverrides {
            occurrence_opacity: [(OccurrenceId(1), 0.5), (OccurrenceId(2), 0.5)].into(),
            ghosted: [OccurrenceId(3)].into(),
            body_opacity: BTreeMap::new(),
        };
        assert_eq!(o.path(&[OccurrenceId(1), OccurrenceId(2)]), (0.25, false));
        assert_eq!(o.path(&[OccurrenceId(3), OccurrenceId(9)]), (1.0, true));
        assert_eq!(o.path(&[]), (1.0, false));
        assert_eq!(opacity_of_percent(40.0), 0.4);
        assert_eq!(opacity_of_percent(140.0), 1.0);
        assert_eq!(percent(0.4), 40.0);
    }
}
