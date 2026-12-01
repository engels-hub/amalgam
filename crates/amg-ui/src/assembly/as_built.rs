//! The As-built Joint and Rigid Group tools (S06 §7, ASM-05): Fusion's commands of the same
//! names.
//!
//! **As-built Joint** (`assembly.as_built_joint`, also the editor of its nodes): for
//! components that are already where they belong. One panel, as in Fusion:
//! - **Components**: *Component 1* and *Component 2*, picked by clicking one of their bodies
//!   (the occurrence directly in the active component; a body of the active component itself
//!   stands for it). Preselected components fill them.
//! - **Position**: the joint origin, a snap selection on the geometry of either component
//!   ([`super::snap`]: hover shows the keypoints, a click keeps one).
//! - **Motion**: the type pictograms, the rotation / slide axis and the pin-slot slide axis.
//! - **Limits** (collapsed): minimum, maximum and rest per value.
//! - **Animate** plays the joint's motion in the preview until *Stop*.
//!
//! Nothing moves: the component the origin is on is the joint's "to" side, the other one gets
//! the same frame captured in its own space ([`amg_features::assembly::as_built_joint`]). OK
//! commits one undo entry "As-built Joint": `AddFeature`, plus `SetOccurrenceTransforms` that
//! writes the displayed placement of a joined component with an uncaptured move (so a later
//! Revert does not pull the joint apart). Editing re-captures only when a component or the
//! position changed.
//!
//! **Rigid Group** (`assembly.rigid_group`, also its editor): *Components*, a multi-selection
//! (a click on a body toggles its component). OK commits "Rigid Group": `AddFeature` of the
//! group captured from the displayed placements, plus `SetOccurrenceTransforms` for members
//! with an uncaptured move. Neither tool asks the position guard (note §3.5: they need no
//! prompt).

use std::borrow::Cow;
use std::sync::Arc;
use std::time::Instant;

use amg_core::Transform;
use amg_doc::joints::{JointAxis, JointEval, JointKind, JointState, ValueSel, snap_placement};
use amg_doc::{
    Command, ComponentId, Design, FeatureBox, FeatureId, OccPath, OccurrenceId, Placements,
};
use amg_features::assembly::{
    AsBuiltJointFeature, JointOrigin, RigidGroupFeature, as_built_joint, origin_frame_in,
    rigid_group,
};

use super::joint::{
    ANIMATE_PERIOD_S, LimitRow, SnapMove, animated_values, axes_ui, context_path, limit_rows,
    limits_problem, limits_ui, origin_text, preview_placements, release_preview, type_buttons,
};
use super::snap::{SNAP_FILTER, Snap, SnapPicker, draw_snap};
use crate::app::{CmdEnv, CommitBatch};
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::pick::{PickHitUi, PickMode, PickTarget, PickTicket};
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame};

/// The As-built Joint command.
pub const AS_BUILT_JOINT_CMD: CmdId = CmdId("assembly.as_built_joint");
/// The Rigid Group command.
pub const RIGID_GROUP_CMD: CmdId = CmdId("assembly.rigid_group");

/// Accessible names of the dialogs' widgets (Component 1 / 2, Animate, Stop, the limit fields
/// and the axis choices are those of [`super::joint::labels`]).
pub mod labels {
    /// Section heading and the Rigid Group's multi-selection.
    pub const COMPONENTS: &str = "Components";
    /// The As-built Joint's snap selection.
    pub const POSITION: &str = "Position";
    /// Section heading.
    pub const MOTION: &str = "Motion";
    /// Collapsing section.
    pub const LIMITS: &str = "Limits";
    /// Removes a member from the Rigid Group, followed by its name.
    pub const REMOVE: &str = "Remove";
}

/// What a click picks in the As-built Joint dialog.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AsBuiltSel {
    /// Component 1 (index 0) or Component 2 (index 1).
    Component(usize),
    /// The joint origin.
    Position,
}

/// The occurrence path (from the root) a picked target stands for, at the level of the
/// active component's children: a picked body of an occurrence gives its occurrence directly
/// in `ctx_path`'s component, a body of that component itself gives `ctx_path`. `None` for
/// geometry outside the context.
fn component_of_target(
    env: &CmdEnv<'_>,
    ctx_path: &[OccurrenceId],
    t: PickTarget,
) -> Option<OccPath> {
    let full: OccPath = match t {
        PickTarget::Body { instance, .. } => env.instance_paths.get(instance as usize)?.clone(),
        PickTarget::Occurrence(o) => {
            let occ = env.design.occurrence(o)?;
            let mut p = env
                .evaluated
                .placements()
                .paths_of(occ.parent)
                .into_iter()
                .next()?;
            p.push(o);
            p
        }
        _ => return None,
    };
    let rest = full.strip_prefix(ctx_path)?;
    Some([ctx_path, &rest[..rest.len().min(1)]].concat())
}

/// The first body hit of a pick.
fn body_hit(hits: &[PickHitUi]) -> Option<PickTarget> {
    hits.iter()
        .find(|h| {
            matches!(
                h.target,
                PickTarget::Body { .. } | PickTarget::Occurrence(_)
            )
        })
        .map(|h| h.target)
}

/// A component's name for the dialog: the occurrence's name, else its component's (the
/// design's name for the context itself).
fn component_label(design: &Design, path: &[OccurrenceId]) -> String {
    match path.last().and_then(|o| design.occurrence(*o)) {
        Some(o) => o.name.clone().unwrap_or_else(|| {
            design
                .component(o.component)
                .map(|c| c.name.clone())
                .unwrap_or_default()
        }),
        None => design.meta().name.clone(),
    }
}

/// `SetOccurrenceTransforms` writing the displayed placement of every occurrence of `occs`
/// that has an uncaptured move, if any.
fn settle_pending(env: &CmdEnv<'_>, occs: &[OccurrenceId]) -> Option<Command> {
    let pending = env.design.pending_positions();
    let mut moves: Vec<(OccurrenceId, Transform)> = Vec::new();
    for o in occs {
        if pending.get(*o).is_some()
            && !moves.iter().any(|(m, _)| m == o)
            && let Some(local) = env.evaluated.placements().local(*o)
        {
            moves.push((*o, local));
        }
    }
    (!moves.is_empty()).then_some(Command::SetOccurrenceTransforms { moves })
}

/// A selection row: label, the current value as a selectable label carrying the row's
/// accessible name, and a clear button. Returns (clicked, cleared).
fn selection_row(
    ui: &mut egui::Ui,
    label: &str,
    text: String,
    active: bool,
    set: bool,
) -> (bool, bool) {
    let mut out = (false, false);
    ui.horizontal(|ui| {
        ui.label(label);
        let r = ui.selectable_label(active, text);
        r.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Button, true, active, label));
        out.0 = r.clicked();
        out.1 = set && ui.small_button("✕").on_hover_text("Clear").clicked();
    });
    out
}

// ---- As-built Joint ---------------------------------------------------------------------------

/// A playing (or frozen) animation: phase in cycles.
#[derive(Copy, Clone, Debug, PartialEq)]
struct Anim {
    phase: f64,
    last: Option<Instant>,
    frozen: bool,
}

/// The As-built Joint tool (see the module docs).
#[derive(Debug)]
pub struct AsBuiltJointTool {
    edit: Option<(FeatureId, AsBuiltJointFeature)>,
    context: ComponentId,
    ctx_path: OccPath,
    /// Component 1 and Component 2 (paths from the root).
    comps: [Option<OccPath>; 2],
    /// The picked origin (path from the root) and its world frame when picked.
    origin: Option<(JointOrigin, Option<Transform>)>,
    active: Option<AsBuiltSel>,
    kind: JointKind,
    motion_axis: JointAxis,
    slide_axis: JointAxis,
    limits: Vec<LimitRow>,
    picker: SnapPicker,
    click: Option<(PickTicket, usize)>,
    animation: Option<Anim>,
    dirty: bool,
    shown: bool,
    last_overlay: Option<Arc<Placements>>,
    units: amg_doc::UnitPrefs,
}

impl AsBuiltJointTool {
    fn new(init: &ToolInit<'_>) -> AsBuiltJointTool {
        let env = &init.env;
        let mut t = AsBuiltJointTool {
            edit: None,
            context: env.active_component,
            ctx_path: Vec::new(),
            comps: [None, None],
            origin: None,
            active: Some(AsBuiltSel::Component(0)),
            kind: JointKind::Rigid,
            motion_axis: JointAxis::Z,
            slide_axis: JointAxis::X,
            limits: Vec::new(),
            picker: SnapPicker::default(),
            click: None,
            animation: None,
            dirty: false,
            shown: false,
            last_overlay: None,
            units: env.design.meta().default_units.clone(),
        };
        if let Some(id) = init.edit
            && let Some((_, node)) = env.design.timeline().node(id)
            && let Some(f) = node.feature.downcast_ref::<AsBuiltJointFeature>()
        {
            t.context = node.context;
            t.load(env, id, f);
        } else {
            t.ctx_path = context_path(env.evaluated, t.context);
            for item in init.preselection {
                if let Some(p) = component_of_target(env, &t.ctx_path, item.target)
                    && !t.comps.iter().flatten().any(|c| *c == p)
                    && let Some(slot) = t.comps.iter().position(Option::is_none)
                {
                    t.comps[slot] = Some(p);
                }
            }
            t.active = t.next_unset();
        }
        t.limits = limit_rows(t.kind, &t.limits);
        t
    }

    fn load(&mut self, env: &CmdEnv<'_>, id: FeatureId, f: &AsBuiltJointFeature) {
        let params = env.design.params();
        self.ctx_path = context_path(env.evaluated, self.context);
        let root = |p: &[OccurrenceId]| [self.ctx_path.as_slice(), p].concat();
        let mut origin = f.origin.clone();
        origin.path = root(&f.origin.path);
        let frame = origin_frame_in(env.design, env.evaluated, &origin).ok();
        let origin_comp = root(&f.origin.path[..f.origin.path.len().min(1)]);
        let other_comp = root(&f.other[..f.other.len().min(1)]);
        self.comps = [Some(other_comp), Some(origin_comp)];
        self.origin = Some((origin, frame));
        self.active = None;
        self.kind = f.kind;
        self.motion_axis = f.motion_axis;
        self.slide_axis = f.slide_axis.unwrap_or(JointAxis::X);
        self.limits = f
            .limits
            .iter()
            .map(|(v, s)| LimitRow::of(*v, s, params))
            .collect();
        self.edit = Some((id, f.clone()));
    }

    fn next_unset(&self) -> Option<AsBuiltSel> {
        match self.comps.iter().position(Option::is_none) {
            Some(i) => Some(AsBuiltSel::Component(i)),
            None if self.origin.is_none() => Some(AsBuiltSel::Position),
            None => None,
        }
    }

    // ---- scripting / tests ----

    /// Component 1 (index 0) or Component 2 (index 1): its path from the root.
    pub fn component(&self, i: usize) -> Option<&OccPath> {
        self.comps.get(i)?.as_ref()
    }

    /// Sets a component (path from the root) as if clicked, and moves on.
    pub fn set_component(&mut self, i: usize, path: OccPath) {
        self.comps[i] = Some(path);
        self.active = self.next_unset();
        self.changed();
    }

    /// The picked joint origin (path from the root).
    pub fn position(&self) -> Option<&JointOrigin> {
        self.origin.as_ref().map(|(o, _)| o)
    }

    /// Sets the joint origin as if clicked, and moves on.
    pub fn set_position(&mut self, snap: &Snap) {
        self.origin = Some((snap.origin(), Some(snap.frame)));
        self.active = self.next_unset();
        self.changed();
    }

    /// The selection that takes the next click.
    pub fn active(&self) -> Option<AsBuiltSel> {
        self.active
    }

    /// The hover keypoints and snap (tests).
    pub fn picker(&self) -> &SnapPicker {
        &self.picker
    }

    /// The joint type.
    pub fn kind(&self) -> JointKind {
        self.kind
    }

    /// Changes the joint type (limits of values the new type lacks are dropped).
    pub fn set_kind(&mut self, kind: JointKind) {
        if kind != self.kind {
            self.kind = kind;
            self.limits = limit_rows(kind, &self.limits);
            self.changed();
        }
    }

    /// Turns a limit of `value` on with `text` (`which`: 0 min, 1 max, 2 rest), or off.
    pub fn set_limit(&mut self, value: ValueSel, which: usize, text: Option<&str>) {
        if let Some(row) = self.limits.iter_mut().find(|r| r.value == value) {
            row.on[which] = text.is_some();
            if let Some(t) = text {
                t.clone_into(&mut row.fields[which].text);
            }
            self.dirty = true;
        }
    }

    /// Starts playing the motion.
    pub fn start_animation(&mut self) {
        self.animation = Some(Anim {
            phase: 0.0,
            last: None,
            frozen: false,
        });
        self.dirty = true;
    }

    /// Shows the animation frozen at `phase` cycles (scripts and tests).
    pub fn set_animation_phase(&mut self, phase: f64) {
        self.animation = Some(Anim {
            phase,
            last: None,
            frozen: true,
        });
        self.dirty = true;
    }

    /// Whether the motion is being played.
    pub fn animating(&self) -> bool {
        self.animation.is_some()
    }

    /// Stops the animation (the preview goes away: nothing moves).
    pub fn stop_animation(&mut self) {
        if self.animation.take().is_some() {
            self.dirty = true;
        }
    }

    /// The placements of the last preview sent to the scene (`None` while not animating).
    pub fn preview_placements(&self) -> Option<&Arc<Placements>> {
        self.last_overlay.as_ref()
    }

    fn changed(&mut self) {
        self.stop_animation();
        self.dirty = true;
    }

    // ---- the feature ----

    fn rel<'p>(&self, p: &'p [OccurrenceId]) -> Result<&'p [OccurrenceId], String> {
        p.strip_prefix(self.ctx_path.as_slice())
            .ok_or_else(|| "Pick components inside the active component".to_owned())
    }

    /// The joint origin's component and the other one (paths from the root).
    fn sides(&self) -> Result<(&JointOrigin, &OccPath), String> {
        let (Some(c1), Some(c2)) = (&self.comps[0], &self.comps[1]) else {
            return Err("Select both components".into());
        };
        let (r1, r2) = (self.rel(c1)?, self.rel(c2)?);
        if r1 == r2 {
            return Err("Select two different components".into());
        }
        let (origin, _) = self
            .origin
            .as_ref()
            .ok_or("Select the position of the joint")?;
        let on = |c: &[OccurrenceId]| !c.is_empty() && origin.path.starts_with(c);
        // A component deeper than the context wins over the context itself (which is a
        // prefix of every path).
        if on(c1) {
            Ok((origin, c2))
        } else if on(c2) {
            Ok((origin, c1))
        } else if origin.path == self.ctx_path && (r1.is_empty() || r2.is_empty()) {
            Ok((origin, if r1.is_empty() { c2 } else { c1 }))
        } else {
            Err("Pick the position on Component 1 or Component 2".into())
        }
    }

    /// The feature as it would be committed (`preview`: limit expressions as typed).
    fn feature(&self, env: &CmdEnv<'_>, preview: bool) -> Result<AsBuiltJointFeature, String> {
        let (origin, other) = self.sides()?;
        let rel_origin = self.rel(&origin.path)?.to_vec();
        let rel_other = self.rel(other)?.to_vec();
        let kept = self
            .edit
            .as_ref()
            .filter(|(_, old)| old.origin.path == rel_origin && old.other == rel_other)
            .filter(|(_, old)| old.origin.at == origin.at && old.origin.align == origin.align)
            .map(|(_, old)| old.clone());
        let mut f = match kept {
            Some(f) => f,
            None => as_built_joint(
                env.design,
                env.evaluated,
                self.context,
                self.kind,
                origin,
                other,
            )
            .map_err(|e| e.to_string())?,
        };
        f.kind = self.kind;
        f.motion_axis = self.motion_axis;
        f.slide_axis = (self.kind == JointKind::PinSlot).then_some(self.slide_axis);
        f.limits = self
            .limits
            .iter()
            .filter_map(|r| Some((r.value, r.spec(preview)?)))
            .collect();
        Ok(f)
    }

    /// Why OK is disabled, if it is.
    pub fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        let f = match self.feature(env, true) {
            Ok(f) => f,
            Err(e) => return Some(e),
        };
        if let Some(e) = limits_problem(&self.limits, env.design.params(), &self.units) {
            return Some(e);
        }
        amg_doc::Feature::validate(&f).err().map(|e| e.to_string())
    }

    /// The commit for the dialog's state, or `None` if OK is not possible (or nothing
    /// changed in an edit).
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        if self.problem(env).is_some() {
            return None;
        }
        let feature = self.feature(env, false).ok()?;
        let firsts: Vec<OccurrenceId> = [&feature.origin.path, &feature.other]
            .iter()
            .filter_map(|p| p.first().copied())
            .collect();
        let mut commands = Vec::new();
        let label = match &self.edit {
            None => {
                commands.push(Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context: self.context,
                    name: None,
                });
                "As-built Joint"
            }
            Some((id, old)) => {
                if feature != *old {
                    commands.push(Command::EditFeature {
                        id: *id,
                        feature: FeatureBox::new(feature),
                    });
                }
                let params = env.design.params();
                for (p, expr) in self
                    .limits
                    .iter()
                    .flat_map(|r| {
                        r.fields
                            .iter()
                            .zip(r.on)
                            .filter_map(|(f, on)| on.then_some(f))
                    })
                    .filter_map(|f| f.changed(params))
                {
                    commands.push(Command::SetParamExpr { id: p, expr });
                }
                "Edit As-built Joint"
            }
        };
        if !commands.is_empty() {
            commands.extend(settle_pending(env, &firsts));
        }
        (!commands.is_empty()).then(|| CommitBatch {
            label: label.into(),
            commands,
        })
    }

    /// The animated placement of the "from" side (the component without the origin) at
    /// `values`, if it is free to move.
    fn animated_move(&self, env: &CmdEnv<'_>, values: &JointState) -> Option<SnapMove> {
        let f = self.feature(env, true).ok()?;
        let (origin, _) = self.sides().ok()?;
        let world = origin_frame_in(env.design, env.evaluated, origin).ok()?;
        let place = env.evaluated.world_transform(&origin.path)?;
        let j = JointEval {
            kind: f.kind,
            motion_axis: f.motion_axis,
            slide_axis: f.slide_axis,
            a_path: f.origin.path.clone(),
            a: place.inverse() * world,
            b_path: f.other.clone(),
            b: f.captured,
            limits: Vec::new(),
        };
        let b0 = *j.b_path.first()?;
        if env.design.occurrence(b0).is_none_or(|o| o.grounded) {
            return None;
        }
        let local = snap_placement(&j, env.evaluated.placements(), values).ok()?;
        Some((b0, local))
    }

    fn push_overlay(&mut self, cx: &mut ToolCx<'_>) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let env = cx.env();
        let overlay = self.animation.and_then(|a| {
            let values = animated_values(
                self.kind,
                &self.limits,
                env.design.params(),
                &self.units,
                a.phase,
            );
            let m = self.animated_move(&env, &values)?;
            preview_placements(env.design, m)
        });
        if overlay.is_none() && !self.shown {
            return;
        }
        self.shown = overlay.is_some();
        self.last_overlay.clone_from(&overlay);
        cx.app().set_placement_overlay(overlay);
    }

    fn on_component_hits(&mut self, env: &CmdEnv<'_>, i: usize, hits: &[PickHitUi]) {
        if let Some(t) = body_hit(hits)
            && let Some(p) = component_of_target(env, &self.ctx_path, t)
        {
            self.set_component(i, p);
        }
    }
}

impl Tool for AsBuiltJointTool {
    fn id(&self) -> CmdId {
        AS_BUILT_JOINT_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.edit.is_some() {
            "Edit As-built Joint".into()
        } else {
            "As-built Joint".into()
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match (ev, self.active) {
            (
                ViewportEvent::Click {
                    button: egui::PointerButton::Primary,
                    pos,
                    ..
                },
                Some(AsBuiltSel::Component(i)),
            ) => {
                let t = cx.pick_point(*pos, PickMode::Nearest);
                self.click = Some((t, i));
                InputResult::Consumed
            }
            (
                ViewportEvent::Click {
                    button: egui::PointerButton::Primary,
                    pos,
                    ..
                },
                Some(AsBuiltSel::Position),
            ) => {
                self.picker.click(cx, *pos);
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        let _span = tracing::debug_span!("amg_ui.assembly.as_built_joint").entered();
        if let Some((t, i)) = self.click
            && let Some(hits) = cx.poll_pick(t)
        {
            self.click = None;
            let env = cx.env();
            self.on_component_hits(&env, i, &hits);
        }
        if let Some(Some(s)) = self.picker.poll_click(cx)
            && self.active == Some(AsBuiltSel::Position)
        {
            self.set_position(&s);
            self.picker.clear();
        }
        if self.active == Some(AsBuiltSel::Position) {
            if self.picker.update_hover(cx) {
                cx.app().request_repaint();
            }
        } else {
            self.picker.clear();
        }
        if let Some(a) = &mut self.animation
            && !a.frozen
        {
            let now = Instant::now();
            if let Some(last) = a.last {
                let step = now.duration_since(last).as_secs_f64() / ANIMATE_PERIOD_S;
                a.phase = (a.phase + step).rem_euclid(1.0);
            }
            a.last = Some(now);
            self.dirty = true;
            cx.app().request_repaint();
        }
        self.push_overlay(cx);
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        if cx.camera().is_some() {
            self.picker.draw(out);
        }
        if let Some((_, Some(f))) = &self.origin {
            draw_snap(out, f);
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        use super::joint::labels as jl;
        let env = cx.env();
        let params = env.design.params().clone();
        let problem = self.problem(&env);
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let title = if self.edit.is_some() {
            "Edit As-built Joint"
        } else {
            "As-built Joint"
        };
        let names: [String; 2] = std::array::from_fn(|i| {
            self.comps[i]
                .as_ref()
                .map_or_else(|| "Select".to_owned(), |p| component_label(env.design, p))
        });
        let action = DialogFrame::new(title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.strong(labels::COMPONENTS);
                for (i, label) in [jl::COMPONENT_1, jl::COMPONENT_2].into_iter().enumerate() {
                    let active = self.active == Some(AsBuiltSel::Component(i));
                    let (clicked, cleared) =
                        selection_row(ui, label, names[i].clone(), active, self.comps[i].is_some());
                    if clicked {
                        self.active = Some(AsBuiltSel::Component(i));
                    }
                    if cleared {
                        self.comps[i] = None;
                        self.active = Some(AsBuiltSel::Component(i));
                        self.changed();
                    }
                }
                ui.separator();
                let text = self
                    .origin
                    .as_ref()
                    .map_or_else(|| "Select".to_owned(), |(o, _)| origin_text(o));
                let active = self.active == Some(AsBuiltSel::Position);
                let (clicked, cleared) =
                    selection_row(ui, labels::POSITION, text, active, self.origin.is_some());
                if clicked {
                    self.active = Some(AsBuiltSel::Position);
                    self.picker.clear();
                }
                if cleared {
                    self.origin = None;
                    self.active = Some(AsBuiltSel::Position);
                    self.changed();
                }
                ui.separator();
                ui.strong(labels::MOTION);
                if let Some(k) = type_buttons(ui, self.kind) {
                    self.set_kind(k);
                }
                if let Some((m, s)) = axes_ui(ui, self.kind, self.motion_axis, self.slide_axis) {
                    self.motion_axis = m;
                    self.slide_axis = s;
                    self.changed();
                }
                egui::CollapsingHeader::new(labels::LIMITS)
                    .id_salt("amg_as_built_limits")
                    .show(ui, |ui| {
                        if limits_ui(ui, &mut self.limits, &params, &self.units) {
                            self.dirty = true;
                        }
                    });
                ui.separator();
                let playing = self.animating();
                let label = if playing { jl::STOP } else { jl::ANIMATE };
                if ui
                    .add_enabled(problem.is_none(), egui::Button::new(label))
                    .clicked()
                {
                    if playing {
                        self.stop_animation();
                    } else {
                        self.start_animation();
                    }
                }
                if let Some(p) = problem.as_ref().filter(|_| self.next_unset().is_none()) {
                    ui.colored_label(ui.visuals().error_fg_color, p);
                }
            });
        self.push_overlay(cx);
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        match self.active {
            Some(AsBuiltSel::Position) => SNAP_FILTER,
            _ => EntityFilter::BODY.union(EntityFilter::OCCURRENCE),
        }
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(match self.active {
            Some(AsBuiltSel::Component(0)) => "As-built Joint: click the first component".into(),
            Some(AsBuiltSel::Component(_)) => "As-built Joint: click the second component".into(),
            Some(AsBuiltSel::Position) => {
                "As-built Joint: hover a component's geometry and click the joint position".into()
            }
            None => "As-built Joint: set the type; Enter applies, Esc cancels".into(),
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        self.animation = None;
        let batch = if reason == FinishReason::Commit {
            self.commit_batch(&cx.env())
        } else {
            None
        };
        if self.shown {
            self.shown = false;
            release_preview(cx, false);
        }
        batch
    }
}

/// The As-built Joint tool factory (new joints and edits).
pub(super) fn start_as_built(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(AsBuiltJointTool::new(init))
}

/// Enabled with a design that has occurrences.
pub(super) fn can_as_built(env: &CmdEnv<'_>) -> Enablement {
    if env.design.occurrences().next().is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("Joints need components: create components first")
    }
}

/// Enabled with a design that has two occurrences or more.
pub(super) fn can_rigid_group(env: &CmdEnv<'_>) -> Enablement {
    if env.design.occurrences().nth(1).is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("A rigid group needs two or more components")
    }
}

// ---- Rigid Group --------------------------------------------------------------------------------

/// The Rigid Group tool (see the module docs).
#[derive(Debug)]
pub struct RigidGroupTool {
    edit: Option<(FeatureId, RigidGroupFeature)>,
    context: ComponentId,
    ctx_path: OccPath,
    /// Members, paths from the root, in selection order.
    members: Vec<OccPath>,
    click: Option<PickTicket>,
}

impl RigidGroupTool {
    fn new(init: &ToolInit<'_>) -> RigidGroupTool {
        let env = &init.env;
        let mut t = RigidGroupTool {
            edit: None,
            context: env.active_component,
            ctx_path: Vec::new(),
            members: Vec::new(),
            click: None,
        };
        if let Some(id) = init.edit
            && let Some((_, node)) = env.design.timeline().node(id)
            && let Some(f) = node.feature.downcast_ref::<RigidGroupFeature>()
        {
            t.context = node.context;
            t.ctx_path = context_path(env.evaluated, t.context);
            t.members = f
                .members
                .iter()
                .map(|m| [t.ctx_path.as_slice(), m].concat())
                .collect();
            t.edit = Some((id, f.clone()));
        } else {
            t.ctx_path = context_path(env.evaluated, t.context);
            for item in init.preselection {
                if let Some(p) = component_of_target(env, &t.ctx_path, item.target)
                    && p.len() > t.ctx_path.len()
                    && !t.members.contains(&p)
                {
                    t.members.push(p);
                }
            }
        }
        t
    }

    /// The members (paths from the root), in selection order.
    pub fn members(&self) -> &[OccPath] {
        &self.members
    }

    /// Adds the component `path` (from the root), or removes it if it is a member (a click).
    pub fn toggle(&mut self, path: OccPath) {
        if let Some(i) = self.members.iter().position(|m| *m == path) {
            self.members.remove(i);
        } else {
            self.members.push(path);
        }
    }

    fn feature(&self, env: &CmdEnv<'_>) -> Result<RigidGroupFeature, String> {
        if self.members.len() < 2 {
            return Err("Select two or more components".into());
        }
        if let Some((_, old)) = &self.edit {
            let rel: Vec<OccPath> = self
                .members
                .iter()
                .filter_map(|m| m.strip_prefix(self.ctx_path.as_slice()).map(<[_]>::to_vec))
                .collect();
            if rel == old.members {
                return Ok(old.clone());
            }
        }
        rigid_group(env.design, env.evaluated, self.context, &self.members)
            .map_err(|e| e.to_string())
    }

    /// Why OK is disabled, if it is.
    pub fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        self.feature(env).err()
    }

    /// The commit for the dialog's state (`None`: not possible, or nothing changed).
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        let feature = self.feature(env).ok()?;
        let firsts: Vec<OccurrenceId> = feature
            .members
            .iter()
            .filter_map(|m| m.first().copied())
            .collect();
        let (label, first) = match &self.edit {
            None => (
                "Rigid Group",
                Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context: self.context,
                    name: None,
                },
            ),
            Some((_, old)) if feature == *old => return None,
            Some((id, _)) => (
                "Edit Rigid Group",
                Command::EditFeature {
                    id: *id,
                    feature: FeatureBox::new(feature),
                },
            ),
        };
        let mut commands = vec![first];
        commands.extend(settle_pending(env, &firsts));
        Some(CommitBatch {
            label: label.into(),
            commands,
        })
    }
}

impl Tool for RigidGroupTool {
    fn id(&self) -> CmdId {
        RIGID_GROUP_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.edit.is_some() {
            "Edit Rigid Group".into()
        } else {
            "Rigid Group".into()
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } => {
                self.click = Some(cx.pick_point(*pos, PickMode::Nearest));
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(t) = self.click
            && let Some(hits) = cx.poll_pick(t)
        {
            self.click = None;
            let env = cx.env();
            if let Some(target) = body_hit(&hits)
                && let Some(p) = component_of_target(&env, &self.ctx_path, target)
                && p.len() > self.ctx_path.len()
            {
                self.toggle(p);
            }
        }
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        let env = cx.env();
        for m in &self.members {
            if let Some(w) = env.evaluated.world_transform(m) {
                draw_snap(out, &w);
            }
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let env = cx.env();
        let problem = self.problem(&env);
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let title = if self.edit.is_some() {
            "Edit Rigid Group"
        } else {
            "Rigid Group"
        };
        let names: Vec<String> = self
            .members
            .iter()
            .map(|m| component_label(env.design, m))
            .collect();
        let mut remove = None;
        let action = DialogFrame::new(title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                let text = match self.members.len() {
                    0 => "Select".to_owned(),
                    n => format!("{n} selected"),
                };
                let (_, cleared) =
                    selection_row(ui, labels::COMPONENTS, text, true, !self.members.is_empty());
                if cleared {
                    self.members.clear();
                }
                for (i, name) in names.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(name);
                        let r = ui.small_button("✕");
                        let accessible = format!("{} {name}", labels::REMOVE);
                        r.widget_info(|| {
                            egui::WidgetInfo::labeled(egui::WidgetType::Button, true, &accessible)
                        });
                        if r.clicked() {
                            remove = Some(i);
                        }
                    });
                }
                if let Some(p) = problem.as_ref().filter(|_| !self.members.is_empty()) {
                    ui.colored_label(ui.visuals().error_fg_color, p);
                }
            });
        if let Some(i) = remove {
            self.members.remove(i);
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::BODY.union(EntityFilter::OCCURRENCE)
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(
            "Rigid Group: click components to add or remove them; Enter applies, Esc cancels"
                .into(),
        )
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        (reason == FinishReason::Commit)
            .then(|| self.commit_batch(&cx.env()))
            .flatten()
    }
}

/// The Rigid Group tool factory (new groups and edits).
pub(super) fn start_rigid_group(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(RigidGroupTool::new(init))
}
