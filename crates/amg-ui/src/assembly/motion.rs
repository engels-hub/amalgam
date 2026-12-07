//! The Motion Link and Drive Joints tools (S06 §6, §7, ASM-06): Fusion's commands of the same
//! names. The Motion Study tool is in [`super::study`] and picks joints the same way.
//!
//! **Picking joints** ([`JointList`]): a click on a joint's glyph in the viewport, or the
//! drop-down with the timeline labels. The joint under the cursor and the picked ones show
//! their DOF arrows.
//!
//! **Motion Link** (`assembly.motion_link`, also the editor of its nodes): *Joint 1* and
//! *Joint 2* (the same joint twice links two of its values: a screw), the linked value when the
//! type has several, the motion each makes in one cycle (360° / 10 mm by default), *Reverse*
//! and *Animate / Stop*. Creating the link moves nothing. OK commits one undo entry "Motion
//! Link" (`AddFeature` in the joints' component); an edit keeps the captured values unless a
//! joint changed.
//!
//! **Drive Joints** (`assembly.drive_joints`): pick a joint, then type its values or move their
//! sliders; the whole mechanism follows through its joints and links ([`AsmDrag::drive_to`]) in
//! the placement overlay, without a recompute. A value stops at a limit or where the mechanism
//! cannot go further; the dialog and the status bar say why. OK commits one undo entry "Drive
//! Joints" with one `SetPendingPositions` (Direct mode: `PlaceOccurrences`); rest values do not
//! apply, the joint stays where it was driven. A short drive runs at once; a long one (many
//! turns, a large mechanism) is a job with a progress bar and a stop button.

use std::borrow::Cow;
use std::sync::Arc;
use std::time::Instant;

use amg_doc::joints::{
    AsmDrag, AsmError, AsmItem, DragFrame, Drive, JointKind, JointState, Limits, MotionLinkEval,
    Stop, ValueSel,
};
use amg_doc::{Command, ComponentId, Evaluated, FeatureBox, FeatureId, Placements, UnitPrefs};
use amg_features::assembly::{AsmPrepError, MotionLinkFeature, motion, motion_link};
use amg_jobs::{JobError, JobHandle};

use super::drag::{limit_message, node_labels, occurrence_name, value_name};
use super::glyphs::{JointGlyph, joint_glyphs};
use super::joint::{ANIMATE_PERIOD_S, ExprField, dim_of, kind_label, release_preview, value_label};
use super::state::AssemblyLayer;
use crate::app::{CmdEnv, CommitBatch};
use crate::busy::BusyGate;
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame};

/// The Motion Link command.
pub const MOTION_LINK_CMD: CmdId = CmdId("assembly.motion_link");
/// The Drive Joints command.
pub const DRIVE_CMD: CmdId = CmdId("assembly.drive_joints");
/// Undo label of a drive.
pub const DRIVE_LABEL: &str = "Drive Joints";

/// Distance from a glyph's origin a click still picks it, points.
const GLYPH_PICK_PT: f32 = 16.0;
/// A drive runs on the UI thread if sub-steps x unknowns³ (the cost of the dense solves) is at
/// most this: 44 sub-steps (440°) of a 4-bar with its 18 unknowns take about 5 ms, and 15 to
/// 19 ms when it is blocked on the way. A longer one is a job.
const SYNC_COST: f64 = 260_000.0;
/// ... and it has at most this many sub-steps (small systems, where the solves are not the cost).
const SYNC_STEPS: u32 = 100;

/// Whether a drive of `steps` sub-steps in a system of `unknowns` is short enough for a frame.
fn is_short(steps: u32, unknowns: usize) -> bool {
    #[allow(clippy::cast_precision_loss, reason = "an estimate")]
    let n = unknowns as f64;
    steps <= SYNC_STEPS && f64::from(steps) * n.powi(3) <= SYNC_COST
}

/// Accessible names of the dialogs' widgets.
pub mod labels {
    /// Motion Link: first joint.
    pub const JOINT_1: &str = "Joint 1";
    /// Motion Link: second joint.
    pub const JOINT_2: &str = "Joint 2";
    /// Motion Link: which value of joint 1 / 2 is linked (joints with several values).
    pub const VALUE: [&str; 2] = ["Motion 1", "Motion 2"];
    /// Motion Link: the motion of joint 1 / 2 per cycle.
    pub const AMOUNT: [&str; 2] = ["Amount 1", "Amount 2"];
    /// Motion Link: the second joint moves the other way.
    pub const REVERSE: &str = "Reverse";
    /// Drive Joints: the driven joint.
    pub const JOINT: &str = "Joint";
    /// Stops a running job.
    pub const STOP_JOB: &str = "Stop computing";
}

// ---- joints to pick ---------------------------------------------------------------------------

/// A joint that can move, as the motion tools list it.
#[derive(Clone, Debug, PartialEq)]
pub struct JointEntry {
    /// The joint feature.
    pub feature: FeatureId,
    /// Its component.
    pub context: ComponentId,
    /// Its timeline label ("Joint2").
    pub label: String,
    /// Its type.
    pub kind: JointKind,
    /// Its evaluated limits.
    pub limits: Vec<(ValueSel, Limits)>,
}

impl JointEntry {
    /// The limits of `value` (none by default).
    pub fn limits_of(&self, value: ValueSel) -> Limits {
        self.limits
            .iter()
            .find(|(v, _)| *v == value)
            .map(|(_, l)| *l)
            .unwrap_or_default()
    }

    /// "Joint2 (Revolute)".
    pub fn text(&self) -> String {
        format!("{} ({})", self.label, kind_label(self.kind))
    }
}

/// The movable joints of the document, refreshed with the evaluated state, and the one under
/// the cursor.
#[derive(Debug, Default)]
pub struct JointList {
    entries: Vec<JointEntry>,
    seen: Option<Arc<Evaluated>>,
    hovered: Option<FeatureId>,
}

impl JointList {
    /// Re-reads the joints when the evaluated state changed; true if it did.
    pub(super) fn refresh(&mut self, cx: &mut ToolCx<'_>) -> bool {
        let app = cx.app();
        let env = app.env();
        if self
            .seen
            .as_ref()
            .is_some_and(|e| Arc::ptr_eq(e, env.evaluated))
        {
            return false;
        }
        let names = node_labels(env.design, app.registry());
        self.entries = env
            .design
            .timeline()
            .nodes()
            .filter_map(|n| match env.evaluated.asm_item(n.id) {
                Some(AsmItem::Joint(j)) if j.kind != JointKind::Rigid => Some(JointEntry {
                    feature: n.id,
                    context: n.context,
                    label: names.get(&n.id).cloned().unwrap_or_default(),
                    kind: j.kind,
                    limits: j.limits.clone(),
                }),
                _ => None,
            })
            .collect();
        self.seen = Some(Arc::clone(env.evaluated));
        true
    }

    /// The joints, in timeline order.
    pub fn entries(&self) -> &[JointEntry] {
        &self.entries
    }

    /// The entry of `joint`.
    pub fn get(&self, joint: FeatureId) -> Option<&JointEntry> {
        self.entries.iter().find(|e| e.feature == joint)
    }

    /// The label of `joint`.
    pub(super) fn label(&self, joint: FeatureId) -> String {
        self.get(joint)
            .map_or_else(|| "Missing joint".to_owned(), |e| e.label.clone())
    }

    /// The joint whose glyph is at `pos`, the nearest one within reach.
    fn at(&self, cx: &ToolCx<'_>, pos: egui::Pos2) -> Option<FeatureId> {
        let cam = cx.camera()?;
        let env = cx.env();
        env.doc_layer::<AssemblyLayer>()?
            .joint_glyphs()
            .iter()
            .filter(|g| self.get(g.feature).is_some())
            .filter_map(|g| {
                let d = cam.project(g.frame.translation)?.distance(pos);
                (d <= GLYPH_PICK_PT).then_some((g.feature, d))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(f, _)| f)
    }

    /// Handles hover and click: `Some(joint)` when a glyph was clicked.
    pub(super) fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> Option<FeatureId> {
        match ev {
            ViewportEvent::Hover { pos, .. } => {
                let now = self.at(cx, *pos);
                if now != self.hovered {
                    self.hovered = now;
                    cx.app().request_repaint();
                }
                None
            }
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } => self.at(cx, *pos),
            _ => None,
        }
    }

    /// Draws the DOF arrows of the hovered joint and of `picked`, at `placements`.
    pub(super) fn draw(
        &self,
        out: &mut amg_render::OverlayList,
        cx: &ToolCx<'_>,
        placements: Option<&Arc<Placements>>,
        picked: &[FeatureId],
        stopped: Option<&Stop>,
    ) {
        let Some(cam) = cx.camera() else {
            return;
        };
        let env = cx.env();
        let p = placements.unwrap_or_else(|| env.evaluated.placements());
        let wanted =
            |g: &&JointGlyph| self.hovered == Some(g.feature) || picked.contains(&g.feature);
        for g in joint_glyphs(env.evaluated.asm_items(), p)
            .iter()
            .filter(wanted)
        {
            let at_stop = match stopped {
                Some(Stop::Limit(f, v) | Stop::Blocked(f, v)) if *f == g.feature => Some(*v),
                _ => None,
            };
            g.draw_dof(out, cam.world_per_point(g.frame.translation), at_stop);
        }
    }

    /// The drop-down of the joints; the chosen one, if any.
    pub(super) fn combo(
        &self,
        ui: &mut egui::Ui,
        name: &str,
        current: Option<FeatureId>,
        prompt: &str,
    ) -> Option<FeatureId> {
        let mut chosen = None;
        let text = match current {
            Some(f) => self
                .get(f)
                .map_or_else(|| "Missing joint".to_owned(), JointEntry::text),
            None => prompt.to_owned(),
        };
        let r = egui::ComboBox::from_id_salt(("amg_motion_joint", name))
            .selected_text(text)
            .width(190.0)
            .show_ui(ui, |ui| {
                for e in &self.entries {
                    if ui
                        .selectable_label(current == Some(e.feature), e.text())
                        .clicked()
                    {
                        chosen = Some(e.feature);
                    }
                }
            });
        r.response
            .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::ComboBox, true, name));
        chosen
    }
}

/// Enabled with a joint that can move.
pub(super) fn can_move_joints(env: &CmdEnv<'_>) -> Enablement {
    let movable = env
        .evaluated
        .asm_items()
        .any(|(_, _, i)| matches!(i, AsmItem::Joint(j) if j.kind != JointKind::Rigid));
    if movable {
        Enablement::Enabled
    } else {
        Enablement::disabled("Needs a joint that can move: create a joint first")
    }
}

/// Why a driven motion stopped, for the dialog and the status bar; `state` gives the joint
/// values where it stopped.
pub(super) fn stop_text(
    stop: &Stop,
    env: &CmdEnv<'_>,
    joints: &JointList,
    state: &dyn Fn(FeatureId) -> Option<JointState>,
) -> String {
    let value = |f: FeatureId, sel: ValueSel| {
        state(f).and_then(|s| s.values.iter().find(|(v, _)| *v == sel).map(|(_, x)| *x))
    };
    let units = &env.design.meta().default_units;
    match stop {
        Stop::Limit(f, sel) => {
            let limits = joints.get(*f).map(|e| e.limits_of(*sel));
            limit_message(&joints.label(*f), *sel, limits.zip(value(*f, *sel)), units)
        }
        Stop::Blocked(f, sel) => {
            let at = value(*f, *sel).map_or_else(String::new, |v| {
                format!(" ({})", crate::manip::field_text(v, dim_of(*sel), units))
            });
            format!(
                "Stopped: the mechanism cannot take the {} of {} further{at}",
                value_name(*sel),
                joints.label(*f)
            )
        }
        Stop::Contact(a, b) => {
            let name = |p: &[amg_doc::OccurrenceId]| {
                p.last()
                    .map_or_else(String::new, |o| occurrence_name(env, *o))
            };
            format!("Stopped: {} touches {}", name(a), name(b))
        }
    }
}

/// Shows `placements` in the scene and lets the joint glyphs follow (`None`: back to the
/// evaluated ones).
pub(super) fn show_placements(cx: &mut ToolCx<'_>, placements: Option<Arc<Placements>>) {
    if let Some(l) = cx.app().doc_layer::<AssemblyLayer>() {
        l.set_glyph_placements(placements.clone());
    }
    cx.app().set_placement_overlay(placements);
}

/// A progress bar with a stop button for a running job; true when that was clicked.
pub(super) fn progress_row(ui: &mut egui::Ui, fraction: f32, text: &str) -> bool {
    let mut stop = false;
    ui.horizontal(|ui| {
        ui.add(
            egui::ProgressBar::new(fraction)
                .desired_width(170.0)
                .text(text.to_owned()),
        );
        stop = ui.button(labels::STOP_JOB).clicked();
    });
    ui.ctx()
        .request_repaint_after(crate::busy::PROGRESS_REFRESH);
    stop
}

// ---- Motion Link ------------------------------------------------------------------------------

/// A running animation: the drive session of the linked joints and the phase in cycles.
#[derive(Debug)]
struct LinkAnim {
    drag: AsmDrag,
    /// The driven value, where it starts and how far it goes over half a cycle.
    joint: (FeatureId, ValueSel),
    from: f64,
    by: f64,
    phase: f64,
    /// The phase of the shown frame.
    shown: Option<f64>,
    last: Option<Instant>,
    frozen: bool,
}

/// The Motion Link tool (see the module docs).
#[derive(Debug)]
pub struct MotionLinkTool {
    edit: Option<(FeatureId, MotionLinkFeature)>,
    joints: JointList,
    picked: [Option<(FeatureId, ValueSel)>; 2],
    amount: [ExprField; 2],
    reverse: bool,
    /// The selection that takes the next click.
    active: Option<usize>,
    anim: Option<LinkAnim>,
    /// Why the animation could not start.
    anim_error: Option<String>,
    frame: Option<Arc<Placements>>,
    units: UnitPrefs,
}

fn default_amount(v: ValueSel) -> ExprField {
    ExprField::new(if v.is_angle() { "360 deg" } else { "10 mm" }, dim_of(v))
}

impl MotionLinkTool {
    fn new(init: &ToolInit<'_>) -> MotionLinkTool {
        let env = &init.env;
        let mut t = MotionLinkTool {
            edit: None,
            joints: JointList::default(),
            picked: [None, None],
            amount: [
                default_amount(ValueSel::Rotation),
                default_amount(ValueSel::Rotation),
            ],
            reverse: false,
            active: Some(0),
            anim: None,
            anim_error: None,
            frame: None,
            units: env.design.meta().default_units.clone(),
        };
        if let Some(id) = init.edit
            && let Some((_, node)) = env.design.timeline().node(id)
            && let Some(f) = node.feature.downcast_ref::<MotionLinkFeature>()
        {
            let params = env.design.params();
            t.picked = [Some((f.a, f.a_value)), Some((f.b, f.b_value))];
            t.amount = [
                ExprField::of(&f.ratio_a, dim_of(f.a_value), params),
                ExprField::of(&f.ratio_b, dim_of(f.b_value), params),
            ];
            t.reverse = f.reverse;
            t.active = None;
            t.edit = Some((id, f.clone()));
        }
        t
    }

    // ---- scripting / tests ----

    /// The joints that can be linked.
    pub fn joints(&self) -> &JointList {
        &self.joints
    }

    /// The joint and value of selection `i` (0 or 1).
    pub fn picked(&self, i: usize) -> Option<(FeatureId, ValueSel)> {
        self.picked[i]
    }

    /// Picks `joint` for selection `i` as if clicked, and moves on. The linked value is the
    /// joint's first one, or its next one when the other selection already has that.
    pub fn set_joint(&mut self, i: usize, joint: FeatureId) {
        let Some(values) = self.joints.get(joint).map(|e| e.kind.values()) else {
            return;
        };
        let taken = self.picked[1 - i];
        let value = values
            .iter()
            .copied()
            .find(|v| taken != Some((joint, *v)))
            .unwrap_or(values[0]);
        self.set_value(i, (joint, value));
        self.active = self.picked.iter().position(Option::is_none);
    }

    /// Sets joint and value of selection `i`. The amount goes back to its default when the
    /// value changes between an angle and a distance.
    pub fn set_value(&mut self, i: usize, to: (FeatureId, ValueSel)) {
        let was = self.picked[i].replace(to);
        let before = was.map_or(ValueSel::Rotation, |(_, v)| v);
        if before.is_angle() != to.1.is_angle() {
            self.amount[i] = default_amount(to.1);
        }
        self.changed();
    }

    /// Types the amount of selection `i`.
    pub fn set_amount(&mut self, i: usize, text: &str) {
        text.clone_into(&mut self.amount[i].text);
        self.changed();
    }

    /// Turns the second joint the other way.
    pub fn set_reverse(&mut self, on: bool) {
        self.reverse = on;
        self.changed();
    }

    /// Whether the linked motion is being played.
    pub fn animating(&self) -> bool {
        self.anim.is_some()
    }

    /// The placements of the shown animation frame.
    pub fn preview_placements(&self) -> Option<&Arc<Placements>> {
        self.frame.as_ref()
    }

    fn changed(&mut self) {
        self.anim = None;
        self.anim_error = None;
    }

    // ---- the feature ----

    /// The feature as it would be committed.
    fn feature(&self, env: &CmdEnv<'_>) -> Result<MotionLinkFeature, String> {
        let [Some(a), Some(b)] = self.picked else {
            return Err("Select two joints".to_owned());
        };
        if a == b {
            return Err("Select two joints, or two motions of one joint".to_owned());
        }
        let kept = self
            .edit
            .as_ref()
            .filter(|(_, f)| (f.a, f.a_value) == a && (f.b, f.b_value) == b)
            .map(|(_, f)| f.clone());
        let mut f = match kept {
            Some(f) => f,
            None => motion_link(env.design, env.evaluated, a, b).map_err(|e| match e {
                AsmPrepError::Invalid(m) => m,
                e => e.to_string(),
            })?,
        };
        f.ratio_a = self.amount[0].stored();
        f.ratio_b = self.amount[1].stored();
        f.reverse = self.reverse;
        Ok(f)
    }

    fn amounts(&self, env: &CmdEnv<'_>) -> Result<[f64; 2], String> {
        let mut out = [0.0; 2];
        for (o, f) in out.iter_mut().zip(&self.amount) {
            *o = f.value(env.design.params(), &self.units)?;
            if *o == 0.0 {
                return Err("A linked motion must not be zero".to_owned());
            }
        }
        Ok(out)
    }

    /// Why OK is disabled, if it is.
    pub fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        match self.feature(env) {
            Err(e) => Some(e),
            Ok(_) => self.amounts(env).err(),
        }
    }

    /// The commit for the dialog's state, or `None` if OK is not possible (or nothing
    /// changed in an edit).
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        if self.problem(env).is_some() {
            return None;
        }
        let feature = self.feature(env).ok()?;
        let Some((id, old)) = &self.edit else {
            let context = env.design.timeline().node(feature.a)?.1.context;
            return Some(CommitBatch {
                label: "Motion Link".into(),
                commands: vec![Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context,
                    name: None,
                }],
            });
        };
        let mut commands = Vec::new();
        if feature != *old {
            commands.push(Command::EditFeature {
                id: *id,
                feature: FeatureBox::new(feature),
            });
        }
        let params = env.design.params();
        commands.extend(
            self.amount
                .iter()
                .filter_map(|f| f.changed(params))
                .map(|(id, expr)| Command::SetParamExpr { id, expr }),
        );
        (!commands.is_empty()).then(|| CommitBatch {
            label: "Edit Motion Link".into(),
            commands,
        })
    }

    // ---- animation ----

    /// A drive session with the link as the dialog has it, on copies of the design and the
    /// evaluated state (no recompute).
    fn session(&self, env: &CmdEnv<'_>) -> Result<LinkAnim, String> {
        let f = self.feature(env)?;
        let [ra, rb] = self.amounts(env)?;
        let joint = (f.a, f.a_value);
        let angles = [f.a_value.is_angle(), f.b_value.is_angle()];
        let k = if self.reverse { -rb / ra } else { rb / ra };
        let item = AsmItem::MotionLink(MotionLinkEval {
            a: (f.a, f.a_value),
            b: (f.b, f.b_value),
            k,
            c: f.v_b0 - k * f.v_a0,
        });
        let mut design = env.design.clone();
        let context = design
            .timeline()
            .node(f.a)
            .map(|(_, n)| n.context)
            .ok_or("Select two joints")?;
        let id = match &self.edit {
            Some((id, _)) => *id,
            None => amg_doc::apply_command(
                &mut design,
                Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(f),
                    context,
                    name: None,
                },
            )
            .map_err(|e| e.to_string())?
            .into_iter()
            .find_map(|c| match c {
                amg_doc::CreatedId::Feature(f) => Some(f),
                _ => None,
            })
            .ok_or("The link cannot be previewed")?,
        };
        let mut eval = Evaluated::clone(env.evaluated);
        eval.set_asm_item(id, context, item);
        let drag = AsmDrag::for_joint(&design, &eval, joint.0).map_err(|e| e.to_string())?;
        let from = motion::joint_value(env.design, env.evaluated, joint.0, joint.1)
            .ok_or("Select a joint that can move")?;
        // One cycle of the amounts, but at most two turns of either joint, so that a frame
        // stays short.
        let over = angles
            .iter()
            .zip([ra, rb])
            .filter(|(angle, _)| **angle)
            .fold(1.0f64, |m, (_, r)| {
                m.max(r.abs() / (2.0 * std::f64::consts::TAU))
            });
        Ok(LinkAnim {
            drag,
            joint,
            from,
            by: ra / over,
            phase: 0.0,
            shown: None,
            last: None,
            frozen: false,
        })
    }

    /// Starts playing the linked motion.
    pub fn start_animation(&mut self, env: &CmdEnv<'_>) {
        match self.session(env) {
            Ok(a) => self.anim = Some(a),
            Err(e) => self.anim_error = Some(e),
        }
    }

    /// Shows the animation frozen at `phase` cycles (scripts and tests).
    pub fn set_animation_phase(&mut self, env: &CmdEnv<'_>, phase: f64) {
        if self.anim.is_none() {
            self.start_animation(env);
        }
        if let Some(a) = &mut self.anim {
            a.phase = phase;
            a.frozen = true;
        }
    }

    /// Stops the animation; the parts go back.
    pub fn stop_animation(&mut self) {
        self.anim = None;
    }

    fn animate(&mut self, cx: &mut ToolCx<'_>) {
        let Some(a) = &mut self.anim else {
            if self.frame.take().is_some() {
                show_placements(cx, None);
            }
            return;
        };
        if !a.frozen {
            let now = Instant::now();
            if let Some(last) = a.last {
                // A late frame does not jump ahead.
                let dt = now.duration_since(last).as_secs_f64().min(0.1);
                a.phase = (a.phase + dt / ANIMATE_PERIOD_S).rem_euclid(1.0);
            }
            a.last = Some(now);
            cx.app().request_repaint();
        }
        if a.shown == Some(a.phase) {
            return;
        }
        a.shown = Some(a.phase);
        let s = 0.5 * (1.0 - (std::f64::consts::TAU * a.phase).cos());
        let f = a.drag.drive(a.joint.0, a.joint.1, a.from + a.by * s);
        self.frame = Some(Arc::clone(&f.placements));
        show_placements(cx, Some(f.placements));
    }

    fn joint_rows(&mut self, ui: &mut egui::Ui, params: &amg_doc::ParamTable) {
        for (i, name) in [labels::JOINT_1, labels::JOINT_2].into_iter().enumerate() {
            let r = ui
                .selectable_label(self.active == Some(i), name)
                .on_hover_text("Then click a joint in the view");
            if r.clicked() {
                self.active = Some(i);
            }
            let current = self.picked[i].map(|(f, _)| f);
            if let Some(j) = self.joints.combo(ui, name, current, "Select a joint") {
                self.set_joint(i, j);
            }
            ui.end_row();
            let Some((joint, value)) = self.picked[i] else {
                continue;
            };
            let values = self.joints.get(joint).map_or(&[][..], |e| e.kind.values());
            if values.len() > 1 {
                ui.label(labels::VALUE[i]);
                ui.horizontal(|ui| {
                    for v in values {
                        let r = ui.selectable_label(value == *v, value_label(*v));
                        if r.clicked() && value != *v {
                            self.set_value(i, (joint, *v));
                        }
                    }
                });
                ui.end_row();
            }
            ui.label(value_label(value));
            if self.amount[i].ui(ui, labels::AMOUNT[i], params, &self.units) {
                self.changed();
            }
            ui.end_row();
        }
    }
}

impl Tool for MotionLinkTool {
    fn id(&self) -> CmdId {
        MOTION_LINK_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.edit.is_some() {
            "Edit Motion Link".into()
        } else {
            "Motion Link".into()
        }
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.joints.refresh(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        if let Some(j) = self.joints.input(ev, cx)
            && let Some(i) = self.active
        {
            self.set_joint(i, j);
            cx.app().request_repaint();
            return InputResult::Consumed;
        }
        InputResult::Ignored
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if self.joints.refresh(cx) {
            self.changed();
        }
        self.animate(cx);
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        let picked: Vec<FeatureId> = self.picked.iter().flatten().map(|(f, _)| *f).collect();
        self.joints
            .draw(out, cx, self.frame.as_ref(), &picked, None);
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let env = cx.env();
        let params = env.design.params().clone();
        let problem = self.problem(&env);
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let title = self.label();
        let mut toggle = false;
        let action = DialogFrame::new(&title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                egui::Grid::new("amg_motion_link")
                    .num_columns(2)
                    .show(ui, |ui| self.joint_rows(ui, &params));
                if ui.checkbox(&mut self.reverse, labels::REVERSE).changed() {
                    self.changed();
                }
                ui.separator();
                let text = if self.animating() {
                    super::joint::labels::STOP
                } else {
                    super::joint::labels::ANIMATE
                };
                toggle = ui
                    .add_enabled(problem.is_none(), egui::Button::new(text))
                    .clicked();
                if let Some(e) = &self.anim_error {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                }
            });
        if toggle {
            if self.animating() {
                self.stop_animation();
            } else {
                self.start_animation(&env);
            }
            cx.app().request_repaint();
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(match self.active {
            Some(0) => "Motion Link: click the first joint".into(),
            Some(_) => "Motion Link: click the second joint".into(),
            None => "Motion Link: set how far each joint moves; Enter applies, Esc cancels".into(),
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        self.anim = None;
        if self.frame.take().is_some() {
            show_placements(cx, None);
        }
        if reason == FinishReason::Commit {
            self.commit_batch(&cx.env())
        } else {
            None
        }
    }
}

/// The Motion Link tool factory (new links and edits).
pub(super) fn start_motion_link(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(MotionLinkTool::new(init))
}

// ---- Drive Joints -----------------------------------------------------------------------------

/// One value of the joint and its field.
#[derive(Debug)]
struct DriveRow {
    value: ValueSel,
    field: ExprField,
    /// The joint's own value when the session started.
    start: f64,
    /// Set by the user, so driven; else it follows the mechanism.
    touched: bool,
}

/// A long drive in progress: gives the session back at its last frame.
type DriveJob = JobHandle<(AsmDrag, DragFrame), AsmError>;

/// The Drive Joints tool (see the module docs).
#[derive(Debug)]
pub struct DriveJointsTool {
    joints: JointList,
    joint: Option<FeatureId>,
    rows: Vec<DriveRow>,
    /// The session at the newest frame.
    session: Option<AsmDrag>,
    /// Why the joint cannot be driven.
    error: Option<String>,
    job: Option<DriveJob>,
    /// The user stopped the last drive: the shown frame is not at the fields' values.
    interrupted: bool,
    gate: BusyGate,
    frame: Option<Arc<Placements>>,
    stopped: Option<Stop>,
    /// `frame` was sent to the scene.
    sent: bool,
    units: UnitPrefs,
}

impl DriveJointsTool {
    fn new(init: &ToolInit<'_>) -> DriveJointsTool {
        DriveJointsTool {
            joints: JointList::default(),
            joint: None,
            rows: Vec::new(),
            session: None,
            error: None,
            job: None,
            interrupted: false,
            gate: BusyGate::default(),
            frame: None,
            stopped: None,
            sent: true,
            units: init.env.design.meta().default_units.clone(),
        }
    }

    // ---- scripting / tests ----

    /// The joints that can be driven.
    pub fn joints(&self) -> &JointList {
        &self.joints
    }

    /// The driven joint.
    pub fn joint(&self) -> Option<FeatureId> {
        self.joint
    }

    /// Picks the joint to drive as if clicked: a new session from the displayed positions
    /// (what was driven before it goes back).
    pub fn set_joint(&mut self, env: &CmdEnv<'_>, joint: FeatureId) {
        self.abort();
        self.interrupted = false;
        self.joint = Some(joint);
        self.rows.clear();
        self.session = None;
        self.error = None;
        self.stopped = None;
        if self.frame.take().is_some() {
            self.sent = false;
        }
        match AsmDrag::for_joint(env.design, env.evaluated, joint) {
            Ok(s) => {
                self.rows = s
                    .joint_state(joint)
                    .unwrap_or_default()
                    .values
                    .iter()
                    .map(|&(value, start)| DriveRow {
                        value,
                        field: ExprField::new(
                            &crate::manip::field_text(start, dim_of(value), &self.units),
                            dim_of(value),
                        ),
                        start,
                        touched: false,
                    })
                    .collect();
                self.session = Some(s);
            }
            Err(AsmError::NoFreedom) => {
                self.error = Some("Both sides of this joint are fixed".to_owned());
            }
            Err(AsmError::BadPath) => self.error = Some("This joint cannot be driven".to_owned()),
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    /// Types `text` into the field of `value` and drives there.
    pub fn set_value(&mut self, env: &CmdEnv<'_>, value: ValueSel, text: &str) {
        if let Some(r) = self.rows.iter_mut().find(|r| r.value == value) {
            text.clone_into(&mut r.field.text);
            self.touch(env, value);
            self.drive(env);
        }
    }

    /// The text of the field of `value`.
    pub fn field_text(&self, value: ValueSel) -> Option<&str> {
        self.rows
            .iter()
            .find(|r| r.value == value)
            .map(|r| r.field.text.as_str())
    }

    /// The placements of the newest frame (`None` before anything was driven).
    pub fn placements(&self) -> Option<&Arc<Placements>> {
        self.frame.as_ref()
    }

    /// Why the newest frame stopped short, if it did.
    pub fn stopped(&self) -> Option<&Stop> {
        self.stopped.as_ref()
    }

    /// A long drive is being computed.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    /// Stops a running drive; the parts stay at the last finished frame.
    fn abort(&mut self) {
        if let Some(j) = self.job.take() {
            j.cancel();
            self.interrupted = true;
        }
    }

    /// The user set `value`: it is driven from now on. A value that a motion link ties to it
    /// (a screw) follows instead.
    fn touch(&mut self, env: &CmdEnv<'_>, value: ValueSel) {
        let Some(joint) = self.joint else {
            return;
        };
        let here = (joint, value);
        let mut linked = Vec::new();
        for (_, _, item) in env.evaluated.asm_items() {
            if let AsmItem::MotionLink(l) = item {
                linked.extend((l.a == here).then_some(l.b));
                linked.extend((l.b == here).then_some(l.a));
            }
        }
        for r in &mut self.rows {
            if r.value == value {
                r.touched = true;
            } else if linked.contains(&(joint, r.value)) {
                r.touched = false;
            }
        }
    }

    /// The values the user set; the joint's other ones are free to follow.
    fn targets(&self, env: &CmdEnv<'_>) -> Result<Vec<Drive>, String> {
        let joint = self.joint.ok_or("Select a joint")?;
        self.rows
            .iter()
            .filter(|r| r.touched)
            .map(|r| {
                let to = r.field.value(env.design.params(), &self.units)?;
                Ok((joint, r.value, to))
            })
            .collect()
    }

    /// Drives to the fields' values: at once when short, else as a job (a newer drive replaces
    /// a running one and starts from the last finished frame).
    fn drive(&mut self, env: &CmdEnv<'_>) {
        self.abort();
        let (Ok(targets), Some(session)) = (self.targets(env), &mut self.session) else {
            return;
        };
        self.interrupted = false;
        // `targets` has every value to hold; one that now follows must not be held.
        session.release_drives();
        if is_short(session.drive_steps(&targets), session.unknowns()) {
            let _span = tracing::debug_span!("amg_ui.assembly.drive_joints").entered();
            if let Ok(f) = session.drive_to(&targets, &mut |_| true) {
                self.take_frame(f);
            }
        } else {
            self.job = Some(motion::drive(env.jobs, session.clone(), targets));
        }
    }

    fn take_frame(&mut self, f: DragFrame) {
        self.stopped = f.stopped;
        self.frame = Some(f.placements);
        self.sent = false;
        // The fields of the values that only follow show where they are now.
        let state = self
            .joint
            .and_then(|j| self.session.as_ref()?.joint_state(j));
        for r in self.rows.iter_mut().filter(|r| !r.touched) {
            let now = state
                .as_ref()
                .and_then(|s| s.values.iter().find(|(v, _)| *v == r.value));
            if let Some((v, x)) = now {
                let dim = dim_of(*v);
                r.field = ExprField::new(&crate::manip::field_text(*x, dim, &self.units), dim);
            }
        }
    }

    fn poll(&mut self) {
        let Some(r) = self.job.as_mut().and_then(JobHandle::try_take) else {
            return;
        };
        self.job = None;
        match r {
            Ok((session, f)) => {
                self.session = Some(session);
                self.take_frame(f);
            }
            // Cancelled from the job panel.
            Err(JobError::Cancelled) => self.interrupted = true,
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    /// Why OK is disabled, if it is.
    pub fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        if let Some(e) = &self.error {
            return Some(e.clone());
        }
        if self.job.is_some() {
            return Some("Driving the joint".to_owned());
        }
        if self.interrupted {
            return Some("The drive was stopped: set the value again".to_owned());
        }
        self.targets(env).err()
    }

    fn stop_text(&self, env: &CmdEnv<'_>) -> Option<String> {
        let session = self.session.as_ref()?;
        let stop = self.stopped.as_ref()?;
        Some(stop_text(stop, env, &self.joints, &|f| {
            session.joint_state(f)
        }))
    }

    /// The slider range of a value: its limits where set, else a turn / 100 mm either way from
    /// the start.
    fn range(&self, r: &DriveRow) -> (f64, f64) {
        let l = self
            .joint
            .and_then(|j| self.joints.get(j))
            .map(|e| e.limits_of(r.value))
            .unwrap_or_default();
        let span = if r.value.is_angle() {
            std::f64::consts::TAU
        } else {
            100.0
        };
        (
            l.min.unwrap_or(r.start - span),
            l.max.unwrap_or(r.start + span),
        )
    }

    /// Draws the values' fields and sliders; the one that changed.
    fn rows_ui(&mut self, ui: &mut egui::Ui, env: &CmdEnv<'_>) -> Option<ValueSel> {
        let params = env.design.params();
        let mut changed = None;
        let ranges: Vec<(f64, f64)> = self.rows.iter().map(|r| self.range(r)).collect();
        egui::Grid::new("amg_drive_values")
            .num_columns(2)
            .show(ui, |ui| {
                for (r, (lo, hi)) in self.rows.iter_mut().zip(ranges) {
                    let name = value_label(r.value);
                    ui.label(name);
                    if r.field.ui(ui, name, params, &self.units) {
                        changed = Some(r.value);
                    }
                    ui.end_row();
                    ui.label("");
                    let mut v = r.field.value(params, &self.units).unwrap_or(r.start);
                    let s = ui.add_enabled(
                        lo < hi,
                        egui::Slider::new(&mut v, lo..=hi)
                            .show_value(false)
                            .clamping(egui::SliderClamping::Never),
                    );
                    s.widget_info(|| {
                        egui::WidgetInfo::slider(lo < hi, v, format!("{name} slider"))
                    });
                    if s.changed() {
                        // The field shows, and drives to, the rounded display value.
                        let dim = dim_of(r.value);
                        r.field =
                            ExprField::new(&crate::manip::field_text(v, dim, &self.units), dim);
                        changed = Some(r.value);
                    }
                    ui.end_row();
                }
            });
        changed
    }
}

impl Tool for DriveJointsTool {
    fn id(&self) -> CmdId {
        DRIVE_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        DRIVE_LABEL.into()
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.joints.refresh(cx);
        // The only joint needs no pick.
        if let [only] = self.joints.entries() {
            let f = only.feature;
            self.set_joint(&cx.env(), f);
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        if let Some(j) = self.joints.input(ev, cx) {
            self.set_joint(&cx.env(), j);
            cx.app().request_repaint();
            return InputResult::Consumed;
        }
        match ev {
            // Enter must not close the dialog while the drive is not there yet.
            ViewportEvent::Key {
                key: egui::Key::Enter,
                ..
            } if self.problem(&cx.env()).is_some() => InputResult::Consumed,
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        // The document was evaluated anew (undo, a parameter): start from its positions.
        if self.joints.refresh(cx)
            && let Some(j) = self.joint
        {
            self.set_joint(&cx.env(), j);
        }
        self.poll();
        if !self.sent {
            self.sent = true;
            show_placements(cx, self.frame.clone());
            cx.app().request_repaint();
        }
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        let picked: Vec<FeatureId> = self.joint.into_iter().collect();
        self.joints
            .draw(out, cx, self.frame.as_ref(), &picked, self.stopped.as_ref());
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let env = cx.env();
        let ok = match self.problem(&env) {
            Some(p) => Enablement::disabled(p),
            None => Enablement::Enabled,
        };
        let progress = self.job.as_ref().map(|j| j.progress().fraction);
        let busy = self.gate.show(ui.ctx(), progress.is_some());
        let mut picked = None;
        let mut changed = None;
        let mut stop = false;
        let action = DialogFrame::new(DRIVE_LABEL)
            .ok_enabled(ok)
            .busy(busy)
            .show_inside(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(labels::JOINT);
                    picked = self
                        .joints
                        .combo(ui, labels::JOINT, self.joint, "Select a joint");
                });
                if !self.rows.is_empty() {
                    ui.separator();
                    changed = self.rows_ui(ui, &env);
                }
                if busy && let Some(f) = progress {
                    stop = progress_row(ui, f, "Driving");
                }
                if let Some(t) = self.stop_text(&env) {
                    ui.colored_label(ui.visuals().warn_fg_color, t);
                }
            });
        if let Some(j) = picked {
            self.set_joint(&env, j);
        } else if let Some(v) = changed {
            self.touch(&env, v);
            self.drive(&env);
        }
        if stop {
            self.abort();
        }
        if changed.is_some() || stop || picked.is_some() {
            cx.app().request_repaint();
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(match (self.joint, &self.stopped) {
            (None, _) => "Drive Joints: click a joint".into(),
            (Some(_), Some(Stop::Limit(f, v))) => format!(
                "Stopped: {} reached a {} limit",
                self.joints.label(*f),
                value_name(*v)
            )
            .into(),
            (Some(_), Some(_)) => "Stopped: the mechanism cannot go further".into(),
            (Some(_), None) => {
                "Drive Joints: set the value; OK leaves a pending move, Esc cancels".into()
            }
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        let ready = reason == FinishReason::Commit && self.problem(&cx.env()).is_none();
        self.abort();
        let command = self
            .session
            .take()
            .filter(|s| ready && self.frame.is_some() && !s.moved().0.is_empty())
            .map(AsmDrag::finish_driven);
        if let Some(frame) = self.frame.take() {
            // The driven place stays shown until the evaluation caught up.
            let committed = command.is_some();
            show_placements(cx, committed.then_some(frame));
            if committed {
                release_preview(cx, true);
            }
        }
        command.map(|c| CommitBatch {
            label: DRIVE_LABEL.into(),
            commands: vec![c],
        })
    }
}

/// The Drive Joints tool factory.
pub(super) fn start_drive(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(DriveJointsTool::new(init))
}
