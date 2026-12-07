//! Joint-aware drag in the viewport (S06 §5, §7, ASM-12; Fusion: drag a component).
//!
//! - **Start:** with no tool active, a primary drag that starts on a body placed by an
//!   occurrence grabs it (the module's [`crate::tool::GrabHandler`]); a drag on empty space or
//!   on a root body stays the select tool's box, and a drag with Ctrl / Shift / Cmd too (it
//!   adds to the selection).
//! - **Follow:** the grab point follows the pointer in the plane through it that faces the
//!   camera. Every pointer move is one [`AsmDrag::update`] (the joint solver's weighted
//!   minimum-norm step, Newton projection, limit clamp, ASM-04): the whole mechanism follows
//!   live through the scene's placement overlay ([`AppCx::set_placement_overlay`]); nothing
//!   is recomputed or uploaded.
//! - **Limits:** a joint value that reaches a limit stops there; the status bar says which
//!   joint, which value and which end ("Stopped: Joint2 reached its maximum rotation (90
//!   deg)"), and its DOF arrows turn red.
//! - **DOF arrows:** while dragging, every joint of the dragged system shows arrows for each
//!   value it leaves free on its glyph (rings get tangent arrows, slides long arrows), and the
//!   glyphs follow the moving parts ([`AssemblyLayer`]).
//! - **Release:** [`AsmDrag::finish`] applies the joints' rest values and gives one
//!   `SetPendingPositions` with every occurrence that moved and the joint states (Direct mode:
//!   `PlaceOccurrences`): one undo entry "Drag", a pending move to Capture or Revert (ASM-13).
//!   The overlay keeps the released place until the evaluation catches up. Esc cancels.
//! - A grounded component or one fixed by its joints does not move; the status bar says why.
//!
//! [`AppCx::set_placement_overlay`]: crate::app::AppCx::set_placement_overlay

use std::borrow::Cow;
use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_doc::joints::{
    AsmDrag, AsmError, AsmItem, DragTarget, JointEval, JointState, Limits, Stop, ValueSel,
};
use amg_doc::{Command, ComponentId, Evaluated, FeatureId, OccPath, OccurrenceId, Placements};

use super::glyphs::{self, JointGlyph};
use super::state::AssemblyLayer;
use crate::app::{CmdEnv, CommitBatch};
use crate::command::CmdId;
use crate::input::ViewportEvent;
use crate::pick::PickTarget;
use crate::tool::{FinishReason, HoverHit, InputResult, Tool, ToolCx};

/// Id of the drag tool (started by a viewport grab, not a command).
pub const DRAG_CMD: CmdId = CmdId("assembly.drag");

/// Undo label of a drag.
pub const DRAG_LABEL: &str = "Drag";

/// Values of a joint a drag stopped at, for the status bar.
#[derive(Clone, Debug, PartialEq)]
struct StopInfo {
    /// The limited joint (`None`: a contact).
    feature: Option<FeatureId>,
    value: ValueSel,
    text: String,
}

/// The joint-aware drag of one grabbed component (see the module docs).
pub struct DragTool {
    /// The grabbed occurrence path, from the root.
    path: OccPath,
    /// The grabbed world point when the drag started.
    grab: Point3,
    /// Normal of the drag plane through `grab` (the camera's view direction).
    normal: Option<Vec3>,
    drag: Option<AsmDrag>,
    /// Why nothing moves (grounded, fixed by joints).
    blocked: Option<String>,
    /// The newest frame's placements and stop.
    placements: Option<Arc<Placements>>,
    stopped: Option<Stop>,
    stop: Option<StopInfo>,
    /// The newest target point.
    target: Option<Point3>,
    /// Occurrences the drag moves.
    moving: Vec<OccurrenceId>,
    dof: u32,
    /// Drag frames solved (each one without a recompute).
    frames: u32,
    /// A frame changed since the overlay was last sent.
    dirty: bool,
    /// An overlay was sent and not cleared yet.
    shown: bool,
    /// Joint labels as the timeline shows them ("Joint2").
    labels: HashMap<FeatureId, String>,
    /// Placements shown after the release (rest values applied).
    released: Option<Arc<Placements>>,
    units: amg_doc::UnitPrefs,
    /// The evaluated state the drag started in (joint items).
    evaluated: Arc<Evaluated>,
    /// Joint states at the start, to unwrap the values the status bar shows.
    seeds: HashMap<FeatureId, JointState>,
    /// Display names of the occurrences.
    names: HashMap<OccurrenceId, String>,
}

impl std::fmt::Debug for DragTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DragTool")
            .field("path", &self.path)
            .field("frames", &self.frames)
            .field("stopped", &self.stopped)
            .finish_non_exhaustive()
    }
}

impl DragTool {
    /// A drag of the occurrence path `path` (from the root) grabbed at the world point `grab`.
    /// `None` if the path is not an occurrence the drag can use (a root body, a stale path).
    pub fn new(env: &CmdEnv<'_>, path: OccPath, grab: Point3) -> Option<DragTool> {
        if path.is_empty() {
            return None;
        }
        let (drag, blocked) = match AsmDrag::start(env.design, env.evaluated, &path, grab) {
            Ok(d) => (Some(d), None),
            Err(AsmError::Grounded(o)) => (
                None,
                Some(format!(
                    "{} is grounded and cannot be moved",
                    occurrence_name(env, o)
                )),
            ),
            Err(AsmError::NoFreedom) => (
                None,
                Some(format!(
                    "{} is fixed by its joints and cannot be dragged",
                    path.last()
                        .map_or_else(String::new, |o| occurrence_name(env, *o))
                )),
            ),
            Err(_) => return None,
        };
        let (moving, dof) = drag
            .as_ref()
            .map_or((Vec::new(), 0), |d| (d.moving(), d.dof()));
        Some(DragTool {
            path,
            grab,
            normal: None,
            drag,
            blocked,
            placements: None,
            stopped: None,
            stop: None,
            target: None,
            moving,
            dof,
            frames: 0,
            dirty: false,
            shown: false,
            labels: HashMap::new(),
            released: None,
            units: env.design.meta().default_units.clone(),
            evaluated: Arc::clone(env.evaluated),
            seeds: env
                .evaluated
                .asm_items()
                .filter_map(|(f, _, _)| Some((f, env.design.joint_state(f)?.clone())))
                .collect(),
            names: env
                .design
                .occurrences()
                .map(|(o, _)| (o, occurrence_name(env, o)))
                .collect(),
        })
    }

    /// The grabbed occurrence path (from the root).
    pub fn path(&self) -> &[OccurrenceId] {
        &self.path
    }

    /// The grabbed world point.
    pub fn grab_point(&self) -> Point3 {
        self.grab
    }

    /// Occurrences the drag moves (the dragged system), ascending.
    pub fn moving(&self) -> &[OccurrenceId] {
        &self.moving
    }

    /// Remaining DOF of the dragged system.
    pub fn dof(&self) -> u32 {
        self.dof
    }

    /// Drag frames solved so far.
    pub fn frames(&self) -> u32 {
        self.frames
    }

    /// The placements of the newest frame.
    pub fn placements(&self) -> Option<&Arc<Placements>> {
        self.placements.as_ref()
    }

    /// Why the newest frame stopped short of the pointer (a limit), if it did.
    pub fn stopped(&self) -> Option<&Stop> {
        self.stopped.as_ref()
    }

    /// Why nothing moves, if nothing can.
    pub fn blocked(&self) -> Option<&str> {
        self.blocked.as_deref()
    }

    /// The newest target point (world).
    pub fn target(&self) -> Option<Point3> {
        self.target
    }

    /// Pulls the grab point toward the world point `p` (one frame; scripts, tests and the
    /// pointer).
    pub fn drag_to(&mut self, p: Point3) {
        let Some(drag) = &mut self.drag else {
            return;
        };
        let _span = tracing::debug_span!("amg_ui.assembly.drag_frame").entered();
        let frame = drag.update(DragTarget::Point(p));
        self.target = Some(p);
        self.frames += 1;
        self.dof = frame.dof;
        self.stop = match &frame.stopped {
            Some(Stop::Limit(f, sel)) => Some(StopInfo {
                feature: Some(*f),
                value: *sel,
                text: self.limit_text(&frame.placements, *f, *sel),
            }),
            Some(Stop::Contact(a, b)) => Some(StopInfo {
                feature: None,
                value: ValueSel::Rotation,
                text: format!("Stopped: {} touches {}", self.name(a), self.name(b)),
            }),
            // Only a driven value is blocked ([`AsmDrag::drive_to`]), not a pulled point.
            Some(Stop::Blocked(..)) | None => None,
        };
        self.stopped = frame.stopped;
        self.placements = Some(frame.placements);
        self.dirty = true;
    }

    /// The name of the last occurrence of `path`.
    fn name(&self, path: &[OccurrenceId]) -> String {
        path.last()
            .and_then(|o| self.names.get(o).cloned())
            .unwrap_or_default()
    }

    /// "Stopped: Joint2 reached its maximum rotation (90 deg)".
    fn limit_text(&self, p: &Placements, f: FeatureId, sel: ValueSel) -> String {
        let label = self
            .labels
            .get(&f)
            .cloned()
            .unwrap_or_else(|| format!("Joint {}", f.0));
        let Some((j, value)) = joint_value(&self.evaluated, &self.seeds, p, f, sel) else {
            return limit_message(&label, sel, None, &self.units);
        };
        let limits = j
            .limits
            .iter()
            .find(|(s, _)| *s == sel)
            .map(|(_, l)| *l)
            .unwrap_or_default();
        limit_message(&label, sel, Some((limits, value)), &self.units)
    }

    /// The status text: why it stopped, or why it cannot move, or how to use it.
    pub fn status_text(&self) -> String {
        if let Some(b) = &self.blocked {
            return b.clone();
        }
        if let Some(s) = &self.stop {
            return s.text.clone();
        }
        format!(
            "Drag: the components follow the pointer through their joints ({} DOF); release leaves a pending move, Esc cancels",
            self.dof
        )
    }

    /// The glyphs of the dragged joints at the newest frame, each with the value a limit
    /// stopped (if one did).
    pub fn dof_glyphs(&self) -> Vec<(JointGlyph, Option<ValueSel>)> {
        let Some(p) = &self.placements else {
            return Vec::new();
        };
        let dragged: Vec<FeatureId> = self
            .evaluated
            .asm_items()
            .filter_map(|(f, _, item)| match item {
                AsmItem::Joint(j) if self.touches(j) => Some(f),
                _ => None,
            })
            .collect();
        glyphs::joint_glyphs(self.evaluated.asm_items(), p)
            .into_iter()
            .filter(|g| dragged.contains(&g.feature))
            .map(|g| {
                let stopped = self
                    .stop
                    .as_ref()
                    .filter(|s| s.feature == Some(g.feature))
                    .map(|s| s.value);
                (g, stopped)
            })
            .collect()
    }

    /// The joint connects an occurrence the drag moves.
    fn touches(&self, j: &JointEval) -> bool {
        [&j.a_path, &j.b_path]
            .iter()
            .any(|p| p.iter().any(|o| self.moving.contains(o)))
    }

    /// Sends the newest frame to the scene and the glyph layer.
    fn push_overlay(&mut self, cx: &mut ToolCx<'_>) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let Some(p) = self.placements.clone() else {
            return;
        };
        self.shown = true;
        if let Some(l) = cx.app().doc_layer::<AssemblyLayer>() {
            l.set_glyph_placements(Some(Arc::clone(&p)));
        }
        cx.app().set_placement_overlay(Some(p));
    }

    /// The placements after the release (rest values applied), as last shown.
    pub fn released_placements(&self) -> Option<&Arc<Placements>> {
        self.released.as_ref()
    }

    fn plane_point(&self, ray: &amg_core::Ray3) -> Option<Point3> {
        let n = self.normal?;
        let d = ray.dir.get().dot(n);
        if d.abs() < 1e-9 {
            return None;
        }
        let t = (self.grab - ray.origin).dot(n) / d;
        Some(ray.origin + ray.dir.get() * t)
    }
}

/// "Stopped: Joint2 reached its maximum rotation (90 deg)": the end of the limits nearest to
/// the value. `at` is the limits and the value where it stopped, if known.
pub(super) fn limit_message(
    label: &str,
    sel: ValueSel,
    at: Option<(Limits, f64)>,
    units: &amg_doc::UnitPrefs,
) -> String {
    let what = value_name(sel);
    let Some((limits, value)) = at else {
        return format!("Stopped: {label} reached a {what} limit");
    };
    let ends = [("minimum", limits.min), ("maximum", limits.max)];
    let (end, bound) = ends
        .iter()
        .filter_map(|(n, b)| b.map(|b| (*n, b)))
        .min_by(|x, y| (x.1 - value).abs().total_cmp(&(y.1 - value).abs()))
        .unwrap_or(("limit", value));
    let shown = crate::manip::field_text(bound, super::joint::dim_of(sel), units);
    format!("Stopped: {label} reached its {end} {what} ({shown})")
}

/// The display name of an occurrence: its name, else its component's.
pub(super) fn occurrence_name(env: &CmdEnv<'_>, o: OccurrenceId) -> String {
    env.design.occurrence(o).map_or_else(
        || format!("Component {}", o.0),
        |d| {
            d.name
                .clone()
                .unwrap_or_else(|| super::actions::component_name(env.design, d.component))
        },
    )
}

/// Lower-case name of a joint value.
pub(super) fn value_name(sel: ValueSel) -> &'static str {
    match sel {
        ValueSel::Rotation => "rotation",
        ValueSel::Slide => "slide",
        ValueSel::SlideX => "x slide",
        ValueSel::SlideY => "y slide",
        ValueSel::Pitch => "pitch",
        ValueSel::Yaw => "yaw",
        ValueSel::Roll => "roll",
    }
}

/// Joint `f`'s evaluated item and its value `sel` under `p` (unwrapped near the design's
/// joint state).
fn joint_value(
    evaluated: &Evaluated,
    seeds: &HashMap<FeatureId, JointState>,
    p: &Placements,
    f: FeatureId,
    sel: ValueSel,
) -> Option<(JointEval, f64)> {
    let (ctx, j) = evaluated.asm_items().find_map(|(id, c, item)| match item {
        AsmItem::Joint(j) if id == f => Some((c, j.clone())),
        _ => None,
    })?;
    let world = |ctx: ComponentId, path: &[OccurrenceId]| {
        let mut full = p.paths_of(ctx).into_iter().next()?;
        full.extend_from_slice(path);
        p.world(&full)
    };
    let a = world(ctx, &j.a_path)? * j.a;
    let b = world(ctx, &j.b_path)? * j.b;
    let seed = seeds.get(&f);
    let st = amg_doc::joints::joint_values(&j, &a, &b, seed);
    let v = st.values.iter().find(|(s, _)| *s == sel)?.1;
    Some((j, v))
}

/// The timeline label of every node ("Joint2").
pub(super) fn node_labels(
    design: &amg_doc::Design,
    registry: &crate::UiRegistry,
) -> HashMap<FeatureId, String> {
    let mut ordinals = HashMap::new();
    design
        .timeline()
        .nodes()
        .map(|n| {
            let (_, label) = crate::timeline::node_label(n, registry, &mut ordinals);
            (n.id, label)
        })
        .collect()
}

impl Tool for DragTool {
    fn id(&self) -> CmdId {
        DRAG_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Drag".into()
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        let labels = {
            let app = cx.app();
            node_labels(app.env().design, app.registry())
        };
        self.labels = labels;
        self.normal = cx.camera().map(|v| {
            let c = v.camera;
            (c.target - c.eye).normalize_or_zero()
        });
        if self.blocked.is_some() {
            cx.set_cursor(egui::CursorIcon::NotAllowed);
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::DragStart {
                button: egui::PointerButton::Primary,
                ..
            } => {
                if self.normal.is_none() {
                    self.normal = cx.camera().map(|v| {
                        let c = v.camera;
                        (c.target - c.eye).normalize_or_zero()
                    });
                }
                InputResult::Consumed
            }
            ViewportEvent::Drag {
                button: egui::PointerButton::Primary,
                ray,
                ..
            } => {
                if let Some(p) = self.plane_point(ray) {
                    self.drag_to(p);
                }
                cx.app().request_repaint();
                InputResult::Consumed
            }
            ViewportEvent::DragEnd {
                button: egui::PointerButton::Primary,
                ..
            }
            | ViewportEvent::Release {
                button: egui::PointerButton::Primary,
                ..
            } => {
                cx.request_finish(FinishReason::Commit);
                InputResult::Consumed
            }
            ViewportEvent::Press { .. }
            | ViewportEvent::Click { .. }
            | ViewportEvent::DragStart { .. }
            | ViewportEvent::Drag { .. }
            | ViewportEvent::DragEnd { .. }
            | ViewportEvent::Release { .. }
            | ViewportEvent::Hover { .. }
            | ViewportEvent::Scroll { .. } => InputResult::Consumed,
            ViewportEvent::Key { .. } | ViewportEvent::Text(_) => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        cx.set_cursor(if self.blocked.is_some() {
            egui::CursorIcon::NotAllowed
        } else {
            egui::CursorIcon::Grabbing
        });
        self.push_overlay(cx);
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        let Some(cam) = cx.camera() else {
            return;
        };
        for (g, stopped) in self.dof_glyphs() {
            let wpp = cam.world_per_point(g.frame.translation);
            g.draw_dof(out, wpp, stopped);
        }
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(self.status_text().into())
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        let drag = self.drag.take();
        let batch = match (reason, drag) {
            (FinishReason::Commit, Some(d)) if self.frames > 0 => {
                let command = d.finish();
                let moves = match &command {
                    Command::SetPendingPositions { moves, .. }
                    | Command::PlaceOccurrences { moves, .. } => moves.clone(),
                    _ => Vec::new(),
                };
                if moves.is_empty() {
                    None
                } else {
                    let base = self
                        .placements
                        .clone()
                        .unwrap_or_else(|| Arc::clone(cx.env().evaluated.placements()));
                    self.released = Some(Arc::new(base.with_locals(&moves)));
                    Some(CommitBatch {
                        label: DRAG_LABEL.into(),
                        commands: vec![command],
                    })
                }
            }
            _ => None,
        };
        if let Some(released) = self.released.clone().filter(|_| batch.is_some()) {
            // Keep the released place (rest values applied) until the evaluation caught up.
            let revision = cx.app().doc_tab().document.history().revision();
            cx.app().set_placement_overlay(Some(Arc::clone(&released)));
            match cx.app().doc_layer::<AssemblyLayer>() {
                Some(l) => {
                    l.set_glyph_placements(Some(released));
                    l.hold_overlay(revision);
                }
                None => cx.app().set_placement_overlay(None),
            }
        } else if self.shown {
            cx.app().set_placement_overlay(None);
            if let Some(l) = cx.app().doc_layer::<AssemblyLayer>() {
                l.set_glyph_placements(None);
            }
        }
        self.shown = false;
        batch
    }
}

/// The grab handler: a primary drag without modifiers on a body placed by an occurrence
/// starts a [`DragTool`] on that occurrence path.
pub(super) fn grab(
    env: &CmdEnv<'_>,
    hover: &HoverHit,
    mods: egui::Modifiers,
) -> Option<Box<dyn Tool>> {
    if mods.ctrl || mods.shift || mods.command || mods.alt {
        return None;
    }
    let path = match hover.item.target {
        PickTarget::Body { instance, .. } => env.instance_paths.get(instance as usize)?.clone(),
        PickTarget::Occurrence(_) => match &hover.item.entity {
            amg_doc::EntityRef::InContext { path, .. } => path.clone(),
            _ => return None,
        },
        _ => return None,
    };
    let tool = DragTool::new(env, path, hover.world)?;
    Some(Box::new(tool))
}
