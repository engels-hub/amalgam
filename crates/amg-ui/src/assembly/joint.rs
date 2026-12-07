//! The Joint and Joint Origin tools (S06 §4, §7, ASM-11): Fusion's Joint command.
//!
//! **Joint** (`assembly.joint`, also the editor of `assembly.joint` nodes):
//! - **Position** tab: *Component 1* (the side that moves, the feature's `from`) and
//!   *Component 2* (the side that stays, `to`) are snap selections ([`super::snap`]): hovering
//!   a face, edge or vertex shows its keypoints and the one the cursor snaps to; a click keeps
//!   it and moves on to the next selection. Alignment: *Angle* and *Offset X / Y / Z* turn and
//!   move Component 2's origin (`to.align`), *Flip* turns Component 1 over (`from.align.flip`).
//! - **Motion** tab: the joint type with its pictogram, the rotate / slide axis and the
//!   pin-slot slide axis.
//! - **Limits** tab: minimum, maximum and rest of every value of the type.
//! - **Animate** plays the joint's motion in the preview (the limits' range, else a full turn
//!   / ±20 mm) until *Stop* or an edit.
//!
//! The preview snaps Component 1 onto Component 2 with [`amg_doc::joints::snap_placement`] at
//! the joint values 0 (or the animated ones) and shows it through the scene's placement
//! overlay: no recompute, no upload. A grounded Component 1 with a free Component 2 snaps the
//! other way. OK commits `AddFeature` and the snap as `SetOccurrenceTransforms` in one undo
//! entry ("Joint"): a joint needs no Capture Position (S06 §2), and nothing stays pending for
//! the moved occurrence. Editing commits `EditFeature`, `SetParamExpr` for changed bound
//! expressions and the snap.
//!
//! The joint solver (ASM-04) is not used: the preview and the animation place the moving side
//! in closed form, which is exact for one joint between two occurrences.
//!
//! **Joint Origin** (`assembly.joint_origin`): one snap selection and the same alignment
//! fields; OK adds an `assembly.joint_origin` (construction frame) in the active component.
//! It is position dependent, so it asks Capture / Revert / Cancel first while moves are
//! pending ([`super::guard_tool_start`]).

use std::borrow::Cow;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Dimension, Transform};
use amg_doc::joints::{JointAxis, JointEval, JointKind, JointState, ValueSel, snap_placement};
use amg_doc::param::ParamTable;
use amg_doc::{
    Command, ComponentId, Design, Evaluated, Expr, ExprSrc, FeatureBox, FeatureId, OccPath,
    OccurrenceId, ParamId, Placements,
};
use amg_features::assembly::{
    JointFeature, JointOrigin, JointOriginFeature, LimitSpec, origin_frame_in,
};

use super::snap::{SNAP_FILTER, Snap, SnapPicker, draw_snap};
use super::state::AssemblyLayer;
use crate::app::{CmdEnv, CommitBatch};
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::module::IconId;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, ExprInput};

/// The Joint command.
pub const JOINT_CMD: CmdId = CmdId("assembly.joint");
/// The Joint Origin command.
pub const JOINT_ORIGIN_CMD: CmdId = CmdId("assembly.joint_origin");

/// One animation cycle, seconds.
pub const ANIMATE_PERIOD_S: f64 = 3.0;
/// Slides without limits are animated over ± this, mm.
pub const ANIMATE_SLIDE_MM: f64 = 20.0;

/// Accessible names of the dialogs' widgets.
pub mod labels {
    /// The moving side's snap selection.
    pub const COMPONENT_1: &str = "Component 1";
    /// The other side's snap selection.
    pub const COMPONENT_2: &str = "Component 2";
    /// The Joint Origin's snap selection.
    pub const ORIGIN: &str = "Origin";
    /// Tabs.
    pub const POSITION: &str = "Position";
    /// Tabs.
    pub const MOTION: &str = "Motion";
    /// Tabs.
    pub const LIMITS: &str = "Limits";
    /// Alignment: rotation about the origin's z.
    pub const ANGLE: &str = "Angle";
    /// Alignment: offsets along the origin's axes.
    pub const OFFSET_X: &str = "Offset X";
    /// Alignment.
    pub const OFFSET_Y: &str = "Offset Y";
    /// Alignment.
    pub const OFFSET_Z: &str = "Offset Z";
    /// Flip (turns the origin over).
    pub const FLIP: &str = "Flip";
    /// Plays the motion.
    pub const ANIMATE: &str = "Animate";
    /// Stops the animation.
    pub const STOP: &str = "Stop";
    /// Motion axis choice.
    pub const AXIS: &str = "Rotation / slide axis";
    /// Pin-slot slide axis choice.
    pub const SLIDE_AXIS: &str = "Slide axis";
    /// Limit check boxes and fields, followed by the value's name ("Minimum Rotation").
    pub const MIN: &str = "Minimum";
    /// See [`MIN`].
    pub const MAX: &str = "Maximum";
    /// See [`MIN`].
    pub const REST: &str = "Rest";
}

/// The joint type's name in the dialog and the timeline.
pub fn kind_label(k: JointKind) -> &'static str {
    match k {
        JointKind::Rigid => "Rigid",
        JointKind::Revolute => "Revolute",
        JointKind::Slider => "Slider",
        JointKind::Cylindrical => "Cylindrical",
        JointKind::PinSlot => "Pin-slot",
        JointKind::Planar => "Planar",
        JointKind::Ball => "Ball",
    }
}

/// The joint type's pictogram (registered by this module).
pub fn kind_icon(k: JointKind) -> IconId {
    IconId(match k {
        JointKind::Rigid => "joint-rigid",
        JointKind::Revolute => "joint-revolute",
        JointKind::Slider => "joint-slider",
        JointKind::Cylindrical => "joint-cylindrical",
        JointKind::PinSlot => "joint-pin-slot",
        JointKind::Planar => "joint-planar",
        JointKind::Ball => "joint-ball",
    })
}

/// The name of a joint value.
pub fn value_label(v: ValueSel) -> &'static str {
    match v {
        ValueSel::Rotation => "Rotation",
        ValueSel::Slide => "Slide",
        ValueSel::SlideX => "Slide X",
        ValueSel::SlideY => "Slide Y",
        ValueSel::Pitch => "Pitch",
        ValueSel::Yaw => "Yaw",
        ValueSel::Roll => "Roll",
    }
}

pub(super) fn axis_label(a: JointAxis) -> &'static str {
    match a {
        JointAxis::X => "X",
        JointAxis::Y => "Y",
        JointAxis::Z => "Z",
    }
}

pub(super) fn dim_of(v: ValueSel) -> Dimension {
    if v.is_angle() {
        Dimension::ANGLE
    } else {
        Dimension::LENGTH
    }
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

// ---- expression fields --------------------------------------------------------------------

/// The text of one expression field and the model parameter it is bound to (edit).
#[derive(Clone, Debug, PartialEq)]
pub(super) struct ExprField {
    pub(super) text: String,
    pub(super) param: Option<ParamId>,
    dim: Dimension,
}

impl ExprField {
    pub(super) fn new(text: &str, dim: Dimension) -> ExprField {
        ExprField {
            text: text.to_owned(),
            param: None,
            dim,
        }
    }

    pub(super) fn of(e: &Expr, dim: Dimension, params: &ParamTable) -> ExprField {
        match e {
            Expr::Inline(src) => ExprField {
                text: src.0.clone(),
                param: None,
                dim,
            },
            Expr::Param(p) => ExprField {
                text: params.get(*p).map(|q| q.expr.0.clone()).unwrap_or_default(),
                param: Some(*p),
                dim,
            },
        }
    }

    /// The expression a commit stores (the bound parameter, else the text).
    pub(super) fn stored(&self) -> Expr {
        match self.param {
            Some(p) => Expr::Param(p),
            None => inline(self.text.trim()),
        }
    }

    /// The expression a preview evaluates (always the text).
    pub(super) fn preview(&self) -> Expr {
        inline(self.text.trim())
    }

    /// The bound parameter's new source, if the text changed.
    pub(super) fn changed(&self, params: &ParamTable) -> Option<(ParamId, String)> {
        let p = self.param?;
        let now = params.get(p).map(|q| q.expr.0.trim().to_owned());
        (now.as_deref() != Some(self.text.trim())).then(|| (p, self.text.trim().to_owned()))
    }

    /// The value, or the error message.
    pub(super) fn value(
        &self,
        params: &ParamTable,
        units: &amg_doc::UnitPrefs,
    ) -> Result<f64, String> {
        params
            .resolve(&self.preview(), self.dim, units)
            .map(|q| q.value)
            .map_err(|e| e.to_string())
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        label: &str,
        params: &ParamTable,
        units: &amg_doc::UnitPrefs,
    ) -> bool {
        let r = ExprInput::new(&mut self.text, self.dim, params, units)
            .accessible_name(label)
            .id_salt(("amg_joint_field", label))
            .desired_width(110.0)
            .bound_param(self.param)
            .show(ui);
        r.changed || r.committed
    }
}

/// Angle, offsets and flip of an origin.
#[derive(Clone, Debug, PartialEq)]
struct AlignFields {
    angle: ExprField,
    offset: [ExprField; 3],
    flip: bool,
}

impl AlignFields {
    fn new() -> AlignFields {
        AlignFields {
            angle: ExprField::new("0 deg", Dimension::ANGLE),
            offset: std::array::from_fn(|_| ExprField::new("0 mm", Dimension::LENGTH)),
            flip: false,
        }
    }

    fn of(a: &amg_features::assembly::Align, flip: bool, params: &ParamTable) -> AlignFields {
        AlignFields {
            angle: ExprField::of(&a.angle, Dimension::ANGLE, params),
            offset: std::array::from_fn(|i| ExprField::of(&a.offset[i], Dimension::LENGTH, params)),
            flip,
        }
    }

    fn fields(&self) -> impl Iterator<Item = &ExprField> {
        std::iter::once(&self.angle).chain(self.offset.iter())
    }

    /// Writes angle and offsets into `a` (stored or preview expressions).
    fn apply(&self, a: &mut amg_features::assembly::Align, preview: bool) {
        let e = |f: &ExprField| if preview { f.preview() } else { f.stored() };
        a.angle = e(&self.angle);
        for (o, f) in a.offset.iter_mut().zip(&self.offset) {
            *o = e(f);
        }
    }

    /// The first field that does not evaluate.
    fn error(&self, params: &ParamTable, units: &amg_doc::UnitPrefs) -> Option<String> {
        self.fields().find_map(|f| f.value(params, units).err())
    }

    /// Draws the fields; true if one changed.
    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        params: &ParamTable,
        units: &amg_doc::UnitPrefs,
        with_flip: bool,
    ) -> bool {
        let mut changed = false;
        egui::Grid::new("amg_joint_align")
            .num_columns(2)
            .show(ui, |ui| {
                for (f, label) in std::iter::once(&mut self.angle)
                    .chain(self.offset.iter_mut())
                    .zip([
                        labels::ANGLE,
                        labels::OFFSET_X,
                        labels::OFFSET_Y,
                        labels::OFFSET_Z,
                    ])
                {
                    ui.label(label);
                    changed |= f.ui(ui, label, params, units);
                    ui.end_row();
                }
            });
        if with_flip && crate::widgets::flip(ui, labels::FLIP, &mut self.flip).changed() {
            changed = true;
        }
        changed
    }
}

/// Minimum, maximum and rest of one value: on / off and the expression.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct LimitRow {
    pub(super) value: ValueSel,
    pub(super) on: [bool; 3],
    pub(super) fields: [ExprField; 3],
}

impl LimitRow {
    pub(super) fn new(value: ValueSel) -> LimitRow {
        let d = dim_of(value);
        let (lo, hi) = if value.is_angle() {
            ("0 deg", "90 deg")
        } else {
            ("0 mm", "10 mm")
        };
        LimitRow {
            value,
            on: [false; 3],
            fields: [
                ExprField::new(lo, d),
                ExprField::new(hi, d),
                ExprField::new(lo, d),
            ],
        }
    }

    pub(super) fn of(value: ValueSel, spec: &LimitSpec, params: &ParamTable) -> LimitRow {
        let mut row = LimitRow::new(value);
        for (i, e) in [&spec.min, &spec.max, &spec.rest].into_iter().enumerate() {
            if let Some(e) = e {
                row.on[i] = true;
                row.fields[i] = ExprField::of(e, dim_of(value), params);
            }
        }
        row
    }

    pub(super) fn spec(&self, preview: bool) -> Option<LimitSpec> {
        let e = |i: usize| {
            self.on[i].then(|| {
                if preview {
                    self.fields[i].preview()
                } else {
                    self.fields[i].stored()
                }
            })
        };
        let spec = LimitSpec {
            min: e(0),
            max: e(1),
            rest: e(2),
        };
        (spec.min.is_some() || spec.max.is_some() || spec.rest.is_some()).then_some(spec)
    }

    /// `(min, max)` when both are on and evaluate.
    pub(super) fn range(
        &self,
        params: &ParamTable,
        units: &amg_doc::UnitPrefs,
    ) -> Option<(f64, f64)> {
        if !(self.on[0] && self.on[1]) {
            return None;
        }
        Some((
            self.fields[0].value(params, units).ok()?,
            self.fields[1].value(params, units).ok()?,
        ))
    }
}

// ---- the joint tool -----------------------------------------------------------------------

/// Which tab of the Joint dialog is shown.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum JointTab {
    /// Snap selections and alignment.
    Position,
    /// Type and axes.
    Motion,
    /// Limits.
    Limits,
}

/// A playing (or frozen) animation.
#[derive(Copy, Clone, Debug, PartialEq)]
struct Anim {
    /// Cycles.
    phase: f64,
    /// When the phase was last advanced.
    last: Option<Instant>,
    /// Scripted: the phase does not advance.
    frozen: bool,
}

/// The node being edited.
#[derive(Clone, Debug)]
struct Editing {
    id: FeatureId,
    old: JointFeature,
}

/// One side of the joint: its origin (path from the root) and, for drawing, its world frame.
#[derive(Clone, Debug, PartialEq)]
struct Side {
    origin: JointOrigin,
    frame: Option<Transform>,
}

impl Side {
    fn of_snap(s: &Snap) -> Side {
        Side {
            origin: s.origin(),
            frame: Some(s.frame),
        }
    }
}

/// The joint's moving side and its new local placement (relative to its parent).
pub(super) type SnapMove = (OccurrenceId, Transform);

/// The Joint tool (see the module docs).
#[derive(Debug)]
pub struct JointTool {
    edit: Option<Editing>,
    /// The joint's context component and its first path from the root.
    context: ComponentId,
    ctx_path: OccPath,
    /// Component 1 (`from`, moves) and Component 2 (`to`, stays).
    sides: [Option<Side>; 2],
    /// The snap selection that takes clicks (`None`: both are set).
    active: Option<usize>,
    kind: JointKind,
    motion_axis: JointAxis,
    slide_axis: JointAxis,
    /// Angle and offsets of Component 2's origin; flip of Component 1's.
    align: AlignFields,
    limits: Vec<LimitRow>,
    tab: JointTab,
    picker: SnapPicker,
    /// The animation (`None`: not animating).
    animation: Option<Anim>,
    dirty: bool,
    shown: bool,
    last_overlay: Option<Arc<Placements>>,
    last_snap: Option<Result<SnapMove, String>>,
    units: amg_doc::UnitPrefs,
}

impl JointTool {
    fn new(init: &ToolInit<'_>) -> JointTool {
        let env = &init.env;
        let units = env.design.meta().default_units.clone();
        let mut t = JointTool {
            edit: None,
            context: env.active_component,
            ctx_path: Vec::new(),
            sides: [None, None],
            active: Some(0),
            kind: JointKind::Rigid,
            motion_axis: JointAxis::Z,
            slide_axis: JointAxis::X,
            align: AlignFields::new(),
            limits: Vec::new(),
            tab: JointTab::Position,
            picker: SnapPicker::default(),
            animation: None,
            dirty: true,
            shown: false,
            last_overlay: None,
            last_snap: None,
            units,
        };
        if let Some(id) = init.edit
            && let Some((_, node)) = env.design.timeline().node(id)
            && let Some(f) = node.feature.downcast_ref::<JointFeature>()
        {
            t.context = node.context;
            t.load(env, id, f);
        }
        t.ctx_path = context_path(env.evaluated, t.context);
        t.sync_limits();
        t
    }

    fn load(&mut self, env: &CmdEnv<'_>, id: FeatureId, f: &JointFeature) {
        let params = env.design.params();
        let ctx_path = context_path(env.evaluated, self.context);
        let side = |o: &JointOrigin| {
            let mut origin = o.clone();
            origin.path = [ctx_path.as_slice(), o.path.as_slice()].concat();
            let mut plain = origin.clone();
            plain.align = amg_features::assembly::Align::default();
            let frame = origin_frame_in(env.design, env.evaluated, &plain).ok();
            Side { origin, frame }
        };
        self.sides = [Some(side(&f.from)), Some(side(&f.to))];
        self.active = None;
        self.kind = f.kind;
        self.motion_axis = f.motion_axis;
        self.slide_axis = f.slide_axis.unwrap_or(JointAxis::X);
        self.align = AlignFields::of(&f.to.align, f.from.align.flip, params);
        self.limits = f
            .limits
            .iter()
            .map(|(v, s)| LimitRow::of(*v, s, params))
            .collect();
        self.edit = Some(Editing { id, old: f.clone() });
    }

    // ---- scripting / tests ----

    /// Component 1 (index 0) and Component 2 (index 1) as picked: origin with the path from
    /// the root.
    pub fn side(&self, i: usize) -> Option<&JointOrigin> {
        self.sides.get(i)?.as_ref().map(|s| &s.origin)
    }

    /// Sets a snap selection as if clicked (scripts and tests) and moves on to the next.
    pub fn set_side(&mut self, i: usize, snap: &Snap) {
        self.sides[i] = Some(Side::of_snap(snap));
        self.active = self.sides.iter().position(Option::is_none);
        self.stop_animation();
        self.dirty = true;
    }

    /// The snap selection that takes the next click.
    pub fn active_side(&self) -> Option<usize> {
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

    /// Changes the joint type (limits of values the new type does not have are dropped).
    pub fn set_kind(&mut self, kind: JointKind) {
        if kind != self.kind {
            self.kind = kind;
            self.sync_limits();
            self.stop_animation();
            self.dirty = true;
        }
    }

    /// The shown tab.
    pub fn tab(&self) -> JointTab {
        self.tab
    }

    /// Sets the alignment texts: angle, offsets x / y / z, flip.
    pub fn set_align(&mut self, angle: &str, offset: [&str; 3], flip: bool) {
        self.align.angle.text = angle.to_owned();
        for (f, s) in self.align.offset.iter_mut().zip(offset) {
            s.clone_into(&mut f.text);
        }
        self.align.flip = flip;
        self.dirty = true;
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

    /// Starts playing the motion (one cycle per [`ANIMATE_PERIOD_S`], until stopped).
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

    /// The animation phase shown, in cycles.
    pub fn animation_phase(&self) -> Option<f64> {
        self.animation.map(|a| a.phase)
    }

    /// Whether the motion is being played.
    pub fn animating(&self) -> bool {
        self.animation.is_some()
    }

    /// Stops the animation (the preview returns to the snap).
    pub fn stop_animation(&mut self) {
        if self.animation.take().is_some() {
            self.dirty = true;
        }
    }

    /// The placements of the last preview sent to the scene.
    pub fn preview_placements(&self) -> Option<&Arc<Placements>> {
        self.last_overlay.as_ref()
    }

    /// The joint values the preview shows now (0, or the animation's).
    pub fn preview_values(&self, env: &CmdEnv<'_>) -> JointState {
        match self.animation {
            Some(a) => self.animated_values(env, a.phase),
            None => JointState::default(),
        }
    }

    /// The values at `phase` (cycles): each value runs over its limits' range (both limits
    /// on), else a full turn for angles and ±[`ANIMATE_SLIDE_MM`] for slides.
    fn animated_values(&self, env: &CmdEnv<'_>, phase: f64) -> JointState {
        animated_values(
            self.kind,
            &self.limits,
            env.design.params(),
            &self.units,
            phase,
        )
    }

    fn sync_limits(&mut self) {
        self.limits = limit_rows(self.kind, &self.limits);
    }

    // ---- the feature and the snap ----

    /// The origins relative to the context (`None` if one is missing or outside it).
    fn origins(&self, preview: bool) -> Result<(JointOrigin, JointOrigin), String> {
        let (Some(from), Some(to)) = (&self.sides[0], &self.sides[1]) else {
            return Err("Select the joint origins of both components".into());
        };
        let rel = |o: &JointOrigin| -> Result<JointOrigin, String> {
            let path = o
                .path
                .strip_prefix(self.ctx_path.as_slice())
                .ok_or("Pick geometry inside the active component")?;
            let mut o = o.clone();
            o.path = path.to_vec();
            Ok(o)
        };
        let mut from = rel(&from.origin)?;
        let mut to = rel(&to.origin)?;
        from.align.flip = self.align.flip;
        self.align.apply(&mut to.align, preview);
        Ok((from, to))
    }

    /// The feature as it would be committed (`preview`: expressions as typed).
    fn feature(&self, preview: bool) -> Result<JointFeature, String> {
        let (from, to) = self.origins(preview)?;
        let limits = self
            .limits
            .iter()
            .filter_map(|r| Some((r.value, r.spec(preview)?)))
            .collect();
        Ok(JointFeature {
            kind: self.kind,
            motion_axis: self.motion_axis,
            slide_axis: (self.kind == JointKind::PinSlot).then_some(self.slide_axis),
            from,
            to,
            limits,
        })
    }

    /// Why OK is disabled, if it is.
    fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        let params = env.design.params();
        let f = match self.feature(true) {
            Ok(f) => f,
            Err(e) => return Some(e),
        };
        if let Some(e) = self.align.error(params, &self.units) {
            return Some(e);
        }
        if let Some(e) = limits_problem(&self.limits, params, &self.units) {
            return Some(e);
        }
        amg_doc::Feature::validate(&f).err().map(|e| e.to_string())
    }

    /// The snap of the moving side at `values` (see the module docs).
    fn snap_move(&self, env: &CmdEnv<'_>, values: &JointState) -> Result<SnapMove, String> {
        let f = self.feature(true)?;
        let eval = env.evaluated;
        let design = env.design;
        let root = |o: &JointOrigin| {
            let mut o = o.clone();
            o.path = [self.ctx_path.as_slice(), o.path.as_slice()].concat();
            o
        };
        let leaf = |o: &JointOrigin| -> Result<Transform, String> {
            let ro = root(o);
            let world = origin_frame_in(design, eval, &ro).map_err(|e| e.to_string())?;
            let place = eval
                .world_transform(&ro.path)
                .ok_or("The origin's component is not placed")?;
            Ok(place.inverse() * world)
        };
        let a = leaf(&f.to)?;
        let b = leaf(&f.from)? * Transform::from_rotation_x(PI);
        let j = JointEval {
            kind: f.kind,
            motion_axis: f.motion_axis,
            slide_axis: f.slide_axis,
            a_path: f.to.path.clone(),
            a,
            b_path: f.from.path.clone(),
            b,
            limits: Vec::new(),
        };
        let free = |path: &[OccurrenceId]| {
            path.first()
                .is_some_and(|o| design.occurrence(*o).is_some_and(|d| !d.grounded))
        };
        let placements = eval.placements();
        if free(&j.b_path) {
            let local = snap_placement(&j, placements, values).map_err(|e| e.to_string())?;
            return Ok((j.b_path[0], local));
        }
        if free(&j.a_path) {
            // Component 1 is fixed: snap Component 2 onto it (at the values' inverse pose).
            let swapped = JointEval {
                a_path: j.b_path.clone(),
                a: j.b,
                b_path: j.a_path.clone(),
                b: j.a,
                ..j.clone()
            };
            let local = snap_placement(&swapped, placements, &JointState::default())
                .map_err(|e| e.to_string())?;
            return Ok((swapped.b_path[0], local));
        }
        Err("Both components are fixed (grounded or the context itself)".into())
    }

    /// The commit for the dialog's state, or `None` if OK is not possible.
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        if self.problem(env).is_some() {
            return None;
        }
        let feature = self.feature(false).ok()?;
        let snap = self.snap_move(env, &JointState::default()).ok();
        let params = env.design.params();
        let mut commands = Vec::new();
        let label = match &self.edit {
            None => {
                commands.push(Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context: self.context,
                    name: None,
                });
                "Joint".to_owned()
            }
            Some(e) => {
                if feature != e.old {
                    commands.push(Command::EditFeature {
                        id: e.id,
                        feature: FeatureBox::new(feature),
                    });
                }
                for (id, expr) in self.bound_fields().filter_map(|f| f.changed(params)) {
                    commands.push(Command::SetParamExpr { id, expr });
                }
                "Edit Joint".to_owned()
            }
        };
        if let Some((o, local)) = snap {
            let current = env.evaluated.placements().local(o);
            let moved = current.is_none_or(|c| !c.abs_diff_eq(local, 1e-12));
            let pending = env.design.pending_positions().moves().any(|(p, _)| p == o);
            if self.edit.is_none() || moved || pending {
                commands.push(Command::SetOccurrenceTransforms {
                    moves: vec![(o, local)],
                });
            }
        }
        (!commands.is_empty()).then_some(CommitBatch { label, commands })
    }

    fn bound_fields(&self) -> impl Iterator<Item = &ExprField> {
        self.align.fields().chain(self.limits.iter().flat_map(|r| {
            r.fields
                .iter()
                .zip(r.on)
                .filter_map(|(f, on)| on.then_some(f))
        }))
    }

    /// Sends the preview placements when something changed.
    fn push_overlay(&mut self, cx: &mut ToolCx<'_>) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let _span = tracing::debug_span!("amg_ui.assembly.joint_preview").entered();
        let env = cx.env();
        let values = self.preview_values(&env);
        let snap = self.snap_move(&env, &values);
        let overlay = snap
            .as_ref()
            .ok()
            .and_then(|m| preview_placements(env.design, *m));
        self.last_snap = Some(snap);
        if overlay.is_none() && !self.shown {
            return;
        }
        self.shown = overlay.is_some();
        self.last_overlay.clone_from(&overlay);
        cx.app().set_placement_overlay(overlay);
    }

    fn tabs_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            for (t, label) in [
                (JointTab::Position, labels::POSITION),
                (JointTab::Motion, labels::MOTION),
                (JointTab::Limits, labels::LIMITS),
            ] {
                if ui.selectable_label(self.tab == t, label).clicked() {
                    self.tab = t;
                }
            }
        });
        ui.separator();
    }

    fn side_ui(&mut self, ui: &mut egui::Ui, i: usize, label: &str) {
        ui.horizontal(|ui| {
            ui.label(label);
            let text = match &self.sides[i] {
                Some(s) => origin_text(&s.origin),
                None => "Select".to_owned(),
            };
            let active = self.active == Some(i);
            let r = ui.selectable_label(active, text);
            r.widget_info(|| {
                egui::WidgetInfo::selected(egui::WidgetType::Button, true, active, label)
            });
            if r.clicked() {
                self.active = Some(i);
                self.picker.clear();
            }
            if self.sides[i].is_some() && ui.small_button("✕").on_hover_text("Clear").clicked() {
                self.sides[i] = None;
                self.active = Some(i);
                self.stop_animation();
                self.dirty = true;
            }
        });
    }

    fn motion_ui(&mut self, ui: &mut egui::Ui) {
        ui.label("Type");
        if let Some(k) = type_buttons(ui, self.kind) {
            self.set_kind(k);
        }
        if let Some((motion, slide)) = axes_ui(ui, self.kind, self.motion_axis, self.slide_axis) {
            if motion != self.motion_axis {
                self.stop_animation();
            }
            self.motion_axis = motion;
            self.slide_axis = slide;
            self.dirty = true;
        }
    }

    fn limits_ui(&mut self, ui: &mut egui::Ui, params: &ParamTable) {
        if limits_ui(ui, &mut self.limits, params, &self.units) {
            self.dirty = true;
        }
    }
}

/// The values of a joint of `kind` at `phase` (cycles): each value runs over its limits' range
/// (both limits on), else a full turn for angles and ±[`ANIMATE_SLIDE_MM`] for slides.
pub(super) fn animated_values(
    kind: JointKind,
    limits: &[LimitRow],
    params: &ParamTable,
    units: &amg_doc::UnitPrefs,
    phase: f64,
) -> JointState {
    let s = (TAU * phase).sin();
    let values = kind
        .values()
        .iter()
        .map(|&v| {
            let range = limits
                .iter()
                .find(|r| r.value == v)
                .and_then(|r| r.range(params, units));
            let x = match range {
                Some((lo, hi)) => lo + (hi - lo) * 0.5 * (1.0 - (TAU * phase).cos()),
                None if v.is_angle() => TAU * phase.rem_euclid(1.0) - PI,
                None => ANIMATE_SLIDE_MM * s,
            };
            (v, x)
        })
        .collect();
    JointState { values }
}

/// Limit rows for the values of `kind`, keeping the rows of `old` that still apply.
pub(super) fn limit_rows(kind: JointKind, old: &[LimitRow]) -> Vec<LimitRow> {
    kind.values()
        .iter()
        .map(|&v| {
            old.iter()
                .find(|r| r.value == v)
                .cloned()
                .unwrap_or_else(|| LimitRow::new(v))
        })
        .collect()
}

/// The first problem of the limit rows: a field that does not evaluate, or a minimum above
/// its maximum.
pub(super) fn limits_problem(
    rows: &[LimitRow],
    params: &ParamTable,
    units: &amg_doc::UnitPrefs,
) -> Option<String> {
    for r in rows {
        for (i, f) in r.fields.iter().enumerate() {
            if r.on[i]
                && let Err(e) = f.value(params, units)
            {
                return Some(e);
            }
        }
        if let Some((lo, hi)) = r.range(params, units)
            && lo > hi
        {
            return Some(format!(
                "{}: the minimum is above the maximum",
                value_label(r.value)
            ));
        }
    }
    None
}

/// Draws the limit rows (Minimum / Maximum / Rest per value); true if one changed.
pub(super) fn limits_ui(
    ui: &mut egui::Ui,
    rows: &mut [LimitRow],
    params: &ParamTable,
    units: &amg_doc::UnitPrefs,
) -> bool {
    if rows.is_empty() {
        ui.weak("A rigid joint has no motion to limit");
        return false;
    }
    let mut changed = false;
    for row in rows {
        ui.strong(value_label(row.value));
        egui::Grid::new(("amg_joint_limits", row.value))
            .num_columns(2)
            .show(ui, |ui| {
                for (i, which) in [labels::MIN, labels::MAX, labels::REST].iter().enumerate() {
                    let name = format!("{which} {}", value_label(row.value));
                    changed |= ui.checkbox(&mut row.on[i], name.clone()).changed();
                    ui.add_enabled_ui(row.on[i], |ui| {
                        changed |= row.fields[i].ui(ui, &format!("{name} value"), params, units);
                    });
                    ui.end_row();
                }
            });
    }
    changed
}

/// Draws the type buttons (four per row); the clicked type, if any.
pub(super) fn type_buttons(ui: &mut egui::Ui, current: JointKind) -> Option<JointKind> {
    let mut chosen = None;
    egui::Grid::new("amg_joint_types")
        .num_columns(4)
        .show(ui, |ui| {
            for (n, k) in JointKind::ALL.into_iter().enumerate() {
                let r = ui.add(
                    crate::icons::button(ui, kind_icon(k), kind_label(k), true)
                        .selected(current == k),
                );
                if r.clicked() {
                    chosen = Some(k);
                }
                if n % 4 == 3 {
                    ui.end_row();
                }
            }
        });
    chosen
}

/// Draws the rotation / slide axis (not for rigid joints) and the pin-slot slide axis; the
/// new `(motion_axis, slide_axis)` if one changed.
pub(super) fn axes_ui(
    ui: &mut egui::Ui,
    kind: JointKind,
    motion_axis: JointAxis,
    slide_axis: JointAxis,
) -> Option<(JointAxis, JointAxis)> {
    let (mut motion, mut slide) = (motion_axis, slide_axis);
    if kind != JointKind::Rigid {
        ui.horizontal(|ui| {
            ui.label(labels::AXIS);
            for a in [JointAxis::Z, JointAxis::X, JointAxis::Y] {
                ui.selectable_value(&mut motion, a, axis_label(a));
            }
        });
        if motion != motion_axis && slide == motion {
            slide = [JointAxis::X, JointAxis::Y, JointAxis::Z]
                .into_iter()
                .find(|a| *a != motion)
                .unwrap_or(JointAxis::X);
        }
    }
    if kind == JointKind::PinSlot {
        ui.horizontal(|ui| {
            ui.label(labels::SLIDE_AXIS);
            for a in [JointAxis::X, JointAxis::Y, JointAxis::Z] {
                if a != motion {
                    ui.selectable_value(&mut slide, a, axis_label(a));
                }
            }
        });
    }
    (motion != motion_axis || slide != slide_axis).then_some((motion, slide))
}

/// A short description of a picked origin.
pub(super) fn origin_text(o: &JointOrigin) -> String {
    use amg_features::assembly::OriginAt as A;
    let what = match &o.at {
        A::Vertex(_) => "Vertex",
        A::EdgeStart(_) => "Edge start",
        A::EdgeMid(_) => "Edge middle",
        A::EdgeEnd(_) => "Edge end",
        A::CircleCenter(_) => "Circle centre",
        A::FaceCenter(_) => "Face centre",
        A::AxisPoint { .. } => "Axis point",
        A::PointOnFace { .. } => "Point on face",
        A::Construction(_) => "Construction",
        A::ComponentOrigin => "Component origin",
    };
    what.to_owned()
}

/// The first path from the root to `c` in `eval`'s placements (empty for the root).
pub(super) fn context_path(eval: &Evaluated, c: ComponentId) -> OccPath {
    eval.placements()
        .paths_of(c)
        .into_iter()
        .next()
        .unwrap_or_default()
}

/// The placements after placing `m.0` at `m.1` (`None` if the design refuses it).
pub(super) fn preview_placements(design: &Design, m: SnapMove) -> Option<Arc<Placements>> {
    let mut trial = design.clone();
    amg_doc::apply_command(
        &mut trial,
        Command::SetOccurrenceTransforms { moves: vec![m] },
    )
    .ok()?;
    Some(Arc::new(Placements::from_design(&trial)))
}

/// Releases the preview after a commit once the evaluation caught up (as the Move tool does).
pub(super) fn release_preview(cx: &mut ToolCx<'_>, committed: bool) {
    if committed {
        let revision = cx.app().doc_tab().document.history().revision();
        match cx.app().doc_layer::<AssemblyLayer>() {
            Some(l) => l.hold_overlay(revision),
            None => cx.app().set_placement_overlay(None),
        }
    } else {
        cx.app().set_placement_overlay(None);
    }
}

impl Tool for JointTool {
    fn id(&self) -> CmdId {
        JOINT_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.edit.is_some() {
            "Edit Joint".into()
        } else {
            "Joint".into()
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } if self.active.is_some() => {
                self.picker.click(cx, *pos);
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        let _span = tracing::debug_span!("amg_ui.assembly.joint").entered();
        if let Some(Some(s)) = self.picker.poll_click(cx)
            && let Some(i) = self.active
        {
            self.set_side(i, &s);
            self.picker.clear();
        }
        if self.active.is_some() {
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
        for s in self.sides.iter().flatten() {
            if let Some(f) = &s.frame {
                draw_snap(out, f);
            }
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let env = cx.env();
        let params = env.design.params().clone();
        let problem = self.problem(&env);
        let snap_error = match &self.last_snap {
            Some(Err(e)) if problem.is_none() && self.sides.iter().all(Option::is_some) => {
                Some(e.clone())
            }
            _ => None,
        };
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let title = if self.edit.is_some() {
            "Edit Joint"
        } else {
            "Joint"
        };
        let action = DialogFrame::new(title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                self.tabs_ui(ui);
                match self.tab {
                    JointTab::Position => {
                        self.side_ui(ui, 0, labels::COMPONENT_1);
                        self.side_ui(ui, 1, labels::COMPONENT_2);
                        ui.separator();
                        if self.align.ui(ui, &params, &self.units, true) {
                            self.dirty = true;
                        }
                    }
                    JointTab::Motion => self.motion_ui(ui),
                    JointTab::Limits => self.limits_ui(ui, &params),
                }
                ui.separator();
                let playing = self.animating();
                let label = if playing {
                    labels::STOP
                } else {
                    labels::ANIMATE
                };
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
                if let Some(p) = problem
                    .as_ref()
                    .filter(|_| self.sides.iter().all(Option::is_some))
                {
                    ui.colored_label(ui.visuals().error_fg_color, p);
                }
                if let Some(e) = &snap_error {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("No preview: {e}"));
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
        SNAP_FILTER
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(match self.active {
            Some(0) => "Joint: hover the moving component to see its snap points, click one".into(),
            Some(_) => "Joint: click the snap point on the component to join it to".into(),
            None => "Joint: set the type and alignment; Enter applies, Esc cancels".into(),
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
            release_preview(cx, batch.is_some());
        }
        batch
    }
}

/// The Joint tool factory (new joints and edits).
pub(super) fn start_joint(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(JointTool::new(init))
}

/// Enabled with a design that has occurrences.
pub(super) fn can_joint(env: &CmdEnv<'_>) -> Enablement {
    if env.design.occurrences().next().is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("Joints need components: create components first")
    }
}

// ---- the joint origin tool ----------------------------------------------------------------

/// The Joint Origin tool (see the module docs).
#[derive(Debug)]
pub struct JointOriginTool {
    edit: Option<(FeatureId, JointOriginFeature)>,
    context: ComponentId,
    ctx_path: OccPath,
    side: Option<Side>,
    picking: bool,
    align: AlignFields,
    picker: SnapPicker,
    units: amg_doc::UnitPrefs,
    /// The tool was asked to cancel by the position guard.
    guarded: bool,
}

impl JointOriginTool {
    fn new(init: &ToolInit<'_>) -> JointOriginTool {
        let env = &init.env;
        let mut t = JointOriginTool {
            edit: None,
            context: env.active_component,
            ctx_path: Vec::new(),
            side: None,
            picking: true,
            align: AlignFields::new(),
            picker: SnapPicker::default(),
            units: env.design.meta().default_units.clone(),
            guarded: false,
        };
        if let Some(id) = init.edit
            && let Some((_, node)) = env.design.timeline().node(id)
            && let Some(f) = node.feature.downcast_ref::<JointOriginFeature>()
        {
            t.context = node.context;
            let ctx_path = context_path(env.evaluated, t.context);
            let mut origin = f.origin.clone();
            origin.path = [ctx_path.as_slice(), f.origin.path.as_slice()].concat();
            let mut plain = origin.clone();
            plain.align = amg_features::assembly::Align::default();
            let frame = origin_frame_in(env.design, env.evaluated, &plain).ok();
            t.side = Some(Side { origin, frame });
            t.picking = false;
            t.align = AlignFields::of(&f.origin.align, f.origin.align.flip, env.design.params());
            t.edit = Some((id, f.clone()));
        }
        t.ctx_path = context_path(env.evaluated, t.context);
        t
    }

    /// The picked origin (path from the root).
    pub fn origin(&self) -> Option<&JointOrigin> {
        self.side.as_ref().map(|s| &s.origin)
    }

    /// Sets the origin as if clicked (scripts and tests).
    pub fn set_origin(&mut self, snap: &Snap) {
        self.side = Some(Side::of_snap(snap));
        self.picking = false;
    }

    /// Sets the alignment texts: angle, offsets x / y / z, flip.
    pub fn set_align(&mut self, angle: &str, offset: [&str; 3], flip: bool) {
        self.align.angle.text = angle.to_owned();
        for (f, s) in self.align.offset.iter_mut().zip(offset) {
            s.clone_into(&mut f.text);
        }
        self.align.flip = flip;
    }

    /// The hover keypoints and snap (tests).
    pub fn picker(&self) -> &SnapPicker {
        &self.picker
    }

    fn feature(&self, preview: bool) -> Result<JointOriginFeature, String> {
        let side = self.side.as_ref().ok_or("Select the origin")?;
        let path = side
            .origin
            .path
            .strip_prefix(self.ctx_path.as_slice())
            .ok_or("Pick geometry inside the active component")?;
        let mut origin = side.origin.clone();
        origin.path = path.to_vec();
        origin.align.flip = self.align.flip;
        self.align.apply(&mut origin.align, preview);
        Ok(JointOriginFeature { origin })
    }

    fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        let f = match self.feature(true) {
            Ok(f) => f,
            Err(e) => return Some(e),
        };
        if let Some(e) = self.align.error(env.design.params(), &self.units) {
            return Some(e);
        }
        amg_doc::Feature::validate(&f).err().map(|e| e.to_string())
    }

    /// The aligned origin frame in world space (the preview), if it resolves.
    pub fn preview_frame(&self, env: &CmdEnv<'_>) -> Option<Transform> {
        let side = self.side.as_ref()?;
        let mut o = side.origin.clone();
        o.align.flip = self.align.flip;
        self.align.apply(&mut o.align, true);
        origin_frame_in(env.design, env.evaluated, &o).ok()
    }

    /// The commit for the dialog's state.
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        if self.problem(env).is_some() {
            return None;
        }
        let feature = self.feature(false).ok()?;
        match &self.edit {
            None => Some(CommitBatch {
                label: "Joint Origin".into(),
                commands: vec![Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context: self.context,
                    name: None,
                }],
            }),
            Some((id, old)) => {
                let mut commands = Vec::new();
                if feature != *old {
                    commands.push(Command::EditFeature {
                        id: *id,
                        feature: FeatureBox::new(feature),
                    });
                }
                for (p, expr) in self
                    .align
                    .fields()
                    .filter_map(|f| f.changed(env.design.params()))
                {
                    commands.push(Command::SetParamExpr { id: p, expr });
                }
                (!commands.is_empty()).then(|| CommitBatch {
                    label: "Edit Joint Origin".into(),
                    commands,
                })
            }
        }
    }
}

impl Tool for JointOriginTool {
    fn id(&self) -> CmdId {
        JOINT_ORIGIN_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Joint Origin".into()
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        if self.edit.is_none() {
            self.guarded = super::guard_tool_start(cx, JOINT_ORIGIN_CMD);
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } if self.picking => {
                self.picker.click(cx, *pos);
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(Some(s)) = self.picker.poll_click(cx)
            && self.picking
        {
            self.set_origin(&s);
            self.picker.clear();
        }
        if self.picking {
            if self.picker.update_hover(cx) {
                cx.app().request_repaint();
            }
        } else {
            self.picker.clear();
        }
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        self.picker.draw(out);
        if let Some(f) = self.preview_frame(&cx.env()) {
            draw_snap(out, &f);
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        if self.guarded {
            return false;
        }
        let env = cx.env();
        let params = env.design.params().clone();
        let problem = self.problem(&env);
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let title = if self.edit.is_some() {
            "Edit Joint Origin"
        } else {
            "Joint Origin"
        };
        let action = DialogFrame::new(title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(labels::ORIGIN);
                    let text = self
                        .side
                        .as_ref()
                        .map_or_else(|| "Select".to_owned(), |s| origin_text(&s.origin));
                    let r = ui.selectable_label(self.picking, text);
                    let picking = self.picking;
                    r.widget_info(|| {
                        egui::WidgetInfo::selected(
                            egui::WidgetType::Button,
                            true,
                            picking,
                            labels::ORIGIN,
                        )
                    });
                    if r.clicked() {
                        self.picking = true;
                    }
                });
                ui.separator();
                self.align.ui(ui, &params, &self.units, true);
                if let Some(p) = problem.as_ref().filter(|_| self.side.is_some()) {
                    ui.colored_label(ui.visuals().error_fg_color, p);
                }
            });
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        SNAP_FILTER
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(if self.picking {
            "Joint Origin: hover geometry to see its snap points, click one".into()
        } else {
            "Joint Origin: align the origin; Enter applies, Esc cancels".into()
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        (reason == FinishReason::Commit && !self.guarded)
            .then(|| self.commit_batch(&cx.env()))
            .flatten()
    }
}

/// The Joint Origin tool factory (new origins and edits).
pub(super) fn start_joint_origin(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(JointOriginTool::new(init))
}
