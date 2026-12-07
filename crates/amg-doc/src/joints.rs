//! Joints (S06, lane E): joint data, joint values and the closed-form snap.
//!
//! - ASM-13: the authored joint values that pending moves and capture nodes carry
//!   ([`JointState`], [`ValueSel`]) and the two UI helpers [`capture_command`] and
//!   [`out_of_date`].
//! - ASM-03: what joint features evaluate to ([`AsmItem`], [`JointEval`] with [`JointKind`],
//!   [`JointAxis`] and [`Limits`]), the joint values of a relative pose ([`joint_values`]),
//!   the residual rows of note §5.2 ([`residuals`]), the relative pose of given values
//!   ([`joint_transform`]) and the closed-form placement of a tree joint
//!   ([`snap_placement`], note §5.3).
//! - ASM-04: the solver ([`solve_assembly`], note §6: contexts bottom-up, rigid clusters,
//!   connected components, damped minimum-norm LM over SE(3) increments on
//!   `amg_sketch::solve::EquationSystem`, limits by active set, DOF, [`AsmDiagnostic`]s), the
//!   assembly stage of recompute ([`assembly_stage`], note §7) and the joint-aware drag
//!   ([`AsmDrag`], note §6.4).
//!
//! **Conventions** (note §5.2). A joint relates frame `A` (the "to" side) and frame `B` (the
//! "from" side, which moves in the joint dialog). Both are turned so that the joint's motion
//! axis is z (`A' = A·Q`, `B' = B·Q`, [`JointAxis::turn`]); the relative pose is
//! `T = A'⁻¹ · B'`, written in `A'`'s axes, and a joint with all values zero has `T = I`.
//! Rotations are in radians, slides in mm.

use amg_core::{Mat3, Transform, Vec3};
use serde::{Deserialize, Serialize};

mod drag;
mod linalg;
mod rows;
mod solve;
mod stage;

pub use drag::{
    AsmDrag, ContactCheck, DragFrame, DragTarget, Drive, MAX_TURN, Stop, items_in_order,
    move_command,
};
pub use solve::{AsmDiagnostic, AsmIssue, AsmSolution, AsmStats, SolveOptions, solve_assembly};
pub(crate) use stage::run_stage;
pub use stage::{StageOutput, assembly_stage};

#[cfg(test)]
mod tests;

use crate::assembly::{OccPath, Placements};
use crate::command::Command;
use crate::eval::Evaluated;
use crate::id::{FeatureId, OccurrenceId};
use crate::model::{Design, DesignMode};

/// Which value of a joint a number belongs to (S06 note §5).
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ValueSel {
    /// Rotation about the motion axis, rad.
    Rotation,
    /// Slide along the motion axis, mm.
    Slide,
    /// Slide along X of a planar joint, mm.
    SlideX,
    /// Slide along Y of a planar joint, mm.
    SlideY,
    /// Pitch of a ball joint, rad.
    Pitch,
    /// Yaw of a ball joint, rad.
    Yaw,
    /// Roll of a ball joint, rad.
    Roll,
}

impl ValueSel {
    /// True for rotations (rad), false for slides (mm).
    pub fn is_angle(self) -> bool {
        matches!(
            self,
            ValueSel::Rotation | ValueSel::Pitch | ValueSel::Yaw | ValueSel::Roll
        )
    }
}

/// A rigid frame (orthonormal, right-handed): columns x, y, z; translation = origin. mm.
pub type Frame = Transform;

/// The seven joint types (Fusion; note §5.2).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum JointKind {
    /// No relative motion (0 DOF).
    Rigid,
    /// Rotation about the motion axis (1 DOF).
    Revolute,
    /// Translation along the motion axis (1 DOF).
    Slider,
    /// Rotation about and translation along the motion axis (2 DOF).
    Cylindrical,
    /// Rotation about the motion axis and translation along the slide axis (2 DOF).
    PinSlot,
    /// Translation in the plane ⊥ the motion axis and rotation about it (3 DOF).
    Planar,
    /// Three rotations about the common origin (3 DOF).
    Ball,
}

impl JointKind {
    /// Every kind, in declaration order.
    pub const ALL: [JointKind; 7] = [
        JointKind::Rigid,
        JointKind::Revolute,
        JointKind::Slider,
        JointKind::Cylindrical,
        JointKind::PinSlot,
        JointKind::Planar,
        JointKind::Ball,
    ];

    /// Degrees of freedom the joint leaves (the number of [`values`](Self::values)).
    pub fn dof(self) -> u32 {
        match self {
            JointKind::Rigid => 0,
            JointKind::Revolute | JointKind::Slider => 1,
            JointKind::Cylindrical | JointKind::PinSlot => 2,
            JointKind::Planar | JointKind::Ball => 3,
        }
    }

    /// The joint values, in the order [`joint_values`] returns them.
    pub fn values(self) -> &'static [ValueSel] {
        match self {
            JointKind::Rigid => &[],
            JointKind::Revolute => &[ValueSel::Rotation],
            JointKind::Slider => &[ValueSel::Slide],
            JointKind::Cylindrical | JointKind::PinSlot => &[ValueSel::Rotation, ValueSel::Slide],
            JointKind::Planar => &[ValueSel::Rotation, ValueSel::SlideX, ValueSel::SlideY],
            JointKind::Ball => &[ValueSel::Pitch, ValueSel::Yaw, ValueSel::Roll],
        }
    }
}

/// An axis of a joint frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum JointAxis {
    /// The frame's x axis.
    X,
    /// The frame's y axis.
    Y,
    /// The frame's z axis.
    Z,
}

impl JointAxis {
    /// The unit vector of this axis in its own frame.
    pub fn unit(self) -> Vec3 {
        match self {
            JointAxis::X => Vec3::X,
            JointAxis::Y => Vec3::Y,
            JointAxis::Z => Vec3::Z,
        }
    }

    /// The rotation `Q` that turns this axis onto z, keeping the frame right-handed by a
    /// cyclic permutation (`F·Q` has z = this axis of `F`): x → (y, z, x), y → (z, x, y).
    pub fn turn(self) -> Transform {
        let m = match self {
            JointAxis::X => Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X),
            JointAxis::Y => Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y),
            JointAxis::Z => Mat3::IDENTITY,
        };
        Transform::from_mat3(m)
    }
}

/// Limits of one joint value (rad or mm). `rest` is applied when a drag of the joint ends.
#[derive(Copy, Clone, Debug, PartialEq, Default)]
pub struct Limits {
    /// Lower bound.
    pub min: Option<f64>,
    /// Upper bound.
    pub max: Option<f64>,
    /// Rest value.
    pub rest: Option<f64>,
}

/// An evaluated joint (output of `assembly.joint`): frames in the component space of the leaf
/// of each path.
#[derive(Clone, Debug, PartialEq)]
pub struct JointEval {
    /// Joint type.
    pub kind: JointKind,
    /// Rotation / slide axis of A (z by default).
    pub motion_axis: JointAxis,
    /// Pin-slot only: the slide axis of A, ≠ `motion_axis`.
    pub slide_axis: Option<JointAxis>,
    /// Path of the "to" side, from the joint's context component.
    pub a_path: OccPath,
    /// Frame of the "to" side, in the component space of the leaf of `a_path`.
    pub a: Frame,
    /// Path of the "from" side, from the joint's context component.
    pub b_path: OccPath,
    /// Frame of the "from" side, in the component space of the leaf of `b_path`. Fusion mates
    /// the two origins face to face: the joint feature stores the picked origin turned 180°
    /// about its x axis, so the joint holds when `A'` and `B'` coincide.
    pub b: Frame,
    /// Limits per value.
    pub limits: Vec<(ValueSel, Limits)>,
}

impl JointEval {
    /// The slide direction in `A'`'s axes (after the motion-axis turn): z for slider and
    /// cylindrical joints, the turned slide axis for pin-slot joints (x if it is missing or
    /// equals the motion axis).
    pub fn slide_dir(&self) -> Vec3 {
        match (self.kind, self.slide_axis) {
            (JointKind::PinSlot, Some(s)) if s != self.motion_axis => {
                self.motion_axis.turn().matrix3.transpose() * s.unit()
            }
            (JointKind::PinSlot, _) => Vec3::X,
            _ => Vec3::Z,
        }
    }

    /// The relative pose `T = (A·Q)⁻¹ · (B·Q)` of frames given in one common space.
    pub fn relative(&self, a_world: &Frame, b_world: &Frame) -> Transform {
        let q = self.motion_axis.turn();
        (*a_world * q).inverse() * (*b_world * q)
    }

    /// The limits of `value`, if any are set.
    pub fn limits_of(&self, value: ValueSel) -> Option<&Limits> {
        self.limits
            .iter()
            .find(|(v, _)| *v == value)
            .map(|(_, l)| l)
    }
}

/// A rigid group (ASM-05): members keep their captured relative transforms.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidGroupEval {
    /// Member paths from the group's context.
    pub members: Vec<OccPath>,
    /// Transform of each member relative to `members[0]`, captured.
    pub relative: Vec<Transform>,
}

/// A motion link (ASM-06): `v_b = k·v_a + c`.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionLinkEval {
    /// The driving value.
    pub a: (FeatureId, ValueSel),
    /// The driven value.
    pub b: (FeatureId, ValueSel),
    /// Ratio.
    pub k: f64,
    /// Offset.
    pub c: f64,
}

/// What an assembly feature contributes to the assembly stage (`FeatureOutput::assembly`).
#[derive(Clone, Debug, PartialEq)]
#[allow(
    clippy::large_enum_variant,
    reason = "a few per design, stored once per feature; the spec's unboxed shape"
)]
pub enum AsmItem {
    /// A joint (ASM-03).
    Joint(JointEval),
    /// A rigid group (ASM-05).
    RigidGroup(RigidGroupEval),
    /// A motion link (ASM-06).
    MotionLink(MotionLinkEval),
}

/// Why an assembly operation failed.
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum AsmError {
    /// An occurrence path does not walk the component tree, or the joint has nothing to move.
    #[error("occurrence path is not valid in this component")]
    BadPath,
    /// The occurrence is grounded.
    #[error("occurrence {0} is grounded")]
    Grounded(OccurrenceId),
    /// Nothing to drag.
    #[error("nothing to drag: the occurrence has no free motion")]
    NoFreedom,
    /// The solve did not converge.
    #[error("joint solve did not converge (residual {0} mm)")]
    NotConverged(f64),
    /// Cancelled.
    #[error("cancelled")]
    Cancelled,
    /// A motion study cannot be played as it is defined (ASM-06): what is wrong, in words.
    #[error("{0}")]
    Study(String),
}

impl From<amg_core::Cancelled> for AsmError {
    fn from(_: amg_core::Cancelled) -> AsmError {
        AsmError::Cancelled
    }
}

impl amg_core::Diagnostic for AsmError {
    fn severity(&self) -> amg_core::Severity {
        match self {
            AsmError::Cancelled => amg_core::Severity::Info,
            _ => amg_core::Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, AsmError::Cancelled)
    }
}

/// The value `sel` of `values`, 0 if missing.
fn value_of(values: &JointState, sel: ValueSel) -> f64 {
    values
        .values
        .iter()
        .find(|(v, _)| *v == sel)
        .map_or(0.0, |(_, x)| *x)
}

/// `R = Rz(yaw) · Ry(pitch) · Rx(roll)` (ZYX), the ball joint's rotation.
fn zyx(yaw: f64, pitch: f64, roll: f64) -> Mat3 {
    Mat3::from_rotation_z(yaw) * Mat3::from_rotation_y(pitch) * Mat3::from_rotation_x(roll)
}

/// The relative pose `J` (in `A'`'s axes) of the joint at `values`, the inverse of
/// [`joint_values`]: `B' = A' · J`. Missing values are 0; values the kind doesn't have are
/// ignored.
pub fn joint_transform(j: &JointEval, values: &JointState) -> Transform {
    let v = |s| value_of(values, s);
    let rz = Transform::from_rotation_z;
    let shift = Transform::from_translation;
    match j.kind {
        JointKind::Rigid => Transform::IDENTITY,
        JointKind::Revolute => rz(v(ValueSel::Rotation)),
        JointKind::Slider => shift(Vec3::Z * v(ValueSel::Slide)),
        JointKind::Cylindrical => shift(Vec3::Z * v(ValueSel::Slide)) * rz(v(ValueSel::Rotation)),
        JointKind::PinSlot => shift(j.slide_dir() * v(ValueSel::Slide)) * rz(v(ValueSel::Rotation)),
        JointKind::Planar => {
            shift(Vec3::new(v(ValueSel::SlideX), v(ValueSel::SlideY), 0.0))
                * rz(v(ValueSel::Rotation))
        }
        JointKind::Ball => {
            Transform::from_mat3(zyx(v(ValueSel::Yaw), v(ValueSel::Pitch), v(ValueSel::Roll)))
        }
    }
}

/// `v` moved by a whole number of turns to the value nearest `seed`.
fn unwrap_to(v: f64, seed: f64) -> f64 {
    let turns = ((seed - v) / std::f64::consts::TAU).round();
    v + turns * std::f64::consts::TAU
}

/// Values of `j.kind` for frames given in one common space (note §5.2), in
/// [`JointKind::values`] order. Rotation, yaw and roll are unwrapped to the turn nearest the
/// value in `seed` (if it has one); without a seed they are in (−π, π]. Pitch is in
/// [−π/2, π/2].
///
/// θ = `atan2(y_A·x_B, x_A·x_B)`; slides are components of `o_B − o_A` in `A'`'s axes
/// (z, the slide direction, or x and y); ball values are the ZYX angles of `T`'s rotation
/// (`R = Rz(yaw)·Ry(pitch)·Rx(roll)`).
pub fn joint_values(
    j: &JointEval,
    a_world: &Frame,
    b_world: &Frame,
    seed: Option<&JointState>,
) -> JointState {
    let t = j.relative(a_world, b_world);
    let r = t.matrix3;
    let d = t.translation;
    let theta = r.x_axis.y.atan2(r.x_axis.x);
    let values = j
        .kind
        .values()
        .iter()
        .map(|&sel| {
            let raw = match sel {
                ValueSel::Rotation | ValueSel::Yaw => theta,
                ValueSel::Slide => d.dot(j.slide_dir()),
                ValueSel::SlideX => d.x,
                ValueSel::SlideY => d.y,
                ValueSel::Pitch => (-r.x_axis.z).atan2(r.x_axis.x.hypot(r.x_axis.y)),
                ValueSel::Roll => r.y_axis.z.atan2(r.z_axis.z),
            };
            let prev = seed.and_then(|s| s.values.iter().find(|(v, _)| *v == sel));
            let value = match (sel, prev) {
                (ValueSel::Rotation | ValueSel::Yaw | ValueSel::Roll, Some((_, p))) => {
                    unwrap_to(raw, *p)
                }
                _ => raw,
            };
            (sel, value)
        })
        .collect();
    JointState { values }
}

/// The residual rows of note §5.2 for frames given in one common space: `6 − dof` numbers,
/// all in mm (angular rows are multiplied by `length_scale`, the model length scale). Zero
/// when the joint holds (also for antiparallel z axes; the solver checks `z_A·z_B > 0`).
///
/// Rows: "coincident origin" `o_B − o_A` (3); "on line" the components of `o_B − o_A` ⊥ the
/// line (2: along `x_A`, `y_A` for the z line; along `z_A`, `z_A × s` for the slide line s);
/// "on plane" `z_A·(o_B − o_A)` (1); "z ∥" `z_A·x_B`, `z_A·y_B` (2); "x locked" `x_A·y_B` (1).
pub fn residuals(j: &JointEval, a_world: &Frame, b_world: &Frame, length_scale: f64) -> Vec<f64> {
    let q = j.motion_axis.turn();
    let a = *a_world * q;
    let b = *b_world * q;
    let (xa, ya, za) = (a.matrix3.x_axis, a.matrix3.y_axis, a.matrix3.z_axis);
    let (xb, yb) = (b.matrix3.x_axis, b.matrix3.y_axis);
    let d = b.translation - a.translation;
    let coincident = [d.x, d.y, d.z];
    let on_z_line = [xa.dot(d), ya.dot(d)];
    let z_par = [length_scale * za.dot(xb), length_scale * za.dot(yb)];
    let x_lock = [length_scale * xa.dot(yb)];
    let mut rows = Vec::with_capacity(6);
    match j.kind {
        JointKind::Rigid => {
            rows.extend(coincident);
            rows.extend(z_par);
            rows.extend(x_lock);
        }
        JointKind::Revolute => {
            rows.extend(coincident);
            rows.extend(z_par);
        }
        JointKind::Slider => {
            rows.extend(on_z_line);
            rows.extend(z_par);
            rows.extend(x_lock);
        }
        JointKind::Cylindrical => {
            rows.extend(on_z_line);
            rows.extend(z_par);
        }
        JointKind::PinSlot => {
            let s = a.matrix3 * j.slide_dir();
            rows.extend([za.dot(d), za.cross(s).dot(d)]);
            rows.extend(z_par);
        }
        JointKind::Planar => {
            rows.push(za.dot(d));
            rows.extend(z_par);
        }
        JointKind::Ball => rows.extend(coincident),
    }
    rows
}

/// Closed-form placement of the "from" occurrence of a tree joint (the joint dialog's snap,
/// note §5.3): the new local transform of `j.b_path[0]` (relative to the joint's context
/// component, its parent) such that the joint holds at `values`, with every other placement
/// as in `p`: `L = A_ctx · Q · J(values) · Q⁻¹ · B⁻¹ · R⁻¹`, where `A_ctx` is A seen from the
/// context and `R` the placement of `b_path[1..]` below `b_path[0]`.
///
/// The spec's draft signature also took the context's world transform; everything here is
/// relative to the context, so it is not needed.
///
/// # Errors
/// [`AsmError::BadPath`] if `b_path` is empty (the "from" side is the context itself), both
/// paths start with the same occurrence (one side can't move alone), the paths don't start
/// in the same component, or a path does not walk the tree in `p`.
pub fn snap_placement(
    j: &JointEval,
    p: &Placements,
    values: &JointState,
) -> Result<Transform, AsmError> {
    let (&b0, b_rest) = j.b_path.split_first().ok_or(AsmError::BadPath)?;
    if j.a_path.first() == Some(&b0) {
        return Err(AsmError::BadPath);
    }
    let ctx = p.parent_of(b0).ok_or(AsmError::BadPath)?;
    let a_ctx = p.relative(ctx, &j.a_path).ok_or(AsmError::BadPath)? * j.a;
    let b0_component = p.component_of(b0).ok_or(AsmError::BadPath)?;
    let rest = p.relative(b0_component, b_rest).ok_or(AsmError::BadPath)?;
    let q = j.motion_axis.turn();
    Ok(a_ctx * q * joint_transform(j, values) * q.inverse() * j.b.inverse() * rest.inverse())
}

/// Unwrapped joint values: the last known angles (beyond ±π) and slides of one joint. Rad for
/// rotations, mm for slides. Layered like positions (pending, capture nodes, base).
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointState {
    /// `(value, number)` pairs.
    pub values: Vec<(ValueSel, f64)>,
}

impl JointState {
    /// True if every number is finite.
    pub fn is_finite(&self) -> bool {
        self.values.iter().all(|(_, v)| v.is_finite())
    }
}

/// The Capture Position command for the current state: the solved placements (local
/// transforms) of every occurrence with a pending move and of every out-of-date one, and the
/// pending joint states. `None` in direct mode or when there is nothing to capture.
///
/// The command carries the values, so the crash journal replays it without a solve.
pub fn capture_command(design: &Design, eval: &Evaluated, name: Option<String>) -> Option<Command> {
    if design.meta().mode == DesignMode::Direct {
        return None;
    }
    let mut occs: Vec<OccurrenceId> = design.pending_positions().moves().map(|(o, _)| o).collect();
    occs.extend(out_of_date(design, eval));
    occs.sort_unstable();
    occs.dedup();
    let placements = eval.placements();
    let moves: Vec<_> = occs
        .into_iter()
        .filter_map(|o| placements.local(o).map(|t| (o, t)))
        .collect();
    // Pending joint states, overridden by the solved (unwrapped) states of the joints that
    // touch a captured occurrence (ASM-04), so the capture holds what is displayed.
    let mut states: std::collections::BTreeMap<FeatureId, JointState> = design
        .pending_positions()
        .joint_states()
        .map(|(f, s)| (f, s.clone()))
        .collect();
    let captured: std::collections::BTreeSet<OccurrenceId> =
        moves.iter().map(|(o, _)| *o).collect();
    for (f, _, item) in eval.asm_items() {
        if let AsmItem::Joint(j) = item
            && [&j.a_path, &j.b_path]
                .iter()
                .any(|p| p.first().is_some_and(|o| captured.contains(o)))
            && let Some(s) = eval.joint_state(f)
            && !s.values.is_empty()
        {
            states.insert(f, s.clone());
        }
    }
    let joint_states: Vec<_> = states.into_iter().collect();
    if moves.is_empty() && joint_states.is_empty() {
        return None;
    }
    Some(Command::CapturePositions {
        moves,
        joint_states,
        name,
    })
}

/// Occurrences whose solved placement differs from [`Design::seed_transform`] by more than the
/// model tolerance (translation by the linear tolerance, the linear part by the angular
/// one): the "positions out of date" badge. Ascending ids.
pub fn out_of_date(design: &Design, eval: &Evaluated) -> Vec<OccurrenceId> {
    let tol = &design.meta().tolerance;
    let placements = eval.placements();
    let table = design.capture_table(design.timeline().marker());
    design
        .occurrences()
        .filter_map(|(o, _)| {
            let seed = design.seed_with(&table, o)?;
            let solved = placements.local(o)?;
            let dt = (seed.translation - solved.translation).abs().max_element();
            let dm = (seed.matrix3.to_cols_array())
                .iter()
                .zip(solved.matrix3.to_cols_array())
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            (dt > tol.linear || dm > tol.angular).then_some(o)
        })
        .collect()
}
