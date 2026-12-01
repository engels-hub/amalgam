//! ASM-05: the `assembly.as_built_joint` and `assembly.rigid_group` features and their
//! builders.
//!
//! **As-built joint** (Fusion's As-built Joint): two components that are already where they
//! should be get a joint without moving. The joint origin is picked on the geometry of one of
//! them (`origin`, the joint's "to" side, A); the other component (`other`, the "from" side,
//! B) gets the *same* frame expressed in its own component space, captured when the joint is
//! made (`captured`). So the joint holds with every value 0 at creation and the assembly stage
//! moves nothing; afterwards the joint allows exactly the motion of its type about / along the
//! picked origin. The two frames are not mated face to face (unlike `assembly.joint`): they
//! coincide.
//!
//! **Rigid group** (Fusion's Rigid Group): the members keep the relative transforms they had
//! when the group was made (`relative[i]` = member `i` seen from member 0, captured). The
//! solver substitutes the group by one rigid cluster (note §6.2 step 2).
//!
//! Both read no positions while they compute (the captured values are data), so moving an
//! occurrence never re-runs them. The builders [`as_built_joint`] and [`rigid_group`] capture
//! from the solved placements of an evaluated state (what is displayed).

use amg_core::{Dimension, Transform};
use amg_doc::joints::{
    AsmError, AsmItem, JointAxis, JointEval, JointKind, RigidGroupEval, ValueSel,
};
use amg_doc::{
    ComponentId, Dependency, Design, Evaluated, Expr, Feature, FeatureError, FeatureOutput,
    OccPath, RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::bodies::AsmPrepError;
use super::joint::{
    LimitSpec, eval_limits, invalid, limit_exprs_mut, origin_inputs, validate_motion,
};
use super::origin::{Frame, JointOrigin, origin_frame, origin_frame_in};

/// Registered kind of [`AsBuiltJointFeature`].
pub const AS_BUILT_JOINT_KIND: &str = "assembly.as_built_joint";
/// Registered kind of [`RigidGroupFeature`].
pub const RIGID_GROUP_KIND: &str = "assembly.rigid_group";

/// Largest deviation of a stored transform from a rigid one (orthonormal, det +1).
const RIGID_TOL: f64 = 1e-9;

fn is_rigid(t: &Transform) -> bool {
    let m = t.matrix3;
    let mtm = m.transpose() * m;
    let id = amg_core::Mat3::IDENTITY;
    t.to_cols_array().iter().all(|v| v.is_finite())
        && mtm
            .to_cols_array()
            .iter()
            .zip(id.to_cols_array())
            .all(|(a, b)| (a - b).abs() <= RIGID_TOL)
        && (m.determinant() - 1.0).abs() <= RIGID_TOL
}

/// "assembly.as_built_joint" v1 (S06 ASM-05): a joint between two components in their current
/// positions (see the module docs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AsBuiltJointFeature {
    /// Joint type.
    pub kind: JointKind,
    /// Rotation / slide axis of the origin (z by default).
    pub motion_axis: JointAxis,
    /// Pin-slot only: the slide axis, ≠ `motion_axis`.
    pub slide_axis: Option<JointAxis>,
    /// The joint origin, on the geometry of one component (A, "to"); path from the context.
    pub origin: JointOrigin,
    /// The other component (B, "from"); path from the context.
    pub other: OccPath,
    /// The origin's frame in the component space of the leaf of `other`, captured.
    pub captured: Frame,
    /// Limits per joint value.
    pub limits: Vec<(ValueSel, LimitSpec)>,
}

impl Feature for AsBuiltJointFeature {
    fn inputs(&self) -> Vec<Dependency> {
        origin_inputs(&[&self.origin])
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut out = self.origin.exprs();
        out.extend(
            self.limits
                .iter()
                .flat_map(|(_, l)| [&l.min, &l.max, &l.rest].into_iter().flatten()),
        );
        out
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let mut out = self.origin.exprs_mut();
        out.extend(limit_exprs_mut(&mut self.limits));
        out
    }

    fn validate(&self) -> Result<(), FeatureError> {
        self.origin.validate()?;
        validate_motion(self.kind, self.motion_axis, self.slide_axis, &self.limits)?;
        if !is_rigid(&self.captured) {
            return Err(invalid(
                "captured",
                "the captured frame is not a rigid transform",
            ));
        }
        match (self.origin.path.first(), self.other.first()) {
            (None, None) => Err(invalid(
                "other",
                "both sides are the context component; one must be an occurrence",
            )),
            (Some(a), Some(b)) if a == b => Err(invalid(
                "other",
                "both sides are the same occurrence, which can't move against itself",
            )),
            _ => Ok(()),
        }
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let a = origin_frame(ctx, &self.origin)?;
        let (limits, warnings) = eval_limits(ctx, &self.limits)?;
        Ok(FeatureOutput {
            assembly: Some(AsmItem::Joint(JointEval {
                kind: self.kind,
                motion_axis: self.motion_axis,
                slide_axis: self.slide_axis,
                a_path: self.origin.path.clone(),
                a,
                b_path: self.other.clone(),
                b: self.captured,
                limits,
            })),
            warnings,
            ..FeatureOutput::default()
        })
    }
}

register_feature!(AsBuiltJointFeature, "assembly.as_built_joint", version = 1);

/// "assembly.rigid_group" v1 (S06 ASM-05): occurrences that move as one (see the module docs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RigidGroupFeature {
    /// Member paths from the context (at least two, distinct, none empty).
    pub members: Vec<OccPath>,
    /// Transform of each member's leaf relative to `members[0]`'s leaf, captured
    /// (`relative[0]` is the identity).
    pub relative: Vec<Transform>,
}

impl Feature for RigidGroupFeature {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.members.len() < 2 {
            return Err(invalid(
                "members",
                "a rigid group needs two or more components",
            ));
        }
        if self.relative.len() != self.members.len() {
            return Err(invalid(
                "relative",
                format!(
                    "{} members but {} captured transforms",
                    self.members.len(),
                    self.relative.len()
                ),
            ));
        }
        for (i, m) in self.members.iter().enumerate() {
            if m.is_empty() {
                return Err(invalid(
                    "members",
                    "the context component itself can't be a member",
                ));
            }
            if self.members[..i].contains(m) {
                return Err(invalid("members", "a component is listed twice"));
            }
        }
        if !self.relative.iter().all(is_rigid) {
            return Err(invalid(
                "relative",
                "a captured transform is not a rigid transform",
            ));
        }
        Ok(())
    }

    fn compute(&self, _ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            assembly: Some(AsmItem::RigidGroup(RigidGroupEval {
                members: self.members.clone(),
                relative: self.relative.clone(),
            })),
            ..FeatureOutput::default()
        })
    }
}

register_feature!(RigidGroupFeature, "assembly.rigid_group", version = 1);

/// The path of `context` that `path` (from the root) starts with, and the rest of `path`.
fn split_context<'p>(
    eval: &Evaluated,
    context: ComponentId,
    path: &'p [amg_doc::OccurrenceId],
) -> Result<&'p [amg_doc::OccurrenceId], AsmPrepError> {
    eval.placements()
        .paths_of(context)
        .iter()
        .find_map(|c| path.strip_prefix(c.as_slice()))
        .ok_or(AsmPrepError::Asm(AsmError::BadPath))
}

/// Builds an as-built joint in `context` from the displayed (solved) placements of `eval`:
/// `origin` (path from the root) is on the geometry of one component, `other` (path from the
/// root) is the other component. The returned feature has no limits.
///
/// # Errors
/// [`AsmPrepError::NoComponent`] for an unknown context, [`AsmPrepError::Asm`] (`BadPath`) when
/// a path does not start in the context or is not placed, the origin's errors
/// ([`origin_frame_in`]), and the feature's validation as [`AsmPrepError::Invalid`].
pub fn as_built_joint(
    design: &Design,
    eval: &Evaluated,
    context: ComponentId,
    kind: JointKind,
    origin: &JointOrigin,
    other: &[amg_doc::OccurrenceId],
) -> Result<AsBuiltJointFeature, AsmPrepError> {
    if design.component(context).is_none() {
        return Err(AsmPrepError::NoComponent(context));
    }
    let world_origin = origin_frame_in(design, eval, origin)?;
    let world_other = eval
        .world_transform(other)
        .ok_or(AsmPrepError::Asm(AsmError::BadPath))?;
    let mut rel_origin = origin.clone();
    rel_origin.path = split_context(eval, context, &origin.path)?.to_vec();
    let f = AsBuiltJointFeature {
        kind,
        motion_axis: JointAxis::Z,
        slide_axis: (kind == JointKind::PinSlot).then_some(JointAxis::X),
        origin: rel_origin,
        other: split_context(eval, context, other)?.to_vec(),
        captured: world_other.inverse() * world_origin,
        limits: Vec::new(),
    };
    f.validate()
        .map_err(|e| AsmPrepError::Invalid(e.to_string()))?;
    Ok(f)
}

/// Builds a rigid group in `context` of `members` (paths from the root), capturing their
/// displayed (solved) relative placements from `eval`.
///
/// # Errors
/// [`AsmPrepError::NoComponent`] for an unknown context, [`AsmPrepError::Asm`] (`BadPath`) when
/// a path does not start in the context or is not placed, and the feature's validation as
/// [`AsmPrepError::Origin`] (fewer than two members, duplicates).
pub fn rigid_group(
    design: &Design,
    eval: &Evaluated,
    context: ComponentId,
    members: &[OccPath],
) -> Result<RigidGroupFeature, AsmPrepError> {
    if design.component(context).is_none() {
        return Err(AsmPrepError::NoComponent(context));
    }
    let worlds: Vec<Transform> = members
        .iter()
        .map(|m| {
            eval.world_transform(m)
                .ok_or(AsmPrepError::Asm(AsmError::BadPath))
        })
        .collect::<Result<_, _>>()?;
    let rel_members: Vec<OccPath> = members
        .iter()
        .map(|m| split_context(eval, context, m).map(<[_]>::to_vec))
        .collect::<Result<_, _>>()?;
    let first_inv = worlds
        .first()
        .map_or(Transform::IDENTITY, Transform::inverse);
    let f = RigidGroupFeature {
        members: rel_members,
        relative: worlds
            .iter()
            .enumerate()
            .map(|(i, w)| {
                if i == 0 {
                    Transform::IDENTITY
                } else {
                    first_inv * *w
                }
            })
            .collect(),
    };
    f.validate()
        .map_err(|e| AsmPrepError::Invalid(e.to_string()))?;
    Ok(f)
}
