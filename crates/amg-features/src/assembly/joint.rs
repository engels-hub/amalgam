//! ASM-03: the `assembly.joint` and `assembly.joint_origin` features.

use std::collections::BTreeSet;

use amg_core::{Dimension, Transform};
use amg_doc::joints::{AsmItem, JointAxis, JointEval, JointKind, Limits, ValueSel};
use amg_doc::{
    ConstructionGeom, Dependency, Diagnostic, Expr, Feature, FeatureError, FeatureOutput,
    RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::origin::{JointOrigin, origin_frame};

/// Registered kind of [`JointFeature`].
pub const JOINT_KIND: &str = "assembly.joint";
/// Registered kind of [`JointOriginFeature`].
pub const JOINT_ORIGIN_KIND: &str = "assembly.joint_origin";

/// Limits of one joint value as expressions (rad for rotations, mm for slides); they become
/// model parameters.
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LimitSpec {
    /// Lower bound.
    pub min: Option<Expr>,
    /// Upper bound.
    pub max: Option<Expr>,
    /// Rest value, applied when a drag of the joint ends.
    pub rest: Option<Expr>,
}

impl LimitSpec {
    fn exprs(&self) -> impl Iterator<Item = &Expr> {
        [&self.min, &self.max, &self.rest].into_iter().flatten()
    }
}

/// "assembly.joint" v1 (S06 ASM-03): a Fusion joint between two origins.
///
/// `to` (A) is the side that stays in the joint dialog, `from` (B) the side that moves (Fusion's
/// first selection). Fusion mates the two origins face to face, so the output's `b` frame is
/// `from`'s frame turned 180° about its x axis (`Align::flip` on either origin reverses that).
/// The output is an [`AsmItem::Joint`] with both frames in their leaf components' spaces; the
/// assembly stage (ASM-04) solves the placements.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointFeature {
    /// Joint type.
    pub kind: JointKind,
    /// Rotation / slide axis of the `to` frame (z by default).
    pub motion_axis: JointAxis,
    /// Pin-slot only: the slide axis of the `to` frame, ≠ `motion_axis`.
    pub slide_axis: Option<JointAxis>,
    /// The moving side (B).
    pub from: JointOrigin,
    /// The side that stays (A).
    pub to: JointOrigin,
    /// Limits per joint value.
    pub limits: Vec<(ValueSel, LimitSpec)>,
}

impl JointFeature {
    /// A joint of `kind` about z without limits (a pin-slot slides along x).
    pub fn new(kind: JointKind, from: JointOrigin, to: JointOrigin) -> JointFeature {
        JointFeature {
            kind,
            motion_axis: JointAxis::Z,
            slide_axis: (kind == JointKind::PinSlot).then_some(JointAxis::X),
            from,
            to,
            limits: Vec::new(),
        }
    }

    pub(super) fn limit_exprs(&self) -> impl Iterator<Item = &Expr> {
        self.limits.iter().flat_map(|(_, l)| l.exprs())
    }
}

pub(super) fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    FeatureError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

/// Inputs of the two origins, without duplicates, in a fixed order.
pub(super) fn origin_inputs(origins: &[&JointOrigin]) -> Vec<Dependency> {
    let mut out: Vec<Dependency> = Vec::new();
    for o in origins {
        for d in o.dependencies() {
            if !out.contains(&d) {
                out.push(d);
            }
        }
    }
    out
}

impl Feature for JointFeature {
    fn inputs(&self) -> Vec<Dependency> {
        origin_inputs(&[&self.to, &self.from])
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut out = self.to.exprs();
        out.extend(self.from.exprs());
        out.extend(self.limit_exprs());
        out
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let mut out = self.to.exprs_mut();
        out.extend(self.from.exprs_mut());
        out.extend(limit_exprs_mut(&mut self.limits));
        out
    }

    fn validate(&self) -> Result<(), FeatureError> {
        self.to.validate()?;
        self.from.validate()?;
        validate_motion(self.kind, self.motion_axis, self.slide_axis, &self.limits)?;
        match (self.to.path.first(), self.from.path.first()) {
            (None, None) => Err(invalid(
                "from",
                "both origins are on the context component; one must be on an occurrence",
            )),
            (Some(a), Some(b)) if a == b => Err(invalid(
                "from",
                "both origins are on the same occurrence, which can't move against itself",
            )),
            _ => Ok(()),
        }
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let a = origin_frame(ctx, &self.to)?;
        let b = origin_frame(ctx, &self.from)? * Transform::from_rotation_x(std::f64::consts::PI);
        let (limits, warnings) = eval_limits(ctx, &self.limits)?;
        Ok(FeatureOutput {
            assembly: Some(AsmItem::Joint(JointEval {
                kind: self.kind,
                motion_axis: self.motion_axis,
                slide_axis: self.slide_axis,
                a_path: self.to.path.clone(),
                a,
                b_path: self.from.path.clone(),
                b,
                limits,
            })),
            warnings,
            ..FeatureOutput::default()
        })
    }
}

/// Checks the slide axis against the type and that every limit is a value of the type, once
/// (`assembly.joint` and `assembly.as_built_joint`).
pub(super) fn validate_motion(
    kind: JointKind,
    motion_axis: JointAxis,
    slide_axis: Option<JointAxis>,
    limits: &[(ValueSel, LimitSpec)],
) -> Result<(), FeatureError> {
    match (kind, slide_axis) {
        (JointKind::PinSlot, Some(s)) if s != motion_axis => {}
        (JointKind::PinSlot, _) => {
            return Err(invalid(
                "slide_axis",
                "a pin-slot joint needs a slide axis other than its motion axis",
            ));
        }
        (_, Some(_)) => {
            return Err(invalid(
                "slide_axis",
                "only a pin-slot joint has a slide axis",
            ));
        }
        (_, None) => {}
    }
    let mut seen = BTreeSet::new();
    for (sel, _) in limits {
        if !kind.values().contains(sel) {
            return Err(invalid(
                "limits",
                format!("a {kind:?} joint has no {sel:?} value"),
            ));
        }
        if !seen.insert(*sel) {
            return Err(invalid("limits", format!("{sel:?} is limited twice")));
        }
    }
    Ok(())
}

/// The limit expressions with their dimensions (they become model parameters).
pub(super) fn limit_exprs_mut(limits: &mut [(ValueSel, LimitSpec)]) -> Vec<(&mut Expr, Dimension)> {
    let mut out = Vec::new();
    for (sel, l) in limits {
        let dim = if sel.is_angle() {
            Dimension::ANGLE
        } else {
            Dimension::LENGTH
        };
        out.extend(
            [&mut l.min, &mut l.max, &mut l.rest]
                .into_iter()
                .flatten()
                .map(|e| (e, dim)),
        );
    }
    out
}

/// Evaluated limits per joint value.
pub(super) type EvalLimits = Vec<(ValueSel, Limits)>;

/// Evaluates the limits: an error when a minimum is above its maximum, a warning when a rest
/// value is outside its limits.
pub(super) fn eval_limits(
    ctx: &RecomputeCtx<'_>,
    specs: &[(ValueSel, LimitSpec)],
) -> Result<(EvalLimits, Vec<Diagnostic>), FeatureError> {
    let mut warnings = Vec::new();
    let mut limits = Vec::with_capacity(specs.len());
    for (sel, spec) in specs {
        let eval = |e: &Option<Expr>| -> Result<Option<f64>, FeatureError> {
            e.as_ref()
                .map(|e| {
                    if sel.is_angle() {
                        ctx.eval_angle(e)
                    } else {
                        ctx.eval_length(e)
                    }
                })
                .transpose()
        };
        let l = Limits {
            min: eval(&spec.min)?,
            max: eval(&spec.max)?,
            rest: eval(&spec.rest)?,
        };
        if let (Some(lo), Some(hi)) = (l.min, l.max)
            && lo > hi
        {
            return Err(invalid(
                "limits",
                format!("{sel:?}: the minimum {lo} is above the maximum {hi}"),
            ));
        }
        if let Some(r) = l.rest
            && (l.min.is_some_and(|lo| r < lo) || l.max.is_some_and(|hi| r > hi))
        {
            warnings.push(Diagnostic {
                message: format!("{sel:?}: the rest value {r} is outside the limits"),
                cause: None,
                entities: Vec::new(),
            });
        }
        limits.push((*sel, l));
    }
    Ok((limits, warnings))
}

register_feature!(JointFeature, "assembly.joint", version = 1);

/// "assembly.joint_origin" v1 (S06 ASM-03): a joint origin as construction geometry
/// (`ConstructionGeom::Frame`) of the feature's context component, for later joints
/// (`OriginAt::Construction`).
///
/// An origin on a sub-occurrence (non-empty path) is placed by the captured transforms of
/// that path, which are then inputs: moving one of those occurrences re-runs it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointOriginFeature {
    /// The origin.
    pub origin: JointOrigin,
}

impl Feature for JointOriginFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut out = origin_inputs(&[&self.origin]);
        out.extend(self.origin.path.iter().map(|o| Dependency::Occurrence(*o)));
        out
    }

    fn exprs(&self) -> Vec<&Expr> {
        self.origin.exprs()
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        self.origin.exprs_mut()
    }

    fn validate(&self) -> Result<(), FeatureError> {
        self.origin.validate()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let local = origin_frame(ctx, &self.origin)?;
        let mut placed = Transform::IDENTITY;
        for o in &self.origin.path {
            placed *= ctx
                .occurrence_transform(*o)
                .ok_or_else(|| invalid("path", format!("occurrence {o} does not exist")))?;
        }
        Ok(FeatureOutput {
            construction: Some(ConstructionGeom::Frame(placed * local)),
            ..FeatureOutput::default()
        })
    }
}

register_feature!(JointOriginFeature, "assembly.joint_origin", version = 1);
