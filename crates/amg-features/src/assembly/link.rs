//! ASM-06: the `assembly.motion_link` feature and its builder (note §8.1).
//!
//! **Motion link** (Fusion's Motion Link): while one joint value moves by `ratio_a`, the other
//! moves by `ratio_b` (a gear pair: 360° ↔ 180°; a rack and pinion: 360° ↔ 62.8 mm; a screw:
//! rotation and slide of the same cylindrical joint). `reverse` turns the second one the other
//! way. The link holds from the values the joints had when it was made (`v_a0`, `v_b0`,
//! captured), so creating it moves nothing:
//!
//! `v_b = v_b0 + k·(v_a − v_a0)`, `k = ±ratio_b / ratio_a`.
//!
//! The values are unwrapped (`Design::joint_states`), so a gear pair stays in phase over many
//! turns. The feature reads the two joints and no positions: moving a part never re-runs it.

use amg_core::Dimension;
use amg_doc::joints::{AsmItem, MotionLinkEval, ValueSel};
use amg_doc::{
    Dependency, Design, Evaluated, Expr, ExprSrc, Feature, FeatureError, FeatureId, FeatureOutput,
    RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::bodies::AsmPrepError;
use super::joint::invalid;

/// Registered kind of [`MotionLinkFeature`].
pub const MOTION_LINK_KIND: &str = "assembly.motion_link";

/// The dimension of a joint value.
pub(super) fn dim_of(v: ValueSel) -> Dimension {
    if v.is_angle() {
        Dimension::ANGLE
    } else {
        Dimension::LENGTH
    }
}

/// "assembly.motion_link" v1 (S06 ASM-06): two joint values that move together (see the module
/// docs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotionLinkFeature {
    /// The first joint (in the same component as the link).
    pub a: FeatureId,
    /// Its linked value.
    pub a_value: ValueSel,
    /// The second joint; may be the first one with another value (a screw).
    pub b: FeatureId,
    /// Its linked value.
    pub b_value: ValueSel,
    /// The first value moves by this ...
    pub ratio_a: Expr,
    /// ... while the second moves by this.
    pub ratio_b: Expr,
    /// The second value moves the other way.
    pub reverse: bool,
    /// The first value when the link was made, rad or mm.
    pub v_a0: f64,
    /// The second value when the link was made, rad or mm.
    pub v_b0: f64,
}

impl Feature for MotionLinkFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut out = vec![Dependency::Feature(self.a)];
        if self.b != self.a {
            out.push(Dependency::Feature(self.b));
        }
        out
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.ratio_a, &self.ratio_b]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let (da, db) = (dim_of(self.a_value), dim_of(self.b_value));
        vec![(&mut self.ratio_a, da), (&mut self.ratio_b, db)]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.a == self.b && self.a_value == self.b_value {
            return Err(invalid("b", "a joint value can't be linked to itself"));
        }
        if !(self.v_a0.is_finite() && self.v_b0.is_finite()) {
            return Err(invalid("v_a0", "a captured joint value is not finite"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        for (field, joint, value) in [("a", self.a, self.a_value), ("b", self.b, self.b_value)] {
            let item = ctx.before().asm_items().find(|(f, _, _)| *f == joint);
            let Some((_, context, AsmItem::Joint(j))) = item else {
                return Err(invalid(field, "the linked feature is not a joint"));
            };
            if context != ctx.context() {
                return Err(invalid(
                    field,
                    "the linked joint is in another component than the motion link",
                ));
            }
            if !j.kind.values().contains(&value) {
                return Err(invalid(
                    field,
                    format!("a {:?} joint has no {value:?} value to link", j.kind),
                ));
            }
        }
        let eval = |e: &Expr, v: ValueSel| {
            if v.is_angle() {
                ctx.eval_angle(e)
            } else {
                ctx.eval_length(e)
            }
        };
        let ra = eval(&self.ratio_a, self.a_value)?;
        let rb = eval(&self.ratio_b, self.b_value)?;
        for (field, r) in [("ratio_a", ra), ("ratio_b", rb)] {
            if r == 0.0 || !r.is_finite() {
                return Err(invalid(field, "a linked motion must not be zero"));
            }
        }
        let k = if self.reverse { -rb / ra } else { rb / ra };
        Ok(FeatureOutput {
            assembly: Some(AsmItem::MotionLink(MotionLinkEval {
                a: (self.a, self.a_value),
                b: (self.b, self.b_value),
                k,
                c: self.v_b0 - k * self.v_a0,
            })),
            ..FeatureOutput::default()
        })
    }
}

register_feature!(MotionLinkFeature, "assembly.motion_link", version = 1);

/// Fusion's default motion of a linked value: a full turn, or 10 mm.
fn default_ratio(v: ValueSel) -> Expr {
    Expr::Inline(ExprSrc(
        if v.is_angle() { "360 deg" } else { "10 mm" }.to_owned(),
    ))
}

/// Builds a motion link between two joint values, capturing the values the joints have in the
/// displayed (solved) state of `eval`, with the default motions (360° or 10 mm each). Its
/// context must be the component of both joints.
///
/// # Errors
/// [`AsmPrepError::Invalid`] if one is not an evaluated joint with that value, the joints are in
/// different components, or both are the same value.
pub fn motion_link(
    design: &Design,
    eval: &Evaluated,
    a: (FeatureId, ValueSel),
    b: (FeatureId, ValueSel),
) -> Result<MotionLinkFeature, AsmPrepError> {
    let value = |(f, sel): (FeatureId, ValueSel)| {
        super::motion::joint_value(design, eval, f, sel)
            .ok_or_else(|| AsmPrepError::Invalid("Select a joint that can move".to_owned()))
    };
    let (v_a0, v_b0) = (value(a)?, value(b)?);
    let context = |f: FeatureId| design.timeline().node(f).map(|(_, n)| n.context);
    if context(a.0) != context(b.0) {
        return Err(AsmPrepError::Invalid(
            "The joints are in different components".to_owned(),
        ));
    }
    let f = MotionLinkFeature {
        a: a.0,
        a_value: a.1,
        b: b.0,
        b_value: b.1,
        ratio_a: default_ratio(a.1),
        ratio_b: default_ratio(b.1),
        reverse: false,
        v_a0,
        v_b0,
    };
    f.validate()
        .map_err(|e| AsmPrepError::Invalid(e.to_string()))?;
    Ok(f)
}
