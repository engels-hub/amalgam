//! `solid.rib` and `solid.web` (S04, SOL-13): thin walls from open sketch curves that fill up
//! to a body, as in Fusion's Rib and Web commands.
//!
//! - **Curves.** Open sketch curves of one sketch plane. Picked curves are joined where their
//!   end points meet; a point where three or more curves meet ends each chain there (a web's
//!   junction). Closed chains are refused. Curves that only cross stay separate chains, and all
//!   walls are fused into one tool, so a web of crossing curves gives one body.
//! - **Normal to sketch** (rib default, the only web mode): the chain is thickened in the
//!   sketch plane ([`ThinSide`]: side 1 left of the chain, side 2 right, centre half each, as in
//!   SOL-18) and swept along the sketch normal.
//! - **Parallel to sketch** (rib only, lines only): the material grows in the sketch plane, at
//!   right angles to the lines, and the thickness goes along the sketch normal (side 1 along
//!   the normal, side 2 against it, centre half each). Arcs and splines are an `Invalid` error.
//! - **Ends.** Each free end of a chain (an end no other picked curve meets) is extended
//!   tangentially until it meets the body; ends at a junction stay where they are.
//! - **Depth.** [`RibDepth::ToNext`] fills until the bodies stop the rib; [`RibDepth::Distance`]
//!   stops at a depth from the curve (or earlier, at a body). The direction is the one in which
//!   the bodies close the rib, tried first towards the larger part of the bodies (normal mode)
//!   or to the left of the chain (parallel mode); `flip` takes the other direction.
//! - **Bodies.** The rib is joined to `participants`, or to every solid body of the context
//!   component when the list is empty (Fusion picks the body by itself).
//! - **Naming** (naming note §5.2): the wall faces are the SOL-18 thin-wall names
//!   (`ThinInner#0` / `ThinOuter#0` from their sketch curve, `ThinEnd#0/1` from the end sketch
//!   point, `StartCap#0` / `EndCap#0` from `Profile { sketch, chain curves }`), faces the bodies
//!   leave on the rib are `RibBase#0` from the first chain's cap source. None depends on the
//!   thickness, the depth or the order of the picks.

mod build;
pub(crate) mod dialog;

use amg_doc::{
    BodyId, ContextBodies, Dependency, Dim, EntityRef, Expr, Feature, FeatureError, FeatureOutput,
    RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{SolidTool, ToolBody, apply_body_op};
use super::error::SolidError;
use super::extent::ThinSide;

/// How deep a rib or web goes.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum RibDepth {
    /// Until the bodies close it (Fusion's "To next").
    #[default]
    ToNext,
    /// A depth from the curve (mm); a body met earlier stops it.
    Distance(Expr),
}

/// Which way a rib grows from its curves.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RibMode {
    /// Thickness in the sketch plane, depth along the sketch normal.
    #[default]
    NormalToSketch,
    /// Depth in the sketch plane (at right angles to the lines), thickness along the normal.
    ParallelToSketch,
}

/// `solid.rib`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rib {
    /// Open sketch curves (`EntityRef::SketchCurve`) of one sketch plane.
    pub curves: Vec<EntityRef>,
    /// Wall thickness (mm).
    pub thickness: Expr,
    /// Where the thickness goes (module docs).
    #[serde(default)]
    pub side: ThinSide,
    /// How deep.
    #[serde(default)]
    pub depth: RibDepth,
    /// Normal or parallel to the sketch.
    #[serde(default)]
    pub mode: RibMode,
    /// Grow the other way.
    #[serde(default)]
    pub flip: bool,
    /// The bodies the rib meets and joins; empty = every solid body of the context component.
    #[serde(default)]
    pub participants: Vec<BodyId>,
}

/// `solid.web`: a network of normal-to-sketch ribs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Web {
    /// Open sketch curves (`EntityRef::SketchCurve`) of one sketch plane.
    pub curves: Vec<EntityRef>,
    /// Wall thickness (mm).
    pub thickness: Expr,
    /// Where the thickness goes (module docs).
    #[serde(default)]
    pub side: ThinSide,
    /// How deep.
    #[serde(default)]
    pub depth: RibDepth,
    /// Grow the other way.
    #[serde(default)]
    pub flip: bool,
    /// The bodies the web meets and joins; empty = every solid body of the context component.
    #[serde(default)]
    pub participants: Vec<BodyId>,
}

fn mm(s: &str) -> Expr {
    Expr::Inline(amg_doc::ExprSrc(s.to_owned()))
}

impl Rib {
    /// A centred, normal-to-sketch rib of `thickness` to the next face, joined to the bodies
    /// it meets.
    #[must_use]
    pub fn new(curves: Vec<EntityRef>, thickness: &str) -> Rib {
        Rib {
            curves,
            thickness: mm(thickness),
            side: ThinSide::Center,
            depth: RibDepth::ToNext,
            mode: RibMode::NormalToSketch,
            flip: false,
            participants: Vec::new(),
        }
    }

    fn spec(&self) -> build::Spec<'_> {
        build::Spec {
            curves: &self.curves,
            thickness: &self.thickness,
            side: self.side,
            depth: &self.depth,
            mode: self.mode,
            flip: self.flip,
            participants: &self.participants,
            web: false,
        }
    }
}

impl Web {
    /// A centred web of `thickness` to the next face, joined to the bodies it meets.
    #[must_use]
    pub fn new(curves: Vec<EntityRef>, thickness: &str) -> Web {
        Web {
            curves,
            thickness: mm(thickness),
            side: ThinSide::Center,
            depth: RibDepth::ToNext,
            flip: false,
            participants: Vec::new(),
        }
    }

    fn spec(&self) -> build::Spec<'_> {
        build::Spec {
            curves: &self.curves,
            thickness: &self.thickness,
            side: self.side,
            depth: &self.depth,
            mode: RibMode::NormalToSketch,
            flip: self.flip,
            participants: &self.participants,
            web: true,
        }
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

fn inputs_of(curves: &[EntityRef], participants: &[BodyId]) -> Vec<Dependency> {
    let mut d: Vec<Dependency> = Vec::new();
    for r in curves {
        d.push(Dependency::Entity(r.clone()));
        if let EntityRef::SketchCurve { sketch, .. } = r {
            let s = Dependency::Sketch(*sketch);
            if !d.contains(&s) {
                d.push(s);
            }
        }
    }
    d.extend(participants.iter().map(|b| Dependency::Body(*b)));
    d
}

/// An empty selection is valid data (a dialog's defaults before the first pick; the field's
/// `min: 1` keeps OK disabled) and fails in compute.
fn validate_of(curves: &[EntityRef]) -> Result<(), FeatureError> {
    if curves
        .iter()
        .any(|r| !matches!(r, EntityRef::SketchCurve { .. }))
    {
        return Err(invalid("curves", "select open sketch curves"));
    }
    Ok(())
}

fn exprs_of<'a>(thickness: &'a Expr, depth: &'a RibDepth) -> Vec<&'a Expr> {
    let mut v = vec![thickness];
    if let RibDepth::Distance(d) = depth {
        v.push(d);
    }
    v
}

fn exprs_mut_of<'a>(thickness: &'a mut Expr, depth: &'a mut RibDepth) -> Vec<(&'a mut Expr, Dim)> {
    let mut v = vec![(thickness, Dim::LENGTH)];
    if let RibDepth::Distance(d) = depth {
        v.push((d, Dim::LENGTH));
    }
    v
}

/// With no participants the bodies are found in the context component.
fn reads_of(participants: &[BodyId]) -> Option<ContextBodies> {
    participants.is_empty().then_some(ContextBodies::Context)
}

fn compute_of(
    spec: &build::Spec<'_>,
    ctx: &RecomputeCtx<'_>,
) -> Result<FeatureOutput, FeatureError> {
    let tool = build::tool(ctx, spec)?;
    let mut out = FeatureOutput::default();
    apply_body_op(ctx, tool, &mut out)?;
    Ok(out)
}

impl SolidTool for Rib {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        build::tool(ctx, &self.spec())
    }
}

impl SolidTool for Web {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        build::tool(ctx, &self.spec())
    }
}

impl Feature for Rib {
    fn inputs(&self) -> Vec<Dependency> {
        inputs_of(&self.curves, &self.participants)
    }

    fn context_reads(&self) -> Option<ContextBodies> {
        reads_of(&self.participants)
    }

    fn exprs(&self) -> Vec<&Expr> {
        exprs_of(&self.thickness, &self.depth)
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        exprs_mut_of(&mut self.thickness, &mut self.depth)
    }

    fn validate(&self) -> Result<(), FeatureError> {
        validate_of(&self.curves)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        compute_of(&self.spec(), ctx)
    }
}

impl Feature for Web {
    fn inputs(&self) -> Vec<Dependency> {
        inputs_of(&self.curves, &self.participants)
    }

    fn context_reads(&self) -> Option<ContextBodies> {
        reads_of(&self.participants)
    }

    fn exprs(&self) -> Vec<&Expr> {
        exprs_of(&self.thickness, &self.depth)
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        exprs_mut_of(&mut self.thickness, &mut self.depth)
    }

    fn validate(&self) -> Result<(), FeatureError> {
        validate_of(&self.curves)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        compute_of(&self.spec(), ctx)
    }
}

register_feature!(Rib, "solid.rib", version = 1);
crate::register_tool!(Rib, "solid.rib");
register_feature!(Web, "solid.web", version = 1);
crate::register_tool!(Web, "solid.web");
