//! `implicit.shell` (variable-thickness shell) and `implicit.offset` (uniform or field-driven
//! offset) of a body as a distance field (IMP-08).
//!
//! Shell: `|d + t/2| − t/2` (inside), `|d − t/2| − t/2` (outside), `|d| − t/2` (both); offset:
//! `d − r` (positive grows). `t` and `r` are [`ThicknessParam`]s: constants, or a ramp of a
//! field (an `x, y, z` expression, or the distance to another body). The input may be an
//! implicit, mesh or solid body (mesh and solid enter as `MeshSdf`); the result is implicit.

use std::sync::Arc;

use amg_core::{Aabb3, Dimension};
use amg_doc::{
    BodyGeom, BodyId, Dependency, Expr, Feature, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_implicit::{GraphBuilder, Node, Scalar};
use amg_mesh::ShellSide;
use serde::{Deserialize, Serialize};

use super::base::emit;
use super::from_body::warning;
use super::operand::{Band, mesh_band, operand_graph};
use super::{ImplicitFeatureError, OutputMode, ThicknessParam};

/// The largest |value| a [`ThicknessParam`] can take, for the distance band of mesh operands
/// (a ramp is clamped to its outputs).
fn reach(ctx: &RecomputeCtx<'_>, p: &ThicknessParam) -> Result<f64, FeatureError> {
    Ok(match p {
        ThicknessParam::Uniform(e) => ctx.eval_length(e)?.abs(),
        ThicknessParam::Graded { ramp, .. } => {
            let r = ramp.evaluate(ctx)?;
            r.output[0].abs().max(r.output[1].abs())
        }
    })
}

/// The input of a shell or offset: its graph, its graph before the feature (when implicit) and
/// the warnings of the conversion.
struct Input {
    graph: Arc<amg_implicit::SdfGraph>,
    before: Option<Arc<amg_implicit::SdfGraph>>,
}

fn input(
    ctx: &RecomputeCtx<'_>,
    body: BodyId,
    reach: f64,
    field: &'static str,
    out: &mut FeatureOutput,
) -> Result<Input, FeatureError> {
    let before = match ctx.body(body)? {
        BodyGeom::Implicit(g) => Some(Arc::clone(g)),
        _ => None,
    };
    let op = operand_graph(ctx, body, Band::Auto { min: reach + 1.0 })?;
    out.warnings.extend(op.notes.into_iter().map(warning));
    if let Some(mb) = mesh_band(&op.graph)
        && reach >= mb
    {
        return Err(FeatureError::InvalidValue {
            field,
            msg: format!(
                "{reach} mm reaches beyond the {mb} mm distance band of the mesh-based input; \
                 convert it with a larger band (Implicit from Body)"
            ),
        });
    }
    Ok(Input {
        graph: op.graph,
        before,
    })
}

/// The region a field value is used in: the input's bounds grown by `reach` (+ 1 mm).
fn domain(g: &amg_implicit::SdfGraph, reach: f64) -> Aabb3 {
    let b = g.bounds();
    if b.is_empty() {
        b
    } else {
        b.expanded(reach + 1.0)
    }
}

/// Variable-thickness shell of a body (the S08 `ImplicitShellFeature`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitShellFeature {
    /// The body (implicit, mesh or solid).
    /// `None` while unpicked: the dialog builds and validates, `compute` reports it.
    pub body: Option<BodyId>,
    /// Wall thickness (> 0 everywhere).
    pub thickness: ThicknessParam,
    /// Which side of the surface the wall grows to.
    pub side: ShellSide,
    /// Replace the body (default) or create a new one.
    #[serde(default)]
    pub output: OutputMode,
}

impl ImplicitShellFeature {
    /// An inside shell of `thickness`, replacing the body.
    pub fn new(body: BodyId, thickness: ThicknessParam) -> ImplicitShellFeature {
        ImplicitShellFeature {
            body: Some(body),
            thickness,
            side: ShellSide::Inside,
            output: OutputMode::Replace,
        }
    }
}

impl Feature for ImplicitShellFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut v = self
            .body
            .into_iter()
            .map(Dependency::Body)
            .collect::<Vec<_>>();
        v.extend(self.thickness.inputs());
        v
    }

    fn exprs(&self) -> Vec<&Expr> {
        self.thickness.exprs()
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        self.thickness.exprs_mut()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select a body")?;
        let mut out = FeatureOutput::default();
        let reach = reach(ctx, &self.thickness)?;
        let inp = input(ctx, body, reach, "thickness", &mut out)?;
        ctx.check_cancelled()?;
        let mut b = GraphBuilder::new();
        let child = b.import(&inp.graph);
        let thickness =
            self.thickness
                .scalar(ctx, &mut b, "thickness", domain(&inp.graph, reach))?;
        let r = thickness.range();
        if r.lo.is_nan() || r.lo <= 0.0 {
            return Err(FeatureError::InvalidValue {
                field: "thickness",
                msg: format!(
                    "must be greater than zero everywhere, can reach {} mm",
                    r.lo
                ),
            });
        }
        let root = b
            .add(Node::Shell {
                child,
                thickness,
                side: self.side,
            })
            .map_err(ImplicitFeatureError::from)?;
        let graph = b.finish(root).map_err(ImplicitFeatureError::from)?;
        emit(ctx, body, self.output, inp.before.as_ref(), graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitShellFeature, "implicit.shell", version = 1);

/// Offset of a body's surface (the S08 `ImplicitOffsetFeature`): positive grows, negative
/// shrinks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitOffsetFeature {
    /// The body (implicit, mesh or solid).
    /// `None` while unpicked: the dialog builds and validates, `compute` reports it.
    pub body: Option<BodyId>,
    /// Offset distance (any sign; may vary with a field).
    pub distance: ThicknessParam,
    /// Replace the body (default) or create a new one.
    #[serde(default)]
    pub output: OutputMode,
}

impl ImplicitOffsetFeature {
    /// An offset by `distance`, replacing the body.
    pub fn new(body: BodyId, distance: ThicknessParam) -> ImplicitOffsetFeature {
        ImplicitOffsetFeature {
            body: Some(body),
            distance,
            output: OutputMode::Replace,
        }
    }
}

impl Feature for ImplicitOffsetFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut v = self
            .body
            .into_iter()
            .map(Dependency::Body)
            .collect::<Vec<_>>();
        v.extend(self.distance.inputs());
        v
    }

    fn exprs(&self) -> Vec<&Expr> {
        self.distance.exprs()
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        self.distance.exprs_mut()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select a body")?;
        let mut out = FeatureOutput::default();
        let reach = reach(ctx, &self.distance)?;
        let inp = input(ctx, body, reach, "distance", &mut out)?;
        ctx.check_cancelled()?;
        let mut b = GraphBuilder::new();
        let child = b.import(&inp.graph);
        let distance = self
            .distance
            .scalar(ctx, &mut b, "distance", domain(&inp.graph, reach))?;
        let root = if distance == Scalar::Const(0.0) {
            child
        } else {
            b.add(Node::Offset { child, distance })
                .map_err(ImplicitFeatureError::from)?
        };
        let graph = b.finish(root).map_err(ImplicitFeatureError::from)?;
        if graph.bounds().is_empty() {
            out.warnings.push(warning(
                "the offset removes the whole body (the result is empty)".to_owned(),
            ));
        }
        emit(ctx, body, self.output, inp.before.as_ref(), graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitOffsetFeature, "implicit.offset", version = 1);
