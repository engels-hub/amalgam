//! Field-driven values of implicit features (IMP-08): [`ThicknessParam`] (a constant or a
//! [`FieldParam`] through a [`RampParams`]), used by `implicit.shell` (thickness) and
//! `implicit.offset` (distance), and by IMP-15's lattice thickness.
//!
//! Every value is a length: the ramp maps field values (mm: distances, or the value of an
//! `x, y, z` expression in mm) to a thickness or distance in mm.

use amg_core::{Aabb3, Dimension};
use amg_doc::{BodyId, Dependency, EntityRef, Expr, ExprSrc, FeatureError, RecomputeCtx, TopoRef};
use amg_implicit::{
    FieldExpr, FieldExprError, FieldNode, GraphBuilder, Node, Ramp, RampCurve, Scalar,
};
use serde::{Deserialize, Serialize};

use super::ImplicitFeatureError;
use super::operand::{Band, operand_graph};

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// A ramp from field values to lengths (the `amg_implicit::Ramp` of `Expr`s): `input[0]` maps
/// to `output[0]`, `input[1]` to `output[1]`, clamped outside.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RampParams {
    /// Field values at the two ends (mm; must differ).
    pub input: [Expr; 2],
    /// Lengths at the two ends.
    pub output: [Expr; 2],
    /// Interpolation curve.
    pub curve: RampCurve,
}

impl RampParams {
    /// A linear ramp `input → output` (length expressions such as `"0 mm"`).
    pub fn linear(input: [&str; 2], output: [&str; 2]) -> RampParams {
        RampParams {
            input: input.map(inline),
            output: output.map(inline),
            curve: RampCurve::Linear,
        }
    }

    /// The same ramp with a smoothstep curve.
    #[must_use]
    pub fn smooth(mut self) -> RampParams {
        self.curve = RampCurve::Smoothstep;
        self
    }

    /// The evaluated ramp.
    ///
    /// # Errors
    /// Expression errors; equal or non-finite inputs, non-finite outputs.
    pub fn evaluate(&self, ctx: &RecomputeCtx<'_>) -> Result<Ramp, FeatureError> {
        let mut input = [0.0; 2];
        for (v, e) in input.iter_mut().zip(&self.input) {
            *v = finite("ramp_input", ctx.eval_length(e)?)?;
        }
        let mut output = [0.0; 2];
        for (v, e) in output.iter_mut().zip(&self.output) {
            *v = finite("ramp_output", ctx.eval_length(e)?)?;
        }
        if (input[1] - input[0]).abs() < f64::MIN_POSITIVE {
            return Err(FeatureError::InvalidValue {
                field: "ramp_input",
                msg: "the two field values must differ".to_owned(),
            });
        }
        Ok(Ramp {
            input,
            output,
            curve: self.curve,
        })
    }
}

/// The field that drives a graded value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum FieldParam {
    /// Distance (mm, unsigned) to the surface of a body (implicit, mesh or solid).
    DistanceToBody(BodyId),
    /// A point expression in `x, y, z` (mm, world frame), see `amg_implicit::FieldExpr`.
    Expression(String),
    /// Distance (mm, unsigned) to chosen faces: B-rep faces of solids or face groups of
    /// meshes, of any bodies (IMP-15; Fusion's "distance from faces" variation).
    DistanceToFaces(Vec<TopoRef>),
}

/// A constant length or a field-driven one.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThicknessParam {
    /// The same value everywhere.
    Uniform(Expr),
    /// `ramp(field(p))` at every point `p`.
    Graded {
        /// The driving field.
        field: FieldParam,
        /// Field value → length.
        ramp: RampParams,
    },
}

impl ThicknessParam {
    /// A uniform value (a length expression such as `"2 mm"`).
    pub fn uniform(e: &str) -> ThicknessParam {
        ThicknessParam::Uniform(inline(e))
    }

    /// A graded value.
    pub fn graded(field: FieldParam, ramp: RampParams) -> ThicknessParam {
        ThicknessParam::Graded { field, ramp }
    }

    /// The expressions, all lengths.
    pub fn exprs(&self) -> Vec<&Expr> {
        match self {
            ThicknessParam::Uniform(e) => vec![e],
            ThicknessParam::Graded { ramp, .. } => ramp.input.iter().chain(&ramp.output).collect(),
        }
    }

    /// The expressions with their dimension (lengths).
    pub fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        match self {
            ThicknessParam::Uniform(e) => vec![(e, Dimension::LENGTH)],
            ThicknessParam::Graded { ramp, .. } => ramp
                .input
                .iter_mut()
                .chain(ramp.output.iter_mut())
                .map(|e| (e, Dimension::LENGTH))
                .collect(),
        }
    }

    /// The bodies the field reads.
    pub fn inputs(&self) -> Vec<Dependency> {
        match self {
            ThicknessParam::Graded {
                field: FieldParam::DistanceToBody(b),
                ..
            } => vec![Dependency::Body(*b)],
            ThicknessParam::Graded {
                field: FieldParam::DistanceToFaces(refs),
                ..
            } => {
                let mut d: Vec<Dependency> = Vec::new();
                for r in refs {
                    let b = Dependency::Body(r.body);
                    if !d.contains(&b) {
                        d.push(b);
                    }
                }
                d.extend(
                    refs.iter()
                        .map(|r| Dependency::Entity(EntityRef::Topo(r.clone()))),
                );
                d
            }
            _ => Vec::new(),
        }
    }

    /// The value as an `amg_implicit::Scalar` whose field nodes (if any) are added to `b`.
    /// `field` names the value in errors; `domain` is the region the value is used in (an
    /// expression is clamped into it, which bounds its Lipschitz constant).
    ///
    /// # Errors
    /// Expression and ramp errors; a field expression that does not parse (`InvalidValue`
    /// on `expression`, with its character span); the field body's errors.
    pub fn scalar(
        &self,
        ctx: &RecomputeCtx<'_>,
        b: &mut GraphBuilder,
        field: &'static str,
        domain: Aabb3,
    ) -> Result<Scalar, FeatureError> {
        match self {
            ThicknessParam::Uniform(e) => Ok(Scalar::Const(finite(field, ctx.eval_length(e)?)?)),
            ThicknessParam::Graded { field: f, ramp } => {
                let ramp = ramp.evaluate(ctx)?;
                let node = match f {
                    FieldParam::Expression(src) => {
                        let mut ex = parse_expression(src)?;
                        if !domain.is_empty() && domain.diagonal().is_finite() {
                            ex = ex.with_domain(domain).map_err(ImplicitFeatureError::from)?;
                        }
                        FieldNode::Expr(std::sync::Arc::new(ex))
                    }
                    FieldParam::DistanceToBody(body) => {
                        // The distance must be exact up to the ramp's far end.
                        let reach = ramp.input[0].abs().max(ramp.input[1].abs());
                        let op = operand_graph(ctx, *body, Band::Auto { min: reach + 1.0 })?;
                        let sdf = b.import(&op.graph);
                        FieldNode::Distance { sdf }
                    }
                    FieldParam::DistanceToFaces(refs) => {
                        let reach = ramp.input[0].abs().max(ramp.input[1].abs());
                        let mesh = super::faces::faces_mesh(ctx, refs)?;
                        let sdf = faces_sdf(ctx, mesh, reach + 1.0)?;
                        let sdf = b
                            .add(Node::MeshSdf(std::sync::Arc::new(sdf)))
                            .map_err(ImplicitFeatureError::from)?;
                        FieldNode::Distance { sdf }
                    }
                };
                let id = b
                    .add(Node::Field(node))
                    .map_err(ImplicitFeatureError::from)?;
                Ok(Scalar::Field { field: id, ramp })
            }
        }
    }
}

/// The distance field of an open face mesh: `|d|` of its `MeshSdf` is the unsigned distance to
/// the faces, exact up to `band`.
fn faces_sdf(
    ctx: &RecomputeCtx<'_>,
    mesh: amg_mesh::IndexedMesh,
    band: f64,
) -> Result<amg_implicit::MeshSdf, FeatureError> {
    let run = |job: &amg_jobs::JobCtx| {
        let s = amg_mesh::MeshSpatial::build(
            std::sync::Arc::new(mesh),
            &amg_mesh::BvhOpts::default(),
            job,
        )?;
        s.prepare_winding(job)?;
        Ok::<_, amg_mesh::MeshError>(s)
    };
    let spatial = match ctx.job() {
        Some(job) => run(job),
        None => run(&amg_jobs::JobCtx::detached()),
    }
    .map_err(|e| ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e)))?;
    Ok(amg_implicit::MeshSdf::new(
        std::sync::Arc::new(spatial),
        band,
    ))
}

/// Parses a field expression; a syntax error is an `InvalidValue` on `expression` naming the
/// characters ([`describe_expr_error`]).
///
/// # Errors
/// See above.
pub fn parse_expression(src: &str) -> Result<FieldExpr, FeatureError> {
    FieldExpr::parse(src).map_err(|e| match e {
        amg_implicit::ImplicitError::FieldExpr(e) => FeatureError::InvalidValue {
            field: "expression",
            msg: describe_expr_error(src, &e),
        },
        other => ImplicitFeatureError::from(other).into(),
    })
}

/// A field expression error as dialog text: the message and the 1-based character range,
/// with the offending text quoted (`unknown variable (characters 5-5: "w")`).
pub fn describe_expr_error(src: &str, e: &FieldExprError) -> String {
    let chars = |byte: usize| {
        src.get(..byte.min(src.len()))
            .map_or(0, |s| s.chars().count())
    };
    let (a, b) = (chars(e.span.start), chars(e.span.end));
    let text = src.get(e.span.clone()).unwrap_or("");
    if text.is_empty() {
        format!("{} (at character {})", e.msg, a + 1)
    } else {
        format!(
            "{} (characters {}-{}: \"{text}\")",
            e.msg,
            a + 1,
            b.max(a + 1)
        )
    }
}

/// The problem with a field expression, if any, as dialog text ([`describe_expr_error`]):
/// what the generic dialog shows under the expression field before anything is computed.
pub fn check_expression(src: &str) -> Option<String> {
    match FieldExpr::parse(src) {
        Ok(_) => None,
        Err(amg_implicit::ImplicitError::FieldExpr(e)) => Some(describe_expr_error(src, &e)),
        Err(other) => Some(other.to_string()),
    }
}

fn finite(field: &'static str, v: f64) -> Result<f64, FeatureError> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(FeatureError::InvalidValue {
            field,
            msg: "must be a finite length".to_owned(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn expression_errors_name_the_characters() {
        let src = "0.5 + w/40";
        let msg = check_expression(src).unwrap_or_default();
        assert!(msg.contains("characters 7-7"), "{msg}");
        assert!(msg.contains("\"w\""), "{msg}");
        assert_eq!(check_expression("0.5 + z/40"), None);
        let end = check_expression("1 +").unwrap_or_default();
        assert!(end.contains("at character 4"), "{end}");
    }

    #[test]
    fn thickness_serialises_round_trip() {
        for t in [
            ThicknessParam::uniform("2 mm"),
            ThicknessParam::graded(
                FieldParam::Expression("0.5 + z/40".into()),
                RampParams::linear(["0 mm", "40 mm"], ["1 mm", "3 mm"]),
            ),
            ThicknessParam::graded(
                FieldParam::DistanceToBody(BodyId {
                    origin: amg_doc::FeatureId(4),
                    slot: 1,
                }),
                RampParams::linear(["0 mm", "10 mm"], ["2 mm", "0.5 mm"]).smooth(),
            ),
        ] {
            let j = serde_json::to_string(&t).unwrap_or_default();
            let back: ThicknessParam = serde_json::from_str(&j).unwrap_or_else(|e| panic!("{e}"));
            assert_eq!(back, t);
        }
    }
}
