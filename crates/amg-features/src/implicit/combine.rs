//! `implicit.combine`: join, cut or intersect bodies as distance fields, with an optional
//! smooth blend (IMP-08, "Implicit Combine").
//!
//! `target op tool₁ op tool₂ …`, evaluated left to right; `blend > 0` uses the polynomial
//! smooth min / max of `amg-implicit` (the fillet-like blend region is bounded by `blend`).
//! Operands may be implicit, mesh or solid bodies (QUESTIONS #63): mesh and solid operands
//! enter as `MeshSdf` nodes and the result is always an implicit body that replaces the
//! target. Nothing is meshed for the result until `implicit.to_mesh` or export. With
//! `keep_tools` off the tool bodies are deleted by the feature.

use std::sync::Arc;

use amg_core::Dimension;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx,
};
use amg_implicit::{GraphBuilder, Node};
use amg_mesh::BoolOp;
use serde::{Deserialize, Serialize};

use super::base::emit;
use super::from_body::warning;
use super::operand::{Band, OperandSource, mesh_band, operand_graph};
use super::{ImplicitFeatureError, OutputMode};

/// Most tool bodies one combine takes.
pub const MAX_IMPLICIT_TOOLS: usize = 255;

/// Smooth or sharp boolean of a target body with tool bodies (the S08
/// `ImplicitCombineFeature`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitCombineFeature {
    /// The body that receives the result (implicit, mesh or solid; the result is implicit).
    /// `None` while unpicked: the dialog builds and validates, `compute` reports it.
    pub target: Option<BodyId>,
    /// Tool bodies (implicit, mesh or solid). At least one.
    pub tools: Vec<BodyId>,
    /// The operation.
    pub op: BoolOp,
    /// Blend radius, mm (0 = sharp).
    pub blend: Expr,
    /// Keep the tool bodies (otherwise the feature deletes them).
    pub keep_tools: bool,
}

impl ImplicitCombineFeature {
    /// `target op tools` with `blend` (a length expression), deleting the tools.
    pub fn new(target: BodyId, tools: Vec<BodyId>, op: BoolOp, blend: &str) -> Self {
        ImplicitCombineFeature {
            target: Some(target),
            tools,
            op,
            blend: Expr::Inline(ExprSrc(blend.to_owned())),
            keep_tools: false,
        }
    }
}

fn role(index: usize) -> String {
    if index == 0 {
        "the target body".to_owned()
    } else {
        format!("tool body {index}")
    }
}

impl Feature for ImplicitCombineFeature {
    fn inputs(&self) -> Vec<Dependency> {
        self.target
            .into_iter()
            .chain(self.tools.iter().copied())
            .map(Dependency::Body)
            .collect()
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.blend]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        vec![(&mut self.blend, Dimension::LENGTH)]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        let invalid = |msg: &str| FeatureError::InvalidValue {
            field: "tools",
            msg: msg.to_owned(),
        };
        if self.tools.len() > MAX_IMPLICIT_TOOLS {
            return Err(invalid("too many tool bodies (at most 255)"));
        }
        if self.target.is_some_and(|t| self.tools.contains(&t)) {
            return Err(invalid("the target body cannot also be a tool"));
        }
        let mut seen = std::collections::BTreeSet::new();
        if !self.tools.iter().all(|t| seen.insert(*t)) {
            return Err(invalid("a tool body is listed twice"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let target = super::operand::picked(self.target, "target", "select the target body")?;
        if self.tools.is_empty() {
            return Err(FeatureError::InvalidValue {
                field: "tools",
                msg: "select at least one tool body".to_owned(),
            });
        }
        self.validate()?;
        let blend = ctx.eval_length(&self.blend)?;
        if !(blend.is_finite() && blend >= 0.0) {
            return Err(FeatureError::InvalidValue {
                field: "blend",
                msg: format!("must be a length of at least zero, got {blend} mm"),
            });
        }
        let mut out = FeatureOutput::default();
        let target_input = match ctx.body(target)? {
            BodyGeom::Implicit(g) => Some(Arc::clone(g)),
            _ => None,
        };
        // Mesh operands need exact distances across the whole blend region.
        let band = Band::Auto {
            min: 2.0 * blend + 1.0,
        };
        let n = self.tools.len() + 1;
        let mut b = GraphBuilder::new();
        let mut root = None;
        for (i, id) in std::iter::once(&target).chain(&self.tools).enumerate() {
            ctx.check_cancelled()?;
            ctx.progress(i as f32 / n as f32, "prepare operands");
            let op = operand_graph(ctx, *id, band)?;
            for note in op.notes {
                out.warnings.push(warning(format!("{}: {note}", role(i))));
            }
            if op.source == OperandSource::Implicit
                && blend > 0.0
                && let Some(mb) = mesh_band(&op.graph)
                && mb < blend
            {
                out.warnings.push(warning(format!(
                    "{}: the blend ({blend} mm) is wider than its mesh distance band \
                     ({mb} mm); the blend is approximate",
                    role(i)
                )));
            }
            let node = b.import(&op.graph);
            root = Some(match root {
                None => node,
                Some(a) => b
                    .add(Node::Bool {
                        op: self.op,
                        a,
                        b: node,
                        blend,
                    })
                    .map_err(ImplicitFeatureError::from)?,
            });
        }
        let Some(root) = root else {
            return Err(FeatureError::InvalidValue {
                field: "tools",
                msg: "select at least one tool body".to_owned(),
            });
        };
        let graph = b.finish(root).map_err(ImplicitFeatureError::from)?;
        if graph.bounds().is_empty() {
            out.warnings.push(warning(
                "the combine result is empty (the bodies do not overlap)".to_owned(),
            ));
        }
        emit(
            ctx,
            target,
            OutputMode::Replace,
            target_input.as_ref(),
            graph,
            &mut out,
        );
        if !self.keep_tools {
            out.bodies.extend(self.tools.iter().map(|&id| BodyChange {
                id,
                change: BodyChangeKind::Deleted,
            }));
        }
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitCombineFeature, "implicit.combine", version = 1);
