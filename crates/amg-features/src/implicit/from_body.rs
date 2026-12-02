//! `implicit.from_body`: a mesh or solid body as an implicit body (IMP-08, "Convert to
//! Implicit"). The body's surface becomes an exact narrow-band signed distance field
//! (`MeshSdf`, IMP-03); a solid is tessellated first (BREP-08). The slow step is building the
//! spatial index (BVH + winding-number tree) of the mesh; it runs in the recompute job with
//! progress and cancellation.

use amg_core::Dimension;
use amg_doc::{
    BodyGeom, BodyId, Dependency, Expr, Feature, FeatureError, FeatureOutput, RecomputeCtx,
};
use serde::{Deserialize, Serialize};

use super::OutputMode;
use super::base::emit;
use super::operand::{Band, operand_graph};

/// Turns a mesh or solid body into an implicit body (the S08 `ImplicitFromBodyFeature`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitFromBodyFeature {
    /// The mesh or solid body.
    /// `None` while unpicked: the dialog builds and validates, `compute` reports it.
    pub body: Option<BodyId>,
    /// Distance band of the field, mm (`None`: [`auto_band`](super::auto_band)). Offsets,
    /// shells and blends of the result are exact up to this distance from the surface.
    #[serde(default)]
    pub band: Option<Expr>,
    /// Replace the body (default) or create a new implicit body.
    #[serde(default)]
    pub output: OutputMode,
}

impl ImplicitFromBodyFeature {
    /// `body` with the automatic band, replacing it.
    pub fn new(body: BodyId) -> ImplicitFromBodyFeature {
        ImplicitFromBodyFeature {
            body: Some(body),
            band: None,
            output: OutputMode::Replace,
        }
    }
}

pub(super) fn warning(message: String) -> amg_doc::Diagnostic {
    amg_doc::Diagnostic {
        message,
        cause: None,
        entities: Vec::new(),
    }
}

impl Feature for ImplicitFromBodyFeature {
    fn inputs(&self) -> Vec<Dependency> {
        self.body
            .into_iter()
            .map(Dependency::Body)
            .collect::<Vec<_>>()
    }

    fn exprs(&self) -> Vec<&Expr> {
        self.band.iter().collect()
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        self.band
            .iter_mut()
            .map(|e| (e, Dimension::LENGTH))
            .collect()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select a body")?;
        if matches!(ctx.body(body)?, BodyGeom::Implicit(_)) {
            return Err(FeatureError::InvalidValue {
                field: "body",
                msg: "the body is already implicit".to_owned(),
            });
        }
        let band = match &self.band {
            None => Band::Auto { min: 0.0 },
            Some(e) => {
                let b = ctx.eval_length(e)?;
                if !(b.is_finite() && b > 0.0) {
                    return Err(FeatureError::InvalidValue {
                        field: "band",
                        msg: format!("must be a length greater than zero, got {b} mm"),
                    });
                }
                Band::Fixed(b)
            }
        };
        let op = operand_graph(ctx, body, band)?;
        let mut out = FeatureOutput::default();
        out.warnings.extend(op.notes.into_iter().map(warning));
        let graph = std::sync::Arc::unwrap_or_clone(op.graph);
        emit(ctx, body, self.output, None, graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitFromBodyFeature, "implicit.from_body", version = 1);
