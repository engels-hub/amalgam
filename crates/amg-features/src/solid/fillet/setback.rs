//! Setback corners of `solid.fillet` (S04 SOL-21): the feature side of S20's
//! `robust::fillet::setback`.
//!
//! [`evaluate`] turns the record's distances into millimetres once per compute; [`for_body`]
//! maps them onto one body's input shape: the per-corner vertex picks are resolved on the body,
//! and given distances are checked against the corners' limits
//! (`robust::fillet::setback_corners`, planning only) so that a setback that does not fit is a
//! field error naming the smallest or largest that fits, with the corner's edges highlighted.
//! A picked vertex that is not a three-edge corner of the fillet gets a warning and is ignored.

use amg_brep::robust::corner::{CornerLimits, Setbacks};
use amg_brep::robust::fillet::setback_corners;
use amg_brep::{EdgeId, FilletSpec, Shape, VertexId};
use amg_doc::naming::topo_ref_at;
use amg_doc::{
    Diagnostic, EntityRef, Expr, FeatureError, FeatureOutput, RecomputeCtx, TopoKind, TopoRef,
};

use super::{BodyEdges, CornerSetback, finite_positive, invalid};
use crate::solid::common::op_kernel;

/// The record's setbacks in millimetres.
#[derive(Clone, Debug, Default)]
pub(super) struct Evaluated {
    /// Every corner's setback; `None` = automatic.
    all: Option<f64>,
    /// Per-corner setbacks, by their vertex pick.
    corners: Vec<(TopoRef, f64)>,
}

/// Evaluates the setback distances (each must be larger than 0).
pub(super) fn evaluate(
    ctx: &RecomputeCtx<'_>,
    distance: Option<&Expr>,
    corners: &[CornerSetback],
) -> Result<Evaluated, FeatureError> {
    let all = match distance {
        Some(e) => Some(finite_positive("setback", ctx.eval_length(e)?)?),
        None => None,
    };
    let corners = corners
        .iter()
        .map(|c| {
            Ok((
                c.vertex.clone(),
                finite_positive("corners", ctx.eval_length(&c.distance)?)?,
            ))
        })
        .collect::<Result<_, FeatureError>>()?;
    Ok(Evaluated { all, corners })
}

fn point_text(c: &CornerLimits) -> String {
    format!("({:.3}, {:.3}, {:.3})", c.point.x, c.point.y, c.point.z)
}

/// The setbacks of one body (`p`, its input `shape` and kernel `edges`), checked against the
/// corners' limits when any distance is given.
///
/// # Errors
/// [`FeatureError::InvalidValue`] (`setback` for the common distance, `corners` for a
/// per-corner one) when a given setback is below a corner's smallest or above its largest, with
/// the corner's edges highlighted.
pub(super) fn for_body(
    ctx: &RecomputeCtx<'_>,
    ev: &Evaluated,
    p: &BodyEdges,
    shape: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    out: &mut FeatureOutput,
) -> Result<Setbacks, FeatureError> {
    let mut sb = Setbacks {
        all: ev.all,
        at: Vec::new(),
    };
    for (pick, d) in &ev.corners {
        match ctx.resolve(pick) {
            Ok(r) if r.body == p.body && r.kind == TopoKind::Vertex => {
                sb.at.push((VertexId(r.index), *d));
            }
            Ok(r) if r.body != p.body => {}
            Ok(_) => return Err(invalid("corners", "a setback corner must be a vertex")),
            Err(e) => out.warnings.push(Diagnostic {
                message: format!("a setback corner is ignored: {e}"),
                cause: None,
                entities: vec![EntityRef::Topo(pick.clone())],
            }),
        }
    }
    if sb.all.is_none() && sb.at.is_empty() {
        return Ok(sb);
    }
    let k = op_kernel(ctx);
    let limits = setback_corners(k, shape, edges).unwrap_or_default();
    for (v, _) in &sb.at {
        if !limits.iter().any(|c| c.vertex == *v) {
            let entities = topo_ref_at(ctx.before(), ctx.kernel(), p.body, TopoKind::Vertex, v.0)
                .map(EntityRef::Topo)
                .into_iter()
                .collect();
            out.warnings.push(Diagnostic {
                message: "a setback corner is ignored: three filleted straight edges between \
                          planes do not meet at that vertex"
                    .into(),
                cause: None,
                entities,
            });
        }
    }
    for c in &limits {
        let own = sb.at.iter().find(|(v, _)| *v == c.vertex).map(|(_, d)| *d);
        let Some(want) = own.or(sb.all) else {
            continue;
        };
        let field = if own.is_some() { "corners" } else { "setback" };
        let msg = if want < c.min() * (1.0 - 1e-9) {
            format!(
                "the setback {want:.3} mm is below the smallest that fits at the corner at {}: \
                 {:.3} mm",
                point_text(c),
                c.min()
            )
        } else if want > c.max {
            format!(
                "the setback {want:.3} mm is above the largest that fits at the corner at {}: \
                 {:.3} mm",
                point_text(c),
                c.max
            )
        } else {
            continue;
        };
        let entities: Vec<EntityRef> = c
            .edges
            .iter()
            .filter_map(|e| topo_ref_at(ctx.before(), ctx.kernel(), p.body, TopoKind::Edge, e.0))
            .map(EntityRef::Topo)
            .collect();
        ctx.highlight(entities.iter().cloned());
        out.warnings.push(Diagnostic {
            message: msg.clone(),
            cause: None,
            entities,
        });
        return Err(invalid(field, msg));
    }
    Ok(sb)
}
