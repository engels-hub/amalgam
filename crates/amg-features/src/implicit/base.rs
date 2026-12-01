//! Shared plumbing of implicit features: input lookup and result emission.

use std::sync::Arc;

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_implicit::SdfGraph;

use super::{ImplicitFeatureError, OutputMode};

/// The graph of the implicit body `body` just before the feature.
///
/// # Errors
/// `MissingInput` when the body does not exist at this point;
/// [`ImplicitFeatureError::UnsupportedInput`] for a solid, mesh or Form body (IMP-08's
/// `implicit.from_body` turns those into implicit bodies).
pub fn input_graph(ctx: &RecomputeCtx<'_>, body: BodyId) -> Result<Arc<SdfGraph>, FeatureError> {
    match ctx.body(body)? {
        BodyGeom::Implicit(g) => Ok(Arc::clone(g)),
        _ => Err(ImplicitFeatureError::UnsupportedInput.into()),
    }
}

/// Adds the body change for `graph` according to `mode`: `Replace` modifies `body`, `NewBody`
/// creates body slot 0 of the feature. `input` is the graph `body` had before the feature:
/// when `graph` has the same hash, the input allocation is emitted again, so an edit that
/// changes nothing gives no geometry change event (DOC-09).
pub fn emit(
    ctx: &RecomputeCtx<'_>,
    body: BodyId,
    mode: OutputMode,
    input: Option<&Arc<SdfGraph>>,
    graph: SdfGraph,
    out: &mut FeatureOutput,
) {
    let graph = match input {
        Some(i) if i.hash() == graph.hash() => Arc::clone(i),
        _ => Arc::new(graph),
    };
    let geom = BodyGeom::Implicit(graph);
    out.bodies.push(match mode {
        OutputMode::Replace => BodyChange {
            id: body,
            change: BodyChangeKind::Modified { geom, naming: None },
        },
        OutputMode::NewBody => BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created { geom, naming: None },
        },
    });
}

/// Adds a new implicit body in `slot` of the feature (primitives and other sources).
pub fn emit_created(ctx: &RecomputeCtx<'_>, slot: u32, graph: SdfGraph, out: &mut FeatureOutput) {
    out.bodies.push(BodyChange {
        id: ctx.new_body_id(slot),
        change: BodyChangeKind::Created {
            geom: BodyGeom::Implicit(Arc::new(graph)),
            naming: None,
        },
    });
}
