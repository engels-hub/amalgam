//! Measuring selector handles (S05 request, S18 SCR-09): `inspect::measure` on one or two
//! [`Handle`]s.

use std::sync::Arc;

use amg_brep::{SubKind, SubShape};
use amg_doc::{BodyGeom, Evaluated, TopoKind};
use amg_features::inspect::measure::{
    self, BrepOperand, MeasureOpts, MeasureReport, MeshElement, MeshOperand, Operand,
};
use amg_jobs::{CancelToken, JobCtx, Priority};
use amg_mesh::{FaceGroupId, MeshBody};

use crate::ScriptError;
use crate::host::ScriptDoc;
use crate::select::{Handle, SelectView};

/// The measured operand of `h`, placed at the body's first placement (bodies of the root
/// component: identity).
fn operand(eval: &Evaluated, h: &Handle) -> Result<Operand, ScriptError> {
    let not_found = |what: &'static str| ScriptError::NotFound {
        what,
        name: format!("{}.{}", h.body.origin.0, h.body.slot),
    };
    let body = eval.body(h.body).ok_or_else(|| not_found("body"))?;
    let world = eval
        .instances(h.body)
        .first()
        .map(|i| i.world)
        .ok_or_else(|| not_found("body placement"))?;
    Ok(match (&body.geom, h.kind) {
        (BodyGeom::Mesh(m), TopoKind::FaceGroup) => Operand::Mesh(MeshOperand {
            body: MeshBody::from_arc(Arc::clone(m)),
            to_world: world,
            element: MeshElement::FaceGroup(FaceGroupId(h.index)),
        }),
        (BodyGeom::Solid(s), k) if k != TopoKind::FaceGroup => {
            let shape = s.brep().ok_or_else(|| not_found("solid geometry"))?;
            let kind = match k {
                TopoKind::Edge => SubKind::Edge,
                TopoKind::Vertex => SubKind::Vertex,
                _ => SubKind::Face,
            };
            Operand::Brep(BrepOperand {
                shape: shape.clone(),
                sub: Some(SubShape {
                    kind,
                    index: h.index,
                }),
                to_world: world,
            })
        }
        _ => return Err(not_found("entity")),
    })
}

/// Measures `a`, or `a` and `b` with their minimum distance, angle and centre distance (S05
/// `inspect::measure`), in world space at each body's first placement. Recomputes first if
/// needed; the handles must be from the current revision.
///
/// # Errors
/// [`ScriptError::StaleEntity`] for a handle of an older revision; [`ScriptError::NotFound`]
/// for a handle whose entity or body is gone; [`ScriptError::Inspect`] from the measurement;
/// [`ScriptError::Cancelled`].
pub fn measure(
    doc: &mut ScriptDoc,
    a: &Handle,
    b: Option<&Handle>,
    cancel: &CancelToken,
) -> Result<MeasureReport, ScriptError> {
    let eval = doc.evaluated(cancel)?;
    let revision = doc.document().history().revision();
    let view = SelectView::new(&eval, amg_doc::naming::default_kernel(), revision);
    view.check(a)?;
    if let Some(b) = b {
        view.check(b)?;
    }
    let oa = operand(&eval, a)?;
    let ob = b.map(|b| operand(&eval, b)).transpose()?;
    let jobs = Arc::clone(doc.jobs());
    let report = jobs.install(Priority::Interactive, || {
        let ctx = JobCtx::with_token(cancel.clone());
        measure::measure(&oa, ob.as_ref(), &MeasureOpts::default(), &ctx)
    })?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::BodyId;

    #[test]
    fn unknown_bodies_are_not_found() {
        let eval = Evaluated::new(amg_doc::Revision(1));
        let h = Handle {
            body: BodyId {
                origin: amg_doc::FeatureId(3),
                slot: 0,
            },
            kind: TopoKind::Face,
            index: 0,
            revision: amg_doc::Revision(1),
        };
        assert!(matches!(
            operand(&eval, &h),
            Err(ScriptError::NotFound { what: "body", .. })
        ));
    }
}
