//! Public test entry point for S20's loft corpus (KH-05; SOL-11 Done-when 1 and 2): runs
//! `solid.loft` itself on a corpus case given as S20's [`LoftSpec`], without a timeline.
//!
//! Every section, rail and centerline shape becomes a body of an otherwise empty design
//! (`BodyId { FeatureId(1), slot }`, slots in spec order) with one name per edge (`Edge#i`), face
//! (`Face#i`) or vertex; the loft references them like a user would (a wire section: its edges;
//! a face section: the face; a point: the vertex; a rail or centerline: its edges) and is
//! computed as `FeatureId(2)` with the caller's kernel and mode. The spec's `closed`, `ruled`,
//! `merge_tangent_edges` and mapping carry over; a centerline uses
//! [`CENTERLINE_PER_GAP`](super::CENTERLINE_PER_GAP); end conditions other than `Free` are not
//! taken (the corpus has none).

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_brep::capture::FailureClass;
use amg_brep::robust::loft::{EndSpec, Guide, LoftDiagnostics, LoftEngine, LoftSpec, SectionInput};
use amg_brep::{BrepKernel, KernelError, Shape, SubKind};
use amg_doc::naming::{NamingBuilder, Role, topo_ref_at};
use amg_doc::{
    BodyChangeKind, BodyGeom, BodyId, BodyNaming, ComputeMode, Diagnostic, Document, EntityRef,
    EvalBody, Evaluated, Feature, FeatureError, FeatureId, RecomputeCtx, TopoKind,
};

use super::{Loft, LoftGuide, LoftMapPoint, LoftSection};
use crate::solid::common::OpTarget;

/// The feature that "made" the case bodies.
const CASE_FEATURE: FeatureId = FeatureId(1);
/// The loft's feature id.
const LOFT_FEATURE: FeatureId = FeatureId(2);

/// A successful run.
#[derive(Clone, Debug)]
pub struct LoftRun {
    /// The lofted solid (or shell).
    pub shape: Shape,
    /// Its names, as the feature built them.
    pub naming: BodyNaming,
    /// The engine that built it.
    pub engine: LoftEngine,
    /// Feature warnings.
    pub warnings: Vec<Diagnostic>,
}

/// A failed run.
#[derive(Debug, thiserror::Error)]
#[error("{error}")]
pub struct LoftRunError {
    /// The feature error.
    pub error: FeatureError,
    /// The builder's failure class, when the builder failed.
    pub class: Option<FailureClass>,
    /// The highlighted entities.
    pub highlighted: Vec<EntityRef>,
}

impl LoftRunError {
    /// The failure as the kernel error a loft op would return: `Cancelled`; with a builder
    /// class `LocalOpFailed { op: "loft" }` whose message starts with the class tag (read back
    /// by `FailureClass::of`); otherwise `InvalidInput { what: "loft" }`.
    pub fn to_kernel_error(&self) -> KernelError {
        match (&self.error, self.class) {
            (FeatureError::Cancelled, _) => KernelError::Cancelled,
            (e, Some(class)) => KernelError::LocalOpFailed {
                op: "loft",
                message: format!("{class:?}: {e}"),
                offending: Vec::new(),
                partial: None,
            },
            (e, None) => KernelError::InvalidInput {
                what: "loft",
                reason: e.to_string(),
                offending: Vec::new(),
            },
        }
    }
}

fn fail(error: FeatureError) -> LoftRunError {
    LoftRunError {
        error,
        class: None,
        highlighted: Vec::new(),
    }
}

/// The case design: bodies and the loft feature referencing them.
struct CaseDoc {
    doc: Document,
    before: Evaluated,
    loft: Loft,
}

fn body(slot: usize) -> BodyId {
    BodyId {
        origin: CASE_FEATURE,
        slot: u32::try_from(slot).unwrap_or(u32::MAX),
    }
}

/// Every face, face-less edge and vertex of `shape` named by kind and index.
fn case_naming(k: &dyn BrepKernel, shape: &Shape) -> Result<BodyNaming, LoftRunError> {
    let mut b = NamingBuilder::new(CASE_FEATURE);
    let faces = shape.count(SubKind::Face);
    for i in 0..faces {
        b.generated(TopoKind::Face, i, Role::new("Face", i), None);
    }
    if faces == 0 {
        for i in 0..shape.count(SubKind::Edge) {
            b.generated(TopoKind::Edge, i, Role::new("Edge", i), None);
        }
        if shape.count(SubKind::Edge) == 0 {
            for i in 0..shape.count(SubKind::Vertex) {
                b.generated(TopoKind::Vertex, i, Role::new("Vertex", i), None);
            }
        }
    }
    b.finish(k, shape)
        .map_err(|e| fail(FeatureError::Kernel(format!("naming the case: {e}"))))
}

fn add_body(
    k: &dyn BrepKernel,
    doc: &Document,
    before: &mut Evaluated,
    slot: usize,
    shape: &Shape,
) -> Result<BodyId, LoftRunError> {
    let id = body(slot);
    let naming = case_naming(k, shape)?;
    before.set_body(
        id,
        Arc::new(EvalBody {
            component: doc.design().root(),
            geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(shape.clone())),
            naming: Some(Arc::new(naming)),
        }),
    );
    Ok(id)
}

fn refs(
    k: &dyn BrepKernel,
    before: &Evaluated,
    b: BodyId,
    kind: TopoKind,
    n: u32,
) -> Result<Vec<EntityRef>, LoftRunError> {
    (0..n)
        .map(|i| {
            topo_ref_at(before, k, b, kind, i)
                .map(EntityRef::Topo)
                .ok_or_else(|| {
                    fail(FeatureError::InvalidValue {
                        field: "sections",
                        msg: format!("{kind:?} {i} of a case body has no reference"),
                    })
                })
        })
        .collect()
}

/// Every edge of a wire body as references.
fn edge_refs(
    k: &dyn BrepKernel,
    before: &Evaluated,
    b: BodyId,
    shape: &Shape,
) -> Result<Vec<EntityRef>, LoftRunError> {
    refs(k, before, b, TopoKind::Edge, shape.count(SubKind::Edge))
}

fn case_doc(k: &dyn BrepKernel, spec: &LoftSpec) -> Result<CaseDoc, LoftRunError> {
    super::super::link();
    let doc = Document::new("loft-harness");
    let mut before = Evaluated::default();
    let mut sections = Vec::with_capacity(spec.sections.len());
    let mut slot = 0;
    for s in &spec.sections {
        let section = match s {
            SectionInput::Wire(w) => {
                let b = add_body(k, &doc, &mut before, slot, w)?;
                let mut all = edge_refs(k, &before, b, w)?;
                if all.is_empty() {
                    return Err(fail(FeatureError::InvalidValue {
                        field: "sections",
                        msg: "a section wire has no edges".into(),
                    }));
                }
                let entity = all.remove(0);
                LoftSection {
                    entity,
                    more: all,
                    end: super::LoftEnd::Free,
                }
            }
            SectionInput::Face { shape, face } => {
                let b = add_body(k, &doc, &mut before, slot, shape)?;
                let r = topo_ref_at(&before, k, b, TopoKind::Face, face.0)
                    .ok_or_else(|| fail(FeatureError::Kernel("face reference".into())))?;
                LoftSection::of(EntityRef::Topo(r))
            }
            SectionInput::Point(p) => {
                let v = amg_brep::robust::corpus::loft::vertex_shape(k, *p)
                    .map_err(|e| fail(FeatureError::Kernel(e.to_string())))?;
                let b = add_body(k, &doc, &mut before, slot, &v)?;
                let mut r = refs(k, &before, b, TopoKind::Vertex, 1)?;
                LoftSection::of(r.remove(0))
            }
        };
        slot += 1;
        sections.push(section);
    }
    if !matches!(spec.start, EndSpec::Free) || !matches!(spec.end, EndSpec::Free) {
        return Err(fail(FeatureError::InvalidValue {
            field: "end",
            msg: "the harness takes free ends only".into(),
        }));
    }
    let mut guide_body = |shape: &Shape| -> Result<Vec<EntityRef>, LoftRunError> {
        let b = add_body(k, &doc, &mut before, slot, shape)?;
        slot += 1;
        edge_refs(k, &before, b, shape)
    };
    let guide = match &spec.guide {
        Guide::None => LoftGuide::None,
        Guide::Rails(r) => {
            LoftGuide::Rails(r.iter().map(&mut guide_body).collect::<Result<_, _>>()?)
        }
        Guide::Centerline { path, .. } => LoftGuide::Centerline {
            path: guide_body(path)?,
        },
    };
    let loft = Loft {
        sections,
        guide,
        closed: spec.closed,
        ruled: spec.ruled,
        merge_tangent_edges: spec.merge_tangent_edges,
        mapping: spec
            .mapping
            .iter()
            .map(|m| LoftMapPoint {
                section: u32::try_from(m.section).unwrap_or(u32::MAX),
                s_this: m.s_this,
                s_next: m.s_next,
            })
            .collect(),
        target: OpTarget::default(),
    };
    Ok(CaseDoc { doc, before, loft })
}

/// Runs `solid.loft` on the case `spec` with kernel `k` in `mode`.
///
/// # Errors
/// The feature's error, with the builder's failure class and the highlighted entities.
pub fn run_loft(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    mode: ComputeMode,
) -> Result<LoftRun, LoftRunError> {
    let case = case_doc(k, spec)?;
    case.loft.validate().map_err(fail)?;
    let design = case.doc.design();
    let mut ctx =
        RecomputeCtx::new(design, &case.before, LOFT_FEATURE, design.root(), mode).with_kernel(k);
    let mut class = None;
    match case.loft.compute_classified(&mut ctx, &mut class) {
        Ok((out, engine)) => {
            let created = out.bodies.into_iter().find_map(|c| match c.change {
                BodyChangeKind::Created {
                    geom: BodyGeom::Solid(s),
                    naming: Some(naming),
                } => s.brep().cloned().map(|shape| (shape, naming)),
                _ => None,
            });
            match created {
                Some((shape, naming)) => Ok(LoftRun {
                    shape,
                    naming,
                    engine,
                    warnings: out.warnings,
                }),
                None => Err(fail(FeatureError::Kernel("the loft made no body".into()))),
            }
        }
        Err(error) => Err(LoftRunError {
            error,
            class,
            highlighted: ctx.highlights(),
        }),
    }
}

/// The dialog's live correspondence for the case `spec` (S20 `prepare` through
/// [`Loft::correspondence`]) and the wall time of that call alone (the case bodies are built
/// first).
///
/// # Errors
/// The feature's error.
pub fn correspondence(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
) -> Result<(LoftDiagnostics, Duration), LoftRunError> {
    let case = case_doc(k, spec)?;
    let design = case.doc.design();
    let ctx = RecomputeCtx::new(
        design,
        &case.before,
        LOFT_FEATURE,
        design.root(),
        ComputeMode::Preview,
    )
    .with_kernel(k);
    let start = Instant::now();
    let d = case.loft.correspondence(&ctx).map_err(fail)?;
    Ok((d, start.elapsed()))
}
