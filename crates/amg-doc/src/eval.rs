//! Evaluated state (S01 §1, §3): everything recompute derives from a [`Design`] snapshot.
//!
//! An [`Evaluated`] is built by a recompute job (DOC-03/DOC-12), swapped in on the UI thread in
//! one `Arc` store, and never undone. All payloads are `Send + Sync`.
//!
//! [`Design`]: crate::Design

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Duration;

use amg_core::{Line3, Plane, Point3, Transform};
use serde::{Deserialize, Serialize};

use crate::assembly::{BodyInstance, OccPath, Placements};
use crate::id::{
    BodyId, ComponentId, ConstructionId, FeatureId, OccurrenceId, ParamId, Revision, SketchId,
};
use crate::joints::{AsmDiagnostic, AsmItem, AsmSolution, AsmStats, JointState};
use crate::naming::{
    BodyNaming, EntityRef, NamingView, ResolutionRecord, ResolveError, Resolved, TopoRef,
};
use crate::stub::{IndexedMesh, SdfGraph, Shape, SketchGeom, SubdMesh};

/// Recompute results for one authored revision.
#[derive(Clone, Debug, Default)]
pub struct Evaluated {
    /// The authored revision this was computed from.
    pub revision: Revision,
    bodies: BTreeMap<BodyId, Arc<EvalBody>>,
    sketches: BTreeMap<SketchId, Arc<SketchGeom>>,
    construction: BTreeMap<ConstructionId, ConstructionGeom>,
    /// Assembly items of healthy assembly features, with each one's context (S06 ASM-03).
    asm_items: BTreeMap<FeatureId, (ComponentId, AsmItem)>,
    nodes: BTreeMap<FeatureId, NodeEval>,
    placements: Arc<Placements>,
    /// The assembly stage's solve (S06 ASM-04); `None` without assembly items.
    asm: Option<Arc<AsmSolution>>,
    /// Body lineage (note §6.1): body → bodies it was consumed into or split into.
    successors: BTreeMap<BodyId, Vec<BodyId>>,
    /// Split piece → the body it was split off from.
    derived: BTreeMap<BodyId, BodyId>,
    /// Cache key of the node that last wrote each body (S13 request: study out-of-date
    /// tracking and the FEM mesh cache).
    body_keys: BTreeMap<BodyId, CacheKey>,
}

impl Evaluated {
    /// Empty evaluated state for `revision` (nothing computed yet).
    pub fn new(revision: Revision) -> Evaluated {
        Evaluated {
            revision,
            ..Evaluated::default()
        }
    }

    /// A body as it exists at the end of the rolled-forward timeline.
    pub fn body(&self, id: BodyId) -> Option<&Arc<EvalBody>> {
        self.bodies.get(&id)
    }

    /// Cache key of the timeline node that last produced `id`'s geometry (created, modified
    /// or moved it; for direct-mode baked bodies a key of the baked blob). Changes whenever the
    /// body's geometry inputs change, and is stable across recomputes otherwise. `None` if the
    /// body does not exist or this state was not built by a recompute.
    pub fn body_key(&self, id: BodyId) -> Option<CacheKey> {
        self.body_keys.get(&id).copied()
    }

    /// All existing bodies in id order.
    pub fn bodies(&self) -> impl Iterator<Item = (BodyId, &Arc<EvalBody>)> + '_ {
        self.bodies.iter().map(|(k, v)| (*k, v))
    }

    /// A solved sketch.
    pub fn sketch(&self, id: SketchId) -> Option<&Arc<SketchGeom>> {
        self.sketches.get(&id)
    }

    /// All solved sketches in id order.
    pub fn sketches(&self) -> impl Iterator<Item = (SketchId, &Arc<SketchGeom>)> + '_ {
        self.sketches.iter().map(|(k, v)| (*k, v))
    }

    /// All construction geometry in id order.
    pub fn constructions(&self) -> impl Iterator<Item = (ConstructionId, &ConstructionGeom)> + '_ {
        self.construction.iter().map(|(k, v)| (*k, v))
    }

    /// A construction plane/axis/point.
    pub fn construction(&self, id: ConstructionId) -> Option<&ConstructionGeom> {
        self.construction.get(&id)
    }

    /// The assembly item of a computed (not suppressed, not failed) assembly feature, such as
    /// a joint's [`JointEval`](crate::joints::JointEval) (S06 ASM-03).
    pub fn asm_item(&self, feature: FeatureId) -> Option<&AsmItem> {
        self.asm_items.get(&feature).map(|(_, item)| item)
    }

    /// Every assembly item with its feature and context component, in feature id order (the
    /// input of the assembly stage, ASM-04).
    pub fn asm_items(&self) -> impl Iterator<Item = (FeatureId, ComponentId, &AsmItem)> + '_ {
        self.asm_items.iter().map(|(f, (c, item))| (*f, *c, item))
    }

    /// Solver findings of the assembly stage (ASM-04), in timeline order of the features.
    pub fn asm_diagnostics(&self) -> &[AsmDiagnostic] {
        self.asm.as_ref().map_or(&[], |a| a.diagnostics.as_slice())
    }

    /// The solved, unwrapped values of joint `feature` (ASM-04).
    pub fn joint_state(&self, feature: FeatureId) -> Option<&JointState> {
        let a = self.asm.as_ref()?;
        a.states
            .binary_search_by_key(&feature, |(f, _)| *f)
            .ok()
            .map(|i| &a.states[i].1)
    }

    /// Remaining DOF of the jointed occurrences per context component (ASM-04).
    pub fn asm_dof(&self) -> &[(ComponentId, u32)] {
        self.asm.as_ref().map_or(&[], |a| a.dof.as_slice())
    }

    /// Counters of the assembly stage's solve (zero without assembly items).
    pub fn asm_stats(&self) -> AsmStats {
        self.asm.as_ref().map(|a| a.stats).unwrap_or_default()
    }

    /// Health and cache key of a timeline node.
    pub fn node(&self, id: FeatureId) -> Option<&NodeEval> {
        self.nodes.get(&id)
    }

    /// All evaluated nodes in id order.
    pub fn nodes(&self) -> impl Iterator<Item = (FeatureId, &NodeEval)> + '_ {
        self.nodes.iter().map(|(k, v)| (*k, v))
    }

    /// Placements of every occurrence after the assembly stage (the authored transforms until
    /// the joint solver exists; S06).
    pub fn placements(&self) -> &Arc<Placements> {
        &self.placements
    }

    /// World transform of an occurrence path from the root (the empty path is the identity).
    /// `None` if the path is not valid.
    pub fn world_transform(&self, path: &[OccurrenceId]) -> Option<Transform> {
        self.placements.world(path)
    }

    /// World transform of `body` seen through `path` (from the root). `None` if the body does
    /// not exist or the path does not end at the body's component.
    pub fn body_to_world(&self, body: BodyId, path: &[OccurrenceId]) -> Option<Transform> {
        let b = self.bodies.get(&body)?;
        if !self.placements.path_ends_at(path, b.component) {
            return None;
        }
        self.placements.world(path)
    }

    /// Every placement of a body (one per occurrence path of its component), in
    /// `Design::occurrence_paths` order. Empty if the body does not exist.
    pub fn instances(&self, body: BodyId) -> Vec<BodyInstance> {
        let Some(b) = self.bodies.get(&body) else {
            return Vec::new();
        };
        let paths: Vec<OccPath> = self.placements.paths_of(b.component);
        paths
            .into_iter()
            .filter_map(|path| {
                let world = self.placements.world(&path)?;
                Some(BodyInstance { path, world })
            })
            .collect()
    }

    // ---- building (recompute engine) ----------------------------------------------------

    /// Inserts or replaces a body.
    pub fn set_body(&mut self, id: BodyId, body: Arc<EvalBody>) {
        self.bodies.insert(id, body);
    }

    /// Records the producer key of a body (see [`body_key`](Self::body_key)).
    pub fn set_body_key(&mut self, id: BodyId, key: CacheKey) {
        self.body_keys.insert(id, key);
    }

    /// Removes a body (deleted by a feature).
    pub fn remove_body(&mut self, id: BodyId) -> Option<Arc<EvalBody>> {
        self.body_keys.remove(&id);
        self.bodies.remove(&id)
    }

    /// Inserts or replaces a sketch.
    pub fn set_sketch(&mut self, id: SketchId, sketch: Arc<SketchGeom>) {
        self.sketches.insert(id, sketch);
    }

    /// Inserts or replaces construction geometry.
    pub fn set_construction(&mut self, id: ConstructionId, geom: ConstructionGeom) {
        self.construction.insert(id, geom);
    }

    /// Inserts or replaces the assembly item of `feature`, placed in `context`.
    pub fn set_asm_item(&mut self, feature: FeatureId, context: ComponentId, item: AsmItem) {
        self.asm_items.insert(feature, (context, item));
    }

    /// Stores the placements (assembly stage).
    pub fn set_placements(&mut self, placements: Arc<Placements>) {
        self.placements = placements;
    }

    /// Stores the assembly stage's solve (ASM-04; its placements go through
    /// [`set_placements`](Self::set_placements)).
    pub fn set_asm_solution(&mut self, solution: Option<Arc<AsmSolution>>) {
        self.asm = solution;
    }

    /// Adds a warning to a node's health (`Ok` becomes `Warning`; other states are kept).
    pub(crate) fn add_node_warning(&mut self, id: FeatureId, d: Diagnostic) {
        if let Some(n) = self.nodes.get_mut(&id) {
            match &mut n.health {
                Health::Ok => n.health = Health::Warning(vec![d]),
                Health::Warning(v) => v.push(d),
                _ => {}
            }
        }
    }

    /// Records a node's evaluation.
    pub fn set_node(&mut self, id: FeatureId, eval: NodeEval) {
        self.nodes.insert(id, eval);
    }

    /// Records body lineage: `from` was consumed into, or split into, `to` (`derived`: `to` is
    /// a split piece of `from`).
    pub fn add_successor(&mut self, from: BodyId, to: BodyId, derived: bool) {
        let s = self.successors.entry(from).or_default();
        if let Err(i) = s.binary_search(&to) {
            s.insert(i, to);
        }
        if derived {
            self.derived.insert(to, from);
        }
    }

    /// Bodies `id` was consumed into or split into (`BodyChangeKind::Consumed` /
    /// `CreatedFrom`), ascending.
    pub fn successors(&self, id: BodyId) -> &[BodyId] {
        self.successors.get(&id).map_or(&[], Vec::as_slice)
    }

    /// Resolves a reference against the final evaluated state (S13 request; also S11 R2),
    /// with the [default kernel](crate::naming::default_kernel) and the model tolerance.
    pub fn resolve(&self, r: &TopoRef) -> Result<Resolved, ResolveError> {
        let rec = crate::naming::resolve(
            self,
            crate::naming::default_kernel(),
            &amg_core::Tolerance::default(),
            r,
        );
        rec.result.map(|v| v[0])
    }
}

impl NamingView for Evaluated {
    fn body_geom(&self, id: BodyId) -> Option<&BodyGeom> {
        self.bodies.get(&id).map(|b| &b.geom)
    }

    fn naming(&self, id: BodyId) -> Option<&BodyNaming> {
        self.bodies.get(&id)?.naming.as_deref()
    }

    fn successors(&self, id: BodyId) -> &[BodyId] {
        Evaluated::successors(self, id)
    }

    fn derived_from(&self, id: BodyId) -> Option<BodyId> {
        self.derived.get(&id).copied()
    }
}

/// One evaluated body.
#[derive(Clone, Debug)]
pub struct EvalBody {
    /// Component the body belongs to.
    pub component: ComponentId,
    /// Geometry.
    pub geom: BodyGeom,
    /// Element map (solid and mesh bodies).
    pub naming: Option<Arc<BodyNaming>>,
}

/// Body geometry by kind. Every payload is a cheap-to-clone shared handle.
#[derive(Clone, Debug)]
pub enum BodyGeom {
    /// B-rep solid or surface body (stub until BREP-02).
    Solid(Shape),
    /// Triangle mesh body (stub until MESH-02).
    Mesh(Arc<IndexedMesh>),
    /// Implicit (SDF) body (IMP-11: `amg_implicit::SdfGraph`).
    Implicit(Arc<SdfGraph>),
    /// SubD form body (stub until FRM-01).
    Form(Arc<SubdMesh>),
}

impl BodyGeom {
    /// True if both refer to the same geometry allocation (no geometry change, DOC-09).
    pub fn same_as(&self, other: &BodyGeom) -> bool {
        match (self, other) {
            (BodyGeom::Solid(a), BodyGeom::Solid(b)) => a.ptr_eq(b),
            (BodyGeom::Mesh(a), BodyGeom::Mesh(b)) => Arc::ptr_eq(a, b),
            (BodyGeom::Implicit(a), BodyGeom::Implicit(b)) => Arc::ptr_eq(a, b),
            (BodyGeom::Form(a), BodyGeom::Form(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}

/// Construction geometry output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConstructionGeom {
    /// Construction plane.
    Plane(Plane),
    /// Construction axis.
    Axis(Line3),
    /// Construction point.
    Point(Point3),
    /// A joint origin (S06 ASM-03): a rigid frame whose columns are x, y, z and whose
    /// translation is the origin. Read as a plane (its xy plane) by construction inputs.
    Frame(Transform),
}

/// blake3 key of a feature's output (computed by DOC-03).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct CacheKey(pub [u8; 32]);

/// Evaluation record of one timeline node.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeEval {
    /// Outcome.
    pub health: Health,
    /// Cache key (`None` for suppressed / rolled-back nodes).
    pub key: Option<CacheKey>,
    /// Wall time of the compute (zero on a cache hit).
    pub duration: Duration,
    /// The references the feature resolved, in call order (UI re-pick, Accept match, the TNP
    /// corpus). Empty for suppressed or rolled-back nodes, and for outputs read back from a
    /// saved file's cache.
    pub resolutions: Arc<[ResolutionRecord]>,
}

/// Health of a timeline node (Fusion semantics, S01 §3).
#[derive(Clone, Debug, PartialEq)]
pub enum Health {
    /// Computed without issues.
    Ok,
    /// Computed with caveats.
    Warning(Vec<Diagnostic>),
    /// Failed; the feature has no effect.
    Error(Diagnostic),
    /// Suppressed by the user.
    Suppressed,
    /// After the timeline marker.
    RolledBack,
}

/// A user-facing message attached to a node (not to be confused with the
/// [`amg_core::Diagnostic`] trait, which errors implement).
#[derive(Clone, Debug, PartialEq)]
pub struct Diagnostic {
    /// Short message.
    pub message: String,
    /// Structured cause.
    pub cause: Option<ErrorCause>,
    /// Entities to highlight.
    pub entities: Vec<EntityRef>,
}

/// Structured cause of a node error.
#[derive(Clone, Debug, PartialEq)]
pub enum ErrorCause {
    /// An upstream feature failed, so an input is missing.
    Upstream(FeatureId),
    /// A reference did not resolve.
    Resolve(ResolveError),
    /// A parameter expression failed.
    Expr(ParamId),
    /// The feature kind is not known to this build.
    UnknownKind(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn evaluated_skeleton() {
        let mut e = Evaluated::new(Revision(3));
        let id = BodyId {
            origin: FeatureId(1),
            slot: 0,
        };
        let mesh = Arc::new(IndexedMesh::default());
        e.set_body(
            id,
            Arc::new(EvalBody {
                component: ComponentId(1),
                geom: BodyGeom::Mesh(mesh.clone()),
                naming: Some(Arc::new(BodyNaming::default())),
            }),
        );
        e.set_body(
            BodyId {
                origin: FeatureId(2),
                slot: 0,
            },
            Arc::new(EvalBody {
                component: ComponentId(1),
                geom: BodyGeom::Solid(Shape::new()),
                naming: None,
            }),
        );
        e.set_construction(
            ConstructionId(FeatureId(4)),
            ConstructionGeom::Plane(Plane::XY),
        );
        e.set_node(
            FeatureId(2),
            NodeEval {
                health: Health::Error(Diagnostic {
                    message: "boom".into(),
                    cause: Some(ErrorCause::Upstream(FeatureId(1))),
                    entities: vec![EntityRef::Body(id)],
                }),
                key: Some(CacheKey([7; 32])),
                duration: Duration::ZERO,
                resolutions: Arc::new([]),
            },
        );
        assert_eq!(e.revision, Revision(3));
        assert_eq!(e.bodies().count(), 2);
        let b = e.body(id).unwrap();
        assert!(b.geom.same_as(&BodyGeom::Mesh(mesh)));
        assert!(
            !b.geom
                .same_as(&BodyGeom::Mesh(Arc::new(IndexedMesh::default())))
        );
        assert!(matches!(
            e.node(FeatureId(2)).unwrap().health,
            Health::Error(_)
        ));
        assert!(e.construction(ConstructionId(FeatureId(4))).is_some());
        assert!(e.remove_body(id).is_some());
        assert!(e.body(id).is_none());
    }

    #[test]
    fn thread_safety() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<Evaluated>();
        assert_send_sync::<Arc<Evaluated>>();
        assert_send_sync::<BodyGeom>();
    }
}
