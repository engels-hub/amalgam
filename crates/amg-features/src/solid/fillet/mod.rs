//! `solid.fillet` and `solid.chamfer` (S04 SOL-05; fillets on S20's robust chain since SOL-20).
//!
//! A feature holds edge **sets**, each with its own radius (constant, chord or variable) or
//! chamfer kind. Picked edges resolve per body (`SetPolicy::DropMissing`); with
//! `tangent_chain` each pick grows along its tangent chain ([`tangent_chain_edges`],
//! R-S04-1). Every body gets one kernel call with all its edges, in pick order (OCCT numbers
//! contours in that order). Fillets run S20's strategy chain (`robust::fillet::fillet`, see
//! [`chain`]): its `FilletDiagnosis` highlights the failing edges and puts the largest workable
//! radius in the message; previews use the interactive policy under a wall-time deadline, and
//! [`MaxRadiusJob`] computes the max radius in the background. Chamfers stay on raw BREP-06 (S20
//! has no chamfer chain); a kernel failure highlights the offending edges (`kernel_failure`).
//!
//! Naming (naming note §5.2): blend faces are `Blend#0` (chamfer faces `Chamfer#0`) from
//! `Selection(key)` for picked edges and from the propagated edge's own name otherwise;
//! corner patches `Corner#k` by the role-only rule; neighbours keep their names (`Modified`
//! 1:1).
//!
//! Corner types (SOL-21): rolling ball (`MakeFillet`'s vertex blend, the default) or setback
//! ([`CornerType::Setback`], S20's `robust::fillet::setback`: KH-19's corner patches with
//! automatic or given setbacks, module `setback`). Record version 2 ([`fillet_migrate`]).
//!
//! G1 only (G2 is S20 KH-10, QUESTIONS #55).

pub mod chain;
mod dialog;
pub mod harness;
mod setback;

use std::sync::Arc;

use amg_brep::BrepKernel;
use amg_brep::robust::fillet::FilletFailure;
use amg_doc::ComputeMode;

pub use chain::{
    EdgeMaxRadius, MaxRadiusError, MaxRadiusJob, failure_message, fillet_policy,
    max_radius_message, preview_deadline,
};

use amg_brep::{ChamferSpec, EdgeId, FaceId, FilletOpts, FilletSpec, OpResult, SubKind, SubShape};
use amg_doc::naming::OperandNaming;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, BodyNaming, Dependency, Dim, EntityRef, Expr,
    ExprSrc, Feature, FeatureError, FeatureOutput, RecomputeCtx, SetPolicy, TopoKind, TopoRef,
    register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{
    finish_naming, input_solid, op_kernel, resolve_subs, tangent_chain_edges, with_job,
};
use super::error::{SolidError, kernel_failure, kerr};

/// Largest angle (rad) between the tangents of two edges at a shared vertex for the tangent
/// chain to continue across it (~0.06°; sketch tangencies are solved far tighter).
pub const CHAIN_ANGLE: f64 = 1e-3;

fn inline(src: &str) -> Expr {
    Expr::Inline(ExprSrc(src.to_owned()))
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

// ---- data -----------------------------------------------------------------------------------

/// The radius of one fillet set.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum FilletRadius {
    /// Constant radius (length).
    Constant(Expr),
    /// Constant chord length between the blend's two tangent lines (length), converted to a
    /// radius per edge by the kernel.
    Chord(Expr),
    /// Radius varying along each tangent chain (contour): samples by fraction of its arc
    /// length. Missing ends are held at the nearest sample's radius.
    Variable(Vec<VarRadius>),
}

/// One sample of a variable radius.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VarRadius {
    /// Fraction 0..1 of the chain's arc length.
    pub at: Expr,
    /// Radius there (length).
    pub radius: Expr,
}

/// Edges filleted with one radius.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FilletSet {
    /// Picked edges (set-valued; may span bodies).
    pub edges: Vec<TopoRef>,
    /// Their radius.
    pub radius: FilletRadius,
}

/// How fillets meet where three filleted edges share a vertex (Fusion's *Corner Type*).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum CornerType {
    /// `MakeFillet`'s rolling-ball vertex blend (a sphere where equal radii meet at a box
    /// corner).
    #[default]
    RollingBall,
    /// Setback corners (SOL-21): each blend stops short of the vertex by the setback and a G1
    /// patch (S20 KH-19's own N-sided patch) fills the corner. Corners outside the patch's
    /// scope (curved faces or edges, other than three edges at a vertex) keep rolling-ball
    /// blends, with a warning.
    Setback {
        /// The setback of every corner (length), measured along each edge from the vertex;
        /// `None`: each corner's automatic setback, the smallest that fits there.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        distance: Option<Expr>,
        /// Per-corner setbacks over `distance`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        corners: Vec<CornerSetback>,
    },
}

impl CornerType {
    /// Setback corners at their automatic setbacks.
    pub fn setback() -> CornerType {
        CornerType::Setback {
            distance: None,
            corners: Vec::new(),
        }
    }

    /// Setback corners with `distance` (an expression such as `"6 mm"`) at every corner.
    pub fn setback_of(distance: &str) -> CornerType {
        CornerType::Setback {
            distance: Some(inline(distance)),
            corners: Vec::new(),
        }
    }

    /// Whether this is a setback corner type.
    pub fn is_setback(&self) -> bool {
        matches!(self, CornerType::Setback { .. })
    }
}

/// The setback at one corner (SOL-21).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CornerSetback {
    /// The corner: a vertex of the input body where three filleted edges meet.
    pub vertex: TopoRef,
    /// Its setback (length).
    pub distance: Expr,
}

fn yes() -> bool {
    true
}

/// `solid.fillet`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fillet {
    /// Edge sets, each with its radius.
    pub sets: Vec<FilletSet>,
    /// Grow each pick along its tangent chain.
    #[serde(default = "yes")]
    pub tangent_chain: bool,
    /// Corner type.
    #[serde(default)]
    pub corner: CornerType,
}

impl Fillet {
    /// A constant-radius fillet of `edges` (`radius` an expression such as `"5 mm"`), tangent
    /// chains on.
    pub fn constant(edges: Vec<TopoRef>, radius: &str) -> Fillet {
        Fillet {
            sets: vec![FilletSet {
                edges,
                radius: FilletRadius::Constant(inline(radius)),
            }],
            tangent_chain: true,
            corner: CornerType::RollingBall,
        }
    }

    /// The edges this fillet passes to the kernel, per body (tangent chains grown).
    ///
    /// # Errors
    /// Resolution errors; [`SolidError::Invalid`] for picks that are not edges.
    pub fn plan(&self, ctx: &RecomputeCtx<'_>) -> Result<Vec<BodyEdges>, FeatureError> {
        let sets: Vec<&[TopoRef]> = self.sets.iter().map(|s| s.edges.as_slice()).collect();
        plan_edges(ctx, &sets, self.tangent_chain)
    }
}

/// The kind and size of one chamfer set.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ChamferKind {
    /// The same distance on both faces (length).
    Equal(Expr),
    /// `d1` on `face`, `d2` on the other face of each edge.
    TwoDistances {
        /// Distance on `face` (length).
        d1: Expr,
        /// Distance on the other face (length).
        d2: Expr,
        /// The reference face; it must border every edge of the set.
        face: TopoRef,
    },
    /// `d` on `face`, the chamfer plane at `angle` from it.
    DistanceAngle {
        /// Distance on `face` (length).
        d: Expr,
        /// Angle from `face`, in (0°, 90°).
        angle: Expr,
        /// The reference face; it must border every edge of the set.
        face: TopoRef,
    },
}

impl ChamferKind {
    fn face(&self) -> Option<&TopoRef> {
        match self {
            ChamferKind::Equal(_) => None,
            ChamferKind::TwoDistances { face, .. } | ChamferKind::DistanceAngle { face, .. } => {
                Some(face)
            }
        }
    }
}

/// Edges chamfered with one kind and size.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChamferSet {
    /// Picked edges (set-valued; may span bodies).
    pub edges: Vec<TopoRef>,
    /// Kind and size.
    pub kind: ChamferKind,
}

/// `solid.chamfer`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chamfer {
    /// Edge sets, each with its kind.
    pub sets: Vec<ChamferSet>,
    /// Grow each pick along its tangent chain.
    #[serde(default = "yes")]
    pub tangent_chain: bool,
}

impl Chamfer {
    /// An equal-distance chamfer of `edges` (`distance` such as `"2 mm"`), tangent chains on.
    pub fn equal(edges: Vec<TopoRef>, distance: &str) -> Chamfer {
        Chamfer {
            sets: vec![ChamferSet {
                edges,
                kind: ChamferKind::Equal(inline(distance)),
            }],
            tangent_chain: true,
        }
    }

    /// The edges this chamfer passes to the kernel, per body (tangent chains grown).
    ///
    /// # Errors
    /// As [`Fillet::plan`].
    pub fn plan(&self, ctx: &RecomputeCtx<'_>) -> Result<Vec<BodyEdges>, FeatureError> {
        let sets: Vec<&[TopoRef]> = self.sets.iter().map(|s| s.edges.as_slice()).collect();
        plan_edges(ctx, &sets, self.tangent_chain)
    }
}

// ---- edge plan ------------------------------------------------------------------------------

/// One edge of a blend, as passed to the kernel.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct PlannedEdge {
    /// The edge (input index space of the body).
    pub edge: EdgeId,
    /// The set it belongs to.
    pub set: usize,
    /// The selection key of a picked edge; `None` for an edge added by tangent propagation.
    pub key: Option<u32>,
}

/// The blend edges of one body: picks first (in pick order), then propagated edges.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyEdges {
    /// The body (as it is just before the feature).
    pub body: BodyId,
    /// Its edges.
    pub edges: Vec<PlannedEdge>,
}

impl BodyEdges {
    /// Just the edge ids, in kernel order.
    pub fn edge_ids(&self) -> Vec<EdgeId> {
        self.edges.iter().map(|e| e.edge).collect()
    }
}

fn plan_edges(
    ctx: &RecomputeCtx<'_>,
    sets: &[&[TopoRef]],
    tangent_chain: bool,
) -> Result<Vec<BodyEdges>, FeatureError> {
    let mut plan: Vec<BodyEdges> = Vec::new();
    for (set, refs) in sets.iter().enumerate() {
        for (body, subs) in resolve_subs(ctx, refs, SetPolicy::DropMissing)? {
            let slot = match plan.iter().position(|p| p.body == body) {
                Some(i) => i,
                None => {
                    plan.push(BodyEdges {
                        body,
                        edges: Vec::new(),
                    });
                    plan.len() - 1
                }
            };
            for (sub, key) in subs {
                if sub.kind != SubKind::Edge {
                    return Err(invalid("edges", "select edges"));
                }
                let edges = &mut plan[slot].edges;
                if !edges.iter().any(|e| e.edge.0 == sub.index) {
                    edges.push(PlannedEdge {
                        edge: EdgeId(sub.index),
                        set,
                        key: Some(key),
                    });
                }
            }
        }
    }
    if tangent_chain {
        let k = op_kernel(ctx);
        for p in &mut plan {
            let (shape, _) = input_solid(ctx, p.body)?;
            let picked = p.edges.clone();
            for seed in picked {
                let chain =
                    tangent_chain_edges(k, shape, &[seed.edge], CHAIN_ANGLE).map_err(kerr)?;
                for e in chain {
                    if !p.edges.iter().any(|x| x.edge == e) {
                        p.edges.push(PlannedEdge {
                            edge: e,
                            set: seed.set,
                            key: None,
                        });
                    }
                }
            }
        }
    }
    plan.retain(|p| !p.edges.is_empty());
    if plan.is_empty() {
        return Err(invalid("edges", "no edge of the selection is left"));
    }
    Ok(plan)
}

// ---- compute --------------------------------------------------------------------------------

/// `h` without the `Generated` relations from corner vertices to corner-patch faces (SOL-21).
///
/// The naming note's fillet row names corner patches by the role-only rule (§4.2 rule 4:
/// `Corner#0` from the named faces next to it). S20 KH-19's corner patches are instead
/// `Generated` from the corner vertex, which names all N quads of a setback corner alike up
/// to a dedup `Split` index that resolution treats as a hint: after an edit that moves the
/// corner (TNP-27's height edit) the quads' fingerprints alone can't tell them apart
/// (`Ambiguous`). Without the vertex source, each quad is named from the blend and the face it
/// touches, a different pair for each. Applied to setback fillets only: rolling-ball fillets
/// (including KH-19 patches the default chain builds) keep their names (coordinator,
/// 2026-12-03).
fn corners_by_neighbours(
    h: &amg_brep::ShapeHistory,
) -> std::borrow::Cow<'_, amg_brep::ShapeHistory> {
    use amg_brep::{OpRole, Relation};
    let patch = |o: &SubShape| {
        h.roles
            .iter()
            .any(|(s, role)| s == o && *role == OpRole::CornerPatch)
    };
    let from_vertex = |(i, rel): &(amg_brep::InputSub, Relation)| {
        i.sub.kind == SubKind::Vertex
            && matches!(rel, Relation::Generated(outs) if outs.iter().any(patch))
    };
    if !h.entries.iter().any(from_vertex) {
        return std::borrow::Cow::Borrowed(h);
    }
    let mut out = h.clone();
    for (i, rel) in &mut out.entries {
        if i.sub.kind == SubKind::Vertex
            && let Relation::Generated(outs) = rel
        {
            outs.retain(|o| !patch(o));
        }
    }
    out.entries
        .retain(|(_, rel)| !matches!(rel, Relation::Generated(outs) if outs.is_empty()));
    std::borrow::Cow::Owned(out)
}

/// Names a blend result (picked edges by selection key) and records the body change;
/// `setback`: a setback fillet's result, whose corner patches are named by their neighbours.
fn emit(
    ctx: &RecomputeCtx<'_>,
    p: &BodyEdges,
    naming: &BodyNaming,
    r: OpResult,
    setback: bool,
    out: &mut FeatureOutput,
) -> Result<(), FeatureError> {
    let k = op_kernel(ctx);
    let mut b = ctx.naming_builder();
    // Rolling-ball fillets and chamfers keep their names unchanged.
    let history = if setback {
        corners_by_neighbours(&r.history)
    } else {
        std::borrow::Cow::Borrowed(&r.history)
    };
    b.from_history(&[(0, OperandNaming::Named(naming))], &history);
    for e in &p.edges {
        if let Some(key) = e.key {
            b.selection(
                0,
                SubShape {
                    kind: SubKind::Edge,
                    index: e.edge.0,
                },
                key,
            );
        }
    }
    let naming = finish_naming(b, k, &r.shape, out)?;
    out.bodies.push(BodyChange {
        id: p.body,
        change: BodyChangeKind::Modified {
            geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(r.shape)),
            naming: Some(naming),
        },
    });
    Ok(())
}

fn finite_positive(field: &'static str, v: f64) -> Result<f64, FeatureError> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(invalid(field, format!("must be larger than 0, got {v}")))
    }
}

/// The kernel spec of one fillet radius.
fn fillet_spec(ctx: &RecomputeCtx<'_>, r: &FilletRadius) -> Result<FilletSpec, FeatureError> {
    Ok(match r {
        FilletRadius::Constant(e) => {
            FilletSpec::Constant(finite_positive("radius", ctx.eval_length(e)?)?)
        }
        FilletRadius::Chord(e) => FilletSpec::Chord(finite_positive("chord", ctx.eval_length(e)?)?),
        FilletRadius::Variable(v) => {
            let mut law: Vec<(f64, f64)> = Vec::with_capacity(v.len() + 2);
            for s in v {
                let t = ctx.eval_scalar(&s.at)?;
                if !(0.0..=1.0).contains(&t) {
                    return Err(invalid("radius", format!("position {t} is outside 0..1")));
                }
                law.push((t, finite_positive("radius", ctx.eval_length(&s.radius)?)?));
            }
            law.sort_by(|a, b| a.0.total_cmp(&b.0));
            if law.windows(2).any(|w| w[1].0 - w[0].0 <= 1e-9) {
                return Err(invalid("radius", "two radius positions coincide"));
            }
            let (Some(&first), Some(&last)) = (law.first(), law.last()) else {
                return Err(invalid("radius", "a variable radius needs a position"));
            };
            if first.0 > 1e-9 {
                law.insert(0, (0.0, first.1));
            } else {
                law[0].0 = 0.0;
            }
            if last.0 < 1.0 - 1e-9 {
                law.push((1.0, last.1));
            } else if let Some(l) = law.last_mut() {
                l.0 = 1.0;
            }
            FilletSpec::Variable(law)
        }
    })
}

fn set_exprs_fillet(r: &FilletRadius) -> Vec<&Expr> {
    match r {
        FilletRadius::Constant(e) | FilletRadius::Chord(e) => vec![e],
        FilletRadius::Variable(v) => v.iter().flat_map(|s| [&s.at, &s.radius]).collect(),
    }
}

/// Body and B-rep entity inputs are optional (SOL-07): a body consumed by a combine or split
/// off since the reference was made has no producer of its own any more, but its faces live
/// on in the successor body, which DOC-06 resolution finds through body lineage (TNP-23).
pub(crate) fn lineage_optional(dep: &Dependency) -> bool {
    matches!(
        dep,
        Dependency::Body(_) | Dependency::Entity(EntityRef::Topo(_))
    )
}

fn edge_inputs<'a>(refs: impl Iterator<Item = &'a TopoRef>) -> Vec<Dependency> {
    let mut d: Vec<Dependency> = Vec::new();
    for r in refs {
        let b = Dependency::Body(r.body);
        if !d.contains(&b) {
            d.push(b);
        }
        d.push(Dependency::Entity(EntityRef::Topo(r.clone())));
    }
    d
}

impl Feature for Fillet {
    fn inputs(&self) -> Vec<Dependency> {
        edge_inputs(
            self.sets
                .iter()
                .flat_map(|s| &s.edges)
                .chain(self.corner_setbacks().iter().map(|c| &c.vertex)),
        )
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        lineage_optional(dep)
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut v: Vec<&Expr> = self
            .sets
            .iter()
            .flat_map(|s| set_exprs_fillet(&s.radius))
            .collect();
        if let CornerType::Setback { distance, corners } = &self.corner {
            v.extend(distance.iter());
            v.extend(corners.iter().map(|c| &c.distance));
        }
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut v = Vec::new();
        for s in &mut self.sets {
            match &mut s.radius {
                FilletRadius::Constant(e) | FilletRadius::Chord(e) => v.push((e, Dim::LENGTH)),
                FilletRadius::Variable(pts) => {
                    for p in pts {
                        v.push((&mut p.at, Dim::NONE));
                        v.push((&mut p.radius, Dim::LENGTH));
                    }
                }
            }
        }
        if let CornerType::Setback { distance, corners } = &mut self.corner {
            v.extend(distance.iter_mut().map(|e| (e, Dim::LENGTH)));
            v.extend(corners.iter_mut().map(|c| (&mut c.distance, Dim::LENGTH)));
        }
        v
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self
            .sets
            .iter()
            .any(|s| matches!(&s.radius, FilletRadius::Variable(v) if v.is_empty()))
        {
            return Err(invalid("radius", "a variable radius needs a position"));
        }
        if self
            .corner_setbacks()
            .iter()
            .any(|c| c.vertex.kind != TopoKind::Vertex)
        {
            return Err(invalid("corners", "a setback corner must be a vertex"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        self.compute_robust(ctx, &mut None)
    }
}

impl Fillet {
    /// The per-corner setbacks (empty for rolling-ball corners).
    fn corner_setbacks(&self) -> &[CornerSetback] {
        match &self.corner {
            CornerType::Setback { corners, .. } => corners,
            CornerType::RollingBall => &[],
        }
    }

    /// The evaluated setbacks: `None` for rolling-ball corners.
    fn setbacks(&self, ctx: &RecomputeCtx<'_>) -> Result<Option<setback::Evaluated>, FeatureError> {
        let CornerType::Setback { distance, corners } = &self.corner else {
            return Ok(None);
        };
        setback::evaluate(ctx, distance.as_ref(), corners).map(Some)
    }

    /// The kernel spec of every set, in set order.
    fn specs(&self, ctx: &RecomputeCtx<'_>) -> Result<Vec<FilletSpec>, FeatureError> {
        self.sets
            .iter()
            .map(|s| fillet_spec(ctx, &s.radius))
            .collect()
    }

    /// `compute` through the robust chain; a chain failure is also left in `failure` (the
    /// harness reads its diagnosis).
    pub(crate) fn compute_robust(
        &self,
        ctx: &RecomputeCtx<'_>,
        failure: &mut Option<FilletFailure>,
    ) -> Result<FeatureOutput, FeatureError> {
        let specs = self.specs(ctx)?;
        let plan = self.plan(ctx)?;
        let setbacks = self.setbacks(ctx)?;
        let k = op_kernel(ctx);
        let policy = fillet_policy(ctx.mode());
        let deadline = (ctx.mode() == ComputeMode::Preview)
            .then(|| chain::Deadline::arm(ctx.job(), preview_deadline()));
        let mut out = FeatureOutput::default();
        for p in &plan {
            ctx.check_cancelled()?;
            let (shape, naming) = input_solid(ctx, p.body)?;
            let edges: Vec<(EdgeId, FilletSpec)> = p
                .edges
                .iter()
                .map(|e| (e.edge, specs[e.set].clone()))
                .collect();
            let body_setbacks = match &setbacks {
                Some(sb) => Some(setback::for_body(ctx, sb, p, shape, &edges, &mut out)?),
                None => None,
            };
            #[allow(
                clippy::result_large_err,
                reason = "S20's `robust::fillet::fillet` signature; the failure carries its diagnosis"
            )]
            let run = |job: &amg_jobs::JobCtx| match &body_setbacks {
                None => amg_brep::robust::fillet::fillet(
                    k,
                    shape,
                    &edges,
                    &FilletOpts::default(),
                    &policy,
                    &chain::robust_ctx(job),
                ),
                Some(sb) => amg_brep::robust::fillet::setback(
                    k,
                    shape,
                    &edges,
                    &FilletOpts::default(),
                    &policy,
                    &chain::robust_ctx(job),
                    sb,
                ),
            };
            let r = match &deadline {
                Some(d) => run(&d.job()),
                None => with_job(ctx, run),
            };
            match r {
                Ok(done) => {
                    if body_setbacks.is_some() {
                        chain::setback_warnings(&done.report, &mut out);
                    } else {
                        chain::strategy_warnings(&done.report, &mut out);
                    }
                    let setback = body_setbacks.is_some();
                    emit(ctx, p, naming, done.result, setback, &mut out)?;
                }
                Err(f) => {
                    let timed_out = deadline.as_ref().is_some_and(chain::Deadline::fired);
                    let e = chain::failure(ctx, p, &f, timed_out, &mut out);
                    *failure = Some(f);
                    return Err(e);
                }
            }
        }
        Ok(out)
    }

    /// A background job computing the largest workable radius of `edges` (the highlighted
    /// edges of a failed compute, as `TopoRef`s on this feature's input bodies) with `kernel`
    /// (S20 `robust::fillet::max_radius` per edge). Each edge searches up to its set's radius;
    /// an edge outside the plan (OCCT reported a propagated edge) up to the feature's largest.
    ///
    /// # Errors
    /// Resolution and value errors of the feature; [`SolidError::Invalid`] for a pick that is
    /// not an edge of an input body.
    pub fn max_radius_job(
        &self,
        ctx: &RecomputeCtx<'_>,
        kernel: Arc<dyn BrepKernel>,
        edges: &[TopoRef],
    ) -> Result<MaxRadiusJob, FeatureError> {
        let specs = self.specs(ctx)?;
        let plan = self.plan(ctx)?;
        let largest = specs
            .iter()
            .map(chain::requested_radius)
            .fold(0.0, f64::max);
        let mut items = Vec::with_capacity(edges.len());
        for pick in edges {
            let r = ctx.resolve(pick)?;
            if r.kind != TopoKind::Edge {
                return Err(invalid("edges", "select edges"));
            }
            let (shape, _) = input_solid(ctx, r.body)?;
            let edge = EdgeId(r.index);
            let requested = plan
                .iter()
                .filter(|p| p.body == r.body)
                .flat_map(|p| &p.edges)
                .find(|e| e.edge == edge)
                .map_or(largest, |e| chain::requested_radius(&specs[e.set]));
            items.push(chain::MaxRadiusItem {
                pick: pick.clone(),
                body: r.body,
                shape: shape.clone(),
                edge,
                requested,
            });
        }
        Ok(MaxRadiusJob { kernel, items })
    }
}

register_feature!(
    Fillet,
    "solid.fillet",
    version = 2,
    migrate = fillet_migrate
);

/// Migrates a `solid.fillet` record to version 2 (SOL-21): v1's unit `"corner": "Setback"`
/// (which failed `NotYet`) becomes setback corners at their automatic setbacks; everything else
/// is unchanged (`"RollingBall"`, or no `corner`, stays rolling ball).
///
/// # Errors
/// Versions other than 1, or a v1 record that is not an object.
pub fn fillet_migrate(
    from: u32,
    mut raw: serde_json::Value,
) -> Result<serde_json::Value, amg_doc::MigrationError> {
    if from != 1 {
        return Err(amg_doc::MigrationError(format!(
            "no solid.fillet migration from v{from}"
        )));
    }
    let Some(obj) = raw.as_object_mut() else {
        return Err(amg_doc::MigrationError(
            "a v1 solid.fillet record is an object".into(),
        ));
    };
    if obj.get("corner").and_then(serde_json::Value::as_str) == Some("Setback") {
        obj.insert("corner".into(), serde_json::json!({ "Setback": {} }));
    }
    Ok(raw)
}

/// The reference face of a two-distance or distance-angle set, checked against the set's
/// edges on `body`.
fn chamfer_face(
    ctx: &RecomputeCtx<'_>,
    face: &TopoRef,
    body: BodyId,
    shape: &amg_brep::Shape,
    edges: &[EdgeId],
) -> Result<FaceId, FeatureError> {
    let r = ctx.resolve(face)?;
    if r.kind != TopoKind::Face || r.body != body {
        return Err(invalid(
            "face",
            "the reference face must be a face of the chamfered body",
        ));
    }
    let f = FaceId(r.index);
    if let Some(e) = edges.iter().find(|e| !shape.edge_faces(**e).contains(&f)) {
        return Err(invalid(
            "face",
            format!("the reference face does not border edge {}", e.0),
        ));
    }
    Ok(f)
}

impl Feature for Chamfer {
    fn inputs(&self) -> Vec<Dependency> {
        edge_inputs(
            self.sets
                .iter()
                .flat_map(|s| s.edges.iter().chain(s.kind.face())),
        )
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        lineage_optional(dep)
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut v = Vec::new();
        for s in &self.sets {
            match &s.kind {
                ChamferKind::Equal(d) => v.push(d),
                ChamferKind::TwoDistances { d1, d2, .. } => v.extend([d1, d2]),
                ChamferKind::DistanceAngle { d, angle, .. } => v.extend([d, angle]),
            }
        }
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut v = Vec::new();
        for s in &mut self.sets {
            match &mut s.kind {
                ChamferKind::Equal(d) => v.push((d, Dim::LENGTH)),
                ChamferKind::TwoDistances { d1, d2, .. } => {
                    v.push((d1, Dim::LENGTH));
                    v.push((d2, Dim::LENGTH));
                }
                ChamferKind::DistanceAngle { d, angle, .. } => {
                    v.push((d, Dim::LENGTH));
                    v.push((angle, Dim::ANGLE));
                }
            }
        }
        v
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self
            .sets
            .iter()
            .filter_map(|s| s.kind.face())
            .any(|f| f.kind != TopoKind::Face)
        {
            return Err(invalid("face", "the reference must be a face"));
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let plan = self.plan(ctx)?;
        let k = op_kernel(ctx);
        let mut out = FeatureOutput::default();
        for p in &plan {
            ctx.check_cancelled()?;
            let (shape, naming) = input_solid(ctx, p.body)?;
            let mut specs: Vec<Option<ChamferSpec>> = vec![None; self.sets.len()];
            for (i, s) in self.sets.iter().enumerate() {
                let set_edges: Vec<EdgeId> = p
                    .edges
                    .iter()
                    .filter(|e| e.set == i)
                    .map(|e| e.edge)
                    .collect();
                if set_edges.is_empty() {
                    continue;
                }
                specs[i] = Some(match &s.kind {
                    ChamferKind::Equal(d) => {
                        ChamferSpec::Equal(finite_positive("distance", ctx.eval_length(d)?)?)
                    }
                    ChamferKind::TwoDistances { d1, d2, face } => ChamferSpec::TwoDistances {
                        d1: finite_positive("distance", ctx.eval_length(d1)?)?,
                        d2: finite_positive("distance2", ctx.eval_length(d2)?)?,
                        face: chamfer_face(ctx, face, p.body, shape, &set_edges)?,
                    },
                    ChamferKind::DistanceAngle { d, angle, face } => {
                        let a = ctx.eval_angle(angle)?;
                        if !a.is_finite() || a <= 0.0 || a >= std::f64::consts::FRAC_PI_2 {
                            return Err(invalid("angle", "the angle must be between 0° and 90°"));
                        }
                        ChamferSpec::DistanceAngle {
                            d: finite_positive("distance", ctx.eval_length(d)?)?,
                            angle: a,
                            face: chamfer_face(ctx, face, p.body, shape, &set_edges)?,
                        }
                    }
                });
            }
            let edges: Vec<(EdgeId, ChamferSpec)> = p
                .edges
                .iter()
                .filter_map(|e| specs[e.set].clone().map(|s| (e.edge, s)))
                .collect();
            let r = with_job(ctx, |job| k.chamfer(shape, &edges, job))
                .map_err(|e| kernel_failure(ctx, Some(p.body), e, &mut out))?;
            emit(ctx, p, naming, r, false, &mut out)?;
        }
        Ok(out)
    }
}

register_feature!(Chamfer, "solid.chamfer", version = 1);

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::{ComputeMode, Document, FeatureId};

    fn spec(r: &FilletRadius) -> Result<FilletSpec, FeatureError> {
        let doc = Document::new("spec");
        let ctx = RecomputeCtx::new(
            doc.design(),
            doc.evaluated(),
            FeatureId(1),
            doc.design().root(),
            ComputeMode::Full,
        );
        fillet_spec(&ctx, r)
    }

    fn pt(at: &str, r: &str) -> VarRadius {
        VarRadius {
            at: inline(at),
            radius: inline(r),
        }
    }

    #[test]
    fn variable_laws_are_sorted_and_held_at_the_ends() {
        let law = spec(&FilletRadius::Variable(vec![
            pt("0.75", "3 mm"),
            pt("0.25", "2 mm"),
        ]));
        assert_eq!(
            law.unwrap(),
            FilletSpec::Variable(vec![(0.0, 2.0), (0.25, 2.0), (0.75, 3.0), (1.0, 3.0)])
        );
        let one = spec(&FilletRadius::Variable(vec![pt("0.5", "2 mm")])).unwrap();
        assert_eq!(
            one,
            FilletSpec::Variable(vec![(0.0, 2.0), (0.5, 2.0), (1.0, 2.0)])
        );
        let exact = spec(&FilletRadius::Variable(vec![
            pt("0", "2 mm"),
            pt("1", "4 mm"),
        ]));
        assert_eq!(
            exact.unwrap(),
            FilletSpec::Variable(vec![(0.0, 2.0), (1.0, 4.0)])
        );
    }

    #[test]
    fn bad_radii_are_field_errors() {
        for r in [
            FilletRadius::Constant(inline("0 mm")),
            FilletRadius::Chord(inline("-2 mm")),
            FilletRadius::Variable(vec![pt("1.5", "2 mm")]),
            FilletRadius::Variable(Vec::new()),
        ] {
            assert!(
                matches!(spec(&r), Err(FeatureError::InvalidValue { .. })),
                "{r:?}"
            );
        }
        assert_eq!(
            spec(&FilletRadius::Chord(inline("3 mm"))).unwrap(),
            FilletSpec::Chord(3.0)
        );
    }
}
