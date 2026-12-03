//! The recompute engine core (S01 §3, DOC-03): a synchronous pass over a [`Design`] snapshot
//! that produces an [`Evaluated`].
//!
//! # Algorithm
//! The pass walks the timeline in order and keeps a *producer map*: for every body, sketch and
//! construction the cache key of the last healthy feature that wrote it. A feature's
//! [`CacheKey`] chains the keys of the producers of everything it reads (constructive traces),
//! so editing feature *k* changes exactly the keys of the features that transitively read it.
//! Every other node hits the [`GeomCache`]. A feature that reads bodies it can't list declares
//! a scope ([`Feature::context_reads`](crate::Feature::context_reads), DOC-15), and its key
//! also chains the producer of every body in that scope.
//!
//! - Suppressed node: `Health::Suppressed`, writes nothing (a later reader of its outputs gets
//!   `ErrorCause::Upstream`).
//! - Node at or after the marker: `Health::RolledBack`.
//! - A failed node has *no effect*: nothing it computed is applied, so the bodies it would have
//!   modified keep their previous state, and bodies it would have created don't exist. Failures
//!   are not cached.
//! - A node whose input has no producer (failed, suppressed, deleted) gets its own
//!   `Health::Error` with `ErrorCause::Upstream(producer)` without being computed.
//!
//! Cancellation is cooperative ([`JobCtx::checkpoint`] between features, and whatever the
//! features check themselves); outputs of features that finished stay in the cache.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Cancelled, Quantity, Tolerance, Transform};
use amg_jobs::JobCtx;

use crate::assembly::Placements;
use crate::cache::GeomCache;
use crate::eval::{
    BodyGeom, CacheKey, Diagnostic, ErrorCause, EvalBody, Evaluated, Health, NodeEval,
};
use crate::feature::{
    BodyChangeKind, ComputeMode, ContextBodies, Dependency, FeatureError, FeatureOutput,
    RecomputeCtx,
};
use crate::id::{BodyId, ComponentId, ConstructionId, FeatureId, SketchId};
use crate::joints::AsmItem;
use crate::model::{Design, DesignMode};
use crate::naming::{EntityRef, ResolutionRecord};
use crate::param::Expr;
use crate::positions::{CapturePositionFeature, PositionTable};
use crate::timeline::FeatureNode;

/// Version of the cache-key layout and of the geometry payload format. Bump when either
/// changes: every cached output is then invalid.
///
/// v2 (DOC-06): the key hashes the feature id (two features with identical data in one
/// component no longer share an output) and the salt holds `naming::NAMING_VERSION`.
pub const ENGINE_FORMAT_VERSION: u32 = 2;

/// Kernel identity folded into [`engine_salt`].
///
/// TODO(BREP-02): `amg_brep::kernel_version()` (OCCT version + `robust::POLICY_VERSION`).
const KERNEL_VERSION: &str = "stub-kernel-0";

/// The salt every cache key starts with (S01 §3 `ENGINE_SALT`): format version, kernel version
/// and tolerance settings. Changing any of them invalidates every cache entry.
pub fn engine_salt(tol: &Tolerance) -> [u8; 32] {
    let mut h = KeyHasher::new();
    h.bytes(b"amg-doc/engine-salt");
    h.u64(u64::from(ENGINE_FORMAT_VERSION));
    h.bytes(KERNEL_VERSION.as_bytes());
    h.u64(u64::from(crate::naming::NAMING_VERSION));
    h.f64(tol.linear);
    h.f64(tol.angular);
    h.finish().0
}

/// Result of a recompute pass.
#[derive(Clone, Debug)]
pub struct RecomputeResult {
    /// The evaluated state for the design's revision.
    pub evaluated: Evaluated,
    /// Features whose `compute` ran, in timeline order.
    pub computed: Vec<FeatureId>,
    /// Features served from the cache, in timeline order.
    pub cached: Vec<FeatureId>,
}

/// Runs a full pass over `design` in `mode`.
///
/// `job` provides cancellation and progress (`JobCtx::detached()` for synchronous callers).
/// Returns `Err(Cancelled)` when cancelled; features that completed stay in `cache`.
pub fn recompute(
    design: &Design,
    cache: &GeomCache,
    mode: ComputeMode,
    job: &JobCtx,
) -> Result<RecomputeResult, Cancelled> {
    // The active configuration (DOC-10) is applied to a copy; everything below, including the
    // cache keys, sees its parameter values and suppression flags.
    let effective = design.effective();
    Pass::new(&effective, cache, mode, job).run()
}

// ---- key hashing ------------------------------------------------------------------------

/// blake3 with length-prefixed fields, so field boundaries are unambiguous.
struct KeyHasher(blake3::Hasher);

impl KeyHasher {
    fn new() -> KeyHasher {
        KeyHasher(blake3::Hasher::new())
    }

    fn bytes(&mut self, b: &[u8]) {
        self.u64(u64::try_from(b.len()).unwrap_or(u64::MAX));
        self.0.update(b);
    }

    fn u64(&mut self, v: u64) {
        self.0.update(&v.to_le_bytes());
    }

    fn tag(&mut self, t: u8) {
        self.0.update(&[t]);
    }

    /// `f64::to_bits` with `-0.0` normalised to `0.0` (S01 §3 `value_bits`).
    fn f64(&mut self, v: f64) {
        // -0.0 + 0.0 == +0.0; every other value is unchanged.
        self.0.update(&(v + 0.0).to_bits().to_le_bytes());
    }

    fn key(&mut self, k: &CacheKey) {
        self.0.update(&k.0);
    }

    fn finish(&self) -> CacheKey {
        CacheKey(*self.0.finalize().as_bytes())
    }
}

// ---- the pass ---------------------------------------------------------------------------

fn diag(message: impl Into<String>, cause: Option<ErrorCause>) -> Diagnostic {
    Diagnostic {
        message: message.into(),
        cause,
        entities: Vec::new(),
    }
}

/// Mutable state of one pass.
struct Pass<'a> {
    design: &'a Design,
    cache: &'a GeomCache,
    mode: ComputeMode,
    job: &'a JobCtx,
    salt: [u8; 32],
    out: Evaluated,
    /// Key of the last healthy writer of each body / sketch / construction.
    body_key: BTreeMap<BodyId, CacheKey>,
    sketch_key: BTreeMap<SketchId, CacheKey>,
    construction_key: BTreeMap<ConstructionId, CacheKey>,
    /// Key of every healthy executed feature (for `Dependency::Feature`).
    feature_key: BTreeMap<FeatureId, CacheKey>,
    computed: Vec<FeatureId>,
    cached: Vec<FeatureId>,
    /// Base transforms overridden by the capture nodes passed so far (ASM-13).
    positions: PositionTable,
}

impl<'a> Pass<'a> {
    fn new(
        design: &'a Design,
        cache: &'a GeomCache,
        mode: ComputeMode,
        job: &'a JobCtx,
    ) -> Pass<'a> {
        Pass {
            design,
            cache,
            mode,
            job,
            salt: engine_salt(&design.meta().tolerance),
            out: Evaluated::new(design.revision()),
            body_key: BTreeMap::new(),
            sketch_key: BTreeMap::new(),
            construction_key: BTreeMap::new(),
            feature_key: BTreeMap::new(),
            computed: Vec::new(),
            cached: Vec::new(),
            positions: PositionTable::default(),
        }
    }

    fn run(mut self) -> Result<RecomputeResult, Cancelled> {
        self.seed_direct();
        let tl = self.design.timeline();
        let n = tl.len();
        let marker = tl.marker();
        for (i, node) in tl.nodes().enumerate() {
            self.job.checkpoint()?;
            #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
            let (lo, hi) = (i as f32 / n.max(1) as f32, (i + 1) as f32 / n.max(1) as f32);
            let name = node.name.as_deref().unwrap_or_else(|| node.feature.kind());
            self.job.progress_msg(lo, name);
            if i >= marker {
                self.set(node.id, Health::RolledBack, None, Default::default(), None);
            } else if node.suppressed {
                self.set(node.id, Health::Suppressed, None, Default::default(), None);
            } else {
                let sub = self.job.sub(lo, hi);
                self.node(node, &sub)?;
                if let Some(c) = node.feature.downcast_ref::<CapturePositionFeature>() {
                    self.positions.apply(c, self.design);
                }
            }
        }
        // Assembly stage (S06 note §7): the seeds (pending over captured over base; the running
        // table now holds the captured layer at the marker) solved by the joint solver.
        self.assembly_stage();
        for (id, key) in &self.body_key {
            if self.out.body(*id).is_some() {
                self.out.set_body_key(*id, *key);
            }
        }
        self.job.progress(1.0);
        Ok(RecomputeResult {
            evaluated: self.out,
            computed: self.computed,
            cached: self.cached,
        })
    }

    /// The assembly stage: collects the assembly items of the computed nodes in timeline order,
    /// solves (or reuses the solution of an unchanged key) and turns the findings into node
    /// warnings.
    fn assembly_stage(&mut self) {
        let tl = self.design.timeline();
        let items: Vec<(FeatureId, ComponentId, AsmItem)> = tl
            .nodes()
            .take(tl.marker())
            .filter_map(|n| {
                self.out
                    .asm_item(n.id)
                    .map(|i| (n.id, n.context, i.clone()))
            })
            .collect();
        if items.is_empty() {
            self.out
                .set_placements(Arc::new(Placements::seeded(self.design, &self.positions)));
            return;
        }
        let stage = crate::joints::run_stage(self.design, &self.positions, &items, self.cache);
        self.out.set_placements(stage.placements);
        for d in &stage.solution.diagnostics {
            if d.issue.is_warning() {
                self.out
                    .add_node_warning(d.feature, diag(d.issue.message(), None));
            }
        }
        self.out.set_asm_solution(Some(stage.solution));
    }

    /// In direct mode the baked bodies are the starting state (DOC-08): they are present before
    /// any feature runs. Their producer key hashes the blob path, which is unique per baked
    /// geometry (`Design::enter_direct_mode` allocates a fresh one for every change).
    fn seed_direct(&mut self) {
        if self.design.meta().mode != DesignMode::Direct {
            return;
        }
        for (id, baked) in self.design.baked_bodies() {
            let Some(geom) = &baked.geom else { continue };
            self.out.set_body(
                id,
                Arc::new(EvalBody {
                    component: baked.component,
                    geom: geom.clone(),
                    naming: None,
                }),
            );
            let mut h = KeyHasher::new();
            h.0.update(&self.salt);
            h.bytes(b"baked");
            h.u64(id.origin.0);
            h.u64(u64::from(id.slot));
            h.bytes(baked.blob.0.as_bytes());
            self.body_key.insert(id, h.finish());
        }
    }

    fn set(
        &mut self,
        id: FeatureId,
        health: Health,
        key: Option<CacheKey>,
        duration: std::time::Duration,
        resolutions: Option<Arc<[ResolutionRecord]>>,
    ) {
        self.out.set_node(
            id,
            NodeEval {
                health,
                key,
                duration,
                resolutions: resolutions.unwrap_or_else(|| Arc::new([])),
            },
        );
    }

    fn fail(&mut self, id: FeatureId, key: Option<CacheKey>, d: Diagnostic) {
        self.set(id, Health::Error(d), key, Default::default(), None);
    }

    /// Evaluates one live node: key, cache lookup or compute, apply.
    fn node(&mut self, node: &FeatureNode, job: &JobCtx) -> Result<(), Cancelled> {
        let key = match self.node_key(node) {
            Ok(k) => k,
            Err(d) => {
                self.fail(node.id, None, d);
                return Ok(());
            }
        };
        let (output, resolutions, duration, hit) = if let Some((o, r)) = self.cache.get_with(&key) {
            (o, r, std::time::Duration::ZERO, true)
        } else {
            let started = Instant::now();
            let (result, records, warnings, highlights) = {
                let mut ctx =
                    RecomputeCtx::new(self.design, &self.out, node.id, node.context, self.mode)
                        .with_job(job)
                        .with_positions(&self.positions);
                let result = node.feature.compute(&mut ctx);
                let (records, warnings) = ctx.take_resolutions();
                (result, records, warnings, ctx.take_highlights())
            };
            let duration = started.elapsed();
            let resolutions: Arc<[ResolutionRecord]> = records.into();
            let mut output = match result {
                Ok(o) => o,
                Err(FeatureError::Cancelled) => return Err(Cancelled),
                Err(e) => {
                    let mut d = error_diag(&e);
                    d.entities.extend(highlights);
                    self.set(
                        node.id,
                        Health::Error(d),
                        Some(key),
                        duration,
                        Some(resolutions),
                    );
                    return Ok(());
                }
            };
            // Resolution warnings are part of the output, so they survive the cache (S01 §4).
            output.warnings.extend(warnings);
            if let Err(d) = self.check_output(node, &output) {
                self.fail(node.id, Some(key), d);
                return Ok(());
            }
            let output = Arc::new(output);
            self.cache
                .insert_with(key, Arc::clone(&output), Arc::clone(&resolutions));
            (output, resolutions, duration, false)
        };
        if hit {
            self.cached.push(node.id);
        } else {
            self.computed.push(node.id);
        }
        self.apply(node, key, &output);
        let health = if output.warnings.is_empty() {
            Health::Ok
        } else {
            Health::Warning(output.warnings.clone())
        };
        self.set(node.id, health, Some(key), duration, Some(resolutions));
        Ok(())
    }

    /// Engine-level sanity checks of a fresh output (cached outputs passed them already).
    fn check_output(&self, node: &FeatureNode, out: &FeatureOutput) -> Result<(), Diagnostic> {
        let bad = |m: String| Err(diag(m, None));
        for c in &out.bodies {
            match &c.change {
                BodyChangeKind::Created { .. } => {
                    // A base feature adopts baked bodies that keep their original ids.
                    if c.id.origin != node.id && self.design.baked(c.id).is_none() {
                        return bad(format!(
                            "feature created {:?}, which belongs to another feature",
                            c.id
                        ));
                    }
                }
                BodyChangeKind::CreatedFrom { derived_from, .. } => {
                    if c.id.origin != node.id {
                        return bad(format!(
                            "feature created {:?}, which belongs to another feature",
                            c.id
                        ));
                    }
                    if self.out.body(*derived_from).is_none() {
                        return bad(format!(
                            "feature split {:?} off {derived_from:?}, which does not exist",
                            c.id
                        ));
                    }
                }
                BodyChangeKind::Consumed { into } => {
                    if self.out.body(c.id).is_none() {
                        return bad(format!("feature consumed {:?}, which does not exist", c.id));
                    }
                    let into_exists =
                        self.out.body(*into).is_some() || out.bodies.iter().any(|b| b.id == *into);
                    if !into_exists || *into == c.id {
                        return bad(format!(
                            "feature consumed {:?} into {into:?}, which does not exist",
                            c.id
                        ));
                    }
                }
                BodyChangeKind::Modified { .. } | BodyChangeKind::Deleted => {
                    if self.out.body(c.id).is_none() {
                        return bad(format!("feature changed {:?}, which does not exist", c.id));
                    }
                }
                BodyChangeKind::Moved { component, .. } => {
                    if self.out.body(c.id).is_none() {
                        return bad(format!("feature moved {:?}, which does not exist", c.id));
                    }
                    if self.design.component(*component).is_none() {
                        return bad(format!(
                            "feature moved {:?} into component {component}, which does not exist",
                            c.id
                        ));
                    }
                }
            }
        }
        if out.sketch.is_some() && out.construction.is_some() {
            return bad("a feature can't produce both a sketch and construction geometry".into());
        }
        Ok(())
    }

    /// Writes an output into the evaluated state and the producer map.
    fn apply(&mut self, node: &FeatureNode, key: CacheKey, out: &FeatureOutput) {
        for c in &out.bodies {
            match &c.change {
                BodyChangeKind::Created { geom, naming } => {
                    self.put_body(c.id, node, geom, naming.as_ref(), false);
                    self.body_key.insert(c.id, key);
                }
                BodyChangeKind::Modified { geom, naming } => {
                    self.put_body(c.id, node, geom, naming.as_ref(), true);
                    self.body_key.insert(c.id, key);
                }
                BodyChangeKind::CreatedFrom {
                    geom,
                    naming,
                    derived_from,
                } => {
                    // A piece split off a body stays in that body's component (S04 SOL-24: a
                    // cut in an assembly context splits a body of a sub-component).
                    let component = self.out.body(*derived_from).map(|b| b.component);
                    self.put_body_in(c.id, node, geom, naming.as_ref(), false, component);
                    self.body_key.insert(c.id, key);
                    self.out.add_successor(*derived_from, c.id, true);
                }
                BodyChangeKind::Deleted => {
                    self.out.remove_body(c.id);
                    self.body_key.remove(&c.id);
                }
                BodyChangeKind::Consumed { into } => {
                    self.out.remove_body(c.id);
                    self.body_key.remove(&c.id);
                    self.out.add_successor(c.id, *into, false);
                }
                BodyChangeKind::Moved {
                    component,
                    geom,
                    naming,
                } => {
                    self.out.set_body(
                        c.id,
                        Arc::new(EvalBody {
                            component: *component,
                            geom: geom.clone(),
                            naming: naming.as_ref().map(|n| Arc::new(n.clone())),
                        }),
                    );
                    self.body_key.insert(c.id, key);
                }
            }
        }
        if let Some(s) = &out.sketch {
            let id = SketchId(node.id);
            self.out.set_sketch(id, Arc::clone(s));
            self.sketch_key.insert(id, key);
        }
        if let Some(g) = out.construction {
            let id = ConstructionId(node.id);
            self.out.set_construction(id, g);
            self.construction_key.insert(id, key);
        }
        if let Some(item) = &out.assembly {
            self.out.set_asm_item(node.id, node.context, item.clone());
        }
        self.feature_key.insert(node.id, key);
    }

    fn put_body(
        &mut self,
        id: BodyId,
        node: &FeatureNode,
        geom: &BodyGeom,
        naming: Option<&crate::naming::BodyNaming>,
        keep_component: bool,
    ) {
        self.put_body_in(id, node, geom, naming, keep_component, None);
    }

    /// [`put_body`](Self::put_body) with a fallback component (before the node's context).
    fn put_body_in(
        &mut self,
        id: BodyId,
        node: &FeatureNode,
        geom: &BodyGeom,
        naming: Option<&crate::naming::BodyNaming>,
        keep_component: bool,
        fallback: Option<ComponentId>,
    ) {
        let component = keep_component
            .then(|| self.out.body(id).map(|b| b.component))
            .flatten()
            .or_else(|| self.design.baked(id).map(|b| b.component))
            .or(fallback)
            .unwrap_or(node.context);
        self.out.set_body(
            id,
            Arc::new(EvalBody {
                component,
                geom: geom.clone(),
                naming: naming.map(|n| Arc::new(n.clone())),
            }),
        );
    }

    // ---- keys ---------------------------------------------------------------------------

    /// The cache key of `node`, or why it can't have one (missing input, bad expression).
    fn node_key(&self, node: &FeatureNode) -> Result<CacheKey, Diagnostic> {
        let f = &node.feature;
        let mut h = KeyHasher::new();
        h.0.update(&self.salt);
        // The feature id (v2): outputs carry ids derived from it (`BodyId { origin }`), so two
        // features with identical data must not share an output (S05 INS-10 finding).
        h.u64(node.id.0);
        h.bytes(f.kind().as_bytes());
        h.u64(u64::from(f.version()));
        let json = f
            .to_json()
            .and_then(|v| serde_json::to_vec(&v))
            .map_err(|e| diag(format!("feature data can't be serialized: {e}"), None))?;
        h.bytes(&json);

        let exprs = f.exprs();
        h.u64(u64::try_from(exprs.len()).unwrap_or(u64::MAX));
        for e in exprs {
            let q = self.expr_value(e)?;
            match e {
                Expr::Param(_) => h.tag(0),
                Expr::Inline(src) => {
                    h.tag(1);
                    h.bytes(src.as_str().as_bytes());
                }
            }
            h.f64(q.value);
            let d = q.dim;
            for x in [d.length, d.mass, d.time, d.temperature, d.angle] {
                h.0.update(&x.to_le_bytes());
            }
        }

        if let Some(c) = f.downcast_ref::<CapturePositionFeature>() {
            // Captured entries whose target is gone are ignored with a warning, so the
            // existence of the targets is part of the key.
            h.tag(7);
            for o in c.missing_occurrences(self.design) {
                h.u64(o.0);
            }
            h.tag(8);
            for j in c.missing_joints(self.design) {
                h.u64(j.0);
            }
        }

        let inputs = f.inputs();
        h.u64(u64::try_from(inputs.len()).unwrap_or(u64::MAX));
        for dep in &inputs {
            if let Err(d) = self.hash_input(&mut h, dep) {
                if !f.input_is_optional(dep) {
                    return Err(d);
                }
                self.hash_missing_input(&mut h);
            }
        }

        // Only declaring features hash this section, so every other key keeps its layout.
        if let Some(scope) = f.context_reads() {
            self.hash_context_bodies(&mut h, scope, node.context);
        }

        // Only features that read bodies of other components hash this, so every other key
        // keeps its layout.
        self.hash_foreign_placements(&mut h, &inputs, node.context);

        // Only features that declare an output revision hash it, so every other key keeps its
        // layout (S12 IO-20).
        let rev = f.output_revision();
        if rev != 0 {
            h.tag(0xfa);
            h.u64(u64::from(rev));
        }

        h.u64(node.context.0);
        h.tag(match self.mode {
            ComputeMode::Full => 0,
            ComputeMode::Preview => 1,
        });
        Ok(h.finish())
    }

    fn expr_value(&self, e: &Expr) -> Result<Quantity, Diagnostic> {
        let params = self.design.params();
        let q = match e {
            Expr::Param(id) => params.value(*id).ok_or_else(|| {
                diag(
                    format!("parameter {id} does not exist"),
                    Some(ErrorCause::Expr(*id)),
                )
            })?,
            Expr::Inline(src) => params
                .try_eval(src.as_str(), None, &self.design.meta().default_units)
                .map_err(|e| diag(e.to_string(), None))?,
        };
        if q.value.is_finite() {
            Ok(q)
        } else {
            let cause = match e {
                Expr::Param(id) => Some(ErrorCause::Expr(*id)),
                Expr::Inline(_) => None,
            };
            Err(diag("expression value is not finite", cause))
        }
    }

    fn hash_input(&self, h: &mut KeyHasher, dep: &Dependency) -> Result<(), Diagnostic> {
        match dep {
            Dependency::Body(b) => {
                h.tag(1);
                h.key(self.producer_of_body(*b)?);
            }
            Dependency::Entity(e) => {
                h.tag(2);
                match self.producer_of_entity(e)? {
                    Some(k) => h.key(k),
                    // The origin has no producer: its item is the whole input.
                    None => h.tag(origin_tag(e)),
                }
            }
            Dependency::Sketch(s) => {
                h.tag(3);
                h.key(self.sketch_key.get(s).ok_or_else(|| self.upstream(s.0))?);
            }
            Dependency::Construction(c) => {
                h.tag(4);
                h.key(
                    self.construction_key
                        .get(c)
                        .ok_or_else(|| self.upstream(c.0))?,
                );
            }
            Dependency::Feature(f) => {
                h.tag(5);
                h.key(self.feature_key.get(f).ok_or_else(|| self.upstream(*f))?);
            }
            Dependency::Occurrence(_) => h.tag(6),
        }
        for o in dep.occurrences() {
            let occ = self
                .design
                .occurrence(o)
                .ok_or_else(|| diag(format!("occurrence {o} does not exist"), None))?;
            h.u64(o.0);
            // The captured position at this node, never the pending one (ASM-13).
            let t = self.positions.get(o).unwrap_or(occ.transform);
            for x in t.to_cols_array() {
                h.f64(x);
            }
        }
        Ok(())
    }

    /// Marks an optional input whose producer didn't deliver. The feature may still find the
    /// entity elsewhere (body lineage), so the key then covers the whole input state.
    fn hash_missing_input(&self, h: &mut KeyHasher) {
        h.tag(0xff);
        for (id, key) in &self.body_key {
            h.u64(id.origin.0);
            h.u64(u64::from(id.slot));
            h.key(key);
        }
        h.tag(0xfe);
        for (id, key) in &self.sketch_key {
            h.u64(id.0.0);
            h.key(key);
        }
        h.tag(0xfd);
        for (id, key) in &self.construction_key {
            h.u64(id.0.0);
            h.key(key);
        }
    }

    /// The bodies of `scope` as they are before the node (DOC-15): which they are, and each
    /// one's component and producer key.
    fn hash_context_bodies(&self, h: &mut KeyHasher, scope: ContextBodies, context: ComponentId) {
        let only = match scope {
            ContextBodies::Context => Some(context),
            ContextBodies::Component(c) => Some(c),
            ContextBodies::All => None,
        };
        let bodies: Vec<(BodyId, ComponentId, &CacheKey)> = self
            .body_key
            .iter()
            .filter_map(|(id, key)| Some((*id, self.out.body(*id)?.component, key)))
            .filter(|(_, component, _)| only.is_none_or(|c| c == *component))
            .collect();
        h.tag(0xfc);
        match only {
            Some(c) => {
                h.tag(0);
                h.u64(c.0);
            }
            None => h.tag(1),
        }
        h.u64(u64::try_from(bodies.len()).unwrap_or(u64::MAX));
        for (id, component, key) in bodies {
            h.u64(id.origin.0);
            h.u64(u64::from(id.slot));
            h.u64(component.0);
            h.key(key);
        }
    }

    /// A feature that reads a body of another component (S04 SOL-24: a body operation in an
    /// assembly context) sees it through the placements between its context and that
    /// component, so every occurrence on the root paths of both is part of its key, at its
    /// captured position (never the pending one).
    fn hash_foreign_placements(
        &self,
        h: &mut KeyHasher,
        inputs: &[Dependency],
        context: ComponentId,
    ) {
        let mut foreign: Vec<ComponentId> = inputs
            .iter()
            .filter_map(|d| match d {
                Dependency::Body(b) => self.out.body(*b).map(|b| b.component),
                _ => None,
            })
            .filter(|c| *c != context)
            .collect();
        if foreign.is_empty() {
            return;
        }
        foreign.sort_unstable();
        foreign.dedup();
        h.tag(0xfb);
        for c in std::iter::once(context).chain(foreign) {
            h.u64(c.0);
            for path in self.design.occurrence_paths(c) {
                h.u64(u64::try_from(path.len()).unwrap_or(u64::MAX));
                for o in path {
                    h.u64(o.0);
                    let t = self
                        .positions
                        .get(o)
                        .or_else(|| self.design.occurrence(o).map(|occ| occ.transform))
                        .unwrap_or(Transform::IDENTITY);
                    for x in t.to_cols_array() {
                        h.f64(x);
                    }
                }
            }
        }
    }

    fn producer_of_body(&self, b: BodyId) -> Result<&CacheKey, Diagnostic> {
        self.body_key.get(&b).ok_or_else(|| self.upstream(b.origin))
    }

    /// The cache key of the entity's producer (`None` for the origin, which has none).
    fn producer_of_entity(&self, e: &EntityRef) -> Result<Option<&CacheKey>, Diagnostic> {
        match e {
            EntityRef::Body(b) => self.producer_of_body(*b).map(Some),
            EntityRef::Topo(t) => self.producer_of_body(t.body).map(Some),
            EntityRef::SketchCurve { sketch, .. }
            | EntityRef::SketchPoint { sketch, .. }
            | EntityRef::Profile { sketch, .. } => self
                .sketch_key
                .get(sketch)
                .map(Some)
                .ok_or_else(|| self.upstream(sketch.0)),
            EntityRef::Construction(c) => self
                .construction_key
                .get(c)
                .map(Some)
                .ok_or_else(|| self.upstream(c.0)),
            EntityRef::Origin(_) => Ok(None),
            EntityRef::InContext { target, .. } => self.producer_of_entity(target),
        }
    }

    /// Error for an input whose producer didn't deliver, saying why.
    fn upstream(&self, producer: FeatureId) -> Diagnostic {
        let why = match self.out.node(producer).map(|n| &n.health) {
            Some(Health::Error(_)) => "failed",
            Some(Health::Suppressed) => "is suppressed",
            Some(Health::RolledBack) => "is rolled back",
            Some(_) => "did not produce it",
            None if self.design.timeline().contains(producer) => "comes later in the timeline",
            None => "no longer exists",
        };
        diag(
            format!("an input is not available: {producer} {why}"),
            Some(ErrorCause::Upstream(producer)),
        )
    }
}

/// Cache-key tag of the origin entity at the end of an in-context chain (`0` if none).
fn origin_tag(e: &EntityRef) -> u8 {
    match e {
        EntityRef::Origin(o) => 1 + *o as u8,
        EntityRef::InContext { target, .. } => origin_tag(target),
        _ => 0,
    }
}

/// Maps a feature's error to the node diagnostic.
fn error_diag(e: &FeatureError) -> Diagnostic {
    let cause = match e {
        FeatureError::Resolve(r) => Some(ErrorCause::Resolve(r.clone())),
        FeatureError::UnknownKind { kind, .. } => Some(ErrorCause::UnknownKind(kind.clone())),
        FeatureError::MissingInput(d) => d.producer().map(ErrorCause::Upstream),
        _ => None,
    };
    diag(e.to_string(), cause)
}
