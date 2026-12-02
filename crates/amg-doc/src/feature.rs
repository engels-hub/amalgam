//! Timeline features (S01 §2): the [`Feature`] trait, [`FeatureBox`], dependencies, outputs.
//!
//! A feature type is a plain `Serialize + Deserialize + Clone` struct that implements
//! [`Feature`] by hand and is registered with [`register_feature!`](crate::register_feature),
//! which supplies the [`FeatureMeta`] half (kind, schema version, JSON, cloning).
//!
//! On disk a feature is `{"kind": "...", "v": N, "data": {...}}`. Loading goes through the
//! [registry](crate::registry): a known kind is migrated to the current version and
//! deserialized; a kind this build doesn't know, or a newer version of a known kind, becomes an
//! [`UnknownFeature`] that keeps the raw data and saves it back unchanged.
//!
//! Feature structs must not contain hash maps (use `BTreeMap`) so their JSON is deterministic.
//! Non-finite floats can't be saved (JSON has no NaN); the design rejects a feature whose JSON
//! doesn't round-trip (see [`Design::add_feature`](crate::Design::add_feature)).

use std::any::Any;
use std::fmt;
use std::sync::{Arc, Mutex};

use amg_core::{Dimension, Quantity, Tolerance, Transform};
use amg_jobs::JobCtx;
use serde::de::Error as _;
use serde::ser::Error as _;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::eval::{BodyGeom, ConstructionGeom, Diagnostic, Evaluated};
use crate::expr::ExprError;
use crate::id::{BodyId, ComponentId, ConstructionId, FeatureId, OccurrenceId, SketchId};
use crate::model::Design;
use crate::naming::{
    BodyNaming, EntityRef, KernelGeom, NamingBuilder, NamingView, ResolutionRecord, ResolveError,
    Resolved, SetPolicy, TopoRef,
};
use crate::param::Expr;
use crate::positions::PositionTable;
use crate::registry::registry;
use crate::stub::SketchGeom;

/// The registration half of a feature type, implemented by
/// [`register_feature!`](crate::register_feature). Don't implement it by hand.
pub trait FeatureMeta {
    /// Registered kind, e.g. `"solid.extrude"`. Stable forever; used in files.
    ///
    /// `&str` rather than `&'static str` so [`UnknownFeature`] can report the kind it read.
    fn kind(&self) -> &str;
    /// Schema version of this kind's `data` (the registered current version).
    fn version(&self) -> u32;
    /// The feature's `data` as JSON (`serde_json` of `Self`).
    fn to_json(&self) -> Result<serde_json::Value, serde_json::Error>;
    /// For downcasting to the concrete type.
    fn as_any(&self) -> &dyn Any;
    /// A copy behind a new `Arc` (editing replaces the node's `Arc`, S01 §2).
    fn clone_arc(&self) -> Arc<dyn Feature>;
}

/// One timeline feature. Immutable once in a design; an edit replaces the whole value.
///
/// Parameter expressions (`exprs` / `exprs_mut`) join this trait with DOC-04 as defaulted
/// methods, and the engine-facing context grows with DOC-03.
pub trait Feature: FeatureMeta + Send + Sync + fmt::Debug + Any {
    /// Everything this feature reads. Every producing feature must come earlier in the
    /// timeline (ordering rule, S01 §2).
    fn inputs(&self) -> Vec<Dependency>;

    /// True if the feature can compute without `dep` (one of its [`inputs`](Feature::inputs)):
    /// the engine then runs [`compute`](Feature::compute) even when the producer of `dep`
    /// failed, is suppressed or rolled back, or was deleted, and the feature copes with the
    /// missing input itself (a sketch's projection sources, S03 SK-09). The ordering rule still
    /// holds for a producer that exists. The default is `false` for every input.
    fn input_is_optional(&self, _dep: &Dependency) -> bool {
        false
    }

    /// The bodies this feature reads **besides** its [`inputs`](Feature::inputs), when it can't
    /// list them: it searches the evaluated state (extrude "All", S04 SOL-02), or learns them
    /// from another feature (a feature pattern's seeds, SOL-08). The engine folds the state,
    /// just before this feature, of every body in the scope into the cache key (DOC-15), so
    /// adding, changing, moving or removing one of them recomputes the feature. A feature that
    /// reads bodies through [`RecomputeCtx::before`] without listing them in `inputs` must
    /// declare them here, or its cached output goes stale.
    ///
    /// This only affects the cache key: it adds no ordering constraint and no missing-input
    /// error (a producer that failed or is suppressed just leaves its body as it was, or
    /// absent). Declare the narrowest scope that is correct: every change to a body in it is a
    /// cache miss. The default is `None`: the feature reads no bodies but its inputs.
    fn context_reads(&self) -> Option<ContextBodies> {
        None
    }

    /// Every parameter expression this feature uses (S01 §5). The recompute engine (DOC-03)
    /// hashes their values into the cache key, and DOC-05 uses it to refuse deleting a
    /// parameter that a feature still reads, so a feature must list all of its `Expr` fields.
    fn exprs(&self) -> Vec<&Expr> {
        Vec::new()
    }

    /// The same fields as [`exprs`](Feature::exprs), mutable and with the dimension each one
    /// must have. When a feature enters a design or is edited, the command layer turns every
    /// [`Expr::Inline`] into a model parameter `d<n>` owned by the feature and rewrites the field
    /// to [`Expr::Param`] (S01 §5). Features with fixed-dimension fields override it; the default
    /// has none.
    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        Vec::new()
    }

    /// Revision of what [`compute`](Feature::compute) makes from unchanged data, folded into
    /// the cache key only (never stored). A feature kind bumps it when a newer build computes a
    /// different output from the same data (S12 IO-20: imported bodies gained their naming),
    /// so outputs cached by an older build, also those in a saved file's `cache/`, are computed
    /// again. The default 0 adds nothing to the key, so every other key keeps its layout.
    fn output_revision(&self) -> u32 {
        0
    }

    /// Checks field values (finite, in range). Called before a feature enters a design and
    /// when a design is loaded, so an invalid feature is never stored.
    fn validate(&self) -> Result<(), FeatureError> {
        Ok(())
    }

    /// Computes the outputs from the state just before this feature.
    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError>;
}

/// Shared handle to a feature; serializes through the registry as `{"kind", "v", "data"}`.
#[derive(Clone)]
pub struct FeatureBox(pub Arc<dyn Feature>);

impl FeatureBox {
    /// Boxes a registered feature.
    pub fn new<F: Feature>(feature: F) -> FeatureBox {
        FeatureBox(Arc::new(feature))
    }

    /// The feature.
    pub fn get(&self) -> &dyn Feature {
        &*self.0
    }

    /// Registered kind.
    pub fn kind(&self) -> &str {
        self.0.kind()
    }

    /// Schema version of the data.
    pub fn version(&self) -> u32 {
        self.0.version()
    }

    /// The concrete feature, if it is a `T`.
    pub fn downcast_ref<T: Feature>(&self) -> Option<&T> {
        self.0.as_any().downcast_ref::<T>()
    }

    /// The preserved raw data, if this kind (or version) is unknown to this build.
    pub fn as_unknown(&self) -> Option<&UnknownFeature> {
        self.downcast_ref::<UnknownFeature>()
    }

    /// True if this is an [`UnknownFeature`].
    pub fn is_unknown(&self) -> bool {
        self.as_unknown().is_some()
    }

    /// Builds a feature from its file parts through the registry.
    ///
    /// - Unknown kind, or `version` newer than registered → [`UnknownFeature`] (data kept).
    /// - Older `version` → the registration's `migrate` runs first.
    /// - Data that doesn't deserialize, or a failed migration → error.
    pub fn from_parts(
        kind: &str,
        version: u32,
        data: serde_json::Value,
    ) -> Result<FeatureBox, FeatureDataError> {
        let unknown = || {
            FeatureBox::new(UnknownFeature {
                kind: kind.to_owned(),
                version,
                raw: data.clone(),
            })
        };
        let Some(reg) = registry().get(kind) else {
            return Ok(unknown());
        };
        if version > reg.version {
            return Ok(unknown());
        }
        let data = if version < reg.version {
            (reg.migrate)(version, data.clone()).map_err(|e| FeatureDataError::Migration {
                kind: kind.to_owned(),
                from: version,
                to: reg.version,
                msg: e.0,
            })?
        } else {
            data.clone()
        };
        let feature = (reg.deserialize)(data).map_err(|e| FeatureDataError::Invalid {
            kind: kind.to_owned(),
            version: reg.version,
            msg: e.to_string(),
        })?;
        debug_assert_eq!(
            feature.kind(),
            kind,
            "register_feature! keeps kinds consistent"
        );
        Ok(FeatureBox(feature))
    }
}

impl std::ops::Deref for FeatureBox {
    type Target = dyn Feature;
    fn deref(&self) -> &dyn Feature {
        &*self.0
    }
}

impl fmt::Debug for FeatureBox {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&*self.0, f)
    }
}

impl PartialEq for FeatureBox {
    /// Same kind, version and JSON data (or the same allocation).
    fn eq(&self, other: &FeatureBox) -> bool {
        if Arc::ptr_eq(&self.0, &other.0) {
            return true;
        }
        self.kind() == other.kind()
            && self.version() == other.version()
            && matches!((self.0.to_json(), other.0.to_json()), (Ok(a), Ok(b)) if a == b)
    }
}

/// Wire form of a feature: `{"kind", "v", "data"}` (the same three fields appear inline in a
/// timeline node).
#[derive(Serialize)]
struct WireOut<'a> {
    kind: &'a str,
    v: u32,
    data: serde_json::Value,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WireIn {
    kind: String,
    v: u32,
    data: serde_json::Value,
}

impl Serialize for FeatureBox {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        let data = self.0.to_json().map_err(S::Error::custom)?;
        WireOut {
            kind: self.kind(),
            v: self.version(),
            data,
        }
        .serialize(s)
    }
}

impl<'de> Deserialize<'de> for FeatureBox {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<FeatureBox, D::Error> {
        let w = WireIn::deserialize(d)?;
        FeatureBox::from_parts(&w.kind, w.v, w.data).map_err(D::Error::custom)
    }
}

/// Why a feature's file data could not be turned into a feature.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum FeatureDataError {
    /// The data doesn't match the registered type.
    #[error("invalid data for feature `{kind}` v{version}: {msg}")]
    Invalid {
        /// Feature kind.
        kind: String,
        /// Schema version the data was read as.
        version: u32,
        /// serde's message.
        msg: String,
    },
    /// A per-kind migration step failed.
    #[error("migrating feature `{kind}` v{from}→v{to} failed: {msg}")]
    Migration {
        /// Feature kind.
        kind: String,
        /// Version in the file.
        from: u32,
        /// Current version.
        to: u32,
        /// The migration's message.
        msg: String,
    },
}

impl amg_core::Diagnostic for FeatureDataError {}

/// Error of a document or per-feature migration step (S01 §8).
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("migration failed: {0}")]
pub struct MigrationError(pub String);

/// A feature whose kind (or schema version) this build doesn't know. Keeps the raw data so the
/// file saves back unchanged; recompute gives it `Health::Error(UnknownKind)` (DOC-03).
///
/// Its dependencies are unknown, so it can't be moved (see `Timeline::valid_move_range`).
/// Only loading creates one; the design refuses to add or edit unknown features.
#[derive(Clone, Debug, PartialEq)]
pub struct UnknownFeature {
    /// Kind as written in the file.
    pub kind: String,
    /// Schema version as written in the file.
    pub version: u32,
    /// The `data` object, untouched.
    pub raw: serde_json::Value,
}

impl FeatureMeta for UnknownFeature {
    fn kind(&self) -> &str {
        &self.kind
    }
    fn version(&self) -> u32 {
        self.version
    }
    fn to_json(&self) -> Result<serde_json::Value, serde_json::Error> {
        Ok(self.raw.clone())
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn clone_arc(&self) -> Arc<dyn Feature> {
        Arc::new(self.clone())
    }
}

impl Feature for UnknownFeature {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }
    fn compute(&self, _ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Err(FeatureError::UnknownKind {
            kind: self.kind.clone(),
            version: self.version,
        })
    }
}

/// Something a feature reads.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Dependency {
    /// A body, in its state just before the reading feature.
    Body(BodyId),
    /// A sub-entity or other referenceable entity.
    Entity(EntityRef),
    /// A solved sketch.
    Sketch(SketchId),
    /// Construction geometry.
    Construction(ConstructionId),
    /// An occurrence (its placement).
    Occurrence(OccurrenceId),
    /// Any output of a feature.
    Feature(FeatureId),
}

impl Dependency {
    /// The feature whose output this reads (`None` for an occurrence or an origin entity).
    pub fn producer(&self) -> Option<FeatureId> {
        match self {
            Dependency::Body(b) => Some(b.origin),
            Dependency::Entity(e) => entity_producer(e),
            Dependency::Sketch(s) => Some(s.0),
            Dependency::Construction(c) => Some(c.0),
            Dependency::Occurrence(_) => None,
            Dependency::Feature(f) => Some(*f),
        }
    }

    /// Occurrences this reads (directly or on an in-context path).
    pub fn occurrences(&self) -> Vec<OccurrenceId> {
        match self {
            Dependency::Occurrence(o) => vec![*o],
            Dependency::Entity(e) => {
                let mut out = Vec::new();
                let mut e = e;
                while let EntityRef::InContext { path, target } = e {
                    out.extend_from_slice(path);
                    e = target;
                }
                out
            }
            _ => Vec::new(),
        }
    }
}

/// A set of bodies a feature reads without naming them ([`Feature::context_reads`]): those of
/// the set that exist just before the feature.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ContextBodies {
    /// Every body of the component the feature lives in ([`RecomputeCtx::context`]).
    Context,
    /// Every body of this component (not of its sub-components).
    Component(ComponentId),
    /// Every body of the design.
    All,
}

/// The feature that produced the entity an `EntityRef` points at (`None` for the origin).
fn entity_producer(e: &EntityRef) -> Option<FeatureId> {
    match e {
        EntityRef::Body(b) => Some(b.origin),
        EntityRef::Topo(t) => Some(t.body.origin),
        EntityRef::SketchCurve { sketch, .. }
        | EntityRef::SketchPoint { sketch, .. }
        | EntityRef::Profile { sketch, .. } => Some(sketch.0),
        EntityRef::Construction(c) => Some(c.0),
        EntityRef::Origin(_) => None,
        EntityRef::InContext { target, .. } => entity_producer(target),
    }
}

/// What a feature computed.
#[derive(Clone, Debug, Default)]
pub struct FeatureOutput {
    /// Bodies created, modified or deleted.
    pub bodies: Vec<BodyChange>,
    /// Solved sketch (sketch features).
    pub sketch: Option<Arc<SketchGeom>>,
    /// Construction geometry (construction features).
    pub construction: Option<ConstructionGeom>,
    /// What an assembly feature (joint, rigid group, motion link) gives the assembly stage
    /// (S06 ASM-03).
    pub assembly: Option<crate::joints::AsmItem>,
    /// Non-fatal issues (health `Warning`).
    pub warnings: Vec<Diagnostic>,
}

/// One body affected by a feature.
#[derive(Clone, Debug)]
pub struct BodyChange {
    /// The body.
    pub id: BodyId,
    /// What happened to it.
    pub change: BodyChangeKind,
}

/// How a feature changed a body.
#[derive(Clone, Debug)]
pub enum BodyChangeKind {
    /// A new body (`id.origin` is the computing feature).
    Created {
        /// Geometry.
        geom: BodyGeom,
        /// Element map.
        naming: Option<BodyNaming>,
    },
    /// An existing body got new geometry.
    Modified {
        /// Geometry.
        geom: BodyGeom,
        /// Element map.
        naming: Option<BodyNaming>,
    },
    /// The body no longer exists after this feature.
    Deleted,
    /// The existing body now belongs to `component` (S06 ASM-09) and keeps its id. `geom` is
    /// the body's geometry already expressed in `component`'s space.
    Moved {
        /// The component the body belongs to from this feature on.
        component: ComponentId,
        /// Geometry in `component`'s space.
        geom: BodyGeom,
        /// Element map.
        naming: Option<BodyNaming>,
    },
    /// A new body split off from `derived_from` (split body pieces after the first, note §6.1):
    /// like `Created`, plus body lineage so references into `derived_from` can follow faces
    /// into it (with a `BodyChanged` warning). DOC-06; the note's `Created { derived_from }`
    /// as a variant of its own, so existing `Created` literals stay valid.
    CreatedFrom {
        /// Geometry.
        geom: BodyGeom,
        /// Element map.
        naming: Option<BodyNaming>,
        /// The body it was split off from.
        derived_from: BodyId,
    },
    /// The body was combined into `into` and no longer exists on its own (combine/join of a
    /// tool body, note §6.1); references into it follow its faces into `into`.
    Consumed {
        /// The body it became part of.
        into: BodyId,
    },
}

/// Full compute or a cheap interactive preview (separate cache keys, never persisted).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ComputeMode {
    /// Final result.
    Full,
    /// Tool preview.
    Preview,
}

/// Why a feature failed to compute (or to validate).
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum FeatureError {
    /// An input does not exist at this point in the timeline.
    #[error("input {0:?} is not available")]
    MissingInput(Box<Dependency>),
    /// A topological reference did not resolve.
    #[error(transparent)]
    Resolve(#[from] ResolveError),
    /// A field has an unusable value.
    #[error("invalid value for {field}: {msg}")]
    InvalidValue {
        /// The field.
        field: &'static str,
        /// Why.
        msg: String,
    },
    /// The geometry kernel failed.
    #[error("geometry kernel failed: {0}")]
    Kernel(String),
    /// The feature kind (or its version) is unknown to this build.
    #[error("feature kind `{kind}` v{version} is not supported by this build")]
    UnknownKind {
        /// Kind as written in the file.
        kind: String,
        /// Version as written in the file.
        version: u32,
    },
    /// A parameter expression failed to evaluate or has the wrong dimension.
    #[error(transparent)]
    Expr(#[from] ExprError),
    /// The recompute was cancelled.
    #[error("cancelled")]
    Cancelled,
}

impl amg_core::Diagnostic for FeatureError {
    fn is_cancelled(&self) -> bool {
        matches!(self, FeatureError::Cancelled)
    }
}

/// What a feature sees while it computes (S01 §3 Interfaces).
///
/// Built by the recompute engine ([`recompute`](crate::recompute)) for each node. `before` is
/// the evaluated state just before the feature: every earlier non-suppressed, healthy feature
/// has been applied.
#[derive(Debug)]
pub struct RecomputeCtx<'a> {
    design: &'a Design,
    before: &'a Evaluated,
    feature: FeatureId,
    context: ComponentId,
    mode: ComputeMode,
    job: Option<&'a JobCtx>,
    positions: Option<&'a PositionTable>,
    kernel: Option<KernelRef<'a>>,
    /// Resolutions in call order, and the warnings they produced (DOC-06). Behind a mutex so the
    /// context stays `Sync`; features resolve from the `compute` thread only, so the order is
    /// the call order.
    resolutions: Mutex<Resolutions>,
}

#[derive(Debug, Default)]
struct Resolutions {
    records: Vec<ResolutionRecord>,
    warnings: Vec<Diagnostic>,
    /// Entities to highlight if the compute fails (S04 SOL-01, [`RecomputeCtx::highlight`]).
    highlights: Vec<EntityRef>,
}

/// A borrowed kernel (`dyn BrepKernel` has no `Debug`).
#[derive(Clone, Copy)]
struct KernelRef<'a>(&'a dyn amg_brep::BrepKernel);

impl fmt::Debug for KernelRef<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("BrepKernel")
    }
}

/// [`NamingView`] of a feature's input state, with timeline order for tombstone reports.
struct InputView<'c, 'a> {
    ctx: &'c RecomputeCtx<'a>,
}

impl NamingView for InputView<'_, '_> {
    fn body_geom(&self, id: BodyId) -> Option<&BodyGeom> {
        self.ctx.before.body_geom(id)
    }
    fn naming(&self, id: BodyId) -> Option<&BodyNaming> {
        NamingView::naming(self.ctx.before, id)
    }
    fn successors(&self, id: BodyId) -> &[BodyId] {
        self.ctx.before.successors(id)
    }
    fn derived_from(&self, id: BodyId) -> Option<BodyId> {
        self.ctx.before.derived_from(id)
    }
    fn feature_order(&self, f: FeatureId) -> Option<usize> {
        self.ctx.design.timeline().node(f).map(|(i, _)| i)
    }
}

impl<'a> RecomputeCtx<'a> {
    /// Context for computing `feature` (placed in `context`) against `before`, the evaluated
    /// state just before it. Never cancelled and discards progress until
    /// [`with_job`](Self::with_job).
    pub fn new(
        design: &'a Design,
        before: &'a Evaluated,
        feature: FeatureId,
        context: ComponentId,
        mode: ComputeMode,
    ) -> RecomputeCtx<'a> {
        RecomputeCtx {
            design,
            before,
            feature,
            context,
            mode,
            job: None,
            positions: None,
            kernel: None,
            resolutions: Mutex::new(Resolutions::default()),
        }
    }

    /// Uses `kernel` for fingerprints and [`RecomputeCtx::kernel`] instead of the
    /// [default kernel](crate::naming::default_kernel).
    #[must_use]
    pub fn with_kernel(mut self, kernel: &'a dyn amg_brep::BrepKernel) -> RecomputeCtx<'a> {
        self.kernel = Some(KernelRef(kernel));
        self
    }

    /// The B-rep kernel features run their ops on.
    pub fn kernel(&self) -> &'a dyn amg_brep::BrepKernel {
        match self.kernel {
            Some(k) => k.0,
            None => crate::naming::default_kernel(),
        }
    }

    /// A [`NamingBuilder`] for this feature.
    pub fn naming_builder(&self) -> NamingBuilder {
        NamingBuilder::new(self.feature)
    }

    fn lock_resolutions(&self) -> std::sync::MutexGuard<'_, Resolutions> {
        self.resolutions
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    fn record(&self, rec: ResolutionRecord, r: &TopoRef, dropped: bool) {
        let mut g = self.lock_resolutions();
        let message = match &rec.result {
            Ok(v) => v
                .first()
                .and_then(|x| x.warning)
                .map(|w| crate::naming::warning_message(&w, r.kind)),
            Err(e) if dropped => Some(format!(
                "Dropped from the selection: {}",
                crate::naming::error_message(e, r.kind)
            )),
            Err(_) => None,
        };
        if let Some(message) = message {
            g.warnings.push(Diagnostic {
                message,
                cause: None,
                entities: vec![EntityRef::Topo(r.clone())],
            });
        }
        g.records.push(rec);
    }

    /// Resolves `r` against this feature's input state (note §6) and records the resolution;
    /// a warning becomes a diagnostic on this node automatically.
    ///
    /// # Errors
    /// The [`ResolveError`]; a feature usually returns it with `?` (`Health::Error`).
    pub fn resolve(&self, r: &TopoRef) -> Result<Resolved, ResolveError> {
        let view = InputView { ctx: self };
        let geom = KernelGeom::new(&view, self.kernel());
        let rec = crate::naming::resolve_with(&view, &geom, self.tolerance(), r);
        let out = rec.result.clone().map(|v| v[0]);
        self.record(rec, r, false);
        out
    }

    /// Resolves a set-valued reference (note §5.1): the members' entities in input order (an
    /// expanded member contributes all its split pieces).
    ///
    /// # Errors
    /// See [`crate::naming::resolve_set`].
    pub fn resolve_all(
        &self,
        refs: &[TopoRef],
        policy: SetPolicy,
    ) -> Result<Vec<Resolved>, ResolveError> {
        self.resolve_set(refs, policy)
            .map(|m| m.into_iter().flatten().collect())
    }

    /// [`RecomputeCtx::resolve_all`] grouped per member (empty for a dropped member), so a
    /// feature knows which selection key each entity belongs to.
    ///
    /// # Errors
    /// See [`crate::naming::resolve_set`].
    pub fn resolve_set(
        &self,
        refs: &[TopoRef],
        policy: SetPolicy,
    ) -> Result<Vec<Vec<Resolved>>, ResolveError> {
        let view = InputView { ctx: self };
        let geom = KernelGeom::new(&view, self.kernel());
        let (records, out) =
            crate::naming::resolve_set(&view, &geom, self.tolerance(), refs, policy);
        let drop = policy == SetPolicy::DropMissing && out.is_ok();
        for (rec, r) in records.into_iter().zip(refs) {
            self.record(rec, r, drop);
        }
        out
    }

    /// Adds a warning to this node from code that has no `FeatureOutput` at hand (S04 SOL-01:
    /// a profile found only by its fingerprint while building a tool). The engine appends it
    /// to the output's warnings like a resolution warning, so it survives the cache.
    pub fn warn(&self, d: Diagnostic) {
        self.lock_resolutions().warnings.push(d);
    }

    /// Marks `entities` for highlighting should this compute fail (S04 SOL-01: the failing
    /// edges of a kernel error). The engine adds them to the node's `Health::Error` diagnostic;
    /// a successful compute ignores them (warnings carry their own entities).
    pub fn highlight(&self, entities: impl IntoIterator<Item = EntityRef>) {
        self.lock_resolutions().highlights.extend(entities);
    }

    /// The entities marked by [`RecomputeCtx::highlight`] so far, in call order.
    pub fn highlights(&self) -> Vec<EntityRef> {
        self.lock_resolutions().highlights.clone()
    }

    /// Takes the entities marked by [`RecomputeCtx::highlight`] (the engine, after a failed
    /// `compute`).
    pub(crate) fn take_highlights(&self) -> Vec<EntityRef> {
        std::mem::take(&mut self.lock_resolutions().highlights)
    }

    /// Takes the recorded resolutions and their warnings (the engine, after `compute`).
    pub(crate) fn take_resolutions(&self) -> (Vec<ResolutionRecord>, Vec<Diagnostic>) {
        let mut g = self.lock_resolutions();
        (
            std::mem::take(&mut g.records),
            std::mem::take(&mut g.warnings),
        )
    }

    /// Connects the running position table of the timeline pass (ASM-13). Without one,
    /// [`occurrence_transform`](Self::occurrence_transform) scans the capture nodes.
    #[must_use]
    pub fn with_positions(mut self, positions: &'a PositionTable) -> RecomputeCtx<'a> {
        self.positions = Some(positions);
        self
    }

    /// Local transform of `o` (relative to its parent) as this feature sees it: the base
    /// transform overridden by the capture nodes before it. Never a pending move, never a
    /// solved placement (S06 note §1), so this is what in-context references resolve with.
    pub fn occurrence_transform(&self, o: OccurrenceId) -> Option<Transform> {
        match self.positions {
            Some(t) => t
                .get(o)
                .or_else(|| self.design.occurrence(o).map(|occ| occ.transform)),
            None => {
                let index = self
                    .design
                    .timeline()
                    .node(self.feature)
                    .map_or(self.design.timeline().len(), |(i, _)| i);
                self.design.captured_transform_at(o, index)
            }
        }
    }

    /// World transform of an occurrence path from the root, from
    /// [`occurrence_transform`](Self::occurrence_transform). `None` if the path is not valid.
    pub fn path_transform(&self, path: &[OccurrenceId]) -> Option<Transform> {
        if !self.design.is_valid_path(self.design.root(), path) {
            return None;
        }
        path.iter().try_fold(Transform::IDENTITY, |acc, o| {
            Some(acc * self.occurrence_transform(*o)?)
        })
    }

    /// Connects the context to a job for progress and cancellation.
    #[must_use]
    pub fn with_job(mut self, job: &'a JobCtx) -> RecomputeCtx<'a> {
        self.job = Some(job);
        self
    }

    /// The evaluated state just before this feature (S04 SOL-01: body lineage through
    /// [`Evaluated::successors`], body components, and a [`NamingView`] for
    /// [`crate::naming::topo_ref_at`]).
    pub fn before(&self) -> &'a Evaluated {
        self.before
    }

    /// The snapshot being recomputed.
    pub fn design(&self) -> &'a Design {
        self.design
    }

    /// The computing feature.
    pub fn feature_id(&self) -> FeatureId {
        self.feature
    }

    /// Component the feature lives in.
    pub fn context(&self) -> ComponentId {
        self.context
    }

    /// Full or preview.
    pub fn mode(&self) -> ComputeMode {
        self.mode
    }

    /// Model tolerance.
    pub fn tolerance(&self) -> &'a Tolerance {
        &self.design.meta().tolerance
    }

    /// Value of a parameter expression, in canonical units (mm, rad, ...).
    pub fn eval(&self, e: &Expr) -> Result<Quantity, FeatureError> {
        let prefs = &self.design.meta().default_units;
        let params = self.design.params();
        match e {
            Expr::Inline(src) => Ok(params.try_eval(src.as_str(), None, prefs)?),
            Expr::Param(id) => params.value(*id).ok_or_else(|| {
                FeatureError::Expr(ExprError::UnknownParam {
                    name: id.to_string(),
                    span: 0..0,
                })
            }),
        }
    }

    fn eval_dim(&self, e: &Expr, dim: Dimension) -> Result<f64, FeatureError> {
        let prefs = &self.design.meta().default_units;
        Ok(self.design.params().resolve(e, dim, prefs)?.value)
    }

    /// A length expression in mm.
    pub fn eval_length(&self, e: &Expr) -> Result<f64, FeatureError> {
        self.eval_dim(e, Dimension::LENGTH)
    }

    /// An angle expression in radians.
    pub fn eval_angle(&self, e: &Expr) -> Result<f64, FeatureError> {
        self.eval_dim(e, Dimension::ANGLE)
    }

    /// A dimensionless expression.
    pub fn eval_scalar(&self, e: &Expr) -> Result<f64, FeatureError> {
        self.eval_dim(e, Dimension::NONE)
    }

    /// A body in its state just before this feature.
    pub fn body(&self, id: BodyId) -> Result<&'a BodyGeom, FeatureError> {
        self.before
            .body(id)
            .map(|b| &b.geom)
            .ok_or(FeatureError::MissingInput(Box::new(Dependency::Body(id))))
    }

    /// The element map of a body just before this feature, if it has one.
    pub fn naming(&self, id: BodyId) -> Option<&'a BodyNaming> {
        self.before.body(id)?.naming.as_deref()
    }

    /// A solved sketch.
    pub fn sketch(&self, id: SketchId) -> Result<&'a SketchGeom, FeatureError> {
        self.before
            .sketch(id)
            .map(|s| &**s)
            .ok_or(FeatureError::MissingInput(Box::new(Dependency::Sketch(id))))
    }

    /// A construction plane, axis or point.
    pub fn construction(&self, id: ConstructionId) -> Result<&'a ConstructionGeom, FeatureError> {
        self.before
            .construction(id)
            .ok_or(FeatureError::MissingInput(Box::new(
                Dependency::Construction(id),
            )))
    }

    /// The baked payload stored for `BodyId { origin: this feature, slot }` (imported meshes,
    /// S12; see [`Document::add_feature_baked`](crate::Document::add_feature_baked)).
    ///
    /// # Errors
    /// [`FeatureError::MissingInput`] if nothing is baked for that body, or
    /// [`FeatureError::InvalidValue`] if its geometry is not loaded.
    pub fn baked(&self, slot: u32) -> Result<&'a BodyGeom, FeatureError> {
        let id = self.new_body_id(slot);
        let baked = self
            .design
            .baked(id)
            .ok_or_else(|| FeatureError::MissingInput(Box::new(Dependency::Body(id))))?;
        baked
            .geom
            .as_ref()
            .ok_or_else(|| FeatureError::InvalidValue {
                field: "baked",
                msg: format!("geometry of {id:?} is not loaded"),
            })
    }

    /// The id of this feature's output body `slot`.
    pub fn new_body_id(&self, slot: u32) -> BodyId {
        BodyId {
            origin: self.feature,
            slot,
        }
    }

    /// The job running this compute, for features that call job-aware library code (`None`
    /// outside a job: never cancelled).
    pub fn job(&self) -> Option<&'a JobCtx> {
        self.job
    }

    /// Reports progress of a long compute (`fraction` in `[0, 1]` within this feature).
    pub fn progress(&self, fraction: f32, msg: &str) {
        if let Some(job) = self.job {
            job.progress_msg(fraction, msg);
        }
    }

    /// Cooperative cancellation point: `Err(Cancelled)` once the job was cancelled.
    pub fn check_cancelled(&self) -> Result<(), FeatureError> {
        match self.job {
            Some(job) if job.is_cancelled() => Err(FeatureError::Cancelled),
            _ => Ok(()),
        }
    }
}
