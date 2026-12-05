//! Generative studies (S14, lane F): the `gen.study` extension record (GEN-01) and the outcome
//! body (GEN-07).
//!
//! A design holds any number of generative studies as extension records `gen.study`
//! (`ExtKey { kind, id }`), built exactly like S13's `fem.study`: the record is one JSON
//! document, [`GenStudy`]; its only mutation path is whole-record replace through
//! `Command::SetExt` ([`GenStudy::command`]), so undo/redo restores equal records. Creation
//! uses `Command::AddExt` ([`new_gen_study_command`]).
//!
//! - **Design space.** Preserve and obstacle bodies with per-body offsets ([`SpaceBodyDef`]), an
//!   optional starting shape, an optional explicit bounding box and up to three axis-aligned
//!   symmetry planes ([`SymmetryDef`], optionally tied to an origin or construction plane).
//! - **Load cases** are S13's [`LoadCaseDef`] (FEM-13), unchanged; their targets must lie on
//!   preserve bodies.
//! - **Outcomes.** One per (material, method); each [`OutcomeHeader`] stores the
//!   [`GenStudy::inputs_hash`] it was generated from. [`GenStudy::outcome_state`] compares it
//!   with the current hash (`OutOfDate` when an input changed; outcomes are kept, like Fusion),
//!   and [`GenStudy::pending`] lists the pairs that still need a run.
//! - **Versioning.** [`GEN_STUDY_VERSION`] is registered with `amg_doc::ExtRegistration`;
//!   [`GenStudy::from_record`] checks the version and runs [`migrate_gen_study`] itself
//!   (`TooNew` above the current version), as `fem.study` does.
//! - **Precheck.** [`GenStudy::precheck`] is Fusion's "ready to generate" check, a pure function
//!   shared by the UI and the CLI; each finding has a stable [`codes`] name.
//!
//! - **Outcome body** (GEN-07): [`CreateOutcomeBody`] converts an outcome into a mesh or
//!   implicit body, stored as the baked payload of a `gen.outcome_body` feature
//!   ([`OutcomeBodyFeature`]) added in one undo entry.
//!
//! The voxel grid, BC mapping and the run job are GEN-02, GEN-15 and GEN-18.

use std::collections::BTreeSet;

use amg_core::{Aabb3, Point3, Vec3};
use amg_doc::{
    BlobRef, BodyGeom, BodyId, Command, ConstructionGeom, Design, EntityRef, Evaluated, ExtKey,
    ExtRecord, ExtRegistration, MigrationError, OriginItem,
};
use amg_fem::FemDiagnostic;
use amg_materials::MaterialId;
use amg_topopt::Axis;
use amg_topopt::grid::{GridFrame, Resolution};
use amg_topopt::opt::{
    Limits, Manufacturing, Objective, OptSettings, OutcomeMetrics, OutcomeStatus,
};
use serde::{Deserialize, Serialize};

use super::{LoadCaseDef, SimError, SimRef, hash_bytes, hash_u64};

mod body;
mod precheck;

pub use body::{
    CreateOutcomeBody, OUTCOME_BODY_KIND, OutcomeBodyFeature, OutcomeBodyKind, OutcomeBodyPlan,
    payload_hash, space_bodies,
};
pub use precheck::MemoryBudget;

/// Extension kind of a generative study.
pub const GEN_STUDY_KIND: &str = "gen.study";
/// Current record version.
pub const GEN_STUDY_VERSION: u32 = 1;
/// Most symmetry planes a study can have (one per axis).
pub const MAX_SYMMETRY_PLANES: usize = 3;
/// Default padding of the design bounds: this share of the largest side, per side (note §4.2).
pub const BOUNDS_PADDING: f64 = 0.1;

/// Forces this module to be linked (registry `link()` convention).
pub fn link() {}

inventory::submit! {
    ExtRegistration { kind: GEN_STUDY_KIND, version: GEN_STUDY_VERSION, migrate: migrate_gen_study }
}

/// A preserve or obstacle body with its offset.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpaceBodyDef {
    /// The body.
    pub body: BodyId,
    /// Offset, mm, ≥ 0 (obstacles: keep-out distance; preserves: grown by this much).
    pub offset: f64,
}

impl SpaceBodyDef {
    /// The body without offset.
    pub fn new(body: BodyId) -> SpaceBodyDef {
        SpaceBodyDef { body, offset: 0.0 }
    }
}

/// An axis-aligned symmetry plane `x_axis = at`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SymmetryDef {
    /// The plane normal.
    pub axis: Axis,
    /// World coordinate along `axis`, mm (used when `source` is `None`).
    pub at: f64,
    /// The origin or construction plane the user picked; when set, the plane follows it
    /// ([`SymmetryDef::resolve`]) and must stay parallel to an origin plane.
    pub source: Option<EntityRef>,
}

/// Why a symmetry plane cannot be used.
#[derive(Clone, Debug, PartialEq)]
pub enum SymmetryIssue {
    /// The source plane is not perpendicular to the plane's axis (tilted; GEN-20 later).
    Tilted,
    /// The source does not resolve to a plane (deleted, not a plane, failed).
    Unresolved(String),
}

/// Cosine tolerance for "parallel" plane normals (≈ 1.4 µrad).
const PARALLEL_COS: f64 = 1.0 - 1e-12;

impl SymmetryDef {
    /// The plane's world coordinate along `axis`: `at`, or the position of the picked plane.
    ///
    /// Origin planes are those of the root component; construction planes and joint frames
    /// are read in their evaluated (design) frame. Planar faces are not accepted as sources.
    pub fn resolve(&self, e: &Evaluated) -> Result<f64, SymmetryIssue> {
        let (origin, normal) = match &self.source {
            None => return Ok(self.at),
            Some(EntityRef::Origin(item)) => match item {
                OriginItem::YZPlane => (Point3::ZERO, Vec3::X),
                OriginItem::XZPlane => (Point3::ZERO, Vec3::Y),
                OriginItem::XYPlane => (Point3::ZERO, Vec3::Z),
                other => {
                    return Err(SymmetryIssue::Unresolved(format!(
                        "origin {other:?} is not a plane"
                    )));
                }
            },
            Some(EntityRef::Construction(id)) => match e.construction(*id) {
                Some(ConstructionGeom::Plane(p)) => (p.origin, p.normal.get()),
                Some(ConstructionGeom::Frame(t)) => (t.translation, t.matrix3.z_axis),
                Some(_) => {
                    return Err(SymmetryIssue::Unresolved(
                        "the construction entity is not a plane".to_owned(),
                    ));
                }
                None => {
                    return Err(SymmetryIssue::Unresolved(
                        "the construction plane no longer exists".to_owned(),
                    ));
                }
            },
            Some(_) => {
                return Err(SymmetryIssue::Unresolved(
                    "only origin and construction planes can be symmetry planes".to_owned(),
                ));
            }
        };
        let n = normal.normalize_or_zero();
        if !n.is_finite() || n == Vec3::ZERO {
            return Err(SymmetryIssue::Unresolved(
                "the plane has no normal".to_owned(),
            ));
        }
        if n.dot(self.axis.unit()).abs() >= PARALLEL_COS {
            return Ok(origin[self.axis.index()]);
        }
        if Axis::ALL
            .iter()
            .any(|a| n.dot(a.unit()).abs() >= PARALLEL_COS)
        {
            return Err(SymmetryIssue::Unresolved(format!(
                "the picked plane is not normal to {}",
                self.axis.name()
            )));
        }
        Err(SymmetryIssue::Tilted)
    }
}

/// Study kind.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum GenKind {
    /// Fusion's generative design study.
    Generative,
    /// GEN-10: design space = this body, keep regions = preserves, remove material only.
    ShapeOptimization {
        /// The body to optimise.
        body: BodyId,
    },
}

/// A generative study (the `gen.study` record).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GenStudy {
    /// Display name; UI-only, not part of the inputs hash.
    pub name: String,
    /// Study kind.
    pub kind: GenKind,
    /// Preserve geometry (kept solid; loads and constraints sit on it).
    pub preserves: Vec<SpaceBodyDef>,
    /// Obstacle geometry (kept empty, grown by the offset).
    pub obstacles: Vec<SpaceBodyDef>,
    /// Starting shape.
    pub starting_shape: Option<BodyId>,
    /// Restrict the design to the starting shape.
    pub restrict_to_starting_shape: bool,
    /// Explicit design bounds (world); `None` = bbox of preserves and starting shape + 10 %.
    pub bounds: Option<Aabb3>,
    /// Axis-aligned symmetry planes (at most one per axis).
    pub symmetry: Vec<SymmetryDef>,
    /// Structural load cases (FEM-13); targets must be on preserve bodies.
    pub cases: Vec<LoadCaseDef>,
    /// Objective.
    pub objective: Objective,
    /// Limits.
    pub limits: Limits,
    /// Manufacturing methods, ≥ 1.
    pub methods: Vec<Manufacturing>,
    /// Study materials, ≥ 1; outcomes = materials × methods.
    pub materials: Vec<MaterialId>,
    /// Grid resolution.
    pub resolution: Resolution,
    /// Optimisation settings.
    pub settings: OptSettings,
    /// Generated outcomes, in creation order.
    pub outcomes: Vec<OutcomeHeader>,
}

/// Header of a generated outcome; the density field lives in the blob (`AMGGENO1`, GEN-18).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutcomeHeader {
    /// Unique within the study, never reused.
    pub id: u32,
    /// Material of the outcome.
    pub material: MaterialId,
    /// Index into [`GenStudy::methods`].
    pub method: u32,
    /// How the optimisation ended.
    pub status: OutcomeStatus,
    /// Headline numbers.
    pub metrics: OutcomeMetrics,
    /// Iterations run.
    pub iterations: u32,
    /// [`GenStudy::inputs_hash`] for (material, method) at generation time (hex blake3).
    pub inputs_hash: String,
    /// Density blob in the container's `ext/`.
    pub blob: BlobRef,
    /// Hash of the blob bytes (GEN-18).
    pub blob_hash: String,
    /// Validation FEA of the converted body (GEN-17).
    pub validation: Option<ValidationReport>,
}

/// Validation FEA of a converted outcome (GEN-17).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ValidationReport {
    /// Largest von Mises stress per load case, MPa.
    pub max_von_mises: Vec<f64>,
    /// Smallest safety factor.
    pub min_safety_factor: f64,
    /// Largest displacement per load case, mm.
    pub max_displacement: Vec<f64>,
    /// Mass of the converted body, t.
    pub mass: f64,
    /// (validated − voxel) / voxel of the displacement, per case.
    pub rel_diff_displacement: Vec<f64>,
    /// (validated − voxel) / voxel of the stress, per case.
    pub rel_diff_stress: Vec<f64>,
    /// Diagnostics of the validation run.
    pub diagnostics: Vec<FemDiagnostic>,
}

/// State of one outcome against the current design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OutcomeState {
    /// No header with that id.
    NotGenerated,
    /// A run job is producing it. Never returned by [`GenStudy::outcome_state`]: the record
    /// does not know about jobs; the outcome queue (GEN-18, GEN-08) reports it.
    Running,
    /// Generated from the current inputs.
    Done,
    /// Generated, but an input changed since (or the study no longer asks for its material or
    /// method). Kept and badged, like Fusion.
    OutOfDate,
    /// The run failed. Like `Running`, reported by the queue, not by the record.
    Failed(String),
}

/// Errors of the generative study record and its glue.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum GenError {
    /// The record does not decode.
    #[error("generative study record is invalid: {0}")]
    Decode(String),
    /// The record is newer than this build supports.
    #[error("generative study v{0} is newer than supported")]
    TooNew(u32),
    /// No preserve body.
    #[error("study has no preserve geometry")]
    NoPreserve,
    /// A load or constraint target is not on a preserve body.
    #[error("load target is not on a preserve body: {0}")]
    TargetNotPreserve(String),
    /// A material lacks the yield strength the safety factor needs.
    #[error("material {0:?} has no yield strength (needed for the safety factor)")]
    NoYield(MaterialId),
    /// A symmetry plane is tilted.
    #[error("symmetry plane is not parallel to an origin plane")]
    TiltedSymmetry,
    /// A symmetry plane's source does not resolve.
    #[error("symmetry plane: {0}")]
    UnresolvedSymmetry(String),
    /// No outcome with that id.
    #[error("outcome {0} not found")]
    NoOutcome(u32),
    /// Simulation glue error (load cases, geometry).
    #[error(transparent)]
    Sim(#[from] SimError),
    /// Topology-optimisation error.
    #[error(transparent)]
    Topopt(#[from] amg_topopt::TopoptError),
    /// The document refused an edit (GEN-07: applying an outcome body).
    #[error(transparent)]
    Command(#[from] amg_doc::CommandError),
    /// The job was cancelled.
    #[error("operation cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for GenError {
    fn from(_: amg_core::Cancelled) -> Self {
        GenError::Cancelled
    }
}

impl amg_core::Diagnostic for GenError {}

impl From<SymmetryIssue> for GenError {
    fn from(i: SymmetryIssue) -> GenError {
        match i {
            SymmetryIssue::Tilted => GenError::TiltedSymmetry,
            SymmetryIssue::Unresolved(m) => GenError::UnresolvedSymmetry(m),
        }
    }
}

/// Stable codes of the precheck findings ([`FemDiagnostic::code`]).
pub mod codes {
    /// The study has no preserve body (error).
    pub const NO_PRESERVE: &str = "no-preserve";
    /// A design-space body (preserve, obstacle, starting shape, shape-optimisation body) does
    /// not exist any more (error).
    pub const MISSING_BODY: &str = "missing-body";
    /// A design-space body is not a solid, mesh or implicit body (error).
    pub const UNSUPPORTED_BODY: &str = "unsupported-body";
    /// A body is both a preserve and an obstacle (error).
    pub const CONFLICTING_ROLES: &str = "conflicting-roles";
    /// A preserve or obstacle offset is negative or not finite (error).
    pub const INVALID_OFFSET: &str = "invalid-offset";
    /// The explicit design bounds are empty or not finite (error).
    pub const INVALID_BOUNDS: &str = "invalid-bounds";
    /// The study has no load case (error).
    pub const NO_LOAD_CASE: &str = "no-load-case";
    /// A load case has no active load (error).
    pub const NO_LOADS: &str = "no-loads";
    /// A load case has no active constraint (error; the voxel model would be singular).
    pub const NO_CONSTRAINTS: &str = "no-constraints";
    /// An active constraint or load that needs a region has nothing selected (error).
    pub const EMPTY_TARGET: &str = "empty-target";
    /// An active constraint or load acts on something that is not a preserve body (error).
    pub const TARGET_NOT_PRESERVE: &str = "target-not-preserve";
    /// A load the voxel solver does not support (linear acceleration, rotation, temperature;
    /// error).
    pub const UNSUPPORTED_LOAD: &str = "unsupported-load";
    /// A prescribed non-zero displacement (the voxel solver refuses it, note §5.4; error).
    pub const PRESCRIBED_DISPLACEMENT: &str = "prescribed-displacement";
    /// The study has no material (error).
    pub const NO_MATERIAL: &str = "no-material";
    /// A study material is not in the design (error).
    pub const UNKNOWN_MATERIAL: &str = "unknown-material";
    /// A study material has no elastic data (error).
    pub const MATERIAL_NO_ELASTIC: &str = "material-no-elastic";
    /// A study material has no yield strength but the objective needs the safety factor
    /// (MinMass; error).
    pub const MATERIAL_NO_YIELD: &str = "material-no-yield";
    /// MinMass without a safety factor (error).
    pub const NO_SAFETY_FACTOR: &str = "no-safety-factor";
    /// A limit (safety factor, displacement, frequency) is not positive and finite (error).
    pub const INVALID_LIMIT: &str = "invalid-limit";
    /// The max-stiffness mass target is out of range (error).
    pub const INVALID_MASS_TARGET: &str = "invalid-mass-target";
    /// The study has no manufacturing method (error).
    pub const NO_METHOD: &str = "no-method";
    /// An additive overhang angle outside 30°..60° (error).
    pub const OVERHANG_ANGLE: &str = "overhang-angle";
    /// A minimum thickness that is not positive and finite (error).
    pub const INVALID_MIN_THICKNESS: &str = "invalid-min-thickness";
    /// A symmetry plane is not parallel to an origin plane (error; GEN-20 later).
    pub const TILTED_SYMMETRY: &str = "tilted-symmetry";
    /// A symmetry plane's source does not resolve, or its coordinate is not finite (error).
    pub const UNRESOLVED_SYMMETRY: &str = "unresolved-symmetry";
    /// Two symmetry planes share an axis, or more than three planes (error).
    pub const DUPLICATE_SYMMETRY: &str = "duplicate-symmetry";
    /// A symmetry plane perpendicular to an additive build direction (error, note §7.3).
    pub const SYMMETRY_ACROSS_BUILD: &str = "symmetry-across-build";
    /// The resolution is zero, negative or not finite (error).
    pub const INVALID_RESOLUTION: &str = "invalid-resolution";
    /// The grid would exceed [`amg_topopt::grid::MAX_VOXELS`] (error).
    pub const TOO_MANY_VOXELS: &str = "too-many-voxels";
    /// The memory estimate exceeds the budget (error).
    pub const MEMORY: &str = "memory";
}

impl GenStudy {
    /// A study with Fusion's defaults: minimise mass with safety factor 2, additive +Z at 45°
    /// (2 mm minimum thickness), one empty load case ("Load Case 1"), about 1 M voxels, no
    /// design space and no material yet.
    pub fn new(name: &str) -> GenStudy {
        GenStudy {
            name: name.to_owned(),
            kind: GenKind::Generative,
            preserves: Vec::new(),
            obstacles: Vec::new(),
            starting_shape: None,
            restrict_to_starting_shape: false,
            bounds: None,
            symmetry: Vec::new(),
            cases: vec![LoadCaseDef::new("Load Case 1")],
            objective: Objective::default(),
            limits: Limits::default(),
            methods: vec![Manufacturing::additive_default()],
            materials: Vec::new(),
            resolution: Resolution::default(),
            settings: OptSettings::default(),
            outcomes: Vec::new(),
        }
    }

    /// The record (deterministic JSON in struct field order). Outcome blobs are listed in
    /// `blobs`.
    pub fn to_record(&self) -> ExtRecord {
        ExtRecord {
            kind: GEN_STUDY_KIND.to_owned(),
            version: GEN_STUDY_VERSION,
            // Plain data; serde_json writes non-finite numbers as `null`, which `from_record`
            // then rejects, so the fallback only guards an impossible serializer failure.
            data: serde_json::to_value(self).unwrap_or(serde_json::Value::Null),
            blobs: self.outcomes.iter().map(|o| o.blob.clone()).collect(),
        }
    }

    /// Decodes a record. Version 0 and malformed data give `Decode`, versions above
    /// [`GEN_STUDY_VERSION`] give `TooNew`; older supported versions are migrated first.
    pub fn from_record(r: &ExtRecord) -> Result<GenStudy, GenError> {
        if r.kind != GEN_STUDY_KIND {
            return Err(GenError::Decode(format!(
                "record kind `{}` is not `{GEN_STUDY_KIND}`",
                r.kind
            )));
        }
        if r.version > GEN_STUDY_VERSION {
            return Err(GenError::TooNew(r.version));
        }
        if r.version == 0 {
            return Err(GenError::Decode("version 0 never existed".to_owned()));
        }
        let data = if r.version < GEN_STUDY_VERSION {
            migrate_gen_study(r.version, r.data.clone())
                .map_err(|e| GenError::Decode(e.to_string()))?
        } else {
            r.data.clone()
        };
        let s: GenStudy =
            serde_json::from_value(data).map_err(|e| GenError::Decode(e.to_string()))?;
        s.check()?;
        Ok(s)
    }

    /// Structural invariants of a record (not user errors; those are the precheck's).
    fn check(&self) -> Result<(), GenError> {
        let bad = |m: String| Err(GenError::Decode(m));
        let mut seen = BTreeSet::new();
        for (role, list) in [("preserve", &self.preserves), ("obstacle", &self.obstacles)] {
            seen.clear();
            if let Some(b) = list.iter().find(|b| !seen.insert(b.body)) {
                return bad(format!("{role} body {:?} is listed twice", b.body));
            }
        }
        let mut mats = BTreeSet::new();
        if let Some(m) = self.materials.iter().find(|m| !mats.insert(*m)) {
            return bad(format!("material `{}` is listed twice", m.as_str()));
        }
        let mut ids = BTreeSet::new();
        for o in &self.outcomes {
            if !ids.insert(o.id) {
                return bad(format!("outcome id {} is used twice", o.id));
            }
            let hex = &o.inputs_hash;
            if hex.len() != 64 || !hex.bytes().all(|c| c.is_ascii_hexdigit()) {
                return bad(format!(
                    "outcome {}: inputs_hash `{hex}` is not a blake3 hex digest",
                    o.id
                ));
            }
        }
        Ok(())
    }

    /// The one mutation path: replace the whole record under `key` (undoable).
    pub fn command(&self, key: ExtKey) -> Command {
        Command::SetExt {
            key,
            record: Some(self.to_record()),
        }
    }

    /// The outcome with `id`.
    pub fn outcome(&self, id: u32) -> Option<&OutcomeHeader> {
        self.outcomes.iter().find(|o| o.id == id)
    }

    /// The id the next outcome gets: one above the largest so far (ids are never reused while
    /// a higher one exists), starting at 1.
    pub fn next_outcome_id(&self) -> u32 {
        self.outcomes
            .iter()
            .map(|o| o.id)
            .max()
            .map_or(1, |m| m.saturating_add(1))
    }

    /// Every body the design space uses, ascending: preserves, obstacles, the starting shape
    /// and the shape-optimisation body.
    pub fn space_bodies(&self) -> Vec<BodyId> {
        let mut out: Vec<BodyId> = self
            .preserves
            .iter()
            .chain(&self.obstacles)
            .map(|b| b.body)
            .chain(self.starting_shape)
            .collect();
        if let GenKind::ShapeOptimization { body } = self.kind {
            out.push(body);
        }
        out.sort();
        out.dedup();
        out
    }

    /// Bodies the outcomes depend on, ascending: [`space_bodies`](Self::space_bodies) plus
    /// every body a load or constraint target refers to.
    pub fn input_bodies(&self) -> Vec<BodyId> {
        let mut out = self.space_bodies();
        for case in &self.cases {
            let targets = case
                .constraints
                .iter()
                .flat_map(|bc| &bc.targets)
                .chain(case.loads.iter().flat_map(|bc| &bc.targets));
            out.extend(targets.filter_map(SimRef::body));
        }
        out.sort();
        out.dedup();
        out
    }

    /// True if `b` is a preserve body (or, in a shape optimisation, a keep region).
    pub fn is_preserve(&self, b: BodyId) -> bool {
        self.preserves.iter().any(|p| p.body == b)
    }

    /// The design bounds (world): the explicit box, else the box of the preserves (grown by
    /// their offsets), the starting shape and the shape-optimisation body, padded by
    /// [`BOUNDS_PADDING`] of the largest side per side (note §4.2). `None` if no such body has
    /// geometry with a box. Cheap: reads stored boxes, no tessellation.
    pub fn design_bounds(&self, e: &Evaluated) -> Option<Aabb3> {
        if let Some(b) = self.bounds {
            return Some(b);
        }
        let mut b = Aabb3::EMPTY;
        for p in &self.preserves {
            if let Some(bb) = world_bounds(e, p.body) {
                b = b.union(&bb.expanded(p.offset.max(0.0)));
            }
        }
        let extra = self.starting_shape.into_iter().chain(match self.kind {
            GenKind::ShapeOptimization { body } => Some(body),
            GenKind::Generative => None,
        });
        for body in extra {
            if let Some(bb) = world_bounds(e, body) {
                b = b.union(&bb);
            }
        }
        if b.is_empty() || !b.diagonal().is_finite() {
            return None;
        }
        Some(b.expanded(BOUNDS_PADDING * b.size().max_element()))
    }

    /// The grid a run of `method` would use, before GEN-02's symmetry and multigrid
    /// adjustments (for the voxel count and memory estimates). Without design bounds, a
    /// `Voxels(n)` resolution is estimated as an n-voxel cube; `Size(h)` gives `None`.
    pub fn estimate_frame(&self, method: &Manufacturing, e: &Evaluated) -> Option<GridFrame> {
        let build = method.build();
        match self.design_bounds(e) {
            Some(b) => GridFrame::plan(&b, self.resolution, build).ok(),
            None => match self.resolution {
                Resolution::Voxels(_) => GridFrame::plan(
                    &Aabb3::new(Point3::ZERO, Point3::ONE),
                    self.resolution,
                    build,
                )
                .ok(),
                Resolution::Size(_) => None,
            },
        }
    }

    /// Hex blake3 of everything an outcome for (`material`, `method`) depends on (note §10.2):
    /// the study's canonical JSON without UI-only fields (study, load-case and BC names), the
    /// outcomes and the material and method lists; then the method itself, the material id and
    /// content hash, each input body's id, producer key (`Evaluated::body_key`) and placements,
    /// and the resolved symmetry planes. Adding a material or method therefore leaves the
    /// existing outcomes current; a `method` index out of range hashes as "missing".
    pub fn inputs_hash(
        &self,
        material: &MaterialId,
        method: u32,
        d: &Design,
        e: &Evaluated,
    ) -> String {
        let mut h = blake3::Hasher::new();
        h.update(b"amg.gen.study.inputs/1");
        let json = serde_json::to_vec(&self.hash_view()).unwrap_or_default();
        hash_bytes(&mut h, &json);
        match self.methods.get(method as usize) {
            Some(m) => {
                h.update(&[1]);
                hash_bytes(&mut h, &serde_json::to_vec(m).unwrap_or_default());
            }
            None => {
                h.update(&[0]);
            }
        }
        hash_bytes(&mut h, material.as_str().as_bytes());
        match d.material(material) {
            Some(m) => {
                h.update(&[1]);
                h.update(&m.content_hash());
            }
            None => {
                h.update(&[0]);
            }
        }
        let bodies = self.input_bodies();
        hash_u64(&mut h, bodies.len() as u64);
        for b in bodies {
            hash_u64(&mut h, b.origin.0);
            hash_u64(&mut h, u64::from(b.slot));
            match e.body_key(b) {
                Some(k) => {
                    h.update(&[1]);
                    h.update(&k.0);
                }
                None => {
                    h.update(&[0]);
                }
            }
            let instances = e.instances(b);
            hash_u64(&mut h, instances.len() as u64);
            for inst in &instances {
                for v in inst.world.to_cols_array() {
                    // -0.0 + 0.0 == +0.0: equal placements hash equally.
                    h.update(&(v + 0.0).to_bits().to_le_bytes());
                }
            }
        }
        hash_u64(&mut h, self.symmetry.len() as u64);
        for s in &self.symmetry {
            match s.resolve(e) {
                Ok(at) => {
                    h.update(&[1]);
                    h.update(&(at + 0.0).to_bits().to_le_bytes());
                }
                Err(_) => {
                    h.update(&[0]);
                }
            }
        }
        h.finalize().to_hex().to_string()
    }

    /// The study without the fields that do not change an outcome or that are hashed per
    /// outcome (materials, methods).
    fn hash_view(&self) -> GenStudy {
        let mut v = self.clone();
        v.name.clear();
        v.outcomes.clear();
        v.materials.clear();
        v.methods.clear();
        for c in &mut v.cases {
            c.name.clear();
            for bc in &mut c.constraints {
                bc.name.clear();
            }
            for bc in &mut c.loads {
                bc.name.clear();
            }
        }
        v
    }

    /// The state of outcome `id`: `NotGenerated` without such a header; `OutOfDate` if the
    /// study no longer lists its material or method, or its stored inputs hash differs from
    /// [`inputs_hash`](Self::inputs_hash); else `Done`. (`Running` and `Failed` come from the
    /// run queue, not from the record.)
    pub fn outcome_state(&self, id: u32, d: &Design, e: &Evaluated) -> OutcomeState {
        let Some(o) = self.outcome(id) else {
            return OutcomeState::NotGenerated;
        };
        self.header_state(o, d, e)
    }

    fn header_state(&self, o: &OutcomeHeader, d: &Design, e: &Evaluated) -> OutcomeState {
        let requested =
            self.materials.contains(&o.material) && (o.method as usize) < self.methods.len();
        if requested && o.inputs_hash == self.inputs_hash(&o.material, o.method, d, e) {
            OutcomeState::Done
        } else {
            OutcomeState::OutOfDate
        }
    }

    /// The (material, method) pairs without an up-to-date outcome, material-major in the
    /// study's order: what Generate runs next.
    pub fn pending(&self, d: &Design, e: &Evaluated) -> Vec<(MaterialId, u32)> {
        let done: BTreeSet<(&MaterialId, u32)> = self
            .outcomes
            .iter()
            .filter(|o| self.header_state(o, d, e) == OutcomeState::Done)
            .map(|o| (&o.material, o.method))
            .collect();
        let mut out = Vec::new();
        for m in &self.materials {
            for k in 0..self.methods.len() {
                let k = u32::try_from(k).unwrap_or(u32::MAX);
                if !done.contains(&(m, k)) {
                    out.push((m.clone(), k));
                }
            }
        }
        out
    }
}

/// The world box of `body`'s first placement, from stored geometry (no tessellation).
fn world_bounds(e: &Evaluated, body: BodyId) -> Option<Aabb3> {
    let eb = e.body(body)?;
    let local = match &eb.geom {
        BodyGeom::Implicit(g) => g.bounds(),
        BodyGeom::Mesh(m) => m.aabb(),
        BodyGeom::Solid(s) => s.brep()?.bbox(),
        BodyGeom::Form(_) => return None,
    };
    if local.is_empty() || !local.diagonal().is_finite() {
        return None;
    }
    let world = match e.instances(body).first() {
        Some(inst) => local.transformed(&inst.world),
        None => local,
    };
    Some(world)
}

/// Creates `s` as a new record: the key it will get and the `Command::AddExt`.
pub fn new_gen_study_command(d: &Design, s: &GenStudy) -> (ExtKey, Command) {
    (
        next_gen_study_key(d),
        Command::AddExt {
            record: s.to_record(),
        },
    )
}

/// The key the next `Command::AddExt` of a generative study will get. Ids come from the
/// design's monotonic counter, so a deleted study's key is never handed out again.
pub fn next_gen_study_key(d: &Design) -> ExtKey {
    let mut scratch = d.clone();
    match scratch.new_ext_key(GEN_STUDY_KIND) {
        Ok(k) => k,
        // Id space exhausted: no valid key exists; an id-0 key is rejected by `SetExt`.
        Err(_) => ExtKey {
            kind: GEN_STUDY_KIND.to_owned(),
            id: 0,
        },
    }
}

/// Deletes the study under `key` (undoable).
pub fn delete_gen_study_command(key: ExtKey) -> Command {
    Command::SetExt { key, record: None }
}

/// Every generative study of `d` in key order, each decoded or with its error.
pub fn gen_studies(d: &Design) -> Vec<(ExtKey, Result<GenStudy, GenError>)> {
    d.exts_of_kind(GEN_STUDY_KIND)
        .map(|(k, r)| (k.clone(), GenStudy::from_record(r)))
        .collect()
}

/// Migrates a record's data from `from` to [`GEN_STUDY_VERSION`]. Version 1 is current, so
/// there is nothing to do yet; the first schema change adds its step here.
pub fn migrate_gen_study(
    from: u32,
    v: serde_json::Value,
) -> Result<serde_json::Value, MigrationError> {
    match from {
        1 => Ok(v),
        _ => Err(MigrationError(format!(
            "no migration from generative study v{from}"
        ))),
    }
}
