//! Simulation studies (S13, lane F): the `fem.study` extension record.
//!
//! A design holds any number of studies as extension records `fem.study`
//! (`ExtKey { kind, id }`). The record is one JSON document, [`Study`]; its only mutation path
//! is whole-record replace through `Command::SetExt` ([`Study::command`]), so undo/redo restores
//! equal records. Creation uses `Command::AddExt` ([`new_study_command`]).
//!
//! - **Versioning.** [`STUDY_VERSION`] is registered with `amg_doc::ExtRegistration`.
//!   `amg-doc` does not migrate extension records on load yet, so [`Study::from_record`]
//!   checks the version and runs [`migrate_study`] itself (`TooNew` above the current version).
//! - **Out-of-date tracking** (note §9.6). [`Study::inputs_hash`] is blake3 over the study's
//!   canonical JSON without UI-only fields (study and BC names) and results, the producer key of
//!   each study body (`Evaluated::body_key`), its placements and the content hash of its
//!   material. [`Study::status`] compares it with the hash stored in the results header.
//! - **Pre-check.** [`Study::precheck`] is Fusion's "ready to solve" check, a pure function
//!   shared by the UI and the CLI; each finding has a stable [`codes`] name.
//!
//! - **Load cases** (FEM-13, shared with S14). [`LoadCaseDef`] holds `amg-fem` constraints and
//!   loads with document targets ([`SimRef`]). [`study_geometry`] turns the study bodies into an
//!   analysis surface with patch ids ([`StudyGeometry`]), [`resolve_load_case`] fills each
//!   item's `amg_fem::model::Target` from its references (a diagnostic per reference that does
//!   not resolve), and [`target_triangles`] gives a target's world-space triangles (voxel
//!   boundary conditions in S14, glyphs in the UI).
//!
//! Mapping targets onto tet meshes is FEM-03/FEM-15, the solve job FEM-17. Call [`link`] from a
//! binary or test so the module is linked in.
//!
//! [`generative`] holds S14's `gen.study` record (GEN-01), which reuses the load-case model.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use amg_core::Point3;
use amg_doc::{
    BlobRef, BodyGeom, BodyId, Command, Design, EntityRef, Evaluated, ExtKey, ExtRecord,
    ExtRegistration, MigrationError,
};
use amg_fem::model::{Constraint, ContactKind, Load};
use amg_fem::{FemDiagnostic, Severity};
use amg_materials::{IsoPolicy, Material, MaterialId};
use serde::{Deserialize, Serialize};

use crate::mesh::MeshEntityRef;

pub mod generative;
mod geometry;
mod resolve;

pub use geometry::{GeometryOptions, PatchKey, StudyGeometry, study_geometry, target_triangles};
pub use resolve::resolve_load_case;

/// Extension kind of a study.
pub const STUDY_KIND: &str = "fem.study";
/// Current record version.
pub const STUDY_VERSION: u32 = 1;

/// Forces this module to be linked (registry `link()` convention).
pub fn link() {}

inventory::submit! {
    ExtRegistration { kind: STUDY_KIND, version: STUDY_VERSION, migrate: migrate_study }
}

/// Analysis type (Fusion's study types; S14 owns shape optimisation).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum StudyType {
    /// Linear static stress (P1).
    Static,
    /// Natural frequencies (P1).
    Modal,
    /// Steady-state thermal (P2).
    Thermal,
    /// Thermal stress (P2).
    ThermalStress,
    /// Linear buckling (P2).
    Buckling,
    /// Nonlinear static (P2).
    NonlinearStatic,
    /// Explicit dynamics (P3).
    Event,
}

impl StudyType {
    /// True if the study solves for displacements and needs constraints against rigid motion
    /// (modal allows free-free models; thermal has no structural constraints).
    pub fn needs_constraints(self) -> bool {
        matches!(
            self,
            StudyType::Static
                | StudyType::ThermalStress
                | StudyType::Buckling
                | StudyType::NonlinearStatic
        )
    }

    /// True if the study needs structural loads in each load case.
    pub fn needs_loads(self) -> bool {
        matches!(
            self,
            StudyType::Static | StudyType::Buckling | StudyType::NonlinearStatic
        )
    }

    /// True if the study uses the structural load cases at all.
    pub fn is_structural(self) -> bool {
        self != StudyType::Thermal
    }

    /// True if the study needs thermal cases.
    pub fn is_thermal(self) -> bool {
        matches!(self, StudyType::Thermal | StudyType::ThermalStress)
    }
}

/// Serializable form of [`IsoPolicy`] (how P1 solvers reduce an anisotropic material).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum IsoPolicyDef {
    /// `min E_i` and the in-plane ν (default).
    #[default]
    Conservative,
    /// Layer-plane values.
    InPlane,
}

impl From<IsoPolicyDef> for IsoPolicy {
    fn from(p: IsoPolicyDef) -> IsoPolicy {
        match p {
            IsoPolicyDef::Conservative => IsoPolicy::Conservative,
            IsoPolicyDef::InPlane => IsoPolicy::InPlane,
        }
    }
}

impl From<IsoPolicy> for IsoPolicyDef {
    fn from(p: IsoPolicy) -> IsoPolicyDef {
        match p {
            IsoPolicy::Conservative => IsoPolicyDef::Conservative,
            IsoPolicy::InPlane => IsoPolicyDef::InPlane,
        }
    }
}

/// A face, edge or vertex of a study body, as the user picked it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SimRef {
    /// `EntityRef::Topo` on a solid body, or a whole body (DOC-06).
    Solid(EntityRef),
    /// A face group of a mesh body.
    MeshGroup {
        /// The body.
        body: BodyId,
        /// The group.
        group: MeshEntityRef,
    },
    /// A whole body.
    Body(BodyId),
    /// A point in space (remote-force point, vertex fallback), mm.
    Point(Point3),
}

impl SimRef {
    /// The body the reference is on; `None` for points and non-body entity refs.
    pub fn body(&self) -> Option<BodyId> {
        match self {
            SimRef::Solid(EntityRef::Body(b)) | SimRef::Body(b) => Some(*b),
            SimRef::Solid(EntityRef::Topo(t)) => Some(t.body),
            SimRef::MeshGroup { body, .. } => Some(*body),
            SimRef::Solid(_) | SimRef::Point(_) => None,
        }
    }
}

/// An `amg-fem` constraint or load with its document targets. The item's own `Target` is
/// filled by [`resolve_load_case`] (FEM-13) and stored as `Target::unresolved()`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BcDef<T> {
    /// Display name ("Fixed 1"); UI-only, not part of the inputs hash.
    pub name: String,
    /// What the user picked.
    pub targets: Vec<SimRef>,
    /// The constraint or load.
    pub item: T,
    /// Suppressed items are kept but ignored by the solve and the pre-check.
    pub suppressed: bool,
}

impl<T> BcDef<T> {
    /// An active item.
    pub fn new(name: &str, targets: Vec<SimRef>, item: T) -> BcDef<T> {
        BcDef {
            name: name.to_owned(),
            targets,
            item,
            suppressed: false,
        }
    }
}

/// One load case in document terms (shared with S14 GEN-05).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoadCaseDef {
    /// Display name (copied into the result summary).
    pub name: String,
    /// Constraints.
    pub constraints: Vec<BcDef<Constraint>>,
    /// Loads.
    pub loads: Vec<BcDef<Load>>,
}

impl LoadCaseDef {
    /// An empty load case.
    pub fn new(name: &str) -> LoadCaseDef {
        LoadCaseDef {
            name: name.to_owned(),
            constraints: Vec::new(),
            loads: Vec::new(),
        }
    }
}

/// Contact settings of a study (Fusion: automatic bonded contacts by default).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContactSettings {
    /// Detect contacts automatically at solve time (FEM-16).
    pub auto: bool,
    /// Detection tolerance, mm (`None`: the FEM-16 default from the model size).
    pub tolerance: Option<f64>,
    /// Kind of automatically found contacts.
    pub default_kind: ContactKind,
    /// Manually added contacts.
    pub manual: Vec<(SimRef, SimRef, ContactKind)>,
    /// Pairs excluded from automatic detection.
    pub excluded: Vec<(SimRef, SimRef)>,
}

impl Default for ContactSettings {
    fn default() -> Self {
        ContactSettings {
            auto: true,
            tolerance: None,
            default_kind: ContactKind::Bonded,
            manual: Vec::new(),
            excluded: Vec::new(),
        }
    }
}

/// A simulation study (the `fem.study` record).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Study {
    /// Display name; UI-only, not part of the inputs hash.
    pub name: String,
    /// Analysis type.
    pub kind: StudyType,
    /// Bodies in the study; empty = every visible solid and mesh body.
    pub bodies: Vec<BodyId>,
    /// Bodies left out (applies to both forms of `bodies`).
    pub excluded: Vec<BodyId>,
    /// Study materials: per-body overrides; other bodies use `Design::body_material`
    /// ("same as model"). Stored as an array of `[body, material]` pairs.
    #[serde(with = "pairs")]
    pub materials: BTreeMap<BodyId, MaterialId>,
    /// How anisotropic materials are reduced for P1 solvers.
    pub iso_policy: IsoPolicyDef,
    /// Structural load cases.
    pub cases: Vec<LoadCaseDef>,
    /// Thermal cases (FEM-09); targets as in [`BcDef`].
    pub thermal: Vec<amg_fem::thermal::ThermalCase>,
    /// Contacts.
    pub contacts: ContactSettings,
    /// Mesh settings.
    pub mesh: amg_fem::mesh::MeshSettings,
    /// Local mesh sizes on picked entities, mm (FEM-14).
    pub local_sizes: Vec<(Vec<SimRef>, f64)>,
    /// Solver settings.
    pub solver: amg_fem::solve::SolverSettings,
    /// Safety-factor criterion.
    pub safety: amg_fem::results::SafetyCriterion,
    /// Header of the stored results (FEM-17), `None` until solved.
    pub results: Option<ResultsHeader>,
}

/// Header of a study's results; the fields live in the blob.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResultsHeader {
    /// [`Study::inputs_hash`] at solve time (hex blake3, note §9.6).
    pub inputs_hash: String,
    /// Result blob (`AMGFEMR1`) in the container's `ext/`.
    pub blob: BlobRef,
    /// Headline numbers.
    pub summary: ResultSummary,
    /// Solver facts.
    pub stats: amg_fem::solve::SolveStats,
    /// Mesh quality.
    pub quality: amg_fem::mesh::QualityReport,
    /// Diagnostics of the solve.
    pub diagnostics: Vec<FemDiagnostic>,
}

/// Headline numbers of a solve.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ResultSummary {
    /// Static: one per load case.
    pub cases: Vec<CaseSummary>,
    /// Modal: frequencies, Hz.
    pub modes_hz: Vec<f64>,
    /// Buckling: load factors.
    pub buckling_factors: Vec<f64>,
}

/// Headline numbers of one static load case.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CaseSummary {
    /// Load-case name at solve time.
    pub name: String,
    /// mm.
    pub max_displacement: f64,
    /// MPa.
    pub max_von_mises: f64,
    /// Smallest safety factor.
    pub min_safety_factor: f64,
    /// Reaction per constraint.
    pub reactions: Vec<amg_fem::results::Reaction>,
}

/// Solve state of a study against the current design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StudyStatus {
    /// No results.
    NotSolved,
    /// Results match the current inputs.
    Solved,
    /// Results exist but an input changed since (geometry, material, BCs, settings).
    OutOfDate,
    /// The record cannot be used (see [`studies`], which pairs each record with its decode
    /// result; [`status_of`] maps a decode error to this).
    Invalid(String),
}

/// Errors of the study record and of the simulation glue.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum SimError {
    /// The record does not decode.
    #[error("study record is invalid: {0}")]
    Decode(String),
    /// The record is newer than this build supports.
    #[error("study v{0} is newer than supported")]
    TooNew(u32),
    /// The study has no bodies.
    #[error("study has no bodies")]
    NoBodies,
    /// A study body has no material.
    #[error("body {0:?} has no material assigned")]
    NoMaterial(BodyId),
    /// A body cannot be meshed.
    #[error("body {0:?} cannot be meshed: {1}")]
    Geometry(BodyId, String),
    /// Meshing or solver error.
    #[error(transparent)]
    Fem(#[from] amg_fem::FemError),
    /// The job was cancelled.
    #[error("operation cancelled")]
    Cancelled,
}

impl amg_core::Diagnostic for SimError {}

/// Stable codes of the pre-check findings ([`FemDiagnostic::code`]).
pub mod codes {
    /// No body is in the study (error).
    pub const NO_BODIES: &str = "no-bodies";
    /// A body listed in the study does not exist any more (warning; it is left out).
    pub const MISSING_BODY: &str = "missing-body";
    /// A body listed in the study is not a solid or mesh body (warning; it is left out).
    pub const UNSUPPORTED_BODY: &str = "unsupported-body";
    /// A study body has no material, neither a study override nor a design material (error).
    pub const UNASSIGNED_MATERIAL: &str = "unassigned-material";
    /// A study material override names a material the design does not hold (error).
    pub const UNKNOWN_MATERIAL: &str = "unknown-material";
    /// A study body's material has no elastic data (error for structural studies).
    pub const MATERIAL_NO_ELASTIC: &str = "material-no-elastic";
    /// A structural study has no load case (error).
    pub const NO_LOAD_CASE: &str = "no-load-case";
    /// A thermal study has no thermal case (error).
    pub const NO_THERMAL_CASE: &str = "no-thermal-case";
    /// A load case of a static, buckling or nonlinear study has no active load (error).
    pub const NO_LOADS: &str = "no-loads";
    /// A study body is not held by any constraint in a load case, directly or through a
    /// manual contact (error; warning if automatic contacts may still tie it to a held body).
    pub const UNCONSTRAINED_BODY: &str = "unconstrained-body";
    /// An active constraint or load that needs a region has no target (error).
    pub const EMPTY_TARGET: &str = "empty-target";
    /// An active constraint or load targets a body that is not in the study (error).
    pub const TARGET_OUTSIDE_STUDY: &str = "target-outside-study";
    /// FEM-13 `resolve_load_case`: a picked face, edge, vertex, face group, body or point no
    /// longer resolves (error; one per reference).
    pub const UNRESOLVED_TARGET: &str = "unresolved-target";
    /// FEM-13: a reference that cannot carry a load or constraint, such as sketch or
    /// construction geometry or a seam edge (error; one per reference).
    pub const UNSUPPORTED_TARGET: &str = "unsupported-target";
    /// FEM-13: a reference resolved only by its geometry or with a naming warning (warning).
    pub const WEAK_TARGET: &str = "weak-target";
    /// FEM-13 `study_geometry`: a body with several placements; the first is used (info).
    pub const MULTIPLE_PLACEMENTS: &str = "multiple-placements";
}

impl Study {
    /// A study with Fusion's defaults and one empty load case ("Load Case 1").
    pub fn new(name: &str, kind: StudyType) -> Study {
        Study {
            name: name.to_owned(),
            kind,
            bodies: Vec::new(),
            excluded: Vec::new(),
            materials: BTreeMap::new(),
            iso_policy: IsoPolicyDef::default(),
            cases: vec![LoadCaseDef::new("Load Case 1")],
            thermal: Vec::new(),
            contacts: ContactSettings::default(),
            mesh: amg_fem::mesh::MeshSettings::default(),
            local_sizes: Vec::new(),
            solver: amg_fem::solve::SolverSettings::default(),
            safety: amg_fem::results::SafetyCriterion::default(),
            results: None,
        }
    }

    /// The record (deterministic JSON: struct field order, maps as sorted pair arrays). The
    /// result blob, if any, is listed in `blobs`.
    pub fn to_record(&self) -> ExtRecord {
        ExtRecord {
            kind: STUDY_KIND.to_owned(),
            version: STUDY_VERSION,
            // Plain data; serde_json writes non-finite numbers as `null`, which `from_record`
            // then rejects, so the fallback only guards an impossible serializer failure.
            data: serde_json::to_value(self).unwrap_or(serde_json::Value::Null),
            blobs: self
                .results
                .as_ref()
                .map(|r| vec![r.blob.clone()])
                .unwrap_or_default(),
        }
    }

    /// Decodes a record. Version 0 and malformed data give `Decode`, versions above
    /// [`STUDY_VERSION`] give `TooNew`; older supported versions are migrated first.
    pub fn from_record(r: &ExtRecord) -> Result<Study, SimError> {
        if r.kind != STUDY_KIND {
            return Err(SimError::Decode(format!(
                "record kind `{}` is not `{STUDY_KIND}`",
                r.kind
            )));
        }
        if r.version > STUDY_VERSION {
            return Err(SimError::TooNew(r.version));
        }
        if r.version == 0 {
            return Err(SimError::Decode("version 0 never existed".to_owned()));
        }
        let data = if r.version < STUDY_VERSION {
            migrate_study(r.version, r.data.clone()).map_err(|e| SimError::Decode(e.to_string()))?
        } else {
            r.data.clone()
        };
        let s: Study = serde_json::from_value(data).map_err(|e| SimError::Decode(e.to_string()))?;
        s.check()?;
        Ok(s)
    }

    fn check(&self) -> Result<(), SimError> {
        let bad = |m: String| Err(SimError::Decode(m));
        let mut seen = BTreeSet::new();
        if let Some(b) = self.bodies.iter().find(|b| !seen.insert(**b)) {
            return bad(format!("body {b:?} is listed twice"));
        }
        if let Some(r) = &self.results {
            let hex = &r.inputs_hash;
            if hex.len() != 64 || !hex.bytes().all(|c| c.is_ascii_hexdigit()) {
                return bad(format!("inputs_hash `{hex}` is not a blake3 hex digest"));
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

    /// Bodies actually in the study, ascending: the listed bodies (or, if none are listed,
    /// every visible body), minus excluded ones, minus bodies that do not exist in `e` or are
    /// not solid or mesh bodies.
    pub fn study_bodies(&self, d: &Design, e: &Evaluated) -> Vec<BodyId> {
        let analysable = |b: BodyId| {
            e.body(b)
                .is_some_and(|eb| matches!(eb.geom, BodyGeom::Solid(_) | BodyGeom::Mesh(_)))
        };
        let candidates: Vec<BodyId> = if self.bodies.is_empty() {
            e.bodies()
                .map(|(id, _)| id)
                .filter(|id| d.body_props(*id).visible)
                .collect()
        } else {
            self.bodies.clone()
        };
        let mut out: Vec<BodyId> = candidates
            .into_iter()
            .filter(|b| analysable(*b) && !self.excluded.contains(b))
            .collect();
        out.sort();
        out.dedup();
        out
    }

    /// The material the study uses for `body`: the study override if set (looked up in the
    /// design's material table), else the body's design material. `None` if unassigned or the
    /// override does not resolve.
    pub fn body_material<'d>(&self, d: &'d Design, body: BodyId) -> Option<&'d Arc<Material>> {
        match self.materials.get(&body) {
            Some(id) => d.material(id),
            None => d.body_material(body),
        }
    }

    /// Hex blake3 of everything the results depend on (note §9.6): the study's canonical JSON
    /// without UI-only fields (study name, BC names) and results; then per study body its id,
    /// producer key (`Evaluated::body_key`), placements and material content hash.
    pub fn inputs_hash(&self, d: &Design, e: &Evaluated) -> String {
        let mut h = blake3::Hasher::new();
        h.update(b"amg.fem.study.inputs/1");
        let json = serde_json::to_vec(&self.hash_view()).unwrap_or_default();
        hash_bytes(&mut h, &json);
        let bodies = self.study_bodies(d, e);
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
            match self.body_material(d, b) {
                Some(m) => {
                    h.update(&[1]);
                    h.update(&m.content_hash());
                }
                None => {
                    h.update(&[0]);
                }
            }
        }
        h.finalize().to_hex().to_string()
    }

    /// The study without the fields that do not change the analysis.
    fn hash_view(&self) -> Study {
        let mut v = self.clone();
        v.name.clear();
        v.results = None;
        for c in &mut v.cases {
            for bc in &mut c.constraints {
                bc.name.clear();
            }
            for bc in &mut c.loads {
                bc.name.clear();
            }
        }
        v
    }

    /// `NotSolved` without results, else `Solved` if the stored inputs hash equals
    /// [`inputs_hash`](Self::inputs_hash), else `OutOfDate`.
    pub fn status(&self, d: &Design, e: &Evaluated) -> StudyStatus {
        match &self.results {
            None => StudyStatus::NotSolved,
            Some(r) if r.inputs_hash == self.inputs_hash(d, e) => StudyStatus::Solved,
            Some(_) => StudyStatus::OutOfDate,
        }
    }

    /// Fusion's pre-check: what is missing before Solve, as diagnostics with stable
    /// [`codes`]. Empty or warnings only means "ready to solve". Pure; shared by UI and CLI.
    ///
    /// Geometric checks (does a face reference still resolve, pins on cylinders, contacts
    /// found) need the resolved targets and are FEM-03/FEM-15's `FeModel::validate`.
    pub fn precheck(&self, d: &Design, e: &Evaluated) -> Vec<FemDiagnostic> {
        let mut out = Vec::new();
        let bodies = self.study_bodies(d, e);
        let in_study: BTreeSet<BodyId> = bodies.iter().copied().collect();
        let label = |b: BodyId| body_label(d, b);

        for &b in &self.bodies {
            if self.excluded.contains(&b) {
                continue;
            }
            match e.body(b) {
                None => out.push(
                    FemDiagnostic::new(
                        Severity::Warning,
                        codes::MISSING_BODY,
                        format!("{} no longer exists and is left out", label(b)),
                    )
                    .with_target(label(b)),
                ),
                Some(_) if !in_study.contains(&b) => out.push(
                    FemDiagnostic::new(
                        Severity::Warning,
                        codes::UNSUPPORTED_BODY,
                        format!("{} is not a solid or mesh body and is left out", label(b)),
                    )
                    .with_target(label(b)),
                ),
                Some(_) => {}
            }
        }
        if bodies.is_empty() {
            out.push(FemDiagnostic::new(
                Severity::Error,
                codes::NO_BODIES,
                "The study has no bodies",
            ));
        }

        // Materials.
        for &b in &bodies {
            let m = match self.materials.get(&b) {
                Some(id) => match d.material(id) {
                    Some(m) => Some(m),
                    None => {
                        out.push(
                            FemDiagnostic::new(
                                Severity::Error,
                                codes::UNKNOWN_MATERIAL,
                                format!(
                                    "The study material of {} (`{}`) is not in the design",
                                    label(b),
                                    id.as_str()
                                ),
                            )
                            .with_target(label(b)),
                        );
                        continue;
                    }
                },
                None => d.body_material(b),
            };
            match m {
                None => out.push(
                    FemDiagnostic::new(
                        Severity::Error,
                        codes::UNASSIGNED_MATERIAL,
                        format!("{} has no material assigned", label(b)),
                    )
                    .with_target(label(b)),
                ),
                Some(m) if self.kind.is_structural() && m.mechanical.is_none() => out.push(
                    FemDiagnostic::new(
                        Severity::Error,
                        codes::MATERIAL_NO_ELASTIC,
                        format!(
                            "Material `{}` of {} has no elastic properties",
                            m.name,
                            label(b)
                        ),
                    )
                    .with_target(label(b)),
                ),
                Some(_) => {}
            }
        }

        // Cases.
        if self.kind.is_structural() && self.cases.is_empty() {
            out.push(FemDiagnostic::new(
                Severity::Error,
                codes::NO_LOAD_CASE,
                "The study has no load case",
            ));
        }
        if self.kind.is_thermal() && self.thermal.is_empty() {
            out.push(FemDiagnostic::new(
                Severity::Error,
                codes::NO_THERMAL_CASE,
                "The study has no thermal case",
            ));
        }
        if self.kind.is_structural() {
            for case in &self.cases {
                self.precheck_case(case, &bodies, &in_study, d, &mut out);
            }
        }
        out
    }

    fn precheck_case(
        &self,
        case: &LoadCaseDef,
        bodies: &[BodyId],
        in_study: &BTreeSet<BodyId>,
        d: &Design,
        out: &mut Vec<FemDiagnostic>,
    ) {
        let item_label = |name: &str| format!("{} / {}", case.name, name);
        let check_targets = |name: &str, targets: &[SimRef], out: &mut Vec<FemDiagnostic>| {
            if targets.is_empty() {
                out.push(
                    FemDiagnostic::new(
                        Severity::Error,
                        codes::EMPTY_TARGET,
                        format!("`{}` has nothing selected", item_label(name)),
                    )
                    .with_target(item_label(name)),
                );
            }
            for b in targets.iter().filter_map(SimRef::body) {
                if !in_study.contains(&b) {
                    out.push(
                        FemDiagnostic::new(
                            Severity::Error,
                            codes::TARGET_OUTSIDE_STUDY,
                            format!(
                                "`{}` acts on {}, which is not in the study",
                                item_label(name),
                                body_label(d, b)
                            ),
                        )
                        .with_target(item_label(name)),
                    );
                }
            }
        };
        let mut held = BTreeSet::new();
        for bc in case.constraints.iter().filter(|bc| !bc.suppressed) {
            check_targets(&bc.name, &bc.targets, out);
            held.extend(bc.targets.iter().filter_map(SimRef::body));
        }
        let mut loads = 0usize;
        for bc in case.loads.iter().filter(|bc| !bc.suppressed) {
            loads += 1;
            if bc.item.needs_target() {
                check_targets(&bc.name, &bc.targets, out);
            }
        }
        if self.kind.needs_loads() && loads == 0 {
            out.push(
                FemDiagnostic::new(
                    Severity::Error,
                    codes::NO_LOADS,
                    format!("Load case `{}` has no loads", case.name),
                )
                .with_target(case.name.clone()),
            );
        }
        if !self.kind.needs_constraints() {
            return;
        }
        // Bodies held directly or through manual contacts to a held body.
        let reached = self.reach_through_manual_contacts(&held);
        let any_held = bodies.iter().any(|b| held.contains(b));
        for &b in bodies.iter().filter(|b| !reached.contains(b)) {
            // Automatic contacts (FEM-16) may still tie the body to a held one; that needs
            // geometry, so it is only a warning here.
            let maybe_tied = self.contacts.auto && bodies.len() > 1 && any_held;
            let (severity, how) = if maybe_tied {
                (
                    Severity::Warning,
                    "unless an automatic contact ties it to a constrained body",
                )
            } else {
                (Severity::Error, "add a fixed or pin constraint")
            };
            out.push(
                FemDiagnostic::new(
                    severity,
                    codes::UNCONSTRAINED_BODY,
                    format!(
                        "{} has no constraint in load case `{}`: {how}",
                        body_label(d, b),
                        case.name
                    ),
                )
                .with_target(body_label(d, b)),
            );
        }
    }

    fn reach_through_manual_contacts(&self, held: &BTreeSet<BodyId>) -> BTreeSet<BodyId> {
        let edges: Vec<(BodyId, BodyId)> = self
            .contacts
            .manual
            .iter()
            .filter_map(|(a, b, _)| Some((a.body()?, b.body()?)))
            .collect();
        let mut reached = held.clone();
        loop {
            let before = reached.len();
            for &(a, b) in &edges {
                if reached.contains(&a) || reached.contains(&b) {
                    reached.insert(a);
                    reached.insert(b);
                }
            }
            if reached.len() == before {
                return reached;
            }
        }
    }
}

/// `Body name` if the body has a name, else `Body <feature>.<slot>`.
fn body_label(d: &Design, b: BodyId) -> String {
    d.body_props(b)
        .name
        .unwrap_or_else(|| format!("Body {}.{}", b.origin.0, b.slot))
}

fn hash_u64(h: &mut blake3::Hasher, v: u64) {
    h.update(&v.to_le_bytes());
}

fn hash_bytes(h: &mut blake3::Hasher, b: &[u8]) {
    hash_u64(h, b.len() as u64);
    h.update(b);
}

/// Creates `s` as a new record: the key it will get and the `Command::AddExt`.
pub fn new_study_command(d: &Design, s: &Study) -> (ExtKey, Command) {
    (
        next_study_key(d),
        Command::AddExt {
            record: s.to_record(),
        },
    )
}

/// The key the next `Command::AddExt` of a study will get. Ids come from the design's
/// monotonic counter, so a deleted study's key is never handed out again.
pub fn next_study_key(d: &Design) -> ExtKey {
    let mut scratch = d.clone();
    match scratch.new_ext_key(STUDY_KIND) {
        Ok(k) => k,
        // Id space exhausted: no valid key exists; an id-0 key is rejected by `SetExt`.
        Err(_) => ExtKey {
            kind: STUDY_KIND.to_owned(),
            id: 0,
        },
    }
}

/// Deletes the study under `key` (undoable).
pub fn delete_study_command(key: ExtKey) -> Command {
    Command::SetExt { key, record: None }
}

/// Every study of `d` in key order, each decoded or with its error.
pub fn studies(d: &Design) -> Vec<(ExtKey, Result<Study, SimError>)> {
    d.exts_of_kind(STUDY_KIND)
        .map(|(k, r)| (k.clone(), Study::from_record(r)))
        .collect()
}

/// The status of a decoded-or-failed study (as [`studies`] returns it): `Invalid` with the
/// decode error, else [`Study::status`].
pub fn status_of(s: &Result<Study, SimError>, d: &Design, e: &Evaluated) -> StudyStatus {
    match s {
        Ok(s) => s.status(d, e),
        Err(err) => StudyStatus::Invalid(err.to_string()),
    }
}

/// Migrates a record's data from `from` to [`STUDY_VERSION`]. Version 1 is current, so there
/// is nothing to do yet; the first schema change adds its step here.
pub fn migrate_study(from: u32, v: serde_json::Value) -> Result<serde_json::Value, MigrationError> {
    match from {
        1 => Ok(v),
        _ => Err(MigrationError(format!("no migration from study v{from}"))),
    }
}

/// `BTreeMap<K, V>` as a JSON array of `[k, v]` pairs (JSON object keys must be strings, and
/// `BodyId` is a struct).
mod pairs {
    use std::collections::BTreeMap;

    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub(super) fn serialize<K: Serialize, V: Serialize, S: Serializer>(
        m: &BTreeMap<K, V>,
        s: S,
    ) -> Result<S::Ok, S::Error> {
        s.collect_seq(m.iter())
    }

    pub(super) fn deserialize<'de, K, V, D>(d: D) -> Result<BTreeMap<K, V>, D::Error>
    where
        K: Deserialize<'de> + Ord,
        V: Deserialize<'de>,
        D: Deserializer<'de>,
    {
        let v: Vec<(K, V)> = Vec::deserialize(d)?;
        let n = v.len();
        let m: BTreeMap<K, V> = v.into_iter().collect();
        if m.len() != n {
            return Err(serde::de::Error::custom("duplicate key in pair list"));
        }
        Ok(m)
    }
}
