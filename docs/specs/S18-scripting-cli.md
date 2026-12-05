# S18 — Scripting API, add-ins & CLI

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P1 |
| **Crates** | `amg-script`, `amg-cli`, `amg-ui::script` (owned by the scripting lane; edge `amg-ui → amg-script` allowed, QUESTIONS #56) |
| **Lane** | E |
| **Depends on** | S01 (commands, recompute, `.amg`), S04 (`amg_features::dialog`), S11 (dynamic commands, panels), S12 (export), S05 (measure, properties), S20 (kernel CLI) |
| **Parity** | `03-fusion-parity.md` §Data & other: "Python API & add-ins, text commands" (P1) |

## Summary
Python API (pyo3, ADR-011) mirroring the command set: open/create designs, create sketches
and features, set parameters, run studies, export. Embedded interpreter in the app (script
manager + console) and a pip-installable module for headless use. CLI for batch tasks.
Also the main vehicle for parity regression tests (rebuild reference models by script).
Design reasoning: [`docs/notes/scripting-api.md`](../notes/scripting-api.md).

## Scope
**In:**
- `amg_script::ops`: a headless Rust facade (open, save, recompute report, export, convert,
  properties, JSON reports) shared by the CLI and Python.
- `amg_script::py`: the `amalgam` Python module (pyo3, `abi3-py312`): documents, parameters,
  timeline, raw commands, transactions, bodies, selectors, sketches, generated feature API,
  export, measure and properties.
- A wheel (`maturin`) for headless use from any CPython ≥ 3.12.
- `amg_script::runtime`: CPython embedded in the app on a script thread, with output capture,
  cancel, script manager and add-ins.
- `amg-ui::script`: console panel, script manager dialog, add-in commands (dynamic registration).
- `amg-cli` subcommands: `recompute`, `export`, `convert`, `props`, `run`, `kernel …`,
  `study run`.
- Type stubs and generated API reference.

**Out:**
- A compatibility layer for Fusion's `adsk.*` API (owner, QUESTIONS #57: no). SCR-06's reference gets a "porting from Fusion" table instead.
- Bundling a Python distribution with the app (owner, QUESTIONS #58: use an installed CPython >= 3.12, delay-loaded; the app starts without Python).
- Free-threaded CPython builds (no `abi3` for them yet).
- Publishing the wheel to PyPI (personal-use project; local `maturin build` only).
- Python-defined dialogs for add-ins in the first cut (SCR-16, P3).
- Sandboxing scripts. Scripts and add-ins are trusted local code, as in Fusion.

## Design
Full reasoning, prior art (Fusion API, FreeCAD, Onshape FeatureScript, CadQuery/build123d,
Blender `bpy`, pyo3/maturin) and the CLI reference are in the note. Decisions:

1. **Layers** (note §2). `ops` (plain Rust, no Python) ← `py` (pyo3 conversions only) ←
   `runtime` (embedding). Cargo feature `python` turns on pyo3; without it `amg-script` builds
   with no Python at all, so `amg-cli` needs Python only for `run`.
2. **Python version** (note §3.1). `abi3-py312`: one build for CPython ≥ 3.12. The app and
   `amg-cli` delay-load `python3.dll` and find the interpreter through `AMG_PYTHON_HOME`, PEP 514
   registry keys or `PATH`. Without Python, the app runs and scripting says why it is off.
3. **One script thread** (note §3.2). The interpreter lives on its own thread (its main thread).
   Runs, console lines and add-in callbacks are queued to it. Rust work releases the GIL.
4. **Shadow document + mirror** (note §4). A script run gets its own `Document` that shares
   the UI document's `GeomCache`. Commands apply locally (ids at once, no frame round-trip) and
   are mirrored to the UI document, which checks that created ids match. While a script runs,
   document edits in the UI are disabled ("Script running"); navigation and Stop still work.
5. **Reads never see stale geometry.** Evaluated reads recompute first if the design is ahead.
6. **Undo** (note §5). Headless: one entry per `apply`, `with doc.transaction()` groups. App:
   one entry per script run or add-in command. Needs `History::begin_group`/`end_group`
   (additive `amg-doc`, lane E; see Interface changes).
7. **Selectors** (note §6). Scripts pick entities with method-chain selectors (`faces()
   .normal("+z").largest()`), modelled on CadQuery and Onshape queries. Handles turn into
   `TopoRef`s through `topo_ref_at` when passed to a feature. A handle used after the
   document changed raises `StaleEntityError`.
8. **Generated feature API** (note §7). Built at runtime from `amg_features::dialog`
   registrations: keyword arguments = `FieldKey`s, values converted per `FieldKind`. Numbers for
   `Expr` fields are written as literals with the internal unit (`30` → `"30 mm"`). Kinds without
   a dialog are reachable through `add_raw(kind, dict)`, so every registered kind is scriptable.
9. **Units**: floats are mm, mm², mm³, rad, g, s (internal units). Fusion's API uses cm; we
   do not.
10. **Errors**: one Python exception hierarchy rooted at `amalgam.AmalgamError`, mapped from
    `ScriptError`.
11. **CLI** (note §10): thin clap layer over `ops`. Exit codes 0/1/2/3/130, `--json` with a
    `schema` field, progress on stderr only.
12. **Add-ins** (note §9): folders with `manifest.toml` and `run(ctx)`/`stop(ctx)`, disabled
    until enabled, commands registered as `script.<addin>.<id>` through
    `UiRegistry::register_dynamic`.

## Interfaces
Public API other crates use. `amg-ui::script` uses `runtime` and `host`; `amg-cli` uses `ops`
(and `runtime` for `run`). Python-facing names are in the note. Types from S01 are the code in
`crates/amg-doc` today; types from S04/S11/S12/S05/S20 follow their Interfaces sections.

```rust
// ===== amg_script (always built) ===========================================================
/// Forces feature registrations to be linked (S01 `link()` convention) and checks the
/// registry. Every entry point (`Session::new`, `py` module init, `runtime::start`) calls it.
pub fn link() -> Result<(), &'static amg_doc::RegistryError>;

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ScriptError {
    #[error(transparent)] Format(#[from] amg_doc::FormatError),
    #[error(transparent)] Command(#[from] amg_doc::CommandError),
    #[error(transparent)] Recompute(#[from] amg_doc::RecomputeError),
    #[error(transparent)] Io(#[from] amg_io::IoError),
    #[error(transparent)] Export(#[from] amg_features::io::ImportPrepError),
    #[error(transparent)] Inspect(#[from] amg_features::inspect::InspectError),
    #[error(transparent)] Registry(#[from] amg_doc::RegistryError),   // added by SCR-07
    #[error("field `{field}`: {msg}")] Field { field: String, msg: String },
    #[error("no {what} named `{name}`")] NotFound { what: &'static str, name: String },
    #[error("entity handle is from revision {held:?}, the document is at {now:?}; select again")]
    StaleEntity { held: amg_doc::Revision, now: amg_doc::Revision },
    #[error("the app document diverged from the script document at batch {seq}")]
    Diverged { seq: u64 },
    #[error("Python 3.12+ not found")] PythonNotFound { searched: Vec<String> },
    #[error("{message}")] Python { message: String, traceback: String },
    #[error("cancelled")] Cancelled,
}
impl amg_core::Diagnostic for ScriptError {}            // hint() for PythonNotFound / StaleEntity

// ===== amg_script::host — the document a script works on ===================================
use amg_doc::{Command, CommandOutcome, CreatedId, Document, Evaluated, Revision};
use std::{path::{Path, PathBuf}, sync::Arc};

/// A script's document: a real `amg_doc::Document`, optionally mirrored to the UI's.
pub struct ScriptDoc { /* doc: Document, path: Option<PathBuf>, mirror: Option<Mirror>, jobs */ }
impl ScriptDoc {
    pub fn new(name: &str, jobs: Arc<amg_jobs::JobSystem>) -> ScriptDoc;
    pub fn open(path: &Path, jobs: Arc<amg_jobs::JobSystem>) -> Result<ScriptDoc, ScriptError>;
    /// In-app run: a shadow of the UI document sharing its cache; batches go to `mirror`.
    pub fn shadow(ui_doc: &Document, jobs: Arc<amg_jobs::JobSystem>, mirror: Mirror) -> ScriptDoc;
    pub fn document(&self) -> &Document;
    pub fn path(&self) -> Option<&Path>;
    pub fn apply(&mut self, label: &str, cmds: Vec<Command>) -> Result<Vec<CommandOutcome>, ScriptError>;
    /// Undo groups (SCR-01, `with doc.transaction()`), over `amg_doc::History::begin_group`.
    pub fn begin_group(&mut self, label: &str) -> amg_doc::GroupToken;
    pub fn end_group(&mut self, token: amg_doc::GroupToken);
    /// Outermost group: restores the state before it, no undo/redo entry left.
    pub fn cancel_group(&mut self, token: amg_doc::GroupToken) -> bool;
    pub fn in_group(&self) -> bool;
    pub fn undo(&mut self) -> bool;
    pub fn redo(&mut self) -> bool;
    /// Evaluated state for the current revision; recomputes (blocking, off the UI thread) if stale.
    pub fn evaluated(&mut self, cancel: &amg_jobs::CancelToken) -> Result<Arc<Evaluated>, ScriptError>;
    pub fn save(&mut self, path: Option<&Path>, opts: &amg_doc::SaveOptions) -> Result<PathBuf, ScriptError>;
}

/// Sending half: owned by the script's `ScriptDoc`.
pub struct Mirror { /* crossbeam Sender<MirrorMsg>, waker */ }
/// Receiving half: owned by `amg-ui::script`, drained once per frame.
pub struct MirrorQueue { /* Receiver<MirrorMsg> */ }
pub fn mirror_channel(waker: Arc<dyn Fn() + Send + Sync>) -> (Mirror, MirrorQueue);

#[derive(Debug)]
pub enum MirrorMsg {
    BeginGroup { label: String },
    Batch(MirrorBatch),
    Undo { seq: u64 },
    Redo { seq: u64 },
    EndGroup,
}
#[derive(Debug)]
pub struct MirrorBatch {
    pub seq: u64,
    pub label: String,
    pub base: Revision,                      // script-side revision before the batch
    pub commands: Vec<Command>,
    pub created: Vec<Vec<CreatedId>>,        // per command, to check on the UI side
    /// Contains `SetDesignMode { Direct }`: apply only once the UI evaluation reached `base`.
    pub needs_evaluated: bool,
}
impl MirrorQueue {
    pub fn try_recv(&self) -> Option<MirrorMsg>;
    /// Applies one batch to the UI document and checks the ids (`Diverged` on mismatch).
    pub fn apply_batch(doc: &mut Document, b: &MirrorBatch) -> Result<(), ScriptError>;
}

// ===== amg_script::ops — headless facade (CLI + Python) ====================================
pub const REPORT_SCHEMA: u32 = 1;

#[derive(Clone, Debug, serde::Serialize)]
pub struct FeatureHealthRow {
    pub id: amg_doc::FeatureId, pub kind: String, pub name: String,
    pub health: &'static str,                // "ok" | "warning" | "error" | "suppressed" | "rolled_back"
    pub messages: Vec<String>, pub millis: f64,
}
#[derive(Clone, Debug, serde::Serialize)]
pub struct RecomputeReport {
    pub schema: u32, pub revision: u64, pub computed: usize, pub cached: usize,
    pub millis: f64, pub features: Vec<FeatureHealthRow>,
}
impl RecomputeReport { pub fn has_errors(&self) -> bool; }
pub fn recompute(doc: &mut ScriptDoc, cancel: &amg_jobs::CancelToken) -> Result<RecomputeReport, ScriptError>;

#[derive(Clone, Debug)]
pub enum BodyFilter { AllVisible, Names(Vec<String>), Ids(Vec<amg_doc::BodyId>) }
#[derive(Clone, Debug)]
pub struct ExportRequest {
    pub path: PathBuf,
    pub format: Option<amg_io::Format>,      // None: from the extension
    pub bodies: BodyFilter,
    pub refinement: Option<amg_features::io::ExportRefinement>,   // default Medium if solids
    pub options: amg_io::ExportOptions,
}
#[derive(Clone, Debug, serde::Serialize)]
pub struct ExportSummary { pub schema: u32, pub path: PathBuf, pub format: String, pub bodies: usize,
                           pub triangles: u64, pub bytes: u64, pub warnings: Vec<String>, pub millis: f64 }
pub fn export(doc: &mut ScriptDoc, req: &ExportRequest, cancel: &amg_jobs::CancelToken) -> Result<ExportSummary, ScriptError>;

#[derive(Clone, Debug)]
pub struct ConvertRequest { pub src: PathBuf, pub dst: PathBuf, pub src_format: Option<amg_io::Format>,
                            pub dst_format: Option<amg_io::Format>, pub unit: Option<amg_core::units::LengthUnit>,
                            pub import: amg_io::ImportOptions, pub export: amg_io::ExportOptions }
pub fn convert(req: &ConvertRequest, jobs: &amg_jobs::JobSystem, cancel: &amg_jobs::CancelToken) -> Result<ExportSummary, ScriptError>;

#[derive(Clone, Debug, serde::Serialize)]
pub struct BodyProps { pub id: Option<amg_doc::BodyId> /* None: total */, pub name: String, pub kind: &'static str,
                       pub volume_mm3: Option<f64>, pub area_mm2: f64, pub mass_g: Option<f64>,
                       pub centroid: Option<[f64; 3]>, pub bbox_min: Option<[f64; 3]>, pub bbox_max: Option<[f64; 3]>,
                       pub watertight: Option<bool> }
#[derive(Clone, Debug, serde::Serialize)]
pub struct PropsReport { pub schema: u32, pub bodies: Vec<BodyProps>, pub total: Option<BodyProps> }
/// Mesh bodies via S05 INS-03 `props::mesh_mass_props`; solids via INS-10 once Done
/// (until then solids report `NotFound { what: "solid properties" }`).
pub fn properties(doc: &mut ScriptDoc, bodies: &BodyFilter, cancel: &amg_jobs::CancelToken) -> Result<PropsReport, ScriptError>;

/// S05 request: measure between two script handles (wraps `inspect::measure`).
pub fn measure(doc: &mut ScriptDoc, a: &select::Handle, b: Option<&select::Handle>,
               cancel: &amg_jobs::CancelToken) -> Result<amg_features::inspect::MeasureReport, ScriptError>;

// ===== amg_script::select — selectors (SCR-09, landed 2026-12-05) =========================
pub mod select {
    use amg_core::{Point3, Vec3};
    use amg_doc::{BodyId, EntityRef, Evaluated, FeatureId, GeomClass, GeomFingerprint, Revision,
                  TopoKind, TopoName};
    /// Sub-shape `index` (amg-brep in-shape index) of a solid, or face group `index` of a mesh.
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
    pub struct Handle { pub body: BodyId, pub kind: TopoKind, pub index: u32, pub revision: Revision }
    #[derive(Clone, Debug, Default, PartialEq, Eq)]
    pub struct Selection(pub Vec<Handle>);          // len, is_empty, iter, first; &Selection: IntoIterator
    pub const ANGLE_TOL: f64 = 1e-6;                // rad: default tolerance of parallel/perpendicular
    #[derive(Clone, Debug)]
    pub enum Filter {
        Class(GeomClass),
        Normal { dir: Vec3, tol_rad: f64 },          // planar faces / face groups, outward normal
        Parallel { dir: Vec3, tol_rad: f64 },        // axis: line dir (only line edges), plane
        Perpendicular { dir: Vec3, tol_rad: f64 },   //   normal, cyl/cone/torus axis (CadQuery `|Z`)
        Radius { r: f64, tol: f64 },
        At { p: Point3, tol: f64 },                  // distance(p, entity) <= tol
        CreatedBy { feature: FeatureId, role: Option<String> },  // Gen/Inst origin; edges, vertices: all faces
        Adjacent(Handle),                            // shares an edge (faces) / vertex (edges); incident across kinds
    }
    #[derive(Copy, Clone, Debug)]
    pub enum Order { Largest, Smallest, Nearest(Point3), Axis(usize /* 0..3 */), Size }
    /// Selector geometry of one revision (class/axis/radius, `sub_geom` fingerprints, face groups).
    #[derive(Default)] pub struct SelectCache { /* Mutex<HashMap<BodyId, Arc<BodyGeo>>> */ }
    impl SelectCache { pub fn new() -> SelectCache; }
    /// Evaluated state + kernel at one revision.
    pub struct SelectView<'a> { /* &'a Evaluated, &'a dyn amg_brep::BrepKernel, Arc<SelectCache> */ }
    impl<'a> SelectView<'a> {
        pub fn new(eval: &'a Evaluated, kernel: &'a dyn amg_brep::BrepKernel) -> SelectView<'a>;
        pub fn with_cache(eval: &'a Evaluated, kernel: &'a dyn amg_brep::BrepKernel,
                          cache: Arc<SelectCache>) -> SelectView<'a>;   // same revision only
        pub fn cache(&self) -> &Arc<SelectCache>;
        pub fn revision(&self) -> Revision;                              // = eval.revision
        pub fn evaluated(&self) -> &'a Evaluated;
        pub fn kernel(&self) -> &'a dyn amg_brep::BrepKernel;
        pub fn check(&self, h: &Handle) -> Result<(), super::ScriptError>;      // StaleEntity / NotFound
        pub fn geometry(&self, h: &Handle) -> Result<GeomFingerprint, super::ScriptError>;
        pub fn distance(&self, h: &Handle, p: Point3) -> Result<f64, super::ScriptError>;
        pub fn name(&self, h: &Handle) -> Option<&'a TopoName>;
    }
    pub fn entities(view: &SelectView<'_>, body: BodyId, kind: TopoKind) -> Result<Selection, super::ScriptError>;
    pub fn filter(view: &SelectView<'_>, s: &Selection, f: &Filter) -> Result<Selection, super::ScriptError>;
    /// Total order on quantised keys (`round(x / 1e-6)`, naming note §4.3), ties by (body, index).
    pub fn order(view: &SelectView<'_>, s: &Selection, o: Order) -> Result<Selection, super::ScriptError>;
    /// First of `order(Nearest(p))`, with box pruning (exact distances only where needed).
    pub fn nearest(view: &SelectView<'_>, s: &Selection, p: Point3) -> Result<Option<Handle>, super::ScriptError>;
    /// Incident entities of `kind` (faces → edges, edges → vertices, edges → faces, …), deduplicated.
    pub fn children(view: &SelectView<'_>, s: &Selection, kind: TopoKind) -> Result<Selection, super::ScriptError>;
    /// Persistent reference for a feature field (naming note §10 `topo_ref_at`, `key` 0).
    pub fn to_entity_ref(view: &SelectView<'_>, h: &Handle) -> Result<EntityRef, super::ScriptError>;
}
// amg_script::ops (SCR-09): a feature's resolutions and the scripted Accept match (naming note §7).
pub fn resolutions(doc: &mut ScriptDoc, feature: amg_doc::FeatureId, cancel: &amg_jobs::CancelToken)
    -> Result<Arc<[amg_doc::ResolutionRecord]>, ScriptError>;
/// One undoable `EditFeature` re-anchoring every warned (or non-`Exact`) single-entity record to
/// its `current` ref, key kept; returns the number re-anchored (0: no edit).
pub fn accept_matches(doc: &mut ScriptDoc, feature: amg_doc::FeatureId, cancel: &amg_jobs::CancelToken)
    -> Result<usize, ScriptError>;

// ===== amg_script::features — generated binding core (SCR-02), Python-free ================
pub mod features {
    use amg_features::dialog::{DialogRegistration, FieldValues};
    /// Python-side value before conversion (built by `py`, unit-tested without Python).
    #[derive(Clone, Debug)]
    pub enum ArgValue { Str(String), Float(f64), Int(i64), Bool(bool),
                        Handles(Vec<super::select::Handle>), Refs(Vec<amg_doc::EntityRef>), Param(amg_doc::ParamId) }
    /// Overlays `args` on `base` per the schema (§7 table); `Field` error names the bad key.
    pub fn to_field_values(reg: &DialogRegistration, base: FieldValues,
                           args: &[(String, ArgValue)], view: &super::select::SelectView<'_>)
                           -> Result<FieldValues, super::ScriptError>;
    /// `AddFeature` for a dialog kind (defaults + args → `build`).
    pub fn add_command(reg: &DialogRegistration, doc: &mut super::ScriptDoc, args: &[(String, ArgValue)],
                       context: amg_doc::ComponentId, name: Option<String>) -> Result<amg_doc::Command, super::ScriptError>;
    /// `EditFeature` (`read` → overlay → `build(values, Some(old))`).
    pub fn edit_command(reg: &DialogRegistration, doc: &mut super::ScriptDoc, id: amg_doc::FeatureId,
                        args: &[(String, ArgValue)]) -> Result<amg_doc::Command, super::ScriptError>;
    /// Any registered kind from its serde data (`FeatureRegistration::deserialize` + `validate`).
    pub fn raw_feature(kind: &str, data: serde_json::Value) -> Result<amg_doc::FeatureBox, super::ScriptError>;
    /// Python attribute path of a kind: "solid.extrude" → ["solid", "extrude"]; '-' → '_'.
    pub fn attr_path(kind: &str) -> Vec<String>;
}

// ===== amg_script::sketch — SCR-10 helpers over lane B's SketchEdit =======================
pub mod sketch {
    use amg_features::sketch::{PlaneInput, SketchEdit};
    /// Rectangle, slot, polygon and arc helpers expand into one `SketchEdit::Batch`.
    pub fn rectangle(a: amg_core::Point2, b: amg_core::Point2, constrained: bool) -> SketchEdit;
    pub fn center_rectangle(c: amg_core::Point2, w: f64, h: f64) -> SketchEdit;
    pub fn arc_3pt(a: amg_core::Point2, m: amg_core::Point2, b: amg_core::Point2) -> SketchEdit;
    pub fn polygon(c: amg_core::Point2, r: f64, sides: u32, inscribed: bool) -> SketchEdit;
    /// Applies the edits to a clone of the sketch feature → one `EditFeature`.
    pub fn edit_command(doc: &super::ScriptDoc, sketch: amg_doc::FeatureId, edits: Vec<SketchEdit>)
                        -> Result<amg_doc::Command, super::ScriptError>;
    pub fn new_command(plane: PlaneInput, context: amg_doc::ComponentId, name: Option<String>) -> amg_doc::Command;
}

// ===== amg_script::runtime — embedded CPython (feature "python") ==========================
#[cfg(feature = "python")]
pub mod runtime {
    use std::path::{Path, PathBuf};
    #[derive(Clone, Debug)]
    pub struct PythonInstall { pub home: PathBuf, pub version: (u8, u8, u8), pub source: &'static str /* "env" | "registry" | "path" | "prefs" */ }
    /// AMG_PYTHON_HOME → PEP 514 (HKCU, HKLM) → PATH; `prefs_home` first when set.
    pub fn discover(prefs_home: Option<&Path>) -> Result<PythonInstall, super::ScriptError>;

    #[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)] pub struct RunId(pub u64);
    #[derive(Clone, Debug)]
    pub enum RunSource { File { path: PathBuf, args: Vec<String> }, Console(String), AddinCommand { id: String } }
    #[derive(Clone, Debug)]
    pub struct ScriptFailure { pub message: String, pub traceback: String, pub location: Option<(PathBuf, u32)> }
    #[derive(Clone, Debug)]
    pub struct AddinCommand { pub id: String /* "script.<addin>.<cmd>" */, pub label: String, pub tooltip: String,
                              pub icon_svg: Option<Vec<u8>>, pub placement: Option<String> /* "SOLID/CREATE"; None: search only */,
                              pub shortcut: Option<String> }
    #[derive(Clone, Debug)]
    pub struct AddinInfo { pub name: String, pub version: String, pub description: String, pub dir: PathBuf,
                           pub running: bool, pub run_on_startup: bool, pub error: Option<String> }
    #[derive(Debug)]
    pub enum ScriptEvent {
        Output { run: RunId, text: String, stderr: bool },
        Started { run: RunId, label: String },
        Finished { run: RunId, result: Result<(), ScriptFailure>, millis: f64 },
        RegisterCommand(AddinCommand),
        UnregisterCommand(String),
        AddinsChanged,
    }
    /// What a run needs from the app: a fresh shadow document per run.
    pub trait AppDocs: Send + Sync {
        /// Called on the UI thread when a run starts.
        fn begin_run(&self, label: &str) -> super::host::ScriptDoc;
    }
    pub struct ScriptRuntime { /* script thread, queues, cancel tokens */ }
    impl ScriptRuntime {
        /// Loads python3.dll from `install`, starts the interpreter on its own thread.
        pub fn start(install: &PythonInstall, addin_dirs: Vec<PathBuf>) -> Result<ScriptRuntime, super::ScriptError>;
        pub fn run(&self, src: RunSource, doc: super::host::ScriptDoc, selection: Vec<amg_doc::EntityRef>) -> RunId;
        pub fn cancel(&self, run: RunId);
        pub fn busy(&self) -> Option<RunId>;
        pub fn complete(&self, line: &str, cursor: usize) -> Vec<String>;      // console tab completion, ≤ 10 ms
        pub fn drain_events(&self) -> Vec<ScriptEvent>;
        pub fn addins(&self) -> Vec<AddinInfo>;
        pub fn set_addin_enabled(&self, name: &str, on: bool);
        pub fn shutdown(self, timeout: std::time::Duration);                    // stop() add-ins, then finalize
    }
}

// ===== amg_script::py (feature "python") — the `amalgam._native` module (SCR-01) ===========
// Cargo features of amg-script: `python` (pyo3 0.30, abi3-py312), `extension-module` (maturin),
// `occt`, `manifold`, `test-features` (amg-doc test kinds; pytest builds only).
#[cfg(feature = "python")]
pub mod py {
    /// Module init used by the wheel (`#[pymodule] fn _native`) and by `runtime` (`append_to_inittab!`).
    /// Calls `crate::link()`; adds `API_LEVEL`, `__version__`, the exception types and classes.
    pub fn init_module(m: &pyo3::Bound<'_, pyo3::types::PyModule>) -> pyo3::PyResult<()>;
    pub const API_LEVEL: u32 = 1;
    /// `amalgam.Document`; holds the `ScriptDoc` (SCR-03 builds one per run around a shadow doc).
    #[pyo3::pyclass(module = "amalgam", name = "Document")]
    pub struct PyDocument { /* pub(crate) doc: ScriptDoc, per-revision body-props cache */ }
}
```

Python surface of SCR-01 (`amalgam`, re-exported from `amalgam._native`; internal units, every
write a command; reads of evaluated state recompute first; computing calls release the GIL and
poll Ctrl+C every 50 ms):

```python
__version__: str; api_level: int                     # 1
def new(name: str = "Untitled") -> Document; def open(path: str | PathLike) -> Document
def registered_kinds() -> list[str]; def units() -> list[str]
class Document:
    def __init__(self, name: str = "Untitled"); @staticmethod def open(path) -> Document
    name: str (settable, command); path: Path | None; revision: int; modified: bool
    warnings: list[str]; root_component: int
    params: Params; timeline: Timeline; bodies: Bodies
    def save(self, path=None, *, cache: bool = True) -> Path
    def undo(self) -> bool; def redo(self) -> bool       # refused inside a transaction
    can_undo: bool; can_redo: bool; undo_label: str | None; redo_label: str | None
    def history(self) -> list[dict]                      # applied entries {"label", "commands": [Command JSON]}
    def transaction(self, label: str = "Script") -> Transaction   # context manager; raises -> rolled back
    def apply(self, commands: dict | str | list, label: str | None = None) -> list[tuple[str, int]]
    def recompute(self, *, strict: bool = False) -> dict # RecomputeReport; strict: FeatureFailed
    def export(self, path, *, bodies=None, format: str | None = None, refinement: str | None = None) -> dict
    def properties(self, bodies=None) -> dict            # PropsReport (mesh and solid bodies)
class Params:   # len, in, iter, ["name"] (KeyError)
    def add(self, name, expr: str | float, unit: str | None = None, comment: str = "") -> Param
    def get(self, name, default=None); def set(self, name, expr); def rename(self, name, new_name)
    def delete(self, name); def all(self) -> list[Param]; def user(self) -> list[Param]; def names(self) -> list[str]
class Param:    # live handle, eq/hash by (document, id)
    id: int; name: str (settable: rename); expression: str (settable); value: float; unit: str | None
    text: str; comment: str (settable); favorite: bool (settable); kind: "user" | "model"
    owner: Feature | None; def value_in(self, unit: str) -> float; def delete(self)
class Timeline: # len, iter, [index | name]
    marker: int (settable); def features(self) -> list[Feature]; def by_id(self, id: int) -> Feature
    def move(self, feature, to: int); def delete(self, features); def suppress(self, features, suppressed=True)
class Feature:  # live handle
    id: int; kind: str; name: str (settable); index: int; suppressed: bool (settable); rolled_back: bool
    health: str; messages: list[str]; data: dict; params: list[Param]; def delete(self); def move(self, to: int)
class Bodies:   # len, iter, in, [index | name]
    def all(self) -> list[Body]; def names(self) -> list[str]
class Body:     # (feature, slot) handle, valid while the body exists
    id: tuple[int, int]; feature: Feature; name: str (settable); visible: bool (settable); kind: str
    exists: bool; volume: float | None; area: float; mass: float | None
    centroid: tuple | None; bbox: tuple[tuple, tuple] | None; watertight: bool | None
    def properties(self) -> dict
class Transaction: label: str                          # __enter__ returns the Document
# SCR-09 (selectors, note §6): handles belong to one revision; afterwards StaleEntityError.
class Body:     # + faces(), edges(), vertices() (solids), face_groups() (meshes) -> Selection
class Feature:  # + resolutions: list[dict]  ({"ref", "ok", "error", "resolved": [{"body", "kind",
                #   "index", "quality", "warning"}], "current"}); faces/edges/vertices(role=None)
class Document: # + accept_matches(feature) -> int   (one undoable edit; 0: nothing warned)
class Selection:  # len, iter, [i | slice], in, ==
    def kind(self, k) ; def normal(self, dir, tol_deg=1.0)
    def parallel(self, dir, tol_deg=None) ; def perpendicular(self, dir, tol_deg=None)
    def radius(self, r, tol=1e-6) ; def at(self, point, tol=1e-6) ; def created_by(self, feature, role=None)
    def adjacent(self, entity) ; def faces(self) ; def edges(self) ; def vertices(self)  # -> Selection
    def nearest(self, point) ; def largest(self) ; def smallest(self)                   # -> Entity
    def sort(self, key, *, point=None, reverse=False)   # "x" "y" "z" "area" "length" "size" "distance"
    def to_refs(self) -> list[dict]
class Entity:   # Face, Edge, Vertex, FaceGroup; eq/hash by (document, handle)
    kind: str; index: int; revision: int; body: Body; valid: bool; geom_class: str
    measure: float; area: float | None; length: float | None; centroid: tuple; normal: tuple | None
    axis: tuple | None; radius: float | None; bbox: tuple[tuple, tuple]
    def distance(self, point) -> float; def faces(self); def edges(self); def vertices(self)
    def adjacent(self, kind=None) -> Selection; def to_ref(self) -> dict     # {"Topo": TopoRef JSON}
# dir: "+z", "-x", "y" or (x, y, z); point: (x, y, z) or an Entity (its centroid).
# AmalgamError(.hint) > CommandError, FieldError(.field), FeatureFailed(.features), RecomputeError,
#   IoError, InspectError, NotFoundError, StaleEntityError, Cancelled.  Ctrl+C -> KeyboardInterrupt.
```

`amg-cli` exposes no library API. Its subcommands are listed in the note §10.

## Work packages
All lane E. SCR-01..06 keep their original meaning; SCR-05 lost `study run` (now SCR-12).

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| SCR-07 | `amg_script::ops` + `host::ScriptDoc` (no mirror): `link`, `ScriptError`, `open`/`new`/`save`, `evaluated()` auto-recompute, `RecomputeReport`, `export` (via `scene_from_document` + `amg_io::export`), `convert`, `properties` (mesh bodies), JSON reports with `schema: 1` | DOC-14, IO-14, IO-02, IO-11, INS-03 | P1 | Done | 1. Integration tests on 3 fixture designs (mesh-only, mixed with a test feature, one with a failing feature): `recompute` reports the right computed/cached counts and the failing feature as `error` with its message; `has_errors()` is true only for the third. 2. `export` to STL and 3MF re-imports with the same triangle count and volume within 1e-9 relative; `BodyFilter::Names` with an unknown name gives `NotFound`. 3. `convert` STL→3MF→STL keeps triangle count and bbox exactly. 4. `properties` on a 10 mm mesh cube gives volume 1000 ± 1e-9 mm³ and area 600. 5. Report JSON validated against checked-in `tests/schema/*.json` snapshots. 6. Cancelling a slow (sleeping) test feature returns `Cancelled` within 100 ms. |
| SCR-05 | CLI: `recompute`, `export`, `convert`, `props` (S05 request) with `--json`, exit codes 0/1/2/3/130, progress on stderr | SCR-07, FND-07 | P1 | Done | 1. `assert_cmd` tests per subcommand on the SCR-07 fixtures: stdout JSON parses and matches the schema snapshot; nothing but JSON on stdout with `--json`. 2. Exit code 3 for the failing-feature design, 1 for a missing file and a corrupt `.amg` (message names the `FormatError`), 2 for bad usage. 3. `recompute --save` writes a file that loads with 0 feature computes (DOC-14 cache). 4. Ctrl+C (a test sends `CTRL_BREAK` to a child running a slow export) exits 130 within 500 ms and leaves no partial output file (atomic sink). 5. `amg-cli convert` of a 1 GB / 20 M-triangle binary STL to 3MF finishes in < 15 s on the reference machine (import budget 5 s + write), measured in the log. |
| SCR-08 | CLI `kernel replay`, `kernel promote`, `kernel harness` (S20 request) over `amg_brep::capture::{replay, promote}` and the KH-02 harness entry point; harness worker processes are `amg-cli kernel harness-worker` (hidden) | KH-01, KH-02, SCR-05 | P1 | Done | 1. `kernel replay` on the KH-01 test dumps prints one line per dump and `--json` matches KH-01's `ReplayReport` serialisation; exit 0 if all `Reproduced`/`NowSucceeds`, 1 otherwise. 2. `kernel promote` produces the same corpus case as KH-01's `promote` test. 3. `kernel harness` on the KH-02 smoke subset writes the same report as the `kernel-harness` example (diff of the JSON ignoring timings is empty), and an injected access violation counts as `Crash` without ending the run. 4. S20's examples are kept or deleted per S20's choice; the spec log says which. |
| SCR-01 | pyo3 module: `python` feature (`abi3-py312`), `amalgam._native` + pure-Python `amalgam` package, maturin `pyproject.toml`, wheel with OCCT/vcpkg DLLs (delvewheel); `Document` (open/new/save/undo/redo/transaction), `params` (get/set/add/rename/delete, values with units), timeline (features list, suppress, rename, delete, move, marker), raw `apply(dict)` (externally tagged `Command` JSON), `bodies` (name, kind, visible, volume/area/bbox), `export`/`properties` via `ops`, exception hierarchy, GIL released in Rust work, Ctrl+C polling | SCR-07, DOC-05 | P1 | Done | 1. In a clean venv on Windows, `pip install <wheel>` then `python -c "import amalgam; print(amalgam.__version__)"` works with no other env vars; the same with CPython 3.12 and the newest 3.x (CI). 2. pytest suite (`tests/py/test_doc.py`, ≥ 40 tests) covers every class/method listed, including: set a parameter → recompute → body volume changes as expected; `with doc.transaction()` makes one undo entry; an invalid expression raises `CommandError` with the `ParamError` text. 3. `doc.apply({"AddParam": {...}})` round-trips: the same JSON from `Command` serde. 4. Ctrl+C during a slow recompute raises `KeyboardInterrupt` within 200 ms and the document stays usable. 5. `import amalgam` cold < 500 ms on the reference machine (measured with `-X importtime`). 6. Wheel licence check: `THIRD_PARTY.md` lists pyo3, maturin, delvewheel. |
| SCR-09 | Selectors: `amg_script::select` (`entities`, `filter`, `order`, `children`, `to_entity_ref`) and the Python `Selection`/`Face`/`Edge`/`Vertex` handles, `StaleEntityError`; mesh face groups; `feature.resolutions` and `doc.accept_matches(feature)` (naming note §7) | SCR-01, DOC-06, BREP-02, BREP-09 | P1 | Review | 1. On a box with a through-hole and filleted top edges: `faces().normal("+z").largest()` is the top face; `faces().kind("cylinder").radius(2.5)` has exactly the hole face; `edges().created_by(fillet)` count equals the fillet's face count; `nearest(p)` is checked against brute force on 1 000 random points. 2. A handle turned into a feature input via `to_entity_ref` survives the DOC-11 corpus edits used by SOL-05 (same entity resolved, `MatchQuality::Exact`). 3. Using a handle after an edit raises `StaleEntityError`. 4. Ordering ties are broken by index (determinism test over 2 runs and 1 vs 16 threads). 5. Selector on a 10 k-face body < 20 ms (criterion). |
| SCR-10 | Sketch scripting: `doc.sketches.add(plane)`, `with sketch.edit() as e:` (`point`, `line`, `circle`, `arc_3pt`, `rectangle`, `center_rectangle`, `polygon`, `constraint(kind, ...)`, `dimension(entity, expr)`, `construction`), `sketch.profiles`, `sketch.dimensions`; one `EditFeature` per `edit()` block via `SketchFeature::apply` | SCR-01, SK-19 | P1 | Todo | 1. A script draws a fully constrained 40×20 rectangle with a centred Ø8 circle dimensioned by the parameter `d`; `sketch.profiles` has 2 regions with areas 800 − 16π and 16π (1e-9 relative); changing `d` re-solves. 2. A failing edit (conflicting constraint) raises with the solver diagnosis and leaves the sketch unchanged (undo stack unchanged). 3. One `edit()` block is one undo entry. 4. 1 000-line sketch built in one block in < 200 ms (excluding solve). |
| SCR-02 | Generated feature API: `amg_script::features` (`to_field_values`, `add_command`, `edit_command`, `raw_feature`, `attr_path`), `doc.features.add(kind, **kw)`, generated namespaces (`doc.features.solid.extrude(...)`), `feature.edit(**kw)`, `feature.values`, `add_raw(kind, dict)` for kinds without a dialog | SOL-01, SCR-09, SCR-10 | P1 | Todo | 1. A test enumerates `amg_doc::registry().kinds()`: every kind is creatable either through `add` (dialog) or `add_raw` (a serde fixture per kind), and none needs hand-written glue. 2. For every `DialogRegistration`: `add(kind)` with defaults on a fixture input gives the same `FeatureBox` JSON as `build(defaults(..))`, and `feature.edit()` with no args leaves the feature byte-identical. 3. Every `FieldKey` is a valid non-keyword Python identifier. 4. Wrong types, unknown keys, unknown choice ids and out-of-range ints raise `FieldError` naming the key and the valid values. 5. `distance=30` and `distance="30 mm"` give identical features. 6. Python rebuild of the `sol01_*` golden extrudes matches their golden volumes. |
| SCR-11 | Python parity regression: `amg-cli run <script.py> [-- args]` (embedded interpreter, `python` feature), `tests/scripts/` rebuilding the S04 golden designs and the owner's Fusion references (SOL-29) in Python, CI `golden` job | SCR-02, SCR-05, SOL-29 | P1 | Todo | 1. Every SOL-29 Rust parity script has a Python twin; both give the same `design.json` hash and volumes within 1e-12 relative. 2. `amg-cli run` exits 1 with the traceback on stderr for a raising script and 130 on Ctrl+C. 3. The CI `golden` job runs the scripts (skipping owner data when `AMG_TESTDATA_DIR` is unset) in < 3 min. 4. The 50-feature bench part built from Python recomputes after a first-sketch edit within the < 500 ms vision budget (same as SOL-29; script overhead excluded and reported). |
| SCR-03 | Embedded interpreter + console: `runtime` (discovery, delay-load, `embed` FFI module, script thread, `RunSource`, output capture, async-exception cancel, completion), `host::{Mirror, MirrorQueue}` + undo groups (`History::begin_group`/`end_group`, journal records), `amg-ui::script` console panel (`PanelDef`, history, multi-line input, tab completion, Stop), "Script running" enablement | UI-01, UI-02, SCR-01, QUESTIONS #56 | P1 | Todo | 1. Kittest: typing `doc.params.add("w", "10 mm")` in the console adds the parameter and Ctrl+Z removes it in one step. 2. With no Python found, the app starts normally and the console shows the not-found message with the searched locations (test overrides discovery). 3. A script with an infinite pure-Python loop stops within 200 ms of Stop; the interpreter is still usable after. 4. Mirror property test: 200 random command scripts through a shadow `ScriptDoc` + `MirrorQueue` into a second `Document` leave both `design.json` byte-identical; a forced id mismatch gives `Diverged` and stops the run. 5. During a 2 s script the UI frame time stays < 16 ms (tracing spans) and document commands show "Script running". 6. A script of 300 `AddParam` commands finishes in < 300 ms in the app (no per-command frame wait). 7. Undo after a run that created 5 features removes all 5 in one step; a crash mid-run recovers the applied part (DOC-14 recovery test). |
| SCR-13 | Script manager dialog (`amg-ui::script`): scripts and add-ins folders, list with run/stop/edit (opens the file in the system editor)/open folder, new-script template, recent runs with status and duration, Python path in prefs, `amalgam.debug.listen()` (debugpy if installed) | SCR-03 | P2 | Todo | 1. Kittest: a script dropped into the scripts folder appears without restart, runs from the dialog, and its failure shows the line number. 2. New-script template runs unchanged and prints the design name. 3. Re-running after editing a helper module in the script's folder uses the new code. 4. `debug.listen()` without debugpy raises a clear `ImportError` message; with debugpy, a VS Code attach hits a breakpoint (manual check, recorded in the log). |
| SCR-04 | Add-ins: discovery (`manifest.toml`), enable/disable, run-on-startup (prefs), `run(ctx)`/`stop(ctx)`, `ctx.add_command` → `UiRegistry::register_dynamic` (`script.<addin>.<id>`, leaked ids reused), `CmdAction::Dyn` → `RunSource::AddinCommand` with the selection, automatic unregister on stop | SCR-03, SCR-13, UI-02 | P2 | Todo | 1. Kittest: an add-in registering `script.demo.hello` in `SOLID/CREATE` shows a toolbar button; clicking it with a face selected runs `on_execute` with that face handle; the run is one undo entry. 2. Disabling removes the button even when `stop` raises. 3. A new add-in folder is listed but not started until enabled; run-on-startup survives a restart. 4. An add-in whose manifest asks for a higher `api_level` is listed with an error and not started. 5. 100 enable/disable cycles leak ≤ one id string per distinct id (counter). |
| SCR-06 | Type stubs (`.pyi`) + API reference: generated `features/*.pyi` from the dialog registrations (fields, types, choices, defaults, help), hand-written stubs for core classes, Markdown reference `docs/api/python.md` generated by a test-guarded generator, with a short "porting from Fusion" table (class/method mapping, `createInput` + `add` pattern vs keyword arguments, cm vs mm; QUESTIONS #57) | SCR-02 | P2 | Todo | 1. `mypy --strict` passes on `tests/scripts/` against the stubs. 2. A test fails when a `#[pymethods]` name (from `dir()` of each class) is missing from the stubs, or a registered kind has no generated stub. 3. The generated reference is up to date (the test regenerates and diffs). 4. The reference contains the "porting from Fusion" table covering sketches, extrude, fillet, hole, parameters and units. |
| SCR-14 | numpy interop (`numpy` crate, feature `numpy`): `body.mesh()` → `(vertices: float64[N,3], triangles: uint32[M,3])`, `doc.add_mesh(v, t)` (baked mesh body), study result fields later; lazy import so `import amalgam` works without numpy | SCR-01 | P2 | Todo | 1. Round trip mesh → numpy → `add_mesh` keeps vertices bit-exact. 2. A 1 M-triangle mesh converts in < 50 ms (zero-copy or one memcpy, measured). 3. Without numpy installed, only these calls raise `ImportError`. 4. `THIRD_PARTY.md` lists `numpy` (BSD-2-Clause). |
| SCR-12 | Studies from script and CLI: `doc.studies`, `study.run()` (job with progress), results summary; `amg-cli study run` | FEM-01, SCR-07, SCR-01 | P2 | Blocked (S13 not refined; the study API is not defined yet) | Refine when S13 is `Refined`: running the S13 cantilever study from Python and from the CLI gives the same max displacement as the in-app run (1e-9 relative). |
| SCR-15 | "Copy as script": turn undo entries (`UndoEntry::commands`) of the current session into a Python script using the generated API (dialog kinds) and `apply` (other commands) | SCR-02 | P3 | Todo | Replaying the generated script on the starting design gives a byte-identical `design.json` for the SOL-29 bench part built interactively in a kittest. |
| SCR-16 | Python-defined dialogs for add-in commands (Fusion `CommandInputs`): runtime-built schema rendered by UI-05 | SCR-04, UI-05 | P3 | Todo | Needs the S11 change in Interface changes (owned schema). An add-in dialog with an expression field, a face selection and a choice runs `on_execute` with typed values and a live preview. |
| SCR-17 | `section_stats(body, plane)` (open question 1, split from SCR-09): `ops::section_stats` over S05 `section_mesh` for a body and a planar `select::Handle` (or a plane given by point + normal), Python `Body.section_stats(plane)`; area, perimeter, loop count per section | SCR-09 | P2 | Todo | 1. A 40 × 30 × 10 box cut by its mid plane parallel to the top face: area 1 200 mm², perimeter 140 mm, 1 loop (tolerance 1e-6 relative). 2. A handle of a non-planar face is a `Field` error. 3. A stale handle raises `StaleEntityError`. |
| SCR-18 | Warm the selector geometry cache in the background after a recompute (split from SCR-09): when a script document recomputes, an `amg-jobs` background job fills the revision's `SelectCache` (`sub_geom_all` of the bodies scripts touched), cancelled by the next edit; selectors wait on it rather than repeat it | SCR-09 | P3 | Todo | 1. On the SCR-09 10 k-face plate, `faces().largest()` issued after the warm-up finished takes < 20 ms (criterion, cold `SelectCache` replaced by the warmed one). 2. An edit during warm-up cancels it within 50 ms; no stale cache is ever used (revision check). 3. A selector issued during warm-up returns the same result as without warm-up. |

## Testing
- **Rust unit/integration**: `ops`, `host`, `select`, `features` and `sketch` are Python-free and
  tested with plain `cargo nextest` on test features and fixtures.
- **Python**: pytest files in `crates/amg-script/tests/py/`, run by `tests/python.rs` with the
  module registered in-process (`append_to_inittab!`). Skips without Python ≥ 3.12; fails if
  `AMG_REQUIRE_PYTHON=1` (set in CI, with `actions/setup-python` 3.12 and the newest 3.x).
- **CLI**: `assert_cmd` tests per subcommand; JSON snapshots in `crates/amg-cli/tests/schema/`.
- **UI**: kittest via `amg_ui::testing::AppHarness` (S11) for the console, script manager and
  add-ins.
- **Mirror invariant**: proptest of random command scripts through shadow + mirror (SCR-03).
- **Golden**: SCR-11 rebuilds S04 golden designs from Python; geometry is compared with the
  existing `tests/golden/solid/*.toml` values, not new goldens.
- **Wheel**: CI job builds the wheel with maturin, installs it in a fresh venv and runs
  `tests/py/test_smoke.py`.

## Performance targets
| Target | Budget | WP |
|---|---|---|
| `import amalgam` (wheel, cold) | < 500 ms | SCR-01 |
| Python → Rust call overhead for a property read | < 20 µs median | SCR-01 |
| 300 commands from an in-app script | < 300 ms total | SCR-03 |
| UI frame during a running script | < 16 ms (vision: UI never blocks) | SCR-03 |
| Console tab completion | < 10 ms | SCR-03 |
| Selector on a 10 k-face body | < 20 ms | SCR-09 |
| 1 M-triangle mesh to numpy | < 50 ms | SCR-14 |
| `amg-cli convert` 1 GB binary STL → 3MF | < 15 s (import < 5 s per vision) | SCR-05 |
| Recompute of the 50-feature part from a script edit | < 500 ms (vision) | SCR-11 |

## Open questions
1. (from S05, 2026-10-20) Python/CLI wrappers `measure(a, b)`, `physical_properties(body)`,
   `section_stats(body, plane)`; suggested CLI `amg-cli props <file>`.
   **Resolved 2026-11-08:** `ops::measure` and `ops::properties` (SCR-07), Python
   `am.measure(a, b)` / `body.physical_properties()` (SCR-01, SCR-09), `amg-cli props` (SCR-05).
   `section_stats` wraps S05 `section_mesh` and lands with SCR-09 (it needs a plane handle).
   **2026-12-05 (SCR-09):** `ops::measure` and `amalgam.measure(a, b)` landed; `section_stats`
   moved to SCR-17.
2. (from S11, 2026-10-20) SCR-03 and SCR-04 use `UiRegistry::register_dynamic` (`script.*` ids)
   and `PanelDef`. **Resolved 2026-11-08:** adopted as is. Ids are `script.<addin>.<cmd>`; the
   `&'static str` in `CmdId` is met by leaking each distinct id once (note §9). The console is a
   `PanelDef` in `amg-ui::script` (placement decided, QUESTIONS #56: `amg-ui::script`).
3. (from S20, 2026-10-20) Thin `amg-cli` subcommands `kernel replay|promote|harness`.
   **Resolved 2026-11-08:** accepted as SCR-08 (P1, Phase 2). Harness workers are the same
   binary (`kernel harness-worker`, hidden).
4. Where do the console panel and add-in commands live? **Resolved 2026-11-09 (owner, QUESTIONS #56):** new edge `amg-ui → amg-script` (architecture §Layering exception), module `amg-ui::script` owned by the scripting lane.
5. Compatibility shim for Fusion's `adsk.*` API? **Resolved 2026-11-09 (owner, QUESTIONS #57):** no; SCR-06 gets a "porting from Fusion" table.
6. Bundle a Python with the app, or use the installed one? **Resolved 2026-11-09 (owner, QUESTIONS #58):** installed CPython >= 3.12, delay-loaded.

## Refinement log

### 2026-11-08 - S18-refine (lane E refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs (ADR-011, ADR-012, ADR-014), roadmap, QUESTIONS;
  S00 (`amg-cli` skeleton, layering test, Python row), S01 (commands, history, recompute,
  `.amg`, linker `link()` convention), S04 (`amg_features::dialog`, SOL-01, SOL-29), S05
  (inspect API), S11 (§A registry, `register_dynamic`, `PanelDef`, §B schema), S12 (`amg_io`
  import/export, `amg-features::io`), S13 (study model, Draft), S20 (capture/replay, harness);
  naming note §7 and §10, kernel-robustness note §5–6.
- **Code checked:** `crates/amg-script` and `crates/amg-brep` are stubs; `crates/amg-cli` has
  `info` only (deps core/jobs/clap/tracing); `amg-doc` has the final `Command`, `Document`,
  `History`/`Transaction`, `registry()`, `SaveOptions`; `amg-features::{sketch, mesh}` register
  with `register_feature!` and export `link()`; `SketchFeature::apply(SketchEdit)` exists.
  Workspace edition 2024 (so `env::set_var` is `unsafe`), `panic = "unwind"` already set for
  pyo3.
- **Prior art** (note §1): Fusion API (scripts vs add-ins, manifest, run/stop, run on startup,
  command definitions, text commands, cm units, blocking UI thread), FreeCAD (console, macro
  recording), Onshape FeatureScript queries, CadQuery/build123d selectors, Blender `bpy`
  (generated API, add-on register/unregister), pyo3 `abi3` + maturin. Web search for the current
  pyo3 release and Fusion's bundled Python version was inconclusive; SCR-01 pins the newest pyo3
  at its start and only relies on `abi3-py312`.
- **Decided:** layers `ops`/`py`/`runtime` with a `python` cargo feature; `abi3-py312`;
  installed CPython found by env/PEP 514/PATH and delay-loaded; one script thread; shadow
  document sharing the `GeomCache` plus a mirror to the UI document instead of per-command UI
  round-trips; UI edits disabled while a script runs; one undo entry per run; selectors →
  `topo_ref_at`; feature API generated from dialog registrations, with `add_raw` for kinds
  without a dialog; mm units; CLI exit codes and JSON schema.
- **WPs:** SCR-01..06 keep their meaning. SCR-01 now depends on SCR-07 (the shared facade).
  SCR-02 gains SCR-09/SCR-10 as deps (selection and sketch values). SCR-03 depends on SCR-01
  and QUESTIONS #56. SCR-05 drops `study run` (moved to SCR-12, Blocked until S13 is refined) and
  gains `props`. New: SCR-07 (ops facade), SCR-08 (kernel CLI, S20), SCR-09 (selectors),
  SCR-10 (sketch API), SCR-11 (Python parity + `amg-cli run`), SCR-12 (studies), SCR-13
  (script manager), SCR-14 (numpy), SCR-15 (copy as script), SCR-16 (add-in dialogs).
- **Roadmap:** Phase 2 E gains SCR-05, SCR-07, SCR-08 (their deps are Phase 1/2). Phase 3 E:
  SCR-01..03, SCR-09..11. Phase 4 E: SCR-12. Phase 5 E: SCR-04, SCR-06, SCR-13, SCR-14.
  Phase 6: SCR-15, SCR-16. The lanes table is not edited (QUESTIONS #56).
- **New third-party (for `THIRD_PARTY.md` when the WPs land):** pyo3 (MIT/Apache-2.0, already
  planned), `numpy` crate (BSD-2-Clause, SCR-14), maturin (MIT/Apache-2.0, build tool),
  delvewheel (MIT, build tool), `assert_cmd` (MIT/Apache-2.0, dev), debugpy (MIT, optional,
  user-installed, never shipped).

### 2026-11-09 - owner answers moved in
- QUESTIONS #56 (edge `amg-ui → amg-script`, `amg-ui::script`; architecture updated), #57 (no Fusion compatibility layer; SCR-06 "porting from Fusion" table), #58 (installed CPython >= 3.12, delay-loaded). Open questions 4-6 resolved.

### 2026-11-28 - SCR-07 (`amg_script::ops` + `host::ScriptDoc`, lane E)
- **Landed:** `amg_script::{link, ScriptError}`; `host::ScriptDoc` (`new`, `open`, `document`, `path`,
  `jobs`, `warnings`, `apply`, `undo`, `redo`, `evaluated`, `save`); `ops::{recompute, export, convert,
  properties}` with `BodyFilter`, `RecomputeReport`, `ExportSummary`, `PropsReport`, `REPORT_SCHEMA = 1`.
  Report shapes are pinned by `crates/amg-script/tests/schema/*.json` (a JSON Schema subset checked by
  `tests/common/schema.rs`; no validator crate). Fixture designs are built in the tests, none checked in.
- **Behaviour to know (SCR-05, SCR-01):**
  - `RecomputeReport.computed` / `cached` describe the pass that produced the current state (asking again
    does not run a new pass); failing, suppressed and rolled-back features are in neither. `millis` is this call.
  - `save` writes the geometry cache only if `SaveOptions::cache` is set, so `recompute --save` must pass
    `Some(doc.document().cache_export())` after recomputing. Extension blobs and the thumbnail are kept.
  - `apply` is one undo entry and atomic. A lone `SetDesignMode { Direct }` recomputes first and keeps its
    own label.
  - Export and convert write coordinates losslessly by default. With the app's 6 decimals a 3MF of an
    `f64` sphere is off by 2.7e-8 in volume; STL is `f32` by format (4.4e-9 on that sphere), so the 1e-9
    of Done-when 2 holds for STL only for meshes that already are `f32` (anything read from STL).
  - `properties` gives one row per placement; mass only for bodies with an assigned material (no default
    material yet); a selected solid, implicit or form body fails the call (`NotFound`).
  - An unnamed body is `Body <feature>.<slot>` in reports and in `BodyFilter::Names`.
- **Tests:** `cargo nextest run -p amg-script` 21 passed; `-p amg-doc` 280 passed (one new test for
  `recompute_blocking_with`). Cancel latency 0.5-1.5 ms (budget 100 ms).
- **Leftovers:** solid properties through `inspect::props::solid_mass_props` (INS-10; needs an owner of
  the follow-up, e.g. SCR-05); `ops::measure` (SCR-09); direct-mode `AddFeature` (`Document::bake_feature`)
  is not wrapped by `ScriptDoc` (SCR-01/SCR-02); owner confirmation of QUESTIONS #104.

### 2026-11-28 - Owner decisions (QUESTIONS #104)
- The owner confirmed the layering edges `amg-script -> amg-io` and `amg-script -> amg-mesh` added by SCR-07 (QUESTIONS #104 answered).

### 2026-11-28 - SCR-05 (`amg-cli recompute | export | convert | props`, lane E)
- **Landed:** `amg-cli::{commands, runner}`: the four subcommands over `amg_script::ops`, flags as in
  the note §10, `--json` (the SCR-07 reports, `schema: 1`), exit codes 0/1/2/3/130, progress, warnings,
  failed features and errors on stderr. `info` and `kernel harness` are unchanged.
- **Behaviour:**
  - Exit 3 also for `export` and `props` on a design with a failed feature (the output and the report
    are still written); `recompute --save` saves such a design too.
  - `recompute --save` writes the file in place with the geometry cache (previous file kept as
    `.amg.bak`, as in the app).
  - A format error is printed with its variant: `error: cannot open <path>: FormatError::Corrupt: ...`.
  - A command runs as a background-pool job (it may wait for a recompute on the interactive pool).
    Progress lines are `progress: <job>: <message> <n>%` (one rewritten line on a terminal), taken from
    the youngest running job, so a recompute reports its own feature progress.
  - Ctrl+C / Ctrl+Break (`ctrlc` crate) cancels the job's token. A step that cannot be interrupted
    (reading a `.amg`, the final write of a 3MF, `fsync`) is abandoned after 300 ms: the CLI removes
    the `<out>.tmp` files it wrote since it started and exits 130. A command that finishes anyway
    reports its result and its normal exit code.
- **Tests:** `cargo nextest run -p amg-cli -p amg-script` 42 passed, 1 ignored (the 1 GB benchmark);
  clippy `-D warnings` on both crates. The tests build the SCR-07 fixtures
  (`amg-script/tests/common`, included by path).
- **Measured** (Windows 11, machine shared with another worker): Ctrl+Break to exit 130: export
  94-135 ms (14 interrupts), recompute 61-77 ms (7), dev profile, budget 500 ms; abandonment of a job
  that ignores cancel 303 ms; `recompute --save` then reload: 0 computed, 2 / 3 cached.
  **Done-when 5** (release, one run): 1 000 000 084-byte binary STL (20 M triangles, generated torus)
  to a 573 195 119-byte 3MF in **8.01 s** wall (budget 15 s), files on an SSD under the target
  directory, removed afterwards. Command:
  `cargo nextest run -p amg-cli --release --run-ignored only -E 'binary(convert_perf)' --no-capture`
  (`AMG_CLI_PERF_DIR` picks another directory).
- **Deviations:** the JSON snapshots are not copied to `crates/amg-cli/tests/schema/` (§Testing): the
  CLI tests read `crates/amg-script/tests/schema/`, the same reports from one source.
- **Leftovers:** `convert` and `export` use the writers' default `ValidityPolicy::Require`, so a mesh
  that is not watertight cannot be written to 3MF and the CLI has no flag to allow it; a progress
  message can lag behind its percentage (`amg-jobs` limits message updates to 30 Hz); solid
  properties still need INS-10 wired into `ops::properties` (not part of this WP); peak memory of the
  1 GB conversion was not measured.

### 2026-11-29 - SCR-08 (`amg-cli kernel replay | promote | harness`, lane E)
- **Landed** in `amg-cli/src/kernel.rs`, thin wrappers over `amg_brep::capture` and
  `amg_brep::robust::corpus::harness`; `amg-brep` is unchanged. Needs `--features occt`
  (`replay` and `promote` refuse to run without it, exit 1; `harness` still reports setup errors).
  - `kernel replay <dir>... [--json] [--validate] [--robust] [--in-process]`: each path is a dump
    or a capture directory. One line per dump; exit 0 if all are `Reproduced` or `NowSucceeds`,
    1 for a `DifferentFailure`, an unreadable dump or a path that is no directory. Every dump runs
    in a child (hidden `kernel replay-worker`), so a crashing dump is a `Crash` outcome and the
    run goes on.
  - `kernel promote <dump> --corpus <dir> --id <name> [--json]`: prints the case directory
    (`--json`: `{"schema": 1, "id", "case"}`).
  - `kernel harness`: KH-02's command, extended with `--json` (the report, schema 1), `--id`,
    comma-separated `--corpus`, the example's summary tags, usage errors for a bad `--strategy`
    or `--timeout-s` (exit 2), I/O and schema errors now exit 1 (was 2), the baseline is read
    before the run, and Ctrl+C exits 130 writing nothing. Hidden self-test flags
    `--inject-access-violation <id>` and `--inject-hang <id>`.
  - `kernel harness-worker` serves `harness::serve` on stdin/stdout as before, and now ends at
    most 2 s after its input closes, even inside a hanging case (no orphans after Ctrl+C).
- **Deviation:** `replay --json` prints JSON Lines, one `ReplayReport` serialisation per dump
  exactly (Done-when 1), not one document with `"schema": 1` (note §10); a `ReplayReport` has no
  schema field.
- **S20's examples are kept** (Done-when 4). S20 only says they ship until the CLI exists;
  the coordinator decided on 2026-11-29 to keep them (lane A code; Done-when 3 compares with
  `kernel-harness`; they alone offer `list`, `recover` and `show`). Removal is requested under
  S20 Interface changes.
- **Tests:** `tests/kernel.rs` (and one in `tests/interrupt.rs`); `amg-cli` builds the example
  `kernel-harness` as the target `kernel-harness-reference` to compare against it.
  `cargo nextest run -p amg-cli`: 29 passed, 1 ignored; with `--features occt` (OCCT 8.0.1):
  35 passed, 1 ignored. `cargo fmt --all --check`, `cargo clippy --workspace --all-targets` and
  `cargo clippy -p amg-cli --all-targets --features occt` clean with `-D warnings`.
  1. 19 KH-01-shaped dumps (one per `KernelOp` variant of that set): 19 lines, 17 `Reproduced`,
     2 `NowSucceeds` (the injected faults on the real kernel); every `--json` line re-serialises
     to itself and equals the library's report apart from `millis`.
  2. `promote` of all 19 dumps, including the two ids of KH-01's test: case directories byte for
     byte equal to `capture::promote`'s.
  3. Smoke subset, both strategies, 88 records: the report equals the example's once
     `created_utc`, `millis`, `p50_ms` and `p95_ms` are removed. An injected access violation is
     a `Crash` for its two records, all other records are unchanged, the run exits 0; against a
     baseline it exits 1.
- **Measured:** Ctrl+Break during `harness` to exit 130: 137 ms (budget 500 ms).
- **Leftovers:** no per-case progress from `harness` and no cooperative cancel; `replay` has no
  timeout for a hanging dump; `promote` of a dump that still crashes the kernel crashes the CLI
  (all three need `amg-brep` additions, see S20 Interface changes). No `kernel list`/`recover`.

### 2026-12-03 - SCR-01 (pyo3 module, `amalgam` package and wheel, lane E)
- **Landed:** `amg_script::py` behind the cargo feature `python` (pyo3 0.30.1, `abi3-py312`):
  `init_module`, `API_LEVEL = 1`, `#[pymodule] _native`, classes `Document`, `Transaction`,
  `Params`/`Param`, `Timeline`/`Feature`, `Bodies`/`Body`, `registered_kinds()`, `units()` and the
  exception hierarchy `AmalgamError` (`.hint`) > `CommandError`, `FieldError` (`.field`),
  `FeatureFailed` (`.features`), `RecomputeError`, `IoError`, `InspectError`, `NotFoundError`,
  `StaleEntityError`, `Cancelled`. Pure-Python package `crates/amg-script/python/amalgam`
  (`new`, `open`, `api_level`, re-exports, docs), maturin `crates/amg-script/pyproject.toml`
  (`module-name = "amalgam._native"`), Python surface listed under Interfaces. Other features of
  amg-script: `extension-module`, `occt`, `manifold`, `test-features` (amg-doc test kinds, for the
  pytest build only). Without `python` the crate has no pyo3 at all; `cargo clippy --workspace`
  never builds pyo3.
- **Behaviour to know (SCR-02, SCR-03, SCR-09):**
  - Every computing call (`open`, `save`, `recompute`, evaluated reads such as `bodies`, `health`,
    `volume`, `export`, `properties`) runs on a scoped thread with the GIL released; the caller
    wakes every 50 ms, takes the GIL and runs `PyErr_CheckSignals`. A raising handler (Ctrl+C)
    cancels the work's `CancelToken`, joins it and re-raises; the document stays usable
    (`py::blocking::run`). Parameter, timeline and name reads are plain table reads.
  - `with doc.transaction(label)` is an `amg_doc::History` undo group (new, S01 Interface
    changes): steps are visible at once, the block is one undo entry, an exception cancels the
    group (state restored, no redo entry), nesting is flat, `undo`/`redo` inside raise.
  - `doc.apply(cmd | json str | [cmds], label=None)` deserializes the externally tagged
    `Command` JSON; a list is atomic and one entry. `doc.history()` returns the applied entries
    with their commands in the same JSON (round trip tested). Created ids come back as
    `(kind, id)` tuples.
  - Handles (`Param`, `Feature`, `Body`) are live ids, compared by (document, id); a deleted
    target raises `NotFoundError`. `Body` is `(feature, slot)` and survives edits while the body
    exists. Body properties are cached per document revision.
  - `ops::properties` now measures solid bodies (`solid_mass_props`, INS-10; kind `"solid"`, box =
    the shape's box moved by the placement; schema enum extended, `schema` stays 1). This closes
    the SCR-07 leftover. A placeholder solid (test features) still gives `NotFound { what: "solid
    properties" }`; a build without OCCT gives `Inspect(BackendUnavailable)` for real solids.
  - Raw `AddFeature` needs the feature's serde data: `doc.root_component` gives the context;
    `Feature.data` returns `{"kind", "v", "data"}`. The keyword API is SCR-02.
- **Wheel:** `maturin build --release --features extension-module,occt` (features on the command
  line: maturin 1.16 cannot detect an optional pyo3 from the `features` key and fails with
  "unknown binding type"), then `delvewheel repair --add-path C:/Windows/System32 --include
  concrt140.dll`. OCCT and Manifold are static (`x64-windows-amg`); the module imports
  `msvcp140.dll` and `concrt140.dll` (MSVC C++ runtime, not shipped with Python), which the
  repaired wheel bundles; no vcpkg DLL is imported (`mpir.dll` is not reached from amg-script).
  Raw wheel 45 MB `.pyd`, repaired wheel 17.8 MB. `maturin develop` copies the `.pyd` and the dev
  `.pdb` (391 MB) into `python/amalgam/`: they are git-ignored and excluded from the wheel, and the
  CI job uses `maturin build` + `pip install` instead.
- **Done-when evidence** (Windows 11, CPython 3.12.2, machine shared with another worker):
  1. Clean venv on G:, `pip install` of the repaired wheel, then with only `SYSTEMROOT`, `TEMP`,
     `WINDIR` and `PATH=System32;Windows` set: `import amalgam` prints `0.1.0`, api level 1, 71
     registered kinds. Only CPython 3.12 is installed here; **the newest 3.x runs in CI only**
     (new `python` job, matrix `3.12` / `3.x`, `actions/setup-python` v7.1.0).
  2. `crates/amg-script/tests/py/test_doc.py`: 44 tests over every class and method above.
     Test-feature module (dev build): 44 passed. Released wheel in the clean venv: 40 passed,
     4 skipped (the `test.slow`/`test.counter` tests). Includes: `w` 30 → 45 mm on a `solid.box`
     changes the body volume 6000 → 9000 mm³ (1e-9 relative) and undo restores it; a transaction
     is one undo entry; `"10 mm +"` raises `CommandError` with the same text as the command layer's
     `ParamError::Expr`.
  3. `doc.apply({"AddParam": {...}})`: `doc.history()[-1]["commands"]` equals the input dict
     (Command serde), and applying that JSON string to a new document gives the same entry.
  4. Ctrl+C during a 60 s `test.slow` recompute: `_thread.interrupt_main()` (what the SIGINT
     handler does) → `KeyboardInterrupt` after 29-48 ms (median 32, n = 20); a real console event
     (`CTRL_BREAK_EVENT` to a child process, mapped to `KeyboardInterrupt`) 4-62 ms (median 10,
     n = 10); budget 200 ms. The document recomputes normally afterwards (tested).
  5. `python -X importtime -c "import amalgam"` (release wheel, clean venv): first run after
     install 8.0 ms (`amalgam._native` 6.3 ms), ten more runs 6.8-10.3 ms; budget 500 ms. The job
     system starts on first `Document`, not at import.
  6. `THIRD_PARTY.md`: pyo3 (+ build-time crates, target-lexicon Apache-2.0 WITH LLVM-exception),
     maturin, delvewheel (+ pefile, and the bundled MSVC runtime DLLs), pytest; ADR-012 check
     2026-12-03, all permissive.
  - Perf table: a `Param.value` read takes 0.07 µs, `doc.params["w"]` 0.19 µs (median per call,
    release; budget 20 µs).
- **Deviations:** the pytest suite runs against an installed module (wheel or
  `maturin build --profile dev`), not in-process through `tests/python.rs` + `append_to_inittab!`
  (§Testing): that needs the embedding of SCR-03 (`runtime::embed`). The CI `python` job runs it.
  The undo-group API in amg-doc landed here instead of with SCR-03 (journal records still SCR-03).
  CI: `clippy (all features)` now excludes amg-script, which the `python` job lints with all
  features (it needs OCCT and Python).
- **Leftovers:** crash-journal group records (SCR-03); type stubs (SCR-06); `body.mesh()` /
  numpy (SCR-14); measure (SCR-09). `pip install .` from source does not work (maturin binding
  detection, see Wheel); the documented `maturin build` command does. No progress reporting to
  Python yet (long calls are silent but interruptible).

### 2026-12-05 - SCR-09 (selectors, resolutions, Accept match, measure; lane E)
- **Landed:** `amg_script::select` (Interfaces above): `Handle {body, kind, index, revision}`,
  `Selection`, `Filter`, `Order`, `SelectView` over an `Evaluated` + `BrepKernel`, `SelectCache`,
  `entities`, `filter`, `order`, `nearest`, `children`, `to_entity_ref`. `ops::resolutions`,
  `ops::accept_matches` (naming note §7) and `ops::measure` (the S05 request, over
  `inspect::measure`). Python: `Selection` (chainable `kind`, `normal`, `parallel`,
  `perpendicular`, `radius`, `at`, `created_by`, `adjacent`, `faces`/`edges`/`vertices`,
  `nearest`, `largest`, `smallest`, `sort`, `to_refs`; `len`, iteration, index and slice, `in`),
  `Entity` > `Face`/`Edge`/`Vertex`/`FaceGroup` (geometry getters, `distance`, `adjacent`,
  `to_ref`, `valid`), `amalgam.measure(a, b=None)`, `Body.{faces, edges, vertices, face_groups}`,
  `Feature.{resolutions, faces, edges, vertices}`, `Document.accept_matches(feature)`.
- **Behaviour to know:**
  - A handle carries the document's `History::revision` (every edit, undo and redo moves it), not
    `Evaluated::revision` (the design revision, which goes back on undo); `SelectView::new` takes
    it. Any use at another revision is `ScriptError::StaleEntity` / Python `StaleEntityError`,
    checked before anything is computed. `to_ref()` gives the persistent `EntityRef` (`Topo`,
    `key` 0: the feature allocates keys) that survives edits.
  - Geometry is the body's own (component) frame, as `sub_geom` gives it; for bodies of the root
    component that is world space. `measure` places each body at its first placement.
  - Classes, axes and radii come from `Shape::surface` / `curve` (cheap); area, length, centroid
    and box from `sub_geom` (or `sub_geom_all`, rayon-parallel, when a filter needs more than 32
    entities and more than 1/8 of the body); `nearest` and `at` prune with sub-shape boxes
    (`Shape::bbox`, rayon in bulk, no mass properties) and compute exact distances only where a
    box can still win. All cached per body in `SelectCache`. Python keeps one
    cache per revision on the `Document`, so a chain pays extraction once.
  - Orders are total: keys quantised to `round(x / 1e-6)` (naming note §4.3), ties by
    `(body, index)`; identical on 1 and 16 rayon threads.
  - `parallel` / `perpendicular` on edges take line edges only (CadQuery `|Z`: a circle's normal
    is not an edge direction); on faces the plane normal or the cylinder/cone/torus axis.
  - `created_by(feature, role)`: a face whose name starts with `Gen{feature}` or carries an
    `Inst{feature}` event; an edge or vertex whose adjacent faces all are. The mitre edges
    between the four blends of a filleted rectangle count 4 = the fillet's face count.
  - Mesh bodies have only `FaceGroup` handles (non-empty groups; the default group 0 that
    segmentation leaves empty is skipped); solids have no `FaceGroup`. A wrong kind is a
    `Field` error.
  - `accept_matches` re-anchors every record with one resolved entity whose quality is not
    `Exact` or that warned, and whose `current` ref differs, keeping the key; one undoable
    `EditFeature` labelled "Accept match". Errors and ambiguous records are left for a re-pick.
- **Done-when evidence** (Windows 11, release bench, debug-optimized tests; machine shared with the
  GEN-04 worker):
  1. `tests/select.rs::solids::dw1_*`: 40 × 30 × 10 box, Ø5 through-hole, the four top outer edges
     picked by selectors and filleted r = 2. `faces().normal(+z).largest()` is the top face
     (area 36·26 − π·2.5²); `kind(cylinder).radius(2.5)` is exactly the hole face (5 cylinders in
     all); `edges().created_by(fillet)` = 4 = the fillet's face count (`role "Blend"` = 4);
     `nearest(p)` equals brute force (minimum `distance`, ties by index) on 1 000 xorshift points,
     alternating faces and edges.
  2. Clarification (coordinator, 2026-12-05; row text unchanged): TNP-27 (height 40 → 50, the
     corner sphere of a three-edge fillet; refs from `edges().nearest(p)` and
     `faces().kind(sphere)`) resolves the same entities, `Exact`. TNP-11 inserts a 3 mm fillet
     on the same edge before the 5 mm one, so the edge is gone by design: the selector-made ref
     gives exactly the corpus outcome (`NotFound`; `removed_by` is `None` with the S04 fillet,
     no tombstone), never a silent wrong pick, and selector refs to the entities the edit keeps
     (top face, front face, far vertical edge) resolve `Exact` to the same entities.
  3. `dw3_*` (Rust: `filter`, `order`, `nearest`, `children`, `to_entity_ref`, `geometry`,
     `distance`, `measure` after an edit) and `test_handles_go_stale_after_an_edit` (Python, also
     after undo) raise `StaleEntity` / `StaleEntityError`.
  4. `dw4_*`: every selector on a cube and on a 10 × 10-hole plate with many equal areas, two
     builds each, in rayon pools of 1 and 16 threads: identical handle lists.
  5. `benches/select.rs` (`budget/scr-select-10k`, criterion, 20 samples): a 400 × 400 × 10 mm
     plate with 100 × 100 holes (10 006 faces, 30 000+ edges). Mean per chain, **cold** (new
     `SelectCache`: the first selector after an edit) / **warm** (the cache of an earlier
     selector at the same revision, as later steps of a chain and later selectors of a script):
     `faces().normal(+z).largest()` 22.7 ms / 0.84 ms; `faces().kind(cylinder).radius(0.8)`
     3.1 / 1.2 ms; `faces().nearest(p)` 11.0 / 1.1 ms; `faces().largest()` over all faces
     55.6 / 2.7 ms; `edges().parallel(z)` 9.5 / 2.1 ms. Every filter cold and every selector warm
     meets 20 ms; `nearest` prunes with sub-shape boxes (`Shape::bbox`, no mass properties: cold
     was 105 ms through `sub_geom`). **Deviation (coordinator, 2026-12-05; row text unchanged):**
     area/length orders cold are bound by OCCT mass properties: the plate's top and bottom faces
     carry 10 000 inner wires each and the top face's area alone is ~20 ms, `sub_geom_all` over
     every face ~55 ms. Follow-up: SCR-18 (warm the cache in the background after a recompute).
- **Tests:** 36 Rust tests in amg-script with `occt` (10 in `tests/select.rs`, 3 of them
  mesh-only and run without OCCT; unit tests in `select` and `ops::measure`); pytest
  `tests/py/test_select.py` (7 tests) within the 51-test suite, run against `maturin develop
  --features extension-module,occt,test-features` in a venv.
- **Leftovers:** SCR-18 (background cache warm-up, see 5). `section_stats(body, plane)` (open question 1: S05 `section_mesh` from a plane
  handle) is not done: new WP SCR-17. Selectors work in body space; a world-space
  variant for bodies placed in sub-components (one handle per placement) waits for assemblies
  in scripts. `Feature.faces(role)` takes one role tag; no string selector mini-language
  (kept out by note §6).

## Interface changes
Landed with SCR-09 (2026-12-05), additive:
- **Layering (S00 / architecture; coordinator decision 2026-12-05, QUESTIONS #108, pending owner
  confirmation):** new edge `amg-script → amg-brep` (architecture §Crates and §Layering, the
  `amg-testkit` layering allow-list). `amg_script::select` reads surfaces, curves, topology and
  `sub_geom` through the `BrepKernel` trait and the plain `amg_brep::geom` types; no OCCT type is
  named in amg-script. This replaces the SCR-07 line "`amg-script` has no direct `amg-brep` edge".
- **This spec:** `amg_script::select` (Interfaces above; `Filter::{Parallel, Perpendicular}` gained
  `tol_rad`; new `SelectCache`, `SelectView::{with_cache, cache, check, geometry, distance, name}`,
  `nearest`, `ANGLE_TOL`; `SelectView::new` takes the `History::revision` the handles carry);
  `ops::{resolutions, accept_matches, measure}`; Python `Selection`, `Entity`, `Face`, `Edge`,
  `Vertex`, `FaceGroup`, `amalgam.measure`, `Body.{faces, edges, vertices, face_groups}`,
  `Feature.{resolutions, faces, edges, vertices}`, `Document.accept_matches`.
- No change to `amg-doc`, `amg-brep`, `amg-features`, `amg-core` or `amg-mesh`.

Landed with SCR-01 (2026-12-03), additive:
- **S01 (amg-doc, lane E):** `History::{begin_group, end_group, cancel_group, in_group}` and
  `GroupToken` (the 2026-11-08 request below, without the journal records, which stay with SCR-03).
  Recorded in S01 Interface changes.
- **This spec:** `ScriptDoc::{begin_group, end_group, cancel_group, in_group}`; `ops::properties`
  measures solid bodies (`BodyProps.kind` `"solid"`; `tests/schema/props_report.json` enum
  extended, `REPORT_SCHEMA` stays 1); cargo features `python`, `extension-module`, `occt`,
  `manifold`, `test-features` on amg-script.
- **CI (`.github/workflows/ci.yml`):** new `python` job (wheel, clean venv, pytest; 3.12 and 3.x);
  `clippy (all features)` excludes amg-script (linted in the `python` job with OCCT and Python).
Requested with SCR-08 (2026-11-29), lane A: removal of the `amg-brep` examples, `run_isolated`
progress and cancel, `promote` from a report, a `replay_in_child` timeout and shared KH-01 test
calls. Recorded in S20 Interface changes; no code outside `amg-cli` changed.
Landed with SCR-05 (2026-11-28), additive, lane E (`amg-script`, consumer `amg-cli`):
- `ops::export_in(doc, req, ctx: &JobCtx)` and `ops::convert_in(req, jobs, ctx: &JobCtx)`: `export` /
  `convert` under a caller's job context (cancel and progress). The old functions call them with
  `JobCtx::with_token`. A caller that is itself a job must run on the background pool.
- `host::ScriptDoc::save_in(path, opts, ctx: &JobCtx)`: a cancellable `save` with progress.
- No change to `amg-io`, `amg-doc` or `amg-jobs`.

Landed with SCR-07 (2026-11-28):
- **Layering (S00 / architecture; owner decision, QUESTIONS #104, applied pending owner confirmation):**
  new edges `amg-script → amg-io` and `amg-script → amg-mesh` (architecture §Crates and §Layering,
  S00 note, `amg-testkit` layering allow-list). `amg-script` has no direct `amg-brep` or `amg-ui` edge.
- **S01 (lane E):** `Document::recompute_blocking_with(&mut self, &JobSystem, &CancelToken)` added to
  `amg-doc` (additive; recorded in S01 Interface changes).
- **This spec's Interfaces (consumers SCR-05, SCR-01):** `BodyProps.id`, `volume_mm3`, `centroid`,
  `bbox_min` and `bbox_max` are `Option` (the total has no id; an open mesh has no volume; an empty
  mesh has no box); new `ScriptError::Registry`; additive `ScriptDoc::{jobs, warnings}`,
  `ExportRequest::new`, `ConvertRequest::new` (both default to `CoordPrecision::Roundtrip`).
  `ScriptDoc::shadow`, `Mirror*` (SCR-03) and `ops::measure` (SCR-09, needs `select::Handle`) are
  not there yet.

Requests from the 2026-11-08 refinement (additive; owners must confirm):
- **S01 (lane E, same lane):** `History::begin_group(&mut self, label: &str) -> GroupToken` and
  `end_group(&mut self, GroupToken)` (and the same on `Document`): commands applied while a group
  is open merge into one `UndoEntry`; the crash journal records `GroupBegin`/`GroupEnd`. Lands
  with SCR-03; recorded in S01 Interface changes by SCR-03.
- **S01 (lane E, same lane):** `Document::recompute_blocking_with(&mut self, jobs: &JobSystem,
  cancel: &CancelToken) -> Result<(), RecomputeError>`. Today `recompute_blocking` waits on a
  private job handle and cannot be cancelled from outside, which SCR-07's Done-when 6 and Ctrl+C
  need. Lands with SCR-07.
- **S00 / architecture (ADR-level, QUESTIONS #56, decided 2026-11-09):** the edge `amg-ui → amg-script` is recorded in architecture §Layering; still to do in S00 (layering test allow-list) and the roadmap lanes table (`amg-ui::script` for the scripting lane).
- **From S13 (2026-11-08, S13 refinement):** S13 is `Refined`. SCR-12 should add FEM-17 (study run
  job `RunStudy`, `load_results`) to its deps; the Python study API wraps `amg_features::sim::{Study,
  studies, RunStudy, load_results}` (S13 Interfaces). The cantilever study for its Done-when is the
  FEM-04 golden case.
- **S11 (lane D):** `amg-app` links `python3.dll` delay-loaded when its `python` feature is on
  (`/DELAYLOAD:python3.dll` + `delayimp.lib` in `build.rs`), and starts `ScriptRuntime` lazily on
  first console/script use. For SCR-16 (P3): an owned `DialogSchema` variant (`Arc<DialogSchema>`
  instead of `fn() -> &'static DialogSchema`) so UI-05 can render runtime-built dialogs.
- **S04 (lane A):** `FieldKey`s are snake_case Python identifiers (checked by SCR-02's test).
