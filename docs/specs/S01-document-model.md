# S01 — Document model, timeline & persistent naming

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 |
| **Crates** | `amg-doc` |
| **Depends on** | S00 (FND-03 ids/units/errors, FND-04 jobs, FND-07 crash hook); data types from S02 (BREP-02 `Shape`, BREP-05 history), S03 (SK-01 entity/profile keys), S07 (MESH-02 `IndexedMesh`), S08, S09 — stubbed in `amg-doc::stub` until those land |
| **Lane** | E |
| **Parity** | Timeline, parameters, components/bodies browser, undo, save/open |

## Summary
The heart of the app: the design tree (components, bodies, sketches, construction geometry),
the parametric timeline with incremental recompute, parameters with unit-aware expressions,
persistent references to topology (the "topological naming problem"), commands + undo/redo,
and the `.amg` file format.

## Scope
**In:** data model (authored state + evaluated state), ids, persistent snapshots, `Feature`
trait + registry + serialization, timeline (marker, suppression, groups, reorder), recompute
engine (dependency graph, cache keys, health propagation) and its job integration
(snapshot, cancel, supersede, atomic swap), `EntityRef`/`TopoName` types and the resolution
framework, parameters + expression language, `Command` enum + undo/redo + transactions,
direct (no-history) mode, `.amg` file format with versioning/migrations, geometry cache
persistence, autosave + crash journal + recovery, `DocEvent` change notifications,
configurations (P2), opaque extension records for studies/print setups.
**Out:** concrete features (S04, S05 and domain specs; `amg-features`), dialog schemas
(S04 SOL-01), UI (S11; the `DocEvent` → `RenderScene` adapter lives in `amg-ui`), joint
solving and assembly commands beyond the component tree (S06), study data models (S13/S14/S16
store their data through extension records), the persistent-naming *scheme* itself (DOC-11
design note; this spec fixes the framework and provisional types).

## Design

### 1. Authored state vs evaluated state
The draft put geometry, health and caches into the document tree. The refined model splits it:

- **Authored state** (`Design`): everything the user decided — timeline, parameters, component
  tree, occurrences, per-body properties, extension records. Small, serializable, immutable
  snapshots (`DesignSnapshot = Arc<Design>`), the unit of undo and of `design.json`.
- **Evaluated state** (`Evaluated`): everything recompute derives — body geometry, solved
  sketches, construction geometry, naming maps, per-feature health, cache keys. Produced by a
  recompute job from a snapshot, swapped in atomically on the UI thread, never undone (undo
  changes the authored state; recompute then hits the cache, so undo is instant).

```
Document (UI thread)
 ├─ current: DesignSnapshot (Arc<Design>)          ← commands produce new snapshots
 ├─ undo: UndoStack { entries: [ {label, before, after, commands} ], cursor }
 ├─ evaluated: Arc<Evaluated> (revision r)        ← swapped in when a recompute job finishes
 ├─ cache: Arc<GeomCache>                          ← shared with jobs; keyed by CacheKey
 └─ pending: Option<JobHandle<RecomputeResult>>
Design
 ├─ meta: DesignMeta { uuid, name, default units, mode: History|Direct, next_id }
 ├─ params: ParamTable
 ├─ timeline: Timeline { nodes: PVec<FeatureNode>, marker, groups }
 ├─ components: PMap<ComponentId, Arc<Component>>, root: ComponentId
 ├─ occurrences: PMap<OccurrenceId, Arc<Occurrence>>
 ├─ body_props: PMap<BodyId, Arc<BodyProps>>     (name, material, appearance, visible, opacity)
 ├─ baked: PMap<BodyId, BlobRef>                  (direct mode / base feature bodies)
 └─ extensions: PMap<ExtKey, Arc<ExtRecord>>      (studies, print setups … opaque JSON + blobs)
```

**Identity.** All authored ids (`FeatureId`, `ParamId`, `ComponentId`, `OccurrenceId`, `GroupId`,
`ConfigId`) are typed `u64`s allocated from `DesignMeta::next_id` (monotonic, never reused,
persisted in the file). This makes ids stable across save/load without a runtime↔file id map
and keeps recompute deterministic (no random UUIDs in anything that feeds a cache key). Because
ids are never reused, generations are unnecessary. `Uuid` (v7, amg-core) is used only for the
document identity (recovery folder, linked designs ASM-08).
**Derived ids** need no allocation: a body is identified by the feature that created it plus an
output slot (`BodyId { origin: FeatureId, slot: u32 }`), so recompute on a worker thread never
has to mutate authored state to name new bodies. Sketch and construction ids are the ids of
their creating features (`SketchId(FeatureId)`, `ConstructionId(FeatureId)`).

**Snapshots — open question 1 resolved: `imbl`.** Authored collections are persistent ordered
maps/vectors from `imbl` (MPL-2.0), wrapped in crate-private aliases `PMap = imbl::OrdMap`,
`PVec = imbl::Vector` so the backend can be swapped. Values are `Arc`ed so node copies are
pointer copies. Reasons:
- `im` is dead: its repository was archived on 2026-05-03 and RustSec RUSTSEC-2026-0250 (on the
  `im-rc` sibling) recommends the maintained fork **`imbl`** (7.0.x, MSRV 1.85), which also
  fixed OrdMap/Vector bugs and improved HashMap/OrdMap performance relative to `im`.
- `imbl` mutates in place when a node is uniquely owned (copy-on-write at node granularity),
  so the common case — mutate the working copy, snapshot rarely — costs about the same as a
  `BTreeMap`. `clone()` is O(1). `OrdMap::diff()` lets `DocEvent` generation skip shared
  subtrees.
- `rpds` (1.2.1, MPL-2.0, maintained) is a viable alternative (`new_sync()` Arc variants,
  `insert_mut`), but it has no ordered diff and no RRB vector with cheap split/concat (needed
  for timeline reorder). It stays as the fallback behind the alias.
- Per-entity `Arc` copy-on-write over plain `Vec<Arc<T>>` is O(n) per first mutation after a
  snapshot. That is fine at n ≈ 1 000 (≈ 5–20 µs) but grows linearly; the DOC-01 benchmark keeps
  it as the baseline.
- Ordered maps (not hash maps) give deterministic iteration order, so `design.json` output
  and cache keys are byte-stable. **Rule:** no `std::collections::HashMap`/`HashSet`
  iteration in anything that feeds serialization, cache keys or event order.

DOC-01 still ships a criterion benchmark (`imbl` vs `rpds` vs `Arc<Vec<Arc<T>>>`, 10³/10⁴/10⁵
entries; clone, 1 mutation after a clone, 100 mutations, ordered iteration, diff). If `imbl`
misses the < 1 µs snapshot / < 5 µs single-mutation targets at 10⁴ entries, switch the alias
and record why in the Refinement log.

**Geometry stubs.** `amg-doc` depends on domain crates for their data types only. Until a
domain type exists, `amg-doc::stub` defines a placeholder with the same name. Each stub is
replaced by a re-export when the owning WP lands: BREP-02 (`Shape`), SK-01 (`SketchGeom`,
`SketchEntityKey`, `ProfileKey`), MESH-02 (`IndexedMesh`), IMP-01 (`SdfGraph`), FRM-01
(`SubdMesh`).

### 2. Features, timeline, registry
- `Timeline { nodes: PVec<FeatureNode>, marker: usize, groups: PMap<GroupId, Group> }`.
  `marker` = number of nodes that are rolled forward; nodes at index ≥ marker are not computed
  (Fusion rollback). Nodes are immutable `Arc<dyn Feature>`; editing replaces the `Arc`.
- `FeatureNode { id, feature, suppressed, group, name, context: ComponentId }`. Health is
  **not** stored in the node: it is evaluated state (`NodeEval`), so undo never fights recompute.
- **Ordering rule:** a feature may depend only on features earlier in the timeline. `MoveFeature`
  validates this against `inputs()` and fails with `CommandError::WouldBreakDependency`.
- **Registry — `inventory` + explicit registration records, no `typetag`.** Each feature type
  submits a `FeatureRegistration` (kind string, current schema version, deserializer, migration
  fn) with `amg_doc::register_feature!`. `typetag` (which itself sits on `inventory`) was
  rejected because it gives no per-type version/migration hook and no way to keep an unknown
  kind as raw data. With the registry, a file containing a kind this build doesn't know loads
  as `UnknownFeature { kind, version, raw }` (health `Error(UnknownKind)`) and saves back
  byte-identical. Duplicate kinds are a startup error.
- **Linker caveat:** `inventory` only sees code that is linked. A crate whose symbols are never
  referenced can be dropped, and its features silently vanish. Every crate that registers
  features exports `pub fn link() {}`, and the binaries (`amg-app`, `amg-cli`, `amg-script`)
  call `amg_features::link()`. A test asserts the expected kinds are present.
- **Serialization:** `FeatureBox` (newtype over `Arc<dyn Feature>`) implements serde through
  the registry as `{"kind": "...", "v": 3, "data": {...}}`. Feature structs derive
  `Serialize/Deserialize` and get `to_json()` from a blanket impl in `register_feature!`.
  Feature structs must not contain hash maps (use `BTreeMap`); `f64` fields are allowed
  (`serde_json` uses shortest round-trip formatting via `ryu`, which is deterministic).

### 3. Recompute engine
**Dependencies.** A feature declares `inputs()`: bodies it reads (`Dependency::Body(BodyId)`),
entities (`Dependency::Entity(EntityRef)`), sketches, construction, occurrences, plus every
`Expr` it uses (parameter dependencies are derived from them). A body read by feature *F*
means "the state of that body just before *F*", i.e. the output of the last earlier
non-suppressed feature that wrote it. The engine builds this producer map in one linear pass.
A feature that reads bodies it can't list (extrude "All", a feature pattern's seeds) declares a
scope instead, `context_reads() -> Option<ContextBodies>` (DOC-15): the context component, a
named component, or every body.

**Cache keys (constructive traces).** For each node in timeline order:
```
key(F) = blake3( ENGINE_SALT ‖ kind ‖ schema_version ‖ canonical_json(F)
                ‖ for each Expr param p used: p.name ‖ value_bits(p)
                ‖ for each input: key(producer of that input state)
                ‖ context component transform bits ‖ compute mode )
```
- `ENGINE_SALT` = `amg-doc` geometry-format constant ‖ `amg_brep::kernel_version()` ‖
  tolerance settings. A kernel upgrade invalidates every cache; nothing is silently reused.
- `value_bits`: `f64::to_bits` after normalising `-0.0 → 0.0`; NaN is an evaluation error and
  never reaches a key.
- Upstream *keys*, not upstream *geometry content*, are chained (Mokhov, Mitchell & Peyton
  Jones, *Build systems à la carte*, ICFP 2018: "constructive traces"). Hashing B-rep content
  for early cutoff costs more than it saves at our feature counts. Early cutoff is a possible
  later optimisation (DOC-12 notes).
- blake3 output is 256 bits, used in full. A collision would mean silently wrong geometry, so
  64-bit hashes are not acceptable.

Editing feature *k* changes `key(k)`. Only nodes whose keys transitively include it miss the
cache; every other node hits. This is the incremental property DOC-03 tests with counters.

**Cache.** `GeomCache`: an in-memory map `CacheKey → Arc<FeatureOutput>` behind a `Mutex`, LRU by
estimated bytes (default 2 GiB budget, a preference). It is shared by the UI thread and jobs.
Entries are immutable, so readers never contend for long. Preview-mode outputs (`ComputeMode::Preview`)
use keys of their own and are never persisted.

**Evaluation pass.** The pass walks nodes `0..marker` in order:
- Suppressed node → `Health::Suppressed`; its outputs pass through unchanged.
- Cache hit → reuse the output.
- Otherwise call `compute(ctx)`.

Independent subgraphs may later run in parallel (an OCCT per-shape-graph lock exists in S02).
DOC-03 is sequential; parallel evaluation is a follow-up once profiles justify it.

**Health propagation (Fusion behaviour).** A failing feature never aborts the pass:
- `Health::Error`: the feature has **no effect**. Bodies it would have modified pass through
  unmodified, and bodies it would have created don't exist.
- A downstream feature whose input body doesn't exist, or whose `EntityRef` doesn't resolve,
  gets its own `Error` with `ErrorCause::Upstream(FeatureId)` or `ErrorCause::Resolve(..)`.
- Warnings (fingerprint-only match, healed shape, preview fallback) are `Health::Warning(Vec<Diagnostic>)`.
- The timeline shows the first failing feature as red and dependants as red-with-cause.

**Job integration (DOC-12).**
- `Document::poll()` runs once per UI frame and never blocks. If `current.revision` is newer than
  the evaluated revision, it cancels the running job (`JobHandle::cancel`), then spawns
  `RecomputeJob { snapshot, revision, cache, mode }` on `amg-jobs`.
- Cancellation is cooperative. `RecomputeCtx::check_cancelled()` is called by the engine between
  features and by features inside long loops. Outputs of features that finished before the
  cancel stay in the cache, so the superseding job reuses them.
- A finished job whose revision is no longer current is dropped. Otherwise `poll` swaps
  `evaluated` (one `Arc` store) and emits `DocEvent`s. Progress is per feature (`i / n` plus the
  feature name), plus whatever the feature itself reports.
- Headless callers (CLI, Python, tests) use `Document::recompute_blocking()`, which must not be
  called on the UI thread (debug assertion via a thread-local "UI thread" marker set by
  `amg-app`).

**Threading requirement on geometry.** `Evaluated` and `GeomCache` cross threads in `Arc`s, so
every geometry payload must be `Send + Sync`. S02 currently says OCCT objects are "Send but not
Sync" (tessellation mutates the shape). **Interface request to S02:** `amg_brep::Shape` must be
an immutable, `Sync` handle that serialises internally any operation that mutates OCCT state
(tessellation cache, BRepMesh). Until then, `BodyGeom::Solid` wraps it in a mutex.

### 4. Persistent naming (framework here, scheme in DOC-11)
Features never store face/edge/vertex indices. They store `EntityRef`s (see Interfaces), whose
topological variant is a `TopoRef { body, kind, name: TopoName, fingerprint }`.

- **Element map.** For every evaluated solid body the engine keeps `BodyNaming`: for each
  in-shape sub-shape index (S02 `TopTools_IndexedMapOfShape` order) the `TopoName` of that
  element. This is the same idea as FreeCAD 1.0's element map (realthunder's mitigation,
  merged in FreeCAD 1.0, Nov 2024). The framework stores and resolves names but does not know
  how a given feature generates them.
- **Ingestion.** Features build `BodyNaming` from `amg_brep::ShapeHistory`
  (generated/modified/deleted, BREP-05) through `NamingBuilder`, plus feature-specific roles
  (e.g. `Extrude/Lateral from SketchCurve`). Per-feature naming rules are a DOC-11 deliverable.
- **Resolution (`RecomputeCtx::resolve`).** Stages:
  1. Exact name match → `MatchQuality::Exact`.
  2. Name match with several candidates (split) → pick by fingerprint proximity →
     `Disambiguated`, a warning if the margin is small.
  3. Fingerprint-only match within tolerance → `FingerprintOnly` (always a warning).
  4. Otherwise `ResolveError` → feature error; the user re-picks.

  **Hard rule:** the resolver must never return a wrong match silently. When unsure, it returns
  an error or a warning.
- Mesh bodies are referenced by face-group id + fingerprint (`TopoKind::FaceGroup`). Implicit
  and form bodies have no sub-entity references (body-level only).
- **Provisional:** the types in Interfaces are enough for S03 (projection), S04 (feature
  inputs), S06 (joint origins) and S13 (BC mapping) to write code against. Their *contents* (the
  `NameSeg` grammar, fingerprint fields and tolerances) may change when DOC-11 is accepted.
  Callers treat `TopoName` as opaque and only go through `resolve()`.
- **Prior art for DOC-11:**
  - Kripac, *A mechanism for persistently naming topological entities in history-based
    parametric solid models*, CAD 29(2), 1997.
  - Marcheix & Pierra, *A survey of the persistent naming problem*, SMA 2002.
  - Farjana & Han, *Mechanisms of persistent identification of topological entities in CAD
    systems: a review*, Alexandria Eng. J. 2018.
  - FreeCAD 1.0 element map / `MappedName` (`src/App/ElementMap*`,
    realthunder/FreeCAD_assembly3 wiki "Topological Naming").
  - Onshape deterministic ids + queries.
  - CadQuery / build123d selectors.
  - OCCT `TNaming` (OCAF).

### 5. Parameters & expression language
**Parameter types.**
- `ParamTable` holds `Param { id, name, expr: ExprSrc, kind: User | Model { owner: FeatureId },
  unit: Option<UnitSpec>, comment, favorite }`.
- **Model parameters (Fusion behaviour).** Every `Expr` field of a feature becomes a model
  parameter `d<n>` when the feature is added. `AddFeature` walks `Feature::exprs_mut()`,
  creates a model parameter for each `Expr::Inline(src)`, and rewrites the field to
  `Expr::Param(id)`. So every dimension is listed and editable in the Parameters dialog
  (UI-12), and features only ever hold `Expr::Param`.
- Deleting a feature turns its model parameters into user parameters if anything else still
  references them. Otherwise they are deleted with the feature.
- Evaluated values (`ParamValues`) are computed on the UI thread at commit time (cheap; target
  below). A bad expression is rejected by the command immediately and never reaches recompute.

**Decision: a hand-written lexer + Pratt parser, no crate.** Reasons:
- `evalexpr` is AGPL-3.0 since its recent major versions (13.x; older versions were MIT), and
  it has no units.
- `meval` and `fasteval` are unmaintained and have no dimensional analysis.
- None of them supports Fusion-style unit literals, reserved unit identifiers or rename
  refactoring.
- The grammar is about 300 lines of Rust and is fully under our control (error spans for the
  expression input widget, UI-05).

**Grammar (EBNF).** Whitespace is insignificant except as a token separator.
```
expr     = sum ;
sum      = product , { ("+" | "-") , product } ;
product  = unary , { ("*" | "/") , unary } ;
unary    = ("-" | "+") , unary | power ;
power    = quantity , [ "^" , unary ] ;                (* right-associative *)
quantity = fraction , [ unit_expr ]                     (* "10 mm", "1/4 in", "2.5e3 N" *)
         | primary ;
fraction = number , [ "/" , number ] ;                  (* literal/literal only, binds before the unit *)
unit_expr= unit , { ("*" | "/") , unit } , [ "^" , int ] ;   (* "N/mm^2", "kg*m" *)
primary  = number | ident | call | "(" , expr , ")" ;
call     = ident , "(" , [ expr , { "," , expr } ] , ")" ;
number   = digit , { digit } , [ "." , { digit } ] , [ ("e" | "E") , [ "+" | "-" ] , digit , { digit } ] ;
ident    = (letter | "_") , { letter | digit | "_" } ;
```
**Semantics.**
- Unit names (`mm cm m um in ft deg rad kg g N kN MPa GPa Pa s K degC …`, taken from the
  amg-core unit table) are **reserved identifiers**. They can't be parameter names, and a bare
  unit evaluates to one of that unit, so `(a + b) * 1 mm` and `d1 / 5 mm` work.
- `1/4 in` is the literal 0.25 in, not 1/(4 in).

**Dimensions.**
- `Dim` = integer exponents over [L, M, T, Θ, I, N, J, A]. Angle (A) is a pseudo-base, so
  length/angle mix-ups are caught (Fusion also treats angles as their own unit kind).
- Values are stored in the internal coherent system: mm, kg, s, K, A, mol, cd, rad.
- `+`/`-` require equal `Dim`. `*` and `/` combine dimensions.
- `^` needs a dimensionless exponent; a dimensioned base also needs an integer-valued exponent.
- Dimensions are checked during evaluation (all values are known), with the span of the
  offending node.
- Affine units (`degC`, `degF`) are allowed only as the sole unit of an entire expression;
  temperature differences use K.

**Bare numbers.**
- A bare numeric literal as a whole expression in a typed field takes the document default unit
  of that field's dimension (`10` in a length field = 10 mm).
- Inside `+`/`-` next to a length or angle operand it does the same (`d1 + 5` = d1 + 5 mm),
  which matches Fusion's lenient behaviour. This leniency is owner question 3. A strict mode is
  one flag.

**Functions and constants.**
- `sin cos tan` take an angle or a dimensionless value (radians).
- `asin acos atan atan2` return an angle.
- `sqrt` needs even dimension exponents; `abs` keeps the dimension; `hypot`.
- `min max` take arguments of equal dimension.
- `floor ceil round sign exp ln log10 pow` take dimensionless arguments only (users write
  `floor(d1 / 5 mm) * 5 mm`). This deliberately avoids "round in which unit?" ambiguity.
- Constants: `PI`, `pi`, `E`.

**References and cycles.**
- Parameter references bind by name at parse time, to `ParamId`.
- On `SetParamExpr` the table checks for a cycle: DFS from the new references back to the
  parameter → `ExprError::Cycle(path)`. Evaluation runs in topological order (Kahn).
- `RenameParam` rewrites the source text of every referencing expression through token spans,
  so expressions stay human-readable.

**Formatting.** `Quantity::format(unit, precision)` delegates to amg-core's unit formatter.

### 6. Commands, undo/redo, transactions
- `Command` (serde, closed enum in `amg-doc`; see Interfaces) is the **only** mutation path, and
  the Python API mirrors it 1:1. Domain lanes add *feature types*, never commands.
- **Undo decision: snapshot-based, not inverse commands.** With persistent collections a
  snapshot is an `Arc` clone, and an undo entry shares all unchanged structure with its
  neighbours. Inverse commands would need a correct hand-written inverse for every command,
  including cascades (deleting a feature converts model parameters, invalidates refs, and so on),
  and every such inverse is a source of undo bugs.
  - Each entry is `UndoEntry { label, before, after, commands }`.
  - Undo sets `current = before`; redo sets `current = after`. Both are O(1).
  - The recompute that follows hits the cache, because keys are pure functions of authored state.
  - Depth limit: 500 entries by default. Older entries are dropped (memory is bounded by shared
    structure, typically kilobytes per entry, because geometry is not in the authored state).
- `commands` is kept for the crash journal (§8), macro recording and scripting history.
- **Transactions:** `doc.transaction("Fillet")` groups several commands into one undo entry.
  An error inside rolls back to `before`. Tool previews run on a scratch snapshot (`Design`
  clone + `ComputeMode::Preview`) and never touch the undo stack.
- Undo history is not saved in the file (Fusion doesn't either; owner question 4).

### 7. Direct mode
- `DesignMode::Direct`: new features compute once, their outputs are baked
  (`Design::baked: BodyId → BlobRef`) and the node is dropped (no timeline).
- History→Direct bakes every evaluated body and clears the timeline (one undoable command).
- Direct→History creates a single `BaseFeature` node holding the baked bodies (Fusion's "base
  feature") and starts a fresh timeline after it.
- Baked bodies are stored in `bodies/` in the file and keep their `BodyId`s, so body properties
  and extension references survive the switch.

### 8. File format, versioning, caches, recovery
**Container.** Zip (`zip` crate). Entries:

| Entry | Content | Compression |
|---|---|---|
| `manifest.json` | `{ "format": "amalgam", "format_version": N, "app_version", "created_by", "entries": {name: blake3} }` | deflate |
| `design.json` | the serialized `Design` | deflate |
| `bodies/<body-id>.<ext>` | baked bodies; imported meshes (MESH binary from S07, `.brep` from S02) | deflate (mesh) / store |
| `cache/index.json` + `cache/<key-hex>.<ext>` | persisted `GeomCache` outputs for every timeline node, salted (`ENGINE_SALT` stored in the index) | store / deflate |
| `ext/<key>/…` | extension records' blobs (study results, print setups) | per record |
| `thumbnail.png` | headless render (RND-09) when available | store |

**Versioning and migration.**
- `format_version` (document level) and per-feature `v` (per kind) are separate.
- Document migrations form a chain `fn(serde_json::Value) -> Result<Value, MigrationError>`,
  one step per version: `v1→v2→…→current`, applied to the raw JSON before typed
  deserialization.
- Feature migrations run inside the registry: `migrate(from_v, raw)`.
- A file newer than this build → `FormatError::TooNew`. We never guess at it, and the file stays
  untouched.
- Every migration step has a fixture file in `tests/fixtures/format/vN.amg` and a test that
  loads it. Fixtures are never edited once committed.

**Errors that explain themselves.**
- Zip CRC mismatch or a manifest blake3 mismatch → `FormatError::Corrupt { entry }`.
- A JSON error reports the JSON path through `serde_path_to_error`
  (`design.timeline.nodes[12].data.extent: invalid type`).
- A missing feature kind → `UnknownFeature`; the file still loads.
- A missing or stale cache → silent recompute.

**Safe save.**
- Write to `<name>.amg.tmp` in the same directory, flush and `sync_all`, then rename over the
  target (`std::fs::rename` replaces atomically on NTFS/ext4).
- The previous file is kept as `<name>.amg.bak` (preference, on by default).
- Serialization runs on a job against a snapshot, so the UI never blocks. Only the final rename
  is reported back.

**Opening without recompute.**
- On open, `cache/index.json` seeds `GeomCache` lazily. Entries load on first hit, and only if
  the stored salt equals the running `ENGINE_SALT`.
- With a complete cache, opening a design deserializes geometry and computes nothing.
- "Save compact" omits `cache/` (owner question 2: default).

**Autosave and crash recovery (DOC-14).**
- **Journal.** After every committed undo entry, its `commands` are appended as one JSON line to
  `<recovery>/<doc-uuid>/journal.jsonl`. This is cheap and runs on a background writer thread.
- **Recovery snapshot.** Every N minutes (default 5, preference) when dirty, a background job
  writes `<recovery>/<doc-uuid>/snapshot.amg` (compact, no caches) and truncates the journal.
- **Recovery** = load the snapshot + replay the journal through `Document::apply`.
- **Lock.** A `lock` file is held open with `File::try_lock` (std, Rust ≥ 1.89) while the
  document is open. At startup, recovery folders whose lock can be acquired belong to dead
  sessions → offer a restore.
- A clean close deletes the folder.
- FND-07's panic hook calls `RecoveryHook::flush()` (the journal is already on disk; this just
  syncs it).
- The recovery directory is passed in by the app (`%LOCALAPPDATA%\Amalgam\recovery` on Windows,
  `$XDG_STATE_HOME/amalgam/recovery` on Linux). `amg-doc` doesn't hard-code paths.

### 9. Change events
- `DocEvent`s are generated on the UI thread only, at two points:
  - **Commit/undo/redo:** `OrdMap::diff` of the authored maps before and after.
  - **Evaluated swap:** comparing `Arc::ptr_eq` of body geometry before and after, and health
    changes.
- Consumers pull them with `Document::drain_events()` once per frame. There is no channel and
  no callback, so there are no re-entrancy problems with egui.
- Events carry ids only, never geometry. The `amg-ui` adapter reads the new geometry from
  `Document::evaluated()` and updates `RenderScene` (S10), so `amg-render` never sees
  `amg-doc` types.
- **Minimality:** an unchanged body (same `Arc`) produces no event. A properties-only change
  produces `BodyPropsChanged`, not `BodyGeometryChanged`.

### 10. Configurations (P2, DOC-10)
- `ConfigTable { configs: PMap<ConfigId, Config>, active }`. A `Config` overrides parameter
  expressions and suppression flags.
- Activating a config is a command. The overrides apply to the snapshot fed to recompute, so
  each configuration has its own cache keys and switching back is a cache hit.
- As built (DOC-10): `Config { name, params: BTreeMap<ParamId, String>, suppressed:
  BTreeMap<FeatureId, bool> }`; `Design::effective()` applies the active config to a copy and
  `recompute` runs on that copy. See the 2026-10-23 DOC-10 refinement-log entry.

### 11. Extension records
- Studies (S13/S14), print setups (S16) and similar state live outside the timeline as
  `ExtRecord { kind, version, data: serde_json::Value, blobs: Vec<BlobRef> }` under an `ExtKey`.
- Owning crates register `ExtRegistration { kind, version, migrate }` (`inventory`, like
  features) and get undo, save/load, migration and events (`ExtChanged`) for free.
- `amg-doc` never interprets `data`.

## Interfaces
Provisional Rust signatures. Exact names may change during implementation, but the shapes are
what other lanes code against. Types marked *(stub)* are re-exports once the owning WP lands.

```rust
// ===== ids (amg-doc::id) =====
macro_rules! typed_id { ($($n:ident),*) => {$(
    #[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
    #[serde(transparent)] pub struct $n(pub u64);
)*}}
typed_id!(FeatureId, ParamId, ComponentId, OccurrenceId, GroupId, ConfigId);

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct BodyId { pub origin: FeatureId, pub slot: u32 }
pub type BodyRef = BodyId;                       // name used in S04
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SketchId(pub FeatureId);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ConstructionId(pub FeatureId);
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ExtKey { pub kind: String, pub id: u64 }
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Revision(pub u64);                    // bumps on every authored change

// ===== authored state (amg-doc::model) =====
pub type DesignSnapshot = Arc<Design>;
#[derive(Clone)]
pub struct Design { /* fields per §1; persistent maps are crate-private */ }
impl Design {
    pub fn meta(&self) -> &DesignMeta;
    pub fn root(&self) -> ComponentId;
    pub fn component(&self, id: ComponentId) -> Option<&Component>;
    pub fn components(&self) -> impl Iterator<Item = (ComponentId, &Component)> + '_;
    pub fn occurrence(&self, id: OccurrenceId) -> Option<&Occurrence>;
    pub fn body_props(&self, id: BodyId) -> BodyProps;          // default if never set
    pub fn timeline(&self) -> &Timeline;
    pub fn params(&self) -> &ParamTable;
    pub fn ext(&self, key: &ExtKey) -> Option<&ExtRecord>;
    pub fn revision(&self) -> Revision;
}
pub struct DesignMeta { pub uuid: Uuid, pub name: String, pub mode: DesignMode,
                        pub default_units: UnitPrefs, pub tolerance: Tolerance }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DesignMode { History, Direct }
pub struct Component { pub name: String, pub children: Vec<OccurrenceId>, pub joints: Vec<JointId /* S06 */> }
pub struct Occurrence { pub component: ComponentId, pub parent: ComponentId, pub transform: Transform,
                        pub grounded: bool, pub visible: bool, pub name: Option<String> }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BodyProps { pub name: Option<String>, pub material: Option<MaterialKey /* S17 */>,
                       pub appearance: Option<AppearanceKey /* S17 */>, pub visible: bool, pub opacity: f32 }

// ===== evaluated state (amg-doc::eval) =====
pub struct Evaluated {
    pub revision: Revision,
    /* crate-private maps */
}
impl Evaluated {
    pub fn body(&self, id: BodyId) -> Option<&Arc<EvalBody>>;
    pub fn bodies(&self) -> impl Iterator<Item = (BodyId, &Arc<EvalBody>)> + '_;
    pub fn sketch(&self, id: SketchId) -> Option<&Arc<SketchGeom /* stub: S03 */>>;
    pub fn construction(&self, id: ConstructionId) -> Option<&ConstructionGeom>;
    pub fn node(&self, id: FeatureId) -> Option<&NodeEval>;
}
pub struct EvalBody { pub component: ComponentId, pub geom: BodyGeom, pub naming: Option<Arc<BodyNaming>> }
#[derive(Clone)]
pub enum BodyGeom {                       // all payloads Send + Sync (§3)
    Solid(amg_brep::Shape),              // stub until BREP-02
    Mesh(Arc<amg_mesh::IndexedMesh>),     // stub until MESH-02
    Implicit(Arc<amg_implicit::SdfGraph>),// stub until IMP-01
    Form(Arc<amg_subd::SubdMesh>),        // stub until FRM-01
}
pub enum ConstructionGeom { Plane(Plane), Axis(Line3), Point(Point3) }
pub struct NodeEval { pub health: Health, pub key: Option<CacheKey>, pub duration: Duration }
#[derive(Clone, Debug, PartialEq)]
pub enum Health { Ok, Warning(Vec<Diagnostic>), Error(Diagnostic), Suppressed, RolledBack }
#[derive(Clone, Debug, PartialEq)]
pub struct Diagnostic { pub message: String, pub cause: Option<ErrorCause>, pub entities: Vec<EntityRef> }
#[derive(Clone, Debug, PartialEq)]
pub enum ErrorCause { Upstream(FeatureId), Resolve(ResolveError), Expr(ParamId), UnknownKind(String) }

// ===== features (amg-doc::feature) =====
pub trait Feature: Send + Sync + std::fmt::Debug + std::any::Any {
    /// Registered kind, e.g. "solid.extrude". Stable forever; used in files.
    fn kind(&self) -> &'static str;
    /// Everything this feature reads (excluding params; those come from `exprs`).
    fn inputs(&self) -> Vec<Dependency>;
    fn exprs(&self) -> Vec<&Expr>;
    fn exprs_mut(&mut self) -> Vec<&mut Expr>;
    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError>;
    /// Provided by `register_feature!` (serde_json of Self).
    fn to_json(&self) -> serde_json::Value;
    fn as_any(&self) -> &dyn std::any::Any;
}
#[derive(Clone, Debug)]
pub struct FeatureBox(pub Arc<dyn Feature>);       // Serialize/Deserialize via registry
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Dependency {
    Body(BodyId), Entity(EntityRef), Sketch(SketchId), Construction(ConstructionId),
    Occurrence(OccurrenceId), Feature(FeatureId),
}
/// Bodies read without being listed (`Feature::context_reads`, DOC-15; default `None`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ContextBodies { Context, Component(ComponentId), All }
// trait Feature: fn context_reads(&self) -> Option<ContextBodies> { None }
#[derive(Default)]
pub struct FeatureOutput {
    pub bodies: Vec<BodyChange>,
    pub sketch: Option<Arc<SketchGeom>>,
    pub construction: Option<ConstructionGeom>,
    pub warnings: Vec<Diagnostic>,
}
pub struct BodyChange { pub id: BodyId, pub change: BodyChangeKind }
pub enum BodyChangeKind { Created { geom: BodyGeom, naming: Option<BodyNaming> },
                          Modified { geom: BodyGeom, naming: Option<BodyNaming> }, Deleted }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ComputeMode { Full, Preview }

pub struct RecomputeCtx<'a> { /* snapshot, partial evaluated state, cache, job ctx */ _p: PhantomData<&'a ()> }
impl<'a> RecomputeCtx<'a> {
    pub fn feature_id(&self) -> FeatureId;
    pub fn context(&self) -> ComponentId;
    pub fn mode(&self) -> ComputeMode;
    pub fn tolerance(&self) -> &Tolerance;
    pub fn eval(&self, e: &Expr) -> Result<Quantity, FeatureError>;
    pub fn eval_length(&self, e: &Expr) -> Result<f64, FeatureError>;   // mm
    pub fn eval_angle(&self, e: &Expr) -> Result<f64, FeatureError>;    // rad
    pub fn eval_scalar(&self, e: &Expr) -> Result<f64, FeatureError>;
    pub fn body(&self, id: BodyId) -> Result<&BodyGeom, FeatureError>;  // state before this feature
    pub fn naming(&self, id: BodyId) -> Option<&BodyNaming>;
    pub fn sketch(&self, id: SketchId) -> Result<&SketchGeom, FeatureError>;
    pub fn construction(&self, id: ConstructionId) -> Result<&ConstructionGeom, FeatureError>;
    pub fn resolve(&self, r: &TopoRef) -> Result<Resolved, ResolveError>;
    pub fn new_body_id(&self, slot: u32) -> BodyId;                     // BodyId{origin: self, slot}
    pub fn progress(&self, fraction: f32, msg: &str);
    pub fn check_cancelled(&self) -> Result<(), FeatureError>;
}

#[derive(thiserror::Error, Debug, Clone, PartialEq)]
pub enum FeatureError {
    #[error("input {0:?} is not available")] MissingInput(Dependency),
    #[error(transparent)] Resolve(#[from] ResolveError),
    #[error(transparent)] Expr(#[from] ExprError),
    #[error("invalid value for {field}: {msg}")] InvalidValue { field: &'static str, msg: String },
    #[error("geometry kernel failed: {0}")] Kernel(String),
    #[error("cancelled")] Cancelled,
}

// ===== registry =====
pub struct FeatureRegistration {
    pub kind: &'static str,
    pub version: u32,
    pub deserialize: fn(serde_json::Value) -> Result<Arc<dyn Feature>, serde_json::Error>,
    pub migrate: fn(from_version: u32, raw: serde_json::Value) -> Result<serde_json::Value, MigrationError>,
}
inventory::collect!(FeatureRegistration);
/// `register_feature!(Extrude, "solid.extrude", version = 1, migrate = extrude_migrate);`
#[macro_export] macro_rules! register_feature { /* submits FeatureRegistration + impls to_json/as_any helper */ }
pub fn registry() -> &'static FeatureRegistry;   // built once; duplicate kind → panic at startup
impl FeatureRegistry {
    pub fn get(&self, kind: &str) -> Option<&'static FeatureRegistration>;
    pub fn kinds(&self) -> impl Iterator<Item = &'static str> + '_;
}
#[derive(Debug)]
pub struct UnknownFeature { pub kind: String, pub version: u32, pub raw: serde_json::Value }  // impl Feature: always errors

// ===== timeline =====
pub struct Timeline { /* nodes: PVec<FeatureNode>, marker, groups */ }
impl Timeline {
    pub fn len(&self) -> usize;
    pub fn marker(&self) -> usize;
    pub fn nodes(&self) -> impl Iterator<Item = &FeatureNode> + '_;
    pub fn node(&self, id: FeatureId) -> Option<(usize, &FeatureNode)>;
    pub fn group(&self, id: GroupId) -> Option<&Group>;
}
#[derive(Clone, Debug)]
pub struct FeatureNode { pub id: FeatureId, pub feature: FeatureBox, pub suppressed: bool,
                         pub group: Option<GroupId>, pub name: Option<String>, pub context: ComponentId }
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Group { pub name: String, pub collapsed: bool }

// ===== cache =====
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct CacheKey(pub [u8; 32]);                 // blake3
pub struct GeomCache { /* Mutex<LruByBytes<CacheKey, Arc<FeatureOutput>>> */ }
impl GeomCache {
    pub fn new(budget_bytes: u64) -> Arc<Self>;
    pub fn get(&self, k: &CacheKey) -> Option<Arc<FeatureOutput>>;
    pub fn insert(&self, k: CacheKey, v: Arc<FeatureOutput>);
}

// ===== persistent naming (amg-doc::naming) — PROVISIONAL until DOC-11 is accepted =====
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum EntityRef {
    Body(BodyId),
    Topo(TopoRef),
    SketchCurve { sketch: SketchId, curve: SketchEntityKey /* stub: S03 SK-01 */ },
    SketchPoint { sketch: SketchId, point: SketchEntityKey },
    Profile { sketch: SketchId, profile: ProfileKey /* stub: S03 SK-06 */ },
    Construction(ConstructionId),
    /// Entity seen through an occurrence path (assemblies, S06 joint origins).
    InContext { path: Vec<OccurrenceId>, target: Box<EntityRef> },
}
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct TopoRef { pub body: BodyId, pub kind: TopoKind, pub name: TopoName,
                     pub fingerprint: Option<GeomFingerprint> }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TopoKind { Face, Edge, Vertex, FaceGroup /* mesh bodies */ }
/// Opaque to callers; grammar defined by DOC-11.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TopoName(Arc<[NameSeg]>);
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum NameSeg {
    Generated { feature: FeatureId, role: Role, from: Option<NameSource> },
    Modified  { feature: FeatureId },
    Split     { index: u32 },
    Merged    { with: Vec<TopoName> },
}
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Role { pub tag: Cow<'static, str>, pub index: u32 }   // e.g. ("Lateral", 0), ("EndCap", 0)
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum NameSource { SketchCurve { sketch: SketchId, curve: SketchEntityKey }, Topo(TopoName) }
/// Hash/Eq use quantised values (tolerance from DOC-11), so refs are hashable.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GeomFingerprint { pub class: GeomClass, pub measure: f64 /* area | length | 0 */,
                             pub centroid: Point3, pub axis: Option<Vec3>, pub bbox: Aabb3 }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum GeomClass { Plane, Cylinder, Cone, Sphere, Torus, BSpline, Other, Line, Circle, Ellipse, Curve, Point }
/// Element map of one evaluated body: index = amg-brep in-shape index of that sub-shape.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct BodyNaming { pub faces: Vec<TopoName>, pub edges: Vec<TopoName>, pub vertices: Vec<TopoName> }
pub struct NamingBuilder { /* DOC-06 */ }
impl NamingBuilder {
    pub fn new(feature: FeatureId) -> Self;
    pub fn generated(&mut self, kind: TopoKind, index: u32, role: Role, from: Option<NameSource>) -> &mut Self;
    pub fn from_history(&mut self, input: &BodyNaming, history: &amg_brep::ShapeHistory) -> &mut Self;
    pub fn finish(self, shape: &amg_brep::Shape) -> Result<BodyNaming, NamingError>;
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MatchQuality { Exact, Disambiguated, FingerprintOnly }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Resolved { pub body: BodyId, pub kind: TopoKind, pub index: u32, pub quality: MatchQuality }
#[derive(thiserror::Error, Clone, Debug, PartialEq)]
pub enum ResolveError {
    #[error("body {0:?} does not exist at this point in the timeline")] BodyMissing(BodyId),
    #[error("referenced {kind:?} no longer exists")] NotFound { kind: TopoKind },
    #[error("reference is ambiguous ({candidates} candidates)")] Ambiguous { candidates: u32 },
    #[error("body has no sub-entity naming (implicit/form body)")] Unsupported,
}

// ===== parameters & expressions (amg-doc::param) =====
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Expr { Inline(ExprSrc), Param(ParamId) }
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(transparent)] pub struct ExprSrc(pub String);
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub struct Dim(pub [i8; 8]);                       // L M T Θ I N J A
impl Dim { pub const NONE: Dim; pub const LENGTH: Dim; pub const ANGLE: Dim; /* … */ }
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Quantity { pub value: f64 /* internal: mm, kg, s, K, A, mol, cd, rad */, pub dim: Dim }
pub struct ParamTable { /* PMap<ParamId, Arc<Param>>, name index, eval cache */ }
impl ParamTable {
    pub fn get(&self, id: ParamId) -> Option<&Param>;
    pub fn by_name(&self, name: &str) -> Option<ParamId>;
    pub fn iter(&self) -> impl Iterator<Item = (ParamId, &Param)> + '_;
    pub fn value(&self, id: ParamId) -> Result<Quantity, ExprError>;
    /// Parse + evaluate without committing (dialog validation / autocomplete preview).
    pub fn try_eval(&self, src: &str, expected: Option<Dim>) -> Result<Quantity, ExprError>;
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Param { pub name: String, pub expr: ExprSrc, pub kind: ParamKind, pub unit: Option<UnitSpec>,
                   pub comment: String, pub favorite: bool }
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParamKind { User, Model { owner: FeatureId } }
pub mod expr {
    pub fn parse(src: &str, units: &UnitTable) -> Result<Ast, ExprError>;
    pub fn eval(ast: &Ast, env: &dyn Fn(&str) -> Option<Quantity>, expected: Option<Dim>,
                prefs: &UnitPrefs) -> Result<Quantity, ExprError>;
    pub fn references(ast: &Ast) -> Vec<(String, std::ops::Range<usize>)>; // for rename/autocomplete
}
#[derive(thiserror::Error, Clone, Debug, PartialEq)]
pub enum ExprError {
    #[error("syntax error at {span:?}: {msg}")] Parse { span: std::ops::Range<usize>, msg: String },
    #[error("unknown parameter `{name}`")] UnknownParam { name: String, span: std::ops::Range<usize> },
    #[error("unit mismatch: {left:?} vs {right:?}")] UnitMismatch { left: Dim, right: Dim, span: std::ops::Range<usize> },
    #[error("expected {expected:?}, got {got:?}")] WrongDimension { expected: Dim, got: Dim },
    #[error("{func}: {msg}")] Domain { func: &'static str, msg: String, span: std::ops::Range<usize> },
    #[error("circular reference: {0:?}")] Cycle(Vec<ParamId>),
    #[error("`{0}` is a reserved unit name")] ReservedName(String),
}

// ===== commands & undo (amg-doc::command) =====
#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Command {
    AddFeature { at: Option<usize> /* None = at marker */, feature: FeatureBox,
                 context: ComponentId, name: Option<String> },
    EditFeature { id: FeatureId, feature: FeatureBox },
    DeleteFeatures { ids: Vec<FeatureId> },
    MoveFeature { id: FeatureId, to: usize },
    SetMarker { index: usize },
    SetSuppressed { ids: Vec<FeatureId>, suppressed: bool },
    RenameFeature { id: FeatureId, name: Option<String> },
    GroupFeatures { ids: Vec<FeatureId>, name: String },
    Ungroup { group: GroupId },
    AddParam { name: String, expr: String, unit: Option<UnitSpec>, comment: String },
    SetParamExpr { id: ParamId, expr: String },
    RenameParam { id: ParamId, name: String },
    SetParamMeta { id: ParamId, comment: Option<String>, favorite: Option<bool> },
    DeleteParam { id: ParamId },
    SetBodyProps { body: BodyId, props: BodyProps },
    NewComponent { parent: ComponentId, name: String, transform: Transform },   // S06 ASM-01 extends
    SetOccurrenceTransform { occ: OccurrenceId, transform: Transform },
    SetOccurrenceVisible { occ: OccurrenceId, visible: bool },
    SetDesignMode { mode: DesignMode },
    SetExt { key: ExtKey, record: Option<ExtRecord> },
    SetActiveConfig { config: Option<ConfigId> },                             // DOC-10
    // DOC-10 additions: AddConfig { name }, RenameConfig { config, name }, DeleteConfig { config },
    // SetConfigParam { config, param, expr: Option<String> },
    // SetConfigSuppressed { config, feature, suppressed: Option<bool> }
}
pub struct CommandOutcome { pub created: Vec<CreatedId>, pub revision: Revision }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CreatedId { Feature(FeatureId), Param(ParamId), Component(ComponentId), Occurrence(OccurrenceId), Group(GroupId) }
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
pub enum CommandError {
    #[error("no such {what} {id}")] NotFound { what: &'static str, id: u64 },
    #[error("moving would place {feature:?} before its input {input:?}")] WouldBreakDependency { feature: FeatureId, input: FeatureId },
    #[error(transparent)] Expr(#[from] ExprError),
    #[error("name `{0}` already in use")] NameTaken(String),
    #[error("not allowed in {0:?} mode")] WrongMode(DesignMode),
    #[error("{0}")] Invalid(String),
}

// ===== document (amg-doc::document) =====
pub struct Document { /* §1 */ }
impl Document {
    pub fn new(name: &str) -> Self;
    pub fn snapshot(&self) -> DesignSnapshot;                       // O(1)
    pub fn design(&self) -> &Design;
    pub fn evaluated(&self) -> &Arc<Evaluated>;
    pub fn apply(&mut self, cmd: Command) -> Result<CommandOutcome, CommandError>;   // one undo entry
    pub fn transaction(&mut self, label: &str) -> Transaction<'_>;
    pub fn undo(&mut self) -> bool;
    pub fn redo(&mut self) -> bool;
    pub fn undo_label(&self) -> Option<&str>;
    pub fn redo_label(&self) -> Option<&str>;
    /// Call once per UI frame. Never blocks: starts/cancels/collects recompute jobs.
    pub fn poll(&mut self, jobs: &JobSystem);
    /// Headless only (CLI, Python, tests). Panics in debug if called on the UI thread.
    pub fn recompute_blocking(&mut self, jobs: &JobSystem) -> Result<(), FeatureError>;
    pub fn recompute_status(&self) -> RecomputeStatus;              // Idle | Running{progress} | Stale
    pub fn preview(&self, jobs: &JobSystem, cmd: &Command) -> JobHandle<Arc<Evaluated>>;
    pub fn drain_events(&mut self) -> Vec<DocEvent>;
    pub fn is_dirty(&self) -> bool;
}
pub struct Transaction<'d> { /* holds &mut Document; commit on drop-less explicit call */ _d: PhantomData<&'d mut Document> }
impl Transaction<'_> {
    pub fn apply(&mut self, cmd: Command) -> Result<CommandOutcome, CommandError>;
    pub fn commit(self) -> Revision;
    pub fn rollback(self);
}

// ===== events (amg-doc::event) =====
#[derive(Clone, Debug, PartialEq)]
pub enum DocEvent {
    BodyAdded(BodyId), BodyRemoved(BodyId), BodyGeometryChanged(BodyId), BodyPropsChanged(BodyId),
    ComponentTreeChanged, OccurrenceTransformChanged(OccurrenceId), OccurrenceVisibilityChanged(OccurrenceId),
    SketchChanged(SketchId), ConstructionChanged(ConstructionId),
    TimelineChanged, HealthChanged(FeatureId), ParamsChanged,
    ExtChanged(ExtKey),
    RecomputeStarted(Revision), RecomputeFinished { revision: Revision, failed: u32 },
    DocumentReplaced,                    // open/new/recover: consumers rebuild everything
}

// ===== file I/O (amg-doc::io) =====
pub const FORMAT_VERSION: u32 = 1;
pub struct SaveOptions { pub include_cache: bool, pub keep_backup: bool, pub thumbnail: Option<Vec<u8>> }
pub fn save(path: &Path, snap: &DesignSnapshot, eval: &Evaluated, cache: &GeomCache,
            opts: &SaveOptions) -> Result<(), FormatError>;               // run inside a Job
pub fn load(path: &Path) -> Result<LoadedDocument, FormatError>;        // run inside a Job
pub struct LoadedDocument { pub design: Design, pub cache_seed: CacheSeed, pub warnings: Vec<String> }
#[derive(thiserror::Error, Debug)]
pub enum FormatError {
    #[error("not an Amalgam file")] NotAmalgam,
    #[error("file format {file} is newer than supported {supported}; update Amalgam")] TooNew { file: u32, supported: u32 },
    #[error("file is corrupt ({entry})")] Corrupt { entry: String },
    #[error("invalid design data at {path}: {msg}")] Json { path: String, msg: String },
    #[error("migration v{from}→v{to} failed: {msg}")] Migration { from: u32, to: u32, msg: String },
    #[error(transparent)] Io(#[from] std::io::Error),
    #[error(transparent)] Zip(#[from] zip::result::ZipError),
}
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[error("migration failed: {0}")] pub struct MigrationError(pub String);

// ===== recovery (amg-doc::recovery) =====
pub struct RecoveryConfig { pub dir: PathBuf, pub snapshot_interval: Duration }
pub struct RecoverySession { /* lock + journal writer */ }
impl RecoverySession {
    pub fn start(cfg: &RecoveryConfig, doc_uuid: Uuid) -> std::io::Result<Self>;
    pub fn on_commit(&self, commands: &[Command]);                 // non-blocking (writer thread)
    pub fn flush(&self);                                            // used by the FND-07 panic hook
}
pub fn find_recoverable(cfg: &RecoveryConfig) -> Vec<RecoveryCandidate>;
pub fn recover(c: &RecoveryCandidate) -> Result<Document, FormatError>;

// ===== extension records =====
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ExtRecord { pub kind: String, pub version: u32, pub data: serde_json::Value, pub blobs: Vec<BlobRef> }
pub struct ExtRegistration { pub kind: &'static str, pub version: u32,
    pub migrate: fn(u32, serde_json::Value) -> Result<serde_json::Value, MigrationError> }
inventory::collect!(ExtRegistration);
```

**Needed from other specs (requests, not edits):**
- **S00 / FND-03:**
  - The unit table exposes per unit the `Dim` exponents (8-slot, incl. angle), the factor to the
    internal coherent system, and an `affine` flag.
  - The unit names list is iterable, because they are reserved identifiers in expressions.
  - Ids: `amg-core` slotmap keys stay for domain crates. `amg-doc` uses its own typed `u64` ids
    (§1).
- **S00 / FND-04:** `JobHandle::cancel()`, `JobHandle::try_take()` (non-blocking), and
  `JobCtx::is_cancelled()` reachable from `RecomputeCtx`.
- **S00 / FND-07:** the panic hook calls a registered `fn()` hook (recovery flush).
- **S02:** `Shape: Send + Sync` (internal serialisation of mutating OCCT calls). Stable in-shape
  sub-shape indices for an unmodified `Shape`. `ShapeHistory` per op (BREP-05). Per-sub-shape
  `GeomClass`, area/length, centroid and axis queries for fingerprints.
  `amg_brep::kernel_version() -> &'static str`.
- **S03:** `SketchEntityKey` and `ProfileKey` are stable across sketch edits (S03 already
  promises stable profile ids) and are `Ord + Hash + Serialize`.
- **S07:** `IndexedMesh` binary (de)serialization used for `bodies/` and `cache/` (fast,
  versioned).

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| DOC-01 | Core data model: typed ids, `Design`/`DesignMeta`/`Component`/`Occurrence`/`BodyProps`/`ExtRecord`, `PMap`/`PVec` aliases over `imbl`, `DesignSnapshot`, `amg-doc::stub` geometry placeholders, `Evaluated`/`BodyGeom` skeleton; criterion bench imbl vs rpds vs `Arc<Vec<Arc<T>>>` | FND-03 | P0 | Done | Unit tests create a design with ≥ 3 components, occurrences and body props. Bench at 10⁴ entries shows snapshot clone < 1 µs and one mutation after a clone < 5 µs. Results are recorded in the Refinement log, and the alias is switched if `imbl` misses either number. `serde_json` round-trip of a `Design` is byte-identical twice in a row (determinism). |
| DOC-02 | `Feature` trait, `FeatureBox` serde via registry, `register_feature!` + `inventory` registry, `UnknownFeature`, `Timeline` (marker, suppression, groups, ordering rule), `link()` convention; test-only features (`test.counter`, `test.box`, `test.add_mesh`) | DOC-01 | P0 | Done | 1. Timeline of test features serializes and deserializes to equal JSON. 2. An unknown kind loads as `UnknownFeature` and re-serializes byte-identical. 3. A duplicate kind fails at startup. 4. A registry test asserts expected kinds are linked. 5. `MoveFeature` before a dependency is rejected. |
| DOC-03 | Recompute engine core (synchronous): producer map, `Dependency` resolution, blake3 cache keys with `ENGINE_SALT`, `GeomCache` (LRU by bytes), `RecomputeCtx`, health propagation (error = no effect, upstream causes), suppression/marker handling | DOC-02, DOC-04 | P0 | Done | Property test on random DAGs of `test.counter` features: after editing feature *k*, exactly the nodes transitively depending on *k* run (counter check); all others hit the cache. A failing feature leaves its input bodies unmodified and gives dependants `ErrorCause::Upstream`. Keys are identical across two process runs. Engine overhead < 5 ms for 200 cached features (criterion). |
| DOC-04 | Parameters & expressions: lexer + Pratt parser per §5 grammar, `Dim`/`Quantity`, unit literals via amg-core unit table, functions/constants, bare-number default-unit rule, `ParamTable`, model-param creation from `exprs_mut`, cycle detection, rename rewriting via spans, formatting | FND-10 | P0 | Done | Test suite of ≥ 150 cases covers: every grammar rule, every function, `1/4 in`, `N/mm^2`, unit mismatch with correct spans, cycle (`a=b`, `b=a`) rejected with path, rename updates all referencing sources, reserved unit names rejected, round-trip parse→format→parse. Eval of 1 000 chained params < 2 ms. |
| DOC-05 | Commands + snapshot undo/redo + transactions: full `Command` enum handlers (except DOC-10/ASM extensions), `CommandError`, `UndoStack` with depth limit, `Transaction` commit/rollback, model-param conversion on feature delete | DOC-02, DOC-04 | P0 | Done | Property test (proptest): random sequence of ≤ 200 valid commands → undo all → design equals the initial one (`==` on serialized JSON); redo all → equals the final one. Transaction rollback restores `before`. `apply` + undo each < 1 ms on a 200-feature design. Commands round-trip through serde. |
| DOC-12 | Recompute as a job: `Document::poll` (spawn, cancel-and-supersede, stale-result drop, atomic `Evaluated` swap), progress, `recompute_blocking`, preview recompute (`ComputeMode::Preview`), UI-thread debug assertion | DOC-03, FND-04 | P0 | Done | Test: 50 rapid `SetParamExpr` commands during a slow (sleeping) recompute → only the last revision is swapped in, cancelled work leaves finished features cached, `poll` never blocks > 1 ms (measured). Preview results never enter the persistent cache or undo stack. |
| DOC-09 | Change events: `DocEvent` from authored diff (`OrdMap::diff`) and evaluated swap (`Arc::ptr_eq`), `drain_events` | DOC-12 | P0 | Done | Scripted tests assert exact event sets for each command type and for undo/redo. Editing one feature in a 3-body design emits `BodyGeometryChanged` only for the affected body. A props-only change emits no geometry event. |
| DOC-07 | `.amg` container: manifest + `design.json` + `bodies/` + `ext/`, `FORMAT_VERSION`, document and per-feature migration chains, `serde_path_to_error` diagnostics, safe save (tmp + fsync + rename + `.bak`), save/load as jobs | DOC-05 | P0 | Done | 1. Save→load→save gives byte-identical `design.json`. 2. `TooNew`, truncated zip, flipped byte and bad JSON each give the specific `FormatError` (with path for JSON). 3. A v0→v1 fixture migration test exists. 4. Killing the process during save (test hook) leaves the original file intact. |
| DOC-14 | Geometry cache persistence + autosave/recovery: `cache/index.json` + entries with salt check, lazy cache seeding on open, "save compact", journal writer, periodic recovery snapshot job, lock via `File::try_lock`, `find_recoverable`/`recover`, FND-07 hook | DOC-07, DOC-12, FND-07 | P0 | Done | 1. Opening a saved 50-feature test design with cache performs 0 feature computes (counter) and with a changed salt recomputes all. 2. Kill test: commit 20 commands, abort the process, `recover` yields a design equal to the pre-crash one. 3. A held lock is not offered for recovery. |
| DOC-11 | Persistent naming design note `docs/notes/persistent-naming.md` | DOC-01 | P0 | Done | The note exists with these sections: (a) prior-art study covering all 7 sources in §4 with what we take/reject from each; (b) final `TopoName`/`NameSeg` grammar and `GeomFingerprint` fields + quantisation tolerances (may revise the provisional Interfaces); (c) per-feature naming rules table for every P0/P1 feature in S04 (extrude, revolve, primitives, fillet, chamfer, shell, draft, combine/boolean, split, pattern, mirror, move, sweep, loft, hole) plus mesh face groups and imported bodies; (d) split/merge disambiguation and resolver thresholds; (e) failure UX (warning vs error, re-pick flow); (f) golden corpus of ≥ 20 cases, each listed as base model + edit script (serialized `Command` JSON) + expected referenced entity, including ≥ 5 cases known to break naive index naming. The owner has marked the note `Accepted` in its header. |
| DOC-06 | Persistent naming framework: final `TopoName`/`EntityRef`/`BodyNaming` types per DOC-11, `NamingBuilder` (incl. `from_history` over `amg_brep::ShapeHistory`), element-map storage in `Evaluated` + `.amg` cache, 4-stage resolver with `MatchQuality`, fingerprint computation | DOC-03, DOC-11, BREP-05, BREP-06 | P0 | Done | 1. Resolver unit tests on synthetic histories cover exact / split-disambiguated / fingerprint-only / not-found / ambiguous, plus unmerged, widened, class-changed (no ∞ arithmetic) and tombstone lookup by lineage. 2. 10 golden cases from the DOC-11 corpus (TNP-01/02/03/05/06/07/08/09/10/12) run on lane-E test features built directly on `BrepKernel` (box, prism from polygon, fillet, boolean cut, probe) and resolve to the intended entity (asserted by fingerprint); the other DOC-06-phase cases (TNP-04/11/24..28) meet their recorded `expect`. 3. Zero silent wrong resolutions (DOC-11 note §11.2 definition) over all DOC-06-phase cases. 4. Naming survives save/load (TNP-28). 5. The note §9 benches (`naming/finish-1000`, `naming/resolve`) run and their results are recorded in the note's §13. |
| DOC-13 | Golden TNP corpus on real features: run the full DOC-11 corpus (≥ 20 cases) through S04 features in `tests/golden/tnp/`, CI-gated | DOC-06, SOL-02, SOL-03, SOL-05, SOL-07, SOL-08 | P0 | Done | ≥ 90 % of the core corpus cases (DOC-11 note §11.4) meet their recorded `expect` (intended entity and quality, or the expected warning/error); the remainder fail with a feature error or warning; **0 silent wrong resolutions** (note §11.2 definition: a quiet `Ok` on a non-intended entity, or a quiet `Ok` where an error is expected). The harness measures the naive index baseline on every case and ≥ 5 cases are measured to break it (predictions in the corpus are corrected where the measurement differs). The held-out fuzz set (note §11.6) has 0 silent wrong resolutions. Runs in CI under 60 s (the fuzz set may run nightly if it doesn't fit). |
| DOC-15 | Context-body inputs: a feature can declare that it reads every body (or every body of a component) in its context, and the recompute cache key covers them; used by SOL-02 extrude "All" and SOL-08 feature patterns without an explicit target | DOC-06, SOL-02, SOL-08 | P0 | Done | 1. A `Dependency`/`Feature` API (additive) lets a feature declare context-body reads; the cache key hashes the keys of those bodies. 2. Regression tests: inserting or editing a feature between the seed and an "All" cut or a target-less feature pattern that changes a participating body recomputes the dependent feature (today it stays stale), and an unrelated edit still hits the cache. 3. SOL-02 "All" and SOL-08 patterns use it; no existing test changes. |
| DOC-16 | TNP-04 expectation on real features (owner 2026-11-28): record a DOC-13-specific `expect` for TNP-04 (Warning `NewSplit`, both pieces; the S04 fillet resolves with `DropMissing` per QUESTIONS #44) while DOC-06 keeps checking `Error Ambiguous` on the lane-E test fillet | DOC-13 | P1 | Done | 1. The DOC-13 corpus reports 30 / 30 `expect` met and 0 silent wrong. 2. The DOC-06 corpus still checks TNP-04 as `Error Ambiguous`. 3. The case-format note (§11.2) documents the per-phase expectation field. |

| DOC-08 | Direct mode + bake: `SetDesignMode` both ways, `baked` bodies in `bodies/`, `BaseFeature` for Direct→History | DOC-03, DOC-07 | P1 | Done | On 3 test designs (solid, mesh, mixed), History→Direct→History keeps volume/area/bbox within 1e-9 relative and identical topology counts. `BodyId`s and body props are preserved. Undo restores the full timeline. Save/load in Direct mode round-trips. |
| DOC-10 | Configurations: `ConfigTable`, param/suppression overrides, `SetActiveConfig`, per-config cache keys, persistence | DOC-05, DOC-12 | P2 | Done | Design with 3 configurations: switching recomputes to the expected per-config volumes; switching back is a full cache hit (0 computes); configurations survive save/load. |

Phase notes (the roadmap is not edited here; see Refinement log): DOC-12 and DOC-14 are new
and belong in Phase 1 lane E, since DOC-09 (Phase 1) now depends on DOC-12. DOC-13 belongs in
Phase 2 lane E (its SOL deps are Phase 2).

## Testing
- **Unit tests** per module (ids, maps, registry, timeline, expressions, commands, events, io).
- **Property tests** (`proptest`):
  - Command sequences, undo-all and redo-all (DOC-05).
  - Random DAG edits with exact recompute sets (DOC-03).
  - Parse/format/parse round-trip of random expressions (DOC-04).
  - Save/load of random designs (DOC-07).
- **Determinism tests:**
  - The same design serializes to identical bytes.
  - Cache keys are identical across two process runs and across save/load.
- **Golden tests:** TNP corpus (DOC-06 subset with lane-E test features; DOC-13 full corpus on
  S04 features) in `tests/golden/tnp/`, each case = base command script + edit script +
  expected entity fingerprint.
- **Format fixtures:** `tests/fixtures/format/v<N>.amg` for every format version, never edited
  after commit. Corrupt-file fixtures (truncated, bad CRC, bad JSON, too-new version).
- **Crash tests:** a child process committing commands is killed; recovery must restore the
  state (DOC-14). Killing during save must leave the original file intact (DOC-07).
- **Benchmarks** (criterion, wired into FND-08): snapshot clone, single mutation, 200-feature
  cached recompute overhead, 1 000-param evaluation, apply+undo, save/load of a 200-feature
  design without geometry.

## Performance targets
| Operation | Target | Vision link |
|---|---|---|
| `Document::snapshot()` | < 1 µs (O(1)); design spec required < 1 ms | recompute on snapshot |
| Single mutation after snapshot (10⁴ entities) | < 5 µs | UI ≤ 16 ms |
| `apply(cmd)` incl. param re-eval + event diff, 200-feature design | < 1 ms | UI ≤ 16 ms |
| Undo / redo (authored part) | < 1 ms; following recompute fully cached | UI ≤ 16 ms |
| Recompute engine overhead, 200 features, all cached | < 5 ms | 50-feature edit < 500 ms |
| Cache-key computation per feature | < 20 µs | same |
| Evaluate 1 000 chained parameters | < 2 ms | UI ≤ 16 ms |
| `Document::poll()` | < 1 ms, never blocks | UI ≤ 16 ms |
| Save/load `design.json` of a 200-feature design (no geometry) | < 50 ms (on a job) | cold start < 2 s |
| Open a 50-feature part with full cache | 0 feature computes; < 300 ms to first evaluated state excluding mesh upload | cold start < 2 s |

## Open questions
1. ~~`im`/`rpds` persistent collections vs `Arc` copy-on-write per entity?~~ **Resolved
   2026-10-19:** use `imbl` (maintained `im` fork, MPL-2.0) behind crate-private aliases. `rpds`
   is the fallback and per-entity `Arc` COW is the bench baseline. DOC-01's bench confirms or
   switches (§1).
2. **(owner, answered)** Should `.amg` files embed geometry caches by default? They make files larger
   (cached B-rep and meshes, roughly 2–10× the authored size) but open instantly. The
   alternative is compact files plus recompute on open. **Proposed default:** embed caches, with
   a "Save compact" option.
   **Answered 2026-10-20:** embed caches by default, plus a "Save compact" option (recommended default).
3. **(owner, answered)** Should a bare number in an expression take the default unit, as Fusion does
   (`d1 + 5` → `d1 + 5 mm`), or should it be a unit error (strict)? **Proposed default:**
   lenient like Fusion, with a strict-mode preference.
   **Answered 2026-10-20:** lenient like Fusion, with a strict-mode preference (recommended default).
4. **(owner, answered)** Should undo history be saved in the `.amg` file, so it survives closing? Fusion
   doesn't. **Proposed default:** no, and only the crash journal persists commands.
   **Answered 2026-10-20:** no; only the crash journal persists commands (recommended default).
5. How much of TNP can be solved generically vs per feature? Answered by DOC-11 before DOC-06
   starts. The framework (element map + resolver) is generic; the naming rules are per feature.
6. Should independent timeline branches recompute in parallel? Deferred until DOC-03 profiling
   on real S04 features. It needs S02's per-shape-graph locking to be in place.

## Refinement log
**2026-10-19 — refinement (lane E agent).**
- **Researched:**
  - **im / imbl / rpds status.** `im-rc` repository archived 2026-05-03; RUSTSEC-2026-0250
    (issued 2026-08-10) recommends `imbl`; imbl 7.0.1, MSRV 1.85, OrdMap/Vector fixes and
    HashMap/OrdMap speedups over im. rpds 1.2.1 (2026-05-15), `new_sync()` Arc variants.
  - **`inventory`.** Platforms: Linux/macOS/Windows/…, Apache-2.0/MIT. Plugins register only if
    their code is linked, hence the `link()` convention.
  - **Feature serialization: `typetag` vs registry.** A registry was chosen for per-kind
    versioning and preserving unknown kinds.
  - **`evalexpr` licence.** AGPL-3.0 at 13.x (MIT earlier). Led to a hand-written parser.
  - **FreeCAD 1.0 TNP.** realthunder's element-map mitigation, merged in 1.0; the core is
    agnostic to how names are generated, which is the model for the DOC-06 framework.
  - **Build-system theory** for cache keys (constructive traces, early cutoff).
  - **Persistent-naming literature** list for DOC-11.
- **Decided:**
  - Authored/evaluated state split.
  - Monotonic typed `u64` ids persisted in the file, and derived `BodyId = (feature, slot)`.
  - `imbl` persistent maps (open question 1).
  - `inventory` registry with explicit registrations and `UnknownFeature` (no `typetag`).
  - blake3 constructive-trace cache keys with an engine salt.
  - Fusion-style failure semantics (a failed feature has no effect).
  - Recompute job with cancel-and-supersede.
  - Hand-written Pratt parser with 8-slot dimensional analysis and reserved unit identifiers;
    model parameters created from feature `Expr`s (Fusion `d<n>`).
  - Snapshot-based undo (not inverse commands) and transactions.
  - Pull-based `DocEvent`s from map diffs and `Arc::ptr_eq`.
  - Zip format with a manifest, separate document/feature migration chains, safe save.
  - Command-journal crash recovery.
  - Extension records for studies/print setups.
  - Provisional `EntityRef`/`TopoRef`/`TopoName`/`BodyNaming`/`Resolved` types, so S03/S04/S06/S13
    can proceed.
- **Changed:**
  - Status set to Refined; Scope, Interfaces, Testing and Performance targets were rewritten.
  - **Split:** DOC-03 → DOC-03 (engine core) + **DOC-12** (job integration). DOC-07 → DOC-07
    (container/versioning) + **DOC-14** (cache persistence, autosave, recovery). DOC-06 →
    DOC-06 (framework, tested on lane-E test features) + **DOC-13** (full corpus on S04
    features), so DOC-06 doesn't depend on lane-A features.
  - **Deps changed:**
    - DOC-03 +DOC-04, −FND-04 (moved to DOC-12).
    - DOC-05 +DOC-04.
    - DOC-06 +DOC-03.
    - DOC-08 +DOC-07.
    - DOC-09 DOC-03 → DOC-12.
    - DOC-10 +DOC-05, +DOC-12, −DOC-04 (transitive).
  - Every WP now has a measurable Done-when.
- **Roadmap phase-order issues (not edited here):**
  - DOC-12 and DOC-14 are not in the roadmap. DOC-09 (Phase 1) now depends on DOC-12, so
    DOC-12 must be in Phase 1 lane E. DOC-14 should also be Phase 1 ("never lose work").
  - DOC-13 should be Phase 2 lane E; it can only start after SOL-02/03/05/07/08.
  - No existing WP moved earlier than its deps: DOC-03's new dep DOC-04 is Phase 1, DOC-06's new
    dep DOC-03 is Phase 1, and DOC-08's new dep DOC-07 is Phase 1.
- **Dependencies recommended for `THIRD_PARTY.md`:**
  - `imbl` (MPL-2.0, weak copyleft; replaces the "im or rpds" row; `rpds` MPL-2.0 is the
    fallback).
  - `blake3` (CC0-1.0 OR Apache-2.0 OR Apache-2.0 WITH LLVM-exception) — cache keys and the
    manifest hashes.
  - `serde_path_to_error` (MIT/Apache-2.0) — JSON error paths.
  - Already listed: `inventory`, `serde`, `serde_json`, `zip`, `uuid`, `thiserror`.
  - `typetag` is **not** needed.
- **Cross-spec interface requests:** S00 (unit dims/factors, `JobHandle::cancel/try_take`, panic
  hook), S02 (`Shape: Send + Sync`, stable indices, history, fingerprint queries,
  `kernel_version`), S03 (stable `SketchEntityKey`/`ProfileKey`), S07 (mesh binary format).
  See the Interfaces section, "Needed from other specs".
- **Architecture note:** `01-architecture.md` §Core data model shows geometry inside `Body` and
  `Timeline: Vec<FeatureNode>` with health in nodes. This spec moves geometry and health to the
  evaluated state and derives `BodyId`. That is a change to the core data model, so an ADR has
  been proposed to the coordinator (not added to 02-decisions.md).

**2026-10-20 — DOC-01 implementation (lane E).**
- **Benchmark** (`crates/amg-doc/benches/snapshot.rs`, criterion 0.8.2, release, Windows 11 /
  MSVC, machine shared with parallel builds so treat as upper bounds; median of
  `--warm-up-time 1 --measurement-time 3`). Value type `Arc<BodyProps>` keyed by `BodyId`.

  | Operation | n | imbl `OrdMap` | rpds `RedBlackTreeMapSync` | `Arc<Vec<Arc<T>>>` |
  |---|---|---|---|---|
  | clone | 10³ / 10⁴ / 10⁵ | 4.4 ns / **4.4 ns** / 6.6 ns | 4.1 / 4.5 / 4.6 ns | 4.1 / 4.4 / 6.4 ns |
  | 1 mutation after clone | 10³ / 10⁴ / 10⁵ | 0.66 µs / **0.61 µs** / 1.0 µs | 0.56 / 1.07 / 1.60 µs | 5.8 µs / 59 µs / 1.85 ms |
  | 100 mutations after clone | 10³ / 10⁴ / 10⁵ | 26 / 60 / 98 µs | 48 / 100 / 151 µs | 6.0 / 70 µs / 4.2 ms |
  | ordered iteration | 10³ / 10⁴ / 10⁵ | 9.5 µs / 112 µs / 5.0 ms | 15 µs / 169 µs / 28 ms | 1.6 / 22 / 244 µs |
  | diff after 1 mutation | 10³ / 10⁴ / 10⁵ | 1.6 / 1.0 / 2.7 µs (`OrdMap::diff`) | 36 µs / 230 µs / 3.6 ms (no diff; full ordered walk) | 0.5 / 9.8 / 82 µs (full walk) |
  | `Design` clone (`snapshot`) | 10³ / 10⁴ / 10⁵ body props | 191 / **143** / 189 ns | — | — |
  | `Design::set_body_props` after clone | 10³ / 10⁴ / 10⁵ | 1.13 / **1.00** / 0.99 µs | — | — |

  At 10⁴ entries imbl meets both targets with margin (clone 4.4 ns < 1 µs; one mutation after a
  clone 0.61 µs < 5 µs; a whole `Design` clone, which also clones the meta strings, 143 ns).
  **The `PMap` alias stays on `imbl`.** rpds is close on single mutations but has no subtree-
  skipping diff (DOC-09 relies on it) and iterates 2–6× slower. Per-entity `Arc` COW fails the
  single-mutation target at 10⁴ (59 µs) as predicted. Its iteration is fastest, which doesn't
  matter at our sizes.
- **Licence correction:** `rpds` 1.x is MIT (not MPL-2.0); `imbl` is `MPL-2.0+` on crates.io.
- **`design.json` encoding:** persistent maps serialize as arrays of `[key, value]` pairs in key
  order, since most keys are structs (`BodyId`, `ExtKey`) and JSON object keys must be strings.
  Duplicate keys, unknown fields and broken invariants (root missing, dangling occurrence
  references, a child list that disagrees with `Occurrence::parent`, component cycles, ids
  ≥ `next_id`) are load errors. Save → load → save is byte-identical (unit test).
- **Review fixes (same day).** An independent review found that the public edit API could
  produce designs that save but don't load. The rule is now: **every edit either succeeds and
  leaves a design that saves and loads, or fails and changes nothing**, and `Design::validate()`
  (run on load, public) checks the same invariants. The unit tests save and reload after every
  edit. In detail:
  - Body ids (`set_body_props`, `set_baked`) need an allocated origin (`1..next_id`) that isn't a
    component, occurrence or extension id. Once DOC-02 lands, the origin must also be a timeline
    feature (TODO in code).
  - Non-finite values are rejected: transforms must be finite, and opacity must be finite and in
    `0..=1`. `validate()` also checks finiteness and that the tolerance is positive.
    `ExtRecord.data` can't hold non-finite numbers (`serde_json::Number` refuses them).
  - Ids: allocation is checked and bounded by `ID_LIMIT = 2^53`, so ids stay exact in JSON tools
    that read numbers as f64; an exhausted id space gives `ModelError::IdsExhausted`. On load,
    `next_id` must be in `1..=2^53`, and every id has exactly one owner across components,
    occurrences, extensions and body-origin features.
  - Extensions: `ExtRecord.kind` must equal `ExtKey.kind`, an id can't be reused under another
    kind, and `set_ext` rejects ids owned by other entity types.
  - `Component::joints` must be empty until S06 adds a joint table, so any joint id is dangling.
  - Every component must be reachable from the root.
  - No-op edits (identical props or record, clearing an absent entry, same name) don't bump the
    revision.
  - `baked` holds `BakedBody { blob, geom }` (S12 request, see Interface changes).
- **Wire-format evolution policy.** The wire structs use `deny_unknown_fields`, so a field we
  don't know is an error, never silently dropped. Consequences:
  - Every field added later (timeline, params, materials, …) gets `#[serde(default)]` on the
    wire repr, so older files without it still load.
  - A purely additive, defaulted field doesn't bump `FORMAT_VERSION`. The older build then
    refuses the newer file with an unknown-field error rather than misreading it.
  - DOC-07 decides whether to bump `FORMAT_VERSION` for each such field anyway, so old builds
    report `TooNew` instead. Any rename, removal or change of meaning bumps the version and adds
    a migration step with a fixture.
  - `FORMAT_VERSION` stays 1 until DOC-07 freezes the first format.
- Bench after the fixes: `Design::set_body_props` after a clone is 0.83 µs at 10⁴ entries
  (including validation). `Design` clone is 99 ns.

**2026-10-20 — DOC-04 implementation (lane E).**
- Lexer + Pratt parser (`amg-doc::expr`), dimension-checked evaluation and `ParamTable` landed
  with >= 190 table cases, error/span/printing tables and three proptests (print/parse
  round-trip, fuzz no-panic, value format round-trip). Deviations are listed under Interface
  changes (2026-10-20, DOC-04).
- Cycle detection returns the first cycle the DFS reaches, which need not be the longest: with
  `c = b + a`, `e = c - 1 mm`, setting `a = e / 2` reports `[a, e, c, a]`. A self reference
  (`a = a + 1`) is reported as `Cycle([a, a])`, because the name is registered before its
  expression is resolved.
- Bench `benches/params.rs` (1 000 chained params): editing the head parameter re-evaluates all 999 dependents in 0.61 ms (including the `Design` clone and validation; target < 2 ms). A full load of the 1 000-parameter design from JSON takes 4.2 ms, which includes serde parsing of the whole file, parsing 1 000 expressions and evaluating them; no budget applies to it.

### 2026-11-25 - DOC-06 persistent naming framework (lane E)
Implements the naming note (`docs/notes/persistent-naming.md`, DOC-11) as written; results and
bench numbers are in the note's §13 (2026-11-25 entry). API changes are listed under Interface
changes (2026-11-25, DOC-06).
- **Code.** `amg-doc::naming` is now a module directory: `mod.rs` (final types of note §10:
  `TopoName` with a cached FNV-1a hash and depth, the `Gen`/`Bound`/`Split`/`Merge`/`Inst` grammar,
  `NameSource` with `Profile`/`Selection`/`Construction`/`Digest`, `GeomFingerprint` with `radius`
  and the §6.3 `distance`, `thresholds`, `BodyNaming` with groups, tombstones and
  `instanced`/`for_import`/`for_mesh`, the resolution types), `builder.rs` (`NamingBuilder`,
  rules of §4.2–4.4), `topo.rs` (edge/vertex derivation §4.3, `NamingTopology`, `ShapeTopo`,
  `SyntheticTopology`), `resolve.rs` (candidate sets by lineage §6.2, stages §6.4, tombstones,
  set policies, messages §7, `topo_ref_at`), `intern.rs` (interned element maps for the cache,
  §8.1). Lane-E test features in `amg-doc::testing::brep` (`test.brep_box`, `test.brep_prism`
  with UnifySameDomain after Cut/Join, `test.brep_fillet`, `test.probe`).
- **Evaluated storage.** `EvalBody::naming` holds the element map; `Evaluated` keeps body lineage
  (`successors`, `derived_from`) and implements `NamingView`; `NodeEval::resolutions` holds the
  feature's `ResolutionRecord`s, also on a cache hit (stored in the `GeomCache` entry) and when the
  feature fails. Resolution warnings become node diagnostics automatically and are part of the
  cached output.
- **`.amg` cache.** `CACHE_FORMAT` 1 → 2: element maps are stored interned (a segment table plus
  index lists, shared names written once; decoding shares the `Arc`s again), solids as real
  `amg-brep` binaries (`Shape::write_bin`, index-stable) instead of a stub tag, and the new
  `CreatedFrom`/`Consumed` changes. Older cache entries no longer decode and simply recompute
  (the engine salt changed anyway). The body codec also stores real B-reps for baked bodies.
- **Cache-key fix (S05 INS-10 finding).** `node_key` now hashes the feature id, so two features
  with identical data in one component no longer share one cached output (before, the second
  node was `Ok` but its body was missing). `ENGINE_FORMAT_VERSION` 1 → 2 and the salt includes
  `NAMING_VERSION`; the golden keys in `tests/recompute.rs` are updated as that test's comment
  prescribes. Regression test `identical_features_in_one_component_get_their_own_outputs`.
  `tests/positions.rs::f1_sees_base_f2_sees_the_capture_and_marker_or_suppression_hides_it`
  asserted the old sharing (`key(f2) == key(f1)`, "a hit on F1's output"); it now checks that F2
  sees the same base transform and has its own key.
- **Done-when evidence.**
  1. `naming::tests` (synthetic element maps and histories, no OCCT): exact,
     split-disambiguated (`NewSplit`), fingerprint-only, not found (adjacency and tombstone),
     ambiguous, unmerged, widened (split gone and merged), class changed (one, all, stage-1
     sanity; `distance` returns `None`, never ∞), tombstone lookup by lineage in both
     directions, index drift, low margin/far match, no fingerprint, body missing/unsupported,
     body lineage (consumed quiet, split-off `BodyChanged`), set policies with expansion of new
     split pieces, determinism; plus builder rules (reuse of kept names and `Arc`s, split order,
     merge, generated from tags/selections/names, role-only corners, unexplained faces, dedup,
     tombstones, errors, `Digest` cap), `instanced`, mesh groups and the interned codec.
  2. `tests/tnp.rs` (`--features occt`): the 10 intended-entity cases TNP-01/02/03/05/06/07/08/
     09/10/12 resolve to the expected entity (checked by fingerprint: class, centroid, measure)
     and TNP-04/11/24/25/26/27/28 meet their `expect`.
  3. The same run counts 0 silent wrong resolutions (note §11.2) over all 17 DOC-06 cases.
  4. TNP-28 saves to `.amg` with the cache, reopens, recomputes with every output served from the
     file and equal element maps, then gives TNP-07's result.
  5. `benches/naming.rs` ran; numbers in note §13: `finish-1000` 2.9 ms (< 3 ms), resolve stage 1
     1.5 µs, stage 2 1.6 µs, naming share of a real fillet 0.8 % (≤ 5 %).
  - The harness also measures the naive index baseline: 8 of 17 cases break it; 6 predictions were
    wrong and are corrected in the case files and note §11.4.
- **Deviations.** `BodyChangeKind::Created` keeps its two fields; the split-off lineage is a new
  variant `CreatedFrom { geom, naming, derived_from }` (adding a field would have broken ~40
  struct literals in other lanes). `NameSeg::Generated` is renamed `Gen` per the note, which
  needed a 3-line compile fix in `amg-ui::select::naming` (lane D; also `key: 0`, `radius: None`
  in its literals; behaviour unchanged). `RecomputeCtx::resolve_profile`/`region_source` are not
  implemented (no DOC-06 case needs them; DOC-13 with SOL-02). Resolutions of outputs read back
  from a saved file's cache are empty (the warnings survive, the records don't). The memory
  figure is a structural estimate (`BodyNaming::estimated_heap_bytes`), not a counting
  allocator (`unsafe`).
- **Cargo.** New `amg-doc` feature `occt = ["amg-brep/occt"]` for the B-rep test features and the
  corpus; the default build is unchanged and the corpus run is skipped without it (only the corpus
  files are parsed). New bench `naming`. No new dependency.
- **Leftovers.** `resolve_profile`/`region_source` and `EntityRef::Profile` fingerprint matching
  (DOC-13/SOL-02); persisting `NodeEval::resolutions` in the cache; `finish` allocations
  (its 3 ms margin is small); S02 request below (unify on the trait); `amg-ui::select::naming` can now
  call `naming::topo_ref_at` / `Evaluated::resolve` instead of its provisional index lookup (lane
  D, S11 R1/R2).

**Sources:**
- RustSec RUSTSEC-2026-0250 (https://rustsec.org/advisories/RUSTSEC-2026-0250.html)
- imbl docs (https://docs.rs/crate/imbl/latest)
- rpds docs (https://docs.rs/crate/rpds/latest)
- inventory README (https://github.com/dtolnay/inventory)
- evalexpr on docs.rs (https://docs.rs/crate/evalexpr/latest) and the Debian DFSG review of
  13.1.0
- FreeCAD wiki "Topological naming problem" (https://wiki.freecad.org/Topological_naming_problem/en)
- realthunder FreeCAD_assembly3 wiki "Topological Naming"
  (https://github.com/realthunder/FreeCAD_assembly3/wiki/Topological-Naming)
- Ondsel "toponaming fix phase 2" blog
- Mokhov, Mitchell, Peyton Jones, *Build systems à la carte*, ICFP 2018
- Kripac 1997; Marcheix & Pierra 2002; Farjana & Han 2018

### 2026-11-26 - DOC-15 added (owner decision)
- SOL-02 extrude "All" and SOL-08 feature patterns with `target: None` read context bodies that `Feature::inputs()` cannot list, so an upstream edit of such a body between the seed and the feature does not change its cache key and the cached result goes stale. The owner approved fixing this in amg-doc (DOC-15) rather than per feature. SK-09's `hash_missing_input` (hashes every body key when an optional input is missing) is prior art for the hashing side.

### 2026-11-28 - DOC-15 context-body inputs (lane E)
- **Landed.** `Feature::context_reads(&self) -> Option<ContextBodies>` (default `None`) and
  `ContextBodies::{Context, Component(id), All}` (Interface changes, 2026-11-28). For a declaring
  node `node_key` also hashes the scope and, for every body in it as it is just before the node,
  its id, component and producer key (from the producer map, filtered by the body's current
  component). So creating, changing, deleting, consuming or moving such a body is a cache miss;
  bodies of other components (for `Context`/`Component`), later features, sketches and
  construction geometry are not covered. A declaration adds no ordering rule and no missing-input
  error. Nodes that declare nothing keep their key layout, so `ENGINE_FORMAT_VERSION` stays 2;
  persisted entries of declaring features miss once, which drops any stale ones.
- **Users** (`amg-features::solid`, declaration only): `solid.extrude` with an "All" extent on
  either side, and `solid.pattern` / `solid.mirror` over features, both `Context`.
- **Done-when evidence.** (1) `amg-doc/tests/context_reads.rs`, 7 tests: each scope against body
  edits, inserted and suppressed modifiers, new and removed bodies, a body moved between
  components, unrelated edits. (2) `amg-features/tests/solid_context_reads.rs`, `occt`: insert
  and edit a body or a participant change before an "All" new-body, join and cut extrude, a
  target-less feature pattern and mirror, and a targeted pattern of an "All" seed; unrelated
  edits (another component, a sketch) hit the cache. (3) the two declaration tests there; no
  existing test changed. With the new key section switched off, all 6 OCCT
  regressions and 4 of the engine tests fail (stale output).
- **Deviation.** Feature patterns and mirrors declare their reads with an explicit `target`
  too: the seed's tool is rebuilt against the state just before the pattern, so an "All" seed
  went stale there as well.
- **Leftovers.** `Context` is the pattern's component. A seed that lives in **another** component
  (possible only with an explicit `target`) and reads bodies there ("All", a face of such a body)
  is still not covered; fixing it needs the seeds' components or inputs, which `context_reads`
  can't see (it would take the design as an argument), or `All` at the price of more misses.
  `Context` is also coarser than necessary for a target-less pattern: any body change earlier in
  the component recomputes it.

### 2026-11-28 - DOC-13 golden TNP corpus on S04 features (lane E)
- **Landed.** `amg-features/tests/tnp.rs` runs all 30 core cases of `tests/golden/tnp/` (note
  §11.4) on the S04 features; `amg-features/tests/tnp_fuzz.rs` is the held-out fuzz set (note
  §11.6); shared harness `amg-features/tests/tnp_common/mod.rs` (the DOC-06 macros plus `sketch`,
  `sketch_edit`, `$profile`, `EXT`/`EXTN`/`FIL`/`CHA`, the oracle, the naive baseline and the
  outcome classes). Both are CI-gated (`--features occt`; without it only the files are parsed).
- **Real features for every case.** The DOC-13 cases use `sketch.sketch`, `solid.extrude`,
  `solid.fillet`, `solid.chamfer`, `solid.pattern` (circular, features), `solid.mirror`,
  `solid.split_body`, `solid.revolve`, `solid.combine`. The DOC-06 cases keep their files; the
  harness maps `test.brep_box`/`test.brep_prism` to a sketch (one line per polygon edge, keyed by
  its start-point tag) plus `solid.extrude`, and `test.brep_fillet` to `solid.fillet` (README
  table), and asserts no `test.brep_*` feature is left. `test.probe` stays in TNP-27 (it only reads
  a sphere-face reference; no S04 feature references a non-planar face only). No case needed an
  extended feature (§11.5) or DOC-15.
- **Done-when evidence** (release-optimised test profile, OCCT 8.0.1):
  - Per-case table in the handoff report; 29 / 30 (97 %) meet their `expect`. TNP-04 misses with a
    **warning**: the S04 fillet resolves edges with `DropMissing`, which expands a member whose
    candidates are all new-split pieces to all of them with `NewSplit` (QUESTIONS #44, note §6),
    so the symmetric split gives "Warning NewSplit, both pieces" instead of the test fillet's
    `AllOrError` "Error Ambiguous". Flagged, not silent; the case file is unchanged (DOC-06 still
    checks it on the test fillet).
  - 0 silent wrong (note §11.2).
  - 13 cases measured to break the naive index baseline (TNP-03/05/08/09/12/13/14/16/17/23/24/25/29).
  - Fuzz: 200 runs, fixed seed, 0 silent wrong, 0 harness errors; outcomes Ok Exact 94, Warning
    NewSplit 49, Widened 34, FingerprintOnly 11, IndexDrift 2, Error NotFound 10.
  - Wall time: corpus 0.7 s, fuzz 4.1 s (no nightly gate needed).
- **Corpus corrections** (case files and note §11.4): naive predictions measured differently on
  S04 features: TNP-13, 17, 23 → `true`; TNP-29 → `true`, TNP-30 → `false` (were `null`); TNP-02 →
  `false` on S04 features, with the lane-E measurement kept as `naive_index_breaks_doc06: true`
  (`amg-doc/tests/tnp.rs` reads that field first, a 4-line change). TNP-29's plane pick moved from
  (20,15,10) to (50,30,10): by nearest centroid the old point picked the left lateral face (25.5
  mm away) rather than the top face (33 mm), so the case referenced the wrong face from the start
  (the first run flagged it as a silent wrong). Its expected centroid x is now 49.596744 (exact
  49.5967437; the recorded 49.59674 was 3.7e-6 off, outside the 1e-6 tolerance). The provisional
  S04 field names of §11.2 are renamed to the final schemas in the case files (README table).
- **Harness deviations.** `saveload` (TNP-28) asserts that every *non-sketch* output comes from
  the `.amg` cache: solved sketches are not persisted yet (DOC-14, `io/cachefile.rs`), so the two
  sketches recompute on open; element maps are still compared equal. `patch` replaces an
  `{"Inline": …}` expression instead of merging it into the stored `{"Param": id}`. A
  `$pick_on {at}` macro (the Line edge containing a point) is used by the fuzz set only, so its
  pick and its oracle agree.
- **Change outside lane E.** `amg-features::sketch` (lane B): sketch planes on planar faces, see
  S03 2026-11-28 (needed by TNP-14/15/20/29/30; approved by the coordinator).
- **Leftovers.** Persisted solved sketches in the cache (DOC-14) would let TNP-28 assert "every
  output from the file" again. TNP-04 on the S04 fillet: if the owner wants `Ambiguous` there,
  the fillet needs an `AllOrError` policy option (S04); otherwise a DOC-13-specific expectation
  could be recorded.

### 2026-11-28 - Owner decisions (DOC-13 TNP-04)
- TNP-04 on real features ends in Warning `NewSplit` with both pieces, which follows QUESTIONS #44. The owner chose to record that as its DOC-13 expectation (no new fillet policy option). New WP **DOC-16**, P1, Phase 2.

### 2026-11-29 - DOC-16 TNP-04 expectation on real features (lane E)
- **Landed.** Corpus cases may carry `expect_doc13` (same shape as `expect`); the DOC-13 harness
  (`amg-features/tests/tnp_common`) checks it instead of `expect`, the DOC-06 harness
  (`amg-doc/tests/tnp.rs`, unchanged) always checks `expect`. TNP-04's `expect_doc13`: feature
  health and outcome Warning, quality Disambiguated, warning `NewSplit`, and both pieces
  (Line, length 45, centroids (22.5,0,40) and (77.5,0,40)) through a new `entities` list
  ("exactly these, any order"; a quiet `Ok` failing it counts as silent wrong). Documented in
  note §11.2 / §11.4 and the corpus README.
- **Deviation.** `entities` is a second, DOC-13-only field: `entity` checks one resolved piece,
  so "both pieces" could not be asserted with it. TNP-04 stays outside the naive baseline.
- **Done-when evidence** (OCCT 8.0.1):
  1. DOC-13 corpus: 30 / 30 meet their expect, silent wrong `[]`, harness errors `[]`, 13 break
     the naive baseline, 1.1 s. TNP-04: Warning Disambiguated `NewSplit`, both 45 mm pieces.
     Moving one expected centroid by 1 mm (temporary, reverted) gives 29 / 30 with TNP-04 not met.
  2. DOC-06 corpus: 17 cases, 0 failed, 0 silent wrong; TNP-04 `Error Ambiguous`.
  3. Note §11.2 documents `expect_doc13` and `entities`.
  Gates: fmt; workspace clippy; clippy for both crates with and without `occt`; nextest for both
  crates, default 671 passed / 3 skipped, `occt` 919 passed / 3 skipped.
- **No change** to naming/resolution, the fillet, other cases or the fuzz set. No leftovers.

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S02 (B-rep kernel).**
  - DOC-06 now also depends on BREP-06 (its Done-when test features include a fillet); applied in
    the WP table.
  - `NamingBuilder::from_history` should take `&[(u16 /*operand*/, &BodyNaming)]`: booleans and
    patterns have several operands, and `amg_brep::InputSub` carries an `operand` field for this.
  - `GeomFingerprint` comes from `BrepKernel::sub_geom_all` (`SubShapeGeom`).
    `amg_brep::geom::GeomClass` mirrors S01's `GeomClass`; DOC-06 adds the `From` impl in `amg-doc`.
  - The `BodyGeom::Solid` interim mutex can go once BREP-02 lands (`Shape: Send + Sync`). Open
    question 6 no longer waits on S02 locking.
  - `GeomCache` byte accounting can use `Shape::estimated_bytes()` / `TessMesh::estimated_bytes()`.
- **From S05 (inspection).**
  - `BodyGeom::Mesh` should hold `amg_mesh::MeshBody` instead of `Arc<IndexedMesh>` (S07 already
    says `MeshBody` is what is stored), so the BVH and analysis are shared per evaluated body
    across measure, section and picking.
  - `UnitPrefs` exposes the display length unit, angle unit and precision.
  - Phase 2: `Evaluated::body_to_world(BodyId, occurrence path)`; optionally
    `EntityRef::Origin { component, which: OriginEntity }` to unify origin references (S03 uses
    `PlaneInput::OriginXY..`, S05 uses `RefInput::Origin` meanwhile).
- **Extension-record ids (S05 and S16, merged).** Add
  `Command::AddExt { kind, record } -> CreatedId::Ext(ExtKey)` so `amg-doc` allocates
  `ExtKey.id` (S16 assumes "lowest unused id of that kind"; document the rule either way), plus
  `Design::exts_of_kind(&self, kind: &str) -> impl Iterator<Item = (&ExtKey, &ExtRecord)>` so
  `amg-features::{am,inspect}` can list print setups and section analyses.
- **From S11 (UI shell).**
  - R1: `naming::topo_ref_at(eval, body, kind, index) -> Option<TopoRef>`.
  - R2: `Evaluated::resolve_for_display(&Design, &EntityRef) -> Result<Resolved, ResolveError>`.
  - R3: `Command::RenameComponent`. R4: `Command::SetDesignMeta { name, default_units }`.
  - R6: a cache-key rule for UI-only data. Moving a sketch dimension label (`label_pos`) changes
    the sketch feature JSON and so every downstream cache key. Proposal: `Feature::key_data()`,
    defaulting to `to_json()`, which S03's sketch feature overrides to drop UI-only fields.
  - R7: `Timeline::valid_move_range(id)`.
  - Minor: `Document::preview` lacks the error type parameter (should return
    `JobHandle<_, FeatureError>`); the `amg_doc::Diagnostic` struct shares its name with the
    `amg_core::Diagnostic` trait (consider renaming the struct).
- **From S12 (import/export); IO-14 is blocked without these, and MESH-16 already assumes baked
  mesh bodies in Phase 1.**
  1. `RecomputeCtx::baked(slot) -> Result<&BodyGeom, FeatureError>`, returning the baked payload
     for `BodyId { origin: self, slot }`.
  2. Add a feature together with its baked payloads in one undo entry: either
     `Command::AddFeature { …, baked: Vec<(u32, BodyGeom)> }` or `Command::SetBaked` inside a
     `Transaction`.
  3. The baked map is persisted in `bodies/` by DOC-07 in Phase 1, not first in DOC-08 (Phase 3).
- **From S17 (materials; MAT-06 implements and flags the PR; typed tables vs extension records is
  QUESTIONS #39, resolved 2026-10-20: typed tables, owner).**
  - `Design` tables `materials: PMap<MaterialId, Arc<Material>>` and
    `appearances: PMap<AppearanceId, Arc<Appearance>>`.
  - Commands `SetMaterial`, `RemoveMaterial` (refused while in use, `CommandError::InUse`),
    `SetAppearance`, `RemoveAppearance`; events `MaterialChanged`, `AppearanceChanged`.
  - Accessors `body_material`, `body_appearance`, `material_users`; helpers `assign_material`,
    `assign_appearance`, `remove_unused_materials` in `amg-doc`.
  - MAT-02 (Phase 3): `BodyProps.face_appearances: Vec<(FaceSelector, AppearanceKey)>` with
    `#[serde(default)]`.
  - `MaterialKey` and `AppearanceKey` are type aliases exported by `amg-materials`, matching the
    names already in `BodyProps`.
- **From S20 (kernel hardening).** Feature health shows a `Warning` when `OpResult::warnings`
  contains `KernelWarning::Strategy` or `FuzzyUsed`. `ENGINE_SALT` already includes
  `kernel_version()`, which now carries `robust::POLICY_VERSION`.

### 2026-10-20 — DOC-01 (core data model, lane E)
Additive unless marked; the shapes in Interfaces otherwise hold.
- **`DesignMeta::uuid` is `amg_core::PersistentId`** (FND-03's UUID v7 newtype, serialized as
  the hyphenated string), not a raw `Uuid`. `DesignMeta` also carries the crate-private
  `next_id` counter (§1); `Design::revision()` is runtime only and not serialized (loads as 0).
- **`JointId`** added to the typed authored ids (Interfaces referenced `JointId /* S06 */`).
- **`Design` read API** additions: `occurrences()`, `explicit_body_props()`, `baked(id)`,
  `baked_bodies()`, `exts()`, `occurrence_paths(component)`, `validate()`. `timeline()` and `params()` arrive with DOC-02 and
  DOC-04 (the fields don't exist yet, so `design.json` grows then; `FORMAT_VERSION` is fixed by
  DOC-07).
- **Low-level edit API on `Design`** (pub, documented as the layer DOC-05 commands build on;
  application code still mutates documents only via `Document::apply`): `Design::new(name)`,
  `Design::with_uuid(name, uuid)`, `add_component(parent, name, transform) ->
  (ComponentId, OccurrenceId)`, `add_occurrence(parent, component, transform)` (rejects cycles),
  `set_body_props(id, props) -> Result<()>` (default props clear the entry),
  `set_baked(id, Option<BakedBody>) -> Result<()>`, `new_ext_key(kind) -> Result<ExtKey>`,
  `set_ext(key, Option<ExtRecord>) -> Result<()>`, `set_name(name)`. Errors are the new
  `ModelError { NotFound, IdInUse, WouldCycle, InvalidValue, IdsExhausted, Inconsistent }`
  (`#[non_exhaustive]`); DOC-05 maps it into `CommandError`. A failed edit changes nothing, and a
  no-op edit doesn't bump the revision. `pub const ID_LIMIT: u64 = 1 << 53`.
- **`Evaluated`** is `Clone + Default`, with `Evaluated::new(revision)`, `nodes()` and
  builder methods for the engine (`set_body`, `remove_body`, `set_sketch`, `set_construction`,
  `set_node`). `BodyGeom::same_as(&other)` compares geometry by pointer (for DOC-09).
- **`BodyGeom::Solid(stub::Shape)`**: the stub `Shape` is a cheap-clone `Send + Sync` handle with
  `ptr_eq`. The "wrap it in a mutex" fallback (§3) is only needed if BREP-02's real `Shape`
  isn't `Sync`.
- **Stubs in `amg-doc::stub`**: `Shape`, `IndexedMesh`, `SdfGraph`, `SubdMesh`, `SketchGeom`
  (no data), `SketchEntityKey(u64)`, `ProfileKey(u64)`, `MaterialKey(String)`,
  `AppearanceKey(String)`, and `LengthUnit` (same variants and serde names as S00's
  `amg_core::units::LengthUnit`, TODO(FND-10)). `UnitPrefs` is `{ length: LengthUnit }` until
  FND-10 lands. No `amg-jobs` (FND-04) types are needed yet.
- **`BlobRef(pub String)`**: path of a binary entry inside the `.amg` container. DOC-07 may
  refine it.
- **Changed: `Design::baked` is `PMap<BodyId, Arc<BakedBody>>`** (was `PMap<BodyId, BlobRef>`), with
  `pub struct BakedBody { pub blob: BlobRef, pub geom: Option<BodyGeom> }`. This answers S12's
  request that baked geometry be in memory before the first save. `geom` is not in
  `design.json`. DOC-07 writes it to `blob` in `bodies/` on save and fills it back in on load
  (S12 item 3: Phase 1). `PartialEq` compares geometry by pointer. S12 items 1–2
  (`RecomputeCtx::baked`, adding a feature together with its baked payloads) remain for
  DOC-03/DOC-05.
- **Provisional naming types are in `amg-doc::naming` now** (data only: `EntityRef`, `TopoRef`,
  `TopoKind`, `TopoName`, `NameSeg`, `Role`, `NameSource`, `GeomFingerprint`, `GeomClass`,
  `BodyNaming`, `MatchQuality`, `Resolved`, `ResolveError`), because `EvalBody::naming` and
  `eval::Diagnostic::entities` need them. `TopoName` has `new(segments)` and `segments()` and
  serializes as an array. `GeomFingerprint` `Eq`/`Hash` quantise to `QUANTUM = 1e-6`
  (provisional, DOC-11). `NamingBuilder` and the resolver stay in DOC-06.
- **Naming clash:** `amg_doc::Diagnostic` (struct, per Interfaces) and `amg_core::Diagnostic`
  (trait) share a name. Kept as specified, with a doc note. `ModelError` and `ResolveError`
  implement the `amg_core::Diagnostic` trait.

### 2026-10-20 — DOC-02 (feature trait, registry, timeline, lane E)
Deviations from the Interfaces section; the rest holds.
- **`Feature` is split.** `Feature: FeatureMeta + Send + Sync + Debug + Any`. `FeatureMeta`
  (`kind(&self) -> &str`, `version`, `to_json() -> Result<Value, serde_json::Error>`, `as_any`,
  `clone_arc`) is implemented by `register_feature!`, never by hand. `kind` returns `&str`, not
  `&'static str`, so `UnknownFeature` can report the kind it read; `to_json` is fallible
  (non-finite floats).
- **`Feature::validate(&self) -> Result<(), FeatureError>`** (default `Ok`) added: called before a
  feature enters a design and on load. Edits also require the JSON to round-trip byte-equal, which
  rejects NaN/inf.
- **`Feature::exprs`/`exprs_mut` and `FeatureError::Expr` are deferred to DOC-04** (they will be
  defaulted trait methods / a new variant). `FeatureError::UnknownKind { kind, version }` and
  `MissingInput(Box<Dependency>)` added. `RecomputeCtx` is a provisional minimal type
  (`design`, `feature_id`, `context`, `mode`, `tolerance`, `body`, `new_body_id`, `progress`,
  `check_cancelled`); DOC-03 owns it.
- **Wire format.** A feature is `{"kind","v","data"}`; timeline nodes inline these next to
  `id, name, context, suppressed, group`. Unknown kind or a *newer* version loads as
  `UnknownFeature { kind, version, raw }` and saves back byte-identical (needs sorted JSON maps,
  i.e. no `preserve_order`; checked with 20k random f64). Older versions run the registration's
  `migrate`. Unknown features can be suppressed, renamed, removed, but not added, replaced or moved.
- **Registry.** `register_feature!(T, "kind", version = N [, migrate = path])`;
  `registry()` panics and `try_registry()` returns `RegistryError` on duplicate/malformed kind or
  version 0. `link()` convention and the `test-features` cargo feature (self dev-dependency,
  so integration tests see the test kinds). Dependency `inventory` 0.3.25.
- **`Design` timeline API:** `timeline()`, `add_feature`, `replace_feature`, `remove_feature`,
  `move_feature`, `set_marker`, `set_suppressed`, `rename_feature`, `group_features`, `ungroup`,
  `set_group`; `Timeline::{len, marker, nodes, node, node_at, group, groups, group_range,
  dependents, valid_move_range}` (S11 R7). New `ModelError::WouldBreakDependency { feature, input }`.
- **Rules chosen.** Inserting at or before the marker advances it; a move keeps the marker between
  the same neighbours. Groups are contiguous, non-empty, not nested; inserting or moving inside one
  joins it. A deleted producer is allowed (dangling, reported at recompute) on load and after
  `remove_feature`; add/replace need existing earlier producers.
- **Body props origin rule** (resolves the DOC-01 TODO): a body's props need a timeline feature or
  a baked body as origin; `remove_feature` drops the props and baked payloads of its bodies.
- **Tests:** unit tests in `timeline.rs`/`registry.rs`; `tests/registry_link.rs` (separate binary:
  kinds linked) and `tests/registry_duplicate.rs` (duplicate kind fails).

### 2026-10-20 — DOC-04 (parameters & expressions, lane E)
Deviations from the Interfaces/§5 text; everything else holds as specified.
- **`Dim` is `amg_core::Dimension`** (FND-10's 5-slot exponent vector: mm, t, s, K, rad), not the
  8-slot `Dim` with kg. `Quantity` is amg-core's too. Mass is carried in tonnes (mm-t-s system),
  so no kg slot is needed. `stub::LengthUnit` is now `pub use amg_core::units::LengthUnit`
  (same serde names). No amg-core changes were needed.
- **Parse/eval signatures:** `expr::parse(src) -> Result<Ast, ExprError>` (no `UnitTable`
  argument; the table is amg-core's static one). `expr::eval(&Ast, &dyn Env, &EvalOptions) ->
  Result<Quantity, ExprError>` with `EvalOptions { expected, field_unit, length_unit,
  angle_unit, strict }` instead of `(expected, prefs)`. `ParamTable::try_eval` takes `prefs`;
  extra helpers `resolve(&Expr, Dim, prefs)`, `references`, `dependents`. `ExprError` is
  `#[non_exhaustive]` and gains `InvalidName`.
- **`ParamTable::value(id) -> Option<Quantity>`** (was `Quantity`): stored values are always
  valid, `None` only for an unknown id.
- **Fraction rule:** a literal `a/b` followed by a unit (`1/4 in`) is a fraction literal; without a
  following unit it is ordinary division, so `2/4^2` is 0.125 (division of 2 by 4^2) rather than
  the literal EBNF's `(2/4)^2`. This deviates only where the results would differ. Unit `^` binds
  per factor (`N/mm^2` is N per mm squared). Bare unit primaries are allowed; `min` is the
  minute unit unless followed by `(`. Constants count as unit-free literals for the bare-number
  rules (`PI` in an angle field is PI degrees).
- **Strict mode** (open question 3) is an `EvalOptions::strict` flag that disables only the
  "unit-free literal beside a length/angle in `+`/`-` takes the default unit" rule; a whole
  unit-free literal expression still takes the field's default unit. `ParamTable` always
  evaluates leniently; persisting the preference is left to DOC-05/UI. A param with
  `unit: None` accepts any dimension.
- **`Design` API** (low-level, DOC-05 builds on it): `params()`, `try_eval`, `add_param`,
  `set_param_expr`, `rename_param` (rewrites referencing sources via spans), `set_param_meta`,
  `delete_param` (refused while referenced), `add_model_params(owner, Vec<(&mut Expr, Dim)>)`
  (names `d<n>`, all-or-nothing). `Design` gains a `params` field, serialized as `[id, param]`
  entries with `#[serde(default)]` on the wire repr (additive, per the wire-format policy; no
  `FORMAT_VERSION` bump, DOC-07 decides). Name/compiled/value caches are runtime only, rebuilt
  on load. `params` ids are claimed by `validate()`; `owner_of` knows `"parameter"`.
- **Request for DOC-02:** `Feature::exprs_mut` must report each field's dimension, i.e. yield
  `(&mut Expr, Dim)` pairs, because `add_model_params` needs the dimension to pick the unit and
  to type-check. TODO(DOC-02): validate that a model param's owner is a timeline feature.
- **Left for DOC-05:** reject deleting a parameter referenced by a feature field, convert model
  params to user params when their feature is deleted, and re-evaluate params when the default
  unit changes.

### 2026-10-20 — DOC-11 (persistent naming note, lane E)
`docs/notes/persistent-naming.md` (status Proposed until the owner marks it Accepted) fixes the
naming scheme. These changes replace the provisional naming block in Interfaces and the stage
list in §4. DOC-06 implements them; full signatures are in note §10.
- **`NameSeg` grammar changed.**
  - `Modified` is removed: a 1:1-modified face keeps its name.
  - New variants: `Gen { feature, role, from }` (was `Generated`), `Bound { faces, index,
    count }` (edges and vertices, derived from adjacent face names), `Split { feature, index,
    count }` (adds `feature`/`count`), `Merge { feature, with }` (adds `feature`), and
    `Inst { feature, instance }` (pattern/mirror copies).
  - `NameSource` gains `SketchPoint`, `Profile { sketch, outer }` (outer-loop source ids of a
    region, not the `ProfileId`), `Selection { key }`, `Construction` and `Digest(u64)`;
    `MAX_NAME_DEPTH = 8`.
- **`TopoRef`** gains `key: u32` (`#[serde(default)]`): a per-selection key, allocated by
  whoever edits the feature data and kept by Accept match and Re-pick, so generated names
  don't change when a ref is refreshed.
- **`GeomFingerprint`** gains `radius: Option<f64>` (`#[serde(default)]`), and
  `distance(..) -> Option<f64>` (`None` on a class mismatch). `QUANTUM = 1e-6` is confirmed. The resolution metric and thresholds are in `naming::thresholds`.
  `NAMING_VERSION` (= 1) becomes part of `ENGINE_SALT`.
- **`EntityRef::Profile`** gains `fingerprint: Option<ProfileFp>` (`#[serde(default)]`),
  wrapping S03's `ProfileFingerprint`.
- **`BodyNaming`** gains `groups: BTreeMap<u32, TopoName>` (mesh face groups) and
  `removed: Arc<BTreeMap<TopoName, FeatureId>>` (tombstones). New constructors:
  `name_of`, `instanced`, `for_import`, `for_mesh`.
- **`NamingBuilder`**:
  - `from_history` takes `&[(u16, OperandNaming)]`, adopting the S02 request.
  - New `tag`, `role` and `split_order`.
  - `finish(kernel, shape)` (adds the kernel).
  - New `OperandNaming`, `SplitOrder` and `NamingError` variants.
- **Resolution types.**
  - `MatchQuality` gains `Widened`.
  - `Resolved` gains `warning: Option<ResolveWarning>` and loses `Eq`.
  - `ResolveError::NotFound` gains `removed_by: Option<FeatureId>`.
  - `ResolveError::Ambiguous` carries `candidates: Vec<(BodyId, u32)>` instead of a count.
  - New `SetPolicy`, `ResolutionRecord`, the `NamingView` trait, free `resolve()`, and
    `topo_ref_at(view, kernel, body, kind, index)` (S11 R1, with the kernel added).
- **Body lineage.**
  - `BodyChangeKind::Created` gains `derived_from: Option<BodyId>`.
  - New `BodyChangeKind::Consumed { into: BodyId }`.
  - New `Evaluated::successors(BodyId)`.
- **`NodeEval`** gains `resolutions: Arc<[ResolutionRecord]>` (UI re-pick, Accept match,
  corpus harness).
- **`RecomputeCtx`**:
  - `resolve` records a `ResolutionRecord` and turns warnings into node diagnostics
    automatically.
  - New `resolve_all(refs, SetPolicy)`, `resolve_profile`, `naming_builder()`, and
    `kernel()` (if it isn't already exposed).
- **Resolver stages (§4 superseded).**
  - Lineage match with split and bound indices as wildcards.
  - A unique candidate → `Exact`/`Widened`.
  - Several candidates → fingerprint ratio test (`Ambiguous` on ties, `IndexDrift`/`NewSplit`
    warnings).
  - No candidates → tombstone or adjacency check (`NotFound`), else stage-3 fingerprint-only
    with a warning.
- **DOC-06 scope additions:** test features `test.brep_box`, `test.brep_prism` (with
  `unify_same_domain` after Cut/Join), `test.brep_fillet` (with a `policy` field) and
  `test.probe` (note §10), and the corpus harness with its macros (`$pick`, `accept`,
  `saveload`, …; note §11.2). DOC-06's 10 "intended entity" cases are still
  TNP-01/02/03/05/06/07/08/09/10/12; the DOC-06-phase cases TNP-24..28 also run, and TNP-28
  covers Done-when 4 (save/load).
- **DOC-13 Done-when adjusted** in the WP table. The corpus has expected-error cases
  (TNP-04/11/18/20/22), so "resolve to the intended entity" becomes "meet the recorded
  `expect`". "Silent wrong" is defined in note §11.2, and ≥ 5 cases must be *measured* to
  break the naive index baseline. A held-out fuzz set is added (note §11.6).
- **Revision 2026-10-20 (review response, note §16).**
  - `ResolveWarning` is now `NewSplit { feature: Option<FeatureId>, pieces }`, `Unmerged`,
    `Widened { cause: WidenCause }`, `IndexDrift`, `ClassChanged`, `LowMargin`, `FarMatch`,
    `BodyChanged { now_in }`, `FingerprintOnly`, `NoFingerprint` (precedence in note §6.4).
  - `ResolutionRecord { r: EntityRef, result: Result<Vec<Resolved>, ResolveError>, current:
    Vec<EntityRef> }` (covers profile refs and set members expanded to all split pieces).
  - `RecomputeCtx` records resolutions in a `Mutex<Vec<ResolutionRecord>>`; features call
    `resolve*` sequentially from the `compute` thread, so the order is deterministic. New
    `RecomputeCtx::region_source(sketch, key)` and `NamingBuilder::selection(operand, sub,
    key)`.
  - `SetPolicy::DropMissing` expands an `Ambiguous` member whose candidates are all new-split
    pieces to all of them (warned), pending QUESTIONS #44.
  - Cross-spec contracts the note relies on: S04 simplifies every BodyOp result with
    `unify_same_domain`; S02 Q5 (quantised split order) and Q6 (fillet/shell history
    tests); S03 planar-face sketch frame rule and `Profile::outer_sources`. Owner questions
    are QUESTIONS #43–#49.

### 2026-10-21 — DOC-11 accepted (owner)
- The owner accepted `docs/notes/persistent-naming.md` and answered QUESTIONS #43–#49 with
  every recommendation (note §15). DOC-11 is Done; DOC-06 implements the note as written. The
  S03 "Replace curve" tool (question 4, option (c)) is a later S03 P1 item, not part of DOC-06.

### 2026-10-21 — DOC-05 (commands, undo/redo, transactions, lane E)
Code in `amg-doc::command` and `amg-doc::history` (new files); the shapes in Interfaces hold except as listed.
- **Layering.** `Document` (owner of `evaluated`, the cache and the recompute jobs) is DOC-03's. DOC-05 provides
  the part `Document` embeds: `History { snapshot(), design(), revision(), apply, transaction, undo, redo,
  undo_label, redo_label, can_undo/can_redo, mark_saved/is_dirty, set_limit, clear_history }` over
  `UndoStack`/`UndoEntry { label, before, after, commands }`, plus the free function
  `apply_command(&mut Design, Command)`. `Document::apply` should delegate to `History::apply` and then schedule a
  recompute. **Recompute seam:** no callback; `History::revision()` (monotonic, also bumped by undo/redo, unlike
  `Design::revision`) or `Arc::ptr_eq` on `History::snapshot()` tells the document the authored state changed.
- **Atomicity.** `apply_command` runs on a scratch `Design` clone (O(1)) and swaps it in on success, so a command
  with several steps (delete + parameter conversion) never half-applies. A command that changes nothing (the
  design's `revision` did not move) creates no undo entry.
- **Transactions** edit a private scratch copy and publish on `commit()`; `rollback()`, dropping, or `?` discard
  it, so rollback is exact by construction. A failing command inside a transaction changes nothing and leaves the
  transaction usable. Empty transactions add no entry. `CommandOutcome::revision` inside a transaction is the
  revision `commit` will publish.
- **Command set.** All of the Interfaces enum except `SetActiveConfig` (DOC-10). Added: `SetGroup`
  (rename/collapse), `RenameComponent` (S11 R3), `SetDesignMeta { name, default_units }` (S11 R4; re-evaluates
  parameters atomically), `AddExt { record }` (S05/S16; allocates the key, returns `CreatedId::Ext(key)`).
  `CreatedId` gains `Ext(ExtKey)`, so it is no longer `Copy`. `CommandError` is `#[non_exhaustive]` and gains
  `InUse { what, id, by }` and `Model(ModelError)`; `ModelError`/`ParamError` map in via `From`. `WrongMode` is
  declared but unused until DOC-08.
- **`SetDesignMode`** to a *different* mode is refused (`Invalid`): the History/Direct switch bakes evaluated
  bodies and belongs to DOC-08. Setting the current mode is a no-op.
- **Parameters and features.**
  - Deleting a feature turns the model parameters it owns into user parameters (`Design::convert_model_params`);
    undo is one snapshot swap.
  - `Feature::exprs(&self) -> Vec<&Expr>` (defaulted to empty; additive) lets `DeleteParam` refuse a parameter
    that a feature field reads (`InUse { by: feature ids }`) and `AddFeature`/`EditFeature` reject `Expr::Param`
    ids that don't exist.
  - **Still open:** `exprs_mut` and the conversion of `Expr::Inline` fields into model parameters on `AddFeature`.
    Features are immutable behind `Arc`, so the conversion needs a `with_exprs`-style rebuild supplied by the
    feature types; until then `AddFeature` stores inline expressions as given. Every feature type must implement
    `exprs` (S03/S04 WPs).
- **`Design` additions** (`model.rs`, `param.rs`): `set_occurrence_transform`, `set_occurrence_visible`,
  `rename_component`, `convert_model_params`, `set_default_units`.
- **Dirty tracking:** every entry has a sequence number; `mark_saved` remembers the current one, so undoing back to
  the saved state is clean again. Dropping the saved entry off the depth limit leaves the document dirty.
- **Depth limit:** `DEFAULT_UNDO_DEPTH = 500`, `History::with_limit` / `set_limit`; oldest entries drop first.
- **Not done / for others.** The journal hook (`RecoverySession::on_commit`) is DOC-07/DOC-12's:
  `UndoEntry::commands` has what it needs. Preview on a scratch snapshot is DOC-03. `SetBaked` /
  `AddFeature { baked }` (S12 item 2) is not added: `BakedBody::geom` is not serializable, so the command would not
  round-trip; DOC-08 decides.
- **Tests.** `tests/commands.rs`: serde round trip of every command; proptest (64 cases of up to 199 random ops
  over 22 command kinds: a failed command leaves the design byte-identical, every reachable state validates,
  undo-all equals the initial JSON, redo-all the final JSON, the final JSON reloads byte-identically);
  transactions (commit, rollback, drop, empty); depth limit and dirty tracking; parameter conversion and in-use
  rules; component and extension commands.
- **Benchmarks** (`benches/commands.rs`, 200-feature design, loaded machine): `apply` of `EditFeature` 3.8 us; `apply` + `undo` of `SetSuppressed` 1.5 us; `undo` + `redo` pair
  11 ns. Budget (each < 1 ms) met by more than two orders of magnitude.

### 2026-10-21 — DOC-03 (recompute engine core, lane E)
Synchronous engine in `amg-doc::recompute` and `amg-doc::cache`; DOC-12 wraps it in a job.
- **Entry point.** `recompute(&Design, &GeomCache, ComputeMode, &JobCtx) -> Result<RecomputeResult,
  Cancelled>`; `RecomputeResult { evaluated, computed, cached }` (the lists are in timeline order and
  make the incremental property testable). `JobCtx::detached()` for synchronous callers.
  `engine_salt(&Tolerance)`, `ENGINE_FORMAT_VERSION = 1`.
- **Producer map = last healthy writer's key.** Reading body *b* chains the key of the last node
  that wrote *b* (created, modified or deleted it), `Sketch`/`Construction` chain their creator, and
  `Dependency::Feature(f)` chains *f*'s key. A node whose input has no producer (failed, suppressed,
  rolled back, deleted) gets `Error` with `ErrorCause::Upstream(producer)` without computing. Entity
  deps resolve through their body/sketch/construction producer; `Resolve` stays the feature's job
  (DOC-06).
- **Key layout (v1).** `blake3(salt ‖ kind ‖ version ‖ canonical_json ‖ [expr: tag, value bits,
  dimension] ‖ [input: tag, producer key, occurrence transform bits] ‖ context component ‖ mode)`,
  every variable-length field length-prefixed. **Decisions the spec left open:** (1) parameter
  *names* are not hashed, only value bits and dimension, so renaming a parameter keeps the cache;
  an `Expr::Inline` also hashes its source text. (2) "Context component transform bits" is
  implemented as the transforms of occurrences the feature reads (`Dependency::Occurrence`, in-context
  entity paths) plus the context `ComponentId`: features compute in their component's frame, so a
  component's own placement does not affect its geometry. (3) `-0.0` is normalised via `v + 0.0`.
  (4) The salt has a placeholder `KERNEL_VERSION = "stub-kernel-0"`; TODO(BREP-02) use
  `amg_brep::kernel_version()`. Document uuid is not in any key: keys are identical across
  documents and processes (golden hex test).
- **Failures are not cached** (a failing feature re-runs and re-fails on every pass); `Cancelled`
  never is. Caching errors is a possible later optimisation (needs a cache entry enum).
- **Engine checks on fresh outputs** (before caching): `Created` bodies must have `origin ==
  feature`; `Modified`/`Deleted` bodies must exist; a feature can't output both a sketch and
  construction geometry. Violations become a node `Error` and have no effect.
- **Additive interface changes.** `Feature::exprs(&self) -> Vec<&Expr>` (defaulted to empty; every
  feature with `Expr` fields must list them or edits won't invalidate its key; `exprs_mut` is still
  DOC-05's). `FeatureError::Expr(ExprError)`. `RecomputeCtx` gains `with_job`, `eval`,
  `eval_length` (mm), `eval_angle` (rad), `eval_scalar`, `naming`, `sketch`, `construction`;
  `progress`/`check_cancelled` are wired to the `JobCtx`. `RecomputeCtx::new` is unchanged.
  `GeomCache { new, get, insert, contains, set_budget, budget, clear, stats }` with
  `CacheKey::to_hex`. `resolve` and `baked` (S12 item 1) are not here: they belong to DOC-06/DOC-07.
- **Cache accounting.** `estimate_bytes` is a flat per-output estimate until the geometry stubs
  carry sizes (TODO(BREP-02), TODO(MESH-02)). Preview-mode outputs share the in-memory cache under
  distinct keys; keeping them out of the persistent cache is DOC-12/DOC-07.
- **Dependency.** `blake3` 1.8.7 (licence check: CC0-1.0 OR Apache-2.0 OR Apache-2.0 WITH
  LLVM-exception, ADR-012 compatible; THIRD_PARTY.md row now In use).
- **Tests.** `tests/recompute.rs`: proptest on random DAGs (≤ 13 `test.counter` nodes, 64 cases)
  checks the exact recompute set against an independent oracle, matching counters, changed keys, and
  that reverting an edit is fully cached; failure semantics, missing producer, suppression round-trip,
  marker, determinism + golden keys, mode/tolerance in key, parameter dependence (unrelated
  parameter keeps cache, equal value via another unit hits, `-0 mm`), missing parameter,
  cancellation (finished features stay cached). Unit tests for the LRU in `cache.rs`.
- **Bench** (`benches/recompute.rs`, 200 `test.counter` features, all cached, release, heavily loaded machine): `recompute/all_cached_chain_200` 355 µs (347-364), `recompute/all_cached_wide_200` 250 µs (242-260); target < 5 ms.

### 2026-10-23 — DOC-12 (recompute as a job, lane E)
`amg-doc::document` (new): `Document` embeds DOC-05's `History`, DOC-03's engine and a `GeomCache`. No `amg-jobs`
change was needed (`mark_ui_thread`/`is_ui_thread`, `JobCtx::sub`/`progress_msg` and `JobHandle::try_take` already
existed), so nothing is added under S00 Interface changes.
- **Revision used for staleness is `History::revision()`** (monotonic, moves on undo/redo), not `Design::revision`
  (which goes back with undo). `Evaluated::revision` still holds the `Design::revision`.
- **`poll(&mut self, &JobSystem)`**: (1) collect a finished job (`try_take`): swap in only if its revision is current
  (one `Arc<Evaluated>` store), else drop it; (2) cancel a running job whose revision is old and detach its handle;
  (3) if stale and idle, spawn `RecomputeJob { snapshot, revision, cache, mode }` on the Interactive pool. The new
  job starts immediately, not after the cancelled one stops, so the one feature in flight at cancel time may be
  computed twice (tests allow at most one); everything finished before the cancel is reused from the cache.
- **Failure**: a panicking job (or one cancelled by someone else, e.g. shutdown) is recorded as
  `RecomputeStatus::Failed` for that revision and not retried every frame; the next edit is a new revision.
- **`recompute_blocking(&mut self, &JobSystem) -> Result<(), RecomputeError>`** (the spec said `FeatureError`; feature
  errors are health, not job failure, so the error type is `RecomputeError { Cancelled, Panicked }`).
  `debug_assert!(!is_ui_thread())`. Reuses a running job for the current revision, cancels a stale one.
- **`recompute_status() -> RecomputeStatus { Idle, Running { progress, message }, Stale, Failed(String) }`.** `Failed`
  is an addition. The engine now reports per-feature progress with the feature's name (`progress_msg`) and gives each
  feature a `JobCtx::sub` range, so a feature's own `ctx.progress` maps into its slot.
- **`preview(&self, &JobSystem, &Command) -> Result<JobHandle<Arc<Evaluated>, RecomputeError>, CommandError>`** applies
  the command to a scratch clone of the snapshot (`apply_command`) and runs `ComputeMode::Preview` against a separate
  `preview_cache` (256 MiB), so previews never enter the persistent cache (`Document::cache`, what DOC-14 persists),
  history or revision. Repeated previews hit the preview cache.
- **Delegation**: `apply`, `transaction` (History's `Transaction`), `undo`, `redo`, labels, `is_dirty`, `snapshot`,
  `design`, `history()`/`history_mut()`. `drain_events` is DOC-09. `Drop` cancels a running job.
- **Test feature** `test.slow` (`TestSlow { ms: Expr, tag, panic }`): sleeps in 1 ms slices that check cancellation.
- **Tests** `tests/document.rs`: 50 rapid `SetParamExpr` edits during a ~400 ms recompute (evaluated `Arc` unchanged
  until the end, exactly one swap, final keys equal a synchronous pass, untouched features never recomputed, every
  `poll` < 1 ms); cancelled work stays cached (reuse, at most one double compute); stale finished result dropped;
  blocking recompute is a no-op when current and undo is a full cache hit; UI-thread assertion (debug builds);
  preview leaves cache/history/revision untouched and rejects bad commands; progress + feature name; panic is
  reported once and not retried.
- **Bench** (`benches/document.rs`, 50 slow features, release, loaded machine): `document/poll_idle` 2.8 ns; `document/edit_poll_supersede` (`apply` of `SetParamExpr` + a `poll` that cancels one job and spawns the next) 5.0 us (4.9-5.1). Budget (poll < 1 ms) met by more than two orders of magnitude.

### 2026-10-23 — DOC-07 (`.amg` container, lane E)
Code in `amg-doc::io` (`io/mod.rs`, `io/write.rs`, `io/read.rs`); tests in `tests/format.rs`; fixtures in
`tests/fixtures/format/{v0,v1}.amg`. The Interfaces shapes hold except as listed.
- **Container.** `manifest.json` (`format: "amalgam"`, `format_version`, `app_version`, `created_by`, `entries: {name: blake3}`),
  `design.json` (pretty, deterministic), `bodies/<…>` (baked bodies, via `BodyCodec`), `ext/<…>` (blobs of `ExtRecord`s,
  from `SaveOptions::blobs` / `LoadedDocument::blobs`), optional `thumbnail.png` (stored). Fixed zip timestamps and entry order
  make the whole archive byte-deterministic, not only `design.json`. `BlobRef` paths are validated (prefix `bodies/` or `ext/`,
  no `..`, `\`, `:`, empty segments); a record's blob missing on save is `MissingBlob`, missing on load is `Corrupt`.
- **Load order.** zip magic (`NotAmalgam`) → directory (`Corrupt{"zip directory"}` when truncated) → manifest (`NotAmalgam` if
  absent or another format) → `TooNew` before anything else is trusted → CRC + blake3 per entry (`Corrupt{entry}`; any decoder
  error counts as a CRC failure) → syntax (`Json{path: "."}`) → document migrations on the raw `Value` → typed deserialization
  with `serde_path_to_error` (`Json{path, msg}`, e.g. `meta.default_units.length`). A bad *feature* node is reported at
  `timeline` with `timeline node N: …` in the message, because `FeatureBox::from_parts` raises a custom error there (DOC-02).
- **Migrations.** `DOC_MIGRATIONS: &[DocMigration]`, element `i` is `v i → i+1` (length = `FORMAT_VERSION`, tested);
  `migrate_document(chain, from, to, raw)` is public so tests inject chains. `FORMAT_VERSION` = 1; **v0** (pre-freeze) kept
  `meta.units`, renamed to `meta.default_units` by the first step. Per-feature migrations stay in the registry. Fixtures v0/v1
  are generated by the `#[ignore]`d `regenerate_fixtures` test (refuses to overwrite) and are never edited.
  **Policy for later fields:** the wire types use `deny_unknown_fields`, so an older build reading a file with a new field
  fails with `Json`, not `TooNew`. Any WP that adds a field to `design.json` therefore bumps `FORMAT_VERSION` (and adds a
  migration step plus fixture) unless old builds failing with `Json` is acceptable. Decide per field.
- **Safe save.** `<name>.amg.tmp` → flush → `sync_all` → `.bak` copy of the old file (default on; a copy, not a rename, so the
  target never disappears) → `rename` over the target (+ directory fsync on Unix). A failed or cancelled save deletes its
  `.tmp`; a "killed" one leaves it, and the next save overwrites it. Test hook: `SaveOptions::stop_after:
  Option<(SavePhase, StopAction)>` with phases `TmpWritten`, `TmpSynced`, `BackupMade`; `StopAction::Return` yields
  `FormatError::Stopped`, `Abort` calls `process::abort()` (the test re-runs the test binary as a child, aborts mid-save,
  and checks the original is byte-identical and still loads).
- **Jobs.** `save_job(&JobSystem, path, snapshot, opts) -> JobHandle<(), FormatError>` and `load_job(…, codec)`; the synchronous
  `save`/`load` and the `JobCtx` forms `save_in_job`/`load_in_job` are public. Progress is reported; cancellation is checked
  between entries and before the rename, so a cancelled save leaves the previous file intact. `FormatError: From<Cancelled>`.
- **Mesh bodies / seam.** `BodyGeom` still carries `amg-doc::stub` types, which have no data, so `StubBodyCodec` writes a kind
  tag. The seam is `trait BodyCodec { encode, decode }` (`SaveOptions::codec`, `load_with_codec`). When MESH-02 lands, its
  codec calls `amg_mesh::MeshBody::write_binary/read_binary`. The test `baked_bodies_blobs_and_thumbnail_round_trip` already
  checks that a real `MeshBody` binary survives the container bit-exact (as an `ext/` blob).
- **Interface changes (additive).**
  - `amg-doc`: new `io` module and re-exports `FORMAT_VERSION, FormatError, LoadedDocument, SaveOptions, BodyCodec, save,
    load, save_job, load_job`. `FormatError` is `#[non_exhaustive]` and adds `InvalidBlobPath`, `MissingBlob`, `Codec`,
    `Cancelled`, `Stopped` to the Interfaces list; `Corrupt` also covers the truncated archive.
  - `save` takes `(path, &DesignSnapshot, &SaveOptions)`, **not** `eval` and `cache`; `SaveOptions` has no `include_cache`.
    Geometry-cache persistence and `LoadedDocument::cache_seed` are DOC-14. `SaveOptions` gains `blobs`, `codec`,
    `app_version`, `stop_after`; `LoadedDocument` gains `blobs`, `thumbnail`, `file_version`.
  - `Design::fill_baked_geom` (crate-private): the loader sets `BakedBody::geom` without bumping the revision.
  - Workspace `Cargo.toml`: `zip = 9.0.5` (`default-features = false`, `deflate-flate2-zlib-rs`) and
    `serde_path_to_error = 0.1.20`, used by `amg-doc` only; `THIRD_PARTY.md` rows updated, `cargo deny check` passes.
    `amg-io` can reuse the `zip` workspace entry for 3MF.
- **Not done / for others.** `ExtRegistration` and extension-record migration (§11) are not implemented: `ExtRecord::data` is
  stored verbatim and `version` is not migrated. The journal hook, `cache/`, recovery and the lock are DOC-14. Calling
  `History::mark_saved` after a successful save is the caller's job (the app, from the job result).

### 2026-10-23 — DOC-09 (change events, lane E)

- **Design.** New module `amg-doc::event` (`DocEvent`, crate-private `EventState`); `Document` holds one
  `EventState` and exposes `drain_events(&mut self) -> Vec<DocEvent>`.
  - **Authored diff is lazy.** `History` owns `apply`/transactions/undo/redo, so instead of hooking each path the
    document keeps the last *seen* `DesignSnapshot` and `drain_events` diffs it against the current one
    (`Arc::ptr_eq` shortcut, then `OrdMap::diff` per map, equal-valued `Update`s filtered out). One mechanism covers
    commands, committed transactions, undo and redo, and coalesces edits between two drains into their net effect
    (an edit undone before the next drain emits nothing; a rolled-back transaction or rejected command emits nothing).
    The diff is also taken before a recompute starts and before one is swapped in, so authored events always precede
    the recompute's.
  - **Evaluated swap** (`swap_in`): bodies by `Arc<EvalBody>::ptr_eq`, then `BodyGeom::same_as` (added, removed,
    geometry changed); sketches by `Arc::ptr_eq`; construction by value; `HealthChanged` by `Health` equality per node.
    `RecomputeFinished.failed` counts `Health::Error` nodes. `RecomputeStarted` is queued in `spawn`.
  - **Mapping.** timeline (nodes, order, marker, groups) -> `TimelineChanged`; `ParamTable` inequality ->
    `ParamsChanged`; added/removed/changed components or non-transform/visibility occurrence fields ->
    one `ComponentTreeChanged`; occurrence transform / visibility -> their own events; `body_props` diff ->
    `BodyPropsChanged`; `extensions` diff -> `ExtChanged`. `BodyAdded/Removed` come from the evaluated state
    only (bodies exist only there). A baked-body change is reported through the geometry it produces.
  - **Order** within a drain is fixed: Timeline, Params, ComponentTree, occurrence events, BodyProps, Ext (authored,
    id order within a kind); then RecomputeStarted, bodies, sketches, construction, health, RecomputeFinished.
  - `Document::new/from_design/with_cache` start with `DocumentReplaced` queued (consumers build everything once).
- **Quirks.** `SetDesignMeta { name }` renames the root component, so it emits `ComponentTreeChanged`. A body moving to
  another component with unchanged geometry emits `ComponentTreeChanged`.
- **Interface changes (additive).** `Evaluated::sketches()` and `constructions()` iterators; `Design`'s `components`,
  `occurrences`, `extensions` fields are `pub(crate)`; `pcoll::PDiff` alias; re-export `DocEvent`.
  `DocEvent::{DocumentReplaced}` for open/recover is for DOC-14 to queue when it replaces a document.
- **Tests.** `tests/events.rs` (13 scripted tests): exact event vectors for first recompute, feature edit in a 3-body
  design (only the affected body), props-only edit (no geometry event), every timeline command, rollback, parameter,
  component/occurrence and extension commands, a transaction, rollback/failed command, undo/redo of both kinds, and a
  failing feature (`failed == 1`).

### 2026-10-23 — DOC-08 (direct mode + bake, lane E)
Code in `amg-doc::direct` (new); small additive edits in `command.rs`, `document.rs`, `history.rs`, `model.rs`, `recompute.rs`,
`timeline.rs`, `io/mod.rs`, `lib.rs`. Tests in `tests/direct.rs`.
- **History to Direct needs geometry, so it goes through `Document::apply`.** `Command::SetDesignMode { Direct }` bakes every
  body of the current `Evaluated` into `Design::baked` (fresh blob each), removes the timeline (model parameters become user
  parameters) and is one undo entry. The document must be evaluated and have no `Health::Error` node (a failed feature has no
  effect, so baking would lose it silently); otherwise `Invalid`. Not baked: bodies after the marker, suppressed features,
  sketches, construction geometry, and `BodyNaming` (DOC-06 will carry element maps into the baked record). `apply_command`
  / `Transaction` refuse this direction (`Invalid`), since they have no geometry. `Design::enter_direct_mode(bodies)` is the
  low-level edit.
- **Direct to History is a pure design edit** (`apply_command`, so also in transactions and journal replay):
  `Design::leave_direct_mode` adds one `BaseFeature` (`core.base`, v1, `bodies: [{id, blob}]`) at index 0 that adopts every baked
  body with its original `BodyId`. Its `compute` reads `Design::baked`; the engine allows `Created` for baked ids whose origin is
  not the node. It cannot be edited (`EditFeature` is `Invalid`); deleting it removes the adopted bodies and their props.
- **Producer resolution.** `Timeline::effective_producer` maps the (dead) origin of an adopted body to the base feature, used by the
  ordering rule, `move_bounds` and timeline validation. In direct mode a baked body of a dead origin has no producer node, so a
  scratch feature may read it.
- **`WrongMode`**: in direct mode `AddFeature, EditFeature, DeleteFeatures, MoveFeature, SetMarker, SetSuppressed, RenameFeature,
  GroupFeatures, Ungroup, SetGroup` give `CommandError::WrongMode(Direct)`. Setting the current mode is a no-op.
- **Features in direct mode**: `Document::bake_feature(&JobSystem, AddFeature) -> JobHandle<DirectBake, DirectError>` computes the
  feature once on a scratch timeline seeded with the baked bodies (the engine seeds `Evaluated` from `baked` when
  `mode == Direct`), drops the node and bakes new/changed bodies (changed = geometry pointer differs). `commit_bake` applies it as
  one undo entry and refuses a stale result; `bake_feature_blocking` for CLI/tests. Journal replay of such an entry
  (an `AddFeature` in direct mode) must call `bake_feature`, not `apply_command`: left to DOC-14.
- **Blob names are unique per geometry**: `bodies/<origin>-<slot>-g<n>.<ext>` with `n` from the id allocator (`brep`, `mesh`, `sdf`,
  `subd`). Cache keys of direct-mode features hash the blob path of their inputs, so a path must never name two geometries.
- **Format change: `FORMAT_VERSION` 1 to 2.** `BakedBody` gains `component: ComponentId` (the body's component survives the switch).
  `migrate_v1_to_v2` puts v1 baked bodies in the root component. The v1 fixture is unchanged and still loads/re-saves identically.
- **Done-when evidence.** Geometry is still the stub, with no volume/area/bbox; the test asserts the stronger property that each
  body's geometry handle is the same allocation (`BodyGeom::same_as`) after History to Direct to History, plus identical `BodyId`s,
  components and props, for a solid, a mesh and a mixed design. Replace by real measures when BREP-02 / MESH-02 land.
- **Interface changes (additive):** `amg_doc::direct::{BaseFeature, BaseBody, DirectBake, DirectError, BASE_FEATURE_KIND}`,
  `Document::{bake_feature, commit_bake, bake_feature_blocking}`, `Design::{enter_direct_mode, leave_direct_mode}`,
  `BakedBody::component` (breaking for struct-literal construction sites), `History::push_design` (crate-private).

### 2026-10-23 — DOC-14 (cache persistence and autosave/recovery, lane E)
Code in `amg-doc::io::cachefile` (cache), `amg-doc::recovery` (journal, snapshots, lock, recovery), small hooks in
`cache.rs` and `history.rs`; tests `tests/cache_persist.rs`, `tests/recovery.rs`; bench `benches/persist.rs`.
- **Cache in the container.** `cache/index.json` = `{version, engine_salt (hex), keys[]}` and one `cache/<key-hex>.out` per output,
  deflated, covered by the manifest's blake3 list like every entry. Written: only outputs of the keys in the current
  `Evaluated` (`Document::cache_export()` -> `SaveOptions::cache`), sorted by key, so saves stay byte-deterministic and stale LRU
  leftovers are not stored. `cache: None` is "save compact". Entries come from `GeomCache::peek` (memory, else the backing store),
  so a lazily opened file can be saved again without having loaded everything.
- **Lazy seeding.** `load` verifies only `cache/index.json` (the full-integrity loop skips `cache/`) and returns
  `LoadedDocument::cache_seed: CacheSeed`; `LoadedDocument::into_document()` builds the `Document` and calls
  `CacheSeed::attach_to(&cache, &engine_salt(tolerance))`, which installs a `CacheBacking` on the `GeomCache` only if the stored
  salt equals the running one. `GeomCache::get` asks the backing store on a miss (outside its map lock), checks the entry's
  manifest hash, decodes and inserts it; any failure (damaged entry, missing file, codec error) is a plain miss and the feature
  recomputes. A damaged or unparsable index gives an empty seed plus a warning; the load never fails because of the cache.
  The archive handle opens on the first lazy read and stays open (std opens files with `FILE_SHARE_DELETE`, so a later save over the
  same path works on Windows; entries of a replaced file fail their hash check and just miss).
- **Salt.** A changed salt (kernel version, format version or tolerance) is double-covered: the keys themselves start from the salt,
  and the stored salt refuses attachment outright. Tested with an altered salt (nothing attached, all 50 features recompute).
- **Seam: `OutputCodec`.** Outputs contain stub geometry until BREP-02/MESH-02, so `trait OutputCodec { encode, decode }` is the
  seam (like `BodyCodec`); `StubOutputCodec` stores structure and kind tags (bodies with ids, naming, construction geometry, sketch
  presence, warnings without a structured cause). An output a codec cannot represent is left out of the file. `CacheSeed::with_codec`
  swaps the decoder.
- **Journal.** `RecoverySession::start(&RecoveryConfig, PersistentId) -> io::Result<Arc<Self>>` (the doc uuid is the existing
  `DesignMeta::uuid`; no `uuid` dependency). `session.attach(&mut doc)` installs a `HistoryObserver` on the `History`; each commit
  serializes `label + commands` on the UI thread and queues one JSON line `{seq, op: apply|undo|redo, ...}` for the writer thread
  (append, no per-line fsync; `flush()` fsyncs and waits). Undo and redo are journaled too, otherwise replay would not reproduce the
  pre-crash state.
- **Snapshots.** `snapshot-<seq>.amg` (compact `.amg`, no cache), not `snapshot.amg`: the sequence number in the name says which
  journal records the snapshot already contains, so a crash between "snapshot written" and "journal truncated" cannot replay a
  record twice. `RecoverySession::tick(&doc, &JobSystem)` (per frame, next to `Document::poll`) spawns the `Autosave` job when
  there is no snapshot yet, when `seq` advanced and `snapshot_interval` elapsed, or when forced. After a snapshot the older
  snapshots are deleted and the writer rewrites the journal without records `<= seq` (tmp + rename). `snapshot_now` is the blocking
  form. Forced snapshots: an undo/redo that reaches an entry older than the last snapshot cannot be replayed from a journal that
  starts there, so it is not journaled and a snapshot is requested instead (until it finishes, a crash recovers the pre-undo state).
- **Lock and discovery.** `<dir>/<uuid>/lock` is held with `File::try_lock` for the session's lifetime. `find_recoverable` returns
  folders whose lock can be taken and that hold a snapshot, newest first; `recover(&candidate) -> Result<Document, FormatError>` loads
  the newest snapshot and replays `seq > snapshot_seq` through `Document::apply/transaction/undo/redo`, then `mark_dirty()`.
  `recover_with_report` also returns the replay count and why replay stopped (a torn last line, a failing command). `finish()` is the
  clean close (deletes the folder); dropping the session without it leaves the folder, as a crash does. `RecoveryCandidate::discard`
  deletes a folder it can lock. `start` discards leftovers of the same uuid: the app lists candidates first.
- **FND-07.** `RecoverySession::register_panic_hook(name)` registers an `amg_jobs::diag` recovery hook that calls `flush()` (5 s cap,
  uses only the channel to the writer thread) and returns the recovery folder as "the recovery file". The hook type is
  `Fn() -> Option<PathBuf>`, not `RecoveryHook::flush()` as the spec text says.
- **Interface changes (additive).** `History::{set_observer, mark_dirty}` and `trait HistoryObserver` (history.rs; DOC-09 may hook the
  same call sites). `GeomCache::{set_backing, peek}` and `trait CacheBacking`. `SaveOptions::cache`, `LoadedDocument::cache_seed` and
  `into_document`. New re-exports in `lib.rs`: `RecoveryConfig, RecoverySession, RecoveryCandidate, Recovered, find_recoverable,
  recover, recover_with_report`; `io::{CacheExport, CacheSeed, OutputCodec, StubOutputCodec, CACHE_INDEX, CACHE_FORMAT}`. No new
  dependency. `design.json` is unchanged, so `FORMAT_VERSION` stays 1.
- **Not done / for others.** The app must call `session.attach`, `tick` every frame, `register_panic_hook`, `finish` on close, and on
  save `History::mark_saved` with a fresh `cache_export`. `clear_history` is not journaled. The journal replays with the default undo
  depth. Real geometry codecs (`OutputCodec`) come with BREP-02/MESH-02.

### 2026-10-23 — DOC-08 / DOC-14 integration (merge review)
- A DOC-08 bake (entering Direct mode, or a Direct-mode feature via `commit_bake`) records its
  commands, but replaying them needs evaluated geometry the recovered document does not have.
  `History` now reports such commits through `HistoryObserver::on_opaque_commit` (defaulting to
  `on_commit`), and the crash journal answers with a forced snapshot instead of a journal line.
  Undo/redo depth restarts at zero, so stepping back across a bake also snapshots. Test:
  `entering_direct_mode_snapshots_instead_of_journaling`.
- Recovery builds the document with `Document::from_design`, so the DOC-09 `DocumentReplaced`
  event is queued on recovery as well.

### 2026-10-23 - DOC-10 configurations
- **Model.** `config.rs`: `Config { name, params: BTreeMap<ParamId, String>, suppressed:
  BTreeMap<FeatureId, bool> }` (overrides relative to the base design; a replacement expression
  source per parameter, a forced suppression state per feature) and `ConfigTable { configs:
  PMap<ConfigId, Arc<Config>>, active: Option<ConfigId> }` as `Design::configs`. Config ids come
  from the same `next_id` counter (owner kind `"config"`). Names are non-empty and unique.
  Accessors: `Design::{configs, active_config, active_config_data, effective, with_config}`;
  re-exports `Config`, `ConfigTable`.
- **Commands (all replayable on the design alone).** `SetActiveConfig` (spec), plus `AddConfig`
  (returns `CreatedId::Config`), `RenameConfig`, `DeleteConfig` (deactivates if active),
  `SetConfigParam { expr: Option<String> }`, `SetConfigSuppressed { suppressed: Option<bool> }`.
  `CreatedId` gains `Config(ConfigId)`. They are allowed in both design modes. Because they
  replay from the design alone they use the normal `on_commit` journal path; `Undo`/`Redo` of an
  activation journals like any other step, and a recovery snapshot (compact `.amg`) carries the
  table. Test: `config_commands_are_journaled_and_replayed_after_a_crash`.
- **Evaluation.** `recompute()` calls `Design::effective()` (borrowed, free, when no config is
  active) and runs the pass on the result: `ParamTable::with_exprs` replaces the overridden
  expressions and rebuilds the table at once, so overrides may reference each other in any
  order; suppression flags are forced on the copy (`Timeline::force_suppressed`, no revision
  bump). The copy keeps the revision, so `Evaluated::revision` still means the authored revision.
  Previews go through the same function and therefore see the active config.
- **Per-config cache keys.** Keys already hash the *values* a feature reads and the keys of its
  inputs, so a config gets its own keys exactly where its values differ and shares entries where
  they agree (no config id in any key; the 3-config test shows 0 computes on every revisit, and
  `configs_with_equal_values_share_cache_entries` that equal values share). A suppressed node
  writes nothing, so downstream keys and health differ naturally. Persistence:
  `Document::cache_export` now also lists the last keys of every other configuration visited in
  the session (`Document::retained_keys`), so a saved file reopens with all of them cached
  (`a_persisted_cache_serves_every_configuration_after_load`).
- **Integrity.** An override edit is rejected unless the config still evaluates (syntax, unknown
  name, units, cycle). Base edits that could break a config (`SetParamExpr`, `RenameParam`,
  `DeleteParam`, `SetDesignMeta`, `AddParam`) are checked against every config and refused as a
  whole (`CommandError::Invalid("would break configuration ...")`); `RenameParam` rewrites the
  override expressions with the same token-span rewrite. Deleting a parameter or feature drops the
  overrides that name it (also on entering Direct mode); undo restores them (snapshots). `validate`
  checks a loaded table (ids exist, names, active exists, every config evaluates).
- **Format: `FORMAT_VERSION` 2 to 3.** `design.json` gains `configs: { configs: [[id, config]...],
  active }` (the field is `serde(default)` on load too). `migrate_v2_to_v3` inserts an empty table.
  Fixture `tests/fixtures/format/v2.amg` was generated by the v2 build before the change
  (`regenerate_v2_fixture`, ignored test) and is never edited; `v1_fixture_loads_and_resaves_...`
  now compares the re-saved JSON minus the new empty `configs` key.
- **Events (DOC-09).** New `DocEvent::ConfigsChanged` for any table difference. When the active
  config changes or the active one is edited, `ParamsChanged` (effective expressions differ) and
  `TimelineChanged` (effective suppression differs) are raised too; geometry and health events
  follow from the recompute as usual. Editing an inactive config raises only `ConfigsChanged`.
- **Tests.** `tests/configs.rs` (volumes 24/120/720 for 3 configs via the new `test.param_box`
  test feature, revisit = 0 computes, suppression, equal-value sharing, base edits under an
  active override, cycles, rename rewrite, prune, error atomicity, save/load byte-identical,
  persisted cache, v2 migration, events, previews, crash recovery) and `tests/format.rs` v2 fixture.
- **Interface changes (additive, amg-doc only).** `Command` and `CreatedId` gain variants
  (`Command` is a closed enum: exhaustive matches elsewhere must add arms; none exist outside
  amg-doc today), `DocEvent::ConfigsChanged`, `Design` accessors above, `testing::TestParamBox`
  (`KINDS` grows to 5). No other crate changes, no new dependency.
- **Not done / for others.** UI for configurations and the configuration table dialog (lane D);
  configs of linked designs (ASM-08); configs that override feature fields other than parameters
  (by design: features read parameters); feature-level "config only" features. Reading
  `doc.design().params()` gives base values: UI code that shows the active values should use
  `Design::effective()`.

### 2026-10-26 - MESH-16 (mesh bodies; requested by lane C, additive)
- `amg_doc::stub::IndexedMesh` is now `pub use amg_mesh::IndexedMesh` (the TODO(MESH-02) stub is gone; no longer `Eq`; `Default` and `PartialEq` remain). `BodyGeom::Mesh(Arc<IndexedMesh>)` is the mesh body.
- `StubBodyCodec` encodes/decodes mesh bodies with `amg_mesh::MeshBody::{write_binary, read_binary}` (bit-exact); other kinds still use the stub tags. The old `stub:mesh` tag still decodes (empty mesh), so v0/v1 fixtures load. `design.json` is unchanged, so `FORMAT_VERSION` is unchanged.
- `RecomputeCtx::job() -> Option<&JobCtx>` (feature.rs) for features that call job-aware library code.
- `cache::estimate_bytes` counts mesh positions/triangles.

### 2026-10-26 - SK-19 (additive amg-doc hooks for `amg-features::sketch`, lane B)
- `Feature::exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)>` (defaulted to empty). `Command::AddFeature` and `Command::EditFeature`
  now turn every `Expr::Inline` it returns into a model parameter `d<n>` owned by the feature (`Design::add_model_params`) and store the
  rewritten feature; features that do not override it are unaffected. A wrong-dimension expression is refused with `CommandError::Expr`.
- `stub::SketchGeom` is no longer an empty stub: `{ plane: Plane, sketch: Arc<amg_sketch::Sketch>, report: SolveReport, profiles: Arc<ProfileSet> }`
  (it lost `Default`, `PartialEq`, `Eq`). It can move into `amg-sketch` later.
- `StubOutputCodec` refuses outputs that carry a sketch, so the cache file leaves them out and they recompute on open (decode of a legacy
  `sketch: true` entry is an error for the same reason).


### 2026-11-08 - requests from the S06 refinement (lane E, additive; implemented by ASM WPs)
See `docs/specs/S06-assemblies.md` Interfaces and `docs/notes/assemblies.md`.
- ASM-01: commands `AddOccurrence`, `DeleteOccurrences` (cascade: a component left without
  occurrences goes with its features and orphaned sub-components), `MoveOccurrence`,
  `SetOccurrenceGrounded`, `SetOccurrenceName`, `SetOccurrenceTransforms` (batch + joint
  states). Occurrence transforms must have an orthonormal linear part (rigid or mirror);
  scale gives `ModelError::InvalidValue`. `OccPath = Vec<OccurrenceId>`.
- ASM-01: `Evaluated::{placements, world_transform, body_to_world, instances, asm_diagnostics}`
  and `Placements` (authored transforms until ASM-04 solves them). This answers the S05 request
  for `Evaluated::body_to_world`. `OccurrenceTransformChanged` is also emitted when a solved
  placement changes.
- ASM-01: `Document::{active_component, set_active_component}` (session state, not undoable,
  not saved) and `DocEvent::ActiveComponentChanged`.
- ASM-03: `FeatureOutput::assembly: Option<AsmItem>`, `ConstructionGeom::Frame(Transform)`,
  module `amg-doc::joints`. Lane A code that matches `ConstructionGeom` exhaustively needs one
  more arm.
- ASM-04: `Design::joint_states: PMap<FeatureId, JointState>` (serde default empty, so
  `FORMAT_VERSION` is unchanged) and the assembly stage after the timeline pass.
- ASM-09: `BodyChangeKind::Moved { component, geom, naming }`.
- `Component::joints` stays (always empty) because `Component` is `deny_unknown_fields`;
  drop it at the next `FORMAT_VERSION` bump. Joints are timeline features, so `JointId` is
  unused.

### 2026-11-08 - requests from the S08 refinement (lane C, additive; implemented by IMP-11)
- `amg-doc::stub::SdfGraph` becomes `pub use amg_implicit::SdfGraph;` (immutable, `Send + Sync`,
  `Clone + Debug`; no `Default` or `Eq`, so the stub's derived traits go).
- The body codec stores implicit bodies with `SdfGraph::write_binary` (versioned `AMGI` magic,
  checksummed) and reads them with `SdfGraph::read_binary`, as MESH-16 did for meshes. The
  `stub:implicit` tag stays readable as an empty-graph placeholder until DOC-07 freezes the format.
- No other change: implicit bodies stay body-level only for references (S01 §Persistent naming).
### 2026-11-08 - requests from the S13 refinement (lane E, additive; needed by FEM-01, FEM-03, FEM-17)
See `docs/specs/S13-simulation.md` Interfaces and `docs/notes/simulation-fem.md` §9.
- `ExtRegistration` collection and migration on load (§11; not built by DOC-07). Also needed by S16.
- `Design::exts_of_kind(&self, kind: &str) -> impl Iterator<Item = (&ExtKey, &ExtRecord)>` (same as S16).
- `Evaluated::body_key(&self, BodyId) -> Option<CacheKey>`: key of the node that last produced the
  body's geometry (study out-of-date tracking and mesh cache).
- `Evaluated::resolve(&self, r: &TopoRef) -> Result<Resolved, ResolveError>` outside `RecomputeCtx` (DOC-06).
- Extension-record blobs outside a full save: a `BlobSource` to read a `BlobRef` from the open
  container, and pending blob bytes attached with a `SetExt` from a job result, written at the next
  save and never copied into undo snapshots (FEM result blobs are tens of MB).
### 2026-11-08 - requests from the S09 refinement (lane C, additive; implemented by FRM-16)
- `amg-doc::stub::SubdMesh` becomes `pub use amg_subd::SubdMesh;` (immutable, `Send + Sync`,
  `Clone + Debug`; no `Default` or `Eq`, so the stub's derived traits go). `amg-doc` already
  depends on `amg-subd`.
- The body codec stores Form bodies with `SubdCage::write_binary` (versioned `AMGS` magic,
  checksummed) and reads them with `SubdCage::read_binary`, as MESH-16 did for meshes. The
  `stub:form` tag stays readable as an empty-cage placeholder until DOC-07 freezes the format.
- No other change: Form bodies stay body-level only for references (S01 §Persistent naming).
  The `form.create` feature carries its cage in feature data (base64 `AMGS`), so nothing new is
  needed in the file format.

### 2026-11-10 - ASM-01 landed (lane E, additive)
- `Command::{AddOccurrence, DeleteOccurrences, MoveOccurrence, SetOccurrenceGrounded, SetOccurrenceName,
  SetOccurrenceTransforms { moves }}` (joint states added by ASM-04); module `amg_doc::assembly`
  (`OccPath`, `Placements`, `BodyInstance`, `Removed`); `Design::{is_valid_path, features_in,
  authored_world, set_occurrence_name, set_occurrence_grounded, set_occurrence_transforms,
  move_occurrence, remove_occurrences}`.
- **Behaviour change:** occurrence transforms must be rigid or mirrored; scaled/sheared ones are refused
  with `ModelError::InvalidValue` (also when loading a file).
- `Evaluated::{placements, world_transform, body_to_world, instances}`, `Evaluated::set_placements`;
  recompute fills placements with the authored transforms. `Document::{active_component,
  set_active_component}`; `DocEvent::ActiveComponentChanged`.

### 2026-11-10 - ASM-13 landed (lane E, additive; QUESTIONS #59)
- `Design::pending: PendingPositions` (`#[serde(default, skip_serializing_if = "is_empty")]`, so
  `design.json` of designs without pending moves is byte-identical and `FORMAT_VERSION` is
  unchanged; an older build refuses a file that has pending moves with an unknown-field error, per
  the wire-format policy). Accessors `Design::{pending_positions, has_pending_positions,
  captured_transform_at, seed_transform, joint_state, capture_table}`; low-level edits
  `merge_pending_positions`, `clear_pending_positions`, `place_occurrences`.
- `Command::{SetPendingPositions, CapturePositions, RevertPositions}` (history mode only,
  `CommandError::Invalid` otherwise). `CapturePositions` adds a built-in timeline feature and
  returns `CreatedId::Feature`. `SetOccurrenceTransforms` now writes the layer effective at the
  marker (the latest applying capture node that lists the occurrence, else the base) and drops the
  pending entries of those occurrences.
- Built-in feature kind `assembly.capture_position` v1 (`CapturePositionFeature`), registered by
  `amg-doc` like `core.base`; module `amg_doc::positions` (`PendingPositions`, `PositionTable`),
  `amg_doc::joints` (`ValueSel`, `JointState`, `capture_command`, `out_of_date`; ASM-04 extends it).
- `DocEvent::PendingPositionsChanged`.
- **Behaviour change:** `Command::SetMarker` clears the pending positions in the same undo entry when
  the marker actually moves. Entering direct mode folds the seeds (pending over captured over base)
  into the base transforms first, so positions stay as seen.
- **Behaviour change (DOC-03):** the occurrence transform bits in a feature's cache key come from the
  running position table (base overridden by the capture nodes before the node), not from
  `Occurrence::transform`; without capture nodes the bits are identical, so existing caches stay valid.
  `RecomputeCtx::{with_positions, occurrence_transform, path_transform}` give features the same
  captured view for in-context resolution. Recompute fills `Placements` from the seeds.

### 2026-11-11 - ASM-09 landed (lane E, additive)
- `BodyChangeKind::Moved { component, geom, naming }`: an existing body keeps its id and belongs to
  `component` from that feature on; `geom` is already in `component`'s space. The engine refuses it
  (node `Error`) when the body or the component does not exist, and otherwise sets the body with the
  new component and makes the feature the body's producer. `cache::estimate_bytes` counts its mesh;
  the cache-file wire format gains an appended `Moved` variant (entries written before still decode,
  so `CACHE_FORMAT` is unchanged; an older build treats a `Moved` entry as a cache miss).
  `design.json` is unchanged (`FORMAT_VERSION` unchanged). Exhaustive matches on `BodyChangeKind`
  outside `amg-doc` must add the arm (none existed in the workspace).
- `stub::Shape` can now carry a real B-rep: `Shape::{from_brep(amg_brep::Shape), brep() ->
  Option<&amg_brep::Shape>, transformed(&Transform) -> Result<Shape, amg_brep::KernelError>}`.
  `Shape::new()` is still the data-less placeholder (test features, stub codecs). `transformed`
  follows `amg_brep::Shape::transformed` (rigid only, also for a placeholder), so callers keep
  compiling when the stub becomes `pub use amg_brep::Shape;` (TODO(BREP-02)). The stub codecs
  still write solids as the `stub:solid` tag (a real B-rep is not persisted yet).


### 2026-11-15 - MAT-06 landed (lane G, additive; S17 request, QUESTIONS #39: typed tables)
Flagged for lane E review. All additive; existing tests and the `design.json` of documents without
materials are unchanged (`FORMAT_VERSION` unchanged, like ASM-13's `pending`).
- **`Design` tables** `materials: PMap<MaterialId, Arc<amg_materials::Material>>` and
  `appearances: PMap<AppearanceId, Arc<amg_materials::Appearance>>`, persisted as the top-level
  `design.json` arrays `materials` / `appearances` (values in id order, each value holds its id;
  omitted while empty; `#[serde(default)]` on load; duplicate ids rejected). `Design::validate`
  checks key = value id and `Material::validate` / `Appearance::validate`.
- **Read API** (`amg_doc::materials`, `impl Design`): `material`, `materials`, `appearance`,
  `appearances`, `body_material`, `body_appearance` (own key, else the material's default
  appearance), `material_users`, `appearance_users`, `mass_material(body, &MaterialPrefs,
  &LibrarySet) -> Option<MassMaterial { material, defaulted }>`.
- **Low-level edits**: `set_material`, `remove_material`, `set_appearance`, `remove_appearance`
  (`ModelError::InvalidValue` for an invalid value or a missing id).
- **Commands** (appended): `SetMaterial { material: Arc<Material> }`, `RemoveMaterial { id }`,
  `SetAppearance { appearance: Arc<Appearance> }`, `RemoveAppearance { id }`. The `Arc` fields
  serialize as the plain value (no serde `rc` feature). Removing a material or appearance a
  body's props reference gives `CommandError::InUse { what: "material" | "appearance", id: 0,
  by: <body origin feature ids> }` (the ids are strings, so `id` is 0).
- **Events** (appended): `DocEvent::MaterialChanged(MaterialId)`,
  `DocEvent::AppearanceChanged(AppearanceId)` from the authored diff. Editing a copy raises only
  that event (no `BodyPropsChanged`, no geometry events). `DocEvent` gains non-`Copy` payloads; the
  one exhaustive consumer (`amg-ui::scene`) already has a wildcard arm.
- **Builders** (crate root): `assign_material`, `assign_material_in`, `assign_material_by_id`,
  `assign_appearance`, `remove_unused_materials`, `update_from_library`.
- **Deviation: `BodyProps.material` / `.appearance` keep the `stub::MaterialKey(String)` /
  `stub::AppearanceKey(String)` newtypes** instead of becoming the `amg_materials` aliases.
  Switching would make keys written before MAT-06 (free-form strings like `"PLA"`, used by an
  existing `model.rs` test) fail to load. The stubs gained `MaterialKey::of(&MaterialId)`,
  `MaterialKey::id() -> Option<MaterialId>` (same for `AppearanceKey`) and `From<&Id>`; a key
  that is not a valid id resolves to "unassigned". The wire form is the same string either way,
  so a later switch only changes the Rust type.

### 2026-11-17 - IO-14 (S12 request items 1-2; implemented by lane G, additive)
Of the "From S12 (import/export)" requests, item 3 (the baked map persisted in `bodies/` by
DOC-07) already existed; items 1 and 2 landed with IO-14.
- **`RecomputeCtx::baked(&self, slot: u32) -> Result<&'a BodyGeom, FeatureError>`**: the baked
  payload of `BodyId { origin: this feature, slot }`. `MissingInput(Dependency::Body(id))` if
  nothing is baked there, `InvalidValue { field: "baked" }` if its geometry is not loaded.
- **`Document::add_feature_baked(&mut self, label: &str, add: Command, baked: Vec<(u32,
  BodyGeom)>, props: Vec<(u32, BodyProps)>) -> Result<CommandOutcome, CommandError>`** (in
  `direct.rs`, next to the DOC-08 bake): applies `add` (must be `AddFeature`; refused in direct
  mode like any timeline command), bakes each payload under the new feature in its context
  component with a fresh `bodies/` blob path, sets the body properties, and publishes it all as
  one undo entry. The commit is opaque to crash recovery (a snapshot instead of a journal
  entry), because `Command` cannot carry the geometry. Deleting the feature already drops its
  baked bodies (`remove_feature`).
- Tests: `crates/amg-doc/tests/baked_feature.rs`. No change to `design.json`, `FORMAT_VERSION` or
  existing tests.

### 2026-11-25 - DOC-06 landed (lane E)
The naming block of Interfaces is replaced by note §10, with these differences:
- `BodyChangeKind` gains `CreatedFrom { geom, naming, derived_from }` and `Consumed { into }`
  (the note's `Created { derived_from }` is the separate `CreatedFrom` variant). The engine records
  lineage (`Evaluated::successors`, `NamingView::derived_from`) and checks that the bodies exist.
- `NamingBuilder`: as in note §10, plus `finish_report` (returns `NamingReport { unexplained }`
  for `PartialHistory`) and `finish_topo(&dyn NamingTopology)`; `NamingTopology`, `ShapeTopo`,
  `SyntheticTopology` are public.
- Resolver: `resolve(view, kernel, tol, r)` as specified, plus `resolve_with(view, &dyn
  GeomSource, tol, r)`, `resolve_set(view, geom, tol, refs, policy)`, `GeomSource`,
  `KernelGeom`, `default_kernel()`, `warning_message`. `NamingView` gains defaulted
  `derived_from` and `feature_order`.
- `RecomputeCtx`: `resolve`, `resolve_all`, `resolve_set` (per member, so a feature knows which
  selection key each entity has), `naming_builder`, `kernel` (default kernel), `with_kernel`.
  Not done: `resolve_profile`, `region_source`.
- `Evaluated::resolve(&self, &TopoRef)` (S13 request; default kernel, model tolerance),
  `Evaluated::add_successor`, `NamingView for Evaluated`. `NodeEval::resolutions`.
- `GeomCache::{get_with, insert_with}` (resolutions next to the output).
- `TopoKind` gains `PartialOrd, Ord` and `sub_kind`/`from_sub_kind`; `MatchQuality`, `Resolved`,
  `ResolveWarning`, `ResolveError` derive serde. `BodyNaming` has a private lazy index (built on
  the first resolution, dropped by `clone`), so it is built with `BodyNaming::new` or `default`,
  and gains `list`, `instanced_names` and `estimated_heap_bytes`. `MeshSource` alias for
  `for_mesh`.
- `ENGINE_FORMAT_VERSION` 2, `CACHE_FORMAT` 2 (see the Refinement log).
- Lane D change (compile fix only): `amg-ui/src/select/naming.rs` uses `NameSeg::Gen` and sets
  `key: 0` / `radius: None` in its `TopoRef`/`GeomFingerprint` literals.
- **Request to S02 (lane A):** a public `unify_same_domain(&Shape, &UnifyOpts) -> OpResult` on
  `BrepKernel` (BREP-10). The lane-E test features call the hidden `OcctKernel::unify_coplanar`
  through `naming::default_kernel()` because the trait has none; S04's BodyOp rule (note §5.1)
  needs the trait method.

### 2026-11-25 - SOL-01 (lane A, S04 feature framework; additive)
Four `RecomputeCtx` methods and one engine line, needed by `amg_features::solid` (S04 §2, §7):
- `RecomputeCtx::before(&self) -> &'a Evaluated`: the input state, for body lineage
  (`Evaluated::successors`, followed for stale BodyOp participants), participant components
  (`OtherComponent`) and as the `NamingView` of `naming::topo_ref_at` (kernel-failure highlight).
- `RecomputeCtx::warn(&self, Diagnostic)`: a warning from code without a `FeatureOutput` at
  hand (a `SolidTool` building its tool reports a profile found only by fingerprint). Stored with
  the resolution warnings, so the engine appends it to the output like them.
- `RecomputeCtx::highlight(&self, impl IntoIterator<Item = EntityRef>)` and
  `highlights(&self) -> Vec<EntityRef>`: entities to highlight if the compute fails. The engine
  (`recompute.rs`, failed-compute branch) appends them to the node's `Health::Error` diagnostic
  `entities`; a successful compute ignores them. This is how S04's `kernel_failure` makes the
  failing edges of a kernel error reach the viewport (SOL-01 Done-when 5), since a failed
  compute returns no `FeatureOutput`.
- Not done here (still leftovers of DOC-06): `RecomputeCtx::resolve_profile` and
  `region_source`. SOL-01 resolves profiles inside `amg_features::solid::profile` (by id, else
  `ProfileSet::match_fingerprint` with a `FingerprintOnly` warning via `warn`) and builds
  `NameSource::Profile { sketch, outer }` itself (`solid::region_source`); the methods can move
  here unchanged when another lane needs them.

### 2026-11-26: optional feature inputs (added by lane B for S03 SK-09)
Additive; lane E to confirm.
- `Feature::input_is_optional(&self, dep: &Dependency) -> bool`, default `false`. For an optional input whose producer
  failed, is suppressed or rolled back, or was deleted, the recompute engine does not fail the node: it runs `compute`,
  with a cache key that marks the input missing and covers every body, sketch and construction key of the input state (the
  feature may find the entity through lineage). `Design::check_inputs` accepts a deleted producer of an optional input, so
  the feature stays editable (load already allowed it); the ordering rule is unchanged for existing producers.
- Used by `sketch.sketch` for projection sources ("unresolvable reference → `Warning`").

### 2026-11-26: baked transactions (added by lane G for S12 IO-06; additive)
- `Document::baked_transaction(label) -> BakedTransaction<'_>`: commands (`apply`, returns the created ids) and features with baked payloads (`add_feature_baked(add, baked, props)`, the same rules as `Document::add_feature_baked`) on a private copy, published by `commit` as **one** undo entry; dropping it discards everything. Like `add_feature_baked` the commit is opaque to crash recovery (snapshot, not journal). A STEP assembly import creates components, occurrences and one baked feature per part in one "Insert" entry.
- `Document::add_feature_baked` is now a one-step baked transaction; behaviour and errors are unchanged (`tests/baked_feature.rs` passes unchanged, plus `baked_transaction_is_one_undo_entry`).
- Re-exported from the crate root: `BakedTransaction`. No change to `design.json`.

### 2026-11-28: context-body reads (DOC-15, lane E; additive)
- `Feature::context_reads(&self) -> Option<ContextBodies>`, default `None`: the bodies a feature
  reads besides `inputs()`. `ContextBodies { Context, Component(ComponentId), All }`, re-exported
  from the crate root. The recompute engine adds those bodies' state to the node's cache key.
  A feature that searches `RecomputeCtx::before()` for bodies it doesn't list must declare it.
  `Feature` wrappers that delegate to another feature must forward it.
- No change to `Dependency`, `design.json` or `ENGINE_FORMAT_VERSION`.
- Lane A code touched (declaration only): `solid::extrude`, `solid::pattern` (and mirror).

### 2026-11-28: bodies of other components in body operations (lane C for S04 SOL-24; lane E to confirm)
Small changes in `recompute.rs`; no change to `Dependency`, `design.json` or `ENGINE_FORMAT_VERSION`.
- Cache key: a feature whose `inputs()` list a `Dependency::Body` of a component other than its
  context (S04: a cut in an assembly context on a body of a sub-component) now hashes every
  occurrence on the root paths of its context and of those components, at the captured position
  (never the pending one). Only such features hash this section, so every existing key keeps its
  layout. Without it, moving the sub-component left the cut cached at the old placement.
- `BodyChangeKind::CreatedFrom` puts the new body in the component of its `derived_from` body
  (before: the baked component, else the node's context). Same result for every existing feature
  (their pieces split off bodies of their own context); a piece split off a sub-component body
  stays in that sub-component.
- Test: `crates/amg-features/tests/solid_component/occt.rs` (`dw3_*`: the moved occurrence
  recomputes the cut; both pieces of a split stay in the sub-component). `cargo nextest run -p
  amg-doc` passes unchanged.

### 2026-11-28: cancellable blocking recompute (SCR-07, lane E; additive)
- `Document::recompute_blocking_with(&mut self, jobs: &JobSystem, cancel: &CancelToken) -> Result<(), RecomputeError>`
  (requested by S18 on 2026-11-08): like `recompute_blocking`, but returns `Cancelled` as soon as `cancel` is
  cancelled, without waiting for the job to stop; the document stays stale and finished outputs stay cached. An
  already evaluated document returns `Ok` whatever the token says. It polls the job handle (sleep up to 1 ms),
  because `amg-jobs` has no wait that also watches a foreign token.
- `recompute_blocking` is unchanged. Test: `tests/document.rs` `blocking_recompute_can_be_cancelled_from_outside`.

### 2026-11-29: origin references (CON-05, lane A; additive, lane E to confirm)
- `naming::OriginItem` (re-exported at the crate root): `Point`, `XAxis`, `YAxis`, `ZAxis`,
  `XYPlane`, `YZPlane`, `XZPlane`, with `ALL`, `is_plane`, `is_axis` and `geom()` (the
  component-space `ConstructionGeom`: point at zero, axes and planes through it, `Plane::XY / YZ /
  XZ` frames). Same variants and serde form as S05's `OriginEntity`, which now re-exports it.
- `EntityRef::Origin(OriginItem)`: the origin of the context component; inside `InContext`, of the
  component the path ends in. Serialized `{"Origin":"XYPlane"}`; no existing variant changed, so
  older files read and write unchanged. It always resolves (no producer).
- `Dependency::producer()` is `None` for an `Entity` dependency on the origin (the private
  `entity_producer` returns `Option`). Recompute cache key: such a dependency hashes tag 2 and the
  item (`origin_tag`) instead of a producer key; every existing key keeps its layout.
- Tests: `naming::tests::{origin_refs_serialize_compactly_and_older_refs_read_unchanged,
  an_origin_dependency_has_no_producer}`; `amg-features/tests/construct_origin.rs` (save / load,
  recompute without the cache). `cargo nextest run -p amg-doc` passes unchanged.

### 2026-12-01 - ASM-03 landed (lane E, additive)
- `amg_doc::joints` gains the joint data and math of S06 (`Frame`, `JointKind`, `JointAxis`,
  `Limits`, `JointEval`, `RigidGroupEval`, `MotionLinkEval`, `AsmItem`, `AsmError`,
  `ValueSel::is_angle`, `joint_values`, `joint_transform`, `residuals`, `snap_placement`).
- `FeatureOutput::assembly: Option<AsmItem>` (every `FeatureOutput` literal in the workspace already
  uses `..FeatureOutput::default()`). The engine stores each healthy node's item:
  `Evaluated::{asm_item, asm_items, set_asm_item}`.
- `ConstructionGeom::Frame(Transform)` (a joint origin). Exhaustive matches need one more arm
  (done in `amg-features` and `amg-ui`). Cache file: wire variant `Frame` appended (older entries
  decode); outputs with an assembly item are not written (the node recomputes on open).
  `CACHE_FORMAT`, `FORMAT_VERSION` and existing `design.json` unchanged.
- `Placements::{parent_of, component_of, relative(from, path)}`.
- Details: S06 Refinement log 2026-12-01 (ASM-03).

### 2026-12-01 - ASM-04 landed (lane E, additive)
- `amg_doc::joints`: the joint solver (`solve_assembly`, `SolveOptions`, `AsmSolution`, `AsmStats`,
  `AsmDiagnostic`, `AsmIssue`), the assembly stage (`assembly_stage`, `StageOutput`,
  `items_in_order`) and the drag (`AsmDrag`, `DragTarget`, `DragFrame`, `Stop`, `ContactCheck`).
- Recompute: after the timeline pass the assembly stage solves the seeds; solved placements go to
  `Evaluated::placements`, findings to `Evaluated::asm_diagnostics` and as `Health::Warning` on
  the joint nodes; `Evaluated::{joint_state, asm_dof, asm_stats, set_asm_solution}`. Designs
  without assembly items are unaffected. `GeomCache` keeps the last 4 stage solutions by key.
- `Command::PlaceOccurrences { moves, joint_states }`; `Design::joint_states` base layer
  (serde-defaulted, omitted while empty: no `FORMAT_VERSION` bump, existing `design.json`
  unchanged), `Design::{base_joint_state, place_joint_states}`.
- Details: S06 Refinement log 2026-12-01 (ASM-04).

### 2026-12-01 - ASM-12 landed (lane E, additive)
- `Placements::with_locals(&self, moves: &[(OccurrenceId, Transform)]) -> Placements`: a copy
  with some local transforms replaced (the drag tool's overlay of the released, rest-applied
  place). No behaviour change.
- Details: S06 Refinement log 2026-12-01 (ASM-12).

### 2026-12-01 - IMP-11 landed (lane C, additive; requested by the S08 refinement 2026-11-08)
- `amg_doc::stub::SdfGraph` is now `pub use amg_implicit::SdfGraph` (the TODO(IMP-01) stub is
  gone; it lost `Eq` and `PartialEq`). Deviation from the 2026-11-08 request: it keeps
  `Default`, which `amg-implicit` now implements as the empty solid (field > 0 everywhere,
  empty bounds), so existing callers of `SdfGraph::default()` (amg-doc naming tests, amg-ui
  and amg-features tests) compile unchanged.
- `StubBodyCodec` encodes implicit bodies with `SdfGraph::write_binary` (`AMGI`, versioned,
  checksummed) and decodes `AMGI` bytes with `SdfGraph::read_binary` (same graph hash, bit-exact
  re-encode). The old `stub:implicit` tag still decodes (to the empty solid), so earlier files
  load. `design.json` is unchanged, so `FORMAT_VERSION` is unchanged. Test:
  `crates/amg-doc/tests/implicit_body.rs`.
- No other change: `cache::estimate_bytes` does not count implicit graphs yet (small without
  mesh payloads; IMP-08 `implicit.from_body` may add it).

### 2026-12-01 - ASM-05 landed (lane E; behaviour change in the solver, no API change)
- `amg_doc::joints` solver: a rigid cluster (rigid group or rigidly joined occurrences) now
  follows a member that was moved on its own. A cluster is seeded from its root (lowest node);
  when another member has a pending move that disagrees with the cluster (> 1e-9 mm) and the root
  has none (or that member is the only disagreeing pending member while ≥ 2 pending members
  agree), the root's seed is taken from that member. Before, such a move snapped back.
  `ContextModel::write_back` compares the solved pose with the incoming placement instead of the
  (possibly re-seeded) node seed. Designs without rigid clusters, or whose cluster members agree,
  solve exactly as before (ASM-04 tests, goldens and benches unchanged).
- Details: S06 Refinement log 2026-12-01 (ASM-05).

### 2026-12-01 - IO-10 (lane G, S12 canvases) - additive, `amg_doc::recovery`
- The crash-recovery journal holds commands only, so an extension record that lists blobs
  (canvas pictures) could not be snapshotted (`SaveOptions::default()` has no payloads:
  `MissingBlob`, and the failed snapshot set `force`, retrying every tick). Additive fix:
  - `RecoverySession::add_blob(&self, BlobRef, Arc<[u8]>)`: payloads the snapshots write
    (`write_snapshot` passes them as `SaveOptions::blobs`; unlisted payloads are not written);
  - a commit with an `AddExt` / `SetExt { record: Some(_) }` whose record lists blobs forces a
    snapshot (the journal line is still written);
  - `Recovered::blobs: BlobStore` (new pub field: the snapshot's payloads).
- Designs without blob-carrying records behave exactly as before (all DOC-14 recovery tests
  unchanged). New test `crates/amg-doc/tests/recovery_blobs.rs`. `amg-ui` hands every document
  blob to its session (`DocTab::add_blob`).

### 2026-12-02 - IO-20 (lane G, S12 imported-body naming) - additive, `amg_doc::Feature`
- New defaulted trait method `Feature::output_revision(&self) -> u32` (default 0): the revision
  of what `compute` makes from unchanged data, folded into the cache key only (never stored).
  `node_key` hashes it (tag `0xfa`) only when it is non-zero, so every existing key keeps its
  layout and value; a non-zero revision also changes the keys of the features that read the
  feature's bodies.
- Why: `io.import_brep` now names its bodies (`BodyNaming::for_import`). A document saved by an
  older build with its geometry cache (DOC-14) would otherwise reopen with the cached, unnamed
  import outputs under the same key, so the imported faces stayed unpickable until the import
  was edited. `ImportBrepFeature` returns 1, so those entries miss once and the import
  computes with names on the first recompute after open. Use it the same way whenever a newer
  build computes a different output from the same feature data and a feature `v` bump (which
  changes stored files) is not wanted.
- No other code in `amg-doc` changed. Test: `crates/amg-doc/tests/output_revision.rs` (an older
  build's saved cache is used by that build and recomputed by the newer one; revision 0 hashes
  nothing).

### 2026-12-03 - FEM-01 (lane F, S13 study record) - additive, three of the S13 requests of 2026-11-08
- `amg_doc::ExtRegistration { kind, version, migrate }` with `inventory::collect!` (in
  `registry.rs`), plus `ext_registration(kind) -> Option<&'static ExtRegistration>` and
  `ext_registrations()`. Registration only: `amg-doc` still stores `ExtRecord::data` verbatim and
  does **not** migrate extension records on load (left for lane E; S01 §11 "migration for free"
  is not done). Owners keep checking `version` in their `from_record` (`fem.study`,
  `am.print_setup`).
- `Design::exts_of_kind(&self, kind) -> impl Iterator<Item = (&ExtKey, &ExtRecord)>` (the S13/S16
  request; a filter over `exts()`).
- `Evaluated::body_key(&self, BodyId) -> Option<CacheKey>` and the builder
  `Evaluated::set_body_key`: the cache key of the node that last created, modified or moved the
  body (for direct-mode baked bodies, the baked-blob key `seed_direct` already computed). The
  recompute pass already kept this map (`Pass::body_key`) for dependency keys; `Pass::run` now
  copies the entries of bodies that exist at the end into the `Evaluated`, and `remove_body`
  drops a body's key. No key, file format or event changes. Tested from
  `crates/amg-features/tests/sim_study.rs` (`body_key_follows_the_last_writer_and_its_upstream_inputs`).
- Still open from the S13 list: blob read/write for extension records outside a full save
  (`BlobSource`, pending blobs on `SetExt`, FEM-17).

### 2026-12-03 - SCR-01 (lane E, S18 Python transactions) - additive, `amg_doc::History`
- Undo groups, requested by the S18 refinement (2026-11-08) for SCR-03 and landed early because
  SCR-01's `with doc.transaction():` needs them headless:
  `History::begin_group(&mut self, label: &str) -> GroupToken`, `end_group(&mut self, GroupToken)`,
  `cancel_group(&mut self, GroupToken) -> bool` and `in_group(&self) -> bool`; `GroupToken` is
  exported from the crate root. While a group is open, every published step (`apply`, a committed
  `Transaction`, a direct-mode bake) merges into one `UndoEntry` with the group's label (first
  `before`, last `after`, commands concatenated; the merged entry gets a fresh `seq`, so
  `is_dirty` stays right). Steps are visible at once, unlike a `Transaction`. Groups nest flat.
  `cancel_group` on the outermost group restores the state before `begin_group` and drops the
  entry (no redo entry); an inner token only closes the inner level. Undo/redo inside a group work
  on whole entries (S18's Python layer refuses them inside a transaction).
- Not done (SCR-03): crash-journal `GroupBegin`/`GroupEnd` records. The observer still gets one
  `on_commit` per step and one `on_undo` for a cancelled group, so a journal replay of a cancelled
  multi-step group would undo only its last step; nothing in the app opens groups yet.
- No behaviour change without groups. Test: `tests/commands.rs`
  `undo_group_merges_steps_and_cancel_restores`.

### 2026-12-04 - MAT-02 (lane G, S17 per-face appearance overrides) - additive, `BodyProps` + `amg_doc::materials`
The S17 request of the 2026-10-20 refinement ("`face_appearances`", see S17 §`amg-doc`
additions), implemented by lane G. Flagged for lane E review; all additive, existing tests unchanged,
`FORMAT_VERSION` unchanged.
- **`BodyProps.face_appearances: Vec<(FaceSelector, AppearanceKey)>`**,
  `#[serde(default, skip_serializing_if = "Vec::is_empty")]`: `design.json` of documents without
  overrides is byte-identical, older files load. The only struct literals without `..` were in
  `amg-doc` itself (`model.rs` default and one test), so no other crate needed a change.
  `BodyProps::check` refuses a `FaceSelector::Face` whose `TopoRef.kind` is not `Face`.
- **`FaceSelector`** (`amg_doc::materials`, re-exported): `Face(TopoRef)` (a DOC-06 face
  reference of a solid; the S17 text said `EntityRef` faces, the `TopoRef` inside
  `EntityRef::Topo` is stored so nothing else can be put there) or `MeshGroup(u32)` (an S07
  `FaceGroupId`). `same_target` (equal, or face references with the same persistent name).
- **Resolution**: `resolve_face_appearances(&Design, &Evaluated, &dyn BrepKernel, BodyId) ->
  FaceAppearances { faces: BTreeMap<u32, Arc<Appearance>> /* B-rep face index */, groups:
  BTreeMap<u32, Arc<Appearance>> /* mesh group id */, warnings: Vec<(usize, ResolveWarning)>,
  problems: Vec<(usize, FaceOverrideProblem)> }` (+ `is_empty`, `mesh_triangles(&IndexedMesh)`).
  Face references go through `naming::resolve` at the end of the timeline; later entries win;
  anything that does not resolve (`Unresolved(ResolveError)`, `OtherBody`, `MissingGroup`,
  `WrongBody`, `UnknownAppearance`) is reported, never guessed.
- **Builders**: `assign_face_appearance(&Design, BodyId, &[FaceSelector], &Arc<Appearance>) ->
  Vec<Command>` (`SetAppearance` if needed + one `SetBodyProps`, replacing an override of the same
  face) and `clear_face_appearances(&Design, BodyId, Option<&[FaceSelector]>) -> Vec<Command>`.
- **Behaviour change (MAT-06 API)**: `Design::appearance_users` and `remove_unused_materials`
  count face overrides, so `RemoveAppearance` of an appearance used only by a face override gives
  `CommandError::InUse` and "remove unused" keeps it.
- Tests: `amg-doc/tests/face_appearances.rs` (mesh face groups through save/load, builders,
  usage, problems) and the golden `amg-features/tests/materials_face_override.rs`
  (`tests/golden/materials/face_override_fillet.json`: a fillet-face override after an upstream
  sketch edit and a save/load, `--features occt`).

### 2026-12-05 - GEN-07 (lane F, S14 outcome body) - additive, `amg_doc::direct`
- `Document::edit_feature_baked(&mut self, label, edit: Command, baked: Vec<(u32, BodyGeom)>)
  -> Result<CommandOutcome, CommandError>` and `BakedTransaction::edit_feature_baked(edit,
  baked)`: the counterpart of `add_feature_baked` for re-baking. `edit` must be
  `Command::EditFeature`; each `(slot, geom)` replaces the existing baked body
  `BodyId { origin: <feature>, slot }` (it keeps its component and gets a fresh blob path), all in
  one undo entry, atomic, opaque to crash recovery like `add_feature_baked`. Refused
  (`CommandError::Invalid`) for another command, a repeated slot or a slot with no baked payload.
  S14 uses it to re-convert a `gen.outcome_body` with other options (feature data and body change
  together). The recompute cache keys a feature on its data, not on its baked payloads, so callers
  change the feature data with the payload (`OutcomeBodyFeature::payload` is the payload's hash).
  No format, key or event change. Tested in `crates/amg-doc/tests/baked_feature.rs`
  (`edit_feature_baked_replaces_the_payload_in_one_undo_entry`: one entry, fresh blob, undo/redo,
  save/load, refusals change nothing).

### 2026-12-06 - FRM-16 landed (lane C, additive; requested by the S09 refinement 2026-11-08)
- `amg_doc::stub::SubdMesh` is now `pub use amg_subd::SubdMesh` (the data stub is gone, and with
  it the `data_stub!` macro that only it used). As requested it has no `Default`, `PartialEq` or
  `Eq`; `SubdMesh::empty()` is the data-less body (a cage without elements). The one caller of
  `SubdMesh::default()`, `amg-features/tests/sim_generative.rs` (a Form body stand-in for a
  precheck test), now calls `SubdMesh::empty()`: a one-line test change in lane F's file.
- `StubBodyCodec` encodes Form bodies with `SubdCage::write_binary` (`AMGS`, versioned,
  checksummed) and decodes `AMGS` bytes with `SubdCage::read_binary` (validated, same cage hash,
  bit-exact re-encode). The old `stub:form` tag still decodes (to `SubdMesh::empty()`), and the
  empty body encodes back as `stub:form`, so earlier files load and re-save byte-identical.
  `design.json` is unchanged, so `FORMAT_VERSION` is unchanged. Tests:
  `crates/amg-doc/tests/form_body.rs`.
- No other change: Form bodies stay body-level for references (`naming::resolve` still returns
  `Unsupported`), and `cache::estimate_bytes` does not count cages (small; derived meshes live
  in the `amg-features::form` export cache).

### 2026-12-07 - ASM-06 landed (lane E, S06 motion) - additive, `amg_doc::joints`
- `AsmDrag` is `Clone` and gains `for_joint`, `drive_to`, `drive_steps`, `release_drives`,
  `unknowns`, `joints`, `joint_state`, `moved` and `finish_driven`; new `Drive`, `MAX_TURN`,
  `move_command`, `Stop::Blocked(FeatureId, ValueSel)`, `AsmError::Study(String)`,
  `impl From<amg_core::Cancelled>` and `impl amg_core::Diagnostic` for `AsmError`.
- Behaviour: `AsmDrag::drive` (no caller before ASM-06 outside tests) now ramps to its target,
  counts turns and stops at limits instead of jumping. The recompute stage and viewport drags are
  unchanged. No command, event, key or format change.
- Details: S06 Refinement log 2026-12-07 (ASM-06).
