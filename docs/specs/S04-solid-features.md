# S04 — Solid modeling features

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 / P1 |
| **Crates** | `amg-features::solid`, `amg-features::dialog` (the shared dialog-schema module S11 renders) |
| **Lane** | A |
| **Depends on** | S01 (DOC-06 naming framework, DOC-12 preview recompute, `Feature` trait); S02 (BREP-03/04/05/06/07/10/14/15/16, BREP-11 for threads and coils; requests R-S04-1..9); S03 (SK-06/SK-15 profiles, SK-19 `SketchGeom`, SK-10 text); S05 (CON-03 reference resolution); S20 (KH-03 fillet chain, KH-08/KH-18 loft builder, `HardenedKernel`); S06 (ASM-01/02 for component operations) |
| **Parity** | [Solid modeling](../03-fusion-parity.md#solid-modeling-s04) |

## Summary
Every Fusion "Solid" tab feature as a timeline `Feature` in `amg-features::solid`. A feature
takes inputs (profiles, faces, edges, bodies, construction geometry, `Expr` values), builds a
**tool** through `BrepKernel`, applies a **body operation** (new body, join, cut, intersect;
new component through the dialog), and returns bodies with persistent names built by the
rules of [persistent-naming.md](../notes/persistent-naming.md) §5. Each feature also
registers a declarative **dialog schema** (`amg_features::dialog`, the shape S11 asked for in
its Interfaces §B), so S11 builds the dialog, command, toolbar entry and timeline entry
generically, and S18 builds Python bindings from the same schema. Reasoning and algorithms
are in [docs/notes/solid-features.md](../notes/solid-features.md).

## Scope
**In:**
- The shared framework: `BodyOp` and participants, extents, profile → face conversion,
  tangent-chain helpers, the `SolidTool` trait (tools for pattern/mirror), error mapping to
  highlighted entities, preview behaviour, `amg_features::dialog`.
- Features: extrude (incl. thin), revolve, primitives (box, cylinder, sphere, torus, coil,
  pipe), fillet (constant, chord, variable, setback), chamfer, shell, draft, scale, thicken,
  combine, split body, split face, silhouette split, pattern (rectangular, circular, path;
  bodies, faces, features, components), mirror, move/copy, align, offset face, replace face,
  delete face, press-pull (command dispatch only), sweep, loft (dialog and feature on S20's
  builder), hole and thread (with standards tables), rib, web, emboss, boundary fill, patch,
  stitch, unstitch, reverse normal; later ruled/extend/trim/untrim, rule fillet, derive,
  sheet metal.
- Golden tests in `tests/golden/solid/`, the Fusion-parity harness and the recompute budget
  bench.

**Out:**
- Kernel operations themselves (S02) and their robustness strategies (S20). S04 only asks
  for additive kernel calls (Interfaces, "Kernel calls").
- The naming *scheme* and resolver (S01 DOC-06, the naming note). S04 applies the rules.
- Dialog rendering, manipulators and viewport highlight (S11 UI-05/UI-06, S10).
- Construction planes/axes/points (S05 CON-01/02); S04 resolves them through CON-03.
- Mesh features and mesh booleans (S07). Solid features reject mesh participants.
- Form/SubD (S09), "Create form" (S09).
- Physical material and appearance (S17), though Fusion lists them in the same toolbar.
- G2 (curvature-continuous) fillets: needed (owner, QUESTIONS #55) but OCCT can't build them.
  SOL-05 ships G1 only; G2 is planned with the Phase 7 Rust fillet engine (S20 KH-10).
- Full-round fillet: not in the parity matrix; added when the owner asks for it.

## Design

### 1. Module layout and kinds
- `amg-features::solid` with one submodule per feature group (`common`, `extent`, `extrude`,
  `revolve`, `primitive`, `fillet`, `shell`, `draft`, `transform`, `combine`, `split`,
  `pattern`, `face_ops`, `sweep`, `loft`, `hole`, `thread`, `rib`, `emboss`, `surface`,
  `standards`). It follows the existing `amg-features::mesh` pattern: plain serde structs with
  `#[serde(deny_unknown_fields)]`, `amg_doc::register_feature!(Type, "solid.<name>", version
  = 1)`, and a `pub fn link() {}`.
- `amg-features::dialog` is a sibling top-level module (S11 §B: the schema types must live
  below `amg-ui`). Lane A owns it through SOL-01. Other lanes (mesh, construct, sim, AM)
  register their own schemas with it.
- Kinds: `solid.extrude`, `solid.revolve`, `solid.box`, `solid.cylinder`, `solid.sphere`,
  `solid.torus`, `solid.coil`, `solid.pipe`, `solid.fillet`, `solid.chamfer`, `solid.shell`,
  `solid.draft`, `solid.scale`, `solid.thicken`, `solid.combine`, `solid.split_body`,
  `solid.split_face`, `solid.silhouette_split`, `solid.pattern`, `solid.mirror`,
  `solid.move`, `solid.align`, `solid.offset_face`, `solid.replace_face`,
  `solid.delete_face`, `solid.sweep`, `solid.loft`, `solid.hole`, `solid.thread`,
  `solid.rib`, `solid.web`, `solid.emboss`, `solid.boundary_fill`, `solid.patch`,
  `solid.stitch`, `solid.unstitch`, `solid.reverse_normal`. Kinds are stable forever.
- A naming-rule change bumps the feature's `version` and adds a migration (naming note §12).

### 2. Inputs, references and resolution
- Profiles are `EntityRef::Profile { sketch, profile, fingerprint }` (resolved with
  `ctx.resolve_profile`) or planar faces `EntityRef::Topo` (kind `Face`).
- Picked faces, edges and vertices are `TopoRef`s with a selection key (naming note §5.1).
  Set-valued fields (fillet edges, shell faces, draft faces, pattern faces) resolve with
  `SetPolicy::DropMissing`; single-valued ones (axis, extent target, mirror plane, split
  tool) with `AllOrError`.
- Axes, planes and points are `construct::RefInput` (origin entity or `EntityRef`), resolved
  with S05's `construct::resolve::resolve_input` (CON-03) to `RefGeom`, then
  `construct::math::{line_of, plane_of, point_of, axis_of}`.
- `inputs()` lists every reference: `Dependency::Body` per participant,
  `Dependency::Entity` per ref, `Dependency::Sketch` per profile's sketch,
  `Dependency::Construction` per construction ref, `Dependency::Feature` for pattern seeds.
- `exprs()`/`exprs_mut()` list every `Expr` with its dimension (`Dim::LENGTH`, `Dim::ANGLE`,
  `Dim::NONE` for counts and fractions).

### 3. Body operations
Full rules in the note §2. Summary:
- `BodyOp` is `NewBody | Join | Cut | Intersect`. "New component" is a dialog option that
  wraps the feature in a transaction with `AddComponent` (SOL-24), not a stored value.
- `participants: Vec<BodyId>` is stored; the dialog fills it with the bodies the preview tool
  touches (Fusion's "Objects to cut"). Missing participants are followed through
  `Evaluated::successors` or dropped with a warning.
- Join keeps the first touched participant's `BodyId` and marks the other touched ones
  `Consumed { into }`; with nothing touched it makes a new body and warns. Cut splits pieces
  into `BodyId { self, k }` with `Created { derived_from }` (S02 `OpResult::per_solid`); with
  nothing touched it fails (`NothingToCut`). Intersect deletes empty participants and fails if
  all are empty.
- Every boolean result is simplified with `unify_same_domain` (faces + edges), composed into
  the history before naming (naming note §5.1, QUESTIONS #48).
- Participants must be solid bodies of the feature's context component or of a component
  placed exactly once below it (SOL-24, Fusion's assembly context: the tool is moved into the
  participant's component space; `WrongBodyKind`, `OtherComponent`, `AmbiguousPlacement`,
  `MirroredPlacement`; a join fuses bodies of one component only, `MixedComponents`).

### 4. Extents (extrude, revolve, hole, rib)
Full algorithm in the note §3.
- Direction: one side, two sides (independent extent and taper per side), symmetric (half or
  whole length).
- Extent: distance; to object (plane, face, body, vertex; offset; extend faces); all.
- Start: profile plane, offset, or a planar object.
- "To object" on a parallel plane or planar face is an exact distance. Otherwise S04 builds a
  finite long prism and splits it with the target (extended to its untrimmed surface if
  `extend`), keeping the piece that holds the profile. "All" uses the context component's
  bounding boxes. No infinite solid ever reaches a boolean.
- Revolve uses the same `Extent` enum with angles: `Distance` is an angle, `ToObject` splits a
  full revolution with the target, and `Full` is 360°.

### 5. Tools, pattern and mirror
- Each additive/subtractive feature implements `SolidTool`: it returns its tool solids, their
  names (by its own rules) and its `BodyOp` target. A `ToolRegistration` (inventory) lets
  `solid.pattern`/`solid.mirror` call any seed's tool from its `FeatureBox`.
- Feature pattern ("identical" compute): build the seed's tool once in the pattern's
  context, place instance `k` with `Shape::transformed`, rename it with
  `BodyNaming::instanced(self, k)`, then run **one** N-ary boolean. "Adjust" compute (seed
  inputs moved per instance) is P1 (SOL-23).
- Body pattern/mirror copies bodies as `BodyId { self, k }`. Mirror uses S02's `mirrored`
  (R-S04-6), because a reflection must flip face orientations.

### 6. Preview
`ComputeMode::Preview` runs the same code with S20's `RetryPolicy::interactive()` and no
BRepCheck validation, and it still builds names (note §5). Typical previews must finish in
< 100 ms: a 20-edge profile extrude-cut into a 200-face body, a 10-edge fillet on a 200-face
body, a shell of a 100-face body. Benches: `budget/sol-extrude-preview`,
`budget/sol-fillet-preview`, `budget/sol-shell-preview`.

### 7. Failures
- `SolidError` (thiserror) for every S04 failure; it converts to
  `FeatureError::InvalidValue` (input problems) or `FeatureError::Kernel` (kernel failures).
- Offending sub-shapes from `KernelError` become `EntityRef`s via `topo_ref_at` and go into
  `Diagnostic::entities`, so the failing edge or face is highlighted. Hints come from
  `amg_core::Diagnostic`.
- Fillet and chamfer use raw BREP-06 in SOL-05. SOL-20 moves them onto S20's
  `robust::fillet::fillet` and shows `FilletDiagnosis` (failing edges, largest workable
  radius). Done (SOL-20, `solid::fillet::chain`) for fillets; chamfers stay on raw
  BREP-06 because S20 has no chamfer chain.

### 8. Standards tables
`solid::standards` holds thread and hole data in `crates/amg-features/data/threads/*.toml`
(embedded, parsed once). ISO metric coarse and fine (ISO 261 sizes M1.6–M64; ISO 68-1
profile; tap drill; ISO 273 fine/medium/coarse clearance) come with SOL-12. UNC/UNF come with
SOL-25: ISO metric + UNC/UNF; pipe threads (BSP/NPT) only on request (owner, QUESTIONS #54).
A unit test recomputes every derived column from the ISO 68-1 formulas (note §7). Print
allowances: `Hole` and `Thread` carry a per-feature `clearance` (radial mm, default 0, can be
driven by a parameter); pure ISO values otherwise; no per-design default until S16 printer
profiles exist (owner, QUESTIONS #53).

### 9. Press-pull
Press-pull is not a feature. It is a command that starts another feature's dialog from the
selection: a face → `solid.offset_face`, an edge → `solid.fillet`, a profile →
`solid.extrude`. It is registered through `dialog::DispatchRegistration`, which UI-05
renders (S11 request, SOL-09).

## Interfaces
Public API of `amg-features::dialog` and `amg-features::solid`. Bodies omitted. Types from
S01 follow the naming note §10 (DOC-06's final shapes); types from S02 follow its Interfaces.

```rust
// ===== amg_features::dialog (SOL-01; S11 Interfaces §B, adopted as is) ======================
// Everything in S11 §B: EntityFilter, FieldKey, DialogSchema, FieldSpec, FieldKind, ChoiceOption,
// ChoiceStyle, Condition, FieldValue, FieldValues, FieldErrors, ManipKind, ManipAnchor,
// DialogInit, CommandMeta, DialogRegistration, inventory::collect!(DialogRegistration).
// Additive extensions owned by S04:
pub struct DialogRegistration {
    pub kind: &'static str,
    pub schema: fn() -> &'static DialogSchema,
    pub defaults: fn(&DialogInit<'_>) -> FieldValues,
    pub read: fn(&dyn Feature, &Design) -> Option<FieldValues>,
    pub build: fn(&FieldValues, Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors>,
    pub anchors: fn(&dyn Feature, &Design, &Evaluated) -> Vec<ManipAnchor>,
    pub command: CommandMeta,
    /// NEW (S04): `Some(name)` = the user chose "New component": UI-05 commits
    /// `AddComponent { name }` + `AddFeature { context: <new component> }` in one transaction.
    /// `None` for every registration until SOL-24.
    pub new_component: Option<fn(&FieldValues) -> Option<String>>,
}
/// NEW (S04, SOL-09): a command that starts another kind's dialog chosen from the selection
/// (press-pull). UI-05 renders it like a registration without a schema.
pub struct DispatchRegistration {
    pub command_id: &'static str,                        // "solid.press_pull"
    pub dispatch: fn(&[EntityRef], &Design) -> Option<&'static str /* feature kind */>,
    pub command: CommandMeta,
}
inventory::collect!(DispatchRegistration);
pub fn registration(kind: &str) -> Option<&'static DialogRegistration>;
pub fn registrations() -> impl Iterator<Item = &'static DialogRegistration>;

// ===== amg_features::solid (SOL-01) =========================================================
use amg_brep::{BrepKernel, Shape, OpResult, SubShape, EdgeId, FaceId, geom::{Tag, Curve2d}};
use amg_doc::{BodyId, BodyNaming, Dependency, EntityRef, Expr, Feature, FeatureError,
              FeatureId, FeatureOutput, RecomputeCtx, SketchId, TopoRef, SetPolicy};
use amg_features::construct::RefInput;

pub fn link() {}

// ---- body operations (common) ----
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BodyOp { #[default] NewBody, Join, Cut, Intersect }
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OpTarget { pub op: BodyOp, pub participants: Vec<BodyId> }
impl OpTarget {
    /// `Dependency::Body` per participant.
    pub fn inputs(&self) -> impl Iterator<Item = Dependency> + '_;
}
/// A feature's tool before its body operation.
#[derive(Clone, Debug)]
pub struct ToolBody {
    pub shape: Shape,          // one solid or a compound of solids, in tool order
    pub naming: BodyNaming,    // by the producing feature's rules (Gen.feature = that feature)
    pub target: OpTarget,
}
/// Implemented by every additive/subtractive feature (extrude, revolve, primitives, sweep,
/// loft, hole, rib, web, emboss, coil, pipe).
pub trait SolidTool {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError>;
}
pub struct ToolRegistration {
    pub kind: &'static str,
    pub tool: fn(&dyn Feature, &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError>,
}
inventory::collect!(ToolRegistration);
/// `register_tool!(Extrude, "solid.extrude")` next to `register_feature!`.
#[macro_export] macro_rules! register_tool { /* submits a ToolRegistration that downcasts */ }
/// The seed's tool; `SolidError::NotPatternable` if its kind has no ToolRegistration.
pub fn tool_of(seed: &dyn Feature, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError>;
/// §3 rules: per-op semantics, successors, unify + compose, naming via ctx.naming_builder(),
/// per-solid split, Consumed/Created{derived_from}/Deleted body changes, warnings.
pub fn apply_body_op(ctx: &RecomputeCtx<'_>, tool: ToolBody, out: &mut FeatureOutput)
    -> Result<(), FeatureError>;

// ===== amg_features::solid::component (SOL-24): transaction builders, not features ===========
pub enum ComponentOpError { NoComponent(ComponentId), NotOccurrences, NoOccurrences,
    NoOccurrence(OccurrenceId), NotInContext { occ: OccurrenceId, context: ComponentId },
    Feature(FeatureError), Command(CommandError) }
/// `"Component"`, `"Component1"`, … (first free).
pub fn unique_component_name(design: &Design, base: &str) -> String;
/// [NewComponent { parent, name, identity }, AddFeature { context: <new component> }].
pub fn new_component_commands(design: &Design, parent: ComponentId, name: &str, feature: FeatureBox,
    feature_name: Option<String>) -> Result<Vec<Command>, ComponentOpError>;
/// Pattern layout of a `PatternObjects::Occurrences` pattern in `context` (seed and suppressed left out).
pub fn occurrence_pattern_transforms(design: &Design, eval: &Evaluated, pattern: &Pattern,
    context: ComponentId) -> Result<Vec<(u32, Transform)>, ComponentOpError>;
/// One `AddOccurrence { parent: context, component, transform: T_k · L }` per source and instance.
pub fn pattern_occurrences(design: &Design, eval: &Evaluated, pattern: &Pattern, context: ComponentId)
    -> Result<Vec<Command>, ComponentOpError>;
/// One `AddOccurrence` at `M · L` per source, `M` the reflection about the plane (det −1).
pub fn mirror_occurrences(design: &Design, eval: &Evaluated, mirror: &Mirror, context: ComponentId)
    -> Result<Vec<Command>, ComponentOpError>;
pub fn reflection(plane: &Plane) -> Transform;
// amg_features::dialog (SOL-24): AddFeature, or new_component_commands when
// `reg.new_component(values)` is `Some(name)`.
pub enum CommitError { Fields(FieldErrors), Component(ComponentOpError) }
pub fn new_feature_commands(reg: &DialogRegistration, values: &FieldValues, design: &Design,
    context: ComponentId) -> Result<Vec<Command>, CommitError>;
/// `unify_same_domain { faces, edges }` on `r.shape`, history composed into `r.history`.
pub fn simplify(k: &dyn BrepKernel, r: OpResult) -> amg_brep::KResult<OpResult>;

// ---- inputs (common) ----
/// The solid and names of `body` just before this feature; `WrongBodyKind` for non-solids.
pub fn input_solid<'a>(ctx: &RecomputeCtx<'a>, body: BodyId)
    -> Result<(&'a Shape, &'a BodyNaming), FeatureError>;
/// Resolved picks grouped by body, in input order (policy per §2).
pub fn resolve_subs(ctx: &RecomputeCtx<'_>, refs: &[TopoRef], policy: SetPolicy)
    -> Result<Vec<(BodyId, Vec<(SubShape, u32 /* selection key */)>)>, FeatureError>;
#[derive(Clone, Debug)]
pub enum ProfileSource {
    Region { sketch: SketchId, profile: amg_doc::stub::ProfileKey },
    Face { body: BodyId, face: FaceId, key: u32 },
}
#[derive(Clone, Debug)]
pub struct ProfileFace {
    pub face: Shape,                          // planar face
    pub plane: amg_core::Plane,               // outward normal = extrude direction
    pub edge_tags: Vec<(EdgeId, Tag)>,        // Tag = sketch entity id (§3.4 of the note)
    pub source: ProfileSource,
    pub group: u32,                           // regions of one sketch sharing edges share a group
}
/// Resolves profile regions and planar faces, converts loops (`to_curve2d`) and calls
/// `make_planar_faces` once per sketch. `NonParallelProfiles`, `NotPlanar` on bad input.
pub fn profile_faces(ctx: &RecomputeCtx<'_>, refs: &[EntityRef]) -> Result<Vec<ProfileFace>, FeatureError>;
pub fn to_curve2d(c: &amg_sketch::Curve2) -> Curve2d;           // total match (S02 §4)
pub fn tag_of(e: amg_sketch::EntityId) -> Tag;                   // Tag(u64::from(e.0))

// ---- topology helpers (common) ----
/// Edges G1-continuous with `seeds` across shared vertices (angle ≤ `angular`, R-S04-1).
pub fn tangent_chain_edges(k: &dyn BrepKernel, s: &Shape, seeds: &[EdgeId], angular: f64)
    -> amg_brep::KResult<Vec<EdgeId>>;
/// Faces G1-continuous with `seeds` across shared edges (normals sampled at 3 edge points).
pub fn tangent_chain_faces(k: &dyn BrepKernel, s: &Shape, seeds: &[FaceId], angular: f64)
    -> amg_brep::KResult<Vec<FaceId>>;

// ---- errors (common) ----
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum SolidError {
    #[error("body is not a solid")] WrongBodyKind,
    #[error("body {0:?} is in another component")] OtherComponent(BodyId),
    #[error("nothing to cut: the tool touches no participant")] NothingToCut,
    #[error("nothing to intersect: every common part is empty")] NothingToIntersect,
    #[error("profiles are not parallel")] NonParallelProfiles,
    #[error("the target does not cover the profile")] TargetMissed,
    #[error("this face type can't be extended")] ExtendUnsupported,
    #[error("the profile crosses the axis")] AxisCrossesProfile,
    #[error("the tool does not split the body")] NoSplit,
    #[error("feature kind `{0}` can't be patterned")] NotPatternable(String),
    #[error("{what} is not available in this build yet")] NotYet { what: &'static str },
    #[error("unknown thread `{0}`")] UnknownThread(String),
    #[error("{field}: {msg}")] Invalid { field: &'static str, msg: String },
}
impl From<SolidError> for FeatureError { /* Invalid/NotYet/… → InvalidValue; rest → Kernel */ }
/// KernelError → FeatureError::Kernel plus a Diagnostic whose `entities` are `topo_ref_at`
/// refs of `offending` on `body` (§7).
pub fn kernel_failure(ctx: &RecomputeCtx<'_>, body: Option<BodyId>, e: amg_brep::KernelError,
                      out: &mut FeatureOutput) -> FeatureError;

// ---- extents (SOL-01 distance; SOL-02 the rest) ----
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Extent {
    Distance(Expr),                                           // mm (extrude) or rad (revolve)
    ToObject { target: EntityRef, offset: Expr, extend: bool },
    All,
    Full,                                                     // revolve only: 360°
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtentSide { pub extent: Extent, pub taper: Expr /* rad; revolve ignores it */ }
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Direction { #[default] OneSide, TwoSides, Symmetric { whole_length: bool } }
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum Start { #[default] Profile, Offset(Expr), Object { target: EntityRef, offset: Expr } }
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ThinSide { #[default] Side1, Side2, Center }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThinSpec { pub thickness: Expr, pub side: ThinSide }

// ---- features (one struct per kind; all `#[serde(deny_unknown_fields)]`, version 1) -----
/// solid.extrude (SOL-01 minimal, SOL-02 full, SOL-18 thin).
pub struct Extrude {
    pub profiles: Vec<EntityRef>,      // Profile regions or planar Topo faces; open sketch curves only with `thin`
    pub start: Start,
    pub direction: Direction,
    pub side1: ExtentSide,
    pub side2: Option<ExtentSide>,     // Some iff direction == TwoSides
    pub flip: bool,
    pub thin: Option<ThinSpec>,
    pub target: OpTarget,
}
/// solid.revolve (SOL-03; thin in SOL-18).
pub struct Revolve { pub profiles: Vec<EntityRef>, pub axis: RefInput, pub direction: Direction,
                     pub side1: ExtentSide, pub side2: Option<ExtentSide>, pub flip: bool,
                     pub thin: Option<ThinSpec>, pub target: OpTarget }
/// Placement shared by primitives: a plane (origin plane, construction plane or planar face),
/// an in-plane origin and a rotation about the plane normal.
pub struct PrimitiveFrame { pub plane: RefInput, pub u: Expr, pub v: Expr, pub angle: Expr }
pub struct BoxPrim      { pub frame: PrimitiveFrame, pub size: [Expr; 3], pub centered: bool, pub target: OpTarget } // solid.box
pub struct CylinderPrim { pub frame: PrimitiveFrame, pub radius: Expr, pub height: Expr, pub target: OpTarget }      // solid.cylinder
pub struct SpherePrim   { pub frame: PrimitiveFrame, pub radius: Expr, pub target: OpTarget }                        // solid.sphere
pub struct TorusPrim    { pub frame: PrimitiveFrame, pub major: Expr, pub minor: Expr, pub target: OpTarget }        // solid.torus
/// solid.coil (SOL-19).
pub enum CoilSize { RevolutionsHeight { revolutions: Expr, height: Expr }, RevolutionsPitch { revolutions: Expr, pitch: Expr },
                    HeightPitch { height: Expr, pitch: Expr }, Spiral { revolutions: Expr, pitch: Expr } }
pub enum CoilSection { Circular, Square, TriangleExternal, TriangleInternal }
pub enum SectionPosition { Inside, OnCenter, Outside }
pub struct Coil { pub frame: PrimitiveFrame, pub diameter: Expr, pub size: CoilSize, pub angle: Expr /* taper */,
                  pub left_handed: bool, pub section: CoilSection, pub section_size: Expr,
                  pub position: SectionPosition, pub target: OpTarget }
/// solid.pipe (SOL-19).
pub struct Pipe { pub path: Vec<EntityRef>, pub chain: bool, pub section: CoilSection, pub size: Expr,
                  pub hollow: Option<Expr /* wall thickness */>, pub distance: Expr /* fraction 0..1 */, pub target: OpTarget }

/// solid.fillet (SOL-05; robust path SOL-20; setback SOL-21).
pub enum FilletRadius { Constant(Expr), Chord(Expr), Variable(Vec<VarRadius>) }
pub struct VarRadius { pub at: Expr /* fraction 0..1 along the chain */, pub radius: Expr }
pub struct FilletSet { pub edges: Vec<TopoRef>, pub radius: FilletRadius }
/// SOL-21: `Setback` uses S20 `robust::fillet::setback` (KH-19 corner patches); `distance: None`
/// = each corner's automatic setback (the smallest that fits). Record v2 (`fillet_migrate`:
/// v1's unit `"Setback"` → automatic setback; no `corner` / `"RollingBall"` stay rolling ball).
pub enum CornerType { RollingBall, Setback { distance: Option<Expr>, corners: Vec<CornerSetback> } }
pub struct CornerSetback { pub vertex: TopoRef /* a three-edge corner vertex */, pub distance: Expr }
pub struct Fillet { pub sets: Vec<FilletSet>, pub tangent_chain: bool, pub corner: CornerType }
/// solid.chamfer (SOL-05).
pub enum ChamferKind { Equal(Expr), TwoDistances { d1: Expr, d2: Expr, face: TopoRef }, DistanceAngle { d: Expr, angle: Expr, face: TopoRef } }
pub struct ChamferSet { pub edges: Vec<TopoRef>, pub kind: ChamferKind }
pub struct Chamfer { pub sets: Vec<ChamferSet>, pub tangent_chain: bool }

/// solid.shell (SOL-06). No faces = hollow body (R-S04-8).
pub enum ShellDirection { Inside, Outside, Both }
pub struct Shell { pub bodies: Vec<BodyId>, pub remove: Vec<TopoRef>, pub inside: Expr, pub outside: Expr,
                   pub direction: ShellDirection, pub tangent_chain: bool }
/// solid.draft (SOL-06).
pub enum DraftSides { OneSide, TwoSides { angle2: Expr }, Symmetric }
pub struct Draft { pub plane: RefInput, pub faces: Vec<TopoRef>, pub angle: Expr, pub flip: bool,
                   pub sides: DraftSides, pub tangent_chain: bool }
/// solid.scale (SOL-06).
pub enum ScaleKind { Uniform(Expr), NonUniform([Expr; 3] /* world x, y, z */) }
pub struct Scale { pub bodies: Vec<BodyId>, pub point: RefInput, pub kind: ScaleKind }
/// solid.thicken (SOL-06).
pub struct Thicken { pub faces: Vec<TopoRef>, pub thickness: Expr, pub side: ThinSide, pub target: OpTarget }

/// solid.combine (SOL-07). `tools` are `Consumed { into: target }` unless `keep_tools`.
pub struct Combine { pub target: Option<BodyId> /* None until picked */, pub tools: Vec<BodyId>, pub op: BodyOp /* Join | Cut | Intersect */, pub keep_tools: bool }
/// solid.split_body (SOL-07): pieces per the naming note (PieceSlot order).
pub struct SplitBody { pub body: Option<BodyId> /* None until picked */, pub tool: RefInput /* plane, face or body */, pub extend_tool: bool }
/// solid.split_face (SOL-07).
pub enum SplitFaceTool { Surface(RefInput), CurvesAlong { curves: Vec<EntityRef>, dir: Option<RefInput> /* None = sketch normal */ } }
pub struct SplitFace { pub faces: Vec<TopoRef>, pub tool: SplitFaceTool, pub extend_tool: bool }
/// solid.silhouette_split (SOL-22). `faces` empty = every face of `body`.
pub struct SilhouetteSplit { pub body: Option<BodyId> /* None until picked */, pub faces: Vec<TopoRef>, pub view: RefInput /* plane or axis */, pub split_body: bool }

/// solid.pattern (SOL-08 rectangular + circular on bodies and features; SOL-23 path, faces,
/// adjust; SOL-24 components).
pub enum PatternObjects { Bodies(Vec<BodyId>), Features(Vec<FeatureId>), Faces(Vec<TopoRef>), Occurrences(Vec<amg_doc::OccurrenceId>) }
pub enum Spacing { Extent(Expr), Spacing(Expr) }
pub struct PatternDir { pub dir: RefInput, pub count: Expr, pub spacing: Spacing, pub flip: bool, pub symmetric: bool }
pub enum AngleSpan { Full, Extent(Expr), Spacing(Expr) }
pub enum PathOrientation { Identical, PathDirection }
pub enum PatternKind {
    Rectangular { d1: PatternDir, d2: Option<PatternDir> },
    Circular { axis: RefInput, count: Expr, span: AngleSpan, symmetric: bool },
    Path { path: Vec<EntityRef>, count: Expr, spacing: Spacing, start: Expr /* fraction */, orientation: PathOrientation, flip: bool },
}
pub enum ComputeType { Identical, Adjust }
pub struct Pattern { pub objects: PatternObjects, pub kind: PatternKind, pub suppressed: Vec<u32 /* instance k */>,
                     pub compute: ComputeType, pub target: Option<OpTarget> /* feature patterns; None = the seeds' targets */ }
/// solid.mirror (SOL-08; components SOL-24).
pub struct Mirror { pub objects: PatternObjects, pub plane: RefInput, pub op: BodyOp /* NewBody | Join, bodies */, pub target: Option<OpTarget> }

/// solid.move (SOL-09).
pub enum MoveSpec {
    Free { matrix: [[f64; 4]; 4] },                      // from a triad drag; not parametric; row-major, translation in column 3
    Translate([Expr; 3]),
    Rotate { axis: RefInput, angle: Expr },
    PointToPoint { from: RefInput, to: RefInput },
}
pub struct Move { pub bodies: Vec<BodyId>, pub spec: MoveSpec, pub copy: bool }
/// solid.align (SOL-09).
pub struct Align { pub bodies: Vec<BodyId>, pub from: Option<RefInput> /* None until picked */, pub to: RefInput, pub flip: bool, pub angle: Expr }
/// solid.offset_face (SOL-09; R-S04-5).
pub struct OffsetFace { pub faces: Vec<TopoRef>, pub distance: Expr }
/// solid.replace_face (SOL-09).
pub struct ReplaceFace { pub faces: Vec<TopoRef>, pub with: RefInput /* plane or face */, pub tangent_chain: bool }
/// solid.delete_face (SOL-09). `heal = false` leaves an open (sheet) body (Fusion "Remove").
pub struct DeleteFace { pub faces: Vec<TopoRef>, pub heal: bool }

/// solid.sweep (SOL-10; R-S04-7 for guide surfaces).
pub enum RailScaling { None, Scale, Stretch }
pub enum SweepMode { Path, GuideRail { rail: Vec<EntityRef>, scaling: RailScaling }, GuideSurface { faces: Vec<TopoRef> } }
pub enum SweepOrientation { Perpendicular, Parallel }
pub struct Sweep { pub profiles: Vec<EntityRef>, pub path: Vec<EntityRef>, pub chain: bool, pub mode: SweepMode,
                   pub distance: Expr /* fraction */, pub taper: Expr, pub twist: Expr,
                   pub orientation: SweepOrientation, pub target: OpTarget }
/// solid.loft (SOL-11): maps onto S20 `robust::loft::LoftSpec`.
pub enum LoftEnd { Free, Direction { angle: Expr, weight: Expr }, Tangent { weight: Expr }, Smooth { weight: Expr }, PointTangent { weight: Expr } }
pub struct LoftSection { pub entity: EntityRef /* profile, face, sketch curve chain head or sketch point */, pub end: LoftEnd }
pub enum LoftGuide { None, Rails(Vec<Vec<EntityRef>>), Centerline { path: Vec<EntityRef> } }
pub struct LoftMapPoint { pub section: u32, pub s_this: f64, pub s_next: f64 }
pub struct Loft { pub sections: Vec<LoftSection>, pub guide: LoftGuide, pub closed: bool, pub ruled: bool,
                  pub merge_tangent_edges: bool, pub mapping: Vec<LoftMapPoint>, pub target: OpTarget }

/// solid.hole (SOL-12). One hole per placement point; always a cut of `participants`.
pub enum HolePlacement {
    SketchPoints { sketch: SketchId, points: Vec<amg_doc::stub::SketchEntityKey> },
    OnFace { face: TopoRef, refs: [(TopoRef, Expr); 2] /* edge + distance */ },
    AtPoint { point: RefInput, dir: Option<RefInput> /* None = face normal / sketch normal */ },
}
pub enum HoleType { Simple, Counterbore { diameter: Expr, depth: Expr }, Countersink { diameter: Expr, angle: Expr } }
pub enum Fit { Close, Normal, Loose }                                  // ISO 273 fine / medium / coarse
pub enum TapType { Simple { diameter: Expr }, Clearance { size: ThreadSize, fit: Fit },
                   Tapped { size: ThreadSize, modeled: bool, thread_depth: Option<Expr> /* None = full */ },
                   TaperTapped { size: ThreadSize } }
pub enum DrillPoint { Flat, Angle(Expr /* default 118° */) }
pub struct Hole { pub placement: HolePlacement, pub hole: HoleType, pub tap: TapType, pub drill_point: DrillPoint,
                  pub clearance: Expr /* radial mm added to the hole radius, default 0 (QUESTIONS #53) */,
                  pub extent: Extent /* Distance | ToObject | All */, pub flip: bool, pub participants: Vec<BodyId> }
/// solid.thread (SOL-25) on cylindrical faces; Tapped holes reuse its geometry code.
pub struct Thread { pub faces: Vec<TopoRef>, pub size: Option<ThreadSize> /* None = from the face diameter */,
                    pub standard: Option<ThreadStandard> /* SOL-25: table to infer from; None = all */,
                    pub modeled: bool, pub full_length: bool, pub length: Expr, pub offset: Expr, pub right_handed: bool,
                    pub clearance: Expr /* radial mm, default 0 (QUESTIONS #53) */,
                    pub flip: bool /* SOL-25: start at the face's other end */ }
impl Thread { pub fn new(faces: Vec<TopoRef>) -> Thread /* cosmetic, full, right, inferred */; pub fn modeled(self) -> Thread; }
// thread::{FaceAxis, face_axis}: a cylindrical face's axis, radius, axial extent and side (hole or rod).

/// solid.rib / solid.web (SOL-13).
pub enum RibDepth { ToNext, Distance(Expr) }
pub enum RibMode { NormalToSketch, ParallelToSketch }
pub struct Rib { pub curves: Vec<EntityRef>, pub thickness: Expr, pub side: ThinSide, pub depth: RibDepth,
                 pub mode: RibMode, pub flip: bool, pub participants: Vec<BodyId> }
pub struct Web { pub curves: Vec<EntityRef>, pub thickness: Expr, pub side: ThinSide, pub depth: RibDepth,
                 pub flip: bool, pub participants: Vec<BodyId> }
/// solid.emboss (SOL-26).
pub enum EmbossKind { #[default] Emboss /* join */, Deboss /* cut */ }
pub enum EmbossPlacement { Project /* along the sketch normal */, #[default] Wrap /* unrolled */ }
pub struct Emboss { pub profiles: Vec<EntityRef>, pub face: Option<TopoRef> /* None until picked */, pub depth: Expr, pub kind: EmbossKind,
                    pub placement: EmbossPlacement, pub angle: Expr, pub offset: [Expr; 2] /* horizontal, vertical */ }
impl Emboss { pub fn new(profiles: Vec<EntityRef>, face: TopoRef, depth: &str, kind: EmbossKind) -> Emboss; }

/// Surface tools (SOL-14 boundary fill, SOL-27 patch/stitch/unstitch/reverse normal).
pub struct BoundaryFill { pub tools: Vec<RefInput>, pub cells: Vec<CellRef>, pub target: OpTarget, pub remove_tools: bool }
pub struct CellRef { pub fingerprint: amg_doc::GeomFingerprint /* volume, centroid, bbox of the cell */,
                     pub tools: Vec<u32> /* SOL-14: indices of the bounding tools; serde default */ }
impl BoundaryFill { pub fn new(tools: Vec<RefInput>, cells: Vec<CellRef>, target: OpTarget) -> BoundaryFill;
                    pub fn cells(&self, ctx: &RecomputeCtx<'_>) -> Result<Vec<boundary_fill::Cell>, FeatureError>; }
// boundary_fill::cells: enumerate, match_cell, match_cells, cell_distance, solid_fingerprint, outline;
// Cell { shape, naming, fingerprint, tools }, CellMatch { cell, distance, ratio }, CellMiss.
pub enum PatchContinuity { Connected, Tangent, Curvature }
pub struct Patch { pub boundary: Vec<EntityRef> /* edges or sketch curves */, pub continuity: PatchContinuity, pub merge: bool }
pub struct Stitch { pub bodies: Vec<BodyId>, pub tolerance: Expr, pub keep_tools: bool }
pub struct Unstitch { pub faces: Vec<TopoRef> }
pub struct ReverseNormal { pub faces: Vec<TopoRef> }

// ---- standards (SOL-12, SOL-25) ----
pub mod standards {
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
    pub enum ThreadStandard { IsoMetricCoarse, IsoMetricFine, Unc, Unf }
    #[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
    pub struct ThreadSize { pub standard: ThreadStandard, pub designation: String /* "M6x1" */, pub class: String /* "6H" | "6g" */ }
    #[derive(Clone, Debug, PartialEq)]
    pub struct ThreadRow {
        pub designation: &'static str, pub nominal: f64, pub pitch: f64,
        pub minor_internal: f64 /* D1 */, pub pitch_diameter: f64 /* D2 */, pub minor_external: f64 /* d3 */,
        pub tap_drill: f64, pub clearance: [f64; 3] /* ISO 273 fine, medium, coarse */,
        pub counterbore: Option<(f64, f64)>, pub countersink: Option<(f64, f64)>, // (diameter, depth | angle) defaults
    }
    pub fn rows(std: ThreadStandard) -> &'static [ThreadRow];
    pub fn lookup(size: &ThreadSize) -> Option<&'static ThreadRow>;
    /// SOL-25: the size that fits a cylinder (rod: by d; hole: D1..D2, else nearest D1 / tap drill).
    pub fn infer(diameter: f64, internal: bool, standard: Option<ThreadStandard>) -> Option<ThreadSize>;
    pub fn unr_minor(nominal: f64, pitch: f64) -> f64;                      // UNR d3 = d − 11/8 H
    impl ThreadStandard { pub const ALL: [ThreadStandard; 4]; pub fn is_unified(self) -> bool;
                          pub fn classes(self, internal: bool) -> &'static [&'static str]; pub fn default_class(self, internal: bool) -> &'static str; }
    impl ThreadSize { pub fn find(designation: &str, internal: bool) -> Option<ThreadSize>; }
    /// ISO 68-1 basic-profile check used by the table test.
    pub fn iso68_derived(nominal: f64, pitch: f64) -> (f64 /* D1 */, f64 /* D2 */, f64 /* d3 */);
}
pub use standards::ThreadSize;
/// Cosmetic threads of the evaluated design, for display (S10/S11) and export (S12).
pub fn cosmetic_threads(design: &amg_doc::Design, eval: &amg_doc::Evaluated) -> Vec<CosmeticThread>;
pub struct CosmeticThread { pub body: BodyId, pub face: FaceId, pub size: ThreadSize, pub length: f64 }

/// Solid → mesh conversion used by the Mesh workspace and AM (S02 §8; ~10 lines).
pub fn solid_to_mesh(k: &dyn BrepKernel, s: &Shape, naming: &BodyNaming, q: &amg_brep::TessQuality,
                     ctx: &amg_jobs::JobCtx) -> amg_brep::KResult<(amg_mesh::IndexedMesh, BodyNaming)>;
```

**`Feature` impls.** Every struct above implements `amg_doc::Feature`:
- `inputs()`: §2 rules (participants, refs, sketches, constructions, seeds).
- `exprs()`/`exprs_mut()`: every `Expr` field, with `Dim::LENGTH`, `Dim::ANGLE` or
  `Dim::NONE` (counts, fractions, scale factors, weights).
- `validate()`: finiteness and ranges (counts ≥ 1 and integral after evaluation are checked
  in `compute`; static checks here: non-empty selections, `side2` present iff `TwoSides`,
  `Extent::Full` only on revolve, a hole's `extent` is not `Full`).
- `compute()`: tool (`SolidTool::tool` where implemented) → `apply_body_op`, or the local op →
  naming (`ctx.naming_builder()`, `from_history`, `selection`, `tag`, roles per the naming
  note §5.2) → `BodyChange`s. Errors through `kernel_failure`.

Example (the pattern every feature follows):
```rust
impl Feature for Extrude {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = self.profiles.iter().cloned().map(Dependency::Entity).collect();
        d.extend(extent_refs(&self.start, &self.side1, self.side2.as_ref()).map(Dependency::Entity));
        d.extend(self.target.inputs());
        d
    }
    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> { /* start offset, distances, offsets: LENGTH; tapers: ANGLE; thin: LENGTH */ }
    fn validate(&self) -> Result<(), FeatureError> { /* non-empty profiles; side2 iff TwoSides; no Full */ }
    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tool = self.tool(ctx)?;
        let mut out = FeatureOutput::default();
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}
impl SolidTool for Extrude { fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> { /* note §3 */ } }
amg_doc::register_feature!(Extrude, "solid.extrude", version = 1);
register_tool!(Extrude, "solid.extrude");
```

**Kernel calls.** S04 uses the S02 trait as specified. The table lists what each WP calls;
**R-S04-n** are additive requests recorded in S02's Interface changes (2026-11-08). The WP
that needs a request adds it to `amg-brep` itself if the S02 WP it belongs to is already Done
(both are lane A), with its `KernelOp` variant (S20 rule).

| WP | S02 calls |
|---|---|
| SOL-01 | `make_planar_faces`, `prism` (vector), `boolean`, `unify_same_domain`, `sub_geom_all`, `OpResult::per_solid` (R-S04-2) |
| SOL-02 | + `prism` (taper), `split`, `make_face` (extend), `classify`, `transformed`, `Shape::bbox` |
| SOL-03 | `revol`, `split` |
| SOL-04 | `make_box`/`make_cylinder`/`make_sphere`/`make_torus` |
| SOL-05 | `fillet`, `chamfer`, `edge_ends` (R-S04-1) |
| SOL-06 | `shell` (incl. no removed faces, R-S04-8), `offset`, `thicken`, `draft`, `split_faces`, `gtransformed` |
| SOL-07 | `boolean`, `split`, `split_faces`, `prism` (sheet from a wire) |
| SOL-08 | `transformed`, `mirrored` (R-S04-6), N-ary `boolean` |
| SOL-09 | `transformed`, `offset_faces` (R-S04-5), `replace_face`, `defeature`, `heal` |
| SOL-10 | `make_wire`, `pipe` (+ `PipeMode::Support`, R-S04-7) |
| SOL-11 | S20 `robust::loft::{prepare, build}` |
| SOL-12 | `revol` (hole tools), BREP-11 thread helper, `boolean` |
| SOL-18 | `make_thin_face` (R-S04-3) |
| SOL-20 | S20 `robust::fillet::{fillet, max_radius}` |
| SOL-22 | `silhouette_split`, `silhouette_curves` (R-S04-4), `split` (body split) |
| SOL-27 | `fill_patch`, `reverse_faces` (R-S04-9), `sew`, `sub_shape` |

```rust
// ===== requests to amg_brep (additive; S02 Interface changes 2026-11-08) ====================
/// R-S04-1 (BREP-09): end points and unit tangents of an edge, in edge orientation.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeEnds { pub p0: Point3, pub t0: Dir3, pub p1: Point3, pub t1: Dir3 }
fn edge_ends(&self, s: &Shape, e: EdgeId) -> KResult<EdgeEnds>;
/// R-S04-2 (BREP-05): = naming note §12 Q3. Splits a compound result into per-solid results
/// with restricted, reindexed histories, in S02 split order.
impl OpResult { pub fn per_solid(&self) -> KResult<Vec<OpResult>>; }
/// R-S04-3 (BREP-03, added by SOL-18): thin region of an open or closed planar chain
/// (BRepOffsetAPI_MakeOffset, open-result mode, sharp corners). Offset edges keep the source
/// tags; end-cap edges get `end_tags`; `ThinFace::left` tells the two boundaries apart.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThinProfile { pub plane: Plane, pub chain: Vec<geom::ProfileEdge2>, pub closed: bool,
                         pub left: f64, pub right: f64 /* mm each side, ≥ 0, sum > 0 */, pub end_tags: [geom::Tag; 2] }
pub struct ThinFace { pub build: FaceBuild, pub left: Vec<EdgeId> }
fn make_thin_face(&self, p: &ThinProfile, tol: &Tolerance) -> KResult<ThinFace>;
/// R-S04-4 (BREP-17, landed with SOL-22): silhouette curves (n·dir = 0) of faces seen along
/// `dir`, trimmed to the faces, recognised as lines/circles where exact, else B-splines.
fn silhouette_curves(&self, s: &Shape, faces: &[FaceId], dir: Dir3) -> KResult<Vec<geom::CurveSeg>>;
/// R-S04-4 (SOL-22): `faces` split along their silhouette for `dir`, pieces of a closed face
/// merged again across its old seam; history Modified/Generated as `split_faces`. Faces without
/// a silhouette: `InvalidInput { what: "faces" }`.
fn silhouette_split(&self, s: &Shape, faces: &[FaceId], dir: Dir3, ctx: &JobCtx) -> KResult<OpResult>;
/// R-S04-5 (BREP-16): move faces along their normals by per-face distances; neighbours
/// re-intersected; history Modified 1:1 for moved faces.
fn offset_faces(&self, s: &Shape, faces: &[(FaceId, f64)], ctx: &JobCtx) -> KResult<OpResult>;
/// R-S04-6 (BREP-14): reflection about a plane (BRepBuilderAPI_Transform with copy), face
/// orientations fixed, history Modified 1:1. `Shape::transformed` keeps rejecting improper
/// transforms with `NonRigid`.
fn mirrored(&self, s: &Shape, plane: &Plane) -> KResult<OpResult>;
/// R-S04-7 (BREP-15): sweep binormal from a support shell (MakePipeShell::SetMode(SpineSupport)).
// PipeMode gains: Support { shell: usize /* operand */ }
/// R-S04-8 (BREP-07, contract): `shell` with an empty `remove` returns a hollow solid (outer
/// shell + reversed inner shell) instead of an error; history roles as for removed faces.
/// R-S04-9 (BREP-10, used by SOL-27): N-sided patch on boundary edges (BRepOffsetAPI_MakeFilling)
/// and face orientation reversal.
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Continuity { C0, G1, G2 }
fn fill_patch(&self, boundary: &[Shape], support: &[(Shape, FaceId)], cont: Continuity, ctx: &JobCtx) -> KResult<OpResult>;
fn reverse_faces(&self, s: &Shape, faces: &[FaceId]) -> KResult<OpResult>;
```

**Used from other specs (no change requested):**
- S01 (DOC-06, naming note §10): `RecomputeCtx::{kernel, naming_builder, resolve, resolve_all,
  resolve_profile, region_source, mode, eval_length, eval_angle}`, `NamingBuilder::{tag, role,
  from_history, selection, split_order, generated, finish}`, `BodyNaming::instanced`,
  `BodyChangeKind::{Consumed, Created { derived_from }}`, `Evaluated::successors`,
  `topo_ref_at`, `SetPolicy`.
- S03: `SketchGeom::profiles`, `Profile`, `Loop`, `ProfileEdge { source, curve }`, `Curve2`,
  `TextBlock::regions` (SK-10).
- S05: `construct::{RefInput, resolve::resolve_input, math}`, `CurveEval` (path patterns).
- S20: `HardenedKernel` behind `ctx.kernel()`, `robust::fillet`, `robust::loft`,
  `RetryPolicy::interactive()`.

**For other specs:**
- **S11 (UI-05)**: `amg_features::dialog` as above. Every S04 kind registers a
  `DialogRegistration`; press-pull registers a `DispatchRegistration`.
- **S18 (SCR-02)**: the same registrations drive the Python bindings.
- **S01 (DOC-13)**: SOL-02/03/05/07/08 are the real features the TNP corpus runs on.
- **S07, S16**: `solid_to_mesh` (with face names → mesh group names, naming note §5.3).
- **S12**: `cosmetic_threads` for export; bodies as `BodyGeom::Solid`.

## Work packages
All lane A, gated by ADR-002 (cleared 2026-10-20). Every WP's Done-when also includes:
golden cases in `tests/golden/solid/<wp>_*.toml` (volume, area, bbox, topology counts;
`Validate::Always` in tests), a `DialogRegistration` for each new kind (schema renders in the
UI-05 test harness once UI-05 exists, else a schema unit test), and naming per the naming
note §5.2 checked by at least one edit-and-resolve test per feature.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| SOL-01 | Feature framework: `amg_features::dialog` (S11 §B + `new_component`, `DispatchRegistration`), `BodyOp`/`OpTarget`/`apply_body_op` (§3 incl. unify + compose, per-solid split, `Consumed`), `SolidTool` + `ToolRegistration`, `profile_faces`/`to_curve2d`, `SolidError` + `kernel_failure` highlight, preview behaviour; `solid.extrude` minimal (one side, distance, start at profile) end-to-end | DOC-06, BREP-03, BREP-04, BREP-05, BREP-10, SK-19 | P0 | Done | 1. `solid.extrude` (one side, distance) on a sketch rectangle 10×20, h 30: NewBody volume 6000 within 1e-9 relative; Join onto a box, Cut through a box, Intersect with a box each give the analytic volume and the face count expected after unify (golden `sol01_*`). 2. BodyOp rules, one test each: join touching 2 participants keeps the first `BodyId` and marks the second `Consumed`; a cut that splits a bar keeps piece 0's id and creates `BodyId{self,1}` with `derived_from`; a cut touching nothing fails `NothingToCut`; a mesh participant fails `WrongBodyKind`; join touching nothing creates a body and warns. 3. Two adjacent regions of one sketch (a rectangle split by a line) extrude to one body with 6 faces. 4. DOC-11 corpus cases TNP-01, TNP-02 and TNP-03 run on `solid.extrude` (instead of `test.brep_prism`) and meet their `expect`. 5. A kernel failure with `offending` edges (injected failing kernel) gives `Diagnostic::entities` resolving to those edges. 6. Preview: an extrude-cut of a 20-edge profile into a 200-face body, `ComputeMode::Preview`, median < 100 ms (criterion `budget/sol-extrude-preview`); full mode recorded. 7. `dialog::registration("solid.extrude")` exists and its `build(defaults)` round-trips through `read`. |
| SOL-02 | Extrude: all starts, directions and extents (§4; note §3): offset start, start from a plane, two sides, symmetric (half/whole), taper per side, to object (plane, face, body, vertex; offset; extend faces), all; planar-face profiles; text profiles | SOL-01, CON-03, BREP-14, SK-06 | P0 | Done | 1. ≥ 20 golden cases cover every start × direction × extent combination the dialog allows, incl. to-object on an inclined plane, a cylinder face, a body and a vertex, with and without offset and extend; analytic volumes within 1e-9 relative, curved targets within 1e-6. 2. A face that doesn't cover the profile fails `TargetMissed` with the "Extend faces" hint; extend on fixes it; a B-spline target with extend fails `ExtendUnsupported`. 3. "All" cuts through 3 stacked bodies in one direction and through both sides in two-sided mode. 4. Text "AgB" (SK-10 `regions().solid`) extrudes to 3 solids with 4 holes in total (closes SK-10 Done-when 2). 5. Editing distance, taper or extent type keeps the lateral and cap names (`Exact` resolution of a downstream fillet ref). 6. Full-mode extrude-cut of a 100-edge profile into a 200-face body, median < 80 ms (`budget/sol-extrude-cut`). |
| SOL-03 | Revolve: profiles, axis (sketch line, edge, construction or origin axis), angle, full, two sides, symmetric, to object; profile/axis validation | SOL-01, CON-03, BREP-14 | P0 | Done | 1. ≥ 8 golden cases (rectangle 90° and 360°, triangle with an edge on the axis → cone, two sides 30°/60°, symmetric 90°, each axis kind) match Pappus volumes within 1e-9 relative. 2. A profile crossing the axis fails `AxisCrossesProfile` naming the profile. 3. DOC-11 TNP-22 (edit to 360° → cap refs `NotFound`) runs on `solid.revolve` and meets its `expect`. 4. Revolve to a plane through the axis at 75° equals the 75° angle case within 1e-9. |
| SOL-04 | Primitives: box, cylinder, sphere, torus on a `PrimitiveFrame` (origin plane, construction plane, planar face), with `OpTarget` | SOL-01, CON-03, BREP-14 | P0 | Done | 1. Golden volume and area for each primitive (exact within 1e-9) and for a box joined to and cut from a body. 2. A box placed on a planar face follows the face after an upstream height edit (centroid within 1e-9). 3. Editing a box size keeps `XMin#0 … ZMax#0` names (`Exact`). 4. Each kind has a dialog with a distance manipulator anchor per size field. |
| SOL-05 | Fillet (constant, chord, variable; G1 only, G2 is KH-10 per QUESTIONS #55) and chamfer (equal, two distances, distance-angle) on raw BREP-06: edge sets per body, tangent-chain propagation (R-S04-1), failing-edge highlight | SOL-01, BREP-06, BREP-09 | P0 | Done | 1. ≥ 15 golden cases (cube edge, 4-edge tangent loop of a rounded rectangle, 3-edge vertex blend, variable 2→4 mm, chord 3 mm, all chamfer kinds, two bodies in one feature) within 1e-6 relative of reference volumes. 2. Picking one edge of a rounded-rectangle top selects all 8 tangent edges; with `tangent_chain = false` only that edge. 3. A radius larger than the adjacent face fails and `Diagnostic::entities` names exactly the failing edge(s). 4. DOC-11 TNP-11 and TNP-27 run on `solid.fillet` and meet their `expect`. 5. Preview of a 10-edge constant fillet on a 200-face body, median < 100 ms (`budget/sol-fillet-preview`). 6. KH-03 can start: S20's corpus harness drives `solid.fillet` through a public test entry point. |
| SOL-06 | Shell (remove faces, hollow, inside/outside/both, tangent chain), draft (one side, two sides, symmetric; tangent chain), scale (uniform, non-uniform), thicken (`OpTarget`) | SOL-01, BREP-07, BREP-16, BREP-14 | P0 | Done | 1. Shelled box (top removed, 1 mm) inside, outside and both, and a hollow box (no faces removed, R-S04-8) match analytic volumes within 1e-9 relative. 2. Shelling a filleted box with tangent chain removes the top and its fillet ring (face count checked). 3. A thickness above the smallest concave radius fails with the offending faces highlighted. 4. Draft of 4 box sides at 3°: measured angles 3° ± 1e-9 rad, analytic volume; symmetric draft about a mid-plane matches the analytic volume. 5. Uniform scale 2 → volume × 8 within 1e-12 relative; non-uniform (1, 2, 3) of a sphere r 10 → ellipsoid volume within 1e-9. 6. Thicken of a B-spline sheet by 1 mm is valid and within 0.5 % of area × t. 7. TNP-X3 and TNP-X6 meet their `expect`. 8. Shell preview of a 100-face body, median < 100 ms (`budget/sol-shell-preview`). |
| SOL-07 | Combine (join/cut/intersect, keep tools), split body (plane, face, body; extend tool), split face (surface tool; sketch curves along a vector) | SOL-01, BREP-16, CON-03 | P0 | Done | 1. Combine golden cases for each op, with and without keep tools; consumed tools are `Consumed { into }` (TNP-23 meets its `expect`). 2. Splitting a box by a plane gives pieces in the naming-note order (piece 0 keeps the `BodyId`); TNP-21 meets its `expect`. 3. Split face by a sketch line projected along the sketch normal and by a plane: two faces whose areas match within 1e-9. 4. A tool that doesn't cross fails `NoSplit` with the "extend the tool" hint. |
| SOL-08 | Pattern (rectangular, circular; bodies and features; suppressed instances; identical compute) + mirror (bodies new/join, features) on `SolidTool` and `mirrored` (R-S04-6) | SOL-01, SOL-02, CON-03, BREP-14 | P0 | Done | 1. 3×4 rectangular and 6-instance circular body patterns (incl. symmetric and 2 suppressed instances): body count and total volume exact. 2. A 10×10 feature pattern of a Ø3 cut-extrude in a 100×100×5 plate: analytic volume within 1e-9 relative, **one** boolean call (kernel call counter), instances share TShapes (`Shape::transformed` only), full recompute < 300 ms (`budget/sol-pattern-100`). 3. Mirror of a body and of an extrude boss: mirrored volume equal, BRepCheck valid (orientation). 4. TNP-17 and TNP-18 meet their `expect`. |
| SOL-09 | Move/copy (free, translate, rotate, point-to-point), align, offset face (R-S04-5), replace face, delete face (heal / remove), press-pull dispatch | SOL-01, BREP-07, BREP-16, CON-03 | P0 | Done | 1. Move keeps names: a fillet ref on a moved body resolves `Exact`; a copy is a new body named `instanced(self, slot)`. 2. Align face-to-face makes the faces coplanar within 1e-9 mm. 3. Offset of a box top by +2 mm changes the height by 2 within 1e-9; a cylinder face +1 mm changes the radius by 1 within 1e-9. 4. Replace face onto an offset plane matches the analytic volume. 5. Delete of a fillet face with heal gives the pre-fillet volume within 1e-6; without heal gives an open body with the expected free edges. 6. `dispatch` maps a face, an edge and a profile selection to `solid.offset_face`, `solid.fillet` and `solid.extrude`. |
| SOL-10 | Sweep: path (chain), guide rail (none/scale/stretch), guide surface (R-S04-7), distance, taper, twist, orientation | SOL-01, BREP-15, CON-03 | P1 | Done | 1. Circle swept along a line and along an arc within 1e-6 of the analytic volume; along a 3D spline within 0.1 % of the reference. 2. Twist 90° and taper 5° match reference volumes within 1e-4 relative. 3. Guide-rail scale vs stretch give the reference volumes; a guide-surface sweep stays normal to the surface (sampled angle < 0.1°). 4. Distance 0.5 gives half the length (volume within 1e-6). 5. A self-intersecting sweep fails with a clean error. 6. Lateral faces of a multi-edge path have the naming-note names (`Split{self, i, m}` or spine tags). |
| SOL-11 | Loft feature + dialog (profiles, rails, centerline, end conditions, point mapping) on the S20 loft builder (`robust::loft::build`), not raw `ThruSections`; live correspondence lines from `loft::prepare`; `LoftDiagnostics` in the dialog | SOL-01, KH-08, KH-18, SK-06 | P1 | Done | 1. ≥ 98 % success on the loft corpus (KH-05) driven through `solid.loft` (matches KH-18 Done-when 1). 2. Preview uses `RetryPolicy::interactive()`; correspondence lines come from `prepare` in < 20 ms on corpus median. 3. Warnings (`HighTwist`, `CrossingCorrespondence`) appear as feature warnings. 4. TNP-X4 meets its `expect`. |
| SOL-12 | Hole: placements (sketch points, on face with two edge distances, at point), types (simple, counterbore, countersink), tap types (simple, clearance, tapped, taper tapped), drill point, extents; ISO metric coarse + fine table (`standards`); cosmetic threads (`cosmetic_threads`) and modeled tapped threads via the BREP-11 helper | SOL-02, BREP-11 | P1 | Done | 1. Golden cases for every hole type × {simple, clearance, tapped} × {flat, 118°}, on distance, to-object and all extents, within 1e-9 relative (analytic). 2. Holes at 3 sketch points; deleting point 1 keeps the names of the others (TNP-X5 meets its `expect`). 3. The ISO metric table covers ISO 261 M1.6–M64 coarse and fine; the test recomputes D1, D2, d3 from ISO 68-1 within 1e-3 mm and checks tap drills and ISO 273 clearances against the source table. 4. A modeled M6 tapped hole is valid and its minor diameter measures 4.917 ± 1e-3 mm. 5. `cosmetic_threads` lists a tapped hole with its size and length. 6. `clearance` = 0.2 on an M6 clearance hole and a modeled thread enlarges the hole radius / thread diameters by exactly 0.2 mm (measured); a parameter-driven `clearance` recomputes; default 0 reproduces pure ISO values (QUESTIONS #53). |
| SOL-13 | Rib and web: open sketch curves, thickness and side, depth to next or distance, normal-to-sketch and parallel-to-sketch modes (parallel: lines only), curve ends extended to the body | SOL-18, CON-03 | P1 | Done | 1. A straight rib between two walls of a U-channel fills to the floor (to next): analytic volume within 1e-9. 2. A curved rib in normal mode, 2 mm thick, matches the reference within 1e-6. 3. A web of 3 crossing lines gives one fused body with the expected face count. 4. Parallel mode with an arc fails with a clear `Invalid` error. |
| SOL-14 | Boundary fill: tools (bodies, planes, faces), cell enumeration (`split` of all tools), cell selection by fingerprint (`CellRef`), `OpTarget`, remove tools | SOL-07 | P1 | Done | 1. Three intersecting cylinders give the expected cell count; filling the common cell gives the analytic Steinmetz volume within 1e-6. 2. A cell selection survives a 10 % tool dimension edit (fingerprint match, warning only above the naming thresholds). 3. A cell that no longer exists gives a clear error. |
| SOL-15 | Rule fillet (rule-based edge selection: all edges, between faces/features, rules for concave/convex) | SOL-05 | P2 | Todo | Refine before Phase 5: rule set, its naming (edges re-derived per recompute), and Done-when. |
| SOL-16 | Derive / insert design as component | DOC-07, ASM-01, SOL-01 | P2 | Todo | Refine before Phase 5: external design reference, update semantics, naming via `BodyNaming::for_import`. |
| SOL-17 | Sheet metal (flange, bend, unfold, flat pattern) | SOL-01, SOL-06 | P3 | Todo | Placeholder: split into 1–3-day WPs before Phase 6. |
| SOL-18 | Thin extrude and thin revolve: open and closed chains, side 1/2/center (R-S04-3), names `ThinInner`/`ThinOuter`/`ThinEnd` | SOL-02, SOL-03 | P0 | Done | 1. Thin extrude of an open line+arc chain (length L, t 2 mm, h 10 mm) in each side mode: volume L·t·h within 1e-9 relative. 2. A closed rectangle thin extrude gives a ring with the analytic volume. 3. A thin revolve of an open chain matches Pappus within 1e-9. 4. Editing the thickness keeps all names (`Exact`). |
| SOL-19 | Coil (all size modes, sections, positions, taper) and pipe (path chain, sections, hollow, distance) | SOL-04, SOL-10, BREP-11 | P0 | Done | 1. Circular-section coil (d 20, 5 turns, pitch 4, section 2): volume within 0.1 % of section area × helix length. 2. Square and triangle sections and inside/outside positions give valid solids with reference volumes within 0.1 %. 3. Hollow pipe along a 3-segment path: volume within 1e-6 of the analytic value. 4. A coil whose pitch is smaller than its section size fails with a self-intersection error, never an invalid body. |
| SOL-20 | Fillet/chamfer on S20's robust chain: `robust::fillet::fillet` with `FilletDiagnosis` (failing edges highlighted, largest workable radius in the message), `max_radius` as a background job, interactive policy in preview | SOL-05, KH-03 | P0 | Done | 1. On the KH-02 fillet corpus driven through `solid.fillet`, the success rate equals KH-03's recorded rate (no loss in the feature layer). 2. 100 % of failures highlight ≥ 1 edge and show a max radius when `max_radius` returns one. 3. Preview never exceeds the interactive deadline (test with an injected slow strategy). |
| SOL-21 | Setback corners for fillets (S20 KH-19 corner patches): `CornerType::Setback` with setback distances | SOL-20, KH-19 | P1 | Done | 1. The `corner3` subset driven through `solid.fillet` with setback reaches KH-19's success rate (≥ 95 %). 2. TNP-27's scenario with setback on: every corner-patch face resolves Ok/Exact at the moved corner after the height edit; the TNP-27 golden (rolling ball) still passes (amended 2026-12-03, see Refinement log). |
| SOL-22 | Silhouette split (R-S04-4): faces split along the silhouette for a view direction, optional body split | SOL-07 | P1 | Done | 1. A sphere r 10 split for +Z gives two faces of area 2π·100 within 1e-6 relative. 2. A cylinder seen side-on splits into two half-cylinders; with `split_body` the body splits into two solids of equal volume within 1e-9. 3. A B-spline face split matches the sampled silhouette within 1e-4 mm. |
| SOL-23 | Pattern on path (spacing/extent, start, orientation), face pattern (boss/pocket on a planar support), adjust compute type | SOL-08, CON-03 | P0 | Done | 1. 8 instances along a spline path with path-direction orientation: instance frames within 1e-9 of `CurveEval` frames. 2. A face pattern of a boss (6 faces) on a plate gives the analytic volume; a pocket the same. 3. Adjust compute of a to-object extrude seed across a sloped target gives per-instance heights matching the reference within 1e-6. |
| SOL-24 | Component operations: "New component" body op (`new_component`, S11 request), component pattern and mirror (occurrences), cross-component participants | SOL-08, ASM-02 | P0 | Done | 1. Extrude with "New component" creates one component and one body in one undo entry. 2. A circular pattern of an occurrence creates 6 occurrences with the right transforms; mirror creates a mirrored occurrence. 3. A cut whose participant is in a sub-component (assembly context) works and is undone in one step. |
| SOL-25 | Thread feature on cylindrical faces (cosmetic/modeled, full length or length+offset, handedness), shared geometry with tapped holes; ISO metric + UNC/UNF tables (BSP/NPT only on request; QUESTIONS #54); per-feature `clearance` (QUESTIONS #53) | SOL-12 | P1 | Done | 1. ISO M3, M6, M10, M20 external modeled threads on cylinders: crest pitch within 1e-6 mm and diameters within 1e-4 mm of ISO 68-1 (BREP-11 checks reused). 2. A thread size is inferred from the face diameter (Ø6 → M6×1). 3. ¼-20 UNC and ¼-28 UNF pass the same checks. 4. `clearance` on a modeled thread shifts diameters by the given radial amount. |
| SOL-26 | Emboss / deboss of profiles and text on planar faces (project) and on cylindrical and conical faces (wrap by unrolling) | SOL-02, SK-10 | P1 | Done | 1. Text "AgB" embossed 1 mm on a plane: volume = text area × 1 within 1e-6. 2. A 10 mm square wrapped on a cylinder r 20 and debossed 1 mm: volume within 1e-4 relative of the analytic value. 3. Editing the depth keeps glyph lateral names. 4. A freeform target face fails with `NotYet { what: "emboss on freeform faces" }`. |
| SOL-27 | Surface repair tools (QUESTIONS #1, P1): patch (planar and N-sided, R-S04-9), stitch (sew to a solid when closed), unstitch, reverse normal | SOL-01, BREP-10 | P1 | Done | 1. Stitching the 6 faces of an imported cube with 1e-4 mm gaps gives a valid solid with volume within 1e-6. 2. A planar patch closes a hole in a sheet; an N-sided G1 patch on a 4-sided curved gap is valid with boundary G1 deviation ≤ 0.5°. 3. Unstitch then stitch round-trips volume and face count. 4. Reverse normal flips the chosen faces (face orientation test). |
| SOL-28 | Ruled, extend, trim, untrim surfaces | SOL-27 | P2 | Todo | Refine before Phase 5 (needs S02 requests for `BRepLib::ExtendFace` and ruled surfaces between edges). |
| SOL-29 | Fusion-parity harness and recompute budget: owner Fusion designs (`$AMG_TESTDATA_DIR/fusion/`) rebuilt by Rust test scripts and compared by volume/area/bbox with the STEP exports; scripted 50-feature part bench | SOL-02, SOL-03, SOL-04, SOL-05, SOL-06, SOL-07, SOL-08, SOL-09 | P0 | Done | 1. Every supplied owner design whose features exist is rebuilt; volume and area match the Fusion STEP within 1e-4 relative and bbox within 1e-3 mm, or the difference is explained in the log. Skipped cleanly if the folder is missing. 2. `budget/sol-recompute-50`: a 50-feature part (sketches, extrudes, cuts, fillets, a shell, a pattern, holes) recomputes after an edit to the first sketch in < 500 ms on the reference machine (vision budget); the bench prints the 5 slowest features. |
| SOL-30 | Recompute budget follow-up (to SOL-29, owner 2026-11-28): re-measure `budget/sol-recompute-50` on an idle machine and speed up the booleans after blends that dominate it (pin pattern, pin, rim notch), e.g. by reusing KH-21's faster boolean or reordering independent features | SOL-29, KH-21 | P2 | Todo | 1. `budget/sol-recompute-50` median < 500 ms on the idle reference machine after an edit to the first sketch. 2. The bench's 5 slowest features are listed in the log before and after. 3. No golden changes. |
| SOL-31 | Sweep taper parity with Fusion (owner 2026-11-29: "whatever Fusion has"): compare SOL-10's taper (linear scale of each loop about the path, holes shrink) with Fusion's on reference sweeps the owner exports from Fusion (circle, square, square with a hole, L-profile; taper ±5° on a line and an arc), and change the taper law if they differ | SOL-10 | P2 | Todo | 1. Fusion reference files (STEP + volumes) for the 4 profiles are in `$AMG_TESTDATA_DIR/solid/sweep-taper/`. 2. Amalgam's tapered sweeps match their volumes within 1e-4 relative and their end-section shapes (hole sizes, wall positions) within 1e-3 mm. 3. The S04 log records which law Fusion uses. |
| SOL-32 | Revolve dialog keeps a parameter-bound taper (bug found by SCR-02, 2026-12-05): `solid.revolve`'s `build(values, Some(old))` writes `taper: 0 deg` for each side (`build_side` / `zero_deg` in `solid/revolve/dialog.rs`; the dialog has no taper field), so editing any revolve field from the dialog or a script replaces a taper bound to a model parameter (`Expr::Param`) or a non-zero inline taper with `{"Inline": "0 deg"}`. Take each side's taper from `old` when editing (zero only for a new feature) | SOL-03, SOL-01 | P1 | Done | 1. A regression test in amg-features: a revolve whose side-1 (and side-2) taper is `Expr::Param(p)` keeps `Expr::Param(p)` after `build(read(f), Some(f))` and after `build` with one other field changed (angle); `build(read(f), Some(f))` is byte-identical to `f` (FeatureBox JSON). 2. A new revolve (`old = None`) still gets a `0 deg` taper. 3. `solid.revolve` is removed from `KNOWN_ASYMMETRIC` in `crates/amg-script/tests/features.rs` and SCR-02's `dw2` test passes. |
| SOL-33 | Other dialogs that overwrite a feature field they don't show on edit (found by SOL-32's survey, 2026-12-05): (a) `solid.hole`'s `build` ignores `old` and writes `Extent::ToObject { extend: false }` (the hole dialog has no extend field, `solid/hole/dialog.rs` `build`), so an edit resets a scripted `extend: true`; (b) `solid.fillet` with a variable radius shows only the first and last point's radius, and `build` rewrites the list as two points at `at = 0` and `at = 1` (`solid/fillet/dialog.rs`), so an edit drops middle points and replaces non-0/1 (or parameter-bound) `at` values; (c) `solid.pattern` / `solid.mirror` show `PatternObjects::Occurrences` as an empty body selection (`object_values` in `solid/pattern/dialog.rs`, "no dialog fields yet"), so an edit of an occurrence pattern or mirror replaces its objects with `Bodies([])`; (d) `solid.align`'s `from` and `solid.move`'s point-to-point `from` / `to` are read through `RefInput::entity()`, so an origin reference (`RefInput::Origin`, e.g. from a script or `Align::new`) reads as an empty selection and an edit drops it (align: `from = None`) or refuses (move: "select a point") (`solid/moves/dialog.rs`). Keep each such value from `old` when editing (or add the dialog field) | SOL-32, SOL-12, SOL-05, SOL-08, SOL-24 | P2 | Done | 1. For each of (a)–(c), a test in amg-features: `build(read(f), Some(f))` is byte-identical to `f` (FeatureBox JSON) for a hole with `extend: true`, a variable fillet with three points and an `Expr::Param` `at`, a pattern and a mirror of occurrences, and an align / point-to-point move from an origin point; editing one shown field (depth / start radius / count or plane / angle) keeps the hidden value. 2. A new feature (`old = None`) still gets today's defaults. 3. Existing tests, goldens and SCR-02's `dw2` pass. |
| SOL-34 | Fillet tangent chain runs past the end of a crease (FRM-11 finding, 2026-12-07): on S09's reference form C1 converted to a B-rep, a pick on the crease grows past the crease's end onto a smooth (G1) edge between two patches, which has nothing to round, so the whole fillet fails. The chain should only take edges that can be filleted (faces not tangent across the edge) and stop at the others | SOL-20, FRM-11 | P1 | Todo | 1. A chain test on C1 (packed and unpacked): the pick takes every crease edge and no smooth edge. 2. Chains on the SOL-20 and KH-02 corpora are unchanged (same edge sets). 3. The preview and the dialog's edge count show the chain actually used. 4. Filleting the C1 crease with the chain on gives the same result or error as with the crease edges picked one by one. |

**Dependency and scope changes in this refinement** (2026-11-08):
- SOL-01: DOC-02, BREP-04 → DOC-06, BREP-03, BREP-04, BREP-05, BREP-10, SK-19 (naming,
  planar faces, history, unify, sketch profiles). Done-when made measurable: "extrude end to
  end" is the minimal one-side distance extrude.
- SOL-02: + CON-03, BREP-14; thin moved to SOL-18.
- SOL-03: + CON-03, BREP-14. SOL-04: + CON-03, BREP-14; coil and pipe moved to SOL-19
  (they need BREP-11 and SOL-10; S04 Open question 2).
- SOL-05: + BREP-09 (R-S04-1); setback moved to SOL-21; the S20 chain and diagnosis moved to
  SOL-20 (S04 Open question 4).
- SOL-06: + BREP-16, BREP-14. SOL-07: BREP-04 → BREP-16, CON-03; silhouette split moved to
  SOL-22. SOL-08: + SOL-02, CON-03, BREP-14; path patterns, face patterns and adjust compute
  moved to SOL-23; components moved to SOL-24. SOL-09: + BREP-16, CON-03.
- SOL-10: BREP-03 → BREP-15, CON-03. SOL-11: KH-08 → KH-08, KH-18, SK-06 (S04 Open
  question 4).
- SOL-12: SOL-02, BREP-11 kept; the standalone thread feature and UNC/UNF moved to SOL-25.
  Tapped holes keep their modeled/cosmetic threads in SOL-12, so S02 BREP-11's "helper used
  by SOL-12" still holds.
- SOL-13: SOL-02, SK-10 → SOL-18, CON-03; emboss moved to SOL-26. The naming note's
  "Emboss (SOL-13)" and "Thread, modeled (SOL-12)" rows now apply to SOL-26 and
  SOL-12/SOL-25; the rules are unchanged.
- SOL-14: P2 → P1 and narrowed to boundary fill (parity matrix lists boundary fill at P1);
  patch/stitch/unstitch/reverse normal → SOL-27 (P1, QUESTIONS #1); ruled/extend/trim/untrim
  → SOL-28 (P2).
- SOL-16: + ASM-01, SOL-01. SOL-17: + SOL-06.
- New: SOL-18 … SOL-29.

## Testing
- **Golden geometry**: `tests/golden/solid/` with one TOML per case (`amg_testkit::assert_golden!`
  on the tessellated soup, plus exact `mass_props` compared at 1e-9 relative where analytic).
  Case names start with the WP id (`sol02_to_object_cylinder.toml`).
- **Validity**: every result passes BRepCheck (`Validate::Always` in the test kernel config).
- **Naming**: the DOC-11 corpus cases named in each WP's Done-when run on the real feature;
  DOC-13 runs the full corpus once SOL-02/03/05/07/08 are Done.
- **Proptests**: random extrude distances/tapers on random profiles (SOL-02), random fillet
  radii (SOL-05) and random pattern counts (SOL-08) give `Ok(valid)` or a clean error, never a
  panic.
- **Dialogs**: every registration's `build(defaults(..))` gives a valid feature and
  `read(build(v)) == v` (round-trip test over all registrations).
- **Fusion parity**: SOL-29 rebuilds the owner's Fusion designs (Open question 1) by Rust test
  scripts. Once S18's Python API exists (SCR-02), the same scripts are also run from Python.
- **Benchmarks** (criterion, reference machine): `budget/sol-extrude-preview`,
  `budget/sol-extrude-cut`, `budget/sol-fillet-preview`, `budget/sol-shell-preview`,
  `budget/sol-pattern-100`, `budget/sol-recompute-50`.

## Performance targets
| Target | Budget | WP |
|---|---|---|
| Preview: extrude-cut, 20-edge profile into a 200-face body | < 100 ms median | SOL-01 |
| Full extrude-cut, 100-edge profile into a 200-face body | < 80 ms median | SOL-02 |
| Preview: 10-edge constant fillet, 200-face body | < 100 ms median | SOL-05 |
| Preview: shell of a 100-face body | < 100 ms median | SOL-06 |
| Feature pattern, 100 holes in a plate (full recompute) | < 300 ms | SOL-08 |
| 50-feature part, recompute after an early sketch edit | < 500 ms (vision) | SOL-29 |

All of these run on `amg-jobs` through the recompute engine; nothing runs on the UI thread
(vision: UI never blocks > 16 ms).

## Open questions
1. Owner to supply 5–10 representative Fusion designs (STEP + screenshots of timeline) as parity references.
   **Answered 2026-10-20:** yes, private, supplied later (before Phase 2 S04 implementation). They go
   under `$AMG_TESTDATA_DIR/fusion/` (S00 Open question 2) with a short note per design (purpose,
   features used); not committed.
   **2026-11-08:** SOL-29 consumes them; the harness skips cleanly while they are missing.
2. (from S02, 2026-10-20) WP dependency repoints for the S02 WP split: SOL-01 also on BREP-05 (history) and BREP-03 (planar faces); SOL-02/03 → BREP-14; SOL-04 → BREP-14, and coil uses `helix` (BREP-11), so SOL-04 needs BREP-11 or coil moves to a later WP; SOL-06 → BREP-07 + BREP-16; SOL-07 → BREP-16 (split); SOL-09 → BREP-07 + BREP-16; SOL-10 → BREP-15 (was BREP-03); SOL-12 → BREP-11 (unchanged). SOL-02/03 pass profiles through `make_planar_faces` with a `geom::Tag` per edge (the sketch entity key).
   **Resolved 2026-11-08:** all applied; coil and pipe moved to SOL-19 (deps BREP-11, SOL-10).
3. (from S11, 2026-10-20) Adopt `amg_features::dialog` for SOL-01 (S11 Interfaces §B): `EntityFilter`, `DialogSchema`, `FieldSpec`/`FieldKind`/`Condition`/`FieldValue(s)`, `ManipAnchor`, `CommandMeta`, `DialogRegistration` via `inventory`, extendable additively. Expression fields carry `param: Option<ParamId>` in edit mode. Features registered this way get command, toolbar and timeline entries automatically, so lane A needs no `amg-ui::solid`.
   **Resolved 2026-11-08:** adopted as is, plus two additive pieces: `DialogRegistration::new_component` (SOL-24) and `DispatchRegistration` (press-pull, SOL-09). Recorded in S11's Interface changes.
4. (from S20, 2026-10-20) SOL-05 uses `robust::fillet::fillet` and `FilletDiagnosis` (failing-edge highlight, max radius) once KH-03 lands, raw BREP-06 before. SOL-11 deps should become KH-08 + KH-18 (rails/centerline) + SK-06; it renders `LoftDiagnostics`, uses `loft::prepare` for live correspondence lines and `RetryPolicy::interactive()` for preview. Its Done-when (≥ 98 % on the loft corpus) matches KH-18 Done-when 1.
   **Resolved 2026-11-08:** SOL-05 stays on raw BREP-06 (KH-03 depends on SOL-05); the switch is the new SOL-20 (deps SOL-05, KH-03). SOL-11 deps and Done-when applied.
5. (integration, 2026-10-20) Agreed earlier-wave repoint applied: SOL-02 now also depends on SK-19 (`amg-features::sketch` profiles).
   **2026-11-08:** SK-19 now enters through SOL-01 (SOL-02 depends on SOL-01).
6. (2026-11-08, owner, QUESTIONS #53) Print allowances for holes and modeled threads on FFF/resin parts.
   **Resolved 2026-11-09 (owner):** per-feature `clearance` field on Hole and Thread, default 0; per-design technology defaults only once S16 printer profiles exist.
7. (2026-11-08, owner, QUESTIONS #54) UNC/UNF tables: needed, or ISO metric only?
   **Resolved 2026-11-09 (owner):** ISO metric + UNC/UNF (SOL-25); pipe threads only on request.
8. (2026-11-08, owner, QUESTIONS #55) G2 (curvature-continuous) fillets: needed at all, and if so only with the Phase 7 Rust fillet engine?
   **Resolved 2026-11-09 (owner):** needed; planned with the Phase 7 Rust fillet engine (S20 KH-10). SOL-05 ships G1.

## Refinement log

### 2026-11-08 - S04-refine (lane A refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs, roadmap, QUESTIONS, the parity matrix; S01
  (DOC-06/11/12/13 and the accepted naming note, especially §5 and §10), S02 (Refined;
  Interfaces, WPs, Interface changes), S03 (profiles, SK-10/15/19 status and code), S05
  (construct API, CON-03), S07 (MESH-14 extrude stand-in), S11 (§B dialog request, UI-05),
  S18 (SCR-02), S20 (robust fillet/loft API, KH-03/08/18); the code of `amg-doc`
  (`Feature`, `RecomputeCtx`, `FeatureOutput`, `naming.rs`), `amg-features::{mesh, sketch}`
  (registration pattern), `amg-sketch::profile` and `offset`, and `amg-brep` (still empty:
  S02's Interfaces are the contract).
- **Researched:** Autodesk Fusion help (Extrude reference, Extrude a solid body, Hole
  reference, Holes and threads) and the Fusion API (`ExtrudeFeatureInput.setTwoSidesExtent`);
  OCCT 8.0.0 reference manual for `BRepPrimAPI_MakePrism`/`MakeRevol`,
  `BRepOffsetAPI_MakeThickSolid` (simple mode can't remove faces; join modes arc/intersection),
  `BRepOffsetAPI_MakeOffset` (open-wire offsets), `MakePipeShell` (`SetMode` with a spine
  support), `DraftAngle`, `MakeFillet`/`MakeChamfer`, `BRepAlgoAPI_Splitter`,
  `BRepOffsetAPI_MakeFilling`, `Contap_Contour`; OCCT tracker #25916 (disconnected shell after
  face removal) and forum threads on thick solids; Onshape FeatureScript (`opExtrude`,
  `opPattern`), FreeCAD PartDesign, build123d `extrude(until=…)`; ISO 68-1, ISO 261, ISO 273
  and published tap-drill charts (M3 2.5, M4 3.3, M5 4.2, M6 5.0; clearance coarse column
  3.6/4.8/5.8/7.0). Details and the failure-mode table: the new note.
- **Decided:**
  - Tool-then-boolean structure with `SolidTool`, so feature patterns reuse each feature's own
    tool and run one N-ary boolean (note §4).
  - Participants stored explicitly (Fusion "Objects to cut"); join-with-nothing makes a new
    body with a warning, cut-with-nothing fails (to be confirmed against the owner's Fusion
    designs, Open question 1).
  - "New component" is a dialog-level transaction, not stored feature data (components are
    authored state).
  - "To object" and "All" never pass infinite solids to booleans (finite prism + split).
  - Preview still builds names; preview budget measured on three named typical cases.
  - Press-pull is a dispatch command, not a feature.
  - Standards data in embedded TOML checked against ISO 68-1 formulas.
  - Mesh participants are rejected (no implicit mesh fallback in solid features).
- **Changed:** status Draft → Refined; Summary, Scope, Design, Interfaces, WPs, Testing,
  Performance targets rewritten; Open questions 2–5 resolved; 3 owner questions added
  (QUESTIONS #53–#55). WPs re-split as listed under the WP table; new SOL-18 … SOL-29.
  Roadmap phase lists updated for the new and moved WPs. Additive requests recorded in S02
  (R-S04-1 … R-S04-9) and S11 (dialog extensions).
- **Design note:** [docs/notes/solid-features.md](../notes/solid-features.md) (new).
- **Leftovers:** full-round fillet is not planned; G2 fillets wait for S20 KH-10 (QUESTIONS #55, 2026-11-09); emboss on
  freeform faces, cross-component BodyOps beyond SOL-24, and SOL-15/16/17/28 are refined before
  their phase.

### 2026-11-09 - owner answers moved in
- QUESTIONS #53 (`clearance` field on Hole/Thread, default 0; SOL-12 Done-when 6, SOL-25 Done-when 4), #54 (ISO metric + UNC/UNF, pipe threads on request; SOL-25), #55 (G2 fillets needed; SOL-05 ships G1, G2 planned in S20 KH-10). Open questions 6-8 marked resolved.

### 2026-11-25 - SOL-01 implemented (lane A)
- **Landed.** `amg_features::dialog` (S11 §B as specified plus `new_component`,
  `DispatchRegistration`, `registration`/`registrations`/`dispatches`, small value helpers);
  `amg_features::solid::{common, error, extent, profile, extrude}`: `BodyOp`, `OpTarget`,
  `ToolBody`, `SolidTool`, `ToolRegistration` + `register_tool!` + `tool_of`, `apply_body_op`
  (§3), `simplify` (`unify_same_domain` faces + edges, history composed, split order re-applied),
  `input_solid`, `resolve_subs`, `op_kernel`, `profile_faces`, `to_curve2d`, `tag_of`,
  `region_source`, `cap_source`, `SolidError` + `kernel_failure`, the `Extent`/`ExtentSide`/
  `Direction`/`Start`/`ThinSpec` data, and `solid.extrude` (feature, tool, dialog registration).
- **BodyOp rules as implemented.** Participants are followed through `Evaluated::successors`
  (dropped with a warning when gone), deduplicated, and must be B-rep solids of the context
  component. Join: participants the tool touches (box test, then `distance` ≤ linear
  tolerance) are fused with the tool in one N-ary boolean; each result solid keeps the id of its
  first contributing participant (by history), other contributors are `Consumed { into }`,
  tool-only solids become new bodies. Cut / Intersect: one boolean per participant (box-disjoint
  ones skipped / deleted); "untouched" = every face `Kept` and no tool output; piece 0 keeps the
  id, further pieces are `CreatedFrom { BodyId { self, k } }` with `k` counted from 1 across
  participants (so the first split body's piece `k` is slot `k`); an empty result is `Deleted`
  with a warning. NewBody with several tool solids: `per_solid` of an identity history.
- **Extrude (minimal).** One side, `Extent::Distance`, start at the profile, no taper, no thin;
  every other option fails with `NotYet` (SOL-02/SOL-18). A negative distance or `flip` reverses
  the direction. Regions of one sketch that share a boundary curve (source or `also`) form a
  group; each group's prisms are fused and unified into one tool solid; disjoint groups go into
  one compound named through an index-offset history (checked against the compound's counts).
  Naming per note §5.2: laterals `Gen { self, Lateral#0, SketchCurve }` from the builder tags,
  caps `StartCap#0` / `EndCap#0` from `Region(p)`.
- **Done-when evidence** (`crates/amg-features/tests/solid_extrude.rs`, 26 tests; goldens
  `tests/golden/solid/sol01_*.toml`):
  1. `dw1_*`: new body 10×20×30 = 6000 mm³ (1e-9 rel), 6 faces; join onto a 40×40×10 plate
     20000 mm³ / 11 faces; cut through 14000 / 10; intersect 2000 / 6 (goldens `new_body`,
     `join_box`, `cut_box`, `intersect_box`).
  2. `dw2_*`: join of 2 keeps the first id and `successors(second) == [first]`; a cut splitting a
     bar keeps piece 0 (6000) and creates `BodyId { self, 1 }` (3000) with `derived_from`;
     `NothingToCut`; a mesh participant fails `WrongBodyKind`; join touching nothing creates a
     body and warns.
  3. `dw3_*`: a rectangle split by a line gives 2 regions → 1 body, 6 faces, 6000 mm³.
  4. `dw4_tnp01/02/03_*`: the three cases rebuilt on sketches + `solid.extrude` (B1 as a
     100×60 extrude, height edit 40 → 80; B2 as a point/line polygon sketch, insert point 5,
     delete point 2) with `test.brep_fillet`; each fillet ref resolves `Exact` to the expected
     edge (centroid and length within 1e-6).
  5. `dw5_*`: a kernel that fails `boolean` with `OpFailed { offending: [edge 0, edge 3] }`
     (`tests/solid_common/failing.rs`); `ctx.highlights()` holds two edge `TopoRef`s that
     resolve `Exact` to indices 0 and 3. `the_engine_puts_highlights_into_the_error_diagnostic`
     checks the engine copies highlights into `Health::Error` entities.
  6. `benches/sol_extrude.rs` (`budget/sol-extrude-preview`): 20-gon cut through a 198-gon prism
     (200 faces), release profile on the shared dev machine: preview median 63.1 ms (25-run
     sample; criterion 60.9 ms), full mode 60.1 ms (criterion 59.1 ms). `AMG_STRICT_TIMING=1`
     asserts < 100 ms and passed.
  7. `dw7_*` and `every_dialog_registration_round_trips`: `registration("solid.extrude")` exists,
     `read(build(defaults)) == defaults` (also for edited values and over all registrations).
- **Deviations.**
  - `RecomputeCtx::resolve_profile` / `region_source` (naming note §10) still don't exist; SOL-01
    resolves profiles in `solid::profile` (id, else `match_fingerprint` with a `FingerprintOnly`
    warning) and builds `Region(p)` with `solid::region_source`.
  - `kernel_failure` also marks the entities with the new `RecomputeCtx::highlight`, because a
    failed compute returns no `FeatureOutput` (the diagnostic pushed to `out` alone would be
    lost). S01 Interface changes 2026-11-25.
  - Preview: the "no BRepCheck" rule is `op_kernel(ctx)`: in `ComputeMode::Preview` on the
    default kernel, a static copy with `Validate::Off`. S20's `RetryPolicy::interactive()`
    doesn't exist yet, so nothing else differs. In release builds validation is already off
    (`DebugOnly`), so preview and full times are equal.
  - `tangent_chain_edges` / `tangent_chain_faces` are not in SOL-01 (first used by SOL-05/06).
  - `ProfileSource::Face` exists, but planar-face profiles fail `NotYet` (SOL-02 scope).
  - Extra public items: `BodyPicks`, `op_kernel`, `region_source`, `cap_source`, `tag_source`,
    `ExtentSide::distance`, `Extrude::distance`.
- **Interface changes elsewhere.** S01: `RecomputeCtx::{before, warn, highlight, highlights}`
  and the engine copying highlights into the error diagnostic (additive, recorded in S01).
  S11: notes on `amg_features::dialog` and the `EntityFilter` bit-layout mismatch with
  `amg_ui::select::EntityFilter` (no `amg-ui` change). `amg-features` gains `inventory` (dep) and
  `toml` + `amg-doc/test-features` (dev-deps), all existing workspace dependencies
  (THIRD_PARTY.md rows updated).
- **Leftovers.** `amg_ui::select::EntityFilter` → re-export (lane D, UI-05); S20 interactive
  retry policy in preview; `resolve_profile`/`region_source` on `RecomputeCtx` if another lane
  needs them; SOL-02 builds on the `Extent` data (starts, two sides, symmetric, taper, to object,
  all, planar-face profiles).

### 2026-11-25 - SOL-05 implemented (lane A)
- **Landed.** `amg_features::solid::fillet`: `solid.fillet` (`Fillet`, `FilletSet`, `FilletRadius::
  {Constant, Chord, Variable}`, `VarRadius`, `CornerType`) and `solid.chamfer` (`Chamfer`,
  `ChamferSet`, `ChamferKind::{Equal, TwoDistances, DistanceAngle}`) with the Interfaces shapes,
  both `register_feature!` v1 with dialog registrations (`solid.fillet`: edges, radius type,
  radius / start + end radius, tangent chain; `solid.chamfer`: edges, type, distance, distance 2,
  angle, reference face, tangent chain). `solid::common::tangent_chain_edges` (R-S04-1 on
  `edge_ends`). Public `Fillet::plan` / `Chamfer::plan` (`BodyEdges`, `PlannedEdge`: the edges
  passed to the kernel per body, picks first with their key, then propagated edges) for the
  UI-05 preview highlight. `solid::fillet::harness::run_fillet` (`FilletCase`, `FilletRun`,
  `FilletRunError`) for S20's corpus harness.
- **Behaviour.** Sets resolve with `DropMissing` and are grouped per body; one BREP-06 call per
  body with all its edges in pick order (OCCT numbers contours that way). With `tangent_chain`
  each pick grows along edges whose tangents continue across a shared vertex within
  `CHAIN_ANGLE` = 1e-3 rad (only edges between two distinct faces); a propagated edge gets its
  seed's set. Variable radii: samples sorted, positions in 0..1, a missing end held at the
  nearest sample's radius. Chamfer reference faces resolve `AllOrError` and must border every
  edge of their set. Failures go through `kernel_failure`, so `LocalOpFailed::offending` edges
  become the error highlight. Naming: `from_history` of the input plus `selection(key)` for picked
  edges only, so blends of propagated edges are named from the edge (`Topo*`), as the naming
  note §5.2 says; corners and neighbours by the default rules.
- **Done-when evidence** (`crates/amg-features/tests/solid_fillet.rs`, 28 tests, 24 with OCCT;
  goldens `tests/golden/solid/sol05_*.toml`, 17 files, rel 1e-6; 2 unit tests in the module):
  1. 16 golden cases (17 files: two bodies give two), each BRepCheck-valid; 14 also match a closed
     form within 1e-6: cube edge, chord 3 mm (`r = 3/√2`), two sets 2 mm + 3 mm, two bodies in one
     feature, the 3-edge vertex blend (`(1−π/4)r²(A+B+C−3r) + r³(1−π/6)`), the box top loop
     (Pappus on the mitred loop), the slot's 4-edge tangent loop and the rounded rectangle's
     8-edge loop from one pick (Pappus with the spandrel centroid), a concave edge, a cylinder rim,
     chamfers equal / two distances / distance-angle (plus the top-face area showing `d1` is on the
     reference face) and the chamfered slot loop. Variable 2 → 4 mm and the 3-edge chamfer vertex
     are golden-only with bounds.
  2. `dw2_*`: one pick on the rounded-rectangle top plans 8 edges (pick first with key 1, 7
     propagated, all at z = 10); `tangent_chain = false` plans 1; a box edge stays alone.
  3. `dw3_*`: a 7 mm radius on the top edge of a 5 mm plate fails and `Health::Error` entities are
     exactly that edge (resolving `Exact`); with a second, workable set only the failing edge is
     highlighted.
  4. `dw4_tnp11_*` (inserted `solid.fillet` on the same edge → the downstream ref is
     `NotFound`, feature in error) and `dw4_tnp27_*` (3-edge `solid.fillet`, a probe on the corner
     patch, box height 40 → 50: `Exact`, sphere, centroid (97.5, 2.5, 47.5), area 39.26991 within
     1e-4), both on `test.brep_box` B1 as in the corpus. Also: a blend face referenced downstream
     stays `Exact` when the radius goes 2 → 4 mm.
  5. `benches/sol_fillet.rs` (`budget/sol-fillet-preview`): 10 vertical edges (every 19th) of a
     198-vertex star prism (200 faces), r 0.3 mm; release profile on the shared dev machine:
     preview median 56.7 ms (25-run sample; criterion 59.1 ms), full mode 55.7 ms (criterion
     62.8 ms). `AMG_STRICT_TIMING=1` asserts < 100 ms and passed. An earlier run while another
     worker was building gave 63.9 ms (criterion 105 ms), so the budget is load-sensitive.
  6. `dw6_*`: `harness::run_fillet` builds a one-body design from a `.brep`-style `Shape` and
     `(EdgeId, FilletSpec)` pairs (the `KernelOp::Fillet` contents), runs `solid.fillet` with the
     caller's kernel and mode, and returns the shape + naming, or the error with the highlighted
     edges in the case's index space (checked on a radius-too-large case). A proptest (16 random
     radii/edges on a box) gives a valid solid or a `Kernel` error, never a panic.
- **Deviations.**
  - A regular 198-gon (the SOL-01 bench body) can't be used for Done-when 5: OCCT refuses its
    1.8° vertical edges as smooth. The bench uses a star with the same face count.
  - `tangent_chain = false` changes only the edges we pass: OCCT's `MakeFillet` still extends a
    contour along its tangent chain, so the geometry is the same; the flag matters for the plan,
    the highlight and which blends carry `Selection` names.
  - The dialog edits the first set only (S11 §B has no repeated groups); further sets are kept on
    edit. An empty edge pick builds (the field's `min: 1` keeps OK off), so the all-registrations
    round-trip test still passes; such a feature fails to compute with `InvalidValue { edges }`.
  - Two-distance / distance-angle chamfers need one reference face bordering every edge of the
    set (no per-edge flip); otherwise `InvalidValue { face }`.
  - `CornerType::Setback` fails `NotYet` (SOL-21). Kernel warnings of the op are not copied into
    feature warnings (as in SOL-01).
  - `tangent_chain_faces` is still not written (first used by SOL-06).
  - `tests/solid_common` gains `check_golden_as(wp, rel, case, shape)`; `check_golden` is
    unchanged for SOL-01.
- **Interface changes elsewhere.** None: only public `amg-brep` / `amg-doc` APIs are used (the
  harness builds its input state with `Evaluated::set_body`). No new dependency.
- **Leftovers.** SOL-20 (S20 robust chain, `FilletDiagnosis`, max radius); SOL-21 (setback);
  G2 with KH-10; a per-edge chamfer flip or multi-set dialog UI if UI-05 wants one;
  `tangent_chain_faces` (SOL-06).

### 2026-11-26 - SOL-02 implemented (lane A)
- **Landed.** `solid::extrude` is now a module: `extrude/mod.rs` (feature, tool, start and side
  evaluation), `extrude/sides.rs` (one profile face on one side: distance, "All", to object),
  `extrude/dialog.rs` (the schema). `solid::extent` gains target resolution
  (`resolve_target`, `Target`, `BodyFace`; crate-private, reusable by SOL-03/12/13): B-rep faces,
  vertices and bodies through DOC-06, construction/origin planes and points through CON-03.
  `solid::profile` resolves planar `EntityRef::Topo` faces as profiles (`ProfileSource::Face`,
  each its own group; laterals take the body edge's current name via the new public
  `face_edge_source`, caps `Sel(key)`). `solid::error::with_hint` (crate-private) appends a
  `SolidError` hint to the `InvalidValue` message.
- **Behaviour.** Side 1 goes along the first profile's normal (flipped by `flip`), side 2 the
  other way; a negative distance reverses its side (as in SOL-01). Start: `Offset(e)` moves each
  profile face along the first profile's normal (not affected by `flip`); `Object` takes a plane
  or planar face parallel to the profile, or a point (vertex, sketch or construction point), plus
  an offset; anything else is `Invalid { start }`. Two sides and symmetric (half or whole length;
  side 1's distance and taper both ways) are two prisms, fused and unified with the other
  profiles of their group, so untapered sides merge into one block (6 faces for a rectangle).
  Taper per side through `PrismOpts::taper` (positive grows the profile along its side; a kernel
  failure with a taper adds "Reduce the taper angle."). To object (note §3.2): a plane (or planar
  face) parallel to the profile, or a point, gives the exact prism (offset = farther along the
  side); otherwise a prism 1 mm past the target's far side is split (`BrepKernel::split`) by the
  target: an inclined planar face itself, or (with `extend`, or for a construction plane) a square
  on its plane covering the swept region; a curved face itself, or with `extend` its untrimmed
  surface (cylinder and cone over the swept region's axial range, cones stopping short of the
  apex; sphere and torus whole; B-spline and other surfaces fail `ExtendUnsupported`); or the
  whole target body. The piece holding the prism's start cap is kept; one piece, or a kept piece
  that still holds the end cap, is `TargetMissed` (message "the target does not cover the
  profile. Turn on Extend faces.", target highlighted); a target behind the start is
  `Invalid { extent }`. Offsets on curved faces go along the face's outward normal, on bodies
  outwards (`BrepKernel::offset` of the sheet / solid). "All": 1 mm past the farthest bounding-box
  corner of every solid body of the context component along the side; `Invalid` if none lies
  ahead. Naming: `Lateral#side`, `StartCap#side`, `EndCap#side` (side 1 through
  `NamingBuilder::role` and explicit cap names); faces a target leaves on a split prism are
  `EndCap#side` too, so switching the extent type keeps the cap name.
- **Done-when evidence** (`crates/amg-features/tests/solid_extrude_sol02.rs` and
  `solid_extrude_sol02/occt.rs`, 21 tests, 3 of them without OCCT; goldens
  `tests/golden/solid/sol02_*.toml`, 34 files):
  1. 31 golden cases (34 files with the 3 text solids), each BRepCheck-valid and matched to a
     closed form: offset start; start from a face (with and without offset), a vertex and a
     construction plane; two sides; two sides with tapers 3° / −2° and one side ±5° (tapered
     rectangle `abh + (a+b)h²tanθ + 4/3 h³tan²θ`); symmetric half, whole and tapered; to a
     construction plane (also with offset −5), a parallel face, a vertex (+3), a plane with taper;
     to an inclined face (20°; with offset 2, i.e. 2/cos α higher; with extend on a face that
     misses; the body as target); to a cylinder face (radius 20; offset 2 → 22; an extended short
     cylinder; the cylinder body; chord-area closed form within 1e-6); to a B-spline face
     (z = 30 + 0.1x, 6100 mm³ within 1e-6); two sides to a plane and a vertex; offset start to a
     plane; a planar-face profile joined onto its box (19200 mm³, 6 faces); "All" cut plates.
     Analytic cases at 1e-9 relative, curved ones at 1e-6.
     `dw1_every_start_direction_extent_combination` runs all 42 combinations the dialog allows
     (3 starts × {one side × 3 extents, two sides × 3 × 3, symmetric half/whole}) with exact
     volume, z range and 6 faces each.
  2. `dw2_*`: a cylinder face 10 long under a 20 wide profile fails with "does not cover the
     profile … Turn on Extend faces" and the face in the `Health::Error` entities; `extend` fixes
     it (analytic volume within 1e-6); the same for a small inclined planar face (1e-9); a
     B-spline target with extend fails "can't be extended". A target behind the profile is
     refused; the flipped extrude reaches it.
  3. `dw3_*`: "All" cuts a 10 × 20 hole through 3 stacked plates (each 7000 mm³, 10 faces) and
     leaves a plate on the other side untouched; two-sided "All" cuts plates on both sides.
  4. `dw4_text_agb_*`: "AgB" (`TextBlock::regions().solid`) extrudes 2 mm to exactly 3 valid
     solids with 4 holes in total, volume 2 × net area within 1e-6 (closes SK-10 Done-when 2;
     S03 log entry 2026-11-26).
  5. `dw5_*`: a fillet on the front top edge (`Bound { Lateral, EndCap#0 }`) of a 100 × 60
     extrude stays `Exact` through distance 40 → 80, taper 0 → 3°, to a construction plane, to a
     parallel face, "All", tapered to the plane, and back (edge z checked each time). Two sides: a
     fillet on the bottom edge (`EndCap#1`) stays `Exact` when side 2's distance changes and when
     it becomes "All". Side-1 faces are named `#1` (5 of 10 names of a tapered two-sided block).
  6. **Not met.** `benches/sol_extrude_cut.rs` (`budget/sol-extrude-cut`): a regular 100-gon
     (r 20) cut 30 mm through the SOL-01 198-gon prism (200 faces), full mode, release profile on
     the shared dev machine (another worker building): median 120.9 ms (25-run sample; criterion
     144.8 ms), budget < 80 ms; `AMG_STRICT_TIMING=1` fails. Breakdown: the extrude tool (profile
     faces, prism, naming) 2.9 ms; `apply_body_op` (SOL-01) ~120 ms, of which the OCCT boolean
     `Cut` alone is 105–127 ms (`check_inverted: false` 104.9, `use_obb` 105.6, serial 154.8 ms;
     8 or 16 OCCT threads no faster), `unify_same_domain` 30–34 ms, naming `sub_geom_all` 0.6 ms.
     The boolean alone is over budget, so this needs kernel-side work (S02/S20 boolean
     performance) or a re-measurement on the reference machine; the SOL-01 preview bench is
     unchanged (preview median 63.2 ms, full 61.9 ms, criterion 82.7 / 81.2 ms under load).
  Also: a proptest (16 random rectangles, distances ±40 mm, tapers ±20°, one or two sides) gives
  a valid solid or a clean error; dialog tests (conditional fields hidden for the defaults,
  unique labels, option labels distinct from field labels, `read(build(v)) == v` for every start,
  extent and direction).
- **Deviations.**
  - A start object must be parallel to the profile (planar start faces are translated to, not
    projected onto); inclined or curved start faces are refused (note §3.1 allows this).
  - Editing only one side's taper of a two-sided extrude un-merges the coplanar laterals, so refs
    into them resolve with DOC-06's "merge that no longer happens" warning (tested). Done-when 5
    holds for one-sided edits and for two-sided distance and extent edits.
  - The SOL-01 test `unsupported_options_fail_with_not_yet` used symmetric as its `NotYet`
    example; it now uses thin (SOL-18), because symmetric is implemented.
  - Planar-face profiles share TShapes with their body (no copy); the join test shows the
    booleans accept it.
  - Dialog: option labels differ from field labels ("Fixed distance", "Offset plane", …) because
    the UI-05 harness finds widgets by label; every conditional field is hidden for the defaults
    (the rule of UI-05's `dw1_extrude_fields_*`, mirrored by a unit test here). Side 2 has its own
    `side2_*` fields; symmetric disables the extent chooser. The amg-ui tests were not run in this
    WP (lane D crate); the schema gains fields, so run `amg-ui`'s `feature_dialog` tests at merge.
- **Interface changes elsewhere.** None to shared crates or other lanes' code. S03 (lane B): the
  SK-10 row's Done-when 2 note and a log entry. New public item: `solid::face_edge_source`. No new
  dependency.
- **Leftovers.** Done-when 6 (`budget/sol-extrude-cut`, 121 ms vs 80 ms; the OCCT boolean alone
  takes ~105 ms): kernel boolean performance (S02/S20) or the reference-machine measurement.
  Projected starts on inclined or curved faces; the sign convention of offsets on
  curved targets (outward normal) against Fusion (check with the owner's designs in SOL-29); thin
  extrude (SOL-18); manipulator anchors for the start offset and side-2 taper (UI-06).

### 2026-11-26 - SOL-08 implemented (lane A)
- **Landed.** `amg_features::solid::pattern`: `solid.pattern` (`Pattern`, `PatternObjects`,
  `PatternKind`, `PatternDir`, `Spacing`, `AngleSpan`, `PathOrientation`, `ComputeType`, the
  Interfaces shapes) and `solid.mirror` (`Mirror`), both `register_feature!` v1, with dialog
  registrations (`pattern/dialog.rs`; group "create", order 60/61, not pinned). Extra public
  items: `Pattern::instances(ctx)` (the produced `(k, Transform)` list, used by tests and the
  bench) and `pattern::MAX_INSTANCES` (10 000).
- **Behaviour.** Instance numbers follow the naming note §5.2: rectangular `k = i + (j << 16)`,
  circular `k` = position; the seed is `k = 0` and is never produced again. Counts are
  integral and ≥ 1 (`Invalid` otherwise) and include the seed; `symmetric` puts `count`
  instances on each side (`2 count − 1` in all), the negative side setting the field's top
  bit (`0x8000 | p` per rectangular field, `0x8000_0000 | p` circular) so numbers stay stable
  under count edits. `Spacing::Extent` / `AngleSpan::Extent` is seed-to-last; `AngleSpan::Full`
  is `360°/count` (symmetric ignored). Directions and axes resolve through CON-03: `line_of`
  (straight edges, axes, sketch lines), else `axis_of` (cylinder/cone/torus faces, circles).
  Suppressed numbers are removed from the list (`0` ignored).
  - Body patterns: `Shape::transformed` per instance, `BodyNaming::instanced(self, k)`, new body
    `BodyId { self, k }` (several source bodies: slots in order instead, since `k` uses all 32
    bits). Body patterns take no `target`.
  - Feature patterns (identical compute): each seed's tool is built once through `tool_of` in a
    sub-`RecomputeCtx` whose feature is the seed (so tool names are the seed's) against the
    state just before the pattern; instances are `Shape::transformed` + `instanced(self, k)`,
    gathered in one compound (`compound_of`, no copy) and applied with **one**
    `apply_body_op` (one boolean per participant). Target: the override, else the seeds' own
    (which must agree). Highlights of a failing seed tool are copied to the pattern.
    `ComputeType::Adjust`, path patterns, faces and occurrences fail `NotYet` (SOL-23/24).
  - Mirror: `BrepKernel::mirrored` (R-S04-6), named by `from_history` over its 1:1 history
    then `instanced_names(self, 1)`. Bodies: `NewBody` (new bodies in order) or `Join` (one
    `apply_body_op` of the mirrored compound with the sources as participants; a copy that
    doesn't touch becomes a new body with SOL-01's warning). Features: the seeds' tools
    mirrored, then their target (or the override). The plane is any plane input
    (`resolve_plane_input`).
  - Empty selections build and validate (the dialog's `min: 1` keeps OK off, as for fillet
    edges) and fail in compute.
- **Done-when evidence** (`crates/amg-features/tests/solid_pattern.rs` + `solid_pattern/occt.rs`,
  25 tests, 19 of them with OCCT; 7 unit tests in the module; goldens
  `tests/golden/solid/sol08_*.toml`, 7 files, rel 1e-9; every result BRepCheck-valid):
  1. `dw1_*`: 3×4 rectangular (20 / 15 mm) of a 10 mm cube: 12 bodies, 12 000 mm³, each copy
     centred at its `(i, j)` position; 6-instance full circular: 6 bodies, 6000 mm³, centres
     rotated by `k·60°`; symmetric rectangular (3 per side × 2) with 2 suppressed: 8 bodies,
     8000 mm³, suppressed slots absent, instance `0x8001` at −20 mm; symmetric circular (40°,
     4 per side) with 2 suppressed: 5 bodies, 5000 mm³ (relative 1e-12 everywhere).
  2. `dw2_*`: 10×10 pattern of a Ø3 "All" cut in a 100×100×5 plate: 46 465.708 mm³ =
     50 000 − 100·π·1.5²·5 within 1e-9, 106 faces (golden). With a counting kernel
     (`tests/solid_common/counting.rs`, every trait method forwarded): **1** `boolean` call
     for 99 instances; its tool is one compound of 99 solids at the instance positions whose
     binary form is 13 573 B against 130 018 B for 99 geometry copies (shared TShapes are
     written once). `benches/sol_pattern.rs` (`budget/sol-pattern-100`, full-mode pattern
     compute, release profile on the shared dev machine): median 103.1 ms (25 runs; criterion
     110–120 ms), budget < 300 ms, `AMG_STRICT_TIMING=1` passed; OCCT boolean 89.1 ms, unify
     8.7 ms, the rest (seed tool, 99 transforms, names) 5.3 ms.
  3. `dw3_*`: mirror of an L prism about YZ as a new body: volume equal (1e-12) and positive
     (faces still outward), BRepCheck valid, bbox mirrored, every face name carries
     `Inst { self, 1 }`; mirror-join of an L touching the plane: one body, 2× volume, 10 faces
     (coplanar faces merged); mirror of an extrude boss (feature) joined to its plate:
     54 000 mm³, valid. Also a mirrored "All" cut cuts the other side (1e-9) and its edge
     resolves `Exact`.
  4. `dw4_tnp17_*` / `dw4_tnp18_*` on script S17 (plate, r 4 "All" hole at (30, 0), circular
     feature pattern of 6 about Z, 0.5 mm chamfer on instance 3's top edge): count 6 → 8 keeps
     the chamfer `Exact` on a circle centred (−21.2132, 21.2132, 10), length 25.13274 (1e-4);
     count 6 → 3 gives `NotFound` and the chamfer in error.
  Also: suppressed feature instances (2 holes left out, 1e-9), a seed-depth edit flowing into
  the pattern, a join boss pattern (golden), non-patternable seeds (`can't be patterned`), bad
  counts (0, 2.5, 20 000) and empty selections as clean errors, and a proptest (16 random
  counts incl. 0 / fractions, spacings ±30 mm / ±30°, rectangular or circular, symmetric):
  a valid solid or a clean error.
- **Deviations.**
  - Feature patterns and mirrors with `target: None` read the seeds' participants in compute,
    but `inputs()` can't list them (it doesn't see the seeds), so the cache key covers them
    only through `Dependency::Feature(seed)`. A feature between the seed and the pattern that
    changes a participant doesn't invalidate the pattern (the same gap as SOL-02's "All"
    extent, which reads context bodies it doesn't list). Setting `target` explicitly avoids
    it; the dialog keeps an existing `target` but can't fill it (`build` doesn't see the
    design). Leftover.
  - The seed's tool is built against the state just before the pattern (S04 §5 "in the
    pattern's context"), not the seed's own input state; its resolution records and naming
    warnings stay in the sub-context (only highlights are copied).
  - Dialog: S11 §B has no field kind for timeline features, so seed features and suppressed
    instances are text fields of ids (`"12, 15"`); directions, axes and the mirror plane are an
    origin choice plus a "Selected …" pick. No manipulator anchors yet (`anchors` is empty).
    Faces, occurrences and path patterns have no fields (`read` returns `None` for a path
    pattern).
  - Mirror of features ignores `op` (the dialog stores `NewBody`); the seeds' target applies.
  - `PatternKind` allows `clippy::large_enum_variant` (the Interfaces shape).
- **Interface changes elsewhere.** None to shared crates or other lanes' code; no new
  dependency. Requests (not blocking): S11/UI-05 a timeline-feature pick (`EntityFilter` bit or
  a field kind) and viewport instance suppression to replace the two text fields; S01 a way for
  a feature to depend on bodies chosen by another feature (first deviation). Two new dialog
  registrations (`solid.pattern`, `solid.mirror`) add commands to the Solid "create" group, so
  UI shell snapshots that list commands may change (amg-ui was not run in this WP).
- **Leftovers.** SOL-23 (path, faces, adjust compute), SOL-24 (occurrences, new component);
  manipulator anchors for spacing and angle (UI-06); the cache-key gap above; timeline-feature
  and instance picks in the dialog (S11).

### 2026-11-26 - SOL-03 implemented (lane A)
- **Landed.** `amg_features::solid::revolve`: `solid.revolve` (`Revolve`, the Interfaces shape:
  `profiles`, `axis: RefInput`, `direction`, `side1`, `side2`, `flip`, `thin`, `target`;
  constructors `Revolve::angle` / `Revolve::full`), `register_feature!` v1 + `register_tool!`
  (so it can be a pattern/mirror seed), and its dialog registration (`revolve/dialog.rs`:
  profiles; axis = X/Y/Z or "Selected axis" with a pick of a sketch line, edge, construction
  axis or revolved face; direction; extent per side "Full turn" / "Fixed angle" / "To object"
  with object, offset and extend; side 2 fields; flip; operation; objects; group "create",
  order 20, pinned; angle manipulator anchors about origin axes). Extra public item:
  `revolve::SPLIT_GAP`.
- **Behaviour.** The axis resolves through CON-03 (`line_of`, else `axis_of`, i.e. SOL-08's
  `line_input`), reversed by `flip`; side 1 turns counter-clockwise about it, side 2 the other
  way, a negative angle reverses its side. `Distance` is an angle in (0°, 360°]; 360° and
  `Extent::Full` are a full turn without caps; "All" is refused (validate and compute). Two
  sides together may not exceed 360°; `Full` is one-sided only; symmetric takes half the angle
  each way (or the whole with `whole_length`). Each profile face × side is one
  `BrepKernel::revol`; the solids of a region group are fused and unified with SOL-02's
  `fuse_group` (two sides of one profile merge into one block, 6 faces for a rectangle), groups
  go into one compound (`compound_of`). **Validation** per profile face, before any sweep: an
  axis along the profile normal fails "perpendicular"; for an axis in the profile plane the
  boundary (analytic edges sampled 64×, others `tessellate_edge`) must stay on one side
  (touching is fine: the cone case); for an oblique axis its plane intersection must not be
  inside the face (even-odd test). A crossing fails `InvalidValue { field: "axis" }` with
  `SolidError::AxisCrossesProfile`'s text plus "profile i of n" and a hint, and highlights that
  profile's reference (and the axis reference). **To object:** a point, or a plane through the
  axis (construction plane, or a planar face with `extend`), gives the exact angle from the
  profile's radial direction (the first of the plane's two half-planes); every other target (a
  plane not through the axis, a bounded planar face, a curved face, a body; offsets) splits a
  `360° − SPLIT_GAP` (0.5°) sweep with SOL-02's `split_sweep` and keeps the piece holding the
  start cap (`TargetMissed` with the "Extend faces" hint otherwise), with SOL-02's
  `plane_face` / `extended_face` / offset handling. Naming as the naming note's Revolve row:
  laterals `Lateral#side` from the sketch tags, caps `StartCap#side` / `EndCap#side` (shared
  `name_sweep`), target faces on a split sweep `EndCap#side`; a full turn has no caps.
  `inputs()` lists profiles, sketches, the axis (`Dependency::Construction` for construction
  axes), to-object targets, and `Dependency::Body` for a body target (read whole), so the
  SOL-02/08 cache-key gap does not apply here.
- **Done-when evidence** (`crates/amg-features/tests/solid_revolve.rs` + `solid_revolve/occt.rs`,
  23 tests, 18 with OCCT; 2 unit tests in the module; goldens `tests/golden/solid/sol03_*.toml`,
  12 files, rel 1e-9; every result BRepCheck-valid):
  1. 12 golden cases, each within 1e-9 relative of Pappus (`A · r̄ · θ`): rectangle 10..30 ×
     0..20 on XZ about Z at 90° (12566.3706 mm³, 6 faces, bbox in the +X+Y quadrant) and 360°
     (50265.4825, 4 faces; `Distance(360°)` gives the same); the triangle (0,0)-(10,0)-(0,20)
     with an edge on the axis → cone π·100·20/3 = 2094.3951 (2 faces); two sides 30°/60° (90°
     total, bbox −60°..+30°, 6 faces); symmetric 90° (±45°, 6 faces; whole angle = 180°); each
     axis kind: an origin axis (Z; X at 180° for a 20 × 10 profile at r̄ 7), a sketch line
     x = 5 in the profile's sketch (r̄ 15, 9424.7780), a B-rep edge of a box on the Z axis, a
     construction axis (YZ ∩ XZ, directed −Z, so 90° goes to −Y); flip; a revolve-cut groove
     into a revolved cylinder (47909.2880, 7 faces); to a body at 270°; to the 75° plane.
  2. `dw2_a_profile_crossing_the_axis_fails_naming_the_profile`: of two regions, the one
     spanning x −10..10 fails "the profile crosses the axis: profile k of 2 …", its
     `EntityRef::Profile` is in the `Health::Error` entities and the other region's is not; an
     axis moved out of the profile fixes it. Also: an axis along the profile normal fails
     "perpendicular"; the X axis along a profile edge is accepted.
  3. `dw3_tnp22_editing_to_360_makes_the_cap_edge_not_found`: TNP-22 rebuilt on sketch +
     `solid.revolve` (rectangle x 10..30, z 0..20 on XZ, origin Z, 270°, 1 mm `solid.fillet` on
     the edge at (0, −30, 10)); the edit to 360° gives `ResolveError::NotFound { Edge }` and the
     fillet in error, as `expect` says.
  4. `dw4_revolve_to_a_plane_through_the_axis_at_75_equals_the_75_angle`: to a construction
     plane `AtAngle { Z axis, zero XZ, 75° }` vs `Distance(75°)`: volume, area and bbox equal
     within 1e-9 (volume 10471.9755 = Pappus), same face count.
  Also: an angle edit 90° → 120° → 45° keeps a fillet on the end-cap edge `Exact`; two sides:
  the side-2 cap edge (`EndCap#1`) stays `Exact` when side 1 changes; to a body, its face and
  its vertex all stop at 270° (30159.2895 mm³, 1e-9); a 1 mm high face fails "does not cover
  the profile … Turn on Extend faces" with the face highlighted; zero, > 360° and overlapping
  two-sided angles, a negative angle (reverses), thin (`NotYet`); dialog tests (conditional
  fields hidden for the defaults, unique labels, option labels distinct from field labels, a
  preselected sketch line becomes the axis, `read(build(v)) == v` for every axis, extent and
  direction, field errors for a two-sided full turn and a missing axis pick); data tests
  (inputs incl. `Dependency::Body`, expression dimensions, JSON round trip, static checks).
- **Deviations.**
  - `SolidError::AxisCrossesProfile` stays a unit variant; the profile is named in the
    `InvalidValue` message ("profile i of n") and highlighted, not carried in the error value.
  - To-object angles are measured from the profile's radial direction: exact for profiles in
    the axis plane (the usual case); for profiles off the axis plane the mean radial direction
    of the boundary is used. A target within `SPLIT_GAP` (0.5°) before the profile's own
    half-plane is missed; a point target takes no offset (`Invalid`), and a plane through the
    axis with an offset uses the split path.
  - Two sides are two revolves fused and unified (as SOL-02 does for extrudes), not one sweep
    from −θ2; the names are SOL-02's (`EndCap#1` for side 2's cap, laterals merged under side 0).
  - Lane-A-internal reuse, no behaviour change: `extrude::sides` is `pub(crate)` with
    `name_sweep` and `split_sweep` factored out of `prism_named` / `split_keep`, and
    `plane_face`, `extended_face` and a few helpers `pub(crate)`; `extrude::fuse_group`, the
    `extrude::dialog` helpers (`OPS`, `choice`, `expr`, `is`, `not`, `target_filter`,
    `one_ref`, `take_expr`, `take_choice`), `pattern::line_input` and `pattern::dialog::{AXES,
    read_axis, axis_values}` are `pub(crate)`. The SOL-01/02/05/08 tests pass unchanged.
  - The angle manipulator anchors exist only for origin axes (others resolve only inside a
    recompute).
- **Interface changes elsewhere.** None: only public `amg-brep` (`revol`, `split`,
  `tessellate_edge`), `amg-doc` and `amg-features::construct` APIs are used; no new
  dependency. The new pinned `solid.revolve` registration adds a "Revolve" button to the Solid
  "create" group, so the UI shell snapshots (`crates/amg-ui/tests/snapshots/shell_*.png`) will
  likely change (amg-ui was not run in this WP; regenerate at merge).
- **Leftovers.** Thin revolve (SOL-18); manipulator anchors for non-origin axes and the
  side-2 / to-object fields (UI-06); a Fusion check of revolve offset semantics on to-object
  targets (SOL-29).

### 2026-11-26 - SOL-07 implemented (lane A)
- **Landed.** `amg_features::solid::combine` (`solid.combine`, `Combine`) and
  `amg_features::solid::split` (`solid.split_body` / `SplitBody`, `solid.split_face` /
  `SplitFace` + `SplitFaceTool::{Surface, CurvesAlong}`), all `register_feature!` v1, with dialog
  registrations (`combine/dialog.rs`, `split/dialog.rs`; group "modify", orders 40/42/43, not
  pinned, no manipulator anchors). Constructors `Combine::new`, `SplitBody::new`,
  `SplitFace::{by_surface, by_curves}`.
- **Behaviour.**
  - Combine: target and tools are followed through `Evaluated::successors` (SOL-01's
    participant rules, now `common::live_body`) and must be solids of the context component; a
    tool equal to the target is refused. One N-ary `boolean` (target = operand 0, tools 1..n),
    simplified with `simplify` (unify + compose), named by history only (target and tool faces
    keep their names; naming note "Combine" row). **Join** keeps the whole result in the
    target body, also when a tool doesn't touch it (a body of several lumps, as Fusion does,
    with a warning): TNP-23 expects B's edge in A's body. **Cut / intersect** use SOL-01's
    piece rule (piece 0 keeps the target id, piece k is `BodyId { self, k }` with
    `CreatedFrom { derived_from: target }`). A cut with no tool box meeting the target, or whose
    history leaves the target untouched, is `NothingToCut`; an empty common part
    `NothingToIntersect`; a cut that removes everything is `Invalid { tools }`. Tools are
    `Consumed { into: target }` unless `keep_tools`.
  - Split tool (`split::split_tool`, shared by both splits): origin and construction planes and
    (with `extend_tool`) planar faces become SOL-02's `plane_face` square over the body box; a
    planar or curved face is used as is, or extended with SOL-02's `extended_face` (cylinder and
    cone over the box, sphere / torus whole, B-spline `ExtendUnsupported`); a body is used whole.
    Points, axes and curves are `Invalid { tool }`.
  - Split body: `BrepKernel::split`; fewer than two solids is `NoSplit` ("the tool does not split
    the body. Extend the tool so it crosses the body.", tool highlighted). Piece order (note
    §5.2): signed centroid distance along a planar tool's normal (a face's outward normal, an
    origin or construction plane's normal), else volume descending then centroid x, y, z, all
    quantised to 1e-6 so round-off can't swap equal pieces. The whole compound is named once with
    `SplitOrder::PieceSlot` (each output face's slot from the per-solid restrictions); faces left
    by a plane or face tool get `Gen { self, SplitFace#0, Sel(key) | Construction(id) }` (no
    source for an origin plane); a body tool's faces keep the tool body's names. Each piece is
    then named from the compound through its per-solid identity history. Piece 0 keeps the
    `BodyId`, piece k is `BodyId { self, k }` with `CreatedFrom`. The tool body is kept. Split
    results are not unified (not a BodyOp).
  - Split face: picks resolve with `DropMissing`, grouped per body; the tool is built once over
    the union of the bodies' boxes. `Surface(r)` as above. `CurvesAlong { curves, dir }`: each
    sketch line or arc (resolved through CON-03 into world space, so SK-09 projected curves work
    too) becomes a wire (`make_wire`) moved back along `dir` and swept with `prism` (vector) into
    a sheet that crosses the work box both ways; several curves go into one compound. `dir` is
    any line input (`pattern::line_input`), `None` = the first curve's sketch normal. One
    `split_faces` per body; the kernel's `InvalidInput { faces }` ("does not meet or split") is
    `NoSplit` with the hint and the tool (or the curves) highlighted. Naming by history (split
    faces `name + Split { self, i, n }`, geometric order), picked faces registered as selections.
  - `inputs()` list every body the features read: combine target and tools
    (`Dependency::Body`), the split body and a body tool (`Dependency::Body`, read whole),
    construction tools (`Dependency::Construction`), face picks and sketch curves
    (`Dependency::Entity`, plus `Dependency::Sketch` per curve sketch). The SOL-02/08 cache-key
    gap doesn't apply.
- **Done-when evidence** (`crates/amg-features/tests/solid_combine.rs` + `solid_combine/occt.rs`,
  21 tests, 16 of them with OCCT; 13 unit tests in the modules; goldens
  `tests/golden/solid/sol07_*.toml`, 16 files, rel 1e-9; every result BRepCheck-valid):
  1. `dw1_combine_goldens_for_each_op_with_and_without_keep_tools`: A 0..20 and B 10..30 (each
     2000 mm³, 10 × 10 section): join 3000 mm³, cut 1000 (x 0..10), intersect 1000 (x 10..20),
     6 faces each after unify, 6 goldens (`join`, `cut`, `intersect`, each also `_keep_tools`);
     without keep tools B is gone and `successors(B) == [A]` (`Consumed { into }`), with keep
     tools B stays 2000 mm³ with no successor. Also: a cut through a bar gives 1000 + 1000 with
     `derived_from(BodyId { comb, 1 }) == bar` (goldens `cut_split_piece0/1`); two tools in one
     combine cut two pockets (3400 mm³, 14 faces, golden `cut_two_tools`), both consumed;
     errors "nothing to cut", "nothing to intersect", target as its own tool and no target, each
     leaving the bodies unchanged. `dw1_tnp23_*`: TNP-23 rebuilt on two extrudes (A 0..50 × 0..60
     × 40, B 60..100 × 0..60 × 20) and a 2 mm `solid.fillet` on B's edge near (80, 0, 20); the
     combine inserted before the fillet folds B into A (warning "separate lump", B gone); the
     fillet stays `Ok`, its ref resolves `Exact` in body A, edge centroid (80, 0, 20), length 40,
     and A holds 2 solids.
  2. `dw2_splitting_a_box_by_a_plane_orders_pieces_along_the_normal`: −50..50 × 0..60 × 40 by
     origin YZ: piece 0 (the original id) is x ≤ 0, `BodyId { split, 1 }` is x ≥ 0, 120 000 mm³
     each, `derived_from` the original (goldens `split_yz_piece0/1`); by origin XZ (normal −Y)
     piece 0 is the +Y part. `dw2_tnp21_*`: TNP-21 on a polygon sketch + extrude, split by YZ, a
     2 mm fillet on piece 1's edge near (25, 0, 40); the block grows to x = 80: the fillet
     resolves `Exact` in `BodyId { split, 1 }`, centroid (40, 0, 40), length 80, piece volume
     within 1e-9. Also split by a body: a bar 0..40 by a box 10..20 gives 3 pieces ordered
     2000 (x̄ 30), 1000 (x̄ 5), 1000 (x̄ 15), the tool kept (golden `split_by_body_piece0`).
  3. `dw3_split_face_by_a_projected_sketch_line_and_by_a_plane_match`: the top of 0..20 × 0..10
     × 10 split by a sketch line x = 5 on XY projected along the sketch normal, and another box's
     top by a construction plane (YZ offset 5): 7 faces, still one solid of 2000 mm³, top faces
     50 and 150 mm² within 1e-9 and equal between the two (goldens `split_face_by_line`,
     `split_face_by_plane`). Also: a line along an explicit Z axis splits top and bottom (8
     faces); a sketch circle splits off a half disc of 12.5π mm² (1e-9); a fillet on the small
     piece's edge stays `Exact` through a height edit 10 → 20 (edge at z 20, length 10).
  4. `dw4_*`: a 10 × 20 face inside the bar's x range fails "the tool does not split the body.
     Extend the tool so it crosses the body." with the face in the `Health::Error` entities;
     `extend_tool` splits the bar at z = 5 into 2000 + 2000 (piece 0 below, golden
     `split_extended_face_piece1`); a construction plane above the body and a sketch line off
     the face (split face: curve highlighted, body unchanged) fail the same way; a short
     cylinder face fails and, extended, cuts the r 5 core (250π mm³ within 1e-6, golden
     `split_extended_cylinder_core`).
  Data and dialog tests: inputs per feature, the TNP-21/23 corpus JSON deserializes, unpicked
  selections validate and fail in compute, `read(build(v)) == v` for every tool kind and op,
  preselected bodies fill target / tools / body, unique labels, conditional fields hidden for
  the defaults (except the split-face surface-tool chooser, whose tool type is the default).
- **Deviations.**
  - `Combine::target` and `SplitBody::body` are `Option<BodyId>` (Interfaces updated): the
    dialog must build with nothing picked (the all-registrations round-trip test); `None` fails
    in compute. The corpus JSON (`"target": {…}`) deserializes unchanged.
  - Join keeps disjoint tools as lumps of the target body (TNP-23) instead of SOL-01's
    per-solid split; cut and intersect still split into bodies.
  - `SolidError::NoSplit` maps to `InvalidValue { field: "tool" }` with its hint (it was a
    `Kernel` error without a field; nothing used it before).
  - A body tool's cut faces keep the tool body's names (distinct per tool face) instead of one
    `SplitFace#0`; plane and face tools get `SplitFace#0` as the note says.
  - Split face takes sketch lines and arcs; free-form sketch curves (splines, ellipses) fail
    `NotYet { what: "split face along free-form sketch curves" }`.
  - **Lineage-optional inputs** (needed for TNP-23): the engine refused to compute a feature
    whose referenced body was consumed upstream ("an input is not available: … did not produce
    it") before DOC-06 resolution could follow the lineage. `solid.fillet` and `solid.chamfer`
    (SOL-05 module, new `fillet::lineage_optional`) and the three SOL-07 kinds return
    `input_is_optional = true` for `Dependency::Body` and `Dependency::Entity(Topo)`; the engine
    then hashes the whole input state for that dependency (`hash_missing_input`). The SOL-05
    tests pass unchanged. Extrude, revolve and pattern inputs are not changed.
  - Lane-A-internal reuse, no behaviour change: `common::{follow, live_body, Participant,
    boxes_meet, touches, contributes, solid_geom, pieces, identity_result}` are `pub(crate)`
    (`participants` now calls `live_body`).
- **Interface changes elsewhere.** None to shared crates or other lanes' code; only public
  `amg-brep` (`boolean`, `split`, `split_faces`, `make_wire`, `prism`, `make_compound`,
  `mass_props`, `sub_geom_all`), `amg-doc` (`NamingBuilder::split_order` / `generated`,
  `CreatedFrom`, `Consumed`, `input_is_optional`) and `amg-features::construct` APIs. No new
  dependency. Three new unpinned "modify" commands (Combine, Split Body, Split Face): UI shell
  snapshots that list unpinned commands may change (amg-ui was not run in this WP; regenerate
  at merge).
- **Leftovers.** Free-form sketch curves for split face (lift `Curve2d` B-splines to
  `Curve3::BSpline` on the sketch plane); lineage-optional inputs for the other S04 kinds
  (extrude/revolve targets and participants), ideally as an engine default for B-rep
  references (S01); a Fusion check (SOL-29) that a combine cut which severs the target makes
  separate bodies; "New component" for combine (SOL-24).

### 2026-11-26 - SOL-06 implemented (lane A)
- **Landed.** `amg_features::solid::shell` (`solid.shell` / `Shell`, `ShellDirection`; module
  `shell::thicken` with `solid.thicken` / `Thicken`), `amg_features::solid::draft` (`solid.draft`
  / `Draft`, `DraftSides`) and `amg_features::solid::transform` (`solid.scale` / `Scale`,
  `ScaleKind`), all `register_feature!` v1 with the Interfaces shapes, and dialog registrations
  (`shell/dialog.rs`, `draft/dialog.rs`, `transform/dialog.rs`; group "modify", orders 24
  shell, 25 draft, 26 scale, 27 thicken, not pinned, no manipulator anchors). `solid.thicken`
  also registers a `ToolRegistration` (it is an `OpTarget` tool, so pattern/mirror can use it).
  `solid::common::tangent_chain_faces` (Interfaces: transitive, normals compared at the shared
  edge's two ends and middle) and the extra `tangent_blend_faces` (see Deviations). Extra
  public items: `Shell::plan` / `Draft::plan` with `BodyFaces` / `PlannedFace` (the faces passed
  to the kernel per body, picks first with their keys, for the UI-05 preview highlight),
  `shell::FACE_CHAIN_ANGLE` (1e-3 rad), `Scale::transform`, constructors `Shell::inside`,
  `Draft::one_side`, `Scale::{uniform, non_uniform}`, `Thicken::new_body`.
- **Behaviour.**
  - Shell: the bodies of the removed faces (`DropMissing`, grouped per body) plus `bodies`
    (hollowed, R-S04-8). Joins are sharp (`OffsetJoin::Intersection`). `Inside` / `Outside` are
    one `BrepKernel::shell` (−inside / +outside). `Both` moves every kept face out by `outside`
    with `offset_faces` (removed faces stay, neighbours re-intersected) and shells that body
    inward by `inside + outside`, so the opening stays on the original face and no coincident
    boolean is needed. Naming per the note: inner walls `ShellInner#0` from the offset face's
    name (`Topo*`), the rim `ShellRim#0` from the removed face (`Sel(key)` for picks), arc-join
    faces `ShellJoin#0` from their edge; the body's faces keep their names.
  - Draft: the neutral plane is any plane input (`resolve_plane_input`); pull = its normal,
    `flip` reverses it; a positive angle narrows the part along the pull (S02's convention).
    One side: one `draft` call with the picks. Two sides / symmetric: `split_faces` with
    SOL-02's `plane_face` over the body box (faces the plane misses stay whole), then the pieces
    on the pull side drafted by `angle` with the pull and the others by `angle2` (or `angle`)
    against it, so both halves narrow away from the parting plane; histories composed and the
    split order re-applied; offending faces of the later steps mapped back to the input
    (`error::remap_offending`). Names by history only (split faces `name + Split`).
  - Scale: `Shape::gtransformed` of `T(p) · S · T(−p)` about a point input (`point_of`), factors
    finite and > 0 (a negative factor is a mirror); bodies modified in place, names by the 1:1
    history.
  - Thicken: per body, the whole sheet when every face of a sheet body is picked, one face as
    itself (`sub_shape`), else a compound of the picked faces; their names are mapped from the
    body by TShape identity (`is_same`). `Side1` / `Side2` = `thicken(±t)`, `Center` = `offset`
    by −t/2 then `thicken(t)` (histories composed, the offset role dropped). Far faces
    `Offset#0`, side walls `ThickenSide#0` (both `Topo*`); then `apply_body_op` with the target.
  - `inputs()` list every body the features read (`Dependency::Body` once per body of a pick and
    per listed body, `Dependency::Entity` per face pick, the plane / point dependency, the
    thicken participants), so the SOL-02/08 cache-key gap doesn't apply. Picks are
    lineage-optional as SOL-07's (`fillet::lineage_optional`); thicken participants stay strict.
- **Done-when evidence** (`crates/amg-features/tests/solid_shell.rs` + `solid_shell/occt.rs`,
  18 tests, 13 of them with OCCT; 4 unit tests in the modules; goldens
  `tests/golden/solid/sol06_*.toml`, 14 files, rel 1e-9; every result BRepCheck-valid):
  1. `dw1_shelled_and_hollow_boxes_match_analytic_volumes`: 40 × 30 × 20 box, top removed,
     1 mm: inside 3784 (`abc − (a−2)(b−2)(c−1)`), outside 4224, both 8008 mm³; hollow (no face
     removed, `bodies`) inside 4848, outside 5568, both 10 416 mm³, 12 faces each; all within
     1e-9 relative (goldens `box_top_*`, `hollow_*`). Also both with 1 mm in / 2 mm out:
     `(a+4)(b+4)(c+2) − (a−2)(b−2)(c−1)`, opening still at z = 20.
  2. `dw2_*`: the box with its 4 top edges filleted (r 3, 10 faces): picking the top plans 5
     faces (top with key 1, then the 4 fillets); the shell has 14 faces (5 outer, 5 inner, 4 rim
     pieces), the only cylinders are the 4 rims, all named `ShellRim`, the top is open (golden
     `filleted_box_chain`). With `tangent_chain = false` the feature fails "a removed face is
     tangent to faces that stay. Turn on Tangent chain …" with exactly the 4 fillets
     highlighted.
  3. `dw3_*`: a plate with a boss and a concave 1 mm fillet at the boss base, shelled outward
     2 mm (bottom removed): `Health::Error` from the kernel's collapse check; the highlighted
     entities are faces that resolve to the concave fillet cylinder. 0.5 mm works.
  4. `dw4_*`: 4 sides of the box drafted 3° about XY: every side `asin(n·z)` = 3° within 1e-9
     rad, volume `abh − (a+b) t h² + 4t²h³/3` within 1e-9; symmetric about a construction plane
     at z = 10: 10 faces, upper pieces +3°, lower −3° (1e-9 rad), volume twice the half-height
     formula (1e-9); two sides 3° / 5° the sum of the two halves (1e-9); a flipped draft about
     z = 20 narrows downwards (goldens `draft_*`).
  5. `dw5_*`: uniform 2 → 8 × volume within 1e-12, bbox (80, 60, 40); sphere r 10 scaled
     (1, 2, 3) → `4/3 π·10·20·30` within 7.97e-11 relative, measured with
     `volume_adaptive(1e-14)` (the default `mass_props` quadrature gives 1.1e-9 on this
     rational B-spline; the sphere itself measures 6.5e-16). Also scale 0.5 about a picked
     vertex keeps it fixed; factors 0 and −1 fail.
  6. `dw6_*`: a bicubic Bézier sheet (40 × 40 mm, middle poles raised 2 mm, area
     1603.594 mm²) thickened 1 mm: valid single solids; side 1 +0.373 %, side 2 −0.373 %,
     centre 1.2e-7 of area × t (goldens `thicken_bspline_*`); the two sides' mean and the
     centred slab within 1e-5 (Steiner); 4 `ThickenSide` walls and one `Offset` face; the sheet
     is kept. Also a box top thickened 2 mm and joined: one 6-face body of `ab(c+2)`.
  7. `dw7_tnp_x3_*`: shell (top removed, 1 mm), 0.5 mm fillet on the inner floor edge
     (1, 15, 1); extrude height 20 → 30: `Exact`, centroid (1, 15, 1), length 28; 5
     `ShellInner` and 1 `ShellRim` names. `dw7_tnp_x6_*`: 4-side draft 3°, 2 mm fillet on the
     (0, 0) vertical edge; angle 3° → 5°: `Exact`, edge centroid on the 5° corner line.
  8. `benches/sol_shell.rs` (`budget/sol-shell-preview`): **not met**. Body: a 98-vertex star
     prism (radii 50 / 46, height 20; 100 faces, as SOL-05's bench), top removed, 0.3 mm
     inward; release profile on the shared dev machine (another worker building, 3.5–10 GB free
     RAM): preview median 369 ms over 25 runs (runs of 395–454 ms earlier; criterion
     [354, 372, 390] ms), full mode 390 ms. `AMG_STRICT_TIMING=1` asserts < 100 ms and fails.
     The bare `BrepKernel::shell` call alone takes 363 ms, so the kernel is the whole cost
     (naming, plan and resolution are within the run-to-run noise). Probes
     (`AMG_SOL06_PROBE=1`): the same body shelled outward 89 ms, hollowed inward 312 ms, arc
     join 465 ms, `offset` −0.3 mm 293 ms; a 120 × 120 × 10 plate with 94 holes (100 faces)
     933 ms. OCCT's `BRepOffset_MakeOffset` inward (gap and intersection handling,
     `BRepOffset_Inter3d`) dominates; meeting the budget needs kernel work (S02/S20: a faster
     offset path or caching for preview), not feature code.
  Data and dialog tests: the four kinds round-trip `read(build(defaults))` with and without a
  preselection (faces → shell / draft / thicken picks, bodies → shell / scale bodies), unique
  labels, inputs, JSON round trips, edge picks refused by `validate`; `tangent_chain_faces` is
  transitive (top + 4 fillets + 4 sides = 9 on the filleted box) and `tangent_blend_faces`
  stops at planes (5).
- **Deviations.**
  - Shell tangent chain grows through **curved faces only** (`tangent_blend_faces`): the fully
    transitive chain of the Interfaces helper also reaches the side walls the top fillets are
    tangent to and would leave only the bottom. `tangent_chain_faces` itself is as specified.
  - OCCT closes an opening on the removed faces' own surfaces: removing a fillet ring leaves 4
    rim pieces on the fillet cylinders (not a flat rim), so Done-when 2 counts 14 faces.
  - OCCT's `MakeThickSolid` returns the body **unchanged** (no error) when a removed planar face
    is tangent to fillets that stay. The feature detects a result without `ShellInner` faces
    and fails with the tangent neighbours highlighted (or a kernel error if there are none).
    Request for S02 (BREP-07, not blocking): make `shell` fail with `LocalOpFailed` naming those
    faces.
  - Draft `tangent_chain` only changes `plan` (OCCT always carries a draft on to tangent
    faces), as SOL-05's fillet flag; only the picks go to the kernel.
  - Done-when 5's ellipsoid volume is measured with adaptive integration (above).
  - Done-when 6 uses a flatter, larger sheet than BREP-07's 20 × 20 / 3 mm bump: on that one a
    one-sided slab differs from area × t by 2.2 % (the mean-curvature term), beyond 0.5 %.
  - The draft dialog edits `flip` with `FieldKind::FlipDirection`; the shell dialog's faces and
    bodies both have `min: 0` (either may be empty); no manipulator anchors yet.
- **Interface changes elsewhere.** None to shared crates or other lanes' code; only public
  `amg-brep` (`shell`, `offset`, `offset_faces`, `thicken`, `draft`, `split_faces`,
  `Shape::gtransformed`, `sub_shape`, `is_same`, `make_compound`, `eval_surface`,
  `project_point_on_face`, `edge_ends`), `amg-doc` and `amg-features::construct` APIs. No new
  dependency. Four new unpinned "modify" commands (Shell, Draft, Scale, Thicken): UI shell
  snapshots that list unpinned commands may change (amg-ui was not run in this WP; regenerate
  at merge).
- **Leftovers.** Done-when 8 (`budget/sol-shell-preview`, kernel-bound, above); the S02 request
  above (shell returning its input); shell per-face thickness
  (`ShellOpts::per_face`) has no field yet; draft by a parting line / split line; manipulator
  anchors (UI-06); thicken of a partial multi-face selection of a solid is a compound of loose
  faces (sew first if OCCT needs a shell); "New component" for thicken (SOL-24).

### 2026-11-26 - Owner: budget misses accepted (SOL-02, SOL-06)
- SOL-02 Done-when 6 (`budget/sol-extrude-cut` 121 ms vs 80 ms) and SOL-06 Done-when 8 (`budget/sol-shell-preview` 369 ms vs 100 ms) are kernel-bound (OCCT boolean and offset). The owner accepted both misses: the WPs are Done, and the budgets are tracked by S20 KH-20.
- The context-body cache-key gap (SOL-02 "All", SOL-08 target-less feature patterns) is fixed generically by S01 DOC-15.

### 2026-11-26 - SOL-09 implemented (lane A)
- **Landed.** `amg_features::solid::moves`: `solid.move` (`Move`, `MoveSpec::{Free, Translate,
  Rotate, PointToPoint}`) and `solid.align` (`Align`); `amg_features::solid::face_ops`:
  `solid.offset_face` (`OffsetFace`, R-S04-5), `solid.replace_face` (`ReplaceFace`) and
  `solid.delete_face` (`DeleteFace`), all `register_feature!` v1, with dialog registrations
  (`moves/dialog.rs`, `face_ops/dialog.rs`; group "modify": Move/Copy order 50 pinned with
  shortcut M, Align 51, Offset Face 53, Replace Face 54, Delete Face 55) and the press-pull
  `DispatchRegistration` `solid.press_pull` (order 10, pinned, shortcut Q; public
  `face_ops::press_pull`). Extra public items: `Move::{translate, rotate, copied, transform}`,
  `Align::{new, transform}`, `moves::IDENTITY_MATRIX`, `OffsetFace::new`, `ReplaceFace::new`,
  `DeleteFace::new`. The modules are named `moves` and `face_ops` (not `transform`) so they
  can't collide with SOL-06's scale module.
- **Behaviour.**
  - Move: bodies are followed through successors and deduplicated (`common::live_body`). The
    motion is `Shape::transformed` (shared TShapes, every index kept), so the body is
    `Modified` with its element map unchanged and every reference into it resolves `Exact`.
    `Free` is a row-major rigid matrix (translation in column 3; `validate` checks that it is
    finite and affine, compute refuses a scale, shear or reflection as "not rigid").
    `Translate` takes three lengths. `Rotate` takes an axis through `pattern::line_input`
    (edges, sketch lines, axes, axes of revolved faces and circles) and an angle.
    `PointToPoint` takes two points (vertex, sketch or construction point, or a circle, sphere
    or torus centre). `copy` makes `BodyId { self, i }` (`i` = position among the live selected
    bodies) as plain `Created` (not lineage), named `instanced(self, i)`; the sources stay.
  - Align: `from` and `to` resolve through CON-03 into a point, a directed line (straight
    edges, axes, circles and cylinder faces by their axis) or an outward plane (planar faces,
    origin and construction planes; a face's pivot is its bounding-box centre on the plane).
    Plane → plane turns `from` about its pivot by the shortest arc so the normals oppose
    (`flip`: agree), then shifts along the target normal only (no in-plane slide). Line → line
    turns the directions together (`flip`: reversed) and shifts onto the target line. A point
    goes to the nearest point of a line or plane, and a plane or line is moved through a target
    point. Plane ↔ line is refused. `angle` then turns about the target's normal or direction
    through the moved pivot (refused when neither element has a direction). Bodies as for Move.
  - Offset face: picks resolve with `DropMissing`, grouped per body; one `offset_faces` call per
    body with the same distance for every face (outward positive). A zero distance changes
    nothing and warns. Names come through the `Modified` history.
  - Replace face: `with` is a face (its untrimmed surface, `Shape::surface`) or any plane input
    (`resolve_plane_input`). Faces are replaced one `replace_face` call at a time, each later
    face found through the composed history. `tangent_chain` first grows the picks with the
    new crate-private `face_ops::tangent_faces` (neighbours across two-face edges whose outward
    normals agree within 1e-3 rad at both edge ends and the middle). The replaced face keeps its
    name (BREP-16 history).
  - Delete face: `heal` → `defeature` per body (neighbours keep their names, deleted faces get
    tombstones). Without heal (`face_ops::remove_faces`) the kept faces go into a compound
    (`make_compound`, shared TShapes, sub-shapes matched with `is_same`), which is sewn (`sew`,
    `make_solid: false`) into an open shell. The history (removed faces, and edges and vertices
    only they used, `Deleted`; the rest `Kept`) is composed with the sewing's. The body stays a
    `BodyGeom::Solid` holding a shell (a surface body).
  - Press-pull: a selection of only faces → `solid.offset_face`, only edges → `solid.fillet`,
    only profiles → `solid.extrude`; an empty, mixed or other selection disables it (`None`).
  - `inputs()` lists every body read (`Dependency::Body` per moved or aligned body, per body of
    a face pick, and the body of a `with` face) plus `Dependency::Entity` / `Construction` for
    every reference. Body and B-rep entity inputs are lineage-optional (the SOL-07 rule).
- **Done-when evidence** (`crates/amg-features/tests/solid_moves.rs` + `solid_moves/occt.rs`,
  16 tests, 12 of them with OCCT; 8 unit tests in the modules; goldens
  `tests/golden/solid/sol09_*.toml`, 12 files, rel 1e-9 (delete-face cases 1e-6); every solid
  result BRepCheck-valid):
  1. `dw1_a_moved_body_keeps_names_and_a_fillet_ref_resolves_exact`: a translate (30, 5, 0)
     inserted between a 20 × 10 × 10 box and a 2 mm fillet. The fillet ref resolves `Exact` in
     the same body, edge centroid (40, 5, 10) within 1e-9, volume unchanged (1e-9). Editing the
     move into a 90° rotation about Z keeps it `Exact` (centroid (0, 10, 10)); golden
     `move_rotate_filleted`. `dw1_a_copy_is_a_new_body_named_instanced`: the copy is
     `BodyId { move, 0 }`; its naming equals the source's `instanced_names(move, 0)` (every face
     name ends in `Inst { move, 0 }`); the source keeps its names; `successors(source)` is empty.
     A fillet picked on the copy resolves `Exact` in the copy (also after the copy distance goes
     30 → 50 mm), and the source stays 2000 mm³ (golden `copy_translate`). Also: a free matrix
     (90° about X + 5 mm) places the box exactly (golden `move_free`), a scale matrix fails "not
     rigid", and point to point moves vertex (10, 10, 10) onto (20, 0, 0).
  2. `dw2_align_face_to_face_makes_the_faces_coplanar`: a cube's +X face onto another box's top
     (z = 5), plain, flipped and with 30°. Every vertex of the aligned face is at z = 5 within
     1e-9 mm, its normal is −Z (flip: +Z) within 1e-12, and the cube sits on (flip: under) the
     face; golden `align_face_to_face`. Also: a top face onto the XY plane, a vertical edge onto
     the Z axis, and a plane onto an axis refused.
  3. `dw3_offset_of_a_box_top_and_a_cylinder_face`: box top +2 mm gives z max 12 within 1e-9,
     2400 mm³ and 6 faces (golden `offset_box_top`); a downstream fillet on the top front edge
     stays `Exact` (now at z 12); −3 mm gives 7 mm and 1400 mm³. Cylinder r 5 × 10, lateral
     face +1 mm: the cylinder surface's radius is 6 within 1e-9 and the volume 360π within 1e-9
     (golden `offset_cylinder`).
  4. `dw4_replace_face_onto_an_offset_plane_matches_the_analytic_volume`: the top of a
     20 × 10 × 10 box onto a construction plane XY + 15 → 3000 mm³ and XY + 4 → 800 mm³ (1e-9,
     6 faces, goldens `replace_up` / `replace_down`). A downstream offset of the top face, made
     before the replace was inserted, still resolves `Exact`. The surface of another body's face
     (z = 12) gives 2400 mm³. With tangent chain, a split top (two coplanar halves) is replaced
     whole: 3000 mm³ (golden `replace_tangent_chain`).
  5. `dw5_deleting_a_fillet_face_with_heal_restores_the_box`: 2 mm fillet (1982.83 mm³), blend
     deleted with heal → 2000 mm³ within 1e-6, 6 faces (golden `delete_fillet_heal`).
     `dw5_deleting_without_heal_leaves_an_open_body_with_free_edges`: the same blend removed →
     6 faces, no solid, exactly 4 free edges (two tangent lines, two quarter arcs), area =
     before − 20π within 1e-6 (golden `delete_fillet_remove`). A box without its top → 5 faces,
     4 free edges, 800 mm² (golden `delete_top_remove`); a later removal of a side face still
     resolves `Exact` (6 free edges). `a_reference_to_a_deleted_face_is_not_found_with_the_tombstone`:
     a ref to the healed-away blend fails `NotFound { removed_by: Some(delete) }`.
  6. `dw6_press_pull_dispatches_face_edge_and_profile` (every build) and
     `dw6_press_pull_on_real_picks_opens_the_right_dialogs` (OCCT: the dispatched dialogs build
     from the real picks and compute `Ok`).
  Dialog tests: the five registrations round-trip `read(build(defaults))` for empty, body and
  face preselections; labels are unique and option labels differ from field labels; every move
  type and align target round-trips; a free move keeps its matrix on edit.
- **Deviations.**
  - `Align::from` is `Option<RefInput>` (Interfaces updated), as SOL-07 did for
    `Combine::target`: the dialog must build with nothing picked; `None` fails in compute.
  - `MoveSpec::Free` is documented as row-major (translation in column 3; Interfaces updated).
  - The kernel-calls table lists `heal` for SOL-09, but it is unused: delete without heal needs
    no healing (compound + `sew`), and delete with heal is `defeature`.
  - Replace or offset of a face tangent to a fillet blend fails in the kernel ("offset_faces
    failed on 0 sub-shape(s)": BRepOffset with intersection join can't move a face whose tangent
    neighbour is a blend, nor offset the blend itself outwards). The tangent-chain test
    therefore uses two coplanar halves. This is a BREP-16 / S20 robustness item.
  - `tangent_faces` is crate-private in `face_ops`. SOL-06 may add the Interfaces'
    `common::tangent_chain_faces`; switch to it then. `moves::rotation_about` and
    `matrix_transform` are crate-private too. SOL-06's scale code was not on this branch, so
    nothing is shared with it.
  - No manipulator anchors yet (`anchors` is empty): the free-move triad and the distance and
    angle arrows are UI-06. The dialog can't edit a free matrix; it keeps the stored one.
- **Interface changes elsewhere.** None to shared crates or other lanes' code. Only public
  `amg-brep` (`Shape::transformed`, `offset_faces`, `replace_face`, `defeature`,
  `make_compound`, `sew`, `edge_ends`, `tessellate_edge`, `project_point_on_face`,
  `eval_surface`), `amg-doc` and `amg-features::construct` APIs are used. No new dependency.
  Five new dialog registrations and a dispatch add commands to the Solid "modify" group, two of
  them pinned (Move/Copy, Press Pull), so the UI shell snapshots
  (`crates/amg-ui/tests/snapshots/shell_*.png`) will likely change (amg-ui was not run in this
  WP; regenerate at merge).
- **Leftovers.** Kernel robustness of offset and replace next to blends (S02/S20); manipulator
  anchors and the free-move triad (UI-06); per-face distances for offset face (the kernel takes
  them, the dialog has one distance); moving faces (Fusion's Move on faces) is not in the
  Interfaces; consolidating `tangent_faces` with SOL-06's `tangent_chain_faces`.

### 2026-11-28 - DOC-15 closes the context-body cache-key gap (lane E)
- `Extrude` with an "All" extent, and `Pattern` / `Mirror` over features (with or without
  `target`), declare `Feature::context_reads() = Some(ContextBodies::Context)` (S01 DOC-15), so
  an upstream edit of a body in their component recomputes them. This resolves the first
  deviation of the SOL-08 entry (2026-11-26). Compute code is unchanged. Tests:
  `crates/amg-features/tests/solid_context_reads.rs`.
- A new feature that reads `RecomputeCtx::before()` bodies it doesn't list in `inputs()` must
  declare them the same way.
- Leftover: a pattern whose seed lives in another component (explicit `target` only) does not
  cover bodies that seed reads in its own component.

### 2026-11-28 - SOL-23 implemented (lane C)
- **Landed.** `amg_features::solid::pattern` extended (SOL-08 module, `solid.pattern` stays v1;
  data shapes unchanged, as in the Interfaces):
  - `pattern::path` (public; `PathChain`): `PatternKind::Path` resolves each path ref through
    CON-03 (`resolve_input` + `construct::curves::curve_of`), chains the curves end to end in
    order (reversing a curve where needed; ends meet within 1e-4 mm, else `Invalid { path }`),
    and places instance `k` at arc length `s_0 ± k·step` (`s_0 = start·L`, `start` ∈ [0, 1];
    `step` = spacing or extent/(count − 1); `−` when `flip`). `count` includes the seed (k = 0);
    instance numbers are positions (as circular). A closed path wraps around; on an open path,
    positions beyond the ends are dropped with a warning and their numbers stay reserved.
    `Identical` orientation translates by `C(s_k) − C(s_0)`; `PathDirection` maps the frame at
    `s_0` onto the frame at `s_k`, frames from `construct::math::plane_along_path` (normal =
    tangent, x = principal normal). Works for body and feature patterns.
  - `pattern::faces`: `PatternObjects::Faces` — the picked faces must belong to one solid and
    their boundary edges must all border one planar, unpicked face (the support; coplanar
    faces accepted). The tool is the picked faces (`Shape::sub_shape`) sewn (`sew`,
    `make_solid`) with a cap on the support plane (`make_face`, `FaceBounds::Loops` of the
    boundary edge curves, largest loop first). Faces reaching out along the support's outward
    normal make a boss (`Join` with the body), faces reaching into it a pocket (`Cut`); an
    explicit `target` overrides. Tool names `PatternFace#j` (source: the picked face's name)
    and `PatternCap#0`, then `instanced(self, k)`; one `apply_body_op` for all instances.
  - `pattern::adjust`: `ComputeType::Adjust` for feature patterns rebuilds every seed per
    instance in a sub-context whose `before` is a copy of the state just before the pattern
    with the seeds' sketches (`Dependency::Sketch` of the seed's `inputs()`) moved by the
    instance transform (`SketchGeom::plane`); everything else (extent targets, "All" bodies,
    start planes) stays, so extents are recomputed per instance. Tools named
    `instanced(self, k)`, one body operation, targets must agree across instances.
  - `seed_tools` split into `seed_tool_in(ctx, before, id)` (shared by identical and adjust).
  - Dialog (`pattern/dialog.rs`, pattern entry only): pattern type "Path" with fields `path`
    (edges/sketch curves), `path_count`, `path_spacing_type`, `path_distance`, `path_start`,
    `path_orientation`, `path_flip`; object type "Faces" with a `faces` selection (pattern
    only, the mirror dialog is unchanged); `compute` (Identical/Adjust, shown for features;
    `build` now reads it instead of keeping the old value). `read` returns values for path
    patterns now.
- **Done-when evidence** (`crates/amg-features/tests/solid_pattern_sol23.rs` +
  `solid_pattern_sol23/occt.rs`, 12 tests, 9 with OCCT; 4 unit tests in `path.rs`/`adjust.rs`;
  goldens `tests/golden/solid/sol23_*.toml`, 4 files, rel 1e-9; results BRepCheck-valid):
  1. `dw1_eight_instances_along_a_spline_follow_the_curve_frames`: 8 instances (seed + 7) of a
     4 mm block along a cubic sketch spline (6 poles), start 0.1, spacing 0.1·L, path direction:
     every instance transform maps the reference frame at `s_0` onto the reference frame at
     `s_k` (computed independently with `resolve_in` + `curve_of` + `path_param` +
     `plane_along_path`) within 1e-9 (worst origin deviation 1.8e-15 mm; axes within 1e-9);
     each copy's centroid within 1e-9 of the mapped seed centroid (worst 1.0e-16 mm); volume
     64 mm³ (1e-12). Identical orientation gives pure translations to `C(s_k)`. Also extent
     (last instance on the path end), flip from the end with two positions beyond the start
     (dropped with a warning), a disconnected path and start 1.5 as clean errors.
  2. `dw2_face_pattern_of_a_boss_*`: the 6 faces (5 sides + top) of a 5 mm pentagon boss on a
     120×60×10 plate, 3 along X at 35 mm: 76 440 mm³ = 72 000 + 3·296·5 (rel 3.8e-16), 24
     faces, one solid. `dw2_face_pattern_of_a_pocket_*`: the 6 faces of a 3 mm pentagon pocket
     cut up from the plate's bottom: 69 336 mm³ = 72 000 − 3·296·3 (rel 2.1e-16). Faces of a
     whole body or without one planar support fail with clear messages.
  3. `dw3_adjust_recomputes_a_to_object_extent_per_instance`: a 10×20 extrude to the bottom of
     a box tilted 20°, patterned 4 along X at 12 mm with adjust: mean heights
     32.10660 / 36.47424 / 40.84189 mm = 15 + tan 20°·(x0 + 35), worst deviation 7.1e-15 mm
     (limit 1e-6); each top at the slope height at its far edge within 1e-6. The same
     pattern with identical compute keeps the seed's height. A planar-face-profile seed with
     adjust fails ("… has none; use identical compute"); adjust along a straight path with
     an "All" hole seed matches the analytic plate volume (1e-9).
- **Gates.** `cargo fmt --all --check`; `cargo clippy -p amg-features --all-targets -D warnings`
  default and `--features occt`; `cargo nextest run -p amg-features` default (357 passed) and
  `--features occt` (566 passed), `-p amg-doc`. Existing tests unchanged.
- **Deviations.**
  - The path chain uses the curves in the given order (no automatic sorting of an unordered
    pick); Frenet frames flip at inflection points and are arbitrary (but deterministic) on
    straight stretches, as `plane_along_path` defines them.
  - Adjust moves only sketches; a seed without one (planar-face profile) is refused rather
    than moving that body. Sketch entities used as extent targets of the seed move too.
  - Face patterns need a planar support (Done-when scope); bosses/pockets on curved faces and
    faces spanning several supports are refused.
- **Interface changes elsewhere.** None: only public `amg-brep` (`sew`, `make_face`,
  `Shape::{sub_shape, curve, edge_faces, …}`, `tessellate_edge`) and `amg-doc`
  (`Evaluated::set_sketch`, `RecomputeCtx::new`) APIs; no new dependency. `context_reads`
  unchanged (feature patterns, identical or adjust, still declare `ContextBodies::Context`;
  face patterns list their faces, whose body is the participant). The pattern dialog gains
  fields (UI shell snapshots that render the pattern dialog would change; none found in
  `amg-ui`).
- **Leftovers.** Manipulator anchors for the path distance (UI-06); a viewport pick for the
  path chain order; face patterns on curved supports; adjust for face-profile seeds.

### 2026-11-28 - SOL-04 implemented (lane C)
- **Landed.** `amg_features::solid::primitive`: `PrimitiveFrame`, `BoxPrim` (`solid.box`),
  `CylinderPrim` (`solid.cylinder`), `SpherePrim` (`solid.sphere`) and `TorusPrim`
  (`solid.torus`) with the Interfaces' fields, all `register_feature!` v1 + `register_tool!`
  (so each can be a pattern/mirror seed), on `make_box`/`make_cylinder`/`make_sphere`/
  `make_torus` and `apply_body_op`. Dialog registrations in `primitive/dialog.rs` (plane =
  XY/YZ/XZ or "Selected plane" with a construction plane or planar face; Offset X/Y; Rotation;
  one length field per size; Centered for the box; Operation; Objects; group "create", orders
  40-43, not pinned). A preselected face or construction plane becomes the plane, preselected
  bodies the participants. Extra public items: `PrimitiveFrame::{on, xy, resolve}` and a `new`
  constructor per feature.
- **Behaviour.** The plane resolves through CON-03 `resolve_plane_input` (a face gives its
  outward normal); `u`, `v` are offsets along that plane's axes from its origin and `angle`
  turns the frame counter-clockwise about the normal. Box: `size` along frame x, y, normal
  with a corner at the frame origin; `centered` centres the footprint (x, y) only. Cylinder:
  base centre at the origin. Sphere and torus: centred at the origin, torus axis = normal,
  major > minor. Box height and cylinder height may be negative (below the plane, so a cut on
  a face makes a pocket); the other sizes must exceed the linear tolerance. Bad sizes fail
  `InvalidValue` naming the field. Names (naming note "Primitives"): `Gen { self, role, from:
  None }` with `XMin#0 … ZMax#0` by outward normal in the box frame (ZMin is the lower z in
  that frame, so a negative height puts `ZMax#0` on the plane); cylinder `Lateral#0`,
  `StartCap#0` (on the placement plane, also for a negative height), `EndCap#0`; sphere and
  torus `Surface#0`. `inputs()`: the plane (`Dependency::Construction` or `Entity`) and the
  participants.
- **Done-when evidence** (`crates/amg-features/tests/solid_primitive.rs` +
  `solid_primitive/occt.rs`, 20 tests with OCCT, 6 without; goldens
  `tests/golden/solid/sol04_*.toml`, 6 files, rel 1e-9; solids BRepCheck-valid):
  1. `dw1_*`, volume and area within 1e-9 relative of the analytic value: box 10×20×30
     6000 / 2200; cylinder r5 h10 250π / 150π; sphere r5 500π/3 / 100π; torus R10 r2
     80π² / 80π²; a 10 mm box joined onto a 40×40×10 plate 17000 / 5200, 11 faces; a
     10×10×4 pocket cut from it 15600 / 4960, 11 faces.
  2. `dw2_a_box_on_a_planar_face_follows_an_upstream_height_edit`: a 4×6×10 box on the top
     face of a plate; extrude height 20 → 80 → 12, the centroid is (unchanged x, y, h + 5)
     within 1e-9 and the face reference resolves `Exact`.
  3. `dw3_editing_a_box_size_keeps_the_face_names`: the six faces carry exactly the six role
     names; references to all six resolve `Exact` to the matching side after two size edits,
     and a downstream fillet edge stays `Exact`. `dw3_round_primitives_*` checks the other
     kinds' names.
  4. `dw4_every_primitive_dialog_*` and `dw4_anchors_*`: each kind's size fields (and only
     those) have a `ManipKind::Distance` manipulator, and `anchors` returns one anchor per
     size field, checked on an offset, rotated construction plane (box, centred box,
     cylinder, sphere, torus) and, in `dw2`, on a face.
- **Deviations.**
  - Anchors resolve the plane against the final evaluated state with the root component as
    context (`construct::resolve::resolve_in`; the registration's `anchors` gets no component
    path), so a feature in a placed component shows them in component coordinates, and a
    reference that no longer resolves there gives none. No anchors for the offsets or the
    rotation.
  - On a planar face, `u`/`v` are measured from the origin of the plane CON-03 returns (the
    face's surface origin). It is stable under the height edit tested here; a kernel result
    that re-parameterises the surface would shift the primitive in the plane.
  - No benchmark: the vision document sets no primitive budget.
- **Interface changes elsewhere.** None: only public `amg-brep`, `amg-doc` and
  `amg-features::construct` APIs, plus existing crate-private dialog helpers of lane-A solid
  modules (unchanged). No new dependency. amg-ui was not run; the four registrations are not
  pinned, so the shell snapshots are not expected to change.
- **Leftovers.** UI-06 manipulators for offsets and rotation; component-aware anchors; coil
  and pipe (SOL-19) reuse `PrimitiveFrame`.

### 2026-11-28 - SOL-24 implemented (lane C)
- **Landed.**
  - `amg_features::solid::component` (new, public): component operations are **transaction
    builders**, not features (components and occurrences are authored state, S01 §6; same
    pattern as S06 ASM-09's builders). Each returns the commands of one undo entry, checked on
    a copy of the design. `new_component_commands` (`NewComponent` at the identity in the
    active component + `AddFeature` with the new component as context; name made unique,
    `"Component"`, `"Component1"`, …), `pattern_occurrences` / `occurrence_pattern_transforms`
    (one `AddOccurrence` of the same component per source and instance, at `T_k · L`; `T_k`
    from the same layout code as body/feature patterns, `Pattern::instances` in a
    `RecomputeCtx::new` over the latest `Evaluated`; seed and suppressed instances left out;
    sources must be placed directly in the active component), `mirror_occurrences` (one
    `AddOccurrence` at `M · L`, `M = reflection(plane)`, determinant −1; the component is
    shared, not copied), `ComponentOpError`, `unique_component_name`, `reflection`.
  - `amg_features::dialog::new_feature_commands` + `CommitError`: commits a new feature from
    dialog values: `AddFeature`, or `new_component_commands` when `reg.new_component` returns a
    name. `solid.extrude` and `solid.revolve` register `new_component`; their "Operation" choice
    gains "New component" (id `new_component`, built as `BodyOp::NewBody`, "Objects" hidden).
  - Cross-component participants in `apply_body_op` (§3): a participant of a component placed
    exactly once below the feature's component is accepted; the tool is moved into that
    component's space (`Shape::transformed`, the product of the captured local transforms on
    the occurrence chain, `RecomputeCtx::occurrence_transform`). Cut / intersect per
    participant; a join fuses touched participants of one component (else `MixedComponents`)
    and tool-only solids go back to the feature's component. New `SolidError` variants
    `AmbiguousPlacement`, `MirroredPlacement`, `MixedComponents`. `live_body` (combine, split,
    moves) is unchanged: those still require the context component.
  - `solid.pattern` / `solid.mirror` stored with `PatternObjects::Occurrences` now fail with a
    clear `InvalidValue` pointing at the builders (was `NotYet`).
- **Done-when evidence** (`crates/amg-features/tests/solid_component.rs` +
  `solid_component/occt.rs`, 11 tests, 5 with OCCT; 2 unit tests in `component.rs`; goldens
  `tests/golden/solid/sol24_*.toml`, 2 files, rel 1e-9; results BRepCheck-valid):
  1. `dw1_extrude_with_new_component_commits_one_component_in_one_undo_entry` and
     `occt::dw1_new_component_extrude_*`: the extrude dialog with "New component" on a 10×20
     rectangle (default 10 mm) gives 2 commands; committed as one transaction: undo stack +1,
     components +1 (named `Component`), the feature's context is the new component, exactly one
     new body, in that component, volume 2000.0000000000005 mm³ (rel 1e-9), bbox (0,0,0)–
     (10,20,10) (identity placement). One undo removes component, feature and body. Also: the
     option exists in both dialogs and hides "Objects"; `new_component` is `None` for other
     operations; a second "New component" is named `Component1`; "New body" stays one
     `AddFeature`.
  2. `dw2_circular_pattern_of_an_occurrence_creates_six_occurrences`: full circular pattern of 6
     about Z of an occurrence at `T(40,0,5)·Rz(15°)`: 5 `AddOccurrence` in one undo entry, 6
     occurrences of the component, each local and evaluated world transform equal to
     `Rz(k·60°)·L` (worst element deviation 3.2e-14, limit 1e-12); one undo leaves 1.
     `dw2_mirror_creates_a_mirrored_occurrence`: mirror about YZ: one occurrence at
     `diag(−1,1,1)·L` (deviation 0), determinant −1, same component. With OCCT
     (`occt::dw2_pattern_and_mirror_*`): a 10×10×4 body in the component seen through all 7
     occurrences (seed, 5 instances, XZ mirror) sits at the expected world centres (worst
     4.3e-14 mm) and the design still has one body. Also a 3×2 rectangular pattern with one
     suppressed instance (4 new occurrences at `(20 i, 15 j)`), an empty layout giving no
     commands, and clean errors for occurrences outside the active component, empty or
     non-occurrence selections, missing occurrences, a count of 2.5, and a stored component
     pattern feature.
  3. `occt::dw3_cut_in_assembly_context_*`: a 40×40×10 box in sub-component "Sub" placed at
     `T(50,20,5)·Rz(90°)`; a root extrude cut (10×10, 30 mm) with the Sub body as participant:
     15 000 mm³ (rel 1e-9), 10 faces, body still in Sub, centroid in Sub's space
     (19.3333, 20, 5) within 4.0e-15 mm (hole at local (30, 20)); golden
     `sol24_cut_sub_component`; the cut is one undo entry and one undo restores 16 000 mm³.
     Moving the occurrence +5 mm along world X recomputes the cut (hole now at local (30, 25),
     centroid y 19.6667, exact). `occt::dw3_a_slot_*`: a slot across the box splits it; both
     7200 mm³ pieces stay in Sub (`successors`, golden `sol24_split_sub_component_piece1`).
     `occt::dw3_join_and_errors_*`: a root join boss fused into the Sub body (18 000 mm³, still
     in Sub); a second placement of Sub gives `AmbiguousPlacement` (2), undo heals it; a body of
     a sibling component gives `OtherComponent`.
- **Gates.** `cargo fmt --all --check`; `cargo clippy -p amg-features --all-targets -D warnings`
  default and `--features occt`; `cargo clippy -p amg-doc --all-targets -D warnings`;
  `cargo nextest run -p amg-features` default (369 passed) and `--features occt` (585 passed),
  `-p amg-doc` (279 passed).
- **Deviations.**
  - Component patterns and mirrors are not timeline features (no `solid.pattern` node is
    stored): editing a count later means deleting / adding occurrences. A parametric component
    pattern would need features that create occurrences in recompute (S01 change, not
    requested here). `PatternObjects::Occurrences` stays in the data shape as the builders'
    input.
  - "New component" is offered on extrude and revolve only (not thicken, combine or the
    primitives SOL-04 adds in parallel); editing such a feature reads back as "New body" (the
    component is authored state, as decided 2026-11-08).
  - One existing assertion changed: `solid_extrude.rs::dw7_*` checked `new_component.is_none()`
    "until SOL-24"; it now checks `is_some()`.
  - Join in an assembly context needs every touched participant in one component; cut and
    intersect take participants of several components. Participants seen through a mirrored
    occurrence are refused (a reflected tool would need `mirrored`, not a located copy).
- **Interface changes elsewhere.** S01 (`amg-doc/src/recompute.rs`, recorded in S01 Interface
  changes 2026-11-28): cache keys of features reading bodies of other components cover the
  occurrence placements; `CreatedFrom` pieces stay in their parent body's component. S11
  (recorded 2026-11-28): `dialog::new_feature_commands` for UI-05; requests for UI-05 to commit
  through it and for a selectable occurrence `EntityRef`. No `amg-ui` change, no new dependency.
  `context_reads` unchanged: cross-component participants are listed in `inputs()` (the
  placement part is the S01 change). The extrude and revolve "Operation" dropdowns have a fifth
  option, so a UI snapshot that renders an open operation dropdown would change (none found).
- **Leftovers.** UI-05: commit through `new_feature_commands`; an occurrence pick so the pattern
  and mirror dialogs can offer components (S11 request); "New component" for thicken / combine
  / primitives; parametric component patterns (S01); joins across components.

### 2026-11-28 - SOL-18 thin extrude and thin revolve (lane C)
- **Landed.** `thin` on `solid.extrude` and `solid.revolve` (was `NotYet`).
  - New `solid::extrude::thin` (crate-private, used by revolve too): the walls as
    `ProfileFace`s with the new source `ProfileSource::Wall(Wall { cap, edges, refs })` (new
    public types `Wall`, `WallEdge`, `WallBoundary`). Everything after the profile (starts,
    directions, extents, taper, to object, body operations, pattern tools) is the existing
    sweep code.
  - Selection: a sketch region gives one closed wall per loop (outer and holes); sketch curves
    (`EntityRef::SketchCurve`) are joined by end points within 1e-6 mm into open or closed
    chains; more than two curves at a point is an error; curves that only cross are separate
    chains. All walls of the feature are fused into one tool. Planar-face profiles are refused.
  - Orientation: closed chains run counter-clockwise about the sketch normal; an open chain
    starts at its end on the end curve with the lower entity id. `Side1` widens to the chain's
    left (into a closed chain), `Side2` to the right, `Center` half each. `flip` reverses the
    sweep only.
  - Naming: `ThinInner#side` (left boundary) and `ThinOuter#side` (right) from
    `SketchCurve`; `ThinEnd#(2*side + end)` from the `SketchPoint` at that chain end (`end` 0 =
    start), so side 0 has `ThinEnd#0/1` and side 1 `#2/#3`; caps `StartCap#side` /
    `EndCap#side` from `Profile { sketch, chain curve ids }` (for a region's outer loop this
    equals `Region(p)`). No name depends on thickness, side mode or pick order.
  - Dialogs (schema only): both gain "Thin", "Wall thickness" and "Wall side" (the last two
    hidden while off); "Profiles" also accepts sketch curves, and curves without Thin are a
    field error. The extrude defaults turn Thin on when only sketch curves are preselected; the
    revolve keeps taking a preselected curve as the axis. SOL-24's "New component" is
    unchanged.
  - `amg-brep`: R-S04-3 `make_thin_face` (S02 Interface changes 2026-11-28).
- **Done-when evidence** (`crates/amg-features/tests/solid_thin.rs` + `solid_thin/occt.rs`,
  18 tests, 14 with OCCT; 5 unit tests in `thin.rs`; `crates/amg-brep/tests/thin.rs`, 7 tests;
  23 goldens `tests/golden/solid/sol18_*.toml`, rel 1e-9; t 2 mm, h 10 mm):
  1. Line 10 + tangent quarter arc r 5 (L = 10 + 5π/2): centre volume = L·t·h = 357.079632679
     (rel 3.2e-16). A side mode moves the mid line t/2 off the chain, so its length is
     L ∓ (π/2)(t/2): side 1 325.663706144 (rel 1.8e-16), side 2 388.495559215 (rel 0). With no
     net turn L·t·h holds literally in every mode: the line + two opposite quarter arcs
     (514.159265359, rel ≤ 2.3e-16) and a single tilted line (260, rel ≤ 2.2e-16).
  2. 20 × 10 rectangle (region and four curves): 1040 / 1360 / 1200 mm³ for side 1 / side 2 /
     centre (rel ≤ 3.4e-16), 10 faces. Also circles, a region with a hole and two regions
     sharing an edge.
  3. Line + tangent arc in XZ revolved about Z, 90° and 360°, each side mode, against the
     closed-form first moment: rel ≤ 1.2e-15.
  4. Thickness and side edits (4 per case) keep every face, edge and vertex name, and every
     reference taken before resolves `Exact` (open extrude 50, closed extrude 50, open revolve
     38 references; also spline and ellipse walls and a downstream fillet).
- **Deviations.**
  - Done-when 1 as written ("volume L·t·h in each side mode") is not true for a chain with a
    net turn in a side mode; tested as above.
  - Existing assertions that expected `NotYet` for thin now expect "thickness must be positive"
    (`solid_extrude.rs`, renamed `a_thin_extrude_needs_a_positive_thickness`;
    `solid_revolve/occt.rs`).
  - `make_thin_face` returns `ThinFace` (a `FaceBuild` plus the left edges), not a bare
    `FaceBuild`: the feature cannot name the two boundaries otherwise.
- **Gates.** `cargo fmt --all --check`; `cargo clippy --all-targets -D warnings` for
  `amg-features` and `amg-brep` (default and `--features occt`) and `amg-doc`;
  `cargo nextest run` for `amg-features` (default and occt), `amg-brep` (default and occt) and
  `amg-doc` (counts in the WP report).
- **Interface changes elsewhere.** S02 (`amg-brep`, `amg-occt-sys`, lane A), additive. No
  `amg-ui`, `amg-doc` or dependency change. No new toolbar entry, so no new shell snapshot
  change is expected; the Extrude and Revolve dialogs show one more checkbox ("Thin"), so a
  snapshot of an open dialog would change (amg-ui was not run).
- **Leftovers.**
  - Kernel `mass_props` (BREP-09, lane A) integrates solids with free-form faces poorly: the
    closed 15 × 9 ellipse wall reads 740.13 mm³ for a true 765.81 mm³ (3.4 %), while its cap
    areas (rel 3e-9) and a fine mesh (rel 4e-7) are right; `Shape::volume` reads 765.34. A
    plain extrude between two analytic ellipses is exact. The value is the same with exact
    offset curves and with the B-splines.
  - `BRepOffsetAPI_MakeOffset` fails cleanly on a very acute outer corner (5.7° interior; 15°
    works) and on walls that close or touch themselves (no partial walls are built).
  - Thin walls from planar-face profiles; a thickness manipulator and distance anchors for
    curve selections (UI-06); picking priority between sketch curves and regions (UI-05, the
    "Profiles" filter now includes curves).

### 2026-11-28 - Note from S20 KH-20 (lane A): the SOL-02 / SOL-06 budgets
- No `amg-features` change; the budget benches ran as they are. Measured under load (another
  worker building), with the same binary and the fast paths off for "before".
  - `budget/sol-extrude-cut` 121.7 → 104.8 ms median (criterion 112.9 → 99.8 ms), budget
    80 ms. The kernel's `unify_same_domain` (SOL-01 `simplify`) now skips the algorithm when
    nothing can merge (22 → 11 ms), and the boolean's inverted check runs once per body. The
    OCCT boolean alone is 84–88 ms.
  - `budget/sol-shell-preview` unchanged at ~312–336 ms (budget 100 ms):
    `BRepOffset_Inter3d::ContextIntByInt` / `ConnexIntByInt` take ~300 ms and need a change
    in OCCT itself.

  Both budgets stay open with S20 KH-20 (details in its log and in
  `docs/notes/kernel-metrics.md`).

### 2026-11-28 - SOL-29 Fusion-parity harness and recompute budget (lane C)
- **Landed** (tests and a bench of `amg-features` only; no product code, no dependency, no
  change in another lane's code).
  - `tests/solid_fusion.rs` + `tests/solid_fusion/`: every `<name>.step`/`.stp` directly in
    `$AMG_TESTDATA_DIR/fusion/` is rebuilt by the Rust script of the same name (`designs.rs`)
    and compared: same solid count, volume and area within 1e-4 relative, bbox within 1e-3 mm.
    Above 1e-6 mm sub-shape tolerance the IO-06 rule widens the volume bound to
    area x tolerance and the bbox bound to the tolerance. A script can be `Pending(reason)` or
    carry an `explained` reason for an accepted difference. Missing folder, unset variable or
    a build without `occt`: skip. A STEP without a script, a script without a STEP and an LFS
    pointer are listed, and fail only with `AMG_REQUIRE_TESTDATA=1`. Folder layout and script
    format: `tests/solid_fusion/README.md`.
  - `tests/solid_recompute/part.rs`: the 50-feature part (20 sketches, 20 extrudes incl.
    cuts, 4 fillets, 3 chamfers, 1 shell, 2 feature patterns; one body, 150 faces). The first
    sketch carries a driving width dimension. `tests/solid_recompute_50.rs` checks health,
    validity, width and volume across three edits; `benches/sol_recompute.rs` is
    `budget/sol-recompute-50`.
- **Done-when evidence.**
  1. No owner design is supplied (`$AMG_TESTDATA_DIR/fusion/` does not exist), so the owner
     test skips and `DESIGNS` is empty. The self-made bracket (STEP written by our AP242
     exporter into a temp folder) matches: volume 7.8e-15 rel, area 2.5e-15 rel, bbox
     2.5e-29 mm, and its volume equals the analytic value within 1e-9. A 0.01 mm taller
     script fails on bbox, a 0.05 mm wider bore on volume and area; a failing feature and an
     unreadable file fail.
  2. **Budget missed.** Ryzen 7 5700X3D, shared with other builds, never idle. Lowest 15-edit
     median 665.6 ms (min 654.7, max 683.7); other runs 711.5 ms and 836.2 ms, and
     1.86-2.02 s at 100 % CPU load. 32 of 50 features recompute (the 18 sketches on origin
     planes stay cached) and their computes are almost the whole time (694.9 of 711.5 ms).
     5 slowest in that run: pin pattern 131.0 ms (18.9 %), pin 108.4 (15.6 %), rim notch
     105.0 (15.1 %), vent pattern 35.4 (5.1 %), rib 4 27.1 (3.9 %); the top three were the
     same in every table read. Asserted only with `AMG_STRICT_TIMING=1` (fails there).
- **Deviations.**
  - `solid.hole` (SOL-12) does not exist: the part's holes are circle cut-extrudes.
  - No owner design was rebuilt, so the Fusion checks other WPs left for SOL-29 (join with
    nothing, a severing combine cut, to-object on curved targets) stay open.
- **Leftovers.**
  - Owner: supply 5-10 designs as the README describes; each then needs its script.
  - Recompute speed (lane A, S02/S20, with KH-20): the three features after the blends and
    chamfers (pin, pin pattern, rim notch) are about half of the time; one boolean feature
    there costs about 105 ms against about 27 ms for a rib before the blends. Where that time
    goes (boolean, unify, validation or naming) was not measured. Re-measure on an idle
    machine.

### 2026-11-28 - Owner: SOL-29 budget miss accepted (lane C)
- The owner accepted the SOL-29 miss (`budget/sol-recompute-50` median 666 ms vs < 500 ms, measured on a shared, never-idle machine; booleans after blends dominate) and marked SOL-29 Done. Follow-up for later: **SOL-30** (idle re-measure, faster booleans after blends; depends on KH-21), P2.

### 2026-11-28 - SOL-20 fillets on S20's robust chain (lane C)
- **Landed** (`amg_features::solid::fillet`, new module `chain`): `solid.fillet` runs
  `amg_brep::robust::fillet::fillet` per body instead of raw `BrepKernel::fillet`. The public
  additions are `fillet_policy(ComputeMode)`, `preview_deadline()`, `failure_message`,
  `MaxRadiusJob` (an `amg_jobs::Job`), `EdgeMaxRadius`, `MaxRadiusError`,
  `max_radius_message` and `Fillet::max_radius_job(ctx, kernel, edges)`.
  `harness::FilletRunError` gains `class`, `diagnosis` (boxed) and `to_kernel_error()`, so
  S20's harness can judge the feature like a kernel op. The fillet dialog's radius tooltip now
  says what a failure shows (schema only). Feature JSON, `version` and naming are unchanged.
- **Behaviour.**
  - Full compute: `RetryPolicy::recompute()`, so the max radius is computed inline for up to
    8 failing edges.
  - Preview: `RetryPolicy::interactive()` with BRepCheck off (§6), plus a feature-level
    watchdog. It cancels a child of the compute's cancellation token once
    `preview_deadline()` (the interactive attempt deadline, 2 s) has passed, which bounds the
    **whole** preview (all bodies, strategies and isolation probes). It then fails with "the
    fillet preview took longer than 2.0 s" and highlights the planned edges.
  - A `FilletFailure` becomes `FeatureError::Kernel`:
    - The failing edges are highlighted through `topo_ref_at` (all planned edges if the chain
      named none) and listed in a diagnostic.
    - The message reads "fillet failed on N edges: <reason>; the largest workable radius is
      R mm. <hint>". R is "about R mm" when it is approximate.
    - A cancelled compute stays `Cancelled`.
  - Non-direct acceptances add a warning per report line.
  - `MaxRadiusJob` runs S20 `max_radius` per highlighted edge, with progress and
    cancellation. It searches up to the set's radius: the largest radius of a variable law,
    or the chord length for a chord set.
- **Done-when evidence** (OCCT 8.0.1, `--features occt`;
  `crates/amg-features/tests/solid_fillet_sol20.rs`, 13 tests, one of them ignored; wrapper
  kernel `tests/solid_fillet_sol20/wrap.rs` forwards all 51 trait methods):
  1. Met. `sol20_full_fillet_corpus_through_the_feature` (ignored; run explicitly) drives
     all 216 KH-02 cases through `solid.fillet`. Each case becomes a one-body design through
     `harness::run_fillet`, inside S20's process-isolated harness and judged by it. Result:
     **183/191 valid Ok (95.8 %), 25/25 clean failures, 0 invalid Ok, 1 crash**
     (`boolean_stack-0005`, OCCT access violation, KH-09). That is identical to KH-03's
     hardened rate: the same 8 non-passing ids, and 0 baseline-passing ids lost. With
     `tangent_chain = true` the result is the same: 208/216 passing, 0 invalid Ok. The run
     takes 3.3 s. `golden_sol20_fillet_corpus_smoke` runs on every test run: the smoke subset
     passes 44/44, KH-03's hardened number.
  2. Met.
     - On the corpus, all 32 feature failures highlight ≥ 1 edge. In the 27 where the chain
       computed a max radius, the message shows it (27/27). The other 5 are 3 `VertexBlend`,
       2 `InvalidInput` and 1 `NotDone`, with no radius.
     - In preview, all 32 highlight ≥ 1 edge, and the background job finds a radius below
       the request in 26.
     - `dw2_every_corpus_failure_highlights_an_edge_and_shows_the_max_radius` runs the 25
       clean-failure cases on every run.
     - On SOL-05's 5 mm plate with a 7 mm radius, exactly that edge is highlighted and the
       max radius is within 2 % of 5 mm, both in the full message and from the
       preview-plus-job path. The job can be cancelled.
  3. Met with an injected slow strategy (the wrapper's slow `fillet`):
     - A hanging fillet stops the preview after 2.06 s.
     - 1.5 s attempts, each under the attempt deadline, would take more than 6 s through the
       chain alone; the preview stops after 2.02 s.
     - With 2.5 s per fillet, the preview times out but the full compute succeeds.
     - The tests assert below deadline + 0.75 s.
- **Deviations.**
  - **Chamfer is not on a robust chain.** S20 has no `robust::chamfer`; it is requested under
    S20 Interface changes (2026-11-28 SOL-20). `solid.chamfer` keeps raw BREP-06 with the
    `kernel_failure` highlight.
  - The preview bound is SOL-20's own watchdog. `RetryPolicy` has only a per-attempt
    deadline; a whole-op deadline is requested in S20.
  - The corpus run drops the op's `FilletOpts`: the feature has no blend-shape field. 2
    handmade cases use `Polynomial`/`QuasiAngular` and pass with the defaults.
  - The feature hands the chain `ctx.kernel()` as given. A `HardenedKernel` there would run
    the chain twice. Nothing wires one into `amg-features` today.
  - The `budget/sol-fillet-preview` bench was not re-run. KH-03 measured +1.1 % for the gate.
- **Interface changes elsewhere.** Only public `amg-brep`, `amg-doc` and `amg-jobs` APIs are
  used. No new dependency. Requests are recorded in S20 (chamfer chain, whole-op deadline).
- **Leftovers.**
  - UI-05 should spawn `Fillet::max_radius_job` after a preview failure and show
    `max_radius_message`.
  - `robust::chamfer` (S20).
  - Re-measure `budget/sol-fillet-preview` on an idle machine.

### 2026-11-28 - Note from S02 BREP-19 (lane A): thin-wall volumes
- `mass_props` now integrates the ellipse and spline thin walls exactly (S02 log, BREP-19): the
  linear extrusions of B-spline offset curves were integrated as one span by OCCT (the 15 × 9
  ellipse wall read 740.13 for 765.81). Plain extrusions of sketch splines were 1.9 % low for the
  same reason and are fixed too.
- `tests/solid_thin/occt.rs` `dw4_spline_and_ellipse_walls_keep_their_names` (lane C's test,
  minimal additive change) now checks the centred walls' volume against L·t·h within 1e-6
  (ellipse 3.8e-11, spline 2.9e-11). It also compares them with the new goldens
  `tests/golden/solid/sol18_{ellipse,spline}_center.toml` (rel 1e-9). The cap-area check stays.

### 2026-11-29 - SOL-10 sweep (lane C)
- **Landed.** `amg_features::solid::sweep` (`solid.sweep` v1, `Sweep`, `RailScaling`,
  `SweepMode`, `SweepOrientation` with the Interfaces' fields, `register_tool!`, dialog
  registration in `sweep/dialog.rs`, group "create", order 30, not pinned). New public items:
  `Sweep::along`, `SolidError::SweepSelfIntersects`.
- **Behaviour.**
  - Path: sketch curves and body edges, in any pick order, forming one chain or loop. It starts
    at the end nearest to the first profile (a closed one at the nearest junction or point,
    running along the profile normal). The profile keeps its position relative to the start.
    `chain` grows sketch picks over non-construction curves while exactly two meet at a point,
    and edge picks over tangent edges (1e-3 rad).
  - Path alone: `make_wire` + `pipe` (corrected Frenet; "parallel" = fixed). Each boundary loop
    is swept on its own, hole sweeps are cut from the outer one.
  - Distance: the first `distance` of the arc length, (0, 1].
  - Taper: a linear scale of each loop about the path, end factor `1 ± D·tan θ / ρ`,
    `ρ = 2·area / perimeter` (`+` outer, `−` holes). Taper and twist run linearly in arc
    length: OCCT applies a law linearly in curve parameter (2.7 % volume error for a taper on
    a spline), so the feature samples the laws on ellipses and splines.
  - Guide rail without scaling: `PipeMode::Guide`. Scale and stretch, and twist with taper
    (which OCCT's pipe can't combine), loft placed sections (`thru_sections`, 32 or more per
    path curve, one loft per curve, fused): the section frame is (towards the rail, tangent
    cross it, tangent) with factor rail distance / start distance, in both directions (scale)
    or towards the rail only (stretch); twist with taper carries the frame with the least
    rotation.
  - Guide surface: `PipeMode::Support`; the path must be curved edges of the picked faces' body.
  - Self-intersection: each swept solid is tessellated (0.2 % chord, 0.25 rad) and checked
    with `amg_mesh::self_intersections`; skipped in preview.
  - Naming: `Lateral#k` from the profile edge's sketch curve (face profiles: the body edge's
    name), `k` = the path curve's place in the path's sketch-id order (the note's spine-tag
    rule, from the pipe history; body edges follow, in travel order); one curve gives
    `Lateral#0`. `StartCap#0` / `EndCap#0` from `Region(p)` / `Sel(r)`.
- **Done-when evidence** (`crates/amg-features/tests/solid_sweep.rs` +
  `solid_sweep/occt.rs`, `dw*_` tests; goldens `tests/golden/solid/sol10_*.toml`; volumes from
  `mass_props` against closed forms or Pappus; solids BRepCheck-valid; relative errors):
  1. Circle along a line 0, an arc 0, a full circle 7e-16, a sketch spline 3.0e-8, a 3D spline
     edge 7.5e-8 (bound 1e-3).
  2. Twist 90° 3.9e-7; taper ±5° circle and square ≤ 1.3e-15; both together on a line 6.1e-9
     and on a line + arc 8.3e-11; taper on the 3D spline 4.6e-8.
  3. Rail none / scale / stretch on a diverging rail 160 / 373.33 / 240 mm³ (exact); scale and
     stretch along line + arc 8.6e-11. A rail on the 3D path turns the profile within 0.003°.
     Guide surface: worst angle to the normal over 51 samples 0.0018° (89.4° without the
     surface); two tangent edges from either end, volume 1.2e-7.
  4. Distance 0.5: line 0, line + arc 2e-16, spline 8.7e-8, scaled rail 6.1e-12.
  5. A radius 5 tube on a radius 3 bend and a path crossing itself fail with "the sweep
     intersects itself" and no body.
  6. A rectangle on line + arc gives `Lateral#0` and `Lateral#1` from each of the 4 curves;
     every face reference stays `Exact` through a longer path, twist, taper, both, and a
     shorter distance.
- **Deviations and limits.**
  - The taper is the exact offset only for circles and polygons with an inscribed circle,
    centred on the path; other profiles (a non-square rectangle) are scaled, not offset.
  - Scaled rails and twist with taper need a tangent-continuous path. Twist with taper uses the
    least-rotation frame, which can differ from the corrected Frenet frame of a twist alone on
    a non-planar path.
  - No taper, twist or parallel orientation with a rail or surface.
  - Guide surface: no sketch-curve paths, no straight edges (OCCT), no partial distance
    (`NotYet`).
  - The self-intersection check can miss overlaps below the chord error.
  - An empty path is valid data (the dialog's defaults need no path) and fails at compute.
  - No benchmark: the vision document sets no sweep budget.
- **Interface changes elsewhere.** S02 (2026-11-29): a compound of support edges as the spine
  in support mode (`amg-brep` `lower_pipe`, `occt_sweep.cpp`). No new dependency. amg-ui was
  not run.
- **Leftovers.** Occurrence-path (`InContext`) path and rail picks; manipulators (UI-06);
  guide surfaces with sketch paths and partial distance; SOL-19 (pipe) can reuse
  `sweep::path`.

### 2026-11-29 - Owner decision (SOL-10 sweep taper)
- The owner wants the sweep taper to behave like Fusion's. Fusion's documentation only says "taper angle"; it does not say whether the profile is scaled or offset, nor what happens to holes. SOL-10's linear scale about the path stays, and SOL-10 is Done. New WP **SOL-31** (P2) compares it with Fusion reference sweeps the owner exports and changes the law if they differ.

### 2026-11-30 - SOL-11 loft feature and dialog on S20's builder (lane A)
- **Landed** (`amg_features::solid::loft`): `solid.loft` v1 with the Interfaces' types (`Loft`,
  `LoftSection`, `LoftEnd`, `LoftGuide`, `LoftMapPoint`), `register_tool!`, the dialog
  registration (`loft/dialog.rs`, SOLID ▸ CREATE, order 35, not pinned, icon `solid-loft`) and
  a live-guide registration. Modules: `section` (inputs → S20 sections and guides), `naming`,
  `dialog`, `harness` (public corpus entry point). New public items are listed under Interface
  changes.
- **Behaviour.**
  - Kernel: `amg_brep::robust::loft::build` only (own skin builder → `ThruSections` →
    `MakePipeShell`, Gordon patches for rails), never raw `ThruSections`. Full compute uses
    `RetryPolicy::recompute()`; preview uses `RetryPolicy::interactive()` with BRepCheck off
    (`loft_policy`).
  - Sections, in order, one per pick:
    - a sketch profile (its region's outer loop);
    - a body face (planar or not; its outer wire);
    - a sketch curve chain (the pick grown over curves where exactly two meet);
    - a body edge chain (grown through vertices with exactly two edges, so a wire body gives
      its whole wire);
    - a sketch point or vertex, first or last only.

    Holes of a profile or face are ignored with a warning. `LoftSection::more` holds chain
    curves that chain selection does not reach. Rails and the centerline are one connected
    curve each, built from sketch curves or edges. The centerline uses
    `CENTERLINE_PER_GAP = 1` intermediate section per gap (the corpus value).
  - End conditions apply to the first and last section of an open loft. `validate` rejects
    them on middle sections and on closed lofts.
    - Direction: an angle below 90° and a weight.
    - Tangent / Smooth: G1/G2 to the one body face that borders the section, excluding the
      section's own face and planar faces holding the whole section. Examples: a cylinder's
      end face → its side; a sheet's boundary edges → the sheet. Zero or several candidates
      is an error.
    - Point tangent: point sections only. The normal points from the neighbour's centre to
      the apex.
  - Mapping points map to S20 `MapPoint`s. The dialog keeps them, and extra chain curves,
    from the edited feature while the sections are unchanged.
  - Open sections give a surface body (new body only). Closed sections go through
    `apply_body_op` (new body, join, cut, intersect, new component).
  - Warnings: `HighTwist`, `CrossingCorrespondence`, `Approximated` and `NonPlanarCap` become
    feature warnings (`warning_message`; sections numbered from 1) whose entities are the
    sections of the gap. A fallback engine adds one more warning.
  - Failures:
    - section problems, `RailMiss` and guide errors are `InvalidValue` errors with S20's hint
      and the section / rail highlighted;
    - `AllEnginesFailed` is a `Kernel` error that names the warnings and self-interference
      and highlights `offending_section`.
  - Live correspondence: `Loft::correspondence` runs S20 `prepare` alone. Through
    `dialog::GuideRegistration`, the generic dialog draws the lines in the viewport and lists
    "Twist i → j: x°" and the warnings under the fields (S11 framework change, see S11
    Interface changes).
  - Naming (naming note §5.2): `Lateral#k` from the source of section 0's curve that prepared
    segment `k` lies on; `LoftCap#0` / `LoftCap#1` from the first / last section's cap source.
    - Lateral sources: sketch curve, body edge name, or `Sel(r)`.
    - Cap sources: `Region(p)`, `Sel(r)`, or `Profile { sketch, curves }` for a curve chain.

    S20's history relates no section edge to a face (KH-08 leftover), so every edge of a
    lateral face is matched geometrically to the guide-free prepared segment its midpoint
    lies on (closest point within 1e-3 · (1 + diagonal)), and the face takes the most common
    column. Caps come from the builder's roles. Faces that match nothing get a role-only
    `LoftFace#n` (not seen in the tests).
- **Done-when evidence** (`crates/amg-features/tests/solid_loft.rs` + `solid_loft/occt.rs`,
  16 tests, 1 ignored; `crates/amg-ui/tests/solid_loft.rs`; goldens
  `tests/golden/solid/sol11_{ruled_frustum,square_to_circle}.toml`; OCCT 8.0.1):
  1. Met. `sol11_full_loft_corpus_through_the_feature` (ignored; run explicitly) drives the
     whole S20 loft corpus through `solid.loft`. Each case's sections, rails and centerline
     become bodies of a design, referenced like user picks (`loft::harness::run_loft`). The
     results are judged exactly like KH-08's `builder` strategy (new
     `harness::run_loft_with`).
     - 160 / 162 = **98.8 %** of the cases expecting success, the same as KH-18. Clean
       failures 2 / 2.
     - Not passing: `loft_random_stack-0019` (self-intersects with every engine, as for the
       builder) and the excepted `circle-3-arcs-to-4-arcs` volume (2.4e-5).
     - Engines: own 153, `ThruSections` 6, `MakePipeShell` 1.
     - 0 cases lost against the builder baseline. 164 cases in 114 s.

     `golden_sol11_loft_corpus_smoke_through_the_feature` runs on every test run: 32 / 33 smoke
     cases (only the volume exception fails), 0 lost.
  2. Met.
     - `dw2_previews_use_the_interactive_policy_without_brepcheck`: the preview policy is
       `interactive()` (deadline, attempts) with BRepCheck off.
     - A preview compute builds the square → circle loft with the own engine.
     - Correspondence through the feature (sections resolved + `prepare`) over the 162 corpus
       cases: median **1.48 ms**, p90 4.90 ms, max 8.89 ms (budget 20 ms). Smoke subset:
       median 1.18 ms, asserted below 20 ms on every run.
     - In the app (`amg-ui` test): picking a square and a circle shows 4 correspondence lines
       and the twist read-out; the preview arrives and OK adds one `solid.loft`.
  3. Met. `dw3_high_twist_and_crossing_correspondence_are_feature_warnings`: two 20 mm
     squares 40 mm apart, with a mapping of corner 0 to a third of the way round (≈ 120°).
     - Health is `Warning` with "Sections 1 and 2 twist by …" (both sections as entities) and
       "Correspondence lines … cross". The solid is still valid.
     - The dialog guides list the same.
     - Without the mapping: no warning.
  4. Met. `dw4_tnp_x4_fillet_on_a_lateral_cap_edge_after_square_to_pentagon`: a square →
     circle loft and a fillet on the edge between `Lateral#2` and `LoftCap#0`.
     - The square's bottom line is replaced by two lines through a new corner (a pentagon),
       and the loft re-picks the region.
     - The loft gets `Lateral#0..4` and the fillet resolves with **Warning
       (`FingerprintOnly`)**. `Lateral#2` now comes from a different line, so the name no
       longer matches: the "Error NotFound or Warning" of the note.
- **Other tests.**
  - Ruled square frustum: volume 7000 exact (rel 1e-9), 6 faces.
  - Circle → sketch point ruled cone: π r² h / 3 within 1e-6.
  - Square → circle: 6 faces; `Lateral#0..3` come one each from the 4 sketch lines;
    `LoftCap#0/1`; no warning.
  - Tangent end from a cylinder's top face: own engine, no warning. A direction end also
    computes.
  - Coincident sections fail with "section 2: …" and highlight that profile.
  - A join onto a plate works.
  - Dialog round trips, conditions and labels; data serde (old files without the additive
    fields read with defaults); `validate`.
- **Deviations.**
  - `LoftSection::more` is additive to the Interfaces, for edge chains on solids, where every
    vertex has three edges.
  - Lateral names are matched geometrically, because the builder's history does not relate
    section edges to faces. A lateral face split by a rail's C0 knots gives several faces with
    one name (dedup `Split` hints).
  - Tangent / Smooth continue one adjacent face. A section bordered by several faces (a box's
    top face) is an error; that needs a multi-face field in S20.
  - The centerline uses 1 intermediate section per gap, fixed (no field).
  - Point mapping has no dialog widget yet: mapping points are kept from the edited feature.
  - The dialog computes the guides synchronously on the UI thread (S20 `prepare`, median
    1.5 ms, max 8.9 ms on the corpus).
  - `cargo fmt --all --check` still fails with os error 206 on this machine (as KH-06 noted).
    `cargo fmt -p` for the three touched crates and `rustfmt --check` over every workspace
    `.rs` file are clean.
- **Interface changes elsewhere** (all additive):
  - S20: `amg-brep` `harness::run_loft_with`;
  - S11: the generic dialog's guide hook and the `SOLID_LOFT` icon;
  - S04: `amg_features::dialog` guides, `sweep::path` crate-visible.

  No new dependency.
- **Leftovers.**
  - A point-mapping widget (drag a correspondence line's end along its section; UI-06).
  - Tangent / Smooth to several adjacent faces (S20 multi-face `FaceField`).
  - Draw `centerline_skin_sections` and rail crossings in the dialog.
  - Occurrence-path (`InContext`) section picks.
  - Lateral names from builder history once S20 records section-edge → face history.

### 2026-12-01 - SOL-26 emboss / deboss (lane A)
- **Landed.** `amg_features::solid::emboss` (`solid.emboss` v1, `Emboss`, `EmbossKind`,
  `EmbossPlacement`, `Emboss::new`, `register_tool!`), dialog registration in
  `emboss/dialog.rs` (Solid ▸ Create, order 50, not pinned; Fusion's Emboss fields: Sketch
  profiles, Face, Depth, Effect emboss/deboss, Placement wrap/project, Horizontal distance,
  Vertical distance, Rotation angle; a depth arrow on the face under the first profile), icon
  `solid-emboss` (S11 Interface changes 2026-12-01). The command, preview and timeline entry are
  the generic `feature_dialog` ones; the feature is one `AddFeature`, so one undo step.
- **Behaviour.**
  - Body operation: emboss joins into the face's body (keeps its `BodyId`), deboss cuts from it
    (`apply_body_op`); no `OpTarget` is stored (participants = the face's body).
  - Planar faces: the profiles move along the face normal onto the face (their sketch must be
    parallel to it, else `Invalid { profiles }`) and are extruded by the depth (`prism`),
    outwards or inwards. Project and wrap are the same on a plane.
  - Cylinders and cones: the sketch must be parallel to the axis. Sketch coordinates are `u`
    across the axis and `v` along it; `u = 0` is the line of the face nearest the sketch. Wrap
    keeps lengths: `θ = u / r` on a cylinder, the isometric development on a cone (slant
    distance and angle about the apex, `θ = φ / |sin α|`). Project places a point at
    `θ = asin(u / r(v))` (along the sketch normal). Each profile curve's image on the face and
    on its normal offset by the depth is fitted by cubic C1 Hermite B-splines (refined to 1e-7
    mm); a ruled B-spline face joins the two, the caps are faces on the cylinder / cone and its
    offset (`make_face` with loops), and the faces are sewn into a solid (`sew`, 1e-5 mm). The
    seam of the cap surfaces is put at the back of the face; a profile reaching it (more than
    half the circumference) fails `Invalid { profiles }`; a deboss deeper than the radius
    fails `Invalid { depth }`. Hole faces (concave) work: the face's outward normal decides
    the offset side.
  - Placement: `angle` turns the profiles about their bbox centre, counter-clockwise seen from
    outside the face; `offset` then moves them along the sketch x / y (planes) or around /
    along the axis (cylinders, cones; arc length).
  - Spheres, tori, B-spline and other faces: `NotYet { what: "emboss on freeform faces" }`
    with the face highlighted.
  - Naming (the naming note's emboss row): `Lateral#0` per glyph curve from its sketch curve
    (face profiles: the body edge's name), `EmbossFloor#0` the face at the depth (top of an
    emboss, floor of a deboss) and `StartCap#0` the one on the face (gone after the boolean),
    both from `Region(p)`. Depth, angle and offsets don't change names.
- **Done-when evidence** (`crates/amg-features/tests/solid_emboss.rs` + `solid_emboss/occt.rs`;
  goldens `tests/golden/solid/sol26_*.toml`, 6 cases; solids BRepCheck-valid; relative errors):
  1. "AgB" (Noto Sans 10 mm, 3 glyphs, 4 counters, sketch on XY 10 mm below the face) embossed
     1 mm on a 60 × 30 × 10 plate adds 97.654143357 mm³ = text area × 1 (4.4e-16); debossed it
     removes the same (4.4e-16). A 5 mm square turned 45° and moved (3, −2) adds 50 mm³
     (7.3e-14) where the turned, moved square is (classified points).
  2. A 10 mm square on XZ wrapped on a cylinder r 20 and debossed 1 mm removes 97.499999907 for
     the analytic 97.5 (9.5e-10, bound 1e-4). Wrapped emboss 102.5 (8.0e-10), projected emboss
     `θ = 2 asin(1/4)` (2.9e-10), a quarter turn plus 5 mm moved and turned 90° (7.9e-10, boss
     on the expected side). "AgB" wrapped on the cylinder: emboss `A·d·(1 + d/2r)` 6.3e-10,
     deboss `A·d·(1 − d/2r)` 4.8e-10. The square on a cone (r 20 → 10 over 30 mm) against the
     developed offset volume `A·d ± d²/2 ∫ cos α / r dA` (Simpson): emboss 1.3e-9, deboss
     2.8e-9.
  3. Editing the depth 1 → 2.5 mm keeps every emboss face reference `Exact` (77 per case: 74
     glyph laterals, one per glyph curve, distinct sketch-curve sources, and 3 floors) on the
     plate and on the cylinder.
  4. A B-spline barrel's side face (loft of three circles) and a sphere fail with exactly
     `FeatureError::from(SolidError::NotYet { what: "emboss on freeform faces" })`; in the
     timeline the node errors and the body is unchanged.
  - Also: a sketch not parallel to a planar face, a too-deep deboss and a missing face fail
    with clear field errors; the dialog round-trips every effect × placement; `inputs`,
    `exprs` (LENGTH, ANGLE, LENGTH, LENGTH) and JSON round-trip.
  - UI (`crates/amg-ui/tests/solid_emboss.rs`, `--features testing,occt`): with a cylinder's side face
    preselected, Emboss opens with the face filled and Sketch profiles active; a click on the
    square fills it; the depth arrow sits on the face under the square's centre (handle at
    r 21, z 20, radial); the preview's body volume is the wrapped boss (+102.5 mm³, 1e-6),
    switching Effect to deboss previews the pocket (−97.5); OK adds one `solid.emboss`
    (undo label "Emboss") and one undo restores the cylinder.
- **Deviations.**
  - `face` is `Option<TopoRef>` (`None` until picked, like `Combine::target`): the
    registration invariant test builds every dialog from a profile-only preselection. Compute
    then fails `Invalid { face: "select the face to emboss" }`.
  - On cylinders and cones the sketch must be parallel to the axis (sketches through the axis
    or on a parallel offset plane, as for Fusion's wrap); no projection from tilted sketches.
  - Text-wrap recompute is ~0.6 s for the 3-glyph document (fit to 1e-7 mm, ~80 sewn faces);
    the vision sets no emboss budget, so there is no bench. Coarser fitting in preview is a
    possible speed-up.
- **Interface changes elsewhere.** S11 (2026-12-01): the `solid-emboss` icon. Inside lane A:
  `solid::sweep::{path, profile_loops, edge_sources}` are now `pub(crate)` (reused for the
  profile loops). No `amg-brep`, `amg-sketch` or framework code changed; no new dependency.
- **Leftovers.** Emboss on spheres, tori and B-spline faces (`NotYet`); tilted sketches on
  curved faces; a "new body" option (Fusion has none); manipulator drags for the placement.

### 2026-12-01 - SOL-13 rib and web (lane A)
- **Landed** (`amg_features::solid::rib`): `solid.rib` and `solid.web` v1 with the Interfaces'
  types (`Rib`, `Web`, `RibDepth`, `RibMode`), `register_tool!` for both, and two dialog
  registrations (`rib/dialog.rs`, SOLID ▸ CREATE, orders 40 / 41, not pinned, icons
  `solid-rib` / `solid-web`). Modules: `build` (geometry) and `dialog`.
- **Behaviour.**
  - Curves: open sketch curves of one sketch. They are joined where end points meet (1e-6 mm).
    A node where three or more curves meet ends each chain there (a web junction), so webs may
    branch. Closed loops and full circles are an `Invalid` error with the curves highlighted.
    Curves that only cross stay separate chains; all walls are fused into one tool.
  - Free ends (no other picked curve there) are extended tangentially: a line is lengthened,
    any other curve gets a tangent line. Junction ends are not extended.
  - Normal to sketch (rib default; the only web mode): the chain is thickened in the sketch
    plane with SOL-18's `make_thin_face` (`ThinSide`: side 1 left, side 2 right, centre half
    each) and swept along the sketch normal.
  - Parallel to sketch (rib only): the wall face is the chain offset in the plane to one side,
    swept along the normal by the thickness (side 1 along the normal, side 2 against it, centre
    half each). Any curve that is not a line is an `Invalid` error ("takes straight lines
    only") on field `mode`, with the curve highlighted.
  - Depth: the walls are swept long (`2 · diagonal + depth + 10` mm, ends extended as far),
    split by the bodies (`BrepKernel::split`), and the pieces that hold a probe point 1e-3 mm
    inside the rib next to each curve's middle (`classify`) are kept. A kept piece must stay in
    the box of the bodies, the thickened curves and (Distance) the swept depth, else the rib is
    open in that direction. To next keeps the closed pieces; Distance sweeps only the depth
    (a body met earlier still stops it).
  - Direction: tried first towards the larger part of the bodies' box (normal mode) or to the
    left of the chains (parallel mode); if the bodies don't close the rib there, the other way.
    `flip` takes the other direction from the one found, and fails "doesn't end on a body in
    the flipped direction" when that is open. Neither direction closed: "doesn't end on a body
    in either direction".
  - Bodies: `participants`, or every solid body of the context component when empty
    (`context_reads = Context`; Fusion picks the body by itself). The tool is joined to them
    (`apply_body_op`, `Join`): the touched body keeps its id.
  - Naming: the wall faces carry SOL-18's thin-wall names through `name_sweep`
    (`ThinInner#0` / `ThinOuter#0` from their sketch curve, `ThinEnd#0/1` from the end sketch
    point, `StartCap#0` / `EndCap#0` from `Profile { sketch, chain curves }`). Faces the bodies
    leave on the rib are `RibBase#0` from the first chain's cap source. An arc's tangent
    extension names its faces from the arc.
  - Dialogs (Fusion's Rib / Web): Curves, Rib direction (rib only: Normal to sketch / Parallel
    to sketch), Thickness (default 2 mm), Thickness options (Symmetric / One side / Other
    side), Depth options (To next / Distance), Depth (shown for Distance), Flip direction,
    Bodies (optional). Preselected sketch curves fill Curves.
- **Done-when evidence** (`crates/amg-features/tests/solid_rib.rs` + `solid_rib/occt.rs`,
  16 tests, 10 with OCCT; 2 unit tests in `rib/build.rs`; `crates/amg-ui/tests/solid_rib.rs`,
  2 tests; 7 goldens `tests/golden/solid/sol13_*.toml`; OCCT 8.0.1):
  1. Met. U-channel (2400 mm³, inside 16 wide, floor top 10 below the opening), an 8 mm line
     in the middle of the opening, 2 mm, to next: 2720 mm³ in each side mode (centre rel
     1.7e-16, side 1 3.3e-16, side 2 1.7e-16), one body with the channel's id, BRepCheck valid.
     Also: a wall-to-wall line (2720), Distance 4 mm (2528), Distance 25 mm stops at the floor
     (2720), thickness 3 mm (2880), and flip fails cleanly. A thickness edit keeps the
     `ThinInner` / `ThinOuter` references `Exact`.
  2. Met. Arc r 30 about (10, −35) crossing both walls, normal mode, 2 mm centred:
     2723.92407428 against the closed form 2400 + 10 · ∫(√(31² − u²) − √(29² − u²)) du over
     |u| ≤ 8 = 2723.92406796 (rel 2.3e-9; Done-when bound 1e-6). A semicircle r 4 whose tangent
     extensions run to one wall: 2971.32741229 against 2400 + 10 · (2 · 8 · 2 + 8π) (rel < 1e-15).
  3. Met. Open box 40 × 40 × 12 with a 36 × 36 × 10 pocket (6240 mm³), web of two parallel
     lines crossed by a third, 2 mm, to next: one body, 8320 mm³ (exact), **36 faces** = outer 5
     + rim-and-web top 1 + inner walls 10 + floor cells 6 + web sides 14 (golden: 84 edges, 56
     vertices). A T junction (bar wall to wall, stem from the junction to the far wall): the
     analytic 7300 mm³ (exact within 1e-9).
  4. Met. Parallel mode with an arc fails `Invalid` "a rib parallel to the sketch takes
     straight lines only; use Normal to sketch for arcs and splines", with the arc highlighted.
     Parallel mode with a line across an L-bracket's inside corner (mid-plane sketch, the line
     shorter than the gusset): 7500 + 312.5 · 2 = 8125 mm³ (rel ≤ 1.2e-16) for side 1 and
     centred, the sides checked by point classification; flip fails cleanly.
- **Other tests.**
  - Failures: a closed loop, a line along the channel (open ends), zero thickness and no body
    fail with clear messages.
  - Dialogs: labels in Fusion's order, no option label equal to a field label, Depth shown
    only for Distance, defaults from the preselection, round trips of both kinds, field errors.
  - Data: inputs, `context_reads`, expression dims, `validate`, serde defaults, a web refuses
    `mode`.
  - In the app: the Rib command shows its dialog, the preview joins the rib into the channel
    and OK adds one `solid.rib` (undo label "Rib"). The Web command opens without the direction
    chooser. Both kinds get their pictogram.
- **Deviations.**
  - The direction is found by trying (one extra split when the first direction is open), not
    stored; `flip` is relative to the found direction, as in Fusion.
  - Ends at a web junction are not extended (flat ends meeting at the node; a sharp Y can leave
    a small notch at its centre).
  - A parallel-mode rib on a polyline with sharp concave corners may fail in
    `BRepOffsetAPI_MakeOffset` (the in-plane offset is long); single lines and convex chains work.
  - `cargo fmt --all --check` still fails with os error 206 on this machine (as SOL-11 noted).
    `cargo fmt -p amg-features -p amg-ui --check` and `rustfmt --check` over every workspace
    `.rs` file are clean; the only rustfmt error is the existing `#[path]` lookup in
    `amg-testkit/src/gpu.rs` when run file by file.
- **Interface changes elsewhere** (additive): S11 `SOLID_RIB` / `SOLID_WEB` icons. No `amg-brep`,
  `amg-doc` or dependency change.
- **Leftovers.**
  - Single sketch curves have no viewport pick target yet (whole sketches only; UI-05, as for
    SOL-18's thin curves). In the app, curves come from the selection with the sketch as
    stand-in target; the UI test sets the selection that way.
  - A depth / direction manipulator (UI-06): `anchors` is empty because the direction is found
    in compute.
  - Junction caps for sharp web junctions; occurrence-path (`InContext`) curve picks.

### 2026-12-01 - SOL-27 surface repair tools (lane A)
- **Landed.** `amg_features::solid::surface`: `solid.patch` (`Patch`, `PatchContinuity`),
  `solid.stitch` (`Stitch`, `STITCH_TOLERANCE` = 0.01 mm), `solid.unstitch` (`Unstitch`) and
  `solid.reverse_normal` (`ReverseNormal`), all v1 with the Interfaces' fields. Dialogs in
  `surface/dialog.rs` on Fusion's SURFACE tab: Create ▸ Patch (Boundary edges, Continuity
  Connected (G0) / Tangent (G1) / Curvature (G2), Merge), Modify ▸ Stitch (Stitch surfaces,
  Tolerance, Keep tools), Unstitch (Faces) and Reverse Surface Normal (Surfaces). Icons
  `solid-patch`, `solid-stitch`, `solid-unstitch` and `solid-reverse-normal` (S11 Interface
  changes 2026-12-01). Commands, preview and timeline entries are the generic `feature_dialog` ones;
  each feature is one `AddFeature`, so one undo step. R-S04-9 (`fill_patch`, `reverse_faces`)
  landed in `amg-brep` / `amg-occt-sys` (S02 Interface changes 2026-12-01).
- **Behaviour.**
  - Patch: the boundary is body edges and sketch curves (sketch curves are grown by chain
    selection, one wire each).
    - Connected with a planar loop gives an exact planar face. Otherwise an N-sided plate
      (`BRepOffsetAPI_MakeFilling`), G1 to the faces along the picked edges.
    - The patch is a new surface body. With Merge it is sewn into the boundary edges' bodies
      (the first keeps its id, the others are consumed; tolerance 2 × the patch's largest
      tolerance, clamped to [1e-5, 0.1] mm), and a closed result becomes a solid.
    - Curvature: OCCT 8.0.1 has no G2 edge constraint, so the patch falls back to G1 with a
      warning.
    - A tangent patch whose achieved tangency is worse than 1° (measured at 8 points per picked
      edge) warns. The plate is a displacement over a mean plane, so for example a cap tangent
      to a cylinder's wall comes out flat.
    - A boundary that doesn't close fails `Invalid { boundary }` with the picks highlighted.
  - Stitch sews surface bodies (`sew` without the solid flag), then calls `make_solid` when
    every edge has two faces. Solid inputs are refused. Bodies without names are accepted:
    STEP imports (`io.import_brep` creates bodies with `naming: None`, so `input_solid` refuses
    them in every other solid feature). Their faces get names by operand and face order
    (`StitchInput#n`), so the result is fully named.
  - Unstitch, per body: each picked face becomes its own surface body (`BodyId { self, k }`,
    `CreatedFrom`), and the rest stays in the original body as an open shell (SOL-09's
    `remove_faces`, sewn). When every face is picked, the first stays in the original body.
  - Reverse normal uses `reverse_faces`. A face inside a sewn shell flips its whole shell, so
    the surface stays consistently oriented (Fusion flips the surface body). Solid bodies are
    refused.
  - Naming: the patch face is `Patch#0` from the first pick (`Sel(r)` of an edge, else the
    sketch curve). Sewn, split-off and reversed faces keep their names through the histories.
- **Done-when evidence** (`crates/amg-features/tests/solid_surface.rs` + `solid_surface/occt.rs`,
  15 tests; `crates/amg-brep/tests/patch.rs`, 3 tests; goldens
  `tests/golden/solid/sol27_{stitched_cube,patched_plate,patched_open_box,unstitch_stitch_box}.toml`;
  OCCT 8.0.1; every result BRepCheck-valid):
  1. Met. The six faces of a 20 mm cube, each shifted 1e-4 mm in its own plane (largest vertex
     gap 1.414e-4 mm), written to STEP (AP242) and imported (6 bodies without names), then
     stitched at 0.001 mm.
     - Result: one valid solid, 6 faces, volume 8000.000000000 (relative error **1.4e-15**).
     - The same faces each shrunk by 1e-4 mm on every side also stitch into a valid solid. The
       sewn edges then sit between the faces' edges, and the volume moves by 2.0e-5
       (O(gap × area); reported, not part of the item).
     - Keep tools leaves the inputs; a 1e-5 mm tolerance leaves an open surface.
  2. Met.
     - A 40 × 30 plate with a 10 × 10 hole: the Connected patch is a planar face of area 100
       (exact to 1e-12). Merged, the plate is one 2-face sheet of area 1200 whose only free
       edges are the 4 outer ones.
     - N-sided: a sphere sheet (r 20) of 8 faces around a 4-sided gap bounded by two meridian
       and two latitude arcs. Tangent patch: valid, one B-spline face, **max G1 deviation
       0.0080°** and G0 4.4e-15 mm over 4 × 50 boundary samples (bound 0.5°); area within
       1.9e-6 of the exact spherical cap. A Connected patch on the same gap reaches 1.12°, so
       the tangency comes from the constraint. Merged, the sheet has no gap left.
     - Also: an open box patched with Merge is a solid again (volume 6000 to 1e-9); a sketch
       rectangle (one line picked) gives a 600 mm² planar patch.
  3. Met. A 10 × 20 × 30 box unstitched into 6 one-face bodies (total area 2200) and stitched
     back: a valid solid with 6 faces and volume 6000 (relative difference 0). Unstitching one
     face and stitching it back also restores the solid.
  4. Met. Reverse normal on a plate face flips `face_reversed` and the normal at the face centre
     ((0,0,1) → (0,0,−1)); the area is unchanged. On the 8-face sphere sheet, picking one face
     flips all 8 (flag and normal). Reversing twice restores the original; a box face is
     refused.
  - Naming: a merged patch face (`Patch#0`) and a side face resolve `Exact` after the box height
    30 → 40. Unstitch → reverse → stitch faces resolve `Exact` after 30 → 45 (all features Ok).
  - UI (`crates/amg-ui/tests/solid_surface.rs`, `--features testing,occt`, 3 tests):
    the four commands sit in SURFACE ▸ Create / Modify with their own pictograms. With an open
    box's four rim edges preselected, Patch opens with them filled and shows Boundary edges,
    Continuity and Merge; the preview is a 200 mm² planar body, with Merge on the box is a
    6000 mm³ solid; OK adds one `solid.patch` (undo label "Patch") and one undo restores the
    open box. Unstitch from a preselected face and Stitch from two preselected bodies commit
    ("Unstitch", "Stitch") and give 4 + 1 faces, then 5 faces in one body.
- **Deviations.**
  - Curvature (G2) falls back to G1 with a warning (OCCT has no G2 edge constraint).
  - A tangent patch can't turn steeper than its mean plane allows; it warns instead.
  - `fill_patch` and `reverse_faces` have default trait bodies (`BackendUnavailable`), so the
    forwarding test kernels compile unchanged.
  - Stitch accepts unnamed (imported) bodies with index-based names. Patch, Unstitch and
    Reverse normal still need named bodies, because they take sub-shape picks.
  - No interior rails or points, per-edge continuity, weight or "Keep chains" (Fusion has
    them).
  - The reverse-normal command is titled "Reverse Surface Normal" (Fusion: "Reverse Normal"):
    the Mesh tab has a "Reverse Normal" too, and the global command search (UI-03) ranks
    same-named commands by label only, so the mesh test that its title finds it first would
    fail.
- **Interface changes elsewhere.** S02 (2026-12-01): R-S04-9 in `amg-brep` and `amg-occt-sys`.
  S11 (2026-12-01): the four icons. Inside lane A: `solid::face_ops::{face_inputs,
  picked_faces, emit_modified}` are now `pub(crate)`. No new dependency.
- **Leftovers.**
  - G2 patches (an own N-sided patch, S20 KH-19 / KH-10).
  - Steep tangent patches (an initial surface from the supports,
    `MakeFilling::LoadInitSurface`).
  - Names for imported bodies in `io.import_brep` (lane E), so every solid feature can take
    them.
  - Interior rails and points and per-edge continuity in the Patch dialog; Unstitch "Keep
    chains".

### 2026-12-01 - SOL-14 boundary fill (lane A)
- **Landed** (`amg_features::solid::boundary_fill`): `solid.boundary_fill` v1 with the Interfaces'
  `BoundaryFill` and `CellRef` (plus `CellRef::tools`, see Deviations), `BoundaryFill::{new,
  cells}`, `register_tool!`, the dialog registration (`boundary_fill/dialog.rs`, SOLID ▸ CREATE,
  order 60, not pinned, icon `solid-boundary-fill`) and a `CheckListRegistration` for the cells
  (new in `amg_features::dialog`, rendered by the generic dialog: S11 Interface changes
  2026-12-01). Modules: `cells` (enumeration, matching, outlines) and `dialog`.
- **Behaviour.**
  - Tools: bodies (solid or sheet), faces (as they are, not extended), origin and construction
    planes. Points, axes, edges and sketch curves are `Invalid { tools }`. At least one body or
    face is needed ("planes alone bound no cell").
  - Cells: the boxes of the bodies and faces give the work box `W`; a box `B` = `W` grown by
    `max(0.1 · diag W, 1 mm)` is split by every tool at once (one `BrepKernel::split`, planes as
    SOL-02's `plane_face` over `B`). Pieces that come within half the margin of `B`'s boundary are
    open and dropped; the rest are the cells, ordered by volume (descending) then centroid,
    quantised to 1e-6. Each cell records the tools whose faces bound it (from the split history).
  - Cell selection (`CellRef`): the fingerprint (class `Other`, measure = volume, centroid, bbox)
    and the bounding tools. A stored cell is looked for among the cells bounded by the same tools,
    like the resolver's stages (naming note §6.4) with them as the candidates: none → error "no
    longer exists"; one → the match (`FarMatch` warning above `FAR`); several → the nearest,
    ambiguous (error) above `PICK_RATIO`, `LowMargin` warning above `QUIET_RATIO`, `FarMatch`
    above `FAR`. The distance is the §6.3 metric with `cbrt(volume)` as the measure (a size, like
    a face's area or an edge's length) plus a bbox term `(|Δmin| + |Δmax|) / 2s` (weight 1).
    Two picks of one cell fill it once, with a warning.
  - Fill: one cell is the tool as is; several are fused (`boolean` + `simplify`), so adjacent
    cells become one solid. The tool goes through `apply_body_op` (new body, join, cut,
    intersect; "New component" through the shared dialog option).
  - Remove tools: the tool *bodies* are `Deleted` after the fill; a tool body the operation
    changed (a join / cut participant) is kept; face and plane tools are left alone; a tool body
    of another component is kept with a warning. The dialog defaults to removing (as Fusion).
  - Naming: cell faces from a tool body keep that body's names through the split and fuse
    history; faces from a plane or face tool are `Gen { self, FillFace#i, Sel(key) |
    Construction(id) }` (`i` = tool index); `FillBox#0` for the box's faces (open pieces only).
  - Dialog (Fusion's Boundary Fill): Tools; Cells (a check box per cell, "Cell k · V mm³", in
    a scroll area, listed in a job whenever the tools change; every cell outlined in the viewport,
    checked ones bright, the hovered row orange); Remove tools; Operation; Objects (for join, cut,
    intersect). OK is disabled ("check at least one cell") until a cell is checked. The checked
    cells are stored in the `cells` field as JSON (scripts can set it). Editing lists the cells
    from the design rolled back to just before the fill (its removed tools are back), with the
    stored cells checked by the same matching.
- **Done-when evidence** (`crates/amg-features/tests/solid_boundary_fill.rs` +
  `solid_boundary_fill/occt.rs`, 10 tests, 8 with OCCT; 8 unit tests in the modules;
  `crates/amg-ui/tests/solid_boundary_fill.rs`; goldens `tests/golden/solid/sol14_*.toml`, 4
  cases; every fill BRepCheck-valid; OCCT 8.0.1):
  1. Met. Three cylinders r 10, 60 long, along X, Y and Z through (30, 30, 30): **19 cells**
     (the common cell, 3 × 4 two-cylinder lobes, 3 × 2 arms), enumerated in 257–261 ms (debug
     test build); the cell volumes sum to the cylinders' fused volume (rel 1e-9). The common cell
     is 4686.291506001 mm³ against the Steinmetz 8 (2 − √2) r³ = 4686.291501015 (**rel 1.06e-9**,
     bound 1e-6); filled as a new body the same (golden `tricylinder`: 12 faces, 24 edges, area
     1405.8874518 against 24 (2 − √2) r² = 1405.8874503). Filling all 19 cells with remove tools
     gives one solid of the union's volume (rel 1e-9) and deletes the three cylinders (golden
     `three_cylinders_union`).
  2. Met. Every cylinder radius +10 % (10 → 11 mm): the stored common cell matches cell 7 at
     **d = 0.0814** (FAR 1.0), **ratio 0.131** (QUIET 0.25), so the fill stays `Ok` with no
     warning, 6237.453995 mm³ against 8 (2 − √2) 11³ (rel 1.07e-9), centroid unchanged. Above the
     thresholds: a 10 mm box inside a 100 mm box, its cell filled, the small box moved 5 mm stays
     quiet; moved 30 mm the fill warns "Selected cell 1 matched cell 2 only loosely (distance
     2.45); check the cells." and fills the moved box (1000 mm³).
  3. Met. A 20 mm cube and a construction plane z = 10: the upper cell (4000 mm³, golden
     `cube_upper_half`) follows the plane to z = 12 (3200 mm³); with the plane at z = 30 (above
     the cube) the fill fails "invalid value for cells: … selected cell 1 (4000.000 mm³ at
     (10.000, 10.000, 15.000)) no longer exists: its tools no longer enclose a region together;
     check the cells to fill again" and its body is gone; back at z = 10 it computes again. Also:
     planes alone, no checked cell and an axis as a tool fail with clear messages.
  - Also: a cut of the upper cell from the cube keeps the cube's id (4000 mm³, 6 faces, golden
    `cube_cut_upper`, no new body); remove tools with a new body deletes the cube and keeps the
    plane; the cube's six faces (picked as faces) and the plane enclose 2 cells (8000 mm³ in
    all); a 2 mm fillet on an edge of a filled cell resolves `Exact` after the cube is widened
    20 → 24 mm (volume 24 · 20 · 10 − (4 − π) · 24, rel 1e-6). Unit tests: same-tool matching,
    ambiguity, far and repeated matches, dialog round trips for every operation, check-box
    rewrites, bad cell text, labels.
  - In the app (`amg-ui`, `--features testing,occt`): the command shows its icon; two crossing
    cylinders picked as tools list **5 cells in 200 ms** (4 arms of 6758.11 mm³ and the lens of
    5333.33) as check boxes and at least 5 outline polylines; OK is disabled until the lens's
    check box is clicked; the preview shows only the lens (16 r³ / 3, rel 1e-6; the tools removed);
    OK adds one `solid.boundary_fill` (undo label "Boundary Fill"). Editing it lists the 5 cells
    from the state before the fill with the lens checked; checking all and OK gives the union
    2π r² · 60 − lens (rel 1e-6).
- **Deviations.**
  - `CellRef` gains `tools: Vec<u32>` (serde default, skipped when empty): volume, centroid and
    bbox alone can't tell the region between three cylinders from the region between two of
    them (same centroid; the 10 % edit test would quietly fill the bicylinder after a cylinder
    moved away). A `CellRef` without tools is matched against every cell.
  - Cell distance: `cbrt(volume)` instead of the volume as the §6.3 measure, plus the bbox term
    (above). With the raw volume a 10 % dimension edit (≈ 33 % volume) gave `LowMargin`.
  - Remove tools deletes tool bodies only (faces and planes stay; Fusion's tools are bodies).
  - Face tools are used as they are (no "extend" option).
  - No viewport click on a cell yet: cells are toggled in the list; hovering a row highlights
    its outline.
  - Editing recomputes the design up to the edited fill in the listing job with a fresh
    geometry cache (correct, but a full recompute of the earlier features on large designs).
  - `cargo fmt --all --check` still fails with os error 206 on this machine (as SOL-11 / SOL-13
    noted); `cargo fmt -p amg-features -p amg-ui --check` and `rustfmt --check` over every
    workspace `.rs` file are clean (the only rustfmt error is the existing `#[path]` lookup).
- **Interface changes elsewhere** (additive): S11 the generic dialog's check list
  (`feature_dialog::check_list`, `GenericFeatureTool::{check_items, check_flags, set_check,
  check_list_busy}`) and the `SOLID_BOUNDARY_FILL` icon; S04 `amg_features::dialog::{CheckItem,
  CheckListRegistration, ListItems, check_list}`. No `amg-brep`, `amg-doc` or dependency change.
- **Leftovers.**
  - Click a cell in the viewport to toggle it (needs a pick target per cell, e.g. ray
    classification against the cells).
  - Stored tool indices go stale when tools are reordered or removed in the dialog (the cells
    must be checked again); tools could be keyed by reference instead.
  - Reuse the document's cache when listing cells in edit mode.
  - No bench: the vision sets no boundary-fill budget (listing 19 cells of three cylinders takes
    ≈ 0.26 s in the debug test build).

### 2026-12-01 - SOL-12 hole feature, ISO metric table and dialog (lane A)
**Landed.**
- `amg_features::solid::standards` (`solid/standards.rs`): `ThreadStandard` (+ `label`),
  `ThreadSize` (+ `ThreadSize::iso(designation)`, class `6H`), `ThreadRow`, `rows`, `lookup`,
  `iso68_derived`, `INTERNAL_CLASSES` (4H, 5H, 6H, 7H, 6G). Data in
  `crates/amg-features/data/threads/iso_metric_{coarse,fine}.toml` (32 coarse, 80 fine rows;
  sources in the file headers), embedded and parsed once. ISO 261 first + second choice M1.6–M64;
  **M2.2 is left out** (ISO 273 gives it no clearance hole). D1/D2/d3 are the ISO 68-1 formulas to
  3 decimals (as ISO 724 tabulates them). Coarse tap drills from the ISO 2306 / DIN 336 6H chart
  (M8 6.8, M12 10.2, …), fine tap drills `d − P`. ISO 273 fine/medium/coarse clearance holes.
  Counterbore defaults (DIN 974-1 for ISO 4762) and countersink defaults (ISO 10642 theoretical
  head Ø, 90°) feed the dialog only. UNC/UNF return an empty table until SOL-25.
- `solid.hole` (`solid/hole/{mod,build,dialog}.rs`, kind v1, tool and dialog registrations): the
  Interfaces' `Hole`, `HolePlacement`, `HoleType`, `Fit` (+ `column`), `TapType` (+ `size`),
  `DrillPoint` (default 118°), plus `Hole::simple`, `cosmetic_threads`, `CosmeticThread`.
  - **Placement.** Sketch points: drilled against the sketch normal (a sketch on a top face drills
    down; `flip` drills the other way); a point that no longer exists drops its hole with a
    warning. On face: the two straight edges projected onto the planar face, offset by their
    distances towards the face's box centre and intersected (parallel edges → `Invalid`); drilled
    against the face normal. At point: a vertex, sketch point or construction point; the direction
    from an axis or straight edge (along it) or a plane or planar face (against its normal);
    `None` = against the sketch normal (or the vertex's context plane), else `Invalid` "select a
    direction".
  - **Tool.** Per hole, a half section in (radius, depth) (entry: plain, counterbore or
    countersink; bore; drill point or flat bottom) revolved 360° (`make_planar_faces` + `revol`),
    named explicitly from the section edge tags. Several holes make a compound
    (`extrude::compound_of`), or go through `fuse_group` when their boxes overlap. One cut of the
    participants through `apply_body_op` (no participants = every solid body of the context
    component, `ContextBodies::Context`).
  - **Sizes.** Bore radius: diameter/2 (simple); ISO 273 by `Fit` (clearance); D1/2 from
    `amg_brep::thread::Iso68` (tapped; the exact formula, not the 3-decimal table value); D1/2 at
    the bore's start, narrowing 1/32 mm per mm (taper tapped, 1:16 on the diameter). The print
    `clearance` is added to every radius of the hole (bore, counterbore, countersink) and is the
    thread's `ThreadSpec::offset` (radial, so diameters grow by 2 × clearance).
  - **Depth.** `Distance` is the depth of the full-diameter bore, with the drill point beyond it
    (as in Fusion). `ToObject`: a plane or planar face ends the bore where the axis meets its
    plane; a point is projected on the axis; a curved face or a body by `ray_cast` along the
    axis; plus the offset. `TargetMissed` (target highlighted) when the axis misses or runs
    parallel. `All`: past the context bodies' boxes + 1 mm, no drill point. `extend` is not used
    (a planar target's plane is always used).
  - **Threads.** Cosmetic (default): no geometry; `cosmetic_threads(design, eval)` lists every live
    `Bore` face of a tapped (not modelled) or taper-tapped hole with its size and length (the bore
    face's axial extent, limited by `thread_depth`). Modelled: BREP-11 `thread_tool` (internal,
    offset = clearance) from the bore's start (below a counterbore or countersink), `Through` at
    the start, `Through` at the end only for `All` with a full-length thread, else `Blind`. The
    groove is **fused into the hole tool**, so the feature is still one cut and patterns get one
    tool. `thread_depth` is measured from the bore's start. Taper tapped is cosmetic only.
  - **Names** (naming note §5.2): `HoleTop#0` (the entry disc, only seen when a hole starts inside
    material), `CBore#0`, `CBoreFloor#0`, `CSink#0`, `Bore#0`, `Tip#0` (drill point or flat floor),
    `Thread#k` (k = groove profile edge 0..3, caps 4/5; the turns become dedup `Split`s), all from
    `SketchPoint(sketch, point)`, `Selection(key)` of the placement face or vertex, or
    `Construction(id)` for a construction point.
- Dialog (Fusion's Hole): Placement (icon row: From sketch / Single hole / At point), Sketch
  points, Face + Reference 1/2 + Distance 1/2, Point + Direction, Extents (Distance / To / All),
  Depth, Object, Offset, Flip direction, Hole type (icon row), counterbore and countersink sizes,
  Hole tap type (icon row: Simple / Clearance / Tapped / Taper tapped), Drill point (icon row) and
  its angle, Diameter, Thread type (ISO Metric coarse / fine), Size / Fine size (table
  designations), Class, Fit, Modeled, Full tap depth + Tap depth, Print clearance, Objects to
  cut. Shortcut `H`. Option icons are inline SVGs in the schema (`ChoiceOption::icon_svg`); the
  command pictogram `solid-hole` is in UI-24's set.
- Busy feedback (owner rule): previews already run as preview jobs and commits as the document's
  recompute job. The generic dialog now shows OK as "Computing…" with a spinner while a preview
  computes, and the status bar shows a spinner while the document recomputes (a commit). Spinners
  for other jobs (with UI-29's grace period) stay with UI-29 (Interface changes below).

**Measured** (dev profile = optimized + debuginfo, on this machine, shared with another worker):
- Done-when 1: 45 goldens `tests/golden/solid/sol12_{distance,to,all}_{simple,cbore,csink}_{simple,clearance,tapped}_{flat,118}.toml`
  (All has no drill point, so 9 cases). Each matches the analytic volume (frustum sum of the
  section) within 1e-9 relative and is BRepCheck-valid; all 45 recompute in 0.69 s. Plus
  `sol12_taper_tapped_m10` and `sol12_on_face_flat`.
- Done-when 2 (TNP-X5): 3 holes at P1..P3 and a chamfer on hole P3's entry edge; P1 deleted. The
  hole warns (one point left out), the other two `Bore` names are unchanged and the chamfer
  resolves `Exact` (test `dw2_tnp_x5_…`).
- Done-when 3: the table tests recompute D1/D2/d3 (worst deviation 5.0e-4 mm ≤ 1e-3), check the
  coarse tap drills against the chart and every row's ISO 273 clearances against the source
  table, and check the coarse pitches against BREP-11's ISO 261 list.
- Done-when 4: a modelled M6 × 20 through the 20 mm plate is valid; measured minor Ø 4.917468 (ISO
  68-1 4.917468; ray casts from the axis at 720 angles), major Ø 6.000000, 90 faces. Full
  recompute 0.98 s (BREP-11's ~0.5 s cut plus the tool fuse).
- Done-when 5: a counterbored M6 tapped hole is listed with `M6x1` and length 3.6 mm (bore from the
  counterbore floor at 6.4 to 10); a 6 mm tap depth gives 6.0; a taper-tapped M10 is listed (cone
  volume within 1e-9); a clearance hole is not listed.
- Done-when 6: the M6 clearance hole radius goes from 3.300000000 to 3.500000000 with `clearance`
  0.2 (ray casts). Driven by parameter `print_clr`, editing it to 0.3 mm recomputes to 3.6. A
  modelled M6 with 0.2: minor r 2.658734 (ISO 2.458734 + 0.2), major r 3.200000 (3 + 0.2).
- UI (kittest `amg-ui/tests/solid_hole.rs`): the Hole command has the `solid-hole` pictogram and the
  icon rows; a simple hole previews in 0.16 s; a modelled M6 (10 mm) previews as a job in 0.64 s,
  OK reads "Computing…" meanwhile and the slowest UI frame is 2.4 ms; OK adds the hole (undo label
  "Hole").

**Deviations / leftovers.**
- `CosmeticThread` gains `feature: FeatureId` (the hole); additive to the Interfaces.
- Done-when 6's "by exactly 0.2 mm" is read as radial (the `clearance` field is radial): radii grow
  by 0.2, diameters by 0.4.
- `Extent::ToObject { extend }` is not used by holes; the dialog has no "Extend" box.
- No manipulators yet (as for rib and web: a depth arrow needs the hole axis from the compute).
- Sketch points have no viewport pick target yet (whole sketches only, as for SOL-13's curves); the
  kittest puts the point into the selection directly.
- A modelled thread roughly doubles BREP-11's time (fuse into the tool, then the cut): about 1 s
  per M6 × 20 here. BREP-21 (constructive threads) would speed up both steps. It runs as a job
  with the busy feedback.
- Overlapping holes go through `fuse_group` (with unify) before the cut; touching hole tools are
  only detected by box overlap.

### 2026-12-02 - SOL-25 thread feature, UNC/UNF tables (lane A)
**Landed.**
- `amg_features::solid::standards`: the Unified tables `data/threads/{unc,unf}.toml` (ASME B1.1,
  25 UNC sizes #1-64 … 2-4.5, 24 UNF sizes #0-80 … 1 1/2-12; designations `"1/4-20 UNC"`). They hold
  the published inch values (nominal, threads per inch, 75 % tap drill, close / normal / loose
  clearance holes, ASME B18.3 counterbores); the code converts to mm and derives `D1`/`D2` from
  `iso68_derived` (same 60° basic form) and `d3` from the UNR root (`unr_minor`, d − 11/8 H), so
  nothing derived is rounded. Clearance holes follow ASME B18.2.8 by rule (d + 1/64, 1/32, 3/64 in
  up to 3/8 in, else + 1/32, 1/16, 3/32 in), stated in the file header. New: `ThreadStandard::{ALL,
  is_unified, classes, default_class}`, `ThreadSize::find`, `EXTERNAL_CLASSES`,
  `UNIFIED_{INTERNAL,EXTERNAL}_CLASSES`, `MM_PER_INCH`, `infer`, `INFER_REL`. Pipe threads
  (BSP/NPT) not added (QUESTIONS #54).
- `solid.thread` (`solid/thread/{mod,build,dialog}.rs`, kind v1, tool and dialog registrations),
  the Interfaces' `Thread` plus `standard` and `flip` (Interface changes below):
  - **Faces.** Any cylindrical face; its side comes from the face normal against the radial
    direction: a rod gets an external thread, a hole an internal one. Several faces are one
    feature; each face's thread cuts only its own body.
  - **Size.** `None` = `standards::infer` from the face (in `standard`, or every table in the order
    ISO coarse, UNC, ISO fine, UNF; a coarse series wins a tie): a rod by its nominal diameter, a
    hole when it lies between D1 and D2 (tap-drill holes fit), else by the nearer of D1 and the tap
    drill; nothing within 10 % → error "choose a size". The class defaults by side (6g / 6H,
    2A / 2B).
  - **Ends.** The thread starts at a free end (classify probes a quarter pitch past each end: a
    rod's tip, a hole's entry), else at the face's upper end along its axis; `flip` takes the
    other end. A free end is `Through` (the groove runs out); a closed end (a shoulder, a blind
    bottom) or an offset makes it `Blind`, and at a closed face end the groove stops half a pitch
    short so nothing beyond the face is cut. Length + offset run from the start end; a length past
    the face is clamped with a warning.
  - **Geometry.** BREP-11's `thread_tool` (the same helper tapped holes use), cut with
    `apply_body_op` per body. When the face is not at the blank diameter (a rod larger than the
    major diameter, a hole smaller than D1, or any clearance), a revolved "blank" tool (a ring for a
    rod, a cylinder for a hole) is fused with the groove first, so the crests are the standard's;
    a larger hole / thinner rod keeps its own diameter (truncated crests, as a real tap gives).
  - **Clearance** (QUESTIONS #53): `ThreadSpec::offset` = +c internal, −c external.
  - **Cosmetic** (default): no geometry; `cosmetic_threads` now also lists every face of a
    cosmetic `solid.thread` that resolves in the evaluated design (size inferred if unset; length
    = the face's extent or the clamped length).
  - **Names:** `Thread#k` (groove profile edge k, caps 4/5) and `ThreadBlank#k`, from
    `Selection(key)` of the face.
- Dialog (Fusion's Thread): Faces, Modeled, Full length, Length / Offset / Start at other end
  (partial only), Thread type (Any (from diameter) / ISO Metric coarse / fine / UNC / UNF), Size
  per type with "From diameter" first, Class (ISO or Unified, "Default" first), Direction (Right /
  Left hand), Print clearance. Command in Solid ▸ Create after Hole; pictogram `solid-thread`.
- Hole dialog: Thread type also offers UNC / UNF (`size_unc`, `size_unf`, `class_unified`
  2B/1B/3B); tapped and clearance holes use the Unified rows unchanged.

**Measured** (dev profile = optimized + debuginfo, this machine shared with another worker):
- Done-when 1 (`dw1_…`): modeled external threads on rods, size given, BREP-11's section checks:

  | Size | crests | worst pitch error | major error | minor error | recompute |
  |---|---|---|---|---|---|
  | M3 × 6 | 12 | 2.2e-15 mm | 2.2e-6 | 1.0e-6 | 0.53 s |
  | M6 × 10 | 10 | 1.8e-15 | 1.2e-6 | 1.0e-6 | 0.53 s |
  | M10 × 12 | 8 | 8.9e-16 | 1.7e-6 | 3.0e-7 | 0.45 s |
  | M20 × 20 | 8 | 3.6e-15 | 2.3e-6 | 6.2e-7 | 0.44 s |

  All valid (`BRepCheck`); goldens `tests/golden/solid/sol25_m{3,6,10,20}_ext.toml` (rel 1e-6).
- Done-when 2 (`dw2_…`): a cosmetic thread on a Ø6 rod is listed as `M6x1` class `6g` over 20 mm
  (no geometry change); modeled with `size: None` it measures as M6 × 1 (same numbers as above,
  golden `sol25_m6_inferred`); Ø6.35 → `1/4-20 UNC` (2A). Unit tests: Ø5 / Ø4.917 holes → M6,
  Ø8.5 hole → M10, Ø20 → M20, Ø500 → none.
- Done-when 3: ¼-20 UNC (inferred) 8 crests, pitch error 1.3e-15, major 1.2e-6, minor 1.2e-6,
  0.41 s; ¼-28 UNF 11 crests, 2.1e-15, 1.3e-6, 1.1e-6, 0.57 s; goldens `sol25_un{c,f}_1_4_*`.
  Table tests: every row against the ASME B1.1 size list (numbered sizes 0.060 + 0.013 N in),
  D1/D2/d3 recomputed, tap drill in (D1, D2), close < normal < loose clearances above d.
- Done-when 4 (`dw4_…`): external M6 with clearance 0.2: major Ø 5.6000025 (6 − 0.4), minor
  4.5174673 (D1 − 0.4), crest pitch still exact; internal M6 in a Ø4.9 through hole (720 ray
  casts at mid-depth): c = 0 → minor 4.9174682 / major 6.0000000; c = 0.2 → 5.3174682 / 6.4000000
  (exactly + 0.4); 1.3–1.5 s per modeled internal M6 × 20 (blank fuse + cut). Golden
  `sol25_m6_int_in_4_9_hole`.
- Also: length 8 + offset 2 from the free end (and flipped) leaves the rod Ø6 outside the range;
  left-hand crest shift +x → +y is 0.7500000 P (right 0.2500000 P); a rod on a disk stops before
  the shoulder (disk uncut, golden `sol25_m6_ext_to_shoulder`); two rods in one feature (M6 and
  M5 inferred); a planar face and a Ø200 rod fail with clear messages.
- UI: see the kittest numbers in the handoff report (`amg-ui/tests/solid_thread.rs`).

**Deviations / leftovers.**
- `Thread` gains `standard` and `flip` (additive, serde default).
- No "cylindrical face" selection filter yet (`EntityFilter::FACE`; a planar face fails in
  compute with "select cylindrical faces").
- No manipulators (a length arrow needs the axis the compute picks).
- The class does not change geometry (basic profile, as for holes); "Default" class is stored as
  the external default when a size is picked in the dialog.
- Modeled threads cost BREP-11's time (~0.5 s per M6 × 10 external; 1.3–1.5 s internal with a
  blank); BREP-21 is the fast path. Previews and commits run as jobs with the busy feedback.
- Rod ends with chamfers count as free; a thread is not trimmed to a chamfer (the groove runs out
  through it).

### 2026-12-02 - SOL-19 coil and pipe (lane A)
**Landed.**
- `solid.coil` (`solid/coil/{mod,section,dialog}.rs`, kind v1, tool and dialog registrations): the
  Interfaces' `Coil`, `CoilSize`, `CoilSection`, `SectionPosition`, plus `Coil::new`,
  `CoilSection::{radial_extent, axial_extent, area, centroid_out, inset}`, `MAX_REVOLUTIONS`
  (1000) and `MAX_SPIRAL_REVOLUTIONS` (200).
  - Placement on SOL-04's `PrimitiveFrame` (axis = frame normal through the frame origin; the
    helix starts on the frame's x axis). Size: revolutions + height, revolutions + pitch,
    height + pitch, or a flat Archimedean spiral (revolutions + radial pitch). `angle` is the
    taper as BREP-11's `HelixSpec` (radius grows by `tan(angle)` per mm; negative narrows;
    |angle| < 89 deg; the spiral ignores it). `left_handed` = clockwise seen from above.
  - Sections: circle (size = diameter), square, triangle external (apex away from the axis)
    and internal (apex towards it), size = side. The section lies in the plane normal to the
    helix at its start, its "out" axis radial. Position: inside (outer side on the diameter),
    on center (box centred on it), outside (inner side on it).
  - Kernel: BREP-11 `helix` (one edge per turn) + one `pipe` in `PipeMode::Binormal(normal)`
    (a screw motion, so the section stays normal to the helix), tol 1e-6. The spiral's spine is
    a cubic B-spline interpolating the spiral (64 points per turn, exact end tangents; length
    1.3e-7 relative off), swept in corrected Frenet (planar, same frame): OCCT's binormal law
    along that B-spline came out 1.0e-4 low in volume, corrected Frenet 8.1e-8.
  - Self-intersection is decided before any kernel call: the section against its copy one turn
    on (shift `p n + p tan(a) x`, projected into the start section plane; box test for
    polygons, centre distance for circles; touching counts as meeting), and the section's
    inner side against the axis at both ends of a taper. Failure: new
    `SolidError::CoilSelfIntersects` ("the coil intersects itself", with a hint), no body.
  - Names (naming note §5.2, sweep rules with a generated path, `from: None`):
    `Lateral#(4·turn + side)` (side = section edge, turn = helix edge ranked along the axis),
    `StartCap#0`, `EndCap#0`. With an explicit turn index the turns resolve `Exact` after size
    edits (with dedup `Split`s only, the 5 turn faces of one side were ambiguous after a
    diameter edit).
- `solid.pipe` (`solid/pipe/{mod,dialog}.rs`, kind v1, tool and dialog registrations): the
  Interfaces' `Pipe` plus `Pipe::along`.
  - Path through SOL-10's `sweep::path` (sketch curves and edges, chain selection, one chain or
    loop), starting at the free end next to the first pick's start; `distance` (0, 1] of the
    arc length. Section (circle, square, triangle) centred on the path start in its normal
    plane, its "up" axis the path plane's normal (straight path: the world axis most normal to
    it). Hollow: the same shape inset by the wall (`2t` for circle and square, `2·sqrt(3)·t`
    for the triangle) swept too and cut. Corrected Frenet, round corners on non-tangent
    junctions; the sweep's tessellated self-intersection check in full mode.
  - Names: `Lateral#(4·k + i)` / bore `Inner#(4·k + i)` (section edge `i`, path curve rank `k`
    as the sweep's), `StartCap#0` / `EndCap#0`.
- Dialogs (Fusion's Coil and Pipe). Coil: Plane (XY/YZ/XZ/Selected plane) + reference,
  Offset X/Y (the centre), Plane rotation, Diameter (distance manipulator), Type (dropdown:
  Revolution and height / Revolution and pitch / Height and pitch / Spiral), Revolutions,
  Height (manipulator), Pitch (shown per type), Rotation (icon row: Counterclockwise /
  Clockwise), Angle (hidden for the spiral), Section (icon row of 4), Section position (icon
  row), Section size, Operation (with New component), Objects. Defaults: Ø20, 5 turns, 20 mm
  high, Ø2 circle on center. Pipe: Path, Chain selection, Distance, Section (icon row: Circular
  / Square / Triangular), Section size (4 mm), Hollow + Section thickness (0.5 mm), Operation,
  Objects. Option icons are inline SVGs; command pictograms `solid-coil` and `solid-pipe` (UI-24
  set). Create group, orders 44 and 45, not pinned.
- Busy feedback: both previews run as preview jobs (OK shows "Computing…" through SOL-12's
  `DialogFrame::busy`), commits as the recompute job (status-bar spinner); no new UI code.

**Measured** (dev profile = optimized + debuginfo, machine shared with another worker; tests in
`crates/amg-features/tests/solid_coil.rs` + `solid_coil/occt.rs`, goldens
`tests/golden/solid/sol19_*.toml`, 16 files, rel 1e-6; every solid BRepCheck-valid):
1. `dw1_…`: coil Ø20, 5 turns, pitch 4, Ø2 circle: volume 988.9584110 vs section area × helix
   length 988.9584178, relative error **6.8e-9** (bound 1e-3); the same coil from the other two
   size types within 1e-9. Full recompute 50 ms. 7 faces (5 turns + 2 caps).
2. `dw2_…`: square, external and internal triangle (and circle) × inside, on center, outside
   (Ø20, 4 turns, pitch 5, size 3) against the tube volume `A·L·(1 + κ·ā)` (`L` the helix
   through the section centre, `κ` its curvature, `ā` the centroid's radial offset): worst
   **7.2e-9** (bound 1e-3); the reach from the axis is the position's within 2e-3. Taper 5°:
   1.7e-5 against `A ×` conical helix length (an estimate: the binormal law keeps the start
   tilt), reach at the top within 0.05. A quarter turn ends on +Y (counter-clockwise) or −Y
   (clockwise); left and right square coils have equal volume. Spiral (3 turns, pitch 4):
   **8.1e-8** against `A ×` spiral length.
3. `dw3_…`: along line 10 + arc R20 90° + line 20 (one sketch, chain selection): solid Ø4
   exact to rounding; hollow Ø4 wall 0.5 337.65169133 vs π·1.75·L, **6.7e-16** (bound 1e-6);
   hollow square 4 / 0.5 6.7e-16; hollow triangle 6 / 0.5 8.9e-16 (against the tube formula
   with its curvature term). Hollow pipe full recompute 53 ms. Distance 0.5: 4.4e-16.
4. `dw4_…`: pitch 1.5 with a Ø2 section fails "the coil intersects itself" with no body. Around
   the limit (4 sections × pitch 1 … 2.5, outside position): 16 failed cleanly, 12 built
   BRepCheck-valid solids, none invalid; a section reaching the axis and a spiral whose turns
   meet fail the same way.
- Also: a coil joined onto a cylinder gives one valid body; a pipe along four box edges (round
  corners) is valid; a wall as thick as the section and a tube wider than its bend fail
  cleanly; `coil_names_survive_size_edits` (diameter, pitch, section size + taper + position,
  more turns) and `pipe_names_survive_edits` (size, wall, distance) resolve every face
  reference `Exact`.
- UI (kittest `amg-ui/tests/solid_coil.rs`, 2 tests): pictograms, labels and option icons of
  both dialogs; the default coil previews in about 1 ms (preview job), a square / outside /
  clockwise coil in 239 ms, a 100-turn coil in 1.77 s with OK reading "Computing…" while the
  UI drew frames (slowest frame 3.4 ms); OK commits one `solid.coil` (undo "Coil"). The pipe
  takes the selected sketch line as its path; the solid preview takes under 1 ms, "Hollow"
  shows "Section thickness" and the hollow preview takes 167 ms (slowest frame 1.4 ms); OK
  commits one hollow `solid.pipe` (undo "Pipe").

**Deviations / leftovers.**
- The coil taper sign follows `HelixSpec` (positive widens upwards); Fusion's sign is not
  documented. The tapered coil's section keeps its start tilt (binormal law), so it is not
  exactly normal to the conical helix further up.
- "On center" centres the section's box (for a triangle, not its centroid) on the diameter.
- The pipe dialog offers Fusion's three sections; `TriangleInternal` (script only) shows as
  "Triangular" and stays internal through a dialog edit.
- No manipulators for the pipe (as the sweep); coil anchors for diameter and height only.
- The coil's self-intersection test is analytic (no tessellation); the pipe uses the sweep's
  tessellated check, which can miss overlaps below its chord error.
- No benchmark: the vision document sets no coil or pipe budget.

### 2026-12-02 - SOL-22 silhouette split (lane A)
**Landed.**
- `amg-brep` (R-S04-4, S02 Interface changes): `BrepKernel::silhouette_curves(s, faces, dir)`
  and `BrepKernel::silhouette_split(s, faces, dir, ctx) -> OpResult`,
  `KernelOp::{SilhouetteCurves, SilhouetteSplit}` (capture, replay, round trip), forwarded by
  `RecordingKernel`, `HardenedKernel` and every test kernel.
  - The silhouette (n·d = 0) is exact for analytic faces: a sphere gives the great circle
    normal to `d`, a cylinder its two rulings at axis ± r·(a × d)/|a × d| (none seen along the
    axis), a plane none. Every other surface (torus, cone, B-spline, offset, ...) is traced in
    its UV box: marching squares on g = n·d (64..240 cells per direction, 6 per knot span, box
    enlarged 2 %, periodic directions wrapped, saddles resolved by the centre value), Illinois
    roots on the cell edges, Newton-projected midpoints, a 2D interpolating pcurve and a 3D
    curve built from it at 1e-7.
  - `silhouette_split` splits with the edges (as `split_faces`, `BRepAlgoAPI_Splitter`) and then
    merges the pieces of a closed face that its old seam cut apart (`UnifySameDomain`, every
    other edge and vertex kept); history composed through both steps. Silhouette edges along an
    existing face edge are skipped. Not `silhouette_curves` + `split_faces` as the Interfaces
    first said: a side-on cylinder split that way gives three faces (the seam cuts one half).
- `solid.silhouette_split` (`solid/split/silhouette.rs`, kind v1): the Interfaces'
  `SilhouetteSplit` with an added `body` (Fusion picks the body; `faces` limits the split to
  picked faces, for scripts; picked faces must belong to the body). The view is a plane (its
  normal), an axis or straight edge (`RefInput`); anything else is `Invalid { field: "view" }`.
  - Faces only: one kernel call; the body keeps its id (Modified), names from the history plus
    the selections (as split face). No silhouette: new `SolidError::NoSilhouette` (field
    `view`, hint: planar faces and cylinders seen along their axis have none).
  - `split_body`: the silhouette curves (33 samples per curve) must lie in one plane (Jacobi
    PCA, off-plane ≤ 1e-6 × the body's diagonal), else `Invalid { field: "split_body" }` "the
    silhouette is not planar"; then SOL-07's split body with that plane (piece order, names and
    lineage shared through the new crate-private `split_participant`).
- Dialog (Fusion's Silhouette Split): Target body (one body), View direction (dropdown: Top /
  Front / Right planes, Along X / Y / Z axis, Selected direction + a Direction reference pick
  of a plane, planar face, axis, edge or sketch line), Split body. Modify group, order 44,
  pictogram `solid-silhouette-split` (UI-24 set).
- Busy feedback: the preview runs as the generic dialog's preview job (OK reads "Computing…"
  past the grace period), the commit as the recompute job; no new UI code.

**Measured** (dev profile, machine shared with another worker; tests in
`crates/amg-brep/tests/silhouette.rs`, `crates/amg-features/tests/solid_silhouette.rs` +
`solid_silhouette/occt.rs`, goldens `tests/golden/solid/sol22_*.toml` (6 files, rel 1e-9),
kittest `crates/amg-ui/tests/solid_silhouette.rs`; every solid BRepCheck-valid):
1. `dw1_…`: sphere r 10 split for +Z: two faces of 628.3185307179584 and
   628.3185307179587 (2π·100), worst relative error **3.6e-16** (bound 1e-6); the Z axis as the
   view gives the same faces. Kernel level: the silhouette is the exact equator circle.
2. `dw2_…`: cylinder r 10 h 20 seen along Y: 4 faces, the halves 628.3185307179587 each (π·r·h,
   1e-9). With `split_body`: 3141.5926535897943 + 3141.592653589792, difference 2.3e-12 mm³
   (**3.6e-16** of the total; bound 1e-9), each πr²h/2 within 1e-9; a sphere splits into two
   hemispheres the same way.
3. `dw3_…`: a loft through three off-axis circles (B-spline lateral faces) seen along X: two
   new edges, 202 samples, max distance to the silhouette found by bisection on the original
   surface **3.8e-11 mm** (bound 1e-4). Kernel level on a bicubic B-spline patch viewed along
   (1, 0, 0.2): traced curve and split edge **4.8e-7 mm** off; torus traced along its axis
   4.7e-8 mm.
- Also: a torus R 20 r 5 seen along its axis splits at its outer and inner circles (two faces of
  2π²Rr within 1e-9) and its body into equal halves; a box and a cylinder seen along its axis
  report `NoSilhouette`; the off-axis loft's silhouette is refused for `split_body` as not
  planar; a non-direction view is `Invalid { view }`. Feature computes take 13..340 ms in the
  tests (the loft case, including the loft itself, is the slowest).
- UI (kittest `silhouette_split_dialog_previews_the_halves_then_the_split_body_and_commits`):
  cylinder r 10 h 20, Front view: the face-split preview job ran 4.2 ms, the split-body preview
  11.0 ms (both under the 150 ms grace, so no spinner, as UI-29 wants); slowest UI frame 2.9 ms;
  OK adds one `solid.silhouette_split` (undo "Silhouette Split"), two bodies of 4 faces.

**Deviations.**
- `SilhouetteSplit::body` added; `faces` optional (see above). Kernel API `silhouette_split`
  added next to `silhouette_curves` (seam merge, see above).
- No "current view" direction: a `RefInput` cannot hold the camera's direction; planes, axes,
  planar faces and straight edges only.
- `split_body` needs a planar silhouette (sphere, cylinder side-on, torus along its axis, any
  silhouette lying in one plane); it cuts the whole body with that plane. A non-planar
  silhouette (Fusion splits along a ruled surface through it) is refused with a message.
- `amg-occt-sys::silhouette_tool` (the untrimmed edges) is bridged but only used inside C++.

**Leftovers.**
- Silhouettes that cross themselves (a torus seen side-on: four circles meeting at points)
  come out invalid ("silhouette_split produced an invalid shape"): the tracer turns crossings
  into corners. Needs crossing points solved explicitly and split there.
- Body split along a non-planar silhouette (sweep the curves along the view into a tool
  surface).
- No benchmark: the vision document sets no silhouette budget.

### 2026-12-03 - SOL-21 setback corners (lane A)
**Landed.**
- `amg_features::solid::CornerType` is `RollingBall | Setback { distance: Option<Expr>,
  corners: Vec<CornerSetback> }` and `CornerSetback { vertex: TopoRef, distance: Expr }`
  (Interfaces). `distance: None` = each corner's automatic setback, KH-19's rule
  (max(1.25·ext, 0.5 r) per edge); a given distance applies to all three blends of every
  corner, and a `CornerSetback` overrides it at one vertex. Validation: corner refs must be
  vertices; distances finite and positive (lengths, parameters allowed).
- Record `solid.fillet` v2 with `fillet_migrate`: v1's unit `"Setback"` (which failed
  `NotYet`) becomes `{"Setback": {}}` (automatic); v1 records without `corner` or with
  `"RollingBall"` load unchanged as rolling ball. Rolling-ball records serialize as before.
- Compute: setback fillets run S20 `robust::fillet::setback` (new, additive, S20 Interface
  changes 2026-12-03) through the same jobs, deadline and cancellation as SOL-20. Corners in
  KH-19's scope (three straight edges between planes) get the G1 own patch with the asked
  setback. A setback below the smallest or above the largest that fits is a field error
  (`setback` or `corners`) naming the corner point and the limit, with the corner's edges
  highlighted. Corners out of scope, or whose patch fails, keep rolling-ball corners with the
  warning "N corner(s) are rolling-ball blends, not setback corners: <why>". Picked corner
  vertices that aren't three-edge corners are ignored with a warning.
- Naming (setback fillets only): corner-patch faces are named by the naming note's role-only
  rule (§4.2 rule 4, `Corner#0` from the adjacent faces, as its fillet row specifies) instead
  of KH-19's `Generated`-from-vertex. With the vertex source, the 6 quads of a corner got one
  name up to a dedup `Split` hint and were `Ambiguous` (6 candidates) after TNP-27's height
  edit. `fillet::corners_by_neighbours` drops those vertex relations before `from_history`.
  Rolling-ball fillets and chamfers name exactly as before (coordinator, 2026-12-03).
- Dialog (`amg_features::solid::fillet::dialog`, rendered by S11's generic dialog): *Corner
  type* dropdown (Rolling ball / Setback), *Setback* (Automatic / Distance, shown for Setback),
  *Setback distance* (shown for Distance, default 1 mm). The dialog edits the common distance;
  per-corner setbacks of an edited record are kept. Previews stay preview jobs with S11's busy
  feedback.

**Done-when evidence** (`crates/amg-features/tests/solid_fillet_sol21.rs`, `--features occt`).
1. `dw1_the_corner3_subset_with_setback_reaches_kh19s_rate`: the 23 `corner3` cases through
   `solid.fillet` with `CornerType::setback()`: **22/23 pass (95.7 %)**, the same as KH-19's
   hardened chain on the same cases (22/23; the one failure, `cube-all-edges-r5-sphere`, fails
   both). 18 cases / 40 corners get setback patches (G0 ≤ 1.1e-7 mm, G1 ≤ 0.0009° to the
   faces around, ≤ 0.22° between quads, at 50 samples). 4 cases
   (`prism_mixed_edges-0012/-0027/-0031`, `cube-all-edges-r4p9`) are out of the patch scope and
   pass with rolling-ball corners and the warning. Patched-case compute 273 ms to 3.0 s
   (8-corner cubes 2.4–3.0 s).
2. `dw2_tnp27_the_setback_corner_patch_survives_a_height_edit`: TNP-27's box, edges and r 5
   with setback on; one probe per patch face (6 quads), box height 40 → 50: **6/6 Ok +
   Exact**, each the quad recomputed at the moved corner (worst centroid 7.81e-13 mm, area
   2.69e-12 mm²). `tnp27s_default_corner_is_still_the_rolling_ball_sphere` and the unchanged
   TNP corpus keep the golden's Sphere expect.
   *Amended (coordinator, 2026-12-03):* the row said "TNP-27 still meets its `expect` with
   setback on", but that `expect` names a Sphere face (centroid (97.5, 2.5, 47.5), area
   39.27 mm²). A setback corner has no sphere (it is 6 B-spline quads), so the expect can't
   hold to the letter. The Done-when now asks for the same scenario on every patch face.

Further tests: dialog schema, v1 → v2 migration and round trip, automatic vs. given setbacks
(cube r 2: rolling ball 7949.835 mm³, automatic setback 7949.282, 4 / 6 / 9 / 12 mm
7946.437 / 7939.381 / 7920.461 / 7889.468), misfits (1 mm: "below the smallest that fits …
2.500 mm"; 25 mm: "above the largest … 19.800 mm"), per-corner override, out-of-scope
fallback, cancellation, and `crates/amg-brep/tests/robust_fillet_setback.rs` for the kernel
API. App: `crates/amg-ui/tests/solid_fillet.rs` drives the dialog on a 40 mm box corner
(r 5): rolling-ball preview 156 ms; Setback preview 320 ms as a job with the busy feedback
shown, slowest UI frame 1.4 ms; 2 mm shows "smallest that fits"; 9 mm previews in 337 ms and
OK adds one `solid.fillet` (distance promoted to a parameter) with 6 patch quads.

**Busy feedback (measured).** 12-edge cube r 1 (8 setback corners): full compute 2.44–2.64 s
(job, progress, cancel); preview 1.50–1.55 s, within the 2 s preview deadline. Previews skip
the corner patches' G1 measurement as they skip BRepCheck (S20 Interface changes); before
that the preview took 2.17 s and missed the deadline.

**Deviations.**
- `tests/solid_fillet.rs::setback_corners_and_empty_selections_fail_cleanly` asserted SOL-05's
  `NotYet` placeholder for `CornerType::Setback`; it now asserts the empty-selection field
  error with setback on (the only edit to an existing test).
- Setback data lives in `CornerType::Setback { .. }` (not new `Fillet` fields), so existing
  `Fillet { sets, tangent_chain, corner }` literals compile unchanged.
- One distance for all three blends of a corner (Fusion's single setback value). The smallest
  allowed is KH-19's automatic setback, since the patch needs the blends' full section ends.
- Setback fillets widen the robust chain's volume bounds by 2·sb³ per corner (the rolling-ball
  bounds rejected 9 mm setbacks).

**Leftovers.**
- Default (rolling-ball) fillets that fall to KH-19's patch path still name the patch quads
  from the vertex and can be `Ambiguous` after an edit that moves the corner. The role-only
  naming would fix it but changes rolling-ball names (left as is by decision).
- Per-corner setbacks have no dialog UI (vertex picks in the dialog); they are kept and
  editable in the record. Setback corners on curved edges or non-planar faces (outside KH-19's
  scope) fall back to rolling ball; setbacks at 4+ edge vertices are not done.
- 8-corner setback computes take 2.4–3.0 s (G1 check ~0.9 s, sewing and history ~0.5 s).

### 2026-12-05 - SOL-32 revolve dialog keeps the taper on edit (lane A)

**What landed.**
- `solid/revolve/dialog.rs`: `build_side` takes the side it replaces (`old: Option<&ExtentSide>`)
  and keeps its `taper` (an `Expr::Param` or a non-zero inline value survives); a side that did
  not exist before gets `0 deg`. Side 1 passes the feature's current side 1 (`old`'s, or
  `Revolve::full`'s `0 deg` for a new feature), side 2 passes `old`'s side 2 (`None` when the
  edit turns a one- or symmetric-sided revolve into a two-sided one, so the new side starts at
  `0 deg`). A symmetric revolve now sets only `side1.extent`, keeping side 1's taper. No change
  to the dialog schema, `read`, the feature data or recompute.
- Tests (`crates/amg-features/tests/solid_revolve.rs`, dialog/data tests, every build):
  `sol32_edit_keeps_a_param_bound_taper_and_round_trips_byte_identical` (DW1: a two-sided
  revolve with `Expr::Param` tapers on both sides keeps them after `build(read(f), Some(f))`, which
  is byte-identical FeatureBox JSON, and after an edit of side 1's or side 2's angle; a symmetric
  revolve with an inline `5 deg` taper round-trips byte-identically and keeps it after an angle
  edit) and `sol32_a_new_revolve_and_a_new_second_side_get_a_zero_taper` (DW2: `old = None` gives
  `0 deg` for one side, two sides and symmetric; an edit adding side 2 keeps side 1's bound taper
  and gives side 2 `0 deg`).
- DW3: `KNOWN_ASYMMETRIC` in `crates/amg-script/tests/features.rs` is now empty (lane E's test,
  the one-line change the row asks for); SCR-02's `dw2` passes with every dialog kind symmetric.

**Survey of the other dialogs** (the same pattern: a feature value with no dialog field
overwritten on edit). Every `DialogRegistration` in amg-features (`solid`, `construct`,
`implicit`; no other module registers dialogs) was read. Four cases, filed as **SOL-33** and
not fixed here (each is a different fix, not the revolve's few lines):
- `solid.hole`: `build` ignores `old`; `Extent::ToObject { extend: false }` is hard-coded (the
  dialog has no extend field). A bool, so not parameter-bound, but a scripted `extend: true` is lost.
- `solid.fillet` (variable radius): only the first and last radius are fields; `build` rewrites
  the points as `at = 0` / `at = 1`, dropping middle points and non-0/1 or bound `at` values.
- `solid.pattern` / `solid.mirror`: `PatternObjects::Occurrences` has no dialog fields and reads
  as an empty body selection, so an edit replaces the occurrences with `Bodies([])`.
- `solid.align` `from` and `solid.move` point-to-point `from` / `to`: read through
  `RefInput::entity()`, so an origin reference reads as an empty selection; an edit drops it
  (align) or refuses with "select a point" (move).
Checked and fine (old cloned or every field shown): extrude (taper and extend are fields), sweep,
pipe, loft (mapping reset on section change is deliberate), chamfer, the other fillet fields,
the other move types (a free move keeps `old`'s matrix), silhouette split, combine, draft, emboss, coil, boundary fill, scale, the
primitives, rib, web, shell, thicken, the split / surface tools, offset / replace / delete face,
thread (class derived from size), the `construct.*` and `implicit.*` dialogs.

**Deviations.** None. **Leftovers.** SOL-33 (above).

### 2026-12-05 - SOL-33 the other dialogs keep their hidden values on edit (lane A)

**What landed.** Each of the four cases keeps `old`'s value when editing; the dialog schemas are
unchanged except that (d) now shows an origin reference instead of an empty selection.
- (a) `solid/hole/dialog.rs` `build`: the to-object extent takes `extend` from `old` when `old`
  extends to an object (`Extent::ToObject { extend: true }`); a new hole, and an edit that turns
  a distance or through-all hole into a to-object one, get `extend: false` as before. The target
  and offset may change; the extend stays (it is a mode of the hole, not of the target).
- (b) `solid/fillet/dialog.rs` `variable_points`: an edit of a variable fillet keeps its point
  list (middle points, every `at`, bound or not) and sets only the first point's radius from
  "Start radius" and the last point's from "End radius"; a one-point law takes whichever of the
  two radii changed. A new variable fillet, or a constant / chord fillet switched to variable,
  gets the two points at `0` and `1` as before.
- (c) `solid/pattern/dialog.rs` `keep_hidden_objects`: `PatternObjects::Occurrences` (and, for
  the mirror, which has no face field, `Faces`) still read as an empty body selection; `build`
  turns an empty body selection back into `old`'s occurrences (or the mirror's faces). Picking
  bodies, typing feature ids or picking faces replaces them. No occurrence dialog field was
  added: an occurrence `Pattern` / `Mirror` feature never computes (recompute refuses it, the
  SOL-24 component builders `component::pattern_occurrences` / `mirror_occurrences` are the way
  occurrences are patterned), so it only exists as script data. Note that the UI's own field
  check (`min: 1` on the shown body selection) still keeps OK disabled when such a feature is
  opened from the timeline; editing it is a script operation. If occurrence patterns ever become
  timeline features, the dialog needs an occurrence object type with an `OCCURRENCE` selection
  (a follow-up then, not filed now).
- (d) `solid/moves/dialog.rs`: a `RefInput::Origin(o)` shows as the picked `EntityRef::Origin(o)`
  (the selection the UI makes when the origin is clicked; `EntityFilter::admits` counts it as
  the construction point / axis / plane the fields accept) for the align's `from` and the
  point-to-point move's `from` / `to`; `build` (`kept_ref`) keeps `old`'s `RefInput` when the pick is the one `old`
  shows, so an unchanged origin stays `RefInput::Origin` (byte-identical), and any other pick is
  stored as `RefInput::Ref(picked)` as before. Also fixed here, the same bug: an align **to** the
  origin point (`to: RefInput::Origin(Point)`, which the target choice does not list) read as the
  XY plane; it now reads as a picked target and is kept.
- Tests: `crates/amg-features/tests/solid_dialog_sol33.rs` (dialog/data tests, every build), one
  per case and per Done-when item: `sol33_a_hole_keeps_its_extend_on_edit`,
  `sol33_b_a_variable_fillet_keeps_its_points_on_edit` (three points, `Expr::Param` middle `at`,
  non-0/1 ends), `sol33_c_a_pattern_and_a_mirror_of_occurrences_keep_them_on_edit`,
  `sol33_d_an_align_from_an_origin_point_keeps_it_on_edit` (to an origin plane, a vertex and the
  origin point), `sol33_d_a_point_to_point_move_from_and_to_origin_points_keeps_them_on_edit`
  (DW1: `build(read(f), Some(f))` is byte-identical FeatureBox JSON, and an edit of a shown field
  (offset / diameter / target, start / end radius / tangent chain, count / plane, angle / flip,
  copy / bodies / the other point) keeps the hidden value; a new pick replaces it), and
  `sol33_a_new_hole_to_an_object_does_not_extend`, `sol33_b_a_new_variable_fillet_gets_points_at_0_and_1`,
  `sol33_c_a_new_pattern_and_mirror_take_the_picked_bodies`,
  `sol33_d_new_aligns_and_moves_store_picks_as_before` (DW2: `old = None` builds what it built
  before). The five DW1 tests fail on the code before this WP (checked); the DW2 ones pass on
  both.
- DW3: `cargo nextest run -p amg-features` 696/696 (1 skipped), the occt tests of the touched
  kinds (`solid_moves`, `solid_hole`, `solid_fillet`, `solid_pattern`, `solid_pattern_sol23`, with `--features occt`: 108/108)
  pass, SCR-02's `crates/amg-script/tests/features.rs` 8/8 (`dw2` included; `KNOWN_ASYMMETRIC`
  stays empty, no change needed). No goldens changed.

**Deviations.** (d) shows the origin reference in the existing selection field rather than
keeping a hidden value, the pattern the hole, boundary-fill and construction dialogs already
use; for a new feature a picked origin is still stored as `RefInput::Ref`. The align-to-origin-
point read is an extra fix of the same kind. **Leftovers.** None filed; the occurrence-dialog
note under (c) only applies if occurrence patterns become timeline features.

## Interface changes

### 2026-11-30: UI-26 (lane D, S11) - additive change in `amg_features::dialog`
- `FieldSpec` gains `drag_range: Option<DragRange>`: the values a drag-to-change on an expression field may reach (canonical units; `integer` for counts). Set for the pattern counts and path start, the fillet / chamfer radii and distances, shell and thicken thickness, the scale factors and (S05) the construction path fraction. Schema consumers that only read fields need no change; feature validation is unchanged.

### 2026-11-30: SOL-11 (lane A) - additive changes for the loft dialog
- `amg_features::dialog` (S04-owned, consumed by S11): `DialogGuides { lines, points, notes }`,
  `GuideRegistration { kind, guides }` (inventory) and `guides(kind)`. A feature kind may
  register live viewport guides for its open dialog; `solid.loft` registers its correspondence
  lines and twist read-out. Existing registrations need no change.
- `amg_features::solid::sweep::path` is `pub(crate)` (was private) so the loft reuses its curve
  resolution (`Seg`, `Chain`, `resolve_curves`). No behaviour change.
- Loft data: `LoftSection` gains `more: Vec<EntityRef>` (serde default, skipped when empty):
  further curves of a chain section that chain selection does not reach. The other Interfaces
  types are as specified; `LoftSection::of`, `Loft::through`, `Loft::correspondence`,
  `Loft::compute_classified`, `loft::{loft_policy, warning_message, CENTERLINE_PER_GAP}` and
  `loft::harness::{run_loft, correspondence, LoftRun, LoftRunError}` are new public items.

### 2026-12-01: SOL-13 (lane A) - rib and web
- New public items in `amg_features::solid` (S04-owned): `rib::{Rib, Web, RibDepth, RibMode}` as
  in the Interfaces, re-exported from `solid`, plus `Rib::new` and `Web::new` (centred, to next,
  normal to the sketch). Kinds `solid.rib` / `solid.web` (v1), tool and dialog registrations.
  No other API changes; the rib reuses the crate-visible `extrude::{fuse_group, compound_of}`
  and `extrude::sides::{name_sweep, corners, far_along}` unchanged.

### 2026-12-01: SOL-27 (lane A) - additive changes for the surface tools
- New public items in `amg_features::solid`: `surface::{Patch, PatchContinuity, Stitch,
  Unstitch, ReverseNormal, STITCH_TOLERANCE}` (re-exported at `solid::`), with `Patch::new` and
  `Stitch::new`. `solid::face_ops::{face_inputs, picked_faces, emit_modified}` are `pub(crate)`
  (were private); no behaviour change.
- The Interfaces' `Continuity` (R-S04-9) is `amg_brep::Continuity` in `amg_brep::opts`, with
  the same variants.

### 2026-12-01: SOL-14 (lane A) - boundary fill and dialog check lists
- `amg_features::dialog` (S04-owned, consumed by S11): `CheckItem { label, outline, key }`,
  `CheckListRegistration { kind, title, field, inputs, items, checked, set, none_checked }`
  (inventory) and `check_list(kind)`. A kind may show a list of check boxes whose items come from
  the model (listed in a job when `inputs` change), drawn in place of its storage `field`, with
  outlines in the viewport; `solid.boundary_fill` registers its cells. Existing registrations need
  no change. The generic dialog's support is S11's (Interface changes 2026-12-01, SOL-14).
- New public items in `amg_features::solid` (S04-owned): `boundary_fill::{BoundaryFill, CellRef}`
  as in the Interfaces (re-exported from `solid`) plus `BoundaryFill::{new, cells}` and the
  `boundary_fill::cells` module (`Cell`, `CellMatch`, `CellMiss`, `enumerate`, `match_cell`,
  `match_cells`, `cell_distance`, `solid_fingerprint`, `outline`). `CellRef` gains `tools`
  (additive, serde default). Kind `solid.boundary_fill` (v1), tool and dialog registrations.
  Reuses the crate-visible `split::{split_tool, SplitTool, tool_dependency}` and
  `common::{follow, finish_naming, identity_result, with_job}` unchanged. No `amg-brep`, `amg-doc`
  or dependency change.

### 2026-12-01: SOL-12 (lane A) - hole, standards, busy feedback
- New public items in `amg_features::solid` (S04-owned): `hole::{Hole, HolePlacement, HoleType,
  Fit, TapType, DrillPoint, CosmeticThread, cosmetic_threads}` and `standards::{ThreadStandard,
  ThreadSize, ThreadRow, rows, lookup, iso68_derived, INTERNAL_CLASSES}` as in the Interfaces (the
  hole types and `ThreadSize` re-exported from `solid`), plus `Hole::simple`, `Fit::column`,
  `TapType::size`, `ThreadStandard::label`, `ThreadSize::iso` and `CosmeticThread::feature`.
  Kind `solid.hole` (v1), tool and dialog registrations. `amg-features` takes `toml` as a regular
  dependency (workspace entry; THIRD_PARTY.md row updated). No `amg-brep` or `amg-doc` change.
- S11 / lane D (`amg-ui` framework; minimal and additive, flagged for review):
  - `widgets::DialogFrame::busy(bool)`: OK reads "Computing…" with a spinner next to it. The
    generic feature dialog sets it while its preview is pending or computing (the OK text of UI-29
    Done-when 2; UI-29 itself stays Todo).
  - Status bar: a spinner while the active document recomputes (not for other jobs: UI-29 adds
    those with its 150 ms grace; a spinner per job broke `shell::job_notifier_…`'s `Harness::run`).
  - `widgets::ChoiceField::icons(&[Option<IconId>])`: icons in a button row. The generic dialog
    passes the `ChoiceOption::icon_svg` icons, which `feature_dialog::register_generic` registers
    as `feature_dialog::option_icon(kind, field, option)` (`opt-<kind>-<field>-<option>`).
  - UI-24: pictogram `solid-hole` (`gen_cmd_icons.py`, `assets/icons/cmd/solid-hole.svg`,
    `icons::cmd::SOLID_HOLE` in `FEATURE_SET`).

### 2026-12-02: SOL-25 (lane A) - thread feature, UNC/UNF
- New public items in `amg_features::solid` (S04-owned): `thread::{Thread, FaceAxis, face_axis,
  thread_faces}` (`Thread` re-exported from `solid`), `Thread::{new, modeled}`; `Thread` has
  `standard: Option<ThreadStandard>` and `flip: bool` beyond the Interfaces (serde default).
  `standards::{infer, unr_minor, INFER_REL, MM_PER_INCH, EXTERNAL_CLASSES,
  UNIFIED_INTERNAL_CLASSES, UNIFIED_EXTERNAL_CLASSES}`, `ThreadStandard::{ALL, is_unified,
  classes, default_class}`, `ThreadSize::find`. `rows(Unc | Unf)` is no longer empty.
  `cosmetic_threads` also lists cosmetic `solid.thread` faces. Kind `solid.thread` (v1), tool and
  dialog registrations. Hole dialog gains the fields `size_unc`, `size_unf`, `class_unified`.
  No `amg-brep`, `amg-doc` or dependency change.
- S11 / lane D (`amg-ui` framework, additive): UI-24 pictogram `solid-thread`
  (`gen_cmd_icons.py`, `assets/icons/cmd/solid-thread.svg`, `icons::cmd::SOLID_THREAD` in
  `FEATURE_SET`).

### 2026-12-02: SOL-19 (lane A) - coil and pipe
- New public items in `amg_features::solid` (S04-owned): `coil::{Coil, CoilSize, CoilSection,
  SectionPosition, MAX_REVOLUTIONS, MAX_SPIRAL_REVOLUTIONS}` and `pipe::Pipe` as in the
  Interfaces (re-exported from `solid`), plus `Coil::new`, `Pipe::along` and the
  `CoilSection` measures (`radial_extent`, `axial_extent`, `area`, `centroid_out`, `inset`).
  Kinds `solid.coil`, `solid.pipe` (v1), tool and dialog registrations. New variant
  `SolidError::CoilSelfIntersects` (the enum is `#[non_exhaustive]`).
- Crate-visible only, no behaviour change: `sweep::{wire_tags, tagged, generated_faces,
  FaceName, named, sweep_error, combined, self_intersects, check_self_intersection, ranks}`,
  the `primitive::dialog` module with `PLANES`, `preselected_frame`, `preselected_target`,
  `value`, `frame_of`, `arrow`, and `PrimitiveFrame::{exprs, exprs_mut}` are `pub(crate)`.
- No `amg-brep`, `amg-doc` or dependency change (S02 unchanged; BREP-11's `helix` and
  `PipeOpts::tol` used as they are). `amg-nurbs` (already a dependency) interpolates the spiral.
- S11 / lane D (`amg-ui` framework; minimal and additive): UI-24 pictograms `solid-coil` and
  `solid-pipe` (`gen_cmd_icons.py`, `assets/icons/cmd/solid-{coil,pipe}.svg`,
  `icons::cmd::{SOLID_COIL, SOLID_PIPE}` in `FEATURE_SET`). Running `gen_cmd_icons.py` today
  also rewrites `mesh-wall-thickness.svg` (a pre-existing drift; that file was left as it is).

### 2026-12-02: SOL-22 (lane A) - silhouette split
- New public items in `amg_features::solid` (S04-owned): `SilhouetteSplit` (re-exported from
  `solid`, with `SilhouetteSplit::new(body, view)`), kind `solid.silhouette_split` (v1), dialog
  registration. New variant `SolidError::NoSilhouette` (the enum is `#[non_exhaustive]`).
- Crate-visible only: `split::body::split_participant` (SplitBody's split, order and naming,
  now shared), `split::silhouette::fit_plane`.
- `amg-brep` / `amg-occt-sys`: R-S04-4 as S02's Interface changes (2026-12-02) record.
- S11 / lane D (`amg-ui` framework; minimal and additive): UI-24 pictogram
  `solid-silhouette-split` (`gen_cmd_icons.py`, `assets/icons/cmd/solid-silhouette-split.svg`,
  `icons::cmd::SOLID_SILHOUETTE_SPLIT` in `FEATURE_SET`). No other UI code.
- No new dependency; `THIRD_PARTY.md` unchanged.

### 2026-12-03: SOL-21 (lane A) - setback corners
- `amg_features::solid` (S04-owned): `CornerType::Setback` gains fields (`distance`,
  `corners`), `CornerType::{setback, setback_of, is_setback}`, `CornerSetback` (re-exported),
  `fillet::fillet_migrate`, `fillet::harness::run_fillet_with`; `solid.fillet` record v2.
- S20 / `amg_brep::robust` (additive, recorded in S20's Interface changes 2026-12-03):
  `fillet::{setback, setback_corners}`, `corner::{Setbacks, CornerLimits}`; previews skip the
  corner patch's G1 measurement (BRepCheck off).
- No `amg-ui` framework change (the dialog is schema-only); no new dependency, `THIRD_PARTY.md`
  unchanged.
