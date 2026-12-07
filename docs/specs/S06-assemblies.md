# S06 — Components, assemblies & joints

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 (components) / P1 (joints) / P2 (motion) |
| **Crates** | `amg-doc` (component tree commands, placements, `amg-doc::joints` data + solver), `amg-features::assembly`, `amg-ui::assembly` (lane E, owner 2026-11-09, QUESTIONS #60) |
| **Lane** | E |
| **Depends on** | S01 (DOC-05 commands, DOC-06 naming, DOC-09 events, DOC-12 recompute job); S02 (BREP-02 `Shape::transformed`, BREP-08 tessellation for contact); S03 (SK-03 `solve::system` layer, `numeric_rank`); S05 (CON-03 `construct::resolve` for joint origins); S07 (MESH-03 BVH for contact); S11 (UI-05/06/07/21 framework) |
| **Parity** | Assemblies section of `03-fusion-parity.md` |

## Summary
Fusion-style multi-component designs inside one file: components with occurrences, an
active-component editing context, joints with DOF and limits, a 3D joint solver with drag,
as-built joints and rigid groups, motion links, drive joints, motion studies and contact sets.
Linked external designs come later (P3). The design note is
[`docs/notes/assemblies.md`](../notes/assemblies.md); this spec states the decisions and the
contract, the note has the reasoning, prior art, math and budgets.

## Scope
**In:**
- Component tree editing: new component, new occurrence of a component (copy/paste), delete
  with cascade, reparent, ground, rename, visibility; active component.
- Solved placements in evaluated state and the world-transform queries other lanes use
  (`Evaluated::body_to_world`, `instances`).
- "Create components from bodies" and moving bodies between components.
- Move/rotate occurrences (gizmo, point to point).
- Joint origins, the seven Fusion joint types, offsets, flip, limits and rest values, joint
  origin features.
- The joint solver, the assembly stage of recompute and joint-aware drag.
- As-built joints, rigid groups, motion links, drive joints, motion studies, contact sets.

**Out:**
- STEP assembly import/export: S12 IO-06 (uses ASM-01 commands).
- Component patterns and mirror, "New component" body op, cross-component participants: S04
  SOL-24 (uses ASM-01/02).
- Mass properties and interference over assemblies: S05 INS-10, INS-04 (use ASM-01 queries).
- Exploded views and animation: S19 LAT-03.
- Physics (dynamics, forces, sliding contact). Motion is kinematic only.
- "Make independent" copies of a component definition (needs feature duplication with
  reference remapping; not planned).

## Design
Full detail and reasoning in [`docs/notes/assemblies.md`](../notes/assemblies.md).

### 1. Data model
- **Geometry lives in component space** (note §1). A component's bodies are evaluated in its
  own coordinates; each occurrence places them. This is already how DOC-03 works
  (`EvalBody::component`, cache key hashes the context id, not transforms), so moving an
  occurrence never recomputes the moved component's features.
- **Occurrence transforms are rigid or mirrored** (orthonormal linear part, `|det| = 1` within
  1e-9). Scale is refused (`ModelError::InvalidValue`).
- **Authored vs evaluated** (note §2). Authored positions come in three layers (§2):
  `Occurrence::transform` (base), Capture Position timeline nodes (applied in timeline order)
  and pending moves (`Design::pending_positions`, on top at the marker). `Evaluated::placements`
  is the position after the assembly stage, seeded from all three. Display, picking, measure,
  INS-04/INS-10 and IO-06 export use placements. Features that read another component through
  `EntityRef::InContext` see the *captured* position at their own timeline index (base +
  capture nodes before them, never pending moves). That keeps recompute acyclic and
  deterministic, and a move never re-runs a feature.
- **Paths.** `OccPath = Vec<OccurrenceId>` from a component downward (the existing
  `Design::occurrence_paths` and `EntityRef::InContext` already use `Vec<OccurrenceId>`). World
  queries take paths from the root.
- **Active component** is session state of the `Document` (not undoable, not saved, root on
  open). The UI uses it as `AddFeature::context`. Fusion records the context per feature; so
  does `FeatureNode::context`.
- **Delete cascade.** Deleting the last occurrence of a component deletes the component, its
  sub-components that have no other occurrence, and every timeline feature whose context is
  one of them, in one command (through the existing `DeleteFeatures` path, so model parameters
  are converted as usual). Features elsewhere that referenced them get `Error` with an
  upstream/resolve cause.

### 2. Moving occurrences: pending positions, Capture Position, Revert (QUESTIONS #59)
Fusion's model (owner, 2026-11-09; detail and reasoning in note §3):
- **Pending.** Every interactive move (Move tool, joint-aware drag, Drive Joints, rest values,
  motion-study "use this frame") ends in one `Command::SetPendingPositions` (one undo entry per
  move). Pending moves are authored state (`Design::pending_positions`): undoable, saved in
  `design.json` and the crash journal, shown in the viewport (they seed the assembly stage), but
  invisible to features (in-context refs read captured positions only).
- **Capture Position** (`Command::CapturePositions`) adds one timeline node
  `assembly.capture_position` at the marker holding the solved placements and joint states of
  every pending (and out-of-date) occurrence, and clears pending. Features after the node see
  those positions; rolling the marker before it, suppressing or deleting it brings the earlier
  positions back (Fusion: editing a captured position affects everything after it).
- **Revert** (`Command::RevertPositions`) clears pending: occurrences go back to their last
  captured position (latest capture node before the marker, else the base transform) and the
  joints re-solve. Undoable, no dialog (as in Fusion).
- **Prompt.** Starting a position-dependent action while moves are pending (Joint Origin, a
  feature with an in-context pick, moving the timeline marker, reordering or editing a node)
  asks "Capture Position / Revert / Cancel" (Fusion: "Capture Position / Continue"). The
  `SetMarker` command itself drops pending moves in the same undo entry, so headless use is
  deterministic (Fusion also loses uncaptured positions on rollback).
- **Joints need no capture.** A joint is a timeline node and the solver places its
  occurrences. Joint creation (ASM-11) commits `AddFeature` plus `SetOccurrenceTransforms`,
  which writes the snap into the layer effective at the marker (latest capture node listing the
  occurrence, else the base transform), so no Position panel appears after creating a joint.
  Editing a joint or recomputing while moves are pending keeps them as seeds; the solver
  satisfies the joints from there.
- **Grounding.** Grounded occurrences cannot get pending moves. Grounding an occurrence that
  has one keeps it at the pending position (still pending until captured or reverted).
- **Out of date.** When a geometry edit moves a joint origin, solved placements differ from
  the captured seeds; the root shows "positions out of date", whose action is Capture Position.
- **Direct mode** has no timeline: moves commit at once (`SetOccurrenceTransforms` on the base
  layer) and there is no pending state.

### 3. Joints are timeline features
Joints, as-built joints, rigid groups, motion links and joint origins are features in
`amg-features::assembly` (note §4). They resolve their origins (DOC-06 + CON-03) to frames in
component space and return an `AsmItem` in the new `FeatureOutput::assembly`. They read no
placements, and list `Dependency::Entity(target)` for the inner target of each origin, so
moves never re-run them. `Component::joints` stays empty (kept so files load; removed at the
next `FORMAT_VERSION` bump).

### 4. Joint origins and joint types
- A joint origin is a frame on geometry: path, snap (`OriginAt`: vertex, edge start/mid/end,
  circle centre, face centre, axis point, construction entity, component origin, picked point),
  and `Align` (flip, angle, offset x/y/z as `Expr`, optional x-axis reference). z comes from the
  geometry; x follows the deterministic rule of note §5.1 (projection of component +X, else +Y).
- Joint types and their residual rows: note §5.2. Rigid 0 DOF, revolute 1, slider 1,
  cylindrical 2, pin-slot 2, planar 3, ball 3. Joint values (θ, d, …) are extracted from the
  relative frame and unwrapped against the stored joint state.
- Limits `{min, max, rest}` per value as `Expr`. Enforced by the solver; `rest` is applied when
  a drag of that joint ends.
- Joint states (authored): last unwrapped values, layered like positions (base
  `Design::joint_states`, capture nodes, pending) and written by the same command as the move.
  Needed for angles beyond ±π and for motion links (note §5.5).

### 5. Joint solver and assembly stage (`amg-doc::joints`)
- Maximal coordinates: one rigid pose per unknown, SE(3) increments applied on the left with a
  retraction after each step; analytic Jacobians (note §6.1).
- Built on `amg_sketch::solve::{EquationSystem, Residual, numeric_rank}`; the LM loop is our own
  because `NativeSolver`'s pipeline is crate-private and additive-only. `nalgebra` stays inside
  `amg-doc` (ADR-006).
- Decomposition (note §6.2): per context component, bottom-up; rigid joints and rigid groups
  substituted as clusters; independent connected components. A component placed twice is
  solved once (its copies move alike).
- Seeded from `Design::seed_transform` (captured at the marker, overridden by pending); damped min-norm LM (under-constrained parts move as little as
  possible); limits by active set; DOF by numeric rank; per-joint diagnostics become
  `Health::Warning` on the joint node (note §6.3).
- Assembly stage after the timeline pass: collect `AsmItem`s, key them, solve, store placements
  (note §7). Deterministic: 100 runs give bit-identical placements.
- Drag (`AsmDrag`, note §6.4): weighted min-norm step toward the cursor in the constraint
  null space, Newton projection, limit clamp, optional contact. Synchronous on the UI thread up
  to 2 000 unknowns, a job above.

### 6. Motion and contact
- Motion links: residual between two joint values with a ratio from two `Expr`s and a reverse
  flag (note §8.1).
- Drive joints: a tool that sets one value with a temporary row; OK gives a pending move.
- Motion study: `ExtRecord` `assembly.motion_study` with per-joint keyed values over steps;
  playback frames are computed by a job and not saved; "use this frame" turns the shown frame
  into a pending move (note §8.2).
- Contact sets: `ExtRecord` `assembly.contact` (Off / Sets / All). Pairs in a set are tested
  with BVH overlap on meshes (solids tessellated by BREP-08, "Fine" preset); a penetrating
  step is bisected to the contact and stopped (note §8.3). Off by default.

### 7. UI (`amg-ui::assembly`)
- Browser: activate radio per component, grounded pin icon, context menus (new component,
  activate, ground, create components from bodies, copy/paste, delete, move to component),
  pending marker on moved occurrences, "positions out of date" badge.
- Position panel in the toolbar (Capture Position, Revert) while moves are pending, and the
  Capture / Revert / Cancel prompt before position-dependent actions (§2).
- Capture Position nodes show in the timeline with a position icon; rename, suppress, delete
  and reorder work as for any node. No edit dialog in v1 (to change one: roll the marker after
  it, move, capture again, delete the old node).
- Tools: Move/Copy for occurrences (triad, point to point, fields), Joint, As-built Joint,
  Joint Origin, Rigid Group, Motion Link, Drive Joints, Motion Study panel, Contact Sets.
  Feature dialogs use S11's generic dialogs where they fit and hand-built tools
  (`EditAction::StartTool`) for picking origins and dragging.
- Overlays: joint glyphs (type icon at the origin, DOF arrows) via RND-07.
- The module is owned by lane E (owner, 2026-11-09, QUESTIONS #60) and uses only the S11
  framework API.

## Interfaces
Provisional Rust signatures. Names can still change during implementation, but other lanes
code against these shapes. Existing items are not repeated; everything here is additive to
the current `amg-doc` code.

```rust
// ===== amg-doc::model / command (ASM-01) =========================================
pub type OccPath = Vec<amg_doc::OccurrenceId>;     // from a component downward; empty = that component

impl Design {
    /// Effective joint state at the marker: pending, else the latest capture node before the
    /// marker, else base (ASM-04; layers from ASM-13).
    pub fn joint_state(&self, joint: FeatureId) -> Option<&JointState>;
    /// ASM-13. Empty after Capture Position, Revert, `SetMarker`, and always in Direct mode.
    pub fn pending_positions(&self) -> &PendingPositions;
    pub fn has_pending_positions(&self) -> bool;
    /// ASM-13: local transform of `o` as seen by timeline node `index`: the base transform
    /// overridden by the capture nodes before `index` (never pending). `index = nodes.len()`
    /// is the end of the timeline.
    pub fn captured_transform_at(&self, o: OccurrenceId, index: usize) -> Option<Transform>;
    /// ASM-13: what the assembly stage seeds from: captured at the marker, then pending.
    pub fn seed_transform(&self, o: OccurrenceId) -> Option<Transform>;
    /// Features whose context is `c`, in timeline order.
    pub fn features_in(&self, c: ComponentId) -> impl Iterator<Item = FeatureId> + '_;
    /// True if `path` walks parent → child starting in `from`.
    pub fn is_valid_path(&self, from: ComponentId, path: &[OccurrenceId]) -> bool;
}

// New `Command` variants (existing NewComponent, RenameComponent, SetOccurrenceTransform and
// SetOccurrenceVisible stay as they are).
pub enum Command {
    /* … existing … */
    /// Another placement of an existing component (copy/paste, STEP shared prototypes).
    AddOccurrence { parent: ComponentId, component: ComponentId, transform: Transform,
                    name: Option<String> },                                    // -> CreatedId::Occurrence
    /// Removes occurrences; a component left without occurrences is deleted with its
    /// features and orphaned sub-components (§1 cascade).
    DeleteOccurrences { occs: Vec<OccurrenceId> },
    /// Reparent; `keep_world` recomputes the transform so the world placement is unchanged.
    MoveOccurrence { occ: OccurrenceId, parent: ComponentId, keep_world: bool },
    SetOccurrenceGrounded { occ: OccurrenceId, grounded: bool },
    SetOccurrenceName { occ: OccurrenceId, name: Option<String> },
    /// A direct, non-pending placement (joint creation snap, scripts, Direct mode), with the
    /// joint states of the joints involved (ASM-04). Writes the layer effective at the marker:
    /// the latest capture node before the marker that lists the occurrence, else the base
    /// transform (ASM-13; base only before ASM-13). Clears pending entries of those occurrences.
    SetOccurrenceTransforms { moves: Vec<(OccurrenceId, Transform)>,
                              joint_states: Vec<(FeatureId, JointState)> },
    /// ASM-13: an interactive move (gizmo, drag, drive, rest, motion-study frame), merged into
    /// `Design::pending_positions`. One undo entry. Refused (`CommandError::Invalid`) for a
    /// grounded occurrence and in Direct mode.
    SetPendingPositions { moves: Vec<(OccurrenceId, Transform)>,
                          joint_states: Vec<(FeatureId, JointState)> },
    /// ASM-13: Capture Position. Adds an `assembly.capture_position` node at the marker (root
    /// context) with these values and clears pending. Built by `joints::capture_command`.
    /// -> CreatedId::Feature
    CapturePositions { moves: Vec<(OccurrenceId, Transform)>,
                       joint_states: Vec<(FeatureId, JointState)>, name: Option<String> },
    /// ASM-13: Revert. Clears pending. Refused (`Invalid`) when nothing is pending.
    RevertPositions,
}

/// ASM-13: pending moves (authored; `#[serde(default)]` on `Design`, saved in `design.json`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PendingPositions {
    pub moves: PMap<OccurrenceId, Transform>,           // local, relative to the parent
    pub joint_states: PMap<FeatureId, JointState>,
}

impl Document {
    /// Session state: the component new features go into (root after open/new).
    pub fn active_component(&self) -> ComponentId;
    /// Emits `DocEvent::ActiveComponentChanged`. Fails if `c` does not exist.
    pub fn set_active_component(&mut self, c: ComponentId) -> Result<(), CommandError>;
}
pub enum DocEvent { /* … existing … */ ActiveComponentChanged(ComponentId),
                     PendingPositionsChanged /* ASM-13: set, captured, reverted or dropped */ }
// `OccurrenceTransformChanged(o)` is also emitted when the *solved* placement of `o` changes.

// ===== amg-doc::eval (ASM-01; solved by ASM-04) ===================================
/// Placements of every occurrence after the assembly stage (= authored before ASM-04).
#[derive(Clone, Debug, Default)]
pub struct Placements { /* occ -> (parent, component, local); component -> occs; crate-private */ }
impl Placements {
    pub fn local(&self, o: OccurrenceId) -> Option<Transform>;            // relative to parent
    /// Product of the locals along `path` (from the root). None if the path is invalid.
    pub fn world(&self, path: &[OccurrenceId]) -> Option<Transform>;
    pub fn len(&self) -> usize;
}
#[derive(Clone, Debug, PartialEq)]
pub struct BodyInstance { pub path: OccPath /* from root */, pub world: Transform }
impl Evaluated {
    pub fn placements(&self) -> &Arc<Placements>;
    pub fn world_transform(&self, path: &[OccurrenceId]) -> Option<Transform>;
    /// S05 request: world transform of `body` seen through `path` (from the root). None if
    /// the path does not end at the body's component.
    pub fn body_to_world(&self, body: BodyId, path: &[OccurrenceId]) -> Option<Transform>;
    /// Every placement of a body (one per occurrence path of its component), path order.
    pub fn instances(&self, body: BodyId) -> Vec<BodyInstance>;
    pub fn asm_diagnostics(&self) -> &[AsmDiagnostic];                    // empty before ASM-04
}

// ===== amg-doc::feature additions =================================================
pub struct FeatureOutput { /* … existing … */ pub assembly: Option<AsmItem> /* ASM-03 */ }
pub enum BodyChangeKind {
    /* … existing … */
    /// The body now belongs to `component` (ASM-09). Geometry is replaced by `geom`
    /// (already expressed in the new component's space).
    Moved { component: ComponentId, geom: BodyGeom, naming: Option<BodyNaming> },
}
pub enum ConstructionGeom { /* … existing … */ Frame(Transform) /* joint origin, ASM-03 */ }

// ===== amg-doc::joints (data: ASM-03; solver + drag: ASM-04; links: ASM-06; contact: ASM-07)
/// A rigid frame (orthonormal, right-handed): columns x, y, z; translation = origin. mm.
pub type Frame = Transform;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum JointKind { Rigid, Revolute, Slider, Cylindrical, PinSlot, Planar, Ball }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum JointAxis { X, Y, Z }
/// One joint value. Units: rad for rotations, mm for slides.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ValueSel { Rotation, Slide, SlideX, SlideY, Pitch, Yaw, Roll }
impl JointKind {
    pub fn dof(self) -> u32;
    pub fn values(self) -> &'static [ValueSel];
}

/// Evaluated joint: frames in the component space of the leaf of each path.
#[derive(Clone, Debug, PartialEq)]
pub struct JointEval {
    pub kind: JointKind,
    pub motion_axis: JointAxis,             // rotation / slide axis of A (Z by default)
    pub slide_axis: Option<JointAxis>,      // pin-slot only; ≠ motion_axis
    pub a_path: OccPath, pub a: Frame,      // "to" side (paths from the joint's context)
    pub b_path: OccPath, pub b: Frame,      // "from" side
    pub limits: Vec<(ValueSel, Limits)>,
}
#[derive(Copy, Clone, Debug, PartialEq, Default)]
pub struct Limits { pub min: Option<f64>, pub max: Option<f64>, pub rest: Option<f64> }
#[derive(Clone, Debug, PartialEq)]
pub struct RigidGroupEval { pub members: Vec<OccPath>, pub relative: Vec<Transform> /* to members[0], captured */ }
#[derive(Clone, Debug, PartialEq)]
pub struct MotionLinkEval { pub a: (FeatureId, ValueSel), pub b: (FeatureId, ValueSel),
                            pub k: f64, pub c: f64 }                   // v_b = k·v_a + c
#[derive(Clone, Debug, PartialEq)]
pub enum AsmItem { Joint(JointEval), RigidGroup(RigidGroupEval), MotionLink(MotionLinkEval) }

/// Unwrapped joint values (authored, `Design::joint_states`).
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct JointState { pub values: Vec<(ValueSel, f64)> }

/// Values of `kind` for frames given in one common space; angles unwrapped to `seed`.
pub fn joint_values(j: &JointEval, a_world: &Frame, b_world: &Frame, seed: Option<&JointState>) -> JointState;
/// Closed-form placement of the "from" occurrence for a tree joint (ASM-03 dialog snap):
/// the new local transform of `b_path[0]` relative to the context.
pub fn snap_placement(j: &JointEval, p: &Placements, ctx_world: &Transform, values: &JointState)
    -> Result<Transform, AsmError>;

#[derive(Clone, Debug, PartialEq)]
pub struct AsmDiagnostic { pub feature: FeatureId, pub issue: AsmIssue }
#[derive(Clone, Debug, PartialEq)]
pub enum AsmIssue {
    NotConverged { residual: f64 }, Overconstrained { residual: f64 }, Redundant, Flipped,
    LimitViolated { value: ValueSel, at: f64 }, BadPath,
}
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
pub enum AsmError {
    #[error("occurrence path is not valid in this component")] BadPath,
    #[error("occurrence {0} is grounded")] Grounded(OccurrenceId),
    #[error("nothing to drag: the occurrence has no free motion")] NoFreedom,
    #[error("joint solve did not converge (residual {0} mm)")] NotConverged(f64),
    #[error("cancelled")] Cancelled,
}

#[derive(Clone, Debug)]
pub struct SolveOptions { pub tol: f64 /* 1e-9 mm */, pub max_iter: u32 /* 50 */, pub limit_rounds: u32 /* 8 */ }
#[derive(Clone, Debug)]
pub struct AsmSolution {
    pub placements: Placements,
    pub states: Vec<(FeatureId, JointState)>,
    pub diagnostics: Vec<AsmDiagnostic>,
    pub dof: Vec<(ComponentId, u32)>,            // remaining DOF per context
    pub stats: AsmStats,
}
#[derive(Copy, Clone, Debug, Default)]
pub struct AsmStats { pub systems: u32, pub unknowns: u32, pub clusters: u32, pub iterations: u32 }
/// The assembly stage (called by the recompute engine; public for tests and tools).
pub fn solve_assembly(design: &Design, items: &[(FeatureId, ComponentId, AsmItem)],
                      seed: &Placements, opts: &SolveOptions) -> AsmSolution;

/// Joint-aware drag (ASM-04) and drive (ASM-06).
pub struct AsmDrag { /* system of the grabbed occurrence's connected component */ }
#[derive(Copy, Clone, Debug)]
pub enum DragTarget { Point(Point3), Pose(Transform) }
#[derive(Clone, Debug)]
pub struct DragFrame { pub placements: Arc<Placements>, pub stopped: Option<Stop>, pub dof: u32 }
#[derive(Clone, Debug, PartialEq)]
pub enum Stop { Limit(FeatureId, ValueSel), Contact(OccPath, OccPath),
                Blocked(FeatureId, ValueSel) /* ASM-06: the mechanism cannot take a driven value further */ }
pub type Drive = (FeatureId, ValueSel, f64);          // ASM-06: value and target, rad or mm
pub const MAX_TURN: f64;                              // ASM-06: largest turn of one sub-step, 10°
/// ASM-06: `SetPendingPositions` (History) or `PlaceOccurrences` (Direct).
pub fn move_command(mode: DesignMode, moves: Vec<(OccurrenceId, Transform)>,
                    joint_states: Vec<(FeatureId, JointState)>) -> Command;
impl AsmDrag {
    /// `grabbed` is a path from the root; `grab` the picked world point.
    pub fn start(design: &Design, eval: &Evaluated, grabbed: &[OccurrenceId], grab: Point3)
        -> Result<AsmDrag, AsmError>;
    pub fn update(&mut self, target: DragTarget) -> DragFrame;
    /// ASM-06: the session of `joint`'s mechanism, for driving (`AsmDrag: Clone`).
    pub fn for_joint(design: &Design, eval: &Evaluated, joint: FeatureId) -> Result<AsmDrag, AsmError>;
    /// ASM-06: drive one joint value to `to` (rad or mm).
    pub fn drive(&mut self, joint: FeatureId, value: ValueSel, to: f64) -> DragFrame;
    /// ASM-06: drives several values together in sub-steps (turns are counted, limits and dead
    /// centres stop it); `tick(fraction)` returns false to cancel.
    pub fn drive_to(&mut self, targets: &[Drive], tick: &mut dyn FnMut(f32) -> bool)
        -> Result<DragFrame, AsmError>;
    pub fn drive_steps(&self, targets: &[Drive]) -> u32;   // the cost of `drive_to`
    pub fn release_drives(&mut self);                      // earlier targets are no longer held
    pub fn unknowns(&self) -> usize;
    pub fn joints(&self) -> impl Iterator<Item = FeatureId> + '_;
    pub fn joint_state(&self, joint: FeatureId) -> Option<JointState>;
    /// ASM-06: what a commit of the current frame stores.
    pub fn moved(&self) -> (Vec<(OccurrenceId, Transform)>, Vec<(FeatureId, JointState)>);
    pub fn finish_driven(self) -> Command;                 // like `finish`, without rest values
    /// ASM-07: stop at contact.
    pub fn set_contact(&mut self, check: Option<Arc<dyn ContactCheck>>);
    /// Applies rest values and returns the commit: `SetPendingPositions` in History mode,
    /// `SetOccurrenceTransforms` in Direct mode (ASM-13).
    pub fn finish(self) -> Command;
}
/// ASM-13: built-in timeline feature "assembly.capture_position" v1. It lives in `amg-doc`
/// (like `core.base`) because the recompute engine reads it directly; it has no inputs and
/// produces no bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CapturePositionFeature { pub moves: Vec<(OccurrenceId, Transform)>,
                                    pub joint_states: Vec<(FeatureId, JointState)> }
/// ASM-13: the Capture Position command for the current state: solved placements (local) and
/// joint states of every pending occurrence and every out-of-date one. None if there is none.
pub fn capture_command(design: &Design, eval: &Evaluated, name: Option<String>) -> Option<Command>;
/// ASM-13: occurrences whose solved placement differs from `Design::seed_transform` by more
/// than the model tolerance (the "positions out of date" badge).
pub fn out_of_date(design: &Design, eval: &Evaluated) -> Vec<OccurrenceId>;

/// Implemented by `amg-features::assembly::contact` (ASM-07).
pub trait ContactCheck: Send + Sync {
    /// First penetrating pair under `p`, in deterministic order, or None.
    fn penetrating(&self, p: &Placements) -> Option<(OccPath, OccPath)>;
}

// ===== amg-features::assembly (ASM-03, ASM-05, ASM-06, ASM-07, ASM-09) =============
pub use amg_doc::joints::{JointKind, JointAxis, ValueSel};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointOrigin { pub path: OccPath, pub at: OriginAt, pub align: Align,
                         pub z_hint: Option<amg_core::Vec3> }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum OriginAt {
    Vertex(EntityRef),
    EdgeStart(EntityRef), EdgeMid(EntityRef), EdgeEnd(EntityRef),
    CircleCenter(EntityRef),
    FaceCenter(EntityRef),
    AxisPoint { face: EntityRef, at: AxisPos },
    PointOnFace { face: EntityRef, uv: [f64; 2] },
    Construction(ConstructionId),
    ComponentOrigin,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AxisPos { Start, Mid, End }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Align { pub flip: bool, pub angle: Expr, pub offset: [Expr; 3], pub x_axis: Option<EntityRef> }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LimitSpec { pub min: Option<Expr>, pub max: Option<Expr>, pub rest: Option<Expr> }

/// Frame of an origin in the component space of the leaf of `o.path`.
pub fn origin_frame(ctx: &RecomputeCtx<'_>, o: &JointOrigin) -> Result<Frame, FeatureError>;
/// Same, for tool previews outside recompute.
pub fn origin_frame_in(design: &Design, eval: &Evaluated, o: &JointOrigin) -> Result<Frame, AsmPrepError>;
/// Keypoints offered while hovering a picked entity (dialog snapping).
pub fn keypoints(design: &Design, eval: &Evaluated, path: &[OccurrenceId], e: &EntityRef) -> Vec<(OriginAt, Frame)>;

/// "assembly.joint" v1.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JointFeature { pub kind: JointKind, pub motion_axis: JointAxis, pub slide_axis: Option<JointAxis>,
                          pub from: JointOrigin, pub to: JointOrigin, pub limits: Vec<(ValueSel, LimitSpec)> }
/// "assembly.joint_origin" v1 → `ConstructionGeom::Frame`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JointOriginFeature { pub origin: JointOrigin }
/// "assembly.as_built_joint" v1 (ASM-05): one origin; the other side's frame is captured.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AsBuiltJointFeature { pub kind: JointKind, pub motion_axis: JointAxis, pub slide_axis: Option<JointAxis>,
                                 pub origin: JointOrigin, pub other: OccPath, pub captured: Frame,
                                 pub limits: Vec<(ValueSel, LimitSpec)> }
/// "assembly.rigid_group" v1 (ASM-05).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RigidGroupFeature { pub members: Vec<OccPath>, pub relative: Vec<Transform> }
/// ASM-05 builders: capture from the displayed (solved) placements; paths from the root.
pub const AS_BUILT_JOINT_KIND: &str = "assembly.as_built_joint";
pub const RIGID_GROUP_KIND: &str = "assembly.rigid_group";
pub fn as_built_joint(design: &Design, eval: &Evaluated, context: ComponentId, kind: JointKind,
                      origin: &JointOrigin, other: &[OccurrenceId]) -> Result<AsBuiltJointFeature, AsmPrepError>;
pub fn rigid_group(design: &Design, eval: &Evaluated, context: ComponentId, members: &[OccPath])
    -> Result<RigidGroupFeature, AsmPrepError>;
/// "assembly.motion_link" v1 (ASM-06).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MotionLinkFeature { pub a: FeatureId, pub a_value: ValueSel, pub b: FeatureId, pub b_value: ValueSel,
                               pub ratio_a: Expr, pub ratio_b: Expr, pub reverse: bool,
                               pub v_a0: f64, pub v_b0: f64 }
pub const MOTION_LINK_KIND: &str = "assembly.motion_link";
/// The link as the displayed positions are, 360 deg / 10 mm per side (ASM-06).
pub fn motion_link(design: &Design, eval: &Evaluated, a: (FeatureId, ValueSel), b: (FeatureId, ValueSel))
    -> Result<MotionLinkFeature, AsmPrepError>;
/// "assembly.bodies_to_components" v1 (ASM-09). `transform` maps the body from its old
/// component space into `to`'s, captured by the builder (`world(to)⁻¹ · world(old)`), so the
/// body moves with its new component afterwards and occurrence moves recompute nothing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BodiesToComponentsFeature { pub moves: Vec<BodyMove> }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BodyMove { pub body: BodyId, pub to: ComponentId, pub transform: Transform }
pub const BODIES_TO_COMPONENTS_KIND: &str = "assembly.bodies_to_components";

/// Commands for one "Create Components from Bodies" transaction (ASM-09).
pub fn components_from_bodies(design: &Design, eval: &Evaluated, bodies: &[BodyId])
    -> Result<Vec<Command>, AsmPrepError>;
/// Commands for "move body to component" (ASM-09).
pub fn move_bodies(design: &Design, eval: &Evaluated, bodies: &[BodyId], to: ComponentId)
    -> Result<Vec<Command>, AsmPrepError>;
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
pub enum AsmPrepError {
    #[error("body {0:?} does not exist")] NoBody(BodyId),
    #[error("component {0} does not exist")] NoComponent(ComponentId),
    #[error("target component is placed {0} times; pick one occurrence")] AmbiguousTarget(usize),
    /// ASM-09: the body's own component is placed more than once.
    #[error("body {body:?} is shown {placements} times; its component must be placed once")]
    AmbiguousSource { body: BodyId, placements: usize },
    #[error(transparent)] Resolve(#[from] amg_doc::ResolveError),
    /// ASM-09: the design refused a built command (dry run on a copy).
    #[error(transparent)] Command(#[from] amg_doc::CommandError),
    #[error(transparent)] Asm(#[from] amg_doc::joints::AsmError),   // added with ASM-03/04
    #[error("{0}")] Invalid(String),                                 // ASM-05: a built feature fails validation
}                                                                   // #[non_exhaustive]

pub mod motion {           // ASM-06; ExtRecord kind "assembly.motion_study", v1
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub struct MotionStudy { pub name: String, pub steps: u32, pub tracks: Vec<Track> }
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub struct Track { pub joint: FeatureId, pub value: ValueSel, pub keys: Vec<(f64 /*step*/, Expr)> }
    impl MotionStudy {
        pub fn new(name: impl Into<String>) -> MotionStudy;                    // 100 steps, no track
        pub fn validate(&self) -> Result<(), String>;
        pub fn evaluate(&self, design: &Design) -> Result<Vec<EvalTrack>, String>;
        pub fn to_record(&self) -> ExtRecord;
        pub fn from_record(r: &ExtRecord) -> Result<MotionStudy, serde_json::Error>;
        pub fn add_command(&self) -> Command;                                  // AddExt
        pub fn command(&self, key: ExtKey) -> Command;                         // SetExt
    }
    pub fn delete_command(key: ExtKey) -> Command;
    pub fn studies(d: &Design) -> Vec<(ExtKey, Result<MotionStudy, serde_json::Error>)>;
    pub fn joint_value(design: &Design, eval: &Evaluated, joint: FeatureId, sel: ValueSel) -> Option<f64>;
    /// `steps + 1` frames; `stops`: the steps that stopped short of their values.
    pub struct Playback { pub frames: Vec<Arc<amg_doc::Placements>>, pub stops: Vec<(u32, amg_doc::joints::Stop)> /* .. */ }
    impl Playback {
        pub fn command(&self, frame: usize) -> Option<Command>;                // "use this frame"
        pub fn joint_state(&self, frame: usize, joint: FeatureId) -> Option<&JointState>;
        pub fn stop(&self, step: u32) -> Option<&amg_doc::joints::Stop>;
    }
    /// Drives a session as a job and gives it back with its frame.
    pub fn drive(jobs: &JobSystem, session: AsmDrag, targets: Vec<Drive>)
        -> JobHandle<(AsmDrag, DragFrame), AsmError>;
    pub fn play(jobs: &JobSystem, design: DesignSnapshot, eval: Arc<Evaluated>, study: MotionStudy,
                contact: Option<Arc<dyn ContactCheck>>) -> JobHandle<Playback, AsmError>;
}
pub mod contact {          // ASM-07; ExtRecord kind "assembly.contact", v1
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub struct ContactConfig { pub mode: ContactMode, pub sets: Vec<ContactSet> }
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub enum ContactMode { Off, Sets, All }
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub struct ContactSet { pub name: String, pub members: Vec<OccPath> }
    /// Tessellates (BREP-08) and builds BVHs in a job; the result implements `ContactCheck`.
    pub fn prepare(jobs: &JobSystem, design: DesignSnapshot, eval: Arc<Evaluated>, cfg: &ContactConfig)
        -> JobHandle<Arc<MeshContact>, AsmError>;
    pub struct MeshContact { /* per-member meshes + BVHs, pair list */ }
    impl amg_doc::joints::ContactCheck for MeshContact { /* … */ }
}
pub fn link() {}
```

**Needed from other specs (requests, recorded in their Interface changes, 2026-11-08):**
- **S01 (lane E, same lane):** everything in the `amg-doc` blocks above is additive and is
  implemented by ASM-01/03/04/09/13 themselves; recorded in S01 Interface changes. The
  2026-11-09 capture-position changes (ASM-13) are listed under **Interface changes** below and
  still need to be copied into S01.
- **S05 / CON-03:** `resolve_input` on a ref that is not `InContext` returns geometry in the
  referenced body's component space (no occurrence transform applied). Joint origins resolve
  the inner target and apply paths themselves.
- **S07 / MESH-03:** `Bvh::overlapping_pairs_with(&self, other: &Bvh, other_to_self: &Transform,
  visit: &mut dyn FnMut(u32, u32))` (two trees, deterministic order) for contact sets. If S07
  declines, ASM-07 writes it inside `amg-features::assembly::contact` over the public `Bvh`
  nodes.
- **S11:**
  - The generic dialog and tools take `AddFeature::context` from `Document::active_component()`.
  - UI-20 instance transforms come from `Evaluated::instances` / `placements` (solved), not
    authored transforms; it listens to `OccurrenceTransformChanged`.
  - Picking a body instance must say which occurrence path it was: `PickTarget::Body` gains an
    instance index (`PickTarget` is `Copy`, so a `u32` into the scene's path table), and
    `SelItem::entity` wraps sub-entities picked outside the active component in
    `EntityRef::InContext { path, .. }`.
  - A transient placement overlay for drag frames: `SceneAdapter::set_placement_overlay(Option<Arc<Placements>>)`
    so dragged instances move without a recompute.
  - (2026-11-09, ASM-13) A position guard before framework actions: when
    `Design::has_pending_positions()`, the timeline (marker drag, reorder, edit of a node) and
    the generic dialog (when a pick is `EntityRef::InContext`) call a hook registered by
    `amg-ui::assembly` (`fn confirm_positions(&mut UiCtx) -> PositionChoice { Capture, Revert,
    Cancel }`) before acting. Without a registered hook they proceed (and `SetMarker` drops
    pending moves).
  - (2026-11-09, ASM-13) A timeline icon for `assembly.capture_position` nodes through the
    normal feature registration (no new API if registration already takes an icon).
- **S12 / IO-06:** uses `AddOccurrence` for shared prototypes and `BakedBody::component` for
  bodies of imported components. No change on S12's side.

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| ASM-01 | Components/occurrences in `amg-doc`: commands `AddOccurrence`, `DeleteOccurrences` (cascade), `MoveOccurrence`, `SetOccurrenceGrounded`, `SetOccurrenceName`, `SetOccurrenceTransforms`; rigid/mirror transform validation; `Placements` + `Evaluated::{placements, world_transform, body_to_world, instances}` (authored placements until ASM-04); `Document::active_component`; events | DOC-05, DOC-09, DOC-12 | P0 | Done | 1. Proptest: ≤ 100 random valid tree commands, undo all → `design.json` equals the initial one; redo all → equals the final one. 2. Deleting the last occurrence of a component holding 3 features and one sub-component removes all of them in one undo entry; a root feature that read one of its bodies gets `Error` with an upstream cause. 3. On a 3-level tree with one component placed twice, `body_to_world` equals the hand-multiplied transforms within 1e-12 and `instances` lists exactly 2 entries. 4. A scaled transform is refused with `InvalidValue`; a mirror (det −1) is accepted. 5. `MoveOccurrence { keep_world: true }` leaves the world transform unchanged within 1e-12. 6. Exact `DocEvent` sets per new command and for undo/redo (DOC-09 style). 7. Moving an occurrence recomputes no feature (engine counter). 8. criterion: `world_transform` of a depth-10 path < 1 µs; building `Placements` for 10 000 occurrences < 2 ms. |
| ASM-09 | Create components from bodies, move bodies between components: `BodyChangeKind::Moved`, feature `assembly.bodies_to_components`, `components_from_bodies`/`move_bodies` transaction builders; geometry transformed into the target space (`Shape::transformed`, `IndexedMesh::transform`) | ASM-01, BREP-02 | P0 | Done | 1. Three bodies in the root → one transaction creates 3 components and one feature; every body keeps its `BodyId` and its world bbox within 1e-9 mm; one undo entry. 2. Moving a body into an existing component placed at a non-identity transform keeps its world bbox within 1e-9 mm and volume within 1e-9 relative (solid and mesh). 3. A later root feature that reads the moved body still resolves (same `BodyId`), and the body reports the new component. 4. `.amg` save/load keeps the tree and each body's component. |
| ASM-13 | Pending positions, Capture Position, Revert in `amg-doc` (QUESTIONS #59): `Design::pending_positions` + `PendingPositions`, commands `SetPendingPositions`, `CapturePositions`, `RevertPositions`, layered `SetOccurrenceTransforms`, built-in feature `assembly.capture_position`, `captured_transform_at`/`seed_transform`, running position table in the timeline pass (in-context resolution and DOC-03 keys use captured transforms at the node's index), `SetMarker` drops pending, `joints::{capture_command, out_of_date}`, `DocEvent::PendingPositionsChanged` | ASM-01 | P0 | Done | 1. Move → capture → move → revert: the occurrence ends at the captured transform (1e-12); 4 undo entries; undo of the revert restores the second move; undo of the capture removes the node and restores pending. 2. Pending moves survive save/load (`design.json` equal) and crash recovery (journal replay). 3. A pending move recomputes no feature (engine counter); capturing it re-runs only the in-context features after the node whose occurrence paths include the moved occurrence. 4. Timeline `[F1 in-context on o, C1 capture o→P1, F2 in-context on o]`: F1 sees the base transform, F2 sees P1; marker before C1 → placements use base; suppressing C1 likewise. 5. `SetMarker` with pending moves clears them in the same undo entry. 6. `SetPendingPositions` on a grounded occurrence and in Direct mode is refused; in Direct mode `SetOccurrenceTransforms` writes the base. 7. `SetOccurrenceTransforms` with a capture node listing the occurrence before the marker edits that node, not the base. 8. Deleting an occurrence drops its pending entry; a capture node that lists a deleted occurrence gets `Health::Warning` and ignores it. 9. Exact `DocEvent` sets for the new commands, undo and redo. 10. criterion: `SetPendingPositions` of 100 occurrences < 1 ms; `captured_transform_at` with 50 capture nodes < 2 µs. |
| ASM-10 | Assembly UI module `amg-ui::assembly`: browser activate radio and active styling, grounded icon, context menus (New Component, Activate, Ground/Unground, Create Components from Bodies, Copy/Paste occurrence, Delete, Move to Component), pending marker on moved occurrences, "positions out of date" badge whose action is Capture Position | ASM-01, ASM-09, ASM-13, UI-07, UI-21 | P0 | Done (app check pending owner; out_of_date badge real once ASM-04 lands) | 1. Kittest: activate a sub-component, run a generic-dialog feature → its node has that context. 2. Copy/paste an occurrence → 2 render instances share 1 uploaded mesh (upload counter). 3. Ground toggle sends `SetOccurrenceGrounded`, undo restores it. 4. Delete of a component with features is one undo entry. 5. Every menu entry is reachable by label (kittest) and appears only for the right selection. 6. An occurrence with a pending move shows the pending marker; the badge appears when `out_of_date` is non-empty and its action sends one `CapturePositions`. |
| ASM-02 | Ground, move/rotate occurrences: Move/Copy tool for occurrences (triad free move, point to point, numeric fields) ending in one `SetPendingPositions` (Direct mode: `SetOccurrenceTransforms`); Position panel (Capture Position, Revert); Capture / Revert / Cancel prompt registered as the S11 position guard and used by Joint Origin | ASM-10, ASM-13, UI-06 | P0 | Done | 1. Scripted triad drag of 12.5 mm along X and 90° about Z gives the exact pending transform (1e-12) in one undo entry. 2. A grounded occurrence cannot be moved (tool shows why). 3. Point to point puts a vertex on a vertex within 1e-9 mm. 4. Moving recomputes no feature in the moved component (counter). 5. With 100 occurrences on screen, UI frame time during the drag stays < 16 ms (tracing span). 6. Kittest: after a move the Position panel shows; Capture Position adds one timeline node and hides the panel; Revert puts the occurrence back (1e-12) and hides it. 7. Kittest: dragging the timeline marker or starting Joint Origin with a pending move shows the prompt; Cancel leaves design and pending unchanged, Revert and Capture do what their buttons say. |
| ASM-03 | Joint origins, joint types and limits: `amg-doc::joints` data (`JointKind`, `JointEval`, `AsmItem`, `JointState`, `joint_values`, `snap_placement`), `FeatureOutput::assembly`, `ConstructionGeom::Frame`; `amg-features::assembly` `JointOrigin` + `origin_frame(_in)` + `keypoints` (snaps, x rule, align), features `assembly.joint` and `assembly.joint_origin` | ASM-01, DOC-06, CON-03 | P1 | Done | 1. On a box-with-hole + pin fixture, every `OriginAt` variant gives the expected frame within 1e-9 (table test, ≥ 14 cases incl. the x-rule fallback and flip/angle/offset). 2. For all 7 joint types, `joint_values` recovers the values of a constructed relative pose within 1e-12 and the note §5.2 rows are zero on it. 3. `snap_placement` puts the pin in the hole: axes coincide within 1e-9 mm. 4. Editing the hole position upstream moves the joint frame with it (DOC-06 naming); deleting the hole face gives the joint an `Error` naming the ref. 5. Moving an occurrence does not re-run joint features (counter). 6. Joint offsets are model parameters: editing one changes the frame. |
| ASM-04 | Joint solver (3D), assembly stage of recompute and drag: residuals per note §5.2 with analytic Jacobians, LM with SE(3) retraction on `amg_sketch::solve::system`, decomposition (contexts, rigid clusters, connected components), limits active set, DOF, `AsmDiagnostic` → health, `Design::joint_states` (layered per ASM-13), seed from `Design::seed_transform`, `AsmDrag`, `test.joint` feature, golden mechanisms `tests/golden/asm/` | ASM-03, ASM-13, SK-03 | P1 | Done | 1. 4-bar linkage drags correctly: scripted crank drag through 360° in 1° steps keeps the rocker within 1e-9 rad of the closed-form solution at every step with no branch flip; drag frame p95 < 2 ms. 2. Golden mechanisms 1–6 of note §10 pass. 3. Every residual's Jacobian matches finite differences (relative error < 1e-6) on 100 random poses. 4. 100 runs give bit-identical placements. 5. Budgets of note §9 (assembly stage rows) met in criterion. 6. An over-constrained loop reports `Overconstrained` on the later joint and leaves the earlier result in place. 7. With a pending move on a jointed occurrence, editing a joint offset re-solves from the pending seed (same branch) and keeps the move pending; Revert re-solves from the captured seed. |
| ASM-11 | Joint tools UI: Joint dialog (type, two origin picks with keypoint hover snapping, align fields, limits tab, animate preview), Joint Origin dialog, edit joint, joint glyph overlay (RND-07) | ASM-03, ASM-02, UI-05, UI-06, RND-07 | P1 | Done | 1. Kittest: pick the pin's circular edge, then the hole's → preview snaps; OK gives `AddFeature` + `SetOccurrenceTransforms` in one undo entry and leaves nothing pending. 2. Hover keypoints update within one frame. 3. Each joint shows one glyph at its origin with the type icon (overlay count test). 4. Editing a joint's type from revolute to slider keeps its origins. |
| ASM-12 | Joint-aware drag in the viewport: drag tool on `AsmDrag`, rest value on release, limit/stop feedback, DOF arrows on glyphs, scene placement overlay during drag; release gives a pending move | ASM-04, ASM-11 | P1 | Done | 1. Kittest on the 4-bar: dragging the coupler moves crank and rocker consistently (positions vs ASM-04 golden within 1e-9) and commits one `SetPendingPositions` undo entry holding every occurrence that moved and the joint states; Capture Position then stores the same values (1e-12); Revert restores the pre-drag placements. 2. A revolute with limits 0..90° stops at 90° and the status bar says why. 3. A joint with `rest` returns to it on release. 4. No recompute runs during the drag (counter); UI frame < 16 ms. |
| ASM-05 | As-built joints, rigid groups: features `assembly.as_built_joint` (captured frame) and `assembly.rigid_group`, rigid-cluster substitution, dialogs | ASM-04, ASM-11 | P1 | Done | 1. An as-built revolute between two occurrences changes no placement on creation (1e-12), then a drag rotates about the picked axis only. 2. A rigid group of 3 occurrences moves as one (relative transforms unchanged within 1e-12); `AsmStats::clusters` shows the substitution. 3. A rigid group that contradicts a rigid joint reports `Overconstrained`. |
| ASM-06 | Motion links, drive joints, motion study: `assembly.motion_link`, link residual, Drive Joints tool, `motion::MotionStudy` ExtRecord, playback job, Motion Study panel with "use this frame" (pending move) | ASM-04, ASM-12 | P2 | Review | 1. Gear pair linked 2:1 driven through 5 turns: phase error < 1e-9 rad. 2. Rack and pinion (revolute ↔ slider, 360° ↔ 2π·10 mm) tracks within 1e-9 mm. 3. Drive Joints sets 45° exactly and commits one `SetPendingPositions` undo entry; a motion-study "use this frame" does the same for that frame. 4. 4-bar motion study, 360 steps: playback job < 200 ms; frames equal the ASM-04 golden values. 5. A study survives save/load and undo. |
| ASM-07 | Contact sets: `contact::ContactConfig` ExtRecord (Off/Sets/All), `prepare` job (BREP-08 tessellation, BVHs), `MeshContact: ContactCheck`, bisection stop in `AsmDrag` and playback, Contact Sets UI | ASM-04, ASM-12, MESH-03, BREP-08 | P2 | Todo | 1. A pin on a slider joint driven into a blind hole stops at the bottom within the tessellation deviation + 1e-3 mm. 2. With mode Off nothing stops. 3. Touching faces (within tolerance) do not count as contact. 4. Drag frame with one contact pair of 2 × 100 k triangles: p95 < 8 ms. 5. `All` on 20 occurrences tests only pairs whose boxes overlap (counter) and stops correctly. |
| ASM-08 | Linked external designs | DOC-07 | P3 | Todo | Refine before Phase 6: reference by document UUID + path hint, update/break-link semantics, naming through `BodyNaming::for_import`, interaction with SOL-16 (derive). |

Priorities follow the parity matrix: component tree and moving P0, joints P1, motion and
contact P2, linked designs P3. Phases (roadmap): ASM-01, ASM-13, ASM-09, ASM-10, ASM-02 in Phase 2;
ASM-03, ASM-04, ASM-11, ASM-12, ASM-05 in Phase 3; ASM-06, ASM-07 in Phase 5; ASM-08 in Phase 6.

## Testing
- Unit and property tests in `amg-doc` for every command, the cascade and the placements
  (ASM-01), the residuals (FD Jacobian checks) and the solver (ASM-04).
- Golden mechanisms in `tests/golden/asm/` (note §10), driven by the lane-E `test.joint`
  feature so they run without OCCT; values compared with closed-form solutions.
- Origin-frame tests on B-rep fixtures in `amg-features::assembly` (ASM-03), gated like other
  OCCT tests.
- Kittest UI tests for ASM-02, ASM-10, ASM-11, ASM-12.
- Capture/revert/undo sequences as proptests in `amg-doc` (ASM-13): random moves, captures,
  reverts, marker moves and undo/redo keep `design.json` round-trips exact.
- criterion benches for the budgets below.

## Performance targets
From note §9, inside the vision budgets (recompute < 500 ms for a typical part; UI never
blocks > 16 ms):

| Case | Budget |
|---|---|
| Assembly stage, 50 occurrences, 60 joints incl. one loop | < 5 ms median |
| Assembly stage, 500 occurrences, mostly grounded/rigid | < 20 ms median |
| Assembly stage, unchanged key | < 0.2 ms |
| Drag frame, 4-bar or 50-occurrence mechanism | p95 < 2 ms |
| Drag frame with one contact pair (2 × 100 k tris) | p95 < 8 ms |
| Motion study, 4-bar, 360 steps | < 200 ms |
| `world_transform`, depth-10 path | < 1 µs |

## Open questions
1. ~~(from S05, S12, 2026-10-20) INS-04, INS-10 and IO-06 need occurrence transforms
   (`Evaluated::body_to_world(BodyId, occurrence path)`, requested from S01) and component
   creation from STEP `ForeignModel` assemblies (S12 maps `ForeignNode`s to components).~~
   **Resolved 2026-11-08:** ASM-01 provides `Evaluated::{body_to_world, instances,
   world_transform}` over solved placements and `Command::AddOccurrence` for shared
   prototypes. S12 needs no other change.
2. ~~**(owner, QUESTIONS #59)** Pending positions + Capture Position (Fusion) or every move
   committed at once with undo as revert?~~ **Resolved 2026-11-09 (owner):** Fusion-style
   pending moves until Capture Position (a timeline node) or Revert (§2, note §3, ASM-13).
3. ~~**(owner, QUESTIONS #60)** Lane E owns a new `amg-ui::assembly` module?~~ **Resolved
   2026-11-09 (owner):** yes; roadmap Lanes table updated.
4. Joints as timeline features or as an authored joint table? **Resolved 2026-11-08:** timeline
   features (§3, note §4); `Component::joints` stays empty until the next format bump.
5. Reuse `NativeSolver` for joints? **Resolved 2026-11-08:** reuse the `system` layer and
   `numeric_rank` only; own LM with SE(3) retraction (§5, note §6.1).
6. Copies of a subassembly in different joint positions? **Resolved 2026-11-08:** not
   supported; a component is solved once, so all copies move alike (note §6.2). Revisit with
   "make independent" if the owner needs it.

## Refinement log
### 2026-11-08 - S06-refine (lane E refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs, roadmap, QUESTIONS; S01 (Interfaces, Interface
  changes, DOC-01/05 logs), S03 (`solve::system`, SK-12), S04 (SOL-24, solid-features note
  §2.3), S05 (CON-03 `ResolvedRef`, INS-04/INS-10), S07 (MESH-03), S11 (registration API,
  `PickTarget`, browser), S12 (IO-06, `ImportBrepFeature`), S19 (LAT-03). Code: `amg-doc`
  (`model.rs`, `command.rs`, `feature.rs`, `recompute.rs` cache keys), `amg-features::{mesh,
  sketch}` registration, `amg_sketch::solve::{system, rank, native}`, `amg_mesh::spatial::pairs`,
  `amg_core::Transform` (= `DAffine3`).
- **Prior art** (note §0): Autodesk Fusion help on joint types (seven types; note that the help
  page's "Motion allowed" lines for planar and ball contradict its own text, we follow the
  standard DOF counts), Capture/Revert, motion links, motion studies and contact sets; Onshape
  mates and mate connectors; FreeCAD 1.0 Assembly workbench with OndselSolver (LGPL-2.1 per the
  Gentoo ebuild; C++); FreeCAD Assembly3 (SolveSpace `libslvs`), Assembly4 (attachment trees,
  no solver); our S03 solver. No dependency is added: the solver is ours on the S03 system layer.
- **Findings from the code:**
  - DOC-03's key hashes the feature context id but no occurrence transform, and `InContext`
    paths hash authored transforms. So geometry already lives in component space; S06 keeps
    that and puts solved positions in evaluated state.
  - `Transform` is a general affine; occurrence transforms get a rigid/mirror check (ASM-01).
  - `Component::joints` is `deny_unknown_fields`-serialized, so it stays (empty).
  - `NativeSolver`'s generic pipeline (`Problem`) is crate-private; `EquationSystem`,
    `Residual` and `numeric_rank` are public.
  - `amg_mesh` has only a self-overlap BVH query; contact needs a two-tree query (S07 request).
- **Decisions:** no pending positions (owner confirms, #59; superseded 2026-11-09); joints as timeline features with
  `FeatureOutput::assembly`; joint frames from CON-03 in component space; maximal-coordinate
  solver with SE(3) increments; per-context bottom-up solve; rigid substitution; limits by
  active set; joint states for unwrapped angles; motion studies and contact sets as
  `ExtRecord`s.
- **WPs:** ASM-01..08 keep their meaning and IDs (ASM-01 and ASM-02 are referenced by S04, S05
  and S12; ASM-06 by S19). "New component from bodies" moved from ASM-01 to new **ASM-09**
  (other specs use ASM-01 only for the component tree). New: **ASM-10** (browser/assembly UI
  module), **ASM-11** (joint dialogs, glyphs), **ASM-12** (joint-aware viewport drag). ASM-02
  now depends on ASM-10 and UI-06; ASM-03 adds CON-03; ASM-05 adds ASM-11; ASM-06 adds ASM-12;
  ASM-07 adds ASM-12 and BREP-08. Every WP has a measurable Done-when.
- **Questions:** #59 (capture model), #60 (`amg-ui::assembly` lane). Open question 1 resolved.
- **Roadmap:** Phase 2 lane E adds ASM-09, ASM-10; Phase 3 lane E adds ASM-11, ASM-12. Lane
  table unchanged pending #60.
- **Interface requests** recorded in S01, S05, S07 and S11 Interface changes (2026-11-08).

### 2026-11-09 - owner answers #59, #60
- **#59 (b), Fusion-style pending moves.** Replaces the 2026-11-08 "no pending positions"
  decision. Fusion's help ("Capture or revert position of components"): the Position panel
  appears after a move; Capture Position keeps the positions, Revert returns components to their
  most recently captured position with no dialog; position-dependent commands (Joint Origin)
  prompt "Capture Position / Continue". Autodesk's blog and forum add that a capture is a
  timeline entry, that editing it affects what comes after, and that uncaptured positions are
  lost when the marker is rolled. The help does not say whether uncaptured positions are saved;
  we save them (they are authored state, and the crash journal needs them).
- **Fit with ADR-014 / S01:** pending moves are authored (`Design::pending_positions`, undoable
  snapshots, saved); capture nodes are an `amg-doc` built-in feature read by the timeline pass;
  features see captured positions at their own index and never pending ones, so moves stay
  cheap and recompute stays acyclic. Solved placements remain evaluated state. Joint creation
  writes the effective layer directly, so joints never leave anything pending. "Update
  positions" is gone; the out-of-date badge's action is Capture Position.
- **WPs:** new **ASM-13** (amg-doc layer, P0, Phase 2). ASM-02 now depends on ASM-13 and adds
  the Position panel and prompt; ASM-10 depends on ASM-13 (pending marker, badge → capture);
  ASM-04 depends on ASM-13 (layered joint states, seed) and gains test 7; ASM-11 test 1, ASM-12
  and ASM-06 Done-when now commit pending moves. IDs unchanged.
- **#60 yes:** `amg-ui::assembly` belongs to lane E; roadmap Lanes table updated (with
  `amg-ui::script`, #56).
- **Interface changes:** S01 (below) and S11 (position guard, under "Needed from other specs").
- Open questions 2 and 3 resolved. Note §3 rewritten, §1, §2, §5.5, §6.3, §6.4, §7, §8.2 updated.

### 2026-11-10 - ASM-01 (components and occurrences in `amg-doc`, lane E)
- **Landed** (`crates/amg-doc/src/assembly.rs`, `command.rs`, `eval.rs`, `event.rs`, `document.rs`,
  `recompute.rs`, `model.rs`): commands `AddOccurrence`, `DeleteOccurrences` (cascade through
  `Design::remove_occurrences`: orphaned components and their inner occurrences, features whose
  context was deleted with model-param conversion, baked bodies and `BaseFeature` entries, all in
  one command/undo entry), `MoveOccurrence` (cycle check; `keep_world` needs old and new parent each
  placed exactly once, else `InvalidValue { field: "keep_world" }`), `SetOccurrenceGrounded`,
  `SetOccurrenceName`, `SetOccurrenceTransforms`. Occurrence transforms are validated rigid or mirrored
  (orthonormal within 1e-9, |det| = 1 within 1e-9) on every path including `validate()` on load.
  `Placements` (id-sorted vectors, binary search) is built at the end of every recompute and stored in
  `Evaluated`; `Evaluated::{placements, world_transform, body_to_world, instances}`;
  `Design::{is_valid_path, features_in, authored_world}`; `Document::{active_component,
  set_active_component}` (falls back to the root when the component is deleted);
  `DocEvent::ActiveComponentChanged`; `OccurrenceTransformChanged` is also emitted when a swapped-in
  evaluated state has a different placement (deduplicated against events already queued).
- **Deviations / leftovers:** `SetOccurrenceTransforms` has only `moves` for now; the `joint_states`
  field comes with ASM-04 (needs `JointState`, serde-additive). `Evaluated::asm_diagnostics` and
  `AsmDiagnostic` are ASM-04's. `SetOccurrenceTransforms` writes the base layer (layers are ASM-13).
  A recompute after a placement change emits `OccurrenceTransformChanged` again after the authored one
  if the authored event was drained first (consumers reading `placements` need that one).
- **Tests:** `tests/assembly.rs` (proptest of <= 100 tree commands undo/redo, cascade, world/instances,
  rigid validation, keep_world, exact events, active component, no-recompute counter);
  bench `benches/assembly.rs`.

### 2026-11-10 - ASM-13 (pending positions, Capture Position, Revert in `amg-doc`, lane E)
- **Landed** (`crates/amg-doc/src/positions.rs`, `joints.rs`, plus `model.rs`, `command.rs`, `event.rs`,
  `recompute.rs`, `feature.rs`, `assembly.rs`, `timeline.rs`, `direct.rs`): `Design::pending_positions`
  (`PendingPositions`, omitted from `design.json` while empty, so existing goldens are byte-identical and
  `FORMAT_VERSION` stays), commands `SetPendingPositions`, `CapturePositions`, `RevertPositions`
  (one undo entry each), built-in feature `assembly.capture_position` v1 (`CapturePositionFeature`,
  sorted unique entries, warns and ignores entries of deleted occurrences/joints), `Design::{captured_transform_at,
  seed_transform, joint_state, capture_table}`, `joints::{capture_command, out_of_date, JointState, ValueSel}`,
  `DocEvent::PendingPositionsChanged`. The timeline pass keeps a running `PositionTable`; cache-key
  occurrence bits and `RecomputeCtx::{occurrence_transform, path_transform}` use it (captured, never
  pending); `Placements` are seeded from pending over captured over base. `SetOccurrenceTransforms`
  writes the layer effective at the marker (edits the latest applying capture node that lists the
  occurrence, else the base) and drops those pending entries. `SetMarker` clears pending in the same
  undo entry when the marker moves.
- **Deviations / leftovers:**
  - `SetOccurrenceTransforms` keeps only `moves` (no `joint_states`): adding the field would break the
    unchanged ASM-01 tests; ASM-04 adds it together with the base layer `Design::joint_states`.
    `Design::joint_state` therefore returns pending, else the latest capture node (no base layer yet).
  - `joints.rs` holds only `ValueSel`, `JointState` and the two helpers; ASM-04 grows it. `ValueSel`
    / `JointState` are the spec's shapes. `PendingPositions` fields are crate-private with accessors
    (`moves()`, `get`, `joint_states()`, `joint_state`, `is_empty`) so `imbl` stays out of the public API.
  - Capture-node cache keys also hash which listed occurrences/joints no longer exist (otherwise a cached
    healthy output would hide the warning).
  - Entering direct mode folds the seeds into the base transforms first (positions stay as seen) and
    clears pending; `CapturePositions`/`SetPendingPositions` in direct mode are `CommandError::Invalid`.
  - `out_of_date` compares seed and solved placement; it is always empty until ASM-04 solves joints.
    The assembly-stage key of note §7 does not exist yet; pending already invalidates placements through
    the design revision.
  - Moving the marker onto itself keeps pending (only an actual move clears it).
- **Tests:** `tests/positions.rs` (15 tests: Done-when 1-9 each, journal replay via a killed child
  process, save/load, joint-state layers, a proptest of random move/capture/revert/marker/undo/redo/place
  sequences that checks `design.json` round-trip and placements = seeds). Full `cargo nextest run -p amg-doc`:
  224 passed. Bench `benches/positions.rs` (run with `--profile dev`, opt-level 1, `AMG_STRICT_TIMING=1`):
  `SetPendingPositions` of 100 occurrences 19.4 µs (budget 1 ms); `captured_transform_at` with 50 capture
  nodes, worst case 511 ns (budget 2 µs).

### 2026-11-11 - ASM-09 (create components from bodies, move bodies between components, lane E)
- **Landed:**
  - `amg-doc`: `BodyChangeKind::Moved { component, geom, naming }` (engine: refused with a node
    `Error` if the body or component is missing; otherwise the body keeps its id, gets the new
    component and the feature becomes its producer); cache-file wire variant `Moved` (appended;
    `CACHE_FORMAT`, `FORMAT_VERSION` and `design.json` unchanged); `stub::Shape` can carry a real
    `amg_brep::Shape` (`from_brep`, `brep`, `transformed`). Recorded in S01 Interface changes.
  - `amg-brep`: `Shape::volume()` over the existing BREP-01 shim function (S02 Interface changes).
    `Shape::transformed` (BREP-02) and `IndexedMesh::transform` (MESH) already existed.
  - `amg-features::assembly` (new module): feature `assembly.bodies_to_components` v1
    (`BodiesToComponentsFeature { moves: Vec<BodyMove { body, to, transform }> }`), builders
    `components_from_bodies` / `move_bodies`, `AsmPrepError`, `link()`. New cargo feature
    `occt = ["amg-brep/occt"]` on `amg-features` for the solid tests.
- **Deviations:**
  - Each move stores the old-space → new-space transform (`world(to)⁻¹ · world(old)`, from
    `Evaluated` placements at build time) instead of `(BodyId, ComponentId)` only. Computing it at
    recompute time from captured positions would make a later occurrence move re-run the node and
    leave the body behind in world space; stored, the body moves with its new component and moving
    an occurrence recomputes nothing (tested).
  - "Create Components from Bodies" places each new component once, at the identity, in the
    component the body is in now (Fusion), so the transform is the identity and the geometry
    allocation is shared (no geometry-change event, only `ComponentTreeChanged`). It works even when
    that component is placed several times (the body keeps all instances).
  - New ids are predicted by a dry run of the commands on a copy of the design (`apply_command`;
    id allocation is deterministic), so the builders return a plain `Vec<Command>` for one
    transaction, as the Interfaces say. The caller must apply them to the same design state.
  - `AsmPrepError` gains `AmbiguousSource { body, placements }` (the body's own component placed
    more than once) and `Command(CommandError)`; it is `#[non_exhaustive]`; the `Asm(AsmError)`
    variant waits for ASM-03/04 (`AsmError` doesn't exist yet).
  - The node lives in the root context and is inserted at the marker.
- **Limits / leftovers:**
  - A B-rep solid cannot move across a mirrored placement (`amg_brep::Shape::transformed` refuses
    reflections): the node gets `Error` and the body stays put (tested). Meshes mirror fine
    (winding flipped, volume kept). Implicit and form bodies only move between components placed
    alike (identity transform).
  - Fingerprints inside the carried-over `BodyNaming` stay in the old component's space (names are
    unchanged, the topology is the same). DOC-11/CON-03 should transform or re-derive them if
    fingerprint matching across a move turns out to matter.
  - Deleting the target component later makes the node fail and the body returns to its old
    component (the cascade does not delete moved-in bodies, unlike Fusion).
  - Direct mode is not supported (the builders return `Command(WrongMode)` from `AddFeature`).
  - Real B-rep solids are still written as the `stub:solid` tag by the stub codecs, so a solid's
    geometry does not survive the cache file (not new; TODO(BREP-02) stub swap).
- **Tests** (`crates/amg-features/tests/assembly_bodies.rs`, 11 mesh tests + 2 solid tests behind
  `occt`): Done-when 1 (3 root bodies → 4 commands, 3 components + 1 node, same `BodyId`s, world
  bbox ≤ 1e-9 mm, volume ≤ 1e-9 rel, one undo entry restoring `design.json` exactly, redo);
  Done-when 2 (mesh into a two-level off-axis placement and into a mirrored one; solids
  `box`, `plate_with_holes`, `filleted_box` fixtures into a two-level off-axis placement: measured
  bbox drift ≤ 1.8e-15 mm, volume relative error ≤ 1.5e-16); Done-when 3 (a later root reader
  feature is `Ok` on the same `BodyId`, body reports the target, instance path has 2 occurrences);
  Done-when 4 (save/load with and without the persisted cache: `design.json` identical, every
  body's component identical, the cached run recomputes nothing). Plus: moving the target
  occurrence moves the body and recomputes no feature; builder errors; invalid feature data;
  deleted target. `cargo nextest run -p amg-doc -p amg-features -p amg-brep`: 314 passed,
  2 skipped; `-p amg-features --features occt --test assembly_bodies`: 13 passed.

### 2026-11-25 - ASM-10 (assembly UI module `amg-ui::assembly`, lane E; status Review)
- **Landed** (`crates/amg-ui/src/assembly/{mod, actions, browser, state}.rs`, `tests/assembly.rs`):
  - **Browser** (provider `assembly`, no nodes of its own): an activate radio button ("Activate
    <row>") on the root and every occurrence row while the design has occurrences, the active
    component's rows emphasised (strong, underlined); a pin marker on grounded occurrences, a
    pending marker ("Position not captured <row>") on occurrences with a pending move; on the root
    the badge "Positions out of date: Capture Position" while `joints::out_of_date` is non-empty.
  - **Row menus:** root: New Component, Activate, Paste. Occurrence: New Component (inside it),
    Activate, Ground / Unground, Copy, Paste (into it), Move to Component, Delete. Body: Create
    Components from Bodies, Move to Component. Bodies folder: Create Components from Bodies. An
    entry is shown only when it applies (Activate not on the active component, Paste only with a
    copy that would not make a component contain itself). A menu on a selected row acts on all
    selected rows of that kind.
  - **Commands** `assembly.{new_component, activate, ground, unground, components_from_bodies,
    copy, paste, delete, capture_position}` (S-key search, with icons and enablers) for the
    selection; the applicable ones also go to the marking menu's overflow list. New Component
    and Paste go into the active component.
  - Each edit is one `CommitBatch` (one undo entry); activating is session state (no entry).
  - `AssemblyLayer` (document layer): the occurrence clipboard and the out-of-date list, found
    only for an evaluated state that matches the design.
  - Timeline name and icon for `assembly.capture_position` and `assembly.bodies_to_components`
    ("Move Bodies"; not editable).
- **Deviations:**
  - The generic feature dialog (S11 UI-05) does not exist yet, so Done-when 1 is tested with the
    hand-built Mesh Repair dialog (MESH-23); Mesh and Combine dialogs now create their features
    in the active component (was: the root; lane C code, two lines). UI-05 must do the same.
  - Before ASM-04 solved placements equal the seeds, so `out_of_date` is always empty and the
    badge cannot appear in the app yet. Its test replaces the source
    (`AssemblyLayer::set_out_of_date_source`, `testing` feature) and checks that the real
    function gives no badge for a pending move. Capture Position is also a command.
  - Paste places the copy at the copied local transform, so it coincides with the original until
    it is moved (ASM-02). Both rows show the component name.
  - The commands are in search and the marking menu only (no toolbar group or shortcuts); Move
    to Component is only a row submenu (it needs a destination).
- **Leftovers:** `io/export.rs` "Repair first" still adds its repair features to the root (they
  repair bodies of any component; lane G to decide). Component rows without bodies have no
  selection target (UI-07), so the selection commands cannot reach them; their row menus can.
  The browser has no occurrence rename for the occurrence itself (UI-07 renames the component).
  ASM-02 adds Move, the Position panel and the prompt.
  - Escape in an open browser row menu clears the selection but leaves the menu open (found in
    the tests, framework behaviour from before this WP; lane D).
- **Scene adapter fix (lane D code, S11 Interface changes):** copy / paste showed that an
  occurrence added or deleted without a geometry change was not added to / removed from the view
  (instances were synced only from the older placements), and that a body moved to another
  component (ASM-09) kept its old component there.
- **Tests** (`tests/assembly.rs`, 10 kittest tests, plus a key-parsing unit test): Done-when 1
  `a_feature_run_with_a_sub_component_active_has_that_context`; 2
  `copy_and_paste_of_an_occurrence_shares_one_uploaded_mesh` (2 instances, 1 mesh, 1 upload,
  also after undo / redo); 3 `ground_sends_set_occurrence_grounded_and_undo_restores_it`; 4
  `deleting_a_component_with_features_is_one_undo_entry` (component, sub-component and 3
  features in one entry; undo restores the same design JSON); 5
  `every_menu_entry_is_reachable_and_only_shown_for_the_right_rows`,
  `move_to_component_moves_occurrences_and_bodies`,
  `commands_are_enabled_for_the_right_selection`; 6
  `a_pending_move_shows_its_marker_and_the_badge_captures_once`.
  `cargo nextest run -p amg-ui`: 349 passed, 2 skipped; `cargo clippy -p amg-ui --all-targets
  -- -D warnings` clean.

### 2026-11-26 - ASM-02 (Move / Copy, Position panel, position guard in `amg-ui::assembly`, lane E; status Review)
- **Landed** (`crates/amg-ui/src/assembly/{moving, position}.rs`, additions to `mod.rs`, `state.rs`,
  `actions.rs`; tests `crates/amg-ui/tests/assembly_move.rs`):
  - **Move/Copy tool** (`assembly.move`, `MoveTool`; S-key search, marking-menu overflow with an
    occurrence selected, unpinned in the Solid tab's Assemble group). Targets: the selected
    occurrences, or the occurrence placing a selected / clicked body (Shift / Ctrl toggles).
    Free move: a world-aligned UI-06 triad (`manip::Manipulators`) at the first target's origin,
    `Ctrl` snaps to 1 mm / 5°; fields X / Y / Z Distance and X / Y / Z Angle (`ExprInput`,
    rotation Z·Y·X about the triad centre) show and edit the move. Point to Point: two clicks,
    each snapped to the nearest mesh vertex within 10 pt (exact f64 positions). *Create copy*
    commits `AddOccurrence`s at the moved place instead. The move is one world transform `delta`;
    each target gets `local' = P⁻¹ · delta · P · local` (P: its parent's world transform). OK
    commits one `SetPendingPositions` (Direct mode: `SetOccurrenceTransforms`), one undo entry.
    Grounded targets block the move: no triad, OK disabled, the dialog says
    "<name> is grounded and cannot be moved. Unground it first."
  - **Preview without recompute:** every change sends `Placements::from_design` of a trial copy of
    the design with the move applied to the scene's placement overlay (`AppCx::set_placement_overlay`,
    new, over the existing `SceneAdapter::set_placement_overlay`); the layer holds it after a commit
    until the evaluation of the new revision arrives (no flash back), or 3 frames for a refused one.
  - **Position panel** (`PositionPanel`, an `AppDialog` the document layer opens while moves are
    pending in History mode): Capture Position (`CapturePositions` via `joints::capture_command`)
    and Revert (`RevertPositions`; also the new command `assembly.revert_position`). Closes when
    nothing is pending; hides while a prompt is open.
  - **Prompt** (`PositionPrompt`): `position::guard` is registered as the S11 position guard (new
    framework module `amg_ui::guard`, see S11 Interface changes). The timeline's marker drag / step
    buttons, node reorder and Edit Feature go through it while moves are pending; tools call
    `assembly::guard_tool_start(cx, id)` at the top of `Tool::start` (Joint Origin, ASM-11).
    Capture / Revert submit their command and run the kept action once nothing is pending (a
    marker or reorder target after the marker is shifted by the inserted capture node); Cancel
    drops it. One prompt at a time.
- **Deviations:**
  - The panel is a small window at the top centre, not a toolbar group: toolbar groups have no
    visibility condition and adding one would change `GroupDef` (not additive).
  - The guard is asynchronous (`fn(&mut AppCx, GuardedAction) -> Option<GuardedAction>`), not the
    requested blocking `confirm_positions -> PositionChoice`: immediate-mode UI cannot block.
  - Joint Origin does not exist yet (ASM-11); Done-when 7 is tested with a stand-in tool registered
    in the test binary that calls `guard_tool_start`, as ASM-11's will.
  - The triad is world-aligned (fields are world X / Y / Z), not aligned to the component frame.
  - The preview overlay uses the seeds (= placements until ASM-04). With the joint solver the
    preview of free moves should come from `AsmDrag` (ASM-12).
  - Done-when 1 "scripted drag" uses `MoveTool::drag_part` (exact values); a real kittest Ctrl-drag
    of the X arm is tested too (12.4 mm snaps to 12 mm, exact to 1e-12).
- **Leftovers:** point-to-point snaps to exact vertices on mesh bodies only (B-rep bodies use the
  picked surface point; a B-rep vertex snap needs BREP vertex positions in the pick, lane D/S10);
  UI-05's in-context picks are not yet guarded (lane D, hook ready); no Move shortcut; the overlay
  is not cleared on a document switch mid-drag (the tool is per document, so only during the few
  frames of a held commit).
- **Tests** (`tests/assembly_move.rs`, 11 kittest tests, plus 3 unit tests in `moving` / `position`):
  1 `dw1_scripted_triad_drag_gives_the_exact_pending_transform_in_one_undo_entry` (nested
  occurrence under a rotated parent, 12.5 mm X then 90° Z: pending local = hand-composed within
  1e-12, one undo entry "Move", undo clears it) and `dw1_a_ctrl_drag_of_the_triad_arm_snaps_and_commits_once`;
  2 `dw2_a_grounded_occurrence_cannot_be_moved_and_the_tool_says_why`; 3
  `dw3_point_to_point_puts_a_vertex_on_a_vertex` (measured error 0 mm, budget 1e-9); 4
  `dw4_moving_recomputes_no_feature_in_the_moved_component` (0 computed, 2 cached); 5
  `dw5_frame_time_while_dragging_100_occurrences` (all 100 moved by a 40-step kittest drag:
  `amg_ui.frame` p50 1.48 ms, p95 1.67 ms, max 3.15 ms, 0 over 16 ms; asserted under
  `AMG_STRICT_TIMING=1`); 6 `dw6_position_panel_captures_and_reverts`; 7
  `dw7_the_marker_drag_asks_and_each_answer_does_what_it_says`,
  `dw7_joint_origin_with_a_pending_move_asks_first`. Also typing a field, Direct mode and Create
  copy. `cargo nextest run -p amg-ui`: 405 passed, 2 skipped (shell snapshots unchanged);
  `cargo clippy -p amg-ui --all-targets -- -D warnings` clean.

### 2026-12-01 - ASM-03 (joint origins, joint types and limits, lane E; status Review)
- **Landed in `amg-doc`** (`joints.rs`, plus `eval.rs`, `feature.rs`, `recompute.rs`, `assembly.rs`,
  `io/cachefile.rs`):
  - Data: `Frame`, `JointKind` (`ALL`, `dof`, `values`), `JointAxis` (`unit`, `turn`: the cyclic
    rotation `Q` that puts the motion axis on z), `Limits`, `JointEval` (`slide_dir`, `relative`,
    `limits_of`), `RigidGroupEval`, `MotionLinkEval`, `AsmItem`, `AsmError` (`#[non_exhaustive]`),
    `ValueSel::is_angle`.
  - Math: `joint_values` (note §5.2 values; rotation, yaw and roll unwrapped to the seed's turn,
    else in (−π, π]; ball = ZYX, `R = Rz(yaw)·Ry(pitch)·Rx(roll)`, values ordered Pitch, Yaw,
    Roll), `joint_transform` (its inverse: the relative pose `J` of given values), `residuals`
    (the note §5.2 rows, angular rows × the length scale) and `snap_placement` (note §5.3,
    `L = A_ctx·Q·J·Q⁻¹·B⁻¹·R⁻¹`). ASM-04 reuses `residuals` and adds the Jacobians.
  - `FeatureOutput::assembly: Option<AsmItem>`; the engine stores the item of every healthy node in
    `Evaluated` (`asm_item(f)`, `asm_items()` with each node's context; `set_asm_item`).
  - `ConstructionGeom::Frame(Transform)`; cache-file wire variant `Frame` (appended, older entries
    decode). Outputs with an assembly item are not written to the cache file (the codec refuses
    them, so the joint recomputes on open; it is cheap). `CACHE_FORMAT`, `FORMAT_VERSION` and
    `design.json` of existing designs are unchanged.
  - `Placements::{parent_of, component_of, relative(from, path)}`.
- **Landed in `amg-features::assembly`** (`origin.rs`, `joint.rs`):
  - `JointOrigin { path, at: OriginAt, align: Align, z_hint }` (+ `new`, `refs`, `dependencies`,
    `exprs`, `exprs_mut`, `validate`), `OriginAt` (the ten snaps of the Interfaces), `AxisPos`,
    `Align` (default: no flip, "0 deg", "0 mm" ×3).
  - `origin_frame(ctx, o)` (component space of the path's leaf, reads no positions),
    `origin_frame_in(design, eval, o)` and `keypoints(design, eval, path, e)` (tools: paths from
    the root, world frames through the solved placements).
  - Features `assembly.joint` v1 (`JointFeature`, `JointFeature::new`) and `assembly.joint_origin`
    v1 (`JointOriginFeature` → `ConstructionGeom::Frame`), `LimitSpec`, `JOINT_KIND`,
    `JOINT_ORIGIN_KIND`; `AsmPrepError::{Origin(String), Asm(AsmError)}`.
  - Frame rules (module docs of `origin.rs`): vertex → `z_hint`, else the sketch normal, else +Z;
    edge start / middle (arc length) / end → circle normal, line direction, else the tangent;
    circle centre → normal; face centre → planar: area centroid (BREP-05 `sub_geom`), outward
    normal; cylinder / cone: middle of the face's axial extent on the axis; sphere / torus:
    centre; other: the face point nearest the centroid; axis point start / mid / end along the
    axial extent; point on face → `eval_surface(uv)`; construction plane / axis / point / frame;
    component origin = identity. A B-rep circle or ellipse edge takes the outward normal of an
    adjacent planar face parallel to it, so a rim origin points out of the face (Fusion).
    x: the note §5.1 rule. `Align`: `F = F₀ · Rx(π if flip) · Rz(angle) · T(offset)`, after
    `x_axis` re-aims x along a straight edge or axis (projected).
- **Deviations:**
  - **Face-to-face mating (Fusion).** Fusion brings the two origins together face to face (a
    pin's bottom rim on a hole's top rim stands the pin on the plate). `assembly.joint` therefore
    stores `JointEval::b` as the "from" origin turned 180° about its x axis; the note §5.2
    algebra (joint holds when `A'` and `B'` coincide, `z_A·z_B > 0`) is unchanged and ASM-04
    needs nothing special. `Align::flip` on either origin reverses it.
  - `snap_placement(j, p, values)` has no `ctx_world` argument: everything is relative to the
    joint's context (the parent of `b_path[0]`), so it was unused.
  - `origin_frame_in` / `keypoints` take paths from the root and return world frames (the spec
    said "same"; a tool has no joint context yet and previews draw in world space).
  - B-rep snaps read `amg_brep` directly (surface / curve classes, `sub_geom`, `edge_ends`,
    `eval_surface`, edge sampling) instead of CON-03's `RefGeom`, which has no face centroid, axial
    extent or face parameters. Sketch, construction and origin references still go through
    CON-03 `resolve_input` (component space). An `EntityRef::InContext` inside an origin is refused
    (`validate`): the path says where the geometry is; a reference into another component than
    the path's leaf is a node error.
  - The joint's cache key has the feature data and the inner targets' producers, no occurrence
    bits (Done-when 5). A tree edit that makes a stored path invalid without touching those
    inputs (a reparent) keeps the cached item; ASM-04 must check paths at solve time
    (`AsmIssue::BadPath`).
  - `assembly.joint_origin` with a non-empty path is placed by the captured transforms of that
    path, which are then `Dependency::Occurrence` inputs (moving them re-runs it); with an empty
    path (the usual case) it reads no positions.
  - Every joint gets 8 model parameters (angle + 3 offsets per origin) plus one per limit, as
    Fusion does.
  - `AsmDiagnostic`, `AsmIssue`, `SolveOptions`, `AsmSolution`, `solve_assembly`, `AsmDrag` and
    `Design::joint_states` stay with ASM-04.
  - `ConstructionGeom::Frame` in other lanes' code: CON-03 inputs read it as its xy plane, the
    construction display as a point marker at its origin, sketch projection as its origin point,
    the browser lists it as "Joint Origin" (one arm each; Interface changes below).
- **Limits / leftovers:** the arc-length middle of an ellipse or B-spline edge is taken on a
  64-segment polyline (or the BREP-08 edge tessellation for other curves), not exactly; circles
  and lines are exact. Mesh bodies offer only planar face-group centres. Joint glyphs, dialogs
  and hover snapping are ASM-11; the solve is ASM-04 (`out_of_date` stays empty until then).
- **Tests** (`crates/amg-doc/tests/joints.rs`, 7; `crates/amg-features/tests/assembly_joints.rs`,
  8 everywhere + 3 behind `occt`; 3 unit tests in `assembly::origin`):
  1. `every_origin_snap_on_the_box_with_hole_and_pin_gives_the_expected_frame` (occt; 40×30×10
     plate with a Ø12 hole, Ø12×20 pin, both `solid.extrude` in their own components): 21 table
     cases (vertex, vertex + z hint, straight edge start / middle / end with the x-rule fallback,
     both rim centres, top face centroid with the hole, side face with the fallback, hole face
     centre, axis start / middle / end, point on face, construction plane, component origin, pin
     rim, pin top, pin cylinder, flip + 30° + offset (1, 2, 3), x along an edge) plus the rim
     middle, each through `assembly.joint_origin` and `origin_frame_in`: worst error 2.1e-14
     (budget 1e-9). Without a kernel, `sketch_construction_and_origin_snaps_give_the_expected_frames`:
     15 cases on sketch / construction / origin references, worst 1.1e-16.
  2. `joint_values_round_trip_and_the_rows_vanish_for_every_type`: 7 types × every motion axis
     × every pin-slot slide axis (24 variants) × 200 random poses = 4 800: worst value error
     2.1e-14 (budget 1e-12), worst §5.2 row 9.4e-14 mm; `rows_see_forbidden_motion_and_ignore_free_motion`,
     `angles_unwrap_to_the_seed_and_wrap_without_one`, `kinds_have_the_fusion_dof_table`.
  3. `snap_placement_puts_the_pin_in_the_hole` (occt): rim on rim (revolute) and centred
     (cylindrical on the axis middles), plate at an oblique placement: axis distance / angle and
     point gap worst 4.4e-15 mm (budget 1e-9); the pin stands on the plate. In `amg-doc`:
     `snap_placement_satisfies_the_joint_at_the_requested_values` (all 24 variants, random
     values, "from" side two levels deep): rows ≤ 8.3e-14 mm; `snap_placement_refuses_joints_it_cannot_place`.
  4. `the_joint_follows_the_hole_and_fails_naming_it_when_it_is_gone` (occt): moving the sketch
     circle to (25, 18) moves the joint frame on the hole face and on its rim (1e-9); deleting
     the circle gives both joints `Error` with the reference as the diagnostic entity and a
     `Resolve(NotFound)` cause, and no assembly item. Sketch version:
     `an_upstream_sketch_edit_moves_the_frame_and_a_delete_names_the_reference`.
  5. `moving_an_occurrence_does_not_rerun_the_joint`: three moves (`SetOccurrenceTransforms`,
     `SetOccurrenceTransform`, `SetPendingPositions`) compute 0 of 4 features (all cached) and
     leave the `JointEval` unchanged.
  6. `joint_offsets_and_limits_are_model_parameters`: 11 owned `d<n>` parameters; editing the z
     offset 5 → 8 mm re-runs only the joint and moves its frame 3 mm; editing a limit changes it;
     min > max is a node error.
  Also: keypoints, invalid joints (refused or failing with a reason), joint-origin features
  feeding joints, save / load with joints, the cache codec (frames kept, assembly items skipped,
  pre-ASM-03 entries decode).
  `cargo nextest run -p amg-doc`: 289 passed, 2 skipped; `-p amg-features`: 491 passed, 1
  skipped; `-p amg-features --features occt` (assembly_joints, assembly_bodies, construct_resolve,
  construct_axes_points, construct_planes, sketch_projection, lib): 295 passed;
  `-p amg-ui`: 529 passed, 2 skipped. `cargo clippy --workspace --all-targets -- -D warnings` and
  `cargo clippy -p amg-features --features occt --all-targets -- -D warnings` clean.

### 2026-12-01 - ASM-11 (Joint / Joint Origin dialogs, edit joint, joint glyphs, lane E; status Review)
- **Landed** (`crates/amg-ui/src/assembly/{joint, snap, glyphs}.rs`, additions to `mod.rs` and
  `state.rs`; tests `crates/amg-ui/tests/assembly_joint.rs`):
  - **Joint** (`assembly.joint`, `JointTool`; Solid tab Assemble group, S-key search). Fusion
    layout: **Position** tab with *Component 1* (moves, the feature's `from`) and *Component 2*
    (stays, `to`) snap selections, then *Angle*, *Offset X / Y / Z* (on Component 2's origin,
    `to.align`) and *Flip* (Component 1's, `from.align.flip`); **Motion** tab with the seven
    types as icon buttons (own pictograms `joint-*`), the rotation / slide axis and the pin-slot
    slide axis; **Limits** tab with Minimum / Maximum / Rest (check box + expression) per value
    of the type; **Animate / Stop**. Default type Rigid (Fusion). OK is disabled with the reason
    (missing origin, origin outside the active component, same occurrence, bad expression,
    min > max).
  - **Snap picking** (`snap::SnapPicker`): the tools pick faces, edges, vertices and
    construction geometry; the framework's hover answer becomes `keypoints(...)` in the same
    `update` (recomputed only when the hovered entity changes) and the snapped keypoint is chosen
    for the cursor: a point keypoint (vertex, edge start / middle / end, axis ends) within 10 pt
    wins, else the centre (circle centre, face centre, axis middle), else the nearest. Keypoints
    are drawn as points, the snapped one larger with its triad; picked origins show a ring and a
    triad. A click picks again at the click position and moves on to the next selection.
  - **Preview** without recompute: `snap_placement` of the moving side (values 0, or the
    animation's) through a trial `SetOccurrenceTransforms` and `Placements::from_design`, shown
    with `AppCx::set_placement_overlay` (held after OK until the evaluation catches up, as in
    ASM-02). A grounded Component 1 with a free Component 2 snaps the other way.
  - **OK** commits one `CommitBatch` "Joint": `AddFeature` (context = active component, origin
    paths relative to it) + `SetOccurrenceTransforms` for the snap, so nothing stays pending for
    the moved occurrence and no Position panel appears.
  - **Edit joint** (timeline `EditAction::StartTool` for `assembly.joint`): loads type, axes,
    origins, alignment (bound model parameters shown with their expressions) and limits; OK gives
    "Edit Joint": `EditFeature` if the definition changed, `SetParamExpr` for changed bound
    expressions, and the re-snap when the placement changes. Changing the type keeps both
    origins; limits of values the new type lacks are dropped.
  - **Joint Origin** (`assembly.joint_origin`, `JointOriginTool`): one snap selection + Angle,
    Offsets, Flip; OK adds `assembly.joint_origin` in the active component; editable from the
    timeline. It calls `guard_tool_start` (Capture / Revert / Cancel while moves are pending).
  - **Joint glyphs** (`glyphs`): the assembly document layer draws one glyph per evaluated joint
    (`Evaluated::asm_items`) at its "to" origin, recomputed per evaluated state: a dot plus a
    type pictogram from RND-07 constant-size primitives (rigid: small ring; revolute: ring;
    slider: double arrow; cylindrical: ring + arrows; pin-slot: ring + slide arrows; planar:
    ring + in-plane arrows; ball: three rings). `AssemblyLayer::joint_glyphs()` lists them.
  - Timeline name, icon and editor for `assembly.joint` ("Joint") and `assembly.joint_origin`.
- **Deviations:**
  - **Animate** drives the joint values directly through `snap_placement` (closed form, exact
    for a joint between two occurrences); the ASM-04 solver is not on main yet. Values run over
    the limits' range when both are set, else a full turn (angles) or ±20 mm (slides), 3 s per
    cycle. With a grounded Component 1 the animation shows the snap only.
  - The glyph is vector-drawn, not an icon sprite: RND-07 sprites need an image in the render
    scene's atlas, which the `amg-ui` scene adapter does not expose; the dialog shows the same
    pictograms as SVG icons. DOF arrows that follow drags stay with ASM-12.
  - The Joint tool does not ask the position guard (Joint Origin does, as specified): a joint's
    snap writes `SetOccurrenceTransforms` and clears that occurrence's pending move (§2).
  - The alignment fields edit Component 2's angle / offsets and Component 1's flip; align values
    stored on the other origin (files, scripts) are kept unchanged by the dialog.
  - Hover snapping offers B-rep keypoints (and construction geometry); mesh triangles give none
    (ASM-03 offers only planar face-group centres on meshes, and picking returns triangles).
- **Leftovers:** a joint between sub-occurrences deeper than the context's children snaps the
  context's child (as `snap_placement` does); Edit Joint re-snaps but does not re-solve other
  joints (ASM-04); no Joint shortcut; the Motion tab's axis choice uses the origin's own axes.
- **Tests** (`tests/assembly_joint.rs`: 10 default + 2 behind `occt`; 1 unit test in `glyphs`):
  1. `occt::dw1_picking_the_pin_rim_then_the_hole_rim_snaps_and_commits_once` (B-rep plate
     40×30×10 with a Ø12 hole, Ø12×20 pin; pointer hover + click on the pin's bottom rim, then on
     the hole's top rim): both picks give `CircleCenter`; preview and committed pin: centre gap
     0 mm, axis angle 0 rad (budget 1e-9); one undo entry "Joint" = [`AddFeature`,
     `SetOccurrenceTransforms`], nothing pending, the joint evaluates and shows a glyph. Without a
     kernel, `dw1_ok_adds_the_joint_and_the_snap_in_one_undo_entry_and_leaves_nothing_pending`
     (origins at component origins, angle 30°, offset z 5 mm, B with a pending move first):
     preview / committed error 1.8e-15, joint rows 1.8e-15 mm, B's pending move cleared, one
     undo restores it.
  2. `occt::dw2_hover_keypoints_follow_the_hover_within_one_frame`: 3 hover rounds (pin rim,
     hole rim, pin rim): the tool's keypoints match the framework's hover in the frame the hover
     answer arrives (lag 0, 0, 0 frames; 4 keypoints each; 1.1–1.6 ms per round incl. frames).
  3. `dw3_each_joint_shows_one_glyph_at_its_origin_with_its_type`: revolute, slider (x axis),
     ball: 3 glyphs with their types, frame error 0, 9 overlay primitives added to the view list
     (= Σ per type); suppressing one / deleting one removes its glyph.
  4. `dw4_editing_a_joint_from_revolute_to_slider_keeps_its_origins` (Motion tab and Slider
     button by kittest clicks): one undo entry "Edit Joint" starting with `EditFeature`; `from`
     and `to` equal the old ones exactly (incl. their parameters), the rotation limit is dropped,
     health Ok.
  Also: a grounded Component 1 snaps the other way; OK is disabled until both origins (the
  dialog says why; tabs and type buttons present); editing an offset gives `SetParamExpr` +
  re-snap (1e-12); animate with limits 0..90° (value error 1.1e-16 at phases 0, ¼, ½; real-time
  play advances; Stop returns to the snap; Cancel adds nothing); Joint Origin create (frame
  error 2.2e-16) and edit (`SetParamExpr`); Joint Origin asks first with a pending move;
  timeline icons / editors.
  `cargo nextest run -p amg-ui --features testing`: 558 passed, 2 skipped; with
  `testing,occt`: 582 passed, 2 skipped (snapshots unchanged). `cargo clippy --workspace
  --all-targets -- -D warnings` and `cargo clippy -p amg-ui --features testing,occt
  --all-targets -- -D warnings` clean; `cargo fmt -p <crate> --check` clean for every crate
  (`cargo fmt --all` hits the Windows command-line length limit in this checkout).

### 2026-12-01 - ASM-04 (joint solver, assembly stage, drag in `amg-doc::joints`, lane E; status Review)
- **Landed** (`crates/amg-doc/src/joints/{solve, rows, linalg, drag, stage, tests}.rs`, plus
  `joints.rs`, `eval.rs`, `recompute.rs`, `cache.rs`, `assembly.rs`, `model.rs`, `positions.rs`,
  `command.rs`, `timeline.rs`, `testing.rs`):
  - **Rows** (`rows.rs`): the note §5.2 rows, joint values (θ, slides, ball ZYX) and motion-link rows
    as `amg_sketch::solve::Residual` blocks over pose increments `ξ = (δ, ω)` per rigid cluster
    (`P ← T(c+δ)·Exp(ω)·T(−c)·P`, rotation about the cluster origin `c`, note §6.1). Analytic
    Jacobians, exact for any `ξ` (SO(3) left Jacobian), so the FD check runs away from 0.
  - **Solver** (`solve.rs`, `solve_assembly`): contexts bottom-up (deepest component first, then id;
    a component placed twice is solved once); per context, nodes = first occurrences of the item
    paths, node 0 = the context (fixed); grounded nodes join the fixed cluster at their seed; rigid
    joints and rigid groups by union-find with relative transforms (an inconsistent rigid loop gives
    `Overconstrained` on the later item, nothing moves); non-rigid joints and motion links connect
    clusters, and connected components of moving clusters are independent systems
    (`EquationSystem` per iteration, dense `jacobian_dense`). LM: damped minimum-norm step
    `Δ = Jᵀ(JJᵀ+λI)⁻¹(−F)` with ω columns scaled by `1/L` (L = extent of the frame origins, ≥ 1 mm),
    step acceptance on ‖F‖², retraction after every step, tol 1e-9 mm, 50 iterations, plus one
    polishing step after convergence (a satisfied seed is never touched, bit for bit). Limits by
    active set (bound rows, ≤ 8 rounds, else `LimitViolated`). Leave-one-out (latest first) when
    the largest row stays above 1e-6 mm: `Overconstrained` on that item, the rest solved without
    it; otherwise `NotConverged` on the items whose rows miss. `Flipped` (z axes opposed after the
    solve), `Redundant` (rows dependent on earlier rows; informational, no warning), DOF =
    unknowns − `numeric_rank` per system, summed per context. Deterministic (ordered maps, no
    parallel reductions).
  - **Stage** (`stage.rs`, recompute): items of the healthy nodes before the marker in timeline
    order; key = blake3 over items, seeds (`Placements::seeded`: pending over captured over base),
    grounded flags, effective joint states and options; the last 4 solutions are kept in
    `GeomCache` (unchanged key: reused); placements and `Evaluated::{asm_diagnostics, joint_state,
    asm_dof, asm_stats}` stored; every diagnostic except `Redundant` becomes a `Health::Warning`
    on its node. Without assembly items the stage is the old seed copy (no cost, no change).
  - **Drag** (`drag.rs`, `AsmDrag`): the system of the deepest occurrence on the grabbed path that
    moves with joints in its parent (else the top-level occurrence moves freely); per frame
    prioritised LM: Newton min-norm step on the joints, target (point: 3 rows; pose: 3 + 3
    rotation rows) in their null space, kept only if the merit (target² + 100·joints²) drops,
    step ≤ 0.2·L per iteration (no branch jumps), final Newton projection; limits clamp by active
    set and report `Stop::Limit`; joint angles unwrap frame to frame. `drive` (ASM-06) holds a
    value; `set_contact` (ASM-07) reverts a penetrating frame. `finish` applies rest values and
    returns `SetPendingPositions` (history) / `PlaceOccurrences` (direct) with every moved
    occurrence and the unwrapped joint states. Helpers `items_in_order`, `dof`, `moving`.
  - **Joint states** (note §5.5): base layer `Design::joint_states` (saved, omitted while empty, no
    format bump; dropped with the joint; checked on load), `Design::{base_joint_state,
    place_joint_states}`, `Design::joint_state` = pending, else capture node, else base. New
    command `PlaceOccurrences { moves, joint_states }` writes both to the layer effective at the
    marker. `capture_command` now also captures the solved states of joints touching a captured
    occurrence.
  - `test.joint` (`amg_doc::testing::{TestJoint, TestAsm, TestLimit}`, `test-features` only): emits
    an `AsmItem` directly, so solver tests and goldens need no OCCT.
- **Deviations:**
  - `SetOccurrenceTransforms` keeps only `moves` (adding `joint_states` would break existing tests
    and callers); the placement with joint states is the new `PlaceOccurrences` (same layer rule).
    ASM-11 can use either.
  - **Seed alignment:** the rows are also satisfied by opposed z axes, so a joint added without
    the dialog's snap (the `assembly.joint` "from" frame is stored face to face) would stay
    flipped. Before solving, a joint whose turned z axes are opposed at the seed turns its moving
    side 180° about that side's frame x axis ("from" side first). `Flipped` remains for what is
    still opposed after the solve.
  - **Phase 1, the "from" side moves (Fusion):** clusters that are never the "from" side of a joint
    in the system are first held at their seeds; only if the rest cannot satisfy the joints are
    all clusters solved by plain minimum norm. Without this, an unsnapped joint between two free
    parts moved both halfway (an ASM-03 test that snaps after a recompute failed).
  - Under-constrained systems move by minimum norm in `(δ, L·ω)`; `AsmSolution::dof` counts only
    jointed systems (free parts without joints are not included).
  - No `nalgebra`: the dense algebra is a small Cholesky / min-norm helper (`linalg.rs`);
    `numeric_rank` comes from `amg_sketch::solve`. No change in `amg-sketch` (S03 untouched).
  - `AsmStats::clusters` counts clusters of two or more nodes, the fixed cluster included.
- **Leftovers:** the drag runs synchronously for every size (no job above 2 000 unknowns yet;
  systems are per connected component, so typical mechanisms are small); a drag inside a
  sub-assembly context does not re-solve the parent context's joints until the commit's
  recompute; contact bisection is ASM-07 (a penetrating frame is reverted); motion-link features
  come with ASM-06 (the solver already handles `MotionLinkEval`).
- **Tests** (`crates/amg-doc/tests/joint_solver.rs`, 14; unit tests in `joints::{tests, rows,
  linalg}`): 1 `four_bar_crank_drag_through_360_degrees_follows_the_closed_form` (crank-rocker
  20/60/50/70, pose target in 1° steps: worst rocker error 6.0e-15 rad, no branch flip, frame p95
  0.12 ms; the commit is one `SetPendingPositions` with the crank state 2π); 2 `golden_1..6`
  (`tests/golden/asm/*.json`): 4-bar both branches × 36 angles 8.9e-16 rad; slider-crank × 36
  9.4e-13 mm; gear pair 2:1 by motion link driven 5 turns: angle error 1.8e-15 rad, phase error
  0; pin-slot with limits: 53 limit stops, values within bounds (excess ≤ 6.2e-13); RSSR × 36:
  output vs a Newton reference 1.3e-15 rad, closure 7.1e-15 mm; rigid loop 1 mm off:
  `Overconstrained` on the closing joint only, the others exact (1e-12); 3
  `every_residual_jacobian_matches_finite_differences_on_random_poses` (100 poses × all kinds,
  values and links = 2 200 blocks, random non-zero increments, worst relative error 2.7e-8); 4
  `hundred_runs_give_bit_identical_placements` (50-occurrence assembly, perturbed, 12 systems, 36
  iterations); 6 `an_over_constrained_loop_reports_the_later_joint_and_keeps_the_earlier_result`
  (a 5th revolute 3 mm off on a 4-bar); 7
  `editing_a_joint_with_a_pending_move_keeps_its_branch_and_revert_uses_the_captured_seed`. Also:
  satisfied seeds kept bit for bit and the unchanged key reused, `PlaceOccurrences` + base states
  (save / load, undo, delete), `BadPath` after a reparent, grounded / free / revolute drags.
  5: bench `benches/joints.rs` (`cargo bench --profile dev`, `AMG_STRICT_TIMING=1`): stage 50 occ /
  60 joints with a loop 0.80 ms (satisfied seeds) and 1.55 ms (perturbed, 36 iterations), budget
  5 ms; 500 occ mostly grounded / rigid 1.17 ms (budget 20 ms); unchanged key 54 µs (budget
  0.2 ms); drag frame 4-bar p95 0.15 ms, in the 50-occurrence assembly p95 0.35 ms (budget 2 ms).
  `cargo nextest run -p amg-doc`: 306 passed, 2 skipped; `-p amg-features`: 491 passed, 1 skipped;
  `-p amg-features --features occt --test assembly_joints --test assembly_bodies`: 24 passed;
  `-p amg-ui --test assembly --test assembly_move`: 21 passed. `cargo clippy --workspace
  --all-targets -- -D warnings` and `cargo clippy -p amg-doc -p amg-features --features
  amg-doc/occt,amg-features/occt --all-targets -- -D warnings` clean.

### 2026-12-01 - ASM-12 (joint-aware drag in the viewport, `amg-ui::assembly`, lane E; status Review)
- **Landed** (`crates/amg-ui/src/assembly/drag.rs`, additions to `glyphs.rs`, `state.rs`,
  `mod.rs`; tests `crates/amg-ui/tests/assembly_drag.rs`):
  - **Grab (Fusion):** with no tool active, a primary drag (no modifier) that starts on a body
    placed by an occurrence starts `DragTool` (`assembly.drag`) on that occurrence path through a
    new framework hook, `Registrar::viewport_grab` (see Interface changes). A drag on empty space,
    on a root body or with Ctrl / Shift / Cmd / Alt stays the select tool's box; a click still
    selects.
  - **Follow:** the grab point follows the pointer in the plane through it facing the camera;
    every pointer move is one `AsmDrag::update(DragTarget::Point)` (ASM-04), shown through the
    scene's placement overlay (`AppCx::set_placement_overlay`): no recompute, no upload. The
    joint glyphs follow the frame (`AssemblyLayer` takes the frame's placements while dragging
    and while the released place is held).
  - **Limits:** a `Stop::Limit` shows in the status bar as "Stopped: <Joint label> reached its
    maximum|minimum <value> (<bound>)" (timeline label, bound in display units; the nearer end of
    the joint's limits at the stopped value).
  - **DOF arrows:** the tool's overlay draws, for each joint touching a moved occurrence, two
    arrows per free value at its glyph (`JointGlyph::draw_dof`: tangent arrows on a 17 pt ring
    for rotations, ±38 pt arrows for slides); green while free, red for the stopped value.
  - **Release:** `AsmDrag::finish` (rest values, unwrapped states) → one `CommitBatch` "Drag"
    with `SetPendingPositions` (Direct mode: `PlaceOccurrences`); the released place (rest
    applied, `Placements::with_locals`) stays in the overlay until the evaluation catches up
    (ASM-02's hold). The Position panel then offers Capture Position / Revert. Esc cancels.
  - Grounded / fixed-by-joints components start the tool but do not move; the status bar says
    "<name> is grounded and cannot be moved" (or "... is fixed by its joints ...").
- **Deviations:**
  - The drag starts from the select tool (Fusion behaviour), not from a toolbar command; this
    needed the additive framework hook `GrabHandler` in `amg-ui::tool` (lane D code).
  - "Every occurrence that moved": `AsmDrag::finish` lists occurrences whose local transform
    changed (bitwise), the joint states of every joint in the dragged system.
  - The scene overlay and the glyph layer show a drag frame from the next frame's logic pass
    (the router runs layers before that frame's pointer input), i.e. one frame of latency, as for
    every tool.
- **Leftovers:** the Move tool's free-move preview still uses seeds, not `AsmDrag` (ASM-02
  note); no contact stop yet (ASM-07 `set_contact` is wired to the status text only); a grab on a
  deep sub-occurrence drags the system `AsmDrag::start` picks (deepest jointed one); the
  framework hook should be copied into S11 Interface changes by lane D.
- **Tests** (`tests/assembly_drag.rs`, 7 kittests; 1 unit test extended in `glyphs`), numbers
  from `--no-capture`:
  1. `dw1_dragging_the_coupler_moves_crank_and_rocker_and_commits_one_pending_move`: 4-bar
     (20/60/50/70, branch +1) from real `assembly.joint` revolutes, coupler grabbed with the
     pointer and pulled to its crank-60° place in 30 moves: 26 drag frames, crank at 60.000°,
     crank/coupler/rocker vs the closed form worst 1.3e-14; one undo entry "Drag" =
     [`SetPendingPositions`] with crank, coupler, rocker and the 4 joint states; Capture Position
     node vs pending: worst difference 0; undo capture + Revert: pre-drag placements, worst
     difference 0. `dw1_a_scripted_coupler_drag_follows_the_asm04_golden`: full turn in 1° steps
     with exact targets: 35 rows of `tests/golden/asm/four_bar.json` matched, worst rocker error
     2.4e-11 rad, every frame vs closed form ≤ 9.4e-12; `drag_to` p50 0.10 ms, p95 0.11–0.14 ms.
  2. `dw2_a_revolute_limited_to_0_90_stops_at_90_and_the_status_bar_says_why`: pulled to 130°,
     stopped at 90° (error 0), `Stop::Limit(joint, Rotation)`, status bar label "Stopped: Joint1
     reached its maximum rotation (90 deg)", DOF arrow marked stopped; release pending at 90°.
  3. `dw3_a_joint_with_a_rest_value_returns_to_it_on_release`: dragged to 60°, released at the
     30° rest (error 0); pending transform, joint state and evaluated placement at 30°.
  4. Evaluated-state swaps during every drag: 0 (DW1, DW2, DW4). `amg_ui.frame` while dragging:
     DW1 p50 0.60 ms, p95 1.2–1.7 ms, max 1.8 ms; DW4 (120 frames, 4-bar to crank 150°) p50
     0.55–0.62 ms, p95 0.78–0.88 ms, max 1.1 ms; 0 frames over 16 ms; asserted < 16 ms under
     `AMG_STRICT_TIMING=1` (passes).
  Also: a grounded component does not move and says why; a drag on empty space is still a
  window box. `cargo nextest run -p amg-ui --features testing`: 565 passed, 2 skipped (existing
  tests and snapshots unchanged).

### 2026-12-01 - ASM-05 (as-built joints, rigid groups, dialogs, lane E; status Review)
- **Landed in `amg-features::assembly`** (`asbuilt.rs`; helpers shared with `joint.rs`):
  - `assembly.as_built_joint` v1 (`AsBuiltJointFeature`, the Interfaces shape): the origin is on
    one component (the joint's "to" side, A), `other` is the second component ("from", B) and
    `captured` is the *same* frame in `other`'s leaf space, captured when the joint is made. The
    two frames coincide (no face-to-face turn as in `assembly.joint`), so the joint holds with
    every value 0 at creation and the stage moves nothing. Inputs are the origin's inner targets
    only (moving an occurrence re-runs nothing); limits as in `assembly.joint` (model parameters).
    Validation: both sides distinct, `captured` rigid (orthonormal, det +1 within 1e-9).
  - `assembly.rigid_group` v1 (`RigidGroupFeature`): ≥ 2 distinct non-empty member paths,
    `relative[i]` = member `i`'s leaf seen from member 0's (identity for member 0), captured; no
    inputs. Its `AsmItem::RigidGroup` is substituted by the ASM-04 union-find as one cluster.
  - Builders `as_built_joint(design, eval, context, kind, origin, other)` and
    `rigid_group(design, eval, context, members)` (paths from the root, captured from the solved
    placements); `AsmPrepError::Invalid(String)` for a built feature that fails validation.
- **Solver (`amg-doc::joints`), rigid-cluster substitution:** a cluster is one unknown seeded from
  its root (lowest node). New: when another member has a pending move that disagrees with the
  cluster (> 1e-9 mm) and the root has none (or that member is the only disagreeing pending member
  while ≥ 2 pending members agree, e.g. a Move after a drag that left all members pending), the
  root's seed is taken from that member, so moving one member with the Move tool moves the whole
  group instead of snapping back. `write_back` now compares with the incoming placement.
  Everything else of the substitution (grounded members fix the cluster, inconsistent rigid
  items → `Overconstrained` on the later one, `AsmStats::clusters`) was already in ASM-04.
- **Landed in `amg-ui::assembly`** (`as_built.rs`; Joint-dialog helpers shared in `joint.rs`):
  - **As-built Joint** (`assembly.as_built_joint`, Assemble group, S-key search; also the
    timeline editor). Fusion layout, one panel: *Components* (*Component 1*, *Component 2*: a
    click on a body picks the occurrence directly in the active component; preselected
    occurrences / bodies fill them), *Position* (snap selection with keypoint hover, as in the
    Joint dialog), *Motion* (the seven type pictograms, rotation / slide axis, pin-slot slide
    axis), *Limits* (collapsed: Minimum / Maximum / Rest per value), *Animate / Stop*. Default
    type Rigid (Fusion). The position may be on either component; that component becomes the
    "to" side. OK is disabled with the reason (missing selection, same component twice, position
    on neither component, bad limit). OK: one undo entry "As-built Joint" = `AddFeature` (+
    `SetOccurrenceTransforms` writing the displayed placement of a joined occurrence that has an
    uncaptured move, so Revert cannot pull the joint apart). Animate drives the "from" side through
    `snap_placement` over the limits' range (else a full turn / ±20 mm), shown in the placement
    overlay; nothing is previewed otherwise (nothing moves). Edit: loads components, position,
    type, axes and limits; re-captures only if a component or the position changed; commits
    "Edit As-built Joint" (`EditFeature`, `SetParamExpr` for changed bound limits).
  - **Rigid Group** (`assembly.rigid_group`, Assemble group; also the editor): *Components*
    multi-selection (a click toggles the occurrence; preselection fills it; every member listed
    with a "Remove <name>" button), triads on the members. OK: "Rigid Group" = `AddFeature` (+
    `SetOccurrenceTransforms` for members with uncaptured moves); edit: "Edit Rigid Group"
    (`EditFeature`, re-captured from the displayed placements when the member list changed).
  - Timeline names / icons / editors for both kinds; two new pictograms
    (`assembly-as-built-joint`, `assembly-rigid-group`, from `gen_cmd_icons.py`). As-built joints
    get the ASM-11 glyph automatically (they evaluate to `AsmItem::Joint`); rigid groups have no
    glyph.
- **Deviations:**
  - The as-built joint's "to" side is the component the position is picked on, whichever of
    Component 1 / 2 that is (the Interfaces struct has one origin and `other`), so joint values
    are measured from that component; Fusion's dialog does not expose the sides either.
  - No "Include Children" option in Rigid Group: members are the occurrences directly in the
    active component, and their sub-occurrences already move with them (joints inside a
    sub-assembly stay free, as Fusion with the option off).
  - Neither tool asks the position guard (note §3.5); pending moves of the joined / grouped
    occurrences are written to the effective layer by the commit instead, as the Joint dialog does.
- **Leftovers:** the Move tool's preview still moves only the picked member of a rigid group (the
  group follows after the commit through the solver rule above; making Move/Copy expand its
  targets to the cluster is a small ASM-02 follow-up); a rigid group of two members that both carry
  disagreeing pending moves keeps the root's (ambiguous case); no rigid-group glyph.
- **Tests** (`crates/amg-features/tests/assembly_asbuilt.rs`, 8; `crates/amg-ui/tests/assembly_as_built.rs`,
  6 kittests), numbers from `--no-capture`:
  1. `dw1_an_as_built_revolute_moves_nothing_then_a_drag_rotates_about_the_picked_axis_only`
     (A grounded at an oblique pose, origin on A turned 30° and offset (5, −3, 2) mm, B oblique):
     creation moves no placement (worst 0, budget 1e-12), joint rows 8.0e-15 mm, rotation 1.7e-16
     rad; `AsmDrag` DOF 1; 24 frames pulling around the axis with an off-axis wobble: axis point
     drift 1.3e-14 mm, axis direction drift 2.1e-15, turned up to π. All 7 types with the origin on
     the other component: worst creation move 0. Dialog (kittest, pointer clicks on mesh bars for
     both components, scripted position, "Revolute" button): one undo entry "As-built Joint" =
     [`AddFeature`], creation move 0, nothing pending; then a real viewport drag of the arm turned it
     0.9000 rad, axis point drift 1.8e-15 mm, axis direction drift 2.3e-16, joint value = turn.
  2. `dw2_a_rigid_group_of_three_moves_as_one_and_the_stats_show_the_cluster`: creation move 0;
     `AsmStats::clusters` 0 → 1; a pose drag of one member moves all three, relatives within 7.1e-15
     (frame and after the commit); a Move-tool pending move of a non-root member after that: the
     member stays where put (0) and the group follows, relatives 7.1e-15 (budget 1e-12).
     `dw2_a_jointed_rigid_group_turns_as_one_cluster` (one member revolute to a grounded part):
     clusters 1 → 2, unknowns 6 for 3 occurrences, DOF 1, a drag of the unjointed member turns the
     group about z (relatives 3.6e-15, turn about z 1.8e-15). Dialog (kittest: 5 pointer clicks
     toggling 3 members, one out and in again): one undo entry "Rigid Group" = [`AddFeature`],
     clusters 0 → 1; a viewport drag of one member moved all three, relatives 7.1e-15.
  3. `dw3_a_rigid_group_contradicting_a_rigid_joint_is_overconstrained`: group (captured before
     the joint) after a rigid joint → `Overconstrained` (45.8 mm) on the group, node warning
     "over-constrained ...", the joint's result kept (0); the other order reports the joint; a
     consistent group is Ok. Dialog: group from the dialog, then a contradicting rigid joint →
     `Overconstrained` (30.0 mm) on the joint, group result kept (0); editing the group in its
     timeline editor ("Remove Two", add Three) → "Edit Rigid Group" = [`EditFeature`], conflict gone.
  Also: refused inputs (same occurrence, unplaced path, non-rigid capture, < 2 / duplicate /
  empty members), limits evaluate as parameters, save / load of both kinds, moving an occurrence
  re-runs neither feature (0 computed), OK disabled with its reasons, preselection, animate at
  phase ¼ of 0..90° = 45° (error 1.8e-15), edit Revolute → Slider keeps origin, other and capture
  ([`EditFeature`] only), timeline icons / editors / commands registered.
  `cargo nextest run -p amg-doc`: 306 passed, 2 skipped; `-p amg-features`: 499 passed, 1 skipped;
  `-p amg-ui --features testing`: 571 passed, 2 skipped (existing tests and snapshots unchanged).
  Bench `asm04` (`cargo bench --profile dev -p amg-doc --bench joints`): stage 50 satisfied
  0.78 ms, perturbed 1.64 ms, unchanged key 57 µs, 500 rigid 1.30 ms, 4-bar drag frame 0.14 ms (as
  in ASM-04). `cargo clippy --workspace --all-targets -- -D warnings` and `cargo clippy -p amg-ui
  -p amg-features -p amg-doc --features amg-ui/testing,amg-doc/test-features --all-targets -- -D
  warnings` clean; `cargo fmt -p <crate> --check` clean for the three crates (`cargo fmt --all`
  hits the Windows command-line length limit in this checkout). OCCT tests not run (nothing here
  needs bodies; the `assembly.joint` refactor only moved code into shared helpers).

### 2026-12-07 - ASM-06 (motion links, Drive Joints, motion studies, lane E; status Review)
- **Landed in `amg-doc::joints`** (`drag.rs`; the link residual itself came with ASM-04):
  - `AsmDrag::drive_to` drives several joint values together. It ramps them in sub-steps of at most
    10° / 0.2·L (a linked joint counts too), so turns are counted; a target beyond its own limits is
    clamped to them (`Stop::Limit`), and a sub-step that cannot be met (another joint's limit, a
    linked limit, a dead centre, a contact) is bisected, so the mechanism goes as far as it can and
    every joint still holds. `Stop::Blocked` names the value when no limit or contact is the cause.
    A value that was reached is stored as exactly its target. `drive` is now a wrapper over it.
  - `AsmDrag::{for_joint, joint_state, joints, unknowns, drive_steps, release_drives, moved,
    finish_driven}`, `move_command`, `AsmError::Study`.
- **Landed in `amg-features::assembly`:**
  - `link.rs`: `assembly.motion_link` v1 (the Interfaces shape): v_b = k·v_a + c, with k from the two
    amounts (model parameters) and c from the values captured when the link was made, so creating a
    link moves nothing. Both joints must be in the link's component. The same joint with two of its
    values is a screw. Builder `motion_link`.
  - `motion.rs`: `MotionStudy` (`ExtRecord` `assembly.motion_study` v1, whole-record replace as for
    section analyses), `play` (one job for all `steps + 1` frames, warm-started step by step,
    progress, cancel), `Playback::command` ("use this frame"), `drive` (a long drive as a job).
- **Landed in `amg-ui::assembly`** (own pictograms, ASSEMBLE panel, S-key search):
  - **Motion Link** (also the editor of its timeline node): two joints by a click on their glyphs or
    from a list, the linked value for joints with several, an amount per joint, Reverse, Animate.
  - **Drive Joints:** joint, a field and a slider per value, live preview in the placement overlay
    without a recompute. The values the user set are driven; the joint's other values follow, and a
    value tied by a link (a screw) lets go when its partner is set. The dialog says which limit or
    joint stopped it. OK = one undo entry.
  - **Motion Study:** tracks with points (step, expression), a graph per track (click: go to the
    step, double click: add a point), step slider, Play / Pause, speed, Once / Loop / Back and Forth,
    "Use this Frame" (one pending move; the dialog stays open). OK saves the study as one undo entry.
    Browser folder "Motion Studies": edit, rename, delete.
- **Decisions and deviations:**
  - Rest values do not apply to a driven joint or a used frame (`finish_driven`): they would undo
    what was just set. They still apply after a viewport drag.
  - "Motion Study panel" is a tool dialog, not a docked panel, like the other assembly tools.
  - Playing starts at the positions on screen. After "Use this Frame", an undo or an edit the frames
    are computed again.
  - The tools do not ask the position guard: they need no captured positions.
- **Busy feedback (owner rule):** every study is computed by a job with a progress bar and a stop
  button; the UI thread only reads finished frames. A drive runs on the UI thread only when it is
  short (sub-steps x unknowns³ ≤ 260 000 and ≤ 100 sub-steps): 440° of the 4-bar takes 5 ms, 15 to
  19 ms when it is blocked on the way; anything longer is a job. Longest UI frame in the kittests: 1.7 ms during a
  drive of 100 000 turns, 2.3 ms during a 10 000-step study (which took 1.0 to 1.1 s).
- **Leftovers:**
  1. Renaming a parameter does not rewrite expressions in study records (`rename_param` rewrites
     parameters only). The study then says which expression fails.
  2. Contact (`play`'s `contact`) reverts the whole step; bisecting to the contact is ASM-07. The UI
     passes no contact check yet.
  3. Joints between the inner parts of a moved sub-assembly and its outside are not solved in a
     frame, only by the recompute after the commit (as in a drag).
  4. A link between joints of different components is refused.
- **Tests and numbers** (`amg-features/tests/assembly_motion.rs`, 12; `amg-ui/tests/assembly_motion.rs`,
  11 kittests; unit tests for tracks, the player and row keys):
  1. `dw1_a_gear_pair_linked_2_to_1_stays_in_phase_over_five_turns`: worst angle / phase error
     1.8e-15 rad (budget 1e-9).
  2. `dw2_a_rack_and_pinion_tracks_2_pi_r_per_turn`: worst slide error 1.4e-14 mm over two turns
     (budget 1e-9), off axis 0.
  3. `dw3_drive_joints_sets_45_degrees_exactly_in_one_pending_move` (typed "45 deg", OK): the stored
     value is bit-equal to π/4, one undo entry "Drive Joints" = [`SetPendingPositions`], no recompute
     during the preview, undo restores. `dw3_use_this_frame_commits_one_pending_move_for_that_frame`
     (4-bar, step 90 of 360): one undo entry = [`SetPendingPositions`] with the three transforms of
     the shown frame (bit-equal) and the crank at exactly π/2.
  4. `dw4_a_four_bar_study_of_360_steps_matches_the_golden_within_the_budget`: playback job median
     40 ms, max 46 ms (budget 200 ms, asserted under `AMG_STRICT_TIMING=1`); 36 golden rows, worst
     rocker error 2.4e-11 rad; worst placement entry against the closed form 2.9e-13.
  5. `dw5_a_study_survives_save_load_and_undo`.
  Also: screw link, links as parameters, refused links, own / linked limits, dead centre, rest
  values, two independent mechanisms, stops and contacts in a playback, cancel, glyph picks, link
  preview and edit, player modes, stop buttons, browser rows.
  `cargo nextest run -p amg-doc`: 325 passed, 2 skipped; `-p amg-features`: 742 passed, 1 skipped;
  `-p amg-ui --features testing`: 763 passed, 2 skipped (existing tests, goldens and snapshots
  unchanged); `-p amg-script --test features`: 8 passed (new `assembly.motion_link` fixture). `cargo
  clippy --workspace --all-targets -- -D warnings` and `cargo fmt -p <crate> --check` clean.

## Interface changes
Changes this spec needs in S01 (lane E; the ASM-13 ones are copied to S01, 2026-11-10; to be copied into S01's Interface changes by the
owning agent; all additive except where marked):
- **2026-11-09, ASM-13 (QUESTIONS #59):**
  - `Design` gains `pending_positions: PendingPositions` (`#[serde(default)]`, saved; no
    `FORMAT_VERSION` bump) and the accessors `pending_positions`, `has_pending_positions`,
    `captured_transform_at`, `seed_transform`.
  - `Command` gains `SetPendingPositions`, `CapturePositions`, `RevertPositions`.
    `SetOccurrenceTransforms` (S06, not yet in S01) writes the layer effective at the marker.
  - **Behaviour change:** `SetMarker` clears pending positions in the same undo entry.
  - **Behaviour change (DOC-03):** "occurrence transform bits" in the key and the transforms
    used to resolve `EntityRef::InContext` / `Dependency::Occurrence` become
    `captured_transform_at(o, index)` of the node being computed, read from a position table
    the timeline pass updates at each computed (not suppressed) `assembly.capture_position`
    node, instead of `Occurrence::transform`. Without capture nodes the hashed bits are the
    same, so existing caches stay valid. Pending moves are never hashed into feature keys.
  - Built-in feature kind `assembly.capture_position` v1 registered by `amg-doc` (like
    `core.base`), so files with captures load without `amg-features`.
  - `DocEvent::PendingPositionsChanged`.
  - The assembly stage key (S06 note §7) includes the pending layer.
- **2026-11-11, ASM-09** (all additive, recorded in S01 and S02 Interface changes the same day):
  `BodyChangeKind::Moved { component, geom, naming }` and its cache-file wire variant;
  `stub::Shape::{from_brep, brep, transformed}`; `amg_brep::Shape::volume()`.
- **2026-11-25, ASM-10** (recorded in S11 Interface changes the same day): additive `amg-ui`
  browser hooks and `CmdEnv` fields, and a scene adapter fix; lane C's Mesh / Combine dialogs use
  the active component as the feature context. No change to `amg-doc` or `amg-features`.
- **2026-11-26, ASM-02** (recorded in S11 Interface changes the same day): new additive `amg-ui`
  framework module `guard` (position guard: `GuardedAction`, `PositionGuard`, `guarded`,
  `Registrar::position_guard`; the timeline's marker, reorder and edit go through it while moves
  are pending) and `AppCx::set_placement_overlay`. No change to `amg-doc` or `amg-features`.
- **2026-12-01, ASM-03** (all additive; recorded in S01, S05 and S11 Interface changes the same
  day):
  - `amg-doc` (S01): module `joints` grows the joint data and math of the Interfaces block
    (`snap_placement` without `ctx_world`); `FeatureOutput::assembly`; `Evaluated::{asm_item,
    asm_items, set_asm_item}`; `ConstructionGeom::Frame(Transform)` and its cache-file wire
    variant; the output codec refuses outputs with an assembly item (recompute on open);
    `Placements::{parent_of, component_of, relative}`.
  - Lane A code (S05) that matched `ConstructionGeom` exhaustively got one arm each:
    `construct::resolve` (a frame reads as its xy plane), `construct::display` (`placed` moves it,
    `display_extent` shows a point marker at its origin), `construct::dialog` (`Accepts::fits`:
    a frame fits plane inputs), `sketch::project` (projects its origin point).
  - Lane D code (S11): `browser::framework` lists a frame construction as "Joint Origin".
- **2026-12-01, ASM-11** (recorded in S11 Interface changes the same day): `icons::cmd::ASSEMBLY_SET`
  gains `ASSEMBLY_JOINT` and `ASSEMBLY_JOINT_ORIGIN` (the generator `gen_cmd_icons.py` also writes
  the seven `joint-*` type glyphs). No change to `amg-doc`, `amg-features` or `amg-render`.

- **2026-12-01, ASM-04** (all additive; recorded in S01 Interface changes the same day; no change
  in `amg-sketch`, so nothing for S03):
  - `amg_doc::joints`: `AsmDiagnostic`, `AsmIssue` (+ `message`, `is_warning`), `SolveOptions`,
    `AsmSolution`, `AsmStats`, `solve_assembly` (Interfaces shapes); `assembly_stage`,
    `StageOutput`, `items_in_order`; `AsmDrag` (`start`, `update`, `drive`, `set_contact`,
    `finish`, plus `dof`, `moving`), `DragTarget`, `DragFrame`, `Stop`, `ContactCheck`.
  - `Command::PlaceOccurrences { moves, joint_states }` (instead of a `joint_states` field on
    `SetOccurrenceTransforms`, which stays as it is).
  - `Design::joint_states` base layer (serde-defaulted, omitted while empty),
    `Design::{base_joint_state, place_joint_states}`; `Design::joint_state` falls back to it.
  - `Evaluated::{asm_diagnostics, joint_state, asm_dof, asm_stats, set_asm_solution}`; the
    assembly stage writes solved placements and turns findings into node warnings.
  - `GeomCache` keeps the last 4 assembly-stage solutions (cleared with the cache).
  - `joints::capture_command` also captures solved joint states.
  - `amg_doc::testing::{TestJoint, TestAsm, TestLimit}` (`test.joint`, test features only).
- **2026-12-01, ASM-12** (all additive):
  - `amg-doc` (S01, recorded there the same day): `Placements::with_locals(&self, moves) ->
    Placements`.
  - `amg-ui` framework (lane D, S11; to be copied into S11 Interface changes): `tool::GrabHandler`
    (`fn(&CmdEnv, &HoverHit, egui::Modifiers) -> Option<Box<dyn Tool>>`),
    `Registrar::viewport_grab`, `UiRegistry::grab_handlers`; the router offers a primary drag
    that starts within 8 pt of the hover answer, with no tool active and not taken by
    navigation, to the handlers before the select tool's box. Without a handler (or when every
    handler declines) nothing changes.
- **2026-12-01, ASM-05** (additive except one solver behaviour change; recorded in S01 and S11
  Interface changes the same day):
  - `amg-doc` (S01): no API change. The solver re-seeds a rigid cluster from a member that was
    moved on its own (pending move disagreeing with the cluster), so moving one member of a rigid
    group moves the group; `write_back` compares with the incoming placement.
  - `amg-features::assembly` (lane E): `AsBuiltJointFeature`, `RigidGroupFeature`,
    `AS_BUILT_JOINT_KIND`, `RIGID_GROUP_KIND`, `as_built_joint`, `rigid_group`,
    `AsmPrepError::Invalid(String)`.
  - `amg-ui` framework (lane D, S11): `icons::cmd::ASSEMBLY_AS_BUILT_JOINT`,
    `ASSEMBLY_RIGID_GROUP` (two generated pictograms).
- **2026-12-07, ASM-06** (additive; recorded in S01 and S11 Interface changes the same day):
  - `amg-doc` (S01): `AsmDrag::{for_joint, drive_to, drive_steps, release_drives, unknowns, joints,
    joint_state, moved, finish_driven}`, `AsmDrag: Clone`, `Drive`, `MAX_TURN`, `move_command`,
    `Stop::Blocked`, `AsmError::Study`, `From<amg_core::Cancelled>` and `amg_core::Diagnostic` for
    `AsmError`. `Stop` is matched exhaustively by callers: one new arm in `amg-ui::assembly::drag`.
  - `amg-features::assembly` (lane E): `MotionLinkFeature`, `MOTION_LINK_KIND`, `motion_link`,
    `motion`.
  - `amg-ui` framework (lane D, S11): `icons::cmd::ASSEMBLY_{DRIVE_JOINTS, MOTION_LINK,
    MOTION_STUDY}` (three generated pictograms).
Requests this spec makes of other specs are listed under Interfaces → "Needed from other specs".

### 2026-11-30 - UI-24 command icons (S11, lane D)

- `amg-ui::assembly` registers `icons::cmd::ASSEMBLY_SET`; the 11 commands and the two timeline infos use their own `icons::cmd::ASSEMBLY_*` pictograms (browser markers keep `icon_ids`; no behaviour change).
