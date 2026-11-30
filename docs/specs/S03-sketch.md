# S03 — Sketching & constraint solver

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 |
| **Crates** | `amg-sketch`, `amg-features::sketch` (sketch-mode UX in `amg-ui` is lane D's UI-09) |
| **Lane** | B |
| **Depends on** | S00 (FND-03 core types); S01 for `Feature`, `Expr`, `EntityRef`, commands (SK-19, SK-09); S02 for projection/intersection queries (SK-09) |
| **Parity** | Sketch section of parity matrix |
| **Design notes** | [`docs/notes/sketch-solver.md`](../notes/sketch-solver.md) (solver design, ADR-007 options, SK-13 benchmark plan) |

## Summary
2D parametric sketches on planes and planar faces. This covers entities, geometric
constraints, dimensions, a robust and fast constraint solver with DOF feedback, and
profile/region detection that produces faces with holes and stable ids for
extrude/revolve.

## Scope
**In:**
- Entity model and parameter vector.
- Constraints and dimensions (driving/driven).
- Solver: solve, drag, DOF status, conflict diagnosis.
- Profile/region detection with stable profile ids.
- Geometry queries and inference hooks for the UI.
- Composite builders (rectangles, slots, polygons).
- Sketch edit ops (trim, extend, break, offset, fillet, chamfer, mirror, patterns, move/scale).
- Ellipses, splines, conics.
- Projection/include/intersect of 3D geometry.
- Text.
- DXF/SVG import.
- The timeline feature `amg-features::sketch` (Expr-driven dimensions, edit commands).
- 3D sketch (P2).

**Out:**
- UI tool interaction, rendering of glyphs, inference *rules* (S11 UI-09 uses SK-20 hooks).
- DXF/SVG export (S12 IO-08).
- Turning profiles into B-rep faces (S02/S04; `amg-brep` builds faces from the 2D loops given
  here).
- Mesh section sketch (S07 MESH-14, built on SK-08).
- Assembly joint solving (S06 ASM-04 may reuse `amg_sketch::solve::system`).

## Design

### Layering
- `amg-sketch` is a domain crate. It depends only on `amg-core` (and optionally `amg-jobs`
  for cancellation), plus `nalgebra`, `faer`, `serde` and `smallvec`.
- It knows nothing about `amg-doc`. Dimension values are plain `f64` (mm / rad) inside
  `amg-sketch`. Their **source of truth is an S01 `Expr`** stored by the timeline feature
  `amg-features::sketch::SketchFeature`, which evaluates the expressions in the recompute
  context and writes the values before solving.
- Projected geometry is identified inside `amg-sketch` only by an opaque `ExternalLinkId`.
  The `EntityRef` behind it lives in `SketchFeature`.

### Entities and parameter vector
- All solver unknowns are `f64` entries of one `ParamStore` vector. Lengths are in mm in
  sketch-plane coordinates, angles and curve parameters in radians.
- Entities reference parameters (`ParamId`) or other entities (points). Parameters are
  allocated when an entity is created and never move. Deleted entities free their slots
  lazily, and `Sketch::compact()` (called on save) renumbers.

| Entity | Own params | Sub-entities | Internal equations | DOF |
|---|---|---|---|---|
| Point | `x, y` | — | — | 2 |
| Line | — | start, end points | — | 4 |
| Circle | `r` | centre point | — | 3 |
| Arc (CCW start→end) | — | centre, start, end points | `|s−c| − |e−c| = 0` | 5 |
| Ellipse (SK-22) | `b` (minor radius) | centre point, major-axis end point | — | 5 |
| Elliptical arc (SK-22) | `b, t0, t1` | centre, major-axis end, start, end points | start/end lie at `t0`/`t1` (4 eqs) | 7 |
| B-spline, control-point form (SK-08) | weights (if rational) | pole points | — | 2·poles (+ weights) |
| B-spline, fit-point form (SK-08) | — | fit points, optional tangent handles | poles are a linear map of fit points (not unknowns) | 2·fit points (+ handles) |
| Conic (SK-08) | `rho` | start, end, apex points | — | 7 |

- Arcs use SolveSpace's centre/start/end form, not PlaneGCS's angle form. Endpoints are then
  real points, so coincident/tangent constraints are uniform and there is no angle
  wrap-around in the unknowns.
- Entity flags: `construction` (excluded from profiles) and `origin` (`User`,
  `Projected(link)` with all params locked, `Imported`).
- Text (SK-10) is a *text block*: an anchor point plus a direction point (2 points, so the
  block moves and rotates rigidly), a height and a string. The block generates locked spline
  outlines.
- **Ids are stable and never reused.** `EntityId(u32)` and `ConstraintId(u32)` are allocated
  monotonically per sketch and serialized. S01's `TopoName` examples
  (`from SketchCurve(S3, Line#12)`) and profile ids rely on them. Collections are
  `BTreeMap` for deterministic iteration.
- **Sketch plane.** It is `amg_core::Plane` (S00 FND-03: right-handed frame with
  `to_local`/`to_world`/`to_transform`). Sketch x/y are the plane's `x`/`y`. The plane is
  resolved by `SketchFeature` (origin plane, construction plane or planar face) at every
  recompute.

### Constraints and dimensions
Each constraint expands to one or more residual equations with hand-written analytic
Jacobians. Signed forms, with the orientation captured at creation, preserve chirality
(arcs don't flip).

| Constraint | Applies to | Rows | Residual (sketch; `d = b − a` of a line) | Substitutable |
|---|---|---|---|---|
| Coincident | point–point | 2 | `p − q` | yes |
| PointOnCurve | point–line / circle / arc / ellipse / spline | 1 (+aux) | line: `cross(d, p−a)/|d|`; circle: `|p−c| − r`; ellipse/spline: `p − C(t)` with aux param `t` (2 rows) | — |
| Midpoint | point–line | 2 | `2p − a − b` | — |
| Horizontal / Vertical | line or point pair | 1 | `a_y − b_y` / `a_x − b_x` | yes |
| Parallel / Perpendicular | line–line | 1 | `cross(d1,d2)/(|d1||d2|)` / `dot(d1,d2)/(|d1||d2|)` | — |
| Collinear | line–line | 2 | both points of line 2 on line 1 | — |
| Tangent | line–circle/arc, circle/arc–circle/arc, curve–curve at shared endpoint | 1 | line: signed `dist(c, line) − r`; circles: `|c1−c2| − (r1 ± r2)` (`TangentKind`); endpoint: `cross(t1, t2)` with a stored direction sign | — |
| Curvature (G2) (SK-08) | curve–curve at shared endpoint | 2 | tangent + equal signed curvature | — |
| Concentric | circle/arc/ellipse pair | 2 | centres coincident | yes |
| Equal | line–line (length), circle/arc (radius), line–arc (length) | 1 | `|d1| − |d2|`, `r1 − r2` | radius: yes |
| Symmetric | point pair / like curves about a line | 2 | midpoint on axis + `dot(q−p, axis_dir)` | — |
| Fix | any entity | — | locks params (removed from unknowns) | yes |
| **Dimensions** (`value`, driving/driven) | | | | |
| Distance | point–point, point–line, line–line (parallel), point/line–circle edge | 1 | `|p−q| − v` / signed perpendicular distance − `v` | — |
| Horizontal / Vertical distance | point pair | 1 | `side · (q_x − p_x) − v` | — |
| Length | line | 1 | `|d| − v` | — |
| Angle | line–line | 1 | `atan2(cross, dot)` of oriented directions − `v`, wrapped to (−π, π] | — |
| Radius / Diameter | circle, arc | 1 | `r − v` / `2r − v` | — |
| ArcLength | arc | 1 | `r · sweep − v` | — |
| Ellipse major/minor (SK-22) | ellipse | 1 | `|m − c| − v` / `b − v` | — |

- **Driven** dimensions add no equations. They are measured after the solve and reported in
  `SolveReport::driven`.
- **Angular residuals** are scaled by the characteristic length `L_c` (bbox diagonal, ≥ 1 mm)
  so one tolerance applies to all rows.
- **Auxiliary params** (curve parameter `t` for point-on-ellipse/spline) are owned by the
  constraint and stored in `Constraint::aux`.

### Solver (ADR-007; full design in the note)
Pipeline: build system → substitution (union-find aliasing) → connected components →
Dulmage–Mendelsohn blocks → per-block damped weighted minimum-norm Gauss–Newton/LM (dense
`nalgebra` ≤ 64 unknowns, sparse `faer` above) → optional DOF analysis and diagnosis.
Details:

- **Caching.** The decomposition and sparsity pattern are cached per
  `Sketch::structure_rev`, so value-only edits and drags skip the symbolic work.
- **DOF analysis.** Rank-revealing column-pivoted QR / SVD of `J` at the solution gives
  `DOF = n − rank`. Null-space rows give per-entity `Under` / `Full`. A dependency group puts
  its members to `Over`.
- **Diagnosis.** Dependent rows from QR of `Jᵀ` are mapped to constraint groups and
  classified as redundant (consistent), conflicting, or `DegenerateConfiguration`
  (witness-perturbation tie-break). Large groups are refined SolveSpace-style by
  leave-one-out rank tests.
- **Drag.** Dragged params are set to the cursor target and given a large movement cost in the
  weighted min-norm step. The solve warm-starts from the previous frame, and the cache is kept
  for the session. PlaneGCS-style SQP is benchmarked as an alternative in SK-13.
- **Backends.** `SolverBackend` trait. `NativeSolver` is always built. `SlvsSolver` exists only
  with cargo feature `slvs` (GPL-3, dev/test oracle per ADR-012; see the note §4).
- **Gate.** SK-03 (production solver) is gated by the ADR-007 decision. SK-13 produces the
  data for that decision. SK-01, SK-02, SK-06, SK-14 and SK-21 do not depend on the decision:
  they only use the data model and residual definitions, which both options share.
- **Threading.** All solver entry points are synchronous, `Send`, and take a cancellation
  callback. UI-09 runs solves and drag steps on an `amg-jobs` worker with latest-wins
  coalescing of cursor events. Nothing here runs on the UI thread by contract.

### Profiles (regions)
1. **Input:** non-construction curves (user + projected), as trimmed `Curve2`.
2. **Intersections:** broad phase with AABB sweep-and-prune, narrow phase analytic for
   line/arc/circle (SK-06), plus ellipse/spline/conic intersectors (SK-22, SK-08: Bézier
   clipping + Newton refinement).
3. **Split and weld:** split curves at intersection params. Weld vertices within
   `weld_tol` (default 1e-6 mm) with a grid hash. Merge collinear/co-circular overlapping
   spans into one edge carrying all source ids.
4. **Graph:** build a half-edge graph. Around each vertex, sort outgoing half-edges by tangent
   angle, breaking ties by signed curvature (for tangent arcs). `next` = the clockwise-adjacent
   twin. Prune dangling edges iteratively and report them as `open_chains`.
5. **Faces:** each face cycle's signed area comes from the exact Green integral for lines and
   arcs (Gauss–Legendre for ellipse/spline). CCW bounded cycles are outer loops, CW cycles are
   holes. Holes go to the smallest enclosing outer loop (containment tree). Every bounded face
   of the arrangement is one `Profile`. An island inside a hole is its own profile, as in
   Fusion.
6. **Issues** (feeds "sketch doctor"): gaps between endpoints in `(weld_tol, gap_warn_tol]`
   (default 0.01 mm), overlapping curves, self-intersecting splines, zero-length entities.
   Gaps are **not** healed automatically (open question 3).
7. **Stable ids (SK-15):** `ProfileId = hash64(sorted boundary edge keys)`. An edge key is
   `(source EntityId, start VertexKey, end VertexKey)`, and a `VertexKey` is
   `Endpoint(entity, End)`, `Intersection { a, b, ordinal }` (`a < b`, ordinal by parameter
   along `a`) or `Seam(entity)`. Dimension edits that keep the arrangement topology keep every
   `ProfileId`. When topology changes, `ProfileFingerprint` (area, centroid, bbox, source-set)
   lets S01 persistent naming match old to new (`ProfileSet::match_previous`). Profile
   `EntityRef`s are `Sketch#S / Profile / <ProfileId>`, with the fingerprint as fallback (input
   for DOC-11).

### Feature integration (`amg-features::sketch`)
- `SketchFeature` implements S01's `Feature`. Its inputs are the plane reference, the
  parameters referenced by its dimension `Expr`s, and projection `EntityRef`s.
- `compute` does, in order: resolve the plane, evaluate dimension `Expr`s (unit-checked:
  length → mm, angle → rad, ratio → dimensionless), refresh projected geometry (SK-09),
  `NativeSolver::solve` warm-started from the stored values, detect profiles, and output
  `FeatureOutput { sketch: Some(Arc<SketchGeom>) }`.
- A failed solve sets health `Warning` with the diagnosis and keeps the last good geometry
  (Fusion behaviour). It never aborts downstream recompute.
- Each driving dimension `Expr` is returned by `Feature::exprs_mut`. S01 then creates the
  model parameter (`d12`…) and rewrites it to `Expr::Param`. Driven dimensions should be
  exposed read-only (S01 request, open question 5).
- Sketch-mode edits: `SketchFeature::apply(SketchEdit)` on a clone, then S01
  `Command::EditFeature { id, feature }`. Undo/redo and the Python API come for free. Drag
  previews don't create undo entries. Only the final `SketchEdit::CommitDrag` does.

## Interfaces

All types are in `amg-sketch` unless prefixed. Lengths are in mm in sketch coordinates,
angles in radians, all `f64`. `Point2`/`Vec2`/`Plane`/`Aabb2`/`Segment2`/`Transform`/`Tolerance` are
the `amg-core` aliases (S00 FND-03). Collections are deterministic. Signatures marked
`// SK-xx` land with that WP; their exact shape may still change during it.

```rust
// ───────────────────────── amg_sketch::ids ─────────────────────────
use serde::{Deserialize, Serialize};

macro_rules! id { ($n:ident) => {
    #[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
    pub struct $n(pub u32);
}}
id!(EntityId); id!(ConstraintId); id!(ParamId); id!(ExternalLinkId);

// ───────────────────────── amg_sketch::model ───────────────────────
use std::collections::BTreeMap;
use smallvec::SmallVec;
use amg_core::{Aabb2, Plane, Point2, Segment2, Tolerance, Transform, Vec2};

// The sketch plane is `amg_core::Plane` (S00): `to_local`, `to_world`, `to_transform`.

#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ParamFlags { pub locked: bool }

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ParamStore { values: Vec<f64>, flags: Vec<ParamFlags> }
impl ParamStore {
    pub fn get(&self, p: ParamId) -> f64;
    pub fn set(&mut self, p: ParamId, v: f64);
    pub fn flags(&self, p: ParamId) -> ParamFlags;
    pub fn as_slice(&self) -> &[f64];
    pub fn len(&self) -> usize;
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EntityOrigin { User, Projected(ExternalLinkId), Imported }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum EntityKind {
    Point { x: ParamId, y: ParamId },
    Line { start: EntityId, end: EntityId },
    Circle { center: EntityId, radius: ParamId },
    /// CCW from `start` to `end`; |start−center| = |end−center| is an internal equation.
    Arc { center: EntityId, start: EntityId, end: EntityId },
    Ellipse { center: EntityId, major: EntityId, minor_radius: ParamId },            // SK-22
    EllipticArc { center: EntityId, major: EntityId, minor_radius: ParamId,
                  start: EntityId, end: EntityId, t0: ParamId, t1: ParamId },        // SK-22
    Spline(SplineDef),                                                              // SK-08
    /// Quadratic rational Bezier start->end, shoulder point `apex`, weights (1, rho/(1-rho), 1);
    /// passes through S + rho (apex - S), S = (start + end)/2; parameter range [0, 1].
    Conic { start: EntityId, end: EntityId, apex: EntityId, rho: ParamId },          // SK-08
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]                          // SK-08
pub enum SplineDef {
    Control { degree: u8, poles: Vec<EntityId>, weights: Option<Vec<ParamId>>,
              knots: Vec<f64>, periodic: bool },
    /// Cubic interpolation at frozen chord-length parameters `params` (one per point, 0..1).
    Fit { points: Vec<EntityId>, start_tangent: Option<EntityId>,
          end_tangent: Option<EntityId>, params: Vec<f64>, periodic: bool },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entity { pub kind: EntityKind, pub construction: bool, pub origin: EntityOrigin }

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HvTarget { Line(EntityId), Points(EntityId, EntityId) }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TangentKind { External, Internal, AtEndpoint { reversed: bool } }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Side { Positive, Negative }                       // captured at creation (chirality)
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct AngleBranch { pub reverse_a: bool, pub reverse_b: bool }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConstraintKind {
    Coincident { a: EntityId, b: EntityId },
    PointOnCurve { point: EntityId, curve: EntityId },
    Midpoint { point: EntityId, line: EntityId },
    Horizontal(HvTarget),
    Vertical(HvTarget),
    Parallel { a: EntityId, b: EntityId },
    Perpendicular { a: EntityId, b: EntityId },
    Collinear { a: EntityId, b: EntityId },
    Tangent { a: EntityId, b: EntityId, kind: TangentKind },
    /// Tangent + equal signed curvature at the named shared ends (SK-08).
    Curvature { a: EntityId, b: EntityId, a_end: End, b_end: End, reversed: bool },
    Concentric { a: EntityId, b: EntityId },
    Equal { a: EntityId, b: EntityId },
    Symmetric { a: EntityId, b: EntityId, axis: EntityId },
    Fix { entity: EntityId },
    Dimension(Dimension),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum DimensionKind {
    Distance { a: EntityId, b: EntityId, side: Side },
    HorizontalDistance { a: EntityId, b: EntityId, side: Side },
    VerticalDistance { a: EntityId, b: EntityId, side: Side },
    Length { line: EntityId },
    Angle { a: EntityId, b: EntityId, branch: AngleBranch },
    Radius { curve: EntityId },
    Diameter { curve: EntityId },
    ArcLength { arc: EntityId },
    EllipseMajor { ellipse: EntityId },                                             // SK-22
    EllipseMinor { ellipse: EntityId },                                             // SK-22
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Quantity { Length, Angle }                        // what `value` means (mm | rad)

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Dimension {
    pub kind: DimensionKind,
    /// mm or rad, written by `amg-features::sketch` from the S01 `Expr` before each solve.
    pub value: f64,
    pub driving: bool,
    pub label_pos: Point2,                                 // UI placement only
}
impl DimensionKind { pub fn quantity(&self) -> Quantity; }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Constraint { pub kind: ConstraintKind, pub aux: SmallVec<[ParamId; 1]> }

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Sketch { /* plane, ParamStore, BTreeMap<EntityId, Entity>,
                       BTreeMap<ConstraintId, Constraint>, id counters, revisions */ }

impl Sketch {
    pub fn new(plane: Plane) -> Self;
    pub fn plane(&self) -> &Plane;
    pub fn set_plane(&mut self, plane: Plane);
    pub fn params(&self) -> &ParamStore;
    pub fn params_mut(&mut self) -> &mut ParamStore;       // bumps values_rev
    pub fn entity(&self, id: EntityId) -> Option<&Entity>;
    pub fn entities(&self) -> impl Iterator<Item = (EntityId, &Entity)> + '_;
    pub fn constraint(&self, id: ConstraintId) -> Option<&Constraint>;
    pub fn constraints(&self) -> impl Iterator<Item = (ConstraintId, &Constraint)> + '_;

    pub fn add_point(&mut self, p: Point2) -> EntityId;
    pub fn add_line(&mut self, a: Point2, b: Point2) -> EntityId;      // creates 2 points
    pub fn add_line_between(&mut self, a: EntityId, b: EntityId) -> Result<EntityId, SketchError>;
    pub fn add_circle(&mut self, center: Point2, r: f64) -> Result<EntityId, SketchError>;
    pub fn add_arc(&mut self, center: Point2, start: Point2, end: Point2) -> Result<EntityId, SketchError>;
    pub fn add_entity(&mut self, kind: EntityKind, construction: bool,
                      origin: EntityOrigin) -> Result<EntityId, SketchError>;  // generic
    pub fn alloc_param(&mut self, value: f64, flags: ParamFlags) -> ParamId;
    pub fn set_construction(&mut self, id: EntityId, on: bool) -> Result<(), SketchError>;
    /// Removes the entities, their dependent sub-entities, and every constraint touching them.
    pub fn remove_entities(&mut self, ids: &[EntityId]) -> Result<RemoveReport, SketchError>;

    /// Validates entity kinds and stores `kind` as given.
    pub fn add_constraint(&mut self, kind: ConstraintKind) -> Result<ConstraintId, SketchError>;
    /// Like `add_constraint`, but first recomputes `Side`/`TangentKind`/`AngleBranch` in `kind`
    /// from the current geometry so the new residual is zero-signed correctly (SK-02).
    pub fn add_constraint_oriented(&mut self, kind: ConstraintKind) -> Result<ConstraintId, SketchError>;
    pub fn remove_constraint(&mut self, id: ConstraintId) -> Result<(), SketchError>;
    pub fn set_dimension_value(&mut self, id: ConstraintId, value: f64) -> Result<(), SketchError>;
    pub fn set_driving(&mut self, id: ConstraintId, driving: bool) -> Result<(), SketchError>;

    pub fn curve(&self, id: EntityId) -> Option<geom::Curve2>;      // evaluated geometry
    pub fn structure_rev(&self) -> u64;                             // add/remove/kind change
    pub fn values_rev(&self) -> u64;                                // any param/value change
    pub fn compact(&mut self);                                      // renumber ParamIds only
}

#[derive(Clone, Debug, Default)]
pub struct RemoveReport { pub entities: Vec<EntityId>, pub constraints: Vec<ConstraintId> }

// ───────────────────────── amg_sketch::error ───────────────────────
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SketchError {
    #[error("unknown entity {0:?}")]
    UnknownEntity(EntityId),
    #[error("unknown constraint {0:?}")]
    UnknownConstraint(ConstraintId),
    #[error("constraint needs {expected}, but entity {entity:?} is a {found}")]
    WrongEntityKind { entity: EntityId, expected: &'static str, found: &'static str },
    #[error("constraint {0:?} is not a dimension")]
    NotADimension(ConstraintId),
    #[error("invalid value {value} for {what}")]
    InvalidValue { what: &'static str, value: f64 },
    #[error("entity {0:?} is locked (projected or fixed)")]
    Locked(EntityId),
    #[error("degenerate geometry: {0}")]
    Degenerate(&'static str),
    #[error("operation not applicable: {0}")]
    NotApplicable(&'static str),
    #[error("cancelled")]
    Cancelled,
}

// ───────────────────────── amg_sketch::geom ────────────────────────
// `Aabb2` and `Segment2` are the amg-core (S00) types; the rest are sketch-specific.
#[derive(Copy, Clone, Debug, PartialEq)] pub struct Circle2 { pub center: Point2, pub radius: f64 }
/// `sweep` > 0 is CCW, |sweep| ∈ (0, 2π].
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Arc2 { pub center: Point2, pub radius: f64, pub start_angle: f64, pub sweep: f64 }
/// Full ellipse when `t1 − t0 = 2π`.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct EllipseArc2 { pub center: Point2, pub major: Vec2, pub minor_radius: f64, pub t0: f64, pub t1: f64 }
#[derive(Clone, Debug, PartialEq)]
pub struct BSpline2 { pub degree: u8, pub knots: Vec<f64>, pub poles: Vec<Point2>, pub weights: Option<Vec<f64>> }

#[derive(Clone, Debug, PartialEq)]
pub enum Curve2 { Line(Segment2), Circle(Circle2), Arc(Arc2), Ellipse(EllipseArc2), BSpline(BSpline2) }
impl Curve2 {
    pub fn param_range(&self) -> (f64, f64);
    pub fn eval(&self, t: f64) -> Point2;
    pub fn derivative(&self, t: f64) -> Vec2;
    pub fn closest(&self, p: Point2) -> (f64, Point2);
    pub fn bbox(&self) -> Aabb2;
    pub fn reversed(&self) -> Curve2;
    pub fn trimmed(&self, t0: f64, t1: f64) -> Curve2;
    pub fn is_closed(&self) -> bool;
    pub fn length(&self) -> f64;
}
pub fn intersect(a: &Curve2, b: &Curve2, tol: &Tolerance) -> SmallVec<[CurveHit; 4]>;
#[derive(Copy, Clone, Debug)] pub struct CurveHit { pub ta: f64, pub tb: f64, pub point: Point2, pub tangential: bool }

// ───────────────────────── amg_sketch::solve ───────────────────────
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Algorithm { Auto, GaussNewtonMinNorm, LevenbergMarquardt, DogLeg }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DofAnalysis { None, Total, PerEntity }

#[derive(Clone, Debug)]
pub struct SolveOptions {
    pub algorithm: Algorithm,     // default Auto (chosen by SK-13/SK-03)
    pub tolerance: f64,           // max |residual| in mm (scaled), default 1e-10
    pub max_iterations: u32,      // per block, default 50
    pub dof: DofAnalysis,         // default None
    pub diagnose: bool,           // run diagnosis when not Converged; default true
}
impl Default for SolveOptions { fn default() -> Self; }

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SolveStatus { Converged, ConvergedRedundant, Inconsistent, DidNotConverge, Cancelled }

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConstraintState { Under, Full, Over }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct EntityStatus { pub state: ConstraintState, pub free_dof: u8 }
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DofReport { pub dof: u32, pub entities: BTreeMap<EntityId, EntityStatus> }

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GroupKind { Redundant, Conflicting, DegenerateConfiguration }
#[derive(Clone, Debug, PartialEq)]
pub struct DependencyGroup { pub kind: GroupKind, pub constraints: Vec<ConstraintId> }   // sorted
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Diagnosis { pub groups: Vec<DependencyGroup> }

#[derive(Clone, Debug)]
pub struct SolveReport {
    pub status: SolveStatus,
    pub iterations: u32,
    pub max_residual: f64,
    pub unsatisfied: Vec<ConstraintId>,
    pub driven: BTreeMap<ConstraintId, f64>,  // measured driven dimension values
    pub dof: Option<DofReport>,
    pub diagnosis: Option<Diagnosis>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ConstraintCheck {
    Independent,
    Redundant { with: Vec<ConstraintId> },
    Conflicting { with: Vec<ConstraintId> },
}

#[derive(Copy, Clone, Debug)]
pub struct DragSpec { pub entity: EntityId, pub grab: Point2 } // grab point in sketch coords
#[derive(Copy, Clone, Debug)]
pub struct DragStep { pub status: SolveStatus, pub iterations: u32, pub max_residual: f64 }

pub trait DragSession: Send {
    /// Moves the grabbed point toward `target` (sketch coords) and re-solves (SK-05).
    fn step(&mut self, sketch: &mut Sketch, target: Point2, cancel: &dyn Fn() -> bool) -> DragStep;
    /// Final full solve; caller turns the parameter delta into `SketchEdit::CommitDrag`.
    fn finish(self: Box<Self>, sketch: &mut Sketch) -> SolveReport;
}

pub trait SolverBackend: Send {
    fn name(&self) -> &'static str;
    fn solve(&mut self, sketch: &mut Sketch, opts: &SolveOptions,
             cancel: &dyn Fn() -> bool) -> SolveReport;                                     // SK-03
    fn analyze(&mut self, sketch: &Sketch) -> (DofReport, Diagnosis);                       // SK-04
    fn check_constraint(&mut self, sketch: &Sketch, candidate: &ConstraintKind)
        -> Result<ConstraintCheck, SketchError>;                                            // SK-04
    fn begin_drag(&mut self, sketch: &Sketch, spec: DragSpec)
        -> Result<Box<dyn DragSession>, SketchError>;                                       // SK-05
}

pub struct NativeSolver { /* cached decomposition keyed by structure_rev */ }
impl NativeSolver {
    pub fn new() -> Self;
    pub fn with_dense_limit(self, n: usize) -> Self;      // SK-03: sparse above n unknowns (default DENSE_MAX = 64)
    pub fn with_decomposition(self, on: bool) -> Self;    // SK-03: off = one block per component
    pub fn stats(&self) -> SolveStats;                    // SK-03: structure stats of the last call
}
impl SolverBackend for NativeSolver { /* … */ }
impl Clone for NativeSolver { /* shares the cached structure */ }
pub const DENSE_MAX: usize = 64;                          // SK-03
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SolveStats { pub cache_hit: bool, pub unknowns: usize, pub substituted_rows: usize,
    pub components: usize, pub blocks: usize, pub largest_block: usize, pub sparse_blocks: usize,
    pub fallbacks: usize }                                // SK-03
impl SolveOptions { pub fn fast() -> Self; }              // SK-03: diagnose = false
impl SolveStatus { pub fn is_converged(self) -> bool; }   // SK-03

#[cfg(feature = "slvs")]   // GPL-3.0 (ADR-012): dev/test oracle only unless the owner decides otherwise
pub struct SlvsSolver { /* … */ }

/// Dimension-agnostic layer reusable by SK-12 and S06 ASM-04.
pub mod system {
    pub trait Residual: Send + Sync {
        fn rows(&self) -> usize;
        fn params(&self) -> &[super::ParamId];
        fn eval(&self, x: &[f64], out: &mut [f64]);
        /// Row-major dense block, `rows × params().len()`.
        fn jacobian(&self, x: &[f64], out: &mut [f64]);
    }
    pub struct EquationSystem { /* Vec<Box<dyn Residual>>, owners: Vec<ConstraintId> */ }
}

// ───────────────────────── amg_sketch::profile ─────────────────────
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ProfileId(pub u64);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum End { Start, End }
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum VertexKey {
    Endpoint(EntityId, End),
    Intersection { a: EntityId, b: EntityId, ordinal: u16 },   // a < b
    Seam(EntityId),                                            // closed curve with no split
}
#[derive(Clone, Debug)]
pub struct ProfileEdge {
    pub source: EntityId,
    pub also: SmallVec<[EntityId; 1]>,   // overlapping coincident sources merged into this edge
    pub curve: geom::Curve2,             // trimmed, oriented along the loop
    pub start: VertexKey,
    pub end: VertexKey,
}
#[derive(Clone, Debug)] pub struct Loop { pub edges: Vec<ProfileEdge> }   // outer CCW, holes CW
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileFingerprint { pub area: f64, pub centroid: Point2, pub bbox: Aabb2, pub sources: Vec<EntityId> }
#[derive(Clone, Debug)]
pub struct Profile { pub id: ProfileId, pub outer: Loop, pub holes: Vec<Loop>, pub fingerprint: ProfileFingerprint }
#[derive(Clone, Debug)]
pub enum ProfileIssue {
    NearGap { a: VertexKey, b: VertexKey, distance: f64 },
    Overlap { a: EntityId, b: EntityId },
    SelfIntersection(EntityId),
    ZeroLength(EntityId),
}
#[derive(Clone, Debug)]
pub struct ProfileOptions {
    pub weld_tol: f64,             // default 1e-6 mm
    pub gap_warn_tol: f64,         // default 1e-2 mm
    pub include_projected: bool,   // default true
}
impl Default for ProfileOptions { fn default() -> Self; }
#[derive(Clone, Debug, Default)]
pub struct ProfileSet { pub profiles: Vec<Profile>, pub open_chains: Vec<Vec<EntityId>>, pub issues: Vec<ProfileIssue> }
impl ProfileSet {
    pub fn get(&self, id: ProfileId) -> Option<&Profile>;
    pub fn at_point(&self, p: Point2) -> Option<ProfileId>;              // innermost profile
    /// SK-15: map old ids to new ones after a topology change, by key, then fingerprint.
    pub fn match_previous(&self, previous: &ProfileSet) -> BTreeMap<ProfileId, ProfileMatch>;
    /// Pure fingerprint match (persistent-naming note, 5.4); never `Same`.
    pub fn match_fingerprint(&self, fp: &ProfileFingerprint) -> ProfileMatch;
}
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ProfileMatch { Same(ProfileId), Fingerprint { new: ProfileId, score: f64 }, Lost }
pub fn detect_profiles(sketch: &Sketch, opts: &ProfileOptions) -> ProfileSet;

// ───────────────────────── amg_sketch (re-exported by amg-doc, S01) ─────
/// Replaces the S01 stubs `amg_doc::stub::{SketchGeom, SketchEntityKey, ProfileKey}`.
pub type SketchEntityKey = EntityId;
pub type ProfileKey = ProfileId;
/// Evaluated sketch carried in S01 `FeatureOutput::sketch` and read via `RecomputeCtx::sketch`.
#[derive(Clone, Debug)]
pub struct SketchGeom {
    pub plane: Plane,                    // world placement at this recompute
    pub sketch: std::sync::Arc<Sketch>,  // solved geometry
    pub report: SolveReport,
    pub profiles: std::sync::Arc<ProfileSet>,
}

// ───────────────────────── amg_sketch::query (SK-20) ───────────────
#[derive(Copy, Clone, Debug, Default)]
pub struct PickFilter { pub points: bool, pub curves: bool, pub construction: bool, pub projected: bool }
#[derive(Copy, Clone, Debug)] pub struct PickHit { pub entity: EntityId, pub distance: f64, pub param: f64 }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SnapKind { Endpoint, Midpoint, Center, Quadrant, OnCurve, Intersection, AlignHorizontal, AlignVertical, Tangent, Perpendicular }
#[derive(Clone, Debug)]
pub struct SnapCandidate { pub kind: SnapKind, pub point: Point2, pub entities: SmallVec<[EntityId; 2]>, pub suggested: Option<ConstraintKind> }
pub const PICK_PRIORITY_FRACTION: f64 = 0.15;   // SK-24: point-over-curve band, fraction of `radius`
pub fn pick(sketch: &Sketch, p: Point2, radius: f64, filter: PickFilter) -> Vec<PickHit>;   // by distance; points first within the band
pub fn snap_candidates(sketch: &Sketch, p: Point2, radius: f64, from: Option<Point2>) -> Vec<SnapCandidate>;

// ───────────────────────── amg_sketch::build (SK-21) ───────────────
#[derive(Clone, Debug, Default)]
pub struct Built { pub entities: Vec<EntityId>, pub constraints: Vec<ConstraintId> }
pub mod build {
    use super::*;
    pub fn rectangle_2pt(s: &mut Sketch, a: Point2, b: Point2) -> Result<Built, SketchError>;
    pub fn rectangle_3pt(s: &mut Sketch, a: Point2, b: Point2, c: Point2) -> Result<Built, SketchError>;
    pub fn rectangle_center(s: &mut Sketch, center: Point2, corner: Point2) -> Result<Built, SketchError>;
    pub fn polygon(s: &mut Sketch, center: Point2, vertex: Point2, sides: u32, inscribed: bool) -> Result<Built, SketchError>;
    pub fn slot_center_to_center(s: &mut Sketch, a: Point2, b: Point2, width: f64) -> Result<Built, SketchError>;
    pub fn slot_overall(s: &mut Sketch, a: Point2, b: Point2, width: f64) -> Result<Built, SketchError>;
    pub fn slot_center_point(s: &mut Sketch, center: Point2, end: Point2, width: f64) -> Result<Built, SketchError>;
    pub fn slot_arc(s: &mut Sketch, center: Point2, start: Point2, end: Point2, width: f64) -> Result<Built, SketchError>;
    pub fn circle_3pt(s: &mut Sketch, a: Point2, b: Point2, c: Point2) -> Result<Built, SketchError>;
    pub fn circle_2_tangent(s: &mut Sketch, a: EntityId, b: EntityId, r: f64, near: Point2) -> Result<Built, SketchError>;
    pub fn arc_3pt(s: &mut Sketch, a: Point2, through: Point2, b: Point2) -> Result<Built, SketchError>;
    pub fn arc_tangent(s: &mut Sketch, from: EntityId, at: End, end: Point2) -> Result<Built, SketchError>;
}

// ───────────────────────── amg_sketch::edit (SK-07, SK-16..18) ─────
#[derive(Clone, Debug, Default)]
pub struct EditResult {
    pub created: Vec<EntityId>, pub removed: Vec<EntityId>,
    pub constraints_added: Vec<ConstraintId>, pub constraints_removed: Vec<ConstraintId>,
}
#[derive(Copy, Clone, Debug)]
pub enum ChamferSpec { Equal(f64), TwoDistances(f64, f64), DistanceAngle(f64, f64) }
pub mod edit {
    use super::*;
    pub fn trim(s: &mut Sketch, entity: EntityId, pick: Point2) -> Result<EditResult, SketchError>;     // SK-07
    pub fn extend(s: &mut Sketch, entity: EntityId, pick: Point2) -> Result<EditResult, SketchError>;   // SK-07
    pub fn break_at(s: &mut Sketch, entity: EntityId, at: Point2) -> Result<EditResult, SketchError>;   // SK-07
    pub fn fillet(s: &mut Sketch, a: EntityId, b: EntityId, near: Point2, r: f64) -> Result<EditResult, SketchError>;          // SK-16
    pub fn chamfer(s: &mut Sketch, a: EntityId, b: EntityId, near: Point2, spec: ChamferSpec) -> Result<EditResult, SketchError>; // SK-16
    pub fn offset(s: &mut Sketch, chain: &[EntityId], distance: f64, side: Point2, constrain: bool) -> Result<EditResult, SketchError>; // SK-17
    pub fn mirror(s: &mut Sketch, items: &[EntityId], axis: EntityId, constrain: bool) -> Result<EditResult, SketchError>;        // SK-18
    pub fn pattern_rect(s: &mut Sketch, items: &[EntityId], dir_a: Vec2, n_a: u32, d_a: f64,
                        dir_b: Option<(Vec2, u32, f64)>, constrain: bool) -> Result<EditResult, SketchError>;             // SK-18
    pub fn pattern_circ(s: &mut Sketch, items: &[EntityId], center: EntityId, n: u32, total_angle: f64,
                        constrain: bool) -> Result<EditResult, SketchError>;                                               // SK-18
    pub fn transform(s: &mut Sketch, items: &[EntityId], t: amg_core::Transform /* in-plane */,
                     copy: bool) -> Result<EditResult, SketchError>;                                                       // SK-18 (move/copy/rotate/scale)
}
```

`amg-features::sketch` (lane B module). It uses S01 types (`Feature`, `RecomputeCtx`,
`FeatureOutput`, `Expr`, `EntityRef`, `Command::EditFeature`) as the S01 draft of 2026-10-19
defines them, and invents none:

```rust
use std::{collections::BTreeMap, sync::Arc};
use amg_doc::{Expr, EntityRef};                       // S01 amg-doc::param / ::naming
use amg_sketch::{Sketch, ConstraintId, EntityId, ExternalLinkId, ConstraintKind, EntityKind,
                 ParamId, EditResult, SketchError};

/// `Ref` is an `EntityRef::Construction(..)` plane or an `EntityRef::Topo(..)` planar face.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum PlaneInput { OriginXY, OriginYZ, OriginXZ, Ref(EntityRef) }

#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ProjectionMode { Project, Include, Intersect, IntersectionCurve }        // SK-09

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ProjectionLink { pub source: EntityRef, pub mode: ProjectionMode, pub entities: Vec<EntityId> }

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SketchFeature {
    pub plane: PlaneInput,
    pub sketch: Sketch,                          // authored geometry + last solved values (warm start)
    /// Driving dimension values. `exprs_mut()` exposes them, so S01 turns each `Expr::Inline`
    /// into a model parameter (`d<n>`) and rewrites it to `Expr::Param`.
    pub dims: BTreeMap<ConstraintId, Expr>,
    pub links: BTreeMap<ExternalLinkId, ProjectionLink>,
}
/// `kind() == "sketch.sketch"`; `compute` returns `FeatureOutput { sketch: Some(Arc<SketchGeom>), .. }`.
impl amg_doc::Feature for SketchFeature { /* … */ }

impl SketchFeature {
    /// Applies one edit to this (cloned) feature. The UI then issues
    /// `Command::EditFeature { id, feature: FeatureBox(Arc::new(edited)) }`, so one
    /// `SketchEdit` (or `Batch`) = one undo entry.
    pub fn apply(&mut self, edit: SketchEdit) -> Result<EditResult, SketchError>;
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum SketchEdit {
    AddEntity { kind: EntityKind, construction: bool },
    RemoveEntities(Vec<EntityId>),
    AddConstraint { kind: ConstraintKind, expr: Option<Expr> },
    RemoveConstraint(ConstraintId),
    SetDimension { id: ConstraintId, expr: Expr },
    SetDriving { id: ConstraintId, driving: bool },
    SetConstruction { id: EntityId, on: bool },
    CommitDrag { values: Vec<(ParamId, f64)> },
    Batch(Vec<SketchEdit>),                      // builders / edit ops produce a batch
}
```

```rust
// ───────────────────────── amg_sketch::sketch3d (SK-12) ─────────────
// 3D points / lines / clamped B-splines in model space (mm), constraints as `system::Residual`s,
// solved by `NativeSolver` (SK-03) and analysed by the SK-04 null-space DOF code.
pub enum Entity3 {
    Point([ParamId; 3]),
    ModelVertex { at: [ParamId; 3], link: Option<ExternalLinkId> },   // fixed coordinates
    Line { start: EntityId, end: EntityId },
    Spline { degree: usize, poles: Vec<EntityId>, knots: Vec<f64> },   // poles are points
}
pub enum Axis { X, Y, Z }
pub enum SplineEnd { Start, End }
pub enum Constraint3 {                       // "point" = Point or ModelVertex
    Coincident { a, b },                     // 3 rows, substituted (to a vertex: constant)
    PointOnLine { point, line },             // 3 rows + aux line parameter
    PointOnSpline { point, spline },         // 3 rows + aux curve parameter
    Distance { a, b, value }, Length { line, value },
    Angle { a, b, value },                   // (0, π); Parallel for 0 / π
    Parallel { a, b },                       // v − s·u = 0, aux ratio s
    Perpendicular { a, b }, EqualLength { a, b },
    AlongAxis { line, axis },                // 2 rows, substituted
    Tangent { line, spline, end },           // line ∥ end leg of the control polygon
}
pub struct Constraint3Entry { pub kind: Constraint3, pub aux: SmallVec<[ParamId; 1]> }
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Sketch3d { /* params, fixed flags, entities, constraints */ }
impl Sketch3d {
    pub fn new() -> Self;
    pub fn add_point(&mut self, p: Point3) -> Result<EntityId, SketchError>;
    pub fn add_model_vertex(&mut self, at: Point3, link: Option<ExternalLinkId>) -> Result<EntityId, SketchError>;
    pub fn move_model_vertex(&mut self, id: EntityId, at: Point3) -> Result<(), SketchError>;
    pub fn add_line(&mut self, start: EntityId, end: EntityId) -> Result<EntityId, SketchError>;
    pub fn add_line_points(&mut self, a: Point3, b: Point3) -> Result<EntityId, SketchError>;
    pub fn add_spline(&mut self, degree: usize, poles: &[EntityId]) -> Result<EntityId, SketchError>;
    pub fn add_spline_knots(&mut self, degree: usize, poles: &[EntityId], knots: Vec<f64>) -> Result<EntityId, SketchError>;
    pub fn set_fixed(&mut self, point: EntityId, fixed: bool) -> Result<(), SketchError>;
    pub fn add_constraint(&mut self, kind: Constraint3) -> Result<ConstraintId, SketchError>;
    pub fn remove_constraint(&mut self, id: ConstraintId) -> Result<Constraint3, SketchError>;
    pub fn set_value(&mut self, id: ConstraintId, v: f64) -> Result<(), SketchError>;
    pub fn point(&self, id: EntityId) -> Option<Point3>;
    pub fn line(&self, id: EntityId) -> Option<(Point3, Point3)>;
    pub fn spline_point(&self, id: EntityId, t: f64) -> Option<Point3>;
    pub fn system(&self) -> Result<SketchSystem, SketchError>;          // shared `system` layer
    pub fn solve(&mut self, solver: &mut NativeSolver, opts: &SolveOptions,
                 cancel: &dyn Fn() -> bool) -> SolveReport;            // SK-03 pipeline
    pub fn analyze(&self, solver: &NativeSolver) -> (DofReport, Diagnosis);  // SK-04
    // + entities / entity / constraints / constraint / params / is_fixed / characteristic_length
}
```

**Consumer contracts:**
- **SOL-02/03 (S04):** read `SketchGeom::profiles` (via `RecomputeCtx::sketch`), select by
  `EntityRef::Profile { sketch, profile: ProfileId }`, and pass `Profile` loops (`Curve2` +
  `plane`) to an `amg-brep` planar-face builder (lane A, BREP-03).
- **UI-09 (S11):** uses `NativeSolver` (solve/analyze/check/drag), `query`, `build` and
  `edit`, and emits `SketchEdit`s.
- **IO-08 (S12):** reads `Sketch::curve` per entity.

## Work packages
All lane B. Work packages SK-13 to SK-22 are new from this refinement; the phase placement
the coordinator should add to the roadmap is in the Refinement log.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| SK-01 | Entity model, `ParamStore` layout, sketch plane (`amg_core::Plane`), constraint/dimension data types, ids, validation, serde | FND-03 | P0 | Done | 1. All P0 entity kinds (point, line, circle, arc) and every `ConstraintKind`/`DimensionKind` variant can be created through the API. 2. Kind validation returns `WrongEntityKind` (≥ 1 negative test per variant). 3. Three fixture sketches round-trip through serde bit-identically. 4. `remove_entities` cascades to constraints (unit test). |
| SK-02 | Residuals + analytic Jacobians for all P0 constraints and dimensions; `system::Residual`; chirality capture | SK-01 | P0 | Done | 1. Every P0 constraint and dimension passes a central-difference Jacobian check (relative error < 1e-6) on 1000 random configurations each (proptest). 2. Captured `Side`/`TangentKind`/`AngleBranch` make the residual zero at creation (unit test). |
| SK-14 | Solver test corpus + runner: corpus file format (JSON), `.slvs` 2D importer, ezpz text importer, hand-ported PlaneGCS cases, expected-result schema | SK-01 | P0 | Done | 1. `testdata/sketch/corpus/` holds ≥ 120 cases: ≥ 60 from SolveSpace 2D (`test/constraint/*`), ≥ 20 PlaneGCS, ≥ 20 ezpz, ≥ 20 own. 2. Each case has expected DOF and status. 3. The runner reports pass/fail per case. 4. Licence notices are in each source subfolder. |
| SK-13 | Solver prototype + ADR-007 benchmark: native prototype vs `libslvs` (feature `slvs`) vs ezpz on decision cases D1–D10 (note §5) | SK-02, SK-14 | P0 | Done | 1. `docs/notes/sketch-solver-benchmark.md` reports every §5.3 metric for every option on D1–D10. 2. Proposed ADR-007 wording is in the PR. 3. The owner's decision is recorded. *This WP produces the decision, so it is not behind the ADR-007 gate.* |
| SK-03 | Production solver core: substitution, connected components + Dulmage–Mendelsohn blocks, dense/sparse damped min-norm GN/LM, structure cache, `SolveStatus` / unsatisfied reporting, cancellation, driven-dimension measurement | SK-13 (ADR-007 gate cleared 2026-10-23) | P0 | Done | 1. ≥ 95 % of the SK-14 corpus passes, and 100 % of its non-degenerate well-constrained cases. 2. D9 warm solve < 5 ms median on the reference machine (criterion). 3. The same input solved 100× gives bit-identical params. 4. Cancellation returns `Cancelled` within 1 ms. |
| SK-04 | DOF analysis (rank-revealing QR/SVD, per-entity status), diagnosis (redundant / conflicting / degenerate groups, leave-one-out refinement), `check_constraint` | SK-03 | P0 | Done | 1. All 50 hand-made DOF cases (§Testing) match exactly: total DOF, every entity's `ConstraintState`, and dependency groups as sets. 2. `check_constraint` agrees with full re-analysis on every case. 3. Analysis of a 500-entity sketch < 10 ms. |
| SK-05 | Drag solving: `DragSession` for points, lines (translate), circle rim (radius), arc endpoints; weighted min-norm; warm start; SQP alternative only if SK-13 selected it | SK-03 | P0 | Done | 1. On D4, D7 and a 200-entity generated sketch, 1000 scripted frames each: p95 step < 2 ms. 2. The jitter metric (note §5.3) is ≤ the SK-13 baseline. 3. No chirality flip on D7. 4. A fully constrained dragged point stays put. |
| SK-06 | Profile/region detection (lines, arcs, circles): intersections, split/weld, merge overlaps, half-edge faces, holes and islands, open chains, issues | SK-01 | P0 | Done | 1. ≥ 25 golden fixtures pass: profile count, outer/hole counts and areas (relative 1e-9). Fixtures cover nested islands, T-junctions, tangent circles, overlapping collinear lines, near gaps, zero-length lines. 2. A fuzz test of 10 000 random line/arc soups never panics, satisfies Euler `V − E + F = 1 + C`, and the profile area sum equals the raster-union area within 0.5 %. 3. 500-curve sketch < 5 ms. |
| SK-15 | Stable `ProfileId`s, `ProfileFingerprint`, `ProfileSet::match_previous` | SK-06 | P0 | Done | 1. 20 scripted dimension edits that keep topology keep every `ProfileId`. 2. 10 topology-changing edits give deterministic new ids, and `match_previous` maps each surviving region to the intended successor (fixtures list the intent). |
| SK-21 | Composite builders: rectangles (2pt, 3pt, centre), polygon, slots (4 variants), 3-point/tangent circles and arcs | SK-02 | P0 | Done | 1. Each builder's output has zero residual. 2. Each builder has the expected constraint set and DOF (e.g. 2-pt rectangle: DOF 4, slot: DOF 5), checked with the SK-02 rank helper. 3. Degenerate input returns `Degenerate`. |
| SK-20 | Queries & inference hooks for UI-09: `pick`, `snap_candidates` (endpoint/mid/centre/quadrant/intersection/alignment/tangent/perpendicular with suggested constraint), filtered by `check_constraint` | SK-04 | P0 | Done | 1. Unit tests per `SnapKind`. 2. Redundant suggestions are suppressed (test on a fully constrained rectangle). 3. `pick` + `snap_candidates` < 0.1 ms on a 500-entity sketch. |
| SK-19 | `amg-features::sketch`: `SketchFeature` (plane resolution, `Expr` evaluation with unit check, solve, profiles, health), `SketchEdit` via `EditFeature`, model params for driving dims | SK-03, SK-06, DOC-02, DOC-04, DOC-05 | P0 | Done | 1. Changing a user parameter referenced by a dimension recomputes the sketch and its profiles. 2. Wrong-unit `Expr` → feature error. 3. Driving dims appear as `dN` model params. 4. An inconsistent edit → `Warning` with diagnosis and previous geometry kept. 5. Random `SketchEdit` sequence → undo all → initial state (property test). 6. Save/load round-trip. |
| SK-07 | Trim, extend, break, with constraint migration rules (coincident/tangent kept on surviving pieces, dimensions on deleted pieces removed and reported) | SK-06, SK-02 | P0 | Done | 1. ≥ 30 per-op fixtures (each op × line/arc/circle × intersection kinds) give the expected entities and constraints. 2. The result solves with residual 0. |
| SK-16 | Sketch fillet and chamfer (equal, two-distance, distance-angle): trims both curves, adds tangent/coincident constraints and a radius/length dimension | SK-07 | P0 | Done | 1. Fixtures for line–line, line–arc, arc–arc, including corners where a fillet does not fit (→ `NotApplicable`). 2. Result DOF matches each fixture's hand-computed value, and the fillet arc is fully determined by its neighbours plus the radius dimension. |
| SK-17 | Offset of curve chains (lines/arcs/circles; splines approximated in SK-08) with gap closing (arc/extend) and optional offset constraint (equal-distance) | SK-06, SK-02 | P0 | Done | 1. Open/closed chain fixtures, including self-intersecting offsets that get trimmed. 2. With `constrain = true`, editing the offset dimension moves the copy. |
| SK-18 | Mirror, rectangular/circular pattern, move/copy/rotate/scale, with optional symmetric/pattern constraints | SK-02 | P0 | Done | 1. A constrained mirror/pattern follows its source when the source is edited (re-solve test). 2. An unconstrained copy is independent. 3. Scale about a point scales dimension values. |
| SK-22 | Ellipse & elliptical arc: entities, internal equations, point-on/tangent/axis dimensions, `Curve2::Ellipse` intersections for profiles | SK-02, SK-06 | P0 | Done | 1. FD Jacobian checks pass for all ellipse rows. 2. An ellipse-in-rectangle (tangent ×4) solves. 3. A profile fixture with an ellipse hole has area within 1e-9 relative. |
| SK-08 | Splines (control-point + fit-point, rational weights) and conics: entities, point-on-curve / tangent / curvature (G2) constraints, intersectors, offset approximation | SK-02, SK-06 | P1 | Done | 1. FD checks for spline/conic rows. 2. Spline tangent-to-line and G2-to-arc fixtures solve. 3. A spline profile area agrees with a 10⁴-segment polyline within 1e-6 relative. |
| SK-09 | Projection / include / intersect / intersection curve: locked `Projected` entities refreshed from `EntityRef` at recompute | SK-19, BREP-17, DOC-06 | P0 | Done | 1. Editing the upstream extrude height/sketch moves the projected edges and the dependent constrained geometry (golden test on 3 models). 2. An unresolvable ref → `Warning`, and the entities keep their last geometry. |
| SK-10 | Text (font, size, bold/italic, along path) as text blocks of locked spline outlines | SK-08 | P1 | Done | 1. A text string produces profiles whose glyph count and hole count (e.g. "AgB" → 3 outer, 4 holes) match. 2. Extrudes via SOL-02 in a golden test. |
| SK-11 | DXF/SVG import → entities (scale, units, layers → construction toggle, near-coincident endpoint merge with coincident constraints) | SK-08 | P1 | Done | 1. 10 sample files (≥ 3 DXF R12/2000+, ≥ 3 SVG with transforms) import at the correct scale (bbox within 1e-6 relative). 2. The expected profile counts are produced. |
| SK-12 | 3D sketch: 3D points/lines/splines, 3D constraints on the shared `system` layer | SK-04, SK-19 | P2 | Done | 1. A 3D polyline with lengths/angles/coincidence to model vertices solves. 2. DOF analysis is correct on 10 3D cases. |
| SK-23 | `detect_profiles` performance on spline boundaries (SK-06 with SK-08 spline intersectors): found by MESH-14, a closed loop of two cubic splines (tilted ellipse section) takes 264 s | SK-06, SK-08 | P1 | Done | 1. The MESH-14 `tilted_ellipse_closes_into_one_profile` case runs in < 50 ms and is un-ignored. 2. A bench of 100 spline edges in one loop is detected in < 100 ms (criterion bench). 3. SK-06 golden fixtures still pass. |
| SK-24 | Pick priority: points win near ties (found by UI-25, 2026-11-30): `amg_sketch::query::pick` sorts candidates by distance (to 1e-9 mm) before rank, so a click exactly on a rectangle corner can pick a side instead of the corner point (f32 screen rounding makes a side nearer by ~1e-5 mm). Points (then curves) should win within a pick tolerance | SK-20 | P1 | Review | 1. A click on a corner selects the point for every rectangle orientation and 1x/2x scale (test over sampled corners). 2. The UI-25 workaround in `amg-ui/tests/sketch_modify.rs` (`CORNER` offset) is reverted and the fillet/chamfer tests click the exact corner. 3. Existing pick tests pass. |

## Testing
- **Jacobians (SK-02, SK-08, SK-22).** Central-difference check for every residual row on
  random configurations (proptest), with relative error < 1e-6 and a 1e-9 absolute floor.
  There is also a symbolic spot check against the SolveSpace equation forms listed in the
  note.
- **Solver corpus (SK-14).** Source sets and how they are ported:
  1. **SolveSpace** `test/constraint/*` (36 dirs, `.slvs` text files). The SK-14 importer
     reads `Param`/`Request`/`Entity`/`Constraint` records of cases that lie in one workplane
     and skips 3D-only cases (`pt_face_distance`, `pt_on_face`, `pt_plane_distance`,
     `pt_in_plane`, `free_in_3d*`). Expected result: converges with the stored parameter
     values (from the `.slvs` file) within 1e-6 mm, plus the DOF given in `test.cpp`
     assertions where present. GPL-3 data, kept in `testdata/sketch/corpus/solvespace/` with
     upstream `COPYING` + `NOTICE`, test-only.
  2. **FreeCAD PlaneGCS:** the gtests in `tests/src/Mod/Sketcher/App/planegcs/` and the
     Python Sketcher solver tests. These are hand-ported (geometry + constraints + expected
     redundant/conflicting sets), LGPL-2.1+, in `corpus/planegcs/`.
  3. **ezpz** `test_cases/` (MIT). Automatic text-format importer, in `corpus/ezpz/`.
  4. **Own:** D1–D10 (note §5.2), generated grids (D9 family), Fusion-tutorial sketches
     rebuilt by hand.
- **Differential testing.** With `--features slvs`, the runner also solves every case with
  libslvs and flags disagreements in convergence or DOF. This is a nightly/optional CI job and
  never a default build.
- **The 50 hand-made DOF cases (SK-04)**, in `testdata/sketch/dof/`, each with expected total
  DOF, per-entity state and dependency groups:
  - **10 under-constrained:**
    - free point (2)
    - free line (4)
    - line + horizontal (3)
    - circle (3)
    - arc (5)
    - two lines sharing an endpoint (6)
    - polyline of 5 (12)
    - rectangle with only H/V (4)
    - circle centre fixed (1)
    - line with length only (3)
  - **10 fully constrained:**
    - fixed point
    - triangle with 3 lengths + fix + H
    - rectangle with 2 dims + fix
    - slot with width/length + fix + H
    - circle with fixed centre + radius
    - arc with fixed centre/radius + 2 angles
    - L-bracket with 6 lines
    - concentric pair with radii
    - symmetric trapezoid
    - tangent arc chain of 3
  - **10 redundant (consistent):**
    - rectangle + extra parallel
    - rectangle + 4th perpendicular
    - midpoint + symmetric about the same line
    - equal ×3 in a triangle with all lengths
    - double coincident
    - H on both lines of a collinear pair
    - concentric + coincident centres
    - fix + dims on a fixed entity
    - tangent + coincident duplicate
    - driven-vs-driving duplicate after toggling
  - **10 conflicting:**
    - two different distances on the same pair
    - triangle inequality violated
    - H + V on a line of non-zero length
    - perpendicular + parallel on the same pair
    - radius ≠ fixed rim point distance
    - length vs fixed endpoints
    - angle 30° + parallel
    - equal radius with different radius dims
    - tangent to two non-reachable circles
    - symmetric with an off-axis fixed point
  - **5 mixed** (rigid sub-cluster + free part, checking per-entity status boundaries).
  - **5 degenerate/witness:**
    - generically well-constrained but initially collinear
    - zero-length line
    - coincident circle centres before concentric
    - an arc with start = end
    - a near-singular four-bar toggle

    These expect *generic* status, with `DegenerateConfiguration` where applicable.
- **Property tests.**
  - Build random well-constrained sketches by measuring dimensions from random geometry
    (always consistent), perturb parameters by ≤ 10 %, and check that the solver recovers
    residual < tol with DOF = 0.
  - Random edit sequences never panic.
  - Profile fuzz (SK-06).
- **Golden.** Profile fixtures (SK-06/15/22/08). Sketch-feature recompute goldens in
  `tests/golden/sketch/` (SK-19, SK-09, SK-10).
- **Benchmarks (criterion, `amg-sketch/benches/`):** `solve_cold`, `solve_warm`, `drag_step`,
  `dof_analysis`, `profiles` on the D-cases and generated sketches of 50/200/500/2000
  entities.

## Performance targets
Reference machine (vision doc), single thread.

| Operation | Size | Target |
|---|---|---|
| Warm solve after one dimension edit (cached structure) | 500 entities | < 5 ms median, < 10 ms p95 |
| Cold solve (new structure) | 500 entities | < 20 ms |
| Drag step | 200 entities | < 2 ms p95, so 120 Hz with headroom |
| DOF analysis (per entity) | 500 entities | < 10 ms |
| Diagnosis after failure | 500 entities | < 100 ms |
| `check_constraint` | 500 entities | < 1 ms |
| Profile detection | 500 curves / 5 000 curves (DXF) | < 5 ms / < 100 ms |
| Pick + snap query | 500 entities | < 0.1 ms |
| `SketchFeature::compute` total (typical 50-entity sketch) | — | < 10 ms, so a 50-feature part stays within the 500 ms recompute budget |

## Open questions
1. **(owner, answered)** ADR-007: do you accept the SK-13 decision rule in
   `docs/notes/sketch-solver.md` §5.4? The recommended outcome is our own Rust solver as
   primary, with `libslvs` only as a GPL test oracle behind the `slvs` feature. You decide
   after the SK-13 report. SK-03 waits for this.
   **Answered 2026-10-20:** the SK-13 decision rule (note §5.4) is accepted. ADR-007 is finalized once the SK-13 report meets it (recommended).
2. **(owner, answered)** Over-constraint UX: should adding an over-constraining dimension be refused
   with an offer to make it driven (Fusion behaviour, recommended), or allowed and shown red
   (SolveSpace behaviour)? The solver supports both through `check_constraint`.
   **Answered 2026-10-20:** refuse and offer to make the dimension driven (Fusion behaviour, recommended).
3. **(owner, answered)** Near-closed gaps (≤ 0.01 mm, common in DXF imports): only warn in "sketch
   doctor" (Fusion, default), or offer an opt-in "heal gaps" that inserts coincident
   constraints? This affects SK-06/SK-11.
   **Answered 2026-10-20:** warn only in "sketch doctor" (recommended default).
4. **(owner, answered)** Should `libslvs` ever ship as a *runtime* fallback solver in a GPL build, or
   stay test-only? Recommended: test-only unless SK-13 shows a > 2 % corpus gap.
   **Answered 2026-10-20:** test-only, unless SK-13 shows a > 2 % corpus gap (recommended).
5. S01 coordination (lane E, not owner):
   - (a) Driven dimensions need read-only model parameters (`ParamKind` has no read-only
     variant in the S01 draft).
   - (b) S01's stubs `SketchGeom` / `SketchEntityKey` / `ProfileKey` are to be replaced by the
     `amg_sketch` items of the same names defined here (SK-01 / SK-06 / SK-15).
   - (c) DOC-11 should resolve `EntityRef::Profile` by `ProfileId`, then by
     `ProfileSet::match_previous` (fingerprint).
6. S00 coordination (lane E): `amg_sketch` uses `amg_core::{Plane, Aabb2, Segment2, Point2,
   Vec2, Tolerance}` from the S00 draft. If FND-03 adds further 2D curve primitives (arcs,
   circles), `amg_sketch::geom` re-exports them instead of defining its own.
7. ~~Auto-constraints while drawing~~. Resolved: the rules stay in S11 UI-09, and the solver
   hooks are `query::snap_candidates` + `SolverBackend::check_constraint` (SK-20).

## Refinement log
### 2026-10-19 — refinement (lane B agent)
**Researched:**
- SolveSpace / `libslvs`: C API, result codes, substitution, minimum-norm least-squares
  Newton step with column scaling and Eigen `SparseQR` + COLAMD in current `system.cpp`,
  leave-one-out failed-constraint search, the 36 `test/constraint` case directories and their
  `.slvs` + `test.cpp` layout.
- The `slvs` Rust crate (GPL-3.0, 0.6.0, June 2023, `cc` + bindgen/libclang).
- FreeCAD PlaneGCS (`GCS.cpp`, `SubSystem.cpp`, `qp_eq.cpp`): DogLeg default, LM, BFGS, SQP
  with temporary constraints for drag, QR-based redundant/conflicting/partially-redundant
  detection, subsystem split; gtests under `tests/src/Mod/Sketcher/App/planegcs/`.
- Zoo `ezpz` (MIT, pure Rust, text test-case format).
- Literature: Pothen & Fan 1990 (block triangular form / Dulmage–Mendelsohn);
  Hopcroft–Karp 1973; Ait-Aoudia, Jegou & Michelucci 1993; Latham & Middleditch 1996;
  Hoffmann, Lomonosov & Sitharam 2001 (DR-planning); Jermann et al. 2006 (survey);
  Michelucci & Foufou 2006 (witness configurations); Nocedal & Wright (LM/dogleg);
  Bettig & Hoffmann 2011.

**Decided:**
- SolveSpace-style centre/start/end arcs.
- Monotonic, never-reused `u32` ids in `BTreeMap`s (determinism, persistent naming).
- Dimensions are `f64` in `amg-sketch`, with the S01 `Expr` held by `SketchFeature`, so
  layering stays intact (`amg-sketch` never depends on `amg-doc`).
- Signed residuals with orientation captured at creation, to preserve chirality.
- Substitution + DM decomposition. DR-planning is deferred until measured.
- Weighted min-norm GN/LM, dense ≤ 64 unknowns / sparse above.
- QR-based DOF and diagnosis with a witness tie-break and leave-one-out refinement.
- Drag by weighted min-norm; SQP stays an SK-13 alternative.
- Half-edge profile detection with exact areas.
- `ProfileId` from vertex-keyed edge sets plus a fingerprint fallback.
- `SolverBackend` trait so `libslvs` can plug in behind the `slvs` feature.
- ADR-012 implies `libslvs` can never be the only solver, so the real ADR-007 choice is the
  native solver (or ezpz) as primary, with libslvs as an optional oracle. Full comparison and
  the SK-13 plan are in `docs/notes/sketch-solver.md` (new).

**Changed:**
- Status Draft → Refined.
- Added Interfaces, Performance targets and full Testing (corpus sources, 50 DOF cases).
- **New WPs:**
  - SK-13: solver prototype + ADR-007 benchmark; ungated, it feeds the gate.
  - SK-14: corpus + runner.
  - SK-15: stable profile ids, split out of SK-06.
  - SK-16: fillet/chamfer, split out of SK-07.
  - SK-17: offset, split out of SK-07.
  - SK-18: mirror/pattern/transform, split out of SK-07.
  - SK-19: `amg-features::sketch` feature integration; this was missing.
  - SK-20: queries/inference hooks for UI-09.
  - SK-21: composite builders (rectangles/slots/polygons are P0 in parity).
  - SK-22: ellipse/elliptical arc, split out of SK-08 because the parity matrix lists
    ellipse as P0.
- **Changed WPs:**
  - SK-03 now depends on SK-13. It is still gated by ADR-007, and its Done-when is
    measurable.
  - SK-07 narrowed to trim/extend/break and adds SK-02 as a dep.
  - SK-08 narrowed to splines/conics, deps SK-02 + SK-06.
  - SK-09 deps SK-01 → SK-19 (projection lives in the feature).
- Interfaces were aligned with the in-flight S00/S01 drafts (same day): `amg_core::Plane`,
  `Aabb2`, `Segment2`; S01 `Expr` (`Inline` / `Param`), `Feature::exprs_mut`,
  `Command::EditFeature { feature: FeatureBox }`, `FeatureOutput::sketch`, and the
  `EntityRef::{SketchCurve, Profile}` stubs. `SketchGeom`, `SketchEntityKey` and `ProfileKey`
  are now concrete in `amg-sketch`.
  - SK-12 deps SK-03 → SK-04, SK-19.
- SK-01, SK-02, SK-06, SK-14 and SK-21 stay independent of the ADR-007 decision.

**Roadmap phase placement (for the coordinator; roadmap not edited):**
- **Phase 1, lane B:** SK-13 and SK-14 must be in Phase 1, *before* SK-03 (Phase 1);
  otherwise SK-03 would be scheduled before a dependency. SK-15, SK-20 and SK-21 also belong
  in Phase 1 (deps all Phase 0/1).
- **Phase 2, lane B:** SK-19 (deps DOC-02/04/05 are Phase 1), SK-16, SK-17, SK-18 (with
  SK-07) and SK-22 (P0 ellipse).
- No existing WP moves earlier than its deps.

**Cross-spec dependency suggestions (other specs not edited):**
- SOL-02 should depend on SK-19, not only SK-06, since it consumes `SketchGeom`.
- UI-09 should also depend on SK-04 and SK-20.
- DOC-11 should consider SK-15's profile-ref scheme.
- BREP-03 should provide a planar-face builder from `Curve2` loops on a plane.

**Recommended dependencies (coordinator updates THIRD_PARTY.md):**

| Dependency | Licence | Purpose |
|---|---|---|
| `slvs` 0.6 | GPL-3.0 | Rust binding for the existing libslvs row. Dev/test only behind feature `slvs`; pulls `bindgen` (BSD-3-Clause) and needs libclang |
| `kcl-ezpz` | MIT | Dev-only, feature `ezpz-bench`, for SK-13 comparison |
| `smallvec` | MIT / Apache-2.0 | Small inline vecs in public types |
| `fontdb` | MIT | System font discovery for SK-10 |
| `faer` | MIT | Already listed; add `amg-sketch` as a user (sparse blocks) |
| `nalgebra` | Apache-2.0 | Already listed for the sketch solver |

**Sources:**
- github.com/solvespace/solvespace (`src/system.cpp`, `test/constraint/`)
- docs.rs/crate/slvs and github.com/thekakkun/rust_slvs
- github.com/FreeCAD/FreeCAD (`src/Mod/Sketcher/App/planegcs/`,
  `tests/src/Mod/Sketcher/App/planegcs/`)
- npm `@salusoft89/planegcs` README
- github.com/KittyCAD/ezpz and zoo.dev/blog/announcing-solver
- The papers listed above (full citations in the note §2.5)

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S02 (B-rep kernel).**
  - SK-09 now depends on BREP-17 (`plane_section`, `project_edges`) instead of BREP-09; applied in
    the WP table. SK-08's section sketch on B-rep can use `plane_section` too.
  - SOL-02/03 pass profiles through `make_planar_faces` with a `geom::Tag` per edge; the tag is
    the sketch entity key, so the profile API must expose the entity key of each profile edge.
- **From S05 (construction).** Optional: CON-03 offers `amg_features::construct::resolve` for
  sketch-plane resolution (planar faces and construction planes), which avoids duplicated
  plane-from-face code in SK-19/UI-09.
- **From S11 (UI shell).**
  - R5: `SketchEdit::SetDimensionLabel { id, pos }`.
  - Clarify that `query::*` may run on the UI thread; the "not on the UI thread" rule covers the
    solver entry points only.
  - R6: label positions are UI-only and must not change the sketch feature's cache key (see S01
    Interface changes, `Feature::key_data()`).
- **From S12 (import/export).** SK-11 uses `dxf` 0.6.2 (MIT) and `usvg` 0.48.1 (Apache-2.0 OR
  MIT) and maps `$INSUNITS` with the same table as IO-08 (`docs/notes/import-export-formats.md`).

### 2026-10-20 — SK-01 (data model, lane B; updated after review the same day)
- **Changed signatures:**
  - `TangentKind::AtEndpoint { a_end: End, b_end: End, reversed: bool }` (was
    `{ reversed }`). It names which end of each curve is tangent, so two arcs sharing both
    endpoints (a lens) are unambiguous. `End { Start, End }` now lives in `amg_sketch::model`
    (re-exported at the root, with serde) and SK-06's `profile` reuses it.
  - `Sketch::add_point`, `Sketch::add_line` and `Sketch::alloc_param` return
    `Result<_, SketchError>` and reject non-finite input with `InvalidValue` in every build.
- **Deferred to their WPs (additive later; new serde variants do not break old files):**
  `EntityKind::{Ellipse, EllipticArc}` and `DimensionKind::{EllipseMajor, EllipseMinor}`
  (SK-22); `EntityKind::{Spline, Conic}`, `SplineDef` and `ConstraintKind::Curvature`
  (SK-08). `geom::Curve2` has only `Line`/`Circle`/`Arc` for now (`Ellipse`/`BSpline` with
  SK-22/SK-08). `Curve2` methods and `geom::intersect`/`CurveHit` land with SK-06;
  `Sketch::add_constraint_oriented` with SK-02; `SketchGeom`/`ProfileKey` with SK-06/SK-15
  (they need `SolveReport`/`ProfileSet`). `SketchEntityKey = EntityId` exists now.
- **Additive:**
  - `SketchError::UnknownParam(ParamId)`; `SketchError` implements `amg_core::Diagnostic`
    and `From<amg_core::Cancelled>` (S00 error convention).
  - Ids are `#[serde(transparent)]` and have `index() -> usize`.
  - `ParamStore::{set_flags, contains, is_empty}`.
  - `EntityKind::{name, children, own_params, endpoint(End)}`, `ConstraintKind::{name,
    entities, as_dimension}`, `DimensionKind::{name, entities}`, `Sketch::point(EntityId) ->
    Option<Point2>`, `Arc2::from_center_start_end`.
- **Tangent sign conventions (for SK-02):**
  - Line–circle/arc, either argument order (an arc uses its circle): orient the line
    `start → end`, `d = end − start`, `s = cross(d, center − start) / |d|` (positive = centre
    left of the line). `External` means `s = +r` (circle left of the oriented line);
    `Internal` means `s = −r` (circle right).
  - Circle/arc–circle/arc: `External` means `|c1 − c2| = r1 + r2`; `Internal` means
    `|c1 − c2| = |r1 − r2|`.
  - `AtEndpoint`: `t_a`, `t_b` are the directions of travel at the named ends (line:
    `end − start`; arc: CCW tangent). The residual is `cross(t_a, t_b)`, and
    `reversed == false` means `dot(t_a, t_b) > 0`.
- **Behaviour the interface left open:**
  - Revisions are unique process-wide (one global counter), are not serialised, and are fresh
    after a load. Compare them only for equality. `structure_rev` changes on entity/constraint
    add/remove, `set_driving`, `alloc_param` and `compact`. `values_rev` changes on those and on
    `params_mut`, `set_dimension_value`, `set_construction` and `set_plane`.
  - **Non-finite values.** Construction rejects them. A non-finite value written later through
    `params_mut()` (for example by a diverged solve) makes *serialising* fail ("sketch
    parameter i is not finite"), so a saved sketch always loads.
  - **Load validation.** Deserialising a `Sketch` checks dangling ids, wrong kinds, parameters
    out of range or owned twice, retired slots, and id counters behind existing ids. It also
    runs cheap value checks: finite values and label positions, circle radius > 0, arc radius
    > 0, and arc end on the circle through its start within
    `Tolerance::DEFAULT.linear · max(1, r)`. The same entity checks run in `add_entity`.
    Dimension value domains are enforced on add and `set_dimension_value`; on load only
    finiteness.
  - **Removal.** `remove_entities` removes dependents (curves built on a removed point) and
    orphaned points (points of a removed curve that no surviving entity uses), then every
    constraint touching any of them. `Projected` points are never swept as orphans; removing
    one explicitly still works. It is atomic: an unknown id removes nothing.
  - **Retired slots.** Param slots of removed entities and constraints are *retired*: kept in
    the sketch (serialised as `retired`, omitted when empty), never accepted by `add_entity`
    again (`NotApplicable`), and dropped by `compact`. `compact` also drops `alloc_param` slots
    no entity or constraint owns.
  - `add_arc` projects `end` radially onto the circle through `start`, so the arc's internal
    equation holds at creation. It returns `Degenerate` when the start or end coincides with
    the centre, or when the start and end directions coincide within
    `Tolerance::DEFAULT.angular` (the sweep would be ambiguous between ~0 and 2π). `add_entity`
    still accepts an arc whose start and end coincide in position (distinct point entities):
    the SK-04 degenerate case.
  - `add_entity` with `EntityOrigin::Projected` locks the entity's own params and those of its
    child points.
  - Kind validation (`WrongEntityKind`) follows the constraint table. `Tangent::AtEndpoint`
    needs line/arc pairs with at least one arc. When it is added, the named ends must be the
    same point entity or be joined by a chain of `Coincident` constraints; otherwise it fails
    with `NotApplicable`. If the joining `Coincident` is removed later, the tangent stays, since
    its residual is defined by the stored ends. `Distance` accepts every pair except
    circle/arc–circle/arc. `Equal` accepts line–line, line–arc and circle/arc–circle/arc.
    `Symmetric` needs two entities of the same kind and a line axis. `NotApplicable` covers the
    same entity referenced twice, a point constrained onto its own curve, and a midpoint at the
    line's own endpoint. Dimension values: distances/length ≥ 0; radius, diameter and arc length
    > 0; angles finite; label position finite (`InvalidValue`).
- **For S01 / DOC (`.amg` writer, ADR-010):** a bit-identical JSON round trip needs
  `serde_json`'s `float_roundtrip` feature when parsing. `amg-sketch` enables it for its own
  tests; the document loader should enable it too.

### 2026-10-20 — SK-02 (residuals + analytic Jacobians, lane B)
- **`system::Residual` as specified, with one change:** `owners` is not `Vec<ConstraintId>`.
  Arc internal equations need an entity owner, so `EquationOwner { Entity(EntityId),
  Constraint(ConstraintId) }` is used. `x` is the whole parameter vector, indexed by
  `ParamId::index`; `jacobian` overwrites a rows x params row-major block.
- **New public API in `amg_sketch::solve`:** `EquationSystem`, `SketchResidual`,
  `SketchSystem { system, fixed, free, length_scale }`, `build_system[_scaled]`,
  `constraint_residual`, `entity_residual`, `fixed_params`, `characteristic_length`,
  `orient_constraint`, `Sketch::add_constraint_oriented`, `numeric_rank`, `dof`.
  `dof`/`numeric_rank` (full-pivot elimination) are the rank helper SK-21 uses; SK-04 replaces
  them with QR.
- **Deviation, `AtEndpoint`:** the residual is `Lc * wrap(angle(t_a, t_b) - (reversed ? pi : 0))`
  rather than the raw `cross(t_a, t_b)` from the SK-01 note. It has the same root to first
  order, but the flipped branch is not a root, so chirality is kept. Angular rows are scaled by
  the characteristic length `Lc` (Parallel, Perpendicular, AtEndpoint, Angle dimension).
- **Deviation, angle dimension:** the residual is `Lc * wrap(angle(u, w) - v)`.
  `orient_constraint` may swap `a` and `b`, because the `AngleBranch` flags alone only
  distinguish `theta` from `theta + pi`.
- **Conventions:** dimensions are `sigma * measure - v` (rows in mm). Line-line distance uses
  the signed distance of `b`'s midpoint from `a`; point-point ignores side. `Symmetric` rows:
  points 2, lines 4 (start-start, end-end), circles 3, arcs 5. Equal line-arc uses the arc
  length `r * sweep`. Degenerate input gives value 0 and a zero gradient (no NaN).
- **Driven dimensions** produce no rows; they are measured later (SK-03).

### 2026-10-20 — SK-06 (profile/region detection, lane B)
- **Landed:** `geom::{intersect, CurveHit}` and the `Curve2` methods (`param_range`, `eval`,
  `derivative`, `curvature`, `closest`, `bbox`, `reversed`, `trimmed`, `is_closed`, `length`);
  `amg_sketch::profile` (`detect_profiles`, `ProfileSet`, `Profile`, `Loop`, `ProfileEdge`,
  `VertexKey`, `ProfileId`, `ProfileFingerprint`, `ProfileIssue`, `ProfileOptions`) re-exported at
  the crate root, plus `pub type ProfileKey = ProfileId`. Curve parameters: line `[0, 1]`,
  circle `[0, 2π]` (angle), arc `[0, |sweep|]` along the direction of travel.
- **Additive (not in the Interfaces text):** `Curve2::curvature`; `Loop::{signed_area, contains,
  bbox}`; `Profile::contains`; `ProfileSet::{get, at_point}`.
- **Behaviour the interface left open:**
  - `intersect` reports an overlap of two collinear/co-circular curves as tangential hits at the
    overlap's end points (the profile code also gets an overlap flag internally and reports
    `ProfileIssue::Overlap`). A tangent contact within the tolerance is one tangential hit.
  - `ProfileSet::open_chains` also holds bridges (edges whose removal disconnects the graph and
    that bound no face on either side), not only dangling trees.
  - `Loop::signed_area` integrates the curves as stored, while `ProfileFingerprint::area` and
    the area used for ordering integrate through the welded vertices. They differ by at most
    `weld_tol · perimeter` (each vertex may sit up to the weld tolerance from a curve end);
    goldens compare the fingerprint area, and the test helper checks the difference against that
    scale-aware bound.
  - Faces whose area is at most `0.5 · weld_tol · perimeter` are dropped as slivers.
  - `ProfileId` hashes (FNV-1a, 64 bit) the sorted `(source entity, start vertex key, end vertex
    key, direction)` of all outer and hole edges. Unrelated edits and dimension changes keep it.
- **Deferred:** `SketchGeom` until `SolveReport` exists (SK-03); `ProfileSet::match_previous`
  stays with SK-15. `amg-sketch` gains `criterion` as a dev-dependency (bench
  `benches/profiles.rs`); no new third-party crates.
- **Tests and numbers:** 38 golden fixtures (`tests/profiles.rs`); 10 000 fuzz cases
  (`src/profile/tests.rs`: 7000 lattice-snapped soups with the Euler relation and a 0.5 % raster
  area oracle, 3000 generic float soups with the structural checks only, since a near-gap
  narrower than a raster cell can seal a pocket the oracle does not see). The area check allows
  0.5 % plus a raster-discretisation term (boundary cells and pinched wedges). Bench
  (`benches/profiles.rs`, 2026-10-21): 500 curves 1.02 ms (budget 5 ms), 5000 curves 16.1 ms.

### 2026-10-20 — SK-14 (solver corpus and runner, lane B)
- **New public API in `amg_sketch::corpus`** (additive; all test infrastructure):
  `Case` (JSON format 1), `CaseEntity`/`CaseGeom`, `Expected { status, also_accept, dof, solution, tolerance, groups }`,
  `Solution::{Start, Target, Witness}`, `Case::{validate, build}` -> `BuiltCase`, `Sidecar` (the `expected.json`
  of imported sets), `load_corpus`, importers `corpus::slvs::import` (SolveSpace 2D text files) and
  `corpus::ezpz::import`, the oracle `corpus::{ReferenceCheck, ReferenceSolver}`, and the runner
  `corpus::runner::{CorpusBackend, run_case, run_corpus, CorpusReport}`.
- **SK-03 / SK-13 adapter plan.** A production solver or libslvs plugs in by implementing
  `CorpusBackend { name, solve(&Case, &mut BuiltCase) -> Result<BackendOutcome, BackendSkip> }`:
  `solve` runs the solver on `built.sketch` from the start configuration; `analyze` fills `dof` and
  `groups` (constraint indices into `Case::constraints`, mapped with `BuiltCase::constraint_index`).
  A backend that reports no DOF/groups gets those checks reported as `unchecked`, not failed.
- **Corpus composition** (`testdata/sketch/corpus/`, 135 cases): SolveSpace 61, PlaneGCS 23, ezpz 27, own 24.
  SolveSpace: 33 distinct 2D cases from `test/constraint/*` plus their `_v22` re-saves (tag `format-v22`,
  28 files) as file-format coverage; the `_v20` duplicates and the empty `comment` case are not kept.
  The 3D-only cases and ezpz `massive_parallel_system` (1201 entities, too large for the dense oracle)
  are not included.
- **Deviations from the SK-14 text.**
  - PlaneGCS cases are scenario ports: the geometry and numbers are authored for Amalgam after the
    FreeCAD Sketcher test scenarios (no FreeCAD data copied verbatim); they are still attributed and
    labelled LGPL-2.1-or-later in `planegcs/NOTICE`.
  - Expected DOF/status for the imported sets come from the Amalgam reference oracle (SolveSpace's
    `test.cpp` asserts solve success only, ezpz stores no DOF) and were spot-checked by hand; own and
    PlaneGCS cases state them by hand and `tests/corpus_gen.rs` fails if the oracle disagrees.
  - `large_dimensions/perpendicular_4m.slvs` is saved unsolved, so it has no `Start` solution.
  - ezpz fully constrained cases use `Target` = the root the oracle reaches from ezpz's guesses.
  - D8 is the reduced form (24 holes on a bolt circle, 73 entities, not ~200); D9 is 341 entities.
- **Conventions SK-02 must confirm** (the oracle in `corpus/reference.rs` uses them; a mismatch shows
  up as corpus failures): signed distance positive on the left of the oriented line; point-circle
  `Distance` `Positive` = outside, `Negative` = inside, line-circle `side * s - r = v`; `Angle` is the
  signed CCW angle `atan2(cross, dot)` between the oriented directions; angular rows are scaled by the
  characteristic length; `Fix` of a circle locks only its radius (the centre is a separate point);
  a `Fix`ed arc whose three points are all fixed makes its internal equation a redundant row.
- **Dependencies.** `serde_json` (feature `float_roundtrip`) moved from dev-dependency to a normal
  dependency of `amg-sketch` for the corpus loader. The `.slvs` and ezpz importers are written for
  Amalgam; no SolveSpace or ezpz code is used. Test data licences are in `THIRD_PARTY.md`.

### 2026-10-21 - SK-15 (stable profile ids and matching, lane B)
- **Landed:** `profile::matching` with `ProfileMatch { Same, Fingerprint { new, score }, Lost }`
  (re-exported at the crate root), `ProfileSet::match_previous` and the pure
  `ProfileSet::match_fingerprint` requested by the persistent-naming note (section 12), and
  `Profile::outer_sources()`. `ProfileFingerprint` gains `outer_sources` (sorted, unique source
  ids of the outer loop only): additive field, needed for cap names (note section 5.4) and for
  scoring; no change to the `ProfileId` scheme.
- **Algorithm:** identical ids are `Same`. The remaining old profiles are assigned one-to-one,
  best score first (ties: old id, then new id), to the remaining new ones. Score = 0.3 outer-source
  Jaccard + 0.1 all-source Jaccard + 0.3 area ratio + 0.3 centroid proximity (distance over the
  old bbox diagonal); below 0.5 is `Lost`. A region redrawn with fresh entities in the same place
  scores 0.6 (rescued, TNP-13, but never exact: consumers must warn). Splits map the old id to the
  best-scoring piece; merges give the merged region to the best old region and lose the other.
- **Known limit:** a region whose bounding curves are all replaced and that also moves far
  (a circle dragged by more than about two of its diameters) is `Lost`; that is intended, since a
  fingerprint cannot distinguish it from a new region.
- **Tests** (`tests/profile_ids.rs`): 20 scripted dimension edits (size, hole position/radius,
  crossing line offset) keep every id and match `Same`; 10 topology edits (split, hole added or
  removed, disjoint curve, redrawn outer loop, vanishing lens, divider deleted, corner chopped,
  annulus to disc, split undone) check determinism and the intended successor by probe point;
  `match_fingerprint` purity; hole add changes the id but keeps `outer_sources`.

### 2026-10-21 — SK-21 (composite builders, lane B)
- **Landed:** `amg_sketch::build` (`src/build.rs`) with the 12 functions of the Interfaces
  section and `Built { entities, constraints }` (re-exported at the crate root). `Built.entities`
  lists everything created, points included, in creation order; reused entities (the `from` curve
  of `arc_tangent`) are not listed. On error the builder removes what it created.
- **Constraint sets and DOF** (whole sketch, SK-02 rank helper; tests in `tests/builders.rs`):
  `rectangle_2pt` 2 H + 2 V, DOF 4; `rectangle_3pt` 3 Perpendicular, DOF 5; `rectangle_center`
  H/V plus a construction diagonal and the centre point as its Midpoint, DOF 4; `polygon` a
  construction circle, n-1 Equal between consecutive sides and n PointOnCurve (inscribed) or n
  oriented Tangent (circumscribed), DOF 4; the three straight slots 4 AtEndpoint tangencies +
  Equal radii, DOF 5 (`slot_center_point` adds a construction centreline and a midpoint centre
  point); `slot_arc` 4 AtEndpoint tangencies, DOF 6; `circle_3pt` / `arc_3pt` no constraints
  (DOF 3 / 5, the clicked points are not kept); `circle_2_tangent` 2 Tangent + a driving Radius
  dimension, DOF 0 for the new circle; `arc_tangent` 1 AtEndpoint tangency, new arc DOF 2.
- **Choices the spec left open.** Circumscribed polygon: `vertex` is the midpoint of the first
  side, the construction circle is the incircle. `slot_center_point`: `end` is the centre of one
  end arc. `slot_overall`: `a`, `b` are the extreme points. Tangent kinds are chosen with
  `add_constraint_oriented`, so chirality matches the geometry. `circle_2_tangent` picks the
  centre nearest `near` among the offset-curve intersections and treats lines and arcs as full
  lines and circles. `arc_tangent` shares the existing endpoint entity of `from` as its start
  (CCW) or end (CW).
- **Known redundancy:** `slot_arc`'s centreline arc radius equation is implied by the caps (one
  dependent Jacobian row); SK-04 must tolerate it.

### 2026-10-21 — SK-13 (solver prototype + ADR-007 benchmark, lane B)
- **Result:** the §5.4 decision rule selects option A (own solver). Report:
  `docs/notes/sketch-solver-benchmark.md`; summary in `docs/notes/sketch-solver.md` §5.5; proposed
  ADR-007 text in `docs/QUESTIONS.md` #50 (the owner decides; ADR-007 not edited).
- **Native prototype** `amg_sketch::solve::proto` (throwaway quality; SK-03 replaces it): `solve`,
  `ProtoOptions` (`ProtoAlgorithm::{LevenbergMarquardt, DogLeg}`, substitution, analysis, diagnosis),
  `ProtoReport`/`ProtoStatus`/`ProtoGroup`, `ProtoDrag` with `DragMethod::{WeightedMinNorm, Sqp}`.
  Substitution covers coincident, H/V, concentric, circle equal-radius and fixed params; components;
  dense hand-written semidefinite Cholesky (no `nalgebra`/`faer` yet); DOF per component via
  `numeric_rank`; dependency groups by row-wise orthogonalisation of the unsubstituted Jacobian, one
  group per circuit (not merged), falling back to the unsatisfied rows.
- **Comparison harness** `amg_sketch::corpus::compare` (test infrastructure): `Contender`/`Loaded`,
  `ContenderBackend` (a `CorpusBackend`), `judge`, `metrics::{measure, markdown, csv}`; adapters
  `native`, `slvs` (feature `slvs`, GPL-3.0, test-only) and `ezpz` (feature `ezpz-bench`, MIT).
  Report tool `examples/sk13_report.rs`; criterion bench `benches/solver_compare.rs`
  (`sk13/<cold|warm|drag>/<Dn>/<option>`); acceptance tests `tests/sk13_compare.rs`.
- **Numbers (release, 200 runs):** native 10/10 decision cases, 135/135 corpus; D9 warm 0.09 ms
  median; drag p95 D4 1.3 µs, D7 27 µs; D7 jitter 66 (libslvs 106, feasible SQP 0.85). libslvs 10/10,
  118/125 corpus (10 inexpressible), 0 cases it passes and native fails. ezpz 9/10, 121/128.
- **Findings for later WPs:** SK-03 `Algorithm::Auto` = LM; the rank test is required for
  `ConvergedRedundant`. SK-05: weighted min-norm flips the D7 linkage at the toggle (as libslvs and
  ezpz do); a feasible-SQP drag (KKT step + min-norm restoration + step halving) does not, at the same
  cost. The D7 cursor path lies outside the linkage's reach (`|b − o1|` up to 16 > 12 mm), so D7
  measures behaviour at the toggle, not through it.
- **libslvs build:** the `slvs` 0.6 crate's bindgen 0.64 needs **libclang ≤ 15** (libclang 18 gives
  empty bindings and the crate does not compile); built here with the PyPI `libclang==15.0.6.1`
  wheel in a VS 2022 x64 developer environment. `amg-sketch/build.rs` links `advapi32` on Windows
  when `slvs` is on (mimalloc needs it). Sign conventions measured against the corpus:
  `PT_LINE_DISTANCE` and `PROJ_PT_DISTANCE` are the negative of ours. libslvs reports redundant but
  satisfied systems as `INCONSISTENT`; the adapter re-judges them with SK-02 residuals.
- **Dependencies:** optional `slvs` 0.6.0 (GPL-3.0; feature `slvs`) and `kcl-ezpz` 0.2.18 (MIT;
  feature `ezpz-bench`; pulls `faer` 0.23, `winnow`, `indexmap`, `libm`, `mutants`, all MIT /
  Apache-2.0). `deny.toml` gets a `GPL-3.0-only` exception for crate `slvs` (shared file; flagged).
  THIRD_PARTY.md rows updated.
- **Interface changes:** none to shared crates. Two one-line module declarations in `amg-sketch`
  (`solve::proto`, `corpus::compare`). Lane D: CI's `clippy --all-features` job will build `slvs` and
  needs libclang ≤ 15 (or must exclude the feature) — see QUESTIONS #50.
### 2026-10-22 - SK-18 (mirror, patterns, move/copy/rotate/scale, lane B)
- **Landed:** `amg_sketch::transform` (`src/transform.rs`): `mirror`, `pattern_rect`,
  `pattern_circ`, `transform`, plus `translation`, `rotation_about`, `scale_about` constructors and
  the module's own `EditResult` (same fields as the spec's; not re-exported at the crate root
  because SK-07's `edit::EditResult` exists - unify at merge, and the functions can be re-exported
  as `edit::{mirror, ..}`). Atomic: on error everything created is removed.
- **Deviation:** `transform` takes `amg_core::Transform2` (a 2D affine), not the 3D `Transform`.
  It must be rotation + translation + positive uniform scale; reflections (`NotApplicable`, use
  `mirror`), shear and non-uniform scale are rejected, zero scale is `Degenerate`.
- **Semantics.** Selection = items plus the points of selected curves. Pattern counts include the
  source (`n_a * n_b - 1` copies; circular: full turn spaces by `total/n`, otherwise `total/(n-1)`).
  A point whose image is itself (on the mirror axis, at the pattern centre) is shared, and a line or
  circle that would map onto itself is not duplicated. A mirrored arc swaps start and end.
- **Unconstrained copies** get copies of the internal constraints (all entities selected) that hold
  on the copy (dimension lengths scaled; `Fix` never; orientation re-captured by
  `orient_constraint`; residual checked). **In-place** move/rotate/scale scales internal length
  dimensions and circle radii, and removes (and reports) internal constraints that held before and
  no longer hold (H/V after a rotation). Constraints reaching outside the selection are kept.
  Locked/fixed points give `Locked` before anything changes.
- **Constrained results use existing constraint kinds** (no new kind): mirror = `Symmetric` per
  point pair + `Equal` per circle (+ `PointOnCurve` for shared axis points); rect pattern = H/V
  distance dimensions per point (Vertical/Horizontal where the offset is zero) + `Equal`; circular
  pattern = construction lines centre-point with `Equal` + `Angle` dimension per point + `Equal`.
  DOF of the whole sketch is unchanged by a constrained result (tests, SK-02 rank helper); the
  prototype solver re-solve test moves the copies with the source.
- **Leftovers:** pattern spacing is per-point dimensions (cluttered; a dedicated pattern
  constraint/offset parameter would need an SK-01/02 kind). Axis points already implied on the axis
  give a redundant `PointOnCurve`. No benchmark: the spec sets no budget for these ops.


### 2026-10-22 — SK-07 (trim, extend, break, lane B)
- **Landed:** `amg_sketch::edit` (`src/edit/{mod,cuts,rebuild}.rs`) with `trim`, `extend`,
  `break_at` and `EditResult` (re-exported at the crate root), plus `trim_detailed` /
  `extend_detailed` / `break_at_detailed` returning an `EditOutcome` with a `MigrationReport`
  (`migrated` old→new constraint ids, `dropped` with kind and reason, `dropped_dimensions()`).
  `edit/mod.rs` and `EditResult` are shared with SK-16..18; the coordinator resolves the merge.
- **Model.** Editing replaces the curve by new entities (ids change) and re-creates the
  constraints that still hold; the sketch is restored if anything fails. Trim removes the part
  between the two intersections nearest the pick (everything if there are none; a circle needs
  two and becomes one arc). Extend lengthens the end nearest the pick to the nearest curve in
  the way (lines straight, arcs along the circle, never past their other end; circles are
  `NotApplicable`). Break splits a line/arc into two pieces sharing the new point (circles are
  `NotApplicable`, an end point is `Degenerate`). New points are pinned with `PointOnCurve`
  on the cutter, or `Coincident` with a cutter end point lying exactly there.
- **Migration rules** (table in `rebuild.rs`): curve-level constraints (H/V, parallel,
  perpendicular, collinear, tangent to a circle, concentric, radius, diameter, distance,
  angle, symmetric axis) go to the first piece; a second piece is tied to it with `Collinear`
  (lines), `Equal` radius (arcs) or `Parallel` (break, shared joint), which keeps the DOF.
  `AtEndpoint` tangents follow the piece that still owns that original end, else are dropped;
  `PointOnCurve` goes to the piece containing the point; `Fix` goes to every piece. Dropped and
  reported: Length, ArcLength, Midpoint, Equal-length, mirrored operands, anything on a point
  removed with the curve.
- **Solver path:** residual 0 via `build_system`/`max_abs_residual` (SK-02) and DOF via the
  SK-02 `dof` rank helper; each fixture also runs `solve::proto::solve` (SK-13 prototype; SK-03
  is not built) and requires `Converged` with no parameter movement.
- **Tests:** `tests/edit_trim.rs`, 63 fixtures (trim 33, extend 15, break 10, errors 5).
- **Choices:** tangent contacts count as cuts; overlapping (collinear/co-circular) curves are
  ignored as cutters; construction curves do cut.

### 2026-10-23 - SK-17 (offset, lane B)
- **Landed:** `amg_sketch::offset` (`src/offset.rs`): `offset`, `offset_with(.., &OffsetOptions)`,
  `set_offset_distance`, `CornerStyle { Extend, Round }`, `OffsetOptions { corner, miter_limit }`,
  `OffsetResult { created, removed, constraints_added, constraints_removed, copies, dimensions }`
  (re-exported at the root except the functions). **Deviation:** the module is `offset`, not
  `edit`, and the result is `OffsetResult`, not `EditResult`: `edit::EditResult` is introduced by
  SK-07 in parallel. The merge should add `edit::offset` as a re-export and convert the result.
- **Solve helpers used:** the SK-02 residual/rank helpers (`build_system`, `dof`,
  `Sketch::add_constraint_oriented`) for chirality and in tests, and `solve::proto::solve`
  (SK-13 prototype) for the dimension-edit tests. SK-03 is not built yet; swap when it lands.
- **Semantics:** `chain` is any set of line/arc/circle entities; each connected simple chain
  (open or closed, ordered by coincident end points, shared or not) or circle is offset on its own.
  `side` picks the side of the chain's travel direction at the chain point nearest to it (a point
  nearest to a vertex is ambiguous: pick one near the middle of an edge). Outer corners are closed
  by extension (miter; falls back to a round arc when carriers miss or the miter exceeds
  `miter_limit * distance`, default 10) or by an arc about the original corner (`Round`).
- **Trimming:** raw offsets are split at all mutual intersections and a piece is kept only if every
  sample is at least `distance` from the source chain; duplicates merge, end points weld (5e-7).
  Result: self-intersecting loops (inner corners, vanished tabs, short steps) disappear. An empty
  result is `Degenerate`. Collinear pieces produced by splitting are not re-merged.
- **Constraints (`constrain = true`):** no "equal distance" constraint exists in the model, so each
  copy piece gets its own driving `Distance` dimension, all with the same value, listed in
  `OffsetResult::dimensions`; `set_offset_distance` edits them together (SK-19 should bind them to
  one parameter). Per piece: line = Parallel + line-line Distance; arc = Concentric + Distance from
  its start point to the source arc; circle = Concentric + a construction point (PointOnCurve,
  Horizontal, Distance); round corner arc = centred on the source corner point, AtEndpoint tangents
  to its neighbours. Open chain ends and smooth (tangent/collinear) junctions get a construction
  line (perpendicular to a source line, or the radius line of a source arc with PointOnCurve).
  With the source points fixed, the copy has DOF 0 and zero residual in every constrained fixture.
- **Known redundancy:** round corners and smooth junctions add consistent but dependent rows (arc
  internal equations, junction feet); SK-04 must tolerate them. Topology is fixed at creation: an
  edit that makes a short element vanish or appear is not tracked.
- **Tests** (`tests/offset.rs`, 29): closed rect (extend, round, inward, thin, collapsed), L-shape
  areas, tab trimmed, stadium, sector, circle; open polyline outer/inner corner, step chain with
  trimmed loop, tangent arc chain, arc collapse, round and miter-limit; two chains; errors;
  determinism; constrained rect/inward/round/open/tangent-arc/trimmed/stadium/circle edits solved
  with `solve::proto`; copy follows a moved source vs independent unconstrained copy. No budget in
  the vision doc for offset, so no bench.

### 2026-10-23 - SK-16 (fillet and chamfer, lane B)
- **Landed:** `amg_sketch::edit::{fillet, chamfer}` and `fillet_detailed` / `chamfer_detailed`
  (return SK-07's `EditOutcome`) in `src/edit/corner.rs`; `ChamferSpec` (`Equal`, `TwoDistances`,
  `DistanceAngle`) is re-exported at the crate root with `EditResult`. Signatures are the spec's.
  Atomic: on error the sketch is restored exactly (tests compare serialised sketches).
- **Trimming** reuses SK-07's `rebuild::apply` (so the migration table there applies): each curve
  is replaced by one piece whose cut boundary is the new fillet/chamfer point itself (`Bnd::Keep`),
  so the pieces and the new arc/line **share** points and no `Coincident` is needed. Created and
  removed ids are the sketch diff; the migration report chains the two edits (old -> new).
- **Fillet:** centres come from the intersections of the offset curves (line: two parallels; arc:
  circles of radius R+r and |R-r|); tangent points must lie on the actual curves and each curve
  must keep a part of positive length, else `NotApplicable` (radius too large, parallel curves,
  curves that do not reach). `near` selects the candidate arc nearest to it. Constraints: two
  `Tangent` `AtEndpoint` (chirality via `add_constraint_oriented`) and a driving `Radius`.
- **Chamfer:** corner = intersection of the carriers (nearest chord to `near` wins). Distances are
  straight-line distances from the corner. Constraints: a construction point at the old corner,
  `PointOnCurve` on both pieces, construction legs corner->cut points; `Equal(d)` = `Equal` legs +
  one `Length`; `TwoDistances` = a `Length` per leg; `DistanceAngle(d, a)` = `Length` on leg A +
  an `Angle` (chamfer line vs leg A, the interior angle at the cut point, `(0, pi)`).
- **DOF (SK-02 `dof`, whole sketch):** a joined corner keeps its DOF for every variant: 2 lines
  6 -> 6, rectangle corner 4 -> 4 (all four corners too), line-arc 7 -> 7, arc-arc 8 -> 8. Curves
  that were not joined lose the two DOF of their free ends: disjoint lines 8 -> 6, separate arcs
  10 -> 8. With the far ends fixed and H/V on the lines, DOF is 0 before and after, and editing the
  radius/length dimension re-solves (`solve::proto`) to the new geometry.
- **Choices:** circles are `NotApplicable`; the kept side is the one away from the corner, so for
  a T or X junction the part of a through curve on the corner side of the cut is removed
  (documented in the module). Dimensions on the trimmed curves that depend on length are dropped
  and reported (SK-07 rules). The corner point of a chamfer survives as a construction point.
- **Tests:** `tests/edit_corner.rs`, 32 fixtures (fillet 17, chamfer 13, result lists 1,
  incl. line-line/line-arc/arc-arc, shared and disjoint corners, X junction, rectangle corners,
  `NotApplicable` and input errors with the sketch unchanged). Each runs the residual check and
  the SK-13 prototype solver (no movement). SK-03 is not built; swap when it lands.
- **Interface changes:** none to other lanes. `edit/mod.rs` gains a `mod corner` and re-exports.
- **Leftovers:** chamfer distances on arcs are chords, not arc lengths; a fillet between a curve
  and a circle (full) is rejected; no fillet-of-a-chain / multi-corner command (UI loops).

### 2026-10-23 - SK-22 (ellipse and elliptical arc, lane B)
- **Landed:** `EntityKind::{Ellipse, EllipticArc}` (as in Interfaces), `DimensionKind::{EllipseMajor,
  EllipseMinor}`, `geom::EllipseArc2` + `Curve2::Ellipse` (re-exported at the root),
  `Sketch::{add_ellipse, add_elliptic_arc}`, `solve::constraint_residual_aux`. `Curve2` gains
  `curvature_at(t)`; `curvature()` of an ellipse is the curvature at the start.
- **Conventions.** `P(t) = c + m cos t + perp(m)(b/|m|) sin t`, `m = major - center`, `t` the eccentric
  angle; the elliptical arc runs CCW from `t0` to `t0 + ((t1 - t0) mod 2 pi)`. `b` may exceed `|m|`
  (the "major" point only names the axis the dimension measures). Curve parameter of `Curve2::Ellipse`
  is the angle travelled from the start, `[0, |t1 - t0|]`; `t1 < t0` is CW, span `2 pi` a full ellipse.
- **Equations.** Elliptical arc: `s - P(t0)`, `e - P(t1)` (4 rows, `EquationOwner::Entity`). Point on
  ellipse/elliptical arc (the full ellipse): `p - P(t)` (2 rows) with `t` the constraint's one aux param,
  allocated by `Sketch::add_constraint` (start value: nearest ellipse point); load validation requires
  exactly that aux count. Tangent line-ellipse: `s -/+ h`, `s` signed centre distance, `h` the half-width
  of the ellipse normal to the line (`h^2 = b^2 + (1 - b^2/a^2) q^2`), either argument order, External /
  Internal chosen by `orient`. Concentric accepts ellipses. `Equal` ellipse-ellipse (and arcs): both axes
  (2 rows, `|M-c|` and `b`). `Symmetric` of full ellipses: centres, major ends, `b` (5 rows).
  Axis dimensions `|M - c| - v` and `b - v` (values must be > 0).
- **Not supported (clear errors, never silent):** tangent circle/arc-ellipse and ellipse-ellipse, tangent
  `AtEndpoint` with elliptical arcs (`WrongEntityKind`), distance dimensions to ellipses, `Symmetric` of
  elliptical arcs, `Radius`/`Diameter`/`ArcLength` on ellipses (`WrongEntityKind`). `circle_2_tangent`,
  `offset` (offset of an ellipse is not an ellipse) and trim/extend/break *of* an ellipse return
  `NotApplicable` / `WrongEntityKind`. An ellipse is a valid *cutter* and extension target for lines,
  arcs and circles (tested). The corpus reference oracle and the slvs/ezpz adapters decline ellipses.
- **Intersections** (`geom::ellipse`): ellipse vs line, circle/arc and ellipse by root finding of the
  trigonometric polynomial `F(P(t))` on monotone pieces between the roots of its derivative; extrema within
  tolerance are tangential hits; end-point touches as for the other curves; same-conic pairs report an
  overlap and only their ends. Profile detection treats an ellipse like a `2 pi` arc (seam end-point
  vertex); areas and moments are exact (affine image of the circle segment), containment bisects the
  monotone pieces. Half-edge ordering uses the curvature at each end.
- **Transform (SK-18):** ellipses and elliptical arcs mirror (a reflection reverses the eccentric angle:
  image `t0 = -t1`, `t1 = -t0`), copy, pattern, rotate and scale (minor radius scaled); constrained results
  use the existing kinds (`Symmetric` per point, `Equal` per ellipse). Known redundancy: the image's
  `|M - c|` row and its end points are implied by the point symmetries; SK-04 must tolerate it.
- **Tests:** `tests/ellipse.rs` (28) and `geom::ellipse::tests` (13): FD Jacobians of every ellipse row on
  120 random configurations (~2500 rows), consistency of the equations, ellipse-in-rectangle (tangent x4)
  solve and edit, axis dimensions and point-on-ellipse solve, profile fixtures (hole area, segment, lens,
  inscribed ellipse, elliptical-arc D shapes, annulus; relative error 1e-9), validation and serde,
  trim/extend/offset/mirror/pattern/transform ellipse paths.
- **Leftovers:** trim/extend/break and offset of ellipses; ellipse tangent to circles or ellipses; tangent
  `AtEndpoint` for elliptical arcs; symmetric elliptical arcs; distance to an ellipse; `Curve2::BSpline`
  still with SK-08.

### 2026-10-23 - SK-08 (splines and conics, lane B)
- **Landed:** `EntityKind::{Spline(SplineDef), Conic}`, `SplineDef::{Control, Fit}`, `ConstraintKind::Curvature`
  (model), `geom::BSpline2` + `Curve2::BSpline`, `Sketch::{add_spline, add_spline_fit, add_conic}`,
  `geom::{fit_spline, FitMap, clamped_uniform_knots, check_knots, chord_params, conic_weight}`,
  `offset::OffsetOptions::spline_tol`, `solve/spline.rs` (rows with variable arity; `SketchResidual`
  wraps them), `geom/spline_x.rs` (intersectors). `BSpline2` is a clamped rational B-spline of degree
  1..=10, domain shifted to `[0, L]`; every conic is the same type.
- **Interface changes (additive, all in `amg-sketch`):** `SplineDef::Fit` gains `params` (frozen chord-length
  parameters, so the pole map stays linear); `Curvature` carries `a_end, b_end, reversed` like
  `TangentKind::AtEndpoint` (a bare `{a, b}` cannot name the shared ends); `Tangent AtEndpoint` accepts
  line/arc/spline/conic pairs (line-line is still rejected); `PointOnCurve` accepts splines and conics with
  one aux param (curve parameter); `Equal` accepts conic-conic (`rho`) and rational control spline pairs of
  equal pole count (weights); `Curve2` gains a variant, so downstream exhaustive matches need an arm.
- **Equations.** Poles are a linear map of point params (identity for control splines/conics, the interpolation
  map of `FitMap` for fit splines); weights are params, `rho/(1-rho)` for a conic, or 1. Point on spline:
  `p - C(t)` (2 rows, `t` aux; the curve continues polynomially beyond `[0, L]` so Newton can recover).
  Tangent: `L_c * wrap(angle(t_a, s t_b))` with direction `P1 - P0` at a start and `Pn - Pn-1` at an end.
  G2: that row plus `0.5 L_c^2 (k_a - s k_b)` (`s = -1` if reversed; the scale is the deviation at distance
  `L_c` of two curves whose curvatures differ). The end curvature depends only on the first three homogeneous
  poles; its gradient is exact (forward-mode dual numbers in `geom::spline`), then the pole map.
  Natural fit-spline ends have `C'' = 0`, i.e. zero curvature there: G2 with a fit spline needs a tangent handle.
- **Intersections** (deviation from "Bezier clipping"): spline vs line/circle/arc/ellipse by the implicit
  function along the knot spans (sample grid, bisection of `(F o C)'` and `F o C`); spline vs spline by
  control-polygon box subdivision of the Bezier pieces (hull property) and a Levenberg-Marquardt polish on the
  exact curves, grazing contacts accepted within the tolerance. Overlap = a run of samples on the other curve;
  only the run ends are reported. Self-intersection: 12 pieces per span intersected pairwise (a loop shorter
  than 1/12 of a span is missed); the closing point of a closed curve is not reported. Profile detection
  turns a self-crossing into a vertex and the loop into an edge, with `ProfileIssue::SelfIntersection`.
- **Profiles.** Area and first moment use the exact segment between curve and chord (Gauss-Legendre, 4 panels
  per span for rational curves); containment finds y-monotone pieces and bisects.
- **Not supported (clear errors, tested):** periodic splines (`NotApplicable`, also on load), tangent
  External/Internal with splines, curvature without a spline/conic, `Concentric`, `Symmetric`, `Midpoint`,
  `Parallel`, distance/radius/length dimensions on splines or conics, `Equal` of other combinations, trim /
  extend / break / fillet / chamfer *of* a spline (`WrongEntityKind`; a spline is a valid cutter), `circle_2_tangent`
  to a spline, corpus reference/ezpz/slvs adapters (skip). **Offset:** a selection of splines/conics only; each becomes
  a new unconstrained fit spline within `spline_tol` (default 1e-4 mm, measured against the source), refused when
  the distance reaches the radius of curvature; mixing with lines/arcs or `constrain = true` is `NotApplicable`.
  **Transform:** copy/move/rotate/scale/mirror/patterns work; constrained results use point constraints plus
  `Equal` for weights/`rho`.
- **Tests:** `src/geom/spline_tests.rs` (8), `tests/spline.rs` (16), `tests/spline_ops.rs` (4).
- **Leftovers:** periodic splines; spline trim/extend/break and constrained/chain offset with corner closing;
  rho/weight dimensions; G2 helper for fit splines with natural ends; slvs adapter untested (cannot build here).

### 2026-10-23 - SK-22 / SK-16 integration (merge review)
- SK-22 branched before SK-16 landed; `edit::corner` gains `Curve2::Ellipse` arms. Fillet and chamfer
  reject ellipses and elliptical arcs with `WrongEntityKind` (from the shared `edit::checked`, as trim
  does); test `fillet_with_ellipse_is_wrong_kind`.

### 2026-10-23 - ADR-007 accepted (owner, QUESTIONS #50)
- The owner accepted the SK-13 result: ADR-007 is Accepted (own Rust solver; libslvs as test oracle
  behind `slvs`; ezpz as benchmark reference behind `ezpz-bench`). SK-13 is Done and the SK-03 gate is
  cleared.

### 2026-10-23 - SK-10 (sketch text, lane B)
- **Landed:** `amg_sketch::text` (`text.rs`, `text/font.rs`): `Font`/`FontSet` (ttf-parser 0.25.1, parsed from
  bytes), `TextSpec`, `Placement::{Free, AlongPath}`, `TextBlock::{create, update, remove, regions}`,
  `GlyphRegions`, `TextError`. A block is the anchor point and the direction point (ordinary free points) plus
  the outline: every glyph contour is a closed chain of `Line` and degree-2/3 `SplineDef::Control` entities
  (TrueType quads, CFF cubics) of `EntityOrigin::Imported` whose point params are **locked**, so the solver
  never moves them and they add no DOF. `update` rewrites the outline points in place (entity ids stable) after
  the solver moved the anchor/direction point, the path or the height changed; `create` is all-or-nothing.
  Style: bold/italic pick the face of the `FontSet`; a missing italic is sheared by tan 12 degrees; a missing
  bold is `StyleUnavailable`. `height` is the cap height (ascender if the font has none). Multi-line text
  (`
`, `line_spacing`). Along a path every glyph is placed rigidly at its centre's arc-length position and
  rotated to the tangent (up is left of the path direction; `reversed` flips it); `PathTooShort` if it does not fit.
- **Holes:** the arrangement reports the inside of a counter as a face of its own, so "AgB" gives 7 profiles:
  `TextBlock::regions` splits them into 3 `solid` faces (the profiles to extrude, carrying the 4 holes: A 1,
  g 1, B 2) and 4 `counters` (nesting-depth parity, so an island inside a counter is solid again).
- **Interface changes:** none to other crates or lanes. `lib.rs`: `pub mod text;` and a doc line.
  `amg-sketch` gains the dependency `ttf-parser`. `Sketch` has no text-block storage; the document layer keeps the
  `Vec<TextBlock>` (serde) next to the sketch and the `FontSet` that `TextSpec::font` names, and calls `update`
  after each solve. A later `EntityKind::Text` is not needed for this.
- **Evidence (`tests/text.rs`, 12 tests, fixtures `tests/fixtures/fonts/`, Noto Sans ASCII subsets, OFL, plain
  files):** Done-when 1: "AgB" -> 3 solid profiles, 4 holes, 4 counter faces, no issues, 74 curves / 119 points,
  net area 97.654143357 mm2 at 10 mm cap height; also I 1/0, O 1/1, 8 1/2, i 2/0, "Hello" 5/2, "A B" 2/3 (solid/holes),
  "0123456789" 10/6. Height: bbox top-bottom = cap height within 1e-9. Rigid move/rotate and rescale keep ids,
  areas within 1e-9 relative. Bold is more than 10 % heavier; sheared italic keeps the area within 1e-9. Text on a
  circle (r 40, 3 glyphs) lies at radius 29-31 (caps) and up to 44.5 (descender), the anchor at arc length 5, and
  follows the circle when its radius changes; "H" along a vertical line equals free text at 90 degrees within 1e-9.
- **Done-when 2 (extrude via SOL-02) is open:** SOL-02 is not Done, so the extrude golden is a leftover.
  The solid faces carry `Profile::outer`/`holes` loops ready for it.
- **Leftovers:** extrude golden test when SOL-02 lands (use `regions().solid`); kerning/GPOS shaping and complex
  scripts; synthetic bold; per-glyph bending along strongly curved paths (glyphs are rigid, so wide glyphs on a
  tight radius open wedge gaps); text alignment (centre/right) and font discovery (`fontdb`, UI layer); contours of
  one segment (never seen in real fonts) are dropped; overlapping contours in variable fonts are not unioned.

### 2026-10-23 - SK-11 (DXF/SVG import, lane B)
- **Landed:** `amg_sketch::import` (`src/import/{mod,dxf_in,svg_in}.rs`): `import_dxf(sketch, bytes, &ImportOptions)`,
  `import_dxf_file`, `import_svg(sketch, &str, &ImportOptions)`, `import_svg_file`, each returning an `ImportReport`
  (`entities`, `constraints`, `layers`, `unit: UnitInfo {source, declared_code, scale_to_mm}`, `bbox` in mm, `merged`,
  `snapped`, `skipped` counts by kind, `warnings`). Errors: `ImportError` (`Dxf`, `Svg`, `Io`, `Options`, `Sketch`).
  Every curve gets `EntityOrigin::Imported`. Parsers: `dxf` 0.6.2 (MIT) and `usvg` 0.48.1 (`default-features = false`,
  Apache-2.0 OR MIT); transitive crates are permissive (ADR-012; THIRD_PARTY.md updated).
- **Units/scale.** DXF: `$INSUNITS` through the IO-08 table (codes 1-24 as mm factors); 0/unknown = mm
  (`UnitSource::AssumedMm`); `ImportOptions::unit` overrides, `scale` multiplies on top. SVG: usvg resolves
  `width/height/viewBox`/units to CSS px; px to mm is `25.4 / svg_dpi` (96); an override reads px as the given unit.
  Nothing is scaled silently; the choice is reported. SVG y is flipped as `H - y` (document height).
- **Layers.** DXF layer names / SVG outermost named `<g id>`. `construction_layers` (ASCII case-insensitive) set
  `construction`, `skip_layers` drop geometry, DXF layers that are off or have a negative colour become construction
  (`hidden_layers_construction`, default on).
- **Endpoint merge.** Free ends within `merge_tol` (default 1e-4 mm) are clustered (single linkage, grid hash), snapped
  to a representative before the entities are built (an elliptical-arc end if present, else the first) and tied with
  `Coincident` constraints, so profiles close at once. Bigger gaps stay (QUESTIONS #17: warn only); opt-in heal is
  `merge_tol = 1e-2`. Lines shorter than the tolerance are dropped (`skipped["degenerate"]`).
- **DXF mapping.** LINE, CIRCLE, ARC (a -Z extrusion mirrors x and flips the sense), ELLIPSE (full: `Ellipse`; partial:
  `EllipticArc`), LWPOLYLINE and POLYLINE/VERTEX (bulge to `Arc`, closed flag), SPLINE (clamped control-point form:
  `SplineDef::Control` with weights and knots; fit-point form: `SplineDef::Fit` with tangent handles; unclamped or
  periodic: sampled by de Boor into a fit spline, with a warning). TEXT, HATCH, DIMENSION, INSERT and tilted extrusions
  are skipped and counted.
- **SVG mapping.** usvg flattens transforms, shapes and arcs to lines, quadratics and cubics. Closed four-cubic rings
  that are affine circles become `Circle` or `Ellipse` (exact for rotated/skewed circles); a cubic that is a circular
  arc (3.5e-4 r / 5e-4 chord deviation) becomes `Arc`; other cubics and quadratics become degree 3/2 `Control` splines.
- **Tests:** `tests/import.rs` (16) with 10 fixtures in `tests/fixtures/import/` (5 DXF: R12, R2000 x3, R2010; 5 SVG, 3
  with group/matrix/rotate transforms) and `src/import/tests.rs` (4). Done-when 1: every fixture's bbox is within 1e-6
  relative of the analytic value. Done-when 2: profile counts and areas match (1e-9 DXF, 1e-5 SVG, whose coordinates pass
  through f32 in usvg).
- **Deviations / leftovers:** `INSERT` blocks, HATCH, text and dimensions are not imported; POLYLINE spline-fit flags
  import the control polygon; SVG arcs wider than 90 deg arrive as several `Arc` entities, SVG partial ellipses become
  splines, consecutive Beziers are not merged into one spline; no progress/cancel hook; the import dialog (unit
  suggestion) is S11/S12 work on top of `ImportReport`. The fixtures are small hand-sized ASCII files written with a
  throw-away generator script; redistributable.

### 2026-10-23 - SK-03 (production solver core, lane B)
- **Landed:** `amg_sketch::solve` gains the S03 Interfaces types (`Algorithm`, `DofAnalysis`,
  `SolveOptions`, `SolveStatus`, `ConstraintState`, `EntityStatus`, `DofReport`, `GroupKind`,
  `DependencyGroup`, `Diagnosis`, `SolveReport`, `ConstraintCheck`, `DragSpec`, `DragStep`,
  `DragSession`, `SolverBackend`; `src/solve/api.rs`) and `NativeSolver` (`src/solve/native/`):
  - `structure.rs`: substitution (union-find over coincident / H / V / concentric / circle equal
    radius and fixed params; a class holding a fixed param is a constant), connected components,
    Dulmage–Mendelsohn per component (maximum matching by augmenting paths, over-determined part
    from unmatched rows, under-determined part from unmatched unknowns, square part split into
    strongly connected blocks by an iterative Tarjan in dependency order; over/under parts split
    into connected pieces; solve order over → square → under), CSR pattern + scatter map per
    block, and for blocks above `DENSE_MAX` (64) unknowns the sparse Gram structure with a cached
    `faer` symbolic Cholesky (AMD). Value-independent, cached per `structure_rev` + fixed set +
    residual shapes.
  - `block.rs`: damped weighted minimum-norm step `dv = −Jsᵀ (Js Jsᵀ + λI)⁺ F`, dense
    (semidefinite Cholesky, dependent rows dropped) or sparse (`faer` LLT with dynamic
    regularisation of tiny pivots, `Par::Seq`); LM (`Auto`), GN with step halving, dogleg.
  - `mod.rs`: pipeline, monolithic fallback for a split component that ends unsatisfied (keeps
    the better result), status from residual + rank test (per-block numeric rank; exact
    block-triangular sum when every block has full rank for its shape, else the component's
    rank), `unsatisfied`, `driven` (each driven dimension's residual at the solution:
    `value + r` or `value + r / L_c` for angles), DOF (`DofAnalysis::Total`; `PerEntity` leaves
    `entities` empty for SK-04), diagnosis on failure (`diagnose.rs`: per-circuit groups as in
    SK-13, coefficients from the Gram–Schmidt `R` factor).
  - Interim SK-04/SK-05 entry points on the same machinery: `analyze` (total DOF + circuit
    groups), `check_constraint` (clone + add + analyse; group membership of the candidate),
    `begin_drag` for points (weighted minimum norm, warm start, shared cache).
  - Ellipse rows, spline/conic/curvature rows and `Constraint::aux` params are ordinary blocks
    (aux params are unknowns); redundant but consistent rows (`Equal` ellipses, constrained
    mirror/pattern images) give `ConvergedRedundant` and still converge (dependent rows dropped
    from the step).
- **Cancellation:** polled before the build, every 64 residual blocks while building, per
  component, per block iteration (and per rejected LM trial), per rank test and per diagnosis
  row; a cancelled solve leaves the sketch unchanged and keeps the half-built system alive until
  the next completed solve so the cancel never waits for a large drop.
- **Corpus adapter:** `corpus::SolverRunner<B: SolverBackend>` (`src/corpus/solver.rs`), with
  `case_status` / `case_groups`.
- **Callers:** the solver tests of SK-07 (`edit_trim`), SK-16 (`edit_corner`), SK-17 (`offset`),
  SK-18 (`transform`), SK-22 (`ellipse`) and SK-08 (`spline`) now use `NativeSolver` (the log
  entries asked to swap when SK-03 lands). `solve::proto` stays for the SK-13 comparison harness
  (`corpus::compare::native`, `benches/solver_compare.rs`, `tests/sk13_compare.rs`).
- **Done-when evidence (2026-10-27, this machine, heavily loaded):**
  1. Corpus (`tests/solver.rs::corpus_pass_rate`, `SolverRunner` with total DOF + diagnosis):
     **135/135** (100 %), so every well-constrained case (`converged`, DOF 0) passes; the same
     135/135 with every block on the sparse path (`with_dense_limit(0)`) and without the DM split
     (`with_decomposition(false)`).
  2. `cargo bench -p amg-sketch --bench solver`: `sk03/warm/D9` median **0.10 ms** (default
     options incl. rank test; `warm-fast` 0.096 ms, cold 0.16 ms); budget 5 ms. D9 after
     substitution: 20 unknowns, 2 components, 20 DM blocks of 1 unknown. Other warm medians: D1–D7,
     D10 3.5–27 µs, D8 45 µs, chain300 (one sparse block, 600 unknowns) 0.41 ms, chain1000 3.2 ms.
  3. `same_input_gives_bit_identical_params`: D3, D8, D9 solved 100× each (fresh solver and warm
     cache alternating) give bit-identical params; `warm_solve_after_value_edit_matches_cold`.
  4. `cancellation_returns_within_a_millisecond`: cancellation requested at 40 points over the
     solve (best of 3 per point): D9 with DOF worst ≈ 0.28 ms, D6 (rank test + diagnosis) worst
     < 0.02 ms, p50 over all ≈ 10 µs; a cancelled solve leaves the sketch unchanged. A
     3000-segment chain (one 6000-unknown sparse block, far beyond the 500-entity target) is
     bounded by one uninterruptible sparse factorisation: worst 0.9–1.5 ms.
- **Deviations:** dense blocks use the hand-written semidefinite Cholesky from SK-13
  (`proto::linalg`, now `pub(crate)`) instead of `nalgebra` — no new dependency for a 64×64
  Cholesky; `faer` (already in the workspace, =0.23.2) is added to `amg-sketch` for the sparse
  path. Numeric rank above 400 unknowns per block falls back to the structural rank (SK-04: sparse
  rank-revealing QR). The effective tolerance is `max(SolveOptions::tolerance, 64 ε L_c)` (D10).
  Substitution of fixed–fixed joins with equal values is not reported as redundant (as in SK-13).
- **Interface changes (additive, `amg-sketch` only):** `NativeSolver::{with_dense_limit,
  with_decomposition, stats}`, `SolveStats`, `DENSE_MAX`, `SolveOptions::fast`,
  `SolveStatus::is_converged`, `Clone for NativeSolver`, `corpus::SolverRunner`; crate-internal
  `residual::build_system_polled`. No other crate touched; THIRD_PARTY `faer` row notes the use.
- **Leftovers:** SK-04 (per-entity status, witness tie-break, leave-one-out refinement, incremental
  `check_constraint`, sparse rank), SK-05 (drag of lines / circle rims / arc ends, SQP per SK-13),
  retiring `solve::proto` once the SK-13 harness moves to `NativeSolver`. `build_system` is about
  4 ms for 3000 constraints (residual boxes rebuilt every solve because dimension values and `L_c`
  are baked in); reuse across value edits if larger sketches need it.

### 2026-10-24 - SK-03 merge review
- `tests/solver.rs::cancellation_returns_within_a_millisecond` failed once while five workers were
  building (preemption, not solver latency; 0.73 ms worst on rerun). The 1 ms Done-when bound is now
  asserted only with `AMG_STRICT_TIMING=1`; by default the test asserts 5 ms, so shared CI runners do
  not flake. The strict run passes on this machine.

### 2026-10-24 - SK-10 follow-up: ttf-parser -> skrifa (lane B)
- **Landed:** `text/font.rs` now reads fonts with `skrifa` 0.49.0 (pinned `=0.49.0`, `default-features = false`,
  `std`; transitive `read-fonts` 0.46.0, `font-types` 0.12.7, all MIT OR Apache-2.0). `ttf-parser` is removed
  (RUSTSEC-2026-0192, unmaintained; no `deny.toml` ignore). Outlines come from `OutlineGlyph::draw` with an
  `OutlinePen` (move/line/quad/cubic/close, unhinted, unscaled), advances from `GlyphMetrics`, cap height /
  ascent / descent / leading from `Metrics`, family from the `name` table, bold = OS/2 weight >= 600, italic =
  style != normal. Public `amg_sketch::text` API unchanged; `tests/text.rs` unmodified.
- **Deviations / leftovers:** `THIRD_PARTY.md` row updated. The SK-10 row stays at Review.

### 2026-10-25 - Wave 6 merge review (SK-03, SK-10, SK-11)
- SK-03 and SK-11 Done. SK-10 stays `Review`: Done-when 2 (extrude golden via SOL-02) waits for SOL-02;
  the text profiles are tested. SK-10's font backend moved from `ttf-parser` (unmaintained,
  RUSTSEC-2026-0192) to `skrifa` before merge; no deny ignore was added.

### 2026-10-26 - SK-19 (`amg-features::sketch`, lane B)
- **Landed:** `crates/amg-features/src/sketch/` (`mod.rs`, `edit.rs`), kind `sketch.sketch` v1, tests in
  `crates/amg-features/tests/sketch.rs`. One named test per Done-when: (1) `changing_a_user_parameter_recomputes_the_sketch_and_its_profiles`
  (area 800 -> 1000 mm2; an unrelated parameter keeps the cached `Arc<SketchGeom>`), (2) `a_wrong_unit_expression_is_a_feature_error`
  (refused up front by the command layer, and `Health::Error` with no sketch output for a feature that got into the design anyway,
  length and angle fields), (3) `driving_dimensions_appear_as_model_parameters` (`d1`, `d2`, `d3`, owner = the feature, undo removes them),
  (4) `an_inconsistent_edit_warns_with_a_diagnosis_and_keeps_the_previous_geometry` (`Health::Warning`, `SolveStatus::Inconsistent`, message
  names the constraint, entities listed, previous 1000 mm2 geometry kept, removing the constraint heals it), (5) proptest
  `random_edit_sequences_undo_to_the_initial_state` (24 cases x <= 24 edits incl. batches; undo all = initial `design.json`, redo all = final;
  `dims` always equals the driving dimensions and is backed by model params; the sketch always recomputes without `Error`),
  (6) `save_and_load_round_trip_through_the_amg_format` (design JSON equal, feature equal, recompute equal, re-save equal).
- **API:** `SketchFeature { plane, sketch, dims, links }` as in Interfaces, plus `SketchFeature::new`, `apply` (atomic on a clone),
  `edit_sketch(|&mut Sketch| ..)` (runs a builder or an `amg_sketch::edit` op and reconciles `dims`) and `commit_solved(&SketchGeom)`
  (the `CommitDrag` that stores solved values as the warm start / last good geometry). `dims` is reconciled after every edit: it holds
  exactly the driving dimensions; a driving dimension without an expression gets a literal (`"40 mm"`, `"1.57 rad"`).
- **Deviations:** `SketchEdit` gains `AllocParam`, `AddPoint`, `AddLine`, `AddCircle`, `SetDimensionLabel` (S11 R5) and `SetPlane`, because
  `EntityKind` carries `ParamId`s that a caller cannot allocate itself. `SetDimensionLabel` goes through the sketch's serde form until
  `amg-sketch` has a label setter. Planar-face planes (`PlaneInput::Ref(Topo)`) fail with `InvalidValue` until BREP-17 (construction planes
  resolve). `links` is stored and listed in `inputs()` but not refreshed (SK-09). Label positions still change the feature JSON and so the
  cache key (S01 `Feature::key_data()` R6 is not implemented).
- **Interface changes in `amg-doc` (additive; recorded in S01):** `stub::SketchGeom` is now the real type (plane, `Arc<Sketch>`, `SolveReport`,
  `Arc<ProfileSet>`), `Feature::exprs_mut`, model-parameter promotion in `AddFeature`/`EditFeature`, sketch outputs not persisted in the
  geometry cache.
- **Left over:** move `SketchGeom` into `amg-sketch` when convenient; persist solved sketches in the cache; SK-09 refresh of `links`;
  `ParamId`-referencing `exprs_mut` for features other than sketches is opt-in.

### 2026-10-26 - SK-04 (DOF analysis, diagnosis, incremental check, lane B)
- **Landed** (`src/solve/native/{dense,analysis,diagnose}.rs`, `NativeSolver::{analyze,
  check_constraint}`, `DofAnalysis::PerEntity`):
  - `dense.rs`: Householder QR with column pivoting of Jᵀ (rank + orthonormal null basis,
    τ = 1e-9 · max(m, n) · max|J|) and a full-pivot `rank_abs` for small matrices.
  - Substituted analysis per component on the SK-03 `Structure`: the DM over/square blocks are
    rank-checked; if all have full rank the null space is the union of the under pieces' null
    spaces, otherwise the whole component's. Total DOF = unknowns − rank. An entity's `free_dof`
    is the rank of the null-space rows of its own and its points' parameters (so a line whose two
    ends slide on parallel rails has 1), `Full` iff 0.
  - Diagnosis (`diagnose.rs`): the unsubstituted rows plus one unit row per parameter a `Fix`
    locks (rows ordered entity equations, then constraints by id), Gram–Schmidt circuits per
    connected component, only on components that look suspicious (substitution redundancy,
    constant blocks, fixed joins, double fixes, rank-deficient substituted components, or
    unsatisfied rows), so a clean sketch costs one QR per block. A satisfied circuit is
    `Redundant` if it stays dependent at a **witness** configuration (driving dimensions made
    driven, deterministic jitter of 1 % L_c on points, 1 % on radii, 0.1 % elsewhere, re-solved),
    else `DegenerateConfiguration`; DOF and states are taken at the witness when its rank is
    higher (generic DOF for degenerate inputs such as coincident centres held by a zero distance).
  - Conflicts: per unsatisfied component, **leave-one-out**: every constraint of the component
    (≤ 48) is removed in turn and the rest re-solved from the least-squares point, then from the
    sketch's own values, then from a jittered start; the constraints whose removal alone makes the
    component satisfiable form the `Conflicting` group. Fallbacks: unsatisfied circuits, else the
    owners of the unsatisfied rows. A `Redundant` group contained in a `Conflicting` group is
    dropped (the satisfied half of a broken symmetry). Entities referenced by a `Redundant` or
    `Conflicting` group are `Over`.
  - `check_constraint`: the analysis of the last sketch is cached (structure rev, bit-exact
    params, dimension values). Fast path (candidate not `Fix`, no aux params, clean base,
    candidate satisfied): rank of the candidate's rows projected on the cached null space ==
    row count → `Independent`, else circuits on the touched raw components with the candidate
    rows last (witness of sketch + candidate). Otherwise a full re-analysis of a clone with the
    candidate. A driven dimension is always `Independent`. `analyze` of an unsatisfied sketch
    analyses a fast-solved clone (the caller's sketch is untouched).
  - `SolveOptions { dof: PerEntity }` fills `DofReport::entities` with the same analysis, and a
    failed solve's diagnosis uses it (SK-03's interim groups are replaced).
- **Done-when evidence (2026-10-26, this machine, other workers building):**
  1. `tests/dof.rs::dof_cases_match_analysis`: the 50 cases in `testdata/sketch/dof/`
     (10 under-, 10 fully-, 10 redundantly-constrained, 10 conflicting, 5 mixed, 5 degenerate /
     witness; generator in the test is the source, `dof_cases_match_files` keeps the JSON in
     sync) match exactly (total DOF, every entity's state and `free_dof`, groups as sets)
     with the default solver, every block sparse (`with_dense_limit(0)`) and without the DM
     split: **50/50 × 3**. `per_entity_solve_matches_analysis`: `solve` with `PerEntity` agrees.
     Three hand expectations were corrected after re-derivation and are commented in the case:
     `w05` (at the four-bar toggle the coupler–rocker joint is first-order stationary, δb ⊥ a
     and δb ⊥ b − o2, so `b` and the rocker are `Full`), `c03` and `c10` drove the LOO restarts
     and the redundant-inside-conflict rule above.
  2. `check_constraint_agrees_with_full_analysis`: on every case, at the start and the solved
     configuration, every constraint is removed and checked back; the result equals the group
     membership of a full re-analysis (Independent / Redundant / Conflicting all occur). Also
     SK-22 (`Equal` on mirrored ellipses → Redundant, not Conflicting) and SK-08 (point on spline
     counts its curve parameter: DOF 9, 1 after fixing the spline).
  3. `cargo bench -p amg-sketch --bench dof` (warm structure, cold analysis), medians at 500
     entities: `rects` **0.51 ms**, `rects-free` 0.26 ms, `stairs` 0.56 ms, `stairs-free` 0.27 ms,
     `redundant` (diagnosis + witness) **1.42 ms**; budget 10 ms. 2000 entities: 1.1–6.0 ms.
     `check/rects/500` 0.51 ms, `check/rects-free/500` 0.33 ms. The test
     `analysis_of_500_entities_is_fast` asserts 10 ms only with `AMG_STRICT_TIMING=1` (100 ms
     otherwise).
- **Deviations:** components above 400 unknowns or rows (`RANK_DENSE_MAX`) keep the SK-03
  structural rank (no sparse rank-revealing QR yet): `stairs-free/500` is one 500-unknown
  under-determined block and is analysed structurally (its 200-entity variant, numeric, takes
  2.95 ms — the dense QR is O(n³)). The `check_constraint` fast path does not cover `Fix`,
  aux-param candidates or a candidate unsatisfied at the current values; those take the full
  re-analysis (still < 2 ms at 500 entities). Per-entity states are first-order (dead points of
  mechanisms report `Full`).
- **Interface changes (additive, `amg-sketch` only):** no public signatures changed;
  `analyze` / `check_constraint` / `PerEntity` now return the full SK-04 results.
  Crate-internal `Sketch::{validate_new_constraint, new_constraint_aux_count}`. No new deps.
- **Leftovers:** sparse rank-revealing QR for > 400-unknown components (SPQR-style or
  `faer` once it has column-pivoted sparse QR); the SK-20 snap filter needs `check_constraint`
  far below the current ~0.3–0.5 ms at 500 entities (profile it; cache the projected null space per
  component); second-order mobility for toggle points.

### 2026-10-26 - Wave 7 merge review (SK-04, SK-19)
- The cancellation test failed again in a full-workspace run (other tests saturating the CPU). It and
  SK-04's 500-entity analysis test are renamed `timing_cancellation_returns_within_a_millisecond` and
  `timing_analysis_of_500_entities_is_fast`, so `.config/nextest.toml` runs them alone (and CI retries
  them), as for the other `timing_*` tests. Earlier log entries refer to the old names.

### 2026-10-23 - SK-20 (queries and inference hooks for UI-09, lane B)
- **Landed** (`src/query/{mod,index,snap}.rs`, `tests/query.rs`, `benches/query.rs`; `lib.rs`: `pub mod query;`):
  - `QueryIndex`: every point and evaluated curve with its box in flat arrays (point roles: end/free vs
    centre-only). A hover query rejects with four comparisons per entity and evaluates only the few
    survivors, so no tree was needed at 500 entities (a grid is the next step beyond ~5 000).
    `matches` / `refresh` follow `structure_rev` / `values_rev`; the free functions `pick`,
    `snap_candidates` (spec signatures) keep a per-thread one-entry `Rc<QueryIndex>` cache keyed by
    the revisions, so repeated hovers do not rebuild.
  - `pick`: points before curves on ties, `PickFilter::ALL` added (the derived `Default` selects
    nothing). `param` is the curve parameter of the closest point.
  - `snap_candidates`: Endpoint / Center (point entities by role), Midpoint (line; arc, elliptical arc,
    spline, conic by arc length or eccentric angle, no constraint), Quadrant (circle, arc within its
    span, ellipse and elliptical arc axis ends), OnCurve, Intersection (nearest 12 curves pairwise via
    `geom::intersect`), AlignHorizontal / AlignVertical (rubber-band anchor and up to 3 nearest points
    per axis, only when the point itself is out of snap range), and with `from`: Perpendicular (line
    foot, radial points of circles and arcs, numeric roots on ellipses, splines and conics) and Tangent
    (circle/arc analytic, ellipse and spline numeric; `External`/`Internal` chosen from the sign of the
    centre distance of the line `from -> point`, spline and conic tangents carry no suggestion because
    the model has only `AtEndpoint` for them). Sorted by kind priority (endpoint, centre, midpoint,
    intersection, quadrant, tangent, perpendicular, on-curve, alignment) then distance; weaker
    candidates at the same point as a stronger one (on-curve, quadrant, intersection) are dropped.
  - Suggestions name the not-yet-created entity with `query::NEW_ENTITY` (the new point; the new
    rubber-band line for tangent / perpendicular). `SnapOptions { from, from_entity, moving,
    rubber_band, exclude }` and `snap_candidates_with` substitute real ids (a dragged point, the line
    being drawn) and exclude entities; `SnapCandidate::constraints(point, line)` resolves the
    placeholders. Every suggestion kind is accepted by `Sketch::add_constraint` and keeps the sketch
    solvable (`suggestions_are_valid_constraints`).
  - Redundancy: `suppress_redundant` / `snap_candidates_checked` run `SolverBackend::check_constraint`
    on suggestions that name only existing entities (a placeholder cannot be redundant). `Redundant`
    (or invalid) clears the suggestion and keeps the position snap; `Conflicting` removes the
    candidate. Kept separate from `snap_candidates` because `check_constraint` is 0.3-0.5 ms.
- **Done-when evidence (this machine, loaded by other builds):**
  1. `tests/query.rs`: one test per `SnapKind` (endpoint/centre, midpoint of line, arc, elliptical arc,
     spline and conic, quadrant of circle, arc and ellipse, on-curve for line, ellipse, spline and
     conic, intersection line-line / line-circle / ellipse-spline, both alignments, perpendicular,
     tangent incl. numeric ellipse and spline roots checked against the defining equation) plus pick
     over all curve kinds. 17/17 pass; `cargo nextest run -p amg-sketch`: 493/493.
  2. `redundant_suggestions_are_suppressed_on_a_fully_constrained_rectangle` (fixed corner + two
     lengths, DOF 0): dragging a corner level with / above another corner yields the alignment with
     its suggestion cleared (position kept); a free point keeps it; coinciding with the fixed corner
     (contradicts the dimensions) drops the candidate; placeholder suggestions pass untouched.
  3. `cargo bench -p amg-sketch --bench query` (about 520 entities: rectangles, circles, arcs,
     ellipses, splines; 256 cursor positions, `from` set): `pick + snap_candidates` per query pair
     **3.8 us** with a held index, **4.0 us** through the cached free functions (budget 100 us). The
     test `timing_pick_and_snap_on_500_entities` asserts 0.1 ms only with `AMG_STRICT_TIMING=1`
     (1 ms otherwise); measured 4.4 us. `index_build` 0.68 ms (once per edit, not per hover);
     `suppress_redundant` 0.72 ms for a handful of candidates (job-side, outside the budget).
- **Deviations:** the fully-checked variant is a separate function instead of `snap_candidates`
  taking a solver (keeps the pure query inside 0.1 ms and the signature as in the spec).
  `SnapCandidate` gains `secondary: Option<ConstraintKind>` (an intersection lies on two curves).
  Splines and conics have no quadrant snaps.
- **Interface changes (additive, `amg-sketch` only):** new `amg_sketch::query` module; types
  `PickFilter::ALL`, `QueryIndex`, `SnapOptions`, `NEW_ENTITY`, `SnapCandidate::{secondary,
  constraints}`, functions `snap_candidates_with`, `suppress_redundant`, `snap_candidates_checked`.
  UI-09 should call `snap_candidates_with` with `moving` / `rubber_band` once it has created the
  geometry, and `suppress_redundant` on a job or after a short hover dwell.
- **Leftovers:** `index_build` 0.68 ms means a drag that changes geometry each frame rebuilds the
  index per frame (fine, below the 2 ms drag budget; an incremental update is possible); a uniform
  grid beyond ~5 000 entities; `check_constraint` per candidate (~0.3-0.5 ms, see SK-04 leftovers)
  limits how many candidates can be checked per hover.

### 2026-10-26 - SK-05 (drag solving, lane B)
- **Landed:** `NativeSolver::begin_drag` now returns `NativeDrag` (`src/solve/native/drag.rs`, replacing the
  interim point drag). Grabbable: point (target = start + cursor − grab, so a grab offset does not jump), line
  (both ends translate), circle rim (the radius follows `|cursor − centre|` + the grab offset), arc (the end
  point nearest the grab); other kinds give `NotApplicable`, unknown ids `UnknownEntity`. The equation system
  and structure are built once per session (the sketch's structure and constraint values must not change
  during a drag); only components containing a handle are re-solved, each as **one block** (the
  Dulmage-Mendelsohn split would freeze a handle sitting in a square block), warm-started from the sketch's
  current values; handles in no equation follow the cursor directly, fixed params stay put.
- **ADR-007 decision (near-singular drags): weighted minimum norm as the default frame, feasible SQP as
  fallback (`DragMode::Auto`).** Per frame: handles start at their targets with weight 1e4, damped min-norm
  GN (max 12 steps). The frame is redone by SQP from the previous (feasible) frame when it does not converge
  or moves any param of the touched components by more than 3x the cursor step (a branch jump; SK-13
  finding 4). SQP minimises `½‖handles − targets‖² + ½μ‖Δx‖²` (μ = 1e-4) s.t. `F = 0`: the KKT step reuses the
  min-norm Gram solve with the RHS `F − Js·gs`, followed by a min-norm restoration and step halving; a trial
  is accepted only if feasible, the objective drops and the restoration moved ≤ half the step
  (continuation: a restoration that jumps is a branch hop). `DragMode::{MinNorm, Sqp}` force either
  (`NativeSolver::with_drag_mode`). SQP is not the default because it costs 4-10x more per frame on
  well-conditioned drags (truss: 465 us vs 109 us p95 over the first 200 frames).
- **Done-when evidence (this machine, loaded; 1000 scripted frames each, `Auto`; tests in `tests/drag.rs`,
  bench `benches/drag.rs`, harness `corpus::drag`):**
  1. p95 per step: D4 0.4 us, D7 133 us, 200-entity chain 99-103 us (bench `sk05/p95/*/auto`: 0.41 us,
     119 us, 111 us); bound 2 ms (`timing_drag_p95`, strict with `AMG_STRICT_TIMING=1`). All 1000 frames
     converge on all three.
  2. Jitter (SK-13 metric) vs SK-13 baseline: D4 0 (baseline 0), D7 **0.67** (baseline 66.2 at 200 frames;
     the prototype's min-norm drag measures 315 on the same 1000-frame script), chain 1.31 (prototype 1.31).
  3. D7 chirality flips: **0** (`Auto` and `Sqp`); weighted min norm alone flips 123 times in 200 frames.
  4. Fully constrained dragged points stay put: every vertex of D1 (DOF 0) dragged 30 frames up to 15 mm
     away moves < 1e-8; a pinned triangle apex in a sketch with a free point does too.
  Also tested: line translate, line with fixed start + length, rim of free / fixed-centre / dimensioned
  circles, arc end and start slide on the circle, determinism (bit-identical), cancellation (sketch
  unchanged), finish report.
- **Deviations:** the 200-entity sketch is generated by `corpus::drag::truss_case` (name kept from a first
  truss attempt): a chain of 40 hinged rigid triangles, 201 entities, DOF 39. A strip truss with six flex
  hinges was dropped: it sat at dead-centre configurations where even the prototype's min norm did not
  converge. The D7 branch metric ignores frames with `|sin| < 1e-4` (SK-13: 1e-6): at the toggle the
  residual tolerance (1e-10) leaves `|sin|` up to ~1e-5 undetermined, so the sign there is noise.
  SQP does not detect a branch hop right at a fold (the branches coincide there); it relies on the
  continuation test, which holds on D7.
- **Interface changes (additive, `amg-sketch` only):** `solve::{DragMode, DragStats, NativeDrag}`,
  `NativeSolver::{drag, with_drag_mode}`, `corpus::drag` (fixtures + `run_script`), `[[bench]] drag`; the
  `DragSession` / `DragSpec` / `DragStep` signatures are unchanged. Crate-internal: `block::{min_norm_step,
  j_mul_csr, jt_mul_csr}` are `pub(crate)`.
- **Leftovers:** `finish` is a full `solve` (the caller builds `CommitDrag` from the parameter delta);
  ellipse/spline/polygon-rim drags; dragging a whole component with several simultaneous handles (multi
  select) maps onto `Translate` already but is untested; the jump ratio (3) and SQP limits (16 outer, 6
  halvings per frame) are tuned on D1/D4/D7/chain only; SQP restoration uses the whole-component block, so
  a > 1000-unknown component would exceed the 2 ms budget on fallback frames.

### 2026-10-27 - SK-12 (3D sketch, lane B)
- **Landed** (`src/sketch3d/{mod,residual}.rs`, `src/solve/native/generic.rs`, `tests/sketch3d.rs`,
  `tests/golden/sketch/sk12_polyline.json`; `lib.rs`: `pub mod sketch3d;` and a doc line):
  - `Sketch3d` (serde): free points, model vertices (fixed coordinates, optional `ExternalLinkId`,
    `move_model_vertex` for refresh), lines, clamped non-rational B-splines through point poles; fixed
    points via `set_fixed`. Constraints (`Constraint3`): coincident, point on line, point on spline,
    distance, length, angle `(0, π)`, parallel, perpendicular, equal length, along a model axis, line–spline
    end tangency. Each is a `system::Residual` (`Res3`) with an analytic Jacobian (checked against central
    differences); logical slots that share a parameter (lines sharing a point) are summed into one column.
    Angular rows are scaled by `L_c` (bounding-box diagonal, ≥ 1 mm). Point-on-line/spline and the
    parallel/tangent ratio use one auxiliary unknown each (3 full-rank rows instead of a rank-2 cross
    product, so the DM structure never sees a fake over-determined block); B-spline basis via
    `BSpline2::{find_span, basis_derivs}` (SK-08).
  - Solver reuse, no fork: `Structure::new` now delegates to `Structure::build(n, rev, sys, subst, ..)`,
    a sketch-free constructor taking the substitution callback; the status/rank part of `evaluate` is the
    shared `outcome`; `SubAnalysis::report_params` is the entity-agnostic per-entity status (the sketch
    `report` calls it); `RawSystem::with_fixes` is the sketch-free raw-row builder. `native::generic`
    (`Problem`, `NativeSolver::{solve_problem, analyze_problem}`, crate-internal) runs substitution →
    components → DM blocks → LM → rank test → SK-04 null-space DOF / per-entity status → circuits on any
    `SketchSystem`. 3D coincidence and axis constraints are substituted like 2D coincident / H / V (a point
    coincident with a model vertex becomes a constant; two different vertices on one point give a fixed join
    → `Inconsistent`).
- **Done-when evidence (2026-10-27, this machine, loaded):**
  1. `polyline_with_lengths_angles_and_model_vertices_solves`: a 5-segment spatial polyline between two model
     vertices, perturbed start (1–2.5 mm per coordinate), 5 lengths, 3 angles, a right angle, one segment
     along Z: `Converged`, max residual < 1e-9, ends bit-exact on the vertices, every dimension re-measured
     within 1e-9, DOF 1 (hand count: 12 unknowns, 11 independent equations; the chain swings about the
     V0–V1 chord), `analyze` agrees, no groups. Also: the solve follows a moved model vertex, golden
     coordinates (`polyline_golden`, 1e-9), 20 repeated solves bit-identical, cancel leaves the sketch
     unchanged, serde round trip.
  2. `dof_cases_match_hand_derived_values`: **11** cases, each with its hand derivation in a comment (free
     point 3; vertex + length 2; + axis 0; rigid triangle 6; rigid tetrahedron 6; two-bar pivot 3; point on a
     fixed line 1; point on a fixed spline 1; doubled axis constraint 1 + `ConvergedRedundant` + one Redundant
     group; perpendicular L about a vertex 3; spline tangent to a fixed line 7) plus selected per-entity
     `(state, free_dof)`; all match with the default solver, every block sparse (`with_dense_limit(0)`) and
     without the DM split (11 × 3), and `analyze` equals the solve's `PerEntity` report. Conflict test: one
     point coincident with two different model vertices → `Inconsistent`, one `Conflicting` group of both.
- **Deviations:** the 3D path has no witness tie-break or leave-one-out refinement (both re-solve a 2D
  `Sketch`): a satisfied circuit is always `Redundant` (never `DegenerateConfiguration`), conflicts are the
  unsatisfied circuits, and DOF at a singular configuration is the first-order count. No structure cache in
  the 3D path (rebuilt per call; fine at 3D-sketch sizes). No drag sessions, driven dimensions or
  `check_constraint` for 3D. No `amg-features` 3D sketch feature (not in the WP's Interfaces).
- **Interface changes (additive, `amg-sketch` only):** new public `sketch3d` module (Interfaces above).
  Crate-internal refactors listed under Landed; no public signature in `solve` changed. No new deps.
- **Leftovers:** a 3D sketch feature in `amg-features::sketch` (+ model-vertex link refresh via SK-09/BREP),
  3D witness/LOO diagnosis (generalise `analysis::witness` over a problem trait), structure cache keyed by a
  `Sketch3d` revision, 3D drag, splines through fit points, arcs/circles in 3D.

### 2026-11-08 - SK-23 added (coordinator, wave 9 merge review)
- MESH-14 found that `detect_profiles` takes 264 s on a closed loop of two cubic splines (the tilted ellipse section; its test is `#[ignore]`d in `amg-features::mesh::section_sketch`). New WP SK-23 (P1, lane B, deps SK-06, SK-08) owns the fix; the MESH-14 test is un-ignored there.

### 2026-11-08 - SK-23 implemented (spline profile detection performance; lane B)
- **Root cause (profiled with per-stage timers on 2-spline ellipses of 20/40/80 spans, release).** Almost all of the time went to `geom::spline_x::self_intersections`: it cut each spline into 12 parts per knot span and ran `spline_spline` on every pair of parts. That is O((12·spans)²) pairs, and every consecutive pair shares an end point, so their boxes always touch and the shared end was subdivided to the leaf floor, up to the 40 000-step budget per pair. It took 2.3 s / 9.2 s / 37 s per spline at 20/40/80 spans (the MESH-14 splines have 116 spans each, and detection runs it once per spline). Second: the overlap sampling in spline-vs-other `intersect` called the exact `closest` (every span × 96 samples) for each of 40·spans samples, which is quadratic in spans (0.17 s → 2.8 s). Third, after those fixes: per-span constant factors in `BSpline2::bbox` (≈400 derivative evaluations per span; called per source, per spline pair and per trimmed loop edge), `closest`, and `segment_area_moment` (three separate 5-panel × 12-node integrals). Arrangement building itself was never significant.
- **Landed (amg-sketch only).**
  - `self_intersections`: one Bézier subdivision of the curve against itself. A piece, or a pair of pieces sharing exactly one end, whose tangent cone (pole differences `P_j − P_i`, `j > i`; Floater's bound for positive-weight rational Béziers) fits in an open half-plane is monotone along some direction and is dropped at once. So the shared ends of consecutive pieces are recognised as joins without subdivision. Other pairs are box-pruned and subdivided; leaves are polished with LM clamped to the leaves' parameter ranges, and hits at a shared end (`end_start` / `start_end` flags, which also cover the seam of a closed curve and closed curves of one or two pieces) are dropped. The undetected-loop limit is now "smaller than the subdivision floor (1e-3 of the box diagonal)" instead of "shorter than 1/12 span".
  - `intersect` with a spline: overlap samples outside every (lin-expanded) Bézier-piece box of the other curve skip the exact `closest`. `spline_spline` only seeds piece pairs whose boxes meet.
  - `BSpline2::bbox` and `monotone_y` search for extrema only on pieces not monotone in that axis (pole-difference sign test). `closest` visits spans nearest-control-box-first and stops when the box distance exceeds the best point found. `segment_area_moment` evaluates its three integrands in one pass (`ellipse::integrate3`), with one 12-point GL panel per span for polynomial splines of degree ≤ 8 (exact: the integrand degree is ≤ 3p − 1 ≤ 23); rational splines keep `2 + p` panels.
- **Evidence.** Done-when 1: `tilted_ellipse_closes_into_one_profile` is un-ignored and passes (the whole test, including meshing, section and fit, takes 76 ms in the dev profile; detection alone took 10.4 ms there instead of 264 s). `cargo nextest run -p amg-features` gives 34/34. amg-sketch mirror (`tests/spline_profiles.rs`, ellipse 16 × 8 as two cubic fit splines of 116 spans): `timing_two_spline_ellipse` takes 10.2 ms with `AMG_STRICT_TIMING=1` (bound 50 ms); criterion `profiles/spline_ellipse` takes **7.10 ms**. Done-when 2: criterion `profiles/spline_loop_100` (closed wavy loop of 100 cubic fit splines) takes **16.10 ms** [16.01, 16.22] (budget 100 ms); `timing_hundred_spline_loop` takes 20.6 ms strict. The SK-06 benches are unchanged (`profiles/500` 1.08 ms, `profiles/5000` 16.5 ms). Done-when 3: all 527 amg-sketch tests pass, including the SK-06 golden fixtures, the SK-08 spline profile/intersection/self-intersection tests and the SK-22 ellipse tests. New tests: ellipse joins in both directions (2 edges, area within 1e-6), 100-spline loop (1 profile, 100 edges, no issues), self-intersections against a polyline oracle (3-loop cycloid, closed degree-1 pentagram with 5 crossings, closed circle and teardrop with 0, and 200 random control/rational splines of degree 1–5), and pruned `bbox`/`closest` against 20 000-sample dense sampling.
- **Deviations.** None to the public API. `BSpline2::self_intersections`' doc now states the new detection limit.
- **Interface changes.** None to shared crates. In lane C's `amg-features`, only the `#[ignore]` attribute on `mesh::section_sketch::tests::tilted_ellipse_closes_into_one_profile` was removed, as the WP asked. The doc comment above it ("very slow … hence ignored") is now stale; lane C can drop it.
- **Leftovers.** `BSpline2::length` still uses `2 + p` GL panels of `|C'|` per span (≈10 % of the remaining time). Spline vs line/arc `roots` still sample 96 points per span (linear, not on this path).

### 2026-11-26 - SK-10 Done-when 2 met by SOL-02 (lane A)
- `crates/amg-features/tests/solid_extrude_sol02.rs` (`occt::dw4_text_agb_extrudes_to_three_solids_with_four_holes`): "AgB" (Noto Sans Regular subset, 10 mm cap height) as a `TextBlock` in a `SketchFeature` on XY; the 3 `regions().solid` profiles extruded 2 mm with `solid.extrude` give 3 BRepCheck-valid solids with 4 holes in total (inner wires of the bottom caps: A 1, g 1, B 2) and a total volume of 2 × the net profile area within 1e-6 relative. Goldens `tests/golden/solid/sol02_text_agb_0..2.toml`.
- The SK-10 row can move to Done once the coordinator accepts SOL-02; no amg-sketch change was needed.

### 2026-11-26 - SK-09 (projected geometry, lane B)
- **Landed.**
  - `amg-sketch`: `project::ProjectedGeom` (serde plain data: point, line, circle, arc, ellipse (arc), B-spline) and
    `Sketch::{add_projected, refresh_projected, release_projected}`. Projected entities and their child points have
    `EntityOrigin::Projected(link)` and locked params. A refresh keeps every id, is all-or-nothing and writes only changed
    values; arcs are stored CCW, an ellipse stays on the axis frame nearest its present one (no jump of the major point when
    the kernel flips or swaps the axes). `solve::build_system` skips the internal equations of a projected arc or elliptical
    arc whose params are all fixed (they made every such sketch `ConvergedRedundant`).
  - `amg-features::sketch`: new `project.rs`; `compute` resolves the plane, refreshes every `ProjectionLink`, then solves.
    A link that fails gives one `Warning` (message, `ErrorCause::Resolve` when naming failed, the source and the link's
    entities highlighted) and keeps the stored geometry; DOC-06 resolution warnings are added by the engine. A failed solve
    keeps the stored user geometry with the refreshed projections.
  - API: `project_reference(design, before, sketch, plane, source, mode) -> Result<Vec<ProjectedGeom>, ProjectionError>`
    (tools); `SketchEdit::{AddProjection { source, mode, geometry }, RemoveProjection(link), SetProjected { entity,
    geometry }}`; `commit_solved` also stores refreshed projections (knots of refreshed splines through `SetProjected`).
    `AddProjection` gives a topological source the next free selection `key` of the feature (naming note §5.1).
- **Modes and sources.** `Project`: B-rep edge, face (all its edges), vertex, earlier sketch curve/point, construction
  point. `Include`: the same, refused unless the source lies in the plane. `Intersect`: the points of an edge or sketch
  curve (also a point or vertex on the plane, a construction axis). `IntersectionCurve`: a face or a body cut by the plane.
  `InContext` references go through the occurrence transform. Sketch lines and points need no geometry kernel.
- **Matching.** `ProjectionLink::entities` is one entity per piece, in order: face edges sorted by persistent edge name,
  section curves by face name then position. A removed entity keeps its slot (so the others still match); a link with no
  entity left is dropped with its orphaned points (a point still used elsewhere becomes unlocked user geometry). Recompute
  never adds or removes entities: a changed piece count or curve kind is a "changed shape" warning.
- **Done-when.** 1: goldens `tests/golden/sketch/sk09_{box,cylinder,plate_section}.json`, tests `occt::dw1_golden_*`
  (box: projected and included edges, 4 states over height and width; cylinder: projected rim circle and the two section
  lines of the side face, 3 states over height and radius; plate with a hole: 8 section lines of the body, 4 states over
  thickness, hole radius and width), each with analytic checks to 1e-6 and constrained user geometry following. 2: `dw2_*`
  tests (deleted source curve, suppressed and deleted source sketch/extrude, edge removed by an inserted cut): `Warning`,
  entity ids and geometry kept, downstream features compute, the sketch stays editable, saves and loads.
- **Gates.** `cargo fmt --all --check`; clippy `-D warnings` on `amg-sketch`, `amg-features` (default also `amg-doc`),
  default and with `occt`; `cargo nextest run -p amg-sketch -p amg-features -p amg-doc`: 1066 pass (3 skipped) in the
  default build, 1146 pass (3 skipped) with `amg-features/occt`.
- **Deviations.**
  - `ProjectionMode` meanings follow the SK-19 doc comments (`Include` = in-plane geometry of a 2D sketch).
  - "Keep their last geometry" means the geometry stored in the feature, as for a failed solve (SK-19): recompute is pure,
    so the application keeps it current with `commit_solved` after a recompute (without that, the geometry is that of the
    last stored edit).
- **Left over.**
  - UI-17: build per-pick `AddProjection` edits with `project_reference`; commit `commit_solved` after upstream edits (the
    sketch session's working copy otherwise keeps the old projected values); offer "re-project" on a changed-shape
    warning; no "break link" edit yet.
  - A dimension without a side (`Length`, `Distance` point-point) on geometry hanging from a projection can solve mirrored
    when the source jumps far past the stored warm start; signed dimensions (horizontal/vertical distance, point-line) keep
    their side. Committing solved values after each recompute narrows this.
  - Sketch planes on planar faces (`PlaneInput::Ref(Topo)`, SK-19 leftover) are still refused; CON-03
    `resolve_plane_input` can now provide them. Projecting a whole body (silhouette) needs S04 R-S04-4; mesh bodies and
    face groups are not sources. An `InContext` source whose occurrence is deleted behaves as for every other feature.
  - 3D sketch model-vertex links (SK-12 leftover) are not covered.
- **Interface changes.** `amg-doc` (additive, S01 2026-11-26): `Feature::input_is_optional`. No change to `amg-brep`.

### 2026-11-28 - sketch planes on planar faces (lane E for S01 DOC-13; additive, approved by the coordinator)
- **What.** `SketchFeature::resolve_plane` (`amg-features/src/sketch/mod.rs`) now resolves
  `PlaneInput::Ref(EntityRef::Topo(..))` (a planar face, or a face group) through CON-03
  `construct::resolve::resolve_plane_input`, so the face reference goes through DOC-06 naming and
  its `ResolutionRecord` is the sketch's record 0. This closes the SK-19 leftover ("sketch planes
  on planar faces are still refused") noted in the SK-09 entry above. Before, such a sketch failed
  with "sketching on a planar face needs the B-rep kernel".
- **Frame.** The S03 planar-face frame rule (naming note §11.2, request §12): the face plane's
  outward normal; origin at the projection of the world origin; x along the projection of world
  X (world Y, then Z, if X is normal to the face). It depends only on the plane, not on the OCCT
  surface parametrisation, so a face moved along its normal keeps the sketch's in-plane
  coordinates (TNP-15). Private helper `face_frame`, unit test
  `sketch::tests::face_frame_projects_the_world_origin_and_world_x`.
- **Why.** Five DOC-13 corpus cases (TNP-14/15/20/29/30) sketch on a face; all five pass on S04
  features.
- **Interface change.** None in signatures: `PlaneInput::Ref(Topo)` was already accepted by the
  type and is now resolved. Behaviour change only for documents that held such a sketch (they
  failed before).
- **Left for lane B.** Construction-plane refs keep the construction's own frame (unchanged);
  a UI to pick the sketch face (UI-17) and a sketch-on-face test in `tests/sketch.rs` are lane B's.

### 2026-11-30: UI-26 (lane D, S11) - additive change
- `amg_ui::sketch` (lane D UX): the modify tools' counts use `widgets::NumberField` and their sizes declare drag limits; polygon sides too; the dimension editor drags its focused field (`scrub_while_focused`) and commits on release. Typed values behave as before.

### 2026-11-30 - SK-24 (pick priority, lane B)
- **Landed** (`src/query/{mod,index}.rs`, `tests/query.rs`): `pick` orders hits by
  `distance + rank * band` (points rank 0, curves rank 1; quantised to 1e-9 mm, then rank, then id),
  with `band = PICK_PRIORITY_FRACTION * radius`, fraction 0.15 (0.9 pt at the UI's 6 pt radius, so
  the same on screen at every zoom and scale). A point therefore comes first unless a curve is nearer
  by more than the band; the band edge is inclusive. This is a total order, unlike comparing pairs
  "within tolerance". An infinite radius gets no band. `PickHit::distance` stays the true distance,
  so hits are no longer necessarily ascending in it (callers take the first hit; none relied on it).
  The fraction is below 0.2 so the existing ordering test holds unchanged.
- **Behaviour change:** within 0.9 pt of an end point a click on the curve now picks the point, in
  every tool that takes the first hit (select, constrain, dimension, modify). Further along it picks
  the curve as before. Curve-only filters are unaffected.
- **Done-when evidence:**
  1. `pick_on_a_rectangle_corner_selects_the_point`: 12 rotations x 3 origins x 3 sizes (one with
     negative height) x 1x/2x x 4 corners x 58 clicks (exact, `f32` screen round trip, along both
     sides and 16 directions up to 0.99 band) = 50 112 picks, all the corner point. With the fraction
     set to 0 it fails on the first corner (click 1e-5 mm along a side returns the side).
     `pick_prefers_a_point_only_within_the_priority_band` covers both sides of the band edge.
  2. `CORNER` removed from `amg-ui/tests/sketch_modify.rs`; the fillet and chamfer tests click
     `pt(0.0, 0.0)` and pass.
  3. Existing pick tests unchanged and passing; `cargo nextest run -p amg-sketch -p amg-ui`
     1045/1045 (2 skipped). `pick + snap` 4.3 us held / 4.5 us cached (budget 100 us).
- **Interface changes:** additive `amg_sketch::query::PICK_PRIORITY_FRACTION`; `pick` ordering as
  above. Outside lane B only the lane D test file `amg-ui/tests/sketch_modify.rs` (workaround revert).
