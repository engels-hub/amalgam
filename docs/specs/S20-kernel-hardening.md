# S20 — Kernel hardening (fillet & loft robustness, Rust rewrites)

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 (failure capture) / P1 (`amg-nurbs`, fillet + loft hardening, robustness framework) / P3 (Rust rewrites, last phase) |
| **Crates** | `amg-nurbs` (all of it; ADR-013); in `amg-brep` (shared with S02) the modules `amg_brep::capture`, `amg_brep::robust::{fillet, loft, corpus}` and `amg_brep::nurbs_conv`, plus their `amg-occt-sys` shims; `testdata/kernel/`, `tests/golden/kernel/` |
| **Lane** | A |
| **Depends on** | S00 (FND-03 core types, FND-04 jobs, FND-06 testkit/testdata, FND-07 diag); S02 (BREP-02/03/04/05/06/09/10/12/15; requests R1–R17 in §Interfaces); S04 (SOL-01, SOL-05 consume `robust::fillet`; SOL-11 consumes `robust::loft`); S03 (SK-06 profiles feed loft sections) |
| **Parity** | Fillet and loft must be **more reliable than Fusion's** (parity rows "Fillet …" and "Revolve, sweep, loft"). Loft instability was a specific pain point for the owner |
| **Design notes** | [`docs/notes/nurbs-library.md`](../notes/nurbs-library.md) (`amg-nurbs`: build vs reuse, algorithms, accuracy contract); [`docs/notes/kernel-robustness.md`](../notes/kernel-robustness.md) (failure capture, robustness framework, fillet/loft strategy chains, corpora, harness); `docs/notes/kernel-metrics.md` (written by KH-02/KH-05) |

## Summary
OCCT's weakest operations for our use are **fillets** (legacy `ChFi3d`, built on the old
`TopOpeBRep` boolean structures) and **lofts** (`BRepOffsetAPI_ThruSections`, with fragile
section compatibility and no real rails or end conditions). This spec makes both measurably
robust, driven by failure corpora and success-rate metrics, in three stages:

1. **Now (Phases 1–3):**
   - capture every kernel failure and make it replayable;
   - a shared robustness framework (validation gate, tolerance escalation, healing, retry
     policies);
   - smarter strategies around OCCT fillets, and a fast-path fillet for analytic edges on
     the modern booleans;
   - our own loft section preprocessing and surface construction in pure Rust (`amg-nurbs`).
2. **Ongoing:** report or patch isolated bugs upstream in OCCT.
3. **Last (Phase 7, after all other parity work):** a Rust rewrite of the fillet engine, then
   progressive replacement of other OCCT operations where the corpora show it pays off.

## Scope
**In:**
- `amg-nurbs`, pure Rust with no OCCT: curves/surfaces, evaluation, knot ops, analytic
  conversions, fitting, compatibility, skinning with end conditions, Gordon surfaces,
  rotation-minimising frames, continuity checks.
- `amg_brep::capture`: failure dumps, write-ahead mode, replay, promote-to-corpus.
- `amg_brep::robust`:
  - `RetryPolicy`, validation gate, fuzzy-tolerance escalation, healing levels;
  - the fillet strategy chain, diagnostics, analytic fast path and corner patches;
  - the loft pipeline (preprocessing, builder, rails/centerline, fallback chain, diagnostics);
  - the corpus generators and harness.
- `amg_brep::nurbs_conv`: `amg-nurbs` ↔ OCCT `Geom_BSpline*` conversion and faces from
  NURBS surfaces.
- Kernel corpora and the regression baseline; upstream OCCT reports.

**Out:**
- The `BrepKernel` trait, shape handles, raw OCCT ops (`ThruSections`, `MakeFillet`, booleans,
  sewing, ShapeFix, `.brep` I/O) → S02. S20 only *requests* what it needs (§Interfaces).
- The Fillet/Loft features, their dialogs and the preview rendering of S20 diagnostics →
  S04 (SOL-05, SOL-11) on the S11 dialog framework.
- The CLI binary → lane E. S20 provides library entry points plus `amg-brep` examples, and
  requests thin `amg-cli kernel …` subcommands.
- Sketch splines (`amg_sketch::BSpline2`, S03 SK-08) stay in `amg-sketch`, because the
  layering rule doesn't allow `amg-sketch` → `amg-nurbs` (see report/Open question 4).

## Design
Full detail is in the two design notes. This section records the decisions.

### 1. `amg-nurbs` is built, not reused (KH-07, KH-12..KH-15)
On 2026-10-20 the candidates on crates.io were:
- `curvo` 0.3.3, MIT, very active;
- `truck-geometry` 0.5.0, Apache-2.0, last release 2024-09;
- `monstertruck-geometry` 0.4.1, Apache-2.0;
- `brepkit-math` 4.2.2, AGPL-3.0.

None provides approximate section compatibility, end-conditioned skinning or a correct Gordon
surface:
- curvo's loft is an exact knot union.
- monstertruck's Gordon assumes uniform intersection parameters and a degree-1 tensor term.
- curvo uses `anyhow` and nalgebra in its public API, and truck/monstertruck use cgmath. Both
  clash with workspace conventions (ADR-006, `thiserror`).

So `amg-nurbs` follows *The NURBS Book* (Piegl & Tiller) directly on `amg_core` glam f64
types. curvo is a pinned **dev-dependency oracle**, and OCCT is the oracle inside `amg-brep`
tests. Evidence table: nurbs note §2.

Data model and algorithms are in nurbs note §3–§7:
- clamped NURBS with separate weights (a 1:1 copy to OCCT);
- P&T A2.1–A5.10 for evaluation and knot ops;
- §9 for fitting, §10.3 for skinning;
- Piegl & Tiller 2002 for approximate compatibility;
- Gordon after TiGL / Siggel 2019;
- double-reflection rotation-minimising frames.

The accuracy contract is nurbs note §8 and is repeated in the WP Done-when cells below.

### 2. Failure capture (KH-01)
`RecordingKernel<K: BrepKernel>` forwards every call. On `Err`, or on a result rejected by
the validation gate, it writes a dump to `%LOCALAPPDATA%\Amalgam\kernel-failures\`:
`manifest.json` + `inputs/*.brep`. The manifest holds the op as serde `KernelOp`, versions,
tolerance, error class, the attempts log and a dedup hash.
- **Modes:** `OnFailure` is the owner default and costs nothing on success. `WriteAhead`
  (debug) also catches hard crashes and hangs.
- **Replay:** `capture::replay` re-runs a dump and classifies it as `Reproduced`,
  `DifferentFailure` or `NowSucceeds`.
- `amg-cli kernel replay|promote|harness` are thin wrappers (lane E). Until those exist they
  ship as `amg-brep` examples.
- Format, dedup, retention and index-stability rules: robustness note §1.

### 3. Robustness framework (KH-17)
Rules (robustness note §2):
1. **Valid or loud.** Every strategy result passes a validation gate: BRepCheck,
   closed/positive-volume solid, `max_tolerance ≤ cap`, op-specific volume bounds and an
   optional self-interference check.
2. **Deterministic chains.** Fixed order and fixed parameters. Deadlines abort the chain
   (`Timeout`) instead of falling through, so machine speed never changes the geometry.
3. Healing (`ShapeFix_Shape`, `ShapeUpgrade_UnifySameDomain`, re-sewing) runs only on copies,
   after the direct attempt failed. Its history is composed so naming still resolves.
4. **Tolerance escalation for booleans:** exact, then fuzzy `1e-5 → 1e-4 → 1e-3 mm`
   (provisional; capped at `min(tol_cap, 1e-3 × smallest input edge)`), with OCCT
   non-destructive mode and gluing for coincident faces. Any rung above 1e-5 mm adds a health
   warning.
5. **Policy presets:**
   - `interactive()` (preview);
   - `recompute()` (default);
   - `exhaustive()` (harness / "try harder");
   - `exact_only()` (scripts).

   `POLICY_VERSION` goes into `amg_brep::kernel_version()`, so a policy change invalidates
   S01 caches.

### 4. Fillet hardening (KH-03, KH-04, KH-19)
- **Strategy wrapper (KH-03).** Before reporting failure, try in this order:
  1. direct;
  2. `ChFi3d` shape variants and approximation parameters;
  3. unify same-domain faces;
  4. light heal;
  5. regroup edges by tangent chain (longest first);
  6. regroup by radius (largest first);
  7. per-edge sequential fillets;
  8. isolate the failing edge(s).

  Isolation uses OCCT's faulty-contour report first, then delta debugging (ddmin). It
  reports the edge, the reason class and the **max workable radius** (12-step bisection,
  checked so that `r̂` succeeds and `1.02·r̂` fails).
- **Analytic fast path (KH-04).** Constant-radius fillets between plane, cylinder and cone
  faces:
  1. Build the exact blend surface (cylinder, torus or cone, or a swept circle along an
     analytic spine).
  2. Trim it and merge it with the modern General Fuse booleans and the fuzzy ladder.

  It runs only after the direct `ChFi3d` attempt fails or is refused, before the rest of the
  strategy chain (owner 2026-11-29, QUESTIONS #105); cases it doesn't cover go on with the
  chain.
- **Corner patches (KH-19).** At 3-edge vertices: setback the blends, then fill the hole with
  a G1 patch, either OCCT `GeomPlate` or our own N-sided patch (Open question 2).

### 5. Loft hardening (owner priority; KH-06, KH-08, KH-18)
Loft failures mostly come from *section preparation*, not from the surface math, so we own both
(robustness note §4).
1. **Section preprocessing (KH-06, pure Rust on `amg-nurbs` chains):**
   - closed/open validation with clear errors;
   - consistent orientation;
   - merge tangent edge chains into single curves;
   - start-vertex alignment minimising total twist (cyclic shift + direction);
   - **edge-count matching** by splitting at arc-length-proportional points instead of
     OCCT's ad-hoc splitting;
   - point sections (apex) at start/end;
   - **user point mapping** as hard split points;
   - twist and crossing warnings.
2. **Surface construction (`amg-nurbs`):**
   - Sections become compatible exactly when the knot union stays small. Otherwise they are
     **approximated onto a shared knot vector** within `fit_tol = 1e-5 mm`, with ≤ 200 poles.
   - Skinning (P&T §10.3) builds **one patch per matched segment index**, with one global
     v-parametrisation (centripetal), so neighbouring patches share bit-identical boundaries.
   - **End conditions:** free, direction, tangent (G1), smooth (G2), point tangent, each with
     a weight. G1/G2 targets come from adjacent faces through the `CrossBoundaryField` trait.
   - **Rails:** Gordon surfaces per patch between split lines (KH-18).
   - **Centerline:** rotation-minimising frames plus intermediate sections (KH-18).
3. **Topology (KH-08):**
   - Patches become `Geom_BSplineSurface` faces (KH-16).
   - Caps are planar faces from boundary iso-curves when the sections are planar, otherwise
     the section face or a filling face.
   - OCCT sewing, solid creation and the validation gate.
4. **Fallback chain:**
   1. own builder;
   2. OCCT `ThruSections` on the *preprocessed* wires;
   3. OCCT `MakePipeShell` with multiple sections;
   4. for rails, OCCT `GeomFill_Gordon` if the OCCT pin is ≥ 8.0.0p1 (R15).

   The feature records which engine succeeded. Preprocessing errors are reported directly and
   don't fall through.
5. **Diagnostics for the dialog:** correspondence lines, twist warning, offending section,
   engine used, max section deviation and self-interference points (`LoftDiagnostics`;
   rendered by SOL-11).

### 6. Corpora, harness and metrics (KH-02, KH-05)
Robustness note §5–§6.
- **Committed cases:** handmade cases plus deterministic synthetic generators (seed lists,
  not files), with **exact volume oracles** where geometry allows:
  - fillets on vertical edges of extruded polygons;
  - translated or similar ruled lofts;
  - TiGL curve networks (Apache-2.0).
- **External cases:** owner and harvested cases live under `$AMG_TESTDATA_DIR/kernel/…`
  (QUESTIONS #7, #9, and the #19 licence rule).
- **Harness:** process-isolated, so an OCCT access violation counts as a `Crash`.
- **Metrics:** success rate, clean-failure rate, invalid-Ok count, crashes, volume deviation
  and p50/p95 time per strategy and tag. They are recorded in `docs/notes/kernel-metrics.md`.
- **Regression gate:** `tests/golden/kernel/*-baseline.toml` lists the passing case ids. The
  CI `golden` job runs a ~40-case smoke subset and fails on any regression. Every hardening WP
  shows its before/after table.

### 7. Rust rewrite (Phase 7 — only after everything else in the roadmap)
- **Fillet engine in Rust** on top of `amg-nurbs`: rolling-ball spine computation, blend
  surfaces (constant, variable, chord), vertex blends, trimming (our own or OCCT intersection
  routines), and topology rebuild. To ship, it must beat KH-03 + KH-04 + KH-19 on the fillet
  corpus.
- **G2 (curvature-continuous) fillets** (owner, QUESTIONS #55, 2026-11-09): needed, and OCCT
  cannot build them, so they are part of this engine: a G2 blend profile (e.g. a curvature-
  continuous cubic/quintic or conic-blend cross-section) on constant and variable radius edges
  and at tangent-chain ends, exposed as a continuity option (G1 default, G2) on `solid.fillet`
  (S04 SOL-05 ships G1 only and S04 adds the dialog option when KH-10 lands). Verified by
  curvature-comb sampling across the blend boundary.
- **Progressive kernel replacement:** the corpora decide which further OCCT operations
  (booleans, shell/offset, surface–surface intersection) are worth replacing with Rust behind
  `BrepKernel`. A full Rust kernel, possibly building on or contributing to `truck` /
  `monstertruck`, is a long-term option.
- KH-10 and KH-11 are placeholders. They are refined into 1–3-day WPs before Phase 7 starts;
  the G2 blend profile is one of KH-10's WPs.

## Interfaces
All signatures are public API that other crates rely on. Bodies are omitted. Both crates set
`#![warn(missing_docs)]`.

### `amg-nurbs` (depends on `amg-core` only; `nalgebra`, `smallvec`, `serde`, `thiserror` internal/public as noted)
```rust
use amg_core::{Aabb3, Cancelled, Dir3, Plane, Point2, Point3, Tolerance, Transform, Vec3, Line3};

pub const MAX_DEGREE: usize = 25; // = Geom_BSplineCurve::MaxDegree()

// ---- control-point space ---------------------------------------------------------------
/// Sealed: implemented for Point2 and Point3 only.
pub trait CtrlPt: Copy + std::fmt::Debug + PartialEq + Send + Sync + 'static
    + std::ops::Add<Output = Self> + std::ops::Sub<Output = Self> + std::ops::Mul<f64, Output = Self>
    + serde::Serialize + serde::de::DeserializeOwned + sealed::Sealed
{
    const DIM: usize;
    fn zero() -> Self;
    fn dot(self, o: Self) -> f64;
    fn length(self) -> f64;
}

// ---- knots ------------------------------------------------------------------------------
/// Validated, finite, non-decreasing knot vector.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "Vec<f64>", into = "Vec<f64>")]
pub struct KnotVector(Vec<f64>);
impl KnotVector {
    pub fn new(knots: Vec<f64>) -> Result<KnotVector, NurbsError>;
    pub fn bezier(degree: usize) -> KnotVector;                         // [0;p+1] ++ [1;p+1]
    pub fn clamped_uniform(degree: usize, n_poles: usize) -> Result<KnotVector, NurbsError>;
    pub fn from_knots_mults(knots: &[f64], mults: &[usize]) -> Result<KnotVector, NurbsError>;
    /// Distinct knots + multiplicities (OCCT form); knots closer than `tol` merge.
    pub fn to_knots_mults(&self, tol: f64) -> (Vec<f64>, Vec<usize>);
    pub fn as_slice(&self) -> &[f64];
    pub fn len(&self) -> usize;
    pub fn domain(&self, degree: usize) -> (f64, f64);
    /// A2.1; `u == u_max` maps to the last non-empty span.
    pub fn find_span(&self, degree: usize, n_poles: usize, u: f64) -> usize;
    pub fn multiplicity(&self, u: f64, tol: f64) -> usize;
    pub fn is_clamped(&self, degree: usize) -> bool;
    pub fn reparametrized(&self, range: (f64, f64)) -> KnotVector;     // affine map
    /// Merge keeping the max multiplicity of each knot (`tol` on the knot values).
    pub fn union(&self, other: &KnotVector, tol: f64) -> KnotVector;
    /// Knots that must be inserted into `self` to obtain `target` (target ⊇ self).
    pub fn missing_from(&self, target: &KnotVector, tol: f64) -> Vec<f64>;
    pub fn greville(&self, degree: usize) -> Vec<f64>;
}
pub mod basis {
    /// A2.2: the `degree + 1` non-zero basis values at `u` in span `span`.
    pub fn basis_funs(knots: &[f64], span: usize, u: f64, degree: usize, out: &mut [f64]);
    /// A2.3: derivatives up to `n`; `out[k][j]` = k-th derivative of N_{span-p+j}.
    pub fn ders_basis_funs(knots: &[f64], span: usize, u: f64, degree: usize, n: usize,
                           out: &mut [[f64; MAX_DEGREE + 1]]);
}

// ---- curves -----------------------------------------------------------------------------
/// Clamped B-spline/NURBS curve. Invariants: 1 <= degree <= MAX_DEGREE,
/// knots.len() == poles.len() + degree + 1, clamped, weights (if any) > 0 and same length.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NurbsCurve<P: CtrlPt = Point3> { /* degree, knots, poles: Vec<P>, weights: Option<Vec<f64>> */ }
pub type NurbsCurve2 = NurbsCurve<Point2>;
pub type NurbsCurve3 = NurbsCurve<Point3>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint<P> { pub t: f64, pub point: P, pub distance: f64 }
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub enum Continuity { C0, G1, C1, G2, C2, Cn }

impl<P: CtrlPt> NurbsCurve<P> {
    pub fn new(degree: usize, knots: KnotVector, poles: Vec<P>, weights: Option<Vec<f64>>)
        -> Result<Self, NurbsError>;
    pub fn degree(&self) -> usize;
    pub fn knots(&self) -> &KnotVector;
    pub fn poles(&self) -> &[P];
    pub fn weights(&self) -> Option<&[f64]>;
    pub fn is_rational(&self) -> bool;      // false if all weights equal
    pub fn domain(&self) -> (f64, f64);
    pub fn eval(&self, t: f64) -> P;                                   // A4.1 / A4.2
    /// `[C, C', …, C^(n)]`, rational-correct (A4.2); n <= 4.
    pub fn derivs(&self, t: f64, n: usize) -> smallvec::SmallVec<[P; 5]>;
    pub fn start(&self) -> P;
    pub fn end(&self) -> P;
    pub fn is_closed(&self, tol: &Tolerance) -> bool;
    pub fn reversed(&self) -> Self;
    pub fn reparametrized(&self, range: (f64, f64)) -> Self;
    pub fn insert_knot(&self, t: f64, times: usize) -> Result<Self, NurbsError>;   // A5.1
    pub fn refine_knots(&self, ts: &[f64]) -> Result<Self, NurbsError>;            // A5.4
    /// A5.8; removes up to `times` copies keeping deviation <= tol; returns copies removed.
    pub fn remove_knot(&self, t: f64, times: usize, tol: f64) -> (Self, usize);
    pub fn elevate_degree(&self, by: usize) -> Result<Self, NurbsError>;          // A5.9
    pub fn split(&self, t: f64) -> Result<(Self, Self), NurbsError>;
    pub fn segment(&self, t0: f64, t1: f64) -> Result<Self, NurbsError>;
    /// G0 join (end of self == start of other within tol); knots concatenated.
    pub fn join(&self, other: &Self, tol: &Tolerance) -> Result<Self, NurbsError>;
    pub fn bezier_segments(&self) -> Vec<Self>;                                    // A5.6
    pub fn continuity_at(&self, t: f64, tol: &Tolerance) -> Continuity;
    pub fn arc_length(&self, range: Option<(f64, f64)>, tol: f64) -> f64;
    pub fn param_at_length(&self, s: f64, tol: f64) -> f64;
    pub fn closest_point(&self, p: P, tol: &Tolerance) -> CurvePoint<P>;
}
impl NurbsCurve3 {
    pub fn transformed(&self, t: &Transform) -> Self;
    pub fn bbox(&self) -> Aabb3;                        // control-hull bound (conservative)
    pub fn curvature(&self, t: f64) -> f64;
    pub fn torsion(&self, t: f64) -> f64;
    /// Some(plane) if all poles lie within `tol` of one plane.
    pub fn planarity(&self, tol: &Tolerance) -> Option<Plane>;
}

// ---- surfaces ---------------------------------------------------------------------------
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum UV { U, V }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Side { UMin, UMax, VMin, VMax }
/// Row-major grid: `get(i, j)` with i along u (0..nu), j along v (0..nv).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grid<T> { /* nu, nv, data: Vec<T> */ }
impl<T: Copy> Grid<T> {
    pub fn new(nu: usize, nv: usize, data: Vec<T>) -> Result<Self, NurbsError>;
    pub fn nu(&self) -> usize; pub fn nv(&self) -> usize;
    pub fn get(&self, i: usize, j: usize) -> T;
    pub fn row(&self, i: usize) -> &[T];        // fixed i, all j
    pub fn column(&self, j: usize) -> Vec<T>;   // fixed j, all i
    pub fn as_slice(&self) -> &[T];
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NurbsSurface<P: CtrlPt = Point3> { /* degree: [usize;2], knots: [KnotVector;2], poles: Grid<P>, weights: Option<Grid<f64>> */ }
pub type NurbsSurface3 = NurbsSurface<Point3>;
/// `d[k][l]` = ∂^{k+l} S / ∂u^k ∂v^l, k + l <= order.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceDerivs { pub d: [[Vec3; 3]; 3], pub order: usize }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePoint { pub u: f64, pub v: f64, pub point: Point3, pub distance: f64 }

impl NurbsSurface3 {
    pub fn new(degree: [usize; 2], knots: [KnotVector; 2], poles: Grid<Point3>,
               weights: Option<Grid<f64>>) -> Result<Self, NurbsError>;
    pub fn degree(&self, d: UV) -> usize;
    pub fn knots(&self, d: UV) -> &KnotVector;
    pub fn poles(&self) -> &Grid<Point3>;
    pub fn weights(&self) -> Option<&Grid<f64>>;
    pub fn domain(&self) -> [(f64, f64); 2];
    pub fn eval(&self, u: f64, v: f64) -> Point3;                       // A4.3
    pub fn derivs(&self, u: f64, v: f64, order: usize) -> SurfaceDerivs; // A3.6 / A4.4, order <= 2
    pub fn normal(&self, u: f64, v: f64, tol: &Tolerance) -> Option<Dir3>;
    pub fn iso_curve(&self, d: UV, t: f64) -> NurbsCurve3;
    pub fn boundary(&self, side: Side) -> NurbsCurve3;
    pub fn insert_knot(&self, d: UV, t: f64, times: usize) -> Result<Self, NurbsError>;
    pub fn refine_knots(&self, d: UV, ts: &[f64]) -> Result<Self, NurbsError>;
    pub fn elevate_degree(&self, d: UV, by: usize) -> Result<Self, NurbsError>;
    pub fn split(&self, d: UV, t: f64) -> Result<(Self, Self), NurbsError>;
    /// A5.7 per direction (KH-12): one Bézier strip per non-empty span of `d`.
    pub fn bezier_strips(&self, d: UV) -> Vec<Self>;
    pub fn reversed(&self, d: UV) -> Self;
    pub fn transposed(&self) -> Self;
    pub fn transformed(&self, t: &Transform) -> Self;
    pub fn bbox(&self) -> Aabb3;
    pub fn closest_point(&self, p: Point3, seed: Option<(f64, f64)>, tol: &Tolerance) -> SurfacePoint;
}

// ---- exact analytic conversions (KH-07) -------------------------------------------------
pub mod analytic {
    use super::*;
    pub fn line(a: Point3, b: Point3) -> NurbsCurve3;
    /// A7.1; ≤ 90° per rational quadratic segment. `start`/`sweep` in the plane's frame (rad).
    pub fn circle_arc(plane: &Plane, radius: f64, start: f64, sweep: f64) -> Result<NurbsCurve3, NurbsError>;
    pub fn ellipse_arc(plane: &Plane, rx: f64, ry: f64, t0: f64, t1: f64) -> Result<NurbsCurve3, NurbsError>;
    pub fn plane_patch(plane: &Plane, u: (f64, f64), v: (f64, f64)) -> NurbsSurface3;
    pub fn extrusion(c: &NurbsCurve3, dir: Vec3) -> NurbsSurface3;
    pub fn ruled(a: &NurbsCurve3, b: &NurbsCurve3) -> Result<NurbsSurface3, NurbsError>; // compat first
    /// A8.1; axis = Line3, angle in rad.
    pub fn revolution(profile: &NurbsCurve3, axis: &Line3, angle: f64) -> Result<NurbsSurface3, NurbsError>;
    pub fn cylinder(plane: &Plane, r: f64, h: f64, angle: f64) -> Result<NurbsSurface3, NurbsError>;
    pub fn cone(plane: &Plane, r0: f64, r1: f64, h: f64, angle: f64) -> Result<NurbsSurface3, NurbsError>;
    pub fn sphere(center: Point3, r: f64) -> Result<NurbsSurface3, NurbsError>;
    pub fn torus(plane: &Plane, major: f64, minor: f64) -> Result<NurbsSurface3, NurbsError>;
}

// ---- fitting (KH-13) --------------------------------------------------------------------
pub mod fit {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
    pub enum Parametrization { Uniform, ChordLength, #[default] Centripetal }
    pub fn parametrize<P: CtrlPt>(pts: &[P], m: Parametrization) -> Vec<f64>;       // in [0,1]
    pub fn averaging_knots(params: &[f64], degree: usize) -> KnotVector;            // eq. 9.8
    pub fn approximation_knots(params: &[f64], degree: usize, n_poles: usize) -> KnotVector; // eq. 9.68–9.69
    #[derive(Clone, Debug, PartialEq)]
    pub struct EndDerivs<P> { pub start: Option<P>, pub end: Option<P>, pub start2: Option<P>, pub end2: Option<P> }
    impl<P> Default for EndDerivs<P> { fn default() -> Self; }
    #[derive(Clone, Debug)]
    pub struct InterpOpts<P> {
        pub degree: usize,                    // default 3
        pub parametrization: Parametrization, // ignored if `params` is Some
        pub params: Option<Vec<f64>>,
        pub ends: EndDerivs<P>,
        pub closed: bool,                     // periodic interpolation, then clamped
    }
    impl<P> Default for InterpOpts<P> { fn default() -> Self; } // KH-13: degree 3, centripetal
    /// A9.1 (+ §9.2.2/9.2.3 derivative rows). Data points reproduced to rounding.
    pub fn interpolate<P: CtrlPt>(pts: &[P], o: &InterpOpts<P>) -> Result<NurbsCurve<P>, NurbsError>;
    #[derive(Clone, Debug)]
    pub struct LsqOpts<P> {
        pub degree: usize,
        pub knots: KnotVector,
        pub params: Vec<f64>,
        pub fix_ends: bool,                   // interpolate first/last point exactly
        pub ends: EndDerivs<P>,               // optional derivative constraints
        pub data_weights: Option<Vec<f64>>,
    }
    #[derive(Clone, Debug)]
    pub struct Fit<P: CtrlPt> { pub curve: NurbsCurve<P>, pub max_error: f64, pub rms_error: f64, pub params: Vec<f64> }
    /// §9.4.1 / A9.6 (constrained, Lagrange multipliers).
    pub fn approximate_lsq<P: CtrlPt>(pts: &[P], o: &LsqOpts<P>) -> Result<Fit<P>, NurbsError>;
    /// Adaptive knot insertion + Hoschek parameter correction until max_error <= tol.
    pub fn approximate_to_tolerance<P: CtrlPt>(pts: &[P], degree: usize, tol: f64, max_poles: usize,
        m: Parametrization) -> Result<Fit<P>, NurbsError>;
    #[derive(Clone, Debug)]
    pub struct OntoOpts<P> { pub tol: f64, pub fix_end_tangents: bool, pub ends: EndDerivs<P>, pub corrections: u8 /* default 3 */ }
    impl<P> Default for OntoOpts<P> { fn default() -> Self; } // KH-13: tol 1e-5, 3 corrections
    /// KH-13 Done-when 2 reference (`#[doc(hidden)]`): the same algorithm without Hoschek correction.
    pub fn approximate_to_tolerance_uncorrected<P: CtrlPt>(pts: &[P], degree: usize, tol: f64,
        max_poles: usize, m: Parametrization) -> Result<Fit<P>, NurbsError>;
    /// Re-approximate `c` on the given degree + knot vector (shared-knot compatibility).
    pub fn approximate_onto_knots<P: CtrlPt>(c: &NurbsCurve<P>, degree: usize, knots: &KnotVector,
        o: &OntoOpts<P>) -> Result<Fit<P>, NurbsError>;
}

// ---- compatibility + skinning (KH-14) ---------------------------------------------------
pub mod skin {
    use super::*;
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct CompatOpts {
        pub fit_tol: f64,          // default 1e-5 mm
        pub max_poles: usize,      // default 200
        /// Exact path allowed while the union has <= this many poles; default max(64, 2 × max input).
        pub exact_pole_limit: Option<usize>,
    }
    impl Default for CompatOpts { fn default() -> Self; }
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum CompatMethod { Exact, Approximated { max_error: f64 } }
    #[derive(Clone, Debug)]
    pub struct Compatible<P: CtrlPt> { pub curves: Vec<NurbsCurve<P>>, pub method: CompatMethod }
    pub fn make_compatible<P: CtrlPt>(curves: &[NurbsCurve<P>], o: &CompatOpts) -> Result<Compatible<P>, NurbsError>;

    /// Desired cross-boundary derivatives along a section (implemented by amg-brep for faces).
    pub trait CrossBoundaryField: Sync {
        /// Unit direction of dS/dv at section point `p` with section tangent `du`
        /// (in the target tangent plane, perpendicular to `du`, toward the loft interior).
        fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3>;
        /// Normal curvature of the target surface along `dir` at `p`, with the target normal (G2).
        fn normal_curvature(&self, p: Point3, dir: Dir3) -> Option<(f64, Dir3)> { None }
    }
    #[derive(Clone, Copy)] // + manual `Debug` (KH-14, additive; `dyn` fields print as `..`)
    pub enum EndCondition<'a> {
        Free,
        Direction { dir: Dir3, weight: f64 },
        Tangent { field: &'a dyn CrossBoundaryField, weight: f64 },   // G1
        Smooth { field: &'a dyn CrossBoundaryField, weight: f64 },    // G2
        PointTangent { normal: Dir3, weight: f64 },                   // apex sections only
    }
    #[derive(Clone, Debug, PartialEq)]
    pub enum Section { Chain(Vec<NurbsCurve3>), Point(Point3) }
    #[derive(Clone, Debug, PartialEq)]
    pub enum VParams { Centripetal, ChordLength, Uniform, Explicit(Vec<f64>) }
    #[derive(Clone, Copy, Debug)] // `Debug` added by KH-14 (additive)
    pub struct SkinOpts<'a> {
        pub degree_v: usize,          // default 3; reduced to fit the section count
        pub v_params: &'a VParams,
        pub start: EndCondition<'a>,
        pub end: EndCondition<'a>,
        pub closed: bool,             // loop back to the first section
        pub ruled: bool,              // degree_v = 1
        pub compat: &'a CompatOpts,
    }
    #[derive(Clone, Debug)]
    pub struct LoftSurfaces {
        pub patches: Vec<NurbsSurface3>,   // one per matched segment index
        pub v_params: Vec<f64>,           // one per section; closed: + the closing value (KH-14)
        pub compat: Vec<CompatMethod>,     // per patch
        pub max_section_error: f64,
    }
    /// Sections must already be matched (same segment count per Chain; KH-06).
    pub fn loft_surfaces(sections: &[Section], o: &SkinOpts<'_>) -> Result<LoftSurfaces, NurbsError>;
    // KH-14 semantics (log 2026-11-30): end-condition directions point toward the loft interior,
    // so at the last section S_v = -magnitude·direction; magnitudes are weight·L/Δv.
}

// ---- Gordon + frames (KH-15) ------------------------------------------------------------
pub mod gordon {
    use super::*;
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct GordonOpts { pub net_tol: f64 /* 1e-4 mm */, pub compat: skin::CompatOpts /* max_poles 1000 */, pub degree: [usize; 2] /* [3,3] */ }
    pub const DEFAULT_MAX_POLES: usize = 1000; // KH-15: GordonOpts::default().compat.max_poles
    #[derive(Clone, Debug)]
    pub struct Gordon { pub surface: NurbsSurface3, pub profile_params: Vec<f64>, pub guide_params: Vec<f64>, pub max_network_error: f64 }
    // profile_params / guide_params in input order; u along the profiles, v along the guides, [0, 1]².
    pub fn gordon(profiles: &[NurbsCurve3], guides: &[NurbsCurve3], o: &GordonOpts) -> Result<Gordon, NurbsError>;
    /// KH-15 Done-when 3 counter-example (`#[doc(hidden)]`): uniform parameters, degree-1 skins.
    pub fn gordon_uniform_shortcut(profiles: &[NurbsCurve3], guides: &[NurbsCurve3], o: &GordonOpts) -> Result<Gordon, NurbsError>;
}
pub mod frames {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Frame { pub origin: Point3, pub tangent: Dir3, pub normal: Dir3, pub binormal: Dir3 }
    /// Double reflection (Wang et al. 2008) at the given parameters, starting with `normal0`.
    pub fn rotation_minimizing(c: &NurbsCurve3, params: &[f64], normal0: Dir3, tol: &Tolerance)
        -> Result<Vec<Frame>, NurbsError>;
    /// Insert `per_gap` intermediate sections along `centerline` (nurbs note §7).
    pub fn centerline_sections(sections: &[skin::Section], centerline: &NurbsCurve3, per_gap: usize,
        o: &skin::CompatOpts, tol: &Tolerance) -> Result<Vec<skin::Section>, NurbsError>;
}

// ---- quality checks (KH-14) -------------------------------------------------------------
pub mod check {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct ContinuityReport { pub g0_max: f64, pub g1_max_angle: f64, pub g2_max_rel: Option<f64>, pub samples: usize }
    pub fn boundary_continuity(a: &NurbsSurface3, sa: Side, b: &NurbsSurface3, sb: Side, samples: usize) -> ContinuityReport;
    pub fn curve_surface_deviation(c: &NurbsCurve3, s: &NurbsSurface3, samples: usize, tol: &Tolerance) -> f64;
    pub fn curve_curve_deviation(a: &NurbsCurve3, b: &NurbsCurve3, samples: usize, tol: &Tolerance) -> f64;
}

// ---- errors -----------------------------------------------------------------------------
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum NurbsError {
    #[error("invalid knot vector: {0}")] InvalidKnots(&'static str),
    #[error("{poles} poles and {knots} knots do not fit degree {degree}")]
    CountMismatch { degree: usize, poles: usize, knots: usize },
    #[error("degree {0} outside 1..={MAX_DEGREE}")] Degree(usize),
    #[error("weight {index} is not positive")] Weight { index: usize },
    #[error("parameter {0} is outside the curve domain")] OutOfDomain(f64),
    #[error("degenerate geometry: {0}")] Degenerate(&'static str),
    #[error("singular system in {0}")] Singular(&'static str),
    #[error("approximation reached {achieved:e} mm, needed {tol:e} mm")] ToleranceNotMet { tol: f64, achieved: f64 },
    #[error("needs {needed} poles, limit is {limit}")] TooManyPoles { needed: usize, limit: usize },
    #[error("sections are incompatible: {0}")] Incompatible(String),
    #[error("profile {profile} and guide {guide} miss by {distance:e} mm")]
    NetworkMiss { profile: usize, guide: usize, distance: f64 },
    #[error("profile {profile} crosses guide {guide} more than once")]
    NetworkMultiple { profile: usize, guide: usize },
    #[error(transparent)] Cancelled(#[from] Cancelled),
}
impl amg_core::Diagnostic for NurbsError { /* hints: "reduce section complexity", "rail misses section N" */ }
```

### `amg_brep::nurbs_conv` (KH-16, OCCT side)
Built on S02's plain geometry types (`geom::Curve3`, `CurveSeg`, `Surface`,
`BSplineCurveData`, `BSplineSurfaceData`) and `BrepKernel::make_face`. Because of the orphan rule
the conversions live in `amg-brep`, not in `amg-nurbs`. No OCCT type is public.
```rust
use amg_nurbs::{NurbsCurve3, NurbsSurface3};
impl From<&NurbsCurve3> for geom::BSplineCurveData { /* knots → (knots, mults), periodic = false */ }
impl From<&NurbsSurface3> for geom::BSplineSurfaceData { /* row-major u-outer, same as Grid */ }
/// Periodic data is unwrapped and clamped (KH-12 knot insertion); exact.
impl TryFrom<&geom::BSplineCurveData> for NurbsCurve3 { type Error = amg_nurbs::NurbsError; }
impl TryFrom<&geom::BSplineSurfaceData> for NurbsSurface3 { type Error = amg_nurbs::NurbsError; }
/// Exact NURBS of a trimmed analytic or B-spline curve (`Curve3::Other` → Err).
pub fn curve_seg_to_nurbs(c: &geom::CurveSeg) -> KResult<NurbsCurve3>;
/// Exact NURBS of an analytic/B-spline surface over a UV box (`Surface::Other` → Err).
pub fn surface_to_nurbs(s: &geom::Surface, uv: [(f64, f64); 2]) -> KResult<NurbsSurface3>;
pub fn edge_to_nurbs(s: &Shape, e: EdgeId) -> KResult<NurbsCurve3>;
/// Edges of a wire shape in wire order, each oriented along the wire (S02 request R16).
pub fn wire_to_chain(wire: &Shape) -> KResult<Vec<NurbsCurve3>>;
/// `k.make_face(&Surface::BSpline(s.into()), bounds, tol)`.
pub fn nurbs_face(k: &dyn BrepKernel, s: &NurbsSurface3, bounds: &geom::FaceBounds, tol: f64) -> KResult<FaceBuild>;
```

### `amg_brep::capture` (KH-01)
```rust
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CaptureMode { Off, #[default] OnFailure, WriteAhead }
#[derive(Clone, Debug)]
pub struct CaptureConfig { pub mode: CaptureMode, pub dir: std::path::PathBuf, pub max_bytes: u64 /* 1 GiB */, pub max_dumps: u32 /* 1000 */ }
impl CaptureConfig {
    /// Default dir %LOCALAPPDATA%\Amalgam\kernel-failures; env AMG_KERNEL_CAPTURE, AMG_KERNEL_CAPTURE_DIR.
    pub fn from_env() -> CaptureConfig;
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct InputRef(pub u32);
/// One variant per BrepKernel operation (S02 param types). Every WP adding an op adds a variant.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
#[non_exhaustive]
pub enum KernelOp {
    Boolean { kind: BoolOp, objects: Vec<InputRef>, tools: Vec<InputRef>, opts: BoolOpts },
    Fillet { shape: InputRef, edges: Vec<(EdgeRecord, FilletSpec)>, opts: FilletOpts },
    Chamfer { shape: InputRef, edges: Vec<(EdgeRecord, ChamferSpec)> },
    ThruSections { wires: Vec<InputRef>, sections: Vec<LoftSection>, opts: ThruSectionsOpts },
    Pipe { operands: Vec<InputRef>, profiles: usize, opts: PipeOpts },
    Loft { spec: robust::loft::LoftSpecRecord },
    Sew { faces: Vec<InputRef>, opts: SewOpts },
    Heal { shape: InputRef, opts: HealOpts },
    UnifySameDomain { shape: InputRef, opts: UnifyOpts },
    // … extrude, revolve, pipe, shell, draft, offset as S02 adds them
}
/// Edge id plus a fingerprint used when indices do not survive reload.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct EdgeRecord { pub id: EdgeId, pub geom: SubShapeGeom /* S02: class, length, centroid, axis, bbox */ }
pub type DumpId = String; // directory name
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub enum FailureClass {
    OcctException, NotDone, InvalidResult, ToleranceTooLarge, RadiusTooLarge, VertexBlend,
    WalkingFailed, SectionPreprocess, SurfaceConstruction, SewingFailed, NotSolid, SelfInterference,
    Timeout, Cancelled, Crash, Panic, Other,
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct FailureInfo { pub class: FailureClass, pub message: String, pub occt_type: Option<String>,
                        pub faulty: Vec<(SubShape, SubShapeGeom)> }
impl FailureInfo { pub fn from_kernel_error(e: &KernelError, s: Option<&Shape>) -> FailureInfo; }

pub struct FailureRecorder { /* config, dedup index */ }
impl FailureRecorder {
    pub fn new(cfg: CaptureConfig) -> std::io::Result<FailureRecorder>;
    /// Moves leftover write-ahead dumps (crashes) into the capture dir; call at startup.
    pub fn recover_pending(&self) -> std::io::Result<usize>;
    pub fn record(&self, op: &KernelOp, inputs: &[&Shape], err: &FailureInfo,
                  attempts: &[robust::Attempt]) -> std::io::Result<DumpId>;
}
/// BrepKernel decorator: forwards every call, records failures per `CaptureConfig`.
pub struct RecordingKernel<K: BrepKernel> { /* inner, recorder */ }
impl<K: BrepKernel> RecordingKernel<K> { pub fn new(inner: K, recorder: std::sync::Arc<FailureRecorder>) -> Self; }
impl<K: BrepKernel> BrepKernel for RecordingKernel<K> { /* forwards */ }

#[derive(Clone, Debug, Default)]
pub struct ReplayOpts { pub robust: Option<robust::RetryPolicy>, pub validate: bool }
#[derive(Clone, Debug, serde::Serialize)]
pub enum ReplayOutcome { Reproduced(FailureInfo), DifferentFailure(FailureInfo), NowSucceeds { valid: bool } }
#[derive(Clone, Debug, serde::Serialize)]
pub struct ReplayReport { pub dump: std::path::PathBuf, pub outcome: ReplayOutcome, pub millis: u64, pub reindexed_by_fingerprint: bool }
pub fn replay(dump_dir: &std::path::Path, k: &dyn BrepKernel, o: &ReplayOpts) -> Result<ReplayReport, CaptureError>;
/// Dump → corpus case directory (case.toml + op.json + inputs/), `expect` from a replay.
pub fn promote(dump_dir: &std::path::Path, corpus_dir: &std::path::Path, id: &str, k: &dyn BrepKernel)
    -> Result<std::path::PathBuf, CaptureError>;
#[derive(Debug, thiserror::Error)] pub enum CaptureError { /* Io, Schema, Version, Kernel(KernelError) */ }
```

### `amg_brep::robust` (KH-17, KH-03, KH-04, KH-19, KH-06, KH-08, KH-18, KH-22)
```rust
pub const POLICY_VERSION: u32 = 7; // bumped by any change of default chains/ladders/gate (2: KH-17 fix, 3: KH-03, 4: KH-04, 5: KH-04 fast path after Direct, QUESTIONS #105, 6: KH-19 corner patches, 7: KH-22 shell chain)

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RetryPolicy {
    pub fuzzy_ladder: Vec<f64>,          // mm, after the exact attempt; default [1e-5, 1e-4, 1e-3]
    pub tol_cap: f64,                    // mm, default 1e-3
    pub heal: HealLevel,
    pub max_attempts: u8,
    pub attempt_deadline: std::time::Duration, // expiry aborts the chain (Timeout), never falls through
    pub validation: Validation,
}
impl RetryPolicy {
    pub fn interactive() -> Self; pub fn recompute() -> Self; pub fn exhaustive() -> Self; pub fn exact_only() -> Self;
}
impl Default for RetryPolicy { fn default() -> Self { Self::recompute() } }
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub enum HealLevel { None, Light, Unify, Full }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Validation {
    pub brepcheck: bool,                 // default true
    pub require_solid: bool,             // set per op
    pub max_tolerance: f64,              // default = tol_cap
    pub volume_bounds: Option<(f64, f64)>,
    pub self_interference: bool,         // default false; loft sets true
    #[serde(default)]
    pub disjoint_solids: bool,           // result solids must not overlap; booleans/splits set it (KH-17 fix)
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub enum StrategyId {
    Direct, Fuzzy { rung: u8 }, Glue { rung: u8 }, Heal(HealLevel), FilletShapeVariant(u8),
    UnifySameDomain, RegroupChains, RegroupRadius, PerEdgeSequential, AnalyticFastPath, CornerPatch,
    LoftOwn, LoftThruSections, LoftPipeShell, LoftOcctGordon,
    ShellCavity,                         // KH-22, name "shell_cavity"
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum Rejection {
    Check(Vec<String>), NotSolid, ToleranceTooLarge { max: f64, cap: f64 },
    VolumeOutOfBounds { got: f64, lo: f64, hi: f64 }, SelfInterference(usize),
    OverlappingSolids(usize, usize),     // KH-17 fix; class InvalidResult
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum AttemptOutcome { Accepted, Failed(capture::FailureInfo), Rejected(Rejection) }
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Attempt { pub strategy: StrategyId, pub outcome: AttemptOutcome, pub millis: u32 }
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct RobustReport { pub attempts: Vec<Attempt>, pub accepted: Option<StrategyId>, pub max_tolerance: f64, pub warnings: Vec<String> }
#[derive(Clone, Debug)]
pub struct RobustOutput { pub result: OpResult, pub report: RobustReport }
pub struct RobustCtx<'a> {
    pub job: &'a amg_jobs::JobCtx,             // progress + cancellation, passed through to S02 ops
    pub recorder: Option<&'a capture::FailureRecorder>,
    pub tol: amg_core::Tolerance,
}
#[derive(Debug, thiserror::Error)]
#[error("{class:?}: {message}")]
pub struct RobustError { pub class: capture::FailureClass, pub message: String, pub report: RobustReport }
impl amg_core::Diagnostic for RobustError { /* hint per class */ }

pub fn validate(k: &dyn BrepKernel, s: &Shape, v: &Validation) -> Result<f64 /* max tol */, Rejection>;
pub fn robust_boolean(k: &dyn BrepKernel, op: BoolOp, objects: &[Shape], tools: &[Shape], base: &BoolOpts, p: &RetryPolicy,
    cx: &RobustCtx<'_>) -> Result<RobustOutput, RobustError>;
pub fn heal(k: &dyn BrepKernel, s: &Shape, level: HealLevel, cx: &RobustCtx<'_>) -> Result<RobustOutput, RobustError>;

pub mod fillet {
    use super::*;
    #[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
    pub struct FailingEdge { pub edge: EdgeId, pub class: capture::FailureClass, pub max_radius: Option<f64>, pub approximate: bool }
    #[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
    pub struct FilletDiagnosis { pub failing: Vec<FailingEdge>, pub report: RobustReport }
    #[derive(Debug, thiserror::Error)]
    #[error("fillet failed on {} edge(s)", .diagnosis.failing.len())]
    pub struct FilletFailure { pub diagnosis: FilletDiagnosis, pub class: capture::FailureClass, pub message: String,
                               pub error: Option<Box<KernelError>> }  // KH-03: + class, message, error
    impl FilletFailure { pub fn to_kernel_error(&self) -> KernelError; pub fn smallest_max_radius(&self) -> Option<f64>; }
    impl amg_core::Diagnostic for FilletFailure { /* hint per class, with the max radius */ }
    /// Analytic fast path → strategy chain (design §4). Edges by S02 EdgeId.
    pub fn fillet(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], base: &FilletOpts,
        p: &RetryPolicy, cx: &RobustCtx<'_>) -> Result<RobustOutput, FilletFailure>;
    /// Max workable radius per failing edge: S02 `fillet_max_radius` (12 iterations) on the edge
    /// alone, then the 1.02·r̂ consistency check; ≤ 8 edges. Run as a background job.
    pub fn max_radius(k: &dyn BrepKernel, s: &Shape, edge: EdgeId, requested: f64,
        cx: &RobustCtx<'_>) -> Result<(f64, bool /* approximate */), RobustError>;
    /// True if the edge set is fully inside the analytic fast-path scope (KH-04; KH-19: with
    /// three-edge corners of planes, and two blends at a vertex whose third edge is the other way).
    pub fn analytic_scope(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)]) -> bool;
    /// KH-04: `fillet` without the fast path (the KH-03 chain alone); what `fillet` gives when
    /// the direct attempt succeeds, and for edge sets outside `analytic_scope`.
    pub fn chain_only(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], base: &FilletOpts,
        p: &RetryPolicy, cx: &RobustCtx<'_>) -> Result<RobustOutput, FilletFailure>;
    /// KH-04 (QUESTIONS #105): the analytic fast path alone (tests, benches); `None` when out of
    /// scope or under `exact_only`. What `fillet` runs after a failed or refused direct attempt.
    pub fn analytic_only(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], base: &FilletOpts,
        p: &RetryPolicy, cx: &RobustCtx<'_>) -> Option<Result<RobustOutput, RobustError>>;
    /// KH-19: `analytic_only` with a chosen corner patch (Open question 2 measurements);
    /// `analytic_only` uses `corner::DEFAULT_PATCH`. A plan with corners is accepted as
    /// `StrategyId::CornerPatch`, else `AnalyticFastPath`.
    pub fn analytic_only_with(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], base: &FilletOpts,
        p: &RetryPolicy, cx: &RobustCtx<'_>, patch: corner::PatchKind) -> Option<Result<RobustOutput, RobustError>>;
    /// S04 SOL-21 (additive): the three-edge corners the setback fillet patches, with the
    /// setbacks that fit at each; `None` when the set is outside the fast path's scope. Planning only.
    pub fn setback_corners(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)]) -> Option<Vec<corner::CornerLimits>>;
    /// S04 SOL-21 (additive): the "setback" corner type. Corners in scope: the fast path with
    /// `setbacks` first (accepted as `CornerPatch`, no warning); a setback below `min` / above
    /// `max` (or one the plan refuses) fails `InvalidInput` naming the corner's edges; else
    /// `fillet` (rolling-ball corners) with a first report warning saying so and why.
    pub fn setback(k: &dyn BrepKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], base: &FilletOpts,
        p: &RetryPolicy, cx: &RobustCtx<'_>, setbacks: &corner::Setbacks) -> Result<RobustOutput, FilletFailure>;
}

/// KH-19: three-edge corner patches of the analytic fillet (setback blends, G1 N-sided fill,
/// sewing). Patch faces carry `OpRole::CornerPatch` and are `Generated` from the corner vertex.
pub mod corner {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
    pub enum PatchKind { Plate /* OCCT GeomPlate via BrepKernel::fill_patch */, Own /* N Coons–Gregory quads, bicubic B-splines */ }
    impl PatchKind { pub const ALL: [PatchKind; 2]; pub fn name(self) -> &'static str; }
    pub const DEFAULT_PATCH: PatchKind = PatchKind::Own; // Open question 2, closed 2026-12-02
    pub const MAX_G1_DEG: f64 = 0.5;     // the fillet's own acceptance check (Done-when 2)
    pub const MAX_G0: f64 = 1e-5;        // mm
    pub const CHECK_SAMPLES: usize = 50; // per patch edge
    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct PatchContinuity {
        pub g0: f64, pub g1_deg: f64,             // to the faces around the patch
        pub inner_g0: f64, pub inner_g1_deg: f64, // between the patch's own faces
        pub edges: usize, pub samples: usize,
    }
    /// G0 (foot-point gap) and G1 (outward normal angle) at `samples` points per edge of `patch`.
    pub fn continuity(k: &dyn BrepKernel, s: &Shape, patch: &[FaceId], samples: usize) -> KResult<PatchContinuity>;
    /// The corner-patch faces of a fillet result, per input corner vertex (from the history).
    pub fn patch_faces(h: &ShapeHistory) -> Vec<(VertexId, Vec<FaceId>)>;
    /// S04 SOL-21 (additive): setback distances, mm; `all: None` = automatic (KH-19's rule);
    /// `at` per corner vertex over `all`. One distance applies to all three blends of a corner.
    #[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Setbacks { pub all: Option<f64>, pub at: Vec<(VertexId, f64)> }
    impl Setbacks { pub fn of(&self, v: VertexId) -> Option<f64>; }
    /// S04 SOL-21 (additive): a corner the fast path patches and the setbacks that fit there.
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct CornerLimits { pub vertex: VertexId, pub point: Point3, pub edges: [EdgeId; 3],
                              pub auto: [f64; 3] /* KH-19's automatic setback per edge */,
                              pub max: f64 /* blend tools keep length */ }
    impl CornerLimits { pub fn min(&self) -> f64 /* max of auto */; }
}

/// KH-22: the shell chain. `Direct` (`BrepKernel::shell`; a result without an `OpRole::ShellInner`
/// face is a failed attempt, `NO_WALLS`), then `ShellCavity` when `in_cavity_scope` (one
/// thickness, no per-face values): inward collapsing blends defeatured, the closed offset of the
/// part as the core, each removed face's image swept back through the face, then
/// `part − (core ∪ sweeps)` inward or `core − (part ∪ sweeps)` outward, history rewritten as a
/// shell's (kept faces `Modified`, walls `Generated` + `ShellInner`, opening faces `Generated`
/// from the removed face + `Lateral`). Gate: one solid; inward volume in (0, V(part)).
pub mod shell {
    use super::*;
    pub const COLLAPSE_ROUNDS: usize = 3;    // defeature + offset rounds
    pub const OPENING_MARGIN: f64 = 1e-2;    // × the part's diagonal, how far an inward sweep passes the face
    pub const NO_WALLS: &str = "the kernel returned the body unchanged (no walls)"; // the direct attempt's OpFailed message
    pub fn shell(k: &dyn BrepKernel, s: &Shape, remove: &[FaceId], opts: &ShellOpts, p: &RetryPolicy,
        cx: &RobustCtx<'_>) -> Result<RobustOutput, RobustError>;
    /// `shell` restricted to some strategies (harness and tests).
    pub fn shell_with(k: &dyn BrepKernel, s: &Shape, remove: &[FaceId], opts: &ShellOpts,
        strategies: &[StrategyId], p: &RetryPolicy, cx: &RobustCtx<'_>) -> Result<RobustOutput, RobustError>;
    pub fn in_cavity_scope(opts: &ShellOpts) -> bool;
    pub fn has_walls(r: &OpResult) -> bool;
    /// The cavity strategy alone, over a fuzzy ladder for its booleans.
    pub fn cavity(k: &dyn BrepKernel, s: &Shape, remove: &[FaceId], opts: &ShellOpts, ladder: &[f64],
        ctx: &JobCtx) -> KResult<OpResult>;
    pub fn attempts_line(report: &RobustReport) -> String;
}
// KH-22 (additive): `RobustError::into_kernel_error(self, op: &'static str) -> KernelError` (what
// `HardenedKernel` returns; callers of `robust::*` that report kernel errors use it).

pub mod loft {
    use super::*;
    use amg_nurbs::skin::{CompatOpts, VParams};
    // Types holding `Shape` are not serde; `LoftSpecRecord` is the serializable form.
    #[derive(Clone, Debug)]
    pub enum SectionInput { Wire(Shape) /* a wire shape */, Face { shape: Shape, face: FaceId } /* outer wire */, Point(amg_core::Point3) }
    #[derive(Clone, Debug)]
    pub enum EndSpec {
        Free,
        Direction { angle: f64, weight: f64 },                       // relative to the section plane normal
        Tangent { face: (Shape, FaceId), weight: f64 },              // G1
        Smooth { face: (Shape, FaceId), weight: f64 },               // G2
        PointTangent { normal: amg_core::Dir3, weight: f64 },
    }
    /// A user correspondence: parameter on section a ↔ parameter on section a+1 (arc-length fraction in [0,1)).
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct MapPoint { pub section: usize, pub s_this: f64, pub s_next: f64 }
    #[derive(Clone, Debug)]
    pub enum Guide { None, Rails(Vec<Shape /* edge or wire */>), Centerline { path: Shape /* edge or wire */, per_gap: u8 } }
    #[derive(Clone, Debug)]
    pub struct LoftSpec {
        pub sections: Vec<SectionInput>,
        pub guide: Guide,
        pub start: EndSpec, pub end: EndSpec,
        pub mapping: Vec<MapPoint>,
        pub closed: bool, pub ruled: bool, pub solid: bool,
        pub v_params: VParams,
        pub compat: CompatOpts,
        pub merge_tangent_edges: bool,     // default true
    }
    /// Serializable form for failure dumps (shapes → InputRef).
    #[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
    pub struct LoftSpecRecord { /* LoftSpec with Shape replaced by capture::InputRef */ }
    #[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum LoftEngine { Own, OcctThruSections, OcctPipeShell, OcctGordon }
    #[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
    pub struct LoftDiagnostics {
        pub correspondence: Vec<Vec<(amg_core::Point3, amg_core::Point3)>>, // per gap, per matched vertex
        pub twist_deg: Vec<f64>,           // per gap
        pub warnings: Vec<LoftWarning>,
        pub offending_section: Option<usize>,
        pub self_interference: Vec<amg_core::Point3>,
    }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum LoftWarning { HighTwist { gap: usize, deg: f64 }, CrossingCorrespondence { gap: usize }, Approximated { max_error: f64 }, NonPlanarCap { section: usize } }
    #[derive(Clone, Debug)]
    pub struct LoftOutput { pub result: OpResult, pub engine: LoftEngine, pub max_section_error: f64,
                            pub diagnostics: LoftDiagnostics, pub report: RobustReport }
    #[derive(Debug, thiserror::Error)]
    #[non_exhaustive]
    pub enum LoftError {
        #[error("section {section}: {reason}")] Section { section: usize, reason: SectionProblem },
        #[error("rail {rail} misses section {section} by {distance:e} mm")] RailMiss { rail: usize, section: usize, distance: f64 },
        #[error("loft failed with every engine")] AllEnginesFailed { diagnostics: Box<LoftDiagnostics>, report: Box<RobustReport> }, // boxed (KH-06, clippy result_large_err)
        #[error(transparent)] Cancelled(#[from] amg_core::Cancelled),
    }
    // KH-06 (additive): LoftError also has `Input { section: usize, error: KernelError }` (a
    // section shape that is not a wire/edge/face or has no exact NURBS form), and
    // `class()` (SectionPreprocess for Section/Input/RailMiss), `section()` and
    // `to_kernel_error()` (LocalOpFailed { op: "loft", message: "SectionPreprocess: …" }).
    // `LoftSpec::new(sections)` gives the defaults.
    #[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum SectionProblem { MixedClosedOpen, SelfIntersecting, ZeroLength, PointNotAtEnd, NotConnected, MappingOutOfRange,
        MappingConflict /* KH-06: mapping points of one gap cross */,
        Coincident /* KH-06: a section in its neighbour's plane */,
        TooFew /* KH-06: < 2 sections or no curve section; section = the count */ }
    pub const MERGE_ANGLE: f64 = 1e-6;   // rad, tangent-chain merge (KH-06 measured, Open question 5)
    pub const SNAP_FRACTION: f64 = 0.02; // arc-length fraction within which a vertex is reused
    pub const HIGH_TWIST_DEG: f64 = 90.0;
    /// KH-06 preprocessing only (fast; used by the dialog for live correspondence lines).
    /// One output Section per input; every Chain has the same segment count (KH-08 input).
    pub fn prepare(k: &dyn BrepKernel, spec: &LoftSpec, tol: &amg_core::Tolerance)
        -> Result<(Vec<amg_nurbs::skin::Section>, LoftDiagnostics), LoftError>;
    /// KH-06: the kernel-free core of `prepare` on chains (tests, benches, other front ends).
    #[derive(Clone, Debug, PartialEq)]
    pub struct PrepareOpts { pub closed: bool, pub merge_tangent_edges: bool, pub merge_angle: f64, pub mapping: Vec<MapPoint> }
    pub fn prepare_sections(sections: &[amg_nurbs::skin::Section], o: &PrepareOpts, tol: &amg_core::Tolerance)
        -> Result<(Vec<amg_nurbs::skin::Section>, LoftDiagnostics), LoftError>;
    /// Full pipeline with fallback chain (design §5).
    pub fn build(k: &dyn BrepKernel, spec: &LoftSpec, p: &RetryPolicy, cx: &RobustCtx<'_>) -> Result<LoftOutput, LoftError>;
    // KH-08 (additive): `FaceField<'a>` (the `CrossBoundaryField` of a B-rep face:
    // `FaceField::new(k, &shape, face, toward: Point3)`) and `DraftField { normal, centre, angle }`
    // (`EndSpec::Direction` with a non-zero angle); `LoftSpecRecord::{from_spec(&LoftSpec) ->
    // (LoftSpecRecord, Vec<Shape>), to_spec(&self, &[Shape]) -> Option<LoftSpec>}` with
    // `SectionRecord`, `EndSpecRecord`, `GuideRecord`, `VParamsRecord`;
    // `mesh_self_interference(k, &Shape, &JobCtx) -> KResult<Vec<Point3>>` and
    // `mesh_self_interference_at(.., &TessQuality, ..)` (the loft gate's crossing test on OCCT's
    // tessellation).
    // KH-18 (additive): `LoftError::Guide { index: usize, error: KernelError }` (a rail, or the
    // centerline as index 0, that is not one connected curve; class SectionPreprocess);
    // `pub const RAIL_NET_TOL: f64 = 1e-4` (a rail must cross every section within it, else
    // `RailMiss`); `build_with(k, &LoftSpec, engines: &[StrategyId], p, cx)` (`build` restricted
    // to some engines; `build` = all four, `LoftOcctGordon` last and rails only);
    // `centerline_skin_sections(k, &LoftSpec, &Tolerance) -> Result<Vec<Section>, LoftError>`
    // (the sections the own engine skins: prepared, rail splits, centerline intermediates).
}
```

`HardenedKernel` is the decorator that S02 §10 expects. It lets features keep taking
`&dyn BrepKernel`:
```rust
/// Routes `boolean`/`split` through `robust_boolean` and `fillet` through `robust::fillet::fillet`
/// (and, since KH-22, `shell` through `robust::shell::shell`)
/// under `policy`; every other method forwards. Non-direct acceptances become
/// `KernelWarning::Strategy` entries in `OpResult::warnings` (S02 request R17).
/// Callers that need the full `RobustReport` or `LoftOutput` call `robust::*` directly
/// (SOL-05, SOL-11).
pub struct HardenedKernel<K: BrepKernel> { /* inner: K, policy: RetryPolicy, recorder: Option<Arc<capture::FailureRecorder>> */ }
impl<K: BrepKernel> HardenedKernel<K> {
    pub fn new(inner: K, policy: RetryPolicy, recorder: Option<std::sync::Arc<capture::FailureRecorder>>) -> Self;
}
impl<K: BrepKernel> BrepKernel for HardenedKernel<K> { /* … */ }
```

### Expected from S02 (requests; S02 owns the API, S20 assumes these)
The S02 refinement running in parallel already takes most of these up (draft of 2026-10-20).
The "S02 draft" column records what was seen there. Anything not marked "yes" is still an
open request.
| # | Request | Needed by | S02 draft |
|---|---|---|---|
| R1 | Text `.brep` write/read (`Shape::write_text`/`read_text`, no triangulation) in **BREP-02**, so KH-01 can run in Phase 1 | KH-01 | yes (BREP-02) |
| R2 | Deterministic in-shape indices (`FaceId`/`EdgeId`/`VertexId`) that survive a `.brep` round trip, plus `sub_geom` fingerprints | KH-01, KH-02 | yes (BREP-02/05; S20 KH-01 adds the text-`.brep` round-trip test) |
| R3 | Every op parameter type is `Clone + Debug + PartialEq + Serialize + Deserialize`; shape inputs only as `&Shape`/`&[Shape]` | KH-01 | yes (BREP-12 compile test) |
| R4 | Object-safe `BrepKernel: Send + Sync`, forwardable by decorators; `Shape: Send + Sync` (ADR-014) | KH-01, KH-17 | yes |
| R5 | `check(&Shape, &CheckOpts { self_interference })`, `Shape::max_tolerance()`, `mass_props` | KH-17 | yes (BREP-10/12/09) |
| R6 | `BoolOpts { fuzzy, glue, … }` (non-destructive always on), coincident-face detection usable to decide gluing | KH-17 | partly: `BoolOpts` yes; coincidence query: S20 derives it from `sub_geom` (plane/axis equality), so no request remains |
| R7 | `FilletOpts { shape, tol_app_3d, fleche }`; `LocalOpFailed { offending }` with faulty contours/vertices as `SubShape`s; `fillet_max_radius` | KH-03 | yes (BREP-06) |
| R8 | `heal`, `unify_same_domain`, `sew` (+ make solid) as ops with history; `ShapeHistory::compose` | KH-17, KH-03, KH-08 | yes (BREP-05/10) |
| R9 | Progress/cancel bridge into OCCT (`Message_ProgressRange` ↔ `JobCtx`) | KH-17 | yes (BREP-12) |
| R10 | Structured `KernelError` (`Occt { kind }`, `OpFailed`, `LocalOpFailed`, `InvalidResult { report }`, `Cancelled`), mapped by S20 to `FailureClass` | KH-01 | yes |
| R11 | Raw `thru_sections` (ruled/smooth, point sections, `max_degree`, compatibility check) and multi-section `pipe` as baseline + fallback engines | KH-05, KH-08 | yes (BREP-15) |
| R12 | `kernel_version()` includes `robust::POLICY_VERSION` | KH-17 | yes |
| R13 | Fast-path classification data: face `Surface` params, edge `Curve3` type, edge↔face adjacency, `eval_surface` with curvatures (also used by `CrossBoundaryField` for G2) | KH-04, KH-08 | yes (BREP-02/09); S20 computes dihedral angle/convexity itself |
| R14 | `amg-occt-sys` accepts additive S20 shim files (`plate.cpp` for `GeomPlate` in KH-19, `gordon.cpp` for `GeomFill_Gordon` in KH-16/KH-18) under S02's bridge and CATEGORY conventions | KH-16, KH-18, KH-19 | done for KH-16 (`occt_nurbs.cpp`, which also holds the `GeomFill_Gordon` oracle; KH-16 log 2026-11-28); KH-19 needed no new shim (the `GeomPlate` candidate runs through the existing `BrepKernel::fill_patch`, `occt_patch.cpp`; KH-19 log 2026-12-02) |
| R15 | Bump the pin from OCCT 8.0.0 to **8.0.1** (current vcpkg port; S02 already notes it fixes the `Standard_Strtod` race). 8.0.0p1 replaced 8.0.0's experimental `GeomFill_Gordon`, and 8.0.1 made fillet reconstruction state thread-local. Both matter to S20 (Gordon oracle/engine, parallel harness). With 8.0.0, KH-16/KH-18 skip the OCCT Gordon parts | KH-16, KH-18, KH-02 | done (FND-13; the installed OCCT is 8.0.1 and ships the reworked `GeomFill_Gordon.hxx`, which KH-16 links) |
| R16 | Ordered wire traversal (`BRepTools_WireExplorer`): `Shape::wire_edges(&self) -> Vec<(EdgeId, bool /* reversed */)>` | KH-16 | done inside `amg-brep` (KH-16): crate-private `Occ::wire_order` (shim `wire_edge_order`) behind the public `nurbs_conv::wire_to_chain`; no public `Shape::wire_edges` was added |
| R17 | Additive `KernelWarning::Strategy { name: &'static str, detail: String }` so `HardenedKernel` can report a non-direct acceptance through `OpResult::warnings` | KH-17 | done (KH-17, 2026-11-28; S02 log note) |

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| KH-01 | Kernel failure capture: `capture` module (`CaptureConfig`, `FailureRecorder`, `RecordingKernel`, `KernelOp` for the ops existing at the time, `EdgeRecord` fingerprints), `OnFailure` + `WriteAhead` modes, dedup + retention, `replay`, `promote`; `kernel-replay` example (and `amg-cli kernel replay` if lane E accepts) | BREP-02, BREP-12, BREP-04, FND-04 | P0 | Done | 1. Forced failures (too-large fillet radius, boolean on an invalid argument, an injected `NotDone`) write a dump whose `manifest.json` validates against schema 1. 2. Replaying each dump **in a fresh process** gives `Reproduced` for 100 % of dumps in a ≥ 10-dump test set covering every op variant present. 3. Index stability: on 20 STEP parts + 200 generated parts, all edge/face indices survive `.brep` write → read; a forced re-index falls back to fingerprints and reports `reindexed_by_fingerprint`. 4. `WriteAhead`: a child process aborted inside the op leaves `pending/`, and `recover_pending` turns it into a `Crash` dump that replays. 5. The same failure twice gives one dump with `count = 2`; retention prunes to `max_dumps`/`max_bytes`. 6. `OnFailure` adds no file I/O and < 1 µs per successful call (criterion). |
| KH-07 | `amg-nurbs` core: `CtrlPt`, `KnotVector`, `basis`, `NurbsCurve`/`NurbsSurface` + `Grid` with validation, eval + derivatives (A2.1–A2.3, A3.2, A3.6, A4.1–A4.4), reverse/reparametrize/transform/bbox, `analytic` module (A7.1, ellipse, A8.1, extrusion, ruled-with-equal-knots, cylinder, cone, sphere, torus), `NurbsError`; curvo dev-dep oracle | FND-03 | P1 | Done | 1. P&T Ex. 2.3 basis values to 1e-15, partition of unity to 1e-14. 2. Rational circle radius error ≤ 1e-14·r; sphere and torus points on the analytic surface ≤ 1e-13·R (1000 samples). 3. Derivatives match central finite differences within 1e-6 relative and analytic circle/helix tangent and curvature within 1e-12. 4. Differential test vs curvo 0.3.3 on 1000 random curves/surfaces (degree 1–7, rational and non-rational): ≤ 1e-12·max(1, D). 5. Constructors reject every invalid input with the right `NurbsError` (table test); no panic in a proptest over random inputs. 6. Benchmarks: cubic point < 60 ns, bicubic point + first derivatives < 250 ns. |
| KH-12 | `amg-nurbs` knot operations: insertion (A5.1/A5.3), refinement (A5.4/A5.5), Bézier decomposition (A5.6/A5.7), removal (A5.8), degree elevation (A5.9/A5.10), split/segment/join, `continuity_at`, `KnotVector::union`/`missing_from` | KH-07 | P1 | Done | 1. Proptests (512 cases): insertion, refinement, elevation, decomposition and split + join keep the shape within 1e-12·max(1, D) at 1000 samples. 2. Removal keeps deviation ≤ `tol` and removes the knot when the curve was produced by insertion (round trip). 3. Elevating by k then removing knots gives the original pole count back for Bézier inputs. 4. Matches curvo `try_refine_knot`/`try_elevate_degree` ≤ 1e-12·D. 5. Benchmarks: refine 20 knots into 50 poles < 10 µs; elevate 3→5 of 50 poles < 20 µs. |
| KH-13 | `amg-nurbs` fitting: `parametrize`, averaging/approximation knots, `interpolate` (A9.1 with D1/D2 end rows, closed), `approximate_lsq` (A9.6 constrained), `approximate_to_tolerance` (adaptive + Hoschek), `approximate_onto_knots`, arc length + inverse, curve/surface `closest_point` | KH-12 | P1 | Done | 1. Interpolation reproduces data ≤ 1e-12·D and end derivatives within 1e-10 relative; P&T Ex. 9.1 data gives the book's parameters and knots. 2. `approximate_to_tolerance` on 1000 noisy samples of circles, helices and sine curves meets `tol` ∈ {1e-3, 1e-5} mm with ≤ 1.5× the pole count of a reference fit (the reference is the same algorithm without parameter correction, which proves that correction helps). 3. Reported `max_error` is within 1 % of the measured error at 2000 samples. 4. Closest point never exceeds the dense-sampling minimum + 1e-9 mm (10 k proptest queries, curves and surfaces). 5. Arc length of a circle arc is within 1e-12 relative. 6. Benchmarks: interpolate 200 points < 100 µs; fit 1000 points to 1e-5 mm < 5 ms. |
| KH-14 | `amg-nurbs` compatibility + skinning: `make_compatible` (exact/approximated, rules in nurbs note §5.2), `loft_surfaces` (one patch per segment, shared v-params, shared corner derivatives), all `EndCondition`s with `CrossBoundaryField`, ruled/closed, `check` module | KH-13 | P1 | Done | 1. Exact path: outputs equal the inputs ≤ 1e-12·D; approximated path: ≤ `fit_tol` (1e-5 mm) with ≤ `max_poles`; it falls back to approximation exactly when the union exceeds `exact_pole_limit` (unit test at the boundary). 2. Skins reproduce every section at its v-parameter (≤ 1e-12·D exact path, ≤ `fit_tol` approximated). 3. Neighbouring patches have bit-identical shared boundaries (`to_bits`), and G1 across tangent-merged segments is ≤ 1e-8 rad. 4. G1 end condition against analytic planes/cylinders: angle ≤ 1e-8 rad at 100 boundary samples; G2: normal-curvature mismatch ≤ 1e-6 relative; `PointTangent` apex tangent plane ⊥ `normal` within 1e-9 rad. 5. Two sections without end conditions give a ruled surface. 6. Benchmarks: 6 sections × 8 segments exact < 2 ms; approximated < 10 ms. |
| KH-15 | `amg-nurbs` Gordon surfaces (network sort, Fritsch–Carlson reparametrisation, compatible families, boolean sum, closed networks) + `frames::rotation_minimizing` + `frames::centerline_sections` | KH-14 | P1 | Done | 1. Every network curve is reproduced within `max(fit_tol, 1e-12·D)` on synthetic networks (bilinear, 3×3 … 6×6, non-uniform intersection parameters, closed) and all TiGL `CurveNetworks` fixtures (Apache-2.0, attributed). 2. Networks that miss by > `net_tol` give `NetworkMiss` with the right indices; a doubly-crossing guide gives `NetworkMultiple`. 3. A counter-test shows the uniform-parameter/degree-1-tensor shortcut fails these fixtures (guards the design choice). 4. RMF: orthonormal to 1e-12; planar curve normal constant to 1e-12; helix rotation vs Frenet = −∫τ ds within 1e-6 rad at 1000 steps. 5. Centerline sections: original sections are reproduced exactly; intermediate frames follow the RMF. 6. Gordon 5×5 < 20 ms. |
| KH-16 | `amg_brep::nurbs_conv`: amg-nurbs ↔ OCCT `Geom_BSplineCurve/Surface` (+ knots/mults), `curve_seg_to_nurbs`, `surface_to_nurbs`, `edge_to_nurbs`, `wire_to_chain`, `nurbs_face` (on S02 `make_face`); OCCT differential tests (incl. `GeomFill_Gordon` on TiGL networks when OCCT ≥ 8.0.0p1) | KH-07, KH-12, BREP-03 | P1 | Done | 1. amg-nurbs → OCCT → amg-nurbs round-trips bit-identically (poles, weights, knots). 2. OCCT `D0/D1/D2` vs `eval/derivs` on 10 k random parameters of 200 random curves/surfaces ≤ 1e-11·max(1, D). 3. Lines, circles, ellipses, planes, cylinders, cones, spheres and tori from OCCT convert to exact NURBS (radius error ≤ 1e-12·r). 4. `nurbs_face` on a skinned patch gives a BRepCheck-valid face whose OCCT tessellation lies within 1e-6 mm of `eval`. 5. With OCCT ≥ 8.0.0p1, KH-15 Gordon results lie within 1e-4 mm of `GeomFill_Gordon` on the TiGL set (or the differences are explained in the PR). |
| KH-17 | `amg_brep::robust` framework: `RetryPolicy` presets, `validate` gate, `Attempt`/`RobustReport`, deterministic chain runner (deadline aborts), fuzzy ladder + glue + non-destructive in `robust_boolean`, `heal` levels with composed history, `POLICY_VERSION`, `HardenedKernel` decorator; boolean near-coincidence generator + proptests | KH-01, BREP-04, BREP-10 | P1 | Done | 1. On the BREP-04 boolean corpus plus 100 generated near-coincident cases (offsets 0…1e-4 mm, tangent cylinders, coplanar faces), `robust_boolean` gives valid `Ok` on ≥ 95 % of the generated cases with zero invalid `Ok`. Baseline raw OCCT and the improvement are recorded in `kernel-metrics.md`. 2. `exact_only` reproduces raw OCCT bit-identically. 3. Determinism: identical `.brep` bytes and `RobustReport` across two runs and across 1 vs 8 rayon threads. 4. A deadline expiry yields `Timeout` and never a later strategy's result (test with an injected slow strategy). 5. Healing history composition: a test feature filleting after `Unify` resolves names through the composed history (`ShapeHistory` test). 6. Every non-direct acceptance adds a warning. |
| KH-02 | Fillet corpus + harness: `robust::corpus` generators (`prism_vertical_edges` with exact volume oracle, `prism_mixed_edges`, `boolean_stack`, `radius_too_large`), ≥ 50 handmade cases, case schema, process-isolated harness (`kernel-harness` example / `amg-cli kernel harness`), report JSON, `docs/notes/kernel-metrics.md`, baseline files + smoke-subset CI test | KH-01, BREP-06 | P1 | Done | 1. ≥ 200 cases (≥ 120 synthetic from `seeds.toml`, ≥ 50 handmade committed, the rest harvested/owner under `AMG_TESTDATA_DIR` when present). 2. The exact-volume oracle agrees with a high-resolution tessellation volume within 1e-4 relative on 20 cases (validates the formula). 3. Baseline raw `MakeFillet` success, clean-failure, invalid-Ok and crash counts plus p50/p95 time are recorded in `kernel-metrics.md`. 4. The smoke subset (≈ 40 cases) runs in CI `golden` in < 2 min and fails when a baseline-passing case is broken on purpose. 5. An OCCT access violation in one case (injected) is reported as `Crash` and the run completes. |
| KH-03 | Fillet strategy wrapper + diagnostics: `robust::fillet::fillet` chain (design §4), failing-edge isolation (OCCT report, then ddmin), `max_radius`, `FilletDiagnosis` for SOL-05 | KH-02, KH-17, SOL-05 | P1 | Done | 1. Full-corpus success rate ≥ the raw `MakeFillet` baseline (no loss; owner 2026-11-28: the success-rate gain moves to KH-04 and KH-19, which own the remaining baseline failures). 2. Zero regressions (every baseline-passing case still passes) and zero invalid `Ok`. 3. 100 % of failures name ≥ 1 failing edge and a `FailureClass`. 4. On `radius_too_large`, `max_radius` is within 2 % of the analytic limit; on other failures `r̂` succeeds and `1.02·r̂` fails in ≥ 95 % of cases (else flagged `approximate`). 5. Proptest: 256 generated parts give valid `Ok` or a classified `Err`, never a panic. 6. Before/after table in `kernel-metrics.md`. |
| KH-04 | Analytic fast-path fillet: edge classification, exact blend surfaces (cylinder/torus/cone/pipe), trimming tools, General Fuse booleans with the fuzzy ladder, tangent chains; runs only after the direct `MakeFillet` attempt fails or is refused, before the rest of the KH-03 chain (owner 2026-11-29, QUESTIONS #105) | KH-03, KH-16, BREP-09 | P1 | Done | 1. ≥ 98 % success on the analytic-edge subset **without** 3-edge corners (tag `analytic & !corner3`). 2. Exact-oracle cases match volume within 1e-6 relative; all results BRepCheck-valid with `max_tolerance ≤ 1e-5 mm`. 3. p50 of the cases the direct attempt solves is unchanged vs KH-03 (their result and time are KH-03's); the fast path runs only after a direct failure or refusal (owner 2026-11-29, QUESTIONS #105). 4. Out-of-scope cases fall through unchanged (the chain result is bit-identical to KH-03 alone). 5. Zero regressions on the full corpus. |
| KH-19 | 3-edge corner patches: setback blends, G1 N-sided fill with OCCT `GeomPlate` and our own patch candidate, sewing; decides Open question 2 | KH-04 | P1 | Done | 1. ≥ 95 % success on the `corner3` subset (convex box corners, mixed convex/concave, unequal radii). 2. G1 deviation along patch boundaries ≤ 0.5° at 50 samples per boundary, G0 ≤ 1e-5 mm. 3. Both patch candidates are measured; the winner and its numbers are recorded in `kernel-metrics.md`, and Open question 2 is closed. 4. Zero regressions on the full corpus. |
| KH-05 | Loft corpus + harness: generators (`loft_translated`/`loft_similar_ruled` exact oracles, `loft_random_stack`, `loft_tangent_chains`, `loft_apex`, `loft_rails`, `loft_centerline`), ≥ 30 handmade classics, owner lofts (`$AMG_TESTDATA_DIR/kernel/loft/owner/`, QUESTIONS #7), failure-taxonomy label per case | KH-01, KH-02, BREP-15 | P1 | Done | 1. ≥ 150 cases (≥ 100 synthetic, ≥ 30 handmade; owner cases when supplied). 2. Each failing case is labelled with its failure class (preprocessing vs surface vs sewing vs validity). 3. Baselines for raw `ThruSections` and `MakePipeShell` are recorded in `kernel-metrics.md`. 4. Loft smoke subset in CI with its own baseline file. |
| KH-06 | Section preprocessing (`robust::loft::prepare`): validation, orientation, tangent-chain merge, twist-minimising start alignment, arc-length edge-count matching, point sections, user mapping, twist/crossing warnings, `LoftDiagnostics` | KH-05, KH-12, KH-13, KH-16 | P1 | Done | 1. Run on the corpus with KH-08's builder stubbed by `ThruSections` on the prepared wires, **zero** cases fail in the preprocessing classes (orientation, start vertex/twist, edge count, tangent chains, point sections). 2. Proptests: matched segment counts equal; arc length preserved within 1e-9 relative; user-mapped points correspond exactly; alignment invariant under cyclic relabelling and reversal of inputs. 3. Every `SectionProblem` variant has a fixture with the right section index. 4. `prepare` takes < 5 ms for 6 sections × 32 segments (dialog live preview). |
| KH-08 | Loft builder: `robust::loft::build` (prepare → `loft_surfaces` → faces → caps → sewing → solid → validation incl. self-interference), end conditions from adjacent faces (`CrossBoundaryField` impl), fallback chain (Own → ThruSections → PipeShell), `LoftOutput`, failure capture | KH-06, KH-14, KH-16, KH-17, BREP-09, BREP-10, SOL-01 | P1 | Done | 1. ≥ 98 % success on the loft corpus excluding rails/centerline cases. 2. 100 % of `Ok` results are BRepCheck-valid; closed sections give closed solids. 3. Sections reproduced within `fit_tol` (1e-5 mm); exact-oracle volumes within 1e-6 relative. 4. G1/G2 end conditions to adjacent planar/cylindrical faces measured on the B-rep: ≤ 1e-6 rad / ≤ 1e-5 relative. 5. `LoftReport` engine recorded; failures are captured as dumps. 6. Typical loft (≤ 6 sections × ≤ 8 edges) builds in < 100 ms (preview budget, S04) and < 300 ms including validation. |
| KH-18 | Loft rails + centerline in the builder: rail intersection and splitting, per-patch Gordon networks, centerline frames + intermediate sections, optional OCCT `GeomFill_Gordon` engine (OCCT ≥ 8.0.0p1) | KH-08, KH-15 | P1 | Done | 1. ≥ 98 % success on the full loft corpus including rails and centerline cases, with zero invalid `Ok`. 2. Rails reproduced within `fit_tol`; lateral faces watertight (sewing adds no tolerance above 1e-5 mm). 3. A rail missing a section gives `RailMiss` with indices. 4. Centerline lofts keep sections exact and show no twist flip (frame angle continuity ≤ 5° between neighbouring intermediate sections). |
| KH-09 | Upstream OCCT bug reports/patches for isolated issues found by the harnesses | KH-02 | P3 | Todo | Ongoing. Each report links a minimal Draw script or a C++ reproducer and its corpus case id; the list is kept in `kernel-metrics.md`. |
| KH-10 | **Phase 7:** Rust fillet engine, including G2 (curvature-continuous) blends as a continuity option (QUESTIONS #55; placeholder, refine into 1–3-day WPs before Phase 7) | KH-04, KH-19, KH-15 | P3 | Todo | 1. Beats KH-03 + KH-04 + KH-19 success rate on the full corpus with zero regressions. 2. G2 option: on constant and variable radius corpus cases the curvature across both blend boundaries is continuous (max jump < 1e-3 of the local 1/R on 50 samples per boundary), blend volumes match the exact-volume oracle where one exists, and G1 results are unchanged. |
| KH-11 | **Phase 7:** corpus-driven replacement of further OCCT ops (booleans, offset, SSI) with Rust (placeholder; refine before Phase 7) | KH-10 | P3 | Todo | each replacement beats OCCT on its corpus |
| KH-20 | Kernel speed for interactive solid ops: profile and speed up the OCCT boolean behind extrude-cut and the offset behind shell (parallel mode, fuzzy/glue options, local operation on the faces the tool touches, simple-offset path for previews where valid), with no change in results on the existing goldens | SOL-02, SOL-06, KH-17 | P1 | Done | 1. `budget/sol-extrude-cut` (100-edge profile into a 200-face body, full mode) median < 80 ms; today 121 ms, of which the boolean is about 105 ms. 2. `budget/sol-shell-preview` (100-face body) median < 100 ms; today 369 ms, of which `BrepKernel::shell` is 363 ms. 3. All BREP-04, BREP-07, SOL-02 and SOL-06 goldens still pass with the same tolerances, and `HardenedKernel` results stay deterministic. 4. Before/after numbers recorded in `kernel-metrics.md`, measured on an idle machine. |
| KH-21 | Kernel speed II (follow-up to KH-20, owner 2026-11-28): re-measure `budget/sol-extrude-cut` and `budget/sol-shell-preview` on an idle machine; for shell, patch OCCT `BRepOffset_Inter3d::ContextIntByInt`/`ConnexIntByInt` through a vcpkg overlay port (enlarge the context face for inward offsets or pre-filter its edges by box); for extrude-cut, a boolean that does not rebuild untouched faces | KH-20 | P2 | Todo | 1. `budget/sol-extrude-cut` median < 80 ms and `budget/sol-shell-preview` median < 100 ms on the idle reference machine. 2. All BREP-04, BREP-07, SOL-02 and SOL-06 goldens still pass with the same tolerances; `HardenedKernel` results stay deterministic. 3. The overlay patch is documented in `kernel-metrics.md` and proposed upstream (KH-09). |
| KH-22 | Shell on fully filleted parts (IO-20 finding): `filleted_box.step` with the top face removed fails in OCCT ("shell failed on 20 sub-shape(s)"); diagnose (offset of tangent-continuous blend faces, BRepOffset intersection), fix through the robust layer (pre-split, per-face offset with sewing, or a hardened retry policy), Fusion-parity target | SOL-06, KH-20 | P1 | Done | 1. Shell 1 mm, top removed, on `filleted_box.step` and on a modelled box with all edges filleted (r 1, 2, 5 mm; thickness below and above the radius) succeeds with a valid closed solid; volume matches an analytic or Monte Carlo reference within 0.5 %. 2. A `shell_filleted` corpus subset (≥ 10 parts) reaches ≥ 90 % success. 3. Zero regressions on the full corpus. 4. Timings recorded; shell previews stay jobs. |
| KH-23 | Fillet that never returns (FRM-11 finding, 2026-12-07): one OCCT `MakeFillet` call on the crease of S09's reference form C1, which ends inside the smooth surface, did not return within 25 s (2 mm on the unpacked solid, 3 mm on the packed one, tangent chain off); through `solid.fillet` it was stopped by hand after 9 minutes. `attempt_deadline` and cancel only work where OCCT polls its progress indicator, so the recompute job cannot be stopped. Find the loop; then reject such edges before the call, or patch a cancel check into that loop (vcpkg overlay port, as KH-21 plans), or both | KH-03, FRM-11 | P1 | Todo | 1. The two failing cases (C1 to B-rep, unpacked 2 mm and packed 3 mm) are regression tests: each ends in a valid solid or a `KernelError` naming the edge, within the attempt deadline + 1 s. 2. Cancelling a fillet of either case returns within 1 s. 3. A sweep of 0.5 to 8 mm in 0.5 mm steps on the C1 crease, packed and unpacked, has no call past its deadline + 1 s. 4. No regression on the KH-02 fillet corpus (same success rate and verdicts). |

Status values: `Todo`, `Refining`, `Ready`, `In progress (agent/branch)`, `Review`, `Done`, `Blocked (reason)`.
KH-01 (Phase 1 background) and KH-07 (`amg-nurbs`, not gated by ADR-002) are specified first and
can start as soon as the spec is `Ready` and their deps are `Done`. Every other KH WP except KH-12..KH-15
touches OCCT through `amg-brep`, and that gate is cleared (2026-10-20).

**Proposed phase placement** (roadmap change requested; see report):
- Phase 1, lane-A background: KH-01, KH-07.
- Phase 2: KH-12, KH-13, KH-16, KH-17, KH-02, KH-03, KH-05.
- Phase 3: KH-14, KH-15, KH-04, KH-19, KH-06, KH-08, KH-18 (the loft builder lands with SOL-11).
- Ongoing from Phase 2: KH-09.
- Phase 7: KH-10, KH-11.

## Testing
- **`amg-nurbs` unit tests:** P&T worked examples (Ex. 2.3 basis, Ex. 9.1 interpolation),
  analytic conics and quadrics, finite-difference derivative checks, and one table-driven
  test per error variant.
- **`amg-nurbs` property tests** (proptest, fixed CI seed, 512 cases each):
  - shape invariance of every knot op;
  - affine invariance (transform poles = transform points);
  - reverse ∘ reverse = id;
  - split + join = id;
  - interpolation reproduces its data;
  - fit error ≤ tol;
  - closest point ≤ sampled minimum;
  - determinism (two runs give identical `to_bits`).
- **Differential oracles:** curvo 0.3.3 (dev-dep) for eval, knot ops and closest point;
  OCCT `Geom_BSpline*` and `GeomFill_Gordon` in `amg-brep` tests (KH-16).
- **Golden corpora:**
  - `testdata/kernel/{fillet,loft}` (committed handmade cases + seed lists);
  - `$AMG_TESTDATA_DIR/kernel/…` (owner/harvested, skipped when absent, through
    `amg_testkit::testdata`);
  - baselines in `tests/golden/kernel/*-baseline.toml`;
  - CI `golden` job runs the smoke subsets.
- **Robustness proptests** (robustness note §7): fillet/boolean/loft give a valid `Ok` or a
  classified `Err`, never a panic or an invalid `Ok`; determinism across thread counts;
  dump → replay round trip.
- **Process isolation:** the harness runs OCCT in worker processes. Crashes are counted, not
  fatal.
- **Fusion comparison:** owner loft cases record how Fusion failed (QUESTIONS #7). KH-08/KH-18
  report per case whether we succeed where Fusion failed.

## Performance targets
| Item | Target | Protects |
|---|---|---|
| `amg-nurbs` cubic curve point / bicubic point + 1st derivs | < 60 ns / < 250 ns | loft preview, Phase 7 fillet engine |
| compat + skin, 6 sections × 8 segments (exact / approximated) | < 2 ms / < 10 ms | loft preview < 100 ms (S04) |
| Gordon 5×5 network | < 20 ms | loft with rails preview |
| `loft::prepare` 6 × 32 segments | < 5 ms | live correspondence lines in the dialog |
| `loft::build` typical (≤ 6 × ≤ 8) | < 100 ms preview, < 300 ms with validation | recompute < 500 ms (vision) |
| Fillet analytic fast path | p50 ≤ raw `MakeFillet` p50 | recompute < 500 ms |
| Strategy chain on success (direct accepted) | ≤ raw op + validation (< 5 % overhead) | recompute |
| `RecordingKernel` in `OnFailure`, successful call | < 1 µs overhead, no I/O | everything |
| Smoke harness (≈ 40 + 40 cases) | < 2 min in CI | developer loop |

## Open questions
1. Owner: any old Fusion files whose lofts failed? Export their section sketches (DXF/STEP) for KH-05.
   **Answered 2026-10-20:** yes, private, supplied later (before KH-05). Section sketches and rails
   (DXF/STEP) plus a note on how Fusion failed go under `$AMG_TESTDATA_DIR/kernel/loft/owner/`
   (S00 Open question 2); not committed.
2. Own N-sided corner patch vs OCCT `GeomPlate` for KH-19 (moved from KH-04). Decided on corpus
   results inside KH-19 (Done-when 3). Not an owner question.
   **Closed 2026-12-02 (KH-19): the own patch.** On the 19 corpus cases with three-edge corners
   (41 corners) the own patch passes G0 ≤ 1e-5 mm and G1 ≤ 0.5° at 50 samples per edge on all
   19 (worst G0 1.1e-7 mm; G1 0.0009° to the faces around, 0.22° between its own quads), at a
   p50 of 0.3 s per corner (p95 0.38 s). `GeomPlate` (`BRepOffsetAPI_MakeFilling` through `fill_patch`,
   its defaults) passes on none: gaps 1.1e-4 … 2.8e-3 mm and normal angles 0.23 … 1.9° along the
   boundary. `corner::DEFAULT_PATCH = Own`; numbers in `kernel-metrics.md` (KH-19).
3. **(owner, proposed for QUESTIONS.md)** Automatic fuzzy-tolerance escalation cap: may recompute
   escalate up to **1e-3 mm** on its own, showing a health warning (recommended; far below
   FFF/MSLA resolution)? Or should it stop at 1e-5 mm and require an explicit "try harder"
   above that? Affects KH-17 defaults (`RetryPolicy::recompute`).
   **Resolved 2026-10-20 (owner, QUESTIONS #40):** auto up to 1e-3 mm with a health warning
   (`tol_cap` default 1e-3 mm, as specified).
4. **(architecture, proposed ADR change)** The architecture allow-list keeps `amg-sketch` and
   `amg-subd` from depending on `amg-nurbs`. S09 FRM-06 (SubD→NURBS) should build on
   `amg-nurbs` (ADR-013 "NURBS math shared later by Form"), so `amg-subd → amg-nurbs`
   should be allowed. `amg-sketch → amg-nurbs` would let SK-08 reuse evaluation and fitting,
   but S03 is `Ready` with its own `BSpline2`. Recommendation: allow `subd → nurbs` now and
   leave sketch as is.
   **Resolved 2026-10-20 (owner, QUESTIONS #41, #42):** `amg-subd → amg-nurbs` allowed;
   `amg-sketch` unchanged. Applied in architecture §Crates and the layering test allow-list.
5. Tangent-merge angle threshold for loft sections (provisional `1e3 × Tolerance::angular` =
   1e-6 rad). It may need to be looser (about 1e-4 rad) for DXF-imported sketches. KH-06 measures
   on the corpus and records the value.
   **Measured 2026-11-30 (KH-06):** the loft corpus joints are G1 within 2.1e-14 rad or corners of
   at least 0.162 rad, so `MERGE_ANGLE` stays 1e-6 rad. DXF-imported sketches are not measured
   yet (no such cases).
6. **Resolved 2026-10-20 (owner, QUESTIONS #27):** the vcpkg baseline bump to a tag shipping
   OCCT 8.0.1 (R15) is scheduled as S00 WP FND-13, before BREP-01. KH-16 and KH-18 can rely on
   the 8.0.1 Gordon engine once FND-13 is Done.

## Refinement log
### 2026-10-20 — S20 refinement (lane A agent)
- **Read:** AGENTS, vision, architecture, ADRs (002 amended, 009, 012, 013, 014), roadmap,
  QUESTIONS (answers binding: #7 owner lofts, #9 testdata hybrid, #19 licence rule), S00, S01,
  S03, S04, S07 Interfaces/requests, S02 Draft (being refined in parallel, so S20 only
  *requests* from it: §Interfaces R1–R17). The final pass was aligned with the parallel S02 draft
  of the same day: its WP numbering (BREP-12 infra, BREP-15 raw loft/pipe, BREP-03 face builders),
  `JobCtx`, `geom::*` types, and the `HardenedKernel` decorator S02 §10 expects. R1–R5 and R7–R13
  are already taken up there; R14–R17 stay open.
- **Build vs reuse (crates.io 2026-10-20), decision: build:**
  - `curvo` 0.3.3: MIT, 99 releases since 2024-04, last 2026-10-19. Exact knot-union loft, no
    end conditions or Gordon, `anyhow` errors, nalgebra in the public API.
  - `truck-geometry` 0.5.0: Apache-2.0, crates.io release 2024-09-20 while the repo stays
    active, cgmath.
  - `monstertruck-geometry` 0.4.1: Apache-2.0, 2026-09-19. Its Gordon uses uniform
    intersection parameters and a degree-1 tensor term, and it panics on bad input.
  - `brepkit-math` 4.2.2: AGPL-3.0-only.
  - curvo stays as a pinned dev-dependency oracle. TiGL (Apache-2.0) is the reference for
    Gordon networks and supplies its `CurveNetworks` test data. Details:
    `docs/notes/nurbs-library.md` §2.
- **OCCT finding:**
  - 8.0.0p1 (2026-06-17) added a reworked `GeomFill_Gordon` / `GeomFill_NetworkSurface`.
  - 8.0.1 (2026-07-30, the current vcpkg port) made fillet reconstruction thread-local and
    improved Gordon and UnifySameDomain/ShapeFix robustness.
  - Request R15: S02 should bump the pin from 8.0.0 to 8.0.1. With 8.0.0 the OCCT Gordon engine
    and oracle are skipped.
- **New design notes:** `docs/notes/nurbs-library.md`, `docs/notes/kernel-robustness.md`.
  `kernel-metrics.md` stays a KH-02 deliverable.
- **New robustness framework WP KH-17:** validation gate, deterministic chains (deadline
  aborts), fuzzy ladder with cap, healing levels with composed history, policy presets,
  `POLICY_VERSION` in the cache salt. It covers the "tolerance escalation / ShapeFix / retry"
  strategies the Draft only mentioned.
- **WP split (IDs kept stable, new IDs from KH-12):**
  - KH-07 split into KH-07 (core, eval, analytic), KH-12 (knot ops), KH-13 (fitting, closest
    point), KH-14 (compatibility, skinning, end conditions) and KH-15 (Gordon, RMF,
    centerline).
  - KH-16 added for amg-nurbs ↔ OCCT conversion and faces.
  - KH-04 split: corner patches → KH-19.
  - KH-08 split: rails/centerline → KH-18.
  - KH-10/11 marked as placeholders to refine before Phase 7.
- **Deps changed:**
  - KH-01 now needs BREP-02 + BREP-12 + BREP-04 (+FND-04) instead of BREP-01, because it needs shapes,
    indices and at least one real op. `.brep` I/O is requested in BREP-02 (R1).
  - KH-03 adds KH-17.
  - KH-05 adds KH-02 (harness reuse).
  - KH-06 now uses KH-12/13/16 instead of SK-06. Sections arrive as wires/faces, and SK-06 is
    only needed by SOL-11.
  - KH-08 adds KH-14/16/17.
- **Design decisions:**
  - one lateral patch per matched segment, with one global v-parametrisation, so shared
    boundaries are bit-identical;
  - shared corner end-derivatives;
  - `fit_tol` 1e-5 mm and ≤ 200 poles for approximate compatibility;
  - end-condition fields through the `CrossBoundaryField` trait, so amg-nurbs stays OCCT-free;
  - exact-volume oracles for fillet and loft generators;
  - a process-isolated harness;
  - the regression baseline is "no baseline-passing case may fail", stronger than a rate.
- **Owner/architecture questions proposed** (not written to QUESTIONS.md by this agent): Open
  questions 3 and 4.
- Status Draft → Refined.

### 2026-11-09 - owner answers moved in
- QUESTIONS #55: G2 fillets are needed; added to Design §7 and KH-10 (scope and Done-when 2). S04 SOL-05 ships G1 and points here.

### 2026-11-17 - KH-01 failure capture landed (lane A)
- **Landed in `amg-brep`:** `pub mod capture` (`info`, `op`, `recorder`, `recording`,
  `replay`, `time`); `tests/capture.rs` with the fault-injecting decorator
  `tests/common/fault.rs`; criterion bench `benches/capture.rs`; example `kernel-replay`
  (`replay [--validate] [--isolated]`, `list`, `recover`, `promote`). New `amg-brep` deps
  `blake3` and `serde_json` are already workspace deps listed in `THIRD_PARTY.md`.
- **Dump format:** `<dir>/<UTC>_<op>_<hash8>/manifest.json` (schema 1, `deny_unknown_fields`,
  20 keys) + `inputs/<n>.brep` (text BRep). Dedup key = blake3 over the op JSON and the input
  bytes; a repeat bumps `count`/`last_utc`. Retention prunes least recently seen dumps until
  `max_dumps` and `max_bytes` both hold (never the dump just written). `WriteAhead` writes to
  `pending/<hash8>-<pid>-<seq>/` holding an OS file lock (`File::lock`), so
  `recover_pending` skips dumps of calls still running in another process.
- **Done-when evidence** (OCCT 8.0.1, `--features occt`):
  1. 19 forced failures, one per `KernelOp` variant (boolean solid+face fuse ->
     `BOPAlgo_AlertBOPNotAllowed`/`NotDone`; injected `OpFailed` in `mirrored`/`section`;
     argument errors; self-intersecting revol -> `OcctException`), all schema-1 valid.
     **Deviation:** no fillet op exists yet (BREP-06), so the "too-large fillet radius" case
     is not possible; BREP-06 adds the `Fillet` variant and that case.
  2. 19/19 dumps `Reproduced` when replayed in a child process (`replay_in_child`).
  3. 20 parts (11 `testdata/brep` fixtures + 9 boolean/sweep results) + 200 generated
     boolean parts: all 6 513 face/edge fingerprints survive text `.brep` write -> read.
     **Deviation:** no STEP reader exists yet (BREP-13) and `testdata/` has no STEP files,
     so the fixtures stand in for "20 STEP parts". A forced re-index (ids rotated in the
     manifest) restores the ids by fingerprint and reports `reindexed_by_fingerprint`; a
     fingerprint without a unique match is `CaptureError::Unmatched`.
  4. A child process aborting inside `make_sphere` (`WriteAhead`) leaves `pending/`;
     `recover_pending` turns it into a `Crash` dump that reproduces as `Crash` in a child and
     replays as `NowSucceeds { valid: true }` on the real kernel. A pending dump with a held
     lock is left alone.
  5. The same failing boolean twice = 1 dump, `count = 2` (also across a recorder restart);
     `max_dumps = 3` and `max_bytes` pruning tested.
  6. Successful calls create no directory or file (100 000 guarded calls + 1 000 real ops).
     Criterion: `budget/capture-on-failure-overhead` 36.6 ns vs `capture/direct-ok` 5.3 ns
     (about 31 ns overhead, budget 1 us); `make_box` 29.1 us direct vs 29.7 us recording.
- **Interface deviations from the sketch above:** `KernelOp` covers the ops that exist
  (primitives, planar faces/polygon, face, wire, prism, revol, mirrored, boolean, split,
  section, interference, plane_section, project_edges, tessellate); read-only queries are
  forwarded without capture. `SubShapeGeom` is KH-01's own (class, measure, centroid, bbox)
  until BREP-05 provides S02's; `EdgeRecord.geom` and the `faulty` fingerprints are
  `Option`. `FailureClass::InvalidInput` added (argument errors). `ReplayOpts` has only
  `validate` (`robust` comes with KH-17); `Attempt` is a placeholder KH-17 replaces with
  `robust::Attempt` keeping the field names. Added `replay_in_child`, `child_report_line`,
  `read_manifest`, `Manifest`, `DumpContext`, `FailureRecorder::dumps`,
  `RecordingKernel::with_tolerance`. `CaptureError` adds `Unmatched`, `Child`, `InvalidId`.
- **Leftovers:** `amg-cli kernel replay|promote` subcommands (lane E, thin wrappers over
  `capture::{replay, replay_in_child, promote}`; see Interface changes); the fillet case of
  Done-when 1 with BREP-06; the STEP part set of Done-when 3 once BREP-13 reads STEP; wiring
  `RecordingKernel` + `recover_pending` at app startup (app/lane D).

### 2026-11-18 - KH-07 amg-nurbs core landed (lane A)
- **Landed** in `crates/amg-nurbs` (deps: `amg-core`, `serde`, `thiserror`, `smallvec` 1.16.3;
  dev: `curvo =0.3.3`, `criterion`, `proptest`, `approx`, `serde_json`): sealed `CtrlPt`
  (`Point2`/`Point3`), `KnotVector` (validation, `bezier`, `clamped_uniform`, knots/mults both
  ways, `domain`, A2.1 `find_span`, `multiplicity`, `is_clamped`, `reparametrized`, `greville`),
  `basis::{basis_funs, ders_basis_funs}` (A2.2/A2.3), `Grid`, `NurbsCurve` (eval A4.1/A4.2,
  `derivs` A3.2/A4.2 up to order 4, start/end, `is_closed`, `reversed`, `reparametrized`;
  3D: `transformed`, `bbox`, `curvature`, `torsion`, `planarity`), `NurbsSurface` (eval A4.3,
  `derivs` A3.6/A4.4 up to order 2, `normal`, `iso_curve`, `boundary`, `reversed`, `transposed`,
  `transformed`, `bbox`), `analytic` (line, A7.1 circle arc, ellipse arc, plane patch, extrusion,
  ruled with equal knots, A8.1 revolution, cylinder, cone, sphere, torus), `NurbsError` +
  `Diagnostic` hints, `CurvePoint`/`Continuity`/`SurfacePoint` types.
- **Measured** (tests print them): Ex. 2.3 basis exact to 1e-15; partition of unity 1.1e-15;
  circle radius error 5.9e-16·r; sphere / torus ≤ 1.7e-15·R; FD derivative check ≤ 9.5e-8
  relative; circle tangent/curvature/torsion 5.2e-15; curvo on 1000 curves + 1000 surfaces
  (degree 1–7, half rational): points ≤ 6.2e-16·max(1, D), first derivatives ≤ 1e-14 relative.
  Benchmarks (criterion `benches/eval.rs`, asserted under `AMG_STRICT_TIMING=1`; shared machine
  at 46–60 % CPU load from other workers): cubic point 27–30 ns (< 60), bicubic point + first
  derivatives 185–238 ns (< 250), rational sphere point + normal 234–274 ns (< 400). Re-measure
  on an idle machine; bicubic + d1 has the least margin.
- **Decisions / deviations:**
  - Evaluation clamps parameters into the domain (no `OutOfDomain` on the hot path);
    `derivs` clamps the order (curve 4, surface 2: `MAX_CURVE_DERIV`, `MAX_SURFACE_DERIV`).
  - Clamped means end multiplicity exactly `degree + 1`; interior multiplicity ≤ `degree`
    (`InvalidKnots` otherwise). Weight/pole length mismatches and grid size mismatches are
    `Degenerate(..)` (no dedicated variant). `KnotVector::new` also rejects an empty range.
  - Arcs (and so cylinders, cones, revolutions, spheres, tori) have the knot domain
    `[0, |sweep|]`; lines and plane patches `[0, 1]`; cylinder/cone height v ∈ `[0, 1]`.
    Revolution: u = rotation, v = profile; quadric normals point outward. Torus requires
    `0 < minor < major`.
  - `Deserialize` for curves, surfaces and grids is hand-written so it re-validates (same
    serde shape as the derive).
  - `NurbsSurface::normal` steps toward the domain centre at collapsed edges (sphere poles).
  - Space-curve check of Done-when 3 uses the twisted cubic: a circular helix has no exact
    NURBS form (an interpolated helix arrives with KH-13).
  - Evaluators use stack buffers sized 4 / 8 / 26 by degree (`basis::with_cap!`).
- **Left for later WPs (signatures in Interfaces, not yet implemented):** KH-12 curve/surface
  knot ops (`insert_knot`, `refine_knots`, `remove_knot`, `elevate_degree`, `split`,
  `segment`, `join`, `bezier_segments`, `continuity_at`, `KnotVector::union`/`missing_from`);
  KH-13 `arc_length`, `param_at_length`, `closest_point` (curve and surface). `ruled` on
  non-matching knots returns `Incompatible` until KH-12/KH-14 add compatibility.
  `nalgebra` not needed yet (no dense solves in KH-07).

### 2026-11-26 - KH-20 added (owner decision)
- SOL-02 Done-when 6 (extrude-cut 121 ms vs 80 ms) and SOL-06 Done-when 8 (shell preview 369 ms vs 100 ms) missed only inside OCCT (`BRepAlgoAPI_Cut` about 105 ms, `BRepOffset_MakeOffset` 363 ms). The owner accepted both misses and closed the two WPs; the budgets move to the new KH-20. Measurements are in the SOL-02 and SOL-06 entries of S04 and in the handoff reports.

### 2026-11-28 - KH-17 robustness framework landed (lane A)
- **Landed in `amg-brep`:** `pub mod robust` with `POLICY_VERSION = 1` (moved from `kernel.rs`;
  `amg_brep::POLICY_VERSION` re-exports it, so `kernel_version()` is now `…;policy-1`),
  `RetryPolicy` and its four presets (robustness note §2.6 table), `HealLevel`, `Validation`,
  `StrategyId`, `Rejection`, `AttemptOutcome`, `Attempt`, `RobustReport`, `RobustOutput`,
  `RobustCtx`, `RobustError` (+ `Diagnostic`), `validate`, `robust_boolean`, `robust_split`,
  `heal`, `HardenedKernel`; submodules `robust::chain` (the chain runner) and `robust::corpus`
  (the near-coincidence generator). Tests `tests/robust.rs` (9) plus 15 unit tests, the
  `HardenedKernel` forwarding test in `tests/api_contract.rs`, bench `benches/robust.rs`,
  `docs/notes/kernel-metrics.md` (created; notes README status updated). No new dependency.
- **Chain rules as built:** strategies run in a fixed order through `chain::Chain`. Each
  attempt gets a `JobCtx` whose token is a child of the caller's. A process-wide deadline
  thread cancels it when `attempt_deadline` passes. An expiry (or an attempt that returned after
  the deadline) aborts the chain with `Timeout`, and later strategies are never built. Argument
  errors, `BackendUnavailable` and `Cancelled` stop the chain at once. `max_attempts` counts
  the direct attempt. The final error carries the direct attempt's class.
- **`robust_boolean` order:**
  1. `Direct` (the caller's `BoolOpts`).
  2. `Fuzzy { rung }` for each ladder value above `base.fuzzy` and at most
     `min(tol_cap, 1e-3 × shortest input edge)`.
  3. From the second rung on, `Glue { rung }` (`Glue::Shift`) when the operands have
     coincident planar or cylindrical faces within the rung. KH-17 detects this itself from
     `Shape::surface` plus face boxes, as R6 allowed.
  4. `Heal(level)` for `Light ..= policy.heal`: operands healed at that level, the op with the
     base options, the healing history composed per operand (`robust::compose_operands`).

  Gate per attempt:
  - `require_solid` when every operand is a solid body;
  - tolerance cap `max(input tolerance, min(cap, 10 × fuzzy))`;
  - volume bounds for solid operands (`V(∪) ∈ [max Vᵢ, ΣV]`, `V(A∖B) ≥ V(A) − V(B)`,
    `V(∩) ≤ min`), 1e-3 relative slack plus `2 × fuzzy × operand area`.

  Every non-direct acceptance adds a report warning; a rung above 1e-5 mm adds a second one.
- **Done-when evidence** (OCCT 8.0.1, `--features occt`; tables in `kernel-metrics.md`):
  1. Met. BREP-04 corpus, 131 result cases: raw and robust both 131 valid. 100 generated
     near-coincident cases (10 families, offsets `0…±1e-4` mm, tilts up to 1e-3 rad, analytic
     volume oracles):
     - raw OCCT: 99 "valid" `Ok`, 1 invalid `Ok` (`BadOrientationOfSubshape`) and 3 valid
       `Ok`s with tolerances of 1.4e-3, 3.3e-2 and 5.4e-2 mm;
     - `robust_boolean` (`recompute`): **99 valid `Ok` (99 %), 0 invalid `Ok`, 0 above the
       cap, 1 classified `ToleranceTooLarge` error**; 3 non-direct acceptances;
     - usable results 96 → 99.

     Proptest `near_coincident_booleans_are_valid_or_classified` (48 cases): valid `Ok` or a
     classified `Err`.
  2. Met. `exact_only` is byte-identical (text `.brep`, history, warnings) to the raw op on all
     136 corpus cases and 97 of the 100 generated cases. The other 3 are the raw results above
     the 1e-3 mm cap, which the gate refuses (the test asserts these are gate rejections only).
  3. Met. 119 inputs (3 of them non-direct) give identical bytes, history and
     `RobustReport::without_timing()` over 3 runs on 1- and 8-thread rayon pools.
  4. Met. A real 1030-face cut (about 10 s) under a 300 ms deadline gives `Timeout` after
     341 ms (through `Chain`; the succeeding strategy behind it never runs) and after 568 ms
     (through `robust_boolean`). `HardenedKernel` reports it as `OpFailed`. A unit test with a
     cooperative slow closure covers the same without OCCT.
  5. Met (`healing_history_composes_through_unify_and_a_fillet`). Two fused boxes (10 faces,
     split top and front) → `robust::heal(Unify)` (attempts `Heal(Light)`, `UnifySameDomain`,
     6 faces) → a 2 mm fillet on the merged front-top edge. The composed history maps both top
     pieces to the trimmed top face (160 mm², +z) and both edge pieces to the
     `FilletBlend` face.
  6. Met (`non_direct_acceptances_warn`, plus an assertion over both corpora): with an injected
     exact-boolean failure, `Fuzzy { rung: 0 }` is accepted with 1 warning (2 for a 1e-4 rung,
     "above 1e-5 mm"). `HardenedKernel` adds `KernelWarning::Strategy { name: "fuzzy", .. }` for
     `boolean` and `split`. A direct acceptance adds none.
- **Performance** (S20 target "direct accepted ≤ raw + validation, < 5 %"; criterion): blind
  hole raw 1.66 ms, raw + gate 2.87 ms, robust 2.93 ms (+2.2 %); 202-face plate cut 409 / 687 /
  704 ms (+2.4 %). A per-attempt watchdog thread and an eager operand-area sum had cost +15.7 % /
  +7.3 %; both were removed.
- **Deviations from the Interfaces sketch:**
  - `RobustError` gains `error: Option<Box<KernelError>>`, the direct attempt's kernel error
    (boxed to keep `Result` small), so `HardenedKernel` returns the kernel's own error.
  - `StrategyId::Custom(u8)` added for injected strategies.
  - Additive helpers: `StrategyId::name` + `Display`, `Rejection::class` + `Display`,
    `HealLevel::ladder`, `Validation::with_cap`, `RobustCtx::new`,
    `RobustReport::{without_timing, dump_attempts}`, `FUZZY_WARN_ABOVE`,
    `robust::{identity_history, compose_operands}`, `HardenedKernel::{with_tolerance, inner,
    policy}`, and `robust_split` (the decorator also routes `split`).
  - `capture::Attempt` stays as the dump form (manifest schema 1 unchanged), with
    `From<&robust::Attempt>`, instead of being replaced.
  - `Validation::require_solid` relies on BRepCheck's shell check for closure when `brepcheck`
    is on. A topology-only free-edge scan miscounted the line-contact edge OCCT embeds in a face
    (corpus `tangent_cyl_on_box_fuse`); the scan only runs with `brepcheck` off. An empty
    result passes.
  - `HealLevel::Full` is `Unify` + `sew` at `tol_cap` with `make_solid` (sewing's solid step
    already orients through `ShapeFix_Solid::SolidFromShell`); no separate `ShapeFix_Solid`.
  - Attempts run with `JobCtx::with_token(child)`, so there is no progress inside an attempt;
    the chain reports progress per attempt on the caller's context. `amg-jobs` has no public
    way to derive a context with a child token that keeps the job's progress.
  - `HardenedKernel::fillet` forwards unchanged until KH-03's `robust::fillet::fillet`. Not
    wired into `amg-features`; it is opt-in.
- **Findings:** OCCT 8.0.1 already handles plain near-coincidence. Of the 10 families, only
  shifted coplanar copies (an invalid orientation) and slightly skewed coaxial cylinders
  (results with tolerances up to 5.4e-2 mm that BRepCheck accepts) go wrong. So the gate's
  tolerance cap matters as much as the ladder. `Full` healing does not recover the one
  remaining case.
- **Leftovers:** KH-03 routes `HardenedKernel::fillet`; wiring `HardenedKernel` into the
  recompute context (later WP); harvested tracker shapes for the corpus (BREP-04 leftover);
  progress inside attempts (an `amg-jobs` addition, see Interface changes); a corpus case
  where only the `Heal` strategies succeed (none of the 236 cases needs them, so that path is
  covered by `compose_operands` unit tests and the attempt log of a failing case).

### 2026-11-28 - KH-12 amg-nurbs knot operations landed (lane A)
- **Landed** in `crates/amg-nurbs` (no new dependency): crate-private kernels on homogeneous
  points in `knot_ops` (A5.1 insertion, A5.4 refinement, A5.6 decomposition, A5.8 removal,
  A5.9 elevation + a blossom fallback, see below); curve API in `curve_ops` (`insert_knot`,
  `refine_knots`, `remove_knot`, `elevate_degree`, `bezier_segments`, `split`, `segment`,
  `join`, `continuity_at`); surface API per direction in `surface_ops` (`insert_knot` A5.3,
  `refine_knots` A5.5, `elevate_degree` A5.10, `split`, and `bezier_strips` A5.7, added to
  Interfaces); `KnotVector::union` / `missing_from`. The surface methods are on
  `NurbsSurface<P>` (superset of the `NurbsSurface3` impl in Interfaces). Surface knot removal is
  not in Interfaces and was not added.
- **Measured** (tests print them; 512 proptest cases each, 1000 samples per curve, 32 × 32 per
  surface): insertion, refinement, elevation, decomposition, split + join and segment keep the
  shape within 8.7e-16·max(1, D) (curves) and 5.1e-16·max(1, D) (surfaces), budget 1e-12.
  Removal: insert + remove round trip 4.2e-16·max(1, D) at `tol` = 1e-9·max(1, D), pole count
  restored every time; approximate removal of perturbed curves stays within `tol` (worst
  deviation/tol 0.90 over 118 removals). Bézier form (every interior knot raised to
  multiplicity p) elevated by k and cleaned by `remove_knot` gives exactly the pole count and
  knots of the elevated original, shape 1.0e-15·max(1, D). curvo 0.3.3: refinement on 1000
  random curves 5.0e-16·max(1, D); elevation on 1000 curves 2.8e-16·max(1, D) (see curvo note).
  Benchmarks (`benches/knot_ops.rs`, `AMG_STRICT_TIMING=1` passed; machine shared with another
  worker): refine 20 knots into 50 poles 1.1–1.2 µs (< 10), elevate 3→5 of 50 poles 3.1–3.2 µs
  (< 20); the blossom elevation path on uneven knots 17.8 µs (no budget).
- **Decisions / deviations:**
  - **A5.9 accuracy on uneven knots.** Its knot-removal step extrapolates by about the ratio of
    neighbouring spans: measured on 20 000 random curves the error stays below 0.006·ε up to
    ratio 4 but reaches 1e5·ε at ratio 2000. `elevate_degree` therefore uses A5.9 when every
    neighbouring-span ratio is ≤ 4 and otherwise an equivalent path: A5.6 decomposition, Bézier
    elevation (both convex), then each pole is the blossom of the elevated piece with the least
    extrapolation in its support. Same knots and pole count; ≤ 0.003·ε on all 4000 test curves.
  - **A5.8 removal** removes one copy per pass, and the redundant (checked) equation goes where
    the left/right recurrences amplify rounding least instead of the middle. Re-inserting the
    knot reproduces every other old pole exactly, so the per-pass residual bounds the deviation
    (rational: scaled by `(1 + |P|max) / w_min`, eq. 5.30). Copies are removed while the summed
    bounds stay ≤ `tol`. The book's middle placement lost 1e-10·D next to near-coincident knots
    (a span 1e-5 of its neighbours) and needed `tol` up to 1e-3·D to remove exact copies there.
  - Parameters within 1e-12 (relative to the domain scale) of an existing knot snap onto it in
    insert / refine / split / remove / `continuity_at` (shape-preserving; avoids zero-length
    spans). `insert_knot` caps the multiplicity at the degree; domain ends are no-ops for
    insert / refine. `refine_knots` sorts its input; `InvalidKnots` if a multiplicity would
    exceed the degree; `OutOfDomain` for non-finite or outside values.
  - `split` / `segment` keep the parameters; the halves share the split pole bit-identically.
    `join` elevates the lower degree, shifts `other` to start at `self`'s end (keeping its
    parameter length), keeps `self`'s end pole at the joint and scales `other`'s weights to
    match the joint weight. `Incompatible` for a gap > `tol.linear`.
  - `continuity_at`: ends → C0, non-knots → Cn; at knots, tangent angle (unit-vector chord) and
    derivative / curvature vectors compared within `tol.angular` (relative); multiplicity
    ≤ degree − 3 is Cn without numerics; G2-but-not-C1 joints report G1 (enum order).
  - `KnotVector::union` keeps `self`'s value for knots within `tol`; `missing_from` emits
    `self`'s value for matched knots so insertion raises multiplicities without near-duplicates.
  - **Done-when 3 reading:** a single Bézier segment elevated by k has p + k + 1 poles and no
    interior knot, so nothing can be removed. The test uses Bézier-form inputs (each interior
    knot at multiplicity p, i.e. `bezier_segments` joined) and checks that elevation followed by
    removal gives the pole count of the elevated original. It also checks that a single Bézier
    segment gains exactly k poles. Owner: say if another reading was meant.
  - **curvo 0.3.3 `try_elevate_degree` has bugs:** it allocates `n + t + 3` poles and never
    truncates (the result is zero-padded), it panics when more are needed, and for t ≥ 2 it
    underflows `i - degree_inc` (a panic with overflow checks). With interior multiplicities
    ≤ p − 2 it also returns non-positive weights or a curve off the input in part of the cases
    (1000 general curves: 605 match ours within 3.6e-16·max(1, D), 286 panic or are degenerate,
    109 drift; cause not traced). The Done-when 4 oracle elevates with curvo one degree at a
    time (the result is unique for a knot vector), reads the valid prefix, and uses ≤ 4 spans
    with interior multiplicity p − 1 or p: 0 of 1000 excluded. General knots are covered by the
    shape proptests.
- **Tests:** `tests/knot_props.rs` (Done-when 1–3 proptests + a deterministic `measured_worst`
  sweep), `tests/knot_ops_oracle.rs` (Done-when 4), `tests/knot_ops_unit.rs` (error table,
  continuity classes, join / segment, circle decomposition, surface split / strips), unit tests
  for `union` / `missing_from`, `benches/knot_ops.rs` (Done-when 5). The amg-nurbs suite runs in
  about 1.5 s under nextest.
- **Left for later WPs:** surface knot removal (not in Interfaces; KH-14 compatibility only needs
  insertion / elevation); A5.9 itself was not made adaptive (the fallback covers it).
  No golden files: knot ops produce no persistent geometry, and the proptests compare against
  the input shape directly.

### 2026-11-28 - KH-20 kernel speed for extrude-cut and shell (lane A)
- **Profiled first.** A new env-gated phase tracer in the shim (`AMG_OCCT_PROFILE=1`, below)
  recorded where the time goes; tables are in `kernel-metrics.md`.
  - Extrude-cut (`budget/sol-extrude-cut`, ~122 ms before, under load): the OCCT boolean
    ~88 ms (intersection 38, building the result 50, of which splits of solids 23 with the
    inverted-solid checks), `unify_same_domain` ~22 ms, the rest in the feature (tool,
    history composition, naming).
  - Shell (`budget/sol-shell-preview`, ~313 ms): `BRepOffset_Inter3d::ContextIntByInt`
    207 ms and `ConnexIntByInt` 91 ms. Inward, `ContextIntByInt` intersects the bounded
    removed face (98 edges) with every enlarged offset face through a full
    `BOPAlgo_PaveFiller` per pair. `BRepOffset_Tool::Inter3D` takes its analytic plane path
    only for unbounded faces, and OCCT enlarges the removed face only when `offset > 0`.
    Outward, the same shell takes 73 ms.
- **Landed in `amg-brep` / `amg-occt-sys`.** Every change gives byte-identical results.
  1. `unify_same_domain` skips `ShapeUpgrade_UnifySameDomain` when no face or edge pair could
     merge (`could_unify` in `occt_heal.cpp`). The scan is a superset of what the algorithm
     merges (safe input mode, no internal edges, as the op runs it):
     - faces could merge only across an edge with exactly two different faces on possibly
       the same domain: parallel planes within `max(1e3 × ang_tol, 1e-6)` rad, the same
       elementary type, or any non-elementary surface;
     - edges could merge only through a vertex with exactly two edges.

     The copy and its history stay, so the result is the same copy with the same `Modified`
     relations. 22 → 11 ms on the 300-face cut result.
  2. The boolean's `check_inverted` runs once per `Shape`. OCCT's option only widens the box of
     a solid that `BOPTools_AlgoTools::IsInvertedSolid` finds inverted
     (`BOPDS_DS::BuildBndBoxSolid`, its only use in BOPAlgo 8.0). `Shape::has_inverted_solid`
     runs the same test, cached, and `run_boolean` passes `check_inverted: false` to OCCT when
     no operand has an inverted solid. A body cut again and again (an extrude-cut preview) is
     checked once; the new tool still is, every time. −4 to −5 ms.
  3. `Shape::max_tolerance` is cached: each boolean asks for its operands' tolerances for
     `ToleranceGrown`.
  4. `KernelConfig::fast_paths` (default on) and `#[doc(hidden)] OcctKernel::unify_candidates`.
     `AMG_KERNEL_FAST_PATHS=0` turns items 1 and 2 off for before/after runs.
  5. New files:
     - bench `benches/kernel_speed.rs`;
     - tests `tests/kernel_speed.rs` (4);
     - shared shapes `tests/common/speed_parts.rs`;
     - shim `cpp/occt_profile.hxx`, the phase tracer (stderr, only with `AMG_OCCT_PROFILE=1`;
       marks in boolean, offset and unify).
- **Done-when evidence.** Measured on the shared machine with another worker building, **not
  idle**; the owner re-measures. Numbers are 25-run medians and criterion; "before" is the same
  binary with the fast paths off.
  1. **Not met.** `budget/sol-extrude-cut` median 121.7 → 104.8 ms (criterion 112.9 → 99.8 ms,
     −12 %). The boolean alone takes 84–88 ms, so 80 ms cannot be reached by kernel-side
     changes that keep the result. `BRepAlgoAPI_BooleanOperation` dominates: building the
     result over all 300 faces (splits of containers, faces, solids) ~50 ms, the PaveFiller
     ~38 ms. The other levers:
     - fuzzy and glue do not apply: the tool really intersects the body, so glue would be
       wrong, and a fuzzy value changes results;
     - parallel mode is already on: serial takes 124 ms, and 8 vs 16 OCCT threads were no
       faster in SOL-02;
     - `use_obb` brings nothing;
     - both inverted checks off would give ~80 ms for the boolean, but the fresh tool's check
       has to run;
     - a local operation only on the faces the tool touches cannot give the same result:
       BOPAlgo builds the result from the whole operands.
  2. **Not met.** `budget/sol-shell-preview` 311.6 / 336.2 ms (criterion 315.0 / 313.6 ms),
     unchanged. The dominating calls are `ContextIntByInt` + `ConnexIntByInt` (~300 of
     313 ms), and no OCCT option reaches them. Tried and dropped:
     - The same shell as OCCT's outward shell of the inside-out solid (reversed shape,
       negated offset), which takes the fast branch. OCCT dropped the offset faces and
       oriented a face wrongly (`BadOrientationOfSubshape`) with both joins.
     - A positive base offset with every face's own offset negative. `myOffset`'s sign also
       decides the side in ten other places (loops on the context face, trimming, the final
       reverse), so the rim would come out wrong.
     - `BRepOffset_MakeSimpleOffset` for previews. Not valid here: the star prism's edges
       are sharp, and the simple offset is meant for G1-connected faces, so the result's
       tolerances grow to about the thickness.
  3. Met. Existing tests pass unchanged with the fast paths on:
     - `amg-brep` + `amg-occt-sys` with `occt`: 402 passed (BREP-04 boolean and BREP-07 offset
       goldens, KH-17 robust corpus);
     - `amg-features` with `occt`: 605 passed (SOL-02 and SOL-06 goldens and Done-when tests);
     - default build: 504 passed.

     New tests:
     - `unify_skip_is_byte_identical_to_the_plain_run`: 9 shapes × 2 options, with skip and
       no-skip cases asserted through `unify_candidates`;
     - `offsets_and_shells_are_unchanged_by_the_flag`: the BREP-07 corpus;
     - `extrude_cut_and_unify_are_deterministic`: bytes and history over two runs on 1- and
       8-thread rayon pools;
     - `the_extrude_cut_boolean_is_the_same_serial_and_parallel`: parallel mode on and off.

     `HardenedKernel` is unchanged and routes through the same `boolean`; KH-17's determinism
     and `exact_only` tests pass.
  4. Partly met. Before/after numbers are in `kernel-metrics.md` (2026-11-28 KH-20 section),
     but measured under load, not on an idle machine.
- **Deviations.** No `amg-features` change (the budget benches were run as they are). No
  `BrepKernel` trait change, so the `HardenedKernel` forwarding is untouched. The shell part of
  the WP produced only measurements and a diagnosis, no speed-up.
- **Finding (KH-17, not changed here).** `tests/robust.rs`
  `near_coincident_booleans_are_valid_or_classified` is flaky. Its proptest draws random cases,
  and about 2 runs in 25 fail, with the fast paths off as well. Example: `prop-9-1-6-Fuse`
  (`SkewCoaxial`, offset 1e-7, angle 1e-3) gives a robust `Ok` with volume 1570.80 against the
  oracle's 1178.10 ± 4.09. The oracle of the skewed-coaxial fuse or the gate's volume bounds
  needs a look.
- **Leftovers.**
  - The shell budget needs a change in OCCT. One option is a patch to
    `BRepOffset_Inter3d::ContextIntByInt` (enlarge the context face for inward offsets too, or
    filter the context face's edges by box before `Inter3D`) through an overlay port like
    `ports/manifold`. That needs a vcpkg rebuild and the owner's decision: a new WP.
  - The extrude-cut budget: re-measure on the idle reference machine (the boolean's 84–88 ms
    were measured under load). Otherwise it needs a boolean that does not rebuild untouched
    faces, which OCCT's BOPAlgo does not offer.
  - A cheaper inverted check for freshly built tools: a prism of a planar face could be marked
    as not inverted when it is built, but that is an assumption, not the same test.

### 2026-11-28 - KH-17 fix: unmerged fuse accepted with the wrong volume (lane A)
- **Symptom:** the proptest `near_coincident_booleans_are_valid_or_classified` failed about
  2 runs in 25 (random seed). Example `prop-9-1-6-Fuse` (`SkewCoaxial`, offset 1e-7 mm, tilt
  1e-3 rad): robust `Ok` with volume 1570.80 mm³ against the oracle 1178.10 ± 4.09 mm³.
- **Cause:** not a fuzzy or healing strategy. OCCT's **exact** fuse (`Direct`) returns both
  cylinders unmerged: a compound of two overlapping solids, volume `V(A) + V(B)`. BRepCheck
  passes each solid, and the fuse volume bound `V(∪) ≤ ΣV` accepts exactly `ΣV`. A sweep of the
  proptest's whole case space (612 distinct cases) found 2 such cases, offset 1e-7 mm with tilt
  +1e-3 and −1e-3 rad. 48 random draws hit one with p ≈ 0.13, which matches the flake rate.
- **Fix (gate):** `Validation::disjoint_solids` (`#[serde(default)]`, off in `with_cap`).
  `robust_boolean` / `robust_split` set it for solid operands. When the result has ≥ 2 solids
  whose boxes overlap, `validate` samples 5 points per face (fractions of the face's uv box),
  moves them inwards by `max(1e-3 × box diagonal, 100 × tol)` and keeps only those its own
  solid classifies `Inside`. Any such point `Inside` another solid gives
  `Rejection::OverlappingSolids(i, j)` (class `InvalidResult`). A hit is always a real overlap.
  The check costs nothing for single-solid results or solids whose boxes do not overlap.
  Split pieces that share faces and tangent cylinders pass (test).
  - `prop-9-1-6`: direct rejected, then `Fuzzy { rung: 0 }` gives a valid result.
  - `prop-9-1-7`: every strategy is rejected (fuzzy rungs keep 2.6e-3 mm tolerance, healed
    operands fuse unmerged again), so it is a classified `InvalidResult` error.
- **`POLICY_VERSION` 1 → 2** (coordinator decision): the gate change can change results, so
  `kernel_version()` is now `…;policy-2`. `HardenedKernel` is not wired into `amg-features`
  yet, so no cache is affected today. The assertion in `tests/robust.rs` was updated.
- **Tests (`tests/robust.rs`):**
  - The proptest now runs with `RngSeed::Fixed(0x4b483137)`; `AMG_NEAR_SEED=<u64>` draws
    another sample. Failure persistence stays off: the regressions are explicit tests.
  - `skew_coaxial_unmerged_fuse_is_refused` covers both cases.
  - `touching_solids_pass_the_disjoint_check` guards against false refusals.
  - `near_coincident_space_has_no_invalid_ok` runs all 612 distinct cases: 610 valid `Ok`,
    2 classified `Err` (`prop-9-1-7` `InvalidResult`, `prop-9-2-7` `ToleranceTooLarge`),
    0 invalid `Ok`.
  - Ignored `near_coincident_seed_sweep` runs the proptest's sampling over seeds 0..200:
    9600 cases, 9575 valid `Ok` (99.74 %), 25 classified `Err`, **0 invalid `Ok`**.
- **Done-when re-check** (OCCT 8.0.1): numbers unchanged from the KH-17 entry.
  - 1: generated 100, robust 99 valid, 0 invalid, 1 `ToleranceTooLarge`; corpus 131/131.
  - 2: `exact_only` 233 identical to raw, 3 raw `Ok` refused by the gate (tolerance cap).
  - 3: 119 inputs identical over 3 runs on 1 and 8 threads.
  The 100-case set (seed 0x4b483137) never drew an unmerged-fuse case.
- **Also fixed:** `api_contract::the_hardened_kernel_forwards_every_method` failed at `main`
  (50 of 51 trait methods called). `cef8408` forwarded `make_thin_face` in `HardenedKernel` but
  the test never called it; the test now does. The test was changed, not the wrapper.
- **Leftovers:** a cut that silently returns its object unchanged would still pass the bounds
  (`V(A∖B) ≤ V(A)`). No generated case does this. A sampled check (operand B's interior
  points must be outside the result) would catch it; that is a later gate addition if the
  corpora ever show one.

### 2026-11-28 - KH-13 amg-nurbs fitting, arc length and closest point landed (lane A)
- **Landed** in `crates/amg-nurbs` (no new dependency): `pub mod fit` (`fit/mod.rs`
  parametrisation + knot builders + option types, `fit/interp.rs`, `fit/lsq.rs`,
  `fit/adaptive.rs`), a crate-private banded solver (`linalg.rs`), arc length + inverse
  (`arclen.rs`) and curve / surface `closest_point` (`project.rs`). Tests:
  `tests/fit.rs`, `tests/closest_props.rs`, `tests/golden_fit.rs` (+ unit tests per module),
  goldens in `tests/golden/nurbs/` (JSON curves, `AMG_BLESS=1` rewrites), bench
  `benches/fit.rs`. The amg-nurbs suite (81 tests) runs in about 2.2 s under nextest.
- **Measured** (tests print them; shared machine at 82 % CPU load for the benches):
  - Done-when 1: 3000 random cases (degree 1–5, open, D1, D1 + D2, closed): data reproduced
    within 1.9e-15·D (closed 1.3e-15·D); end derivatives 3.1e-13 (D1) and 2.2e-11 (D2)
    relative. P&T Ex. 9.1 gives parameters {0, 5/17, 9/17, 14/17, 1} and knots
    {0⁴, 28/51, 1⁴} to 1e-15.
  - Done-when 2 (1000 samples, noise tol/10, degree 3, centripetal, `max_poles` 500):
    poles with correction / reference: circle arc 23/19 (1.21) and 67/67 at 1e-3 / 1e-5,
    helix 35/35 and 131/131, sine 73/163 (0.45) and 197/337 (0.58). Every fit meets `tol`.
    The uniformly sampled circle and helix already have near-foot-point parameters, so the
    correction has little to gain there; the sine (uniform in x, not in arc length) shows it.
  - Done-when 3: reported `max_error` vs an independent measurement (2000 curve samples +
    golden-section polish per data point / per source sample): within 2.3e-10 relative for
    `approximate_to_tolerance`, within 1.4e-4 relative for `approximate_onto_knots`.
  - Done-when 4: 10 240 proptest queries (64 curves of degree 1–7 + 64 surfaces of degree
    1–4, half rational, 80 queries each) in about 2 s; worst excess over the dense-sampling
    minimum 6.2e-14 mm (curves) / 6.7e-14 mm (surfaces). Ignored large run (500 cases per kind,
    80 000 queries): 9.1e-14 / 3.5e-11 mm.
  - Done-when 5: circle arcs (r 0.01–2500 mm, sweep 0.1 rad – 2π, whole and partial ranges)
    within 3.2e-15 relative of r·θ; `param_at_length` round trip within 9e-13·L.
  - Done-when 6 (`AMG_STRICT_TIMING=1` passed): interpolate 200 points 36 µs (< 100);
    `approximate_to_tolerance` 1000 points to 1e-5 mm 2.7–2.8 ms (< 5; noisy helix, 131
    poles). No budget: noisy sine 4.9 ms (197 poles), circle arc 3.7 ms, uncorrected
    reference 0.9 ms; closest point on a 131-pole curve 56 µs, sphere 283 µs, torus 221 µs;
    arc length of a 5 rad arc 23 µs, inverse 25 µs.
  - Constrained LSQ (fixed ends, D1 both ends, D2 at the start, data weights) equals a dense
    A9.6 KKT (Lagrange) reference within 7.5e-16·D.
- **Decisions / deviations:**
  - **No nalgebra.** All systems are banded or small: one crate-private banded Gaussian
    elimination with partial pivoting (`linalg::Band`, the right-hand side is a slice of
    poles, so all coordinates solve in one pass) handles A9.1, the LSQ normal equations and
    the dense periodic system (`kl = ku = n − 1`). The nurbs note §4 planned nalgebra
    Cholesky/QR; not needed, no dependency added.
  - **A9.6 by elimination.** The end constraints exposed (end point, `C'`, `C''`) each fix
    one end pole as an affine combination of the poles before it, so they are substituted
    into the objective instead of adding Lagrange multipliers. Same minimiser (same affine
    subspace, checked against a dense KKT), and the system stays banded.
  - **Interpolation with derivatives:** knots average the parameter list with ū₀ / ū_m
    repeated once per end constraint (for one D1 per end this is eq. 9.22); needs
    `degree >= constraints at that end + 1`. After the solve the end poles are set from
    their constraint formula (and the end points stored bit-identically), so derivative
    errors are those of one formula, not of the solve.
  - **Closed interpolation:** periodic averaged knots over the closing chord, a dense
    periodic solve, then knots inserted at the seam (A5.1 on the unclamped vector) until the
    curve is clamped at the first point; C^{p−1} at the seam, start = end bit-identical. A
    repeated first point at the end of the input is dropped.
  - **`approximate_to_tolerance`:** per round LSQ solve, up to 3 Hoschek corrections
    (each kept only if it lowers the largest deviation; the corrected parameters carry
    over), then every span over `tol` is bisected (worst first, ties by lowest index, only if
    both halves keep two data parameters). Carrying corrections over from coarse rounds can
    cluster the parameters and cost poles (measured: circle 35 vs 19 poles), so while the
    last accepted correction moved a parameter by more than half a neighbouring gap the
    initial parametrisation is refitted too and the better fit continues. Corrections use the
    basis values (and first derivatives) cached by the solve. On success the data points are
    projected (Newton) and `max_error` / `rms_error` / `params` are point-to-curve distances
    and foot points; `approximate_lsq` reports the parametric deviation at the given
    parameters. Pole limit or no splittable span: `ToleranceNotMet`; `max_poles <
    degree + 1`: `TooManyPoles`.
  - **`approximate_onto_knots`:** source domain mapped linearly onto the target domain;
    `max(8, 2(p+1))` samples per target span + every interior source knot; end points always
    interpolated, `fix_end_tangents` scales the source tangent by `ds/du`. `max_error` is
    measured at the samples and their midpoints (Newton projection) and the local maxima are
    refined by golden section; `ToleranceNotMet` if it exceeds `o.tol`.
  - **Closest point is a certified global minimum:** a branch-and-bound over the Bézier pieces
    with convex-hull lower bounds (curves: chord distance minus the largest pole offset;
    surfaces: world box, two iso-direction-aligned boxes and the corner-hull distance minus
    the largest pole offset, all second order), Newton (P&T eq. 6.3 / 6.6–6.8, projected at
    bounds) from every piece midpoint that improves the best distance, run on that piece's
    own Bézier form so minima on C0 knot creases converge, until every remaining bound is
    within 1e-10 mm (or 4 ulp of the model scale). `tol.angular` is the Newton orthogonality
    criterion; `seed` only starts an extra Newton run. Node budget 20 000 per query (not
    reached in the tests). Two numerical traps found and fixed: diagonal-aligned boxes are
    only first order at patch edges (38 s → 2 s proptest), and Ericson's triangle
    barycentrics cancel for a far query against a deep, tiny node (expanded forms now).
  - **Arc length:** adaptive 5-point Gauss–Legendre per knot span with a Richardson term,
    `tol` absolute in mm (split evenly over the spans, floored at 1e-15 relative); range ends
    are clamped and may come in either order. `param_at_length`: span lookup, then
    safeguarded Newton with bisection fallback; `s` outside `[0, L]` gives the domain ends.
  - Additive API beyond Interfaces: `Default` for `InterpOpts` / `OntoOpts`,
    `#[doc(hidden)] fit::approximate_to_tolerance_uncorrected` (Done-when 2 reference).
  - curvo was not used as an oracle here: the Done-when items have analytic or independent
    references (book example, KKT, dense sampling, r·θ).
- **Left for later WPs:** surface closest point costs 0.2–0.3 ms per query because every
  query re-decomposes the surface into Bézier patches and certifies to 1e-10 mm; KH-14's
  `check` sampling may want a reusable projector (cached patches, a looser certification
  gap). `approximate_to_tolerance` bisects every bad span per round, which overshoots the
  pole count by up to about 2× on smooth data (sine 1e-5: 197 poles); knot placement by
  error distribution or knot removal afterwards would tighten it. No surface fitting (not in
  KH-13).

### 2026-11-28 - KH-13 fix: closest point stopped short of the global minimum (lane A)
- **Symptom:** the proptest `surface_closest_point_beats_dense_sampling` failed on some random
  seeds. Seed 7560825692560342496 (rational (3, 2) surface, a query on the surface) returned
  1.59e-9 mm against the bound of dense minimum (0) + 1e-9 mm. `f64` was not the limit: the
  fixed code certifies the same query within the bound.
- **Cause 1 (the flake):** Newton from a far piece midpoint used its 50 iterations in an
  indefinite region and stopped one step short of convergence. Subdivision should then restart
  it from a closer midpoint, but `MAX_DEPTH` = 64 was shared by both surface directions: a
  patch only shrank to 2⁻³² of its width per direction, and the node was dropped before any
  midpoint beat 1.59e-9 mm. The curve search (one direction, 64 halvings) did not have this.
- **Cause 2 (found while checking, much larger):** `Patch::split` chose the direction from the
  corner chords. On a Bézier patch whose corners coincide in one direction (closed, or
  collapsed edges) that extent is zero, so the direction was never split. Errors on the
  original code: 8.9 mm in the new regression test, up to 88 mm in ad-hoc probes.
- **Fix (`amg-nurbs` `project.rs`):** separate depth limits (`CURVE_MAX_DEPTH` 64,
  `SURF_MAX_DEPTH` 128); the split direction uses the longest control polygon per direction.
  Newton, the bounds, `EPS_ABS` (1e-10 mm), the node budget and the public API are unchanged.
  The test bound stays 1e-9 mm, so no spec wording changes.
- **Tests (`tests/closest_props.rs`):** the proptests run with
  `RngSeed::Fixed(0x4b483133)`, `AMG_CLOSEST_SEED=<u64>` draws another sample, failure
  persistence is off (regressions are explicit tests). New:
  `surface_closest_point_regression_newton_stall_and_depth_limit` (the seed above),
  `closest_point_on_closed_and_collapsed_patches` (five degenerate control-net layouts); both
  fail on the old code, and the first still fails with only the split fix. Ignored
  `closest_point_seed_sweep` (command in the module docs).
- **Measured:** seed sweep 0..50, 532 000 queries (512 000 random curve and surface, 20 000
  on degenerate patches): 0 violations, worst excess 9.6e-14 mm (curves) / 1.9e-11 mm
  (surfaces). Large run, 2000 cases per kind (320 000 queries): 9.1e-14 / 3.5e-11 mm. Crate
  suite 82 tests in 2.4 s. Surface closest point costs about 4–6 % more on the sphere and torus
  bench queries (same node counts; the control-polygon extents).
- **Leftovers:** the node budget (`MAX_NODES` 20 000) still ends a search silently, without
  the 1e-10 mm certificate. Surfaces degenerated to a line (all poles collinear) are slow
  (about 20 ms per query in a probe, faster than before the fix); a rank check or a reported
  "not certified" flag would be a later WP if such input matters.

### 2026-11-28 - KH-02 fillet corpus and process-isolated harness (lane A)
- **Landed in `amg-brep`:** `robust::corpus` is now a directory module. KH-17's
  near-coincidence generator moved unchanged to the private `corpus::near` and is re-exported,
  so `robust::corpus::{near_coincident, NearCase, …}` paths still work. New public submodules:
  - `corpus::fillet`: `FilletGenerator` (`prism_vertical_edges`, `prism_mixed_edges`,
    `boolean_stack`, `radius_too_large`), `FilletGenCase { generator, seed }` with `id`,
    `part` (a pure draw: `PrismPart`/`StackPart`), `tags`, `expect` and `build(k)`, plus
    `corner_area` (the oracle's `f(a)`).
  - `corpus::case`: `CaseToml` (design note §5.2, schema 1, `deny_unknown_fields`; reads what
    `capture::promote` writes), `Expect`/`ExpectOutcome`, `Case` (serde, sent to workers),
    `CaseInput::{Dir, Fillet}`, `Inject` (harness self-test faults), `Case::prepare`
    (`op.json` + `inputs/*.brep` with `KernelOp::reindex`, or the generator), `SeedFile`/
    `SeedEntry`, `load_case_dir`, `discover`, `load_seeds`, `CorpusSource` (`fillet()` = the
    committed corpus plus `$AMG_TESTDATA_DIR/kernel/fillet/{owner,harvested}` when set).
  - `corpus::harness`: `Strategy::{Raw, Hardened}`, `run_case`/`run_case_phased` (judging:
    BRepCheck, closed one-solid result, volume oracle, face count), the worker protocol
    (`Request`/`Response`, `serve`, `serve_stdio`, `RECORD_PREFIX`, `PHASE_PREFIX`),
    `run_isolated` (worker processes, 50 cases per worker, per-case timeout, `Crash`/`Timeout`
    records naming the phase), `run_in_process`, `CaseRecord`/`Outcome`/`Verdict`,
    `Aggregate` (rates, counts, p50/p95, volume deviation), `Report` (JSON schema 1, per strategy
    and tag, markdown table), `Baseline` (TOML schema 1, passing ids per strategy;
    `regressions`), `select`, `describe`.

  Examples: `kernel-harness` (`run`, `list`, `show`; the stand-in until lane E ships its own)
  and `gen_fillet_corpus` (writes the handmade cases). Tests: `tests/kernel_corpus.rs`
  (8 tests + the ignored full run) and 16 new unit tests. `toml` moved from a dev-dependency to a
  dependency of `amg-brep` (already a workspace dependency; `THIRD_PARTY.md` row updated).
- **`amg-cli kernel harness`** (lane E, minimal, see Interface changes): clap wrapper over the
  same calls, with a hidden `kernel harness-worker`, and an `occt` feature passing through to
  `amg-brep/occt` (as `amg-io` does). Test `kernel_harness_runs_a_seed_list_and_writes_a_report`.
- **Corpus** (`tests/golden/kernel/fillet/`): `seeds.toml` (150 synthetic cases, 22 smoke) and
  `handmade/` (66 cases, 22 smoke, 623 KB of text `.brep`; 5 clean failures). Handmade cases
  cover cube and box edges up to and past their limits, loops, three-edge corners, mixed and
  variable radii, chord specs, blend-shape variants, tiny and huge parts, concave edges, prisms
  with 10°–60° and 178° vertices, slots, cylinder and cone rims, holes, bosses, pockets, a tee and
  a sphere-on-box intersection, and a fillet after a chamfer. 49 have an exact volume
  (Pappus or the prism formula), 5 volume bounds. Baseline: `tests/golden/kernel/fillet-baseline.toml`
  (raw: 208 passing of 216).
- **Done-when evidence** (OCCT 8.0.1, `--features occt`; tables in `kernel-metrics.md`):
  1. Met for the committed part: 216 cases, 150 synthetic from `seeds.toml`, 66 handmade
     (`corpus_meets_the_size_targets`). Owner/harvested cases are loaded from
     `$AMG_TESTDATA_DIR/kernel/fillet/{owner,harvested}` when it is set; it is unset on this
     machine, so that part is skipped with a notice.
  2. Met. On 20 `prism_vertical_edges` cases the formula agrees with a 2e-4 mm tessellation
     within 7.7e-7 relative (worst; target 1e-4) and with `BRepGProp` within 6.5e-16
     (`exact_volume_oracle_matches_tessellation`).
  3. Met. Raw `MakeFillet`: 183 of 191 valid (95.8 %), 25 of 25 clean failures, 3 invalid Ok,
     1 crash, 0 timeouts, p50 2.94 ms, p95 17.97 ms. Identical verdicts on repeated runs.
  4. Met. The smoke subset (44 cases) runs in 0.23 s under nextest (`golden_fillet_smoke`), and
     `golden_fillet_smoke_catches_a_broken_case` reports both cases broken on purpose (an
     injected `NotDone`, a volume oracle off by 1 %). **Deviation:** the CI `golden` job runs
     a nextest archive built without `--features occt`, so there the test skips with a notice.
     It runs in the `occt` job's `cargo nextest run -p amg-brep --features occt` (which runs every
     test, `golden_*` included). Whether the `golden` job should also build with OCCT is left to
     lane D's CI owner.
  5. Met. `harness_survives_crashes_and_hangs`: a worker ending with `STATUS_ACCESS_VIOLATION`
     inside a case gives `Crash` ("exit code: 0xc0000005 … during op"), an abort `Crash`, a hang
     `Timeout`, and the run completes with the later cases passing. **Deviation:** the
     injected fault is the worker exiting with the access-violation status, not a real null-pointer
     write, because that would need `unsafe` outside a `-sys` crate. The corpus also has a real
     one: `boolean_stack-0005` crashes OCCT with 0xC0000005 inside `MakeFillet` on every run and is
     recorded as `Crash` while the run goes on.
- **Deviations from the design note:**
  - The committed corpus lives in `tests/golden/kernel/fillet/`, not
    `testdata/kernel/fillet/` (note §5.1), so cases and baselines share one place. The text
    `.brep` files are small and not LFS-tracked. The tests still skip a case whose input is an
    un-fetched LFS pointer (fail with `AMG_REQUIRE_TESTDATA=1`).
  - Generators are always compiled, with no `corpus` cargo feature (none existed for KH-17's).
  - The harness writes the report JSON; it does not append to `kernel-metrics.md` itself. The
    metrics are added by hand from `Report::markdown`.
  - "Clean failure" counts any classified `Err`. The expected `RadiusTooLarge` class is recorded
    per case (`class_matches`); raw OCCT says `NotDone` (0 of 25 match, KH-03's job).
  - Report numbers come from the test profile (opt-level 1), not a release build.
- **Findings:** see `kernel-metrics.md`. All 3 invalid Oks are vertical + top edges meeting at
  a vertex. One reproducible OCCT access violation (KH-09). `MakeFillet::Add` refuses a 178°
  crease as tangent.
- **Leftovers:** KH-09 reproducers for `boolean_stack-0005` and the `prism_mixed_edges` invalid
  Oks. Owner/harvested cases once `AMG_TESTDATA_DIR` has them. The CI `golden` job with OCCT
  (lane D). KH-03 adds its strategy to `Strategy` (or routes `HardenedKernel::fillet`) and
  writes its before/after table against this baseline. KH-05 reuses `case`/`harness` for lofts
  with its own seeds and baseline.

### 2026-11-28 - KH-16 `amg_brep::nurbs_conv`: amg-nurbs ↔ OCCT conversion landed (lane A)
- **Landed in `amg-brep`:** new public module `nurbs_conv`, with the Interfaces signatures:
  - `From<&NurbsCurve3> for BSplineCurveData` and `From<&NurbsSurface3> for
    BSplineSurfaceData`. Knots are grouped by exact equality (`to_knots_mults(0.0)`), the
    result is never periodic, and poles are row-major with u outer, as in `Grid`. Weights are
    kept when the curve is rational and dropped when they are all equal. OCCT stores no
    weights for such a curve either, so the drop keeps round trips exact.
  - `TryFrom<&BSplineCurveData> for NurbsCurve3` and `TryFrom<&BSplineSurfaceData> for
    NurbsSurface3`. Clamped data maps one to one. Periodic data (OCCT form: equal end
    multiplicities `m0 <= p`, `N = m0 + Σ interior` poles) is unwrapped:
    - build the floating form with OCCT's alignment (`BSplCLib::KnotSequence`/`PoleIndex`:
      `p + 1 − m0` knots before `k0`, poles `P_{i mod N}`; `k0 + T` is set to exactly
      `k_last`);
    - insert `k0` and `k_last` up to multiplicity `p` (P&T A5.1 in homogeneous coordinates);
    - cut the curve there.

    Surfaces do this per periodic direction.
  - `curve_seg_to_nurbs`. Lines are degree 1 and keep the parameter. Circles and ellipses go
    through `analytic::{circle_arc, ellipse_arc}` on the segment's angle range, mapped onto
    `[t0, t1]`. B-splines are cut with `segment` (the whole domain passes through unchanged).
    Periodic B-splines take any range on the periodic line, shifted into the period, and may
    cross the seam once (joined). `t1 < t0` gives the reversed curve. `Curve3::Other` is an
    `InvalidInput`.
  - `surface_to_nurbs`. Planes use `plane_patch` (exact parametrisation). Cylinders, cones,
    spheres and tori are the meridian profile at `u0` (a line, or a `circle_arc` over
    `[v0, v1]`) revolved by `u1 − u0` with `analytic::revolution`. B-splines are cut with
    `split` per direction; periodic ones take any box within one period. The domain is the
    requested box, and `S_u × S_v` points the way OCCT's does.
  - `edge_to_nurbs` (over the edge's range, in the curve's direction), `wire_to_chain` (edges
    in `BRepTools_WireExplorer` order, reversed where the wire runs them backwards; an edge
    shape gives itself; other kinds are `InvalidInput`) and `nurbs_face` (`make_face` on
    `Surface::BSpline(s.into())`).
  - **New, not in the Interfaces:** `nurbs_conv::oracle`, the OCCT oracles on plain data. These
    are `round_trip_curve`/`round_trip_surface`, `curve_not_periodic`/`surface_not_periodic`,
    `curve_d2`, `surface_d2` (returns `SurfaceD2`) and `gordon` (returns `GordonOracle`, which
    holds the status, OCCT's deviations and the surface). KH-15 calls `oracle::gordon` for its
    cross-check, from `amg-brep` tests, because `amg-nurbs` cannot depend on `amg-brep`.
    Without OCCT every oracle returns `BackendUnavailable`, and the conversions work in both
    builds.
  - Backend: `backend/occt/nurbs.rs` (bridge lowering, `Occ::wire_order`) and a `nurbs`
    stub module in `backend/none.rs`. `build.rs`'s `oc_curve`/`oc_surface` are now
    `pub(super)`.
- **`amg-occt-sys`:** new `cpp/occt_nurbs.cpp` (in `build.rs`; R14) with seven functions, all
  category R. Five take only plain data:
  - `bspline_curve_round_trip` and `bspline_surface_round_trip`;
  - `bspline_curve_not_periodic` and `bspline_surface_not_periodic`;
  - `bspline_curve_d2` and `bspline_surface_d2`.

  `wire_edge_order` only reads the wire. `gordon_surface` runs `GeomFill_Gordon` in exact
  mode, serially, and returns the new bridge struct `OcGordon`. `SHIM_VERSION` stays 4,
  because no existing function changed.
- **amg-nurbs fix (found by KH-16):** `KnotVector::reversed` mapped only the first and last
  knot exactly. Other copies of an end knot became `(a + b) − b`, which can round away from
  `a`, so a reversed curve could lose its clamping (for example `[4.674999961845322,
  4.674999961845323 × 5, …]`). Every copy of an end knot now maps exactly onto the other end.
  Regression test `knots::tests::reverse_keeps_end_runs_exact`. No existing test changed.
- **Done-when evidence** (`tests/nurbs_conv.rs`; numbers printed with `--no-capture`):
  1. Bit-identical round trip NURBS → data → OCCT → data → NURBS for 200 curves (degree 1–9,
     interior multiplicities up to p, half rational) and 200 surfaces (degree 1–6 per
     direction). Poles, weights and knots are compared by bits, and the OCCT data equals the
     input data. A Rust-only round trip of the same kind also runs without OCCT.
  2. 10 000 parameters over 200 random curves, D0/D1/D2: max relative error 1.05e-12,
     2.05e-12 and 3.26e-12. 10 000 parameters over 200 random surfaces, S/Su/Sv/Suu/Svv/Suv:
     ≤ 3.75e-13 (limit 1e-11). The periodic unwrap matches OCCT's periodic evaluation:
     ≤ 9.6e-14 for 100 random periodic curves (and against OCCT's own `SetNotPeriodic`),
     6.3e-14 for ranges trimmed across the seam, and ≤ 1.1e-14 for 60 periodic surfaces (u,
     v and both).
  3. Faces and edges of OCCT primitives on a tilted frame: box, cylinder (full and 2 rad),
     cone (frustum and apex), sphere, torus (full and 3 rad). Max radial error / r is
     4.9e-15, and the patch corners agree with OCCT's `eval_surface` within 1e-11 mm. Two
     OCCT ellipses (a `make_wire` edge and an oblique cylinder section): 7.4e-16·r. Rust-only
     analytic boxes, including `u0 ≠ 0` and partial spheres and tori: ≤ 1.9e-15·r.
  4. `nurbs_face` on a P&T §10.3 skinned bicubic patch (non-rational and rational, `Natural`
     and `UvRect` bounds) is BRepCheck-valid. The face's surface reads back bit-identical, and
     every one of 2 440 to 5 061 tessellation vertices lies within 2.1e-14 mm of the surface
     (limit 1e-6).
  5. OCCT 8.0.1 has `GeomFill_Gordon` (`GeomFill_Gordon.hxx` in the install). Wrapped as
     `oracle::gordon`, it reproduces a 4 × 4 iso-curve network of a bicubic patch within
     5.8e-13 mm (status `Done`, exact, about 0.2 s). **The KH-15 comparison is deferred to
     KH-15:** amg-nurbs has no Gordon surface yet, and the TiGL network set is not in the
     repository. KH-15 compares `amg_nurbs` Gordon results with `oracle::gordon` within
     1e-4 mm, or explains the differences.
- **Deviations:**
  - The oracle module is public API beyond the Interfaces (see above).
  - R16 is met inside the crate: no `Shape::wire_edges`.
  - `wire_to_chain` also accepts an edge shape.
  - Analytic arcs are rational quadratic, so they keep the analytic parameter only at 90°
    segment boundaries. Lines and planes keep it everywhere.
- **Leftovers:**
  - KH-15 runs the Done-when 5 comparison on the TiGL networks (fetch them as test data).
  - `surface_to_nurbs` rejects a box that crosses the seam of a periodic B-spline surface.
    Faces from OCCT have not needed it.
  - Pre-existing and unrelated: the KH-13 proptest
    `closest_props::surface_closest_point_beats_dense_sampling` fails on some random seeds.
    Seed 7560825692560342496 gives 1.6e-9 mm against a dense distance of 0, and it fails on
    unmodified `main` too. The proptest regression file it wrote was deleted, not committed.
  - `amg-brep::io parallel_step_writes_of_one_model` (STEP I/O, untouched) failed once in a
    full parallel `--features occt` run and passed 3 of 3 alone.

### 2026-11-28 - Owner: KH-20 budget misses accepted (lane A)
- The owner accepted the KH-20 misses (`budget/sol-extrude-cut` 105 ms vs < 80 ms, `budget/sol-shell-preview` ~313 ms vs < 100 ms, both OCCT-bound and measured under load) and marked KH-20 Done with its byte-identical fast paths. Follow-up for later: **KH-21** (idle re-measure, OCCT offset overlay patch, a boolean that does not rebuild untouched faces), P2.

### 2026-11-28 - Owner decisions (KH-12 Done-when 3)
- The owner confirmed the KH-12 reading of Done-when 3: "Bezier inputs" means piecewise-Bezier curves (interior knots at multiplicity p), since a single Bezier segment has no interior knot to remove after elevation.

### 2026-11-28 - KH-03 fillet strategy chain and diagnostics (lane A)
- **Landed in `amg-brep`:** `robust::fillet` (new module): `fillet`, `max_radius`,
  `FailingEdge`, `FilletDiagnosis`, `FilletFailure` (+ `Diagnostic`, `to_kernel_error`,
  `smallest_max_radius`), constants `MAX_RADIUS_ITERATIONS` (12), `MAX_RADIUS_CHECK` (1.02),
  `MAX_RADIUS_EDGES` (8). `HardenedKernel::fillet` now runs the chain on its inner kernel
  (non-direct acceptances become `KernelWarning::Strategy`). `chain::with_deadline` (crate-private)
  runs diagnostic probes under the attempt deadline. Tests: `tests/robust_fillet.rs` (10 + 1
  ignored), 7 unit tests; `tests/common/fault.rs` gains `FilletFault` (`DefaultOpts`, `Together`);
  bench groups `robust-fillet/*` in `benches/robust.rs`. No new dependency.
- **Chain as built** (fixed order, every result through `validate`):
  1. `Direct`;
  2. `FilletShapeVariant(0..=2)`: `QuasiAngular`, `Polynomial`, then the caller's shape with
     `tol_app_3d = fleche = 1e-5`, each skipped when equal to the caller's options;
  3. `UnifySameDomain` (fails as "does not apply" when nothing merges);
  4. `Heal(Light)`;
  5. `RegroupChains`, 6. `RegroupRadius`, 7. `PerEdgeSequential`, built only when the edges form
     ≥ 2 contours and left out when their order repeats an earlier one.

  Gate: BRepCheck, closed solids when the input has solids, cap `max(tol_cap, input tolerance)`,
  volume bounds `V ± (1.5·Σ L·r²(tan(θ/2) − θ/2) + 1e-6·V)` over the requested edges **plus
  the edges `MakeFillet` propagates to** (tangent within 2e-2 rad at a shared vertex; without
  them the one-edge slot chains were refused, a regression caught by the corpus).
- **Isolation as built:** argument errors, timeouts and cancellation name the reported edges (or
  all) without probing. Otherwise: OCCT's report when it names a proper subset; else each edge
  alone; else ddmin (`2·n` kernel calls in all). Class per edge: `RadiusTooLarge` when a smaller
  radius works alone, `VertexBlend` for a failed corner (OCCT message or edges that fail only
  together at a shared vertex), `WalkingFailed` for `ChFiDS_WalkingFailure`, else the chain's
  class. Depth follows the policy: `exact_only` (1 attempt) report only; `interactive` probes +
  one classification probe at `r/16`; `recompute`/`exhaustive` also `max_radius` for ≤ 8 edges.
- **Done-when evidence** (OCCT 8.0.1; tables in `kernel-metrics.md`):
  1. **Not met.** Full corpus: success 183/191 (95.8 %) before and after. "+10 points" exceeds
     100 % from this baseline, and none of the 8 baseline failures is reachable by a strategy
     around `MakeFillet`: 3 corner-3 vertical + top edge sets (KH-19), the OCCT access violation
     `boolean_stack-0005` (KH-09), r = face width and the r = half-side sphere cube (KH-04/19),
     two 2° creases that `MakeFillet::Add` refuses (KH-04). Sequential filleting was tried on the
     corner-3 cases in both radius orders: `ChFiDS_WalkingFailure`, or (largest first) the blend
     of one top edge propagates through the vertical blend's arc into the other top edge with the
     wrong radius, which the chain refuses.
  2. Met. 0 regressions (the hardened baseline passes the same 208 ids as raw), **0 invalid Ok**
     (raw: 3); asserted in `full_fillet_corpus`.
  3. Met. All 32 hardened errors name ≥ 1 failing edge and a meaningful class (26
     `RadiusTooLarge`, 3 `VertexBlend`, 2 `InvalidInput`, 1 `NotDone`); expected class matched
     25/25 (raw 0/25). The crash case has no answer to name edges in (the process dies).
  4. Met. Analytic limit: 25 cases, worst deviation 6.0e-4 (target 2 %), all exact. Other
     failures (radii ×4 on 95 synthetic cases): 69 of 69 edges exact.
  5. Met. `generated_parts_are_valid_or_classified`, seed `0x4b483033`, 256 parts in worker
     processes: 199 valid Ok + 57 classified Err, 0 invalid, 0 panics/crashes (raw: 4 invalid Ok).
  6. Met (`kernel-metrics.md`, KH-03 section).
- **Performance** (direct accepted, criterion): +1.1 % (4 edges) and −0.3 % (12 edges) over
  raw + gate. A first gate using `sub_geom` lengths and projected normals cost +12.6 %.
- **`POLICY_VERSION` 2 → 3**: `HardenedKernel::fillet` results change (gate, strategies,
  errors), so `kernel_version()` is `…;policy-3`; `tests/robust.rs` and the baseline's
  `kernel_version` updated. `HardenedKernel` is not wired into `amg-features`, so no cache is
  affected today.
- **Deviations from the Interfaces sketch:**
  - `FilletFailure` gains `class`, `message`, `error` (as `RobustError` did in KH-17), plus
    `to_kernel_error` and `smallest_max_radius`.
  - `FailureClass::of` reads a class tag at the start of a `LocalOpFailed` message
    (`"RadiusTooLarge: …"`, `FailureClass::tagged`), so the class survives `HardenedKernel` and
    the harness. OCCT's own messages never start with a tag, so raw classes are unchanged.
  - `analytic_scope` is not implemented (KH-04's).
  - Sequential strategies work on **contours** (requested edges joined by tangent propagation),
    not single edges: `MakeFillet` blends a tangent chain whole, so a per-edge split would blend
    an edge twice. "Per edge" means per contour.
  - S02's fillet history loses a neighbour edge that a blend trims (only `Generated` faces are
    recorded); the chain's remapping falls back to the pieces on the same line (straight edges).
  - The harness `CaseRecord` gains `offending` (serde default; report schema still 1);
    `full_fillet_corpus` and `golden_fillet_smoke` run both strategies, and
    `fillet-baseline.toml` has a `[strategy.hardened]` section.
- **Findings:** no corpus case needs a non-direct strategy; the chain's value on this corpus is
  the gate (3 invalid Oks refused), the classes and the max radius. Later strategies are covered by
  injected-fault tests.
- **Leftovers:** Done-when 1 needs KH-04/KH-19/KH-09 (or a corpus with cases the strategies
  fix, e.g. harvested owner fillets after booleans); SOL-20 wires `FilletDiagnosis` into
  `solid.fillet`; S02 fillet history for trimmed neighbour edges (record their trimmed image as
  `Modified`); a remap fallback for curved edges.

### 2026-11-28 - Owner: KH-03 Done-when 1 reworded (lane A)
- KH-03 Done-when 1 asked for +10 percentage points and >= 50 % of the baseline failures fixed, which cannot be reached from the 95.8 % raw baseline (183/191): all 8 remaining failures belong to KH-19 (corner3), KH-09 (the OCCT crash) and KH-04 (face-consuming radii, 2-degree creases). The owner reworded it to "success rate >= baseline (no loss)"; the gain moves to KH-04/KH-19. KH-03 met it (183/191, 0 regressions, invalid Ok 3 -> 0, every failure diagnosed) and is Done after the merge gate.

### 2026-11-29 - KH-05 loft corpus and harness, raw ThruSections and MakePipeShell baselines (lane A)
- **Landed in `amg-brep`** (`robust::corpus`, additive; see Interface changes):
  - New public module `corpus::loft`:
    - `LoftGenerator`: `loft_translated` and `loft_similar_ruled` (exact prism and frustum
      volumes), `loft_random_stack`, `loft_tangent_chains`, `loft_apex`, `loft_rails` and
      `loft_centerline`;
    - `LoftGenCase { generator, seed }` with `id`, `part` (a pure draw), `tags`, `expect` and
      `build(k)`;
    - the section model: `Profile` (circle, ellipse, rounded rect, n-gon, rounded n-gon, star,
      slot, spline blob, polygon, D, open arc, open polyline), `Seg2`, `SectionSpec`, `Section`,
      `Centerline`/`PathArc`, `LoftPart`, `build_section`, `build_part`, `spline_wire`,
      `vertex_shape`;
    - `Hazard` (the KH-06 classes as tags);
    - the taxonomy `LoftFailure` / `LoftStage`, `label_record`, `taxonomy_markdown` and
      `unlabelled`;
    - `to_pipe` (the multi-section `MakePipeShell` rewrite) and `g1_max`.
  - `case`: `CaseInput::Loft`, `Case::loft_synthetic`, `CorpusSource::loft()`
    (`tests/golden/kernel/loft/{seeds.toml, handmade/}` plus
    `$AMG_TESTDATA_DIR/kernel/loft/{owner,harvested}`), `loft_corpus_dir`. `Prepared` gained
    `spine` and `rails`, read from `inputs/spine.brep` and `inputs/rail-<n>.brep` in case
    directories. `seeds.toml` accepts fillet and loft generator names.
  - `harness`:
    - `Strategy::PipeShell` (`pipe_shell`), `Strategy::LOFT` and `Strategy::EVERY`; `ALL` stays
      the two fillet strategies, so `--strategy all` and the fillet runs are unchanged.
    - `CaseRecord` gained `section_dev`, `rail_dev`, `g1_max`, `loft_failure` and `loft_stage`,
      all omitted from the JSON when absent. `Aggregate::loft_failures` counts the classes.
    - Loft and pipe results are judged as shells when the op asks for one and must be one solid
      otherwise. They must reproduce their sections (1e-4 mm), rails (1e-3 mm) and G1 on `g1`
      cases (1e-6 rad), and their volume comes from `mass_props`.
    - `Baseline::to_toml_with(header)`.
  - `fillet::star_polygon` (crate-private): the prism polygon draw, reused by `loft_translated`.
  - Examples: `gen_loft_corpus` (writes the handmade set); `kernel-harness` gained `--loft`
    (loft corpus, `raw` + `pipe_shell`, taxonomy table) and `--strategy pipe_shell|loft`.
- **Corpus** (`tests/golden/kernel/loft/`):
  - `seeds.toml`: 120 synthetic cases, 21 of them smoke.
  - `handmade/`: 44 classics, 14 smoke, 510 KB of text `.brep`. They cover twisted squares
    (45°, 90°, three sections), shifted start vertices, reversed sections, a star reversed and
    shifted, square → triangle, pentagon → square, circle → square, square → circle → square,
    star → circle, hexagon → circle, one circle split into 3 vs 4 arcs, 8 vs 4 square edges,
    L → square and D → circle. Also tangent chains (rounded rects, slots, rounded triangles),
    nearly coincident and coincident sections, mixed open/closed sections, two open-section
    shells, cones, an oblique cone, a bicone and a dome on point sections, scale ratio 100, tiny
    (0.05 mm) and huge (1000 mm) lofts, 24 sections, tilted sections, an arc and an S-bend
    centerline (with `spine.brep`) and a pinched square with 2 rails.
  - Baseline `tests/golden/kernel/loft-baseline.toml`: raw passes 147 ids, pipe_shell 113.
- **Done-when evidence** (OCCT 8.0.1, `--features occt`; tables in `kernel-metrics.md`):
  1. Met for the committed part: 164 cases, 120 synthetic and 44 handmade
     (`loft_corpus_meets_the_size_targets`; every hazard and generator present, 56 exact
     oracles). Owner lofts: the loader reads `$AMG_TESTDATA_DIR/kernel/loft/owner/` (case
     directories). `AMG_TESTDATA_DIR` is unset here, so the folder is absent and skipped with a
     notice; no owner cases were measured.
  2. Met. Every failing record of both strategies carries a `loft_failure` class and a
     `loft_stage` (`full_loft_corpus` and `golden_loft_smoke` assert none is unlabelled).
     - raw: 17 failures = `preprocessing:edge_count` 3, `preprocessing:coincident` 1,
       `surface` 13;
     - pipe_shell: 51 = `preprocessing:orientation` 17, `preprocessing:edge_count` 13,
       `preprocessing:point_section` 8, `preprocessing:start_vertex` 1, `surface` 12.
  3. Met. Raw `ThruSections`: 146 of 162 valid (90.1 %), 1 of 2 clean failures, 14 invalid Ok,
     0 crashes, 0 timeouts, p50 4.60 ms, p95 254.84 ms. Raw `MakePipeShell`: 111 of 162
     (68.5 %), 2 of 2, 44 invalid Ok, 0 crashes, 3 timeouts, p50 8.41 ms, p95 619.87 ms.
     Identical verdicts over repeated runs.
  4. Met. `golden_loft_smoke` runs 35 smoke cases × 2 strategies in 50–56 s against
     `loft-baseline.toml`. `golden_loft_smoke_catches_a_broken_case` reports an injected
     `NotDone` and a 1 % wrong oracle as regressions. **Deviation, as for KH-02:** CI's `golden`
     job runs a nextest archive built without OCCT, so there the test skips with a notice; it
     runs in the `occt` job.
- **Deviations:**
  - The corpus lives in `tests/golden/kernel/loft/`, not `testdata/kernel/loft/` (as KH-02).
  - The taxonomy assigns a failing case to its preprocessing hazard when it has one. That is the
    hypothesis KH-06 checks by running the corpus on its prepared wires: a failure that stays
    after preparation is not a preprocessing failure. Without a hazard, the stage the failure
    showed up in decides.
  - No TiGL curve-network fixtures (the design note's `tigl_networks`): they test Gordon
    surfaces, which is KH-16/KH-18 work.
  - No RMF or `PointTangent` checks: neither raw engine has them (KH-18, KH-08).
  - Loft volumes use `mass_props`. `Shape::volume` (the fillet corpus keeps it, so fillet
    results are unchanged) was 2.6–6 % off on many-span B-spline laterals (BREP-19's finding).
  - `G1_TOL` = 1e-6 rad as in the design note. Raw ThruSections passes it on all 17 `g1`
    cases, with at most 2.1e-8 rad.
  - Clean failures count any classified `Err`. Raw OCCT reports `NotDone`, not the expected
    `SectionPreprocess` (0 of 2 class matches).
- **Findings:**
  - Raw `ThruSections` with its compatibility check passes every exact, orientation,
    start-vertex and point-section case. It fails 3 mixed-segment random stacks (`NotDone`),
    ignores rails (all 11 cases miss them by 0.24–3.2 mm) and centerlines (2 cases about 1 %
    off Pappus), and gives an open shell for coincident sections.
  - `MakePipeShell` misses reversed, shifted or differently segmented sections in 31 of 40
    random stacks (3 of them hang past 60 s).
  - `MakePipeShell` gives 1.6–2.0× the volume when a vertex is the *last* profile (8 cases);
    BREP-15's vertex-first golden is right. KH-08's fallback should feed apexes first.
- **Leftovers:**
  - Owner lofts once `$AMG_TESTDATA_DIR/kernel/loft/owner/` has them. The owner supplies DXF/STEP
    sketches, so a converter to case directories is still needed (KH-06/KH-08 or lane E).
  - TiGL networks (KH-18).
  - The CI `golden` job with OCCT (lane D), as for KH-02.
  - KH-06 runs its `prepare` on this corpus (Done-when 1: zero `preprocessing:*` failures) and
    writes its before/after table against `loft-baseline.toml`.
  - KH-08 adds its own builder as a strategy.

### 2026-11-29 - KH-04 analytic fast-path fillet (lane A)
- **Landed in `amg-brep`:** the private module `robust::analytic` and, in `robust::fillet`,
  `analytic_scope` (Interfaces) and the new `chain_only` (the KH-03 chain alone). `fillet` runs
  the fast path first for edge sets in scope, under the attempt deadline, under every policy but
  `exact_only`; a refused fast path logs one `AnalyticFastPath` attempt and the chain runs as
  before; a deadline expiry or cancellation stops (no fall-through). `POLICY_VERSION` 3 → 4.
  Tests: `tests/robust_fillet_analytic.rs` (11 + 1 ignored), 5 unit tests; the KH-03 `chain::*`
  tests now call `chain_only` (their injected faults hit `BrepKernel::fillet`, which the fast path
  does not call). Bench: `robust-fillet/cube-4-vertical/fast-path`. No new dependency, no
  `amg-occt-sys` change (the existing `make_planar_faces`, `prism`, `revol`, `boolean` and
  `unify_same_domain` were enough).
- **As built** (module docs of `robust::analytic`):
  1. *Classify*: the edge's spine (line or circle) and its two faces' rays in the cross-section
     (sign found by projecting a probe point onto each face), the interior angle, convexity, ball
     centre and contact distance `d = r / tan γ`. Straight edges between planes, circular edges
     between planes, cylinders and cones on the circle's axis (a 2D corner in every meridian
     plane), so the blend is a cylinder or a torus; cones need no extra case. A general pipe
     along an analytic spine (design note §3.3, last bullet) is **not** built: no corpus case
     needs it.
  2. *Scope*: constant radius, `Rational` shape, one solid; the set extended by `MakeFillet`-
     style tangent propagation; every contact strip inside its face and not overlapping another
     strip away from a shared vertex (boundary edges and contact curves sampled at `d/4`); every
     end vertex either an exact end (perpendicular planar end face, or a tangent junction with
     the same section: tangent chains), or an extended end (three planes and three edges of the
     same convexity: the tool runs on past the end face, and two filleted edges there overlap
     into the miter). Three or more filleted edges at a vertex, nearly tangent junctions and
     blends thinner than 1e-5 mm are out of scope.
  3. *Tools*: the section between the arc and the edge, closed through a point beyond the edge,
     swept with `prism` / `revol`; convex tools are cut away in one General Fuse cut, concave
     ones fused in one fuse (then `unify_same_domain`, refusing any merge of two input faces);
     the fuzzy ladder is the exact boolean then the policy's rungs up to 1e-5 mm.
  4. *Checks* besides the chain's gate (tolerance cap lowered to `max(1e-5, input tolerance)`):
     no input face outside the blend region changed; when the volume is known exactly (no
     miter), the volume bounds shrink to it ± 1e-7 relative.
  5. *History*: operand 0 only; whatever only a tool produced is `Generated` from its edge, the
     blend faces carry `FilletBlend { contour }` (tangent chains share a contour).
- **Done-when evidence** (OCCT 8.0.1; tables in `kernel-metrics.md`, KH-04 section):
  1. Met. `analytic & !corner3`: **164/165 (99.4 %)**, was 161/165 (raw and KH-03). Gained
     `cube-edge-r10-full` (face consumed whole) and the two 178° creases; left: the OCCT crash
     `boolean_stack-0005` (KH-09; out of scope: two of its edges meet at a vertex of mixed convexity, so `MakeFillet` still runs).
  2. Met for the fast path's results: 147 accepted corpus cases, all BRepCheck-valid single
     solids, the 99 with an exact oracle within **1.4e-11** relative; `max_tolerance ≤ 1e-5 mm`
     except one input that already has 1e-4 mm (`fillet-after-chamfer-r1`).
  3. **Not met.** p50 on the 147 fast-path cases 17.9 ms vs raw `MakeFillet` 3.2 ms (per-case
     median ratio 6.3; same run, shared machine). The General Fuse boolean alone costs more than
     `MakeFillet` (one cube edge ~5 vs ~1.5 ms; a 6-edge prism ~25 ms in BOPAlgo's intersection
     phases). `check_inverted: false`, `use_obb` and serial mode did not help; tools extended past
     perpendicular end faces (no coplanar caps) took the p50 from ~25 to ~18 ms.
  4. Met. `other_cases_equal_the_chain_alone`: for all 68 corpus cases the fast path does not
     accept, `fillet` = `chain_only` (same `.brep` text, history and report).
  5. Met. 0 regressions; `fillet-baseline.toml` only gains the three ids above (`[strategy.hardened]`)
     and `kernel_version` `…;policy-4`. The raw section is unchanged.
- **Deviations:** the fast path runs in `fillet` outside `chain::Chain` (it must not set the
  chain's "first failure" or use up an attempt, so the KH-03 chain stays bit-identical after
  it); an accepted fast path adds no report warning (it is the primary path, not a fallback)
  unless a fuzzy rung was needed. No pipe blends (above). DW2's tolerance is read as "fast-path
  results"; chain results (`MakeFillet`) keep up to 1.5e-4 mm on 26 corpus cases, unchanged.
- **Owner decision proposed** (Done-when 3 cannot be met on OCCT 8.0.1): either accept the 6×
  time (every in-scope fillet ~18 ms instead of ~3–8 ms with the KH-03 chain; preview stays far
  inside budget) or move the fast path behind `Direct` (one-line change in `fillet`: try it only
  when the direct attempt fails or is refused). That keeps the success-rate gain, returns every
  `MakeFillet`-passing case to its KH-03 result and time, and makes Done-when 3 moot. Recorded in
  `docs/QUESTIONS.md`.
- **Leftovers:** pipe blends for non-coaxial plane/cylinder edges; extended ends on circular
  spines; `boolean_stack-0005` (KH-09); a faster trimming step (a local boolean on the faces
  next to the blend, KH-21 territory) if the owner keeps the fast path first.

### 2026-11-29 - KH-04 follow-up: the fast path only after a direct failure (QUESTIONS #105)
- **Owner decision** (QUESTIONS #105, option (b), 2026-11-29): the analytic fast path runs only
  when the direct `MakeFillet` attempt fails or is refused. Done-when 3 reworded accordingly.
- **Landed in `amg-brep`:** `robust::fillet::fillet` runs `Direct` through the chain first
  (`Chain::attempt`). Only when it fails or is rejected by the gate (the chain would go on), or
  stops on `InvalidInput` (`MakeFillet::Add` refusing an edge, e.g. the 2° creases: the KH-03
  chain stops there), does it run the fast path for in-scope sets; then the rest of the chain
  (or the KH-03 stop). The fast path stays outside the chain's attempt budget and does not set
  its "first failure", so behind it the chain is unchanged. An accepted fast path now adds the
  usual fallback warning (`fillet built with the analytic fast path (…) after 1 failed
  attempt(s)`); a refused one logs its attempt second, after `Direct`. A deadline expiry or
  cancellation still stops. New `robust::fillet::analytic_only` (the fast path alone, for tests
  and benches; Interfaces). `POLICY_VERSION` 4 → 5 (the accepted strategy of the 144 cases
  `MakeFillet` already does changes back to `Direct`); `fillet-baseline.toml` `…;policy-5`, ids
  unchanged.
- **Tests:** `robust_fillet_analytic::other_cases_equal_the_chain_alone` now covers Done-when 3
  and 4: every corpus case whose direct attempt succeeds (183) and every direct failure the fast
  path does not take (29 out of scope, 0 refused) gives the same `.brep` text, history and report
  through `fillet` as through `chain_only`; the 3 gains run exactly `[Direct (failed),
  AnalyticFastPath (accepted)]`. `fast_path_results_are_exact_and_tight` and the `parts::*` tests
  run the fast path through `analytic_only`; `cube_edge_…` checks `fillet` accepts `Direct`,
  `nearly_flat_crease` checks the order and warning after the refused direct attempt. Bench:
  `robust-fillet/*/robust` (`fillet`, direct accepted) next to `robust-direct`; `fast-path` now
  `analytic_only`.
- **Done-when evidence** (OCCT 8.0.1, `full_fillet_corpus`, report
  `D:/coding/amalgam-handoff/kh04/after-105.json`; tables in `kernel-metrics.md`):
  1. Met: `analytic & !corner3` **164/165 (99.4 %)**, the same three gains as before
     (`cube-edge-r10-full`, `near-flat-vertex-r5`, `-r50`); left `boolean_stack-0005` (KH-09).
  2. Met: the fast path alone accepts the same 147 corpus cases, all valid single solids, 99
     exact-oracle volumes within **1.37e-11**, tolerance ≤ 1e-5 mm (input tolerance for
     `fillet-after-chamfer-r1`); the 3 gains through `fillet`: volume deviation ≤ 5.6e-16,
     tolerance ≤ 1e-6 mm.
  3. Met (reworded): on the 183 cases the direct attempt solves, `fillet` is `chain_only`
     (bit-identical, above); harness p50 6.07 ms vs raw 3.27 ms in the same run, per-case median
     ratio hardened/raw **1.83** (KH-03's run: 1.76, p50 9.26 vs 5.10 on a busier machine; the
     first KH-04 order: 5.58).
  4. Met: all 29 out-of-scope direct failures and 0 refused: same as `chain_only`.
  - Bench: `robust` 4.87 ms vs `robust-direct` 4.99 ms (cube-4-vertical), 14.2 vs 16.2 ms
    (cube-12-edges): equal within noise; `fast-path` alone 12.4 ms.
  5. Met: 0 regressions against `fillet-baseline.toml`; 186/191 overall, 0 invalid `Ok`.
- **Leftovers:** unchanged (pipe blends, extended ends on circular spines, `boolean_stack-0005`
  for KH-09). The faster local trimming step is no longer needed for Done-when 3.

### 2026-11-30 - KH-14 amg-nurbs compatibility, skinning and checks landed (lane A)
- **Landed** in `crates/amg-nurbs` (no new dependency): `pub mod skin` (`skin/mod.rs` types,
  `skin/compat.rs` `make_compatible`, `skin/loft.rs` `loft_surfaces`) and `pub mod check`
  (`boundary_continuity`, `curve_surface_deviation`, `curve_curve_deviation`) with the S20
  Interfaces signatures. Tests: `tests/skin.rs` (proptests + measured tests),
  `tests/golden_skin.rs` with goldens `tests/golden/nurbs/skin_dome.json` and
  `skin_approximated.json` (`AMG_BLESS=1` rewrites), unit tests per module; bench
  `benches/skin.rs`. The amg-nurbs suite (109 tests) runs in about 3.8 s under nextest.
- **Measured** (tests print them):
  1. Exact path: 256 random sets (degree 1–5, half rational, different knot vectors) give
     outputs within 9.9e-2·ε of the inputs (ε = 1e-12·max(1, D)). Approximated path (24 sets,
     forced): worst 9.05e-6 mm ≤ `fit_tol` 1e-5, at most 79 poles ≤ `max_poles`; end points
     exact, end tangents within 1e-9 relative, planar rational arcs stay planar (|z| < 1e-12).
     `exact_pole_limit_boundary` checks Exact at limit = union pole count and Approximated at
     union − 1.
  2. Section reproduction, exact path: 128 random lofts (one in three closed, rational and apex
     sections included) worst 2.7e-3·ε; approximated skin `max_section_error` 1.1e-13 mm, the
     rational-weight fallback 6.1e-6 mm (≤ `fit_tol`).
  3. Shared patch boundaries (and the v-seam of closed lofts) are compared with `to_bits` in
     every skin test. G1 across tangent-merged segments (100 samples per boundary): exact path
     1.4e-15 rad, repaired splines 7.8e-13 rad, repaired rational arcs 1.3e-14 rad.
  4. G1 / G2 end conditions vs analytic plane: 0 rad / 0 relative; vs cylinder (rim and ruling
     cases): 5.0e-15 rad / 8.7e-14 relative (100 boundary samples). `PointTangent` apex: S_v off
     the tangent plane by at most 7.4e-16 rad.
  5. Two sections without end conditions: degree 1 in v, 2 v-poles, every point on the ruling.
  6. Bench (criterion, shared machine with another worker building): 6 sections × 8 segments
     exact path **0.67 ms** (< 2, 1284 poles), approximated **8.6 ms** (< 10, 1056 poles, max
     section error 1.0e-6 mm); exact + G1 start 1.1 ms; `make_compatible` of 6 segments 16 µs;
     `boundary_continuity` 100 samples 0.35 ms; `curve_surface_deviation` 100 samples 11 ms.
- **Semantics / deviations** (the S20 Interfaces comments point here):
  - End-condition directions point toward the loft interior (toward the neighbouring section):
    `S_v = +m·dir` at the first section, `S_v = −m·dir` at the last. Magnitudes are
    `m = weight · L / Δv` (L = mean distance between the end section's control points and its
    neighbour's, Δv = end gap of the v-parameters), so weight 1 is the natural speed for any
    v-parametrisation; nurbs note §5.3 says `weight · L`, which is the same for two sections on
    `[0, 1]`. `Smooth` sets the normal part of `S_vv` to `κ_n |S_v|²` and keeps the tangential
    part of the G1-only skin (note §5.3). Field targets are sampled at the Greville abscissae
    + 4 points per span and fitted by LSQ in the section's u-basis; vertex values are shared.
  - `LoftSurfaces::v_params` has one value per section, plus the closing value when `closed`.
    `VParams::Explicit` takes the same count. Closed lofts are periodic in v, clamped at the
    first section; `closed` or `ruled` with end conditions, and point sections in closed lofts,
    are `Degenerate`.
  - Additive derives: `SkinOpts: Debug`, manual `Debug` for `EndCondition` (`dyn` fields print
    as `..`).
  - Approximated path (note §5.2): the shared knot vector is built by merging clusters of
    neighbouring union knots (multiplicity-weighted averages) rather than eq. 9.8 averaging, so
    every source joint keeps a nearby target knot; n starts at `min(max input poles,
    max_poles)` and grows by ≥ 25 % or to the count an h^p convergence estimate predicts.
    Outputs are at least cubic. End tangents are always kept (not only at G1 vertices), which
    is what keeps G1 across tangent-merged segments. `TooManyPoles { needed: max_poles + 1 }`
    is a lower bound.
  - Tangent-merged vertices whose exact compatible curves would break G1 (different left/right
    speed ratios per section, or non-uniform rational weights) are re-approximated with end
    tangents of one common ratio (`CompatMethod::Approximated` for those patches).
  - Rational sections are skinned in homogeneous space with per-segment weight scaling so
    neighbours agree at shared vertices; if the interpolated weights turn non-positive, the
    loft is rebuilt from non-rational approximations of all sections.
  - Crate-internal `fit` changes (same crate, no public API change): `onto_knots_mapped`
    (`approximate_onto_knots` with an optional Hermite parameter map for prescribed end speeds
    and a cheap error floor / early abort), `closed_core` (periodic interpolation at given
    parameters, shared by every column of a closed skin), a fix in `lsq::solve_poles` (the
    basis cache was not filled when every pole is fixed by constraints), and the error measure
    of `approximate_onto_knots` now refines at most the 8 largest local maxima (bounded cost for
    near-exact fits). The KH-13 tests pass unchanged.
- **Gates:** `cargo fmt` clean (per package; `cargo fmt --all --check` itself fails on this
  Windows machine with "os error 206", command line too long, independent of KH-14),
  `cargo clippy --workspace --all-targets -- -D warnings` clean, `cargo nextest run -p amg-nurbs`
  109/109.
- **Leftovers:** the `CrossBoundaryField` implementation for B-rep faces belongs to KH-08
  (amg-brep). `check` uses the certified closest point and is slow (≈ 0.1 ms per surface
  sample); fine for tests and validation, not for inner loops.

### 2026-11-30 - KH-15 amg-nurbs Gordon surfaces, rotation-minimising frames, centerline sections (lane A)
- **Landed** in `crates/amg-nurbs` (no new dependency): `pub mod gordon` (`gordon/mod.rs` build
  and boolean sum, `gordon/network.rs` crossings / sort / orientation / trimming,
  `gordon/reparam.rs` Fritsch–Carlson maps and family fits) and `pub mod frames`
  (`rotation_minimizing`, `centerline_sections`) with the Interfaces signatures. Tests:
  `tests/gordon.rs` (synthetic networks, errors, sorting, counter-test),
  `tests/gordon_tigl.rs` (TiGL fixtures and counter-test), `tests/frames.rs`,
  `tests/golden_gordon.rs` with `tests/golden/nurbs/gordon_3x3.json` and `gordon_closed.json`
  (`AMG_BLESS=1` rewrites them); bench `benches/gordon.rs`. Fixtures: the 12 TiGL
  `CurveNetworks` (`profiles.brep` / `guides.brep`, Apache-2.0, commit d6a562c6, 852 KB,
  plain files, not LFS) in `testdata/kernel/loft/tigl/`, with an attribution README and the
  licence text. The `THIRD_PARTY.md` row moved from Planned to In use. The test reads the
  BRep text subset the fixtures use (type 7 B-splines, type 8 trimmed curves) and takes the
  full curve of each edge, as TiGL's own test does. The amg-nurbs suite has 133 tests and runs
  in about 80 s under nextest (the two TiGL tests take about 50 s and 45 s).
- **Algorithm** (nurbs note §6; deviations below):
  1. **Crossings.** Each curve is sampled into a polyline with two levels of bounding boxes.
     Candidate segment pairs seed a clamped Newton iteration on `|f(s) − g(t)|²`. Crossings
     closer than `max(10·net_tol, 1e-9·D)` count as one. No crossing within `net_tol` gives
     `NetworkMiss` (input indices and the closest distance found); two or more give
     `NetworkMultiple`.
  2. **Sorting.** Profiles are ordered along the first guide and guides along the first
     profile, and reversed curves are flipped (cyclically for closed curves). A closed family
     crossed by only two curves is oriented by its tangents. Open curves are trimmed to their
     outer crossings, closed curves are split and rejoined at the first crossing, and all are
     normalised to `[0, 1]`. A curve whose crossings all sit at the same points as an earlier
     curve's is dropped and reports the earlier curve's parameter (the spiralwing and wing3
     fixtures list the seam guide twice).
  3. **Common parameters.** `ū` / `v̄` are the mean crossing parameters. A non-rational family
     whose crossings are already within 1e-12 of them goes through `skin::make_compatible`
     unchanged (exact, the maps are the identity). Otherwise each curve is refitted as `c ∘ φ`,
     with `φ` the Fritsch–Carlson map from `ū` to the curve's crossings (periodic end slopes
     for closed curves). The whole family shares **one** knot vector:
     - the common parameters, with multiplicity p − 1 (φ is C1 there);
     - every C0 joint of an input, mapped through `φ⁻¹`, with multiplicity p;
     - the other input knots, mapped and clustered across the family;
     - uniform knots in every interval, refined until each curve is within `fit_tol / 4`.

     The error is the geometric distance at span midpoints, and the parametric distance at
     the crossing nodes, which get weight 1e4 in the least squares. End points and end
     derivatives `c'·φ'` are exact. The output degree is `max(3, input degrees)`.
  4. **Boolean sum.** Each crossing point is the mean of the profile and guide point. `S_p`
     (profiles skinned at `v̄`), `S_g` (guides skinned at `ū`) and `T` (the crossing grid) use
     the same interpolation in each direction: `fit::interpolate` with explicit parameters,
     or `closed_core` for closed families, at degree `min(degree, count − 1)`. Degree
     elevation and knot union make the three surfaces compatible exactly, then
     `S = S_p + S_g − T` pole-wise.
  5. **`max_network_error`.** 101 samples `c(φ(t))` per prepared curve are measured to
     `S(t, v̄_i)` (guides: `S(ū_j, t)`). Above `fit_tol / 100`, a Newton foot point from that
     parameter replaces the value. The result is an upper bound of the true distance at those
     samples.
- **Measured** (the tests print these; "certified" means `check::curve_surface_deviation`):
  1. **Network reproduction**, limit `max(fit_tol 1e-5, 1e-12·D)` (the TiGL figures are in model
     units):
     - Bilinear 2×2: exact (7.3e-15 mm), and equal to the bilinear patch within 1e-12.
     - Iso-curve 5×6 of a bicubic patch at non-uniform parameters (exact path): 4.3e-14 mm,
       below ε, 9×7 poles.
     - Non-uniform 3×3, 3×4, 4×4, 4×5, 5×5, 5×6, 6×6, 6×7 and 2×4: `max_network_error`
       1.1e-6…2.4e-6 mm, certified 2.1e-7…1.9e-6 mm, 158…245 × 24…133 poles.
     - Shuffled and reversed 5×5: the same error, and the parameters follow the input order.
     - Closed tubes 3×4, 4×5 and 5×6 (seams away from the guides) and the transposed 4×5:
       1.2e-6…1.8e-6 / 7.3e-7…1.3e-6 mm, 615…741 × 39…59 poles.
     - TiGL fixtures, `max_network_error` / certified (7 samples per curve, only on surfaces up
       to 40 000 poles):

       | Fixture | max_network_error | certified | note |
       |---|---|---|---|
       | nacelle | 4.2e-6 | 4.5e-7 | |
       | full_nacelle | 1.9e-12 | 1.4e-12 | closed, exact path |
       | wing2 | 1.8e-6 | 4.7e-8 | |
       | test_surface4, test_surface4_sorted | 7.4e-7 | 3.0e-7 | |
       | wing3 | 1.2e-6 | 1.2e-7 | closed, 2 guides |
       | bellyfairing | 2.2e-6 | 1.6e-6 | |
       | helibody 6×73 | 2.3e-6 | 6.6e-7 | closed |
       | fuselage1 10×9 | 1.8e-6 | not run | closed |
       | fuselage2 | 1.1e-6 | not run | |
       | ffd 6×11 | 1.9e-6 | not run | 1484×448 poles |
       | **spiralwing** | **2.0e-4** | **1.9e-4** | network itself misses by 3.84e-4 |

     Spiralwing's own curves miss each other by up to 3.84e-4 (the closest distance of a
     profile × guide pair), so no surface can do better than about half that. The test holds
     spiralwing to `max(fit_tol, ε, mismatch)` and every other fixture to `max(fit_tol, ε)`.
     The fixture runs need `net_tol` 1e-3 (TiGL's own intersection tolerance) and
     `max_poles` 2000 (ffd has a 416-pole guide).
  2. **Network errors.** A guide lifted 0.5 mm gives `NetworkMiss { profile: 0, guide: 2,
     distance: 0.497 }`. A guide lifted 5e-5 mm still builds, and lifting it a further 1e-4 mm
     makes it miss. A guide crossing a profile twice gives
     `NetworkMultiple { profile: 1, guide: 1 }`.
  3. **Counter-test.** `gordon_uniform_shortcut` uses uniform crossing parameters and degree-1
     skins and tensor term. It misses the synthetic 3×3…6×6 networks by 9.4e-2…1.8e-1 mm,
     where the KH-15 Gordon stays within 1.1e-6…1.9e-6 mm. It misses every TiGL fixture by more
     than 100·fit_tol (certified, at the first interior sample over that limit: from 1.0e-3 for
     helibody to 27.8 for nacelle).
  4. **RMF.**
     - Orthonormal to 1.5e-15 (40 random curves × 1001 frames).
     - Planar quintic: normal drift 4.2e-15.
     - Quintic helix (3 turns), 1000 steps: RMF − Frenet = −2.234142463444 rad against
       `−∫τ ds` = −2.234142463439 rad (Gauss–Legendre on the spline's own torsion), so the
       error is 4.9e-12 rad.
  5. **Centerline sections.**
     - The originals come back bit-identical at positions `k·(per_gap + 1)`.
     - Identical rectangles at 4 feet on a non-planar centerline give intermediates within
       7.2e-14 mm of the rectangle placed on an independently computed fine RMF.
     - Twisted, growing sections ending in an apex: the largest frame-angle step between
       neighbours is 1.67°.
  6. **Bench** (criterion, release build, shared machine):

     | Case | Time |
     |---|---|
     | Gordon 5×5 non-uniform (budget < 20 ms, 235×134 poles) | **15.2 ms** (median of 21 runs 18.1 ms) |
     | Gordon 5×5 iso-curves, exact path | 3.1 ms |
     | Gordon 6×6 non-uniform | 20.4 ms |
     | `rotation_minimizing`, 1000 frames | 0.17 ms |
     | `centerline_sections`, 4 sections × 4 per gap | 0.19 ms |
- **Deviations and semantics:**
  - `GordonOpts::default().compat.max_poles` is 1000 (`gordon::DEFAULT_MAX_POLES`), not the
    `CompatOpts` default of 200. A reparametrised family on one knot vector needs 150–250
    poles at `fit_tol` 1e-5 mm on the synthetic networks and up to 1484 on ffd; the tight
    error budget (about 1e-7 relative) drives this. The note's per-curve "approximate onto a
    knot vector containing ū_j" was tried first, but the per-curve knot vectors unite into
    much larger families.
  - The reparametrised curves are least-squares fits of `c ∘ φ` on shared knots, with the
    input joints clustered, rather than `approximate_onto_knots` per curve. Hoschek correction
    was tried and did not help here.
  - Crossing nodes are weighted (1e4), not interpolated exactly. Their error is measured and
    stays within `fit_tol / 4`.
  - Rational inputs are always approximated to non-rational unless the family is
    non-rational and already on common parameters. The note's rule that exact circle
    networks stay exact when every family shares weights is not implemented (leftover).
  - Open curves are trimmed to their outer crossings, so a rail that runs past the first or
    last section is cut. The note does not cover this case.
  - Duplicate curves are dropped (see Algorithm 2). `NetworkMiss` reports the first missing
    pair in input order, profile-major.
  - `centerline_sections` cannot see the skin's v-scheme, so it interpolates the local poles
    with a cubic at the centerline foot parameters. Each foot point is the closest centerline
    point to the mean of 16 samples per segment. The result does not depend on the initial
    normal, because the RMF is rotation-equivariant.
- **Gates:**
  - Formatting: `cargo fmt -p amg-nurbs --check` and rustfmt `--check` over every workspace
    `.rs` file are clean. `cargo fmt --all --check` itself still fails with os error 206 (see
    KH-14).
  - `cargo clippy --workspace --all-targets -- -D warnings` is clean, with
    `AMG_VCPKG_INSTALLED` pointing at an existing vcpkg tree.
  - `cargo nextest run -p amg-nurbs`: 133/133 pass, 2 skipped as before. The KH-14 goldens are
    unchanged.
- **Leftovers:**
  - KH-16 Done-when 5 (KH-15 Gordon against OCCT `GeomFill_Gordon` on the TiGL set, within
    1e-4 mm) lives in the `amg-brep` tests, outside this WP's target. The fixtures are now in
    the repository for it.
  - Exact rational circle networks (note §6) are approximated within `fit_tol`.
  - Gordon surfaces carry many poles for strongly non-uniform networks (600–740 in u for the
    tubes). A shared knot vector that aligns the mapped joints would reduce this.
  - The TiGL tests are slow under the dev profile (about 50 s and 45 s) and could move to a
    corpus job.

### 2026-11-30 - KH-06 loft section preprocessing `robust::loft::prepare` (lane A)
- **Landed in `amg-brep`** (additive; see Interface changes):
  - New public module `robust::loft`:
    - the loft types of the Interfaces (`SectionInput`, `EndSpec`, `MapPoint`, `Guide`,
      `LoftSpec` with `LoftSpec::new`, `LoftEngine`, `LoftDiagnostics`, `LoftWarning`,
      `LoftOutput`, `LoftError`, `SectionProblem`);
    - `prepare`, plus its kernel-free core `prepare_sections` with `PrepareOpts`;
    - the constants `MERGE_ANGLE`, `SNAP_FRACTION` and `HIGH_TWIST_DEG`.

    `build` and `LoftSpecRecord` are left for KH-08.
  - `prepare` reads each section as a chain: `wire_to_chain`, or a face's outer wire with
    every edge turned to follow its predecessor. It then runs these stages (module docs):
    1. validation;
    2. tangent-chain merge with `join`;
    3. orientation;
    4. user mapping points become hard splits;
    5. start alignment of closed sections;
    6. edge-count matching;
    7. diagnostics.
  - Details of the stages:
    - Orientation: closed sections run counter-clockwise about the loft direction, the first
      one about first → last centroid and every later one consistently with its predecessor.
      Open sections run so that their ends are closest to the previous section's ends.
    - Start alignment: the twist cost is computed over 64 arc-length samples as
      Σ(1 − cos of the radial angle about the gap axis) + Σ(corresponding distance / size)².
      Candidates are a section's vertices. A **free seam** (a closed section that is G1
      everywhere, merged into one curve) is placed by grid + golden search on Catmull-Rom
      interpolated exact samples, then one exact parabola step. Alignment starts at the
      first section with corners. A gap with user mapping takes its start from the mapping
      (piecewise linear through the mapped pairs).
    - Matching: every section maps its arc-length fractions to one global list of matched
      vertices. Along that chain the maps are composed through the mapped gaps. A vertex
      within 2 % of a global vertex is reused (an order-preserving DP; each global vertex at
      most once, hard vertices only exactly). Every other vertex becomes a new global vertex,
      which the other sections are split at, proportionally between their own matched
      vertices. Splits and joins are exact, so arc length is kept and mapped points are
      vertices.
    - Diagnostics: correspondence lines per gap (the closing gap included for a closed loft),
      the signed mean twist per gap, and the `HighTwist` and `CrossingCorrespondence`
      warnings.
  - `LoftError::{class, section, to_kernel_error}`. `to_kernel_error` gives
    `LocalOpFailed { op: "loft" }` with a `"SectionPreprocess: …"` message, and
    `FailureClass::tagged` now also knows `SectionPreprocess`. `impl Diagnostic for
    LoftError`.
  - Corpus: `Strategy::Prepared` (`"prepared"`; in `Strategy::LOFT` and `EVERY`), with
    `corpus::loft::to_prepared`. `CaseRecord::prepare_millis` (serde default, omitted when
    absent). For `prepared`, `label_record` uses a hazard class only when `prepare` failed;
    otherwise it uses the observed stage. `observed_stage` counts a `SectionPreprocess` error
    as preprocessing. The `kernel-harness` example accepts `--strategy prepared`.
  - `tests/golden/kernel/loft-baseline.toml` gained `[strategy.prepared]` (150 ids). The raw and
    pipe_shell sets are unchanged and were re-measured identical.
- **Done-when evidence** (tables in `kernel-metrics.md`):
  1. Met. `full_loft_corpus` (OCCT 8.0.1) asserts that no `prepared` record fails in a
     preprocessing class. `golden_loft_smoke` asserts the same on the smoke subset.
     - Before → after: `preprocessing:*` failures 4 (raw) → 0. Success 146 → 148 of 162,
       clean failures 1 → 2 of 2, with the expected `SectionPreprocess` class (0 → 2 class
       matches).
     - The 3 mixed-segment `NotDone`s and the coincident open shell are fixed.
     - What remains is 13 `surface` failures (11 rail and 2 centerline cases, KH-18) and 1
       `validity` failure. That one is `loft_random_stack-0021`, an `InvalidPointOnCurve` from
       `ThruSections`, tagged with four hazards. Raw passes it, so it is the one
       hazard-tagged `prepared` failure (leftover).
  2. Met (`tests/loft_prepare.rs`, 256 fixed-seed cases per property). The generator makes
     2–5 tilted star polygons (3–11 corners), a quarter of them circles of 3–11 arcs, with
     random starts and directions. Checked:
     - segment counts equal;
     - arc length kept within 1e-9 relative, with every polygon corner still a vertex;
     - one random mapping per gap: both mapped points are the same matched vertex (within
       1e-8 mm);
     - correspondence lines unchanged when every section but the alignment anchor is
       relabelled cyclically and reversed (and the anchor reversed): within 1e-8 mm with
       polygons only, within 1e-5 mm when free seams are involved (seen ≤ 3e-10).

     During development the properties also passed 3 × 3000 random cases.
  3. Met. `every_section_problem_has_a_fixture_with_the_right_index` covers all 9 variants
     with 15 fixtures, among them a bow tie, a crossing open section, an apex in the
     neighbour's plane, a mapping onto a point section and crossing mapping points.
  4. Met. `benches/loft_prepare.rs` (release): 6 × 32-gon sections 1.65 ms; with every other
     section a circle of 32 arcs (free seams) 3.86 ms. Budget 5 ms. `prepare_is_fast_enough`
     asserts the budget in optimised builds and prints 1.8–2.9 ms at the test profile.
- **Deviations:**
  - Additive interface items: `SectionProblem::{MappingConflict, Coincident, TooFew}`,
    `LoftError::Input`, `prepare_sections` and `PrepareOpts`, `SectionProblem: Copy + Eq`.
  - `LoftError::AllEnginesFailed` holds `Box<LoftDiagnostics>` and `Box<RobustReport>`. Unboxed,
    they make every `Result<_, LoftError>` large, which `clippy::result_large_err` rejects.
    Nothing constructs the variant yet (KH-08).
  - A mapping on the closing gap of a closed loft is `MappingOutOfRange` (not supported; the
    alignment cannot satisfy both neighbours of section 0).
  - Twist alignment does not use the centerline tangent (`prepare` ignores rails and
    centerlines, KH-18).
  - Self-intersection is tested for planar sections only (2D in their plane), as the design
    note says. Non-planar sections are not tested.
  - The corpus stub (`to_prepared`) is more than "ThruSections on the prepared wires":
    - Segments lying on an input edge's curve are rebuilt on that curve. Converting circle and
      ellipse edges to their exact rational B-spline copies alone made `ThruSections`
      `NotDone` on 4 of 4 probed random stacks.
    - The merged preparation is tried first. If `ThruSections` errs on it, the unmerged one is
      used: merged-only gave 13 `NotDone`s, unmerged-only 5 G1 breaks on tangent chains.

    These are OCCT weaknesses on B-spline sections that KH-08's own builder does not share.
    The fallback stands in for KH-08's engine chain.
  - Joining makes each piece's parameter span its arc length (`join_by_length`). Plain `join`
    keeps the arcs' angle spans next to the lines' length spans, which made OCCT's ruled
    `ThruSections` pair scaled sections wrongly (5 `loft_similar_ruled` volumes 0.2–3 % off).
- **Findings:**
  - Open question 5: the merge angle stays 1e-6 rad. The corpus has G1 joints ≤ 2.1e-14 rad and
    corners ≥ 0.162 rad (`loft_corpus_joint_angles`, ignored measurement test).
  - A sum of plain angles as twist cost has a flat minimum (a median), so free seams were not
    reproducible. The smooth `1 − cos` + squared-distance cost fixes that. Polyline centroids
    and Gauss rules that straddle knots each moved the seam by up to 1e-4. Both are now
    computed per knot span.
- **Leftovers:**
  - `loft_random_stack-0021` (`InvalidPointOnCurve` with `ThruSections` on the prepared wires)
    for KH-08's own builder.
  - DXF-imported sections: measure the merge angle again when such cases exist (Open
    question 5).
  - Mapping on the closing gap of a closed loft.
  - The prepared strategy's `prepare_millis` includes the trial loft of the merged form.
- **Gates:** `cargo fmt -p amg-brep --check` and rustfmt `--check` over every workspace `.rs`
  file are clean. `cargo fmt --all --check` still fails with os error 206 on this machine, as
  KH-14 noted. Clippy with and without `occt` and `cargo nextest run -p amg-brep` with and
  without `occt` are in the WP report (`D:/coding/amalgam-handoff/KH-06.md`).

### 2026-11-30 - KH-08 loft builder `robust::loft::build` (lane A)
- **Landed in `amg-brep`** (additive; see Interface changes): `robust::loft::{build,
  FaceField, DraftField, LoftSpecRecord (+ SectionRecord, EndSpecRecord, GuideRecord,
  VParamsRecord), mesh_self_interference, mesh_self_interference_at}`; private modules
  `loft/build.rs`, `loft/field.rs`, `loft/interference.rs` and `loft/wires.rs` (KH-06's
  prepared-wire code, moved from the corpus stub and shared by it). Tests `tests/loft_build.rs`
  (14), bench `benches/loft_build.rs`, corpus strategy `builder`, numbers in `kernel-metrics.md`.
- **Pipeline:** `prepare` (errors returned at once) → a `chain::Chain` of three engines under the
  caller's `RetryPolicy`:
  1. `LoftOwn`: `loft_surfaces` on the prepared sections with the end conditions mapped from
     `EndSpec` (`Tangent`/`Smooth` through `FaceField`; `Direction` with angle 0 as the section
     normal toward the neighbour, with an angle through `DraftField`, a draft-like take-off;
     `PointTangent` as is). Skin rungs: the spec's `CompatOpts`; on `TooManyPoles` the exact path
     (`exact_pole_limit = usize::MAX`); then the unmerged preparation. Each patch becomes a
     natural-bounds B-spline face (`nurbs_face`), split at C0 v-knots (one face per gap of a
     ruled loft); planar caps from the boundary iso-curves (`make_face` on the fitted plane), the
     section's face for a non-planar `SectionInput::Face`, otherwise the engine fails with a
     `NonPlanarCap` warning; `sew` at `max(fit_tol, tol.linear)` with the solid. Roles: caps
     `LoftSection { index }`, laterals `Lateral`.
  2. `LoftThruSections`: OCCT on the prepared wires (merged, then unmerged on error).
  3. `LoftPipeShell`: every prepared section as a profile along the centerline or a spine through
     the centres, an apex fed first (KH-05 finding).

  The OCCT engines run only with both ends `Free` (they cannot honour end conditions);
  `ThruSections` and the own engine skip guides, so rails fail cleanly (KH-18) and centerlines go
  to `MakePipeShell`. The gate is `p.validation` with `require_solid` for a solid of closed
  sections and the self-interference test whenever BRepCheck runs (BRepCheck off = preview).
  OCCT-engine results must also reproduce the prepared sections within 1e-4 mm (a `MakePipeShell`
  result missed them by 2.99 mm). `LoftOutput.engine` comes from the accepted strategy,
  `max_section_error` from the skin (own) or from Rust closest points on the result's faces (OCCT
  engines; OCCT's `closest_point` took about 0.1 s per query on a fallback result).
- **Self-interference:** not OCCT's `BOPAlgo_ArgumentAnalyzer`. It took 350–400 ms on the typical
  6 × 8 loft (the 300 ms budget), flags every closed one-face lateral (a face meeting itself at
  its seam; KH-06's `prepared` results would have been rejected for it) and ran for more than
  10 minutes on 14-patch random stacks. Instead (`loft/interference.rs`): the own engine samples
  its patches (4 steps per knot span, one v sampling for all patches, samples merged by position
  so neighbours, apexes and seams share vertices), tests triangle pairs that share no vertex
  (sweep and prune, exact segment/triangle tests) and lateral edges against the inside of each
  planar cap. OCCT-engine results get the same crossing test on OCCT's welded tessellation (0.1 %
  of the diagonal), ignoring triangles within 2 edge rings of each other and crossings within 3 %
  of the diagonal of a degenerated edge: OCCT's mesh folds there (hits that moved or vanished with
  the mesh quality on `loft_random_stack-0013` and `loft_apex-0005`/`-0009`, whose volumes match
  their oracles to 1e-11). Own-engine rejections are `Failed(SelfInterference)` attempts (not
  `Rejected`); the points go to `LoftDiagnostics::self_interference`.
- **Failure capture:** a final failure is dumped through `cx.recorder` as `thru_sections` on the
  prepared wires (replayable with KH-01's tools) with the chain's attempts; `loft/spec.json` (the
  `LoftSpecRecord`) and `loft/<n>.brep` (its shapes, text) sit next to the manifest.
- **Done-when evidence** (tables in `kernel-metrics.md`; report `D:/coding/amalgam-handoff/KH-08.md`):
  1. Met: 135 / 137 = 98.5 % of the corpus cases expecting success without rails and centerlines
     (`assert_builder_done_when` in `full_loft_corpus`). All 164: 149 / 162 valid, 2 / 2 clean
     failures with the expected class, 0 crashes, 0 timeouts. Misses: `loft_random_stack-0019`
     (every engine's result self-intersects; raw passes it only because the corpus judge has no
     self-interference check) and the volume of `circle-3-arcs-to-4-arcs` (item 3).
  2. Met: every builder `Ok` passes BRepCheck and the solid check, own results also the
     tessellation cross-check (corpus); closed sections give one closed solid, open ones a shell
     (tests). Two self-intersecting lofts (through their own cap, a tube crossing itself) are
     rejected by every engine, with interference points.
  3. Met with one exception: sections on the B-rep within 7.7e-6 mm (own, 131 results) and
     1.1e-8 mm (`ThruSections`); `MakePipeShell` (centerline) ≤ 5.9e-5 mm. Exact-oracle volumes
     55 / 56 within 1e-6 (max 6.6e-11). `circle-3-arcs-to-4-arcs` is 2.4e-5 low: `amg_nurbs`' G1
     repair re-approximates the patch at the merged circles' tangent seam (sections 6.1e-7 mm).
  4. Met: G1 ≤ 1.5e-8 rad and G2 ≤ 5.0e-15 relative to adjacent planar and cylindrical faces
     (rim of a cylinder's side and top faces, a half cylinder continued across a ruling with
     κ = 1/r), measured on the B-rep with OCCT `eval_surface` at 100 points.
  5. Met: `LoftOutput.engine` and `report.accepted` (`fallback_records_the_engine`);
     `failures_are_captured` checks the dump, its three attempts and the spec record reading back
     into a loft that builds.
  6. Met: release bench 14.6 ms preview, 16.8 ms validated (budgets 100 / 300 ms).
- **Deviations:**
  - The OCCT engines are skipped with non-free end conditions; `Direction` with an angle is a
    per-point draft field, not a single direction.
  - Self-interference as above (own sampled test, not OCCT's analyzer); own-engine rejections are
    `Failed`, not `Rejected`.
  - `LoftError` has no timeout variant: a deadline expiry is `AllEnginesFailed` with the
    `Timeout` attempt in the report.
  - `FailureClass::tagged` also knows `SurfaceConstruction` and `SewingFailed`, so
    `AllEnginesFailed.to_kernel_error()` is classified `SurfaceConstruction` (was `NotDone`).
  - The history of an own-engine result is the sewing's (operands = the built faces) plus roles;
    it does not relate the user's section edges to the result (SOL-11 naming, leftover).
  - `POLICY_VERSION` stays 5: no existing chain changed (`HardenedKernel` does not route lofts).
- **Findings:**
  - `loft_surfaces` with two sections and a `Smooth` end fails (`too few points for the degree`):
    its G1-only helper skin has one constraint row fewer than the cubic needs. With three
    sections it works (the test uses three). Belongs to `amg-nurbs` (KH-14 follow-up).
  - OCCT mass properties misread a C0-in-v B-spline face (a ruled multi-section patch) by
    1.5e-5 relative; splitting at the C0 knots gives 2.5e-15.
- **Leftovers:** history from the user's section edges to the lateral faces (SOL-11); the
  two-section `Smooth` case in `amg-nurbs`; non-planar caps of wire sections need a filling face
  (none in the kernel; the engine falls through to `ThruSections` today); rails and centerlines
  in the own engine (KH-18); the expectation of `loft_random_stack-0019` (it self-intersects)
  could be relabelled in the corpus.

### 2026-11-30 - KH-18 loft rails and centerlines in the builder (lane A)
- **Landed in `amg-brep`** (additive; see Interface changes): private module
  `robust/loft/guide.rs` (rail reading and crossings, rail columns, per-patch Gordon networks,
  centerline curve); `build.rs` reads the guides, runs them through the own engine and adds the
  `LoftOcctGordon` engine; public `build_with`, `centerline_skin_sections`, `RAIL_NET_TOL`,
  `LoftError::Guide`. Tests `tests/loft_guides.rs` (7), KH-18 assertions in
  `kernel_corpus::full_loft_corpus`, two bench groups in `benches/loft_build.rs`, numbers in
  `kernel-metrics.md`, `loft-baseline.toml` `[strategy.builder]` + 11 rail ids. No `amg-nurbs`,
  `BrepKernel`, `KernelOp` or `amg-occt-sys` change, no new dependency.
- **Rails** (design note §4 "Rails"):
  1. Each rail shape (edge or wire) is joined into one curve. Its closest approach to every
     section as read (coarse sample pairs, then alternating exact projections) must be within
     `RAIL_NET_TOL` = 1e-4 mm (`GordonOpts::default().net_tol`), else
     `RailMiss { rail, section, distance }` before preprocessing. Rails are turned to run from
     the first section to the last.
  2. The crossings become `MapPoint`s (arc-length fractions on the sections as given), so
     `prepare` makes them hard matched vertices; KH-06's mapping machinery does the splitting,
     alignment and matching unchanged.
  3. After preparation each rail must run through one matched vertex index of every section
     (`rail_columns`). Closed sections of one segment are split at their arc-length middle, so
     every patch has two different split lines.
  4. The plain skin (`loft_surfaces`, end conditions and all) is built first. A patch with no
     rail on either side stays the skin's patch; every other patch is an `amg_nurbs::gordon`
     surface with the sections' segments as profiles and its two split lines as guides: the
     rail, or the skin's iso-curve where there is no rail (`GordonOpts` with `net_tol` 1e-4 and
     `max_poles` at least 1000). The result is turned to the skin's u/v orientation.
  5. Faces, caps and sewing as in KH-08. The patch self-interference test needs shared
     v-samples, which Gordon patches do not have, so a validated railed result gets the crossing
     test on OCCT's tessellation after sewing instead.
  6. `LoftOcctGordon` runs the same pipeline with OCCT `GeomFill_Gordon` patches
     (`nurbs_conv::oracle::gordon`, status `Done` only), turned by their corners and measured
     with `check::curve_surface_deviation` (32 samples per curve).
- **Centerline:** the path is joined into one curve; the own engine skins
  `frames::centerline_sections(prepared, path, per_gap)` (KH-15: RMF frames, the originals
  bit-identical), with the exact compatibility path when the local sections need more than
  `max_poles` (3 corpus cases needed it). `MakePipeShell` stays the fallback.
- **Done-when evidence** (tables in `kernel-metrics.md`; report
  `D:/coding/amalgam-handoff/KH-18.md`):
  1. Met: 160 / 162 = 98.8 % on the whole corpus (`full_loft_corpus` now asserts it); rails
     11 / 11, centerlines 14 / 14 (13 own, 1 `MakePipeShell`); without guides unchanged at
     135 / 137. The one invalid `Ok` is KH-08's excepted `circle-3-arcs-to-4-arcs` (volume
     2.4e-5 low); no new one.
  2. Met: railed own results reproduce their rails within 2.0e-6 mm (corpus) and 7.8e-7 mm
     (tests), sections within 7.2e-11 mm; the largest tolerance after sewing is 4.4e-6 mm
     (at most 1e-5; asserted in the corpus run and the tests).
  3. Met: `RailMiss { rail: 1, section: 2, distance: 0.482 }` for a rail ending 0.5 mm off the
     last section, `RailMiss { rail: 0, section: 1, .. }` for one missing the middle section.
  4. Met: centerline sections within 1.3e-13 mm (corpus own results) and 2.6e-14 mm (test);
     largest frame step between neighbouring skinned sections 3.0° (limit 5°) on a non-planar
     path with turned rectangles and 4 intermediates per gap.
  - Speed (release bench): rails 50.0 / 59.8 ms, centerline 33.7 / 44.4 ms (preview /
    validated; budgets 100 / 300 ms); KH-08's typical loft unchanged at 14.7 / 17.2 ms.
- **Deviations:**
  - Rails on a closed loft (`LoftSpec::closed`) and rails with point sections are not
    supported: the own engines fail (`AllEnginesFailed`). A mapping cannot sit on the closing
    gap (KH-06).
  - Gordon patches ignore end conditions; only the plain skin's patches (and so the non-rail
    guides) carry them.
  - A railed patch is G0 across its rails and across the skin iso-curves next to them: each
    patch is its own two-guide Gordon network (linear across the patch in u). Polygon sections
    have corners there anyway; on smooth sections (a circle with one rail) the rail shows as a
    crease.
  - Gordon patches split into several faces where the rail has C0 knots (`spline_wire` rails
    are joined Bezier pieces), so railed solids have more faces than the plain loft.
- **Findings:** `loft_centerline-0000` goes to `MakePipeShell`: with intermediate sections the
  own skin dips through its start cap (the first two sections differ 1.8 times in area 6.6 mm
  apart), found by the own patch test and missed by the tessellation test. The
  `circle-3-arcs-to-4-arcs` volume error comes from the different rational parametrisations of
  the 3- and 4-arc circles (the G1-repaired skin pairs points at different angles), which is
  `amg-nurbs` work.
- **Leftovers:** G1 across rails on smooth sections (a whole-network Gordon over all split lines
  would give it); rails on closed lofts and with point sections; the `circle-3-arcs-to-4-arcs`
  exception (`amg-nurbs`, KH-14 follow-up); SOL-11 can draw `centerline_skin_sections`.

### 2026-12-02 - KH-19 three-edge corner patches (Review)
- **Landed (`amg-brep`, all in `robust`):** the analytic fast path (KH-04) now plans
  three-edge corners. At a vertex of three planes where exactly three filleted straight edges
  meet, each blend's tool stops at a **setback** plane (`End::Setback`): the farthest the two
  contact strips on each face overlap (their parallelogram, and the point `K` where the contact
  lines cross) plus 25 %, at least 0.5 r. New `robust::corner` (Interfaces): `finish` takes the
  booleans' result, (1) imprints on each face the quadratic Bézier `a_i → K → a_j` between the
  contact points (`split_faces`; it leaves each contact point along its contact line, square to
  the blend's end arc), (2) removes the 3 face pieces and 3 steps around the vertex (a 6-sided
  hole), (3) fills it, (4) sews (`sew`, 1e-4 mm, `make_solid`) and checks G0 ≤ 1e-5 mm and
  G1 ≤ 0.5° at 50 samples on every patch edge (`continuity`; foot points by Gauss-Newton on the
  faces' NURBS forms, about 0.1 s per corner instead of 1 s with OCCT projections). History:
  KH-04's composed with the split and the sewing; the corner vertex is `Generated` into the
  patch faces (`OpRole::CornerPatch`); the attempt is `StrategyId::CornerPatch`.
- **Own patch (`corner/own.rs`):** central split of the N-sided hole into N quads around a
  centre `Z`; internal Hermite curves from the side midpoints arrive at `Z` spread evenly
  around `n_Z`; ribbons (cross derivatives) in each boundary's tangent plane (the support's,
  or a field turning from the support's normal, to first order, into `n_Z` along the internal
  curves); each quad is a Coons-Gregory patch, sampled on a 33 × 33 Chebyshev-Lobatto grid and
  interpolated by a bicubic B-spline with the ribbons as end derivatives. One twist per quad
  corner (the mean of the two ribbons', imposed on both) makes the corners compatible so the
  tensor spline can follow; a spline-level self-check tries 4 variants (even/natural arrivals ×
  one/two twists) and keeps the first under 0.4°. What it took: straight face paths gave
  nearly flat hole corners (up to 171°) whose plane/cylinder twists disagree (1-2° after the
  fit); following the support's normal into the hole turned fast near a cylinder's axis (11°);
  thin quads at `Z` (arrivals 17° apart) and anisotropic quads needed the even spread, the
  shared twist and the denser grid.
- **Mixed two-blend vertices:** two blends of the same convexity at a vertex whose third edge
  is the other way (a reflex corner of the face they share; `prism_mixed_edges-0008`'s top
  edges at a reflex polygon vertex) were out of scope (`extended` needs all three edges alike);
  each blend now ends in its section plane through the vertex (`End::Exact`), where its edge
  ends. The result passes the volume oracle.
- **Open question 2 closed: the own patch** (`corner::DEFAULT_PATCH`). Both candidates on all
  19 corpus cases with corners (41 corners): own 19 / 19 within bounds, worst G0 1.1e-7 mm, G1
  0.0009° to the faces around, 0.22° between its quads; `GeomPlate` through the existing
  `fill_patch` (`BRepOffsetAPI_MakeFilling` defaults) 0 / 19, gaps 1.1e-4 … 2.8e-3 mm and
  0.23 … 1.9°. Table in `kernel-metrics.md` (KH-19).
- **Done-when:** 1. `corner3` hardened 22 / 23 (95.7 %; 19 / 23 before): `prism_mixed_edges-0008`,
  `-0013`, `-0016` gained (`MakeFillet` gives invalid results there; the chain now accepts
  `CornerPatch`); `cube-all-edges-r5-sphere` still fails (r = half the cube: the strips meet at
  the face centres, no setback fits; out of scope). 2. 41 corpus corner patches at 50 samples:
  G0 ≤ 1.1e-7 mm, G1 ≤ 0.0009° to the faces around and ≤ 0.22° between quads; the fillet
  itself refuses a patch outside the bounds. 3. Both measured (above). 4. Full corpus: hardened
  189 / 191 (186 before), raw unchanged (183 / 191), invalid Ok 0, no regressions; baseline
  rewritten (3 hardened ids added, `policy-6`).
- **Timings:** per corner p50 0.30 s, p95 0.38 s (debug test profile; 0.52 / 1.08 s with four
  test threads on the shared machine): split 5-10 ms, quads 30-60 ms (4 variants at most), sewing
  10-20 ms, check about 0.1 s, history 30 ms; the rest is the booleans. On the corpus the corner
  patch only runs after `MakeFillet` fails: 0008 / 0013 / 0016 take 949 / 527 / 470 ms through
  the whole chain (harness, hardened). Over 100 ms, so features run it as they run the chain:
  `amg-features::solid::fillet` already calls it inside its `amg-jobs` job (deadline, cancel,
  progress); the corner pass checks cancellation between steps and quads.
- **Deviations:** (a) `robust_fillet_analytic.rs`: `other_specs_and_shapes_are_out_of_scope`
  asserted a box's three-edge corner is out of scope; it is in scope now (assertion flipped);
  `other_cases_equal_the_chain_alone` also accepts `CornerPatch` as a fast-path gain. (b)
  `POLICY_VERSION` 5 → 6 (`tests/robust.rs`; `fillet-baseline.toml` rewritten from the harness
  run; `loft-baseline.toml` keeps its `policy-5` stamp, loft results do not change). (c) The
  `GeomPlate` candidate is measured at `fill_patch`'s defaults (degree 3, 15 points, 2
  iterations): R14's tunable `plate.cpp` was not written, since the own patch meets every bound
  with margin and `GeomPlate`'s gaps are 11-280 times the G0 bound. (d) `cargo fmt --all --check`
  fails on this Windows worktree with "The filename or extension is too long (os error 206)"
  (the file list of 24 packages); `cargo fmt -p <pkg> --check` passes for every package.
- **Leftovers:** corners with curved faces or edges, four or more edges at a vertex, and the
  face-consuming r = half-size case stay with the KH-03 chain (KH-10 territory). A tuned
  `GeomPlate` shim if a later WP wants a one-face patch. The own patch's quads are G1 to each
  other only to the fit's 0.22°; a G1-exact construction (shared boundary spline data) would
  make the seam bit-tangent (KH-10).

### 2026-12-02 - KH-22 shell on fully filleted parts (Review)
- **Root cause (IO-20).** `filleted_box.step` (10 × 20 × 30, every edge r 1, 26 faces) shelled
  1 mm inward with the top removed hits three separate OCCT failures:
  1. **Collapse.** The wall reaches the centre of curvature of all 20 blends (12 edge
     cylinders, 8 corner balls; t = r). The offset shim's collapse check refuses them, which is
     the "shell failed on 20 sub-shape(s)" message. Below the radius (t 0.5) the second failure
     takes over.
  2. **Tangent opening.** A removed face tangent to blends that stay: the blends' offsets never
     meet the removed face's surface, so `MakeThickSolid` cannot trim them. It returns the body
     unchanged (inward, intersection join), or an invalid shape (inward with arc join, and every
     outward shell with an opening).
  3. **Closed offset as a shell.** `MakeOffsetShape` of a solid whose edges are all tangent
     returns a closed shell with no solid, which the shim reported as an error.

  With the tangent chain on (the feature default), the chain from the top crosses every blend
  of a fully filleted box. It removes all 20 blends and leaves 5 separate walls. That is the
  "every face is removed" half of the IO-20 note.
- **Fix (no pre-split or per-face sewing needed): `robust::shell`, a two-strategy chain.**
  1. `Direct` is the kernel's shell; a result without `ShellInner` faces counts as a failed
     attempt (`NO_WALLS`).
  2. `ShellCavity`:
     - Inward collapsing blends are defeatured first. This is exact for rolling-ball blends:
       eroding a convex rounded body by d ≥ r gives the same result as eroding the sharp one.
       At most 3 rounds.
     - The core is the closed offset of the part.
     - Each removed face's image on the core is swept back along the face normal (a prism for
       planar faces, `thicken` for curved ones). Inward the sweep passes the face by
       max(d, 1 % of the diagonal); outward it stops exactly at the face.
     - Result: `part − (core ∪ sweeps)` inward, `core − (part ∪ sweeps)` outward, through the
       GF booleans and the policy's fuzzy ladder.
     - The history is rewritten as a shell's: kept faces `Modified` 1:1, walls `Generated` +
       `ShellInner` from the face they offset, the rim and what is left of a removed face
       `Generated` + `Lateral` from that face, removed faces not `Modified`.

  When the intersection-join offset fails for a reason other than a collapse, the other join is
  tried. Its result is taken only if it adds no face, which means no join face was needed. This
  covers OCCT's empty intersection offset of a box with rounded top edges and sharp vertical
  edges.

  The shim makes closed offset shells solids (`ShapeFix_Solid::SolidFromShell`). The gate
  requires one solid, plus a volume in (0, V(part)) for inward shells.
- **Done-when.**
  1. `robust_shell.rs`, where every volume is checked against Steiner closed forms:
     - `filleted_box.step` at t 0.5, 1 and 2 mm (through `robust::shell` and
       `HardenedKernel::shell`): rel. error 4.2e-14, 4.4e-14 and 2.4e-14. All are valid
       (BRepCheck), one solid, and every edge bounded by two face uses.
     - A modelled 30 × 20 × 15 box with every edge rounded, r 1 / 2 / 5, t ∈ {r/2, r, 1.5 r}
       (r 5: 1, 5, 6), both joins: worst rel. error 8.3e-16.
     - Outward t 1 and 3, hollow t ±1 and −3, and a tube (top and bottom removed) also pass.
     - The raw kernel still fails `filleted_box.step`. The test asserts that, so the cavity can
       be dropped when OCCT catches up.
     - Face counts: 54 for t < r, 30 for t = r (the opening's sweep meets the eroded blends'
       edges, so no rim face), 31 for t > r.
  2. Shell corpus (`tests/golden/kernel/shell/handmade/`, 26 cases from `gen_shell_corpus`,
     every one with an exact volume oracle at rel. 1e-6):
     - `shell_filleted` (24 parts) hardened 24 / 24 (100 %), raw `MakeThickSolid` 3 / 24 with
       10 invalid `Ok`;
     - all 26: hardened 26 / 26 with 0 invalid `Ok`, raw 5 / 26;
     - `golden_shell_corpus` gates ≥ 90 % and the baseline (`shell-baseline.toml`).
  3. Zero regressions:
     - full fillet corpus: raw 183 / 191, hardened 189 / 191 (unchanged);
     - full loft corpus: builder 160 / 162 (unchanged), no baseline id lost;
     - shell baseline as written.
  4. Timings and jobs:
     - Per part (harness, hardened, debug-optimized, 2 workers): p50 54 ms, p95 86 ms;
       tangent-opening p95 229 ms; the sharp-box direct path takes 3.8 ms.
     - In `robust_shell.rs`: cavity 40–73 ms, tube 163 ms, direct hollow 20–39 ms.
     - Feature level: `solid.shell` recompute of the imported `filleted_box.step` takes 104 ms
       (`kh22_the_imported_filleted_box_step_shells`, which also covers the fallback warning;
       `kh22_a_fully_filleted_box_shells_with_the_blends_kept` covers a modelled r 2 box).
       The S04 release bench `budget/sol-shell-preview` was not re-measured; on the direct path
       the chain adds only its gate.     - `solid.shell` runs the chain inside its compute job (`with_job`: progress and cancel,
       previews with the interactive policy and no BRepCheck). Cancellation is tested
       (`shell_honours_cancellation`).
- **Deviations.**
  - (a) The `amg-features` integration and the "no chain" assertion of
    `dw2_shelling_a_filleted_box_with_tangent_chain_removes_the_fillet_ring`, which now
    expects the valid shell. Both were decided by the coordinator (option A): the old assertion
    recorded an OCCT limit.
  - (b) The tangent chain falls back to the picked faces, with a warning, when it would split
    the body's other faces.
  - (c) Outward collapses (concave blends thinner than the wall) are not defeatured, which keeps
    S04 SOL-06 Done-when 3, an accepted spec. The result would be exact, but SOL-06 requires
    the failure.
  - (d) `POLICY_VERSION` 6 → 7 (`tests/robust.rs` pins it; updated as at every bump), the shim
    behaviour change and `HardenedKernel::shell` routing; see Interface changes. The fillet and
    loft baselines keep their `policy-6` / `policy-5` stamps: their results do not change.
  - (e) The corpus is handmade (no owner shell cases yet); `$AMG_TESTDATA_DIR/kernel/shell/`
    is read when present.
  - (f) `cargo fmt --all --check` still fails here with os error 206; per-package fmt passes.
- **Leftovers.**
  - Per-face thicknesses (`ShellOpts::per_face`) stay direct-only (out of the cavity's
    scope).
  - Curved removed faces are swept by `thicken` but no corpus case covers them yet (the puck
    removes a planar cap).
  - Outward concave collapse could be offered behind a SOL-06 spec change.
  - Owner shell parts for the corpus (QUESTIONS, if wanted).

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S02 (B-rep kernel).** KH-01 → BREP-12 and KH-05 → BREP-15 are in the WP table. S02
  covers R3, R5, R7, R8 and `max_tolerance`; S20 records R1–R13 as covered. Failure capture stays
  in S20 (S02 removed its own hook). KH-07/KH-08 add `impl From<&amg_nurbs::…> for
  amg_brep::geom::BSplineSurfaceData` inside `amg-brep`. On OCCT 8.0.0, text `.brep` reads take
  the global lock (fine for replay; QUESTIONS #27). Open S20 requests R14–R17 are recorded under
  S02 Interface changes.

### 2026-11-17: KH-01 -> lane E (`amg-cli`)
- Request: `amg-cli kernel replay|promote` as thin wrappers over `amg_brep::capture::{replay,
  replay_in_child, promote, FailureRecorder::recover_pending}`. Until then the `amg-brep`
  example `kernel-replay` provides the same commands. No code in lane E was changed.

### 2026-11-28: KH-17 -> S02 (`amg-brep` shared API, lane A) and `amg-jobs`
- `KernelWarning::Strategy { name: &'static str, detail: String }` added (R17, additive; no
  exhaustive match on `KernelWarning` exists outside `amg-brep`). Recorded in S02's Interface
  changes.
- `POLICY_VERSION` now lives in `amg_brep::robust` (value 1); `amg_brep::POLICY_VERSION` is a
  re-export, so `kernel_version()` reads `…;policy-1` and S01 caches salted with it are
  invalidated once.
- Proposed for `amg-jobs` (not changed): `JobCtx::with_child_token(&self) -> (JobCtx,
  CancelToken)`, a context that keeps the job's progress range but can be cancelled on its own,
  so robust attempts can report progress inside OCCT ops.

### 2026-11-28: KH-20 -> S02 (`amg-brep` shared API, lane A)
- `KernelConfig::fast_paths: bool` is additive (default on; `ENV_FAST_PATHS` =
  `AMG_KERNEL_FAST_PATHS` turns it off). Every in-tree `KernelConfig { .. }` literal uses `..`
  defaults.
- Also new: `#[doc(hidden)] OcctKernel::unify_candidates`, the crate-private
  `Shape::has_inverted_solid`, and caches of `max_tolerance` and of the inverted test on
  `Shape`.
- Shim (`amg-occt-sys`): `OcUnifyParams::fast`, `unify_candidates` (R),
  `shape_has_inverted_solid` (R) and `occt_profile.hxx` (the env-gated tracer).
- Results are byte-identical, so `kernel_version()` and `POLICY_VERSION` stay as they are.
  Recorded in S02.

### 2026-11-28: KH-02 -> lane E (`amg-cli`) and S02 (`amg-brep` shared crate, lane A)
- `amg-cli` (lane E, minimal and additive): a `kernel harness` subcommand plus the hidden
  `kernel harness-worker` (`src/kernel.rs`), a dependency on `amg-brep` (the layering allow-list
  already permits it) and an `occt` feature forwarding to `amg-brep/occt`, as `amg-io` has.
  `main` now returns `ExitCode`; `info` is unchanged. Lane E may restyle the subcommand; it
  must stay a thin wrapper over `amg_brep::robust::corpus::harness`. `kernel replay|promote`
  (KH-01) are still not wired.
- `amg-brep`: `toml` is now a normal dependency (case and baseline files); the crate-private
  `capture::time_rfc3339_now` was added for report timestamps. `robust::corpus` paths of KH-17
  are unchanged (re-exports). No `BrepKernel` or `KernelOp` change.

### 2026-11-28: KH-16 -> S02 (`amg-brep` and `amg-occt-sys`, shared crates, lane A)
- `amg-brep`, additive:
  - the public module `nurbs_conv`, with the Interfaces functions, the `From`/`TryFrom`
    impls and the `oracle` submodule;
  - `backend/occt/nurbs.rs` and the `nurbs` stub in `backend/none.rs`;
  - `backend/occt/build.rs`'s `oc_curve` and `oc_surface` widened from private to
    `pub(super)`.

  No `BrepKernel` method, `KernelOp` or `Shape` API changed, so the wrappers
  (`RecordingKernel`, `HardenedKernel`) are untouched.
- `amg-occt-sys`, additive:
  - new `cpp/occt_nurbs.cpp` (R14): the B-spline round trips and `SetNotPeriodic`,
    `bspline_*_d2`, `wire_edge_order` and `gordon_surface`, all category R;
  - the bridge struct `OcGordon`.

  `GeomFill_Gordon` is in TKGeomAlgo, which is already linked. `SHIM_VERSION` stays 4.
- `amg-nurbs` (S20's own crate): `KnotVector::reversed` now maps every copy of an end knot
  exactly (bug fix, see the KH-16 log).
- No new dependency; `THIRD_PARTY.md` unchanged. Recorded in S02's Interface changes.

### 2026-11-28: KH-03 -> S02 (`amg-brep` shared crate, lane A) and S04 (SOL-20)
- `amg-brep` (additive): `robust::fillet` is public; `HardenedKernel::fillet` routes through it
  (every other trait method still forwards); `capture::FailureClass::tagged` and the tag read in
  `FailureClass::of`; harness `CaseRecord::offending`. No `BrepKernel`, `KernelOp` or
  `KernelError` change.
- `POLICY_VERSION` 3 (`kernel_version()` `…;policy-3`).
- Request to S02: the fillet history records a neighbour edge trimmed by a blend only through
  `Generated` faces; recording its trimmed image as `Modified` would let sequential strategies
  and naming follow it (KH-03 works around it for straight edges).
- S04: `FilletDiagnosis` / `FilletFailure` are ready for SOL-20; `amg-features` was not touched.


### 2026-11-28: S04 SOL-20 -> S20 (requests; `amg-brep` not changed)
- SOL-20 uses `robust::fillet::{fillet, max_radius}`, `FilletFailure::smallest_max_radius`,
  `RetryPolicy::{interactive, recompute}` and `RobustCtx` as published. Nothing was missing
  for fillets.
- Request, additive: `robust::chamfer::chamfer` with the same chain, gate and diagnosis shape.
  Until then `solid.chamfer` stays on raw BREP-06.
- Request, additive: an optional whole-op deadline in `RetryPolicy` (for example
  `op_deadline: Option<Duration>`, `#[serde(default)]`), so a preview can be bounded without a
  caller-side watchdog. SOL-20 cancels a child token itself in the meantime.

### 2026-11-29: S18 SCR-08 -> S20 (requests, lane A; `amg-brep` not changed)
`amg-cli kernel replay|promote|harness` now exist over the published `capture` and
`robust::corpus` APIs, which answers the KH-01 and KH-02 requests above (except
`FailureRecorder::recover_pending`, which SCR-08 does not ask for).
- **Removal of the examples.** The `amg-brep` examples `kernel-replay` and `kernel-harness` were
  to ship until the CLI existed. They are **kept** for now (coordinator, 2026-11-29). Request:
  lane A removes them (files, `[[example]]` entries, the mentions in `harness.rs`'s baseline
  header and `kernel-metrics.md`) once `kernel` covers what only they offer: replay `list` and
  `recover`; harness `list` and `show`. Removal also means dropping `amg-cli`'s
  `kernel-harness-reference` example target (it builds `examples/kernel-harness.rs`) and
  replacing the report comparison in `amg-cli/tests/kernel.rs`.
- Request, additive: `run_isolated` with a progress callback and a cancel flag. Today the CLI
  reports only the start and end of a run, and on Ctrl+C it abandons the run and exits.
- Request, additive: a way to promote from a `ReplayReport` (for example one of
  `replay_in_child`). `promote` replays in the calling process, so promoting a dump that still
  crashes the kernel ends `amg-cli kernel promote` with the crash.
- Request, additive: a timeout for `replay_in_child`. A dump that hangs blocks
  `kernel replay` until Ctrl+C.
- Test sharing: `amg-cli/tests/kh01/dumps.rs` copies the 19 failing calls of KH-01's
  `fail_every_op` (private in `amg-brep/tests/capture.rs`) and includes
  `tests/common/fault.rs` by path. Moving the calls into `tests/common/` would remove the copy.

### 2026-11-29: KH-05 -> S02 (`amg-brep` shared crate, lane A) and S04 (test only)
- `amg-brep` (additive): new public `robust::corpus::loft`; `CaseInput::Loft`,
  `Case::loft_synthetic`, `CorpusSource::loft`, `loft_corpus_dir`; `Prepared::{spine, rails}`;
  `Strategy::{PipeShell, LOFT, EVERY}` (`Strategy::ALL` unchanged); `CaseRecord::{section_dev,
  rail_dev, g1_max, loft_failure, loft_stage}` and `Aggregate::loft_failures` (serde defaults,
  omitted when absent, so KH-02/KH-03 reports and the fillet baseline are unchanged);
  `Baseline::to_toml_with`; crate-private `fillet::star_polygon`. The harness judges loft and
  pipe results with `mass_props` and the loft checks; fillet judging is untouched. No
  `BrepKernel`, `KernelOp` or `KernelError` change; no new dependency.
- `CaseInput` is an exhaustive enum, so the new variant needed a one-line arm in two test
  matches: `crates/amg-brep/tests/robust_fillet.rs` (lane A) and
  `crates/amg-features/tests/solid_fillet_sol20.rs` (S04, SOL-20):
  `CaseInput::Fillet(_) | CaseInput::Loft(_) => true`. No behaviour change.
- `amg-cli kernel harness` (lane E) is unchanged; it reaches the loft corpus with
  `--corpus tests/golden/kernel/loft/handmade --seeds tests/golden/kernel/loft/seeds.toml
  --strategy pipe_shell` (or `raw`). A `--loft` shortcut like the example's is up to lane E.

### 2026-11-29: KH-04 -> S02 (`amg-brep` shared crate, lane A) and S04 (SOL-20, behaviour)
- `amg-brep` (additive): `robust::fillet::{analytic_scope, chain_only}`; the private
  `robust::analytic`. No `BrepKernel`, `KernelOp`, `KernelError` or `amg-occt-sys` change.
- 2026-11-29 follow-up (QUESTIONS #105): `POLICY_VERSION` 5; the fast path runs only after a
  failed or refused direct attempt, so every fillet `MakeFillet` already does is KH-03's again
  (`accepted: Direct`); fast-path acceptances now carry the fallback warning. New
  `robust::fillet::analytic_only` (additive). The `Slow` boolean delay in SOL-20's `wrap.rs`
  below stays (harmless, and still needed when an injected slow direct attempt fails). The
  TNP-25 change below is **reverted**: with `MakeFillet` building that fillet again, DOC-13
  measures `naive_index_breaks: true`, as DOC-06 does.
- `POLICY_VERSION` 4 (`kernel_version()` `…;policy-4`): `HardenedKernel::fillet` and
  `robust::fillet::fillet` now return fast-path results for in-scope edge sets (exact cylinder and
  torus blends built by booleans; history `Generated` from the edge with `FilletBlend` roles, as
  `MakeFillet`'s). `report.accepted` is `AnalyticFastPath` for them, with no warning.
- S04 SOL-20 calls `robust::fillet::fillet` and sees the new results; `amg-features` was not
  touched.
- Test-only changes outside lane A, both minimal and needed because fast-path results differ
  from `MakeFillet`'s in how they are built and indexed:
  - `crates/amg-features/tests/solid_fillet_sol20/wrap.rs` (S04): the injected `Slow` strategy
    now also delays `boolean` (and fails it when not forwarding). The fast path builds fillets
    from booleans, so without this the three Done-when-3 deadline tests got a fast result instead
    of a slow strategy.
  - `tests/golden/tnp/cases/TNP-25.json` (DOC-13): `naive_index_breaks` is now `false` (measured
    on the S04 features with KH-04; the naming outcome is unchanged and exact), and
    `naive_index_breaks_doc06: true` keeps amg-doc's own measurement, as the README's TNP-02
    convention does.
- Observed once under full-suite load, then not on reruns: `dw3_a_hanging_strategy…` and
  `dw3_only_the_preview…` lost the "took longer" message. SOL-20 arms its preview watchdog
  (2 s, its own thread) before the fast path's 2 s attempt deadline; when the attempt watchdog
  wakes first, the fast path returns `Timeout` while `Deadline::fired` is still false. Suggested
  S04 fix (not applied): in preview, treat a `Timeout` failure as the preview deadline
  (`timed_out = fired || f.class == FailureClass::Timeout`).

### 2026-11-30: KH-06 -> S02 (`amg-brep` shared crate, lane A)
- `amg-brep` (additive):
  - new public `robust::loft` (types, `prepare`, `prepare_sections`, `PrepareOpts`,
    constants);
  - `FailureClass::tagged` also recognises `SectionPreprocess` (no OCCT message starts with
    it);
  - `Strategy::Prepared`, with `Strategy::LOFT` now `[Raw, PipeShell, Prepared]` (array length
    3) and `EVERY` of length 4;
  - `CaseRecord::prepare_millis` (serde default, omitted when absent);
  - `corpus::loft::to_prepared`;
  - `label_record` and `observed_stage` changes, which only affect `prepared` and
    `SectionPreprocess` records.

  No `BrepKernel`, `KernelOp`, `KernelError` or `amg-occt-sys` change; no new dependency.
  `Strategy::ALL`, the fillet corpus and the raw and pipe_shell baselines are unchanged.
- `amg-cli kernel harness` (lane E) needs no change: `--strategy prepared` resolves through
  `Strategy::from_name`, and `all` stays `Strategy::ALL`.

### 2026-11-30: KH-08 -> S02 (`amg-brep` shared crate, lane A)
- `amg-brep` (additive): `robust::loft::{build, FaceField, DraftField, LoftSpecRecord,
  SectionRecord, EndSpecRecord, GuideRecord, VParamsRecord, mesh_self_interference,
  mesh_self_interference_at}`; `FailureClass::tagged` also recognises `SurfaceConstruction` and
  `SewingFailed`; corpus `Strategy::Builder` (`"builder"`, in `LOFT` (now 4) and `EVERY` (now
  5)), `CaseRecord::{engine, build_section_error}` (serde default, omitted when absent),
  `corpus::loft::loft_spec`; `label_record` treats `builder` like `prepared`. No `BrepKernel`,
  `KernelOp`, `KernelError` or `amg-occt-sys` change, no new dependency.
- `amg-cli kernel harness` (lane E) needs no change: `--strategy builder` resolves through
  `Strategy::from_name`.

### 2026-11-30: KH-18 -> S02 (`amg-brep` shared crate, lane A)
- `amg-brep` (additive): `robust::loft::{build_with, centerline_skin_sections, RAIL_NET_TOL}`,
  `LoftError::Guide { index, error }` (`LoftError` is `#[non_exhaustive]`; class
  `SectionPreprocess`, no section). `build` now takes rails and centerlines in the own engine
  and adds `StrategyId::LoftOcctGordon` (already in the enum) as a rails-only last engine;
  `LoftOutput.engine` can be `LoftEngine::OcctGordon`. No `BrepKernel`, `KernelOp`,
  `KernelError`, corpus API or `amg-occt-sys` change, no new dependency; `POLICY_VERSION` stays
  5 (`HardenedKernel` does not route lofts).
- `tests/golden/kernel/loft-baseline.toml`: `[strategy.builder]` gained the 11 rail case ids.

### 2026-11-30: SOL-11 (S04, lane A) -> `amg-brep` corpus harness
- `robust::corpus::harness::{run_loft_with, LoftRun}` (additive): runs a loft case through a
  caller's loft (S04 drives `solid.loft` with it) and judges the result exactly like the
  `builder` strategy (same `judge`, the own-engine tessellation cross-check, labels); the
  record's strategy is `Builder`. In process. No existing function, record field or baseline
  changed.

### 2026-12-02: KH-19 (no other lane's code)
- Additive, inside `amg_brep::robust` (S20's own module): `robust::corner` and
  `fillet::analytic_only_with` (Interfaces); `POLICY_VERSION` 5 → 6, so `kernel_version()` reads
  `…;policy-6` and S01 caches salted with it are invalidated once. `OpRole::CornerPatch` and
  `StrategyId::CornerPatch` already existed. No `amg-occt-sys` change (R14's `plate.cpp` not
  needed).

### 2026-12-02: KH-22 -> S02 (`amg-brep`, `amg-occt-sys`, shared crates, lane A) and S04 (SOL-06, behaviour)
- `amg-occt-sys` (behaviour, `occt_offset.cpp`): `MakeOffsetShape` returns the closed offset of
  a solid whose edges are all tangent (a fully filleted box) as a closed shell without a solid.
  The shim now makes such a shell a solid (`ShapeFix_Solid::SolidFromShell`, only when the input
  is one solid, the result has no solid, and its only shell is closed). `BrepKernel::offset` on
  such parts now returns `Ok` (a valid solid, Steiner volume to 1e-12) where it returned
  `LocalOpFailed("the result has no solid")`. No signature change.
- `amg-brep` (additive): `robust::shell` (Interfaces), `StrategyId::ShellCavity`,
  `RobustError::into_kernel_error`. `HardenedKernel::shell` now runs `robust::shell::shell`
  (it forwarded before). `POLICY_VERSION` 6 → 7, so `kernel_version()` reads `…;policy-7` and
  S01 caches salted with it are invalidated once. No `BrepKernel`, `KernelOp` or `KernelError`
  change. Corpus: `CorpusSource::shell()`, `shell_corpus_dir()`, and the harness `--shell` flag.
- S04 SOL-06 (`amg-features::solid::shell`, lane A; cross-lane per the coordinator, kept
  minimal): `solid.shell` calls `robust::shell::shell` in the compute's job (`with_job`;
  `fillet_policy(mode)`: `recompute()` for full computes, `interactive()` without BRepCheck for
  previews). Results change only where `MakeThickSolid` failed or returned the body unchanged.
  - A removed face tangent to blends that stay (tangent chain off) now opens, with the blends
    kept. The "Tangent chain" error stays for chain failures, and the one test assertion that
    recorded the old OCCT limit (`dw2_…fillet_ring`, "no chain" half) now expects the valid shell.
  - Tangent chain fallback: when the chain's faces would leave the body's other faces in pieces
    (fully filleted parts), only the picked faces are removed, with a warning.
  - Kept as specified: an outward wall thicker than a concave fillet still fails with the fillet
    highlighted (SOL-06 Done-when 3). The cavity defeatures collapsing blends of inward shells
    only.

### 2026-12-03: SOL-21 (S04, lane A) -> S20 `amg_brep::robust` (additive)
- `robust::corner::{Setbacks, CornerLimits}` and `robust::fillet::{setback, setback_corners}`
  (Interfaces). Inside: `analytic::plan` delegates to a new crate-private `plan_with(…,
  &Setbacks)`; `corner_vertex` takes the asked setback (`None` = KH-19's rule, unchanged; a
  given one applies to all three blends and may not be below the automatic one); the private
  `fast_path` takes the setbacks (`fillet` and `analytic_only_with` pass the default, so their
  results are bit-identical); `analytic::corner_limits` reads the plan's corners.
- Behaviour change (all callers, previews only): `corner::finish` takes `check: bool` and
  `Plan` a `check_patches` flag, set from the gate's `brepcheck`. With BRepCheck off (the
  interactive/preview policy, §6) the corner patch's G1 measurement (`continuity` at 50
  samples) is skipped, as BRepCheck is: it was ~0.9 s of the 2.2 s an 8-corner cube took, which
  missed the 2 s preview deadline. The committed compute (recompute policy) checks as before;
  the patch geometry is the same either way.
- `setback` widens the gate's volume bounds by `2·sb³` per corner (the setback corner changes
  the volume only inside the box its setbacks span): with large setbacks the patch legitimately
  removes more than the rolling-ball bounds allow (cube r 2, setback 9 mm: 7920.46 mm³ against
  a lower bound of 7922.74).
- No change of `POLICY_VERSION`, default chains, `BrepKernel`, `KernelOp` or `KernelError`.
  No `amg-occt-sys` change; no other lane's code (IO-07's `amg-brep::io` untouched).
