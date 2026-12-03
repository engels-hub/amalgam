# S05 — Construction geometry & inspection

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 (measure, section, properties, construction) / P1 (interference, surface analyses) |
| **Crates** | `amg-features::inspect` (new module: measurement math, sections, properties, analysis fields), `amg-features::construct` (construction features + math), `amg-ui::inspect` (tools, panels, overlays), `amg-ui::construct` (proposed; fallback `amg-ui::inspect::construct`) |
| **Lane** | A |
| **Depends on** | S00 (FND-03 geometry + `intersect`, FND-04 jobs, FND-10 units/formatting); S01 (DOC-02/03/05 features, commands, `ExtRecord`; DOC-06 naming for Phase 2 refs); S07 (MESH-02 analysis, MESH-03 BVH/queries, MESH-09 `section`, MESH-16 mesh bodies in `Evaluated`, MESH-05 for interference); S02 (BREP-02/08/09 for B-rep measure/properties/construction, Phase 2); S03 (SK-01 sketch geometry as construction input); S10 (RND-04 picking, RND-06 section planes, RND-07 overlays, RND-08 scalar overlays); S11 (UI-02/03/04/07/10, UI-05 for Phase 2 construct dialogs); S17 (MAT-01 density) |
| **Parity** | Construction & inspection section |

## Summary
Construction planes, axes and points are timeline features. The inspection tools are:
- measure;
- section analysis;
- physical properties and centre of mass;
- interference;
- surface analyses: zebra, curvature map and comb, draft, isocurves, minimum radius,
  accessibility.

Phase 1 (Mesh MVP) ships **measure, section analysis and physical properties on mesh bodies
only**, with no OCCT dependency. B-rep entities, construction geometry and sketch entities join
the same tools in Phase 2. Algorithms, sign conventions and tolerances are in the design note
[`docs/notes/inspection-geometry.md`](../notes/inspection-geometry.md). Overhang analysis lives
in S16 and reuses the RND-08 overlay path and, optionally, `inspect::fields::draft_angle`.

## Scope
**In:**
- `amg-features::inspect`:
  - `measure`: operands, per-entity properties, minimum distance, angles, centres;
  - smart selection: planar region growth, feature-edge chains;
  - circle and plane fits;
  - result formatting;
  - `props`: mass properties of closed meshes, B-rep via S02 later;
  - `section`: section caps, multi-plane clipping, section stats;
  - `fields`: draft, accessibility, discrete curvature;
  - `interfere`: interference;
  - `doc`: the `SectionAnalysis` extension record and resolution helpers.
- `amg-features::construct`:
  - `ConstructPlane` / `ConstructAxis` / `ConstructPoint` features, with all Fusion variants;
  - `RefGeom` and the pure construction math;
  - `EntityRef` → `RefGeom` resolution;
  - display sizing.
- `amg-ui::inspect`:
  - the Measure tool, Section Analysis tool, Physical Properties panel, Interference dialog and
    analysis overlays (draft, curvature, zebra, accessibility, minimum radius, comb);
  - the browser "Analysis" folder entries for section analyses;
  - display of the centre of mass.
- `amg-ui::construct`: Construct menu commands and the construction-specific preview. Dialogs
  come from UI-05 schemas.

**Out:**
- Picking, clip-plane rendering, overlay rendering and colormaps → S10 (RND-04/06/07/08).
  This spec defines the data it hands over.
- Tool state machine, selection, browser tree, dialog framework → S11.
- Mesh queries and section polylines → S07. B-rep queries → S02.
- Overhang / support analysis → S16. Wall thickness → S07 MESH-11.
- Python and CLI wrappers → S18 (request in the report).
- Material densities → S17.

## Design

### 1. Code placement and layering
- **Measurement math belongs to `amg-features::inspect`.** It is lane A, and the
  `amg-features::inspect` module is proposed for the lane-A row of the roadmap.
  - It needs `amg-mesh` now and `amg-brep` later. A domain crate cannot depend on another
    domain crate, but `amg-features` may depend on all of them.
  - All functions are plain functions over `amg-core` / `amg-mesh` / `amg-brep` types, with no
    `amg-doc` types except in `inspect::doc`. They are unit-testable without a document, the
    same pattern as `amg-features::mesh::{shell, wrap}` in S07.
  - `amg-script` and `amg-cli` reach them through `amg-features`.
  - `amg-ui::am` (S16) may call `inspect::fields`.
- `amg-ui::inspect` only does these things:
  - collects picks;
  - builds `Operand`s from `Evaluated`;
  - spawns jobs;
  - formats results;
  - feeds S10 plain buffers.

  `amg-render` never sees `amg-mesh` or `amg-doc` types.
- Nothing in S05 runs geometry on the UI thread except operations proven < 0.1 ms
  (`measure::estimated_cost` returns `Inline`): point–point, a single triangle or edge, and
  circle-through-3-points. Everything else is an `Interactive` job (FND-04) that a newer
  selection supersedes (cancel + respawn).

### 2. Measure (INS-01 core, INS-08 tool, INS-07 B-rep/construction/sketch)
- **Operands** (Phase 1):
  - a free world point;
  - mesh elements: `Body`, `FaceGroup`, `Faces` (a picked triangle or a smart planar region),
    `Edge` (triangle edge), `Polyline` (boundary loop or feature-edge chain), `Vertex`,
    `SurfacePoint`.

  Each mesh operand carries a cheap-clone `MeshBody` and a **rigid** `to_world` (non-rigid →
  error).
- **Per-entity results:**

  | Element | Results |
  |---|---|
  | point / vertex | position |
  | edge / polyline | length, centroid, direction (if straight), circle (if a fit is accepted) |
  | faces / group | area, centroid, best-fit plane (if planar), face count |
  | body | area, volume (if watertight), world AABB, face count |
- **Pair results:**
  - minimum distance with witness points and features, Δ = b − a, `intersecting` and
    `contained` flags;
  - angle (line–line, plane–plane, line–plane, conventions in note §2.5) with its supplement;
  - centre-to-centre distance.
- **Smart selection, mesh-specific and key for STL parts:**
  - Clicking a triangle grows a coplanar region (0.5°, 1e-3 mm). Alt-click picks a single
    triangle.
  - Clicking a triangle edge on a feature edge grows the feature chain (30°). A closed chain
    gets a circle fit, so hole diameters on STLs measure in one click.
  - "3-point circle" mode: three snapped points give the circumcircle (centre, radius,
    diameter, normal).
- **Snapping** needs no BVH:
  1. RND-04 gives the picked face index and the world pick ray.
  2. The tool intersects the ray with that triangle (`intersect::ray_triangle`) in body-local
     f64.
  3. It snaps to a triangle vertex within `snap_px` pixels (default 8 px), else to an edge
     within 5 px, else keeps the surface point. Pixels convert to mm through RND-04's
     world-per-pixel at the hit depth.
- **UI (INS-08)** is a Fusion-style Measure dialog, hand-built on the lane-D framework like
  the S07 Phase 1 dialogs (QUESTIONS #22):
  - selection filter: Body / Face / Edge / Vertex / Point, plus the smart-selection toggle;
  - precision 0–6 decimals, default from `FormatSpec::for_unit`;
  - units, defaulting to the document's `UnitPrefs`;
  - Selection 1 and 2, Restart, and a results table with copy buttons.

  In the viewport, an RND-07 overlay draws a line between the witness points with a distance
  label, Δ components, an angle arc and the fitted circle. Measure is transient: no `Command`,
  nothing saved. Esc closes it. "Pin" keeps the overlay until the tool closes.
- **Formatting:**
  - `format_quantity` (S00) with the document display unit;
  - area and volume units follow the length unit (mm → mm²/mm³, in → in²/in³);
  - angles in degrees by default.

  Copy writes the displayed text.
- **Phase 2 (INS-07):** `Operand::Ref(ResolvedRef)` covers construction planes, axes and points,
  origin entities and sketch entities, through the CON-03 resolver. `Operand::Brep` covers
  faces, edges, vertices and bodies of solids.
  - B-rep–B-rep distance is exact via S02 `distance` (BRepExtrema), and length/area via S02
    mass properties.
  - Mixed mesh–B-rep tessellates the B-rep (BREP-08 fine preset) and sets
    `exactness = Tessellated { deflection }`, shown with "≈".
  - Analytic angles and radii come from `RefGeom` (a cylinder face gives radius/diameter; a
    circular edge gives a circle).

### 3. Section analysis (INS-02 core, INS-09 tool + browser, INS-11 solids)
- **Model.** A section analysis is **not a timeline feature**. It is an `ExtRecord` of kind
  `"inspect.section"`, v1, so it gets undo, save/load and `ExtChanged` events for free from S01.
  Each record holds:
  - `name`, `visible`;
  - `base`:
    - Phase 1: an origin plane, or a free plane taken from a picked planar region (stored by
      value; mesh STL faces have no persistent ids beyond group 0);
    - Phase 2: `Ref(EntityRef)` with the last resolved plane kept as a fallback, which shows a
      warning when used;
  - `offset` (mm), `tilt` (two rotations, rad), `flip`;
  - hatch style, cap colour;
  - scope: all visible bodies or a list of `BodyId`s.
- **Convention:** a plane removes the half-space its normal points into. All visible analyses
  combine (intersection of kept half-spaces), up to 6 planes (`MAX_SECTION_PLANES`, owner Q2).
- **Rendering split:**
  - The GPU clips every frame (RND-06 clip planes, so dragging stays at 60 fps).
  - Caps are geometric, computed by S05 as a job: `amg_mesh::section` polylines → oriented
    loops → `spade` CDT with `add_constraint_and_split` → non-zero winding classification
    (even–odd if the mesh is not oriented) → clipping by the other planes (note §3).
  - S05 hands RND-06 world-space cap triangles with plane-local uv in mm (world-anchored
    hatching) and outline polylines.
  - Until the cap job for the current plane position finishes, RND-06 shows its stencil cap if
    it has one, or the uncapped clip.
  - Geometric caps are exact, work for several planes and give **section statistics**: area,
    perimeter, loop counts and 2D extent. For AM, that is the layer cross-section area at a
    height.
- **Broken meshes:** open section curves are drawn as outlines without caps. The panel states
  "body is not closed: N open section curves".
- **UI (INS-09):**
  - Inspect ▸ Section Analysis: pick an origin plane or a planar region;
  - dialog with offset (expression input, slider, ± step), tilt X/Y, flip, hatch, cap colour,
    body scope;
  - OK adds the record (`Command::SetExt`, one undo entry); edits replace it;
  - browser "Analysis" folder: visibility eye, rename, edit, delete;
  - section stats panel.

  The on-canvas drag arrow comes later with UI-06 (Phase 2), added in INS-11.
- **Solids (INS-11, Phase 2):** caps come from the B-rep tessellation (BREP-08) through the same
  code. Bases can be construction planes and B-rep planar faces through CON-03.

### 4. Physical properties (INS-03 meshes, INS-10 solids + assemblies)
- **Closed meshes:** exact polyhedral mass properties (divergence theorem, Tonon / Eberly, note
  §4):
  - volume, area, mass, density used;
  - centre of mass;
  - inertia tensor about the CoM and about the world origin;
  - principal moments and axes.

  The result is deterministic, with compensated summation.
- **Density** comes from the body's material (`BodyProps.material` → S17 MAT-01). Without one,
  the design default material is used, marked "(default material)": PLA 1.24 g/cm³ is
  recommended (owner Q1).
- **Panel:** Inspect ▸ Properties, or a body context menu entry. A centre-of-mass glyph (RND-07)
  can be toggled per body.
- **INS-10** adds:
  - B-rep bodies via S02 `mass_props`;
  - per-component and per-occurrence totals (S06 transforms);
  - "Display component colours" (a per-component colour override through the lane-D scene
    API).

### 5. Interference (INS-04)
- Pairwise over the selected bodies and components, in world space:
  1. Broad phase: world AABBs.
  2. Mesh–mesh: BVH pair traversal with the exact triangle–triangle test (note §2.2) decides
     *touching* or *interfering*. The interference volume comes from Manifold intersection
     (MESH-05) when both bodies are watertight.
  3. Solid–solid: S02 `boolean(Common)` volume.
  4. Mixed: tessellate, and mark the result approximate.
- An "Include coincident faces" option (Fusion) treats contact with volume ≤ 1e-6 mm³ as
  touching.
- Results:
  - a table of pairs with volume;
  - highlighting;
  - "Create bodies" adds a `MeshCombineFeature` / S04 Combine (intersect, keep tools) per pair
    through normal commands, so it is undoable.

### 6. Surface analyses (INS-05, INS-06, INS-12)
- All analyses are per-vertex fields on the displayed tessellation, sent to RND-08 with a
  legend (note §5):
  - **INS-05:** draft (pull direction, ±θ classes), accessibility (direction, 0/1), discrete
    mesh curvature (mean, Gaussian, min, max).
  - **INS-06:** exact B-rep curvature map, curvature comb on edges and sketch curves (RND-07
    polylines), minimum radius (threshold flagging).
  - **INS-12:** zebra (RND-08 shader, normals only) and B-rep isocurves (S02 polylines, drawn as
    RND-07 lines).
- Analyses are view state: transient per session, listed in the "Analysis" folder while active.

### 7. Construction geometry (CON-01..04, Phase 2)
- **Features:** `construct.plane`, `construct.axis` and `construct.point` are S01 `Feature`s
  whose `compute` returns `FeatureOutput { construction: Some(ConstructionGeom::…) }`. Their
  `ConstructionId` equals the `FeatureId` (S01).
- **Inputs:**
  - `RefInput::Origin(OriginEntity)`: the context component's origin point, axes and planes.
    These need no feature.
  - `RefInput::Ref(EntityRef)`: B-rep faces, edges and vertices, sketch curves and points,
    other construction geometry, and mesh face groups with a fitted primitive (MESH-24, Phase 3;
    planar groups work from Phase 2 by plane fit).
- **All variants** (Fusion's Construct menu; exact conventions in note §6):
  - **Planes:** offset, at angle, tangent, midplane, through two edges, through three points,
    tangent to face at point, along path.
  - **Axes:** through cylinder/cone/torus, perpendicular at point, through two planes, through
    two points, through edge, perpendicular to face at point.
  - **Points:** at vertex, through two edges, through three planes, at centre of
    circle/sphere/torus, at edge and plane, along path.
- **Two layers:**
  - `construct::math`: pure functions over `RefGeom`, tested without OCCT.
  - `construct::resolve` (CON-03): `EntityRef` → `ResolvedRef { geom: RefGeom, context_plane }`
    through `RecomputeCtx::resolve` (S01) and S02 / S03 / S07 geometry queries.

  `resolve_plane_input` is also offered to S03 for sketch-plane resolution.
- **Health:** an unresolvable or degenerate input is a feature `Error` with a
  `Diagnostic { entities }`, so the timeline shows which reference broke. A fingerprint-only
  match (`MatchQuality::FingerprintOnly`) is a `Warning`.
- **Display:** planes are squares, axes are segments and points are markers. Sizing rules are
  in note §6 (pure `display_extent`). They are drawn by the lane-D scene adapter through RND-07
  with pick ids. Construction geometry is selectable as measure operands and section bases.

### 8. Determinism and tolerances
- Every result is bit-identical across rayon thread counts (ordered reductions; best-first
  traversals tie-broken by primitive ids, note §2.2).
- Defaults:
  - mesh queries: `Tolerance::mesh()` (1e-5 mm);
  - construction math: the design `Tolerance` (1e-6 mm, 1e-9 rad);
  - `planar_tolerance` 1e-3 mm, `circle_tolerance` 0.01 mm;
  - smart region 0.5°, feature edges 30°.

  All of these are in `MeasureOpts`.

## Interfaces
Types from S00: `Point3, Vec3, Point2, Dir3, Plane, Line3, Segment3, Ray3, Transform, Aabb3,
Aabb2, Tolerance, Length, Area, Volume, Angle, Mass, Quantity, Unit, LengthUnit, FormatSpec,
Diagnostic`. From S07: `MeshBody, IndexedMesh, MeshSpatial, Bvh, FaceId, FaceGroupId,
Polyline3, Rgba8`. From S01: `EntityRef, BodyId, ComponentId, Expr, Feature, RecomputeCtx,
ExtRecord, ConstructionGeom`.

```rust
// ════════════════ amg_features::inspect (lane A) ════════════════
pub mod inspect {
use std::sync::Arc;
use amg_core::*;
use amg_jobs::JobCtx;
use amg_mesh::{FaceGroupId, FaceId, IndexedMesh, MeshBody, Polyline3};

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum InspectError {
    #[error(transparent)] Mesh(#[from] amg_mesh::MeshError),
    #[error("measuring {what} between {a} and {b} is not supported")]
    Unsupported { what: &'static str, a: &'static str, b: &'static str },
    #[error("element {0} does not exist in this body")] BadElement(String),
    #[error("{0} needs a closed, oriented body")] NotWatertight(&'static str),
    #[error("transform is not rigid; measurements need rigid occurrence transforms")] NonRigidTransform,
    #[error("degenerate geometry: {0}")] Degenerate(&'static str),
    #[error("too many section planes ({0} > 6)")] TooManyPlanes(usize),
    #[error("B-rep query failed: {0}")] Brep(String),          // INS-07/10 (from amg_brep::KernelError)
    #[error("reference does not resolve: {0}")] Resolve(String),// INS-07 (from CON-03)
    #[error("operation cancelled")] Cancelled,
}
impl Diagnostic for InspectError { /* hints: NotWatertight → "Repair the mesh first (Mesh ▸ Repair)" */ }
impl From<amg_core::Cancelled> for InspectError { fn from(_: amg_core::Cancelled) -> Self { InspectError::Cancelled } }

// ─────────── measure (INS-01; INS-07 extends Operand) ───────────
pub mod measure {
    use super::*;

    /// Sub-element of a mesh body; indices are body-local.
    #[derive(Clone, Debug, PartialEq)]
    pub enum MeshElement {
        Body,
        FaceGroup(FaceGroupId),
        /// Sorted, deduplicated. One picked triangle, or a smart planar region.
        Faces(Arc<[FaceId]>),
        /// A triangle edge given by its two vertex indices.
        Edge { a: u32, b: u32 },
        /// Vertex chain: a boundary loop (`AnalysisReport::boundary_loops`) or a feature-edge chain.
        Polyline { verts: Arc<[u32]>, closed: bool },
        Vertex(u32),
        SurfacePoint { face: FaceId, bary: [f64; 3] },
    }

    #[derive(Clone)]
    pub struct MeshOperand { pub body: MeshBody, pub to_world: Transform /* rigid */, pub element: MeshElement }

    #[derive(Clone)]
    #[non_exhaustive]
    pub enum Operand {
        Point(Point3),
        Mesh(MeshOperand),
        /// INS-07: construction / origin / sketch / analytic B-rep geometry (CON-03).
        Ref(crate::construct::ResolvedRef),
        /// INS-07: exact B-rep sub-shape.
        Brep(BrepOperand),
    }
    /// INS-07. `sub == None` means the whole shape.
    #[derive(Clone)]
    pub struct BrepOperand { pub shape: amg_brep::Shape, pub sub: Option<amg_brep::SubShape /* S02 request */>, pub to_world: Transform }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct MeasureOpts {
        pub tol: Tolerance,              // Tolerance::mesh()
        pub planar_tolerance: f64,       // mm, 1e-3
        pub circle_tolerance: f64,       // mm RMS, 1e-2
    }
    impl Default for MeasureOpts { fn default() -> Self; }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum OperandKind { Point, Vertex, SurfacePoint, Edge, Polyline, Faces, FaceGroup, Body, Construction, Sketch, BrepFace, BrepEdge, BrepVertex, BrepBody }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Circle3 { pub center: Point3, pub normal: Dir3, pub radius: f64 }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct CircleFit { pub circle: Circle3, pub rms: f64, pub max_residual: f64 }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct PlaneFit { pub plane: Plane, pub max_deviation: f64 }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum Exactness { Exact, Tessellated { deflection: f64 } }

    /// Single-entity results (world space). `None` = not applicable to this element.
    #[derive(Clone, Debug, PartialEq)]
    pub struct EntityMeasure {
        pub kind: OperandKind,
        pub position: Option<Point3>,
        pub length: Option<Length>,
        pub area: Option<Area>,
        pub volume: Option<Volume>,
        pub centroid: Option<Point3>,
        pub plane: Option<PlaneFit>,
        pub direction: Option<Dir3>,     // straight edge / chain, directed first → last vertex
        pub circle: Option<CircleFit>,
        pub radius: Option<Length>,      // INS-07: cylinder / sphere face, circular edge
        pub bbox: Option<Aabb3>,
        pub face_count: Option<usize>,
        pub exactness: Exactness,
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum WitnessFeature { Point, Vertex(u32), Edge(u32, u32), Face(FaceId), Brep /* INS-07 */ }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Witness { pub point: Point3, pub feature: WitnessFeature }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct MinDistance {
        pub distance: Length,
        pub a: Witness,
        pub b: Witness,
        pub intersecting: bool,          // distance ≤ tol.linear
        pub contained: Option<bool>,     // Some(true): one watertight body lies inside the other
        pub exactness: Exactness,
    }
    impl MinDistance { pub fn delta(&self) -> Vec3 { self.b.point - self.a.point } }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum AngleKind { LineLine, PlanePlane, LinePlane }
    /// Ranges and conventions: docs/notes/inspection-geometry.md §2.5.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct AngleMeasure { pub kind: AngleKind, pub angle: Angle, pub supplement: Angle }

    #[derive(Clone, Debug, PartialEq)]
    pub struct PairMeasure { pub min_distance: MinDistance, pub angle: Option<AngleMeasure>, pub center_distance: Length }

    #[derive(Clone, Debug, PartialEq)]
    pub struct MeasureReport { pub first: EntityMeasure, pub second: Option<EntityMeasure>, pub pair: Option<PairMeasure> }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Cost { Inline, Job }
    /// `Inline` only for work proven < 0.1 ms (no BVH traversal, ≤ 64 primitives per operand).
    pub fn estimated_cost(a: &Operand, b: Option<&Operand>) -> Cost;

    pub fn measure_one(a: &Operand, opts: &MeasureOpts, ctx: &JobCtx) -> Result<EntityMeasure, InspectError>;
    pub fn measure(a: &Operand, b: Option<&Operand>, opts: &MeasureOpts, ctx: &JobCtx) -> Result<MeasureReport, InspectError>;
    pub fn min_distance(a: &Operand, b: &Operand, opts: &MeasureOpts, ctx: &JobCtx) -> Result<MinDistance, InspectError>;
    pub fn angle_between(a: &EntityMeasure, b: &EntityMeasure) -> Option<AngleMeasure>;

    // smart selection & fits (note §2.3–2.4)
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct RegionOpts { pub max_normal_angle: f64 /* 0.5° */, pub planar_tolerance: f64 /* 1e-3 */, pub stop_at_group_borders: bool, pub max_faces: usize }
    pub fn grow_planar_region(m: &IndexedMesh, seed: FaceId, opts: &RegionOpts, ctx: &JobCtx) -> Result<Arc<[FaceId]>, InspectError>;
    pub fn grow_feature_chain(m: &IndexedMesh, a: u32, b: u32, feature_angle: f64 /* 30° */, ctx: &JobCtx) -> Result<MeshElement /* Polyline */, InspectError>;
    pub fn fit_plane_faces(m: &IndexedMesh, faces: &[FaceId]) -> Option<PlaneFit>;          // None if normals cancel
    pub fn circle_through(a: Point3, b: Point3, c: Point3, tol: &Tolerance) -> Result<Circle3, InspectError>;
    pub fn fit_circle(points: &[Point3], opts: &MeasureOpts) -> Option<CircleFit>;           // ≥ 5 points

    // picking support (no BVH needed)
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct SnapOpts { pub vertex_radius: f64 /* mm at the hit */, pub edge_radius: f64 }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum Snapped { Vertex(u32), Edge { a: u32, b: u32, t: f64 }, Face { face: FaceId, bary: [f64; 3] } }
    /// `ray` in world space; `face` from the RND-04 ID buffer.
    pub fn snap_on_face(m: &IndexedMesh, to_world: &Transform, face: FaceId, ray: &Ray3, opts: &SnapOpts) -> Option<(Snapped, Point3)>;

    // display
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct DisplayPrefs { pub length: LengthUnit, pub angle: Unit /* Degree */, pub precision: u8 }
    pub fn area_unit(l: LengthUnit) -> Unit;     // mm→mm², cm→cm², m→m², in→in², ft→in² (no ft² unit)
    pub fn volume_unit(l: LengthUnit) -> Unit;
    #[derive(Clone, Debug, PartialEq)]
    pub struct MeasureRow { pub key: &'static str /* "distance", "dx", "angle", "area", … */, pub label: String, pub value: Quantity, pub text: String }
    /// Stable row order (tested): distance, dx, dy, dz, angle, center distance, then per-entity rows.
    pub fn report_rows(r: &MeasureReport, prefs: &DisplayPrefs) -> Vec<MeasureRow>;
}

// ─────────── section caps (INS-02) ───────────
pub mod section {
    use super::*;
    pub const MAX_SECTION_PLANES: usize = 6;
    /// Each plane removes the half-space its normal points into (signed_distance > 0).
    #[derive(Clone, Debug, PartialEq)]
    pub struct SectionPlanes(pub Vec<Plane>);   // world space, ≤ MAX_SECTION_PLANES
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum FillRule { Auto /* NonZero if the mesh is oriented, else EvenOdd */, NonZero, EvenOdd }
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct CapOpts { pub snap_tolerance: f64 /* Tolerance::mesh().linear */, pub fill_rule: FillRule }

    #[derive(Clone, Debug, PartialEq)]
    pub struct Cap {
        pub plane_index: u8,
        pub positions: Vec<Point3>,     // world
        pub uv: Vec<Point2>,            // plane-local mm (hatch anchoring)
        pub tris: Vec<[u32; 3]>,        // CCW seen from the removed side (+normal), i.e. facing the viewer
        pub outlines: Vec<Polyline3>,   // closed section curves after clipping by the other planes
        pub open: Vec<Polyline3>,       // open section curves (non-closed meshes); never capped
    }
    #[derive(Clone, Debug, PartialEq)]
    pub struct SectionStats { pub plane_index: u8, pub area: Area, pub perimeter: Length, pub loops: u32, pub open_loops: u32, pub extent: Aabb2 /* plane frame */ }
    #[derive(Clone, Debug, PartialEq)]
    pub struct BodySection { pub caps: Vec<Cap>, pub stats: Vec<SectionStats> }

    pub fn section_mesh(body: &MeshBody, to_world: &Transform, planes: &SectionPlanes, opts: &CapOpts, ctx: &JobCtx) -> Result<BodySection, InspectError>;
    /// The Phase 1 plane parameterisation shared by the record and the tool.
    pub fn section_plane(base: &Plane, offset: f64, tilt: [f64; 2], flip: bool) -> Plane;
}

// ─────────── mass properties (INS-03; INS-10 adds B-rep) ───────────
pub mod props {
    use super::*;
    #[derive(Clone, Debug, PartialEq)]
    pub struct MassProps {
        pub area: Area,
        pub volume: Option<Volume>,              // None if not watertight
        pub density: Density,
        pub mass: Option<Mass>,
        pub center_of_mass: Option<Point3>,      // world
        pub inertia_com: Option<Mat3>,           // t·mm², about the CoM, world axes
        pub inertia_origin: Option<Mat3>,        // about the world origin
        pub principal_moments: Option<[f64; 3]>, // ascending, t·mm²
        pub principal_axes: Option<[Dir3; 3]>,   // right-handed, sign rule in note §4
        pub not_watertight: Option<String>,      // reason when volume-based values are None
        pub exactness: measure::Exactness,
    }
    pub fn mesh_mass_props(body: &MeshBody, to_world: &Transform, density: Density, ctx: &JobCtx) -> Result<MassProps, InspectError>;
    /// Sum of several bodies (assembly / selection totals, INS-10). CoM and inertia are combined by the parallel-axis rule.
    pub fn combine(parts: &[MassProps]) -> MassProps;
}

// ─────────── analysis fields (INS-05/06) ───────────
pub mod fields {
    use super::*;
    pub fn draft_angle(m: &IndexedMesh, to_world: &Transform, pull: Dir3) -> Vec<f64>;              // rad per vertex
    pub fn accessibility(s: &amg_mesh::MeshSpatial, to_world: &Transform, from: Dir3, ctx: &JobCtx) -> Result<Vec<f64>, InspectError>; // 0/1
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
    pub enum CurvatureKind { #[default] Mean, Gaussian, Min, Max }
    impl CurvatureKind { pub const ALL: [CurvatureKind; 4]; pub fn label(self) -> &'static str; pub fn unit(self) -> &'static str; } // INS-05
    /// NaN on boundary vertices.
    pub fn mesh_curvature(m: &IndexedMesh, kind: CurvatureKind, ctx: &JobCtx) -> Result<Vec<f64>, InspectError>;
    // INS-05 additions:
    pub const ACCESS_EPS: f64 = 1e-4;                                  // ray offset / bbox diagonal
    pub const DEFAULT_DRAFT: f64;                                      // 1° in rad
    pub struct VertexFaces;                                            // vertex → incident faces (CSR)
    impl VertexFaces { pub fn new(m: &IndexedMesh) -> Self; pub fn of(&self, v: usize) -> &[u32]; pub fn len(&self) -> usize; pub fn is_empty(&self) -> bool; }
    pub fn vertex_normals(m: &IndexedMesh, ctx: &JobCtx) -> Result<Vec<Vec3>, InspectError>; // angle-weighted
    pub fn draft_field(m: &IndexedMesh, to_world: &Transform, pull: Dir3, ctx: &JobCtx) -> Result<Vec<f64>, InspectError>;
    pub fn draft_from_normals(normals: &[Vec3], to_world: &Transform, pull: Dir3) -> Vec<f64>;
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum DraftClass { Positive, Insufficient, Negative }
    pub fn draft_class(beta: f64, theta: f64) -> Option<DraftClass>;  // |β| < θ insufficient; NaN → None
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct DraftStats { pub positive: usize, pub insufficient: usize, pub negative: usize, pub undefined: usize }
    impl DraftStats { pub fn of(values: &[f64], theta: f64) -> Self; pub fn total(&self) -> usize; }
    pub fn accessibility_with_normals(s: &amg_mesh::MeshSpatial, normals: Option<&[Vec3]>, to_world: &Transform, from: Dir3, ctx: &JobCtx) -> Result<Vec<f64>, InspectError>;
    pub fn accessibility_ray(m: &IndexedMesh, normal: Vec3, v: usize, to_world: &Transform, from: Dir3) -> Option<Ray3>;
    #[derive(Clone, Debug, Default, PartialEq)]
    pub struct Curvatures { pub mean: Vec<f64>, pub gaussian: Vec<f64> }
    impl Curvatures { pub fn value(&self, kind: CurvatureKind, v: usize) -> f64; pub fn values(&self, kind: CurvatureKind) -> Vec<f64>; pub fn len(&self) -> usize; pub fn is_empty(&self) -> bool; }
    pub fn curvatures(m: &IndexedMesh, ctx: &JobCtx) -> Result<Curvatures, InspectError>;                       // Meyer et al. 2003
    pub fn curvatures_from_normals(m: &IndexedMesh, normals: &[Vec3], ctx: &JobCtx) -> Result<Curvatures, InspectError>; // Rusinkiewicz 2004
    pub fn finite_range(values: &[f64]) -> Option<(f64, f64)>;
    pub fn quantile_range(values: &[f64], lo: f64, hi: f64) -> Option<(f64, f64)>;
}

// ─────────── interference (INS-04) ───────────
pub mod interfere {
    use super::*;
    #[derive(Clone)]
    pub enum InterferenceBody { Mesh(MeshBody, Transform), Brep(amg_brep::Shape, Transform) }
    impl InterferenceBody { pub fn world_bounds(&self) -> Aabb3; }                    // INS-04
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct InterferenceOpts {
        pub include_coincident: bool, pub touch_volume: f64 /* mm³, 1e-6 */, pub compute_volume: bool,
        pub tolerance: f64 /* mm, 1e-6: contact distance */, pub keep_regions: bool /* true */, // INS-04
    }
    #[derive(Clone, Debug, PartialEq)]
    pub enum Contact { Touching, Interfering { volume: Option<Volume>, exactness: measure::Exactness } }
    impl Contact { pub fn is_interfering(&self) -> bool; pub fn volume(&self) -> Option<f64>; }
    #[derive(Clone, Debug, PartialEq)]
    pub struct InterferencePair {
        pub a: usize, pub b: usize, pub contact: Contact,
        // INS-04 additions:
        pub at: Option<Point3>,                       // label / marker point, world
        pub region: Option<Arc<IndexedMesh>>,         // shared volume (world) when computed
        pub no_volume: Option<String>,                // why an interfering pair has no volume
    }
    #[derive(Clone, Debug, PartialEq)]
    pub struct FailedPair { pub a: usize, pub b: usize, pub error: String }          // INS-04
    #[derive(Clone, Debug, Default, PartialEq)]
    pub struct InterferenceReport { pub pairs: Vec<InterferencePair>, pub failed: Vec<FailedPair>, pub candidates: usize, pub total_pairs: usize }
    /// Sorted by (a, b). Pairs with no contact are omitted. Fails on the first pair that fails.
    pub fn interference(bodies: &[InterferenceBody], opts: &InterferenceOpts, ctx: &JobCtx) -> Result<Vec<InterferencePair>, InspectError>;
    /// INS-04: as `interference`, failed pairs listed instead of failing; Err only when cancelled.
    pub fn interference_report(bodies: &[InterferenceBody], opts: &InterferenceOpts, ctx: &JobCtx) -> Result<InterferenceReport, InspectError>;
    /// INS-04: sweep-and-prune over world boxes grown by `tol`; sorted (i < j).
    pub fn broad_phase(boxes: &[Aabb3], tol: f64) -> Vec<(usize, usize)>;
}

// ─────────── document glue (INS-09) ───────────
pub mod doc {
    use super::*;
    use amg_doc::{BodyId, EntityRef, ExtRecord};
    pub const SECTION_KIND: &str = "inspect.section";
    pub const SECTION_VERSION: u32 = 1;

    #[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum OriginPlane { XY, YZ, XZ }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum SectionBase {
        Origin(OriginPlane),
        Free(Plane),
        /// Phase 2 (INS-11). `last` is used, with a warning, when `entity` stops resolving.
        Ref { entity: EntityRef, last: Plane },
    }
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum HatchPattern { None, Lines45, Cross }
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct HatchStyle { pub pattern: HatchPattern, pub spacing_px: f32 /* 8 */, pub angle: f64 /* rad, π/4 */ }
    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum CapColor { BodyColor, Uniform(amg_mesh::Rgba8) }
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum SectionScope { AllVisible, Bodies(Vec<BodyId>) }

    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct SectionAnalysis {
        pub name: String,
        pub visible: bool,
        pub base: SectionBase,
        pub offset: f64,           // mm along the base normal
        pub tilt: [f64; 2],        // rad: about base x, then base y
        pub flip: bool,
        pub hatch: HatchStyle,
        pub cap_color: CapColor,
        pub scope: SectionScope,
        /// INS-14. The newest plane a `Ref` base resolved to, when it differs from `last`; replaces
        /// `last` as the fallback. Written into saved files, cleared by a new pick.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pub last_resolved: Option<Plane>,
    }
    impl SectionAnalysis {
        pub fn keep_resolved(&mut self, plane: Plane) -> bool;                  // INS-14
        pub fn to_record(&self) -> ExtRecord;                                   // kind/version as above
        pub fn from_record(r: &ExtRecord) -> Result<Self, serde_json::Error>;
        /// World plane. `resolve` maps a Ref base to its current plane (Phase 2); bool = fallback used.
        pub fn plane(&self, resolve: &dyn Fn(&EntityRef) -> Option<Plane>) -> (Plane, bool);
    }
    /// Registered with `inventory` (S01 ExtRegistration).
    pub fn section_migrate(from: u32, raw: serde_json::Value) -> Result<serde_json::Value, amg_doc::MigrationError>;
}
}

// ════════════════ amg_features::construct (lane A, CON-01..04) ════════════════
pub mod construct {
use std::sync::Arc;
use amg_core::*;
use amg_doc::{EntityRef, Expr};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum OriginEntity { Point, XAxis, YAxis, ZAxis, XYPlane, YZPlane, XZPlane }
#[derive(Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum RefInput { Origin(OriginEntity), Ref(EntityRef) }

pub trait CurveEval: Send + Sync + std::fmt::Debug {
    fn range(&self) -> (f64, f64);
    fn eval(&self, t: f64) -> Point3;
    fn d1(&self, t: f64) -> Vec3;
    fn d2(&self, t: f64) -> Vec3;
    fn length(&self) -> f64;
    fn param_at_length(&self, s: f64) -> f64;
    fn closest_param(&self, p: Point3) -> f64;
}
pub trait SurfaceEval: Send + Sync + std::fmt::Debug {
    fn eval(&self, uv: Point2) -> Point3;
    /// Outward normal (face orientation applied); None at singular points.
    fn normal(&self, uv: Point2) -> Option<Dir3>;
    fn closest_uv(&self, p: Point3) -> Option<Point2>;
}

/// World-space geometry of a resolved reference.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub enum RefGeom {
    Point(Point3),
    Line(Line3),
    Segment(Segment3),
    Circle { center: Point3, normal: Dir3, radius: f64, arc: Option<(f64, f64)> },
    Plane(Plane),
    Cylinder { axis: Line3, radius: f64 },
    Cone { apex: Point3, axis: Dir3, half_angle: f64 },
    Sphere { center: Point3, radius: f64 },
    Torus { axis: Line3, major: f64, minor: f64 },
    Curve(Arc<dyn CurveEval>),
    Surface(Arc<dyn SurfaceEval>),
}
#[derive(Clone, Debug)]
pub struct ResolvedRef {
    pub geom: RefGeom,
    /// The sketch plane for sketch entities, or the first adjacent planar face for B-rep edges.
    pub context_plane: Option<Plane>,
    pub quality: Option<amg_doc::MatchQuality>,
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ConstructError {
    #[error("expected {expected}, got {got}")] WrongInput { expected: &'static str, got: &'static str },
    #[error("inputs are parallel")] Parallel,
    #[error("inputs coincide")] Coincident,
    #[error("points are collinear")] Collinear,
    #[error("lines are not coplanar (gap {distance} mm)")] Skew { distance: f64 },
    #[error("point is {distance} mm off the face")] NotOnFace { distance: f64 },
    #[error("edge is not straight")] NotStraight,
    #[error("no intersection")] NoIntersection,
    #[error("position is outside the path")] OutOfRange,
    #[error("unsupported surface for this construction")] Unsupported,
    #[error("degenerate input: {0}")] Degenerate(&'static str),
}
impl From<ConstructError> for amg_doc::FeatureError { fn from(e: ConstructError) -> Self { /* InvalidValue { field: "inputs", msg } */ } }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PathPosition { Fraction(Expr), Distance(Expr) }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PlaneDef {
    Offset { base: RefInput, distance: Expr },
    AtAngle { line: RefInput, zero: Option<RefInput>, angle: Expr },
    Tangent { face: RefInput, reference: RefInput, angle: Expr },
    Midplane { a: RefInput, b: RefInput },
    TwoEdges { a: RefInput, b: RefInput },
    ThreePoints { a: RefInput, b: RefInput, c: RefInput },
    TangentAtPoint { face: RefInput, point: RefInput },
    AlongPath { path: RefInput, at: PathPosition },
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum AxisDef {
    ThroughRevolved { face_or_edge: RefInput },        // cylinder / cone / torus face, circular edge
    PerpendicularAtPoint { face: RefInput, point: RefInput },
    ThroughTwoPlanes { a: RefInput, b: RefInput },
    ThroughTwoPoints { a: RefInput, b: RefInput },
    ThroughEdge { edge: RefInput },
    PerpendicularToFaceAtPoint { face: RefInput, point: RefInput },
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PointDef {
    AtVertex { point: RefInput },
    ThroughTwoEdges { a: RefInput, b: RefInput },
    ThroughThreePlanes { a: RefInput, b: RefInput, c: RefInput },
    AtCenter { entity: RefInput },
    EdgeAndPlane { edge: RefInput, plane: RefInput },
    AlongPath { path: RefInput, at: PathPosition },
}

/// kind "construct.plane" / "construct.axis" / "construct.point", version 1.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)] pub struct ConstructPlane { pub def: PlaneDef }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)] pub struct ConstructAxis  { pub def: AxisDef }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)] pub struct ConstructPoint { pub def: PointDef }
// impl amg_doc::Feature for each: inputs() = Dependency::Entity/Construction per RefInput::Ref;
// compute() resolves inputs (CON-03), calls `math`, returns FeatureOutput { construction: Some(..) }.

/// Pure math (note §6). All results in world space.
pub mod math {
    use super::*;
    pub fn origin_geom(e: OriginEntity, component_to_world: &Transform) -> RefGeom;
    pub fn plane_offset(base: &Plane, distance: f64) -> Plane;
    pub fn plane_at_angle(line: &Line3, zero: Option<&Plane>, angle: f64, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn plane_tangent(surface: &RefGeom, reference: &Plane, angle: f64, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn midplane(a: &RefGeom, b: &RefGeom, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn plane_two_lines(a: &Line3, b: &Line3, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn plane_three_points(a: Point3, b: Point3, c: Point3, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn plane_tangent_at_point(surface: &RefGeom, p: Point3, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn plane_along_path(curve: &dyn CurveEval, t: f64, tol: &Tolerance) -> Result<Plane, ConstructError>;
    pub fn path_param(curve: &dyn CurveEval, fraction_or_distance: f64, by_distance: bool) -> Result<f64, ConstructError>;
    pub fn axis_of(g: &RefGeom) -> Result<Line3, ConstructError>;
    pub fn axis_perpendicular_at_point(surface: &RefGeom, p: Point3, on_face: bool, tol: &Tolerance) -> Result<Line3, ConstructError>;
    pub fn axis_two_planes(a: &Plane, b: &Plane, tol: &Tolerance) -> Result<Line3, ConstructError>;
    pub fn axis_two_points(a: Point3, b: Point3, tol: &Tolerance) -> Result<Line3, ConstructError>;
    pub fn line_of(g: &RefGeom, tol: &Tolerance) -> Result<Line3, ConstructError>;     // Line / Segment / straight Curve
    pub fn plane_of(g: &RefGeom) -> Result<Plane, ConstructError>;
    pub fn point_of(g: &RefGeom) -> Result<Point3, ConstructError>;
    pub fn point_two_lines(a: &Line3, b: &Line3, tol: &Tolerance) -> Result<Point3, ConstructError>;
    pub fn point_three_planes(a: &Plane, b: &Plane, c: &Plane, tol: &Tolerance) -> Result<Point3, ConstructError>;
    pub fn center_of(g: &RefGeom) -> Result<Point3, ConstructError>;
    pub fn point_curve_plane(g: &RefGeom, p: &Plane, tol: &Tolerance) -> Result<Point3, ConstructError>;
}

/// CON-03. Called inside `Feature::compute`; also used by INS-07/INS-11 and offered to S03.
pub mod resolve {
    use super::*;
    pub fn resolve_input(ctx: &amg_doc::RecomputeCtx<'_>, r: &RefInput) -> Result<ResolvedRef, amg_doc::FeatureError>;
    /// For tools outside recompute (measure, section analysis): resolves against an `Evaluated`.
    pub fn resolve_in(eval: &amg_doc::Evaluated, design: &amg_doc::Design, r: &RefInput) -> Result<ResolvedRef, InspectResolveError>;
    #[derive(Debug, Clone, PartialEq, thiserror::Error)]
    pub enum InspectResolveError {
        #[error(transparent)] Resolve(#[from] amg_doc::ResolveError),
        #[error("entity kind not supported as construction input")] Unsupported,
    }
}

/// CON-04. Pure display sizing (note §6).
pub mod display {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum ConstructionDisplay { PlaneSquare { frame: Plane, half_size: f64 }, AxisSegment(Segment3), PointMarker(Point3) }
    pub fn display_extent(geom: &amg_doc::ConstructionGeom, visible_bounds: &Aabb3) -> ConstructionDisplay;
}
}
```

**Needed from other specs (requests, not edits; also listed in the refinement report):**
- **S07 (MESH-03, additive):** read-only BVH node access, and non-blocking getters on
  `MeshBody`. Section loop orientation is requested for MESH-09.
  ```rust
  pub enum BvhNodeKind { Inner { left: u32, right: u32 }, Leaf { first: u32, count: u32 } }
  pub struct BvhNode { pub bounds: Aabb3 /* f64 view of the outward-rounded bounds */, pub kind: BvhNodeKind }
  impl Bvh { pub fn root(&self) -> u32; pub fn node(&self, i: u32) -> BvhNode; pub fn prim(&self, slot: u32) -> u32; }
  impl MeshBody { pub fn try_spatial(&self) -> Option<&MeshSpatial>; pub fn try_analysis(&self) -> Option<&AnalysisReport>; }
  ```
  MESH-09: closed `section()` polylines are oriented with material on the left when viewed from
  the plane's +normal side (oriented closed input). Fallback without it: the note §3.2
  winding-number probe.
- **S01:**
  - `BodyGeom::Mesh` holds `amg_mesh::MeshBody` instead of `Arc<IndexedMesh>`, so BVH and
    analysis are built once per evaluated body (this also aligns S01 with S07);
  - `Command::AddExt { kind, record } → CreatedId::Ext(ExtKey)` (or a documented id-allocation
    rule for `ExtKey.id`);
  - `UnitPrefs` exposes the display length unit, angle unit and precision;
  - Phase 2: `Evaluated::body_to_world(BodyId, occurrence path) -> Transform`, and optionally
    `EntityRef::Origin { component, which }` to replace `RefInput::Origin`.
- **S00 (FND-10, additive):** inertia units `Unit::{KilogramSquareMillimetre,
  KilogramSquareMetre, GramSquareMillimetre, PoundSquareInch}` with `Dimension` mass·length².
- **S02 (BREP-02/08/09, Phase 2):**
  - `SubShape` handles and `Shape::sub(kind, index)`;
  - `distance(a, b) -> DistanceResult { distance, pa, pb }` (BRepExtrema);
  - `mass_props(shape, Volume | Surface | Linear) -> { measure, centroid, inertia_about_centroid }`;
  - `surface_geom(face)` and `curve_geom(edge)` (analytic type + params, orientation);
  - evaluation with first and second derivatives;
  - `closest_point(sub, p)`;
  - `surface_curvature(face, uv) -> (k1, k2, d1, d2)`;
  - `faces_of_edge`;
  - `iso_curves(face, nu, nv, deflection)`.

  All are `&self` on a `Sync` `Shape`.
- **S10 / S11:** see the refinement report. In short:
  - RND-06: CPU cap meshes with uv and hatch, ≤ 6 clip planes, per-body scope;
  - RND-04: world pick ray, face index, world-per-pixel;
  - RND-07: measurement dimensions, angle arcs, CoM glyph, construction-geometry display;
  - RND-08: 0/1 and NaN-aware fields;
  - UI-03: non-committing tools;
  - UI-04: mesh sub-element selection;
  - UI-07: "Analysis" folder registration for ExtRecord kinds.

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| INS-01 | `amg-features::inspect::measure` core on meshes: operands, `measure_one`/`measure`, exact min distance (dual BVH, tri–tri), angles, centres, smart planar region, feature chains, plane/circle fits, `snap_on_face`, `report_rows` | MESH-02, MESH-03, FND-10 | P0 | Done | Tests pass. 1. **Analytic:** a 10 mm cube gives face area 100 ± 1e-9 mm², edge length 10 ± 1e-12, opposite-face distance 10 ± 1e-12 and angle 180°, adjacent faces 90° ± 1e-12 rad, body volume 1000 ± 1e-9. A point 5 mm above the face centre gives distance 5 ± 1e-12. 2. **Brute force:** `min_distance` equals the O(n·m) brute force (≤ 1e-12 mm absolute, same witness features) on 1 000 random pairs of 1–2 k-tri meshes under random rigid transforms, including intersecting, touching and nested configurations. 3. A tessellated 128-segment hole r = 5 in a block: one feature-edge pick gives a closed 128-edge chain with fit radius 5 ± 1e-9 (vertices on the circle). A 64-segment chain with σ = 0.002 mm noise gives radius 5 ± 0.005. 4. `grow_planar_region` on a CAD-exported STL (corpus, f32) returns exactly the ground-truth face set of 10 planar faces. 5. Non-rigid transform → `NonRigidTransform`. 6. Bit-identical results with 1 and 16 threads. 7. Criterion: point → 1 M-tri body < 0.1 ms median; two separated 1 M-tri bodies (gap ≥ 1 mm) < 20 ms; concentric icospheres r = 50 / 50.1 (1 M each) < 3 s, cancellable within 50 ms. |
| INS-08 | Measure tool in `amg-ui::inspect`: hand-built dialog (filters, smart toggle, 3-point circle, precision, units, results with copy), snapping, job-backed results with supersede, RND-07 overlay (witness line, Δ, angle arc, circle) | INS-01, MESH-16, UI-02, UI-03, UI-04, UI-10, RND-04, RND-07 | P0 | Done | Manual script on 3 corpus models: measure a hole diameter (1 click), a wall distance, an angle between two faces, a body volume; values equal the INS-01 API values for the same picks. Snap to vertex within 8 px and to edge within 5 px (automated test with a synthetic camera). No frame > 16 ms in the tracing profile while measuring two 1 M-tri bodies. A newer selection cancels the running job within 50 ms. Results use the document display unit and the chosen precision (`1/4 in` part shows inches). |
| INS-02 | `amg-features::inspect::section` caps on meshes: loop orientation, CDT with split constraints, non-zero / even–odd fill, multi-plane clipping (≤ 6), outlines, open curves, `SectionStats`, `section_plane` | MESH-09 | P0 | Done (owner-accepted 2026-11-19) | Tests pass. 1. **Watertight (note §3.4):** for every watertight MESH-28 corpus model and 3 seeded random planes, `plane_cut(keep = Negative, cap = false)` + caps welded at the snap tolerance is closed and manifold (100 %), including planes exactly through vertices and edges. 2. Cap area: 128-gon cylinder r = 10, perpendicular cut = ½·128·r²·sin(2π/128) within 1e-9 relative; axial cut = 2r·h exactly within 1e-9 relative. 3. Two overlapping closed cubes (one STL, two shells): cap area = area of the union of the squares (non-zero rule). 4. Box section with 6 planes: each cap lies inside the other 5 kept half-spaces (vertices ≤ 1e-9 mm outside). 5. Open cube (one face deleted): open curve reported, no cap through the gap. 6. Shoelace area of the oriented loops equals the cap triangle area within 1e-9 relative. 7. 1 M-tri body, one plane: < 50 ms; 10 M: < 500 ms. Deterministic across thread counts. |
| INS-09 | Section Analysis tool + persistence: `SectionAnalysis` ExtRecord (`inspect.section` v1, migration hook), hand-built dialog (origin plane / picked planar region, offset expression + slider, tilt, flip, hatch, cap colour, scope), browser "Analysis" folder entries, combining visible analyses, cap jobs feeding RND-06, stats panel | INS-02, INS-08, DOC-05, DOC-07, UI-07, RND-06 | P0 | Done (GPU drag fps + visual combine check pending owner) | Creating, editing, hiding and deleting a section are each one undo step and survive save/load byte-identically. Two visible analyses combine (box-corner cut visible in a screenshot test with RND-09, or a manual check before RND-09). Dragging the offset slider on a 1 M-tri body keeps ≥ 60 fps (GPU clip), and caps catch up ≤ 100 ms after the drag stops. Phase 1 manual script: open STL → section at XY + 10 mm → read the section area → flip → hatch on → save → reopen. |
| INS-03 | Physical properties of mesh bodies: `props::mesh_mass_props`, `combine`, density from material with default material, Properties panel, CoM glyph | INS-01, INS-08, MAT-06 | P0 | Done | 1. A 10×20×30 box rotated by 20 random rotations and translated: volume 6000 ± 1e-9, CoM within 1e-9 mm, inertia = R·diag(m(b²+c²)/12, …)·Rᵀ within 1e-9 relative. 2. Icosphere r = 10: volume and inertia converge to the analytic sphere values (error falls ≥ 3.5× per subdivision level). 3. Translating a body changes `inertia_com` by < 1e-9 relative. 4. Non-watertight → volume-based fields `None` with a reason; area still given. 5. `combine` of two halves equals the whole within 1e-9 relative. 6. 1 M tris < 30 ms; 10 M < 300 ms; bit-identical across thread counts. 7. Mass of a 1000 mm³ PLA cube shows 1.24 g. |
| CON-01 | Construction framework + planes: `RefInput`/`OriginEntity`/`RefGeom`/`ConstructError`, `construct::math` plane functions (all 8 variants) and helpers, `ConstructPlane` feature registered (`construct.plane` v1) with inputs, `exprs`, compute against pre-resolved `RefGeom` (test resolver) | DOC-02, DOC-03, DOC-04 | P0 | Done | Table-driven tests: ≥ 5 analytic cases per variant plus every error in note §6. Examples: offset XY by 5 → z = 5. At-angle 30° about +X from XY → normal (0, −sin 30°, cos 30°) (right-hand rule). Tangent to cylinder r = 3 on Z at 0° from XZ → normal +Y, through (0, 3, 0). Midplane of z = 0 and z = 10 → z = 5. Three collinear points → `Collinear`. Results within 1e-12. The same inputs give a bit-identical frame. The feature serialises round-trip, recomputes from the cache, and an `Expr` parameter edit recomputes only it and its dependants (DOC-03 counter). |
| CON-02 | Axes (6 variants) and points (6 variants): math + `ConstructAxis`/`ConstructPoint` features | CON-01 | P0 | Done | Same table-driven standard as CON-01 (≥ 5 analytic cases per variant, all errors). Point through three planes on random non-degenerate triples matches a 3×3 solve within 1e-9. Line–line on skew lines with a 0.01 mm gap → `Skew { distance: 0.01 ± 1e-12 }`. The features register, serialise and recompute. |
| CON-03 | Reference resolution: `EntityRef`/`RefInput` → `ResolvedRef` for origin entities (with component transform), construction geometry, B-rep faces/edges/vertices (S02 analytic types, `CurveEval`/`SurfaceEval` adapters, context plane), sketch curves/points (S03 world mapping), planar mesh face groups (plane fit); `resolve_in` for tools; health mapping (FingerprintOnly → warning) | CON-01, DOC-06, BREP-09, SK-01, MESH-16 | P0 | Done | On a test part (box with a hole, built with S04 or with direct `BrepKernel` calls): the planar face resolves to a `Plane` matching the face within 1e-9; the hole face resolves to a `Cylinder` with the exact radius; a circular edge resolves to a `Circle`; a sketch line resolves to a `Line` with `context_plane` = the sketch plane. Offset plane on a face survives an upstream extrude-distance edit (with DOC-06 naming) and moves with the face. A deleted referenced face gives a feature `Error` whose `Diagnostic.entities` contains the ref. |
| CON-04 | Construct UI: commands in the Construct menu (`amg-ui::construct`), UI-05 dialog schemas for all variants, construction display via `display::display_extent` + RND-07 with pick ids, browser "Construction" / "Origin" folders | CON-02, CON-03, UI-05, UI-07, RND-07 | P0 | Done | Each of the 20 variants can be created from the menu and S-key search, edited and deleted, all undoable. `display_extent` unit tests follow the note §6 sizing rules. Construction planes are pickable as sketch planes and as section-analysis bases. Manual script: offset plane → sketch on it → extrude → edit the offset → the extrude follows. |
| INS-07 | Measure on B-rep, construction, origin and sketch entities: `Operand::Ref`/`Operand::Brep`, exact B-rep distance/length/area via S02, analytic radius/angle via `RefGeom`, mixed mesh–B-rep via tessellation (`Exactness::Tessellated`), tool filters extended | INS-01, INS-08, CON-03, BREP-08, BREP-09 | P0 | Done | On analytic solids: box edge length, face area, distance between parallel faces within 1e-9; cylinder face radius exact; circular edge diameter exact; angle between two planar faces at 30° ± 1e-12 rad. Distance from a sphere (r = 10, centre 25 mm away) to a plane: 15 ± 1e-7. Distance between a construction plane and a vertex is exact. A mesh–solid distance is marked "≈" and lies within the tessellation deflection of the exact value. |
| INS-10 | Properties on solids + assemblies: B-rep `mass_props` (S02), per-component/occurrence totals with transforms, mixed selections, "Display component colours" | INS-03, BREP-09, ASM-01, RND-03 | P0 | Done (solid colours visible after UI-22; GPU colour check pending owner) | Box, cylinder and sphere solids: volume, CoM and inertia within 1e-9 relative of analytic. The same part as a mesh (fine tessellation) agrees within the tessellation error bound. A two-occurrence assembly total equals the sum with the parallel-axis rule within 1e-9 relative. The component-colour toggle colours each component distinctly and restores the appearances. |
| INS-11 | Section analysis on solids + reference bases: caps from B-rep tessellation, `SectionBase::Ref` (construction planes, planar B-rep faces) with fallback warning, plane drag manipulator (UI-06) | INS-09, CON-03, BREP-08, UI-06 | P0 | Done | The INS-02 watertight test passes on tessellations of 20 solid test parts. A section based on a construction plane follows a parameter edit of that plane. A deleted base face keeps the last plane and shows a warning. Dragging the manipulator updates the offset field both ways. |
| INS-04 | Interference: `interfere::interference` (broad phase, mesh BVH pair test, Manifold intersection volume, B-rep common volume, mixed via tessellation), dialog with pair table, highlight, include-coincident option, "Create bodies" via Combine features | INS-01, INS-08, MESH-05, BREP-04, BREP-09, ASM-01 | P1 | Review | Two cubes overlapping by 2 mm: volume 2·10·10 = 200 ± 1e-6 mm³ (mesh and solid paths). Face-touching cubes → `Touching` (or omitted unless include-coincident). Disjoint → omitted. A 20-body random scene matches the brute-force pair list. "Create bodies" is one undo step. 50 bodies × 100 k tris < 2 s. |
| INS-05 | Mesh analysis fields + overlays: draft (pull direction, ±θ), accessibility (direction), discrete curvature (mean/Gaussian/min/max), legends, Analysis-folder entries | INS-08, MESH-03, RND-08 | P1 | Review | Draft on a cylinder wall along its axis = 0 ± 1e-9 rad, and a 5° tapered frustum = 5° ± 0.01° away from edges. Accessibility from +Z of a box with a blind pocket: pocket floor accessible, undercut slot faces not, matching ray-cast ground truth exactly. Curvature on icosphere r = 10 (level 6): mean 0.1 ± 2 %, Gaussian 0.01 ± 3 %; plane 0 ± 1e-9. 1 M-vertex field < 200 ms (curvature), accessibility 1 M < 1 s. |
| INS-06 | B-rep curvature: exact curvature map at tessellation vertices, curvature comb on edges and sketch curves (RND-07 polylines, auto scale), minimum radius analysis with threshold | INS-05, INS-07, BREP-09 | P1 | Todo | Torus R = 10, r = 2: min radius 2 ± 1e-6, curvature map k1 = 1/2 ± 1e-9. Fillet r = 1 on a box is flagged with threshold 1.5 mm. Comb on a circle r = 5 has constant tooth length within 1e-9 relative. Comb on a B-spline matches finite-difference curvature within 1e-6. |
| INS-12 | Zebra stripes (RND-08) and B-rep isocurves (S02 `iso_curves`) as overlays, with stripe direction / density controls | INS-05, BREP-08, RND-08 | P1 | Todo | Zebra toggles per body with controls applied; a G1 vs G2 blend test pair shows the expected stripe kink (screenshot test via RND-09). Isocurves of a cylinder face give n_u straight lines and n_v circles within the tessellation deflection. |
| INS-13 | Section capping leftovers from INS-02: pinch vertices (shared by several boundary loops), crossing loops after snapping capped with splits instead of the fallback, the 1 extra non-manifold edge at snap 0 (thingi10k-130974), and the 10-model `SectionStats` goldens; the same fixes go into MESH-09's capped `plane_cut` | INS-02 | P1 | Todo | 1. All 620 INS-02 corpus cuts are closed and manifold (Done-when 1 of INS-02 at 100 %), and MESH-09's capped cut passes the same set. 2. The `SectionStats` goldens for 10 corpus models are in `tests/golden/`. |
| INS-14 | Section on a deleted face base: persist the last resolved plane of a face-based section in the `.amg` file (follow-up to INS-11, owner 2026-11-28), so after reopening the section keeps that plane with the same "base face missing" warning | INS-11, DOC-14 | P1 | Done | 1. A section on a planar face whose face is then deleted keeps its plane after save → load, with the warning. 2. Re-picking a face clears the stored fallback. 3. Older files without the field load unchanged (format version rule of S01). |
| CON-05 | Origin display and picking (owner 2026-11-29: "origin is not being displayed"): draw the origin point, the X/Y/Z axes (red/green/blue) and the XY/XZ/YZ planes as RND-07 overlays sized to the view like construction geometry, following the browser Origin eye and its per-item eyes (`ui.visibility`); make them pickable and usable wherever construction planes/axes/points are accepted (sketch on plane, construct dialogs, measure), through an additive `EntityRef::Origin(OriginItem)` (S01 Interface change, lane E) | CON-04, UI-07 | P1 | Done | 1. In a new design the origin is visible: point and three axes by default, the planes when their eye is on (Fusion default); hiding Origin in the browser hides all of it. 2. Clicking an origin plane in the viewport starts a sketch on it and selects it as a construction-plane input in the CON-04 dialogs; the same for axes and the point. 3. An origin reference survives save/load and never fails to resolve. 4. Origin overlays do not hide geometry (drawn with depth test, planes translucent). |

## Testing
- **Unit and analytic tests** for every `measure`, `section`, `props`, `fields` and
  `construct::math` function. The cases are the ones in each WP's Done-when. Conventions come
  from the note, so the expected values are unambiguous.
- **Brute-force oracles:** the O(n·m) min distance (INS-01) and the pair lists (INS-04) run on
  random seeded meshes (`rand_chacha`, fixed seeds).
- **Property tests (`proptest`):**
  - min distance is invariant under a common rigid transform and symmetric (d(a, b) = d(b, a));
  - mass properties are invariant under translation and rotation (with tensor rotation);
  - section cap watertightness (INS-02);
  - construction outputs satisfy their defining relation (an offset plane is parallel at
    distance d; a three-point plane contains all three points).
- **Corpus:** INS-02 watertightness and INS-01 planar-region tests run on MESH-28 models through
  the S07 harness.
- **Golden tests** (`tests/golden/inspect/`): section stats and mass properties for 10 corpus
  models (area, perimeter, volume, CoM, principal moments) via `amg-testkit`.
- **Determinism:** 1 vs 16 rayon threads, run twice, bit-identical.
- **UI:** manual Phase 1 scripts (INS-08, INS-09). Screenshot tests via RND-09 when it lands.
- **Benchmarks (`criterion`):** every row of §Performance targets.

## Performance targets
Release build, reference machine, BVHs already built unless stated.

| Operation | Target |
|---|---|
| Inline measures (point–point, single triangle/edge, 3-point circle) | < 0.1 ms (runs on the UI thread) |
| Point → 1 M-tri body distance | < 0.1 ms median |
| Min distance, two 1 M-tri bodies ≥ 1 mm apart | < 20 ms |
| Min distance, worst case (concentric spheres, 0.1 mm gap, 1 M each) | < 3 s, job, cancel ≤ 50 ms |
| Planar region growth, 100 k-face region | < 30 ms |
| Section caps, one plane | 1 M tris < 50 ms; 10 M < 500 ms |
| Section drag (GPU clip) | ≥ 60 fps at 5 M tris (vision budget, RND-06) |
| Mesh mass properties | 1 M tris < 30 ms; 10 M < 300 ms |
| Draft / curvature field | 1 M vertices < 200 ms |
| Accessibility | 1 M vertices < 1 s |
| Construction feature compute (math only) | < 10 µs |

## Open questions
1. **(owner)** Default material for mass when a body has none: PLA 1.24 g/cm³ (recommended for
   an AM tool) or Steel (Fusion's default)? Should mass display in g by default (recommended)
   or kg? → QUESTIONS #28.
   **Resolved 2026-10-20 (owner, QUESTIONS #28):** PLA 1.24 g/cm³, changeable in preferences;
   mass shown in g.
2. **(owner)** Several visible section analyses combine (kept region = intersection of their
   kept sides, up to 6 planes, which allows box sections; recommended), or only one is visible
   at a time? → QUESTIONS #29.
   **Resolved 2026-10-20 (owner, QUESTIONS #29):** combine, up to 6 planes
   (`MAX_SECTION_PLANES = 6`); S10 RND-06 is updated to 6 planes.
3. Resolved: measurement math lives in `amg-features::inspect`, not a new domain crate (no ADR
   needed). See Design §1 and the note §1.
4. Resolved: section caps are geometric (CPU, exact, multi-plane, with stats). GPU stencil
   capping is only an optional drag-time fallback in RND-06.
5. Resolved: section analyses are `ExtRecord`s, not timeline features (matches Fusion, where
   they are not in the timeline). Measure results are transient.
6. Resolved: mesh mass properties no longer wait for B-rep (INS-03 re-scoped; solids moved to
   the new INS-10), so they can ship in Phase 1.

## Refinement log
**2026-10-20 — S05 refinement (lane A agent).**

*Read:* AGENTS, vision, architecture, ADRs, parity, roadmap, QUESTIONS (binding answers,
especially #10 mm–t–s units, #11 `.` decimals, #22 hand-built Phase 1 dialogs), S00, S01, S07
(Ready), S02/S03/S04/S10/S11/S16/S17 drafts, notes `mesh-processing.md` and
`units-and-quantities.md`.

*Researched:*
- Fusion Measure / Section Analysis / Construct / Inspect tool behaviour;
- PQP-style dual-BVH distance (Larsen et al. 2000) and Ericson 2005 closest-feature proofs;
- polyhedral mass properties (Mirtich 1996, Eberly, Tonon 2004);
- discrete curvature (Meyer et al. 2003);
- circle fitting (Kåsa, Chernov 2010);
- Sutherland–Hodgman clipping;
- `spade` 2.15.1 `add_constraint_and_split`, checked on docs.rs (MIT OR Apache-2.0, already in
  S07's list).

*Decided:*
- Code placement: `amg-features::inspect` for the math (new module, lane A), plus
  `amg-ui::construct` (proposed).
- Phase 1 is mesh-only and OCCT-free: INS-01/02/08/09, plus INS-03 mesh properties.
- Smart planar regions and feature-edge chains with circle fit (hole diameters on STLs).
- Exact min distance with deterministic best-first traversal.
- Geometric caps with non-zero fill and multi-plane clipping.
- Section analyses stored as `ExtRecord`s.
- Angle, sign and frame conventions, written in the design note so Done-whens are analytic.
- Construction math is pure over `RefGeom`, separated from resolution.

*Changed WPs:*
- INS-01: core only (UI moved to the new INS-08). Deps add FND-10.
- INS-02: core caps only (UI and persistence moved to the new INS-09). Dep RND-06 → MESH-09.
  Solids moved to the new INS-11.
- INS-03: meshes only. Deps BREP-09 → INS-01, INS-08, MAT-01. B-rep and assemblies moved to the
  new INS-10, together with "display component colours" from the parity matrix.
- INS-04: deps add INS-01, INS-08, ASM-01.
- INS-05: re-scoped to mesh fields (draft, accessibility, curvature). Zebra and isocurves moved
  to the new INS-12. Deps add INS-08, MESH-03.
- INS-06: B-rep curvature, comb and minimum radius. Accessibility moved to INS-05. Deps add
  INS-05, INS-07.
- INS-07: deps add INS-08, CON-03, BREP-08.
- CON-01: deps SOL-01 → DOC-02, DOC-03, DOC-04. Math and framework are now separate from
  resolution (new CON-03) and UI (new CON-04).
- CON-02: axes and points.
- New WPs: INS-08, INS-09, INS-10, INS-11, INS-12, CON-03, CON-04.
- Every WP now has a measurable Done-when.

*Proposed roadmap placement (roadmap not edited):*
- Phase 1 lane A: INS-01, INS-08, INS-02, INS-09, and INS-03 (all deps are Phase 0/1: MESH-02/03/09/16,
  UI-02/03/04/07/10, RND-04/06/07, DOC-05/07, MAT-01).
- Phase 2 lane A: CON-01..04, INS-07, INS-10, INS-11 (deps DOC-06, BREP-08/09, UI-05/06, ASM-01
  are Phase 1–2).
- Phase 3 lane A: INS-04, INS-05, INS-06, INS-12.

The ADR-002 gate row should drop INS-03 (now OCCT-free) and add INS-10, INS-11 and INS-12. CON-01
and CON-02 no longer call OCCT directly; CON-03 does.

*Design note created:* `docs/notes/inspection-geometry.md`.

### 2026-11-11 - CON-01 construction framework and planes (lane A)

*Landed* in `amg-features::construct` (no changes outside the module and this spec; no new
dependencies):
- `mod.rs`: `OriginEntity`, `RefInput`, `CurveEval`, `SurfaceEval`, `RefGeom` (+ `kind_name`),
  `ResolvedRef` (+ `ResolvedRef::new`), `ConstructError` with `From<ConstructError> for
  FeatureError` (`InvalidValue { field: "inputs" }`), `PathPosition`, `link()`.
- `math`: `origin_geom`, all 8 plane functions (`plane_offset`, `plane_at_angle`,
  `plane_tangent`, `midplane`, `plane_two_lines`, `plane_three_points`,
  `plane_tangent_at_point`, `plane_along_path`), `path_param`, and the helpers `line_of`,
  `plane_of`, `point_of`. Signatures as in Interfaces.
- `plane`: `PlaneDef` (8 variants) and `ConstructPlane`, registered as `construct.plane` v1.
  `inputs()` gives `Dependency::Construction` for construction refs and `Dependency::Entity`
  otherwise; `exprs`/`exprs_mut` expose the distance (length), angles (angle) and path
  position (fraction: dimensionless, distance: length).
- `resolve::resolve_input` (signature as in Interfaces): origin entities and construction
  geometry only; every other `EntityRef` is a feature error naming CON-03.
- Tests: `construct/tests.rs` runs a table per variant through a test resolver
  (pre-resolved `RefGeom`): 5–10 analytic cases per variant, each evaluated twice and compared
  bit for bit, plus every error the plane constructions can raise. `tests/construct_planes.rs`
  checks registration, compute in a `Document`, error health, the DOC-03 counter on a parameter
  edit, the registry round-trip, and save/load with and without the cache (bit-identical).

*Additions to the Interfaces block (additive, all in `construct`):*
- `trait ConstructInputs { resolve, length, angle, scalar, tolerance }` and `CtxInputs` (over
  `RecomputeCtx`). `PlaneDef::evaluate(&dyn ConstructInputs) -> Result<(Plane,
  Vec<Diagnostic>), FeatureError>` is the whole compute. This is the "test resolver" seam, and
  CON-02 should reuse it for `AxisDef`/`PointDef`. A `FingerprintOnly` quality adds a warning
  `Diagnostic` with the reference in `entities`.
- `construct::curves`: `SegmentCurve`, `CircleCurve` (`CurveEval` adapters) and `curve_of`, so
  "along path" accepts straight edges and circles/arcs as well as free-form curves.
- `PlaneDef::refs()`.

*Conventions fixed where note §6 left a choice:*
- **Tangent plane sign.** As note §6 says, `u₀` is the reference normal projected ⟂ to the axis.
  `Plane::XZ` has normal −Y (S00), so a cylinder r = 3 on Z at 0° from `Plane::XZ` gives normal
  −Y through (0, −3, 0). The Done-when value (+Y through (0, 3, 0)) is what you get from the XZ
  plane facing +Y (`Plane::XZ.flipped()`). Both are tested. If the owner wants origin XZ to give
  +Y, change the note rather than the code.
- Plane at angle: origin `line.point`, x = `line.dir`. The default zero plane's normal is
  `line.dir × w` (X axis → −Y, i.e. `Plane::XZ`; Y axis → +X, i.e. `Plane::YZ`). The angle is
  applied to the zero normal made exactly ⟂ to the line.
- Tangent to a cone: all tangent planes along a generator pass through the apex. The origin is
  the generator point at the axial height of `reference.origin` (the apex if that height is not
  positive), and x is the generator. Cylinder: x = the axis. Sphere: x = `reference.x`.
- Midplane of intersecting planes: origin = the `plane_plane` point (closest to the world
  origin), x = the intersection direction. Parallel planes keep the first plane's frame.
- Plane through two lines: origin `a.point`, x `a.dir`. Three points: `Plane::from_points`
  errors (including coincident points) all map to `Collinear`, as the note's table says.
- Tangent at point: analytic `RefGeom` faces carry no orientation, so the normal points away
  from the axis or centre. A reversed face (a hole) needs CON-03 to pass orientation, for
  example a `reversed` flag on the analytic variants or `RefGeom::Surface`. Normals that are
  undefined (point on the axis or at the centre, cone apex) give `Degenerate`. A failed
  free-form closest-point query gives `NotOnFace { distance: ∞ }`.
- Along path: the position is a fraction of the *arc length*, not of the parameter range.
  Circle arcs are measured in `Plane::from_normal(center, normal)`. An infinite line is not a
  path (`WrongInput`).

*Leftovers:*
- CON-02: axes, points, `axis_of`/`center_of`/`point_curve_plane` etc. (not started).
- CON-03: `resolve_input` for B-rep/sketch/mesh references, `resolve_in`, the component
  transform for origin entities (CON-01 uses identity: component space, consistent with the
  S06 note below), and `Diagnostic.entities` on feature errors (today the engine's error
  diagnostic carries only the message).
- CON-04: `display` module.

### 2026-11-11 - CON-02 construction axes and points (lane A)

*Landed* in `amg-features::construct` (no changes outside the module and this spec; no new
dependencies):
- `math`: `axis_of`, `axis_perpendicular_at_point`, `axis_two_planes`, `axis_two_points`,
  `point_two_lines`, `point_three_planes`, `center_of`, `point_curve_plane`. Signatures as in
  Interfaces. `line_of`, `plane_of`, `point_of` and `path_param` are reused from CON-01.
- `axis`: `AxisDef` (6 variants) and `ConstructAxis`, registered as `construct.axis` v1, with
  no parameters.
- `point`: `PointDef` (6 variants) and `ConstructPoint`, registered as `construct.point` v1.
  `exprs`/`exprs_mut` expose the path position (fraction: dimensionless, distance: length).
- Both compute through the CON-01 `ConstructInputs` seam. `AxisDef::evaluate` returns
  `(Line3, Vec<Diagnostic>)` and `PointDef::evaluate` returns `(Point3, Vec<Diagnostic>)`.
  Both have `refs()`. A `FingerprintOnly` input adds the same warning as for planes.
- Tests: `construct/tests/axes_points.rs` (a child of the CON-01 test module, so it uses the
  same test resolver) has one table per variant, 5–9 analytic cases each. Every case is
  evaluated twice and compared bit for bit. The tables include every error the
  axis and point constructions can raise. Also:
  - 1 000 random non-degenerate plane triples (|det| ≥ 0.05, origins within ±100 mm),
    checked against an independent Gaussian-elimination solve within 1e-9;
  - 200 random skew line pairs with a 0.01 mm gap, plus the oblique Done-when example, all
    giving `Skew { distance: 0.01 ± 1e-12 }`;
  - 200 random circle × plane crossings, which lie on the circle and on the plane within
    1e-9.

  `tests/construct_axes_points.rs` checks in a `Document`: registration, a chain of axes and
  points built from origin, plane, axis and point inputs, error health, the DOC-03 counter on
  a parameter edit (only dependants recompute), the registry round-trip, and save/load with and
  without the cache (bit-identical).

*Conventions fixed where note §6 left a choice:*
- Axis through cylinder / cone / torus / circle: a cone's axis passes through its apex. Planes,
  spheres and free-form faces give `Unsupported`. A non-positive radius or a cone angle
  outside (0, π/2) gives `Degenerate`.
- Perpendicular axes: the direction is the outward normal at the closest face point. As for
  `plane_tangent_at_point`, analytic faces point away from the axis or centre, so a hole needs
  orientation from CON-03. "At point" (`on_face = true`) keeps the picked point, which must
  be within `linear` of the face (`NotOnFace { distance }`). "To face at point" passes through
  the closest point.
- Axis through two planes: identical planes give `Parallel`, the same error as parallel
  planes.
- Point through two edges: the result is the midpoint of the two closest points. The gap
  formula is the one `plane_two_lines` uses. **Addition:** the same line twice gives
  `Coincident`, where the note lists only `Parallel`.
- Point through three planes: Cramer's rule in triple-product form, solved relative to the
  first plane's origin. `Degenerate` if `|det| ≤ angular`.
- Point at centre: planes, cylinders, cones and free-form faces give `Unsupported`.
- Point at edge and plane:
  - Circles and arcs are solved analytically. The root with the smallest arc parameter wins,
    in the frame of `RefGeom::Circle`.
  - A segment must reach the plane within `linear`.
  - Free-form curves are scanned over 64 equal parameter intervals for the first sign change,
    which is then bisected. A curve that only touches the plane between two samples is
    missed.
  - **Addition:** a line, segment or circle lying in the plane gives `Coincident`, where the
    note lists only `NoIntersection`.
- Point along path: `C(t)` with the CON-01 `path_param` (arc-length fraction or distance).
  As for planes, an infinite line is not a path.

*Leftovers:*
- CON-03: B-rep / sketch / mesh resolution and face orientation for the perpendicular axes,
  as already listed for CON-01.
- CON-04: UI and `display`.
- Note §6 could list the two `Coincident` additions in its error column.

### 2026-11-12 - INS-01 measure core on meshes (lane A)

*Landed* in `amg-features::inspect` (new module; no changes outside `amg-features`, no new
dependencies):
- `inspect::InspectError` (all variants of the Interfaces block, `Diagnostic` with the repair
  hint, `From<Cancelled>`).
- `inspect::measure`: every type of the Interfaces block (`MeshElement`, `MeshOperand`,
  `Operand`, `MeasureOpts`, `OperandKind`, `Circle3`, `CircleFit`, `PlaneFit`, `Exactness`,
  `EntityMeasure`, `WitnessFeature`, `Witness`, `MinDistance`, `AngleKind`, `AngleMeasure`,
  `PairMeasure`, `MeasureReport`, `Cost`, `RegionOpts`, `SnapOpts`, `Snapped`, `DisplayPrefs`,
  `MeasureRow`) and every function (`estimated_cost`, `measure_one`, `measure`,
  `min_distance`, `angle_between`, `grow_planar_region`, `grow_feature_chain`,
  `fit_plane_faces`, `circle_through`, `fit_circle`, `snap_on_face`, `area_unit`,
  `volume_unit`, `report_rows`), signatures as in Interfaces.
- Min distance follows note §2.2: best-first simultaneous traversal of the bodies' MESH-03
  `Bvh` (read-only node access, so the private-BVH fallback was not needed), exact
  tri–tri / seg–tri / point–tri distance (`measure::prims`), computed in A's local frame with B
  mapped by `A⁻¹·B`. The winner is the lexicographic minimum of `(distance², a prim, b prim)`;
  for two sets > 200 k primitives the root's ≤ 4 × 4 grandchild pairs run in parallel with an
  `AtomicU64` bound. Cancellation every 4096 node pairs.
- Tests: `inspect/measure/tests.rs` (analytic cube, fits, errors, conventions, snapping, rows,
  cancellation) and `tests/inspect_measure.rs` (brute force, symmetry / rigid invariance,
  thread determinism, cancel, corpus planar regions); bench `benches/inspect_measure.rs`.

*Done-when evidence* (`cargo nextest run -p amg-features`; bench in release on the shared
wave machine, three other workers compiling):
1. Cube: face area 100, edge 10, opposite faces 10 at 180°, adjacent 90° (± 1e-12 rad), volume
   1000, point 5 mm above the face centre 5, all at the required tolerances, with the identity
   and with a non-trivial rigid transform.
2. 1 000 random pairs of 1 280-face bumpy, stretched icospheres under random rigid transforms
   (250 each separated / intersecting / touching / nested): distance equal to the O(n·m) brute
   force, worst |Δ| = 0 mm, identical witness features; nested pairs report `contained`.
3. 128-segment hole r = 5 in a block: one pick gives a closed 128-vertex chain, fit radius
   5 ± 1e-9 (also under a rigid transform). 64 points with σ = 0.002 mm noise: radius within
   0.005 over 20 seeds.
4. `thingi10k-232912` (binary f32 STL, CC-BY-3.0, no defects): for every triangle of its 10
   largest planar faces (156, 132, 4 × 54, 2 × 14, 2 × 6 triangles) the region equals the
   ground truth in `tests/golden/inspect/planar_regions_thingi10k-232912.json`. The ground
   truth was computed by a separate script that reads the STL directly (union-find over
   manifold edges whose triangles are coplanar within 0.5° / 1e-4 mm). No corpus model is a
   pure 10-face prism, so "10 planar faces" is read as 10 faces of one CAD part.
5. Scaled, mirrored and sheared `to_world` → `NonRigidTransform` from `measure_one`,
   `measure` and `min_distance`.
6. Concentric (r 50 / 49.9), separated and intersecting 327 680-face icospheres: bit-identical
   distance, witnesses, features and `contained` with 1 and 16 rayon threads, each run twice.
7. Criterion: point → 1 M-tri body **10.0 µs** median (< 0.1 ms); two separated 1 M bodies
   (2 mm gap) **19.1 ms** (< 20 ms, tight on this machine); concentric r 50 / 50.1 (1 M each)
   **1.14 s** (< 3 s), cancelled within **2.0 ms** worst of 5 (< 50 ms). The timing tests
   assert only under `AMG_STRICT_TIMING=1`.

*Deviations and additions (additive):*
- `Operand` has only `Point` and `Mesh`; `Ref` / `Brep` (and `BrepOperand`) come with INS-07
  (the enum is `#[non_exhaustive]`).
- `MeshBody` has no `spatial()` yet (S07 MESH-01 note), so the BVH, the
  closed-and-oriented flag and per-node minimum primitive ids are cached per mesh in a private
  module cache keyed by the mesh `Arc` (entries drop when only the cache holds the mesh). New
  `measure::prepare_body(&MeshBody, &JobCtx)` builds them ahead of time (the benches use it).
  Switch to `MeshBody::spatial()` when S07 adds it.
- `contained` uses three-ray parity from one vertex (no winding tree, so no extra 260 MB on
  1 M meshes) and is `None` unless both operands are watertight bodies.
- Ties at distance 0 (intersecting bodies) are pruned by the per-node minimum primitive id,
  and each triangle pair is first rejected by a plane-separation lower bound; neither changes
  the result (the brute-force test covers both).
- `report_rows` keys are `distance, dx, dy, dz, angle, center_distance`, then `first.*` /
  `second.*` (`x, y, z, length, area, volume, diameter, radius`). Labels get a "1"/"2" suffix
  only when there are two entities. µm gives mm² / mm³.
- Public extras: `measure::prims` (`Prim`, `PrimDistance`, `PrimFeature`, `prim_distance`,
  `tri_tri`, `closest_on_triangle`; the brute-force oracle uses them), `Operand::kind`,
  `OperandKind::name`, `EntityMeasure::center`, `Default` for `RegionOpts` and `DisplayPrefs`.
- Conventions where the note left a choice: the circle normal follows the chain order
  (right-hand rule); plane fits keep the area-weighted (outward) normal; a picked edge that is
  not a feature edge gives the 2-vertex open polyline; non-manifold edges count as feature
  edges; `snap_on_face` uses the closest triangle point when the ray just misses the picked
  triangle. Circle-fit noise must be in the plane: out-of-plane noise above
  `planar_tolerance` rejects the fit as note §2.4 says (tested).
- MESH-30 is not needed: distance uses this module's own closest-point code, not
  `MeshSpatial::closest_point`.

*Leftovers:*
- Nested surfaces far apart (e.g. r 50 around r 30, 20 mm gap) are slow with AABB bounds:
  ≈ 265 s for 327 k faces each in the test profile, since box slack keeps ~70 M leaf pairs
  alive. Tighter bounds (RSS / OBB per node, as in PQP) would fix it. It stays a cancellable
  job.
- `grow_planar_region` / `grow_feature_chain` build a vertex → face map per call (O(n)); a
  cached adjacency would help the 100 k-region < 30 ms target on large meshes (not
  benchmarked here).
- Separated 1 M bodies sit just under budget (19.1 ms) on this loaded machine; check on the
  reference machine.

### 2026-11-13 - INS-02 section caps on meshes (lane A)

*Landed* in `amg-features::inspect::section` (new module), plus a small orientation-flag cache in
`inspect::cache`. No change in code another lane owns. New direct dependency `spade = "=2.15.1"`
for `amg-features` (already in the workspace through `amg-mesh`, MIT / Apache-2.0; THIRD_PARTY.md
row updated).
- Every item of the Interfaces block: `MAX_SECTION_PLANES`, `SectionPlanes`, `FillRule`,
  `CapOpts`, `Cap`, `SectionStats`, `BodySection`, `section_mesh`, `section_plane`, with the
  signatures as in Interfaces.
- Pipeline (note §3.2): the plane is mapped to the body frame, then `amg_mesh::section` gives the
  polylines. MESH-09 orients closed loops with material on the left, so no winding-number probe
  is needed; a mirroring `to_world` reverses them. The closed loops go into a `spade` CDT, the
  triangles are classified, clipped by the other planes (Sutherland–Hodgman in the plane frame,
  fan triangulation; cut points from canonically ordered endpoints so neighbours share bits) and
  returned in world space with plane-local `uv`. Outlines and open curves are clipped
  segment-wise. Planes run in parallel and the output is in plane order.
- **Classification, two paths.**
  - *Exact (loops do not cross, the normal case):* each segment is added with `add_constraint`.
    The winding number is propagated from the outer face across every CDT edge by the signed
    count of loop segments on it, so no geometric inside test is made. A first version (one
    winding probe per region) misclassified sliver regions bounded only by loop segments and
    failed 339 / 620 corpus cuts. The exact path removed all of them.
  - *Crossing loops (overlapping shells):* `add_constraint_and_split`, then one winding-number
    probe per constraint-bounded region, at the incentre of its fattest triangle.
- With an identity `to_world` the plane is used bit for bit, so section points equal those of
  `plane_cut` with the same plane. Rebuilding the plane through `Plane::from_normal` moved them
  by ~1 ulp and broke exact welding at snap 0.

*Done-when evidence* (`cargo nextest run -p amg-features` with `AMG_REQUIRE_TESTDATA=1`: 136 / 136
pass; bench in release on the shared wave machine):
1. **Corpus** (`tests/inspect_section.rs::corpus_caps_are_watertight`, all models ≤ 200 k faces
   that are watertight as committed or after MESH-07 repair, SI-free): 124 models, 3 seeded random
   planes + one exactly through a vertex + one containing an edge = 620 cuts. `plane_cut(keep =
   Negative, cap = false)` + cap, welded at 1e-5 mm: **612 closed, manifold and oriented**. The 8
   others are also not closed-and-manifold for MESH-09's own capped cut of the same plane (the
   test asserts this; any other failure fails it):
   - 6 pinch vertices: a vertex / edge plane where two section loops touch at one vertex, so any
     planar cap makes that vertex non-manifold. The result is closed, with no non-manifold edge.
     Seen on thingi10k 68339, 87720, 98672, 124709, 134637, 135460.
   - 2 cuts whose loops cross in the plane after snapping. MESH-09 leaves them open as well.
     Seen on thingi10k 42636 (edge plane) and 503947 (random plane).

   29 self-intersecting models are skipped (their loops cross). Synthetic sphere and cube cuts
   through vertices, edges and a corner are all watertight. So the literal 100 % is not met
   (612 / 620); the 8 exceptions are outside what any planar cap can fix.
2. 128-gon prism r = 10: the perpendicular cap equals ½·128·r²·sin(2π/128) within 1e-9 relative,
   and the perimeter matches the polygon. The axial cut through vertices 0 / 64 and the axis
   equals 2r·h within 1e-9.
3. Two overlapping cubes in one mesh, z = 6: area 175 (the union) within 1e-12 under the
   non-zero rule; even–odd gives 150.
4. Box with 6 planes: axis-aligned planes give 10 × 10 caps (area 100). 20 seeded tilted sets:
   every cap vertex and outline point is ≤ 1e-9 mm outside each of the other 5 planes and within
   1e-9 of its own plane.
5. Open cube (top removed): x = 5 gives 1 open curve, 0 cap triangles and area 0. z = 5 (below
   the gap) gives a closed loop, capped by the even–odd fallback (area 100).
6. Nested shells (outer cube, inverted cavity, island), axis and oblique planes: the shoelace
   sum of the oriented outlines equals the stats area and the triangle area within 1e-9 relative.
   Rigid and mirrored transforms keep the area and positive loop orientation.
7. Criterion (`benches/inspect_section.rs`, displaced benchmark sphere, oblique plane, orientation
   flag warm): **1 M tris 7.89 ms** [7.82, 7.97] (< 50 ms), **10 M 63.5 ms** [63.0, 64.1]
   (< 500 ms). Test profile 1 M: 6–7 ms, asserted only with `AMG_STRICT_TIMING=1`. 1 vs 16
   threads, each run twice: identical `BodySection` and position bits.

*Deviations and additions (additive):*
- `NonZero` keeps `w != 0`, the standard rule. The note says `w ≥ 1`; that is the same for
  outward-oriented input and still caps inside-out shells.
- `FillRule::Auto` uses a closed-and-oriented flag cached per mesh `Arc`. It reuses the INS-01
  cache entry when there is one, else a separate weak-keyed cache with no BVH, because sections
  need no `MeshSpatial`. The first call on a mesh pays for one edge sort (O(n log n)); the bench
  numbers exclude it.
- `to_world` may be any invertible affine map (singular → `Degenerate`). The snap distance is
  scaled by |det|^(-1/3).
- One `Cap` / `SectionStats` per plane, in plane order, empty when the plane misses the body.
  `loops` / `open_loops` count curves with some part kept by the other planes. A loop fully
  outside them counts 0 even though the cap still has area: a box-corner cap bounded only by the
  other planes has area but no outline. `perimeter` sums the kept outline pieces only, not the
  clip edges along other planes. A clipped loop's pieces are open polylines (`closed == false`).
- `Default for CapOpts` (snap `Tolerance::mesh().linear`, `FillRule::Auto`).
- `section_plane`: origin moved by `offset` along the base normal, rotated about it by `tilt[0]`
  about base x, then `tilt[1]` about base y, then `Plane::flipped` if `flip` (x kept).

*Leftovers:*
- With `snap_tolerance = 0` the corpus run has 4 more exceptions (12 / 620). One of them
  (thingi10k-130974, edge plane) has a non-manifold edge where MESH-09's cap is clean. Not
  investigated; the default 1e-5 is clean.
- Crossing loops in SI-free meshes, which come from snapping, could be capped without splitting
  (MESH-09-style flood fill) when only the watertight half matters. The union semantics need
  splitting, so this was left.
- Golden section stats for 10 corpus models (`tests/golden/inspect/`, S05 §Testing) are not
  added yet; they fit with INS-03's mass-property goldens.

### 2026-11-19 - INS-08 Measure tool in `amg-ui::inspect` (lane A)

*Landed* in `amg-ui::inspect` (lane A's module; it was a stub). No new dependency.
- `inspect::MEASURE_CMD` ("Measure", shortcut `I`, keywords distance / angle / diameter / …):
  pinned in INSPECT ▸ Inspect, also in SOLID ▸ Inspect and S-key search; enabled while the
  design has a mesh body. It starts `inspect::measure::MeasureTool`.
- **Dialog** (hand-built on `DialogFrame`, `SelectionField`, `toggle`, `ChoiceField`):
  filter check boxes Body / Face / Edge / Vertex / Point (default Face + Edge + Vertex; a
  pick becomes the first kind that applies, in the order vertex, edge, face, point, body),
  *Smart selection*, *3-point circle*, length unit (default the document `UnitPrefs`) and
  angle unit (deg / rad), precision 0–6 (− / + buttons, default `FormatSpec::for_unit`),
  Selection 1 / 2, Restart, Pin / Clear pins, and the results table (`report_rows`) with a
  copy button per row plus Copy all (copies the displayed text). OK and Esc close it;
  nothing is committed.
- **Picking and snapping** (`inspect::snap`): the tool picks faces (`EntityFilter::FACE`), so
  it gets the triangle index and the click ray; `snap_on_face` (INS-01) snaps to a vertex
  within 8 px, else an edge within 5 px (`Camera::pixel_size_at` at the hit, physical px).
  Kinds the filter cannot use do not snap. Smart selection grows faces with
  `grow_planar_region` and edges with `grow_feature_chain` (30°); Alt-click keeps the single
  triangle or edge. A closed chain gets INS-01's circle fit, so a hole diameter is one click.
  Preselected mesh bodies / faces become Selection 1 and 2.
- **Jobs and supersede:** only picks without smart growth whose `estimated_cost` is `Inline`
  are resolved and measured on the UI thread; everything else (resolution included) is one
  `Interactive` job labelled "Measure". Every selection change bumps a generation, cancels
  the running job and spawns the new one; late results of old generations are dropped.
- **Overlay** (`inspect::overlay`, RND-07 `OverlayList`, always on top): witness line, end
  points and distance label, dashed ΔX / ΔY / ΔZ legs with labels, an angle arc (48 px) with
  its label, fitted / 3-point circles with ⌀ label, pick markers, picked chains and the hover
  snap marker. Pin keeps a copy until the tool closes. Picked faces / regions / bodies are on
  the `Preview` highlight layer (cleared on close).
- `inspect::measure_snapshot(ctx)`: the tool's state (operands, report, rows, prefs, running
  and superseded jobs) for tests and scripts.
- Framework hooks (minimal, additive, recorded under S11 Interface changes 2026-11-19):
  `Tool::overlay` + `AmalgamApp::tool_overlays`, `ViewportFrame::overlays` (copied into
  `RenderScene::begin_overlays` by `RenderViewport`), `SceneAdapter::instance_world`. No change
  in `amg-render` (its RND-07 API was enough).

*Done-when evidence* (`crates/amg-ui/tests/measure_tool.rs`, kittest + CPU picking, dev
profile, shared machine):
1. Corpus script (`phase1_measure_script_on_three_corpus_models`, LFS pointers skipped unless
   `AMG_REQUIRE_TESTDATA=1`), each step through viewport clicks; every report equals the INS-01
   API result for the same picks (`assert_eq!` on `MeasureReport`; for the hole the clicked
   chain has the aimed rim's vertex set and the same radius within 1e-9):
   - `thingi10k/232912`: hole ⌀ 36.4 mm (one click), wall 4 mm, angle 90°, volume
     19 523.404 mm³;
   - `thingi10k/36371`: hole ⌀ 19 mm, wall 1.5 mm, angle 90°, volume 23 052.347 mm³;
   - `thingi10k/1750623`: hole ⌀ 70 mm, wall 24.04 mm, angle 90°, volume 71 404.363 mm³.
2. Snapping with a synthetic camera (`inspect::snap` unit tests, 1 and 2 px/pt): 7.5 px from a
   vertex → vertex, 8.5 px along an edge → edge; 4.5 px from an edge → edge, 5.5 px → face.
   In the app a click 4 px from a cube corner gives a vertex, and one away from edges a face.
3. Two 1 M-tri bodies (2 007 040 faces, Body filter, two clicks, job to the pair result):
   505 frames in 1.44 s, p50 0.43 ms, p99 0.94 ms, **max 2.6 ms**, 0 over 16 ms (`amg_ui.frame`
   spans; assert only under `AMG_STRICT_TIMING=1`). The test warms the CPU pick service's BVH
   first (tests only; the app picks on the GPU).
4. A newer selection cancels the running job (nested spheres, a long min-distance job): the
   job ended **1.9–2.5 ms** after the cancel over 4 runs (< 50 ms; strict assert under
   `AMG_STRICT_TIMING=1`), and the new selection is measured.
5. A 1/4 in cube in an inch document: rows `0.016 in^3`, `0.375 in^2` at the default
   precision 3; − gives `0.02 in^3`, + + gives `0.0156 in^3`; Copy Volume writes
   `0.0156 in^3`. The cube test checks 10 mm / 180° (opposite faces), 90° (adjacent), area
   100 mm², Alt-click single triangle 50 mm², the overlay counts, Pin and restart.

*Manual script for the owner* (real app, GPU picking): open each of the three STLs above;
press `I`; (1) click a hole's rim edge → Diameter; (2) Restart, click a face, then the
opposite face → Minimum distance with the witness line and Δ legs; (3) Restart, two adjacent
faces → Angle with the arc; (4) Restart, filter Body only, click the part → Volume; set the
document unit to inches (or open an inch part) and check the units; change precision; Copy;
Pin; Esc. Watch the frame time with the tracing profile while measuring two 1 M-tri bodies.

*Deviations / leftovers:*
- The GPU path (RND-04 `GpuPickService` + overlay drawing in `RenderViewport`) is not covered
  by automated tests here (headless kittest uses `NullViewport` and CPU picks); the manual
  script covers it.
- Changing the filter or smart toggle applies to the next pick (existing picks are not
  re-resolved).
- Units offer mm, cm, m, in, ft, µm; areas / volumes follow INS-01's `area_unit` /
  `volume_unit` (ft → in², µm → mm²).

### 2026-11-23 - INS-03 mass properties of mesh bodies (lane A)

*Landed* in `amg-features::inspect::props` and `amg-ui::inspect::props` (lane A's modules).
- **`props::mesh_mass_props` / `combine` / `MassProps`** exactly as in the Interfaces block. The
  divergence-theorem sums of note §4 are taken about the world-AABB centre, in world space
  (any finite affine `to_world`; a mirroring map flips the winding sign, so a mirrored valid
  body stays valid). Faces are cut into fixed chunks of 8192 by index, each chunk is summed
  sequentially with compensated (two-sum) accumulators, and chunk sums are merged in chunk order,
  so the result is bit-identical for any thread count. Volume-based fields are `None` with
  `not_watertight` set for: no faces, not closed-and-consistently-oriented (INS-01's cached
  `cache::oriented` check), negative volume (inverted), zero volume. Principal moments / axes
  come from a cyclic Jacobi on the 3×3 tensor (no new dependency; note §4 said "nalgebra
  internally", which `amg-features` does not have); axes are sorted by ascending moment, the
  first two have their largest component positive, the third is their cross product.
  `combine` adds areas, volumes and masses, takes the mass-weighted CoM, moves each
  `inertia_com` to the common CoM (parallel axis) and sums `inertia_origin`; density is the
  mean density; any part without volume values makes the total volume-less with a "k of n
  bodies are not watertight" reason (the area still adds); tessellated parts keep the largest
  deflection.
- **Panel** (`amg-ui::inspect::props`, `PROPERTIES_CMD` "Properties", INSPECT ▸ Inspect, SOLID ▸
  Inspect, S-key search, and the viewport context menu of a mesh body through a registered
  `ContextMenuProvider`): the selected mesh bodies, else every mesh body. One cancellable job
  "Mass properties" (`amg-jobs`, never on the UI thread) computes each body and the total;
  a changed selection, mesh, placement or material supersedes it. Rows: volume, area, density,
  mass (g, kg from 1 kg), centre of mass, inertia about the CoM and about the origin (kg·mm²),
  principal moments and axes; a warning with the reason and the "Repair the mesh first" hint for
  open meshes. Several bodies: the total plus a collapsing section per body.
- **Density** only through MAT-06: `Design::mass_material(body, &MaterialPrefs, &LibrarySet)`;
  a body without a material gets the `default_material` preference (PLA 1.24 g/cm³) and the
  text "(default material)" on its density, mass and material rows.
- **CoM glyph:** "Show centre of mass" (selection total) and, with several bodies, one toggle per
  body. Three RND-07 rings and a dot, always on top, with a "CoM" label, through the new
  `Panel::overlay` hook (S11 Interface changes 2026-11-23). No change in `amg-render`, so nothing
  to record under S10.

*Done-when evidence* (`cargo nextest run -p amg-features -p amg-ui`; bench in release on the
shared wave machine, other workers compiling):
1. 10×20×30 box under 20 random rotations and translations: volume 6000 ± 1e-9, area exact, CoM
   within 1e-9 mm, `inertia_com` = R·diag(m(b²+c²)/12, …)·Rᵀ within 1e-9 relative (Frobenius),
   `inertia_origin` within 1e-9, principal moments within 1e-9, axes orthonormal and
   right-handed (`props::tests::rotated_translated_box_matches_the_analytic_values`).
2. Icosphere r = 10, subdivisions 1–5: error of volume and of `I = 2/5·m·r²` falls ≥ 3.5× per
   level, CoM at the centre within 1e-10 (`icosphere_converges_…`).
3. Translations up to 87 m: `inertia_com` relative change < 1e-9 (`translating_a_body_…`).
4. Open cube (one face removed): area 550, volume / mass / CoM / inertia / principal values
   `None`, reason "the mesh is not closed and consistently oriented…"; an inverted cube gives
   "inverted"; the panel shows the area, the reason and the repair hint
   (`an_open_mesh_has_no_volume_based_values…`, `an_inverted_mesh_reports_a_reason`,
   `an_open_mesh_shows_the_area_and_the_reason_but_no_volume`).
5. `combine` of two boxes that form a 30×20×10 box under a rigid transform equals the whole
   within 1e-9 relative: volume, mass, CoM, `inertia_com`, `inertia_origin`, principal moments;
   the area differs by exactly the two cut faces (`combine_of_two_halves_equals_the_whole`).
6. Criterion (`benches/inspect_props.rs`, release): **1 003 520 faces 4.96 ms** median
   (< 30 ms), **9 996 980 faces 46.3 ms** (< 300 ms) with the closed-mesh flag cached. The very
   first call, which also runs the closed-and-oriented check, is **14.6 ms** at 1 M and
   **134-140 ms** at 10 M (also asserted, with the warm numbers, under `AMG_STRICT_TIMING=1` in
   release: 14.3 / 139.5 ms). To get there `inspect/cache.rs::closed_oriented` (INS-01 code, same
   result) now counting-sorts the directed edges by start vertex with atomic counters and checks
   each edge and its reverse against the short out-lists (once each); vertices of out-degree > 64
   or out-of-range indices fall back to the old sorted-edge check, kept as
   `closed_oriented_sorted` and compared with it in a unit test (closed, open, flipped,
   duplicate, non-manifold, degenerate, empty). Bit-identical result (whole `MassProps`, also
   compared through `Debug` text) with 1, 2, 3, 7 and 16 rayon threads on a 327 680-face sphere
   (`tests/inspect_props.rs::bit_identical_across_thread_counts`). The timing assert
   (`timing_budgets`) runs the 1 M and 10 M cases only under `AMG_STRICT_TIMING=1`.
7. `amg-ui/tests/properties_panel.rs`: a 1000 mm³ cube with no material shows "Mass: 1.24 g
   (default material)", volume 1000 mm³, area 600 mm², centre (5, 5, 5), inertia 0.020667 kg·mm²
   per axis; assigning built-in PETG (MAT-06 `assign_material_by_id`) shows its mass without the
   default marker.
Also: corpus `thingi10k-232912 / 36371 / 1750623` volumes (19 523.404 / 23 052.347 /
71 404.363 mm³) equal the MESH-02 analysis volume or INS-01's body volume within 1e-9
(skipped for un-fetched LFS pointers unless `AMG_REQUIRE_TESTDATA=1`).

*Deviations / leftovers:*
- The panel shows lengths in mm and masses in g / kg; the document display unit is not applied
  yet. `MaterialPrefs` is the default (no preference store in the UI yet), and only the built-in
  library is searched for the default material, so a user-library default is not seen.
- A body placed several times shows the properties of its first placement; the INS-10 totals
  for assemblies / occurrences are not part of this WP.
- The GPU drawing of the glyph (RenderViewport) is not covered by automated tests (headless
  kittest uses `NullViewport`): the tests check the overlay list.

### 2026-11-23 - INS-09 Section Analysis tool + persistence (lane A)

*Landed* in `amg-features::inspect::doc` (new), `amg-features::inspect::section`
(`is_closed_oriented`, additive) and `amg-ui::inspect::{section, section_tool}` (new), with
small additive framework hooks in `amg-ui` (S11 Interface changes 2026-11-23: per-document view
layers, `ViewportFrame::sections`, per-body section style in the scene adapter, the `closed` flag
of mesh display meshes). No change in `amg-doc` or `amg-render` (S10 Interface changes 2026-11-23
records one open request). No new dependency.
- **Record** (`inspect::doc`), as in Interfaces: `SECTION_KIND = "inspect.section"`, v1,
  `OriginPlane`, `SectionBase`, `HatchPattern`, `HatchStyle` (default: no hatch, 8 px, π/4),
  `CapColor`, `SectionScope`, `SectionAnalysis::{to_record, from_record, plane}`,
  `section_migrate`. Additive: `SectionAnalysis::{new, validate, base_plane, add_command,
  command}`, `delete_command`, `analyses(design)`, `next_name` ("Section N"), `combine(items,
  resolve) -> Combined { planes, owners, dropped, fallback }` (visible ones in order, at most 6),
  `is_kept`, `SectionScope::covers`, `OriginPlane::{ALL, plane, name}`. `from_record` checks the
  kind and the version (0 or newer → error, older → `section_migrate`), denies unknown fields and
  validates finiteness and the base frame (a NaN would be stored as `null`).
- **Layer** (`amg-ui::inspect::section::SectionLayer`, a `DocLayer`): every frame it decodes the
  records (only when the design revision changed), applies the open dialog's draft (it replaces
  the edited record or joins as a new one), combines the visible ones and hands RND-06 the planes
  (caps on, hatch from the record) plus the per-body style: bodies covered by some used analysis
  are clipped, with the first covering uniform cap colour. The **caps job** ("Section caps",
  `amg-jobs`) runs INS-02 `section_mesh` over the mesh bodies in scope with all planes; any change
  of planes, bodies, meshes or placements cancels it and starts a new one (supersede). Once its
  result matches the current inputs, its outlines (dark) and open curves (red) are drawn as RND-07
  polylines (`XRay` depth) and its stats are summed per analysis (`SectionSnapshot` /
  `AnalysisStats`: area, perimeter, loops, open curves, extent, bodies).
- **Dialog** (`SectionTool`, `SECTION_CMD` "Section Analysis", INSPECT ▸ Inspect pinned, SOLID ▸
  Inspect, S-key search): name; base XY / YZ / XZ or *Pick face* (a click grows the coplanar
  region with `grow_planar_region` and fits a plane with `fit_plane_faces`, as a job; a
  preselected mesh face does the same); offset as an expression (`ExprInput`, length, parameters
  allowed), a slider over the scene extent along the base normal and − / + 1 mm; tilt X / Y
  (degrees); flip; hatch None / Lines / Cross; cap colour body / uniform (colour picker); bodies
  all visible / listed (clicks toggle bodies, preselected bodies fill the list); visible; live
  stats. OK → one `AddExt` (new) or `SetExt` (edit) batch; Cancel / Esc → nothing, and the draft
  disappears. The draft's plane is shown as a dashed translucent square.
- **Browser** (UI-07 provider): an "Analysis" folder at the root (only when there is an analysis)
  with one renamable row per record and its eye; eye → hide / show, rename, double-click and
  "Edit Section Analysis" → the dialog on that record, "Delete" → `SetExt { record: None }`; each
  one undo step. Rebuilt on `ExtChanged` of the kind.
- **Panel** "Section Statistics" (`SECTION_STATS_CMD`, right dock): per applied analysis its rows,
  the "body is not closed: N open section curves" warning, "Updating caps…" while stale, the
  analyses beyond 6 and unreadable records.

*Done-when evidence* (`cargo nextest run -p amg-features -p amg-ui`: 209 + 199 pass; kittest with
the CPU scene backend and CPU picking, test profile, shared machine):
1. **One undo step each, save / load byte-identical.** `amg-features/tests/inspect_section_doc.rs`:
   create / edit / hide / delete each add exactly one undo entry; undo and redo walk back and
   forth through equal records. Two records (one with every field set, odd floats such as
   0.1 + 0.2, tilt 1e-7) save → load → save: `design.json` and the whole `.amg` archive are
   byte-identical and decode to the same values. In the app (`amg-ui/tests/section_tool.rs`): OK
   of the dialog is one step, Esc after edits none; browser hide, rename, edit (double-click →
   dialog → OK) and delete are one step each, and undo restores the previous record; the Phase 1
   script saves, closes and reopens with the same record, planes and area.
2. **Two visible analyses combine** (RND-09 is not done: an automated test on the combined clip
   planes and caps, plus the owner's manual check): XY at z = 5 and YZ at x = 5 on a 10 mm cube
   give two RND-06 planes whose kept region is the box corner (points checked), caps of 50 mm²
   each with every cap vertex inside the other plane's kept side (≤ 1e-9 mm), equal to INS-02 on
   the same planes; hiding one gives one 100 mm² cap.
3. **Timing** (`timing_slider_drag_on_a_1m_tri_body`, 1 003 520-face benchmark sphere, a 120-step
   kittest drag of the offset slider; CPU side, kittest has no GPU): 139–146 frames, UI-thread
   frame p50 0.39–0.42 ms, p99 0.73–1.08 ms, **max 0.94–1.12 ms**, 0 over 16 ms; 25 caps jobs, 24
   of them superseded; the caps of the final position were ready **15.2–20.3 ms** after the last
   change (24–37 ms after the release, including the test's polling). Asserted (< 16 ms frames,
   ≤ 100 ms catch-up) under `AMG_STRICT_TIMING=1`: passed 3 of 3 runs. The GPU side of the drag is
   RND-06's clip; its bench (owner RTX 5060 Ti, 5 M tris, one plane) is 1.92 ms wall p50 per
   frame (S10 RND-06 log), not re-measured here.
4. **Phase 1 script**, automated part (`phase1_script_on_a_synthetic_stl`, and
   `phase1_script_on_a_corpus_stl` on thingi10k/232912, skipped for an LFS pointer unless
   `AMG_REQUIRE_TESTDATA=1`; ran with it): import STL → Section Analysis → offset "10 mm" → the
   area shown equals INS-02's on the same plane (cube 400 mm²; 232912: 582.030 mm²) → Flip →
   Lines hatch (same area) → OK → Save As → Close → Open: record, planes and area unchanged, and
   the row is in the Analysis folder. The visual part is the owner's manual script (report).

Also tested: per-body scope and uniform cap colour reach the instances (`sectioned`,
`cap_color`); a picked top face gives the base z = 10 / +Z; an open cube reports 1 open curve and
0 area, and the panel shows the warning; the offset expression `0.25 in + 3.65 mm` gives 10 mm.

*Deviations:*
- `amg-doc` has no extension-registration table (S01 `ExtRegistration`), so the version check and
  `section_migrate` run in `from_record`, as for `am.print_setup`; there is no `inventory`
  registration.
- The displayed caps are RND-06's ray–plane caps of closed meshes, because RND-06 cannot draw CPU
  cap meshes (request under S10 Interface changes). For them to appear at all, mesh display
  meshes now carry `closed = is_closed_oriented` (they were always open before). The INS-02 caps
  (the job) give the statistics, the outlines and the open curves. During a drag the GPU clip and
  caps follow every frame, and the outlines and stats appear when the job catches up.
- Body scope is per body, not per analysis: RND-06 planes clip every sectioned instance, so a body
  in the scope of one visible analysis is clipped by all of them, and its caps are computed with
  all planes.
- Statistics are shown in mm / mm² (like INS-03), not in the document unit. Tilt is a degree
  `DragValue`, not an expression. Hatch spacing and angle are stored in the record (defaults 8 px,
  45°) but the dialog does not offer them.

*Leftovers:* the on-canvas drag arrow and `Ref` bases (INS-11); section-stats goldens (INS-13).
The GPU drawing of the outlines, caps and draft square is not covered by automated tests (headless
kittest uses `NullViewport`): the owner's manual script covers it, and the screenshot test of the
box-corner cut waits for RND-09.

### 2026-11-25 - INS-10 properties on solids and assemblies, component colours (lane A)

*Landed* in `amg-features::inspect` (`props`, new `doc::assembly`) and `amg-ui::inspect`
(`props`, new `colors`), with small additive hooks in the `amg-ui` framework (S11 Interface
changes 2026-11-25). `amg-brep` is used only through `BrepKernel::mass_props` and public `Shape`
methods; `amg-doc` only through its public API. No change in `amg-render`, so nothing to record
under S10. No new dependency.
- **Solids** (`props::solid_mass_props`): S02's adaptive `mass_props` in the shape's own space
  (inertia scaled by the density), then `props::transform_mass_props` for the placement (rigid or
  mirrored: `R·I·Rᵀ`, parallel axis for the origin tensor; scale is `NonRigidTransform`). A shape
  without a solid, or with no enclosed volume, gives its area and a reason, like an open mesh.
  Additive `InspectError::BackendUnavailable` ("backend unavailable") without OCCT.
- **Mixed selections** (`props::{PropsGeom, PropsItem, items_mass_props}`): mesh and solid
  instances in one run; one failing body gives its own error and the others are still measured.
  A solid shown several times is integrated once. `props::group_totals` sums per group.
- **Assemblies** (`doc::assembly`): `selected_instances` (body instances, occurrences, or every
  instance when nothing measurable is selected), `scopes_of` and `occurrence_name`. An
  **occurrence total** is the subtree below one occurrence path; a **component total** sums the
  component's subtree over all its placements (the root component equals the whole design). Both
  cover the selected instances only, in world space.
- **Panel:** results come from the same `amg-jobs` job "Mass properties". Instances are listed per
  body and occurrence ("Body 3.0 in Part:2"), followed by the occurrence and component totals
  when the design has occurrences. Bodies that cannot be measured are named with the reason, and
  the totals say how many they leave out. The context menu offers Properties on mesh and solid
  bodies and on components.
- **Display Component Colours** (INSPECT / SOLID ▸ Inspect, Shift+N, and a checkbox in the
  panel): a per-document view flag, not saved and not on the undo stack. A `DocLayer` gives each
  component's bodies one colour (golden-ratio hues in component id order) through
  `LayerOut::body_tints`; opacity is kept, and switching it off restores the instance materials.

*Done-when evidence* (`cargo nextest run -p amg-features -p amg-ui`: 475 pass, 3 skipped;
`cargo nextest run -p amg-features --features occt`: 224 pass, 1 skipped; OCCT 8.0.1; clippy
`-D warnings` clean with and without `amg-features/occt`). Solid tests are in
`amg-features/tests/inspect_props_solids.rs`, panel and colour tests in
`amg-ui/tests/properties_assembly.rs`.
1. **Box, cylinder, sphere within 1e-9 relative** (frame tilted off every axis, also through a
   rigid and a mirrored placement; `box_cylinder_and_sphere_match_the_analytic_values`). Worst
   relative errors (volume / CoM over 50 mm / inertia tensor): box 0 / 1.0e-16 / 1.1e-15,
   cylinder 4.8e-16 / 7.1e-17 / **1.1e-11**, sphere 4.7e-16 / 3.6e-17 / 4.1e-16. Area, tensor
   about the origin and each principal pair (residual) are also checked at 1e-9.
2. **Mesh vs solid within the tessellation bound** (`a_fine_tessellation_agrees_within_the_deflection_bound`,
   deflection d = 0.002 mm, 0.1 rad; bounds: volume and area A·d, CoM A·d·R/(V − A·d), inertia
   entry ρ·A·d·R²). Cylinder r 5 h 12 (628 triangles): volume 0.248 ≤ 1.068 mm³, CoM 1e-15 ≤
   9.0e-3 mm, inertia 7.7e-9 ≤ 8.3e-8 t·mm². Sphere r 7 (34 984): 0.607 ≤ 1.232, 2.2e-5 ≤ 6.0e-3,
   2.6e-8 ≤ 7.5e-8. Torus 10 / 3 (64 008): 0.917 ≤ 2.369, 8.9e-15 ≤ 1.7e-2, 1.3e-7 ≤ 5.0e-7.
3. **Two-occurrence assembly by the parallel-axis rule within 1e-9** (a 10×20×30 part placed
   twice, off-axis; total, occurrence totals and component totals against the hand-built sum).
   Total volume / CoM / inertia: mesh 0 / 3.6e-17 / 7.6e-17, solid 1.5e-16 / 5.3e-17 / 1.1e-16.
4. **Component colours applied and restored** (`component_colours_are_applied_per_component_and_restored`,
   `the_colour_command_and_the_panel_checkbox_share_the_state`, CPU scene backend): one colour per
   component and different between components, opacity 0.5 kept, a body added while on gets its
   component's colour, off restores every instance material exactly, no undo entry, another
   document is not coloured.

Also tested: selections (instance, occurrence with nested children, empty occurrence, invalid
path), a solid without geometry next to a mesh ("backend unavailable" without OCCT), a surface
body, non-rigid placements, cancellation, recompute after an occurrence move.

*Deviations / leftovers:*
- Colours replace the base colour in the UI scene adapter, not through RND-03 appearance
  overrides (the adapter does not apply body appearances yet). Solid bodies are not displayed
  before UI-22, so only mesh bodies show colours; the GPU drawing was not checked by eye.
- No automated UI test measures a real B-rep solid: `amg-ui` tests build without OCCT. The
  solid path is tested in `amg-features`; the panel is tested with a solid that has no geometry.
- A mesh body is integrated once per placement (a solid once in total). The panel gathers its
  inputs every frame it is drawn, O(instances). Neither was benchmarked.
- A kernel `mass_props` call cannot be cancelled midway (1.8 s on BREP-09's perforated plate).
- Units are still mm / g, and only the built-in material library is searched (as INS-03).


### 2026-11-25 - CON-03 reference resolution (lane A)

*Landed* in `amg-features::construct` (no change outside the module and this spec; no new
dependency; `amg-doc`, `amg-brep`, `amg-sketch`, `amg-mesh` only through their public APIs):
- `resolve` (+ `resolve/brep.rs`, `resolve/sketch.rs`): `resolve_input` and `resolve_in`
  (signatures as in Interfaces) over one resolver for:
  - origin entities and construction geometry;
  - B-rep faces: `Plane` (normal out of the material), `Cylinder`, `Cone`, `Sphere`, `Torus`
    with the kernel's exact parameters; B-spline and other surfaces as a `SurfaceEval` adapter;
  - B-rep edges: `Segment`, `Circle` (with its arc range); elliptic and B-spline edges as a
    `CurveEval` adapter; `context_plane` = the first planar face next to the edge (a seam edge
    of a curved face has none). B-rep vertices: `Point`;
  - sketch curves and points mapped by `SketchGeom::plane`, which is also the `context_plane`;
    ellipses and splines as `CurveEval`;
  - mesh face groups: `fit_plane_faces`, accepted if every vertex is within
    `MeasureOpts::planar_tolerance` (1e-3 mm), else "the face group is not planar";
  - `EntityRef::InContext` (nested too): the occurrence path moves the result. In a recompute the
    path starts at the context component and uses the captured positions; any other reference
    stays in component space (S06 request of 2026-11-08).
  - Bodies and profiles are rejected.
- `curves::FreeCurve` (`CurveEval` for 3D B-splines, ellipses and sketch curves): analytic or
  de Boor derivatives, arc length by 8-point Gauss-Legendre per piece, safeguarded Newton for
  `param_at_length` and `closest_param`.
- **Health.** A fingerprint-only match is exactly one warning (DOC-06 records it for topological
  references; the feature adds none of its own then). A reference that does not resolve is an
  error with that reference in `Diagnostic.entities`; a construction that fails on its geometry
  (parallel, collinear, wrong kind) highlights all its references.
- **Hole orientation** (CON-01/02 leftover): for a cylinder, cone, sphere or torus face whose
  normal points towards the axis or centre, "tangent at point" and both perpendicular axes now
  point out of the material. "Tangent at angle" keeps the note §6 sign (set by the reference
  plane).

*Done-when evidence* (`tests/construct_resolve.rs`, module `solid`; part: a 40 × 30 × 10 box
with a Ø12 through hole from a sketch and `solid.extrude`; OCCT 8.0.1):
1. All six planar faces resolve to a `Plane` with the outward axis normal and every face vertex
   on it, within 1e-9.
2. The hole face resolves to a `Cylinder` with radius == 6.0 (bit-equal) on the axis through
   (15, 12) within 1e-9.
3. Both circular edges resolve to a `Circle` with radius == 6.0, centre within 1e-9, full circle,
   context plane = the adjacent top or bottom face.
4. A sketch line on a construction plane z = 7 resolves to the straight form `RefGeom::Segment`
   (read as a line by `math::line_of`) with `context_plane` == the sketch plane; "plane at angle"
   uses it as the zero plane.
5. A plane offset 5 mm from the top face is at z = 15, then 30 and 8.5 after the extrude distance
   goes 10 → 25 → 3.5 mm (within 1e-9, health `Ok`).
6. Deleting the sketch circle removes the hole face: the axis through it is an error with cause
   `Resolve(NotFound)` and `Diagnostic.entities == [ref]`.

Also tested: boss against hole orientation; cone, sphere, torus, cylinder and planar faces,
also mirrored (left-handed frames); arc edges against their circle, elliptic and B-spline edges against the kernel's
tessellation; a B-spline face; planar, curved, fingerprint-only and lost mesh groups; sketch
arc, circle, ellipse, spline and points; occurrence paths in tools and in a recompute that
follows a moved occurrence. `cargo nextest run -p amg-features`: 246 pass, 1 skipped; with
`--features occt`: 295 pass, 1 skipped; clippy `-D warnings` clean in both; fmt clean.

*Additions to the Interfaces block (additive, all in `construct`):*
- `resolve::{resolve_input_oriented, resolve_in_at, resolve_plane_input}`. `resolve_in_at` takes
  the occurrence path of the context component (`resolve_in` is the empty path), which gives
  tools the component transform of origin entities and of references picked in an occurrence.
- `InspectResolveError` is `#[non_exhaustive]` and gains `Missing(String)` and
  `Geometry(String)`.
- `ConstructInputs::{resolve_oriented, records_warnings}` with defaults, so `ResolvedRef` keeps
  its fields.
- `curves::FreeCurve`.

*Deviations:*
- Done-when 4 says "a `Line`": the result is `RefGeom::Segment`, as the `RefGeom` docs define
  for sketch lines. An infinite `Line` would lose the ends and be refused as a path.
- Offset, parabolic, hyperbolic and other special edges (`Curve3::Other`) are refused rather
  than approximated: `amg-brep` has no evaluator for them (S02 request below).
- No golden file: resolution makes no new geometry, and the expected values are analytic.

*Leftovers:*
- `SurfaceEval` evaluates through the default kernel (it must own a `'static` handle).
- A reference whose whole body or sketch is gone fails in the engine before `compute`, so that
  diagnostic names no entity (S01 request below).
- `SketchFeature` still refuses planar-face planes; S03 can use `resolve_plane_input`.
- INS-07 / INS-11 use `resolve_in_at`; CON-04 does the UI and `display`.

### 2026-11-26 - CON-04 construction UI (lane A)

*Landed* (no new dependency, no new icon file; `amg-doc` and the CON-01..03 math only through
their public APIs):
- `amg-features::construct::display`: `display_extent` (signature as in Interfaces, note §6),
  `ConstructionDisplay` (+ `center`, `corners`) and `placed` (component space → occurrence).
  Without visible bodies a plane is centred at its own origin and an axis at its own point, both
  20 mm (the note does not say).
- `amg-features::construct::dialog`: one UI-05 `DialogRegistration` per feature kind, with a
  "Type" chooser over the 20 variants (`VARIANTS`); only the chosen variant's inputs show. Each
  input is a selection field plus, where origin entities fit, a "<input> from" chooser ("Picked
  geometry" or an origin entity; "Default" for the zero plane of "at angle"). `variant_values`
  fills the inputs from the preselection by kind. Manipulators: the offset arrow and the angle
  ring, only for origin and construction bases (`anchors` runs on the UI thread, so it makes no
  kernel query).
- `amg-ui::construct`: the 20 commands (`COMMANDS`) in SOLID ▸ Construct, SURFACE ▸ Construct
  and S-key search, none pinned (the shell snapshots are unchanged); `ConstructionLayer` draws
  each visible construction plane / axis / point, once per visible occurrence, as RND-07
  overlays with the geometry's pick id as handle, draws the dialog's preview (unpickable) and
  feeds the CPU pick service; "Delete" on the browser's construction rows; `base_plane`,
  `world_ref`.
- Browser: the "Construction" and "Origin" folders are UI-07's. The construction eyes now hide
  the drawn and picked geometry.
- Section Analysis (`amg-ui::inspect`): a construction plane is picked or preselected as the
  base and stored as `SectionBase::Ref`; the section follows the plane, and a lost plane falls
  back to the stored one. B-rep faces as `Ref` bases and the fallback warning stay with INS-11.

*Done-when evidence* (`cargo nextest run -p amg-ui -p amg-features`, default and with
`amg-ui/occt,amg-features/occt`, OCCT 8.0.1; clippy `-D warnings` clean in both):
1. **20 variants, menu and S-key search, edit, delete, undo:**
   `every_variant_is_created_edited_deleted_and_undone` (`amg-ui/tests/construct.rs`) creates
   each from the Construct menu, checks one undo step, undo and redo, edits it in its dialog,
   deletes it, undoes and redoes each step, and creates it again from S-key search. With OCCT
   all 20 nodes are `Ok`; without it the four variants that take a face use a reference that
   cannot resolve (node error; deleted from the timeline).
2. **`display_extent`:** unit tests in `construct::display` (projected centre, 1.2 × the extent
   in the plane frame, 20 mm minimum, 1.2 × diagonal for axes, empty bounds, point, placement).
3. **Sketch plane and section base:** picked in the viewport with Create Sketch and with Section
   Analysis (also preselected); both follow an offset edit (sketch z 15 → 40; section z 25 →
   12, cap area 400 mm²). A GPU test (skipped without an adapter) picks a plane, an axis and a
   point through their overlay handles with `GpuPickService`; run here on an RTX 5060 Ti, DX12.
4. **Manual script**, automated with OCCT
   (`offset_plane_sketch_extrude_edit_the_offset_and_the_extrude_follows`): offset XY 10 mm →
   sketch on it → rectangle → extrude 10 mm → offset 30 mm: the solid spans z = 30 .. 40 mm.
   The same test picks a solid edge and face in the viewport as construction inputs. The run in
   `cargo app` is the owner's check.

*Deviations:*
- Origin planes, axes and the origin point are not `EntityRef`s, so they are chosen in the
  dialog, not picked, and Origin geometry is not drawn.
- The three generated `feature.construct.*` commands ("Construction Plane" / "Axis" / "Point",
  needed for editing) also appear at the end of the Construct menu. Every variant's dialog is
  titled after its kind; the variant is in "Type".
- Existing icons are reused (one per kind).
- In the automated script the rectangle is added with `EditFeature` (the sketch tools have
  their own tests).

*Leftovers:*
- The single construction bit of `amg_ui::select::EntityFilter` cannot tell planes from axes
  and points: a plane in front of an edge is picked first even for a line input (the feature
  then reports the wrong kind). Hide it with its eye, or pick from another angle.
- Sketch curves and points cannot be picked in the viewport yet (only whole sketches), so the
  construction dialogs cannot take them from the user; B-rep vertex picking needs the display
  side (S10); mesh face groups cannot be picked as inputs either. The variants that need points
  work with construction points and the origin point.
- Dialogs with several inputs do not advance to the next field after a pick.
- A construction feature in error has no browser row (the UI-07 folder lists evaluated
  geometry); edit and delete it in the timeline.
- A construction plane of a moved component picked as a sketch plane or feature input is stored
  without its occurrence path (component space); only section bases use `world_ref`.
- Window / crossing selection does not select construction geometry (S10 rectangle picks have
  no handles). The display layer's per-frame cost is not benchmarked.


### 2026-11-26 - INS-07 measure on B-rep, construction, origin and sketch geometry (lane A)

*Landed* in `amg-features::inspect::measure` and `amg-ui::inspect` (no new dependency; no change in
another lane's crate or in the `amg-ui` framework; `amg-brep`, `amg-doc` and CON-03 only through
their public APIs).
- **Operands:** `Operand::Ref(ResolvedRef)` and `Operand::Brep(BrepOperand { shape, sub:
  Option<SubShape>, to_world })`, with the `OperandKind`s `Construction`, `Sketch` (a reference
  with a context plane) and `Brep{Face,Edge,Vertex,Body}`.
- **Entity results** (`measure/brep.rs`, `measure_ref`): face area and centroid, body area, volume
  and centroid from S02 `mass_props`; edge length analytic for lines and circles, else S02
  `sub_geom` (`mass_props` reports no length); cylinder / sphere face radius and circle edge
  circle straight from the analytic surface / curve; planar faces give their outward plane.
- **Distance** (`measure/pair.rs`):

  | Pair | Method | Exactness |
  |---|---|---|
  | point (free, vertex, surface, reference, B-rep) × reference geometry | closed form (`measure/analytic.rs`) | exact |
  | point × B-rep | S02 `closest_point` (boundary, also from inside) | exact |
  | line / segment / plane pairs, circle × plane | closed form | exact |
  | other curve pairs, curve × mesh | polylines (deflection ≤ 0.01 mm) | tessellated |
  | mesh × plane / line / segment | nearest corner or crossing; INS-01 engine | exact |
  | B-rep × B-rep | S02 `distance` (BRepExtrema) | exact |
  | B-rep × plane / line / segment / circle | `distance` against a finite stand-in that covers the shape's projection | exact |
  | B-rep × free-form reference curve | the curve as a polyline wire | tessellated |
  | mesh × B-rep | BREP-08 fine preset (0.01 % of the diagonal, <= 0.01 mm, 0.2 rad), INS-01 engine, `contained` | tessellated |

- **"≈":** `report_rows` prefixes `APPROXIMATE` ("≈ ") to every value that comes from a
  tessellation (distance and Δ of an approximate pair); the dialog states the deflection.
- **Measure tool** (`inspect/measure.rs`, new `inspect/targets.rs`): B-rep faces and edges are
  picked in the view, a vertex of them within 8 px wins, then edge, point, face, body by the
  dialog filter; construction geometry through CON-04's display (resolved by CON-03 for the
  occurrence clicked); sketch points and curves by intersecting the pick ray with each visible
  sketch plane; origin entities from the dialog's *Add origin* menu. New check boxes
  *Construction* and *Sketch*. 3-point circle also takes B-rep vertices, points on analytic
  edges / faces, construction and sketch points. Preselected solids, their sub-entities and
  construction geometry fill Selection 1 / 2. Measure is enabled by any mesh or solid body,
  construction geometry or sketch (Section Analysis keeps "needs a mesh body").
- Kernel queries only run in the "Measure" job: every B-rep operand except a vertex has
  `estimated_cost == Job`, and a free point on a free-form face is projected in the job.

*Done-when evidence:* (`amg-features/tests/inspect_measure_geom.rs`, OCCT 8.0.1; solids on
the identity and on a frame tilted off every axis)
1. Box 10 x 20 x 30: all 12 edge lengths, the face areas and the three parallel-face distances have
   error 0 (bound 1e-9); the face angle is 180 deg.
2. Cylinder r 6.3: face radius and both rim circle radii bit-equal; diameter row 12.6 mm.
3. Planar faces at 30 deg: errors 0 and 1.1e-16 rad (bound 1e-12).
4. Sphere r 10 with its centre 25 mm above: to a construction plane (body and face) and to a planar
   face of another solid, error 0 (bound 1e-7).
5. Construction plane to B-rep vertices and to a mesh vertex: equal (`==`) to the plane's offset
   difference, computed inline.
6. Mesh cube to the sphere (body and face), deflection 3.46e-3 mm: errors 1.27e-3, 2.17e-3 and
   1.69e-3 mm, all within it; the rows start with "≈".

Tool tests: `amg-ui/tests/measure_solid.rs` (construction, origin, sketch and mesh picks in both
builds; solid face, edge, vertex, body, rim diameter, face to construction plane, mesh to solid and
preselection with OCCT). `cargo nextest run -p amg-features -p amg-ui`: 729 pass, 3 skipped; with
`--features amg-features/occt,amg-ui/occt`: 880 pass, 3 skipped; clippy `-D warnings` clean in
both; fmt clean. No golden file (no new geometry) and no new benchmark (S05 has no budget for these
queries).

*Owner check* (`cargo app`): extrude a box; Construct ▸ Offset Plane 10 mm below XY; press `I`;
click a face of the box, then the plane beside the box. The table shows the minimum distance,
Δ and the angle; no "≈".

*Deviations:*
- Touching or overlapping solids, also one solid inside another, give distance 0 and
  `contained == None` (BRepExtrema's convention; S02 does not say which of the two it was).
- Analytic surfaces of *reference* geometry (cylinder, cone, sphere, torus, free-form) measure
  against points only (`Unsupported` otherwise). The tool picks such faces as B-rep operands,
  which are measured exactly.
- Smart selection does not apply to solids (a B-rep face is already whole; no tangent chains).
- Radii and circles of B-rep faces and edges are read from the S02 analytic surface and curve
  (the values CON-03 puts into `RefGeom`), without building a naming reference. Cylinder and cone
  faces give no axis direction, so there is no angle to them; cone and torus faces give no radius.
- A sketch entity picked inside a plane is chosen over a face at or behind it; the plane-space
  distance (not the screen distance) is compared with the pixel radius.
- Every sketch that is not hidden can be picked, also its points, which the view does not draw
  for finished sketches.

*Leftovers:*
- Sketch entities and B-rep vertices have no hover highlight from the pick service (sketch
  entities show their marker and polyline once picked).
- In a design with both mesh and solid bodies the pick filter includes edges, so hovering a mesh
  edge may show no snap marker (clicking works).
- S02 `distance` and `mass_props` can't be cancelled midway (checked before and after).
- `amg-ui` tests that need real solids run only with `--features occt`.

### 2026-11-26 - INS-11 section analysis on solids and reference bases (lane A)

*Landed* in `amg-features::inspect` and `amg-ui::inspect` (no new dependency; no change in another
lane's crate or in the `amg-ui` framework; `amg-brep`, `amg-doc`, CON-03 and `amg_ui::manip` only
through their public APIs).
- **Solid caps** (`inspect::section::{tessellate_solid, section_quality}`): a solid body is cut on
  its welded BREP-08 tessellation (`TessQuality::export`: 0.01 % of the diagonal, at most 0.01 mm,
  0.2 rad) in component space, then goes through `section_mesh` like a mesh body. In the app each
  shape is tessellated in its own "Section tessellation" job, which plane changes do not cancel,
  and the mesh is kept while the shape is unchanged; the "Section caps" job starts when every
  solid in scope is ready. Surface bodies report open curves. Section Analysis is now enabled
  and preselectable for solid bodies.
- **Reference bases** (`inspect::doc::base::{resolve_base, ResolvedBase, BaseError,
  is_construction}`): construction planes (resolved every frame) and planar B-rep faces (CON-03,
  in a "Section reference" job after each recompute); curved faces are refused (`NotPlanar`).
  *Pick face* or a preselected face stores `SectionBase::Ref` with a `TopoRef` (wrapped in
  `InContext` for a face seen in an occurrence).
- **Fallback.** A base that no longer resolves keeps cutting and raises a warning: a toast, the
  Section Statistics panel and the dialog. A face keeps the **last plane it resolved to** while
  the document is open; the record is not edited (no hidden undo step), so after reopening the
  plane stored at the last OK is used. OK in the dialog stores the kept plane. A construction
  plane falls back to the stored plane, as CON-04 landed and tests. A fingerprint-only face match
  is followed, with a different warning.
- **Manipulator:** a UI-06 arrow along the base normal, on the section plane over the middle of
  the scene. Dragging writes the offset field in the document's unit (`Ctrl` snaps, `Esc`
  restores); the field, slider and +/- move the arrow. Hidden while a base is being picked.
- Caps are now computed for every visible placement of a body (before: the first one only);
  `AnalysisStats::bodies` counts bodies, not placements.

*Done-when evidence* (OCCT 8.0.1; test profile, shared machine):
1. **Watertight on solid parts** (`amg-features/tests/inspect_section_solids.rs::
   section_caps_of_solid_parts_are_watertight`, `AMG_REQUIRE_TESTDATA=1`): 25 solid parts (9
   `testdata/brep` fixtures, 12 solids of 9 STEP fixtures, 4 kernel-built), 720 166 triangles,
   3 seeded random planes + vertex + edge + 3 axis planes = 200 cuts (192 with a cap):
   **200 / 200 closed, manifold, oriented**, no exception. `cap_areas_match_the_analytic_sections`
   checks a cylinder's area against the deflection bound, also placed.
2. **Construction plane follows a parameter edit:**
   `a_construction_plane_base_follows_a_parameter_edit` (features) and
   `a_construction_base_follows_a_parameter_edit_and_warns_when_deleted` (app: 25 -> 12 mm, cap
   400 mm^2).
3. **Deleted base face keeps the last plane + warning:**
   `a_face_base_follows_its_face_and_stops_resolving_when_it_is_deleted` (features) and
   `a_solid_face_base_follows_its_face_and_keeps_the_last_plane_when_deleted` (app: boss face
   16 -> 22.5 mm, boss deleted: the plane stays at 22.5 - 2 mm, warning in toast, panel and
   dialog; undo clears it). `a_face_in_a_placed_component_is_cut_where_it_is_seen`.
4. **Manipulator <-> offset field:** `the_offset_arrow_and_the_offset_field_follow_each_other`.

`cargo nextest run -p amg-features -p amg-ui`: 754 pass, 3 skipped; with
`--features amg-features/occt,amg-ui/occt`: 936 pass, 3 skipped; clippy `-D warnings` clean in
both; fmt clean. Existing tests and shell snapshots are unchanged.

*Deviations / leftovers:*
- Cap areas of solids are those of the tessellation (not marked "approximate" in the panel). The
  tessellation of the 262 k-triangle perforated plate takes 16 s (all other test parts < 0.4 s,
  test profile): the GPU clip follows at once, the geometric caps and statistics after that.
  Sharing the display or export (`TessCache`) tessellation could remove it.
- The last resolved face plane is not persisted (above). Persisting it needs a document change
  that is not an undo step (lane E).
- The browser "Analysis" row shows no warning badge: browser providers cannot read view layers
  and are rebuilt only on record changes.
- The arrow has no heads-up value box (the UI-05 dialog's is private to it).
- No golden file (no new geometry; expected values are analytic) and no new benchmark (no S05
  budget for tessellation).
- *Owner check* (`cargo app` with the `occt` feature): Construct ▸ Offset Plane 10 mm above XY;
  extrude a box through it; INSPECT ▸ Section Analysis, *Pick face*, click the plane; drag the
  blue arrow and watch the offset field and the caps follow; type an offset and watch the arrow
  move; OK; edit the plane's offset.

### 2026-11-28 - Owner decisions (INS-11 face-based sections)
- The session-only fallback plane of a section whose base face was deleted is not enough: the owner wants it saved. New WP **INS-14** (persist the last resolved plane in the `.amg`), P1, Phase 2.

### 2026-11-29 - INS-14 saved fallback plane of face-based sections (lane A)

*Landed* in `amg-features::inspect::doc` and `amg-ui::inspect` (no new dependency; one additive
`amg-ui` framework hook, see Interface changes; no change in `amg-doc`).
- **Record:** optional `SectionAnalysis::last_resolved`, the newest plane the reference base
  resolved to, stored only when it differs from the base's `last`. It replaces `last` as the
  fallback (`base_plane`). Format rule of S01: additive and defaulted, so `SECTION_VERSION` stays
  1 and `FORMAT_VERSION` is unchanged; unset, it is not written, so older records load and re-save
  byte-identically. It sits on `SectionAnalysis` (which denies unknown fields), not inside
  `SectionBase::Ref`, so an older build reports a record that has it as unreadable instead of
  silently dropping it. `SectionAnalysis::keep_resolved` sets or clears it.
- **Saving:** `SectionLayer::prepare_save` writes the plane into the snapshot that goes to the
  file. No undo step, and the open record is not edited. The layer now keeps the resolved planes
  for the whole session, also when a section is deleted, so undoing the delete keeps the plane.
- **Re-pick / OK:** the dialog starts at the fallback plane, puts the current plane into `last`
  and clears `last_resolved`.
- Construction-plane bases are unchanged (stored plane, CON-04).

*Done-when evidence:*
1. Save -> load keeps plane and warning:
   `amg-ui/tests/section_solids.rs::solid::a_deleted_base_face_keeps_its_plane_after_save_and_reopen`
   (OCCT; face 16 -> 22.5 mm, boss deleted, saved, reopened twice: cut at 22.5 - 2 mm with the
   "base face is gone" warning); without OCCT,
   `a_lost_base_is_cut_at_the_plane_saved_in_the_file`.
2. Re-picking clears it: the same OCCT test (slab top picked: no `last_resolved` in the draft or
   the saved file, `last` = 10 mm).
3. Older files load unchanged:
   `amg-features/tests/inspect_section_doc.rs::a_record_without_a_last_resolved_plane_loads_unchanged`
   (literal INS-11 record: same data and version, byte-identical re-save) and the `old` case of
   `a_lost_base_is_cut_at_the_plane_saved_in_the_file`.

`cargo nextest run -p amg-features -p amg-ui` with `--features amg-features/occt,amg-ui/occt`:
1085 pass, 3 skipped. Default features: 824 pass, 3 skipped (an earlier run had one failure in
`shell::job_notifier_wakes_the_ui_within_one_frame`, a repaint-timing test, on a loaded
machine; it did not recur). fmt and clippy `-D warnings` clean (workspace all targets; both
crates with `occt`).

*Leftovers:*
- The crash-recovery journal snapshots the open design, so a recovered document falls back to the
  record's stored plane.
- A save made before the "Section reference" job of the newest recompute finished stores the
  previously resolved plane.
- Only the app writes the plane; headless saves keep whatever the file already had.

### 2026-11-29 - Owner feedback: origin not displayed
- The CON-04 deviation (origin planes, axes and point are not `EntityRef`s, so they are chosen in the dialog only and not drawn) is visible to the owner as "origin is not being displayed". New **CON-05** (P1, Phase 3 lane A): draw the origin, follow the browser eyes, make it pickable through an additive `EntityRef::Origin` (S01 Interface change).

### 2026-11-29 - CON-05 origin display and picking (lane A)

*Landed* (no new third-party dependency, no new icon):
- **S01 (`amg-doc`, lane E), additive:** `OriginItem` (`Point`, `XAxis`, `YAxis`, `ZAxis`,
  `XYPlane`, `YZPlane`, `XZPlane`; `ALL`, `is_plane`, `is_axis`, `geom`) and
  `EntityRef::Origin(OriginItem)`: the origin of the context component (through `InContext`, of
  the component the path ends in). Details under S01 Interface changes 2026-11-29.
  `amg_features::construct::OriginEntity` is now a re-export of `OriginItem` (same variants, same
  serde form), so a picked origin and one chosen in a dialog are the same value.
- **Resolution never fails:** CON-03 `resolve_entity` returns `math::origin_geom` for
  `EntityRef::Origin` (placed by the occurrence path); sketch planes (`PlaneInput::Ref(Origin(..))`),
  SK-09 projection (origin point / axes like construction geometry), `inspect::doc::base`
  (`is_construction`) and the dialog filters (`EntityFilter::admits`, `Accepts::fits`) take it.
  A construction dialog stores a picked origin entity as `RefInput::Origin` (as the "from"
  chooser does).
- **Display** (`amg-ui::construct::ConstructionLayer`): the root component's point, X / Y / Z axes
  (red / green / blue) and XY / XZ / YZ planes (in their normal's colour), sized with
  `display_extent` over `origin_bounds` (the cube about the origin that holds the visible bodies,
  so they are centred at the origin and reach past every body; 20 mm without bodies). Drawn
  planes, then axes, then the point, all `DepthMode::Test`, plane fill alpha 0.12 (RND-07 writes
  no depth for a translucent fill); `origin_style` holds the styles. The overlays go to the new
  `LayerOut::background` list: the view draws it under everything else, and it stays out of
  `tool_overlays()` (`AmalgamApp::view_overlays()` is what the view draws).
- **Visibility** (`ui.visibility`): the Origin folder eye as before (`"origin"`), plus one eye per
  item (`origin/{o,x,y,z,xy,xz,yz}`, the existing browser rows). Fusion's default: point and axes
  shown, planes not; a shown plane is recorded in the new `data.shown` field (absent from older
  records and not written while empty), a hidden point / axis in `data.hidden`
  (`origin_item_visible`, `set_origin_item_command`). The rows also select the item.
- **Picking:** `PickTarget::Origin(OriginItem)` with fixed render keys reserved at the top of the
  id range (outside `PickMap::keys`, so key counts and fresh-key tests are unchanged); each
  overlay carries its key as handle (GPU), and `SceneAdapter::origin_picks` feeds the CPU
  service. CPU ordering: the origin is never in front of what lies at the same place (point at
  its depth, axes half and planes one pick radius behind) and is not hit behind the nearest mesh
  surface (it is drawn depth tested). Selection (`SelItem`, `target_for_entity`, selection sets),
  hover, Create Sketch (a hovered origin plane gives `PlaneInput::Origin*`), the CON-04 dialogs,
  Section Analysis (an origin plane as `SectionBase::Ref(Origin)`) and Measure take it.

*Done-when evidence* (`cargo nextest run -p amg-ui -p amg-features -p amg-doc -p amg-render`,
default features: amg-ui 452 passed, 2 skipped; amg-doc + amg-features + amg-render 901 passed,
3 skipped; GPU tests ran on an RTX 5060 Ti, DX12):
1. **Defaults and the Origin eye:** `a_new_design_shows_the_point_and_axes_and_the_browser_eyes_follow`
   (`amg-ui/tests/origin.rs`): a new design draws and can pick exactly point + 3 axes; the browser
   shows `Hide O/X/Y/Z`, `Show XY/XZ/YZ`; "Show XY" adds the plane (one undo entry), "Hide X"
   removes the axis; "Hide Origin" leaves nothing drawn, nothing in the CPU pick list and no
   origin hit at the origin; undo restores. Unit tests in `browser::visibility`
   (`origin_defaults_are_fusions_and_the_folder_eye_hides_everything`,
   `records_without_shown_read_and_write_as_before`).
2. **Picked as sketch plane and construction input:** `clicking_an_origin_plane_starts_a_sketch_on_it`
   clicks the shown XY plane at (-200, -200, 0), beyond Create Sketch's own plane quads (with the
   plane hidden the same click creates nothing): the sketch is `PlaneInput::OriginXY`, `Ok`, on
   `Plane::XY`. `origin_planes_axes_and_the_point_fill_construction_inputs`: clicking the XY plane,
   the X axis and the point fills Offset Plane's "Plane", Axis Through Edge's "Edge" and Point at
   Vertex's "Point" with `EntityRef::Origin(..)`; after OK the features store `RefInput::Origin(..)`
   and are `Ok`. `measure_takes_origin_items_picked_in_the_view`; GPU:
   `gpu::gpu_picks_origin_planes_axes_and_the_point_by_their_handles` (plane, Y axis and point
   selected through their overlay handles with `GpuPickService`).
3. **Save / load, never fails:** `origin_references_survive_save_and_load_and_always_resolve`
   (`amg-features/tests/construct_origin.rs`): a sketch on `Origin(XZPlane)` and offset planes on
   `Origin(YZPlane)` / `Origin(XYPlane)` (same data otherwise: the cache key tells them apart)
   save, load to an identical design JSON containing `"Origin":"XZPlane"`, and recompute without
   the cache to the same planes, all `Ok`. `every_origin_reference_resolves_like_the_dialog_origin_entity`
   (all 7 items); amg-doc `origin_refs_serialize_compactly_and_older_refs_read_unchanged`
   (`{"Origin":"XYPlane"}`, through `InContext`; a pre-CON-05 `{"Construction":12}` reads and
   writes unchanged) and `an_origin_dependency_has_no_producer`.
4. **Never hides geometry:** `the_origin_is_depth_tested_and_its_planes_are_translucent`
   (`DepthMode::Test` for all 7 items, plane fill alpha 0.12, axis colours R / G / B; drawn in the
   view's list, not the tool's; the Origin eye empties it) and
   `the_origin_is_sized_like_construction_geometry_and_stays_behind_bodies` (40 mm cube: plane
   centred at the origin, half size 48 mm; a click on the cube's top face picks the cube and not the
   Z axis behind it; on the bottom face in the XY plane the face comes first).

Existing tests pass unchanged (fmt; `cargo clippy --workspace --all-targets -- -D warnings`
clean; the shell snapshots are unchanged).

*Deviations:*
- Measure picks origin items in the view only with its new **Origin** check box (off by default):
  with it on by default, clicks on sketch geometry lying on an origin axis would measure the axis
  (an existing INS-07 test clicks exactly there). "Add origin" works as before.
- The origin overlays are drawn into a separate background list (`LayerOut::background`) rather
  than the frame's overlay list, so tools' and panels' overlay assertions (`tool_overlays()`) are
  unchanged; that needed an additive `OverlayList::append` in `amg-render` (S10 Interface changes
  2026-11-29) and the shell viewport passing `view_overlays()`.
- On the CPU the point wins over an axis seen end-on at the origin; on the GPU the end-on axis,
  which is nearer to the camera, wins (true depth).

*Leftovers:*
- Only the root component's origin is drawn and listed; sub-component origins (Fusion shows them
  per component) are not, although `InContext { path, Origin }` resolves.
- No labels ("X", "XY") on the drawn items.
- The single construction bit of `select::EntityFilter` still cannot tell planes, axes and
  points apart (CON-04 leftover): with a plane shown, a line input still gets the axis first only
  because of the CPU ordering.

### 2026-12-03 - INS-04 interference (lane A)

*Landed:*
- `amg_features::inspect::interfere` (`mod.rs`, `mesh.rs`, `solid.rs`):
  - **Broad phase:** sweep-and-prune on x over the world boxes grown by `tolerance`
    (`broad_phase`, public, checked against all pairs).
  - **Mesh narrow phase:** the INS-01 cached BVH (`inspect::cache::derived`) of each mesh, the
    exact triangle–triangle distance (`measure::prims::tri_tri`) of candidate triangles in the
    pair's overlap box, in parallel (`par_chunks`, ordered, bit-identical on 1 and 8 threads).
    Contact within `tolerance` → contact; no contact → containment test (inner box inside the
    outer one, then the exact winding number of a vertex), giving the inner body's volume.
  - **Volume (mesh, and mesh with solid):** both meshes are first cropped to the pair's overlap
    box grown by a margin (`amg_mesh::plane_cut`, capped, up to 6 planes in body space), then
    intersected by Manifold (MESH-05); a crop that fails falls back to the whole meshes.
    Volume > `touch_volume` → `Interfering { volume }` with the region mesh, else `Touching`.
  - **Without a volume** (no Manifold in the build, open meshes, `compute_volume: false`, boolean
    failure) the pair is still classified: a crossing edge, or an inner point of a touching face
    strictly inside the other closed body (≤ 64 samples), makes it `Interfering { volume: None }`
    with `no_volume` saying why.
  - **Solid–solid:** S02 `interference` (Common) + `mass_props` → `Exact` volume, region from the
    display tessellation; no common solid → `distance ≤ tolerance` → `Touching`. Kernel calls are
    serialized (one OCCT kernel per process, a mutex).
  - **Mixed:** the solid is tessellated once per run at `(1e-4 · diag).clamp(1e-7, 0.01)` mm and
    the result is `Tessellated { deflection }`.
  - `interference_report` lists failed pairs instead of failing (the dialog shows them);
    progress 10 % for the preparation, then per pair; cancellable throughout.
- `amg_ui::inspect::interference` — **Interference** (`inspect.interference`, INSPECT ▸ Inspect
  and SOLID ▸ Inspect, own pictogram `cmd-inspect-interference`): objects field (bodies and
  components; empty = the whole design, using `selected_instances`, so occurrence placements
  apply), **Include coincident faces**, the check as the `Interference` job (re-run and
  superseded on every input change; spinner, progress bar, "Cancel check"), a summary, failed
  and skipped bodies, a striped table (#, Body A, Body B, Volume / "Touching", Create), volume
  tooltips (tessellation deflection, or why there is no volume), row click highlights the pair
  (red shared volume always on top, the other pairs dimmer, label with the volume, both bodies'
  bounds; touching pairs as orange markers), "Create bodies" check per row plus an "all" check.
  OK with checked rows: `AppCx::apply_document("Interference: create bodies", …)` — one
  transaction, one undo entry — adding per pair `mesh.combine` (intersect, keep tools, new body;
  the mesh is the target) or, for two solids, a `solid.move` copy (identity) of A and a
  `solid.combine` intersect of the copy with B (keep tools).

*Done-when evidence* (16-core dev box; `--features occt,manifold` unless noted):
- Two cubes overlapping by 2 mm → 200 ± 1e-6 mm³: mesh path (identity and two skew placements)
  max error 2.6e-13, solid path (identity, skew) 1.1e-13, mixed mesh + solid 200 ± 1e-6
  (`Tessellated`); also the dialog shows "200 mm³" for meshes and solids (kittests).
  `inspect_interference.rs::{mesh_cubes_overlapping_by_2_mm_share_200_mm3, solid::*}`.
- Face-touching cubes → `Touching` with include-coincident, omitted without (meshes: face, edge
  and corner contact, identity and rotated; solids and mesh + solid: face contact). Disjoint →
  omitted (all paths).
- 20-body random scene (16 random boxes / geodesic spheres + a face-touching and an
  edge-touching neighbour + a sphere nested in a box) matches the brute-force pair list (all
  triangle pairs, exact winding containment, convex-clipping volume oracle within 1e-6 relative)
  for seeds 1, 2, 3, 20261203: 8 touching, 29 interfering, 723 disjoint pairs in total.
- "Create bodies" is one undo step: kittest `the_dialog_lists_highlights_and_creates_bodies_in_one_undo_step`
  (mesh: +1 timeline node, new body 200 mm³, originals unchanged, one undo restores) and
  `solid::solid_pair_volume_and_create_bodies` (+2 nodes, new solid 200 mm³, one undo).
- 50 bodies × 100 k tris < 2 s: `cargo bench -p amg-features --features manifold --bench
  inspect_interference` (release): 50 geodesic spheres of 100 820 triangles, each its own mesh;
  `assembly` (45 interfering pairs with volumes) **147 ms**, `dense` (157 candidates, 85
  interfering with volumes) **195 ms**; cold first call including every BVH build 575 / 735 ms;
  classification without volumes 84 / 139 ms. Before the crop, whole-mesh Manifold
  intersections took 1.9 / 3.3 s (dev profile).
- Goldens: `tests/golden/inspect/interference_{cubes_2mm,sphere_box_cap}.toml` (the region meshes).
- Busy feedback: the whole check (> 100 ms on large scenes) is one `amg-jobs` job with progress,
  cancel and a spinner + progress bar in the dialog; "Create bodies" runs through the normal
  recompute.

*Deviations:*
- Additive API beyond the sketch (see Interfaces): `InterferenceOpts::{tolerance, keep_regions}`,
  `InterferencePair::{at, region, no_volume}`, `InterferenceReport`, `FailedPair`,
  `interference_report`, `broad_phase`, `InterferenceBody::world_bounds`.
- Mesh–mesh volume needs closed meshes on both sides; with an open mesh the pair is reported
  without a volume (reason in `no_volume`) rather than guessed.
- "Create bodies" for two solids is a `solid.move` copy + `solid.combine` intersect (S04 Combine
  has no "new body" output), i.e. two timeline nodes in the one undo step. Rows whose bodies are
  in different components or occurrences can't be created (the row says why): a feature works
  in one component's space.
- A solid without B-rep geometry in the build (no OCCT) is listed as "not checked".

*Leftovers:*
- Mesh–solid "Create bodies" tessellates the solid in `mesh.combine` (the existing MESH-27
  behaviour); no exact B-rep body from a mixed pair.
- Bodies in different components can't become a body (would need an assembly-context feature).
- No "isolate pair" view mode (Fusion dims everything else); the highlight is overlay-only.

### 2026-12-03 - INS-05 analysis fields (lane A)

*Landed:*
- `amg_features::inspect::fields` (new, `fields.rs`); all loops per vertex over a vertex →
  incident-face table (`VertexFaces`, faces in id order), chunked through rayon, so every value
  is bit-identical for any thread count; cancellable with progress.
  - **Draft:** `draft_angle` / `draft_field` / `draft_from_normals`: β = π/2 − ∠(n, pull) with
    angle-weighted vertex normals taken to world by the inverse transpose; `DraftClass`,
    `draft_class` (|β| < θ insufficient, the RND-08 shader rule), `DraftStats`,
    `DEFAULT_DRAFT` (1°).
  - **Accessibility:** `accessibility` / `accessibility_with_normals`: 0/1 per vertex; 1 when
    n·d > 0 and the ray p + ε·n + t·d (ε = `ACCESS_EPS` · bbox diagonal, in body space) hits no
    triangle of the body (`MeshSpatial::ray_cast`); `accessibility_ray` exposes the ray for
    ground-truth tests.
  - **Curvature:** `curvatures` (Meyer et al. 2003: cotangent mean-curvature normal and angle
    deficit over the mixed Voronoi area; NaN on boundary and non-manifold vertices; deficits
    below 1e-12 rad are 0) and `curvatures_from_normals` (Rusinkiewicz 2004 per-face second
    fundamental form fitted to exact vertex normals, rotated into the vertex frame, area
    weighted; for solid tessellations whose faces are separate patches); `CurvatureKind`,
    `Curvatures` (min/max from H ± √(H² − K)), `mesh_curvature`; `finite_range`,
    `quantile_range` for colour ranges.
- `amg_ui::inspect::analysis` + `analysis_tool` - **Draft Analysis**, **Curvature Map
  Analysis**, **Accessibility Analysis** (`inspect.{draft,curvature,accessibility}_analysis`,
  INSPECT ▸ Inspect and SOLID ▸ Inspect, own pictograms, S-key search). One dialog tool for the
  three: bodies (picked or preselected; none = every mesh and solid body), direction X / Y / Z /
  View with Flip (draft, accessibility), draft angle θ and gradient range, curvature type,
  automatic (2–98 % quantiles) or typed range and bands; the legend with class / accessible
  percentages, vertex count and time; spinner, progress bar and "Cancel analysis" while a job
  runs. The analysis previews live while the dialog is open (replacing the one being edited);
  OK lists it in the browser "Analysis" folder (shared with Section Analysis: eye, rename,
  double-click edit, context menu Edit / Show legend / Delete); "Show legend" opens the new
  **Analysis Legend** panel (legends of every visible analysis, with Cancel while busy); Cancel
  drops the preview.
  - `FieldLayer` (document layer, view state, not saved): computations are `amg-jobs` jobs keyed
    by body, geometry identity and quantity (direction and placement for draft / accessibility),
    superseded when nothing shows them; a cancelled one is not restarted until a setting
    changes; uploads are a second job per (computation, curvature kind), so switching the
    curvature type re-uploads without recomputing.
  - **Draft** is drawn by the RND-08 draft shader (`Analysis::Draft { pull, max_angle,
    required }`) through new per-body shading of the scene (S11 Interface changes): exact per
    pixel and per occurrence, flat faces stay flat on CAD meshes whose corner vertices are
    shared. The CPU draft field feeds the legend statistics.
  - **Curvature** (Rainbow, NaN grey) and **accessibility** (0/1, green above / red below a
    0.5 boundary) are RND-08 scalar fields (`LayerOut::body_fields`), merged with other layers'
    fields.
  - **Solids:** analysed on the scene's display tessellation (the field must match its split
    per-face vertices): its positions are rebased to f64, its exact OCCT normals drive draft
    statistics, accessibility and `curvatures_from_normals`.

*Done-when evidence* (16-core dev box, test profile = optimized + debuginfo unless noted):
- Draft on a cylinder wall along its axis: max |β| 0 rad (identity), 2.2e-16 rad (rigid
  placement); 5° frustum (24 and 256 segments, identity / rigid / reversed pull) 5° within
  3.1e-14° away from the caps (`inspect_fields.rs::draft_on_a_cylinder_wall_along_its_axis_is_zero`,
  `draft_on_a_5_degree_frustum_is_5_degrees`).
- Accessibility from +Z of a voxel block with a blind pocket and an undercut slot (1858
  vertices): pocket floor accessible, slot faces not, 302 accessible, 0 differences from a brute
  Möller–Trumbore ray cast over all triangles; also from other directions
  (`accessibility_of_a_pocket_and_an_undercut_matches_ray_cast_ground_truth`).
- Icosphere r = 10, level 6 (40 962 vertices): mean H 0.100000 (worst vertex 0.000 %), Gaussian
  0.0100007 (worst 0.009 %), min / max 0.1 (0.000 %); jittered plane: max |curvature| 6.8e-15,
  boundary NaN (`curvature_on_an_icosphere_r10_level6`,
  `curvature_of_a_plane_is_zero_and_boundaries_are_nan`).
- 1 M vertices (998 562 vertices, 1 997 120 faces): see the bench line below; the test
  `one_million_vertex_timings` measured curvature 68.4 ms, draft 50.3 ms,
  accessibility (BVH included) 86.6 ms.
- `cargo bench -p amg-features --bench inspect_fields` (release, geodesic sphere 998 562
  vertices): curvature (mean + Gaussian) **48.5 ms**, min / max 50.0 ms, curvature from normals
  75.5 ms (budget 200 ms); draft 35.7 ms; accessibility **78.7 ms** of rays plus a one-off BVH
  build of 228 ms, 307 ms together (budget 1 s).
- UI: `crates/amg-ui/tests/field_analysis.rs` (kittests, `--features testing`): registration,
  icons and search; draft shading on the instance, flip, OK → browser row, eye hide / show,
  double-click edit with live preview and Cancel restoring, Delete; curvature field upload
  (rainbow, automatic range around 0.1, Gaussian re-upload without recompute, bands and typed
  range); accessibility 0/1 field with its colours and flip; cancelling a 1 M-vertex
  computation from the dialog.
- Busy feedback: every computation (> 100 ms on large meshes) and upload is a job; the dialog
  and the legend panel show spinner, progress and Cancel; the layer's per-frame work is
  bookkeeping only (no field math on the UI thread).

*Deviations:*
- Draft display uses the RND-08 draft shader per body instead of a per-vertex scalar field
  (crisper and exact; the S05 §6 note "per-vertex fields" still holds for curvature and
  accessibility). Its colours are RND-08's (blue–white–red over ±range, yellow below θ).
- `accessibility` self-occlusion is per body (other bodies don't block); the field of an
  occurrence is computed at the body's first occurrence placement (the draft shader is exact
  for all occurrences).
- Additive API beyond the sketch: `draft_field`, `draft_from_normals`, `DraftClass`,
  `draft_class`, `DraftStats`, `accessibility_with_normals`, `accessibility_ray`, `ACCESS_EPS`,
  `DEFAULT_DRAFT`, `Curvatures`, `curvatures`, `curvatures_from_normals`, `vertex_normals`,
  `VertexFaces`, `finite_range`, `quantile_range`; `CurvatureKind` derives `Hash`, `Ord`,
  `Default` and has `ALL`, `label`, `unit`. `draft_angle` keeps its sketch signature.

*Leftovers:*
- Accessibility (and curvature) on flat CAD meshes are per-vertex, so a shared corner vertex
  blends its faces; crisp per-face colouring needs a per-face scalar buffer in RND-08 (already
  requested by S16 AM-12).
- No pull direction from a picked face / edge (only axes and the view direction).
- Solids without a display mesh yet (tessellating) are counted as computing until it arrives.
- INS-06 exact B-rep curvature replaces `curvatures_from_normals` for solids when it lands.
- OK does not open the legend panel by itself (Fusion shows the legend with the analysis): when
  it did, the timing of the UI-29 busy audit changed so that the INS-03 Properties panel's OCCT
  "Mass properties" job was still running when the test process exited, and the process died
  with 0xC0000005 after the test passed (`--features testing,occt`; draining the jobs before
  exit, or not opening the panel, made it pass every time). That is a latent hazard of its own
  (any OCCT job in flight at process exit); recorded for lane D under S11 Interface changes.

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S17 (materials).** INS-03 now depends on MAT-06 (body → material resolution and the
  default-material preference) instead of MAT-01; applied in the WP table. Default material and
  mass unit: QUESTIONS #28.
- **From S02 (B-rep kernel).** INS-04 now also depends on BREP-09 (`BrepKernel::interference`);
  applied in the WP table. INS-03/06/07 stay on BREP-09. Requested query gaps
  (`faces_of_edge`, curvature directions, `iso_curves`) are recorded under S02 Interface changes.
- **From S10 (rendering).** INS-05 uses `Analysis::{Zebra, Draft}` and scalar fields for
  curvature, with the formulas defined once in `docs/notes/viewport-rendering.md` §11; isocurves
  are passed as edge polylines. RND-06 currently supports 4 section planes; the request to raise
  it to 6 is under S10 Interface changes (QUESTIONS #29).

### 2026-11-08: request from the S06 refinement (lane E)
- **CON-03:** `resolve_input` on a ref that is not `EntityRef::InContext` returns geometry in
  the referenced body's component space (no occurrence transform). S06 joint origins
  (`amg_features::assembly::origin_frame`, ASM-03) resolve the inner target and apply paths
  themselves, so their cache keys don't depend on positions.
- **INS-04 / INS-10:** use `Evaluated::instances(body)` / `body_to_world(body, path)` (ASM-01;
  solved placements once ASM-04 lands) for per-occurrence transforms.

### 2026-11-25: finding and API additions from INS-10
- **To lane E (`amg-doc`, DOC-03), not changed here:** the recompute cache key (`node_key`) holds
  the feature's kind, data, inputs and context but not its id. A second feature with identical
  data in the same component hits the cache, its output carries the first feature's `BodyId`, and
  no second body appears although both nodes are `Ok` (seen with a test feature in
  `amg-ui/tests/properties_assembly.rs`, which therefore gives its features distinct data).
- **`amg-features::inspect` additions** (additive): `InspectError::BackendUnavailable`;
  `props::{solid_mass_props, transform_mass_props, PropsGeom, PropsItem, items_mass_props,
  GroupTotal, group_totals}`; `doc::assembly::{PropsPick, PlacedBody, is_measurable,
  selected_instances, PropsScope, scopes_of, occurrence_name}`.
- **`amg-ui::inspect::props`**: `BodyEntry` gains `path` and `mesh`; `PropsResult.total` is now
  optional, with new `failed` and `scopes` (`FailedBody`, `ScopeTotal`).
- Framework hooks: S11 Interface changes 2026-11-25.

### 2026-11-26: CON-04 additions and requests
- **`amg-features`** (additive): `construct::{display, dialog}`; `dialog::registrations` links
  `construct` (one line).
- **`amg-ui::inspect`** (lane A): the section layer and tool resolve `SectionBase::Ref`
  construction planes; while picking a base the tool's pick filter is faces and construction
  geometry.
- Framework and lane E changes: S11 Interface changes 2026-11-26 (CON-04).
- **To lane E (S01), request:** `EntityRef::Origin { component, which }` (already listed above),
  so origin entities can be picked in the view and the browser.

### 2026-11-25: requests from CON-03 (not changed here)
- **S01 (`amg-doc`, DOC-03):** when a node fails because an input's producer did not deliver it
  (`recompute.rs`, `upstream`), put the `Dependency::Entity` reference into
  `Diagnostic.entities`, so the timeline also shows the broken reference when the whole body or
  sketch is gone (found by reading the code; not covered by a test).
- **S02 (`amg-brep`):** evaluation with derivatives for edge curves reported as `Curve3::Other`
  (offset, parabola, hyperbola), so they can be construction inputs.

### 2026-11-26: INS-07 additions and requests
- **`amg-features::inspect::measure`** (additive): `BrepOperand`, `Operand::{Ref, Brep}`,
  `APPROXIMATE`.
- **`amg-ui::inspect`**: new module `targets`; `snap::Resolved` gains `target`, `label` and
  `marked`; `MeasureSnapshot` gains `construction` and `sketch`; `ORIGIN_ENTITIES`.
- **To lane A/S02 (`amg-brep`), requests, not changed here:** an edge's length in `MassProps`;
  whether a zero `distance` is an inner solution (containment); distance to an unbounded plane or
  line; cancellation of `distance`.

### 2026-11-26: INS-11 additions
- **`amg-features::inspect`** (additive): `section::{tessellate_solid, section_quality}`;
  `doc::base::{resolve_base, ResolvedBase, BaseError, is_construction}`.
- **`amg-ui::inspect`** (lane A): `SectionSnapshot` gains `warnings` (`section::BaseWarning`) and
  `tessellating`; `SectionLayer::face_plane`; `section::warning_text`; `SECTION_TESS_JOB`,
  `SECTION_REF_JOB`; `SectionToolSnapshot` gains `warning` and `gizmo`;
  `section_tool::OFFSET_GIZMO`. No framework change (nothing under S11).
- **To lane E (`amg-doc`), request, not changed here:** a way to update a record's cached values
  (the `last` plane of `SectionBase::Ref`) with the recompute that changes them, without an undo
  step.

### 2026-11-29: INS-14 additions
- **`amg-features::inspect::doc`** (additive): `SectionAnalysis::{last_resolved, keep_resolved}`.
- **To lane D (S11, `amg-ui` framework), changed here:** `DocLayer::prepare_save` (defaulted,
  does nothing), called by `AmalgamApp::start_save` (`file.rs`) on the snapshot to be written, for
  every layer of that document.
- **Lane E (`amg-doc`):** no change. The INS-11 request (updating a record's cached values without
  an undo step) is no longer needed for sections.

### 2026-11-29: CON-05 additions
- **`amg-features`** (additive): `construct::OriginEntity` re-exports `amg_doc::OriginItem`;
  `construct::dialog::origin_label` is public; `RefInput::Ref(EntityRef::Origin(..))` resolves
  everywhere `RefInput::Origin` does.
- **`amg-ui::construct`** (lane A): `OriginShown`, `ConstructionLayer::origin`, `origin_bounds`,
  `OriginStyle`, `origin_style`, `ORIGIN_PLANE_ALPHA`; `sketch::tools::origin_plane_input`.
- **`amg-ui::inspect`** (lane A): `MeasureSnapshot::origin` (the new "Origin" check box); origin
  planes as Section Analysis bases.
- Lane E and framework changes: S01 Interface changes 2026-11-29, S10 Interface changes
  2026-11-29, S11 Interface changes 2026-11-29 (CON-05).

### 2026-11-30: UI-26 (lane D, S11) - additive change
- `amg_ui::inspect::section_tool`: the tilt fields use `widgets::NumberField`. `amg_features::construct` dialog: the path fraction declares `drag_range` 0..1. Typed values behave as before.

### 2026-11-30 - UI-24 command icons (S11, lane D)

- `amg-ui::construct` and `amg-ui::inspect` register their own UI-24 pictogram tables (`icons::register_set(r, icons::cmd::{CONSTRUCT_SET, INSPECT_SET})`); `construct::icon_of` and the inspect commands' `.with_icon(..)` now use `icons::cmd::*` (one icon per command, no behaviour change).

### 2026-12-01 - ASM-03 (lane E, S06) - additive
- `amg_doc::ConstructionGeom` gained `Frame(Transform)` (a joint origin, `assembly.joint_origin`).
  Lane A matches got one arm each: `construct::resolve` reads a frame as its xy plane (origin,
  x, y, z as the normal), `construct::display::placed` moves it and `display_extent` shows a point
  marker at its origin, `construct::dialog::Accepts::fits` lets it fill plane inputs,
  `sketch::project` projects its origin point. No other behaviour change.
- S06 joint origins (`amg_features::assembly::origin_frame`) call `resolve_input` for sketch,
  construction and origin references only; B-rep snaps read `amg_brep` directly (they need face
  centroids, axial extents and face parameters).

### 2026-12-03 - INS-04 (lane A) - additive
- `amg_features::inspect::interfere`: the additions listed in the Interfaces sketch (`tolerance`,
  `keep_regions`, `at`, `region`, `no_volume`, `InterferenceReport`, `FailedPair`,
  `interference_report`, `broad_phase`, `world_bounds`). Nothing else in `amg-features` changed.
- Uses, unchanged: `mesh.combine` (MESH-27), `solid.move` copy and `solid.combine` (S04),
  `amg_mesh::{boolean, plane_cut}`, S02 `interference` / `distance` / `mass_props`.
- `amg-ui` framework: one row in `icons::cmd::INSPECT_SET` (`inspect-interference`, S11 UI-24
  table) with its SVG and generator line; recorded under S11 Interface changes.

### 2026-12-03 - INS-05 (lane A) - additive
- `amg_features::inspect::fields`: the additions listed under the Refinement log entry
  (2026-12-03 INS-05); `draft_angle`, `accessibility`, `CurvatureKind` and `mesh_curvature`
  keep their sketch signatures (`CurvatureKind` gains derives and helpers).
- `amg-ui::inspect` (lane A): `analysis` (`FieldLayer`, `FieldAnalysis`, `AnalysisKind`,
  `LEGEND_PANEL`, legends) and `analysis_tool::AnalysisTool`; the section browser provider's
  "Analysis" folder also lists the surface analyses (`inspect.field/<id>` rows).
- Uses, unchanged: RND-08 `Shading::{Field, Analysis(Analysis::Draft)}`, `FieldBinding`,
  `legend`, `colormap_rgb`; `MeshSpatial::ray_cast` (MESH-03).
- `amg-ui` framework (S11 Interface changes 2026-12-03, INS-05): per-body shading
  (`scene::BodyShadings`, `SceneAdapter::{set_body_shadings, body_shadings}`,
  `LayerOut::body_shadings`), `AppCx::invalidate_browser` (and the browser keeps an
  invalidation made by a provider action), three `INSPECT_SET` pictograms.

### 2026-12-03: from UI-31 (lane D; `amg-ui::inspect::props`, one line, additive)
- The Properties panel calls `crate::display::opacity_row(ui, cx)` after "Display component
  colours". The call adds an "Opacity" slider for the selected bodies and components (S11 UI-31):
  one undo step per release, nothing shown without a body or occurrence selected. No other
  change in `amg-ui::inspect`.

