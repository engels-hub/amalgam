# S09 — Form workspace (subdivision surfaces)

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P2 |
| **Crates** | `amg-subd`, `amg-features::form`, `amg-ui::form` |
| **Lane** | C |
| **Depends on** | S07 (MESH-01 `IndexedMesh`, MESH-03 `Bvh`/`MeshSpatial`, MESH-16 feature pattern), S02 (BREP-03 `make_face`, BREP-10 `sew`/`check`), S20 (KH-07/KH-12 `amg-nurbs`), S01 (DOC-05 features, DOC-06 naming), S11 (UI-05, UI-06, UI-20), S10 (RND-07 overlays) |
| **Parity** | Form / T-splines section (ADR-009) |

## Summary
Freeform modeling equivalent to Fusion's Form contextual environment, using Catmull–Clark
subdivision with creases (OpenSubdiv semantics) instead of T-splines (ADR-009): primitives,
Edit Form (move/rotate/scale faces, edges and vertices with soft modification), insert edge
and point, subdivide, bridge, fill hole, weld, crease/uncrease, symmetry, pull, flatten,
thicken, then conversion to a NURBS B-rep for downstream solid features, or to a mesh for
printing. Design detail and prior art: `docs/notes/subd-modeling.md`.

## Scope
**In:**
- `amg-subd`: polygon control cage with stable element ids and crease tags; uniform
  refinement and limit masks; exact limit evaluation (patch table); stencil tables for
  interactive edits; topology ops; primitives; symmetry; SubD → mesh; SubD → NURBS B-rep;
  linear-solve tools (interpolate, pull, flatten, thicken).
- `amg-features::form`: `form.create` (one timeline node per form, like Fusion) and
  `form.convert` (to B-rep or mesh).
- `amg-ui::form`: the FORM contextual tab inside Design (QUESTIONS #25), Create Form / Finish
  Form, display modes (box, control frame, smooth), the Edit Form tool, topology and symmetry
  tools, the Form `BodyTessellator`.
- Later (P3): pull/flatten/interpolate, match, sketch-driven form creation, quad remesh
  (mesh → cage), foreign T-spline/SubD import (ADR-009 note).

**Out:**
- T-splines and T-junctions (ADR-009). Foreign T-spline cages are converted on import (FRM-10).
- Parametric history inside a form (Fusion has none either).
- Booleans on SubD cages. A Form body combined with others goes through B-rep (after
  `form.convert`) or the mesh path with a warning (architecture §Geometry representations).
- GPU evaluation. CPU stencils meet the budgets (note §4.3); revisit only if FRM-03 misses them.
- 3MF/STL writers (S12) and print setups (S16): they call `mesh_for_export` (Interfaces).

## Design
Full detail in `docs/notes/subd-modeling.md`. Short version:

- **Cage** (note §1). `SubdCage`: n-gon half-edge mesh, 2-manifold with boundary, own storage
  (`amg-mesh::HalfEdgeMesh` is triangle-only). Stable `VertId`/`EdgeId`/`FaceId` (monotonic,
  never reused). Edge and vertex sharpness as `f32` in `[0, 10]` (10 = infinite), freeze flags,
  symmetry map. Immutable: every op returns a new cage or an error. Binary `AMGS` encoding,
  blake3 content hash.
- **Options** (OpenSubdiv `Sdc::Options`): boundary `EdgeOnly` / `EdgeAndCorner` (default),
  crease method `Uniform` (default) / `Chaikin`, triangle rule `Catmark` (default) / `Smooth`.
- **Evaluator** (note §2–§4). Own Rust code; OpenSubdiv is a test oracle behind feature
  `osd-oracle` (fixtures committed under `testdata/subd/osd/`, so CI never builds OpenSubdiv).
  Uniform refinement + limit masks for display and mesh output; a feature-adaptive patch table
  (bicubic B-spline patches, Gregory end caps at isolation level 6) for exact evaluation and
  closest point; stencil tables so a drag is one sparse mat-vec.
- **Timeline** (note §5). `form.create` stores the authored cage (base64 `AMGS` in
  `design.json`). Each edit inside the form is one `EditFeature` swapping the cage `Arc`, so
  undo is per edit. The body is `BodyGeom::Form(Arc<SubdMesh>)`. `form.convert` turns it into a
  Solid (FRM-06) or a Mesh (FRM-16). Finish Form adds the B-rep convert node by default
  (decided, QUESTIONS #101; a preference can switch it off), so solid features work on forms as in Fusion.
- **References.** Inside the form, tools use cage ids directly (authored data). From outside,
  Form bodies stay body-level only (S01 §Persistent naming, unchanged). The converted B-rep tags
  faces by root cage face and edges by cage edge (note §7.5), so downstream fillets survive form
  edits.
- **SubD → NURBS** (note §7). One patch per cage quad (n-gons give n patches; a quad with two or
  more extraordinary vertices is split in 4 first): regular quads → exact bicubic
  B-spline patches; quads at an extraordinary vertex → one bicubic surface each with a double
  knot at ½ (Peters 2000; Rhino's "local G1x" shape), G1 across the vertex and its edges.
  `make_face` per patch, `sew` with history, `make_solid` when closed. "Packed" output (FRM-11)
  merges regular grids.
- **Linear-solve tools** (note §8). Limit positions are `L · P`; interpolate, pull, flatten and
  thicken solve a damped sparse least-squares problem with `faer` (crate-internal, ADR-006).

### Fusion behaviour we match (Form contextual environment)
| Fusion | Amalgam | WP |
|---|---|---|
| Create Form → FORM contextual tab; Finish Form | `ContextId("form.edit")`, contextual tab FORM in Design; Finish Form commits and exits | FRM-17 |
| Box, plane, cylinder, sphere, torus, quadball, pipe, face | Same primitives with Fusion's parameters (faces per direction, symmetry) | FRM-02 |
| Extrude, revolve, sweep, loft (from sketches) | Same, from sketch curves | FRM-09 |
| Edit Form, soft modification, Alt-drag adds geometry, selection loop/ring/grow/shrink/range, Freeze | Same | FRM-03 |
| Insert edge, insert point, subdivide, delete | Same | FRM-04 |
| Bridge, fill hole, erase and fill, weld vertices, unweld edges, bevel edge, slide edge, merge edge | Same | FRM-18 |
| Crease, uncrease; symmetry mirror/circular internal and duplicate, clear, isolate | Same, plus semi-sharp sharpness value (beyond Fusion) | FRM-05 |
| Display mode box / control frame / smooth | Same (Ctrl+1/2/3 in the form context) | FRM-17 |
| Convert (T-spline → B-rep), automatic B-rep for solid tools after Finish | `form.convert` (B-rep, unpacked G1 / packed); added by Finish Form | FRM-06, FRM-11, FRM-17 |
| Thicken | Same, result stays a cage | FRM-12 |
| Pull, flatten, interpolate | Same | FRM-07 |
| Match | Same (position/tangent) | FRM-13 |
| Repair body | Cage validation report + fix of zero-length edges and flipped faces | FRM-13 |
| Make uniform | Not needed (Catmull–Clark is uniform) | — |
| (no Fusion equivalent) Convert Form → mesh for printing | `form.convert` target Mesh | FRM-16 |

### UI (`amg-ui::form`)
- Registers through the S11 framework only (`UiModule`, `Registrar`): toolbar tab FORM with
  `contextual: Some(ContextId("form.edit"))` in Design, groups CREATE / MODIFY / SYMMETRY /
  UTILITIES / FINISH, the Form `BodyTessellator`, `FeatureUiInfo` for `form.create` with
  `EditAction::StartTool` (re-enters the form) and for `form.convert` with `GenericDialog`.
- The control frame (cage edges, vertices) is drawn as RND-07 overlays by the session's document
  layer (`FormLayer`), so it stays while any Form tool runs.
- Picking of cage elements is tool-internal (note §6); no new `EntityFilter` bits.
- One additive framework hook: per-body tessellators, for the Box display (S11 Interface
  changes 2026-12-07).

## Interfaces
Types from `amg-core` (S00): `Point3`, `Vec3`, `Dir3`, `Plane`, `Transform`, `Aabb3`, `Ray3`,
`Tolerance`, `Cancelled`. From `amg-jobs`: `JobCtx`. From `amg-mesh` (S07): `IndexedMesh`,
`FaceGroupId`. From `amg-nurbs` (S20): `NurbsSurface3`. From `amg-brep` (S02): `Shape`,
`geom::Tag`, `OpResult`. Provisional until FRM-01/FRM-15/FRM-16/FRM-06 land; changes after
`Ready` go under Interface changes.

```rust
// ===== amg_subd (crate root) =====
pub use cage::{SubdCage, CageBuilder, VertId, EdgeId, FaceId, HalfEdgeId};
pub use options::{SubdOptions, BoundaryInterp, CreaseMethod, TriangleRule};
pub use mesh::SubdMesh;
pub use error::{SubdError, SubdResult};

pub const SHARPNESS_INFINITE: f32 = 10.0;

// ----- ids: stable within a cage, never reused, persisted in the encoding -----
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct VertId(pub u32);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct EdgeId(pub u32);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct FaceId(pub u32);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct HalfEdgeId(pub u32);

// ----- options (OpenSubdiv Sdc::Options semantics) -----
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum BoundaryInterp { EdgeOnly, #[default] EdgeAndCorner }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CreaseMethod { #[default] Uniform, Chaikin }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum TriangleRule { #[default] Catmark, Smooth }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct SubdOptions { pub boundary: BoundaryInterp, pub crease: CreaseMethod, pub triangles: TriangleRule }

// ----- the cage (FRM-01) -----
/// Polygon control cage: 2-manifold with boundary, consistently oriented. Immutable;
/// `Clone` is a deep copy, share it as `Arc<SubdCage>`. `Send + Sync`.
#[derive(Clone, Debug, PartialEq)]
pub struct SubdCage { /* half-edge arenas with tombstones, positions, tags, symmetry, id counters, options */ }

impl SubdCage {
    /// Faces as vertex-index lists (CCW seen from outside). Validates (manifold, orientation,
    /// no repeated vertex in a face, no zero-length edge within `tol.linear`).
    pub fn from_polygons(positions: &[Point3], faces: &[Vec<u32>], opts: SubdOptions,
                         tol: &Tolerance) -> SubdResult<SubdCage>;
    pub fn options(&self) -> SubdOptions;
    pub fn vertex_count(&self) -> usize;
    pub fn edge_count(&self) -> usize;
    pub fn face_count(&self) -> usize;
    pub fn vertices(&self) -> impl Iterator<Item = VertId> + '_;   // ascending id order
    pub fn edges(&self) -> impl Iterator<Item = EdgeId> + '_;
    pub fn faces(&self) -> impl Iterator<Item = FaceId> + '_;
    pub fn position(&self, v: VertId) -> Point3;
    pub fn face_vertices(&self, f: FaceId) -> smallvec::SmallVec<[VertId; 4]>;
    pub fn edge_vertices(&self, e: EdgeId) -> [VertId; 2];
    pub fn edge_faces(&self, e: EdgeId) -> [Option<FaceId>; 2];   // [left, right]; one None = boundary
    pub fn vertex_edges(&self, v: VertId) -> smallvec::SmallVec<[EdgeId; 6]>; // CCW fan order
    pub fn valence(&self, v: VertId) -> usize;
    pub fn is_boundary_vertex(&self, v: VertId) -> bool;
    pub fn boundary_loops(&self) -> Vec<Vec<EdgeId>>;
    pub fn is_closed(&self) -> bool;
    pub fn edge_sharpness(&self, e: EdgeId) -> f32;
    pub fn vertex_sharpness(&self, v: VertId) -> f32;
    pub fn is_frozen(&self, v: VertId) -> bool;
    pub fn symmetry(&self) -> Option<&symmetry::Symmetry>;
    pub fn bbox(&self) -> Aabb3;
    /// blake3 over the `AMGS` encoding.
    pub fn content_hash(&self) -> [u8; 32];
    pub fn write_binary<W: std::io::Write>(&self, w: W) -> std::io::Result<()>; // `AMGS` v1, checksummed
    pub fn read_binary<R: std::io::Read>(r: R) -> SubdResult<SubdCage>;          // validates

    // --- position and tag edits (FRM-01; topology unchanged, so stencils stay valid) ---
    pub fn with_positions(&self, moved: &[(VertId, Point3)]) -> SubdResult<SubdCage>;
    pub fn transformed(&self, verts: &[VertId], t: &Transform, falloff: &edit::SoftFalloff) -> SubdCage; // FRM-03
    pub fn with_edge_sharpness(&self, edges: &[EdgeId], s: f32) -> SubdResult<SubdCage>;  // FRM-05
    pub fn with_vertex_sharpness(&self, verts: &[VertId], s: f32) -> SubdResult<SubdCage>; // FRM-05
    pub fn with_frozen(&self, verts: &[VertId], frozen: bool) -> SubdCage;                // FRM-03
    /// True if `other` has the same topology and tags (stencil tables can be reused).
    pub fn same_topology(&self, other: &SubdCage) -> bool;
}

/// For tests and primitives: incremental construction with explicit ids.
pub struct CageBuilder { /* … */ }
impl CageBuilder {
    pub fn new(opts: SubdOptions) -> Self;
    pub fn vertex(&mut self, p: Point3) -> VertId;
    pub fn face(&mut self, verts: &[VertId]) -> SubdResult<FaceId>;
    pub fn crease(&mut self, a: VertId, b: VertId, s: f32) -> SubdResult<EdgeId>;
    pub fn finish(self, tol: &Tolerance) -> SubdResult<SubdCage>;
}

// ----- refinement and evaluation (FRM-01, FRM-15) -----
pub mod eval {
    use super::*;
    /// A point of the refined limit mesh, with the root cage face it lies in.
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct LimitSample { pub point: Point3, pub du: Vec3, pub dv: Vec3, pub face: FaceId, pub uv: [f64; 2] }

    /// Uniform refinement to `level` (0..=6), vertices moved to the limit surface.
    #[derive(Clone, Debug)]
    pub struct LimitMesh {
        pub positions: Vec<Point3>,
        pub normals: Vec<Dir3>,
        pub quads: Vec<[u32; 4]>,
        /// Root cage face of each quad (picking, highlights, B-rep tags).
        pub quad_face: Vec<FaceId>,
        pub level: u8,
    }
    pub fn refine(cage: &SubdCage, level: u8) -> LimitMesh;                     // FRM-01
    /// Refined but *not* limit-projected cage points at `level` (oracle comparison, FRM-01).
    pub fn refine_points(cage: &SubdCage, level: u8) -> (Vec<Point3>, Vec<Vec<u32>>);
    /// Limit position and tangents of every cage vertex (limit masks).
    pub fn limit_of_vertices(cage: &SubdCage) -> Vec<LimitSample>;              // FRM-01

    /// Exact evaluation (FRM-15): feature-adaptive patches, Gregory end caps.
    pub const DEFAULT_ISOLATION_LEVEL: u8 = 6;                                  // FRM-15
    pub const MAX_ISOLATION_LEVEL: u8 = 10;                                     // FRM-15
    pub struct PatchTable { /* … */ }                                           // Send + Sync
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct SurfaceEval { pub point: Point3, pub du: Vec3, pub dv: Vec3,
                             pub duu: Vec3, pub duv: Vec3, pub dvv: Vec3 }
    impl SurfaceEval { pub fn normal(&self) -> Option<Vec3>; }                  // FRM-15: unit du × dv
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct ClosestPoint { pub face: FaceId, pub sub: u8 /* FRM-15 */, pub uv: [f64; 2],
                              pub point: Point3, pub distance: f64 }
    impl PatchTable {
        /// Level clamped to 1..=MAX_ISOLATION_LEVEL; parallel over root faces, deterministic.
        pub fn build(cage: &SubdCage, isolation_level: u8 /* default 6, max 10 */) -> PatchTable;
        pub fn isolation_level(&self) -> u8;                                    // FRM-15
        pub fn patch_count(&self) -> usize;                                     // FRM-15
        pub fn end_cap_count(&self) -> usize;                                   // FRM-15
        /// `uv` in the root face's domain [0,1]²; n-gons use n sub-domains (`sub`).
        /// Quads: (0,0) at face_vertices[0], (1,0) at [1], (0,1) at the last vertex; `sub` is 0.
        /// n-gon sub j: the level-1 quad at corner j, (0,0) at vertex j, (1,0) at the midpoint
        /// towards j+1, (1,1) at the centre, (0,1) at the midpoint towards j−1.
        pub fn eval(&self, face: FaceId, sub: u8, uv: [f64; 2]) -> SurfaceEval;
        pub fn closest_point(&self, p: Point3, max_dist: f64) -> Option<ClosestPoint>;
        pub fn ray_cast(&self, ray: &Ray3, max_t: f64) -> Option<(f64, ClosestPoint)>;
    }

    /// Display points as fixed linear combinations of cage vertices (FRM-15).
    pub struct StencilTable { /* B-spline blocks + sparse rows (f64), reverse index per cage vertex */ }
    impl StencilTable {
        /// Same level clamping and output layout as `refine(cage, level)`.
        pub fn build(cage: &SubdCage, level: u8) -> StencilTable;
        pub fn level(&self) -> u8;                                              // FRM-15
        pub fn len(&self) -> usize;          /* display points */               // FRM-15
        pub fn is_empty(&self) -> bool;                                         // FRM-15
        pub fn counts(&self) -> (usize, usize); /* (block, sparse) points */    // FRM-15
        /// Recompute every display point and normal from cage positions.
        pub fn apply(&self, cage: &SubdCage, out: &mut LimitMesh);
        /// Recompute only rows that depend on `moved`; returns the touched display vertices
        /// (sorted, unique). Falls back to `apply` when `out` does not hold this table's mesh.
        pub fn apply_partial(&self, cage: &SubdCage, moved: &[VertId], out: &mut LimitMesh) -> Vec<u32>;
    }
}

// ----- evaluated body payload (FRM-16) -----
/// `BodyGeom::Form(Arc<SubdMesh>)`. Immutable, `Send + Sync`; caches are pure functions of
/// the cage, built on first use. `Clone` shares built caches; `Debug` is a summary.
#[derive(Clone)]
pub struct SubdMesh { /* cage: Arc<SubdCage>, stencils: [OnceLock<Arc<StencilTable>>; 7], patches: OnceLock<Arc<PatchTable>>, hash: OnceLock<[u8; 32]> */ }
impl SubdMesh {
    pub fn new(cage: Arc<SubdCage>) -> SubdMesh;
    /// The data-less body (cage without elements) that old `stub:form` entries load as.
    pub fn empty() -> SubdMesh;                                                 // FRM-16
    pub fn is_empty(&self) -> bool;                                             // FRM-16
    pub fn cage(&self) -> &Arc<SubdCage>;
    pub fn stencils(&self, level: u8) -> &Arc<eval::StencilTable>;             // level clamped to 6
    pub fn patches(&self) -> &Arc<eval::PatchTable>;                           // isolation 6
    /// Triangle mesh of the limit surface at `level` (2 triangles per quad, split along the
    /// shorter diagonal, one face group per root cage face, groups numbered by `FaceId`, limit
    /// normals as vertex normals). Closed + manifold when the cage is closed.
    pub fn to_mesh(&self, level: u8) -> IndexedMesh;
    /// Smallest level whose chordal error is ≤ `chord_tol` (mm), capped at 6. Chordal error:
    /// `|n · (S − T)|` at 7 samples per quad against exact `PatchTable::eval` (FRM-16 log).
    pub fn to_mesh_tol(&self, chord_tol: f64, ctx: &JobCtx) -> Result<IndexedMesh, Cancelled>;
    pub fn to_mesh_tol_level(&self, chord_tol: f64, ctx: &JobCtx)
        -> Result<(IndexedMesh, u8), Cancelled>;                                // FRM-16
    /// The chordal error estimate of `to_mesh(level)`, every quad measured.
    pub fn chord_error(&self, level: u8) -> f64;                                // FRM-16
    pub fn content_hash(&self) -> [u8; 32];                                     // memoised
}

// ----- primitives (FRM-02) -----
pub mod primitive {
    use super::*;
    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum FormPrimitive {
        Box      { frame: Plane, size: Vec3, faces: [u32; 3] },
        Plane    { frame: Plane, size: [f64; 2], faces: [u32; 2] },
        Cylinder { frame: Plane, radius: f64, height: f64, faces_around: u32, faces_height: u32 },
        Sphere   { frame: Plane, radius: f64, faces_longitude: u32, faces_latitude: u32 },
        Torus    { frame: Plane, major: f64, minor: f64, faces_around: u32, faces_tube: u32 },
        Quadball { frame: Plane, radius: f64, span_faces: u32 },
        Face     { corners: Vec<Point3> /* 3 or 4, the "Face" tool */ },
        Pipe     { path: Vec<Point3>, radius: f64, faces_around: u32, closed: bool },
    }
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
    pub enum PrimitiveSymmetry { #[default] None, Mirror { axes: [bool; 3] }, Circular { segments: u32 } }
    pub fn build(p: &FormPrimitive, sym: PrimitiveSymmetry, opts: SubdOptions) -> SubdResult<SubdCage>;
}

// ----- selection queries and soft edits (FRM-03) -----
pub mod edit {
    use super::*;
    #[derive(Clone, Debug, Default, PartialEq, Eq)]
    pub struct CageSelection { pub verts: Vec<VertId>, pub edges: Vec<EdgeId>, pub faces: Vec<FaceId> }
    impl CageSelection { pub fn vertices(&self, cage: &SubdCage) -> Vec<VertId>; } // closure of all three
    pub fn edge_loop(cage: &SubdCage, e: EdgeId) -> Vec<EdgeId>;
    pub fn edge_ring(cage: &SubdCage, e: EdgeId) -> Vec<EdgeId>;
    pub fn face_loop(cage: &SubdCage, e: EdgeId) -> Vec<FaceId>;
    pub fn grow(cage: &SubdCage, s: &CageSelection) -> CageSelection;
    pub fn shrink(cage: &SubdCage, s: &CageSelection) -> CageSelection;
    pub fn range(cage: &SubdCage, a: VertId, b: VertId) -> Option<Vec<EdgeId>>;   // shortest loop path
    #[derive(Copy, Clone, Debug, PartialEq, Default, serde::Serialize, serde::Deserialize)]
    pub enum FalloffCurve { Linear, #[default] Smooth }
    #[derive(Copy, Clone, Debug, PartialEq, Default, serde::Serialize, serde::Deserialize)]
    pub enum SoftFalloff { #[default] None, Distance { radius: f64, curve: FalloffCurve }, Rings { n: u32 } }
}

// ----- topology ops (FRM-04, FRM-18); each returns a new valid cage -----
pub mod topo {
    use super::*;
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
    pub enum InsertMode { #[default] Simple, Exact /* keep the limit surface: re-fit neighbours */ }
    pub struct TopoResult { pub cage: SubdCage, pub created: edit::CageSelection }
    // FRM-04
    pub fn insert_edge(c: &SubdCage, ring: &[EdgeId], t: f64, mode: InsertMode) -> SubdResult<TopoResult>;
    pub fn insert_point(c: &SubdCage, a: (EdgeId, f64), b: (EdgeId, f64), mode: InsertMode) -> SubdResult<TopoResult>;
    pub fn subdivide(c: &SubdCage, faces: &[FaceId], mode: InsertMode) -> SubdResult<TopoResult>;
    pub fn delete(c: &SubdCage, s: &edit::CageSelection) -> SubdResult<TopoResult>;
    pub fn extrude(c: &SubdCage, s: &edit::CageSelection, keep_creases: bool) -> SubdResult<TopoResult>;
    // FRM-18
    pub fn bridge(c: &SubdCage, a: &[EdgeId], b: &[EdgeId], segments: u32, twist: i32) -> SubdResult<TopoResult>;
    #[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum FillMode { ReducedStar, FillStar, Collapse }
    pub fn fill_hole(c: &SubdCage, boundary_edge: EdgeId, mode: FillMode) -> SubdResult<TopoResult>;
    pub fn erase_and_fill(c: &SubdCage, faces: &[FaceId]) -> SubdResult<TopoResult>;
    pub fn weld_vertices(c: &SubdCage, pairs: &[(VertId, VertId)], tol: f64) -> SubdResult<TopoResult>;
    pub fn unweld_edges(c: &SubdCage, edges: &[EdgeId]) -> SubdResult<TopoResult>;
    pub fn merge_edges(c: &SubdCage, a: &[EdgeId], b: &[EdgeId]) -> SubdResult<TopoResult>;
    pub fn bevel_edges(c: &SubdCage, edges: &[EdgeId], width: f64, segments: u32) -> SubdResult<TopoResult>;
    pub fn slide_edges(c: &SubdCage, edges: &[EdgeId], t: f64) -> SubdResult<SubdCage>;
}

// ----- symmetry (FRM-05) -----
pub mod symmetry {
    use super::*;
    #[derive(Clone, Debug, PartialEq)]
    pub enum SymmetryKind { Mirror(Plane), Circular { axis: Ray3, segments: u32 } }
    /// Vertex map closed under the symmetry group; vertices on a mirror plane map to themselves.
    #[derive(Clone, Debug, PartialEq)]
    pub struct Symmetry { pub kind: SymmetryKind, /* pairs/orbits by VertId */ }
    pub fn set_internal(c: &SubdCage, kind: SymmetryKind, tol: f64) -> SubdResult<SubdCage>; // match by position
    pub fn duplicate(c: &SubdCage, kind: SymmetryKind, weld_tol: f64) -> SubdResult<SubdCage>;
    pub fn clear(c: &SubdCage) -> SubdCage;
    pub fn isolate(c: &SubdCage, verts: &[VertId]) -> SubdCage;   // drop these from the map
    /// Closure of `moved` under the symmetry with mirrored positions.
    pub fn propagate(c: &SubdCage, moved: &[(VertId, Point3)]) -> Vec<(VertId, Point3)>;
}

// ----- conversion (FRM-06, FRM-11) -----
pub mod convert {
    use super::*;
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
    pub enum ExtraordinaryMode { #[default] G1, Approximate }
    #[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct BrepOpts { pub extraordinary: ExtraordinaryMode, pub packed: bool /* FRM-11: one face per grid of regular quads */, pub sew_tol: f64 }
    impl Default for BrepOpts { fn default() -> Self; }   // G1, unpacked, sew_tol 1e-6 mm
    /// One output patch. `sub`: n-gon sub-domain `j` (quads 0); a split domain is
    /// `SPLIT_SUB_BASE + 4·sub + child`. `edge_tags` per side, CCW from `(0,0)`.
    /// Packed (FRM-11): `surface` is on `[0, w] × [0, h]` (one unit square per cage quad), `face`
    /// is the lowest root face, `sub` 0, a side's tag that of its lowest cage edge.
    #[derive(Clone, Debug)]
    pub struct PatchSurface { pub surface: NurbsSurface3, pub face: FaceId, pub sub: u8,
                              pub edge_tags: [amg_brep::geom::Tag; 4],
                              pub extraordinary: bool /* has an extraordinary corner at (0,0) */ }
    impl PatchSurface {
        /// `PatchTable` sub-domain and parameter of patch parameter `st` (exact outside the
        /// corner cell).
        pub fn table_uv(&self, st: [f64; 2]) -> (u8, [f64; 2]);
        /// The same with the root face, which varies over a packed patch (FRM-11).
        pub fn table_at(&self, st: [f64; 2]) -> (FaceId, u8, [f64; 2]);
        pub fn grid_size(&self) -> [usize; 2];      // cage quads along u, v; [1, 1] unless packed
        pub fn root_faces(&self) -> Vec<FaceId>;    // column by column (v fastest)
        /// Size of the G1 corner cell `[0, h]²` in patch parameters (`None`: exact patch).
        pub fn corner_cell(&self) -> Option<f64>;
    }
    #[derive(Clone, Debug, PartialEq)]
    pub struct ConversionReport {
        pub patches: usize, pub packed_patches: usize /* of two or more quads, FRM-11 */,
        pub extraordinary_vertices: usize,
        pub max_deviation: f64 /* mm, to the limit surface */,
        pub max_g1_angle_ev: f64 /* rad */, pub max_g1_angle_regular: f64,
        pub max_deviation_regular: f64, pub max_deviation_ev: f64 /* mm */,
        pub max_gap: f64 /* mm, between neighbours at the G1 samples */,
        pub ev_patches: usize, pub bbox_diagonal: f64 /* mm */, pub g1_samples: usize,
    }
    pub const G1_BUDGET_EV: f64;                 // 0.5° in rad
    pub const G1_BUDGET_REGULAR: f64;            // 1e-6 rad
    pub const DEVIATION_BUDGET_EV: f64;          // 1e-3 (relative to the bbox diagonal)
    pub const DEVIATION_BUDGET_REGULAR: f64;     // 1e-9 mm
    pub const SPLIT_SUB_BASE: u8;                // 128
    /// Pure-Rust step: one NURBS patch per (refined) quad, with tags (no OCCT).
    pub fn to_patches(m: &SubdMesh, o: &BrepOpts, ctx: &JobCtx) -> Result<(Vec<PatchSurface>, ConversionReport), SubdError>;
    /// Faces + sew + solid via the kernel. `OpResult.history` carries the face/edge tags
    /// (operand `i` = patch `i`).
    pub fn to_brep(m: &SubdMesh, k: &dyn amg_brep::BrepKernel, o: &BrepOpts, ctx: &JobCtx)
        -> Result<(amg_brep::OpResult, ConversionReport), SubdError>;
    /// Tag layout (note §7.5).
    pub fn face_tag(face: FaceId, sub: u8) -> amg_brep::geom::Tag;
    pub fn edge_tag(edge: EdgeId, half: u8) -> amg_brep::geom::Tag;
    /// Patch sides inside a cage face (n-gon spokes, split lines).
    pub fn inner_edge_tag(face: FaceId, line: u8, segment: u8) -> amg_brep::geom::Tag;
}

// ----- linear-solve tools (FRM-07, FRM-12, FRM-13) -----
pub mod fit {
    use super::*;
    pub trait Target: Sync { fn closest(&self, p: Point3) -> Option<Point3>; }
    pub fn interpolate(c: &SubdCage, targets: &[(VertId, Point3)], damping: f64) -> SubdResult<SubdCage>; // FRM-07
    pub fn pull(c: &SubdCage, verts: &[VertId], target: &dyn Target, iterations: u32, ctx: &JobCtx) -> SubdResult<SubdCage>;
    pub fn flatten(c: &SubdCage, verts: &[VertId], plane: Option<Plane>) -> SubdResult<SubdCage>;
    #[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum ThickenEdges { Sharp, Soft }
    pub fn thicken(c: &SubdCage, thickness: f64 /* <0 inward */, edges: ThickenEdges) -> SubdResult<SubdCage>; // FRM-12
    #[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum MatchContinuity { Position, Tangent }
    pub fn match_boundary(c: &SubdCage, edges: &[EdgeId], curve: &[Point3], tangents: Option<&[Vec3]>,
                          cont: MatchContinuity) -> SubdResult<SubdCage>;                          // FRM-13
    pub fn repair(c: &SubdCage, tol: &Tolerance) -> (SubdCage, Vec<String>);                       // FRM-13
}

// ----- errors -----
#[derive(Debug, thiserror::Error)]
pub enum SubdError {
    #[error("cage is not manifold at vertex {0:?}")] NonManifold(VertId),
    #[error("faces around edge {0:?} have inconsistent orientation")] Orientation(EdgeId),
    #[error("degenerate element: {0}")] Degenerate(String),
    #[error("invalid selection for this operation: {0}")] InvalidSelection(String),
    #[error("element {0} does not exist in this cage")] Missing(String),
    #[error("encoding: {0}")] Encoding(String),
    #[error("solve did not converge (residual {residual:e} mm)")] NoConvergence { residual: f64 },
    #[error(transparent)] Kernel(#[from] amg_brep::KernelError),
    #[error(transparent)] Cancelled(#[from] Cancelled),
}
impl amg_core::Diagnostic for SubdError {}
pub type SubdResult<T> = Result<T, SubdError>;

/// serde helper: a cage as base64 of its `AMGS` bytes (used by `form.create`).
pub mod serde_b64 { /* serialize / deserialize for Arc<SubdCage> */ }
```

```rust
// ===== amg_features::form (FRM-16, FRM-06) =====
pub use base::{FormFeatureError, input_form};

/// One Form node in the timeline (Fusion "Form1"). Holds the authored cage; edits inside the
/// form replace the cage via `EditFeature`.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FormFeature {
    #[serde(with = "amg_subd::serde_b64")]
    pub cage: Arc<amg_subd::SubdCage>,
    /// Body slot 0 is created; `Some(body)` edits an existing Form body in place (Fusion
    /// "Edit Form" on a body made by an earlier form).
    pub replaces: Option<amg_doc::BodyId>,
}
amg_doc::register_feature!(FormFeature, "form.create", version = 1);

#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ConvertTarget {
    Brep(amg_subd::convert::BrepOpts),        // FRM-06; `packed`: FRM-11
    Mesh { chord_tol: f64 /* mm, default 0.01 */ }, // FRM-16
}
impl Default for ConvertTarget { fn default() -> Self; }   // Mesh { chord_tol: DEFAULT_CHORD_TOL } (FRM-16)
pub const DEFAULT_CHORD_TOL: f64 = 0.01;                   // FRM-16
impl FormFeature { pub fn new(cage: impl Into<Arc<amg_subd::SubdCage>>) -> FormFeature; }   // FRM-16
impl FormConvertFeature { pub fn mesh(body: amg_doc::BodyId, chord_tol: f64) -> FormConvertFeature; } // FRM-16
impl FormConvertFeature { pub fn brep(body: amg_doc::BodyId, opts: amg_subd::convert::BrepOpts) -> FormConvertFeature; } // FRM-06
/// B-rep face role `FormFace#<face tag>` (edges and vertices are named from their faces).
pub const FORM_FACE_ROLE: &str = "FormFace";                                                       // FRM-06
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FormConvertFeature {
    pub body: amg_doc::BodyId,
    pub target: ConvertTarget,
    pub output: amg_features::mesh::OutputMode,   // Replace (default) | NewBody; same enum as mesh
}
amg_doc::register_feature!(FormConvertFeature, "form.convert", version = 1);

/// For S12 export and S16 build items: a Form body as a watertight mesh at export quality.
/// Cached by (cage hash, chord_tol); a second call returns the same `Arc`.
pub fn mesh_for_export(m: &amg_subd::SubdMesh, chord_tol: f64, ctx: &amg_jobs::JobCtx)
    -> Result<Arc<amg_mesh::IndexedMesh>, amg_core::Cancelled>;
pub const FORM_MESH_CACHE_BUDGET: usize = 512 << 20;   // process-wide LRU byte budget (FRM-16)

#[derive(Debug, thiserror::Error)]
pub enum FormFeatureError {
    #[error("body is not a Form body")] NotAForm,
    #[error(transparent)] Subd(#[from] amg_subd::SubdError),
}   // #[non_exhaustive]; From<FormFeatureError> for FeatureError (NotAForm → InvalidValue "body")
/// The Form body `body` before the feature; another body kind is `NotAForm`.
pub fn input_form(ctx: &amg_doc::RecomputeCtx<'_>, body: amg_doc::BodyId)
    -> Result<Arc<amg_subd::SubdMesh>, amg_doc::FeatureError>;
pub fn link() {}
```

```rust
// ===== amg_ui::form (FRM-17, FRM-02, FRM-03, FRM-04, FRM-05, FRM-18) =====
pub const FORM_CONTEXT: ContextId = ContextId("form.edit");
pub const FORM_TAB: TabId = TabId("form");
pub const CREATE_FORM_CMD: CmdId = CmdId("form.create_form");      // Design > Solid > Create
pub const FINISH_FORM_CMD: CmdId = CmdId("form.finish");
pub const FORM_SELECT_CMD: CmdId = CmdId("form.select");           // the session's base tool
pub const DISPLAY_BOX_CMD: CmdId = CmdId("form.display_box");                  // Ctrl+1
pub const DISPLAY_FRAME_CMD: CmdId = CmdId("form.display_control_frame");      // Ctrl+2
pub const DISPLAY_SMOOTH_CMD: CmdId = CmdId("form.display_smooth");            // Ctrl+3
/// Toolbar groups of the FORM tab; FRM-02/03/04/05/18 register their commands here.
pub mod groups { pub const CREATE, MODIFY, SYMMETRY, UTILITIES, FINISH: GroupId; }  // "design.form.*"

#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum FormDisplay { Box, ControlFrame, #[default] Smooth }      // + label()
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum FinishOutput { #[default] Brep, Subd }                    // preference; Brep default decided, QUESTIONS #101

/// The open form of a document (`app.doc_layer::<FormLayer>()`, `cx.doc_layer::<FormLayer>()`).
pub struct FormLayer { /* … */ }
impl FormLayer {
    pub fn session(&self) -> Option<&FormSession>;
    pub fn is_busy(&self) -> bool;                                 // open, or about to be
    pub fn display(&self) -> FormDisplay;
    pub fn set_display(&mut self, d: FormDisplay);
    pub fn request_open(&mut self, id: FeatureId);                 // these act at the next frame
    pub fn request_finish(&mut self);
    pub fn request_cancel(&mut self);
}
pub struct FormSession { pub feature: FeatureId, pub body: BodyId, pub created: bool, /* … */ }
impl FormSession { pub fn is_rolled_back(&self) -> bool; }
pub fn starter_cage() -> Result<SubdCage, SubdError>;              // until FRM-02

/// `BodyGeom::Form` → limit-surface mesh: Preview level 1, Normal level 2, Fine level 3. The face
/// sub-id is the root `FaceId`, the edge sub-id the cage `EdgeId` (ids of deleted elements have
/// empty ranges).
pub struct FormTessellator;
/// `BodyGeom::Form` → the flat control cage, same sub-ids (Box display).
pub struct CageTessellator;
impl amg_ui::scene::BodyTessellator for FormTessellator { /* … */ }
impl amg_ui::scene::BodyTessellator for CageTessellator { /* … */ }
pub mod display {
    pub const fn refine_level(q: DisplayQuality) -> u8;
    pub fn control_frame(out: &mut OverlayList, cage: &SubdCage, world: &Transform, edges: bool);
    pub mod colors { pub const EDGE, CREASE, VERTEX: [f32; 4]; }
}
pub mod prefs { pub const FINISH_OUTPUT: &str; pub fn finish_output() -> FinishOutput; }  // [form] finish_output
pub fn register(r: &mut amg_ui::module::Registrar<'_>);
// inventory::submit! { amg_ui::module::UiModule { id: "form", register: crate::form::register } }
```

**Cross-spec contracts** (each recorded in that spec's Interface changes, 2026-11-08):
- **S01:** `amg-doc::stub::SubdMesh` becomes `pub use amg_subd::SubdMesh;` (immutable,
  `Send + Sync`, `Clone + Debug`, no `Default`/`Eq`). The body codec stores Form bodies as the
  cage's `AMGS` bytes; the `stub:form` tag stays readable as an empty placeholder until DOC-07
  freezes the format. Form bodies stay body-level only for references. Done in FRM-16.
- **S16 (and S12 export):** Form build items and exported Form bodies resolve through
  `amg_features::form::mesh_for_export`, as implicit bodies do through S08's.
- **S02, S20, S07, S11:** no change. FRM-06 uses `make_face` (B-spline surface, `Natural`),
  `sew` with history (R8) and `check`; `From<&NurbsSurface3> for BSplineSurfaceData`
  (KH-07); `Bvh`/`MeshSpatial` (MESH-03); `BodyTessellator`, `EditAction::StartTool`,
  contextual tabs and UI-06 triads.
- **`amg-subd` Cargo.toml** gains `amg-nurbs` (allowed edge, QUESTIONS #41), `faer`
  (FRM-07/FRM-12, already a workspace dependency of S13), `smallvec`, `blake3`, `base64`
  (MIT/Apache-2.0; listed in `THIRD_PARTY.md` by the WP that adds them). The crate's doc
  comment says "Lane: A"; FRM-01 corrects it to lane C.

## Work packages
WPs are ≈ 1–3 days each. FRM-01..08 keep their IDs (some re-scoped, see Refinement log);
FRM-09..18 are new. Reference cages C1–C3 are defined under Performance targets. Times are on
the reference machine (vision doc), release build. Golden tests live in `tests/golden/subd/`.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| FRM-01 | Control cage + uniform refinement: `SubdCage` (n-gon half-edge, stable ids, sharpness/freeze tags, validation, `AMGS` encoding, blake3 hash, `CageBuilder`), `SubdOptions`, Catmull–Clark refinement with OpenSubdiv rules (smooth/crease/corner/dart, semi-sharp Uniform and Chaikin, both boundary modes, both triangle rules), limit masks, `refine`, `limit_of_vertices`; `osd-oracle` fixture tool + committed fixtures | MESH-01 | P2 | Done | 1. On the fixture set (note §2: every rule, sharpness 0.5/1.5/2.5, Chaikin on/off, both boundary modes, both triangle rules, valence 3/5/6/8, pentagons), refined points at levels 1–3 and limit points match the committed OpenSubdiv fixtures within 1e-12 × bbox diagonal. 2. `AMGS` round trip is bit-exact and the hash is equal across runs and 1/4/16 threads; a corrupted byte fails decode with `Encoding`. 3. `from_polygons` rejects non-manifold and inconsistently oriented input with the offending element (proptest, 512 cases). 4. Ids are never reused across 1 000 random edits (proptest). 5. `refine` of C2 at level 3 < 20 ms. |
| FRM-15 | Exact evaluation and stencils: `PatchTable` (feature-adaptive, bicubic B-spline regular patches incl. boundary/crease phantom rules, Gregory end caps, `eval` with 2nd derivatives, `closest_point`, `ray_cast`), `StencilTable` (`apply`, `apply_partial`) | FRM-01 | P2 | Done | 1. *(Amended by the coordinator 2026-12-06, pending the owner, QUESTIONS #113.)* `PatchTable::eval` at the refined vertex parameters equals `refine` limit points within 1e-9 × diagonal (levels 1–4, fixture set), excluding vertices whose OpenSubdiv limit mask is inexact (next to a still-decaying semi-sharp edge, darts), whose count is recorded; on regular faces it equals the analytic bicubic B-spline within 1e-12. *(Original: `PatchTable::eval` at the refined vertex parameters equals `refine` limit points within 1e-9 × diagonal (levels 1–4, fixture set); on regular faces it equals the analytic bicubic B-spline within 1e-12.)* 2. Near extraordinary vertices (valence 3, 5, 8), eval differs from Stam's exact evaluation (test-only implementation) by ≤ 1e-6 × diagonal at isolation level 6. 3. `closest_point` of 10 k random points within 5 mm of C2 agrees with dense-sampling brute force within 1e-6 mm. 4. `StencilTable::apply` equals `refine` within 1e-12 × diagonal; `apply_partial` after moving 10 vertices equals a full `apply`. 5. `apply` on C2 at level 3 < 2 ms (8 cores); stencil build < 100 ms. |
| FRM-16 | Form bodies in the timeline: swap `amg-doc` `SubdMesh` stub, body codec arm (`AMGS`), `SubdMesh` caches, `to_mesh`/`to_mesh_tol`, `amg-features::form` base (`input_form`, errors), `FormFeature` (`form.create`), `FormConvertFeature` with `ConvertTarget::Mesh`, `mesh_for_export` cache | FRM-15, DOC-05, MESH-16 | P2 | Done | 1. A `form.create` with C1 is undoable (undo/redo restores the exact cage hash), round-trips through `design.json` bit-exactly and survives `.amg` save/load with an equal cage hash. 2. Ten successive cage edits give ten undo steps, each restoring the previous hash. 3. `form.convert` (Mesh, chord 0.01 mm) on closed C1 gives a closed, oriented, manifold mesh (MESH-02 report clean) whose max distance to the limit surface (FRM-15 `closest_point` on 10 k samples) is ≤ 0.01 mm. 4. A second `mesh_for_export` call with the same inputs returns the same `Arc` in < 1 ms. 5. `cargo nextest run -p amg-doc` still passes. |
| FRM-17 | Form environment shell in `amg-ui::form`: Create Form (creates the node, enters `form.edit`), FORM contextual tab and groups, Finish Form (commit, exit, add/update `form.convert` per `FinishOutput`), re-enter via timeline edit (`EditAction::StartTool`), display modes box/control frame/smooth, control-frame overlays, `FormTessellator` | FRM-16, UI-02, UI-05, UI-20, RND-07 | P2 | Review | 1. Kittest: Create Form shows the FORM tab and hides it after Finish; Esc cancels and leaves no node. 2. Finish with `FinishOutput::Brep` adds exactly one `form.convert` after the form node; re-entering and finishing again does not add a second. 3. Ctrl+1/2/3 switch display modes (snapshot test on WARP for each). 4. A C2 body displays at Normal quality without a UI frame > 16 ms (tessellation on a job, latest-wins). 5. Display sub-ids map back to the right root `FaceId` (PickMap round trip for every face of C1). |
| FRM-02 | Form primitives: box, plane, cylinder, sphere, torus, quadball, face, pipe with Fusion's parameters and primitive symmetry; their dialogs (generic UI-05 dialogs in the FORM tab, live preview) | FRM-17 | P2 | Todo | 1. Each primitive builds a valid cage for face counts 1..=16 per direction (closed for box, cylinder with caps, sphere, torus, quadball). 2. Golden tests per primitive (volume and area of the level-4 limit mesh, bbox, vertex/face counts), e.g. sphere r = 10 mm: limit-surface radius within 1.5 % at 8×4 faces. 3. Mirror symmetry of a box primitive yields a symmetry map covering every vertex. 4. Kittest: each dialog creates its primitive with preview, OK and Cancel. |
| FRM-03 | Edit Form tool: tool-internal picking of vertices/edges/faces (filter), selection modes (loop, ring, face loop, grow/shrink, range; Fusion shortcuts), UI-06 triad (translate, planar, rotate, scale; world/view/local frame), soft modification (`SoftFalloff`), Freeze/Unfreeze, Alt-drag hook (FRM-04 `extrude`), live preview through stencils, one `EditFeature` per drag | FRM-15, FRM-17, UI-06 | P2 | Todo | 1. Kittest: pick each element type on C1 by a scripted click; loop/ring/grow/shrink select the expected id sets on a 6×6 box (table test, 12 cases). 2. Dragging a face by a scripted world delta moves its vertices by exactly that delta (1e-9 mm); frozen vertices never move. 3. Distance falloff: displacement is 1 at the selection and 0 at ≥ radius (property test). 4. Drag preview on C2 (2 000 faces, Normal quality): p95 UI-thread frame time ≤ 16 ms over a 200-frame scripted drag; on C3 updates run on a job and the UI never blocks > 16 ms. 5. One drag = one undo step. |
| FRM-04 | Topology tools I: `insert_edge` (simple/exact), `insert_point`, `subdivide` (simple/exact), `delete` (vertices/edges/faces), `extrude` (Alt-drag, keep creases); tools in `amg-ui::form` | FRM-03 | P2 | Todo | 1. Every op keeps the cage valid (proptest: 1 000 random op sequences on primitives, validation after each). 2. `Exact` insert edge and subdivide keep the limit surface: max distance before/after ≤ 1e-9 × diagonal on 10 k samples (for edges away from extraordinary vertices) and ≤ 1e-3 × diagonal next to them, reported. 3. Deleting a face of a closed box leaves one boundary loop with 4 edges. 4. Kittest per tool, each one undo step. |
| FRM-18 | Topology tools II: `bridge` (segments, twist), `fill_hole` (reduced star, fill star, collapse), `erase_and_fill`, `weld_vertices`, `unweld_edges`, `merge_edges`, `bevel_edges`, `slide_edges`; tools in `amg-ui::form` | FRM-04 | P2 | Todo | 1. Validity proptest as FRM-04. 2. Bridging the open ends of two cylinders (8 faces around) gives a closed cage with 8 × segments new faces; twist ±1 rotates the matching by one edge. 3. `fill_hole` on an n-gon boundary (n = 3..12) closes it; reduced star creates no vertex of valence > 5 for even n. 4. Weld then unweld restores the original topology (hash equal up to new ids). 5. Kittest per tool, each one undo step. |
| FRM-05 | Crease / uncrease (infinite and semi-sharp value), vertex corners; symmetry: mirror and circular internal (`set_internal`, `propagate`), mirror and circular duplicate, clear, isolate; symmetry display and tool integration | FRM-03 | P2 | Todo | 1. A creased edge loop on a box gives a limit surface with a G0 (not G1) crease: normal angle across it > 10° on the fixture, and the crease fixtures still match OpenSubdiv (FRM-01 tolerance). 2. With mirror internal symmetry, any random drag (proptest, 256 cases) leaves the cage mirror-symmetric within 1e-12 mm; on-plane vertices stay on the plane. 3. Circular symmetry with 6 segments: same property. 4. Mirror duplicate of a half box welds along the plane into a closed cage with no duplicate vertices. 5. Kittest: crease, uncrease, each symmetry command. |
| FRM-06 | SubD → NURBS B-rep (unpacked): `to_patches` (one patch per cage quad, n patches per n-gon, a quad with two or more extraordinary vertices split in 4; regular quads exact bicubic, extraordinary-vertex quads G1 with double knot, `Approximate` mode), `to_brep` (`make_face` + tags, `sew` with history, `make_solid`), `ConversionReport`, `FormConvertFeature` with `ConvertTarget::Brep`, B-rep naming from tags (DOC-06 `NamingBuilder::from_history`) | FRM-16, BREP-03, BREP-10, KH-07, DOC-06 | P2 | Done | 1. On C1, C2 and every closed primitive the result passes `check` (BRepCheck) and is a closed solid; open primitives give a valid open shell. 2. G1: across every shared non-crease edge, normal angle ≤ 1e-6 rad on regular edges and ≤ 0.5° on edges at extraordinary vertices (9 samples per edge). 3. Deviation from the limit surface: ≤ 1e-9 mm on regular patches, ≤ 0.1 % of the bbox diagonal on extraordinary-vertex patches (16×16 samples per face), reported in `ConversionReport`. 4. Solid volume equals the level-5 limit-mesh volume within 0.1 %. 5. A fillet on a converted edge keeps its reference after a form edit that moves vertices elsewhere (golden naming test). 6. C2 (2 000 faces) converts in < 5 s as a cancellable job with progress. Golden tests `subd_to_brep_*`. |
| FRM-11 | Packed conversion: greedy rectangular grids of regular quads → one B-spline surface each (C2 interior knots, KH-12 knot ops), tags by lowest root `FaceId`, fingerprint warning | FRM-06, KH-12 | P2 | Review | 1. A 6×6×6 box form (no creases) converts to ≤ 48 faces packed (216 unpacked) and passes `check`. 2. Packed and unpacked solids of C1/C2 have equal volume within 1e-6 relative and max distance between them ≤ 1e-9 mm on regular regions. 3. Grid choice is deterministic (same face set across runs). 4. A 3 mm fillet (S20 chain) along a box-form edge succeeds on the packed result; the unpacked result is tried too and both outcomes are reported (input for open question 6). |
| FRM-12 | Thicken: offset along limit normals, interpolating offset cage (`fit` solve, `faer`), boundary bridge (sharp/soft), closed-cage inner shell; Thicken tool | FRM-04, FRM-15 | P2 | Todo | 1. Thickening an open 8×8 plane form by 2 mm gives a closed valid cage; measured thickness of the level-4 limit mesh (MESH-11 or closest-point sampling) is 2 ± 0.05 mm away from the boundary strip. 2. A closed sphere form thickened by −1 mm gives two oppositely oriented shells, inner radius within 1 % of r − 1. 3. Converts through FRM-06 to a valid solid. 4. Kittest: Thicken tool, one undo step. |
| FRM-07 | Pull to target body (mesh via `MeshSpatial`, solid via fine tessellation), interpolate, flatten (picked or fitted plane); tools | FRM-04, FRM-15 | P3 | Todo | 1. Pulling all vertices of an 8×8×8 box form onto a r = 20 mm sphere mesh (3 iterations): limit points of the pulled vertices lie ≤ 0.01 mm from the sphere. 2. `interpolate` makes the limit surface pass through the targets within 1e-6 mm. 3. `flatten` on a face region: limit points of the region within 1e-6 mm of the plane. 4. Kittest per tool. |
| FRM-13 | Match (boundary to a sketch curve or B-rep edge, position/tangent) and Repair body (validation report, fix zero-length edges and flipped faces); tools | FRM-07 | P3 | Todo | 1. Matching a plane form's boundary to a circle edge: boundary limit curve within 0.01 mm of the circle at 64 samples; tangent mode: normal angle to the target face ≤ 0.5°. 2. Repair fixes every injected defect of a 20-case table (or reports it). 3. Kittest per tool. |
| FRM-09 | Sketch-driven form creation: extrude, revolve, sweep, loft (sketch curves → cage strips with face counts), pipe from a sketch path | FRM-02, SK-19 | P3 | Todo | 1. Revolving a sketch spline 360° with 8 faces around gives a closed cage whose limit profile is within 1 % of the sketch curve's height at 32 samples. 2. Loft of 3 circles gives an open tube; extrude of a closed sketch profile gives a capped body. 3. Golden tests per tool. 4. Kittest per tool. |
| FRM-08 | Quad remesh (mesh → SubD cage) for organic mesh → B-rep: approach per note §9 (decided when this WP is refined), fit with the §8 solve, `form.from_mesh` feature | FRM-06, FRM-07, MESH-06 | P3 | Todo | On 10 corpus organic meshes (scans, sculpts): ≥ 95 % quads, valid closed cage for closed input, Hausdorff from the limit surface to the input ≤ 0.5 % of the bbox diagonal, target face count within ±20 %, < 30 s for a 200 k-triangle input; the result converts through FRM-06 to a valid solid. |
| FRM-10 | Foreign SubD / T-spline import (ADR-009 note): OBJ quad cage as SubD (`o`/`g` per body, crease tags where present; needs a polygon-preserving IO-05 read option, requested from S12 when this WP is refined) (owner decision QUESTIONS #102, changed 2026-11-10: OBJ only; `.tsm` is out of scope until sample files exist, note §11), with T-junctions resolved by local refinement into quads, with a warning | FRM-16, IO-05 | P3 | Todo | 1. An OBJ control net exported from a SubD modeler imports as a Form body whose level-3 limit mesh matches a reference export within 0.1 % of the diagonal. 2. A cage with T-junctions imports as a valid manifold cage with the warning. 3. Import is one undoable command. |
| FRM-14 | Form performance and fuzz hardening: criterion benches C1–C3 for refine, stencils, patch table, conversion; cargo-fuzz target for `AMGS` decode; random op-sequence fuzz over FRM-04/FRM-18 | FRM-06, FRM-18 | P2 | Todo | 1. Benches for every budget under Performance targets run in CI (report only) and meet the targets locally. 2. `AMGS` decode fuzz runs 10 min with no panic. 3. 10 000 random op sequences never yield an invalid cage or a panic. |
| FRM-19 | Fast export tessellation: `to_mesh_tol` C2 at 0.01 mm needs level 5 (4.1 M triangles, FRM-16 log 2026-12-06) and takes 520 ms against the < 300 ms budget. Either parallelise `Level::subdivide` and the limit/normal pass (FRM-01 log: serial topology split) and build the `IndexedMesh` without the intermediate `LimitMesh`, or tessellate per root face at its own level with crack-free transitions (edge levels = max of the two faces), so smooth regions stay coarse | FRM-16 | P2 | Todo | 1. `to_mesh_tol(0.01 mm)` C2 < 300 ms (`cargo bench -p amg-subd --bench to_mesh`, 8 threads). 2. The FRM-16 tests still pass: closed, oriented, manifold output, max sampled distance to the limit surface ≤ the tolerance. 3. If adaptive: no T-junctions (MESH-02 report clean on C1, C2). |

## Testing
- **Oracle:** OpenSubdiv fixtures (FRM-01, FRM-05), generated by the `osd-oracle` tool and
  committed; Stam exact evaluation (test-only) near extraordinary vertices (FRM-15).
- **Property tests (`proptest`):** cage validity after random op sequences, id monotonicity,
  symmetry preservation under random drags, `AMGS` round trip, stencil `apply_partial` equals
  `apply`.
- **Golden geometry (`tests/golden/subd/`):** limit-mesh volume/area/bbox per primitive;
  converted solids (`check`, volume, face counts, G1 angles, deviation).
- **Differential:** `PatchTable::eval` vs `refine`; packed vs unpacked conversion; `to_mesh_tol`
  vs `closest_point`.
- **UI:** kittests per tool (`AppHarness`), WARP snapshots of the three display modes.
- **Fuzz:** `AMGS` decode, random topology sequences (FRM-14).
- **Benchmarks (`criterion`):** C1–C3 (below).

## Performance targets
Reference cages (built in `amg-subd` tests): **C1** 6×6×6 box form with 8 creased edges
(216 faces); **C2** organic character-like cage, 2 000 faces, 24 extraordinary vertices,
2 semi-sharp loops (generated from a quadball + random subdivides with a fixed seed);
**C3** 20 000 faces (C2 subdivided once, plus noise).

| Operation | Target | WP |
|---|---|---|
| `refine` C2 level 3 | < 20 ms | FRM-01 |
| `StencilTable::build` C2 level 3 | < 100 ms | FRM-15 |
| `StencilTable::apply` C2 level 3 (≈ 128 k points) | < 2 ms (8 cores) | FRM-15 |
| Edit Form drag preview C2 | p95 frame ≤ 16 ms on the UI thread | FRM-03 |
| Edit Form drag preview C3 | UI never blocks > 16 ms; preview latency < 100 ms (job) | FRM-03 |
| `to_mesh_tol(0.01 mm)` C2 | < 300 ms | FRM-16 |
| SubD → B-rep C2 (unpacked) | < 5 s (job, cancellable) | FRM-06 |
| Recompute of a document after a form edit | only the form node and its dependents recompute (vision: < 500 ms budget for typical parts) | FRM-16 |

## Open questions
1. (from S02, 2026-10-20) FRM-06 should depend on BREP-03 (B-spline `make_face`) + BREP-10 (sew).
   **Resolved 2026-11-08 (refinement):** FRM-06 deps are BREP-03, BREP-10, KH-07, DOC-06,
   FRM-16.
2. (from S20, 2026-10-20) FRM-06 should build on `amg-nurbs`; this needs the layering edge `amg-subd → amg-nurbs` (QUESTIONS #41).
   **Resolved 2026-10-20 (owner, QUESTIONS #41):** the edge is allowed (architecture crate table
   and the layering test updated). FRM-06 may depend on `amg-nurbs`.
3. Own Rust evaluator vs FFI to OpenSubdiv. **Decided 2026-11-08 (refinement), confirmed
   2026-11-09 (owner, QUESTIONS #100):** own Rust, OpenSubdiv as a test oracle behind
   `osd-oracle` (note §2).
4. Finish Form output. **Resolved 2026-11-09 (owner, QUESTIONS #101):** Finish Form adds or updates a
   `form.convert` node producing a B-rep body (Fusion behaviour; preference `FinishOutput`).
5. Foreign formats for FRM-10. **Resolved 2026-11-09 (owner, QUESTIONS #102):** OBJ control cages plus
   `.tsm`; `.tsm` is a stretch goal gated on owner-supplied samples (note §11).
   **Changed 2026-11-10 (owner):** no `.tsm` samples exist, so FRM-10 reads OBJ control cages
   only (option (a)). A `.tsm` reader becomes a new WP only if sample files turn up.
6. Packed conversion as the default once FRM-11 lands? Decide from FRM-11's fillet results;
   unpacked stays the default until then (Rhino's default is packed, Fusion's conversion gives
   one face per T-spline face region). **FRM-11 results (2026-12-07):** fillets work equally on
   both, packed is faster and has far fewer faces, unpacked keeps references through crease
   edits. Recommendation: keep unpacked as the default; the owner decides (QUESTIONS #116).

## Refinement log
### 2026-11-08 - S09-refine (lane C refinement)
- **Read:** AGENTS.md, vision, architecture, ADRs (ADR-009, ADR-013, ADR-014), roadmap,
  QUESTIONS, S01 (geometry stubs, `BodyGeom::Form`, persistent naming rules, direct mode, body
  codec), S02 (§4 builders, `geom` types, kernel trait), S07 (MESH-01 `HalfEdgeMesh`, MESH-03,
  MESH-15 falloff, MESH-16 feature pattern), S08 and its 2026-11-08 log (pattern for stub swap
  and oracle), S11 (module registry, contextual tabs, `Tool`, `BodyTessellator`,
  `EditAction`, UI-06), S12/S16 (body kinds at export), S20 (`amg-nurbs` surface API, KH-07/
  KH-12), `docs/notes/persistent-naming.md` (Form bodies body-level only). Code:
  `crates/amg-subd` (empty crate, deps core/jobs/brep/mesh; doc says lane A),
  `crates/amg-features/src/mesh` (serde structs, `register_feature!`, `OutputMode`,
  `input_mesh`/`emit`), `crates/amg-doc` (`stub::SubdMesh`, `BodyGeom::Form`,
  `stub:form` codec tag), `crates/amg-mesh/src/halfedge` (triangle-only directed edges).
- **Researched:** Fusion's Form environment tool set and timeline behaviour (Fusion help pages
  for Edit Form, primitives, utilities, Pull); OpenSubdiv `Sdc` options and crease rules
  (Chaikin, boundary interpolation), `opensubdiv-petite` (Apache-2.0 wrapper; 0.3.1 docs build
  fails); Rhino `ToNURBS` (packed/unpacked, extraordinary vertex options none/G1/G1x/G2, packing
  as post-process); Stam 1998; Nießner et al. 2012; Loop et al. 2009; Peters 2000; Halstead et
  al. 1993; Instant Meshes (BSD-3), QuadriFlow (MIT, LGPL Eigen part unless
  `BUILD_FREE_LICENSE`), `quadrs` (MIT). Details and sources in `docs/notes/subd-modeling.md` §0.
- **Decided:**
  - Own n-gon half-edge cage (amg-mesh's is triangle-only) with stable, never-reused ids.
  - Own evaluator; OpenSubdiv is a fixture oracle only (owner-confirmed, QUESTIONS #100).
  - One `form.create` node per form holding the authored cage (Fusion model), base64 `AMGS` in
    `design.json`; undo per edit through `EditFeature`.
  - `form.convert` (B-rep or mesh) instead of teaching solid features about Form bodies; Finish
    Form inserts it by default (owner-confirmed, QUESTIONS #101).
  - Form bodies stay body-level for references; the converted B-rep carries cage-id tags.
  - G1 at extraordinary vertices via Peters' construction with a double knot (Rhino "G1x"
    shape); G2 rejected (bulges).
  - Picking of cage elements is tool-internal; no S11 framework change.
  - Sharpness tags are f32 to match OpenSubdiv exactly (tags, not geometry).
- **WP changes** (IDs other specs reference: only the roadmap, by range FRM-01..06 and FRM-07,
  FRM-08; meanings kept):
  - FRM-01: Done-when made measurable; exact evaluation split out to FRM-15.
  - FRM-02: deps FRM-17 (dialogs live in the FORM tab); adds pipe and face.
  - FRM-03: deps FRM-15, FRM-17, UI-06 (was FRM-01, UI-06).
  - FRM-04: insert edge/point, subdivide, delete, extrude; bridge, fill hole, merge, weld moved
    to new FRM-18. Deps FRM-03.
  - FRM-05: deps FRM-03; "sharpen" is the semi-sharp crease value.
  - FRM-06: deps FRM-16, BREP-03, BREP-10, KH-07, DOC-06 (was FRM-01, BREP-10); packed output
    split to FRM-11.
  - FRM-07: now pull, interpolate, flatten (P3); thicken moved to FRM-12 (P2, it matters for
    printing open forms), match to FRM-13. Deps FRM-04, FRM-15.
  - FRM-08: deps FRM-06, FRM-07, MESH-06 (fit needs the §8 solve).
  - New: FRM-09 (sketch-driven creation, P3), FRM-10 (foreign T-spline/SubD import, ADR-009
    note, P3), FRM-11 (packed conversion), FRM-12 (thicken), FRM-13 (match, repair, P3),
    FRM-14 (benches and fuzz), FRM-15 (exact evaluation, stencils), FRM-16 (timeline
    integration, mesh conversion), FRM-17 (Form environment shell, display), FRM-18
    (topology tools II).
- **Roadmap:** Phase 5 C lists FRM-01..06, FRM-11, FRM-12, FRM-14..18; Phase 6 lists FRM-07,
  FRM-08, FRM-09, FRM-10, FRM-13. All deps are in Phase 5 or earlier (UI-05/UI-06/DOC-06/
  KH-12/BREP-10 Phase 2, KH-07/UI-20/RND-07/MESH-16 Phase 1, SK-19 and IO-05 earlier).
- **Questions for the owner:** QUESTIONS #100 (evaluator), #101 (Finish Form output), #102
  (FRM-10 formats).
- **Requests to other specs:** S01 (stub swap + codec, implemented by FRM-16), S16
  (`mesh_for_export` for Form bodies). Each is a short dated note in that spec.
- Status set to `Refined`.

### 2026-11-09 - owner answers moved in
- QUESTIONS #100 (own evaluator, OpenSubdiv oracle only), #101 (Finish Form adds/updates `form.convert` B-rep; FRM-17 Done-when 2 already matches), #102 (FRM-10 reads OBJ + `.tsm`). `.tsm` research: no public specification found; text-based; the only open implementation is LGPL-3.0, so FRM-10's `.tsm` part is a stretch goal that needs owner sample files and a clean-room reader (FRM-10 Done-when 4, note §11). Open questions 3-5 updated.

### 2026-11-10 - owner changes QUESTIONS #102 to (a)
- The owner has no `.tsm` files, so FRM-10 drops the `.tsm` reader and its stretch Done-when 4.
  FRM-10 reads OBJ control cages only. Note §11 keeps the `.tsm` research for a later WP.

### 2026-12-05 - FRM-01 implemented (lane C, branch `engels-hub/frm-01`)
- **Landed in `amg-subd`:** `SubdCage` (n-gon half-edge arenas with tombstones, ids never
  reused, sharpness/freeze tags, validation, symmetry slot), `CageBuilder`, `SubdOptions`,
  `SubdError` (+ `Diagnostic`), `AMGS` v1 encoding with a blake3 checksum and
  `content_hash`, Catmull–Clark refinement with OpenSubdiv 3.6 rules (`eval::level`: dense CSR
  levels built parent → child without hashing; smooth/crease/corner/dart, semi-sharp Uniform
  and Chaikin with OSD's f32 sharpness arithmetic and fan order, both boundary modes, both
  triangle rules, fractional parent/child rule blending), limit position and tangent masks
  (incl. the Biermann irregular-crease tangent), `refine`, `refine_points`,
  `limit_of_vertices`. Crate docs say lane C.
- **Oracle:** `tools/osd-fixtures/osd_oracle.cpp` (C++ against OpenSubdiv v3.6.0 CPU
  sources, built by hand outside the repo, no FFI) + `osd-fixtures` binary (feature
  `osd-oracle`) generate 29 fixtures in `testdata/subd/osd/` (4.4 MB JSON). Measured: refined
  points (levels 1–3) within 1.5e-15 mm, limit points (levels 0–3) within 2.0e-15 mm, level-0
  limit tangents bit-equal, faces equal as cyclic lists, normals at level 1 within 1e-9 rad;
  tolerance is 1e-12 × diagonal. A second test checks the fixtures discriminate the options
  (switching crease method, boundary mode or triangle rule misses by > 1e-6 × diagonal).
- **Measured** (`cargo bench -p amg-subd --bench refine`, release, shared 2026 dev machine):
  `refine` C2 level 3 **16.9 ms** (target < 20 ms), C2 level 2 4.2 ms, level 1 0.89 ms,
  C1 level 3 1.9 ms, `limit_of_vertices` C2 0.28 ms. Per-element rayon loops (fixed chunking,
  no reductions), so results are identical on any thread count.
- **Reference cages** (`crates/amg-subd/tests/common/mod.rs`, also used by the bench): C1 = 6×6×6
  box (216 faces, 8 infinitely sharp edges); C2 = 18×18-per-side quadball with two 7-segment
  limbs extruded from single faces, 2 000 faces, 24 extraordinary vertices, two semi-sharp base
  loops (1.5 and 2.5), fixed-seed noise.
- **Deviations / clarifications:**
  - `refine(cage, 0)` of a cage with non-quad faces returns level 1 (`LimitMesh::level` says
    so): a quad list cannot hold n-gons.
  - `LimitSample::du/dv` are OpenSubdiv's `Limit` first-derivative tangents (unnormalised,
    oriented by the vertex fan: `du` along the first fan edge); `face` is the first face of the
    fan, `uv` the vertex's corner in it for quads and `[0, 0]` otherwise. FRM-15 will give
    patch-parametric derivatives.
  - `pub use mesh::SubdMesh` is not there yet (FRM-16, with the `amg-doc` stub swap);
    `SubdCage::transformed` is FRM-03 (needs `edit::SoftFalloff`).
  - Topology editing is a crate-private draft (`cage::Draft`: add/remove faces and vertices,
    reassemble) used by the decoder and the id-reuse proptest; FRM-02 makes its public form.
- **Additive public API** beyond the Interfaces block (listed under Interface changes):
  `SubdCage::{id_counters, contains_vertex, contains_edge, contains_face, face_edges,
  find_edge, vertex_faces, edge_halfedges, halfedge_origin, halfedge_face, halfedge_next,
  halfedge_prev, halfedge_twin}`, `CageBuilder::corner`, `eval::MAX_LEVEL`,
  `symmetry::{Symmetry, SymmetryKind}` with `Symmetry::orbits`.
- **Leftovers:** none blocking. FRM-15 should reuse `eval::level::Level` (crate-private) for
  feature-adaptive refinement; the bench runs at ~85 % of the budget on this machine, so a
  serial topology split is the next thing to parallelise if the reference machine is slower.

### 2026-12-06 - FRM-15 implemented (lane C, branch `engels-hub/frm-15`)
- **Landed in `amg-subd::eval`** (crate-private modules `local`, `patch`, `query`,
  `stencil`; `level` gained weight sinks so the same rule code yields points or stencil
  weights, bit-identical for `refine`):
  - `PatchTable`: feature-adaptive isolation on truncated local meshes (2-ring extraction per
    face, cut edges stored infinitely sharp, non-manifold fan runs split), regular bicubic
    B-spline patches including boundary/crease/corner phantom rows (`2·P1 − P2`, corner rule by
    which face edges are sharp), Gregory end caps (20 points per patch; smooth corners after
    Loop–Schaefer/OpenSubdiv `GregoryBasis`, crease/corner corners from sector tangents),
    a patch quadtree per root face and a BVH over patch boxes. `eval` returns position, first
    and second derivatives in the root face's parameters (chain rule through the quadtree
    frames). `closest_point` is a best-first BVH traversal with projected damped Newton from
    seeds (Gauss–Newton fallback, backtracking); `ray_cast` is BVH traversal + 3×3 Newton.
  - `StencilTable`: hybrid. Root quads whose 4×4 neighbourhood is a phantom-free regular
    patch are "blocks" (16 cage indices + one shared B-spline weight table for the
    (2ᴺ+1)² dyadic parameters, position and both tangents); every other display point is a
    sparse f64 row composed level by level from `Level::child_weights` and the limit masks,
    with a pass that only composes rows the display actually needs. Per-vertex recipe,
    parallel `apply`; reverse CSR indexes (vertex → blocks, vertex → rows) drive
    `apply_partial`. Normals as `refine`, with the same area-weighted fan fallback for
    degenerate tangents.
- **Measured** (tests in `src/eval/patch/tests.rs`, `tests/patch_queries.rs`,
  `tests/stencils.rs`; benches `stencils`, `patch_table`, release, `RAYON_NUM_THREADS=8`,
  shared 16-thread dev machine):
  1. `eval` at refined-vertex parameters vs `refine` limit points, levels 1–4, all 29 FRM-01
     fixtures: 145 203 vertices, worst **5.4e-16 × diag** (tol 1e-9). Regular faces vs the
     analytic bicubic B-spline: **0** (bit-equal; tol 1e-12).
  2. vs a test-only Stam evaluation (`patch/tests/stam.rs`, step-by-step subdivision of the
     2N+8 points), isolation level 6, valence 3/5/8: **3.1e-17 / 4.1e-17 / 2.5e-17 × diag**
     (tol 1e-6).
  3. `closest_point` of 10 000 points within 5 mm of C2 vs brute force (17×17 samples per
     root face, every face near the nearest sample refined by a derivative-free pattern search
     on `eval`): worst **3.0e-14 mm** (tol 1e-6).
  4. `apply` vs `refine` on C1 (levels 0–4), C2 (0–3), a mixed prism with n-gons, triangles,
     semi-sharp creases and a corner (both option sets, 0–4), an open grid (both boundary
     modes): worst **4.8e-16 × diag** (tol 1e-12), normals within cos 1 − 1e-12.
     `apply_partial` after moving 10 vertices is bit-equal to a full `apply` (C2 ×3, C1, plus
     a 24-case proptest), and the touched list covers every changed point.
  5. C2 level 3: `apply` **1.16 ms** (target < 2 ms, 8 threads), `build` **20.6 ms**
     (target < 100 ms); `apply_partial` (10 vertices) 0.29 ms. C1 level 3: build 4.2 ms, apply
     0.36 ms. Patch table C2 level 6: build 7.1 ms; `eval` 0.11 µs/call (1 000 random);
     `closest_point` 86 µs/query.
- **Deviations / clarifications:**
  - End caps evaluate exactly. My estimate, confirmed by the test, is that a polynomial end
    cap cannot meet Done-when 2: plain Gregory patches at level 6 miss Stam by **1.7e-5 /
    8.2e-5 / 4.2e-4 × diag** (valence 3/5/8). So `eval` inside an end cap refines its stored
    local mesh further on demand (at most 50 more levels) until the parameter lies in a
    regular B-spline patch. At the extraordinary corner itself the position comes from the
    exact limit mask, and the derivatives come from the Gregory patch. The Gregory patches
    are still built: they serve as the fallback and give the corner derivatives. A test-only
    `eval_gregory_only` reports their error. Cost (release, valence-5 disc, 1 000 end-cap
    parameters): 11.8 µs per `eval` in an end cap, against 0.08 µs on a regular patch.
    End-cap area shrinks 4× per isolation level.
  - Done-when 1 compares only vertices whose limit mask is exact, which excludes 309 of
    145 512. OpenSubdiv's limit masks, which `refine` reproduces, treat a vertex next to a
    still-decaying semi-sharp edge as if the sharpness were already spent, and treat a dart
    as smooth. Those `refine` points are therefore only near the limit surface at that level.
    `eval` is exact there. The coordinator amended Done-when 1 to match (2026-12-06, pending
    the owner, QUESTIONS #113, which also covers the exact end caps).
  - `ClosestPoint` gained `sub: u8`, because a point on an n-gon needs its sub-domain to be
    re-evaluated. `ray_cast` returns the same struct.
  - `PatchTable::build` clamps the isolation level to 1..=10. `StencilTable` follows
    `refine`'s level clamping and n-gon level-0 rule exactly, so its output layout matches.
- **Leftovers:** none blocking FRM-16/FRM-03.
  - The stencil `build` is at about 20 % of its budget on C2. If a larger cage (C3) needs a
    faster build, profile it first; caching sparse rows per local configuration is the
    obvious candidate.
  - If FRM-14's benches show end-cap `eval` is hot (for example dense sampling for
    `to_mesh_tol`), memoise the on-demand refinement per end cap.

### 2026-12-06 - FRM-16 implemented (lane C, branch `engels-hub/frm-16`)
- **Landed in `amg-subd`:** `SubdMesh` (`mesh.rs`): shared cage plus `OnceLock` caches
  (stencil table per level 0–6, patch table at isolation 6, memoised content hash), `empty()` /
  `is_empty()` for the old placeholder, manual `Debug`; `to_mesh(level)` (refine → two
  triangles per quad along the shorter diagonal, one face group per root face with group id =
  `FaceId`, limit normals as vertex normals); `to_mesh_tol` / `to_mesh_tol_level` /
  `chord_error`. `eval::Refiner` (crate-private) refines one level at a time and carries the
  parameter frame of every quad (the FRM-15 test helper's quadtree frames), so `to_mesh_tol`
  never restarts from level 0. `serde_b64` (standard padded base64 of the `AMGS` bytes; new
  dependency `base64 = "=0.22.1"`, already in `Cargo.lock`, MIT OR Apache-2.0,
  `THIRD_PARTY.md` row added). `convert::{BrepOpts, ExtraordinaryMode}` (types only, so
  `ConvertTarget::Brep` has its final serde shape; conversion is FRM-06).
- **Chordal error** (`to_mesh_tol`): per refined quad, exact `PatchTable::eval` at 7 parameters
  (centre on the split diagonal, 4 edge midpoints, 2 triangle centroids) against the same
  linear combination `T` of the quad corners, measured as `|n · (S − T)|`. A first version
  used the full distance from `S` to the quad's triangles. On C2 that measured 0.077 mm at
  level 3 where the true distance (`closest_point` from `T`) is 0.012 mm: next to the
  2.5-sharp crease at a valence-5 vertex, the tangential drift between a parameter and its
  linear image is ~20× the real gap. The normal component matches `closest_point` within 3 %
  at the worst samples (level 4: 0.02935 vs 0.02851 mm). Each level re-measures only the root
  faces that failed the previous one, since refinement shrinks the deviation; `chord_error`
  measures every face, and the tests check the chosen level against it.
- **`amg-doc` (S01, additive, logged there):** `stub::SubdMesh` is `pub use amg_subd::SubdMesh`;
  the body codec writes Form bodies as `AMGS` (`SubdCage::write_binary`) and reads them back
  validated with the same hash. `stub:form` still decodes, to `SubdMesh::empty()`, which encodes
  back as `stub:form`, so old files load and re-save byte-identical. One test file of lane F
  (`amg-features/tests/sim_generative.rs`) changed `SubdMesh::default()` to `SubdMesh::empty()`.
- **Landed in `amg-features::form`:** `FormFeature` (`form.create`, v1; `replaces` edits an
  existing Form body in place), `FormConvertFeature` (`form.convert`, v1) with
  `ConvertTarget::Mesh` through `mesh_for_export` inside the recompute job (progress and
  cancellation from the job; a cancel gives `FeatureError::Cancelled`). `ConvertTarget::Brep`
  fails with an "S09 FRM-06" message until FRM-06. `OutputMode::{Replace, NewBody}`, `input_form`,
  `FormFeatureError`, and `mesh_for_export` with a process-wide LRU cache keyed by (cage hash,
  `chord_tol` bits), 512 MiB budget; a cancelled run stores nothing. `lib.rs` gains `pub mod form`.
- **Done-when evidence** (debug-profile tests, `cargo nextest`):
  1. `form::tests::form_create_undo_redo_design_json_and_amg_round_trip`: undo/redo of the
     creation and of an edit restore the exact cage hash; the feature JSON re-serialises
     identically, and `design.json` holds `serde_b64::encode(cage)`. Save → load → save gives a
     byte-identical `design.json` and archive, and the loaded document evaluates to the same
     cage hash.
  2. `form::tests::ten_cage_edits_are_ten_undo_steps`: 11 distinct hashes, each of the ten
     undos restores the previous one, the 11th removes the form, and redo replays all 11.
  3. `form::tests::form_convert_to_mesh_is_watertight_and_within_chord_tolerance`: C1 at
     0.01 mm → level 5, 442 368 triangles. The MESH-02 report is clean (closed, oriented,
     manifold, one shell, no degenerate, duplicate or unreferenced elements, positive volume).
     Max distance to the limit surface over 10 000 random points (`closest_point`):
     **2.23e-3 mm** (estimate 6.43e-3 mm).
  4. `form::tests::timing_mesh_for_export_second_call_is_the_same_arc`: same `Arc`,
     **300 ns** for the second call; a fresh `SubdMesh` of an equal cage hits in 51 µs (hash
     computed once).
  5. `cargo nextest run -p amg-doc` passes, including the new `tests/form_body.rs` (codec `AMGS`
     round trip, `stub:form` legacy, baked Form body save/load, old-placeholder document re-save
     byte-identical).
  Also: `a_form_edit_recomputes_only_the_form_and_its_dependents` (performance-table row:
  after an edit of one form only it and its `form.convert` recompute; the other form chain is
  cached). In `amg-subd/tests/form_mesh.rs`, C1 at 0.1 mm → level 3 (sampled 3.4e-2 mm) and
  C2 at 0.05 mm → level 4 (sampled 7.6e-3 mm; estimate 2.9e-2 mm at the crease, which
  10 k samples on 1 M triangles do not hit). The chosen level is the smallest whose full
  estimate fits.
- **Measured** (`cargo bench -p amg-subd --bench to_mesh`, release, `RAYON_NUM_THREADS=8`,
  shared 16-thread dev machine): C2 `to_mesh_tol(0.01)` **520 ms cold / 499 ms warm** (level
  5, 4 096 000 triangles; **misses the < 300 ms target**), C2 at 0.05 mm 120 ms (level 4), C1 at
  0.01 mm 51 ms (level 5), C2 `to_mesh(3)` 16.4 ms. Profile of the C2 0.01 run: level-5
  topology split + interpolation 203 ms, level-5 limit positions and normals 167 ms,
  `IndexedMesh` build 64 ms, all coarser levels together ~120 ms, chordal checks ~35 ms. The
  target assumed C2 fits at level 3 or 4. The 2.5-sharp limb crease needs level 5 for
  0.01 mm (level-4 deviation 0.029 mm, confirmed by `closest_point`), and level 5 alone costs
  ~430 ms with the FRM-01 refinement. Follow-up **FRM-19** (new row): parallel refinement or
  crack-free per-face adaptive levels.
- **Busy feedback:** `form.convert` runs inside the recompute job (`Document::recompute*` on
  `amg-jobs`). `to_mesh_tol` reports progress per level ("Refining the form to level n") and
  checks cancellation in every 2 048-quad chunk. No UI in this WP: FRM-17 shows the job.
- **Deviations / clarifications:**
  - `SubdMesh` has no derived `Debug` (it would print whole tables), but a summary `Debug`.
  - `chord_tol` that is not finite and positive gives level 6 in `to_mesh_tol`; the feature
    refuses it in `validate`.
  - `FormConvertFeature` uses `amg_features::mesh::OutputMode` as specified. `Replace` turns the
    Form body into a mesh body with the same `BodyId`.
  - `amg-app` does not call `amg_features::form::link()` yet (lane D's `main.rs`); FRM-17
    references the module, which links the registrations.
- **Leftovers:** FRM-19 (budget above). S12's `amg-features::io::export` still refuses
  `BodyGeom::Form` (`UnsupportedBody`). Wiring S12 export and S16 build items to
  `mesh_for_export` belongs to their WPs under the cross-spec contract, so it is not done here.

### 2026-12-06 - FRM-06 implemented (lane C, branch `engels-hub/frm-06`)
- **Landed in `amg-subd::convert`** (`convert.rs` became `convert/{mod, plan, build, measure,
  brep, tests}.rs`):
  - `plan`: one domain per quad, n per n-gon (the FRM-15 sub-domains). A root with ≥ 2
    extraordinary corners (an end-cap leaf touches it) is split in 4. Each domain gets a
    rotation that puts its extraordinary corner at patch `(0,0)` and keeps the orientation.
    Domains around one extraordinary vertex form a group that shares the corner-cell size.
  - `build`: the knot lines are the union of the `PatchTable` leaf boundaries of the domain
    (new crate-private `PatchTable::{leaf_squares, sub_count}`). There are none inside the
    corner cell `[0, h]²`, `h = 2^-g`, and there is a double knot at `h`. Each exact cell's
    Bézier net comes from 4×4 exact `eval` samples. B-spline control points come from blossoms
    (dual functionals), so regular patches are the limit surface exactly (≤ 1e-13 mm measured).
  - The corner cell has four free control points: P, the two handles along the exact corner
    tangents (lengths by least squares on the exact edge curves), and the twist. The twist is a
    3×3 least squares with three kinds of rows. G1 rows put the cross derivative along the
    exact surface normal made perpendicular to the edge tangent. Normal-distance rows (weight
    1) and parameter rows (weight 0.05) keep it near the surface. `Approximate` uses only the
    parameter rows.
  - Groups that exceed 80 % of the G1 or deviation budget halve `h`, at most down to level 6
    (`MAX_EV_LEVEL`). On C2, 24 groups → 16 → 4 → 0 in three rounds.
  - `measure`: 9 samples per patch side on both sides of each smooth edge, angle by
    `atan2(|n1×n2|, n1·n2)`; 16×16 deviation samples per patch.
  - `brep::to_brep`: `make_face` (B-spline, `Natural`) per patch, then `sew` with history
    (`make_solid` for a closed cage). Tags go into `history.tags`: face tags through the history
    outputs; edge tags by matching the edge's end vertices to patch corners. Where sewing cut an
    edge, the larger, more specific tag wins.
  - Tags: `face_tag = (FaceId << 8) | sub`, with split domains `sub = 128 + 4·sub + child`.
    `edge_tag = 1<<63 | edge<<8 | segment` (0 whole, 1–2 halves, 3+ quarters).
    `inner_edge_tag` covers n-gon spokes and split lines.
- **Landed in `amg-features::form`:** `ConvertTarget::Brep` runs `to_brep` inside the recompute
  job with `op_kernel`. A closed form gives a solid body, an open one an open surface body with
  a warning; a missed accuracy budget gives a warning. `validate` refuses a `sew_tol` that is
  not finite and positive. `FormConvertFeature::brep(body, opts)`. Names: anonymous operands
  per patch through `NamingBuilder::from_history`, and every face gets
  `generated(Face, i, Role::new("FormFace", face_tag), None)` (`FORM_FACE_ROLE`). Edges and
  vertices are named from their faces by the DOC-06 rules. The FRM-16 test that expected the
  "FRM-06" error now expects a solid (or a kernel error without OCCT).
- **Done-when evidence** (debug-profile tests; `--features amg-brep/occt` for the B-rep items):
  1. `amg-subd/tests/convert.rs::brep::subd_to_brep_primitives` and `subd_to_brep_c2_job`.
     C1, C2, box, quadball, cylinder (n-gon caps), sphere (triangle fans) and torus pass
     `check` and are `ShapeKind::Solid`. Open plane, single face, pipe and open tube give a
     valid shell with no solid. One face per patch; C2 has 2 078 faces, 4 176 edges and 2 100
     vertices (χ = 2).
  2. G1 (`subd_to_patches_*`, 9 samples per side, both sides):
     - regular edges ≤ **5.7e-12 rad** (C2);
     - edges at extraordinary vertices: C1 1.40e-3, C2 4.30e-3, quadball 3.27e-3, cylinder
       **5.72e-3** (worst), sphere 3.15e-3 rad. The budget is 0.5° = 8.73e-3 rad.
  3. Deviation (16×16 samples, in `ConversionReport`):
     - regular patches ≤ **8.5e-14 mm**;
     - extraordinary patches: C1 1.06e-2 mm (0.010 % of the 103.9 mm diagonal), C2 3.67e-3
       mm (0.0018 %), cylinder 4.03e-3 mm (0.0098 %).
     - Gap between neighbours ≤ 2.6e-13 mm.
  4. Volume against the level-5 limit-mesh volume: C2 3.9e-6, C1 2.3e-5, box 1.0e-4, quadball
     6.3e-5, cylinder 2.3e-4, sphere 2.4e-4, torus 2.2e-4 relative (budget 1e-3). The level-5
     mesh is inscribed, which accounts for most of the difference.
  5. `amg-features` `form::tests::brep_naming::subd_to_brep_fillet_keeps_its_edge_after_a_form_edit`
     (occt): a 30 mm box form with its 12 cube edges creased is converted, and a 2 mm fillet is
     put on the middle piece of a top cube edge. Moving the 4 inner bottom vertices 6 mm down
     changes the volume from 26 974 to 28 991 mm³. The fillet stays `Ok`, and its reference
     resolves `Exact` to the same name (`FormFace#…`). Golden
     `subd_to_brep_fillet_after_edit.toml`.
  6. C2 as an `amg-jobs` job (`subd_to_brep_c2_job`): progress rises through 192 distinct
     values (patches 0–30 %, faces 30–60 %, sewing 60–100 %). A cancel after 35 % ends
     `Cancelled` in 17–23 ms.
     - Bench `cargo bench -p amg-subd --features amg-brep/occt --bench convert` (release,
       `RAYON_NUM_THREADS=8`, shared 16-thread dev machine): **C2 `to_brep` 2.38 s**
       [1.97, 2.77], within the < 5 s budget.
     - `to_patches`: C2 45 ms (G1) / 38 ms (approximate); C1 27 ms. The rest is OCCT
       `make_face` and `sew`.
  - Goldens `tests/golden/subd/subd_to_brep_{c1, c2, box, quadball, cylinder, sphere, torus,
    plane, face, pipe, tube}.toml` (patch structure, G1 and deviation, topology, volume,
    area, bbox).
- **Busy feedback:** `form.convert` B-rep runs in the recompute job, with progress messages
  "Converting the form to NURBS patches", "Checking G1 at extraordinary vertices",
  "Building faces" and "Sewing faces", and checkpoints per 256 patches and per 64 faces.
  Measured C2 2.4 s in release; no UI in this WP (FRM-17).
- **Deviations / clarifications:**
  - Note §7.3 asks for Peters 2000 control points and a double knot at ½. Instead, G1 at
    extraordinary vertices comes from a least-squares twist in an adaptive corner cell, with
    the double knot at `h = 2^-g` (`g` ≥ 1, ½ at most). That cell is the only approximated
    part, so far less of the patch deviates. It is G1 to the measured 0.33° worst case, not
    exactly G1. Budgets are checked per vertex group, and the cell shrinks until the group is
    under 80 % of both budgets.
  - Note §7.1 refines semi-sharp creases locally. Here the knot lines follow the FRM-15
    patch-table leaves, which already isolate semi-sharp creases, so those regions are exact
    B-spline pieces with interior knots (C2 near its 2.5-sharp crease: regular deviation
    ≤ 8.5e-14 mm).
  - The deviation inside the corner cell is measured by Gauss–Newton projection onto the
    patch's own root domain. This is an upper bound of the distance to the limit surface and
    matches `PatchTable::closest_point` within 1e-5 mm on C2, at 1/300 of the cost.
    `closest_point` made `to_patches` take 7.7 s.
  - `ConversionReport` gains `max_deviation_regular`, `max_deviation_ev`, `max_gap`,
    `ev_patches`, `bbox_diagonal` and `g1_samples`. `PatchSurface` gains `extraordinary`,
    `table_uv` and `corner_cell`. There are new consts for the budgets and `SPLIT_SUB_BASE`,
    and `inner_edge_tag`.
  - FRM-02 primitives do not exist yet. The tests build the cages from polygons in
    `amg-subd/tests/common` (box, quadball, cylinder with n-gon caps, sphere with triangle
    fans, torus, wavy plane, single face, bent pipe, open tube). FRM-02 should reuse these as
    its conversion checks.
  - `BrepOpts::packed` is ignored until FRM-11.
- **Leftovers:**
  - `make_face` runs sequentially and is ~1 s of the 2.4 s. A parallel version needs a
    thread-safe kernel call (BREP lane); not needed for the budget.
  - FRM-14 should add the `convert` bench to CI.
  - Face role indices are `u32`, so `face_tag` is truncated for `FaceId ≥ 2^24` (`u32::MAX`
    is used then, and names would collide). That is far above the cage sizes we have.

### 2026-12-07 - FRM-17 implemented (lane C, branch `engels-hub/frm-17`)
- **Landed in `amg-ui::form`** (`form.rs`, `form/{display, session, tool, prefs}.rs`):
  - Create Form (Design > Solid > Create, dropdown) adds a `form.create` node and opens it. The
    FORM tab shows while the context `form.edit` is active, with the groups CREATE, MODIFY,
    SYMMETRY, UTILITIES (the display modes) and FINISH FORM.
  - Editing a form node from the timeline (`EditAction::StartTool`) rolls the marker back to just
    after it, as one undo entry "Edit Form". Nothing downstream recomputes while the cage changes.
  - Finish Form is one undo entry: the `form.convert` node if one is needed, and the marker back
    where it was. With `FinishOutput::Brep` it adds nothing when the body already has a replacing
    `form.convert` (whose target the user may have changed) or when a later form edits the body.
    A conversion that keeps the Form body stays before the new one.
  - Esc undoes the entry while nothing has changed. After an edit it keeps the form open with a
    notice. The session also ends when its node is deleted or suppressed or its entry is undone.
    Saving in a rolled-back session writes the marker Finish Form would restore.
  - `FormTessellator` (limit points and normals of `eval::refine`, one normal per side at
    infinitely sharp creases, one limit curve per cage edge) and `CageTessellator` (Box display).
  - Preferences page "Form": `[form] finish_output = "brep" | "subd"`.
- **Landed in `amg-features::form`:** the generic dialog "Convert Form" for `form.convert`
  (Design > Solid > Modify): body, B-rep or mesh, star points, tolerance, output.
- **Done-when evidence** (`amg-ui/tests/form_environment.rs`, debug profile):
  1. `create_form_shows_the_form_tab_and_finish_hides_it`,
     `esc_cancels_create_form_and_leaves_no_node` (no undo entry is left either).
  2. `finish_adds_one_convert_also_after_re_entering` (re-entered, edited and finished twice).
     With the kernel (`--features testing,occt`),
     `finishing_a_c2_form_gives_a_solid_without_blocking_a_frame` gets one healthy solid, also
     after an edit.
  3. `ctrl_1_2_3_switch_the_display_mode`; `gpu_display_mode_snapshots` compares the app's own
     viewport on WARP with `tests/snapshots/form_{box, control_frame, smooth}.png`.
  4. `a_c2_form_is_displayed_from_jobs_without_blocking_a_frame`: ten C2 edits and seven mode
     changes at Normal quality, 57 frames, p50 0.63 ms, max **7.2 ms**, none over 16 ms. With the
     job threads held, 3 of 4 queued tessellations are superseded and the last mode is shown.
     These are UI-thread times with the harness's null scene backend, so without GPU uploads.
  5. `every_face_of_c1_round_trips_through_the_pick_map`: all 216 faces and 432 edges, in Box and
     Smooth display; every triangle belongs to the face its sub-id names.
- **Busy feedback:** C2 tessellation takes 6 / 11 / 37 ms (Preview / Normal / Fine) in the "Display
  body" job. Finish Form on C2 takes **6.5-6.7 s** until the solid is shown (conversion and its
  tessellation, debug profile). It runs in the recompute job; the status-bar activity showed in
  940 of 961 frames and the longest frame was 5.5 ms.
- **Deviations / clarifications:**
  - A new form starts with a 20 mm box, because `form.create` refuses an empty cage and FRM-02's
    primitives do not exist yet (QUESTIONS #115).
  - The control frame is drawn by the document layer, not by the active tool, so it stays while
    other tools run.
  - The display mode applies to the open form. Elsewhere Form bodies are shown smooth.
  - The Box display needed one additive framework hook (S11 Interface changes 2026-12-07).
  - At a dart (a crease that ends inside the surface) the displayed limit point depends on the
    refinement level, by about 0.2 mm on C1's 10 mm faces: OpenSubdiv's limit mask, see
    QUESTIONS #113.
- **Leftovers:**
  - CREATE, MODIFY and SYMMETRY are empty until FRM-02, FRM-03, FRM-04, FRM-05 and FRM-18. Create
    Form should then open an empty form (QUESTIONS #115).
  - Picking cage elements is FRM-03; the session's base tool picks nothing.
  - Direct modeling has no timeline, so Create Form is disabled there.
  - Convert Form's tolerance is a constant: `ConvertTarget::Mesh` stores a number, so parameters
    cannot drive it.
  - `finish_output` is read from a process-wide static, because layers cannot read the
    preferences (request to lane D in S11).

### 2026-12-07 - FRM-11 implemented (lane C, branch `engels-hub/frm-11`)
- **Landed in `amg-subd::convert`** (new `pack.rs`; `build::build_grid`):
  - A grid cell is a whole cage quad without an extraordinary corner. Two cells join across an
    edge of sharpness 0, if both have the same patch-table depth. So creases (also semi-sharp
    ones), boundaries, n-gons and extraordinary vertices end a grid, and the finely divided faces
    beside a semi-sharp crease form their own strips instead of adding knots to a whole grid.
  - Greedy choice: most cells first, then the squarer grid, then the lowest face. It uses only the
    topology, the creases and the face order, not positions or threads.
  - No vertex occurs twice in a grid, and a closed strip of `n` quads gives grids of at most
    `⌈n/2⌉`. A cylinder therefore becomes two faces with two ordinary edges, and a torus four
    faces. No face has an OCCT seam edge or borders itself.
  - The merged surface is built as FRM-06's exact patches are: Bézier nets from the patch table,
    control points from blossoms, here on one pair of knot vectors with simple knots at the cage
    edges. Its domain is `[0, w] × [0, h]`.
  - T-junctions: `sew` cuts a long side where a neighbour ends (the mechanism FRM-06 uses for
    n-gons). Each output edge gets the tag of the lowest cage edge it runs along.
  - Patches that merge with nothing, and everything without `packed`, are bit-identical to FRM-06.
- **Landed in `amg-features::form`:** `form.convert` honours `BrepOpts::packed`, with a warning when
  faces were merged, and the Convert Form dialog has the checkbox "Merge regular faces" (off by
  default). Finish Form still converts unpacked.
- **Done-when evidence** (`amg-subd/tests/convert.rs`, `amg-features` `form::tests`):
  1. `packed_face_counts`, `brep::subd_packed_to_brep`: the 6×6×6 box form gives **34 faces** (216
     unpacked; budget 48) and passes `check` as a solid.
  2. `brep::subd_packed_to_brep`, `packed_patches_are_the_same_surface_on_larger_faces`:

     | | Faces unpacked | Faces packed | Volume difference (relative) | Max distance on merged patches |
     |---|---|---|---|---|
     | C1 | 216 | 34 | 1.3e-14 | 1.3e-12 mm |
     | C2 | 2 078 | 155 | 3.9e-14 | 1.2e-12 mm |

     The distance is measured at equal surface parameters, 8 steps per cage quad, so it is an upper
     bound. The other FRM-06 cages (open and closed) pass the same test, with goldens
     `subd_packed_*.toml`. `packed_patches_split_into_the_unpacked_ones` cuts the packed surfaces
     with KH-12's `bezier_strips` and gets the unpacked control points back within 1e-11 mm.
  3. `packed_grids_are_deterministic`: the same grids and bit-identical surfaces on repeated runs
     with 1, 3 and 8 threads, for 12 cages; the same grids after all vertices move.
  4. `brep_naming::packed_fillet_along_a_box_form_edge` (occt, `solid.fillet` on the S20 chain,
     tangent chain on). All 12 cube edges are creased, 10 mm quads; "bulged" has curved sides and
     edges. Golden `subd_packed_fillet.toml`.

     | Form | Radius | Packed | Unpacked |
     |---|---|---|---|
     | 3×3×3 box, 6×6×6 box | 3, 8 mm | direct | direct |
     | 3×3×3 box, 6×6×6 box | 12 mm | direct | only after 4 failed attempts (`unify_same_domain`) |
     | bulged 6×6×6 box | 3, 8, 12 mm | direct | direct |

     Both remove the same volume within 1e-5 relative. The result has 7 faces packed, against 57
     (3×3×3) or 222 (6×6×6) unpacked; the `unify_same_domain` fallback also ends with 7.
- **Measured** (`cargo bench -p amg-subd --features amg-brep/occt --bench convert`, release,
  `RAYON_NUM_THREADS=8`, shared dev machine): C2 `to_brep` **186 ms packed, 1.36 s unpacked**. C2
  `to_patches` 68 ms packed, 37 ms unpacked. A 20 184-face box form: 270 ms and 256 ms.
- **Recommendation for open question 6:** keep unpacked as the default.
  - For packed: C2 converts 7 times faster and has 13 times fewer faces, and large fillets on flat
    sides need no fallback.
  - For unpacked: references survive crease edits (next item), and every fillet that worked
    packed also worked unpacked, so packing is not needed to make fillets succeed.
- **Naming limit** (`brep_naming::packed_names_survive_moves_but_not_every_topology_edit`). Note §7.6
  said that references into packed faces resolve by fingerprint after a topology edit. That holds
  only when the old name is gone, for example when a crease is removed: the edge is found with a
  `FingerprintOnly` warning. When a new crease splits a packed face, the old name stays on the part
  with the lowest face. An edge of the other part is then `NotFound` and its fillet fails, because
  the DOC-06 resolver does not guess while both named faces exist. Unpacked, all these edits
  resolve `Exact`. The note and the warning text are corrected.
- **Busy feedback:** the packing runs inside the recompute job like the rest of `form.convert`
  (progress message "Merging regular faces"). It adds about 31 ms to `to_patches` on C2 and 14 ms
  on the 20 184-face box.
- **Deviations / clarifications:**
  - KH-12's operations are used as the test oracle, not in the construction: surfaces have no knot
    removal, and the blossoms give the simple-knot form directly.
  - The note expected 42 faces for the box (grids per side). Without creases the grids also run
    across the rounded cube edges, hence 34.
- **Leftovers (other lanes):**
  - BREP / KH: one OCCT `MakeFillet` call on C1's crease, which ends at darts, did not return
    within 25 s at 2 mm unpacked and at 3 mm packed (tangent chain off). Through `solid.fillet` the
    packed case was stopped after 9 minutes. The attempt deadline cannot interrupt the call.
  - SOL-20: with the tangent chain on, the pick on C1 grows past the end of the crease onto a smooth
    edge, so the fillet fails as invalid on both outputs.

## Interface changes
- 2026-12-05 (FRM-01, additive, `amg-subd` only): `SubdCage::{id_counters, contains_vertex,
  contains_edge, contains_face, face_edges, find_edge, vertex_faces}` and the half-edge
  accessors `edge_halfedges`, `halfedge_{origin, face, next, prev, twin}`;
  `CageBuilder::corner(v, s)`; `eval::MAX_LEVEL = 6`; `symmetry::{Symmetry, SymmetryKind}`
  (`Mirror(Plane)`, `Circular { axis: Ray3, segments }`, `Symmetry::orbits`). `amg-subd` now
  depends on `rayon`, `serde`, `smallvec`, `blake3` (workspace versions; `THIRD_PARTY.md`
  rows updated, OpenSubdiv row added as test oracle only). No other crate changed.
- 2026-12-06 (FRM-15, additive, `amg-subd` only): `eval::{PatchTable, SurfaceEval,
  ClosestPoint, StencilTable, DEFAULT_ISOLATION_LEVEL, MAX_ISOLATION_LEVEL}` as in the
  Interfaces block, plus `ClosestPoint::sub` (new field), `SurfaceEval::normal`,
  `PatchTable::{isolation_level, patch_count, end_cap_count}`, `StencilTable::{level, len,
  is_empty, counts}`. No new dependencies; no other crate changed.
- 2026-12-06 (FRM-16, additive): `amg-subd`: `SubdMesh` (`new`, `empty`, `is_empty`, `cage`,
  `stencils`, `patches`, `to_mesh`, `to_mesh_tol`, `to_mesh_tol_level`, `chord_error`,
  `content_hash`), `serde_b64::{serialize, deserialize, encode, decode}`,
  `convert::{BrepOpts, ExtraordinaryMode}`; new dependency `base64 = "=0.22.1"` (`THIRD_PARTY.md`).
  `amg-features::form`: `FormFeature` (+ `new`), `FormConvertFeature` (+ `mesh`),
  `ConvertTarget` (+ `Default`), `DEFAULT_CHORD_TOL`, `mesh_for_export`,
  `FORM_MESH_CACHE_BUDGET`, `input_form`, `FormFeatureError`, `link`; `amg-features/src/lib.rs`
  gains `pub mod form`. `amg-doc` (S01, logged there): `stub::SubdMesh` re-export, `AMGS` codec
  arm, `stub:form` → `SubdMesh::empty()`; the lane-F test `sim_generative.rs` uses
  `SubdMesh::empty()` instead of `SubdMesh::default()`.
- 2026-12-06 (FRM-06, additive): `amg-subd`: `convert::{to_patches, to_brep, PatchSurface
  (+ table_uv, corner_cell), ConversionReport, face_tag, edge_tag, inner_edge_tag,
  G1_BUDGET_EV, G1_BUDGET_REGULAR, DEVIATION_BUDGET_EV, DEVIATION_BUDGET_REGULAR,
  SPLIT_SUB_BASE}`; crate-private `PatchTable::{leaf_squares, sub_count}`. New internal
  dependency `amg-subd → amg-nurbs` (QUESTIONS #41, already allowed by the layering test) and
  dev-dependency `toml` (workspace). `amg-features::form`: `FormConvertFeature::brep`,
  `FORM_FACE_ROLE`; `ConvertTarget::Brep` works (same serde shape). No change to `amg-brep`,
  `amg-core`, `amg-jobs`, `amg-doc` or the `amg-ui` framework.
- 2026-12-07 (FRM-17, additive): `amg-ui::form` as in the Interfaces block; `amg-ui` depends on
  `amg-subd` (workspace crate). `amg-features::form`: a generic dialog for `form.convert`
  ("Convert Form"), so its raw fixture is removed from
  `amg-script/tests/fixtures/raw_features.json`. `amg-ui` framework (lane D, logged in S11):
  `scene::BodyTessellators`, `SceneAdapter::{set_body_tessellators, body_tessellators}`,
  `LayerOut::body_tessellators` and the Form icons. No change to `amg-render`, `amg-doc`,
  `amg-subd`, `amg-core` or `amg-jobs`.
- 2026-12-07 (FRM-11, additive): `amg-subd`: `PatchSurface::{table_at, grid_size, root_faces}`,
  `ConversionReport::packed_patches`; `BrepOpts::packed` takes effect (same serde shape).
  `amg-features::form`: the field "Merge regular faces" in the Convert Form dialog. No other crate
  changed, no new dependency.
