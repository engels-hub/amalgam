# S12 — Import / export

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 |
| **Crates** | `amg-io`, `amg-features::io` (import features, document ↔ scene adapter; lane G, see Refinement log), `amg-ui::io` (import/export dialogs, drag-drop) |
| **Lane** | G |
| **Depends on** | S00 (FND-04 jobs, FND-06 testkit, FND-10 units), S07 (MESH-01 `IndexedMesh`, MESH-02 analysis, MESH-16 mesh bodies), S01 (DOC-05 commands, DOC-07 container), S02 (BREP-08 tessellation, BREP-13 STEP/IGES `ForeignModel`, BREP-17 curve extraction), S03 (SK-01 curves for DXF/SVG export), S06 (ASM-01 components for STEP assemblies), S11 (UI-01/02/10), S16 (AM-01 print setup, consumer), S17 (MAT-01 material names, optional) |
| **Parity** | Data section (import/export) |

## Summary
Reliable interchange:
- STL/3MF/OBJ/PLY for meshes;
- STEP/IGES for B-rep, with assembly structure, names and colours;
- DXF/SVG export for 2D.

**3MF is the primary AM export.** It must open correctly in OrcaSlicer (the owner's FFF
slicer, multi-material via MMU, QUESTIONS #2), Bambu Studio, PrusaSlicer and Cura. It carries
multiple objects, build transforms, units, names, and per-object and per-face filament
assignment. Huge and broken files must import fast, never crash, and say exactly what was
wrong. Exports either produce valid output or fail loudly (vision principle "Robust over
clever").

Format research, slicer source findings, the paint encoding, the library evaluation and the
robustness/fuzzing plan are in the design note
[docs/notes/import-export-formats.md](../notes/import-export-formats.md).

## Scope
**In:**
- **`amg-io`.** Everything here is pure: no document types. It uses `amg-mesh`, `amg-brep`
  and `amg-sketch` data types only.
  - format registry and content sniffing;
  - `Scene` (the format-neutral import/export model);
  - unit policy and unit guess;
  - STL, 3MF, OBJ (+MTL) and PLY readers and writers;
  - 3MF slicer flavours (Orca/Bambu, Prusa);
  - slicer paint encode/decode;
  - STEP/IGES scene mapping over `amg-brep` XCAF I/O (cargo feature `brep`);
  - DXF/SVG export of 2D curves;
  - read limits;
  - fuzz targets.
- **`amg-features::io`:**
  - `ImportMeshFeature` (timeline feature holding the baked import);
  - `ImportBrepFeature` (Phase 2);
  - `scene_from_document` (Document → `Scene` for export, including occurrence transforms,
    body names and materials);
  - `import_commands` (`Scene` → `Command`s);
  - canvas extension record (IO-10).
- **`amg-ui::io`:**
  - Insert/Import dialog with unit preview;
  - drag-and-drop onto the viewport;
  - Export dialog (format, selection, unit, 3MF flavour, validity report with "Repair first");
  - progress and cancel through jobs.

**Out:**
- DXF/SVG **import** into sketches → S03 SK-11. This spec recommends the `dxf` and `usvg`
  crates to it.
- B-rep STEP/IGES reading/writing and XCAF → S02 BREP-13 (`amg_brep::io`, `ForeignModel`). S12
  maps the result to and from components and bodies.
- Tessellation algorithms → S02 BREP-08. S12 only exposes quality presets (IO-09).
- Mesh repair → S07 MESH-04. Export offers it but doesn't implement it.
- Plate layout, printer/filament model and the "Send to slicer" button → S16 (AM-01, AM-06).
  S12 writes what `Scene::plates`/`filaments` say.
- Headless thumbnail rendering → S10 RND-09. S12 accepts RGBA pixels.
- CLI `amalgam convert/export` → S18 SCR-05, calling `amg_io`/`amg_features::io`.
- Native `.amg` files → S01. Fusion `.f3d` → non-goal (vision).

## Design

### 1. Layering and data flow
```
file ──sniff──► amg_io::import(Source, Format?, ImportOptions, &JobCtx) ──► Scene (+ ImportReport)
                                                                              │
              amg_features::io::import_commands(scene, choices) ─────────────► Command(s)
                                                                              │ Document::apply
                                    ImportMeshFeature (baked raw meshes, unit, up-axis, placement)

Document ──amg_features::io::scene_from_document(selection, quality)──► Scene
Scene ──amg_io::check_export(scene, format, opts)──► ExportCheck (validity per object)
Scene ──amg_io::export(scene, Sink, format, ExportOptions, &JobCtx)──► file (atomic tmp+rename)
```
- `amg-io` is in the domain layer. It never sees `amg-doc`, so the CLI, Python and tests use
  it directly.
- The document adapter lives in `amg-features::io`, the only crate that sees both sides.
- Every entry point takes `&JobCtx`:
  - it checks cancellation at least every ~10 ms of work, per chunk;
  - it reports progress as bytes processed / total;
  - it returns `IoError::Cancelled`.

  `amg-ui::io` spawns `Priority::Interactive` jobs for files under 50 MB and `Background` jobs
  otherwise, and polls `JobHandle::try_take`. The UI thread never parses (vision: 16 ms rule).

### 2. `Scene`: one model for import and export
- **`objects`.** Geometry prototypes, each holding:
  - `Arc<IndexedMesh>` in **object space, in mm**;
  - name, `ObjectKind` (3MF `model | solidsupport | support | surface | other`);
  - an optional default material slot;
  - optional per-face material slots (`Arc<[u16]>`; `NO_SLOT` = object default).
- **`roots`.** Top-level `SceneNode`s: a transform plus `Mesh(object)` or `Group(children)`.
  3MF build items map to roots, components to groups, STEP assemblies to groups, and STL/OBJ/PLY
  to one root per object with identity transforms.
- **`materials`.** `MaterialSlot { name, color: Rgba8, filament: Option<u8> }`. This is
  3MF base materials / colour groups, OBJ MTL entries, and slicer filament slots.
- **`metadata`.** Ordered `BTreeMap`: title, designer, description, licence, application,
  plus unknown names kept verbatim with their namespace prefix.
- **`plates`.** Optional plate list, slicer flavours only.
- **`thumbnail`.** Optional, RGBA8 or encoded PNG.
- **Units.** `Scene` is always mm. `ImportReport` records the declared unit, the applied unit
  and the scale.
- **Per-face materials in the document.** `amg-features::io` stores the import as raw
  `IndexedMesh` + slot table inside the feature's baked payload. Per-face slots go into
  `MeshAttrs::tri_properties` as `TriProperty { group: <slot table id>, index: [slot; 3] }`, so
  every S07 op propagates them (face attributes inherit from the parent face). The slot table
  itself needs a home on the mesh. See **Needed from other specs, S07** (an additive
  `MeshAttrs::property_groups`). Until that lands, per-face slots survive only on unmodified
  imported bodies, and IO-14 says so in a health warning.

### 3. Format registry and sniffing (IO-01)
- `Format::sniff(head, len)` looks at content and never trusts the extension:
  - **3MF:** zip magic `PK\x03\x04` plus a `[Content_Types].xml` or `3D/` entry found when the
    central directory is read. A zip with `design.json` + `manifest.json` is `.amg`, which is
    not ours: `UnknownFormat`, with a hint to use File > Open.
  - **STL:** the §5.1 rules of the note.
  - **OBJ:** first non-comment token in `v`/`vn`/`vt`/`f`/`o`/`g`/`mtllib`.
  - **PLY:** `ply\n` or `ply\r\n`.
  - **STEP:** `ISO-10303-21;`.
  - **IGES:** column 73 is `S` on line 1, and lines are 80 characters.
  - **DXF:** `0\nSECTION`; **SVG:** `<svg` / `<?xml … <svg`.
- An extension/content mismatch gives `IoWarning::ExtensionMismatch`, and the content wins.
- `registry()` returns the formats available in this build. STEP/IGES need cargo feature
  `brep`, which is on in `amg-app`/`amg-cli`. When a format is unavailable,
  `IoError::Unsupported` says why.

### 4. Units, up-axis, placement (IO-01, IO-14)
- Policy is in note §7. In short:
  - declared units are used;
  - unitless files import as mm;
  - `guess_unit` *suggests* m/µm by extent;
  - the dialog shows dimensions under mm and inch interpretations, plus a build-volume fit when
    a print setup exists (AM-01);
  - **nothing is ever rescaled silently.**
- `ImportMeshFeature` stores **raw file numbers** (as read, no scale) and the parameters
  `unit: LengthUnit`, `up_axis: UpAxis` and `placement: Transform`. `compute()` applies
  `scale · up_axis · placement`. Changing the unit after import is an exact recompute with no
  re-read. This is Fusion's "Insert Mesh" behaviour. Scale factors are exact (note §7).
- `UpAxis::{Z, Y}` defaults to Z for every format. The UI remembers the last choice per format.
- Export writes mm by default, or the chosen `ExportOptions::unit`:
  - 3MF writes the `unit` attribute and keeps the numbers in that unit;
  - STL/OBJ/PLY scale the numbers.

### 5. STL (IO-02)
Detection, quirks and the streaming exact-weld pipeline are in note §5.
- Read produces one object, or one per ASCII `solid` block with `split_solids`.
- **Weld modes** (`StlWeld`):
  - `Exact` (default): bitwise f32 equality with `-0 = +0`; lossless and deterministic.
  - `Tolerance(mm)`: delegates to `IndexedMesh::weld`.
  - `None`: soup; 3 vertices per triangle.
- Degenerate triangles are kept and counted. NaN/inf triangles are dropped and counted.
- Optional 15-bit face colours (VisCAM/Magics) become per-face slots.
- **Write:**
  - binary by default, ASCII optional;
  - one solid; several objects are merged in world space (`merge = true`, default), or one
    file per object with `<name>_<n>.stl` (`merge = false`);
  - the header is `Amalgam <version> STL` and never starts with `solid`;
  - the facet normal is computed from winding (zero for degenerate faces);
  - the attribute word is 0 unless face colours are requested.

### 6. 3MF (IO-03 read, IO-11 write, IO-04/IO-12 flavours)
- **Read.**
  - OPC with ZIP64 and data descriptors; relationships resolved relative to their part;
    case-insensitive part names.
  - Core 1.4: units, objects of all types, components (acyclic, depth ≤ 32), build items,
    metadata, thumbnails.
  - **Production extension** `p:path` multi-part models, which Bambu/Orca projects need.
  - Base materials and **Materials extension colour groups**, object- and triangle-level.
  - Texture groups become UVs into `MeshAttrs::corner_uvs`, with a warning that the image is
    dropped until IO-19. Composites and multiproperties are flattened, with a warning.
  - Slicer extras, behind `read_slicer_extras` (default on):
    - Orca `paint_color` and Prusa `slic3rpe:mmu_segmentation` decode to per-face filament
      slots (note §4);
    - Orca `Metadata/model_settings.config` gives object/part names and extruder ids;
    - Prusa `Metadata/Slic3r_PE_model.config` gives names and extruder ids.
  - `requiredextensions` that we don't support give `UnsupportedRequiredExtension`. Encrypted
    parts give `Encrypted`.
  - With `strict = true` (used by the conformance test), every spec MUST is checked, including
    manifoldness of `model` meshes. In normal mode non-manifold `model` meshes load, with a
    warning, because repair happens downstream.
- **Write (IO-11, Generic flavour).**
  - One `/3D/3dmodel.model`, `unit="millimeter"` (or the chosen unit), `xml:lang="en-US"`.
  - `Application = Amalgam-<version>`. We never write another producer's name (note §3.1).
  - `basematerials` for slots, object `pid` for the default slot, and triangle `pid/p1` only
    for faces whose slot differs.
  - Components when the scene has groups; otherwise one object per mesh plus build items.
  - `Metadata/thumbnail.png` with the package thumbnail relationship when a thumbnail is
    given.
  - **Deterministic bytes:** fixed entry order (`[Content_Types].xml`, `_rels/.rels`, model,
    metadata), zip timestamps fixed at 1980-01-01, fixed Deflate level (default 1), ordered
    maps only.
  - Plain zip unless ZIP64 is needed.
  - Coordinates use `CoordPrecision::Decimals(6)` by default (1e-6 mm = `Tolerance` linear
    default), or `Roundtrip` (shortest round-trip f64). `-0` is normalised and non-finite
    values are rejected before writing.
- **Validity gate (`check_export`).** Note §2.3: `model`/`solidsupport` meshes must be
  manifold, consistently oriented and outward-facing. Before writing, `check_export` runs
  MESH-02 analysis per object (cached in `MeshBody`). With `ValidityPolicy::Require` (default)
  any object with boundary or non-manifold edges, inconsistent orientation or negative volume
  fails with `IoError::InvalidForFormat`, listing the objects and counts. The dialog offers
  "Repair first" (MESH-04) and "Export anyway". "Export anyway" uses
  `ValidityPolicy::AllowInvalid`, which still writes `type="model"` but adds an `ExportReport`
  warning. STL/OBJ/PLY use the same check but default to `Warn`.
- **Flavours** (note §3.5):
  - **`Orca`** (IO-04, also Bambu Studio):
    - per-filament single-colour `m:colorgroup` in slot order plus object `pid`, so Orca
      assigns extruders by colour;
    - `paint_color` whole-triangle states for per-face filaments;
    - `Metadata/model_settings.config` with object names, per-object/per-part `extruder`
      and plate membership.
  - **`Prusa`** (IO-12, P1):
    - `slic3rpe:mmu_segmentation` plus `Metadata/Slic3r_PE_model.config`;
    - re-checked against the then-current PrusaSlicer release (the facets JSON migration risk,
      note §3.2).
  - Generic output must pass lib3mf strict + XSD. Orca output must pass them after the
    `paint_color` attributes and `Metadata/model_settings.config` are removed (the test does
    exactly that).

### 7. OBJ, PLY (IO-05, IO-13)
- Own parsers, with the oracle crates as dev-deps only (note §6, §8).
- **OBJ:** `o`/`g` give objects (default) or face groups (`FaceGroupInfo { name, origin:
  Import { object } }`). `usemtl` gives per-face slots with the MTL `Kd`. Vertex colours become
  `MeshAttrs::vertex_colors`. `vt` becomes `corner_uvs`, and `vn` is dropped (normals are
  recomputed by S07).
- **OBJ write:** `o` per object, an optional `.mtl` next to it (`Kd` per slot, `usemtl`
  runs), optional `vn` (area-weighted), and the same precision options as 3MF.
- **PLY read:** ASCII and both binary endiannesses, with generic elements. Vertex/face colours
  and UVs are read. A point cloud gives `PointCloud`.
- **PLY write:** `binary_little_endian` (default) or ASCII, `float` or `double` positions
  (default `float`, warning if precision is lost beyond 1e-6 mm), and `uchar` RGBA vertex
  colours when present.

### 8. STEP / IGES (IO-06, IO-07; Phase 2/3)
- **Read.** S02 BREP-13 reads an XCAF document into a plain-data `amg_brep::ForeignModel` (a
  tree of `ForeignNode`s: name, transform, linear RGBA colour, optional `Shape`, per-face
  colours, shared-prototype index; units already mm). `amg_io::brep::scene_from_foreign` maps
  it to a `Scene`-like B-rep scene (`BrepScene`: nodes with `amg_brep::Shape` prototypes,
  names, sRGB colours and per-face colours). Shared prototypes stay shared.
  `amg-features::io` turns the result into:
  - components and occurrences (ASM-01) when the file has an assembly structure; otherwise
    bodies in the active component;
  - one `ImportBrepFeature` holding the baked shapes;
  - body names, and colours as appearance overrides once MAT-02 exists.
- **Units.** The STEP file's units always apply (OCCT converts to mm via
  `xstep.cascade.unit = MM`).
- **Write.** Selection → `ForeignModel` (occurrence tree, names, body colours). The schema is
  AP242 by default (AP203/AP214 selectable), in mm.
- **Healing:** `ShapeFix` on import (`ImportOpts::heal`, BREP-13). The health report lists fixed and failed
  shapes.
- IGES uses the same path with `read_iges`/`write_iges`. It has no assembly semantics
  (bodies only).

### 9. Tessellated export quality (IO-09; Phase 2)
- Solid bodies are exported to mesh formats through BREP-08 `tessellate` with S02's
  `TessQuality { linear, angular, relative, min_size }`. IO-09 owns the user-facing
  `ExportRefinement` presets, modelled on Fusion's refinement settings, and maps them onto
  those fields (`relative = false`):

  | Preset | Surface deviation → `linear` | Normal deviation → `angular` |
  |---|---|---|
  | Low | 0.1 mm | 30° |
  | Medium (default) | 0.025 mm | 15° |
  | High | 0.005 mm | 10° |
  | Custom | any | any |

  Presets can be set per body. Fusion's extra "max edge length" and "aspect ratio" controls
  need S02 support (P1 request). Until then, the dialog doesn't show them.
- The adapter caches tessellations by (body cache key, quality), so repeated exports are
  instant.
- S02's `TessMesh::to_indexed_parts` is welded and watertight for closed solids (S02 §8). That
  guarantee is what lets closed solids pass the 3MF validity gate, and IO-09 tests it.

### 10. 2D export (IO-08; Phase 3)
- `Drawing2d { unit, layers: [{ name, color, construction, curves: [Curve2] }] }`.
- Sources:
  - a sketch (all entities, construction curves on their own layer);
  - a planar B-rep face projected into its plane: its edges via S02 BREP-17 `project_edges` →
    `geom::CurveSeg`, converted to `Curve2`.
- **DXF** via the `dxf` crate, R2000 by default (R12 optional), with `$INSUNITS` set. Lines,
  circles and arcs stay native. Ellipses become `ELLIPSE` (R2000+) or polylines (R12).
  B-splines become `SPLINE` (R2000+) or polylines (R12).
- **SVG** is hand-written XML:
  - `width`/`height` in mm and a `viewBox`, Y flipped;
  - paths with `A` arcs and cubic Béziers (B-spline → Bézier decomposition for degree ≤ 3,
    otherwise sampled within 1e-3 mm).

### 11. Canvas (IO-10; Phase 3)
A Fusion-style calibrated reference image:
- **Stored as** an `ExtRecord` of kind `io.canvas` (S01 §11). It holds the PNG/JPEG blob,
  the plane `EntityRef` (or a construction plane), a placement transform, opacity, the
  display-through flag, and a 2-point calibration (two image pixels + real distance → scale).
- **Decoding:** `image` crate (PNG, JPEG).
- **Rendering:** needs a textured quad in `RenderScene` (request to S10).

### 12. Robustness and fuzzing (all readers; IO-16)
- Limits, the allocation rule, the degenerate/hostile input table and the fuzz plan are in note
  §9. Every reader WP lists its quirk cases in its tests.
- IO-16 adds the `fuzz/` project, the nightly CI job and the regression replay.

### 13. Determinism
- The same input file plus the same options give a bit-identical `Scene`:
  - first-seen vertex order;
  - chunk-ordered commits;
  - ordered maps;
  - independent of the rayon thread count.
- The same `Scene` plus options give byte-identical output files.
- Both properties are tested (1 vs 16 threads, two runs). This keeps the S01 cache keys of
  `ImportMeshFeature` stable.

## Interfaces
Signatures other crates rely on (`amg-features::io`, `amg-ui::io`, `amg-am`, `amg-script`,
`amg-cli`). Types from S00: `Transform` (`DAffine3`), `Aabb3`, `LengthUnit`, `JobCtx`,
`Cancelled`, `Diagnostic`, `Severity`. Types from S07: `IndexedMesh`, `Rgba8`, `MeshError`.

```rust
// ───────────────────────── amg_io (lib.rs re-exports) ─────────────────────────
use std::{collections::BTreeMap, path::{Path, PathBuf}, sync::Arc, time::Duration};
use amg_core::{units::LengthUnit, Aabb3, Diagnostic, Severity, Transform};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, MeshError, Rgba8};

// ── formats ──
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub enum Format { Stl, ThreeMf, Obj, Ply, Step, Iges, Dxf, Svg }

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GeometryKind { Mesh, Brep, Curves2d }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UnitDeclaration { Always, Sometimes, Never }

#[derive(Copy, Clone, Debug)]
pub struct FormatInfo {
    pub format: Format,
    pub name: &'static str,                 // "3MF (3D Manufacturing Format)"
    pub extensions: &'static [&'static str], // lower-case, no dot
    pub kind: GeometryKind,
    pub units: UnitDeclaration,
    pub can_import: bool,                   // in this build (features, implemented WPs)
    pub can_export: bool,
    pub multi_object: bool,
    pub colors: bool,
}
impl Format {
    pub fn info(self) -> &'static FormatInfo;
    pub fn from_extension(ext: &str) -> Option<Format>;   // case-insensitive, "stl" or ".stl"
    /// Content sniffing (note §5.1, spec §3). `head` = first ≤ 4 KiB; zip formats need `probe`.
    pub fn sniff(head: &[u8], file_len: u64) -> Option<Format>;
}
/// Formats available in this build, for dialogs.
pub fn registry() -> &'static [FormatInfo];

// ── sources / sinks ──
pub enum Source<'a> { Path(&'a Path), Bytes(&'a [u8]) }
pub enum Sink<'a> {
    /// Written to `<path>.tmp` in the same directory, fsynced, renamed over `path`.
    Path(&'a Path),
    Memory(&'a mut Vec<u8>),
}

// ── scene ──
pub const NO_SLOT: u16 = u16::MAX;
pub type SlotIndex = u16;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MaterialSlot {
    pub name: String,                 // "PLA Red", "Material 2", 3MF base name, MTL name
    pub color: Rgba8,                 // sRGB + alpha
    pub filament: Option<u8>,         // 1-based slicer filament/extruder; None = by slot order
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum ObjectKind { #[default] Model, SolidSupport, Support, Surface, Other }

#[derive(Clone, Debug)]
pub struct SceneObject {
    pub name: Option<String>,
    pub mesh: Arc<IndexedMesh>,               // object space, mm
    pub kind: ObjectKind,
    pub material: Option<SlotIndex>,          // object default
    pub filament: Option<u8>,                 // 1-based slicer extruder; overrides materials[material].filament
    pub face_materials: Option<Arc<[SlotIndex]>>, // len == mesh.face_count(); NO_SLOT = default
    pub part_subtype: PartSubtype,            // slicer part role (Orca/Prusa), default NormalPart
    pub source_id: Option<String>,            // 3MF object id / p:UUID / OBJ object name (diagnostics)
    pub beams: Option<Arc<BeamLattice>>,      // IO-18: 3MF beam lattice of the object, object space, mm
}
impl SceneObject {
    pub fn has_beams(&self) -> bool;
}
impl Scene {
    /// IO-18: appends each lattice's capsules (`BeamLattice::to_mesh`) to its object's mesh and
    /// drops the lattices; `Some(IoWarning::BeamsMeshed)` when there were any.
    pub fn mesh_beams(&mut self, segments: u32, max_triangles: u64, ctx: &JobCtx) -> Result<Option<IoWarning>, IoError>;
}

// IO-18: module `amg_io::lattice` (re-exported at the crate root). Format-level beam lattice
// (3MF Beam Lattice 1.2.0 + balls); amg-io does not depend on amg-implicit.
pub const BEAM_MESH_SEGMENTS: u32 = 12;   // capsule segments around a beam
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum BeamCap { #[default] Sphere, Hemisphere, Butt }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum BallMode { #[default] None, Mixed, All }
#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LatticeBeam { pub a: u32, pub b: u32, pub r_a: f64, pub r_b: f64, pub cap_a: BeamCap, pub cap_b: BeamCap }
impl LatticeBeam { pub fn new(a: u32, b: u32, r_a: f64, r_b: f64) -> Self; }   // sphere caps
#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LatticeBall { pub node: u32, pub radius: f64 }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamLattice {
    pub nodes: Vec<Point3>,               // mm
    pub beams: Vec<LatticeBeam>,
    pub ball_mode: BallMode,              // All: a ball of `ball_radius` at every beam end
    pub ball_radius: Option<f64>,         // required unless ball_mode is None
    pub balls: Vec<LatticeBall>,          // explicit balls (radius overrides)
    pub min_length: f64,                  // shorter beams are ignored (§2.1 of the extension)
}
impl BeamLattice {
    pub fn new(nodes: Vec<Point3>, beams: Vec<LatticeBeam>) -> Self;
    pub fn len(&self) -> usize;
    pub fn is_empty(&self) -> bool;
    pub fn has_balls(&self) -> bool;
    pub fn validate(&self) -> Result<(), String>;
    pub fn rescale(&mut self, f: &dyn Fn(f64) -> f64);
    pub fn mesh_triangle_count(&self, segments: u32) -> u64;
    /// Closed capsule shells: a frustum per beam with its caps, a sphere per node that has a
    /// sphere cap or a ball (parallel, deterministic).
    pub fn to_mesh(&self, segments: u32, max_triangles: u64, ctx: &JobCtx) -> Result<IndexedMesh, IoError>;
}
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum PartSubtype { #[default] NormalPart, NegativePart, Modifier, SupportEnforcer, SupportBlocker }

#[derive(Clone, Debug)]
pub struct SceneNode {
    pub name: Option<String>,
    pub transform: Transform,                 // parent ← node, mm
    pub content: NodeContent,
}
#[derive(Clone, Debug)]
pub enum NodeContent { Mesh(u32 /* index into objects */), Group(Vec<SceneNode>) }

#[derive(Clone, Debug, Default)]
pub struct Plate { pub name: Option<String>, pub roots: Vec<u32 /* index into Scene::roots */> }

#[derive(Clone, Debug)]
pub enum Thumbnail { Png(Arc<[u8]>), Rgba8 { width: u32, height: u32, pixels: Arc<[u8]> } }

#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub objects: Vec<SceneObject>,
    pub roots: Vec<SceneNode>,                // 3MF build items, STEP top-level occurrences
    pub materials: Vec<MaterialSlot>,
    pub metadata: BTreeMap<String, String>,   // keys: core names or "ns:name"
    pub plates: Vec<Plate>,                   // empty = everything on plate 1
    pub thumbnail: Option<Thumbnail>,
}
impl Scene {
    /// Every (object, world transform) pair, depth-first, deterministic order.
    pub fn instances(&self) -> Vec<(u32, Transform)>;
    pub fn world_aabb(&self) -> Aabb3;
    pub fn triangle_count(&self) -> u64;      // over instances
    /// Merge all instances into one mesh in world space (STL write, `merge_objects`).
    pub fn flatten(&self, ctx: &JobCtx) -> Result<(IndexedMesh, Option<Vec<SlotIndex>>), IoError>;
    /// Exact uniform rescale of every mesh and translation (unit change).
    pub fn rescale(&mut self, from: LengthUnit, to: LengthUnit);
    pub fn validate(&self) -> Result<(), IoError>;  // indices, slot ranges, acyclic, lengths
}

// ── units ──
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum UpAxis { #[default] Z, Y }
impl UpAxis { pub fn to_z_up(self) -> Transform; }   // Y: +90° about X; Z: identity

#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum UnitChoice {
    /// Use the file's declared unit; unitless files use `fallback` (default mm).
    FromFile { fallback: LengthUnit },
    /// Ignore the declaration and interpret numbers in this unit.
    Assume(LengthUnit),
}
impl Default for UnitChoice { fn default() -> Self { UnitChoice::FromFile { fallback: LengthUnit::Millimetre } } }

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Confidence { Low, Medium, High }
#[derive(Clone, Debug, PartialEq)]
pub struct UnitGuess {
    pub declared: Option<LengthUnit>,
    pub suggested: LengthUnit,
    pub confidence: Confidence,
    /// Extents (x, y, z) in mm under each plausible interpretation, for the dialog.
    pub candidates: Vec<(LengthUnit, [f64; 3])>,
}
/// `raw_extents` = bbox size in file numbers (before any scale). Rules in note §7.
pub fn guess_unit(raw_extents: [f64; 3], declared: Option<LengthUnit>) -> UnitGuess;
/// Exact factor file-unit → mm (µm handled by division; note §7).
pub fn scale_to_mm(v: f64, unit: LengthUnit) -> f64;

// ── options ──
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ReadLimits {
    pub max_triangles: u64,               // 250_000_000
    pub max_vertices: u64,                // 250_000_000
    pub max_entry_uncompressed: u64,      // 8 GiB
    pub max_total_uncompressed: u64,      // 16 GiB
    pub max_compression_ratio: u32,       // 500 (entries > 64 MiB)
    pub max_zip_entries: u32,             // 100_000
    pub max_xml_depth: u32,               // 64
    pub max_attr_value_len: u32,          // 1 MiB
    pub max_component_depth: u32,         // 32
}
impl Default for ReadLimits { fn default() -> Self; }

#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum StlWeld { Exact, Tolerance(f64 /* mm */), None }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StlReadOptions { pub weld: StlWeld, pub split_solids: bool, pub face_colors: bool }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThreeMfReadOptions {
    pub strict: bool,                     // every spec MUST checked (conformance tests)
    pub read_slicer_extras: bool,         // paint_color / mmu_segmentation / model configs
    pub keep_components: bool,            // false = flatten groups into one node per instance
    #[serde(default = "yes")]
    pub beams_as_mesh: bool,              // IO-18, default true: beam lattices → capsule triangles + BeamsMeshed; false keeps SceneObject::beams
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ObjReadOptions { pub groups_as: ObjGroups, pub load_mtl: bool }
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ObjGroups { Objects, FaceGroups, Ignore }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ImportOptions {
    pub unit: UnitChoice,
    pub up_axis: UpAxis,
    pub merge_objects: bool,              // one object for the whole file
    pub limits: ReadLimits,
    pub stl: StlReadOptions,
    pub threemf: ThreeMfReadOptions,
    pub obj: ObjReadOptions,
}
impl Default for ImportOptions { fn default() -> Self; }

#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CoordPrecision { Decimals(u8), Roundtrip }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ValidityPolicy { #[default] Require, Warn, AllowInvalid }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum SlicerFlavor { #[default] Generic, Orca, Prusa }
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Compression { Stored, Deflate { level: u8 /* 1..=9 */ } }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StlWriteOptions { pub ascii: bool, pub merge: bool, pub face_colors: bool }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThreeMfWriteOptions {
    pub flavor: SlicerFlavor,
    pub compression: Compression,         // Deflate { level: 1 }
    pub write_materials: bool,            // true
    pub thumbnail_max_px: u32,            // 512 (longest side; larger RGBA input is downscaled)
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ObjWriteOptions { pub mtl: bool, pub normals: bool }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlyWriteOptions { pub binary: bool, pub double: bool }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ExportOptions {
    pub unit: LengthUnit,                 // default mm
    pub precision: CoordPrecision,        // Decimals(6)
    pub validity: Option<ValidityPolicy>, // None = per-format default (3MF Require, others Warn)
    pub stl: StlWriteOptions,
    pub threemf: ThreeMfWriteOptions,
    pub obj: ObjWriteOptions,
    pub ply: PlyWriteOptions,
}
impl Default for ExportOptions { fn default() -> Self; }

// ── reports, warnings, errors ──
#[derive(Clone, Debug, PartialEq)]
pub enum Location {
    Byte(u64),
    Line(u64),
    Xml { part: String, line: u64, column: u64 },
    ZipEntry(String),
}

#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum IoWarning {
    ExtensionMismatch { extension: String, detected: Format },
    HeaderCountMismatch { header: u64, actual: u64 },
    Truncated { expected: u64, read: u64 },
    TrailingBytes(u64),
    NonFiniteDropped(u64),
    InvalidIndexDropped(u64),
    PolygonTriangulated { polygons: u64, fallback_fan: u64 },
    UnitAssumed(LengthUnit),
    UnknownExtensionIgnored { namespace: String },
    UnsupportedContentIgnored { what: String, count: u64 },   // textures, composites, beams…
    PaintApproximated { triangles: u64 },
    NotManifold { object: String, boundary_edges: u64, non_manifold_edges: u64 },
    PrecisionLoss { max_error_mm: f64 },
    MissingReference { what: String },                          // mtllib, texture path
    BeamsMeshed { objects: u64, beams: u64, balls: u64 },      // IO-18: lattices written as capsule triangles
}
impl IoWarning { pub fn message(&self) -> String; }

#[derive(Clone, Debug, Default)]
pub struct ImportReport {
    pub format: Option<Format>,
    pub bytes: u64,
    pub declared_unit: Option<LengthUnit>,
    pub applied_unit: Option<LengthUnit>,
    pub triangles_read: u64,
    pub vertices: u64,                    // after weld
    pub degenerate_triangles: u64,
    pub warnings: Vec<IoWarning>,
    pub duration: Duration,
}
#[derive(Clone, Debug)]
pub struct Imported { pub scene: Scene, pub report: ImportReport }

#[derive(Clone, Debug, PartialEq)]
pub struct ObjectCheck {
    pub object: u32, pub name: Option<String>,
    pub boundary_edges: u64, pub non_manifold_edges: u64,
    pub inconsistent_orientation: bool, pub negative_volume: bool,
}
#[derive(Clone, Debug, Default)]
pub struct ExportCheck { pub objects: Vec<ObjectCheck>, pub warnings: Vec<IoWarning> }
impl ExportCheck { pub fn is_valid(&self) -> bool; }

#[derive(Clone, Debug, Default)]
pub struct ExportReport { pub bytes: u64, pub triangles: u64, pub files: Vec<PathBuf>, pub warnings: Vec<IoWarning>, pub duration: Duration }

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum IoError {
    #[error("cannot read {path}: {source}")]
    Read { path: PathBuf, #[source] source: std::io::Error },
    #[error("cannot write {path}: {source}")]
    Write { path: PathBuf, #[source] source: std::io::Error },
    #[error("unknown or unsupported file format")]
    UnknownFormat,
    #[error("{format:?} {direction} is not available: {reason}")]
    Unsupported { format: Format, direction: &'static str, reason: &'static str },
    #[error("{format:?} file is malformed at {location:?}: {message}")]
    Malformed { format: Format, location: Location, message: String },
    #[error("file exceeds the {what} limit ({actual} > {limit})")]
    LimitExceeded { what: &'static str, limit: u64, actual: u64 },
    #[error("3MF file requires the unsupported extension {namespace}")]
    UnsupportedRequiredExtension { namespace: String },
    #[error("3MF file is encrypted (Secure Content extension)")]
    Encrypted,
    #[error("file contains no usable triangles")]
    Empty,
    #[error("PLY file has vertices but no faces (point clouds are not supported)")]
    PointCloud,
    #[error("{count} object(s) are not valid closed solids for {format:?}")]
    InvalidForFormat { format: Format, count: usize, check: Box<ExportCheck> },
    #[error(transparent)]
    Mesh(#[from] MeshError),
    #[error("B-rep exchange failed: {0}")]
    Brep(String),                                   // from amg_brep::KernelError (S02 owns it)
    #[error("operation cancelled")]
    Cancelled,
}
impl From<amg_core::Cancelled> for IoError { fn from(_: amg_core::Cancelled) -> Self { IoError::Cancelled } }
impl Diagnostic for IoError { /* hints: "Repair the mesh (Mesh > Repair) or choose Export anyway",
                                 "Re-export from the slicer without encryption", "Check the unit", … */ }

// ── entry points ──
/// Header-only inspection (no geometry): format, declared unit, object/triangle estimate.
pub fn probe(src: Source<'_>, limits: &ReadLimits) -> Result<ProbeInfo, IoError>;
#[derive(Clone, Debug)]
pub struct ProbeInfo { pub format: Format, pub declared_unit: Option<LengthUnit>, pub objects: Option<u32>, pub triangles_estimate: Option<u64>, pub has_slicer_data: bool }

/// Reads any mesh format. `format = None` sniffs. Runs inside a job.
pub fn import(src: Source<'_>, format: Option<Format>, opts: &ImportOptions, ctx: &JobCtx) -> Result<Imported, IoError>;
/// Validity per object for `format` (MESH-02 analysis). Cheap when MeshBody analysis is cached.
pub fn check_export(scene: &Scene, format: Format, ctx: &JobCtx) -> Result<ExportCheck, IoError>;
/// Writes `scene`. Runs `check_export` per `opts.validity` first. Atomic for `Sink::Path`.
pub fn export(scene: &Scene, dst: Sink<'_>, format: Format, opts: &ExportOptions, ctx: &JobCtx) -> Result<ExportReport, IoError>;

// ── per-format modules (public for tests, CLI and fuzzing) ──
pub mod stl {
    pub enum StlKind { Binary { declared: u32 }, Ascii }
    pub fn detect(head: &[u8], file_len: u64) -> Result<StlKind, super::IoError>;
}
pub mod paint {
    /// Whole-triangle state (0 = object default, 1.. = filament) → slicer string ("" for 0).
    pub fn encode_state(state: u8) -> String;
    /// Decodes one `paint_color` / `mmu_segmentation` string. Returns the dominant leaf state
    /// by area (unit triangle) and whether the triangle was subdivided.
    pub fn decode_dominant(s: &str) -> Result<(u8, bool), PaintError>;
    #[derive(Debug, thiserror::Error)] #[error("invalid paint string at nibble {pos}")]
    pub struct PaintError { pub pos: usize }
}

// ── 2D export (IO-08) ──
pub mod drawing {
    use amg_sketch::geom::Curve2;
    #[derive(Clone, Debug)]
    pub struct Layer { pub name: String, pub color: amg_mesh::Rgba8, pub construction: bool, pub curves: Vec<Curve2> }
    #[derive(Clone, Debug)]
    pub struct Drawing2d { pub unit: amg_core::units::LengthUnit, pub layers: Vec<Layer> }
    #[derive(Copy, Clone, Debug, PartialEq, Eq)] pub enum DxfVersion { R12, R2000 }
    pub fn write_dxf(d: &Drawing2d, version: DxfVersion, dst: super::Sink<'_>) -> Result<(), super::IoError>;
    pub fn write_svg(d: &Drawing2d, dst: super::Sink<'_>) -> Result<(), super::IoError>;
}

// ── B-rep exchange (IO-06/IO-07; cargo feature "brep") ──
#[cfg(feature = "brep")]
pub mod brep {
    use amg_brep::{ForeignModel, Shape};
    #[derive(Clone, Debug)]
    pub struct BrepObject { pub name: Option<String>, pub shape: Shape, pub color: Option<amg_mesh::Rgba8>, pub face_colors: Vec<(u32 /* face index */, amg_mesh::Rgba8)> }
    #[derive(Clone, Debug)]
    pub struct BrepNode { pub name: Option<String>, pub transform: amg_core::Transform, pub content: BrepContent }
    #[derive(Clone, Debug)]
    pub enum BrepContent { Shape(u32), Group(Vec<BrepNode>) }
    #[derive(Clone, Debug, Default)]
    pub struct BrepScene { pub objects: Vec<BrepObject>, pub roots: Vec<BrepNode>, pub metadata: std::collections::BTreeMap<String, String> }
    #[derive(Copy, Clone, Debug, PartialEq, Eq, Default)] pub enum StepSchema { Ap203, Ap214, #[default] Ap242 }
    pub fn import_step(src: &std::path::Path, ctx: &amg_jobs::JobCtx) -> Result<(BrepScene, super::ImportReport), super::IoError>;
    pub fn export_step(scene: &BrepScene, schema: StepSchema, dst: &std::path::Path, ctx: &amg_jobs::JobCtx) -> Result<super::ExportReport, super::IoError>;
    pub fn import_iges(src: &std::path::Path, ctx: &amg_jobs::JobCtx) -> Result<(BrepScene, super::ImportReport), super::IoError>;
    pub fn export_iges(scene: &BrepScene, dst: &std::path::Path, ctx: &amg_jobs::JobCtx) -> Result<super::ExportReport, super::IoError>;
    /// Linear RGBA (S02) → sRGB `Rgba8`; shared prototypes (`instance_of`) stay shared objects.
    pub fn scene_from_foreign(m: &ForeignModel) -> BrepScene;
    pub fn foreign_from_scene(s: &BrepScene) -> ForeignModel;
}
```

```rust
// ───────────────────────── amg_features::io (lane G) ─────────────────────────
use amg_doc::{BodyId, Command, ComponentId, Design, Evaluated, FeatureError};

/// Timeline feature "io.import_mesh", v1. Holds the raw imported meshes as baked bodies
/// (slot i = object i of the import). `compute` = scale(unit) · up_axis · placement.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ImportMeshFeature {
    pub source: ImportSource,
    pub unit: amg_core::units::LengthUnit,        // editable after import
    pub up_axis: amg_io::UpAxis,                  // editable after import
    pub placement: amg_core::Transform,           // editable (S06/UI move gizmo writes it)
    pub bodies: Vec<ImportedBodySpec>,
    pub materials: Vec<amg_io::MaterialSlot>,     // slot table (until S07 property_groups lands)
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ImportSource {
    pub file_name: String,            // display only
    pub path_hint: Option<String>,    // last known absolute path (for "Reload", P2); not a cache input
    pub format: amg_io::Format,
    pub blake3: String,               // hex of the source bytes
    pub declared_unit: Option<amg_core::units::LengthUnit>,
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ImportedBodySpec { pub slot: u32, pub name: String, pub transform: amg_core::Transform /* build-item transform, file units */, pub material: Option<u16> }

/// Phase 2: "io.import_brep", v1 (baked `amg_brep::Shape`s; units already mm).
/// IO-20: every body is named by index, `BodyNaming::for_import(feature, &shape)` (naming note
/// §4.6), so faces, edges and vertices of imported parts can be referenced. Nothing stored
/// changes; `Feature::output_revision()` returns `IMPORT_BREP_OUTPUT_REVISION` (1).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ImportBrepFeature { pub source: ImportSource, pub placement: amg_core::Transform, pub bodies: Vec<ImportedBodySpec> }
pub const IMPORT_BREP_OUTPUT_REVISION: u32 = 1;

#[derive(Clone, Debug)]
pub struct ImportChoices {
    pub unit: amg_core::units::LengthUnit,
    pub up_axis: amg_io::UpAxis,
    pub target: ComponentId,
    pub as_components: bool,          // Phase 2 (ASM-01): one component per scene root
    pub name: Option<String>,         // feature name in the timeline
}
/// Builds the commands for one undoable "Insert <file>" transaction.
pub fn import_commands(imported: amg_io::Imported, source: ImportSource, choices: &ImportChoices) -> Result<Vec<Command>, ImportPrepError>;

#[derive(Clone, Debug)]
pub enum ExportSelection { AllVisible, Bodies(Vec<BodyId>), Component(ComponentId) }
#[derive(Clone, Debug, Default)]
pub struct ExportPrep {
    pub refinement: Option<ExportRefinement>,             // IO-09; required if solids are selected
    pub per_body_refinement: std::collections::BTreeMap<BodyId, ExportRefinement>,
    pub filaments: Option<Vec<amg_io::MaterialSlot>>,     // from S16 print setup (AM-01), if any
    pub body_filament: std::collections::BTreeMap<BodyId, u8>,
    pub lattice_beams: bool,                              // IO-18: explicit strut lattices as beams (3MF), default false
}
/// IO-18: the beam lattice of an implicit body whose graph root is a `LatticeKind::Beams`
/// lattice (alone, or `InBody` without skin or solid regions); nodes in body space.
pub fn beam_lattice_of(g: &amg_implicit::SdfGraph) -> Option<amg_io::BeamLattice>;
pub fn is_beam_lattice(g: &amg_implicit::SdfGraph) -> bool;
/// Document → Scene in world space (occurrence transforms applied to roots, not to meshes).
pub fn scene_from_document(design: &Design, eval: &Evaluated, sel: &ExportSelection, prep: &ExportPrep, ctx: &amg_jobs::JobCtx) -> Result<amg_io::Scene, ImportPrepError>;

/// IO-09 presets (spec §9); `to_tess()` maps onto S02 `TessQuality { linear, angular, relative: false, .. }`.
#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ExportRefinement { Low, Medium, High, Custom { surface_deviation_mm: f64, normal_deviation_rad: f64 } }
impl ExportRefinement { pub fn to_tess(self) -> amg_brep::TessQuality; }

#[derive(Debug, thiserror::Error)]
pub enum ImportPrepError {
    #[error(transparent)] Io(#[from] amg_io::IoError),
    #[error("{0} solid bodies need a tessellation quality (IO-09)")] NeedsTessellation(usize),
    #[error("body {0:?} is an implicit/form body; convert it to a mesh first")] UnsupportedBody(BodyId),
    #[error("nothing selected to export")] EmptySelection,
    #[error(transparent)] Feature(#[from] FeatureError),
}
```

**Needed from other specs (requests, not edits; also in the S12 refinement report):**
- **S00:**
  - IO-01 depends on FND-10 (`LengthUnit`), the agreed repoint. No new API.
  - The `zip` workspace dep should be `default-features = false, features =
    ["deflate-flate2-zlib-rs"]` (note §8), shared with DOC-07.
- **S01:**
  1. `RecomputeCtx::baked(&self, slot: u32) -> Result<&BodyGeom, FeatureError>`, returning the
     baked payload stored for `BodyId { origin: this feature, slot }`.
  2. A way to add a feature *with* baked payloads in one undo entry, for example
     `Command::AddFeature { …, baked: Vec<(u32, BodyGeom)> }` or
     `Command::SetBaked { body, geom }` inside a `Transaction`.
  3. The baked map is persisted in `bodies/` by DOC-07 in Phase 1, not first in DOC-08 (P1,
     Phase 3).

  S01's file table already lists "imported meshes" under `bodies/`, and MESH-16 assumes baked
  mesh bodies in Phase 1.
- **S07 (additive):**
  - `MeshAttrs::property_groups: Option<Arc<PropertyGroups>>` with
    `PropertyGroups { groups: BTreeMap<u32, PropertyGroup> }` and
    `PropertyGroup::{Materials(Vec<(String, Rgba8)>), Colors(Vec<Rgba8>)}`.
  - `IndexedMesh::append` remaps group ids.
  - This gives `tri_properties` (already in S07) its table, so per-face materials survive mesh
    ops.
  - Also: `MeshBody::analysis` must be callable from `amg-io` export checks (it already is,
    via `IndexedMesh`).
- **S02** (matched to the parallel S02 refinement draft of 2026-10-20):
  1. BREP-13 `amg_brep::io::{read_step, write_step, read_iges, write_iges}` with
     `ForeignModel`/`ForeignNode` is what IO-06/IO-07 consume. Please keep:
     - `instance_of` for shared prototypes;
     - per-face colours keyed by `FaceId`;
     - `source_unit_mm` (S12 reports it as the declared unit);
     - progress/cancel through `JobCtx`.
  2. BREP-08 `TessMesh::to_indexed_parts` is welded and watertight for closed solids. IO-09's
     validity test depends on this.
     - P1: optional `max_edge_length` / `max_aspect_ratio` fields on `TessQuality`, for
       Fusion-style export refinement.
  3. BREP-17 `project_edges` / `plane_section` → `geom::CurveSeg` feed IO-08 face export.
     IO-08 needs the loops of a planar face as ordered, closed `CurveSeg` chains (outer
     first). Please confirm `project_edges(face_edges, face_plane)` returns them ordered, or add
     `planar_face_loops(&Shape, FaceId) -> KResult<(Plane, Vec<Vec<geom::CurveSeg>>)>`.
  4. `Shape: Send + Sync` (ADR-014). The S02 draft already does this.
- **S16:**
  - AM-06 should depend on **IO-11 + IO-04** (writer and Orca flavour), not IO-03 (now the
    reader). S16's requested `Model3mf`/`write_3mf` sketch maps 1:1 onto `Scene` +
    `amg_io::export(…, Format::ThreeMf, …)`:
    - `Object3mf.extruder` → `SceneObject::filament`;
    - `tri_extruder` → `face_materials` slots with `MaterialSlot::filament`;
    - `BuildItem3mf` → `Scene::roots`, and `plate` → `Scene::plates`;
    - `SlicerFlavor::Core` is named `Generic` here;
    - `W: Write + Seek` is replaced by `Sink::Path` (atomic) or `Sink::Memory`;
    - binary STL through the same `export`.
  - The print setup (AM-01) supplies `filaments` and per-body filament for
    `ExportPrep`.
  - Resin hand-off uses binary STL (note §3.4) until the AM-06 manual 3MF check passes (QUESTIONS #32, owner, 2026-10-20).
- **S17:**
  - `scene_from_document` uses the body's material/appearance name and colour for
    `MaterialSlot` when no print-setup filament is set. The S17 draft's `Appearance::to_3mf()`
    / `from_3mf()` (`ThreeMfDisplay`) and `Srgba8` are what IO-14 and IO-19 consume. S12
    converts `Srgba8` ↔ `amg_mesh::Rgba8` (both are sRGB + alpha).
  - MAT-01 depends on FND-10 (the agreed repoint).
- **S10:**
  - IO-10 needs a textured-quad primitive in `RenderScene`.
  - IO-15 would like an RGBA viewport capture (`capture_rgba(size) -> JobHandle<Vec<u8>>`) for
    3MF thumbnails. Until it exists, no thumbnail is written (slicers render their own).
- **S03:** SK-11 should use `dxf` 0.6.2 and `usvg` 0.48.1 (licences in note §8). It should map
  `$INSUNITS` with the same table as IO-08.

## Work packages
WPs are ≈ 1–3 days each. IO-01..10 keep their IDs (re-scoped); IO-11..19 are new. Times are
on the reference machine (vision doc), release build. "Corpus" = `testdata/io/corpus.toml`
(note §11) plus the MESH-28 mesh corpus. Every WP ends with `cargo fmt`,
`cargo clippy --workspace -- -D warnings` and `cargo nextest run -p amg-io` (plus the touched
crates) passing.

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| IO-01 | `amg-io` foundation: `Format`/`FormatInfo`/`registry`, `sniff`/`probe` skeleton, `Source`/`Sink` (atomic tmp+rename), `Scene` + `validate`/`instances`/`flatten`/`rescale`, `UpAxis`, `UnitChoice`, `guess_unit`, `scale_to_mm`, `ReadLimits`, options structs, `IoWarning`/`ImportReport`/`IoError` + `Diagnostic`, `testdata/io/corpus.toml` schema + harness | FND-04, FND-10, MESH-01 | P0 | Done | 1. Sniff table test: ≥ 30 fixture heads give the right `Format`, including binary STL starting with `solid`, ASCII STL with BOM, `.amg` zip (→ `UnknownFormat` with hint), STEP, IGES, DXF and SVG. 2. `guess_unit` table test covers ≥ 12 cases from note §7. `scale_to_mm` is exact for in/ft/cm/m (bit-equal to the literal products) and correctly rounded for µm. 3. `Scene::validate` rejects out-of-range objects, slots and cycles (1 test each). `flatten` of 3 instances equals the hand-built mesh. 4. `Sink::Path` leaves the original file intact when the writer errors mid-way (test hook). 5. Every `IoError` variant has a non-empty `user_message`, and every variant that has a remedy has a hint (enumerating test). 6. The corpus harness iterates the manifest under nextest and skips absent fetch-only entries. |
| IO-02 | STL read/write: detection (note §5.1), binary streaming exact weld (§5.3), ASCII parallel parse, multi-solid, face colours, write binary/ASCII, merge/split | IO-01, MESH-28 | P0 | Done | 1. All STL entries of the MESH-28 corpus parse with the manifest triangle count. 2. 20 synthetic quirk cases (note §5.1–5.2: `solid`-headed binary, count 0, truncated, trailing bytes, NaN, CRLF/uppercase/tabs, no `endsolid`, multi-solid, BOM, quads in `outer loop`, empty) each give the expected result and warning. 3. Exact weld's vertex count equals the number of distinct normalised f32 positions (proptest vs a `BTreeSet` oracle), and the result is identical for 1 and 16 threads. 4. Binary write→read is bit-exact for f32-representable input. 5. 1 GB binary (20 M tris, MESH-28 generator) imports in **< 5 s** with peak extra heap ≤ 2.5 GB (`dhat` in the bench). 1 GB ASCII < 6 s. 20 M-tri binary write < 2 s. Criterion benches `io/stl_read_bin_1gb`, `io/stl_read_ascii_1gb`, `io/stl_write_20m`. 6. Cancel during the 1 GB import returns `Cancelled` within 100 ms. 7. Agrees with `stl_io` (dev-dep) on positions and triangle count for the corpus. |
| IO-03 | 3MF reader: OPC/zip (ZIP64, data descriptors, limits), core 1.4 (units, object types, components, build items, metadata, thumbnail), Production `p:path` multi-part, base materials + colour groups (object/triangle), texture-group UVs with warning, slicer extras read (`paint_color`, `mmu_segmentation` via `paint::decode_dominant`, Orca/Prusa model configs), `strict` mode, parallel vertex/triangle scanner | IO-01, MESH-28 | P0 | Done (owner-accepted 2026-11-19) | 1. 3MF Consortium suites 2/3/5/6 (pinned, fetched): every `P_*` case in scope loads in strict mode, and every `N_*` case fails with a specific `IoError`. An allow-list lists out-of-scope cases with reasons, and their count is reported. 2. Slicer fixtures (OrcaSlicer 2.4.x, Bambu Studio 2.8.x, PrusaSlicer 2.9.x CLI exports of CC0 models; `scripts/io/make_slicer_fixtures.ps1`) load with the right object count, names, build transforms and per-face filament (painted fixtures; whole-triangle states exact). 3. All 3MF entries of the MESH-28 corpus load. 4. The scanner matches pure quick-xml parsing on all fixtures (differential test). 5. A 10 M-tri 3MF reads in < 6 s (criterion `io/3mf_read_10m`). 6. Zip bomb, 100-deep XML, component cycle and an encrypted fixture each give the expected error, in < 1 s and < 100 MB RSS. 7. Cancel < 100 ms. |
| IO-11 | 3MF writer, Generic flavour: OPC parts, base materials/pids, components or flat build items, metadata (`Application = Amalgam-<ver>`), thumbnail (PNG encode + downscale), `CoordPrecision`, deterministic zip, `check_export` + `ValidityPolicy`; validation scripts `scripts/io/validate_3mf.py` (PyPI `lib3mf` strict + `xmlschema` against the Consortium consolidated schema) | IO-03, MESH-02 | P0 | Done (Done-when 5 slicer check pending owner) | 1. 50 generated scenes (proptest: objects, groups, materials, per-face slots, transforms) round-trip write→read: positions within 1e-6 mm (`Decimals(6)`) or bit-exact (`Roundtrip`), with identical indices, names, slots and transforms (within 1e-12). 2. Every written fixture passes `validate_3mf.py` (lib3mf strict with no warnings, plus XSD) in CI. 3. Exporting the same scene twice, with 1 and 16 threads, gives byte-identical files. 4. A non-watertight object fails with `InvalidForFormat` listing the object and edge counts. `AllowInvalid` writes it with a warning. 5. Manual check, recorded in the PR with screenshots: a 3-object, 2-material file opens in OrcaSlicer 2.4.x, Bambu Studio 2.8.x, PrusaSlicer 2.9.x and Cura 5.13 with correct positions, scale and names. 6. A 10 M-tri write takes < 8 s (criterion `io/3mf_write_10m`). 7. Un-ignore `reexport_3mf_round_trips` in `crates/amg-features/tests/io_import.rs` (IO-14 Done-when 4 through this writer) and make it pass. |
| IO-04 | 3MF Orca/Bambu flavour: per-filament single-colour `m:colorgroup` + object `pid`, `paint_color` whole-triangle encode (`paint::encode_state`), `Metadata/model_settings.config` (object/part names, `extruder`, part subtypes, plates from `Scene::plates`), Orca-honoured-keys probe recorded in the note | IO-11 | P0 | Done (Done-when 3 GUI/Bambu Studio check pending owner) | 1. `paint::encode_state`/`decode_dominant` round-trip for states 0–32 and match the `CONST_FILAMENTS` table (note §4). 2. Automated Orca check (skipped if `orca-slicer` is not on PATH; required on the owner's machine): for 5 scenes (1–4 filaments; per-object and per-face; 2 plates), `orca-slicer --info` lists the expected objects. In the `--export-3mf` re-export, `model_settings.config` shows the expected `extruder` per object, and the `paint_color` histogram of the model parts matches the painted-face filament histogram. 3. Manual check: the 4-filament per-face test part opens in OrcaSlicer 2.4.x and Bambu Studio 2.8.x with the painted faces on the right filaments (screenshots in PR). 4. With `paint_color` and `model_settings.config` removed, the output passes `validate_3mf.py`. |
| IO-05 | OBJ (+MTL) read/write: own parser (two-pass parallel, negative indices, polygons via ear clipping, vertex colours, `vt`, `o`/`g` options, `usemtl` slots, MTL `Kd`/`d`), writer with optional MTL and normals | IO-01, MESH-28 | P0 | Done | 1. All OBJ entries of the MESH-28 corpus parse with the manifest face count. 2. 15 synthetic quirk cases (negative indices, `v/vt/vn` mixes, concave polygons, degenerate polygons, missing `mtllib`, line continuation, CRLF, vertex colours, `o` without faces) each give the expected result and warning. 3. Concave polygon triangulation preserves the polygon area within 1e-12 relative and has no flipped triangles (proptest, 1000 random simple polygons). 4. Write→read round-trips positions (`Roundtrip` bit-exact), indices, objects and slots. 5. Agrees with `tobj` on triangle count and positions on convex corpus files. 6. 1 GB OBJ reads in < 8 s (criterion `io/obj_read_1gb`). |
| IO-13 | PLY read/write: header (64 KiB limit), ASCII + binary LE/BE, generic elements/properties, vertex/face colours, UVs, point-cloud error; writer binary LE/ASCII, float/double | IO-01, MESH-28 | P0 | Done | 1. All PLY entries of the MESH-28 corpus parse with the manifest face count. 2. 12 synthetic quirk cases (BE, ASCII, uchar/ushort/uint list counts, int/uint indices, extra elements, colours as uchar and float, no faces → `PointCloud`, truncated body, header without `end_header`) behave as specified. 3. Write→read round-trip (double: bit-exact; float: ≤ 1 f32 ulp, with `PrecisionLoss` reported). 4. Agrees with `ply-rs-bw` on the corpus. 5. 1 GB binary PLY reads in < 3 s. |
| IO-14 | `amg-features::io`: `ImportMeshFeature` (`io.import_mesh` v1, raw baked meshes, unit/up-axis/placement params), `import_commands` (one transaction: feature + baked payloads + body names), `scene_from_document` (selection, occurrence transforms, `ExportPrep` filaments and materials; mesh bodies), `link()` | IO-01, DOC-05, DOC-07, MESH-16, MAT-06 | P0 | Done | 1. Importing a corpus STL, 3MF (3 objects) and OBJ creates one timeline feature and the expected bodies. Undo removes them all, and redo restores them with an identical `content_hash`. 2. Editing `unit` mm→in rescales exactly (bbox ×25.4 bit-exact), and only dependants recompute (counter test). 3. Save→load of the `.amg` (DOC-07) restores bit-identical meshes from `bodies/`. 4. `scene_from_document` of an imported 3MF re-exports (IO-11) to a file whose scene equals the original import (objects, transforms within 1e-12, slots). 5. The feature's cache key is identical across two processes. *Needs the S01 baked-payload API (Interfaces requests).* |
| IO-15 | `amg-ui::io`: File > Insert Mesh / Import, drag-and-drop onto the viewport, import dialog (format, declared/assumed unit dropdown with live mm/in extents and print-bed fit, up-axis, merge/separate), export dialog (format, selection, unit, 3MF flavour, validity report with "Repair first" (MESH-04) / "Export anyway"), job progress + cancel, remembered per-format choices | IO-14, IO-11, MESH-04, UI-01, UI-02, UI-10 | P0 | Done (Done-when 5 Orca GUI check pending owner) | 1. Dropping each of STL/3MF/OBJ/PLY onto the viewport imports it. Dropping an unsupported file shows the `IoError` message and hint. 2. While a 1 GB STL imports, no frame exceeds 16 ms (tracing profile) and Cancel stops it within 200 ms. 3. Changing the unit in the dialog updates the shown extents without re-reading the file. 4. Exporting a body with holes shows the validity report, and "Repair first" runs MESH-04 and then exports successfully. 5. A manual Phase 1 script (drag STL → analyse → repair → export 3MF Orca flavour → open in Orca) passes on 3 corpus models. |
| IO-16 | Robustness: `fuzz/` cargo-fuzz project (targets `stl`, `obj`, `mtl`, `ply`, `threemf_package`, `threemf_model`, `paint_decode`, `roundtrip_scene`), seed corpora, scheduled Linux nightly CI job (5 min/target, `-rss_limit_mb=2048 -timeout=2`), minimised crash artifacts in `testdata/io/fuzz/<target>/`, stable regression-replay test | IO-02, IO-03, IO-05, IO-13 | P0 | Done (Done-when 4, 3 green CI nights, pending CI) | 1. Each target runs ≥ 1 h locally (or ≥ 10 M execs) with 0 crashes, 0 OOMs and 0 timeouts. The exec counts are in the PR. 2. `roundtrip_scene` holds for every generated scene (export→import equality as in IO-11 #1). 3. The replay test runs under `cargo nextest` on Windows stable and replays every artifact. 4. The CI job is green for 3 consecutive nights. 5. Every bug found has a fix plus a minimised artifact. |
| IO-06 | STEP AP203/214/242 import/export with assemblies, names, colours: `amg_io::brep` (`scene_from_foreign`/`foreign_from_scene`, `import_step`/`export_step`), `ImportBrepFeature`, components via ASM-01, health report of healed shapes | BREP-13, ASM-01, IO-14 | P0 | Done | 1. The NIST MBE PMI STEP models (public, fetch-only) import with the right component tree, part names and colours (compared with the `ForeignModel` tree), and every body passes BRepCheck. 2. Round trip import → export AP242 → import keeps the component tree, names, colours, volumes (within 1e-9 relative; owner 2026-11-26: parts with edge tolerances above kernel precision are held to area × max edge tolerance) and bboxes (within 1e-6 mm). 3. The owner's Fusion STEP exports under `$AMG_TESTDATA_DIR/fusion/` (QUESTIONS #4) round-trip with the same checks (skipped when absent). 4. A 50 MB STEP imports with progress and cancels within 500 ms (OCCT progress range). |
| IO-09 | Tessellated export quality: `ExportRefinement` presets Low/Medium/High/Custom per body (→ S02 `TessQuality`), tessellation cache by (body key, quality), solid bodies in `scene_from_document`, deviation report | BREP-08, IO-14 | P0 | Done (DW4 met on ordinary parts; 2 OCCT-bound cases -> BREP-18/lane A) | 1. For 10 golden solids (S02 corpus), the measured max deviation (`amg-testkit` Hausdorff against a High+ reference) is ≤ the preset's surface deviation. 2. Every closed solid's tessellation passes `check_export` (watertight) and IO-11 validation. 3. A second export of an unchanged body hits the cache (no tessellation call, counter test). 4. A 1000-face part exports to 3MF Medium in < 300 ms end-to-end. |
| IO-07 | IGES import/export (bodies only, no assemblies): `import_iges`/`export_iges` | BREP-13, IO-06 | P1 | Review | 1. 5 public IGES samples import, with bodies passing BRepCheck after healing (failures listed in the health report). 2. Export→import round trip preserves volume within 1e-6 relative for 10 golden solids. |
| IO-08 | DXF/SVG export of sketches and planar faces: `amg_io::drawing` (`write_dxf` R12/R2000 via `dxf`, `write_svg`), sketch and face sources (S02 BREP-17 `project_edges`) | SK-01, IO-01, BREP-17 | P1 | Done | 1. 10 test sketches (lines, arcs, circles, ellipses, splines; construction on a separate layer) export to DXF R2000 and R12. Re-reading them with the `dxf` crate gives the same entities within 1e-9 mm (R12 polylines within 1e-3 mm). 2. SVG output parsed by `usvg` has a bbox within 1e-6 mm of the sketch bbox and the correct Y orientation. 3. A planar face with 2 holes exports 3 closed loops. 4. `$INSUNITS` is correct for mm and inch. |
| IO-10 | Canvas: `io.canvas` extension record (image blob, plane, placement, opacity, 2-point calibration), insert/calibrate UI in `amg-ui::io`, PNG/JPEG decode (`image`) | RND-03, RND-07, DOC-05, UI-04 | P1 | Done | 1. Inserting a PNG on the XY plane shows it at the expected size. After 2-point calibration (image distance → 50 mm), a measured distance on the canvas is within 0.1 % of 50 mm. 2. Opacity and calibration are undoable and survive save/load. 3. A 20 MP JPEG decodes in a job without frames > 16 ms. *Needs S10's textured quad.* |
| IO-12 | 3MF Prusa flavour + per-object slicer settings: `slic3rpe:mmu_segmentation`, `Metadata/Slic3r_PE_model.config` (names, extruder per volume), re-checked against the then-current PrusaSlicer release (facets-JSON migration, note §3.2); optional per-object layer height / infill overrides for Orca and Prusa from S16 | IO-04 | P1 | Todo | 1. `prusa-slicer-console --info` on 5 scenes reports the expected object and facet counts. Manual check in the current PrusaSlicer release: per-object and per-face extruders are correct (screenshots). 2. Prusa-flavour output passes `validate_3mf.py`. 3. Per-object overrides appear in Orca/Prusa's object settings list (manual check). |
| IO-18 | 3MF Beam Lattice: read (beams/balls → capsule mesh, with a warning) and write S08 strut lattices as beams | IO-11, IMP-06 | P2 | Review | 1. Consortium suite 7 (beam lattice) `P_*` cases load and `N_*` cases fail. 2. A 10 k-beam lattice writes and validates with lib3mf, and its beam count and radii round-trip exactly. 3. (from IMP-09, S08 refinement log 2026-12-06) A conformal strut lattice (`implicit.lattice` with a cylindrical mapping, e.g. the IMP-09 tube: r 20–30 mm, 100 mm, 24 cells around, built by `BeamGraph::from_conformal`) writes as beams, validates with lib3mf, and its node count, beam count and radii round-trip exactly. |
| IO-19 | 3MF full Materials extension: texture2d images, composites, multiproperties, PBR display properties → S17 appearances | IO-03, MAT-02 | P2 | Todo | 1. Consortium suites 2/6 cases that were allow-listed in IO-03 for materials now pass. 2. A textured fixture round-trips with byte-identical texture images and UVs within 1e-6. |
| IO-20 | Topological naming for imported B-rep bodies (QUESTIONS #106, option a): `io.import_brep` (STEP/IGES, and any other B-rep import path) emits `BodyNaming::for_import(feature, &shape)` instead of `naming: None`, so faces, edges and vertices of imported solids can be picked and referenced | IO-06 | P0 | Done | 1. On a corpus STEP part, `topo_ref_at` returns a ref for every face, edge and vertex, and the refs resolve after save/load and after a recompute. 2. Fillet, Shell and Sketch-on-face on an imported STEP face work end to end (feature tests), and a Volumetric Lattice open face / solid region on `filleted_box.step` works without the IMP-15 test-only naming feature (remove it). 3. Existing documents with unnamed imports load and get names on their next recompute; nothing stored changes format. 4. Import time grows ≤ 5 % on the largest corpus STEP file. |
| IO-21 | STEP (and IGES once IO-07 lands) in the `amg-ui::io` import/export UI (IO-06 / IO-20 leftover): File > Import and drag-and-drop accept `.step/.stp` (and `.iges/.igs`), the import dialog shows a B-rep plan (bodies, assembly tree, names, colours, unit, merge/separate), import runs as a job with progress, cancel and the busy spinner, and File > Export offers STEP for selected bodies or the design | IO-06, IO-15, IO-20 | P0 | Review | 1. Kittest: dropping a corpus STEP assembly onto the viewport opens the dialog with the right body count and tree; OK inserts one undoable `io.import_brep` feature, and its faces are pickable (fillet on an imported edge from the UI). 2. Importing the largest corpus STEP file never blocks the UI thread (frames ≤ 33 ms p95) and can be cancelled. 3. Export of a selected body to STEP round-trips (volume within 1e-6 relative). 4. Meshes still go through the existing mesh path unchanged. |

Status values: `Todo`, `Refining`, `Ready`, `In progress (agent/branch)`, `Review`, `Done`,
`Blocked (reason)`.

Proposed phase placement (the roadmap is not edited here; see the Refinement log):
- **Phase 1:** IO-01, IO-02, IO-03, IO-11, IO-04, IO-05, IO-13, IO-14, IO-15, IO-16.
- **Phase 2:** IO-06, IO-09.
- **Phase 3:** IO-07, IO-08, IO-10, IO-12.
- **Phase 5:** IO-18, IO-19.

## Testing
- **Unit tests** per reader/writer, with each quirk table from the note §5, §6 and §9.2 as
  individual cases.
- **Round-trip property tests** (`proptest`): Scene → each writer → reader equals the original
  within the format's precision (STL: f32; 3MF/OBJ: `Decimals(6)` or `Roundtrip`; PLY:
  float/double).
- **Conformance:** 3MF Consortium test suites (positive and negative). Exported Generic files
  are validated with PyPI `lib3mf` (strict) and `xmlschema` against the consolidated schema in
  CI (`scripts/io/validate_3mf.py`; Python is a dev dependency).
- **Differential oracles** (dev-deps only): `stl_io`, `tobj`, `ply-rs-bw`; the 3MF scanner vs
  quick-xml.
- **Corpus:**
  - `testdata/io/corpus.toml` (synthetic, Consortium, slicer fixtures) and the MESH-28 mesh
    corpus;
  - golden metrics in `tests/golden/io/<format>/<case>.toml` (volume, area, bbox, counts via
    `amg-testkit`).
- **Slicer checks:**
  - automated where a CLI exists: `orca-slicer --info` / `--export-3mf` (IO-04),
    `prusa-slicer-console --info` (IO-12), skipped when the binary is absent;
  - manual screenshots for Bambu Studio, Cura and Chitubox.
- **Determinism:** 1 vs 16 rayon threads and two runs give a bit-identical `Scene` and
  byte-identical output.
- **Fuzzing (IO-16):** nightly Linux libFuzzer, plus stable regression replay on Windows.
- **Benchmarks** (criterion, `amg-io/benches/`): `io/stl_read_bin_1gb`,
  `io/stl_read_ascii_1gb`, `io/stl_write_20m`, `io/3mf_read_10m`, `io/3mf_write_10m`,
  `io/obj_read_1gb`, `io/ply_read_1gb`. Input files are generated on first run into
  `target/bench-data/` (not committed).

## Performance targets
Reference machine (vision doc), release build. Import time for large meshes isn't a vision
budget row yet; the refinement report proposes adding "1 GB binary STL import < 5 s".

| Scenario | Target |
|---|---|
| Binary STL 1 GB (20 M tris) → `IndexedMesh`, exact weld | < 5 s, peak extra heap ≤ 2.5 GB |
| ASCII STL 1 GB | < 6 s |
| Binary STL write 20 M tris | < 2 s |
| 3MF read 10 M tris | < 6 s |
| 3MF write 10 M tris (Deflate 1) | < 8 s |
| OBJ read 1 GB | < 8 s |
| PLY binary read 1 GB | < 3 s |
| 100 k-tri file → body in document (excluding first render) | < 300 ms |
| Cancel latency, any import/export | < 100 ms (UI shows it within 200 ms) |
| UI thread during any import/export | no frame > 16 ms (vision) |

## Open questions
1. **(owner)** Default 3MF flavour for File > Export: **Generic** (strictly valid, opens
   everywhere; per-object colours, but Orca doesn't map them to extruders) or **Orca/Bambu**
   (multi-material extruders in Orca, but not strictly valid 3MF because of `paint_color`)?
   *Recommended:* Generic for File > Export. Orca is selected automatically by AM-06 "Send to
   OrcaSlicer", and the dialog remembers the last choice.
   **Resolved 2026-10-20 (owner, QUESTIONS #30):** Generic is the File > Export default.
2. **(owner)** Non-watertight 3MF export: block by default with "Repair first" / "Export
   anyway" (*recommended*, matching the vision's "fail loudly"), or warn only?
   **Resolved 2026-10-20 (owner, QUESTIONS #31):** block by default, with "Repair first" and
   "Export anyway".
3. **(owner)** Which Chitubox edition/version do you use, and does it open 3MF? This decides
   whether resin hand-off is STL (default) or 3MF.
   **Resolved 2026-10-20 (owner, QUESTIONS #32):** STL hand-off until the AM-06 manual 3MF
   check passes on the owner's Chitubox (edition not stated).
4. **(owner)** Add a vision budget row "Import 1 GB binary STL < 5 s"? FND-08's `BUDGETS` and
   its row-count test would then need one more entry.
   **Resolved 2026-10-20 (owner, QUESTIONS #33):** yes. The row is in `docs/00-vision.md`;
   FND-08's `BUDGETS` table (lane E) gets the entry when the FND-08 branch is merged.
5. **(resolved, see log)** Import as a parametric timeline feature (Fusion "Insert Mesh"), or
   as plain baked bodies? → feature.
6. **(resolved, see log)** Own parsers vs crates for STL/OBJ/PLY/3MF → own, with crates as
   oracles.

## Refinement log
- **2026-10-20 (S12 refinement, lane G agent).**
  - **Read:** AGENTS.md, the vision, architecture, ADRs, the roadmap, QUESTIONS (binding
    answers: #2 Orca + Chitubox with MMU multi-material, #4 private Fusion STEPs later, #19
    licensing of corpora, #20 no owner STLs), the Ready specs S00/S01/S03/S07, and the notes
    units-and-quantities and mesh-processing.
  - **Research:**
    - 3MF Consortium specs: core 1.4.0, Materials 1.2.1, Production 1.1.2, Beam Lattice
      1.2.0.
    - Conformance test suites (BSD-2-Clause, P/N naming), lib3mf 2.5.0 (BSD-2-Clause, PyPI).
    - OrcaSlicer `bbs_3mf.cpp` / `TriangleSelector.cpp` / `Model.cpp` / `PrintConfig.cpp`
      and the PrusaSlicer `Model3mf.cpp` / import matrix.
    - Slicer release versions.
    - crates.io versions and licences.

    Everything is recorded in `docs/notes/import-export-formats.md`.
  - **Key findings driving the design:**
    1. **Orca for 3rd-party 3MFs.**
       - It maps object-level `m:colorgroup` colours to extruders.
       - It ignores triangle `pid/p1`.
       - It reads per-face filaments only from the unprefixed `paint_color` attribute.

       Hence separate Generic (strictly valid) and Orca flavours. Amalgam never writes
       another producer's `Application` name to trigger Orca's project path.
    2. **Bambu/Orca projects use Production-extension multi-part models**, so `p:path` reading
       is Phase 1, not optional.
    3. **3MF `model` meshes MUST be manifold and outward-oriented**, so there is an export
       validity gate with "Repair first".
    4. **`memmap2` needs `unsafe`**, which AGENTS.md forbids here, so STL streaming uses
       chunked reads.
    5. **`threemf` is 0BSD** (not in the `deny.toml` allow-list) and covers core only. The
       Rust `lib3mf` is 0.1.x. So we write our own 3MF on `zip` + `quick-xml`, and the
       official lib3mf is a Python validation tool.
  - **Decisions:**
    - **Own parsers** for STL/OBJ/PLY/3MF, for f64, streaming, cancel/progress, bounded
      allocation, line/byte-located errors and determinism. `stl_io`/`tobj`/`ply-rs-bw` are
      dev-dep oracles.
    - **Import is a timeline feature** (`ImportMeshFeature`) with raw baked meshes and
      editable unit/up-axis/placement, as in Fusion's Insert Mesh. This needs the S01
      baked-payload API (request).
    - **Format-neutral `Scene`** for both directions. The document adapter goes in
      `amg-features::io`, because `amg-io` sits below `amg-doc`.
    - **Units:** declared units are honoured; unitless files import as mm with a suggestion
      and are never silently rescaled.
  - **WP changes:**
    - IO-01 re-scoped to the `amg-io` foundation, with deps **FND-04, FND-10, MESH-01** (the
      FND-10 repoint as agreed; MAT-01 likewise depends on FND-10, requested to S17). The UI
      part moved to the new IO-15.
    - IO-03 split into a reader (IO-03) and a Generic writer (new IO-11).
    - **IO-03 no longer depends on MAT-01.** Materials enter through `MaterialSlot` in the
      adapter, and MAT-01 is optional for IO-14.
    - **IO-04 re-scoped to the Orca/Bambu flavour and raised P1 → P0**, because the owner's
      MMU workflow (QUESTIONS #2) needs it in Phase 1. Its dep on AM-06 was removed: AM-06
      should depend on IO-04, not the reverse.
    - Prusa flavour and per-object settings split out as IO-12 (P1).
    - IO-05 limited to OBJ. PLY is the new IO-13.
    - New: IO-14 (document adapter and import feature), IO-15 (UI), IO-16 (fuzzing), IO-18
      (beam lattice, P2), IO-19 (full materials, P2).
    - **STEP/IGES repointed from BREP-10 to BREP-13**, and IO-08 to BREP-17, following the
      parallel S02 refinement draft. That draft splits STEP/IGES (`ForeignModel`) out of
      healing.
    - IO-06 dep IO-14 added; IO-09 dep IO-14 added; IO-08 dep IO-01 added; IO-10 deps DOC-05
      and UI-04 added.
    - The reader WPs (IO-02/03/05/13) depend on MESH-28 for the corpus and the benchmark
      generator.
    - The S16 draft's requested `write_3mf` API and the S17 draft's `ThreeMfDisplay`/`Srgba8`
      were matched (see Interfaces requests).
    - IO-17 is not used.
  - **Ownership:** `amg-features::io` is a new lane-G module. The roadmap §Lanes should list it
    (report).
  - **Phase proposal (for the coordinator):**
    - Phase 1 G: IO-01, IO-02, IO-03, IO-11, IO-04, IO-05, IO-13, IO-14, IO-15, IO-16.
    - Phase 2 G: IO-06, IO-09 (unchanged).
    - Phase 3 G: IO-07, IO-08, IO-10, IO-12.
    - Phase 5 G: IO-18, IO-19.

    Every WP is scheduled no earlier than its deps: IO-14 needs DOC-05/DOC-07/MESH-16
    (Phase 1). IO-15 needs UI-01/02/10 (Phase 1). IO-10 needs RND-03/UI-04 (Phase 1). IO-18
    needs IMP-06 (Phase 3).
  - Status set to `Refined`.
- **2026-11-09 - IO-01 `amg-io` foundation (implementing agent, branch `engels-hub/wp-IO-01-io-foundation`).** Status `Review`.
  - **Landed in `crates/amg-io`:**
    - `format`: `Format`, `FormatInfo`, `registry()`, `Format::sniff`, `check_extension` (the `ExtensionMismatch` warning).
    - `stl`: `detect` (note §5.1 rules 1-5) and `StlKind`.
    - `endpoint`: `Source` and `Sink`, with an atomic tmp+rename `Sink::write`.
    - `scene`: `Scene` with `instances`, `world_aabb`, `triangle_count`, `flatten`, `rescale` and `validate`.
    - `units`: `UpAxis`, `UnitChoice`, `guess_unit`, `scale_to_mm`, `scale_from_mm`, `convert_length`.
    - `options`: `ReadLimits` and all option structs, with serde.
    - `error`: `IoWarning`, `ImportReport`, `ExportCheck`, `IoError` with `Diagnostic`.
    - `lib`: `probe`, `check_export` (real, uses `amg_mesh::analyze`), and `import`/`export` skeletons that answer `Unsupported` until IO-02/03/05/11/13 land. `registry()` therefore reports `can_import`/`can_export = false` for every format. Each reader/writer WP flips its flags.
    - `zipdir`: a names-only central-directory reader (EOCD, ZIP64 locator, entry limit) for `probe`. IO-03 owns the full reader.
  - **Fixtures and harness:**
    - `testdata/io/corpus.toml` has 51 synthetic CC0 entries (`heads/*.fixture`, at most 4 KiB each, 91 KB in all).
    - `testdata/io/.gitattributes` is new (not in the WP's TARGET list, but inside `testdata/io/`). It switches off the root `text=auto eol=lf` and the `*.stl`/`*.3mf` LFS filters for `*.fixture`, so CRLF/BOM fixtures stay byte-exact.
    - `tests/corpus.rs` iterates the manifest. It skips absent fetch-only entries and un-fetched LFS pointers unless `AMG_REQUIRE_TESTDATA=1`.
    - It also sniffs and probes every STL/PLY of the real MESH-28 corpus.
  - **Done-when evidence:** see `D:/coding/amalgam-handoff/IO-01.md`. 56 nextest tests pass.
  - **Deviations (decide whether to keep):**
    1. *Cycles.* `Scene` is an owned tree, so a cycle cannot be built and `validate` cannot "reject cycles". It rejects group nesting deeper than `MAX_GROUP_DEPTH = 256` (`LimitExceeded`) instead. That is what stops a reader that unrolls a cyclic 3MF component reference. The readers still reject cycles themselves (IO-03, note §9.2). The Done-when "cycles" test is the depth test.
    2. *New error variant.* `IoError::InvalidScene { message }`: the interface had no variant for an inconsistent `Scene`. Additive (`IoError` is `#[non_exhaustive]`).
    3. *Loose binary-STL sniffing.* `Format::sniff` applies note §5.1 rules 1-2 as written. Rules 3-4 (wrong count, truncated, trailing bytes) would make every binary file of at least 84 bytes an STL, so when sniffing without a known format they also need a plausibility test (`stl::looks_like_binary`). It needs a whole first triangle record in the head, a header without control bytes, a NUL in the record, and finite vertices below 1e12. `stl::detect` itself (explicit format) is unchanged and follows the note exactly. Found by the real MESH-28 corpus and the synthetic negatives.
    4. *3MF in `sniff`.* A head-only sniff of a zip returns `ThreeMf` only if the first entry is under `3D/`, or is `[Content_Types].xml` with a `3D/` name later in the head. `probe` reads the central directory and is authoritative (it needs `[Content_Types].xml` and a `3D/` part). An `.amg` (`design.json` + `manifest.json`) gives `UnknownFormat`, and its hint names File > Open.
    5. *`brep` feature.* `amg-brep` is now an optional dependency behind cargo feature `brep` (default off), as S12 §3 says. `amg-app`/`amg-cli` must enable it when they depend on `amg-io` (none does yet). `registry()` omits STEP/IGES without it.
    6. *Defaults not fixed by the spec:* `ObjWriteOptions { mtl: true, normals: false }`, `PlyWriteOptions { binary: true, double: false }`. Both can change in IO-05/IO-13.
    7. *`UnitChoice` helper.* `UnitChoice::resolve(declared)` is an addition.
    8. *`scene` constructors.* `SceneObject::new` and `SceneNode::mesh`/`group` are additions.
    9. *`ReadLimits` and PLY.* `ReadLimits` has no `max_header_bytes` (the interface struct omits it). IO-13 adds it or uses a constant.
    10. *`ExportOptions` helper.* `ExportOptions::validity_for(format)` is an addition.
    11. *`guess_unit` edge cases.* An all-zero or non-finite extent gives mm with `Low` confidence. The note was silent. A declared unit gives `High`, and candidates always include mm and inch.
  - **Left over (not in IO-01):**
    - The `paint`, `drawing` and `brep` modules are IO-03, IO-08 and IO-06.
    - `probe` leaves `declared_unit`, `objects` and `triangles_estimate` (other than binary STL) to the reader WPs.
    - `check_export` has no `Warn`/`Require` policy driver (IO-11/IO-02 call it from their writers via `ExportOptions::validity_for`).
    - The `Cargo.lock` change is only amg-io's new dependency edges plus `tempfile`/`sha2` as dev-deps (both were already in the lock file).
- **2026-11-10 - IO-02 STL read/write (implementing agent, worktree wp-IO-02-io-stl).** Status `Review` (the 1 GB benches are NOT yet measured, see below).
  - **Landed in `crates/amg-io`:** `stl::read` (binary streaming with sharded exact weld, parallel ASCII, multi-solid, 15-bit face colours VisCAM and Magics), `stl::write` (binary/ASCII, merge or `<stem>_<n>.stl`, colours, unit, validity policy, f32 `PrecisionLoss` warning above 1e-5 mm), `import`/`export` dispatch for STL (unit, `merge_objects`, up axis, extension-mismatch warning), registry flags for STL. Modules `stl/{ascii,read,weld,write}.rs`.
  - **Weld choice:** sharded hash maps (64 shards) with an order-restoring merge, no locks and no `unsafe`; vertex ids are first-seen order, so output is identical for any thread count and chunking (tested 1 vs 16 threads, proptest vs `BTreeSet` oracle).
  - **Tests:** 26 synthetic quirk cases (`tests/stl_quirks.rs`), corpus + `stl_io` agreement over 159 STLs of MESH-28 (8 fetch-only skipped, 6 files `stl_io` itself cannot read), bit-exact binary round trip, proptest. 102 nextest tests pass; clippy `-p amg-io --all-targets --all-features` and fmt clean.
  - **Benches:** `benches/stl.rs` (criterion `io/stl_read_bin_1gb`, `io/stl_read_ascii_1gb`, `io/stl_write_20m`, cancel latency) and `benches/stl_heap.rs` (dhat). Inputs are generated into `CARGO_TARGET_DIR/amg-io-bench-data`. Timing bounds assert only under `AMG_STRICT_TIMING=1`.
  - **Deviations:** (1) `triangles_read` counts triangles that became faces (non-finite ones are in the warning). (2) Rule 4 with declared count 0 gives `Empty`, as the note says. (3) A short `solid ... endsolid` file with no facet is `Empty` for an explicit STL import (detect still says Malformed). (4) The `PrecisionLoss` threshold for STL is 1e-5 mm. (5) `merge = false` with a memory sink is `Unsupported`. (6) `StlWriteOptions` default validity is `Warn`, which runs MESH-02 analysis; benches use `AllowInvalid`.
  - **Left over:** the dhat peak-heap, timing and cancel-latency numbers for the 1 GB files (Done-when 5, 6): the run was killed by low system memory and not repeated.
- **2026-11-10 - IO-02 benches (coordinator).** Done-when 5 and 6 measured on the owner machine (release, `AMG_STRICT_TIMING=1`), all within budget:
  - `io/stl_read_bin_1gb` (20 M tris) 1.19 s median (bound 5 s); `io/stl_read_ascii_1gb` (913 MB, 4.05 M tris) 1.52 s (bound 6 s); `io/stl_write_20m` 456 ms (bound 2 s).
  - dhat peak extra heap: binary 1 GB 1177 MB, ASCII 310 MB (bound 2.5 GB).
  - Cancel latency: 12 / 37 / 64 ms at 5 %, 40 % and 75 % of the import (bound 100 ms). The bench used fixed 50/400/1200 ms delays, and the 1.19 s import finished before the 1200 ms cancel; it now times one import first and cancels at those fractions of it.
- **2026-11-10 - IO-05 OBJ (+MTL) read/write (implementing agent, worktree wp-IO-05-io-obj).** Status `Review`; every Done-when item is met (numbers below, full evidence in `D:/coding/amalgam-handoff/IO-05.md`).
  - **Landed in `crates/amg-io`:** module `obj/{parse,read,triangulate,mtl,write}.rs` (public: `amg_io::obj::{read, write, parse_mtl, Mtl, MtlMaterial}`), `import`/`export` dispatch for OBJ (shared `finish_import` with STL: unit, `merge_objects`, up axis, extension-mismatch warning), registry flags for OBJ. `stl::{stream, open_at, count_degenerate}` became `pub(crate)` so OBJ reuses the STL streaming helper.
  - **Reader design:**
    - The file is streamed in 16 MiB chunks cut after the last newline that does not continue a line (`\`).
    - Per chunk: pass 1 counts `v`/`vt`/`f`/lines per parallel block; prefix sums give each block what precedes it; pass 2 parses the blocks in parallel, so negative indices resolve inside the block. Blocks are merged in order, so the result does not depend on thread count or chunking (proptest: 1 vs 16 threads, chunk sizes 8 B to 700 B, three `ObjGroups` modes).
    - Faces with 3 corners go straight to `tri_v`. A polygon with n ≥ 4 corners reserves n-2 placeholder triangles and is ear-clipped at the end, in parallel, when every vertex is known (so forward references work). The ear clipper projects along the dominant axis of the Newell normal, keeps the polygon's winding, clips strictly convex ears first and zero-area ones only when stuck, and falls back to a fan for degenerate, self-intersecting or > 4096-corner polygons (`PolygonTriangulated.fallback_fan`).
    - Out-of-range, zero or too-negative indices drop the face (`InvalidIndexDropped`); faces on a non-finite vertex are dropped (`NonFiniteDropped`). Malformed numbers or vertex references are `Malformed` with the 1-based line of the statement.
    - `o`/`g` (`ObjGroups::Objects`): both start a new object once the current one has faces; before that an `o` name wins over a following `g`. `g default` and an empty `g` are unnamed. `FaceGroups`: `o` splits objects, `g` becomes a `FaceGroupInfo { name, origin: Import { object } }`. `Ignore`: one object. Objects without faces are dropped and counted (`UnsupportedContentIgnored { "object without faces" }`).
    - Vertices: one object keeps every `v` in file order; several objects keep the vertices they use, in ascending file order (so write→read keeps indices). `vt` becomes `corner_uvs` (missing corners get (0, 0)); `vn` is dropped; `v x y z r g b [a]` becomes `vertex_colors` (0-1 floats, or 0-255 when any component exceeds 1).
    - `usemtl` gives slots in first-use order (`off` and `(null)` mean no slot); `mtllib` is read next to the OBJ and only as a plain relative path (no `..`, drive or UNC), `Kd` is the colour and `d` / `1 - Tr` the alpha; undefined materials get the MTL default grey 0.8; missing files give `MissingReference`; `map_*` statements are counted as ignored. A memory source cannot load an MTL.
    - `l`, `p`, curves and surfaces, and unknown statements are counted in `UnsupportedContentIgnored` warnings.
  - **Writer:** `o` per placed instance in world space, `v` (with colours when present, alpha only if any is not 255), de-duplicated `vt`, optional area-weighted `vn`, `usemtl` runs, `mtllib` + `<stem>.mtl` (written first, each atomically) with a path sink. Numbers: `Decimals(n)` trimmed (fast integer path, `-0` becomes `0`) or `Roundtrip` (shortest f64). `PrecisionLoss` when the rounding step exceeds 1e-5 mm. Validity default `Warn`, as for STL. Formatting is block-parallel and the output is byte-identical for any thread count.
  - **Tests:** 156 nextest tests pass in `amg-io` (clippy `-p amg-io --all-targets --all-features` and `--workspace --all-targets` clean, fmt clean). 26 quirk cases (`tests/obj_quirks.rs`), triangulation proptest with 1000 random star-shaped (concave) polygons in random planes (`obj::triangulate`), chunk/thread independence proptest, write→read round trips incl. a proptest over arbitrary f64 (`tests/obj_roundtrip.rs`), corpus and `tobj` agreement (`tests/obj_corpus.rs`), unit tests for the scanner, MTL parser and number formatting.
  - **Deviations / notes:**
    - The MESH-28 manifest has **no OBJ entries** (173 STL, 3 PLY). Done-when 1 and 5 therefore iterate any `format = "obj"` entry (none today) and, for real data, derive an OBJ from every committed STL entry (our writer, in memory; 165 entries checked, the 8 fetch-only ones skipped), read it back, and compare face counts with the manifest and triangles with `tobj`. Request for MESH-28: add a few real OBJ files (quads, concave polygons, groups, an MTL).
    - `tobj` fan-triangulates polygons and numbers vertices by first use, so for convex polygons the test compares triangle count, the set of positions and the total area, not the triangle layout.
    - The geodesic generator tops out at frequency 1000 (20 M triangles, 10 M vertices), which is only 0.83 GB with 6 decimals. The 1 GB bench input is written with `Roundtrip` coordinates (1 096 471 911 bytes).
    - A memory sink writes `usemtl` lines but no MTL (it has no folder), and says so with a warning.
    - `tests/stl_quirks.rs` (IO-02) checked that OBJ export is `Unsupported`; it now checks PLY.
  - **Measured** (release bench profile, `AMG_STRICT_TIMING=1`, shared 32 GB machine with five other workers building): `io/obj_read_1gb` on 1 096 471 911 bytes / 20 000 000 triangles: first read 1.36 s (bound 8 s), criterion [1.349 s, 1.424 s, 1.546 s].
  - **Left over:** the polygon-preserving read option for FRM-10 (see Interface changes); OBJ cancel latency and peak heap were not benchmarked (not in Done-when); fuzz targets `obj` and `mtl` for IO-16 can call `obj::read` and `obj::parse_mtl`.

- **2026-11-11 - IO-03 3MF reader (implementing agent, worktree wp-IO-03-io-3mf-read).** Status `Review`. Done-when 2 is NOT met (no slicer CLI on the machine, see below). Evidence: `D:/coding/amalgam-handoff/IO-03.md`.
  - **Landed in `crates/amg-io`:**
    - Module `threemf/`: `package` (OPC and zip limits), `model` (quick-xml model parser), `scan` (parallel vertex/triangle scanner), `build` (scene assembly), `config` (slicer configs) and `xml` (helpers).
    - Public `amg_io::threemf::read`, plus the `#[doc(hidden)]` `read_with` / `Tuning` for differential tests, benches and IO-16 fuzzing.
    - Public `amg_io::paint::{encode_state, decode_dominant, PaintError, MAX_STATE}`.
    - `import` dispatch for 3MF: the declared unit goes through `UnitChoice::resolve`, then `merge_objects`, and the up axis is composed onto the build transforms. The registry reports `can_import` for 3MF.
    - Dependencies: `zip` (workspace configuration), `quick-xml` 0.42.0 (`default-features = false`), `memchr` 2.8.3, `serde_json` (workspace; Orca `project_settings.config`).
  - **Reader design:**
    - *Package.* The `zip` crate handles ZIP64, data descriptors and Stored/Deflate entries. `zipdir` checks the entry count before the central directory is read. For each part, the declared size is checked against `max_entry_uncompressed`, `max_total_uncompressed` and, above 64 MiB, `max_compression_ratio` before any byte is inflated. The same caps are enforced while inflating (1 MiB reads, each followed by a cancel check). Part names are percent-decoded, dot segments are resolved, and names compare case-insensitively. Relationships are resolved against their source part. Secure Content (a keystore content type or relationship) and zip-level encryption give `Encrypted`. DTDs are refused.
    - *Model.* quick-xml runs without its own end-name checks and namespace resolution; we keep the element stack and the `xmlns` scopes ourselves. That lets quick-xml restart after the `<vertices>` / `<triangles>` range the scanner consumed. The scanner splits the range at element starts into 4 MiB chunks and parses them in parallel with a byte scanner for the plain form (known attributes; no entities, comments or foreign elements). On anything else, the whole range goes through the quick-xml reference walk. Both paths share the value parsers (`ST_Number` in strict mode, indices, colours), so their results are identical (differential test). Before allocating, a byte search bounds the element counts against `max_vertices` / `max_triangles`.
    - *Scene.* Build items become roots and components become groups, with shared mesh objects, cycle detection, `max_component_depth`, and a cap of 10 M nodes against exponential component DAGs. `keep_components = false` flattens to one root per instance. Non-root parts (Production `p:path`) are loaded when referenced, and parts in another unit are converted to the root unit.
    - *Properties.* Base materials and colour groups become `MaterialSlot`s in first-use order. Object `pid/pindex` becomes `SceneObject::material`. Triangle `pid/p1` becomes `face_materials`, only where it differs from the object default (no `p1` = object default, missing `p2/p3` = `p1`). Texture groups become `corner_uvs`, with a warning. Composites are flattened to their first base material, multiproperties to their first base/colour layer, and per-corner colour gradients to the first corner, each with a warning.
    - *Slicer extras* (`read_slicer_extras`):
      - `paint_color` or `slic3rpe:mmu_segmentation` goes through `paint::decode_dominant` to "Filament N" slots with `filament = Some(N)`. Slot colours come from the project (Orca `project_settings.config` `filament_colour`, Prusa `Slic3r_PE.config` `extruder_colour`), else from a fixed palette. Split triangles give `PaintApproximated`.
      - Orca `model_settings.config`: the object name goes on the root group, part names on the parts. Per-part and per-object `extruder` become `SceneObject::filament`, and part `subtype` becomes `part_subtype`. Plates become `Scene::plates`, but only when there are two or more.
      - Prusa `Slic3r_PE_model.config`: names, extruders and volume types. An object with several volumes is split into one scene object per volume under a group.
    - *Strict mode* (conformance) checks:
      - OPC: part-name segments, ASCII names, content types, relationship Ids, duplicates, external targets, target case, orphan rels parts and unknown package metadata relationship types; the StartPart.
      - Model structure: unknown core elements and attributes, `xml:space`, metadata names and duplicates, resource order and forward references, ids, `pid`/`pindex` ranges, multiproperties rules, texture relationships and content types, Production UUIDs and `p:path` rules.
      - Geometry and images: distinct triangle indices, CMYK JPEG thumbnails, mirroring placements, and closed, oriented, outward `model`/`solidsupport` meshes (`amg_mesh::analyze`).
    - *Normal mode* loads non-manifold `model` meshes with a `NotManifold` warning. The edge count behind it is bucketed and cancellable.
  - **Done-when evidence** (shared 32 GB machine, 4 workers):
    1. Suites 2/3/5/6 at test_suites commit `f483d3be`: 1361 cases, fetch-only via `testdata/io/fetch-3mf-suites.ps1`, with the sha256 manifest `testdata/io/3mf-suites.sha256`. 1066 P_* cases load in strict mode and 273 N_* cases fail (Malformed 260, UnsupportedRequiredExtension 13). 22 are allow-listed in `testdata/io/3mf-conformance.toml`: 4 × N_*_0421 (printable area), 3 × N_*_0420 (the fixtures lack the DTD they should contain) and 15 × P_XPX_072x (the Production *alternatives* extension). Test: `tests/threemf_conformance.rs`.
    2. **Not met.** `scripts/io/make_slicer_fixtures.ps1` and `tests/threemf_slicer_fixtures.rs` (with the manifest `testdata/io/slicer/fixtures.toml`, still empty) are in place. No OrcaSlicer, Bambu Studio or PrusaSlicer CLI is installed here, and the painted fixtures need a GUI step. Until then, `tests/threemf_quirks.rs` covers the same structure with synthetic packages: Orca/Bambu Production multi-part with `paint_color`, `model_settings.config`, plates and project colours; Prusa `mmu_segmentation` with a two-volume `Slic3r_PE_model.config`.
    3. The MESH-28 manifest has no 3MF entry (173 STL, 3 PLY). `tests/threemf_corpus.rs` iterates every `format = "3mf"` entry, which is none today. Request for MESH-28: add a few real 3MF files.
    4. Scanner vs pure quick-xml: identical scenes and warnings on 2349 loads (every suite case, in strict and normal mode, with 4 KiB chunks so the seams are exercised).
    5. `io/3mf_read_10m` (`benches/threemf.rs`; 10 025 280 triangles, a 833 MB model part, 219 MB zipped, generated into `CARGO_TARGET_DIR`): first read 2.08 s, criterion [1.975 s, 1.997 s, 2.018 s] (bound 6 s, `AMG_STRICT_TIMING=1`). About 1.4 s of that is the single-threaded inflate. `zip::ArchiveOffset::Known(0)` is used because `Detect` scans the whole file (0.6 s, not cancellable).
    6. Each hostile input fails as expected in about 1-1.5 ms with a 1.1 MB heap peak (dhat, `tests/threemf_hostile.rs`; < 100 MB asserted, < 1 s asserted under `AMG_STRICT_TIMING=1`):
       - zip bomb (1 GiB of spaces, 1 MB zipped) → `LimitExceeded("compression ratio")`;
       - 100-deep XML → `LimitExceeded("XML depth")`;
       - component cycle → `Malformed`;
       - Secure Content keystore → `Encrypted`.
    7. Cancel latency on the same file, cancelling at 5 %, 40 %, 75 % and 90 % of a 2.04 s import: 2.0 / 21.3 / 80.5 / 76.8 ms (bound 100 ms, asserted under `AMG_STRICT_TIMING=1`). The late cases are the scene-assembly and manifold-check phases, which check between parallel steps.
  - **Deviations / notes:**
    - `paint_color` is not core, so strict mode rejects it (the conformance reading). Normal mode reads it.
    - Only PNG thumbnails are kept (`Thumbnail::Png`). A JPEG thumbnail is dropped with a warning, because there is no decoder dependency.
    - `ProbeInfo` is unchanged: `probe` still reports `None` for the declared unit and object count of a 3MF.
    - `Location::Xml` errors found after parsing (index ranges, properties) point at the object's start tag.
    - Files outside the TARGET list, both named by this WP: `testdata/io/` (suite manifest, allow-list, fetch script, `.gitignore`, `slicer/fixtures.toml`) and `scripts/io/make_slicer_fixtures.ps1`.
  - **Left over:**
    - Done-when 2: run `scripts/io/make_slicer_fixtures.ps1` on a machine with the three slicers, paint the three `*-painted.3mf` fixtures and fill in `fixtures.toml`.
    - Real 3MF entries for MESH-28 (Done-when 3 is vacuous today).
    - Fuzz targets `threemf_package`, `threemf_model` and `paint_decode` for IO-16; they can call `threemf::read_with` and `paint::decode_dominant`.

- **2026-11-11 - IO-13 PLY read/write (implementing agent, worktree wp-IO-13-io-ply).** Status `Review`; every Done-when item is met (numbers below, full evidence in `D:/coding/amalgam-handoff/IO-13.md`).
  - **Landed in `crates/amg-io`:** module `ply/{header,read,write}.rs` (public: `amg_io::ply::{read, write, MAX_HEADER_BYTES}`), `import`/`export` dispatch for PLY (shared `finish_import`: unit, `merge_objects`, up axis, extension-mismatch warning), registry `can_import`/`can_export` for PLY, bench `benches/ply.rs`, tests `ply_quirks`, `ply_roundtrip`, `ply_corpus` (+ `ply_common`) and unit tests in `ply/tests.rs`. `obj::{Method, triangulate}` became `pub(crate)` so PLY reuses the OBJ ear clipper.
  - **Reader design:**
    - The header (max 64 KiB, a constant `MAX_HEADER_BYTES`; `ReadLimits` is unchanged) gives the encoding and the elements; `LimitExceeded` when it is longer, `Malformed` with the line for every other header problem. LF and CRLF headers.
    - The body is streamed in 8 MiB chunks by a helper thread. A binary `vertex` element of scalars only is decoded in parallel blocks (ordered merge, so the result does not depend on threads or chunking); faces, lists, ASCII and unknown elements go through one sequential record decoder over whole records in the buffer (unknown scalar-only binary elements are skipped by size).
    - Allocation rule: capacities are `min(count, remaining file bytes / minimum record size)`; a list that claims more bytes than the file has ends the read as a truncation. Header counts above `max_vertices` / `max_triangles` are `LimitExceeded`.
    - Vertex: `x y z` (any scalar type), colours `red green blue [alpha]` (`uchar`, `ushort`, `uint`, or `float` 0-1; also `diffuse_*`) become `vertex_colors`, `s t` / `u v` / `texture_u texture_v` become `corner_uvs`; normals and other properties are dropped. ASCII `float` values are rounded to f32 as the type says.
    - Face: `vertex_indices` / `vertex_index` lists with any integer count/index type; face `red green blue [alpha]` become per-face slots (`#RRGGBB[AA]`, first-use order, at most 65 534); a face `texcoord` list gives per-corner UVs and wins over vertex UVs. Polygons (n >= 4) are ear clipped after all vertices are known (faces may precede vertices), with `PolygonTriangulated`.
    - Behaviour table: no face element / 0 faces -> `PointCloud`; no vertices -> `Empty`; no vertex element or no `x y z` -> `Malformed`; index out of range or negative -> face dropped, `InvalidIndexDropped`; NaN/inf vertex -> faces dropped, `NonFiniteDropped`; faces with < 3 corners -> counted in `UnsupportedContentIgnored`; unknown elements -> `UnsupportedContentIgnored`; truncated body: inside the vertices `Malformed`, later `Truncated { expected, read }` and the whole records read are kept; bytes after the last element `TrailingBytes`.
  - **Writer:** one mesh in world space (several objects are merged), `binary_little_endian` (default) or ASCII, `float` (default) or `double` positions, `uchar` RGBA vertex colours when present, `list uchar int vertex_indices`. ASCII writes the shortest round-trip text (exponent form only for |v| < 1e-5 or >= 1e15). `PrecisionLoss` with the measured worst error when `float` loses more than 1e-6 mm; non-finite or (for `float`) out-of-range coordinates are `InvalidScene`. Validity default `Warn`. Per-face materials and UVs are not written, and a warning says so. Block-parallel formatting, byte-identical for any thread count.
  - **Tests:** the full `amg-io` suite (see the report for the count) passes. 24 quirk tests (BE, ASCII, uchar/ushort/uint counts, six index types, extra elements, uchar/float/ushort colours, face colours, point cloud, truncation, header without `end_header`, 64 KiB limit, polygons, bad indices, NaN, UVs, CRLF, trailing bytes, element order, hostile counts, unit/up axis/sniffing), round trips (double bit-exact binary + ASCII, float <= 1 ulp with `PrecisionLoss`, colours, merge, inch, proptest), chunk/block/thread independence and cancel unit tests.
  - **Oracle (Done-when 4):** `ply-rs-bw` 4.0.1 (dev-only; THIRD_PARTY.md row now In use) agrees bitwise on vertices and faces for the 3 real PLY entries (fetched with `testdata/mesh/fetch.sh`: bunny 69 451, dragon 871 414, armadillo 345 944 faces = manifest) and for 165 STL entries written through our writer (binary float, binary double, ASCII double on every 4th).
  - **Measured** (release bench profile, `AMG_STRICT_TIMING=1`, shared 32 GB machine with other workers building): `io/ply_read_1gb` on a generated 1 020 000 609-byte binary PLY (20 M triangles, 10 M vertices, double xyz + normals, float s/t, RGBA per vertex and face, face quality): 1.84 s on the first warm read (bound 3 s), criterion [2.20 s, 2.25 s, 2.30 s]. A first read with a cold disk cache took 8.8-11.9 s (disk-bound, D: busy), so the strict assertion needs a warm file cache.
  - **Deviations / notes:** no `max_header_bytes` field in `ReadLimits` (constant instead, as allowed in the IO-01 log). The bench input is written by the bench itself (our writer cannot reach 1 GB with 20 M triangles and the properties of a scanner file). The writer does not write face colours or UVs.
  - **Left over:** PLY `tristrips` and `edge` elements are ignored with a warning; writing face colours/UVs; fuzz target `ply` for IO-16 can call `ply::read`.

- **2026-11-11 - IO-03 Done-when 2, OrcaSlicer fixtures (coordinator).** The owner allowed OrcaSlicer only (their installed 2.4.0-alpha, `D:/OrcaSlicer/orca-slicer.exe`). `scripts/io/make_slicer_fixtures.ps1` (a PowerShell `$painted:` parse error fixed) exported `orca-single.3mf` and `orca-three.3mf` (git-LFS, CC0-1.0 inputs); both are listed in `testdata/io/slicer/fixtures.toml` with counts, names and build translations checked against `3D/3dmodel.model` and `Metadata/model_settings.config`, and `threemf_slicer_fixtures` passes with `AMG_REQUIRE_TESTDATA=1`. Orca writes `Application = BambuStudio-02.06.00.51`, so these files also stand for the Bambu Studio structure. Still open for Done-when 2: a painted fixture (needs one GUI step) and PrusaSlicer exports; until then the synthetic Orca/Bambu and Prusa packages in `threemf_quirks` cover painting and `mmu_segmentation`. IO-03 stays `Review` until those land or the owner narrows the item.
- **2026-11-17 - IO-14 import feature and document adapter (implementing agent, worktree wp-IO-14-import-feature).** Status `Review`. Evidence: `D:/coding/amalgam-handoff/IO-14.md`.
  - **Landed in `amg-features::io`** (new module, `link()`):
    - `ImportMeshFeature` (`io.import_mesh` v1): `source`, `unit`, `up_axis`, `placement`, `bodies: Vec<ImportedBodySpec>`, `materials`. `compute` reads body slot `i` from its baked payload (`RecomputeCtx::baked`) and emits `placement · up_axis · T_mm` applied to the per-coordinate exact `scale_to_mm` of the raw mesh (`T_mm` = build transform with scaled translation; equal to `scale · T` because the scale is uniform). An identity transform is skipped, so a unit change alone is an exact per-coordinate scale (bbox x25.4 bit-exact). Helpers `object_mesh`, `object_transform`, `body_mesh`; `ImportSource::from_bytes` (blake3 of the source bytes).
    - Per-face material slots go into `MeshAttrs::tri_properties` as `TriProperty { group: SLOT_PROPERTY_GROUP (1), index: [slot; 3] }`, so mesh ops propagate them; the slot table is `ImportMeshFeature::materials`. The feature reports a health warning when slots are present (bodies made by *other* features lose them on export until S07 `property_groups`).
    - `import_commands(imported, source, &ImportChoices) -> ImportPlan` and `ImportPlan::apply(&mut Document) -> FeatureId`: one `AddFeature` plus the baked raw meshes (one per placed object; objects placed twice share the allocation) plus body names, applied with the new `Document::add_feature_baked` as **one** undo entry labelled "Insert <file>". `raw_options(&ImportOptions)` (unit `Assume(mm)`, Z up) is how the scene must be read; `ImportChoices::from_options(target, opts, report)` turns the dialog options into the feature's unit and up axis.
    - `scene_from_document(design, eval, &ExportSelection, &ExportPrep, ctx)`: one object per selected mesh body, one root per placement (occurrence world transform on the root). An imported body that no later feature changed (positions and faces equal what the feature emits) is exported as its object-space mesh with the import transform on the root, so a re-export reproduces the file's objects and build transforms. Materials: `ExportPrep::filaments` + `body_filament` when given; else the import slot table (object default + per-face slots via `tri_properties`); else the body appearance (S17 name + sRGB colour). Solid bodies give `NeedsTessellation` (IO-09), implicit/form bodies `UnsupportedBody`.
  - **amg-doc (lane E, additive; S01 Interface changes 2026-11-17):** `RecomputeCtx::baked(slot)` and `Document::add_feature_baked(label, add, baked, props)`. S01 request item 3 (baked map in `bodies/`) already existed.
  - **Tests:** `crates/amg-features/tests/io_import.rs` (Done-when 1-5; corpus STL `mesh/real/thingi10k/132062.stl`, `io/slicer/orca-three.3mf`, and an OBJ written from that STL inside the test because the corpus has no OBJ), unit tests in `io/tests.rs`, and `crates/amg-doc/tests/baked_feature.rs` for the amg-doc additions.
  - **Deviations (decide whether to keep):**
    1. *`import_commands` returns an `ImportPlan`, not `Vec<Command>`.* Commands are serialized for the crash journal and cannot carry mesh payloads. The plan holds the `AddFeature` command plus the payloads and names and applies them through `Document::add_feature_baked`, an opaque commit (recovery takes a snapshot, like a DOC-08 bake).
    2. *Raw read contract.* The feature stores file numbers, so the scene must be read with `raw_options`. `import_commands` refuses a scene whose `applied_unit` is not mm (new `ImportPrepError::NotRaw`). It cannot detect a non-Z up axis applied by the reader, so that is documented. New variant `ImportPrepError::Command` for a refused transaction.
    3. *Bodies are per placed object (instance), not per object.* `ImportedBodySpec` has one transform, so a 3MF object placed twice becomes two bodies (sharing the baked allocation in memory; two `bodies/` blobs on disk). `scene_from_document` exports each body as its own object, so shared prototypes are not re-shared on export, and groups (3MF components) are flattened into one root per instance.
    4. *Additive field* `ImportedBodySpec::filament: Option<u8>` (`#[serde(default)]`) keeps the slicer extruder of 3MF objects.
    5. *`path_hint` is part of the cache key.* `Feature` has no hook to leave a field out of the key, and `path_hint` only changes on "Reload" (Phase 2). Leftover for that WP.
    6. *Done-when 4 (approved by the coordinator 2026-11-17).* IO-11 (3MF writer) is not on this base, so `scene_from_document` of the imported 3MF is compared with the original import `Scene` directly (per placed instance: object mesh bit-equal, world transform within 1e-12, default and per-face slots, filament), plus a re-export and re-import through PLY (double) and OBJ (`Roundtrip`) of an imported STL. The 3MF re-export test exists as `reexport_3mf_round_trips` with `#[ignore]`; IO-11 must un-ignore it (added to its Done-when as item 7).
    7. *`ExportRefinement::to_tess` is not implemented* (IO-09 maps it onto S02 `TessQuality`); the enum and the `ExportPrep` fields exist.
    8. *`ImportChoices::as_components` is ignored* (Phase 2, ASM-01).
    9. *Import in direct mode is refused* (`CommandError::WrongMode`).
  - **Left over:** IO-11 un-ignores the 3MF re-export test; IO-09 tessellates solids in `scene_from_document`; S07 `property_groups` gives face slots a table on the mesh; `path_hint` out of the cache key (Phase 2 "Reload").
- **2026-11-22 - IO-11 3MF writer, Generic flavour (implementing agent, worktree wp-IO-11-3mf-writer).** Status `Review`. Done-when 1-4, 6 and 7 are met. Done-when 5 (slicer screenshots) is pending the owner: the fixture is generated, and the steps are in `D:/coding/amalgam-handoff/IO-11.md`.
  - **What landed in `amg-io::threemf`:**
    - `write.rs`: `write(&Scene, Sink, &ExportOptions, &JobCtx)`, dispatched from `amg_io::export`.
      - Package entries in a fixed order: `[Content_Types].xml`, `_rels/.rels`, `3D/3dmodel.model`, and an optional `Metadata/thumbnail.png` with the package thumbnail relationship.
      - Materials: one `<basematerials id="1">` with every scene slot. Each object gets `pid="1" pindex=<default>`. A triangle gets `pid/p1` only where its slot differs from the object default.
      - Groups: one components object per group node, written in post-order. Placed objects become build items.
      - Metadata: `Application = Amalgam-<version>` plus the core names.
      - Thumbnail: `thumb.rs` does an RGBA8 box downscale in premultiplied alpha to `thumbnail_max_px`, then a PNG encode. PNG input is passed through.
      - `CoordPrecision`: `Decimals(d)` uses the OBJ fixed formatter, `Roundtrip` the shortest round-trip form.
      - Determinism: numbers are formatted in blocks of 16 384 items in parallel (`rayon::join` pipelines one block group with the zip write of the previous one), so the output does not depend on the thread count. Zip entries carry the 1980-01-01 timestamp, Unix 0644, Deflate level 1..=9 or Stored.
      - Validity: `check_export` runs for every `ValidityPolicy`. `Require` fails with `InvalidForFormat`; `Warn` and `AllowInvalid` write and add a `NotManifold` warning.
      - Non-finite numbers are refused before anything is written. The write is cancellable.
    - `scripts/io/validate_3mf.py` checks two things. (a) lib3mf reads the file in strict mode, and any warning counts as a failure. (b) Every `.model`, `[Content_Types].xml` and `.rels` part validates with xmlschema against the 3MF Consortium consolidated schema.
      - The schema comes from `--schema-dir` or `AMG_3MF_SCHEMA_DIR`. Without either, it is downloaded once into a per-user cache, and every file is checked against a pinned SHA-256.
      - Versions used: Python 3.12.2, `lib3mf` 2.5.0, `xmlschema` 4.3.2 (with `elementpath` 5.1.4), in the dev venv `D:/coding/amalgam-venv` outside the repo.
      - Schema source: `github.com/3MFConsortium/test_suites` commit `f483d3beee069e7adbac125d1f7baa36b5b3e5bf`, `Consolidated_Schema/Schema/` (`qli_3MF.xsd` plus the OPC xsds, 21 files).
  - **Evidence:**
    1. `generated_scenes_round_trip` (proptest, 50 cases) builds scenes with objects, nested groups, materials, per-face slots, filaments and transforms. On read-back:
       - positions are within 1e-6 with `Decimals(6)` and bit-exact with `Roundtrip`;
       - indices, names, kinds, slots and filament are identical;
       - transforms match within 1e-12;
       - the strict reader accepts every package.
    2. `fixtures_pass_validate_3mf_py` runs the script on 16 written fixtures, and all 16 are OK (lib3mf strict, no warnings, XSD clean). It is skipped unless `AMG_3MF_PYTHON` is set, and it is required when `AMG_REQUIRE_3MF_VALIDATOR=1`. As a negative check, the Orca-written `orca-single.3mf` fails it (Orca's extra attributes are not in the schema). CI wiring is a leftover.
    3. `output_is_byte_identical_across_runs_and_thread_counts`: a 288 k-tri scene, written with Deflate and with Stored, on 1 and 16 rayon threads, twice each, gives the same bytes.
    4. `non_watertight_objects_fail_with_the_counts`: an open box fails with `InvalidForFormat` (1 object, 3 boundary edges). `AllowInvalid` and `Warn` write it with a `NotManifold` warning. `only_model_and_solidsupport_objects_must_be_closed` covers the 3MF kind filter.
    5. *Pending owner.* `slicer_check_fixture` writes `io11-slicer-check.3mf` to `D:/coding/amalgam-handoff/IO-11-fixtures/`:
       - 3 objects: "Red sphere", "Blue cube", and "Two-colour bar" (red with blue end caps);
       - 2 materials: "PLA Red" and "PLA Blue";
       - filaments 1/2/1;
       - known positions on a 256 mm bed.
       It also writes `io11-grouped.3mf`. The manual steps for OrcaSlicer 2.4.x, Bambu Studio 2.8.x, PrusaSlicer 2.9.x and Cura 5.13 are in the handoff report.
    6. `io/3mf_write_10m` (criterion, release; the displaced geodesic sphere at frequency 708, 10 025 280 triangles; default options including the MESH-02 check; 216.6 MB output):
       - first timed write 2.06 s;
       - criterion 1.969 s [1.964 s, 1.975 s];
       - bound 8 s, asserted only under `AMG_STRICT_TIMING=1`.
    7. `crates/amg-features/tests/io_import.rs::reexport_3mf_round_trips` is un-ignored and passes.
    - Gates:
      - `cargo nextest run -p amg-io -p amg-features`: 447 passed, 1 skipped;
      - `cargo clippy -p amg-io -p amg-features --all-targets -- -D warnings`: clean;
      - `cargo fmt --all --check`: clean.
  - **Deviations (decide whether to keep):**
    1. *Filament round trip.* Core 3MF has no extruder field, so the writer records `SceneObject::filament` as object `<metadatagroup><metadata name="amg:filament">` in namespace `urn:amalgam:3mf:2026`. The IO-03 reader now parses object metadata groups and reads that key back. Other object metadata is still ignored. `MaterialSlot::filament` is not written in the Generic flavour.
    2. *Production `p:UUID`s.* The consolidated XSD requires them on build, items, objects and components, so they are written. They are deterministic: a content hash plus a tag and an index, shaped as version-4 UUIDs. The Production extension is declared but not listed in `requiredextensions`, so readers without it still load the file.
    3. *Transforms are always written in round-trip form*, whatever `CoordPrecision` is. The 1e-12 bound in Done-when 1 needs it, and there are only 12 numbers per item.
    4. *Synthetic default material.* An object with per-face slots but no default slot gets an appended base material "Default" (`#808080FF`) as its `pindex`, because 3MF requires an object `pid` when triangles have one.
    5. *`AllowInvalid` still runs the check* (§6) so the warning can name the counts.
    6. *`check_export` kind filter.* For 3MF only `model` and `solidsupport` objects are checked (note §2.3); see Interface changes.
    7. *Skipped content.* `ObjectKind::Other` placements and empty groups are not written, each with a warning. Non-core metadata names are dropped with a warning. A foreign `Application` value is replaced by `Amalgam-<version>`.
    8. *ZIP64* is switched on per entry only when an upper bound on the entry size exceeds 4 GiB, so normal files have no ZIP64 records.
    9. *The package is built in memory* and then handed to the `Sink`, which stays atomic for paths. Peak memory is about the output size plus one block group.
    10. *IO-14 test.* `reexport_3mf_round_trips` now exports with `CoordPrecision::Roundtrip`. It asserts bit-equal positions, and the Orca source file has 9 significant digits, which `Decimals(6)` cannot reproduce.
  - **MESH-23 (amg-ui, not changed):** Checked with `cargo nextest run -p amg-ui --test mesh_workspace --run-ignored all -E test(phase1_script)`: both `phase1_script_on_three_corpus_models` (which now takes the 3MF path instead of the STL fallback) and the still-ignored `phase1_script_on_three_corpus_models_exports_3mf` pass, on 3 of 3 corpus models (132062, 37825, 36371; ThreeMf exports of 7 101, 8 028 and 32 364 bytes, every face kept). The ignore attribute can be removed by the MESH-23 owner.
  - **Left over:**
    - IO-04 and IO-12: the Orca/Bambu and Prusa flavours return `Unsupported`.
    - Mirrored transforms (negative determinant) are written as they are, without flipping the winding.
    - The MESH-23 owner can un-ignore `phase1_script_on_three_corpus_models_exports_3mf`.
    - CI must set `AMG_3MF_PYTHON`, `AMG_3MF_SCHEMA_DIR` and `AMG_REQUIRE_3MF_VALIDATOR=1` (a venv with lib3mf 2.5.0 and xmlschema 4.3.2) so that Done-when 2 runs in CI.
    - Done-when 5 needs the owner's screenshots.

### 2026-11-22 - IO-16 Robustness: fuzzing (implementing agent, worktree wp-IO-16-fuzz)

Status `Review`. Done-when 1, 2, 3 and 5 are met locally. Done-when 4 (3 green nights) is pending CI: the workflow is written and passes actionlint.
  - **What landed:**
    - `fuzz/`: a cargo-fuzz crate (`amg-io-fuzz`) with its own `[workspace]`, so it is outside the main workspace (members `crates/*`). It has `fuzz/Cargo.lock` and the 8 targets `stl`, `obj`, `mtl`, `ply`, `threemf_package`, `threemf_model`, `paint_decode` and `roundtrip_scene`. Each target is a one-line wrapper around `fuzz/src/harness.rs`.
    - Harness oracles:
      - no panic, overflow (built with `-a`), OOM or timeout;
      - every successful import passes `Scene::validate` and has finite positions and instance transforms;
      - a second import per input uses other options: merge, Y-up, inch fallback, plus STL split/soup/face colours, OBJ face groups, and 3MF strict and keep-components;
      - a read with tiny chunks (STL 61 B; OBJ 61 B / 7 B blocks; PLY 7 B / 3 records; 3MF 64 B) gives the same scene and report as the default read;
      - the 3MF scanner agrees with the quick-xml reference path;
      - `paint_decode`: the state stays in range, and `encode_state` round-trips;
      - `roundtrip_scene`: export to 3MF with `Decimals(6)` and with `Roundtrip`, then import, compared as in IO-11 Done-when 1 (positions 1e-6 / bit-exact, indices, names, kinds, filaments, resolved slots, transforms 1e-12).
    - The `roundtrip_scene` generator reads its own byte choices (no `arbitrary` in the harness). It makes 1-4 objects of every written kind (open or closed meshes, 3-32 vertices, up to 40 faces, about 3 % degenerate). It also makes 0-4 slots, per-face slots, filaments 1-255, groups 3 levels deep, rotations, uniform, non-uniform and mirror scales, any UTF-8 names, Title and Designer.
    - The oracle models the documented IO-11 behaviour:
      - characters XML 1.0 cannot carry are dropped;
      - empty metadata is not written;
      - an object with a face slot but no default gets the synthetic "Default" slot (IO-11 deviation 4).
    - `crates/amg-io/tests/fuzz_replay.rs` compiles the harness by path (it uses only normal `amg-io` dependencies) and replays every file in `testdata/io/fuzz/<target>/` and `fuzz/seeds/<target>/` under stable nextest. It checks that every directory is a known target, and it skips un-fetched LFS pointers unless `AMG_REQUIRE_TESTDATA=1`. It also covers the stub package, generated round-trip inputs and the unit-overflow rule.
    - Seeds: `fuzz/seeds/` (41 files, 14 kB) are written by `fuzz/make_seeds.py`. They have no format extensions and `-text -filter`, so the LFS rules do not apply. `fuzz/run.sh` also passes `testdata/io/heads`, `testdata/io/slicer` and the fetched Consortium suites by path.
    - `.github/workflows/fuzz.yml`: nightly at 02:17 UTC plus `workflow_dispatch`, ubuntu-24.04, an 8-target matrix with `fail-fast: false`.
      - Pinned nightly `nightly-2026-11-21` and cargo-fuzz 0.13.2; actions pinned to the ci.yml SHAs.
      - `fuzz/run.sh <target> 300`: ASan, `-rss_limit_mb=2048 -timeout=2`.
      - The working corpus is cached between nights. On failure, the findings are `tmin`-minimised and uploaded.
      - `ci.yml` is unchanged; its Windows test job already runs the replay test.
    - `THIRD_PARTY.md`: the libfuzzer-sys / arbitrary / cargo-fuzz row moves from Planned to In use (fuzz only).
  - **Bugs found and fixed.** Each has a minimised artifact in `testdata/io/fuzz/` (listed in its README) and, where useful, a unit test:
    1. `stl/endfacet-substring`: the ASCII chunk cutter split after any `endfacet` substring (`xendfacet`, solid names), so the result depended on the chunk size. `stl::ascii::is_cut` now accepts only whole tokens outside `solid`/`endsolid` name lines (unit test `cuts_are_whole_tokens_outside_solid_names`). The original fuzzer input was lost (Windows note in deviation 2); the file is hand-made, and a model of the old cutter confirms that it splits it.
    2. `threemf_package/percent-utf8`: `xml::percent_decode` panicked on `%` followed by a multi-byte character (a `str` slice inside a char), and it also took `%+1` as an escape. Hex digits are now read from the bytes (hand-made zip; unit cases in `xml.rs`).
    3. `ply/nan-vertex`: faces on NaN/inf vertices were dropped, but the vertices stayed in `positions`. PLY now drops them and remaps the indices, vertex colours and vertex UVs. Single-object OBJ had the same leak (`obj/inf-vertex`, found by reading the code); it now keeps only the vertices in use when any is non-finite.
    4. `roundtrip_scene/control-char-metadata`: the 3MF writer checked for an empty metadata value before dropping XML-invalid characters, so a value of only control characters became `<metadata name="Title"></metadata>` and was read back as `""`. The check is now made after escaping.
    5. `threemf_model/late-xmlns`: the fast scanner reported a bad value (`y="h"`) before it had seen the whole start tag. A later `xmlns="…"` makes the element foreign, which the reference path skips, so the result depended on the chunking. Value errors now wait until the element is known to be plain (vertices and triangles; new cases in the scanner's differential tests).
    6. `ply/inch-overflow`: a finite double near `f64::MAX`, imported as inches (or cm/m/ft), became infinite in `Scene::rescale`, after the readers' NaN/inf filter. `import` now refuses such a scene with `IoError::InvalidScene` ("coordinates exceed the number range after converting … to mm"). The check only runs for non-mm units. Test `unit_conversion_overflow_is_refused`.
    7. `ply/empty-element-count`: an ASCII element without properties and a declared count of 90 M (zero-byte records, so the allocation rule of note §9.1 bounds nothing) was walked record by record, taking over 15 s per read. Property-less elements are now skipped at once (raw 239-byte fuzzer input).
  - **Evidence:**
    1. Local runs, Windows, `--sanitizer none -a`, `-rss_limit_mb=2048 -timeout=2`, one in-process fuzzer at a time; exec counts:

       | Target | Execs | Time | Result |
       |---|---|---|---|
       | `paint_decode` | 10 000 000 | 141 s | clean |
       | `mtl` | 10 000 000 | 211 s | clean |
       | `stl` | 866 731 | 1 h | clean |
       | `obj` | 1 142 046 | 1 h | clean |
       | `ply` | 8 566 015 | 1 h | clean |
       | `threemf_model` | 959 515 | 1 h | clean |
       | `threemf_package` | 1 598 684 | 1 h | clean |
       | `roundtrip_scene` | 718 748 | 1 h | clean |

       Peak RSS was 32-72 MB, and the slowest unit took < 1 s. Builds:
       - `paint_decode`, `mtl` and `stl` used the build with fixes 1-2. Their code paths are untouched by fixes 3-7, apart from the mm-only no-op check of fix 6.
       - `obj`, `threemf_model`, `threemf_package` and `roundtrip_scene` used the build with fixes 1-5. Fix 6 only adds an error after a non-mm rescale, and fix 7 only touches property-less PLY elements.
       - `ply` used the final build (fixes 1-7). Its earlier final-code run had found fix 7 after 4.79 M execs.
       Two earlier runs (`obj` after 1.05 M execs, `ply` after 11 k) stopped on `-timeout=2` while the shared machine was at 88 % CPU from other workers. Both inputs run in 1-5 ms each (20 runs in 24 ms), and whole-process timings of the same input varied from 5 ms to 6.2 s. These are host stalls, not slow inputs; the inputs are kept outside the repo, and both targets were re-run cleanly.
    2. `roundtrip_scene` ran 718 748 generated scenes clean for 1 h, plus 48 generated inputs and the seeds in the replay test (`roundtrip_scene_on_generated_inputs`).
    3. `fuzz_replay` (stable 1.97.1, nextest, Windows): `fuzz_artifacts_replay` replays all 8 artifacts and `fuzz_seeds_replay` all 41 seeds.
    4. *Pending CI*: `.github/workflows/fuzz.yml` passes actionlint 1.7.7 (shellcheck was not installed, so the `run:` scripts were not shell-linted). Three consecutive green nights need the workflow on `main`.
    5. Seven bugs, seven fixes, eight artifacts (OBJ shares fix 3).
    - Gates:
      - `cargo nextest run -p amg-io`: 275 passed;
      - `cargo clippy -p amg-io --all-targets -- -D warnings`: clean;
      - `cargo +1.97.1 clippy --manifest-path fuzz/Cargo.toml --all-targets -- -D warnings`: clean;
      - `cargo fmt --all --check` and `rustfmt --check` of the fuzz crate: clean.
      - Workspace clippy is left to the coordinator, as instructed.
  - **Deviations (decide whether to keep):**
    1. *No ASan locally* (approved by the coordinator 2026-11-22). The MSVC ASan runtime (`clang_rt.asan_dynamic_runtime_thunk-x86_64.lib`, from the VS "C++ AddressSanitizer" component) is not installed, so the local campaigns ran with `--sanitizer none`. Debug assertions and overflow checks stayed on, and `amg-io` has no `unsafe`. CI on Linux keeps ASan.
    2. *Windows-only shims in `fuzz/src/lib.rs`* that make sanitizer-free libFuzzer work on MSVC:
       - (a) `global_asm!` start/stop markers for the `.SCOV$C*` / `.SCOVP$*` sections. On MSVC only the ASan runtime defines them, and Rust statics would be renamed by the coverage pass.
       - (b) `run()` catches a panic and executes `ud2`. On Windows `process::abort` is `__fastfail`, which libFuzzer cannot see, so the first screening runs wrote no crash files.
       Both are `cfg(windows)`; Linux uses the stock libfuzzer-sys path.
    3. *`run.sh` runs one in-process fuzzer, without `-jobs=1`.* That flag forks a worker that logs to `fuzz-0.log`; the memory is the same.
    4. *Hidden `Tuning` / `read_tuned` for STL, OBJ and PLY* are now `#[doc(hidden)] pub`, the pattern of `threemf::read_with` (Interface changes).
    5. *Overflow after a unit conversion is an error, not a drop.* The values are finite in the file, and dropping them silently would change the model. `InvalidScene` is reused so that no new error variant is needed.
    6. *`roundtrip_scene` does not use the strict reader*, because its meshes may be open. IO-11 already checks the strict reader on closed scenes.
  - **Left over:**
    - Done-when 4 needs three green nights after merge. If the pinned nightly stops building, bump `FUZZ_TOOLCHAIN` in `fuzz.yml`.
    - Fetching the Consortium suites in the fuzz job (for seeds) would need `fetch-3mf-suites.ps1` ported to bash. The job uses the committed seeds and the slicer fixtures today.
    - The 6 s host stalls above mean that Windows local fuzzing on a loaded machine needs `-timeout` > 2 to avoid false alarms. CI on Linux is unaffected.
    - Not found by fuzzing, but possible: 3MF components that nest huge (finite) transforms can still overflow when composed in `Scene::instances`.

### 2026-11-23 - IO-04 Orca/Bambu 3MF flavour (implementing agent, worktree wp-IO-04-orca-3mf)
- **Landed** (`amg-io`, `threemf/write.rs` + new `threemf/write/orca.rs`; Generic output byte-identical, all IO-11 tests unchanged except the one below):
  - `SlicerFlavor::Orca` is written. A slot's filament is `MaterialSlot::filament`, else its index + 1; an object's is `SceneObject::filament`, else its default slot's, else 1.
  - One single-colour `m:colorgroup` per filament `1..=N` (group id = filament number, unused filaments get `#808080FF`); every assigned object gets `pid=<its filament's group> pindex=0`; mesh resources start at id N+1.
  - Faces whose filament differs from the object's get `pid`/`p1=0` plus `paint_color="…"` (`paint::encode_state`, whole-triangle only). The Generic `amg:filament` metadata is not written.
  - `Metadata/model_settings.config` (+ `Default Extension="config"` in `[Content_Types].xml`): `<object id>` per build-item resource (object id = resource id) with `name` and `extruder`; one `<part id=<mesh resource id> subtype=…>` per leaf mesh with `name` and `extruder`; one `<plate>` per `Scene::plates` entry (`plater_id`, `plater_name`, `model_instance` with `object_id`/`instance_id`). Entry order: content types, rels, model, `model_settings.config`, thumbnail.
  - Prusa still returns `Unsupported` (IO-12).
- **Done-when 1:** `paint_states_match_const_filaments_and_round_trip`: states 0-32 equal the `CONST_FILAMENTS` of OrcaSlicer `Model.cpp` (fetched 2026-11-23, 33 entries) and round-trip through `decode_dominant`. Pass.
- **Done-when 2:** `orca_cli_reads_the_five_scenes` (1 filament, 2 filaments per object, 3 and 4 filaments per face, 2 plates with a modifier). The exe comes from `AMG_ORCA_SLICER` or `PATH`; skipped with a message otherwise (`AMG_REQUIRE_ORCA=1` makes it required). Run here with OrcaSlicer 2.4.0-alpha (`D:/OrcaSlicer/orca-slicer.exe`): all five pass, 3.8 s. `--info` lists one block per object and `number_of_parts` equals the normal parts (a modifier part gives 0); the `--export-3mf` re-export has the expected `extruder` per object and its `paint_color` histogram equals the painted-face histogram (4-filament part: `8` x3, `0C` x3, `1C` x3). The 2-plate scene re-exports as one plate (the CLI arranges), so per-plate membership is **not** verified by the CLI.
- **Done-when 3:** pending owner (OrcaSlicer 2.4.x / Bambu Studio 2.8.x GUI). Fixtures: `AMG_IO04_FIXTURE_DIR=<dir> cargo nextest run -p amg-io --test threemf_orca write_fixtures`; steps are in the handoff report `D:/coding/amalgam-handoff/IO-04.md`.
- **Done-when 4:** `stripped_output_passes_the_strict_reader` and `stripped_output_passes_validate_3mf_py` (the five scenes with `paint_color` and `model_settings.config` removed): lib3mf strict + XSD, 5 of 5 OK with `AMG_3MF_PYTHON=D:/coding/amalgam-venv/Scripts/python.exe`.
- **Orca-honoured keys probe:** recorded in the note §3.1.1 (source of `bbs_3mf.cpp` plus the 2.4.0-alpha CLI).
- **Deviations / notes:**
  1. `threemf_write.rs::flavours_other_than_generic_are_not_yet_written` used `Orca` as its unsupported example; it now uses `Prusa` (one word), because Orca is supported.
  2. Two filaments with the same colour make Orca number them as one extruder when `model_settings.config` is absent (it dedupes colours). With the config present the explicit `extruder` wins, so this only matters if the config is removed.
  3. Filaments above 33 are clamped to 33 with an `UnsupportedContentIgnored` warning (largest paint state).
  4. Objects with `write_materials = false` get names and plates but no `extruder`, colour groups or paint.
- **Left over:** GUI checks (Done-when 3); per-plate placement in the GUI (build-item translations are written as they are in the scene, no plate offset); Orca 2.4.x release (tested alpha); the `project_settings.config` filament colours are not written, so Orca shows its default filament colours.


### 2026-11-23 - IO-15 `amg-ui::io` import/export UI (implementing agent, worktree wp-IO-15-io-ui)
Status `Review`. Evidence: `D:/coding/amalgam-handoff/IO-15.md`.
- **Landed (`amg-ui::io`, `io/{import,export,prefs}.rs`):**
  - File ▸ Import ▸ Insert Mesh… (`io.insert_mesh`) and File ▸ Export ▸ Export… (`io.export`).
  - Drag and drop of any non-`.amg` file onto the window opens the import dialog.
  - Import dialog: format, unit dropdown (from file / µm…ft), live size in mm and in, suggested unit, up axis, merge or separate, reader warnings, build-volume fit (first print setup of the design, else a default 256 mm bed), progress and Cancel.
  - Export dialog: format, selection (all visible / selected), unit, 3MF flavour (Generic, Orca), per-format options, validity report with "Repair first" and "Export anyway", progress and Cancel.
  - Remembered per-format choices in `io-prefs.json`.
  - All reading, hashing, merging, scene preparation and writing run on `amg-jobs` jobs.
- **Done-when 1-4:** each has a test in `crates/amg-ui/tests/io_dialogs.rs`. Number 2 on a 1 GB STL (21.5 M triangles): import 4.6 s, UI frame max 1.45 ms (p50 0.26 ms, 0 over 16 ms), Cancel 19 ms, under `AMG_STRICT_TIMING=1`. The test is `#[ignore]`d; the run command is in the test docs.
- **Done-when 5:** automated variant (drop STL → analyse → repair → export 3MF Orca flavour → `orca-slicer --info` reads one part with the same size) passes on 3 of 3 corpus models. The Orca GUI steps are the owner's check (handoff report).
- **Deviations:**
  1. Merge is done in the insert job with `Scene::flatten`, not by re-reading with `merge_objects`.
  2. "Repair first" adds `mesh.repair` features to the document (one undo entry), waits for the recompute and exports again. It does not repair a hidden copy.
  3. The window is the drop target (egui gives no drop position). No hover overlay.
  4. The default bed size is only editable in `io-prefs.json` (`bed_mm`), not in the dialog.
  5. No 3MF thumbnail (no viewport capture yet). PrusaSlicer flavour is shown disabled (IO-12). Solid bodies still give the IO-09 error toast.
  6. Prefs store is process-wide (commands are plain functions); tests use `set_prefs_path`.
- **Left over:** Orca GUI check; IO-09 solids; an in-dialog bed field; hover overlay.

### 2026-11-25 - IO-09 Tessellated export quality (implementing agent, worktree wp-IO-09-export-quality)

Status `Review`. Done-when 1-3 are met. Done-when 4 is met on ordinary parts; 2 kernel-bound cases are recorded (coordinator, 2026-11-25). Evidence: `D:/coding/amalgam-handoff/IO-09.md`.
- **Landed (`amg-features::io`):**
  - `ExportRefinement` (default Medium) with `surface_deviation_mm`, `normal_deviation_rad` and `to_tess` (absolute deflections, `relative: false`, no `min_size`).
  - `scene_from_document` tessellates solid bodies in component space (`TessMesh::to_indexed_parts`), one object per body, placements on the roots; names and materials as for mesh bodies. `per_body_refinement` overrides `refinement`.
  - `scene_from_document_with_report` also returns a `DeviationReport`: per solid body the preset, the triangle count, the estimated surface deviation and normal angle, and whether the mesh was cached.
  - `TessCache` (`tessellate.rs`): LRU by bytes, keyed by (shape identity, `TessQuality`); `ExportPrep::cache`, default a process-wide 512 MiB cache. Several bodies of one quality mesh through `tessellate_many`; a single one with face-parallel `tessellate`.
- **Landed (`amg-ui::io`):** a Refinement row (Low / Medium / High / Custom with both deviations) in the export dialog when a solid body exists, remembered per format; "Repair first" only offers mesh bodies. Fixed an IO-15 bug: after a failed export job the dialog stayed on its progress window for good; it now returns to the form.
- **Done-when 1** (`measured_deviation_of_golden_solids_is_within_the_preset`): 11 golden solids (the 8 closed `testdata/brep` fixtures without `plate_with_holes`, plus a perforated plate, a blind hole and a Steinmetz solid) at Low / Medium / High, symmetric `amg_testkit::hausdorff` (100 k samples) against a Custom 0.0005 mm / 2° reference. All 33 are within the preset. Largest per preset: Low 0.0882 mm (≤ 0.1, torus), Medium 0.0225 mm (≤ 0.025, torus), High 0.0049 mm (≤ 0.005, torus). Goldens `tests/golden/io/tess_medium_*.toml`.
- **Done-when 2** (`every_closed_solid_passes_check_export_and_3mf_validation`): 14 closed solids (the 11, `plate_with_holes` and the two 1 000-face wheels) at three presets: 42 exports with 0 boundary and 0 non-manifold edges, valid under `check_export`, written with `ValidityPolicy::Require`, strict read-back, and `validate_3mf.py` (lib3mf 2.5.0 strict + XSD) OK on all of them.
- **Done-when 3** (`a_second_export_of_an_unchanged_body_does_not_tessellate`): counters show no kernel call on a repeat, also after an unrelated feature and recompute; an edited body, another quality and a cleared cache mesh again.
- **Done-when 4** (release, 3MF Medium, cold cache, end to end; machine shared with another worker). OCCT is the kernel call alone; "adapter" is `scene_from_document` minus that call, timed separately, so it is within run-to-run noise (it can come out negative); medians of 7 runs (plate: 3):

  | Part | Triangles | OCCT tessellation | Adapter | Check + 3MF write | Total |
  |---|---|---|---|---|---|
  | 1 000-face star wheel (planar) | 3 988 | 191.1 ms | +0.3 ms | 9.7 ms | 200.6 ms |
  | 988 faces, 38 filleted boxes | 64 904 | 127.8 ms | +0.2 ms | 46.7 ms | 174.6 ms |
  | 1 000-face scalloped wheel (499 cylinders) | 29 936 | 403.8 ms | noise (-2.8 ms) | 17.2 ms | 423.1 ms |
  | `plate_with_holes` (1 030 faces) | 204 812 | 9 598.8 ms | noise (-28 ms) | 47.6 ms | 9 618.3 ms |

  Criterion (`benches/io_tessellate.rs`): `budget/io-3mf-1000-medium` 197.7 ms [195.7, 200.0]; `-scalloped` 443.9 ms [427.3, 469.4]; `io-3mf/cached` 5.95 ms. The 300 ms bound is asserted under `AMG_STRICT_TIMING=1` for the star wheel (214.5 ms) and the filleted boxes (202.1 ms) only. The last two are bound by OCCT's mesher on large planar faces with many curved or hole boundaries: `plate_with_holes` is S02 BREP-18; the scalloped wheel (about 380 ms in `BRepMesh_IncrementalMesh`) is a tessellation-speed leftover for lane A (S02 Interface changes, 2026-11-25).
- **Deviations / notes:**
  1. *OCCT does not always hold the linear deflection* (a sphere at High strayed 0.010 mm against 0.005). The adapter therefore re-tessellates with a tighter quality, up to 3 times, while its estimate is above the request. In the corpus only the sphere at High needs it (2 kernel calls; 32 598 triangles instead of 14 054; 0.0044 mm measured).
  2. *The deviation report is an estimate* from the per-face vertex normals (circular-arc sagitta per edge, quadratic patch per triangle; singular points skipped). On the corpus it is within 4 % of the measured value wherever that is above 0. It is not a bound for a surface that oscillates inside one triangle. The normal deviation is reported, not enforced.
  3. *"Body key" is the identity of the immutable B-rep shape* (`Shape::ptr_eq`), not the recompute `CacheKey`, which `amg-doc` does not expose per body. The recompute engine keeps the shape of an unchanged feature, so repeats hit; a reloaded document starts cold. The shared cache keeps shapes alive up to its byte limit.
  4. *New errors:* `ImportPrepError::Tessellation { body, source }` (a build without `occt` says the kernel is not available, with the hint) and `NoFaces(body)`. `NeedsTessellation(n)` now counts selected solids without a refinement; solids without a selected placement are ignored.
  5. Open surface bodies export as `model` objects, so the 3MF gate reports them.
- **Left over:** per-body presets and the deviation report in the dialog (the API takes both; the dialog sets one preset for all solids and does not show the report); Fusion's max edge length and aspect ratio (S02 request); BREP-18 and the scalloped-wheel tessellation time (lane A).

### 2026-11-26 - IO-06 STEP import/export (implementing agent, worktree io06-step)
Status `Review`. Done-when 1 and 4 are met; Done-when 2 is met on every part at kernel tolerance and within a tolerance-derived bound on tolerance-heavy third-party parts (see deviation 1); Done-when 3 has its test but the owner's Fusion files are not on this machine (skipped). Evidence: `D:/coding/amalgam-handoff/IO-06.md`.
- **Landed (`amg-io::brep`, cargo feature `brep`; new feature `occt` = `brep` + `amg-brep/occt` for the tests):**
  - `BrepScene`, `BrepObject`, `BrepNode`, `BrepContent` as in the Interfaces, `StepSchema` (re-export of `amg_brep::StepSchema`), `scene_from_foreign` / `foreign_from_scene`, `import_step` / `export_step` with the Interfaces signatures.
  - `import_step_with(path, &BrepImportOptions, &JobCtx) -> BrepImport { scene, report, health }`; `BrepImportOptions { heal, check, read_colors, read_names }` (all on by default).
  - Health report: `HealthReport { shapes: Vec<ShapeHealth>, notes }`, per part `fixes` (from the kernel's `Healed { fixes }` warning), `heal_error`, `valid` and `problems` (BRepCheck after healing), solid and face counts; `fixed()`, `failed()`, `all_valid()`. Failures also become `IoWarning::ShapeInvalid`, BREP-13's read notes `IoWarning::KernelNote`.
  - Healing is done here, not by BREP-13's `ImportOpts::heal`: the file is read with `heal: false`, then each prototype goes through `BrepKernel::heal` (default `HealOpts`) with the face colours carried through the history, like BREP-13 does. A part that needed no fix keeps its shape as read. That is what lets the report tell fixed from untouched parts.
  - Mapping: one object per `ForeignModel::prototypes` entry (shared parts stay shared), plus one per part node without a prototype index; assemblies become groups; XCAF linear RGBA ↔ sRGB `Rgba8` (every byte round-trips); a node colour equal to its part's is not repeated; blank names (`''`) become `None`. Units: geometry is mm; the declared unit goes to `ImportReport::declared_unit`; exports are always mm.
  - `export_step` validates the scene, writes to a temporary file next to the target and renames it (atomic; on error the target is untouched).
  - Progress and cancel: BREP-13's read takes 0–80 % (parse, transfer), healing and the check the rest, with a checkpoint per part.
- **Landed (`amg-features::io`):**
  - `ImportBrepFeature` (`io.import_brep` v1): `source`, `placement`, `bodies: Vec<ImportedBodySpec>` (transform in mm, `material` indexes the colour table), plus additive `colors: Vec<Rgba8>` and `face_colors: Vec<BrepFaceColors>` (serde default). `compute` places each baked shape by `placement · transform` (the identity keeps the baked handle).
  - `import_brep_commands(BrepImport, ImportSource, &ImportChoices) -> BrepImportPlan`; `BrepImportPlan::apply(doc, target) -> BrepImportOutcome { features, components, occurrences }`, one undo entry. With `ImportChoices::as_components` and a file that has an assembly node: one component per assembly node, one component per (part, instance colour) with one `ImportBrepFeature` and its body, one occurrence per instance (`NewComponent`, then `AddOccurrence` for repeats; an instance name that differs from the part name becomes the occurrence name). Otherwise one feature in the target with one body per instance (world transform from the file root, instance name, effective colour).
  - `brep_scene_from_document(design, eval, &ExportSelection) -> BrepScene`: components become groups; an occurrence whose component holds exactly one solid body and no occurrences becomes a part instance, so all occurrences of a part component share one STEP part; colours stored by an import come back (face colours only while the face count is unchanged).
  - `amg-features` now enables `amg-io/brep` (amg-brep was already a dependency, so the default build still works without OCCT).
- **Fetch-only NIST data:** `scripts/io/fetch_nist_step.sh` downloads `NIST-PMI-STEP-Files.zip` (pinned SHA-256) into `$AMG_TESTDATA_DIR/io/step/nist-mbe-pmi/` (16 AP242 + 12 AP203 geometry-only files; 28 files listed with SHA-256 in `testdata/external.toml`). NIST states the files "can be used without any restrictions"; they are not committed, like BREP-13's external data. The NIST MTC assembly download has no STEP files (NX/SolidWorks only), so assemblies are covered by the BREP-13 fixtures `bolt_pattern` and `nested_assembly`.
- **Done-when 1** (`nist_mbe_pmi_models_import_with_tree_names_and_colours`, `fixtures_import_with_tree_names_and_colours`): NIST files were available. 27 B-rep files import (the 28th, `nist_ftc_08_asme1_ap242-e1-tg`, is tessellated geometry, not B-rep, and is excluded) with the tree, names, colours (sRGB of XCAF's values), part sharing and face colours equal to BREP-13's `ForeignModel` of the same file; every part passes BRepCheck after healing (healing fixed 1–2 parts in 17 files); all 10 BREP-13 fixtures too (bolt pattern: 2 parts, 5 instances, one with its own colour; inch block: declared unit inch). Import 0.01–2.9 s per NIST file.
- **Done-when 2** (`fixtures_round_trip_through_ap242`, `nist_mbe_pmi_models_round_trip_through_ap242`, `built_scene_round_trips_with_instance_colours`): import → export → import keeps the tree, names, colours, face colours, sharing (a bijection), solid and face counts. The 10 fixtures (AP242; `bolt_pattern` and `coloured_box_ap214` also AP214 and AP203) are all at kernel tolerance and agree to 1e-9 relative volume and 1e-6 mm bbox. NIST: 58 parts, of which 34 at kernel tolerance agree to 2.5e-13 relative volume; 24 carry edge/vertex tolerances above 1e-6 mm (up to 0.0096 mm) and differ by up to 6.2e-6 relative, within `area · tolerance` (deviation 1); largest bbox difference 1.0e-7 mm. Volumes use the adaptive integration (`Shape::volume_adaptive(1e-12)`): the plain fixed-order quadrature differs by ~1e-7 between a part and its re-read even where the geometry is the same.
- **Done-when 3** (`fusion_exports_round_trip`, `external_models_round_trip_through_the_document`): same checks over `$AMG_TESTDATA_DIR/fusion/`; skipped, the folder does not exist on this machine (QUESTIONS #4).
- **Done-when 4** (`large_step_import_reports_progress_and_cancels`, `large_step_import_completes_with_monotone_progress`): the 55.8 MB file of BREP-13 (13 × the 1030-face plate) imports in a job in 131.8 s (test profile, heal and check included) with 24 553 monotone progress samples (1 892 parse, 8 504 transfer, 13 350 heal/check) and 13 valid parts. Cancel latency under `AMG_STRICT_TIMING=1`: parse 5.8 ms, transfer 11.4 ms, heal/check 79.8 ms (bound 500 ms).
- **Through the document** (`crates/amg-features/tests/io_step.rs`): `bolt_pattern` → 4 components, 6 occurrences, 3 features; `nested_assembly` → 5 components, 7 occurrences, 2 features; undo removes all of it in one step, redo restores it; document → `brep_scene_from_document` → AP242 → import equals the original import (fixtures and all 27 NIST files); files without assemblies become bodies of one feature; flattening an assembly keeps world placements and colours; save → load restores the baked shapes; the feature serde round-trips.
- **Deviations (decide whether to keep):**
  1. *Done-when 2 volume bound on tolerance-heavy parts.* STEP stores no per-edge or per-vertex tolerance, so OCCT rebuilds tolerances and pcurves on read; a part whose B-rep carries tolerances above 1e-6 mm moves within that tolerance (one NIST part: 2.6e-7 relative, 12 mm³ of 4.7e7 mm³ over 0.0096 mm tolerances; healing is not the cause, a raw re-read gives the same). Those parts are held to `area · max_tolerance` and the bbox to the tolerance; parts at kernel tolerance keep 1e-9 / 1e-6 mm. The tests count both kinds.
  2. *OCCT names every product.* A node or part without a name is written as `Product <n>` by OCCT's STEP writer (an explicit empty name does not help), so an unnamed node comes back with that generated name. The round-trip tests accept exactly that pattern where the original had no name (9 cases in the NIST files). Requested from S02 (Interface changes).
  3. *Instance colours unshare parts in the document.* The document has no per-occurrence appearance, so with components an instance with its own colour gets its own part component (same shape handle). The file-level scene keeps the instance colour on the node. Assembly-node colours are not kept in the document.
  4. *Colours live in the feature* (`colors`, `face_colors`) until MAT-02 appearance overrides exist.
  5. *`ImportChoices::unit` / `up_axis` are ignored for STEP* (declared unit, geometry already mm); `as_components` is honoured.
  6. *`BrepNode::color`* is additive to the Interfaces block (instance colours).
  7. *`import_iges` / `export_iges` are not here* (IO-07).
  8. *No UI registration.* The IO-15 import dialog reads mesh formats through `amg_io::import` and filters `GeometryKind::Mesh`; STEP needs a different job and plan, which is more than a one-line hook. Left for an `amg-ui::io` follow-up.
- **Left over:** IO-07 (IGES on the same path); STEP in the `amg-ui::io` import/export dialogs; owner's Fusion files for Done-when 3; S02 request for unnamed products; MAT-02 appearance overrides instead of the feature colour table; `ImportSource::path_hint` in the cache key (as IO-14).

### 2026-11-26 - Owner: IO-06 Done-when 2 tolerance bound accepted
- 24 NIST MBE parts with edge tolerances up to 0.0096 mm change volume by up to 6.2e-6 relative after an AP242 write and read (OCCT rebuilds tolerances on read; no healing involved). The owner accepted the IO-06 rule: parts whose tolerances are above kernel precision are held to an area x max-edge-tolerance bound; all other files keep 1e-9 relative / 1e-6 mm. IO-06 is Done; Done-when 3 still runs once the owner's Fusion files are in `$AMG_TESTDATA_DIR/fusion/`.

### 2026-11-29 - IO-08 2D export (implementing agent, worktree io-08)

Status `Review`.

- **Landed:** `amg_io::drawing` with `Layer`, `Drawing2d`, `DxfVersion`, `write_dxf`, `write_svg`, `sketch_drawing` and, with feature `brep`, `face_drawing`. Dependency `dxf` 0.6.2 and dev-dependency `usvg` 0.48.1, both already in the lock file through `amg-sketch` (no crate added; `cargo deny check` passes, default and `--all-features`).
- **Decisions where §10 and the Interfaces were silent:**
  - Curves in a `Drawing2d` are always **mm**; `unit` is the unit a DXF file is written in and declares in `$INSUNITS`. SVG is always mm, as §10 says, whatever `unit` is.
  - `sketch_drawing` writes layers `sketch` and `construction` (empty ones left out). Points are not exported. A curve entity that cannot be evaluated is an error, not skipped.
  - `face_drawing(kernel, shape, face)` writes layers `outline` and `holes` from `Shape::face_wires` + BREP-17 `project_edges`, in the face plane's `(u, v)` with `x × y` = the outward normal (surface origin and `x` axis). Only analytic `Surface::Plane` faces: a planar B-spline face (possible in imported STEP) is refused.
  - **R12 has no `$INSUNITS`** in the DXF definition and the `dxf` crate omits it; the writer adds it to the R12 header all the same, so that SK-11 and other readers that know it keep the scale. Not checked in AutoCAD.
  - R12 polylines and SVG polylines (rational splines, conics, degree > 3) are flattened to 5e-4 mm. SVG arcs are split at the x and y extremes into pieces of at most a quarter turn.
  - Errors are `IoError::InvalidScene` (no new variant); its fixed wording ("scene is inconsistent", "re-import the file") fits drawings poorly.
  - DXF bytes are deterministic: the crate's wall-clock dates and random GUIDs are zeroed. The two local-time header dates may still differ between time zones.
- **Done-when evidence** (details in the handoff report): 1. `tests/drawing.rs`: 10 sketches, mm and inch; R2000 entities equal within 1e-9 mm, R12 polylines at most 4.98e-4 mm from the curves. 2. `usvg` path bbox within 6.8e-7 mm (its coordinates are `f32`, so the test sketches stay within ±12 mm), y negated and larger y higher on the canvas. 3. `tests/drawing_face.rs` (`--features occt`): faces with two holes (circles, a tilted plane, slot, B-spline, ellipses) give 3 closed loops in DXF R2000, R12 and SVG. 4. `$INSUNITS` 4 (mm) and 1 (inch) in both versions. Golden `tests/golden/io/drawing_sketch.svg`. `cargo nextest run -p amg-io`: 299 pass; with `--features occt`: 320 pass.
- **Left over:** no UI export menu or `amg-cli export` wiring (the WP row does not ask for it); `registry()` already listed DXF/SVG as writable while `amg_io::export` (mesh scenes) still answers `Unsupported` for them. No check in AutoCAD, LibreCAD or Inkscape. SVG import (SK-11) of an export shifts the geometry by the `viewBox` origin. The `deny.toml` comment on RUSTSEC-2026-0543 still says "DXF import" only; `chrono` now also serves DXF export.

### 2026-12-01 - IO-10 Canvas (implementing agent, worktree io-10)

Status `Review`. Evidence: `D:/coding/amalgam-handoff/IO-10.md`.

- **Landed:**
  - `amg_io::raster` (new module): `RasterFormat` (PNG / JPEG sniff), `decode_raster(bytes, &RasterLimits, &JobCtx) -> Raster` (8-bit RGBA, row 0 at the top, JPEG EXIF orientation applied, pixel limit checked from the header, default 256 MP), the file's stated resolution (`pHYs`, JFIF density; `stated_dpi`), `downscale` (display copy), `RasterError` with `Diagnostic`. Dependency `image` 0.25.10 with only `png` + `jpeg`.
  - `amg_features::io::canvas`: `Canvas` = the `io.canvas` v1 record (name, visible, plane + optional `EntityRef` reference, `CanvasImage { blob, format, width, height, file_name }`, placement `center` / `angle` / `mm_per_px` / `flip_h` / `flip_v`, `opacity`, `display_through`, `calibration: Option<Calibration { a, b, distance }>`); pixel ↔ plane ↔ world maps, `corners`, `distance_mm`, `calibrate` (keeps the first point fixed), `validate`, `to_record` / `from_record` (+ `canvas_migrate`), `add_command` / `command` / `delete_command`, `canvases`, `next_name`, `blob_ref` (content-addressed `ext/io.canvas/<blake3>.<ext>`), `mm_per_px_for`.
  - `amg-ui::io::{canvas, canvas_tool}`: Insert ▸ Canvas… (`io.canvas`, SOLID ▸ INSERT and File ▸ Import): file dialog → read + decode + display copy (≤ 4096 px) + GPU upload in one job; dialog with image (Select image…), plane (XY / XZ / YZ, or Pick plane: origin / construction plane or planar solid face), name, X / Y, angle, width (height follows), flip H / V, opacity slider (default 50 %), Display through; live preview; OK = one undo step. Calibrate Canvas (`io.canvas_calibrate`; browser row menu): click the canvas (skipped when named or the only one), two points on the picture (rubber band with the live distance), the distance field (expressions, pre-filled with the current distance), OK = one undo step. `CanvasLayer` decodes each picture once per document on a job and draws the visible canvases as RND-07 image planes; a "Canvases" browser folder with eye, rename, double click = edit, Edit Canvas / Calibrate / Delete.
- **Done-when evidence** (`crates/amg-ui/tests/io_canvas.rs`, 8 kittests; unit tests in `amg_io::raster` (8), `amg_features::io::canvas` (9), `amg_ui::io::canvas` (2)):
  1. `a_png_on_the_xy_plane_shows_at_its_stated_size`: a 400 × 200 px PNG at 254 dpi inserts as 40.000000 × 20.000000 mm, centred on the origin of XY; the scene draws one image plane with corners (±20, ±10, 0) within 1e-3 mm; without a resolution 96 dpi is assumed (96 × 48 px → 25.4 × 12.7 mm), on the XZ plane chosen in the dialog. `two_point_calibration_to_50_mm_measures_50_mm_within_0_1_percent`: two marks 280 px apart (74.083 mm before), clicked in the viewport, distance 50 mm: the marks measure 50.000001469 mm on the calibrated canvas (relative error 2.9e-8; limit 1e-3). `gpu_canvas_picture_goes_to_the_render_scene` (WARP / GPU): the picture is a `RenderScene` image and the view list gets the image plane; deleting the canvas frees it.
  2. `opacity_and_calibration_undo_redo_and_survive_save_and_load`: opacity 0.5 → 0.3 (Edit Canvas) and the calibration are one undo step each, undo and redo restore the exact records; Save → Close → Open gives the identical record, the picture bytes in the `.amg` (`ext/io.canvas/…png`) equal the file, and the picture is decoded and drawn again at opacity 0.3.
  3. `a_20_mp_jpeg_decodes_in_a_job_without_long_frames`: 5472 × 3648 JPEG (1.39 MB): read + decode + display copy + upload in 454 ms over 154 UI frames, frame p50 0.45 ms, max 2.77 ms, 0 over 16 ms (`AMG_STRICT_TIMING=1`, test binary alone; debug build). Under parallel test load one run had a 23 ms frame before the frames were counted from the job start; the bound is asserted only under `AMG_STRICT_TIMING=1`, like IO-15.
- **Deviations / decisions:**
  - Decoding lives in `amg-io` (`raster`), not `amg-features`: format code stays in the pure crate; `amg-features` only maps `RasterFormat` → `CanvasFormat`.
  - The placement is stored as centre / angle / uniform scale / flips in the plane, not as a matrix (it is a 2D similarity; a matrix could shear). Calibration is uniform (Fusion's 2-point calibration is too).
  - Initial size: the file's stated resolution, else 96 dpi; centred on the plane origin.
  - **Display through** is stored and editable but not rendered differently: RND-07 `image_plane` has no `DepthMode` (request to S10 under Interface changes).
  - A canvas on a planar face keeps the face's plane from when it was placed; origin and construction planes are followed every frame.
  - The picture is stored once per content (blake3 path), so undo / redo never rewrites it; the open document keeps every payload it saw (so undo of a delete works), and a save writes only the listed ones.
  - The app could not save or recover designs with extension-record blobs before (no blob store in the document tab; recovery snapshots used `SaveOptions::default()`). Fixed additively in `amg-ui` (lane D framework) and `amg-doc` recovery (lane E): see Interface changes and S01 / S11.
- **Left over:**
  - Lane D: connect `sketch.canvas` (UI-18 placeholder) to `io.canvas`; it stays disabled because `sketch_advanced.rs` asserts the placeholder (recipe in S11 Interface changes 2026-12-01).
  - S10: a depth mode for image planes (Display through); canvas picking in the GPU pick pass (the canvas is picked through the browser and the calibrate tool's own ray test).
  - Following a planar face that moves; non-uniform scale; on-canvas move / rotate manipulators (Fusion's canvas gizmo); owner check of the dialogs in `cargo app`.

### 2026-12-02 - IO-20 Topological naming for imported B-rep bodies (implementing agent, worktree io-20)
Status `Review`. All four Done-when items are met with tests. Evidence: `D:/coding/amalgam-handoff/IO-20.md`.
- **Landed (`amg-features::io`):** `ImportBrepFeature::compute` names every body (`import_naming`): `BodyNaming::for_import(feature, &shape)` (naming note §4.6, face `i` = `Gen { feature, Imported#i }`, edges and vertices `Bound` by their faces), computed on the placed shape (a rigid placement keeps every sub-shape index). A body that cannot be named still imports, unnamed, with a warning. `Feature::output_revision()` returns the new `IMPORT_BREP_OUTPUT_REVISION` (1). STEP is the only B-rep import path into a document today (IGES, IO-07, will go through the same feature); `io.import_mesh` is unchanged (meshes are not B-rep).
- **Landed (`amg-doc`, lane E, additive; S01 Interface changes 2026-12-02):** defaulted `Feature::output_revision(&self) -> u32` (0), hashed into the cache key only when non-zero. Needed for Done-when 3: a document saved with its geometry cache (DOC-14; the UI saves it unless "Save compact") would otherwise reopen with the cached unnamed import under an unchanged key, so the imported faces stayed unpickable until the import was edited. With revision 1 those entries miss once and the import computes with names. Nothing stored changes: `io.import_brep` stays v1 with the same fields, `ENGINE_SALT` and every other key are unchanged.
- **Removed the IMP-15 test-only naming feature** (`NameFaces`, `test.imp15_name_faces` in `amg-features/tests/implicit_lattice.rs`; S08 Interface changes 2026-12-02): `lattice_open_faces_and_solid_regions_on_a_step_part` picks the open face and the solid-region face straight on the `io.import_brep` body.
- **Done-when 1** (`io_step_naming.rs::dw1_...`): on `filleted_box`, `box_ap242`, `bolt_pattern` (3 part components), `two_roots`, `cylinder_ap203`, `nested_assembly` and `plate_with_holes` (1030 faces, 3084 edges, 2056 vertices), `topo_ref_at` gives a reference with a fingerprint for every face, edge and vertex (names unique per body and kind; 54 ms for the 6170 references of the plate), and every reference resolves `Exact`, without warning, to the same index: as imported, after save / load with the cache (served from it) and compact (recomputed), and after a recompute that moves the part (rotation 90° about Z plus a translation; the face centroid moves with it to 1e-6 mm).
- **Done-when 2** (`dw2_*`, end to end through the document): Fillet 2 mm on a 30 mm edge of the imported `box_ap242` (7 faces, volume 5974.2478 = 6000 − (1 − π/4)·4·30, 1e-9 relative), still `Exact` and the same volume after moving the part and after save / load; Shell 1 mm removing the top face of the imported box (1824.0 mm³) and an end face of the imported `cylinder_ap203` (389.5575 mm³ = V − π·4²·11); Sketch on the top face of the imported box plus a 5 mm Join boss (6080 mm³), which follows the face when the part moves 15 mm along its normal. Volumetric Lattice open face / solid region on `filleted_box.step`: `implicit_lattice.rs` on the real import path (19 750 samples within one cell of the open face, 8 412 empty; 75 276 in the solid region, all solid).
- **Done-when 3** (`amg-doc/tests/output_revision.rs`, `io_step_naming.rs::dw3_...`): an older build's saved cache is served to that build (nothing computed) and recomputed by the newer one, whose body is then named; saved again, the named output is served from the cache. Revision 0 hashes nothing. The stored `io.import_brep` data is v1 with exactly `source`, `placement`, `bodies` (+ `colors` / `face_colors` when present) and round-trips; a compact document reopens with the import named (6 / 12 / 8 names on the box).
- **Done-when 4** (`dw4_...`): `plate_with_holes.step` (4.07 MB, 1030 faces, the largest corpus STEP file), best of 3 imports (read + heal + plan + apply + first recompute, test profile): 11.2 s with naming, of which naming 3.0 ms: +0.03 %. External NIST files (reported, not gated): `nist_ftc_09` (6.1 MB, 163 faces) 721 ms, naming 1.2 ms (+0.17 %); `nist_stc_09` 703 ms, naming 0.7 ms (+0.10 %). Naming runs inside the import feature's recompute job (progress and cancel as before); at these times it adds no visible wait.
- **Deviations (decide whether to keep):**
  1. *Shared-face edges and vertices are named by index.* An edge or vertex whose `Bound` group has more than one member (`count > 1`: the poles and pole edges of a sphere, two edges between the same two faces) is named `Gen { feature, ImportedEdge#i }` / `ImportedVertex#i` instead. The resolver tells the members of such a group apart only by fingerprint, so after the part was moved a reference to one resolved `Ambiguous` (measured: `two_roots`, sphere edge 1 vs 2). The imported shape is frozen, so the index is as stable as a face index. Affected: 6 entities of `two_roots`, 4 of `nested_assembly`, none of the box, filleted box, cylinder, bolt pattern or plate. Every other edge and vertex keeps the §4.6 `Bound` name.
  2. *Shell on `filleted_box.step` is not tested:* OCCT cannot shell the fully filleted box at all ("shell failed on 20 sub-shape(s)" with only the top face removed, the same on the shape read straight from the file; with the tangent chain every face is removed). A kernel limit (lane A), not naming; the cylinder covers a curved wall.
- **Left over:** (lane E) the same fingerprint-only tie-break makes references to `Bound` group members (`count > 1`) of *modelled* bodies ambiguous after a rigid move of the body; a resolver rule preferring the name-equal member when all candidates moved alike would fix it generally. (lane A) shell of fully filleted parts. Direct-mode baked bodies (`seed_direct`) still carry no naming (DOC-08). STEP in the `amg-ui::io` import dialog is still the IO-06 leftover, so the picks are exercised through feature tests, not the UI.

### 2026-12-02 - IO-21 STEP in the `amg-ui::io` import / export UI (implementing agent, worktree io-21)
Status `Review`. All four Done-when items are met with kittests (`crates/amg-ui/tests/io_step.rs`). Evidence: `D:/coding/amalgam-handoff/IO-21.md`.
- **Landed (`amg-ui::io`):**
  - `brep_import` module: `BrepImportDialog` ("Insert STEP"). The file is read once on a job (`import_step_with`: parse, transfer, healing, check; then the source hash and a `BrepSummary` of counts and size), with the shared busy spinner, a progress bar, OCCT's progress messages and Cancel in the dialog (and the jobs panel / status bar). The plan shows the file, format and size, `<n> bodies · <n> parts · <n> assemblies · <n> faces`, the declared unit (read-only: STEP units always apply, §8) with the size in mm and inches, the structure choice (*Components (keep the assembly tree)* / *Bodies in <active component> (one feature)*, offered when the file has assemblies, remembered per format), the product tree (collapsible assemblies, part instances with instance and part names, colour swatches, face counts; 200 rows per group at most), "Healing fixed <n> parts" and the reader warnings (invalid parts included). OK builds the plan on a job (`import_brep_commands`) and applies it as one undo entry ("Insert <file>").
  - File ▸ Import ▸ **Import…** (`io.import`, new icon `io-import`, also in SOLID ▸ INSERT): one Open dialog for every importable format (filters: all supported, CAD (STEP), mesh, each format); a mesh file goes to the unchanged Insert Mesh dialog, a STEP file to `BrepImportDialog` (`ImportPicker`, `open_import`).
  - Drag and drop: `brep_format(path)` routes `.step/.stp/.iges/.igs`, and a file whose extension names no format by sniffing its first 4 KiB; every other file (mesh extensions always) takes the IO-15 path unchanged.
  - Export dialog: STEP in the format list (shown disabled, "needs the geometry kernel", in a build without OCCT), the selection choice as for meshes (all visible / selected bodies), the protocol (AP242 default, AP214, AP203; `StepSchemaPref`, remembered in `ExportPref::step_schema`, `serde(default)`), unit fixed to mm, no refinement row; OK needs a solid body in the selection. The job runs `brep_scene_from_document` and `export_step` (progress, Cancel).
  - IGES: routed to the same dialog; until IO-07 the read ends in `IoError::Unsupported` ("IGES import is not available: this format cannot be read yet; save the part as STEP instead"). IO-07 adds one match arm in `brep_import::read_brep` and flips `can_import`.
- **Landed (`amg-io`, additive):** `FormatInfo::can_import` / `can_export` are true for STEP when feature `brep` is on (`registry_follows_the_brep_feature` checks it; IGES stays false until IO-07). `amg-ui` enables `amg-io/brep` explicitly (it was on through `amg-features` already).
- **Done-when 1** (`dw1_drop_assembly_shows_the_tree_and_inserts_components_in_one_undo`, `dw1_bodies_choice_is_one_feature_and_an_imported_edge_is_filleted_from_the_ui`, `dw1_inch_file_shows_its_unit_and_size`): dropping `bolt_pattern.step` opens the plan with 5 bodies, 2 parts, 1 assembly, 18 faces, size 50 × 50 × 20 mm, the tree `bolt_pattern` ▸ `base`, `bolt_1..4 · part bolt`, read once (changing the choice re-reads nothing). OK with Components is **one undo entry** holding 3 `io.import_brep` features (base, bolt, the bolt with its own colour; IO-06 deviation 3), the components and 6 occurrences; one undo removes all of it. With *Bodies* it is exactly one `io.import_brep` feature with 5 bodies. Faces of the inserted parts are picked in the view as named `Topo` references, also through the occurrences. Fillet from the UI: Fillet ▸ click the base's top front edge ▸ type 2 mm ▸ OK adds `solid.fillet` on a named edge of the imported body; volume 12457.0796327 mm³ = 12500 − (1 − π/4)·4·50 (1e-9 relative). `inch_block.step` shows "Unit: Inches (in) (from the file, converted to mm)", 25.4 × 50.8 × 76.2 mm and 1 × 2 × 3 in.
- **Done-when 2** (`dw2_largest_corpus_step_keeps_frames_short_and_cancels`, `plate_with_holes.step`, 4.07 MB, 1030 faces; `AMG_STRICT_TIMING=1`, test binary alone): drop → plan 10.9 s, OK → inserted, recomputed and drawn 5.6 s; over the whole import 5 468 UI frames, p50 0.41 ms, **p95 0.67 ms**, max 24.8 ms, 0 over 33 ms; 3 442 monotone progress samples; the spinner is drawn while reading. **Cancel** while reading: dialog and job gone 6.0 ms after the click, no toast, nothing inserted.
- **Done-when 3** (`dw3_export_selected_body_to_step_round_trips`, `dw3_export_design_with_components_to_step_in_ap214`): exporting the selected imported `filleted_box` body (26 faces) next to another body writes one part; re-read volume 5949.8347934987 → 5949.8347934985 mm³ (3.3e-14 relative). The whole `bolt_pattern` design (components) in AP214 re-reads as an assembly with 5 instances named `base`, `bolt_1..4`, total volume within 1e-6, the AP214 header, and the protocol is remembered.
- **Done-when 4** (`dw4_meshes_keep_the_mesh_dialog`, `dw4_import_command_routes_by_format`): a dropped STL opens the Insert Mesh dialog (no STEP dialog), inserts `io.import_mesh` as before; Import… routes STL to the mesh dialog and `.stp` to the STEP dialog; Insert Mesh keeps its mesh-only filter. All IO-15 tests (`io_dialogs.rs`) pass unchanged, with and without `occt`.
- **Deviations (decide whether to keep):**
  1. *"Merge/separate" is "Components / Bodies" for STEP.* A B-rep file has no merge into one body; the choice is whether the assembly tree becomes components (default, as Fusion opens a STEP assembly) or every instance becomes a body of one feature in the active component. It is stored in `ImportPref::merge` (true = bodies) so `io-prefs.json` keeps its format. With Components, OK inserts one `io.import_brep` per part component in one undo entry; "one feature" holds for *Bodies* and for files without assemblies.
  2. *The unit is shown, not chosen.* STEP declares its unit and the geometry arrives in mm (§8, IO-06 deviation 5); the dialog states the unit and the size in mm and inches. No up-axis choice either (STEP is Z-up in practice; the placement can be moved after the import).
  3. *A new command, Import…, rather than STEP in Insert Mesh.* Insert Mesh keeps its mesh-only Open filter and label; Import… takes every format and hands meshes to the same dialog.
  4. *The plan is applied on the UI thread* (`BrepImportPlan::apply`, as the mesh path). Measured inside the frame statistics above (the largest frame of the whole plate import is 24.8 ms).
  5. *A file with an unknown extension is sniffed on the UI thread* (4 KiB read at drop / pick, once).
- **Left over:** IGES once IO-07 lands (one match arm, `can_import`); File ▸ Open of a STEP file as a new design (the owner may want it; Import… inserts into the active design); the owner's GUI check of the dialog; per-occurrence colours (MAT-02).

### 2026-12-02 - IO-07 IGES import / export, bodies only (implementing agent, worktree io-07)
Status `Review`. Both Done-when items are met with tests. An IGES file can be dropped into the app and exported from the Export dialog, like STEP. Evidence: `D:/coding/amalgam-handoff/IO-07.md`.
- **Landed (`amg-io::brep`):**
  - `import_iges` / `export_iges` with the Interfaces signatures, plus `import_iges_with(path, &BrepImportOptions, &JobCtx) -> BrepImport`.
  - IGES shares the IO-06 path: the file is read without healing, then each part is healed and checked, giving the `HealthReport` (fixes, heal errors, BRepCheck problems). Failures also become `IoWarning::ShapeInvalid` warnings.
  - The import runs as a job: progress (read to 80 %, then heal and check) and cancel. The global-section unit is `declared_unit`; the geometry is mm.
  - IGES has no assemblies, so every root is a body. `export_iges` writes IGES 5.3 MSBO solids in mm and is atomic (temp file + rename).
  - New `BrepScene::flattened()`: one root per placed instance, with the instance name and the nearest colour. `export_iges` uses it for a scene with assemblies: OCCT's IGES writer turns an XCAF assembly into one compound entity, which reads back as one body holding every part.
  - `Format::Iges.info().can_import` / `can_export` are true with feature `brep`. The sniff rule is unchanged; all 5 public samples and every exported file sniff as IGES.
- **Landed (`amg-ui::io`, the hook IO-21 left):**
  - Import: the IGES arm in `brep_import::read_brep`. The dialog is titled "Insert IGES" (`IGES_IMPORT_TITLE`, spinner label `IGES_IMPORT_BUSY`). The Open filters list `.iges/.igs`, under "CAD files (STEP, IGES)".
  - IGES files take the IO-21 plan: bodies, unit, size, health. There is no structure choice, because there are no assemblies. OK inserts one `io.import_brep` feature (IO-20 names its faces).
  - Export dialog: IGES follows STEP in the format list (disabled with "needs the geometry kernel" without OCCT). The form shows the unit (mm) and what is written; there is no refinement row. OK needs a solid body. The job runs `brep_scene_from_document` + `export_iges`, with progress and Cancel.
- **Test data:** `testdata/io/iges/` holds 5 public IGES files (6.4 MB, git-LFS through the folder's own `.gitattributes`, byte-exact with SHA-256), with licence texts and a README; `THIRD_PARTY.md` has a row for them.
  - OCCT `bearing.iges`, `hammer.iges` (LGPL-2.1 + OCCT exception).
  - TiGL `D150WithGuides_wing.igs`, `D150WithGuides_fuselage.igs` (Apache-2.0).
  - pythonocc-core `example_45_faces.iges` (LGPL-3.0).
  - Files with an unclear licence were left out (pythonocc-core's `sunglasses_lens.igs`, pythonocc-demos, FreeCAD-library).
- **Done-when 1** (`amg-io/tests/iges_exchange.rs::public_iges_samples_import_with_healthy_bodies`, `brep13_iges_fixtures_import_with_names_and_colours`):
  - All 5 samples import, and every body passes BRepCheck after healing (0 failures; the failure path is asserted to be listed in the health report and the warnings). The scene equals BREP-13's `ForeignModel`, and there are no assemblies.

    | Sample | Size | Bodies | Faces | Healing | Read time |
    |---|---|---|---|---|---|
    | `bearing.iges` | 1.28 MB | 1 | 213 | 319 fixes | 0.27 s |
    | `hammer.iges` | 1.04 MB | 1 | 45 | 15 fixes | 0.13 s |
    | `example_45_faces.iges` | 0.29 MB | 45 | 45 | fixed 22 bodies, 106 fixes | 0.08 s |
    | `D150WithGuides_wing.igs` | 85 KB | 1 | 8 | none | 0.01 s |
    | `D150WithGuides_fuselage.igs` | 3.66 MB | 1 | 238 | none | 0.32 s |

  - The three BREP-13 fixtures are solids with their names, and the colour of `coloured_cylinder`.
- **Done-when 2** (`golden_solids_round_trip_through_iges`, golden `tests/golden/io/iges_round_trip.toml`):
  - The 10 golden solids are IO-09's set: 8 closed S02 `testdata/brep` solids plus the blind hole and the Steinmetz solid. Export → import keeps the volume within **4.7e-11 relative** at worst (Steinmetz). The cone is 2.3e-13; the other 8 are ≤ 2.8e-15 or bit-equal.
  - Solid and face counts and names are unchanged, and the bbox is within 1e-3 mm.
  - The `bolt_pattern` assembly becomes 5 bodies, with the same volume and 18 faces (`assemblies_flatten_into_placed_bodies`).
- **Progress, cancel** (`iges_import_reports_progress_and_cancels`, on the 3.66 MB fuselage):
  - The job takes 0.35 s, with 145 monotone samples.
  - Cancel while reading returns `Cancelled` 1.4 ms later; while healing, 2.8 ms later.
- **UI kittests** (`amg-ui/tests/io_step.rs`, 12/12 with `testing,occt`):
  - `io07_iges_drop_inserts_named_bodies`: `filleted_box_iges.igs` takes 67 ms from drop to plan. OK is one undo entry with one `io.import_brep` feature; a top-face click gives a named `Topo` reference, and undo removes the import. `example_45_faces.iges` inserts 45 bodies in 0.23 s, the wing 1 body in 0.12 s.
  - `io07_iges_import_cancels`: on the fuselage the spinner is shown, and Cancel leaves no dialog and no job 5.0 ms after the click.
  - `io07_export_selected_body_to_iges_round_trips`: Export ▸ IGES of the selected imported filleted box (54 ms) re-reads with 1.3e-12 relative volume and 26 faces, and the file drops back in.
  - `iges_drop_opens_the_iges_dialog` replaces IO-21's placeholder `iges_drop_says_it_cannot_be_read_yet`. It passes with and without `occt`; without the kernel the read ends in the geometry-kernel error toast.
- **Gates:** `amg-io` 336/336 with `occt` (307/307 without); `amg-brep --features occt` 580/580; `amg-ui` `io_step` 12/12 with `occt` (`io_step` + `io_dialogs` 19 passed without); fmt and clippy (workspace, and the crates with `testing,occt`) clean.
- **Deviations (decide whether to keep):**
  1. *The public samples are surface models.* None of the 5 has a closed solid entity: OCCT reads trimmed or B-spline faces, as one shell-like body or 45 single faces. "Bodies passing BRepCheck" is met on those bodies. Volumes apply only to Done-when 2's solids.
  2. *IGES export flattens assemblies in `amg-io`* (`BrepScene::flattened`), not in BREP-13. `amg_brep::io::write_iges` says assemblies are "flattened into their placed parts", but OCCT writes an XCAF assembly as one compound entity, which reads back as one body. Recorded for S02 below; `amg-brep` is not changed.
  3. *IO-21 placeholder tests changed:* `registry_follows_the_brep_feature` now expects IGES import/export with `brep`, `filters_list_step_with_the_brep_feature` expects `.igs/.iges`, and the IGES drop test was replaced. The other IO-21 tests are unchanged.
- **Left over:**
  - (S02) Fix the `write_iges` doc, or flatten there.
  - IGES layers and levels are not read (`SetLayerMode(false)` in BREP-13).
  - Surface bodies from IGES cannot be stitched into solids in the app yet (Fusion's Stitch).

### 2026-12-06 - IO-18 3MF Beam Lattice (implementing agent, worktree io-18)
Status `Review` (the Export dialog gained a checkbox: the owner's look is pending). All three Done-when items are met with tests. Evidence: `D:/coding/amalgam-handoff/IO-18.md`.
- **Landed (`amg-io`):**
  - Module `lattice` (re-exported at the root): `BeamLattice { nodes, beams, ball_mode, ball_radius, balls, min_length }`, `LatticeBeam` (radii and cap per end), `LatticeBall`, `BeamCap`, `BallMode`; `validate`, `rescale`, `to_mesh` (closed capsule shells: a frustum per beam with flat / hemisphere ends, a UV sphere per node that has a sphere cap or a ball; beams shorter than `min_length` skipped; parallel blocks in a fixed order, so deterministic; triangle limit and cancel). amg-io does not depend on amg-implicit.
  - `SceneObject::beams: Option<Arc<BeamLattice>>` next to the mesh (a lattice-only object has an empty mesh). `Scene::{world_aabb, rescale, validate}` include lattices; `Scene::mesh_beams` turns them into triangles with `IoWarning::BeamsMeshed { objects, beams, balls }`.
  - **3MF reader** (`threemf/model/beams.rs`): `<b:beamlattice>` with `beams`, `beamsets` (`ref`, `b2:ballref`) and `b2:balls`; the Beam Lattice and balls namespaces are supported required extensions. Strict mode checks every MUST that suite 7 tests (object type, minlength / radius, cap and clipping modes, clipping / representation mesh references: defined before, not itself, a mesh without a lattice; lattice / beam / ball `pid` needs an object `pid`, property indices in range, `v1 ≠ v2`, `r2` needs `r1`, ball mode needs `ballradius`, balls only at beam ends, ≥ 1 ball). Index ranges (vertices, beamset refs, ballrefs) fail in both modes; normal mode drops other invalid beams with a warning. A mesh with a lattice may have no triangles; the core manifold checks skip lattice objects. Nodes are the vertices the beams and balls use, in vertex order, scaled to mm. `ThreeMfReadOptions::beams_as_mesh` (default **true**, `serde(default)`) meshes the lattices after reading with the `BeamsMeshed` warning; `false` keeps `SceneObject::beams`.
  - **3MF writer:** a lattice of a `model` / `solidsupport` object becomes `<b:beamlattice>` in its mesh: nodes follow the mesh vertices, no `<triangles>` for a lattice-only mesh, `radius` = the first beam's first radius, `r1` / `r2` only where they differ (never `r2` without `r1`), `cap="sphere"` with per-end caps where different, balls as `b2:ballmode` / `b2:ballradius` / `<b2:ball>` (radius only where it differs). Radii, `minlength` and ball radii are written in shortest round-trip form; nodes with the coordinate precision. `xmlns:b` plus `requiredextensions="b"` (and `b2` when there are balls) only when a lattice is written: other files are byte-identical, and the UUID seed folds lattices in only when present. Lattices of support / surface objects are dropped with a warning (3MF allows them only on model and solidsupport).
  - Other formats: `export()` meshes beams first (`BEAM_MESH_SEGMENTS` = 12) and reports `BeamsMeshed`; `check_export` skips lattice-only objects (beams have no manifold rules).
- **Landed (`amg-features::io`):** `ExportPrep::lattice_beams` (default false) and `beam_lattice_of` / `is_beam_lattice`: an implicit body whose graph root is a `LatticeKind::Beams` lattice (alone, or `InBody` without skin and solid regions: the IMP-09 conformal struts) is exported as an empty mesh plus its beams (nodes through the lattice frame, sphere caps, graph `ball_radius` → ball mode `all`). Every other implicit body is meshed as before (IMP-13).
- **Landed (`amg-ui::io`):** Export dialog, 3MF: checkbox "Strut lattices as beams" (tooltip: most slicers do not read beams), shown only when the document has such a body; remembered in `ExportPref::lattice_beams` (`serde(default)`); the job passes it to `ExportPrep` for 3MF only. The job, progress and cancel are unchanged. Kittest `export_offers_strut_lattices_as_beams_for_3mf`.
- **Test data:** suite 7 (`suite7_beam`, 124 cases, 31 MB) added to `testdata/io/fetch-3mf-suites.ps1` and `3mf-suites.sha256` (`-Verify`: 1491 files).
- **Done-when 1** (`amg-io/tests/threemf_beam_lattice.rs::suite7_positive_cases_load_and_negative_cases_fail`): **91 / 91 `P_*` load in strict mode** (each with beams or triangles), **33 / 33 `N_*` fail** with a specific `IoError`; no allow-list entry. Also: every positive case loads in normal mode with its lattices meshed and the `BeamsMeshed` count equal to the beams read (`suite7_lattices_become_capsule_meshes_with_a_warning`), and the parallel scanner equals the quick-xml path on all 124 cases in both modes (`suite7_scanner_matches_pure_quick_xml`).
- **Done-when 2** (`a_10k_beam_lattice_round_trips_counts_and_radii_exactly`, `lattice_files_pass_validate_3mf_py`): a 15 × 15 × 16 grid with **10 095 beams** (tapered radii that are not short decimals, all three cap modes, 5 balls), next to a cube with its own 54-beam lattice. Written (390 KB, 11.8 ms; 88 ms with round-trip coordinates) and read back strict (52–58 ms): node and beam counts equal, **every radius bit-identical**, caps and balls equal, nodes within 1e-6 mm (exact with round-trip coordinates). `scripts/io/validate_3mf.py` (lib3mf 2.5.0 strict + consolidated XSD @ f483d3be): OK.
- **Done-when 3** (`amg-features/tests/io_lattice_export.rs::conformal_tube_struts_export_as_beams_and_round_trip_exactly`): the IMP-09 tube (r 20–30 mm, 100 mm, cubic struts, 24 cells around, `BeamGraph::from_conformal`) in a real `Document`, exported through `scene_from_document` with `lattice_beams`: **960 nodes, 1560 beams**, 21 KB, written in 2.9 ms; lib3mf + XSD OK; read back strict with the same node count, beam count, bit-identical radii and (round-trip coordinates) bit-identical nodes. S08's IMP-09 leftover (1) is closed.
- **Busy feedback:** reading and writing run in the existing import / export jobs; lattice parsing, meshing and writing checkpoint for cancel and report progress (`mesh_beams` on a sub-range of the read job). Measured: 10 k beams write 12 ms, read 58 ms; the tube 3 ms / 5 ms; the suite-7 normal-mode read with meshing of all 91 files 0.27 s in total.
- **Deviations (decide whether to keep):**
  1. *Meshing on read is the default.* The app has no lattice body type for imports yet (IMP-11 would make it an implicit body), so imported beams become capsule triangles with a warning; the round-trip tests read with `beams_as_mesh = false`.
  2. *Clipping and representation meshes are not applied on read* (warning "beam lattice clipping meshes (the beams are not clipped)"); a representation mesh is ignored. Per-beam and per-ball properties (`pid`, `p1`, `p2`, `p`) are validated but not mapped to material slots.
  3. *Written `minlength`* is the lattice's `min_length` (default 1e-4 mm), capped at half the shortest beam: lib3mf refuses beams shorter than `minlength`, which the extension says consumers ignore.
  4. *Shape of tapered joints:* `BeamGraph` beams are round cones (convex hull of the end balls); the 3MF sphere cap is frustum ∪ end spheres. They are identical for equal radii and slightly thinner at strongly tapered ends. `InBody` clipping is not written: the conformal beams already end on the body surface, so their sphere caps reach at most one radius beyond it (no clipping mesh is written).
  5. *Only explicit beam graphs export as beams.* Periodic strut lattices (`LatticeKind::Strut`) and TPMS stay meshes; `BeamGraph::from_periodic` could turn constant-thickness periodic struts into beams later.
  6. *One existing test changed:* `threemf_quirks::hostile_and_degenerate_inputs` used the Beam Lattice namespace as its example of an unsupported required extension; it now uses the Slice namespace. All other existing tests and goldens pass unchanged.
- **Left over (follow-ups, not to be lost; candidates for new WPs when they are scheduled):**
  1. *Read into implicit bodies:* once IMP-11 exists, a read beam lattice becomes a `BeamGraph` in an implicit body (exact, editable) instead of a capsule mesh (see Interface changes 2026-11-08).
  2. *Clipping meshes on read:* apply `clippingmode` / `clippingmesh` (today the beams are kept unclipped, with a warning).
  3. *Beam / ball properties to material slots:* map `pid` / `p1` / `p2` / `p` to `face_materials` of the meshed capsules (today validated only).
  4. *Periodic struts as beams:* export constant-thickness periodic strut lattices (`LatticeKind::Strut`) as beams through `BeamGraph::from_periodic` (today meshed).
  5. Write a clipping mesh for `InBody` lattices (caps reach at most one radius past the body).
  6. The owner's look at the Export dialog checkbox (row stays `Review`).

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S17 (materials).** S17 asked for IO-03 → MAT-06. IO-03 is now the format-level 3MF
  reader, so the dependency was put on the document adapter instead: IO-14 now depends on MAT-06
  (applied in the WP table). Use `Appearance::to_3mf` / `from_3mf` (`displaycolor` `#RRGGBBAA`
  sRGB, `pbmetallic`, `translucent`) and `LibrarySet::match_name` for `base/@name` on import;
  per-face multi-material comes from MAT-02 overrides (IO-19).
- **From S10 (rendering).** IO-10 now depends on RND-07 (`image_plane`); applied. 3MF thumbnails
  in IO-15 use `Renderer::capture` (RND-09) when available.
- **From S16 (AM).** S16's `Model3mf` / `write_3mf` / `write_stl` sketch maps onto `Scene` +
  `amg_io::export` (`extruder` → `SceneObject::filament`; `tri_extruder` → `face_materials` with
  `MaterialSlot::filament`; `BuildItem3mf.plate` → `Scene::plates`; `SlicerFlavor::Core` is
  `Generic`; `Sink::Path`/`Memory` replaces `W: Write + Seek`; transformed STL output is a `Scene`
  with placements and `StlWriteOptions { merge }`). AM-06 now depends on IO-11 + IO-04.
- **From S02 (B-rep kernel).** `amg-io` converts `TessMesh` → `IndexedMesh` itself (it can't see
  `amg-features`); S12 maps `ForeignModel` to components. IO-06/IO-07 depend on BREP-13 and IO-08
  on BREP-17 (already in the table).

### 2026-11-08: from the S08 refinement (resolves S08 open question 3)
- IO-18 converts `amg_implicit::BeamGraph { nodes, beams: Vec<Beam { a, b, r_a, r_b }>, ball_radius }`
  (IMP-06). Beams map to 3MF `beam v1 v2 r1 r2` with cap mode `sphere`; `ball_radius: Some(r)`
  maps to ball mode `all` with `ballradius = r`. Beams are already clipped to the body; writing
  unclipped beams plus a clipping mesh is IO-18's choice (see `docs/notes/implicit-modeling.md` §7.3).
- On read, a beam lattice can become a `BeamGraph` wrapped in an implicit body (exact, editable)
  instead of a capsule mesh, once IMP-11 exists. IO-18 deps stay IO-11, IMP-06.

### 2026-11-09: from IO-01 (`amg-io` foundation)
- **Additive to this spec's own interface:** `IoError::InvalidScene { message }`; `Scene::validate` also returns `LimitExceeded { what: "group nesting depth" }`. See the 2026-11-09 Refinement-log entry for the deviations.
- **Cargo feature `brep` of `amg-io` (default off).** `amg-app` and `amg-cli` must turn it on (`amg-io = { workspace = true, features = ["brep"] }`) when they depend on `amg-io`. Until then STEP/IGES are absent from `registry()`. Owner: lane D (`amg-app`) and the CLI lane.
- **No change was needed in `amg-core`, `amg-mesh`, `amg-jobs` or `amg-testkit`.** Used as they are: `LengthUnit`, `Diagnostic`, `Aabb3`, `Transform`, `IndexedMesh::{transform, append, validate}`, `amg_mesh::analyze`, `JobCtx`, `testdata_dir()`.

### 2026-11-10: from IO-05 (OBJ)
- **Additive public API of `amg-io`:** module `amg_io::obj` with `read(src, &ImportOptions, &JobCtx)`, `write(&Scene, Sink, &ExportOptions, &JobCtx)`, `parse_mtl(&[u8]) -> Mtl` and the plain-data `Mtl` / `MtlMaterial { name, color, line }`. `amg_io::import` / `export` call them; `registry()` reports OBJ as readable and writable. No change was needed in `amg-core`, `amg-mesh`, `amg-jobs` or `amg-testkit`.
- **S09 FRM-10 polygon-preserving read: not in the S12 Interfaces, so not implemented.** `ObjReadOptions` is `{ groups_as, load_mtl }`. Proposal for the owner of S12/S09 to accept (additive, small): `amg_io::obj::read_polygons(src, &ImportOptions, &JobCtx) -> Result<ObjPolygons, IoError>` with `ObjPolygons { positions: Vec<Point3>, face_offsets: Vec<u32>, face_corners: Vec<u32> /* 0-based */, objects: Vec<ObjPolygonObject { name: Option<String>, faces: Range<u32> }>, groups: ..., warnings }`, sharing the existing scanner and pass-1/pass-2 parser (the parser already keeps n-gon corners before triangulating), without ear clipping and without dropping quads. Crease tags (`t`-lines or `# crease` comments of a given exporter) need a sample file to specify. Until then FRM-10 stays blocked on this decision.

### 2026-11-11: from IO-03 (3MF reader)
- **Additive public API of `amg-io`:** module `amg_io::threemf` with `read(src, &ImportOptions, &JobCtx)` and the hidden `read_with` / `Tuning { chunk_bytes, reference_only }` (differential tests, benches, IO-16 fuzzing); module `amg_io::paint` as in the Interfaces, plus `MAX_STATE`. `amg_io::import` reads 3MF and `registry()` reports 3MF as readable. No change was needed in `amg-core`, `amg-mesh`, `amg-jobs` or `amg-testkit`.
- **New normal dependencies of `amg-io`:** `zip` (workspace entry, configuration unchanged), `quick-xml` 0.42.0 (`default-features = false`), `memchr` 2.8.3 and `serde_json` (workspace); see THIRD_PARTY.md.

### 2026-11-11: from IO-13 (PLY)
- **Additive public API of `amg-io`:** module `amg_io::ply` with `read(src, &ImportOptions, &JobCtx)`, `write(scene, sink, &ExportOptions, &JobCtx)` and the constant `MAX_HEADER_BYTES` (64 KiB). No change to `ReadLimits` or any option struct.
- **Same lane, shared helper:** `amg_io::obj::{Method, triangulate}` is now `pub(crate)` (re-exported from `obj/mod.rs`) so the PLY reader reuses the OBJ ear clipper.
- **New dev-dependency of `amg-io`:** `ply-rs-bw` 4.0.1 (MIT, with `peg`, `indexmap`, `byteorder`); see THIRD_PARTY.md.

### 2026-11-17: from IO-14 (import feature, document adapter)
- **New public API of `amg-features::io`** (lane G's module): `ImportMeshFeature` (`io.import_mesh` v1), `ImportSource`, `ImportedBodySpec` (+ `filament`), `IMPORT_MESH_KIND`, `SLOT_PROPERTY_GROUP`, `ImportChoices` (+ `new`, `from_options`), `raw_options`, `ImportPlan` (+ `apply`, `feature`), `import_commands` (returns `ImportPlan`), `ExportSelection`, `ExportPrep`, `ExportRefinement`, `scene_from_document`, `ImportPrepError` (+ `NotRaw`, `Command`), `link()`. See the 2026-11-17 Refinement-log entry for the deviations from the Interfaces block.
- **amg-doc (lane E), additive:** `RecomputeCtx::baked(slot)` and `Document::add_feature_baked(label, add, baked, props)`, recorded in S01 Interface changes (2026-11-17). No change to `design.json` or to existing tests.
- **amg-features dependency:** `blake3` (workspace dependency, already in THIRD_PARTY.md) for `ImportSource::from_bytes`.
- **No change in `amg-io`.**

### 2026-11-22: from IO-11 (3MF writer, Generic flavour)
- **Additive public API of `amg-io`:** `amg_io::threemf::write(&Scene, Sink, &ExportOptions, &JobCtx)` and `amg_io::threemf::application()` (`"Amalgam-<version>"`). `amg_io::export` writes 3MF, and `registry()` reports 3MF as writable. No change to any option struct.
- **Behaviour change in `amg_io::check_export` (same crate):** for `Format::ThreeMf` only `model` and `solidsupport` objects are checked (note §2.3); `support`, `surface` and `other` objects no longer count as invalid. Other formats are unchanged.
- **Reader addition (same crate, IO-03 code):** object `<metadatagroup>` entries are parsed; `amg:filament` in Amalgam's namespace `urn:amalgam:3mf:2026` becomes `SceneObject::filament` (other object metadata is still ignored). This lets the Generic flavour round-trip the slicer filament, which core 3MF has no field for.
- **New normal dependency of `amg-io`:** `png` 0.18.1 (already in the workspace through `amg-render`; MIT / Apache-2.0; THIRD_PARTY.md row updated).
- **amg-ui (lane D / MESH-23), not changed:** `crates/amg-ui/tests/mesh_workspace.rs::export_3mf` now takes the 3MF path (it fell back to STL only on `Unsupported`), and `phase1_script_on_three_corpus_models_exports_3mf` can be un-ignored by its owner. Both tests pass on 3 of 3 corpus models with this writer (see the 2026-11-22 Refinement-log entry).

### 2026-11-22: from IO-16 (fuzzing)
- **Additive hidden API of `amg-io` (same crate):** `amg_io::stl::{Tuning, read_tuned}`, `amg_io::obj::{Tuning, read_tuned}` and `amg_io::ply::{Tuning, read_tuned}` are now `#[doc(hidden)] pub` (they were `pub(crate)`, test-only), like the existing `threemf::{Tuning, read_with}`. The fuzz targets read with tiny chunks to cover the chunk-boundary paths. No change to any option struct or public signature.
- **Behaviour fixes (same crate), each with a replayed artifact in `testdata/io/fuzz/`:**
  - STL ASCII: chunk cuts only at whole `endfacet` tokens outside `solid`/`endsolid` names. Results now never depend on the chunking.
  - 3MF `percent_decode`: no panic on `%` before a multi-byte character; `%+1` is no longer an escape.
  - PLY and single-object OBJ: non-finite vertices are removed, not only their faces (note §9.2). The vertex indices of such files change; files without NaN/inf are unchanged.
  - 3MF writer: a metadata value that is empty after dropping XML-invalid characters is not written.
  - 3MF fast scanner: a bad attribute value only counts once the element is known to be plain, so a later `xmlns` that makes it foreign defers to the reference path, as the chunked read already did.
  - PLY: elements without properties are skipped at once, whatever their declared count.
  - `amg_io::import`: after a non-mm unit rescale, non-finite coordinates give `IoError::InvalidScene` ("coordinates exceed the number range after converting … to mm"). Before, they were passed on as infinities. No new error variant.
- **New files outside the crates:** `fuzz/` (own workspace, not a member of the main one), `.github/workflows/fuzz.yml` (scheduled Linux job), `testdata/io/fuzz/`. `ci.yml` is unchanged: its Windows test job already runs `crates/amg-io/tests/fuzz_replay.rs`.

### 2026-11-23: from IO-04 (3MF Orca/Bambu flavour)
- **No public API change.** `ThreeMfWriteOptions { flavor: SlicerFlavor::Orca }` now works in `amg_io::export`; `Prusa` is still `Unsupported`.
- **New tests/env vars (same crate):** `tests/threemf_orca.rs`; `AMG_ORCA_SLICER`, `AMG_REQUIRE_ORCA`, `AMG_IO04_FIXTURE_DIR`.
- **No change in `amg-features` or any other crate.**

### 2026-11-23: from IO-15 (`amg-ui::io`)
- **`amg-features::io` (additive):** `ImportSource::from_path(path, format, declared_unit, &JobCtx)`: streaming blake3 in 1 MiB blocks with cancel and progress, sets `path_hint`.
- **`amg-ui` framework (additive, flagged; see S11 Interface changes 2026-11-23):** `dialog` module (`AppDialog`, `DropHandler`), `AppCx::{open_dialog, apply_document, pick_file}`, `Registrar::file_drop`, dropped-file handling in `logic`. `amg-ui` now depends on `amg-io` (was dev-only).
- **No change in `amg-io` or `amg-ui::mesh`.**

### 2026-11-25: from IO-09 (tessellated export quality)
- **`amg-features::io` (lane G, additive):** `ExportRefinement::{surface_deviation_mm, normal_deviation_rad, to_tess}` and `Default` (Medium); `scene_from_document_with_report`, `DeviationReport`, `BodyDeviation`, `DeviationEstimate`; `TessCache`, `TessCacheStats`; `ExportPrep::cache` (new field: a full struct literal of `ExportPrep` must add it); `ImportPrepError::{Tessellation, NoFaces}` and a `hint()`; `kernel_available()`. `scene_from_document` keeps its signature; it now tessellates, so call it from a job.
- **`amg-ui::io` (lane G):** `ExportDialog::{refinement, set_refinement}`; `ExportPref::refinement` (`serde(default)`, so older `io-prefs.json` files load).
- **No change in `amg-io`, `amg-brep`, `amg-testkit` or the `amg-ui` framework.** `amg-brep` is used through `BrepKernel::{tessellate, tessellate_many}` only. No new dependency; new bench `io_tessellate` (`required-features = ["occt"]`) in `amg-features`.

### 2026-11-26: from IO-06 (STEP import/export)
- **New public API of `amg-io` (cargo feature `brep`):** module `brep` with `BrepScene`, `BrepObject`, `BrepNode` (+ additive `color`), `BrepContent`, `StepSchema` (re-export), `BrepImportOptions`, `BrepImport`, `HealthReport`, `ShapeHealth`, `scene_from_foreign`, `foreign_from_scene`, `import_step`, `import_step_with`, `export_step`, `srgb_from_linear`, `linear_from_srgb`; `BrepScene::{has_assemblies, instances, validate}`. New cargo feature `occt` (`brep` + `amg-brep/occt`). New `IoWarning::{KernelNote, ShapeInvalid}` (`IoWarning` is `non_exhaustive`).
- **New public API of `amg-features::io`:** `ImportBrepFeature` (`io.import_brep` v1, with additive `colors` and `face_colors`), `BrepFaceColors`, `IMPORT_BREP_KIND`, `import_brep_commands`, `BrepImportPlan` (+ `apply`, `features`, `feature_count`), `BrepImportOutcome`, `brep_scene_from_document`. `amg-features` enables `amg-io/brep`.
- **amg-doc (lane E), additive:** `Document::baked_transaction(label) -> BakedTransaction` with `apply`, `add_feature_baked`, `design`, `commit` (commands and several baked features in one undo entry); `Document::add_feature_baked` now goes through it with unchanged behaviour. Recorded in S01 Interface changes (2026-11-26).
- **S02 request (lane A, not changed):** OCCT's STEP writer names every product without a name `Product <n>`; IO-06 asks BREP-13's writer to keep unnamed nodes unnamed (empty product name). Recorded in S02 Interface changes (2026-11-26).
- **Test data:** `scripts/io/fetch_nist_step.sh`, 28 entries in `testdata/external.toml`. No new dependency.

### 2026-11-29: from IO-08 (DXF/SVG export)
- **Additive public API of `amg-io` (same crate):** module `amg_io::drawing` as in the Interfaces, plus `sketch_drawing(&Sketch) -> Result<Drawing2d, IoError>`, `face_drawing<K: BrepKernel + ?Sized>(&K, &Shape, FaceId) -> Result<Drawing2d, IoError>` (feature `brep`), the layer name constants `SKETCH_LAYER`, `CONSTRUCTION_LAYER`, `OUTLINE_LAYER`, `HOLES_LAYER`, and `PartialEq` on `Layer` and `Drawing2d`.
- **No change in `amg-sketch`, `amg-brep` or any other crate.** The S02 request for `planar_face_loops` is not needed: `Shape::face_wires` (outer first) with `project_edges` per wire gives ordered closed loops.
- **Dependencies of `amg-io`:** `dxf` 0.6.2, dev-only `usvg` 0.48.1 (see THIRD_PARTY.md).

### 2026-11-29: from MESH-32 (lane C, additive in `amg-ui::io`)
- `io.insert_mesh` (`INSERT_MESH_CMD`) has a second placement besides File ▸ Import: `Placement::Toolbar { group: crate::mesh::ops::GROUP_CREATE, pinned: true, order: 0 }`, the first button of the MESH tab. Command, label, icon, action and dialog are unchanged. No public API change.

### 2026-11-30: UI-26 (lane D, S11) - additive change
- `amg_ui::io::export`: the custom refinement deviations use `widgets::NumberField`. Typed values behave as before.

### 2026-11-30 - UI-24 command icons (S11, lane D)

- `amg-ui::io` registers `icons::cmd::IO_SET`; Insert Mesh and Export use `icons::cmd::{IO_INSERT_MESH, IO_EXPORT}` (no behaviour change).

### 2026-12-01: from IO-10 (canvas)
- **Additive public API of `amg-io`:** module `amg_io::raster` (`RasterFormat`, `RasterLimits`, `Raster`, `RasterError`, `decode_raster`, `downscale`, `stated_dpi`). New normal dependency `image` 0.25.10 (`png`, `jpeg` only; workspace entry; THIRD_PARTY.md; no crate added to `Cargo.lock`; `cargo deny check` passes). No change to `IoError` or any option struct.
- **Additive public API of `amg-features::io`:** module `canvas` (`CANVAS_KIND` = `io.canvas`, `CANVAS_VERSION` 1, `CANVAS_BLOB_DIR`, `DEFAULT_OPACITY`, `FALLBACK_DPI`, `Canvas`, `CanvasImage`, `CanvasFormat`, `Calibration`, `CanvasError`, `blob_ref`, `mm_per_px_for`, `delete_command`, `canvas_migrate`, `canvases`, `next_name`). It reads `amg_features::inspect::doc::base::is_construction` (lane F, read-only use).
- **`amg-ui::io` (lane G):** modules `canvas` (`CANVAS_CMD`, `CALIBRATE_CMD`, `CanvasLayer`, `Preview`, `ShownCanvas`, `PictureState`, `PictureError`, `Prepared`, `prepare_picture`, `plane_of`, `edit` / `calibrate` / `delete` / `set_visible` / `rename` / `submit_set`) and `canvas_tool` (`CanvasTool`, `CalibrateTool`, `PlaneChoice`, `LoadedPicture`).
- **`amg-ui` framework (lane D), additive, flagged:** document blob store (`DocTab::blob`, `AppCx::{add_blob, blob}`, open / save / recovery wiring), overlay images in the scene adapter (`ImageUpload`, `ImagePlane`, `SceneAdapter::set_image_planes`, `MeshUploader::upload_image`, `SceneOp::{InsertImage, RemoveImage}`, `SceneBackend::image_key`), `LayerOut::image_planes`, two icons in `IO_SET`. Recorded in S11 Interface changes (2026-12-01).
- **`amg-doc` (lane E), additive:** `RecoverySession::add_blob`, blob-listing commits force a snapshot, `Recovered::blobs`. Recorded in S01 Interface changes (2026-12-01).
- **Requests (not implemented):**
  - **S10:** `OverlayList::image_plane_with(img, corners, opacity, depth: DepthMode)` (or a depth field) so a canvas with *Display through* draws over bodies (x-ray / always on top); optional image-plane handles in the GPU pick pass so a canvas can be clicked in the view.
  - **S11 / UI-18 (lane D):** connect `sketch.canvas` to `io.canvas` and update `canvas_and_project_to_surface_are_disabled_with_the_reason`.

### 2026-12-02: from IMP-13 (lane C; `amg-features::io::export`, additive, flagged)
- `scene_from_document` exports implicit bodies: `BodyGeom::Implicit` is meshed with
  `amg_features::implicit::mesh_for_export` (cached by graph hash and cell size), at the
  `ExportQuality` matching the body's refinement (`ExportQuality::from_surface_deviation`: Low →
  Draft 0.4 mm, Medium → Normal 0.2 mm, High → Fine 0.1 mm cells; Medium when no refinement is
  set, so a selection of implicit bodies needs no refinement). A meshing failure is
  `ImportPrepError::Feature`. `ImportPrepError::UnsupportedBody` now means form bodies only (doc
  and message updated). No `ExportPrep` field added. Test:
  `crates/amg-features/tests/implicit_export.rs`.

### 2026-12-02: from IO-20 (imported-body naming)
- **`amg-features::io`, additive:** `IMPORT_BREP_OUTPUT_REVISION` (1); `ImportBrepFeature` bodies are named (`BodyNaming::for_import`, with index names for shared-face edges and vertices). No stored format change.
- **`amg-doc` (lane E), additive, flagged:** `Feature::output_revision()` (default 0, cache key only). Recorded in S01 Interface changes (2026-12-02).
- **`amg-features/tests/implicit_lattice.rs` (lane C, test only):** the IMP-15 test-only naming feature is removed. Recorded in S08 Interface changes (2026-12-02).

### 2026-12-02: from IO-21 (STEP in the import / export UI)
- **`amg-io` (lane E), additive:** `Format::Step.info().can_import` / `can_export` are true with feature `brep` (they were false although the reader and writer exist since IO-06). The mesh dialogs filter `GeometryKind::Mesh`, so nothing else changes; IGES stays false until IO-07.
- **`amg-ui::io` (lane G):** module `brep_import` (`BrepImportDialog`, `BrepLoaded`, `BrepSummary`, `ImportPicker`, `open_import`, `brep_format`, `import_filters`, `plan_counts`, `BREP_IMPORT_TITLE`, `BREP_IMPORT_BUSY`), command `IMPORT_CMD` (`io.import`), `export::{dialog_formats, step_available}`, `ExportDialog::{step_schema, set_step_schema}`, `prefs::StepSchemaPref`, `ExportPref::step_schema` (`serde(default)`: a struct literal of `ExportPref` must add it). The drop handler `import::on_drop` now routes through `open_import`. `amg-ui` depends on `amg-io` with feature `brep`.
- **`amg-ui` framework (lane D), additive, flagged:** one icon in `icons::cmd::IO_SET` (`IO_IMPORT`, `assets/icons/cmd/io-import.svg`), so `io.import` has its own pictogram (UI-24 rule).
- **No change in `amg-features`, `amg-brep`, `amg-doc`; no new dependency.**

### 2026-12-02: from IO-07 (IGES import / export)
- **`amg-io` (lane E/G), additive:** `brep::{import_iges, import_iges_with, export_iges}` (the Interfaces signatures, plus `import_iges_with` as `import_step_with`), `BrepScene::flattened()` (one root per placed part instance; `export_iges` writes an assembly through it). `Format::Iges.info().can_import` / `can_export` are true with feature `brep`, like STEP since IO-21.
- **`amg-ui::io` (lane G):** `brep_import::{IGES_IMPORT_TITLE, IGES_IMPORT_BUSY, brep_import_title}` (the dialog is "Insert IGES" for an IGES file), the IGES arm in `read_brep`, the Open filter "CAD files (STEP, IGES)"; `export::{is_brep_format, brep_available}` and IGES in `dialog_formats` (after STEP). The IO-21 placeholder test `iges_drop_says_it_cannot_be_read_yet` is replaced by `iges_drop_opens_the_iges_dialog`.
- **Test data:** `testdata/io/iges/` (5 public IGES files, git-LFS through its own `.gitattributes`, licence texts and README); one `THIRD_PARTY.md` row. No new dependency; no change in `amg-brep`, `amg-features`, `amg-doc`.
- **S02 request (lane A, not changed):** `amg_brep::io::write_iges` documents that assemblies are flattened into their placed parts, but OCCT's IGES writer emits an XCAF assembly as one compound entity (it reads back as one body). Either flatten in BREP-13 or correct the doc; `amg-io::brep::export_iges` flattens before writing meanwhile.

### 2026-12-06: from IO-18 (3MF Beam Lattice)
- **`amg-io` (lane G), additive:** module `lattice` (`BeamLattice`, `LatticeBeam`, `LatticeBall`, `BeamCap`, `BallMode`, `BEAM_MESH_SEGMENTS`, re-exported at the root), `SceneObject::beams` + `has_beams`, `Scene::mesh_beams`, `ThreeMfReadOptions::beams_as_mesh` (default true, `serde(default)`), `IoWarning::BeamsMeshed`. A struct literal of `SceneObject` or `ThreeMfReadOptions` must add the field (none outside `amg-io`). The Beam Lattice and balls namespaces are supported required extensions.
- **`amg-features::io` (lane G), additive:** `ExportPrep::lattice_beams` (default false; every user builds it with `..ExportPrep::default()`), `beam_lattice_of`, `is_beam_lattice`.
- **`amg-ui::io` (lane G):** `ExportPref::lattice_beams` (`serde(default)`), `ExportDialog::{lattice_beams, set_lattice_beams}`, the 3MF checkbox "Strut lattices as beams".
- **`amg-implicit` (lane C): no change.** `SdfGraph::{root, nodes}`, `Node::{Lattice, InBody}`, `LatticeKind::Beams`, `BeamGraph` and `LatticeNode::frame` are used as they are. S08's IMP-09 leftover (1) is closed (S08 refinement log updated).
- **Test data:** suite 7 in `testdata/io/fetch-3mf-suites.ps1` and `3mf-suites.sha256`; the `THIRD_PARTY.md` test_suites row names it. No new dependency.
