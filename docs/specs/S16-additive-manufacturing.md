# S16 — Additive manufacturing prep

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 (machine profiles, plate placement, overhang analysis, 3MF hand-off) / P1 (orientation, arrange, printability, resin checks, resin support preview) / P3 (SLS packing, metal PBF) |
| **Crates** | `amg-am`, `amg-features::am` (print-setup extension record), `amg-ui::am` (Manufacture workspace) |
| **Lane** | G |
| **Depends on** | S00 (FND-03/04/06/08/09); S01 (DOC-05 `SetExt`, DOC-07 `ext/` persistence, DOC-09 `ExtChanged`); S07 (MESH-01..03, MESH-11, MESH-16); S10 (RND-03, RND-07, RND-08); S11 (UI-02..04, UI-10); S12 (IO-03, IO-04); S15 (CMP-01); S17 (MAT-01) |
| **Parity** | `03-fusion-parity.md` §Additive manufacturing |

## Summary
This spec covers everything between "design done" and "slicer":
- machine profiles and build volumes, imported from the owner's OrcaSlicer and Chitubox
  installs where present;
- print setups stored in the document, with plates and placed items;
- placement tools (drop, face down, rotate, centre, fit check);
- overhang and support analysis that updates live while rotating;
- automatic orientation;
- plate arrangement;
- printability checks (FFF and resin);
- support preview;
- a one-click hand-off that writes a 3MF and opens it in OrcaSlicer (FFF, multi-material) or
  Chitubox (MSLA).

Conventions, the math and the prior-art comparison are in the design note
[`docs/notes/am-build-prep.md`](../notes/am-build-prep.md).

## Scope
**In:**
- `amg-am` (pure algorithms over `amg-mesh` types, no `amg-doc`):
  - machine model and library: built-in TOML plus a user TOML directory;
  - profile import from Orca, Chitubox and Prusa;
  - placement maths and fit checks;
  - build-volume display geometry;
  - overhang classification and metrics;
  - support-volume estimate;
  - orientation search (CPU, then GPU);
  - arrange;
  - printability checks;
  - support preview;
  - slicer detection, plate export (through `amg-io`) and launch.
- `amg-features::am`:
  - `PrintSetup` extension record (`am.print_setup`) with registration and migration;
  - item → body resolution against `Evaluated`;
  - building the hand-off plate from a setup.
- `amg-ui::am`: the Manufacture workspace, including:
  - setup browser, machine picker, plate scene and placement tools;
  - overhang overlay and metrics panel;
  - auto-orient and arrange dialogs;
  - "Send to slicer".

**Out:**
- 3MF / STL writers and readers, and the Orca/Prusa 3MF metadata → S12 (`amg-io`). AM-06
  calls them.
- Shader implementation of the overhang overlay, helper geometry and line rendering → S10.
  This spec defines the classification they must match.
- Wall-thickness ray casting → S07 MESH-11. AM-07 consumes it.
- Material property values (filament/resin) → S17.
- AM overhang constraint inside topology optimisation → S14 GEN-06. It uses the same α
  convention.
- Slicing and toolpaths → the slicer (vision non-goal).
- Metal PBF inherent-strain solver internals → S13/S15. AM-09 only sets up and drives it.

## Design

### Decisions
1. **Frames and angles** are fixed in the note §1:
   - plate frame: origin at the front-left corner of the printable area, +Z = build direction;
   - item transform: rigid, `T = translate(t)·R`;
   - overhang test: `c = −n·d > cos α` (strict). This is the OrcaSlicer/PrusaSlicer
     "slope below threshold" convention; Cura's angle converts as `α = 90° − α_cura`.
   - Default α is 45° for FFF and resin, editable per setup. Orca's own default is 30°; see
     Open questions.
2. **Placement is stored relative, transforms are derived.** `Placement { rotation, xy, z }`
   stores the rotation and the plate position of the footprint centre. The translation is
   recomputed from the current geometry (note §4). An upstream edit therefore keeps the item
   on the plate and in place, with no re-placement command.
3. **Print setups are S01 extension records**, not timeline features (ADR-014, S01 §11).
   - Kind `am.print_setup`, version 1. The data is JSON of `amg_features::am::PrintSetup`.
   - Every edit is one `Command::SetExt` with the whole record. Records are small (≈ 1 KB per
     plate), so undo, save/load, migration and `ExtChanged` events come from S01 for free.
   - The setup embeds a **snapshot** of the resolved `Machine`, so a document opens the same on
     a machine without the profile. "Update from library" is an explicit action.
4. **Analysis results are not stored.** They are pure functions of
   (mesh `content_hash`, placement, settings). `amg-ui::am` caches them by that key. Nothing
   in the document depends on them.
5. **Live overlay = shader, numbers = CPU job.**
   - Colours while rotating come from the S10 RND-08 overhang shader mode, from uniforms only
     (`d_local`, `cos α`, contact plane). They are recomputed every frame, with no upload.
   - The CPU `analyze_overhang` job produces the exact per-face classes and the metrics:
     - coarse while dragging (cell ×2, ≤ 128² rays), with cancel-and-supersede;
     - fine on release.
   - A shared golden file of classification cases keeps the two in agreement (note §1.3).
6. **Support volume** uses the column method (note §3.1). It is exact per grid column, counts
   only gaps under `Overhang` faces, and splits on-plate and on-part support. Open meshes fall
   back to the per-face centroid ray estimate, flagged `approximate`.
7. **Orientation search is 2-DOF** (build direction on S²):
   - candidates: stable convex-hull poses, normal clusters and a Fibonacci sphere;
   - deterministic pattern-search refinement;
   - score: a normalised, explainable weighted sum with presets (note §5).
   - The CPU path (AM-04) is the reference; the GPU A-buffer path (AM-13) must agree within 1 %.
8. **Hand-off by executable path, not by file association.** On the owner's machine `.3mf`
   opens Creality Print 7.1. Slicers are detected from:
   - the Windows Uninstall registry keys, handling the owner's malformed Orca `DisplayIcon`
     (note §6.1);
   - well-known folders and `PATH`;
   - an explicit user path, which always wins.

   The file is written to a hand-off directory and the slicer is spawned detached.
9. **Owner's equipment drives the defaults** (QUESTIONS #2):
   - built-in profiles for the Creality Ender-3 V3 KE (Orca system values 220 × 220 × 245, plus
     a "KCM 4-slot" variant at 240 high with 4 filament slots, from the owner's Orca user
     preset);
   - the ELEGOO Mars 3 Pro (143.43 × 89.60 × 175 mm, 4098 × 2560 px), found in the owner's
     Chitubox config and pending confirmation;
   - generic FFF and MSLA templates.
10. **Multi-material.** Each plate item has `filament: Option<u8>` (1-based slot), and the
    hand-off writes it as the per-object extruder.
    - Per-face painting (one body, several filaments) is P1: it maps per-face-group slots to
      3MF per-triangle extruder data (S12 request).
    - Several bodies with different slots on one plate is the Phase 1 path, and covers the
      owner's MMU use.
11. **Body kinds.**
    - Phase 1 items must resolve to `BodyGeom::Mesh`.
    - Solid bodies resolve through the S02 tessellation at export quality (BREP-08) once
      available. Until then the item shows "convert to mesh first".
    - Implicit bodies need their meshed result (S08).
    - Unresolvable items stay in the setup with a warning. They are never dropped silently.
12. **Licences.** Orca, PrusaSlicer and Bambu sources are AGPL-3.0. They were read for
    behaviour only; no code is ported. New runtime dependencies:
    - `winreg` (MIT, Windows-only, slicer detection);
    - `toml` (MIT/Apache-2.0, machine library; already a dev-dependency in S07).

    `serde_json`, `glam`, `rayon` and `thiserror` are already listed.

### Machine library (AM-01, AM-10)
- `Machine`:
  - key, name, vendor/model, technology;
  - `BuildVolume`: bed shape (rect / polygon / circle), height, exclude polygons,
    `slicer_origin`;
  - process params: FFF nozzles, filament slots, layer and first-layer heights; resin pixel
    grid, layer height, default elevation; powder layer height;
  - `min_feature`, `default_critical_angle`, preferred slicer, source.
- **Built-in** profiles are embedded TOML (`include_str!`). **User** profiles are
  `<config>/machines/*.toml`; `amg-ui` passes the directory, and the library never hard-codes
  app paths.
- **Import (AM-10):**
  - Orca JSON with `inherits` resolution (note §6.2);
  - Chitubox `.cfgx` JSON;
  - PrusaSlicer INI.

  Imported profiles are listed with their source and can be "saved as user profile".

### Print setup (AM-01)
```
PrintSetup { name, machine: Machine (snapshot), settings: AnalysisSettings,
             plates: [Plate { id, name, items: [PlateItem { id, body: BodyId, placement, filament,
                                                           cosmetic: [MeshEntityRef] /* v2 */ }] }],
             active_plate, next_item_id }
```
A design can hold several setups (`ExtKey { kind: "am.print_setup", id }`). `PlateId` and
`ItemId` are allocated from counters inside the record, which is deterministic and never reuses
an id. Cosmetic face groups for orientation are added in AM-04 as record **v2**, with a
`migrate` v1→v2 that exercises the S01 migration path.

### Placement and build volume (AM-03)
Algorithms are in note §4:
- effective transform;
- face-down rotation (shortest arc, keeps yaw);
- rotate about Z in place;
- centre on plate;
- fit check: height, convex-hull footprint vs bed polygon and exclude areas, max outside
  distance;
- SAT overlap between items;
- display geometry: plate mesh, 10 mm grid polylines, volume edges, exclude meshes.

### Overhang analysis (AM-02)
- Face classes are `Degenerate`, `Contact`, `Overhang` and `Supported`.
- Per-face results: class and down angle ψ (rad).
- Per-vertex results:
  - area-weighted severity, for the per-vertex overlay path;
  - island vertices (local minima above the contact slab).
- Metrics:
  - overhang area and projected area;
  - contact area and footprint hull area;
  - height and island count;
  - stability (centroid over the contact hull, with a margin);
  - support estimate: volume, on-plate, on-part, footprint, the cell size used, ray count.

Definitions and golden values are in note §§1–3. Rays run in body-local space on the body's
`MeshSpatial` (MESH-03), so rotating an item never rebuilds the BVH.

### Orientation (AM-04, AM-13)
- Candidates:
  - ≤ 64 stable hull poses (on-plate technologies);
  - 10 normal clusters;
  - a Fibonacci sphere (1 024 default, 4 096 "thorough").
- Refinement: top-8 pattern search, 4° → 0.25°.
- Score: weighted support volume, projected overhang, height, contact, cosmetic-face support and
  stair-stepping, plus guards.
- Presets: Min supports, Min height, Surface quality, Resin.
- Output: the 5 best distinct results with metrics, which the user picks from.
- AM-13 adds the GPU A-buffer support volume (note §5.4).

### Arrange (AM-05, AM-14)
- **2D (AM-05, FFF/MSLA):** footprints are convex hulls, optionally the exact projected outline
  via `section` unions, inflated by the spacing.
  - Placement: bottom-left-fill over no-fit polygons of convex hulls (Burke et al. 2007),
    trying yaw in 15° steps. Convex NFPs are Minkowski sums, which needs no polygon library.
  - Objects that don't fit go to a new plate.
  - Deterministic: input order is sorted by area, descending, with ties broken by `ItemId`.
  - As built (AM-05): convex hulls only (the exact projected outline is a leftover); details in
    note §4.1 and the AM-05 Refinement log entry.
- **3D packing (AM-14, SLS, P3):** voxel-based, first-fit decreasing in a height-field.
  Deferred, because the owner has no SLS printer.

### Printability (AM-07, AM-15)
- **FFF / general (AM-07):**
  - thin walls: MESH-11 field below `k × nozzle` (k = 2 default) or `min_feature`;
  - small features: connected components of the section at each layer with area below
    `min_feature²`;
  - layer islands: a new region at layer i not supported by layer i−1, from a sliced preview
    built on `amg_mesh::section` every layer height;
  - max bridge length: horizontal `Overhang` regions whose two ends are supported, measured on
    the section.
- **Resin (AM-15):**
  - trapped volumes ("cups"): enclosed air pockets open only downwards in the build direction,
    found with a flood fill on a voxel grid from the top;
  - drain-hole suggestion at the lowest point of each enclosed cavity of a hollowed part;
  - per-layer cross-section area plot (peel-force proxy) and its maximum;
  - minimum supported island size at the pixel grid.

### Supports preview (AM-08)
For resin and FFF: tree supports from the AM-02 support points (overhang faces sampled at
`support_spacing` + islands), in the style of Vaněk et al. 2014 and Schmidt–Umetani 2014.
- Branches merge downward within a cone of α.
- Contact tips and a base raft are added for resin.
- The output is a preview `IndexedMesh`, plus support volume and contact count, to compare
  orientations.
- It is not exported by default: the slicer makes the final supports (the Chitubox supports
  for resin). An "export with supports" option exists for resin.
- Method, defaults and the volume comparison with AM-02: note §3.4.

### Hand-off (AM-06)
Note §6.3:
- resolve the plate;
- build the `amg-io` 3MF model in slicer coordinates, with per-object filament slot, name and
  colour;
- write to `%LOCALAPPDATA%\Amalgam\handoff` (temp file + rename, keep the 20 newest);
- spawn the configured slicer detached.

Orca and Prusa get 3MF. Chitubox gets 3MF or STL, decided by the AM-06 check. "Export 3MF…"
(IO-01 dialog) uses the same model builder.

### UI (`amg-ui::am`, AM-11, AM-12)
The Manufacture workspace (Fusion's "Manufacture → Additive"):
- **Setup browser:** setups → plates → items, with the machine shown.
- **Toolbar:**
  - New Setup (machine picker), Edit Machine (AM-16), Add Bodies, Remove;
  - Place on Plate (face pick), Drop, Rotate / Move dialog (numeric x, y, rotZ, tilt), Centre;
  - Overhang Analysis (toggle);
  - Auto-Orient (P1), Arrange (P1);
  - Send to Slicer, Export 3MF.
- **Plate scene:** the plate frame with the build volume, grid and exclude areas. Items are
  drawn with their effective transform. Out-of-volume items are tinted red, with a message
  such as "3.2 mm too tall".
- **Metrics panel:** the AM-02 metrics for the selected item or the whole plate, refreshed
  during drag (coarse) and on release (fine).
- Dialogs are hand-built on the framework API, like MESH-23 (UI-05 arrives in Phase 2). All
  geometry runs as jobs, and the UI only polls.

### Process simulation (AM-09, P3)
Metal PBF distortion via the inherent strain method on the S15 voxel/FE stack:
- layer-wise activation;
- calibrated strain tensor per material;
- distortion field and recoater-collision warning.

This needs FEM-04 and CMP-05. The owner has no metal printer, so it stays P3.

## Interfaces
Types from `amg-core` (S00): `Point3`/`Vec3` (= `DVec3`), `Quat` (= `DQuat`), `Transform`
(= `DAffine3`), `Aabb3`, `Ray3`, `Tolerance`, `Angle`, `Diagnostic`, `Cancelled`. From
`amg-jobs`: `JobCtx`, `Gpu`. From `amg-mesh` (S07): `IndexedMesh`, `MeshSpatial`, `FaceId`,
`VertexId`, `Polyline3`, `Rgba8`, `ComputeBackend`. All angles are in radians, lengths in mm.

```rust
// ───────────────────────── amg_am::machine (AM-01) ─────────────────────────
use std::path::{Path, PathBuf};
use glam::{DVec2, DVec3, DQuat};
use amg_core::{Aabb3, Transform};

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Technology { Fff, Msla, Sla, Sls, Mpbf }
impl Technology { pub fn is_on_plate(self) -> bool; /* Fff */ pub fn is_resin(self) -> bool; }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum BedShape {
    Rect { size: DVec2 },                    // origin (0,0) .. size
    Polygon { points: Vec<DVec2> },          // CCW, plate frame; may be non-convex
    Circle { diameter: f64 },                // centred at (d/2, d/2) in the plate frame
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BuildVolume {
    pub bed: BedShape,
    pub height: f64,
    pub exclude: Vec<Vec<DVec2>>,            // keep-out polygons on the bed (Orca bed_exclude_area)
    pub slicer_origin: DVec2,                // plate-frame position of the slicer's (0,0)
}
impl BuildVolume {
    pub fn bed_polygon(&self) -> Vec<DVec2>;           // circle → 128-gon
    pub fn bed_rect(&self) -> (DVec2, DVec2);          // min, max
    pub fn centre(&self) -> DVec2;
    pub fn aabb(&self) -> Aabb3;
    pub fn contains_xy(&self, p: DVec2, tol: f64) -> bool;  // inside bed and outside all excludes
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FffParams {
    pub nozzle_diameters: Vec<f64>,          // one per physical extruder
    pub filament_slots: u8,                  // ≥ nozzle count (MMU / KCM: 4 slots, 1 nozzle)
    pub layer_height: f64,                   // default process value, mm
    pub first_layer_height: f64,
    pub layer_height_range: (f64, f64),
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ResinParams { pub resolution: [u32; 2], pub pixel_size: DVec2, pub layer_height: f64, pub default_elevation: f64 }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ProcessParams { Fff(FffParams), Resin(ResinParams), Powder { layer_height: f64 } }

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum SlicerKind { OrcaSlicer, PrusaSlicer, BambuStudio, Chitubox, Custom }

/// Stable library key: "builtin:<vendor>/<model>", "user:<file stem>", "orca:<preset name>",
/// "chitubox:<machinetype>", "prusa:<preset name>".
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct MachineKey(pub String);

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum MachineSource {
    Builtin,
    User { path: PathBuf },
    Orca { preset: String, file: PathBuf, chain: Vec<String> /* inherits, child → root */ },
    Chitubox { file: PathBuf },
    Prusa { preset: String, file: PathBuf },
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Machine {
    pub key: MachineKey,
    pub name: String,
    pub vendor: Option<String>,
    pub model: Option<String>,
    pub technology: Technology,
    pub volume: BuildVolume,
    pub process: ProcessParams,
    pub min_feature: f64,                    // mm; FFF default = nozzle, resin = 2 px
    pub default_critical_angle: f64,         // rad; 45° default
    pub slicer: Option<SlicerKind>,          // preferred hand-off target
    pub source: MachineSource,
}
impl Machine {
    /// Half the first-layer height (FFF) / layer height (resin), else 0.1 mm.
    pub fn default_contact_tolerance(&self) -> f64;
    pub fn validate(&self) -> Result<(), AmError>;     // positive sizes, ≥ 3 bed points, slots ≥ nozzles …
}

#[derive(Clone, Debug)]
pub struct LoadWarning { pub file: PathBuf, pub message: String }

#[derive(Clone, Debug, Default)]
pub struct MachineLibrary { /* BTreeMap<MachineKey, Machine> — deterministic order */ }
impl MachineLibrary {
    pub fn builtin() -> Self;                                         // embedded TOML
    pub fn load_user_dir(&mut self, dir: &Path) -> Vec<LoadWarning>;  // *.toml; bad files → warnings
    pub fn insert(&mut self, m: Machine) -> Result<Option<Machine>, AmError>; // validates; returns replaced
    pub fn get(&self, key: &MachineKey) -> Option<&Machine>;
    pub fn iter(&self) -> impl Iterator<Item = &Machine> + '_;
    pub fn save_user(&self, key: &MachineKey, dir: &Path) -> Result<PathBuf, AmError>;  // → "user:" copy
}
pub fn machine_from_toml(s: &str) -> Result<Machine, AmError>;
pub fn machine_to_toml(m: &Machine) -> String;
// Added in AM-16 (additive): editing a machine and saving it as a user profile.
pub const MAX_EDIT_MM: f64 = 10_000.0;       // bed size, height, |slicer origin|
#[derive(Clone, Debug, PartialEq)]
pub struct MachineEdit { pub bed: BedShape, pub height: f64, pub slicer_origin: DVec2, pub filament_slots: Option<u8> /* FFF */ }
impl MachineEdit { pub fn of(m: &Machine) -> MachineEdit; }
impl Machine { pub fn edited(&self, edit: &MachineEdit) -> Result<Machine, AmError>; } // validated copy, same key and source
/// The user file a save would rewrite: `base` is a profile of `dir` and its file still holds it.
pub fn profile_to_update(base: &Machine, dir: &Path) -> Option<PathBuf>;
/// Rewrites that file (atomically), else writes a new copy via `save_user_new`.
pub fn save_edited_profile(base: &Machine, edited: &Machine, dir: &Path) -> Result<(Machine, PathBuf), AmError>;

// ───────────────────────── amg_am::import (AM-10) ─────────────────────────
#[derive(Clone, Debug, Default)]
pub struct SlicerDataDirs { pub orca: Vec<PathBuf>, pub prusa: Vec<PathBuf>, pub chitubox: Vec<PathBuf> }
impl SlicerDataDirs {
    /// %APPDATA%\OrcaSlicer, %APPDATA%\PrusaSlicer, %LOCALAPPDATA%\chitubox2_0\Conf\MachineConfig
    /// (+ Linux XDG equivalents); only existing dirs.
    pub fn discover() -> Self;
}
pub struct ImportResult { pub machines: Vec<Machine>, pub warnings: Vec<LoadWarning> }
pub fn import_orca(data_dirs: &[PathBuf], install_dirs: &[PathBuf]) -> ImportResult;
pub fn import_chitubox(dirs: &[PathBuf]) -> ImportResult;
pub fn import_prusa(dirs: &[PathBuf]) -> ImportResult;
/// Orca process preset → critical angle (rad), if set and in (0, 90] (support_threshold_angle).
pub fn orca_process_critical_angle(json: &serde_json::Value) -> Option<f64>;
// Added in AM-10 (additive), with `Clone, Debug, Default` on ImportResult:
impl SlicerDataDirs { pub fn discover_with(var: impl Fn(&str) -> Option<OsString>) -> Self; }
impl MachineLibrary { pub fn save_user_new(&self, key: &MachineKey, dir: &Path) -> Result<(MachineKey, PathBuf), AmError>; } // never replaces a file

// ───────────────────────── amg_am::place (AM-03) ─────────────────────────
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ZMode { OnPlate { elevation: f64 }, Fixed { z: f64 } }

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Placement {
    pub rotation: DQuat,                     // unit; body-local → plate orientation
    pub xy: DVec2,                           // plate position of the rotated footprint-AABB centre
    pub z: ZMode,
}
impl Placement {
    pub fn on_plate(rotation: DQuat, xy: DVec2) -> Self;
    pub fn normalized(self) -> Self;         // re-normalises rotation (call after composing)
}

/// Body-local → plate. One parallel pass over vertices; deterministic.
pub fn effective_transform(m: &IndexedMesh, p: &Placement) -> Transform;
/// Rotation that puts body-local normal `n` facing −Z, composed with the current rotation
/// by shortest arc (keeps unrelated yaw). Anti-parallel case: 180° about plate X.
pub fn face_down_rotation(current: DQuat, n_local: DVec3) -> DQuat;
pub fn rotate_about_build_axis(p: &Placement, angle: f64) -> Placement;
pub fn centre_on_plate(p: &Placement, v: &BuildVolume) -> Placement;
/// Normal used for "place on plate" when the user picks triangle `f` (note §4).
pub fn pick_plane_normal(m: &IndexedMesh, f: FaceId) -> DVec3;

#[derive(Clone, Debug, PartialEq)]
pub struct FitReport {
    pub fits: bool,
    pub height_excess: f64,                  // mm above volume.height (0 if ok)
    pub max_outside_xy: f64,                 // mm the footprint hull leaves the bed (0 if ok)
    pub hits_exclude: bool,
    pub footprint_hull: Vec<DVec2>,          // CCW, plate frame
    pub aabb: Aabb3,                         // plate frame
}
pub fn check_fit(m: &IndexedMesh, t: &Transform, v: &BuildVolume, ctx: &JobCtx) -> Result<FitReport, AmError>;
pub fn footprint_hull(m: &IndexedMesh, t: &Transform) -> Vec<DVec2>;
/// SAT on convex hulls; true if closer than `gap`.
pub fn hulls_overlap(a: &[DVec2], b: &[DVec2], gap: f64) -> bool;

pub struct BuildVolumeGeometry {
    pub plate: IndexedMesh,                  // thin slab, top at z = 0
    pub grid: Vec<Polyline3>,                // 10 mm grid on z = 0
    pub outline: Vec<Polyline3>,             // volume edges
    pub exclude: Vec<IndexedMesh>,
}
pub fn build_volume_geometry(v: &BuildVolume, grid_step: f64) -> BuildVolumeGeometry;

// ───────────────────────── amg_am::overhang (AM-02) ─────────────────────────
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AnalysisSettings {
    pub critical_angle: f64,                 // α, rad
    pub contact_tolerance: Option<f64>,      // None → Machine::default_contact_tolerance
    pub support_cell: f64,                   // mm, default 0.5
    pub max_rays: u32,                       // default 262_144
}
impl AnalysisSettings { pub fn for_machine(m: &Machine) -> Self; }

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum FaceClass { Supported = 0, Overhang = 1, Contact = 2, Degenerate = 3 }

#[derive(Clone, Debug)]
pub struct OverhangOpts {
    pub critical_angle: f64,
    pub contact_tolerance: f64,              // resolved (mm)
    pub support: Option<SupportOpts>,        // None = skip rays (classification + area metrics only)
}
#[derive(Clone, Copy, Debug)]
pub struct SupportOpts { pub cell: f64, pub max_rays: u32 }

#[derive(Clone, Debug, PartialEq)]
pub struct SupportEstimate {
    pub volume: f64, pub on_plate_volume: f64, pub on_part_volume: f64,
    pub footprint_area: f64,                 // area of grid cells with any counted gap
    pub cell: f64,                           // cell actually used (≥ requested)
    pub rays: u32,
    pub method: SupportMethod,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SupportMethod { Columns, FaceCentroids }

#[derive(Clone, Debug, PartialEq)]
pub struct OverhangMetrics {
    pub overhang_area: f64,
    pub overhang_projected_area: f64,
    pub contact_area: f64,
    pub footprint_area: f64,
    pub height: f64,                         // z extent of the part (excl. elevation)
    pub island_count: usize,
    pub stable: Option<bool>,
    pub com_margin: Option<f64>,             // mm, signed (negative = tips over)
    pub support: Option<SupportEstimate>,
    pub approximate: bool,
}

#[derive(Clone, Debug)]
pub struct OverhangReport {
    pub transform: Transform,                // the T analysed
    pub face_class: Vec<FaceClass>,          // len == faces
    pub down_angle: Vec<f64>,                // ψ per face, rad ∈ [0, π]
    pub islands: Vec<VertexId>,              // sorted
    pub metrics: OverhangMetrics,
}

/// Classification only: O(F), parallel, no rays. Used for coarse live updates.
pub fn classify_faces(m: &IndexedMesh, t: &Transform, opts: &OverhangOpts, ctx: &JobCtx) -> Result<(Vec<FaceClass>, Vec<f64>), AmError>;
/// Full analysis; `s` is the body's MeshSpatial (body-local, MESH-03).
pub fn analyze_overhang(s: &MeshSpatial, t: &Transform, opts: &OverhangOpts, ctx: &JobCtx) -> Result<OverhangReport, AmError>;
/// Area-weighted per-vertex severity ∈ [0,1] (0 = fine, 1 = horizontal ceiling) for RND-08 per-vertex overlays.
pub fn vertex_severity(m: &IndexedMesh, r: &OverhangReport, critical_angle: f64) -> Vec<f64>;
/// Severity of one face from its down angle: clamp((cos ψ − cos α)/(1 − cos α), 0, 1).
pub fn severity(down_angle: f64, critical_angle: f64) -> f64;
/// Uniforms for the S10 overhang shader, in body-local space (f32 conversion happens in amg-ui).
pub struct OverhangShaderParams { pub build_dir_local: DVec3, pub cos_critical: f64, pub contact_plane: (DVec3, f64), pub contact_tolerance: f64 }
pub fn shader_params(t: &Transform, z_min: f64, opts: &OverhangOpts) -> OverhangShaderParams;
// Added in AM-02 (additive): the per-face rule shared with S10, a settings resolver,
// OverhangReport::z_min (input of shader_params) and AmError::InvalidOption.
pub fn classify_face(normal: DVec3, build_dir: DVec3, cos_critical: f64, height: f64, contact_tolerance: f64) -> FaceClass;
impl OverhangOpts { pub fn from_settings(s: &AnalysisSettings, m: &Machine) -> Self; }
pub const ANGLE_GUARD: f64 = 1e-12;   // Overhang ⇔ c > cos α + ANGLE_GUARD
pub const LINEAR_GUARD: f64 = 1e-9;   // mm: contact slab, island ties, coincident ray hits

// ───────────────────────── amg_am::printability (AM-07) ─────────────────────────
pub const DEFAULT_WALL_FACTOR: f64 = 2.0;                 // k
pub const DEFAULT_MAX_ROWS: u32 = 4096;                   // scan rows per layer and direction
pub const BRIDGE_DIRECTIONS: [f64; 4] = [0, π/4, π/2, 3π/4]; // + each component's principal axes
pub const BRIDGE_ANCHORED_SHARE: f64 = 0.5;
#[derive(Clone, Debug, PartialEq)]
pub struct PrintabilityOpts {
    pub nozzle: f64, pub wall_factor: f64, pub min_feature: f64,
    pub layer_height: f64, pub first_layer_height: f64,
    pub raster: f64 /* ≤ 0: nozzle / 4 */, pub max_rows: u32,
    pub thickness: amg_mesh::ThicknessOpts,
}
impl PrintabilityOpts {
    pub fn for_machine(m: &Machine) -> Self;           // FFF: first nozzle + layer heights; resin: pixel pitch
    pub fn thin_wall_threshold(&self) -> f64;          // max(k × nozzle, min_feature)
    pub fn small_feature_area(&self) -> f64;           // min_feature²
}
#[derive(Clone, Debug, PartialEq)]
pub struct ThinWalls { pub threshold: f64, pub thin_vertices: usize, pub thin_area: f64, pub min: Option<f64>, pub thinnest: Option<VertexId> }
impl ThinWalls { pub fn flagged(&self) -> bool; }
pub fn thin_walls(m: &IndexedMesh, field: &ThicknessField, threshold: f64) -> ThinWalls;
pub struct Region { pub outer: usize, pub holes: Vec<usize>, pub area: f64, pub centroid: DVec2, pub bounds: (DVec2, DVec2) }
pub struct Layer { pub z: f64 /* plane, mid-layer */, pub bottom: f64, pub loops: Vec<Vec<DVec2>>, pub regions: Vec<Region>, pub open_chains: usize }
pub struct SlicedPreview { pub z_min: f64, pub z_max: f64, pub layers: Vec<Layer> }
pub struct SmallFeature { pub first_layer: u32, pub last_layer: u32, pub min_area: f64, pub position: Point3 }
pub struct LayerIsland { pub layer: u32, pub z: f64 /* layer bottom */, pub area: f64, pub position: Point3 }
pub struct Bridge { pub layer: u32, pub z: f64, pub length: f64, pub direction: f64, pub ends: [Point3; 2], pub area: f64 }
pub struct LayerChecks { pub small_features: Vec<SmallFeature>, pub islands: Vec<LayerIsland>, pub bridges: Vec<Bridge> /* longest first */, pub raster: f64 }
pub struct PrintabilityReport {
    pub transform: Transform, pub thickness: Arc<ThicknessField>, pub thin_walls: ThinWalls,
    pub layer_count: usize, pub z_range: (f64, f64),
    pub small_features: Vec<SmallFeature>, pub islands: Vec<LayerIsland>, pub bridges: Vec<Bridge>,
    pub raster: f64, pub open_chains: usize, pub timings: [Duration; 3] /* thickness, slice, layers */,
}
impl PrintabilityReport { pub fn max_bridge(&self) -> Option<&Bridge>; pub fn approximate(&self) -> bool; }
/// Slices at mid-layer with `amg_mesh::section` on per-layer sub-meshes (faces bucketed by z).
pub fn slice_preview(m: &IndexedMesh, t: &Transform, opts: &PrintabilityOpts, ctx: &JobCtx) -> Result<SlicedPreview, AmError>;
pub fn check_layers(p: &SlicedPreview, opts: &PrintabilityOpts, ctx: &JobCtx) -> Result<LayerChecks, AmError>;
/// `thickness`: the cached MESH-11 field of the body (placement-free), else computed on `s` (`gpu` if given).
pub fn check_printability(s: &MeshSpatial, t: &Transform, opts: &PrintabilityOpts, thickness: Option<Arc<ThicknessField>>, gpu: Option<&Gpu>, ctx: &JobCtx) -> Result<PrintabilityReport, AmError>;
pub fn check_mesh_printability(m: Arc<IndexedMesh>, t: &Transform, opts: &PrintabilityOpts, ctx: &JobCtx) -> Result<PrintabilityReport, AmError>;

// ───────────────────────── amg_am::resin (AM-15) ─────────────────────────
pub const DEFAULT_DRAIN_DIAMETER: f64 = 3.0;              // mm
pub const DEFAULT_MAX_GRID_ROWS: u64 = 2_000_000;         // grid rows over all layers (cell grows past it)
pub const MIN_ROWS_PER_LAYER: u64 = 32;
pub const MIN_REGION_CELLS: u64 = 8;                      // smaller pockets are raster noise
pub const PLATE_SEAL_TOLERANCE: f64 = 1e-3;               // mm: lowest point ≤ this → on the plate
pub const MAX_DRAIN_SUGGESTIONS: usize = 64;
#[derive(Clone, Debug, PartialEq)]
pub struct ResinOpts { pub layer_height: f64, pub pixel_size: DVec2, pub min_island_pixels: u32, pub drain_diameter: f64, pub cell: f64 /* ≤ 0: pixel pitch */, pub max_grid_rows: u64 }
impl ResinOpts { pub fn for_machine(m: &Machine) -> Self; /* min_island_pixels = ⌈min_feature² / pixel area⌉ */ pub fn coarse(&self) -> Self; }
pub struct LayerArea { pub z: f64 /* layer bottom */, pub area: f64, pub sealed_area: f64 }
pub struct PeakArea { pub layer: u32, pub z: f64, pub area: f64, pub loops: Vec<Vec<DVec2>> }
pub struct SuctionCup { pub layers: (u32, u32), pub z_range: (f64, f64), pub volume: f64, pub peak_area: f64, pub peak_layer: u32, pub position: Point3 }
pub struct TrappedVolume { pub volume: f64, pub z_range: (f64, f64), pub position: Point3 }
pub struct DrainHole { pub position: Point3, pub direction: DVec3, pub wall: f64, pub diameter: f64 }
pub struct Cavity { pub volume: f64, pub z_range: (f64, f64), pub lowest: Point3, pub drain: Option<DrainHole>, pub vent: Option<DrainHole> }
pub struct ResinIsland { pub layer: u32, pub z: f64, pub area: f64, pub pixels: u32, pub position: Point3, pub too_small: bool }
pub struct ResinGrid { pub cell: f64, pub size: [u32; 2], pub layers: u32, pub spans: usize, pub origin: DVec2 }
pub struct ResinFaces { pub suction: Vec<u32>, pub trapped: Vec<u32>, pub cavity: Vec<u32> }   // sorted face ids
pub struct ResinReport {
    pub transform: Transform, pub layer_height: f64, pub z_range: (f64, f64), pub on_plate: bool,
    pub layers: Vec<LayerArea>, pub peak: Option<PeakArea>,
    pub suction_cups: Vec<SuctionCup> /* largest peak area first */, pub trapped: Vec<TrappedVolume>, pub cavities: Vec<Cavity> /* largest first */,
    pub islands: Vec<ResinIsland>, pub faces: ResinFaces, pub grid: ResinGrid, pub open_chains: usize,
    pub timings: [Duration; 3] /* slice, grid + floods, islands + drains + faces */,
}
impl ResinReport { pub fn peak_area(&self) -> f64; pub fn suction_volume(&self) -> f64; pub fn trapped_volume(&self) -> f64;
                   pub fn small_islands(&self) -> impl Iterator<Item = &ResinIsland>; pub fn approximate(&self) -> bool;
                   pub fn score_terms(&self, part_volume: f64) -> ResinScoreTerms; }
/// Resin terms of the orientation score (note §5.3): peel = peak / V^(2/3), suction = V_suction / V, trapped = V_trapped / V.
pub struct ResinScoreTerms { pub peel: f64, pub suction: f64, pub trapped: f64, pub cavities: u32 }
impl ResinScoreTerms { pub fn score(&self, w: &ResinWeights) -> f64; }
pub struct ResinWeights { pub peel: f64, pub suction: f64, pub trapped: f64 }
pub const RESIN_PRESET_WEIGHTS: ResinWeights = ResinWeights { peel: 0.5, suction: 2.0, trapped: 1.0 };
pub fn check_resin(s: &MeshSpatial, t: &Transform, opts: &ResinOpts, ctx: &JobCtx) -> Result<ResinReport, AmError>;
pub fn check_mesh_resin(m: Arc<IndexedMesh>, t: &Transform, opts: &ResinOpts, ctx: &JobCtx) -> Result<ResinReport, AmError>;
/// For AM-04: the item rotated by `rotation`, at `elevation`, checked with `opts.coarse()`.
pub fn resin_orientation_terms(s: &MeshSpatial, rotation: DQuat, elevation: f64, opts: &ResinOpts, ctx: &JobCtx) -> Result<ResinScoreTerms, AmError>;

// ───────────────────────── amg_am::orient (AM-04, AM-13) ─────────────────────────
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OrientWeights { pub support_volume: f64, pub overhang_area: f64, pub height: f64, pub contact: f64, pub cosmetic: f64, pub staircase: f64,
                           #[serde(default)] pub peel: f64, #[serde(default)] pub suction: f64, #[serde(default)] pub trapped: f64 } // AM-04: AM-15 resin terms
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum OrientPreset { MinSupport, MinHeight, SurfaceQuality, Resin }
impl OrientPreset {
    pub const ALL: [OrientPreset; 4];
    pub fn weights(self) -> OrientWeights;
    pub fn label(self) -> &'static str;                     // "Minimise supports", …
    pub fn description(self) -> &'static str;
    pub fn default_for(m: &Machine) -> OrientPreset;        // Resin on resin machines, else MinSupport
}

#[derive(Clone, Debug)]
pub struct OrientOpts {
    pub weights: OrientWeights,
    pub analysis: OverhangOpts,              // support: Some(..) required
    pub sphere_samples: u32,                 // 1024 (4096 "thorough")
    pub hull_poses: bool,                    // true for on-plate technologies
    pub normal_clusters: u32,                // 10
    pub refine_top_k: u32,                   // 8
    pub refine_min_step: f64,                // 0.25° in rad
    pub n_results: u32,                      // 5
    pub cosmetic_faces: Vec<FaceId>,
    pub volume: Option<BuildVolume>,         // fit guard
    pub elevated: bool,                      // resin: no stable-pose restriction
    pub backend: ComputeBackend,             // Cpu until AM-13 (Gpu → InvalidOption)
    pub elevation: f64,                      // AM-04: lowest point above the plate (resin supports)
    pub resin: Option<ResinOpts>,            // AM-04: options of the peel/suction/trapped terms
}
impl OrientOpts {
    pub fn new(preset: OrientPreset, analysis: OverhangOpts) -> Self;
    /// On-plate → hull poses; resin → elevated at the default elevation, `resin` set for the Resin preset; volume = Some.
    pub fn for_machine(m: &Machine, settings: &AnalysisSettings, preset: OrientPreset) -> Self;
    pub fn thorough(self) -> Self;                          // 4096 sphere samples
}
#[derive(Clone, Debug, PartialEq, Default)]
pub struct OrientTerms { pub support: f64, pub overhang: f64, pub height: f64, pub contact: f64, pub cosmetic: f64, pub staircase: f64, pub guards: f64,
                         pub peel: f64, pub suction: f64, pub trapped: f64 }
impl OrientTerms {
    pub fn weighted(&self, w: &OrientWeights) -> f64;       // the score
    pub fn breakdown(&self, w: &OrientWeights) -> Vec<(&'static str, f64)>; // weighted parts for the UI
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CandidateSource { Axis, StablePose, NormalCluster, Sphere, Refined, Given }
#[derive(Clone, Debug)]
pub struct OrientResult { pub rotation: DQuat, pub score: f64, pub terms: OrientTerms, pub metrics: OverhangMetrics,
                          pub build_dir: DVec3 /* body-local, up */, pub source: CandidateSource }
/// Results sorted by score (best first), distinct by ≥ 2°. Deterministic.
pub fn optimize_orientation(s: &MeshSpatial, opts: &OrientOpts, gpu: Option<&Gpu>, ctx: &JobCtx) -> Result<Vec<OrientResult>, AmError>;
/// Scores `rotation` as given (bit-identical AM-02 metrics to `analyze_overhang` at the same placement).
pub fn score_orientation(s: &MeshSpatial, rotation: DQuat, opts: &OrientOpts, ctx: &JobCtx) -> Result<OrientResult, AmError>;
// helpers (AM-04)
pub fn rotation_for(d_local: DVec3) -> DQuat;               // shortest arc d → +Z
pub fn rotation_keeping_yaw(current: DQuat, d_local: DVec3) -> DQuat; // UI apply: shortest turn from `current`
pub fn build_dir_of(rotation: DQuat) -> DVec3;              // R⁻¹·Z
pub fn axis_directions() -> [DVec3; 6];
pub fn resin_search_opts(o: &ResinOpts) -> ResinOpts;       // 4× layer and cell during the search
pub mod sphere { pub fn fibonacci_sphere(n: u32) -> Vec<DVec3>; }
/// Mesh data prepared once for many directions (tests, benches, brute-force references).
pub struct OrientScorer<'a>;
impl<'a> OrientScorer<'a> {
    pub fn new(s: &'a MeshSpatial, opts: &OrientOpts, ctx: &JobCtx) -> Result<Self, AmError>;
    pub fn closed(&self) -> bool; pub fn reference_volume(&self) -> f64; pub fn reference_contact_area(&self) -> f64;
    pub fn stable_pose_dirs(&self, max: usize) -> Vec<DVec3>;
    pub fn placement(&self, rotation: DQuat) -> Placement;
    pub fn score_dir(&self, d: DVec3, ctx: &JobCtx) -> Result<(f64, OrientTerms), AmError>;           // full resolution, no resin terms
    pub fn score_dir_bounded(&self, d: DVec3, bound: f64, ctx: &JobCtx) -> Result<(f64, bool), AmError>; // false: ≥ bound, support pass skipped
}
pub const GUARD_PENALTY: f64 = 100.0; pub const MIN_CONTACT_AREA: f64 = 1.0; pub const STAIR_RANGE: (f64, f64) = (0.02, 0.999);
pub const SCREEN_RAYS: u32 = 4096; pub const MAX_HULL_POSES: usize = 64; pub const RESIN_COVERAGE: u32 = 64;
pub const SEED_SEPARATION: f64 /* 10° */; pub const RESULT_SEPARATION: f64 /* 2° */; pub const REFINE_START_STEP: f64 /* 4° */;

// ───────────────────────── amg_am::arrange (AM-05) ─────────────────────────
pub const DEFAULT_ROTATION_STEP: f64 /* 15° */; pub const MAX_HULL_VERTICES: usize = 24; pub const SPACING_SEGMENTS: usize = 16;
pub const DEFAULT_SPACING_FFF: f64 = 6.0; pub const DEFAULT_SPACING_RESIN: f64 = 3.0; pub const MAX_YAWS: usize = 360;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Align { #[default] Centre, FrontLeft }
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ArrangeOrder { #[default] AreaDescending /* ties by key */, Given /* reference runs */ }
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeOpts { pub spacing: f64, pub margin: f64 /* bed edges + keep-outs */, pub rotation_step: Option<f64> /* rad; None = keep yaw */,
                         pub overflow: bool /* new plates */, pub align: Align, pub order: ArrangeOrder }
impl Default for ArrangeOpts { /* 6 mm, margin 0, 15°, overflow, Centre, AreaDescending */ }
impl ArrangeOpts { pub fn for_machine(m: &Machine) -> Self; /* resin: 3 mm */ pub fn yaws(&self) -> Vec<f64>; }
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeItem { pub key: u64, pub hull: Vec<DVec2> /* footprint hull at the current placement, plate frame */ }
impl ArrangeItem { pub fn from_mesh(key: u64, m: &IndexedMesh, p: &Placement) -> Self; }
#[derive(Clone, Debug, PartialEq)]
pub struct Placed { pub key: u64, pub plate: usize /* 0 = target, 1.. = new */, pub yaw: f64, pub translation: DVec2,
                    pub centre: DVec2 /* = new Placement::xy */, pub hull: Vec<DVec2> }
impl Placed { pub fn placement(&self, base: &Placement) -> Placement; /* rot_z(yaw)·R, xy = centre, z kept */ }
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeResult { pub placed: Vec<Placed>, pub unplaced: Vec<u64>, pub plates: usize, pub utilisation: f64 }
impl ArrangeResult { pub fn on_plate(&self, plate: usize) -> impl Iterator<Item = &Placed>; pub fn overflowed(&self) -> usize; }
/// Convex-NFP bottom-left fill over yaw steps, first fit over plates, overflow, alignment (note §4.1).
/// `fixed`: footprints that stay on the target plate. Deterministic; parallel over yaws only.
pub fn arrange(items: &[ArrangeItem], volume: &BuildVolume, fixed: &[Vec<DVec2>], opts: &ArrangeOpts, ctx: &JobCtx) -> Result<ArrangeResult, AmError>;

// ───────────────────────── amg_am::supports (AM-08) ─────────────────────────
pub const MAX_BRANCH_ANGLE: f64;   // 50°: branches never lean more, whatever α is
pub const DEFAULT_MAX_POINTS: u32; // 20 000: the spacing grows past it
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SupportStyle { Resin, Fff }
#[derive(Clone, Debug, PartialEq)]
pub struct RaftOpts { pub thickness: f64, pub margin: f64 }
#[derive(Clone, Debug, PartialEq)]
pub struct TreeOpts {
    pub style: SupportStyle, pub critical_angle: f64, pub contact_tolerance: f64,
    pub spacing: f64, pub tip_radius: f64, pub tip_length: f64, pub contact_gap: f64, pub contact_depth: f64,
    pub branch_radius: f64, pub max_radius: f64, pub base_radius: f64, pub base_height: f64,
    pub clearance: f64, pub min_height: f64, pub max_merge_distance: f64,
    pub raft: Option<RaftOpts>, pub sides: u32, pub max_points: u32,
}
impl TreeOpts {
    pub fn resin(critical_angle: f64, contact_tolerance: f64) -> Self;            // Lychee/Chitubox medium, raft
    pub fn fff(critical_angle: f64, contact_tolerance: f64, layer_height: f64) -> Self; // Orca/Prusa organic
    pub fn for_machine(m: &Machine, s: &AnalysisSettings) -> Self;
    pub fn branch_angle(&self) -> f64;              // min(α, MAX_BRANCH_ANGLE)
    pub fn radius_for(&self, tips: u32) -> f64;     // min(branch_radius·√n, max_radius)
}
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum PointKind { Overhang, Region, Island }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportPoint { pub contact: Point3, pub axis: Vec3, pub face: Option<FaceId>, pub kind: PointKind, pub node: u32 }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum Unsupported { NoRoomForTip, Blocked }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnsupportedPoint { pub contact: Point3, pub face: Option<FaceId>, pub kind: PointKind, pub reason: Unsupported }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Foot { Plate { base_radius: f64 }, Part { face: FaceId, point: Point3, normal: Vec3 } }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TreeNode { pub position: Point3, pub radius: f64, pub tips: u32, pub down: Option<u32>, pub foot: Option<Foot> }
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SegmentKind { Tip, Branch, Base, FootTip }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment { pub a: Point3, pub b: Point3, pub ra: f64, pub rb: f64, pub kind: SegmentKind }
impl Segment { pub fn angle_from_vertical(&self) -> f64; }
#[derive(Clone, Debug, PartialEq, Default)]
pub struct SupportStats {
    pub points: usize, pub unsupported: usize, pub no_room: usize, pub blocked: usize, pub near_plate: usize,
    pub contacts: usize, pub part_feet: usize, pub plate_feet: usize, pub merges: usize,
    pub volume: f64 /* mm³, raft included, joint spheres not */, pub raft_volume: f64, pub length: f64,
    pub max_angle: f64, pub triangles: usize, pub spacing: f64, pub timings: [Duration; 3] /* points, tree, mesh */,
}
#[derive(Clone, Debug)]
pub struct SupportTree {
    pub transform: Transform, pub opts: TreeOpts, pub ground: f64 /* 0 or the raft top */,
    pub points: Vec<SupportPoint>, pub unsupported: Vec<UnsupportedPoint>, pub nodes: Vec<TreeNode>,
    pub raft: Option<Vec<DVec2>>, pub raft_skipped: bool, pub elevated: bool,
    pub mesh: IndexedMesh /* preview, plate frame, closed parts */, pub stats: SupportStats,
}
impl SupportTree {
    pub fn segments(&self) -> Vec<Segment>;
    pub fn foot_of(&self, p: &SupportPoint) -> Option<(u32, Foot)>;
    pub fn export_mesh(&self) -> IndexedMesh;       // tips pushed contact_depth into the part
}
/// Support points → tips → highest-first merge sweep within the β cone → raft → mesh (note §3.4).
/// Deterministic across runs and thread counts; cancellable.
pub fn generate_supports(m: &IndexedMesh, t: &Transform, opts: &TreeOpts, ctx: &JobCtx) -> Result<SupportTree, AmError>;

// ───────────────────────── amg_am::handoff (AM-06) ─────────────────────────
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum DetectSource { Registry, KnownDir, Path, User }
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SlicerInstall { pub kind: SlicerKind, pub exe: PathBuf, pub version: Option<String>, pub source: DetectSource }
/// Registry (HKLM/HKCU Uninstall, cfg(windows) via `winreg`), well-known dirs, PATH. Sorted, de-duplicated.
pub fn detect_slicers() -> Vec<SlicerInstall>;
/// Extract an existing .exe path from a registry DisplayIcon/InstallLocation value; handles
/// `"D:\X\D:\X\app.exe"`, trailing `,0` icon indices and quotes.
pub fn parse_registry_exe(value: &str) -> Option<PathBuf>;

#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum HandoffFormat { ThreeMf, Stl }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlicerConfig { pub kind: SlicerKind, pub exe: PathBuf, pub args: Vec<String> /* "{file}" placeholder; default ["{file}"] */, pub format: HandoffFormat }

pub struct HandoffItem { pub name: String, pub mesh: std::sync::Arc<IndexedMesh>, pub transform: Transform /* body-local → plate */, pub filament: Option<u8>, pub color: Option<Rgba8> }
pub struct HandoffPlate<'a> { pub design_name: String, pub plate_name: String, pub machine: &'a Machine, pub items: Vec<HandoffItem>, pub thumbnail_png: Option<Vec<u8>> }
#[derive(Clone, Debug)]
pub struct HandoffReport { pub path: PathBuf, pub objects: usize, pub triangles: usize, pub bytes: u64, pub millis: u32, pub warnings: Vec<String> /* AM-06 */ }

pub fn handoff_path(dir: &Path, design: &str, plate: &str, now: std::time::SystemTime, format: HandoffFormat) -> PathBuf; // sanitised, timestamped (AM-06: + `format`)
/// Writes atomically (tmp + rename) via amg_io; plate → slicer coords with `machine.volume.slicer_origin`.
pub fn export_plate(p: &HandoffPlate<'_>, format: HandoffFormat, flavor_for: SlicerKind, path: &Path, ctx: &JobCtx) -> Result<HandoffReport, AmError>;
/// Spawns detached; never waits. Returns the child pid.
pub fn launch(cfg: &SlicerConfig, file: &Path) -> Result<u32, AmError>;
/// Deletes all but the newest `keep` *.3mf/*.stl in `dir`.
pub fn prune_handoff_dir(dir: &Path, keep: usize) -> std::io::Result<usize>;

// ───────────────────────── errors ─────────────────────────
#[derive(Debug, thiserror::Error)]
pub enum AmError {
    #[error(transparent)] Mesh(#[from] amg_mesh::MeshError),
    #[error("export failed: {0}")] Io(String),                         // from amg_io error (S12 owns the type)
    #[error("invalid machine profile `{key}`: {reason}")] Machine { key: String, reason: String },
    #[error("cannot read profile {file}: {reason}")] Profile { file: PathBuf, reason: String },
    #[error("profile inheritance of `{preset}` is broken: {reason}")] Inherits { preset: String, reason: String },
    #[error("item transform is not rigid")] NotRigid,
    #[error("nothing to export: plate is empty")] EmptyPlate,
    #[error("slicer executable not found: {0}")] SlicerNotFound(PathBuf),
    #[error("could not start the slicer: {0}")] Launch(String),
    #[error("operation cancelled")] Cancelled,
}
impl From<amg_core::Cancelled> for AmError { fn from(_: amg_core::Cancelled) -> Self { AmError::Cancelled } }
impl amg_core::Diagnostic for AmError { /* hints: "Set the slicer path in Preferences → Manufacture" … */ }
```

```rust
// ───────────────────────── amg_features::am (AM-01, AM-06 glue) ─────────────────────────
use amg_doc::{BodyId, Command, Design, Evaluated, ExtKey, ExtRecord, ExtRegistration, MigrationError};
use amg_am::{machine::Machine, place::Placement, overhang::AnalysisSettings};

pub const PRINT_SETUP_KIND: &str = "am.print_setup";
pub const PRINT_SETUP_VERSION: u32 = 2;                     // 2 since AM-04 (cosmetic groups)

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct PlateId(pub u32);
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct ItemId(pub u32);

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlateItem { pub id: ItemId, pub body: BodyId, pub placement: Placement, pub filament: Option<u8>,
                       #[serde(default)] pub cosmetic: Vec<amg_features::mesh::MeshEntityRef> /* v2, AM-04 */ }
/// AM-04: the faces of the item's cosmetic groups (by group id, else fingerprint) and how many references only resolved by fingerprint / not at all.
pub fn resolve_cosmetic(item: &PlateItem, mesh: &IndexedMesh) -> CosmeticFaces;
pub struct CosmeticFaces { pub faces: Vec<FaceId>, pub by_fingerprint: usize, pub unresolved: usize }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plate { pub id: PlateId, pub name: String, pub items: Vec<PlateItem> }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PrintSetup {
    pub name: String,
    pub machine: Machine,                                   // snapshot
    pub settings: AnalysisSettings,
    pub plates: Vec<Plate>,                                 // ≥ 1
    pub active_plate: PlateId,
    pub next_plate_id: u32,
    pub next_item_id: u32,
}
impl PrintSetup {
    pub fn new(name: &str, machine: Machine) -> Self;       // one empty plate
    pub fn add_body(&mut self, plate: PlateId, body: BodyId, placement: Placement) -> ItemId;
    pub fn remove_item(&mut self, id: ItemId) -> bool;
    pub fn item_mut(&mut self, id: ItemId) -> Option<&mut PlateItem>;
    pub fn add_plate(&mut self, name: &str) -> PlateId;
    pub fn move_item(&mut self, id: ItemId, to: PlateId) -> bool; // AM-05: keeps id and data
    pub fn to_record(&self) -> ExtRecord;                   // deterministic JSON (BTreeMap order)
    pub fn from_record(r: &ExtRecord) -> Result<Self, AmFeatureError>;
    /// The one mutation path: whole-record replace.
    pub fn command(&self, key: ExtKey) -> Command { Command::SetExt { key, record: Some(self.to_record()) } }
}
pub fn delete_setup_command(key: ExtKey) -> Command;        // SetExt { record: None }
/// Lowest unused id among `am.print_setup` keys (needs S01 `Design::exts_of_kind`).
pub fn next_setup_key(d: &Design) -> ExtKey;
pub fn setups(d: &Design) -> Vec<(ExtKey, Result<PrintSetup, AmFeatureError>)>;

#[derive(Clone, Debug)]
pub enum ItemGeom { Mesh(amg_mesh::MeshBody), Unresolved(UnresolvedReason) }
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UnresolvedReason { BodyMissing, NotAMesh /* solid without tessellation (Phase 1), implicit */, Hidden }
pub struct ResolvedItem<'s> { pub item: &'s PlateItem, pub geom: ItemGeom, pub name: String, pub color: Option<amg_mesh::Rgba8> }
pub fn resolve_plate<'s>(s: &'s PrintSetup, plate: PlateId, d: &Design, e: &Evaluated) -> Vec<ResolvedItem<'s>>;
/// Effective transforms + meshes → hand-off input (skips unresolved, reports them).
pub fn handoff_plate<'s>(s: &'s PrintSetup, plate: PlateId, d: &Design, e: &Evaluated) -> (amg_am::handoff::HandoffPlate<'s>, Vec<(ItemId, UnresolvedReason)>);

#[derive(Debug, thiserror::Error)]
pub enum AmFeatureError {
    #[error("print setup record is invalid: {0}")] Decode(String),
    #[error("print setup v{0} is newer than supported")] TooNew(u32),
    #[error(transparent)] Am(#[from] amg_am::AmError),
}
inventory::submit! { ExtRegistration { kind: PRINT_SETUP_KIND, version: PRINT_SETUP_VERSION, migrate: migrate_print_setup } }
pub fn migrate_print_setup(from: u32, v: serde_json::Value) -> Result<serde_json::Value, MigrationError>; // v1→v2: items gain `cosmetic: []`
```

`amg-ui::am` exposes no API to other crates. It registers commands `am.new_setup`,
`am.add_bodies`, `am.place_face_down`, `am.drop`, `am.move_rotate`, `am.centre`,
`am.overhang_toggle`, `am.auto_orient`, `am.arrange`, `am.send_to_slicer`, `am.export_3mf`,
`am.edit_machine` (AM-16), `am.printability_toggle` (AM-07) and `am.supports_toggle` (AM-08)
with the UI-02 registry.
`am.arrange` opens the Arrange dialog since AM-05.

**Expected from other specs** (requests, not edits; listed in the refinement report):
- **S01:** `Design::exts_of_kind(&self, kind: &str) -> impl Iterator<Item = (&ExtKey, &ExtRecord)>`
  (additive). `ExtChanged` on `SetExt` (already in DOC-09).
- **S07:** none new. Uses `IndexedMesh::{face_normal, face_area, aabb, signed_volume,
  content_hash}`, `MeshBody::{spatial, analysis}`, `MeshSpatial::{ray_cast, ray_cast_all}`,
  `AnalysisReport::is_watertight`, `wall_thickness` (AM-07), `section` (AM-05/07), and
  `FaceGroups` + `fit_primitive` info for `pick_plane_normal`.
- **S10 (RND-08):** an "overhang" overlay mode on a body instance. Uniforms (f32, body-local):
  `build_dir`, `cos_critical`, `contact_plane: vec4`, `contact_tolerance`, and three colours
  (supported / overhang ramp / contact). It uses the flat face normal (`primitive_index` →
  normal buffer, or screen-space derivative). It must pass the AM-02 golden classification file.
  Also: an optional **per-face scalar or class buffer** indexed by `primitive_index` (S07
  guarantees face order), so the exact CPU classes can be shown after the job.
- **S10 (RND-03/07):** non-pickable helper scene items (a mesh with flat colour and alpha, and
  polyline sets with colour and width) for the plate, grid, volume box and exclude areas; plus
  a per-instance tint (red for out-of-volume).
- **S12 (IO-03/IO-04):** a 3MF writer API that takes several objects with build-item transforms,
  object names, a per-object extruder (filament slot), an optional per-triangle extruder
  (painting, P1), object colour, unit = mm and a plate thumbnail. It also needs
  `SlicerFlavor::{Core, Orca, Prusa}`, which adds the metadata OrcaSlicer 2.4 reads for
  per-object extruder and keeps positions. Phase 1 needs per-object extruders and positions;
  plate assignment and project settings are IO-04. Sketch:
  ```rust
  pub struct Model3mf { pub objects: Vec<Object3mf>, pub items: Vec<BuildItem3mf>, pub metadata: Vec<(String, String)>, pub thumbnail_png: Option<Vec<u8>> }
  pub struct Object3mf { pub name: String, pub mesh: Arc<IndexedMesh>, pub extruder: Option<u8>, pub tri_extruder: Option<Vec<u8>>, pub color: Option<Rgba8> }
  pub struct BuildItem3mf { pub object: usize, pub transform: Transform, pub plate: Option<u32> }
  pub enum SlicerFlavor { Core, Orca, Prusa }
  pub fn write_3mf<W: Write + Seek>(m: &Model3mf, flavor: SlicerFlavor, w: W, ctx: &JobCtx) -> Result<(), IoError>;
  pub fn write_stl<W: Write>(meshes: &[(&IndexedMesh, Transform)], binary: bool, w: W, ctx: &JobCtx) -> Result<(), IoError>;
  ```
- **S15 (CMP-01):** sort, prefix scan, segmented reduce and atomic counter buffers (AM-13).
- **S17 (MAT-01):** optionally, `PhysicalMaterial::am: Option<AmProps { technology, critical_overhang_angle: Option<Angle>, min_wall: Option<f64> }>`
  to default α per material (PLA vs PETG vs resin). P1, not blocking.
- **S11:** a Manufacture workspace slot in the workspace switcher (UI-01), and the
  preferences page "Manufacture" (UI-11, P1) for slicer paths and the hand-off directory.
  Phase 1 keeps these in an `amg-ui::am` settings dialog.

## Work packages
WPs are ≈ 1–3 days each. Times are on the reference machine, release build, 8+ cores. AM-01..09
keep their IDs (several re-scoped). AM-10..16 are new. "Test set" = `testdata/am/` (see
Testing).

| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| AM-01 | `amg-am::machine` (`Machine`, `BuildVolume`, `MachineLibrary`, TOML (de)serialisation, built-ins: Ender-3 V3 KE, Ender-3 V3 KE KCM 4-slot, ELEGOO Mars 3 Pro, generic FFF 220³, generic MSLA) + `amg-features::am` `PrintSetup` record, registration, `next_setup_key`, `setups` | DOC-05, DOC-07, FND-03 | P0 | Done | 1. Every built-in profile validates, and TOML round-trip is lossless (proptest over random valid `Machine`s). 2. An invalid user TOML gives a `LoadWarning` naming file and field, and the library still loads. 3. A `PrintSetup` with 2 plates and 3 items round-trips `to_record`/`from_record` and a `.amg` save→load→save with byte-identical `design.json`. 4. `SetExt` edits undo/redo to equal records. 5. A v0 fixture record is rejected with `TooNew`/`Decode` (no panic). 6. `next_setup_key` never reuses a deleted key within a session. |
| AM-03 | `amg-am::place`: `Placement`/`ZMode`, `effective_transform`, `face_down_rotation`, `rotate_about_build_axis`, `centre_on_plate`, `pick_plane_normal`, `check_fit` (hull vs bed polygon, excludes, height), `hulls_overlap`, `build_volume_geometry` | AM-01, MESH-01 | P0 | Done | 1. For 1 000 random rotations of corpus meshes: min z after `effective_transform` = elevation ± 1e-9 mm, and the footprint-AABB centre = `xy` ± 1e-9 mm. 2. Face-down on each face of a cube and of a tessellated 12-gon prism puts that face's normal at −Z within 1e-12 rad, with the anti-parallel case covered. 3. `check_fit` matches brute-force vertex containment on 200 random placements over rect, non-convex polygon and circle beds with excludes, and reports `max_outside_xy` within 1e-6 mm. 4. Modifying the mesh (scale 1.1 about an off-centre point) keeps the item on the plate at the same `xy`. 5. `effective_transform` + `check_fit` on 1 M tris < 15 ms; `footprint_hull` 1 M < 40 ms. |
| AM-02 | `amg-am::overhang`: `classify_faces`, `analyze_overhang` (column support estimate + centroid fallback, islands, contact, stability), `vertex_severity`, `shader_params`, golden classification file for S10 | MESH-02, MESH-03, AM-03 | P0 | Done | 1. Golden tests in `tests/golden/am/` reproduce note §3.3: T-shape and shelf volumes within 0.5 % at 0.25 mm cells; the sphere cap area, projected area and support volume converge (error at least halves per 4× triangles / ½ cell, < 1 % at 320 k tris and 0.1 mm); the cube cases are exact (1e-9). 2. Strict-threshold behaviour at α = 45° vs 46° on the edge-balanced cube. 3. Rotation about Z by 37° changes area metrics by < 1e-9 relative and support volume by ≤ the documented cell bound. 4. An open mesh gives `approximate = true` with `FaceCentroids`. 5. `overhang_classes.toml` (5 000 cases) is generated and checked. 6. Results are identical across 1/4/16 threads. 7. Benchmarks: `classify_faces` 1 M tris < 15 ms; `analyze_overhang` 1 M tris with default support (≤ 512² rays) < 300 ms, coarse (≤ 128² rays) < 40 ms. |
| AM-06 | Slicer hand-off library: `detect_slicers` (registry via `winreg`, known dirs, PATH), `parse_registry_exe`, `SlicerConfig`, `export_plate` (via IO-03, 3MF/STL, slicer-origin offset, atomic write), `launch` (detached), `prune_handoff_dir`; `amg-features::am::handoff_plate` | AM-03, IO-11, IO-04 | P0 | Done (Done-when 3 Orca GUI/Chitubox check pending owner) | 1. `parse_registry_exe` handles the owner's `D:\OrcaSlicer\D:\OrcaSlicer\orca-slicer.exe`, quoted paths and `,0` suffixes (unit fixtures). 2. Exported 3MF of a 3-item plate (two filament slots) re-imported through IO-03 gives the same plate-frame vertex positions within 1e-6 mm, names and extruders. 3. **Manual check (documented in PR):** on the owner's machine, one click opens the file in OrcaSlicer 2.4.0 with all items at the Amalgam plate positions (± 0.1 mm, read off the Orca object list), assigned to the right filament slots on the KCM preset, without a re-arrange prompt. The same file opens in Chitubox, and the chosen Chitubox format (3MF or STL) is recorded in the Refinement log. 4. A missing exe gives `SlicerNotFound` with a hint. 5. Export + spawn of a 1 M-tri plate < 3 s, and the UI is not blocked (runs as a job). |
| AM-11 | `amg-ui::am` workspace (Phase 1): Manufacture workspace, setup browser, machine picker (library + user dir), add/remove bodies, plate scene with build-volume helper geometry, Place-on-plate face pick, Drop, Move/Rotate numeric dialog, Centre, out-of-volume tint + message, settings dialog (slicer path, hand-off dir), Send to Slicer / Export 3MF buttons | AM-01, AM-03, AM-06, UI-02, UI-03, UI-04, UI-10, RND-03, RND-07 | P0 | Done (Done-when 5 Orca GUI check pending owner) | 1. Every command listed under Interfaces is reachable from the toolbar and S-key search, and each edit is one undo entry. 2. Picking a face of an imported STL puts it on the plate. 3. An item moved out of the volume turns red with a size message. 4. No frame > 16 ms in the tracing profile while placing a 1 M-tri body. 5. A manual Phase 1 script (open STL → new setup on Ender-3 V3 KE KCM → place face down → Send to Slicer) passes on 3 corpus models. |
| AM-12 | `amg-ui::am` overhang overlay + metrics panel: RND-08 overhang mode driven by `shader_params`, coarse/fine CPU analysis jobs with cancel-and-supersede, per-face class buffer after the fine job, island markers, per-item/plate metrics, α/contact settings in the setup | AM-02, AM-11, RND-08 | P0 | Done (GUI screenshot check pending owner) | 1. Rotating a 1 M-tri item (numeric dialog with live preview) keeps the overlay in sync every frame. Coarse metrics update ≥ 10 Hz, fine metrics arrive < 500 ms after release, and no frame > 16 ms. 2. The overlay and the CPU class buffer agree on ≥ 99.9 % of faces of the test set (headless comparison once RND-09 exists; until then a screenshot in the PR). 3. With the overlay on, a 5 M-tri mesh orbits at ≥ 60 fps (vision budget, S10 bench). 4. Changing α updates colours immediately and metrics within 500 ms. |
| AM-10 | Profile import: `SlicerDataDirs::discover`, Orca JSON with `inherits` chain (user/system/install roots), Chitubox `.cfgx`, PrusaSlicer INI; `orca_process_critical_angle`; "save as user profile" in the AM-11 machine picker | AM-01, AM-11 | P1 | Done | 1. Fixture copies of the Orca system + user KE/KCM presets (committed under `testdata/am/profiles/`, values only, no personal G-code) resolve to 220 × 220 × 240 (user override) and 4 filament slots. 2. Abstract presets (`instantiation: false`) are not listed; a cycle and a missing parent each give an `Inherits` warning. 3. The Chitubox fixture gives the Mars 3 Pro values (143.43 × 89.60 × 175, 4098 × 2560). 4. A Prusa INI fixture parses `bed_shape`/`max_print_height`. 5. On the owner's machine `discover()` finds all three dirs (manual, PR). |
| AM-04 | Orientation optimisation, CPU reference: stable hull poses, normal clusters, Fibonacci candidates, pattern-search refine, score terms + presets, fit guard, cosmetic face groups (setup record v2 + migration), Auto-Orient dialog in `amg-ui::am` showing the top 5 | AM-02, AM-12, MESH-16 | P1 | Review | On the test set (≥ 25 models: synthetic brackets/bridges/mushrooms/T/L/overhang ladders + corpus models): 1. The chosen score is ≤ the best of the 6 axis-aligned orientations ("manual" baseline) on 100 % of models and ≥ 10 % lower on ≥ 40 %. 2. Within 2 % of a brute-force 16 384-direction optimum on ≥ 90 %. 3. Deterministic (same output across runs and thread counts). 4. 100 k tris < 2 s, 1 M tris < 20 s (CPU, Min-support preset). 5. v1 setup records migrate to v2 on load. |
| AM-13 | Orientation GPU scoring: per-direction classification dispatch, A-buffer support-volume pass, CMP-01 reductions; `ComputeBackend::Gpu/Auto` | AM-04, CMP-01, FND-09 | P1 | Todo | GPU support volume within 1 % of CPU at equal cell size on the test set, and the same best orientation on ≥ 95 % (ties within 0.5 % excepted). 1 M tris, 1 024 candidates + refine < 5 s on the RTX 5060 Ti. CPU fallback is used when there is no adapter (WARP test in CI). |
| AM-05 | Arrange (2D): convex-hull footprints + spacing, convex NFP bottom-left-fill with 15° yaw steps, overflow to new plates, "Arrange" command | AM-03, AM-11 | P1 | Review | 1. 50 random corpus items on the KE bed: no overlaps (SAT, spacing ≥ requested − 1e-6), all inside the volume, and plate utilisation within 15 % of an offline best-of-1000-random-orders reference. 2. Deterministic. 3. 100 items < 2 s. |
| AM-07 | Printability FFF/general: thin walls (MESH-11 vs nozzle/min feature), small features, layer islands and max bridge from a sliced preview (`section` per layer), report + overlay | AM-02, MESH-11, MESH-09 | P1 | Done | Synthetic cases: a 0.6 mm wall on a 0.4 mm nozzle profile (k = 2) is flagged and a 1 mm wall is not; a floating island at 10 mm is reported at the right layer ± 1; a 30 mm bridge measures 30 ± layer width. A 1 M-tri model at 0.2 mm layers < 10 s as a cancellable job. |
| AM-15 | Printability resin: trapped volumes / suction cups (voxel flood fill along −d), drain-hole suggestions for enclosed cavities, per-layer cross-section area plot + peak, minimum island size vs pixel grid | AM-02, MESH-09 | P1 | Done | An upside-down cup (open towards the plate) is reported with its volume within 2 %. A hollow sphere has one enclosed cavity and a suggested hole at its lowest point. The cross-section area of a 20 mm cylinder equals π·10² ± 0.5 % per layer. Results feed the Resin orientation preset. 1 M tris at 0.05 mm layers < 15 s (job). |
| AM-08 | Support preview (tree): support points from AM-02 (overhang sampling + islands), downward merging within the α cone, resin tips + raft, preview mesh + volume/contact count, optional "export with supports" for resin | AM-02, AM-15 | P1 | Review | On the test set (FFF on the plate, resin lifted with a raft) every support point that gets a tip is connected to the plate, raft or part; points without support are counted by reason (no room for a tip / blocked), listed in the Plate panel and marked in the viewport. No branch exceeds α from vertical, and preview supports do not intersect the part (MESH-19 check). The tree's support **envelope** (the AM-02 column integral at the tree's points, on the faces AM-02 counts) is within 2× of the AM-02 estimate, and the material volume is shown next to the estimate. 100 k-tri model < 3 s. *(Amended 2026-12-04 with the coordinator, see the Refinement log: a tree's material is 0.03–0.7× AM-02 by design, and AM-02 does not count the bottom of a lifted resin part.)* |
| AM-17 | AM-02 support estimate for lifted (resin) items: count the downward bottom faces of an elevated item (today `Contact`, never counted) as needing support down to the raft/plate, so the estimate, Auto-Orient's resin scoring and the AM-08 comparison cover the bottom of a lifted part | AM-02, AM-08 | P1 | Todo | On the AM-08 resin test set the envelope/estimate ratio stays within [0.5, 2] on every model, including the ones AM-02 gives 0 today (L bracket, wedge, stairs, cup, cone, cylinder, corpus 58879/71711/78736/122866/204953) and the ones it undercounts (corpus 51490: tree material 11.0×, 73156: 44.5× the estimate). AM-02 goldens for on-plate items unchanged. |
| AM-14 | 3D packing for SLS (voxel height-field first-fit decreasing) | AM-05 | P3 | Todo | 30 random corpus parts in a 150³ volume: no voxel overlap at a 1 mm grid plus spacing, packing density ≥ 15 %, deterministic. |
| AM-09 | Metal PBF distortion simulation (inherent strain): layer activation on voxel FE, strain calibration per material, distortion field overlay, recoater collision warning | FEM-04, CMP-05, AM-02 | P3 | Todo | Cantilever benchmark (NIST AM-Bench-style geometry) distortion within 15 % of the published value; 1 M voxels < 5 min (vision topopt budget class). |
| AM-16 | Editable machine settings (owner 2026-11-28): in the machine picker, edit a machine's build volume (x, y, z), bed origin and slot count, saved as a user profile (built-ins stay read-only; editing one saves a copy), so values such as the KCM bed (built-in 220 × 220 vs the owner's Orca preset 200 × 220) can be tweaked | AM-10, AM-11 | P1 | Done | 1. Editing a built-in machine's bed size saves a user profile copy and the setup uses it; the built-in file is unchanged. 2. Invalid values (≤ 0, non-numeric) are refused in the dialog with a message. 3. The edited profile round-trips through TOML and reloads after restart. 4. The plate scene and out-of-volume check use the edited size. |

AM-17 was requested by AM-08 (2026-12-04); its phase is the owner's call.

Phase placement for the new and re-scoped WPs is proposed in the Refinement log. The roadmap
is not edited here.

## Testing
- **Unit tests** per module, including all the analytic cases in note §3.3 and §4.
- **Golden geometry** in `tests/golden/am/` (via `amg-testkit`):
  - effective transforms;
  - overhang metrics (T, shelf, sphere convergence, cubes);
  - fit reports;
  - the `overhang_classes.toml` cross-check consumed by S10.
- **Property tests (`proptest`):**
  - placement invariants (on plate, anchor, rigidity);
  - yaw invariance of metrics;
  - `check_fit` vs brute force;
  - `hulls_overlap` vs polygon clipping brute force;
  - `Machine` TOML round-trip;
  - `PrintSetup` record round-trip.
- **Determinism:** analysis and orientation run on 1 and 16 rayon threads, and twice in a row,
  must give identical outputs.
- **Test set** `testdata/am/manifest.toml`, reusing the MESH-28 harness:
  - synthetic generators (T, L, shelf, bridge, mushroom, overhang ladder 10°–80°, cup,
    hollow sphere, brackets) with seed and parameters;
  - ≥ 15 corpus models;
  - profile fixtures (Orca / Chitubox / Prusa JSON/INI, with personal G-code stripped).
- **Manual hand-off check** (AM-06, AM-11): scripted steps, results recorded in the PR.
  Automating the slicer GUI is out of scope.
- **Benchmarks (`criterion`, FND-08):**
  - `classify_faces`, `analyze_overhang` (coarse/fine), `effective_transform`, `check_fit`;
  - orientation at 100 k / 1 M;
  - export + spawn.

## Performance targets
Reference machine, release build. Inputs are displaced icospheres from the MESH-28 benchmark
generator. Anything above 16 ms runs as a job.

| Operation | 100 k tris | 1 M tris | Note |
|---|---|---|---|
| `classify_faces` | 2 ms | 15 ms | per-frame capable, but the overlay uses the shader |
| `analyze_overhang`, coarse (≤ 128² rays) | 8 ms | 40 ms | ≥ 10 Hz during drag |
| `analyze_overhang`, fine (≤ 512² rays) | 60 ms | 300 ms | on release |
| `effective_transform` + `check_fit` | 2 ms | 15 ms | |
| Overlay orbit, 5 M tris | ≥ 60 fps | | vision viewport budget (S10) |
| Orientation, CPU, Min-support | 2 s | 20 s | AM-04 |
| Orientation, GPU | 0.5 s | 5 s | AM-13 |
| Export plate + spawn slicer | 0.5 s | 3 s | AM-06; dominated by IO-03 |
| UI frame while any of the above runs | ≤ 16 ms | | vision budget |

## Open questions
1. **(owner, answered 2026-10-20)** Printers and slicers: FFF on a Creality Ender 3 V3 KE with
   an MMU mod (multi-material), and an MSLA resin printer. Slicers: OrcaSlicer (FFF) and Chitubox
   (resin).
   - AM-06 targets OrcaSlicer (multi-material 3MF) and Chitubox (STL/3MF + launch).
   - Multi-material 3MF export (per-body, later per-face filament) is a must-have for IO-03.
   - Resin checks and the resin support preview gain priority: AM-15 is new at P1, and AM-08
     moves from P2 to P1.
2. **(owner, new)** Please confirm the resin printer. The owner's Chitubox config contains an
   **ELEGOO Mars 3 Pro** (143.43 × 89.60 × 175 mm, 4098 × 2560 px). Built-in AM-01 profile:
   use it as the default resin machine? Is the MMU mod the **CoPrint KCM** (4 filament slots,
   one nozzle), as the owner's Orca preset "… - Connected KCM" suggests?
   *Default:* yes to both.
   **Resolved 2026-10-20 (owner, QUESTIONS #34):** yes to both (assumed; the owner may correct).
   Both ship as built-in AM-01 profiles.
3. **(owner, new)** Default critical overhang angle: 45° (DfAM rule, Fusion default; flags more
   faces than Orca will actually support) or 30° (OrcaSlicer's default `support_threshold_angle`,
   so "red" ≈ "Orca will add supports")?
   *Default:* 45° for analysis, with the imported Orca process value offered once AM-10 lands.
   **Resolved 2026-10-20 (owner, QUESTIONS #35):** 45°, as proposed.
4. Resolved: the angle convention follows Orca/Prusa ("slope from horizontal below α"), and the
   Cura conversion is documented (note §1.1).
5. Resolved: print setups are extension records with an embedded machine snapshot, not
   timeline features (S01 §11, ADR-014).
6. Resolved: Phase 1 hand-off is per-object filament slots. Per-face painting waits for IO-04
   and the S12 per-triangle extruder support (P1).
   Chitubox hand-off (QUESTIONS #32, owner, 2026-10-20): STL until the AM-06 manual 3MF check
   passes.
7. Resolved at implementation (AM-06 check, not an owner decision): whether Chitubox gets 3MF or
   STL, and which Orca 3MF metadata keeps positions and extruders. The result is recorded in
   the Refinement log.

## Refinement log
**2026-10-20 — S16 refinement (lane G agent).**

*Researched:*
- OrcaSlicer sources (AGPL-3.0, behaviour only):
  - `src/libslic3r/Orient.cpp` / `Orient.hpp`, the Tweaker-3 derivative: area-cumulation and
    hull candidates, appearance-face ×3 penalty, `ASCENT = cos(π − α)`, bottom/contour terms,
    `BOTTOM_MIN` guard;
  - `src/libslic3r/SLA/Rotfinder.cpp` (PrusaSlicer heritage): convex-hull rotations when on the
    floor, else a √N×√N grid over X/Y; per-face score `√A·(1 − ψ/π)³`; misalignment and
    Z-fit finders;
  - `PrintConfig.cpp`: `support_threshold_angle` default 30°, slope-from-horizontal convention.
- Tweaker-3 `MeshTweaker.py`: unprintability formula and evolutionary-fitted constants.
- Papers:
  - orientation and support volume: Ezair–Massarwi–Elber 2015 (GPU support volume,
    non-smooth); Zhang et al. 2015 (perceptual direction preference); Delfs et al. 2016
    (surface quality vs orientation); Pandey 2003 / Thrimurthulu 2004 (cusp height);
  - supports: Vaněk et al. 2014 and Schmidt–Umetani 2014 (tree supports);
  - arrange: Burke et al. 2007 (NFP);
  - Langelaar (AM filter, convention shared with S14).
- Slicer hand-off: OrcaSlicer CLI (`orca-slicer [input files…] [options…]`, official wiki).
- **Owner's machine, read-only inspection:**
  - OrcaSlicer 2.4.0, with its malformed registry entry;
  - the Orca data dir layout and `inherits` chain;
  - the user KCM preset (4 slots, 240 mm height);
  - Chitubox v1.2.0 / Basic 2.x `.cfgx` JSON with an ELEGOO Mars 3 Pro;
  - `.3mf` associated with Creality Print 7.1;
  - PrusaSlicer also present.
- Licences checked on crates.io: `winreg` 0.56.0 MIT; `toml` 1.1.8 MIT/Apache-2.0.

*Decided:*
- frames, anchor-based placement and the strict overhang rule (note §1);
- face classes, island detection and the shader parity file;
- the column support-volume method with on-part split, and the open-mesh fallback;
- 2-DOF orientation search with stable poses, clusters, Fibonacci sampling and pattern search;
- normalised score with presets;
- print setup as an extension record with a machine snapshot;
- the doc-facing types live in `amg-features::am`, so `amg-am` stays free of `amg-doc`;
- hand-off by executable path, detached spawn, hand-off directory;
- built-in profiles for the owner's printers.

*Changed WPs:*
- Re-scoped:
  - AM-01: machine library + setup record; deps +DOC-05, +FND-03;
  - AM-02: algorithm only; deps MESH-02 + MESH-03 + AM-03 (RND-08 moved to AM-12);
  - AM-03: algorithm only; deps AM-01 + MESH-01 (RND-03 moved to AM-11);
  - AM-04: CPU reference + UI; deps AM-02, AM-12, MESH-16 (CMP-01 moved to AM-13);
  - AM-05: 2D only; deps +AM-11;
  - AM-06: library + glue; deps +AM-03;
  - AM-07: FFF/general; deps +AM-02, +MESH-09;
  - AM-08: tree preview; P2 → **P1** (owner); deps +AM-15;
  - AM-09: deps +AM-02.
- New:
  - AM-10 profile import (P1);
  - AM-11 Phase 1 workspace UI (P0);
  - AM-12 overlay + metrics UI (P0);
  - AM-13 GPU orientation scoring (P1);
  - AM-14 SLS 3D packing (P3, split from AM-05);
  - AM-15 resin printability (P1, owner).
- Every WP has a measurable Done-when.
- Added Scope, Interfaces (concrete), Testing, Performance targets and Open questions.

*Roadmap phase-order notes* (roadmap not edited; proposals are in the report):
- Phase 1, lane G: AM-01, AM-02, AM-03, AM-06, **AM-11, AM-12** (new). All their deps are in
  Phase 0/1: DOC-05/07, MESH-01..03, IO-03, UI-02..04/10, RND-03/07/08.
- AM-10: Phase 1 if lane G has capacity, else Phase 3.
- Phase 3: AM-07, AM-15.
- Phase 4: AM-04, AM-13, AM-05; AM-08 moves Phase 5 → 4 (P1).
- Phase 6: AM-14 next to AM-09.
- Check: AM-04 needs MESH-16 (Phase 1) and AM-13 needs CMP-01 (Phase 2), so nothing is
  scheduled before its deps.

*Design note created:* `docs/notes/am-build-prep.md`.

### 2026-11-11 - AM-01 machine library and PrintSetup record

Landed in `amg-am` (`machine`, plus minimal `place::{Placement, ZMode}`, `overhang::AnalysisSettings`
and `AmError`) and `amg-features::am` (`PrintSetup` record).
- **TOML:** the `toml` crate already in the workspace (used by `amg-materials`, licence checked)
  with serde. The custom fast-path reader of `amg-materials` exists for a 1 000-material budget;
  machine files are tiny, so it is not reused. No new dependency, no `THIRD_PARTY.md` change.
  Wire format = the serde form of `Machine` (`key` and `source` optional in hand-written files:
  default key `user:<slug of name>`, default source `User { path: "" }`, overwritten by
  `load_user_dir`). `deny_unknown_fields` at the top level, so a typo gives a warning naming
  the field. f64 values round-trip exactly (proptest, 256 random valid machines of all
  technologies).
- **Built-ins** (`crates/amg-am/data/machines/*.toml`, `include_str!`): Ender-3 V3 KE (Creality
  specs: 220 x 220 x 240 mm, 0.4 mm nozzle, layer 0.1-0.35 mm), Ender-3 V3 KE KCM (same plus
  4 filament slots, one nozzle, owner decision QUESTIONS #34), ELEGOO Mars 3 Pro (ELEGOO specs:
  4098 x 2560 px, 35 um, layers 0.01-0.2 mm, 175 mm high; 143.43 x 89.60 mm = 4098/2560 px at
  35 um, also the owner's Chitubox config; some ELEGOO tables list 143.36, i.e. 4096 px, so the
  4098-px figure was kept for consistency with AM-10's test values), generic FFF 220^3 and
  generic MSLA (192 x 120 x 200 mm, 3840 x 2400 px, 50 um; neutral defaults, not a product).
  Resin critical angle default 30 deg and FFF 45 deg (open question 3 still with the owner;
  the field is per machine so it is a one-line change). Layer-height defaults are slicer-neutral
  choices (0.2 mm FFF, 0.05 mm resin).
- **`PrintSetup`** (`am.print_setup` v1) matches the Interfaces sketch. `from_record` rejects
  version 0 (`Decode`), versions above 1 (`TooNew`), wrong kind, bad JSON, duplicate or
  out-of-range ids, a missing active plate and an invalid machine snapshot.
- **Deviations / leftovers:**
  - `amg-doc` has no `ExtRegistration`, `inventory` table for ext kinds or
    `Design::exts_of_kind` yet. `setups()` filters `Design::exts()`; the version check and the
    `migrate_print_setup` hook (v1 = identity; AM-04 adds v1 to v2) run inside `from_record`.
    When amg-doc grows the registration, the `submit!` line is a one-liner (see Interface
    changes below).
  - `next_setup_key(d)` returns the key the next `Command::AddExt` will allocate (clone of
    `Design` + `new_ext_key`, cheap persistent maps). `SetExt` cannot create a record under a
    fresh key (`key.id >= next_id` is rejected), so creation is `PrintSetup::add_command()`
    (`AddExt`); edits use `command(key)` (`SetExt`). Keys come from the design's monotonic id
    counter, so a deleted key is never reused (tested, incl. undo).
  - `resolve_plate` / `handoff_plate` / `ItemGeom` are AM-06 glue and not part of this WP row.
  - `Placement` / `ZMode` / `AnalysisSettings` are only the stored data types and
    `AnalysisSettings::for_machine`; AM-02/AM-03 own the algorithms and may add fields to them
    (additive, `#[serde(default)]` needed for v1 records).
  - Byte-identical `design.json` is checked by serialising the `Design` (what `save` writes)
    before save and after save, load, save; the `.amg` zip itself carries timestamps.

### 2026-11-11 - AM-03 placement (amg-am::place)
- Landed: `effective_transform`, `face_down_rotation`, `rotate_about_build_axis`, `centre_on_plate`,
  `pick_plane_normal`, `footprint_hull`, `check_fit` + `FitReport`, `hulls_overlap`,
  `build_volume_geometry` + `BuildVolumeGeometry`. `Placement`/`ZMode` are unchanged (no serde
  change needed, existing records load). New dependency: `rayon` (already in THIRD_PARTY.md).
- Measured (1 003 520-tri sphere, release): `effective_transform` + `check_fit` 12.1 ms (< 15),
  `footprint_hull` 11.5 ms (< 40). `footprint_hull` drops points strictly inside the octagon of
  eight extreme points in parallel before the sort.
- Deviations / choices: circular beds use the exact circle (not the 128-gon) for the fit check;
  `max_outside_xy` along hull edges that cross a notch of a non-convex bed is found by sampling plus
  golden-section search; `hulls_overlap` falls back to the exact polygon distance when the SAT axis
  gap is below `gap` (corner-to-corner case); `face_down_rotation` does an exact half turn first when
  the face is within ~2.5 degrees of pointing up; plate slab is 2 mm thick, exclude slabs 0.2 mm
  (`PLATE_THICKNESS`, `EXCLUDE_THICKNESS`); grid lines lying exactly on a non-convex bed's inner
  boundary may be clipped short.
- Tests: `crates/amg-am/tests/place.rs` (corpus meshes skip LFS pointers unless
  `AMG_REQUIRE_TESTDATA=1`); bench `benches/place.rs` asserts under `AMG_STRICT_TIMING=1`.
- Leftover: `hits_exclude` uses a 1e-6 mm tolerance and convex-hull vs polygon tests; no new WPs.

### 2026-11-12 - AM-02 overhang analysis (amg-am::overhang)
- Landed: `classify_faces`, `analyze_overhang` (classes, ψ, metrics, islands, stability, support
  estimate), `severity`, `vertex_severity`, `shader_params`, plus `classify_face` (the per-face
  rule the S10 shader reproduces), `OverhangOpts::from_settings`, `OverhangReport::z_min` and
  `AmError::InvalidOption` (all additive, see Interfaces). `AnalysisSettings` unchanged, so v1
  setup records load as before. No new dependency.
- Golden files: `tests/golden/am/overhang_metrics.toml` (hand-written analytic values of note
  §3.3) and `tests/golden/am/overhang_classes.toml` (5 000 generated cases, 967 flagged
  near-threshold; regenerate with `AMG_BLESS=1`). The test also checks every non-flagged row
  through `classify_faces` on a one-face mesh and through an f32 emulation of the shader rule:
  0 disagreements (1 resp. 87 among flagged rows).
- Measured: T-shape 4 000 mm³ (all on plate), shelf 13 125 mm³ (all on part), areas exact;
  sphere r = 10 (UV, ring at 45°, contact tol 1e-6) relative errors cap/projected/volume:
  5 040 tris @ 0.8 mm 2.0e-3/1.3e-3/4.1e-3, 20 448 @ 0.4 4.9e-4/3.2e-4/1.0e-3, 82 368 @ 0.2
  1.2e-4/7.9e-5/2.6e-4, 330 624 @ 0.1 3.1e-5/2.0e-5/6.4e-5 (≈ 4× per step). Edge-balanced cube:
  α = 45° no overhang, α = 46° 200 mm², support 500 mm³ (1e-9), `stable = false`. T rotated 37°
  about Z: support Δ 4e-12 mm³ (bound √2·s·P·g_max = 566 mm³). Bench (1 003 520-tri sphere,
  16 threads, shared machine, criterion medians): `classify_faces` 5.2 ms; `analyze_overhang`
  coarse (14 760 rays) 30 ms, fine (234 220 rays) 60 ms (`benches/overhang.rs`).
- **Deviation from note §3.1 (support integration).** Sampling the column gap only at cell
  centres quantises the overhang boundary itself: even with the exact analytic sphere the
  midpoint sum has errors −3.9 %, +1.4 %, −1.0 %, +0.06 % at 0.8/0.4/0.2/0.1 mm, so the Done-when
  "error at least halves" cannot hold. The cell-centre rays now only record the up-facing (exit)
  heights of each column; each `Overhang` face is clipped to the cells it covers and its gap
  (face height − highest exit below it, else the plate) is integrated exactly per clipped
  piece. In a closed, oriented mesh every downward face is an entry, so this is the note's
  definition with an exact top and a per-cell sampled base. The GPU path (AM-13) can do the same
  with a depth-peeled exit buffer and rasterised overhang faces. `footprint_area` counts cells
  with any counted gap, as before.
- Other choices: strict rule with guards (`c > cos α + 1e-12`; contact `h ≤ tol + 1e-9 mm`) so
  that faces at exactly α (up to rounding, e.g. the edge-balanced cube) are self-supporting.
  Closedness is an own check (closed + oriented + positive volume: a counting sort of the edges
  by lower vertex, ≈ 5 ms at 1 M tris) instead of the ~100 ms `amg_mesh::analyze`; non-manifold
  vertices are not checked. The footprint hull is built from per-chunk hulls in parallel
  (≈ 4 ms vs 12 ms for `place::footprint_hull` on the 1 M sphere; same point set). Stability uses the hull
  of all vertices within the contact slab (so an item resting on an edge or vertex, which has no
  `Contact` faces, is reported `stable = false`, not `None`); a hull with < 3 points is never
  stable; `None` for open meshes or z_min above the contact tolerance. Islands: plateaus of
  vertices tied within 1e-9 mm count as one local minimum (reported by lowest index), so flat
  ceilings joined to lower geometry (T bar, shelf) are not islands. Columns start at the plate
  (z = 0) also for elevated items. Centroid fallback footprint = Σ area·c of overhang faces.
  `vertex_severity` gives 0 for non-`Overhang` faces (contact faces are not "severe").
- Tests: `crates/amg-am/tests/overhang.rs` (+ `tests/overhang_shapes`: box unions on a common
  grid, UV sphere); bench `benches/overhang.rs` asserts under `AMG_STRICT_TIMING=1`.
- Leftover: none blocking. AM-12 should take `cell ×2, ≤ 128² rays` for the coarse pass.

### 2026-11-23 - AM-06 slicer hand-off (amg-am::handoff, amg-features::am glue)
Status `Review`. Done-when 1, 2, 4, 5 are met with tests; 3 is the owner's manual check (fixtures generated, steps in `D:/coding/amalgam-handoff/AM-06.md`). Evidence: the same file.
- **Landed (`amg-am/src/handoff/{detect,export,launch}.rs`):**
  - `detect_slicers` / `detect_slicers_with(DetectOptions)` (registry via `winreg`, read-only `KEY_READ`, HKLM 64+32 and HKCU 64+32 Uninstall keys; well-known dirs under `%ProgramFiles%`, `%ProgramFiles(x86)%`, `%LOCALAPPDATA%\Programs`; `PATH`), sorted and de-duplicated by exe; `parse_registry_exe` (+ `_with` taking the existence test), `classify_name`, `classify_exe`.
  - `export_plate`, `handoff_path`, `default_handoff_dir`, `prune_handoff_dir`, `launch`, `SlicerConfig::new`, and the job pieces `send_to_slicer` / `SendToSlicerJob` (export, prune to 20, launch; one `amg-jobs` job, owns its data, cancel before launch starts nothing).
  - `amg-features::am`: `ItemGeom`, `UnresolvedReason`, `ResolvedItem`, `resolve_plate`, `handoff_plate` (effective transforms, names, appearance colour; hidden / missing / non-mesh items skipped and reported).
- **Dependency:** `winreg` 0.56.0 (MIT, already listed in THIRD_PARTY.md and cleared under ADR-012; `[target.'cfg(windows)'.dependencies]`, workspace pin added). Dev-only `tempfile` 3.27.0 in `amg-am` (already used by `amg-io`). No change to `amg-io`, so nothing to record under S12 Interface changes.
- **Done-when 1:** `registry_value_of_the_owner_and_other_forms` (11 forms incl. the doubled path, quotes, `,0` / `,-1`, arguments, upper case, forward slashes), `..._without_an_exe_or_file_gives_none`, `..._of_a_real_file_resolves`. The owner's real value was read from the registry: `OrcaSlicer` key, `DisplayIcon = D:\OrcaSlicer\D:\OrcaSlicer\orca-slicer.exe`, version 2.4.0; `AMG_REQUIRE_REGISTRY_ORCA=1` finds it. Pass.
- **Done-when 2:** `three_item_plate_round_trips_in_orca_flavour_with_filaments` (3 rotated cubes, two filaments 1/2/1, slicer origin (110, 110)): re-import through IO-03 gives plate-frame vertex positions within 1e-6 mm, names and extruders; the same for the core 3MF (Prusa/Chitubox/custom, filaments via `amg:filament`) and, to 1e-3 mm (f32), for the merged STL. Pass.
- **Done-when 4:** `a_missing_exe_gives_slicer_not_found_with_a_hint`: `SlicerNotFound(path)` with the hint "Set the slicer path in Preferences -> Manufacture"; through the job it fails before any file or directory is written. Pass.
- **Done-when 5:** `one_million_triangle_plate_sends_in_under_three_seconds` (1 003 520 tris, Orca flavour, stand-in process `cmd /C echo`): export + prune + spawn 0.32 s best of 3 (export 314 ms, 21.9 MB), `AMG_STRICT_TIMING=1`; budget 3 s, target 0.5 s. `send_job_exports_prunes_and_launches_without_blocking_the_caller` checks that `spawn` returns in < 50 ms and the caller polls while the job runs. Criterion bench `benches/handoff.rs`.
- **Orca CLI (no GUI):** `orca_cli_reads_the_hand_off_file` (`AMG_ORCA_SLICER`, skipped without it, `AMG_REQUIRE_ORCA=1` makes it required) on OrcaSlicer 2.4.0-alpha: `--info` lists 3 objects; the `--export-3mf` re-export keeps names, extruders 1/2/1 and every bounding-box centre to 0.000000 mm, **with `--arrange 0`**. Without it the CLI re-arranges the plate (centres move by tens of mm), so a CLI check must pass `--arrange 0`.
- **Deviations / choices:**
  1. `handoff_path` takes the `format` (the extension depends on it); `HandoffReport` has an extra `warnings: Vec<String>`.
  2. `ItemGeom::Mesh` holds `Arc<IndexedMesh>` (what `BodyGeom::Mesh` is today), not `MeshBody`.
  3. Validity policy is `Warn`, not the 3MF default `Require`: an open mesh is handed off with a warning in `HandoffReport::warnings` (slicers repair it); blocking on validity belongs to the export dialog (IO-15).
  4. PrusaSlicer gets the core 3MF until IO-12 (names, positions and filament metadata; no per-object extruders in Prusa's own metadata). Orca and Bambu Studio get the Orca flavour; Chitubox and custom the core 3MF; STL (`HandoffFormat::Stl`) is one merged binary STL.
  5. Orca flavour writes a colour/filament material only for items that have a filament (a colour alone would otherwise pick an extruder by slot order). One `<plate>` named after the plate is written; the IO-03 reader keeps `Scene::plates` only for projects with more than one plate, so the plate name is not re-read.
  6. `launch` uses `DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP`, null stdio, and a helper thread that only reaps the child; it returns the pid at once.
  7. `SlicerConfig::new(Chitubox)` defaults to STL until the owner's 3MF check (QUESTIONS #32); the format stays configurable.
  8. Detection: an `Uninstall.exe` `DisplayIcon` (CHITUBOX on the owner's machine) is not the slicer; its folder and `InstallLocation` are searched for the known exe names instead (`D:\CHITUBOX\CHITUBOX.exe` found).
- **Done-when 3 (pending owner):** fixtures in `D:/coding/amalgam-handoff/AM-06-fixtures/` (`AMG_AM06_FIXTURE_DIR=<dir> cargo nextest run -p amg-am --test handoff write_manual_check_fixtures`); steps in `D:/coding/amalgam-handoff/AM-06.md`. The Chitubox 3MF vs STL decision is recorded here after that check.
- **Leftovers:** Orca/Chitubox GUI check (item 3); `project_settings.config` filament colours are not written (IO-04 leftover), so Orca shows default filament colours; KCM preset selection is the user's in Orca (the file carries no preset); AM-11 wires `SendToSlicerJob` to the Send to Slicer button and the settings dialog (`detect_slicers`, `SlicerConfig`).

### 2026-11-23 - AM-11 Manufacture workspace (amg-ui::am)
Status `Review`. Done-when 1-4 are met with tests in `crates/amg-ui/tests/am_workspace.rs`. Done-when 5
passes automatically up to the hand-off file on 3 corpus models (OrcaSlicer CLI `--info` included).
The GUI step is the owner's manual check (steps in `D:/coding/amalgam-handoff/AM-11.md`).
- **Landed (`crates/amg-ui/src/am/`, replacing the `am.rs` stub):**
  - `mod.rs`: the *Manufacture* workspace, the ADDITIVE tab with groups Setup / Place / Analyse /
    Output, 13 commands and the shared helpers;
  - `layer.rs`: `AmLayer`, the plate scene as a document layer;
  - `dialogs.rs`: the New Setup machine picker, Add Bodies and Move/Rotate;
  - `tools.rs`: Place on Plate;
  - `output.rs`: Send to Slicer and Export Plate 3MF;
  - `settings.rs`: the Manufacture Settings dialog and its store;
  - `browser.rs`: the setup browser provider and the Plate panel.
- **Commands:**
  - All of the Interfaces list: `am.new_setup`, `am.add_bodies`, `am.place_face_down`, `am.drop`,
    `am.move_rotate`, `am.centre`, `am.overhang_toggle`, `am.auto_orient`, `am.arrange`,
    `am.send_to_slicer` and `am.export_3mf`.
  - Two more: `am.remove_items` and `am.settings`.
  - Overhang Analysis, Auto-Orient and Arrange are registered but disabled, with the reason
    "Arrives with AM-12 / AM-04 / AM-05".
  - Every edit is one `SetExt` in one `CommitBatch` (New Setup: one `AddExt`).
- **Plate scene.** While the workspace is active:
  - the plate slab, the 10 mm grid, the volume edges and the keep-out areas are RND-07 overlays
    (`build_volume_geometry`, cached per volume);
  - the items of the active plate are drawn at their effective transforms, through a new per-body
    view override in the scene adapter (S11 Interface changes, 2026-11-23, AM-11). Every other
    body is hidden.
  - The effective transforms and `check_fit` run as one latest-wins job per change (cancel and
    supersede), so the UI thread never walks the vertices.
  - Out-of-volume items are tinted red. A label next to the item and a line in the Plate panel give
    the reason ("10.0 mm too tall", "25.0 mm outside the bed", "over a keep-out area").
  - The first frame in the workspace fits the camera to the build volume.
- **Active setup:** the one chosen in the browser (double-click or *Activate*) or in the Plate
  panel; without a choice, the newest. Commands act on the selected items. With nothing selected,
  Drop and Centre act on every item of the active plate, and Move/Rotate on the only one.
- **Place on Plate:**
  - a face pick (`EntityFilter::FACE`);
  - `pick_plane_normal` + `face_down_rotation` run as a job, because a face group of a 1 M-tri mesh
    can hold every face; the result is one `SetExt`;
  - `z` stays on-plate with its elevation, and the tool finishes after the pick.
- **Move/Rotate:**
  - absolute x and y (the footprint centre) and the elevation (or the fixed z);
  - rotate Z, tilt X and tilt Y, applied to the current rotation about plate axes, in the order
    tilt Y, tilt X, rotate Z;
  - a live preview through `AmLayer::preview` (the fit job runs on the preview placement); OK
    commits.
- **Send to Slicer / Export 3MF:**
  - The UI thread only collects names, `Arc` meshes and placements. The effective transforms and
    `export_plate` / AM-06 `send_to_slicer` (prune to 20, detached launch) run in one job.
  - Without a configured slicer, the job runs `detect_slicers` and takes the machine's preferred
    slicer; failing that, Chitubox for resin and OrcaSlicer for FFF; failing that, the first one
    found.
  - Errors (`SlicerNotFound` with its hint) are toasts. Unresolved items are skipped with a warning
    toast.
- **Settings** (the Phase 1 stand-in for the UI-11 "Manufacture" page) live in `am-settings.json`
  in the config folder:
  - the slicer (kind, exe, args, format), or "detect at each send";
  - the hand-off folder (default: AM-06 `default_handoff_dir`);
  - the user machine folder (default: `<config>/Amalgam/machines`).

  *Detect installed slicers* runs `detect_slicers` as a job.
- **Machine picker:**
  - offers `MachineLibrary::builtin()` plus `load_user_dir(machines folder)`, and lists the load
    warnings;
  - preselects the KCM preset;
  - adds the selected mesh bodies to the new setup's plate at the bed centre.
- **Done-when 1 (pass).**
  - `every_command_is_on_the_additive_toolbar_and_in_s_key_search`: each command is in an ADDITIVE
    group, a search for its label returns it first, every keyword finds it, and S-key search runs
    New Setup.
  - `every_setup_edit_is_one_undo_entry`: New Setup, Add Bodies, Move/Rotate, Drop, Centre, Place on
    Plate and Remove are one undo entry each, and undo/redo restore equal records.
- **Done-when 2 (pass).** `picking_a_face_of_an_imported_stl_puts_it_on_the_plate` imports a tilted
  box as binary STL and clicks a face found by a CPU pick through that screen point. Afterwards:
  - the face's normal is at −Z (1e-9), the face is at z = 0 (1e-6) and the item's min z is 0
    (1e-9), with the anchor unchanged;
  - the scene shows the new transform, and leaving the workspace clears the overrides.
- **Done-when 3 (pass).** `an_item_moved_out_of_the_volume_turns_red_with_a_size_message`:
  - a 250 mm box on the 240 mm KCM gives "10.0 mm too tall";
  - Move/Rotate to x = 235 gives "25.0 mm outside the bed", in the live preview and after OK;
  - both instances are drawn in the tint (CPU scene backend) and the labels are drawn;
  - Centre clears it.
- **Done-when 4 (pass).** `timing_no_frame_over_16ms_while_placing_a_1m_tri_body` on 1 003 520 tris
  runs Place on Plate (pick), Drop, Centre, a 60-frame Move/Rotate live preview with a new placement
  every frame, and OK. Result: 236 frames, p50 0.64 ms, p99 1.05 ms, max 1.62 ms, 0 over 16 ms (test
  profile, optimized + debuginfo, shared machine). Asserted under `AMG_STRICT_TIMING=1`.
- **Done-when 5, automated part (pass on all 3).** `phase1_script_on_three_corpus_models` runs on
  thingi10k 132062, 37825 and 36371:
  - import the STL, New Setup on the KCM, Place on Plate by a face pick, Send to Slicer with a
    stand-in executable;
  - the hand-off 3MF re-imports with every vertex at its plate position;
  - with `AMG_ORCA_SLICER`, the OrcaSlicer 2.4 CLI `--info` lists the one object (CLI only).

  The GUI step (one click opens Orca with the item in place, on the KCM preset) is the owner's
  check.
- **Deviations / choices:**
  1. Move/Rotate and the other dialogs are `AppDialog`s (IO-15), not tools, so they can stay open
     next to the viewport and tests drive them through `dialog_mut`. Place on Plate is a tool
     because it needs picks.
  2. On a non-convex item, the picked face is turned down and the item dropped, but other geometry
     can be lower than the face (as with slicers' "lay on face"). The face is then horizontal but
     does not touch the plate.
  3. New items all start at the bed centre (Arrange is AM-05). Add Bodies skips bodies that are
     already on the plate.
  4. The setup browser shows in every workspace, because providers are not per workspace. Item rows
     select their body, and a non-mesh item gets a warning badge. Fit status shows only in the
     Plate panel, because providers see `CmdEnv`, not the layer.
  5. Enablement only sees `CmdEnv`, so it checks the newest setup. Actions use the active setup and
     explain with a toast when there is nothing to do.
  6. Several instances of one body (assemblies) all get the item transform. Phase 1 items are root
     bodies.
- **Leftovers (no new WPs):**
  - the owner's GUI check (Done-when 5);
  - thumbnails are not written (`thumbnail_png: None`);
  - not in this WP: a per-item filament assignment UI (the record field exists, and the slot shows
    in the browser) and "Update machine from library";
  - AM-10's "save as user profile" goes into this machine picker.

### 2026-11-23 - AM-12 overhang overlay and metrics (amg-ui::am)
Status `Review`. Done-when 1, 2 (CPU form, see below), 3 and 4 are met with tests and measured
numbers in `crates/amg-ui/tests/am_overhang.rs`. The screenshot / live-GPU look is the owner's check
(steps in `D:/coding/amalgam-handoff/AM-12.md`).
- **Landed (`crates/amg-ui/src/am/overhang.rs`, wired into `layer.rs`, `browser.rs`, `dialogs.rs`,
  `mod.rs`):**
  - *Overlay:* while Overhang Analysis is on, every plate item's `BodyView` carries
    `Shading::Analysis(Analysis::Overhang { .. })` built by `overlay_shading` from AM-02
    `shader_params`: build direction `R·d_local`, `α = acos(cos α)`, plate height = the contact
    plane's zero = the item's min z from the fit check, and the contact tolerance. The uniforms come
    from the same fit-check result as the drawn transform, so colours and position never disagree.
    α (also the live preview of Overhang Settings) changes only the instance record.
  - *Jobs:* `OverhangState` runs AM-02 `analyze_overhang` for the plate's mesh items as one
    latest-wins `amg-jobs` job:
    - coarse (cell ×2, ≤ 128² rays: `analysis_opts`) while an item's placement or the settings
      changed since the last frame;
    - fine (the setup's settings) once they held still for a frame.

    A newer input cancels a running fine job (counter `superseded`). A running coarse job younger
    than `COARSE_GRACE` (1 s) finishes, and the newest input runs next. `MeshSpatial` is built in the
    job on first use and cached per mesh (`Arc` identity).
  - *Class buffer:* the latest `ItemAnalysis` per item keeps the `OverhangReport`. Its `face_class`
    is the per-face class buffer; it also holds the metrics, islands, quality and run time.
  - *Island markers:* RND-07 points (9 px, magenta, always on top) at the island vertices, at the
    item's drawn transform.
  - *Metrics panel:* an Overhang section in the Plate panel with the toggle, Overhang Settings… and a
    "Selected item" / "Plate" scope:
    - item: area, projected area, contact, footprint, height, islands, support volume (on plate /
      on part, cell, rays) and stability;
    - plate: the sums over the items (`PlateMetrics`; tallest height, items that tip over);
    - coarse or approximate numbers are flagged, and a spinner shows while a job runs.
  - *Settings:* `OverhangSettingsDialog` (command `am.overhang_settings`, "Overhang Settings…" in the
    Analyse group): α in degrees, machine or explicit contact tolerance, support cell and max rays,
    with a live preview through `AmLayer::settings_preview`. OK is one `SetExt` (one undo entry).
  - `am.overhang_toggle` is now a `CmdAction::Toggle`, enabled when the plate has items. Its state is
    a session-wide view setting (`overhang::overlay_enabled`), because toggle getters see only
    `CmdEnv`, not the document layer.
- **Done-when 1 (pass).** `timing_rotating_a_1m_tri_item_keeps_the_overlay_in_sync`: a 1 003 520-tri
  ellipsoid, a 150-frame Move/Rotate drag with tilt and rotate Z changing every frame, app-sized job
  pools (test profile, optimized + debuginfo, shared machine, `AMG_STRICT_TIMING=1`).
  - The overlay's plate height equals the min z of the drawn transform on 150/150 frames.
  - Coarse metrics: 27 updates in 1.27 s = 21.2 Hz (max gap 84 ms, coarse job p50 34 ms).
  - Fine metrics 63 ms after release (fine job 30 ms).
  - 183 frames: p50 0.96 ms, p99 3.1 ms, max 3.3 ms, 0 over 16 ms.
  - Isolated job costs on the same mesh: coarse 30 ms, fine 31 ms (few support rays on this
    footprint), fit check 17 ms.

  `a_move_during_the_fine_pass_supersedes_it` checks that a move cancels a running fine job and
  that the stored result is for the newest placement.
- **Done-when 2 (pass, CPU form; RND-09 is not done).**
  `overlay_classes_agree_with_the_cpu_class_buffer_on_the_test_set` evaluates the RND-08 rule on the
  CPU in f32, exactly as the shader does (`shader_face_classes`: the instance record of the same
  uniforms, the flat world normal, the height at the face centroid). It compares that with the fine
  `face_class` buffer:
  - 458 564 / 458 884 faces agree (99.930 %);
  - over 11 meshes × 4 orientations, α ∈ {45°, 30°, 60°}: T + floating block, 100 k ellipsoid,
    tilted box and 8 thingi10k corpus models.

  The misses are AM-02 `Degenerate` faces (zero-area corpus triangles, which the shader colours from
  its f32 normal) and the contact band: AM-02 decides contact per face by its highest corner, the
  shader per fragment, so a face that straddles the slab top is partly contact on screen.
  `overhang_toggle_colours_items_runs_the_fine_analysis_and_marks_islands` checks the same through
  the app (instance shading vs class buffer: 100 % on the T + block) and that the class buffer
  equals a direct `analyze_overhang`. Owner check: a screenshot with the overlay on.
- **Done-when 3 (pass).**
  - GPU: `AMG_BENCH_FIELDS_ONLY=1 cargo bench -p amg-render --bench viewport` (RTX 5060 Ti / DX12,
    2560×1440, 4× MSAA, 600-frame orbit, 5 000 000 tris, overhang mode): wall p50 1.241 / p99
    1.343 ms, GPU p50 1.225 / p99 1.293 ms (≈ 745 fps at p99; +0.26 ms vs material).
  - UI side: `timing_orbiting_a_5m_tri_item_with_the_overlay_costs_no_vertex_work` (5 017 600 tris,
    240 orbit frames, overlay on): p50 0.45 ms, p99 0.84 ms, max 1.1 ms. No analysis job starts
    while orbiting, because the overlay is uniforms only.
- **Done-when 4 (pass).** `changing_alpha_recolours_at_once_and_fine_metrics_follow_within_500ms`
  (100 k ellipsoid, α 45° → 60° in Overhang Settings): the instance carries the new α 2 frames after
  the edit (the dialog draws after the layers). The fine metrics for 60° arrive after 16 ms
  (`AMG_STRICT_TIMING=1`). OK is one undo entry.
- **Deviations / choices:**
  1. The per-face class buffer is not shown on the GPU: RND-08 has no per-face buffer. The display
     stays the live shader, and the exact buffer lives on the CPU (metrics, markers, agreement
     check). Requested under S10 Interface changes (2026-11-23, AM-12); coordinator decision.
  2. In AM-02's convention a *larger* α flags more faces (`−n·d > cos α`); the dialog says so.
  3. AM-11's fit-check job now follows the same "let a young job finish" rule (`FIT_GRACE` =
     250 ms). Cancelling one per frame during a drag left the pool full of cancelled jobs and
     starved the coarse pass (0 coarse updates in 1.2 s before the change). AM-11's tests pass
     unchanged.
  4. Framework hooks (lane D, additive; S11 Interface changes 2026-11-23, AM-12): `BodyView::shading`,
     `InstanceDesc::shading` and `AppHarnessBuilder::job_threads`. With the harness's default
     2-thread pool the 1 M drag gives 5 Hz coarse, so the timing tests use the app's machine-sized
     pools.
  5. Coarse vs fine is decided per frame ("moving" = the input differs from the last frame), not by
     mouse state. So it works the same for the numeric dialog, a future drag gizmo and α edits.
  6. Results are cached by (mesh `Arc` identity, placement, settings), not by `content_hash`
     (Decision 4). A re-evaluated body with a new `Arc` is analysed again.
- **Leftovers (no new WPs):**
  - the GPU per-face class buffer (S10 request); with it, the fine classes can replace the live
    colours after release;
  - configurable overhang colours (RND-08 leftover);
  - the owner's screenshot of the overlay.

### 2026-11-28 - AM-10 slicer profile import (amg-am::import)
Status `Review`. Done-when 1-5 are met; evidence in `D:/coding/amalgam-handoff/AM-10.md`.
- **Landed:** `amg-am::import` (`mod.rs`, `orca.rs`, `prusa.rs`, `chitubox.rs`): `SlicerDataDirs`
  (`discover`, `discover_with`), `import_orca`, `import_prusa`, `import_chitubox`,
  `orca_process_critical_angle`; `MachineLibrary::save_user_new`; in the New Setup machine picker a
  **Save as User Profile** button (`NewSetupDialog::{save_as_user_profile, offer, save_message}`).
  Fixtures in `testdata/am/profiles/` (hand-written, values only). Slicer folders are only read.
- **Dependencies:** `serde_json` (already in the workspace; `THIRD_PARTY.md` row extended). INI is
  a few lines of own parsing; `.cfgx` is plain JSON, so no XML or zip.
- **Measured (owner's machine, read-only, 1 101 slicer files unchanged afterwards):** `discover()`
  finds `%APPDATA%\OrcaSlicer`, `%APPDATA%\PrusaSlicer` and
  `%LOCALAPPDATA%\chitubox2_0\Conf\MachineConfig`. Orca: 103 machines, 0 warnings, 0.74 s; the KCM
  user preset resolves to **200 x 220 x 240 mm**, 4 slots. Chitubox: ELEGOO Mars 3 Pro,
  143.43 x 89.6 x 175 mm, 4098 x 2560 px. PrusaSlicer: 0 machines (no printer or vendor presets
  are installed there).
- **Deviations / choices:**
  1. The owner's KCM preset now has a 200 mm wide bed; note §6.1 (2026-10-20) and Done-when 1 say
     220 x 220. The `orca/` fixture keeps the Done-when values, `orca-narrow/` has the current ones.
     The built-in KCM profile (220 x 220) is unchanged.
  2. Only presets in the data folders are listed (`user/*/machine`, `system/*/machine`); the install
     folder's several thousand profiles are read only to resolve a missing parent. A parent is looked
     up in user presets, then in the child's vendor, then anywhere (every vendor has its own
     `fdm_machine_common`).
  3. Slots = max(`nozzle_diameter` entries, `extruder_colour` entries). Nozzles collapse to one only
     with `single_extruder_multi_material = 1` and equal entries; the owner's KCM preset says `0`, so
     it imports with 4 nozzle entries.
  4. Printer presets have no layer height: 0.2 mm clamped into the min/max range (0 = automatic:
     0.07 mm and 0.75 x nozzle). Critical angle stays 45 deg (FFF) / 30 deg (resin).
  5. PrusaSlicer resin presets give a warning. A user preset file with a missing parent but complete
     values is imported with the `Inherits` warning; vendor and Orca presets are skipped.
  6. `orca_process_critical_angle` reads one JSON value; it does not follow `inherits`.
  7. "Save as user profile" never replaces a file (`-2`, `-3`, ...); `save_user` (AM-01) is unchanged.
- **Leftovers:** nothing in the UI runs the importers yet (this WP's UI scope was the save action
  only): the picker needs an "Import from slicers" action that runs `discover` + `import_*` as a job
  and calls `NewSetupDialog::offer` (proposed as a small new WP). Offering the Orca process angle in
  Overhang Settings (open question 3) belongs with it.

### 2026-11-28 - Owner decisions (machine settings)
- The KCM bed size differs between the built-in profile (220 x 220) and the owner's Orca preset (200 x 220). The owner wants it to be a setting that can be tweaked rather than a fixed choice: new WP **AM-16** (editable build volume, bed origin and slots in the machine picker, saved as a user profile), P1, Phase 2. The built-in stays 220 x 220 until then.

### 2026-11-28 - AM-16 editable machine settings
Status `Review`. Done-when 1-4 each have an `egui_kittest` test in
`crates/amg-ui/tests/am_machine_edit.rs`; validation and round trip also have unit tests in
`crates/amg-am/tests/machine_edit.rs`. Evidence in `D:/coding/amalgam-handoff/AM-16.md`.
- **Landed:** `amg-am::machine` (`edit.rs`: `MachineEdit`, `Machine::edited`, `MAX_EDIT_MM`,
  `profile_to_update`, `save_edited_profile`); `amg-ui::am` (`machine_edit.rs`: `MachineEditor`,
  `EditMachineDialog`, command `am.edit_machine` in the Setup group; "Edit Machine Settings…" in
  the New Setup picker; `AmLayer::drawn_volume`). No framework change, no new dependency.
- **Behaviour:**
  - Fields: bed X and Y (a round bed: diameter), height, bed origin X and Y
    (`BuildVolume::slicer_origin`), filament slots (FFF only). They are text fields; while one is
    invalid, OK is disabled and the reason is shown. Sizes must be > 0 and at most 10 000 mm (the
    plate grid is drawn every 10 mm), the origin within ±10 000 mm (zero and negative are valid),
    slots at least the nozzle count and at most 255.
  - Built-in and imported machines are saved as a new copy through AM-10's `save_user_new`
    (never replaces a file). A user profile is rewritten in place if its file still holds the
    machine being edited; if it changed, is gone or is outside the machine folder, a new copy is
    written. OK without a change writes nothing.
  - From the picker, the saved copy becomes the selected machine. From `am.edit_machine`, the
    active setup's machine snapshot is replaced in one undo entry, so the plate scene and fit
    check follow at once. Undo restores the snapshot; the profile file stays.
- **Deviations / choices:**
  1. `am.edit_machine` (active setup) goes beyond the picker in the WP row: setups hold a machine
     snapshot (Decision 3), so without it an existing setup could not use the edited size.
  2. Item placements are not moved when the bed changes; items that no longer fit turn red.
  3. In `am.edit_machine` the slot count cannot go below a slot a plate item uses.
  4. A shaped (polygon) bed outline cannot be edited; its height, origin and slots can. Keep-out
     areas are kept unchanged.
  5. Rewriting a user profile writes the normal TOML form, so hand-written comments are lost.
  6. The copy keeps the machine's name; the picker tells them apart by "(built-in)" / "(user)".
- **Leftovers (no new WPs):** renaming a profile, editing keep-out areas and "Update machine from
  library" for existing setups.

### 2026-11-30 - AM-07 printability checks (amg-am::printability, amg-ui::am)
Status `Review`. Every Done-when item has a test, with the measured numbers below; evidence in
`D:/coding/amalgam-handoff/AM-07.md`.
- **Landed (`crates/amg-am/src/printability.rs`):** `PrintabilityOpts` (+ `for_machine`,
  `thin_wall_threshold` = max(k × nozzle, `min_feature`), `small_feature_area` = `min_feature²`),
  `thin_walls`, `slice_preview`, `check_layers`, `check_printability`, `check_mesh_printability`
  and the report types (see Interfaces).
  - *Thin walls* reuse MESH-11 `wall_thickness_field` as is. The field is body-local and does not
    depend on the placement, so the caller passes a cached one; only a new mesh recomputes it.
  - *Sliced preview:*
    - planes at mid-layer: the first layer is `first_layer_height`, then `layer_height`, counted
      from the item's lowest point;
    - faces are bucketed once by the planes their z-range spans (counting sort);
    - each layer runs `amg_mesh::section` on the sub-mesh of its faces, in parallel;
    - closed loops are nested by even-odd depth into regions (outer + holes), so the loop
      orientation does not matter;
    - open chains are counted, and the report is then flagged `approximate`.
  - *Small features:* regions below `min_feature²`, merged across consecutive layers when their
    bounds overlap.
  - *Layer islands:* a region of layer i ≥ 1 with no overlap with layer i − 1. Overlap is first
    tested on scan rows (spacing `nozzle / 4`, at most 4 096 rows). Only when the rows find no
    overlap is it tested exactly on the polygons (vertex-in-region + edge crossings).
  - *Bridges:*
    - per row, `U = layer i − layer i−1`; each piece's ends are marked when they rest on the
      lower layer;
    - components are found by union-find over the rows;
    - a component bridges in a direction when ≥ 50 % of its span length rests on both ends;
    - its length is the longest such span in the shortest bridging direction;
    - directions are 0°/45°/90°/135° plus each component's two principal axes, so a bridge at
      any yaw is measured along its axis;
    - cantilevers (one end free) are not bridges.
  - Deterministic: layers run in parallel and are combined in order. Results are identical on 1
    and 4 threads.
- **UI (`crates/amg-ui/src/am/printability.rs`, wired into `layer.rs`, `browser.rs`, `mod.rs`):**
  - The *Printability Check* toggle (`am.printability_toggle`, Analyse group, icon
    `am-printability`) runs one latest-wins "Printability check" job for the plate once the
    items hold still.
    - A change while it runs cancels it (counter `superseded`). It never runs per drag frame.
    - The options come from the setup's machine.
  - `MeshSpatial` and the thickness field are cached per mesh, so a move only re-slices. The
    field runs on the renderer's GPU when there is one, as in MESH-11.
  - *Overlay:* the MESH-11 field through `LayerOut::body_fields`:
    - Viridis from the threshold up, thinner walls in `THIN_COLOR`;
    - the `amg-ui::mesh` legend in the Plate panel;
    - RND-07 markers, drawn while the item is still where it was checked: islands (orange),
      small features (yellow) and bridges (cyan lines, with a "Bridge 30.0 mm" label on the
      longest).
  - The Plate panel's Printability section lists, per item: thin walls, small features, islands
    (layer, z, area), the longest bridge and the slice stats.
- **Done-when 1 (pass).** Test `a_06mm_wall_on_a_04mm_nozzle_is_flagged_and_a_1mm_wall_is_not`: a
  20 × 10 fin on a base, tiled at 1 mm. With a 0.4 mm nozzle and k = 2 the threshold is 0.8 mm.
  - 0.6 mm fin: 420 thin vertices, thinnest 0.600 mm, thin area 403 mm² (the fin's two faces).
    Every thin vertex is on the fin.
  - 1 mm fin: 0 thin vertices, thinnest 1.000 mm.
- **Done-when 2 (pass).** Test `a_floating_island_at_10mm_is_reported_at_its_layer`: a block
  floating from z = 10, beside a block on the plate.
  - At yaw 0° and 37° there is exactly one island, at layer 50 (z 10.000, area 100 mm²).
  - With a first layer of 0.25 mm it is still layer 50, with bottom 10.05.
  - The T cantilever and a frame with a hole give no false islands. A block hanging in the
    frame's hole is one island.
- **Done-when 3 (pass).** Test `a_30mm_bridge_measures_30_within_a_line_width`: two pillars and a
  2 mm deck.
  - The bridge measures 30.0000 mm at layer 50 at yaw 0°, 30°, 37° and 90° (tolerance 0.4 mm).
  - A covered 30 × 10 pocket bridges its 10 mm side.
  - Small features: a 0.3 mm pin is one feature over layers 10..24 (0.090 mm²); a 1 mm pin is
    none.
- **Done-when 4 (pass).** A 1 M-tri model at 0.2 mm layers runs in < 10 s as a cancellable job.
  - Release, criterion (`cargo bench -p amg-am --bench printability`, CPU thickness, index built
    once):
    - benchmark sphere, 1 003 520 tris / 101 layers: **681 ms**;
    - the same mesh scaled ×5 in height (505 layers): **750 ms**;
    - with the cached field (a move): 35 ms / 151 ms.
  - As an `amg-jobs` job (test profile, `AMG_STRICT_TIMING=1`, index included): 0.88 s / 1.03 s.
    Cancel ends the job 13-16 ms after the request.
  - In the app (`AppHarness`, 1 M ellipsoid):
    - the report arrives 0.77 s after the toggle; 96 frames, max 2.5 ms;
    - a move re-checks in 0.05 s with the cached field;
    - a move during a check supersedes it.
- The golden file `tests/golden/am/printability_cases.toml` (8 hand-written analytic cases) is
  checked by `golden_printability_cases`.
- **Deviations / choices:**
  1. The thin-wall threshold is `max(k × nozzle, min_feature)`: the spec's "or" is read as the
     stricter of the two.
  2. Layers start at the item's lowest point, not at the plate. For on-plate FFF items these are
     the same.
  3. Islands and bridges are reported per layer (the first layer of each). Small features are
     merged over layers. Bridges shorter than one nozzle are not reported.
  4. While both toggles are on, the Overhang shading wins over the thickness field: there is one
     shading per instance, and `BodyView::shading` has priority over body fields.
  5. Results are cached by (mesh `Arc` identity, placement, options), as in AM-12.
- **Leftovers (no new WPs):**
  - editing k per setup (the machine defaults are used);
  - a per-layer preview slider;
  - the owner's screenshot of the overlay and the markers.

### 2026-12-02 - AM-15 resin printability (amg-am::resin, amg-ui::am)
Status `Review`. Every Done-when item has a test, with the measured numbers below; evidence in
`D:/coding/amalgam-handoff/AM-15.md`. Method: note §5.5.
- **Landed (`crates/amg-am/src/resin.rs`):** `ResinOpts` (+ `for_machine`, `coarse`),
  `check_resin`, `check_mesh_resin`, `resin_orientation_terms` and the report types (see
  Interfaces).
  - The item is sliced with the AM-07 preview at every resin layer; each layer is rasterised on
    square cells (cell centre inside = solid, like the LCD), cell = pixel pitch, grown so that
    rows × layers ≤ 2 M. A grid row is stored as its air spans, 6-connected across rows and
    layers, with one padding cell around the part.
  - *Suction cups* (PreForm "cups"): union-find over the air spans, adding layers bottom-up; air
    of the newest layer not connected to the outside (part, and the plate when the item sits on
    it) is sealed against the film. Per cup: volume, layer range, peak sealed area and where.
  - *Trapped resin* (the spec's "cups", open only towards the plate, "flood fill along −d"): a
    flood from the outside moving sideways and towards the plate only; air connected to the
    outside but not reached cannot drain while the part hangs. A pocket closed only by the
    plate is trapped resin, not a cavity.
  - *Enclosed cavities:* air with no connection to the outside, with a drain hole at the lowest
    point (ray cast on the MESH-03 index), drilled down when that path reaches outside air
    without hitting the plate, else sideways through the thinnest wall, plus a vent at the top.
  - *Cross-section per layer* from the exact section polygons, its peak and the peak outline.
  - *Islands at the pixel grid:* the AM-07 island test (refactored into the crate-internal
    `printability::layer_islands`; AM-07 output unchanged), every region of layer 0 too when the
    item is elevated, with the LCD pixels each lights; fewer than ⌈min_feature² / pixel area⌉
    (4 px on the Mars 3 Pro) is too small.
  - Faces bordering each finding are listed for the viewport. Deterministic (1 vs 4 threads
    identical).
- **UI (`crates/amg-ui/src/am/resin.rs`, wired into `layer.rs`, `browser.rs`, `mod.rs`):** with
  Printability Check on and a resin machine, one latest-wins "Resin check" job per plate (index
  cached per mesh, superseded by a change, never per drag frame) next to the AM-07 job.
  - *Viewport:* translucent always-on-top highlights (suction yellow, trapped blue, cavity red;
    one class per face: cavity > suction > trapped; ≤ 50 000 triangles per class, built in the
    job), drain and vent markers with a drill line and a "Drain Ø3.0 mm" label, magenta markers
    with the pixel count on islands too small for the grid, the peak layer outlined in orange.
  - *Plate panel:* a Resin block per item (suction cups, trapped resin, cavities with drain
    position / direction / wall, peak cross-section, islands, run time), the cross-section plot
    (area over z, sealed area in yellow, the peak marked, hover read-out) and a "Resin check… n %"
    spinner while the job runs.
- **Done-when 1 (pass).** `an_upside_down_cup_is_trapped_resin_with_its_volume_within_2_percent`
  (cup r 12 / 10 mm, 20 mm high, 2 mm floor, 256 segments; cavity π·10²·18 = 5 654.9 mm³):
  elevated 5 mm, trapped 5 654.4 mm³ (−0.01 %); on the plate, trapped and suction 5 654.4 mm³
  each; upright, a 5 654.4 mm³ suction cup and no trapped resin; sideways, neither. Golden file
  `tests/golden/am/resin_cases.toml` (6 cases).
- **Done-when 2 (pass).** `a_hollow_sphere_has_one_enclosed_cavity_and_a_drain_hole_at_its_lowest_point`
  (R 10 / r 8): one cavity of 2 144.1 mm³ (−0.03 %), drain at (69.993, 44.993, 7.0001) for the
  lowest point (70, 45, 7), straight down, wall 2.000 mm, vent at the top; on the plate the
  drain goes sideways near the bottom. A drilled hollow box has no cavity and no suction cup.
- **Done-when 3 (pass).** `the_cross_section_of_a_20mm_cylinder_is_pi_r2_within_half_a_percent_on_every_layer`:
  400 layers, worst 0.0025 % (= the 512-gon's own area error).
- **Done-when 4 (pass).** `the_resin_terms_prefer_the_orientation_without_cups`: the cup scores
  4.335 upright (suction 1.67), 2.668 upside down (trapped 1.67), 0.584 sideways with
  `RESIN_PRESET_WEIGHTS`; AM-04 adds these terms to the Resin preset (note §5.3). AM-04 is not
  done yet, so "feed" is the API and the test, not a wired preset.
- **Done-when 5 (pass).** 1 M tris at 0.05 mm layers < 15 s as a job
  (`timing_resin_1m_tris_at_005mm_layers_is_a_cancellable_job`, test profile, index included,
  `AMG_STRICT_TIMING=1`): benchmark sphere 1 003 520 tris / 404 layers **0.41 s**; ×5 tall
  (2 018 layers, cell 0.103 mm) **1.24 s**; hollowed (2 007 040 tris) **0.82 s**; cancel
  17.7 ms. In the app (`am_resin.rs`, app-sized pools, `AMG_STRICT_TIMING=1`): a
  hollowed benchmark sphere (2 007 040 tris, 411 layers) gives its resin result **1.84 s** after
  the toggle while the AM-07 check runs beside it; 311 frames p50 0.93 / p99 4.72 / max 7.55 ms;
  with the highlight shown (47 787 cavity triangles, thinned) p50 2.25 / p99 6.62 ms; the
  "Resin check…" spinner is shown while it runs; a move during the check supersedes it and the
  index is built once. Operations measured for busy feedback: the resin job (spinner + jobs
  panel); highlight and plot building run in the job, the per-frame overlay copy is bounded by
  the 50 000-triangle cap.
- **Deviations / choices:**
  1. Two cup notions are reported: suction cups (PreForm's sense, sealed against the film) and
     trapped resin (the spec's "open only towards the plate"). The Done-when's upside-down cup is
     trapped resin (and a suction cup too when it sits on the plate).
  2. A hollow part is also a suction cup while it prints; the drain at the lowest point breaks
     both.
  3. No new command: the resin checks run under Printability Check when the machine is resin.
  4. The LCD pixel grid is assumed aligned with the plate origin.
- **Leftovers (no new WPs):** wiring the terms into the Resin preset (AM-04); a "drill the
  suggested hole" action (needs a mesh boolean, S07); the owner's screenshot check.

### 2026-12-04 - AM-04 orientation optimisation, CPU reference (amg-am::orient, amg-ui::am)
Status `Review` (new UI). Every Done-when item has a test; evidence with all tables in
`D:/coding/amalgam-handoff/AM-04.md`. Method: note §5.
- **Landed:** `crates/amg-am/src/orient/` (`mod.rs` search, `eval.rs` scorer, `hull.rs`,
  `sphere.rs`), `amg-features::am` record v2 (`PlateItem::cosmetic`, `resolve_cosmetic`, the
  v1→v2 migration) and the Auto-Orient dialog (`amg-ui::am::orient`, command
  `am.auto_orient` enabled). Bench `crates/amg-am/benches/orient.rs`.
- **Search** (deterministic: ordered parallel collects, chunked sums, ties by candidate index,
  no RNG):
  1. Candidates in a fixed order: the 6 axis directions; ≤ 64 stable hull poses (quickhull,
     coplanar facets merged within 0.5°, a facet is stable when the centroid projects inside
     it); 10 normal clusters (area-weighted, icosphere level 4); the Fibonacci sphere (1 024,
     4 096 thorough).
  2. Screening at 2× the support cell (≤ 4 096 rays). Sphere samples run branch-and-bound
     against the 2k-th best fixed candidate: once the cheap terms reach the bound, the support
     pass is skipped.
  3. Pattern search (4 directions in the tangent plane, 4° → 0.25°, strict improvement) on the
     best 8 seeds ≥ 10° apart, at full resolution. It runs when the item is elevated or has no
     stable pose; on-plate items with stable poses already sit on exact optima (flat on a
     facet).
  4. Final full-resolution rescoring of the refined results, the best 2k screened candidates and
     the 6 axis directions. The result is therefore never worse than the best axis
     orientation, by construction. Results are distinct by 2°, best 5.
- **Score:** note §5.3 terms on precomputed face normals and areas. Support uses the AM-02
  column estimate (`support_columns_ext`, the same code as `analyze_overhang`). Cosmetic is
  overhang area on cosmetic faces plus support landing on them, divided by the cosmetic area.
  Stair-stepping is Σ A·|n·d| over 0.02 < |n·d| < 0.999, divided by the total area. Guards add
  +100 each: contact < 1 mm² (on-plate), **tips over** (on-plate, added: a pose that falls
  over is not a usable orientation), and does not fit the build volume in any yaw.
  `score_orientation` reproduces `analyze_overhang` metrics bit for bit.
- **Fit guard approximations:** height (+ elevation) against the volume; footprint as the hull
  of the projected vertices, tried at every hull-edge yaw plus a 1° sweep on rectangular beds,
  the enclosing radius on circular beds, the bounding rectangle of polygon beds. Keep-out areas
  are ignored (AM-05 places around them).
- **Resin preset:** the AM-15 terms (`resin_orientation_terms`, weights 0.5 / 2 / 1) are too
  expensive for every candidate (≈ 80 ms each at the given resolution on a small cup). They are
  scored at `resin_search_opts` (4× layer and cell, ≈ 6× cheaper, same terms within 0.1 % on the
  cup) on a diverse pool: the best 2k screened candidates ≥ 10° apart, 64 Fibonacci directions
  scored without a bound, and the axes. Seeds and refinement use the full score; the final
  ranking rescoring uses the given resin options. Without the pool the search never reached the
  sideways cup (the screened ranking ignores cups).
- **Test set** (`crates/amg-am/tests/orient.rs`, 48 models): 19 synthetic shapes (L and gusset
  brackets, T, shelf, bridge, mushroom, overhang ladder, arch, hook, leaning arm, wedge, frame,
  stairs, cup, cone, sphere, cylinder, tetrahedron, octahedron), each also in a seeded random
  rotation (an imported STL rarely arrives in its best pose), plus 10 closed corpus models
  (≤ 20 000 faces, scaled to ≤ 120 mm; parts under 20 mm, e.g. files in inches, scaled to
  40 mm). The brute force scores `fibonacci_sphere(16 384)` with the same scorer, bounded at
  best/1.02, so a direction is computed exactly whenever it could beat ours by more than 2 %.
- **Measured** (test profile):

  | Preset, machine | ≤ best axis | ≥ 10 % lower | within 2 % of brute force |
  |---|---|---|---|
  | Min supports, FFF (KCM) | 48/48 | 25/48 (52 %) | 47/48 (98 %) |
  | Min supports, elevated (Mars 3 Pro) | 48/48 | 24/48 (50 %) | 48/48 (100 %) |
  | Surface quality, FFF (KCM) | 48/48 | 24/48 (50 %) | 47/48 (98 %) |

  On the as-built models alone (CAD parts are mostly already axis-optimal), ≥ 10 % lower holds
  on 5–6 of 29; the rotated copies carry criterion 1b. The miss in both FFF rows is
  thingi10k-129924: the optimum is 1.7° off a stable pose (2.2 % / 7.9 % worse), and on-plate
  items are not refined off their poses.
  Determinism: 5 models, Min supports FFF and (on 2 models) Resin, rayon pools of 1, 4, 16 and
  16 threads, bitwise-identical results. Timing (benchmark sphere, Min supports FFF, index
  built beforehand): test profile 100 820 tris **1.25 s**, 1 003 520 tris **12.1 s**; release
  bench (median) **1.07 s** and **11.06 s**; the Resin preset at 100 k **5.66 s** (no budget).
- **UI:** the dialog runs the search and scores the current orientation in one `amg-jobs` job
  (index build, progress bar with the stage message and percentage, *Stop*, OK reads
  "Computing…" while it runs). It ranks 5 results with the score, the change against the
  current orientation, the candidate source, a bar per weighted term and the AM-02 metrics, and
  previews the chosen one through `AmLayer::preview`. OK applies the chosen result
  (`rotation_keeping_yaw`: the shortest turn from the current rotation, position and elevation
  kept) and the cosmetic groups as one `SetExt` "Auto-Orient". Cosmetic faces are marked from
  the selection (faces or face groups of the item's body). Kittests in
  `crates/amg-ui/tests/am_orient.rs`.
- **Deviations / choices:**
  1. Added guard: tipping over (on-plate, the AM-02 stability check), so that a pose that would
     fall over cannot win on low support.
  2. The axis directions are candidates and are always rescored at full resolution, which makes
     Done-when 1a hold by construction.
  3. Additive API beyond the Interfaces sketch: `OrientWeights::{peel, suction, trapped}`,
     `OrientOpts::{elevation, resin}`, `OrientTerms::{peel, suction, trapped}`,
     `OrientResult::{build_dir, source}`, `OrientScorer`, `CandidateSource`, the rotation helpers
     and `resin_search_opts`.
  4. The dialog works on one item (like Move/Rotate). Applying keeps the yaw that is not involved
     in the turn; the fit guard only proves that *some* yaw fits, so after apply the plate's
     fit check can still flag the item until it is turned or arranged (AM-05).
- **Leftovers (no new WPs):** multi-item Auto-Orient (orient all selected items in one job);
  refining on-plate items off their stable poses (the thingi10k-129924 case); the owner's
  screenshot check of the dialog.

### 2026-12-04 - AM-05 arrange (2D) (amg-am::arrange, amg-features::am, amg-ui::am)
Status `Review` (new UI: the Arrange dialog, for the owner's look). Every Done-when item has a
test; evidence in `D:/coding/amalgam-handoff/AM-05.md`. Method: note §4.1.
- **Landed:** `crates/amg-am/src/arrange.rs` (`arrange`, `ArrangeOpts`, `ArrangeItem`, `Placed`,
  `ArrangeResult`, `Align`, `ArrangeOrder`), tests `crates/amg-am/tests/arrange.rs`, bench
  `crates/amg-am/benches/arrange.rs`, reference `tests/golden/am/arrange_reference.toml`;
  `PrintSetup::move_item` in `amg-features::am`; the Arrange dialog `amg-ui::am::arrange`
  (`ArrangeDialog`, `ArrangeFields`, `ArrangeOutcome`, `apply_to`) with the `am.arrange` command
  enabled, and `AmLayer::arrange_preview` (`ArrangePreview`); kittests
  `crates/amg-ui/tests/am_arrange.rs`.
- **Algorithm:** convex footprint hulls (enclosed by ≤ 24-gons for packing), spacing as a
  Minkowski sum with the 16-gon circumscribed about the spacing disc, convex NFPs as Minkowski
  sums, inner-fit polygon from the bed's edge half-planes, bottom-left fill over vertex and
  crossing candidates, 15° yaw steps evaluated in parallel (lowest top edge, then leftmost
  right edge), first fit over plates, overflow to new plates, centred alignment. Only yaw about
  the build axis is changed, so the AM-04 orientation (and the v2 record's cosmetic groups and
  z mode) are kept.
- **Done-when 1 (pass)** `fifty_random_corpus_items_on_the_ke_bed`: 50 seeded corpus items
  (≤ 40 000 faces, random orientation, footprints 15–70 mm, random start positions) on the
  Ender-3 V3 KE with the machine defaults (6 mm spacing, 15°, overflow, centred): 2 plates
  (22 items overflowed), every item fits the volume (AM-03 `check_fit` on the stored
  placement), no pair on a plate within 6 mm − 1e-6 (SAT `hulls_overlap`; smallest gap
  6.0058 mm), build direction kept within 1e-12. Utilisation **0.6149** against the offline
  best of 1 000 random orders **0.6160** (99.8 %; mean of the random orders 0.5745). The
  reference is computed by the ignored test `arrange_reference_best_of_1000_random_orders`
  (56 s, `AMG_BLESS=1` rewrites the file) and checked against the same item list.
- **Done-when 2 (pass):** the same test repeats the run, shuffles the input order and runs in
  rayon pools of 1, 4 and 16 threads: identical results (`ArrangeResult` equality, f64 bits).
- **Done-when 3 (pass)** `hundred_items_under_two_seconds`: 100 corpus items (431 640
  triangles), footprint hulls included: **0.24 s** (test profile, best of 3; 4 plates). Release
  bench `arrange` (100 synthetic items, 2.53 M triangles): **217 ms** median. Asserted under
  `AMG_STRICT_TIMING=1`.
- **More tests:** four 100 mm squares fill a plate exactly at 6 mm and the fifth overflows (or is
  unplaced without overflow); front-left alignment and the edge margin; a 250 mm strip fits only
  when turned 45°; keep-out areas with margin, fixed items, a circular bed and an L-shaped
  (non-convex) bed; an item larger than the bed opens no plate and is reported; cancel.
- **UI:** *Arrange…* (`am.arrange`) opens a dialog on the active plate: scope (all items, or
  only the selected ones, the default when part of the plate is selected; the others are kept
  clear), spacing, edge distance, rotation about Z (15° / 30° / 45° / 90° steps or off),
  alignment (centred on the bed or front-left) and overflow to new plates. Options are
  remembered for the session. The arrangement runs as an `amg-jobs` job as soon as the dialog
  opens and after each change (cancel and supersede), with a spinner, progress bar, message and
  *Stop* (then *Arrange again*); OK reads "Computing…" while it runs. The result is previewed
  on the plate (items going to new plates are not drawn) with a summary (items per plate, new
  plates, utilisation, time, items that fit nowhere). OK applies it as one `SetExt` "Arrange"
  (new plates "Plate N" for the overflow, moved items keep their ids); Cancel drops the
  preview. Busy feedback: the only operation over 100 ms is the job (footprints + packing);
  opening the dialog and OK do no vertex work on the UI thread.
- **Deviations / choices:**
  1. Footprints are convex hulls only; the optional exact projected outline via `section`
     unions is not implemented (convex is what the Done-when asks; concave nesting is a
     leftover).
  2. Spacing is a circumscribed 16-gon, so corner-to-corner gaps can be up to 2 % larger than
     asked; edge-to-edge gaps are exact.
  3. Keep-out areas are used as their convex hulls (grown by the margin); a non-convex bed gets
     the margin only along its convex hull, and the notch is checked exactly without margin.
  4. Arrange works on the active plate; overflow always opens new plates (it does not fill other
     existing plates). Non-mesh items stay where they are.
  5. Alignment centres each plate's items as a block (like Orca/Prusa); it is skipped on the
     target plate when fixed items are on it.
  6. The command stays unpinned on the toolbar (like Auto-Orient), so the toolbar layout is
     unchanged; pinning it is the owner's call.
- **Leftovers (no new WPs):** concave footprints (section outlines, true NFPs); "arrange all
  plates" (repacking items across existing plates); a one-key arrange without the dialog; the
  owner's look at the dialog.

### 2026-12-04 - AM-08 tree support preview (amg-am::supports, amg-ui::am)
Status `Review` (new UI and viewport drawing: the support trees, the markers and the Supports
block, for the owner's look). Every Done-when item has a test; evidence with all tables in
`D:/coding/amalgam-handoff/AM-08.md`. Method and defaults: note §3.4.
- **Landed:** `crates/amg-am/src/supports/` (`mod.rs` API and stats, `points.rs` sampling,
  `tree.rs` tips and the merge sweep, `mesh.rs` preview/export mesh and raft, `geom.rs`
  segment/triangle distances), tests `crates/amg-am/tests/supports.rs`; the UI module
  `amg-ui::am::supports` (job, state, shading, panel rows), the `am.supports_toggle` command
  ("Support Preview", pinned, icon `am-supports`), the Supports block in the Plate panel, drawing
  in `AmLayer`, and Export with supports in `output.rs`; kittests
  `crates/amg-ui/tests/am_supports.rs`.
- **Done-when amended (with the coordinator, 2026-12-04).** Measured on the test set before the
  change, the tree's material volume was 0.06–0.72× AM-02 for FFF (median 0.37) and 0.15–44×
  for resin. A tree is sparse, so "material within 2× of AM-02" would mean densifying the trees
  to match a column fill. The comparable number is the envelope (note §3.4). The "every support
  point connected" item is now "every point that gets a tip", with unsupported points counted
  by reason, listed and marked.
- **Test set:** the AM-04 set (19 synthetic shapes, each also in a seeded rotation, plus 10
  closed corpus models ≤ 20 000 faces scaled to ≤ 120 mm), FFF on the Ender-3 V3 KE (on the
  plate) and resin on the Mars 3 Pro (lifted 5 mm, raft).
- **Done-when 1 (pass):** every node of every tree has a path down to a plate/raft or part foot,
  and every support point's tip ends at a node (`check_tree`, both sets). FFF 984 supported
  points, 196 unsupported (16.6 %: 148 no room, 48 blocked); resin 3 993 supported, 178
  unsupported (4.3 %: 119 no room, 59 blocked). Most FFF misses are in two corpus models with
  crevices and points next to walls (thingi10k-125947: 87, -129924: 40). The tests bound the
  shares (≤ 20 % / ≤ 6 %) as a regression guard.
- **Done-when 2 (pass):** steepest segment ≤ α + 1e-9 on every model (45° max; branches are
  further capped at 50°).
- **Done-when 3 (pass):** part + supports through MESH-19 `self_intersections` (exact
  predicates, touching counts): **0** part/support pairs on every model of both sets.
- **Done-when 4 (pass, amended):** envelope / AM-02 on every model where both are non-zero: FFF
  29 models, **0.946–1.720** (median 1.02); resin 21 models, **0.986–1.109**. The earlier FFF
  outlier (thingi10k-125947 at 5.7×) was the measure, not a tree bug: the old envelope
  (spacing² × drop per point) counted the Poisson fill points of small faces and the bottom
  points of an elevated item at full cell area. The Voronoi weighting restricted to `Overhang`
  faces fixed it (1.72× now), so no model needs an exception. Material/AM-02: FFF 0.026–0.674
  (median 0.38), resin 0.15–44.5 (median 0.28); the Plate panel shows both.
- **Done-when 5 (pass):** the MESH-28 benchmark sphere at r = 30 mm (100 820 tris): **0.049 s**
  FFF (167 points) and **0.030 s** resin (126 points), test profile. In the app (kittest,
  app-sized pools) the preview job including AM-02's estimate takes 0.06 s, with frames
  p99 3.2 ms while it runs and 1.5 ms with the tree drawn. Asserted under `AMG_STRICT_TIMING=1`.
- **Coordinator's FFF questions (decided):**
  1. *Contact size:* FFF tips were resin-like and long (2.5 mm). They are now 1.5 mm long, 0.8 mm
     across at the contact, widening to the 2 mm branch, with the layer height as top gap (no
     penetration), and the xy clearance is 0.4 mm (Orca `support_object_xy_distance` 0.35).
     Next to walls a thin branch (tip radius) is tried before giving up. Effect: 24 % → 16.6 %
     unsupported.
  2. *Points close to the plate:* overhang points lower than `min_height` = **1 mm** above the
     plate (or raft) need no support (they print on the first layers, like the slicers' minimum
     support height) and are counted as `near_plate`, not as unsupported (thingi10k-125947:
     48).
- **More tests:** a shelf gets a grid of tips merged into trees (≤ 3 points by the post have no
  room); a lifted resin part stands on a raft and its bottom is supported (32 grid points + 1
  island); a low resin part gets no raft; overhangs above the part land on it; islands get a
  point at their lowest vertex; the export mesh reaches into the part; identical results across
  runs and rayon pools of 1/4/16 threads; cancellation; invalid options and non-rigid
  transforms are refused.
- **UI:** *Support Preview* (`am.supports_toggle`, Analyse group, pinned) runs
  `generate_supports` plus AM-02's estimate for every item of the plate as one latest-wins
  `amg-jobs` job ("Support preview": progress, cancel, superseded by a move; it waits while an
  item moves). The trees are drawn as opaque, depth-tested overlay triangles (flat shading in 8
  brightness bands from a fixed key and fill light, built in the job), so the part hides them
  like real geometry. A tree over 400 000 triangles is drawn as axis lines. Unsupported points
  are always-on-top markers: red = no room for a tip, orange = blocked. The Plate panel's
  Supports block per item lists support points and contacts, unsupported by reason, points
  near the plate, branches (plate/part feet, merges, steepest angle), material volume with the
  AM-02 estimate, raft (resin) and run time, with a spinner and percentage while the job runs.
  Resin machines get an *Export with supports* checkbox: Send to Slicer and Export 3MF then
  generate each item's tree in the export job and append it (tips pushed 0.2 mm into the part)
  to the item's object in the body frame, so the slicer keeps part and supports together.
  Busy feedback: the only operation over 100 ms is the job (and the export job); drawing
  copies the prepared triangles (measured frame times above).
- **Deviations / choices:**
  1. Done-when 1 and 4 amended as above.
  2. Branch angle β = min(α, 50°); FFF and resin share the sweep, only the options differ.
  3. Joint spheres are drawn and exported but not counted in the volume (they lie mostly inside
     the branches).
  4. The preview uses overlay polygons (no new render API). The shading is fixed-light, not view
     dependent.
  5. The export option is a session setting (like the toggles), not stored in the setup.
- **Leftovers:** AM-17 (new, the AM-02 gap for lifted resin parts, with the measured numbers in
  its row). Not done (no WPs): editing support points by hand, per-item support settings in the
  setup record, FFF export (the FFF slicers make their own trees), and the owner's look at the
  preview.


## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S12 (import/export).** AM-06 now depends on IO-11 (Generic writer) + IO-04
  (Orca/Bambu flavour) instead of IO-03 (now the reader); applied in the WP table. The
  `Model3mf`/`write_3mf` sketch maps 1:1 onto `amg_io::Scene` + `export` (see S12 Interface
  changes). Per-face painting can be Phase 1, because IO-04 is P0 in Phase 1.
- **From S10 (rendering).** AM-02/AM-12 and S10 RND-08 must use the same overhang rule (S10 note
  §11 vs `docs/notes/am-build-prep.md` §1); the AM-02 golden file is the arbiter. S10's request
  that AM-03 depend on RND-07 is satisfied by AM-11, which already depends on RND-07.
- **From S05 (inspection).** `amg-ui::am` may reuse `amg_features::inspect::fields::draft_angle`
  for overhang (the same field with d = −build direction).
- **From S17 (materials).** The print setup refers to materials by `MaterialKey` and reads
  `AmInfo`: `process`, `slicer_type` (the Orca `filament_type` string written to the Orca
  project by AM-06), temperatures, `shrinkage`, `cost`. The build direction (plate +Z,
  `d_local = R⁻¹·Z`) is what S13 maps to material axis 3; the material never stores an
  orientation. Infill and print settings stay in S16.

### 2026-11-08: from the S08 refinement
- Implicit build items resolve through `amg_features::implicit::mesh_for_export(graph, quality)`
  (IMP-13; cached per graph hash and cell size). Until IMP-13 lands they keep
  `UnresolvedReason::NotAMesh`.
### 2026-11-08: from the S14 refinement
- GEN-06 tests call `amg_am::overhang::classify_faces` (AM-02) from `amg-features` tests with the
  shared α convention. No change requested.
- Optional, later: `amg_features::sim::generative::OutcomeBodyFeature::build` records an additive
  outcome's build direction, so AM-01 could pre-orient a new print item for that body.
### 2026-11-08: from the S09 refinement
- Form (SubD) build items resolve through `amg_features::form::mesh_for_export(subd, chord_tol,
  ctx)` (FRM-16; cached per cage hash and tolerance), like implicit items. Until FRM-16 lands
  they keep `UnresolvedReason::NotAMesh`. Forms converted to B-rep (`form.convert`) are solid
  bodies and need nothing new.

### 2026-11-11: from AM-01 (print setup record)
- **S01 (amg-doc), additive, not blocking:** an ext-kind registration (`ExtRegistration { kind,
  version, migrate }`) so `am.print_setup` and other kinds get version checks and migration from
  the container loader, and `Design::exts_of_kind(&self, kind) -> impl Iterator<Item = (&ExtKey,
  &ExtRecord)>`. AM-01 works without both (see its log entry).


### 2026-11-23: from AM-11 (amg-ui::am)
- No change to `amg-am` or `amg-features::am`. New dependency edge: `amg-ui` → `amg-am`.
- Framework hook in `amg-ui` (lane D): per-body view overrides in the scene adapter
  (`scene::{BodyView, BodyViews}`, `SceneAdapter::set_body_views`, `LayerOut::body_views`),
  recorded in S11 Interface changes (2026-11-23, AM-11).
- No `amg-render` change: the plate, grid, volume edges and keep-out areas use existing RND-07
  overlay primitives, and the red tint is the instance's base colour.

### 2026-11-23: from AM-12 (amg-ui::am)
- No change to `amg-am` or `amg-features::am`, and no new dependency.
- Framework hooks in `amg-ui` (lane D): `scene::BodyView::shading`, `scene::InstanceDesc::shading`
  and `testing::AppHarnessBuilder::job_threads`, recorded in S11 Interface changes (2026-11-23,
  AM-12).
- No `amg-render` change. The per-face class buffer is requested under S10 Interface changes
  (2026-11-23, AM-12).
- New command `am.overhang_settings` (Overhang Settings…) next to the Interfaces list.

### 2026-11-28: from AM-16 (editable machine settings)
- Additive in `amg-am::machine`: `MachineEdit`, `Machine::edited`, `MAX_EDIT_MM`,
  `profile_to_update`, `save_edited_profile` (see Interfaces).
- No change to `amg-features::am`, no `amg-ui` framework change and no new dependency.
- New command `am.edit_machine` (Edit Machine…).

### 2026-11-30: UI-26 (lane D, S11) - additive change
- `amg_ui::am`: Move/Rotate and Overhang Settings use `widgets::NumberField`; Edit Machine's text fields are `widgets::NumberText` (drag or type). Typed values behave as before.

### 2026-11-30 - UI-24 command icons (S11, lane D)

- `amg-ui::am` registers `icons::cmd::AM_SET`; the `Cmd::icon` fields of the 15 Manufacture commands use `icons::cmd::AM_*` (Edit Machine and Send to Slicer no longer share the printer glyph; browser nodes unchanged; no behaviour change).

### 2026-11-30 - AM-07 printability (amg-am, amg-ui::am)
- Additive in `amg-am`: module `printability` (see Interfaces). No new dependency.
- No change to `amg-features::am`. New command `am.printability_toggle` (Printability Check).
- Cross-lane, additive: `amg-ui::mesh::thickness::legend_ui` is `pub(crate)` (S07 Interface
  changes); icon `icons::cmd::AM_PRINTABILITY` and its entry in `gen_cmd_icons.py` (S11
  Interface changes). No `amg-render` or `amg-mesh` change.

### 2026-12-02 - AM-15 resin printability (amg-am, amg-ui::am)
- Additive in `amg-am`: module `resin` (see Interfaces). Inside the crate, `printability` gains
  the `pub(crate)` helper `layer_islands` (the island pass of `check_layers` on its own; the
  public API and the AM-07 results are unchanged). No new dependency.
- No change to `amg-features::am`, no new command and no `amg-ui` framework change: the resin
  checks run under the existing Printability Check toggle (`am.printability_toggle`) when the
  setup's machine is resin. `amg-ui::am` gains the module `resin`, `AmLayer::resin` and
  `AmLayer::resin_shown`.
- For AM-04 (lane G): the Resin preset adds `RESIN_PRESET_WEIGHTS · resin_orientation_terms`
  to its score (note §5.3).

### 2026-12-04 - AM-04 orientation (amg-am, amg-features::am, amg-ui::am)
- Additive in `amg-am`: module `orient` (see Interfaces). Inside the crate, `overhang` makes
  some helpers `pub(crate)` and gains `support_columns_ext` / `support_centroids_ext`
  (support landing on cosmetic faces); `support_columns` / `support_centroids` and the AM-02
  results are unchanged. New bench `orient`. No new dependency.
- `amg-features::am` (lane G): record **v2**. `PRINT_SETUP_VERSION = 2`,
  `PlateItem::cosmetic` (`#[serde(default)]`), `migrate_print_setup` 1 → 2, `resolve_cosmetic`
  and `CosmeticFaces`. Committed v1 fixture `crates/amg-features/tests/am_fixtures/print_setup_v1.json`.
- `amg-ui::am` (lane G): module `orient` (`AutoOrientDialog`, `OrientOutcome`, label
  constants). The `am.auto_orient` command is enabled when the setup has items. It is still
  not pinned on the toolbar, so the toolbar layout is unchanged. No `amg-ui` framework change
  and no change to `amg-core`, `amg-jobs`, `amg-doc` or `amg-mesh`.

### 2026-12-04 - AM-05 arrange (amg-am, amg-features::am, amg-ui::am)
- Additive in `amg-am`: module `arrange` (see Interfaces). Inside the crate, `place::outside_bed`
  is `pub(crate)` (the exact containment test of non-convex beds); the AM-03 API and results are
  unchanged. New bench `arrange`, new golden `tests/golden/am/arrange_reference.toml`. No new
  dependency.
- `amg-features::am` (lane G): `PrintSetup::move_item` (additive; record format unchanged).
- `amg-ui::am` (lane G): module `arrange` (`ArrangeDialog`, `ArrangeFields`, `ArrangeOutcome`,
  `ItemMove`, `apply_to`, label constants), `layer::ArrangePreview` and
  `AmLayer::arrange_preview`. The `am.arrange` command is enabled when the setup has items; it
  stays unpinned. No `amg-ui` framework change and no change to `amg-core`, `amg-jobs`,
  `amg-doc` or `amg-mesh`.

### 2026-12-04 - AM-08 tree support preview (amg-am, amg-ui::am)
- Additive in `amg-am`: module `supports` (see Interfaces). Inside the crate, `overhang::islands`
  is `pub(crate)` (the AM-02 island pass, reused for support points); the AM-02 API and results
  are unchanged. No new dependency.
- `amg-ui::am` (lane G): module `supports` (`SupportsState`, `ItemSupports`, `SupportView`,
  `report_rows`, the toggles and colour constants), `AmLayer::supports` / `supports_shown`, the
  `am.supports_toggle` command (pinned in the Analyse group) with the icon `am-supports`
  (`gen_cmd_icons.py` and `icons.rs` gain one entry; lane D's icon set is otherwise unchanged),
  and `output::with_supports` for Export with supports. No `amg-ui` framework change and no
  change to `amg-core`, `amg-jobs`, `amg-doc`, `amg-mesh` or `amg-features`.
