# S10 — Rendering & viewport

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 |
| **Crates** | `amg-render` |
| **Lane** | D |
| **Depends on** | S00 (FND-09 `Gpu`, FND-04 jobs, FND-06 testkit); S17 (MAT-02) for RND-10. Fed by the S11 scene adapter (UI-20/UI-22), which uses S01 DOC-09, S07 MESH-02 and S02 BREP-08 |
| **Parity** | Viewport, visual styles, view cube, section analysis, zebra/draft/curvature analyses, display component colours (`03-fusion-parity.md` Inspection rows; AM overhang row) |

## Summary
A wgpu viewport for CAD and mesh work. It offers:
- fast shaded + edges rendering of large meshes and tessellated B-rep (5 M triangles at
  ≥ 60 fps);
- precise GPU picking of faces, edges and vertices;
- selection highlighting;
- section planes with watertight caps;
- transparency and x-ray;
- analysis overlays (zebra, draft, overhang, curvature/thickness fields) and FEA result fringe
  plots with deformation animation;
- compositing of implicit ray-march layers;
- headless rendering for thumbnails and visual regression tests;
- an egui widget that draws on the **same** `wgpu::Device` that compute uses (FND-09).

`amg-render` never sees `amg-doc` types. It is fed through `RenderScene`, a renderer-owned
mirror that the S11 scene adapter (`amg-ui`, UI-20/UI-22) keeps in sync from `DocEvent`s. Evidence, formulas and
per-pass detail are in the design note
[`docs/notes/viewport-rendering.md`](../notes/viewport-rendering.md).

## Scope
**In:**
- `amg-render`:
  - `Renderer`, `View`, `Camera` (f64);
  - the off-thread upload API (`upload_mesh` / `upload_edges` / `upload_points` / fields);
  - `RenderScene` (meshes, edge sets, point sets, fields, instances, sections, external
    layer, overlays);
  - the frame graph (opaque, caps, external, edges, WBOIT, post, overlays);
  - visual styles, picking, highlight;
  - section planes and caps;
  - analysis shaders, colormaps and legends;
  - deformation;
  - navigation math, presets and view cube;
  - headless capture, thumbnails and the golden-image harness;
  - device-loss handling and GPU timings;
  - the egui glue (`egui_glue`, cargo feature `egui`, default on): viewport widget, view
    cube, nav bar.

**Out:**
- The `DocEvent` → `RenderScene` scene adapter → S11:
  - UI-20: mesh bodies, `RenderEntityKey` = our `PickId`, `PickMap`, highlight and preview
    feed;
  - UI-22: solid bodies via BREP-08.

  Sketches and construction geometry are fed as RND-07 overlays by S11 (UI-09). The contract
  is §Design "Contract for the scene adapter".
- Viewport input routing, tool state machine, `PickService` and selection sets → S11
  UI-03/UI-04. They call the `nav` and pick APIs defined here.
- Navigation preset tables (button/modifier → orbit/pan/zoom) and their preferences UI → S11
  UI-03/UI-11. S10 provides the camera math they drive.
- Producing analysis data:
  - curvature values → S05 INS-05, with S07/S02 data;
  - wall thickness → S07 MESH-11;
  - overhang semantics, support area and orientation → S16 AM-02;
  - FEA result surfaces and values → S13 FEM-06;
  - ray-march layer → S08 IMP-05.

  The renderer only displays them.
- Tessellation (S02 BREP-08) and mesh f32 upload prep (S07 `render_buffers`).
- Photoreal rendering (parity P3), drawings (P3).

## Design
Detail and formulas: design note §1–§18. Decisions:

1. **One device, egui paint callback.**
   - `amg-app` builds eframe with `egui_wgpu::WgpuSetup::Existing(WgpuSetupExisting { instance,
     adapter, device, queue })` taken from the FND-09 `Gpu`.
   - `egui_glue::install` puts the `Renderer` into egui-wgpu's `callback_resources`.
   - Each `Viewport` widget adds an `egui_wgpu::Callback`:
     - `prepare` records every 3D pass into the view's own offscreen targets (MSAA, depth, ids)
       on egui's encoder;
     - `paint` copies the final `Rgba8UnormSrgb` image 1:1 into egui's single-sample pass,
       with viewport and scissor from `PaintCallbackInfo`.
   - egui's pass keeps no MSAA and no depth.
   - `install` fails with `DeviceMismatch` unless `render_state.device == *gpu.device()`.
2. **Precision.**
   - Uploads are rebased to a per-mesh origin.
   - Per-instance matrices are computed relative-to-eye in f64 and then cast to f32.
   - Depth is reversed-Z Depth32Float with an infinite far plane.
   - Pick world positions are reconstructed in f64.
3. **Uploads never touch the UI thread.** `upload_*` run in `amg-jobs` Interactive jobs
   (`wgpu::Device` is `Send + Sync`). The UI thread only inserts the finished `GpuMesh` into
   the scene (≤ 50 µs).
4. **Frame graph** (note §2):
   1. opaque forward PBR-lite (no depth pre-pass unless the RND-02 bench says otherwise);
   2. back-face section caps;
   3. external layer composite;
   4. wide-line edges and points (visible, then dashed hidden);
   5. WBOIT transparency;
   6. resolve + WBOIT composite + silhouettes + optional FXAA;
   7. overlays and view cube.

   The architecture's "Forward+" is not needed: there are only 2–3 fixed lights.
5. **Section planes** use fragment `discard` (wgpu `CLIP_DISTANCES` is unavailable on DX12),
   up to 6 planes (QUESTIONS #29). Caps are drawn in one pass from visible back faces by ray–plane
   intersection, writing `frag_depth`. There's no stencil, the cap colour is per body, and
   caps are pickable. Caps are drawn only for instances marked `closed`.
6. **Picking.**
   - Id texel `Rg32Uint` = (`PickId`, `kind << 30 | sub`) plus R32Float depth, rendered on
     demand into a scissored `(2r+1)²` region.
   - Results arrive ≤ 2 frames later.
   - Priority: vertex, then edge, then face.
   - Face sub-id: B-rep uses a flat per-vertex face id; meshes use `@builtin(primitive_index)`
     when `PRIMITIVE_INDEX` exists, else a vertex-pulling fallback. Both are tested.
   - Rectangle select (window/crossing) uses a compute pass over a full-view id render.
7. **Lines** are screen-space quads with a capsule SDF: any width, AA, round joins, dashes.
   Depth offset is in view space, proportional to the pixel size at depth. Native 1-px lines
   are never used.
8. **Text.** Screen-space labels are painted by egui at anchors the renderer projects. This
   gives crisp text at all zooms with no MSDF pipeline (decision; note §12).
9. **Analyses** are shader variants with formulas fixed in note §11:
   - zebra, draft and overhang are computed from the normal, so they are live under rotation;
   - curvature, thickness and FEA use per-vertex scalar fields with a colormap LUT, bands,
     isolines and a legend;
   - FEA displacement is a per-vertex vector stream × scale × animation.
10. **Navigation.**
    - World up is +Z.
    - Orbit is about the pick point, zoom is to the cursor point, and pan keeps the grabbed
      point under the cursor.
    - Also: fit, standard views, animated `look_at_plane` (sketch mode), projection switch, a
      26-region view cube, and 300 ms animated transitions.
    - All of this is pure f64 math in `amg_render::nav`, unit-tested without a GPU.
    - Which button does what (Fusion/SolidWorks/Blender presets) is S11's `NavPreset` table,
      which calls `NavController`.
11. **Headless.** `Renderer` works without a surface. Goldens are PNGs rendered on WARP.
12. **Device loss** is detected and reported. The viewport shows a placeholder and S11 offers
    save-and-restart. There's no automatic device re-creation.

### Contract for the scene adapter (S11 UI-20 / UI-22)
This answers S11 requests R-S10-1..10.
- **Ids.** The adapter allocates dense `PickId(u32)`, which is S11's `RenderEntityKey`, one per
  displayed (occurrence path, body), sketch or overlay owner. Sub-ids:
  - meshes: triangle index (`MeshData::face_ranges` empty);
  - B-rep: face index (via `face_ranges`), edge index (`Polyline::id`), vertex index
    (`PointData::ids`);
  - overlay handles, which is how sketch curves and points drawn as RND-07 overlays are
    picked: their handle id.

  The adapter's `PickMap` translates hits back to document entities.
- **Uploads.** The adapter runs `upload_*` inside its own jobs (`BodyTessellator`) and inserts
  the results with `RenderScene::insert_*` on the UI thread. To swap geometry atomically, it
  points the instance at the new `MeshKey` and then removes the old one.
- **Instances.** One per (occurrence path, body). Meshes are shared across occurrences of the
  same component. `BodyProps` map as follows:
  - appearance → `Material`;
  - `opacity` → `base_color.a`;
  - `visible` → `Instance::visible`.

  Props changes never re-upload geometry.
- **Highlights** are per layer (`Hover`, `Selected`, `Error`, `Preview`) as
  `(PickId, Option<(SubKind, sub)>)` lists, with colours from theme tokens (R-S10-5/8).
  Preview bodies use `Layer::Preview` (ghost style, R-S10-6).
- **Camera data for S11's `CameraView`:** `Camera::view_matrix`, `Camera::proj_matrix` (f64)
  and `ViewportResponse::rect`.
- **Picking.** Results are visible-surface only, from the id buffer.
  - `Nearest` is `PickResult::Point[0]`.
  - S11's `AllAlongRay` (select-through) cannot come from an id buffer. S11 serves it from a
    CPU ray cast in its `PickService` (domain BVH / `amg-brep` ray hit), and S10 returns the
    front-most hits only.

## Interfaces
Signatures are for the public API other crates use. Bodies are omitted. Every public item gets
a doc comment (`#![warn(missing_docs)]`).

```rust
// ===== amg_render (crate root) =====
pub use wgpu;                                     // == workspace wgpu 30.0.1 (same as amg_jobs::gpu)
use amg_core::{Aabb3, Dir3, Plane, Point3, Ray3, Transform, Vec3, Cancelled};
use amg_jobs::{gpu::{Gpu, GpuError, Readback}, JobCtx};
use std::{ops::Range, sync::Arc};

/// OR these into `GpuConfig::optional_features` before `Gpu::new` (all have fallbacks).
pub const OPTIONAL_FEATURES: wgpu::Features = wgpu::Features::PRIMITIVE_INDEX
    .union(wgpu::Features::POLYGON_MODE_LINE)
    .union(wgpu::Features::TIMESTAMP_QUERY);

amg_core::define_id! {
    pub struct ViewId; pub struct MeshKey; pub struct EdgesKey; pub struct PointsKey;
    pub struct FieldKey; pub struct InstanceKey; pub struct SectionKey; pub struct ImageKey;
}
/// Dense id chosen by the adapter, written to the id buffer. 0 = nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct PickId(pub u32);
/// Sub-id used for section caps (kind Face).
pub const CAP_SUB: u32 = (1 << 30) - 1;

#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum RenderError {
    #[error(transparent)] Gpu(#[from] GpuError),        // incl. DeviceLost
    #[error("the egui device is not the shared Gpu device")] DeviceMismatch,
    #[error("{what} too large: {bytes} bytes exceeds the device limit {limit}")]
    TooLarge { what: &'static str, bytes: u64, limit: u64 },
    #[error("field has {got} values, mesh has {expected} vertices")] FieldLength { got: usize, expected: usize },
    #[error("invalid mesh data: {0}")] InvalidData(String),   // index out of range, NaN position, …
    #[error("unknown {0} key")] UnknownKey(&'static str),
    #[error(transparent)] Cancelled(#[from] Cancelled),
    #[error("invalid image: {0}")] Image(String),             // RND-09: PNG encode/decode
}
impl amg_core::Diagnostic for RenderError { /* hints: update driver, AMG_WGPU_BACKEND */ }

// ===== renderer =====
#[derive(Clone, Debug)]
pub struct RendererConfig {
    pub msaa_samples: u32,           // 1 or 4; default 4
    pub pick_radius_px: u32,         // default 5
    pub pick_backend: PickBackend,   // default Auto
}
impl Default for RendererConfig { fn default() -> Self; }
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PickBackend { #[default] Auto, PrimitiveIndex, VertexPulling }

/// Send + Sync. One per app; owns pipelines, the scene and all views.
pub struct Renderer { /* Arc<Gpu>, pipelines, RenderScene, SlotMap<ViewId, ViewTargets>, pick queue */ }
impl Renderer {
    /// Creates core pipelines synchronously (≤ 150 ms); other variants lazily on jobs.
    pub fn new(gpu: Arc<Gpu>, cfg: &RendererConfig) -> Result<Renderer, RenderError>;
    pub fn gpu(&self) -> &Arc<Gpu>;
    pub fn scene(&self) -> &RenderScene;
    pub fn scene_mut(&mut self) -> &mut RenderScene;
    pub fn create_view(&mut self, size_px: [u32; 2]) -> ViewId;
    pub fn remove_view(&mut self, id: ViewId);
    pub fn view(&self, id: ViewId) -> Option<&View>;
    pub fn view_mut(&mut self, id: ViewId) -> Option<&mut View>;
    /// Records all passes for `id` (and pending picks) into `encoder`. Never blocks.
    pub fn encode(&mut self, id: ViewId, encoder: &mut wgpu::CommandEncoder) -> Result<FrameStats, RenderError>;
    /// Final single-sample Rgba8UnormSrgb image of the last `encode`.
    pub fn final_texture(&self, id: ViewId) -> Option<&wgpu::Texture>;
    pub fn request_pick(&mut self, id: ViewId, req: PickRequest) -> PickTicket;
    /// Non-blocking (polls readbacks); each ticket is returned exactly once.
    pub fn poll_picks(&mut self) -> Vec<(PickTicket, Result<PickResult, RenderError>)>;
    /// World-anchored labels of the current overlay list, projected for egui painting.
    pub fn project_labels(&self, id: ViewId) -> Vec<ProjectedLabel>;
    /// GPU pass timings of the newest finished frame (needs TIMESTAMP_QUERY).
    pub fn gpu_timings(&self, id: ViewId) -> Option<GpuTimings>;
    /// Headless: encodes, submits and starts reading back `final`.
    pub fn capture(&mut self, id: ViewId) -> Result<Capture, RenderError>;
    // Added by RND-13 (additive):
    /// Uncaptured wgpu errors → `tracing`, each once (`egui_glue::install` calls it).
    pub fn capture_errors(&mut self) -> GpuErrorLog;
    pub fn error_log(&self) -> Option<&GpuErrorLog>;
    pub fn vram_usage(&self) -> VramUsage;
    /// Data of the diagnostics overlay.
    pub fn diagnostics(&self, id: ViewId) -> Option<Diagnostics>;
}
// ===== diagnostics (RND-13) =====
#[derive(Clone, Debug, Default)]
pub struct GpuErrorLog { /* shared counters */ }
impl GpuErrorLog {
    pub fn install(device: &wgpu::Device) -> GpuErrorLog;
    pub fn total(&self) -> u64;      // repeats included
    pub fn distinct(&self) -> usize; // logged, at most 64
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SceneVram { pub meshes: u64, pub edges: u64, pub points: u64, pub fields: u64,
                       pub images: u64 }
impl SceneVram { pub fn total(&self) -> u64; }
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VramUsage { pub scene: SceneVram, pub view_targets: u64, pub pick_targets: u64,
                       pub instance_buffers: u64, pub view_buffers: u64, pub other: u64 }
impl VramUsage {
    pub fn categories(&self) -> [(&'static str, u64); 10];
    pub fn total(&self) -> u64;
}
#[derive(Clone, Debug, Default)]
pub struct Diagnostics { pub adapter: String, pub backend: String, pub frame: FrameStats,
                         pub timings: Option<GpuTimings>, pub vram: VramUsage, pub gpu_errors: u64 }
impl Diagnostics { pub fn lines(&self) -> Vec<String>; }
#[derive(Clone, Copy, Debug, Default)]
pub struct FrameStats { pub instances_drawn: u32, pub triangles: u64, pub edge_segments: u64, pub culled: u32,
                        pub translucent: u32 /* RND-05: instances in the transparency pass */ }
#[derive(Clone, Debug, Default)]
pub struct GpuTimings { pub total_ms: f32, pub passes: Vec<(&'static str, f32)> }
pub struct Capture { /* Readback<u8>, size, padded row */ }
impl Capture {
    pub fn try_get(&mut self) -> Option<Result<RgbaImage, RenderError>>;   // non-blocking
    pub fn wait(self) -> Result<RgbaImage, RenderError>;                   // job/test threads only
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RgbaImage { pub size: [u32; 2], pub pixels: Vec<u8> /* sRGB RGBA8, tightly packed */ }
impl RgbaImage { pub fn to_png(&self) -> Vec<u8>; pub fn from_png(bytes: &[u8]) -> Result<RgbaImage, RenderError>; }

// ===== thumbnails (RND-09) =====
/// Model layer from the Home view, fitted; no sections, scene overlays or highlights by default.
#[derive(Clone, Debug)]
pub struct ThumbnailOptions {
    pub size: [u32; 2], pub style: ViewStyle /* default minus ground grid */,
    pub layers: LayerMask /* Model */, pub view: nav::StandardView /* Home */,
    pub projection: Projection /* perspective 45° */,
    pub sections: bool, pub overlays: bool, pub highlights: bool,   // all false
}
impl ThumbnailOptions { pub fn new(size: [u32; 2]) -> ThumbnailOptions; }
#[derive(Debug)]
pub struct PendingThumbnail { /* Capture */ }
impl PendingThumbnail {
    pub fn try_get(&mut self) -> Option<Result<Vec<u8>, RenderError>>;      // PNG; non-blocking
    pub fn try_get_image(&mut self) -> Option<Result<RgbaImage, RenderError>>;
    pub fn wait(self) -> Result<Vec<u8>, RenderError>;                      // job/test threads only
    pub fn wait_image(self) -> Result<RgbaImage, RenderError>;
}
impl Renderer {
    /// The fitted camera a thumbnail uses (nav fit of `visible_bounds_in(opts.layers)`).
    pub fn thumbnail_camera(&self, opts: &ThumbnailOptions) -> Camera;
    /// Temporary view, encode + submit + read-back start; never blocks (variants may fall back).
    pub fn begin_thumbnail(&mut self, opts: &ThumbnailOptions) -> Result<PendingThumbnail, RenderError>;
    /// PNG bytes; builds the variants first and blocks: job/test/headless threads only.
    pub fn thumbnail(&mut self, size: [u32; 2]) -> Result<Vec<u8>, RenderError>;
    pub fn thumbnail_with(&mut self, opts: &ThumbnailOptions) -> Result<Vec<u8>, RenderError>;
}
// Golden images: `amg_testkit::assert_render_golden!(case, image[, warp_only])` over
// tests/golden/render/<case>.png (S00 Interface changes 2026-12-04).

// ===== upload (job threads; all inputs are plain data, no amg-mesh/amg-brep types) =====
/// Positions are f32 relative to `origin` (S07 `RenderBuffers` maps 1:1).
#[derive(Clone, Debug, Default)]
pub struct MeshData {
    pub origin: Point3,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,       // empty → flat shading from derivatives
    pub indices: Vec<u32>,            // triangle list
    pub face_ranges: Vec<FaceRange>,  // empty → sub-id = triangle index (meshes); else B-rep faces
    pub closed: bool,                 // watertight → section caps allowed
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaceRange { pub first_tri: u32, pub tri_count: u32, pub face: u32 }
#[derive(Clone, Debug, Default)]
pub struct EdgeData { pub origin: Point3, pub points: Vec<[f32; 3]>, pub polylines: Vec<Polyline> }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Polyline { pub first: u32, pub len: u32, pub id: u32 /* edge sub-id */, pub closed: bool }
#[derive(Clone, Debug, Default)]
pub struct PointData { pub origin: Point3, pub points: Vec<[f32; 3]>, pub ids: Vec<u32> /* empty → index */ }

pub fn upload_mesh(gpu: &Gpu, data: &MeshData, ctx: &JobCtx) -> Result<GpuMesh, RenderError>;
pub fn upload_edges(gpu: &Gpu, data: &EdgeData, ctx: &JobCtx) -> Result<GpuEdges, RenderError>;
pub fn upload_points(gpu: &Gpu, data: &PointData, ctx: &JobCtx) -> Result<GpuPoints, RenderError>;
/// One value per mesh vertex (curvature, thickness, stress, …).
pub fn upload_scalar_field(gpu: &Gpu, mesh: &GpuMesh, values: &[f32], ctx: &JobCtx) -> Result<GpuField, RenderError>;
/// One displacement per mesh vertex, in mm, in the mesh's local frame.
pub fn upload_vector_field(gpu: &Gpu, mesh: &GpuMesh, values: &[[f32; 3]], ctx: &JobCtx) -> Result<GpuField, RenderError>;
/// RGBA8 sRGB image for image planes / sprites (IO-10 canvases, glyph icons).
pub fn upload_image(gpu: &Gpu, img: &RgbaImage) -> Result<GpuImage, RenderError>;

/// GPU-resident, immutable, Send + Sync. Dropping frees VRAM once in-flight frames finish.
pub struct GpuMesh { /* buffers, counts, local bounds, origin, flags */ }
impl GpuMesh {
    pub fn triangle_count(&self) -> u32; pub fn vertex_count(&self) -> u32;
    pub fn bounds(&self) -> Aabb3;  /* world-of-mesh frame (origin applied), f64 */
    pub fn gpu_bytes(&self) -> u64; pub fn is_closed(&self) -> bool;
}
pub struct GpuEdges { /* … */ }  pub struct GpuPoints { /* … */ }
pub struct GpuField { /* … */ }  pub struct GpuImage { /* … */ }

// ===== scene =====
/// Renderer-owned mirror of what to draw. Mutations are cheap (no geometry work).
pub struct RenderScene { /* SlotMaps + dirty sets + revision */ }
impl RenderScene {
    pub fn insert_mesh(&mut self, m: GpuMesh) -> MeshKey;
    pub fn insert_edges(&mut self, e: GpuEdges) -> EdgesKey;
    pub fn insert_points(&mut self, p: GpuPoints) -> PointsKey;
    pub fn insert_field(&mut self, f: GpuField) -> FieldKey;
    pub fn insert_image(&mut self, i: GpuImage) -> ImageKey;
    pub fn remove_mesh(&mut self, k: MeshKey) -> bool;     // likewise remove_edges/points/field/image
    pub fn remove_edges(&mut self, k: EdgesKey) -> bool;
    pub fn remove_points(&mut self, k: PointsKey) -> bool;
    pub fn remove_field(&mut self, k: FieldKey) -> bool;
    pub fn remove_image(&mut self, k: ImageKey) -> bool;
    pub fn add_instance(&mut self, inst: Instance) -> InstanceKey;
    pub fn instance(&self, k: InstanceKey) -> Option<&Instance>;
    /// Marks the instance dirty (re-uploads its 128 B record only).
    pub fn instance_mut(&mut self, k: InstanceKey) -> Option<&mut Instance>;
    pub fn remove_instance(&mut self, k: InstanceKey) -> bool;
    /// Replaces the whole item list of one highlight layer (S11 R-S10-5).
    pub fn set_highlight_layer(&mut self, layer: HighlightLayer, items: &[HighlightItem]);
    pub fn set_highlight_color(&mut self, layer: HighlightLayer, rgba: [f32; 4]);
    pub fn add_section(&mut self, s: SectionPlane) -> SectionKey;   // max 6 active (QUESTIONS #29)
    pub fn section_mut(&mut self, k: SectionKey) -> Option<&mut SectionPlane>;
    pub fn remove_section(&mut self, k: SectionKey) -> bool;
    pub fn set_external_layer(&mut self, layer: Option<ExternalLayer>);
    /// Immediate-mode overlays: cleared by `begin_overlays`, refilled by the active tool each frame.
    pub fn begin_overlays(&mut self) -> &mut OverlayList;
    pub fn visible_bounds(&self) -> Aabb3;
    pub fn visible_bounds_in(&self, layers: LayerMask) -> Aabb3;   // RND-09
    pub fn gpu_bytes(&self) -> u64;
    pub fn vram(&self) -> SceneVram;                       // RND-13: gpu_bytes by category
    pub fn revision(&self) -> u64;
}
#[derive(Clone, Debug)]
pub struct Instance {
    pub mesh: Option<MeshKey>, pub edges: Option<EdgesKey>, pub points: Option<PointsKey>,
    pub transform: Transform,         // world_from_mesh-local (origin handled internally), f64
    pub pick: PickId, pub pickable: bool, pub visible: bool,
    pub layer: Layer,
    pub material: Material,
    pub shading: Shading,
    pub sectioned: bool,              // affected by section planes
    pub edge_style: LineStyle, pub point_style: PointStyle,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Layer { #[default] Model, Preview, Ghost /* WBOIT, not pickable */, Construction }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material { pub base_color: [f32; 4] /* linear; a < 1 → WBOIT */, pub metallic: f32,
                      pub roughness: f32, pub cap_color: Option<[f32; 3]> }
#[derive(Clone, Debug, PartialEq)]
pub enum Shading { Material, Field(FieldBinding), Analysis(Analysis) }
#[derive(Clone, Debug, PartialEq)]
pub struct FieldBinding {
    pub scalar: Option<FieldKey>, pub map: ColorMap, pub range: (f32, f32),
    pub bands: Option<u32>, pub isolines: Option<u32>,
    pub below: OutOfRange, pub above: OutOfRange,
    pub deformation: Option<Deformation>,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OutOfRange { Clamp, Color([f32; 4]) }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Deformation { pub field: FieldKey, pub scale: f32, pub animation: Animation }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Animation { Static, Sine { period_s: f32 }, Ramp { period_s: f32 } }
/// Formulas: design note §11 (the single definition shared with S05/S16).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Analysis {
    Zebra { stripes: u32, vertical: bool, world_locked: bool },
    Draft { pull: Dir3, max_angle: f64, required: f64 },
    Overhang { build_up: Dir3, critical: f64, plate_height: f64, plate_tol: f64 },
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ColorMap { #[default] Viridis, Turbo, Rainbow, BlueWhiteRed, Grey }
#[derive(Clone, Debug, PartialEq)]
pub struct Legend { pub map: ColorMap, pub min: f32, pub max: f32, pub ticks: Vec<f32>, pub bands: Option<u32> }
/// "Nice" ticks (1, 2, 2.5, 5 × 10^k) inside [min, max], ≤ `max_ticks`.
pub fn legend(binding: &FieldBinding, max_ticks: usize) -> Legend;
/// Linear RGB of `map` at t ∈ [0, 1] (CPU reference; used for legends and tests).
pub fn colormap_rgb(map: ColorMap, t: f32) -> [f32; 3];

/// Draw precedence: Error > Selected > Hover > Preview (Selected+Hover is drawn lighter).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum HighlightLayer { Hover, Selected, Error, Preview }
/// `sub == None` highlights the whole pick owner (body, overlay owner).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct HighlightItem { pub pick: PickId, pub sub: Option<(SubKind, Range32)> }
/// Half-open sub-id range (a B-rep face, a run of mesh triangles, one edge: `n..n+1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Range32 { pub start: u32, pub end: u32 }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPlane { pub plane: Plane /* keeps the side opposite plane.normal */,
                          pub caps: bool, pub hatch: Hatch, pub enabled: bool }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hatch { pub angle: f64, pub spacing_px: f32, pub color: [f32; 4] }
/// Foreign colour+depth (IMP-05 ray march). Contract: design note §14.
#[derive(Clone, Debug)]
pub struct ExternalLayer { pub color: wgpu::TextureView /* Rgba16Float premultiplied */,
                           pub depth: wgpu::TextureView /* R32Float reversed-Z NDC, 0 = empty */,
                           pub size_px: [u32; 2], pub pick: PickId }

// ===== lines, points, overlays (RND-07, RND-12) =====
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineStyle { pub width_px: f32, pub color: [f32; 4], pub dash: Option<(f32, f32)> /* on, off px */,
                       pub depth: DepthMode }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointStyle { pub size_px: f32, pub color: [f32; 4], pub depth: DepthMode }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DepthMode { Test, AlwaysOnTop, XRay { hidden_alpha: f32 } }
pub struct OverlayList { /* per-frame vertex/instance arenas */ }
impl OverlayList {
    pub fn polyline(&mut self, pts: &[Point3], style: LineStyle, handle: Option<(PickId, u32)>);
    pub fn arrow(&mut self, origin: Point3, dir: Dir3, length_px: f32, style: LineStyle, handle: Option<(PickId, u32)>);
    pub fn ring(&mut self, center: Point3, normal: Dir3, radius_px: f32, style: LineStyle, handle: Option<(PickId, u32)>);
    pub fn triad(&mut self, frame: &Transform, size_px: f32, handle_base: Option<PickId>);
    pub fn plane_quad(&mut self, plane: &Plane, half_size: [f64; 2], fill: [f32; 4], border: LineStyle, handle: Option<(PickId, u32)>);
    pub fn grid(&mut self, plane: &Plane, extent: [f64; 2], color: [f32; 4]);   // adaptive spacing
    pub fn image_plane(&mut self, img: ImageKey, corners: [Point3; 4], opacity: f32);
    pub fn points(&mut self, pts: &[Point3], style: PointStyle, handle: Option<(PickId, u32)>);
    /// `uv` selects a sub-rectangle of `img` (icon atlas glyphs, R-S10-7).
    pub fn sprite(&mut self, at: Point3, img: ImageKey, uv: [[f32; 2]; 2], size_px: f32, handle: Option<(PickId, u32)>);
    /// Filled planar polygon (profiles, regions); triangulated by the caller-supplied fan/CDT order.
    pub fn polygon(&mut self, pts: &[Point3], tris: &[[u32; 3]], fill: [f32; 4], depth: DepthMode, handle: Option<(PickId, u32)>);
    pub fn label(&mut self, anchor: Point3, text: impl Into<String>, style: LabelStyle);
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LabelStyle { pub size_pt: f32, pub color: [f32; 4], pub offset_px: [f32; 2], pub background: Option<[f32; 4]> }
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedLabel { pub pos_px: [f32; 2], pub depth: f32, pub text: String, pub style: LabelStyle }

// ===== camera & view =====
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera { pub eye: Point3, pub target: Point3, pub up: Dir3, pub projection: Projection }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Projection { Perspective { fov_y: f64 }, Orthographic { height: f64 /* mm */ } }
impl Camera {
    pub fn forward(&self) -> Dir3;
    /// Ray through pixel `px` (origin top-left, y down) for a view of `size_px`.
    pub fn ray(&self, px: [f64; 2], size_px: [u32; 2]) -> Ray3;
    /// Pixel position + reversed-Z depth; None if behind the eye.
    pub fn project(&self, p: Point3, size_px: [u32; 2]) -> Option<[f64; 3]>;
    pub fn unproject(&self, px: [f64; 2], depth: f32, size_px: [u32; 2]) -> Point3;
    /// World size of one pixel at the depth of `p` (mm/px).
    pub fn pixel_size_at(&self, p: Point3, size_px: [u32; 2]) -> f64;
    pub fn uniform(&self, size_px: [u32; 2], near: f64) -> CameraUniform;
    /// f64 world→view and view→clip (reversed-Z) for S11 `CameraView` and CPU hit tests.
    pub fn view_matrix(&self) -> amg_core::Mat4;
    pub fn proj_matrix(&self, size_px: [u32; 2]) -> amg_core::Mat4;
}
/// Layout fixed in `shaders/camera.wgsl` (design note §14). Pod for external producers.
#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct CameraUniform {
    pub view_rte: [[f32; 4]; 4], pub proj: [[f32; 4]; 4], pub inv_view_proj_rte: [[f32; 4]; 4],
    pub eye_hi: [f32; 4], pub eye_lo: [f32; 4], pub size_px: [f32; 2], pub pixel_size_at_1mm: f32, pub ortho: u32,
}
#[derive(Clone, Debug)]
pub struct View { pub camera: Camera, pub style: ViewStyle, pub sections_enabled: bool, pub show_view_cube: bool,
                  pub view_cube: nav::ViewCube /* RND-11 */,
                  pub scene_overlays: bool /* RND-09: draw the scene overlay list; default true */ }
impl View { pub fn size_px(&self) -> [u32; 2]; }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewStyle { pub visual: VisualStyle, pub xray: bool, pub silhouettes: bool, pub fxaa: bool,
                       pub lighting: Lighting, pub background: Background,
                       pub xray_alpha: f32 /* RND-05, default XRAY_ALPHA 0.25 */,
                       pub xray_edge_alpha: f32 /* RND-05, default XRAY_EDGE_ALPHA 0.6 */ }
// RND-05: `pub const GHOST_ALPHA: f32 = 0.3; XRAY_ALPHA: f32 = 0.25; XRAY_EDGE_ALPHA: f32 = 0.6;`
// `pub fn wboit_weight(alpha: f32, t: f32) -> f32` (CPU reference of the shader's weight).
/// Fusion's six visual styles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum VisualStyle { Shaded, #[default] ShadedVisibleEdges, ShadedHiddenEdges,
                       Wireframe, WireframeHiddenEdges, WireframeVisibleEdges }
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Lighting { #[default] Studio, Matcap, Flat }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Background { Solid([f32; 3]), Gradient { top: [f32; 3], bottom: [f32; 3] } }

// ===== picking =====
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PickTicket(pub u64);
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PickRequest { pub region: PickRegion, pub filter: PickFilter }
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PickRegion { Point { px: [f32; 2] }, Rect { min: [u32; 2], max: [u32; 2], mode: RectMode } }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RectMode { Window, Crossing }
bitflags::bitflags! {
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub struct PickFilter: u8 { const BODIES = 1; const FACES = 2; const EDGES = 4; const VERTICES = 8; const HANDLES = 16; }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SubKind { Face, Edge, Vertex, Handle }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PickHit { pub pick: PickId, pub instance: Option<InstanceKey>, pub kind: SubKind, pub sub: u32,
                     pub depth: f32, pub world: Point3, pub distance_px: f32 }
#[derive(Clone, Debug, PartialEq)]
pub enum PickResult {
    /// Best hit first (vertex > edge > face, then distance), then the other distinct hits.
    Point(Vec<PickHit>),
    Rect(Vec<(PickId, SubKind, u32)>),
}

// ===== navigation (RND-11) — pure f64 math, no GPU =====
pub mod nav {
    use super::*;
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum StandardView { Front, Back, Left, Right, Top, Bottom, Home, Iso { x: i8, y: i8, z: i8 } }
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
    pub enum OrbitMode { #[default] Free, Constrained }
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum NavMode { Orbit, Pan, Zoom }
    /// Holds drag state and the running transition. Inputs in physical pixels.
    #[derive(Clone, Debug, Default)]
    pub struct NavController { /* drag anchor, pivot, transition */ }
    impl NavController {
        /// `anchor` = world point under the cursor from a pick (None on background).
        pub fn begin(&mut self, mode: NavMode, cam: &Camera, cursor_px: [f64; 2], anchor: Option<Point3>, scene: Aabb3);
        pub fn drag(&mut self, cam: &mut Camera, cursor_px: [f64; 2], size_px: [u32; 2]);
        pub fn end(&mut self);
        pub fn zoom(&mut self, cam: &mut Camera, steps: f64, cursor_px: [f64; 2], anchor: Option<Point3>, size_px: [u32; 2]);
        pub fn fit(&mut self, cam: &mut Camera, bounds: Aabb3, size_px: [u32; 2], animate: bool);
        pub fn set_view(&mut self, cam: &mut Camera, v: StandardView, bounds: Aabb3, size_px: [u32; 2], animate: bool);
        pub fn set_projection(&mut self, cam: &mut Camera, p: Projection);   // keeps apparent size at target
        /// Sketch "look at": view along −plane.normal with plane.x to the right, fitting `bounds`.
        pub fn look_at_plane(&mut self, cam: &mut Camera, plane: &Plane, bounds: Aabb3, size_px: [u32; 2], animate: bool);
        pub fn set_orbit_mode(&mut self, m: OrbitMode);
        /// Advances transitions; returns true while animating (request repaint).
        pub fn tick(&mut self, cam: &mut Camera, dt: std::time::Duration) -> bool;
    }
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub enum CubeRegion { Face(StandardView), Edge { a: StandardView, b: StandardView }, Corner { x: i8, y: i8, z: i8 }, Home }
    /// Hit test in the view cube inset (`px` relative to the inset's top-left).
    pub fn view_cube_hit(cam: &Camera, px: [f64; 2], inset_px: u32) -> Option<CubeRegion>;
    pub fn view_for_region(r: CubeRegion) -> StandardView;
    // Added by RND-11 (additive):
    impl StandardView { pub fn eye_direction(self) -> Vec3; pub fn up(self) -> Vec3; }
    impl CubeRegion { pub fn all() -> Vec<CubeRegion>; pub fn signs(self) -> Option<[i8; 3]>; }
    impl NavController { pub fn new() -> Self; pub fn is_dragging(&self) -> bool; pub fn pivot(&self) -> Option<Point3>;
                         pub fn orbit_mode(&self) -> OrbitMode; pub fn is_animating(&self) -> bool; }
    /// Orthographic camera of the cube inset (cube `[−1, 1]³`, the view's orientation).
    pub fn view_cube_camera(cam: &Camera) -> Camera;
    /// Inset layout and style; `View::view_cube`. 110 × 10 logical px at `for_scale(ppp)`.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct ViewCube { pub size_px: u32, pub margin_px: u32, pub label_pt: f32, pub hover: Option<CubeRegion> }
    impl ViewCube { pub fn for_scale(pixels_per_point: f32) -> ViewCube;
                    pub fn rect_px(&self, view_size_px: [u32; 2]) -> [u32; 4];
                    pub fn inset(&self, cam: &Camera, view_size_px: [u32; 2]) -> OverlayInset; }
    pub const TRANSITION: Duration; // 300 ms
    pub const DEFAULT_FOV_Y: f64;   // 45°, used when switching ortho → perspective
}
// Near-plane policy (RND-11, additive on `Camera`):
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DepthRange { pub near: f64, pub far: f64 }
impl Camera {
    pub fn default_depth_range(&self) -> DepthRange;
    /// Perspective: near = 1e-3·|eye − target| (≥ 1e-4 mm). Ortho: bounds on the view axis + margins.
    pub fn depth_range_for(&self, bounds: &Aabb3) -> DepthRange;
    pub fn uniform_in(&self, size_px: [u32; 2], range: DepthRange) -> CameraUniform;
    pub fn proj_matrix_in(&self, size_px: [u32; 2], range: DepthRange) -> amg_core::Mat4;
}

// ===== egui glue (cargo feature "egui", default) =====
#[cfg(feature = "egui")]
pub mod egui_glue {
    use super::*;
    /// Puts the Renderer into `render_state.renderer.callback_resources`.
    /// Errors: DeviceMismatch if egui's device is not `gpu.device()`.
    pub fn install(rs: &egui_wgpu::RenderState, gpu: Arc<Gpu>, cfg: &RendererConfig,
                   egui_msaa_samples: u32) -> Result<(), RenderError>;
    /// Short write lock on egui's renderer; None if `install` was not called.
    pub fn with_renderer<R>(rs: &egui_wgpu::RenderState, f: impl FnOnce(&mut Renderer) -> R) -> Option<R>;
    #[derive(Clone, Copy, Debug)]
    pub struct Viewport { pub view: ViewId }
    impl Viewport {
        /// Allocates all available space, resizes the view and adds the paint callback.
        pub fn show(&self, ui: &mut egui::Ui, rs: &egui_wgpu::RenderState) -> ViewportResponse;
    }
    #[derive(Clone, Debug)]
    pub struct ViewportResponse { pub response: egui::Response, pub rect: egui::Rect,
                                  pub pixels_per_point: f32, pub size_px: [u32; 2], pub lost: bool }
    // Added by RND-13: `Viewport::show` paints a placeholder instead of its callback when lost.
    pub const DEVICE_LOST_TITLE: &str; pub const DEVICE_LOST_HINT: &str;
    /// The diagnostics overlay in the viewport's top-left corner; returns the panel rect.
    pub fn paint_diagnostics(ui: &egui::Ui, resp: &ViewportResponse, d: &Diagnostics) -> egui::Rect;
    /// Paints `project_labels(view)` with egui (crisp at any zoom).
    pub fn paint_labels(ui: &egui::Ui, resp: &ViewportResponse, labels: &[ProjectedLabel]);
    /// View-cube inset interaction (drawn by the renderer; hit-tested here). Returns the
    /// action for the shell to forward (S11 §Navigation).
    pub fn view_cube(ui: &mut egui::Ui, resp: &ViewportResponse, cam: &Camera) -> Option<CameraAction>;
    /// Fusion-style bottom nav bar (orbit, pan, zoom, fit, projection, visual style menu).
    pub fn nav_bar(ui: &mut egui::Ui, style: &ViewStyle, cam: &Camera) -> Option<CameraAction>;
    /// RND-16 (additive): `nav_bar` with the Orbit / Pan / Zoom button of `active` drawn selected.
    pub fn nav_bar_with_mode(ui: &mut egui::Ui, style: &ViewStyle, cam: &Camera,
                             active: Option<nav::NavMode>) -> Option<CameraAction>;
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum CameraAction { SetView(nav::StandardView), Region(nav::CubeRegion), Orbit { delta_px: [f32; 2] },
                            Fit, SetProjection(Projection), SetVisualStyle(VisualStyle), StartMode(nav::NavMode) }
    /// RND-15 (additive): `view_cube` that also reports the region under the cursor, for
    /// `View::view_cube.hover`. Both show a pointing-hand cursor over a region.
    pub fn view_cube_with_hover(ui: &mut egui::Ui, resp: &ViewportResponse, cam: &Camera) -> ViewCubeResponse;
    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct ViewCubeResponse { pub action: Option<CameraAction>, pub hover: Option<nav::CubeRegion> }
    // Added by RND-11 (additive):
    /// The cube inset rectangle in points (`ViewCube::for_scale(resp.pixels_per_point)`).
    pub fn view_cube_rect(resp: &ViewportResponse) -> egui::Rect;
    /// Applies camera actions with the controller (animated); returns SetVisualStyle / StartMode.
    pub fn apply_camera_action(nav: &mut nav::NavController, cam: &mut Camera, action: CameraAction,
                               bounds: Aabb3, size_px: [u32; 2]) -> Option<CameraAction>;
}
```

**Needed from other specs (requests, additive):**
- **S00 (FND-02/FND-09):**
  - workspace `wgpu = "30.0.1"` (replacing `"29"`);
  - add `egui`, `egui-wgpu`, `eframe = "0.37.0"` (eframe as a dev-dep of `amg-render`, a dep
    of `amg-app`) and `bitflags = "2"`, `png = "0.18"`;
  - `GpuConfig` gains `dx12_compiler: wgpu::Dx12Compiler` (default `Fxc`) in case RND-01's
    measurement adopts `StaticDxc`;
  - the FND-09 egui doctest becomes a real doctest, since egui-wgpu is then a workspace dep;
  - `amg-app` ORs `amg_render::OPTIONAL_FEATURES` into `GpuConfig::optional_features`.
- **S07** (consumed by S11's mesh tessellator, UI-20):
  - `RenderBuffers.normals` is empty when `smooth_normals == false`, and vertices stay shared
    (no duplication; the renderer shades flat from derivatives);
  - new `amg_mesh::analysis::feature_edges(&IndexedMesh, crease_angle: f64) -> Vec<[u32; 2]>`
    (boundary, non-manifold, crease and face-group border edges; ≤ 50 ms at 1 M tris);
  - new per-vertex `vertex_curvature(&IndexedMesh, CurvatureKind) -> Vec<f64>` (mean, Gaussian
    or max-abs principal) for INS-05 curvature maps.
- **S02 (BREP-08, consumed by S11 UI-22):** `TessMesh` carries:
  - f64 positions;
  - per-vertex normals;
  - triangles with **no vertex shared between faces**;
  - `face_ranges: Vec<(first_tri, tri_count)>` in in-shape face-index order;
  - `edges: Vec<Vec<DVec3>>` polylines in in-shape edge-index order;
  - vertex positions in in-shape vertex order.

  Optional per-vertex principal curvatures (for INS-05).
- **S11:**
  - `amg-app` uses `egui_wgpu::SurfaceConfig::HIGH_THROUGHPUT`, egui multisampling 0, no
    depth buffer;
  - UI-03 drives `nav::NavController` from its `NavPreset` tables and implements `PickService`
    over `request_pick`/`poll_picks`, with select-through (`AllAlongRay`) via a CPU ray cast;
  - UI-20/UI-22 follow §Design "Contract for the scene adapter";
  - the S11 overlay list (UI-09 sketches, UI-06 gizmos) maps 1:1 onto `OverlayList`;
  - **labels are egui-painted** (`project_labels` + `paint_labels`, with background) instead
    of the MSDF labels asked for in R-S10-7;
  - device-lost UX (save and restart).

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| RND-01 | **Phase-0 spike: mesh spinning in an egui window.** `amg-render` skeleton (`Renderer`, `View` targets: Rgba16Float ×4 MSAA colour, Depth32Float reversed-Z, resolve, final Rgba8UnormSrgb), f64 `Camera` with RTE matrices, one Lambert+headlight pipeline (smooth normals, or flat via derivatives when normals are empty), `upload_mesh` (positions/normals/indices), `egui_glue::{install, with_renderer, Viewport}` with the `CallbackTrait` prepare/paint flow and sRGB-aware composite, `capture`. Example `crates/amg-render/examples/spin.rs` (eframe 0.37, `WgpuSetup::Existing` from `Gpu::new_blocking(GpuConfig::from_env())`): a displaced icosphere generator (`--tris N`, default 1 M), optional `--stl <file>` (binary STL, in-example reader), auto-turntable 30°/s, LMB-drag orbit, wheel dolly, side panel showing adapter, backend, triangles, CPU and GPU frame ms, an MSAA 1/4 toggle and a flat/smooth toggle; `--bench <frames>` prints p50/p99. Measures FXC vs `StaticDxc` core pipeline creation time. | FND-09 | P0 | Done | 1. On the owner's RTX 5060 Ti / DX12, `cargo run -p amg-render --release --example spin -- --bench 600` at 1920×1080, 4× MSAA, 1 M tris prints frame-time p99 ≤ 16.7 ms (CPU wall) and GPU p50 ≤ 4 ms. The output is pasted into the PR. 2. `install` returns `DeviceMismatch` when given a different `Gpu` (test, WARP); with the same one, the example asserts `rs.device == *gpu.device()`. 3. `gpu_spin_smoke` (WARP in CI): a 256² capture of a sphere has a non-background centre pixel and background corners, and two captures are bit-identical. 4. RTE test: a 1 mm cube at the origin and at (1e5, 1e5, 0) mm, with the camera at the same relative pose, gives captures equal within 1 LSB per channel. 5. Debug build with validation: 10 s of continuous resizing plus MSAA toggling logs zero wgpu validation errors (recorded in the PR). 6. FXC vs StaticDxc timings and the resulting choice are recorded in the Refinement log. 7. fmt, clippy `-D warnings` and nextest pass. |
| RND-02 | Shading and visual-style framework: PBR-lite (GGX, studio key/fill + hemisphere), procedural matcap, oct-encoded normals, `normal` target, MSAA 1/4, optional FXAA, gradient background, pipeline variants via `override` constants and lazy variant creation on jobs, GPU timestamps (`gpu_timings`), `Material`. Bench `benches/viewport.rs` (headless). | RND-01 | P0 | Done | 1. `cargo bench -p amg-render --bench viewport` (owner GPU, 2560×1440, 4× MSAA, Studio, a 5 M-tri displaced sphere, 600-frame orbit) reports GPU p99 ≤ 9 ms and wall p99 ≤ 16.6 ms; with 1 M tris, GPU p50 ≤ 3 ms. 2. Depth pre-pass on/off measured, and the faster one kept (recorded). 3. A flat-shaded mesh without normals uses exactly 12 B/vertex + 12 B/tri of VRAM (`gpu_bytes` test). 4. Headless tests (WARP): Lambert brightness at known normals matches the CPU reference within 2/255; MSAA 4 reduces edge-pixel aliasing (a staircase metric on a tilted quad); the core pipeline set is created in ≤ 150 ms on the owner GPU (logged). |
| RND-03 | `RenderScene`: slotmap keys, `Instance` storage buffer with dirty tracking, shared meshes across instances, layers, visibility, CPU frustum culling and front-to-back sort, multiple views, `upload_*` helpers with `ctx.checkpoint()` and `TooLarge`/`InvalidData` checks, `CameraUniform` + `shaders/camera.wgsl`, `ExternalLayer` composite pass, `visible_bounds`, `gpu_bytes`. | RND-01 | P0 | Done | 1. Criterion: `encode` of 10 k instances over 100 meshes takes ≤ 2 ms p99 CPU. 2. Changing one transform rewrites exactly 128 B (upload counter). 3. `upload_mesh` of 5 M tris on a job thread ≤ 300 ms (owner machine); `insert_mesh` ≤ 50 µs. Cancelling mid-upload returns `Cancelled` within 20 ms. 4. ExternalLayer test: a synthetic layer whose depth plane cuts a cube composites with correct occlusion on both sides (pixel assertions). 5. Two views with different cameras render one scene in one frame. 6. 1000 add/remove cycles return `gpu_bytes` to baseline. 7. `InvalidData` for an index out of range and for a NaN position. |
| RND-04 | GPU picking: id + depth pick passes (B-rep face-id attribute; mesh `primitive_index` or vertex-pulling fallback; edges and points widened by the radius), scissored point pick, priority resolution, f64 world reconstruction, rectangle window/crossing via compute flags, hover/selection highlight (instance tint, face-range redraw with `depth_compare: Equal`, edge/point state buffers). Also RND-06 Done-when 5 (section picking), moved here: the pick pipelines get clipped variants (`section_clipped` in `shaders/section.wgsl`) and a cap pick variant (back faces, `section_ray` + `section_cap`, kind face, `CAP_SUB`) whose world point comes from `section_cap_point` in f64. | RND-12, RND-03 | P0 | Done | 1. On a synthetic box-with-hole test part (edges known): 1000 random cursor positions within 3 px of a projected 1-px edge return that edge in ≥ 99.5 %, and positions > 6 px from every edge or vertex return no edge in ≥ 99.5 %. 2. 1000 random interior face pixels (≥ 2 px from edges) return the correct face (100 %), and mesh triangle sub-ids are correct (100 %). 3. `PrimitiveIndex` and `VertexPulling` give identical results on the same scenes (WARP). 4. Results arrive ≤ 2 `encode` calls after the request (counted). 5. World position is within 1e-6 × distance of the analytic hit. 6. The rectangle test on a 3×3 box grid gives the expected window vs crossing sets. 7. Highlighted faces show the highlight colour with no z-fighting pixels (pixel test). 8. The pick pass costs ≤ 2 ms GPU at 5 M tris (owner bench). 9. RND-06 Done-when 5 (section picking): picking a clipped-away region returns the geometry behind it; picking a cap returns `CAP_SUB` with a world point on the plane (≤ 1e-6 mm). |
| RND-05 | Transparency: WBOIT accum/revealage targets and composite, per-instance opacity (`base_color.a`), `Layer::Ghost`, x-ray style (all model instances at α 0.25 + dimmed always-on-top edges). | RND-02, RND-03 | P1 | Review | 1. Three overlapping translucent quads rendered in all 6 submission orders differ by ≤ 2/255 per channel. 2. An opaque object behind and in front of translucent ones is correctly occluded. 3. X-ray shows hidden edges at the configured alpha. 4. Overhead ≤ 2 ms at 1440p with 1 M translucent tris (owner bench), and 0 when nothing is translucent (pass skipped). |
| RND-06 | Section planes: up to 6 planes, `discard` in every `clipped` model/edge/pick pipeline, back-face ray–plane caps with `frag_depth`, per-instance `cap_color`, screen-constant hatching, `closed` gating, cap picking (`CAP_SUB`). | RND-02, RND-03 | P0 | Done | 1. Closed sphere r = 10 cut by z = 0, viewed from +Z: every pixel inside the projected circle shrunk by 1 px is cap or hatch colour, and none is background (watertight). 2. A cube cut by 2 orthogonal planes gives an L-shaped cap; pixel test against analytic polygons. 3. An open mesh draws no cap. 4. Hatch spacing is 8 ± 1 px at zooms 0.01×–100×. 5. Picking a clipped-away region returns the geometry behind it; picking a cap returns `CAP_SUB` with a world point on the plane (≤ 1e-6 mm). 6. Overhead ≤ 1 ms at 5 M tris (owner bench). |
| RND-07 | Overlay layer: `OverlayList` (polylines, arrows, rings, triads, plane quads, adaptive grid, image planes, points, sprites, pickable handles), constant pixel size, `DepthMode` incl. x-ray dimming, own overlay depth, `project_labels` + `egui_glue::paint_labels` (egui text), view-cube rendering hook for RND-11. | RND-12, RND-03 | P0 | Done | 1. Labels: projected anchors match `Camera::project` within 0.5 px for 20 random cameras, and text is egui-rasterised (crisp at every zoom by construction). 2. Arrow and ring sizes stay within ±1 px of the requested size across view distances 1e-2..1e5 mm. 3. Handle picking returns `SubKind::Handle` with the handle id. 4. Grid minor lines are never closer than 8 px. 5. An image plane shows a test PNG with correct orientation (corner-pixel test). 6. Overlays cost ≤ 0.5 ms GPU with 1000 primitives. |
| RND-08 | Analyses and fields: `Shading::{Field, Analysis}`, zebra, draft and overhang shaders (note §11), scalar-field colormaps (Viridis, Turbo, Rainbow, BlueWhiteRed, Grey; LUT texture array), bands, isolines, out-of-range handling, `legend`, `colormap_rgb`, vector-field deformation with `Animation`. | RND-02, RND-03 | P0 | Done | 1. A test-mode readback of a per-pixel class target: overhang classification on an icosphere matches the note §11 CPU formula for 100 % of pixels whose normal is > 0.5° from the threshold or plate band. 2. Zebra on a sphere shows N ± 1 stripes along the profile. 3. Draft sign is correct on a ±10° drafted prism. 4. LUT bytes equal the embedded reference tables, and `colormap_rgb` agrees with the shader within 1/255. 5. `legend` gives nice ticks (table test). 6. Deformed positions (test readback) match the CPU `p + s·A·d` within 1e-4 relative. 7. Switching shading never re-uploads geometry (counter). 8. A 5 M-tri mesh with field shading stays inside the RND-02 budget (bench). |
| RND-09 | Headless and visual regression: `assert_render_golden!` over `tests/golden/render/` (amg-testkit golden dir, `AMG_BLESS=1`), WARP-generated goldens, thresholds per note §15, diff and actual PNGs on failure, `thumbnail(scene, size) -> png bytes` with a Home-view fit. | RND-02 | P1 | Review | 1. ≥ 10 golden scenes (6 visual styles, a section, a field, an analysis, overlays) pass in CI on WARP. 2. A deliberate 1-px camera shift fails with diff images written. 3. Bless round-trip works. 4. A 256² thumbnail of a 1 M-tri scene takes < 100 ms on the owner GPU. |
| RND-10 | Appearance materials: PBR textures (base, normal, roughness/metal), image-based environment lighting (prefiltered cube, BRDF LUT), mapping from S17 appearances | RND-02, MAT-02 | P2 | Todo | 1. A material-ball scene matches its golden image. 2. Assigning an S17 appearance changes the rendering with no geometry re-upload. 3. With IBL on, the 5 M-tri budget holds. |
| RND-11 | Navigation and view cube: `nav` module (orbit free/constrained about pivot, zoom-to-cursor, pan with grabbed point, fit, standard views, `look_at_plane`, projection switch, 300 ms transitions, near-plane policy), view-cube inset rendering (via RND-07) + `view_cube_hit` + face labels, `egui_glue::{view_cube, nav_bar}` emitting `CameraAction`. | RND-03, RND-07 | P0 | Done | Unit tests (no GPU): 1. Orbit keeps the pivot pixel fixed (≤ 1e-6 px). 2. Zoom-to-cursor keeps the anchor pixel fixed (≤ 1e-6 px), perspective and ortho, over 1e-3..1e5 mm distances. 3. Pan keeps the grabbed point under the cursor (≤ 1e-6 px). 4. Fit: all 8 bound corners are inside the view, and the bounding sphere spans ≥ 90 % of the smaller viewport dimension. 5. Projection switch keeps apparent size at the target within 0.1 %. 6. Table test of all 26 cube regions + Home. 7. `look_at_plane` puts plane x to screen right and the normal toward the viewer (±1e-9). 8. Widget test (headless `egui::Context`): a click on each cube face region emits the matching `CameraAction`. 9. Headless (WARP): a 0.01 mm feature 1e4 mm from the origin, zoomed to fill the view, is stable within 0.5 px over a 360° orbit. |
| RND-12 | Line and point renderer: segment-quad lines with capsule SDF (width, AA, round joins), dashes, view-space depth offset, hidden-edge pass, point sprites, silhouettes post pass, edge-based visual styles (all six) using `POLYGON_MODE_LINE` for mesh wireframe with feature-edge fallback. | RND-02, RND-03 | P0 | Done | 1. 1-px and 3-px polylines with 170° turns have no gaps (pixel connectivity test). 2. Edges on their own faces are visible for ≥ 99 % of edge pixels at view distances 1e-2..1e5 mm, and an edge 0.5 mm behind a face is hidden. 3. Hidden-edge styles show dashes at a known occluded edge. 4. Cylinder silhouettes are present (pixel test). 5. The RND-02 bench with 5 M tris + 100 k edge segments in ShadedVisibleEdges has GPU p99 ≤ 12 ms and wall p99 ≤ 16.6 ms on the owner GPU (**vision budget**). |
| RND-13 | Robustness and diagnostics: device-lost detection (`encode` → `Err(DeviceLost)`, `ViewportResponse::lost`, placeholder paint), an optional diagnostics overlay (pass timings, triangles, VRAM by category), and a validation-error capture to logs (`on_uncaptured_error` → tracing). | RND-03 | P1 | Done | 1. `device.destroy()` in a test makes the next `encode` return `DeviceLost` with no panic, and `Viewport` paints the placeholder. 2. VRAM counters equal the sum of `gpu_bytes`. 3. A forced validation error appears in the log once, with its label. |
| RND-14 | Large-mesh scaling: meshopt clusters (≤ 128 tris) built in the upload job, GPU cluster frustum/back-face-cone culling + multi-draw-indirect (fallback: per-cluster CPU culling), buffer chunking beyond `max_buffer_size`, optional LOD (meshopt simplify) for distant instances | RND-02, RND-03 | P2 | Todo | 1. A 20 M-tri mesh orbits at GPU p99 ≤ 12 ms (2560×1440, 4× MSAA, owner GPU). 2. No regression > 5 % on the 5 M bench. 3. Picking is still exact (RND-04 tests pass on clustered meshes). |
| RND-15 | View cube hover feedback (owner 2026-11-29, Fusion-style): the face, edge or corner of the view cube under the cursor is highlighted before clicking, and the cursor shows it is clickable | RND-11 | P1 | Done | 1. Hovering each of the 26 regions (6 faces, 12 edges, 8 corners) highlights exactly that region (pick test over sampled cursor positions). 2. Clicking a highlighted region goes to that view, as today. |
| RND-16 | Navigation tool state (owner 2026-11-29): the Orbit, Pan and Zoom buttons in the nav bar show whether their mode is active (selected style while the mode is on, plain when off), and toggling a mode from the keyboard or mouse updates them | RND-11 | P1 | Done | 1. Each button is drawn selected exactly while its mode is active (test over the three modes and Esc). 2. The state is visible in both themes. |
| RND-17 | Ground grid (owner 2026-11-29, Fusion-style): an adaptive grid on the ground plane (XY, or the up-axis plane) in every workspace, fading with distance, with major/minor lines from the view scale, behind geometry; toggled in the nav bar and remembered per user | RND-07 | P1 | Done | 1. The grid shows by default in an empty design and with bodies, is drawn behind geometry and does not take picks. 2. Line spacing adapts with zoom (test over 3 zoom levels: 1, 10, 100 mm majors). 3. The toggle hides and shows it; the setting survives a restart. 4. The viewport frame budget (S10) is still met with the grid on. |

**Notes on the table:**
- RND-01's dependency is **FND-09**, the shared `Gpu` (repointed from FND-04, as agreed in the
  S00 refinement). Its gate is ADR-004/005, cleared 2026-10-20.
- RND-01 replaces the old "spin a 1 M-tri mesh" goal with measurable criteria. Navigation and
  the view cube moved from RND-01 to the new **RND-11**, so the spike stays at 2–3 days.
- Edges, silhouettes and line rendering moved from RND-02 to the new **RND-12**. RND-02 keeps
  shading, MSAA and the bench. The 5 M-tri vision budget is proved twice: shading-only in
  RND-02, with edges in RND-12.
- RND-04 now depends on RND-12 (edge picking needs the line renderer) and RND-03.
- Text: MSDF dropped in favour of egui-painted labels (see Refinement log).

## Testing
- **Unit tests (no GPU):**
  - camera math: project/unproject round-trip ≤ 1e-9 relative, ray through pixel centres;
  - all `nav` behaviour (RND-11);
  - `legend` ticks, `colormap_rgb` tables;
  - pick resolution priority, on synthetic id/depth arrays;
  - `MeshData` validation;
  - instance dirty tracking.
- **GPU tests** (`gpu_*`, nextest group `gpu`):
  - run on WARP in CI (`AMG_WGPU_BACKEND=warp`, `AMG_REQUIRE_GPU=1`) and on DX12 locally;
  - pixel-assertion tests per WP (Done-when);
  - both pick backends forced via `RendererConfig::pick_backend`.
- **Golden images (RND-09):** `tests/golden/render/*.png`, blessed on WARP, thresholds in note
  §15.
- **Benchmarks** (owner machine; WARP is too slow, so CI runs them only with
  `cargo bench -- --test`):
  - `benches/viewport.rs`: 1 M / 5 M / 20 M tris, styles, fields, sections, picking;
  - `benches/scene.rs`: encode with N instances, upload throughput.

  Results go in the PR description. The vision row "Viewport, 5 M-triangle mesh, orbit
  ≥ 60 fps" maps to FND-08 `budget/viewport_5m`, implemented by the RND-02/RND-12 bench.
- **Determinism:** two captures of the same scene on WARP are bit-identical.

## Performance targets
Reference machine (vision doc: RTX 5060 Ti, DX12), release build. Primary resolution is
2560×1440 at 4× MSAA (owner question 1). Derivation: note §18.

| Scenario | Target |
|---|---|
| 5 M tris, ShadedVisibleEdges, orbit (**vision budget**) | GPU p99 ≤ 12 ms, wall p99 ≤ 16.6 ms (≥ 60 fps) |
| 5 M tris, Shaded only | GPU p99 ≤ 9 ms |
| 1 M tris, 1920×1080, 4× MSAA (RND-01 spike) | wall p99 ≤ 16.7 ms, GPU p50 ≤ 4 ms (≤ 3 ms after RND-02) |
| 20 M tris (RND-14) | GPU p99 ≤ 12 ms |
| CPU `encode`, 10 k instances | ≤ 2 ms p99 |
| `upload_mesh` 5 M tris (job thread) | ≤ 300 ms; UI insert ≤ 50 µs |
| Pick result latency / GPU cost at 5 M tris | ≤ 2 frames / ≤ 2 ms |
| Section caps, WBOIT, overlays (each, incremental) | ≤ 1 ms, ≤ 2 ms, ≤ 0.5 ms |
| Core pipeline creation at start-up (cold-start budget < 2 s) | ≤ 150 ms |
| VRAM per triangle of a closed smooth mesh | ≈ 20 B (16 B/vertex × V≈T/2 + 12 B/tri) |

## Open questions
1. **(owner)** Monitor resolution and refresh rate for the 60 fps budget. The targets assume
   2560×1440 at 4× MSAA. If the main monitor is 4K, either the 5 M budget is set at 4K with
   2× MSAA, or it stays at 1440p-equivalent. *Recommended:* measure at the owner's native
   resolution with 4× MSAA, and fall back to 2× MSAA at 4K if the target is missed.
   **Resolved 2026-10-20 (owner, QUESTIONS #26):** monitor unknown; measure at native
   resolution with 4× MSAA (2× allowed at 4K). The owner confirms the hardware later.
2. **(owner, shared with S11 Open question 1)** egui 0.37 vs 0.36. egui_dock 0.21.1 requires
   egui ^0.36. egui-wgpu 0.36 and 0.37 both use wgpu 30 with an identical `CallbackTrait`, so
   `amg-render` works with either version, and RND-01 pins whatever S11 decides (S11 default:
   0.36.2 until egui_dock 0.22). The workspace has one egui version.
   **Resolved 2026-10-20 (owner, QUESTIONS #23):** pin egui/eframe/egui-wgpu to 0.36.2 until
   egui_dock supports 0.37. RND-01 uses 0.36.2; the `eframe = "0.37.0"` mentions in this spec
   read 0.36.2 (`CallbackTrait` is identical).
3. Resolved: DX12 has no `CLIP_DISTANCES`, so section planes use `discard`, and caps use a
   one-pass ray–plane back-face method (note §10).
4. Resolved: MSDF text is dropped for Phase 1; egui paints screen-space labels (note §12).
5. Resolved in RND-01 (measurement, not an owner decision): whether the FXC shader compiler is
   fast enough at start-up or `StaticDxc` is adopted (note §16).
6. Resolved: there is no automatic device re-creation after device loss. The app offers save
   and restart (note §17).

## Refinement log
**2026-10-20 — S10 refinement (lane D agent).**

*Researched (docs.rs, crates.io, release notes, papers; versions as of 2026-10-20):*
- **egui-wgpu 0.37.0** (2026-10-15, MSRV 1.95, `wgpu ^30`):
  - `CallbackTrait` (`prepare`/`finish_prepare`/`paint` with `RenderPass<'static>`), identical
    in 0.36.1;
  - `Callback::new_paint_callback`;
  - `WgpuSetup::{CreateNew, Existing}`, `WgpuSetupExisting { instance, adapter, device, queue }`;
  - `RenderState` fields (incl. `target_format`, `renderer: Arc<RwLock<Renderer>>`);
  - `RendererOptions` (msaa/depth/dithering/predictable);
  - `WgpuConfiguration { surface: SurfaceConfig, wgpu_setup, on_surface_status }`;
  - `Renderer::register_native_texture` (the fallback integration).
- **eframe 0.37.0:** `NativeOptions { renderer, wgpu_options, multisampling, depth_buffer, … }`,
  `CreationContext::wgpu_render_state`.
- **epaint:** `PaintCallbackInfo { viewport, clip_rect, pixels_per_point, screen_size_px }`.
- **wgpu 30.0.1** (2026-08-22):
  - feature backend table: `PRIMITIVE_INDEX` (DX12/Vulkan, perf caveat), `CLIP_DISTANCES`
    (not DX12), `SHADER_F64` (Vulkan only), `CONSERVATIVE_RASTERIZATION` (Vulkan only),
    `POLYGON_MODE_LINE`;
  - `Device` is `PartialEq + Send + Sync`;
  - `poll(PollType)`, device-lost callback, error scopes;
  - v30 breaking changes: optional vertex buffer layouts, explicit `@interpolate(flat)` for
    integer varyings, `Queue::present`, fallible `get_mapped_range`, `dispatch_workgroups`;
  - `Dx12Compiler` (FXC default; `StaticDxc` via `static-dxc` / `mach-dxcompiler-rs`).
- **Other crates:** egui_dock 0.21.1 requires egui ^0.36; `meshopt` 0.7.0, `png` 0.18.1,
  `fdsm` 0.8.0 licences.
- **Papers and prior art:**
  - McGuire & Bavoil 2013 (WBOIT);
  - Cigolle et al. 2014 (oct normals);
  - reversed-Z (Reed 2015);
  - relative-to-eye rendering;
  - Fusion visual styles, analyses and view cube behaviour.

*Decided:* see Design 1–12. Key choices:
- `CallbackTrait` offscreen flow over a native-texture image;
- RTE + reversed-Z;
- off-thread upload via `Send + Sync` device;
- no depth pre-pass by default;
- discard-based sections with one-pass caps;
- `Rg32Uint` id buffer with a vertex-pulling fallback;
- capsule-SDF wide lines;
- egui text instead of MSDF;
- analysis formulas as single definitions (note §11);
- world up +Z.

*Changed:*
- Status Draft → Refined.
- Scope, concrete Interfaces, Testing, Performance targets, Open questions added.
- Depends-on row is now explicit.
- The scene adapter is **not** in S10. A first draft of this refinement had adapter WPs, but
  S11 (refined in parallel) owns the adapter as UI-20/UI-22, so they were dropped and S10
  defines the contract instead (§Design). S11's requests R-S10-1..10 are answered there and in
  Interfaces:
  - highlight layers, preview layer, icon sprites with UV, filled polygons;
  - `Camera::view_matrix`/`proj_matrix`, `look_at_plane`, `view_cube`/`nav_bar` widgets;
  - device-lost flag, offscreen capture.

  Two deviations: labels are egui-painted rather than MSDF, and select-through is a CPU ray
  cast in S11's `PickService`, not an id-buffer feature. Navigation preset tables stay in S11
  (`NavPreset`).
- WPs:
  - RND-01 re-scoped as a concrete Phase-0 spike, dep FND-04 → **FND-09**;
  - RND-02 split (lines/edges/silhouettes → new **RND-12**);
  - RND-04 deps → RND-12, RND-03;
  - RND-05..08 gain RND-03 where they need scene features;
  - RND-07: MSDF → egui labels, plus image planes (IO-10) and grid (AM-03);
  - new **RND-11** (navigation + view cube + nav bar, moved out of RND-01), **RND-12**
    (lines/points/silhouettes), **RND-13** (device loss + diagnostics), **RND-14**
    (meshlets/LOD, P2).
- Every WP has a measurable Done-when.

*Design note created:* [`docs/notes/viewport-rendering.md`](../notes/viewport-rendering.md).

*Roadmap / cross-spec follow-ups (not edited here):*
- **Phase placement:**
  - Phase 0: RND-01;
  - Phase 1, lane D: RND-02, 03, 04, 06, 07, 08, 11, 12;
  - Phase 2: RND-13;
  - Phase 3: RND-05, RND-09 (RND-09 may move to Phase 2; it only needs RND-02);
  - Phase 5: RND-10, RND-14.

  No WP moves earlier than its deps.
- **Dependants to repoint (in their specs):**
  - UI-03 should also depend on RND-11;
  - AM-03 on RND-07 (grid/plate);
  - IO-10 on RND-07 (image planes);
  - IMP-05 keeps RND-03 (`ExternalLayer`).
- Requests to S00, S02, S07 and S11: §Interfaces "Needed from other specs".

### 2026-11-09 - RND-01 mesh spinning in an egui window (spike)

*Landed in `crates/amg-render`:* `Renderer` with per-view targets (Rgba16Float ×1/×4, Depth32Float
reversed-Z, resolve, final Rgba8UnormSrgb), f64 `Camera` with RTE matrices and `CameraUniform`,
Lambert + headlight pipeline (smooth, or flat from derivatives), `upload_mesh`, minimal
`RenderScene`, `capture`, GPU timestamps, `egui_glue::{install, with_renderer, shares_device,
Viewport}`, the `spin` example and `tests/gpu.rs`. egui/eframe/egui-wgpu are **0.36.2** wherever
this spec says 0.37 (QUESTIONS #23).

*Measured on the owner machine (RTX 5060 Ti, DX12, release, 1920×1080, 4× MSAA, 1 003 520 tris,
600 frames, `AutoNoVsync`, other builds running on the machine):*
- frame wall p50 0.522 ms, p99 1.029 ms; GPU p50 0.228 ms, p99 0.242 ms (opaque start to final
  end, so egui's own pass is excluded); 17.9 % of the frame covered.
- 5 M tris: wall p99 1.580 ms, GPU p50 0.597 ms, so GPU time does scale with triangle count.
- Stress (debug, `VALIDATION` flag, 10 s, 200 k tris): 1786 frames, 1766 target-size changes,
  29 MSAA toggles, 0 wgpu validation errors. Whether the DX12 debug layer itself was active was
  not confirmed; the count covers wgpu's validation and any errors it logs.

*Shader compilers (Done-when 6, core set at MSAA 4, three rounds each):*

| Compiler | `Renderer::new` | Slowest pipeline |
|---|---|---|
| FXC | 33.4–36.3 ms | 16.5 ms |
| DynamicDxc (Windows SDK 10.0.26100 `dxcompiler.dll`) | 36.5–76.0 ms | 31.4 ms (first round) |

**Choice: stay on FXC.** It is well inside the note §16 limits (150 ms total, 50 ms per
pipeline), so `StaticDxc` is not adopted. **`StaticDxc` itself was not measured:**
`mach-dxcompiler-rs` needs `atls.lib`, this machine's MSVC Build Tools have no ATL component, and
the library really uses ATL symbols (`ATL::_AtlBaseModule`), so an empty stub does not link.
DynamicDxc is the same compiler family and stands in as a proxy. To finish the item literally,
install the MSVC ATL component and run
`cargo run -p amg-render --release --example spin --features static-dxc -- --measure-shaders`.

*Deviations:*
- `install` compares the instance as well as the device. wgpu 30's `Device` equality only
  compares an id local to its instance, so two separate `Gpu`s compare equal and the check in
  Design 1 / note §1.1 cannot detect a mismatch (the `DeviceMismatch` test caught this).
  `egui_glue::shares_device` holds the combined check.
- Subset of §Interfaces, later WPs add the rest: `RendererConfig` has only `msaa_samples`;
  `Instance`, `Material`, `MeshData`, `FrameStats` and `RenderScene` carry only what the spike
  draws; `ViewStyle` is `{ background, flat_shading }`, `Background` only `Solid`; `RgbaImage` has
  no PNG methods (RND-09). Normals are `Float32x3`, oct encoding is RND-02.
- Additive API not in §Interfaces: `Renderer::{set_msaa_samples, msaa_samples, set_view_size,
  core_pipeline_timings, drain_gpu_timings}`, `PipelineTiming`, `RgbaImage::pixel`,
  `Instance::new`, `GpuMesh::has_normals`, `Camera::default_near`, `egui_glue::shares_device`,
  cargo feature `static-dxc`.
- `--bench` and `--stress` run uncapped (`AutoNoVsync`) so they measure frame cost and not the
  monitor refresh; `amg-app` stays on `HIGH_THROUGHPUT` as requested above.
- Round-trip test: `unproject` takes an f32 depth, so 1e-9 relative holds for the internal f64
  path; the public path is limited by the depth step.

*Leftovers:*
- Done-when 6: the `StaticDxc` number (above).
- RND-11: the orthographic depth range is a placeholder (about 1000 × distance, f32 depth step
  about 0.02 mm at 160 mm); fit it to the visible bounds as note §3 says.
- RND-02: oct normals, override-constant variants, `benches/viewport.rs`; MSAA pipelines not yet
  built are compiled synchronously in `set_msaa_samples`.
- Back faces are culled, so open or inconsistently wound STLs show holes; RND-02 decides
  double-sided handling.

### 2026-11-10 - owner decisions on `static-dxc`
- MSVC ATL is not installed for now, so RND-01 Done-when 6 (the `StaticDxc` measurement) stays
  partial. Revisit when DX12 shader compile time matters.
- `static-dxc` downloads a prebuilt DXC archive at build time, and one CI run failed on that
  download. CI no longer builds it: the all-features clippy excludes amg-render, and a separate
  step lints amg-render with every feature except `static-dxc`. It stays a local-only feature.

### 2026-11-10 - RND-03 `RenderScene`

*Landed in `crates/amg-render` (status `Review`):*
- **Scene.** `RenderScene` keeps meshes in a slotmap and instances in a dense table: slot `i` of
  the key, `Instance`, 128-byte record and world bounding sphere vectors is one instance, and
  removal swaps the last slot in. `instance_mut` marks the slot dirty. The next `encode` rebuilds
  only dirty records and writes each run of adjacent dirty slots with one `write_buffer`; the
  buffer grows by powers of two (all records rewritten, views rebind). Several instances share a
  `GpuMesh`. `Layer` (`Model`, `Preview`, `Ghost`, `Construction`) plus a per-view `LayerMask`
  (`View::layers`). `visible_bounds`, `gpu_bytes`, `instance_count`, `mesh_count`, `revision`.
- **Instance record is camera independent** (`scene::InstanceRecord`, `shaders/mesh.wgsl`): the
  world-from-local linear part (`lin`, `w` = high part of the translation), the low part of the
  translation, the normal matrix and the colour. The shader computes
  `lin * local + (t_hi - eye_hi) + (t_lo - eye_lo)` (`eye_relative` in `camera.wgsl`), so a moving
  camera rewrites nothing and one transform rewrites exactly 128 B. RND-01's per-frame
  `T(-eye) * M` matrix is gone; the RTE far-origin tests still pass within 1 LSB. The `w` of the
  three normal columns is reserved for pick id and flags (RND-04/05).
- **Draw plan** (`cull.rs`): f64 Gribb-Hartmann frustum from `proj * view` (reversed-Z, infinite
  far dropped), sphere test per instance, instances grouped by (pipeline, mesh) and ordered front
  to back inside a group, groups ordered front to back inside a pipeline. A per-view `u32` storage
  buffer holds the visible slots in draw order and each group is one instanced `draw_indexed`
  (`first_instance` = offset into that list), so 10 k instances over 100 meshes are 100 draws.
  `FrameStats::culled` counts frustum rejects.
- **Several views over one scene:** `Renderer::capture_many` encodes views into one encoder and
  one submit; the instance records are shared, each view has its own camera uniform and visible list.
- **`upload_mesh`:** validates (index range, finite positions and normals, finite origin, lengths)
  and returns `InvalidData` naming the offending index or vertex; `TooLarge { what, bytes, limit }`
  against `max_buffer_size`; copies through the mapped range in 256 k-element chunks with
  `ctx.checkpoint()` after every chunk. Bounds come from the same pass.
- **`ExternalLayer`** (`set_external_layer`, `shaders/external.wgsl`): fullscreen pass at the end of
  the opaque pass; reads colour (Rgba16Float, premultiplied) and reversed-Z depth (R32Float) with
  `textureLoad`, skips depth 0, premultiplied over blend, depth test `GreaterEqual` and depth
  write via `frag_depth`. A layer whose size differs from the view is skipped.
- **`CameraUniform` / `camera.wgsl`:** layout unchanged (240 B); a unit test pins every offset and
  the WGSL field text. `camera.wgsl` gained `eye_relative`. `PickId` is defined at the crate root
  (used by `ExternalLayer::pick`; RND-04 uses it for picking).

*Evidence (Done-when, `tests/scene.rs` and `benches/scene.rs`; 56 tests pass on WARP, `cargo clippy
--workspace --all-targets -D warnings` is clean):*
1. **Encode 10 k instances / 100 meshes**, RTX 5060 Ti / DX12, release, 1280x720, machine busy with
   other builds: p50 0.616 ms, p99 0.946 ms over 2000 frames (budget 2 ms; asserted with
   `AMG_STRICT_TIMING=1`); criterion mean 0.649 ms, with one dirty instance 0.664 ms. All 10 000
   were in view, so this is the no-culling worst case.
2. **One changed transform = 128 B:** `gpu_one_transform_change_rewrites_exactly_128_bytes` counts
   `Renderer::instance_bytes_uploaded()`: first frame 50 x 128, camera move 0, one transform 128,
   one colour 128, three edits of one instance 128, removing the last instance 0, removing another
   128 (the swapped-in record).
3. **Upload:** `upload_mesh` of 4 999 122 triangles (90 MB) on a thread took 40.6 ms on the owner
   GPU (budget 300 ms). `insert_mesh`: p50 100 ns, p99 1 us, max 52.6 us over 2000 inserts (budget
   50 us, p99 asserted). Cancelling mid-upload (cancel at 3-30 ms into a 5 M-tri upload, 5 of 6
   runs were still running): worst latency from `cancel()` to `Cancelled` 14.3 ms (budget 20 ms,
   asserted under strict timing). That is close: the longest uninterruptible step is probably the 60 MB
   mapped allocation (not profiled), so a slower driver could exceed 20 ms.
4. **ExternalLayer:** `gpu_external_layer_composites_with_correct_occlusion_on_both_sides` puts a
   plane at view depth 265 mm through a cube rotated 45 degrees (nearest edge 229 mm, side faces to
   300 mm) and checks every pixel against a CPU ray cast (pixels whose 4-neighbours disagree, the
   silhouette and the intersection line, are skipped): cube in front of the plane and plane in
   front of the cube both match, plus empty (depth 0) texels leave the scene alone, and removing
   the layer removes the plane.
5. **Two views:** `gpu_two_views_with_different_cameras_render_one_scene_in_one_frame` (perspective
   and orthographic, different sizes, one `capture_many`): each equals the capture of that view
   alone, and the records were written once.
6. **1000 add/remove cycles:** `gpu_add_remove_cycles_return_gpu_bytes_to_baseline` (alternating
   removal order, so swap and tail removal both run) holds `gpu_bytes`, mesh count and instance
   count at the baseline after every cycle. `gpu_bytes` counts mesh buffers only; the shared
   instance buffer and per-view visible lists are not in it (RND-13 adds them to the VRAM counters).
7. **InvalidData:** index one past the end and a NaN position, both unit-tested without a GPU
   (`validate`) and through `upload_mesh`; also infinite positions, NaN normals, bad lengths, a
   non-finite origin. `TooLarge` is unit-tested through `check_size` (no device in CI has a limit
   small enough to hit with a real upload).

*Deviations:*
- The instance record differs from note §8 (RTE matrix 64 + normal 48 + ...): it holds the
  camera-independent linear part and a split translation, because a per-frame RTE matrix cannot
  satisfy Done-when 2 (one transform = 128 B) when the camera moves. Pick id, flags and material
  index are not in it yet (reserved `w` lanes).
- Draws are grouped per (pipeline, mesh) and ordered front to back by group, not strictly per
  instance across meshes; this is what lets 10 k instances be 100 draws. Overdraw cost between
  groups is the open question for RND-02's pre-pass decision.
- `Layer::Ghost` is drawn like the other layers until RND-05 adds the transparency pass; use
  `View::layers` to hide it. (RND-05: ghosts are now drawn translucent, see its log entry.)
- Not in this WP although listed in the row's title: `EdgesKey`, `PointsKey`, `FieldKey`,
  `ImageKey` and `upload_edges` / `upload_points` / `upload_*_field` / `upload_image`. The types
  they return belong to RND-12 (edges, points), RND-08 (fields) and RND-07 (images), and the
  `Instance` fields that reference them arrive with those WPs. `upload_mesh` is the only upload
  with the checkpoint, `TooLarge` and `InvalidData` behaviour; the others should reuse
  `upload::{validate, check_size, upload_chunked}`.
- `Material`, `Shading`, highlight layers and section planes of the §Interfaces `RenderScene`
  are RND-02/04/06/08 and were not started. `MeshData` has no `face_ranges` (RND-04).
- Additive API not in §Interfaces: `Renderer::{capture_many, instance_bytes_uploaded}`,
  `RenderScene::{mesh_ref, instance_count, mesh_count, external_layer}`, `View::layers`,
  `LayerMask`, `FrameStats::culled`.
- `Cargo.lock` gains the `criterion` dev-dependency edge for `amg-render` (workspace dependency,
  already listed in THIRD_PARTY.md); no new third-party crate.

*Leftovers:*
- Cancel latency (14.3 ms vs 20 ms) has little margin; if it fails on another machine, allocate in
  smaller buffers or move the allocation before the validation pass.
- The encode bench has no culled instances; a bench with half the scene off-screen would show
  the culling gain. The sort cost grows with visible instances (one sort of the visible items per
  view per frame).
- `ExternalLayer` is composited with one colour and depth per pixel; at an MSAA edge the layer colour
  is the same for all covered samples, so the layer itself is not antialiased (the resolve smooths
  its intersection with geometry only).

### 2026-11-12 - RND-02 shading and visual-style framework

*Landed in `crates/amg-render` (status `Review`):*
- **Lighting** (`shading.rs`, `shaders/shading.wgsl`): `Lighting::{Studio, Matcap, Flat}` on
  `ViewStyle::lighting`.
  - Studio is PBR-lite: camera-locked key and fill lights, GGX with Schlick Fresnel and
    Schlick-GGX visibility (k = a/2), and a hemisphere ambient (sky towards world +Z, ground
    below) that also lights half the specular colour.
  - Matcap is a procedural clay look (wrap diffuse, tight highlight, rim). It uses the view
    normal only and is tinted by the base colour.
  - Flat is the RND-01 headlight Lambert.
  - The public CPU reference `shade_reference` uses the same constants. They are generated into
    the WGSL from the Rust module, so there is one definition.
- **`Material`** gains `metallic`, `roughness` (default 0.0 / 0.5) and `cap_color` (stored for
  RND-06). Metallic and roughness are packed with `pack2x16unorm` into the former `t_lo.w` of the
  128-byte instance record (now `t_lo: vec3` + `material: u32`), so a material change rewrites
  only that record.
- **Octahedral normals:** `upload_mesh` encodes normals to `Snorm16x2` (4 B/vertex, Cigolle et
  al.) chunk by chunk with checkpoints. `oct_encode` / `oct_decode` are public. Smooth meshes now
  cost 16 B/vertex + 12 B/triangle.
- **Normal target:** the opaque pass writes the octahedral view normal to an `Rg16Float` target
  at the view's sample count. It is stored, holds `(0, 0)` where nothing is drawn, and has
  `COPY_SRC` at one sample. It is exposed as `Renderer::normal_texture` for the RND-12
  silhouettes.
- **Backgrounds:** `Background::Gradient { top, bottom }` is the default style. It is drawn as a
  far-plane triangle before the meshes. `Solid` still clears, so the earlier tests are
  bit-identical.
- **FXAA:** `ViewStyle::fxaa` runs a compact console-style FXAA in the final pass (written here
  from the whitepaper's algorithm, `shaders/post.wgsl`); without it the final pass is the plain
  copy.
- **Pipeline variants** (`pipelines.rs`):
  - The WGSL `override LIGHTING` picks the model. Cull mode, depth test (`Equal` after a
    pre-pass) and sample count are pipeline state.
  - Flat vs smooth is the vertex entry point. `vs_flat` passes a zero normal, so the fragment
    shader is the same and the DX12 backend compiles it once.
  - `Renderer::new` builds the **core set** of its configuration synchronously: Studio ×
    {flat, smooth} × {closed, double-sided}, background, external layer, final copy.
  - Every other variant (Matcap/Flat, the other sample count, pre-pass pipelines, FXAA) is
    requested on first need. It is built on the Interactive pool of `RendererConfig::jobs`, or on
    a short-lived thread when none is set. Until it is ready, the draw falls back to the core
    Studio pipeline.
  - `set_msaa_samples` / `set_depth_prepass` keep the previous configuration until the new core
    set is built (`active_msaa_samples`, `depth_prepass_active`).
  - `prepare_view`, `request_view_variants`, `wait_for_variants`, `pending_variants` and
    `variant_timings` serve headless renders and tests. A build that panics is reported and never
    retried.
- **Double-sided open meshes** (RND-01 leftover): meshes with `MeshData::closed == false` are
  drawn without back-face culling, and their back faces are lit with the flipped normal. Closed
  meshes keep culling.
- **Depth pre-pass:** `RendererConfig::depth_prepass` / `set_depth_prepass`. It draws a
  depth-only pass, then the opaque pass tests `Equal` with `@invariant` positions. It measured
  slower, so the default is **off**.
- **GPU timings:** up to three timed passes (`depth prepass`, `opaque`, `final`).
  `drain_gpu_timings` harvests before draining.
- **Bench** `benches/viewport.rs` (criterion harness; `-- --test` runs a 64x64, 20 k-tri
  version).

*Evidence (owner machine RTX 5060 Ti / DX12, release; other workers were building on the
machine):*
1. **Orbit bench.** `cargo bench -p amg-render --bench viewport`: 2560x1440, 4x MSAA, Studio, a
   600-frame orbit, two frames in flight.

   | Mesh | Pre-pass | Wall p50 / p99 | GPU p50 / p99 | Opaque p50 |
   |---|---|---|---|---|
   | 1 003 520 tris | off | 0.577 / 0.757 ms | 0.559 / 0.751 ms | 0.516 ms |
   | 1 003 520 tris | on | 0.758 / 0.983 ms | 0.738 / 0.959 ms | 0.511 ms (+ 0.187 pre-pass) |
   | 5 000 000 tris | off | 0.983 / 1.218 ms | 0.963 / 1.203 ms | 0.919 ms |
   | 5 000 000 tris | on | 1.448 / 1.707 ms | 1.430 / 1.689 ms | 0.889 ms (+ 0.495 pre-pass) |

   - Budgets: 5 M GPU p99 ≤ 9 ms (got 1.203) and wall p99 ≤ 16.6 ms (got 1.218); 1 M GPU p50
     ≤ 3 ms (got 0.559). They are asserted with `AMG_STRICT_TIMING=1`.
   - Criterion, one synchronous 5 M frame (encode, submit, wait): 1.33 ms.
2. **Depth pre-pass.** It is slower at both sizes (5 M p50 0.963 → 1.430 ms): the sphere has
   almost no overdraw, and the pre-pass adds a second geometry pass. **No pre-pass** stays the
   default. The code stays as an option so RND-12/14 can re-measure with real CAD scenes.
   `gpu_depth_prepass_renders_like_the_single_pass` checks that both draw the same image.
3. **VRAM.** In `gpu_flat_mesh_vram_is_12_bytes_per_vertex_and_per_triangle`, an icosphere with
   2562 vertices and 5120 triangles takes exactly 12 V + 12 T = 92 184 B without normals and
   16 V + 12 T = 102 432 B with them. That is 20.01 B/tri, matching the "≈ 20 B" in Performance
   targets.
4. **Headless tests (WARP and DX12).**
   - `gpu_lighting_matches_the_cpu_reference_at_known_normals` checks 252 pixels: 21 normals × 3
     lighting models × dielectric/metal × oct/derivative normals. Worst channel difference 1/255
     (limit 2).
   - `gpu_msaa4_and_fxaa_reduce_staircase_aliasing_on_a_tilted_quad` measures the RMS error
     against analytic pixel coverage over the 208 edge pixels of a quad tilted 7°: 1x 0.283,
     4x 0.083, 1x + FXAA 0.109.
   - Core pipeline set (`timing_core_pipeline_creation_within_budget`, release, FXC): 66.0–68.2 ms
     over three runs, the first right after the shader changed (budget 150 ms). Studio smooth
     takes 37–40 ms, Studio flat 10.5–10.9 ms, each double-sided pipeline 0.4–0.7 ms.
   - Before the fragment shader was shared, the set took 86–92 ms warm and 177.7 ms on its first
     run.

*Deviations:*
- `ViewStyle` has `background`, `flat_shading` (RND-01), `lighting` and `fxaa`. `visual`, `xray`
  and `silhouettes` arrive with RND-12 / RND-05. Lighting `Flat` is the headlight Lambert, not
  unlit.
- Additive API not in §Interfaces:
  - `RendererConfig::{depth_prepass, jobs}`;
  - `Renderer::{active_msaa_samples, set_depth_prepass, depth_prepass_active, pending_variants,
    request_view_variants, wait_for_variants, prepare_view, variant_timings, normal_texture}`;
  - `PipelineTiming::variant`;
  - `shade_reference`, `oct_encode`, `oct_decode`.
- `set_msaa_samples` no longer blocks, and `msaa_samples()` returns the requested count. The
  `spin` example's `--measure-shaders` now waits for the background MSAA 1 set and prints it
  separately.
- Flat vs smooth is not an `override` constant. It was at first, but then FXC compiled the same
  fragment shader twice, which cost 30–60 ms of the core set.
- The headless "wall" time is the interval between frame starts with two frames in flight. It
  excludes egui and presentation, which the RND-01 `spin --bench` covers.
- No new dependency; THIRD_PARTY.md is unchanged.

*Leftovers:*
- **Cold start.** With the old shaders, the core set took 177.7 ms on its first run. The new
  figure (68 ms) was measured while the driver cache still held the unchanged vertex stages. If
  cold start matters, build the core set on two threads or adopt DXC (note §16).
- The gradient background is not dithered, so 8-bit banding is possible on wide dark gradients.
- The normal target costs bandwidth even when nothing reads it (silhouettes are RND-12). If RND-12
  misses its budget, the first fallback in note §18 applies: drop the target when silhouettes are
  off.
- Pipeline creation errors still go to wgpu's uncaptured-error handler; RND-13 routes them to the
  logs.

### 2026-11-13 - RND-12 line and point renderer

*Landed in `crates/amg-render` (status `Review`):*
- **Edge and point sets** (`lines.rs`): `upload_edges(gpu, &EdgeData, ctx)` and
  `upload_points(gpu, &PointData, ctx)` validate (finite points and origin, polylines inside
  `points`, id count), check `max_buffer_size` (`TooLarge`) and upload with
  `upload::upload_chunked` and checkpoints, like `upload_mesh`. `EdgeData` is f32 points
  relative to an f64 origin, cut into `Polyline { first, len, id, closed }`; the id is the edge
  sub-id for RND-04 and is uploaded per segment. Each segment is two `vec4` (local position and
  arc length in mm); the sign bit of the arc marks a smooth join (turn < 20°) whose cap is
  skipped so translucent lines do not double-blend on tessellated curves.
- **Scene:** `RenderScene::{insert_edges, remove_edges, edges_ref, insert_points,
  remove_points, points_ref, edges_count, points_count}`. `Instance` gained `edges`, `points`,
  `edge_style: LineStyle`, `point_style: PointStyle`, `mesh_wireframe` and the constructors
  `new_edges` / `new_points` (edge-only and point-only instances, e.g. sketches). Bounds and the
  culling sphere cover mesh, edges and points. A 96-byte `LineRecord` per instance (colours,
  widths, dashes, hidden alpha, origin deltas of the edge and point sets) lives in a second
  storage buffer parallel to the 128-byte instance record (group 0, binding 4) and is written in
  the same dirty runs, so a style change rewrites 128 + 96 B. `instance_bytes_uploaded` still
  counts the 128-byte records only, so the RND-03 test is unchanged.
- **Wide lines** (`shaders/lines.wgsl`): six vertices per segment (non-indexed, no vertex
  buffer), expanded in screen space to half width + 1 px feather and extended past both ends;
  the fragment shader evaluates the capsule distance (round joins and caps, any width, analytic
  AA). Screen-space dashes come from the arc length converted with the pixel size at that depth.
  **View-space depth offset:** both ends move toward the eye along the eye ray by
  `(1.5 + width/2)` pixel sizes at their depth, so the screen position is unchanged and the
  offset scales with distance.
- **Passes** (`LinePlan`, inside the opaque pass after the meshes and the external layer):
  hidden (depth `Less`, dashed `HIDDEN_DASH_PX` = 5/4 px unless the style has its own dash, alpha
  `HIDDEN_ALPHA` = 0.4), visible (`GreaterEqual`) and always on top (`Always`). There is one
  instanced draw per (pass, geometry) run; the instance slots are appended to the view's visible
  list after the mesh plan's. `DepthMode::{Test, AlwaysOnTop, XRay { hidden_alpha }}` per style.
  Edges and points are culled with the instance sphere; `FrameStats::edge_segments` counts the
  drawn segments.
- **Points:** instanced quads with a circle distance, `PointStyle::size_px` diameter, same
  depth modes.
- **Visual styles** (`ViewStyle::visual: VisualStyle`, all six; default `ShadedVisibleEdges`).
  The wireframe styles draw no shaded faces; `WireframeHiddenEdges` and `WireframeVisibleEdges`
  draw the faces into depth only (`PipelineKind::Depth`, in the depth pre-pass slot) for
  hidden-line removal. **Triangle wireframe:** in the wireframe styles an instance with
  `mesh_wireframe` draws its mesh with `PolygonMode::Line` (`PipelineKind::Wire`) when the device
  has `POLYGON_MODE_LINE` and `RendererConfig::polygon_mode_line` is on (default). Otherwise, and
  for instances without `mesh_wireframe`, its edge set (feature edges) is drawn.
  `Renderer::triangle_wireframe()` reports which path is active.
- **Silhouettes** (`ViewStyle::{silhouettes, silhouette_color}`, `shaders/silhouette.wgsl`): a
  fullscreen pass over the resolved image after the opaque pass. It reads sample 0 of the normal
  and depth targets (Roberts cross; normal angle > 35° or linear-depth jump > 2 %). The depth
  target gets `TEXTURE_BINDING` and is stored only while silhouettes are on (the targets are
  rebuilt when the flag changes), so the default path keeps `StoreOp::Discard`.
- Line, point, wireframe, depth-only and silhouette pipelines are lazy variants
  (`request_view_variants` / `prepare_view`). Until they are built the draw is skipped, and a
  hidden-line wireframe style draws like `Wireframe` until its depth pipelines exist. GPU
  timings gain a `silhouettes` pass (up to four timed passes).
- **Bench** `benches/viewport.rs` adds 100 000 edge segments lying on the displaced sphere (50
  rings + 50 meridians × 1000 segments) and measures Shaded, ShadedVisibleEdges,
  ShadedHiddenEdges and ShadedVisibleEdges + silhouettes.

*Evidence (`tests/lines.rs`, 7 GPU tests; all 90 amg-render tests pass on WARP and on the RTX
5060 Ti / DX12; WARP exposes `POLYGON_MODE_LINE`, so the fallback is tested by turning it off in
`RendererConfig`):*
1. **No gaps:** `gpu_polylines_with_sharp_turns_have_no_gaps`: a polyline of 16 alternating
   170° hairpins and a gentle 10° spiral, at 1 px and 3 px, 1× and 4× MSAA. Every centre-line
   pixel is lit and the lit pixels are one 8-connected component.
2. **Edges on faces:** `gpu_edges_on_their_faces_are_visible_at_every_distance_and_hidden_behind`:
   a square, its diagonals and a circle on a face seen 40° off-normal at view distances 1e-2,
   1e-1, …, 1e5 mm (face scaled with the distance). 99.68 % of 3147 centre-line pixels are
   visible at every distance (≥ 99 % required). Edges 0.5 mm behind a 100 mm face at 250 mm in a
   1440 px tall view (0.144 mm/px): 0.00 % of 3493 pixels visible.
3. **Hidden-edge dashes:** `gpu_visual_styles_draw_visible_hidden_and_dashed_edges` on a cube
   with two known occluded edges. ShadedHiddenEdges: on-fraction 0.60 / 0.61 with 10 / 10 on-off
   transitions; WireframeHiddenEdges: 0.67 / 0.68 with 10 / 9. Absent (0.00) in Shaded,
   ShadedVisibleEdges and WireframeVisibleEdges; solid (1.00) in Wireframe. The front edge is
   solid in the five edge styles and absent in Shaded; faces are shaded only in the three
   shaded styles.
4. **Silhouettes:** `gpu_cylinder_silhouettes_are_present`: a side-on cylinder (r 30 mm, 96
   segments) has both limbs outlined on 56 / 56 rows against the background (1× and 4× MSAA) and
   against a white plane behind it; 0 outline pixels inside the cylinder, and 0 with silhouettes
   off.
5. **Budget** (`cargo bench -p amg-render --bench viewport`, owner RTX 5060 Ti / DX12, release,
   2560×1440, 4× MSAA, Studio, 600-frame orbit, 5 000 000 tris):

   | Style | Edge segments | Wall p50 / p99 | GPU p50 / p99 |
   |---|---|---|---|
   | Shaded | 0 | 0.983 / 1.232 ms | 0.962 / 1.226 ms |
   | ShadedVisibleEdges | 100 000 | 1.091 / **1.329** ms | 1.072 / **1.314** ms |
   | ShadedHiddenEdges | 100 000 | 1.211 / 1.493 ms | 1.191 / 1.454 ms |
   | ShadedVisibleEdges + silhouettes | 100 000 | 1.189 / 1.433 ms | 1.164 / 1.429 ms (silhouettes p50 0.093) |

   Budget GPU p99 ≤ 12 ms and wall p99 ≤ 16.6 ms: met (asserted under `AMG_STRICT_TIMING=1`).
   The RND-02 rows did not move (5 M, no pre-pass: GPU p50 0.962 ms, was 0.963). Other workers'
   builds were running on the machine.
- Unit tests (no GPU): `LineRecord` layout vs the WGSL struct, arc lengths and smooth-join
  flags, closed and degenerate polylines, out-of-range and NaN input, style-to-record mapping,
  the face/edge/hidden flags of the six styles.

*Deviations:*
- Note §6 describes a 4-vertex instanced quad per segment; here a segment is six vertices of a
  non-indexed draw, so the instance index stays the scene instance and one draw covers many
  instances.
- The depth offset is `(1.5 + width/2)` px rather than 1.5 px, so the far side of a wide line on
  a tilted face is not clipped by its own face.
- Additive API not in §Interfaces: `EdgeData`, `PointData`, `Polyline`, `GpuEdges`,
  `GpuPoints`, `upload_edges`, `upload_points`, `HIDDEN_DASH_PX`, `HIDDEN_ALPHA`, the `Instance`
  fields and constructors above, the `RenderScene` edge and point methods,
  `ViewStyle::silhouette_color`, `RendererConfig::polygon_mode_line`,
  `Renderer::triangle_wireframe`, `FrameStats::edge_segments`. `ViewStyle::xray` is RND-05.
- `OverlayList` (polylines, points, sprites) is RND-07. It should reuse the wide-line and point
  pipelines and `LineStyle` / `PointStyle` / `DepthMode` from `lines.rs`.
- No new dependency; THIRD_PARTY.md is unchanged.

*Leftovers:*
- Edge picking is RND-04 (the segment ids are uploaded but not read yet).
- `XRay` lines draw the hidden part solid at `hidden_alpha` unless the style is dashed (the
  hidden-edge visual styles always dash). Transparent bodies (RND-05) will need the hidden pass
  ordered with WBOIT.
- The adapter (S11) must supply feature edges for mesh bodies (S07 `feature_edges`). Without
  them, the fallback wireframe of a mesh shows nothing.
- Tooling: the shared target dir is also built from other worktrees, and cargo hashes workspace
  members by their workspace-relative path, so a stale artifact newer than the edited sources
  was reused once. `touch` the sources to force a rebuild.

### 2026-11-14 - RND-06 section planes

*Landed in `crates/amg-render` (status `Review`):*
- **API** (`section.rs`, re-exported): `SectionPlane { plane, caps, hatch, enabled }` (removes the
  side `plane.normal` points to), `Hatch { angle, spacing_px, color, cross }` (`Hatch::NONE`,
  default 45° every 8 px), `MAX_SECTIONS = 6`, `SectionKey`, `CAP_SUB`,
  `RenderScene::{add_section, section, section_mut, remove_section, section_count,
  active_sections}` (the first six enabled planes in insertion order apply), `Instance::sectioned`
  (default true), `View::sections_enabled` (default true), and the f64 helper
  `section_cap_point(planes, ray) -> Option<(plane index, point)>` (entry of the ray into the
  kept region, projected onto the plane; the CPU twin of `section_cap` for RND-04 cap picks).
  `Material::cap_color` (RND-02) is now used: `None` = base colour × 0.55.
- **Clipping in every pipeline.** A per-view `SectionUniform` (496 B, group 0 binding 5: planes in
  eye-relative coordinates as `(n, d)` computed in f64, hatch axes) and `shaders/section.wgsl`
  with the shared functions `section_clipped`, `section_ray`, `section_cap`,
  `section_hatch_coords`, `section_hatch_gradient`, `section_mark`. The mesh, depth-only, wide-line,
  point and `POLYGON_MODE_LINE` wireframe pipelines have a clipped variant (WGSL override `CLIP`,
  part of `PipelineKey`), built lazily; views without active planes keep the unclipped pipelines
  and so lose nothing (the RND-02/RND-12 bench rows did not move). Lines clip per fragment with
  the perspective-correct point along the segment; the per-instance `sectioned` flag and the cap
  colour ride in the reserved `hidden.zw` of the 96-byte line record (the 128-byte instance record
  is unchanged, so RND-03 Done-when 2 still holds).
- **CPU classification** (`cull.rs`): the draw plan tests each sectioned instance's bounding
  sphere against the planes: entirely removed instances are skipped (`FrameStats::sectioned_away`),
  entirely kept ones draw unclipped, only cut ones go into clipped groups (`FrameStats::clipped`).
- **Caps.** A cut closed mesh is drawn by its clipped pipeline without culling (override `CAPS`).
  Back faces go through the ordinary depth test against their own depth, so only back faces seen
  through the cut survive; there the fragment shader casts the view ray and finds where it enters
  the kept region (note §10). The fragment shows the instance's cap colour with the plane's hatch
  and writes the plane normal into the normal target, marked with the plane index
  (`x + 4 (k + 1)`). Then a **cap depth pass** (fullscreen, per sample, depth attachment only, reads
  the marks, `frag_depth` = the plane's depth at the sample) moves cap depth onto the plane, and
  the opaque pass continues as an `edges` pass (external layer, lines, points, resolve) that
  depth-tests against the caps. Open meshes (`closed == false`) never get caps and show shaded
  back faces. A plane with `caps == false` shows the kept back faces shaded.
- **Bounded kept regions** (two planes or more, e.g. a box section lying inside a body): back faces
  past the exit of the kept region are cap candidates too, and front faces past the exit are drawn
  first as depth-only occluders (`CapOccluder`), so a cap appears exactly where the first surface
  after the entry point is a back face (inside the body), whatever was clipped.
- **Hatching** is screen-constant: the CPU sets the spacing in mm = `spacing_px` × the pixel size at
  the camera target's projection onto the plane, and the shader antialiases 1-px lines with the
  analytic screen gradient of the hatch coordinate (lines closer than 3 px fade out). Cross
  hatching draws a second set at +90°.
- **Silhouettes** decode the cap marks (`silhouette.wgsl`), so caps outline like other faces.
  `GpuTimings` gains `cap depth` and `edges` passes when caps are drawn; `FrameStats` gains
  `clipped`, `capped`, `sectioned_away`.
- **Bench** `benches/viewport.rs`: the 5 M sphere in `Shaded` with no planes, one plane through the
  centre (hatched cap) and a three-plane corner cut; `AMG_BENCH_SECTIONS_ONLY=1` runs only these.

*Evidence (`tests/section.rs`, 8 GPU tests; all 103 amg-render tests pass on WARP and on the
RTX 5060 Ti / DX12; clippy `-p amg-render --all-targets -D warnings` clean):*
1. **Watertight cap** (`gpu_closed_sphere_cut_shows_a_watertight_cap`): a closed UV sphere r = 10
   (256 segments, equator ring at z = 0) cut by z = 0 seen from +Z: in the projected circle shrunk
   by 1 px, 0 of 32 288 pixels (ortho, radius 102.4 px) and 0 of 23 708 (perspective, 87.9 px)
   are not cap or hatch colour, at 1× and 4× MSAA; no cap colour 1.5 px outside; two captures are
   bit-identical.
2. **L-shaped cap** (`gpu_cube_cut_by_two_planes_gives_an_l_shaped_cap`): a 100 mm cube with x > 0
   and y > 0 removed, oblique orthographic view: all 5344 pixels 1.5 px inside the two projected
   cap rectangles are cap colour (1× and 4×); none 1.5 px outside them, except 1 pixel (1×) / 0
   (4×) on the silhouette of the kept block (see Leftovers).
3. **Open mesh** (`gpu_open_mesh_draws_no_cap`): the same sphere with `closed == false` has 0 cap
   pixels and its inside shows shaded back faces; with `closed == true`, 8188 cap pixels.
4. **Hatch spacing** (`gpu_hatch_spacing_is_constant_on_screen`): 1× MSAA, lines at 0° and 30°,
   orthographic and perspective, world scale 0.01×–100× (view framing the cap) and camera zoom
   1×–100× into a fixed sphere: the spacing perpendicular to the lines measured from line centres
   along the centre column is 7.50–8.00 px at 0° (mean 7.978) and 7.86–8.41 px at 30° (mean
   8.007) in all 32 cases (8 ± 1 required).
5. **Picking: moved to RND-04** (coordinator decision, see Deviations).
6. **Overhead** (`cargo bench -p amg-render --bench viewport`, owner RTX 5060 Ti / DX12, release,
   2560×1440, 4× MSAA, Studio, `Shaded`, 600-frame orbit, 5 000 000 tris; run alone):

   | Planes | Wall p50 / p99 | GPU p50 / p99 | Overhead GPU p50 / p99 | Passes p50 |
   |---|---|---|---|---|
   | none | 0.982 / 1.167 ms | 0.962 / 1.028 ms | — | opaque 0.918 |
   | 1 (through the centre) | 1.921 / 2.085 ms | 1.902 / 2.016 ms | **+0.940 / +0.988 ms** | opaque 1.658, cap depth 0.111, edges 0.086 |
   | 3 (corner, with occluders) | 2.490 / 2.658 ms | 2.463 / 2.573 ms | +1.501 / +1.545 ms | opaque 2.236, cap depth 0.108, edges 0.075 |

   The one-plane case meets the 1 ms budget (asserted under `AMG_STRICT_TIMING=1`) with little
   margin; the three-plane corner cut exceeds it and is reported only. The RND-02/RND-12 rows are
   unchanged (5 M `Shaded` GPU p50 0.961 ms, `ShadedVisibleEdges` p99 1.155 ms).
- More GPU tests: the bore of a tube cut lengthwise shows its inner wall, not a cap (1× and 4×),
  and a slab |y| ≤ 10 through the tube caps the wall and not the bore (occluders); edges and
  points above the plane are clipped, the kept part of an edge is drawn, an edge seen through the
  cap is hidden by the cap depth, the triangle wireframe is clipped and an unsectioned instance is
  not; a disabled plane, `View::sections_enabled == false` and a removed plane clip nothing; a
  six-plane box section inside the cube shows caps on all 5516 pixels of the projected inner box
  and none outside; the depth pre-pass renders like the single pass (0 values differ by > 2) and
  silhouettes leave the cap interior alone.
- Unit tests: uniform layout vs WGSL, sphere classification, `section_cap_point` (entry plane,
  inside/never-entering rays, a point 1e5 mm from the origin on its plane within 1e-6 mm),
  hatch axes and spacing in the uniform, plan split into kept / clipped / removed instances.

*Deviations:*
- **Done-when 5 (picking) moved to RND-04** (coordinator decision 2026-11-14: nobody is on RND-04,
  no second pick pass). The shared WGSL clip and cap functions and the f64 `section_cap_point`
  are in place for it; the RND-04 row now carries the item.
- **Not a one-pass cap.** Note §10's single pass writing `frag_depth` from back faces paints holes:
  through the bore of a tube cut lengthwise, the outer wall's back face computes a cap point in
  front of the visible inner wall and wins the depth test with that depth. Here the back face is
  depth-tested at its own depth (that keeps holes right) and a small cap depth pass then moves cap
  samples onto the plane. With caps, the opaque pass is split into `opaque`, `cap depth` and
  `edges`. Note §10 should be updated by its owner (lane D) to match.
- **Bounded regions** need the occluder pass described above (also not in note §10); without it a
  box section inside a body draws nothing, because every surface of the body is clipped.
- Caps are drawn by the clipped mesh pipeline (no cull, `CAPS`) rather than a separate cap
  pipeline, to save a geometry pass. A clipped depth pre-pass (to keep early depth testing in the
  shaded pass) was measured and dropped: the pre-pass alone cost 0.94 ms at 5 M tris because its
  discards defeat early depth testing too (one plane +1.42 ms total). Clipped groups therefore
  never use the depth pre-pass even when `depth_prepass` is on.
- The hatch spacing is exact for a plane facing the camera; on an oblique plane the lines keep their
  spacing on the plane, so they foreshorten on screen like a real hatch.
- Additive API not in §Interfaces: `MAX_SECTIONS`, `Hatch::{NONE, cross}`, `SectionPlane::{new,
  distance}`, `section_cap_point`, `RenderScene::{section, section_count, active_sections}`,
  `FrameStats::{clipped, capped, sectioned_away}`, `View::sections_enabled` (it was in
  §Interfaces' `View`, now implemented). No new dependency; THIRD_PARTY.md is unchanged.

*Leftovers:*
- **Overhead:** one plane is within budget by about 0.01 ms (p99); the three-plane corner cut is
  +1.55 ms. Most of it is fragment work: a clipped shader has a `discard`, so the cut bodies lose
  early depth testing, and their back faces are rasterised and run the cap logic. Ideas: cluster
  culling of the clipped-away part (RND-14), skipping the cap logic for back faces behind the
  first layer, or a scissor for the cap depth pass (0.11 ms over the full view).
- **Silhouette specks:** where rasterisation covers a back face but not the front face that shares
  its silhouette edge, a single pixel can show cap colour (1 pixel in the L test at 1×, 0 at 4×).
- Edges lying exactly in a section plane are clipped or not by f32 rounding.
- RND-04: clipped pick pipelines and the cap pick variant (`CAP_SUB`, world point from
  `section_cap_point`); RND-09 should add a section golden image.

### 2026-11-15 - RND-04 GPU picking and highlight

*Landed in `crates/amg-render` (status `Review`):*
- **API** (`pick.rs`, `highlight.rs`, re-exported): `Renderer::{request_pick, poll_picks,
  pending_picks, pick_radius_px, pick_backend, encode_count, drain_pick_timings}`, `PickRequest`
  (`point`, `rect`), `PickRegion`, `RectMode`, `PickFilter` (a hand-written bit set: `BODIES`, `FACES`,
  `EDGES`, `VERTICES`, `HANDLES`, `ALL`; no `bitflags` dependency), `SubKind`, `PickHit`, `PickResult`,
  `PickTicket`, `PickBackend` (`Auto`, `PrimitiveIndex`, `VertexPulling`), `BODY_SUB`,
  `RendererConfig::{pick_radius_px (5), pick_backend}`; `Instance::{pick, pickable}`; `FaceRange`,
  `upload_mesh_with_faces`, `UNASSIGNED_FACE`, `GpuMesh::{face_ranges, face_count}`;
  `HighlightLayer`, `HighlightItem`, `Range32`, `RenderScene::{set_highlight_layer, highlight_layer,
  set_highlight_color, highlight_color}`.
- **Pick pass** (`shaders/pick.wgsl`, recorded by `Renderer::encode` after the view's frame, from
  that frame's draw plans: same culling and section classification, minus instances that are not
  `pickable` or on `Layer::Ghost`, hidden-pass lines and triangle wireframes). Targets: `Rg32Uint`
  id (pick id, `kind << 30 | sub`) and `Rgba32Float` position (eye-relative world point + reversed-Z
  depth), depth test `GreaterEqual`, single-sampled. Faces, then edges (visible and always-on-top
  passes, at their drawn width, at least 1 px), then points; kinds left out of the filter are not
  drawn, so they hide nothing.
  - Face sub-ids: B-rep meshes (`upload_mesh_with_faces`) have a flat per-vertex `Uint32` face id
    (4 B/vertex, validated: no vertex shared by two faces); plain meshes use
    `@builtin(primitive_index)` (a second module with `enable primitive_index;`, built only when the
    device has `PRIMITIVE_INDEX`) or vertex pulling (non-indexed draw reading indices and positions
    as storage buffers, `vertex_index / 3`). Mesh position and index buffers now always have
    `STORAGE` usage (no extra VRAM).
  - **Point picks** render the `(2r + 1)²` square around the cursor into a target of that size
    with an offset viewport (wgpu allows viewports outside the attachment), so no full-size pick
    targets exist for hover. The projection is shifted by the cursor's sub-pixel offset so the centre
    texel samples the exact cursor ray. CPU resolution (`resolve_point`, unit-tested on synthetic
    id arrays): handles and vertices within `r`, edges within `r - 1`, the face under the cursor;
    best = handle > vertex > edge > face, then distance, then nearer.
  - **World positions in f64:** a face stores the intersection of the exact pixel ray (from
    `inv_view_proj_rte`) with the triangle's plane (normal from screen derivatives) instead of the
    interpolated position, because sub-pixel vertex snapping moves the interpolated point off the
    ray (3.4e-5 x distance before, 5e-7 after); `world = eye (f64) + eye-relative point`. Edges store
    the nearest point of the centre line and points their centre, both with the line depth offset
    undone. A cap hit's world point is `section_cap_point` (f64) on the texel's ray.
  - **Sections:** pick pipelines have clipped variants (`section_clipped`), and a cut closed mesh is
    drawn without culling: a back face where `section_cap` says the ray entered the kept region is
    a cap (kind face, `CAP_SUB`), with occluders before a bounded cut (as RND-06), then a pick cap
    depth pass (`shaders/pick_fix.wgsl`) puts cap texels' depth on the plane so edges and points
    under a cap are not picked through it.
  - **Rectangles:** full-view pick render into targets made for the request, then a compute pass
    (`shaders/pick_rect.wgsl`, built in the background at `Renderer::new`) ORs 1 (inside) / 2
    (outside) into per-entity flags laid out by a per-pick-id table (body, faces or triangles,
    edges, vertices, only for the kinds in the filter); window = `flags == 1`, crossing = `flags & 1`.
    Whole owners come back as `(pick, SubKind::Face, BODY_SUB)`.
  - Pick pipelines are lazy variants requested on every `encode` (and by `prepare_view`); a pick
    whose pipelines are not built yet waits in the queue.
- **Highlight** (`highlight.rs`, resolved in the scene when the layers or the scene change):
  - whole owners: highlight bits in the instance record (`flags`); the mesh vertex stage replaces
    the base colour with the layer colour (Error > Selected > Hover > Preview, Selected + Hover
    lighter), edges and points of the instance too;
  - faces / triangles: redrawn after the opaque meshes with the same vertex entry point and the
    existing depth-`Equal` mesh pipelines (no depth write); visible-list entries carry the layer
    bits above the slot (`slot | bits << 28`);
  - edges and vertices: a state buffer (one `u32` of layer bits per edge id and per point id of a
    highlighted instance; group 0 binding 6) read by the line and point vertex stages through the
    per-segment / per-point id buffers (group 1 binding 1).
  - The 128-byte instance record keeps its size: the three normal columns are `vec3` + `u32`
    (pick id, highlight bits, state index); `StyleUniform` gains the four highlight colours.
- **Bench** `benches/viewport.rs` `pick_budgets` (`AMG_BENCH_PICKS_ONLY=1` runs it alone).

*Evidence (Done-when; `tests/pick.rs`, 9 GPU tests; all 126 amg-render tests pass on WARP and on
the RTX 5060 Ti / DX12; clippy `-p amg-render --all-targets -D warnings` clean):*
1. **Edges** (`gpu_edges_are_picked_within_three_pixels_and_not_beyond_six`, box with a square
   through-hole, 24 known edges, 1-px edges, 4x MSAA, perspective): 1000 / 1000 cursors within 3 px
   of a visible projected edge (visibility by f64 ray cast; samples where another edge is within
   1.5 px more are skipped as ambiguous) return that edge, on DX12 and WARP; 1000 / 1000 cursors
   more than 6 px from every edge and vertex return no edge.
2. **Faces and triangles** (`gpu_interior_face_pixels_return_the_face_and_its_world_point`,
   `gpu_mesh_triangle_ids_are_exact_and_both_backends_agree`): 1000 / 1000 interior pixels (>= 2 px
   from every edge) return the ray-cast B-rep face, at the origin and at (1e5, 1e5, 0); 1000 / 1000
   pixels >= 2 px from every triangle edge return the ray-cast triangle index with both backends.
3. **Backends:** `PrimitiveIndex` and `VertexPulling` results are identical (`PickHit` equality,
   1000 picks, WARP and DX12; both expose `PRIMITIVE_INDEX`).
4. **Latency** (`gpu_pick_results_arrive_within_two_encodes`): answered after 1 `encode` in 5 / 5
   rounds (counted with `Renderer::encode_count`), and every pick in the other tests within 2; the
   bench checks it per frame with two frames in flight: <= 2 encodes in all three bench cases (600 frames each).
5. **World position:** worst 4.67e-7 x distance on WARP, 5.84e-7 on DX12 (faces, both origins),
   triangles 4.65e-7 / 7.5e-7 (limit 1e-6). Perspective only: an orthographic f32 depth (far =
   1000 x distance) cannot meet 1e-6 from depth alone; faces now intersect the ray with the plane,
   so ortho faces should do as well, but the test covers perspective.
6. **Rectangle** (`gpu_rectangle_window_and_crossing_on_a_box_grid`, 3x3 boxes from the top,
   ortho): a rectangle holding the centre box and reaching 20 px into its left and right neighbours
   selects body 5 (window) and 4, 5, 6 (crossing); faces: window {5: face 0}, crossing the three top
   faces; the whole view in window mode selects all nine; a background rectangle selects nothing.
7. **Highlight** (`gpu_highlighted_faces_show_the_highlight_colour_without_z_fighting`): with face 0
   selected, all 16 215 top-face pixels (>= 2 px from edges) equal the part drawn with the
   highlight as its base colour (max difference 0), and all 12 121 other-face pixels equal the
   plain render (max 0), at 1x and 4x MSAA; a whole-body highlight tints every face the same way.
   `gpu_edge_highlight_tints_only_that_edge`: only the highlighted edge takes the Error colour.
8. **Pick GPU cost** (owner RTX 5060 Ti / DX12, release, 2560x1440, 5 000 000 tris + 100 000 edge
   segments, `ShadedVisibleEdges`, 4x MSAA view, one pick per orbit frame, 600 frames): point pick (`Auto` = `PrimitiveIndex`) GPU p50 0.697 ms, **p99 1.791 ms** (budget 2 ms); reported only: full-view crossing rectangle p50 1.272 ms, p99 2.407 ms; `VertexPulling` point pick p50 0.798 ms, p99 2.265 ms; frame GPU p50 1.1-2.0 ms. The core pipeline set including the pick shader modules took 104.8 ms for the first renderer (budget 150 ms) and 21-22 ms for later ones. An earlier run, while other workers were compiling, measured point p99 1.675 ms and a 209.8 ms cold pipeline set; neither run was fully alone on the machine. That earlier run also showed an empty rectangle pick reporting 0 ms (its timer had no end timestamp); fixed, and the bench instance now has a pick id.
9. **Sections** (`gpu_section_picks_see_through_clipped_parts_and_hit_caps`, Auto and
   VertexPulling): a cursor over the clipped half of a tilted open plate returns the plate behind
   it (world z = -20 within 1e-3), the kept half returns the tilted plate; a cursor on the cap of
   the cut box ring returns `CAP_SUB` with |world z| <= 1e-6 (exact f64 plane point, also within
   1e-6 of the analytic ray-plane hit); a cursor right over a bottom edge under the cap returns the
   cap and no edge (pick cap depth pass).
- Unit tests: point resolution (priority, radii, nearest texel per edge, filters, depth ties),
  region placement at the view borders, rectangle tables and window/crossing selection, face-id
  validation, highlight resolution (whole owner, B-rep faces to triangles with precedence order,
  plain triangle ranges, edge and point state regions).

*Deviations:*
- `MeshData` has no `face_ranges` field: existing tests, benches and `amg-app` build `MeshData`
  literally, so B-rep face ranges are the extra argument of `upload_mesh_with_faces`.
- The depth target of note §7 (`R32Float`) is an `Rgba32Float` position target (eye-relative point
  + depth); point picks use a `(2r + 1)²` target with an offset viewport instead of a scissored
  full-view one; rectangle targets are made per request (about 100 MB at 1440p, freed after the
  pick) rather than kept.
- Edges are rasterised at their drawn width (at least 1 px) and the radius is applied on the CPU
  (nearest edge texel within `r - 1`), rather than drawing edges widened by `r`: a widened edge
  loses which edge is nearest to the cursor. Dashes are ignored by the pick.
- Handles rank above vertices (no overlay draws handles yet; RND-07).
- `PickFilter::BODIES` alone still reports faces in a point pick (the caller maps them to the
  owner); in rectangles it gives the whole-owner entries.
- Rectangle picks draw edges and points only when the filter asks for them, so edges do not hide
  face texels; with both, an edge covering a face's only visible texels can change its window /
  crossing result.
- Faces are pickable in every visual style (also wireframe), and only visible edges are pickable
  (the hidden-edge pass is not drawn into the pick).
- `ExternalLayer::pick` is not drawn into the pick pass (leftover).

*Leftovers:*
- S11 UI-03: a GPU `PickService` over `request_pick` / `poll_picks` (the trait does not exist yet);
  UI-20's `GpuSceneBackend` now writes pick ids and forwards highlights (S11 Interface changes).
- The external layer (IMP-05) pick; overlay handles (RND-07) write `SubKind::Handle`.
- Note §7 should describe the position target, the region target and the pick cap depth pass
  (lane D).
- An orthographic world-position test, and a pick of a mesh larger than
  `max_storage_buffer_binding_size` with vertex pulling (it is skipped with a warning; Auto uses
  `PrimitiveIndex` on DX12).

### 2026-11-15 - RND-08 analyses and scalar fields

*Landed in `crates/amg-render` (status `Review`; tests run 2026-11-16):*
- **API** (`analysis.rs`, re-exported, as in §Interfaces): `Shading::{Material, Field,
  Analysis}` on `Instance::shading`, `FieldBinding` (+ `FieldBinding::new`), `OutOfRange`,
  `Deformation`, `Animation` (+ `amplitude(τ)`), `Analysis::{Zebra, Draft, Overhang}`, `ColorMap`
  (+ `ALL`), `Legend`, `legend`, `colormap_rgb`, `upload_scalar_field`, `upload_vector_field`,
  `GpuField`, `RenderScene::{insert_field, remove_field, field_ref, field_count, is_animating}`,
  `Renderer::set_animation_time`. Additive: `colormap_lut` (the reference bytes),
  `Renderer::{colormap_lut_texture, set_analysis_output, analysis_bytes_uploaded,
  deformed_positions}`, `AnalysisOutput { Lit, Unlit, Classes }` (test outputs), the CPU twins
  `overhang_class`, `overhang_severity`, `draft_angle`, `zebra_t`, `decode_class`, the module
  `class`, the colour constants (`NAN_COLOR`, `ISOLINE_*`, `ZEBRA_*`, `DRAFT_INSUFFICIENT_COLOR`,
  `OVERHANG_*`, `CONTACT_COLOR`), `geometry_bytes_uploaded()` (process-wide upload counter), and
  `analysis_testing::{overhang_classes, field_colors}` (compute kernels running the shader's own
  WGSL functions, for golden tests). `RenderError::FieldLength`.
- **Shaders.** `shaders/analysis_common.wgsl` holds the note §11 formulas once (overhang class and
  severity, zebra `t` and AA coverage, draft angle, deformation amplitude and position, colormap
  `u`, field `t` with bands, isolines); the analysis pipeline (`analysis.wgsl`, vertex entries
  smooth and flat) and the test kernels (`analysis_test.wgsl`) both include it. Overrides `MODE`
  (field, zebra, draft, overhang), `HAS_SCALAR`, `HAS_DEFORM`, `OUT` are part of the mesh
  `PipelineKey` (new `ShadeKey`), built lazily like the RND-02 variants; clipping and caps
  (RND-06 `CLIP`/`CAPS`) work in every analysis pipeline.
- **Per-instance data.** A third parallel 128-byte `AnalysisRecord` (mode, flags, map layer,
  bands; direction + stripes or cos α; plate height in local coordinates; range and isolines;
  out-of-range colours; deformation scale and animation) next to the instance and line records,
  written with the same dirty runs. The 128-byte instance record is unchanged. Switching shading
  rewrites only this record and the instance record (Done-when 7).
- **Fields** are storage buffers (`f32` or padded `vec3<f32>` per vertex), read in the vertex
  shader by `vertex_index` (groups 2 and 3), so no vertex-layout permutations. A missing field,
  one of the wrong kind or the wrong vertex count falls back to the material colour. Uploads are
  checked against the mesh vertex count and `max_storage_buffer_binding_size`.
- **LUT.** 256×1×5 `Rgba8UnormSrgb` texture array, one layer per `ColorMap`, linear filtering,
  sampled at `u = (t·255 + 0.5)/256`; `colormap_rgb` interpolates the same decoded bytes, so CPU
  and GPU agree. Viridis and Turbo are the matplotlib 3.9.2 256-entry tables
  (`colormap_data.rs`); Rainbow, BlueWhiteRed and Grey are defined in code. NaN → `NAN_COLOR`.
- **Draw plan.** Groups split by `(pipeline, mesh, shade key, fields)` (`DrawGroup::shade`);
  analysis groups never use the depth pre-pass. Bounding spheres are padded by the largest
  displacement × scale, so deformed parts are not culled.
- **Animation.** One 16-byte globals uniform (time) per renderer; `set_animation_time` writes it
  only when it changes. `RenderScene::is_animating` tells the host to keep repainting.
- **Bench** `benches/viewport.rs`: the 5 M sphere in `Shaded` with material, a Rainbow field with
  10 isolines, the same with 8 bands, an animated deformation, zebra and overhang;
  `AMG_BENCH_FIELDS_ONLY=1` runs only these.

*Evidence (`tests/analysis.rs`, 10 GPU tests; all 127 amg-render tests pass on WARP; clippy
`-p amg-render --all-targets -D warnings` and `cargo fmt --all --check` clean):*
1. **Overhang classes** (`gpu_overhang_classes_match_the_cpu_formula_on_an_icosphere`): an icosphere
   r = 20 (3 subdivisions, flat), 45°, plate at z = −19.5 with tolerance 0.6, seen from below at
   an oblique angle in a 320² class capture. Each pixel's f64 ray hit gives the facet and height:
   **56 886 pixels checked (supported 42 231, overhang 11 738, contact 2 917), 0 wrong**; 3 714
   skipped (within 0.5° of the critical angle or of horizontal, 0.01 mm of the plate band, 0.05 px
   of a triangle edge or the outline); no class off the sphere. Rotating the instance changes the
   classes with no geometry upload. The WGSL rule against the AM-02 golden file
   (`gpu_overhang_wgsl_matches_the_am02_golden_file`, compute kernel on the same WGSL function):
   **0 disagreements in 4 033 strict rows** (75 of the 967 rows flagged near a threshold differ,
   as f32 allows); the f64 CPU twin agrees on all strict rows.
2. **Zebra** (`gpu_zebra_on_a_sphere_shows_n_stripes_along_the_profile`, 1024², sphere radius
   465 px, profile from the centre to 1.5 px inside the limb). Dark stripes on screen / by the CPU
   formula at the same pixels / on the whole profile, finely sampled: N = 8: 7 / 7 / 7;
   N = 12: 11 / 11 / 11; N = 16 (world-locked): 14 / 14 / 15; N = 10 (vertical): 9 / 9 / 9.
   The formula itself gives N − 1 dark stripes from the centre to the limb, within N ± 1. On
   screen the outermost one is lost at N = 16 because it lies within π²R/(32N²) = 0.6 px of the
   limb (see Deviations).
3. **Draft** (`gpu_draft_sign_is_correct_on_drafted_prisms`): square frusta with walls at +10°,
   −10° and 0° to the pull direction +Z (β_max 30°, required 3°): at 9
   points on each prism's visible wall the class (positive, negative, insufficient) is right and the
   colour is the BlueWhiteRed colour of β within 2/255 (the insufficient colour at 0°); +10° is on
   the red side, −10° on the blue side.
4. **LUT** (`gpu_lut_bytes_equal_the_reference_tables_and_the_shader_matches_colormap_rgb`): the
   texture bytes read back equal `colormap_lut()` for all 5 layers, and (unit test) the Viridis
   and Turbo layers are the published sRGB tables rounded to 8 bits. The shader colour path (`field_t` + filtered sample) against `colormap_rgb` at
   2 001 values per map over [−0.1, 1.1]: worst channel difference **0.033/255**; bands give the
   band-centre colour. A rendered Turbo quad matches `colormap_rgb` at every pixel centre within
   **1/255** (`gpu_field_shading_maps_bands_isolines_out_of_range_and_nan`, which also checks bands,
   isolines, below/above colours, a transparent range end and NaN grey).
5. **Legend** (unit tests): a table of ranges and tick limits (e.g. (−3.7, 12.2) with 6 →
   −2.5…10 step 2.5, with 4 → 0, 5, 10; (250, 1000) with 4 → 400…1000 step 200, with 3 → 500,
   1000; a point range, a reversed range, NaN, `max_ticks` 0) and 2 000 random ranges over 8
   decades: ticks inside the range, at most `max_ticks`, steps of 1/2/2.5/5 × 10ᵏ.
6. **Deformation** (`gpu_deformed_positions_match_the_cpu_formula`): a 33 × 33 grid with a
   non-uniform displacement field (max √17 mm), scale 2.5, Static, two Sines and two Ramp times;
   positions computed on the GPU by the vertex shader's `deformed_position` from the renderer's
   own buffers: worst relative error **2.4e-6** (1e-4 required). Rendered, a +10 mm displacement
   moves the left edge by exactly 20 px (0.5 mm/px), and a Ramp at τ = 0 and τ = T/2 moves it 0
   and 10 px.
7. **No geometry upload** (`gpu_switching_shading_never_reuploads_geometry`): cycling material →
   field with isolines → zebra → draft → overhang → deformed field → material changes the image
   each time, uploads exactly 128 instance bytes and 128 analysis bytes per switch, and leaves
   `geometry_bytes_uploaded()` and `RenderScene::gpu_bytes` unchanged.
8. **Bench**: (`cargo bench -p amg-render --bench viewport`, `AMG_BENCH_FIELDS_ONLY=1
   AMG_STRICT_TIMING=1`, owner RTX 5060 Ti / DX12, release, 2560×1440, 4× MSAA, Studio, `Shaded`,
   600-frame orbit, 5 000 000 tris; another worker was compiling on the CPU, which affects wall
   times only):

   | Shading | Wall p50 / p99 | GPU p50 / p99 | vs material GPU p50 / p99 |
   |---|---|---|---|
   | material | 0.960 / 1.175 ms | 0.941 / 0.996 ms | — |
   | field, Rainbow, 10 isolines | 1.090 / 1.283 ms | 1.068 / 1.128 ms | +0.127 / +0.131 ms |
   | field, 8 bands, 10 isolines | 1.088 / 1.399 ms | 1.068 / 1.122 ms | +0.127 / +0.126 ms |
   | field + animated deformation | 1.157 / 1.431 ms | 1.137 / 1.200 ms | +0.196 / +0.204 ms |
   | zebra (12 stripes) | 0.982 / 1.252 ms | 0.962 / 1.018 ms | +0.021 / +0.022 ms |
   | overhang | 1.192 / 1.450 ms | 1.172 / 1.290 ms | +0.231 / +0.294 ms |

   All cases are far inside the RND-02 budget (GPU p99 ≤ 9 ms, wall p99 ≤ 16.6 ms; asserted for the
   field case under `AMG_STRICT_TIMING=1`, passed). The material row matches RND-02/RND-06
   (0.96 ms GPU p50), so the RND-02 path did not move.
- More tests: a field-shaded sphere cut by a section plane is clipped and capped; field uploads
  reject wrong lengths; the plan splits instances of one mesh by shading and field (unit test);
  record packing, overhang height in local coordinates far from the origin, animation amplitudes,
  `decode_class`, LUT tables and code-defined maps (unit tests).

*Deviations:*
- **Zebra count (Done-when 2).** With note §11's formula, `t = acos(sin 2θ)·N/π` falls from N/2 at
  the centre to 0 at θ = 45° and rises back to N/2 at the limb. So a centre-to-limb profile
  crosses N − 1 dark stripes, and the last one is narrower than a pixel near the limb when
  N ≥ 16 at this size. The test therefore checks the formula's count on the whole profile (N ± 1),
  the on-screen count against the CPU formula at the same pixels (± 1, exact in all four cases),
  and the on-screen count against N within ± 2.
- **Overhang uses S16's severity** `clamp((c − cos α)/(1 − cos α), 0, 1)` rather than note §11's
  `(α − φ)/α`; the classes are the same. Note §11 was updated. Contact is decided per fragment
  (height of the fragment), while the AM-02 CPU class is per face; the overhang test compares
  per pixel.
- Overhang colours are constants (`OVERHANG_LOW/HIGH_COLOR`, `CONTACT_COLOR`, supported = the
  material); S16 asked for configurable colours (see Leftovers).
- Directions (`build_up`, `pull`) are world space; the height above the plate is computed in the
  instance's local frame from the f64 transform, so a part far from the origin keeps its digits.
- Analysis groups skip the depth pre-pass (they draw with depth writes in the shaded pass).
- Edges and points are not deformed; they stay on the undeformed shape.
- No new dependency. THIRD_PARTY.md: Viridis and Turbo tables `In use`.

*Leftovers:*
- S16: per-face class or scalar buffers indexed by `primitive_index` (exact CPU classes after the
  fine job); configurable overhang colours; the 5 M-tri overhang ≥ 60 fps check belongs to AM-12
  (the bench row above covers the renderer side).
- RND-04 (merged after this WP): picking deformed instances (the pick passes draw the
  undeformed shape), and face-range highlight redraws of a deformed instance (their depth
  `Equal` test is against the deformed depth, so they do not match). Whole-instance highlight
  works on analysis-shaded instances: the analysis shader reads the visible-list highlight bits
  and applies `apply_highlight` to its colour (class output unchanged).
- RND-12: deform edges and points with the field when they are drawn over a deformed mesh.
- Normals are not recomputed under deformation (note §11 accepts this).

### 2026-11-17 - RND-07 overlay layer

*Landed in `crates/amg-render` (status `Review`):*
- **API** (`overlay.rs`, re-exported): `OverlayList` with `polyline`, `arrow`, `ring`, `triad`,
  `plane_quad`, `grid`, `image_plane`, `points`, `sprite`, `polygon`, `label` (as in
  §Interfaces) plus `new`, `clear`, `is_empty`, `primitive_count`, `label_count`;
  `RenderScene::{begin_overlays, overlays}` (immediate mode, not part of `revision`);
  `LabelStyle`, `ProjectedLabel`, `Renderer::project_labels`; `ImageKey`, `GpuImage`,
  `upload_image`, `RenderScene::{insert_image, remove_image, image, image_count}` (images count
  in `gpu_bytes`); `OverlayInset { rect_px, camera, overlays }` and `View::insets`;
  `egui_glue::paint_labels`.
- **Constant pixel size.** Arrows, rings, triads and sprites are tessellated on the CPU per view
  and frame from `size_px × Camera::pixel_size_at(anchor)` in f64, into eye-relative f32 (the
  overlay instance records are the identity at the eye, split hi/lo like any record), so sizes
  and precision hold from 1e-2 to 1e5 mm. Arrow = shaft polyline + 16-facet cone (head a quarter
  of the length, radius 0.35 of the head), shaded on the CPU from the view direction; ring =
  64-segment closed polyline; triad = three always-on-top arrows (red, green, blue) with handles
  `(handle_base, 0 | 1 | 2)`.
- **Reuse of RND-12 and RND-04.** Overlay polylines (and the shafts, rings, quad borders) go
  through `lines::build_segments` and the wide-line stages; points through the point-sprite
  stages. `lines.wgsl` gained `line_vertex_slot` / `point_vertex_slot` (the existing
  `line_vertex` / `point_vertex` call them with `slot_of(instance)`) and `line_color` /
  `point_color` (the bodies of `fs_line` / `fs_point`), and `LineOut` / `PointOut` carry the
  record slot (one more flat varying). Every styled primitive has one 128-byte instance record and
  one 96-byte line record (the handle sub-id rides in the record's `material` lane, the depth mode
  in `hidden.w`); the per-segment id buffer holds the record slot, so all overlay lines of a view
  are one draw, all points another. `pick.wgsl`'s `fs_pick_line` / `fs_pick_point` bodies became
  `pick_line` / `pick_point`, which the overlay handle pick stages (`overlay_pick.wgsl`) call.
- **Overlay pass** (`shaders/overlay.wgsl`, after `final`, timed as `overlays`): draws into the
  single-sampled final image (alpha blended, no MSAA; lines and points keep their analytic AA)
  with its own `Depth32Float` target cleared each frame, so gizmos occlude each other: opaque
  triangles (overlay depth write), translucent triangles, lines, points. `DepthMode` against the
  scene is applied per fragment from the scene depth target (sample 0): `Test` discards behind
  the scene, `XRay { hidden_alpha }` dims, `AlwaysOnTop` ignores it (relative tolerance 1e-5 so
  geometry lying on a face stays visible). A view that has drawn overlays keeps a sampleable
  depth target (`TEXTURE_BINDING`, stored after the opaque/edges pass), so tools starting and
  stopping never rebuild targets. Pipelines `OverlayLine`, `OverlayPoint`, `OverlayTri { write }`
  (module per scene sample count) and `PickOverlay{Line,Point,Tri}` are lazy variants; their
  shader modules compile on first use, so the core pipeline set is unchanged.
- **Grid**: a world-plane tensor mesh graded geometrically (cells 64 px at the plane point nearest
  the camera target, ×8 per step) with plane coordinates relative to a power-of-ten offset
  snapped there, so `fract(uv / s)` keeps f32 precision where lines are finest. Per pixel the
  minor spacing `s` is the smallest power of ten with `s / max(|∇u|, |∇v|) ≥ 8 px`; levels `s` and
  `10 s` fade in with `smoothstep(8, 40, spacing px)`, so switching levels is continuous.
- **Images**: `upload_image` (RGBA8 sRGB texture, `InvalidData` / `TooLarge` checks), image planes
  with corners top-left, top-right, bottom-right, bottom-left (row 0 of the image along
  `corners[0] → corners[1]`), depth tested, opaque ones write overlay depth; sprites are
  screen-aligned, always on top, `uv = [min, max]` of an atlas.
- **Picking** (`SubKind::Handle`): primitives with a handle `(PickId, u32)` are drawn at the end of
  RND-04's point-pick passes when the filter has `HANDLES` (lines and points through the RND-12
  stages, triangles from the overlay vertex buffer; records without a handle collapse in the
  vertex stage). Always-on-top and x-ray handles write `frag_depth = 1` so they win over the
  scene; depth-tested ones are hidden by the scene like edges. World positions: the line centre
  (depth offset undone), the point centre, the triangle surface point.
- **Highlights of handles**: `HighlightItem { pick, sub: Some((SubKind::Handle, range)) }` (or the
  whole owner) recolours the handle's lines and points (record `flags`, `apply_highlight`) and its
  triangles (the same precedence on the CPU).
- **Labels**: `project_labels` projects the scene list with the view camera and each inset's list
  with its camera, offset by the inset rectangle; anchors behind the eye are dropped.
  `egui_glue::paint_labels` paints each with `Painter::layout_no_wrap` (egui rasterises the glyphs
  at screen resolution), centred on `pos_px / pixels_per_point`, with an optional rounded
  background, clipped to the viewport.
- **View-cube hook for RND-11**: `View::insets` lists `OverlayInset`s drawn after the view's own
  overlays, one pass each with viewport and scissor of `rect_px`, the overlay depth cleared again,
  their own camera uniform, and every depth mode forced to always-on-top (an inset never sees the
  scene depth). RND-11 fills an inset with the cube (polygons, edges) and its face letters
  (labels) and keeps `view_cube_hit` analytic.
- **Bench** `benches/overlay.rs` (new, `harness = false`).

*Evidence (`tests/overlay.rs`, 7 GPU tests on WARP, and unit tests; all 165 amg-render tests
pass on WARP; `cargo clippy -p amg-render --all-targets -D warnings` clean):*
1. **Labels** (`gpu_projected_labels_match_camera_project_for_20_random_cameras`): 200 anchors
   over 20 random cameras (perspective and orthographic, distances 0.1-1e4 mm, targets up to 1e3
   mm off the origin): worst deviation from `Camera::project` 2.9e-5 px (limit 0.5), depth equal
   within 1e-6; inset labels are offset by their rectangle. Text is egui text: the unit test
   `egui_glue::tests::paint_labels_emits_egui_text_at_the_projected_positions` runs a headless
   `egui::Context` at 2 pixels per point and finds a `Shape::Text` per label centred within 2 pt of
   `rect.min + pos_px / ppp`, plus the background box.
2. **Constant size** (`gpu_arrow_and_ring_sizes_hold_across_view_distances`): an 80 px arrow and a
   40 px ring (1.5 px wide, facing the camera) at a target 1.1e3 mm off the origin, perspective,
   view distances 1e-2, 1e-1, …, 1e5 mm: arrow length 79.5 px at every distance (the tip lies in
   the last lit pixel; ±0.5 px is the pixel quantisation), ring centre-line radius 40.000 /
   39.998 px in the four axis directions (worst 0.002 px). Limit ±1 px.
3. **Handles** (`gpu_overlay_handles_pick_as_handle_with_their_id`, 4× MSAA view): an always-on-top
   arrow (shaft and cone), a depth-tested point and a plane quad in front of a wall return
   `SubKind::Handle` with pick ids 50 / 51 / 52 and sub-ids 7 / 3 / 9; world y of the shaft, point
   and quad within 1e-3 mm; a depth-tested handle behind the wall, a polyline without a handle and
   a filter without `HANDLES` return the wall face. A hovered handle (`SubKind::Handle` range) is
   drawn in the hover colour.
4. **Grid** (`gpu_grid_minor_lines_are_never_closer_than_8_px`, 4× MSAA): orthographic top views at
   heights 0.05-8000 mm and perspective views 35-70° down at 0.5-5000 mm, 12 958 adjacent-line
   spacings measured along rows and columns: closest 8.59 px (per case 8.6-76 px). Limit 8 px.
5. **Image plane** (`gpu_image_plane_shows_a_png_with_correct_orientation`): a 32×32 quadrant image
   encoded to PNG and decoded (`png` 0.18.1, dev-dependency), uploaded and shown on a plane seen
   from −Y: the pixels 10 px inside the four corners are exactly red (top-left), green
   (top-right), blue (bottom-left) and white (bottom-right); half opacity blends; a removed image
   draws nothing.
6. **GPU cost** (`cargo bench -p amg-render --bench overlay`, owner RTX 5060 Ti / DX12, release,
   2560×1440, 4× MSAA, `ShadedVisibleEdges`, a 1 M-tri sphere, 600-frame orbit, 1000 primitives
   refilled every frame: 300 polylines of 12 points, 200 arrows, 200 rings, 100 point sets, 100
   plane quads, 50 sprites, 49 polygons, one grid, in all three depth modes):
   `overlays` pass GPU **p50 0.088 ms, p99 0.089 ms**, max 0.089 ms over 600 timed frames (budget
   0.5 ms; asserted under `AMG_STRICT_TIMING=1`). Frame GPU without / with overlays p50 0.542 /
   0.633 ms. CPU (refill the list + `encode`, tessellation included): p50 0.070 → 2.242 ms, p99
   0.149 → 2.824 ms (reported only; see Leftovers).
- More GPU tests: `gpu_depth_modes_hide_dim_or_show_overlays_behind_the_scene` (1× and 4×: a `Test`
  line behind a face is hidden, `XRay { 0.25 }` shows sRGB 137 = 25 % green, `AlwaysOnTop` full;
  an opaque overlay quad hides an overlay line behind it); `gpu_insets_draw_in_their_rectangle_with_their_camera`
  (an inset polygon covers 50×50 px of a 100×100 inset with its own orthographic camera, over the
  scene, and nothing outside the inset).
- Unit tests: the 60-byte triangle vertex vs the WGSL inputs, arrow length = pixels × pixel size,
  records (handle pick / sub, depth modes, highlight bits, insets forced on top), label projection,
  triangle draw order (opaque first, one draw per image), grid offset snapping and graded stops.

*Deviations:*
- `View::show_view_cube` (§Interfaces) is not added: the hook is the general `View::insets`;
  RND-11 decides whether to add the flag on top.
- Overlay lines keep a round cap at every join (the smooth-join flag of `build_segments` is
  cleared for overlays): with RND-12's skipped caps, the sub-pixel wedge on the outer side of each
  join swallows pixel centres on the join's bisector (the 40 px ring first measured 39 px, with a
  missing pixel at every axis vertex). Translucent overlay lines therefore blend twice at joins.
- The overlay pass is single-sampled: triangles (cones, fills, images) are not antialiased; lines,
  points and grid lines are (analytic). The grid uses powers of ten, not 1-2-5 steps.
- Handles are only drawn into point picks of the view's own list: rectangle picks (window /
  crossing) and inset lists have no handles (RND-11's cube uses the analytic `view_cube_hit`).
- `RgbaImage::{to_png, from_png}` (§Interfaces) are not implemented: `png` is a dev-dependency only
  (RND-09 owns the PNG goldens and can add them).
- Additive API not in §Interfaces: `OverlayList::{new, clear, is_empty, primitive_count,
  label_count}`, `OverlayInset`, `View::insets`, `GpuImage::{size, gpu_bytes}`,
  `RenderScene::{overlays, image, image_count}`. `THIRD_PARTY.md`: the `png` row notes the
  dev-dependency use; no new crate (already in `Cargo.lock` through eframe).

*Leftovers:*
- **RND-12 smooth-join gap** (lane D): scene edges have the same wedge gap at smooth joins
  (turns < 20°), visible as single missing pixels where a join's bisector passes through pixel
  centres. A fix is to extend the skipped cap by `|across| · tan(20°)` (a thin double-blend band)
  or to pass the neighbour direction and split at the bisector.
- Handle rectangle picks; insets in picks.
- Overlays are tessellated and uploaded per view per frame (about 2.2 ms CPU per frame for 1000 primitives in the bench); a static overlay cache
  (sketches with many curves) would avoid the CPU work when nothing changes.
- Grid line density is capped per pixel but lines are 1 px wide everywhere; a major-line width or
  colour and a distance fade toward the horizon (note §12) are not implemented.

### 2026-11-17 - RND-11 navigation and view cube

*Landed in `crates/amg-render` (status `Review`):*
- **`nav` module** (`src/nav.rs`, pure f64, no GPU). `NavController` as in §Interfaces:
  - orbit about the pivot (anchor, else scene centre, else target), 180° per view height, computed
    from the drag-start camera each step (no drift); free = yaw about world Z then pitch about the
    camera right (may go over the pole); constrained = pitch about the horizontal right, clamped to
    ±89.9°, up stays +Z; both are rigid rotations about the pivot;
  - zoom to cursor (`0.9^steps`): perspective scales eye and target toward the anchor; orthographic
    scales the height and shifts the target in the view plane; background anchor = cursor ray on the
    target plane; `NavMode::Zoom` drags at 20 px per step;
  - pan keeps the grabbed point (anchor, or the target-plane point under the drag start) at its
    view depth under the cursor;
  - fit (note §13 formulas), `set_view`, `look_at_plane` (forward = −normal, up = plane.y, so
    right = plane.x), `set_projection` (keeps the apparent height at the target; the height given
    in `Orthographic { height }` is ignored), 300 ms transitions (smoothstep, quaternion slerp,
    target lerp, log-distance / log-height lerp; the last tick lands exactly on the destination; a
    drag or zoom stops a running transition where it is).
  - `StandardView::{eye_direction, up}` (Front at −Y, Top with +Y up, Bottom with −Y up, Home from
    (1, −1, 1)), `CubeRegion::{all, signs}`, `view_for_region`, analytic `view_cube_hit` (slab test
    against `[−1, 1]³`, `|c| > 0.6` per axis). `Edge { a, b }` puts the face of the lower axis in
    `a` (X faces, then Y, then Z).
- **Near-plane policy** (`camera.rs`): `DepthRange`, `Camera::{default_depth_range,
  depth_range_for, uniform_in, proj_matrix_in}`. Perspective is unchanged (near = 1e-3 ×
  |eye − target|, ≥ 1e-4 mm; the controller keeps the target at the depth looked at). Orthographic
  views now fit near/far to the visible scene: the renderer takes the extent along the view axis of
  the visible instances' bounding spheres (view layer mask) and of the overlay list's anchors and
  corners, adds 1 % of the span plus a quarter of the view height (room for pixel-sized overlays),
  and uses that range for the frame uniform, the frustum and the pick passes. Without content the
  old placeholder (`default_depth_range`) remains. `Camera::proj_matrix` / `project` keep the
  placeholder, so `ProjectedLabel::depth` in orthographic views is no longer the GPU depth (nothing
  compares them).
- **View cube**: `nav::ViewCube { size_px, margin_px, label_pt, hover }` (`for_scale(ppp)`: 110 ×
  10 points), `rect_px` (top-right), `inset` = an RND-07 `OverlayInset` with `view_cube_camera`
  (orthographic, height 3.6 cube units, the view orientation): 9 quads per visible face (centre,
  edge and corner strips, shaded by `0.55 + 0.45 n·v`, hover in blue), the visible cube edges and
  egui face letters (`n·v > 0.25`). `View::show_view_cube` (default false) plus `View::view_cube`;
  the renderer appends the cube to `View::insets` each frame (encode and `project_labels`), so the
  shell only paints the labels.
- **egui glue**: `CameraAction` (as specified), `view_cube` (click → `Region`, drag → `Orbit {
  delta_px }` in physical px, a 16 pt home button in the inset's top-left → `SetView(Home)`),
  `nav_bar` (Orbit / Pan / Zoom → `StartMode`, Fit, a projection toggle → `SetProjection`, a visual
  style combo box → `SetVisualStyle`), plus `view_cube_rect` and `apply_camera_action` (animated
  view changes; returns `SetVisualStyle` / `StartMode` for the shell).

*Evidence (`src/nav/tests.rs`, `src/egui_glue.rs` tests, `tests/nav.rs`; all 187 amg-render tests
pass; GPU tests on the RTX 5060 Ti and with `AMG_WGPU_BACKEND=warp`; `cargo clippy -p amg-render
--all-targets -D warnings` clean):*
1. Orbit (`orbit_keeps_the_pivot_pixel_fixed`): 400 cameras (perspective / orthographic, free /
   constrained, distances 1e-2..1e4 mm, targets up to 1e3 mm off the origin), 4 drags each: worst
   1.0e-7 px (limit 1e-6).
2. Zoom (`zoom_keeps_the_anchor_pixel_fixed`): perspective and orthographic, distances 1e-3..3e5
   mm, picked anchors at 0.3-2 × the distance and background anchors: worst 5.2e-7 px.
3. Pan (`pan_keeps_the_grabbed_point_under_the_cursor`): 200 cases, picked and background, both
   lenses, 1e-3..1e5 mm: worst 7.6e-8 px.
4. Fit (`fit_shows_all_corners_and_fills_the_smaller_dimension`): 48 boxes (half sizes 0.01-500
   mm, up to 1e4 mm off the origin), 4 aspects, both lenses, fov 0.4-1.4: all 8 corners inside,
   the sphere silhouette (sampled) spans 92.8-100 % of the smaller dimension.
5. Projection switch: `pixel_size_at(target)` equal within 1e-3 (in fact to rounding) for 100
   cameras, perspective → orthographic → perspective with a new fov.
6. `cube_regions_table`: an explicit 27-row table (26 regions + Home) → `view_for_region`; each
   region seen along its own direction is hit at the inset centre (110 and 220 px). From Home every
   hit pixel lands on a region of a visible face (19 regions reachable).
7. `look_at_plane`: 100 random planes, both lenses, animated and not: right = plane.x, up =
   plane.y, eye − target parallel to the normal within 1e-9.
8. `view_cube_clicks_emit_the_region_actions` (headless `egui::Context` at 2 px/pt, press and
   release events): each face clicked face-on gives `Region(Face(f))`; from Home the 3 faces, 3
   edges and the corner give their regions; off the cube nothing; the home button gives
   `SetView(Home)`. Also `view_cube_drag_emits_orbit` and `nav_bar_buttons_emit_actions` (Fit,
   Pan, projection toggle with the apparent height).
9. `gpu_tiny_feature_far_from_the_origin_is_stable_over_a_full_orbit`: a 0.01 mm sphere 1e4 mm
   from the origin, fitted and then zoomed by `0.9^s = 1/√3` so the feature fills the view (eye
   0.0135 mm away, near 1e-4 mm), 25 captures over a 360° orbit about it with some pitch, 256², 4×
   MSAA: centroid within 0.033 px (WARP; 0.031 px on the RTX) of the f64 projection and of the
   first frame, disc radius within 0.017 px (limit 0.5 px).
- Also `gpu_view_cube_inset_draws_in_the_top_right_corner` (inset rectangle, grey face at the
  centre, background off the cube, FRONT label at the face centre, hover colour, three letters
  from Home), `gpu_orthographic_view_fits_its_depth_range_to_the_scene` (a sphere 5000 mm in
  front of an eye 1 mm from its target, beyond the old 1000 × distance far plane, renders centred
  and within 2 LSB of the same view from 100 mm) and `camera::depth_range_policy`.

*Deviations:*
- `View` gains `view_cube: nav::ViewCube` next to `show_view_cube`: the layout depends on the
  display scale, which the renderer does not know. The shell sets
  `view.view_cube = ViewCube::for_scale(ppp)` so it matches `egui_glue::view_cube`.
- Face letters are horizontal egui text at the face centre (note §12); they do not rotate with
  the face.
- The fit radius is half the box diagonal (note §13), so a round part fills about 1/√3 of the
  fitted span, as specified.
- Additive API beyond §Interfaces is listed there under "Added by RND-11". No new dependency.

*Leftovers:*
- Cube hover: `ViewCube::hover` exists, but `egui_glue::view_cube` does not set it (its signature
  returns only the action). The shell can set it from `view_cube_hit` at the pointer.
- No pivot marker overlay during orbit (`NavController::pivot` is there for UI-03).
- The cube adds about 40 overlay primitives per frame, tessellated per frame like all overlays
  (see the RND-07 leftover); cheap, not benched.
- The nav bar uses text buttons; icons come with S11's icon atlas.

### 2026-11-28 - RND-13 robustness and diagnostics

*Landed (`amg-render`, new module `diagnostics.rs`; `amg-ui::viewport`):*
- **Device loss.** `encode` / `capture` already returned `RenderError::Gpu(DeviceLost)` through
  `Gpu::poll`; this is now tested after `device.destroy()`. `upload_*` (meshes, edges, points,
  fields, images) poll first and return `DeviceLost` instead of a mapping error. `poll_picks`
  answers queued and in-flight picks with `DeviceLost` (before: in-flight ones as `InvalidData`,
  queued ones never). `Viewport::show` polls, sets `ViewportResponse::lost` and paints a
  placeholder instead of the paint callback; `prepare` drops the old composite bind groups and
  logs the loss once. `RenderViewport` then draws only the placeholder (no labels, view cube,
  nav bar or toggle) and requests a repaint so the UI-10 banner appears.
- **Errors.** `GpuErrorLog` is an `on_uncaptured_error` handler that writes to `tracing`
  (`error`, field `kind`), each distinct message once, at most 64 distinct messages.
  `egui_glue::install` installs it; `Renderer::new` does **not**, so headless tests still panic
  on invalid GPU use (wgpu's default handler). Error scopes are unaffected. The `spin` example
  now registers its counting handler after `install` (which would otherwise replace it).
- **VRAM and overlay.** `RenderScene::vram` (per category; `gpu_bytes` is its total),
  `Renderer::vram_usage` (plus view targets, pick targets, instance and view buffers, fixed
  resources), `Renderer::diagnostics` and `egui_glue::paint_diagnostics`. `RenderViewport` has a
  "Stats" toggle in the top-left corner, off by default (`show_diagnostics`). `NullViewport` is
  unchanged, so no UI snapshot changes.

*Evidence (RTX 5060 Ti, DX12; GPU tests skip without an adapter):*
1. `gpu_encode_after_destroy_returns_device_lost`,
   `gpu_destroy_with_frames_in_flight_ends_in_device_lost` (`tests/diagnostics.rs`),
   `gpu_viewport_paints_the_placeholder_after_device_loss` (`egui_glue`),
   `gpu_lost_device_leaves_only_the_placeholder` (`amg-ui` `tests/viewport_diagnostics.rs`).
2. `gpu_vram_counters_equal_the_sum_of_gpu_bytes` (each category against the handles' own
   `gpu_bytes`), `gpu_vram_counts_view_targets_and_buffers` (exact target bytes: 24 B/pixel at
   1x, 80 B/pixel at 4x).
3. `gpu_validation_error_is_logged_once_with_its_label`: three identical failing
   `create_buffer` calls give one `ERROR` event naming `label = 'amg-test-bad-buffer'`; the
   counter reads 3.

*Deviations and limits:*
- wgpu reports a `destroy()`ed device lost only when its submitted work has finished, so with
  frames in flight an `encode` in that window can still succeed (1 did in a test run). On an
  idle queue the very next `encode` returns `DeviceLost`.
- egui draws with the same device, so after a **real** loss the window may be unable to present
  the placeholder or the S11 banner at all. Not verified: tests destroy the device and inspect
  egui's shapes headlessly. A driver reset was not provoked either, and wgpu 30 panics from
  `Device::poll` on fatal poll errors, which this crate does not intercept.
- VRAM counts requested sizes: no driver padding, pipelines or egui resources, and nothing that
  lives only while a capture or pick is in flight.
- The `windows-core` misaligned-pointer abort once seen in
  `lines::gpu_polylines_with_sharp_turns_have_no_gaps` is **not explained** by this work: that
  test is headless (default error handler, unchanged), and the new handler touches no DX12 or
  `windows` code. It did not reproduce (full suite once, the test alone 5 more times).

*Leftovers:* S11 follow-up for a save path that does not depend on presenting a frame after a
real device loss; the overlay shows the previous frame's data and updates only when the app
repaints; the toggle is a viewport button, not a command or preference.

### 2026-11-29 - Owner UI feedback (first hands-on test)
- New WPs: **RND-15** view cube hover highlight (Fusion-style), **RND-16** Orbit/Pan/Zoom buttons show their active state, **RND-17** ground grid in every workspace (today the grid is drawn only in sketch mode). See S11 log of the same date.

### 2026-11-29 - RND-17 ground grid

*Landed (status `Review`):*
- **`amg-render`.** New module `ground_grid.rs` and `shaders/ground_grid.wgsl`: one full-screen
  pass per view into the final image, after the final copy and **before** the overlays, so overlay
  axes (CON-05), sketch curves and gizmos lie over its lines. `ViewStyle::{ground_grid,
  ground_grid_color}` (off by default, so headless renders and existing tests are unchanged). Each
  pixel's ray is intersected with the plane z = 0 and compared with the scene depth (sample 0):
  geometry in front **or coplanar** (within one pixel of depth slope) hides the grid; geometry
  below the plane is crossed by its lines. Nothing is tessellated, so the orthographic clip range
  fitted to the scene does not cut the grid. No pick pipeline. Timed as `ground grid`.
- **Spacing.** `ground_grid_spacing(mm_per_px)` (view scale = pixel size at the camera target):
  powers of ten, minor lines 5-50 px apart, every tenth major (0.01 / 0.1 / 1 mm per px give 1 /
  10 / 100 mm majors). Over the lowest 30 % of a level the minor lines fade out and the next ones
  turn from major into minor, so a level change is continuous. Lines denser than 2-5 px fade out
  per pixel. Fading with distance from the middle of the view (full up to 1.5 half diagonals, gone
  at 6) and at grazing angles (cosine 0.02-0.25). Plane coordinates are relative to a snapped
  offset for f32 precision far from the origin.
- **Nav bar and prefs.** `egui_glue::nav_bar` has a "Grid" toggle (selected while on) emitting
  `CameraAction::SetGroundGrid`. `amg-ui::viewport::RenderViewport` draws the grid in the theme's
  grid colour, handles the toggle and remembers it through the new `amg-ui::view_prefs`
  (`view-prefs.json` in the user's config folder, default on; `amg-app` passes the path). The
  viewport is shared by all workspaces, so the grid shows in each. The light theme's `grid` token
  is darker (166, 172, 182; it had no other user), as the old value was barely visible.
- **Bench** `benches/ground_grid.rs` (new, `harness = false`).

*Evidence (RTX 5060 Ti, DX12):*
1. Default, depth, picks: `gpu_ground_grid_shows_and_lies_behind_geometry` (1x and 4x,
   perspective and orthographic: grid in an empty scene; 0 pixels changed inside a floor above or
   on the plane, lines over one below it), `gpu_ground_grid_is_never_picked` (20 grid pixels, all
   pick filters: no hit; the body still picks), `amg-ui` `tests/viewport_grid.rs`
   `gpu_ground_grid_is_on_by_default_empty_and_with_a_body` (dark and light, empty and with a
   body), `gpu_overlays_are_drawn_over_the_ground_grid`.
2. Spacing: `spacing_follows_the_view_scale_in_powers_of_ten` and
   `gpu_ground_grid_spacing_adapts_at_three_zoom_levels` (top views at 0.01 / 0.1 / 1 mm per px:
   majors every 100 px, lines every 10 px, 1x and 4x).
3. Toggle and restart: `gpu_grid_toggle_hides_and_shows_and_survives_a_restart`,
   `view_prefs::tests::the_grid_setting_round_trips_and_defaults_to_on`.
4. Budget (`AMG_STRICT_TIMING=1 cargo bench -p amg-render --bench ground_grid`: 2560x1440, 4x
   MSAA, 5 M tris + 100 k edge segments, 600-frame orbit): grid pass GPU p50 0.062 ms, p99
   0.237 ms; frame GPU p99 2.049 -> 2.186 ms without / with the grid (budget 12 ms), wall p99
   3.650 -> 3.900 ms (budget 16.6 ms), `encode` CPU p50 0.107 -> 0.126 ms.

*Deviations and limits:*
- The grid is always the XY plane: `Camera` has no up-axis (its `up` is the view's up).
- Not the RND-07 overlay grid (`OverlayList::grid`, still used by sketch mode): it has no
  distance or angle fade and is cut by the orthographic clip range.
- The scene depth test uses MSAA sample 0, so the grid's edge against geometry is not
  antialiased (as for overlays).
- The grid adds a sampleable depth target to the view (as overlays and silhouettes do).
- No existing snapshot or golden image changed.

*Leftovers:* in sketch mode on the XY plane both the sketch grid and the ground grid are drawn
(S11 / lane A may hide one); the toggle is a nav-bar button, not a command or shortcut.

### 2026-11-29 - RND-15 view cube hover feedback

*Landed (status `Review`):*
- `egui_glue::view_cube_with_hover` reports the region under the cursor next to the action
  (`ViewCubeResponse`); `view_cube` keeps its signature and calls it. Highlight and click use the
  same egui response and the same `nav::view_cube_hit`, so the tinted region is the one a click
  goes to. Over a region the cursor is a pointing hand.
- No highlight without a cursor over the cube: off the cube (the inset's empty corners keep the
  default cursor), on the home button, under another layer, and while the cube is dragged.
- `RenderViewport` writes the region into `View::view_cube.hover` in the same frame (the 3D
  passes are recorded after the UI pass), so the highlight does not lag a frame.
- The tinting itself is RND-11's drawing (every quad of the hovered region on the visible
  faces), which nothing switched on until now. Its colour is a lighter blue (linear 0.22, 0.52,
  0.95; was 0.10, 0.36, 0.85) so the dark face letters stay readable.
- `amg-ui` framework (`tool.rs`): a tool's cursor is no longer applied over the viewport
  backend's own widgets (`input_exclusions`: view cube, nav bar, Stats toggle) unless a press
  that began in the viewport is held. Before, a tool's crosshair would replace the cube's cursor.

*Evidence:*
1. `egui_glue::tests::view_cube_hover_highlights_exactly_the_region_under_the_cursor`: 2 px/pt,
   cameras along all 26 directions, sample points inside the patches of every region on each face
   seen well (n . view >= 0.2). For each: the widget reports exactly that region with the pointing
   hand, the point lies in a tinted quad, and the tinted quads are one per visible face, all of
   that region. All 26 regions covered. `view_cube_hover_is_off_away_from_the_cube` covers the
   off states.
2. `egui_glue::tests::view_cube_click_goes_to_the_highlighted_region`: all 26 regions, hover then
   click emits `Region` of the same region, and applying it lands on that view (1e-9).
- Real backend: `amg-ui/tests/viewport_cube_hover.rs` (hover value, cursor, tinted pixel of the
  captured view, click action, off again) and the tool-cursor rule on the real app.

*Leftovers:* not checked by eye in the running app. The home button keeps its own hover colour,
tooltip and default cursor, as before.

### 2026-12-03 - RND-05 transparency (WBOIT, opacity, ghost layer, x-ray)

*Landed (status `Review`):*
- `transparency.rs` (new): which instances are translucent in a view, the ghost and x-ray
  constants (`GHOST_ALPHA` 0.3, `XRAY_ALPHA` 0.25, `XRAY_EDGE_ALPHA` 0.6) and `wboit_weight`. An
  instance is translucent when the view shades faces, it uses its material (`Shading::Material`)
  and either `base_color[3] < 1`, it is on `Layer::Ghost` (an opaque ghost is drawn at
  `GHOST_ALPHA`), or the view is in x-ray and it is on `Layer::Model` (opacity capped at
  `ViewStyle::xray_alpha`).
- Draw plans: `DrawGroup::blend` (opaque, translucent, x-ray); translucent groups sort after every
  opaque group, so with nothing translucent the plan is the one of before. `LineDraw::late`: the
  edges and points of translucent instances are drawn after the composite; x-ray instances get a
  `LinePass::HiddenXRay` pass (depth `Less`, solid at `xray_edge_alpha`) before their visible pass.
- Pipelines: `PipelineKind::Wboit { lighting, flat, clipped, xray }` (`mesh.wgsl` `fs_wboit`; no
  culling, depth test against the opaque depth without writing; `accum` Rgba16Float One/One,
  `reveal` R8Unorm Zero/OneMinusSrc) and `PipelineKind::WboitComposite` (`wboit.wgsl`, new).
  Requested lazily like the other variants; `prepare_view` requests them for a scene with
  translucent instances. `StyleUniform` gains `wboit` (nearest translucent depth, 1/range, x-ray
  alpha, x-ray edge alpha).
- Frame (only when a translucent group is drawn): the opaque pass keeps the MSAA colour unresolved
  and stores depth; **accumulation** pass (timed span `transparency` begins); when edges, points
  or face highlights of translucent instances are to be drawn, the opaque depth is copied to a
  **translucent depth** target and the translucent faces are drawn into it depth-only; the
  **composite** pass runs per sample over the unresolved colour (`rgb = accum.rgb / accum.a`,
  coverage `1 - reveal`, untouched samples discarded), then draws the late edges and points and
  the face-range highlights of translucent instances against the translucent depth, and resolves
  (span ends). The main depth stays opaque-only, so silhouettes, overlays, the grid and picking
  are unchanged. View targets gain `accum`, `reveal` and the translucent depth, made on first use;
  the main depth gets `COPY_SRC` once a view has drawn something translucent.
- `ViewStyle::xray_alpha`, `ViewStyle::xray_edge_alpha`, `FrameStats::translucent` (additive).
- Ghosts stay unpickable (as before); translucent model bodies are picked as before.

*Evidence (RTX 5060 Ti, DX12; all GPU tests also pass on WARP):*
1. Order independence: `tests/transparency.rs`
   `gpu_three_translucent_quads_in_all_six_orders_match` (three 40 mm quads of opacity 0.5 /
   0.4 / 0.6, tilted through each other on one bounding sphere so no sort can order them, drawn
   in all six insertion orders, 1x and 4x MSAA): worst channel difference **1/255** (NVIDIA and
   WARP; limit 2/255). `gpu_translucent_quad_blends_over_the_background_by_its_opacity`: one
   layer at a = 0.25 / 0.5 / 0.8 is `a c + (1 - a) bg` in linear light within 1.5/255, two
   coincident 0.5 layers cover 0.75.
2. Occlusion: `gpu_opaque_objects_behind_and_in_front_of_translucent_ones_are_occluded` (1x, 4x):
   where an opaque quad in front covers the translucent one the pixel is bit-identical to the
   scene without it; over an opaque quad behind and over the background the translucent quad
   blends by its opacity (within 1.5/255); outside its footprint no pixel changes.
3. X-ray: `gpu_xray_shows_hidden_edges_at_the_configured_alpha` (cube with 12 edges,
   `ShadedVisibleEdges`, 1x and 4x, edge alpha 0.6 and 0.3): every sampled pixel of the three
   back edges (145/145, away from crossings with front edges) is white blended at the configured
   alpha over the x-rayed body (within 3/255); the front edges are full white; the body is
   translucent. Without x-ray a translucent cube keeps its back edges hidden. Also
   `gpu_ghost_layer_is_translucent_and_not_picked`, `gpu_face_highlight_shows_on_a_translucent_body`,
   unit tests `cull::tests::translucent_groups_come_after_opaque_ones_and_split_by_blend`,
   `lines::tests::translucent_instances_draw_late_and_x_ray_ones_show_hidden_edges` and
   `transparency::tests::*`.
4. Overhead (`AMG_BENCH_TRANSPARENCY_ONLY=1 cargo bench -p amg-render --bench viewport`, 2560x1440,
   4x MSAA, Studio, 1 M-triangle sphere, 600-frame orbit):

   | case | GPU p50 | GPU p99 | overhead p50 / p99 | `transparency` span p50 / p99 |
   |---|---|---|---|---|
   | opaque (`Shaded`) | 0.593 | 0.617 | - | none |
   | opacity 0.5 | 1.080 | 1.238 | +0.487 / **+0.620** | 0.928 / 1.073 |
   | x-ray | 1.079 | 1.246 | +0.486 / +0.628 | 0.928 / 1.096 |
   | opaque (`ShadedVisibleEdges`, 100 k segments) | 0.728 | 0.880 | - | none |
   | opacity 0.5 + edges | 1.502 | 1.677 | +0.774 / +0.797 | 1.351 / 1.526 |

   (ms; budget 2 ms, asserted with `AMG_STRICT_TIMING=1` for the opacity case.) Zero part:
   `gpu_nothing_translucent_skips_the_pass` (1x, 4x): with nothing translucent there is no
   `transparency` GPU span, no WBOIT target, `FrameStats::translucent` is 0, and the image is
   bit-identical before a body turns translucent and after it turns opaque again; the opaque
   bench cases have no `transparency` span. Every earlier amg-render test and render golden
   passes unchanged (`cargo nextest run -p amg-render`: 223 passed, the new ones included).

*Deviations:*
- Weight: design note §9 names eq. 9 of McGuire & Bavoil with scene-normalised depth. At CAD scale
  that curve sits on its clamp for every surface of a part seen from a few part sizes away (the
  plain average). The weight here is relative to the frame's translucent depth range (from the
  bounding spheres of the drawn translucent instances): `w = a (1 + 15 (1 - t)^2)`, the nearest
  surface counting up to 16 times the farthest. Coverage is exact whatever the weight.
- The composite runs per MSAA sample before the resolve (not on resolved targets), so translucent
  edges against opaque ones stay antialiased.
- X-ray edges: the row says "dimmed always-on-top edges". Visible parts are drawn at full
  strength, hidden parts solid at `xray_edge_alpha` (default 0.6, note §9), so the front edges
  stay distinct. Lines with `DepthMode::AlwaysOnTop` keep their own pass.
- Analysis and field shading stay opaque (those programmes have no WBOIT variant); wireframe styles
  draw no faces, so nothing is translucent there.
- Translucent bodies cut by section planes are clipped but get no caps.
- Silhouettes, overlays and the ground grid use the opaque depth: silhouettes of opaque bodies
  and grid lines behind a translucent body are drawn over it; translucent bodies get no
  silhouette.
- Face-range highlights (hover, selection) of translucent bodies are drawn opaque on their
  nearest face after the composite.

*Leftovers:*
- No UI: S10 lists no `amg-ui` hook for RND-05, so there is no opacity control or x-ray toggle
  yet (the material opacity already reaches `base_color[3]` through the S11 adapter). Suggested
  S11 / lane D WP: an x-ray toggle in the nav bar (`ViewStyle::xray`) and an opacity slider in
  the body properties.
- Owner bench on the target 1440p machine (numbers above are from this machine).
- Not checked by eye in the running app.
- No new dependency; THIRD_PARTY.md unchanged. No operation on the UI thread longer than before:
  the new pipelines are built by the existing lazy variant jobs.

### 2026-12-04 - RND-09 headless thumbnails and visual regression

*Landed (status `Review`):*
- **Golden images.** `amg_testkit::assert_render_golden!(case, image[, warp_only])` compares a
  rendered image with `tests/golden/render/<case>.png` using the note §15 thresholds (a pixel
  mismatches above 3 per channel; fail above 0.1 % mismatching pixels or any channel above 48,
  or a size change). On failure `<case>_actual.png` and `<case>_diff.png` go to
  `<target>/render-diff/` (diff: mismatches red, above 48 yellow, matches dimmed); a later pass
  or bless removes them. `AMG_BLESS=1` writes the golden and is refused unless
  `AMG_WGPU_BACKEND=warp` and `CI` is unset. The harness is `amg_testkit::ImageGolden`
  (S00 Interface changes 2026-12-04).
- **17 golden scenes** (`crates/amg-render/tests/golden.rs`, tests `gpu_golden_*`, 240x180,
  248 kB of PNGs in total, plain git binaries since `.gitattributes` keeps PNG out of LFS): the
  six visual styles on a block with a cylindrical boss (B-rep-like edges and vertices), a
  hatched section through both bodies (RND-06), a banded scalar field with isolines (RND-08),
  zebra, overhang and draft analyses (RND-08), overlays (triad, arrow, ring, plane quad, sketch
  polyline and points, polygon, x-ray line, grid; RND-07), x-ray and the ghost layer with a
  translucent body (RND-05 / UI-31), a selection plus a face-range hover highlight (RND-04),
  silhouettes with the ground grid and a view cube (RND-12 / RND-17 / RND-11), and the Home
  thumbnail.
- **Thumbnails** (`src/thumbnail.rs`): `Renderer::thumbnail(size) -> Result<Vec<u8>>` (PNG) and
  `thumbnail_with(&ThumbnailOptions)`, blocking (variants built first; job, test and headless
  threads), and `begin_thumbnail` → `PendingThumbnail::{try_get, wait}` for a non-blocking
  start. The thumbnail renders into a temporary view (removed after submit), so user views are
  untouched; it fits the visible model-layer bounds from `StandardView::Home` with the
  viewport's `NavController::set_view` fit, and by default leaves out other layers, section
  planes, the scene overlay list and the highlight layers (emptied for that frame and restored).
- `RgbaImage::{to_png, from_png}` (from the Interfaces; `png` is now a normal dependency of
  `amg-render`), `RenderError::Image`, `RenderScene::visible_bounds_in(LayerMask)`,
  `View::scene_overlays` (default true).
- Bench `benches/thumbnail.rs`.

*Done-when evidence:*
1. 17 golden scenes pass on WARP (the CI-pinned `Microsoft.Direct3D.WARP` 1.0.20, installed
   next to the test binaries as CI does): every case 0 mismatching pixels, largest channel
   difference 0. On the RTX 5060 Ti (DX12) with the same thresholds all pass too: 16 cases with
   no pixel beyond 3 (largest channel difference 1-3), `section_caps` 4 pixels (0.009 %, largest
   33), so no case is `warp_only` today.
2. `gpu_golden_camera_shift_fails_with_diff_images`: the `style_shaded_visible_edges` scene with
   the camera moved by exactly one pixel at the target (checked by projection) fails against the
   committed golden: 2005 of 43 200 pixels (4.64 %) beyond 3, largest difference 191 (WARP;
   1999 px on DX12); the test reads back the actual PNG (equal to the render) and the diff PNG
   (> 100 marked pixels).
3. `gpu_render_bless_round_trip`: blessing a render into a temporary directory writes a PNG
   equal to the render; a fresh renderer then matches with 0 mismatching pixels; a changed style
   fails with actual and diff images; re-blessing makes it pass and clears them. Unit tests in
   the testkit cover the thresholds at their limits (5 vs 6 of 5000 pixels, 48 vs 49), missing
   goldens, size changes and the bless refusal.
4. `cargo bench -p amg-render --bench thumbnail` on the RTX 5060 Ti, 1 002 528-triangle sphere,
   256x256, 4x MSAA, 100 runs: whole `Renderer::thumbnail` call p50 1.0-1.2 ms, p99 1.5-2.4 ms,
   max 2.5 ms (two runs); split: `begin_thumbnail` p50 0.6 ms, GPU + read-back p50 0.1-0.35 ms,
   PNG encode p50 0.2 ms; PNG 17.9 kB. The first call, which also builds the thumbnail style's
   pipeline variants, took 187 ms. Asserted < 100 ms under `AMG_STRICT_TIMING=1`;
   `-- --test` runs on WARP. `gpu_thumbnail_fits_home_view_and_leaves_the_views_alone` checks
   the fit (bounds centre projects to the image centre, content inside the image, filling
   > 150 of 256 px), the Home direction, that preview bodies, sections, overlays and highlights
   are left out, and that the user's view, the highlight layers and the view-target VRAM are
   unchanged; `gpu_thumbnail_begin_and_poll` the non-blocking path and `overlays: true`.

*Deviations:*
- The macro is in `amg-testkit` (as the WP text says "amg-testkit golden dir"), not in
  `amg-render`: the testkit cannot depend on `amg-render`, so it takes any value with `size` and
  `pixels` fields. Blessing additionally requires `AMG_WGPU_BACKEND=warp`, so goldens are always
  WARP renders.
- `thumbnail(scene, size)` is `Renderer::thumbnail(size)`: the renderer owns the scene. Size is
  `[u32; 2]` (non-square thumbnails for 3MF / DOC-07 callers).

*Leftovers:*
- Nothing calls the thumbnail yet: DOC-07 `thumbnail.png` on save (S01 / S11), IO-15 3MF
  thumbnails (S12) and `amg-cli` (S18) wire it in their own WPs. A save job calls
  `thumbnail_with` on its job thread, or the UI thread calls `begin_thumbnail` (< 1 ms) and
  polls; the cold first call (187 ms, pipeline builds) must not run on the UI thread (busy
  feedback rule).
- egui-painted labels (overlay labels, view-cube letters) are not in captures, so not in the
  goldens or thumbnails.
- The triangle wireframe of mesh bodies (`POLYGON_MODE_LINE`, native 1-px lines) has no golden;
  add one if WARP and hardware agree.
- CI's `golden` job has not run these yet (no CI run from this worktree); the local WARP is the
  CI-pinned DLL.

## Interface changes

### 2026-12-04: RND-09 (additive; lane D, plus `amg-testkit`)
`amg-render`: `RgbaImage::{to_png, from_png}` (already in the Interfaces), `RenderError::Image`,
`ThumbnailOptions`, `PendingThumbnail`, `Renderer::{thumbnail, thumbnail_with, begin_thumbnail,
thumbnail_camera}`, `RenderScene::visible_bounds_in`, `View::scene_overlays` (default true, so
existing views draw overlays as before); `png` moved from dev- to normal dependency.
`amg-testkit` (lane E): image goldens and `assert_render_golden!`, recorded in S00 Interface
changes 2026-12-04.

### 2026-11-29: RND-17 (additive, lane D only)
No other lane's code changes. `amg-render`: `ViewStyle::{ground_grid, ground_grid_color}`,
`CameraAction::SetGroundGrid(bool)` (returned by `apply_camera_action` for the shell, like
`SetVisualStyle`), `ground_grid_spacing`, `GroundGridSpacing`, `GROUND_GRID_MIN_PX`; GPU pass name
`ground grid`. `amg-ui`: module `view_prefs` (`ViewPrefs`, `default_view_prefs_path`),
`RenderViewport::{with_prefs_path, ground_grid_shown, show_ground_grid}`, light `ThemeTokens::grid`
darker. `amg-app`: passes the preferences path to the viewport.

### 2026-11-29 - RND-16 navigation tool state

*Landed (status `Review`):*
- **Mode state** stays in `amg_ui::nav::Navigator`. New `active_mode()`: the running navigation
  drag's mode (whatever button started it), else the mode armed from the nav bar. New
  `cancel_mode()`: ends the drag where it is and disarms. `StartMode` now toggles (a second click
  on the selected button turns the mode off; another button replaces it). As before, an armed
  mode ends with its primary drag.
- **Nav bar**: `egui_glue::nav_bar_with_mode(ui, style, cam, active)` draws Orbit / Pan / Zoom
  with `selectable_label`, the widget RND-17 uses for "Grid": the theme's selection fill (the
  accent, white text) while on, no frame while off (hover still frames it). `nav_bar` is kept and
  passes `None`. `amg-render` holds no mode state.
- **Shell**: `ViewportBackend::set_nav_mode` (default no-op) is called before each `show`;
  `RenderViewport` hands the mode to the nav bar.
- **Esc** turns navigation off before anything else gets it: the active tool, the select-through
  list and the selection see only the next Esc (Fusion treats navigation as transparent to the
  command). An open marking menu (or a tracked right press) still closes first.
- A navigation drag whose button is no longer held but whose release went elsewhere (a command
  started mid-drag drops the button's owner) is ended, so its button does not stay selected.

*Evidence:*
1. Selected exactly while active: `egui_glue::tests::nav_bar_draws_only_the_active_mode_selected`
   (none / Orbit / Pan / Zoom, exactly one selection fill, both egui themes) and
   `amg-ui/tests/nav_mode.rs` on the real app: button on / off / replaced / Esc / armed primary
   drag for all three; middle-button orbit, pan and zoom (Blender table) during and after the
   drag; Esc mid-drag; Esc with a tool that consumes Esc; a command started mid-drag.
2. Both themes: the app test above runs the button cases in Light and Dark and looks for the
   theme's accent fill under the label; `the_selected_fill_is_visible_in_both_themes` measures
   label contrast 4.65 (light) / 3.31 (dark) and fill against the viewport's bottom colour 2.87 /
   4.93.
- `cargo nextest run -p amg-render -p amg-ui`: 666 passed, 2 skipped. The app tests use a
  `NullViewport` carrying the real nav bar; `RenderViewport`'s one-line hand-over has no test of
  its own, and nothing was checked by eye in the running app.

*Deviations / leftovers:*
- No keyboard shortcut toggles a navigation mode today, so Esc is the only key that changes it.
- Wheel zoom, view-cube drags and `CameraControl` calls are instantaneous and light no button.
- Unchanged routing: a tool that consumes primary drags keeps them, so an armed mode stays
  selected (and armed) until a drag reaches navigation or the user turns it off.

## Interface changes

### 2026-11-29: RND-15 (additive, lane D only)
No other lane's code changes. `amg-render`: `egui_glue::{view_cube_with_hover,
ViewCubeResponse}`. **Behaviour:** `egui_glue::view_cube` sets a pointing-hand cursor over a
cube region; `amg-ui` applies a tool's cursor only while the pointer is on the viewport proper
(not on `ViewportBackend::input_exclusions`) or a viewport press is held.

### 2026-11-29: RND-16 (additive, lane D only)
No other lane's code changes. `amg-render`: `egui_glue::nav_bar_with_mode`. `amg-ui` (framework):
`nav::Navigator::{active_mode, cancel_mode}`, `viewport::ViewportBackend::set_nav_mode` (default
no-op). **Behaviour:** `CameraAction::StartMode` toggles in `Navigator::apply`; Esc leaves a
navigation mode before it reaches the active tool or the selection.

### 2026-11-28: RND-13 (additive, lane D only)
No other lane's code changes. `amg-render`: `Renderer::{capture_errors, error_log, vram_usage,
diagnostics}`, `GpuErrorLog`, `SceneVram`, `VramUsage`, `Diagnostics`, `RenderScene::vram`,
`egui_glue::{paint_diagnostics, DEVICE_LOST_TITLE, DEVICE_LOST_HINT}` (§Interfaces).
`amg-ui::viewport`: `RenderViewport::{diagnostics_shown, show_diagnostics}`.
**Behaviour:** after `egui_glue::install`, uncaptured wgpu errors on the shared device are
logged instead of panicking (this includes compute work outside an error scope).

### 2026-11-09: RND-01 changes outside lane D's crates (minimal and additive)
- **Root `Cargo.toml` (S00):** workspace deps `egui`, `egui-wgpu`, `eframe` 0.36.2, as this spec
  requested; `Cargo.lock` updated.
- **`deny.toml` (S00):** per-crate exception for `epaint_default_fonts` (OFL-1.1,
  Ubuntu-font-1.0, font data from egui's `default_fonts`); without it `cargo deny` rejects egui.
- **Note for S00 FND-09 / S11:** compare `Gpu` identity with
  `amg_render::egui_glue::shares_device`, not `Device` equality alone.

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S05 (inspection).**
  - RND-06: S05 asks for up to **6** planes (box sections from combined section analyses;
    QUESTIONS #29, accepted by the owner 2026-10-20) instead of 4; per-body scope (a section affects only selected bodies); hatch
    styles none / 45° lines / cross with spacing in px and angle; cap colour = body colour or
    uniform; outline polylines. S05 INS-02 computes geometric caps on the CPU for section stats;
    whether RND-06 also displays those CPU cap meshes (plane-local uv in mm) or only its own GPU
    caps is lane D's call.
  - RND-04: a pick returns the mesh face index (primitive id), the world-space f64 pick ray and
    world units per pixel at the hit depth (snap radii).
  - RND-07: measurement dimension overlay (witness lines, markers, leader + label, always on top),
    angle arc and circle display, centre-of-mass glyph, construction-geometry display (plane
    squares, axis segments, point markers) with pick ids, curvature-comb polylines.
  - RND-08: accept 0/1 fields and NaN (drawn grey), zebra stripe controls, per-body overlay enable.
- **From S16 (AM).**
  - RND-08 overhang mode per body instance with uniforms (f32, body-local) `build_dir`,
    `cos_critical`, `contact_plane: vec4`, `contact_tolerance`, and colours for supported /
    overhang ramp (severity = clamp((c − cos α)/(1 − cos α), 0, 1)) / contact; flat face normal.
    The rule in `docs/notes/viewport-rendering.md` §11 must match `docs/notes/am-build-prep.md`
    §1.2–1.3 (`−n·d > cos α`, strict); the AM-02 golden file
    `tests/golden/am/overhang_classes.toml` (5 000 cases) is the arbiter.
  - Per-face scalar or class buffer indexed by `primitive_index`, so the exact CPU classes can be
    shown after the fine job (per-vertex scalars stay as fallback).
  - RND-03/RND-07 helper items: non-pickable meshes (flat colour + alpha), polyline sets (colour,
    width) and a per-instance tint colour, for plate, grid, volume box and exclude areas.
  - Benchmark: overhang overlay on, 5 M triangles, ≥ 60 fps (AM-12 Done-when).
  - S10's request that AM-03 depend on RND-07 is not applied: AM-03 is placement maths in
    `amg-am`; AM-11 (the UI that draws the plate) already depends on RND-07.
- **From S12 (import/export).** IO-10 now depends on RND-07 (`image_plane`); applied in S12's WP
  table. IO-15 writes 3MF thumbnails through `Renderer::capture` once RND-09 lands (Phase 3);
  until then no thumbnail is written.
- **From S17 (materials).** RND-10 depends on MAT-02 (unchanged). `amg-render` receives plain
  linear floats via the `amg-ui::materials` adapter, with no crate dependency.

### 2026-11-23: request from INS-09 (lane A, S05 Section Analysis)
No change in `amg-render`: INS-09 uses the RND-06 API as it is (`add_section` / `section_mut` /
`remove_section`, `Hatch`, `Instance::sectioned`, `Material::cap_color`) through the `amg-ui`
viewport and scene adapter (S11 Interface changes 2026-11-23).
- **Request (open, lane D's call):** a way to draw S05's geometric caps (INS-02 `Cap`: world
  triangles with plane-local `uv` in mm) with RND-06's hatch and cap colour, e.g. a per-instance
  "cap mesh" flag that uses `uv` for world-anchored hatching and skips clipping by its own plane.
  Until then the displayed caps are RND-06's ray–plane caps of closed meshes (exact per pixel for
  closed, oriented meshes); the CPU caps give the section statistics and the RND-07 outlines / open
  curves, and per-analysis body scopes reduce to per-body `sectioned` (a body in the scope of one
  visible analysis is clipped by all of them).
### 2026-11-23: request from AM-12 (lane G, S16 overhang overlay)
No change in `amg-render`: AM-12 sets `Instance::shading = Shading::Analysis(Analysis::Overhang {
build_up, critical, plate_height, plate_tol })` per plate item through the `amg-ui` scene adapter
(S11 Interface changes 2026-11-23, AM-12), from AM-02 `shader_params`.
- **Request (open, from S16 Expected-from-other-specs, also RND-08's leftover):** a per-face class
  or scalar buffer indexed by `primitive_index` (with the vertex-pulling fallback when
  `PRIMITIVE_INDEX` is missing), so the exact CPU classes of AM-12's fine pass can be shown after
  the job. Proposed shape: `upload_face_classes(gpu, mesh, &[u8]) -> GpuField` (`FieldKind::FaceClass`,
  length = triangle count) and `Analysis::Overhang { .., classes: Option<FieldKey> }`: when bound, the
  fragment takes the class from the buffer and only the severity ramp from the normal. Until then
  the live shader is the display; AM-12 measured 99.93 % per-face agreement with the CPU buffer
  (the misses are degenerate faces and the per-fragment vs per-face contact band).

### 2026-11-29: CON-05 (lane A, S05 origin display) - additive
- `OverlayList::append(&mut self, other: &OverlayList)`: adds `other`'s primitives and labels after
  this list's (point and triangle runs re-based, handles kept). The `amg-ui` view draws the origin
  (a document layer's background list) first and the tool's overlays after it. Test:
  `overlay::tests::append_equals_drawing_both_lists_into_one` (same items and tessellation as
  drawing both into one list). No other change; the origin uses `plane_quad` / `polyline` /
  `points` with `DepthMode::Test` and a translucent plane fill as they are.

### 2026-11-30: MESH-11 (lane C, S07 wall thickness) - additive
- `upload_scalar_values(gpu, values, ctx) -> Result<GpuField, RenderError>` (re-exported): the
  `upload_scalar_field` upload for a mesh known only by its vertex count (`values.len()`), so a
  host can upload a field on a job while the mesh already lives in the `RenderScene`.
  `upload_scalar_field` now checks the length and delegates to it (same buffer, same extent).
  A field whose length differs from the instance's mesh falls back to the material, as before.
  No shader, pipeline or `RenderScene` change; the `amg-ui` scene adapter binds the field with
  `insert_field` / `remove_field` and `FieldBinding::scalar` as RND-08 documents.

### 2026-12-02: from IMP-05 (lane C; `amg-render`, additive)
- `RenderScene::{set_external_source, external_source}` and the trait
  `ExternalLayerSource: Send + Sync + Debug` with `fn encode(&self, frame: &mut ExternalFrame<'_>)
  -> Option<ExternalLayer>`. `ExternalFrame` carries the `Gpu`, the view's command encoder, its
  `ViewId`, `Camera`, the exact `CameraUniform` block the meshes use, the view size and the
  style's `Lighting`. `Renderer::encode_view` calls the source once per view and frame, before
  the external-layer composite, and composites what it returns; when it returns `None` (or no
  source is set) the static `set_external_layer` layer is used as before. Setting a source bumps
  the scene revision.
- Why: the S10 `ExternalLayer` is one texture pair for the whole scene, while the ray march
  must be drawn per view with that view's camera block and size (multi-view, resize), on the
  renderer's encoder (no extra submit, no frame of lag between the mesh and the layer depth).
- Re-exported at the crate root: `ExternalFrame`, `ExternalLayer`, `ExternalLayerSource`,
  `Instance`, `Layer`, `LayerMask`, `Material`, `RenderScene` (some were only reachable through
  `scene::`). No shader, pipeline or existing signature changes; no `amg-doc` types.

### 2026-12-03: from INS-05 (lane A) - no S10 change
- INS-05 draws Draft Analysis with `Shading::Analysis(Analysis::Draft { pull, max_angle,
  required })` per body (through the new `amg-ui` per-body shading, S11) and curvature /
  accessibility as `Shading::Field` scalar fields; legends use `legend`, `colormap_rgb`,
  `NAN_COLOR` and `DRAFT_INSUFFICIENT_COLOR`. No renderer change.
- Request (with S16 AM-12): a per-face scalar buffer for `Shading::Field`, so 0/1 fields such as
  accessibility stay crisp on flat CAD meshes whose corner vertices are shared by several faces.

### 2026-12-03: from UI-31 (lane D; `amg-render` `egui_glue`, additive)
- `CameraAction::SetXRay(bool)` (new variant) and `egui_glue::XRAY_LABEL`.
  `nav_bar_with_mode`'s Visual Style combo gains an "X-ray" entry after the six styles. It is
  enabled in the shaded styles only, and while x-ray is on the closed combo reads
  "<style>, X-ray". `apply_camera_action` returns `SetXRay` to the caller (the shell keeps the
  flag per document and sets `ViewStyle::xray` through `RenderViewport`).
- No shader, pipeline or existing signature changes. Test:
  `egui_glue::tests::visual_style_menu_toggles_xray_in_shaded_styles_only`.

