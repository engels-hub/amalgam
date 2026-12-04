//! wgpu renderer: scene mirror, picking, analysis shaders and result plots. Fed via `RenderScene`, never `amg-doc`.
//!
//! Spec: S10. Lane: D.
//!
//! RND-01 is the Phase-0 spike: [`Renderer`] with per-view offscreen targets, the f64
//! [`Camera`] with relative-to-eye (RTE) matrices, one Lambert + headlight pipeline,
//! [`upload_mesh`], headless [`Renderer::capture`] and the `egui_glue` paint callback.
//!
//! RND-03 adds the [`RenderScene`]: shared meshes, instances whose 128-byte records are
//! rewritten only when changed, layers, CPU frustum culling with a front-to-back draw plan,
//! several views over one scene ([`Renderer::capture_many`]) and the [`ExternalLayer`]
//! composite.
//!
//! RND-02 adds the shading framework: PBR-lite [`Lighting::Studio`] (GGX key and fill lights
//! plus a hemisphere ambient), a procedural [`Lighting::Matcap`] and the headlight
//! [`Lighting::Flat`], all with CPU references ([`shade_reference`]); octahedral `Snorm16x2`
//! normals ([`oct_encode`]); a view-normal target; MSAA 1/4, optional FXAA and gradient
//! backgrounds ([`ViewStyle`]); pipeline variants from WGSL `override` constants, created lazily
//! on jobs ([`RendererConfig::jobs`]); an optional depth pre-pass; [`Material`] metallic and
//! roughness.
//!
//! RND-12 adds lines and points: [`upload_edges`] / [`upload_points`], screen-space wide lines
//! with a capsule distance (any width, antialiasing, round joins, dashes) and a view-space depth
//! offset, hidden-edge passes, point sprites, a silhouettes post pass and Fusion's six
//! [`VisualStyle`]s, with the triangle wireframe of mesh bodies drawn through
//! `POLYGON_MODE_LINE` (feature edges without it).
//!
//! RND-06 adds section planes ([`SectionPlane`], up to [`MAX_SECTIONS`]): clipped pipeline
//! variants that `discard` in the mesh, depth, line, point and wireframe passes, back-face caps
//! by ray–plane intersection with a per-instance cap colour and screen-constant hatching, drawn
//! only for closed meshes, and a cap depth pass that puts cap depth on the plane.
//!
//! RND-08 adds analyses and fields ([`Shading`] per instance, design note §11): zebra, draft and
//! overhang shader modes computed live from the normal, per-vertex scalar fields
//! ([`upload_scalar_field`]) through a colormap LUT texture array ([`ColorMap`], with
//! [`colormap_rgb`] as the CPU reference) with bands, isolines and out-of-range colours, the
//! [`legend`] ticks, and vector-field deformation ([`upload_vector_field`], [`Deformation`],
//! [`Animation`]). Switching shading rewrites two 128-byte records, never geometry.
//!
//! RND-04 adds GPU picking ([`Renderer::request_pick`] / [`Renderer::poll_picks`]): an id + depth
//! pick pass (B-rep face-id attribute, mesh `primitive_index` or vertex pulling, edges and points
//! by id), scissored point picks resolved vertex > edge > face with f64 world positions, section
//! clipping and cap picks ([`CAP_SUB`]), rectangle window / crossing selection through compute
//! flags, and hover / selection highlight ([`RenderScene::set_highlight_layer`]): instance tint,
//! face-range redraws with depth `Equal`, edge and point state buffers.
//!
//! RND-07 adds overlays ([`OverlayList`] via [`RenderScene::begin_overlays`], design note §12):
//! polylines, arrows, rings, triads, plane quads, an adaptive grid, image planes
//! ([`upload_image`]), points, sprites and filled polygons at constant pixel size, drawn after the
//! scene into the final image with their own depth and a [`DepthMode`] against the scene
//! (x-ray dimming from the scene depth); pickable handles reported as [`SubKind::Handle`];
//! labels projected by [`Renderer::project_labels`] for egui painting
//! (`egui_glue::paint_labels`); and [`OverlayInset`]s (`View::insets`), the view-cube rendering
//! hook for RND-11.
//!
//! RND-11 adds navigation ([`nav`]): [`nav::NavController`] (orbit about a pivot, free or
//! constrained, zoom to the cursor, pan with the grabbed point, fit, standard views,
//! `look_at_plane`, projection switch, 300 ms transitions), the near-plane policy
//! ([`Camera::depth_range_for`]: orthographic depth fitted to the visible scene), the view cube
//! ([`nav::ViewCube`] drawn as an inset when `View::show_view_cube`, [`nav::view_cube_hit`]) and
//! the `egui_glue::{view_cube, nav_bar}` widgets emitting `CameraAction`s.
//!
//! RND-13 adds robustness and diagnostics: after a device loss [`Renderer::encode`] and the
//! uploads return [`amg_jobs::gpu::GpuError::DeviceLost`] and the `egui_glue` viewport paints a
//! placeholder; [`GpuErrorLog`] sends uncaptured wgpu errors to `tracing`, each once;
//! [`Renderer::vram_usage`] counts VRAM by category and [`Renderer::diagnostics`] feeds the
//! diagnostics overlay (`egui_glue::paint_diagnostics`).
//!
//! RND-05 adds transparency (design note §9): weighted blended order-independent transparency
//! for instances whose opacity (`Material::base_color[3]`) is below 1, the [`Layer::Ghost`] layer
//! ([`GHOST_ALPHA`]) and the x-ray style ([`ViewStyle::xray`]: model bodies at [`XRAY_ALPHA`],
//! their hidden edges at [`XRAY_EDGE_ALPHA`]). Nothing is recorded when nothing is translucent.
//!
//! RND-09 adds headless thumbnails and visual regression: [`Renderer::thumbnail`] (PNG bytes of
//! the model from the Home view, fitted, in a temporary view; [`Renderer::begin_thumbnail`] for
//! the non-blocking start), [`RgbaImage::to_png`] / [`RgbaImage::from_png`], and the golden
//! images under `tests/golden/render/` checked with `amg_testkit::assert_render_golden!`
//! (blessed on WARP, thresholds of design note §15).
//! The remaining S10 API arrives with the later work packages.

#![warn(missing_docs)]

mod analysis;
mod camera;
mod colormap_data;
mod cull;
mod diagnostics;
mod error;
mod ground_grid;
mod highlight;
mod lines;
pub mod nav;
mod overlay;
mod pick;
mod pipelines;
mod renderer;
mod scene;
mod section;
mod shading;
mod thumbnail;
mod transparency;
mod upload;

#[cfg(feature = "egui")]
pub mod egui_glue;

pub use wgpu;

pub use analysis::testing as analysis_testing;
pub use analysis::{
    Analysis, AnalysisOutput, Animation, CONTACT_COLOR, ColorMap, DRAFT_INSUFFICIENT_COLOR,
    Deformation, FieldBinding, FieldKind, GpuField, ISOLINE_ALPHA, ISOLINE_COLOR, LUT_SIZE, Legend,
    NAN_COLOR, OVERHANG_HIGH_COLOR, OVERHANG_LOW_COLOR, OutOfRange, Shading, ZEBRA_DARK,
    ZEBRA_LIGHT, class, colormap_lut, colormap_rgb, decode_class, draft_angle, legend,
    overhang_class, overhang_severity, upload_scalar_field, upload_scalar_values,
    upload_vector_field, zebra_t,
};
pub use camera::{Camera, CameraUniform, DepthRange, Projection};
pub use diagnostics::{Diagnostics, GpuErrorLog, SceneVram, VramUsage};
pub use error::RenderError;
pub use ground_grid::{GROUND_GRID_MIN_PX, GroundGridSpacing, ground_grid_spacing};
pub use highlight::{HighlightItem, HighlightLayer, Range32};
pub use lines::{
    DepthMode, EdgeData, GpuEdges, GpuPoints, HIDDEN_ALPHA, HIDDEN_DASH_PX, LineStyle, PointData,
    PointStyle, Polyline, VisualStyle, upload_edges, upload_points,
};
pub use overlay::{GpuImage, LabelStyle, OverlayInset, OverlayList, ProjectedLabel, upload_image};
pub use pick::{
    BODY_SUB, PickBackend, PickFilter, PickHit, PickRegion, PickRequest, PickResult, PickTicket,
    RectMode, SubKind,
};
pub use renderer::{
    Background, Capture, FrameStats, GpuTimings, PipelineTiming, Renderer, RendererConfig,
    RgbaImage, View, ViewStyle,
};
pub use scene::{
    ExternalFrame, ExternalLayer, ExternalLayerSource, Instance, Layer, LayerMask, Material,
    RenderScene,
};
pub use section::{Hatch, MAX_SECTIONS, SectionPlane, section_cap_point};
pub use shading::{Lighting, oct_decode, oct_encode, shade_reference};
pub use thumbnail::{PendingThumbnail, ThumbnailOptions};
pub use transparency::{GHOST_ALPHA, XRAY_ALPHA, XRAY_EDGE_ALPHA, wboit_weight};
pub use upload::{
    FaceRange, GpuMesh, MeshData, UNASSIGNED_FACE, geometry_bytes_uploaded, upload_mesh,
    upload_mesh_with_faces,
};

/// OR these into `GpuConfig::optional_features` before `Gpu::new` (all have fallbacks).
pub const OPTIONAL_FEATURES: wgpu::Features = wgpu::Features::PRIMITIVE_INDEX
    .union(wgpu::Features::POLYGON_MODE_LINE)
    .union(wgpu::Features::TIMESTAMP_QUERY);

amg_core::define_id! {
    /// A view (viewport) of the [`Renderer`].
    pub struct ViewId;
    /// A mesh in the [`RenderScene`].
    pub struct MeshKey;
    /// An edge set in the [`RenderScene`].
    pub struct EdgesKey;
    /// A point set in the [`RenderScene`].
    pub struct PointsKey;
    /// A per-vertex field in the [`RenderScene`] (RND-08).
    pub struct FieldKey;
    /// An instance in the [`RenderScene`].
    pub struct InstanceKey;
    /// A section plane in the [`RenderScene`].
    pub struct SectionKey;
    /// An overlay image in the [`RenderScene`] (RND-07).
    pub struct ImageKey;
}

/// Pick sub-id of a section cap (kind face): picking (RND-04) reports a cap hit with this
/// sub-id and the world point from [`section_cap_point`].
pub const CAP_SUB: u32 = (1 << 30) - 1;

/// Dense id chosen by the scene adapter, written to the id buffer by picking (RND-04).
/// 0 means nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct PickId(pub u32);
