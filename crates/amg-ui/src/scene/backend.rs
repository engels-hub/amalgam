//! Where the scene adapter's output goes: S10's `RenderScene` ([`GpuSceneBackend`]) or a
//! recording mirror without a GPU ([`CpuSceneBackend`], tests and `NullViewport`).
//!
//! The adapter never names `amg-doc` types here: a backend sees display meshes, instances
//! and highlight lists only (no `amg-doc` types inside `amg-render`).

use std::any::Any;
use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use amg_core::Transform;
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;
use amg_render::{
    EdgeData, EdgesKey, FaceRange, FieldKey, GpuEdges, GpuField, GpuImage, GpuMesh, ImageKey,
    Instance, InstanceKey, Layer, Material, MeshKey, RenderError, RenderScene, RgbaImage,
};

use super::RenderEntityKey;
use super::tess::DisplayMesh;

/// A display mesh allocated by the adapter (never reused within a session).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct MeshSlot(pub u64);

/// An instance allocated by the adapter (never reused within a session).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct InstanceSlot(pub u64);

/// A per-vertex scalar field allocated by the adapter (never reused within a session;
/// additive, MESH-11).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FieldSlot(pub u64);

/// An overlay image allocated by the adapter (never reused within a session; additive,
/// S12 IO-10).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ImageSlot(pub u64);

/// An uploaded RGBA image (RND-07 `upload_image`), or only its size for the CPU backend
/// (additive, S12 IO-10: canvas pictures).
#[derive(Debug)]
pub struct UploadedImage {
    gpu: Option<GpuImage>,
    size: [u32; 2],
}

impl UploadedImage {
    /// An image on the GPU of `size` pixels.
    pub fn gpu(image: GpuImage, size: [u32; 2]) -> UploadedImage {
        UploadedImage {
            gpu: Some(image),
            size,
        }
    }

    /// No GPU: only the size is kept.
    pub fn cpu(size: [u32; 2]) -> UploadedImage {
        UploadedImage { gpu: None, size }
    }

    /// Width and height in pixels.
    pub fn size(&self) -> [u32; 2] {
        self.size
    }

    /// The GPU image, if this is one.
    pub fn into_gpu(self) -> Option<GpuImage> {
        self.gpu
    }
}

/// An uploaded per-vertex scalar field (RND-08 `upload_scalar_values`), or only its length for
/// the CPU backend (additive, MESH-11).
#[derive(Debug)]
pub struct UploadedField {
    gpu: Option<GpuField>,
    len: u32,
}

impl UploadedField {
    /// A field on the GPU.
    pub fn gpu(field: GpuField) -> UploadedField {
        UploadedField {
            len: field.vertex_count(),
            gpu: Some(field),
        }
    }

    /// No GPU: only the value count is kept.
    pub fn cpu(len: u32) -> UploadedField {
        UploadedField { gpu: None, len }
    }

    /// Number of values (one per mesh vertex).
    pub fn len(&self) -> u32 {
        self.len
    }

    /// Whether the field has no values.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The GPU field, if this is one.
    pub fn into_gpu(self) -> Option<GpuField> {
        self.gpu
    }
}

/// The result of an upload: a GPU mesh, or only its size for the CPU backend.
#[derive(Debug)]
pub struct UploadedMesh {
    gpu: Option<GpuMesh>,
    triangles: u32,
    gpu_edges: Option<GpuEdges>,
    edge_polylines: u32,
    triangle_wire: bool,
}

impl UploadedMesh {
    /// A mesh on the GPU.
    pub fn gpu(mesh: GpuMesh) -> UploadedMesh {
        UploadedMesh {
            triangles: mesh.triangle_count(),
            gpu: Some(mesh),
            gpu_edges: None,
            edge_polylines: 0,
            triangle_wire: false,
        }
    }

    /// No GPU: only the triangle count is kept.
    pub fn cpu(triangles: u32) -> UploadedMesh {
        UploadedMesh {
            gpu: None,
            triangles,
            gpu_edges: None,
            edge_polylines: 0,
            triangle_wire: false,
        }
    }

    /// Adds the body's edge set of `polylines` polylines (`None`: no GPU; additive, UI-22). It
    /// is inserted and removed together with the mesh.
    #[must_use]
    pub fn with_edges(mut self, edges: Option<GpuEdges>, polylines: u32) -> UploadedMesh {
        self.gpu_edges = edges;
        self.edge_polylines = polylines;
        self
    }

    /// A mesh body: the wireframe styles draw its triangle wireframe also when it has an edge
    /// set (additive, MESH-31).
    #[must_use]
    pub fn with_triangle_wire(mut self, triangle_wire: bool) -> UploadedMesh {
        self.triangle_wire = triangle_wire;
        self
    }

    /// Whether the wireframe styles draw the triangle wireframe (MESH-31).
    pub fn triangle_wire(&self) -> bool {
        self.triangle_wire
    }

    /// Number of edge polylines uploaded with the mesh.
    pub fn edge_polylines(&self) -> u32 {
        self.edge_polylines
    }

    /// Triangle count.
    pub fn triangles(&self) -> u32 {
        self.triangles
    }

    /// The GPU mesh, if this is one.
    pub fn into_gpu(self) -> Option<GpuMesh> {
        self.gpu
    }

    /// The GPU mesh and edge set.
    pub fn into_gpu_parts(self) -> (Option<GpuMesh>, Option<GpuEdges>) {
        (self.gpu, self.gpu_edges)
    }
}

/// Uploads display meshes. Runs on job threads (the tessellation job uploads its result).
pub trait MeshUploader: Send + Sync + 'static {
    /// Uploads `mesh`.
    ///
    /// # Errors
    /// The S10 upload errors (`InvalidData`, `TooLarge`, `Cancelled`).
    fn upload(&self, mesh: &DisplayMesh, ctx: &JobCtx) -> Result<UploadedMesh, RenderError>;

    /// Uploads a body's edges next to its uploaded mesh (additive, UI-22; mesh bodies since
    /// MESH-31). The default only records how many polylines there are.
    ///
    /// # Errors
    /// As [`MeshUploader::upload`].
    fn upload_edges(
        &self,
        mesh: UploadedMesh,
        edges: &EdgeData,
        ctx: &JobCtx,
    ) -> Result<UploadedMesh, RenderError> {
        ctx.checkpoint()?;
        Ok(mesh.with_edges(None, polyline_count(edges)))
    }

    /// Uploads one scalar per vertex of a display mesh (additive, MESH-11: analysis overlays
    /// such as the wall thickness). Job threads. The default only records the length.
    ///
    /// # Errors
    /// As [`MeshUploader::upload`].
    fn upload_field(&self, values: &[f32], ctx: &JobCtx) -> Result<UploadedField, RenderError> {
        ctx.checkpoint()?;
        let len = u32::try_from(values.len())
            .map_err(|_| RenderError::InvalidData("too many field values".into()))?;
        Ok(UploadedField::cpu(len))
    }

    /// The device the uploads go to, for compute that feeds them (additive, MESH-11: the GPU
    /// wall thickness runs on the renderer's device). `None` without a GPU.
    fn gpu(&self) -> Option<Arc<Gpu>> {
        None
    }

    /// Uploads an RGBA8 sRGB image for overlay image planes (additive, S12 IO-10). Job threads.
    /// The default only records the size.
    ///
    /// # Errors
    /// [`RenderError::InvalidData`] for an empty image or a pixel buffer of the wrong length;
    /// the GPU upload's errors.
    fn upload_image(&self, img: &RgbaImage) -> Result<UploadedImage, RenderError> {
        let [w, h] = img.size;
        if w == 0 || h == 0 || img.pixels.len() as u64 != 4 * u64::from(w) * u64::from(h) {
            return Err(RenderError::InvalidData("bad image size".into()));
        }
        Ok(UploadedImage::cpu(img.size))
    }
}

fn polyline_count(edges: &EdgeData) -> u32 {
    u32::try_from(edges.polylines.len()).unwrap_or(u32::MAX)
}

/// One drawn instance of a display mesh: one per (occurrence path, body).
#[derive(Clone, Debug, PartialEq)]
pub struct InstanceDesc {
    /// The pick id (S10 `PickId`, written to the id buffer by RND-04).
    pub key: RenderEntityKey,
    /// The mesh drawn.
    pub mesh: MeshSlot,
    /// World transform.
    pub transform: Transform,
    /// Drawn at all (body and occurrence visibility).
    pub visible: bool,
    /// Scene layer (`Model`, or `Preview` for preview bodies).
    pub layer: Layer,
    /// Colour and PBR parameters (opacity is `base_color[3]`; `cap_color` for sections).
    pub material: Material,
    /// Clipped by the view's section planes (RND-06 `Instance::sectioned`; additive, INS-09).
    pub sectioned: bool,
    /// RND-08 shading (`Instance::shading`; additive, AM-12). Changing it rewrites the instance
    /// only, never the geometry.
    pub shading: amg_render::Shading,
    /// The scalar field of a `Shading::Field` (additive, MESH-11): the backend puts its key in
    /// the binding's `scalar`. `None` keeps the binding as it is.
    pub field: Option<FieldSlot>,
}

/// Highlight layers (S10 R-S10-5).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum HighlightLayer {
    /// Under the cursor.
    Hover,
    /// Selected.
    Selected,
    /// Failing features' bodies.
    Error,
    /// Preview emphasis.
    Preview,
}

impl HighlightLayer {
    /// Every layer.
    pub const ALL: [HighlightLayer; 4] = [
        HighlightLayer::Hover,
        HighlightLayer::Selected,
        HighlightLayer::Error,
        HighlightLayer::Preview,
    ];

    pub(crate) fn index(self) -> usize {
        self as usize
    }
}

/// Render-side sub-entity kinds (S10 `SubKind`; replaced by a re-export when RND-04 lands).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum RenderSubKind {
    /// A face: the triangle index of a mesh, the face index of a B-rep.
    Face,
    /// An edge polyline (`Polyline::id`).
    Edge,
    /// A vertex (`PointData::ids`).
    Vertex,
    /// An overlay handle.
    Handle,
}

/// Half-open sub-id range (S10 `Range32`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct Range32 {
    /// First sub-id.
    pub start: u32,
    /// One past the last.
    pub end: u32,
}

/// One highlighted thing (S10 `HighlightItem`): a whole pick owner or a sub-id range.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct HighlightItem {
    /// The pick owner.
    pub key: RenderEntityKey,
    /// `None`: the whole owner.
    pub sub: Option<(RenderSubKind, Range32)>,
}

/// A change to the render scene, produced on the UI thread and applied in order.
#[derive(Debug)]
pub enum SceneOp {
    /// Adds a finished upload.
    InsertMesh {
        /// Its slot.
        slot: MeshSlot,
        /// The upload.
        mesh: UploadedMesh,
    },
    /// Removes a mesh (instances were repointed or removed before).
    RemoveMesh(MeshSlot),
    /// Adds the instance, or replaces its description (no geometry upload).
    SetInstance {
        /// Its slot.
        slot: InstanceSlot,
        /// What to draw.
        desc: InstanceDesc,
    },
    /// Removes an instance.
    RemoveInstance(InstanceSlot),
    /// Replaces a highlight layer.
    Highlight {
        /// The layer.
        layer: HighlightLayer,
        /// Its items.
        items: Vec<HighlightItem>,
    },
    /// Sets a highlight layer's colour (theme tokens, linear RGBA).
    HighlightColor {
        /// The layer.
        layer: HighlightLayer,
        /// Linear RGBA.
        rgba: [f32; 4],
    },
    /// Adds a finished field upload (additive, MESH-11).
    InsertField {
        /// Its slot.
        slot: FieldSlot,
        /// The upload.
        field: UploadedField,
    },
    /// Removes a field (instances were repointed before; additive, MESH-11).
    RemoveField(FieldSlot),
    /// Adds a finished image upload (additive, S12 IO-10).
    InsertImage {
        /// Its slot.
        slot: ImageSlot,
        /// The upload.
        image: UploadedImage,
    },
    /// Removes an image (additive, S12 IO-10).
    RemoveImage(ImageSlot),
    /// Sets or clears the producer of the view's S10 external layer (additive, S08 IMP-05).
    SetExternalSource(Option<ExternalSource>),
}

/// A producer of the S10 external layer, as carried by [`SceneOp::SetExternalSource`].
#[derive(Clone)]
pub struct ExternalSource(pub Arc<dyn amg_render::ExternalLayerSource>);

impl std::fmt::Debug for ExternalSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ExternalSource")
    }
}

/// Applies scene ops; owned by the [`SceneAdapter`](super::SceneAdapter). UI thread only.
pub trait SceneBackend: 'static {
    /// The uploader handed to tessellation jobs.
    fn uploader(&self) -> Arc<dyn MeshUploader>;
    /// Applies `ops` in order. Cheap: no geometry work.
    fn apply(&mut self, ops: Vec<SceneOp>);
    /// For tests that inspect a concrete backend.
    fn as_any(&self) -> &dyn Any;
    /// The `RenderScene` key of an inserted image, for overlay image planes (additive, S12
    /// IO-10). `None` without a GPU.
    fn image_key(&self, _slot: ImageSlot) -> Option<ImageKey> {
        None
    }
}

// ---- CPU backend --------------------------------------------------------------------------

#[derive(Debug, Default)]
struct CountingUploader {
    uploads: AtomicU64,
}

impl MeshUploader for CountingUploader {
    fn upload(&self, mesh: &DisplayMesh, ctx: &JobCtx) -> Result<UploadedMesh, RenderError> {
        ctx.checkpoint()?;
        self.uploads.fetch_add(1, Ordering::Relaxed);
        Ok(UploadedMesh::cpu(mesh.triangle_count()))
    }
}

/// A recording scene without a GPU: what `RenderScene` would hold (meshes by triangle count,
/// instances, highlights) plus an upload counter.
#[derive(Debug, Default)]
pub struct CpuSceneBackend {
    uploader: Arc<CountingUploader>,
    meshes: BTreeMap<MeshSlot, u32>,
    edges: BTreeMap<MeshSlot, u32>,
    instances: BTreeMap<InstanceSlot, InstanceDesc>,
    highlights: [Vec<HighlightItem>; 4],
    colors: [[f32; 4]; 4],
    ops: u64,
    fields: BTreeMap<FieldSlot, u32>,
    images: BTreeMap<ImageSlot, [u32; 2]>,
    /// An external layer producer is set (IMP-05).
    external_source: bool,
}

impl CpuSceneBackend {
    /// Whether an external layer producer is set (additive, IMP-05).
    pub fn has_external_source(&self) -> bool {
        self.external_source
    }

    /// An empty scene.
    pub fn new() -> CpuSceneBackend {
        CpuSceneBackend::default()
    }

    /// Uploads so far.
    pub fn uploads(&self) -> u64 {
        self.uploader.uploads.load(Ordering::Relaxed)
    }

    /// Live meshes.
    pub fn mesh_count(&self) -> usize {
        self.meshes.len()
    }

    /// Triangle count of a live mesh.
    pub fn mesh_triangles(&self, slot: MeshSlot) -> Option<u32> {
        self.meshes.get(&slot).copied()
    }

    /// Edge polyline count of a live mesh that has edges.
    pub fn mesh_edges(&self, slot: MeshSlot) -> Option<u32> {
        self.edges.get(&slot).copied()
    }

    /// Live instances, in slot order.
    pub fn instances(&self) -> impl Iterator<Item = (InstanceSlot, &InstanceDesc)> + '_ {
        self.instances.iter().map(|(k, v)| (*k, v))
    }

    /// Number of live instances.
    pub fn instance_count(&self) -> usize {
        self.instances.len()
    }

    /// A highlight layer as last set.
    pub fn highlight(&self, layer: HighlightLayer) -> &[HighlightItem] {
        &self.highlights[layer.index()]
    }

    /// A highlight layer's colour.
    pub fn highlight_color(&self, layer: HighlightLayer) -> [f32; 4] {
        self.colors[layer.index()]
    }

    /// Ops applied so far.
    pub fn ops_applied(&self) -> u64 {
        self.ops
    }

    /// Value count of a live field (additive, MESH-11).
    pub fn field_len(&self, slot: FieldSlot) -> Option<u32> {
        self.fields.get(&slot).copied()
    }

    /// Number of live fields (additive, MESH-11).
    pub fn field_count(&self) -> usize {
        self.fields.len()
    }

    /// Size of a live image (additive, S12 IO-10).
    pub fn image_size(&self, slot: ImageSlot) -> Option<[u32; 2]> {
        self.images.get(&slot).copied()
    }

    /// Number of live images (additive, S12 IO-10).
    pub fn image_count(&self) -> usize {
        self.images.len()
    }
}

impl SceneBackend for CpuSceneBackend {
    fn uploader(&self) -> Arc<dyn MeshUploader> {
        Arc::clone(&self.uploader) as Arc<dyn MeshUploader>
    }

    fn apply(&mut self, ops: Vec<SceneOp>) {
        for op in ops {
            self.ops += 1;
            match op {
                SceneOp::InsertMesh { slot, mesh } => {
                    self.meshes.insert(slot, mesh.triangles());
                    if mesh.edge_polylines() > 0 {
                        self.edges.insert(slot, mesh.edge_polylines());
                    }
                }
                SceneOp::RemoveMesh(slot) => {
                    self.meshes.remove(&slot);
                    self.edges.remove(&slot);
                }
                SceneOp::SetInstance { slot, desc } => {
                    debug_assert!(
                        self.meshes.contains_key(&desc.mesh),
                        "instance points at a missing mesh"
                    );
                    self.instances.insert(slot, desc);
                }
                SceneOp::RemoveInstance(slot) => {
                    self.instances.remove(&slot);
                }
                SceneOp::Highlight { layer, items } => self.highlights[layer.index()] = items,
                SceneOp::HighlightColor { layer, rgba } => self.colors[layer.index()] = rgba,
                SceneOp::InsertField { slot, field } => {
                    self.fields.insert(slot, field.len());
                }
                SceneOp::RemoveField(slot) => {
                    self.fields.remove(&slot);
                }
                SceneOp::InsertImage { slot, image } => {
                    self.images.insert(slot, image.size());
                }
                SceneOp::RemoveImage(slot) => {
                    self.images.remove(&slot);
                }
                SceneOp::SetExternalSource(source) => self.external_source = source.is_some(),
            }
        }
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

// ---- GPU backend (S10 RenderScene) -------------------------------------------------------

struct GpuUploader {
    gpu: Arc<Gpu>,
    uploads: AtomicU64,
}

impl MeshUploader for GpuUploader {
    fn upload(&self, mesh: &DisplayMesh, ctx: &JobCtx) -> Result<UploadedMesh, RenderError> {
        // B-rep face ranges become per-vertex face ids, so GPU picks report the face index.
        // Without ranges (mesh bodies) this is a plain upload.
        let faces: Vec<FaceRange> = mesh
            .face_ranges
            .iter()
            .zip(0u32..)
            .map(|(r, face)| FaceRange {
                first_tri: r.start,
                tri_count: r.end - r.start,
                face,
            })
            .collect();
        let m = amg_render::upload_mesh_with_faces(&self.gpu, &mesh.data, &faces, ctx)?;
        self.uploads.fetch_add(1, Ordering::Relaxed);
        // Without face ranges this is a mesh body (S10 scene-adapter contract).
        Ok(UploadedMesh::gpu(m).with_triangle_wire(mesh.face_ranges.is_empty()))
    }

    fn upload_edges(
        &self,
        mesh: UploadedMesh,
        edges: &EdgeData,
        ctx: &JobCtx,
    ) -> Result<UploadedMesh, RenderError> {
        let n = polyline_count(edges);
        if n == 0 {
            return Ok(mesh);
        }
        let e = amg_render::upload_edges(&self.gpu, edges, ctx)?;
        Ok(mesh.with_edges(Some(e), n))
    }

    fn upload_field(&self, values: &[f32], ctx: &JobCtx) -> Result<UploadedField, RenderError> {
        let f = amg_render::upload_scalar_values(&self.gpu, values, ctx)?;
        Ok(UploadedField::gpu(f))
    }

    fn upload_image(&self, img: &RgbaImage) -> Result<UploadedImage, RenderError> {
        let i = amg_render::upload_image(&self.gpu, img)?;
        Ok(UploadedImage::gpu(i, img.size))
    }

    fn gpu(&self) -> Option<Arc<Gpu>> {
        Some(Arc::clone(&self.gpu))
    }
}

/// Reaches the `RenderScene` for one batch of ops (egui's renderer lock, or a test mutex).
pub type SceneAccess = Box<dyn FnMut(&mut dyn FnMut(&mut RenderScene))>;

/// A mesh in the `RenderScene`, and whether the wireframe styles draw its triangles
/// ([`UploadedMesh::triangle_wire`]).
type SceneMesh = (MeshKey, bool);

/// Drives S10's [`RenderScene`]: uploads with `upload_mesh` on the job, inserts with
/// `insert_mesh` / `add_instance` on the UI thread. A geometry swap points the instance at
/// the new mesh before the old one is removed (no frame without the body).
///
/// Instances carry their [`RenderEntityKey`] as the pick id, and highlight layers and colours
/// are forwarded to `RenderScene::set_highlight_layer` / `set_highlight_color` (RND-04); the
/// backend also keeps the last ones for queries.
pub struct GpuSceneBackend {
    uploader: Arc<GpuUploader>,
    access: SceneAccess,
    meshes: HashMap<MeshSlot, SceneMesh>,
    edges: HashMap<MeshSlot, EdgesKey>,
    instances: HashMap<InstanceSlot, InstanceKey>,
    highlights: [Vec<HighlightItem>; 4],
    colors: [[f32; 4]; 4],
    fields: HashMap<FieldSlot, FieldKey>,
    images: HashMap<ImageSlot, ImageKey>,
}

impl std::fmt::Debug for GpuSceneBackend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuSceneBackend")
            .field("meshes", &self.meshes.len())
            .field("instances", &self.instances.len())
            .finish_non_exhaustive()
    }
}

impl GpuSceneBackend {
    /// A backend over any way to reach the scene.
    pub fn new(gpu: Arc<Gpu>, access: SceneAccess) -> GpuSceneBackend {
        GpuSceneBackend {
            uploader: Arc::new(GpuUploader {
                gpu,
                uploads: AtomicU64::new(0),
            }),
            access,
            meshes: HashMap::new(),
            edges: HashMap::new(),
            instances: HashMap::new(),
            highlights: Default::default(),
            colors: [[0.0; 4]; 4],
            fields: HashMap::new(),
            images: HashMap::new(),
        }
    }

    /// The scene of the renderer installed in egui (`egui_glue::install`). `None` if no
    /// renderer is installed.
    pub fn egui(rs: egui_wgpu::RenderState) -> Option<GpuSceneBackend> {
        let gpu = amg_render::egui_glue::with_renderer(&rs, |r| Arc::clone(r.gpu()))?;
        Some(GpuSceneBackend::new(
            gpu,
            Box::new(move |f| {
                amg_render::egui_glue::with_renderer(&rs, |r| f(r.scene_mut()));
            }),
        ))
    }

    /// A scene behind a mutex (headless tests, offscreen renders).
    pub fn shared(gpu: Arc<Gpu>, scene: Arc<Mutex<RenderScene>>) -> GpuSceneBackend {
        GpuSceneBackend::new(
            gpu,
            Box::new(move |f| match scene.lock() {
                Ok(mut s) => f(&mut s),
                Err(p) => f(&mut p.into_inner()),
            }),
        )
    }

    /// Uploads so far.
    pub fn uploads(&self) -> u64 {
        self.uploader.uploads.load(Ordering::Relaxed)
    }

    /// The `RenderScene` key of a slot's mesh.
    pub fn mesh_key(&self, slot: MeshSlot) -> Option<MeshKey> {
        self.meshes.get(&slot).map(|(k, _)| *k)
    }

    /// The `RenderScene` key of the edge set of a slot's mesh.
    pub fn edges_key(&self, slot: MeshSlot) -> Option<EdgesKey> {
        self.edges.get(&slot).copied()
    }

    /// The `RenderScene` key of a slot's instance.
    pub fn instance_key(&self, slot: InstanceSlot) -> Option<InstanceKey> {
        self.instances.get(&slot).copied()
    }

    /// The `RenderScene` key of a slot's field (additive, MESH-11).
    pub fn field_key(&self, slot: FieldSlot) -> Option<FieldKey> {
        self.fields.get(&slot).copied()
    }

    /// A highlight layer as last set (also forwarded to the `RenderScene`).
    pub fn highlight(&self, layer: HighlightLayer) -> &[HighlightItem] {
        &self.highlights[layer.index()]
    }

    /// A highlight layer's colour.
    pub fn highlight_color(&self, layer: HighlightLayer) -> [f32; 4] {
        self.colors[layer.index()]
    }
}

impl SceneBackend for GpuSceneBackend {
    fn uploader(&self) -> Arc<dyn MeshUploader> {
        Arc::clone(&self.uploader) as Arc<dyn MeshUploader>
    }

    fn apply(&mut self, ops: Vec<SceneOp>) {
        let mut scene_ops = Vec::with_capacity(ops.len());
        for op in ops {
            match op {
                SceneOp::Highlight { layer, items } => {
                    self.highlights[layer.index()].clone_from(&items);
                    scene_ops.push(SceneOp::Highlight { layer, items });
                }
                SceneOp::HighlightColor { layer, rgba } => {
                    self.colors[layer.index()] = rgba;
                    scene_ops.push(SceneOp::HighlightColor { layer, rgba });
                }
                other => scene_ops.push(other),
            }
        }
        if scene_ops.is_empty() {
            return;
        }
        let meshes = &mut self.meshes;
        let edges = &mut self.edges;
        let instances = &mut self.instances;
        let fields = &mut self.fields;
        let images = &mut self.images;
        let mut pending = Some(scene_ops);
        (self.access)(&mut |scene: &mut RenderScene| {
            let Some(ops) = pending.take() else { return };
            for op in ops {
                match op {
                    SceneOp::InsertImage { slot, image } => {
                        if let Some(i) = image.into_gpu() {
                            images.insert(slot, scene.insert_image(i));
                        }
                    }
                    SceneOp::RemoveImage(slot) => {
                        if let Some(k) = images.remove(&slot) {
                            scene.remove_image(k);
                        }
                    }
                    op => apply_gpu(scene, meshes, edges, instances, fields, op),
                }
            }
        });
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn image_key(&self, slot: ImageSlot) -> Option<ImageKey> {
        self.images.get(&slot).copied()
    }
}

fn apply_gpu(
    scene: &mut RenderScene,
    meshes: &mut HashMap<MeshSlot, SceneMesh>,
    edges: &mut HashMap<MeshSlot, EdgesKey>,
    instances: &mut HashMap<InstanceSlot, InstanceKey>,
    fields: &mut HashMap<FieldSlot, FieldKey>,
    op: SceneOp,
) {
    match op {
        SceneOp::InsertMesh { slot, mesh } => {
            let triangle_wire = mesh.triangle_wire();
            let (m, e) = mesh.into_gpu_parts();
            if let Some(m) = m {
                meshes.insert(slot, (scene.insert_mesh(m), triangle_wire));
            }
            if let Some(e) = e {
                edges.insert(slot, scene.insert_edges(e));
            }
        }
        SceneOp::RemoveMesh(slot) => {
            if let Some((k, _)) = meshes.remove(&slot) {
                scene.remove_mesh(k);
            }
            if let Some(k) = edges.remove(&slot) {
                scene.remove_edges(k);
            }
        }
        SceneOp::SetInstance { slot, desc } => {
            let Some(&(mesh, triangle_wire)) = meshes.get(&desc.mesh) else {
                tracing::warn!(
                    ?slot,
                    "scene: instance points at a mesh that is not uploaded"
                );
                return;
            };
            // The wireframe styles draw the triangle wireframe of mesh bodies (and of
            // anything without an edge set); B-rep bodies draw their edges instead.
            let edge_set = edges.get(&desc.mesh).copied();
            let mesh_wireframe = triangle_wire || edge_set.is_none();
            // A field slot becomes the binding's scene key (MESH-11).
            let mut desc = desc;
            if let (Some(f), amg_render::Shading::Field(b)) = (desc.field, &mut desc.shading) {
                b.scalar = fields.get(&f).copied();
            }
            if let Some(inst) = instances.get(&slot).and_then(|k| scene.instance_mut(*k)) {
                inst.mesh = Some(mesh);
                inst.edges = edge_set;
                inst.mesh_wireframe = mesh_wireframe;
                inst.transform = desc.transform;
                inst.visible = desc.visible;
                inst.layer = desc.layer;
                inst.material = desc.material;
                inst.sectioned = desc.sectioned;
                inst.shading = desc.shading;
                inst.pick = desc.key.pick_id();
                return;
            }
            let key = scene.add_instance(Instance {
                pick: desc.key.pick_id(),
                visible: desc.visible,
                layer: desc.layer,
                material: desc.material,
                sectioned: desc.sectioned,
                shading: desc.shading,
                edges: edge_set,
                mesh_wireframe,
                ..Instance::new(mesh, desc.transform)
            });
            instances.insert(slot, key);
        }
        SceneOp::RemoveInstance(slot) => {
            if let Some(k) = instances.remove(&slot) {
                scene.remove_instance(k);
            }
        }
        SceneOp::Highlight { layer, items } => {
            let items: Vec<amg_render::HighlightItem> = items.iter().map(render_item).collect();
            scene.set_highlight_layer(render_layer(layer), &items);
        }
        SceneOp::HighlightColor { layer, rgba } => {
            scene.set_highlight_color(render_layer(layer), rgba);
        }
        SceneOp::InsertField { slot, field } => {
            if let Some(f) = field.into_gpu() {
                fields.insert(slot, scene.insert_field(f));
            }
        }
        SceneOp::RemoveField(slot) => {
            if let Some(k) = fields.remove(&slot) {
                scene.remove_field(k);
            }
        }
        // Applied by `GpuSceneBackend::apply`, which owns the image keys.
        SceneOp::InsertImage { .. } | SceneOp::RemoveImage(_) => {}
        SceneOp::SetExternalSource(source) => scene.set_external_source(source.map(|s| s.0)),
    }
}

/// S10's layer of a scene-adapter highlight layer.
fn render_layer(layer: HighlightLayer) -> amg_render::HighlightLayer {
    match layer {
        HighlightLayer::Hover => amg_render::HighlightLayer::Hover,
        HighlightLayer::Selected => amg_render::HighlightLayer::Selected,
        HighlightLayer::Error => amg_render::HighlightLayer::Error,
        HighlightLayer::Preview => amg_render::HighlightLayer::Preview,
    }
}

/// S10's item of a scene-adapter highlight item.
fn render_item(item: &HighlightItem) -> amg_render::HighlightItem {
    let kind = |k: RenderSubKind| match k {
        RenderSubKind::Face => amg_render::SubKind::Face,
        RenderSubKind::Edge => amg_render::SubKind::Edge,
        RenderSubKind::Vertex => amg_render::SubKind::Vertex,
        RenderSubKind::Handle => amg_render::SubKind::Handle,
    };
    amg_render::HighlightItem {
        pick: item.key.pick_id(),
        sub: item
            .sub
            .map(|(k, r)| (kind(k), amg_render::Range32::new(r.start, r.end))),
    }
}
