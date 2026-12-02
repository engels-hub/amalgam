//! IMP-05: the ray-march preview of implicit bodies in the viewport (S08 design note §8).
//!
//! [`RayMarchLayer`] is a document layer (`implicit.raymarch`). Each frame it lists the
//! implicit bodies to ray-march and hands them to a [`RayMarchPreview`]:
//! - the implicit bodies of the active tool's preview that differ from the committed ones
//!   (feature dialogs: the ray march is the editing display);
//! - committed implicit bodies that have no display mesh yet, or an empty one, so a body is
//!   visible while its dual-contouring mesh is still being built (lattices take seconds).
//!
//! While the ray march is available ([`raymarch_live`]), the [`ImplicitTessellator`] gives
//! preview-quality bodies an empty mesh, so dialog previews are not also meshed. Without a GPU
//! (CPU scene backend, failed pipelines) nothing changes: meshes are used.
//!
//! [`RayMarchPreview`] never blocks the UI thread: creating the pipelines, sampling the grids
//! (IMP-02 `sample`, GPU when the graph runs there) and uploading them are `amg-jobs` jobs
//! ("Prepare implicit preview", "Implicit preview (coarse)", "Implicit preview (fine)"), shown
//! by the status-bar activity indicator. After an edit the coarse grid (bounds diagonal / 256)
//! is rebuilt first and the fine one (diagonal / 768, brick budget) follows in the background;
//! the last shown volume stays until its replacement is uploaded, and a newer edit cancels the
//! jobs of the older one (latest wins). The UI thread only swaps `Arc`s.
//!
//! The volumes are drawn by a [`PreviewSource`], the scene's S10 `ExternalLayerSource`: the
//! renderer calls it inside each view's encode with that view's camera block, and it records
//! the IMP-05 compute ray march into per-view textures.
//!
//! [`ImplicitTessellator`]: super::ImplicitTessellator

use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use amg_core::Transform;
use amg_doc::{BodyGeom, BodyId, Evaluated};
use amg_implicit::preview::{
    CameraUniform, MarchOptions, PreviewLighting, PreviewTargets, preview_cells, preview_request,
};
use amg_implicit::{
    Backend, GpuEvaluator, GraphHash, ImplicitError, PreviewVolume, RayMarcher, SdfGraph, sample,
};
use amg_jobs::gpu::Gpu;
use amg_jobs::{JobError, JobHandle, JobSystem, Priority, SpawnOptions};
use amg_render::{ExternalFrame, ExternalLayer, ExternalLayerSource, Lighting, PickId, ViewId};

use crate::app::AppCx;
use crate::layer::{DocLayer, LayerOut};

/// The ray march is set up and drawing: preview meshes of implicit bodies are skipped.
static LIVE: AtomicBool = AtomicBool::new(false);

/// Whether the ray-march preview is available (a GPU, pipelines ready). Read by the
/// tessellator, set by [`RayMarchPreview::sync`].
pub fn raymarch_live() -> bool {
    LIVE.load(Ordering::Relaxed)
}

/// Job labels (status bar, job panel).
pub const PREPARE_LABEL: &str = "Prepare implicit preview";
/// Coarse grid job label.
pub const COARSE_LABEL: &str = "Implicit preview (coarse)";
/// Fine grid job label.
pub const FINE_LABEL: &str = "Implicit preview (fine)";

/// An implicit body to ray-march: its graph and one world transform per instance.
#[derive(Clone, Debug)]
pub struct PreviewBody {
    /// The body.
    pub id: BodyId,
    /// Its graph.
    pub graph: Arc<SdfGraph>,
    /// Body → world, one per displayed instance.
    pub instances: Vec<Transform>,
}

/// Which grid a volume was sampled on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Diagonal / 256: rebuilt after every edit.
    Coarse,
    /// Diagonal / 768 (brick budget): built in the background.
    Fine,
}

/// Counters for tests and diagnostics.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PreviewStats {
    /// Coarse volumes shown.
    pub coarse_shown: u64,
    /// Fine volumes shown.
    pub fine_shown: u64,
    /// Jobs superseded by a newer edit (cancelled).
    pub superseded: u64,
    /// Time from the edit reaching [`RayMarchPreview::sync`] to its coarse volume being
    /// taken on the UI thread (the last one).
    pub last_coarse: Option<Duration>,
    /// Time from the edit to its fine volume.
    pub last_fine: Option<Duration>,
    /// Failed sampling or upload jobs.
    pub failed: u64,
}

/// Draws the ray-march volumes into each view's external layer (S10 `ExternalLayerSource`).
pub struct PreviewSource {
    marcher: Arc<RayMarcher>,
    volumes: Mutex<Arc<Vec<PreviewVolume>>>,
    targets: Mutex<HashMap<ViewId, PreviewTargets>>,
    frames: AtomicU64,
}

impl std::fmt::Debug for PreviewSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreviewSource")
            .field("frames", &self.frames.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl PreviewSource {
    /// A source drawing with `marcher` (no volumes yet).
    pub fn new(marcher: Arc<RayMarcher>) -> PreviewSource {
        PreviewSource {
            marcher,
            volumes: Mutex::new(Arc::new(Vec::new())),
            targets: Mutex::new(HashMap::new()),
            frames: AtomicU64::new(0),
        }
    }

    /// Replaces the drawn volumes (UI thread; cheap).
    pub fn set_volumes(&self, volumes: Vec<PreviewVolume>) {
        *self.volumes.lock().unwrap_or_else(PoisonError::into_inner) = Arc::new(volumes);
    }

    /// The drawn volumes.
    pub fn volumes(&self) -> Arc<Vec<PreviewVolume>> {
        Arc::clone(&self.volumes.lock().unwrap_or_else(PoisonError::into_inner))
    }

    /// View frames drawn so far.
    pub fn frames(&self) -> u64 {
        self.frames.load(Ordering::Relaxed)
    }
}

/// The S10 camera block in the layout `amg_implicit` copies (S10 note §14).
pub fn camera_block(u: &amg_render::CameraUniform) -> CameraUniform {
    CameraUniform {
        view_rte: u.view_rte,
        proj: u.proj,
        inv_view_proj_rte: u.inv_view_proj_rte,
        eye_hi: [u.eye_hi[0], u.eye_hi[1], u.eye_hi[2]],
        _p0: 0.0,
        eye_lo: [u.eye_lo[0], u.eye_lo[1], u.eye_lo[2]],
        _p1: 0.0,
        size_px: u.size_px,
        pixel_size_at_1mm: u.pixel_size_at_1mm,
        ortho: u.ortho,
    }
}

fn lighting(l: Lighting) -> PreviewLighting {
    match l {
        Lighting::Studio => PreviewLighting::Studio,
        Lighting::Matcap => PreviewLighting::Matcap,
        Lighting::Flat => PreviewLighting::Flat,
    }
}

impl ExternalLayerSource for PreviewSource {
    fn encode(&self, frame: &mut ExternalFrame<'_>) -> Option<ExternalLayer> {
        let volumes = self.volumes();
        if volumes.is_empty() {
            return None;
        }
        let size = frame.size_px;
        let mut targets = self.targets.lock().unwrap_or_else(PoisonError::into_inner);
        let t = targets
            .entry(frame.view)
            .or_insert_with(|| PreviewTargets::new(frame.gpu, size));
        if t.size_px != size {
            *t = PreviewTargets::new(frame.gpu, size);
        }
        let refs: Vec<&PreviewVolume> = volumes.iter().collect();
        self.marcher.encode_with(
            frame.encoder,
            &camera_block(frame.uniform),
            &refs,
            &t.color_view,
            &t.depth_view,
            size,
            &MarchOptions {
                lighting: lighting(frame.lighting),
                timestamps: None,
            },
        );
        self.frames.fetch_add(1, Ordering::Relaxed);
        Some(ExternalLayer {
            color: t.color_view.clone(),
            depth: t.depth_view.clone(),
            size_px: size,
            pick: PickId(0),
        })
    }
}

/// Pipelines and the evaluator, created on a job.
#[derive(Clone)]
struct Ready {
    source: Arc<PreviewSource>,
    evaluator: Option<Arc<GpuEvaluator>>,
}

enum Setup {
    Idle,
    Pending(JobHandle<Ready, ImplicitError>),
    Ready(Ready),
    Failed,
}

type BuildJob = JobHandle<PreviewVolume, ImplicitError>;

struct Track {
    hash: GraphHash,
    graph: Arc<SdfGraph>,
    instances: Vec<Transform>,
    /// The last volume shown (kept until its replacement is uploaded).
    shown: Option<(Level, GraphHash, PreviewVolume)>,
    job: Option<(Level, BuildJob)>,
    /// When the current graph reached `sync`.
    since: Instant,
}

/// The ray-march preview state of one document: setup, per-body grids and jobs, the source.
pub struct RayMarchPreview {
    setup: Setup,
    tracks: BTreeMap<BodyId, Track>,
    color: [f32; 4],
    stats: PreviewStats,
}

impl std::fmt::Debug for RayMarchPreview {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RayMarchPreview")
            .field("bodies", &self.tracks.len())
            .field("stats", &self.stats)
            .finish_non_exhaustive()
    }
}

impl Default for RayMarchPreview {
    fn default() -> Self {
        RayMarchPreview::new()
    }
}

impl RayMarchPreview {
    /// Nothing set up yet.
    pub fn new() -> RayMarchPreview {
        let mut color = amg_render::Material::default().base_color;
        color[3] = 1.0;
        RayMarchPreview {
            setup: Setup::Idle,
            tracks: BTreeMap::new(),
            color,
            stats: PreviewStats::default(),
        }
    }

    /// Counters.
    pub fn stats(&self) -> PreviewStats {
        self.stats
    }

    /// The source once the pipelines exist.
    pub fn source(&self) -> Option<&Arc<PreviewSource>> {
        match &self.setup {
            Setup::Ready(r) => Some(&r.source),
            _ => None,
        }
    }

    /// Whether any grid job is still running.
    pub fn busy(&self) -> bool {
        matches!(self.setup, Setup::Pending(_)) || self.tracks.values().any(|t| t.job.is_some())
    }

    /// The level shown for `body`, if any.
    pub fn shown_level(&self, body: BodyId) -> Option<Level> {
        self.tracks
            .get(&body)
            .and_then(|t| t.shown.as_ref().map(|s| s.0))
    }

    /// Brings the preview to `bodies` (UI thread, cheap): starts, polls and cancels jobs on
    /// `jobs`, and returns the external layer producer to put in the scene (`None`: nothing to
    /// draw, or no GPU / pipelines yet, in which case meshes are used).
    pub fn sync(
        &mut self,
        bodies: &[PreviewBody],
        gpu: Option<Arc<Gpu>>,
        jobs: &JobSystem,
    ) -> Option<Arc<dyn ExternalLayerSource>> {
        let Some(gpu) = gpu else {
            LIVE.store(false, Ordering::Relaxed);
            return None;
        };
        let ready = self.poll_setup(&gpu, jobs)?;
        LIVE.store(true, Ordering::Relaxed);
        // Bodies that are gone.
        let wanted: BTreeMap<BodyId, &PreviewBody> = bodies.iter().map(|b| (b.id, b)).collect();
        self.tracks.retain(|id, t| {
            let keep = wanted.contains_key(id);
            if !keep && let Some((_, job)) = t.job.take() {
                job.cancel();
            }
            keep
        });
        let now = Instant::now();
        for (id, b) in &wanted {
            let hash = b.graph.hash();
            let t = self.tracks.entry(*id).or_insert_with(|| Track {
                hash,
                graph: Arc::clone(&b.graph),
                instances: Vec::new(),
                shown: None,
                job: None,
                since: now,
            });
            t.instances.clone_from(&b.instances);
            let changed = t.hash != hash;
            if changed {
                // Latest wins: the older edit's grid is no longer wanted.
                if let Some((_, job)) = t.job.take() {
                    job.cancel();
                    self.stats.superseded += 1;
                }
                t.hash = hash;
                t.graph = Arc::clone(&b.graph);
                t.since = now;
            }
            let needs_coarse = t.shown.as_ref().is_none_or(|s| s.1 != hash);
            if t.job.is_none() && needs_coarse {
                t.job = Some((
                    Level::Coarse,
                    spawn_build(jobs, &gpu, &ready, &t.graph, Level::Coarse, self.color),
                ));
            }
        }
        // Finished jobs.
        for t in self.tracks.values_mut() {
            let Some((level, job)) = t.job.as_mut() else {
                continue;
            };
            let level = *level;
            let Some(res) = job.try_take() else {
                continue;
            };
            t.job = None;
            match res {
                Ok(vol) => {
                    let took = t.since.elapsed();
                    match level {
                        Level::Coarse => {
                            self.stats.coarse_shown += 1;
                            self.stats.last_coarse = Some(took);
                            t.job = Some((
                                Level::Fine,
                                spawn_build(jobs, &gpu, &ready, &t.graph, Level::Fine, self.color),
                            ));
                        }
                        Level::Fine => {
                            self.stats.fine_shown += 1;
                            self.stats.last_fine = Some(took);
                        }
                    }
                    t.shown = Some((level, t.hash, vol));
                }
                Err(JobError::Cancelled) => {}
                Err(e) => {
                    self.stats.failed += 1;
                    tracing::warn!("implicit preview: cannot build the ray-march grid: {e}");
                }
            }
        }
        // The drawn volumes: one per instance of each shown grid.
        let mut volumes = Vec::new();
        for t in self.tracks.values() {
            if let Some((_, _, v)) = &t.shown {
                for xf in &t.instances {
                    let mut v = v.clone();
                    v.set_world_from_volume(*xf);
                    volumes.push(v);
                }
            }
        }
        let any = !volumes.is_empty();
        ready.source.set_volumes(volumes);
        any.then(|| Arc::clone(&ready.source) as Arc<dyn ExternalLayerSource>)
    }

    fn poll_setup(&mut self, gpu: &Arc<Gpu>, jobs: &JobSystem) -> Option<Ready> {
        if matches!(self.setup, Setup::Idle) {
            let g = Arc::clone(gpu);
            let handle = jobs.spawn_fn(PREPARE_LABEL, SpawnOptions::default(), move |ctx| {
                let marcher = Arc::new(RayMarcher::new(&g)?);
                ctx.checkpoint()?;
                // GPU sampling for graphs the interpreter runs; others sample on the CPU.
                let evaluator = match GpuEvaluator::new(&g) {
                    Ok(e) => Some(Arc::new(e)),
                    Err(e) => {
                        tracing::warn!("implicit preview: GPU sampling unavailable: {e}");
                        None
                    }
                };
                Ok::<_, ImplicitError>(Ready {
                    source: Arc::new(PreviewSource::new(marcher)),
                    evaluator,
                })
            });
            self.setup = Setup::Pending(handle);
        }
        if let Setup::Pending(h) = &mut self.setup
            && let Some(res) = h.try_take()
        {
            self.setup = match res {
                Ok(r) => Setup::Ready(r),
                Err(e) => {
                    tracing::warn!("implicit preview: ray march unavailable, meshes are used: {e}");
                    Setup::Failed
                }
            };
        }
        match &self.setup {
            Setup::Ready(r) => Some(r.clone()),
            _ => {
                LIVE.store(false, Ordering::Relaxed);
                None
            }
        }
    }

    /// Waits for the setup job (tests and tools; blocks the calling thread).
    pub fn wait_ready(&mut self, gpu: &Arc<Gpu>, jobs: &JobSystem, timeout: Duration) -> bool {
        let end = Instant::now() + timeout;
        while Instant::now() < end {
            if self.poll_setup(gpu, jobs).is_some() {
                return true;
            }
            if matches!(self.setup, Setup::Failed) {
                return false;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }
}

impl Drop for RayMarchPreview {
    fn drop(&mut self) {
        for t in self.tracks.values_mut() {
            if let Some((_, job)) = t.job.take() {
                job.cancel();
            }
        }
    }
}

/// Samples `graph` on the grid of `level` and uploads it (a job).
fn spawn_build(
    jobs: &JobSystem,
    gpu: &Arc<Gpu>,
    ready: &Ready,
    graph: &Arc<SdfGraph>,
    level: Level,
    color: [f32; 4],
) -> BuildJob {
    let (label, priority) = match level {
        Level::Coarse => (COARSE_LABEL, Priority::Interactive),
        Level::Fine => (FINE_LABEL, Priority::Background),
    };
    let gpu = Arc::clone(gpu);
    let graph = Arc::clone(graph);
    let ready = ready.clone();
    jobs.spawn_fn(
        label,
        SpawnOptions {
            priority,
            hidden: false,
        },
        move |ctx| {
            build_volume(
                &gpu,
                &ready.source.marcher,
                ready.evaluator.as_deref(),
                &graph,
                level,
                color,
                ctx,
            )
        },
    )
}

/// Samples `graph` on the `level` grid of its bounds and uploads it (job threads).
///
/// # Errors
/// Sampling and upload errors; `Cancelled`.
pub fn build_volume(
    gpu: &Gpu,
    marcher: &RayMarcher,
    evaluator: Option<&GpuEvaluator>,
    graph: &SdfGraph,
    level: Level,
    color: [f32; 4],
    ctx: &amg_jobs::JobCtx,
) -> Result<PreviewVolume, ImplicitError> {
    let bounds = graph.bounds();
    let Some(cells) = preview_cells(bounds) else {
        return Err(ImplicitError::InvalidValue {
            field: "bounds",
            msg: "the body has no finite bounds to preview".into(),
        });
    };
    let cell = match level {
        Level::Coarse => cells.coarse,
        Level::Fine => cells.fine,
    };
    let req = preview_request(bounds, cell);
    let bricks = sample(graph, &req, Backend::Auto, evaluator, &ctx.sub(0.0, 0.9))?;
    ctx.checkpoint()?;
    let vol = marcher.upload(gpu, &bricks, Transform::IDENTITY, color)?;
    ctx.progress(1.0);
    Ok(vol)
}

/// The implicit bodies the layer ray-marches this frame (see the module docs).
pub fn wanted_bodies(
    committed: &Evaluated,
    preview: Option<&Evaluated>,
    scene: &crate::scene::SceneAdapter,
) -> Vec<PreviewBody> {
    let mut out = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    if let Some(p) = preview {
        for (id, b) in p.bodies() {
            let BodyGeom::Implicit(g) = &b.geom else {
                continue;
            };
            if committed.body(id).is_some_and(|c| Arc::ptr_eq(c, b)) {
                continue;
            }
            seen.insert(id);
            out.push(PreviewBody {
                id,
                graph: Arc::clone(g),
                instances: p.instances(id).into_iter().map(|i| i.world).collect(),
            });
        }
    }
    for (id, b) in committed.bodies() {
        let BodyGeom::Implicit(g) = &b.geom else {
            continue;
        };
        if seen.contains(&id) {
            continue;
        }
        // Shown by its mesh once that exists and is not empty.
        if scene
            .display_mesh(id)
            .is_some_and(|m| !m.data.indices.is_empty())
        {
            continue;
        }
        out.push(PreviewBody {
            id,
            graph: Arc::clone(g),
            instances: committed
                .instances(id)
                .into_iter()
                .map(|i| i.world)
                .collect(),
        });
    }
    out
}

/// The `implicit.raymarch` document layer (see the module docs).
#[derive(Debug, Default)]
pub struct RayMarchLayer {
    preview: RayMarchPreview,
}

impl RayMarchLayer {
    /// The preview state (tests).
    pub fn preview(&self) -> &RayMarchPreview {
        &self.preview
    }
}

impl DocLayer for RayMarchLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        let committed = Arc::clone(cx.doc_tab().document.evaluated());
        let bodies = wanted_bodies(&committed, out.preview, out.scene);
        if bodies.is_empty() && self.preview.tracks.is_empty() {
            return;
        }
        let gpu = out.scene.uploader().gpu();
        if let Some(source) = self.preview.sync(&bodies, gpu, cx.jobs()) {
            *out.external_source = Some(source);
        }
    }
}
