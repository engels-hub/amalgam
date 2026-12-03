//! Surface analyses on mesh and solid bodies (S05 §6, INS-05; Fusion's Inspect ▸ Draft
//! Analysis, Curvature Map Analysis and Accessibility Analysis).
//!
//! - **Model.** An analysis ([`FieldAnalysis`]) is view state of the document: transient for the
//!   session (not saved, no undo), listed in the browser "Analysis" folder with an eye while it
//!   exists (rename, edit, delete). Each one covers picked bodies, or every mesh and solid body
//!   when none is picked. When several visible analyses cover a body, the newest one shows.
//! - **[`FieldLayer`]** (a document layer) owns the list, the dialog's preview (which replaces
//!   the analysis it edits), the computations and what goes to the scene:
//!   - *Draft* is drawn live by the RND-08 draft shader (`Analysis::Draft`: pull direction,
//!     gradient range, required angle; exact per pixel, flat faces stay flat) through the
//!     per-body shading of the scene ([`LayerOut::body_shadings`]); a job computes the CPU draft
//!     field ([`fields::draft_field`]) for the class statistics of the legend.
//!   - *Curvature* and *Accessibility* are per-vertex RND-08 scalar fields
//!     ([`LayerOut::body_fields`]): a cancellable job per body computes the field
//!     ([`fields::curvatures`] on meshes, [`fields::curvatures_from_normals`] on the exact
//!     normals of a solid's display tessellation; [`fields::accessibility_with_normals`]), a
//!     second job uploads the values. Curvature runs Rainbow over the 2–98 % quantiles (or a
//!     typed range), NaN (boundaries) grey; accessibility is green / red.
//!   - Solids are analysed on their display tessellation (the scene's display mesh, whose
//!     vertices the field must match); its faces are separate patches with exact normals.
//!     Occurrences share the field of their body, computed for the first occurrence's
//!     placement (draft is exact for every occurrence: the shader works in world space).
//! - **Busy feedback.** Every computation and upload is an `amg-jobs` job with progress and
//!   cancel; the dialog and the [`LEGEND_PANEL`] show a spinner, the progress and a Cancel
//!   button while any runs.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Dir3, Transform, Vec3};
use amg_doc::{BodyGeom, BodyId};
use amg_features::inspect::InspectError;
use amg_features::inspect::fields::{self, CurvatureKind, Curvatures, DEFAULT_DRAFT, DraftStats};
use amg_jobs::{JobCtx, JobError, JobHandle, SpawnOptions};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use amg_render::{Analysis, ColorMap, FieldBinding, OutOfRange, RenderError, Shading};

use crate::app::{AppCx, CmdEnv};
use crate::browser::NodeKey;
use crate::command::{CmdId, Enablement};
use crate::layer::{DocLayer, DocLayerDef, LayerOut};
use crate::module::{IconId, PanelId};
use crate::panel::{DockSlot, Panel, PanelDef};
use crate::scene::tess::DisplayMesh;
use crate::scene::{BodyField, BodyFields, BodyShadings, FieldUpload, SceneAdapter};

/// Starts the Draft Analysis tool.
pub const DRAFT_CMD: CmdId = CmdId("inspect.draft_analysis");
/// Starts the Curvature Map Analysis tool.
pub const CURVATURE_CMD: CmdId = CmdId("inspect.curvature_analysis");
/// Starts the Accessibility Analysis tool.
pub const ACCESSIBILITY_CMD: CmdId = CmdId("inspect.accessibility_analysis");
/// The Analysis Legend panel.
pub const LEGEND_PANEL: PanelId = PanelId("inspect.analysis_legend");
/// Id of the document layer.
pub const FIELDS_LAYER: &str = "inspect.fields";
/// Label of the computation job (jobs panel).
pub const FIELD_JOB: &str = "Surface analysis";
/// Label of the upload job.
pub const FIELD_UPLOAD_JOB: &str = "Surface analysis upload";
/// Prefix of an analysis row's key in the browser (`inspect.field/<id>`).
const ROW_PREFIX: &str = "inspect.field/";
/// Accessible vertices (linear RGBA).
pub const ACCESSIBLE_COLOR: [f32; 4] = [0.08, 0.6, 0.15, 1.0];
/// Inaccessible vertices (linear RGBA).
pub const INACCESSIBLE_COLOR: [f32; 4] = [0.8, 0.06, 0.04, 1.0];
/// Colormap of the curvature map.
pub const CURVATURE_MAP: ColorMap = ColorMap::Rainbow;
/// Quantiles of the automatic curvature range.
pub const AUTO_QUANTILES: (f64, f64) = (0.02, 0.98);
/// Bands of a banded curvature map.
pub const CURVATURE_BANDS: u32 = 10;
/// Default end of the draft gradient (10°).
pub const DEFAULT_DRAFT_RANGE: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Layer updates without a dialog frame after which the preview is dropped.
const PREVIEW_GRACE: u32 = 3;

/// What an analysis shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum AnalysisKind {
    /// Draft angle against a pull direction, with the ±θ classes.
    Draft,
    /// Discrete curvature (mean, Gaussian, principal).
    Curvature,
    /// Accessibility from a direction.
    Accessibility,
}

impl AnalysisKind {
    /// Every kind, in menu order.
    pub const ALL: [AnalysisKind; 3] = [
        AnalysisKind::Draft,
        AnalysisKind::Curvature,
        AnalysisKind::Accessibility,
    ];

    /// The dialog title.
    pub fn title(self) -> &'static str {
        match self {
            AnalysisKind::Draft => "Draft Analysis",
            AnalysisKind::Curvature => "Curvature Map Analysis",
            AnalysisKind::Accessibility => "Accessibility Analysis",
        }
    }

    /// Base of the default names ("Draft 1").
    pub fn short(self) -> &'static str {
        match self {
            AnalysisKind::Draft => "Draft",
            AnalysisKind::Curvature => "Curvature Map",
            AnalysisKind::Accessibility => "Accessibility",
        }
    }

    /// The command that creates one.
    pub fn cmd(self) -> CmdId {
        match self {
            AnalysisKind::Draft => DRAFT_CMD,
            AnalysisKind::Curvature => CURVATURE_CMD,
            AnalysisKind::Accessibility => ACCESSIBILITY_CMD,
        }
    }

    /// Its pictogram (browser rows, commands).
    pub fn icon(self) -> IconId {
        match self {
            AnalysisKind::Draft => crate::icons::cmd::INSPECT_DRAFT,
            AnalysisKind::Curvature => crate::icons::cmd::INSPECT_CURVATURE,
            AnalysisKind::Accessibility => crate::icons::cmd::INSPECT_ACCESSIBILITY,
        }
    }
}

/// A world axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum Axis {
    /// X.
    X,
    /// Y.
    Y,
    /// Z (the default: the usual pull and build direction).
    #[default]
    Z,
}

/// The direction of a draft (pull) or accessibility analysis, before the flip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Direction {
    /// A world axis, positive.
    Axis(Axis),
    /// Any direction (e.g. towards the viewer when it was set).
    Custom(Dir3),
}

impl Default for Direction {
    fn default() -> Self {
        Direction::Axis(Axis::Z)
    }
}

/// One analysis (view state).
#[derive(Clone, Debug, PartialEq)]
pub struct FieldAnalysis {
    /// Browser name.
    pub name: String,
    /// Shown in the view.
    pub visible: bool,
    /// What it shows.
    pub kind: AnalysisKind,
    /// The bodies it covers; empty: every mesh and solid body.
    pub bodies: Vec<BodyId>,
    /// Pull (draft) or line-of-sight (accessibility) direction.
    pub direction: Direction,
    /// Reverses [`Self::direction`].
    pub flip: bool,
    /// Required draft θ, radians (|β| < θ is insufficient).
    pub draft_angle: f64,
    /// Draft at the ends of the gradient, radians.
    pub draft_range: f64,
    /// Which curvature.
    pub curvature: CurvatureKind,
    /// Colour range of the curvature map; `None`: automatic (2–98 % quantiles).
    pub range: Option<(f64, f64)>,
    /// Discrete colour bands instead of a gradient (curvature).
    pub banded: bool,
}

impl FieldAnalysis {
    /// An analysis of `kind` named `name` with the defaults (+Z, θ = 1°, gradient ±10°, mean
    /// curvature, automatic range).
    pub fn new(kind: AnalysisKind, name: impl Into<String>) -> FieldAnalysis {
        FieldAnalysis {
            name: name.into(),
            visible: true,
            kind,
            bodies: Vec::new(),
            direction: Direction::default(),
            flip: false,
            draft_angle: DEFAULT_DRAFT,
            draft_range: DEFAULT_DRAFT_RANGE,
            curvature: CurvatureKind::Mean,
            range: None,
            banded: false,
        }
    }

    /// The world direction after the flip.
    pub fn dir(&self) -> Dir3 {
        let d = match self.direction {
            Direction::Axis(Axis::X) => Dir3::X,
            Direction::Axis(Axis::Y) => Dir3::Y,
            Direction::Axis(Axis::Z) => Dir3::Z,
            Direction::Custom(d) => d,
        };
        if self.flip { -d } else { d }
    }

    /// The RND-08 shading of a draft analysis.
    pub fn draft_shading(&self) -> Shading {
        let required = self.draft_angle.max(0.0);
        Shading::Analysis(Analysis::Draft {
            pull: self.dir(),
            max_angle: self.draft_range.max(required).max(1e-6),
            required,
        })
    }
}

/// The browser row key of analysis `id`.
pub fn row_key(id: u32) -> NodeKey {
    NodeKey::owned(format!("{ROW_PREFIX}{id}"))
}

/// The analysis id of a browser row.
pub fn id_of_row(node: &NodeKey) -> Option<u32> {
    node.as_str().strip_prefix(ROW_PREFIX)?.parse().ok()
}

/// The analyses are enabled while the design has a mesh body or a solid with B-rep geometry.
pub(crate) fn enabled(env: &CmdEnv<'_>) -> Enablement {
    let any = env.evaluated.bodies().any(|(_, b)| analysable(&b.geom));
    if any {
        Enablement::Enabled
    } else {
        Enablement::disabled("needs a mesh or solid body")
    }
}

fn analysable(g: &BodyGeom) -> bool {
    match g {
        BodyGeom::Mesh(_) => true,
        BodyGeom::Solid(s) => s.brep().is_some(),
        _ => false,
    }
}

// ---- computation -------------------------------------------------------------------------------

/// The geometry a field is computed on.
#[derive(Clone, Debug)]
enum Geo {
    /// A mesh body (its display mesh has the same vertices).
    Mesh(Arc<IndexedMesh>),
    /// A solid's display tessellation (split vertices per face, exact normals).
    Display(Arc<DisplayMesh>),
}

impl Geo {
    fn id(&self) -> usize {
        match self {
            Geo::Mesh(m) => Arc::as_ptr(m) as usize,
            Geo::Display(d) => Arc::as_ptr(d) as usize,
        }
    }
}

fn bits3(v: Vec3) -> [u64; 3] {
    v.to_array().map(f64::to_bits)
}

fn bits_t(t: &Transform) -> [u64; 12] {
    t.to_cols_array().map(f64::to_bits)
}

/// What a computation produces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Quantity {
    /// Draft field for the pull and placement.
    Draft([u64; 3], [u64; 12]),
    /// Mean and Gaussian curvature.
    Curvature,
    /// Accessibility from the direction at the placement.
    Access([u64; 3], [u64; 12]),
}

/// Body, geometry identity, quantity.
type Key = (BodyId, usize, Quantity);

/// The values of one finished computation.
#[derive(Debug)]
pub struct FieldValues {
    data: FieldData,
    /// Automatic colour ranges of the four curvature kinds ([`CurvatureKind::ALL`] order).
    auto: [Option<(f64, f64)>; 4],
    /// Wall time of the field (without converting the geometry), seconds.
    pub seconds: f64,
    /// Number of vertices.
    pub vertices: usize,
    /// Accessible vertices (accessibility).
    pub accessible: usize,
}

#[derive(Debug)]
enum FieldData {
    Draft(Vec<f64>),
    Curvature(Curvatures),
    Access(Vec<f64>),
}

impl FieldValues {
    /// The values to upload for `kind` (curvature) or the 0/1 field (accessibility).
    fn upload_values(&self, kind: CurvatureKind) -> Arc<[f32]> {
        match &self.data {
            FieldData::Curvature(c) => c.values(kind).iter().map(|&v| v as f32).collect(),
            FieldData::Access(v) | FieldData::Draft(v) => v.iter().map(|&x| x as f32).collect(),
        }
    }

    fn kind_index(kind: CurvatureKind) -> usize {
        CurvatureKind::ALL
            .iter()
            .position(|k| *k == kind)
            .unwrap_or(0)
    }
}

/// Converts a display mesh to an f64 mesh (positions rebased back to world-of-body space) and
/// its normals, if it has one per vertex.
fn display_to_mesh(d: &DisplayMesh) -> Result<(Arc<IndexedMesh>, Option<Vec<Vec3>>), InspectError> {
    let o = d.data.origin;
    let positions: Vec<_> = d
        .data
        .positions
        .iter()
        .map(|p| o + Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])))
        .collect();
    let tris = d
        .data
        .indices
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    let normals = (d.data.normals.len() == positions.len()).then(|| {
        d.data
            .normals
            .iter()
            .map(|n| Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])))
            .collect()
    });
    Ok((Arc::new(IndexedMesh::new(positions, tris)?), normals))
}

/// The computation job.
fn compute(
    geo: &Geo,
    q: Quantity,
    dir: Dir3,
    world: Transform,
    ctx: &JobCtx,
) -> Result<Arc<FieldValues>, InspectError> {
    ctx.progress_msg(0.0, "Preparing the mesh");
    let (mesh, normals) = match geo {
        Geo::Mesh(m) => (Arc::clone(m), None),
        Geo::Display(d) => display_to_mesh(d)?,
    };
    ctx.checkpoint()?;
    let t0 = Instant::now();
    let data = match q {
        Quantity::Draft(..) => {
            ctx.progress_msg(0.05, "Draft angles");
            FieldData::Draft(match &normals {
                Some(n) => fields::draft_from_normals(n, &world, dir),
                None => fields::draft_field(&mesh, &world, dir, &ctx.sub(0.05, 1.0))?,
            })
        }
        Quantity::Curvature => {
            ctx.progress_msg(0.05, "Curvature");
            let sub = ctx.sub(0.05, 0.9);
            FieldData::Curvature(match &normals {
                Some(n) => fields::curvatures_from_normals(&mesh, n, &sub)?,
                None => fields::curvatures(&mesh, &sub)?,
            })
        }
        Quantity::Access(..) => {
            ctx.progress_msg(0.05, "Building the spatial index");
            let s =
                MeshSpatial::build(Arc::clone(&mesh), &BvhOpts::default(), &ctx.sub(0.05, 0.3))?;
            ctx.progress_msg(0.3, "Casting rays");
            FieldData::Access(fields::accessibility_with_normals(
                &s,
                normals.as_deref(),
                &world,
                dir,
                &ctx.sub(0.3, 1.0),
            )?)
        }
    };
    let seconds = t0.elapsed().as_secs_f64();
    let mut auto = [None; 4];
    if let FieldData::Curvature(c) = &data {
        ctx.progress_msg(0.9, "Colour range");
        for (i, k) in CurvatureKind::ALL.into_iter().enumerate() {
            ctx.checkpoint()?;
            auto[i] = fields::quantile_range(&c.values(k), AUTO_QUANTILES.0, AUTO_QUANTILES.1);
        }
    }
    let accessible = match &data {
        FieldData::Access(x) => x.iter().filter(|&&v| v > 0.5).count(),
        _ => 0,
    };
    Ok(Arc::new(FieldValues {
        data,
        auto,
        seconds,
        vertices: mesh.positions.len(),
        accessible,
    }))
}

type ComputeJob = JobHandle<Arc<FieldValues>, InspectError>;
type UploadJob = JobHandle<Arc<FieldUpload>, RenderError>;

/// A computation slot.
#[derive(Default)]
struct Slot {
    job: Option<ComputeJob>,
    values: Option<Arc<FieldValues>>,
    error: Option<String>,
    /// Draft class counts for a required angle (bits), so the legend does not recount every
    /// vertex every frame.
    stats: std::cell::Cell<Option<(u64, DraftStats)>>,
}

/// An upload slot, per computation and curvature kind.
#[derive(Default)]
struct UploadSlot {
    job: Option<UploadJob>,
    done: Option<Arc<FieldUpload>>,
}

/// One body an analysis applies to this frame.
#[derive(Clone, Debug)]
struct Applied {
    body: BodyId,
    /// Index into the frame's analysis list.
    analysis: usize,
    key: Option<Key>,
}

/// The legend and state of one shown analysis (dialog and [`LEGEND_PANEL`]).
#[derive(Clone, Debug, PartialEq)]
pub struct LegendInfo {
    /// Its id; `None` for the dialog's preview of a new analysis.
    pub id: Option<u32>,
    /// Its name.
    pub name: String,
    /// What it shows.
    pub kind: AnalysisKind,
    /// The analysis.
    pub analysis: FieldAnalysis,
    /// Bodies it shows on.
    pub bodies: usize,
    /// Bodies still being computed (or tessellated).
    pub computing: usize,
    /// Mean progress of the running jobs.
    pub progress: Option<f32>,
    /// The first error.
    pub error: Option<String>,
    /// Draft: class counts over the finished bodies.
    pub draft: Option<DraftStats>,
    /// Curvature: the colour range in force.
    pub range: Option<(f64, f64)>,
    /// Accessibility: accessible and total vertices of the finished bodies.
    pub access: Option<(usize, usize)>,
    /// Vertices of the finished bodies.
    pub vertices: usize,
    /// Wall time of the slowest finished field, seconds.
    pub seconds: f64,
}

impl LegendInfo {
    /// Whether a computation or upload runs for it.
    pub fn busy(&self) -> bool {
        self.computing > 0
    }

    /// The RND-08 binding of its field (curvature, accessibility), with the range in force.
    pub fn binding(&self) -> Option<FieldBinding> {
        match self.kind {
            AnalysisKind::Draft => None,
            AnalysisKind::Curvature => {
                let (lo, hi) = self.range?;
                Some(curvature_binding(&self.analysis, (lo, hi)))
            }
            AnalysisKind::Accessibility => Some(access_binding()),
        }
    }
}

fn curvature_binding(a: &FieldAnalysis, (lo, hi): (f64, f64)) -> FieldBinding {
    let (lo, hi) = if hi > lo {
        (lo, hi)
    } else {
        let w = lo.abs().max(1e-6);
        (lo - w, lo + w)
    };
    FieldBinding {
        map: CURVATURE_MAP,
        bands: a.banded.then_some(CURVATURE_BANDS),
        ..FieldBinding::new(None, (lo as f32, hi as f32))
    }
}

/// 0 → [`INACCESSIBLE_COLOR`], 1 → [`ACCESSIBLE_COLOR`], the boundary half way.
fn access_binding() -> FieldBinding {
    FieldBinding {
        below: OutOfRange::Color(INACCESSIBLE_COLOR),
        above: OutOfRange::Color(ACCESSIBLE_COLOR),
        ..FieldBinding::new(None, (0.5, 0.5))
    }
}

/// The document layer: the analyses, the dialog's preview, the jobs, and the overlays.
pub struct FieldLayer {
    analyses: Vec<(u32, FieldAnalysis)>,
    next_id: u32,
    /// Analyses created per kind (default names).
    created: BTreeMap<AnalysisKind, u32>,
    /// The dialog's draft and the analysis it edits.
    preview: Option<(Option<u32>, FieldAnalysis)>,
    preview_age: u32,
    edit_request: Option<u32>,
    slots: BTreeMap<Key, Slot>,
    /// Keys the user cancelled: not restarted until they change.
    cancelled: BTreeSet<Key>,
    uploads: BTreeMap<(Key, CurvatureKind), UploadSlot>,
    shown_fields: Option<Arc<BodyFields>>,
    shown_shadings: Option<Arc<BodyShadings>>,
    legends: Vec<LegendInfo>,
    jobs_started: u64,
}

impl Default for FieldLayer {
    fn default() -> Self {
        FieldLayer {
            analyses: Vec::new(),
            next_id: 1,
            created: BTreeMap::new(),
            preview: None,
            preview_age: u32::MAX,
            edit_request: None,
            slots: BTreeMap::new(),
            cancelled: BTreeSet::new(),
            uploads: BTreeMap::new(),
            shown_fields: None,
            shown_shadings: None,
            legends: Vec::new(),
            jobs_started: 0,
        }
    }
}

impl std::fmt::Debug for FieldLayer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FieldLayer")
            .field("analyses", &self.analyses.len())
            .field("preview", &self.preview.is_some())
            .field("busy", &self.busy())
            .finish_non_exhaustive()
    }
}

fn create_layer() -> Box<dyn DocLayer> {
    Box::new(FieldLayer::default())
}

impl FieldLayer {
    /// The analyses, in creation order.
    pub fn analyses(&self) -> &[(u32, FieldAnalysis)] {
        &self.analyses
    }

    /// The analysis `id`.
    pub fn get(&self, id: u32) -> Option<&FieldAnalysis> {
        self.analyses.iter().find(|(i, _)| *i == id).map(|(_, a)| a)
    }

    /// The default name of the next analysis of `kind` ("Draft 2").
    pub fn next_name(&self, kind: AnalysisKind) -> String {
        format!(
            "{} {}",
            kind.short(),
            self.created.get(&kind).copied().unwrap_or(0) + 1
        )
    }

    /// Adds `a` (or replaces analysis `edits`) and returns its id; drops the preview.
    pub fn commit(&mut self, edits: Option<u32>, a: FieldAnalysis) -> u32 {
        self.preview = None;
        if let Some(id) = edits
            && let Some(slot) = self.analyses.iter_mut().find(|(i, _)| *i == id)
        {
            slot.1 = a;
            return id;
        }
        let id = self.next_id;
        self.next_id += 1;
        *self.created.entry(a.kind).or_insert(0) += 1;
        self.analyses.push((id, a));
        id
    }

    /// Deletes analysis `id`.
    pub fn delete(&mut self, id: u32) -> bool {
        let n = self.analyses.len();
        self.analyses.retain(|(i, _)| *i != id);
        n != self.analyses.len()
    }

    /// Shows or hides analysis `id`.
    pub fn set_visible(&mut self, id: u32, visible: bool) -> bool {
        match self.analyses.iter_mut().find(|(i, _)| *i == id) {
            Some((_, a)) if a.visible != visible => {
                a.visible = visible;
                true
            }
            _ => false,
        }
    }

    /// Renames analysis `id`.
    pub fn rename(&mut self, id: u32, name: &str) -> bool {
        match self.analyses.iter_mut().find(|(i, _)| *i == id) {
            Some((_, a)) if a.name != name => {
                name.clone_into(&mut a.name);
                true
            }
            _ => false,
        }
    }

    /// The dialog's draft for this frame (replacing analysis `edits` while shown).
    pub fn set_preview(&mut self, edits: Option<u32>, a: FieldAnalysis) {
        // A changed setting retries what the user cancelled.
        if self.preview.as_ref().is_some_and(|(_, p)| *p != a) {
            self.cancelled.clear();
        }
        self.preview = Some((edits, a));
        self.preview_age = 0;
    }

    /// Drops the dialog's draft.
    pub fn clear_preview(&mut self) {
        self.preview = None;
    }

    /// Asks the next analysis tool to edit `id`.
    pub fn request_edit(&mut self, id: u32) {
        self.edit_request = Some(id);
    }

    /// Takes the edit request.
    pub fn take_edit(&mut self) -> Option<u32> {
        self.edit_request.take()
    }

    /// The legends of the shown analyses (and of the preview), as of the last update.
    pub fn legends(&self) -> &[LegendInfo] {
        &self.legends
    }

    /// The preview's legend (as of the last update; the preview stands in for the analysis it
    /// edits).
    pub fn preview_legend(&self) -> Option<&LegendInfo> {
        let edits = self.preview.as_ref()?.0;
        self.legends.iter().rev().find(|l| l.id == edits)
    }

    /// Whether a computation or upload runs.
    pub fn busy(&self) -> bool {
        self.slots.values().any(|s| s.job.is_some())
            || self.uploads.values().any(|u| u.job.is_some())
    }

    /// Jobs started so far (tests).
    pub fn jobs_started(&self) -> u64 {
        self.jobs_started
    }

    /// Mean progress of the running computations.
    pub fn progress(&self) -> Option<f32> {
        let p: Vec<f32> = self
            .slots
            .values()
            .filter_map(|s| s.job.as_ref().map(|j| j.progress().fraction))
            .collect();
        (!p.is_empty()).then(|| p.iter().sum::<f32>() / p.len() as f32)
    }

    /// Stops every running computation; they are not restarted until their inputs change.
    pub fn cancel(&mut self) {
        for (k, s) in &mut self.slots {
            if let Some(j) = s.job.take() {
                j.cancel();
                self.cancelled.insert(*k);
            }
        }
        for u in self.uploads.values_mut() {
            if let Some(j) = u.job.take() {
                j.cancel();
            }
        }
    }

    /// The overlays handed to the scene this frame.
    pub fn shown(&self) -> (Option<&Arc<BodyFields>>, Option<&Arc<BodyShadings>>) {
        (self.shown_fields.as_ref(), self.shown_shadings.as_ref())
    }

    /// The finished values of `body` for the analysis shown on it (tests).
    pub fn values_of(&self, body: BodyId) -> Option<Vec<f64>> {
        let (_, s) = self
            .slots
            .iter()
            .find(|((b, _, _), s)| *b == body && s.values.is_some())?;
        let v = s.values.as_ref()?;
        Some(match &v.data {
            FieldData::Draft(x) | FieldData::Access(x) => x.clone(),
            FieldData::Curvature(c) => c.mean.clone(),
        })
    }

    /// The analyses drawn this frame, newest last: the visible ones, with the preview in place
    /// of the one it edits (or appended).
    fn effective(&self) -> Vec<(Option<u32>, FieldAnalysis)> {
        let mut out: Vec<(Option<u32>, FieldAnalysis)> = Vec::new();
        let edits = self.preview.as_ref().and_then(|p| p.0);
        for (id, a) in &self.analyses {
            if Some(*id) == edits {
                if let Some((_, p)) = &self.preview {
                    out.push((Some(*id), p.clone()));
                }
            } else if a.visible {
                out.push((Some(*id), a.clone()));
            }
        }
        if let Some((None, p)) = &self.preview {
            out.push((None, p.clone()));
        }
        out
    }

    fn collect(&mut self) {
        for s in self.slots.values_mut() {
            if let Some(j) = &mut s.job
                && let Some(r) = j.try_take()
            {
                s.job = None;
                match r {
                    Ok(v) => {
                        s.values = Some(v);
                        s.error = None;
                        s.stats.set(None);
                    }
                    Err(JobError::Cancelled) => {}
                    Err(e) => s.error = Some(e.to_string()),
                }
            }
        }
        for u in self.uploads.values_mut() {
            if let Some(j) = &mut u.job
                && let Some(r) = j.try_take()
            {
                u.job = None;
                if let Ok(up) = r {
                    u.done = Some(up);
                }
            }
        }
    }

    fn sync(&mut self, cx: &mut AppCx<'_>, scene: &SceneAdapter) {
        if self.preview_age > PREVIEW_GRACE {
            self.preview = None;
        }
        self.preview_age = self.preview_age.saturating_add(1);
        self.collect();
        let list = self.effective();
        let ev = Arc::clone(cx.env().evaluated);
        // Which analysis shows on which body (the newest wins), and its key.
        let mut per_body: BTreeMap<BodyId, (usize, Option<(Geo, Transform)>)> = BTreeMap::new();
        for (i, (_, a)) in list.iter().enumerate() {
            let bodies: Vec<BodyId> = if a.bodies.is_empty() {
                ev.bodies()
                    .filter(|(_, b)| analysable(&b.geom))
                    .map(|(id, _)| id)
                    .collect()
            } else {
                a.bodies
                    .iter()
                    .copied()
                    .filter(|b| ev.body(*b).is_some_and(|eb| analysable(&eb.geom)))
                    .collect()
            };
            for b in bodies {
                let Some(eb) = ev.body(b) else {
                    continue;
                };
                let geo = match &eb.geom {
                    BodyGeom::Mesh(m) => Some(Geo::Mesh(Arc::clone(m))),
                    _ => scene.display_mesh(b).map(|d| Geo::Display(Arc::clone(d))),
                };
                let world = ev
                    .instances(b)
                    .first()
                    .map_or(Transform::IDENTITY, |i| i.world);
                per_body.insert(b, (i, geo.map(|g| (g, world))));
            }
        }
        let mut applied: Vec<Applied> = Vec::new();
        let mut wanted: BTreeMap<Key, (Geo, Dir3, Transform)> = BTreeMap::new();
        for (body, (i, geo)) in &per_body {
            let a = &list[*i].1;
            let key = geo.as_ref().map(|(g, world)| {
                let d = a.dir();
                let q = match a.kind {
                    AnalysisKind::Draft => Quantity::Draft(bits3(d.get()), bits_t(world)),
                    AnalysisKind::Curvature => Quantity::Curvature,
                    AnalysisKind::Accessibility => Quantity::Access(bits3(d.get()), bits_t(world)),
                };
                let key = (*body, g.id(), q);
                wanted.insert(key, (g.clone(), d, *world));
                key
            });
            applied.push(Applied {
                body: *body,
                analysis: *i,
                key,
            });
        }
        // Supersede computations nobody shows; start the missing ones.
        self.slots.retain(|k, s| {
            let keep = wanted.contains_key(k);
            if !keep && let Some(j) = s.job.take() {
                j.cancel();
            }
            keep
        });
        self.cancelled.retain(|k| wanted.contains_key(k));
        for (key, (geo, dir, world)) in &wanted {
            let slot = self.slots.entry(*key).or_default();
            if slot.values.is_none()
                && slot.job.is_none()
                && slot.error.is_none()
                && !self.cancelled.contains(key)
            {
                let (geo, q, dir, world) = (geo.clone(), key.2, *dir, *world);
                slot.job = Some(cx.jobs().spawn_fn(
                    FIELD_JOB,
                    SpawnOptions::default(),
                    move |ctx: &JobCtx| compute(&geo, q, dir, world, ctx),
                ));
                self.jobs_started += 1;
            }
        }
        // Shading (draft) and fields (curvature, accessibility).
        let uploader = scene.uploader();
        let ranges = self.ranges(&list, &applied);
        let mut shadings = BodyShadings::new();
        let mut fields_out = BodyFields::new();
        let mut used_uploads: BTreeSet<(Key, CurvatureKind)> = BTreeSet::new();
        for ap in &applied {
            let a = &list[ap.analysis].1;
            match a.kind {
                AnalysisKind::Draft => {
                    shadings.insert(ap.body, a.draft_shading());
                }
                AnalysisKind::Curvature | AnalysisKind::Accessibility => {
                    let Some(key) = ap.key else {
                        continue;
                    };
                    let Some(values) = self.slots.get(&key).and_then(|s| s.values.clone()) else {
                        continue;
                    };
                    let binding = match a.kind {
                        AnalysisKind::Curvature => match ranges[ap.analysis] {
                            Some(r) => curvature_binding(a, r),
                            None => continue,
                        },
                        _ => access_binding(),
                    };
                    let ukey = (key, a.curvature);
                    used_uploads.insert(ukey);
                    let u = self.uploads.entry(ukey).or_default();
                    match &u.done {
                        Some(up) => {
                            fields_out.insert(
                                ap.body,
                                BodyField {
                                    upload: Arc::clone(up),
                                    binding,
                                },
                            );
                        }
                        None if u.job.is_none() => {
                            let vals = values.upload_values(a.curvature);
                            let up = Arc::clone(&uploader);
                            u.job = Some(cx.jobs().spawn_fn(
                                FIELD_UPLOAD_JOB,
                                SpawnOptions::default(),
                                move |ctx: &JobCtx| {
                                    let f = up.upload_field(&vals, ctx)?;
                                    Ok::<_, RenderError>(Arc::new(FieldUpload::new(f)))
                                },
                            ));
                            self.jobs_started += 1;
                        }
                        None => {}
                    }
                }
            }
        }
        // The scene drops a field it no longer shows, so an unused upload cannot come back.
        self.uploads.retain(|k, u| {
            let keep = used_uploads.contains(k);
            if !keep && let Some(j) = u.job.take() {
                j.cancel();
            }
            keep
        });
        let fields_out = (!fields_out.is_empty()).then_some(fields_out);
        if self.shown_fields.as_deref() != fields_out.as_ref() {
            self.shown_fields = fields_out.map(Arc::new);
        }
        let shadings = (!shadings.is_empty()).then_some(shadings);
        if self.shown_shadings.as_deref() != shadings.as_ref() {
            self.shown_shadings = shadings.map(Arc::new);
        }
        self.legends = self.build_legends(&list, &applied, &ranges);
        if self.busy() {
            cx.request_repaint_after(std::time::Duration::from_millis(50));
        }
    }

    /// The colour range in force for each curvature analysis of `list`: the typed one, or the
    /// union of the automatic ranges of its finished bodies.
    fn ranges(
        &self,
        list: &[(Option<u32>, FieldAnalysis)],
        applied: &[Applied],
    ) -> Vec<Option<(f64, f64)>> {
        list.iter()
            .enumerate()
            .map(|(i, (_, a))| {
                if a.kind != AnalysisKind::Curvature {
                    return None;
                }
                if let Some(r) = a.range {
                    return Some(r);
                }
                let k = FieldValues::kind_index(a.curvature);
                applied
                    .iter()
                    .filter(|ap| ap.analysis == i)
                    .filter_map(|ap| self.slots.get(&ap.key?)?.values.as_ref()?.auto[k])
                    .fold(None, |acc: Option<(f64, f64)>, (lo, hi)| match acc {
                        None => Some((lo, hi)),
                        Some((a, b)) => Some((a.min(lo), b.max(hi))),
                    })
            })
            .collect()
    }

    fn build_legends(
        &self,
        list: &[(Option<u32>, FieldAnalysis)],
        applied: &[Applied],
        ranges: &[Option<(f64, f64)>],
    ) -> Vec<LegendInfo> {
        list.iter()
            .enumerate()
            .map(|(i, (id, a))| {
                let mine: Vec<&Applied> = applied.iter().filter(|ap| ap.analysis == i).collect();
                let mut info = LegendInfo {
                    id: *id,
                    name: a.name.clone(),
                    kind: a.kind,
                    analysis: a.clone(),
                    bodies: mine.len(),
                    computing: 0,
                    progress: None,
                    error: None,
                    draft: None,
                    range: ranges.get(i).copied().flatten(),
                    access: None,
                    vertices: 0,
                    seconds: 0.0,
                };
                let mut progress = Vec::new();
                let mut stats = DraftStats::default();
                let (mut acc, mut total) = (0usize, 0usize);
                for ap in &mine {
                    let Some(key) = ap.key else {
                        info.computing += 1;
                        continue;
                    };
                    let Some(slot) = self.slots.get(&key) else {
                        continue;
                    };
                    if let Some(j) = &slot.job {
                        info.computing += 1;
                        progress.push(j.progress().fraction);
                    }
                    if info.error.is_none() {
                        info.error.clone_from(&slot.error);
                    }
                    let uploading = self
                        .uploads
                        .get(&(key, a.curvature))
                        .is_some_and(|u| u.job.is_some());
                    if uploading {
                        info.computing += 1;
                    }
                    let Some(v) = &slot.values else {
                        continue;
                    };
                    info.vertices += v.vertices;
                    info.seconds = info.seconds.max(v.seconds);
                    match &v.data {
                        FieldData::Draft(d) => {
                            let bits = a.draft_angle.to_bits();
                            let s = match slot.stats.get() {
                                Some((b, s)) if b == bits => s,
                                _ => {
                                    let s = DraftStats::of(d, a.draft_angle);
                                    slot.stats.set(Some((bits, s)));
                                    s
                                }
                            };
                            stats.positive += s.positive;
                            stats.insufficient += s.insufficient;
                            stats.negative += s.negative;
                            stats.undefined += s.undefined;
                        }
                        FieldData::Access(x) => {
                            acc += v.accessible;
                            total += x.len();
                        }
                        FieldData::Curvature(_) => {}
                    }
                }
                if !progress.is_empty() {
                    info.progress = Some(progress.iter().sum::<f32>() / progress.len() as f32);
                }
                match a.kind {
                    AnalysisKind::Draft => info.draft = Some(stats),
                    AnalysisKind::Accessibility => info.access = Some((acc, total)),
                    AnalysisKind::Curvature => {}
                }
                info
            })
            .collect()
    }
}

impl DocLayer for FieldLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        self.sync(cx, out.scene);
        if let Some(f) = &self.shown_fields {
            // Merge with what earlier layers show (theirs stay on bodies without an analysis).
            let merged = match out.body_fields.take() {
                Some(prev) => {
                    let mut m = (*prev).clone();
                    m.extend(f.iter().map(|(k, v)| (*k, v.clone())));
                    Arc::new(m)
                }
                None => Arc::clone(f),
            };
            *out.body_fields = Some(merged);
        }
        if let Some(s) = &self.shown_shadings {
            let merged = match out.body_shadings.take() {
                Some(prev) => {
                    let mut m = (*prev).clone();
                    m.extend(s.iter().map(|(k, v)| (*k, v.clone())));
                    Arc::new(m)
                }
                None => Arc::clone(s),
            };
            *out.body_shadings = Some(merged);
        }
    }
}

// ---- actions (browser, panel) -------------------------------------------------------------------

/// Opens the tool of analysis `id` on it.
pub fn edit(cx: &mut AppCx<'_>, id: u32) {
    let kind = cx.doc_layer::<FieldLayer>().and_then(|l| {
        let kind = l.get(id).map(|a| a.kind)?;
        l.request_edit(id);
        Some(kind)
    });
    if let Some(kind) = kind {
        cx.start_tool(kind.cmd());
    }
}

/// Deletes analysis `id`.
pub fn delete(cx: &mut AppCx<'_>, id: u32) {
    if cx.doc_layer::<FieldLayer>().is_some_and(|l| l.delete(id)) {
        cx.invalidate_browser();
    }
}

/// Shows or hides analysis `id`.
pub fn set_visible(cx: &mut AppCx<'_>, id: u32, visible: bool) {
    if cx
        .doc_layer::<FieldLayer>()
        .is_some_and(|l| l.set_visible(id, visible))
    {
        cx.invalidate_browser();
    }
}

/// Renames analysis `id`.
pub fn rename(cx: &mut AppCx<'_>, id: u32, name: &str) {
    if cx
        .doc_layer::<FieldLayer>()
        .is_some_and(|l| l.rename(id, name))
    {
        cx.invalidate_browser();
    }
}

// ---- legend ---------------------------------------------------------------------------------------

fn color32(rgb: [f32; 3]) -> egui::Color32 {
    egui::Color32::from(egui::Rgba::from_rgb(rgb[0], rgb[1], rgb[2]))
}

fn swatch(ui: &mut egui::Ui, rgb: [f32; 3], text: &str) {
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::hover());
        ui.painter().rect_filled(r, 2.0, color32(rgb));
        ui.label(text);
    });
}

/// A colour bar of `map` from `lo` to `hi` with "nice" ticks, labelled by `fmt`; `bands`
/// draws discrete bands; `insufficient` paints the |v| < θ band of the draft legend.
fn colour_bar(
    ui: &mut egui::Ui,
    map: ColorMap,
    (lo, hi): (f64, f64),
    bands: Option<u32>,
    insufficient: Option<f64>,
    fmt: &dyn Fn(f32) -> String,
) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(220.0, 14.0), egui::Sense::hover());
    let steps = 96;
    let w = rect.width() / steps as f32;
    let span = hi - lo;
    for i in 0..steps {
        let mut t = (i as f32 + 0.5) / steps as f32;
        if let Some(n) = bands.filter(|&n| n > 0) {
            let n = n as f32;
            t = ((t * n).floor().min(n - 1.0) + 0.5) / n;
        }
        let v = lo + span * f64::from(t);
        let rgb = match insufficient {
            Some(theta) if v.abs() < theta => amg_render::DRAFT_INSUFFICIENT_COLOR,
            _ => amg_render::colormap_rgb(map, t),
        };
        let r = egui::Rect::from_min_size(
            egui::pos2(rect.left() + i as f32 * w, rect.top()),
            egui::vec2(w + 0.5, rect.height()),
        );
        ui.painter().rect_filled(r, 0.0, color32(rgb));
    }
    let binding = FieldBinding::new(None, (lo as f32, hi as f32));
    let legend = amg_render::legend(&binding, 5);
    for &v in &legend.ticks {
        let x = if span > 0.0 {
            rect.left() + rect.width() * ((f64::from(v) - lo) / span) as f32
        } else {
            rect.left()
        };
        ui.painter().line_segment(
            [
                egui::pos2(x, rect.bottom()),
                egui::pos2(x, rect.bottom() + 4.0),
            ],
            (1.0, ui.visuals().text_color()),
        );
    }
    let ticks: Vec<String> = legend.ticks.iter().map(|&v| fmt(v)).collect();
    ui.label(ticks.join("   "));
}

fn pct(n: usize, of: usize) -> String {
    format!("{:.1} %", 100.0 * n as f64 / of.max(1) as f64)
}

/// The legend, statistics and progress of one analysis (dialog and panel).
pub fn legend_ui(ui: &mut egui::Ui, l: &LegendInfo) {
    let a = &l.analysis;
    match l.kind {
        AnalysisKind::Draft => {
            let r = a.draft_range.max(a.draft_angle).to_degrees();
            ui.label(format!(
                "Draft along ({:.3}, {:.3}, {:.3})",
                a.dir().get().x,
                a.dir().get().y,
                a.dir().get().z
            ));
            colour_bar(
                ui,
                ColorMap::BlueWhiteRed,
                (-r, r),
                None,
                Some(a.draft_angle.to_degrees()),
                &|v| format!("{v}°"),
            );
            swatch(ui, [0.706, 0.016, 0.149], "Positive draft (faces the pull)");
            swatch(
                ui,
                amg_render::DRAFT_INSUFFICIENT_COLOR,
                &format!("|draft| < {:.2}°: insufficient", a.draft_angle.to_degrees()),
            );
            swatch(ui, [0.231, 0.298, 0.753], "Negative draft (undercut)");
            if let Some(s) = l.draft.filter(|s| s.total() > 0) {
                let n = s.total();
                ui.weak(format!(
                    "Vertices: positive {}, insufficient {}, undercut {}",
                    pct(s.positive, n),
                    pct(s.insufficient, n),
                    pct(s.negative, n)
                ));
            }
        }
        AnalysisKind::Curvature => {
            ui.label(format!(
                "{} curvature ({})",
                a.curvature.label(),
                a.curvature.unit()
            ));
            match l.range {
                Some(r) => colour_bar(
                    ui,
                    CURVATURE_MAP,
                    r,
                    a.banded.then_some(CURVATURE_BANDS),
                    None,
                    &|v| format!("{v}"),
                ),
                None => {
                    ui.weak("Range: waiting for the computation");
                }
            }
            if a.range.is_none() {
                ui.weak("Automatic range: 2–98 % of the values; outside values clamp");
            }
            swatch(ui, amg_render::NAN_COLOR, "Boundary or undefined");
        }
        AnalysisKind::Accessibility => {
            let d = a.dir().get();
            ui.label(format!("Seen from ({:.3}, {:.3}, {:.3})", d.x, d.y, d.z));
            let rgb = |c: [f32; 4]| [c[0], c[1], c[2]];
            swatch(ui, rgb(ACCESSIBLE_COLOR), "Accessible");
            swatch(
                ui,
                rgb(INACCESSIBLE_COLOR),
                "Not accessible (faces away or blocked)",
            );
            if let Some((n, of)) = l.access.filter(|a| a.1 > 0) {
                ui.weak(format!("Accessible vertices: {}", pct(n, of)));
            }
        }
    }
    if l.bodies == 0 {
        ui.weak("No mesh or solid body in scope.");
    } else if l.vertices > 0 {
        ui.weak(format!(
            "{} bodies, {} vertices, {:.0} ms",
            l.bodies,
            l.vertices,
            l.seconds * 1e3
        ));
    }
    if let Some(e) = &l.error {
        ui.colored_label(ui.visuals().error_fg_color, e);
    }
}

/// The spinner, progress bar and Cancel button while `l` computes; returns true on Cancel.
pub fn busy_ui(ui: &mut egui::Ui, l: &LegendInfo) -> bool {
    if !l.busy() {
        return false;
    }
    let p = l.progress.unwrap_or(0.0).clamp(0.0, 1.0);
    let mut cancel = false;
    ui.horizontal(|ui| {
        crate::busy::spinner(ui);
        ui.add(
            egui::ProgressBar::new(p)
                .desired_width(140.0)
                .text(format!("Analysing… {:.0} %", p * 100.0)),
        );
        if ui.button("Cancel analysis").clicked() {
            cancel = true;
        }
    });
    cancel
}

/// The Analysis Legend panel: legends of the visible surface analyses.
#[derive(Debug, Default)]
struct LegendPanel;

impl Panel for LegendPanel {
    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let Some(layer) = cx.doc_layer::<FieldLayer>() else {
            ui.label("No surface analysis.");
            return;
        };
        let legends = layer.legends().to_vec();
        if legends.is_empty() {
            ui.label("No visible surface analysis.");
            return;
        }
        let mut cancel = false;
        for l in &legends {
            ui.heading(format!("{} ({})", l.name, l.kind.title()));
            cancel |= busy_ui(ui, l);
            legend_ui(ui, l);
            ui.separator();
        }
        if cancel {
            layer.cancel();
        }
    }
}

fn create_panel() -> Box<dyn Panel> {
    Box::new(LegendPanel)
}

/// Registers the layer and the legend panel (commands: `inspect::register`; browser rows:
/// `section::AnalysisNodes`).
pub(crate) fn register(r: &mut crate::module::Registrar<'_>) {
    r.doc_layer(DocLayerDef {
        id: FIELDS_LAYER,
        create: create_layer,
    });
    r.panel(PanelDef {
        id: LEGEND_PANEL,
        title: "Analysis Legend",
        icon: IconId::NONE,
        slot: DockSlot::Right,
        workspaces: Some(vec![crate::design::DESIGN]),
        create: create_panel,
    });
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

    use super::*;

    #[test]
    fn row_keys_round_trip() {
        assert_eq!(row_key(7).as_str(), "inspect.field/7");
        assert_eq!(id_of_row(&row_key(7)), Some(7));
        assert_eq!(id_of_row(&NodeKey::new("inspect.section/7")), None);
    }

    #[test]
    fn directions_flip_and_draft_shading_uses_them() {
        let mut a = FieldAnalysis::new(AnalysisKind::Draft, "Draft 1");
        assert_eq!(a.dir(), Dir3::Z);
        a.flip = true;
        assert_eq!(a.dir(), Dir3::NEG_Z);
        a.direction = Direction::Axis(Axis::X);
        assert_eq!(a.dir(), Dir3::NEG_X);
        let Shading::Analysis(Analysis::Draft {
            pull,
            max_angle,
            required,
        }) = a.draft_shading()
        else {
            panic!("draft shading");
        };
        assert_eq!(pull, Dir3::NEG_X);
        assert_eq!(required, DEFAULT_DRAFT);
        assert_eq!(max_angle, DEFAULT_DRAFT_RANGE);
    }

    #[test]
    fn layer_list_edits() {
        let mut l = FieldLayer::default();
        assert_eq!(l.next_name(AnalysisKind::Curvature), "Curvature Map 1");
        let id = l.commit(None, FieldAnalysis::new(AnalysisKind::Curvature, "C"));
        assert_eq!(l.next_name(AnalysisKind::Curvature), "Curvature Map 2");
        assert!(l.set_visible(id, false));
        assert!(!l.set_visible(id, false));
        assert!(l.rename(id, "Mine"));
        let mut b = l.get(id).unwrap().clone();
        b.banded = true;
        assert_eq!(l.commit(Some(id), b), id);
        assert!(l.get(id).unwrap().banded);
        assert_eq!(l.analyses().len(), 1);
        assert!(l.delete(id));
        assert!(l.analyses().is_empty());
    }

    #[test]
    fn bindings() {
        let a = FieldAnalysis::new(AnalysisKind::Curvature, "C");
        let b = curvature_binding(&a, (0.0, 0.0));
        assert!(b.range.1 > b.range.0);
        assert_eq!(b.map, CURVATURE_MAP);
        let b = access_binding();
        assert_eq!(b.below, OutOfRange::Color(INACCESSIBLE_COLOR));
        assert_eq!(b.above, OutOfRange::Color(ACCESSIBLE_COLOR));
    }
}
