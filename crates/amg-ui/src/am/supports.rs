//! Support preview of the Manufacture workspace (AM-08, S16 §Supports).
//!
//! With Support Preview on, the plate's items run `amg_am::supports::generate_supports` as one
//! latest-wins `amg-jobs` job ("Support preview", progress and cancel in the jobs panel, a
//! spinner in the Plate panel) once the items and the setup hold still for a frame; a change
//! while it runs cancels it. The same job runs AM-02's estimate so the panel can show the
//! tree's material next to it.
//!
//! What the user sees, in the style of Lychee / Chitubox / PrusaSlicer organic supports:
//! - **Viewport:** the trees as solid, shaded geometry (tips, branches, bases, joints and the
//!   resin raft), hidden behind the part like real geometry. The shading is flat, in a few
//!   brightness bands from a fixed key and fill light, and is built in the job (plate frame),
//!   never on the UI thread. Support points left without support are red markers (no room
//!   for a tip) or orange markers (blocked: no way down), always on top, so the user sees
//!   where support is missing. A tree larger than [`MAX_PREVIEW_TRIS`] is drawn as its axis
//!   lines instead.
//! - **Plate panel:** a Supports block per item: supported points, contacts, unsupported by
//!   reason, points too low to need support, the material volume next to the AM-02
//!   estimate, the raft, the steepest branch and the run time; for resin the "Export with
//!   supports" option.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_am::AmError;
use amg_am::machine::Machine;
use amg_am::overhang::{AnalysisSettings, OverhangOpts, analyze_overhang};
use amg_am::place::{Placement, effective_transform};
use amg_am::supports::{SupportStyle, SupportTree, TreeOpts, Unsupported, generate_supports};
use amg_core::Point3;
use amg_features::am::ItemId;
use amg_jobs::{JobCtx, JobHandle, SpawnOptions};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};

use super::overhang::Want;
use super::resin::HighlightMesh;

/// Support colour (linear RGB, light blue-grey like Lychee's supports).
pub const SUPPORT_RGB: [f32; 3] = [0.55, 0.66, 0.82];
/// Brightness bands of the flat shading.
pub const SHADE_BANDS: usize = 8;
/// Marker of a point with no room for a contact tip (red).
pub const NO_ROOM_COLOR: [f32; 4] = [1.0, 0.12, 0.1, 1.0];
/// Marker of a point whose branch has no way down (orange).
pub const BLOCKED_COLOR: [f32; 4] = [1.0, 0.55, 0.05, 1.0];
/// Marker size of unsupported points, px.
pub const MISSING_PX: f32 = 9.0;
/// Axis-line colour of a tree too large to draw as a mesh.
pub const LINE_COLOR: [f32; 4] = [0.55, 0.66, 0.82, 1.0];
/// Preview triangles per item at most: the overlay is rebuilt every frame, so this bounds
/// the UI thread's copy; larger trees are drawn as axis lines.
pub const MAX_PREVIEW_TRIS: usize = 400_000;

static PREVIEW_ON: AtomicBool = AtomicBool::new(false);
static EXPORT_SUPPORTS: AtomicBool = AtomicBool::new(false);

/// The Support Preview toggle (a session-wide view setting, like Overhang Analysis).
pub fn preview_enabled() -> bool {
    PREVIEW_ON.load(Ordering::Relaxed)
}

/// Turns the preview, its drawing and its jobs on or off.
pub fn set_preview_enabled(on: bool) {
    PREVIEW_ON.store(on, Ordering::Relaxed);
}

/// Resin only: Send to Slicer and Export 3MF add each item's support tree (and raft) as an
/// extra object.
pub fn export_with_supports() -> bool {
    EXPORT_SUPPORTS.load(Ordering::Relaxed)
}

/// Sets [`export_with_supports`].
pub fn set_export_with_supports(on: bool) {
    EXPORT_SUPPORTS.store(on, Ordering::Relaxed);
}

/// Whether the export option applies to `machine` (resin: the slicers there take supports
/// as geometry; FFF slicers make their own).
pub fn export_applies(machine: &Machine) -> bool {
    machine.technology.is_resin()
}

/// The tree options of the setup's machine and overhang settings.
pub fn tree_opts(machine: &Machine, settings: &AnalysisSettings) -> TreeOpts {
    TreeOpts::for_machine(machine, settings)
}

/// Viewport geometry of one tree, built in the job.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SupportView {
    /// Shaded triangles, one mesh per brightness band: (fill, triangles).
    pub bands: Vec<([f32; 4], HighlightMesh)>,
    /// Axis lines (pairs of points) when the tree is too large for [`bands`](Self::bands).
    pub lines: Vec<Point3>,
    /// Unsupported points with their reason.
    pub missing: Vec<(Point3, Unsupported)>,
}

/// Flat shading of a triangle with unit normal `n`, in `[0, 1]`.
pub fn shade(n: amg_core::Vec3) -> f64 {
    let key = amg_core::Vec3::new(0.35, -0.55, 0.76).normalize();
    let fill = amg_core::Vec3::new(-0.6, 0.45, 0.3).normalize();
    (0.32 + 0.58 * n.dot(key).max(0.0) + 0.22 * n.dot(fill).max(0.0)).clamp(0.0, 1.0)
}

/// The viewport geometry of `tree` (see the module docs).
pub fn view_of(tree: &SupportTree) -> SupportView {
    let missing = tree
        .unsupported
        .iter()
        .map(|u| (u.contact, u.reason))
        .collect();
    let m = &tree.mesh;
    if m.tris.len() > MAX_PREVIEW_TRIS {
        let lines = tree.segments().iter().flat_map(|s| [s.a, s.b]).collect();
        return SupportView {
            bands: Vec::new(),
            lines,
            missing,
        };
    }
    let mut bands: Vec<HighlightMesh> = vec![HighlightMesh::default(); SHADE_BANDS];
    for tri in &m.tris {
        let [a, b, c] = tri.map(|i| m.positions[i as usize]);
        let n = (b - a).cross(c - a);
        let len = n.length();
        if len <= 0.0 {
            continue;
        }
        let k = ((shade(n / len) * SHADE_BANDS as f64) as usize).min(SHADE_BANDS - 1);
        let h = &mut bands[k];
        let base = h.positions.len() as u32;
        h.positions.extend([a, b, c]);
        h.tris.push([base, base + 1, base + 2]);
    }
    let bands = bands
        .into_iter()
        .enumerate()
        .filter(|(_, h)| !h.tris.is_empty())
        .map(|(k, h)| {
            let v = ((k as f32 + 0.5) / SHADE_BANDS as f32).min(1.0);
            let rgb = SUPPORT_RGB.map(|c| c * (0.35 + 0.75 * v));
            ([rgb[0], rgb[1], rgb[2], 1.0], h)
        })
        .collect();
    SupportView {
        bands,
        lines: Vec::new(),
        missing,
    }
}

/// What a result was computed for.
#[derive(Clone, Debug, PartialEq)]
struct Key {
    mesh: usize,
    placement: Placement,
    opts: TreeOpts,
    settings: AnalysisSettings,
}

/// The latest support preview of one item.
#[derive(Clone, Debug)]
pub struct ItemSupports {
    /// The placement used.
    pub placement: Placement,
    /// The tree (plate frame at `placement`).
    pub tree: Arc<SupportTree>,
    /// Viewport geometry.
    pub view: Arc<SupportView>,
    /// AM-02's support estimate at the same placement, mm³ (`None`: AM-02 found nothing to
    /// support).
    pub estimate: Option<f64>,
    /// Job run time for this item (AM-02 estimate included).
    pub elapsed: Duration,
    key: Key,
}

struct Input {
    item: ItemId,
    mesh: Arc<IndexedMesh>,
    placement: Placement,
}

struct Output {
    item: ItemId,
    mesh: usize,
    placement: Placement,
    tree: SupportTree,
    view: SupportView,
    estimate: Option<f64>,
    elapsed: Duration,
}

struct Pending {
    inputs: Vec<(ItemId, usize, Placement)>,
    opts: (TreeOpts, AnalysisSettings),
    handle: JobHandle<Vec<Output>, AmError>,
}

/// Counters for tests and the report.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SupportCounters {
    /// Preview jobs spawned.
    pub spawned: u64,
    /// Item results stored.
    pub done: u64,
    /// Running previews cancelled by a change.
    pub superseded: u64,
}

/// The support-preview state of a document's plate layer.
#[derive(Default)]
pub struct SupportsState {
    results: BTreeMap<ItemId, ItemSupports>,
    pending: Option<Pending>,
    last_inputs: BTreeMap<ItemId, Placement>,
    last_opts: Option<(TreeOpts, AnalysisSettings)>,
    counters: SupportCounters,
    error: Option<String>,
}

impl std::fmt::Debug for SupportsState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SupportsState")
            .field("results", &self.results.len())
            .field("pending", &self.pending.is_some())
            .field("counters", &self.counters)
            .finish_non_exhaustive()
    }
}

/// Generates the tree of one item and AM-02's estimate (job side).
fn run_item(
    mesh: &Arc<IndexedMesh>,
    placement: &Placement,
    opts: &TreeOpts,
    ov: &OverhangOpts,
    ctx: &JobCtx,
) -> Result<(SupportTree, SupportView, Option<f64>), AmError> {
    let t = effective_transform(mesh, placement);
    let tree = generate_supports(mesh, &t, opts, &ctx.sub(0.0, 0.75))?;
    ctx.progress_msg(0.75, "Estimating support volume (AM-02)");
    let spatial = MeshSpatial::build(Arc::clone(mesh), &BvhOpts::default(), &ctx.sub(0.75, 0.85))?;
    let report = analyze_overhang(&spatial, &t, ov, &ctx.sub(0.85, 0.97))?;
    let estimate = report.metrics.support.map(|s| s.volume);
    let view = view_of(&tree);
    Ok((tree, view, estimate))
}

impl SupportsState {
    /// The latest preview of `item` (possibly for an older placement while a new one runs).
    pub fn result(&self, item: ItemId) -> Option<&ItemSupports> {
        self.results.get(&item)
    }

    /// Every item's latest preview.
    pub fn results(&self) -> &BTreeMap<ItemId, ItemSupports> {
        &self.results
    }

    /// A preview is running.
    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }

    /// Progress of the running preview.
    pub fn progress(&self) -> Option<f32> {
        self.pending.as_ref().map(|p| p.handle.progress().fraction)
    }

    /// Job counters.
    pub fn counters(&self) -> SupportCounters {
        self.counters
    }

    /// The last error, if the last preview failed.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Whether `item`'s result is for exactly this input.
    pub fn is_current(&self, item: ItemId, mesh: &Arc<IndexedMesh>, placement: &Placement) -> bool {
        self.results.get(&item).is_some_and(|r| {
            r.key.mesh == Arc::as_ptr(mesh) as usize && r.key.placement == *placement
        })
    }

    /// Stops the running job and forgets the frame-to-frame inputs (preview off, workspace
    /// left). Results are kept.
    pub(crate) fn suspend(&mut self) {
        if let Some(p) = self.pending.take() {
            p.handle.cancel();
        }
        self.last_inputs.clear();
        self.last_opts = None;
    }

    /// Forgets everything (another setup became active).
    pub(crate) fn reset(&mut self) {
        self.suspend();
        self.results.clear();
    }

    fn poll(&mut self) {
        let Some(p) = &mut self.pending else { return };
        let Some(res) = p.handle.try_take() else {
            return;
        };
        let opts = p.opts.clone();
        self.pending = None;
        match res {
            Ok(out) => {
                self.error = None;
                for o in out {
                    self.counters.done += 1;
                    let key = Key {
                        mesh: o.mesh,
                        placement: o.placement,
                        opts: opts.0.clone(),
                        settings: opts.1.clone(),
                    };
                    self.results.insert(
                        o.item,
                        ItemSupports {
                            placement: o.placement,
                            tree: Arc::new(o.tree),
                            view: Arc::new(o.view),
                            estimate: o.estimate,
                            elapsed: o.elapsed,
                            key,
                        },
                    );
                }
            }
            Err(amg_jobs::JobError::Cancelled) => {}
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    /// One frame: takes finished results, then spawns (or cancels) the preview the plate needs.
    pub(crate) fn update(
        &mut self,
        jobs: &amg_jobs::JobSystem,
        want: &[Want],
        machine: &Machine,
        settings: &AnalysisSettings,
    ) {
        self.poll();
        self.results
            .retain(|id, _| want.iter().any(|w| w.item == *id));
        let opts = (tree_opts(machine, settings), settings.clone());
        let ov = OverhangOpts::from_settings(settings, machine);
        let mut moving = self.last_opts.as_ref().is_some_and(|o| *o != opts);
        let mut inputs = Vec::new();
        let mut now_inputs = BTreeMap::new();
        for w in want {
            now_inputs.insert(w.item, w.placement);
            let key = Key {
                mesh: Arc::as_ptr(&w.mesh) as usize,
                placement: w.placement,
                opts: opts.0.clone(),
                settings: opts.1.clone(),
            };
            if self.results.get(&w.item).is_some_and(|r| r.key == key) {
                continue;
            }
            moving |= self
                .last_inputs
                .get(&w.item)
                .is_some_and(|p| *p != w.placement);
            inputs.push(Input {
                item: w.item,
                mesh: Arc::clone(&w.mesh),
                placement: w.placement,
            });
        }
        self.last_inputs = now_inputs;
        self.last_opts = Some(opts.clone());
        if inputs.is_empty() {
            return;
        }
        let summary: Vec<_> = inputs
            .iter()
            .map(|i| (i.item, Arc::as_ptr(&i.mesh) as usize, i.placement))
            .collect();
        if let Some(p) = &self.pending
            && p.inputs == summary
            && p.opts == opts
        {
            return;
        }
        if let Some(p) = self.pending.take() {
            p.handle.cancel();
            self.counters.superseded += 1;
        }
        // While something moves, wait for it to hold still: the tree is not a drag-rate job.
        if moving {
            return;
        }
        self.counters.spawned += 1;
        let tree_o = opts.0.clone();
        let handle = jobs.spawn_fn(
            "Support preview",
            SpawnOptions::default(),
            move |ctx: &JobCtx| -> Result<Vec<Output>, AmError> {
                let n = inputs.len() as f32;
                let mut out = Vec::with_capacity(inputs.len());
                for (k, i) in inputs.into_iter().enumerate() {
                    ctx.checkpoint()?;
                    let sub = ctx.sub(k as f32 / n, (k as f32 + 1.0) / n);
                    let t0 = Instant::now();
                    let (tree, view, estimate) =
                        run_item(&i.mesh, &i.placement, &tree_o, &ov, &sub)?;
                    out.push(Output {
                        item: i.item,
                        mesh: Arc::as_ptr(&i.mesh) as usize,
                        placement: i.placement,
                        tree,
                        view,
                        estimate,
                        elapsed: t0.elapsed(),
                    });
                }
                Ok(out)
            },
        );
        self.pending = Some(Pending {
            inputs: summary,
            opts,
            handle,
        });
    }
}

/// Rows of the Plate panel for one item: (label, value).
pub fn report_rows(r: &ItemSupports) -> Vec<(&'static str, String)> {
    let t = &r.tree;
    let s = &t.stats;
    let mut rows = vec![
        (
            "Support points",
            format!(
                "{} supported, {} contacts (every {:.1} mm)",
                s.points, s.contacts, s.spacing
            ),
        ),
        (
            "Unsupported",
            if s.unsupported == 0 {
                "none".to_owned()
            } else {
                format!(
                    "{} ({} no room for a tip, {} blocked)",
                    s.unsupported, s.no_room, s.blocked
                )
            },
        ),
    ];
    if s.near_plate > 0 {
        rows.push((
            "Near the plate",
            format!(
                "{} points lower than {:.1} mm: no support needed",
                s.near_plate, t.opts.min_height
            ),
        ));
    }
    rows.push((
        "Branches",
        format!(
            "{} on the plate, {} on the part, {} merges, steepest {:.0}°",
            s.plate_feet,
            s.part_feet,
            s.merges,
            s.max_angle.to_degrees()
        ),
    ));
    rows.push((
        "Support volume",
        match r.estimate {
            Some(e) => format!("{:.0} mm³ material (AM-02 estimate {e:.0} mm³)", s.volume),
            None => format!("{:.0} mm³ material", s.volume),
        },
    ));
    if t.opts.style == SupportStyle::Resin {
        rows.push((
            "Raft",
            match (&t.raft, t.raft_skipped) {
                (Some(_), _) => format!("{:.0} mm³", s.raft_volume),
                (None, true) => "none (the part is too low for one)".to_owned(),
                (None, false) => "none".to_owned(),
            },
        ));
    }
    let total: Duration = s.timings.iter().sum();
    rows.push((
        "Time",
        format!(
            "{:.0} ms tree, {:.0} ms with the estimate",
            total.as_secs_f64() * 1e3,
            r.elapsed.as_secs_f64() * 1e3
        ),
    ));
    rows
}
