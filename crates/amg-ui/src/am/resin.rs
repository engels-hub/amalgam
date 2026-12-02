//! Resin checks of the Manufacture workspace (AM-15, S16 §Printability → Resin).
//!
//! With Printability Check on and a resin machine (MSLA/SLA) in the setup, the plate's items
//! also run `amg_am::resin::check_resin` as one latest-wins `amg-jobs` job ("Resin check",
//! progress and cancel in the jobs panel, a spinner in the Plate panel) once the items and the
//! setup hold still for a frame; a change while it runs cancels it. The MESH-03 index is
//! cached per mesh, so a move only re-slices.
//!
//! What the user sees, in the style of PreForm / Chitubox / Lychee:
//! - **Viewport:** translucent highlights, always on top so hidden pockets show through the
//!   part: suction cups yellow (PreForm's "cups"), trapped resin blue, enclosed cavities red;
//!   drain-hole suggestions as green markers with a short drill line and a "Drain Ø3 mm"
//!   label (vents lighter green); islands too small for the pixel grid as magenta markers with
//!   their pixel count; the outline of the largest cross-section (peel peak) in orange.
//!   The highlight triangles are built in the job (plate frame), never on the UI thread.
//! - **Plate panel:** a Resin block per item under the AM-07 findings: suction cups, trapped
//!   resin, cavities with their drain suggestions, the peak cross-section, islands (and how
//!   many are too small) and the run time, plus the per-layer cross-section plot with the
//!   peak marked and a hover read-out.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_am::AmError;
use amg_am::machine::Machine;
use amg_am::place::{Placement, effective_transform};
use amg_am::resin::{ResinOpts, ResinReport, check_resin};
use amg_core::Point3;
use amg_features::am::ItemId;
use amg_jobs::{JobCtx, JobHandle, SpawnOptions};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};

use super::overhang::Want;

/// Suction-cup highlight (linear RGBA, translucent yellow).
pub const SUCTION_FILL: [f32; 4] = [1.0, 0.8, 0.05, 0.45];
/// Trapped-resin highlight (translucent blue).
pub const TRAPPED_FILL: [f32; 4] = [0.2, 0.45, 1.0, 0.45];
/// Enclosed-cavity highlight (translucent red).
pub const CAVITY_FILL: [f32; 4] = [0.95, 0.12, 0.15, 0.45];
/// Drain-hole marker size, px.
pub const DRAIN_MARKER_PX: f32 = 13.0;
/// Drain-hole colour (green).
pub const DRAIN_COLOR: [f32; 4] = [0.1, 0.85, 0.3, 1.0];
/// Vent-hole colour (light green).
pub const VENT_COLOR: [f32; 4] = [0.6, 1.0, 0.65, 1.0];
/// Marker size of islands too small for the pixel grid, px.
pub const SMALL_ISLAND_PX: f32 = 11.0;
/// Colour of islands too small for the pixel grid (magenta).
pub const SMALL_ISLAND_COLOR: [f32; 4] = [0.95, 0.2, 0.85, 1.0];
/// Peak cross-section outline colour (orange).
pub const PEAK_COLOR: [f32; 4] = [1.0, 0.5, 0.08, 1.0];
/// Highlight triangles per item and class at most (larger sets are thinned evenly): the
/// overlay is rebuilt every frame, so this bounds the UI thread's copy.
pub const MAX_HIGHLIGHT_TRIS: usize = 50_000;
/// Points of the cross-section plot at most (max-preserving decimation).
pub const PLOT_POINTS: usize = 600;

/// Whether the resin checks apply to `machine` (MSLA / SLA).
pub fn applies(machine: &Machine) -> bool {
    machine.technology.is_resin()
}

/// The options of the setup's machine.
pub fn check_opts(machine: &Machine) -> ResinOpts {
    ResinOpts::for_machine(machine)
}

/// Translucent triangles in the plate frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HighlightMesh {
    /// Corners (plate frame).
    pub positions: Vec<Point3>,
    /// Triangles.
    pub tris: Vec<[u32; 3]>,
}

impl HighlightMesh {
    fn of(m: &IndexedMesh, t: &amg_core::Transform, faces: &[u32]) -> (Self, bool) {
        let stride = faces.len().div_ceil(MAX_HIGHLIGHT_TRIS).max(1);
        let mut out = HighlightMesh::default();
        for &f in faces.iter().step_by(stride) {
            let tri = m.tris[f as usize];
            let base = out.positions.len() as u32;
            for v in tri {
                out.positions
                    .push(t.transform_point3(m.positions[v as usize]));
            }
            out.tris.push([base, base + 1, base + 2]);
        }
        (out, stride > 1)
    }
}

/// Viewport geometry of one report, built in the job.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ResinHighlight {
    /// Faces of suction cups.
    pub suction: HighlightMesh,
    /// Faces of trapped-resin pockets.
    pub trapped: HighlightMesh,
    /// Faces of enclosed cavities.
    pub cavity: HighlightMesh,
    /// Some class had more than [`MAX_HIGHLIGHT_TRIS`] faces and was thinned.
    pub thinned: bool,
    /// The cross-section plot: (layer bottom z, area, sealed area), decimated.
    pub plot: Vec<[f64; 3]>,
}

/// Max-preserving decimation of the layer areas to at most [`PLOT_POINTS`] points.
pub fn plot_points(r: &ResinReport) -> Vec<[f64; 3]> {
    let n = r.layers.len();
    if n == 0 {
        return Vec::new();
    }
    let per = n.div_ceil(PLOT_POINTS).max(1);
    r.layers
        .chunks(per)
        .map(|c| {
            let best = c
                .iter()
                .max_by(|a, b| a.area.total_cmp(&b.area))
                .copied()
                .unwrap_or(c[0]);
            let sealed = c.iter().map(|l| l.sealed_area).fold(0.0, f64::max);
            [best.z, best.area, sealed]
        })
        .collect()
}

/// `a` without the faces of `b` (both sorted).
fn minus(a: &[u32], b: &[u32]) -> Vec<u32> {
    a.iter()
        .copied()
        .filter(|f| b.binary_search(f).is_err())
        .collect()
}

/// One colour per face: cavity over suction over trapped (a hollow part's inner shell is both
/// a cavity and, while it prints, a suction cup).
fn highlight(m: &IndexedMesh, r: &ResinReport) -> ResinHighlight {
    let t = &r.transform;
    let suction_faces = minus(&r.faces.suction, &r.faces.cavity);
    let trapped_faces = minus(&minus(&r.faces.trapped, &r.faces.cavity), &r.faces.suction);
    let (suction, a) = HighlightMesh::of(m, t, &suction_faces);
    let (trapped, b) = HighlightMesh::of(m, t, &trapped_faces);
    let (cavity, c) = HighlightMesh::of(m, t, &r.faces.cavity);
    ResinHighlight {
        suction,
        trapped,
        cavity,
        thinned: a || b || c,
        plot: plot_points(r),
    }
}

/// What a result was computed for.
#[derive(Clone, Debug, PartialEq)]
struct Key {
    mesh: usize,
    placement: Placement,
    opts: ResinOpts,
}

/// The latest resin check of one item.
#[derive(Clone, Debug)]
pub struct ItemResin {
    /// The placement checked.
    pub placement: Placement,
    /// The options used.
    pub opts: ResinOpts,
    /// The report (plate-frame positions at `placement`).
    pub report: Arc<ResinReport>,
    /// Viewport highlight and plot points.
    pub highlight: Arc<ResinHighlight>,
    /// Job run time for this item (index included when not cached).
    pub elapsed: Duration,
    key: Key,
}

struct Input {
    item: ItemId,
    mesh: Arc<IndexedMesh>,
    spatial: Option<Arc<MeshSpatial>>,
    placement: Placement,
    opts: ResinOpts,
}

struct Output {
    item: ItemId,
    mesh: Arc<IndexedMesh>,
    spatial: Arc<MeshSpatial>,
    placement: Placement,
    opts: ResinOpts,
    report: ResinReport,
    highlight: ResinHighlight,
    elapsed: Duration,
}

struct Pending {
    inputs: Vec<(ItemId, usize, Placement)>,
    opts: ResinOpts,
    handle: JobHandle<Vec<Output>, AmError>,
}

/// Counters for tests and the report.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ResinCounters {
    /// Check jobs spawned.
    pub spawned: u64,
    /// Item results stored.
    pub done: u64,
    /// Running checks cancelled by a change.
    pub superseded: u64,
    /// Spatial indexes built (one per mesh).
    pub index_builds: u64,
}

/// The resin state of a document's plate layer.
#[derive(Default)]
pub struct ResinState {
    results: BTreeMap<ItemId, ItemResin>,
    spatial: HashMap<usize, (Arc<IndexedMesh>, Arc<MeshSpatial>)>,
    pending: Option<Pending>,
    last_inputs: BTreeMap<ItemId, Placement>,
    last_opts: Option<ResinOpts>,
    counters: ResinCounters,
    error: Option<String>,
}

impl std::fmt::Debug for ResinState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ResinState")
            .field("results", &self.results.len())
            .field("pending", &self.pending.is_some())
            .field("counters", &self.counters)
            .finish_non_exhaustive()
    }
}

impl ResinState {
    /// The latest check of `item` (possibly for an older placement while a new one runs).
    pub fn result(&self, item: ItemId) -> Option<&ItemResin> {
        self.results.get(&item)
    }

    /// Every item's latest check.
    pub fn results(&self) -> &BTreeMap<ItemId, ItemResin> {
        &self.results
    }

    /// A check is running.
    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }

    /// Progress of the running check.
    pub fn progress(&self) -> Option<f32> {
        self.pending.as_ref().map(|p| p.handle.progress().fraction)
    }

    /// Job counters.
    pub fn counters(&self) -> ResinCounters {
        self.counters
    }

    /// The last error, if the last check failed.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Whether `item`'s result is for exactly this input.
    pub fn is_current(&self, item: ItemId, mesh: &Arc<IndexedMesh>, placement: &Placement) -> bool {
        self.results.get(&item).is_some_and(|r| {
            r.key.mesh == Arc::as_ptr(mesh) as usize && r.key.placement == *placement
        })
    }

    /// Stops the running job and forgets the frame-to-frame inputs (check off, workspace left,
    /// not a resin machine). Results and indexes are kept.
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
        self.pending = None;
        match res {
            Ok(out) => {
                self.error = None;
                for o in out {
                    let ptr = Arc::as_ptr(&o.mesh) as usize;
                    self.spatial
                        .entry(ptr)
                        .or_insert_with(|| (Arc::clone(&o.mesh), Arc::clone(&o.spatial)));
                    self.counters.done += 1;
                    let key = Key {
                        mesh: ptr,
                        placement: o.placement,
                        opts: o.opts.clone(),
                    };
                    self.results.insert(
                        o.item,
                        ItemResin {
                            placement: o.placement,
                            opts: o.opts,
                            report: Arc::new(o.report),
                            highlight: Arc::new(o.highlight),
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

    /// One frame: takes finished results, then spawns (or cancels) the check the plate needs.
    pub(crate) fn update(&mut self, jobs: &amg_jobs::JobSystem, want: &[Want], machine: &Machine) {
        self.poll();
        self.results
            .retain(|id, _| want.iter().any(|w| w.item == *id));
        self.spatial
            .retain(|_, (m, _)| want.iter().any(|w| Arc::ptr_eq(&w.mesh, m)));
        let opts = check_opts(machine);
        let mut moving = self.last_opts.as_ref().is_some_and(|o| *o != opts);
        let mut inputs = Vec::new();
        let mut now_inputs = BTreeMap::new();
        for w in want {
            now_inputs.insert(w.item, w.placement);
            let ptr = Arc::as_ptr(&w.mesh) as usize;
            let key = Key {
                mesh: ptr,
                placement: w.placement,
                opts: opts.clone(),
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
                spatial: self.spatial.get(&ptr).map(|(_, s)| Arc::clone(s)),
                placement: w.placement,
                opts: opts.clone(),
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
        // While something moves, wait for it to hold still: the check is not a drag-rate job.
        if moving {
            return;
        }
        self.counters.spawned += 1;
        self.counters.index_builds += inputs.iter().filter(|i| i.spatial.is_none()).count() as u64;
        let handle = jobs.spawn_fn(
            "Resin check",
            SpawnOptions::default(),
            move |ctx: &JobCtx| -> Result<Vec<Output>, AmError> {
                let n = inputs.len() as f32;
                let mut out = Vec::with_capacity(inputs.len());
                for (k, i) in inputs.into_iter().enumerate() {
                    ctx.checkpoint()?;
                    let sub = ctx.sub(k as f32 / n, (k as f32 + 1.0) / n);
                    let t0 = Instant::now();
                    let spatial = match i.spatial {
                        Some(s) => s,
                        None => {
                            sub.progress_msg(0.0, "Building the spatial index");
                            Arc::new(MeshSpatial::build(
                                Arc::clone(&i.mesh),
                                &BvhOpts::default(),
                                &sub.sub(0.0, 0.1),
                            )?)
                        }
                    };
                    let t = effective_transform(&i.mesh, &i.placement);
                    let report = check_resin(&spatial, &t, &i.opts, &sub.sub(0.1, 0.97))?;
                    let highlight = highlight(&i.mesh, &report);
                    out.push(Output {
                        item: i.item,
                        mesh: i.mesh,
                        spatial,
                        placement: i.placement,
                        opts: i.opts,
                        report,
                        highlight,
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

/// Plate-frame markers of a report: (drains `(point, direction, diameter)`, vents, too-small
/// islands `(point, pixels)`).
#[allow(clippy::type_complexity, reason = "plain marker lists")]
pub fn markers(
    r: &ResinReport,
) -> (
    Vec<(Point3, amg_core::Vec3, f64)>,
    Vec<(Point3, amg_core::Vec3, f64)>,
    Vec<(Point3, u32)>,
) {
    let drains = r
        .cavities
        .iter()
        .filter_map(|c| c.drain.as_ref())
        .map(|d| (d.position, d.direction, d.diameter))
        .collect();
    let vents = r
        .cavities
        .iter()
        .filter_map(|c| c.vent.as_ref())
        .map(|d| (d.position, d.direction, d.diameter))
        .collect();
    let small = r.small_islands().map(|i| (i.position, i.pixels)).collect();
    (drains, vents, small)
}

/// Rows of the Plate panel for one item: (label, value).
pub fn report_rows(r: &ResinReport) -> Vec<(&'static str, String)> {
    let mut rows = Vec::new();
    rows.push((
        "Suction cups",
        match r.suction_cups.first() {
            None => "none".to_owned(),
            Some(c) => format!(
                "{} ({:.0} mm³ sealed; largest {:.1} mm² at layer {}, z {:.2} mm)",
                r.suction_cups.len(),
                r.suction_volume(),
                c.peak_area,
                c.peak_layer,
                c.position.z
            ),
        },
    ));
    rows.push((
        "Trapped resin",
        if r.trapped.is_empty() {
            "none".to_owned()
        } else {
            format!(
                "{} pocket{} open towards the plate, {:.0} mm³",
                r.trapped.len(),
                if r.trapped.len() == 1 { "" } else { "s" },
                r.trapped_volume()
            )
        },
    ));
    rows.push((
        "Enclosed cavities",
        if r.cavities.is_empty() {
            "none".to_owned()
        } else {
            format!(
                "{} ({:.0} mm³): add drain holes",
                r.cavities.len(),
                r.cavities.iter().map(|c| c.volume).sum::<f64>()
            )
        },
    ));
    for c in r.cavities.iter().take(5) {
        let hole = match &c.drain {
            Some(d) => format!(
                "drain Ø{:.1} mm at ({:.1}, {:.1}, {:.1}) {}, wall {:.1} mm",
                d.diameter,
                d.position.x,
                d.position.y,
                d.position.z,
                direction_name(d.direction),
                d.wall
            ),
            None => "no straight drain path found".to_owned(),
        };
        rows.push(("  cavity", format!("{:.0} mm³, {hole}", c.volume)));
    }
    if r.cavities.len() > 5 {
        rows.push(("  …", format!("{} more", r.cavities.len() - 5)));
    }
    rows.push((
        "Peak cross-section",
        match &r.peak {
            None => "—".to_owned(),
            Some(p) => format!("{:.1} mm² at layer {} (z {:.2} mm)", p.area, p.layer, p.z),
        },
    ));
    let small = r.small_islands().count();
    rows.push((
        "Islands",
        if r.islands.is_empty() {
            "none".to_owned()
        } else {
            let min = r.islands.iter().map(|i| i.pixels).min().unwrap_or(0);
            format!(
                "{} (smallest {min} px){}",
                r.islands.len(),
                if small > 0 {
                    format!(", {small} too small for the pixel grid")
                } else {
                    String::new()
                }
            )
        },
    ));
    rows.push((
        "Resin check",
        format!(
            "{} layers, cell {:.3} mm, {:.2} s",
            r.layers.len(),
            r.grid.cell,
            r.timings.iter().map(Duration::as_secs_f64).sum::<f64>()
        ),
    ));
    rows
}

fn direction_name(d: amg_core::Vec3) -> &'static str {
    if d.z < -0.5 {
        "down"
    } else if d.z > 0.5 {
        "up"
    } else if d.x > 0.5 {
        "towards +X"
    } else if d.x < -0.5 {
        "towards −X"
    } else if d.y > 0.5 {
        "towards +Y"
    } else {
        "towards −Y"
    }
}

fn color32(c: [f32; 4]) -> egui::Color32 {
    egui::Color32::from(egui::Rgba::from_rgba_unmultiplied(c[0], c[1], c[2], c[3]))
}

/// The per-layer cross-section plot: area over z (line), the sealed (suction) area under it
/// (yellow), the peak marked, a hover read-out. Returns the response of the plot area.
pub fn area_plot(ui: &mut egui::Ui, h: &ResinHighlight, r: &ResinReport) -> egui::Response {
    let width = ui.available_width().clamp(160.0, 360.0);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(width, 110.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let vis = ui.visuals();
    painter.rect_filled(rect, 2.0, vis.extreme_bg_color);
    let pts = &h.plot;
    let (Some(first), Some(last)) = (pts.first(), pts.last()) else {
        return resp;
    };
    let z0 = first[0];
    let z1 = (last[0] + r.layer_height).max(z0 + 1e-9);
    let amax = pts.iter().map(|p| p[1]).fold(0.0, f64::max).max(1e-9);
    let inner = rect.shrink2(egui::vec2(4.0, 6.0));
    let to = |z: f64, a: f64| {
        egui::pos2(
            inner.left() + ((z - z0) / (z1 - z0)) as f32 * inner.width(),
            inner.bottom() - (a / amax) as f32 * inner.height(),
        )
    };
    for p in pts.iter().filter(|p| p[2] > 0.0) {
        painter.line_segment(
            [to(p[0], 0.0), to(p[0], p[2])],
            (
                1.5,
                color32([SUCTION_FILL[0], SUCTION_FILL[1], SUCTION_FILL[2], 0.6]),
            ),
        );
    }
    let line: Vec<egui::Pos2> = pts.iter().map(|p| to(p[0], p[1])).collect();
    painter.add(egui::Shape::line(line, (1.5, vis.text_color())));
    if let Some(pk) = &r.peak {
        let at = to(pk.z, pk.area);
        painter.circle_filled(at, 4.0, color32(PEAK_COLOR));
        let align = if at.x > inner.center().x {
            egui::Align2::RIGHT_TOP
        } else {
            egui::Align2::LEFT_TOP
        };
        painter.text(
            at + egui::vec2(if at.x > inner.center().x { -6.0 } else { 6.0 }, 2.0),
            align,
            format!("peak {:.0} mm²", pk.area),
            egui::FontId::proportional(11.0),
            color32(PEAK_COLOR),
        );
    }
    if let Some(pos) = resp.hover_pos() {
        let z = z0 + f64::from((pos.x - inner.left()) / inner.width().max(1.0)) * (z1 - z0);
        let k = (((z - r.z_range.0) / r.layer_height).floor().max(0.0) as usize)
            .min(r.layers.len().saturating_sub(1));
        if let Some(l) = r.layers.get(k) {
            painter.line_segment(
                [
                    egui::pos2(pos.x, inner.top()),
                    egui::pos2(pos.x, inner.bottom()),
                ],
                (1.0, vis.weak_text_color()),
            );
            let text = if l.sealed_area > 0.0 {
                format!(
                    "layer {k} · z {:.2} mm · {:.1} mm² · sealed {:.1} mm²",
                    l.z, l.area, l.sealed_area
                )
            } else {
                format!("layer {k} · z {:.2} mm · {:.1} mm²", l.z, l.area)
            };
            painter.text(
                inner.left_top(),
                egui::Align2::LEFT_TOP,
                text,
                egui::FontId::proportional(11.0),
                vis.text_color(),
            );
        }
    }
    resp.on_hover_text(
        "Cross-section area per layer (peel force); yellow: area sealed against the film",
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_am::machine::{MachineKey, MachineLibrary};

    #[test]
    fn resin_machines_apply_and_options_follow_the_machine() {
        let lib = MachineLibrary::builtin();
        let mars = lib
            .get(&MachineKey("builtin:elegoo/mars-3-pro".to_owned()))
            .unwrap();
        let ke = lib
            .get(&MachineKey("builtin:creality/ender-3-v3-ke".to_owned()))
            .unwrap();
        assert!(applies(mars));
        assert!(!applies(ke));
        let o = check_opts(mars);
        assert!((o.layer_height - 0.05).abs() < 1e-12);
        assert_eq!(o.min_island_pixels, 4);
    }

    #[test]
    fn highlight_classes_do_not_overlap() {
        assert_eq!(minus(&[1, 2, 3, 5], &[2, 5, 9]), vec![1, 3]);
        assert!(minus(&[], &[1]).is_empty());
    }

    #[test]
    fn direction_names() {
        assert_eq!(direction_name(amg_core::Vec3::NEG_Z), "down");
        assert_eq!(direction_name(amg_core::Vec3::X), "towards +X");
        assert_eq!(direction_name(amg_core::Vec3::NEG_Y), "towards −Y");
    }
}
