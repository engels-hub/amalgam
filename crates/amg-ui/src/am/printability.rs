//! Printability Check of the Manufacture workspace (AM-07, S16 §Printability).
//!
//! - **Numbers** come from `amg_am::printability::check_printability`, run per plate as one
//!   latest-wins `amg-jobs` job ("Printability check", progress and cancel in the jobs panel)
//!   once the items and the setup hold still for a frame. A change while a check runs cancels
//!   it (the check is heavy: it is never run per drag frame). Options come from the setup's
//!   machine ([`PrintabilityOpts::for_machine`]: nozzle, `min_feature`, layer heights, k = 2).
//! - **Thin walls** reuse MESH-11: the per-vertex wall thickness is a property of the body, so
//!   it is computed once per mesh (on the renderer's GPU when there is one) together with the
//!   MESH-03 index and cached; moving an item re-slices but never recomputes it.
//! - **Overlay:** the thickness field goes to the scene as the MESH-11 RND-08 field overlay
//!   ([`LayerOut::body_fields`](crate::layer::LayerOut)): Viridis from the thin-wall threshold
//!   up, thinner walls in [`THIN_COLOR`](crate::mesh::thickness::THIN_COLOR), with the
//!   `amg-ui::mesh` legend in the Plate panel. The Overhang Analysis shading wins over it
//!   while both are on (one shading per instance). Layer islands, small features and bridges
//!   are RND-07 markers at the plate positions of the report, drawn while the item stays where
//!   it was checked.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_am::AmError;
use amg_am::machine::Machine;
use amg_am::place::{Placement, effective_transform};
use amg_am::printability::{PrintabilityOpts, PrintabilityReport, check_printability};
use amg_core::Point3;
use amg_doc::BodyId;
use amg_features::am::ItemId;
use amg_jobs::{JobCtx, JobHandle, SpawnOptions};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial, ThicknessField};
use amg_render::{ColorMap, FieldBinding, Legend, OutOfRange};

use super::overhang::Want;
use crate::mesh::thickness::THIN_COLOR;
use crate::scene::{BodyField, BodyFields, FieldUpload, MeshUploader};

/// Layer island marker size, px.
pub const ISLAND_MARKER_PX: f32 = 11.0;
/// Layer island marker colour (linear RGBA, orange).
pub const ISLAND_MARKER_COLOR: [f32; 4] = [1.0, 0.45, 0.0, 1.0];
/// Small feature marker size, px.
pub const SMALL_MARKER_PX: f32 = 8.0;
/// Small feature marker colour (linear RGBA, yellow).
pub const SMALL_MARKER_COLOR: [f32; 4] = [0.95, 0.85, 0.05, 1.0];
/// Bridge line width, px.
pub const BRIDGE_WIDTH_PX: f32 = 3.0;
/// Bridge line colour (linear RGBA, cyan).
pub const BRIDGE_COLOR: [f32; 4] = [0.05, 0.8, 0.95, 1.0];

static CHECK_ON: AtomicBool = AtomicBool::new(false);

/// The Printability Check toggle (a session-wide view setting, like Overhang Analysis).
pub fn check_enabled() -> bool {
    CHECK_ON.load(Ordering::Relaxed)
}

/// Turns the check, its overlay and its jobs on or off.
pub fn set_check_enabled(on: bool) {
    CHECK_ON.store(on, Ordering::Relaxed);
}

/// The options of the setup's machine.
pub fn check_opts(machine: &Machine) -> PrintabilityOpts {
    PrintabilityOpts::for_machine(machine)
}

/// The field binding of a thickness field whose thickest finite wall is `thickest`: Viridis
/// from `threshold` up to it (at least `2 × threshold`), thinner walls in [`THIN_COLOR`], no
/// wall (NaN) grey.
pub fn thickness_binding(thickest: Option<f64>, threshold: f64) -> FieldBinding {
    let lo = threshold.max(0.0);
    let hi = thickest.unwrap_or(0.0).max(2.0 * lo).max(lo + 1e-3);
    FieldBinding {
        map: ColorMap::Viridis,
        below: OutOfRange::Color(THIN_COLOR),
        above: OutOfRange::Clamp,
        ..FieldBinding::new(None, (lo as f32, hi as f32))
    }
}

/// The legend of [`thickness_binding`].
pub fn thickness_legend(thickest: Option<f64>, threshold: f64) -> Legend {
    amg_render::legend(&thickness_binding(thickest, threshold), 6)
}

/// Values per vertex as uploaded: `NaN` where no wall was found.
fn display_values(f: &ThicknessField) -> Arc<[f32]> {
    f.values
        .iter()
        .map(|&v| if v.is_finite() { v as f32 } else { f32::NAN })
        .collect()
}

/// What one mesh costs once: the MESH-03 index and the MESH-11 field (with its upload).
struct MeshCache {
    mesh: Arc<IndexedMesh>,
    spatial: Arc<MeshSpatial>,
    thickness: Arc<ThicknessField>,
    /// The thickest finite wall (colour range), computed once.
    thickest: Option<f64>,
    values: Arc<[f32]>,
    /// The field in the scene's backend (`None` after the overlay was hidden: the scene drops
    /// fields it no longer shows, so it is uploaded again).
    upload: Option<Arc<FieldUpload>>,
}

/// What a result was computed for.
#[derive(Clone, Debug, PartialEq)]
struct Key {
    mesh: usize,
    placement: Placement,
    opts: PrintabilityOpts,
}

/// The latest check of one item.
#[derive(Clone, Debug)]
pub struct ItemPrintability {
    /// The placement checked.
    pub placement: Placement,
    /// The options used.
    pub opts: PrintabilityOpts,
    /// The report (plate-frame positions at `placement`).
    pub report: Arc<PrintabilityReport>,
    /// Job run time for this item (index and thickness included when not cached).
    pub elapsed: Duration,
    /// The thickest finite wall of the field, mm (the top of the overlay's colour range).
    pub thickest: Option<f64>,
    key: Key,
}

struct Input {
    item: ItemId,
    mesh: Arc<IndexedMesh>,
    cached: Option<(Arc<MeshSpatial>, Arc<ThicknessField>, Option<f64>)>,
    placement: Placement,
    opts: PrintabilityOpts,
}

/// A newly computed field (display values) and its upload, if the upload worked.
type FreshField = (Arc<[f32]>, Option<Arc<FieldUpload>>);

struct Output {
    item: ItemId,
    mesh: Arc<IndexedMesh>,
    spatial: Arc<MeshSpatial>,
    /// A new field and its upload (when the mesh was not cached).
    fresh: Option<FreshField>,
    thickest: Option<f64>,
    placement: Placement,
    opts: PrintabilityOpts,
    report: PrintabilityReport,
    elapsed: Duration,
}

struct Pending {
    inputs: Vec<(ItemId, usize, Placement)>,
    opts: PrintabilityOpts,
    handle: JobHandle<Vec<Output>, AmError>,
}

type UploadJob = JobHandle<Vec<(usize, Arc<FieldUpload>)>, AmError>;

/// Counters for tests and the report.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PrintabilityCounters {
    /// Check jobs spawned.
    pub spawned: u64,
    /// Item results stored.
    pub done: u64,
    /// Running checks cancelled by a change.
    pub superseded: u64,
    /// Thickness fields computed (one per mesh).
    pub thickness_runs: u64,
}

/// The printability state of a document's plate layer.
#[derive(Default)]
pub struct PrintabilityState {
    results: BTreeMap<ItemId, ItemPrintability>,
    meshes: HashMap<usize, MeshCache>,
    pending: Option<Pending>,
    uploads: Option<UploadJob>,
    last_inputs: BTreeMap<ItemId, Placement>,
    last_opts: Option<PrintabilityOpts>,
    counters: PrintabilityCounters,
    error: Option<String>,
    fields: Option<Arc<BodyFields>>,
}

impl std::fmt::Debug for PrintabilityState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PrintabilityState")
            .field("results", &self.results.len())
            .field("pending", &self.pending.is_some())
            .field("counters", &self.counters)
            .finish_non_exhaustive()
    }
}

impl PrintabilityState {
    /// The latest check of `item` (possibly for an older placement while a new one runs).
    pub fn result(&self, item: ItemId) -> Option<&ItemPrintability> {
        self.results.get(&item)
    }

    /// Every item's latest check.
    pub fn results(&self) -> &BTreeMap<ItemId, ItemPrintability> {
        &self.results
    }

    /// A check (or a field upload) is running.
    pub fn busy(&self) -> bool {
        self.pending.is_some() || self.uploads.is_some()
    }

    /// Progress of the running check.
    pub fn progress(&self) -> Option<f32> {
        self.pending.as_ref().map(|p| p.handle.progress().fraction)
    }

    /// Job counters.
    pub fn counters(&self) -> PrintabilityCounters {
        self.counters
    }

    /// The last error, if the last check failed.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// The field overlay handed to the scene in the last frame.
    pub fn fields(&self) -> Option<&Arc<BodyFields>> {
        self.fields.as_ref()
    }

    /// Whether `item`'s result is for exactly this input.
    pub fn is_current(&self, item: ItemId, mesh: &Arc<IndexedMesh>, placement: &Placement) -> bool {
        self.results.get(&item).is_some_and(|r| {
            r.key.mesh == Arc::as_ptr(mesh) as usize && r.key.placement == *placement
        })
    }

    /// Stops the running jobs, forgets the frame-to-frame inputs and hides the overlay (check
    /// off, workspace left). Results and cached fields are kept.
    pub(crate) fn suspend(&mut self) {
        if let Some(p) = self.pending.take() {
            p.handle.cancel();
        }
        if let Some(u) = self.uploads.take() {
            u.cancel();
        }
        self.last_inputs.clear();
        self.last_opts = None;
        if self.fields.take().is_some() {
            for m in self.meshes.values_mut() {
                m.upload = None;
            }
        }
    }

    /// Forgets everything (another setup became active).
    pub(crate) fn reset(&mut self) {
        self.suspend();
        self.results.clear();
    }

    fn poll(&mut self) {
        if let Some(p) = &mut self.pending
            && let Some(res) = p.handle.try_take()
        {
            self.pending = None;
            match res {
                Ok(out) => {
                    self.error = None;
                    for o in out {
                        let ptr = Arc::as_ptr(&o.mesh) as usize;
                        if let Some((values, upload)) = o.fresh {
                            self.meshes.insert(
                                ptr,
                                MeshCache {
                                    mesh: Arc::clone(&o.mesh),
                                    spatial: Arc::clone(&o.spatial),
                                    thickness: Arc::clone(&o.report.thickness),
                                    thickest: o.thickest,
                                    values,
                                    upload,
                                },
                            );
                        }
                        self.counters.done += 1;
                        let key = Key {
                            mesh: ptr,
                            placement: o.placement,
                            opts: o.opts.clone(),
                        };
                        self.results.insert(
                            o.item,
                            ItemPrintability {
                                placement: o.placement,
                                opts: o.opts,
                                report: Arc::new(o.report),
                                elapsed: o.elapsed,
                                thickest: o.thickest,
                                key,
                            },
                        );
                    }
                }
                Err(amg_jobs::JobError::Cancelled) => {}
                Err(e) => self.error = Some(e.to_string()),
            }
        }
        if let Some(u) = &mut self.uploads
            && let Some(res) = u.try_take()
        {
            self.uploads = None;
            if let Ok(done) = res {
                for (ptr, up) in done {
                    if let Some(m) = self.meshes.get_mut(&ptr) {
                        m.upload = Some(up);
                    }
                }
            }
        }
    }

    /// One frame: takes finished results, then spawns (or cancels) the check the plate needs.
    pub(crate) fn update(
        &mut self,
        jobs: &amg_jobs::JobSystem,
        want: &[Want],
        machine: &Machine,
        uploader: &Arc<dyn MeshUploader>,
    ) {
        self.poll();
        self.results
            .retain(|id, _| want.iter().any(|w| w.item == *id));
        self.meshes
            .retain(|_, c| want.iter().any(|w| Arc::ptr_eq(&w.mesh, &c.mesh)));
        let opts = check_opts(machine);
        let opts_moving = self.last_opts.as_ref().is_some_and(|o| *o != opts);
        let mut moving = opts_moving;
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
                cached: self
                    .meshes
                    .get(&ptr)
                    .map(|c| (Arc::clone(&c.spatial), Arc::clone(&c.thickness), c.thickest)),
                placement: w.placement,
                opts: opts.clone(),
            });
        }
        self.last_inputs = now_inputs;
        self.last_opts = Some(opts.clone());
        self.spawn_uploads(jobs, uploader);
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
        self.counters.thickness_runs += inputs.iter().filter(|i| i.cached.is_none()).count() as u64;
        let up = Arc::clone(uploader);
        let handle = jobs.spawn_fn(
            "Printability check",
            SpawnOptions::default(),
            move |ctx: &JobCtx| -> Result<Vec<Output>, AmError> {
                let n = inputs.len() as f32;
                let mut out = Vec::with_capacity(inputs.len());
                for (k, i) in inputs.into_iter().enumerate() {
                    ctx.checkpoint()?;
                    let sub = ctx.sub(k as f32 / n, (k as f32 + 1.0) / n);
                    let t0 = Instant::now();
                    let (spatial, thickness, thickest) = match i.cached {
                        Some((s, f, m)) => (s, Some(f), m),
                        None => {
                            sub.progress_msg(0.0, "Building the spatial index");
                            let s = MeshSpatial::build(
                                Arc::clone(&i.mesh),
                                &BvhOpts::default(),
                                &sub.sub(0.0, 0.1),
                            )?;
                            (Arc::new(s), None, None)
                        }
                    };
                    let fresh = thickness.is_none();
                    let gpu = up.gpu();
                    let t = effective_transform(&i.mesh, &i.placement);
                    let report = check_printability(
                        &spatial,
                        &t,
                        &i.opts,
                        thickness,
                        gpu.as_deref(),
                        &sub.sub(0.1, 0.95),
                    )?;
                    let thickest = if fresh {
                        report.thickness.max()
                    } else {
                        thickest
                    };
                    let fresh = if fresh {
                        let values = display_values(&report.thickness);
                        let upload = up
                            .upload_field(&values, &sub)
                            .ok()
                            .map(|f| Arc::new(FieldUpload::new(f)));
                        Some((values, upload))
                    } else {
                        None
                    };
                    out.push(Output {
                        item: i.item,
                        mesh: i.mesh,
                        spatial,
                        fresh,
                        thickest,
                        placement: i.placement,
                        opts: i.opts,
                        report,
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

    /// Uploads the cached fields the scene dropped (the overlay was hidden and shown again).
    fn spawn_uploads(&mut self, jobs: &amg_jobs::JobSystem, uploader: &Arc<dyn MeshUploader>) {
        if self.uploads.is_some() {
            return;
        }
        let missing: Vec<(usize, Arc<[f32]>)> = self
            .meshes
            .iter()
            .filter(|(_, c)| c.upload.is_none())
            .map(|(p, c)| (*p, Arc::clone(&c.values)))
            .collect();
        if missing.is_empty() {
            return;
        }
        let up = Arc::clone(uploader);
        self.uploads = Some(jobs.spawn_fn(
            "Wall thickness upload",
            SpawnOptions::default(),
            move |ctx: &JobCtx| -> Result<Vec<(usize, Arc<FieldUpload>)>, AmError> {
                let mut out = Vec::with_capacity(missing.len());
                for (p, values) in missing {
                    let f = up
                        .upload_field(&values, ctx)
                        .map_err(|e| AmError::Io(e.to_string()))?;
                    out.push((p, Arc::new(FieldUpload::new(f))));
                }
                Ok(out)
            },
        ));
    }

    /// The field overlay of the items (`(item, body, mesh)`), rebuilt only when it changes.
    pub(crate) fn body_fields(
        &mut self,
        items: &[(ItemId, BodyId, Arc<IndexedMesh>)],
    ) -> Option<Arc<BodyFields>> {
        let mut fields = BodyFields::new();
        for (item, body, mesh) in items {
            let Some(r) = self.results.get(item) else {
                continue;
            };
            let Some(c) = self.meshes.get(&(Arc::as_ptr(mesh) as usize)) else {
                continue;
            };
            let Some(up) = &c.upload else { continue };
            fields.insert(
                *body,
                BodyField {
                    upload: Arc::clone(up),
                    binding: thickness_binding(c.thickest, r.report.thin_walls.threshold),
                },
            );
        }
        if fields.is_empty() {
            self.fields = None;
        } else if self.fields.as_deref() != Some(&fields) {
            self.fields = Some(Arc::new(fields));
        }
        self.fields.clone()
    }
}

/// Plate positions of an item's markers: (islands, small features, bridges as segments).
pub fn markers(r: &PrintabilityReport) -> (Vec<Point3>, Vec<Point3>, Vec<[Point3; 2]>) {
    (
        r.islands.iter().map(|i| i.position).collect(),
        r.small_features.iter().map(|f| f.position).collect(),
        r.bridges.iter().map(|b| b.ends).collect(),
    )
}

/// Rows of the Plate panel for one item: (label, value).
pub fn report_rows(r: &PrintabilityReport) -> Vec<(&'static str, String)> {
    let w = &r.thin_walls;
    let mut rows = vec![(
        "Thin walls",
        if w.flagged() {
            format!(
                "{} vertices below {:.2} mm (thinnest {:.2} mm, {:.1} mm²)",
                w.thin_vertices,
                w.threshold,
                w.min.unwrap_or(0.0),
                w.thin_area
            )
        } else {
            format!("none below {:.2} mm", w.threshold)
        },
    )];
    rows.push((
        "Small features",
        match r.small_features.first() {
            None => "none".to_owned(),
            Some(f) => format!(
                "{} (first at layer {}, {:.3} mm²)",
                r.small_features.len(),
                f.first_layer,
                f.min_area
            ),
        },
    ));
    rows.push((
        "Layer islands",
        if r.islands.is_empty() {
            "none".to_owned()
        } else {
            r.islands.len().to_string()
        },
    ));
    for i in r.islands.iter().take(5) {
        rows.push((
            "  island",
            format!("layer {} (z {:.2} mm), {:.1} mm²", i.layer, i.z, i.area),
        ));
    }
    if r.islands.len() > 5 {
        rows.push(("  …", format!("{} more", r.islands.len() - 5)));
    }
    rows.push((
        "Longest bridge",
        match r.max_bridge() {
            None => "none".to_owned(),
            Some(b) => format!("{:.1} mm at layer {} (z {:.2} mm)", b.length, b.layer, b.z),
        },
    ));
    rows.push((
        "Sliced preview",
        format!(
            "{} layers, rows {:.2} mm, {:.2} s",
            r.layer_count,
            r.raster,
            (r.timings[1] + r.timings[2]).as_secs_f64()
        ),
    ));
    rows
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact copies of the inputs")]
mod tests {
    use super::*;
    use amg_am::machine::{MachineKey, MachineLibrary};
    use amg_mesh::ComputeBackend;

    #[test]
    fn options_follow_the_machine() {
        let m = MachineLibrary::builtin()
            .get(&MachineKey("builtin:creality/ender-3-v3-ke-kcm".to_owned()))
            .cloned()
            .expect("KCM");
        let o = check_opts(&m);
        assert_eq!(o.wall_factor, 2.0);
        assert_eq!(o.min_feature, m.min_feature);
        assert!(o.thin_wall_threshold() >= 2.0 * o.nozzle);
    }

    #[test]
    fn the_binding_starts_at_the_threshold_and_paints_thin_walls_red() {
        let f = ThicknessField {
            values: vec![0.5, 1.0, 3.0, f64::INFINITY],
            backend: ComputeBackend::Cpu,
        };
        let b = thickness_binding(f.max(), 0.8);
        assert_eq!(b.range, (0.8, 3.0));
        assert_eq!(b.below, OutOfRange::Color(THIN_COLOR));
        let v = display_values(&f);
        assert!(v[3].is_nan());
        // A field without a wall above the threshold still has a range.
        let thin = ThicknessField {
            values: vec![0.2],
            backend: ComputeBackend::Cpu,
        };
        let b = thickness_binding(thin.max(), 0.8);
        assert!(b.range.1 > b.range.0);
        assert!(!thickness_legend(f.max(), 0.8).ticks.is_empty());
    }
}
