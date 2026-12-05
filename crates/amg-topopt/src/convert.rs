//! Outcome → body (GEN-07, note §8): [`outcome_sdf`] and [`outcome_mesh`].
//!
//! 1. **Resample.** The physical density `x̄` (cell centres, possibly anisotropic cells of an
//!    additive study) is interpolated trilinearly onto a cubic sample grid of spacing `c`
//!    ([`ConvertOpts::cell_size`], default `h_min / 2`) that covers the outcome grid plus a
//!    margin; outside the outcome grid the density is 0, so the surface always closes.
//! 2. **Redistance.** `φ0 = iso − x̄` changes sign at the iso surface. Samples next to a sign
//!    change get their distance from the linear crossings along the three axes
//!    (`d = 1 / √Σ 1/θ_a²`, exact for a plane); the rest of the grid is filled by fast sweeping
//!    (Zhao 2005, Godunov upwind, 8 orderings), so `φ` is a true signed distance (S08's bounds
//!    assume one).
//! 3. **Smooth.** Optional separable Gaussian of `φ` with `σ = smoothing · 1.5 h_min`.
//!    A Gaussian of a 1-Lipschitz field stays 1-Lipschitz, but it shrinks thin convex members
//!    (by about `σ² / 2r`), so the level is shifted afterwards until the sampled volume equals
//!    the volume before smoothing (volume-preserving smoothing).
//! 4. **Grid.** `SampledGrid::from_dense` (IMP-12) with values clamped to `±4c`.
//! 5. **Compose** (S08 graph, note §8.2):
//!    `body = (offset(G, ramp(|d_P|)) ∪_b P) − (O ⊕ offset)`.
//!    The voxelised preserve is half a cell too fat and only cell-accurate, so preserve cells
//!    are left **out** of the density grid `G` when exact preserve bodies are given; the exact
//!    preserve `P` (union of the preserve `MeshSdf`s grown by their offsets) is unioned in with
//!    a smooth blend `b` ([`ConvertOpts::blend`], default `h_min`). Design material ends up to
//!    one voxel short of `P`, so `G` is grown by `w − |d_P|` within `w =` [`BRIDGE_VOXELS`]` ·
//!    h_min` of `P` (a field-driven offset, IMP-16): members reach into `P` and join it, while
//!    preserve faces with no design material within `w + b` stay exact. Obstacles (grown by
//!    their offsets) are subtracted with a sharp difference.
//! 6. **Mesh** (IMP-04 `to_mesh`): cell `c`, sharp features, decimation to `0.25 h_min`
//!    (`c / 2` at the default cell size); closed, oriented and manifold by construction.
//!    Within half a cell of a preserve body the decimation keeps the surface within
//!    [`PRESERVE_DECIMATE_TOLERANCE`], so preserved faces stay exact up to the junction fillet.
//!
//! **Additive outcomes** (GEN-21, [`ConvertOpts::overhang`] set from the study's
//! `Manufacturing::Additive`): after step 3 a support carve (a layer sweep of the sampled
//! distance from the build plate, the continuous form of GEN-06's AM filter) removes material
//! that has no support within the overhang angle (plus [`OVERHANG_MARGIN_DEG`]) below it, at
//! most [`OVERHANG_CARVE_DEPTH`] deep, and the field is redistanced again. Smoothing rounds the
//! apex of every ∧-shaped gap between two α-steep undersides and the 2-cell notches the voxel
//! filter allows into short flat ceilings; the carve turns them back into pointed roofs, so the
//! mesh keeps the filter's overhang promise. Without `overhang` nothing of this runs and the
//! conversion is bit for bit the GEN-07 one.
//!
//! **Layered outcomes** (GEN-22, [`ConvertOpts::layered`]: additive with voxels `h tan α` tall
//! along the build axis, α ≠ 45°). The optimum's α-steep members there are one- and two-cell
//! staircases that shift one cell per layer; trilinear resampling pinches the one-cell chains
//! and makes the bands wavy, and on a member at exactly α every per-layer shortfall of the
//! carve is kept by the layers above. So for these outcomes only:
//! - step 1 resamples *sheared* along the plus stencil (`shear`): each pair of connected cells
//!   in adjacent layers is swept straight from one to the other, so a staircase becomes a
//!   straight α-steep band of its cells' thickness;
//! - interface distances (steps 2 and after the carve) come from `|φ| / |∇φ|` (exact for any
//!   linear field) instead of the per-axis crossings;
//! - the carve dilates each layer exactly (`layer`: in-plane redistance, minus `r`) instead of
//!   by upwind steps;
//! - the default cell is finer ([`LAYERED_CELL_FRACTIONS`], within [`LAYERED_MAX_SAMPLES`]) and
//!   σ is [`LAYERED_SMOOTHING_SCALE`] of the default: the concave creases the carve leaves are
//!   rounded over about a cell, and σ = 0.75 h_min erodes one-voxel members.
//!
//! Everything runs on job threads with progress and cancel through [`JobCtx`]; sampling and
//! meshing are deterministic (CPU), so equal inputs give equal meshes.

use std::sync::Arc;

use amg_core::{Aabb3, Diagnostic, Point3, Vec3};
use amg_implicit::{
    Backend as ImplicitBackend, FieldNode, GpuEvaluator, GraphBuilder, GridKind, ImplicitError,
    MeshOpts, MeshReport, MeshSdf, Node, NodeId, Ramp, RampCurve, SampledGrid, Scalar, SdfGraph,
    to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::{
    AnalyzeOpts, BoolOp, BvhOpts, ChunkedDecimateOpts, CollapseFilter, DecimateOpts,
    DecimateTarget, IndexedMesh, MeshSpatial, RemoveSelfIntersectionsOpts, SelfIntersectOpts,
    analyze, decimate_chunked, remove_self_intersections_with, self_intersections,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::grid::{Cell, GridFrame, SpaceBody};

mod layer;
mod shear;
use crate::opt::{MAX_OVERHANG_DEG, MIN_OVERHANG_DEG, Manufacturing, Outcome};
use crate::{AxisDir, TopoptError};

/// Default smoothing slider value (σ = 0.75 h_min).
pub const DEFAULT_SMOOTHING: f64 = 0.5;
/// σ of the smoothing at slider value 1, in voxels (`h_min`), note §8.1.
pub const MAX_SMOOTHING_VOXELS: f64 = 1.5;
/// Half width of the stored distance band, in conversion cells.
pub const BAND_CELLS: f64 = 4.0;
/// Width of the bridge between design material and the exact preserves, in voxels: design
/// cells stop up to one voxel short of the preserve surface (the preserve cells are left out
/// of the density grid); the smooth union closes the rest of diagonal gaps. 1.5 voxels made
/// a wider foot and moved preserve faces up to 0.09 mm beyond `bridge + blend` (GEN-07 log).
pub const BRIDGE_VOXELS: f64 = 1.0;
/// Most samples of the dense conversion grid (IMP-12's `from_dense` limit, 2²⁸).
pub const MAX_SAMPLES: usize = amg_implicit::grid::MAX_DENSE_SAMPLES;

/// Steeper than the overhang angle the support carve cuts to, degrees (GEN-21). The voxel
/// filter makes undersides at exactly α (`h_build = h_plane tan α`); meshed, their faces scatter
/// about a degree either side of α and AM-02's strict test counts the flatter half, so the carve
/// aims a little steeper.
pub const OVERHANG_MARGIN_DEG: f64 = 3.0;
/// Deepest the support carve may cut below the smoothed surface, in voxels (`h_min`): enough
/// for the rounded apexes and 2-cell notches (a gable over a notch is about `h tan α` high), and
/// it keeps a member that smoothing thinned or cut from taking everything above it along.
pub const OVERHANG_CARVE_DEPTH: f64 = 2.0;

/// Build direction and overhang angle of an additive study's outcome: the conversion keeps
/// downward faces no flatter than the angle (GEN-21).
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OverhangLimit {
    /// Build direction (from the build plate up).
    pub build: AxisDir,
    /// Overhang angle α from horizontal, rad (S16 convention, 30°..60°).
    pub overhang: f64,
}

/// The support carve is undone (the plain GEN-07 field is kept) when it would remove more than
/// this share of the design material (GEN-21 guard). On thin designs at α > 45° (anisotropic
/// voxels) the carve eats whole α-steep plates (−32 % of the material on the 55° cantilever at
/// 22 % mass); the 45° cantilevers lose 2–5 % and stay carved.
pub const CARVE_REVERT_FRACTION: f64 = 0.10;
/// Above this share of the design material the carve is kept but reported with a warning.
pub const CARVE_WARN_FRACTION: f64 = 0.05;

/// What the support carve of an additive outcome did (GEN-21), measured on the sampled field
/// of the density grid (preserve cells left out when exact preserves are given).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CarveReport {
    /// Material volume of the smoothed density field before the carve, mm³.
    pub design_volume: f64,
    /// Volume the carve removed, mm³ (also when it was undone).
    pub removed: f64,
    /// The carve removed more than [`CARVE_REVERT_FRACTION`] and was undone.
    pub reverted: bool,
}

impl CarveReport {
    /// `removed / design_volume` (0 for no material).
    pub fn removed_fraction(&self) -> f64 {
        if self.design_volume > 0.0 {
            self.removed / self.design_volume
        } else {
            0.0
        }
    }

    /// A user-facing warning when the carve was undone or removed more than
    /// [`CARVE_WARN_FRACTION`] of the material; `None` otherwise.
    pub fn warning(&self) -> Option<String> {
        let pct = 100.0 * self.removed_fraction();
        if self.reverted {
            Some(format!(
                "Keeping overhangs printable would remove {pct:.0} % of the material, so the \
                 body was converted without it; some downward faces may need support."
            ))
        } else if self.removed_fraction() > CARVE_WARN_FRACTION {
            Some(format!(
                "Keeping overhangs printable removed {pct:.1} % of the material; the body is \
                 lighter and less stiff than the outcome."
            ))
        } else {
            None
        }
    }
}

/// Options of the conversion (stored in the `gen.outcome_body` feature).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConvertOpts {
    /// Density iso level of the surface (0.5).
    pub iso: f32,
    /// Smoothing slider `0..=1`: σ = `smoothing · 1.5 h_min` (0 = none).
    pub smoothing: f64,
    /// Conversion cell size, mm; `None` = `h_min / 2`.
    pub cell_size: Option<f64>,
    /// Smooth-union radius between the outcome and the exact preserves, mm; `None` = `h_min`.
    pub blend: Option<f64>,
    /// GEN-21: the outcome's build direction and overhang angle (additive studies,
    /// [`ConvertOpts::for_method`]); `None` = plain GEN-07 conversion. Not written when `None`,
    /// so options stored before GEN-21 read and write unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overhang: Option<OverhangLimit>,
}

impl Default for ConvertOpts {
    fn default() -> Self {
        ConvertOpts {
            iso: 0.5,
            smoothing: DEFAULT_SMOOTHING,
            cell_size: None,
            blend: None,
            overhang: None,
        }
    }
}

impl ConvertOpts {
    /// Checks the ranges: `0 < iso < 1`, `0 ≤ smoothing ≤ 1`, a positive finite cell size and
    /// a finite blend `≥ 0`.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] naming the field.
    pub fn validate(&self) -> Result<(), TopoptError> {
        let bad = |m: String| Err(TopoptError::Invalid(m));
        if !(self.iso.is_finite() && self.iso > 0.0 && self.iso < 1.0) {
            return bad(format!(
                "conversion iso level {} (must be in 0..1)",
                self.iso
            ));
        }
        if !(self.smoothing.is_finite() && (0.0..=1.0).contains(&self.smoothing)) {
            return bad(format!(
                "conversion smoothing {} (must be in 0..=1)",
                self.smoothing
            ));
        }
        if let Some(c) = self.cell_size
            && !(c.is_finite() && c > 0.0)
        {
            return bad(format!("conversion cell size {c} (must be positive)"));
        }
        if let Some(b) = self.blend
            && !(b.is_finite() && b >= 0.0)
        {
            return bad(format!("conversion blend {b} (must be ≥ 0)"));
        }
        if let Some(o) = self.overhang {
            let deg = o.overhang.to_degrees();
            if !(deg.is_finite() && (MIN_OVERHANG_DEG..=MAX_OVERHANG_DEG).contains(&deg)) {
                return bad(format!(
                    "conversion overhang angle {deg:.1}° (must be in \
                     {MIN_OVERHANG_DEG}°..{MAX_OVERHANG_DEG}°)"
                ));
            }
        }
        Ok(())
    }

    /// These options for an outcome of a study with `method`: [`ConvertOpts::overhang`] is the
    /// method's build direction and angle for `Manufacturing::Additive`, `None` otherwise.
    #[must_use]
    pub fn for_method(mut self, method: &Manufacturing) -> ConvertOpts {
        self.overhang = method
            .build()
            .map(|(build, overhang)| OverhangLimit { build, overhang });
        self
    }

    /// The conversion cell size for an outcome on `frame`: [`ConvertOpts::cell_size`], else
    /// `h_min / 2`, or for a layered outcome ([`ConvertOpts::layered`]) the finest of
    /// `h_min / 4`, `h_min / 3`, `h_min / 2` whose grid stays within [`LAYERED_MAX_SAMPLES`].
    pub fn cell_for(&self, frame: &GridFrame) -> f64 {
        if let Some(c) = self.cell_size {
            return c;
        }
        let h = frame.h_min();
        if self.layered(frame).is_none() {
            return 0.5 * h;
        }
        let sigma = self.sigma_for(frame);
        LAYERED_CELL_FRACTIONS
            .iter()
            .map(|f| f * h)
            .find(|&c| sample_count(frame, c, sigma) <= LAYERED_MAX_SAMPLES as f64)
            .unwrap_or(0.5 * h)
    }

    /// The preserve blend radius for an outcome on `frame`.
    pub fn blend_for(&self, frame: &GridFrame) -> f64 {
        self.blend.unwrap_or(frame.h_min())
    }

    /// σ of the smoothing for an outcome on `frame`, mm: `smoothing · 1.5 h_min`, scaled by
    /// [`LAYERED_SMOOTHING_SCALE`] for a layered outcome.
    pub fn sigma_for(&self, frame: &GridFrame) -> f64 {
        let scale = if self.layered(frame).is_some() {
            LAYERED_SMOOTHING_SCALE
        } else {
            1.0
        };
        scale * self.smoothing * MAX_SMOOTHING_VOXELS * frame.h_min()
    }

    /// GEN-22: the overhang limit if the outcome on `frame` is *layered*: additive
    /// ([`ConvertOpts::overhang`]) with voxels taller or flatter along the build axis than in
    /// the plane (`h_build = h tan α`, α ≠ 45°). Such outcomes convert with the layer-sheared
    /// resampling, exact redistancing and carve, a finer default cell and less smoothing
    /// (module docs); cubic additive voxels (45°) keep the GEN-21 conversion.
    pub fn layered(&self, frame: &GridFrame) -> Option<OverhangLimit> {
        let limit = self.overhang?;
        let a = limit.build.axis.index();
        let plane = frame.h[(a + 1) % 3].min(frame.h[(a + 2) % 3]);
        ((frame.h[a] / plane - 1.0).abs() > LAYERED_ASPECT_TOLERANCE).then_some(limit)
    }
}

/// GEN-22: voxels whose build-axis size differs from the in-plane size by more than this
/// (relative) make an additive outcome layered ([`ConvertOpts::layered`]).
pub const LAYERED_ASPECT_TOLERANCE: f64 = 1e-6;
/// GEN-22: default conversion cells of a layered outcome, finest first, in voxels (`h_min`):
/// the sampled distance rounds every concave crease (gable ridges, hips) over about a cell, and
/// at α > 45° those strips are a large share of the downward area at `h_min / 2`.
pub const LAYERED_CELL_FRACTIONS: [f64; 3] = [0.25, 1.0 / 3.0, 0.5];
/// GEN-22: most samples of a layered outcome's default conversion grid; a larger outcome takes
/// the next coarser of [`LAYERED_CELL_FRACTIONS`].
pub const LAYERED_MAX_SAMPLES: usize = 24_000_000;
/// GEN-22: smoothing of a layered outcome relative to [`ConvertOpts::sigma_for`]'s
/// `smoothing · 1.5 h_min`: its α-steep members are often one voxel thin, which the default
/// σ = 0.75 h_min erodes until the carve takes them.
pub const LAYERED_SMOOTHING_SCALE: f64 = 1.0 / 3.0;

/// Samples of the conversion grid of an outcome on `frame` at cell `c` (as `Samples::plan`).
fn sample_count(frame: &GridFrame, c: f64, sigma: f64) -> f64 {
    let b = frame.bounds();
    let reach = BAND_CELLS * c + 3.0 * sigma + 2.0 * c;
    let pad = (reach / c).ceil() + 1.0;
    (0..3)
        .map(|a| ((b.max[a] - b.min[a]) / c - 1e-9).ceil().max(1.0) + 1.0 + 2.0 * pad)
        .product()
}

fn mesh_err(e: amg_mesh::MeshError) -> TopoptError {
    if matches!(e, amg_mesh::MeshError::Cancelled) {
        TopoptError::Cancelled
    } else {
        TopoptError::Convert(e.to_string())
    }
}

fn implicit_err(e: ImplicitError) -> TopoptError {
    if e.is_cancelled() {
        TopoptError::Cancelled
    } else {
        TopoptError::Convert(e.to_string())
    }
}

/// Density → redistanced, smoothed [`SampledGrid`] → `(offset(G) ∪_blend preserves) −
/// (obstacles ⊕ offset)` (module docs). `preserves` and `obstacles` are the bodies the outcome
/// was voxelised from (their `MeshSdf`s and offsets); with no preserves the preserve cells stay
/// in the density grid.
///
/// # Errors
/// [`TopoptError::Invalid`] for bad options, an outcome whose arrays do not match its frame,
/// or a conversion grid above [`MAX_SAMPLES`]; [`TopoptError::Convert`] if no material is
/// left (nothing above the iso level and no preserve) or the graph is refused;
/// [`TopoptError::Cancelled`].
pub fn outcome_sdf(
    o: &Outcome,
    preserves: &[SpaceBody],
    obstacles: &[SpaceBody],
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<SdfGraph, TopoptError> {
    outcome_sdf_with_report(o, preserves, obstacles, opts, ctx).map(|(g, _)| g)
}

/// [`outcome_sdf`] that also returns what the support carve of an additive outcome did
/// (`None` without [`ConvertOpts::overhang`]).
///
/// # Errors
/// As [`outcome_sdf`].
pub fn outcome_sdf_with_report(
    o: &Outcome,
    preserves: &[SpaceBody],
    obstacles: &[SpaceBody],
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<(SdfGraph, Option<CarveReport>), TopoptError> {
    let (grid, carve) =
        outcome_grid_with_report(o, !preserves.is_empty(), opts, &ctx.sub(0.0, 0.9))?;
    let frame = &o.frame;
    let c = opts.cell_for(frame);
    let blend = opts.blend_for(frame);
    let bridge = BRIDGE_VOXELS * frame.h_min();
    if grid.range().lo >= 0.0 && preserves.is_empty() {
        return Err(TopoptError::Convert(format!(
            "the outcome has no material above density {}",
            opts.iso
        )));
    }
    let mut gb = GraphBuilder::new();
    let add = |gb: &mut GraphBuilder, n: Node| gb.add(n).map_err(implicit_err);
    let grid_id = add(&mut gb, Node::Grid(Arc::new(grid)))?;
    let mut body = grid_id;
    if !preserves.is_empty() {
        let p = body_union(&mut gb, preserves, bridge + blend + 2.0 * c)?;
        let field = add(&mut gb, Node::Field(FieldNode::Distance { sdf: p }))?;
        let grown = add(
            &mut gb,
            Node::Offset {
                child: grid_id,
                distance: Scalar::Field {
                    field,
                    ramp: Ramp {
                        input: [0.0, bridge],
                        output: [bridge, 0.0],
                        curve: RampCurve::Linear,
                    },
                },
            },
        )?;
        body = add(
            &mut gb,
            Node::Bool {
                op: BoolOp::Union,
                a: grown,
                b: p,
                blend,
            },
        )?;
    }
    if !obstacles.is_empty() {
        let ob = body_union(&mut gb, obstacles, 2.0 * c)?;
        body = add(
            &mut gb,
            Node::Bool {
                op: BoolOp::Difference,
                a: body,
                b: ob,
                blend: 0.0,
            },
        )?;
    }
    ctx.checkpoint()?;
    let g = gb.finish(body).map_err(implicit_err)?;
    ctx.progress_msg(1.0, "outcome SDF ready");
    Ok((g, carve))
}

/// Sharp union of `bodies`, each grown by its offset; every mesh SDF's band is widened to at
/// least `offset + margin` so the clamp never reaches the region the graph looks at.
fn body_union(
    gb: &mut GraphBuilder,
    bodies: &[SpaceBody],
    margin: f64,
) -> Result<NodeId, TopoptError> {
    let mut union: Option<NodeId> = None;
    for b in bodies {
        if !(b.offset.is_finite() && b.offset >= 0.0) {
            return Err(TopoptError::Invalid(format!(
                "body `{}` has offset {} (must be finite and ≥ 0)",
                b.label, b.offset
            )));
        }
        let band = b.offset + margin;
        let sdf = if b.sdf.band() >= band {
            Arc::clone(&b.sdf)
        } else {
            Arc::new(MeshSdf::new(Arc::clone(b.sdf.spatial()), band))
        };
        let mut id = gb.add(Node::MeshSdf(sdf)).map_err(implicit_err)?;
        if b.offset > 0.0 {
            id = gb
                .add(Node::Offset {
                    child: id,
                    distance: Scalar::Const(b.offset),
                })
                .map_err(implicit_err)?;
        }
        union = Some(match union {
            None => id,
            Some(u) => gb
                .add(Node::Bool {
                    op: BoolOp::Union,
                    a: u,
                    b: id,
                    blend: 0.0,
                })
                .map_err(implicit_err)?,
        });
    }
    union.ok_or_else(|| TopoptError::Invalid("no bodies".to_owned()))
}

/// The redistanced (and smoothed) density grid alone, steps 1–4 of the module docs: signed
/// distance to the `iso` surface of the outcome's density, negative inside, on a cubic grid of
/// [`ConvertOpts::cell_for`] that covers the outcome grid plus the band and smoothing margin.
/// `without_preserve_cells` leaves preserve cells out (they become empty), as
/// [`outcome_sdf`] does when exact preserve bodies are given.
///
/// # Errors
/// As [`outcome_sdf`] (no material is not an error here: the grid is then all outside).
pub fn outcome_grid(
    o: &Outcome,
    without_preserve_cells: bool,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<SampledGrid, TopoptError> {
    outcome_grid_with_report(o, without_preserve_cells, opts, ctx).map(|(g, _)| g)
}

/// [`outcome_grid`] that also returns what the support carve of an additive outcome did
/// (`None` without [`ConvertOpts::overhang`]).
///
/// # Errors
/// As [`outcome_grid`].
pub fn outcome_grid_with_report(
    o: &Outcome,
    without_preserve_cells: bool,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<(SampledGrid, Option<CarveReport>), TopoptError> {
    opts.validate()?;
    let frame = &o.frame;
    let n_elem = frame.elem_count();
    if o.xbar.len() != n_elem || o.cells.len() != n_elem || n_elem == 0 {
        return Err(TopoptError::Invalid(format!(
            "outcome has {} densities and {} cells for {} elements",
            o.xbar.len(),
            o.cells.len(),
            n_elem
        )));
    }
    if !frame.h.iter().all(|h| h.is_finite() && *h > 0.0) {
        return Err(TopoptError::Invalid(format!(
            "outcome cell size {:?}",
            frame.h
        )));
    }
    let c = opts.cell_for(frame);
    let sigma = opts.sigma_for(frame);
    let band = BAND_CELLS * c;
    // Distances are needed up to the band plus the smoothing kernel's reach.
    let reach = band + 3.0 * sigma + 2.0 * c;
    let s = Samples::plan(frame, c, reach)?;
    ctx.progress_msg(0.0, "resampling the density");

    // ── 1. resample ──
    let density: Vec<f32> = (0..n_elem)
        .into_par_iter()
        .with_min_len(8192)
        .map(|e| match o.cells[e] {
            Cell::Design => o.xbar[e],
            Cell::Preserve if !without_preserve_cells => o.xbar[e],
            _ => 0.0,
        })
        .collect();
    let iso = opts.iso;
    let layered = opts.layered(frame);
    let shear = layered.map(|limit| {
        let anchor: Option<Vec<bool>> =
            without_preserve_cells.then(|| o.cells.iter().map(|c| *c == Cell::Preserve).collect());
        shear::ShearLayers::new(frame, &density, anchor.as_deref(), limit.build.axis.index())
    });
    let mut phi = vec![0.0f32; s.len()];
    let slab = s.dims[0] * s.dims[1];
    phi.par_chunks_mut(slab)
        .enumerate()
        .try_for_each(|(k, out)| -> Result<(), TopoptError> {
            ctx.checkpoint()?;
            for j in 0..s.dims[1] {
                for i in 0..s.dims[0] {
                    let p = s.point([i, j, k]);
                    out[i + s.dims[0] * j] = iso
                        - shear
                            .as_ref()
                            .map_or_else(|| density_at(frame, &density, p), |sh| sh.at(p));
                }
            }
            Ok(())
        })?;
    drop(density);
    drop(shear);
    ctx.progress(0.15);

    // ── 2. redistance ──
    ctx.progress_msg(0.15, "redistancing");
    let precise = layered.is_some();
    let mut dist = if precise {
        s.interface_distances_grad(&phi)
    } else {
        s.interface_distances(&phi)
    };
    ctx.progress(0.25);
    s.fast_sweep(&mut dist, reach, &ctx.sub(0.25, 0.65))?;
    phi.par_iter_mut()
        .zip(dist.par_iter())
        .with_min_len(8192)
        .for_each(|(p, &d)| *p = if *p < 0.0 { -d } else { d });
    drop(dist);

    // ── 3. smooth, keeping the volume ──
    if sigma > 0.0 {
        ctx.progress_msg(0.65, "smoothing");
        let before = s.volume(&phi, &s.grad_norm(&phi), 0.0);
        s.gaussian(&mut phi, sigma, &ctx.sub(0.65, 0.8))?;
        let grad = s.grad_norm(&phi);
        let shift = s.volume_shift(&phi, &grad, before, sigma.max(c));
        drop(grad);
        #[allow(clippy::cast_possible_truncation, reason = "shift ≤ σ, mm")]
        let shift = shift as f32;
        if shift != 0.0 {
            phi.par_iter_mut()
                .with_min_len(8192)
                .for_each(|p| *p -= shift);
        }
    }
    ctx.checkpoint()?;

    // ── 3b. additive: support carve, then redistance (GEN-21) ──
    let mut carve = None;
    if let Some(limit) = opts.overhang {
        ctx.progress_msg(0.8, "keeping overhangs printable");
        let before = s.volume(&phi, &s.grad_norm(&phi), 0.0);
        let plain = phi.clone();
        let support = without_preserve_cells
            .then(|| s.preserve_support(o, iso))
            .flatten();
        s.support_carve(
            &mut phi,
            support.as_deref(),
            frame,
            limit,
            precise,
            &ctx.sub(0.8, 0.82),
        )?;
        drop(support);
        let mut dist = if precise {
            s.interface_distances_grad(&phi)
        } else {
            s.interface_distances(&phi)
        };
        s.fast_sweep(&mut dist, reach, &ctx.sub(0.82, 0.84))?;
        phi.par_iter_mut()
            .zip(dist.par_iter())
            .with_min_len(8192)
            .for_each(|(p, &d)| *p = if *p < 0.0 { -d } else { d });
        drop(dist);
        let after = s.volume(&phi, &s.grad_norm(&phi), 0.0);
        let mut report = CarveReport {
            design_volume: before,
            removed: (before - after).max(0.0),
            reverted: false,
        };
        if report.removed_fraction() > CARVE_REVERT_FRACTION {
            phi = plain;
            report.reverted = true;
        }
        carve = Some(report);
    }

    // ── 4. grid ──
    ctx.progress_msg(0.85, "building the distance grid");
    #[allow(clippy::cast_possible_truncation, reason = "band of a few mm in f32")]
    let b = band as f32;
    phi.par_iter_mut()
        .with_min_len(8192)
        .for_each(|p| *p = p.clamp(-b, b));
    let dims = s.dims.map(|d| u32::try_from(d).unwrap_or(u32::MAX));
    let g = SampledGrid::from_dense(s.origin, c, dims, &phi, GridKind::Distance)
        .map_err(implicit_err)?;
    ctx.progress(1.0);
    Ok((g, carve))
}

/// Trilinear density at `p` from cell-centred values; 0 outside the grid.
fn density_at(f: &GridFrame, density: &[f32], p: Point3) -> f32 {
    let mut i0 = [0i64; 3];
    let mut t = [0.0f64; 3];
    for a in 0..3 {
        let u = (p[a] - f.origin[a]) / f.h[a] - 0.5;
        let fl = u.floor();
        #[allow(clippy::cast_possible_truncation, reason = "bounded sample coordinate")]
        {
            i0[a] = fl as i64;
        }
        t[a] = u - fl;
    }
    let dims = f.dims.map(i64::from);
    let (nx, ny) = (dims[0], dims[1]);
    let at = |i: i64, j: i64, k: i64| -> f64 {
        if i < 0 || j < 0 || k < 0 || i >= dims[0] || j >= dims[1] || k >= dims[2] {
            0.0
        } else {
            #[allow(
                clippy::cast_sign_loss,
                clippy::cast_possible_truncation,
                reason = "checked"
            )]
            let e = (i + nx * (j + ny * k)) as usize;
            f64::from(density[e])
        }
    };
    let [i, j, k] = i0;
    let mut v = 0.0;
    for corner in 0..8 {
        let (di, dj, dk) = (corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
        let w = (if di == 1 { t[0] } else { 1.0 - t[0] })
            * (if dj == 1 { t[1] } else { 1.0 - t[1] })
            * (if dk == 1 { t[2] } else { 1.0 - t[2] });
        if w != 0.0 {
            v += w * at(i + di, j + dj, k + dk);
        }
    }
    #[allow(clippy::cast_possible_truncation, reason = "density in 0..1")]
    let v = v as f32;
    v
}

/// The dense cubic sample grid of a conversion.
struct Samples {
    origin: Point3,
    c: f64,
    dims: [usize; 3],
}

impl Samples {
    /// Samples over the outcome grid's box grown by `reach` (plus one cell), spacing `c`.
    fn plan(frame: &GridFrame, c: f64, reach: f64) -> Result<Samples, TopoptError> {
        let b = frame.bounds();
        // Whole samples beyond the box on each side.
        let pad = (reach / c).ceil() + 1.0;
        let mut dims = [0usize; 3];
        let mut origin = b.min;
        let mut total: f64 = 1.0;
        for a in 0..3 {
            let inner = ((b.max[a] - b.min[a]) / c - 1e-9).ceil().max(1.0);
            let n = inner + 1.0 + 2.0 * pad;
            total *= n;
            if !(n.is_finite() && total <= MAX_SAMPLES as f64) {
                return Err(TopoptError::Invalid(format!(
                    "the conversion grid at cell {c} mm would exceed {MAX_SAMPLES} samples; \
                     use a larger conversion cell size"
                )));
            }
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "checked"
            )]
            {
                dims[a] = n as usize;
            }
            origin[a] = b.min[a] - pad * c;
        }
        Ok(Samples { origin, c, dims })
    }

    fn len(&self) -> usize {
        self.dims[0] * self.dims[1] * self.dims[2]
    }

    fn point(&self, ijk: [usize; 3]) -> Point3 {
        #[allow(clippy::cast_precision_loss, reason = "sample index < 2^28")]
        Point3::new(
            self.origin.x + ijk[0] as f64 * self.c,
            self.origin.y + ijk[1] as f64 * self.c,
            self.origin.z + ijk[2] as f64 * self.c,
        )
    }

    fn strides(&self) -> [usize; 3] {
        [1, self.dims[0], self.dims[0] * self.dims[1]]
    }

    /// Unsigned distances of the samples next to a sign change of `phi` (linear crossings
    /// along the axes, combined as `1 / √Σ 1/θ_a²`); `f32::INFINITY` elsewhere.
    fn interface_distances(&self, phi: &[f32]) -> Vec<f32> {
        let [nx, ny, nz] = self.dims;
        let st = self.strides();
        let c = self.c;
        let mut out = vec![f32::INFINITY; phi.len()];
        out.par_chunks_mut(nx * ny)
            .enumerate()
            .for_each(|(k, slab)| {
                for j in 0..ny {
                    for i in 0..nx {
                        let ijk = [i, j, k];
                        let idx = i + nx * (j + ny * k);
                        let p = f64::from(phi[idx]);
                        if p == 0.0 {
                            slab[i + nx * j] = 0.0;
                            continue;
                        }
                        let mut inv2 = 0.0f64;
                        let mut any = false;
                        for a in 0..3 {
                            let n = [nx, ny, nz][a];
                            let mut theta = f64::INFINITY;
                            for (ok, nb) in [
                                (ijk[a] > 0, idx.wrapping_sub(st[a])),
                                (ijk[a] + 1 < n, idx + st[a]),
                            ] {
                                if !ok {
                                    continue;
                                }
                                let q = f64::from(phi[nb]);
                                if (p < 0.0) != (q < 0.0) {
                                    theta = theta.min(c * p / (p - q));
                                }
                            }
                            if theta.is_finite() {
                                any = true;
                                if theta <= 0.0 {
                                    inv2 = f64::INFINITY;
                                } else {
                                    inv2 += 1.0 / (theta * theta);
                                }
                            }
                        }
                        if any {
                            #[allow(clippy::cast_possible_truncation, reason = "distance ≤ c")]
                            {
                                slab[i + nx * j] = (1.0 / inv2.sqrt()) as f32;
                            }
                        }
                    }
                }
            });
        out
    }

    /// GEN-22: unsigned distances of the samples next to a sign change of `phi` from the
    /// gradient, `|φ| / |∇φ|`, bounded by the axis crossings; `f32::INFINITY` elsewhere. Along an
    /// axis with a sign change the gradient component is the difference across the crossing,
    /// else the central difference. Exact for a linear `phi` whatever the slope, where
    /// [`Samples::interface_distances`] overestimates the distance (by up to `1/sin ψ`) at samples
    /// whose crossing along some axis lies beyond the neighbour, which moves the zero set by a
    /// few hundredths of a millimetre with the position of a steep face in the grid.
    fn interface_distances_grad(&self, phi: &[f32]) -> Vec<f32> {
        let [nx, ny, nz] = self.dims;
        let st = self.strides();
        let c = self.c;
        let mut out = vec![f32::INFINITY; phi.len()];
        out.par_chunks_mut(nx * ny)
            .enumerate()
            .for_each(|(k, slab)| {
                for j in 0..ny {
                    for i in 0..nx {
                        let ijk = [i, j, k];
                        let idx = i + nx * (j + ny * k);
                        let p = f64::from(phi[idx]);
                        if p == 0.0 {
                            slab[i + nx * j] = 0.0;
                            continue;
                        }
                        let mut theta_min = f64::INFINITY;
                        let mut g2 = 0.0f64;
                        for a in 0..3 {
                            let n = [nx, ny, nz][a];
                            let lo = (ijk[a] > 0).then(|| f64::from(phi[idx - st[a]]));
                            let hi = (ijk[a] + 1 < n).then(|| f64::from(phi[idx + st[a]]));
                            let mut best: Option<(f64, f64)> = None;
                            for (q, sign) in [(lo, -1.0), (hi, 1.0)] {
                                if let Some(q) = q
                                    && (p < 0.0) != (q < 0.0)
                                {
                                    let theta = c * p / (p - q);
                                    if best.is_none_or(|(t, _)| theta < t) {
                                        best = Some((theta, sign * (q - p) / c));
                                    }
                                }
                            }
                            let ga = match (best, lo, hi) {
                                (Some((theta, g)), _, _) => {
                                    theta_min = theta_min.min(theta);
                                    g
                                }
                                (None, Some(l), Some(h)) => (h - l) / (2.0 * c),
                                (None, Some(l), None) => (p - l) / c,
                                (None, None, Some(h)) => (h - p) / c,
                                (None, None, None) => 0.0,
                            };
                            g2 += ga * ga;
                        }
                        if theta_min.is_finite() {
                            let d = if g2 > 0.0 {
                                (p.abs() / g2.sqrt()).min(theta_min)
                            } else {
                                theta_min
                            };
                            #[allow(clippy::cast_possible_truncation, reason = "distance ≤ c")]
                            {
                                slab[i + nx * j] = d as f32;
                            }
                        }
                    }
                }
            });
        out
    }

    /// Fast sweeping (8 orderings, Godunov upwind) of the unsigned distance from the
    /// interface samples (finite entries, kept fixed); the rest becomes at most `cap`.
    fn fast_sweep(&self, d: &mut [f32], cap: f64, ctx: &JobCtx) -> Result<(), TopoptError> {
        let [nx, ny, nz] = self.dims;
        let fixed: Vec<bool> = d.par_iter().map(|v| v.is_finite()).collect();
        #[allow(clippy::cast_possible_truncation, reason = "cap of a few mm in f32")]
        let capf = cap as f32;
        d.par_iter_mut().for_each(|v| {
            if !v.is_finite() {
                *v = capf;
            }
        });
        let h = self.c;
        let h2 = h * h;
        let st = self.strides();
        for (n, dir) in (0..8u32).enumerate() {
            let (fi, fj, fk) = (dir & 1 == 0, dir & 2 == 0, dir & 4 == 0);
            #[allow(clippy::cast_precision_loss, reason = "progress")]
            ctx.progress(n as f32 / 8.0);
            for kk in 0..nz {
                if kk % 8 == 0 {
                    ctx.checkpoint()?;
                }
                let k = if fk { kk } else { nz - 1 - kk };
                for jj in 0..ny {
                    let j = if fj { jj } else { ny - 1 - jj };
                    let row = nx * (j + ny * k);
                    for ii in 0..nx {
                        let i = if fi { ii } else { nx - 1 - ii };
                        let idx = row + i;
                        if fixed[idx] {
                            continue;
                        }
                        let ijk = [i, j, k];
                        let mut m = [0.0f64; 3];
                        for a in 0..3 {
                            let n = [nx, ny, nz][a];
                            let lo = if ijk[a] > 0 { d[idx - st[a]] } else { capf };
                            let hi = if ijk[a] + 1 < n { d[idx + st[a]] } else { capf };
                            m[a] = f64::from(lo.min(hi));
                        }
                        let u = godunov(m, h, h2);
                        if u < f64::from(d[idx]) {
                            #[allow(clippy::cast_possible_truncation, reason = "distance")]
                            {
                                d[idx] = u as f32;
                            }
                        }
                    }
                }
            }
        }
        ctx.progress(1.0);
        Ok(())
    }

    /// Separable Gaussian of `phi` (σ in mm), clamped at the grid edges.
    fn gaussian(&self, phi: &mut [f32], sigma: f64, ctx: &JobCtx) -> Result<(), TopoptError> {
        let r = (3.0 * sigma / self.c).ceil().max(1.0);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "small"
        )]
        let r = r as usize;
        #[allow(clippy::cast_precision_loss, reason = "kernel offsets")]
        let mut w: Vec<f64> = (0..=2 * r)
            .map(|t| {
                let x = (t as f64 - r as f64) * self.c;
                (-0.5 * x * x / (sigma * sigma)).exp()
            })
            .collect();
        let sum: f64 = w.iter().sum();
        w.iter_mut().for_each(|v| *v /= sum);
        let [nx, ny, nz] = self.dims;
        let st = self.strides();
        let mut tmp = vec![0.0f32; phi.len()];
        for (a, &stride) in st.iter().enumerate() {
            ctx.checkpoint()?;
            #[allow(clippy::cast_precision_loss, reason = "progress")]
            ctx.progress(a as f32 / 3.0);
            let n = self.dims[a];
            let src: &[f32] = phi;
            // Lines along axis `a`: indexed by the other two coordinates.
            let lines: Vec<usize> = match a {
                0 => (0..ny * nz).map(|l| l * nx).collect(),
                1 => (0..nx * nz)
                    .map(|l| (l % nx) + nx * ny * (l / nx))
                    .collect(),
                _ => (0..nx * ny).collect(),
            };
            let w = &w;
            let results: Vec<(usize, Vec<f32>)> = lines
                .par_iter()
                .with_min_len(64)
                .map(|&base| {
                    let line: Vec<f64> =
                        (0..n).map(|t| f64::from(src[base + t * stride])).collect();
                    let out: Vec<f32> = (0..n)
                        .map(|t| {
                            let mut acc = 0.0;
                            for (q, wq) in w.iter().enumerate() {
                                let s = (t + q).saturating_sub(r).min(n - 1);
                                acc += wq * line[s];
                            }
                            #[allow(clippy::cast_possible_truncation, reason = "distance")]
                            let acc = acc as f32;
                            acc
                        })
                        .collect();
                    (base, out)
                })
                .collect();
            for (base, out) in results {
                for (t, v) in out.into_iter().enumerate() {
                    tmp[base + t * stride] = v;
                }
            }
            phi.copy_from_slice(&tmp);
        }
        ctx.progress(1.0);
        Ok(())
    }

    /// `|∇φ|` per sample (central differences, one-sided at the grid edges), at least 0.2.
    fn grad_norm(&self, phi: &[f32]) -> Vec<f32> {
        let [nx, ny, nz] = self.dims;
        let st = self.strides();
        let c = self.c;
        let mut out = vec![1.0f32; phi.len()];
        out.par_chunks_mut(nx * ny)
            .enumerate()
            .for_each(|(k, slab)| {
                for j in 0..ny {
                    for i in 0..nx {
                        let ijk = [i, j, k];
                        let idx = i + nx * (j + ny * k);
                        let mut g2 = 0.0f64;
                        for a in 0..3 {
                            let n = [nx, ny, nz][a];
                            let (lo, wlo) = if ijk[a] > 0 {
                                (idx - st[a], 1.0)
                            } else {
                                (idx, 0.0)
                            };
                            let (hi, whi) = if ijk[a] + 1 < n {
                                (idx + st[a], 1.0)
                            } else {
                                (idx, 0.0)
                            };
                            let span = (wlo + whi) * c;
                            if span > 0.0 {
                                let d = (f64::from(phi[hi]) - f64::from(phi[lo])) / span;
                                g2 += d * d;
                            }
                        }
                        #[allow(clippy::cast_possible_truncation, reason = "slope ~1")]
                        {
                            slab[i + nx * j] = g2.sqrt().max(0.2) as f32;
                        }
                    }
                }
            });
        out
    }

    /// Sampled volume of `phi − shift < 0`: each sample counts `clamp(½ − (φ − shift) /
    /// (c |∇φ|), 0, 1)` of its cell, a smooth estimate that varies continuously with the shift
    /// and is unbiased for planar surfaces whatever the slope of `φ` (a smoothed field is no
    /// longer a unit-slope distance near thin members).
    fn volume(&self, phi: &[f32], grad: &[f32], shift: f64) -> f64 {
        let c = self.c;
        let n = phi.len();
        let chunk = 1 << 16;
        let parts: Vec<f64> = (0..n.div_ceil(chunk))
            .into_par_iter()
            .map(|p| {
                let r = p * chunk..((p + 1) * chunk).min(n);
                phi[r.clone()]
                    .iter()
                    .zip(&grad[r])
                    .map(|(&v, &g)| {
                        (0.5 - (f64::from(v) - shift) / (c * f64::from(g))).clamp(0.0, 1.0)
                    })
                    .sum::<f64>()
            })
            .collect();
        parts.iter().sum::<f64>() * c * c * c
    }

    /// The shift `t` (|t| ≤ `limit`) with `volume(phi, t) = target`, by bisection.
    fn volume_shift(&self, phi: &[f32], grad: &[f32], target: f64, limit: f64) -> f64 {
        let (mut lo, mut hi) = (-limit, limit);
        if self.volume(phi, grad, lo) >= target {
            return lo;
        }
        if self.volume(phi, grad, hi) <= target {
            return hi;
        }
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if self.volume(phi, grad, mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }
}

impl Samples {
    /// GEN-21: a support field of the preserve cells (`(iso − ρ_P) · h_min`, `ρ_P` the
    /// trilinear density of the preserve cells alone; negative inside, distance-like near the
    /// surface), or `None` if the outcome has no preserve cell. Used when the preserve cells
    /// are left out of the density grid: material standing on a preserve is supported.
    fn preserve_support(&self, o: &Outcome, iso: f32) -> Option<Vec<f32>> {
        if !o.cells.contains(&Cell::Preserve) {
            return None;
        }
        let frame = &o.frame;
        let density: Vec<f32> = o
            .cells
            .iter()
            .map(|c| if *c == Cell::Preserve { 1.0 } else { 0.0 })
            .collect();
        #[allow(clippy::cast_possible_truncation, reason = "cell size in f32")]
        let h = frame.h_min() as f32;
        let mut out = vec![0.0f32; self.len()];
        let slab = self.dims[0] * self.dims[1];
        out.par_chunks_mut(slab).enumerate().for_each(|(k, o)| {
            for j in 0..self.dims[1] {
                for i in 0..self.dims[0] {
                    let p = self.point([i, j, k]);
                    o[i + self.dims[0] * j] = (iso - density_at(frame, &density, p)) * h;
                }
            }
        });
        Some(out)
    }

    /// GEN-21 support carve of the signed distance `phi` (negative inside) for build direction
    /// and angle `limit`: a sweep over the sample layers from the build plate. The layers within
    /// the outcome's first voxel layer (and the margin beyond the plate) stay; every later
    /// layer becomes `ψ = min(max(φ, S), φ + depth)`, where `S` is the layer below
    /// (`min(ψ, support)`) dilated in the plane by `r = c / tan(α + margin)` (first-order
    /// upwind steps of at most `c/2`, the monotone limit): material is kept only where material
    /// of the layer below lies within `r`, i.e. where the underside is at least
    /// `α + margin` steep, and never cut deeper than [`OVERHANG_CARVE_DEPTH`]`· h_min`. The
    /// result has the right zero set but is no longer a distance (redistance it).
    ///
    /// `exact` (GEN-22, layered outcomes): the dilation is exact instead: the layer below is
    /// redistanced in its plane (`layer::layer_signed_distance`) and `r` subtracted. The upwind
    /// steps fall about 5 % short of `r` on curved contours, and on a member exactly at α
    /// that shortfall never recovers: the carve lags further behind every layer.
    fn support_carve(
        &self,
        phi: &mut [f32],
        support: Option<&[f32]>,
        frame: &GridFrame,
        limit: OverhangLimit,
        exact: bool,
        ctx: &JobCtx,
    ) -> Result<(), TopoptError> {
        let a = limit.build.axis.index();
        let (u, v) = match a {
            0 => (1, 2),
            1 => (0, 2),
            _ => (0, 1),
        };
        let st = self.strides();
        let (nu, nv, na) = (self.dims[u], self.dims[v], self.dims[a]);
        let n = nu * nv;
        let c = self.c;
        let angle = (limit.overhang.to_degrees() + OVERHANG_MARGIN_DEG).min(89.0);
        let r = c / angle.to_radians().tan();
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "a few steps"
        )]
        let steps = (r / (0.5 * c)).ceil().max(1.0) as usize;
        #[allow(clippy::cast_precision_loss, reason = "a few steps")]
        let k_step = r / steps as f64 / c;
        #[allow(clippy::cast_possible_truncation, reason = "a few mm in f32")]
        let depth = (OVERHANG_CARVE_DEPTH * frame.h_min()) as f32;
        // In-plane distances are needed as far as the deepest cut reaches.
        let cap = f64::from(depth) + r + 2.0 * c;
        // Layers (counted from the plate side) that stay: up to the top of the first voxel
        // layer of the outcome grid.
        let fb = frame.bounds();
        let plate_dist = if limit.build.positive {
            fb.min[a] + frame.h[a] - self.origin[a]
        } else {
            #[allow(clippy::cast_precision_loss, reason = "sample index < 2^28")]
            let top = self.origin[a] + (na - 1) as f64 * c;
            top - (fb.max[a] - frame.h[a])
        };
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "bounded layer count"
        )]
        let plate = ((plate_dist / c + 1e-9).floor().max(0.0) as usize + 1).min(na);
        let layer = |t: usize| if limit.build.positive { t } else { na - 1 - t };
        let at = |l: usize, k: usize| l * st[a] + (k % nu) * st[u] + (k / nu) * st[v];
        let mut below = vec![0.0f32; n];
        let mut tmp = vec![0.0f32; n];
        for t in plate..na {
            if t % 8 == 0 {
                ctx.checkpoint()?;
                #[allow(clippy::cast_precision_loss, reason = "progress")]
                ctx.progress(t as f32 / na as f32);
            }
            let (lb, l) = (layer(t - 1), layer(t));
            {
                let src: &[f32] = phi;
                below
                    .par_iter_mut()
                    .enumerate()
                    .with_min_len(4096)
                    .for_each(|(k, o)| {
                        let i = at(lb, k);
                        *o = support.map_or(src[i], |s| src[i].min(s[i]));
                    });
            }
            if exact {
                #[allow(clippy::cast_possible_truncation, reason = "distance")]
                let rf = r as f32;
                below = layer::layer_signed_distance(&below, nu, nv, c, cap)
                    .into_iter()
                    .map(|d| d - rf)
                    .collect();
                carve_layer(phi, &below, |k| at(l, k), depth);
                continue;
            }
            for _ in 0..steps {
                let b = &below;
                tmp.par_iter_mut()
                    .enumerate()
                    .with_min_len(4096)
                    .for_each(|(k, o)| {
                        let (iu, iv) = (k % nu, k / nu);
                        let c0 = f64::from(b[k]);
                        let side = |lo: Option<usize>, hi: Option<usize>| {
                            let m = lo
                                .map_or(c0, |i| f64::from(b[i]))
                                .min(hi.map_or(c0, |i| f64::from(b[i])));
                            (c0 - m).max(0.0)
                        };
                        let gu = side((iu > 0).then(|| k - 1), (iu + 1 < nu).then(|| k + 1));
                        let gv = side((iv > 0).then(|| k - nu), (iv + 1 < nv).then(|| k + nu));
                        #[allow(clippy::cast_possible_truncation, reason = "distance")]
                        {
                            *o = (c0 - k_step * (gu * gu + gv * gv).sqrt()) as f32;
                        }
                    });
                std::mem::swap(&mut below, &mut tmp);
            }
            carve_layer(phi, &below, |k| at(l, k), depth);
        }
        ctx.progress(1.0);
        Ok(())
    }
}

/// One layer of [`Samples::support_carve`]: `ψ = min(max(φ, S), φ + depth)` with `S` the
/// dilated layer below; `at` maps a layer index to the sample index.
fn carve_layer(phi: &mut [f32], below: &[f32], at: impl Fn(usize) -> usize, depth: f32) {
    for (k, &sv) in below.iter().enumerate() {
        let i = at(k);
        let f = phi[i];
        phi[i] = f.max(sv).min(f + depth);
    }
}

/// Godunov update of `|∇u| = 1` from the smallest neighbour per axis.
fn godunov(mut m: [f64; 3], h: f64, h2: f64) -> f64 {
    m.sort_by(f64::total_cmp);
    let [a, b, c] = m;
    let mut u = a + h;
    if u > b {
        let disc = 2.0 * h2 - (a - b) * (a - b);
        u = 0.5 * (a + b + disc.max(0.0).sqrt());
        if u > c {
            let s = a + b + c;
            let disc = s * s - 3.0 * (a * a + b * b + c * c - h2);
            u = (s + disc.max(0.0).sqrt()) / 3.0;
        }
    }
    u
}

/// The cell size of the first sampled grid in `g` (the conversion cell of an
/// [`outcome_sdf`] graph).
pub fn grid_cell_size(g: &SdfGraph) -> Option<f64> {
    g.nodes().iter().find_map(|n| match n {
        Node::Grid(s) => Some(s.cell_size()),
        _ => None,
    })
}

/// True if `g` has nodes the GPU sampler cannot run (mesh SDFs, CPU-only fields).
fn needs_cpu(g: &SdfGraph) -> bool {
    g.nodes()
        .iter()
        .any(|n| matches!(n, Node::MeshSdf(_) | Node::Field(_) | Node::Lattice(_)))
}

/// `to_mesh` (IMP-04) of an [`outcome_sdf`] graph at the conversion cell size
/// ([`ConvertOpts::cell_size`], else the graph's grid cell), sharp features on, decimated to half
/// a cell (`0.25 h_min` at the default cell). Closed, oriented and manifold. The GPU samples only
/// graphs without mesh SDFs (the exact preserve and obstacle faces need the f64 CPU path).
///
/// `preserves` are the preserve bodies the graph was built with (empty for none). Within
/// [`PRESERVE_DECIMATE_BAND`] cells of them the decimation keeps the surface within
/// [`PRESERVE_DECIMATE_TOLERANCE`] instead of half a cell, so the junction fillets do not
/// spill onto the preserved faces (their flat parts still decimate fully).
///
/// # Errors
/// [`TopoptError::Invalid`] if no cell size is known; [`TopoptError::Convert`] for meshing
/// errors; [`TopoptError::Cancelled`].
pub fn outcome_mesh(
    g: &SdfGraph,
    preserves: &[SpaceBody],
    opts: &ConvertOpts,
    gpu: Option<&GpuEvaluator>,
    ctx: &JobCtx,
) -> Result<(IndexedMesh, MeshReport), TopoptError> {
    opts.validate()?;
    let c = opts
        .cell_size
        .or_else(|| grid_cell_size(g))
        .ok_or_else(|| TopoptError::Invalid("no conversion cell size".to_owned()))?;
    let tol = 0.5 * c;
    let mut mo = MeshOpts::new(c);
    // With preserves or an overhang limit the decimation runs here (preserve-aware filter,
    // overhang check), else in IMP-04.
    let own_decimation = !preserves.is_empty() || opts.overhang.is_some();
    mo.decimate_tolerance = (!own_decimation).then_some(tol);
    mo.backend = if gpu.is_none() || needs_cpu(g) {
        ImplicitBackend::Cpu
    } else {
        ImplicitBackend::Auto
    };
    let gpu = if mo.backend == ImplicitBackend::Cpu {
        None
    } else {
        gpu
    };
    let share = if own_decimation { 0.8 } else { 1.0 };
    let (mesh, mut report) = to_mesh(g, &mo, gpu, &ctx.sub(0.0, share)).map_err(implicit_err)?;
    if !own_decimation || mesh.tris.is_empty() {
        return Ok((mesh, report));
    }
    let t0 = std::time::Instant::now();
    let overhang = opts
        .overhang
        .map(|limit| OverhangCheck::new(&mesh, limit, c));
    let mesh = decimate_near_preserves(
        g,
        preserves,
        mesh,
        c,
        tol,
        overhang,
        &mut report,
        &ctx.sub(0.8, 0.95),
    )?;
    // GEN-21: the carved ridges are sharp creases, where IMP-04's repair can leave a few sliver
    // faces crossing; refill them locally (MESH-21), keeping the result only if it has fewer
    // crossings and stays closed and outward.
    let mesh = if opts.overhang.is_some() && report.self_intersections > 0 {
        ctx.checkpoint()?;
        let (m, r) = remove_self_intersections_with(
            &mesh,
            &RemoveSelfIntersectionsOpts::default(),
            &ctx.sub(0.95, 1.0),
        )
        .map_err(mesh_err)?;
        let check = AnalyzeOpts {
            unwelded_tolerance: 0.0,
            ..AnalyzeOpts::default()
        };
        let a = analyze(&m, &check, ctx).map_err(mesh_err)?;
        if r.pairs_after < r.pairs_before && a.is_watertight() && !a.is_inverted {
            report.self_intersections = r.pairs_after;
            m
        } else {
            mesh
        }
    } else {
        mesh
    };
    let dt = t0.elapsed().as_secs_f64();
    report.decimation_seconds = dt;
    report.seconds += dt;
    report.triangles = mesh.tris.len();
    Ok((mesh, report))
}

/// Within this many conversion cells of a preserve body the decimation tolerance is
/// [`PRESERVE_DECIMATE_TOLERANCE`]. Half a cell catches the triangles that would span a
/// junction fillet's edge and the flat face (a quarter does not: preserve faces 0.093 mm off
/// on the GEN-07 cantilever); a whole cell only adds triangles.
pub const PRESERVE_DECIMATE_BAND: f64 = 0.5;

/// Largest `|f|` (mm) a decimation collapse may leave at its tested points (moved vertex,
/// edge midpoints, face centroids) within [`PRESERVE_DECIMATE_BAND`] of a preserve body.
/// Elsewhere it is IMP-04's `DECIMATE_POINT_FRACTION · c/2`. The undecimated junction
/// fillet already ends within 0.037 mm of the face (cantilever, h = 1); 0.01 mm keeps the
/// decimated faces within 0.05 mm (0.042 mm), 0.02 mm would leave 0.049 mm.
pub const PRESERVE_DECIMATE_TOLERANCE: f64 = 0.01;

/// MESH-07 chunked decimation of the raw mesh (the IMP-04 step, `amg_implicit::meshing`), with
/// a filter whose tolerance is [`PRESERVE_DECIMATE_TOLERANCE`] near the preserves. Keeps the
/// raw mesh if the result is not watertight.
#[allow(clippy::too_many_arguments, reason = "internal step of outcome_mesh")]
fn decimate_near_preserves(
    g: &SdfGraph,
    preserves: &[SpaceBody],
    mesh: IndexedMesh,
    c: f64,
    tol: f64,
    overhang: Option<OverhangCheck>,
    report: &mut MeshReport,
    ctx: &JobCtx,
) -> Result<IndexedMesh, TopoptError> {
    ctx.checkpoint()?;
    let point_tol = amg_implicit::meshing::DECIMATE_POINT_FRACTION * tol;
    let band = PRESERVE_DECIMATE_BAND * c;
    let gb = g.bounds();
    let filter = PreserveAwareBound {
        g,
        domain: Aabb3::new(gb.min - Vec3::splat(2.0 * c), gb.max + Vec3::splat(2.0 * c)),
        near: preserves
            .iter()
            .map(|b| {
                let r = band + b.offset;
                (
                    Aabb3::new(b.bounds.min - Vec3::splat(r), b.bounds.max + Vec3::splat(r)),
                    b,
                    r,
                )
            })
            .collect(),
        tol: point_tol,
        fine: PRESERVE_DECIMATE_TOLERANCE.min(point_tol),
        overhang,
    };
    // Faces that still intersect (after IMP-04's repair) stay as they are.
    let protected = if report.self_intersections > 0 {
        let spatial = MeshSpatial::build(Arc::new(mesh.clone()), &BvhOpts::default(), ctx)
            .map_err(mesh_err)?;
        let pairs =
            self_intersections(&spatial, &SelfIntersectOpts::default(), ctx).map_err(mesh_err)?;
        let mut keep = vec![false; mesh.tris.len()];
        for f in pairs.iter().flatten() {
            keep[f.0 as usize] = true;
        }
        Some(keep)
    } else {
        None
    };
    let dopts = ChunkedDecimateOpts::new(
        DecimateOpts {
            target: DecimateTarget::MaxError(point_tol),
            preserve_group_borders: false,
            preserve_attributes: false,
            protected_faces: protected,
            ..DecimateOpts::default()
        },
        amg_implicit::meshing::DECIMATE_CHUNK_CELLS * c,
    );
    let (dm, drep) = decimate_chunked(&mesh, &dopts, Some(&filter), ctx).map_err(mesh_err)?;
    let check = AnalyzeOpts {
        unwelded_tolerance: 0.0,
        ..AnalyzeOpts::default()
    };
    let a = analyze(&dm, &check, ctx).map_err(mesh_err)?;
    if a.is_watertight() && !a.is_inverted {
        report.self_intersections = drep.self_intersections.unwrap_or(report.self_intersections);
        report.decimated_to = Some(tol);
        report.decimation_reverted_chunks = drep.reverted_chunks;
        Ok(dm)
    } else {
        Ok(mesh)
    }
}

/// The decimation filter of [`decimate_near_preserves`]: IMP-04's level-set bound (the moved
/// vertex stays in the domain; `|f|` stays within the tolerance at it, at the midpoints of the
/// edges from it and at the centroids of its faces), with the tolerance `fine` at points within
/// the band of a preserve body.
struct PreserveAwareBound<'a> {
    g: &'a SdfGraph,
    domain: Aabb3,
    /// Per preserve: bounds grown by the reach, the body, the reach (band + offset).
    near: Vec<(Aabb3, &'a SpaceBody, f64)>,
    tol: f64,
    fine: f64,
    /// GEN-21: additive outcomes refuse collapses that leave an overhang face.
    overhang: Option<OverhangCheck>,
}

impl PreserveAwareBound<'_> {
    fn near_preserve(&self, p: Point3) -> bool {
        self.near.iter().any(|(bb, b, r)| {
            p.cmpge(bb.min).all()
                && p.cmple(bb.max).all()
                && b.sdf
                    .spatial()
                    .closest_point(p, *r)
                    .is_some_and(|cp| cp.dist_sq <= r * r)
        })
    }

    fn tol_at(&self, p: Point3) -> f64 {
        if self.near_preserve(p) {
            self.fine
        } else {
            self.tol
        }
    }

    fn ok(&self, p: Point3) -> bool {
        self.g.eval(p).abs() <= self.tol_at(p)
    }
}

impl CollapseFilter for PreserveAwareBound<'_> {
    fn accept(&self, p: Point3, ring: &[[Point3; 3]]) -> bool {
        let d = &self.domain;
        if !(p.cmpge(d.min).all() && p.cmple(d.max).all()) || !self.ok(p) {
            return false;
        }
        if let Some(o) = &self.overhang
            && ring.iter().any(|t| o.is_overhang(t))
        {
            return false;
        }
        ring.iter()
            .all(|t| self.ok((t[0] + t[1]) * 0.5) && self.ok((t[0] + t[1] + t[2]) / 3.0))
    }
}

/// GEN-21: the overhang test of an additive outcome's mesh: a face is an overhang if it faces
/// down flatter than the limit (AM-02's `−n·d > cos α`, here with
/// [`OVERHANG_MESH_MARGIN_DEG`]) and does not lie in the plate layer (all corners within
/// two conversion cells of the lowest point along the build direction).
#[derive(Copy, Clone, Debug)]
struct OverhangCheck {
    /// Build direction (unit).
    d: Vec3,
    /// `cos` of the limit angle with the margin.
    cos_limit: f64,
    /// Faces with every corner at or below this height (along `d`) are in the plate layer.
    plate_top: f64,
}

impl OverhangCheck {
    fn new(mesh: &IndexedMesh, limit: OverhangLimit, c: f64) -> OverhangCheck {
        let mut d = Vec3::ZERO;
        d[limit.build.axis.index()] = if limit.build.positive { 1.0 } else { -1.0 };
        let low = mesh
            .positions
            .iter()
            .map(|p| p.dot(d))
            .fold(f64::INFINITY, f64::min);
        let deg = limit.overhang.to_degrees();
        OverhangCheck {
            d,
            cos_limit: (deg + OVERHANG_MESH_MARGIN_DEG)
                .min(89.0)
                .to_radians()
                .cos(),
            plate_top: low + 2.0 * c,
        }
    }

    /// `−n·d` of the triangle (0 for a degenerate one).
    fn down(&self, t: &[Point3; 3]) -> f64 {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        let l = n.length();
        if l <= 1e-12 { 0.0 } else { -n.dot(self.d) / l }
    }

    fn in_plate(&self, t: &[Point3; 3]) -> bool {
        t.iter().all(|p| p.dot(self.d) <= self.plate_top)
    }

    fn is_overhang(&self, t: &[Point3; 3]) -> bool {
        self.down(t) > self.cos_limit && !self.in_plate(t)
    }
}

/// The decimation of an additive outcome refuses collapses that leave a face flatter than the
/// overhang angle plus this, degrees (GEN-21): QEM collapses otherwise lay long triangles across
/// the rounded ridges of the carved gables.
pub const OVERHANG_MESH_MARGIN_DEG: f64 = 0.5;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn godunov_matches_plane_and_axis_cases() {
        // One axis known: a + h.
        assert!((godunov([0.0, 10.0, 10.0], 1.0, 1.0) - 1.0).abs() < 1e-12);
        // Diagonal plane: two equal neighbours a give a + h/√2.
        let u = godunov([0.0, 0.0, 10.0], 1.0, 1.0);
        assert!((u - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12);
        // Three equal: a + h/√3.
        let u = godunov([0.0, 0.0, 0.0], 1.0, 1.0);
        assert!((u - 1.0 / 3f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn opts_validate() {
        assert!(ConvertOpts::default().validate().is_ok());
        for bad in [
            ConvertOpts {
                iso: 1.0,
                ..ConvertOpts::default()
            },
            ConvertOpts {
                smoothing: 1.5,
                ..ConvertOpts::default()
            },
            ConvertOpts {
                cell_size: Some(0.0),
                ..ConvertOpts::default()
            },
            ConvertOpts {
                blend: Some(f64::NAN),
                ..ConvertOpts::default()
            },
        ] {
            assert!(matches!(bad.validate(), Err(TopoptError::Invalid(_))));
        }
    }
}
