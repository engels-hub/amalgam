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
    DecimateTarget, IndexedMesh, MeshSpatial, SelfIntersectOpts, analyze, decimate_chunked,
    self_intersections,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::TopoptError;
use crate::grid::{Cell, GridFrame, SpaceBody};
use crate::opt::Outcome;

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
}

impl Default for ConvertOpts {
    fn default() -> Self {
        ConvertOpts {
            iso: 0.5,
            smoothing: DEFAULT_SMOOTHING,
            cell_size: None,
            blend: None,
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
        Ok(())
    }

    /// The conversion cell size for an outcome on `frame`.
    pub fn cell_for(&self, frame: &GridFrame) -> f64 {
        self.cell_size.unwrap_or(0.5 * frame.h_min())
    }

    /// The preserve blend radius for an outcome on `frame`.
    pub fn blend_for(&self, frame: &GridFrame) -> f64 {
        self.blend.unwrap_or(frame.h_min())
    }

    /// σ of the smoothing for an outcome on `frame`, mm.
    pub fn sigma_for(&self, frame: &GridFrame) -> f64 {
        self.smoothing * MAX_SMOOTHING_VOXELS * frame.h_min()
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
    let grid = outcome_grid(o, !preserves.is_empty(), opts, &ctx.sub(0.0, 0.9))?;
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
    Ok(g)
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
    let mut phi = vec![0.0f32; s.len()];
    let slab = s.dims[0] * s.dims[1];
    phi.par_chunks_mut(slab)
        .enumerate()
        .try_for_each(|(k, out)| -> Result<(), TopoptError> {
            ctx.checkpoint()?;
            for j in 0..s.dims[1] {
                for i in 0..s.dims[0] {
                    let p = s.point([i, j, k]);
                    out[i + s.dims[0] * j] = iso - density_at(frame, &density, p);
                }
            }
            Ok(())
        })?;
    drop(density);
    ctx.progress(0.15);

    // ── 2. redistance ──
    ctx.progress_msg(0.15, "redistancing");
    let mut dist = s.interface_distances(&phi);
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
    Ok(g)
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
    // With preserves the decimation runs here (preserve-aware filter), else in IMP-04.
    mo.decimate_tolerance = preserves.is_empty().then_some(tol);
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
    let share = if preserves.is_empty() { 1.0 } else { 0.8 };
    let (mesh, mut report) = to_mesh(g, &mo, gpu, &ctx.sub(0.0, share)).map_err(implicit_err)?;
    if preserves.is_empty() || mesh.tris.is_empty() {
        return Ok((mesh, report));
    }
    let t0 = std::time::Instant::now();
    let mesh =
        decimate_near_preserves(g, preserves, mesh, c, tol, &mut report, &ctx.sub(0.8, 1.0))?;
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
fn decimate_near_preserves(
    g: &SdfGraph,
    preserves: &[SpaceBody],
    mesh: IndexedMesh,
    c: f64,
    tol: f64,
    report: &mut MeshReport,
    ctx: &JobCtx,
) -> Result<IndexedMesh, TopoptError> {
    let mesh_err = |e: amg_mesh::MeshError| {
        if matches!(e, amg_mesh::MeshError::Cancelled) {
            TopoptError::Cancelled
        } else {
            TopoptError::Convert(e.to_string())
        }
    };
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
}

impl PreserveAwareBound<'_> {
    fn tol_at(&self, p: Point3) -> f64 {
        let close = self.near.iter().any(|(bb, b, r)| {
            p.cmpge(bb.min).all()
                && p.cmple(bb.max).all()
                && b.sdf
                    .spatial()
                    .closest_point(p, *r)
                    .is_some_and(|cp| cp.dist_sq <= r * r)
        });
        if close { self.fine } else { self.tol }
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
        ring.iter()
            .all(|t| self.ok((t[0] + t[1]) * 0.5) && self.ok((t[0] + t[1] + t[2]) / 3.0))
    }
}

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
