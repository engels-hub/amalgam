//! Sampled grids (IMP-12, design note §5 and §9): [`SampledGrid`], a sparse grid of f16 corner
//! samples with trilinear interpolation, conservative interval bounds and a GPU layout.
//!
//! - [`SampledGrid::bake`] samples any [`ScalarField`] (a mesh SDF, a graph, ...);
//!   [`SampledGrid::bake_mesh`] is the fast path for a [`MeshSdf`] (sign propagation through
//!   empty balls instead of one winding-number query per sample).
//! - [`SampledGrid::from_dense`] is the producer path of S13 / S14 (FEA results, generative
//!   design): values at the corners of a dense box.
//! - [`Node::Grid`](crate::Node::Grid) puts a grid into a graph; it runs on the CPU and on the
//!   GPU (IMP-02's interpreter reads the grid from a storage buffer).
//! - [`SdfGraph::with_baked_meshes`] replaces mesh SDF nodes by baked grids, so a graph with
//!   mesh bodies can be sampled on the GPU.
//!
//! # Storage and values
//! A grid covers the box `origin .. origin + cells · cell_size`. Samples sit at the cell
//! corners (sample `ijk` at `origin + ijk · cell_size`, `0 ..= cells`) and are stored as f16
//! in a CMP-02 [`BrickGrid`] with [`BrickLayout::CORNERS`] (8³-cell bricks of 9³ samples; empty
//! bricks and tiles as fills). The value is `offset + scale · stored`:
//! - [`GridKind::Distance`]: `stored = d / cell_size` clamped to `±band / cell_size` (offset 0,
//!   scale `cell_size`); pruned bricks hold `±band` (Fill0 = outside, Fill1 = inside).
//! - [`GridKind::Scalar`]: every brick is stored, normalised to `[-1, 1]` over the value
//!   range (relative precision about 2⁻¹² of the half range).
//!
//! Inside the box the value is the trilinear interpolation of the cell's 8 corners. Outside it,
//! the value at the closest point of the box `pc` is used; distance grids take
//! `max(value(pc), lo + |p − pc|)` with `lo` the smallest value on the box faces, so the field
//! is continuous across the box faces and keeps growing away from the box (bounds stay finite,
//! the Lipschitz bound is `max(L, 1)`).
//!
//! **Lipschitz bound.** Inside a cell the gradient of the trilinear interpolant has components
//! bounded by the largest corner difference along that axis, so
//! `L = scale / h · max over cells sqrt(mx² + my² + mz²)`, computed from the data.
//!
//! **Intervals.** Per brick the range of its samples is kept; the interval over a box is the
//! union of the ranges of the bricks it touches (a convex combination stays in its corners'
//! range), intersected with `value(centre) ± L · radius`.

use std::sync::{Arc, OnceLock};

use amg_compute::f16;
use amg_compute::grid::{BrickCoord, BrickGrid, BrickLayout, FILL0_CODE, FILL1_CODE, Fill, Slot};
use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;
use rayon::prelude::*;

use crate::eval::{self, BRICK_SAMPLES, CellBox, Class, Engine, Plan};
use crate::graph::{GraphBuilder, Node, SdfGraph};
use crate::interval::Interval;
use crate::sdf::MeshSdf;
use crate::{Backend, ImplicitError, ImplicitResult, SampleRequest};

/// Cells per brick edge.
const BRICK: i32 = 8;
/// Samples per brick axis.
const SPA: usize = 9;
/// Largest stored `|d / cell_size|` of a distance grid (below the f16 maximum).
const MAX_CLAMP: f64 = 60_000.0;
/// Most brick coordinates (stored or not) of one grid: the dense per-brick tables (CPU range
/// table, GPU index) stay below 2²⁴ entries.
pub const MAX_GRID_BRICKS: usize = 1 << 24;
/// Most samples of a dense scalar bake or `from_dense` call (2²⁸).
pub const MAX_DENSE_SAMPLES: usize = 1 << 28;
/// Box intervals touching more bricks than this use the grid's global range.
const MAX_RANGE_BRICKS: usize = 4096;
/// Relative margin below the clamp at which a box counts as beyond the band during a bake.
const PRUNE_MARGIN: f64 = 1.0 / (1u64 << 20) as f64;
/// `u32` words of one brick in the GPU layout (two f16 per word).
const GPU_BRICK_WORDS: usize = BRICK_SAMPLES.div_ceil(2);
/// Header words of a grid in the GPU layout.
const GPU_HEADER: usize = 8;
/// f32 parameters of a grid op in the GPU tape.
pub(crate) const GPU_PARAMS: usize = 15;

/// What a sampled grid holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GridKind {
    /// Signed distance in mm (negative inside), clamped to `±band`. Usable as a solid.
    Distance,
    /// Any scalar field (FEA results, density, images); unbounded as a solid.
    Scalar,
}

/// Narrow-band sparse grid of f16 samples, trilinear (module docs). Immutable, `Send + Sync`;
/// share it as `Arc<SampledGrid>`.
pub struct SampledGrid {
    grid: BrickGrid<f16>,
    origin: Point3,
    cell_size: f64,
    cells: [i32; 3],
    bdims: [i32; 3],
    kind: GridKind,
    scale: f64,
    offset: f64,
    band: f64,
    lipschitz: f64,
    range: Interval,
    /// Distance grids: the smallest value on the box faces (the outside extension's base).
    face_lo: f64,
    /// Per brick coordinate (x fastest): range of its samples in stored units.
    brick_range: Vec<[f16; 2]>,
    hash: u64,
    gpu_words: OnceLock<Vec<u32>>,
}

impl std::fmt::Debug for SampledGrid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SampledGrid")
            .field("kind", &self.kind)
            .field("origin", &self.origin)
            .field("cell_size", &self.cell_size)
            .field("cells", &self.cells)
            .field("bricks", &self.grid.brick_count())
            .field("band", &self.band)
            .field("lipschitz", &self.lipschitz)
            .field("hash", &format_args!("{:016x}", self.hash))
            .finish_non_exhaustive()
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

fn grid_err(e: amg_compute::ComputeError) -> ImplicitError {
    ImplicitError::InvalidValue {
        field: "grid",
        msg: e.to_string(),
    }
}

/// Trilinear interpolation, x then y then z (the order of CMP-02's `bg_lerp8`).
fn lerp8(c: [f64; 8], t: [f64; 3]) -> f64 {
    let x00 = c[0] * (1.0 - t[0]) + c[1] * t[0];
    let x10 = c[2] * (1.0 - t[0]) + c[3] * t[0];
    let x01 = c[4] * (1.0 - t[0]) + c[5] * t[0];
    let x11 = c[6] * (1.0 - t[0]) + c[7] * t[0];
    let y0 = x00 * (1.0 - t[1]) + x10 * t[1];
    let y1 = x01 * (1.0 - t[1]) + x11 * t[1];
    y0 * (1.0 - t[2]) + y1 * t[2]
}

/// Offsets of a cell's 8 corners in a 9³ brick, corner `k` = bits (x, y, z) of `k`.
const CORNER: [usize; 8] = [0, 1, 9, 10, 81, 82, 90, 91];

impl SampledGrid {
    // ── construction ────────────────────────────────────────────────────────────────────

    /// Samples `f` over `bounds` with cells of `cell_size` (CPU, rayon; progress and cancel
    /// through `ctx`).
    ///
    /// - [`GridKind::Distance`]: `f` is a signed distance (negative inside), continuous. The
    ///   box is rounded up to whole 8³-cell bricks; tiles and bricks that
    ///   [`ScalarField::may_cross`] shows to lie beyond `±band` everywhere are stored as fills
    ///   (`band` below one cell counts as one cell). Use a `band` no larger than the field's
    ///   own clamp (a [`MeshSdf`]'s band), else nothing can be pruned.
    /// - [`GridKind::Scalar`]: every sample of `ceil(size / cell_size)` cells per axis is
    ///   evaluated (at most [`MAX_DENSE_SAMPLES`]); `band` is ignored.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for empty or infinite bounds, a cell size that is not
    /// positive, a negative band, too many cells, or non-finite scalar values;
    /// [`ImplicitError::Cancelled`].
    pub fn bake(
        f: &dyn ScalarField,
        bounds: Aabb3,
        cell_size: f64,
        band: f64,
        kind: GridKind,
        ctx: &JobCtx,
    ) -> ImplicitResult<SampledGrid> {
        match kind {
            GridKind::Distance => {
                let plan = distance_plan(bounds, cell_size, band)?;
                let bricks = eval::run(&plan, &FieldEngine { f }, ctx)?;
                Self::from_bricks(bricks)
            }
            GridKind::Scalar => bake_dense(f, bounds, cell_size, ctx),
        }
    }

    /// [`bake`](Self::bake) of a mesh SDF as a distance grid, with `band` limited to the
    /// mesh's band. On a closed mesh the sign is found once per group of samples that are
    /// joined by empty balls (two neighbouring samples `h` apart have the same sign when one of
    /// them is farther than `h` from the surface), which needs far fewer winding-number queries
    /// than one per sample; open meshes query every sample. The stored values equal those of
    /// `bake(m, ..)` up to the winding-number estimate.
    ///
    /// # Errors
    /// As [`bake`](Self::bake).
    pub fn bake_mesh(
        m: &MeshSdf,
        bounds: Aabb3,
        cell_size: f64,
        band: f64,
        ctx: &JobCtx,
    ) -> ImplicitResult<SampledGrid> {
        if !(band.is_finite() && band >= 0.0) {
            return Err(invalid("band", format!("{band} (must be finite and ≥ 0)")));
        }
        let plan = distance_plan(bounds, cell_size, band.min(m.band()))?;
        let bricks = eval::run(&plan, &MeshEngine { m }, ctx)?;
        Self::from_bricks(bricks)
    }

    /// Producer path for S13 / S14: `values` at the corners of a dense box, x fastest.
    /// `dims` = samples per axis (≥ 2 each; `dims − 1` cells), sample `ijk` at
    /// `origin + ijk · cell_size`. Distance values are signed distances in mm (negative
    /// inside); scalar values are anything finite.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a bad origin, cell size or `dims`, a length other
    /// than `dims[0] · dims[1] · dims[2]`, or non-finite values.
    pub fn from_dense(
        origin: Point3,
        cell_size: f64,
        dims: [u32; 3],
        values: &[f32],
        kind: GridKind,
    ) -> ImplicitResult<SampledGrid> {
        let n = dims.iter().map(|&d| d as usize).product::<usize>();
        if values.len() != n {
            return Err(invalid(
                "values",
                format!("{} values for dims {dims:?} ({n} samples)", values.len()),
            ));
        }
        from_dense_with(origin, cell_size, dims, kind, &|i| f64::from(values[i]))
    }

    /// A distance grid from IMP-02 bricks (values `d / h`, fills ±clamp).
    fn from_bricks(b: eval::SdfBricks) -> ImplicitResult<SampledGrid> {
        let (grid, origin, h, dims, clamp) = b.into_parts();
        Self::assemble(grid, origin, h, dims, GridKind::Distance, h, 0.0, clamp * h)
    }

    #[allow(clippy::too_many_arguments, reason = "internal constructor")]
    fn assemble(
        grid: BrickGrid<f16>,
        origin: Point3,
        cell_size: f64,
        cells: [i32; 3],
        kind: GridKind,
        scale: f64,
        offset: f64,
        band: f64,
    ) -> ImplicitResult<SampledGrid> {
        let bdims = cells.map(|c| c.div_euclid(BRICK) + i32::from(c % BRICK != 0));
        let n = bdims.iter().map(|&d| d as usize).product::<usize>();
        if n > MAX_GRID_BRICKS {
            return Err(invalid(
                "cell_size",
                format!("{n} bricks (limit {MAX_GRID_BRICKS})"),
            ));
        }
        let fill = |f: Fill| grid.fill_value(f);
        let brick_range: Vec<[f16; 2]> = (0..n)
            .into_par_iter()
            .map(|k| {
                let b = coord_of(bdims, k);
                match grid.lookup(b) {
                    Slot::Fill(f) => [fill(f), fill(f)],
                    Slot::Brick(_, d) => {
                        let (mut lo, mut hi) = (d[0], d[0]);
                        for &v in d {
                            if v < lo {
                                lo = v;
                            }
                            if v > hi {
                                hi = v;
                            }
                        }
                        [lo, hi]
                    }
                }
            })
            .collect();
        // Lipschitz bound of the trilinear interpolant (module docs).
        let l2 = grid
            .bricks()
            .par_bridge()
            .map(|(_, d)| brick_lipschitz_sq(d))
            .reduce(|| 0.0, f64::max);
        let mut lipschitz = scale / cell_size * l2.sqrt() * (1.0 + 1e-9);
        if kind == GridKind::Distance {
            lipschitz = lipschitz.max(1.0);
        }
        let (lo, hi) = brick_range
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |a, r| {
                (a.0.min(r[0].to_f64()), a.1.max(r[1].to_f64()))
            });
        let range = Interval::new(offset + scale * lo, offset + scale * hi);
        let mut g = SampledGrid {
            grid,
            origin,
            cell_size,
            cells,
            bdims,
            kind,
            scale,
            offset,
            band,
            lipschitz,
            range,
            face_lo: range.lo,
            brick_range,
            hash: 0,
            gpu_words: OnceLock::new(),
        };
        if kind == GridKind::Distance {
            g.face_lo = g.face_min();
        }
        let mut h = blake3::Hasher::new();
        h.update(b"AMGG-hash");
        g.stream(&mut |b| {
            h.update(b);
        });
        let d = h.finalize();
        let mut w = [0u8; 8];
        w.copy_from_slice(&d.as_bytes()[..8]);
        g.hash = u64::from_le_bytes(w);
        Ok(g)
    }

    /// The smallest value on the six faces of the box (the face samples; trilinear values on
    /// a face interpolate only them).
    fn face_min(&self) -> f64 {
        let c = self.cells;
        let mut lo = f64::INFINITY;
        for a in 0..3 {
            let (u, v) = ((a + 1) % 3, (a + 2) % 3);
            for side in [0, c[a]] {
                let m = (0..=c[u])
                    .into_par_iter()
                    .map(|i| {
                        let mut lo = f64::INFINITY;
                        for j in 0..=c[v] {
                            let mut ijk = [0; 3];
                            ijk[a] = side;
                            ijk[u] = i;
                            ijk[v] = j;
                            lo = lo.min(self.sample_at(ijk));
                        }
                        lo
                    })
                    .reduce(|| f64::INFINITY, f64::min);
                lo = lo.min(m);
            }
        }
        lo
    }

    /// Value of sample `ijk` (`0 ..= cells`).
    fn sample_at(&self, ijk: [i32; 3]) -> f64 {
        let i = [0, 1, 2].map(|a| ijk[a].clamp(0, self.cells[a] - 1));
        let k = (0..3).fold(0, |k, a| k | (usize::from(ijk[a] > i[a]) << a));
        self.offset + self.scale * self.corners(i)[k]
    }

    // ── queries ─────────────────────────────────────────────────────────────────────────

    /// What the grid holds.
    pub fn kind(&self) -> GridKind {
        self.kind
    }

    /// Cell edge, mm.
    pub fn cell_size(&self) -> f64 {
        self.cell_size
    }

    /// Position of sample `(0, 0, 0)`.
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// Cells per axis; samples run `0 ..= cells`.
    pub fn cells(&self) -> [i32; 3] {
        self.cells
    }

    /// The sampled box `origin .. origin + cells · cell_size`.
    pub fn bounds(&self) -> Aabb3 {
        Aabb3::new(self.origin, self.corner(self.cells.map(f64::from)))
    }

    /// Distance grids: the clamp, mm (values lie in `±band` inside the box). Scalar grids: 0.
    pub fn band(&self) -> f64 {
        self.band
    }

    /// Upper bound on the Lipschitz constant of [`value`](Self::value) (≥ 1 for distance
    /// grids; may be 0 for a constant scalar grid).
    pub fn lipschitz(&self) -> f64 {
        self.lipschitz
    }

    /// Range of the stored values (inside the box).
    pub fn range(&self) -> Interval {
        self.range
    }

    /// Number of stored bricks.
    pub fn brick_count(&self) -> usize {
        self.grid.brick_count()
    }

    /// Heap bytes of the samples and the indexes.
    pub fn bytes(&self) -> usize {
        self.grid.bytes() + self.brick_range.len() * 4
    }

    /// The CMP-02 grid in index space (stored units, module docs).
    pub fn brick_grid(&self) -> &BrickGrid<f16> {
        &self.grid
    }

    /// Hash of the content (kind, placement, cell size, samples and fills). Stable across
    /// runs, thread counts and encode/decode round trips.
    pub fn content_hash(&self) -> u64 {
        self.hash
    }

    fn corner(&self, q: [f64; 3]) -> Point3 {
        Point3::new(
            self.origin.x + q[0] * self.cell_size,
            self.origin.y + q[1] * self.cell_size,
            self.origin.z + q[2] * self.cell_size,
        )
    }

    /// `p` in sample units.
    fn to_q(&self, p: Point3) -> [f64; 3] {
        let d = (p - self.origin) / self.cell_size;
        [d.x, d.y, d.z]
    }

    fn clamp_q(&self, q: [f64; 3]) -> [f64; 3] {
        [0, 1, 2].map(|a| q[a].clamp(0.0, f64::from(self.cells[a])))
    }

    /// The cell holding the clamped sample-unit point `qc` and the position in it.
    /// Which axes `clamp_q` moved (`q` outside the box along them). The clamp returns its
    /// input unchanged inside, so an exact comparison is the right test.
    fn clamped_axes(q: [f64; 3], qc: [f64; 3]) -> [bool; 3] {
        [0, 1, 2].map(|a| q[a].total_cmp(&qc[a]).is_ne())
    }

    fn cell_of(&self, qc: [f64; 3]) -> ([i32; 3], [f64; 3]) {
        let i = [0, 1, 2].map(|a| (qc[a].floor() as i32).clamp(0, self.cells[a] - 1));
        let t = [0, 1, 2].map(|a| qc[a] - f64::from(i[a]));
        (i, t)
    }

    /// The 8 corner samples (stored units) of cell `i`.
    fn corners(&self, i: [i32; 3]) -> [f64; 8] {
        match self.grid.lookup(BrickCoord::of_cell(i)) {
            Slot::Fill(f) => [self.grid.fill_value(f).to_f64(); 8],
            Slot::Brick(_, d) => {
                let l = i.map(|v| v.rem_euclid(BRICK) as usize);
                let base = l[0] + SPA * (l[1] + SPA * l[2]);
                CORNER.map(|o| d[base + o].to_f64())
            }
        }
    }

    /// Value at `p` (module docs). NaN for a NaN point.
    pub fn value(&self, p: Point3) -> f64 {
        if p.is_nan() {
            return f64::NAN;
        }
        let q = self.to_q(p);
        let qc = self.clamp_q(q);
        let (i, t) = self.cell_of(qc);
        let v = self.offset + self.scale * lerp8(self.corners(i), t);
        if self.kind == GridKind::Distance && Self::clamped_axes(q, qc).contains(&true) {
            v.max(self.face_lo + (p - self.corner(qc)).length())
        } else {
            v
        }
    }

    /// Gradient of [`value`](Self::value) at `p` (one-sided on cell faces; zero along axes
    /// clamped to the box).
    pub fn gradient(&self, p: Point3) -> Vec3 {
        if p.is_nan() {
            return Vec3::NAN;
        }
        let q = self.to_q(p);
        let qc = self.clamp_q(q);
        let (i, t) = self.cell_of(qc);
        let c = self.corners(i);
        if self.kind == GridKind::Distance && Self::clamped_axes(q, qc).contains(&true) {
            let pc = self.corner(qc);
            let dist = (p - pc).length();
            let v = self.offset + self.scale * lerp8(c, t);
            if self.face_lo + dist > v {
                return (p - pc) / dist;
            }
        }
        let (u, v, w) = (t[0], t[1], t[2]);
        let gx = (1.0 - v) * (1.0 - w) * (c[1] - c[0])
            + v * (1.0 - w) * (c[3] - c[2])
            + (1.0 - v) * w * (c[5] - c[4])
            + v * w * (c[7] - c[6]);
        let gy = (1.0 - u) * (1.0 - w) * (c[2] - c[0])
            + u * (1.0 - w) * (c[3] - c[1])
            + (1.0 - u) * w * (c[6] - c[4])
            + u * w * (c[7] - c[5]);
        let gz = (1.0 - u) * (1.0 - v) * (c[4] - c[0])
            + u * (1.0 - v) * (c[5] - c[1])
            + (1.0 - u) * v * (c[6] - c[2])
            + u * v * (c[7] - c[3]);
        let k = self.scale / self.cell_size;
        let mut g = Vec3::new(gx, gy, gz) * k;
        for (a, c) in Self::clamped_axes(q, qc).into_iter().enumerate() {
            if c {
                g[a] = 0.0;
            }
        }
        g
    }

    /// Conservative range of [`value`](Self::value) over the box `b`. The whole line for an
    /// empty or non-finite box.
    pub fn interval(&self, b: &Aabb3) -> Interval {
        if b.is_empty() || !(b.min.is_finite() && b.max.is_finite()) {
            return Interval::EVERYTHING;
        }
        self.interval_ball(b.center(), (b.max - b.min).length() * 0.5)
    }

    /// Conservative range over the ball `(c, r)` (the tape's interval evaluator).
    pub(crate) fn interval_ball(&self, c: Point3, r: f64) -> Interval {
        if !(c.is_finite() && r.is_finite() && r >= 0.0) {
            return Interval::EVERYTHING;
        }
        let pad = 1e-9 * (1.0 + c.abs().max_element() + r);
        let reach = r + pad;
        let lo_q = self.clamp_q(self.to_q(c - Vec3::splat(reach)));
        let hi_q = self.clamp_q(self.to_q(c + Vec3::splat(reach)));
        let (i0, _) = self.cell_of(lo_q.map(|v| v - 1e-6));
        let (i1, _) = self.cell_of(hi_q.map(|v| v + 1e-6));
        let b0 = i0.map(|v| v.div_euclid(BRICK));
        let b1 = i1.map(|v| v.div_euclid(BRICK));
        let count: usize = (0..3).map(|a| (b1[a] - b0[a] + 1) as usize).product();
        let mut vin = if count <= MAX_RANGE_BRICKS {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for z in b0[2]..=b1[2] {
                for y in b0[1]..=b1[1] {
                    for x in b0[0]..=b1[0] {
                        let r = self.brick_range[self.coord_index([x, y, z])];
                        lo = lo.min(r[0].to_f64());
                        hi = hi.max(r[1].to_f64());
                    }
                }
            }
            Interval::new(self.offset + self.scale * lo, self.offset + self.scale * hi)
        } else {
            self.range
        };
        if self.kind == GridKind::Distance {
            // Outside the box `v = max(v_in, face_lo + dist)` with `dist ∈ [dc − r, dc + r]`;
            // inside `v = v_in`, so the lower bound only rises when the ball misses the box.
            let q = self.to_q(c);
            let dc = (c - self.corner(self.clamp_q(q))).length();
            let lo = self.face_lo;
            let misses = dc > reach * (1.0 + 1e-9);
            let vlo = if misses {
                vin.lo.max(lo + dc - r)
            } else {
                vin.lo
            };
            vin = Interval::new(vlo, vin.hi.max(lo + dc + r));
        }
        let v = self.value(c);
        let lr = self.lipschitz * r;
        let mag = 1.0
            + v.abs()
            + lr
            + vin.lo.abs().max(vin.hi.abs())
            + self.lipschitz * (c.abs().max_element() + self.origin.abs().max_element());
        let res = vin.intersect(Interval::new(v - lr, v + lr));
        res.widened(1e-12 * mag)
    }

    fn coord_index(&self, b: [i32; 3]) -> usize {
        let d = self.bdims.map(|v| v as usize);
        (b[0] as usize) + d[0] * ((b[1] as usize) + d[1] * (b[2] as usize))
    }

    /// Conservative box of `{value ≤ level}` (graph bounds).
    pub(crate) fn level_bounds(&self, level: f64) -> Aabb3 {
        if level.is_nan() {
            return Aabb3::new(Point3::NEG_INFINITY, Point3::INFINITY);
        }
        if level < self.range.lo {
            return Aabb3::EMPTY;
        }
        if self.kind == GridKind::Scalar {
            return Aabb3::new(Point3::NEG_INFINITY, Point3::INFINITY);
        }
        let (mut lo, mut hi) = ([i32::MAX; 3], [i32::MIN; 3]);
        for (k, r) in self.brick_range.iter().enumerate() {
            if self.offset + self.scale * r[0].to_f64() <= level {
                let b = coord_of(self.bdims, k).0;
                for a in 0..3 {
                    lo[a] = lo[a].min(b[a] * BRICK);
                    hi[a] = hi[a].max(((b[a] + 1) * BRICK).min(self.cells[a]));
                }
            }
        }
        if lo[0] > hi[0] {
            return Aabb3::EMPTY;
        }
        // Outside the box `v ≥ face_lo + dist`, so `v ≤ level` needs `dist ≤ level − face_lo`.
        let reach = level - self.face_lo;
        let e = Vec3::splat(reach.max(0.0) + 1e-9 * (1.0 + self.bounds().max.abs().max_element()));
        Aabb3::new(
            (self.corner(lo.map(f64::from)) - e).map(f64::next_down),
            (self.corner(hi.map(f64::from)) + e).map(f64::next_up),
        )
    }

    // ── encoding ────────────────────────────────────────────────────────────────────────

    /// The canonical byte stream of the grid (the `AMGI` payload without its magic), fed to
    /// `sink` in pieces.
    fn stream(&self, sink: &mut dyn FnMut(&[u8])) {
        sink(&1u32.to_le_bytes());
        sink(&[match self.kind {
            GridKind::Distance => 0,
            GridKind::Scalar => 1,
        }]);
        for v in [self.origin.x, self.origin.y, self.origin.z, self.cell_size] {
            sink(&v.to_bits().to_le_bytes());
        }
        for c in self.cells {
            sink(&c.to_le_bytes());
        }
        for v in [self.scale, self.offset, self.band] {
            sink(&v.to_bits().to_le_bytes());
        }
        for f in [Fill::Fill0, Fill::Fill1] {
            sink(&self.grid.fill_value(f).to_bits().to_le_bytes());
        }
        // Per brick coordinate (x fastest): 0 = Fill0, 1 = Fill1, 2 = stored.
        let n = self.brick_range.len();
        let mut codes = Vec::with_capacity(n);
        let mut stored = Vec::new();
        for k in 0..n {
            match self.grid.lookup(coord_of(self.bdims, k)) {
                Slot::Fill(Fill::Fill0) => codes.push(0u8),
                Slot::Fill(Fill::Fill1) => codes.push(1),
                Slot::Brick(_, d) => {
                    codes.push(2);
                    stored.push(d);
                }
            }
        }
        sink(&codes);
        sink(&(stored.len() as u32).to_le_bytes());
        for d in stored {
            sink(bytemuck::cast_slice(d));
        }
    }

    /// The `AMGI` payload of a grid node: magic `AMGG`, then [`stream`](Self::stream).
    pub(crate) fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(64 + self.brick_range.len() + self.grid.brick_bytes());
        out.extend_from_slice(b"AMGG");
        self.stream(&mut |b| out.extend_from_slice(b));
        out
    }

    /// Reads [`encode`](Self::encode)'s bytes.
    pub(crate) fn decode(bytes: &[u8]) -> ImplicitResult<SampledGrid> {
        let err = |m: &str| ImplicitError::Encoding(format!("grid: {m}"));
        let mut pos = 0usize;
        let mut take = |n: usize| -> ImplicitResult<&[u8]> {
            let end = pos
                .checked_add(n)
                .filter(|&e| e <= bytes.len())
                .ok_or_else(|| err("truncated"))?;
            let s = &bytes[pos..end];
            pos = end;
            Ok(s)
        };
        if take(4)? != b"AMGG" {
            return Err(err("bad magic"));
        }
        let u32_ = |s: &[u8]| u32::from_le_bytes([s[0], s[1], s[2], s[3]]);
        let f64_ = |s: &[u8]| {
            let mut a = [0u8; 8];
            a.copy_from_slice(s);
            f64::from_bits(u64::from_le_bytes(a))
        };
        if u32_(take(4)?) != 1 {
            return Err(err("unsupported version"));
        }
        let kind = match take(1)?[0] {
            0 => GridKind::Distance,
            1 => GridKind::Scalar,
            t => return Err(err(&format!("unknown kind {t}"))),
        };
        let mut o = [0.0; 4];
        for v in &mut o {
            *v = f64_(take(8)?);
        }
        let mut cells = [0i32; 3];
        for c in &mut cells {
            *c = u32_(take(4)?) as i32;
        }
        let (scale, offset, band) = (f64_(take(8)?), f64_(take(8)?), f64_(take(8)?));
        let f0 = take(2)?;
        let f0 = f16::from_bits(u16::from_le_bytes([f0[0], f0[1]]));
        let f1 = take(2)?;
        let f1 = f16::from_bits(u16::from_le_bytes([f1[0], f1[1]]));
        let origin = Point3::new(o[0], o[1], o[2]);
        let h = o[3];
        if !(origin.is_finite() && h.is_finite() && h > 0.0)
            || cells.iter().any(|&c| !(1..=(1 << 24)).contains(&c))
            || !(scale.is_finite() && scale > 0.0 && offset.is_finite() && band.is_finite())
        {
            return Err(err("bad header"));
        }
        let bdims = cells.map(|c| c.div_euclid(BRICK) + i32::from(c % BRICK != 0));
        let n = bdims.iter().map(|&d| d as usize).product::<usize>();
        if n > MAX_GRID_BRICKS {
            return Err(err("too many bricks"));
        }
        let codes = take(n)?.to_vec();
        let n_stored = u32_(take(4)?) as usize;
        if codes.iter().filter(|&&c| c == 2).count() != n_stored {
            return Err(err("brick count mismatch"));
        }
        let data = take(n_stored.saturating_mul(BRICK_SAMPLES * 2))?;
        if pos != bytes.len() {
            return Err(err("trailing bytes"));
        }
        let mut grid = BrickGrid::<f16>::new(
            BrickLayout::CORNERS,
            [f0, f1],
            ([0; 3], bdims.map(|d| d * BRICK)),
        )
        .map_err(grid_err)?;
        let mut next = 0usize;
        let mut buf = vec![f16::ZERO; BRICK_SAMPLES];
        for (k, &c) in codes.iter().enumerate() {
            let b = coord_of(bdims, k);
            match c {
                0 => {}
                1 => grid.set_fill(b, Fill::Fill1).map_err(grid_err)?,
                2 => {
                    let s = &data[next * BRICK_SAMPLES * 2..(next + 1) * BRICK_SAMPLES * 2];
                    for (v, w) in buf.iter_mut().zip(s.chunks_exact(2)) {
                        *v = f16::from_bits(u16::from_le_bytes([w[0], w[1]]));
                    }
                    grid.insert(b, &buf).map_err(grid_err)?;
                    next += 1;
                }
                t => return Err(err(&format!("unknown brick code {t}"))),
            }
        }
        grid.canonicalize();
        Self::assemble(grid, origin, h, cells, kind, scale, offset, band)
    }

    // ── GPU layout ──────────────────────────────────────────────────────────────────────

    /// The grid as `u32` words for the GPU interpreter (offsets relative to the first word):
    /// header `[bx, by, bz, index, data, fill0, fill1, 0]` (brick dims, word offsets, fills as
    /// f32 bits in stored units), then per brick coordinate (x fastest) `[slot, range]` (brick
    /// index or CMP-02 fill code; f16 `min | max << 16`), then 365 words per stored brick in
    /// pool order (two f16 per word, even sample low).
    pub(crate) fn gpu_words(&self) -> &[u32] {
        self.gpu_words.get_or_init(|| {
            let n = self.brick_range.len();
            let index = GPU_HEADER;
            let data = index + 2 * n;
            let mut w = vec![0u32; data + self.grid.brick_count() * GPU_BRICK_WORDS];
            w[0] = self.bdims[0] as u32;
            w[1] = self.bdims[1] as u32;
            w[2] = self.bdims[2] as u32;
            w[3] = index as u32;
            w[4] = data as u32;
            w[5] = self.grid.fill_value(Fill::Fill0).to_f32().to_bits();
            w[6] = self.grid.fill_value(Fill::Fill1).to_f32().to_bits();
            for k in 0..n {
                let slot = match self.grid.lookup(coord_of(self.bdims, k)) {
                    Slot::Fill(Fill::Fill0) => FILL0_CODE,
                    Slot::Fill(Fill::Fill1) => FILL1_CODE,
                    Slot::Brick(id, _) => id.0,
                };
                let r = self.brick_range[k];
                w[index + 2 * k] = slot;
                w[index + 2 * k + 1] =
                    u32::from(r[0].to_bits()) | (u32::from(r[1].to_bits()) << 16);
            }
            for (id, (_, d)) in self.grid.bricks().enumerate() {
                let out = &mut w[data + id * GPU_BRICK_WORDS..][..GPU_BRICK_WORDS];
                for (j, pair) in d.chunks(2).enumerate() {
                    let lo = u32::from(pair[0].to_bits());
                    let hi = pair.get(1).map_or(0, |v| u32::from(v.to_bits()));
                    out[j] = lo | (hi << 16);
                }
            }
            w
        })
    }

    /// The f64 parameters of a grid op in the GPU tape, with the origin rebased by `base`:
    /// `[ox, oy, oz, 1/h, cells (3), scale, offset, kind, h, lipschitz, range lo, range hi,
    /// face lo]`.
    pub(crate) fn gpu_params(&self, base: Point3) -> [f64; GPU_PARAMS] {
        let o = self.origin - base;
        [
            o.x,
            o.y,
            o.z,
            1.0 / self.cell_size,
            f64::from(self.cells[0]),
            f64::from(self.cells[1]),
            f64::from(self.cells[2]),
            self.scale,
            self.offset,
            match self.kind {
                GridKind::Distance => 0.0,
                GridKind::Scalar => 1.0,
            },
            self.cell_size,
            self.lipschitz,
            self.range.lo,
            self.range.hi,
            self.face_lo,
        ]
    }
}

impl ScalarField for SampledGrid {
    fn value(&self, p: Point3) -> f64 {
        SampledGrid::value(self, p)
    }

    fn values(&self, ps: &[Point3], out: &mut [f64]) {
        let n = ps.len().min(out.len());
        ps[..n]
            .par_iter()
            .zip(out[..n].par_iter_mut())
            .with_min_len(256)
            .for_each(|(p, o)| *o = SampledGrid::value(self, *p));
    }

    fn may_cross(&self, b: &Aabb3, iso: f64) -> bool {
        iso.is_nan() || self.interval(b).contains(iso)
    }
}

/// Brick coordinate `k` of a dense brick table (x fastest).
fn coord_of(bdims: [i32; 3], k: usize) -> BrickCoord {
    let d = bdims.map(|v| v as usize);
    BrickCoord([
        (k % d[0]) as i32,
        ((k / d[0]) % d[1]) as i32,
        (k / (d[0] * d[1])) as i32,
    ])
}

/// Squared Lipschitz bound (in stored units per cell) of the 512 cells of a brick.
fn brick_lipschitz_sq(d: &[f16]) -> f64 {
    let mut best = 0.0f64;
    for z in 0..8 {
        for y in 0..8 {
            for x in 0..8 {
                let base = x + SPA * (y + SPA * z);
                let c = CORNER.map(|o| d[base + o].to_f64());
                let mx = (c[1] - c[0])
                    .abs()
                    .max((c[3] - c[2]).abs())
                    .max((c[5] - c[4]).abs())
                    .max((c[7] - c[6]).abs());
                let my = (c[2] - c[0])
                    .abs()
                    .max((c[3] - c[1]).abs())
                    .max((c[6] - c[4]).abs())
                    .max((c[7] - c[5]).abs());
                let mz = (c[4] - c[0])
                    .abs()
                    .max((c[5] - c[1]).abs())
                    .max((c[6] - c[2]).abs())
                    .max((c[7] - c[3]).abs());
                best = best.max(mx * mx + my * my + mz * mz);
            }
        }
    }
    best
}

fn distance_plan(bounds: Aabb3, cell_size: f64, band: f64) -> ImplicitResult<Plan> {
    Plan::new(&SampleRequest {
        bounds,
        cell_size,
        band,
    })
}

/// Validated dense-box geometry: cells per axis.
fn dense_cells(origin: Point3, cell_size: f64, dims: [u32; 3]) -> ImplicitResult<[i32; 3]> {
    if !origin.is_finite() {
        return Err(invalid("origin", "must be finite"));
    }
    if !(cell_size.is_finite() && cell_size > 0.0) {
        return Err(invalid("cell_size", format!("{cell_size} (must be > 0)")));
    }
    if dims.iter().any(|&d| !(2..=(1 << 24)).contains(&d)) {
        return Err(invalid(
            "dims",
            format!("{dims:?} (each 2 ..= 2^24 samples)"),
        ));
    }
    let n = dims.iter().map(|&d| d as usize).product::<usize>();
    if n > MAX_DENSE_SAMPLES {
        return Err(invalid(
            "dims",
            format!("{n} samples (limit {MAX_DENSE_SAMPLES})"),
        ));
    }
    Ok(dims.map(|d| d as i32 - 1))
}

/// `from_dense` with the values given by index (x fastest).
fn from_dense_with(
    origin: Point3,
    cell_size: f64,
    dims: [u32; 3],
    kind: GridKind,
    value: &(dyn Fn(usize) -> f64 + Sync),
) -> ImplicitResult<SampledGrid> {
    let cells = dense_cells(origin, cell_size, dims)?;
    let n = dims.iter().map(|&d| d as usize).product::<usize>();
    let (lo, hi) = (0..n)
        .into_par_iter()
        .map(|i| {
            let v = value(i);
            (v, v)
        })
        .reduce(
            || (f64::INFINITY, f64::NEG_INFINITY),
            |a, b| {
                // NaN propagates into the check below.
                let lo = if a.0.is_nan() || b.0.is_nan() {
                    f64::NAN
                } else {
                    a.0.min(b.0)
                };
                (lo, a.1.max(b.1))
            },
        );
    if !(lo.is_finite() && hi.is_finite()) {
        return Err(invalid("values", "must be finite"));
    }
    let (scale, offset, band, fill) = match kind {
        GridKind::Distance => {
            let c = (lo.abs().max(hi.abs()) / cell_size).clamp(1.0, MAX_CLAMP);
            let f = f16::from_f64(c);
            (cell_size, 0.0, c * cell_size, [f, -f])
        }
        GridKind::Scalar => {
            let half = 0.5 * (hi - lo);
            let s = if half > 0.0 && half.is_finite() {
                half
            } else {
                1.0
            };
            (s, 0.5 * (lo + hi), 0.0, [f16::ONE, f16::NEG_ONE])
        }
    };
    let store = |v: f64| match kind {
        GridKind::Distance => f16::from_f64((v / cell_size).clamp(-MAX_CLAMP, MAX_CLAMP)),
        GridKind::Scalar => f16::from_f64((v - offset) / scale),
    };
    let bdims = cells.map(|c| c.div_euclid(BRICK) + i32::from(c % BRICK != 0));
    let nb = bdims.iter().map(|&d| d as usize).product::<usize>();
    if nb > MAX_GRID_BRICKS {
        return Err(invalid(
            "dims",
            format!("{nb} bricks (limit {MAX_GRID_BRICKS})"),
        ));
    }
    let sd = dims.map(|d| d as usize);
    let bricks: Vec<(BrickCoord, Vec<f16>)> = (0..nb)
        .into_par_iter()
        .map(|k| {
            let b = coord_of(bdims, k);
            let base = b.min_cell();
            let mut data = vec![f16::ZERO; BRICK_SAMPLES];
            for (s, v) in data.iter_mut().enumerate() {
                let l = [s % SPA, (s / SPA) % SPA, s / (SPA * SPA)];
                // Samples beyond the box repeat the last layer (never read inside the box).
                let ijk = [0, 1, 2].map(|a| (base[a] as usize + l[a]).min(sd[a] - 1));
                *v = store(value(ijk[0] + sd[0] * (ijk[1] + sd[1] * ijk[2])));
            }
            (b, data)
        })
        .collect();
    let mut grid = BrickGrid::<f16>::new(
        BrickLayout::CORNERS,
        fill,
        ([0; 3], bdims.map(|d| d * BRICK)),
    )
    .map_err(grid_err)?;
    for (b, d) in &bricks {
        grid.insert(*b, d).map_err(grid_err)?;
    }
    grid.canonicalize();
    SampledGrid::assemble(grid, origin, cell_size, cells, kind, scale, offset, band)
}

/// Dense scalar bake: every corner of `ceil(size / h)` cells per axis.
fn bake_dense(
    f: &dyn ScalarField,
    bounds: Aabb3,
    h: f64,
    ctx: &JobCtx,
) -> ImplicitResult<SampledGrid> {
    if bounds.is_empty() || !(bounds.min.is_finite() && bounds.max.is_finite()) {
        return Err(invalid(
            "bounds",
            format!("{bounds:?} is empty or not finite"),
        ));
    }
    if !(h.is_finite() && h > 0.0) {
        return Err(invalid("cell_size", format!("{h} (must be > 0)")));
    }
    let size = bounds.size();
    let mut dims = [0u32; 3];
    for (a, d) in dims.iter_mut().enumerate() {
        let c = (size[a] / h).ceil().max(1.0);
        if c >= f64::from(1u32 << 24) {
            return Err(invalid("cell_size", format!("{h} mm gives {c} cells")));
        }
        *d = c as u32 + 1;
    }
    dense_cells(bounds.min, h, dims)?;
    let sd = dims.map(|d| d as usize);
    let slab = sd[0] * sd[1];
    let mut values = vec![0.0f64; slab * sd[2]];
    let mut pts = vec![Point3::ZERO; slab];
    for (z, out) in values.chunks_mut(slab).enumerate() {
        ctx.checkpoint()?;
        for (i, p) in pts.iter_mut().enumerate() {
            *p = Point3::new(
                bounds.min.x + (i % sd[0]) as f64 * h,
                bounds.min.y + (i / sd[0]) as f64 * h,
                bounds.min.z + z as f64 * h,
            );
        }
        f.values(&pts, out);
        ctx.progress(0.9 * (z + 1) as f32 / sd[2] as f32);
    }
    ctx.checkpoint()?;
    let g = from_dense_with(bounds.min, h, dims, GridKind::Scalar, &|i| values[i])?;
    ctx.progress(1.0);
    Ok(g)
}

// ── bake engines (IMP-02 pipeline) ─────────────────────────────────────────────────────────

/// Bricks per parallel work item and cancellation check.
const BAKE_CHUNK: usize = 256;

/// Classification shared by the bake engines: a box is pruned when the field provably stays
/// beyond `±(1 − 2⁻²⁰) · clamp` (two `may_cross` tests plus the centre's side).
fn classify_field(
    f: &dyn ScalarField,
    plan: &Plan,
    boxes: &[CellBox],
    ctx: &JobCtx,
) -> ImplicitResult<Vec<Class>> {
    let t = plan.clamp * plan.h * (1.0 - PRUNE_MARGIN);
    let mut out = Vec::with_capacity(boxes.len());
    for chunk in boxes.chunks(16_384) {
        ctx.checkpoint()?;
        out.par_extend(chunk.par_iter().map(|cb| {
            let b = plan.aabb(*cb);
            if f.may_cross(&b, t) || f.may_cross(&b, -t) {
                return Class::Keep;
            }
            let v = f.value(b.center());
            if v > t {
                Class::Outside
            } else if v < -t {
                Class::Inside
            } else {
                Class::Keep
            }
        }));
    }
    Ok(out)
}

/// Runs `per_brick` over `bricks` in parallel chunks with cancellation and progress.
fn sample_chunks(
    bricks: &[BrickCoord],
    ctx: &JobCtx,
    per_brick: &(dyn Fn(BrickCoord, &mut [f16]) + Sync),
) -> ImplicitResult<Vec<f16>> {
    let mut out = vec![f16::ZERO; bricks.len() * BRICK_SAMPLES];
    let n_chunks = bricks.len().div_ceil(BAKE_CHUNK).max(1);
    for (ci, (bs, vs)) in bricks
        .chunks(BAKE_CHUNK)
        .zip(out.chunks_mut(BAKE_CHUNK * BRICK_SAMPLES))
        .enumerate()
    {
        ctx.checkpoint()?;
        bs.par_iter()
            .zip(vs.par_chunks_mut(BRICK_SAMPLES))
            .for_each(|(b, v)| per_brick(*b, v));
        ctx.progress((ci + 1) as f32 / n_chunks as f32);
    }
    Ok(out)
}

fn brick_points(plan: &Plan, b: BrickCoord) -> Vec<Point3> {
    let base = b.min_cell();
    (0..BRICK_SAMPLES)
        .map(|s| {
            let l = [s % SPA, (s / SPA) % SPA, s / (SPA * SPA)];
            eval::sample_point(
                plan.origin,
                plan.h,
                [0, 1, 2].map(|a| base[a] + l[a] as i32),
            )
        })
        .collect()
}

/// Bake of any distance field.
struct FieldEngine<'a> {
    f: &'a dyn ScalarField,
}

impl Engine for FieldEngine<'_> {
    fn classify(&self, plan: &Plan, boxes: &[CellBox], ctx: &JobCtx) -> ImplicitResult<Vec<Class>> {
        classify_field(self.f, plan, boxes, ctx)
    }

    fn sample(&self, plan: &Plan, bricks: &[BrickCoord], ctx: &JobCtx) -> ImplicitResult<Vec<f16>> {
        sample_chunks(bricks, ctx, &|b, out| {
            let pts = brick_points(plan, b);
            let mut d = vec![0.0; BRICK_SAMPLES];
            self.f.values(&pts, &mut d);
            for (o, v) in out.iter_mut().zip(d) {
                *o = f16::from_f64((v / plan.h).clamp(-plan.clamp, plan.clamp));
            }
        })
    }

    fn backend(&self) -> Backend {
        Backend::Cpu
    }
}

/// Bake of a mesh SDF with sign propagation (see [`SampledGrid::bake_mesh`]).
struct MeshEngine<'a> {
    m: &'a MeshSdf,
}

fn find(parent: &mut [u16], mut i: usize) -> usize {
    while parent[i] as usize != i {
        let p = parent[i] as usize;
        parent[i] = parent[p];
        i = p;
    }
    i
}

impl Engine for MeshEngine<'_> {
    fn classify(&self, plan: &Plan, boxes: &[CellBox], ctx: &JobCtx) -> ImplicitResult<Vec<Class>> {
        classify_field(self.m, plan, boxes, ctx)
    }

    fn sample(&self, plan: &Plan, bricks: &[BrickCoord], ctx: &JobCtx) -> ImplicitResult<Vec<f16>> {
        let c_mm = plan.clamp * plan.h;
        // Two samples one cell apart share their sign when one of them is farther than a cell
        // from the surface (the open ball around it is empty and contains the other).
        let join = plan.h * (1.0 + 1e-9) + 1e-12;
        let closed = self.m.is_closed();
        sample_chunks(bricks, ctx, &|b, out| {
            let pts = brick_points(plan, b);
            let d: Vec<f64> = pts
                .iter()
                .map(|p| self.m.unsigned_within(*p, c_mm))
                .collect();
            let mut inside = vec![false; BRICK_SAMPLES];
            if closed {
                let mut parent: Vec<u16> = (0..BRICK_SAMPLES as u16).collect();
                for s in 0..BRICK_SAMPLES {
                    let l = [s % SPA, (s / SPA) % SPA, s / (SPA * SPA)];
                    for (a, step) in [1usize, SPA, SPA * SPA].into_iter().enumerate() {
                        if l[a] + 1 < SPA && d[s].max(d[s + step]) > join {
                            let (x, y) = (find(&mut parent, s), find(&mut parent, s + step));
                            if x != y {
                                parent[x.max(y)] = x.min(y) as u16;
                            }
                        }
                    }
                }
                // One winding query per component, at its sample farthest from the surface
                // (lowest index on ties).
                let mut rep = vec![usize::MAX; BRICK_SAMPLES];
                for s in 0..BRICK_SAMPLES {
                    let r = find(&mut parent, s);
                    if rep[r] == usize::MAX || d[s] > d[rep[r]] {
                        rep[r] = s;
                    }
                }
                let mut sign = vec![None::<bool>; BRICK_SAMPLES];
                for (s, ins) in inside.iter_mut().enumerate() {
                    let r = find(&mut parent, s);
                    *ins = *sign[r].get_or_insert_with(|| self.m.is_inside(pts[rep[r]]));
                }
            } else {
                for (s, p) in pts.iter().enumerate() {
                    inside[s] = self.m.is_inside(*p);
                }
            }
            for s in 0..BRICK_SAMPLES {
                let v = if inside[s] { -d[s] } else { d[s] };
                out[s] = f16::from_f64((v / plan.h).clamp(-plan.clamp, plan.clamp));
            }
        })
    }

    fn backend(&self) -> Backend {
        Backend::Cpu
    }
}

// ── graphs ─────────────────────────────────────────────────────────────────────────────────

impl SdfGraph {
    /// The same graph with every mesh SDF node baked to a distance grid at `cell_size` (band =
    /// the mesh's band, box = the mesh's bounds grown by the band and one cell), so it can be
    /// sampled on the GPU. Mesh nodes whose face groups an [`Node::InBody`] reads (open faces,
    /// solid regions) stay. Progress and cancel through `ctx`.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a cell size that is not positive or a mesh with an
    /// infinite band; the errors of [`SampledGrid::bake_mesh`] and [`GraphBuilder::finish`].
    pub fn with_baked_meshes(&self, cell_size: f64, ctx: &JobCtx) -> ImplicitResult<SdfGraph> {
        if !(cell_size.is_finite() && cell_size > 0.0) {
            return Err(invalid("cell_size", format!("{cell_size} (must be > 0)")));
        }
        let nodes = self.nodes();
        let mut keep = vec![false; nodes.len()];
        for n in nodes {
            if let Node::InBody {
                body,
                skin,
                solid_regions,
                ..
            } = n
            {
                let groups = !solid_regions.is_empty()
                    || skin.as_ref().is_some_and(|s| !s.open_groups.is_empty());
                if groups {
                    keep[body.0 as usize] = true;
                }
            }
        }
        let todo: Vec<usize> = (0..nodes.len())
            .filter(|&i| matches!(nodes[i], Node::MeshSdf(_)) && !keep[i])
            .collect();
        let mut baked: std::collections::HashMap<*const MeshSdf, Arc<SampledGrid>> =
            std::collections::HashMap::new();
        let mut b = GraphBuilder::new();
        let mut done = 0usize;
        for (i, n) in nodes.iter().enumerate() {
            let node = match n {
                Node::MeshSdf(m) if todo.contains(&i) => {
                    let g = match baked.get(&Arc::as_ptr(m)) {
                        Some(g) => g.clone(),
                        None => {
                            let band = m.band();
                            if !band.is_finite() {
                                return Err(invalid("band", "baking needs a finite mesh band"));
                            }
                            let mb =
                                Aabb3::from_points(m.spatial().mesh().positions.iter().copied());
                            let bounds = mb.expanded(band + cell_size);
                            let k = todo.len() as f32;
                            let sub = ctx.sub(done as f32 / k, (done + 1) as f32 / k);
                            let g =
                                Arc::new(SampledGrid::bake_mesh(m, bounds, cell_size, band, &sub)?);
                            done += 1;
                            baked.insert(Arc::as_ptr(m), g.clone());
                            g
                        }
                    };
                    Node::Grid(g)
                }
                n => n.clone(),
            };
            b.add(node)?;
        }
        ctx.progress(1.0);
        b.finish(self.root())
    }
}
