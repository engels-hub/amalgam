//! Sampling an [`SdfGraph`] into sparse f16 bricks (IMP-02, design note §4).
//!
//! [`sample`] covers a [`SampleRequest`] box with cells of `cell_size` and runs three steps:
//! 1. **Tiles** (64³ cells): interval evaluation; a tile whose interval lies beyond
//!    `±band` is pruned and marked inside or outside.
//! 2. **Bricks** (8³ cells) of the surviving tiles: the same test.
//! 3. **Samples**: the 9³ cell corners of every kept brick, stored as f16 `d / cell_size`
//!    clamped to `±max(band / cell_size, 1)` in a CMP-02 [`BrickGrid`] with
//!    [`BrickLayout::CORNERS`].
//!
//! The GPU path ([`GpuEvaluator`]) runs all three steps with one WGSL interpreter (f32, rebased
//! to the request centre); the CPU path runs them with the f64 evaluators and rayon and is
//! bit-identical for any thread count. Both give the same brick layout for the same pruning
//! decisions; the GPU's f32 intervals are widened, so it may keep a few more bricks.
//!
//! Sample `ijk` (`0 ..= dims`) is the point `origin + ijk · cell_size`; `origin` is the
//! request's minimum corner and `dims` is the request's size in cells rounded up to whole
//! bricks.

mod gpu;

use amg_compute::f16;
use amg_compute::grid::{BrickCoord, BrickGrid, BrickLayout, Fill, Slot, TileBox};
use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use rayon::prelude::*;

pub use gpu::{GPU_POINT_REGS, GPU_SCALAR_REGS, GpuEvaluator};

use crate::interval::Interval;
use crate::{Backend, ImplicitError, ImplicitResult, SdfGraph};

/// Cells per brick edge.
const BRICK: i32 = 8;
/// Samples per brick axis (corner layout).
const SPA: usize = 9;
/// Samples per brick.
pub(crate) const BRICK_SAMPLES: usize = SPA * SPA * SPA;
/// Bricks per tile axis.
const TILE_BRICKS: i32 = 8;
/// Largest stored `|d / cell_size|` (below the f16 maximum of 65 504).
const MAX_CLAMP: f64 = 60_000.0;

/// What to sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SampleRequest {
    /// Box to cover, mm (its minimum corner is sample `(0, 0, 0)`).
    pub bounds: Aabb3,
    /// Cell edge, mm.
    pub cell_size: f64,
    /// Keep bricks that may reach `|d| < band`, mm (≥ 0; meshing wants about 2 cells).
    pub band: f64,
}

/// Result of [`sample`]: 8³-cell bricks of corner values plus inside/outside fills for the
/// pruned tiles and bricks (CMP-02 `Fill0` = outside, `Fill1` = inside).
#[derive(Clone)]
pub struct SdfBricks {
    grid: BrickGrid<f16>,
    origin: Point3,
    cell_size: f64,
    dims: [i32; 3],
    clamp: f64,
    backend: Backend,
}

impl std::fmt::Debug for SdfBricks {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SdfBricks")
            .field("origin", &self.origin)
            .field("cell_size", &self.cell_size)
            .field("dims", &self.dims)
            .field("bricks", &self.grid.brick_count())
            .field("backend", &self.backend)
            .finish_non_exhaustive()
    }
}

impl SdfBricks {
    /// Cell edge, mm.
    pub fn cell_size(&self) -> f64 {
        self.cell_size
    }

    /// The sampled box: `origin .. origin + dims · cell_size` (the request rounded up to whole
    /// bricks).
    pub fn bounds(&self) -> Aabb3 {
        let d = Vec3::new(
            f64::from(self.dims[0]),
            f64::from(self.dims[1]),
            f64::from(self.dims[2]),
        );
        Aabb3::new(self.origin, self.origin + d * self.cell_size)
    }

    /// Number of stored bricks.
    pub fn brick_count(&self) -> usize {
        self.grid.brick_count()
    }

    /// Signed distance at sample `ijk` in mm (f16 `d / cell_size` times the cell size,
    /// clamped to `±clamp() · cell_size`). `None` = pruned (the sign is known, see
    /// [`SdfBricks::is_inside`]) or outside `0 ..= dims`.
    pub fn sample(&self, ijk: [i32; 3]) -> Option<f32> {
        self.raw(ijk).map(|v| v * self.cell_size as f32)
    }

    /// True when sample `ijk` is inside (`d < 0`): from its value when stored, else from the
    /// fill of its pruned brick or tile. Outside `0 ..= dims`: `false`.
    pub fn is_inside(&self, ijk: [i32; 3]) -> bool {
        if let Some(v) = self.raw(ijk) {
            return v < 0.0;
        }
        if !self.in_range(ijk) {
            return false;
        }
        // The brick holding the sample, moved back inside the grid on its upper faces.
        let b = BrickCoord([0, 1, 2].map(|a| (ijk[a] / BRICK).min(self.dims[a] / BRICK - 1)));
        matches!(self.grid.lookup(b), Slot::Fill(Fill::Fill1))
    }

    /// The stored value `d / cell_size` at sample `ijk` (f16 widened to f32). A corner shared
    /// by several bricks is read from any stored one (they hold the same value).
    pub fn raw(&self, ijk: [i32; 3]) -> Option<f32> {
        if !self.in_range(ijk) {
            return None;
        }
        let home = ijk.map(|c| c.div_euclid(BRICK));
        // Corners on a brick face also live in the apron of the brick below.
        for m in 0..8u32 {
            let mut b = home;
            let mut ok = true;
            for a in 0..3 {
                if m & (1 << a) != 0 {
                    if ijk[a] % BRICK != 0 {
                        ok = false;
                        break;
                    }
                    b[a] -= 1;
                }
            }
            if !ok {
                continue;
            }
            if let Slot::Brick(_, data) = self.grid.lookup(BrickCoord(b)) {
                let l = [0, 1, 2].map(|a| (ijk[a] - b[a] * BRICK) as usize);
                return Some(data[l[0] + SPA * (l[1] + SPA * l[2])].to_f32());
            }
        }
        None
    }

    fn in_range(&self, ijk: [i32; 3]) -> bool {
        (0..3).all(|a| ijk[a] >= 0 && ijk[a] <= self.dims[a])
    }

    /// World position of sample `ijk`.
    pub fn point(&self, ijk: [i32; 3]) -> Point3 {
        sample_point(self.origin, self.cell_size, ijk)
    }

    /// Position of sample `(0, 0, 0)`.
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// Cells per axis (multiples of 8); samples run `0 ..= dims`.
    pub fn dims(&self) -> [i32; 3] {
        self.dims
    }

    /// The stored `|d / cell_size|` limit: `max(band / cell_size, 1)`.
    pub fn clamp(&self) -> f64 {
        self.clamp
    }

    /// The CMP-02 grid in index space (values `d / cell_size`; sample `ijk` = grid sample
    /// `ijk`), e.g. for a GPU upload (IMP-05).
    pub fn grid(&self) -> &BrickGrid<f16> {
        &self.grid
    }

    /// Where the sampling ran: [`Backend::Cpu`] or [`Backend::Gpu`].
    pub fn backend(&self) -> Backend {
        self.backend
    }

    /// Grid, origin, cell size, dims and clamp (IMP-12 builds a `SampledGrid` from them).
    pub(crate) fn into_parts(self) -> (BrickGrid<f16>, Point3, f64, [i32; 3], f64) {
        (
            self.grid,
            self.origin,
            self.cell_size,
            self.dims,
            self.clamp,
        )
    }
}

/// `origin + ijk · h`, the one formula both paths use.
pub(crate) fn sample_point(origin: Point3, h: f64, ijk: [i32; 3]) -> Point3 {
    Point3::new(
        origin.x + f64::from(ijk[0]) * h,
        origin.y + f64::from(ijk[1]) * h,
        origin.z + f64::from(ijk[2]) * h,
    )
}

/// Samples `g` over `req`.
///
/// - `Backend::Auto`: the GPU when `gpu` is given and the graph runs there (no mesh SDF or
///   lattice nodes — bake mesh SDFs first with [`SdfGraph::with_baked_meshes`] — at most [`GPU_SCALAR_REGS`] / [`GPU_POINT_REGS`] registers), else the CPU. A GPU
///   failure other than cancellation falls back to the CPU.
/// - `Backend::Cpu`: always the CPU (f64, rayon).
/// - `Backend::Gpu`: always the GPU.
///
/// Blocks until done: job threads only.
///
/// # Errors
/// [`ImplicitError::InvalidValue`] for a bad request (empty or infinite bounds, cell size not
/// positive, negative band, too many cells). With `Backend::Gpu`: [`ImplicitError::Gpu`]
/// without an evaluator, for a mesh SDF node, or on a GPU failure, and
/// [`ImplicitError::TapeTooLarge`] for a tape beyond the GPU register files.
/// [`ImplicitError::Cancelled`] when `ctx` is cancelled.
pub fn sample(
    g: &SdfGraph,
    req: &SampleRequest,
    backend: Backend,
    gpu: Option<&GpuEvaluator>,
    ctx: &JobCtx,
) -> ImplicitResult<SdfBricks> {
    let plan = Plan::new(req)?;
    match (backend, gpu) {
        (Backend::Cpu, _) | (Backend::Auto, None) => run(&plan, &CpuEngine { g }, ctx),
        (Backend::Gpu, None) => Err(ImplicitError::Gpu(
            "Backend::Gpu needs a GpuEvaluator".to_owned(),
        )),
        (Backend::Gpu, Some(ev)) => {
            let engine = ev.engine(g, &plan)?;
            run(&plan, &engine, ctx)
        }
        (Backend::Auto, Some(ev)) => {
            let gpu_result = ev
                .engine(g, &plan)
                .and_then(|engine| run(&plan, &engine, ctx));
            match gpu_result {
                Err(ImplicitError::Gpu(_) | ImplicitError::TapeTooLarge(_)) => {
                    run(&plan, &CpuEngine { g }, ctx)
                }
                other => other,
            }
        }
    }
}

/// Pruning decision for a box.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Class {
    /// `d > band` everywhere.
    Outside,
    /// `d < -band` everywhere.
    Inside,
    /// May reach `|d| ≤ band`.
    Keep,
}

impl Class {
    fn of_interval(iv: Interval, band: f64) -> Class {
        // NaN bounds compare false: kept.
        if iv.lo > band {
            Class::Outside
        } else if iv.hi < -band {
            Class::Inside
        } else {
            Class::Keep
        }
    }

    fn of_code(code: u32) -> Class {
        match code {
            0 => Class::Outside,
            1 => Class::Inside,
            _ => Class::Keep,
        }
    }
}

/// Cell box `[lo, hi)`.
pub(crate) type CellBox = ([i32; 3], [i32; 3]);

/// The grid geometry of a request.
#[derive(Clone, Debug)]
pub(crate) struct Plan {
    pub(crate) origin: Point3,
    pub(crate) h: f64,
    pub(crate) dims: [i32; 3],
    pub(crate) band: f64,
    pub(crate) clamp: f64,
    pub(crate) tile_box: TileBox,
    /// Rebasing centre of the GPU path (the request's centre).
    pub(crate) centre: Point3,
}

impl Plan {
    pub(crate) fn new(req: &SampleRequest) -> ImplicitResult<Plan> {
        let invalid = |field: &'static str, msg: String| ImplicitError::InvalidValue { field, msg };
        let b = req.bounds;
        if b.is_empty() || !(b.min.is_finite() && b.max.is_finite()) {
            return Err(invalid("bounds", format!("{b:?} is empty or not finite")));
        }
        let h = req.cell_size;
        if !(h.is_finite() && h > 0.0) {
            return Err(invalid("cell_size", format!("{h} (must be > 0)")));
        }
        if !(req.band.is_finite() && req.band >= 0.0) {
            return Err(invalid("band", format!("{} (must be ≥ 0)", req.band)));
        }
        let size = b.size();
        let mut dims = [0i32; 3];
        for (a, d) in dims.iter_mut().enumerate() {
            let cells = (size[a] / h).ceil().max(1.0);
            let rounded = (cells / f64::from(BRICK)).ceil() * f64::from(BRICK);
            if rounded > f64::from(1 << 24) {
                return Err(invalid(
                    "cell_size",
                    format!("{h} mm gives {cells} cells on axis {a}"),
                ));
            }
            *d = rounded as i32;
        }
        let tile_box =
            TileBox::covering(([0; 3], dims)).map_err(|e| invalid("cell_size", e.to_string()))?;
        Ok(Plan {
            origin: b.min,
            h,
            dims,
            band: req.band,
            clamp: (req.band / h).clamp(1.0, MAX_CLAMP),
            tile_box,
            centre: b.center(),
        })
    }

    fn brick_dims(&self) -> [i32; 3] {
        self.dims.map(|d| d / BRICK)
    }

    /// Tiles in root order with their cell boxes clipped to the grid.
    fn tiles(&self) -> Vec<([i32; 3], CellBox)> {
        (0..self.tile_box.tile_count())
            .map(|r| {
                let t = self.tile_box.tile_of_root(r);
                let edge = BRICK * TILE_BRICKS;
                let lo = t.map(|c| c * edge);
                let hi = [0, 1, 2].map(|a| (lo[a] + edge).min(self.dims[a]));
                (t, (lo, hi))
            })
            .collect()
    }

    /// The bricks of tile `t` inside the grid, in local Morton order (the CMP-02 candidate
    /// order).
    fn bricks_of_tile(&self, t: [i32; 3]) -> impl Iterator<Item = BrickCoord> + '_ {
        let bd = self.brick_dims();
        (0..512u32).filter_map(move |m| {
            let mut l = [0i32; 3];
            for bit in 0..3 {
                for (axis, c) in l.iter_mut().enumerate() {
                    *c |= (((m >> (3 * bit + axis as u32)) & 1) as i32) << bit;
                }
            }
            let b = [0, 1, 2].map(|a| t[a] * TILE_BRICKS + l[a]);
            (0..3).all(|a| b[a] < bd[a]).then_some(BrickCoord(b))
        })
    }

    pub(crate) fn aabb(&self, (lo, hi): CellBox) -> Aabb3 {
        Aabb3::new(
            sample_point(self.origin, self.h, lo),
            sample_point(self.origin, self.h, hi),
        )
    }
}

fn brick_box(b: BrickCoord) -> CellBox {
    let lo = b.min_cell();
    (lo, lo.map(|c| c + BRICK))
}

/// One backend of the three steps.
pub(crate) trait Engine {
    /// Classifies cell boxes.
    fn classify(&self, plan: &Plan, boxes: &[CellBox], ctx: &JobCtx) -> ImplicitResult<Vec<Class>>;
    /// `BRICK_SAMPLES` f16 values (`d / h`, clamped) per brick, x fastest.
    fn sample(&self, plan: &Plan, bricks: &[BrickCoord], ctx: &JobCtx) -> ImplicitResult<Vec<f16>>;
    /// Which backend this is.
    fn backend(&self) -> Backend;
}

/// The three steps, then the CMP-02 grid.
pub(crate) fn run(plan: &Plan, engine: &dyn Engine, ctx: &JobCtx) -> ImplicitResult<SdfBricks> {
    ctx.checkpoint()?;
    let tiles = plan.tiles();
    let boxes: Vec<CellBox> = tiles.iter().map(|t| t.1).collect();
    let tile_class = engine.classify(plan, &boxes, &ctx.sub(0.0, 0.05))?;
    ctx.progress(0.05);

    let mut candidates: Vec<BrickCoord> = Vec::new();
    for ((t, _), class) in tiles.iter().zip(&tile_class) {
        if *class == Class::Keep {
            candidates.extend(plan.bricks_of_tile(*t));
        }
    }
    let boxes: Vec<CellBox> = candidates.iter().map(|b| brick_box(*b)).collect();
    let brick_class = engine.classify(plan, &boxes, &ctx.sub(0.05, 0.2))?;
    ctx.progress(0.2);

    let kept: Vec<BrickCoord> = candidates
        .iter()
        .zip(&brick_class)
        .filter(|(_, c)| **c == Class::Keep)
        .map(|(b, _)| *b)
        .collect();
    let values = engine.sample(plan, &kept, &ctx.sub(0.2, 0.95))?;
    ctx.checkpoint()?;

    let clamp = f16::from_f64(plan.clamp);
    let grid_err = |e: amg_compute::ComputeError| ImplicitError::Gpu(e.to_string());
    let mut grid =
        BrickGrid::<f16>::new(BrickLayout::CORNERS, [clamp, -clamp], ([0; 3], plan.dims))
            .map_err(grid_err)?;
    for ((t, _), class) in tiles.iter().zip(&tile_class) {
        if *class == Class::Inside {
            grid.set_tile_fill(*t, Fill::Fill1).map_err(grid_err)?;
        }
    }
    for (b, class) in candidates.iter().zip(&brick_class) {
        if *class == Class::Inside {
            grid.set_fill(*b, Fill::Fill1).map_err(grid_err)?;
        }
    }
    for (b, data) in kept.iter().zip(values.chunks_exact(BRICK_SAMPLES)) {
        grid.insert(*b, data).map_err(grid_err)?;
    }
    grid.canonicalize();
    ctx.progress(1.0);
    Ok(SdfBricks {
        grid,
        origin: plan.origin,
        cell_size: plan.h,
        dims: plan.dims,
        clamp: plan.clamp,
        backend: engine.backend(),
    })
}

/// The CPU path: f64 interval and batch evaluators, rayon.
struct CpuEngine<'a> {
    g: &'a SdfGraph,
}

/// Bricks per parallel work item and cancellation check of the CPU sampler.
const CPU_SAMPLE_CHUNK: usize = 256;

impl Engine for CpuEngine<'_> {
    fn classify(&self, plan: &Plan, boxes: &[CellBox], ctx: &JobCtx) -> ImplicitResult<Vec<Class>> {
        let mut out = Vec::with_capacity(boxes.len());
        for chunk in boxes.chunks(16_384) {
            ctx.checkpoint()?;
            out.par_extend(
                chunk
                    .par_iter()
                    .map(|b| Class::of_interval(self.g.eval_interval(&plan.aabb(*b)), plan.band)),
            );
        }
        Ok(out)
    }

    fn sample(&self, plan: &Plan, bricks: &[BrickCoord], ctx: &JobCtx) -> ImplicitResult<Vec<f16>> {
        let mut out = vec![f16::ZERO; bricks.len() * BRICK_SAMPLES];
        let per_chunk = CPU_SAMPLE_CHUNK * BRICK_SAMPLES;
        let n_chunks = bricks.len().div_ceil(CPU_SAMPLE_CHUNK).max(1);
        for (ci, (bs, vs)) in bricks
            .chunks(CPU_SAMPLE_CHUNK)
            .zip(out.chunks_mut(per_chunk))
            .enumerate()
        {
            ctx.checkpoint()?;
            bs.par_iter()
                .zip(vs.par_chunks_mut(BRICK_SAMPLES))
                .for_each_init(
                    || (vec![Point3::ZERO; BRICK_SAMPLES], vec![0.0; BRICK_SAMPLES]),
                    |(pts, ds), (b, v)| {
                        let base = b.min_cell();
                        for (s, p) in pts.iter_mut().enumerate() {
                            let l = [s % SPA, (s / SPA) % SPA, s / (SPA * SPA)];
                            let ijk = [0, 1, 2].map(|a| base[a] + l[a] as i32);
                            *p = sample_point(plan.origin, plan.h, ijk);
                        }
                        self.g.eval_batch(pts, ds);
                        for (d, o) in ds.iter().zip(v.iter_mut()) {
                            *o = f16::from_f64((d / plan.h).clamp(-plan.clamp, plan.clamp));
                        }
                    },
                );
            ctx.progress((ci + 1) as f32 / n_chunks as f32);
        }
        Ok(out)
    }

    fn backend(&self) -> Backend {
        Backend::Cpu
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(min: f64, max: f64, h: f64, band: f64) -> SampleRequest {
        SampleRequest {
            bounds: Aabb3::new(Point3::splat(min), Point3::splat(max)),
            cell_size: h,
            band,
        }
    }

    #[test]
    fn plan_rounds_up_to_whole_bricks() {
        let p = Plan::new(&req(-1.0, 1.0, 0.1, 0.2)).unwrap();
        assert_eq!(p.dims, [24; 3]);
        assert_eq!(p.tiles().len(), 1);
        assert_eq!(p.bricks_of_tile([0; 3]).count(), 27);
        assert!((p.clamp - 2.0).abs() < 1e-12);
        let p = Plan::new(&req(0.0, 1.0, 1.0, 0.0)).unwrap();
        assert_eq!(p.dims, [8; 3]);
        assert!((p.clamp - 1.0).abs() < 1e-12);
    }

    #[test]
    fn bad_requests_are_invalid_values() {
        let empty = SampleRequest {
            bounds: Aabb3 {
                min: Point3::splat(1.0),
                max: Point3::splat(-1.0),
            },
            ..req(-1.0, 1.0, 0.1, 0.1)
        };
        for r in [
            empty,
            req(-1.0, 1.0, 0.0, 0.1),
            req(-1.0, 1.0, f64::NAN, 0.1),
            req(-1.0, 1.0, 0.1, -1.0),
            req(-1e9, 1e9, 1e-3, 0.1),
        ] {
            assert!(
                matches!(Plan::new(&r), Err(ImplicitError::InvalidValue { .. })),
                "{r:?}"
            );
        }
    }

    #[test]
    fn bricks_of_a_tile_follow_the_candidate_order() {
        let p = Plan::new(&req(0.0, 128.0, 1.0, 1.0)).unwrap();
        let tb = p.tile_box;
        let mut last = None;
        for (t, _) in p.tiles() {
            for b in p.bricks_of_tile(t) {
                let i = tb.candidate_index(b).unwrap();
                assert!(last.is_none_or(|l| l < i));
                last = Some(i);
            }
        }
    }
}
