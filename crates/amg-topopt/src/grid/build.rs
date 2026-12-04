//! Design-space voxelisation (GEN-02, note §4): [`build_grid`].
//!
//! Every body is a closed triangle mesh behind a [`MeshSdf`] (IMP-03). An element belongs to a
//! body with threshold `t` when its centre `c` has signed distance `d(c) ≤ t`:
//! `t = offset + ½·h_min` for preserves (dilated half a cell so thin plates still get cells),
//! `t = offset` for obstacles and the starting shape. The test is evaluated as
//! `unsigned(c) ≤ t || is_inside(c)`, which equals `signed(c) ≤ t` for `t ≥ 0` and does not
//! depend on the SDF's band (a body whose band is not above `t` gets a wider `MeshSdf` over the
//! same spatial index).
//!
//! Cost: an octree descent over each body's box. A box of cell centres whose centre has no
//! surface within `half_diagonal + t` is on one side of a closed mesh, so one inside test
//! classifies all its cells; only boxes near the surface are evaluated per cell. Every query
//! is a pure function of the mesh and the point, so the result is the same for any thread
//! count.

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use amg_core::{Aabb3, Point3};
use amg_fem::{FemDiagnostic, Severity};
use amg_implicit::MeshSdf;
use amg_jobs::JobCtx;
use amg_mesh::{BvhOpts, IndexedMesh, MeshError, MeshSpatial};
use rayon::prelude::*;

use super::{Cell, GridFrame, Resolution, SymmetryPlane, symmetric_hull};
use crate::{Axis, AxisDir, TopoptError};

/// Default design bounds padding: a fraction of the largest side, added per side (note §4.2).
pub const BOUNDS_PADDING: f64 = 0.1;
/// A preserve with at least this share of its cells in runs of one or two cells along some
/// axis gets a [`codes::THIN_PRESERVE`] warning.
pub const THIN_PRESERVE_SHARE: f64 = 0.2;
/// [`DesignGrid::owner`] of a cell no body claimed.
pub const NO_OWNER: u16 = u16::MAX;
/// Share of the fixed cells symmetrisation may change before [`codes::ASYMMETRIC_SPACE`].
const ASYMMETRY_SHARE: f64 = 0.05;
/// Octree leaves of at most this many cells per axis are evaluated cell by cell.
const LEAF: u32 = 2;
/// Top-level box edge, cells (a power of two times [`LEAF`]).
const TOP: u32 = 16;

/// Stable codes of the diagnostics [`build_grid`] returns in [`DesignGrid::warnings`].
pub mod codes {
    /// A preserve is thinner than about two cells in places (warning, note §4.3).
    pub const THIN_PRESERVE: &str = "thin-preserve";
    /// A preserve reaches outside explicit design bounds; cells outside the grid are lost
    /// (warning).
    pub const PRESERVE_CLIPPED: &str = "preserve-clipped";
    /// A preserve got no cell (outside the grid, or smaller than a cell; warning).
    pub const PRESERVE_NO_CELLS: &str = "preserve-no-cells";
    /// Mirroring across the symmetry planes changed more than 5 % of the fixed cells: the
    /// preserves or obstacles are not symmetric (warning).
    pub const ASYMMETRIC_SPACE: &str = "asymmetric-design-space";
}

/// One closed body of the design space, in world coordinates, with its offset.
#[derive(Clone, Debug)]
pub struct SpaceBody {
    /// Signed distance to the body's tessellation (IMP-03).
    pub sdf: Arc<MeshSdf>,
    /// World bounds of the body (without the offset).
    pub bounds: Aabb3,
    /// Offset, mm (`≥ 0`): an obstacle grows by it, a preserve too (before the half-cell
    /// dilation).
    pub offset: f64,
    /// Name for diagnostics (the body's name in the document).
    pub label: String,
}

impl SpaceBody {
    /// A body over an existing SDF; `bounds` is the mesh's bounding box.
    pub fn new(sdf: Arc<MeshSdf>, offset: f64, label: impl Into<String>) -> SpaceBody {
        let bounds = sdf.spatial().mesh().aabb();
        SpaceBody {
            sdf,
            bounds,
            offset,
            label: label.into(),
        }
    }

    /// A body from a closed triangle mesh: builds the MESH-03 spatial index and winding tree
    /// (cancellable through `ctx`) and a [`MeshSdf`] with band `offset + 2 mm`
    /// ([`build_grid`] widens the band itself when a cell size needs more).
    ///
    /// # Errors
    /// [`TopoptError::Cancelled`], or [`TopoptError::Invalid`] if the index cannot be built.
    pub fn from_mesh(
        mesh: Arc<IndexedMesh>,
        offset: f64,
        label: impl Into<String>,
        ctx: &JobCtx,
    ) -> Result<SpaceBody, TopoptError> {
        let label = label.into();
        let mesh_err = |e: MeshError| match e {
            MeshError::Cancelled => TopoptError::Cancelled,
            e => TopoptError::Invalid(format!("body `{label}`: {e}")),
        };
        let spatial = MeshSpatial::build(mesh, &BvhOpts::default(), ctx).map_err(mesh_err)?;
        spatial.prepare_winding(ctx).map_err(mesh_err)?;
        let band = offset.max(0.0) + 2.0;
        let sdf = MeshSdf::new(Arc::new(spatial), if band.is_finite() { band } else { 2.0 });
        Ok(SpaceBody::new(Arc::new(sdf), offset, label))
    }

    fn check(&self, what: &str) -> Result<(), TopoptError> {
        if !(self.offset.is_finite() && self.offset >= 0.0) {
            return Err(TopoptError::Invalid(format!(
                "{what} `{}` has offset {} (must be finite and ≥ 0)",
                self.label, self.offset
            )));
        }
        Ok(())
    }
}

/// The design space of one study run (note §4.1).
#[derive(Clone, Debug)]
pub struct DesignSpace {
    /// Preserve bodies (kept solid; boundary conditions go on them).
    pub preserves: Vec<SpaceBody>,
    /// Obstacle bodies (kept empty, grown by their offset).
    pub obstacles: Vec<SpaceBody>,
    /// Optional starting shape: initial density 1 inside it.
    pub starting_shape: Option<SpaceBody>,
    /// Only cells inside the starting shape are designable (shape optimisation, GEN-10).
    pub restrict_to_starting_shape: bool,
    /// Explicit design bounds; `None` = [`default_bounds`].
    pub bounds: Option<Aabb3>,
    /// Extra boxes the default bounds must contain (load targets, from the caller).
    pub extra_bounds: Vec<Aabb3>,
    /// World planes `x_axis = at`; axis-aligned, at most one per axis.
    pub symmetry: Vec<(Axis, f64)>,
    /// Grid resolution.
    pub resolution: Resolution,
    /// Additive studies: build direction and overhang angle α (rad) set the voxel aspect
    /// `h_build = h·tan α` (note §7.2).
    pub build: Option<(AxisDir, f64)>,
    /// Multigrid levels the solver will use: dims are multiples of `2^(mg_levels − 1)`
    /// (0 and 1 mean no rounding).
    pub mg_levels: u32,
}

impl Default for DesignSpace {
    /// No bodies, default resolution, no symmetry, no build direction, one level.
    fn default() -> Self {
        DesignSpace {
            preserves: Vec::new(),
            obstacles: Vec::new(),
            starting_shape: None,
            restrict_to_starting_shape: false,
            bounds: None,
            extra_bounds: Vec::new(),
            symmetry: Vec::new(),
            resolution: Resolution::default(),
            build: None,
            mg_levels: 1,
        }
    }
}

/// The classified grid.
#[derive(Clone, Debug)]
pub struct DesignGrid {
    /// The element grid.
    pub frame: GridFrame,
    /// State per element, `len == frame.elem_count()`.
    pub cells: Vec<Cell>,
    /// Index into [`DesignSpace::preserves`] of a [`Cell::Preserve`] (the lowest-index
    /// preserve containing it), into [`DesignSpace::obstacles`] of a [`Cell::Obstacle`], and
    /// [`NO_OWNER`] for design and void cells. Mirrored cells take their source's owner.
    pub owner: Vec<u16>,
    /// Initial physical density per element: the initial fraction for design cells (1 inside
    /// a starting shape), 1 for preserves, 0 for obstacles and void. `len == elem_count`.
    pub initial: Vec<f32>,
    /// The symmetry planes on the grid, in [`DesignSpace::symmetry`] order.
    pub symmetry: Vec<SymmetryPlane>,
    /// Warnings ([`codes`]).
    pub warnings: Vec<FemDiagnostic>,
}

impl DesignGrid {
    /// Number of cells in state `c`.
    pub fn count(&self, c: Cell) -> usize {
        self.cells.par_iter().filter(|&&x| x == c).count()
    }

    /// The element mirrored across every symmetry plane into the lower half (the
    /// representative of `e`'s mirror orbit; `e` itself without symmetry).
    pub fn representative(&self, e: usize) -> usize {
        let mut ijk = self.frame.elem_ijk(e);
        for p in &self.symmetry {
            let a = p.axis.index();
            if ijk[a] >= p.node_plane {
                ijk[a] = p.mirror(ijk[a]);
            }
        }
        self.frame.elem_index(ijk)
    }

    /// Element → design variable (after symmetry reduction: mirrored elements share one) and
    /// the variable count. Fixed cells map to `u32::MAX`. Variables are numbered in element
    /// order of their representatives.
    pub fn variable_map(&self) -> (Vec<u32>, usize) {
        let mut map = vec![u32::MAX; self.cells.len()];
        let mut n = 0u32;
        for e in 0..self.cells.len() {
            if self.cells[e] != Cell::Design {
                continue;
            }
            let r = self.representative(e);
            // `r ≤ e` (mirroring into the lower half lowers the flat index) and cell states
            // are mirror-identical, so `map[r]` is set already unless `r == e`.
            if r == e || map[r] == u32::MAX {
                map[e] = n;
                n += 1;
            } else {
                map[e] = map[r];
            }
        }
        (map, n as usize)
    }
}

/// The default design bounds (note §4.2): the box of the preserves (grown by their offsets),
/// the starting shape and the extra boxes, padded by [`BOUNDS_PADDING`] of its largest side per
/// side. `None` if there is nothing with a box.
pub fn default_bounds(space: &DesignSpace) -> Option<Aabb3> {
    let mut b = Aabb3::EMPTY;
    for p in &space.preserves {
        if !p.bounds.is_empty() {
            b = b.union(&p.bounds.expanded(p.offset.max(0.0)));
        }
    }
    if let Some(s) = &space.starting_shape
        && !s.bounds.is_empty()
    {
        b = b.union(&s.bounds);
    }
    for e in &space.extra_bounds {
        if !e.is_empty() {
            b = b.union(e);
        }
    }
    if b.is_empty() || !b.diagonal().is_finite() {
        return None;
    }
    Some(b.expanded(BOUNDS_PADDING * b.size().max_element()))
}

/// Builds and classifies the design grid (note §4.2–4.4).
///
/// Bounds: [`DesignSpace::bounds`] or [`default_bounds`]; the frame is
/// [`GridFrame::plan_aligned`]. Cells, in this order (note §4.3):
/// 1. `Preserve`: the centre is within `offset + ½·h_min` of a preserve (or inside it);
/// 2. `Obstacle`: within `offset` of an obstacle (or inside it);
/// 3. `Design`: the centre is inside the design bounds (and, with
///    [`DesignSpace::restrict_to_starting_shape`], inside the starting shape);
/// 4. `Void`: the rest (multigrid padding, outside a restricting starting shape).
///
/// Then every mirror orbit takes the state of its highest-priority member ([`Cell::priority`]),
/// so the states are exactly mirror-symmetric. `initial_fraction` (`0..=1`) is the initial
/// density of design cells outside the starting shape.
///
/// # Errors
/// - [`TopoptError::PreserveInObstacle`] when a cell centre lies inside a preserve body and an
///   obstacle body (both proper, without offsets or dilation), naming the lowest-index pair;
///   a preserve that only touches an obstacle or reaches into its offset is not an error (the
///   preserve wins those cells);
/// - [`TopoptError::EmptySpace`] with no bounds or no design cell;
/// - [`TopoptError::Invalid`] for bad inputs (see [`GridFrame::plan_aligned`]; negative
///   offsets, more than 65 535 bodies of a kind, a restricting starting shape that is not
///   given, an initial fraction outside `0..=1`);
/// - [`TopoptError::Cancelled`].
pub fn build_grid(
    space: &DesignSpace,
    initial_fraction: f64,
    ctx: &JobCtx,
) -> Result<DesignGrid, TopoptError> {
    if !(0.0..=1.0).contains(&initial_fraction) {
        return Err(TopoptError::Invalid(format!(
            "initial fraction {initial_fraction} outside 0..=1"
        )));
    }
    for (list, what) in [
        (&space.preserves, "preserve"),
        (&space.obstacles, "obstacle"),
    ] {
        if list.len() >= usize::from(NO_OWNER) {
            return Err(TopoptError::Invalid(format!("too many {what} bodies")));
        }
        for b in list.iter() {
            b.check(what)?;
        }
    }
    if let Some(s) = &space.starting_shape {
        s.check("starting shape")?;
    } else if space.restrict_to_starting_shape {
        return Err(TopoptError::Invalid(
            "the design space is restricted to a starting shape, but none is given".to_owned(),
        ));
    }
    let bounds = match space.bounds {
        Some(b) => b,
        None => default_bounds(space).ok_or_else(|| {
            TopoptError::EmptySpace("no preserve, starting shape or bounds".to_owned())
        })?,
    };
    let design_box = symmetric_hull(&bounds, &space.symmetry)?;
    let (frame, symmetry) = GridFrame::plan_aligned(
        &bounds,
        space.resolution,
        space.build,
        &space.symmetry,
        space.mg_levels,
    )?;
    ctx.checkpoint()?;
    let n = frame.elem_count();
    let h_min = frame.h_min();

    // Progress: one equal share per body.
    let bodies =
        space.preserves.len() + space.obstacles.len() + usize::from(space.starting_shape.is_some());
    #[allow(clippy::cast_precision_loss, reason = "body counts are small")]
    let share = 0.95 / bodies.max(1) as f32;
    let mut step = 0usize;
    let mut next_ctx = || {
        #[allow(clippy::cast_precision_loss, reason = "body counts are small")]
        let lo = share * step as f32;
        step += 1;
        ctx.sub(lo, lo + share)
    };

    let pres: Vec<Vec<u32>> = space
        .preserves
        .iter()
        .map(|b| members(&frame, b, b.offset + 0.5 * h_min, &next_ctx()))
        .collect::<Result<_, _>>()?;
    let obst: Vec<Vec<u32>> = space
        .obstacles
        .iter()
        .map(|b| members(&frame, b, b.offset, &next_ctx()))
        .collect::<Result<_, _>>()?;
    let start: Option<Vec<u32>> = space
        .starting_shape
        .as_ref()
        .map(|b| members(&frame, b, b.offset, &next_ctx()))
        .transpose()?;

    let mut cells = vec![Cell::Void; n];
    let mut owner = vec![NO_OWNER; n];
    for (pi, list) in pres.iter().enumerate() {
        let pi = u16::try_from(pi).unwrap_or(NO_OWNER);
        for &e in list {
            let e = e as usize;
            if cells[e] == Cell::Void {
                cells[e] = Cell::Preserve;
                owner[e] = pi;
            }
        }
    }
    check_overlap(space, &frame, &cells, &pres, &obst)?;
    for (oi, list) in obst.iter().enumerate() {
        let oi = u16::try_from(oi).unwrap_or(NO_OWNER);
        for &e in list {
            let e = e as usize;
            if cells[e] == Cell::Void {
                cells[e] = Cell::Obstacle;
                owner[e] = oi;
            }
        }
    }
    ctx.checkpoint()?;

    // Design cells and initial densities.
    let mut in_start = vec![false; if start.is_some() { n } else { 0 }];
    if let Some(list) = &start {
        for &e in list {
            in_start[e as usize] = true;
        }
    }
    let lo = design_box.min;
    let hi = design_box.max;
    #[allow(clippy::cast_possible_truncation, reason = "a fraction in 0..=1")]
    let f0 = initial_fraction as f32;
    let mut initial = vec![0f32; n];
    cells
        .par_iter_mut()
        .zip(initial.par_iter_mut())
        .enumerate()
        .for_each(|(e, (c, x))| {
            let inside_start = start.is_some() && in_start[e];
            if *c == Cell::Void {
                let p = frame.elem_center(e);
                let in_box = (0..3).all(|a| p[a] >= lo[a] && p[a] <= hi[a]);
                if in_box && (!space.restrict_to_starting_shape || inside_start) {
                    *c = Cell::Design;
                }
            }
            *x = match *c {
                Cell::Design if inside_start => 1.0,
                Cell::Design => f0,
                other => other.fixed_density().unwrap_or(0.0),
            };
        });
    drop(in_start);

    let mut warnings = Vec::new();
    let changed = symmetrize(&frame, &symmetry, &mut cells, &mut owner, &mut initial);
    let fixed = cells
        .par_iter()
        .filter(|c| matches!(c, Cell::Preserve | Cell::Obstacle))
        .count();
    #[allow(clippy::cast_precision_loss, reason = "cell counts are far below 2^53")]
    if changed > 0 && changed as f64 > ASYMMETRY_SHARE * fixed as f64 {
        warnings.push(FemDiagnostic::new(
            Severity::Warning,
            codes::ASYMMETRIC_SPACE,
            format!(
                "the preserves and obstacles are not symmetric about the symmetry planes: \
                 mirroring changed {changed} of {fixed} fixed cells"
            ),
        ));
    }
    if cells.par_iter().all(|&c| c != Cell::Design) {
        return Err(TopoptError::EmptySpace(
            "no cell of the design bounds is left to optimise".to_owned(),
        ));
    }
    preserve_warnings(space, &frame, &cells, &owner, &mut warnings);
    ctx.progress(1.0);
    Ok(DesignGrid {
        frame,
        cells,
        owner,
        initial,
        symmetry,
        warnings,
    })
}

/// Sorted flat indices of the elements whose centre is within `t` of `body` or inside it.
fn members(
    frame: &GridFrame,
    body: &SpaceBody,
    t: f64,
    ctx: &JobCtx,
) -> Result<Vec<u32>, TopoptError> {
    ctx.checkpoint()?;
    // A band at or below `t` would clamp distances to `≤ t`: widen it over the same index.
    let wide;
    let sdf: &MeshSdf = if body.sdf.band() > t {
        &body.sdf
    } else {
        wide = MeshSdf::new(
            body.sdf.spatial().clone(),
            t + 2.0 * frame.h.iter().copied().fold(0.0, f64::max),
        );
        &wide
    };
    let mesh_box = sdf.spatial().mesh().aabb();
    let bx = if body.bounds.is_empty() {
        mesh_box
    } else {
        mesh_box.union(&body.bounds)
    };
    if bx.is_empty() {
        return Ok(Vec::new());
    }
    let bx = bx.expanded(t * (1.0 + 1e-9) + 1e-9);
    // Element index range whose centres can lie in `bx`.
    let mut lo = [0u32; 3];
    let mut hi = [0u32; 3];
    for a in 0..3 {
        let to_index = |x: f64| (x - frame.origin[a]) / frame.h[a] - 0.5;
        let l = to_index(bx.min[a]).ceil().max(0.0);
        let u = to_index(bx.max[a])
            .floor()
            .min(f64::from(frame.dims[a]) - 1.0);
        if l.is_nan() || u.is_nan() || l > u {
            return Ok(Vec::new());
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "l and u are integers in 0..dims, checked above"
        )]
        {
            lo[a] = l as u32;
            hi[a] = u as u32;
        }
    }
    // Top-level boxes of TOP³ cells, evaluated in parallel.
    let tops: Vec<[u32; 3]> = {
        let steps = |a: usize| (lo[a]..=hi[a]).step_by(TOP as usize);
        steps(2)
            .flat_map(|k| steps(1).flat_map(move |j| steps(0).map(move |i| [i, j, k])))
            .collect()
    };
    let done = AtomicUsize::new(0);
    let total = tops.len().max(1);
    let lists: Vec<Vec<u32>> = tops
        .par_iter()
        .map(|&b0| {
            ctx.checkpoint()?;
            let b1 = [0, 1, 2].map(|a| (b0[a] + TOP - 1).min(hi[a]));
            let mut out = Vec::new();
            descend(frame, sdf, t, b0, b1, &mut out);
            let d = done.fetch_add(1, Ordering::Relaxed) + 1;
            if d.is_multiple_of(64) {
                #[allow(clippy::cast_precision_loss, reason = "progress only")]
                ctx.progress(d as f32 / total as f32);
            }
            Ok(out)
        })
        .collect::<Result<_, TopoptError>>()?;
    let mut all: Vec<u32> = lists.concat();
    all.par_sort_unstable();
    ctx.progress(1.0);
    Ok(all)
}

/// Classifies the cells `b0..=b1` (inclusive) into `out`.
fn descend(
    frame: &GridFrame,
    sdf: &MeshSdf,
    t: f64,
    b0: [u32; 3],
    b1: [u32; 3],
    out: &mut Vec<u32>,
) {
    let c0 = frame.elem_center_ijk(b0);
    let c1 = frame.elem_center_ijk(b1);
    let c = Point3::new(
        0.5 * (c0.x + c1.x),
        0.5 * (c0.y + c1.y),
        0.5 * (c0.z + c1.z),
    );
    let r = 0.5 * (c1 - c0).length();
    if sdf.is_closed() && r > 0.0 {
        // No surface within r + t of the centre: every cell centre is farther than t from it
        // and on the same side (closed mesh), so one inside test decides all of them. The
        // slack covers rounding in the centre, the radius and the BVH distance.
        let reach = (r + t) * (1.0 + 1e-9) + 1e-9;
        if sdf.spatial().closest_point(c, reach).is_none() {
            if sdf.is_inside(c) {
                push_box(frame, b0, b1, out);
            }
            return;
        }
    }
    let span = [0, 1, 2].map(|a| b1[a] - b0[a] + 1);
    if span.iter().all(|&s| s <= LEAF) {
        for k in b0[2]..=b1[2] {
            for j in b0[1]..=b1[1] {
                for i in b0[0]..=b1[0] {
                    let p = frame.elem_center_ijk([i, j, k]);
                    if sdf.unsigned(p) <= t || sdf.is_inside(p) {
                        push_index(frame, [i, j, k], out);
                    }
                }
            }
        }
        return;
    }
    // Split every axis longer than one cell in two.
    let halves = |a: usize| -> [(u32, u32); 2] {
        if span[a] > 1 {
            let m = b0[a] + span[a] / 2;
            [(b0[a], m - 1), (m, b1[a])]
        } else {
            [(b0[a], b1[a]), (1, 0)] // second half empty
        }
    };
    let (hx, hy, hz) = (halves(0), halves(1), halves(2));
    for z in hz {
        for y in hy {
            for x in hx {
                if x.0 <= x.1 && y.0 <= y.1 && z.0 <= z.1 {
                    descend(frame, sdf, t, [x.0, y.0, z.0], [x.1, y.1, z.1], out);
                }
            }
        }
    }
}

fn push_box(frame: &GridFrame, b0: [u32; 3], b1: [u32; 3], out: &mut Vec<u32>) {
    for k in b0[2]..=b1[2] {
        for j in b0[1]..=b1[1] {
            for i in b0[0]..=b1[0] {
                push_index(frame, [i, j, k], out);
            }
        }
    }
}

fn push_index(frame: &GridFrame, ijk: [u32; 3], out: &mut Vec<u32>) {
    // Grids have at most MAX_VOXELS (8 M) elements, so indices fit u32.
    out.push(u32::try_from(frame.elem_index(ijk)).unwrap_or(u32::MAX));
}

/// Fails with [`TopoptError::PreserveInObstacle`] when a cell centre lies inside both a
/// preserve and an obstacle body (proper, no offset or dilation): the lowest (preserve,
/// obstacle) index pair is named.
fn check_overlap(
    space: &DesignSpace,
    frame: &GridFrame,
    cells: &[Cell],
    pres: &[Vec<u32>],
    obst: &[Vec<u32>],
) -> Result<(), TopoptError> {
    // Candidates: cells claimed by a preserve and by an obstacle (at their thresholds).
    let mut cand: Vec<(usize, usize, u32)> = Vec::new();
    for (oi, list) in obst.iter().enumerate() {
        for &e in list {
            if cells[e as usize] != Cell::Preserve {
                continue;
            }
            for (pi, pl) in pres.iter().enumerate() {
                if pl.binary_search(&e).is_ok() {
                    cand.push((pi, oi, e));
                }
            }
        }
    }
    let hit = cand
        .par_iter()
        .filter(|&&(pi, oi, e)| {
            let p = frame.elem_center(e as usize);
            space.preserves[pi].sdf.is_inside(p) && space.obstacles[oi].sdf.is_inside(p)
        })
        .map(|&(pi, oi, _)| (pi, oi))
        .min();
    match hit {
        Some((pi, oi)) => Err(TopoptError::PreserveInObstacle {
            preserve: space.preserves[pi].label.clone(),
            obstacle: space.obstacles[oi].label.clone(),
        }),
        None => Ok(()),
    }
}

/// Makes the states mirror-symmetric: every mirrored pair takes the higher-priority state
/// (with its owner) and the larger initial density. Returns how many cells changed state.
fn symmetrize(
    frame: &GridFrame,
    planes: &[SymmetryPlane],
    cells: &mut [Cell],
    owner: &mut [u16],
    initial: &mut [f32],
) -> usize {
    let mut changed = 0;
    for p in planes {
        let a = p.axis.index();
        for e in 0..cells.len() {
            let ijk = frame.elem_ijk(e);
            if ijk[a] >= p.node_plane {
                continue;
            }
            let mut m = ijk;
            m[a] = p.mirror(ijk[a]);
            let f = frame.elem_index(m);
            if cells[e] != cells[f] {
                changed += 1;
                let (w, l) = if cells[e].priority() >= cells[f].priority() {
                    (e, f)
                } else {
                    (f, e)
                };
                cells[l] = cells[w];
                owner[l] = owner[w];
                initial[l] = initial[w];
            } else if initial[e].to_bits() != initial[f].to_bits() {
                let x = initial[e].max(initial[f]);
                initial[e] = x;
                initial[f] = x;
            }
        }
    }
    changed
}

/// Clipped, empty and thin preserves (note §4.3).
fn preserve_warnings(
    space: &DesignSpace,
    frame: &GridFrame,
    cells: &[Cell],
    owner: &[u16],
    warnings: &mut Vec<FemDiagnostic>,
) {
    let np = space.preserves.len();
    if np == 0 {
        return;
    }
    if let Some(b) = space.bounds {
        let tol = 1e-9 * b.size().max_element();
        for p in &space.preserves {
            let pb = p.bounds.expanded(p.offset);
            let inside = (0..3).all(|a| pb.min[a] >= b.min[a] - tol && pb.max[a] <= b.max[a] + tol);
            if !inside && !pb.is_empty() {
                warnings.push(
                    FemDiagnostic::new(
                        Severity::Warning,
                        codes::PRESERVE_CLIPPED,
                        format!(
                            "preserve `{}` reaches outside the design bounds; the part outside \
                             the grid is ignored",
                            p.label
                        ),
                    )
                    .with_target(p.label.clone()),
                );
            }
        }
    }
    // Thin cells: preserve cells in a run of at most two preserve cells along some axis.
    let thin = thin_cells(frame, cells);
    let mut total = vec![0usize; np];
    let mut thin_n = vec![0usize; np];
    for e in 0..cells.len() {
        if cells[e] == Cell::Preserve {
            let o = usize::from(owner[e]);
            if o < np {
                total[o] += 1;
                if thin[e] {
                    thin_n[o] += 1;
                }
            }
        }
    }
    for (i, p) in space.preserves.iter().enumerate() {
        if total[i] == 0 {
            warnings.push(
                FemDiagnostic::new(
                    Severity::Warning,
                    codes::PRESERVE_NO_CELLS,
                    format!(
                        "preserve `{}` got no voxel: it lies outside the grid, is smaller \
                         than a cell or inside another preserve",
                        p.label
                    ),
                )
                .with_target(p.label.clone()),
            );
            continue;
        }
        #[allow(clippy::cast_precision_loss, reason = "cell counts are far below 2^53")]
        let share = thin_n[i] as f64 / total[i] as f64;
        if share >= THIN_PRESERVE_SHARE {
            warnings.push(
                FemDiagnostic::new(
                    Severity::Warning,
                    codes::THIN_PRESERVE,
                    format!(
                        "preserve `{}` is thinner than two voxels ({:.3} mm) in places \
                         ({:.0} % of its voxels): it is kept, but loads on it are resolved \
                         coarsely; use a finer resolution or thicken it",
                        p.label,
                        2.0 * frame.h_min(),
                        100.0 * share
                    ),
                )
                .with_target(p.label.clone()),
            );
        }
    }
}

/// Per element: a preserve cell in a run of one or two preserve cells along some axis.
fn thin_cells(frame: &GridFrame, cells: &[Cell]) -> Vec<bool> {
    let mut thin = vec![false; cells.len()];
    let d = frame.dims.map(|v| v as usize);
    let stride = [1, d[0], d[0] * d[1]];
    for a in 0..3 {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        for v in 0..d[c] {
            for u in 0..d[b] {
                let base = u * stride[b] + v * stride[c];
                let mut run = 0usize;
                for s in 0..=d[a] {
                    let pres = s < d[a] && cells[base + s * stride[a]] == Cell::Preserve;
                    if pres {
                        run += 1;
                        continue;
                    }
                    if (1..=2).contains(&run) {
                        for r in s - run..s {
                            thin[base + r * stride[a]] = true;
                        }
                    }
                    run = 0;
                }
            }
        }
    }
    thin
}
