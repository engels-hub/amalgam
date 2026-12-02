//! Resin (MSLA/SLA) printability checks (S16 AM-15).
//!
//! The item is sliced like the AM-07 preview ([`slice_preview`], every resin layer, planes at
//! mid-layer) and every layer is rasterised on a grid of square cells (cell centre inside the
//! section = solid, like the printer's pixels). Each grid row is kept as its **air spans**
//! (runs of empty cells), so a voxel grid of the whole item costs memory per row, not per
//! cell. Air spans are 6-connected when they overlap on a neighbouring row of the same layer
//! or on the same row of the next layer. The grid has one empty cell of padding on every side,
//! so the air around the part is one region.
//!
//! - **Suction cups** (PreForm "cups"; bottom-up printing): while layer `k` is printed, the
//!   part is pressed against the vat film. Air (liquid resin) of layers `≤ k` that is enclosed
//!   by the part, and by the plate when the item sits on it, but open towards the film at layer
//!   `k`, is sealed: lifting the plate pulls a vacuum. Found with a union-find over the air
//!   spans, adding the layers bottom-up; a span of layer `k` whose component is not connected
//!   to the outside at that time is sealed. Each cup reports its volume, its layer range and its
//!   peak sealed area (suction ∝ area).
//! - **Trapped resin** (the spec's "cups": pockets open only towards the plate): when the part
//!   hangs from the plate, liquid flows away from the plate (+Z in the plate frame). Resin in a
//!   pocket drains only if it can reach the outside moving sideways or along +Z. The drainable
//!   air is a flood fill from the outside that moves sideways and along −Z (towards the plate)
//!   only; air connected to the outside but not reached is trapped. An upside-down cup (open
//!   towards the plate) is trapped resin whether or not it sits on the plate; on the plate it
//!   is also a suction cup.
//! - **Enclosed cavities** (hollowed parts): air components not connected to the outside at
//!   all. Each gets a **drain-hole suggestion** at its lowest point (the cavity floor under the
//!   middle of its lowest layer, found by a ray cast on the mesh), drilled straight down when
//!   that path reaches the outside without hitting the plate, else sideways through the
//!   thinnest wall; plus a vent at its highest point when the path up reaches the outside.
//! - **Cross-section area** of every layer (the exact section polygons, not the raster): the
//!   peel-force proxy, with its peak and the peak layer's outline.
//! - **Islands** at the pixel grid: regions of a layer resting on nothing in the layer below
//!   (every region of layer 0 when the item is elevated on supports), with the number of LCD
//!   pixels their section lights (pixel centres on the machine's grid from the plate origin).
//!   An island lighting fewer than [`ResinOpts::min_island_pixels`] pixels is too small to
//!   cure reliably on its support tip.
//!
//! Faces bordering suction cups, trapped resin and cavities are listed for the viewport
//! highlight. Everything is a pure function of (mesh, transform, options): layers run in
//! parallel and are combined in order, the floods run sequentially, so the result does not
//! depend on the thread count. [`ResinReport::score_terms`] gives the normalised terms the
//! Resin orientation preset (AM-04) adds to its score (note §5.3).

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_core::{Dir3, Point3, Ray3, Transform};
use amg_jobs::JobCtx;
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial, RayHit};
use rayon::prelude::*;

use crate::AmError;
use crate::machine::{Machine, ProcessParams};
use crate::place::{Placement, ZMode, effective_transform};
use crate::printability::{
    LayerIsland, PrintabilityOpts, Region, SlicedPreview, layer_islands, slice_preview,
};

/// Default drain-hole diameter, mm (resin vendors recommend 2.5–3.5 mm).
pub const DEFAULT_DRAIN_DIAMETER: f64 = 3.0;
/// Default cap on grid rows over all layers (the cell grows past it); about 80 MB of spans.
pub const DEFAULT_MAX_GRID_ROWS: u64 = 2_000_000;
/// Grid rows per layer the cap never goes below.
pub const MIN_ROWS_PER_LAYER: u64 = 32;
/// Suction cups, trapped pockets and cavities with fewer grid cells are raster noise.
pub const MIN_REGION_CELLS: u64 = 8;
/// An item whose lowest point is at most this above the plate (z = 0) sits on it, mm.
pub const PLATE_SEAL_TOLERANCE: f64 = 1e-3;
/// Drain suggestions are made for at most this many cavities (the largest).
pub const MAX_DRAIN_SUGGESTIONS: usize = 64;
/// Islands with more than this many times the minimum area are counted from their area.
const EXACT_PIXEL_FACTOR: f64 = 64.0;
/// Hits closer than this along a ray are the same surface, mm.
const HIT_EPS: f64 = 1e-6;

/// Options of a resin check.
#[derive(Clone, Debug, PartialEq)]
pub struct ResinOpts {
    /// Layer height, mm (the first layer too).
    pub layer_height: f64,
    /// LCD pixel pitch (x, y), mm.
    pub pixel_size: DVec2,
    /// Islands lighting fewer pixels are too small.
    pub min_island_pixels: u32,
    /// Suggested drain-hole diameter, mm.
    pub drain_diameter: f64,
    /// Grid cell, mm; `≤ 0` or not finite: the larger pixel pitch. It grows so that the grid
    /// has at most `max_grid_rows` rows over all layers.
    pub cell: f64,
    /// Row cap of the grid.
    pub max_grid_rows: u64,
}

impl ResinOpts {
    /// Defaults for `m`: a resin machine's layer height and pixel pitch, and islands of at
    /// least `min_feature²` (2 × 2 px on the built-ins); other machines get 0.05 mm layers and
    /// 0.05 mm pixels.
    pub fn for_machine(m: &Machine) -> Self {
        let (layer_height, pixel_size) = match &m.process {
            ProcessParams::Resin(r) => (r.layer_height, r.pixel_size),
            _ => (0.05, DVec2::splat(0.05)),
        };
        let px_area = (pixel_size.x * pixel_size.y).max(f64::MIN_POSITIVE);
        let min_px = (m.min_feature * m.min_feature / px_area - 1e-9).ceil();
        ResinOpts {
            layer_height,
            pixel_size,
            min_island_pixels: if min_px.is_finite() {
                min_px.clamp(1.0, 1e6) as u32
            } else {
                1
            },
            drain_diameter: DEFAULT_DRAIN_DIAMETER,
            cell: 0.0,
            max_grid_rows: DEFAULT_MAX_GRID_ROWS,
        }
    }

    /// A coarse variant for scoring many orientations (AM-04): at most 200 000 grid rows.
    pub fn coarse(&self) -> Self {
        ResinOpts {
            max_grid_rows: self.max_grid_rows.min(200_000),
            ..self.clone()
        }
    }

    fn validate(&self) -> Result<(), AmError> {
        let bad = |s: &str| Err(AmError::InvalidOption(s.to_owned()));
        let pos = |v: f64| v > 0.0 && v.is_finite();
        if !pos(self.layer_height) {
            return bad("layer_height must be finite and > 0");
        }
        if !pos(self.pixel_size.x) || !pos(self.pixel_size.y) {
            return bad("pixel_size must be finite and > 0");
        }
        if !pos(self.drain_diameter) {
            return bad("drain_diameter must be finite and > 0");
        }
        if self.max_grid_rows == 0 {
            return bad("max_grid_rows must be ≥ 1");
        }
        Ok(())
    }

    fn slicing(&self) -> PrintabilityOpts {
        PrintabilityOpts {
            nozzle: self.pixel_size.max_element(),
            wall_factor: crate::printability::DEFAULT_WALL_FACTOR,
            min_feature: 0.0,
            layer_height: self.layer_height,
            first_layer_height: self.layer_height,
            raster: 0.0,
            max_rows: crate::printability::DEFAULT_MAX_ROWS,
            thickness: amg_mesh::ThicknessOpts::default(),
        }
    }
}

/// Cross-section of one layer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayerArea {
    /// Bottom of the layer, mm.
    pub z: f64,
    /// Section area (exact polygons), mm².
    pub area: f64,
    /// Area of the air sealed against the film at this layer (suction cups, raster), mm².
    pub sealed_area: f64,
}

/// The layer with the largest cross-section.
#[derive(Clone, Debug, PartialEq)]
pub struct PeakArea {
    /// Layer index.
    pub layer: u32,
    /// Bottom of the layer, mm.
    pub z: f64,
    /// Section area, mm².
    pub area: f64,
    /// The section loops of the layer (plate xy), for the viewport outline.
    pub loops: Vec<Vec<DVec2>>,
}

/// Air sealed against the vat film while it is printed.
#[derive(Clone, Debug, PartialEq)]
pub struct SuctionCup {
    /// First and last layer at which it is sealed.
    pub layers: (u32, u32),
    /// Bottom of the first layer and top of the last, mm.
    pub z_range: (f64, f64),
    /// Sealed volume, mm³.
    pub volume: f64,
    /// Largest sealed area of one layer, mm² (suction ∝ area).
    pub peak_area: f64,
    /// That layer.
    pub peak_layer: u32,
    /// Centroid of the sealed area on that layer, at its bottom (plate frame).
    pub position: Point3,
}

/// Resin that cannot drain while the part hangs from the plate (a pocket open towards the
/// plate only).
#[derive(Clone, Debug, PartialEq)]
pub struct TrappedVolume {
    /// Volume, mm³.
    pub volume: f64,
    /// Lowest and highest z, mm.
    pub z_range: (f64, f64),
    /// Centroid (plate frame).
    pub position: Point3,
}

/// A suggested hole.
#[derive(Clone, Debug, PartialEq)]
pub struct DrainHole {
    /// Where the hole meets the cavity wall (plate frame).
    pub position: Point3,
    /// Drill direction, out of the part (unit, plate frame).
    pub direction: DVec3,
    /// Wall thickness drilled through, mm.
    pub wall: f64,
    /// Hole diameter, mm.
    pub diameter: f64,
}

/// An enclosed cavity (no connection to the outside).
#[derive(Clone, Debug, PartialEq)]
pub struct Cavity {
    /// Volume, mm³.
    pub volume: f64,
    /// Lowest and highest z of its air, mm.
    pub z_range: (f64, f64),
    /// The lowest point of the cavity (plate frame).
    pub lowest: Point3,
    /// Drain hole at the lowest point (`None` when no straight path out was found).
    pub drain: Option<DrainHole>,
    /// Vent hole at the highest point, drilled up, when that reaches the outside.
    pub vent: Option<DrainHole>,
}

/// An island at the pixel grid.
#[derive(Clone, Debug, PartialEq)]
pub struct ResinIsland {
    /// Layer index.
    pub layer: u32,
    /// Bottom of the layer, mm.
    pub z: f64,
    /// Section area, mm².
    pub area: f64,
    /// LCD pixels the section lights (pixel centres inside it).
    pub pixels: u32,
    /// Region centroid at `z` (plate frame).
    pub position: Point3,
    /// Fewer than [`ResinOpts::min_island_pixels`] pixels.
    pub too_small: bool,
}

/// The raster used for cups, trapped resin and cavities.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ResinGrid {
    /// Cell size, mm.
    pub cell: f64,
    /// Cells per row and rows per layer (padding included).
    pub size: [u32; 2],
    /// Layers.
    pub layers: u32,
    /// Air spans stored.
    pub spans: usize,
    /// Plate xy of the corner of cell (0, 0).
    pub origin: DVec2,
}

/// Faces bordering each finding (sorted face indices), for the viewport highlight.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ResinFaces {
    /// Faces of suction cups.
    pub suction: Vec<u32>,
    /// Faces of trapped-resin pockets.
    pub trapped: Vec<u32>,
    /// Faces of enclosed cavities.
    pub cavity: Vec<u32>,
}

/// Result of [`check_resin`].
#[derive(Clone, Debug)]
pub struct ResinReport {
    /// The transform analysed (body-local → plate).
    pub transform: Transform,
    /// Layer height, mm.
    pub layer_height: f64,
    /// Lowest and highest plate z, mm.
    pub z_range: (f64, f64),
    /// The item sits on the plate (the plate seals its underside).
    pub on_plate: bool,
    /// Cross-section per layer, bottom up.
    pub layers: Vec<LayerArea>,
    /// The largest cross-section.
    pub peak: Option<PeakArea>,
    /// Suction cups, largest peak area first.
    pub suction_cups: Vec<SuctionCup>,
    /// Trapped resin pockets, largest first.
    pub trapped: Vec<TrappedVolume>,
    /// Enclosed cavities, largest first.
    pub cavities: Vec<Cavity>,
    /// Islands by layer.
    pub islands: Vec<ResinIsland>,
    /// Faces to highlight.
    pub faces: ResinFaces,
    /// The raster.
    pub grid: ResinGrid,
    /// Open section chains (open mesh: approximate).
    pub open_chains: usize,
    /// Slicing, raster + floods, islands + drains + faces.
    pub timings: [Duration; 3],
}

/// Normalised resin terms of an orientation score (note §5.3, Resin preset). Lower is better;
/// each is 0 for a part without the problem.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ResinScoreTerms {
    /// Peak cross-section / V^(2/3) (peel force).
    pub peel: f64,
    /// Suction-cup volume / V.
    pub suction: f64,
    /// Trapped-resin volume / V.
    pub trapped: f64,
    /// Enclosed cavities (do not depend on the orientation; reported for the guard).
    pub cavities: u32,
}

/// Weights of the resin terms in the Resin orientation preset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResinWeights {
    /// Weight of [`ResinScoreTerms::peel`].
    pub peel: f64,
    /// Weight of [`ResinScoreTerms::suction`].
    pub suction: f64,
    /// Weight of [`ResinScoreTerms::trapped`].
    pub trapped: f64,
}

/// The resin weights of the Resin preset (note §5.3).
pub const RESIN_PRESET_WEIGHTS: ResinWeights = ResinWeights {
    peel: 0.5,
    suction: 2.0,
    trapped: 1.0,
};

impl ResinScoreTerms {
    /// `w · terms`.
    pub fn score(&self, w: &ResinWeights) -> f64 {
        w.peel * self.peel + w.suction * self.suction + w.trapped * self.trapped
    }
}

impl ResinReport {
    /// The largest cross-section, mm² (0 for an empty item).
    pub fn peak_area(&self) -> f64 {
        self.peak.as_ref().map_or(0.0, |p| p.area)
    }

    /// Total suction-cup volume, mm³.
    pub fn suction_volume(&self) -> f64 {
        self.suction_cups.iter().fold(0.0, |a, c| a + c.volume)
    }

    /// Total trapped resin, mm³.
    pub fn trapped_volume(&self) -> f64 {
        self.trapped.iter().fold(0.0, |a, c| a + c.volume)
    }

    /// Islands too small for the pixel grid.
    pub fn small_islands(&self) -> impl Iterator<Item = &ResinIsland> + '_ {
        self.islands.iter().filter(|i| i.too_small)
    }

    /// Some section did not close (open or non-manifold mesh).
    pub fn approximate(&self) -> bool {
        self.open_chains > 0
    }

    /// The resin orientation terms for a part of volume `part_volume` (mm³; the mesh's
    /// signed volume, or its bounding-box volume when open).
    pub fn score_terms(&self, part_volume: f64) -> ResinScoreTerms {
        let v = part_volume.abs().max(1e-9);
        ResinScoreTerms {
            peel: self.peak_area() / v.powf(2.0 / 3.0),
            suction: self.suction_volume() / v,
            trapped: self.trapped_volume() / v,
            cavities: self.cavities.len() as u32,
        }
    }

    fn empty(t: &Transform, opts: &ResinOpts) -> Self {
        ResinReport {
            transform: *t,
            layer_height: opts.layer_height,
            z_range: (0.0, 0.0),
            on_plate: false,
            layers: Vec::new(),
            peak: None,
            suction_cups: Vec::new(),
            trapped: Vec::new(),
            cavities: Vec::new(),
            islands: Vec::new(),
            faces: ResinFaces::default(),
            grid: ResinGrid::default(),
            open_chains: 0,
            timings: [Duration::ZERO; 3],
        }
    }
}

// ------------------------------------------------------------------------------ the grid

/// Span flags.
const SEALED: u8 = 1;
const REACHED: u8 = 2;
const ENCLOSED: u8 = 4;
const TRAPPED: u8 = 8;

/// Air spans of every row of every layer.
struct Grid {
    cell: f64,
    origin: DVec2,
    nx: u32,
    ny: u32,
    nz: u32,
    z_min: f64,
    h: f64,
    /// `[a, b)` cell ranges, sorted per row.
    spans: Vec<[u32; 2]>,
    /// Start of each row's spans (`nz · ny + 1`).
    row_start: Vec<u32>,
}

impl Grid {
    fn row(&self, k: u32, j: u32) -> std::ops::Range<usize> {
        let r = (k * self.ny + j) as usize;
        self.row_start[r] as usize..self.row_start[r + 1] as usize
    }

    fn row_of(&self, s: usize) -> (u32, u32) {
        let r = self.row_start.partition_point(|&x| x as usize <= s) - 1;
        (r as u32 / self.ny, r as u32 % self.ny)
    }

    fn bottom(&self, k: u32) -> f64 {
        self.z_min + f64::from(k) * self.h
    }

    fn cx(&self, i: f64) -> f64 {
        self.origin.x + (i + 0.5) * self.cell
    }

    fn cy(&self, j: u32) -> f64 {
        self.origin.y + (f64::from(j) + 0.5) * self.cell
    }

    /// Calls `f(s, t)` for every overlapping pair of spans of rows `ra` and `rb`.
    fn overlaps(
        &self,
        ra: std::ops::Range<usize>,
        rb: std::ops::Range<usize>,
        mut f: impl FnMut(usize, usize),
    ) {
        let (mut i, mut j) = (ra.start, rb.start);
        while i < ra.end && j < rb.end {
            let (a, b) = (self.spans[i], self.spans[j]);
            if a[0] < b[1] && b[0] < a[1] {
                f(i, j);
            }
            if a[1] <= b[1] {
                i += 1;
            } else {
                j += 1;
            }
        }
    }

    /// The span holding the cell of plate point `p`: `Ok(Some(s))` air span, `Ok(None)` solid,
    /// `Err(below)` outside the grid (`below`: under the lowest layer).
    fn span_at(&self, p: DVec3) -> Result<Option<usize>, bool> {
        let k = ((p.z - self.z_min) / self.h).floor();
        if k < 0.0 {
            return Err(true);
        }
        let i = ((p.x - self.origin.x) / self.cell).floor();
        let j = ((p.y - self.origin.y) / self.cell).floor();
        if k >= f64::from(self.nz)
            || i < 0.0
            || j < 0.0
            || i >= f64::from(self.nx)
            || j >= f64::from(self.ny)
        {
            return Err(false);
        }
        let (i, j, k) = (i as u32, j as u32, k as u32);
        let row = self.row(k, j);
        let at = row.start + self.spans[row.clone()].partition_point(|s| s[1] <= i);
        Ok((at < row.end && self.spans[at][0] <= i).then_some(at))
    }
}

/// Air spans of one row from the sorted crossings `xs` of the row's centre line.
fn row_spans(xs: &[f64], origin_x: f64, cell: f64, nx: u32, out: &mut Vec<[u32; 2]>) {
    let mut start = 0u32;
    let to_cell = |x: f64| -> u32 {
        // First cell whose centre is ≥ x.
        ((x - origin_x) / cell - 0.5)
            .ceil()
            .clamp(0.0, f64::from(nx)) as u32
    };
    for pair in xs.chunks_exact(2) {
        let (a, b) = (to_cell(pair[0]), to_cell(pair[1]));
        if b <= a {
            continue;
        }
        if a > start {
            out.push([start, a]);
        }
        start = start.max(b);
    }
    if start < nx {
        out.push([start, nx]);
    }
}

/// The spans of one layer: air spans per row and the row lengths.
fn rasterize_layer(loops: &[Vec<DVec2>], g: &Grid) -> LayerSpans {
    let (c, oy) = (g.cell, g.origin.y);
    let mut hits: Vec<(u32, f64)> = Vec::new();
    for p in loops {
        let n = p.len();
        for i in 0..n {
            let (u, v) = (p[i], p[(i + 1) % n]);
            if u.y.total_cmp(&v.y).is_eq() {
                continue;
            }
            let (lo, hi) = if u.y < v.y { (u, v) } else { (v, u) };
            let j0 = ((lo.y - oy) / c - 0.5).ceil().max(0.0) as i64;
            let j1 = (((hi.y - oy) / c - 0.5).ceil() as i64).min(i64::from(g.ny));
            for j in j0..j1 {
                let y = oy + (j as f64 + 0.5) * c;
                if y < lo.y || y >= hi.y {
                    continue;
                }
                let x = lo.x + (hi.x - lo.x) * (y - lo.y) / (hi.y - lo.y);
                hits.push((j as u32, x));
            }
        }
    }
    hits.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut spans = Vec::with_capacity(g.ny as usize + hits.len() / 2);
    let mut lens = Vec::with_capacity(g.ny as usize);
    let mut xs: Vec<f64> = Vec::new();
    let mut h = 0;
    for j in 0..g.ny {
        xs.clear();
        while h < hits.len() && hits[h].0 == j {
            xs.push(hits[h].1);
            h += 1;
        }
        if xs.len() % 2 == 1 {
            xs.pop(); // open input: drop the unmatched crossing
        }
        let before = spans.len();
        row_spans(&xs, g.origin.x, c, g.nx, &mut spans);
        lens.push((spans.len() - before) as u32);
    }
    (spans, lens)
}

struct UnionFind {
    parent: Vec<u32>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        UnionFind {
            parent: (0..n as u32).collect(),
        }
    }

    fn reset(&mut self) {
        for (i, p) in self.parent.iter_mut().enumerate() {
            *p = i as u32;
        }
    }

    fn find(&mut self, mut x: u32) -> u32 {
        while self.parent[x as usize] != x {
            let p = self.parent[x as usize];
            self.parent[x as usize] = self.parent[p as usize];
            x = p;
        }
        x
    }

    /// Links the larger root under the smaller (the outside node is the largest index and is
    /// kept as root).
    fn union(&mut self, a: u32, b: u32, out: u32) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra == rb {
            return;
        }
        if ra == out {
            self.parent[rb as usize] = out;
        } else if rb == out {
            self.parent[ra as usize] = out;
        } else if ra < rb {
            self.parent[rb as usize] = ra;
        } else {
            self.parent[ra as usize] = rb;
        }
    }
}

/// Per-group accumulator over spans visited bottom-up.
#[derive(Clone, Debug)]
struct Group {
    cells: u64,
    sum: DVec3,
    k_lo: u32,
    k_hi: u32,
    cur: (u32, u64, DVec2),
    peak: (u64, u32, DVec2),
    /// Spans of the lowest and highest layer (for the drain and vent points).
    low_spans: Vec<usize>,
    high_spans: Vec<usize>,
}

impl Group {
    fn new(k: u32) -> Self {
        Group {
            cells: 0,
            sum: DVec3::ZERO,
            k_lo: k,
            k_hi: k,
            cur: (k, 0, DVec2::ZERO),
            peak: (0, k, DVec2::ZERO),
            low_spans: Vec::new(),
            high_spans: Vec::new(),
        }
    }

    fn close_layer(&mut self) {
        if self.cur.1 > self.peak.0 {
            self.peak = (self.cur.1, self.cur.0, self.cur.2 / self.cur.1 as f64);
        }
    }

    fn add(&mut self, g: &Grid, s: usize, k: u32, j: u32) {
        let [a, b] = g.spans[s];
        let n = u64::from(b - a);
        let x = g.cx(0.5 * (f64::from(a) + f64::from(b)) - 0.5);
        let y = g.cy(j);
        let z = g.bottom(k) + 0.5 * g.h;
        self.cells += n;
        self.sum += DVec3::new(x, y, z) * n as f64;
        if k != self.cur.0 {
            self.close_layer();
            self.cur = (k, 0, DVec2::ZERO);
        }
        self.cur.1 += n;
        self.cur.2 += DVec2::new(x, y) * n as f64;
        if k == self.k_lo {
            self.low_spans.push(s);
        }
        if k > self.k_hi {
            self.k_hi = k;
            self.high_spans.clear();
        }
        if k == self.k_hi {
            self.high_spans.push(s);
        }
    }
}

/// Groups the spans with flag `bit` into 6-connected components (bottom-up order, so the
/// groups come out in order of their lowest span). Returns the groups and each flagged span's
/// group.
fn group_flagged(
    g: &Grid,
    flags: &[u8],
    bit: u8,
    uf: &mut UnionFind,
    out: u32,
) -> (Vec<Group>, HashMap<usize, usize>) {
    uf.reset();
    for k in 0..g.nz {
        for j in 0..g.ny {
            let r = g.row(k, j);
            if j + 1 < g.ny {
                g.overlaps(r.clone(), g.row(k, j + 1), |s, t| {
                    if flags[s] & bit != 0 && flags[t] & bit != 0 {
                        uf.union(s as u32, t as u32, out);
                    }
                });
            }
            if k + 1 < g.nz {
                g.overlaps(r, g.row(k + 1, j), |s, t| {
                    if flags[s] & bit != 0 && flags[t] & bit != 0 {
                        uf.union(s as u32, t as u32, out);
                    }
                });
            }
        }
    }
    collect_groups(g, flags, bit, uf)
}

fn collect_groups(
    g: &Grid,
    flags: &[u8],
    bit: u8,
    uf: &mut UnionFind,
) -> (Vec<Group>, HashMap<usize, usize>) {
    let mut by_root: HashMap<u32, usize> = HashMap::new();
    let mut groups: Vec<Group> = Vec::new();
    let mut of_span = HashMap::new();
    for k in 0..g.nz {
        for j in 0..g.ny {
            for s in g.row(k, j) {
                if flags[s] & bit == 0 {
                    continue;
                }
                let root = uf.find(s as u32);
                let gi = *by_root.entry(root).or_insert_with(|| {
                    groups.push(Group::new(k));
                    groups.len() - 1
                });
                groups[gi].add(g, s, k, j);
                of_span.insert(s, gi);
            }
        }
    }
    for gr in &mut groups {
        gr.close_layer();
    }
    (groups, of_span)
}

/// Air spans of one layer and its row lengths.
type LayerSpans = (Vec<[u32; 2]>, Vec<u32>);

/// Builds the grid from the sliced preview.
fn build_grid(p: &SlicedPreview, opts: &ResinOpts, ctx: &JobCtx) -> Result<Grid, AmError> {
    let (lo, hi) = p.layers.iter().flat_map(|l| l.loops.iter().flatten()).fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(a, b), q| (a.min(*q), b.max(*q)),
    );
    let (lo, hi) = if lo.x <= hi.x {
        (lo, hi)
    } else {
        (DVec2::ZERO, DVec2::ZERO)
    };
    let nz = p.layers.len().max(1) as u64;
    let base = if opts.cell > 0.0 && opts.cell.is_finite() {
        opts.cell
    } else {
        opts.pixel_size.max_element()
    };
    let rows_per_layer = (opts.max_grid_rows / nz).max(MIN_ROWS_PER_LAYER);
    let extent = (hi - lo).max_element().max(1e-9);
    let cell = base.max(extent / rows_per_layer as f64);
    let nx = ((hi.x - lo.x) / cell).ceil() as u32 + 2;
    let ny = ((hi.y - lo.y) / cell).ceil() as u32 + 2;
    let mut g = Grid {
        cell,
        origin: lo - DVec2::splat(cell),
        nx,
        ny,
        nz: p.layers.len() as u32,
        z_min: p.z_min,
        h: opts.layer_height,
        spans: Vec::new(),
        row_start: Vec::new(),
    };
    let stop = AtomicBool::new(false);
    let per: Vec<Option<LayerSpans>> = p
        .layers
        .par_iter()
        .map(|l| {
            if stop.load(Ordering::Relaxed) || ctx.is_cancelled() {
                stop.store(true, Ordering::Relaxed);
                return None;
            }
            Some(rasterize_layer(&l.loops, &g))
        })
        .collect();
    ctx.checkpoint()?;
    let total: usize = per.iter().flatten().map(|(s, _)| s.len()).sum();
    g.spans.reserve_exact(total);
    g.row_start.reserve_exact(g.nz as usize * g.ny as usize + 1);
    g.row_start.push(0);
    for layer in per {
        let (spans, lens) = layer.ok_or(AmError::Cancelled)?;
        g.spans.extend_from_slice(&spans);
        for l in lens {
            let last = *g.row_start.last().unwrap_or(&0);
            g.row_start.push(last + l);
        }
    }
    Ok(g)
}

/// Result of the floods: per-span flags.
struct Floods {
    flags: Vec<u8>,
    /// Sealed area per layer, mm².
    sealed_area: Vec<f64>,
}

/// Suction (bottom-up union-find), enclosed cavities (the final union-find) and drainable
/// resin (directed flood sideways and towards the plate).
fn floods(g: &Grid, on_plate: bool, uf: &mut UnionFind, ctx: &JobCtx) -> Result<Floods, AmError> {
    let n = g.spans.len();
    let out = n as u32;
    let mut flags = vec![0u8; n];
    let mut sealed_area = vec![0.0; g.nz as usize];
    let cell_area = g.cell * g.cell;
    for k in 0..g.nz {
        if k % 64 == 0 {
            ctx.checkpoint()?;
            ctx.progress(k as f32 / g.nz.max(1) as f32);
        }
        for j in 0..g.ny {
            let r = g.row(k, j);
            for s in r.clone() {
                let [a, b] = g.spans[s];
                if a == 0 || b == g.nx || (k == 0 && !on_plate) {
                    uf.union(s as u32, out, out);
                }
            }
            if j > 0 {
                g.overlaps(g.row(k, j - 1), r.clone(), |s, t| {
                    uf.union(s as u32, t as u32, out);
                });
            }
            if k > 0 {
                g.overlaps(g.row(k - 1, j), r, |s, t| {
                    uf.union(s as u32, t as u32, out);
                });
            }
        }
        // Air of this layer not connected to the outside is sealed against the film.
        let layer = g.row(k, 0).start..g.row(k, g.ny - 1).end;
        let mut cells = 0u64;
        for s in layer {
            if uf.find(s as u32) != out {
                flags[s] |= SEALED;
                cells += u64::from(g.spans[s][1] - g.spans[s][0]);
            }
        }
        sealed_area[k as usize] = cells as f64 * cell_area;
    }
    // Finished part: the top layer is open to the outside above, and a pocket closed only by
    // the plate opens when the part comes off it (it is trapped resin, not a cavity).
    if g.nz > 0 {
        let top = g.row(g.nz - 1, 0).start..g.row(g.nz - 1, g.ny - 1).end;
        for s in top {
            uf.union(s as u32, out, out);
        }
        if on_plate {
            for s in g.row(0, 0).start..g.row(0, g.ny - 1).end {
                uf.union(s as u32, out, out);
            }
        }
    }
    for (s, f) in flags.iter_mut().enumerate() {
        if uf.find(s as u32) != out {
            *f |= ENCLOSED;
        }
    }
    ctx.checkpoint()?;
    // Drainable resin: from the outside, sideways and towards the plate.
    let mut queue: Vec<u32> = Vec::new();
    let top = if g.nz > 0 {
        g.row(g.nz - 1, 0).start..g.row(g.nz - 1, g.ny - 1).end
    } else {
        0..0
    };
    for (s, (f, &[a, b])) in flags.iter_mut().zip(&g.spans).enumerate() {
        if a == 0 || b == g.nx || top.contains(&s) {
            *f |= REACHED;
            queue.push(s as u32);
        }
    }
    let mut steps = 0usize;
    while let Some(s) = queue.pop() {
        steps += 1;
        if steps.is_multiple_of(1 << 18) {
            ctx.checkpoint()?;
        }
        let s = s as usize;
        let (k, j) = g.row_of(s);
        let visit = |t: usize, flags: &mut [u8], queue: &mut Vec<u32>| {
            if flags[t] & REACHED == 0 {
                flags[t] |= REACHED;
                queue.push(t as u32);
            }
        };
        let me = s..s + 1;
        if j > 0 {
            g.overlaps(me.clone(), g.row(k, j - 1), |_, t| {
                visit(t, &mut flags, &mut queue);
            });
        }
        if j + 1 < g.ny {
            g.overlaps(me.clone(), g.row(k, j + 1), |_, t| {
                visit(t, &mut flags, &mut queue);
            });
        }
        if k > 0 {
            g.overlaps(me, g.row(k - 1, j), |_, t| {
                visit(t, &mut flags, &mut queue);
            });
        }
    }
    for f in &mut flags {
        if *f & (REACHED | ENCLOSED) == 0 {
            *f |= TRAPPED;
        }
    }
    Ok(Floods { flags, sealed_area })
}

// ------------------------------------------------------------------------------ the check

/// Hits of the plate-frame ray `(o, d)` on the mesh, sorted, duplicates (shared edges) merged.
fn plate_hits(s: &MeshSpatial, inv: &Transform, o: DVec3, d: DVec3) -> Vec<f64> {
    let lo = inv.transform_point3(o);
    let ld = inv.transform_vector3(d).normalize_or_zero();
    let mut hits: Vec<RayHit> = Vec::new();
    s.ray_cast_all(
        &Ray3 {
            origin: lo,
            dir: Dir3::new_unchecked(ld),
        },
        f64::INFINITY,
        &mut hits,
    );
    let mut ts: Vec<f64> = Vec::new();
    for h in hits {
        if ts.last().is_none_or(|&l| h.t > l + HIT_EPS) {
            ts.push(h.t);
        }
    }
    ts
}

/// Whether plate point `p` is outside air (or beyond the grid, not through the plate).
fn is_outside(g: &Grid, flags: &[u8], on_plate: bool, p: DVec3) -> bool {
    match g.span_at(p) {
        Ok(Some(s)) => flags[s] & ENCLOSED == 0,
        Ok(None) => false,
        Err(below) => !(below && on_plate && p.z <= PLATE_SEAL_TOLERANCE),
    }
}

/// A hole from `start` (inside the cavity) along `d`: (wall point, wall thickness) when the
/// drill leaves the part into outside air.
#[allow(clippy::too_many_arguments, reason = "internal helper")]
fn drill(
    s: &MeshSpatial,
    inv: &Transform,
    g: &Grid,
    flags: &[u8],
    on_plate: bool,
    start: DVec3,
    d: DVec3,
) -> Option<(DVec3, f64)> {
    let ts = plate_hits(s, inv, start, d);
    let (t1, t2) = (*ts.first()?, *ts.get(1)?);
    let exit = start + d * t2;
    if d.z < 0.0 && on_plate && exit.z <= PLATE_SEAL_TOLERANCE {
        return None; // drills into the plate
    }
    let past = exit + d * (0.75 * g.cell.max(g.h));
    is_outside(g, flags, on_plate, past).then_some((start + d * t1, t2 - t1))
}

/// The cavity cell nearest the centroid of `spans` (one layer), at the layer's mid-plane.
fn nearest_cell(g: &Grid, spans: &[usize]) -> Option<DVec3> {
    let mut sum = DVec2::ZERO;
    let mut n = 0.0;
    let mut rows = Vec::with_capacity(spans.len());
    for &s in spans {
        let (k, j) = g.row_of(s);
        let [a, b] = g.spans[s];
        let len = f64::from(b - a);
        sum += DVec2::new(g.cx(0.5 * (f64::from(a) + f64::from(b)) - 0.5), g.cy(j)) * len;
        n += len;
        rows.push((k, j, a, b));
    }
    if n == 0.0 {
        return None;
    }
    let c = sum / n;
    let mut best: Option<(f64, DVec3)> = None;
    for (k, j, a, b) in rows {
        let i = ((c.x - g.origin.x) / g.cell - 0.5)
            .round()
            .clamp(f64::from(a), f64::from(b - 1));
        let p = DVec3::new(g.cx(i), g.cy(j), g.bottom(k) + 0.5 * g.h);
        let d = (p.truncate() - c).length_squared();
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, p));
        }
    }
    best.map(|b| b.1)
}

/// Drain (lowest point) and vent (highest point) suggestions of one cavity.
#[allow(clippy::too_many_arguments, reason = "internal helper")]
fn suggest_holes(
    s: &MeshSpatial,
    inv: &Transform,
    g: &Grid,
    flags: &[u8],
    on_plate: bool,
    gr: &Group,
    diameter: f64,
) -> (Point3, Option<DrainHole>, Option<DrainHole>) {
    let Some(p0) = nearest_cell(g, &gr.low_spans) else {
        return (Point3::ZERO, None, None);
    };
    // The floor under the cell: the lowest point of the cavity.
    let floor = plate_hits(s, inv, p0, DVec3::NEG_Z)
        .first()
        .map_or(DVec3::new(p0.x, p0.y, g.bottom(gr.k_lo)), |&d| {
            p0 - DVec3::Z * d
        });
    let hole = |(at, wall): (DVec3, f64), dir: DVec3| DrainHole {
        position: at,
        direction: dir,
        wall,
        diameter,
    };
    let mut drain =
        drill(s, inv, g, flags, on_plate, p0, DVec3::NEG_Z).map(|w| hole(w, DVec3::NEG_Z));
    if drain.is_none() {
        // Sideways at hole-radius height above the floor, through the thinnest wall.
        let up = floor + DVec3::Z * (0.5 * diameter);
        let start = match g.span_at(up) {
            Ok(Some(sp)) if flags[sp] & ENCLOSED != 0 => up,
            _ => p0,
        };
        drain = [DVec3::X, DVec3::NEG_X, DVec3::Y, DVec3::NEG_Y]
            .into_iter()
            .filter_map(|d| drill(s, inv, g, flags, on_plate, start, d).map(|w| hole(w, d)))
            .min_by(|a, b| a.wall.total_cmp(&b.wall));
    }
    let vent = nearest_cell(g, &gr.high_spans)
        .and_then(|p1| drill(s, inv, g, flags, on_plate, p1, DVec3::Z))
        .map(|w| hole(w, DVec3::Z));
    (floor, drain, vent)
}

/// LCD pixels lit by region `r` of `loops` (pixel centres on the machine grid from the plate
/// origin).
fn pixels_lit(r: &Region, loops: &[Vec<DVec2>], px: DVec2) -> u32 {
    let (lo, hi) = r.bounds;
    let j0 = (lo.y / px.y - 0.5).ceil() as i64;
    let j1 = (hi.y / px.y - 0.5).floor() as i64;
    let mut count = 0u64;
    let mut xs: Vec<f64> = Vec::new();
    for j in j0..=j1 {
        let y = (j as f64 + 0.5) * px.y;
        xs.clear();
        for &l in std::iter::once(&r.outer).chain(&r.holes) {
            let p = &loops[l];
            for i in 0..p.len() {
                let (u, v) = (p[i], p[(i + 1) % p.len()]);
                if (u.y <= y) != (v.y <= y) {
                    xs.push(u.x + (v.x - u.x) * (y - u.y) / (v.y - u.y));
                }
            }
        }
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            let a = (pair[0] / px.x - 0.5).ceil() as i64;
            let b = (pair[1] / px.x - 0.5).ceil() as i64;
            count += (b - a).max(0) as u64;
        }
    }
    count.min(u64::from(u32::MAX)) as u32
}

fn resin_islands(p: &SlicedPreview, found: Vec<LayerIsland>, opts: &ResinOpts) -> Vec<ResinIsland> {
    let px_area = opts.pixel_size.x * opts.pixel_size.y;
    let min_area = f64::from(opts.min_island_pixels) * px_area;
    found
        .into_par_iter()
        .map(|i| {
            let layer = &p.layers[i.layer as usize];
            let region = layer
                .regions
                .iter()
                .find(|r| r.centroid == i.position.truncate() && r.area.total_cmp(&i.area).is_eq());
            let pixels = match region {
                Some(r) if i.area <= EXACT_PIXEL_FACTOR * min_area => {
                    pixels_lit(r, &layer.loops, opts.pixel_size)
                }
                _ => (i.area / px_area).round().min(f64::from(u32::MAX)) as u32,
            };
            ResinIsland {
                layer: i.layer,
                z: i.z,
                area: i.area,
                pixels,
                position: i.position,
                too_small: pixels < opts.min_island_pixels,
            }
        })
        .collect()
}

/// Faces whose air side is in a span with each flag (sorted).
fn classify_faces(m: &IndexedMesh, t: &Transform, g: &Grid, flags: &[u8]) -> ResinFaces {
    let step = 0.75 * g.cell.max(g.h);
    let class: Vec<u8> = m
        .tris
        .par_iter()
        .map(|tri| {
            let [a, b, c] = tri.map(|v| t.transform_point3(m.positions[v as usize]));
            let n = (b - a).cross(c - a);
            let len = n.length();
            if len <= 0.0 || !len.is_finite() {
                return 0;
            }
            let n = n / len;
            let ctr = (a + b + c) / 3.0;
            for f in [1.0, 2.0] {
                match g.span_at(ctr + n * (step * f)) {
                    Ok(Some(s)) => return flags[s] & (SEALED | TRAPPED | ENCLOSED),
                    Ok(None) => {}
                    Err(_) => return 0,
                }
            }
            0
        })
        .collect();
    let pick = |bit: u8| -> Vec<u32> {
        class
            .iter()
            .enumerate()
            .filter(|(_, c)| **c & bit != 0)
            .map(|(f, _)| f as u32)
            .collect()
    };
    ResinFaces {
        suction: pick(SEALED),
        trapped: pick(TRAPPED),
        cavity: pick(ENCLOSED),
    }
}

/// The resin checks of one item at `t` (see the module docs). `s` is the body's MeshSpatial
/// (body-local, MESH-03), used for the drain-hole rays. Cancellable; reports progress.
///
/// # Errors
/// [`AmError::InvalidOption`] for bad options, [`AmError::Cancelled`].
pub fn check_resin(
    s: &MeshSpatial,
    t: &Transform,
    opts: &ResinOpts,
    ctx: &JobCtx,
) -> Result<ResinReport, AmError> {
    opts.validate()?;
    let m: &IndexedMesh = s.mesh();
    let t0 = Instant::now();
    ctx.progress_msg(0.0, "Slicing");
    let preview = slice_preview(m, t, &opts.slicing(), &ctx.sub(0.0, 0.45))?;
    if preview.layers.is_empty() {
        return Ok(ResinReport::empty(t, opts));
    }
    let on_plate = preview.z_min <= PLATE_SEAL_TOLERANCE;
    let t1 = Instant::now();
    ctx.progress_msg(0.45, "Cups and cavities");
    let g = build_grid(&preview, opts, &ctx.sub(0.45, 0.6))?;
    let n = g.spans.len();
    let out = n as u32;
    let mut uf = UnionFind::new(n + 1);
    let Floods {
        mut flags,
        sealed_area,
    } = floods(&g, on_plate, &mut uf, &ctx.sub(0.6, 0.8))?;
    ctx.checkpoint()?;
    let cell_vol = g.cell * g.cell * g.h;
    let cell_area = g.cell * g.cell;
    // Cavities: the enclosed components of the final union-find.
    let (cavity_groups, cavity_of) = collect_groups(&g, &flags, ENCLOSED, &mut uf);
    let (cup_groups, cup_of) = group_flagged(&g, &flags, SEALED, &mut uf, out);
    let (trap_groups, trap_of) = group_flagged(&g, &flags, TRAPPED, &mut uf, out);
    // Drop raster noise (and its faces).
    for (map, groups, bit) in [
        (&cavity_of, &cavity_groups, ENCLOSED),
        (&cup_of, &cup_groups, SEALED),
        (&trap_of, &trap_groups, TRAPPED),
    ] {
        for (&sp, &gi) in map {
            if groups[gi].cells < MIN_REGION_CELLS {
                flags[sp] &= !bit;
            }
        }
    }
    let t2 = Instant::now();
    ctx.progress_msg(0.8, "Islands and drain holes");
    let mut suction_cups: Vec<SuctionCup> = cup_groups
        .iter()
        .filter(|gr| gr.cells >= MIN_REGION_CELLS)
        .map(|gr| SuctionCup {
            layers: (gr.k_lo, gr.k_hi),
            z_range: (g.bottom(gr.k_lo), g.bottom(gr.k_hi) + g.h),
            volume: gr.cells as f64 * cell_vol,
            peak_area: gr.peak.0 as f64 * cell_area,
            peak_layer: gr.peak.1,
            position: gr.peak.2.extend(g.bottom(gr.peak.1)),
        })
        .collect();
    suction_cups.sort_by(|a, b| {
        b.peak_area
            .total_cmp(&a.peak_area)
            .then(a.layers.0.cmp(&b.layers.0))
    });
    let mut trapped: Vec<TrappedVolume> = trap_groups
        .iter()
        .filter(|gr| gr.cells >= MIN_REGION_CELLS)
        .map(|gr| TrappedVolume {
            volume: gr.cells as f64 * cell_vol,
            z_range: (g.bottom(gr.k_lo), g.bottom(gr.k_hi) + g.h),
            position: gr.sum / gr.cells as f64,
        })
        .collect();
    trapped.sort_by(|a, b| b.volume.total_cmp(&a.volume));
    let mut cav: Vec<&Group> = cavity_groups
        .iter()
        .filter(|gr| gr.cells >= MIN_REGION_CELLS)
        .collect();
    cav.sort_by(|a, b| b.cells.cmp(&a.cells).then(a.k_lo.cmp(&b.k_lo)));
    let inv = t.inverse();
    let cavities: Vec<Cavity> = cav
        .par_iter()
        .enumerate()
        .map(|(i, gr)| {
            let (lowest, drain, vent) = if i < MAX_DRAIN_SUGGESTIONS {
                suggest_holes(s, &inv, &g, &flags, on_plate, gr, opts.drain_diameter)
            } else {
                (gr.sum / gr.cells as f64, None, None)
            };
            Cavity {
                volume: gr.cells as f64 * cell_vol,
                z_range: (g.bottom(gr.k_lo), g.bottom(gr.k_hi) + g.h),
                lowest,
                drain,
                vent,
            }
        })
        .collect();
    ctx.checkpoint()?;
    // Island rows: the exact polygon test decides when rows find no overlap, so coarse rows
    // only cost speed, and they bound the span memory of tall parts.
    let extent = (f64::from(g.nx.max(g.ny)) * g.cell).max(1e-9);
    let found = layer_islands(
        &preview,
        opts.pixel_size.min_element().max(extent / 512.0),
        !on_plate,
        &ctx.sub(0.85, 0.95),
    )?;
    let islands = resin_islands(&preview, found, opts);
    let faces = classify_faces(m, t, &g, &flags);
    // Cross-sections.
    let layers: Vec<LayerArea> = preview
        .layers
        .iter()
        .zip(&sealed_area)
        .map(|(l, &sa)| LayerArea {
            z: l.bottom,
            area: l.regions.iter().map(|r| r.area).sum(),
            sealed_area: sa,
        })
        .collect();
    let peak = layers
        .iter()
        .enumerate()
        .fold(None::<(usize, f64)>, |best, (i, l)| match best {
            Some((_, a)) if a >= l.area => best,
            _ => Some((i, l.area)),
        })
        .filter(|(_, a)| *a > 0.0)
        .map(|(i, a)| PeakArea {
            layer: i as u32,
            z: layers[i].z,
            area: a,
            loops: preview.layers[i].loops.clone(),
        });
    let t3 = Instant::now();
    ctx.progress(1.0);
    Ok(ResinReport {
        transform: *t,
        layer_height: opts.layer_height,
        z_range: (preview.z_min, preview.z_max),
        on_plate,
        layers,
        peak,
        suction_cups,
        trapped,
        cavities,
        islands,
        faces,
        grid: ResinGrid {
            cell: g.cell,
            size: [g.nx, g.ny],
            layers: g.nz,
            spans: n,
            origin: g.origin,
        },
        open_chains: preview.layers.iter().map(|l| l.open_chains).sum(),
        timings: [t1 - t0, t2 - t1, t3 - t2],
    })
}

/// [`check_resin`] that builds the MESH-03 index first (tests, one-off calls).
///
/// # Errors
/// As [`check_resin`].
pub fn check_mesh_resin(
    m: Arc<IndexedMesh>,
    t: &Transform,
    opts: &ResinOpts,
    ctx: &JobCtx,
) -> Result<ResinReport, AmError> {
    let s = MeshSpatial::build(m, &BvhOpts::default(), ctx)?;
    check_resin(&s, t, opts, ctx)
}

/// The resin terms of one candidate orientation for the Resin orientation preset (AM-04): the
/// item rotated by `rotation`, elevated by `elevation` (0 = on the plate), checked with
/// [`ResinOpts::coarse`].
///
/// # Errors
/// As [`check_resin`].
pub fn resin_orientation_terms(
    s: &MeshSpatial,
    rotation: DQuat,
    elevation: f64,
    opts: &ResinOpts,
    ctx: &JobCtx,
) -> Result<ResinScoreTerms, AmError> {
    let m = s.mesh();
    let p = Placement {
        rotation,
        xy: DVec2::ZERO,
        z: ZMode::OnPlate { elevation },
    };
    let t = effective_transform(m, &p);
    let r = check_resin(s, &t, &opts.coarse(), ctx)?;
    let v = m.signed_volume();
    let v = if v.abs() > 1e-9 {
        v
    } else {
        let b = m.aabb();
        (b.max - b.min).element_product()
    };
    Ok(r.score_terms(v))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x0: f64, y0: f64, w: f64) -> Vec<DVec2> {
        vec![
            DVec2::new(x0, y0),
            DVec2::new(x0 + w, y0),
            DVec2::new(x0 + w, y0 + w),
            DVec2::new(x0, y0 + w),
        ]
    }

    #[test]
    fn row_spans_are_the_complement_of_cell_centres_inside() {
        let mut out = Vec::new();
        // Cells of 1 mm from x = 0: centres 0.5, 1.5, …; solid [1.2, 3.6) holds 1.5, 2.5, 3.5.
        row_spans(&[1.2, 3.6], 0.0, 1.0, 6, &mut out);
        assert_eq!(out, vec![[0, 1], [4, 6]]);
        out.clear();
        row_spans(&[], 0.0, 1.0, 4, &mut out);
        assert_eq!(out, vec![[0, 4]]);
        out.clear();
        // A sliver between two centres lights nothing.
        row_spans(&[1.6, 2.4], 0.0, 1.0, 4, &mut out);
        assert_eq!(out, vec![[0, 4]]);
    }

    #[test]
    fn pixels_lit_counts_centres_on_the_machine_grid() {
        let loops = vec![square(0.0, 0.0, 0.1)];
        let r = Region {
            outer: 0,
            holes: Vec::new(),
            area: 0.01,
            centroid: DVec2::splat(0.05),
            bounds: (DVec2::ZERO, DVec2::splat(0.1)),
        };
        // 0.035 mm pixels: centres 0.0175, 0.0525, 0.0875 → 3 × 3.
        assert_eq!(pixels_lit(&r, &loops, DVec2::splat(0.035)), 9);
        // 0.05 mm pixels: centres 0.025, 0.075 → 2 × 2.
        assert_eq!(pixels_lit(&r, &loops, DVec2::splat(0.05)), 4);
    }

    #[test]
    fn union_find_keeps_the_outside_as_root() {
        let mut uf = UnionFind::new(5);
        uf.union(0, 1, 4);
        uf.union(2, 4, 4);
        uf.union(1, 2, 4);
        assert_eq!(uf.find(0), 4);
        assert_eq!(uf.find(3), 3);
    }
}
