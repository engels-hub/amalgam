//! Printability checks for FFF and general processes (S16 AM-07).
//!
//! - **Thin walls:** the MESH-11 per-vertex wall thickness ([`amg_mesh::wall_thickness_field`])
//!   below `max(k × nozzle, min_feature)` ([`PrintabilityOpts::thin_wall_threshold`]). The
//!   field is a property of the body (rigid placements do not change it), so callers cache it
//!   per mesh and pass it in.
//! - **Sliced preview:** the item is sliced in the plate frame at the middle of every layer
//!   (first layer `first_layer_height`, then `layer_height`) with [`amg_mesh::section`]. Each
//!   layer sections only the faces whose z-range spans its plane (bucketed once), so the cost
//!   is proportional to the crossings, not `layers × faces`. Closed loops are nested by
//!   even-odd depth into regions (outer loop + holes); open chains (an open or non-manifold
//!   mesh) are counted and make the result approximate.
//! - **Small features:** regions of a layer with area below `min_feature²`, merged across
//!   consecutive layers into one feature when they overlap in plan.
//! - **Layer islands:** a region of layer `i ≥ 1` that does not overlap any region of layer
//!   `i − 1`. Overlap is tested on scan rows (spacing [`PrintabilityOpts::raster`]) and, when
//!   the rows find none, exactly on the polygons (vertex-in-region and edge crossings), so a
//!   sliver overlap thinner than a row still counts as support.
//! - **Bridges:** the unsupported part `U = layer i − layer i−1` is split into connected
//!   components on the rows. A component is a bridge when, in some scan direction (0°, 45°,
//!   90°, 135° and the component's two principal axes), at least half of its span length lies on spans whose both ends rest on layer
//!   `i − 1` (an end of the span is a boundary of the lower layer, not an edge of the part).
//!   Its length is the longest such span in the best (shortest) bridging direction, which is
//!   how a slicer orients bridge infill. Spans along the scan direction are exact; across it
//!   the resolution is the row spacing.
//!
//! Every result is a pure function of (mesh, transform, options, field): layers run in
//! parallel and are combined in layer order, so the output does not depend on the thread
//! count.

use std::f64::consts::FRAC_PI_4;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use amg_core::glam::{DVec2, DVec3};
use amg_core::{Plane, Point3, Transform};
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;
use amg_mesh::{
    BvhOpts, IndexedMesh, MeshSpatial, Polyline3, ThicknessField, ThicknessOpts, VertexId,
};
use rayon::prelude::*;

use crate::AmError;
use crate::machine::{Machine, ProcessParams};
use crate::place::{point_in_polygon, signed_area};

/// Default wall factor `k`: walls thinner than `k × nozzle` are flagged.
pub const DEFAULT_WALL_FACTOR: f64 = 2.0;
/// Default scan-row cap per layer and direction (the row spacing grows past it).
pub const DEFAULT_MAX_ROWS: u32 = 4096;
/// Scan directions of the bridge test, rad.
pub const BRIDGE_DIRECTIONS: [f64; 4] = [0.0, FRAC_PI_4, 2.0 * FRAC_PI_4, 3.0 * FRAC_PI_4];
/// Principal-axis directions closer than this to an existing one are not added, rad.
const DIRECTION_MERGE: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// Most scan directions per layer (fixed + principal axes).
const MAX_DIRECTIONS: usize = 16;
/// Share of a component's span length that must rest on both ends for a direction to bridge.
pub const BRIDGE_ANCHORED_SHARE: f64 = 0.5;
/// Lengths below this are zero, mm.
const LEN_EPS: f64 = 1e-9;
/// Loops with less area are dropped, mm².
const AREA_EPS: f64 = 1e-12;

/// Options of a printability check.
#[derive(Clone, Debug, PartialEq)]
pub struct PrintabilityOpts {
    /// Nozzle diameter (line width proxy), mm.
    pub nozzle: f64,
    /// Wall factor `k` (default 2).
    pub wall_factor: f64,
    /// Smallest printable feature, mm (the machine's `min_feature`).
    pub min_feature: f64,
    /// Layer height of the sliced preview, mm.
    pub layer_height: f64,
    /// First layer height, mm.
    pub first_layer_height: f64,
    /// Scan-row spacing, mm; `≤ 0` or not finite: `nozzle / 4`. It grows so that a layer
    /// needs at most `max_rows` rows per direction.
    pub raster: f64,
    /// Row cap per layer and direction.
    pub max_rows: u32,
    /// Wall-thickness rays (MESH-11).
    pub thickness: ThicknessOpts,
}

impl PrintabilityOpts {
    /// Defaults for `m`: FFF uses its first nozzle and its layer heights; resin the larger
    /// pixel pitch and its layer height; powder the machine's `min_feature` and layer height.
    pub fn for_machine(m: &Machine) -> Self {
        let (nozzle, layer, first) = match &m.process {
            ProcessParams::Fff(p) => (
                p.nozzle_diameters.first().copied().unwrap_or(0.4),
                p.layer_height,
                p.first_layer_height,
            ),
            ProcessParams::Resin(r) => (r.pixel_size.max_element(), r.layer_height, r.layer_height),
            ProcessParams::Powder { layer_height } => (m.min_feature, *layer_height, *layer_height),
        };
        PrintabilityOpts {
            nozzle,
            wall_factor: DEFAULT_WALL_FACTOR,
            min_feature: m.min_feature,
            layer_height: layer,
            first_layer_height: first,
            raster: 0.0,
            max_rows: DEFAULT_MAX_ROWS,
            thickness: ThicknessOpts::default(),
        }
    }

    /// Walls thinner than this are flagged: `max(k × nozzle, min_feature)`, mm.
    pub fn thin_wall_threshold(&self) -> f64 {
        (self.wall_factor * self.nozzle).max(self.min_feature)
    }

    /// Regions with less area are small features: `min_feature²`, mm².
    pub fn small_feature_area(&self) -> f64 {
        self.min_feature * self.min_feature
    }

    fn validate(&self) -> Result<(), AmError> {
        let bad = |s: &str| Err(AmError::InvalidOption(s.to_owned()));
        let pos = |v: f64| v > 0.0 && v.is_finite();
        if !pos(self.nozzle) {
            return bad("nozzle must be finite and > 0");
        }
        if !pos(self.wall_factor) {
            return bad("wall_factor must be finite and > 0");
        }
        if !(self.min_feature >= 0.0 && self.min_feature.is_finite()) {
            return bad("min_feature must be finite and ≥ 0");
        }
        if !pos(self.layer_height) {
            return bad("layer_height must be finite and > 0");
        }
        if !pos(self.first_layer_height) {
            return bad("first_layer_height must be finite and > 0");
        }
        if self.max_rows == 0 {
            return bad("max_rows must be ≥ 1");
        }
        Ok(())
    }
}

/// Thin-wall result.
#[derive(Clone, Debug, PartialEq)]
pub struct ThinWalls {
    /// The threshold used, mm.
    pub threshold: f64,
    /// Vertices with a finite thickness below the threshold.
    pub thin_vertices: usize,
    /// Σ face area × (share of its corners below the threshold), mm².
    pub thin_area: f64,
    /// Thinnest finite value, mm.
    pub min: Option<f64>,
    /// The thinnest vertex.
    pub thinnest: Option<VertexId>,
}

impl ThinWalls {
    /// Whether any wall is thinner than the threshold.
    pub fn flagged(&self) -> bool {
        self.thin_vertices > 0
    }
}

/// Thin walls of `m` from its MESH-11 field (any placement).
pub fn thin_walls(m: &IndexedMesh, field: &ThicknessField, threshold: f64) -> ThinWalls {
    let thin = |v: u32| {
        field
            .values
            .get(v as usize)
            .is_some_and(|&t| t.is_finite() && t < threshold)
    };
    let mut used = vec![false; m.positions.len()];
    for t in &m.tris {
        for &v in t {
            used[v as usize] = true;
        }
    }
    let mut thin_vertices = 0;
    let mut min: Option<(f64, u32)> = None;
    for (i, &t) in field.values.iter().enumerate() {
        if !used.get(i).copied().unwrap_or(false) || !t.is_finite() {
            continue;
        }
        if t < threshold {
            thin_vertices += 1;
        }
        if min.is_none_or(|(b, _)| t < b) {
            min = Some((t, i as u32));
        }
    }
    let thin_area = m
        .tris
        .iter()
        .enumerate()
        .map(|(f, t)| {
            let k = t.iter().filter(|&&v| thin(v)).count();
            if k == 0 {
                0.0
            } else {
                m.face_area(amg_mesh::FaceId(f as u32)) * k as f64 / 3.0
            }
        })
        .sum();
    ThinWalls {
        threshold,
        thin_vertices,
        thin_area,
        min: min.map(|m| m.0),
        thinnest: min.map(|m| VertexId(m.1)),
    }
}

/// One layer of the sliced preview.
#[derive(Clone, Debug, Default)]
pub struct Layer {
    /// Plate z of the slicing plane (middle of the layer), mm.
    pub z: f64,
    /// Bottom of the layer, mm.
    pub bottom: f64,
    /// Closed section loops in the plate frame (xy), any orientation.
    pub loops: Vec<Vec<DVec2>>,
    /// Regions: index of the outer loop and of its holes.
    pub regions: Vec<Region>,
    /// Open section chains (open or non-manifold input).
    pub open_chains: usize,
}

/// One connected region of a layer: an outer loop and its holes.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    /// Index of the outer loop in [`Layer::loops`].
    pub outer: usize,
    /// Indices of its holes.
    pub holes: Vec<usize>,
    /// Area (outer − holes), mm².
    pub area: f64,
    /// Area centroid (xy), mm.
    pub centroid: DVec2,
    /// Bounds of the outer loop (min, max).
    pub bounds: (DVec2, DVec2),
}

/// The sliced preview of an item.
#[derive(Clone, Debug, Default)]
pub struct SlicedPreview {
    /// Lowest plate z of the item (layer 0 starts here), mm.
    pub z_min: f64,
    /// Highest plate z, mm.
    pub z_max: f64,
    /// Layers, bottom up.
    pub layers: Vec<Layer>,
}

/// A small feature: regions below `min_feature²` on consecutive overlapping layers.
#[derive(Clone, Debug, PartialEq)]
pub struct SmallFeature {
    /// First layer.
    pub first_layer: u32,
    /// Last layer.
    pub last_layer: u32,
    /// Smallest region area, mm².
    pub min_area: f64,
    /// Plate position of the region centroid on the first layer.
    pub position: Point3,
}

/// A layer island: a region resting on nothing in the layer below.
#[derive(Clone, Debug, PartialEq)]
pub struct LayerIsland {
    /// Layer index (0 = first layer).
    pub layer: u32,
    /// Bottom of the layer (where support must reach), mm.
    pub z: f64,
    /// Region area, mm².
    pub area: f64,
    /// Plate position of the region centroid at `z`.
    pub position: Point3,
}

/// A bridge: an unsupported region that rests on the layer below at both ends.
#[derive(Clone, Debug, PartialEq)]
pub struct Bridge {
    /// Layer index.
    pub layer: u32,
    /// Bottom of the layer, mm.
    pub z: f64,
    /// Bridge length (longest anchored span in the shortest bridging direction), mm.
    pub length: f64,
    /// Scan direction in the plate's xy plane, rad from +X.
    pub direction: f64,
    /// Ends of the longest span (plate frame, at `z`).
    pub ends: [Point3; 2],
    /// Unsupported area of the component, mm².
    pub area: f64,
}

/// Result of [`check_printability`].
#[derive(Clone, Debug)]
pub struct PrintabilityReport {
    /// The transform analysed (body-local → plate).
    pub transform: Transform,
    /// The wall-thickness field used (body-local, per vertex).
    pub thickness: Arc<ThicknessField>,
    /// Thin walls.
    pub thin_walls: ThinWalls,
    /// Layers of the sliced preview.
    pub layer_count: usize,
    /// Lowest and highest plate z, mm.
    pub z_range: (f64, f64),
    /// Small features, by first layer.
    pub small_features: Vec<SmallFeature>,
    /// Layer islands, by layer.
    pub islands: Vec<LayerIsland>,
    /// Bridges at least one nozzle long, longest first.
    pub bridges: Vec<Bridge>,
    /// Scan-row spacing used, mm.
    pub raster: f64,
    /// Open section chains over all layers (open input: results are approximate).
    pub open_chains: usize,
    /// Time spent on the thickness field (0 when passed in), slicing and the layer checks.
    pub timings: [Duration; 3],
}

impl PrintabilityReport {
    /// The longest bridge.
    pub fn max_bridge(&self) -> Option<&Bridge> {
        self.bridges.first()
    }

    /// Whether some section did not close (open or non-manifold mesh).
    pub fn approximate(&self) -> bool {
        self.open_chains > 0
    }
}

// --------------------------------------------------------------------------------- slicing

/// Plate z of the plane of layer `i`.
fn plane_z(z_min: f64, first: f64, h: f64, i: usize) -> f64 {
    if i == 0 {
        z_min + 0.5 * first
    } else {
        z_min + first + (i as f64 - 0.5) * h
    }
}

fn layer_bottom(z_min: f64, first: f64, h: f64, i: usize) -> f64 {
    if i == 0 {
        z_min
    } else {
        z_min + first + (i as f64 - 1.0) * h
    }
}

/// Number of layers for a part of `height`.
fn layer_count(height: f64, first: f64, h: f64) -> usize {
    if height <= first {
        1
    } else {
        1 + ((height - first) / h - 1e-9).ceil().max(0.0) as usize
    }
}

/// First layer index whose plane is at or above `z` (may be `n`).
fn first_plane_at_or_above(z: f64, z_min: f64, first: f64, h: f64, n: usize) -> usize {
    let approx = if z <= z_min + 0.5 * first {
        0
    } else {
        ((z - z_min - first) / h + 0.5).floor().max(0.0) as usize
    };
    let mut i = approx.min(n);
    while i > 0 && plane_z(z_min, first, h, i - 1) >= z {
        i -= 1;
    }
    while i < n && plane_z(z_min, first, h, i) < z {
        i += 1;
    }
    i
}

/// Slices `m` at `t` into layers (see the module docs). Cancellable between layers.
///
/// # Errors
/// [`AmError::InvalidOption`] for bad heights, [`AmError::Cancelled`].
pub fn slice_preview(
    m: &IndexedMesh,
    t: &Transform,
    opts: &PrintabilityOpts,
    ctx: &JobCtx,
) -> Result<SlicedPreview, AmError> {
    opts.validate()?;
    let pts: Vec<DVec3> = m
        .positions
        .par_iter()
        .map(|&p| t.transform_point3(p))
        .collect();
    let mut used = vec![false; pts.len()];
    for tri in &m.tris {
        for &v in tri {
            used[v as usize] = true;
        }
    }
    let (z_min, z_max) = pts
        .iter()
        .zip(&used)
        .filter(|(_, u)| **u)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (p, _)| {
            (lo.min(p.z), hi.max(p.z))
        });
    if z_min > z_max {
        return Ok(SlicedPreview::default());
    }
    ctx.checkpoint()?;
    let (first, h) = (opts.first_layer_height, opts.layer_height);
    let n = layer_count(z_max - z_min, first, h);
    // Bucket faces by the planes they span (counting sort).
    let spans: Vec<(u32, u32)> = m
        .tris
        .par_iter()
        .map(|tri| {
            let zs = tri.map(|v| pts[v as usize].z);
            let lo = zs[0].min(zs[1]).min(zs[2]);
            let hi = zs[0].max(zs[1]).max(zs[2]);
            let a = first_plane_at_or_above(lo, z_min, first, h, n);
            let mut b = a;
            while b < n && plane_z(z_min, first, h, b) <= hi {
                b += 1;
            }
            (a as u32, b as u32)
        })
        .collect();
    let mut start = vec![0usize; n + 1];
    for &(a, b) in &spans {
        for l in a..b {
            start[l as usize + 1] += 1;
        }
    }
    for i in 0..n {
        start[i + 1] += start[i];
    }
    let mut fill = start.clone();
    let mut faces = vec![0u32; start[n]];
    for (f, &(a, b)) in spans.iter().enumerate() {
        for l in a..b {
            faces[fill[l as usize]] = f as u32;
            fill[l as usize] += 1;
        }
    }
    drop(spans);
    ctx.checkpoint()?;
    let done = AtomicUsize::new(0);
    let stop = AtomicBool::new(false);
    let layers: Vec<Option<Layer>> = (0..n)
        .into_par_iter()
        .map(|i| {
            if stop.load(Ordering::Relaxed) || ctx.is_cancelled() {
                stop.store(true, Ordering::Relaxed);
                return None;
            }
            let layer = slice_layer(
                m,
                &pts,
                &faces[start[i]..start[i + 1]],
                plane_z(z_min, first, h, i),
                layer_bottom(z_min, first, h, i),
            );
            let k = done.fetch_add(1, Ordering::Relaxed) + 1;
            if k.is_multiple_of(16) {
                ctx.progress(k as f32 / n as f32);
            }
            Some(layer)
        })
        .collect();
    ctx.checkpoint()?;
    let layers: Option<Vec<Layer>> = layers.into_iter().collect();
    let layers = layers.ok_or(AmError::Cancelled)?;
    Ok(SlicedPreview {
        z_min,
        z_max,
        layers,
    })
}

/// One layer: the faces spanning plane `z` as a sub-mesh, `amg_mesh::section`, regions.
fn slice_layer(m: &IndexedMesh, pts: &[DVec3], faces: &[u32], z: f64, bottom: f64) -> Layer {
    let mut layer = Layer {
        z,
        bottom,
        ..Layer::default()
    };
    if faces.is_empty() {
        return layer;
    }
    let mut ids: Vec<u32> = faces.iter().flat_map(|&f| m.tris[f as usize]).collect();
    ids.sort_unstable();
    ids.dedup();
    let local = |v: u32| ids.partition_point(|&x| x < v) as u32;
    let positions: Vec<DVec3> = ids.iter().map(|&v| pts[v as usize]).collect();
    let tris: Vec<[u32; 3]> = faces
        .iter()
        .map(|&f| m.tris[f as usize].map(local))
        .collect();
    let Ok(sub) = IndexedMesh::new(positions, tris) else {
        return layer;
    };
    let plane = Plane {
        origin: Point3::new(0.0, 0.0, z),
        ..Plane::XY
    };
    let lines: Vec<Polyline3> = amg_mesh::section(&sub, &plane, 0.0);
    for l in lines {
        if !l.closed {
            layer.open_chains += 1;
            continue;
        }
        let pts: Vec<DVec2> = l.points.iter().map(|p| p.truncate()).collect();
        if pts.len() >= 3 && signed_area(&pts).abs() > AREA_EPS {
            layer.loops.push(pts);
        }
    }
    layer.regions = regions_of(&layer.loops);
    layer
}

fn bounds_of(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter().fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(lo, hi), p| (lo.min(*p), hi.max(*p)),
    )
}

fn bounds_overlap(a: &(DVec2, DVec2), b: &(DVec2, DVec2), pad: f64) -> bool {
    a.0.x <= b.1.x + pad && b.0.x <= a.1.x + pad && a.0.y <= b.1.y + pad && b.0.y <= a.1.y + pad
}

fn bounds_inside(inner: &(DVec2, DVec2), outer: &(DVec2, DVec2)) -> bool {
    inner.0.cmpge(outer.0).all() && inner.1.cmple(outer.1).all()
}

/// Area centroid of a polygon (any orientation) and its absolute area.
fn centroid_area(p: &[DVec2]) -> (DVec2, f64) {
    let mut a = 0.0;
    let mut c = DVec2::ZERO;
    let mut j = p.len() - 1;
    for i in 0..p.len() {
        let cr = p[j].perp_dot(p[i]);
        a += cr;
        c += (p[j] + p[i]) * cr;
        j = i;
    }
    if a.abs() <= AREA_EPS {
        return (p[0], 0.0);
    }
    (c / (3.0 * a), 0.5 * a.abs())
}

/// Nests loops by even-odd depth into regions.
fn regions_of(loops: &[Vec<DVec2>]) -> Vec<Region> {
    let info: Vec<((DVec2, DVec2), f64)> = loops
        .iter()
        .map(|l| (bounds_of(l), signed_area(l).abs()))
        .collect();
    // Containers of each loop: larger loops whose bounds contain it and that contain its first
    // point.
    let parents: Vec<Vec<usize>> = (0..loops.len())
        .map(|i| {
            (0..loops.len())
                .filter(|&j| {
                    j != i
                        && info[j].1 > info[i].1
                        && bounds_inside(&info[i].0, &info[j].0)
                        && point_in_polygon(loops[i][0], &loops[j])
                })
                .collect()
        })
        .collect();
    let depth: Vec<usize> = parents.iter().map(Vec::len).collect();
    let mut regions: Vec<Region> = Vec::new();
    let mut region_of = vec![usize::MAX; loops.len()];
    for i in 0..loops.len() {
        if depth[i].is_multiple_of(2) {
            region_of[i] = regions.len();
            regions.push(Region {
                outer: i,
                holes: Vec::new(),
                area: 0.0,
                centroid: DVec2::ZERO,
                bounds: info[i].0,
            });
        }
    }
    for i in 0..loops.len() {
        if !depth[i].is_multiple_of(2) {
            // The direct parent: the smallest container one level up.
            if let Some(&p) = parents[i]
                .iter()
                .filter(|&&j| depth[j] + 1 == depth[i])
                .min_by(|&&a, &&b| info[a].1.total_cmp(&info[b].1))
            {
                regions[region_of[p]].holes.push(i);
            }
        }
    }
    for r in &mut regions {
        let (c0, a0) = centroid_area(&loops[r.outer]);
        let mut m = c0 * a0;
        let mut a = a0;
        for &h in &r.holes {
            let (ch, ah) = centroid_area(&loops[h]);
            m -= ch * ah;
            a -= ah;
        }
        r.area = a.max(0.0);
        r.centroid = if a > AREA_EPS { m / a } else { c0 };
    }
    regions
}

fn point_in_region(p: DVec2, r: &Region, loops: &[Vec<DVec2>]) -> bool {
    point_in_polygon(p, &loops[r.outer]) && !r.holes.iter().any(|&h| point_in_polygon(p, &loops[h]))
}

fn segments_cross(a0: DVec2, a1: DVec2, b0: DVec2, b1: DVec2) -> bool {
    let d1 = (a1 - a0).perp_dot(b0 - a0);
    let d2 = (a1 - a0).perp_dot(b1 - a0);
    let d3 = (b1 - b0).perp_dot(a0 - b0);
    let d4 = (b1 - b0).perp_dot(a1 - b0);
    (d1 > 0.0) != (d2 > 0.0) && (d3 > 0.0) != (d4 > 0.0) && d1.abs() > 0.0 && d2.abs() > 0.0
}

fn region_edges<'a>(
    r: &'a Region,
    loops: &'a [Vec<DVec2>],
) -> impl Iterator<Item = (DVec2, DVec2)> + 'a {
    std::iter::once(r.outer)
        .chain(r.holes.iter().copied())
        .flat_map(move |l| {
            let p = &loops[l];
            (0..p.len()).map(move |i| (p[i], p[(i + 1) % p.len()]))
        })
}

/// Exact overlap test of two regions (positive-area overlap, up to edge touching).
fn regions_overlap(a: &Region, la: &[Vec<DVec2>], b: &Region, lb: &[Vec<DVec2>]) -> bool {
    if !bounds_overlap(&a.bounds, &b.bounds, 0.0) {
        return false;
    }
    if la[a.outer].iter().any(|&p| point_in_region(p, b, lb))
        || lb[b.outer].iter().any(|&p| point_in_region(p, a, la))
    {
        return true;
    }
    for (a0, a1) in region_edges(a, la) {
        let ab = (a0.min(a1), a0.max(a1));
        if !bounds_overlap(&ab, &b.bounds, 0.0) {
            continue;
        }
        if region_edges(b, lb).any(|(b0, b1)| segments_cross(a0, a1, b0, b1)) {
            return true;
        }
    }
    false
}

// ------------------------------------------------------------------------------ scan rows

/// A span of a scan row: `[a, b]` along the (rotated) x axis, owned by `id`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Span {
    row: i64,
    a: f64,
    b: f64,
    id: u32,
}

/// Rotation into the frame of a scan direction: x' along the direction.
#[derive(Clone, Copy)]
struct Rot {
    c: f64,
    s: f64,
}

impl Rot {
    fn new(theta: f64) -> Self {
        Rot {
            c: theta.cos(),
            s: theta.sin(),
        }
    }
    fn to(&self, p: DVec2) -> DVec2 {
        DVec2::new(self.c * p.x + self.s * p.y, -self.s * p.x + self.c * p.y)
    }
    fn from(&self, p: DVec2) -> DVec2 {
        DVec2::new(self.c * p.x - self.s * p.y, self.s * p.x + self.c * p.y)
    }
}

/// Even-odd spans of the polygons `loops` (already rotated), rows at `y = (j + ½)·s`.
fn spans_of(loops: &[&[DVec2]], s: f64, id: u32, out: &mut Vec<Span>) {
    let mut hits: Vec<(i64, f64)> = Vec::new();
    for p in loops {
        let n = p.len();
        for i in 0..n {
            let (u, v) = (p[i], p[(i + 1) % n]);
            if u.y.total_cmp(&v.y).is_eq() {
                continue;
            }
            let (lo, hi) = if u.y < v.y { (u, v) } else { (v, u) };
            // Rows with lo.y ≤ y < hi.y.
            let j0 = ((lo.y / s) - 0.5).ceil() as i64;
            let j1 = ((hi.y / s) - 0.5).ceil() as i64;
            for j in j0..j1 {
                let y = (j as f64 + 0.5) * s;
                if y < lo.y || y >= hi.y {
                    continue;
                }
                let x = lo.x + (hi.x - lo.x) * (y - lo.y) / (hi.y - lo.y);
                hits.push((j, x));
            }
        }
    }
    hits.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    for pair in hits.chunk_by(|a, b| a.0 == b.0) {
        for c in pair.chunks_exact(2) {
            if c[1].1 - c[0].1 > LEN_EPS {
                out.push(Span {
                    row: c[0].0,
                    a: c[0].1,
                    b: c[1].1,
                    id,
                });
            }
        }
    }
}

/// Spans of every region of `layer` in direction `rot`, sorted by (row, a).
fn layer_spans(layer: &Layer, rot: Rot, s: f64) -> Vec<Span> {
    let rotated: Vec<Vec<DVec2>> = layer
        .loops
        .iter()
        .map(|l| l.iter().map(|p| rot.to(*p)).collect())
        .collect();
    let mut out = Vec::new();
    for (k, r) in layer.regions.iter().enumerate() {
        let ls: Vec<&[DVec2]> = std::iter::once(r.outer)
            .chain(r.holes.iter().copied())
            .map(|i| rotated[i].as_slice())
            .collect();
        spans_of(&ls, s, k as u32, &mut out);
    }
    out.sort_unstable_by(|a, b| a.row.cmp(&b.row).then(a.a.total_cmp(&b.a)));
    out
}

/// The spans of `all` (sorted by (row, a)) in `row`.
fn row_slice(all: &[Span], row: i64) -> &[Span] {
    let lo = all.partition_point(|s| s.row < row);
    let hi = all.partition_point(|s| s.row <= row);
    &all[lo..hi]
}

/// A piece of `A − B` in one row, with whether each end rests on `B`.
#[derive(Clone, Copy, Debug)]
struct Piece {
    row: i64,
    a: f64,
    b: f64,
    anchored: [bool; 2],
}

/// `A − B` per row (both sorted by (row, a); spans of one layer do not overlap).
fn difference(a: &[Span], b: &[Span]) -> Vec<Piece> {
    let mut out = Vec::new();
    for sa in a {
        let below = row_slice(b, sa.row);
        let mut x = sa.a;
        let mut left_anchored = false;
        for sb in below {
            if sb.b <= x || sb.a >= sa.b {
                continue;
            }
            if sb.a > x + LEN_EPS {
                out.push(Piece {
                    row: sa.row,
                    a: x,
                    b: sb.a,
                    anchored: [left_anchored, true],
                });
            }
            x = x.max(sb.b);
            left_anchored = true;
            if x >= sa.b {
                break;
            }
        }
        if sa.b > x + LEN_EPS {
            out.push(Piece {
                row: sa.row,
                a: x,
                b: sa.b,
                anchored: [left_anchored, false],
            });
        }
    }
    out
}

fn find(parent: &mut [u32], mut x: u32) -> u32 {
    while parent[x as usize] != x {
        parent[x as usize] = parent[parent[x as usize] as usize];
        x = parent[x as usize];
    }
    x
}

/// Connected components of pieces (sorted by row, then a): pieces of adjacent rows that
/// overlap are connected. Returns the component per piece, numbered by first appearance.
fn components(p: &[Piece]) -> (Vec<u32>, usize) {
    let mut parent: Vec<u32> = (0..p.len() as u32).collect();
    let mut row_start = 0;
    let mut prev: (usize, usize) = (0, 0);
    while row_start < p.len() {
        let row = p[row_start].row;
        let mut end = row_start;
        while end < p.len() && p[end].row == row {
            end += 1;
        }
        if prev.1 > prev.0 && p[prev.0].row == row - 1 {
            let (mut i, mut j) = (prev.0, row_start);
            while i < prev.1 && j < end {
                if p[i].b > p[j].a + LEN_EPS && p[j].b > p[i].a + LEN_EPS {
                    let (ri, rj) = (find(&mut parent, i as u32), find(&mut parent, j as u32));
                    if ri != rj {
                        parent[ri.max(rj) as usize] = ri.min(rj);
                    }
                }
                if p[i].b < p[j].b {
                    i += 1;
                } else {
                    j += 1;
                }
            }
        }
        prev = (row_start, end);
        row_start = end;
    }
    let mut label = vec![u32::MAX; p.len()];
    let mut ids = Vec::with_capacity(p.len());
    let mut n = 0;
    for i in 0..p.len() {
        let r = find(&mut parent, i as u32) as usize;
        if label[r] == u32::MAX {
            label[r] = n;
            n += 1;
        }
        ids.push(label[r]);
    }
    (ids, n as usize)
}

// ---------------------------------------------------------------------------- layer checks

/// Scan-row spacing for `opts` over xy bounds of extent `extent`.
fn raster_for(opts: &PrintabilityOpts, extent: f64) -> f64 {
    let base = if opts.raster > 0.0 && opts.raster.is_finite() {
        opts.raster
    } else {
        opts.nozzle / 4.0
    };
    base.max(extent / f64::from(opts.max_rows))
}

/// Islands of layer `i ≥ 1`: regions with no overlap with layer `i − 1`, first on the 0° rows
/// `a0` / `b0` of the two layers, then exactly on the polygons.
fn islands_in_layer(
    preview: &SlicedPreview,
    i: usize,
    a0: &[Span],
    b0: &[Span],
) -> Vec<LayerIsland> {
    let layer = &preview.layers[i];
    let below = &preview.layers[i - 1];
    let mut supported = vec![false; layer.regions.len()];
    for sa in a0 {
        if supported[sa.id as usize] {
            continue;
        }
        if row_slice(b0, sa.row)
            .iter()
            .any(|sb| sb.b > sa.a + LEN_EPS && sa.b > sb.a + LEN_EPS)
        {
            supported[sa.id as usize] = true;
        }
    }
    let mut out = Vec::new();
    for (k, r) in layer.regions.iter().enumerate() {
        if supported[k] {
            continue;
        }
        let exact = below
            .regions
            .iter()
            .any(|q| regions_overlap(r, &layer.loops, q, &below.loops));
        if !exact && r.area > AREA_EPS {
            out.push(LayerIsland {
                layer: i as u32,
                z: layer.bottom,
                area: r.area,
                position: r.centroid.extend(layer.bottom),
            });
        }
    }
    out
}

/// Layer islands of a sliced preview (AM-15 resin checks: the islands alone, without the
/// bridge and small-feature passes), rows `raster` apart. With `first_layer`, every region of
/// layer 0 is an island too (an elevated resin item rests on supports, not on the plate).
/// Cancellable between layers; ordered by layer.
pub(crate) fn layer_islands(
    preview: &SlicedPreview,
    raster: f64,
    first_layer: bool,
    ctx: &JobCtx,
) -> Result<Vec<LayerIsland>, AmError> {
    let n = preview.layers.len();
    let rot0 = Rot::new(0.0);
    let spans0: Vec<Vec<Span>> = preview
        .layers
        .par_iter()
        .map(|l| layer_spans(l, rot0, raster))
        .collect();
    ctx.checkpoint()?;
    let stop = AtomicBool::new(false);
    let found: Vec<Option<Vec<LayerIsland>>> = (1..n)
        .into_par_iter()
        .map(|i| {
            if stop.load(Ordering::Relaxed) || ctx.is_cancelled() {
                stop.store(true, Ordering::Relaxed);
                return None;
            }
            Some(islands_in_layer(preview, i, &spans0[i], &spans0[i - 1]))
        })
        .collect();
    ctx.checkpoint()?;
    let mut out = Vec::new();
    if first_layer && let Some(l) = preview.layers.first() {
        out.extend(
            l.regions
                .iter()
                .filter(|r| r.area > AREA_EPS)
                .map(|r| LayerIsland {
                    layer: 0,
                    z: l.bottom,
                    area: r.area,
                    position: r.centroid.extend(l.bottom),
                }),
        );
    }
    for f in found {
        out.extend(f.ok_or(AmError::Cancelled)?);
    }
    Ok(out)
}

#[derive(Default)]
struct LayerFindings {
    small: Vec<SmallRegion>,
    islands: Vec<LayerIsland>,
    bridges: Vec<Bridge>,
}

/// Islands, small regions and bridges of layer `i` (needs layer `i − 1`).
fn check_layer(
    preview: &SlicedPreview,
    i: usize,
    opts: &PrintabilityOpts,
    s: f64,
    spans0: &[Vec<Span>],
) -> LayerFindings {
    let layer = &preview.layers[i];
    let mut f = LayerFindings::default();
    let small_area = opts.small_feature_area();
    for r in &layer.regions {
        if r.area < small_area {
            f.small.push((i as u32, r.area, r.centroid, r.bounds));
        }
    }
    if i == 0 {
        return f;
    }
    let below = &preview.layers[i - 1];
    let (a0, b0) = (&spans0[i], &spans0[i - 1]);
    f.islands = islands_in_layer(preview, i, a0, b0);
    // Bridges: components of U = A − B on the 0° rows.
    let u0 = difference(a0, b0);
    if u0.is_empty() {
        return f;
    }
    let (comp, n) = components(&u0);
    // Area and second moments per component (0° frame) → principal axes.
    let mut mom = vec![[0.0f64; 6]; n];
    for (k, p) in u0.iter().enumerate() {
        let len = p.b - p.a;
        let (x, y) = (0.5 * (p.a + p.b), (p.row as f64 + 0.5) * s);
        let w = len * s;
        let m = &mut mom[comp[k] as usize];
        m[0] += w;
        m[1] += w * x;
        m[2] += w * y;
        m[3] += w * (x * x + len * len / 12.0);
        m[4] += w * y * y;
        m[5] += w * x * y;
    }
    // Skip components too small to matter.
    let wanted: Vec<bool> = mom
        .iter()
        .map(|m| m[0] >= opts.nozzle * opts.nozzle * 0.25)
        .collect();
    if !wanted.iter().any(|w| *w) {
        return f;
    }
    // Scan directions: the fixed ones plus both principal axes of every component.
    let mut dirs: Vec<f64> = BRIDGE_DIRECTIONS.to_vec();
    for (c, m) in mom.iter().enumerate() {
        if !wanted[c] {
            continue;
        }
        let (mx, my) = (m[1] / m[0], m[2] / m[0]);
        let cxx = m[3] / m[0] - mx * mx;
        let cyy = m[4] / m[0] - my * my;
        let cxy = m[5] / m[0] - mx * my;
        let major = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
        for a in [major, major + 2.0 * FRAC_PI_4] {
            let a = a.rem_euclid(std::f64::consts::PI);
            let near = |b: f64| {
                let d = (a - b).rem_euclid(std::f64::consts::PI);
                d.min(std::f64::consts::PI - d) < DIRECTION_MERGE
            };
            if dirs.len() < MAX_DIRECTIONS && !dirs.iter().any(|&b| near(b)) {
                dirs.push(a);
            }
        }
    }
    // Per component and direction: (total length, anchored length, longest anchored piece).
    let mut stats = vec![vec![(0.0f64, 0.0f64, None::<Piece>); dirs.len()]; n];
    for (k, p) in u0.iter().enumerate() {
        accumulate(&mut stats[comp[k] as usize][0], p);
    }
    let rot0 = Rot::new(0.0);
    for (d, &theta) in dirs.iter().enumerate().skip(1) {
        let rot = Rot::new(theta);
        let ud = difference(&layer_spans(layer, rot, s), &layer_spans(below, rot, s));
        for p in &ud {
            // The component of the piece: the 0° piece containing its midpoint.
            let mid = rot.from(DVec2::new(0.5 * (p.a + p.b), (p.row as f64 + 0.5) * s));
            let m0 = rot0.to(mid);
            let row = (m0.y / s).floor() as i64;
            let lo = u0.partition_point(|q| q.row < row);
            let Some(k) = u0[lo..]
                .iter()
                .take_while(|q| q.row == row)
                .position(|q| q.a <= m0.x && m0.x <= q.b)
            else {
                continue;
            };
            let c = comp[lo + k] as usize;
            if wanted[c] {
                accumulate(&mut stats[c][d], p);
            }
        }
    }
    for (c, st) in stats.iter().enumerate() {
        if !wanted[c] {
            continue;
        }
        let mut best: Option<(f64, usize, Piece)> = None;
        for (d, &(total, anchored, longest)) in st.iter().enumerate() {
            let Some(lp) = longest else { continue };
            if total <= 0.0 || anchored < BRIDGE_ANCHORED_SHARE * total {
                continue;
            }
            let len = lp.b - lp.a;
            if best.is_none_or(|b| len < b.0) {
                best = Some((len, d, lp));
            }
        }
        let Some((len, d, lp)) = best else { continue };
        if len + LEN_EPS < opts.nozzle {
            continue;
        }
        let rot = Rot::new(dirs[d]);
        let y = (lp.row as f64 + 0.5) * s;
        let ends = [lp.a, lp.b].map(|x| rot.from(DVec2::new(x, y)).extend(layer.bottom));
        f.bridges.push(Bridge {
            layer: i as u32,
            z: layer.bottom,
            length: len,
            direction: dirs[d],
            ends,
            area: mom[c][0],
        });
    }
    f
}

fn accumulate(st: &mut (f64, f64, Option<Piece>), p: &Piece) {
    let len = p.b - p.a;
    st.0 += len;
    if p.anchored[0] && p.anchored[1] {
        st.1 += len;
        if st.2.is_none_or(|q| len > q.b - q.a) {
            st.2 = Some(*p);
        }
    }
}

/// A small region found on one layer: layer, area, centroid, bounds.
type SmallRegion = (u32, f64, DVec2, (DVec2, DVec2));

/// Merges per-layer small regions into features across consecutive overlapping layers.
fn merge_small(found: Vec<SmallRegion>, pad: f64, preview: &SlicedPreview) -> Vec<SmallFeature> {
    struct Open {
        f: SmallFeature,
        bounds: (DVec2, DVec2),
    }
    let mut done: Vec<SmallFeature> = Vec::new();
    let mut open: Vec<Open> = Vec::new();
    for (layer, area, c, b) in found {
        // Close features that did not continue on the previous layer.
        let (keep, close): (Vec<Open>, Vec<Open>) =
            open.into_iter().partition(|o| o.f.last_layer + 1 >= layer);
        done.extend(close.into_iter().map(|o| o.f));
        open = keep;
        if let Some(o) = open
            .iter_mut()
            .find(|o| o.f.last_layer + 1 == layer && bounds_overlap(&o.bounds, &b, pad))
        {
            o.f.last_layer = layer;
            o.f.min_area = o.f.min_area.min(area);
            o.bounds = b;
            continue;
        }
        let z = preview.layers[layer as usize].bottom;
        open.push(Open {
            f: SmallFeature {
                first_layer: layer,
                last_layer: layer,
                min_area: area,
                position: c.extend(z),
            },
            bounds: b,
        });
    }
    done.extend(open.into_iter().map(|o| o.f));
    done.sort_by(|a, b| {
        a.first_layer
            .cmp(&b.first_layer)
            .then(a.position.x.total_cmp(&b.position.x))
            .then(a.position.y.total_cmp(&b.position.y))
    });
    done
}

/// Findings of [`check_layers`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LayerChecks {
    /// Small features, by first layer.
    pub small_features: Vec<SmallFeature>,
    /// Layer islands, by layer.
    pub islands: Vec<LayerIsland>,
    /// Bridges at least one nozzle long, longest first.
    pub bridges: Vec<Bridge>,
    /// Scan-row spacing used, mm.
    pub raster: f64,
}

/// Layer checks over a sliced preview: small features, islands and bridges. Cancellable
/// between layers.
///
/// # Errors
/// [`AmError::InvalidOption`], [`AmError::Cancelled`].
pub fn check_layers(
    preview: &SlicedPreview,
    opts: &PrintabilityOpts,
    ctx: &JobCtx,
) -> Result<LayerChecks, AmError> {
    opts.validate()?;
    let n = preview.layers.len();
    let (lo, hi) = preview
        .layers
        .iter()
        .flat_map(|l| l.regions.iter().map(|r| r.bounds))
        .fold(
            (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
            |(a, b), (c, d)| (a.min(c), b.max(d)),
        );
    let extent = if lo.x <= hi.x {
        (hi - lo).length()
    } else {
        0.0
    };
    let s = raster_for(opts, extent);
    let rot0 = Rot::new(0.0);
    let spans0: Vec<Vec<Span>> = preview
        .layers
        .par_iter()
        .map(|l| layer_spans(l, rot0, s))
        .collect();
    ctx.checkpoint()?;
    let done = AtomicUsize::new(0);
    let stop = AtomicBool::new(false);
    let found: Vec<Option<LayerFindings>> = (0..n)
        .into_par_iter()
        .map(|i| {
            if stop.load(Ordering::Relaxed) || ctx.is_cancelled() {
                stop.store(true, Ordering::Relaxed);
                return None;
            }
            let f = check_layer(preview, i, opts, s, &spans0);
            let k = done.fetch_add(1, Ordering::Relaxed) + 1;
            if k.is_multiple_of(16) {
                ctx.progress(k as f32 / n as f32);
            }
            Some(f)
        })
        .collect();
    ctx.checkpoint()?;
    let mut small = Vec::new();
    let mut islands = Vec::new();
    let mut bridges = Vec::new();
    for f in found {
        let f = f.ok_or(AmError::Cancelled)?;
        small.extend(f.small);
        islands.extend(f.islands);
        bridges.extend(f.bridges);
    }
    bridges.sort_by(|a, b| {
        b.length
            .total_cmp(&a.length)
            .then(a.layer.cmp(&b.layer))
            .then(a.ends[0].x.total_cmp(&b.ends[0].x))
            .then(a.ends[0].y.total_cmp(&b.ends[0].y))
    });
    Ok(LayerChecks {
        small_features: merge_small(small, opts.min_feature, preview),
        islands,
        bridges,
        raster: s,
    })
}

/// The full check of one item: thin walls from `thickness` (computed on `s` when `None`, on
/// `gpu` if given), the sliced preview of the item at `t` and the layer checks.
///
/// # Errors
/// [`AmError::InvalidOption`], [`AmError::Mesh`] from the thickness pass,
/// [`AmError::Cancelled`].
pub fn check_printability(
    s: &MeshSpatial,
    t: &Transform,
    opts: &PrintabilityOpts,
    thickness: Option<Arc<ThicknessField>>,
    gpu: Option<&Gpu>,
    ctx: &JobCtx,
) -> Result<PrintabilityReport, AmError> {
    opts.validate()?;
    let m: &IndexedMesh = s.mesh();
    let t0 = Instant::now();
    let thickness = match thickness {
        Some(f) => f,
        None => {
            ctx.progress_msg(0.0, "Wall thickness");
            Arc::new(amg_mesh::wall_thickness_field(
                s,
                &opts.thickness,
                gpu,
                &ctx.sub(0.0, 0.4),
            )?)
        }
    };
    let thin = thin_walls(m, &thickness, opts.thin_wall_threshold());
    let t1 = Instant::now();
    ctx.progress_msg(0.4, "Slicing");
    let preview = slice_preview(m, t, opts, &ctx.sub(0.4, 0.8))?;
    let t2 = Instant::now();
    ctx.progress_msg(0.8, "Checking layers");
    let LayerChecks {
        small_features,
        islands,
        bridges,
        raster,
    } = check_layers(&preview, opts, &ctx.sub(0.8, 1.0))?;
    let t3 = Instant::now();
    Ok(PrintabilityReport {
        transform: *t,
        thickness,
        thin_walls: thin,
        layer_count: preview.layers.len(),
        z_range: (preview.z_min, preview.z_max),
        small_features,
        islands,
        bridges,
        raster,
        open_chains: preview.layers.iter().map(|l| l.open_chains).sum(),
        timings: [t1 - t0, t2 - t1, t3 - t2],
    })
}

/// [`check_printability`] that builds the MESH-03 index first (tests, one-off calls).
///
/// # Errors
/// As [`check_printability`].
pub fn check_mesh_printability(
    m: Arc<IndexedMesh>,
    t: &Transform,
    opts: &PrintabilityOpts,
    ctx: &JobCtx,
) -> Result<PrintabilityReport, AmError> {
    let s = MeshSpatial::build(m, &BvhOpts::default(), ctx)?;
    check_printability(&s, t, opts, None, None, ctx)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x0: f64, y0: f64, w: f64, ccw: bool) -> Vec<DVec2> {
        let mut v = vec![
            DVec2::new(x0, y0),
            DVec2::new(x0 + w, y0),
            DVec2::new(x0 + w, y0 + w),
            DVec2::new(x0, y0 + w),
        ];
        if !ccw {
            v.reverse();
        }
        v
    }

    #[test]
    fn layer_planes_and_counts() {
        assert_eq!(layer_count(10.0, 0.2, 0.2), 50);
        assert_eq!(layer_count(10.05, 0.2, 0.2), 51);
        assert_eq!(layer_count(0.1, 0.2, 0.2), 1);
        assert!((plane_z(0.0, 0.3, 0.2, 0) - 0.15).abs() < 1e-12);
        assert!((plane_z(0.0, 0.3, 0.2, 1) - 0.4).abs() < 1e-12);
        assert!((layer_bottom(0.0, 0.3, 0.2, 2) - 0.5).abs() < 1e-12);
        for z in [0.0, 0.1, 0.15, 0.16, 0.4, 0.41, 7.3] {
            let i = first_plane_at_or_above(z, 0.0, 0.3, 0.2, 100);
            assert!(plane_z(0.0, 0.3, 0.2, i) >= z);
            assert!(i == 0 || plane_z(0.0, 0.3, 0.2, i - 1) < z);
        }
    }

    #[test]
    fn regions_nest_by_depth_whatever_the_orientation() {
        // Outer 10, hole 6, island 2 inside the hole, all clockwise.
        let loops = vec![
            square(0.0, 0.0, 10.0, false),
            square(2.0, 2.0, 6.0, false),
            square(4.0, 4.0, 2.0, false),
        ];
        let r = regions_of(&loops);
        assert_eq!(r.len(), 2);
        assert_eq!(r[0].holes, vec![1]);
        assert!((r[0].area - 64.0).abs() < 1e-12);
        assert!((r[1].area - 4.0).abs() < 1e-12);
        assert!((r[1].centroid - DVec2::splat(5.0)).length() < 1e-12);
        // Exact overlap: the island lies in the hole of the frame.
        assert!(!regions_overlap(&r[1], &loops, &r[0], &loops));
        assert!(regions_overlap(&r[0], &loops, &r[0], &loops));
    }

    #[test]
    fn spans_and_difference_mark_anchors() {
        let s = 0.5;
        let a = square(0.0, 0.0, 10.0, true);
        let b1 = square(0.0, 0.0, 2.0, true);
        let b2 = square(8.0, 0.0, 2.0, true);
        let mut sa = Vec::new();
        spans_of(&[&a], s, 0, &mut sa);
        let mut sb = Vec::new();
        spans_of(&[&b1], s, 0, &mut sb);
        spans_of(&[&b2], s, 1, &mut sb);
        sb.sort_unstable_by(|x, y| x.row.cmp(&y.row).then(x.a.total_cmp(&y.a)));
        assert_eq!(sa.len(), 20);
        let d = difference(&sa, &sb);
        // Rows 0..4 have the gap 2..8 anchored both ends; rows 4..20 the full width, free.
        let both: Vec<_> = d.iter().filter(|p| p.anchored == [true, true]).collect();
        assert_eq!(both.len(), 4);
        assert!(both.iter().all(|p| (p.b - p.a - 6.0).abs() < 1e-12));
        let (comp, n) = components(&d);
        assert_eq!(n, 1);
        assert!(comp.iter().all(|&c| c == 0));
    }
}
