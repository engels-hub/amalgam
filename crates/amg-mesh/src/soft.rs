//! Direct edit (MESH-15): soft transform of a face selection with a radial or geodesic falloff.
//!
//! The corners of the selected faces move with the full transform `t`; every other vertex
//! moves by a fraction `w` of it, `p' = p + w (t(p) − p)`, where `w = profile(d / radius)` falls
//! from 1 at the selection to 0 at `radius`:
//!
//! - [`Falloff::None`]: only the selection moves (`w` is 1 or 0).
//! - [`Falloff::Linear`]: `w = 1 − s`, `d` the straight-line distance to the nearest selected
//!   vertex.
//! - [`Falloff::Smooth`]: `w = 1 − s²(3 − 2s)` (C¹ at both ends), straight-line distance.
//! - [`Falloff::Geodesic`]: the smooth profile on the shortest edge-path distance over the
//!   surface (multi-source Dijkstra from the selection, bounded by `radius`), so parts that
//!   are near in space but far along the surface (the other side of a thin wall) stay put.
//!
//! Connectivity never changes (positions only), so a manifold input stays manifold. The
//! displacement field `w(p) · D` has a gradient of at most `max|w'| · |D| / radius`
//! (`|w'| ≤ 1` linear, `≤ 1.5` smooth), so for a translation `|D| ≤ radius / 2` the map stays
//! locally injective on the surface (Jacobian determinant ≥ 1 − 0.75 > 0) and creates no fold
//! (tests in `tests/soft.rs`).
//!
//! Weights depend only on the mesh, the selection and the falloff, not on the transform:
//! [`soft_weights`] computes them once per selection, and [`SoftWeights::apply`] then moves
//! only the affected vertices for each manipulator update. [`SoftPreview`] is the drag preview
//! of a large mesh: the affected region (decimated to at most a face budget) with its weights.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use crate::error::{MeshError, MeshResult};
use crate::smooth::adjacency::Adjacency;
use crate::{DecimateOpts, DecimateTarget, FaceId, IndexedMesh, NormalWeighting, decimate};

/// How the move fades out around the selection (S07 Interfaces, MESH-15).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Falloff {
    /// Only the corners of the selected faces move.
    None,
    /// `w = 1 − d / radius`, straight-line distance (mm).
    Linear {
        /// Distance at which the weight reaches 0, mm.
        radius: f64,
    },
    /// `w = 1 − s²(3 − 2s)`, `s = d / radius`, straight-line distance (mm).
    Smooth {
        /// Distance at which the weight reaches 0, mm.
        radius: f64,
    },
    /// Smooth profile on the distance along the surface (edge paths, mm).
    Geodesic {
        /// Surface distance at which the weight reaches 0, mm.
        radius: f64,
    },
}

impl Falloff {
    /// The radius (`0` for [`Falloff::None`]).
    pub fn radius(self) -> f64 {
        match self {
            Falloff::None => 0.0,
            Falloff::Linear { radius }
            | Falloff::Smooth { radius }
            | Falloff::Geodesic { radius } => radius,
        }
    }

    /// The weight at distance `d` from the selection (`1` at 0, `0` at and beyond the radius).
    pub fn weight(self, d: f64) -> f64 {
        let r = self.radius();
        if d <= 0.0 {
            return 1.0;
        }
        if r <= 0.0 || d >= r {
            return 0.0;
        }
        let s = d / r;
        match self {
            Falloff::None => 0.0,
            Falloff::Linear { .. } => 1.0 - s,
            Falloff::Smooth { .. } | Falloff::Geodesic { .. } => 1.0 - s * s * (3.0 - 2.0 * s),
        }
    }

    fn check(self) -> MeshResult<()> {
        match self {
            Falloff::None => Ok(()),
            _ => {
                let r = self.radius();
                if r.is_finite() && r > 0.0 {
                    Ok(())
                } else {
                    Err(MeshError::InvalidOption {
                        name: "falloff.radius",
                        reason: format!("must be finite and > 0, got {r}"),
                    })
                }
            }
        }
    }
}

/// The vertices a soft transform moves and their weights in `(0, 1]`, ascending by vertex.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SoftWeights {
    vertices: Vec<u32>,
    weights: Vec<f64>,
}

impl SoftWeights {
    /// Affected vertices, ascending.
    pub fn vertices(&self) -> &[u32] {
        &self.vertices
    }

    /// Weight of each affected vertex (parallel to [`SoftWeights::vertices`]).
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// Number of affected vertices.
    pub fn len(&self) -> usize {
        self.vertices.len()
    }

    /// No vertex moves.
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty()
    }

    /// The weight of vertex `v` (0 if it does not move).
    pub fn weight_of(&self, v: u32) -> f64 {
        self.vertices
            .binary_search(&v)
            .map_or(0.0, |i| self.weights[i])
    }

    /// Writes the moved position of every affected vertex into `out` (indexed like `base`, the
    /// positions the weights were computed on); other entries are left alone.
    ///
    /// # Panics
    /// If `out` is shorter than the largest affected vertex index.
    pub fn apply(&self, base: &[Point3], t: &Transform, out: &mut [Point3]) {
        let moved = self.moved(base, t);
        for (&v, p) in self.vertices.iter().zip(moved) {
            out[v as usize] = p;
        }
    }

    /// The moved positions of the affected vertices, parallel to [`SoftWeights::vertices`].
    pub fn moved(&self, base: &[Point3], t: &Transform) -> Vec<Point3> {
        self.vertices
            .par_iter()
            .zip(self.weights.par_iter())
            .map(|(&v, &w)| blend(base[v as usize], t, w))
            .collect()
    }
}

#[inline]
fn blend(p: Point3, t: &Transform, w: f64) -> Point3 {
    if w >= 1.0 {
        t.transform_point3(p)
    } else {
        p + (t.transform_point3(p) - p) * w
    }
}

/// The area-weighted centroid of `faces` (the default pivot of a soft rotation); `None` if
/// the selection is empty or has no area.
pub fn soft_pivot(m: &IndexedMesh, faces: &[FaceId]) -> Option<Point3> {
    let mut sum = Vec3::ZERO;
    let mut area = 0.0;
    for &f in faces {
        if f.0 as usize >= m.tris.len() {
            continue;
        }
        let [a, b, c] = m.triangle(f);
        let w = (b - a).cross(c - a).length() * 0.5;
        sum += (a + b + c) * (w / 3.0);
        area += w;
    }
    (area > 0.0).then(|| sum / area)
}

fn check_faces(m: &IndexedMesh, faces: &[FaceId]) -> MeshResult<()> {
    match faces.iter().find(|f| f.0 as usize >= m.tris.len()) {
        Some(f) => Err(MeshError::InvalidOption {
            name: "faces",
            reason: format!("face {} out of range ({} faces)", f.0, m.tris.len()),
        }),
        None => Ok(()),
    }
}

/// The per-vertex weights of a soft transform of `faces` with `falloff` (see the module docs).
///
/// # Errors
/// [`MeshError::InvalidOption`] for a face out of range or a radius that is not finite and
/// positive; [`MeshError::Cancelled`].
pub fn soft_weights(
    m: &IndexedMesh,
    faces: &[FaceId],
    falloff: Falloff,
    ctx: &JobCtx,
) -> MeshResult<SoftWeights> {
    check_faces(m, faces)?;
    falloff.check()?;
    let nv = m.positions.len();
    let mut selected = vec![false; nv];
    for &f in faces {
        for v in m.tris[f.0 as usize] {
            selected[v as usize] = true;
        }
    }
    ctx.checkpoint()?;
    let dist: Vec<f64> = match falloff {
        Falloff::None => selected
            .iter()
            .map(|&s| if s { 0.0 } else { f64::INFINITY })
            .collect(),
        Falloff::Linear { radius } | Falloff::Smooth { radius } => {
            radial_distances(m, &selected, radius, ctx)?
        }
        Falloff::Geodesic { radius } => geodesic_distances(m, &selected, radius, ctx)?,
    };
    ctx.checkpoint()?;
    let mut vertices = Vec::new();
    let mut weights = Vec::new();
    for (v, &d) in dist.iter().enumerate() {
        let w = if selected[v] { 1.0 } else { falloff.weight(d) };
        if w > 0.0 {
            vertices.push(v as u32);
            weights.push(w);
        }
    }
    Ok(SoftWeights { vertices, weights })
}

/// A copy of `m` with `faces` moved by `t` and the surrounding vertices by a fraction of it
/// (S07 Interfaces). Topology, attributes and face groups are unchanged; vertex normals, when
/// present, are recomputed (angle weighted).
///
/// # Errors
/// As [`soft_weights`]; [`MeshError::InvalidOption`] if `t` mirrors or collapses space
/// (determinant ≤ 0).
pub fn soft_transform(
    m: &IndexedMesh,
    faces: &[FaceId],
    t: &Transform,
    falloff: Falloff,
    ctx: &JobCtx,
) -> MeshResult<IndexedMesh> {
    let det = t.matrix3.determinant();
    if !(det.is_finite() && det > 0.0) || !t.translation.is_finite() {
        return Err(MeshError::InvalidOption {
            name: "transform",
            reason: format!("must be finite and keep orientation (determinant {det})"),
        });
    }
    let w = soft_weights(m, faces, falloff, ctx)?;
    let mut out = m.clone();
    w.apply(&m.positions, t, &mut out.positions);
    if out.attrs.vertex_normals.is_some() && !w.is_empty() {
        out.attrs.vertex_normals = Some(out.vertex_normals(NormalWeighting::Angle));
    }
    Ok(out)
}

/// Sorted uniform grid over points (cell size `h`): cell keys ascending with the point ranges.
struct PointGrid {
    h: f64,
    origin: Point3,
    keys: Vec<(i64, i64, i64)>,
    ranges: Vec<(u32, u32)>,
    points: Vec<Point3>,
    /// Index of each (sorted) point in the input.
    ids: Vec<u32>,
}

impl PointGrid {
    fn new(points: Vec<Point3>, h: f64) -> PointGrid {
        let origin = points
            .iter()
            .fold(Point3::splat(f64::INFINITY), |a, p| a.min(*p));
        let key = |p: Point3| {
            let q = (p - origin) / h;
            (q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64)
        };
        let mut idx: Vec<(_, Point3, u32)> = points
            .into_iter()
            .enumerate()
            .map(|(i, p)| (key(p), p, i as u32))
            .collect();
        idx.par_sort_unstable_by(|a, b| a.0.cmp(&b.0));
        let mut keys = Vec::new();
        let mut ranges = Vec::new();
        let mut i = 0;
        while i < idx.len() {
            let mut j = i;
            while j < idx.len() && idx[j].0 == idx[i].0 {
                j += 1;
            }
            keys.push(idx[i].0);
            ranges.push((i as u32, j as u32));
            i = j;
        }
        PointGrid {
            h,
            origin,
            keys,
            ranges,
            points: idx.iter().map(|e| e.1).collect(),
            ids: idx.iter().map(|e| e.2).collect(),
        }
    }

    fn cell(&self, p: Point3) -> (i64, i64, i64) {
        let q = (p - self.origin) / self.h;
        (q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64)
    }

    /// Squared distance to the nearest point among cells within `ring` of `p`'s cell.
    fn nearest_sq(&self, p: Point3, ring: i64) -> (f64, Option<usize>) {
        let (cx, cy, cz) = self.cell(p);
        let mut best = (f64::INFINITY, None);
        for dx in -ring..=ring {
            for dy in -ring..=ring {
                for dz in -ring..=ring {
                    if let Ok(k) = self.keys.binary_search(&(cx + dx, cy + dy, cz + dz)) {
                        let (a, b) = self.ranges[k];
                        for i in a as usize..b as usize {
                            let d = self.points[i].distance_squared(p);
                            if d < best.0 {
                                best = (d, Some(i));
                            }
                        }
                    }
                }
            }
        }
        best
    }
}

/// Straight-line distance of every vertex to the nearest selected vertex, `INFINITY` beyond
/// `radius`.
fn radial_distances(
    m: &IndexedMesh,
    selected: &[bool],
    radius: f64,
    ctx: &JobCtx,
) -> MeshResult<Vec<f64>> {
    let pts: Vec<Point3> = m
        .positions
        .iter()
        .zip(selected)
        .filter(|(_, s)| **s)
        .map(|(p, _)| *p)
        .collect();
    if pts.is_empty() {
        return Ok(vec![f64::INFINITY; m.positions.len()]);
    }
    let bounds = Aabb3::from_points(pts.iter().copied());
    let lo = bounds.min - Vec3::splat(radius);
    let hi = bounds.max + Vec3::splat(radius);
    let grid = PointGrid::new(pts, radius);
    ctx.checkpoint()?;
    let r2 = radius * radius;
    let out = m
        .positions
        .par_iter()
        .zip(selected.par_iter())
        .map(|(&p, &s)| {
            if s {
                return 0.0;
            }
            if p.cmplt(lo).any() || p.cmpgt(hi).any() {
                return f64::INFINITY;
            }
            let (d2, _) = grid.nearest_sq(p, 1);
            if d2 < r2 { d2.sqrt() } else { f64::INFINITY }
        })
        .collect();
    Ok(out)
}

#[derive(Copy, Clone, PartialEq)]
struct Item(f64, u32);
impl Eq for Item {}
impl Ord for Item {
    fn cmp(&self, o: &Self) -> Ordering {
        // Min-heap on distance, then vertex (deterministic).
        o.0.total_cmp(&self.0).then(o.1.cmp(&self.1))
    }
}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// Shortest edge-path distance from the selection, `INFINITY` beyond `radius`.
fn geodesic_distances(
    m: &IndexedMesh,
    selected: &[bool],
    radius: f64,
    ctx: &JobCtx,
) -> MeshResult<Vec<f64>> {
    let adj = Adjacency::build(m);
    ctx.checkpoint()?;
    let mut dist = vec![f64::INFINITY; m.positions.len()];
    let mut heap = BinaryHeap::new();
    for (v, _) in selected.iter().enumerate().filter(|(_, s)| **s) {
        dist[v] = 0.0;
        heap.push(Item(0.0, v as u32));
    }
    let mut pops = 0u32;
    while let Some(Item(d, v)) = heap.pop() {
        if d > dist[v as usize] {
            continue;
        }
        pops = pops.wrapping_add(1);
        if pops.is_multiple_of(65_536) {
            ctx.checkpoint()?;
        }
        let p = m.positions[v as usize];
        for &u in adj.neighbors_of(v as usize) {
            let nd = d + p.distance(m.positions[u as usize]);
            if nd < radius && nd < dist[u as usize] {
                dist[u as usize] = nd;
                heap.push(Item(nd, u));
            }
        }
    }
    Ok(dist)
}

/// Face budget of the drag preview proxy ([`SoftPreview`]).
pub const SOFT_PREVIEW_FACES: usize = 150_000;

/// The drag preview of a soft transform: the faces it moves (decimated to at most a face
/// budget when there are more), their rest positions and per-vertex weights. Built once per
/// selection and falloff ([`SoftPreview::build`], a job); [`SoftPreview::update`] is the
/// per-frame step of a manipulator drag.
#[derive(Clone, Debug)]
pub struct SoftPreview {
    /// The affected region (or its decimated proxy) at rest, in the input's coordinates.
    pub mesh: IndexedMesh,
    /// Weight per vertex of `mesh` (`0` for the region's rim vertices that stay put).
    pub weights: Vec<f64>,
    /// Vertices with a weight > 0 (ascending): the only ones an update moves.
    moving: Vec<u32>,
    /// Region border edges (vertex pairs of `mesh`, edges used by one region face).
    pub outline: Vec<[u32; 2]>,
    /// The region was decimated (it had more faces than the budget).
    pub decimated: bool,
    /// Faces of the full region before decimation.
    pub region_faces: usize,
}

impl SoftPreview {
    /// The preview of moving `faces` of `m` with `falloff`, with at most `max_faces` faces.
    ///
    /// # Errors
    /// As [`soft_weights`]; decimation errors; [`MeshError::Cancelled`].
    pub fn build(
        m: &IndexedMesh,
        faces: &[FaceId],
        falloff: Falloff,
        max_faces: usize,
        ctx: &JobCtx,
    ) -> MeshResult<SoftPreview> {
        let w = soft_weights(m, faces, falloff, ctx)?;
        Self::from_weights(m, &w, max_faces, ctx)
    }

    /// As [`SoftPreview::build`] with weights computed already.
    ///
    /// # Errors
    /// Decimation errors; [`MeshError::Cancelled`].
    pub fn from_weights(
        m: &IndexedMesh,
        w: &SoftWeights,
        max_faces: usize,
        ctx: &JobCtx,
    ) -> MeshResult<SoftPreview> {
        let nv = m.positions.len();
        let mut full = vec![0.0f64; nv];
        for (&v, &x) in w.vertices().iter().zip(w.weights()) {
            full[v as usize] = x;
        }
        let tris: Vec<[u32; 3]> = m
            .tris
            .par_iter()
            .filter(|t| t.iter().any(|&v| full[v as usize] > 0.0))
            .copied()
            .collect();
        ctx.checkpoint()?;
        let region_faces = tris.len();
        let mut map = vec![u32::MAX; nv];
        let mut positions = Vec::new();
        let mut weights = Vec::new();
        let tris: Vec<[u32; 3]> = tris
            .into_iter()
            .map(|t| {
                t.map(|v| {
                    let slot = &mut map[v as usize];
                    if *slot == u32::MAX {
                        *slot = positions.len() as u32;
                        positions.push(m.positions[v as usize]);
                        weights.push(full[v as usize]);
                    }
                    *slot
                })
            })
            .collect();
        let mut mesh = IndexedMesh::new(positions, tris)?;
        let decimated = region_faces > max_faces && max_faces > 0;
        if decimated {
            let rest = mesh.positions.clone();
            let rest_w = std::mem::take(&mut weights);
            let opts = DecimateOpts {
                target: DecimateTarget::FaceCount(max_faces),
                preserve_group_borders: false,
                preserve_attributes: false,
                feature_angle: None,
                ..DecimateOpts::default()
            };
            let (d, _) = decimate(&mesh, &opts, ctx)?;
            mesh = d;
            // Weights move to the proxy by nearest original vertex.
            let grid = PointGrid::new(rest, (bbox_diag(&mesh.positions) / 256.0).max(1e-9));
            ctx.checkpoint()?;
            weights = mesh
                .positions
                .par_iter()
                .map(|&p| {
                    let mut ring = 1;
                    loop {
                        if let (_, Some(i)) = grid.nearest_sq(p, ring) {
                            return rest_w[grid.ids[i] as usize];
                        }
                        if ring > 64 {
                            return 0.0;
                        }
                        ring *= 2;
                    }
                })
                .collect();
        }
        let moving = (0..weights.len() as u32)
            .filter(|&v| weights[v as usize] > 0.0)
            .collect();
        let outline = border_edges(&mesh);
        Ok(SoftPreview {
            mesh,
            weights,
            moving,
            outline,
            decimated,
            region_faces,
        })
    }

    /// Number of vertices an update moves.
    pub fn moving_count(&self) -> usize {
        self.moving.len()
    }

    /// The region's vertex positions under `t` (one manipulator update), written into `out`
    /// (resized to the region's vertex count; unmoved vertices keep their rest position).
    pub fn update(&self, t: &Transform, out: &mut Vec<Point3>) {
        let rest = &self.mesh.positions;
        if out.len() != rest.len() {
            out.clear();
            out.extend_from_slice(rest);
        }
        let moved: Vec<Point3> = self
            .moving
            .par_iter()
            .map(|&v| blend(rest[v as usize], t, self.weights[v as usize]))
            .collect();
        for (&v, p) in self.moving.iter().zip(moved) {
            out[v as usize] = p;
        }
    }
}

fn bbox_diag(p: &[Point3]) -> f64 {
    let b = Aabb3::from_points(p.iter().copied());
    if b.is_empty() { 0.0 } else { b.diagonal() }
}

/// Edges used by exactly one face of `m` (each once, as its directed face edge).
fn border_edges(m: &IndexedMesh) -> Vec<[u32; 2]> {
    let mut e: Vec<([u32; 2], [u32; 2])> = m
        .tris
        .iter()
        .flat_map(|t| {
            [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| ([a.min(b), a.max(b)], [a, b]))
        })
        .collect();
    e.par_sort_unstable_by(|a, b| a.0.cmp(&b.0));
    let mut out = Vec::new();
    let mut i = 0;
    while i < e.len() {
        let mut j = i;
        while j < e.len() && e[j].0 == e[i].0 {
            j += 1;
        }
        if j - i == 1 {
            out.push(e[i].1);
        }
        i = j;
    }
    out
}
