//! Stochastic (Voronoi foam) lattices (IMP-14, design note §7.5).
//!
//! [`BeamGraph::stochastic`] builds an open-cell foam: seeds on a jittered grid
//! ([`jittered_seeds`], deterministic for a seed), their 3D Delaunay triangulation
//! ([`Delaunay`], Bowyer–Watson with Shewchuk's exact `orient3d` / `insphere` predicates from
//! the `robust` crate) and the Voronoi edges, the duals of the Delaunay faces joining the
//! circumcentres of adjacent tetrahedra, as beams, clipped to the region like
//! [`BeamGraph::from_periodic`].
//!
//! # Cell size
//! `mean_cell` is the **mean strut (beam) length** of the foam. Voronoi edges are much shorter
//! than the cells are wide (a Poisson–Voronoi foam's mean edge is 0.43 × the cube root of the
//! cell volume), so the seed spacing is [`SPACING_PER_MEAN_CELL`] × `mean_cell` (measured on
//! the jittered grid, see the S08 refinement log); a foam cell is about that wide.
//!
//! # Determinism
//! Seeds come from a hash of `(seed, cell index)` on a grid anchored at the world origin, so the
//! same seed gives the same seeds wherever the bounds overlap (an edited body keeps its foam
//! where it did not change). The triangulation inserts the points sequentially in Morton order;
//! beam and node order follow the tetrahedron order. The result is bit-identical for equal
//! inputs, whatever the thread count.

use std::collections::{HashMap, HashSet};

use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;
use rayon::prelude::*;
use robust::Coord3D;

use super::BeamGraph;
use super::periodic::{MAX_BEAMS, MIN_BEAM_LENGTH, clip_to_region};
use crate::{ImplicitError, ImplicitResult};

/// Seed jitter as a fraction of the seed spacing: each seed is uniform in a cube of
/// `JITTER × spacing` centred in its grid cell (so two seeds are at least
/// `(1 − JITTER) × spacing` apart, and every Delaunay neighbourhood is bounded).
pub const JITTER: f64 = 0.8;

/// Seed spacing over the mean strut length (measured on [`JITTER`]-jittered grids; see
/// `measure_stochastic_edge_ratio` in `tests/stochastic.rs`).
pub const SPACING_PER_MEAN_CELL: f64 = 2.33;

/// Seeds are placed this many seed spacings beyond the bounds, so every Voronoi vertex inside
/// the bounds is the circumcentre of a tetrahedron of real seeds.
pub const SEED_MARGIN: f64 = 2.0;

/// Most seeds a foam may use (memory: about 0.5 kB per seed in the triangulation).
pub const MAX_SEEDS: usize = 4_000_000;

/// "No tetrahedron" in [`Delaunay::neighbors`] (a hull face).
pub const NO_TET: u32 = u32::MAX;

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

/// The seed spacing of a foam with mean strut length `mean_cell`.
pub fn seed_spacing(mean_cell: f64) -> f64 {
    mean_cell * SPACING_PER_MEAN_CELL
}

/// SplitMix64 finaliser.
fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Uniform in `[0, 1)` from 53 bits.
fn unit(h: u64) -> f64 {
    (h >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
}

/// The grid cells (index ranges, inclusive) of spacing `spacing` whose closure meets `b`.
#[allow(
    clippy::cast_possible_truncation,
    reason = "finite bounds over a positive spacing, checked against MAX_SEEDS first"
)]
fn cell_range(b: &Aabb3, spacing: f64) -> ImplicitResult<[[i64; 2]; 3]> {
    let lo = (b.min / spacing).floor();
    let hi = (b.max / spacing).floor();
    let n = (hi - lo + Vec3::ONE).to_array();
    let total = n.iter().product::<f64>();
    if !total.is_finite() || total > MAX_SEEDS as f64 {
        return Err(invalid(
            "mean_cell",
            format!("more than {MAX_SEEDS} seeds ({total:.0}); use a larger cell"),
        ));
    }
    Ok([
        [lo.x as i64, hi.x as i64],
        [lo.y as i64, hi.y as i64],
        [lo.z as i64, hi.z as i64],
    ])
}

/// One seed per grid cell of `spacing` (anchored at the world origin) whose closure meets
/// `bounds`: the cell centre moved by up to `±JITTER/2 × spacing` per axis, from a hash of
/// `seed` and the cell index (deterministic; independent of `bounds`). Order: x fastest, then
/// y, then z.
///
/// # Errors
/// [`ImplicitError::InvalidValue`] for a spacing that is not finite and > 0, empty or infinite
/// bounds, or more than [`MAX_SEEDS`] seeds.
pub fn jittered_seeds(bounds: &Aabb3, spacing: f64, seed: u64) -> ImplicitResult<Vec<Point3>> {
    if !(spacing.is_finite() && spacing > 0.0) {
        return Err(invalid("mean_cell", "must be a finite length > 0"));
    }
    if bounds.is_empty() || !(bounds.min.is_finite() && bounds.max.is_finite()) {
        return Err(invalid("bounds", "must be finite and not empty"));
    }
    let [rx, ry, rz] = cell_range(bounds, spacing)?;
    let h0 = mix(seed ^ 0x1A77_1CE5_EED5_F0A1);
    let mut out = Vec::new();
    for k in rz[0]..=rz[1] {
        let hk = mix(h0 ^ k as u64);
        for j in ry[0]..=ry[1] {
            let hj = mix(hk ^ (j as u64).rotate_left(21));
            for i in rx[0]..=rx[1] {
                let h = mix(hj ^ (i as u64).rotate_left(42));
                let u = [unit(mix(h ^ 1)), unit(mix(h ^ 2)), unit(mix(h ^ 3))];
                let c = [i, j, k].map(|v| v as f64 + 0.5);
                out.push(Point3::new(
                    (c[0] + JITTER * (u[0] - 0.5)) * spacing,
                    (c[1] + JITTER * (u[1] - 0.5)) * spacing,
                    (c[2] + JITTER * (u[2] - 0.5)) * spacing,
                ));
            }
        }
    }
    Ok(out)
}

/// A 3D Delaunay triangulation (Bowyer–Watson, exact predicates): every tetrahedron of
/// [`tets`](Self::tets) has a circumsphere with no point of [`points`](Self::points) strictly
/// inside.
///
/// The points are inserted into a large enclosing tetrahedron that is removed at the end, so
/// very flat tetrahedra at the convex hull may be missing (the foam places seeds
/// [`SEED_MARGIN`] spacings beyond the region, where this does not matter). Duplicate points
/// are skipped (they are not a vertex of any tetrahedron).
#[derive(Clone, Debug)]
pub struct Delaunay {
    /// The input points.
    pub points: Vec<Point3>,
    /// Tetrahedra as point indices, positively oriented (`robust::orient3d(a, b, c, d) > 0`).
    pub tets: Vec<[u32; 4]>,
    /// `neighbors[t][i]`: the tetrahedron across the face opposite `tets[t][i]`, or [`NO_TET`]
    /// at the hull.
    pub neighbors: Vec<[u32; 4]>,
}

fn coord(p: Point3) -> Coord3D<f64> {
    Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}

/// The Bowyer–Watson state: the points (input, then the 4 enclosing vertices), tetrahedra and
/// scratch buffers.
struct Builder {
    pts: Vec<Point3>,
    v: Vec<[u32; 4]>,
    n: Vec<[u32; 4]>,
    dead: Vec<bool>,
    free: Vec<u32>,
    /// `2 × epoch` in the cavity, `2 × epoch + 1` tested and outside (this insertion).
    stamp: Vec<u64>,
    epoch: u64,
    last: u32,
    stack: Vec<u32>,
    cavity: Vec<u32>,
    /// (vertices with the new point at `i`, `i`, outside neighbour, its face index).
    boundary: Vec<([u32; 4], usize, u32, usize)>,
    edges: HashMap<(u32, u32), (u32, usize)>,
}

enum Located {
    In(u32),
    Duplicate,
}

impl Builder {
    fn orient(&self, q: [u32; 4]) -> f64 {
        let c = |i: u32| coord(self.pts[i as usize]);
        robust::orient3d(c(q[0]), c(q[1]), c(q[2]), c(q[3]))
    }

    /// `> 0` when `p` is strictly inside the circumsphere of tetrahedron `t`.
    fn insphere(&self, t: u32, p: u32) -> f64 {
        let q = self.v[t as usize];
        let c = |i: u32| coord(self.pts[i as usize]);
        robust::insphere(c(q[0]), c(q[1]), c(q[2]), c(q[3]), c(p))
    }

    fn new(points: Vec<Point3>) -> Builder {
        let mut pts = points;
        let b = Aabb3::from_points(pts.iter().copied());
        let (centre, r) = if b.is_empty() {
            (Point3::ZERO, 1.0)
        } else {
            (b.center(), 0.5 * b.diagonal() + 1.0)
        };
        // A regular tetrahedron whose insphere (radius 64·√3·r) holds every point; any large
        // factor works with exact predicates (far vertices only remove very flat hull
        // tetrahedra).
        let s = 3.0 * 64.0 * r;
        let n0 = pts.len() as u32;
        for d in [
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(1.0, -1.0, -1.0),
            Vec3::new(-1.0, 1.0, -1.0),
            Vec3::new(-1.0, -1.0, 1.0),
        ] {
            pts.push(centre + d * s);
        }
        let mut t = [n0, n0 + 1, n0 + 2, n0 + 3];
        let mut bld = Builder {
            pts,
            v: Vec::new(),
            n: Vec::new(),
            dead: Vec::new(),
            free: Vec::new(),
            stamp: Vec::new(),
            epoch: 0,
            last: 0,
            stack: Vec::new(),
            cavity: Vec::new(),
            boundary: Vec::new(),
            edges: HashMap::new(),
        };
        if bld.orient(t) < 0.0 {
            t.swap(0, 1);
        }
        bld.v.push(t);
        bld.n.push([NO_TET; 4]);
        bld.dead.push(false);
        bld.stamp.push(0);
        bld
    }

    fn alloc(&mut self) -> u32 {
        if let Some(t) = self.free.pop() {
            self.dead[t as usize] = false;
            t
        } else {
            self.v.push([0; 4]);
            self.n.push([NO_TET; 4]);
            self.dead.push(false);
            self.stamp.push(0);
            self.v.len() as u32 - 1
        }
    }

    /// The tetrahedron containing point `p` (closed), by a visibility walk from the last
    /// created one; a linear scan if the walk gets too long.
    fn locate(&self, p: u32) -> Located {
        let mut t = self.last;
        let mut rot = 0usize;
        let limit = 64 + 4 * self.v.len();
        let mut steps = 0usize;
        'walk: loop {
            steps += 1;
            if steps > limit {
                return self.locate_scan(p);
            }
            let v = self.v[t as usize];
            for k in 0..4 {
                let i = (k + rot) & 3;
                let mut q = v;
                q[i] = p;
                if self.orient(q) < 0.0 {
                    let nb = self.n[t as usize][i];
                    if nb == NO_TET {
                        return self.locate_scan(p);
                    }
                    t = nb;
                    rot = (rot + 1) & 3;
                    continue 'walk;
                }
            }
            return self.found(t, p);
        }
    }

    fn found(&self, t: u32, p: u32) -> Located {
        let pp = self.pts[p as usize];
        if self.v[t as usize]
            .iter()
            .any(|&q| self.pts[q as usize] == pp)
        {
            Located::Duplicate
        } else {
            Located::In(t)
        }
    }

    fn locate_scan(&self, p: u32) -> Located {
        for t in 0..self.v.len() as u32 {
            if self.dead[t as usize] {
                continue;
            }
            let v = self.v[t as usize];
            let inside = (0..4).all(|i| {
                let mut q = v;
                q[i] = p;
                self.orient(q) >= 0.0
            });
            if inside {
                return self.found(t, p);
            }
        }
        // Unreachable for points inside the enclosing tetrahedron; skip the point otherwise.
        Located::Duplicate
    }

    /// Inserts point `p`: the cavity of tetrahedra whose circumsphere strictly contains `p`
    /// (connected, star-shaped from `p` with exact predicates) is replaced by the cone from `p`
    /// over its boundary.
    fn insert(&mut self, p: u32) {
        let t0 = match self.locate(p) {
            Located::In(t) => t,
            Located::Duplicate => return,
        };
        self.epoch += 1;
        let (in_c, out_c) = (2 * self.epoch, 2 * self.epoch + 1);
        self.stack.clear();
        self.cavity.clear();
        self.boundary.clear();
        self.stack.push(t0);
        self.stamp[t0 as usize] = in_c;
        while let Some(c) = self.stack.pop() {
            self.cavity.push(c);
            for i in 0..4 {
                let nb = self.n[c as usize][i];
                let inside = if nb == NO_TET {
                    false
                } else {
                    let s = self.stamp[nb as usize];
                    if s == in_c {
                        continue;
                    }
                    if s == out_c {
                        false
                    } else if self.insphere(nb, p) > 0.0 {
                        self.stamp[nb as usize] = in_c;
                        self.stack.push(nb);
                        true
                    } else {
                        self.stamp[nb as usize] = out_c;
                        false
                    }
                };
                if !inside {
                    let j = if nb == NO_TET {
                        0
                    } else {
                        self.n[nb as usize]
                            .iter()
                            .position(|&x| x == c)
                            .unwrap_or(0)
                    };
                    let mut verts = self.v[c as usize];
                    verts[i] = p;
                    self.boundary.push((verts, i, nb, j));
                }
            }
        }
        for &c in &self.cavity {
            self.dead[c as usize] = true;
            self.free.push(c);
        }
        self.edges.clear();
        let boundary = std::mem::take(&mut self.boundary);
        for &(verts, i, nb, j) in &boundary {
            let id = self.alloc();
            self.v[id as usize] = verts;
            self.n[id as usize] = [NO_TET; 4];
            self.n[id as usize][i] = nb;
            if nb != NO_TET {
                self.n[nb as usize][j] = id;
            }
            // The faces through `p`: opposite each other vertex k, keyed by the remaining two.
            for k in 0..4 {
                if k == i {
                    continue;
                }
                let mut rest = (0..4).filter(|&m| m != i && m != k).map(|m| verts[m]);
                let (a, b) = match (rest.next(), rest.next()) {
                    (Some(a), Some(b)) => (a.min(b), a.max(b)),
                    _ => continue,
                };
                if let Some((t2, k2)) = self.edges.remove(&(a, b)) {
                    self.n[id as usize][k] = t2;
                    self.n[t2 as usize][k2] = id;
                } else {
                    self.edges.insert((a, b), (id, k));
                }
            }
            self.last = id;
        }
        self.boundary = boundary;
    }
}

/// Morton key of `p` in the box `b` (10 bits per axis).
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "clamped to 0 ..= 1023"
)]
fn morton(p: Point3, b: &Aabb3) -> u32 {
    let s = b.size().max(Vec3::splat(1e-300));
    let q = ((p - b.min) / s * 1023.0).clamp(Vec3::ZERO, Vec3::splat(1023.0));
    let spread = |v: u32| {
        let mut x = v & 0x3ff;
        x = (x | (x << 16)) & 0x0300_00ff;
        x = (x | (x << 8)) & 0x0300_f00f;
        x = (x | (x << 4)) & 0x030c_30c3;
        (x | (x << 2)) & 0x0924_9249
    };
    spread(q.x as u32) | (spread(q.y as u32) << 1) | (spread(q.z as u32) << 2)
}

impl Delaunay {
    /// Triangulates `points` (inserted sequentially in Morton order; deterministic). Progress
    /// 0 → 1 and cancellation through `ctx`.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a non-finite point or more than [`MAX_SEEDS`]
    /// points; [`ImplicitError::Cancelled`].
    pub fn new(points: Vec<Point3>, ctx: &JobCtx) -> ImplicitResult<Delaunay> {
        if points.len() > MAX_SEEDS {
            return Err(invalid(
                "points",
                format!("more than {MAX_SEEDS} points ({})", points.len()),
            ));
        }
        if points.iter().any(|p| !p.is_finite()) {
            return Err(invalid("points", "every point must be finite"));
        }
        let n = points.len();
        let b = Aabb3::from_points(points.iter().copied());
        let mut order: Vec<u32> = (0..n as u32).collect();
        order.sort_by_key(|&i| morton(points[i as usize], &b));
        let mut bld = Builder::new(points);
        ctx.checkpoint()?;
        for (k, &p) in order.iter().enumerate() {
            if k % 1024 == 1023 {
                ctx.checkpoint()?;
                ctx.progress(0.95 * k as f32 / n as f32);
            }
            bld.insert(p);
        }
        ctx.checkpoint()?;
        // Keep the tetrahedra of input points only, renumbered in slot order.
        let real = |t: usize| !bld.dead[t] && bld.v[t].iter().all(|&q| (q as usize) < n);
        let mut id = vec![NO_TET; bld.v.len()];
        let mut tets = Vec::new();
        for (t, slot) in id.iter_mut().enumerate() {
            if real(t) {
                *slot = tets.len() as u32;
                tets.push(bld.v[t]);
            }
        }
        let mut neighbors = Vec::with_capacity(tets.len());
        for (t, &own) in id.iter().enumerate() {
            if own != NO_TET {
                neighbors.push(bld.n[t].map(|nb| {
                    if nb == NO_TET {
                        NO_TET
                    } else {
                        id[nb as usize]
                    }
                }));
            }
        }
        bld.pts.truncate(n);
        ctx.progress(1.0);
        Ok(Delaunay {
            points: bld.pts,
            tets,
            neighbors,
        })
    }

    /// The circumcentre of tetrahedron `t` (f64; a Voronoi vertex).
    pub fn circumcenter(&self, t: usize) -> Point3 {
        let [a, b, c, d] = self.tets[t].map(|i| self.points[i as usize]);
        let (ba, ca, da) = (b - a, c - a, d - a);
        let (cxd, dxb, bxc) = (ca.cross(da), da.cross(ba), ba.cross(ca));
        let den = 2.0 * ba.dot(cxd);
        a + (cxd * ba.length_squared() + dxb * ca.length_squared() + bxc * da.length_squared())
            / den
    }

    /// The Voronoi edges: pairs of adjacent tetrahedra `(t, u)` with `t < u`, in tetrahedron
    /// then face order (each dual to their shared Delaunay face).
    pub fn voronoi_edges(&self) -> Vec<[u32; 2]> {
        let mut out = Vec::with_capacity(2 * self.tets.len());
        for (t, nb) in self.neighbors.iter().enumerate() {
            for &u in nb {
                if u != NO_TET && (t as u32) < u {
                    out.push([t as u32, u]);
                }
            }
        }
        out
    }
}

/// Union-find root with path halving.
fn root(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        let g = parent[parent[i as usize] as usize];
        parent[i as usize] = g;
        i = g;
    }
    i
}

impl BeamGraph {
    /// A Voronoi foam (IMP-14) inside `region` (`d ≤ 0`): seeds on a jittered grid around
    /// `bounds` ([`jittered_seeds`] at [`seed_spacing`]`(mean_cell)`, [`SEED_MARGIN`] spacings
    /// beyond), their Delaunay triangulation, and the Voronoi edges that may touch `bounds` as
    /// beams of radius `radius`, clipped to `region` like [`BeamGraph::from_periodic`]
    /// (crossing beams cut at the boundary within [`CLIP_TOLERANCE`](super::CLIP_TOLERANCE),
    /// beams with both ends outside dropped). Voronoi vertices closer than
    /// [`MIN_BEAM_LENGTH`] are merged first. `mean_cell` is the mean strut length; the result
    /// is deterministic for a `seed` (bit-identical across runs and thread counts).
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for `mean_cell` or `radius` not finite and > 0, empty or
    /// infinite bounds, more than [`MAX_SEEDS`] seeds or [`MAX_BEAMS`] beams;
    /// [`ImplicitError::Cancelled`].
    pub fn stochastic(
        region: &dyn ScalarField,
        bounds: Aabb3,
        mean_cell: f64,
        radius: f64,
        seed: u64,
        ctx: &JobCtx,
    ) -> ImplicitResult<BeamGraph> {
        if !(mean_cell.is_finite() && mean_cell > 0.0) {
            return Err(invalid("mean_cell", "must be a finite length > 0"));
        }
        if !(radius.is_finite() && radius > 0.0) {
            return Err(invalid("thickness", "the strut diameter must be > 0"));
        }
        if bounds.is_empty() || !(bounds.min.is_finite() && bounds.max.is_finite()) {
            return Err(invalid("bounds", "must be finite and not empty"));
        }
        let spacing = seed_spacing(mean_cell);
        let seeds = jittered_seeds(&bounds.expanded(SEED_MARGIN * spacing), spacing, seed)?;
        ctx.checkpoint()?;
        ctx.progress(0.02);
        let dt = Delaunay::new(seeds, &ctx.sub(0.02, 0.6))?;

        // Voronoi vertices and the edges whose box meets the bounds.
        let cc: Vec<Point3> = (0..dt.tets.len())
            .into_par_iter()
            .map(|t| dt.circumcenter(t))
            .collect();
        ctx.checkpoint()?;
        let near = |a: Point3, b: Point3| {
            let lo = a.min(b);
            let hi = a.max(b);
            lo.x <= bounds.max.x
                && lo.y <= bounds.max.y
                && lo.z <= bounds.max.z
                && hi.x >= bounds.min.x
                && hi.y >= bounds.min.y
                && hi.z >= bounds.min.z
        };
        let edges: Vec<[u32; 2]> = dt
            .voronoi_edges()
            .into_iter()
            .filter(|&[a, b]| {
                let (pa, pb) = (cc[a as usize], cc[b as usize]);
                pa.is_finite() && pb.is_finite() && near(pa, pb)
            })
            .collect();
        if edges.len() > MAX_BEAMS {
            return Err(invalid(
                "mean_cell",
                format!(
                    "more than {MAX_BEAMS} beams ({}); use a larger cell",
                    edges.len()
                ),
            ));
        }
        // Merge Voronoi vertices joined by edges shorter than MIN_BEAM_LENGTH (cospherical
        // seeds give several tetrahedra with one circumcentre).
        let mut parent: Vec<u32> = (0..cc.len() as u32).collect();
        for &[a, b] in &edges {
            if (cc[a as usize] - cc[b as usize]).length() < MIN_BEAM_LENGTH {
                let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
                if ra != rb {
                    parent[ra.max(rb) as usize] = ra.min(rb);
                }
            }
        }
        let mut node_id = vec![u32::MAX; cc.len()];
        let mut positions: Vec<Point3> = Vec::new();
        let mut seen: HashSet<(u32, u32)> = HashSet::new();
        let mut beams: Vec<(u32, u32)> = Vec::with_capacity(edges.len());
        for &[a, b] in &edges {
            let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
            if ra == rb {
                continue;
            }
            let mut id = |r: u32| -> u32 {
                let slot = &mut node_id[r as usize];
                if *slot == u32::MAX {
                    positions.push(cc[r as usize]);
                    *slot = positions.len() as u32 - 1;
                }
                *slot
            };
            let (ia, ib) = (id(ra), id(rb));
            let e = (ia.min(ib), ia.max(ib));
            if seen.insert(e) {
                beams.push(e);
            }
        }
        drop(seen);
        ctx.checkpoint()?;
        ctx.progress(0.7);
        clip_to_region(&positions, &beams, radius, region, &ctx.sub(0.7, 1.0))
    }
}
