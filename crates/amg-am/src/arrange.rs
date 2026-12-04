//! Arrange (S16 AM-05, design note `am-build-prep.md` §4.1): 2D packing of plate items by their
//! convex footprints.
//!
//! 1. **Footprints.** An item's footprint is the convex hull of its projected vertices at its
//!    current placement ([`ArrangeItem::from_mesh`]). Arrange only turns items about the build
//!    axis (yaw), so the build orientation chosen by Auto-Orient (AM-04) is kept. For the
//!    packing, hulls with more than [`MAX_HULL_VERTICES`] vertices are replaced by an enclosing
//!    polygon with that many vertices (greedy removal of the edge whose removal adds the least
//!    area); the exact hull still gives the final position.
//! 2. **Spacing.** The moving item's polygon is grown by the regular [`SPACING_SEGMENTS`]-gon
//!    circumscribed about a disc of radius `spacing` (a Minkowski sum), so every pair of items
//!    ends up at least `spacing` apart. Keep-out areas are grown by `margin` and are not
//!    entered; the bed edges are kept `margin` away.
//! 3. **No-fit polygons.** For convex polygons the no-fit polygon of an obstacle `P` and the
//!    moving item `B` is the Minkowski sum `P ⊕ (−B)` (Burke et al. 2007; no polygon library
//!    needed). The inner-fit polygon of the bed is the intersection of the bed's edge
//!    half-planes shifted by the item's support. A non-convex bed uses its convex hull for the
//!    inner-fit polygon plus an exact containment test of each chosen position.
//! 4. **Bottom-left fill.** Candidate positions are the inner-fit polygon's vertices, the
//!    no-fit polygons' vertices, their crossings with the inner-fit polygon and with each other.
//!    The lowest feasible candidate wins, then the leftmost (ties within 1e-6 mm). Every yaw in
//!    steps of `rotation_step` is tried (in parallel); the yaw whose placed footprint ends
//!    lowest (top edge), then leftmost (right edge) wins, ties going to the smaller yaw.
//! 5. **Plates.** Items go to the first plate they fit on (first fit). With `overflow`, an item
//!    that fits no plate opens a new one; an item that does not fit even an empty plate is
//!    reported as unplaced. Plate 0 is the target plate and holds the fixed obstacles.
//! 6. **Order.** Largest hull area first, ties by key ([`ArrangeOrder::AreaDescending`]), so the
//!    result does not depend on the input order; nor does it depend on the thread count (the
//!    yaws are evaluated in parallel and reduced in order).
//! 7. **Alignment.** With [`Align::Centre`] the items of each plate move together so that their
//!    bounding box is centred on the bed (skipped on a plate with fixed obstacles, and when the
//!    shift would leave the bed or touch a keep-out area).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::f64::consts::{PI, TAU};

use amg_core::glam::{DQuat, DVec2};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::AmError;
use crate::machine::{BedShape, BuildVolume, Machine};
use crate::place::{
    FIT_TOLERANCE, Placement, effective_transform, footprint_hull, hulls_overlap, monotone_chain,
    outside_bed, signed_area,
};

/// Default yaw step, rad (15°).
pub const DEFAULT_ROTATION_STEP: f64 = PI / 12.0;
/// Vertices of the packing polygon of an item (larger hulls are enclosed by one this size).
pub const MAX_HULL_VERTICES: usize = 24;
/// Sides of the polygon circumscribed about the spacing disc.
pub const SPACING_SEGMENTS: usize = 16;
/// Default spacing between items on FFF machines, mm.
pub const DEFAULT_SPACING_FFF: f64 = 6.0;
/// Default spacing between items on resin machines, mm.
pub const DEFAULT_SPACING_RESIN: f64 = 3.0;
/// Most yaws tried per item.
pub const MAX_YAWS: usize = 360;
/// Containment tolerance of candidate positions, mm.
const EPS: f64 = 1e-9;
/// Positions closer than this count as level when choosing bottom-left, mm.
const TIE: f64 = 1e-6;

// --------------------------------------------------------------------------------- options

/// Where the packed items of a plate end up.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Align {
    /// The items' bounding box is centred on the bed (like slicers do).
    #[default]
    Centre,
    /// Packed into the front-left corner (bottom-left fill as is).
    FrontLeft,
}

/// The order in which items are placed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ArrangeOrder {
    /// Largest footprint first, ties by key (deterministic for any input order).
    #[default]
    AreaDescending,
    /// The input order (reference runs over random orders).
    Given,
}

/// Arrange options.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeOpts {
    /// Minimum distance between items, mm.
    pub spacing: f64,
    /// Minimum distance from the bed edges and keep-out areas, mm.
    pub margin: f64,
    /// Yaw step in rad (`None`: items keep their yaw).
    pub rotation_step: Option<f64>,
    /// Items that do not fit go to new plates (else they are reported as unplaced).
    pub overflow: bool,
    /// Where the packed items end up on each plate.
    pub align: Align,
    /// Placement order.
    pub order: ArrangeOrder,
}

impl Default for ArrangeOpts {
    fn default() -> Self {
        ArrangeOpts {
            spacing: DEFAULT_SPACING_FFF,
            margin: 0.0,
            rotation_step: Some(DEFAULT_ROTATION_STEP),
            overflow: true,
            align: Align::Centre,
            order: ArrangeOrder::AreaDescending,
        }
    }
}

impl ArrangeOpts {
    /// Defaults for `m`: 6 mm spacing on FFF machines, 3 mm on resin machines.
    pub fn for_machine(m: &Machine) -> Self {
        ArrangeOpts {
            spacing: if m.technology.is_resin() {
                DEFAULT_SPACING_RESIN
            } else {
                DEFAULT_SPACING_FFF
            },
            ..ArrangeOpts::default()
        }
    }

    /// The yaws tried, rad: `k·step` below a full turn (at most [`MAX_YAWS`]), or `[0]`.
    pub fn yaws(&self) -> Vec<f64> {
        match self.rotation_step {
            Some(step) if step.is_finite() && step > 1e-6 => {
                let turns = TAU / step;
                let n = if (turns - turns.round()).abs() < 1e-6 {
                    turns.round()
                } else {
                    turns.ceil()
                };
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "n is in [1, 6.3e6] and clamped"
                )]
                let n = (n as usize).clamp(1, MAX_YAWS);
                #[allow(clippy::cast_precision_loss, reason = "k < 360")]
                (0..n).map(|k| k as f64 * step).collect()
            }
            _ => vec![0.0],
        }
    }
}

// ------------------------------------------------------------------------------ in and out

/// One item to arrange.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeItem {
    /// The caller's key (for example the plate item id), reported back in [`Placed::key`].
    pub key: u64,
    /// The footprint at the current placement: the convex hull (CCW) of the projected vertices,
    /// plate frame ([`footprint_hull`]).
    pub hull: Vec<DVec2>,
}

impl ArrangeItem {
    /// The item of mesh `m` at placement `p`: its footprint hull at the effective transform
    /// (one pass over the vertices).
    pub fn from_mesh(key: u64, m: &IndexedMesh, p: &Placement) -> ArrangeItem {
        ArrangeItem {
            key,
            hull: footprint_hull(m, &effective_transform(m, p)),
        }
    }
}

/// Where an item went.
#[derive(Clone, Debug, PartialEq)]
pub struct Placed {
    /// The item's key.
    pub key: u64,
    /// Plate index: 0 = the target plate, 1.. = new plates in order.
    pub plate: usize,
    /// Turn about the build axis, rad, applied on top of the item's rotation.
    pub yaw: f64,
    /// The footprint moved: `rot(yaw)·hull + translation` (rotation about the plate origin).
    pub translation: DVec2,
    /// Centre of the placed footprint's bounding box: the new [`Placement::xy`].
    pub centre: DVec2,
    /// The placed footprint (CCW, plate frame).
    pub hull: Vec<DVec2>,
}

impl Placed {
    /// The item's new placement: `base` turned by `yaw` about the build axis and moved to
    /// `centre`; the vertical mode (on plate, elevation) is kept.
    pub fn placement(&self, base: &Placement) -> Placement {
        Placement {
            rotation: (DQuat::from_rotation_z(self.yaw) * base.rotation).normalize(),
            xy: self.centre,
            z: base.z,
        }
    }
}

/// The result of [`arrange`].
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeResult {
    /// The placed items, in placement order.
    pub placed: Vec<Placed>,
    /// Keys of the items that fit no plate (too large for an empty plate, empty footprints,
    /// or without `overflow`, items that do not fit the target plate).
    pub unplaced: Vec<u64>,
    /// Plates used, ≥ 1 (the target plate plus the new ones).
    pub plates: usize,
    /// Footprint area of all items (and fixed obstacles) over the area used: every plate but the
    /// last counts with the bed area, the last with the bounding box of its footprints.
    pub utilisation: f64,
}

impl ArrangeResult {
    /// The items placed on plate `plate`.
    pub fn on_plate(&self, plate: usize) -> impl Iterator<Item = &Placed> + '_ {
        self.placed.iter().filter(move |p| p.plate == plate)
    }

    /// Items moved to new plates.
    pub fn overflowed(&self) -> usize {
        self.placed.iter().filter(|p| p.plate > 0).count()
    }
}

// -------------------------------------------------------------------------- 2D primitives

fn bounds(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter()
        .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(*p), hi.max(*p))
        })
}

#[derive(Clone, Copy, Debug)]
struct Rot {
    c: f64,
    s: f64,
}

impl Rot {
    fn new(a: f64) -> Rot {
        let (s, c) = a.sin_cos();
        Rot { c, s }
    }

    fn apply(self, v: DVec2) -> DVec2 {
        DVec2::new(self.c * v.x - self.s * v.y, self.s * v.x + self.c * v.y)
    }
}

/// Lowest (then leftmost) vertex.
fn lowest(p: &[DVec2]) -> DVec2 {
    p.iter().copied().fold(DVec2::INFINITY, |best, q| {
        if q.y.total_cmp(&best.y).then(q.x.total_cmp(&best.x)).is_lt() {
            q
        } else {
            best
        }
    })
}

/// Drops repeated and collinear vertices of a closed polygon.
fn cleanup(pts: Vec<DVec2>) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(pts.len());
    for p in pts {
        if out.last().is_none_or(|q| (*q - p).length_squared() > 1e-24) {
            out.push(p);
        }
    }
    while out.len() > 1 && (out[0] - out[out.len() - 1]).length_squared() <= 1e-24 {
        out.pop();
    }
    if out.len() < 3 {
        return out;
    }
    let mut changed = true;
    while changed && out.len() > 3 {
        changed = false;
        let n = out.len();
        for i in 0..n {
            let a = out[(i + n - 1) % n];
            let b = out[i];
            let c = out[(i + 1) % n];
            if (b - a).perp_dot(c - b) <= 1e-12 {
                out.remove(i);
                changed = true;
                break;
            }
        }
    }
    out
}

/// Minkowski sum of two convex CCW polygons (either may be a point or a segment).
fn minkowski(a: &[DVec2], b: &[DVec2]) -> Vec<DVec2> {
    match (a.len(), b.len()) {
        (0, _) | (_, 0) => return Vec::new(),
        (1, _) => return b.iter().map(|q| *q + a[0]).collect(),
        (_, 1) => return a.iter().map(|q| *q + b[0]).collect(),
        _ => {}
    }
    let start = lowest(a) + lowest(b);
    let mut edges: Vec<(f64, DVec2)> = Vec::with_capacity(a.len() + b.len());
    for poly in [a, b] {
        let n = poly.len();
        for i in 0..n {
            let e = poly[(i + 1) % n] - poly[i];
            if e == DVec2::ZERO {
                continue;
            }
            let mut ang = e.y.atan2(e.x);
            if ang < 0.0 {
                ang += TAU;
            }
            edges.push((ang, e));
        }
    }
    edges.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut out = Vec::with_capacity(edges.len());
    let mut p = start;
    for (_, e) in &edges {
        out.push(p);
        p += *e;
    }
    cleanup(out)
}

/// The polygon circumscribed about a disc of radius `r` (apothem `r`), CCW.
fn disc(r: f64) -> Vec<DVec2> {
    if r <= 0.0 {
        return vec![DVec2::ZERO];
    }
    #[allow(clippy::cast_precision_loss, reason = "small constant")]
    let k = SPACING_SEGMENTS as f64;
    let rr = r / (PI / k).cos();
    (0..SPACING_SEGMENTS)
        .map(|j| {
            #[allow(clippy::cast_precision_loss, reason = "j < 16")]
            let a = TAU * (j as f64 + 0.5) / k;
            DVec2::new(rr * a.cos(), rr * a.sin())
        })
        .collect()
}

/// An enclosing convex polygon of convex CCW `h` with at most `max` (≥ 3) vertices: repeatedly
/// removes the edge whose neighbours, extended to their crossing, add the least area.
fn simplify(h: &[DVec2], max: usize) -> Vec<DVec2> {
    let n = h.len();
    let max = max.max(3);
    if n <= max {
        return h.to_vec();
    }
    let mut pts = h.to_vec();
    let mut next: Vec<usize> = (0..n).map(|i| (i + 1) % n).collect();
    let mut prev: Vec<usize> = (0..n).map(|i| (i + n - 1) % n).collect();
    let mut alive = vec![true; n];
    let mut ver = vec![0u32; n];
    // Cost of removing edge `e` (e → next(e)): area added and the new vertex.
    let cost = |pts: &[DVec2], prev: &[usize], next: &[usize], e: usize| -> Option<(f64, DVec2)> {
        let (p, a, b) = (prev[e], e, next[e]);
        let q = next[b];
        let d1 = pts[a] - pts[p];
        let d2 = pts[q] - pts[b];
        let den = d1.perp_dot(d2);
        if den <= 1e-12 * d1.length() * d2.length() {
            return None; // the neighbours do not meet ahead of the edge
        }
        let s = (pts[b] - pts[a]).perp_dot(d2) / den;
        if !(s.is_finite() && s >= 0.0) {
            return None;
        }
        let x = pts[a] + d1 * s;
        let area = 0.5 * (pts[b] - pts[a]).perp_dot(x - pts[a]).abs();
        area.is_finite().then_some((area, x))
    };
    let mut heap: BinaryHeap<Reverse<(u64, usize, u32)>> = BinaryHeap::new();
    for e in 0..n {
        if let Some((a, _)) = cost(&pts, &prev, &next, e) {
            heap.push(Reverse((a.to_bits(), e, 0)));
        }
    }
    let mut count = n;
    while count > max {
        let Some(Reverse((_, e, v))) = heap.pop() else {
            break;
        };
        if !alive[e] || ver[e] != v {
            continue;
        }
        let Some((_, x)) = cost(&pts, &prev, &next, e) else {
            continue;
        };
        let j = next[e];
        pts[e] = x;
        next[e] = next[j];
        prev[next[j]] = e;
        alive[j] = false;
        count -= 1;
        let pe = prev[e];
        for f in [prev[pe], pe, e, next[e]] {
            ver[f] += 1;
            if let Some((a, _)) = cost(&pts, &prev, &next, f) {
                heap.push(Reverse((a.to_bits(), f, ver[f])));
            }
        }
    }
    // Walk from the lowest surviving index for a stable start.
    let start = (0..n).find(|&i| alive[i]).unwrap_or(0);
    let mut out = Vec::with_capacity(count);
    let mut i = start;
    loop {
        out.push(pts[i]);
        i = next[i];
        if i == start || out.len() > n {
            break;
        }
    }
    out
}

/// The packing polygon of a hull: the hull itself, an enclosing simplification of it, or a
/// 2 µm box around a point or segment (keeps the polygons two-dimensional).
fn packing_polygon(h: &[DVec2]) -> Vec<DVec2> {
    if h.len() >= 3 {
        return simplify(h, MAX_HULL_VERTICES);
    }
    let (lo, hi) = bounds(h);
    let (lo, hi) = (lo - DVec2::splat(1e-6), hi + DVec2::splat(1e-6));
    vec![lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)]
}

/// Crossing of segments `a→b` and `c→d` (ends included), if any.
fn seg_x(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Option<DVec2> {
    let r = b - a;
    let s = d - c;
    let den = r.perp_dot(s);
    if den == 0.0 {
        return None; // parallel: overlapping collinear edges add only their ends, already candidates
    }
    let t = (c - a).perp_dot(s) / den;
    let u = (c - a).perp_dot(r) / den;
    const T: f64 = 1e-12;
    ((-T..=1.0 + T).contains(&t) && (-T..=1.0 + T).contains(&u)).then(|| a + r * t)
}

/// Clips convex `poly` to the half-plane `n·p ≥ d`.
fn clip(poly: &[DVec2], n: DVec2, d: f64) -> Vec<DVec2> {
    let len = poly.len();
    let mut out = Vec::with_capacity(len + 1);
    for i in 0..len {
        let a = poly[i];
        let b = poly[(i + 1) % len];
        let fa = n.dot(a) - d;
        let fb = n.dot(b) - d;
        let ia = fa >= -0.5 * EPS;
        let ib = fb >= -0.5 * EPS;
        if ia {
            out.push(a);
        }
        if ia != ib {
            let t = fa / (fa - fb);
            out.push(a + (b - a) * t);
        }
    }
    out
}

/// A convex polygon with its bounds and edge half-planes.
#[derive(Clone, Debug)]
struct Conv {
    pts: Vec<DVec2>,
    lo: DVec2,
    hi: DVec2,
    /// Inward unit normals and offsets: inside iff `n·p ≥ c` for every edge.
    n: Vec<DVec2>,
    c: Vec<f64>,
}

impl Conv {
    fn new(pts: Vec<DVec2>) -> Conv {
        let (lo, hi) = bounds(&pts);
        let len = pts.len();
        let mut n = Vec::with_capacity(len);
        let mut c = Vec::with_capacity(len);
        if len >= 2 {
            for i in 0..len {
                let a = pts[i];
                let e = pts[(i + 1) % len] - a;
                let l = e.length();
                if l > 0.0 {
                    let nn = DVec2::new(-e.y, e.x) / l;
                    n.push(nn);
                    c.push(nn.dot(a));
                }
            }
        }
        Conv { pts, lo, hi, n, c }
    }

    /// Inside or on the boundary, within [`EPS`].
    fn contains(&self, p: DVec2) -> bool {
        p.x >= self.lo.x - EPS
            && p.x <= self.hi.x + EPS
            && p.y >= self.lo.y - EPS
            && p.y <= self.hi.y + EPS
            && self
                .n
                .iter()
                .zip(&self.c)
                .all(|(n, c)| n.dot(p) - c >= -EPS)
    }

    /// Strictly inside (deeper than [`EPS`]); a degenerate polygon has no inside.
    fn strictly_contains(&self, p: DVec2) -> bool {
        self.n.len() >= 3
            && p.x > self.lo.x + EPS
            && p.x < self.hi.x - EPS
            && p.y > self.lo.y + EPS
            && p.y < self.hi.y - EPS
            && self.n.iter().zip(&self.c).all(|(n, c)| n.dot(p) - c > EPS)
    }

    fn edges(&self) -> impl Iterator<Item = (DVec2, DVec2)> + '_ {
        let len = self.pts.len();
        let count = match len {
            0 | 1 => 0,
            2 => 1,
            _ => len,
        };
        (0..count).map(move |i| (self.pts[i], self.pts[(i + 1) % len]))
    }

    fn boxes_overlap(&self, lo: DVec2, hi: DVec2) -> bool {
        self.lo.x <= hi.x && self.hi.x >= lo.x && self.lo.y <= hi.y && self.hi.y >= lo.y
    }
}

// ------------------------------------------------------------------------------ the packer

/// The bed as the packer sees it.
struct Bed {
    /// Inward normals and offsets of the bed's (convex hull's) edges.
    planes: Vec<(DVec2, f64)>,
    lo: DVec2,
    hi: DVec2,
    /// Rectangular: the exact item hull gives the bed support (cheap with four edges).
    rect: bool,
    /// The bed polygon is convex (else positions get the exact containment test).
    convex: bool,
    poly: Vec<DVec2>,
    area: f64,
}

impl Bed {
    fn new(v: &BuildVolume) -> Bed {
        let poly = v.bed_polygon();
        let hull = monotone_chain(poly.clone());
        let area = if poly.len() >= 3 {
            signed_area(&poly).abs()
        } else {
            0.0
        };
        let hull_area = if hull.len() >= 3 {
            signed_area(&hull)
        } else {
            0.0
        };
        let convex = match v.bed {
            BedShape::Rect { .. } | BedShape::Circle { .. } => true,
            BedShape::Polygon { .. } => (hull_area - area).abs() <= 1e-9 * hull_area.max(1.0),
        };
        let c = Conv::new(hull);
        let planes = c.n.iter().copied().zip(c.c.iter().copied()).collect();
        Bed {
            planes,
            lo: c.lo,
            hi: c.hi,
            rect: matches!(v.bed, BedShape::Rect { .. }),
            convex,
            poly,
            area,
        }
    }

    /// The translations that keep `shape` inside the bed, `margin` from its edges.
    fn inner_fit(&self, shape: &[DVec2], margin: f64) -> Option<Conv> {
        if self.planes.len() < 3 || shape.is_empty() {
            return None;
        }
        let (slo, shi) = bounds(shape);
        let lo = self.lo - shi - DVec2::ONE;
        let hi = self.hi - slo + DVec2::ONE;
        let mut poly = vec![lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)];
        for &(n, c) in &self.planes {
            let s = shape
                .iter()
                .map(|v| n.dot(*v))
                .fold(f64::INFINITY, f64::min);
            poly = clip(&poly, n, c + margin - s);
            if poly.is_empty() {
                return None;
            }
        }
        let poly = cleanup(poly);
        (!poly.is_empty()).then(|| Conv::new(poly))
    }

    /// The exact hull at `t` is inside the bed (`margin` from the convex edges) and, on a
    /// non-convex bed, inside the bed polygon.
    fn holds(&self, v: &BuildVolume, hull: &[DVec2], margin: f64) -> bool {
        let tol = 1e3 * EPS;
        let in_planes = self
            .planes
            .iter()
            .all(|&(n, c)| hull.iter().all(|p| n.dot(*p) - c - margin >= -tol));
        in_planes && (self.convex || outside_bed(v, &self.poly, hull) <= FIT_TOLERANCE)
    }
}

/// An obstacle on a plate: a placed item or fixed hull (kept `spacing` away) or a keep-out
/// area grown by the margin (not entered).
struct Obstacle {
    conv: Conv,
    spaced: bool,
}

#[derive(Default)]
struct PlateState {
    obstacles: Vec<Obstacle>,
    /// Exact hull area on the plate (items and fixed obstacles).
    area: f64,
    /// Fixed hulls (target plate only).
    fixed: Vec<Vec<DVec2>>,
}

impl PlateState {
    fn new(excludes: &[Conv]) -> PlateState {
        PlateState {
            obstacles: excludes
                .iter()
                .map(|c| Obstacle {
                    conv: c.clone(),
                    spaced: false,
                })
                .collect(),
            ..PlateState::default()
        }
    }
}

/// An item ready for packing (hulls centred on their bounding-box centre `c0`).
struct Prep {
    key: u64,
    exact: Vec<DVec2>,
    simple: Vec<DVec2>,
    c0: DVec2,
    area: f64,
}

fn prep(it: &ArrangeItem) -> Option<Prep> {
    let pts: Vec<DVec2> = it
        .hull
        .iter()
        .copied()
        .filter(|p| p.x.is_finite() && p.y.is_finite())
        .collect();
    let hull = monotone_chain(pts);
    if hull.is_empty() {
        return None;
    }
    let (lo, hi) = bounds(&hull);
    let c0 = (lo + hi) * 0.5;
    let exact: Vec<DVec2> = hull.iter().map(|p| *p - c0).collect();
    let area = if exact.len() >= 3 {
        signed_area(&exact)
    } else {
        0.0
    };
    let simple = packing_polygon(&exact);
    Some(Prep {
        key: it.key,
        exact,
        simple,
        c0,
        area,
    })
}

#[derive(Clone, Copy, Debug)]
struct Cand {
    t: DVec2,
    /// Top and right edges of the placed footprint.
    top: f64,
    right: f64,
}

/// `a` is lower (then further left) than `b`, ties within [`TIE`].
fn lower_left(a: (f64, f64), b: (f64, f64)) -> bool {
    a.1 < b.1 - TIE || ((a.1 - b.1).abs() <= TIE && a.0 < b.0 - TIE)
}

/// The bottom-left feasible point of a sorted candidate list (sorts it).
fn scan(cands: &mut [DVec2], feasible: &dyn Fn(DVec2) -> bool) -> Option<DVec2> {
    cands.sort_unstable_by(|a, b| a.y.total_cmp(&b.y).then(a.x.total_cmp(&b.x)));
    let first = cands.iter().position(|p| feasible(*p))?;
    let mut best = cands[first];
    for p in &cands[first + 1..] {
        if p.y > best.y + TIE {
            break;
        }
        if p.x < best.x - TIE && feasible(*p) {
            best = *p;
        }
    }
    Some(best)
}

/// Bottom-left feasible translation: inside `ifp`, outside every no-fit polygon, and `extra`.
fn bottom_left(ifp: &Conv, nfps: &[Conv], extra: &dyn Fn(DVec2) -> bool) -> Option<DVec2> {
    let feasible =
        |p: DVec2| ifp.contains(p) && !nfps.iter().any(|n| n.strictly_contains(p)) && extra(p);
    // Phase 1: vertices and crossings with the inner-fit polygon.
    let mut cands: Vec<DVec2> = ifp.pts.clone();
    for n in nfps {
        cands.extend(n.pts.iter().copied().filter(|v| ifp.contains(*v)));
        for (a, b) in n.edges() {
            for (c, d) in ifp.edges() {
                if let Some(x) = seg_x(a, b, c, d) {
                    cands.push(x);
                }
            }
        }
    }
    let best1 = scan(&mut cands, &feasible);
    // Phase 2: crossings of no-fit polygons, only below the best so far.
    let ybound = best1.map_or(f64::INFINITY, |b| b.y + TIE);
    let (flo, fhi) = (ifp.lo - DVec2::splat(EPS), ifp.hi + DVec2::splat(EPS));
    let mut cands2: Vec<DVec2> = Vec::new();
    for (i, a) in nfps.iter().enumerate() {
        if a.lo.y > ybound {
            continue;
        }
        for b in &nfps[i + 1..] {
            if b.lo.y > ybound || !a.boxes_overlap(b.lo, b.hi) {
                continue;
            }
            let lo = a.lo.max(b.lo).max(flo);
            let hi = a.hi.min(b.hi).min(fhi);
            if lo.x > hi.x || lo.y > hi.y.min(ybound) {
                continue;
            }
            let hi = DVec2::new(hi.x, hi.y.min(ybound));
            let in_box = |p: DVec2, q: DVec2| {
                p.x.min(q.x) <= hi.x
                    && p.x.max(q.x) >= lo.x
                    && p.y.min(q.y) <= hi.y
                    && p.y.max(q.y) >= lo.y
            };
            let eb: Vec<(DVec2, DVec2)> = b.edges().filter(|(p, q)| in_box(*p, *q)).collect();
            if eb.is_empty() {
                continue;
            }
            for (p, q) in a.edges().filter(|(p, q)| in_box(*p, *q)) {
                for &(r, s) in &eb {
                    if let Some(x) = seg_x(p, q, r, s)
                        && x.y <= ybound
                    {
                        cands2.push(x);
                    }
                }
            }
        }
    }
    let best2 = scan(&mut cands2, &feasible);
    match (best1, best2) {
        (Some(a), Some(b)) => Some(if lower_left((b.x, b.y), (a.x, a.y)) {
            b
        } else {
            a
        }),
        (a, b) => a.or(b),
    }
}

/// Shared inputs of one arrange run.
struct Run<'a> {
    volume: &'a BuildVolume,
    bed: Bed,
    disc: Vec<DVec2>,
    spacing: f64,
    margin: f64,
}

impl Run<'_> {
    /// Bottom-left position of `p` at `yaw` on `plate`.
    fn evaluate(&self, plate: &PlateState, p: &Prep, yaw: f64) -> Option<Cand> {
        let rot = Rot::new(yaw);
        let exact: Vec<DVec2> = p.exact.iter().map(|v| rot.apply(*v)).collect();
        let simple: Vec<DVec2> = p.simple.iter().map(|v| rot.apply(*v)).collect();
        let (_, ehi) = bounds(&exact);
        let support = if self.bed.rect { &exact } else { &simple };
        let ifp = self.bed.inner_fit(support, self.margin)?;
        let spaced = if self.spacing > 0.0 {
            minkowski(&simple, &self.disc)
        } else {
            simple.clone()
        };
        let neg_spaced: Vec<DVec2> = spaced.iter().map(|v| -*v).collect();
        let neg_simple: Vec<DVec2> = simple.iter().map(|v| -*v).collect();
        let (nslo, nshi) = bounds(&neg_spaced);
        let (nlo, nhi) = bounds(&neg_simple);
        let nfps: Vec<Conv> = plate
            .obstacles
            .iter()
            .filter_map(|o| {
                let (b, blo, bhi) = if o.spaced {
                    (&neg_spaced, nslo, nshi)
                } else {
                    (&neg_simple, nlo, nhi)
                };
                let lo = o.conv.lo + blo;
                let hi = o.conv.hi + bhi;
                if lo.x > ifp.hi.x + EPS
                    || hi.x < ifp.lo.x - EPS
                    || lo.y > ifp.hi.y + EPS
                    || hi.y < ifp.lo.y - EPS
                {
                    return None;
                }
                Some(Conv::new(minkowski(&o.conv.pts, b)))
            })
            .collect();
        let exact_ref = &exact;
        let extra = |t: DVec2| -> bool {
            if self.bed.convex {
                return true;
            }
            let moved: Vec<DVec2> = exact_ref.iter().map(|v| *v + t).collect();
            outside_bed(self.volume, &self.bed.poly, &moved) <= FIT_TOLERANCE
        };
        let t = bottom_left(&ifp, &nfps, &extra)?;
        Some(Cand {
            t,
            top: t.y + ehi.y,
            right: t.x + ehi.x,
        })
    }

    /// The best yaw for `p` on `plate`: index into `yaws` and the candidate.
    fn best_yaw(&self, plate: &PlateState, p: &Prep, yaws: &[f64]) -> Option<(usize, Cand)> {
        let per_yaw: Vec<Option<Cand>> = yaws
            .par_iter()
            .map(|&y| self.evaluate(plate, p, y))
            .collect();
        let mut best: Option<(usize, Cand)> = None;
        for (i, c) in per_yaw.into_iter().enumerate() {
            let Some(c) = c else { continue };
            if best.is_none_or(|(_, b)| lower_left((c.right, c.top), (b.right, b.top))) {
                best = Some((i, c));
            }
        }
        best
    }
}

/// Packs `items` on plates of `volume` (see the module docs). `fixed` are footprints (plate
/// frame) that stay where they are on the target plate (items not being arranged). The work is
/// serial over items and parallel over yaws; the result is deterministic.
///
/// # Errors
/// [`AmError::Cancelled`] if `ctx` is cancelled (checked once per item).
pub fn arrange(
    items: &[ArrangeItem],
    volume: &BuildVolume,
    fixed: &[Vec<DVec2>],
    opts: &ArrangeOpts,
    ctx: &JobCtx,
) -> Result<ArrangeResult, AmError> {
    ctx.checkpoint()?;
    let clean = |x: f64| if x.is_finite() { x.max(0.0) } else { 0.0 };
    let spacing = clean(opts.spacing);
    let margin = clean(opts.margin);
    let run = Run {
        volume,
        bed: Bed::new(volume),
        disc: disc(spacing),
        spacing,
        margin,
    };
    let margin_disc = disc(margin);
    let excludes: Vec<Conv> = volume
        .exclude
        .iter()
        .filter_map(|e| {
            let h = monotone_chain(e.clone());
            if h.len() < 3 {
                return None;
            }
            let grown = if margin > 0.0 {
                minkowski(&h, &margin_disc)
            } else {
                h
            };
            Some(Conv::new(simplify(&grown, MAX_HULL_VERTICES)))
        })
        .collect();

    let mut plates = vec![PlateState::new(&excludes)];
    for f in fixed {
        let h = monotone_chain(
            f.iter()
                .copied()
                .filter(|p| p.x.is_finite() && p.y.is_finite())
                .collect(),
        );
        if h.is_empty() {
            continue;
        }
        let t = &mut plates[0];
        t.area += if h.len() >= 3 { signed_area(&h) } else { 0.0 };
        t.obstacles.push(Obstacle {
            conv: Conv::new(packing_polygon(&h)),
            spaced: true,
        });
        t.fixed.push(h);
    }
    let has_fixed = !plates[0].fixed.is_empty();

    let mut unplaced = Vec::new();
    let mut preps = Vec::with_capacity(items.len());
    for it in items {
        match prep(it) {
            Some(p) => preps.push(p),
            None => unplaced.push(it.key),
        }
    }
    if opts.order == ArrangeOrder::AreaDescending {
        preps.sort_by(|a, b| b.area.total_cmp(&a.area).then(a.key.cmp(&b.key)));
    }
    let yaws = opts.yaws();
    let mut placed: Vec<Placed> = Vec::with_capacity(preps.len());
    #[allow(clippy::cast_precision_loss, reason = "progress only")]
    let total = preps.len().max(1) as f32;
    for (k, p) in preps.iter().enumerate() {
        ctx.checkpoint()?;
        #[allow(clippy::cast_precision_loss, reason = "progress only")]
        ctx.progress(k as f32 / total);
        let mut spot = None;
        for (pi, plate) in plates.iter().enumerate() {
            if p.area > run.bed.area - plate.area + 1e-9 {
                continue; // cannot fit by area alone
            }
            if let Some(found) = run.best_yaw(plate, p, &yaws) {
                spot = Some((pi, found));
                break;
            }
        }
        if spot.is_none() && opts.overflow && !plates.last().is_some_and(is_empty) {
            let fresh = PlateState::new(&excludes);
            if let Some(found) = run.best_yaw(&fresh, p, &yaws) {
                plates.push(fresh);
                spot = Some((plates.len() - 1, found));
            }
        }
        let Some((pi, (yi, cand))) = spot else {
            unplaced.push(p.key);
            continue;
        };
        let yaw = yaws[yi];
        let rot = Rot::new(yaw);
        let hull: Vec<DVec2> = p.exact.iter().map(|v| rot.apply(*v) + cand.t).collect();
        let simple: Vec<DVec2> = p.simple.iter().map(|v| rot.apply(*v) + cand.t).collect();
        let (lo, hi) = bounds(&hull);
        let plate = &mut plates[pi];
        plate.area += p.area;
        plate.obstacles.push(Obstacle {
            conv: Conv::new(simple),
            spaced: true,
        });
        placed.push(Placed {
            key: p.key,
            plate: pi,
            yaw,
            translation: cand.t - rot.apply(p.c0),
            centre: (lo + hi) * 0.5,
            hull,
        });
    }
    ctx.progress(1.0);

    let utilisation = utilisation(&plates, &placed, run.bed.area);
    if opts.align == Align::Centre {
        for pi in 0..plates.len() {
            if pi == 0 && has_fixed {
                continue;
            }
            centre_plate(&run, &excludes, &mut placed, pi);
        }
    }
    Ok(ArrangeResult {
        placed,
        unplaced,
        plates: plates.len(),
        utilisation,
    })
}

fn is_empty(p: &PlateState) -> bool {
    p.fixed.is_empty() && p.obstacles.iter().all(|o| !o.spaced)
}

fn utilisation(plates: &[PlateState], placed: &[Placed], bed_area: f64) -> f64 {
    let item_area: f64 = plates.iter().map(|p| p.area).sum();
    let last = plates.len() - 1;
    let mut lo = DVec2::INFINITY;
    let mut hi = DVec2::NEG_INFINITY;
    let last_hulls = placed
        .iter()
        .filter(|p| p.plate == last)
        .map(|p| p.hull.as_slice())
        .chain(plates[last].fixed.iter().map(Vec::as_slice));
    for h in last_hulls {
        let (a, b) = bounds(h);
        lo = lo.min(a);
        hi = hi.max(b);
    }
    let last_area = if lo.x <= hi.x {
        (hi.x - lo.x) * (hi.y - lo.y)
    } else {
        0.0
    };
    #[allow(clippy::cast_precision_loss, reason = "plate count")]
    let used = last as f64 * bed_area + last_area;
    if used > 0.0 { item_area / used } else { 0.0 }
}

/// Moves the items of plate `pi` together so their bounding box is centred on the bed, if the
/// shift keeps them on the bed and off the keep-out areas (else tries x only, then y only).
fn centre_plate(run: &Run<'_>, excludes: &[Conv], placed: &mut [Placed], pi: usize) {
    let mut lo = DVec2::INFINITY;
    let mut hi = DVec2::NEG_INFINITY;
    for p in placed.iter().filter(|p| p.plate == pi) {
        let (a, b) = bounds(&p.hull);
        lo = lo.min(a);
        hi = hi.max(b);
    }
    if lo.x > hi.x {
        return;
    }
    let target = run.volume.centre();
    let d = target - (lo + hi) * 0.5;
    let ok = |d: DVec2| -> bool {
        placed.iter().filter(|p| p.plate == pi).all(|p| {
            let moved: Vec<DVec2> = p.hull.iter().map(|v| *v + d).collect();
            run.bed.holds(run.volume, &moved, run.margin)
                && excludes
                    .iter()
                    .all(|e| e.pts.len() < 3 || !hulls_overlap(&moved, &e.pts, 0.0))
        })
    };
    let Some(d) = [d, DVec2::new(d.x, 0.0), DVec2::new(0.0, d.y)]
        .into_iter()
        .find(|d| *d != DVec2::ZERO && ok(*d))
    else {
        return;
    };
    for p in placed.iter_mut().filter(|p| p.plate == pi) {
        for v in &mut p.hull {
            *v += d;
        }
        p.centre += d;
        p.translation += d;
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

    use super::*;

    fn square(lo: DVec2, s: f64) -> Vec<DVec2> {
        vec![
            lo,
            lo + DVec2::new(s, 0.0),
            lo + DVec2::splat(s),
            lo + DVec2::new(0.0, s),
        ]
    }

    fn regular(n: usize, r: f64, c: DVec2) -> Vec<DVec2> {
        (0..n)
            .map(|i| {
                #[allow(clippy::cast_precision_loss, reason = "test")]
                let a = TAU * i as f64 / n as f64;
                c + DVec2::new(r * a.cos(), r * a.sin())
            })
            .collect()
    }

    #[test]
    fn minkowski_matches_the_hull_of_pairwise_sums() {
        let a = regular(7, 3.0, DVec2::new(1.0, 2.0));
        let b = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(4.0, -1.0),
            DVec2::new(5.0, 3.0),
            DVec2::new(-1.0, 2.0),
        ];
        let b = monotone_chain(b);
        let m = minkowski(&a, &b);
        let mut sums = Vec::new();
        for p in &a {
            for q in &b {
                sums.push(*p + *q);
            }
        }
        let h = monotone_chain(sums);
        assert_eq!(m.len(), h.len());
        assert!((signed_area(&m) - signed_area(&h)).abs() < 1e-9);
        for p in &h {
            assert!(m.iter().any(|q| (*q - *p).length() < 1e-9));
        }
        // A segment and a point.
        let seg = vec![DVec2::ZERO, DVec2::new(2.0, 0.0)];
        let ms = minkowski(&square(DVec2::ZERO, 1.0), &seg);
        assert!((signed_area(&ms) - 3.0).abs() < 1e-12);
        assert_eq!(
            minkowski(&[DVec2::ONE], &seg),
            vec![DVec2::ONE, DVec2::new(3.0, 1.0)]
        );
    }

    #[test]
    fn simplification_encloses_the_hull_with_few_vertices() {
        let h = regular(500, 20.0, DVec2::new(5.0, -3.0));
        let s = simplify(&h, MAX_HULL_VERTICES);
        assert!(s.len() <= MAX_HULL_VERTICES && s.len() >= 3);
        let c = Conv::new(s.clone());
        assert!(h.iter().all(|p| c.contains(*p)));
        let (ah, as_) = (signed_area(&h), signed_area(&s));
        assert!(as_ >= ah && as_ < ah * 1.03, "{ah} {as_}");
        // Already small: unchanged.
        let q = square(DVec2::ZERO, 2.0);
        assert_eq!(simplify(&q, MAX_HULL_VERTICES), q);
    }

    #[test]
    fn the_spacing_polygon_circumscribes_the_disc() {
        let d = disc(3.0);
        let c = Conv::new(d);
        for i in 0..360 {
            let a = f64::from(i).to_radians();
            assert!(c.contains(DVec2::new(3.0 * a.cos(), 3.0 * a.sin())));
        }
        assert_eq!(disc(0.0), vec![DVec2::ZERO]);
    }

    #[test]
    fn yaw_steps() {
        let o = ArrangeOpts::default();
        let y = o.yaws();
        assert_eq!(y.len(), 24);
        assert_eq!(y[0], 0.0);
        assert!((y[1] - 15f64.to_radians()).abs() < 1e-15);
        let o = ArrangeOpts {
            rotation_step: None,
            ..o
        };
        assert_eq!(o.yaws(), vec![0.0]);
        let o = ArrangeOpts {
            rotation_step: Some(25f64.to_radians()),
            ..o
        };
        assert_eq!(o.yaws().len(), 15);
    }

    #[test]
    fn inner_fit_of_a_rect_bed() {
        let v = BuildVolume {
            bed: BedShape::Rect {
                size: DVec2::new(100.0, 50.0),
            },
            height: 100.0,
            exclude: Vec::new(),
            slicer_origin: DVec2::ZERO,
        };
        let bed = Bed::new(&v);
        let s = square(DVec2::splat(-5.0), 10.0);
        let f = bed.inner_fit(&s, 1.0).unwrap();
        assert!((f.lo - DVec2::splat(6.0)).length() < 1e-9, "{:?}", f.lo);
        assert!(
            (f.hi - DVec2::new(94.0, 44.0)).length() < 1e-9,
            "{:?}",
            f.hi
        );
        assert!(bed.inner_fit(&square(DVec2::ZERO, 60.0), 0.0).is_none());
        // Exactly as wide as the bed: a segment of positions.
        let f = bed.inner_fit(&square(DVec2::ZERO, 50.0), 0.0).unwrap();
        assert!(f.contains(DVec2::new(10.0, 0.0)));
        assert!(!f.contains(DVec2::new(10.0, 1.0)));
    }

    #[test]
    fn bottom_left_slides_next_to_an_obstacle() {
        let ifp = Conv::new(square(DVec2::ZERO, 100.0));
        let nfp = Conv::new(square(DVec2::new(-10.0, -10.0), 30.0));
        let t = bottom_left(&ifp, &[nfp], &|_| true).unwrap();
        assert!((t - DVec2::new(20.0, 0.0)).length() < 1e-12, "{t:?}");
    }
}
