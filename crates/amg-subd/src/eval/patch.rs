//! Exact limit evaluation: the feature-adaptive patch table (S09 FRM-15, note §4.2).
//!
//! Every root face (and every sub-face of an n-gon) gets a quadtree of patches:
//!
//! - a face whose four corners are regular (smooth valence 4, or a regular boundary / crease /
//!   corner configuration with infinitely sharp edges) is an exact **bicubic uniform B-spline
//!   patch**; boundary and crease rows use OpenSubdiv's phantom points (`2·P₀ − P₁`);
//! - any other face is refined (only its 2-ring neighbourhood, see [`super::local`]) and its
//!   four children are classified again, down to the isolation level;
//! - a face still irregular at the isolation level is an **end cap**: a Gregory basis patch
//!   (Loop–Schaefer / OpenSubdiv `ENDCAP_GREGORY_BASIS` points for smooth corners) plus the
//!   2-ring neighbourhood it was built from.
//!
//! `eval` inside an end cap does not stop at the Gregory patch: it keeps refining the stored
//! neighbourhood towards the parameter until it lands in a regular B-spline patch (at most
//! [`EXTRA_DEPTH`] more levels), so the result is the exact limit surface everywhere (Stam's
//! observation, applied with the general rules: creases, boundaries, semi-sharp edges). At an
//! irregular corner itself the position is the exact limit mask and the derivatives come from
//! the Gregory patch (the true parametric derivatives there are 0 or unbounded).
//!
//! Parameters: `uv` in `[0, 1]²` of a quad root face with `(0, 0)` at its first vertex
//! (`SubdCage::face_vertices(f)[0]`), `(1, 0)` at the second, `(0, 1)` at the last. An n-gon
//! has `n` sub-domains `sub = j`: the level-1 quad at corner `j`, with `(0, 0)` at vertex `j`,
//! `(1, 0)` at the midpoint of the edge to vertex `j + 1`, `(1, 1)` at the face centre and
//! `(0, 1)` at the midpoint of the edge to vertex `j − 1`.

use amg_core::{Aabb3, Point3, Vec3};
use rayon::prelude::*;

use super::level::Level;
use super::local::{Local, RINGS};
use crate::cage::{FaceId, NONE, SubdCage};
use crate::options::SubdOptions;
use crate::rules::{Rule, is_infinite};

/// Default isolation level of [`PatchTable::build`] (OpenSubdiv's default).
pub const DEFAULT_ISOLATION_LEVEL: u8 = 6;
/// Highest isolation level.
pub const MAX_ISOLATION_LEVEL: u8 = 10;
/// Levels below the isolation level that `eval` refines inside an end cap before it falls
/// back to the Gregory patch (a patch that small is far below `f64` resolution of the cage).
pub(crate) const EXTRA_DEPTH: usize = 50;

/// Position and first and second derivatives of the limit surface at a parameter.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SurfaceEval {
    /// Limit position.
    pub point: Point3,
    /// ∂/∂u.
    pub du: Vec3,
    /// ∂/∂v.
    pub dv: Vec3,
    /// ∂²/∂u².
    pub duu: Vec3,
    /// ∂²/∂u∂v.
    pub duv: Vec3,
    /// ∂²/∂v².
    pub dvv: Vec3,
}

impl SurfaceEval {
    /// Unit normal `du × dv` (`None` if the tangents are degenerate).
    pub fn normal(&self) -> Option<Vec3> {
        let n = self.du.cross(self.dv);
        let l = n.length();
        (l > 1e-300 && l.is_finite()).then(|| n / l)
    }
}

/// Result of [`PatchTable::closest_point`] and [`PatchTable::ray_cast`].
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ClosestPoint {
    /// Root cage face.
    pub face: FaceId,
    /// Sub-domain of an n-gon root face (`0` for quads).
    pub sub: u8,
    /// Parameter in the (sub-)domain, `[0, 1]²`.
    pub uv: [f64; 2],
    /// Point on the limit surface.
    pub point: Point3,
    /// Distance to the query point (0 for a ray hit).
    pub distance: f64,
}

/// 2×2 matrix, `m[row][col]`.
pub(crate) type Mat2 = [[f64; 2]; 2];

const IDENTITY: Mat2 = [[1.0, 0.0], [0.0, 1.0]];

fn mul(a: &Mat2, b: &Mat2) -> Mat2 {
    [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1],
        ],
    ]
}

/// `∂(s', t') / ∂(s, t)` of child `j` (see [`child_st`]).
const CHILD_JAC: [Mat2; 4] = [
    [[2.0, 0.0], [0.0, 2.0]],
    [[0.0, 2.0], [-2.0, 0.0]],
    [[-2.0, 0.0], [0.0, -2.0]],
    [[0.0, -2.0], [2.0, 0.0]],
];

/// Child of a face (corner index) whose parameter square contains `st`.
pub(crate) fn child_of(st: [f64; 2]) -> usize {
    match (st[0] >= 0.5, st[1] >= 0.5) {
        (false, false) => 0,
        (true, false) => 1,
        (true, true) => 2,
        (false, true) => 3,
    }
}

/// Parameter in child `j`: the child at corner `j` has its corner 0 at the parent's corner
/// `j`, its corner 1 at the midpoint of edge `j`, its corner 3 at the midpoint of edge `j − 1`
/// (`Level::subdivide` child order). Exact in binary arithmetic.
pub(crate) fn child_st(j: usize, st: [f64; 2]) -> [f64; 2] {
    let [s, t] = st;
    match j {
        0 => [2.0 * s, 2.0 * t],
        1 => [2.0 * t, 2.0 * (1.0 - s)],
        2 => [2.0 * (1.0 - s), 2.0 * (1.0 - t)],
        _ => [2.0 * (1.0 - t), 2.0 * s],
    }
}

/// Derivatives with respect to `st` → with respect to the parameter `x`, where
/// `m = ∂st/∂x` (st is affine in x).
pub(crate) fn chain(e: SurfaceEval, m: &Mat2) -> SurfaceEval {
    let h = [[e.duu, e.duv], [e.duv, e.dvv]];
    let d2 = |a: usize, b: usize| {
        let mut acc = Vec3::ZERO;
        for (i, hi) in h.iter().enumerate() {
            for (j, hij) in hi.iter().enumerate() {
                acc += *hij * (m[i][a] * m[j][b]);
            }
        }
        acc
    };
    SurfaceEval {
        point: e.point,
        du: e.du * m[0][0] + e.dv * m[1][0],
        dv: e.du * m[0][1] + e.dv * m[1][1],
        duu: d2(0, 0),
        duv: d2(0, 1),
        dvv: d2(1, 1),
    }
}

/// Parameter frame of a quadtree node in its root (sub-)domain: `uv = o + s·u + t·v`.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Frame {
    pub o: [f64; 2],
    pub u: [f64; 2],
    pub v: [f64; 2],
}

impl Frame {
    pub const ROOT: Frame = Frame {
        o: [0.0, 0.0],
        u: [1.0, 0.0],
        v: [0.0, 1.0],
    };

    fn corner(&self, k: usize) -> [f64; 2] {
        let (a, b) = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)][k % 4];
        [
            self.o[0] + a * self.u[0] + b * self.v[0],
            self.o[1] + a * self.u[1] + b * self.v[1],
        ]
    }

    pub fn child(&self, j: usize) -> Frame {
        let c = self.corner(j);
        let n = self.corner(j + 1);
        let p = self.corner(j + 3);
        Frame {
            o: c,
            u: [(n[0] - c[0]) * 0.5, (n[1] - c[1]) * 0.5],
            v: [(p[0] - c[0]) * 0.5, (p[1] - c[1]) * 0.5],
        }
    }

    /// `∂st/∂uv`.
    fn inverse(&self) -> Mat2 {
        let det = self.u[0] * self.v[1] - self.v[0] * self.u[1];
        [
            [self.v[1] / det, -self.v[0] / det],
            [-self.u[1] / det, self.u[0] / det],
        ]
    }

    pub fn uv(&self, st: [f64; 2]) -> [f64; 2] {
        [
            (self.o[0] + st[0] * self.u[0] + st[1] * self.v[0]).clamp(0.0, 1.0),
            (self.o[1] + st[0] * self.u[1] + st[1] * self.v[1]).clamp(0.0, 1.0),
        ]
    }
}

// ----- regular patches -----------------------------------------------------------------

/// Slot of face `q` (corner `k`) in the fan of its corner vertex.
fn slot_of(lv: &Level, v: usize, q: usize, k: usize) -> Option<usize> {
    let (r, nfr) = lv.ring(v);
    (0..nfr).find(|&i| {
        lv.ring_faces[r.start + i] as usize == q && lv.ring_local[r.start + i] as usize == k
    })
}

fn sharpness_regular(s: f32) -> bool {
    s == 0.0 || is_infinite(s)
}

/// Corner `k` of quad `q` is regular as seen from `q`: smooth valence 4; or `q` lies in a
/// two-face sector between infinitely sharp edges of a crease vertex (regular boundary or
/// crease); or `q` is alone between two infinitely sharp edges of a corner vertex.
pub(crate) fn corner_regular(loc: &Local, q: usize, k: usize) -> bool {
    let lv = &loc.lv;
    if lv.face(q).len() != 4 {
        return false;
    }
    let v = lv.face_verts[lv.face(q).start + k] as usize;
    if !loc.good(v) || !sharpness_regular(lv.vert_sharp[v]) {
        return false;
    }
    let (r, _) = lv.ring(v);
    let m = r.len();
    if !lv.ring_edges[r.clone()]
        .iter()
        .all(|&e| sharpness_regular(lv.edge_sharp[e as usize]))
    {
        return false;
    }
    let Some(s) = slot_of(lv, v, q, k) else {
        return false;
    };
    let quad = |i: usize| lv.face(lv.ring_faces[r.start + i] as usize).len() == 4;
    let sharp = |i: usize| lv.edge_sharp[lv.ring_edges[r.start + i] as usize] > 0.0;
    let rule = lv.vert_rule[v];
    let cyclic = !lv.vert_boundary[v];
    if !(0..m).any(sharp) {
        return cyclic && m == 4 && rule == Rule::Smooth && (0..4).all(quad);
    }
    // The sector of `q`: face slot i lies between edge slots i and i + 1.
    let mut count = 1;
    let mut i = s;
    while !sharp(i) {
        let p = if i == 0 { m - 1 } else { i - 1 };
        if !quad(p) || count >= m {
            return false;
        }
        count += 1;
        i = p;
    }
    let mut i = s;
    loop {
        let e = if cyclic { (i + 1) % m } else { i + 1 };
        if sharp(e) {
            break;
        }
        if !quad(e) || count >= m {
            return false;
        }
        count += 1;
        i = e;
    }
    match count {
        1 => rule == Rule::Corner,
        2 => rule == Rule::Crease,
        _ => false,
    }
}

/// The 4×4 B-spline control grid of a regular quad: vertex indices, `NONE` where a phantom
/// point goes. `idx[i][j]`: `i` along the face's first edge, `j` along its last edge; the
/// face's corners are `[1][1]`, `[2][1]`, `[2][2]`, `[1][2]`.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Grid {
    pub idx: [[u32; 4]; 4],
    /// Infinitely sharp (or boundary) face edges; their outer row is phantom.
    pub sharp: [bool; 4],
}

impl Grid {
    pub fn has_phantoms(&self) -> bool {
        self.sharp.iter().any(|&s| s)
    }
}

/// The control grid of `q` if it is a regular patch.
pub(crate) fn regular_grid(loc: &Local, q: usize) -> Option<Grid> {
    let lv = &loc.lv;
    let fr = lv.face(q);
    if fr.len() != 4 || !(0..4).all(|k| corner_regular(loc, q, k)) {
        return None;
    }
    let c: [u32; 4] = std::array::from_fn(|k| lv.face_verts[fr.start + k]);
    let e: [u32; 4] = std::array::from_fn(|k| lv.face_edges[fr.start + k]);
    let sharp = e.map(|e| lv.edge_sharp[e as usize] > 0.0);
    let mut g = [[NONE; 4]; 4];
    g[1][1] = c[0];
    g[2][1] = c[1];
    g[2][2] = c[2];
    g[1][2] = c[3];
    for k in 0..4 {
        if sharp[k] {
            continue;
        }
        let [f0, f1] = lv.edge_faces[e[k] as usize];
        let a = if f0 as usize == q { f1 } else { f0 };
        if a == NONE {
            return None;
        }
        let ar = lv.face(a as usize);
        if ar.len() != 4 {
            return None;
        }
        let av = &lv.face_verts[ar];
        let ia = av.iter().position(|&x| x == c[k])?;
        if av[(ia + 3) % 4] != c[(k + 1) % 4] {
            return None;
        }
        let (x, y) = (av[(ia + 1) % 4], av[(ia + 2) % 4]);
        match k {
            0 => (g[1][0], g[2][0]) = (x, y),
            1 => (g[3][1], g[3][2]) = (x, y),
            2 => (g[2][3], g[1][3]) = (x, y),
            _ => (g[0][2], g[0][1]) = (x, y),
        }
    }
    for k in 0..4 {
        if sharp[k] || sharp[(k + 3) % 4] {
            continue;
        }
        let v = c[k] as usize;
        let s = slot_of(lv, v, q, k)?;
        let (r, _) = lv.ring(v);
        if r.len() != 4 {
            return None;
        }
        let d = lv.opposite_index(r.start + (s + 2) % 4);
        match k {
            0 => g[0][0] = d,
            1 => g[3][0] = d,
            2 => g[3][3] = d,
            _ => g[0][3] = d,
        }
    }
    let real_ok = g
        .iter()
        .flatten()
        .all(|&x| x == NONE || loc.valid[x as usize]);
    real_ok.then_some(Grid { idx: g, sharp })
}

/// Control points of a grid, phantom rows and corners filled in (OpenSubdiv rule).
pub(crate) fn grid_points(g: &Grid, pts: &[Point3]) -> [[Point3; 4]; 4] {
    let mut p = [[Point3::ZERO; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            if g.idx[i][j] != NONE {
                p[i][j] = pts[g.idx[i][j] as usize];
            }
        }
    }
    let r = |a: Point3, b: Point3| a * 2.0 - b;
    let sh = g.sharp;
    if sh[0] {
        p[1][0] = r(p[1][1], p[1][2]);
        p[2][0] = r(p[2][1], p[2][2]);
    }
    if sh[1] {
        p[3][1] = r(p[2][1], p[1][1]);
        p[3][2] = r(p[2][2], p[1][2]);
    }
    if sh[2] {
        p[2][3] = r(p[2][2], p[2][1]);
        p[1][3] = r(p[1][2], p[1][1]);
    }
    if sh[3] {
        p[0][2] = r(p[1][2], p[2][2]);
        p[0][1] = r(p[1][1], p[2][1]);
    }
    if sh[0] {
        p[0][0] = r(p[0][1], p[0][2]);
    } else if sh[3] {
        p[0][0] = r(p[1][0], p[2][0]);
    }
    if sh[0] {
        p[3][0] = r(p[3][1], p[3][2]);
    } else if sh[1] {
        p[3][0] = r(p[2][0], p[1][0]);
    }
    if sh[2] {
        p[3][3] = r(p[3][2], p[3][1]);
    } else if sh[1] {
        p[3][3] = r(p[2][3], p[1][3]);
    }
    if sh[2] {
        p[0][3] = r(p[0][2], p[0][1]);
    } else if sh[3] {
        p[0][3] = r(p[1][3], p[2][3]);
    }
    p
}

/// Uniform cubic B-spline basis on `[0, 1]` and its first two derivatives.
pub(crate) fn bspline_basis(t: f64) -> ([f64; 4], [f64; 4], [f64; 4]) {
    let t2 = t * t;
    let t3 = t2 * t;
    let s = 1.0 - t;
    (
        [
            s * s * s / 6.0,
            (3.0 * t3 - 6.0 * t2 + 4.0) / 6.0,
            (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0) / 6.0,
            t3 / 6.0,
        ],
        [
            -0.5 * s * s,
            0.5 * (3.0 * t2 - 4.0 * t),
            0.5 * (-3.0 * t2 + 2.0 * t + 1.0),
            0.5 * t2,
        ],
        [s, 3.0 * t - 2.0, 1.0 - 3.0 * t, t],
    )
}

pub(crate) fn bspline_eval(p: &[[Point3; 4]; 4], st: [f64; 2]) -> SurfaceEval {
    let (bs, ds, dds) = bspline_basis(st[0]);
    let (bt, dt, ddt) = bspline_basis(st[1]);
    let mut e = SurfaceEval {
        point: Point3::ZERO,
        du: Vec3::ZERO,
        dv: Vec3::ZERO,
        duu: Vec3::ZERO,
        duv: Vec3::ZERO,
        dvv: Vec3::ZERO,
    };
    for i in 0..4 {
        for j in 0..4 {
            let q = p[i][j];
            e.point += q * (bs[i] * bt[j]);
            e.du += q * (ds[i] * bt[j]);
            e.dv += q * (bs[i] * dt[j]);
            e.duu += q * (dds[i] * bt[j]);
            e.duv += q * (ds[i] * dt[j]);
            e.dvv += q * (bs[i] * ddt[j]);
        }
    }
    e
}

// ----- end caps ------------------------------------------------------------------------

/// The vertex has an exact limit mask: smooth, infinitely sharp crease or corner, nothing
/// semi-sharp around it, not a dart.
pub(crate) fn exact_mask(loc: &Local, v: usize) -> bool {
    let lv = &loc.lv;
    if !loc.good(v) || !sharpness_regular(lv.vert_sharp[v]) {
        return false;
    }
    let (r, nfr) = lv.ring(v);
    if !lv.ring_edges[r]
        .iter()
        .all(|&e| sharpness_regular(lv.edge_sharp[e as usize]))
    {
        return false;
    }
    match lv.vert_rule[v] {
        Rule::Smooth => nfr != 2,
        Rule::Crease | Rule::Corner => true,
        Rule::Dart => false,
    }
}

struct CornerData {
    p: Point3,
    ep: Point3,
    em: Point3,
    rp: Vec3,
    rm: Vec3,
    /// Valence of a smooth corner; `None` for crease, corner and anything not usable.
    smooth: Option<usize>,
}

fn corner_data(loc: &Local, q: usize, k: usize) -> CornerData {
    use std::f64::consts::PI;
    let lv = &loc.lv;
    let pts = &loc.pts;
    let v = lv.face_verts[lv.face(q).start + k] as usize;
    let (r, nfr) = lv.ring(v);
    let m = r.len();
    let good = loc.good(v);
    let s = slot_of(lv, v, q, k).unwrap_or(0);
    let p = if good {
        lv.limit_one(v, pts)[0]
    } else {
        pts[v]
    };
    let e = |i: usize| pts[lv.other(lv.ring_edges[r.start + i % m], v)];
    let d = |i: usize| pts[lv.opposite_index(r.start + i % nfr.max(1)) as usize];
    let rule = lv.vert_rule[v];
    let quads = (0..nfr).all(|i| lv.face(lv.ring_faces[r.start + i] as usize).len() == 4);
    if good && !lv.vert_boundary[v] && matches!(rule, Rule::Smooth | Rule::Dart) && quads && m >= 3
    {
        // Loop–Schaefer / OpenSubdiv GregoryBasis points of a smooth corner.
        let n = m;
        let nf = n as f64;
        let f: Vec<Point3> = (0..n)
            .map(|i| (pts[v] * nf + e(i + 1) * 2.0 + e(i) * 2.0 + d(i)) / (nf + 5.0))
            .collect();
        let c = (2.0 * PI / nf).cos();
        let ef = 16.0 / (nf * (c + 5.0 + ((c + 9.0) * (c + 1.0)).sqrt()));
        let mut e0 = Vec3::ZERO;
        let mut e1 = Vec3::ZERO;
        for i in 0..n {
            let mid = (f[i] + f[(i + n - 1) % n]) * 0.5;
            let a = 2.0 * PI * i as f64 / nf;
            e0 += mid * a.cos();
            e1 += mid * a.sin();
        }
        e0 *= ef;
        e1 *= ef;
        let dir = |j: usize| {
            let a = 2.0 * PI * j as f64 / nf;
            e0 * a.cos() + e1 * a.sin()
        };
        let rr = |i: usize| (e(i + 1) - e(i + n - 1)) / 3.0 + (d(i) - d(i + n - 1)) / 6.0;
        return CornerData {
            p,
            ep: p + dir(s),
            em: p + dir(s + 1),
            rp: rr(s),
            rm: rr((s + 1) % n),
            smooth: Some(n),
        };
    }
    // Crease / corner / anything else: parametric derivatives along the face's two edges
    // from the sector of `q` (exact for the regular boundary and corner configurations).
    let sharp = |i: usize| lv.edge_sharp[lv.ring_edges[r.start + i % m] as usize] > 0.0;
    let mut a = s;
    let mut guard = 0;
    while !sharp(a) && guard < m {
        a = (a + m - 1) % m;
        guard += 1;
    }
    let mut b = (s + 1) % m;
    guard = 0;
    while !sharp(b) && guard < m {
        b = (b + 1) % m;
        guard += 1;
    }
    let mut ks = (b + m - a) % m;
    if ks == 0 {
        ks = m;
    }
    let pv = pts[v];
    let deriv = |j: usize| -> Vec3 {
        if !good || rule != Rule::Crease {
            return e(j) - pv;
        }
        let ta = (e(a) - e(b)) * 0.5;
        let tc = match ks {
            1 => (e(a) + e(b)) * 3.0 - pv * 6.0,
            2 => (e(a + 1) * 4.0 + d(a) + d(a + 1) - e(a) - e(b) - pv * 4.0) / 6.0,
            _ => {
                let kf = ks as f64;
                let th = PI / kf;
                let (st, ct) = th.sin_cos();
                let denom = 1.0 / (kf * (3.0 + ct));
                let rr = (ct + 1.0) / st;
                let mut acc = pv * (4.0 * rr * (ct - 1.0) * denom)
                    + (e(a) + e(b)) * (-rr * (1.0 + 2.0 * ct) * denom)
                    + d(a) * (st * denom);
                for i in 1..ks {
                    let si = (i as f64 * th).sin();
                    let sn = ((i + 1) as f64 * th).sin();
                    acc += e(a + i) * (4.0 * si * denom) + d(a + i) * ((si + sn) * denom);
                }
                acc
            }
        };
        let th = PI * ((j + m - a) % m) as f64 / ks as f64;
        ta * th.cos() + tc * th.sin()
    };
    CornerData {
        p,
        ep: p + deriv(s) / 3.0,
        em: p + deriv(s + 1) / 3.0,
        rp: Vec3::ZERO,
        rm: Vec3::ZERO,
        smooth: None,
    }
}

/// The 20 Gregory basis points of quad `q`: per corner `k`, `[p, e⁺, e⁻, f⁺, f⁻]` at
/// `5k..5k + 5` (`e⁺` towards corner `k + 1`, `e⁻` towards corner `k − 1`).
pub(crate) fn gregory(loc: &Local, q: usize) -> [Point3; 20] {
    use std::f64::consts::PI;
    let c: [CornerData; 4] = std::array::from_fn(|k| corner_data(loc, q, k));
    let cosn = |k: usize| c[k].smooth.map_or(0.0, |n| (2.0 * PI / n as f64).cos());
    let mut g = [Point3::ZERO; 20];
    for k in 0..4 {
        let next = (k + 1) % 4;
        let prev = (k + 3) % 4;
        let ck = &c[k];
        let (fp, fm) = if ck.smooth.is_some() {
            let (cn, cp, cs) = (cosn(next), cosn(prev), cosn(k));
            (
                (ck.p * cn + ck.ep * (3.0 - 2.0 * cs - cn) + c[next].em * (2.0 * cs) + ck.rp) / 3.0,
                (ck.p * cp + ck.em * (3.0 - 2.0 * cs - cp) + c[prev].ep * (2.0 * cs) - ck.rm) / 3.0,
            )
        } else {
            let f = ck.ep + ck.em - ck.p;
            (f, f)
        };
        g[5 * k..5 * k + 5].copy_from_slice(&[ck.p, ck.ep, ck.em, fp, fm]);
    }
    g
}

/// A Gregory interior point blended between `a` (weight `x/(x+y)`) and `b`, with its
/// derivatives in `(s, t)`; `x = x0 + xs·s + xt·t`, likewise `y`.
struct Blend {
    val: Point3,
    ds: Vec3,
    dt: Vec3,
    dss: Vec3,
    dst: Vec3,
    dtt: Vec3,
}

fn blend(a: Point3, b: Point3, x: (f64, f64, f64), y: (f64, f64, f64), st: [f64; 2]) -> Blend {
    let xv = x.0 + x.1 * st[0] + x.2 * st[1];
    let yv = y.0 + y.1 * st[0] + y.2 * st[1];
    let sum = xv + yv;
    if sum.abs() < 1e-14 {
        return Blend {
            val: (a + b) * 0.5,
            ds: Vec3::ZERO,
            dt: Vec3::ZERO,
            dss: Vec3::ZERO,
            dst: Vec3::ZERO,
            dtt: Vec3::ZERO,
        };
    }
    let w = xv / sum;
    let s2 = sum * sum;
    let s3 = s2 * sum;
    let (wx, wy) = (yv / s2, -xv / s2);
    let (wxx, wxy, wyy) = (-2.0 * yv / s3, (xv - yv) / s3, 2.0 * xv / s3);
    let (xs, xt, ys, yt) = (x.1, x.2, y.1, y.2);
    let ws = wx * xs + wy * ys;
    let wt = wx * xt + wy * yt;
    let wss = wxx * xs * xs + 2.0 * wxy * xs * ys + wyy * ys * ys;
    let wst = wxx * xs * xt + wxy * (xs * yt + xt * ys) + wyy * ys * yt;
    let wtt = wxx * xt * xt + 2.0 * wxy * xt * yt + wyy * yt * yt;
    let d = a - b;
    Blend {
        val: b + d * w,
        ds: d * ws,
        dt: d * wt,
        dss: d * wss,
        dst: d * wst,
        dtt: d * wtt,
    }
}

fn bernstein(t: f64) -> ([f64; 4], [f64; 4], [f64; 4]) {
    let s = 1.0 - t;
    (
        [s * s * s, 3.0 * t * s * s, 3.0 * t * t * s, t * t * t],
        [
            -3.0 * s * s,
            3.0 * s * (1.0 - 3.0 * t),
            3.0 * t * (2.0 - 3.0 * t),
            3.0 * t * t,
        ],
        [6.0 * s, 18.0 * t - 12.0, 6.0 - 18.0 * t, 6.0 * t],
    )
}

/// Evaluates a Gregory basis patch (points as [`gregory`] returns them).
pub(crate) fn gregory_eval(g: &[Point3; 20], st: [f64; 2]) -> SurfaceEval {
    let pt = |k: usize, i: usize| g[5 * k + i];
    let mut b = [[Point3::ZERO; 4]; 4];
    b[0][0] = pt(0, 0);
    b[1][0] = pt(0, 1);
    b[0][1] = pt(0, 2);
    b[3][0] = pt(1, 0);
    b[3][1] = pt(1, 1);
    b[2][0] = pt(1, 2);
    b[3][3] = pt(2, 0);
    b[2][3] = pt(2, 1);
    b[3][2] = pt(2, 2);
    b[0][3] = pt(3, 0);
    b[0][2] = pt(3, 1);
    b[1][3] = pt(3, 2);
    // Interior points: (grid cell, f⁺ weight variable x, f⁻ weight variable y).
    let interior = [
        (
            (1, 1),
            blend(pt(0, 3), pt(0, 4), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), st),
        ),
        (
            (2, 1),
            blend(pt(1, 3), pt(1, 4), (0.0, 0.0, 1.0), (1.0, -1.0, 0.0), st),
        ),
        (
            (2, 2),
            blend(pt(2, 3), pt(2, 4), (1.0, -1.0, 0.0), (1.0, 0.0, -1.0), st),
        ),
        (
            (1, 2),
            blend(pt(3, 3), pt(3, 4), (1.0, 0.0, -1.0), (0.0, 1.0, 0.0), st),
        ),
    ];
    let (bs, ds, dds) = bernstein(st[0]);
    let (bt, dt, ddt) = bernstein(st[1]);
    let mut e = SurfaceEval {
        point: Point3::ZERO,
        du: Vec3::ZERO,
        dv: Vec3::ZERO,
        duu: Vec3::ZERO,
        duv: Vec3::ZERO,
        dvv: Vec3::ZERO,
    };
    for i in 0..4 {
        for j in 0..4 {
            let q = b[i][j];
            e.point += q * (bs[i] * bt[j]);
            e.du += q * (ds[i] * bt[j]);
            e.dv += q * (bs[i] * dt[j]);
            e.duu += q * (dds[i] * bt[j]);
            e.duv += q * (ds[i] * dt[j]);
            e.dvv += q * (bs[i] * ddt[j]);
        }
    }
    for ((i, j), f) in &interior {
        let (i, j) = (*i, *j);
        e.point += f.val * (bs[i] * bt[j]);
        e.du += f.val * (ds[i] * bt[j]) + f.ds * (bs[i] * bt[j]);
        e.dv += f.val * (bs[i] * dt[j]) + f.dt * (bs[i] * bt[j]);
        e.duu += f.val * (dds[i] * bt[j]) + f.ds * (2.0 * ds[i] * bt[j]) + f.dss * (bs[i] * bt[j]);
        e.duv += f.val * (ds[i] * dt[j])
            + f.dt * (ds[i] * bt[j])
            + f.ds * (bs[i] * dt[j])
            + f.dst * (bs[i] * bt[j]);
        e.dvv += f.val * (bs[i] * ddt[j]) + f.dt * (2.0 * bs[i] * dt[j]) + f.dtt * (bs[i] * bt[j]);
    }
    e
}

/// Bounding box of the limit surface over face `q`: its control support (the vertices of the
/// faces around its corners; subdivision weights are non-negative, so the limit stays in
/// their convex hull).
pub(crate) fn support_box(loc: &Local, q: usize) -> Aabb3 {
    let lv = &loc.lv;
    let mut b = Aabb3::EMPTY;
    for c in lv.face(q) {
        let v = lv.face_verts[c] as usize;
        let (r, nfr) = lv.ring(v);
        for &f in &lv.ring_faces[r.start..r.start + nfr] {
            for &w in &lv.face_verts[lv.face(f as usize)] {
                b.include_point(loc.pts[w as usize]);
            }
        }
    }
    b
}

// ----- the table -----------------------------------------------------------------------

#[derive(Copy, Clone, Debug)]
pub(crate) enum Node {
    Inner([u32; 4]),
    Leaf(u32),
}

#[derive(Clone, Debug)]
pub(crate) enum Kind {
    Regular(Box<[[Point3; 4]; 4]>),
    EndCap(u32),
}

/// One leaf patch.
#[derive(Clone, Debug)]
pub(crate) struct Patch {
    pub face: FaceId,
    pub sub: u8,
    pub frame: Frame,
    /// `∂st/∂uv`.
    pub inv: Mat2,
    pub kind: Kind,
    pub bbox: Aabb3,
}

/// An irregular face at the isolation level.
#[derive(Clone, Debug)]
pub(crate) struct EndCap {
    pub local: Local,
    pub q: usize,
    pub gregory: [Point3; 20],
}

#[derive(Default)]
struct Subtree {
    nodes: Vec<Node>,
    patches: Vec<Patch>,
    endcaps: Vec<EndCap>,
    roots: Vec<u32>,
}

/// Exact evaluation (S09 FRM-15): feature-adaptive patches, Gregory end caps.
///
/// Immutable after [`PatchTable::build`]; `Send + Sync`. See the module docs for the
/// parameter conventions.
#[derive(Clone, Debug)]
pub struct PatchTable {
    pub(crate) level: u8,
    pub(crate) opts: SubdOptions,
    /// First slot in `roots` of each cage face (indexed by `FaceId.0`; `NONE` for unused
    /// ids), and its number of sub-domains.
    pub(crate) root_start: Vec<u32>,
    pub(crate) root_count: Vec<u8>,
    /// Root node of each (face, sub).
    pub(crate) roots: Vec<u32>,
    pub(crate) nodes: Vec<Node>,
    pub(crate) patches: Vec<Patch>,
    pub(crate) endcaps: Vec<EndCap>,
    pub(crate) bvh: super::query::Bvh,
}

struct Builder {
    level: u8,
    opts: SubdOptions,
}

impl Builder {
    fn node(
        &self,
        loc: &Local,
        q: usize,
        (face, sub): (FaceId, u8),
        frame: Frame,
        depth: u8,
        out: &mut Subtree,
    ) -> u32 {
        if let Some(g) = regular_grid(loc, q) {
            let cps = grid_points(&g, &loc.pts);
            let bbox = Aabb3::from_points(cps.iter().flatten().copied());
            return self.leaf(out, face, sub, frame, Kind::Regular(Box::new(cps)), bbox);
        }
        let (local, nq) = loc.extract(q, RINGS);
        if depth >= self.level {
            let bbox = support_box(&local, nq);
            let gregory = gregory(&local, nq);
            let ei = out.endcaps.len() as u32;
            out.endcaps.push(EndCap {
                local,
                q: nq,
                gregory,
            });
            return self.leaf(out, face, sub, frame, Kind::EndCap(ei), bbox);
        }
        let child = local.refine(&self.opts);
        let id = out.nodes.len();
        out.nodes.push(Node::Inner([0; 4]));
        let mut ch = [0u32; 4];
        for (j, c) in ch.iter_mut().enumerate() {
            let cq = local.lv.face_off[nq] as usize + j;
            *c = self.node(&child, cq, (face, sub), frame.child(j), depth + 1, out);
        }
        out.nodes[id] = Node::Inner(ch);
        id as u32
    }

    fn leaf(
        &self,
        out: &mut Subtree,
        face: FaceId,
        sub: u8,
        frame: Frame,
        kind: Kind,
        bbox: Aabb3,
    ) -> u32 {
        let pi = out.patches.len() as u32;
        out.patches.push(Patch {
            face,
            sub,
            frame,
            inv: frame.inverse(),
            kind,
            bbox,
        });
        let id = out.nodes.len() as u32;
        out.nodes.push(Node::Leaf(pi));
        id
    }

    fn root(&self, global: &Local, f: usize) -> Subtree {
        let mut out = Subtree::default();
        let lv = &global.lv;
        let face = FaceId(lv.face_root[f]);
        if lv.face(f).len() == 4 {
            let r = self.node(global, f, (face, 0), Frame::ROOT, 0, &mut out);
            out.roots.push(r);
        } else {
            let (local, nq) = global.extract(f, RINGS);
            let child = local.refine(&self.opts);
            for j in 0..lv.face(f).len() {
                let cq = local.lv.face_off[nq] as usize + j;
                let r = self.node(&child, cq, (face, j as u8), Frame::ROOT, 1, &mut out);
                out.roots.push(r);
            }
        }
        out
    }
}

impl PatchTable {
    /// Builds the table: feature-adaptive refinement around irregular features down to
    /// `isolation_level` (clamped to `1..=10`; [`DEFAULT_ISOLATION_LEVEL`] is 6), Gregory end
    /// caps below. Root faces are processed in parallel; the result does not depend on the
    /// thread count.
    pub fn build(cage: &SubdCage, isolation_level: u8) -> PatchTable {
        let level = isolation_level.clamp(1, MAX_ISOLATION_LEVEL);
        let (lv, pts) = Level::from_cage(cage);
        let global = Local::full(lv, pts);
        let b = Builder {
            level,
            opts: cage.opts,
        };
        let nf = global.lv.num_faces();
        let subtrees: Vec<Subtree> = (0..nf)
            .into_par_iter()
            .with_min_len(16)
            .map(|f| b.root(&global, f))
            .collect();
        let mut root_start = vec![NONE; cage.faces.len()];
        let mut root_count = vec![0u8; cage.faces.len()];
        let mut nodes = Vec::new();
        let mut patches = Vec::new();
        let mut endcaps = Vec::new();
        let mut roots = Vec::new();
        for (f, st) in subtrees.into_iter().enumerate() {
            let (no, po, eo) = (
                nodes.len() as u32,
                patches.len() as u32,
                endcaps.len() as u32,
            );
            let fid = global.lv.face_root[f] as usize;
            root_start[fid] = roots.len() as u32;
            root_count[fid] = st.roots.len() as u8;
            roots.extend(st.roots.iter().map(|r| r + no));
            nodes.extend(st.nodes.into_iter().map(|n| match n {
                Node::Inner(c) => Node::Inner(c.map(|x| x + no)),
                Node::Leaf(p) => Node::Leaf(p + po),
            }));
            patches.extend(st.patches.into_iter().map(|mut p| {
                if let Kind::EndCap(e) = &mut p.kind {
                    *e += eo;
                }
                p
            }));
            endcaps.extend(st.endcaps);
        }
        let bvh = super::query::Bvh::build(&patches);
        PatchTable {
            level,
            opts: cage.opts,
            root_start,
            root_count,
            roots,
            nodes,
            patches,
            endcaps,
            bvh,
        }
    }

    /// The isolation level the table was built with.
    pub fn isolation_level(&self) -> u8 {
        self.level
    }

    /// Number of leaf patches (B-spline patches and end caps).
    pub fn patch_count(&self) -> usize {
        self.patches.len()
    }

    /// Number of Gregory end caps.
    pub fn end_cap_count(&self) -> usize {
        self.endcaps.len()
    }

    /// Root node of `(face, sub)`. Panics if the face is not in the cage or `sub` is out of
    /// range.
    fn root(&self, face: FaceId, sub: u8) -> u32 {
        let fi = face.0 as usize;
        let start = self.root_start.get(fi).copied().unwrap_or(NONE);
        assert!(
            start != NONE,
            "PatchTable::eval: {face:?} is not a face of the cage"
        );
        assert!(
            sub < self.root_count[fi],
            "PatchTable::eval: sub-domain {sub} out of range for {face:?}"
        );
        self.roots[start as usize + usize::from(sub)]
    }

    /// Number of sub-domains of root face `face` (1 for a quad, `n` for an n-gon; 0 if the
    /// face is not in the cage).
    pub(crate) fn sub_count(&self, face: FaceId) -> u8 {
        let fi = face.0 as usize;
        if self.root_start.get(fi).copied().unwrap_or(NONE) == NONE {
            0
        } else {
            self.root_count[fi]
        }
    }

    /// Every leaf of `(face, sub)` as an axis-aligned square of its `uv` domain: `(min corner,
    /// side length, is an end cap)`, in quadtree order (FRM-06 conversion).
    pub(crate) fn leaf_squares(&self, face: FaceId, sub: u8) -> Vec<([f64; 2], f64, bool)> {
        let mut out = Vec::new();
        let mut stack = vec![self.root(face, sub)];
        while let Some(n) = stack.pop() {
            match self.nodes[n as usize] {
                Node::Inner(ch) => stack.extend(ch.iter().rev()),
                Node::Leaf(p) => {
                    let pa = &self.patches[p as usize];
                    let fr = pa.frame;
                    let cs = [0, 1, 2, 3].map(|k| fr.corner(k));
                    let lo = [
                        cs.iter().map(|c| c[0]).fold(f64::INFINITY, f64::min),
                        cs.iter().map(|c| c[1]).fold(f64::INFINITY, f64::min),
                    ];
                    let size = fr.u[0].abs() + fr.u[1].abs();
                    out.push((lo, size, matches!(pa.kind, Kind::EndCap(_))));
                }
            }
        }
        out
    }

    /// Leaf patch containing `uv` of `(face, sub)` and the parameter in it.
    pub(crate) fn locate(&self, face: FaceId, sub: u8, uv: [f64; 2]) -> (usize, [f64; 2]) {
        let mut st = [uv[0].clamp(0.0, 1.0), uv[1].clamp(0.0, 1.0)];
        let mut node = self.root(face, sub);
        loop {
            match self.nodes[node as usize] {
                Node::Inner(ch) => {
                    let j = child_of(st);
                    st = child_st(j, st);
                    node = ch[j];
                }
                Node::Leaf(p) => return (p as usize, st),
            }
        }
    }

    /// Limit position and first and second derivatives at `uv` of root face `face` (for an
    /// n-gon, of its sub-domain `sub`; `sub` must be 0 for quads). `uv` is clamped to `[0, 1]²`. Panics if `face` is not a face of the cage or `sub` is out of
    /// range.
    pub fn eval(&self, face: FaceId, sub: u8, uv: [f64; 2]) -> SurfaceEval {
        let (p, st) = self.locate(face, sub, uv);
        chain(self.eval_patch(p, st, true), &self.patches[p].inv)
    }

    /// Like [`PatchTable::eval`] but with the Gregory end caps used as they are (no further
    /// refinement inside them): the plain OpenSubdiv-style result, for accuracy reports.
    #[cfg(test)]
    pub(crate) fn eval_gregory_only(&self, face: FaceId, sub: u8, uv: [f64; 2]) -> SurfaceEval {
        let (p, st) = self.locate(face, sub, uv);
        chain(self.eval_patch(p, st, false), &self.patches[p].inv)
    }

    /// Evaluation in patch `p`'s own parameter `st`.
    pub(crate) fn eval_patch(&self, p: usize, st: [f64; 2], exact: bool) -> SurfaceEval {
        match &self.patches[p].kind {
            Kind::Regular(cp) => bspline_eval(cp, st),
            Kind::EndCap(e) => {
                let ec = &self.endcaps[*e as usize];
                if exact {
                    self.eval_end_cap(ec, st)
                } else {
                    gregory_eval(&ec.gregory, st)
                }
            }
        }
    }

    fn eval_end_cap(&self, ec: &EndCap, st0: [f64; 2]) -> SurfaceEval {
        let lv = &ec.local.lv;
        let corner = match (st0[0], st0[1]) {
            (0.0, 0.0) => Some(0),
            (1.0, 0.0) => Some(1),
            (1.0, 1.0) => Some(2),
            (0.0, 1.0) => Some(3),
            _ => None,
        };
        if let Some(k) = corner
            && !corner_regular(&ec.local, ec.q, k)
        {
            let mut e = gregory_eval(&ec.gregory, st0);
            let v = lv.face_verts[lv.face(ec.q).start + k] as usize;
            e.point = self.corner_limit(&ec.local, ec.q, k, v);
            return e;
        }
        let mut owned: Option<Local> = None;
        let mut q = ec.q;
        let mut st = st0;
        let mut m = IDENTITY;
        for _ in 0..EXTRA_DEPTH {
            let loc = owned.as_ref().unwrap_or(&ec.local);
            let child = loc.refine(&self.opts);
            let j = child_of(st);
            st = child_st(j, st);
            m = mul(&CHILD_JAC[j], &m);
            let cq = loc.lv.face_off[q] as usize + j;
            if let Some(g) = regular_grid(&child, cq) {
                return chain(bspline_eval(&grid_points(&g, &child.pts), st), &m);
            }
            let (sub, nq) = child.extract(cq, RINGS);
            owned = Some(sub);
            q = nq;
        }
        let loc = owned.as_ref().unwrap_or(&ec.local);
        chain(gregory_eval(&gregory(loc, q), st), &m)
    }

    /// Limit position of corner `k` of face `q`: the limit mask where it is exact, else the
    /// mask after refining towards the corner until it is (or [`EXTRA_DEPTH`] levels).
    fn corner_limit(&self, loc: &Local, q: usize, k: usize, v: usize) -> Point3 {
        if exact_mask(loc, v) {
            return loc.lv.limit_one(v, &loc.pts)[0];
        }
        let mut cur = loc.extract(q, RINGS);
        let mut k = k;
        for _ in 0..EXTRA_DEPTH {
            let child = cur.0.refine(&self.opts);
            let cq = cur.0.lv.face_off[cur.1] as usize + k;
            k = 0;
            let (sub, nq) = child.extract(cq, RINGS);
            let cv = sub.lv.face_verts[sub.lv.face(nq).start] as usize;
            if exact_mask(&sub, cv) {
                return sub.lv.limit_one(cv, &sub.pts)[0];
            }
            cur = (sub, nq);
        }
        let cv = cur.0.lv.face_verts[cur.0.lv.face(cur.1).start] as usize;
        cur.0.lv.limit_one(cv, &cur.0.pts)[0]
    }
}

#[cfg(test)]
mod tests;
