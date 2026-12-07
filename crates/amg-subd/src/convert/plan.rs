//! Which patches the conversion makes and how they meet (FRM-06).
//!
//! A *domain* is one output patch: a square of a patch-table root `(face, sub)` domain (the
//! whole of it, or a quarter when it has two or more extraordinary corners), with a rotation
//! that puts its extraordinary corner (if any) at the patch's `(0, 0)`. A corner is
//! extraordinary when the patch table needed an end cap there (FRM-15: smooth valence ≠ 4,
//! irregular creases, darts, n-gon centres, …). All domains around one extraordinary point form
//! a *group* that shares the corner-cell size in edge units.

use std::collections::{BTreeMap, HashMap};

use amg_brep::geom::Tag;
use rayon::prelude::*;

use super::{SPLIT_SUB_BASE, edge_tag, inner_edge_tag};
use crate::SHARPNESS_INFINITE;
use crate::cage::{FaceId, SubdCage, VertId};
use crate::eval::PatchTable;

/// Smallest corner cell is `2^-MAX_EV_LEVEL` of a patch side (also the number of refinement
/// rounds of a G1 conversion).
pub(crate) const MAX_EV_LEVEL: u8 = 6;

/// Corners of the unit square, CCW from `(0, 0)`.
pub(crate) const CORNER: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

/// Exact-float tolerance for dyadic parameter comparisons.
const EPS: f64 = 1e-12;

/// Placement of a patch in its root `(face, sub)` domain.
#[derive(Clone, Debug)]
pub(crate) struct DomainMap {
    /// Root cage face.
    pub face: FaceId,
    /// Patch-table sub-domain (n-gon corner; 0 for quads).
    pub root_sub: u8,
    /// Number of vertices of the root face.
    pub n: u8,
    /// Lower corner of the domain square in the root domain's `uv`.
    pub origin: [f64; 2],
    /// Side length of the square in the root domain's `uv`.
    pub size: f64,
    /// Corner of the square (CCW index) at the patch's `(0, 0)`.
    pub rot: u8,
    /// Corner cell size `[0, h]²` in patch parameters; 0 for exact patches.
    pub h: f64,
}

impl DomainMap {
    /// Patch parameter → position in the unit square of the domain.
    pub fn rel(&self, st: [f64; 2]) -> [f64; 2] {
        let [s, t] = st;
        match self.rot {
            0 => [s, t],
            1 => [1.0 - t, s],
            2 => [1.0 - s, 1.0 - t],
            _ => [t, 1.0 - s],
        }
    }

    /// Patch parameter → root-domain `uv`.
    pub fn uv(&self, st: [f64; 2]) -> [f64; 2] {
        let r = self.rel(st);
        [
            self.origin[0] + self.size * r[0],
            self.origin[1] + self.size * r[1],
        ]
    }

    /// Root-domain `uv` → patch parameter (inverse of [`DomainMap::uv`]).
    pub fn local(&self, uv: [f64; 2]) -> [f64; 2] {
        let x = (uv[0] - self.origin[0]) / self.size;
        let y = (uv[1] - self.origin[1]) / self.size;
        let st = match self.rot {
            0 => [x, y],
            1 => [y, 1.0 - x],
            2 => [1.0 - x, 1.0 - y],
            _ => [1.0 - y, x],
        };
        [st[0].clamp(0.0, 1.0), st[1].clamp(0.0, 1.0)]
    }

    /// `uv` lies in the domain square (closed, with a tiny tolerance).
    pub fn contains(&self, uv: [f64; 2]) -> bool {
        (0..2).all(|i| uv[i] >= self.origin[i] - EPS && uv[i] <= self.origin[i] + self.size + EPS)
    }

    /// Root side (0: `v = 0`, 1: `u = 1`, 2: `v = 1`, 3: `u = 0`) that patch side `k` lies on.
    pub fn root_side(&self, k: usize) -> Option<usize> {
        let a = self.uv(CORNER[k]);
        let b = self.uv(CORNER[(k + 1) % 4]);
        let on = |i: usize, x: f64| (a[i] - x).abs() < EPS && (b[i] - x).abs() < EPS;
        if on(1, 0.0) {
            Some(0)
        } else if on(0, 1.0) {
            Some(1)
        } else if on(1, 1.0) {
            Some(2)
        } else if on(0, 0.0) {
            Some(3)
        } else {
            None
        }
    }
}

/// Identity of an extraordinary point.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum EvKey {
    /// A cage vertex.
    Vert(VertId),
    /// The centre of an n-gon.
    Centre(FaceId),
    /// Anything else (not shared with another root domain).
    Other(FaceId, u8, u64, u64),
}

/// One output patch.
#[derive(Clone, Debug)]
pub(crate) struct Domain {
    pub map: DomainMap,
    /// Sub-index of the face tag.
    pub tag_sub: u8,
    /// The extraordinary point at the patch's `(0, 0)`.
    pub ev: Option<EvKey>,
    /// Leaves of the patch table inside the domain, in patch parameters: `(min, size)`.
    pub leaves: Vec<([f64; 2], f64)>,
    /// Side length of the domain in edge units (1 for a cage quad).
    pub scale: f64,
    /// Smallest corner level this domain alone needs (0 when exact).
    pub own_level: u8,
}

impl Domain {
    /// Depth of the patch table's quadtree in the domain (0: a single polynomial).
    pub fn depth(&self) -> u8 {
        self.leaves
            .iter()
            .map(|(_, s)| level_of(*s))
            .max()
            .unwrap_or(0)
    }
}

/// The domains around one extraordinary point.
#[derive(Clone, Debug)]
pub(crate) struct Group {
    pub domains: Vec<usize>,
    /// Corner-cell size in edge units.
    pub r: f64,
}

/// Every patch of a conversion.
pub(crate) struct Plan {
    pub domains: Vec<Domain>,
    pub groups: Vec<Group>,
    by_root: HashMap<(u32, u8), Vec<usize>>,
}

impl Plan {
    pub fn new(cage: &SubdCage, table: &PatchTable) -> Plan {
        let faces: Vec<FaceId> = cage.faces().collect();
        let per_face: Vec<Vec<Domain>> = faces
            .par_iter()
            .with_min_len(16)
            .map(|&f| {
                let n = u8::try_from(cage.face_vertices(f).len()).unwrap_or(u8::MAX);
                (0..table.sub_count(f))
                    .flat_map(|sub| plan_root(cage, table, f, sub, n))
                    .collect()
            })
            .collect();
        let mut domains: Vec<Domain> = per_face.into_iter().flatten().collect();
        let mut keyed: BTreeMap<EvKey, Vec<usize>> = BTreeMap::new();
        for (i, d) in domains.iter().enumerate() {
            if let Some(k) = &d.ev {
                keyed.entry(k.clone()).or_default().push(i);
            }
        }
        let groups: Vec<Group> = keyed
            .into_values()
            .map(|ds| {
                let r = ds
                    .iter()
                    .map(|&i| domains[i].scale * pow2(domains[i].own_level))
                    .fold(f64::INFINITY, f64::min);
                Group { domains: ds, r }
            })
            .collect();
        for g in &groups {
            for &i in &g.domains {
                domains[i].map.h = g.r / domains[i].scale;
            }
        }
        let mut by_root: HashMap<(u32, u8), Vec<usize>> = HashMap::new();
        for (i, d) in domains.iter().enumerate() {
            by_root
                .entry((d.map.face.0, d.map.root_sub))
                .or_default()
                .push(i);
        }
        Plan {
            domains,
            groups,
            by_root,
        }
    }

    /// Halves the corner cell of group `gi`; false when it is already at [`MAX_EV_LEVEL`].
    pub fn refine_group(&mut self, gi: usize) -> bool {
        let g = &mut self.groups[gi];
        let r = g.r * 0.5;
        if g.domains
            .iter()
            .any(|&i| r / self.domains[i].scale < pow2(MAX_EV_LEVEL) * (1.0 - EPS))
        {
            return false;
        }
        g.r = r;
        for &i in &g.domains {
            self.domains[i].map.h = r / self.domains[i].scale;
        }
        true
    }

    /// The domain of root `(face, sub)` containing `uv`, other than `exclude`.
    pub fn locate(
        &self,
        face: FaceId,
        sub: u8,
        uv: [f64; 2],
        exclude: Option<usize>,
    ) -> Option<usize> {
        self.by_root
            .get(&(face.0, sub))?
            .iter()
            .copied()
            .find(|&i| Some(i) != exclude && self.domains[i].map.contains(uv))
    }
}

/// `2^-level`.
pub(crate) fn pow2(level: u8) -> f64 {
    0.5f64.powi(i32::from(level))
}

/// The domains of root `(face, sub)`: the whole square, or its four quarters when two or more
/// of its corners are extraordinary.
fn plan_root(cage: &SubdCage, table: &PatchTable, face: FaceId, sub: u8, n: u8) -> Vec<Domain> {
    let leaves = table.leaf_squares(face, sub);
    let irregular = |o: [f64; 2], size: f64| -> Vec<usize> {
        (0..4)
            .filter(|&k| {
                let p = [o[0] + size * CORNER[k][0], o[1] + size * CORNER[k][1]];
                leaves.iter().any(|(lo, s, cap)| {
                    *cap && inside(*lo, *s, o, size)
                        && (0..2).all(|i| p[i] >= lo[i] - EPS && p[i] <= lo[i] + s + EPS)
                })
            })
            .collect()
    };
    let root = irregular([0.0, 0.0], 1.0);
    if root.len() < 2 {
        return vec![domain(
            cage,
            &leaves,
            (face, sub, n),
            [0.0, 0.0],
            1.0,
            root.first().copied(),
            sub,
        )];
    }
    let base = if n == 4 {
        SPLIT_SUB_BASE
    } else {
        SPLIT_SUB_BASE.saturating_add(sub.saturating_mul(4))
    };
    (0..4u8)
        .map(|c| {
            let o = [0.5 * CORNER[c as usize][0], 0.5 * CORNER[c as usize][1]];
            let irr = irregular(o, 0.5);
            domain(
                cage,
                &leaves,
                (face, sub, n),
                o,
                0.5,
                irr.first().copied(),
                base.saturating_add(c),
            )
        })
        .collect()
}

/// Leaf square `(lo, s)` lies inside the square `(o, size)`.
fn inside(lo: [f64; 2], s: f64, o: [f64; 2], size: f64) -> bool {
    (0..2).all(|i| lo[i] >= o[i] - EPS && lo[i] + s <= o[i] + size + EPS)
}

fn domain(
    cage: &SubdCage,
    leaves: &[([f64; 2], f64, bool)],
    (face, sub, n): (FaceId, u8, u8),
    origin: [f64; 2],
    size: f64,
    ev_corner: Option<usize>,
    tag_sub: u8,
) -> Domain {
    let map = DomainMap {
        face,
        root_sub: sub,
        n,
        origin,
        size,
        rot: ev_corner.map_or(0, |k| k as u8),
        h: 0.0,
    };
    let local: Vec<([f64; 2], f64)> = leaves
        .iter()
        .filter(|(lo, s, _)| inside(*lo, *s, origin, size))
        .map(|(lo, s, _)| {
            let a = map.local(*lo);
            let b = map.local([lo[0] + s, lo[1] + s]);
            ([a[0].min(b[0]), a[1].min(b[1])], s / size)
        })
        .collect();
    let ev = ev_corner.map(|k| {
        let p = [
            origin[0] + size * CORNER[k][0],
            origin[1] + size * CORNER[k][1],
        ];
        ev_key(cage, face, sub, n, p)
    });
    let own_level = if ev.is_some() { own_level(&local) } else { 0 };
    Domain {
        map,
        tag_sub,
        ev,
        leaves: local,
        scale: size * if n == 4 { 1.0 } else { 0.5 },
        own_level,
    }
}

/// Smallest `g ≥ 1` such that every leaf outside the corner cell `[0, 2^-g]²` has a side of at
/// least `2^-g`: the cells outside the corner are then single polynomials.
fn own_level(leaves: &[([f64; 2], f64)]) -> u8 {
    let mut g = 1u8;
    loop {
        let h = pow2(g);
        let deepest = leaves
            .iter()
            .filter(|(lo, s)| !(lo[0] + s <= h + EPS && lo[1] + s <= h + EPS))
            .map(|(_, s)| level_of(*s))
            .max()
            .unwrap_or(0);
        if deepest > g && g < MAX_EV_LEVEL {
            g = deepest.min(MAX_EV_LEVEL);
        } else {
            return g;
        }
    }
}

/// `-log2(s)` of a dyadic size.
fn level_of(s: f64) -> u8 {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "dyadic sizes 2^-k, k ≤ 64"
    )]
    let k = (-s.log2()).round().clamp(0.0, 64.0) as u8;
    k
}

fn ev_key(cage: &SubdCage, face: FaceId, sub: u8, n: u8, p: [f64; 2]) -> EvKey {
    let at = |q: [f64; 2]| (p[0] - q[0]).abs() < EPS && (p[1] - q[1]).abs() < EPS;
    let fv = cage.face_vertices(face);
    if n == 4 {
        if let Some(k) = (0..4).find(|&k| at(CORNER[k])) {
            return EvKey::Vert(fv[k]);
        }
    } else if at([0.0, 0.0]) {
        return EvKey::Vert(fv[sub as usize]);
    } else if at([1.0, 1.0]) {
        return EvKey::Centre(face);
    }
    EvKey::Other(face, sub, p[0].to_bits(), p[1].to_bits())
}

/// Where a point on the boundary of a root domain continues.
pub(crate) enum Cross {
    /// Across a smooth or semi-sharp edge: the root `(face, sub, uv)` on the other side.
    Smooth(FaceId, u8, [f64; 2]),
    /// A boundary or infinitely sharp edge (G0, not measured).
    Sharp,
}

/// Point at `t` along edge `k` of `face` (from vertex `k` to `k + 1`): the root `(sub, uv)`.
pub(crate) fn face_edge_point(n: usize, k: usize, t: f64) -> (u8, [f64; 2]) {
    if n == 4 {
        let a = CORNER[k % 4];
        let b = CORNER[(k + 1) % 4];
        (0, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
    } else if t <= 0.5 {
        (sub_u8(k), [2.0 * t, 0.0])
    } else {
        (sub_u8((k + 1) % n), [0.0, 2.0 * (1.0 - t)])
    }
}

fn sub_u8(k: usize) -> u8 {
    u8::try_from(k).unwrap_or(u8::MAX)
}

/// The cage edge (local index in `face`) and the parameter along it (from vertex `k`) of a
/// point on root side `r` of `(face, sub)`; `None` for a side inside an n-gon.
pub(crate) fn root_side_edge(n: usize, sub: u8, r: usize, uv: [f64; 2]) -> Option<(usize, f64)> {
    if n == 4 {
        let t = match r {
            0 => uv[0],
            1 => uv[1],
            2 => 1.0 - uv[0],
            _ => 1.0 - uv[1],
        };
        return Some((r, t));
    }
    let j = sub as usize;
    match r {
        0 => Some((j, uv[0] * 0.5)),
        3 => Some(((j + n - 1) % n, 1.0 - uv[1] * 0.5)),
        _ => None,
    }
}

/// Crossing of root side `r` of `(face, sub)` at `uv`.
pub(crate) fn cross(cage: &SubdCage, face: FaceId, sub: u8, r: usize, uv: [f64; 2]) -> Cross {
    let n = cage.face_vertices(face).len();
    if let Some((k, t)) = root_side_edge(n, sub, r, uv) {
        let e = cage.face_edges(face)[k];
        if cage.edge_sharpness(e) >= SHARPNESS_INFINITE {
            return Cross::Sharp;
        }
        let [a, b] = cage.edge_faces(e);
        let other = match (a, b) {
            (Some(a), Some(b)) => {
                if a == face {
                    b
                } else {
                    a
                }
            }
            _ => return Cross::Sharp,
        };
        let Some(k2) = cage.face_edges(other).iter().position(|&x| x == e) else {
            return Cross::Sharp;
        };
        let n2 = cage.face_vertices(other).len();
        let (s2, uv2) = face_edge_point(n2, k2, 1.0 - t);
        return Cross::Smooth(other, s2, uv2);
    }
    let j = sub as usize;
    if r == 1 {
        Cross::Smooth(face, sub_u8((j + 1) % n), [uv[1], 1.0])
    } else {
        Cross::Smooth(face, sub_u8((j + n - 1) % n), [1.0, uv[0]])
    }
}

/// Segment code of a parameter range (see [`super::edge_tag`]).
fn segment(a: f64, b: f64) -> u8 {
    let (lo, hi) = (a.min(b), a.max(b));
    let q = |x: f64, y: f64| (x - y).abs() < 1e-9;
    if q(lo, 0.0) && q(hi, 1.0) {
        0
    } else if q(lo, 0.0) && q(hi, 0.5) {
        1
    } else if q(lo, 0.5) && q(hi, 1.0) {
        2
    } else if q(hi - lo, 0.25) {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "quarter index 0..=3"
        )]
        let i = (lo * 4.0).round().clamp(0.0, 3.0) as u8;
        3 + i
    } else {
        15
    }
}

/// Tags of the four patch sides (see [`super::PatchSurface::edge_tags`]).
pub(crate) fn side_tags(cage: &SubdCage, m: &DomainMap) -> [Tag; 4] {
    let n = usize::from(m.n);
    std::array::from_fn(|k| {
        let a = m.uv(CORNER[k]);
        let b = m.uv(CORNER[(k + 1) % 4]);
        if let Some(r) = m.root_side(k) {
            if let (Some((ek, ta)), Some((_, tb))) = (
                root_side_edge(n, m.root_sub, r, a),
                root_side_edge(n, m.root_sub, r, b),
            ) {
                let e = cage.face_edges(m.face)[ek];
                let fv = cage.face_vertices(m.face)[ek];
                let forward = cage.edge_vertices(e)[0] == fv;
                let (ta, tb) = if forward {
                    (ta, tb)
                } else {
                    (1.0 - ta, 1.0 - tb)
                };
                return edge_tag(e, segment(ta, tb));
            }
            // A side inside an n-gon: the line from the midpoint of edge `line` to the centre.
            let j = usize::from(m.root_sub);
            let (line, ta, tb) = if r == 1 {
                (j, a[1], b[1])
            } else {
                ((j + n - 1) % n, a[0], b[0])
            };
            return inner_edge_tag(m.face, sub_u8(line % 128), segment(ta, tb));
        }
        // A split line of a quartered domain.
        let d = u8::from((a[0] - b[0]).abs() > EPS);
        let (ta, tb) = if d == 0 { (a[1], b[1]) } else { (a[0], b[0]) };
        let line = 128u8
            .saturating_add(m.root_sub.saturating_mul(2))
            .saturating_add(d);
        inner_edge_tag(m.face, line, segment(ta, tb))
    })
}
