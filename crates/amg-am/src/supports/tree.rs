//! Tip fitting and the downward tree sweep (module docs steps 2–3).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use amg_core::glam::{DVec2, DVec3};
use amg_core::{Aabb3, Dir3, Ray3};
use amg_jobs::JobCtx;
use amg_mesh::FaceId;
use rayon::prelude::*;

use super::geom::{seg_tri_dist2, tri_tri_dist2};
use super::mesh::{frustum_tris, sphere_tris};
use super::points::Sample;
use super::{
    DODGE_DIRECTIONS, Foot, MAX_DODGES, MERGE_TRIES, Part, PointKind, SupportPoint, TreeNode,
    TreeOpts, Unsupported, UnsupportedPoint,
};
use crate::AmError;

/// Smallest vertical step of a branch that did not merge, × spacing.
const STEP: f64 = 0.5;
/// Tips are kept at least this fraction of the contact gap away from every part triangle.
const TIP_MARGIN: f64 = 0.5;
/// Relative shrink of the branch angle used for construction, so rounding never exceeds it.
const ANGLE_SHRINK: f64 = 1.0 - 1e-9;

/// Result of the sweep.
pub(crate) struct Built {
    pub(crate) points: Vec<SupportPoint>,
    pub(crate) unsupported: Vec<UnsupportedPoint>,
    pub(crate) nodes: Vec<TreeNode>,
    pub(crate) merges: usize,
}

impl Part {
    fn tri(&self, f: FaceId) -> [DVec3; 3] {
        self.spatial.mesh().triangle(f)
    }

    /// No part triangle within `r` of segment `pq`.
    pub(crate) fn capsule_clear(&self, p: DVec3, q: DVec3, r: f64, buf: &mut Vec<FaceId>) -> bool {
        buf.clear();
        let b = Aabb3 {
            min: p.min(q) - DVec3::splat(r),
            max: p.max(q) + DVec3::splat(r),
        };
        self.spatial.faces_in_aabb(&b, buf);
        let r2 = r * r;
        buf.iter().all(|&f| seg_tri_dist2(p, q, self.tri(f)) >= r2)
    }

    /// No part triangle within `gap` of any of `tris`.
    pub(crate) fn tris_clear(&self, tris: &[[DVec3; 3]], gap: f64, buf: &mut Vec<FaceId>) -> bool {
        let Some(first) = tris.first() else {
            return true;
        };
        let mut lo = first[0];
        let mut hi = first[0];
        for t in tris {
            for p in t {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        buf.clear();
        self.spatial.faces_in_aabb(
            &Aabb3 {
                min: lo - DVec3::splat(gap),
                max: hi + DVec3::splat(gap),
            },
            buf,
        );
        let g2 = gap * gap;
        buf.iter().all(|&f| {
            let pt = self.tri(f);
            tris.iter().all(|t| tri_tri_dist2(*t, pt) >= g2)
        })
    }

    /// Nothing of the part within `r` of `p`.
    fn ball_clear(&self, p: DVec3, r: f64) -> bool {
        self.spatial.closest_point(p, r).is_none()
    }
}

/// A face a branch can stand on, below a node.
struct Landing {
    face: FaceId,
    at: DVec3,
    normal: DVec3,
    foot: DVec3,
}

/// A fitted tip: its axis, lower end and whether it reaches the ground directly.
struct Tip {
    axis: DVec3,
    node: DVec3,
    radius: f64,
    direct: bool,
}

/// Fits a contact tip to `s`: along the face normal, else straight down, full length, else
/// half length; a point too close to the ground gets one tip (or a thin pin) straight onto it.
fn fit_tip(
    part: &Part,
    s: &Sample,
    o: &TreeOpts,
    ground: f64,
    buf: &mut Vec<FaceId>,
) -> Option<Tip> {
    let gb = ground + o.base_height;
    let mut axes = vec![s.normal];
    if (s.normal - DVec3::NEG_Z).length_squared() > 1e-18 {
        axes.push(DVec3::NEG_Z);
    }
    let margin = TIP_MARGIN * o.contact_gap;
    let short = (0.5 * o.tip_length).max(o.branch_radius + o.contact_gap);
    // Next to walls a thin branch (the tip radius) may fit where a full one does not.
    for r in [o.branch_radius, o.tip_radius] {
        for axis in &axes {
            for len in [o.tip_length, short] {
                let top = s.contact + *axis * o.contact_gap;
                let node = s.contact + *axis * (o.contact_gap + len);
                if node.z < gb + o.branch_radius || !part.ball_clear(node, r + o.clearance) {
                    continue;
                }
                let tris = frustum_tris(top, o.tip_radius, node, r, o.sides);
                if part.tris_clear(&tris, margin, buf) {
                    return Some(Tip {
                        axis: *axis,
                        node,
                        radius: r,
                        direct: false,
                    });
                }
            }
        }
    }
    // Close to the ground: a shorter tip along the axis and a straight foot below it (both of
    // the branch radius, else of the tip radius), no base cone.
    for axis in &axes {
        let top = s.contact + *axis * o.contact_gap;
        let lowest = ground + 0.5 * o.branch_radius;
        let len = ((top.z - lowest) / -axis.z).min(o.tip_length);
        if len.is_nan() || len < 2.0 * o.contact_gap {
            continue;
        }
        let node = top + *axis * len;
        let bottom = DVec3::new(node.x, node.y, ground);
        for r in [o.branch_radius, o.tip_radius] {
            let mut tris = frustum_tris(top, o.tip_radius, node, r, o.sides);
            tris.extend(frustum_tris(node, r, bottom, r, o.sides));
            if *axis != DVec3::NEG_Z {
                // The bend gets a joint sphere.
                tris.extend(sphere_tris(node, r, o.sides));
            }
            if part.tris_clear(&tris, margin, buf) {
                return Some(Tip {
                    axis: *axis,
                    node,
                    radius: r,
                    direct: true,
                });
            }
        }
    }
    None
}

/// Heap entry: highest z first, ties by lower node id.
#[derive(Clone, Copy, PartialEq)]
struct Entry {
    z: f64,
    id: u32,
}

impl Eq for Entry {}

impl Ord for Entry {
    fn cmp(&self, o: &Self) -> Ordering {
        self.z.total_cmp(&o.z).then(o.id.cmp(&self.id))
    }
}

impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// Mutable state of the sweep.
struct Sweep<'a> {
    part: &'a Part,
    o: &'a TreeOpts,
    ground: f64,
    gb: f64,
    beta: f64,
    tan_b: f64,
    nodes: Vec<TreeNode>,
    dodges: Vec<u32>,
    failed: Vec<bool>,
    active: Vec<bool>,
    heap: BinaryHeap<Entry>,
    grid: HashMap<(i64, i64), Vec<u32>>,
    cell: f64,
    buf: Vec<FaceId>,
}

impl Sweep<'_> {
    fn key(&self, p: DVec3) -> (i64, i64) {
        (
            (p.x / self.cell).floor() as i64,
            (p.y / self.cell).floor() as i64,
        )
    }

    fn push(&mut self, n: TreeNode, dodges: u32) -> u32 {
        let id = self.nodes.len() as u32;
        self.nodes.push(n);
        self.dodges.push(dodges);
        self.failed.push(false);
        let open = n.foot.is_none();
        self.active.push(open);
        if open {
            self.heap.push(Entry {
                z: n.position.z,
                id,
            });
            let k = self.key(n.position);
            self.grid.entry(k).or_default().push(id);
        }
        id
    }

    fn deactivate(&mut self, id: u32) {
        self.active[id as usize] = false;
        let k = self.key(self.nodes[id as usize].position);
        if let Some(v) = self.grid.get_mut(&k)
            && let Some(i) = v.iter().position(|&x| x == id)
        {
            v.swap_remove(i);
        }
    }

    fn peek_z(&mut self) -> Option<f64> {
        while let Some(e) = self.heap.peek() {
            if self.active[e.id as usize] {
                return Some(e.z);
            }
            self.heap.pop();
        }
        None
    }

    /// The best merge of `a` with a lower active node: (other, meeting point).
    fn best_merge(&mut self, a: u32) -> Option<(u32, DVec3)> {
        let na = self.nodes[a as usize];
        let pa = na.position;
        let (kx, ky) = self.key(pa);
        let mut cands: Vec<(f64, u32, DVec3)> = Vec::new();
        for dy in -1..=1 {
            for dx in -1..=1 {
                let Some(v) = self.grid.get(&(kx + dx, ky + dy)) else {
                    continue;
                };
                for &b in v {
                    if b == a || !self.active[b as usize] {
                        continue;
                    }
                    let pb = self.nodes[b as usize].position;
                    let (hi, lo) = if pb.z > pa.z { (pb, pa) } else { (pa, pb) };
                    let d = (hi.truncate() - lo.truncate()).length();
                    if d > self.o.max_merge_distance {
                        continue;
                    }
                    let Some(m) = self.meeting_point(hi, lo, d) else {
                        continue;
                    };
                    cands.push((m.z, b, m));
                }
            }
        }
        cands.sort_by(|x, y| y.0.total_cmp(&x.0).then(x.1.cmp(&y.1)));
        let clr = self.o.clearance;
        for &(_, b, m) in cands.iter().take(MERGE_TRIES) {
            let nb = self.nodes[b as usize];
            let rm = self.o.radius_for(na.tips + nb.tips);
            let ra = na.radius.max(rm) + clr;
            let rb = nb.radius.max(rm) + clr;
            if self.part.capsule_clear(pa, m, ra, &mut self.buf)
                && self.part.capsule_clear(nb.position, m, rb, &mut self.buf)
            {
                return Some((b, m));
            }
        }
        None
    }

    /// Apex of the intersection of the downward cones of `hi` and `lo` (equal slopes), if it
    /// is above the base level and saves material.
    fn meeting_point(&self, hi: DVec3, lo: DVec3, d: f64) -> Option<DVec3> {
        let step = STEP * self.o.spacing;
        let zm = ((hi.z + lo.z - d / self.tan_b) / 2.0).min(lo.z - step);
        if zm < self.gb + self.o.branch_radius {
            return None;
        }
        let (ha, hb) = (hi.z - zm, lo.z - zm);
        let share = if d > 0.0 { d * ha / (ha + hb) } else { 0.0 };
        let dir = if d > 0.0 {
            (lo.truncate() - hi.truncate()) / d
        } else {
            DVec2::ZERO
        };
        let mxy = hi.truncate() + dir * share;
        let m = DVec3::new(mxy.x, mxy.y, zm);
        // Equal slopes by construction; guard against rounding at the cone limit.
        let slope = |p: DVec3| (p.truncate() - mxy).length().atan2(p.z - zm);
        if slope(hi) > self.beta || slope(lo) > self.beta {
            return None;
        }
        // Material saved against two straight drops.
        let g = self.ground;
        let cos = (ha + hb) / ((ha + hb).hypot(d));
        let saving = (zm - g) - (ha + hb) * (1.0 / cos - 1.0);
        (saving > 0.0).then_some(m)
    }

    /// One popped node that did not merge: step down, land, or dodge.
    fn descend(&mut self, a: u32) {
        let na = self.nodes[a as usize];
        let p = na.position;
        let r = na.radius;
        let clr = self.o.clearance;
        let step = STEP * self.o.spacing;
        // Straight down, the branch either reaches the base level or a face it can land on.
        let land = self.landing(p, r).filter(|l| l.foot.z >= self.gb);
        // Stop high enough above a landing that the last branch to its foot stays within the
        // branch angle.
        let floor = land.as_ref().map_or(self.gb, |l| {
            (l.foot.z + (p.truncate() - l.foot.truncate()).length() / self.tan_b).min(p.z)
        });
        let next = self.peek_z().unwrap_or(floor).max(floor);
        let mut z = next.min(p.z - step);
        if z <= floor + 1e-9 || p.z - step <= floor {
            z = floor;
        }
        let q = DVec3::new(p.x, p.y, z);
        if z > floor {
            if self.part.capsule_clear(p, q, r + clr, &mut self.buf) {
                let c = self.push(
                    TreeNode {
                        position: q,
                        down: None,
                        foot: None,
                        ..na
                    },
                    self.dodges[a as usize],
                );
                self.nodes[a as usize].down = Some(c);
                return;
            }
        } else if let Some(l) = &land {
            if self.try_land(a, l) {
                return;
            }
        } else if self.part.capsule_clear(p, q, r + clr, &mut self.buf) {
            // At the base level: a base cone onto the plate or raft.
            let g = DVec3::new(p.x, p.y, self.ground);
            let wide = self.o.base_radius.max(r);
            let base = if self.part.capsule_clear(q, g, wide + clr, &mut self.buf) {
                Some(wide)
            } else if self.part.capsule_clear(q, g, r + clr, &mut self.buf) {
                Some(r)
            } else {
                None
            };
            if let Some(base_radius) = base {
                let f = self.push(
                    TreeNode {
                        position: q,
                        down: None,
                        foot: Some(Foot::Plate { base_radius }),
                        ..na
                    },
                    0,
                );
                self.nodes[a as usize].down = Some(f);
                return;
            }
        }
        if let Some(l) = self.landing(p, r)
            && self.try_land(a, &l)
        {
            return;
        }
        if self.dodge(a) {
            return;
        }
        self.failed[a as usize] = true;
    }

    /// The face straight below `p`, if a foot tip can stand on it (upward within the branch
    /// angle), with the foot node above it: a tip length out, or further for a thick branch so
    /// that the branch keeps its clearance.
    fn landing(&self, p: DVec3, r: f64) -> Option<Landing> {
        let ray = Ray3 {
            origin: p,
            dir: Dir3::NEG_Z,
        };
        let hit = self.part.spatial.ray_cast(&ray, p.z - self.ground)?;
        let n = self.part.spatial.mesh().face_normal(hit.face);
        if n.z < self.beta.cos() {
            return None;
        }
        let at = p - DVec3::Z * hit.t;
        let o = self.o;
        let reach = o.tip_length.max(r + o.clearance + o.contact_gap) + o.contact_gap;
        let foot = at + n * reach;
        Some(Landing {
            face: hit.face,
            at,
            normal: n,
            foot,
        })
    }

    /// Lands `a` on `l` with a foot tip, if the way there is clear.
    fn try_land(&mut self, a: u32, l: &Landing) -> bool {
        let na = self.nodes[a as usize];
        let p = na.position;
        let o = self.o;
        if l.foot.z >= p.z - 1e-9 {
            return false;
        }
        let lean = (p.truncate() - l.foot.truncate())
            .length()
            .atan2(p.z - l.foot.z);
        if lean > self.beta {
            return false;
        }
        let r = na.radius;
        if !self
            .part
            .capsule_clear(p, l.foot, r + o.clearance, &mut self.buf)
            || !self.part.ball_clear(l.foot, r + o.clearance)
        {
            return false;
        }
        let tris = frustum_tris(
            l.foot,
            r,
            l.at + l.normal * o.contact_gap,
            o.tip_radius,
            o.sides,
        );
        if !self
            .part
            .tris_clear(&tris, TIP_MARGIN * o.contact_gap, &mut self.buf)
        {
            return false;
        }
        let f = self.push(
            TreeNode {
                position: l.foot,
                down: None,
                foot: Some(Foot::Part {
                    face: l.face,
                    point: l.at,
                    normal: l.normal,
                }),
                ..na
            },
            0,
        );
        self.nodes[a as usize].down = Some(f);
        true
    }

    /// A sideways step at the branch angle, away from the nearest part point first.
    fn dodge(&mut self, a: u32) -> bool {
        if self.dodges[a as usize] >= MAX_DODGES {
            return false;
        }
        let na = self.nodes[a as usize];
        let p = na.position;
        let r = na.radius;
        let o = self.o;
        let len = o.spacing.max(2.0 * (r + o.clearance));
        let reach = len + r + o.clearance;
        let away = self
            .part
            .spatial
            .closest_point(p, 3.0 * reach)
            .map(|c| (p - c.point).truncate())
            .filter(|v| v.length_squared() > 1e-18)
            .map_or(DVec2::X, DVec2::normalize);
        let (sin_b, cos_b) = (self.beta * ANGLE_SHRINK).sin_cos();
        let step = std::f64::consts::TAU / DODGE_DIRECTIONS as f64;
        for k in 0..DODGE_DIRECTIONS {
            // 0, +1, −1, +2, −2, … steps around `away`.
            let j = k.div_ceil(2) as f64 * if k % 2 == 1 { 1.0 } else { -1.0 };
            let dir = DVec2::from_angle(j * step).rotate(away);
            let mut l = len;
            if p.z - l * cos_b < self.gb {
                l = (p.z - self.gb) / cos_b;
            }
            if l <= 1e-6 {
                return false;
            }
            let q = p + DVec3::new(dir.x * sin_b, dir.y * sin_b, -cos_b) * l;
            if self
                .part
                .capsule_clear(p, q, r + o.clearance, &mut self.buf)
            {
                let c = self.push(
                    TreeNode {
                        position: q,
                        down: None,
                        foot: None,
                        ..na
                    },
                    self.dodges[a as usize] + 1,
                );
                self.nodes[a as usize].down = Some(c);
                return true;
            }
        }
        false
    }
}

/// Fits the tips and grows the tree.
pub(crate) fn grow(
    part: &Part,
    samples: &[Sample],
    o: &TreeOpts,
    ground: f64,
    ctx: &JobCtx,
) -> Result<Built, AmError> {
    let tips: Vec<Option<Tip>> = samples
        .par_iter()
        .map_init(Vec::new, |buf, s| fit_tip(part, s, o, ground, buf))
        .collect();
    ctx.checkpoint()?;
    let beta = o.branch_angle();
    let mut sw = Sweep {
        part,
        o,
        ground,
        gb: ground + o.base_height,
        beta,
        tan_b: (beta * ANGLE_SHRINK).tan(),
        nodes: Vec::new(),
        dodges: Vec::new(),
        failed: Vec::new(),
        active: Vec::new(),
        heap: BinaryHeap::new(),
        grid: HashMap::new(),
        cell: o.max_merge_distance,
        buf: Vec::new(),
    };
    let mut points = Vec::new();
    let mut unsupported = Vec::new();
    for (s, tip) in samples.iter().zip(tips) {
        let Some(tip) = tip else {
            unsupported.push(UnsupportedPoint {
                contact: s.contact,
                face: (s.kind != PointKind::Island).then_some(FaceId(s.face)),
                kind: s.kind,
                reason: Unsupported::NoRoomForTip,
            });
            continue;
        };
        let node = sw.push(
            TreeNode {
                position: tip.node,
                radius: tip.radius,
                tips: 1,
                down: None,
                foot: tip.direct.then_some(Foot::Plate {
                    base_radius: tip.radius,
                }),
            },
            0,
        );
        points.push(SupportPoint {
            contact: s.contact,
            axis: tip.axis,
            face: (s.kind != PointKind::Island).then_some(FaceId(s.face)),
            kind: s.kind,
            node,
        });
    }
    let total = sw.nodes.len().max(1) as f32;
    let mut pops = 0u32;
    while let Some(e) = sw.heap.pop() {
        let a = e.id;
        if !sw.active[a as usize] {
            continue;
        }
        pops += 1;
        if pops.is_multiple_of(256) {
            ctx.checkpoint()?;
            let open = sw.active.iter().filter(|&&x| x).count() as f32;
            ctx.progress(1.0 - (open / total).min(1.0));
        }
        sw.deactivate(a);
        if let Some((b, m)) = sw.best_merge(a) {
            sw.deactivate(b);
            let (na, nb) = (sw.nodes[a as usize], sw.nodes[b as usize]);
            let tips = na.tips + nb.tips;
            let id = sw.push(
                TreeNode {
                    position: m,
                    radius: o.radius_for(tips).max(na.radius).max(nb.radius),
                    tips,
                    down: None,
                    foot: None,
                },
                sw.dodges[a as usize].max(sw.dodges[b as usize]),
            );
            sw.nodes[a as usize].down = Some(id);
            sw.nodes[b as usize].down = Some(id);
            continue;
        }
        sw.descend(a);
    }

    // Which nodes reach a foot (down links always point to newer nodes).
    let n = sw.nodes.len();
    let mut reach = vec![false; n];
    for i in (0..n).rev() {
        let node = &sw.nodes[i];
        reach[i] =
            !sw.failed[i] && (node.foot.is_some() || node.down.is_some_and(|d| reach[d as usize]));
    }
    let mut keep_points = Vec::new();
    for p in points {
        if reach[p.node as usize] {
            keep_points.push(p);
        } else {
            unsupported.push(UnsupportedPoint {
                contact: p.contact,
                face: p.face,
                kind: p.kind,
                reason: Unsupported::Blocked,
            });
        }
    }
    // Compact the nodes to the reachable ones.
    let mut remap = vec![u32::MAX; n];
    let mut nodes = Vec::new();
    for i in 0..n {
        if reach[i] {
            remap[i] = nodes.len() as u32;
            nodes.push(sw.nodes[i]);
        }
    }
    for node in &mut nodes {
        node.down = node.down.map(|d| remap[d as usize]);
    }
    for p in &mut keep_points {
        p.node = remap[p.node as usize];
    }
    let mut indeg = vec![0u32; nodes.len()];
    for node in &nodes {
        if let Some(d) = node.down {
            indeg[d as usize] += 1;
        }
    }
    let merges = indeg.iter().filter(|&&k| k >= 2).count();
    Ok(Built {
        points: keep_points,
        unsupported,
        nodes,
        merges,
    })
}
