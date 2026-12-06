//! Closest point and ray cast on the limit surface (S09 FRM-15, note §4.2): a BVH over the
//! patch bounding boxes (control hulls, conservative) and Newton on the patches.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use amg_core::{Aabb3, Point3, Ray3, Vec3};

use super::patch::{ClosestPoint, Patch, PatchTable, SurfaceEval};

#[derive(Clone, Debug)]
struct BvhNode {
    bbox: Aabb3,
    /// Inner: the two child nodes. Leaf: the range `left..right` of `Bvh::order`.
    left: u32,
    right: u32,
    leaf: bool,
}

/// Bounding-volume hierarchy over patch boxes (median split on the longest axis).
#[derive(Clone, Debug, Default)]
pub(crate) struct Bvh {
    nodes: Vec<BvhNode>,
    /// Patch indices in leaf order.
    order: Vec<u32>,
}

const LEAF_SIZE: usize = 4;

impl Bvh {
    pub fn build(patches: &[Patch]) -> Bvh {
        let mut order: Vec<u32> = (0..patches.len() as u32).collect();
        let mut bvh = Bvh {
            nodes: Vec::new(),
            order: Vec::new(),
        };
        if !patches.is_empty() {
            let n = order.len();
            bvh.split(patches, &mut order, 0, n);
        }
        bvh.order = order;
        bvh
    }

    fn split(&mut self, patches: &[Patch], order: &mut [u32], lo: usize, hi: usize) -> u32 {
        let bbox = order[lo..hi]
            .iter()
            .fold(Aabb3::EMPTY, |b, &p| b.union(&patches[p as usize].bbox));
        let id = self.nodes.len() as u32;
        if hi - lo <= LEAF_SIZE {
            self.nodes.push(BvhNode {
                bbox,
                left: lo as u32,
                right: hi as u32,
                leaf: true,
            });
            return id;
        }
        self.nodes.push(BvhNode {
            bbox,
            left: 0,
            right: 0,
            leaf: false,
        });
        let size = bbox.size();
        let axis = if size.x >= size.y && size.x >= size.z {
            0
        } else if size.y >= size.z {
            1
        } else {
            2
        };
        let mid = (lo + hi) / 2;
        let key = |p: &u32| patches[*p as usize].bbox.center()[axis];
        order[lo..hi].select_nth_unstable_by(mid - lo, |a, b| key(a).total_cmp(&key(b)));
        let l = self.split(patches, order, lo, mid);
        let r = self.split(patches, order, mid, hi);
        self.nodes[id as usize].left = l;
        self.nodes[id as usize].right = r;
        id
    }
}

fn box_dist2(b: &Aabb3, p: Point3) -> f64 {
    let d = (b.min - p).max(p - b.max).max(Vec3::ZERO);
    d.length_squared()
}

/// Ray parameter interval `[t0, t1]` inside the box, if any within `[0, max_t]`.
fn ray_box(b: &Aabb3, o: Point3, inv: Vec3, max_t: f64) -> Option<f64> {
    let t1 = (b.min - o) * inv;
    let t2 = (b.max - o) * inv;
    let tmin = t1.min(t2);
    let tmax = t1.max(t2);
    let lo = tmin.x.max(tmin.y).max(tmin.z).max(0.0);
    let hi = tmax.x.min(tmax.y).min(tmax.z).min(max_t);
    (lo <= hi * (1.0 + 1e-12) + 1e-12).then_some(lo)
}

#[derive(PartialEq)]
struct Item(f64, u32);
impl Eq for Item {}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Item {
    fn cmp(&self, o: &Self) -> Ordering {
        // Min-heap on the key.
        o.0.total_cmp(&self.0)
    }
}

/// Seeds of the per-patch solvers: a 5×5 grid.
const SEEDS: usize = 5;

fn seeds() -> impl Iterator<Item = [f64; 2]> {
    (0..SEEDS * SEEDS).map(|i| {
        [
            (i % SEEDS) as f64 / (SEEDS - 1) as f64,
            (i / SEEDS) as f64 / (SEEDS - 1) as f64,
        ]
    })
}

impl PatchTable {
    /// Closest point of the limit surface to `p` within `max_dist` (mm), or `None`.
    pub fn closest_point(&self, p: Point3, max_dist: f64) -> Option<ClosestPoint> {
        let bvh = &self.bvh;
        if bvh.nodes.is_empty() {
            return None;
        }
        let mut best = max_dist * max_dist;
        let mut found: Option<(usize, [f64; 2], Point3)> = None;
        let mut heap = BinaryHeap::new();
        heap.push(Item(box_dist2(&bvh.nodes[0].bbox, p), 0));
        while let Some(Item(d2, n)) = heap.pop() {
            if d2 > best {
                break;
            }
            let node = &bvh.nodes[n as usize];
            if node.leaf {
                for &pi in &bvh.order[node.left as usize..node.right as usize] {
                    let pi = pi as usize;
                    if box_dist2(&self.patches[pi].bbox, p) > best {
                        continue;
                    }
                    if let Some((st, x, d)) = self.closest_on_patch(pi, p)
                        && d <= best
                    {
                        best = d;
                        found = Some((pi, st, x));
                    }
                }
            } else {
                for c in [node.left, node.right] {
                    let d = box_dist2(&bvh.nodes[c as usize].bbox, p);
                    if d <= best {
                        heap.push(Item(d, c));
                    }
                }
            }
        }
        found.map(|(pi, st, x)| self.closest_result(pi, st, x, best.sqrt()))
    }

    fn closest_result(&self, pi: usize, st: [f64; 2], x: Point3, d: f64) -> ClosestPoint {
        let pa = &self.patches[pi];
        ClosestPoint {
            face: pa.face,
            sub: pa.sub,
            uv: pa.frame.uv(st),
            point: x,
            distance: d,
        }
    }

    /// Minimum of `|X(st) − p|²` over patch `pi`: best seeds, then projected damped Newton.
    pub(crate) fn closest_on_patch(&self, pi: usize, p: Point3) -> Option<([f64; 2], Point3, f64)> {
        let mut cand: Vec<([f64; 2], f64)> = seeds()
            .map(|st| {
                let x = self.eval_patch(pi, st, true).point;
                (st, x.distance_squared(p))
            })
            .collect();
        cand.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut best: Option<([f64; 2], Point3, f64)> = None;
        for &(st, _) in cand.iter().take(3) {
            let (st, x, d) = self.newton_closest(pi, p, st);
            if best.is_none_or(|b| d < b.2) {
                best = Some((st, x, d));
            }
        }
        best
    }

    fn newton_closest(&self, pi: usize, p: Point3, mut st: [f64; 2]) -> ([f64; 2], Point3, f64) {
        let mut e = self.eval_patch(pi, st, true);
        let mut f = e.point.distance_squared(p);
        for _ in 0..60 {
            let r = e.point - p;
            let g = [e.du.dot(r), e.dv.dot(r)];
            let mut h = [
                [e.du.dot(e.du) + e.duu.dot(r), e.du.dot(e.dv) + e.duv.dot(r)],
                [0.0, e.dv.dot(e.dv) + e.dvv.dot(r)],
            ];
            h[1][0] = h[0][1];
            let det = h[0][0] * h[1][1] - h[0][1] * h[1][0];
            if !(h[0][0] > 0.0 && det > 0.0) {
                // Not convex here: Gauss–Newton.
                h = [
                    [e.du.dot(e.du), e.du.dot(e.dv)],
                    [e.du.dot(e.dv), e.dv.dot(e.dv)],
                ];
            }
            // Active bounds: a coordinate at a bound whose gradient points outwards is fixed.
            let fixed =
                [0, 1].map(|i| (st[i] <= 0.0 && g[i] > 0.0) || (st[i] >= 1.0 && g[i] < 0.0));
            let step = match fixed {
                [true, true] => break,
                [true, false] => [0.0, -g[1] / h[1][1]],
                [false, true] => [-g[0] / h[0][0], 0.0],
                [false, false] => {
                    let det = h[0][0] * h[1][1] - h[0][1] * h[1][0];
                    if det.abs() < 1e-300 {
                        break;
                    }
                    [
                        -(h[1][1] * g[0] - h[0][1] * g[1]) / det,
                        -(h[0][0] * g[1] - h[1][0] * g[0]) / det,
                    ]
                }
            };
            if !step[0].is_finite() || !step[1].is_finite() {
                break;
            }
            // Backtracking line search on the clamped step.
            let mut a = 1.0;
            let mut moved = false;
            for _ in 0..30 {
                let cand = [
                    (st[0] + a * step[0]).clamp(0.0, 1.0),
                    (st[1] + a * step[1]).clamp(0.0, 1.0),
                ];
                let ce = self.eval_patch(pi, cand, true);
                let cf = ce.point.distance_squared(p);
                if cf <= f {
                    let delta = (cand[0] - st[0]).abs() + (cand[1] - st[1]).abs();
                    st = cand;
                    e = ce;
                    f = cf;
                    moved = delta > 0.0;
                    if delta < 1e-15 {
                        moved = false;
                    }
                    break;
                }
                a *= 0.5;
            }
            if !moved {
                break;
            }
        }
        (st, e.point, f)
    }

    /// First intersection of `ray` with the limit surface within `max_t` (mm along the
    /// ray): the ray parameter and the surface point (`distance` 0).
    pub fn ray_cast(&self, ray: &Ray3, max_t: f64) -> Option<(f64, ClosestPoint)> {
        let bvh = &self.bvh;
        if bvh.nodes.is_empty() {
            return None;
        }
        let d = ray.dir.get();
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut best_t = max_t;
        let mut found: Option<(usize, [f64; 2], Point3)> = None;
        let mut heap = BinaryHeap::new();
        if let Some(t) = ray_box(&bvh.nodes[0].bbox, ray.origin, inv, best_t) {
            heap.push(Item(t, 0));
        }
        while let Some(Item(t0, n)) = heap.pop() {
            if t0 > best_t {
                break;
            }
            let node = &bvh.nodes[n as usize];
            if node.leaf {
                for &pi in &bvh.order[node.left as usize..node.right as usize] {
                    let pi = pi as usize;
                    if ray_box(&self.patches[pi].bbox, ray.origin, inv, best_t).is_none() {
                        continue;
                    }
                    if let Some((t, st, x)) = self.ray_patch(pi, ray, best_t)
                        && t <= best_t
                    {
                        best_t = t;
                        found = Some((pi, st, x));
                    }
                }
            } else {
                for c in [node.left, node.right] {
                    if let Some(t) = ray_box(&bvh.nodes[c as usize].bbox, ray.origin, inv, best_t) {
                        heap.push(Item(t, c));
                    }
                }
            }
        }
        found.map(|(pi, st, x)| (best_t, self.closest_result(pi, st, x, 0.0)))
    }

    /// Ray–patch intersection: Newton on `X(s, t) − (o + τ·d) = 0` from the seeds closest to
    /// the ray.
    fn ray_patch(&self, pi: usize, ray: &Ray3, max_t: f64) -> Option<(f64, [f64; 2], Point3)> {
        let d = ray.dir.get();
        let o = ray.origin;
        let scale = self.patches[pi].bbox.diagonal().max(1e-9);
        let mut cand: Vec<([f64; 2], f64)> = seeds()
            .map(|st| {
                let x = self.eval_patch(pi, st, true).point;
                let w = x - o;
                let perp = w - d * w.dot(d);
                (st, perp.length_squared())
            })
            .collect();
        cand.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut best: Option<(f64, [f64; 2], Point3)> = None;
        for &(st0, _) in cand.iter().take(4) {
            let mut st = st0;
            let mut e: SurfaceEval = self.eval_patch(pi, st, true);
            let mut tau = (e.point - o).dot(d);
            let mut hit = false;
            for _ in 0..40 {
                let f = e.point - (o + d * tau);
                if f.length() <= 1e-12 * scale {
                    hit = true;
                    break;
                }
                // Solve [du dv −d] · (ds, dt, dτ) = −f.
                let (a, b, c) = (e.du, e.dv, -d);
                let det = a.dot(b.cross(c));
                if det.abs() < 1e-300 {
                    break;
                }
                let rhs = -f;
                let ds = rhs.dot(b.cross(c)) / det;
                let dt = a.dot(rhs.cross(c)) / det;
                let dtau = a.dot(b.cross(rhs)) / det;
                if !(ds.is_finite() && dt.is_finite() && dtau.is_finite()) {
                    break;
                }
                // Keep the iterate near the patch (damping when the step leaves it far).
                let mut k = 1.0;
                while k > 1e-3
                    && !((-0.5..=1.5).contains(&(st[0] + k * ds))
                        && (-0.5..=1.5).contains(&(st[1] + k * dt)))
                {
                    k *= 0.5;
                }
                st = [
                    (st[0] + k * ds).clamp(-0.5, 1.5),
                    (st[1] + k * dt).clamp(-0.5, 1.5),
                ];
                tau += k * dtau;
                e = self.eval_patch(pi, [st[0].clamp(0.0, 1.0), st[1].clamp(0.0, 1.0)], true);
                if !(0.0..=1.0).contains(&st[0]) || !(0.0..=1.0).contains(&st[1]) {
                    // Off the patch: evaluate at the clamp and let the next step decide.
                    let stc = [st[0].clamp(0.0, 1.0), st[1].clamp(0.0, 1.0)];
                    st = stc;
                }
            }
            let eps = 1e-9;
            if hit
                && (-eps..=1.0 + eps).contains(&st[0])
                && (-eps..=1.0 + eps).contains(&st[1])
                && tau >= 0.0
                && tau <= max_t
                && best.is_none_or(|b| tau < b.0)
            {
                best = Some((tau, [st[0].clamp(0.0, 1.0), st[1].clamp(0.0, 1.0)], e.point));
            }
        }
        best
    }
}
