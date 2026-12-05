//! Routing for automated modeling (IMP-10): a free-space grid from the keep-out field, a
//! Steiner tree through it (multi-source Dijkstra, Takahashi–Matsuyama), and the tree's
//! chains shortened and smoothed with segment checks against the field.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use crate::{ImplicitError, ImplicitResult, SdfGraph};

/// Nodes per axis of an evaluation block (one interval test per block).
const BLOCK: usize = 8;

/// The keep-out field: where tubes may go.
pub(crate) struct KeepOut<'a> {
    /// Distance-like field; `None` = no keep-out (everything is free).
    pub graph: Option<&'a SdfGraph>,
    /// Lipschitz bound of `graph` (≥ 1).
    pub lipschitz: f64,
    /// Values at or above this are clamped mesh distances (far from everything): free.
    pub cap: f64,
}

impl KeepOut<'_> {
    pub(crate) fn value(&self, p: Point3) -> f64 {
        self.graph.map_or(f64::INFINITY, |g| g.eval(p))
    }

    fn ok(&self, v: f64, need: f64) -> bool {
        v >= need || v >= self.cap
    }

    /// Whether every point of the segment `a → b` has a keep-out value ≥ `need` (sphere
    /// tracing with the Lipschitz bound; steps never shorter than `min_step`).
    pub(crate) fn segment_clear(&self, a: Point3, b: Point3, need: f64, min_step: f64) -> bool {
        if self.graph.is_none() {
            return true;
        }
        let d = b - a;
        let len = d.length();
        if len.is_nan() || len <= 1e-12 {
            return self.ok(self.value(a), need);
        }
        let u = d / len;
        let mut t = 0.0;
        loop {
            let p = if t >= len { b } else { a + u * t };
            let v = self.value(p);
            if !self.ok(v, need) {
                return false;
            }
            if t >= len {
                return true;
            }
            let free = if v >= self.cap {
                (self.cap - need).max(0.0)
            } else {
                v - need
            };
            t += (free / self.lipschitz).max(min_step);
        }
    }
}

/// The routing grid: nodes at `origin + h · (i, j, k)`.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    pub origin: Point3,
    pub h: f64,
    pub dims: [usize; 3],
}

impl Grid {
    pub(crate) fn len(&self) -> usize {
        self.dims[0] * self.dims[1] * self.dims[2]
    }

    pub(crate) fn index(&self, i: [usize; 3]) -> usize {
        i[0] + self.dims[0] * (i[1] + self.dims[1] * i[2])
    }

    pub(crate) fn ijk(&self, n: usize) -> [usize; 3] {
        let i = n % self.dims[0];
        let r = n / self.dims[0];
        [i, r % self.dims[1], r / self.dims[1]]
    }

    pub(crate) fn point(&self, n: usize) -> Point3 {
        let [i, j, k] = self.ijk(n);
        self.origin + Vec3::new(i as f64, j as f64, k as f64) * self.h
    }

    /// The node nearest `p` (clamped into the grid).
    pub(crate) fn nearest(&self, p: Point3) -> [usize; 3] {
        let q = (p - self.origin) / self.h;
        let c = |v: f64, n: usize| (v.round().max(0.0) as usize).min(n - 1);
        [
            c(q.x, self.dims[0]),
            c(q.y, self.dims[1]),
            c(q.z, self.dims[2]),
        ]
    }
}

/// Which nodes are free: keep-out value ≥ `threshold` (or clamped far away). Evaluated in
/// blocks of 8³ nodes in parallel; a block whose interval decides it is not sampled.
pub(crate) fn free_map(
    grid: &Grid,
    keep: &KeepOut<'_>,
    threshold: f64,
    ctx: &JobCtx,
) -> ImplicitResult<Vec<bool>> {
    let Some(g) = keep.graph else {
        return Ok(vec![true; grid.len()]);
    };
    let nb = grid.dims.map(|d| d.div_ceil(BLOCK));
    let blocks: Vec<[usize; 3]> = (0..nb[2])
        .flat_map(|k| (0..nb[1]).flat_map(move |j| (0..nb[0]).map(move |i| [i, j, k])))
        .collect();
    let total = blocks.len().max(1);
    let done = std::sync::atomic::AtomicUsize::new(0);
    let results: Vec<ImplicitResult<Vec<(usize, bool)>>> = blocks
        .par_iter()
        .map(|b| {
            ctx.checkpoint()?;
            let lo = [b[0] * BLOCK, b[1] * BLOCK, b[2] * BLOCK];
            let hi = [
                (lo[0] + BLOCK).min(grid.dims[0]),
                (lo[1] + BLOCK).min(grid.dims[1]),
                (lo[2] + BLOCK).min(grid.dims[2]),
            ];
            let pmin = grid.point(grid.index(lo));
            let pmax = grid.point(grid.index([hi[0] - 1, hi[1] - 1, hi[2] - 1]));
            let iv = g.eval_interval(&Aabb3::new(pmin, pmax));
            let mut nodes = Vec::with_capacity((hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]));
            for k in lo[2]..hi[2] {
                for j in lo[1]..hi[1] {
                    for i in lo[0]..hi[0] {
                        nodes.push(grid.index([i, j, k]));
                    }
                }
            }
            let out = if iv.lo >= threshold || iv.lo >= keep.cap {
                nodes.into_iter().map(|n| (n, true)).collect()
            } else if iv.hi < threshold && iv.hi < keep.cap {
                nodes.into_iter().map(|n| (n, false)).collect()
            } else {
                nodes
                    .into_iter()
                    .map(|n| (n, keep.ok(g.eval(grid.point(n)), threshold)))
                    .collect()
            };
            let d = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
            ctx.progress_msg(d as f32 / total as f32, "free space");
            Ok(out)
        })
        .collect();
    let mut free = vec![false; grid.len()];
    for r in results {
        for (n, f) in r? {
            free[n] = f;
        }
    }
    Ok(free)
}

/// The 26 neighbour offsets and their lengths (in cells).
fn neighbours() -> Vec<([isize; 3], f64)> {
    let mut v = Vec::with_capacity(26);
    for dk in -1isize..=1 {
        for dj in -1isize..=1 {
            for di in -1isize..=1 {
                if di == 0 && dj == 0 && dk == 0 {
                    continue;
                }
                let l = ((di * di + dj * dj + dk * dk) as f64).sqrt();
                v.push(([di, dj, dk], l));
            }
        }
    }
    v
}

/// One added path of the Steiner tree: grid nodes from the tree node it attaches to (first)
/// to the start node of a port (last).
#[derive(Clone, Debug)]
pub(crate) struct Branch {
    pub nodes: Vec<usize>,
}

/// Why the tree could not be built.
pub(crate) enum TreeError {
    /// These ports cannot be reached from the tree through free nodes.
    Unreachable(Vec<usize>),
    /// Cancelled.
    Cancelled(ImplicitError),
}

/// Grows a Steiner tree through the free nodes: starts at `starts[0]`, then repeatedly runs a
/// Dijkstra from every tree node and adds the path to the nearest start node of a port not
/// yet connected (Takahashi–Matsuyama). Costs are Euclidean (26-neighbourhood); ties break by
/// node index, so the result is deterministic.
pub(crate) fn steiner_tree(
    grid: &Grid,
    free: &[bool],
    starts: &[usize],
    ctx: &JobCtx,
) -> Result<Vec<Branch>, TreeError> {
    let n = grid.len();
    let nb = neighbours();
    let mut in_tree = vec![false; n];
    let mut tree: Vec<usize> = vec![starts[0]];
    in_tree[starts[0]] = true;
    let mut remaining: Vec<usize> = (1..starts.len()).collect();
    let mut branches = Vec::new();
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    let mut touched: Vec<usize> = Vec::new();
    let total = remaining.len().max(1);
    while !remaining.is_empty() {
        if let Err(e) = ctx.checkpoint() {
            return Err(TreeError::Cancelled(e.into()));
        }
        // Ports whose start is already on the tree attach with a one-node branch.
        let mut i = 0;
        while i < remaining.len() {
            let p = remaining[i];
            if in_tree[starts[p]] {
                branches.push(Branch {
                    nodes: vec![starts[p]],
                });
                remaining.remove(i);
            } else {
                i += 1;
            }
        }
        if remaining.is_empty() {
            break;
        }
        // Targets: start node -> lowest remaining port index there.
        let mut target: BTreeMap<usize, usize> = BTreeMap::new();
        for &p in &remaining {
            target.entry(starts[p]).or_insert(p);
        }
        for &t in &touched {
            dist[t] = f64::INFINITY;
            prev[t] = u32::MAX;
        }
        touched.clear();
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        for &t in &tree {
            dist[t] = 0.0;
            touched.push(t);
            heap.push(Reverse((0f64.to_bits(), t)));
        }
        let mut found = None;
        let mut pops = 0usize;
        while let Some(Reverse((dbits, u))) = heap.pop() {
            let du = f64::from_bits(dbits);
            if du > dist[u] {
                continue;
            }
            if let Some(&p) = target.get(&u) {
                found = Some((u, p));
                break;
            }
            pops += 1;
            if pops.is_multiple_of(65_536)
                && let Err(e) = ctx.checkpoint()
            {
                return Err(TreeError::Cancelled(e.into()));
            }
            let [i, j, k] = grid.ijk(u);
            for &(o, l) in &nb {
                let (Some(ni), Some(nj), Some(nk)) = (
                    i.checked_add_signed(o[0]),
                    j.checked_add_signed(o[1]),
                    k.checked_add_signed(o[2]),
                ) else {
                    continue;
                };
                if ni >= grid.dims[0] || nj >= grid.dims[1] || nk >= grid.dims[2] {
                    continue;
                }
                let v = grid.index([ni, nj, nk]);
                if !free[v] || in_tree[v] {
                    continue;
                }
                let dv = du + l;
                if dv < dist[v] {
                    if dist[v].is_infinite() {
                        touched.push(v);
                    }
                    dist[v] = dv;
                    prev[v] = u as u32;
                    heap.push(Reverse((dv.to_bits(), v)));
                }
            }
        }
        let Some((end, port)) = found else {
            return Err(TreeError::Unreachable(remaining));
        };
        let mut path = vec![end];
        let mut c = end;
        while !in_tree[c] {
            let p = prev[c];
            if p == u32::MAX {
                break;
            }
            c = p as usize;
            path.push(c);
        }
        path.reverse();
        for &v in &path {
            if !in_tree[v] {
                in_tree[v] = true;
                tree.push(v);
            }
        }
        branches.push(Branch { nodes: path });
        remaining.retain(|&p| p != port);
        ctx.progress_msg(1.0 - remaining.len() as f32 / total as f32, "route tubes");
    }
    Ok(branches)
}

/// A polyline of the tube network between two vertices of degree ≠ 2; `fixed[i]` points are
/// kept by the shortening and smoothing (endpoints always are).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Chain {
    pub points: Vec<Point3>,
    pub fixed: Vec<bool>,
}

/// Vertices of the tube network: grid nodes and port points (standoff, anchor).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Vx {
    Node(usize),
    Standoff(usize),
    Anchor(usize),
}

/// The tree as chains: each port contributes anchor → standoff → its start node; the branches
/// contribute their grid paths. Chains run between vertices of degree ≠ 2, so a chain ends
/// only at an anchor or at a junction (no seam where two chains would meet end to end).
pub(crate) fn chains(
    grid: &Grid,
    branches: &[Branch],
    starts: &[usize],
    anchors: &[Point3],
    standoffs: &[Point3],
) -> Vec<Chain> {
    let mut adj: BTreeMap<Vx, Vec<Vx>> = BTreeMap::new();
    let mut link = |a: Vx, b: Vx| {
        if a == b {
            return;
        }
        let ea = adj.entry(a).or_default();
        if !ea.contains(&b) {
            ea.push(b);
        }
        let eb = adj.entry(b).or_default();
        if !eb.contains(&a) {
            eb.push(a);
        }
    };
    for (p, &s) in starts.iter().enumerate() {
        link(Vx::Anchor(p), Vx::Standoff(p));
        link(Vx::Standoff(p), Vx::Node(s));
    }
    for b in branches {
        for w in b.nodes.windows(2) {
            link(Vx::Node(w[0]), Vx::Node(w[1]));
        }
    }
    let point = |v: Vx| match v {
        Vx::Node(n) => grid.point(n),
        Vx::Standoff(p) => standoffs[p],
        Vx::Anchor(p) => anchors[p],
    };
    let fixed = |v: Vx| !matches!(v, Vx::Node(_));
    let key = |a: Vx, b: Vx| if a < b { (a, b) } else { (b, a) };
    let mut used: std::collections::BTreeSet<(Vx, Vx)> = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    let ends: Vec<Vx> = adj
        .iter()
        .filter(|(_, n)| n.len() != 2)
        .map(|(v, _)| *v)
        .collect();
    for &start in &ends {
        for &next in &adj[&start] {
            if used.contains(&key(start, next)) {
                continue;
            }
            let mut vs = vec![start];
            let (mut prev, mut cur) = (start, next);
            loop {
                used.insert(key(prev, cur));
                vs.push(cur);
                let nbs = &adj[&cur];
                if nbs.len() != 2 {
                    break;
                }
                let nxt = if nbs[0] == prev { nbs[1] } else { nbs[0] };
                if used.contains(&key(cur, nxt)) {
                    break;
                }
                prev = cur;
                cur = nxt;
            }
            let n = vs.len();
            out.push(Chain {
                points: vs.iter().map(|&v| point(v)).collect(),
                fixed: vs
                    .iter()
                    .enumerate()
                    .map(|(i, &v)| i == 0 || i + 1 == n || fixed(v))
                    .collect(),
            });
        }
    }
    out
}

/// Shortens a chain by string pulling between its fixed points: from each kept point, the
/// farthest following point that the straight segment reaches with keep-out ≥ `need`.
pub(crate) fn shorten(c: &Chain, keep: &KeepOut<'_>, need: f64, min_step: f64) -> Chain {
    let mut pts = Vec::with_capacity(c.points.len());
    let mut fixed = Vec::with_capacity(c.points.len());
    let mut run_start = 0;
    for i in 1..c.points.len() {
        if !c.fixed[i] {
            continue;
        }
        // Run run_start ..= i with fixed ends.
        let run = &c.points[run_start..=i];
        let mut k = 0;
        pts.push(run[0]);
        fixed.push(c.fixed[run_start]);
        while k + 1 < run.len() {
            let mut j = k + 1;
            while j + 1 < run.len() && keep.segment_clear(run[k], run[j + 1], need, min_step) {
                j += 1;
            }
            if j + 1 < run.len() {
                pts.push(run[j]);
                fixed.push(false);
            }
            k = j;
        }
        run_start = i;
    }
    pts.push(*c.points.last().unwrap_or(&Point3::ZERO));
    fixed.push(true);
    Chain { points: pts, fixed }
}

/// One round of Chaikin corner cutting at the free (not fixed) corners: a corner is replaced by
/// the points at a quarter of its two segments when the cut segment keeps keep-out ≥ `need`.
pub(crate) fn smooth(c: &Chain, keep: &KeepOut<'_>, need: f64, min_step: f64) -> Chain {
    let n = c.points.len();
    if n < 3 {
        return c.clone();
    }
    let mut pts = vec![c.points[0]];
    let mut fixed = vec![c.fixed[0]];
    for i in 1..n - 1 {
        let (a, p, b) = (c.points[i - 1], c.points[i], c.points[i + 1]);
        if !c.fixed[i] {
            let q = p + (a - p) * 0.25;
            let r = p + (b - p) * 0.25;
            if keep.segment_clear(q, r, need, min_step) {
                pts.push(q);
                pts.push(r);
                fixed.push(false);
                fixed.push(false);
                continue;
            }
        }
        pts.push(p);
        fixed.push(c.fixed[i]);
    }
    pts.push(c.points[n - 1]);
    fixed.push(c.fixed[n - 1]);
    Chain { points: pts, fixed }
}

/// Total length of a chain, mm.
pub(crate) fn length(points: &[Point3]) -> f64 {
    points.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]

    use super::*;
    use crate::{GraphBuilder, Node, Primitive};

    fn grid(n: usize) -> Grid {
        Grid {
            origin: Point3::ZERO,
            h: 1.0,
            dims: [n, n, n],
        }
    }

    #[test]
    fn grid_indexing_round_trips() {
        let g = Grid {
            origin: Point3::new(1.0, 2.0, 3.0),
            h: 0.5,
            dims: [3, 4, 5],
        };
        for n in 0..g.len() {
            assert_eq!(g.index(g.ijk(n)), n);
        }
        assert_eq!(g.nearest(Point3::new(1.6, 2.0, 100.0)), [1, 0, 4]);
    }

    #[test]
    fn the_tree_goes_around_a_wall() {
        // A wall at x = 5 with a gap at the top (z = 9).
        let g = grid(10);
        let free: Vec<bool> = (0..g.len())
            .map(|n| {
                let [i, _, k] = g.ijk(n);
                !(i == 5 && k < 9)
            })
            .collect();
        let starts = [g.index([1, 5, 1]), g.index([8, 5, 1])];
        let Ok(b) = steiner_tree(&g, &free, &starts, &JobCtx::detached()) else {
            panic!("no tree");
        };
        assert_eq!(b.len(), 1);
        assert!(b[0].nodes.iter().all(|&n| free[n]));
        assert!(b[0].nodes.iter().any(|&n| g.ijk(n) == [5, g.ijk(n)[1], 9]));
        assert_eq!(*b[0].nodes.first().unwrap(), starts[0]);
        assert_eq!(*b[0].nodes.last().unwrap(), starts[1]);
    }

    #[test]
    fn unreachable_ports_are_named() {
        let g = grid(6);
        let free: Vec<bool> = (0..g.len()).map(|n| g.ijk(n)[0] != 3).collect();
        let starts = [g.index([1, 1, 1]), g.index([5, 1, 1]), g.index([1, 4, 4])];
        match steiner_tree(&g, &free, &starts, &JobCtx::detached()) {
            Err(TreeError::Unreachable(p)) => assert_eq!(p, vec![1]),
            _ => panic!("expected unreachable"),
        }
    }

    #[test]
    fn three_ports_make_one_junction_and_three_chains() {
        let g = grid(21);
        let free = vec![true; g.len()];
        let starts = [
            g.index([2, 2, 10]),
            g.index([18, 2, 10]),
            g.index([10, 18, 10]),
        ];
        let Ok(b) = steiner_tree(&g, &free, &starts, &JobCtx::detached()) else {
            panic!("no tree");
        };
        let anchors: Vec<Point3> = starts.iter().map(|&s| g.point(s) - Vec3::Z * 3.0).collect();
        let standoffs: Vec<Point3> = starts.iter().map(|&s| g.point(s) - Vec3::Z).collect();
        let cs = chains(&g, &b, &starts, &anchors, &standoffs);
        assert_eq!(cs.len(), 3, "{cs:?}");
        for c in &cs {
            assert!(c.fixed[0] && *c.fixed.last().unwrap());
        }
    }

    #[test]
    fn shortening_and_smoothing_keep_clear_of_an_obstacle() {
        let mut gb = GraphBuilder::new();
        let s = gb.add(Node::Prim(Primitive::Sphere { r: 3.0 })).unwrap();
        let sphere = gb.finish(s).unwrap();
        let keep = KeepOut {
            graph: Some(&sphere),
            lipschitz: 1.0,
            cap: f64::INFINITY,
        };
        // A detour over the sphere: shortening must not cut through it.
        let c = Chain {
            points: vec![
                Point3::new(-10.0, 0.0, 0.0),
                Point3::new(-5.0, 0.0, 5.0),
                Point3::new(0.0, 0.0, 6.0),
                Point3::new(5.0, 0.0, 5.0),
                Point3::new(10.0, 0.0, 0.0),
            ],
            fixed: vec![true, false, false, false, true],
        };
        let need = 1.0;
        let s1 = shorten(&c, &keep, need, 0.01);
        assert!(s1.points.len() < c.points.len());
        let s2 = smooth(&smooth(&s1, &keep, need, 0.01), &keep, need, 0.01);
        for w in s2.points.windows(2) {
            assert!(keep.segment_clear(w[0], w[1], need, 0.001));
        }
        assert_eq!(s2.points[0], c.points[0]);
        assert_eq!(*s2.points.last().unwrap(), *c.points.last().unwrap());
    }
}
