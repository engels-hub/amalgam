//! Strength of connection and aggregation of the node graph.

use super::bsr::Bsr;

/// "In no aggregate": a node without strong neighbours (e.g. fully fixed).
pub(super) const NONE: u32 = u32::MAX;

/// The strong neighbours of every node (itself excluded), ascending.
#[derive(Debug)]
pub(super) struct Graph {
    ptr: Vec<usize>,
    adj: Vec<u32>,
}

impl Graph {
    pub(super) fn nodes(&self) -> usize {
        self.ptr.len() - 1
    }

    pub(super) fn of(&self, i: usize) -> &[u32] {
        &self.adj[self.ptr[i]..self.ptr[i + 1]]
    }
}

fn frobenius2(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum()
}

/// Nodes `p ≠ q` are strongly connected when `‖A_pq‖_F > θ·√(‖A_pp‖_F ‖A_qq‖_F)` (Vaněk,
/// Mandel, Brezina 1996, with block norms). `θ = 0` keeps every non-zero block.
pub(super) fn strength(a: &Bsr, theta: f64) -> Graph {
    let b = a.br * a.bc;
    let diag: Vec<f64> = (0..a.nrows)
        .map(|p| {
            let (cols, vals) = a.row(p);
            cols.binary_search(&(p as u32))
                .map_or(0.0, |k| frobenius2(&vals[k * b..][..b]).sqrt())
        })
        .collect();
    let t2 = theta * theta;
    let strong = Bsr::from_rows(
        [a.nrows, a.ncols],
        [0, 0],
        || (),
        |(), p, out, _| {
            let (cols, vals) = a.row(p);
            for (&q, v) in cols.iter().zip(vals.chunks_exact(b)) {
                let f2 = frobenius2(v);
                if q as usize != p && f2 > t2 * diag[p] * diag[q as usize] {
                    out.push(q);
                }
            }
        },
    );
    let mut ptr = Vec::with_capacity(a.nrows + 1);
    let mut adj = Vec::with_capacity(strong.blocks());
    ptr.push(0);
    for p in 0..a.nrows {
        adj.extend_from_slice(strong.row(p).0);
        ptr.push(adj.len());
    }
    Graph { ptr, adj }
}

/// Aggregates of the strength graph.
#[derive(Debug)]
pub(super) struct Aggregates {
    /// Aggregate of every node, or [`NONE`].
    pub(super) of: Vec<u32>,
    pub(super) count: usize,
}

/// Greedy aggregation: a root whose strong neighbours are all free takes them as its
/// aggregate; afterwards every other node joins the neighbouring aggregate it has the most
/// strong neighbours in (the smaller aggregate, then the lower number, on a tie).
///
/// Roots are picked along an advancing front instead of in node order: the candidate with the
/// most already-aggregated nodes next to its neighbourhood goes first (buckets, first come
/// first served within one), which packs the aggregates tightly whatever the numbering of the
/// mesh. Sequential and deterministic.
pub(super) fn aggregate(g: &Graph) -> Aggregates {
    let n = g.nodes();
    let mut of = vec![NONE; n];
    let mut count = 0usize;
    // `blocked`: the node or a neighbour is aggregated, so it cannot be a root.
    let mut blocked = vec![false; n];
    // Score of a candidate: how many of its neighbours are blocked (they touch an aggregate).
    let mut score = vec![0u32; n];
    let max_degree = (0..n).map(|i| g.of(i).len()).max().unwrap_or(0);
    let mut front: Vec<std::collections::VecDeque<u32>> = vec![Default::default(); max_degree + 1];
    let mut top = 0usize;
    let mut newly = Vec::new();
    for seed in 0..n {
        if blocked[seed] || g.of(seed).is_empty() {
            continue;
        }
        front[0].push_back(seed as u32);
        loop {
            while top > 0 && front[top].is_empty() {
                top -= 1;
            }
            let Some(root) = front[top].pop_front() else {
                break;
            };
            let r = root as usize;
            if blocked[r] || score[r] as usize != top {
                continue; // aggregated, or moved to another bucket since
            }
            let id = count as u32;
            count += 1;
            of[r] = id;
            for &q in g.of(r) {
                of[q as usize] = id;
            }
            newly.clear();
            for &m in std::iter::once(&root).chain(g.of(r)) {
                for &q in std::iter::once(&m).chain(g.of(m as usize)) {
                    if !blocked[q as usize] {
                        blocked[q as usize] = true;
                        newly.push(q);
                    }
                }
            }
            for &b in &newly {
                for &q in g.of(b as usize) {
                    let q = q as usize;
                    if !blocked[q] {
                        score[q] += 1;
                        let s = score[q] as usize;
                        front[s].push_back(q as u32);
                        top = top.max(s);
                    }
                }
            }
        }
    }
    // Every remaining node with neighbours touches an aggregate (it was blocked).
    let mut size = vec![0u32; count];
    for &a in of.iter().filter(|&&a| a != NONE) {
        size[a as usize] += 1;
    }
    let roots_only = of.clone();
    let mut votes: Vec<(u32, u32)> = Vec::new();
    for i in 0..n {
        if roots_only[i] != NONE {
            continue;
        }
        votes.clear();
        for &q in g.of(i) {
            let a = roots_only[q as usize];
            if a == NONE {
                continue;
            }
            match votes.iter_mut().find(|v| v.0 == a) {
                Some(v) => v.1 += 1,
                None => votes.push((a, 1)),
            }
        }
        let best = votes
            .iter()
            .min_by_key(|&&(a, v)| (std::cmp::Reverse(v), size[a as usize], a));
        if let Some(&(a, _)) = best {
            of[i] = a;
            size[a as usize] += 1;
        }
    }
    Aggregates { of, count }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testprob::{Support, q1_elasticity};

    #[test]
    fn every_coupled_node_is_aggregated_and_fixed_ones_are_not() {
        let (a, _, _) = q1_elasticity(10, Support::Clamped, 0.3);
        let g = strength(&Bsr::from_sym(&a, 3).unwrap(), 0.0);
        let agg = aggregate(&g);
        let mut size = vec![0usize; agg.count];
        for (p, &a) in agg.of.iter().enumerate() {
            assert_eq!(a == NONE, p % 10 == 0, "node {p}");
            if a != NONE {
                size[a as usize] += 1;
            }
        }
        // A root's neighbourhood has at least 8 nodes on this grid (a corner).
        assert!(size.iter().all(|&s| s >= 8), "{size:?}");
        let mean = 900.0 / agg.count as f64;
        assert!((15.0..60.0).contains(&mean), "{mean} nodes per aggregate");
    }

    #[test]
    fn strength_threshold_drops_weak_couplings() {
        // A chain with alternating strong (−1) and weak (−0.01) couplings.
        let mut t = crate::sparse::TripletBuilder::new(6);
        for i in 0..6 {
            t.push(i, i, 2.0);
            if i + 1 < 6 {
                t.push(i, i + 1, if i % 2 == 0 { -1.0 } else { -0.01 });
            }
        }
        let a = Bsr::from_sym(&t.build().unwrap(), 1).unwrap();
        assert_eq!(strength(&a, 0.0).of(1), &[0, 2]);
        let g = strength(&a, 0.08);
        assert_eq!(g.of(1), &[0]);
        let agg = aggregate(&g);
        assert_eq!(agg.count, 3);
        assert_eq!(agg.of, vec![0, 0, 1, 1, 2, 2]);
    }
}
