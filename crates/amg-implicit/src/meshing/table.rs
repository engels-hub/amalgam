//! Marching-cubes patches of a cell, per corner sign mask and face rules (design note §6).
//!
//! Corner `c` of a cell has offset `(c & 1, c >> 1 & 1, c >> 2 & 1)`; bit `c` of the mask is
//! set when that corner is inside. Edge `4k + o` runs along axis `k` from the corner whose
//! bit `k` is clear and whose bits `(k + 1) % 3` and `(k + 2) % 3` are `o & 1` and `o >> 1`.
//! Face `2f + v` is the face normal to axis `f` at offset `v`.
//!
//! The patches are the cycles of the marching-cubes contour traced on the six faces: every
//! crossed edge lies on two faces, and on each face it is joined to one other crossed edge,
//! so the crossed edges fall into cycles, one per patch. A face with alternating corner signs
//! (the face ambiguity) joins each inside corner's two edges ("inside corners stay
//! separated") unless the face is *flipped*, then each outside corner's two edges. The two
//! cells sharing a face always use the same rule for it, which makes the marching-cubes
//! surface, and its dual, closed.
//!
//! **Pinches.** When one patch of a cell uses both segments of an ambiguous face, its dual
//! vertex meets the neighbour across that face twice; if the neighbour's patch also uses
//! both, the dual edge between the two vertices has four faces (non-manifold).
//! [`Case::joined`] marks such faces. For one cell and one ambiguous face, at most one of the
//! two rules joins (the face's two diagonals would need disjoint paths across the rest of the
//! cube surface, a disk with the four corners on its rim in alternating order, which is
//! impossible), so flipping a face that both of its cells join un-joins it in both
//! (`at_most_one_rule_joins_a_face` checks this over all cases).

use std::sync::OnceLock;

/// No patch (the edge is not crossed).
pub(crate) const NONE: u8 = u8::MAX;

/// Patches of one sign mask under one set of face rules.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Case {
    /// Number of patches (0..=4).
    pub patches: u8,
    /// Patch of every local edge, [`NONE`] for edges that are not crossed. Patches are
    /// numbered in the order of their smallest edge.
    pub edge_patch: [u8; 12],
    /// Ambiguous faces (bit `2f + v`) whose two segments lie in the same patch.
    pub joined: u8,
}

/// The case of sign mask `mask` with the faces in `flips` (bits `2f + v`) flipped.
pub(crate) fn case(mask: u8, flips: u8) -> &'static Case {
    static CASES: OnceLock<Vec<Case>> = OnceLock::new();
    let all = CASES.get_or_init(|| {
        (0..256 * 64)
            .map(|i| build((i / 64) as u8, (i % 64) as u8))
            .collect()
    });
    &all[usize::from(mask) * 64 + usize::from(flips & 63)]
}

/// Local edge along axis `k` from `start` (whose bit `k` must be clear).
pub(crate) fn edge_id(start: u8, k: usize) -> usize {
    let b1 = usize::from((start >> ((k + 1) % 3)) & 1);
    let b2 = usize::from((start >> ((k + 2) % 3)) & 1);
    4 * k + b1 + 2 * b2
}

/// Start corner and axis of local edge `e`.
pub(crate) fn edge_start(e: usize) -> (u8, usize) {
    let (k, o) = (e / 4, e % 4);
    let start = (((o & 1) << ((k + 1) % 3)) | (((o >> 1) & 1) << ((k + 2) % 3))) as u8;
    (start, k)
}

fn find(p: &mut [usize; 12], mut i: usize) -> usize {
    while p[i] != i {
        p[i] = p[p[i]];
        i = p[i];
    }
    i
}

fn join(p: &mut [usize; 12], a: usize, b: usize) {
    let (ra, rb) = (find(p, a), find(p, b));
    let (lo, hi) = (ra.min(rb), ra.max(rb));
    p[hi] = lo;
}

fn build(mask: u8, flips: u8) -> Case {
    let inside = |c: u8| (mask >> c) & 1 == 1;
    let crossed = |e: usize| {
        let (a, k) = edge_start(e);
        inside(a) != inside(a | (1 << k))
    };
    // Union-find over the 12 edges, joined along the face segments.
    let mut parent: [usize; 12] = std::array::from_fn(|i| i);
    // The two segments of every ambiguous face, by one edge of each.
    let mut ambiguous: Vec<(u8, usize, usize)> = Vec::new();
    for f in 0..3 {
        let (a, b) = ((f + 1) % 3, (f + 2) % 3);
        for v in 0..2u8 {
            let face = 2 * f as u8 + v;
            let flipped = (flips >> face) & 1 == 1;
            // Face corners in cyclic order and the edge after each corner.
            let q = |i: u8, j: u8| (v << f) | (i << a) | (j << b);
            let ring = [q(0, 0), q(1, 0), q(1, 1), q(0, 1)];
            let edges: [usize; 4] = std::array::from_fn(|i| {
                let (c1, c2) = (ring[i], ring[(i + 1) % 4]);
                let k = (c1 ^ c2).trailing_zeros() as usize;
                edge_id(c1.min(c2), k)
            });
            let cut: Vec<usize> = (0..4).filter(|&i| crossed(edges[i])).collect();
            match cut.len() {
                2 => join(&mut parent, edges[cut[0]], edges[cut[1]]),
                4 => {
                    // Ambiguous face: join the two edges around each inside corner (outside
                    // corner when flipped). Corner i lies between edges i - 1 and i.
                    let mut first = None;
                    for i in 0..4 {
                        if inside(ring[i]) != flipped {
                            join(&mut parent, edges[(i + 3) % 4], edges[i]);
                            match first {
                                None => first = Some(edges[i]),
                                Some(e) => ambiguous.push((face, e, edges[i])),
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let mut joined = 0u8;
    for &(face, e1, e2) in &ambiguous {
        if find(&mut parent, e1) == find(&mut parent, e2) {
            joined |= 1 << face;
        }
    }
    let mut edge_patch = [NONE; 12];
    let mut root_patch = [NONE; 12];
    let mut patches = 0u8;
    for (e, slot) in edge_patch.iter_mut().enumerate() {
        if !crossed(e) {
            continue;
        }
        let r = find(&mut parent, e);
        if root_patch[r] == NONE {
            root_patch[r] = patches;
            patches += 1;
        }
        *slot = root_patch[r];
    }
    Case {
        patches,
        edge_patch,
        joined,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edge_numbering_round_trips() {
        for e in 0..12 {
            let (s, k) = edge_start(e);
            assert_eq!(s & (1 << k), 0);
            assert_eq!(edge_id(s, k), e);
        }
    }

    #[test]
    fn simple_cases() {
        let c = |m: u8| case(m, 0);
        assert_eq!(c(0).patches, 0);
        assert_eq!(c(255).patches, 0);
        // One corner inside: one triangle-like patch over its three edges.
        assert_eq!(c(1).patches, 1);
        assert_eq!(c(1).edge_patch.iter().filter(|&&p| p == 0).count(), 3);
        // Two opposite corners (0 and 7): two patches.
        assert_eq!(c(0b1000_0001).patches, 2);
        // Bottom face diagonal (corners 0 and 3) inside: separated, two patches.
        assert_eq!(c(0b0000_1001).patches, 2);
        // Flipping the bottom face (face 4: axis z, v = 0) joins them: one patch.
        assert_eq!(case(0b0000_1001, 1 << 4).patches, 1);
        // A half-space split: one patch of four edges.
        assert_eq!(c(0b0000_1111).patches, 1);
        // The pinch: corners 0 and 3 plus the whole top face inside. One patch uses both
        // segments of the bottom face; flipped, it does not.
        let m = 0b1111_1001;
        assert_eq!(c(m).joined, 1 << 4);
        assert_eq!(case(m, 1 << 4).joined & (1 << 4), 0);
    }

    #[test]
    fn complement_has_the_same_crossed_edges_and_every_patch_is_a_cycle() {
        for m in 0..=255u8 {
            for flips in 0..64u8 {
                let a = case(m, flips);
                let b = case(!m, flips);
                for e in 0..12 {
                    assert_eq!(a.edge_patch[e] == NONE, b.edge_patch[e] == NONE);
                }
                // Every patch has at least three edges.
                for p in 0..a.patches {
                    assert!(a.edge_patch.iter().filter(|&&q| q == p).count() >= 3);
                }
            }
        }
    }

    /// The claim behind the pinch repair: for every mask, rule set and ambiguous face, at
    /// most one of the two rules for that face joins its segments.
    #[test]
    fn at_most_one_rule_joins_a_face() {
        for m in 0..=255u8 {
            for flips in 0..64u8 {
                for face in 0..6u8 {
                    let a = case(m, flips).joined & (1 << face);
                    let b = case(m, flips ^ (1 << face)).joined & (1 << face);
                    assert!(
                        a == 0 || b == 0,
                        "mask {m:08b}, flips {flips:06b}, face {face}"
                    );
                }
            }
        }
    }
}
