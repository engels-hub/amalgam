//! Packed output (FRM-11, `docs/notes/subd-modeling.md` §7.6): rectangular grids of regular
//! quads, one bicubic B-spline surface each.
//!
//! **What may merge.** A cell is a whole cage quad without an extraordinary corner (an exact
//! patch, see [`super::build`]). Two neighbours join across a smooth edge (sharpness 0), so
//! creases, boundaries, n-gons and extraordinary vertices end a grid. Both must have the same
//! patch-table depth: the knot lines of a tensor-product surface run through the whole grid, so
//! mixing a finely divided face beside a semi-sharp crease with plain ones would multiply the
//! control points. The limit surface is C2 across every joined edge, so the merged surface has
//! simple interior knots and is exact.
//!
//! **Which grids.** Greedy, largest first (then the squarer one, then the lowest face). The
//! choice depends only on the cage topology, the creases and the face order, never on positions
//! or threads, so moving vertices keeps the faces and their names. No vertex occurs twice in a
//! grid: a grid never borders itself, and every output face has an ordinary four-sided
//! boundary. A closed strip (around a cylinder or a torus) of `n` quads gives grids of at most
//! `⌈n/2⌉`, so it becomes two faces joined by two ordinary edges instead of one with a seam.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use amg_brep::geom::Tag;

use super::edge_tag;
use super::plan::{CORNER, Domain, DomainMap, Plan};
use crate::cage::{EdgeId, FaceId, SubdCage, VertId};

/// A domain in a grid, turned so that corner `rot` of its square is the cell's lower left.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cell {
    pub domain: usize,
    pub rot: u8,
}

/// One output patch: `size[0] × size[1]` cells, `cells[i * size[1] + j]` at column `i`, row `j`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Grid {
    pub size: [usize; 2],
    pub cells: Vec<Cell>,
}

impl Grid {
    fn single(domain: usize) -> Grid {
        Grid {
            size: [1, 1],
            cells: vec![Cell { domain, rot: 0 }],
        }
    }

    /// The lowest domain, i.e. the one with the lowest root face.
    pub fn first(&self) -> usize {
        self.cells.iter().map(|c| c.domain).min().unwrap_or(0)
    }
}

/// Placement of a packed patch on the cage: the patch's domain is `[0, w] × [0, h]`, one unit
/// square per cage quad.
#[derive(Clone, Debug)]
pub(crate) struct GridMap {
    pub size: [usize; 2],
    /// Column by column, as [`Grid::cells`].
    pub cells: Vec<DomainMap>,
    /// The cage edges along each patch side, in the CCW direction of the side.
    pub sides: [Vec<EdgeId>; 4],
}

impl GridMap {
    pub fn new(cage: &SubdCage, plan: &Plan, g: &Grid) -> GridMap {
        let [w, h] = g.size;
        let edge = |i: usize, j: usize, side: usize| {
            let c = g.cells[i * h + j];
            let f = plan.domains[c.domain].map.face;
            cage.face_edges(f)[(side + usize::from(c.rot)) % 4]
        };
        GridMap {
            size: g.size,
            cells: g
                .cells
                .iter()
                .map(|c| DomainMap {
                    rot: c.rot,
                    ..plan.domains[c.domain].map.clone()
                })
                .collect(),
            sides: [
                (0..w).map(|i| edge(i, 0, 0)).collect(),
                (0..h).map(|j| edge(w - 1, j, 1)).collect(),
                (0..w).rev().map(|i| edge(i, h - 1, 2)).collect(),
                (0..h).rev().map(|j| edge(0, j, 3)).collect(),
            ],
        }
    }

    /// The cell at patch parameter `st` and the parameter inside it.
    pub fn locate(&self, st: [f64; 2]) -> (&DomainMap, [f64; 2]) {
        let at = |x: f64, n: usize| {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "clamped to 0..n"
            )]
            let i = (x.max(0.0) as usize).min(n - 1);
            (i, (x - i as f64).clamp(0.0, 1.0))
        };
        let (i, s) = at(st[0], self.size[0]);
        let (j, t) = at(st[1], self.size[1]);
        (&self.cells[i * self.size[1] + j], [s, t])
    }

    /// Tag of the cage edges `range` along patch side `k`: the lowest one's.
    pub fn side_tag(&self, k: usize, range: std::ops::Range<usize>) -> Option<Tag> {
        let e = self.sides[k].get(range)?.iter().min()?;
        Some(edge_tag(*e, 0))
    }

    /// Tags of the four whole sides.
    pub fn side_tags(&self) -> [Tag; 4] {
        std::array::from_fn(|k| self.side_tag(k, 0..self.sides[k].len()).unwrap_or(Tag(0)))
    }

    /// Patch parameters of the cage vertices along side `k`, CCW.
    pub fn side_params(&self, k: usize) -> Vec<[f64; 2]> {
        let size = self.size.map(|n| n as f64);
        let (a, b) = (CORNER[k], CORNER[(k + 1) % 4]);
        let n = self.sides[k].len();
        (0..=n)
            .map(|i| {
                let t = i as f64 / n as f64;
                std::array::from_fn(|d| size[d] * (a[d] + (b[d] - a[d]) * t))
            })
            .collect()
    }
}

/// No neighbour.
const NONE: u32 = u32::MAX;

/// Cells as states `4·domain + rot` with their links: going right from a state, and (through
/// the state turned by a quarter) going up.
struct Links {
    right: Vec<u32>,
    /// Cells a grid may have to the right of a state (itself included): the rest of an open
    /// strip, half of a closed one.
    run: Vec<u32>,
    /// Corner vertices of each domain (empty slots for domains that cannot merge).
    corners: Vec<[VertId; 4]>,
}

fn state(domain: usize, rot: usize) -> u32 {
    u32::try_from(domain * 4 + rot % 4).unwrap_or(NONE)
}

/// The same cell with its axes turned by a quarter: `up(s)` is `right(turned(s))`.
fn turned(s: u32, by: u32) -> u32 {
    (s & !3) | ((s + by) & 3)
}

fn packable(d: &Domain) -> bool {
    d.map.n == 4 && d.ev.is_none() && d.map.size >= 1.0
}

impl Links {
    fn new(cage: &SubdCage, plan: &Plan) -> Links {
        let n = plan.domains.len();
        let mut of_face: HashMap<FaceId, usize> = HashMap::new();
        for (i, d) in plan.domains.iter().enumerate() {
            if packable(d) {
                of_face.insert(d.map.face, i);
            }
        }
        let mut right = vec![NONE; 4 * n];
        let mut corners = vec![[VertId(u32::MAX); 4]; n];
        for (i, d) in plan.domains.iter().enumerate() {
            if !packable(d) {
                continue;
            }
            let f = d.map.face;
            let fv = cage.face_vertices(f);
            corners[i] = std::array::from_fn(|k| fv[k]);
            for (k, &e) in cage.face_edges(f).iter().enumerate() {
                if cage.edge_sharpness(e) > 0.0 {
                    continue;
                }
                let [Some(a), Some(b)] = cage.edge_faces(e) else {
                    continue;
                };
                let other = if a == f { b } else { a };
                let Some(&j) = of_face.get(&other).filter(|_| other != f) else {
                    continue;
                };
                if plan.domains[j].depth() != d.depth() {
                    continue;
                }
                let Some(k2) = cage.face_edges(other).iter().position(|&x| x == e) else {
                    continue;
                };
                // The edge is the right side (1) of this cell and the left side (3) of the next.
                right[state(i, k + 3) as usize] = state(j, k2 + 1);
            }
        }
        let run = runs(&right);
        Links {
            right,
            run,
            corners,
        }
    }

    fn next(&self, s: u32) -> Option<u32> {
        Some(self.right[s as usize]).filter(|&t| t != NONE)
    }

    fn up(&self, s: u32) -> Option<u32> {
        self.next(turned(s, 1)).map(|t| turned(t, 3))
    }

    /// Vertex at corner `k` (CCW from the lower left) of the cell.
    fn corner(&self, s: u32, k: u32) -> VertId {
        self.corners[(s / 4) as usize][((s + k) & 3) as usize]
    }

    /// An upper bound of [`Links::largest`] with every domain free.
    fn bound(&self, seed: u32) -> Rank {
        let mut best = Rank::default();
        let (mut s, mut w) = (seed, usize::MAX);
        for h in 1..=self.run[turned(seed, 1) as usize] as usize {
            w = w.min(self.run[s as usize] as usize);
            best = best.max(Rank::of(w, h));
            match self.up(s) {
                Some(t) => s = t,
                None => break,
            }
        }
        best
    }

    /// The best grid of free domains whose lower left cell is `seed`.
    fn largest(&self, seed: u32, used: &[bool]) -> (Rank, Grid) {
        let free = |s: &u32| !used[(*s / 4) as usize];
        let mut row: Vec<u32> = Vec::new();
        let mut at = Some(seed).filter(free);
        while let Some(s) = at.filter(|_| row.len() < self.run[seed as usize] as usize) {
            row.push(s);
            at = self.next(s).filter(free);
        }
        let mut rows: Vec<Vec<u32>> = Vec::new();
        let (mut best, mut size) = (Rank::default(), [0, 0]);
        let mut seen: HashMap<VertId, usize> = HashMap::new();
        distinct(&mut seen, self.vertex_row(&row, 0), &mut row);
        while !row.is_empty() {
            distinct(&mut seen, self.vertex_row(&row, 3), &mut row);
            if row.is_empty() {
                break;
            }
            rows.push(row.clone());
            let rank = Rank::of(row.len(), rows.len());
            if rank > best {
                (best, size) = (rank, [row.len(), rows.len()]);
            }
            if rows.len() >= self.run[turned(seed, 1) as usize] as usize {
                break;
            }
            let mut above: Vec<u32> = Vec::with_capacity(row.len());
            for &s in &row {
                let Some(t) = self.up(s).filter(free) else {
                    break;
                };
                if above.last().is_some_and(|&l| self.next(l) != Some(t)) {
                    break;
                }
                above.push(t);
            }
            if let Some(&s) = above.first() {
                above.truncate(self.run[s as usize] as usize);
            }
            row = above;
        }
        let cells = (0..size[0])
            .flat_map(|i| rows[..size[1]].iter().map(move |r| r[i]))
            .map(|s| Cell {
                domain: (s / 4) as usize,
                rot: (s & 3) as u8,
            })
            .collect();
        (best, Grid { size, cells })
    }

    /// The vertices below (`left` = 0) or above (`left` = 3) a row of cells, left to right.
    fn vertex_row(&self, row: &[u32], left: u32) -> Vec<VertId> {
        let right = if left == 0 { 1 } else { 2 };
        row.iter()
            .map(|&s| self.corner(s, left))
            .chain(row.last().map(|&s| self.corner(s, right)))
            .collect()
    }
}

/// Adds a row of vertices to `seen` (vertex → lowest column) and shortens `row` until no vertex
/// occurs twice in the columns it spans.
fn distinct(seen: &mut HashMap<VertId, usize>, vertices: Vec<VertId>, row: &mut Vec<u32>) {
    for (c, v) in vertices.into_iter().enumerate() {
        let first = *seen.entry(v).or_insert(usize::MAX);
        if first != usize::MAX {
            row.truncate(first.max(c).saturating_sub(1));
        }
        seen.insert(v, first.min(c));
    }
}

/// Length of the strip to the right of each state; half of it (rounded up) on closed strips.
fn runs(right: &[u32]) -> Vec<u32> {
    let mut has_left = vec![false; right.len()];
    for &t in right.iter().filter(|&&t| t != NONE) {
        has_left[t as usize] = true;
    }
    let mut run = vec![0u32; right.len()];
    let mut strip: Vec<u32> = Vec::new();
    // Open strips from their left ends first; every state left over is on a closed one.
    for open in [true, false] {
        for s in 0..right.len() {
            if run[s] != 0 || (open && has_left[s]) {
                continue;
            }
            strip.clear();
            let mut at = state(s / 4, s % 4);
            while at != NONE && (strip.is_empty() || at != strip[0]) {
                strip.push(at);
                at = right[at as usize];
            }
            let n = u32::try_from(strip.len()).unwrap_or(u32::MAX);
            for (left, &t) in (1..=n).rev().zip(&strip) {
                run[t as usize] = if open { left } else { n.div_ceil(2) };
            }
        }
    }
    run
}

/// Order of grids: more cells first, then the squarer one.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
struct Rank {
    cells: usize,
    short_side: usize,
}

impl Rank {
    fn of(w: usize, h: usize) -> Rank {
        Rank {
            cells: w * h,
            short_side: w.min(h),
        }
    }
}

/// Every output patch of a packed conversion, ordered by its lowest domain. Domains that merge
/// with nothing are grids of one cell.
pub(crate) fn grids(cage: &SubdCage, plan: &Plan) -> Vec<Grid> {
    let n = plan.domains.len();
    let links = Links::new(cage, plan);
    let mut used = vec![false; n];
    // Using domains only shrinks the grids of the others, so a rank from earlier is an upper
    // bound: the top entry is final once its rank is confirmed.
    let mut heap: BinaryHeap<(Rank, Reverse<u32>)> = (0..n)
        .filter(|&i| packable(&plan.domains[i]))
        .flat_map(|i| (0..4).map(move |r| state(i, r)))
        .map(|s| (links.bound(s), Reverse(s)))
        .filter(|(r, _)| r.cells > 1)
        .collect();
    let mut out: Vec<Grid> = Vec::new();
    while let Some((rank, Reverse(s))) = heap.pop() {
        let (now, grid) = links.largest(s, &used);
        if now == rank {
            for c in &grid.cells {
                used[c.domain] = true;
            }
            out.push(grid);
        } else if now.cells > 1 {
            heap.push((now, Reverse(s)));
        }
    }
    out.extend((0..n).filter(|&i| !used[i]).map(Grid::single));
    out.sort_by_key(Grid::first);
    out
}
