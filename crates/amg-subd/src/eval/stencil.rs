//! Stencil tables: display points as fixed linear combinations of cage vertices (S09 FRM-15,
//! note §4.3).
//!
//! Every vertex of the level-`k` limit mesh ([`super::refine`]) is a fixed linear combination
//! of the cage positions as long as the topology and tags do not change, and so are its two
//! limit tangents. The table stores those combinations in two forms:
//!
//! - **blocks**: a root quad whose 4×4 neighbourhood is a regular B-spline grid of cage
//!   vertices (no boundary, crease or extraordinary vertex) evaluates its display points as
//!   the bicubic B-spline at their dyadic parameters. The 16 cage vertices are stored once per
//!   face and the basis weights once per parameter, so most of the mesh costs a gather of 16
//!   points and a small dense product;
//! - **sparse rows** (`f64`): every other display point, composed level by level from the
//!   refinement rules ([`Level::child_weights`]) and the limit masks
//!   ([`Level::limit_weights`]); position and both tangents share the row's vertex list.
//!
//! [`StencilTable::apply`] is one parallel pass over the display points;
//! [`StencilTable::apply_partial`] recomputes only the points whose combination contains a
//! moved vertex.

use std::sync::atomic::{AtomicBool, Ordering};

use amg_core::{Dir3, Point3, Vec3};
use rayon::prelude::*;

use super::level::{Level, LimitScratch, Scratch, Sink};
use super::local::Local;
use super::patch::{bspline_basis, regular_grid};
use super::{LimitMesh, MAX_LEVEL};
use crate::cage::{FaceId, NONE, SubdCage, VertId};

/// Display points as fixed linear combinations of cage vertices (FRM-15). Valid for every cage
/// with the same topology and tags as the one it was built from
/// ([`SubdCage::same_topology`]).
#[derive(Clone, Debug)]
pub struct StencilTable {
    level: u8,
    /// Dense index of each cage vertex id (`NONE` for unused ids).
    dense_of: Vec<u32>,
    nv0: usize,
    quads: Vec<[u32; 4]>,
    quad_face: Vec<FaceId>,
    /// Display fans (faces per display vertex) for the degenerate-normal fallback.
    ring_off: Vec<u32>,
    ring_faces: Vec<u32>,
    /// Per display vertex: `(block, table entry)`, or `(NONE, sparse row)`.
    recipe: Vec<(u32, u32)>,
    block_cps: Vec<[u32; 16]>,
    /// B-spline weights per dyadic parameter: position, ∂u, ∂v (16 each).
    table: Vec<[f64; 48]>,
    row_off: Vec<u32>,
    row_idx: Vec<u32>,
    row_w: Vec<[f64; 3]>,
    /// Display vertex of each sparse row.
    row_vertex: Vec<u32>,
    /// Cage vertex → blocks / rows that use it (CSR).
    vb_off: Vec<u32>,
    vb: Vec<u32>,
    vr_off: Vec<u32>,
    vr: Vec<u32>,
    /// Block → display vertices (CSR).
    bm_off: Vec<u32>,
    bm: Vec<u32>,
}

/// Compressed rows from `(key, value)` pairs with keys in `0..n` (counting sort, stable).
fn csr(n: usize, pairs: impl Iterator<Item = (u32, u32)> + Clone) -> (Vec<u32>, Vec<u32>) {
    let mut off = vec![0u32; n + 1];
    for (k, _) in pairs.clone() {
        off[k as usize + 1] += 1;
    }
    for i in 0..n {
        off[i + 1] += off[i];
    }
    let mut fill = off.clone();
    let mut vals = vec![0u32; off[n] as usize];
    for (k, v) in pairs {
        vals[fill[k as usize] as usize] = v;
        fill[k as usize] += 1;
    }
    (off, vals)
}

/// Sparse rows of one level over the cage vertices.
#[derive(Default)]
struct Rows {
    /// Row of each vertex of the level (`NONE` if not needed).
    row_of: Vec<u32>,
    off: Vec<u32>,
    idx: Vec<u32>,
    w: Vec<f64>,
}

impl Rows {
    fn row(&self, v: u32) -> (&[u32], &[f64]) {
        let r = self.row_of[v as usize] as usize;
        let a = self.off[r] as usize;
        let b = self.off[r + 1] as usize;
        (&self.idx[a..b], &self.w[a..b])
    }
}

/// Dense accumulator over the cage vertices with a touched list.
struct Acc<const K: usize> {
    val: Vec<[f64; K]>,
    seen: Vec<bool>,
    touched: Vec<u32>,
}

impl<const K: usize> Acc<K> {
    fn new(n: usize) -> Self {
        Acc {
            val: vec![[0.0; K]; n],
            seen: vec![false; n],
            touched: Vec::new(),
        }
    }

    fn add(&mut self, i: u32, k: usize, w: f64) {
        let iu = i as usize;
        if !self.seen[iu] {
            self.seen[iu] = true;
            self.touched.push(i);
        }
        self.val[iu][k] += w;
    }

    /// Emits the touched entries (ascending index) and clears.
    fn drain(&mut self, mut emit: impl FnMut(u32, [f64; K])) {
        self.touched.sort_unstable();
        for &i in &self.touched {
            let iu = i as usize;
            emit(i, self.val[iu]);
            self.val[iu] = [0.0; K];
            self.seen[iu] = false;
        }
        self.touched.clear();
    }
}

/// Composes child rows from parent rows.
struct RowSink<'a> {
    lv: &'a Level,
    rows: &'a Rows,
    acc: &'a mut Acc<1>,
}

impl Sink for RowSink<'_> {
    fn face(&mut self, f: u32, w: f64) {
        let r = self.lv.face(f as usize);
        let wn = 1.0 / r.len() as f64;
        for &v in &self.lv.face_verts[r] {
            self.vert(v, wn * w);
        }
    }
    fn vert(&mut self, v: u32, w: f64) {
        let (idx, ws) = self.rows.row(v);
        for (&i, &x) in idx.iter().zip(ws) {
            self.acc.add(i, 0, w * x);
        }
    }
}

/// Marks the parent vertices a child rule reads.
struct SupportSink<'a> {
    lv: &'a Level,
    need: &'a mut Vec<bool>,
}

impl Sink for SupportSink<'_> {
    fn face(&mut self, f: u32, _w: f64) {
        for &v in &self.lv.face_verts[self.lv.face(f as usize)] {
            self.need[v as usize] = true;
        }
    }
    fn vert(&mut self, v: u32, _w: f64) {
        self.need[v as usize] = true;
    }
}

/// Row lengths, column indices and weights of one chunk of sparse rows.
type RowChunk = (Vec<u32>, Vec<u32>, Vec<[f64; 3]>);
const ROW_CHUNK: usize = 2048;

impl StencilTable {
    /// Builds the stencils of `refine(cage, level)` (same level clamping, same vertex and
    /// quad numbering).
    pub fn build(cage: &SubdCage, level: u8) -> StencilTable {
        let opts = cage.opts;
        let all_quads = cage.faces.iter().flatten().all(|f| f.verts.len() == 4);
        let level = if level == 0 && !all_quads {
            1
        } else {
            level.min(MAX_LEVEL)
        };
        let (lv0, pts0) = Level::from_cage(cage);
        let nv0 = lv0.nv;
        let mut dense_of = vec![NONE; cage.verts.len()];
        for (d, (i, _)) in cage
            .verts
            .iter()
            .enumerate()
            .filter(|(_, v)| v.is_some())
            .enumerate()
        {
            dense_of[i] = d as u32;
        }
        let mut levels = vec![lv0];
        for _ in 0..level {
            let child = levels[levels.len() - 1].subdivide(&opts);
            levels.push(child);
        }
        let lvl = &levels[level as usize];
        let n_disp = lvl.nv;

        // Blocks: root quads with a phantom-free regular grid.
        let n = 1i64 << level;
        let global = Local::full(levels[0].clone(), pts0);
        let grids: Vec<Option<[u32; 16]>> = (0..levels[0].num_faces())
            .into_par_iter()
            .with_min_len(64)
            .map(|f| {
                regular_grid(&global, f)
                    .filter(|g| !g.has_phantoms())
                    .map(|g| std::array::from_fn(|i| g.idx[i / 4][i % 4]))
            })
            .collect();
        let mut block_cps = Vec::new();
        // Integer frames (units of 2^-level) of the faces under block roots.
        let mut frames: Vec<Option<(u32, [i64; 6])>> = grids
            .iter()
            .map(|g| {
                g.map(|cps| {
                    block_cps.push(cps);
                    ((block_cps.len() - 1) as u32, [0, 0, n, 0, 0, n])
                })
            })
            .collect();
        for k in 0..level as usize {
            let lv = &levels[k];
            let mut next = vec![None; levels[k + 1].num_faces()];
            for (f, fr) in frames.iter().enumerate() {
                let Some((b, [ox, oy, ux, uy, vx, vy])) = *fr else {
                    continue;
                };
                let corner = |c: usize| {
                    let (a, bb) = [(0, 0), (1, 0), (1, 1), (0, 1)][c % 4];
                    [ox + a * ux + bb * vx, oy + a * uy + bb * vy]
                };
                for j in 0..4 {
                    let c = corner(j);
                    let nx = corner(j + 1);
                    let p = corner(j + 3);
                    next[lv.face_off[f] as usize + j] = Some((
                        b,
                        [
                            c[0],
                            c[1],
                            (nx[0] - c[0]) / 2,
                            (nx[1] - c[1]) / 2,
                            (p[0] - c[0]) / 2,
                            (p[1] - c[1]) / 2,
                        ],
                    ));
                }
            }
            frames = next;
        }
        let mut recipe = vec![(NONE, NONE); n_disp];
        for (g, fr) in frames.iter().enumerate() {
            let Some((b, [ox, oy, ux, uy, vx, vy])) = *fr else {
                continue;
            };
            for c in 0..4 {
                let (a, bb) = [(0, 0), (1, 0), (1, 1), (0, 1)][c];
                let (i, j) = (ox + a * ux + bb * vx, oy + a * uy + bb * vy);
                let dv = lvl.face_verts[lvl.face_off[g] as usize + c] as usize;
                if recipe[dv].0 == NONE {
                    recipe[dv] = (b, (i + (n + 1) * j) as u32);
                }
            }
        }
        let nf_inv = 1.0 / n as f64;
        let table: Vec<[f64; 48]> = (0..(n + 1) * (n + 1))
            .map(|t| {
                let (i, j) = (t % (n + 1), t / (n + 1));
                let (bs, ds, _) = bspline_basis(i as f64 * nf_inv);
                let (bt, dt, _) = bspline_basis(j as f64 * nf_inv);
                let mut w = [0.0; 48];
                for a in 0..4 {
                    for b in 0..4 {
                        w[a * 4 + b] = bs[a] * bt[b];
                        w[16 + a * 4 + b] = ds[a] * bt[b];
                        w[32 + a * 4 + b] = bs[a] * dt[b];
                    }
                }
                w
            })
            .collect();

        // Sparse rows: the display points outside blocks, through every level.
        let sparse: Vec<u32> = (0..n_disp as u32)
            .filter(|&v| recipe[v as usize].0 == NONE)
            .collect();
        let mut need: Vec<Vec<bool>> = levels.iter().map(|l| vec![false; l.nv]).collect();
        {
            let mut sc = LimitScratch::default();
            let top = &mut need[level as usize];
            for &v in &sparse {
                lvl.limit_weights(v as usize, &mut sc, |_, src, _| top[src as usize] = true);
            }
        }
        for k in (0..level as usize).rev() {
            let (lo, hi) = need.split_at_mut(k + 1);
            let (parent, child) = (&levels[k], &levels[k + 1]);
            let mut sc = Scratch::default();
            let mut sink = SupportSink {
                lv: parent,
                need: &mut lo[k],
            };
            for (c, &needed) in hi[0].iter().enumerate() {
                if needed {
                    parent.child_weights(child, &opts, c, &mut sc, &mut sink);
                }
            }
        }
        let mut rows = Rows {
            row_of: vec![NONE; nv0],
            off: vec![0],
            idx: Vec::new(),
            w: Vec::new(),
        };
        for (v, &nd) in need[0].iter().enumerate() {
            if nd {
                rows.row_of[v] = (rows.off.len() - 1) as u32;
                rows.idx.push(v as u32);
                rows.w.push(1.0);
                rows.off.push(rows.idx.len() as u32);
            }
        }
        for k in 0..level as usize {
            let (parent, child) = (&levels[k], &levels[k + 1]);
            let list: Vec<u32> = (0..child.nv as u32)
                .filter(|&c| need[k + 1][c as usize])
                .collect();
            let chunks: Vec<(Vec<u32>, Vec<u32>, Vec<f64>)> = list
                .par_chunks(ROW_CHUNK)
                .map_init(
                    || (Acc::<1>::new(nv0), Scratch::default()),
                    |(acc, sc), chunk| {
                        let mut lens = Vec::with_capacity(chunk.len());
                        let mut idx = Vec::new();
                        let mut w = Vec::new();
                        for &c in chunk {
                            let mut sink = RowSink {
                                lv: parent,
                                rows: &rows,
                                acc: &mut *acc,
                            };
                            parent.child_weights(child, &opts, c as usize, sc, &mut sink);
                            let before = idx.len();
                            acc.drain(|i, x| {
                                if x[0] != 0.0 {
                                    idx.push(i);
                                    w.push(x[0]);
                                }
                            });
                            lens.push((idx.len() - before) as u32);
                        }
                        (lens, idx, w)
                    },
                )
                .collect();
            let mut next = Rows {
                row_of: vec![NONE; child.nv],
                off: Vec::with_capacity(list.len() + 1),
                idx: Vec::new(),
                w: Vec::new(),
            };
            next.off.push(0);
            let mut it = list.iter();
            for (lens, idx, w) in chunks {
                let mut pos = 0usize;
                for l in lens {
                    let c = *it.next().unwrap_or(&0);
                    next.row_of[c as usize] = (next.off.len() - 1) as u32;
                    next.idx.extend_from_slice(&idx[pos..pos + l as usize]);
                    next.w.extend_from_slice(&w[pos..pos + l as usize]);
                    pos += l as usize;
                    next.off.push(next.idx.len() as u32);
                }
            }
            rows = next;
        }
        // Limit rows of the sparse display points.
        let chunks: Vec<RowChunk> = sparse
            .par_chunks(ROW_CHUNK)
            .map_init(
                || (Acc::<3>::new(nv0), LimitScratch::default()),
                |(acc, sc), chunk| {
                    let mut lens = Vec::with_capacity(chunk.len());
                    let mut idx = Vec::new();
                    let mut w = Vec::new();
                    for &v in chunk {
                        lvl.limit_weights(v as usize, sc, |k, src, x| {
                            let (ri, rw) = rows.row(src);
                            for (&i, &y) in ri.iter().zip(rw) {
                                acc.add(i, k, x * y);
                            }
                        });
                        let before = idx.len();
                        acc.drain(|i, x| {
                            if x.iter().any(|&c| c != 0.0) {
                                idx.push(i);
                                w.push(x);
                            }
                        });
                        lens.push((idx.len() - before) as u32);
                    }
                    (lens, idx, w)
                },
            )
            .collect();
        let mut row_off = vec![0u32];
        let mut row_idx = Vec::new();
        let mut row_w = Vec::new();
        let mut it = sparse.iter();
        for (lens, idx, w) in chunks {
            let mut pos = 0usize;
            for l in lens {
                let v = *it.next().unwrap_or(&0);
                recipe[v as usize] = (NONE, (row_off.len() - 1) as u32);
                row_idx.extend_from_slice(&idx[pos..pos + l as usize]);
                row_w.extend_from_slice(&w[pos..pos + l as usize]);
                pos += l as usize;
                row_off.push(row_idx.len() as u32);
            }
        }

        // Reverse indices for `apply_partial`.
        let nb = block_cps.len();
        let (vb_off, vb) = csr(
            nv0,
            block_cps
                .iter()
                .enumerate()
                .flat_map(|(b, cps)| cps.iter().map(move |&c| (c, b as u32))),
        );
        let (vr_off, vr) = csr(
            nv0,
            (0..sparse.len()).flat_map(|r| {
                let (a, b) = (row_off[r] as usize, row_off[r + 1] as usize);
                row_idx[a..b].iter().map(move |&i| (i, r as u32))
            }),
        );
        let (bm_off, bm) = csr(
            nb,
            recipe
                .iter()
                .enumerate()
                .filter(|(_, r)| r.0 != NONE)
                .map(|(v, r)| (r.0, v as u32)),
        );

        StencilTable {
            level,
            dense_of,
            nv0,
            quads: lvl
                .face_verts
                .chunks_exact(4)
                .map(|q| [q[0], q[1], q[2], q[3]])
                .collect(),
            quad_face: lvl.face_root.iter().map(|&f| FaceId(f)).collect(),
            ring_off: lvl.ring_off.clone(),
            ring_faces: lvl.ring_faces.clone(),
            recipe,
            block_cps,
            table,
            row_off,
            row_idx,
            row_w,
            row_vertex: sparse,
            vb_off,
            vb,
            vr_off,
            vr,
            bm_off,
            bm,
        }
    }

    /// The display level.
    pub fn level(&self) -> u8 {
        self.level
    }

    /// Number of display points.
    pub fn len(&self) -> usize {
        self.recipe.len()
    }

    /// True if there are no display points.
    pub fn is_empty(&self) -> bool {
        self.recipe.is_empty()
    }

    /// Display points evaluated through blocks and through sparse rows.
    pub fn counts(&self) -> (usize, usize) {
        let sparse = self.row_vertex.len();
        (self.recipe.len() - sparse, sparse)
    }

    fn dense_positions(&self, cage: &SubdCage) -> Vec<Point3> {
        let p: Vec<Point3> = cage.verts.iter().flatten().map(|v| v.pos).collect();
        assert_eq!(
            p.len(),
            self.nv0,
            "StencilTable: the cage does not have the topology the table was built for"
        );
        p
    }

    /// Position and the two limit tangents of display vertex `v`.
    fn eval_vertex(&self, v: usize, p: &[Point3]) -> (Point3, Vec3, Vec3) {
        let (a, b) = self.recipe[v];
        let mut x = Vec3::ZERO;
        let mut t1 = Vec3::ZERO;
        let mut t2 = Vec3::ZERO;
        if a != NONE {
            let cps = &self.block_cps[a as usize];
            let w = &self.table[b as usize];
            for i in 0..16 {
                let q = p[cps[i] as usize];
                x += q * w[i];
                t1 += q * w[16 + i];
                t2 += q * w[32 + i];
            }
        } else {
            let (lo, hi) = (
                self.row_off[b as usize] as usize,
                self.row_off[b as usize + 1] as usize,
            );
            for (i, w) in self.row_idx[lo..hi].iter().zip(&self.row_w[lo..hi]) {
                let q = p[*i as usize];
                x += q * w[0];
                t1 += q * w[1];
                t2 += q * w[2];
            }
        }
        (x, t1, t2)
    }

    fn ensure_topology(&self, out: &mut LimitMesh) -> bool {
        let n = self.recipe.len();
        let same = out.level == self.level
            && out.positions.len() == n
            && out.normals.len() == n
            && out.quads.len() == self.quads.len();
        if !same {
            out.positions = vec![Point3::ZERO; n];
            out.normals = vec![Dir3::Z; n];
            out.quads = self.quads.clone();
            out.quad_face = self.quad_face.clone();
            out.level = self.level;
        }
        same
    }

    /// Area-weighted fan normal (the fallback of `refine` for degenerate tangents).
    fn fan_normal(&self, v: usize, pos: &[Point3]) -> Dir3 {
        let mut acc = Vec3::ZERO;
        for &f in &self.ring_faces[self.ring_off[v] as usize..self.ring_off[v + 1] as usize] {
            if f == NONE {
                continue;
            }
            let q = self.quads[f as usize];
            for i in 0..4 {
                acc += pos[q[i] as usize].cross(pos[q[(i + 1) % 4] as usize]);
            }
        }
        let len = acc.length();
        if len > 1e-300 && len.is_finite() {
            Dir3::new_unchecked(acc / len)
        } else {
            Dir3::Z
        }
    }

    /// Recompute every display point and normal from cage positions. `out` takes the table's
    /// quads and level if its sizes do not match. Panics if the cage has a different vertex
    /// count than the one the table was built for.
    pub fn apply(&self, cage: &SubdCage, out: &mut LimitMesh) {
        let p = self.dense_positions(cage);
        self.ensure_topology(out);
        let degenerate = AtomicBool::new(false);
        out.positions
            .par_iter_mut()
            .zip(out.normals.par_iter_mut())
            .enumerate()
            .with_min_len(4096)
            .for_each(|(v, (x, nrm))| {
                let (pos, t1, t2) = self.eval_vertex(v, &p);
                *x = pos;
                *nrm = normal_of(t1, t2).unwrap_or_else(|| {
                    degenerate.store(true, Ordering::Relaxed);
                    Dir3::Z
                });
            });
        if degenerate.load(Ordering::Relaxed) {
            for v in 0..self.recipe.len() {
                let (_, t1, t2) = self.eval_vertex(v, &p);
                if normal_of(t1, t2).is_none() {
                    out.normals[v] = self.fan_normal(v, &out.positions);
                }
            }
        }
    }

    /// Recompute only the display points that depend on `moved`; returns them (ascending).
    /// `out` must hold an earlier `apply` of this table (otherwise a full `apply` runs and
    /// every display vertex is returned).
    pub fn apply_partial(
        &self,
        cage: &SubdCage,
        moved: &[VertId],
        out: &mut LimitMesh,
    ) -> Vec<u32> {
        if !self.ensure_topology(out) {
            self.apply(cage, out);
            return (0..self.recipe.len() as u32).collect();
        }
        let p = self.dense_positions(cage);
        let mut touched = Vec::new();
        for m in moved {
            let Some(&d) = self.dense_of.get(m.0 as usize) else {
                continue;
            };
            if d == NONE {
                continue;
            }
            let d = d as usize;
            for &b in &self.vb[self.vb_off[d] as usize..self.vb_off[d + 1] as usize] {
                let b = b as usize;
                touched.extend_from_slice(
                    &self.bm[self.bm_off[b] as usize..self.bm_off[b + 1] as usize],
                );
            }
            for &r in &self.vr[self.vr_off[d] as usize..self.vr_off[d + 1] as usize] {
                touched.push(self.row_vertex[r as usize]);
            }
        }
        touched.sort_unstable();
        touched.dedup();
        let vals: Vec<(Point3, Option<Dir3>)> = touched
            .par_iter()
            .with_min_len(1024)
            .map(|&v| {
                let (pos, t1, t2) = self.eval_vertex(v as usize, &p);
                (pos, normal_of(t1, t2))
            })
            .collect();
        let mut fallback = Vec::new();
        for (&v, (pos, n)) in touched.iter().zip(&vals) {
            out.positions[v as usize] = *pos;
            match n {
                Some(n) => out.normals[v as usize] = *n,
                None => fallback.push(v as usize),
            }
        }
        for v in fallback {
            out.normals[v] = self.fan_normal(v, &out.positions);
        }
        touched
    }
}

fn normal_of(t1: Vec3, t2: Vec3) -> Option<Dir3> {
    let n = t1.cross(t2);
    let len = n.length();
    (len > 1e-300 && len.is_finite()).then(|| Dir3::new_unchecked(n / len))
}
