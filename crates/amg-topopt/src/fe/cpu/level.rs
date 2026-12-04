//! One grid level of the CPU voxel operator: geometry and moduli ([`Level`]), node
//! constraints ([`Cons`]), the matrix-free node-wise operator, its diagonal, its assembled
//! matrix (coarsest level) and the trilinear transfers between levels.
//!
//! The constrained operator of a level is `A = P K P + d (I − P)` (note §5.4), node by node:
//! `P` is the node's free-subspace projector and `d` its scale (the mean of the diagonal of
//! its 3×3 stiffness block), so `A` is SPD and the solution has no component in the
//! constrained directions. Every output entry is computed by one task in a fixed order, so the
//! results are bit-identical for any thread count.

use std::collections::BTreeMap;

use amg_compute::sparse::SymCsr;
use rayon::prelude::*;

use crate::TopoptError;
use crate::bc::node_projector;
use crate::fe::h8::{LOCAL_OF_OFFSET, NODE_OFFSETS};

/// Projector index of a free node (`P = I`).
pub(crate) const FREE: u32 = 0;
/// Projector index of a fully fixed node (`P = 0`): an inactive node or one fixed in every
/// direction.
pub(crate) const ZERO: u32 = 1;

/// Geometry and coefficients of one level.
pub(crate) struct Level {
    /// Cells per axis.
    pub cells: [usize; 3],
    /// Nodes per axis (`cells + 1`).
    pub nodes: [usize; 3],
    /// Cell size, mm.
    pub h: [f64; 3],
    /// Unit-modulus element stiffness of this level's cell, row-major 24×24.
    pub ke: Vec<f64>,
    /// Young's modulus per cell, MPa (0 for padding cells of a coarse level).
    pub moduli: Vec<f64>,
    /// Cells that hold material (fine: `Design` or `Preserve`; coarse: any active child).
    pub active_cell: Vec<bool>,
    /// Nodes with an active adjacent cell; the others are fixed at 0 (note §5.2).
    pub active_node: Vec<bool>,
    /// `d` per node: the mean diagonal entry of the node's stiffness block (1 where it is 0).
    pub dscale: Vec<f64>,
}

/// Constraint projectors of one level: an index per node into `table` ([`FREE`], [`ZERO`] or a
/// general 3×3 projector, row-major).
#[derive(Clone, Debug)]
pub(crate) struct Cons {
    /// Effective projector per node (inactive nodes are [`ZERO`]).
    pub proj: Vec<u32>,
    /// Projector from the boundary conditions alone (what coarsening reads).
    pub bc: Vec<u32>,
    /// The projectors; `table[0] = I`, `table[1] = 0`.
    pub table: Vec<[f64; 9]>,
}

const IDENTITY: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// `m·v` for a row-major 3×3 matrix.
#[inline]
fn mat3(m: &[f64; 9], v: [f64; 3]) -> [f64; 3] {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ]
}

/// `a·b` for row-major 3×3 matrices.
fn mul3(a: &[f64; 9], b: &[f64; 9]) -> [f64; 9] {
    let mut out = [0.0; 9];
    for r in 0..3 {
        for c in 0..3 {
            out[3 * r + c] = a[3 * r] * b[c] + a[3 * r + 1] * b[3 + c] + a[3 * r + 2] * b[6 + c];
        }
    }
    out
}

/// Interns projectors by their bits.
struct Interner {
    table: Vec<[f64; 9]>,
    index: BTreeMap<[u64; 9], u32>,
}

impl Interner {
    fn new() -> Self {
        Interner {
            table: vec![IDENTITY, [0.0; 9]],
            index: BTreeMap::new(),
        }
    }

    fn intern(&mut self, p: [f64; 9]) -> u32 {
        if p == IDENTITY {
            return FREE;
        }
        if p.iter().all(|&v| v == 0.0) {
            return ZERO;
        }
        let key = p.map(f64::to_bits);
        if let Some(&i) = self.index.get(&key) {
            return i;
        }
        let i = self.table.len() as u32;
        self.table.push(p);
        self.index.insert(key, i);
        i
    }
}

impl Cons {
    /// Fine-level constraints from per-node constrained subspaces `C = I − P` (several per
    /// node combine), with the inactive nodes of `level` fixed.
    pub fn fine(level: &Level, constrained: &BTreeMap<u32, Vec<[f64; 9]>>) -> Cons {
        let n = level.active_node.len();
        let mut it = Interner::new();
        let mut bc = vec![FREE; n];
        for (&node, cs) in constrained {
            bc[node as usize] = it.intern(node_projector(cs));
        }
        Cons::finish(level, bc, it)
    }

    /// The next coarser level's constraints: a coarse node takes the span of the constrained
    /// directions of the active fine nodes it interpolates to (its trilinear support), and is
    /// fixed when it has no active cell (note §5.4: "fixed in an axis if any of its fine
    /// children is").
    pub fn coarsen(&self, fine: &Level, coarse: &Level) -> Cons {
        let [cnx, cny, cnz] = coarse.nodes;
        let [fnx, fny, fnz] = fine.nodes;
        let mut it = Interner::new();
        let mut bc = vec![FREE; cnx * cny * cnz];
        for ck in 0..cnz {
            for cj in 0..cny {
                for ci in 0..cnx {
                    let mut cs: Vec<[f64; 9]> = Vec::new();
                    for fk in support(ck, fnz) {
                        for fj in support(cj, fny) {
                            for fi in support(ci, fnx) {
                                let f = fi + fnx * (fj + fny * fk);
                                let p = self.bc[f];
                                if p != FREE && fine.active_node[f] {
                                    let t = &self.table[p as usize];
                                    let mut c = [0.0; 9];
                                    for (i, v) in c.iter_mut().enumerate() {
                                        *v = IDENTITY[i] - t[i];
                                    }
                                    cs.push(c);
                                }
                            }
                        }
                    }
                    if !cs.is_empty() {
                        bc[ci + cnx * (cj + cny * ck)] = it.intern(node_projector(&cs));
                    }
                }
            }
        }
        Cons::finish(coarse, bc, it)
    }

    fn finish(level: &Level, bc: Vec<u32>, it: Interner) -> Cons {
        let proj = bc
            .iter()
            .zip(&level.active_node)
            .map(|(&p, &a)| if a { p } else { ZERO })
            .collect();
        Cons {
            proj,
            bc,
            table: it.table,
        }
    }

    /// `P_n v`.
    #[inline]
    pub fn project(&self, n: usize, v: [f64; 3]) -> [f64; 3] {
        match self.proj[n] {
            FREE => v,
            ZERO => [0.0; 3],
            p => mat3(&self.table[p as usize], v),
        }
    }
}

/// Fine node indices (along one axis of `nf` nodes) in the trilinear support of coarse node
/// `c`: `2c − 1 ..= 2c + 1` inside the grid.
fn support(c: usize, nf: usize) -> impl Iterator<Item = usize> {
    let lo = (2 * c).saturating_sub(1);
    let hi = (2 * c + 1).min(nf - 1);
    lo..=hi
}

/// Prolongation weight of a fine node at signed offset `d` from `2c` (per axis).
#[inline]
fn weight(f: usize, c: usize) -> f64 {
    if f == 2 * c { 1.0 } else { 0.5 }
}

impl Level {
    /// The fine level of a `cells` grid of cell size `h`, with unit moduli until
    /// [`Level::set_moduli`].
    pub fn fine(cells: [usize; 3], h: [f64; 3], nu: f64, active_cell: Vec<bool>) -> Level {
        let mut l = Level {
            cells,
            nodes: cells.map(|c| c + 1),
            h,
            ke: flat_ke(h, nu),
            moduli: vec![1.0; active_cell.len()],
            active_node: Vec::new(),
            active_cell,
            dscale: Vec::new(),
        };
        l.active_node = l.node_activity();
        l.refresh_scale();
        l
    }

    /// The re-discretised next coarser level (cells `⌈c/2⌉` per axis, cell size `2h`, moduli
    /// the mean of the 8 fine children with padding children as 0; Wu et al. 2016, as CMP-05's
    /// `Q1Poisson::coarsen`).
    pub fn coarsen(&self, nu: f64) -> Level {
        let cells = self.cells.map(|c| c.div_ceil(2));
        let count = cells[0] * cells[1] * cells[2];
        let active_cell = (0..count)
            .into_par_iter()
            .map(|e| self.children(cells, e).any(|f| self.active_cell[f]))
            .collect();
        let h = self.h.map(|v| 2.0 * v);
        let mut l = Level {
            cells,
            nodes: cells.map(|c| c + 1),
            h,
            ke: flat_ke(h, nu),
            moduli: vec![0.0; count],
            active_node: Vec::new(),
            active_cell,
            dscale: Vec::new(),
        };
        l.active_node = l.node_activity();
        l.average_from(self);
        l
    }

    /// Fine children (inside the fine grid) of coarse cell `e` of a `cells` grid, in fixed
    /// order.
    fn children(&self, cells: [usize; 3], e: usize) -> impl Iterator<Item = usize> + '_ {
        let (i, j, k) = (
            e % cells[0],
            (e / cells[0]) % cells[1],
            e / (cells[0] * cells[1]),
        );
        let [fx, fy, fz] = self.cells;
        (0..8).filter_map(move |c| {
            let (a, b, d) = (2 * i + (c & 1), 2 * j + ((c >> 1) & 1), 2 * k + (c >> 2));
            (a < fx && b < fy && d < fz).then_some(a + fx * (b + fy * d))
        })
    }

    /// Re-averages this (coarse) level's moduli from `fine` and refreshes the node scales.
    pub fn average_from(&mut self, fine: &Level) {
        let cells = self.cells;
        let moduli: Vec<f64> = (0..self.moduli.len())
            .into_par_iter()
            .map(|e| {
                let mut s = 0.0;
                for f in fine.children(cells, e) {
                    s += fine.moduli[f];
                }
                0.125 * s
            })
            .collect();
        self.moduli = moduli;
        self.refresh_scale();
    }

    /// Sets the fine moduli and refreshes the node scales.
    pub fn set_moduli(&mut self, moduli: Vec<f64>) {
        self.moduli = moduli;
        self.refresh_scale();
    }

    fn node_activity(&self) -> Vec<bool> {
        let [nx, ny, nz] = self.nodes;
        (0..nx * ny * nz)
            .into_par_iter()
            .map(|n| {
                let ijk = [n % nx, (n / nx) % ny, n / (nx * ny)];
                let mut any = false;
                self.for_each_cell(ijk, |e, _| any |= self.active_cell[e]);
                any
            })
            .collect()
    }

    fn refresh_scale(&mut self) {
        let [nx, ny, nz] = self.nodes;
        self.dscale = (0..nx * ny * nz)
            .into_par_iter()
            .map(|n| {
                let b = self.node_block(n);
                let d = (b[0] + b[4] + b[8]) / 3.0;
                if d > 0.0 && d.is_finite() { d } else { 1.0 }
            })
            .collect();
    }

    /// Number of DOFs.
    pub fn dofs(&self) -> usize {
        3 * self.nodes[0] * self.nodes[1] * self.nodes[2]
    }

    /// Calls `f(cell, local node index)` for each cell adjacent to node `ijk`, in fixed order.
    #[inline]
    pub fn for_each_cell(&self, ijk: [usize; 3], mut f: impl FnMut(usize, usize)) {
        let [cx, cy, cz] = self.cells;
        for ez in 0..2 {
            if ijk[2] + ez == 0 || ijk[2] + ez > cz {
                continue;
            }
            let ek = ijk[2] + ez - 1;
            for ey in 0..2 {
                if ijk[1] + ey == 0 || ijk[1] + ey > cy {
                    continue;
                }
                let ej = ijk[1] + ey - 1;
                for ex in 0..2 {
                    if ijk[0] + ex == 0 || ijk[0] + ex > cx {
                        continue;
                    }
                    let ei = ijk[0] + ex - 1;
                    let a = LOCAL_OF_OFFSET[(1 - ex) + 2 * (1 - ey) + 4 * (1 - ez)];
                    f(ei + cx * (ej + cy * ek), a);
                }
            }
        }
    }

    /// Node indices of cell `e` in local order.
    #[inline]
    pub fn cell_nodes(&self, e: usize) -> [usize; 8] {
        let [cx, cy, _] = self.cells;
        let [nx, ny, _] = self.nodes;
        let (i, j, k) = (e % cx, (e / cx) % cy, e / (cx * cy));
        NODE_OFFSETS.map(|o| (i + o[0]) + nx * ((j + o[1]) + ny * (k + o[2])))
    }

    /// The 3×3 stiffness block `K_nn` of node `n` (row-major).
    pub fn node_block(&self, n: usize) -> [f64; 9] {
        let [nx, ny, _] = self.nodes;
        let ijk = [n % nx, (n / nx) % ny, n / (nx * ny)];
        let mut b = [0.0; 9];
        self.for_each_cell(ijk, |e, a| {
            let m = self.moduli[e];
            for r in 0..3 {
                for c in 0..3 {
                    b[3 * r + c] += m * self.ke[(3 * a + r) * 24 + 3 * a + c];
                }
            }
        });
        b
    }

    /// `y = A x` with `A = P K P + d (I − P)` (node-wise gather, no scatter).
    pub fn apply(&self, cons: &Cons, x: &[f64], y: &mut [f64]) {
        let [nx, ny, _] = self.nodes;
        y.par_chunks_mut(3 * nx).enumerate().for_each(|(row, yr)| {
            let (j, k) = (row % ny, row / ny);
            for i in 0..nx {
                let n = i + nx * (j + ny * k);
                let xn = [x[3 * n], x[3 * n + 1], x[3 * n + 2]];
                let p = cons.proj[n];
                let d = self.dscale[n];
                let out = if p == ZERO {
                    xn.map(|v| d * v)
                } else {
                    let mut acc = [0.0; 3];
                    self.for_each_cell([i, j, k], |e, a| {
                        let m = self.moduli[e];
                        if m == 0.0 {
                            return;
                        }
                        let mut xe = [0.0; 24];
                        for (b, &q) in self.cell_nodes(e).iter().enumerate() {
                            let v = cons.project(q, [x[3 * q], x[3 * q + 1], x[3 * q + 2]]);
                            xe[3 * b..3 * b + 3].copy_from_slice(&v);
                        }
                        for (r, acc) in acc.iter_mut().enumerate() {
                            let row = &self.ke[(3 * a + r) * 24..(3 * a + r + 1) * 24];
                            let mut s = 0.0;
                            for (kv, xv) in row.iter().zip(&xe) {
                                s += kv * xv;
                            }
                            *acc += m * s;
                        }
                    });
                    if p == FREE {
                        acc
                    } else {
                        let t = &cons.table[p as usize];
                        let (pa, px) = (mat3(t, acc), mat3(t, xn));
                        [0, 1, 2].map(|r| pa[r] + d * (xn[r] - px[r]))
                    }
                };
                yr[3 * i..3 * i + 3].copy_from_slice(&out);
            }
        });
    }

    /// The diagonal of `A`.
    pub fn diagonal(&self, cons: &Cons) -> Vec<f64> {
        let mut out = vec![0.0; self.dofs()];
        out.par_chunks_mut(3).enumerate().for_each(|(n, o)| {
            let d = self.dscale[n];
            match cons.proj[n] {
                ZERO => o.fill(d),
                FREE => {
                    let b = self.node_block(n);
                    o.copy_from_slice(&[b[0], b[4], b[8]]);
                }
                p => {
                    let t = &cons.table[p as usize];
                    let pkp = mul3(&mul3(t, &self.node_block(n)), t);
                    for r in 0..3 {
                        o[r] = pkp[4 * r] + d * (1.0 - t[4 * r]);
                    }
                }
            }
        });
        out
    }

    /// The 3×3 block `K_nm` between nodes `n` and `m` (neighbours or equal).
    fn coupling(&self, n: [usize; 3], m: [usize; 3]) -> [f64; 9] {
        let [cx, cy, _] = self.cells;
        let mut range = [[0usize; 2]; 3];
        let mut len = [0usize; 3];
        for a in 0..3 {
            let lo = n[a].max(m[a]).saturating_sub(1);
            let hi = n[a].min(m[a]).min(self.cells[a].saturating_sub(1));
            for c in lo..=hi {
                if c + 1 >= n[a] && c <= n[a] && c + 1 >= m[a] && c <= m[a] {
                    range[a][len[a]] = c;
                    len[a] += 1;
                }
            }
        }
        let mut b = [0.0; 9];
        for &k in &range[2][..len[2]] {
            for &j in &range[1][..len[1]] {
                for &i in &range[0][..len[0]] {
                    let e = i + cx * (j + cy * k);
                    let loc = |p: [usize; 3]| {
                        LOCAL_OF_OFFSET[(p[0] - i) + 2 * (p[1] - j) + 4 * (p[2] - k)]
                    };
                    let (an, am) = (loc(n), loc(m));
                    let em = self.moduli[e];
                    for r in 0..3 {
                        for c in 0..3 {
                            b[3 * r + c] += em * self.ke[(3 * an + r) * 24 + 3 * am + c];
                        }
                    }
                }
            }
        }
        b
    }

    /// The assembled matrix of `A` in f64 (upper CSR). Rows of [`ZERO`] nodes hold only their
    /// diagonal; the pattern depends on the constraints only (zero couplings are stored), so a
    /// moduli change keeps it.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] when the level exceeds the u32 index range of `SymCsr`.
    pub fn assemble(&self, cons: &Cons) -> Result<SymCsr, TopoptError> {
        let [nx, ny, nz] = self.nodes;
        let count = nx * ny * nz;
        let rows: Vec<[(Vec<u32>, Vec<f64>); 3]> = (0..count)
            .into_par_iter()
            .map(|n| {
                let ijk = [n % nx, (n / nx) % ny, n / (nx * ny)];
                let mut rows: [(Vec<u32>, Vec<f64>); 3] = Default::default();
                let pn = cons.proj[n];
                if pn == ZERO {
                    for (r, row) in rows.iter_mut().enumerate() {
                        row.0.push((3 * n + r) as u32);
                        row.1.push(self.dscale[n]);
                    }
                    return rows;
                }
                for dz in -1i64..=1 {
                    for dy in -1i64..=1 {
                        for dx in -1i64..=1 {
                            let q = [ijk[0] as i64 + dx, ijk[1] as i64 + dy, ijk[2] as i64 + dz];
                            if (0..3).any(|a| q[a] < 0 || q[a] >= self.nodes[a] as i64) {
                                continue;
                            }
                            let q = q.map(|v| v as usize);
                            let m = q[0] + nx * (q[1] + ny * q[2]);
                            if m < n || cons.proj[m] == ZERO {
                                continue;
                            }
                            let mut b = self.coupling(ijk, q);
                            if pn != FREE {
                                b = mul3(&cons.table[pn as usize], &b);
                            }
                            let pm = cons.proj[m];
                            if pm != FREE {
                                b = mul3(&b, &cons.table[pm as usize]);
                            }
                            if m == n && pn != FREE {
                                let t = &cons.table[pn as usize];
                                for (i, v) in b.iter_mut().enumerate() {
                                    *v += self.dscale[n] * (IDENTITY[i] - t[i]);
                                }
                            }
                            for (r, row) in rows.iter_mut().enumerate() {
                                for c in 0..3 {
                                    if m == n && c < r {
                                        continue;
                                    }
                                    row.0.push((3 * m + c) as u32);
                                    row.1.push(b[3 * r + c]);
                                }
                            }
                        }
                    }
                }
                rows
            })
            .collect();
        let total: usize = rows.iter().flatten().map(|r| r.0.len()).sum();
        let mut row_ptr = Vec::with_capacity(3 * count + 1);
        let mut cols = Vec::with_capacity(total);
        let mut vals = Vec::with_capacity(total);
        row_ptr.push(0);
        for (c, v) in rows.into_iter().flatten() {
            cols.extend_from_slice(&c);
            vals.extend_from_slice(&v);
            row_ptr.push(cols.len());
        }
        SymCsr::from_raw(3 * count, row_ptr, cols, vals)
            .map_err(|e| TopoptError::Invalid(format!("coarse voxel matrix: {e}")))
    }
}

/// `out = P_c Rᵀ P_f r` (restriction, the transpose of [`prolong_add`]); gathers per coarse
/// node.
pub(crate) fn restrict(
    fine: &Level,
    fcons: &Cons,
    coarse: &Level,
    ccons: &Cons,
    r: &[f64],
    out: &mut [f64],
) {
    let [fnx, fny, fnz] = fine.nodes;
    let [cnx, cny, _] = coarse.nodes;
    out.par_chunks_mut(3 * cnx)
        .enumerate()
        .for_each(|(row, orow)| {
            let (cj, ck) = (row % cny, row / cny);
            for ci in 0..cnx {
                let mut acc = [0.0; 3];
                for fk in support(ck, fnz) {
                    let wk = weight(fk, ck);
                    for fj in support(cj, fny) {
                        let wjk = weight(fj, cj) * wk;
                        for fi in support(ci, fnx) {
                            let w = weight(fi, ci) * wjk;
                            let f = fi + fnx * (fj + fny * fk);
                            let v = fcons.project(f, [r[3 * f], r[3 * f + 1], r[3 * f + 2]]);
                            for c in 0..3 {
                                acc[c] += w * v[c];
                            }
                        }
                    }
                }
                let c = ci + cnx * (cj + cny * ck);
                orow[3 * ci..3 * ci + 3].copy_from_slice(&ccons.project(c, acc));
            }
        });
}

/// Coarse nodes (and weights) a fine node interpolates from along one axis.
#[inline]
fn parents(f: usize) -> ([usize; 2], [f64; 2], usize) {
    if f.is_multiple_of(2) {
        ([f / 2, 0], [1.0, 0.0], 1)
    } else {
        ([f / 2, f / 2 + 1], [0.5, 0.5], 2)
    }
}

/// `x += P_f T P_c xc` (trilinear prolongation); gathers per fine node.
pub(crate) fn prolong_add(
    fine: &Level,
    fcons: &Cons,
    coarse: &Level,
    ccons: &Cons,
    xc: &[f64],
    x: &mut [f64],
) {
    let [fnx, fny, _] = fine.nodes;
    let [cnx, cny, _] = coarse.nodes;
    x.par_chunks_mut(3 * fnx)
        .enumerate()
        .for_each(|(row, xrow)| {
            let (fj, fk) = (row % fny, row / fny);
            let (pk, wk, nk) = parents(fk);
            let (pj, wj, nj) = parents(fj);
            for fi in 0..fnx {
                let f = fi + fnx * (fj + fny * fk);
                if fcons.proj[f] == ZERO {
                    continue;
                }
                let (pi, wi, ni) = parents(fi);
                let mut acc = [0.0; 3];
                for a in 0..nk {
                    for b in 0..nj {
                        for c in 0..ni {
                            let w = wk[a] * wj[b] * wi[c];
                            let q = pi[c] + cnx * (pj[b] + cny * pk[a]);
                            let v = ccons.project(q, [xc[3 * q], xc[3 * q + 1], xc[3 * q + 2]]);
                            for d in 0..3 {
                                acc[d] += w * v[d];
                            }
                        }
                    }
                }
                let v = fcons.project(f, acc);
                for d in 0..3 {
                    xrow[3 * fi + d] += v[d];
                }
            }
        });
}

/// `h8_stiffness` flattened row-major.
fn flat_ke(h: [f64; 3], nu: f64) -> Vec<f64> {
    crate::fe::h8::h8_stiffness(h, nu)
        .iter()
        .flatten()
        .copied()
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bc::NodeConstraint;
    use amg_core::Vec3;

    /// A small level with pseudo-random moduli and some inactive cells.
    fn level(cells: [usize; 3]) -> Level {
        let count = cells[0] * cells[1] * cells[2];
        let active = (0..count).map(|e| e % 7 != 3).collect();
        let mut l = Level::fine(cells, [1.0, 1.5, 0.8], 0.3, active);
        l.set_moduli((0..count).map(|e| 0.1 + ((e * 37) % 11) as f64).collect());
        l
    }

    fn cons(l: &Level) -> Cons {
        let mut m: BTreeMap<u32, Vec<[f64; 9]>> = BTreeMap::new();
        let c = |k: NodeConstraint| k.constrained().unwrap();
        for n in 0..l.nodes[1] * l.nodes[2] {
            // x = 0 face fixed.
            m.entry((n * l.nodes[0]) as u32)
                .or_default()
                .push(c(NodeConstraint::Fixed { axes: 7 }));
        }
        m.entry(7).or_default().push(c(NodeConstraint::Normal {
            n: Vec3::new(1.0, 2.0, 3.0),
        }));
        m.entry(9).or_default().push(c(NodeConstraint::Line {
            t: Vec3::new(-1.0, 0.5, 0.2),
        }));
        m.entry(9)
            .or_default()
            .push(c(NodeConstraint::Fixed { axes: 1 }));
        Cons::fine(l, &m)
    }

    fn pseudo(n: usize, seed: u64) -> Vec<f64> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                ((s >> 11) as f64 / (1u64 << 53) as f64) - 0.5
            })
            .collect()
    }

    #[test]
    fn matrix_free_operator_equals_its_assembly_and_diagonal() {
        let l = level([4, 3, 5]);
        let c = cons(&l);
        let a = l.assemble(&c).unwrap();
        let x = pseudo(l.dofs(), 1);
        let mut y = vec![0.0; l.dofs()];
        let mut z = vec![0.0; l.dofs()];
        l.apply(&c, &x, &mut y);
        a.spmv(&x, &mut z);
        let scale = y.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        for (p, q) in y.iter().zip(&z) {
            assert!((p - q).abs() <= 1e-12 * scale, "{p} vs {q}");
        }
        let d = l.diagonal(&c);
        for (i, v) in d.iter().enumerate() {
            assert!((v - a.get(i, i)).abs() <= 1e-12 * scale, "{i}: {v}");
        }
    }

    #[test]
    fn restriction_is_the_transpose_of_prolongation() {
        let fine = level([5, 4, 3]);
        let coarse = fine.coarsen(0.3);
        assert_eq!(coarse.cells, [3, 2, 2]);
        let fc = cons(&fine);
        let cc = fc.coarsen(&fine, &coarse);
        let xf = pseudo(fine.dofs(), 2);
        let xc = pseudo(coarse.dofs(), 3);
        let mut px = vec![0.0; fine.dofs()];
        prolong_add(&fine, &fc, &coarse, &cc, &xc, &mut px);
        let mut rx = vec![0.0; coarse.dofs()];
        restrict(&fine, &fc, &coarse, &cc, &xf, &mut rx);
        let lhs: f64 = px.iter().zip(&xf).map(|(a, b)| a * b).sum();
        let rhs: f64 = rx.iter().zip(&xc).map(|(a, b)| a * b).sum();
        assert!(
            (lhs - rhs).abs() < 1e-12 * lhs.abs().max(1.0),
            "{lhs} vs {rhs}"
        );
        // The x = 0 face stays fixed on the coarse level.
        for n in 0..coarse.nodes[1] * coarse.nodes[2] {
            assert_eq!(cc.proj[n * coarse.nodes[0]], ZERO);
        }
    }

    #[test]
    fn coarse_moduli_are_child_means() {
        let fine = level([3, 2, 2]);
        let coarse = fine.coarsen(0.3);
        // Coarse cell 1 (x = 1) has 4 real children (x = 2) and 4 padding ones.
        let kids: f64 = [2usize, 5, 8, 11].iter().map(|&e| fine.moduli[e]).sum();
        assert!((coarse.moduli[1] - kids / 8.0).abs() < 1e-15);
    }
}
