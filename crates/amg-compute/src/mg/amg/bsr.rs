//! Block-row sparse matrices in f64 for the AMG setup: the full system matrix by node blocks,
//! the prolongator and the Galerkin products. Rows are built and stored in fixed chunks, so
//! assembly is parallel without a second copy, and every result is independent of the thread
//! count.

use rayon::prelude::*;

use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// Block rows per chunk (and per rayon task).
pub(super) const CHUNK: usize = 256;

#[derive(Clone, Debug)]
struct Chunk {
    /// Offsets of the chunk's rows into `cols` (one more than its rows).
    ptr: Vec<u32>,
    cols: Vec<u32>,
    /// `br·bc` values per entry of `cols`, row-major.
    vals: Vec<f64>,
}

/// A sparse matrix of `br × bc` blocks with `nrows` block rows and `ncols` block columns;
/// columns ascend within a row.
#[derive(Clone, Debug)]
pub(super) struct Bsr {
    pub(super) nrows: usize,
    pub(super) ncols: usize,
    pub(super) br: usize,
    pub(super) bc: usize,
    chunks: Vec<Chunk>,
}

/// The blocks of one column of a [`Bsr`]: `(row, position within the row)`, rows ascending.
#[derive(Debug)]
pub(super) struct ColIndex {
    pub(super) ptr: Vec<u32>,
    pub(super) entries: Vec<[u32; 2]>,
}

impl ColIndex {
    pub(super) fn col(&self, j: usize) -> &[[u32; 2]] {
        &self.entries[self.ptr[j] as usize..self.ptr[j + 1] as usize]
    }
}

/// Dense accumulator of one sparse block row.
pub(super) struct Accum {
    /// Slot of each block column in `cols`, `u32::MAX` when absent.
    slot: Vec<u32>,
    cols: Vec<u32>,
    vals: Vec<f64>,
    block: usize,
}

impl Accum {
    pub(super) fn new(ncols: usize, block: usize) -> Self {
        Accum {
            slot: vec![u32::MAX; ncols],
            cols: Vec::new(),
            vals: Vec::new(),
            block,
        }
    }

    /// The block of column `j`, zeroed when new.
    pub(super) fn block(&mut self, j: u32) -> &mut [f64] {
        let s = &mut self.slot[j as usize];
        if *s == u32::MAX {
            *s = self.cols.len() as u32;
            self.cols.push(j);
            self.vals.resize(self.vals.len() + self.block, 0.0);
        }
        let at = *s as usize * self.block;
        &mut self.vals[at..at + self.block]
    }

    /// Appends the row to `cols`/`vals`, columns ascending, and resets.
    pub(super) fn flush(&mut self, cols: &mut Vec<u32>, vals: &mut Vec<f64>) {
        let first = cols.len();
        cols.extend_from_slice(&self.cols);
        cols[first..].sort_unstable();
        for &j in &cols[first..] {
            let at = self.slot[j as usize] as usize * self.block;
            vals.extend_from_slice(&self.vals[at..at + self.block]);
            self.slot[j as usize] = u32::MAX;
        }
        self.cols.clear();
        self.vals.clear();
    }
}

/// `c += aᵀ·b` for `a: r × m`, `b: r × n`, `c: m × n`, row-major.
fn add_at_b(c: &mut [f64], a: &[f64], b: &[f64], m: usize, n: usize) {
    for (ar, br) in a.chunks_exact(m).zip(b.chunks_exact(n)) {
        for (cr, &x) in c.chunks_exact_mut(n).zip(ar) {
            for (cv, &y) in cr.iter_mut().zip(br) {
                *cv += x * y;
            }
        }
    }
}

/// [`add_a_b`] with the sizes known at compile time (the compiler unrolls it).
#[inline(always)]
fn add_fixed<const M: usize, const R: usize, const N: usize>(c: &mut [f64], a: &[f64], b: &[f64]) {
    let (c, a, b) = (&mut c[..M * N], &a[..M * R], &b[..R * N]);
    for i in 0..M {
        for j in 0..N {
            let mut s = c[i * N + j];
            for r in 0..R {
                s += a[i * R + r] * b[r * N + j];
            }
            c[i * N + j] = s;
        }
    }
}

/// `c += a·b` for `a: m × r`, `b: r × n`, `c: m × n`, row-major.
#[inline]
pub(super) fn add_a_b(c: &mut [f64], a: &[f64], b: &[f64], r: usize, n: usize) {
    // The sizes of elasticity: 3-DOF nodes on the fine level, 6 rigid-body modes below.
    match (c.len() / n, r, n) {
        (3, 3, 1) => add_fixed::<3, 3, 1>(c, a, b),
        (6, 6, 1) => add_fixed::<6, 6, 1>(c, a, b),
        (3, 3, 6) => add_fixed::<3, 3, 6>(c, a, b),
        (6, 6, 6) => add_fixed::<6, 6, 6>(c, a, b),
        _ => {
            for (cr, ar) in c.chunks_exact_mut(n).zip(a.chunks_exact(r)) {
                for (br, &x) in b.chunks_exact(n).zip(ar) {
                    for (cv, &y) in cr.iter_mut().zip(br) {
                        *cv += x * y;
                    }
                }
            }
        }
    }
}

impl Bsr {
    /// Builds a matrix row by row: `row(scratch, i, cols, vals)` appends the (ascending)
    /// columns and blocks of row `i`.
    pub(super) fn from_rows<S>(
        [nrows, ncols]: [usize; 2],
        [br, bc]: [usize; 2],
        scratch: impl Fn() -> S + Sync + Send,
        row: impl Fn(&mut S, usize, &mut Vec<u32>, &mut Vec<f64>) + Sync + Send,
    ) -> Bsr {
        let chunks = (0..nrows.div_ceil(CHUNK))
            .into_par_iter()
            .map_init(scratch, |s, c| {
                let rows = c * CHUNK..((c + 1) * CHUNK).min(nrows);
                let mut ch = Chunk {
                    ptr: Vec::with_capacity(rows.len() + 1),
                    cols: Vec::new(),
                    vals: Vec::new(),
                };
                ch.ptr.push(0);
                for i in rows {
                    row(s, i, &mut ch.cols, &mut ch.vals);
                    ch.ptr.push(ch.cols.len() as u32);
                }
                ch.cols.shrink_to_fit();
                ch.vals.shrink_to_fit();
                ch
            })
            .collect();
        Bsr {
            nrows,
            ncols,
            br,
            bc,
            chunks,
        }
    }

    /// Columns and blocks of row `i`.
    pub(super) fn row(&self, i: usize) -> (&[u32], &[f64]) {
        let (c, r) = (&self.chunks[i / CHUNK], i % CHUNK);
        let (s, e) = (c.ptr[r] as usize, c.ptr[r + 1] as usize);
        let b = self.br * self.bc;
        (&c.cols[s..e], &c.vals[s * b..e * b])
    }

    /// Stored blocks.
    pub(super) fn blocks(&self) -> usize {
        self.chunks.iter().map(|c| c.cols.len()).sum()
    }

    /// Where every block column has its blocks.
    pub(super) fn col_index(&self) -> ComputeResult<ColIndex> {
        if u32::try_from(self.blocks()).is_err() {
            return Err(ComputeError::Shape(format!(
                "AMG: {} blocks exceed the u32 index range",
                self.blocks()
            )));
        }
        let mut ptr = vec![0u32; self.ncols + 1];
        for &j in self.chunks.iter().flat_map(|c| &c.cols) {
            ptr[j as usize + 1] += 1;
        }
        for j in 0..self.ncols {
            ptr[j + 1] += ptr[j];
        }
        let mut next = ptr.clone();
        let mut entries = vec![[0u32; 2]; ptr[self.ncols] as usize];
        for i in 0..self.nrows {
            for (k, &j) in self.row(i).0.iter().enumerate() {
                let at = &mut next[j as usize];
                entries[*at as usize] = [i as u32, k as u32];
                *at += 1;
            }
        }
        Ok(ColIndex { ptr, entries })
    }

    /// The full matrix `a` (both triangles) in `bs × bs` node blocks. Off-diagonal blocks
    /// without a non-zero are left out; the diagonal block is always stored.
    pub(super) fn from_sym(a: &SymCsr, bs: usize) -> ComputeResult<Bsr> {
        let nodes = a.n() / bs;
        let (rp, cols, vals) = (a.row_ptr(), a.cols(), a.vals());
        // The upper block pattern (no values).
        let upper = Bsr::from_rows(
            [nodes, nodes],
            [0, 0],
            || (),
            |(), p, out, _| {
                let first = out.len();
                out.push(p as u32);
                for r in bs * p..bs * (p + 1) {
                    for k in rp[r]..rp[r + 1] {
                        let q = cols[k] / bs as u32;
                        if vals[k] != 0.0 && out.last() != Some(&q) {
                            out.push(q);
                        }
                    }
                }
                out[first..].sort_unstable();
                let mut w = first;
                for k in first..out.len() {
                    if w == first || out[k] != out[w - 1] {
                        out[w] = out[k];
                        w += 1;
                    }
                }
                out.truncate(w);
            },
        );
        let lower = upper.col_index()?;
        let b = bs * bs;
        Ok(Bsr::from_rows(
            [nodes, nodes],
            [bs, bs],
            || (),
            |(), p, out, v| {
                // Lower blocks: the transposes of the blocks (q, p), q < p.
                for &[q, _] in lower.col(p) {
                    let q = q as usize;
                    if q == p {
                        continue;
                    }
                    let at = v.len();
                    v.resize(at + b, 0.0);
                    out.push(q as u32);
                    for s in 0..bs {
                        let row = rp[bs * q + s]..rp[bs * q + s + 1];
                        let from = row.start
                            + cols[row.clone()].partition_point(|&c| (c as usize) < bs * p);
                        for k in from..row.end {
                            let c = cols[k] as usize;
                            if c >= bs * (p + 1) {
                                break;
                            }
                            v[at + (c - bs * p) * bs + s] = vals[k];
                        }
                    }
                }
                let (up, _) = upper.row(p);
                let at = v.len();
                v.resize(at + up.len() * b, 0.0);
                out.extend_from_slice(up);
                for s in 0..bs {
                    let mut slot = 0;
                    for k in rp[bs * p + s]..rp[bs * p + s + 1] {
                        if vals[k] == 0.0 {
                            continue;
                        }
                        let (q, d) = (cols[k] / bs as u32, cols[k] as usize % bs);
                        while up[slot] != q {
                            slot += 1;
                        }
                        v[at + slot * b + s * bs + d] = vals[k];
                        if slot == 0 {
                            v[at + d * bs + s] = vals[k];
                        }
                    }
                }
            },
        ))
    }

    /// The scalar diagonal of a square matrix.
    pub(super) fn diagonal(&self) -> Vec<f64> {
        let bs = self.br;
        (0..self.nrows)
            .into_par_iter()
            .with_min_len(CHUNK)
            .flat_map_iter(|p| {
                let (cols, vals) = self.row(p);
                let k = cols.binary_search(&(p as u32)).ok();
                (0..bs).map(move |c| k.map_or(0.0, |k| vals[k * bs * bs + c * (bs + 1)]))
            })
            .collect()
    }

    /// `y = A·x`.
    pub(super) fn spmv(&self, x: &[f64], y: &mut [f64]) {
        let (br, bc) = (self.br, self.bc);
        y.par_chunks_mut(CHUNK * br)
            .enumerate()
            .for_each(|(c, ys)| {
                for (r, yr) in ys.chunks_exact_mut(br).enumerate() {
                    yr.fill(0.0);
                    let (cols, vals) = self.row(c * CHUNK + r);
                    for (&j, v) in cols.iter().zip(vals.chunks_exact(br * bc)) {
                        add_a_b(yr, v, &x[j as usize * bc..(j as usize + 1) * bc], bc, 1);
                    }
                }
            });
    }

    /// `self · other`.
    pub(super) fn mul(&self, other: &Bsr) -> Bsr {
        let (br, bm, bc) = (self.br, self.bc, other.bc);
        Bsr::from_rows(
            [self.nrows, other.ncols],
            [br, bc],
            || Accum::new(other.ncols, br * bc),
            |acc, i, cols, vals| {
                let (ac, av) = self.row(i);
                for (&m, a) in ac.iter().zip(av.chunks_exact(br * bm)) {
                    let (bcols, bv) = other.row(m as usize);
                    for (&j, b) in bcols.iter().zip(bv.chunks_exact(bm * bc)) {
                        add_a_b(acc.block(j), a, b, bm, bc);
                    }
                }
                acc.flush(cols, vals);
            },
        )
    }

    /// The Galerkin product `Pᵀ·(A·P)` from `ap = A·P`, symmetric by construction (the upper
    /// blocks are computed, the lower ones mirrored). `index` is `p.col_index()`.
    pub(super) fn galerkin(p: &Bsr, index: &ColIndex, ap: &Bsr) -> ComputeResult<Bsr> {
        let (br, k) = (p.br, p.bc);
        let b = k * k;
        let upper = Bsr::from_rows(
            [p.ncols, p.ncols],
            [k, k],
            || Accum::new(p.ncols, b),
            |acc, i, cols, vals| {
                for &[node, pos] in index.col(i) {
                    let pb = &p.row(node as usize).1[pos as usize * br * k..][..br * k];
                    let (jc, jv) = ap.row(node as usize);
                    let from = jc.partition_point(|&j| (j as usize) < i);
                    for (&j, v) in jc[from..]
                        .iter()
                        .zip(jv[from * br * k..].chunks_exact(br * k))
                    {
                        add_at_b(acc.block(j), pb, v, k, k);
                    }
                }
                let first = vals.len();
                acc.flush(cols, vals);
                // The diagonal block comes first; symmetrise its rounding.
                if vals.len() > first {
                    let d = &mut vals[first..first + b];
                    for r in 0..k {
                        for c in 0..r {
                            d[r * k + c] = d[c * k + r];
                        }
                    }
                }
            },
        );
        let lower = upper.col_index()?;
        Ok(Bsr::from_rows(
            [p.ncols, p.ncols],
            [k, k],
            || (),
            |(), i, cols, vals| {
                for &[j, pos] in lower.col(i) {
                    if j as usize == i {
                        continue;
                    }
                    let v = &upper.row(j as usize).1[pos as usize * b..][..b];
                    cols.push(j);
                    vals.extend((0..b).map(|e| v[(e % k) * k + e / k]));
                }
                let (uc, uv) = upper.row(i);
                cols.extend_from_slice(uc);
                vals.extend_from_slice(uv);
            },
        ))
    }

    /// Overwrites the diagonal entry `(row, row)` of a square matrix.
    pub(super) fn set_diagonal(&mut self, row: usize, v: f64) {
        let (p, c, bs) = (row / self.br, row % self.br, self.br);
        if let Ok(k) = self.row(p).0.binary_search(&(p as u32)) {
            let ch = &mut self.chunks[p / CHUNK];
            let at = ch.ptr[p % CHUNK] as usize + k;
            ch.vals[at * bs * bs + c * (bs + 1)] = v;
        }
    }

    /// The upper triangle as a scalar [`SymCsr`].
    pub(super) fn to_sym(&self) -> ComputeResult<SymCsr> {
        let bs = self.br;
        let n = self.nrows * bs;
        let mut row_ptr = Vec::with_capacity(n + 1);
        row_ptr.push(0usize);
        let (mut cols, mut vals) = (Vec::new(), Vec::new());
        for p in 0..self.nrows {
            let (pc, pv) = self.row(p);
            let from = pc.partition_point(|&q| (q as usize) < p);
            for r in 0..bs {
                for (k, &q) in pc.iter().enumerate().skip(from) {
                    let first = if q as usize == p { r } else { 0 };
                    for c in first..bs {
                        cols.push(q * bs as u32 + c as u32);
                        vals.push(pv[(k * bs + r) * bs + c]);
                    }
                }
                row_ptr.push(cols.len());
            }
        }
        SymCsr::from_raw(n, row_ptr, cols, vals)
    }

    /// Row offsets (in blocks), columns and values (converted by `conv`) in one piece each, for
    /// upload. The block count must fit in u32 ([`Bsr::col_index`] checks it).
    #[cfg(feature = "gpu")]
    pub(super) fn flatten<T>(&self, conv: impl Fn(f64) -> T) -> (Vec<u32>, Vec<u32>, Vec<T>) {
        let blocks = self.blocks();
        let mut ptr = Vec::with_capacity(self.nrows + 1);
        let mut cols = Vec::with_capacity(blocks);
        let mut vals = Vec::with_capacity(blocks * self.br * self.bc);
        ptr.push(0);
        for ch in &self.chunks {
            let base = cols.len() as u32;
            ptr.extend(ch.ptr[1..].iter().map(|&p| base + p));
            cols.extend_from_slice(&ch.cols);
            vals.extend(ch.vals.iter().map(|&v| conv(v)));
        }
        (ptr, cols, vals)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testprob::{Support, q1_elasticity};

    #[test]
    fn sym_round_trip_drops_only_zero_blocks() {
        let (a, _, _) = q1_elasticity(5, Support::Clamped, 0.3);
        let b = Bsr::from_sym(&a, 3).unwrap();
        // Clamped nodes are decoupled: the diagonal block only.
        assert_eq!(b.row(0).0, &[0]);
        let back = b.to_sym().unwrap();
        for i in 0..a.n() {
            for j in i..a.n() {
                assert_eq!(
                    a.get(i, j).to_bits(),
                    back.get(i, j).to_bits(),
                    "({i}, {j})"
                );
            }
        }
        let x: Vec<f64> = (0..a.n()).map(|i| (i as f64 * 0.7).sin()).collect();
        let (mut y, mut z) = (vec![0.0; a.n()], vec![0.0; a.n()]);
        a.spmv(&x, &mut y);
        b.spmv(&x, &mut z);
        for (p, q) in y.iter().zip(&z) {
            assert!((p - q).abs() < 1e-13, "{p} vs {q}");
        }
        let d = a.diagonal();
        assert!(
            b.diagonal()
                .iter()
                .zip(&d)
                .all(|(p, q)| p.to_bits() == q.to_bits())
        );
    }

    #[test]
    fn galerkin_equals_the_dense_product() {
        let (a, _, _) = q1_elasticity(4, Support::Free, 0.3);
        let a = Bsr::from_sym(&a, 3).unwrap();
        // A 3 × 2 block prolongator onto 5 coarse nodes, two blocks per row.
        let p = Bsr::from_rows(
            [a.nrows, 5],
            [3, 2],
            || (),
            |(), i, cols, vals| {
                for j in [i % 4, i % 4 + 1] {
                    cols.push(j as u32);
                    vals.extend((0..6).map(|e| ((i * 7 + j * 3 + e) as f64).sin()));
                }
            },
        );
        let got = Bsr::galerkin(&p, &p.col_index().unwrap(), &a.mul(&p)).unwrap();
        let dense = |m: &Bsr| {
            let mut d = vec![vec![0.0; m.ncols * m.bc]; m.nrows * m.br];
            for i in 0..m.nrows {
                let (c, v) = m.row(i);
                for (k, &j) in c.iter().enumerate() {
                    for r in 0..m.br {
                        for s in 0..m.bc {
                            d[i * m.br + r][j as usize * m.bc + s] = v[(k * m.br + r) * m.bc + s];
                        }
                    }
                }
            }
            d
        };
        let (da, dp, dg) = (dense(&a), dense(&p), dense(&got));
        for i in 0..10 {
            for j in 0..10 {
                let mut want = 0.0;
                for (r, row) in da.iter().enumerate() {
                    for (c, v) in row.iter().enumerate() {
                        want += dp[r][i] * v * dp[c][j];
                    }
                }
                assert!((dg[i][j] - want).abs() < 1e-11, "({i}, {j})");
                assert_eq!(dg[i][j].to_bits(), dg[j][i].to_bits());
            }
        }
    }
}
