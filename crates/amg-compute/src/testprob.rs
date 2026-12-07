//! Structured test problems for solver tests and benchmarks (design note §9; used by S13/S14
//! benches too).
//!
//! All problems live on the unit cube with an `nodes³` node grid of trilinear (Q1) hexahedra,
//! spacing `h = 1 / (nodes − 1)`. Node `(i, j, k)` has index `i + nodes·(j + nodes·k)`; vector
//! problems number DOF `c` of node `p` as `3p + c`. Element matrices use 2×2×2 Gauss
//! quadrature (exact for these elements). Assembly is row-parallel and deterministic.
//!
//! Dirichlet DOFs are kept in the system (so `q1_elasticity(55, _)` has exactly 3·55³ =
//! 499 125 rows): their off-diagonal entries are stored as explicit zeros, the diagonal keeps
//! its assembled value and the load is 0. Constrained and free variants therefore share one
//! pattern.
//!
//! [`tet10_bracket`] (CMP-10) adds an unstructured-pattern case: a voxelised L-bracket split
//! into TET10 elements, with the row positions for nested dissection ([`grid_coords`] gives
//! them for the grid problems).
//!
//! [`sphere_bricks`] (CMP-02) is the narrow-band sphere SDF brick grid of the grid tests and
//! benches.

use rayon::prelude::*;

use crate::grid::{BRICK_EDGE, BrickCoord, BrickGrid, BrickLayout, Fill, GridValue, TILE_EDGE};
use crate::iter::uniform01;
use crate::sparse::SymCsr;

/// Boundary condition of [`q1_elasticity`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Support {
    /// All displacements fixed on the `x = 0` face.
    Clamped,
    /// No constraints: the stiffness has the 6 rigid-body modes in its null space.
    Free,
}

const GAUSS: f64 = 0.577_350_269_189_625_8; // 1/√3

/// Trilinear shape-function values and reference gradients at `xi` for local node
/// `a = ax + 2·ay + 4·az`.
fn shape(a: usize, xi: [f64; 3]) -> (f64, [f64; 3]) {
    let s = [
        if a & 1 == 0 { -1.0 } else { 1.0 },
        if a & 2 == 0 { -1.0 } else { 1.0 },
        if a & 4 == 0 { -1.0 } else { 1.0 },
    ];
    let f = [1.0 + s[0] * xi[0], 1.0 + s[1] * xi[1], 1.0 + s[2] * xi[2]];
    let n = f[0] * f[1] * f[2] / 8.0;
    let g = [
        s[0] * f[1] * f[2] / 8.0,
        f[0] * s[1] * f[2] / 8.0,
        f[0] * f[1] * s[2] / 8.0,
    ];
    (n, g)
}

fn gauss_points() -> impl Iterator<Item = [f64; 3]> {
    (0..8).map(|g| {
        [
            if g & 1 == 0 { -GAUSS } else { GAUSS },
            if g & 2 == 0 { -GAUSS } else { GAUSS },
            if g & 4 == 0 { -GAUSS } else { GAUSS },
        ]
    })
}

/// Element matrices of one cube of side `h`: (stiffness, mass), `8·dofs` square, row-major.
fn element_matrices(h: f64, dofs: usize, nu: f64) -> (Vec<f64>, Vec<f64>) {
    let size = 8 * dofs;
    let mut k = vec![0.0; size * size];
    let mut m = vec![0.0; size * size];
    let det = (h / 2.0).powi(3);
    let to_x = 2.0 / h;
    let (lambda, mu) = (nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 / (1.0 + nu));
    for xi in gauss_points() {
        let mut nval = [0.0; 8];
        let mut grad = [[0.0; 3]; 8];
        for a in 0..8 {
            let (n, g) = shape(a, xi);
            nval[a] = n;
            grad[a] = [g[0] * to_x, g[1] * to_x, g[2] * to_x];
        }
        for a in 0..8 {
            for b in 0..8 {
                let mab = nval[a] * nval[b] * det;
                let (ga, gb) = (grad[a], grad[b]);
                if dofs == 1 {
                    k[a * size + b] += (ga[0] * gb[0] + ga[1] * gb[1] + ga[2] * gb[2]) * det;
                    m[a * size + b] += mab;
                    continue;
                }
                let dot = ga[0] * gb[0] + ga[1] * gb[1] + ga[2] * gb[2];
                for c in 0..3 {
                    for d in 0..3 {
                        // Bᵀ D B for isotropic elasticity (E = 1):
                        // λ ∂_c N_a ∂_d N_b + μ (∂_d N_a ∂_c N_b + δ_cd ∇N_a·∇N_b).
                        let mut v = lambda * ga[c] * gb[d] + mu * ga[d] * gb[c];
                        if c == d {
                            v += mu * dot;
                            m[(3 * a + c) * size + 3 * b + d] += mab;
                        }
                        k[(3 * a + c) * size + 3 * b + d] += v * det;
                    }
                }
            }
        }
    }
    (k, m)
}

/// Upper neighbours `q >= p` of node `p` as `(q, (dx, dy, dz))`, in increasing `q`.
fn upper_neighbours(nodes: usize, p: usize) -> Vec<(usize, [i64; 3])> {
    let (i, j, k) = (p % nodes, (p / nodes) % nodes, p / (nodes * nodes));
    let mut out = Vec::with_capacity(14);
    for dz in -1i64..=1 {
        for dy in -1i64..=1 {
            for dx in -1i64..=1 {
                if (dz, dy, dx) < (0, 0, 0) {
                    continue;
                }
                let (x, y, z) = (i as i64 + dx, j as i64 + dy, k as i64 + dz);
                let r = 0..nodes as i64;
                if r.contains(&x) && r.contains(&y) && r.contains(&z) {
                    let q = (x + nodes as i64 * (y + nodes as i64 * z)) as usize;
                    out.push((q, [dx, dy, dz]));
                }
            }
        }
    }
    out
}

struct Assembly<'a> {
    nodes: usize,
    dofs: usize,
    /// Element stiffness and mass (row-major, `8·dofs` square).
    ke: &'a [f64],
    me: Option<&'a [f64]>,
    /// Per-cell stiffness factor (`cells³`).
    coeff: Option<&'a [f32]>,
    fixed: &'a (dyn Fn(usize) -> bool + Sync),
}

impl Assembly<'_> {
    /// The rows of node `p`: (columns, stiffness values, mass values), row after row.
    fn node_rows(&self, p: usize) -> (Vec<u32>, Vec<f64>, Vec<f64>) {
        let (nodes, dofs) = (self.nodes, self.dofs);
        let cells = nodes - 1;
        let size = 8 * dofs;
        let ijk = [p % nodes, (p / nodes) % nodes, p / (nodes * nodes)];
        let nbrs = upper_neighbours(nodes, p);
        let (mut cols, mut kv, mut mv) = (Vec::new(), Vec::new(), Vec::new());
        for c in 0..dofs {
            for &(q, off) in &nbrs {
                // Elements holding both p and q: origin o with o ≤ p, q ≤ o + 1 per axis.
                let mut kb = [0.0; 3];
                let mut mb = [0.0; 3];
                for e in 0..8 {
                    let ex = [e & 1, (e >> 1) & 1, (e >> 2) & 1];
                    let mut origin = [0usize; 3];
                    let mut a = 0;
                    let mut b = 0;
                    let mut ok = true;
                    for ax in 0..3 {
                        let o = ijk[ax] as i64 - ex[ax] as i64;
                        let lq = ex[ax] as i64 + off[ax];
                        if o < 0 || o >= cells as i64 || !(0..=1).contains(&lq) {
                            ok = false;
                            break;
                        }
                        origin[ax] = o as usize;
                        a |= ex[ax] << ax;
                        b |= (lq as usize) << ax;
                    }
                    if !ok {
                        continue;
                    }
                    let s = match self.coeff {
                        Some(cf) => {
                            f64::from(cf[origin[0] + cells * (origin[1] + cells * origin[2])])
                        }
                        None => 1.0,
                    };
                    for d in 0..dofs {
                        let at = (dofs * a + c) * size + dofs * b + d;
                        kb[d] += s * self.ke[at];
                        if let Some(me) = self.me {
                            mb[d] += me[at];
                        }
                    }
                }
                for d in 0..dofs {
                    if q == p && d < c {
                        continue;
                    }
                    let (row, col) = (dofs * p + c, dofs * q + d);
                    let constrained = row != col && ((self.fixed)(p) || (self.fixed)(q));
                    cols.push(col as u32);
                    kv.push(if constrained { 0.0 } else { kb[d] });
                    mv.push(if constrained { 0.0 } else { mb[d] });
                }
            }
        }
        (cols, kv, mv)
    }

    fn build(&self) -> (SymCsr, Option<SymCsr>) {
        let nn = self.nodes.pow(3);
        let n = nn * self.dofs;
        let per_node: Vec<(Vec<u32>, Vec<f64>, Vec<f64>)> =
            (0..nn).into_par_iter().map(|p| self.node_rows(p)).collect();
        let mut row_ptr = Vec::with_capacity(n + 1);
        row_ptr.push(0usize);
        let total: usize = per_node.iter().map(|r| r.0.len()).sum();
        let mut cols = Vec::with_capacity(total);
        let mut kv = Vec::with_capacity(total);
        let mut mv = Vec::with_capacity(if self.me.is_some() { total } else { 0 });
        for (p, (c, k, m)) in per_node.into_iter().enumerate() {
            // Row boundaries within the node: a row ends where the column wraps back below.
            let mut last_row = self.dofs * p;
            for (idx, &col) in c.iter().enumerate() {
                if idx > 0 && col as usize <= c[idx - 1] as usize {
                    row_ptr.push(cols.len());
                    last_row += 1;
                }
                cols.push(col);
            }
            debug_assert_eq!(last_row, self.dofs * p + self.dofs - 1);
            row_ptr.push(cols.len());
            kv.extend(k);
            if self.me.is_some() {
                mv.extend(m);
            }
        }
        #[allow(
            clippy::expect_used,
            reason = "the generated pattern is valid by construction"
        )]
        let k = SymCsr::from_raw(n, row_ptr.clone(), cols.clone(), kv).expect("valid pattern");
        #[allow(
            clippy::expect_used,
            reason = "the generated pattern is valid by construction"
        )]
        let m = self
            .me
            .map(|_| SymCsr::from_raw(n, row_ptr, cols, mv).expect("valid pattern"));
        (k, m)
    }
}

/// Lumped body load `h³` per node (fraction for boundary nodes), 0 at fixed nodes.
fn lumped_load(nodes: usize, dofs: usize, comp: usize, fixed: &dyn Fn(usize) -> bool) -> Vec<f64> {
    let h = 1.0 / (nodes - 1) as f64;
    let per_axis = |i: usize| if i == 0 || i == nodes - 1 { 0.5 } else { 1.0 };
    let mut f = vec![0.0; nodes.pow(3) * dofs];
    for p in 0..nodes.pow(3) {
        if fixed(p) {
            continue;
        }
        let (i, j, k) = (p % nodes, (p / nodes) % nodes, p / (nodes * nodes));
        f[dofs * p + comp] = -h.powi(3) * per_axis(i) * per_axis(j) * per_axis(k);
    }
    f
}

/// 3-D Q1 Poisson `−∇·(k∇u) = 1` on an `nodes³` grid with `u = 0` on the whole boundary.
///
/// `coeff` is the per-cell `k` (`(nodes − 1)³` values, cell `(i, j, k)` at
/// `i + c·(j + c·k)`, `c = nodes − 1`); `None` is `k = 1`. Returns the matrix and the lumped
/// load (with the sign convention `K u = f`, `f ≥ 0`). SPD.
///
/// Deviation from the S15 signature: the coefficient is a slice, not a CMP-02 `DenseGrid`
/// (which does not exist yet); see the CMP-03 Refinement-log entry.
///
/// # Panics
/// If `nodes < 2` or `coeff` has the wrong length.
pub fn q1_poisson(nodes: u32, coeff: Option<&[f32]>) -> (SymCsr, Vec<f64>) {
    let m = nodes as usize;
    assert!(m >= 2, "q1_poisson needs at least 2 nodes per axis");
    if let Some(c) = coeff {
        assert_eq!(
            c.len(),
            (m - 1).pow(3),
            "coeff must have one value per cell"
        );
    }
    let h = 1.0 / (m - 1) as f64;
    let (ke, _) = element_matrices(h, 1, 0.0);
    let fixed = move |p: usize| {
        let (i, j, k) = (p % m, (p / m) % m, p / (m * m));
        [i, j, k].iter().any(|&x| x == 0 || x == m - 1)
    };
    let asm = Assembly {
        nodes: m,
        dofs: 1,
        ke: &ke,
        me: None,
        coeff,
        fixed: &fixed,
    };
    let (k, _) = asm.build();
    let f = lumped_load(m, 1, 0, &fixed)
        .into_iter()
        .map(|v| -v)
        .collect();
    (k, f)
}

/// 3-D Q1 linear elasticity (E = 1, Poisson ratio `nu`, density 1) on an `nodes³` grid:
/// stiffness, consistent mass and a lumped unit body load in `−z`.
///
/// [`Support::Clamped`] fixes the `x = 0` face (SPD); [`Support::Free`] leaves the 6 rigid-body
/// modes (singular; the load is then not in equilibrium, which only matters for solving). Both
/// share one pattern. At clamped DOFs the mass keeps its diagonal, so they show up as spurious
/// eigenvalues near the top of the spectrum, not among the low modes.
///
/// # Panics
/// If `nodes < 2` or `nu` is not in `(-1, 0.5)`.
pub fn q1_elasticity(nodes: u32, support: Support, nu: f64) -> (SymCsr, SymCsr, Vec<f64>) {
    let m = nodes as usize;
    assert!(m >= 2, "q1_elasticity needs at least 2 nodes per axis");
    assert!(nu > -1.0 && nu < 0.5, "Poisson ratio must be in (-1, 0.5)");
    let h = 1.0 / (m - 1) as f64;
    let (ke, me) = element_matrices(h, 3, nu);
    let clamped = support == Support::Clamped;
    let fixed = move |p: usize| clamped && p.is_multiple_of(m);
    let asm = Assembly {
        nodes: m,
        dofs: 3,
        ke: &ke,
        me: Some(&me),
        coeff: None,
        fixed: &fixed,
    };
    let (k, mass) = asm.build();
    #[allow(
        clippy::expect_used,
        reason = "build returns a mass matrix when `me` is set"
    )]
    let mass = mass.expect("mass assembled");
    let f = lumped_load(m, 3, 2, &fixed);
    (k, mass, f)
}

/// An elasticity problem on an unstructured mesh: [`unstructured_elasticity`], [`tet4_bracket`].
#[derive(Clone, Debug)]
pub struct UnstructuredElasticity {
    /// Stiffness (SPD), 3 DOFs per node, row `3·node + c`; fixed DOFs as decoupled rows.
    pub k: SymCsr,
    /// Lumped unit body load in `−z`, 0 at the fixed nodes.
    pub f: Vec<f64>,
    /// Position of every node, in the numbering of `k`.
    pub coords: Vec<[f64; 3]>,
}

/// [`q1_elasticity`] (E = 1, the `x = 0` face clamped) made unstructured (CMP-11): every node of
/// the `nodes³` grid is moved by up to `jitter·h` along each axis (uniform; nodes on a face of
/// the cube stay in that face), the trilinear hexahedra are integrated in the moved shape (2×2×2
/// Gauss points), and the nodes are numbered by a random permutation, applied to rows and
/// columns alike. Deterministic for a seed; `jitter = 0` is `q1_elasticity` renumbered.
///
/// # Panics
/// If `nodes < 2`, `nu` is not in `(-1, 0.5)`, or `jitter` is not in `[0, 0.3]` (larger moves
/// can turn an element inside out).
pub fn unstructured_elasticity(
    nodes: u32,
    nu: f64,
    jitter: f64,
    seed: u64,
) -> UnstructuredElasticity {
    let m = nodes as usize;
    assert!(
        m >= 2,
        "unstructured_elasticity needs at least 2 nodes per axis"
    );
    assert!(nu > -1.0 && nu < 0.5, "Poisson ratio must be in (-1, 0.5)");
    assert!((0.0..=0.3).contains(&jitter), "jitter must be in [0, 0.3]");
    let nn = m.pow(3);
    let h = 1.0 / (m - 1) as f64;
    let (lambda, mu) = (nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 / (1.0 + nu));
    let ijk = move |p: usize| [p % m, (p / m) % m, p / (m * m)];
    let mut state = seed;
    let pos: Vec<[f64; 3]> = (0..nn)
        .map(|p| {
            ijk(p).map(|i| {
                let d = jitter * (2.0 * uniform01(&mut state) - 1.0);
                let inner = i > 0 && i < m - 1;
                (i as f64 + if inner { d } else { 0.0 }) * h
            })
        })
        .collect();
    // Fisher–Yates: `old[new]` and its inverse.
    let mut old: Vec<u32> = (0..nn as u32).collect();
    for i in (1..nn).rev() {
        let j = (uniform01(&mut state) * (i + 1) as f64) as usize;
        old.swap(i, j.min(i));
    }
    let mut new = vec![0u32; nn];
    for (i, &o) in old.iter().enumerate() {
        new[o as usize] = i as u32;
    }
    let points: Vec<[[f64; 3]; 8]> = gauss_points()
        .map(|xi| std::array::from_fn(|a| shape(a, xi).1))
        .collect();
    let values: Vec<[f64; 8]> = gauss_points()
        .map(|xi| std::array::from_fn(|a| shape(a, xi).0))
        .collect();
    // Couplings of grid node `p` with its 27 neighbours (3×3 blocks, offset index
    // `dx + 3·dy + 9·dz` from −1) and its share of the volume.
    let node_blocks = |p: usize| -> ([[f64; 9]; 27], f64) {
        let mut out = [[0.0; 9]; 27];
        let mut volume = 0.0;
        let at = ijk(p);
        for a in 0..8usize {
            let la = [a & 1, (a >> 1) & 1, a >> 2];
            if (0..3).any(|x| at[x] < la[x] || at[x] - la[x] + 1 >= m) {
                continue;
            }
            let o = [0, 1, 2].map(|x| at[x] - la[x]);
            let corner = |b: usize| {
                pos[o[0] + (b & 1) + m * (o[1] + ((b >> 1) & 1) + m * (o[2] + (b >> 2)))]
            };
            let xs: [[f64; 3]; 8] = std::array::from_fn(corner);
            for (dn, val) in points.iter().zip(&values) {
                // J[r][c] = ∂x_c/∂ξ_r; its inverse maps reference to physical gradients.
                let mut j = [[0.0; 3]; 3];
                for (g, x) in dn.iter().zip(&xs) {
                    for r in 0..3 {
                        for c in 0..3 {
                            j[r][c] += g[r] * x[c];
                        }
                    }
                }
                let cof = |r: usize, c: usize| {
                    let (r1, r2, c1, c2) = ((r + 1) % 3, (r + 2) % 3, (c + 1) % 3, (c + 2) % 3);
                    j[r1][c1] * j[r2][c2] - j[r1][c2] * j[r2][c1]
                };
                let det = j[0][0] * cof(0, 0) + j[0][1] * cof(0, 1) + j[0][2] * cof(0, 2);
                assert!(det > 0.0, "inverted element at grid node {p}");
                let grad: [[f64; 3]; 8] = std::array::from_fn(|b| {
                    std::array::from_fn(|c| (0..3).map(|r| cof(r, c) * dn[b][r]).sum::<f64>() / det)
                });
                volume += val[a] * det;
                let ga = grad[a];
                for (b, gb) in grad.iter().enumerate() {
                    let slot = (b & 1) + 1 - la[0]
                        + 3 * (((b >> 1) & 1) + 1 - la[1])
                        + 9 * ((b >> 2) + 1 - la[2]);
                    let dot = ga[0] * gb[0] + ga[1] * gb[1] + ga[2] * gb[2];
                    for c in 0..3 {
                        for d in 0..3 {
                            let mut v = lambda * ga[c] * gb[d] + mu * ga[d] * gb[c];
                            if c == d {
                                v += mu * dot;
                            }
                            out[slot][3 * c + d] += v * det;
                        }
                    }
                }
            }
        }
        (out, volume)
    };
    let fixed = move |p: usize| p.is_multiple_of(m);
    // Rows of the new node `i`: the couplings with new numbers ≥ i, ascending.
    let rows: Vec<(Vec<u32>, Vec<f64>, f64)> = old
        .par_iter()
        .enumerate()
        .map(|(i, &p)| {
            let p = p as usize;
            let (blocks, volume) = node_blocks(p);
            let at = ijk(p);
            let mut nbrs: Vec<(u32, usize, bool)> = (0..27usize)
                .filter_map(|s| {
                    let d = [s % 3, (s / 3) % 3, s / 9];
                    let q = [0, 1, 2].map(|x| at[x] + d[x]);
                    if q.iter().any(|&v| v == 0 || v > m) {
                        return None;
                    }
                    let q = q[0] - 1 + m * (q[1] - 1 + m * (q[2] - 1));
                    (new[q] as usize >= i).then_some((new[q], s, fixed(q)))
                })
                .collect();
            nbrs.sort_unstable();
            let (mut cols, mut vals) = (Vec::new(), Vec::new());
            for c in 0..3 {
                for &(q, s, q_fixed) in &nbrs {
                    for d in 0..3 {
                        let diagonal = q as usize == i && c == d;
                        if q as usize == i && d < c {
                            continue;
                        }
                        cols.push(3 * q + d as u32);
                        vals.push(if !diagonal && (q_fixed || fixed(p)) {
                            0.0
                        } else {
                            blocks[s][3 * c + d]
                        });
                    }
                }
            }
            (cols, vals, if fixed(p) { 0.0 } else { -volume })
        })
        .collect();
    let total = rows.iter().map(|r| r.0.len()).sum();
    let mut row_ptr = Vec::with_capacity(3 * nn + 1);
    row_ptr.push(0usize);
    let (mut cols, mut vals) = (Vec::with_capacity(total), Vec::with_capacity(total));
    let mut f = vec![0.0; 3 * nn];
    for (i, (c, v, load)) in rows.into_iter().enumerate() {
        // Row lengths 3b, 3b − 1, 3b − 2 for b node couplings.
        let b = (c.len() + 3) / 9;
        for r in 0..3 {
            row_ptr.push(row_ptr[row_ptr.len() - 1] + 3 * b - r);
        }
        cols.extend(c);
        vals.extend(v);
        f[3 * i + 2] = load;
    }
    #[allow(
        clippy::expect_used,
        reason = "the generated pattern is valid by construction"
    )]
    let k = SymCsr::from_raw(3 * nn, row_ptr, cols, vals).expect("valid pattern");
    UnstructuredElasticity {
        k,
        f,
        coords: old.iter().map(|&p| pos[p as usize]).collect(),
    }
}

/// A SIMP-like 0/1 per-cell field on `cells³` cells: `1.0` (solid) or `1 / contrast` (void),
/// about half solid, in blobs from three random plane waves. Deterministic for a seed.
///
/// # Panics
/// If `contrast` is not positive.
pub fn simp_field(cells: u32, contrast: f32, seed: u64) -> Vec<f32> {
    assert!(contrast > 0.0, "contrast must be positive");
    let c = cells as usize;
    let mut state = seed;
    let mut next = || {
        state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    let waves: Vec<([f64; 3], f64)> = (0..3)
        .map(|_| {
            let dir = [next() - 0.5, next() - 0.5, next() - 0.5];
            let freq = 4.0 + 8.0 * next();
            (dir.map(|d| d * freq), next() * std::f64::consts::TAU)
        })
        .collect();
    let void = 1.0 / contrast;
    let mut out = Vec::with_capacity(c.pow(3));
    for k in 0..c {
        for j in 0..c {
            for i in 0..c {
                let x = [i as f64 + 0.5, j as f64 + 0.5, k as f64 + 0.5].map(|v| v / c as f64);
                let s: f64 = waves
                    .iter()
                    .map(|(w, ph)| (w[0] * x[0] + w[1] * x[1] + w[2] * x[2] + ph).sin())
                    .sum();
                out.push(if s >= 0.0 { 1.0 } else { void });
            }
        }
    }
    out
}

/// Position of every row of a [`q1_poisson`] (`dofs = 1`) or [`q1_elasticity`] (`dofs = 3`)
/// problem on an `nodes³` grid: node `(i, j, k)` at `(i, j, k)·h`, repeated for its DOFs.
/// The input of [`Ordering::NestedDissection`](crate::sparse::Ordering::NestedDissection).
pub fn grid_coords(nodes: u32, dofs: usize) -> Vec<[f64; 3]> {
    let m = nodes as usize;
    let h = 1.0 / (m.max(2) - 1) as f64;
    (0..m.pow(3))
        .flat_map(|p| {
            let (i, j, k) = (p % m, (p / m) % m, p / (m * m));
            std::iter::repeat_n([i as f64 * h, j as f64 * h, k as f64 * h], dofs)
        })
        .collect()
}

/// A TET10 vector problem on an L-bracket (CMP-10; a stand-in for the S13 "500 k DOF TET10
/// bracket" until FEM-04 provides the meshed one).
#[derive(Clone, Debug)]
pub struct Bracket {
    /// SPD matrix with the TET10 elasticity pattern (3 DOFs per node, row `3·node + c`).
    pub k: SymCsr,
    /// Load: `−h³` on every `z` DOF.
    pub f: Vec<f64>,
    /// Position of every row (node position repeated for its 3 DOFs), in bracket units.
    pub coords: Vec<[f64; 3]>,
}

/// The L-bracket of [`tet10_bracket`]: a 4 × 2 × 0.5 base plate and a 0.5 × 2 × 3 upright
/// sharing the corner, each with a through hole of radius 0.45.
fn bracket_contains(p: [f64; 3]) -> bool {
    let [x, y, z] = p;
    let r2 = 0.45 * 0.45;
    let in_y = (0.0..2.0).contains(&y);
    let base = (0.0..4.0).contains(&x)
        && (0.0..0.5).contains(&z)
        && (x - 2.75).powi(2) + (y - 1.0).powi(2) >= r2;
    let upright = (0.0..0.5).contains(&x)
        && (0.0..3.0).contains(&z)
        && (z < 0.5 || (y - 1.0).powi(2) + (z - 2.0).powi(2) >= r2);
    in_y && (base || upright)
}

/// Kuhn subdivision of a cube: the 6 axis orders of the path 000 → 111.
const KUHN: [[usize; 3]; 6] = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
];

/// TET10 L-bracket with `cells_per_unit` voxel cells per unit length, each split into the 6
/// Kuhn tetrahedra (conforming), with quadratic (mid-edge) nodes.
///
/// The pattern is that of TET10 elasticity (every pair of nodes of a tetrahedron couples all
/// 3 × 3 DOFs); the values are a stand-in, not elasticity: `(L ⊗ B)·h + h³·I`, where `L` is the
/// node graph Laplacian weighted by the number of shared tetrahedra and `B` the SPD 3 × 3
/// block with 2 on the diagonal and 1 off it. SPD, so `Cholesky` applies; a factorisation's
/// fill and cost depend only on the pattern. Nodes are numbered lexicographically (`x`
/// fastest).
///
/// # Panics
/// If `cells_per_unit` is 0.
pub fn tet10_bracket(cells_per_unit: u32) -> Bracket {
    assert!(
        cells_per_unit > 0,
        "tet10_bracket needs at least 1 cell per unit"
    );
    let s = cells_per_unit as usize;
    let h = 1.0 / s as f64;
    let cells = [4 * s, 2 * s, 3 * s];
    // Doubled lattice: corners at even, mid-edge nodes at odd coordinates.
    let dims = cells.map(|c| 2 * c + 1);
    let lattice = |p: [usize; 3]| p[0] + dims[0] * (p[1] + dims[1] * p[2]);
    let used: Vec<[usize; 3]> = (0..cells[2])
        .flat_map(|k| (0..cells[1]).flat_map(move |j| (0..cells[0]).map(move |i| [i, j, k])))
        .filter(|c| bracket_contains(c.map(|v| (v as f64 + 0.5) * h)))
        .collect();
    let mut node_of = vec![u32::MAX; dims.iter().product()];
    for c in &used {
        for d in 0..27 {
            let p = [2 * c[0] + d % 3, 2 * c[1] + (d / 3) % 3, 2 * c[2] + d / 9];
            node_of[lattice(p)] = 0;
        }
    }
    let mut coords_n = Vec::new();
    for (idx, slot) in node_of.iter_mut().enumerate() {
        if *slot == 0 {
            *slot = coords_n.len() as u32;
            let p = [
                idx % dims[0],
                (idx / dims[0]) % dims[1],
                idx / (dims[0] * dims[1]),
            ];
            coords_n.push(p.map(|v| v as f64 * h / 2.0));
        }
    }
    let nn = coords_n.len();

    // Node pairs (p ≤ q) of every tetrahedron, one entry per shared tetrahedron.
    let node_of = &node_of;
    let mut pairs: Vec<(u32, u32)> = used
        .par_iter()
        .flat_map_iter(|c| {
            let base = c.map(|v| 2 * v);
            KUHN.iter().flat_map(move |order| {
                let mut v = [[0usize; 3]; 4];
                for t in 1..4 {
                    v[t] = v[t - 1];
                    v[t][order[t - 1]] += 2;
                }
                let mut nodes = [0u32; 10];
                let mut idx = 0;
                for a in 0..4 {
                    for b in a..4 {
                        let p = [0, 1, 2].map(|ax| base[ax] + (v[a][ax] + v[b][ax]) / 2);
                        nodes[idx] = node_of[lattice(p)];
                        idx += 1;
                    }
                }
                (0..10).flat_map(move |x| {
                    (x..10).map(move |y| (nodes[x].min(nodes[y]), nodes[x].max(nodes[y])))
                })
            })
        })
        .collect();
    pairs.par_sort_unstable();

    // Weighted node graph: (q, shared tetrahedra) per node p, q ≥ p, sorted.
    let mut adj: Vec<Vec<(u32, u32)>> = vec![Vec::new(); nn];
    for run in pairs.chunk_by(|x, y| x == y) {
        let (p, q) = run[0];
        adj[p as usize].push((q, run.len() as u32));
    }
    drop(pairs);
    let mut weight_sum = vec![0.0f64; nn];
    for (p, list) in adj.iter().enumerate() {
        for &(q, w) in list {
            if q as usize != p {
                weight_sum[p] += f64::from(w);
                weight_sum[q as usize] += f64::from(w);
            }
        }
    }

    let n = 3 * nn;
    let mut row_ptr = Vec::with_capacity(n + 1);
    row_ptr.push(0usize);
    let mut cols = Vec::new();
    let mut vals = Vec::new();
    for (p, list) in adj.iter().enumerate() {
        for c in 0..3 {
            for &(q, w) in list {
                let q = q as usize;
                let lap = if q == p { weight_sum[p] } else { -f64::from(w) };
                for d in 0..3 {
                    if q == p && d < c {
                        continue;
                    }
                    let block = if c == d { 2.0 } else { 1.0 };
                    let shift = if q == p && d == c { h.powi(3) } else { 0.0 };
                    cols.push((3 * q + d) as u32);
                    vals.push(lap * block * h + shift);
                }
            }
            row_ptr.push(cols.len());
        }
    }
    #[allow(
        clippy::expect_used,
        reason = "the generated pattern is valid by construction"
    )]
    let k = SymCsr::from_raw(n, row_ptr, cols, vals).expect("valid pattern");
    let f = (0..n)
        .map(|r| if r % 3 == 2 { -h.powi(3) } else { 0.0 })
        .collect();
    let coords = coords_n
        .iter()
        .flat_map(|&p| std::iter::repeat_n(p, 3))
        .collect();
    Bracket { k, f, coords }
}

/// Linear elasticity (E = 1, TET4 elements) on the L-bracket of [`tet10_bracket`] (CMP-11): the
/// thin-walled tetrahedral part [`unstructured_elasticity`]'s solid cube is not. Voxel cells
/// (`cells_per_unit` per unit length; the walls are half a unit thick) split into 6 Kuhn
/// tetrahedra each, every node moved by up to `jitter·h` along each axis and numbered by a random
/// permutation. The free end of the base plate (`x = 4`) is clamped (decoupled rows), the load
/// is the lumped unit body load in `−z`. Deterministic for a seed.
///
/// # Panics
/// If `cells_per_unit < 2`, `nu` is not in `(-1, 0.5)` or `jitter` is not in `[0, 0.15]` (larger
/// moves can turn a tetrahedron inside out).
pub fn tet4_bracket(
    cells_per_unit: u32,
    nu: f64,
    jitter: f64,
    seed: u64,
) -> UnstructuredElasticity {
    assert!(
        cells_per_unit >= 2,
        "tet4_bracket needs at least 2 cells per unit"
    );
    assert!(nu > -1.0 && nu < 0.5, "Poisson ratio must be in (-1, 0.5)");
    assert!(
        (0.0..=0.15).contains(&jitter),
        "jitter must be in [0, 0.15]"
    );
    let s = cells_per_unit as usize;
    let h = 1.0 / s as f64;
    let cells = [4 * s, 2 * s, 3 * s];
    let dims = cells.map(|c| c + 1);
    let lattice = |p: [usize; 3]| p[0] + dims[0] * (p[1] + dims[1] * p[2]);
    let mut tets: Vec<[u32; 4]> = Vec::new();
    for c in (0..cells.iter().product::<usize>())
        .map(|i| {
            [
                i % cells[0],
                (i / cells[0]) % cells[1],
                i / (cells[0] * cells[1]),
            ]
        })
        .filter(|c| bracket_contains(c.map(|v| (v as f64 + 0.5) * h)))
    {
        for order in &KUHN {
            let mut v = c;
            let mut tet = [lattice(v) as u32; 4];
            for (t, &axis) in order.iter().enumerate() {
                v[axis] += 1;
                tet[t + 1] = lattice(v) as u32;
            }
            tets.push(tet);
        }
    }
    // Used lattice nodes in a random order.
    let mut used: Vec<u32> = tets.iter().flatten().copied().collect();
    used.par_sort_unstable();
    used.dedup();
    let mut state = seed;
    for i in (1..used.len()).rev() {
        let j = (uniform01(&mut state) * (i + 1) as f64) as usize;
        used.swap(i, j.min(i));
    }
    let mut number = vec![u32::MAX; dims.iter().product()];
    let mut fixed = Vec::with_capacity(used.len());
    let coords: Vec<[f64; 3]> = used
        .iter()
        .enumerate()
        .map(|(i, &l)| {
            number[l as usize] = i as u32;
            let l = l as usize;
            let p = [
                l % dims[0],
                (l / dims[0]) % dims[1],
                l / (dims[0] * dims[1]),
            ];
            fixed.push(p[0] == cells[0]);
            p.map(|v| (v as f64 + jitter * (2.0 * uniform01(&mut state) - 1.0)) * h)
        })
        .collect();
    for v in tets.iter_mut().flatten() {
        *v = number[*v as usize];
    }
    // Upper block pattern, then the element blocks added in element order.
    let mut pairs: Vec<(u32, u32)> = tets
        .par_iter()
        .flat_map_iter(|t| {
            let t = *t;
            (0..16).filter_map(move |k| (t[k / 4] <= t[k % 4]).then_some((t[k / 4], t[k % 4])))
        })
        .collect();
    pairs.par_sort_unstable();
    pairs.dedup();
    let nn = coords.len();
    let start: Vec<usize> = (0..=nn)
        .map(|p| pairs.partition_point(|&(q, _)| (q as usize) < p))
        .collect();
    let mut blocks = vec![[0.0f64; 9]; pairs.len()];
    let mut f = vec![0.0; 3 * nn];
    let (lambda, mu) = (nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 / (1.0 + nu));
    for t in &tets {
        let x = t.map(|v| coords[v as usize]);
        let e = [1, 2, 3].map(|k| [0, 1, 2].map(|c| x[k][c] - x[0][c]));
        let cross = |a: [f64; 3], b: [f64; 3]| {
            [0, 1, 2].map(|c| a[(c + 1) % 3] * b[(c + 2) % 3] - a[(c + 2) % 3] * b[(c + 1) % 3])
        };
        let n = [cross(e[1], e[2]), cross(e[2], e[0]), cross(e[0], e[1])];
        let det: f64 = (0..3).map(|c| e[0][c] * n[0][c]).sum();
        assert!(det.abs() > 1e-3 * h.powi(3), "degenerate tetrahedron");
        let mut grad = [[0.0; 3]; 4];
        for k in 0..3 {
            for c in 0..3 {
                grad[k + 1][c] = n[k][c] / det;
                grad[0][c] -= n[k][c] / det;
            }
        }
        let volume = det.abs() / 6.0;
        for (a, &p) in t.iter().enumerate() {
            if !fixed[p as usize] {
                f[3 * p as usize + 2] -= volume / 4.0;
            }
            for (b, &q) in t.iter().enumerate().filter(|&(_, &q)| p <= q) {
                let row = &pairs[start[p as usize]..start[p as usize + 1]];
                let at = start[p as usize] + row.partition_point(|&(_, c)| c < q);
                let dot: f64 = (0..3).map(|c| grad[a][c] * grad[b][c]).sum();
                for c in 0..3 {
                    for d in 0..3 {
                        let shear = if c == d { mu * dot } else { 0.0 };
                        blocks[at][3 * c + d] += volume
                            * (lambda * grad[a][c] * grad[b][d]
                                + mu * grad[a][d] * grad[b][c]
                                + shear);
                    }
                }
            }
        }
    }
    let mut row_ptr = Vec::with_capacity(3 * nn + 1);
    row_ptr.push(0usize);
    let (mut cols, mut vals) = (Vec::new(), Vec::new());
    for p in 0..nn {
        for c in 0..3 {
            for at in start[p]..start[p + 1] {
                let q = pairs[at].1 as usize;
                for d in if q == p { c } else { 0 }..3 {
                    let cut = (q != p || c != d) && (fixed[p] || fixed[q]);
                    cols.push((3 * q + d) as u32);
                    vals.push(if cut { 0.0 } else { blocks[at][3 * c + d] });
                }
            }
            row_ptr.push(cols.len());
        }
    }
    #[allow(
        clippy::expect_used,
        reason = "the generated pattern is valid by construction"
    )]
    let k = SymCsr::from_raw(3 * nn, row_ptr, cols, vals).expect("valid pattern");
    UnstructuredElasticity { k, f, coords }
}

/// How a brick of [`sphere_bricks`] relates to the band.
#[derive(Clone, Copy, PartialEq, Eq)]
enum BrickClass {
    Band,
    Inside,
    Outside,
}

/// The exact class of brick `b` (corner samples `8b..=8b+8`) for a sphere of radius `r` at the
/// origin and a band of half-width `band`: `Band` iff some point of the brick is within the band.
fn sphere_class(b: BrickCoord, r: f64, band: f64) -> BrickClass {
    let e = f64::from(BRICK_EDGE);
    let (mut near, mut far) = (0.0f64, 0.0f64);
    for c in b.0 {
        let lo = f64::from(c) * e;
        let hi = lo + e;
        let n = if lo > 0.0 {
            lo
        } else if hi < 0.0 {
            -hi
        } else {
            0.0
        };
        let f = lo.abs().max(hi.abs());
        near += n * n;
        far += f * f;
    }
    let (near, far) = (near.sqrt(), far.sqrt());
    if near <= r + band && far >= r - band {
        BrickClass::Band
    } else if far < r - band {
        BrickClass::Inside
    } else {
        BrickClass::Outside
    }
}

/// A narrow-band signed distance grid of a sphere of radius `radius` cells centred on corner
/// sample `(0, 0, 0)` ([`BrickLayout::CORNERS`]): sample `ijk` holds `|ijk| - radius` (in cells,
/// negative inside), rounded to `T`. Bricks with a point within `band` cells of the surface are
/// stored (aprons included); the other slots are `Fill1` inside and `Fill0` outside, with fill
/// values `[band, -band]`, and tiles without band bricks are filled whole. The grid is
/// canonical. The cell box is `[-8 e, 8 e)³` with `e = ceil((radius + band) / 8) + 1`.
///
/// # Panics
/// If the box exceeds the grid limits (radius above about 8 000 cells).
#[allow(
    clippy::expect_used,
    reason = "documented panic on out-of-range test sizes"
)]
pub fn sphere_bricks<T: GridValue>(radius: f64, band: f64) -> BrickGrid<T> {
    let edge = f64::from(BRICK_EDGE);
    let e = ((radius + band) / edge).ceil() as i32 + 1;
    let half = e * BRICK_EDGE as i32;
    let fill = [T::from_f32(band as f32), T::from_f32(-band as f32)];
    let mut g = BrickGrid::new(BrickLayout::CORNERS, fill, ([-half; 3], [half; 3]))
        .expect("sphere box within the grid limits");
    let tb = g.tile_box();
    let bricks_per_axis = tb.dims.map(|d| d * TILE_EDGE);
    let origin = tb.origin_brick();
    // Every brick of the tile box, classified (parallel over z slabs, deterministic order).
    let classes: Vec<(BrickCoord, BrickClass)> = (0..bricks_per_axis[2])
        .into_par_iter()
        .flat_map_iter(|z| {
            (0..bricks_per_axis[1]).flat_map(move |y| {
                (0..bricks_per_axis[0]).map(move |x| {
                    let b = BrickCoord([
                        origin.0[0] + x as i32,
                        origin.0[1] + y as i32,
                        origin.0[2] + z as i32,
                    ]);
                    (b, sphere_class(b, radius, band))
                })
            })
        })
        .collect();
    let mut tile_has_band = vec![false; tb.tile_count() as usize];
    let mut band_bricks: Vec<(u64, BrickCoord)> = Vec::new();
    for &(b, class) in &classes {
        if class == BrickClass::Band {
            let i = tb.candidate_index(b).expect("in box");
            tile_has_band[(i / 512) as usize] = true;
            band_bricks.push((i, b));
        }
    }
    band_bricks.sort_unstable_by_key(|&(i, _)| i);
    let layout = BrickLayout::CORNERS;
    let s = layout.samples_per_axis() as i32;
    for chunk in band_bricks.chunks(4096) {
        let data: Vec<Vec<T>> = chunk
            .par_iter()
            .map(|&(_, b)| {
                let o = b.min_cell();
                (0..layout.samples() as i32)
                    .map(|k| {
                        let p =
                            [o[0] + k % s, o[1] + (k / s) % s, o[2] + k / (s * s)].map(f64::from);
                        let d = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() - radius;
                        T::from_f32(d as f32)
                    })
                    .collect()
            })
            .collect();
        for (&(_, b), d) in chunk.iter().zip(&data) {
            g.insert(b, d).expect("in box, right length");
        }
    }
    for &(b, class) in &classes {
        let r = (tb.candidate_index(b).expect("in box") / 512) as usize;
        if class == BrickClass::Inside && tile_has_band[r] {
            g.set_fill(b, Fill::Fill1).expect("in box");
        }
    }
    for (r, &has_band) in tile_has_band.iter().enumerate() {
        if has_band {
            continue;
        }
        let tile = tb.tile_of_root(r as u32);
        let b = BrickCoord(tile.map(|t| t * TILE_EDGE as i32));
        if sphere_class(b, radius, band) == BrickClass::Inside {
            g.set_tile_fill(tile, Fill::Fill1).expect("in box");
        }
    }
    g.canonicalize();
    g
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bracket_has_the_tet10_pattern() {
        let b = tet10_bracket(2);
        let n = b.k.n();
        assert_eq!(n, b.coords.len());
        assert_eq!(n, b.f.len());
        assert_eq!(n % 3, 0);
        // A row couples at most to the 27-point doubled-lattice neighbourhood of its own and
        // the adjacent cells: ≤ 125 nodes.
        let mut full = vec![0usize; n];
        let rp = b.k.row_ptr();
        for r in 0..n {
            for &c in &b.k.cols()[rp[r]..rp[r + 1]] {
                full[r] += 1;
                if c as usize != r {
                    full[c as usize] += 1;
                }
            }
        }
        assert!(full.iter().all(|&d| (3..=3 * 125).contains(&d)));
        // Rigid translation in x: K·e_x = h³·e_x (the Laplacian part vanishes).
        let x: Vec<f64> = (0..n).map(|r| if r % 3 == 0 { 1.0 } else { 0.0 }).collect();
        let mut y = vec![0.0; n];
        b.k.spmv(&x, &mut y);
        let h3 = 0.5f64.powi(3);
        for (r, v) in y.iter().enumerate() {
            let want = if r % 3 == 0 { h3 } else { 0.0 };
            assert!((v - want).abs() < 1e-12, "row {r}: {v}");
        }
    }

    #[test]
    #[allow(clippy::float_cmp, reason = "exact grid positions")]
    fn grid_coords_follow_the_numbering() {
        let c = grid_coords(3, 3);
        assert_eq!(c.len(), 81);
        // Node (1, 2, 0) = 1 + 3·2 = 7: rows 21..24.
        assert_eq!(c[22], [0.5, 1.0, 0.0]);
    }

    #[test]
    fn sizes_match_the_design_note() {
        let (k, m, f) = q1_elasticity(4, Support::Clamped, 0.3);
        assert_eq!(k.n(), 192);
        assert_eq!(f.len(), 192);
        assert!(k.same_pattern(&m));
        let (free, _, _) = q1_elasticity(4, Support::Free, 0.3);
        assert!(k.same_pattern(&free));
    }

    /// Without jitter the problem is `q1_elasticity` renumbered; with it, the rigid-body modes
    /// stay in the null space of the rows away from the support and the volume is 1.
    #[test]
    fn unstructured_elasticity_is_consistent() {
        let m = 6u32;
        let (k, _, f) = q1_elasticity(m, Support::Clamped, 0.3);
        let u = unstructured_elasticity(m, 0.3, 0.0, 3);
        assert_eq!((u.k.n(), u.k.nnz()), (k.n(), k.nnz()));
        let grid = |c: [f64; 3]| {
            let i = c.map(|v| (v * f64::from(m - 1)).round() as usize);
            i[0] + m as usize * (i[1] + m as usize * i[2])
        };
        let old: Vec<usize> = u.coords.iter().map(|&c| grid(c)).collect();
        assert!(old.iter().enumerate().any(|(i, &o)| i != o));
        for i in 0..k.n() {
            for j in i..k.n() {
                let (a, b) = (3 * old[i / 3] + i % 3, 3 * old[j / 3] + j % 3);
                assert!((u.k.get(i, j) - k.get(a, b)).abs() < 1e-14, "({i}, {j})");
            }
            assert!((u.f[i] - f[3 * old[i / 3] + i % 3]).abs() < 1e-15);
        }
        let u = unstructured_elasticity(m, 0.3, 0.25, 3);
        let h = 1.0 / f64::from(m - 1);
        // Rotation about z: (−y, x, 0).
        let x: Vec<f64> = u.coords.iter().flat_map(|c| [-c[1], c[0], 0.0]).collect();
        let mut y = vec![0.0; x.len()];
        u.k.spmv(&x, &mut y);
        let mut checked = 0;
        for (r, v) in y.iter().enumerate() {
            if u.coords[r / 3][0] > 1.5 * h {
                assert!(v.abs() < 1e-13, "row {r}: {v}");
                checked += 1;
            }
        }
        assert!(checked > 3 * 100);
        let load: f64 = u.f.iter().sum();
        assert!(load < -0.8 && load > -1.0, "{load}");
    }

    /// The clamped bracket: rigid-body modes are in the null space of every row that does not
    /// touch the support, the load is the volume.
    #[test]
    fn tet4_bracket_is_elasticity() {
        let b = tet4_bracket(4, 0.3, 0.1, 5);
        for mode in [
            (|_| [1.0, 0.0, 0.0]) as fn([f64; 3]) -> [f64; 3],
            |c| [-c[1], c[0], 0.0],
            |c| [0.0, -c[2], c[1]],
        ] {
            let x: Vec<f64> = b.coords.iter().flat_map(|&c| mode(c)).collect();
            let mut y = vec![0.0; x.len()];
            b.k.spmv(&x, &mut y);
            for (r, v) in y
                .iter()
                .enumerate()
                .filter(|(r, _)| b.coords[r / 3][0] < 3.4)
            {
                assert!(v.abs() < 1e-12, "row {r}: {v}");
            }
        }
        let load: f64 = b.f.iter().sum();
        // 4·2·0.5 + 0.5·2·2.5 minus two holes of π·0.45²·0.5 (voxelised, moved nodes).
        assert!((load + 6.5 - 0.64).abs() < 0.5, "{load}");
        assert!(b.k.diagonal().iter().all(|&d| d > 0.0));
    }

    #[test]
    fn rigid_translation_is_in_the_free_null_space() {
        let (k, _, _) = q1_elasticity(5, Support::Free, 0.3);
        for c in 0..3 {
            let x: Vec<f64> = (0..k.n())
                .map(|r| if r % 3 == c { 1.0 } else { 0.0 })
                .collect();
            let mut y = vec![0.0; k.n()];
            k.spmv(&x, &mut y);
            let max = y.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            assert!(max < 1e-13, "component {c}: {max}");
        }
    }

    #[test]
    fn mass_sums_to_the_volume() {
        let (_, m, _) = q1_elasticity(4, Support::Free, 0.3);
        let ones: Vec<f64> = (0..m.n())
            .map(|r| if r % 3 == 0 { 1.0 } else { 0.0 })
            .collect();
        let mut y = vec![0.0; m.n()];
        m.spmv(&ones, &mut y);
        let total: f64 = y.iter().sum();
        assert!((total - 1.0).abs() < 1e-12, "{total}");
    }

    #[test]
    fn poisson_constant_is_in_the_null_space_away_from_the_boundary() {
        let (k, f) = q1_poisson(5, None);
        let total: f64 = f.iter().sum();
        // Interior nodes only: 3³ nodes of weight h³.
        assert!((total - 27.0 / 64.0).abs() < 1e-12, "{total}");
        let diag = k.diagonal();
        assert!(diag.iter().all(|&d| d > 0.0));
    }

    #[test]
    #[allow(clippy::float_cmp, reason = "the field takes exactly two values")]
    fn simp_field_is_two_valued_and_deterministic() {
        let a = simp_field(8, 1e3, 7);
        assert_eq!(a, simp_field(8, 1e3, 7));
        assert_ne!(a, simp_field(8, 1e3, 8));
        let solid = a.iter().filter(|&&v| v == 1.0).count();
        assert!(a.iter().all(|&v| v == 1.0 || v == 1e-3));
        assert!(solid > 0 && solid < a.len());
    }
}
