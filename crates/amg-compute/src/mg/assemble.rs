//! CPU side of the structured-grid multigrid: grid coarsening rule and the assembled f64
//! Q1 Poisson matrix (the coarse-level matrix of `Q1Poisson` and a CPU reference for tests).

use rayon::prelude::*;

use crate::grid::DenseGrid;
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// Node counts of the next coarser level of a vertex-centred grid with `nodes` per axis:
/// `⌈(n − 1)/2⌉ + 1` (coarse node `c` sits on fine node `2c`). An axis with an odd number of
/// cells is padded by one void cell first, so repeated coarsening is padding to `2^k·m + 1`
/// (S15 design note §7.2). Axes of fewer than 2 nodes stay as they are.
pub fn coarse_nodes(nodes: [u32; 3]) -> [u32; 3] {
    nodes.map(|n| if n < 2 { n } else { (n - 1).div_ceil(2) + 1 })
}

/// Number of nodes of a grid.
pub(crate) fn node_count(nodes: [u32; 3]) -> u64 {
    nodes.iter().map(|&n| u64::from(n)).product()
}

/// Cells per axis of a node grid (`n − 1`, at least 0).
pub(crate) fn cells_of(nodes: [u32; 3]) -> [u32; 3] {
    nodes.map(|n| n.saturating_sub(1))
}

/// Checks the inputs of a Q1 Poisson operator: at least 2 nodes per axis, one coefficient per
/// cell, one fixed flag per node, and u32 node indices.
pub(crate) fn check_q1_dims(
    nodes: [u32; 3],
    coeff_dims: [u32; 3],
    fixed_dims: [u32; 3],
) -> ComputeResult<()> {
    if nodes.iter().any(|&n| n < 2) {
        return Err(ComputeError::Shape(format!(
            "Q1Poisson: {nodes:?} nodes; every axis needs at least 2"
        )));
    }
    if coeff_dims != cells_of(nodes) {
        return Err(ComputeError::Shape(format!(
            "Q1Poisson: coefficient grid {coeff_dims:?}, expected one value per cell {:?}",
            cells_of(nodes)
        )));
    }
    if fixed_dims != nodes {
        return Err(ComputeError::Shape(format!(
            "Q1Poisson: fixed grid {fixed_dims:?}, expected one flag per node {nodes:?}"
        )));
    }
    if node_count(nodes) > u64::from(u32::MAX) {
        return Err(ComputeError::Shape(format!(
            "Q1Poisson: {nodes:?} nodes exceed the u32 index range"
        )));
    }
    Ok(())
}

/// The assembled Q1 Poisson matrix (`−∇·(k∇u)`, trilinear hexahedra of side `h`, per-cell
/// `k`) in f64, the CPU twin of `Q1Poisson`'s matrix-free operator (S15 CMP-05).
///
/// `coeff` has one value per cell (`nodes − 1` per axis), `fixed` one flag per node (non-zero =
/// Dirichlet). Fixed DOFs stay in the system as decoupled rows: their diagonal is the assembled
/// one and every entry coupling them to another DOF is left out, so `A x = b` with `b = 0` at
/// fixed nodes gives `x = 0` there. The pattern depends only on the dims and the mask (entries
/// whose coefficients are 0 are stored as zeros), so a coefficient update keeps it. A node whose
/// cells all have coefficient 0 gets a zero row.
///
/// The element matrix of a cube of side `h` is `h·K̂` with `K̂_aa = 1/3`, `K̂_ab = 0` for
/// edge neighbours and `−1/12` for face and body diagonals, so the stencil has 21 points.
///
/// # Errors
/// [`ComputeError::Shape`] for inconsistent dims (see `Q1Poisson::new`).
pub fn q1_poisson_csr(
    coeff: &DenseGrid<f32>,
    fixed: &DenseGrid<u8>,
    h: f64,
) -> ComputeResult<SymCsr> {
    let nodes = fixed.dims;
    check_q1_dims(nodes, coeff.dims, fixed.dims)?;
    let k: Vec<f64> = coeff.data.iter().map(|&v| f64::from(v)).collect();
    let f: Vec<bool> = fixed.data.iter().map(|&v| v != 0).collect();
    Ok(assemble_q1(nodes, h, &k, &f))
}

/// [`q1_poisson_csr`] on raw per-cell coefficients and per-node flags (lengths checked by the
/// callers).
pub(crate) fn assemble_q1(nodes: [u32; 3], h: f64, coeff: &[f64], fixed: &[bool]) -> SymCsr {
    let [nx, ny, nz] = nodes.map(|v| v as usize);
    let [cx, cy, _] = cells_of(nodes).map(|v| v as usize);
    let n = nx * ny * nz;
    debug_assert_eq!(fixed.len(), n);
    let (c_diag, c_off) = (h / 3.0, h / 12.0);
    let cell = |i: usize, j: usize, k: usize| coeff[i + cx * (j + cy * k)];
    // Upper neighbour offsets with |dx| + |dy| + |dz| ≥ 2 (edge neighbours have K̂ = 0), in
    // increasing index order.
    let offsets: Vec<[i64; 3]> = {
        let mut v = Vec::new();
        for dz in -1i64..=1 {
            for dy in -1i64..=1 {
                for dx in -1i64..=1 {
                    if (dz, dy, dx) > (0, 0, 0) && dx.abs() + dy.abs() + dz.abs() >= 2 {
                        v.push([dx, dy, dz]);
                    }
                }
            }
        }
        v
    };
    let dims = [nx as i64, ny as i64, nz as i64];
    // Cells along one axis shared by node `p` and its neighbour at offset `d`: `min(p, p+d)`
    // when `d ≠ 0`, else `p − 1` and `p`; those inside the grid.
    let shared = |p: i64, d: i64, ncells: i64| -> ([i64; 2], usize) {
        if d != 0 {
            ([p.min(p + d), 0], 1)
        } else {
            match (p > 0, p < ncells) {
                (true, true) => ([p - 1, p], 2),
                (true, false) => ([p - 1, 0], 1),
                (false, true) => ([p, 0], 1),
                (false, false) => ([0, 0], 0),
            }
        }
    };
    let ncells = [dims[0] - 1, dims[1] - 1, dims[2] - 1];
    let rows: Vec<(Vec<u32>, Vec<f64>)> = (0..n)
        .into_par_iter()
        .map(|p| {
            let ijk = [
                (p % nx) as i64,
                ((p / nx) % ny) as i64,
                (p / (nx * ny)) as i64,
            ];
            let sum_cells = |d: [i64; 3]| -> f64 {
                let ax: Vec<([i64; 2], usize)> =
                    (0..3).map(|a| shared(ijk[a], d[a], ncells[a])).collect();
                let mut s = 0.0;
                for &k in &ax[2].0[..ax[2].1] {
                    for &j in &ax[1].0[..ax[1].1] {
                        for &i in &ax[0].0[..ax[0].1] {
                            s += cell(i as usize, j as usize, k as usize);
                        }
                    }
                }
                s
            };
            let mut cols = vec![p as u32];
            let mut vals = vec![c_diag * sum_cells([0, 0, 0])];
            if fixed[p] {
                return (cols, vals);
            }
            for d in &offsets {
                let q = [ijk[0] + d[0], ijk[1] + d[1], ijk[2] + d[2]];
                if (0..3).any(|a| q[a] < 0 || q[a] >= dims[a]) {
                    continue;
                }
                let qi = (q[0] + dims[0] * (q[1] + dims[1] * q[2])) as usize;
                if fixed[qi] {
                    continue;
                }
                cols.push(qi as u32);
                vals.push(-c_off * sum_cells(*d));
            }
            (cols, vals)
        })
        .collect();
    let mut row_ptr = Vec::with_capacity(n + 1);
    row_ptr.push(0usize);
    let total: usize = rows.iter().map(|r| r.0.len()).sum();
    let mut cols = Vec::with_capacity(total);
    let mut vals = Vec::with_capacity(total);
    for (c, v) in rows {
        cols.extend_from_slice(&c);
        vals.extend_from_slice(&v);
        row_ptr.push(cols.len());
    }
    #[allow(
        clippy::expect_used,
        reason = "the pattern is sorted, upper and in range by construction"
    )]
    SymCsr::from_raw(n, row_ptr, cols, vals).expect("valid Q1 pattern")
}

/// Node positions (grid units) of a `nodes` grid, for the nested dissection of the coarse
/// factorisation.
#[cfg(feature = "gpu")]
pub(crate) fn node_coords(nodes: [u32; 3]) -> Vec<[f64; 3]> {
    let mut out = Vec::with_capacity(node_count(nodes) as usize);
    for k in 0..nodes[2] {
        for j in 0..nodes[1] {
            for i in 0..nodes[0] {
                out.push([f64::from(i), f64::from(j), f64::from(k)]);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testprob::q1_poisson;

    #[test]
    fn coarse_nodes_pad_odd_cell_counts() {
        assert_eq!(coarse_nodes([257, 129, 65]), [129, 65, 33]);
        // 99 cells → 50 → 25: padding to 100 = 4·25.
        assert_eq!(coarse_nodes([100, 100, 100]), [51, 51, 51]);
        assert_eq!(coarse_nodes([51, 3, 2]), [26, 2, 2]);
        assert_eq!(coarse_nodes([1, 0, 2]), [1, 0, 2]);
    }

    /// The assembly equals `testprob::q1_poisson` (boundary fixed) entry by entry.
    #[test]
    fn matches_testprob_q1_poisson() {
        let n = 7u32;
        let cells = (n - 1) as usize;
        let coeff: Vec<f32> = (0..cells.pow(3))
            .map(|i| 0.5 + (i % 7) as f32 * 0.25)
            .collect();
        let (reference, _) = q1_poisson(n, Some(&coeff));
        let fixed = DenseGrid::from_fn([n; 3], |p| {
            u8::from(p.iter().any(|&c| c == 0 || c == n - 1))
        });
        let grid = DenseGrid {
            dims: [n - 1; 3],
            data: coeff,
        };
        let a = q1_poisson_csr(&grid, &fixed, 1.0 / f64::from(n - 1)).unwrap();
        assert_eq!(a.n(), reference.n());
        for i in 0..a.n() {
            for j in i..a.n() {
                let (x, y) = (a.get(i, j), reference.get(i, j));
                assert!(
                    (x - y).abs() <= 1e-14 * y.abs().max(1.0),
                    "({i}, {j}): {x} vs {y}"
                );
            }
        }
    }

    #[test]
    fn rows_sum_to_zero_inside_and_fixed_rows_decouple() {
        let nodes = [5u32, 4, 3];
        let coeff = DenseGrid::from_fn(cells_of(nodes), |c| 1.0 + c[0] as f32);
        let mut fixed = DenseGrid::<u8>::new(nodes);
        fixed.set([0, 0, 0], 1);
        let a = q1_poisson_csr(&coeff, &fixed, 0.5).unwrap();
        let ones = vec![1.0; a.n()];
        let mut y = vec![0.0; a.n()];
        a.spmv(&ones, &mut y);
        // Free nodes away from the fixed one: zero row sums (Neumann everywhere else).
        let idx = |i: u32, j: u32, k: u32| (i + nodes[0] * (j + nodes[1] * k)) as usize;
        assert!(y[idx(3, 2, 2)].abs() < 1e-14, "{}", y[idx(3, 2, 2)]);
        let p = idx(0, 0, 0);
        assert_eq!(y[p].to_bits(), a.get(p, p).to_bits());
        assert!(a.get(p, p) > 0.0);
        // Fixed rows are decoupled (the entry is not stored); free couplings are negative.
        assert_eq!(a.get(p, idx(1, 1, 0)).to_bits(), 0.0f64.to_bits());
        assert!(a.get(idx(1, 1, 0), idx(2, 2, 0)) < 0.0);
        assert!(matches!(
            q1_poisson_csr(&coeff, &DenseGrid::new([5, 4, 4]), 1.0),
            Err(ComputeError::Shape(_))
        ));
    }
}
