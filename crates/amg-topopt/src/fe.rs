//! Voxel finite elements: settings and the memory estimate (note §5).
//!
//! GEN-01 adds the serialized [`FeSettings`], [`SolveInfo`] and [`estimate_bytes`] (note §5.6),
//! which the study precheck compares with the memory budget. GEN-14 (CPU reference) and GEN-03
//! (GPU) add the operator, the multigrid hierarchy and `VoxelFe`, whose `estimate_bytes` should
//! delegate here (and refine the constants once measured).

use serde::{Deserialize, Serialize};

use crate::grid::GridFrame;

/// Linear-solver settings of the voxel model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeSettings {
    /// Relative residual inside the optimisation loop (1e-4).
    pub rel_tol: f64,
    /// Relative residual for the final metrics (1e-6).
    pub final_tol: f64,
    /// PCG iteration limit (200).
    pub max_iter: u32,
    /// `E_min / E_0` of void cells (1e-6, note §5.5).
    pub e_min_ratio: f64,
    /// Multigrid coarsest level size for the direct solve, DOF (40 000).
    pub coarse_dofs: u32,
    /// Chebyshev–Jacobi smoother sweeps per level (2).
    pub smoother_sweeps: u32,
}

impl Default for FeSettings {
    fn default() -> Self {
        FeSettings {
            rel_tol: 1e-4,
            final_tol: 1e-6,
            max_iter: 200,
            e_min_ratio: 1e-6,
            coarse_dofs: 40_000,
            smoother_sweeps: 2,
        }
    }
}

/// Facts of one linear solve.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SolveInfo {
    /// PCG iterations.
    pub iterations: u32,
    /// Final relative residual.
    pub rel_residual: f64,
    /// Wall time, s.
    pub seconds: f64,
}

/// DOF vectors the solver keeps: PCG (u, r, z, p, Kp) plus two per level for the smoother and
/// the transfers; the coarse levels add about 1/7 of the fine level (note §5.6), so 7 × 8/7.
const SOLVER_VECTORS: u64 = 8;
/// Per-element buffers: densities (x, x̃, x̄), sensitivities, filter scratch, constraint
/// gradients, cell states, variable map; 4 bytes each.
const ELEM_BUFFERS: u64 = 10;

/// Estimated bytes of the voxel model on its backend (note §5.6): solver vectors in
/// `real_bytes` precision (4 for f32, 8 for f64), one warm-start displacement per extra load
/// case, and the per-element optimisation buffers. ≈ 150 MB at 1 M f32 voxels, ≈ 1.2 GB at
/// 8 M. Saturates instead of overflowing.
pub fn estimate_bytes(g: &GridFrame, cases: usize, real_bytes: u32) -> u64 {
    let dof_vector = dof_vector_bytes(g, real_bytes);
    let extra_cases = u64::try_from(cases.saturating_sub(1)).unwrap_or(u64::MAX);
    let solver = dof_vector.saturating_mul(SOLVER_VECTORS.saturating_add(extra_cases));
    let elems = g.elem_count_u64().saturating_mul(4 * ELEM_BUFFERS);
    solver.saturating_add(elems)
}

/// Bytes of one DOF vector (3 per node), the largest single buffer of the model.
pub fn dof_vector_bytes(g: &GridFrame, real_bytes: u32) -> u64 {
    g.node_count_u64()
        .saturating_mul(3)
        .saturating_mul(u64::from(real_bytes))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::Resolution;
    use amg_core::{Aabb3, Point3};

    #[test]
    fn estimate_matches_the_note() {
        let frame = |n| {
            GridFrame::plan(
                &Aabb3::new(Point3::ZERO, Point3::splat(100.0)),
                Resolution::Voxels(n),
                None,
            )
            .unwrap()
        };
        let mb = |b: u64| b / 1_000_000;
        let one = estimate_bytes(&frame(1_000_000), 1, 4);
        assert!((120..=180).contains(&mb(one)), "{} MB", mb(one));
        let eight = estimate_bytes(&frame(8_000_000), 1, 4);
        assert!((1000..=1400).contains(&mb(eight)), "{} MB", mb(eight));
        // f64 and more cases cost more.
        assert!(estimate_bytes(&frame(1_000_000), 1, 8) > one);
        assert!(estimate_bytes(&frame(1_000_000), 3, 4) > one);
        assert_eq!(
            dof_vector_bytes(&frame(1_000_000), 4),
            frame(1_000_000).node_count_u64() * 12
        );
        let huge = GridFrame {
            origin: Point3::ZERO,
            h: [1.0; 3],
            dims: [u32::MAX; 3],
        };
        assert_eq!(estimate_bytes(&huge, usize::MAX, 8), u64::MAX);
    }

    #[test]
    fn defaults() {
        let s = FeSettings::default();
        assert_eq!(
            (s.max_iter, s.coarse_dofs, s.smoother_sweeps),
            (200, 40_000, 2)
        );
    }
}
