//! Solver settings and statistics (FEM-01 data; the solvers are FEM-04, FEM-07, FEM-08, FEM-10).

use serde::{Deserialize, Serialize};

/// Which linear solver to use.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SolverChoice {
    /// Direct below the memory threshold, GPU iterative above it (FEM-08).
    Auto,
    /// Sparse Cholesky (CMP-03).
    Direct,
    /// GPU PCG with p-multigrid (FEM-08).
    GpuIterative {
        /// Relative residual tolerance (1e-8).
        rel_tol: f64,
        /// Iteration cap.
        max_iter: u32,
    },
}

/// Solver settings of a study.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SolverSettings {
    /// Linear solver.
    pub solver: SolverChoice,
    /// Modes to compute (modal, buckling; Fusion's default 8).
    pub modes: u32,
    /// Eigen shift, Hz (negative so free-free models work).
    pub shift_hz: f64,
    /// Lower frequency bound, Hz.
    pub min_freq_hz: Option<f64>,
    /// Upper frequency bound, Hz.
    pub max_freq_hz: Option<f64>,
}

impl Default for SolverSettings {
    fn default() -> Self {
        SolverSettings {
            solver: SolverChoice::Auto,
            modes: 8,
            shift_hz: -1.0,
            min_freq_hz: None,
            max_freq_hz: None,
        }
    }
}

/// Timing and solver facts recorded in the result header and printed by the CLI.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SolveStats {
    /// DOFs of the reduced system.
    pub dofs: usize,
    /// Non-zeros of the stiffness matrix.
    pub nnz: usize,
    /// Solver used.
    pub solver: String,
    /// Iterations (iterative solvers).
    pub iterations: u32,
    /// Assembly time, s.
    pub t_assemble_s: f64,
    /// Factorisation time, s.
    pub t_factor_s: f64,
    /// Solve time, s.
    pub t_solve_s: f64,
    /// Stress recovery time, s.
    pub t_recover_s: f64,
    /// Peak memory, bytes.
    pub peak_bytes: u64,
}
