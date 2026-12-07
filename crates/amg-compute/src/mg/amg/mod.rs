//! Smoothed-aggregation algebraic multigrid (CMP-11; S15 Interfaces, `amg_compute::mg`; design
//! note §7.3) for matrices without a grid: unstructured meshes, elasticity with 3 DOFs per node.
//!
//! - [`AmgHierarchy::build`] is the setup, on the CPU in f64 and only from the matrix and its
//!   near-null space (rigid-body modes for elasticity): strength of connection by node
//!   blocks, aggregation along an advancing front, the tentative prolongator by orthonormalising
//!   the near-null space per aggregate, one damped-Jacobi smoothing of it, Galerkin products
//!   (Vaněk, Mandel, Brezina 1996). It does not depend on the GPU precision.
//! - [`Amg<R>`] (feature `gpu`) is the V-cycle on the GPU in precision `R`, a
//!   [`GpuPreconditioner<R>`](crate::iter::GpuPreconditioner): `Chebyshev` smoothing on every
//!   level, the coarsest level by CMP-03 Cholesky in f64 on the CPU, as in [`Gmg`](super::Gmg).
//! - [`CpuAmg`] is the same cycle in f64 on the CPU: the reference, and the preconditioner for
//!   `pcg_cpu` without a GPU.

mod aggregate;
mod bsr;
mod cpu;
#[cfg(feature = "gpu")]
mod gpu;
mod setup;

use std::sync::Arc;

use amg_jobs::JobCtx;

use crate::iter::ChebyshevOpts;
use crate::sparse::{Cholesky, FactorOpts, SymCsr, SymbolicFactor};
use crate::{ComputeError, ComputeResult};

pub use cpu::CpuAmg;
#[cfg(feature = "gpu")]
pub use gpu::Amg;

/// Levels at most.
const MAX_LEVELS: usize = 32;

/// The vectors the coarse levels must represent well: those `A` (before supports) maps to
/// about zero. Entries at decoupled rows (fixed DOFs) are ignored.
#[derive(Clone, Copy, Debug)]
pub enum NearNullSpace<'a> {
    /// One constant vector per DOF of a node: scalar problems (heat, Poisson).
    Constant,
    /// The 6 rigid-body modes, from one position per node (any length unit): elasticity with 3
    /// displacement DOFs per node in the axes of the positions.
    RigidBody(&'a [[f64; 3]]),
    /// Any other space (e.g. rigid-body modes in rotated node frames): `count` vectors,
    /// `values[row·count + vector]`.
    Vectors {
        /// Row-major `n × count` values.
        values: &'a [f64],
        /// Number of vectors: the DOFs per node of every coarse level.
        count: usize,
    },
}

/// Options of [`AmgHierarchy::build`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AmgOpts {
    /// Coarsen while a level has more DOFs than this; the last level is factored and solved
    /// once per cycle on the CPU while the GPU waits. Default 1 000.
    pub max_coarse_dofs: usize,
    /// Nodes `p`, `q` are strongly connected when `‖A_pq‖ > strength·√(‖A_pp‖ ‖A_qq‖)`
    /// (Frobenius norms of the node blocks); halved on every coarser level. 0 uses every
    /// non-zero coupling. Default 0.02 (CMP-11 measurement: 25 iterations against 38 with 0 on a
    /// 632 k DOF thin-walled TET4 part, 12 against 14 on a 1 M DOF cube).
    pub strength: f64,
    /// `ω` of the prolongator smoothing `P = (I − ω/λmax · D⁻¹A) P₀`; 0 leaves the tentative
    /// prolongator as it is (plain aggregation). Default 4/3.
    pub prolongator_damping: f64,
    /// Smoothing sweeps before the coarse correction, at least 1. Default 2.
    pub pre_smooth: u32,
    /// Smoothing sweeps after the coarse correction; equal to `pre_smooth` for a symmetric
    /// cycle (PCG). Default 2.
    pub post_smooth: u32,
    /// The Chebyshev–Jacobi smoother of every level. Default [`ChebyshevOpts::default`].
    pub smoother: ChebyshevOpts,
}

impl Default for AmgOpts {
    fn default() -> Self {
        AmgOpts {
            max_coarse_dofs: 1_000,
            strength: 0.02,
            prolongator_damping: 4.0 / 3.0,
            pre_smooth: 2,
            post_smooth: 2,
            smoother: ChebyshevOpts::default(),
        }
    }
}

/// The smoothed-aggregation hierarchy of one matrix: prolongators, coarse matrices (f64) and the
/// factorisation of the coarsest. It does not keep the fine matrix.
pub struct AmgHierarchy {
    dofs_per_node: usize,
    n: usize,
    fine_nnz: usize,
    steps: Vec<setup::Step>,
    coarse: Arc<Cholesky>,
    opts: AmgOpts,
}

impl std::fmt::Debug for AmgHierarchy {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AmgHierarchy")
            .field("level_dofs", &self.level_dofs())
            .field("operator_complexity", &self.operator_complexity())
            .field("opts", &self.opts)
            .finish_non_exhaustive()
    }
}

/// Full (both triangles) entry count of an upper-stored matrix with its whole diagonal.
fn full_nnz(a: &SymCsr) -> usize {
    (2 * a.nnz()).saturating_sub(a.n())
}

impl AmgHierarchy {
    /// Builds the hierarchy of the SPD matrix `a`, whose rows `dofs_per_node·p ..
    /// dofs_per_node·(p + 1)` belong to node `p`. Nodes may be numbered in any order. Fixed DOFs
    /// stay in the system as decoupled rows (zero off the diagonal), as everywhere in this
    /// crate; the coarse levels leave them out. Runs on the rayon pool; the result does not
    /// depend on the thread count. Reports progress through `ctx`.
    ///
    /// # Errors
    /// [`ComputeError::Config`] for invalid options; [`ComputeError::Shape`] when `a.n()` is not a multiple
    /// of `dofs_per_node` or the near-null space does not fit; [`ComputeError::InvalidMatrix`]
    /// for a non-positive diagonal entry; `NotPositiveDefinite` from the coarsest level (an
    /// unsupported body, for example); `Cancelled` through `ctx`.
    pub fn build(
        a: &SymCsr,
        dofs_per_node: usize,
        near_null: NearNullSpace<'_>,
        opts: &AmgOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        let s = opts.smoother;
        if opts.max_coarse_dofs == 0
            || !(0.0..1.0).contains(&opts.strength)
            || !(0.0..2.0).contains(&opts.prolongator_damping)
            || opts.pre_smooth == 0
            || s.degree == 0
            || s.estimate_steps == 0
            || s.ratio.is_nan()
            || s.ratio <= 1.0
        {
            return Err(ComputeError::Config(format!("AMG: invalid {opts:?}")));
        }
        if dofs_per_node == 0 || !a.n().is_multiple_of(dofs_per_node) {
            return Err(ComputeError::Shape(format!(
                "AMG: {} rows with {dofs_per_node} DOFs per node",
                a.n()
            )));
        }
        ctx.progress_msg(0.0, "algebraic multigrid: reading the matrix");
        let (mut b, k) = setup::near_null(a, dofs_per_node, near_null)?;
        if let Some((row, d)) = a
            .diagonal()
            .into_iter()
            .enumerate()
            .find(|(_, d)| d.is_nan() || *d <= 0.0)
        {
            return Err(ComputeError::InvalidMatrix(format!(
                "AMG: the diagonal entry of row {row} is {d:e}; it must be positive"
            )));
        }
        let mut steps: Vec<setup::Step> = Vec::new();
        if a.n() > opts.max_coarse_dofs {
            let mut m = bsr::Bsr::from_sym(a, dofs_per_node)?;
            setup::mask_decoupled(&m, &mut b, k);
            while m.nrows * m.br > opts.max_coarse_dofs && steps.len() + 1 < MAX_LEVELS {
                let level = steps.len();
                // The first level is most of the work.
                ctx.progress_msg(
                    1.0 - 0.9 * 0.2f32.powi(level as i32),
                    &format!(
                        "algebraic multigrid: coarsening level {level} ({} DOF)",
                        m.nrows * m.br
                    ),
                );
                let Some((step, next, bc)) = setup::coarsen(&m, &b, k, level, opts, ctx)? else {
                    break;
                };
                steps.push(step);
                (m, b) = (next, bc);
            }
        }
        ctx.progress_msg(0.98, "algebraic multigrid: coarse factorisation");
        let last = steps.last().map_or(a, |s| &s.a);
        let sym = SymbolicFactor::analyze(last, &FactorOpts::default())?;
        let coarse = Arc::new(Cholesky::factor(&sym, last, ctx)?);
        ctx.progress_msg(1.0, "algebraic multigrid ready");
        Ok(AmgHierarchy {
            dofs_per_node,
            n: a.n(),
            fine_nnz: full_nnz(a),
            steps,
            coarse,
            opts: *opts,
        })
    }

    /// Number of levels (1 when the matrix is small enough for the direct solve).
    pub fn levels(&self) -> usize {
        self.steps.len() + 1
    }

    /// DOFs of every level, fine first.
    pub fn level_dofs(&self) -> Vec<usize> {
        std::iter::once(self.n)
            .chain(self.steps.iter().map(|s| s.a.n()))
            .collect()
    }

    /// DOFs per node of the fine matrix.
    pub fn dofs_per_node(&self) -> usize {
        self.dofs_per_node
    }

    /// Entries of all level matrices over those of the fine one: the cost of a cycle (and the
    /// memory) relative to smoothing on the fine level only.
    pub fn operator_complexity(&self) -> f64 {
        let coarse: usize = self.steps.iter().map(|s| full_nnz(&s.a)).sum();
        1.0 + coarse as f64 / self.fine_nnz.max(1) as f64
    }

    /// The options the hierarchy was built with.
    pub fn opts(&self) -> &AmgOpts {
        &self.opts
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iter::{CpuPreconditioner, PcgOpts, SolveStats, pcg_cpu, uniform01};
    use crate::sparse::TripletBuilder;
    use crate::testprob::{
        Support, UnstructuredElasticity, q1_elasticity, q1_poisson, tet4_bracket,
        unstructured_elasticity,
    };

    fn job() -> JobCtx {
        JobCtx::detached()
    }

    fn solve(a: &SymCsr, h: &AmgHierarchy, b: &[f64], rel_tol: f64) -> (SolveStats, Vec<f64>) {
        let mut x = vec![0.0; a.n()];
        let opts = PcgOpts {
            rel_tol,
            max_iter: 200,
            ..PcgOpts::default()
        };
        let m = h.cpu_cycle(a, &job()).unwrap();
        let s = pcg_cpu(a, &m, b, &mut x, &opts, &job()).unwrap();
        (s, x)
    }

    fn build(u: &UnstructuredElasticity, opts: &AmgOpts) -> AmgHierarchy {
        AmgHierarchy::build(&u.k, 3, NearNullSpace::RigidBody(&u.coords), opts, &job()).unwrap()
    }

    fn small_coarse() -> AmgOpts {
        AmgOpts {
            max_coarse_dofs: 100,
            ..AmgOpts::default()
        }
    }

    fn cholesky(a: &SymCsr, b: &[f64]) -> Vec<f64> {
        let sym = SymbolicFactor::analyze(a, &FactorOpts::default()).unwrap();
        let mut x = b.to_vec();
        Cholesky::factor(&sym, a, &job())
            .unwrap()
            .solve_in_place(&mut x);
        x
    }

    fn rel_diff(x: &[f64], y: &[f64]) -> f64 {
        let d: f64 = x.iter().zip(y).map(|(a, b)| (a - b).powi(2)).sum();
        (d / y.iter().map(|v| v * v).sum::<f64>()).sqrt()
    }

    #[test]
    fn solves_unstructured_elasticity() {
        let u = unstructured_elasticity(14, 0.3, 0.2, 2);
        let h = build(&u, &small_coarse());
        assert!(h.levels() >= 3, "{h:?}");
        assert!(h.operator_complexity() < 1.6, "{h:?}");
        let (s, x) = solve(&u.k, &h, &u.f, 1e-10);
        assert!(
            s.converged && s.iterations <= 25,
            "{} iterations",
            s.iterations
        );
        let e = rel_diff(&x, &cholesky(&u.k, &u.f));
        assert!(e < 1e-8, "{e}");
        // Clamped DOFs stay exactly 0.
        for (c, d) in u.coords.iter().zip(x.chunks_exact(3)) {
            assert!(c[0] > 0.0 || d.iter().all(|&v| v == 0.0));
        }
    }

    #[test]
    fn solves_a_thin_walled_tet_mesh() {
        let u = tet4_bracket(6, 0.3, 0.1, 2);
        let h = build(&u, &small_coarse());
        let (s, x) = solve(&u.k, &h, &u.f, 1e-9);
        assert!(
            s.converged && s.iterations <= 45,
            "{} iterations",
            s.iterations
        );
        let e = rel_diff(&x, &cholesky(&u.k, &u.f));
        assert!(e < 1e-6, "{e}");
    }

    #[test]
    fn scalar_problem_with_the_constant_space() {
        let (a, b) = q1_poisson(20, None);
        let h =
            AmgHierarchy::build(&a, 1, NearNullSpace::Constant, &small_coarse(), &job()).unwrap();
        assert!(h.levels() >= 2, "{h:?}");
        let (s, x) = solve(&a, &h, &b, 1e-10);
        assert!(
            s.converged && s.iterations <= 20,
            "{} iterations",
            s.iterations
        );
        assert!(rel_diff(&x, &cholesky(&a, &b)) < 1e-8);
    }

    /// Every level represents the rigid-body modes: `P·B_c = B` for the tentative prolongator,
    /// so with plain aggregation the coarse matrix of a free body maps the coarse modes to 0.
    /// With smoothing, `A·B = 0` keeps that.
    #[test]
    fn coarse_levels_keep_the_rigid_body_modes() {
        let (a, _, _) = q1_elasticity(8, Support::Free, 0.3);
        let coords: Vec<[f64; 3]> = crate::testprob::grid_coords(8, 1);
        for damping in [0.0, 4.0 / 3.0] {
            let opts = AmgOpts {
                prolongator_damping: damping,
                strength: 0.0,
                ..AmgOpts::default()
            };
            let (b, k) = setup::near_null(&a, 3, NearNullSpace::RigidBody(&coords)).unwrap();
            let m = bsr::Bsr::from_sym(&a, 3).unwrap();
            let (step, next, bc) = setup::coarsen(&m, &b, k, 0, &opts, &job())
                .unwrap()
                .unwrap();
            let scale = next.diagonal().into_iter().fold(0.0f64, f64::max);
            for c in 0..k {
                let x: Vec<f64> = bc.iter().skip(c).step_by(k).copied().collect();
                let mut fine = vec![0.0; a.n()];
                step.p.spmv(&x, &mut fine);
                for (i, v) in fine.iter().enumerate() {
                    assert!((v - b[i * k + c]).abs() < 1e-10, "mode {c}, row {i}");
                }
                let mut y = vec![0.0; x.len()];
                next.spmv(&x, &mut y);
                let max = y.iter().fold(0.0f64, |m, v| m.max(v.abs()));
                assert!(max < 1e-10 * scale, "mode {c}: {max}");
            }
        }
    }

    /// Rigid-body modes given as vectors in rotated node frames work like positions do in the
    /// global frame (S13 pins and frictionless supports rotate node frames).
    #[test]
    fn vectors_in_rotated_node_frames() {
        let u = unstructured_elasticity(10, 0.3, 0.2, 4);
        let opts = small_coarse();
        let (reference, _) = solve(&u.k, &build(&u, &opts), &u.f, 1e-8);
        // Q_p: rotation about z by a random angle; A' = Qᵀ A Q, B' = Qᵀ B.
        let mut state = 9;
        let q: Vec<[f64; 2]> = (0..u.coords.len())
            .map(|_| {
                let t = std::f64::consts::TAU * uniform01(&mut state);
                [t.cos(), t.sin()]
            })
            .collect();
        // Column c of Q_p as (global component, value) pairs.
        let col = |p: usize, c: usize| {
            let [cs, sn] = q[p];
            match c {
                0 => [(0, cs), (1, sn)],
                1 => [(0, -sn), (1, cs)],
                _ => [(2, 1.0), (2, 0.0)],
            }
        };
        let mut t = TripletBuilder::new(u.k.n());
        let blocks = bsr::Bsr::from_sym(&u.k, 3).unwrap();
        for p in 0..blocks.nrows {
            let (cols, vals) = blocks.row(p);
            for (&r, v) in cols.iter().zip(vals.chunks_exact(9)) {
                let r = r as usize;
                for c in 0..3 {
                    for d in 0..3 {
                        if 3 * p + c <= 3 * r + d {
                            let mut s = 0.0;
                            for (i, x) in col(p, c) {
                                for (j, y) in col(r, d) {
                                    s += x * v[3 * i + j] * y;
                                }
                            }
                            t.push(3 * p + c, 3 * r + d, s);
                        }
                    }
                }
            }
        }
        // The clamped diagonal blocks are no longer diagonal after the rotation; that is fine
        // (the near-null space there is masked by the caller below).
        let a = t.build().unwrap();
        let (b, k) = setup::near_null(&u.k, 3, NearNullSpace::RigidBody(&u.coords)).unwrap();
        let mut br = vec![0.0; b.len()];
        let mut f = vec![0.0; u.f.len()];
        for p in 0..q.len() {
            for c in 0..3 {
                for (i, x) in col(p, c) {
                    f[3 * p + c] += x * u.f[3 * p + i];
                    if u.coords[p][0] > 0.0 {
                        for m in 0..k {
                            br[(3 * p + c) * k + m] += x * b[(3 * p + i) * k + m];
                        }
                    }
                }
            }
        }
        let space = NearNullSpace::Vectors {
            values: &br,
            count: k,
        };
        let h = AmgHierarchy::build(&a, 3, space, &opts, &job()).unwrap();
        let (s, _) = solve(&a, &h, &f, 1e-8);
        assert!(
            s.converged && s.iterations <= reference.iterations + 3,
            "{} vs {}",
            s.iterations,
            reference.iterations
        );
    }

    #[test]
    fn independent_of_the_thread_count() {
        let u = unstructured_elasticity(12, 0.3, 0.2, 7);
        let run = |threads| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .unwrap()
                .install(|| {
                    let h = build(&u, &small_coarse());
                    let vals: Vec<u64> = h
                        .steps
                        .iter()
                        .flat_map(|s| s.a.vals().iter().map(|v| v.to_bits()))
                        .collect();
                    (h.level_dofs(), vals)
                })
        };
        assert!(run(1) == run(5));
    }

    /// Supports per axis, two separate bodies (one of two nodes, whose rotations are linearly
    /// dependent) and a decoupled node in one matrix.
    #[test]
    fn partial_supports_and_degenerate_parts() {
        let (k, _, _) = q1_elasticity(7, Support::Free, 0.3);
        let m = 7;
        // 3-2-1 supports on the x = 0, y = 0, z = 0 symmetry planes.
        let fixed = |r: usize| {
            let p = r / 3;
            [p % m, (p / m) % m, p / (m * m)][r % 3] == 0
        };
        let n = k.n() + 9;
        let mut t = TripletBuilder::new(n);
        for i in 0..k.n() {
            for e in k.row_ptr()[i]..k.row_ptr()[i + 1] {
                let j = k.cols()[e] as usize;
                if i == j || !(fixed(i) || fixed(j)) {
                    t.push(i, j, k.vals()[e]);
                }
            }
        }
        for c in 0..3 {
            let (i, j) = (k.n() + c, k.n() + 3 + c);
            t.push(i, i, 1.1);
            t.push(j, j, 1.1);
            t.push(i, j, -1.0);
            t.push(k.n() + 6 + c, k.n() + 6 + c, 2.0);
        }
        let a = t.build().unwrap();
        let mut coords = crate::testprob::grid_coords(7, 1);
        coords.extend([[3.0, 0.0, 0.0], [3.0, 0.1, 0.0], [5.0, 5.0, 5.0]]);
        let h = AmgHierarchy::build(
            &a,
            3,
            NearNullSpace::RigidBody(&coords),
            &small_coarse(),
            &job(),
        )
        .unwrap();
        assert!(h.levels() >= 2, "{h:?}");
        let b: Vec<f64> = (0..n)
            .map(|i| {
                if i < k.n() && fixed(i) {
                    0.0
                } else {
                    (i as f64).sin()
                }
            })
            .collect();
        let (s, x) = solve(&a, &h, &b, 1e-10);
        assert!(
            s.converged && s.iterations <= 30,
            "{} iterations",
            s.iterations
        );
        assert!(rel_diff(&x, &cholesky(&a, &b)) < 1e-8);
    }

    #[test]
    fn small_and_diagonal_matrices() {
        // Small enough for the direct solve.
        let (a, b) = q1_poisson(6, None);
        let h = AmgHierarchy::build(&a, 1, NearNullSpace::Constant, &AmgOpts::default(), &job())
            .unwrap();
        assert_eq!(h.level_dofs(), vec![216]);
        let mut x = vec![0.0; a.n()];
        h.cpu_cycle(&a, &job()).unwrap().apply(&b, &mut x);
        assert!(rel_diff(&x, &cholesky(&a, &b)) < 1e-12);
        // Nothing to aggregate: one level, whatever the size.
        let mut t = TripletBuilder::new(500);
        for i in 0..500 {
            t.push(i, i, 1.0 + i as f64);
        }
        let d = t.build().unwrap();
        let h =
            AmgHierarchy::build(&d, 1, NearNullSpace::Constant, &small_coarse(), &job()).unwrap();
        assert_eq!(h.levels(), 1);
    }

    #[test]
    fn cancel_stops_the_setup() {
        let u = unstructured_elasticity(10, 0.3, 0.2, 1);
        let token = amg_jobs::CancelToken::new();
        token.cancel();
        let ctx = JobCtx::with_token(token);
        let space = NearNullSpace::RigidBody(&u.coords);
        let e = AmgHierarchy::build(&u.k, 3, space, &small_coarse(), &ctx).unwrap_err();
        assert!(matches!(e, ComputeError::Cancelled(_)), "{e}");
    }

    #[test]
    fn errors() {
        let (a, _, _) = q1_elasticity(6, Support::Clamped, 0.3);
        let coords = crate::testprob::grid_coords(6, 1);
        let modes = NearNullSpace::RigidBody(&coords);
        let d = AmgOpts::default();
        for opts in [
            AmgOpts {
                max_coarse_dofs: 0,
                ..d
            },
            AmgOpts {
                strength: -0.1,
                ..d
            },
            AmgOpts {
                strength: f64::NAN,
                ..d
            },
            AmgOpts {
                prolongator_damping: 2.5,
                ..d
            },
            AmgOpts { pre_smooth: 0, ..d },
            AmgOpts {
                smoother: ChebyshevOpts {
                    ratio: 1.0,
                    ..d.smoother
                },
                ..d
            },
        ] {
            let e = AmgHierarchy::build(&a, 3, modes, &opts, &job()).unwrap_err();
            assert!(matches!(e, ComputeError::Config(_)), "{opts:?}: {e}");
        }
        let short = NearNullSpace::RigidBody(&coords[1..]);
        let vectors = NearNullSpace::Vectors {
            values: &[1.0; 5],
            count: 1,
        };
        for (bs, space) in [(3, short), (3, vectors), (1, modes), (5, modes), (0, modes)] {
            let e = AmgHierarchy::build(&a, bs, space, &d, &job()).unwrap_err();
            assert!(matches!(e, ComputeError::Shape(_)), "{bs} {space:?}: {e}");
        }
        let mut t = TripletBuilder::new(2);
        t.push(0, 0, 1.0);
        t.push(0, 1, 0.5);
        let e = AmgHierarchy::build(&t.build().unwrap(), 1, NearNullSpace::Constant, &d, &job())
            .unwrap_err();
        assert!(matches!(e, ComputeError::InvalidMatrix(_)), "{e}");
        let h = AmgHierarchy::build(&a, 3, modes, &d, &job()).unwrap();
        let (other, _) = q1_poisson(5, None);
        assert!(matches!(
            h.cpu_cycle(&other, &job()).unwrap_err(),
            ComputeError::Shape(_)
        ));
    }
}
