//! Voxel finite elements (note §5).
//!
//! GEN-01 added the serialized [`FeSettings`], [`SolveInfo`] and [`estimate_bytes`] (note
//! §5.6), which the study precheck compares with the memory budget. GEN-14 adds the CPU f64
//! reference: the H8 element ([`h8_stiffness`]), [`VoxelMaterial`], and [`VoxelFe`] with
//! [`Backend::Cpu`] — a matrix-free node-wise operator `P K P + d (I − P)` with per-node
//! constraint projectors (note §5.4), preconditioned by a geometric-multigrid V-cycle
//! (re-discretised coarse levels, trilinear transfers, Chebyshev–Jacobi, CMP-03 Cholesky on the
//! coarsest level) inside CMP-08's `pcg_cpu`. GEN-03 adds [`Backend::Gpu`] behind the same
//! API: the same operator as a WGSL matrix-free kernel (generic over the device precision),
//! CMP-05's `Gmg` V-cycle and CMP-08's `pcg_gpu`, sharing the host model (levels, constraints,
//! loads, result queries) with the reference.
//!
//! Units: mm, N, MPa, t; displacements mm, compliance mJ (N·mm).

mod cpu;
pub(crate) mod gpu;
mod h8;
mod model;

use std::sync::Arc;

use amg_compute::precision::{Precision, PrecisionPolicy};
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;
use serde::{Deserialize, Serialize};

use crate::TopoptError;
use crate::bc::VoxelCase;
use crate::grid::{DesignGrid, GridFrame};

pub use h8::h8_stiffness;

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

/// DOF-vector equivalents of the GPU solver at its peak (measured by GEN-03, note §5.6): on
/// the fine level the displacement, the load, the multigrid's fixed mask, residual and the
/// smoother's inverse diagonal and two work vectors (7), PCG's p, q, r, z during a solve (4),
/// the coarse levels' copies (about 1/7 more) and the per-cell moduli and per-node projector
/// indices: 12.8 at 8 M voxels in f32, rounded up.
const SOLVER_VECTORS: u64 = 13;
/// Per-element buffers: densities (x, x̃, x̄), sensitivities, filter scratch, constraint
/// gradients, cell states, variable map; 4 bytes each.
const ELEM_BUFFERS: u64 = 10;

/// Estimated bytes of the voxel model on its backend (note §5.6): solver vectors in
/// `real_bytes` precision (4 for f32, 8 for f64), one warm-start displacement per extra load
/// case, and the per-element optimisation buffers. ≈ 200 MB at 1 M f32 voxels (160 MB of
/// them the solver), ≈ 1.6 GB at 8 M (1.27 GB the solver; GEN-03 measured 1.25 GB). Saturates
/// instead of overflowing.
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

/// The SIMP penalty [`VoxelFe::new`] applies to the grid's initial densities (until the first
/// [`VoxelFe::set_densities`]).
pub const DEFAULT_PENAL: f64 = 3.0;

/// Isotropic linear-elastic material of the voxel model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct VoxelMaterial {
    /// Young's modulus of solid material, MPa.
    pub e: f64,
    /// Poisson's ratio.
    pub nu: f64,
    /// Density, t/mm³ (gravity loads, mass).
    pub density: f64,
    /// Yield strength, MPa (stress-constrained studies).
    pub yield_strength: Option<f64>,
}

impl VoxelMaterial {
    /// Checks `e > 0`, `−1 < ν < ½`, `density ≥ 0` and a positive yield strength, all finite.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] naming the offending value.
    pub fn validate(&self) -> Result<(), TopoptError> {
        let bad = |what: &str, v: f64| Err(TopoptError::Invalid(format!("material {what} {v}")));
        if !(self.e.is_finite() && self.e > 0.0) {
            return bad("Young's modulus", self.e);
        }
        if !(self.nu.is_finite() && self.nu > -1.0 && self.nu < 0.5) {
            return bad("Poisson's ratio", self.nu);
        }
        if !(self.density.is_finite() && self.density >= 0.0) {
            return bad("density", self.density);
        }
        if let Some(y) = self.yield_strength
            && !(y.is_finite() && y > 0.0)
        {
            return bad("yield strength", y);
        }
        Ok(())
    }
}

/// Where the voxel model runs.
#[derive(Clone)]
pub enum Backend {
    /// The f64 CPU reference (rayon), always available.
    Cpu,
    /// A wgpu device (GEN-03): f64 kernels where the device has `SHADER_F64`, else f32 with
    /// f64 refinement for tight tolerances; the precision policy comes from
    /// `AMG_COMPUTE_PRECISION` ([`VoxelFe::new`]) or the caller
    /// ([`VoxelFe::with_precision`]).
    Gpu(Arc<Gpu>),
}

impl std::fmt::Debug for Backend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Backend::Cpu => f.write_str("Cpu"),
            Backend::Gpu(_) => f.write_str("Gpu"),
        }
    }
}

/// Linear elastic voxel model of a [`DesignGrid`] with SIMP moduli
/// `E_e = E (e_min_ratio + x̄_e^p (1 − e_min_ratio))` on `Design` and `Preserve` cells (`Void`
/// and `Obstacle` cells carry no stiffness), one or more load cases, and the solution per case
/// kept on the backend between calls (warm starts).
///
/// Nodes whose adjacent cells are all `Void`/`Obstacle` are inactive (displacement 0, note
/// §5.2). Constraints are per-node projectors (note §5.4); loads are projected too, so a load
/// component along a constrained direction is taken by the support. Cases with the same
/// constraints share one multigrid hierarchy.
pub struct VoxelFe {
    frame: GridFrame,
    engine: Engine,
}

enum Engine {
    Cpu(Box<cpu::CpuFe>),
    Gpu(Box<gpu::GpuFe>),
}

impl std::fmt::Debug for VoxelFe {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("VoxelFe")
            .field("frame", &self.frame)
            .field("levels", &self.level_cells())
            .finish_non_exhaustive()
    }
}

/// `f64` to `f32` output.
fn to_f32(src: &[f64], out: &mut [f32]) {
    for (o, v) in out.iter_mut().zip(src) {
        *o = *v as f32;
    }
}

impl VoxelFe {
    /// Builds the model: levels (halving until a level has at most `s.coarse_dofs` DOFs, an
    /// axis has fewer than 3 nodes, or [`MAX_MG_LEVELS`](crate::grid::MAX_MG_LEVELS) are
    /// reached), one multigrid hierarchy per distinct constraint set, the coarse
    /// factorisations, and the SIMP moduli of `g.initial` with [`DEFAULT_PENAL`]. Reports
    /// progress through `ctx` (seconds at 1 M voxels: run it in a job).
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for an inconsistent grid, a bad material or setting, no case,
    /// or a constraint or load on a node outside the grid, a non-finite load, or a load on an
    /// inactive node; [`TopoptError::Unconstrained`] for a case without an effective
    /// constraint; [`TopoptError::EmptySpace`] without design or preserve cells;
    /// [`TopoptError::NoConvergence`] when the coarse level is singular (rigid-body motion
    /// left); [`TopoptError::Gpu`] when the device fails, is lost, or the precision policy
    /// cannot be met (an invalid `AMG_COMPUTE_PRECISION`, or `f64` without `SHADER_F64`);
    /// [`TopoptError::OutOfMemory`] when a vector exceeds the device's binding limit;
    /// `Cancelled`.
    pub fn new(
        g: &DesignGrid,
        m: VoxelMaterial,
        cases: &[VoxelCase],
        backend: Backend,
        s: &FeSettings,
        ctx: &JobCtx,
    ) -> Result<VoxelFe, TopoptError> {
        let policy = match backend {
            Backend::Cpu => PrecisionPolicy::Auto,
            Backend::Gpu(_) => {
                PrecisionPolicy::from_env().map_err(|e| TopoptError::Gpu(e.to_string()))?
            }
        };
        Self::with_precision(g, m, cases, backend, policy, s, ctx)
    }

    /// [`VoxelFe::new`] with an explicit precision policy for [`Backend::Gpu`] instead of
    /// `AMG_COMPUTE_PRECISION` (ignored by [`Backend::Cpu`], which is always f64). GEN-03
    /// addition: tests run both precision paths in one process.
    ///
    /// # Errors
    /// As [`VoxelFe::new`].
    pub fn with_precision(
        g: &DesignGrid,
        m: VoxelMaterial,
        cases: &[VoxelCase],
        backend: Backend,
        policy: PrecisionPolicy,
        s: &FeSettings,
        ctx: &JobCtx,
    ) -> Result<VoxelFe, TopoptError> {
        m.validate()?;
        validate_settings(s)?;
        let f = &g.frame;
        if f.dims.contains(&0) || f.h.iter().any(|h| !(h.is_finite() && *h > 0.0)) {
            return Err(TopoptError::Invalid(format!(
                "grid of {:?} cells of size {:?}",
                f.dims, f.h
            )));
        }
        if f.node_count_u64().saturating_mul(3) > u64::from(u32::MAX) {
            return Err(TopoptError::Invalid(format!(
                "grid of {:?} cells exceeds the u32 DOF index range",
                f.dims
            )));
        }
        let elems = f.elem_count();
        if g.cells.len() != elems || g.initial.len() != elems {
            return Err(TopoptError::Invalid(format!(
                "{} cell states and {} initial densities for {elems} elements",
                g.cells.len(),
                g.initial.len()
            )));
        }
        if let Some(bad) = g.initial.iter().find(|v| !(0.0..=1.0).contains(*v)) {
            return Err(TopoptError::Invalid(format!(
                "initial density {bad} outside [0, 1]"
            )));
        }
        if cases.is_empty() {
            return Err(TopoptError::Invalid("no load case".to_owned()));
        }
        let engine = match backend {
            Backend::Cpu => Engine::Cpu(Box::new(cpu::CpuFe::new(
                g,
                m,
                cases,
                s,
                DEFAULT_PENAL,
                ctx,
            )?)),
            Backend::Gpu(gpu) => Engine::Gpu(Box::new(gpu::GpuFe::new(
                g,
                m,
                cases,
                s,
                DEFAULT_PENAL,
                gpu,
                policy,
                ctx,
            )?)),
        };
        Ok(VoxelFe {
            frame: f.clone(),
            engine,
        })
    }

    /// Estimated bytes of the model; delegates to [`estimate_bytes`] in f64 (the CPU
    /// reference's precision).
    pub fn estimate_bytes(g: &GridFrame, cases: usize, _s: &FeSettings) -> u64 {
        estimate_bytes(g, cases, 8)
    }

    /// The element grid.
    pub fn frame(&self) -> &GridFrame {
        &self.frame
    }

    /// Sets the physical densities `x̄` per element (fixed cells included) and the SIMP
    /// penalty; re-averages the coarse levels, re-estimates the smoothers, refactors the
    /// coarsest level and recomputes gravity loads.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for a wrong length, a density outside `[0, 1]` or a penalty
    /// below 1; [`TopoptError::NoConvergence`] when a coarse level becomes singular.
    pub fn set_densities(&mut self, xbar: &[f32], penal: f64) -> Result<(), TopoptError> {
        match &mut self.engine {
            Engine::Cpu(c) => c.set_densities(xbar, penal),
            Engine::Gpu(g) => g.set_densities(xbar, penal),
        }
    }

    /// Solves case `c` to relative residual `tol`, warm-started from its last solution.
    ///
    /// # Errors
    /// [`TopoptError::NoConvergence`] when PCG reaches `max_iter` or breaks down (the iterate
    /// is kept as the next warm start); `Invalid` for a bad case index or tolerance;
    /// `Cancelled`.
    pub fn solve(&mut self, c: usize, tol: f64, ctx: &JobCtx) -> Result<SolveInfo, TopoptError> {
        match &mut self.engine {
            Engine::Cpu(m) => m.solve(c, tol, ctx),
            Engine::Gpu(m) => m.solve(c, tol, ctx),
        }
    }

    /// Solves `K λ = rhs` for an adjoint (stress, displacement) with case `c`'s operator
    /// (its constraints; `rhs` is projected). `rhs` has 3 entries per node; warm-started from
    /// the case's previous adjoint.
    ///
    /// # Errors
    /// As [`VoxelFe::solve`]; `Invalid` for a wrong length.
    pub fn solve_adjoint(
        &mut self,
        c: usize,
        rhs: &[f32],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<Vec<f32>, TopoptError> {
        let rhs: Vec<f64> = rhs.iter().map(|&v| f64::from(v)).collect();
        let x = self.solve_adjoint_f64(c, &rhs, tol, ctx)?;
        Ok(x.iter().map(|&v| v as f32).collect())
    }

    /// [`VoxelFe::solve_adjoint`] in f64 (GEN-14 addition: sensitivity checks need f64).
    ///
    /// # Errors
    /// As [`VoxelFe::solve_adjoint`].
    pub fn solve_adjoint_f64(
        &mut self,
        c: usize,
        rhs: &[f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<Vec<f64>, TopoptError> {
        match &mut self.engine {
            Engine::Cpu(m) => m.solve_adjoint(c, rhs, tol, ctx),
            Engine::Gpu(m) => m.solve_adjoint(c, rhs, tol, ctx),
        }
    }

    /// Element strain energy `uₑᵀ Ke uₑ` with the unit-modulus `Ke` for case `c` (multiply by
    /// `E_e` for the energy, by `−p x̄^{p−1}(E − E_min)` for the compliance sensitivity).
    ///
    /// # Errors
    /// `Invalid` for a bad case index or output length.
    pub fn element_energy(&self, c: usize, out: &mut [f32]) -> Result<(), TopoptError> {
        let mut v = vec![0.0; out.len()];
        self.element_energy_f64(c, &mut v)?;
        to_f32(&v, out);
        Ok(())
    }

    /// [`VoxelFe::element_energy`] in f64 (GEN-14 addition).
    ///
    /// # Errors
    /// As [`VoxelFe::element_energy`].
    pub fn element_energy_f64(&self, c: usize, out: &mut [f64]) -> Result<(), TopoptError> {
        match &self.engine {
            Engine::Cpu(m) => m.model.element_energy(c, out),
            Engine::Gpu(m) => m.model.element_energy(c, out),
        }
    }

    /// Compliance `fᵀu` of case `c`, mJ (0 before the first solve, NaN for a bad index).
    pub fn compliance(&self, c: usize) -> f64 {
        match &self.engine {
            Engine::Cpu(m) => m.model.compliance(c),
            Engine::Gpu(m) => m.model.compliance(c),
        }
    }

    /// Centroid von Mises stress per element, MPa, with the solid modulus (unit relaxation;
    /// the caller applies `x̄^q`).
    ///
    /// # Errors
    /// As [`VoxelFe::element_energy`].
    pub fn element_von_mises(&self, c: usize, out: &mut [f32]) -> Result<(), TopoptError> {
        let mut v = vec![0.0; out.len()];
        match &self.engine {
            Engine::Cpu(m) => m.model.element_von_mises(c, &mut v)?,
            Engine::Gpu(m) => m.model.element_von_mises(c, &mut v)?,
        }
        to_f32(&v, out);
        Ok(())
    }

    /// Centroid stress per element, MPa, Voigt `(xx, yy, zz, xy, yz, zx)`, with the solid
    /// modulus (GEN-14 addition; GEN-16's stress sensitivities need the tensor).
    ///
    /// # Errors
    /// As [`VoxelFe::element_energy`].
    pub fn element_stress(&self, c: usize, out: &mut [[f64; 6]]) -> Result<(), TopoptError> {
        match &self.engine {
            Engine::Cpu(m) => m.model.element_stress(c, out),
            Engine::Gpu(m) => m.model.element_stress(c, out),
        }
    }

    /// Nodal displacements of case `c`, mm, per grid node.
    ///
    /// # Errors
    /// `Invalid` for a bad case index.
    pub fn displacement(&self, c: usize) -> Result<Vec<[f32; 3]>, TopoptError> {
        let u = self.displacement_f64(c)?;
        Ok(u.chunks_exact(3)
            .map(|v| [v[0] as f32, v[1] as f32, v[2] as f32])
            .collect())
    }

    /// [`VoxelFe::displacement`] in f64, 3 entries per node (GEN-14 addition: the reference
    /// GEN-03 compares against).
    ///
    /// # Errors
    /// As [`VoxelFe::displacement`].
    pub fn displacement_f64(&self, c: usize) -> Result<Vec<f64>, TopoptError> {
        match &self.engine {
            Engine::Cpu(m) => m.model.displacement(c),
            Engine::Gpu(m) => m.model.displacement(c),
        }
    }

    /// Cells per axis of every multigrid level, fine first (the last is factored).
    pub fn level_cells(&self) -> Vec<[u32; 3]> {
        match &self.engine {
            Engine::Cpu(m) => m.model.level_cells(),
            Engine::Gpu(m) => m.model.level_cells(),
        }
    }

    /// Rows of the coarse factorisation used by case `c` (`None` for a bad index).
    pub fn coarse_dofs(&self, c: usize) -> Option<usize> {
        match &self.engine {
            Engine::Cpu(m) => m.coarse_dofs(c),
            Engine::Gpu(m) => m.coarse_dofs(c),
        }
    }

    /// The precision the solver runs in: F64 on the CPU, the resolved device precision on
    /// the GPU (GEN-03 addition).
    pub fn precision(&self) -> Precision {
        match &self.engine {
            Engine::Cpu(_) => Precision::F64,
            Engine::Gpu(m) => m.precision(),
        }
    }

    /// Number of multigrid hierarchies (distinct constraint sets among the cases).
    pub fn hierarchies(&self) -> usize {
        match &self.engine {
            Engine::Cpu(m) => m.model.hierarchies(),
            Engine::Gpu(m) => m.model.hierarchies(),
        }
    }
}

fn validate_settings(s: &FeSettings) -> Result<(), TopoptError> {
    let ok = s.rel_tol.is_finite()
        && s.rel_tol > 0.0
        && s.final_tol.is_finite()
        && s.final_tol > 0.0
        && s.max_iter > 0
        && s.e_min_ratio.is_finite()
        && s.e_min_ratio > 0.0
        && s.e_min_ratio <= 1.0
        && s.coarse_dofs > 0;
    if ok {
        Ok(())
    } else {
        Err(TopoptError::Invalid(format!("solver settings {s:?}")))
    }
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
        assert!((180..=230).contains(&mb(one)), "{} MB", mb(one));
        let eight = estimate_bytes(&frame(8_000_000), 1, 4);
        assert!((1450..=1700).contains(&mb(eight)), "{} MB", mb(eight));
        // The solver's share against GEN-03's measurement (1 255 MB allocated, 401 × 201 × 101
        // nodes, f32), scaled to this grid: within 5 %, never below.
        let solver =
            |f: &GridFrame| estimate_bytes(f, 1, 4) - f.elem_count_u64() * 4 * ELEM_BUFFERS;
        let measured = 1_255_538_688.0 * frame(8_000_000).node_count_u64() as f64 / 8_140_701.0;
        let ratio = solver(&frame(8_000_000)) as f64 / measured;
        assert!((1.0..=1.05).contains(&ratio), "{ratio}");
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
