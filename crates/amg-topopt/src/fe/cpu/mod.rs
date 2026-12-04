//! The CPU f64 reference backend of [`VoxelFe`](super::VoxelFe) (GEN-14, note §5).
//!
//! Levels are shared by all load cases; each distinct constraint set gets its own multigrid
//! [`Hierarchy`](mg::Hierarchy) (constraints, smoothers, coarse factorisation). Solves run
//! CMP-08's [`pcg_cpu`] with one V-cycle as the preconditioner. Everything is deterministic:
//! node-wise gathers, fixed-chunk dot products and a sequential coarse factorisation, so the
//! results are bit-identical for any rayon thread count.

mod level;
mod mg;

use std::collections::BTreeMap;
use std::time::Instant;

use amg_compute::ComputeError;
use amg_compute::iter::{PcgOpts, pcg_cpu};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use self::level::{Cons, Level};
use self::mg::{Hierarchy, LevelOp, Vcycle};
use super::h8::{elasticity, strain_displacement, von_mises};
use super::{FeSettings, SolveInfo, VoxelMaterial};
use crate::TopoptError;
use crate::bc::VoxelCase;
use crate::grid::{Cell, DesignGrid, GridFrame, MAX_MG_LEVELS};

/// Entries per task of the dot products (sums of fixed chunks in order: thread-count
/// independent, like amg-compute's CPU PCG).
const CHUNK: usize = 4096;

/// `a·b`, bit-identical for any thread count.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    let partials: Vec<f64> = a
        .par_chunks(CHUNK)
        .zip(b.par_chunks(CHUNK))
        .map(|(x, y)| x.iter().zip(y).map(|(p, q)| p * q).sum::<f64>())
        .collect();
    partials.iter().sum()
}

/// Maps an amg-compute error.
pub(crate) fn compute_err(e: ComputeError) -> TopoptError {
    match e {
        ComputeError::Cancelled(_) => TopoptError::Cancelled,
        e => TopoptError::NoConvergence(e.to_string()),
    }
}

/// One load case's state.
struct CaseState {
    name: String,
    /// Index into `CpuFe::groups`.
    group: usize,
    loads: Vec<(u32, [f64; 3])>,
    gravity: Option<[f64; 3]>,
    /// Projected load vector `P f` for the current densities.
    load: Vec<f64>,
    /// Displacements (warm start of the next solve).
    u: Vec<f64>,
    /// Last adjoint solution (warm start of the next adjoint solve); empty until used.
    adjoint: Vec<f64>,
}

/// The CPU voxel model.
pub(crate) struct CpuFe {
    frame: GridFrame,
    material: VoxelMaterial,
    settings: FeSettings,
    levels: Vec<Level>,
    groups: Vec<Hierarchy>,
    cases: Vec<CaseState>,
    xbar: Vec<f64>,
    /// Centroid strain–displacement matrix of a fine cell.
    b0: [[f64; 24]; 6],
}

/// SIMP modulus of density `x`.
fn simp(e0: f64, e_min_ratio: f64, x: f64, penal: f64) -> f64 {
    e0 * (e_min_ratio + x.powf(penal) * (1.0 - e_min_ratio))
}

impl CpuFe {
    pub fn new(
        g: &DesignGrid,
        m: VoxelMaterial,
        cases: &[VoxelCase],
        s: &FeSettings,
        penal: f64,
        ctx: &JobCtx,
    ) -> Result<CpuFe, TopoptError> {
        let frame = g.frame.clone();
        let cells = frame.dims.map(|d| d as usize);
        let active: Vec<bool> = g
            .cells
            .iter()
            .map(|c| matches!(c, Cell::Design | Cell::Preserve))
            .collect();
        ctx.progress_msg(0.0, "voxel model: levels");
        let mut levels = vec![Level::fine(cells, frame.h, m.nu, active)];
        if !levels[0].active_node.iter().any(|&a| a) {
            return Err(TopoptError::EmptySpace(
                "no design or preserve cell to carry load".to_owned(),
            ));
        }
        loop {
            let last = &levels[levels.len() - 1];
            if last.dofs() as u64 <= u64::from(s.coarse_dofs)
                || last.nodes.iter().any(|&n| n < 3)
                || levels.len() as u32 >= MAX_MG_LEVELS
            {
                break;
            }
            ctx.checkpoint()?;
            let next = last.coarsen(m.nu);
            levels.push(next);
        }
        // Cases → per-node constrained subspaces; equal sets share a hierarchy.
        let node_count = frame.node_count();
        let mut sets: Vec<BTreeMap<u32, Vec<[f64; 9]>>> = Vec::new();
        let mut states = Vec::with_capacity(cases.len());
        for case in cases {
            let mut set: BTreeMap<u32, Vec<[f64; 9]>> = BTreeMap::new();
            let mut effective = false;
            for &(n, c) in &case.constraints {
                if n as usize >= node_count {
                    return Err(TopoptError::Invalid(format!(
                        "load case `{}`: constraint on node {n}, the grid has {node_count}",
                        case.name
                    )));
                }
                let cm = c.constrained()?;
                effective |= levels[0].active_node[n as usize] && cm.iter().any(|&v| v != 0.0);
                set.entry(n).or_default().push(cm);
            }
            if !effective {
                return Err(TopoptError::Unconstrained(case.name.clone()));
            }
            for &(n, f) in &case.loads {
                if n as usize >= node_count {
                    return Err(TopoptError::Invalid(format!(
                        "load case `{}`: load on node {n}, the grid has {node_count}",
                        case.name
                    )));
                }
                if f.iter().any(|v| !v.is_finite()) {
                    return Err(TopoptError::Invalid(format!(
                        "load case `{}`: load {f:?} is not finite",
                        case.name
                    )));
                }
                if !levels[0].active_node[n as usize] && f.iter().any(|&v| v != 0.0) {
                    return Err(TopoptError::Invalid(format!(
                        "load case `{}`: load on node {n}, which has no design or preserve cell",
                        case.name
                    )));
                }
            }
            let gravity = case.gravity.map(|v| [v.x, v.y, v.z]);
            if gravity.is_some_and(|v| v.iter().any(|x| !x.is_finite())) {
                return Err(TopoptError::Invalid(format!(
                    "load case `{}`: gravity is not finite",
                    case.name
                )));
            }
            let group = match sets.iter().position(|s| *s == set) {
                Some(i) => i,
                None => {
                    sets.push(set);
                    sets.len() - 1
                }
            };
            states.push(CaseState {
                name: case.name.clone(),
                group,
                loads: case.loads.clone(),
                gravity,
                load: Vec::new(),
                u: vec![0.0; 3 * node_count],
                adjoint: Vec::new(),
            });
        }
        let mut fe = CpuFe {
            frame,
            material: m,
            settings: s.clone(),
            levels,
            groups: Vec::new(),
            cases: states,
            xbar: Vec::new(),
            b0: strain_displacement(g.frame.h, [0.0; 3]),
        };
        let xbar: Vec<f64> = g.initial.iter().map(|&v| f64::from(v)).collect();
        fe.set_moduli(&xbar, penal);
        let groups = sets.len();
        for (i, set) in sets.iter().enumerate() {
            ctx.progress_msg(
                0.2 + 0.8 * i as f32 / groups as f32,
                "voxel model: multigrid hierarchy",
            );
            let cons = Cons::fine(&fe.levels[0], set);
            fe.groups.push(Hierarchy::new(&fe.levels, cons, ctx)?);
        }
        fe.xbar = xbar;
        fe.refresh_loads();
        ctx.progress_msg(1.0, "voxel model ready");
        Ok(fe)
    }

    /// Fine moduli from `xbar` (SIMP on design and preserve cells; `Void` and `Obstacle` cells
    /// carry no stiffness, so the inactive region does not anchor the model through `E_min`
    /// springs), coarse ones re-averaged.
    fn set_moduli(&mut self, xbar: &[f64], penal: f64) {
        let (e0, r) = (self.material.e, self.settings.e_min_ratio);
        let active = &self.levels[0].active_cell;
        let moduli: Vec<f64> = xbar
            .par_iter()
            .zip(active)
            .map(|(&x, &a)| if a { simp(e0, r, x, penal) } else { 0.0 })
            .collect();
        self.levels[0].set_moduli(moduli);
        for l in 1..self.levels.len() {
            let (fine, coarse) = self.levels.split_at_mut(l);
            coarse[0].average_from(&fine[l - 1]);
        }
    }

    /// Projected load vectors for the current densities (nodal loads + gravity).
    fn refresh_loads(&mut self) {
        let fine = &self.levels[0];
        let vol = self.frame.h.iter().product::<f64>();
        let rho = self.material.density;
        let [nx, ny, _] = fine.nodes;
        for case in &mut self.cases {
            let cons = &self.groups[case.group].cons[0];
            let mut f = vec![0.0; fine.dofs()];
            if let Some(g) = case.gravity {
                let xbar = &self.xbar;
                f.par_chunks_mut(3).enumerate().for_each(|(n, out)| {
                    let ijk = [n % nx, (n / nx) % ny, n / (nx * ny)];
                    let mut mass = 0.0;
                    fine.for_each_cell(ijk, |e, _| mass += xbar[e]);
                    let w = rho * vol * mass / 8.0;
                    for c in 0..3 {
                        out[c] = w * g[c];
                    }
                });
            }
            for &(n, v) in &case.loads {
                for c in 0..3 {
                    f[3 * n as usize + c] += v[c];
                }
            }
            f.par_chunks_mut(3).enumerate().for_each(|(n, out)| {
                let p = cons.project(n, [out[0], out[1], out[2]]);
                out.copy_from_slice(&p);
            });
            case.load = f;
        }
    }

    pub fn set_densities(&mut self, xbar: &[f32], penal: f64) -> Result<(), TopoptError> {
        if xbar.len() != self.frame.elem_count() {
            return Err(TopoptError::Invalid(format!(
                "{} densities for {} elements",
                xbar.len(),
                self.frame.elem_count()
            )));
        }
        if let Some(bad) = xbar.iter().find(|v| !(0.0..=1.0).contains(*v)) {
            return Err(TopoptError::Invalid(format!(
                "density {bad} outside [0, 1]"
            )));
        }
        if !penal.is_finite() || penal < 1.0 {
            return Err(TopoptError::Invalid(format!(
                "SIMP penalty {penal} must be at least 1"
            )));
        }
        let x: Vec<f64> = xbar.par_iter().map(|&v| f64::from(v)).collect();
        self.set_moduli(&x, penal);
        self.xbar = x;
        let ctx = JobCtx::detached();
        for h in &mut self.groups {
            h.update(&self.levels, &ctx)?;
        }
        self.refresh_loads();
        Ok(())
    }

    fn check_case(&self, c: usize) -> Result<(), TopoptError> {
        if c >= self.cases.len() {
            return Err(TopoptError::Invalid(format!(
                "load case {c} of {}",
                self.cases.len()
            )));
        }
        Ok(())
    }

    /// PCG with the case's V-cycle; `x` is the warm start and the result.
    fn pcg(
        &self,
        group: usize,
        b: &[f64],
        x: &mut [f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<SolveInfo, TopoptError> {
        if !tol.is_finite() || tol <= 0.0 {
            return Err(TopoptError::Invalid(format!("tolerance {tol}")));
        }
        let start = Instant::now();
        let h = &self.groups[group];
        let op = LevelOp {
            level: &self.levels[0],
            cons: &h.cons[0],
        };
        let pre = Vcycle {
            levels: &self.levels,
            hierarchy: h,
            sweeps: self.settings.smoother_sweeps,
        };
        let opts = PcgOpts {
            rel_tol: tol,
            max_iter: self.settings.max_iter,
            check_every: 1,
        };
        let stats = pcg_cpu(&op, &pre, b, x, &opts, ctx).map_err(compute_err)?;
        let info = SolveInfo {
            iterations: stats.iterations,
            rel_residual: stats.rel_residual,
            seconds: start.elapsed().as_secs_f64(),
        };
        if !stats.converged {
            return Err(TopoptError::NoConvergence(format!(
                "PCG stopped after {} iterations at relative residual {:.3e} (tolerance {tol:.1e})",
                info.iterations, info.rel_residual
            )));
        }
        Ok(info)
    }

    pub fn solve(&mut self, c: usize, tol: f64, ctx: &JobCtx) -> Result<SolveInfo, TopoptError> {
        self.check_case(c)?;
        let mut u = std::mem::take(&mut self.cases[c].u);
        let r = self.pcg(self.cases[c].group, &self.cases[c].load, &mut u, tol, ctx);
        self.cases[c].u = u;
        r.map_err(|e| match e {
            TopoptError::NoConvergence(m) => {
                TopoptError::NoConvergence(format!("load case `{}`: {m}", self.cases[c].name))
            }
            e => e,
        })
    }

    pub fn solve_adjoint(
        &mut self,
        c: usize,
        rhs: &[f64],
        tol: f64,
        ctx: &JobCtx,
    ) -> Result<Vec<f64>, TopoptError> {
        self.check_case(c)?;
        let n = self.levels[0].dofs();
        if rhs.len() != n {
            return Err(TopoptError::Invalid(format!(
                "adjoint right-hand side of {} entries, the model has {n} DOFs",
                rhs.len()
            )));
        }
        let group = self.cases[c].group;
        let cons = &self.groups[group].cons[0];
        let mut b = rhs.to_vec();
        b.par_chunks_mut(3).enumerate().for_each(|(n, out)| {
            let p = cons.project(n, [out[0], out[1], out[2]]);
            out.copy_from_slice(&p);
        });
        let mut x = std::mem::take(&mut self.cases[c].adjoint);
        if x.len() != n {
            x = vec![0.0; n];
        }
        let r = self.pcg(group, &b, &mut x, tol, ctx);
        let out = self.projected(group, &x);
        self.cases[c].adjoint = x;
        r.map(|_| out)
    }

    /// `P u` per node.
    fn projected(&self, group: usize, u: &[f64]) -> Vec<f64> {
        let cons = &self.groups[group].cons[0];
        let mut out = u.to_vec();
        out.par_chunks_mut(3).enumerate().for_each(|(n, o)| {
            let p = cons.project(n, [o[0], o[1], o[2]]);
            o.copy_from_slice(&p);
        });
        out
    }

    pub fn displacement(&self, c: usize) -> Result<Vec<f64>, TopoptError> {
        self.check_case(c)?;
        Ok(self.projected(self.cases[c].group, &self.cases[c].u))
    }

    pub fn compliance(&self, c: usize) -> f64 {
        match self.cases.get(c) {
            Some(case) => dot(&case.load, &case.u),
            None => f64::NAN,
        }
    }

    /// Calls `f(e, uₑ)` for every element with the projected element displacements.
    fn per_element<T: Send>(
        &self,
        c: usize,
        out: &mut [T],
        f: impl Fn(&[f64; 24]) -> T + Sync,
    ) -> Result<(), TopoptError> {
        self.check_case(c)?;
        if out.len() != self.frame.elem_count() {
            return Err(TopoptError::Invalid(format!(
                "output of {} entries for {} elements",
                out.len(),
                self.frame.elem_count()
            )));
        }
        let case = &self.cases[c];
        let cons = &self.groups[case.group].cons[0];
        let fine = &self.levels[0];
        let u = &case.u;
        out.par_iter_mut().enumerate().for_each(|(e, o)| {
            let mut ue = [0.0; 24];
            for (b, &q) in fine.cell_nodes(e).iter().enumerate() {
                let v = cons.project(q, [u[3 * q], u[3 * q + 1], u[3 * q + 2]]);
                ue[3 * b..3 * b + 3].copy_from_slice(&v);
            }
            *o = f(&ue);
        });
        Ok(())
    }

    pub fn element_energy(&self, c: usize, out: &mut [f64]) -> Result<(), TopoptError> {
        let ke = &self.levels[0].ke;
        self.per_element(c, out, |ue| {
            let mut s = 0.0;
            for i in 0..24 {
                let row = &ke[24 * i..24 * i + 24];
                let mut t = 0.0;
                for (k, v) in row.iter().zip(ue) {
                    t += k * v;
                }
                s += ue[i] * t;
            }
            s
        })
    }

    pub fn element_stress(&self, c: usize, out: &mut [[f64; 6]]) -> Result<(), TopoptError> {
        let d = elasticity(self.material.e, self.material.nu);
        let b0 = &self.b0;
        self.per_element(c, out, |ue| {
            let mut eps = [0.0; 6];
            for (r, row) in b0.iter().enumerate() {
                eps[r] = row.iter().zip(ue).map(|(b, u)| b * u).sum();
            }
            let mut s = [0.0; 6];
            for r in 0..6 {
                s[r] = (0..6).map(|k| d[r][k] * eps[k]).sum();
            }
            s
        })
    }

    pub fn element_von_mises(&self, c: usize, out: &mut [f64]) -> Result<(), TopoptError> {
        let mut s = vec![[0.0; 6]; out.len()];
        self.element_stress(c, &mut s)?;
        out.par_iter_mut()
            .zip(&s)
            .for_each(|(o, s)| *o = von_mises(s));
        Ok(())
    }

    /// Cells per axis of every multigrid level, fine first.
    pub fn level_cells(&self) -> Vec<[u32; 3]> {
        self.levels
            .iter()
            .map(|l| l.cells.map(|c| c as u32))
            .collect()
    }

    /// Rows of the coarse factorisation of case `c`'s hierarchy.
    pub fn coarse_dofs(&self, c: usize) -> Option<usize> {
        self.cases
            .get(c)
            .map(|k| self.groups[k.group].coarse_dofs())
    }

    /// Number of distinct constraint sets (hierarchies).
    pub fn hierarchies(&self) -> usize {
        self.groups.len()
    }
}
