//! The SIMP optimisation loop (GEN-04, note §6): [`Problem`], [`optimize`], [`Outcome`].

use std::sync::Arc;
use std::time::Instant;

use amg_fem::{FemDiagnostic, Severity};
use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::chain::{Chain, State};
use super::filter::{DensityFilter, grey_measure};
use super::{
    IterationSummary, Limits, MAX_OVERHANG_DEG, MIN_OVERHANG_DEG, Manufacturing, MassTarget,
    Objective, OptSettings, Optimizer, OutcomeMetrics, OutcomeStatus,
};
use crate::TopoptError;
use crate::am::AmFilter;
use crate::bc::VoxelCase;
use crate::fe::{self, Backend, VoxelFe, VoxelMaterial};
use crate::grid::{Cell, DesignGrid, GridFrame};
use crate::mma::{Mma, MmaSettings};
use crate::par;

/// Stable codes of [`Problem::validate`].
pub mod codes {
    /// No load case (error).
    pub const NO_LOAD_CASE: &str = "no-load-case";
    /// A load case without constraints (error).
    pub const NO_CONSTRAINTS: &str = "no-constraints";
    /// A load case without loads or gravity (warning: zero compliance).
    pub const NO_LOADS: &str = "no-loads";
    /// No `Design` cell (error).
    pub const NO_DESIGN_CELLS: &str = "no-design-cells";
    /// Grid, cells or initial densities inconsistent (error).
    pub const INVALID_GRID: &str = "invalid-grid";
    /// Material values out of range (error).
    pub const INVALID_MATERIAL: &str = "invalid-material";
    /// A setting out of range (error).
    pub const INVALID_SETTINGS: &str = "invalid-settings";
    /// The mass target is invalid or not reachable with the design cells (error).
    pub const INVALID_MASS_TARGET: &str = "invalid-mass-target";
    /// `MinMass` without a safety factor (error).
    pub const NO_SAFETY_FACTOR: &str = "no-safety-factor";
    /// `MinMass` with a material without yield strength (error).
    pub const NO_YIELD: &str = "material-no-yield";
    /// `MinMass` is not implemented yet (GEN-05/GEN-16; error).
    pub const MIN_MASS_PENDING: &str = "min-mass-pending";
    /// Additive overhang angle outside 30°..60° (error).
    pub const OVERHANG_ANGLE: &str = "overhang-angle";
    /// A symmetry plane perpendicular to the build axis (error).
    pub const SYMMETRY_ACROSS_BUILD: &str = "symmetry-across-build";
    /// Retired by GEN-06 (the overhang filter is applied); no longer emitted.
    pub const OVERHANG_FILTER_PENDING: &str = "overhang-filter-pending";
    /// The voxel aspect does not give the overhang angle (`h_build/h_plane ≠ tan α`, or
    /// unequal in-plane sizes; error, GEN-06).
    pub const OVERHANG_ASPECT: &str = "overhang-aspect";
    /// Displacement or frequency limits are not applied yet (GEN-05/GEN-19; warning).
    pub const LIMIT_PENDING: &str = "limit-pending";
    /// The robust formulation is not applied yet (GEN-09; warning).
    pub const ROBUST_PENDING: &str = "robust-pending";
    /// The memory estimate exceeds the available bytes (error).
    pub const MEMORY: &str = "memory";
}

/// One optimisation problem (document-agnostic; GEN-15/GEN-18 build it from a study).
#[derive(Clone, Debug)]
pub struct Problem {
    /// The voxelised design space.
    pub grid: Arc<DesignGrid>,
    /// Solid material.
    pub material: VoxelMaterial,
    /// Load cases (weighted compliance).
    pub cases: Vec<VoxelCase>,
    /// Objective.
    pub objective: Objective,
    /// Limits (MinMass, GEN-05/GEN-16).
    pub limits: Limits,
    /// Manufacturing method: the minimum thickness sets the filter radius; additive methods
    /// add the AM overhang filter along the build direction (GEN-06; the grid's voxel aspect
    /// must give the angle, see [`crate::am::check_aspect`]).
    pub manufacturing: Manufacturing,
    /// Settings.
    pub settings: OptSettings,
}

/// A live density snapshot (every `preview_every` iterations).
#[derive(Clone, Debug)]
pub struct Preview {
    /// Iteration whose densities these are (from 1).
    pub iter: u32,
    /// Physical density per element (fixed cells included).
    pub xbar: Arc<[f32]>,
}

/// The result of [`optimize`].
#[derive(Clone, Debug)]
pub struct Outcome {
    /// The element grid.
    pub frame: GridFrame,
    /// Cell states per element.
    pub cells: Arc<[Cell]>,
    /// Final physical density per element (fixed cells included).
    pub xbar: Arc<[f32]>,
    /// How the run ended.
    pub status: OutcomeStatus,
    /// Metrics of the final design (solved to `fe.final_tol`).
    pub metrics: OutcomeMetrics,
    /// One entry per iteration.
    pub history: Vec<IterationSummary>,
    /// GEN-08: snapshots every 10 iterations, x̄ quantised to u8 (empty until then).
    pub snapshots: Vec<(u32, Arc<[u8]>)>,
}

/// `qp` relaxation exponent of the reported voxel stress (note §6.6).
const STRESS_Q: f64 = 0.5;
/// Iterations with a small change before `Converged` (note §6.7).
const CONVERGED_RUN: u32 = 3;
/// OC: exponent of the resizing rule (damping), move limit.
const OC_ETA: f64 = 0.5;
const OC_MOVE: f64 = 0.2;
/// OC: relative bracket width of the multiplier bisection.
const OC_TOL: f64 = 1e-6;

fn diag(sev: Severity, code: &str, msg: impl Into<String>) -> FemDiagnostic {
    FemDiagnostic::new(sev, code, msg)
}

/// Volumes of the problem: element, preserve cells; the design-cell volume the mass target
/// allows.
#[derive(Clone, Copy, Debug)]
struct Volumes {
    elem: f64,
    preserve: f64,
    target: f64,
}

impl Problem {
    /// The filter radius used: `settings.filter_radius`, else `max(1.5 h_min, t_min / 2)`.
    pub fn filter_radius(&self) -> f64 {
        self.settings.filter_radius.unwrap_or_else(|| {
            let h = 1.5 * self.grid.frame.h_min();
            self.manufacturing
                .min_thickness()
                .map_or(h, |t| h.max(t / 2.0))
        })
    }

    fn volumes(&self) -> Result<Volumes, String> {
        let f = &self.grid.frame;
        let elem = f.h[0] * f.h[1] * f.h[2];
        let design = elem * self.grid.count(Cell::Design) as f64;
        let preserve = elem * self.grid.count(Cell::Preserve) as f64;
        let Objective::MaxStiffness { mass_target } = &self.objective else {
            return Ok(Volumes {
                elem,
                preserve,
                target: design,
            });
        };
        if !mass_target.is_valid() {
            return Err(format!("mass target {mass_target:?}"));
        }
        let target = match *mass_target {
            MassTarget::Fraction(fr) => fr * (design + preserve) - preserve,
            MassTarget::Absolute(m) => {
                if self.material.density <= 0.0 {
                    return Err("an absolute mass target needs a material density".to_owned());
                }
                m / self.material.density - preserve
            }
        };
        if !(target > 0.0 && target <= design * (1.0 + 1e-12)) {
            return Err(format!(
                "mass target leaves {target:.6e} mm³ for {design:.6e} mm³ of design cells \
                 (preserves {preserve:.6e} mm³)"
            ));
        }
        Ok(Volumes {
            elem,
            preserve,
            target: target.min(design),
        })
    }

    /// Static checks: grid and material consistency, load cases with constraints, objective
    /// and mass target, settings, the additive angle, symmetry against the build axis, and
    /// (with `available_bytes`) the memory estimate of the FE model in f64 (an upper bound;
    /// the GPU f32 path needs about half the solver share). Errors block [`optimize`];
    /// warnings name what is not applied yet (limits, robust). Additive methods also need the
    /// grid's voxel aspect to give the overhang angle (`overhang-aspect`).
    pub fn validate(&self, available_bytes: Option<u64>) -> Vec<FemDiagnostic> {
        let mut out = Vec::new();
        let g = &self.grid;
        let f = &g.frame;
        let n = f.elem_count();
        if f.dims.contains(&0)
            || f.h.iter().any(|h| !(h.is_finite() && *h > 0.0))
            || g.cells.len() != n
            || g.initial.len() != n
        {
            out.push(diag(
                Severity::Error,
                codes::INVALID_GRID,
                format!(
                    "grid {:?} with {} cells, {} initial densities",
                    f.dims,
                    g.cells.len(),
                    g.initial.len()
                ),
            ));
            return out;
        }
        if g.count(Cell::Design) == 0 {
            out.push(diag(
                Severity::Error,
                codes::NO_DESIGN_CELLS,
                "the design space has no design cell",
            ));
        }
        if let Err(e) = self.material.validate() {
            out.push(diag(
                Severity::Error,
                codes::INVALID_MATERIAL,
                e.to_string(),
            ));
        }
        if self.cases.is_empty() {
            out.push(diag(Severity::Error, codes::NO_LOAD_CASE, "no load case"));
        }
        for c in &self.cases {
            if c.constraints.is_empty() {
                out.push(
                    diag(
                        Severity::Error,
                        codes::NO_CONSTRAINTS,
                        format!("load case `{}` has no constraint", c.name),
                    )
                    .with_target(c.name.clone()),
                );
            }
            if c.loads.is_empty() && c.gravity.is_none() {
                out.push(
                    diag(
                        Severity::Warning,
                        codes::NO_LOADS,
                        format!("load case `{}` has no load", c.name),
                    )
                    .with_target(c.name.clone()),
                );
            }
        }
        match &self.objective {
            Objective::MaxStiffness { .. } => {
                if let Err(e) = self.volumes() {
                    out.push(diag(Severity::Error, codes::INVALID_MASS_TARGET, e));
                }
                if self.limits.max_displacement.is_some() || self.limits.min_frequency_hz.is_some()
                {
                    out.push(diag(
                        Severity::Warning,
                        codes::LIMIT_PENDING,
                        "displacement and frequency limits are not applied to max-stiffness studies yet",
                    ));
                }
            }
            Objective::MinMass => {
                if self.limits.safety_factor.is_none() {
                    out.push(diag(
                        Severity::Error,
                        codes::NO_SAFETY_FACTOR,
                        "minimum mass needs a safety factor",
                    ));
                }
                if self.material.yield_strength.is_none() {
                    out.push(diag(
                        Severity::Error,
                        codes::NO_YIELD,
                        "minimum mass needs a material yield strength",
                    ));
                }
                out.push(diag(
                    Severity::Error,
                    codes::MIN_MASS_PENDING,
                    "minimum-mass optimisation is not available yet (GEN-05, GEN-16)",
                ));
            }
        }
        if let Err(e) = validate_settings(&self.settings) {
            out.push(diag(Severity::Error, codes::INVALID_SETTINGS, e));
        }
        let radius = self.filter_radius();
        if !(radius.is_finite() && radius > 0.0) {
            out.push(diag(
                Severity::Error,
                codes::INVALID_SETTINGS,
                format!("filter radius {radius}"),
            ));
        }
        if self.settings.robust.is_some() {
            out.push(diag(
                Severity::Warning,
                codes::ROBUST_PENDING,
                "the robust (min/max member size) formulation is not applied yet",
            ));
        }
        if let Some((build, angle)) = self.manufacturing.build() {
            let deg = angle.to_degrees();
            if !(MIN_OVERHANG_DEG - 1e-9..=MAX_OVERHANG_DEG + 1e-9).contains(&deg) {
                out.push(diag(
                    Severity::Error,
                    codes::OVERHANG_ANGLE,
                    format!("overhang angle {deg:.1}° outside 30°..60°"),
                ));
            }
            if g.symmetry.iter().any(|p| p.axis == build.axis) {
                out.push(diag(
                    Severity::Error,
                    codes::SYMMETRY_ACROSS_BUILD,
                    format!(
                        "a symmetry plane is perpendicular to the build direction {}",
                        build.label()
                    ),
                ));
            }
            if let Err(e) = crate::am::check_aspect(f, build, angle) {
                out.push(diag(Severity::Error, codes::OVERHANG_ASPECT, e.to_string()));
            }
        }
        if let Some(have) = available_bytes {
            let need = fe::estimate_bytes(f, self.cases.len().max(1), 8);
            if need > have {
                out.push(diag(
                    Severity::Error,
                    codes::MEMORY,
                    format!("the model needs about {need} bytes, {have} available"),
                ));
            }
        }
        out
    }
}

fn validate_settings(s: &OptSettings) -> Result<(), String> {
    let mut bad = Vec::new();
    if !(s.penal.is_finite() && s.penal >= 1.0) {
        bad.push(format!("penalty {}", s.penal));
    }
    if let Some(r) = s.filter_radius
        && !(r.is_finite() && r > 0.0)
    {
        bad.push(format!("filter radius {r}"));
    }
    if !s.beta_max.is_finite() || (s.beta_max > 0.0 && s.beta_every == 0) {
        bad.push(format!("β {} every {}", s.beta_max, s.beta_every));
    }
    if s.max_iter == 0 {
        bad.push("iteration limit 0".to_owned());
    }
    if !(s.change_tol.is_finite() && s.change_tol >= 0.0) {
        bad.push(format!("change tolerance {}", s.change_tol));
    }
    if bad.is_empty() {
        Ok(())
    } else {
        Err(bad.join(", "))
    }
}

/// Projection schedule: `None` without projection (`beta_max ≤ 0`, the classic density-filter
/// scheme of `top88`/`top3d`), else β from `min(1, beta_max)`, doubled up to `beta_max` every
/// `beta_every` iterations, or earlier once the design change drops below `change_tol`.
fn beta0(s: &OptSettings) -> Option<f64> {
    (s.beta_max > 0.0).then(|| s.beta_max.min(1.0))
}

/// Optimises `p` on `backend` (note §6): max stiffness (weighted compliance of the cases) at
/// the mass target, SIMP, density filter, Heaviside projection with β continuation, OC
/// (`Optimizer::Auto`/`Oc`) or MMA. `preview` receives the physical densities every
/// `preview_every` iterations (on the calling thread: hand them to the UI through a channel).
/// Progress (setup 3 %, iterations, final analysis) and cancel through `ctx`.
///
/// # Errors
/// [`TopoptError::Invalid`] when [`Problem::validate`] reports an error (codes and messages
/// joined); every [`VoxelFe`] error (`Unconstrained`, `NoConvergence`, `Gpu`, `OutOfMemory`,
/// ...); [`TopoptError::Cancelled`].
pub fn optimize(
    p: &Problem,
    backend: Backend,
    preview: &mut dyn FnMut(Preview),
    ctx: &JobCtx,
) -> Result<Outcome, TopoptError> {
    let errors: Vec<String> = p
        .validate(None)
        .into_iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{}: {}", d.code, d.message))
        .collect();
    if !errors.is_empty() {
        return Err(TopoptError::Invalid(errors.join("; ")));
    }
    let s = &p.settings;
    let g = &*p.grid;
    let vols = p.volumes().map_err(TopoptError::Invalid)?;
    let filter = DensityFilter::new(&g.frame, &g.cells, p.filter_radius())?;
    let mut chain = Chain::new(g, filter);
    if let Some((build, _)) = p.manufacturing.build() {
        chain = chain.with_am(AmFilter::new(&g.frame, &g.cells, build)?);
    }
    let nv = chain.n_vars;
    if nv == 0 {
        return Err(TopoptError::EmptySpace("no design variable".to_owned()));
    }
    let n = g.frame.elem_count();
    let m = &p.material;
    let simp_scale = m.e * (1.0 - s.fe.e_min_ratio);
    let use_mma = match s.optimizer {
        Optimizer::Mma => true,
        Optimizer::Oc => false,
        // OC oscillates with the AM filter (its sensitivities are non-local along the build
        // axis; GEN-06 measured objective jumps of ±40 % per iteration), so additive studies
        // use MMA, as Langelaar did.
        Optimizer::Auto => {
            !matches!(p.objective, Objective::MaxStiffness { .. })
                || p.manufacturing.build().is_some()
        }
    };

    // Initial variables: the grid's initial density of each orbit's first element.
    let mut x = vec![0.0; nv];
    let mut seen = vec![false; nv];
    for (e, v) in chain.map.iter().enumerate() {
        if *v != u32::MAX && !seen[*v as usize] {
            seen[*v as usize] = true;
            x[*v as usize] = f64::from(g.initial[e]).clamp(0.0, 1.0);
        }
    }

    ctx.progress_msg(0.0, "setting up the voxel model");
    let mut fe = VoxelFe::new(g, *m, &p.cases, backend, &s.fe, &ctx.sub(0.0, 0.03))?;
    let mut mma = use_mma.then(|| Mma::new(nv, 1, MmaSettings::default()));
    let mut st = State::new(n);
    let mut xb32 = vec![0.0f32; n];
    let mut energy = vec![0.0f64; n];
    let mut dxb = vec![0.0f64; n];
    let mut dc = vec![0.0f64; nv];
    let mut dv = vec![0.0f64; nv];
    let mut beta = beta0(s);
    let mut since_beta = 0u32;
    let mut small_changes = 0u32;
    let mut lambda = 0.0f64;
    let mut c_scale = 0.0f64;
    let mut history = Vec::with_capacity(s.max_iter as usize);
    let mut status = OutcomeStatus::IterationLimit;
    let max_iter = s.max_iter;
    let design_vol = |xb: &[f64]| {
        par::sum(n, |e| {
            if chain.cells[e] == Cell::Design {
                xb[e]
            } else {
                0.0
            }
        }) * vols.elem
    };

    for it in 1..=max_iter {
        ctx.checkpoint()?;
        let t0 = Instant::now();
        let sub = ctx.sub(
            0.03 + 0.94 * (it - 1) as f32 / max_iter as f32,
            0.03 + 0.94 * it as f32 / max_iter as f32,
        );
        chain.forward(&x, beta, &mut st);
        xb32.par_iter_mut()
            .with_min_len(par::CHUNK)
            .zip(&st.xb)
            .for_each(|(o, v)| *o = *v as f32);
        fe.set_densities(&xb32, s.penal)?;
        // Objective and ∂c/∂x̄.
        let mut obj = 0.0;
        dxb.iter_mut().for_each(|v| *v = 0.0);
        for (c, case) in p.cases.iter().enumerate() {
            fe.solve(c, s.fe.rel_tol, &sub)?;
            obj += case.weight * fe.compliance(c);
            fe.element_energy_f64(c, &mut energy)?;
            let w = case.weight;
            dxb.par_iter_mut()
                .with_min_len(par::CHUNK)
                .enumerate()
                .for_each(|(e, d)| {
                    if chain.cells[e] == Cell::Design {
                        let xb = st.xb[e];
                        *d -= w * s.penal * xb.powf(s.penal - 1.0) * simp_scale * energy[e];
                    }
                });
            if let Some(grav) = case.gravity {
                add_gravity_sensitivity(&fe, c, g, m, grav, w, vols.elem, &mut dxb)?;
            }
        }
        chain.backward(&dxb, &st, beta, &mut dc);
        let dv_elem: Vec<f64> = chain
            .cells
            .iter()
            .map(|c| if *c == Cell::Design { vols.elem } else { 0.0 })
            .collect();
        chain.backward(&dv_elem, &st, beta, &mut dv);
        let vol = design_vol(&st.xb);
        let constraint = vol / vols.target - 1.0;
        let grey = grey_measure(&st.xb, &chain.cells);
        let mass = m.density * (vol + vols.preserve);

        if s.preview_every > 0 && it % s.preview_every == 0 {
            preview(Preview {
                iter: it,
                xbar: Arc::from(xb32.as_slice()),
            });
        }

        // Update.
        let x_old = x.clone();
        if let Some(mma) = mma.as_mut() {
            if c_scale == 0.0 {
                c_scale = if obj.abs() > 0.0 {
                    10.0 / obj.abs()
                } else {
                    1.0
                };
            }
            let df0: Vec<f64> = dc.iter().map(|v| v * c_scale).collect();
            let dg: Vec<f64> = dv.iter().map(|v| v / vols.target).collect();
            let (lo, hi) = (vec![0.0; nv], vec![1.0; nv]);
            mma.update(&mut x, obj * c_scale, &df0, &[constraint], &[&dg], &lo, &hi);
            x.iter_mut().for_each(|v| *v = v.clamp(0.0, 1.0));
        } else {
            lambda = oc_update(
                &chain, &mut x, &x_old, &dc, &dv, beta, vols, lambda, &mut st,
            );
        }
        let change = par::max(nv, |i| (x[i] - x_old[i]).abs()).max(0.0);
        history.push(IterationSummary {
            iter: it,
            objective: obj,
            mass,
            max_constraint: constraint,
            change,
            beta: beta.unwrap_or(0.0),
            grey,
            seconds: t0.elapsed().as_secs_f64(),
        });
        sub.progress(1.0);

        // Termination and continuation (note §6.7).
        let beta_done = beta.is_none_or(|b| b >= s.beta_max);
        if change < s.change_tol {
            small_changes += 1;
        } else {
            small_changes = 0;
        }
        if beta_done && small_changes >= CONVERGED_RUN && constraint <= 0.01 {
            status = OutcomeStatus::Converged;
            break;
        }
        if let Some(b) = beta.as_mut()
            && *b < s.beta_max
        {
            since_beta += 1;
            if since_beta >= s.beta_every || change < s.change_tol {
                *b = (*b * 2.0).min(s.beta_max);
                since_beta = 0;
                small_changes = 0;
            }
        }
    }

    // Final design and metrics.
    ctx.checkpoint()?;
    let fin = ctx.sub(0.97, 1.0);
    chain.forward(&x, beta, &mut st);
    xb32.par_iter_mut()
        .with_min_len(par::CHUNK)
        .zip(&st.xb)
        .for_each(|(o, v)| *o = *v as f32);
    fe.set_densities(&xb32, s.penal)?;
    let vol = design_vol(&st.xb);
    let mut metrics = OutcomeMetrics {
        volume: vol + vols.preserve,
        mass: m.density * (vol + vols.preserve),
        ..OutcomeMetrics::default()
    };
    let mut vm = vec![0.0f32; n];
    for c in 0..p.cases.len() {
        fe.solve(c, s.fe.final_tol, &fin)?;
        metrics.compliance.push(fe.compliance(c));
        fe.element_von_mises(c, &mut vm)?;
        let max_vm = par::max(n, |e| match chain.cells[e] {
            Cell::Design | Cell::Preserve => st.xb[e].max(0.0).powf(STRESS_Q) * f64::from(vm[e]),
            _ => 0.0,
        })
        .max(0.0);
        metrics.max_von_mises.push(max_vm);
        metrics
            .max_displacement
            .push(max_solid_displacement(&fe, c, &g.frame, &st.xb)?);
    }
    let worst_vm = metrics.max_von_mises.iter().copied().fold(0.0, f64::max);
    metrics.min_safety_factor = match m.yield_strength {
        Some(y) if worst_vm > 0.0 => y / worst_vm,
        _ => 0.0,
    };
    let constraint = vol / vols.target - 1.0;
    if constraint > 0.05 {
        status = OutcomeStatus::Infeasible {
            worst: format!("mass {:.1} % above the target", 100.0 * constraint),
        };
    }
    fin.progress(1.0);
    Ok(Outcome {
        frame: g.frame.clone(),
        cells: Arc::from(g.cells.as_slice()),
        xbar: Arc::from(xb32.as_slice()),
        status,
        metrics,
        history,
        snapshots: Vec::new(),
    })
}

/// OC update (Bendsøe; `top3d` form): `x_new = clamp(x (−∂c/∂x / λ ∂V/∂x)^½, x ± 0.2, [0, 1])`
/// with `λ` found by bisection on the physical design volume (the full filter + projection
/// per probe). The bracket starts around the previous `λ` and widens by 4× until it holds the
/// target, then bisects geometrically to a relative width of 1e-6. Returns `λ`.
#[allow(clippy::too_many_arguments, reason = "internal step of the loop")]
fn oc_update(
    chain: &Chain,
    x: &mut [f64],
    x_old: &[f64],
    dc: &[f64],
    dv: &[f64],
    beta: Option<f64>,
    vols: Volumes,
    lambda_prev: f64,
    st: &mut State,
) -> f64 {
    let ratio: Vec<f64> = dc
        .par_iter()
        .with_min_len(par::CHUNK)
        .zip(dv)
        .map(|(c, v)| (-c).max(0.0) / v.max(1e-300))
        .collect();
    let n = chain.cells.len();
    let probe = |l: f64, x: &mut [f64], st: &mut State| -> f64 {
        x.par_iter_mut()
            .with_min_len(par::CHUNK)
            .enumerate()
            .for_each(|(i, xi)| {
                let xo = x_old[i];
                let cand = if l > 0.0 {
                    xo * (ratio[i] / l).powf(OC_ETA)
                } else {
                    f64::INFINITY
                };
                *xi = cand.min(xo + OC_MOVE).min(1.0).max(xo - OC_MOVE).max(0.0);
            });
        chain.forward(x, beta, st);
        let xb = &st.xb;
        par::sum(n, |e| {
            if chain.cells[e] == Cell::Design {
                xb[e]
            } else {
                0.0
            }
        }) * vols.elem
    };
    let target = vols.target;
    let guess = if lambda_prev > 0.0 && lambda_prev.is_finite() {
        lambda_prev
    } else {
        // λ with the mean resizing factor 1.
        let s = par::sum(ratio.len(), |i| ratio[i]) / ratio.len().max(1) as f64;
        if s > 0.0 { s } else { 1.0 }
    };
    let (mut lo, mut hi) = (guess / 2.0, guess * 2.0);
    // Bracket: vol(lo) > target ≥ vol(hi) (volume falls as λ grows).
    let mut k = 0;
    while probe(lo, x, st) <= target && k < 400 {
        lo /= 4.0;
        k += 1;
        if lo < 1e-300 {
            lo = 0.0;
            break;
        }
    }
    k = 0;
    while probe(hi, x, st) > target && k < 400 {
        hi *= 4.0;
        k += 1;
    }
    while hi - lo > OC_TOL * (hi + lo) {
        let mid = if lo > 0.0 { (lo * hi).sqrt() } else { 0.5 * hi };
        if probe(mid, x, st) > target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    // Final x at the feasible end of the bracket.
    probe(hi, x, st);
    hi
}

/// Adds the design-dependent gravity load term of the compliance sensitivity:
/// `∂(fᵀu)/∂x̄_e = 2 uₑᵀ ∂f/∂x̄_e − …` with `∂f/∂x̄_e = ρ V g / 8` on each element node (the
/// `− uᵀ ∂K/∂x̄ u` part is the energy term). GEN-05 verifies it by finite differences.
#[allow(clippy::too_many_arguments, reason = "internal step of the loop")]
fn add_gravity_sensitivity(
    fe: &VoxelFe,
    c: usize,
    g: &DesignGrid,
    m: &VoxelMaterial,
    grav: amg_core::Vec3,
    w: f64,
    elem_vol: f64,
    dxb: &mut [f64],
) -> Result<(), TopoptError> {
    let u = fe.displacement_f64(c)?;
    let f = &g.frame;
    let k = w * 2.0 * m.density * elem_vol / 8.0;
    dxb.par_iter_mut()
        .with_min_len(par::CHUNK)
        .enumerate()
        .for_each(|(e, d)| {
            if g.cells[e] != Cell::Design {
                return;
            }
            let [i, j, kk] = f.elem_ijk(e);
            let mut s = 0.0;
            for dz in 0..2 {
                for dy in 0..2 {
                    for dx in 0..2 {
                        let nd = f.node_index([i + dx, j + dy, kk + dz]);
                        s += grav.x * u[3 * nd] + grav.y * u[3 * nd + 1] + grav.z * u[3 * nd + 2];
                    }
                }
            }
            *d += k * s;
        });
    Ok(())
}

/// Largest nodal displacement over the nodes of cells with `x̄ ≥ 0.5` (void regions follow
/// with `E_min` and carry no meaning; the validation FEA reports the true maximum).
fn max_solid_displacement(
    fe: &VoxelFe,
    c: usize,
    f: &GridFrame,
    xb: &[f64],
) -> Result<f64, TopoptError> {
    let u = fe.displacement_f64(c)?;
    Ok(par::max(xb.len(), |e| {
        if xb[e] < 0.5 {
            return 0.0;
        }
        let [i, j, k] = f.elem_ijk(e);
        let mut mx: f64 = 0.0;
        for dz in 0..2 {
            for dy in 0..2 {
                for dx in 0..2 {
                    let nd = f.node_index([i + dx, j + dy, k + dz]);
                    let v =
                        (u[3 * nd].powi(2) + u[3 * nd + 1].powi(2) + u[3 * nd + 2].powi(2)).sqrt();
                    mx = mx.max(v);
                }
            }
        }
        mx
    })
    .max(0.0))
}
