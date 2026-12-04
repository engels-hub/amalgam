//! The crate-private `VectorBackend` and the one PCG loop written over it (ADR-004 amendment,
//! design note §7.1).
//!
//! The scalars of the iteration (`α`, `β`, `r·z`, the convergence test) live with the vectors:
//! on the GPU they are computed by a one-workgroup kernel after each reduction, so the loop
//! records iterations without waiting for the device. The host only reads the state every
//! `check_every` iterations, asynchronously ([`VectorBackend::request`] / [`VectorBackend::wait`]).
//! Once the device sets the status to converged (or breakdown), `α` and `β` are zero, so any
//! iterations that were already recorded leave `x` unchanged: the result and the iteration
//! count are those of the first iteration that met the tolerance, as on the CPU.
//!
//! The CPU backend implements the same steps in f64 with the same scalar logic
//! ([`ScalarState::step`]), so `pcg_cpu` and `pcg_gpu` are one algorithm.

use amg_jobs::JobCtx;

use super::{PcgOpts, SolveStats};
use crate::{ComputeError, ComputeResult};

/// The vectors of a PCG solve. `X` and `B` are the caller's; the others are work vectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum V {
    X = 0,
    B = 1,
    R = 2,
    Z = 3,
    P = 4,
    Q = 5,
}

/// Indices of the scalar state (`scal` on the GPU).
pub(crate) mod slot {
    /// `‖b‖²`.
    pub const BB: usize = 0;
    /// `r·z` of the current iterate.
    pub const RZ: usize = 1;
    /// `‖r‖²` of the current iterate.
    pub const RR: usize = 2;
    pub const ALPHA: usize = 3;
    pub const BETA: usize = 4;
    /// `rel_tol²`, written by the host before the solve.
    pub const TOL2: usize = 5;
    /// `rel_tol² · ‖b‖²`: converged when `‖r‖² <= THRESHOLD`.
    pub const THRESHOLD: usize = 6;
    /// `p·A p` of the current iteration.
    pub const PQ: usize = 7;
    /// Number of scalar slots.
    pub const COUNT: usize = 8;
}

/// Where the iteration stands (`stat[0]` on the GPU).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Status {
    Running = 0,
    Converged = 1,
    /// `p·Ap <= 0` or `r·z <= 0` (or not a number): the operator or the preconditioner is not
    /// positive definite. The iterate is frozen where it was.
    Breakdown = 2,
}

impl Status {
    #[cfg_attr(
        not(feature = "gpu"),
        allow(dead_code, reason = "used by the GPU solvers")
    )]
    pub(crate) fn from_code(code: u32) -> Status {
        match code {
            0 => Status::Running,
            1 => Status::Converged,
            _ => Status::Breakdown,
        }
    }
}

/// Which scalar update follows a reduction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Step {
    /// Dots `(r·z, r·r, b·b)` of the initial residual.
    Init = 0,
    /// Dot `p·q`: `α = r·z / p·q`.
    Alpha = 1,
    /// Dots `(r·r, r·z)` after the update: convergence test, `β`, iteration count.
    Beta = 2,
}

/// The device state the host reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PcgState {
    pub status: Status,
    /// Completed iterations (frozen once the status is not `Running`).
    pub iterations: u32,
    pub rr: f64,
    pub bb: f64,
}

impl PcgState {
    pub(crate) fn rel_residual(&self) -> f64 {
        if self.bb > 0.0 {
            (self.rr / self.bb).sqrt()
        } else {
            0.0
        }
    }
}

/// The scalar state machine, in f64 (the CPU backend; the GPU kernel `pcg_final` is its WGSL
/// twin in `real`).
#[derive(Clone, Debug)]
pub(crate) struct ScalarState {
    pub scal: [f64; slot::COUNT],
    pub status: Status,
    pub k: u32,
    /// `‖r‖²` per iteration, `hist[k]`.
    pub hist: Vec<f64>,
}

impl ScalarState {
    pub(crate) fn new(rel_tol: f64) -> Self {
        let mut scal = [0.0; slot::COUNT];
        scal[slot::TOL2] = rel_tol * rel_tol;
        ScalarState {
            scal,
            status: Status::Running,
            k: 0,
            hist: Vec::new(),
        }
    }

    /// Applies `step` with the reduced dots `d`.
    pub(crate) fn step(&mut self, step: Step, d: [f64; 3]) {
        let s = &mut self.scal;
        match step {
            Step::Init => {
                s[slot::RZ] = d[0];
                s[slot::RR] = d[1];
                s[slot::BB] = d[2];
                s[slot::THRESHOLD] = s[slot::TOL2] * d[2];
                s[slot::ALPHA] = 0.0;
                s[slot::BETA] = 0.0;
                self.k = 0;
                self.hist.clear();
                self.hist.push(d[1]);
                self.status = if d[1] <= s[slot::THRESHOLD] {
                    Status::Converged
                } else if d[0] > 0.0 {
                    Status::Running
                } else {
                    Status::Breakdown
                };
            }
            Step::Alpha => {
                s[slot::PQ] = d[0];
                s[slot::ALPHA] = 0.0;
                if self.status == Status::Running {
                    if d[0] > 0.0 {
                        s[slot::ALPHA] = s[slot::RZ] / d[0];
                    } else {
                        self.status = Status::Breakdown;
                    }
                }
            }
            Step::Beta => {
                s[slot::BETA] = 0.0;
                if self.status == Status::Running {
                    self.k += 1;
                    s[slot::RR] = d[0];
                    self.hist.push(d[0]);
                    if d[0] <= s[slot::THRESHOLD] {
                        self.status = Status::Converged;
                    } else if d[1] > 0.0 {
                        s[slot::BETA] = d[1] / s[slot::RZ];
                        s[slot::RZ] = d[1];
                    } else {
                        self.status = Status::Breakdown;
                    }
                }
            }
        }
    }

    pub(crate) fn state(&self) -> PcgState {
        PcgState {
            status: self.status,
            iterations: self.k,
            rr: self.scal[slot::RR],
            bb: self.scal[slot::BB],
        }
    }
}

/// A scalar coefficient of a vector update, read from the scalar state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Coef {
    Alpha,
    NegAlpha,
    Beta,
}

/// The vector operations of PCG with device-resident scalars. Implemented by the CPU (f64)
/// and by the wgpu backend per precision; CMP-06 adds CUDA.
pub(crate) trait VectorBackend {
    /// An in-flight state request.
    type Pending;
    /// State requests kept in flight while the next batch is recorded: 1 on a GPU (keeps a
    /// batch queued while the host waits for the previous one), 0 on the CPU.
    const LAG: usize;
    /// True when reading the state is free (CPU): it is checked after every iteration instead
    /// of every `check_every`, so no iteration is recorded after convergence.
    const CHECK_EACH: bool;

    /// `y = A·x`.
    fn apply_op(&mut self, x: V, y: V) -> ComputeResult<()>;
    /// `z = M⁻¹·r`.
    fn apply_precond(&mut self, r: V, z: V) -> ComputeResult<()>;
    /// `dst = src`.
    fn copy(&mut self, src: V, dst: V) -> ComputeResult<()>;
    /// `out = a − b`.
    fn sub(&mut self, a: V, b: V, out: V) -> ComputeResult<()>;
    /// `y += c·x`.
    fn axpy(&mut self, c: Coef, x: V, y: V) -> ComputeResult<()>;
    /// `y = x + c·y`.
    fn xpby(&mut self, x: V, c: Coef, y: V) -> ComputeResult<()>;
    /// Reduces the dots of `pairs` (1 to 3) and applies `step` to the scalar state.
    fn dots(&mut self, step: Step, pairs: &[(V, V)]) -> ComputeResult<()>;
    /// Asks for the state after everything recorded so far (submits on the GPU).
    fn request(&mut self) -> ComputeResult<Self::Pending>;
    /// Waits for a requested state; cancellable through `ctx`.
    fn wait(&mut self, pending: Self::Pending, ctx: &JobCtx) -> ComputeResult<PcgState>;
    /// `‖r‖²` of iterations `0..=k`.
    fn history(&mut self, k: u32, ctx: &JobCtx) -> ComputeResult<Vec<f64>>;
}

/// The PCG loop. `x` holds the initial guess; the backend owns all vectors.
pub(crate) fn run_pcg<B: VectorBackend>(
    be: &mut B,
    opts: &PcgOpts,
    ctx: &JobCtx,
) -> ComputeResult<SolveStats> {
    if opts.rel_tol.is_nan() || opts.rel_tol < 0.0 {
        return Err(ComputeError::Config(format!(
            "PCG: rel_tol {} is not a non-negative number",
            opts.rel_tol
        )));
    }
    ctx.checkpoint()?;
    let check_every = if B::CHECK_EACH {
        1
    } else {
        opts.check_every.max(1)
    };
    // r = b − A x, z = M⁻¹ r, p = z.
    be.apply_op(V::X, V::Q)?;
    be.sub(V::B, V::Q, V::R)?;
    be.apply_precond(V::R, V::Z)?;
    be.copy(V::Z, V::P)?;
    be.dots(Step::Init, &[(V::R, V::Z), (V::R, V::R), (V::B, V::B)])?;

    let mut pending = std::collections::VecDeque::new();
    pending.push_back(be.request()?);
    let mut recorded = 0u32;
    let log_tol = opts.rel_tol.max(1e-300).ln();
    let state = loop {
        // Record the next batch unless the last one reached max_iter.
        if recorded < opts.max_iter {
            let batch = check_every.min(opts.max_iter - recorded);
            for _ in 0..batch {
                ctx.checkpoint()?;
                be.apply_op(V::P, V::Q)?;
                be.dots(Step::Alpha, &[(V::P, V::Q)])?;
                be.axpy(Coef::Alpha, V::P, V::X)?;
                be.axpy(Coef::NegAlpha, V::Q, V::R)?;
                be.apply_precond(V::R, V::Z)?;
                be.dots(Step::Beta, &[(V::R, V::R), (V::R, V::Z)])?;
                be.xpby(V::Z, Coef::Beta, V::P)?;
            }
            recorded += batch;
            pending.push_back(be.request()?);
        }
        let all_recorded = recorded >= opts.max_iter;
        let mut last = None;
        while pending.len() > B::LAG || (all_recorded && !pending.is_empty()) {
            let Some(p) = pending.pop_front() else { break };
            let s = be.wait(p, ctx)?;
            if s.status != Status::Running {
                last = Some(s);
                break;
            }
            // Busy feedback: progress as the fraction of the log residual reduction.
            let rel = s.rel_residual();
            if rel > 0.0 && log_tol < 0.0 {
                let fraction = (rel.ln() / log_tol).clamp(0.0, 1.0) as f32;
                ctx.progress_msg(
                    fraction,
                    &format!("PCG iteration {}: residual {rel:.2e}", s.iterations),
                );
            }
            last = Some(s);
        }
        match last {
            Some(s) if s.status != Status::Running => break s,
            Some(s) if all_recorded && pending.is_empty() => break s,
            _ => {}
        }
    };
    let rr = be.history(state.iterations, ctx)?;
    let history = rr
        .iter()
        .enumerate()
        .map(|(k, &v)| {
            let rel = if state.bb > 0.0 {
                (v / state.bb).sqrt()
            } else {
                0.0
            };
            (k as u32, rel)
        })
        .collect();
    Ok(SolveStats {
        iterations: state.iterations,
        rel_residual: state.rel_residual(),
        converged: state.status == Status::Converged,
        history,
    })
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact scalar logic")]
mod tests {
    use super::*;

    #[test]
    fn init_converges_on_a_zero_rhs() {
        let mut s = ScalarState::new(1e-6);
        s.step(Step::Init, [0.0, 0.0, 0.0]);
        assert_eq!(s.status, Status::Converged);
        assert_eq!(s.state().rel_residual(), 0.0);
    }

    #[test]
    fn alpha_breaks_down_on_a_non_positive_curvature() {
        let mut s = ScalarState::new(1e-6);
        s.step(Step::Init, [1.0, 1.0, 1.0]);
        s.step(Step::Alpha, [-1.0, 0.0, 0.0]);
        assert_eq!(s.status, Status::Breakdown);
        assert_eq!(s.scal[slot::ALPHA], 0.0);
        s.step(Step::Alpha, [f64::NAN, 0.0, 0.0]);
        assert_eq!(s.status, Status::Breakdown);
    }

    #[test]
    fn beta_counts_iterations_and_freezes_after_convergence() {
        let mut s = ScalarState::new(0.1);
        s.step(Step::Init, [4.0, 4.0, 4.0]);
        s.step(Step::Alpha, [2.0, 0.0, 0.0]);
        assert_eq!(s.scal[slot::ALPHA], 2.0);
        s.step(Step::Beta, [1.0, 2.0, 0.0]);
        assert_eq!(
            (s.status, s.k, s.scal[slot::BETA]),
            (Status::Running, 1, 0.5)
        );
        s.step(Step::Alpha, [1.0, 0.0, 0.0]);
        s.step(Step::Beta, [0.01, 0.5, 0.0]);
        assert_eq!((s.status, s.k), (Status::Converged, 2));
        // Recorded iterations after convergence change nothing.
        s.step(Step::Alpha, [1.0, 0.0, 0.0]);
        s.step(Step::Beta, [1e-9, 1.0, 0.0]);
        assert_eq!(
            (s.k, s.scal[slot::ALPHA], s.scal[slot::BETA]),
            (2, 0.0, 0.0)
        );
        assert_eq!(s.hist, vec![4.0, 1.0, 0.01]);
    }
}
