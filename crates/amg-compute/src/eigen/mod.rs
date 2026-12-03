//! Sparse symmetric generalised eigenproblems (CMP-04; design note §6).
//!
//! [`lanczos`]: thick-restart shift-invert block Lanczos with full `B`-orthogonalisation for
//! - vibration, `K φ = λ M φ` with M positive (semi)definite: operator `(K − σM)⁻¹M`, vectors
//!   M-orthonormal;
//! - buckling, `K φ = λ K_G φ` with K positive definite and K_G indefinite: operator
//!   `(K − σK_G)⁻¹K` (σ ≠ 0, Grimes–Lewis–Simon) or `K⁻¹K_G` (σ = 0), vectors K-orthonormal.
//!
//! The factorisation is a callback ([`ShiftInvert`]): S13 plugs in its own (constraints,
//! reuse), or uses [`CholeskyShift`] / [`LdltShift`] on two [`crate::sparse::SymCsr`].
//! [`Which::Band`] finds every eigenvalue in `[lo, hi]`, re-shifting with the `reshift`
//! callback ([`ShiftFactory::reshift`]) and checking the count against Sturm sequences
//! (inertia of `K − τB`).

mod band;
mod dense;
mod krylov;
mod shift;

use amg_jobs::JobCtx;

pub use shift::{CholeskyShift, LdltShift, ShiftFactory, ShiftInvert};

use crate::iter::LinearOperator;
use crate::{ComputeError, ComputeResult};
use krylov::{Locked, Pair, Problem, RunCfg, Side, Stats};

/// The pencil type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EigenMode {
    /// K φ = λ M φ, M SPD (or semidefinite); vectors M-orthonormal.
    Vibration,
    /// K φ = λ K_G φ, K SPD, K_G indefinite; vectors K-orthonormal.
    Buckling,
}

/// Which eigenvalues to compute.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Which {
    /// The `count` eigenvalues nearest the shift σ of the [`ShiftInvert`] passed in.
    Nearest {
        /// How many.
        count: u32,
    },
    /// Every eigenvalue in `[lo, hi]`, at most `max` (then the `max` lowest, and
    /// [`EigenResult::truncated`] is set). Checked with Sturm counts when the factorisations
    /// report [`ShiftInvert::inertia`] and a `reshift` callback is given.
    Band {
        /// Lower end.
        lo: f64,
        /// Upper end.
        hi: f64,
        /// Most values returned.
        max: u32,
    },
}

/// Options of [`lanczos`].
#[derive(Clone, Copy, Debug)]
pub struct LanczosOpts {
    /// The pencil type.
    pub mode: EigenMode,
    /// Which eigenvalues.
    pub which: Which,
    /// Convergence: `‖C·x − θ·x‖ ≤ tol·|θ|` for the transformed operator `C` (ARPACK's test).
    /// Default `1e-10`.
    pub tol: f64,
    /// Basis size per run; default `max(2·count + 10, 30)` (raised to `count + 2·block`).
    pub subspace: Option<u32>,
    /// Restarts per run before [`ComputeError::NotConverged`]. Default 50.
    pub max_restarts: u32,
    /// Seed of the random start block (results are deterministic for a seed).
    pub seed: u64,
    /// Vectors per block step (one blocked solve of this width each); default 1. Measured on
    /// the CMP-04 problems, single-vector steps need the fewest solves (about 36 for 8–10
    /// modes against 54–228 for blocks of 2–6); multiple eigenvalues are recovered by the
    /// probe run of [`Which::Nearest`] and by the Sturm counts of [`Which::Band`].
    pub block: Option<u32>,
}

impl LanczosOpts {
    /// Defaults for `mode` and `which`.
    pub fn new(mode: EigenMode, which: Which) -> Self {
        Self {
            mode,
            which,
            tol: 1e-10,
            subspace: None,
            max_restarts: 50,
            seed: 0x00C0_FFEE,
            block: None,
        }
    }

    fn cfg(&self, count: usize, seed_salt: u64) -> RunCfg {
        let block = self.block.map_or(1, |b| b.max(1) as usize);
        let subspace = self
            .subspace
            .map_or((2 * count + 10).max(30), |m| m as usize);
        RunCfg {
            count,
            subspace,
            block,
            tol: self.tol,
            max_restarts: self.max_restarts,
            seed: self.seed ^ seed_salt.wrapping_mul(0x9E37_79B9_7F4A_7C15),
        }
    }
}

/// Eigenpairs from [`lanczos`].
#[derive(Clone, Debug)]
pub struct EigenResult {
    /// Eigenvalues (Rayleigh quotients), ascending.
    pub values: Vec<f64>,
    /// `n × values.len()`, column-major; M-orthonormal (vibration) or K-orthonormal
    /// (buckling).
    pub vectors: Vec<f64>,
    /// `‖Kφ − λBφ‖ / (|λ|·‖Bφ‖ + ‖Kφ‖)` per value.
    pub residuals: Vec<f64>,
    /// Restarts over all runs.
    pub restarts: u32,
    /// Single-vector solves with `K − σB` (a blocked solve of `k` columns counts `k`).
    pub solves: u32,
    /// Band mode: the Sturm count in `[lo, hi]` matched the number found (with `truncated`, all
    /// values below the last one returned were found).
    pub sturm_checked: bool,
    /// Band mode with Sturm counts: the number of eigenvalues in `[lo, hi]`.
    pub band_count: Option<u32>,
    /// Band mode: there were more than `max` values in the band; the `max` lowest are returned.
    pub truncated: bool,
}

impl EigenResult {
    /// Eigenvector `i` (`n` entries).
    ///
    /// # Panics
    /// If `i >= values.len()`.
    pub fn vector(&self, i: usize) -> &[f64] {
        let n = self.vectors.len() / self.values.len();
        &self.vectors[i * n..(i + 1) * n]
    }

    /// Number of eigenpairs.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// True when no eigenpair was returned.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

/// Eigenpairs of `K φ = λ B φ`; `b` is M (vibration) or K_G (buckling).
///
/// `op` solves with `K − σB`; [`Which::Nearest`] returns the values nearest its σ. Band mode
/// needs [`ShiftInvert::inertia`] and the `reshift` callback, which factors `K − τB` at the band
/// ends and at new shifts inside the band (each factorisation is dropped before the next one
/// is made); without them the band is searched from `op` alone and `sturm_checked` is false.
///
/// Progress goes to `ctx`; cancellation is checked between blocked solves (and inside the
/// factorisations of `reshift`).
///
/// # Errors
/// [`ComputeError::Shape`] for mismatched sizes or invalid options;
/// [`ComputeError::NotConverged`] after `max_restarts` restarts; errors of `op` and `reshift`;
/// [`ComputeError::Cancelled`].
pub fn lanczos(
    k: &dyn LinearOperator,
    b: &dyn LinearOperator,
    op: &mut dyn ShiftInvert,
    reshift: Option<&mut dyn FnMut(f64) -> ComputeResult<Box<dyn ShiftInvert>>>,
    opts: &LanczosOpts,
    ctx: &JobCtx,
) -> ComputeResult<EigenResult> {
    let n = k.dim();
    if b.dim() != n {
        return Err(ComputeError::Shape(format!(
            "K is {n}×{n} but B is {0}×{0}",
            b.dim()
        )));
    }
    if !(opts.tol.is_finite() && opts.tol > 0.0) {
        return Err(ComputeError::Shape(format!(
            "tolerance must be positive, got {}",
            opts.tol
        )));
    }
    let prob = Problem {
        k,
        b,
        mode: opts.mode,
        n,
    };
    let mut stats = Stats::default();
    let (pairs, band) = match opts.which {
        Which::Nearest { count } => {
            let count = count as usize;
            if count > n {
                return Err(ComputeError::Shape(format!(
                    "{count} eigenvalues requested of a {n}×{n} pencil"
                )));
            }
            let pairs = nearest(&prob, op, count, opts, &mut stats, ctx)?;
            (pairs, band::BandInfo::default())
        }
        Which::Band { lo, hi, max } => {
            if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
                return Err(ComputeError::Shape(format!("invalid band [{lo}, {hi}]")));
            }
            band::search(
                &prob,
                op,
                reshift,
                band::Band {
                    lo,
                    hi,
                    max: max as usize,
                },
                opts,
                &mut stats,
                ctx,
            )?
        }
    };
    ctx.checkpoint()?;
    let mut res = finish(&prob, pairs);
    res.restarts = stats.restarts;
    res.solves = stats.solves;
    res.sturm_checked = band.sturm_checked;
    res.band_count = band.count;
    res.truncated = band.truncated;
    Ok(res)
}

/// Convergence tolerance of the multiplicity probe's first look. Measured (CMP-04 log): 1e-2
/// adds 7–13 solves to an 8-mode run, 1e-4 about 20. A probe Ritz value nearer σ than the
/// farthest pair proves a missed eigenvalue (Ritz values interlace), so the loose look can only
/// err when its extreme Ritz value has not yet separated from the next one; values within
/// `2·PROBE_TOL` of the boundary get the full-tolerance run.
const PROBE_TOL: f64 = 1e-2;

/// The `count` eigenpairs nearest σ, with a multiplicity probe.
///
/// A single Krylov sequence sees only one vector of each eigenspace in exact arithmetic, so a
/// copy of a multiple eigenvalue can still be missing when the run converges. The probe locks
/// the converged pairs and runs again from a fresh random vector in their complement: the
/// pair it converges is the nearest eigenvalue not yet found. If that is nearer σ than the
/// farthest pair found, it replaces it and the probe repeats. The probe first converges only
/// to `PROBE_TOL` (enough to see on which side of the farthest pair it lies) and is repeated at
/// the full tolerance only when it found a nearer value.
fn nearest(
    prob: &Problem<'_>,
    op: &mut dyn ShiftInvert,
    count: usize,
    opts: &LanczosOpts,
    stats: &mut Stats,
    ctx: &JobCtx,
) -> ComputeResult<Vec<Pair>> {
    let sigma = op.shift();
    let main = ctx.sub(0.0, 0.8);
    let mut pairs = krylov::run(
        prob,
        op,
        &Locked::default(),
        Side::Nearest,
        &opts.cfg(count, 0),
        None,
        stats,
        &main,
    )?
    .pairs;
    if pairs.len() < count || count >= prob.n {
        return Ok(pairs);
    }
    let dist = |p: &Pair| (p.lambda - sigma).abs();
    let probe_run = |locked: &Locked,
                     tol: f64,
                     salt: u64,
                     start: Option<&[f64]>,
                     op: &mut dyn ShiftInvert,
                     stats: &mut Stats|
     -> ComputeResult<Option<Pair>> {
        let mut cfg = opts.cfg(1, salt);
        cfg.block = 1;
        cfg.tol = tol;
        let sub = ctx.sub(0.8, 1.0);
        Ok(
            krylov::run(prob, op, locked, Side::Nearest, &cfg, start, stats, &sub)?
                .pairs
                .into_iter()
                .next(),
        )
    };
    let probe_tol = opts.tol.max(PROBE_TOL);
    for probe in 1..=count as u64 {
        let mut locked = Locked::default();
        for p in &pairs {
            locked.push(&p.x, &p.px);
        }
        let (worst, far) = pairs
            .iter()
            .enumerate()
            .map(|(i, p)| (i, dist(p)))
            .fold((0, f64::NEG_INFINITY), |a, b| if b.1 > a.1 { b } else { a });
        // A cheap look first; the transformed residual bound puts the eigenvalue within about
        // `probe_tol` (relative) of the probe's value.
        let Some(look) = probe_run(&locked, probe_tol, probe, None, op, stats)? else {
            break;
        };
        if dist(&look) >= far * (1.0 + 2.0 * probe_tol) {
            break;
        }
        // Converge it fully, starting from the probe's vector.
        let Some(new) = probe_run(&locked, opts.tol, probe + 1000, Some(&look.x), op, stats)?
        else {
            break;
        };
        if dist(&new) >= far * (1.0 - 1e-12) {
            break;
        }
        pairs[worst] = new;
    }
    Ok(pairs)
}

/// Rayleigh quotients and true residuals; sorted ascending.
fn finish(prob: &Problem<'_>, mut pairs: Vec<Pair>) -> EigenResult {
    let n = prob.n;
    let mut kx = vec![0.0; n];
    let mut bx = vec![0.0; n];
    let mut rows: Vec<(f64, f64, Vec<f64>)> = Vec::with_capacity(pairs.len());
    for p in pairs.drain(..) {
        prob.k.apply(&p.x, &mut kx);
        prob.b.apply(&p.x, &mut bx);
        let xbx = dense::dot(&p.x, &bx);
        let lambda = if xbx == 0.0 {
            p.lambda
        } else {
            dense::dot(&p.x, &kx) / xbx
        };
        let r: Vec<f64> = kx.iter().zip(&bx).map(|(a, c)| a - lambda * c).collect();
        let scale = lambda.abs() * dense::norm(&bx) + dense::norm(&kx);
        let resid = if scale > 0.0 {
            dense::norm(&r) / scale
        } else {
            0.0
        };
        rows.push((lambda, resid, p.x));
    }
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = EigenResult {
        values: Vec::with_capacity(rows.len()),
        vectors: Vec::with_capacity(rows.len() * n),
        residuals: Vec::with_capacity(rows.len()),
        restarts: 0,
        solves: 0,
        sturm_checked: false,
        band_count: None,
        truncated: false,
    };
    for (l, r, x) in rows {
        out.values.push(l);
        out.residuals.push(r);
        out.vectors.extend_from_slice(&x);
    }
    out
}
