//! Band search: every eigenvalue in `[lo, hi]`, verified with Sturm counts (spectrum slicing).
//!
//! The Sturm count `κ(τ)` (from the inertia of `K − τB`) gives the number of eigenvalues
//! between two shifts exactly. The band is split at shift points with known `κ`; the lowest
//! interval whose found count is below its Sturm count gets a Lanczos run from one of its ends
//! (an end already factored, otherwise its lower end), deflated against everything found so
//! far. If the interval is still incomplete, a new shift is placed between the last value found
//! and the next Ritz value, which splits it. Only one factorisation made here is alive at a
//! time.

use amg_jobs::JobCtx;

use super::krylov::{self, Locked, Pair, Problem, Side, Stats};
use super::{EigenMode, LanczosOpts, ShiftInvert};
use crate::sparse::Inertia;
use crate::{ComputeError, ComputeResult};

/// The requested band.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Band {
    pub(crate) lo: f64,
    pub(crate) hi: f64,
    pub(crate) max: usize,
}

/// What the search could verify.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct BandInfo {
    pub(crate) sturm_checked: bool,
    pub(crate) count: Option<u32>,
    pub(crate) truncated: bool,
}

type Reshift<'r> = &'r mut dyn FnMut(f64) -> ComputeResult<Box<dyn ShiftInvert>>;

/// A factorisation at the (possibly nudged) shift, with its inertia.
type Factored = (f64, Box<dyn ShiftInvert>, Inertia);

/// Number of eigenvalues below τ, up to a constant: the negative pivots of `K − τB` for
/// vibration (B positive definite). For buckling (K positive definite) the negative pivots
/// count the eigenvalues between 0 and τ, so `κ = ±neg` by the sign of τ.
fn kappa(mode: EigenMode, tau: f64, inertia: Inertia) -> i64 {
    let neg = i64::try_from(inertia.negative).unwrap_or(i64::MAX);
    match mode {
        EigenMode::Vibration => neg,
        EigenMode::Buckling if tau > 0.0 => neg,
        EigenMode::Buckling if tau < 0.0 => -neg,
        EigenMode::Buckling => 0,
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-14 * a.abs().max(b.abs())
}

/// A factorisation at (about) τ with no zero pivot: τ is moved by a tiny relative step in
/// `dir` when it hits an eigenvalue. `Ok(None)` when the callback reports no inertia.
fn factor_at(
    reshift: &mut Reshift<'_>,
    tau: f64,
    dir: f64,
    scale: f64,
) -> ComputeResult<Option<Factored>> {
    let mut t = tau;
    let mut step = 1e-10 * scale;
    for _ in 0..4 {
        match reshift(t) {
            Ok(f) => match f.inertia() {
                None => return Ok(None),
                Some(i) if i.zero == 0 => return Ok(Some((t, f, i))),
                Some(_) => {}
            },
            Err(ComputeError::Singular { .. }) => {}
            Err(e) => return Err(e),
        }
        t = tau + dir * step;
        step *= 100.0;
    }
    Err(ComputeError::Singular { row: 0 })
}

/// Values per Lanczos run of the band search.
fn run_cap(opts: &LanczosOpts) -> usize {
    opts.subspace
        .map_or(16, |m| ((m as usize).saturating_sub(10) / 2).max(1))
}

#[allow(
    clippy::too_many_lines,
    reason = "one loop over the interval list; splitting it hides the invariant"
)]
pub(crate) fn search(
    prob: &Problem<'_>,
    op: &mut dyn ShiftInvert,
    reshift: Option<Reshift<'_>>,
    band: Band,
    opts: &LanczosOpts,
    stats: &mut Stats,
    ctx: &JobCtx,
) -> ComputeResult<(Vec<Pair>, BandInfo)> {
    let sigma0 = op.shift();
    let op_inertia = op.inertia().filter(|i| i.zero == 0);
    let (Some(mut reshift), Some(_)) = (reshift, op_inertia) else {
        return fallback(prob, op, band, opts, stats, ctx);
    };
    let mode = prob.mode;
    let scale = band.lo.abs().max(band.hi.abs()).max(band.hi - band.lo);
    let scale = if scale > 0.0 { scale } else { 1.0 };

    // Sturm counts at the band ends; the lower end's factorisation is kept for the first run.
    let mut points: Vec<(f64, i64)> = Vec::new();
    let mut cur: Option<(f64, Box<dyn ShiftInvert>)> = None;
    let user_kappa = op_inertia.map(|i| kappa(mode, sigma0, i));
    for (end, dir) in [(band.hi, 1.0), (band.lo, -1.0)] {
        if let (true, Some(k0)) = (close(sigma0, end), user_kappa) {
            points.push((sigma0, k0));
            continue;
        }
        let Some((t, f, i)) = factor_at(&mut reshift, end, dir, scale)? else {
            return fallback(prob, op, band, opts, stats, ctx);
        };
        points.push((t, kappa(mode, t, i)));
        if dir < 0.0 {
            cur = Some((t, f));
        }
    }
    points.reverse();
    let (lo, hi) = (points[0].0, points[1].0);
    if let Some(k0) = user_kappa
        && sigma0 > lo
        && sigma0 < hi
        && !close(sigma0, lo)
        && !close(sigma0, hi)
    {
        points.insert(1, (sigma0, k0));
    }
    let total = usize::try_from(points[points.len() - 1].1 - points[0].1).unwrap_or(0);
    let target = total.min(band.max);
    let mut info = BandInfo {
        sturm_checked: false,
        count: Some(u32::try_from(total).unwrap_or(u32::MAX)),
        truncated: total > band.max,
    };

    let mut found: Vec<Pair> = Vec::new();
    let mut locked = Locked::default();
    let cap = run_cap(opts);
    let max_runs = 16 + 2 * target;
    let mut runs = 0usize;
    let in_range = |l: f64, a: f64, b: f64| l >= a && l < b;
    loop {
        // The lowest incomplete interval.
        let mut verified = 0usize;
        let mut work = None;
        let mut consistent = true;
        for w in points.windows(2) {
            let ((a, ka), (b, kb)) = (w[0], w[1]);
            let c = usize::try_from(kb - ka).unwrap_or(0);
            let f = found.iter().filter(|p| in_range(p.lambda, a, b)).count();
            if f == c {
                verified += c;
                if verified >= target {
                    break;
                }
            } else if f > c {
                consistent = false;
                break;
            } else {
                work = Some((a, b, c, f, verified));
                break;
            }
        }
        if !consistent {
            break;
        }
        let Some((a, b, c, f, below)) = work.filter(|_| verified < target) else {
            info.sturm_checked = true;
            break;
        };
        runs += 1;
        if runs > max_runs {
            break;
        }
        let need = (c - f).min(target.saturating_sub(below)).clamp(1, cap);
        let side;
        let run_op: &mut dyn ShiftInvert = match &mut cur {
            Some((t, f)) if close(*t, a) => {
                side = Side::Above;
                f.as_mut()
            }
            Some((t, f)) if close(*t, b) => {
                side = Side::Below;
                f.as_mut()
            }
            _ if close(sigma0, a) => {
                side = Side::Above;
                &mut *op
            }
            _ if close(sigma0, b) => {
                side = Side::Below;
                &mut *op
            }
            _ => {
                cur = None;
                let Some((t, f, _)) = factor_at(&mut reshift, a, 1.0, scale)? else {
                    break;
                };
                side = Side::Above;
                cur.insert((t, f)).1.as_mut()
            }
        };
        #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
        let sub = ctx.sub(
            found.len() as f32 / target.max(1) as f32,
            (found.len() + need) as f32 / target.max(1) as f32,
        );
        let out = krylov::run(
            prob,
            run_op,
            &locked,
            side,
            &opts.cfg(need, runs as u64),
            None,
            stats,
            &sub,
        )?;
        for p in out.pairs {
            if p.lambda >= lo && p.lambda <= hi {
                locked.push(&p.x, &p.px);
                found.push(p);
            }
        }
        let f = found.iter().filter(|p| in_range(p.lambda, a, b)).count();
        if f >= c {
            continue;
        }
        // Split the interval between the last value found and the next Ritz value.
        let x = match side {
            Side::Above | Side::Nearest => {
                let v = found
                    .iter()
                    .map(|p| p.lambda)
                    .filter(|&l| in_range(l, a, b))
                    .fold(a, f64::max);
                let next = out
                    .ritz
                    .iter()
                    .copied()
                    .filter(|&l| l > v && !close(l, v))
                    .fold(b, f64::min);
                0.5 * (v + next)
            }
            Side::Below => {
                let v = found
                    .iter()
                    .map(|p| p.lambda)
                    .filter(|&l| in_range(l, a, b))
                    .fold(b, f64::min);
                let prev = out
                    .ritz
                    .iter()
                    .copied()
                    .filter(|&l| l < v && !close(l, v))
                    .fold(a, f64::max);
                0.5 * (prev + v)
            }
        };
        let x = if x > a && x < b && !close(x, a) && !close(x, b) {
            x
        } else {
            0.5 * (a + b)
        };
        cur = None;
        let Some((t, f, i)) = factor_at(&mut reshift, x, 1.0, scale)? else {
            break;
        };
        if !(t > a && t < b) {
            break;
        }
        let pos = points.partition_point(|&(p, _)| p < t);
        points.insert(pos, (t, kappa(mode, t, i)));
        cur = Some((t, f));
    }
    drop(cur);
    found.sort_by(|p, q| p.lambda.total_cmp(&q.lambda));
    found.truncate(band.max);
    Ok((found, info))
}

/// Band search without Sturm counts: values nearest σ, doubling the count until they reach
/// past both band ends. Not verified (`sturm_checked` stays false).
fn fallback(
    prob: &Problem<'_>,
    op: &mut dyn ShiftInvert,
    band: Band,
    opts: &LanczosOpts,
    stats: &mut Stats,
    ctx: &JobCtx,
) -> ComputeResult<(Vec<Pair>, BandInfo)> {
    let sigma = op.shift();
    let reach = (band.lo - sigma).abs().max((band.hi - sigma).abs());
    let mut count = band.max.saturating_add(2).min(64).min(prob.n);
    let mut salt = 0;
    loop {
        if count == 0 {
            return Ok((Vec::new(), BandInfo::default()));
        }
        let out = krylov::run(
            prob,
            op,
            &Locked::default(),
            Side::Nearest,
            &opts.cfg(count, 1000 + salt),
            None,
            stats,
            ctx,
        )?;
        let far = out
            .pairs
            .iter()
            .map(|p| (p.lambda - sigma).abs())
            .fold(0.0f64, f64::max);
        let done = out.pairs.len() < count || far > reach || count >= prob.n;
        let mut inside: Vec<Pair> = out
            .pairs
            .into_iter()
            .filter(|p| p.lambda >= band.lo && p.lambda <= band.hi)
            .collect();
        if done || inside.len() > band.max {
            inside.sort_by(|p, q| p.lambda.total_cmp(&q.lambda));
            let truncated = inside.len() > band.max;
            inside.truncate(band.max);
            return Ok((
                inside,
                BandInfo {
                    sturm_checked: false,
                    count: None,
                    truncated,
                },
            ));
        }
        count = (2 * count).min(prob.n);
        salt += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kappa_counts_relative_to_zero_in_buckling() {
        let i = Inertia {
            negative: 3,
            zero: 0,
            positive: 7,
        };
        assert_eq!(kappa(EigenMode::Vibration, -1.0, i), 3);
        assert_eq!(kappa(EigenMode::Buckling, 2.0, i), 3);
        assert_eq!(kappa(EigenMode::Buckling, -2.0, i), -3);
        assert_eq!(kappa(EigenMode::Buckling, 0.0, i), 0);
    }
}
