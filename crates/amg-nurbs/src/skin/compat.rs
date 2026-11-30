//! [`make_compatible`]: one degree, one domain, one knot vector (nurbs note §5.2).

use crate::fit::{self, EndDerivs, OntoOpts};
use crate::{CtrlPt, KnotVector, NurbsCurve, NurbsError};

use super::{CompatMethod, CompatOpts, Compatible};

/// Knot-value tolerance of the union on the normalised domain `[0, 1]`.
pub(crate) const KNOT_TOL: f64 = 1e-12;

/// Error-measure floor relative to `fit_tol`: deviations below it are not refined.
const FLOOR: f64 = 0.01;

/// Lowest degree of the approximated path.
const APPROX_MIN_DEGREE: usize = 3;

/// Hoschek corrections per approximation.
const CORRECTIONS: u8 = 1;

/// Makes `curves` compatible: same degree, same (bit-identical) knot vector, domain `[0, 1]`.
///
/// 1. Every curve is elevated to the maximum degree and mapped linearly onto `[0, 1]`.
/// 2. The knot vectors are united (tolerance 1e-12). If the union has at most
///    `exact_pole_limit` poles (default `max(64, 2 × max input poles)`), every curve is refined
///    onto it ([`CompatMethod::Exact`]; rational curves stay rational and exact).
/// 3. Otherwise every curve is re-approximated (non-rational) onto one shared knot vector
///    ([`CompatMethod::Approximated`]) built from the merged knot distribution: neighbouring
///    union knots are averaged in clusters until the pole count fits, so every source knot
///    keeps a target knot nearby. The pole count starts at `min(max input poles, max_poles)`
///    and grows by a quarter (up to the union's own count, where the fit is exact for
///    non-rational inputs) until every curve is within `fit_tol`. The approximated curves
///    are at least cubic (inputs of lower degree are elevated first). End points are interpolated
///    exactly and end tangents are kept (direction and magnitude), so G1 between neighbouring
///    segments survives (note §5.2). A planar input gives a planar output up to rounding
///    (least squares is affine invariant).
///
/// Errors: `Degenerate` for no curves or invalid options (`fit_tol` not finite and positive,
/// `max_poles < 2`); `Degree` if elevation exceeds [`crate::MAX_DEGREE`]; `TooManyPoles` if
/// `max_poles` poles still miss `fit_tol` (`needed` is then `max_poles + 1`, a lower bound).
pub fn make_compatible<P: CtrlPt>(
    curves: &[NurbsCurve<P>],
    o: &CompatOpts,
) -> Result<Compatible<P>, NurbsError> {
    compatible_with(curves, o, None, false)
}

/// [`make_compatible`] with optional explicit end derivatives for the approximated path
/// (`ends[j]` for curve `j`, in units of the normalised parameter) and a switch that forces
/// approximation (loft G1 repair, KH-14).
pub(crate) fn compatible_with<P: CtrlPt>(
    curves: &[NurbsCurve<P>],
    o: &CompatOpts,
    ends: Option<&[EndDerivs<P>]>,
    force_approx: bool,
) -> Result<Compatible<P>, NurbsError> {
    if curves.is_empty() {
        return Err(NurbsError::Degenerate("no curves to make compatible"));
    }
    if !(o.fit_tol.is_finite() && o.fit_tol > 0.0) || o.max_poles < 2 {
        return Err(NurbsError::Degenerate("invalid compatibility options"));
    }
    if ends.is_some_and(|e| e.len() != curves.len()) {
        return Err(NurbsError::Degenerate("one end-derivative set per curve"));
    }
    let p = curves.iter().map(NurbsCurve::degree).max().unwrap_or(1);
    let max_in = curves.iter().map(|c| c.poles().len()).max().unwrap_or(0);
    let mut norm = Vec::with_capacity(curves.len());
    for c in curves {
        let e = c.elevate_degree(p - c.degree())?;
        norm.push(e.reparametrized((0.0, 1.0)));
    }
    let mut union = norm[0].knots().clone();
    for c in &norm[1..] {
        union = union.union(c.knots(), KNOT_TOL);
    }
    let n_union = union.len() - p - 1;
    let limit = o.exact_pole_limit.unwrap_or_else(|| 64.max(2 * max_in));
    if !force_approx && n_union <= limit {
        let mut out = Vec::with_capacity(norm.len());
        for c in &norm {
            let missing = c.knots().missing_from(&union, KNOT_TOL);
            let r = c.refine_knots(&missing)?;
            if r.poles().len() != n_union {
                return Err(NurbsError::Incompatible(
                    "knot refinement did not reach the knot union".to_owned(),
                ));
            }
            // Knots within KNOT_TOL may differ in their last bits: store the union itself so
            // every output has the bit-identical knot vector.
            out.push(NurbsCurve::new_unchecked(
                p,
                union.clone(),
                r.poles().to_vec(),
                r.weights().map(<[f64]>::to_vec),
            ));
        }
        return Ok(Compatible {
            curves: out,
            method: CompatMethod::Exact,
        });
    }
    approximate(&norm, &union, p, max_in, o, ends)
}

/// Approximated path of [`compatible_with`] on the normalised, elevated curves.
fn approximate<P: CtrlPt>(
    norm: &[NurbsCurve<P>],
    union: &KnotVector,
    p: usize,
    max_in: usize,
    o: &CompatOpts,
    ends: Option<&[EndDerivs<P>]>,
) -> Result<Compatible<P>, NurbsError> {
    // Non-rational approximations are at least cubic: quadratics converge too slowly on
    // conics (h³). The sources are elevated first, so their kinks keep full multiplicity.
    let (elevated, union_e);
    let (norm, union, p) = if p < APPROX_MIN_DEGREE {
        let by = APPROX_MIN_DEGREE - p;
        elevated = norm
            .iter()
            .map(|c| c.elevate_degree(by))
            .collect::<Result<Vec<_>, _>>()?;
        let mut u = elevated[0].knots().clone();
        for c in &elevated[1..] {
            u = u.union(c.knots(), KNOT_TOL);
        }
        union_e = u;
        (&elevated[..], &union_e, APPROX_MIN_DEGREE)
    } else {
        (norm, union, p)
    };
    let n_union = union.len() - p - 1;
    // Non-rational inputs are reproduced exactly on the union itself; rational ones may need
    // more poles than that.
    // Prescribed end derivatives also need more poles than the union.
    let prescribed = ends.is_some_and(|e| e.iter().any(|d| !d.is_empty()));
    // End points + end tangents take two poles per end.
    let min_n = (p + 1).max(4);
    let top = if prescribed || norm.iter().any(NurbsCurve::is_rational) {
        o.max_poles
    } else {
        o.max_poles.min(n_union.max(min_n))
    };
    let mut n = max_in.min(top).max(min_n);
    if n > o.max_poles {
        return Err(NurbsError::TooManyPoles {
            needed: n,
            limit: o.max_poles,
        });
    }
    let mut first = 0usize;
    loop {
        let knots = merged_knots(union, p, n);
        let last = match fit_all(norm, p, &knots, o, ends, &mut first) {
            Ok((curves, max_error)) => {
                return Ok(Compatible {
                    curves,
                    method: CompatMethod::Approximated { max_error },
                });
            }
            Err(e @ (NurbsError::ToleranceNotMet { .. } | NurbsError::Singular(_))) => e,
            Err(e) => return Err(e),
        };
        if n >= top {
            return Err(NurbsError::TooManyPoles {
                needed: o.max_poles + 1,
                limit: o.max_poles,
            });
        }
        // Grow by at least a quarter; with a measured error, jump to the count a convergence
        // rate of h^p predicts (+10 %; the asymptotic h^(p+1) undershoots on coarse knots).
        let mut next = n + (n / 4).max(1);
        if let NurbsError::ToleranceNotMet { tol, achieved } = last
            && achieved.is_finite()
            && achieved > tol
        {
            let f = (achieved / tol).powf(1.0 / p as f64);
            let guess = (n as f64 * f * 1.3).ceil();
            if guess.is_finite() && guess > next as f64 {
                next = guess.min(top as f64) as usize;
            }
        }
        n = next.min(top);
    }
}

/// Shared knot vector with `n` poles from the knot union: the closest neighbouring distinct
/// interior knots are replaced by their multiplicity-weighted average (keeping the larger
/// multiplicity; an interior knot closest to an end knot is dropped) until the pole count
/// fits. Every target knot is the average of a cluster of source knots, so the source
/// joints keep a nearby target knot; at `n` = the union's pole count it is the union. Above
/// that count (rational inputs) the largest spans are bisected.
fn merged_knots(union: &KnotVector, p: usize, n: usize) -> KnotVector {
    let (ks, ms) = union.to_knots_mults(KNOT_TOL);
    let (a, b) = (ks[0], ks[ks.len() - 1]);
    let mut inner: Vec<(f64, usize)> = ks[1..ks.len() - 1]
        .iter()
        .copied()
        .zip(ms[1..ms.len() - 1].iter().map(|&m| m.min(p)))
        .collect();
    let want = n.saturating_sub(p + 1);
    let mut count: usize = inner.iter().map(|k| k.1).sum();
    while count > want {
        // Gap list: end – first, interior pairs, last – end (lowest index wins ties).
        let m = inner.len();
        let mut best = (f64::INFINITY, 0usize);
        for g in 0..=m {
            let lo = if g == 0 { a } else { inner[g - 1].0 };
            let hi = if g == m { b } else { inner[g].0 };
            if hi - lo < best.0 {
                best = (hi - lo, g);
            }
        }
        let g = best.1;
        if g == 0 || g == m {
            // Closest to an end: drop (one copy of) that interior knot.
            let i = if g == 0 { 0 } else { m - 1 };
            inner[i].1 -= 1;
            count -= 1;
            if inner[i].1 == 0 {
                inner.remove(i);
            }
        } else {
            let (x, mx) = inner[g - 1];
            let (y, my) = inner[g];
            let mm = mx.max(my);
            let v = (x * mx as f64 + y * my as f64) / (mx + my) as f64;
            count -= mx + my - mm;
            inner[g - 1] = (v, mm);
            inner.remove(g);
        }
    }
    while count < want {
        // More poles than the union has (rational inputs): bisect the largest span.
        let m = inner.len();
        let mut best = (0.0f64, 0usize);
        for g in 0..=m {
            let lo = if g == 0 { a } else { inner[g - 1].0 };
            let hi = if g == m { b } else { inner[g].0 };
            if hi - lo > best.0 {
                best = (hi - lo, g);
            }
        }
        let g = best.1;
        let lo = if g == 0 { a } else { inner[g - 1].0 };
        let hi = if g == m { b } else { inner[g].0 };
        inner.insert(g, (0.5 * (lo + hi), 1));
        count += 1;
    }
    let mut v = Vec::with_capacity(n + p + 1);
    v.extend(std::iter::repeat_n(a, p + 1));
    for (k, m) in inner {
        v.extend(std::iter::repeat_n(k, m));
    }
    v.extend(std::iter::repeat_n(b, p + 1));
    KnotVector::new_unchecked(v)
}

/// Approximates every curve onto `knots`; the outputs share the knot vector bit-identically.
fn fit_all<P: CtrlPt>(
    norm: &[NurbsCurve<P>],
    p: usize,
    knots: &KnotVector,
    o: &CompatOpts,
    ends: Option<&[EndDerivs<P>]>,
    first: &mut usize,
) -> Result<(Vec<NurbsCurve<P>>, f64), NurbsError> {
    let mut out: Vec<Option<NurbsCurve<P>>> = vec![None; norm.len()];
    let mut max_error = 0.0f64;
    // Start with the curve that failed last time (usually the hardest), so a failing pole
    // count is rejected after one fit.
    let m = norm.len();
    for j in (0..m).map(|i| (i + *first) % m) {
        let c = &norm[j];
        let oo = OntoOpts {
            tol: o.fit_tol,
            fix_end_tangents: true,
            ends: ends.map(|e| e[j].clone()).unwrap_or_default(),
            corrections: CORRECTIONS,
        };
        // Prescribed end speeds: start from a parameter map with matching end slopes.
        let speed = |given: Option<P>, t: f64| -> f64 {
            given.map_or(1.0, |d| {
                let natural = c.derivs(t, 1)[1].length();
                if natural > 0.0 {
                    d.length() / natural
                } else {
                    1.0
                }
            })
        };
        let slopes = (speed(oo.ends.start, 0.0), speed(oo.ends.end, 1.0));
        let map = (oo.ends.start.is_some() || oo.ends.end.is_some()).then_some(slopes);
        let f = match fit::onto_knots_mapped(c, p, knots, &oo, map, FLOOR * o.fit_tol) {
            Ok(f) => f,
            Err(e) => {
                *first = j;
                return Err(e);
            }
        };
        max_error = max_error.max(f.max_error);
        let poles = f.curve.poles().to_vec();
        out[j] = Some(NurbsCurve::new_unchecked(p, knots.clone(), poles, None));
    }
    Ok((out.into_iter().flatten().collect(), max_error))
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact expected values")]
mod tests {
    use super::*;
    use crate::{KnotVector, NurbsCurve3, Point3};

    fn cubic(knots: &[f64], pts: &[Point3]) -> NurbsCurve3 {
        NurbsCurve3::new(
            3,
            KnotVector::new(knots.to_vec()).unwrap(),
            pts.to_vec(),
            None,
        )
        .unwrap()
    }

    #[test]
    fn exact_union_shares_bits() {
        let a = cubic(
            &[0., 0., 0., 0., 0.5, 1., 1., 1., 1.],
            &[
                Point3::ZERO,
                Point3::X,
                Point3::new(2., 1., 0.),
                Point3::new(3., 0., 0.),
                Point3::new(4., 0., 1.),
            ],
        );
        let b = NurbsCurve3::new(
            2,
            KnotVector::new(vec![2., 2., 2., 2.25, 4., 4., 4.]).unwrap(),
            vec![
                Point3::Y,
                Point3::new(1., 2., 0.),
                Point3::new(2., 1., 0.),
                Point3::new(3., 3., 0.),
            ],
            None,
        )
        .unwrap();
        let c = make_compatible(&[a, b], &CompatOpts::default()).unwrap();
        assert_eq!(c.method, CompatMethod::Exact);
        assert_eq!(c.curves[0].knots(), c.curves[1].knots());
        assert_eq!(c.curves[0].degree(), 3);
        assert_eq!(c.curves[1].domain(), (0.0, 1.0));
    }

    #[test]
    fn rejects_bad_input() {
        assert!(matches!(
            make_compatible::<Point3>(&[], &CompatOpts::default()),
            Err(NurbsError::Degenerate(_))
        ));
        let a = crate::analytic::line(Point3::ZERO, Point3::X);
        let o = CompatOpts {
            fit_tol: 0.0,
            ..CompatOpts::default()
        };
        assert!(make_compatible(&[a], &o).is_err());
    }
}
