//! Common parametrisation of one curve family (nurbs note §6 steps 2–3): Fritsch–Carlson
//! monotone parameter maps and re-approximation onto one shared knot vector.

use crate::fit::{self, EndDerivs, LsqOpts};
use crate::skin::{self, CompatOpts};
use crate::{KnotVector, NurbsCurve3, NurbsError, Point3};

/// Monotone piecewise-cubic Hermite map `φ` through `(x_k, y_k)` (Fritsch & Carlson 1980).
#[derive(Clone, Debug)]
pub(crate) struct MonotoneMap {
    x: Vec<f64>,
    y: Vec<f64>,
    m: Vec<f64>,
}

impl MonotoneMap {
    /// `x` and `y` strictly increasing, at least two points. `periodic`: the end slopes are
    /// shared (the map of a closed curve is C1 across the seam).
    pub(crate) fn new(x: &[f64], y: &[f64], periodic: bool) -> MonotoneMap {
        let n = x.len();
        let d: Vec<f64> = (0..n - 1)
            .map(|k| (y[k + 1] - y[k]) / (x[k + 1] - x[k]))
            .collect();
        let mut m = vec![0.0; n];
        for k in 1..n - 1 {
            m[k] = 0.5 * (d[k - 1] + d[k]);
        }
        if periodic && n > 2 {
            let s = 0.5 * (d[0] + d[n - 2]);
            m[0] = s;
            m[n - 1] = s;
        } else {
            m[0] = d[0];
            m[n - 1] = d[n - 2];
        }
        // Fritsch–Carlson limiter: (α, β) inside the circle of radius 3.
        for k in 0..n - 1 {
            let a = m[k] / d[k];
            let b = m[k + 1] / d[k];
            let r = a * a + b * b;
            if r > 9.0 {
                let tau = 3.0 / r.sqrt();
                m[k] = tau * a * d[k];
                m[k + 1] = tau * b * d[k];
            }
        }
        if periodic && n > 2 {
            // Shrinking one slope keeps (α, β) inside the circle.
            let s = m[0].min(m[n - 1]);
            m[0] = s;
            m[n - 1] = s;
        }
        MonotoneMap {
            x: x.to_vec(),
            y: y.to_vec(),
            m,
        }
    }

    fn span(&self, t: f64) -> usize {
        let n = self.x.len();
        match self.x[1..n - 1].iter().position(|&xk| t < xk) {
            Some(k) => k,
            None => n - 2,
        }
    }

    /// `(φ(t), φ'(t))`.
    pub(crate) fn eval(&self, t: f64) -> (f64, f64) {
        let k = self.span(t);
        let h = self.x[k + 1] - self.x[k];
        let s = (t - self.x[k]) / h;
        let (y0, y1, m0, m1) = (self.y[k], self.y[k + 1], self.m[k] * h, self.m[k + 1] * h);
        let s2 = s * s;
        let s3 = s2 * s;
        let h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
        let h10 = s3 - 2.0 * s2 + s;
        let h01 = -2.0 * s3 + 3.0 * s2;
        let h11 = s3 - s2;
        let v = h00 * y0 + h10 * m0 + h01 * y1 + h11 * m1;
        let d00 = 6.0 * s2 - 6.0 * s;
        let d10 = 3.0 * s2 - 4.0 * s + 1.0;
        let d01 = -6.0 * s2 + 6.0 * s;
        let d11 = 3.0 * s2 - 2.0 * s;
        let dv = (d00 * y0 + d10 * m0 + d01 * y1 + d11 * m1) / h;
        // Hit the data exactly at the nodes.
        if s <= 0.0 {
            return (y0, dv);
        }
        (v, dv)
    }

    /// `φ⁻¹(y)` by bisection (φ is monotone).
    pub(crate) fn inverse(&self, y: f64) -> f64 {
        let n = self.x.len();
        let (mut lo, mut hi) = (self.x[0], self.x[n - 1]);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if mid <= lo || mid >= hi {
                break;
            }
            if self.eval(mid).0 < y {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }
}

/// One family with a common parametrisation.
#[derive(Clone, Debug)]
pub(crate) struct Family {
    /// Compatible curves (same degree, bit-identical knots, domain `[0, 1]`), non-rational.
    pub(crate) curves: Vec<NurbsCurve3>,
    /// Parameter map of each curve (`None`: the identity).
    pub(crate) maps: Vec<Option<MonotoneMap>>,
}

/// Crossing parameters this close to the common ones count as common already.
const SAME_PARAM: f64 = 1e-12;

/// Merge distance of anchor breakpoints (nodes, corners) on `[0, 1]`.
const BREAK_TOL: f64 = 1e-9;

/// Share of `fit_tol` for the reparametrisation.
const SHARE: f64 = 0.25;

/// LSQ weight of the crossing nodes (they are interpolated to about `1 / weight` of the
/// residual, so the crossings do not slip along the curve).
const NODE_WEIGHT: f64 = 1e4;

/// Orthogonality criterion of the foot-point Newton iterations.
const FOOT_ANGULAR: f64 = 1e-12;

/// Soft breakpoints closer than this share of the smallest mean source span merge.
const CLUSTER: f64 = 0.25;

/// A breakpoint of the shared knot vector.
#[derive(Clone, Copy, Debug)]
struct Break {
    t: f64,
    mult: usize,
    node: bool,
}

/// Brings a family onto the common crossing parameters `common` (strictly increasing from 0
/// to 1; `cross[i]` has the same length).
///
/// - Every crossing already within 1e-12 of `common` and no rational curve: exact
///   [`skin::make_compatible`] (maps are the identity).
/// - Otherwise every curve `c_i` is replaced by a non-rational degree-`p` fit of `c_i ∘ φ_i`
///   (`φ_i`: the Fritsch–Carlson map `common → cross[i]`, `p = max(3, degrees)`), all on
///   **one** knot vector, so the family is compatible by construction:
///   - anchors: the common parameters (multiplicity `p − 1`, φ is C1 there) and every C0
///     joint of an input mapped through `φ_i⁻¹` (multiplicity `p`);
///   - the other interior input knots mapped through `φ_i⁻¹`, clustered across the family
///     (neighbours closer than a quarter of the smallest mean source span merge to their
///     mean, multiplicity = the largest), so each input joint has a knot nearby;
///   - uniform simple knots splitting every interval, refined per interval (from the
///     O(h^p) rate, conservative for the misplaced joints) until every curve is within `fit_tol / 4` there.
///
///   Each fit is a least-squares fit of `p + 3` samples `c(φ(t))` per span with the end
///   points and end derivatives `c'(φ)·φ'` exact (closed curves stay C1 at the seam) and the
///   crossing nodes weighted by [`NODE_WEIGHT`]. The error is the distance from the fit to
///   `c` at the span midpoints (local foot points) and the parametric distance at the nodes.
pub(crate) fn family(
    curves: &[NurbsCurve3],
    cross: &[Vec<f64>],
    common: &[f64],
    closed: bool,
    o: &CompatOpts,
) -> Result<Family, NurbsError> {
    let same = cross.iter().all(|row| {
        row.iter()
            .zip(common)
            .all(|(a, b)| (a - b).abs() <= SAME_PARAM)
    });
    let rational = curves.iter().any(NurbsCurve3::is_rational);
    if same && !rational {
        let c = skin::make_compatible(curves, o)?;
        return Ok(Family {
            curves: c.curves,
            maps: vec![None; curves.len()],
        });
    }
    let maps: Vec<MonotoneMap> = cross
        .iter()
        .map(|row| MonotoneMap::new(common, row, closed))
        .collect();
    let p = curves
        .iter()
        .map(NurbsCurve3::degree)
        .max()
        .unwrap_or(3)
        .max(3);
    let breaks = breakpoints(curves, &maps, common, p);
    let mut bp = vec![0.0];
    bp.extend(breaks.iter().map(|b| b.t));
    bp.push(1.0);
    let n_int = bp.len() - 1;
    let mut sub = vec![1usize; n_int];
    let target = SHARE * o.fit_tol;
    let per = p + 3;
    let mut achieved = f64::INFINITY;
    for _round in 0..16 {
        let mut knots = vec![0.0; p + 1];
        for k in 0..n_int {
            let (a, b) = (bp[k], bp[k + 1]);
            for s in 1..sub[k] {
                knots.push(a + (b - a) * (s as f64 / sub[k] as f64));
            }
            if k + 1 < n_int {
                knots.extend(std::iter::repeat_n(bp[k + 1], breaks[k].mult));
            }
        }
        knots.extend(std::iter::repeat_n(1.0, p + 1));
        let n_poles = knots.len() - p - 1;
        if n_poles > o.max_poles {
            return Err(NurbsError::TooManyPoles {
                needed: n_poles,
                limit: o.max_poles,
            });
        }
        let kv = KnotVector::new(knots)?;
        let mut params = Vec::new();
        let mut weights = Vec::new();
        let mut checks: Vec<(usize, f64)> = Vec::new();
        for k in 0..n_int {
            let (a, b) = (bp[k], bp[k + 1]);
            let n = sub[k] * per;
            for s in 0..n {
                params.push(a + (b - a) * (s as f64 / n as f64));
                let node = s == 0 && k > 0 && breaks[k - 1].node;
                weights.push(if node { NODE_WEIGHT } else { 1.0 });
                if s % 2 == 0 {
                    checks.push((k, a + (b - a) * ((s as f64 + 0.5) / n as f64)));
                }
            }
        }
        params.push(1.0);
        weights.push(1.0);
        let mut err = vec![0.0f64; n_int];
        let mut fits = Vec::with_capacity(curves.len());
        for (c, phi) in curves.iter().zip(&maps) {
            let src = |t: f64| c.eval(phi.eval(t).0);
            let d = |t: f64| {
                let (s, ds) = phi.eval(t);
                c.derivs(s, 1)[1] * ds
            };
            let pts: Vec<Point3> = params.iter().map(|&t| src(t)).collect();
            let fit = fit::approximate_lsq(
                &pts,
                &LsqOpts {
                    degree: p,
                    knots: kv.clone(),
                    params: params.clone(),
                    fix_ends: true,
                    ends: EndDerivs {
                        start: Some(d(0.0)),
                        end: Some(d(1.0)),
                        ..EndDerivs::default()
                    },
                    data_weights: Some(weights.clone()),
                },
            )?
            .curve;
            for &(k, t) in &checks {
                // The parametric distance bounds the geometric one; project only when it is
                // above the target.
                let (s, _) = phi.eval(t);
                let q = fit.eval(t);
                let mut dist = (q - c.eval(s)).length();
                if dist > target {
                    dist = c.newton_foot(q, s, FOOT_ANGULAR, 12).1;
                }
                err[k] = err[k].max(dist);
            }
            for k in 1..n_int {
                if breaks[k - 1].node {
                    err[k] = err[k].max((fit.eval(bp[k]) - src(bp[k])).length());
                }
            }
            fits.push(fit);
        }
        achieved = err.iter().fold(0.0f64, |a, &b| a.max(b));
        if achieved <= target {
            return Ok(Family {
                curves: fits,
                maps: maps.into_iter().map(Some).collect(),
            });
        }
        for k in 0..n_int {
            if err[k] > target {
                // Misplaced input joints make the rate closer to h^p than h^{p+1}.
                let grow = (err[k] / target).powf(1.0 / p as f64) * 1.25;
                let next = ((sub[k] as f64) * grow.clamp(1.25, 4.0)).ceil() as usize;
                sub[k] = next.max(sub[k] + 1);
            }
        }
    }
    Err(NurbsError::ToleranceNotMet {
        tol: target,
        achieved,
    })
}

/// Interior breakpoints of the shared knot vector (sorted, see [`family`]).
fn breakpoints(
    curves: &[NurbsCurve3],
    maps: &[MonotoneMap],
    common: &[f64],
    p: usize,
) -> Vec<Break> {
    let mut anchors: Vec<Break> = common[1..common.len() - 1]
        .iter()
        .map(|&t| Break {
            t,
            mult: p - 1,
            node: true,
        })
        .collect();
    let mut soft: Vec<(f64, usize)> = Vec::new();
    let mut min_span = f64::INFINITY;
    for (c, phi) in curves.iter().zip(maps) {
        let (ks, ms) = c.knots().to_knots_mults(0.0);
        min_span = min_span.min(1.0 / (ks.len().max(2) - 1) as f64);
        for k in 1..ks.len().saturating_sub(1) {
            // Elevation to degree p raises every multiplicity by p − degree.
            let m = (ms[k] + p - c.degree()).min(p);
            let t = phi.inverse(ks[k]);
            if t <= BREAK_TOL || t >= 1.0 - BREAK_TOL {
                continue;
            }
            if m >= p {
                anchors.push(Break {
                    t,
                    mult: m,
                    node: false,
                });
            } else {
                soft.push((t, m));
            }
        }
    }
    // Anchors: merge within BREAK_TOL; a node keeps its exact value.
    anchors.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut fixed: Vec<Break> = Vec::new();
    for b in anchors {
        match fixed.last_mut() {
            Some(last) if b.t - last.t <= BREAK_TOL => {
                last.mult = last.mult.max(b.mult);
                if b.node {
                    last.t = b.t;
                    last.node = true;
                }
            }
            _ => fixed.push(b),
        }
    }
    // Soft knots: greedy clusters, absorbed by a nearby anchor or a domain end.
    let w = CLUSTER * min_span;
    soft.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = fixed.clone();
    let mut i = 0;
    while i < soft.len() {
        let start = soft[i].0;
        let (mut sum, mut n, mut m) = (0.0, 0usize, 0usize);
        while i < soft.len() && soft[i].0 - start <= w {
            sum += soft[i].0;
            n += 1;
            m = m.max(soft[i].1);
            i += 1;
        }
        let t = sum / n as f64;
        if t <= w || t >= 1.0 - w {
            continue;
        }
        if let Some(k) = fixed.iter().position(|b| (b.t - t).abs() <= w) {
            out[k].mult = out[k].mult.max(m);
        } else {
            out.push(Break {
                t,
                mult: m,
                node: false,
            });
        }
    }
    out.sort_by(|a, b| a.t.total_cmp(&b.t));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monotone_map_hits_nodes_and_stays_monotone() {
        let x = [0.0, 0.2, 0.5, 0.6, 1.0];
        let y = [0.0, 0.01, 0.7, 0.71, 1.0];
        let f = MonotoneMap::new(&x, &y, false);
        for (a, b) in x.iter().zip(&y) {
            assert!((f.eval(*a).0 - b).abs() < 1e-15);
        }
        let mut last = -1.0;
        for k in 0..=1000 {
            let (v, d) = f.eval(k as f64 / 1000.0);
            assert!(v >= last && d >= 0.0, "{k}: {v} {d}");
            last = v;
        }
        for t in [0.05, 0.3, 0.55, 0.9] {
            assert!((f.inverse(f.eval(t).0) - t).abs() < 1e-12);
        }
        let g = MonotoneMap::new(&x, &y, true);
        assert!((g.eval(0.0).1 - g.eval(1.0).1).abs() < 1e-15);
    }
}
