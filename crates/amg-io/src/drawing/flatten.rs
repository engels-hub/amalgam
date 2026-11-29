//! Polylines for the curves a format cannot hold.

use amg_core::{Point2, Vec2};
use amg_sketch::geom::{BSpline2, EllipseArc2};

use super::invalid;
use crate::error::IoError;

/// Upper bound on the points of one curve (a 1e4 mm ellipse at 5e-4 mm needs about 2e4).
const MAX_POINTS: usize = 2_000_000;
/// Upper bound on the halvings of one Bézier piece.
const MAX_DEPTH: u32 = 48;
/// Derivative samples per knot span when looking for extrema.
const EXTREMA_SAMPLES: u32 = 64;

/// Points of `e` from its start to its end, within `tol` mm of the curve.
pub(super) fn ellipse(e: &EllipseArc2, tol: f64) -> Result<Vec<Point2>, IoError> {
    let span = e.span();
    // A chord over a parameter step `h` is at most `max|P''| h² / 8` from the curve, and
    // `|P''| <= max(a, b)`.
    let radius = e.semi_major().max(e.minor_radius);
    let step = (8.0 * tol / radius).sqrt().min(std::f64::consts::PI / 8.0);
    let n = (span / step).ceil().max(1.0);
    if !(n.is_finite() && n < MAX_POINTS as f64) {
        return Err(too_many());
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "1 <= n < MAX_POINTS"
    )]
    let n = n as u32;
    Ok((0..=n)
        .map(|i| e.point_at(e.t0 + e.sign() * span * f64::from(i) / f64::from(n)))
        .collect())
}

/// Points of `b` from its start to its end, within `tol` mm of the curve. Every knot and every
/// parameter in `breaks` is a point of the result.
pub(super) fn spline(b: &BSpline2, breaks: &[f64], tol: f64) -> Result<Vec<Point2>, IoError> {
    let mut cuts: Vec<f64> = b.spans().iter().flat_map(|&(lo, hi)| [lo, hi]).collect();
    cuts.extend_from_slice(breaks);
    cuts.sort_by(f64::total_cmp);
    let eps = 1e-12 * b.span();
    cuts.dedup_by(|x, y| (*x - *y).abs() <= eps);
    let mut out = vec![b.eval(0.0)];
    for w in cuts.windows(2) {
        // One span, so the trimmed spline is a Bézier and lies in the hull of its poles.
        subdivide(&b.trimmed(w[0], w[1]), tol, 0, &mut out)?;
    }
    Ok(out)
}

/// Appends the points after the start of the Bézier `piece`.
fn subdivide(piece: &BSpline2, tol: f64, depth: u32, out: &mut Vec<Point2>) -> Result<(), IoError> {
    let poles = piece.poles();
    let (Some(&a), Some(&z)) = (poles.first(), poles.last()) else {
        return Ok(());
    };
    let flat = poles.iter().all(|&p| distance_to_segment(p, a, z) <= tol);
    if flat || depth >= MAX_DEPTH {
        if out.len() >= MAX_POINTS {
            return Err(too_many());
        }
        out.push(z);
        return Ok(());
    }
    let mid = 0.5 * piece.span();
    subdivide(&piece.trimmed(0.0, mid), tol, depth + 1, out)?;
    subdivide(&piece.trimmed(mid, piece.span()), tol, depth + 1, out)
}

/// The parameters where `x` or `y` of `b` turns around.
pub(super) fn spline_extrema(b: &BSpline2) -> Vec<f64> {
    let mut out = Vec::new();
    for (lo, hi) in b.spans() {
        for axis in [Vec2::X, Vec2::Y] {
            let slope = |t: f64| b.derivative(t).dot(axis);
            let (mut t_prev, mut g_prev) = (lo, slope(lo));
            for i in 1..=EXTREMA_SAMPLES {
                let t = lo + (hi - lo) * f64::from(i) / f64::from(EXTREMA_SAMPLES);
                let g = slope(t);
                if g_prev * g < 0.0 {
                    let (mut l, mut h) = (t_prev, t);
                    for _ in 0..60 {
                        let m = 0.5 * (l + h);
                        if (slope(m) < 0.0) == (g_prev < 0.0) {
                            l = m;
                        } else {
                            h = m;
                        }
                    }
                    out.push(0.5 * (l + h));
                }
                // A sample exactly on an extremum.
                if g == 0.0 {
                    out.push(t);
                }
                (t_prev, g_prev) = (t, g);
            }
        }
    }
    out
}

fn distance_to_segment(p: Point2, a: Point2, b: Point2) -> f64 {
    let d = b - a;
    let len2 = d.length_squared();
    let t = if len2 > 0.0 {
        ((p - a).dot(d) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    p.distance(a + d * t)
}

fn too_many() -> IoError {
    invalid("a curve is too large to write as a polyline")
}
