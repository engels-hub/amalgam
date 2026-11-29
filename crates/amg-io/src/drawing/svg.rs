//! Hand-written SVG.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt::Write as _;
use std::path::PathBuf;

use amg_core::{Aabb2, Point2};
use amg_sketch::geom::{BSpline2, Curve2, EllipseArc2};

use super::{Drawing2d, FLATTEN_TOL_MM, Layer, flatten, invalid, unique_name};
use crate::endpoint::Sink;
use crate::error::IoError;

/// Stroke width, mm. Half of it pads the `viewBox`.
const STROKE_MM: f64 = 0.1;
/// Curves whose ends are this close, mm, are joined into one subpath.
const JOIN_MM: f64 = 1e-6;

/// Writes `d` as an SVG 1.1 file in mm (whatever [`Drawing2d::unit`] says): `width` and `height`
/// in mm, a `viewBox` in the same numbers, and y flipped, so SVG `(x, y)` is drawing `(x, -y)`.
///
/// Each layer is a `<g id>`; each run of curves that continue one another is one `<path>`, closed
/// with `Z` when it returns to its start. Circles and ellipses are `A` arcs, non-rational
/// B-splines of degree up to 3 are exact Béziers, all other splines (and conics) are polylines
/// within 1e-3 mm.
///
/// # Errors
/// [`IoError::InvalidScene`] for an empty drawing or a degenerate curve, [`IoError::Write`] if
/// the sink fails (an existing target file is then left untouched).
pub fn write_svg(d: &Drawing2d, dst: Sink<'_>) -> Result<(), IoError> {
    d.validate()?;
    let text = encode(d)?;
    let path = match &dst {
        Sink::Path(p) => p.to_path_buf(),
        Sink::Memory(_) => PathBuf::new(),
    };
    dst.write(|w| {
        w.write_all(text.as_bytes())
            .map_err(|source| IoError::Write { path, source })
    })?;
    Ok(())
}

fn encode(d: &Drawing2d) -> Result<String, IoError> {
    let mut bounds: Option<Aabb2> = None;
    for curve in d.layers.iter().flat_map(|l| &l.curves) {
        let b = curve.bbox();
        let all = bounds.get_or_insert(b);
        all.include_point(b.min);
        all.include_point(b.max);
    }
    let bounds = bounds.ok_or_else(|| invalid("the drawing has no curves"))?;
    let pad = 0.5 * STROKE_MM;
    let (x, y) = (bounds.min.x - pad, -bounds.max.y - pad);
    let w = bounds.max.x - bounds.min.x + 2.0 * pad;
    let h = bounds.max.y - bounds.min.y + 2.0 * pad;
    if ![x, y, w, h].iter().all(|v| v.is_finite()) {
        return Err(invalid("the drawing's extent is not finite"));
    }

    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" version=\"1.1\" width=\"{w}mm\" \
         height=\"{h}mm\" viewBox=\"{} {} {w} {h}\">",
        num(x),
        num(y),
    );
    let mut ids = Vec::new();
    for layer in d.layers.iter().filter(|l| !l.curves.is_empty()) {
        write_layer(&mut out, layer, &mut ids)?;
    }
    out.push_str("</svg>\n");
    Ok(out)
}

fn write_layer(out: &mut String, layer: &Layer, ids: &mut Vec<String>) -> Result<(), IoError> {
    let [r, g, b, a] = layer.color.0;
    let _ = write!(
        out,
        "  <g id=\"{}\" fill=\"none\" stroke=\"#{r:02x}{g:02x}{b:02x}\" \
         stroke-width=\"{STROKE_MM}\"",
        unique_name(&xml_id(&layer.name), ids, None),
    );
    if a != u8::MAX {
        let _ = write!(out, " stroke-opacity=\"{}\"", f64::from(a) / 255.0);
    }
    if layer.construction {
        out.push_str(" stroke-dasharray=\"1 0.5\"");
    }
    out.push_str(">\n");

    // The subpath being built: its data, first and last point.
    let mut open: Option<(String, Point2, Point2)> = None;
    for curve in &layer.curves {
        let (t0, t1) = curve.param_range();
        let (from, to) = (curve.eval(t0), curve.eval(t1));
        let (mut data, first, _) = match open.take() {
            Some(path) if path.2.distance(from) <= JOIN_MM => path,
            other => {
                if let Some((data, ..)) = other {
                    flush(out, &data);
                }
                (format!("M {}", point(from)), from, from)
            }
        };
        segment(&mut data, curve)?;
        if first.distance(to) <= JOIN_MM {
            data.push_str(" Z");
            flush(out, &data);
        } else {
            open = Some((data, first, to));
        }
    }
    if let Some((data, ..)) = open {
        flush(out, &data);
    }
    out.push_str("  </g>\n");
    Ok(())
}

fn flush(out: &mut String, data: &str) {
    let _ = writeln!(out, "    <path d=\"{data}\"/>");
}

/// A group id: ASCII letters, digits, `-`, `_` and `.`, not starting with a digit or punctuation.
fn xml_id(name: &str) -> String {
    let mut id: String = name
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || "-_.".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    if !id.starts_with(|c: char| c.is_alphabetic() || c == '_') {
        id.insert_str(0, "layer-");
    }
    id
}

fn num(v: f64) -> f64 {
    // Never "-0".
    v + 0.0
}

/// Drawing point to SVG coordinates.
fn point(p: Point2) -> String {
    format!("{} {}", num(p.x), num(-p.y))
}

/// Appends the commands that draw `curve` from the current point, its start.
fn segment(data: &mut String, curve: &Curve2) -> Result<(), IoError> {
    match curve {
        Curve2::Line(s) => {
            let _ = write!(data, " L {}", point(s.b));
        }
        Curve2::Circle(c) => round(data, c.center, c.radius, 0.0, TAU),
        Curve2::Arc(a) => round(data, a.center, a.radius, a.start_angle, a.sweep),
        Curve2::Ellipse(e) => elliptic(data, e),
        Curve2::BSpline(b) => spline(data, b)?,
    }
    Ok(())
}

/// The parameters `0 < s < span` of the angles `base + k·step` along a curve whose angle is
/// `start + sign·s`.
fn crossings(start: f64, sign: f64, span: f64, base: f64, step: f64, out: &mut Vec<f64>) {
    let mut s = (sign * (base - start)).rem_euclid(step);
    while s < span {
        out.push(s);
        s += step;
    }
}

/// `0`, the sorted `cuts` and `span`, without near-duplicates, and with no gap above a quarter
/// turn: every `A` command is then short and unambiguous.
fn arc_breaks(mut cuts: Vec<f64>, span: f64) -> Vec<f64> {
    cuts.retain(|&s| s > 1e-9 && s < span - 1e-9);
    cuts.push(span);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
    let mut out = vec![0.0];
    let mut prev = 0.0;
    for s in cuts {
        let pieces = ((s - prev) / (FRAC_PI_2 + 1e-9)).ceil().max(1.0);
        let mut i = 1.0;
        while i < pieces {
            out.push(prev + (s - prev) * i / pieces);
            i += 1.0;
        }
        out.push(s);
        prev = s;
    }
    out
}

/// A circular arc, split at the axis extremes so that every piece's end points bound it.
fn round(data: &mut String, center: Point2, radius: f64, start: f64, sweep: f64) {
    let sign = 1.0f64.copysign(sweep);
    let span = sweep.abs().min(TAU);
    let mut cuts = Vec::new();
    crossings(start, sign, span, 0.0, FRAC_PI_2, &mut cuts);
    // Counter-clockwise with y up is SVG's "negative angle" direction.
    let flag = u8::from(sign < 0.0);
    for &s in arc_breaks(cuts, span).iter().skip(1) {
        let a = start + sign * s;
        let p = center + Point2::new(a.cos(), a.sin()) * radius;
        let _ = write!(data, " A {radius} {radius} 0 0 {flag} {}", point(p));
    }
}

fn elliptic(data: &mut String, e: &EllipseArc2) {
    let (m, w) = (e.major, e.minor());
    let span = e.span().min(TAU);
    let mut cuts = Vec::new();
    // dx/dθ = 0 and dy/dθ = 0.
    for base in [w.x.atan2(m.x), w.y.atan2(m.y)] {
        crossings(e.t0, e.sign(), span, base, PI, &mut cuts);
    }
    let flag = u8::from(e.sign() < 0.0);
    let rotation = num(-m.y.atan2(m.x).to_degrees());
    for &s in arc_breaks(cuts, span).iter().skip(1) {
        let p = e.point_at(e.t0 + e.sign() * s);
        let _ = write!(
            data,
            " A {} {} {rotation} 0 {flag} {}",
            e.semi_major(),
            e.minor_radius,
            point(p)
        );
    }
}

fn spline(data: &mut String, b: &BSpline2) -> Result<(), IoError> {
    let weights = b.weights();
    let polynomial = weights
        .iter()
        .all(|w| (w - weights[0]).abs() <= 1e-12 * weights[0]);
    let command = match b.degree() {
        1 => Some('L'),
        2 => Some('Q'),
        3 => Some('C'),
        _ => None,
    };
    match command {
        Some(command) if polynomial => {
            for (lo, hi) in b.spans() {
                let piece = b.trimmed(lo, hi);
                let _ = write!(data, " {command}");
                for &p in piece.poles().iter().skip(1) {
                    let _ = write!(data, " {}", point(p));
                }
            }
        }
        _ => {
            // The extremes are points of the polyline, so its box is the curve's box.
            let breaks = flatten::spline_extrema(b);
            for p in flatten::spline(b, &breaks, FLATTEN_TOL_MM)?
                .into_iter()
                .skip(1)
            {
                let _ = write!(data, " L {}", point(p));
            }
        }
    }
    Ok(())
}
