//! DXF writer (through the `dxf` crate).

use std::f64::consts::{FRAC_PI_2, TAU};
use std::path::PathBuf;

use ::dxf::entities::{Arc, Circle, Ellipse, Entity, EntityType, Line, Polyline, Spline, Vertex};
use ::dxf::enums::{AcadVersion, DrawingUnits, Units};
use ::dxf::tables::Layer as DxfLayer;
use ::dxf::{Color, Drawing, Point, Vector};
use amg_core::Point2;
use amg_core::units::LengthUnit;
use amg_mesh::Rgba8;
use amg_sketch::geom::{BSpline2, Curve2, EllipseArc2};

use super::{Drawing2d, DxfVersion, FLATTEN_TOL_MM, flatten, invalid, unique_name};
use crate::endpoint::Sink;
use crate::error::IoError;
use crate::units::scale_from_mm;

/// R12 limits layer names to 31 characters.
const R12_NAME_LEN: usize = 31;

/// Writes `d` as an ASCII DXF file in the unit [`Drawing2d::unit`], declared in `$INSUNITS`.
///
/// Lines, circles and arcs are `LINE`, `CIRCLE` and `ARC`. With [`DxfVersion::R2000`] ellipses
/// are `ELLIPSE` and B-splines (and conics) `SPLINE`; with [`DxfVersion::R12`] both become
/// `POLYLINE`s within 1e-3 mm. R12 does not define `$INSUNITS`; it is written anyway so that
/// readers which know it keep the scale.
///
/// # Errors
/// [`IoError::InvalidScene`] for an empty drawing or a degenerate curve, [`IoError::Write`] if
/// the sink fails (an existing target file is then left untouched).
pub fn write_dxf(d: &Drawing2d, version: DxfVersion, dst: Sink<'_>) -> Result<(), IoError> {
    d.validate()?;
    let bytes = encode(d, version)?;
    let path = match &dst {
        Sink::Path(p) => p.to_path_buf(),
        Sink::Memory(_) => PathBuf::new(),
    };
    dst.write(|w| {
        w.write_all(&bytes)
            .map_err(|source| IoError::Write { path, source })
    })?;
    Ok(())
}

fn encode(d: &Drawing2d, version: DxfVersion) -> Result<Vec<u8>, IoError> {
    let mut out = Drawing::new();
    let units = insunits(d.unit);
    out.header.version = match version {
        DxfVersion::R12 => AcadVersion::R12,
        DxfVersion::R2000 => AcadVersion::R2000,
    };
    out.header.default_drawing_units = units;
    out.header.drawing_units = match d.unit {
        LengthUnit::Inch | LengthUnit::Foot => DrawingUnits::English,
        _ => DrawingUnits::Metric,
    };
    // The crate's defaults are the wall clock and random ids.
    out.header.creation_date = Default::default();
    out.header.creation_date_universal = Default::default();
    out.header.update_date = Default::default();
    out.header.update_date_universal = Default::default();
    out.header.fingerprint_guid = Default::default();
    out.header.version_guid = Default::default();

    // "0" is the layer every DXF file has.
    let mut used = vec!["0".to_owned()];
    for layer in d.layers.iter().filter(|l| !l.curves.is_empty()) {
        let name = layer_name(&layer.name, version, &mut used);
        out.add_layer(DxfLayer {
            name: name.clone(),
            color: Color::from_index(color_index(layer.color)),
            ..Default::default()
        });
        for curve in &layer.curves {
            let specific = entity(curve, d.unit, version, &mut out)?;
            let mut e = Entity::new(specific);
            e.common.layer.clone_from(&name);
            out.add_entity(e);
        }
    }

    let mut bytes = Vec::new();
    out.save(&mut bytes)
        .map_err(|e| invalid(format!("the DXF file could not be encoded: {e}")))?;
    if version == DxfVersion::R12 {
        add_r12_insunits(&mut bytes, units)?;
    }
    Ok(bytes)
}

/// The `dxf` crate writes `$INSUNITS` from R2000 on only; adds it after `$ACADVER`.
fn add_r12_insunits(bytes: &mut Vec<u8>, units: Units) -> Result<(), IoError> {
    const AFTER: &[u8] = b"AC1009\r\n";
    let at = bytes
        .windows(AFTER.len())
        .position(|w| w == AFTER)
        .ok_or_else(|| invalid("the DXF header has no version"))?
        + AFTER.len();
    let var = format!("  9\r\n$INSUNITS\r\n 70\r\n{}\r\n", units as i32);
    bytes.splice(at..at, var.bytes());
    Ok(())
}

/// `$INSUNITS` codes (the table SK-11 reads them with).
fn insunits(unit: LengthUnit) -> Units {
    match unit {
        LengthUnit::Micrometre => Units::Microns,
        LengthUnit::Millimetre => Units::Millimeters,
        LengthUnit::Centimetre => Units::Centimeters,
        LengthUnit::Metre => Units::Meters,
        LengthUnit::Inch => Units::Inches,
        LengthUnit::Foot => Units::Feet,
    }
}

fn layer_name(name: &str, version: DxfVersion, used: &mut Vec<String>) -> String {
    let allowed = |c: char| match version {
        DxfVersion::R12 => c.is_ascii_alphanumeric() || "$-_".contains(c),
        DxfVersion::R2000 => !c.is_control() && !"<>/\\\":;?*|=,`".contains(c),
    };
    let mut clean: String = name
        .chars()
        .map(|c| if allowed(c) { c } else { '_' })
        .collect();
    if clean.is_empty() {
        clean.push('_');
    }
    let max = (version == DxfVersion::R12).then_some(R12_NAME_LEN);
    unique_name(&clean, used, max)
}

/// The nearest of the AutoCAD Color Index colours 1..=9 (7 is black on white, white on black).
fn color_index(c: Rgba8) -> u8 {
    const PALETTE: [(u8, [u8; 3]); 10] = [
        (1, [255, 0, 0]),
        (2, [255, 255, 0]),
        (3, [0, 255, 0]),
        (4, [0, 255, 255]),
        (5, [0, 0, 255]),
        (6, [255, 0, 255]),
        (7, [0, 0, 0]),
        (7, [255, 255, 255]),
        (8, [128, 128, 128]),
        (9, [192, 192, 192]),
    ];
    let distance = |p: [u8; 3]| -> u32 {
        p.iter()
            .zip(c.0)
            .map(|(&a, b)| u32::from(a.abs_diff(b)).pow(2))
            .sum()
    };
    PALETTE
        .iter()
        .min_by_key(|(_, p)| distance(*p))
        .map_or(7, |&(i, _)| i)
}

fn entity(
    curve: &Curve2,
    unit: LengthUnit,
    version: DxfVersion,
    drawing: &mut Drawing,
) -> Result<EntityType, IoError> {
    let len = |v: f64| scale_from_mm(v, unit);
    let pt = |p: Point2| Point::new(len(p.x), len(p.y), 0.0);
    Ok(match curve {
        Curve2::Line(s) => EntityType::Line(Line::new(pt(s.a), pt(s.b))),
        Curve2::Circle(c) => EntityType::Circle(Circle::new(pt(c.center), len(c.radius))),
        Curve2::Arc(a) if a.sweep.abs() >= TAU - 1e-12 => {
            EntityType::Circle(Circle::new(pt(a.center), len(a.radius)))
        }
        Curve2::Arc(a) => {
            // DXF arcs run counter-clockwise.
            let from = a.start_angle + a.sweep.min(0.0);
            EntityType::Arc(Arc::new(
                pt(a.center),
                len(a.radius),
                from.to_degrees().rem_euclid(360.0),
                (from + a.sweep.abs()).to_degrees().rem_euclid(360.0),
            ))
        }
        Curve2::Ellipse(e) if version == DxfVersion::R2000 => ellipse(e, unit),
        Curve2::Ellipse(e) => {
            let points = flatten::ellipse(e, FLATTEN_TOL_MM)?;
            polyline(points, unit, drawing)
        }
        Curve2::BSpline(b) if version == DxfVersion::R2000 => spline(b, unit)?,
        Curve2::BSpline(b) => {
            let points = flatten::spline(b, &[], FLATTEN_TOL_MM)?;
            polyline(points, unit, drawing)
        }
    })
}

/// An `ELLIPSE`: counter-clockwise from the start to the end parameter, ratio at most 1.
fn ellipse(e: &EllipseArc2, unit: LengthUnit) -> EntityType {
    let (a, b) = (e.semi_major(), e.minor_radius);
    let (mut from, span) = (e.t0.min(e.t1), e.span());
    // If the "minor" axis is the longer one, it becomes the major axis, and the parameter
    // shifts by a quarter turn.
    let (major, ratio) = if b <= a {
        (e.major, b / a)
    } else {
        from -= FRAC_PI_2;
        (e.minor(), a / b)
    };
    let (start, end) = if e.is_full() {
        (0.0, TAU)
    } else {
        (from.rem_euclid(TAU), (from + span).rem_euclid(TAU))
    };
    let len = |v: f64| scale_from_mm(v, unit);
    EntityType::Ellipse(Ellipse {
        center: Point::new(len(e.center.x), len(e.center.y), 0.0),
        major_axis: Vector::new(len(major.x), len(major.y), 0.0),
        minor_axis_ratio: ratio,
        start_parameter: start,
        end_parameter: end,
        ..Default::default()
    })
}

fn spline(b: &BSpline2, unit: LengthUnit) -> Result<EntityType, IoError> {
    let degree = i32::try_from(b.degree()).map_err(|_| invalid("spline degree is too high"))?;
    let mut s = Spline {
        degree_of_curve: degree,
        knot_values: b.knots().to_vec(),
        control_points: b
            .poles()
            .iter()
            .map(|p| Point::new(scale_from_mm(p.x, unit), scale_from_mm(p.y, unit), 0.0))
            .collect(),
        ..Default::default()
    };
    s.set_is_planar(true);
    if b.is_rational() {
        s.set_is_rational(true);
        s.weight_values = b.weights().to_vec();
    }
    Ok(EntityType::Spline(s))
}

fn polyline(mut points: Vec<Point2>, unit: LengthUnit, drawing: &mut Drawing) -> EntityType {
    let closed = points.len() > 2
        && points
            .first()
            .zip(points.last())
            .is_some_and(|(a, z)| a.distance(*z) <= 1e-9);
    if closed {
        points.pop();
    }
    let mut line = Polyline::default();
    line.set_is_closed(closed);
    for p in points {
        line.add_vertex(
            drawing,
            Vertex::new(Point::new(
                scale_from_mm(p.x, unit),
                scale_from_mm(p.y, unit),
                0.0,
            )),
        );
    }
    EntityType::Polyline(line)
}
