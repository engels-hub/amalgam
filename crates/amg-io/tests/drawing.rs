//! IO-08: DXF and SVG export of sketches (S12 §10).
//!
//! Done-when 1 (ten sketches re-read with the `dxf` crate, R2000 and R12), 2 (`usvg` bounding
//! box and y orientation) and 4 (`$INSUNITS`). Done-when 3 (planar faces) is in
//! `drawing_face.rs`. Golden: `tests/golden/io/drawing_sketch.svg` (`AMG_BLESS=1` rewrites it).
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use amg_core::units::LengthUnit;
use amg_core::{Aabb2, Plane, Point2, Vec2};
use amg_io::drawing::{
    CONSTRUCTION_LAYER, Drawing2d, DxfVersion, Layer, SKETCH_LAYER, sketch_drawing, write_dxf,
    write_svg,
};
use amg_io::{IoError, Sink};
use amg_mesh::Rgba8;
use amg_sketch::geom::{Arc2, Curve2, EllipseArc2};
use amg_sketch::{EntityId, Sketch};
use dxf::entities::EntityType;
use dxf::enums::Units;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn construction(s: &mut Sketch, id: EntityId) {
    s.set_construction(id, true).unwrap();
}

/// The ten test sketches: lines, arcs, circles, ellipses and splines, most with construction
/// geometry. Everything is within ±12 mm, where `usvg`'s `f32` coordinates resolve 5e-7 mm.
fn sketches() -> Vec<(&'static str, Sketch)> {
    let new = || Sketch::new(Plane::XY);
    let mut out = Vec::new();

    let mut s = new();
    let corners = [p(-3.0, -1.0), p(5.0, -1.0), p(5.0, 4.5), p(-3.0, 4.5)];
    for i in 0..4 {
        s.add_line(corners[i], corners[(i + 1) % 4]).unwrap();
    }
    let diagonal = s.add_line(p(-3.5, -1.25), p(6.25, 5.5)).unwrap();
    construction(&mut s, diagonal);
    out.push(("lines", s));

    let mut s = new();
    s.add_arc(p(0.0, 0.0), p(4.0, 0.0), p(0.0, 4.0)).unwrap();
    // Three quarters, passing several axis extremes.
    s.add_arc(p(1.3, -2.1), p(1.3, 0.9), p(4.3, -2.1)).unwrap();
    // Short, crossing the top of its circle.
    s.add_arc(p(-5.0, 1.0), p(-4.2, 3.1), p(-5.9, 3.0)).unwrap();
    let c = s.add_arc(p(2.0, 2.0), p(2.0, -4.0), p(7.1, 5.2)).unwrap();
    construction(&mut s, c);
    out.push(("arcs", s));

    let mut s = new();
    s.add_circle(p(1.25, -0.75), 3.1).unwrap();
    s.add_circle(p(-4.0, 2.0), 0.35).unwrap();
    let c = s.add_circle(p(1.25, -0.75), 5.5).unwrap();
    construction(&mut s, c);
    let c = s.add_line(p(-6.0, -0.75), p(8.0, -0.75)).unwrap();
    construction(&mut s, c);
    out.push(("circles", s));

    let mut s = new();
    s.add_ellipse(p(0.5, 0.5), p(5.5, 0.5), 2.0).unwrap();
    s.add_ellipse(p(-1.0, 2.0), p(2.0, 4.0), 1.1).unwrap();
    // The "minor" radius is the longer one.
    let c = s.add_ellipse(p(2.0, -3.0), p(3.0, -2.5), 4.2).unwrap();
    construction(&mut s, c);
    out.push(("ellipses", s));

    let mut s = new();
    s.add_elliptic_arc(p(0.0, 0.0), p(6.0, 2.0), 2.5, 0.3, 2.9)
        .unwrap();
    s.add_elliptic_arc(p(1.0, -2.0), p(1.0, 1.5), 1.5, 4.0, 1.0)
        .unwrap();
    s.add_elliptic_arc(p(-3.0, 3.0), p(-2.0, 2.2), 3.7, 5.5, 3.2)
        .unwrap();
    let c = s.add_line(p(-6.0, -2.0), p(6.0, 2.0)).unwrap();
    construction(&mut s, c);
    out.push(("elliptic_arcs", s));

    let mut s = new();
    let poles = [
        p(-6.0, 0.0),
        p(-4.0, 5.0),
        p(-1.0, -4.0),
        p(2.0, 6.0),
        p(5.0, -2.0),
        p(7.0, 1.0),
    ];
    s.add_spline(3, &poles, None, None).unwrap();
    s.add_spline(
        2,
        &[p(-5.0, -5.0), p(0.0, -1.0), p(3.0, -7.5), p(6.0, -4.0)],
        None,
        None,
    )
    .unwrap();
    let polygon = s
        .add_spline(1, &[p(-6.0, 0.0), p(-4.0, 5.0), p(-1.0, -4.0)], None, None)
        .unwrap();
    construction(&mut s, polygon);
    out.push(("splines", s));

    let mut s = new();
    s.add_spline(
        3,
        &[
            p(0.0, 0.0),
            p(2.0, 6.0),
            p(5.0, 5.0),
            p(6.0, -3.0),
            p(1.0, -4.0),
        ],
        Some(&[1.0, 2.5, 0.4, 1.7, 1.0]),
        None,
    )
    .unwrap();
    s.add_conic(p(-6.0, -2.0), p(-3.0, 6.0), p(-1.0, -1.0), 0.7)
        .unwrap();
    let c = s
        .add_conic(p(-6.0, -2.0), p(-3.0, -7.0), p(-1.0, -1.0), 0.3)
        .unwrap();
    construction(&mut s, c);
    out.push(("rational", s));

    let mut s = new();
    s.add_spline_fit(
        &[
            p(-5.0, -2.0),
            p(-2.0, 3.0),
            p(1.0, -1.0),
            p(4.0, 4.0),
            p(6.0, 0.0),
        ],
        Some(Vec2::new(0.0, 4.0)),
        Some(Vec2::new(3.0, -3.0)),
    )
    .unwrap();
    s.add_spline_fit(&[p(-4.0, -5.0), p(0.0, -3.5), p(5.0, -6.0)], None, None)
        .unwrap();
    out.push(("fit_splines", s));

    let mut s = new();
    let poles: Vec<Point2> = (0..9)
        .map(|i| {
            let x = f64::from(i);
            p(1.4 * x - 6.0, 5.0 * (1.3 * x).sin() + 0.2 * x)
        })
        .collect();
    s.add_spline(5, &poles, None, None).unwrap();
    s.add_line(poles[0], poles[8]).unwrap();
    out.push(("quintic", s));

    let mut s = new();
    // A slot with a bore, its axis and an elliptic boss.
    s.add_line(p(-4.0, -2.0), p(4.0, -2.0)).unwrap();
    s.add_arc(p(4.0, 0.0), p(4.0, -2.0), p(4.0, 2.0)).unwrap();
    s.add_line(p(4.0, 2.0), p(-4.0, 2.0)).unwrap();
    s.add_arc(p(-4.0, 0.0), p(-4.0, 2.0), p(-4.0, -2.0))
        .unwrap();
    s.add_circle(p(-4.0, 0.0), 1.0).unwrap();
    s.add_ellipse(p(2.0, 0.0), p(3.5, 0.4), 0.8).unwrap();
    s.add_spline(
        3,
        &[p(-4.0, 2.0), p(-2.0, 7.0), p(2.0, 3.0), p(4.0, 2.0)],
        None,
        None,
    )
    .unwrap();
    let axis = s.add_line(p(-7.0, 0.0), p(7.0, 0.0)).unwrap();
    construction(&mut s, axis);
    out.push(("mixed", s));

    assert_eq!(out.len(), 10);
    out
}

fn dxf_bytes(d: &Drawing2d, version: DxfVersion) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_dxf(d, version, Sink::Memory(&mut bytes)).expect("write DXF");
    bytes
}

fn read_dxf(bytes: &[u8]) -> dxf::Drawing {
    dxf::Drawing::load(&mut &bytes[..]).expect("re-read DXF")
}

fn svg_text(d: &Drawing2d) -> String {
    let mut bytes = Vec::new();
    write_svg(d, Sink::Memory(&mut bytes)).expect("write SVG");
    String::from_utf8(bytes).expect("UTF-8")
}

// ---- Done-when 1 -------------------------------------------------------------------------

fn point(q: &dxf::Point, mm: f64) -> Point2 {
    assert_eq!(q.z, 0.0);
    p(q.x * mm, q.y * mm)
}

#[track_caller]
fn assert_near(a: Point2, b: Point2, tol: f64, what: &str) {
    assert!(
        a.distance(b) <= tol,
        "{what}: {a:?} != {b:?} ({})",
        a.distance(b)
    );
}

/// The curve run counter-clockwise, for arcs and ellipses (which DXF always stores that way).
fn ccw(c: &Curve2) -> Curve2 {
    let clockwise = match c {
        Curve2::Arc(a) => a.sweep < 0.0,
        Curve2::Ellipse(e) => e.t1 < e.t0,
        _ => false,
    };
    if clockwise { c.reversed() } else { c.clone() }
}

/// The two curves agree point for point in the direction of travel.
fn assert_same_path(a: &Curve2, b: &Curve2, tol: f64, what: &str) {
    let ((a0, a1), (b0, b1)) = (a.param_range(), b.param_range());
    assert!(((a1 - a0) - (b1 - b0)).abs() < 1e-9, "{what}: spans differ");
    for i in 0..=64 {
        let t = f64::from(i) / 64.0;
        assert_near(
            a.eval(a0 + t * (a1 - a0)),
            b.eval(b0 + t * (b1 - b0)),
            tol,
            what,
        );
    }
}

/// R2000: the entity is the curve, within 1e-9 mm. `mm` is the file unit in mm.
fn assert_exact(curve: &Curve2, entity: &EntityType, mm: f64, what: &str) {
    const TOL: f64 = 1e-9;
    match (curve, entity) {
        (Curve2::Line(s), EntityType::Line(l)) => {
            assert_near(point(&l.p1, mm), s.a, TOL, what);
            assert_near(point(&l.p2, mm), s.b, TOL, what);
        }
        (Curve2::Circle(c), EntityType::Circle(e)) => {
            assert_near(point(&e.center, mm), c.center, TOL, what);
            assert!((e.radius * mm - c.radius).abs() <= TOL, "{what}: radius");
        }
        (Curve2::Arc(_), EntityType::Arc(e)) => {
            let from = e.start_angle.to_radians();
            let read = Curve2::Arc(Arc2 {
                center: point(&e.center, mm),
                radius: e.radius * mm,
                start_angle: from,
                sweep: (e.end_angle.to_radians() - from).rem_euclid(TAU),
            });
            assert_same_path(&ccw(curve), &read, TOL, what);
        }
        (Curve2::Ellipse(_), EntityType::Ellipse(e)) => {
            assert!(e.minor_axis_ratio <= 1.0, "{what}: ratio");
            let major = p(e.major_axis.x * mm, e.major_axis.y * mm);
            let mut sweep = (e.end_parameter - e.start_parameter).rem_euclid(TAU);
            if sweep < 1e-9 {
                sweep = TAU;
            }
            let read = EllipseArc2 {
                center: point(&e.center, mm),
                major,
                minor_radius: e.minor_axis_ratio * major.length(),
                t0: e.start_parameter,
                t1: e.start_parameter + sweep,
            };
            let original = ccw(curve);
            let full = matches!(&original, Curve2::Ellipse(o) if o.is_full());
            if full {
                // A full ellipse may start anywhere: compare as sets.
                for i in 0..=64 {
                    let q = read.point_at(TAU * f64::from(i) / 64.0);
                    assert_near(original.closest(q).1, q, TOL, what);
                }
                let Curve2::Ellipse(o) = &original else {
                    unreachable!()
                };
                assert!(
                    (read.semi_major().max(read.minor_radius) - o.semi_major().max(o.minor_radius))
                        .abs()
                        <= TOL
                );
                assert!(
                    (read.semi_major().min(read.minor_radius) - o.semi_major().min(o.minor_radius))
                        .abs()
                        <= TOL
                );
            } else {
                assert_same_path(&original, &Curve2::Ellipse(read), TOL, what);
            }
        }
        (Curve2::BSpline(b), EntityType::Spline(s)) => {
            assert_eq!(s.degree_of_curve as usize, b.degree(), "{what}: degree");
            assert_eq!(s.knot_values.len(), b.knots().len(), "{what}: knots");
            for (a, k) in s.knot_values.iter().zip(b.knots()) {
                assert!((a - k).abs() <= TOL, "{what}: knot");
            }
            assert_eq!(s.control_points.len(), b.poles().len(), "{what}: poles");
            for (a, q) in s.control_points.iter().zip(b.poles()) {
                assert_near(point(a, mm), *q, TOL, what);
            }
            assert_eq!(s.is_rational(), b.is_rational(), "{what}: rational flag");
            if b.is_rational() {
                assert_eq!(s.weight_values.len(), b.weights().len());
                for (a, w) in s.weight_values.iter().zip(b.weights()) {
                    assert!((a - w).abs() <= TOL, "{what}: weight");
                }
            } else {
                assert!(s.weight_values.is_empty());
            }
        }
        _ => panic!("{what}: {curve:?} was written as {entity:?}"),
    }
}

fn distance_to_polyline(q: Point2, line: &[Point2]) -> f64 {
    line.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = if d.length_squared() > 0.0 {
                ((q - w[0]).dot(d) / d.length_squared()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            q.distance(w[0] + d * t)
        })
        .fold(f64::INFINITY, f64::min)
}

/// R12: the polyline is within 1e-3 mm of the curve, both ways. Returns the largest distance.
fn assert_polyline(curve: &Curve2, entity: &EntityType, mm: f64, what: &str) -> f64 {
    const TOL: f64 = 1e-3;
    let EntityType::Polyline(poly) = entity else {
        panic!("{what}: {curve:?} was written as {entity:?}")
    };
    let mut points: Vec<Point2> = poly.vertices().map(|v| point(&v.location, mm)).collect();
    if poly.is_closed() {
        points.push(points[0]);
    }
    let (t0, t1) = curve.param_range();
    let (start, end) = (curve.eval(t0), curve.eval(t1));
    assert_eq!(
        poly.is_closed(),
        start.distance(end) <= 1e-9,
        "{what}: closed"
    );
    assert_near(points[0], start, 1e-9, what);
    assert_near(points[points.len() - 1], end, 1e-9, what);
    let mut worst = 0.0f64;
    // Along every chord, towards the curve.
    for w in points.windows(2) {
        for i in 0..=4 {
            let q = w[0].lerp(w[1], f64::from(i) / 4.0);
            worst = worst.max(curve.closest(q).1.distance(q));
        }
    }
    // Along the curve, towards the polyline.
    for i in 0..=2000 {
        let q = curve.eval(t0 + (t1 - t0) * f64::from(i) / 2000.0);
        worst = worst.max(distance_to_polyline(q, &points));
    }
    assert!(worst <= TOL, "{what}: {worst} mm from the curve");
    worst
}

#[test]
fn ten_sketches_round_trip_through_dxf_r2000() {
    for (name, sketch) in sketches() {
        for (unit, mm) in [(LengthUnit::Millimetre, 1.0), (LengthUnit::Inch, 25.4)] {
            let mut d = sketch_drawing(&sketch).unwrap();
            d.unit = unit;
            let file = read_dxf(&dxf_bytes(&d, DxfVersion::R2000));
            assert_eq!(file.header.version, dxf::enums::AcadVersion::R2000);
            let entities: Vec<_> = file.entities().collect();
            let curves: Vec<(&str, &Curve2)> = d
                .layers
                .iter()
                .flat_map(|l| l.curves.iter().map(|c| (l.name.as_str(), c)))
                .collect();
            assert_eq!(entities.len(), curves.len(), "{name}");
            for (i, (entity, (layer, curve))) in entities.iter().zip(&curves).enumerate() {
                let what = format!("{name} #{i} ({unit:?})");
                assert_eq!(entity.common.layer, *layer, "{what}");
                assert_exact(curve, &entity.specific, mm, &what);
            }
        }
    }
}

#[test]
fn ten_sketches_round_trip_through_dxf_r12() {
    let mut worst = 0.0f64;
    for (name, sketch) in sketches() {
        for (unit, mm) in [(LengthUnit::Millimetre, 1.0), (LengthUnit::Inch, 25.4)] {
            let mut d = sketch_drawing(&sketch).unwrap();
            d.unit = unit;
            let file = read_dxf(&dxf_bytes(&d, DxfVersion::R12));
            assert_eq!(file.header.version, dxf::enums::AcadVersion::R12);
            let entities: Vec<_> = file.entities().collect();
            let curves: Vec<(&str, &Curve2)> = d
                .layers
                .iter()
                .flat_map(|l| l.curves.iter().map(|c| (l.name.as_str(), c)))
                .collect();
            assert_eq!(entities.len(), curves.len(), "{name}");
            for (i, (entity, (layer, curve))) in entities.iter().zip(&curves).enumerate() {
                let what = format!("{name} #{i} ({unit:?})");
                assert_eq!(entity.common.layer, *layer, "{what}");
                match curve {
                    Curve2::Ellipse(_) | Curve2::BSpline(_) => {
                        worst = worst.max(assert_polyline(curve, &entity.specific, mm, &what));
                    }
                    _ => assert_exact(curve, &entity.specific, mm, &what),
                }
            }
        }
    }
    println!("largest R12 polyline distance: {worst:e} mm");
}

#[test]
fn the_ten_sketches_cover_every_curve_kind_and_both_layers() {
    let mut kinds = [0usize; 5];
    let mut construction = 0;
    for (name, sketch) in sketches() {
        let d = sketch_drawing(&sketch).unwrap();
        let entities = sketch
            .entities()
            .filter(|(id, _)| sketch.curve(*id).is_some())
            .count();
        let exported: usize = d.layers.iter().map(|l| l.curves.len()).sum();
        assert_eq!(exported, entities, "{name}: every curve is exported");
        for layer in &d.layers {
            assert_eq!(layer.construction, layer.name == CONSTRUCTION_LAYER);
            assert!(layer.name == SKETCH_LAYER || layer.construction);
            construction += usize::from(layer.construction);
            for c in &layer.curves {
                kinds[match c {
                    Curve2::Line(_) => 0,
                    Curve2::Circle(_) => 1,
                    Curve2::Arc(_) => 2,
                    Curve2::Ellipse(_) => 3,
                    Curve2::BSpline(_) => 4,
                }] += 1;
            }
        }
    }
    assert!(kinds.iter().all(|&n| n >= 3), "{kinds:?}");
    assert!(construction >= 7, "{construction}");
}

#[test]
fn clockwise_and_full_curves_stay_what_they_are() {
    let curves = vec![
        Curve2::Arc(Arc2 {
            center: p(1.0, 2.0),
            radius: 3.0,
            start_angle: 0.5,
            sweep: -4.0,
        }),
        Curve2::Ellipse(EllipseArc2 {
            center: p(0.0, 0.0),
            major: Vec2::new(3.0, 1.0),
            minor_radius: 1.0,
            t0: 2.0,
            t1: -1.5,
        }),
        Curve2::Ellipse(EllipseArc2 {
            center: p(0.0, 0.0),
            major: Vec2::new(1.0, 0.0),
            minor_radius: 2.0,
            t0: FRAC_PI_2,
            t1: -PI,
        }),
    ];
    let d = Drawing2d {
        unit: LengthUnit::Millimetre,
        layers: vec![Layer {
            name: "a".into(),
            color: Rgba8([255, 0, 0, 255]),
            construction: false,
            curves: curves.clone(),
        }],
    };
    let file = read_dxf(&dxf_bytes(&d, DxfVersion::R2000));
    for (e, c) in file.entities().zip(&curves) {
        assert_exact(c, &e.specific, 1.0, "clockwise");
    }
    // A full-turn arc is a circle.
    let full = Drawing2d {
        layers: vec![Layer {
            curves: vec![Curve2::Arc(Arc2 {
                center: p(0.0, 0.0),
                radius: 1.0,
                start_angle: 1.0,
                sweep: -TAU,
            })],
            ..d.layers[0].clone()
        }],
        ..d.clone()
    };
    let file = read_dxf(&dxf_bytes(&full, DxfVersion::R12));
    assert!(matches!(
        file.entities().next().unwrap().specific,
        EntityType::Circle(_)
    ));
    check_svg_bounds(&d, "clockwise");
    check_svg_bounds(&full, "full arc");
}

// ---- Done-when 2 -------------------------------------------------------------------------

fn parse_svg(text: &str) -> usvg::Tree {
    usvg::Tree::from_str(text, &usvg::Options::default()).expect("usvg parses the file")
}

fn paths<'a>(group: &'a usvg::Group, out: &mut Vec<&'a usvg::Path>) {
    for node in group.children() {
        match node {
            usvg::Node::Group(g) => paths(g, out),
            usvg::Node::Path(path) => out.push(path),
            _ => panic!("only groups and paths are written"),
        }
    }
}

fn bounds(d: &Drawing2d) -> Aabb2 {
    let mut curves = d.layers.iter().flat_map(|l| &l.curves);
    let mut b = curves.next().unwrap().bbox();
    for c in curves {
        let other = c.bbox();
        b.include_point(other.min);
        b.include_point(other.max);
    }
    b
}

/// The box of the paths `usvg` reads (in `viewBox` units, mm) is the drawing's box with y
/// negated, within 1e-6 mm. Returns the largest difference.
fn check_svg_bounds(d: &Drawing2d, what: &str) -> f64 {
    let text = svg_text(d);
    let tree = parse_svg(&text);
    let mut found = Vec::new();
    paths(tree.root(), &mut found);
    assert!(!found.is_empty(), "{what}");
    let (mut min, mut max) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for path in found {
        let b = path.bounding_box();
        min = [min[0].min(b.left().into()), min[1].min(b.top().into())];
        max = [max[0].max(b.right().into()), max[1].max(b.bottom().into())];
    }
    let want = bounds(d);
    let errors = [
        min[0] - want.min.x,
        max[0] - want.max.x,
        // Y up in the drawing, down in SVG.
        min[1] + want.max.y,
        max[1] + want.min.y,
    ];
    let worst = errors.iter().fold(0.0f64, |w, e| w.max(e.abs()));
    assert!(worst <= 1e-6, "{what}: {errors:?}\n{text}");

    // `width`/`height` are the viewBox size in mm (usvg resolves mm at 96 dpi).
    let px = 96.0 / 25.4;
    let (w, h) = (want.max.x - want.min.x + 0.1, want.max.y - want.min.y + 0.1);
    assert!(
        (f64::from(tree.size().width()) - w * px).abs() < 1e-3,
        "{what}"
    );
    assert!(
        (f64::from(tree.size().height()) - h * px).abs() < 1e-3,
        "{what}"
    );
    for (attribute, size) in [("width=\"", w), ("height=\"", h)] {
        let (_, rest) = text
            .split_once(&format!(" {attribute}"))
            .expect("attribute");
        let (value, _) = rest.split_once("mm\"").expect("in mm");
        assert!(
            (value.parse::<f64>().unwrap() - size).abs() < 1e-9,
            "{what}"
        );
    }
    worst
}

#[test]
fn usvg_sees_the_sketch_bounding_box_with_y_flipped() {
    let mut worst = 0.0f64;
    for (name, sketch) in sketches() {
        let d = sketch_drawing(&sketch).unwrap();
        let b = bounds(&d);
        assert!(
            (b.min.y + b.max.y).abs() > 1e-3,
            "{name}: a box symmetric in y would not show the orientation"
        );
        worst = worst.max(check_svg_bounds(&d, name));
        // Layer by layer too, so one large curve cannot hide a wrong small one.
        for layer in &d.layers {
            for (i, curve) in layer.curves.iter().enumerate() {
                let one = Drawing2d {
                    unit: d.unit,
                    layers: vec![Layer {
                        curves: vec![curve.clone()],
                        ..layer.clone()
                    }],
                };
                worst = worst.max(check_svg_bounds(
                    &one,
                    &format!("{name} {} #{i}", layer.name),
                ));
            }
        }
    }
    println!("largest SVG bounding box difference: {worst:e} mm");
}

#[test]
fn svg_draws_larger_y_higher_on_the_canvas() {
    let mut s = Sketch::new(Plane::XY);
    // A "top" circle and a "bottom" line.
    s.add_circle(p(1.0, 8.0), 1.0).unwrap();
    let base = s.add_line(p(0.0, 0.0), p(3.0, 0.0)).unwrap();
    construction(&mut s, base);
    let text = svg_text(&sketch_drawing(&s).unwrap());
    let tree = parse_svg(&text);
    let mut found = Vec::new();
    paths(tree.root(), &mut found);
    assert_eq!(found.len(), 2);
    let (circle, line) = (found[0].abs_bounding_box(), found[1].abs_bounding_box());
    // Canvas coordinates: pixels from the top left.
    assert!(circle.bottom() < line.top(), "{circle:?} {line:?}");
    assert!(circle.top() >= 0.0 && circle.top() < 1.0, "{circle:?}");
    assert!(
        (line.bottom() - tree.size().height()).abs() < 1.0,
        "{line:?}"
    );
    assert!(text.contains("<g id=\"sketch\""));
    assert!(text.contains("<g id=\"construction\""));
    assert_eq!(text.matches("stroke-dasharray").count(), 1);
}

#[test]
fn svg_segments_lie_on_the_curves() {
    // `usvg` turns arcs into cubics: the segment ends are on the original curves, and the middle
    // of every segment is close (which a wrong sweep flag or rotation would not be).
    use usvg::tiny_skia_path::PathSegment;
    for (name, sketch) in sketches() {
        let d = sketch_drawing(&sketch).unwrap();
        let curves: Vec<&Curve2> = d.layers.iter().flat_map(|l| &l.curves).collect();
        let off = |q: Point2| {
            curves
                .iter()
                .map(|c| c.closest(q).1.distance(q))
                .fold(f64::INFINITY, f64::min)
        };
        let tree = parse_svg(&svg_text(&d));
        let mut found = Vec::new();
        paths(tree.root(), &mut found);
        let flip = |q: usvg::tiny_skia_path::Point| p(f64::from(q.x), -f64::from(q.y));
        for path in found {
            let mut at = p(0.0, 0.0);
            for segment in path.data().segments() {
                let (end, middle) = match segment {
                    PathSegment::MoveTo(e) => (flip(e), flip(e)),
                    PathSegment::LineTo(e) => (flip(e), at.lerp(flip(e), 0.5)),
                    PathSegment::QuadTo(a, e) => {
                        let (a, e) = (flip(a), flip(e));
                        (e, at * 0.25 + a * 0.5 + e * 0.25)
                    }
                    PathSegment::CubicTo(a, b, e) => {
                        let (a, b, e) = (flip(a), flip(b), flip(e));
                        (e, at * 0.125 + a * 0.375 + b * 0.375 + e * 0.125)
                    }
                    PathSegment::Close => continue,
                };
                assert!(off(end) < 2e-5, "{name}: {end:?} is {} mm off", off(end));
                // Sampled splines are polylines within 1e-3 mm.
                assert!(
                    off(middle) < 5e-3,
                    "{name}: {middle:?} is {} mm off",
                    off(middle)
                );
                at = end;
            }
        }
    }
}

#[test]
fn continuing_curves_share_a_path_and_loops_close() {
    let (_, slot) = sketches().pop().unwrap();
    let text = svg_text(&sketch_drawing(&slot).unwrap());
    // The slot outline (4 curves), the bore, the ellipse, the spline and the axis.
    assert_eq!(text.matches("<path ").count(), 5, "{text}");
    assert_eq!(text.matches(" Z\"").count(), 3, "{text}");
}

// ---- Done-when 4 -------------------------------------------------------------------------

#[test]
fn insunits_names_the_unit_for_mm_and_inch() {
    let (_, sketch) = sketches().swap_remove(0);
    for version in [DxfVersion::R2000, DxfVersion::R12] {
        for (unit, code, units, first_x) in [
            (LengthUnit::Millimetre, 4, Units::Millimeters, -3.0),
            (LengthUnit::Inch, 1, Units::Inches, -3.0 / 25.4),
        ] {
            let mut d = sketch_drawing(&sketch).unwrap();
            d.unit = unit;
            let bytes = dxf_bytes(&d, version);
            // In the bytes, exactly once, in the header.
            let text = String::from_utf8(bytes.clone()).unwrap();
            let lines: Vec<&str> = text.lines().map(str::trim).collect();
            let at: Vec<usize> = (0..lines.len())
                .filter(|&i| lines[i] == "$INSUNITS")
                .collect();
            assert_eq!(at.len(), 1, "{version:?} {unit:?}");
            assert_eq!(lines[at[0] + 1], "70");
            assert_eq!(lines[at[0] + 2], code.to_string(), "{version:?} {unit:?}");
            // And as the `dxf` crate reads it, with coordinates in that unit.
            let file = read_dxf(&bytes);
            assert_eq!(file.header.default_drawing_units, units);
            let EntityType::Line(l) = &file.entities().next().unwrap().specific else {
                panic!("a line")
            };
            assert!((l.p1.x - first_x).abs() < 1e-11, "{}", l.p1.x);
        }
    }
}

#[test]
fn the_other_units_have_their_codes_too() {
    let (_, sketch) = sketches().swap_remove(0);
    for (unit, units) in [
        (LengthUnit::Micrometre, Units::Microns),
        (LengthUnit::Centimetre, Units::Centimeters),
        (LengthUnit::Metre, Units::Meters),
        (LengthUnit::Foot, Units::Feet),
    ] {
        let mut d = sketch_drawing(&sketch).unwrap();
        d.unit = unit;
        let file = read_dxf(&dxf_bytes(&d, DxfVersion::R2000));
        assert_eq!(file.header.default_drawing_units, units);
    }
}

#[test]
fn an_exported_dxf_imports_back_into_a_sketch_at_the_same_size() {
    let (_, sketch) = sketches().pop().unwrap();
    for version in [DxfVersion::R2000, DxfVersion::R12] {
        let mut d = sketch_drawing(&sketch).unwrap();
        d.unit = LengthUnit::Inch;
        let mut back = Sketch::new(Plane::XY);
        amg_sketch::import::import_dxf(
            &mut back,
            &dxf_bytes(&d, version),
            &amg_sketch::import::ImportOptions::default(),
        )
        .expect("SK-11 reads the export");
        let a = bounds(&d);
        let b = bounds(&sketch_drawing(&back).unwrap());
        assert_near(a.min, b.min, 2e-3, "min");
        assert_near(a.max, b.max, 2e-3, "max");
    }
}

// ---- Files, errors, determinism -----------------------------------------------------------

#[test]
fn output_is_deterministic_and_files_are_written_atomically() {
    let (_, sketch) = sketches().pop().unwrap();
    let d = sketch_drawing(&sketch).unwrap();
    for version in [DxfVersion::R2000, DxfVersion::R12] {
        assert_eq!(dxf_bytes(&d, version), dxf_bytes(&d, version));
    }
    assert_eq!(svg_text(&d), svg_text(&d));

    let dir = tempfile::tempdir().unwrap();
    let (dxf_path, svg_path) = (dir.path().join("a.dxf"), dir.path().join("a.svg"));
    write_dxf(&d, DxfVersion::R2000, Sink::Path(&dxf_path)).unwrap();
    write_svg(&d, Sink::Path(&svg_path)).unwrap();
    assert_eq!(
        std::fs::read(&dxf_path).unwrap(),
        dxf_bytes(&d, DxfVersion::R2000)
    );
    assert_eq!(std::fs::read_to_string(&svg_path).unwrap(), svg_text(&d));
    assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);

    // A refused drawing leaves the existing file alone.
    let empty = Drawing2d {
        unit: LengthUnit::Millimetre,
        layers: Vec::new(),
    };
    assert!(write_svg(&empty, Sink::Path(&svg_path)).is_err());
    assert_eq!(std::fs::read_to_string(&svg_path).unwrap(), svg_text(&d));
    let missing = dir.path().join("no").join("a.dxf");
    assert!(matches!(
        write_dxf(&d, DxfVersion::R12, Sink::Path(&missing)),
        Err(IoError::Write { .. })
    ));
}

#[test]
fn empty_and_degenerate_drawings_are_refused() {
    let layer = |curves| Drawing2d {
        unit: LengthUnit::Millimetre,
        layers: vec![Layer {
            name: "l".into(),
            color: Rgba8([0, 0, 0, 255]),
            construction: false,
            curves,
        }],
    };
    let bad = [
        layer(Vec::new()),
        layer(vec![Curve2::Circle(amg_sketch::Circle2 {
            center: p(0.0, 0.0),
            radius: 0.0,
        })]),
        layer(vec![Curve2::Line(amg_core::Segment2 {
            a: p(0.0, f64::NAN),
            b: p(1.0, 1.0),
        })]),
        layer(vec![Curve2::Ellipse(EllipseArc2::full(
            p(0.0, 0.0),
            Vec2::ZERO,
            1.0,
        ))]),
    ];
    for d in bad {
        let mut out = Vec::new();
        for r in [
            write_dxf(&d, DxfVersion::R2000, Sink::Memory(&mut out)),
            write_svg(&d, Sink::Memory(&mut out)),
        ] {
            assert!(matches!(r, Err(IoError::InvalidScene { .. })), "{r:?}");
        }
        assert!(out.is_empty());
    }
    let points_only = {
        let mut s = Sketch::new(Plane::XY);
        s.add_point(p(1.0, 1.0)).unwrap();
        sketch_drawing(&s).unwrap()
    };
    assert!(points_only.layers.is_empty());
}

#[test]
fn layer_names_and_colours_are_made_valid() {
    let curve = Curve2::Line(amg_core::Segment2 {
        a: p(0.0, 0.0),
        b: p(1.0, 2.0),
    });
    let layer = |name: &str, color| Layer {
        name: name.into(),
        color: Rgba8(color),
        construction: false,
        curves: vec![curve.clone()],
    };
    let long = "x".repeat(40);
    let d = Drawing2d {
        unit: LengthUnit::Millimetre,
        layers: vec![
            layer("cut <\"1\">", [250, 5, 5, 255]),
            layer("cut __1__", [0, 0, 250, 128]),
            layer(&long, [0, 0, 0, 255]),
            layer(&long, [255, 255, 255, 255]),
            layer("0", [130, 130, 130, 255]),
        ],
    };
    for version in [DxfVersion::R2000, DxfVersion::R12] {
        let file = read_dxf(&dxf_bytes(&d, version));
        let names: Vec<String> = file.entities().map(|e| e.common.layer.clone()).collect();
        let mut unique: Vec<String> = names.iter().map(|n| n.to_ascii_lowercase()).collect();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), 5, "{names:?}");
        assert!(!names.iter().any(|n| n == "0"));
        if version == DxfVersion::R12 {
            assert!(names.iter().all(|n| n.len() <= 31 && !n.contains(' ')));
        }
        let colors: Vec<u8> = names
            .iter()
            .map(|n| {
                let l = file.layers().find(|l| &l.name == n).expect("in the table");
                l.color.index().expect("an index colour")
            })
            .collect();
        assert_eq!(colors, [1, 5, 7, 7, 8]);
    }
    let text = svg_text(&d);
    parse_svg(&text);
    assert!(text.contains("<g id=\"cut___1__\""), "{text}");
    assert!(text.contains("<g id=\"cut___1___2\""), "{text}");
    assert!(text.contains("<g id=\"layer-0\""), "{text}");
    assert!(text.contains("stroke=\"#fa0505\""));
    assert!(text.contains("stroke-opacity="));
}

// ---- Golden --------------------------------------------------------------------------------

/// Splits into words and numbers.
fn tokens(text: &str) -> Vec<&str> {
    text.split([' ', '"', '\n', '\r'])
        .filter(|t| !t.is_empty())
        .collect()
}

#[test]
fn golden_drawing_sketch_svg() {
    let (_, sketch) = sketches().pop().unwrap();
    let text = svg_text(&sketch_drawing(&sketch).unwrap());
    let path = amg_testkit::golden_dir()
        .join("io")
        .join("drawing_sketch.svg");
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        assert!(std::env::var_os("CI").is_none(), "no blessing on CI");
        std::fs::write(&path, &text).unwrap();
        return;
    }
    let golden = std::fs::read_to_string(&path).expect("golden file; AMG_BLESS=1 creates it");
    let (a, b) = (tokens(&text), tokens(&golden));
    assert_eq!(a.len(), b.len(), "{text}");
    for (a, b) in a.iter().zip(&b) {
        let number = |t: &str| t.trim_end_matches("mm").parse::<f64>().ok();
        match (number(a), number(b)) {
            (Some(x), Some(y)) => assert!((x - y).abs() <= 1e-9, "{x} != {y}"),
            _ => assert_eq!(a, b),
        }
    }
}
