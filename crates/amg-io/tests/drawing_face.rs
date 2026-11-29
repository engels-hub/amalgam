//! IO-08 Done-when 3: planar faces of B-rep shapes export as closed loops.
#![cfg(feature = "occt")]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

use std::f64::consts::{PI, TAU};

use amg_brep::geom::{BSpline2dData, Curve2d, Loop2, PlanarProfile, ProfileEdge2, Surface, Tag};
use amg_brep::{
    BrepKernel, Dir3, FaceId, JobCtx, KernelConfig, OcctKernel, Plane, Point2, Point3, PrismExtent,
    PrismOpts, Shape, Tolerance, Vec2, Vec3,
};
use amg_io::drawing::{
    Drawing2d, DxfVersion, HOLES_LAYER, OUTLINE_LAYER, face_drawing, write_dxf, write_svg,
};
use amg_io::{IoError, Sink};
use amg_sketch::geom::Curve2;
use dxf::entities::EntityType;

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig::default())
}

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn loop_of(curves: Vec<Curve2d>) -> Loop2 {
    Loop2 {
        edges: curves
            .into_iter()
            .map(|curve| ProfileEdge2 { curve, tag: Tag(0) })
            .collect(),
    }
}

fn rectangle() -> Loop2 {
    let c = [p(0.0, 0.0), p(40.0, 0.0), p(40.0, 20.0), p(0.0, 20.0)];
    loop_of(
        (0..4)
            .map(|i| Curve2d::Line {
                a: c[i],
                b: c[(i + 1) % 4],
            })
            .collect(),
    )
}

/// A 40 × 20 × 5 plate on `plane` with the given holes.
fn plate(plane: Plane, holes: Vec<Loop2>) -> Shape {
    let k = kernel();
    let profile = PlanarProfile {
        plane,
        outer: rectangle(),
        holes,
    };
    let face = k
        .make_planar_faces(&[profile], &Tolerance::DEFAULT)
        .expect("face")
        .remove(0)
        .face;
    k.prism(
        &face,
        &PrismExtent::Vector(plane.normal.get() * 5.0),
        &PrismOpts {
            taper: 0.0,
            merge_coplanar: false,
        },
        &JobCtx::detached(),
    )
    .expect("prism")
    .shape
}

/// The two plate faces: planar faces whose normal is along the extrusion axis.
fn caps(shape: &Shape, axis: Vec3) -> Vec<FaceId> {
    shape
        .faces()
        .filter(|&f| {
            matches!(shape.surface(f), Surface::Plane(s) if s.normal.get().dot(axis).abs() > 0.999)
        })
        .collect()
}

/// Groups curves into head-to-tail closed loops, in the order given; panics on an open one.
fn closed_loops(curves: &[Curve2]) -> Vec<Vec<Curve2>> {
    let mut loops = Vec::new();
    let mut current: Vec<Curve2> = Vec::new();
    for c in curves {
        let (t0, t1) = c.param_range();
        if let Some(prev) = current.last() {
            let end = prev.eval(prev.param_range().1);
            assert!(end.distance(c.eval(t0)) < 1e-6, "gap before {c:?}");
        }
        current.push(c.clone());
        let first = current[0].eval(current[0].param_range().0);
        if first.distance(c.eval(t1)) < 1e-6 {
            loops.push(std::mem::take(&mut current));
        }
    }
    assert!(current.is_empty(), "open loop {current:?}");
    loops
}

/// The loops of an exported DXF file, found from the entities' end points alone: the number of
/// connected components, each of which must be a cycle (every end point shared by two ends).
fn dxf_loops(d: &Drawing2d, version: DxfVersion) -> usize {
    let mut bytes = Vec::new();
    write_dxf(d, version, Sink::Memory(&mut bytes)).expect("write");
    let file = dxf::Drawing::load(&mut &bytes[..]).expect("re-read");
    let xy = |q: &dxf::Point| p(q.x, q.y);
    let mut closed = 0;
    let mut open: Vec<(Point2, Point2)> = Vec::new();
    for e in file.entities() {
        match &e.specific {
            EntityType::Circle(_) => closed += 1,
            EntityType::Line(l) => open.push((xy(&l.p1), xy(&l.p2))),
            EntityType::Arc(a) => {
                let at = |deg: f64| xy(&a.center) + Vec2::from_angle(deg.to_radians()) * a.radius;
                open.push((at(a.start_angle), at(a.end_angle)));
            }
            EntityType::Ellipse(e) => {
                let span = (e.end_parameter - e.start_parameter).rem_euclid(TAU);
                if span < 1e-9 || (span - TAU).abs() < 1e-9 {
                    closed += 1;
                } else {
                    let major = p(e.major_axis.x, e.major_axis.y);
                    let at = |t: f64| {
                        xy(&e.center)
                            + major * t.cos()
                            + major.perp() * (e.minor_axis_ratio * t.sin())
                    };
                    open.push((at(e.start_parameter), at(e.end_parameter)));
                }
            }
            EntityType::Spline(s) => {
                // Clamped: the curve runs from the first control point to the last.
                let (a, z) = (&s.control_points[0], s.control_points.last().unwrap());
                open.push((xy(a), xy(z)));
            }
            EntityType::Polyline(l) => {
                if l.is_closed() {
                    closed += 1;
                } else {
                    let points: Vec<_> = l.vertices().map(|v| xy(&v.location)).collect();
                    open.push((points[0], *points.last().unwrap()));
                }
            }
            other => panic!("unexpected {other:?}"),
        }
    }
    let same = |a: Point2, b: Point2| a.distance(b) < 1e-6;
    for &(a, z) in &open {
        for q in [a, z] {
            let uses = open
                .iter()
                .flat_map(|&(a, z)| [a, z])
                .filter(|&r| same(q, r))
                .count();
            assert_eq!(uses, 2, "{q:?} does not join exactly two ends");
        }
    }
    while let Some((start, mut at)) = open.pop() {
        while !same(at, start) {
            let i = open
                .iter()
                .position(|&(a, z)| same(a, at) || same(z, at))
                .expect("the loop continues");
            let (a, z) = open.remove(i);
            at = if same(a, at) { z } else { a };
        }
        closed += 1;
    }
    closed
}

fn svg_closed_paths(d: &Drawing2d) -> (usize, usize) {
    let mut bytes = Vec::new();
    write_svg(d, Sink::Memory(&mut bytes)).expect("write");
    let text = String::from_utf8(bytes).unwrap();
    usvg::Tree::from_str(&text, &usvg::Options::default()).expect("usvg parses the file");
    (text.matches("<path ").count(), text.matches(" Z\"").count())
}

fn check_three_loops(d: &Drawing2d) {
    assert_eq!(d.layers.len(), 2);
    assert_eq!(d.layers[0].name, OUTLINE_LAYER);
    assert_eq!(d.layers[1].name, HOLES_LAYER);
    assert_eq!(closed_loops(&d.layers[0].curves).len(), 1);
    assert_eq!(closed_loops(&d.layers[1].curves).len(), 2);
    assert_eq!(dxf_loops(d, DxfVersion::R2000), 3);
    assert_eq!(dxf_loops(d, DxfVersion::R12), 3);
    assert_eq!(svg_closed_paths(d), (3, 3));
}

/// Every sampled point of the drawing, back in 3D, lies on the face boundary's plane and the
/// drawing's extent is the plate's.
fn extent(d: &Drawing2d) -> (Point2, Point2) {
    let mut curves = d.layers.iter().flat_map(|l| &l.curves);
    let mut b = curves.next().unwrap().bbox();
    for c in curves {
        let o = c.bbox();
        b.include_point(o.min);
        b.include_point(o.max);
    }
    (b.min, b.max)
}

#[test]
fn a_face_with_two_round_holes_exports_three_closed_loops() {
    let hole = |x: f64, r: f64| {
        loop_of(vec![Curve2d::Arc {
            center: p(x, 10.0),
            radius: r,
            start_angle: 0.0,
            sweep: -TAU,
        }])
    };
    // A world plane and a tilted one.
    let tilted = Plane::from_normal(
        Point3::new(5.0, -3.0, 2.0),
        Dir3::new_unchecked(Vec3::new(1.0, 2.0, 2.0) / 3.0),
    );
    for plane in [Plane::XY, tilted] {
        let shape = plate(plane, vec![hole(10.0, 4.0), hole(30.0, 2.5)]);
        let faces = caps(&shape, plane.normal.get());
        assert_eq!(faces.len(), 2);
        for f in faces {
            let d = face_drawing(&kernel(), &shape, f).expect("drawing");
            check_three_loops(&d);
            assert_eq!(d.layers[0].curves.len(), 4);
            // The holes are true circles with their radii.
            let mut radii: Vec<f64> = d.layers[1]
                .curves
                .iter()
                .map(|c| match c {
                    Curve2::Circle(c) => c.radius,
                    other => panic!("{other:?}"),
                })
                .collect();
            radii.sort_by(f64::total_cmp);
            assert!((radii[0] - 2.5).abs() < 1e-9 && (radii[1] - 4.0).abs() < 1e-9);
            let (min, max) = extent(&d);
            let size = max - min;
            let (long, short) = (size.x.max(size.y), size.x.min(size.y));
            // The face's own axes may be turned against the sketch's.
            if plane == Plane::XY {
                assert!((long - 40.0).abs() < 1e-9 && (short - 20.0).abs() < 1e-9);
            }
            // Area enclosed by the outline: the plate's, whatever the axes.
            let area = shape.face_area(f);
            assert!((area - (800.0 - PI * (16.0 + 6.25))).abs() < 1e-6, "{area}");
        }
    }
}

#[test]
fn the_drawing_is_seen_from_outside_the_body() {
    // One hole near the u = 0 end: seen from the bottom it must be mirrored against the top.
    let round = |x: f64, y: f64, r: f64| {
        loop_of(vec![Curve2d::Arc {
            center: p(x, y),
            radius: r,
            start_angle: 0.0,
            sweep: -TAU,
        }])
    };
    let shape = plate(
        Plane::XY,
        vec![round(6.0, 5.0, 3.0), round(30.0, 12.0, 1.0)],
    );
    let faces = caps(&shape, Vec3::Z);
    for f in faces {
        let Surface::Plane(s) = shape.surface(f) else {
            unreachable!()
        };
        let sign = if shape.face_reversed(f) { -1.0 } else { 1.0 };
        let outward = s.normal.get() * sign;
        let top = s.origin.z > 2.5;
        assert_eq!(outward.z > 0.0, top, "face {f:?}");

        let d = face_drawing(&kernel(), &shape, f).unwrap();
        // The drawing's frame: (u, v) -> world.
        let y = s.y.get() * sign;
        let world = |q: Point2| s.origin + s.x.get() * q.x + y * q.y;
        assert!(s.x.get().cross(y).dot(outward) > 0.999);
        let mut centres: Vec<Point3> = d.layers[1]
            .curves
            .iter()
            .map(|c| match c {
                Curve2::Circle(c) => world(c.center),
                other => panic!("{other:?}"),
            })
            .collect();
        centres.sort_by(|a, b| a.x.total_cmp(&b.x));
        let z = if top { 5.0 } else { 0.0 };
        assert!(
            centres[0].distance(Point3::new(6.0, 5.0, z)) < 1e-9,
            "{centres:?}"
        );
        assert!(
            centres[1].distance(Point3::new(30.0, 12.0, z)) < 1e-9,
            "{centres:?}"
        );
    }
}

#[test]
fn holes_made_of_arcs_ellipses_and_splines_stay_closed() {
    // A slot (lines and arcs) and a loop of a B-spline and a line.
    let slot = loop_of(vec![
        Curve2d::Line {
            a: p(6.0, 12.0),
            b: p(14.0, 12.0),
        },
        Curve2d::Arc {
            center: p(14.0, 10.0),
            radius: 2.0,
            start_angle: PI / 2.0,
            sweep: -PI,
        },
        Curve2d::Line {
            a: p(14.0, 8.0),
            b: p(6.0, 8.0),
        },
        Curve2d::Arc {
            center: p(6.0, 10.0),
            radius: 2.0,
            start_angle: -PI / 2.0,
            sweep: -PI,
        },
    ]);
    let blob = loop_of(vec![
        Curve2d::BSpline(BSpline2dData {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            poles: vec![p(25.0, 8.0), p(23.0, 18.0), p(37.0, 18.0), p(35.0, 8.0)],
            weights: None,
        }),
        Curve2d::Line {
            a: p(35.0, 8.0),
            b: p(25.0, 8.0),
        },
    ]);
    let shape = plate(Plane::XY, vec![slot, blob]);
    for f in caps(&shape, Vec3::Z) {
        let d = face_drawing(&kernel(), &shape, f).unwrap();
        check_three_loops(&d);
        let holes = &d.layers[1].curves;
        assert!(holes.iter().any(|c| matches!(c, Curve2::Arc(_))));
        assert!(holes.iter().any(|c| matches!(c, Curve2::BSpline(_))));
    }

    // An elliptical hole, and one made of two elliptical arcs.
    let ellipse = |t0: f64, t1: f64| Curve2d::Ellipse {
        center: p(30.0, 10.0),
        major: Vec2::new(4.0, 2.0),
        minor_radius: 2.0,
        t0,
        t1,
    };
    let full = loop_of(vec![Curve2d::Ellipse {
        center: p(10.0, 10.0),
        major: Vec2::new(5.0, 0.0),
        minor_radius: 3.0,
        t0: 0.0,
        t1: -TAU,
    }]);
    let halves = loop_of(vec![ellipse(0.0, -PI), ellipse(-PI, -TAU)]);
    let shape = plate(Plane::XY, vec![full, halves]);
    for f in caps(&shape, Vec3::Z) {
        let d = face_drawing(&kernel(), &shape, f).unwrap();
        check_three_loops(&d);
        assert!(
            d.layers[1]
                .curves
                .iter()
                .all(|c| matches!(c, Curve2::Ellipse(_)))
        );
    }
}

#[test]
fn curved_faces_and_bad_indices_are_refused() {
    let hole = loop_of(vec![Curve2d::Arc {
        center: p(10.0, 10.0),
        radius: 4.0,
        start_angle: 0.0,
        sweep: -TAU,
    }]);
    let shape = plate(Plane::XY, vec![hole]);
    let curved = shape
        .faces()
        .find(|&f| !matches!(shape.surface(f), Surface::Plane(_)))
        .expect("the bore");
    for f in [curved, FaceId(1000)] {
        assert!(matches!(
            face_drawing(&kernel(), &shape, f),
            Err(IoError::InvalidScene { .. })
        ));
    }
}
