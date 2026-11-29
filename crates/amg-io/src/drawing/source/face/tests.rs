//! Kernel curve segments to plane coordinates (no OCCT needed).
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code; exact radii are compared bit for bit"
)]

use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg, Tag};
use amg_core::{Dir3, Plane, Point2, Point3, Vec3};
use amg_sketch::geom::Curve2;

use super::curve2;

/// A tilted drawing plane.
fn plane() -> Plane {
    Plane::from_normal(
        Point3::new(1.0, -2.0, 3.0),
        Dir3::new_unchecked(Vec3::new(1.0, 2.0, 2.0) / 3.0),
    )
}

/// A conic frame in `plane`, its x axis turned by `angle`, seen from the front or the back.
fn frame(plane: &Plane, u: f64, v: f64, angle: f64, back: bool) -> Plane {
    let origin = plane.origin + plane.x.get() * u + plane.y.get() * v;
    let x = plane.x.get() * angle.cos() + plane.y.get() * angle.sin();
    let normal = if back {
        -plane.normal.get()
    } else {
        plane.normal.get()
    };
    Plane {
        origin,
        x: Dir3::new_unchecked(x),
        y: Dir3::new_unchecked(normal.cross(x)),
        normal: Dir3::new_unchecked(normal),
    }
}

/// The 2D curve runs through the same points as the segment, from `t0` to `t1`.
fn check(seg: &CurveSeg, plane: &Plane) -> Curve2 {
    let c = curve2(seg, plane).expect("converts");
    let (a, b) = c.param_range();
    for i in 0..=32 {
        let s = f64::from(i) / 32.0;
        let q: Point2 = c.eval(a + s * (b - a));
        let world = plane.origin + plane.x.get() * q.x + plane.y.get() * q.y;
        let want = seg
            .curve
            .point_at(seg.t0 + s * (seg.t1 - seg.t0))
            .expect("evaluable");
        assert!(world.distance(want) < 1e-9, "{c:?} at {s}: {world} {want}");
    }
    c
}

fn seg(curve: Curve3, t0: f64, t1: f64) -> CurveSeg {
    CurveSeg {
        curve,
        t0,
        t1,
        tag: Tag(0),
    }
}

#[test]
fn lines_circles_and_ellipses_keep_their_points_and_direction() {
    let plane = plane();
    let line = Curve3::Line {
        origin: plane.origin + plane.x.get() * 2.0,
        dir: plane.y,
    };
    assert!(matches!(
        check(&seg(line, 4.0, -1.0), &plane),
        Curve2::Line(_)
    ));
    for back in [false, true] {
        let circle = Curve3::Circle {
            frame: frame(&plane, 1.0, 2.0, 0.7, back),
            radius: 3.0,
        };
        for (t0, t1) in [(0.2, 2.0), (5.0, 1.0)] {
            let c = check(&seg(circle.clone(), t0, t1), &plane);
            assert!(matches!(c, Curve2::Arc(_)), "{c:?}");
        }
        let full = curve2(&seg(circle, 0.0, std::f64::consts::TAU), &plane).unwrap();
        assert!(matches!(full, Curve2::Circle(c) if c.radius == 3.0));
        let ellipse = Curve3::Ellipse {
            frame: frame(&plane, -1.0, 0.5, 2.1, back),
            major_radius: 4.0,
            minor_radius: 1.5,
        };
        for (t0, t1) in [(0.2, 2.0), (5.0, 1.0)] {
            let c = check(&seg(ellipse.clone(), t0, t1), &plane);
            assert!(matches!(c, Curve2::Ellipse(_)), "{c:?}");
        }
    }
}

#[test]
fn bsplines_are_trimmed_to_the_segment() {
    let plane = plane();
    let at = |u: f64, v: f64| plane.origin + plane.x.get() * u + plane.y.get() * v;
    let spline = |weights: Option<Vec<f64>>| {
        Curve3::BSpline(BSplineCurveData {
            degree: 2,
            // A knot range that does not start at 0.
            knots: vec![2.0, 3.0, 5.0],
            mults: vec![3, 1, 3],
            poles: vec![at(0.0, 0.0), at(1.0, 3.0), at(4.0, 2.0), at(5.0, -1.0)],
            weights,
            periodic: false,
        })
    };
    for weights in [None, Some(vec![1.0, 2.0, 0.5, 1.0])] {
        for (t0, t1) in [(2.0, 5.0), (2.5, 4.5), (4.5, 2.5), (5.0, 2.0)] {
            let c = check(&seg(spline(weights.clone()), t0, t1), &plane);
            assert!(matches!(c, Curve2::BSpline(_)));
        }
    }
    assert!(curve2(&seg(Curve3::Other, 0.0, 1.0), &plane).is_err());
}
