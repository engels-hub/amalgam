//! BREP-19: `mass_props` of solids with faces whose surface is not a B-spline but whose
//! parametrisation has knots, here linear extrusions of B-spline curves: the walls of
//! `make_thin_face` along ellipses and splines (offset curves become B-splines) and plain
//! extrusions of sketch splines. BRepGProp integrated such a face as one smooth span (the
//! 15 × 9 ellipse wall of SOL-18 read 740.13 mm³ for 765.81, 3.4 % low).
//!
//! References are closed forms: a wall's cross-section is its thickness times the length of
//! its mid line, which a mid line `d` to the left of a smooth chain turning by `θ` shortens by
//! `θ·d` (a closed counter-clockwise chain turns by 2π). Curve lengths and areas come from
//! Gauss–Legendre quadrature of the input curves, per knot span. The spline wall is also
//! compared with fine meshes (1e-4 and 5e-5 mm).
#![cfg(feature = "occt")]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code"
)]

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use amg_brep::geom::{
    BSpline2dData, Curve2d, Loop2, PlanarProfile, ProfileEdge2, Tag, ThinProfile,
};
use amg_brep::{
    BrepKernel, CheckOpts, Dir3, JobCtx, KernelConfig, Line3, MassProps, OcctKernel, Plane, Point2,
    Point3, PrismExtent, PrismOpts, Shape, TessQuality, Tolerance, Validate, Vec3,
};
use amg_core::Vec2;

/// Done-when 1 and 2.
const REL: f64 = 1e-6;
const H: f64 = 10.0;
const TOL: Tolerance = Tolerance::DEFAULT;

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Always,
        ..KernelConfig::default()
    })
}

#[track_caller]
fn assert_rel(what: &str, got: f64, want: f64, rel: f64) -> f64 {
    let e = (got - want).abs() / want.abs();
    assert!(e <= rel, "{what}: {got} != {want} (rel {e:.2e})");
    e
}

/// The SOL-18 ellipse: semi-axes 15 and 9, counter-clockwise.
fn ellipse() -> Curve2d {
    Curve2d::Ellipse {
        center: Point2::ZERO,
        major: Vec2::new(15.0, 0.0),
        minor_radius: 9.0,
        t0: 0.0,
        t1: TAU,
    }
}

/// Perimeter of the 15 × 9 ellipse (trapezoid rule, exact to round-off on a periodic
/// integrand).
fn ellipse_perimeter() -> f64 {
    let n = 4096;
    (0..n)
        .map(|i| {
            let t = TAU * f64::from(i) / f64::from(n);
            (15.0 * t.sin()).hypot(9.0 * t.cos())
        })
        .sum::<f64>()
        * TAU
        / f64::from(n)
}

/// A cubic S-curve with two interior knots that turns left by `atan(1.2)` overall; its
/// curvature radius stays above 8.4 mm, so walls up to 5 mm on either side are valid.
fn spline() -> BSpline2dData {
    BSpline2dData {
        degree: 3,
        knots: vec![0.0, 0.0, 0.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0, 1.0, 1.0, 1.0],
        poles: [
            (0.0, 0.0),
            (15.0, 0.0),
            (30.0, 12.0),
            (45.0, -12.0),
            (60.0, 0.0),
            (70.0, 12.0),
        ]
        .map(|(x, y)| Point2::new(x, y))
        .to_vec(),
        weights: None,
    }
}

const SPLINE_TURN: f64 = 0.876_058_050_598_193_4; // atan(1.2)

/// de Boor's algorithm: the point at `t` of the degree-`deg` spline whose poles `d` are the
/// ones of knot span `span` (`knots[span] <= t < knots[span + 1]`).
fn de_boor(mut d: Vec<Point2>, deg: usize, knots: &[f64], span: usize, t: f64) -> Point2 {
    for r in 1..=deg {
        for j in (r..=deg).rev() {
            let i = span - deg + j;
            let a = (t - knots[i]) / (knots[i + 1 + deg - r] - knots[i]);
            d[j] = Point2::new(
                (1.0 - a) * d[j - 1].x + a * d[j].x,
                (1.0 - a) * d[j - 1].y + a * d[j].y,
            );
        }
    }
    d[deg]
}

/// Point and first derivative of a clamped non-rational B-spline.
fn eval(s: &BSpline2dData, t: f64) -> (Point2, Vec2) {
    let p = s.degree as usize;
    let k = &s.knots;
    let n = s.poles.len();
    let span = (p..n).rfind(|&i| k[i] <= t).unwrap();
    let point = de_boor(s.poles[span - p..=span].to_vec(), p, k, span, t);
    // The derivative: degree p - 1 on the knots without the first, poles p·ΔP/Δk.
    let dpoles = (span - p + 1..=span)
        .map(|i| {
            let f = p as f64 / (k[i + p] - k[i]);
            Point2::new(
                f * (s.poles[i].x - s.poles[i - 1].x),
                f * (s.poles[i].y - s.poles[i - 1].y),
            )
        })
        .collect();
    let d = de_boor(dpoles, p - 1, &k[1..], span - 1, t);
    (point, Vec2::new(d.x, d.y))
}

/// `∫ f(t) dt` over every knot span, 16 pieces of 8-point Gauss–Legendre each.
fn integrate(s: &BSpline2dData, f: impl Fn(Point2, Vec2) -> f64) -> f64 {
    const X: [f64; 4] = [
        0.183_434_642_495_649_8,
        0.525_532_409_916_329,
        0.796_666_477_413_626_7,
        0.960_289_856_497_536_3,
    ];
    const W: [f64; 4] = [
        0.362_683_783_378_362,
        0.313_706_645_877_887_3,
        0.222_381_034_453_374_5,
        0.101_228_536_290_376_3,
    ];
    let mut sum = 0.0;
    for w in s.knots.windows(2) {
        if w[1] <= w[0] {
            continue;
        }
        let m = 16;
        for piece in 0..m {
            let a = w[0] + (w[1] - w[0]) * f64::from(piece) / f64::from(m);
            let b = w[0] + (w[1] - w[0]) * f64::from(piece + 1) / f64::from(m);
            let (c, h) = (0.5 * (a + b), 0.5 * (b - a));
            for (x, wt) in X.iter().zip(W) {
                for t in [c - h * x, c + h * x] {
                    let (p, d) = eval(s, t);
                    sum += wt * h * f(p, d);
                }
            }
        }
    }
    sum
}

fn spline_length() -> f64 {
    integrate(&spline(), |_, d| d.length())
}

fn wall(curve: Curve2d, closed: bool, left: f64, right: f64) -> Shape {
    let k = kernel();
    let p = ThinProfile {
        plane: Plane::XY,
        chain: vec![ProfileEdge2 {
            curve,
            tag: Tag(10),
        }],
        closed,
        left,
        right,
        end_tags: [Tag(1), Tag(2)],
    };
    let face = k.make_thin_face(&p, &TOL).unwrap().build.face;
    extrude(&face)
}

fn extrude(face: &Shape) -> Shape {
    let k = kernel();
    let s = k
        .prism(
            face,
            &PrismExtent::Vector(Vec3::new(0.0, 0.0, H)),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            &JobCtx::detached(),
        )
        .unwrap()
        .shape;
    assert!(k.check(&s, &CheckOpts::default()).valid);
    assert_eq!(s.solids().len(), 1);
    s
}

fn mass(s: &Shape) -> MassProps {
    kernel().mass_props(s).unwrap()
}

/// Volume of a closed triangle mesh of `s` at `linear` mm deflection.
fn mesh_volume(s: &Shape, linear: f64) -> f64 {
    let q = TessQuality {
        linear,
        angular: 0.05,
        relative: false,
        min_size: 0.0,
        max_linear_abs: None,
    };
    let m = kernel().tessellate(s, &q, &JobCtx::detached()).unwrap();
    m.tris
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

#[test]
fn the_sol18_ellipse_wall_is_exact() {
    // Done-when 1 (ellipse): t 1, h 10, centred, against t·h·perimeter.
    let s = wall(ellipse(), true, 0.5, 0.5);
    let len = ellipse_perimeter();
    let t0 = Instant::now();
    let m = mass(&s);
    let dt = t0.elapsed();
    let e = assert_rel("volume", m.volume, len * H, REL);
    println!(
        "ellipse wall: volume {:.12} (exact {:.12}, rel {e:.2e}), OCCT whole-shape adaptive {:.6}, fixed order {:.6}, mass_props {dt:?}",
        m.volume,
        len * H,
        s.volume_adaptive(amg_brep::MASS_PROPS_EPS).unwrap(),
        s.volume().unwrap()
    );
    // Both caps (t·L each) and both walls (h times inner plus outer length, 2L).
    assert_rel("area", m.area, 2.0 * len + 2.0 * H * len, REL);
    // Symmetric about the z axis, half way up.
    let c = m.centroid;
    assert!(c.x.abs() < 1e-9 && c.y.abs() < 1e-9, "{c:?}");
    assert!((c.z - 0.5 * H).abs() < 1e-9, "{c:?}");
    for (i, j) in [(0, 1), (0, 2), (1, 2)] {
        assert!(
            m.inertia.col(j)[i].abs() < 1e-9 * m.inertia.col(0)[0],
            "{:?}",
            m.inertia
        );
    }
}

#[test]
fn the_spline_wall_matches_its_length_and_a_fine_mesh() {
    // Done-when 1 (spline): t 1, h 10, centred, against t·h·L and fine meshes.
    let s = wall(Curve2d::BSpline(spline()), false, 0.5, 0.5);
    let want = spline_length() * H;
    let m = mass(&s);
    let e = assert_rel("volume", m.volume, want, REL);
    // The mesh's own chord error is about its deflection times the area (2.6e-6 relative at
    // 1e-4 mm, from below): it closes in on `mass_props` as it is refined, and is within
    // the bound at 5e-5 mm.
    let t0 = Instant::now();
    let coarse = mesh_volume(&s, 1e-4);
    let mesh_time = t0.elapsed();
    let fine = mesh_volume(&s, 5e-5);
    let ec = (coarse - m.volume).abs() / m.volume;
    let em = assert_rel("5e-5 mm mesh volume", m.volume, fine, REL);
    assert!(em < ec, "the finer mesh is closer: {em:.2e} vs {ec:.2e}");
    assert!(
        coarse < fine && fine < m.volume,
        "meshes approach from below"
    );
    println!(
        "spline wall: volume {:.12} (t·h·L {want:.12}, rel {e:.2e}); 1e-4 mm mesh {coarse:.12} (rel {ec:.2e}, {mesh_time:?}), 5e-5 mm mesh {fine:.12} (rel {em:.2e}); OCCT whole-shape adaptive {:.6}",
        m.volume,
        s.volume_adaptive(amg_brep::MASS_PROPS_EPS).unwrap()
    );
}

#[test]
fn offset_walls_from_half_to_five_millimetres() {
    // Done-when 2: ellipse and spline walls on either side and centred.
    let perimeter = ellipse_perimeter();
    let len = spline_length();
    let mut worst: f64 = 0.0;
    for t in [0.5, 1.0, 2.0, 3.5, 5.0] {
        for (left, right) in [(t, 0.0), (0.0, t), (0.5 * t, 0.5 * t)] {
            // Mid line `d` to the left of the chain.
            let d = 0.5 * (left - right);
            let cases = [
                (
                    "ellipse",
                    wall(ellipse(), true, left, right),
                    t * (perimeter - TAU * d),
                ),
                (
                    "spline",
                    wall(Curve2d::BSpline(spline()), false, left, right),
                    t * (len - SPLINE_TURN * d),
                ),
            ];
            for (what, s, section) in cases {
                let m = mass(&s);
                let e = assert_rel(
                    &format!("{what} t {t} left {left} right {right}"),
                    m.volume,
                    section * H,
                    REL,
                );
                worst = worst.max(e);
            }
        }
    }
    println!("offset walls: worst volume error {worst:.2e}");
}

/// [`spline`] closed by two more poles: a closed cubic with four interior knots, and its
/// planar face (counter-clockwise, `x >= 0`).
fn closed_spline() -> (BSpline2dData, Shape) {
    let mut closed = spline();
    let first = closed.poles[0];
    closed.poles.push(Point2::new(35.0, 40.0));
    closed.poles.push(first);
    closed.knots = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
    let faces = kernel()
        .make_planar_faces(
            &[PlanarProfile {
                plane: Plane::XY,
                outer: Loop2 {
                    edges: vec![ProfileEdge2 {
                        curve: Curve2d::BSpline(closed.clone()),
                        tag: Tag(1),
                    }],
                },
                holes: vec![],
            }],
            &TOL,
        )
        .unwrap();
    (closed, faces[0].face.clone())
}

#[test]
fn an_extruded_closed_spline_is_exact() {
    // Not a thin wall: a plain extrusion of a closed sketch spline has the same lateral face
    // (a linear extrusion of a B-spline curve with knots).
    let (closed, face) = closed_spline();
    // Area by Green's theorem: ½∮ x dy − y dx.
    let area = 0.5 * integrate(&closed, |p, d| p.x * d.y - p.y * d.x);
    let s = extrude(&face);
    let m = mass(&s);
    let e = assert_rel("volume", m.volume, area * H, REL);
    let c = m.centroid;
    println!(
        "extruded spline: volume {:.12} (area·h {:.12}, rel {e:.2e}), OCCT whole-shape adaptive {:.6}",
        m.volume,
        area * H,
        s.volume_adaptive(amg_brep::MASS_PROPS_EPS).unwrap(),
    );
    assert!((c.z - 0.5 * H).abs() < 1e-9, "{c:?}");
    // Centroid in the plane: (∮ x²/2 dy, −∮ y²/2 dx) / area. BRepGProp's first moments of the
    // planar caps are off here (3.4e-4 mm in y; the face alone 1.3e-3 mm) although their area
    // is exact: the integration along B-spline boundary pcurves, not the spans this WP fixes
    // (S02 log 2026-11-28, BREP-19 leftovers). Guarded loosely until that is fixed.
    let cx = 0.5 * integrate(&closed, |p, d| p.x * p.x * d.y) / area;
    let cy = -0.5 * integrate(&closed, |p, d| p.y * p.y * d.x) / area;
    println!(
        "extruded spline centroid error ({:.2e}, {:.2e}) mm",
        c.x - cx,
        c.y - cy
    );
    assert!(
        (c.x - cx).abs() < 1e-3 && (c.y - cy).abs() < 1e-3,
        "{c:?} vs ({cx}, {cy})"
    );
}

#[test]
fn a_revolved_closed_spline_matches_pappus() {
    // A revolution of a B-spline meridian: knots in v, the same unreported spans.
    let (closed, face) = closed_spline();
    let k = kernel();
    // A half turn about the line x = -5 along y.
    let axis = Line3 {
        point: Point3::new(-5.0, 0.0, 0.0),
        dir: Dir3::new_unchecked(Vec3::Y),
    };
    let s = k
        .revol(&face, &axis, PI, &JobCtx::detached())
        .unwrap()
        .shape;
    assert!(k.check(&s, &CheckOpts::default()).valid);
    // Pappus: angle times the first moment of the section about the axis, ∮ (x + 5)²/2 dy.
    let moment = 0.5 * integrate(&closed, |p, d| (p.x + 5.0) * (p.x + 5.0) * d.y);
    let m = mass(&s);
    let e = assert_rel("volume", m.volume, PI * moment, REL);
    println!(
        "revolved spline: volume {:.12} (Pappus {:.12}, rel {e:.2e}), OCCT whole-shape adaptive {:.6}",
        m.volume,
        PI * moment,
        s.volume_adaptive(amg_brep::MASS_PROPS_EPS).unwrap(),
    );
}
