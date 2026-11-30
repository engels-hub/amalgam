//! S20 KH-18: rails and centerlines in the loft builder `robust::loft::build`.
//!
//! - Done-when 1: the corpus run is `kernel_corpus::full_loft_corpus` (strategy `builder`,
//!   rails and centerline cases included).
//! - Done-when 2: rails reproduced within `fit_tol` and lateral faces watertight (the sewn
//!   result's largest tolerance stays at the 1e-5 mm sewing tolerance):
//!   `rails_*` tests.
//! - Done-when 3: `a_rail_missing_a_section_gives_rail_miss`.
//! - Done-when 4: `centerline_loft_keeps_sections_and_does_not_flip` (sections exact, frame
//!   angle between neighbouring skinned sections ≤ 5°).
//! - The OCCT `GeomFill_Gordon` engine alone: `occt_gordon_engine_builds_rails`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    reason = "tests"
)]

use std::f64::consts::{PI, TAU};

use amg_brep::geom::{Curve3, CurveSeg, Tag};
use amg_brep::robust::corpus::loft::spline_wire;
use amg_brep::robust::loft::{
    Guide, LoftEngine, LoftError, LoftOutput, LoftSpec, SectionInput, build, build_with,
    centerline_skin_sections,
};
use amg_brep::robust::{RetryPolicy, RobustCtx, StrategyId, Validation, validate};
use amg_brep::{BrepKernel, CheckOpts, KernelConfig, OCCT_BACKEND, OcctKernel, Shape};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_jobs::JobCtx;
use amg_nurbs::skin::Section;

const TOL: Tolerance = Tolerance::DEFAULT;
const FIT_TOL: f64 = 1e-5;

fn kernel() -> Option<OcctKernel> {
    if OCCT_BACKEND {
        Some(OcctKernel::new(KernelConfig::default()))
    } else {
        eprintln!("SKIP: needs the occt feature");
        None
    }
}

/// A closed polyline through `pts`.
fn polygon(k: &dyn BrepKernel, pts: &[Point3]) -> Shape {
    let n = pts.len();
    let segs: Vec<CurveSeg> = (0..n)
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % n]);
            CurveSeg {
                curve: Curve3::Line {
                    origin: a,
                    dir: Dir3::new(b - a, &TOL).unwrap(),
                },
                t0: 0.0,
                t1: a.distance(b),
                tag: Tag(i as u64),
            }
        })
        .collect();
    k.make_wire(&segs, &TOL).unwrap().shape
}

/// A full circle of radius `r` on `frame` (one edge).
fn circle(k: &dyn BrepKernel, frame: Plane, r: f64) -> Shape {
    let seg = CurveSeg {
        curve: Curve3::Circle { frame, radius: r },
        t0: 0.0,
        t1: TAU,
        tag: Tag(0),
    };
    k.make_wire(&[seg], &TOL).unwrap().shape
}

fn ngon(n: usize, r: f64, z: f64) -> Vec<Point3> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            Point3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

fn run(k: &dyn BrepKernel, spec: &LoftSpec) -> Result<LoftOutput, LoftError> {
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    build(k, spec, &RetryPolicy::recompute(), &cx)
}

/// BRepCheck valid and one closed solid; returns the result's largest tolerance.
fn assert_valid_solid(k: &dyn BrepKernel, s: &Shape) -> f64 {
    let report = k.check(
        s,
        &CheckOpts {
            self_interference: true,
        },
    );
    assert!(report.valid, "{:?}", report.problems);
    let gate = Validation {
        require_solid: true,
        ..Validation::default()
    };
    let max_tol = validate(k, s, &gate).unwrap();
    assert_eq!(s.solids().len(), 1);
    max_tol
}

/// Largest distance from `n` samples of every edge of `w` to `s`.
fn dev(k: &dyn BrepKernel, s: &Shape, w: &Shape, n: u32) -> f64 {
    let mut worst: f64 = 0.0;
    for e in w.edges() {
        let (c, t0, t1) = w.curve(e).unwrap();
        for i in 0..=n {
            let p = c
                .point_at(t0 + (t1 - t0) * f64::from(i) / f64::from(n))
                .unwrap();
            worst = worst.max(k.closest_point(s, p).unwrap().distance);
        }
    }
    worst
}

/// A rail through vertex angle `angle` of sections of circumradius `rs[i]` at heights `zs[i]`,
/// bulging by `bulge` mm half way between neighbours.
fn rail(k: &dyn BrepKernel, angle: f64, zs: &[f64], rs: &[f64], bulge: f64) -> Shape {
    let d = Vec3::new(angle.cos(), angle.sin(), 0.0);
    let at = |z: f64, r: f64| Point3::new(0.0, 0.0, z) + d * r;
    let mut pts = vec![at(zs[0], rs[0])];
    for i in 1..zs.len() {
        pts.push(at(
            0.5 * (zs[i - 1] + zs[i]),
            0.5 * (rs[i - 1] + rs[i]) + bulge,
        ));
        pts.push(at(zs[i], rs[i]));
    }
    spline_wire(k, &pts).unwrap()
}

struct RailsCase {
    spec: LoftSpec,
    rails: Vec<Shape>,
    sections: Vec<Shape>,
}

/// Three hexagons with rails through vertices 0 and 2 (bulging out and in).
fn hexagons_with_rails(k: &dyn BrepKernel) -> RailsCase {
    let zs = [0.0, 12.0, 25.0];
    let rs = [8.0, 6.0, 7.0];
    let sections: Vec<Shape> = (0..3).map(|i| polygon(k, &ngon(6, rs[i], zs[i]))).collect();
    let rails = vec![
        rail(k, 0.0, &zs, &rs, 2.0),
        rail(k, 2.0 * TAU / 6.0, &zs, &rs, -1.0),
    ];
    let mut spec = LoftSpec::new(sections.iter().cloned().map(SectionInput::Wire).collect());
    spec.guide = Guide::Rails(rails.clone());
    RailsCase {
        spec,
        rails,
        sections,
    }
}

fn check_rails_result(k: &dyn BrepKernel, case: &RailsCase, out: &LoftOutput, what: &str) {
    let max_tol = assert_valid_solid(k, &out.result.shape);
    let rail_dev = case
        .rails
        .iter()
        .map(|r| dev(k, &out.result.shape, r, 48))
        .fold(0.0, f64::max);
    let section_dev = case
        .sections
        .iter()
        .map(|s| dev(k, &out.result.shape, s, 24))
        .fold(0.0, f64::max);
    eprintln!(
        "{what}: engine {:?}, rails within {rail_dev:.3e} mm, sections within {section_dev:.3e} \
         mm (reported {:.3e}), largest tolerance {max_tol:.3e} mm, {} faces",
        out.engine,
        out.max_section_error,
        out.result.shape.faces().len()
    );
    assert!(rail_dev <= FIT_TOL, "{what}: rail deviation {rail_dev}");
    assert!(
        section_dev <= FIT_TOL,
        "{what}: section deviation {section_dev}"
    );
    assert!(out.max_section_error <= FIT_TOL);
    // Watertight: sewing at fit_tol added no tolerance above it.
    assert!(max_tol <= FIT_TOL, "{what}: tolerance {max_tol}");
}

// ---------------------------------------------------------------------------------------------
// Rails (Done-when 2, 3)

#[test]
fn rails_on_hexagons_are_reproduced_and_watertight() {
    let Some(k) = kernel() else { return };
    let case = hexagons_with_rails(&k);
    let out = run(&k, &case.spec).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
    check_rails_result(&k, &case, &out, "hexagons, 2 rails");
    // The rails moved the surface: the plain loft misses the bulging rail.
    let mut plain = case.spec.clone();
    plain.guide = Guide::None;
    let p = run(&k, &plain).unwrap();
    let miss = dev(&k, &p.result.shape, &case.rails[0], 48);
    eprintln!("the loft without rails misses rail 0 by {miss:.3} mm");
    assert!(miss > 0.5);
}

#[test]
fn a_rail_on_circles_is_reproduced() {
    let Some(k) = kernel() else { return };
    let zs = [0.0, 15.0, 30.0];
    let rs = [10.0, 8.0, 10.0];
    let sections: Vec<Shape> = (0..3)
        .map(|i| {
            circle(
                &k,
                Plane::from_normal(Point3::new(0.0, 0.0, zs[i]), Dir3::Z),
                rs[i],
            )
        })
        .collect();
    // Off every circle's seam, bulging outward.
    let rails = vec![rail(&k, 1.0, &zs, &rs, 3.0)];
    let mut spec = LoftSpec::new(sections.iter().cloned().map(SectionInput::Wire).collect());
    spec.guide = Guide::Rails(rails.clone());
    let case = RailsCase {
        spec,
        rails,
        sections,
    };
    let out = run(&k, &case.spec).unwrap();
    check_rails_result(&k, &case, &out, "circles, 1 rail");
}

#[test]
fn every_vertex_railed_square_lofts() {
    let Some(k) = kernel() else { return };
    let zs = [0.0, 20.0];
    let rs = [10.0, 10.0];
    let sections: Vec<Shape> = zs.iter().map(|z| polygon(&k, &ngon(4, 10.0, *z))).collect();
    // Pinched corners (the handmade `rails-pinched-square` idea), all four railed.
    let rails: Vec<Shape> = (0..4)
        .map(|i| rail(&k, TAU * f64::from(i) / 4.0, &zs, &rs, -2.0))
        .collect();
    let mut spec = LoftSpec::new(sections.iter().cloned().map(SectionInput::Wire).collect());
    spec.guide = Guide::Rails(rails.clone());
    let case = RailsCase {
        spec,
        rails,
        sections,
    };
    let out = run(&k, &case.spec).unwrap();
    check_rails_result(&k, &case, &out, "square, 4 rails");
    // Pinched: smaller than the prism.
    let v = k.mass_props(&out.result.shape).unwrap().volume;
    assert!(v < 200.0 * 20.0 && v > 0.5 * 200.0 * 20.0, "volume {v}");
}

#[test]
fn a_rail_missing_a_section_gives_rail_miss() {
    let Some(k) = kernel() else { return };
    let mut case = hexagons_with_rails(&k);
    // Rail 1 ends 0.5 mm off the last section's vertex.
    let zs = [0.0, 12.0, 25.0];
    let rs = [8.0, 6.0, 7.5];
    let missing = rail(&k, 2.0 * TAU / 6.0, &zs, &rs, -1.0);
    case.spec.guide = Guide::Rails(vec![case.rails[0].clone(), missing]);
    match run(&k, &case.spec) {
        Err(LoftError::RailMiss {
            rail,
            section,
            distance,
        }) => {
            eprintln!("RailMiss rail {rail} section {section} distance {distance:.4}");
            assert_eq!((rail, section), (1, 2));
            // The closest approach is to an edge next to the vertex: below the 0.5 mm offset.
            assert!(distance > 0.4 && distance <= 0.5, "{distance}");
        }
        other => panic!("{:?}", other.map(|o| o.engine)),
    }
    // A rail that misses the middle section.
    let off = rail(&k, 0.0, &[0.0, 12.0, 25.0], &[8.0, 6.0, 7.0], 2.0);
    let shifted = Guide::Rails(vec![off]);
    let mut spec = case.spec.clone();
    spec.sections[1] = SectionInput::Wire(polygon(&k, &ngon(6, 6.3, 12.0)));
    spec.guide = shifted;
    let Err(e @ LoftError::RailMiss { .. }) = run(&k, &spec) else {
        panic!("expected RailMiss");
    };
    assert!(
        matches!(
            e,
            LoftError::RailMiss {
                rail: 0,
                section: 1,
                ..
            }
        ),
        "{e}"
    );
    assert_eq!(e.section(), Some(1));
    assert_eq!(
        e.class(),
        amg_brep::capture::FailureClass::SectionPreprocess
    );
}

#[test]
fn occt_gordon_engine_builds_rails() {
    let Some(k) = kernel() else { return };
    let case = hexagons_with_rails(&k);
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    let out = build_with(
        &k,
        &case.spec,
        &[StrategyId::LoftOcctGordon],
        &RetryPolicy::recompute(),
        &cx,
    )
    .unwrap();
    assert_eq!(out.engine, LoftEngine::OcctGordon);
    assert_eq!(out.report.accepted, Some(StrategyId::LoftOcctGordon));
    check_rails_result(&k, &case, &out, "hexagons, 2 rails, OCCT GeomFill_Gordon");
}

// ---------------------------------------------------------------------------------------------
// Centerline (Done-when 4)

/// A section frame at `p` with normal `t` (the section plane).
fn frame(p: Point3, t: Vec3) -> Plane {
    Plane::from_normal(p, Dir3::new(t, &TOL).unwrap())
}

/// A non-planar centerline: a quarter-turn helix-like spline from the origin.
fn helix_points() -> Vec<Point3> {
    (0..=12)
        .map(|i| {
            let a = 0.5 * PI * f64::from(i) / 12.0;
            Point3::new(40.0 * a.cos() - 40.0, 40.0 * a.sin(), 15.0 * a)
        })
        .collect()
}

/// The angle between the first vertex directions of neighbouring sections after carrying the
/// first one over by the rotation that takes its normal onto the next one's (a discrete
/// rotation-minimising transport): a twist flip shows as a jump.
fn frame_steps_deg(sections: &[Section]) -> Vec<f64> {
    let info: Vec<(Vec3, Vec3)> = sections
        .iter()
        .map(|s| {
            let Section::Chain(c) = s else {
                panic!("point section")
            };
            let pts: Vec<Point3> = c
                .iter()
                .flat_map(|seg| {
                    let (a, b) = seg.domain();
                    (0..16).map(move |i| seg.eval(a + (b - a) * f64::from(i) / 16.0))
                })
                .collect();
            let centre = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) / pts.len() as f64;
            let mut n = Vec3::ZERO;
            for i in 0..pts.len() {
                n += (pts[i] - centre).cross(pts[(i + 1) % pts.len()] - centre);
            }
            let r = (c[0].start() - centre).normalize();
            (n.normalize(), r)
        })
        .collect();
    info.windows(2)
        .map(|w| {
            let ((n0, r0), (n1, r1)) = (w[0], w[1]);
            // Rodrigues rotation taking n0 onto n1, applied to r0.
            let axis = n0.cross(n1);
            let s = axis.length();
            let c = n0.dot(n1);
            let carried = if s < 1e-15 {
                r0
            } else {
                let k = axis / s;
                r0 * c + k.cross(r0) * s + k * k.dot(r0) * (1.0 - c)
            };
            carried
                .cross(r1)
                .length()
                .atan2(carried.dot(r1))
                .to_degrees()
        })
        .collect()
}

#[test]
fn centerline_loft_keeps_sections_and_does_not_flip() {
    let Some(k) = kernel() else { return };
    let path_pts = helix_points();
    let path = spline_wire(&k, &path_pts).unwrap();
    let path_curve = amg_brep::nurbs_conv::wire_to_chain(&path)
        .unwrap()
        .remove(0);
    // Four rectangles perpendicular to the path at its ends and two inner points, each turned
    // a little in its plane.
    let (t0, t1) = path_curve.domain();
    let mut sections = Vec::new();
    for (i, f) in [0.0, 0.35, 0.7, 1.0].into_iter().enumerate() {
        let t = t0 + (t1 - t0) * f;
        let d = path_curve.derivs(t, 1);
        let fr = frame(d[0], d[1]);
        let turn = 0.1 * i as f64;
        let (x, y) = (fr.x.get(), fr.y.get());
        let (u, v) = (
            x * turn.cos() + y * turn.sin(),
            y * turn.cos() - x * turn.sin(),
        );
        let (a, b) = (6.0, 3.5);
        let corners = [
            d[0] + u * a + v * b,
            d[0] - u * a + v * b,
            d[0] - u * a - v * b,
            d[0] + u * a - v * b,
        ];
        sections.push(polygon(&k, &corners));
    }
    let mut spec = LoftSpec::new(sections.iter().cloned().map(SectionInput::Wire).collect());
    spec.guide = Guide::Centerline { path, per_gap: 4 };
    let out = run(&k, &spec).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
    assert_valid_solid(&k, &out.result.shape);
    let section_dev = sections
        .iter()
        .map(|s| dev(&k, &out.result.shape, s, 24))
        .fold(0.0, f64::max);
    assert!(section_dev <= FIT_TOL, "section deviation {section_dev}");
    assert!(out.max_section_error <= FIT_TOL);
    // The skinned sections: the originals exactly, intermediates on the RMF.
    let skinned = centerline_skin_sections(&k, &spec, &TOL).unwrap();
    assert_eq!(skinned.len(), 4 + 3 * 4);
    let steps = frame_steps_deg(&skinned);
    let worst = steps.iter().copied().fold(0.0, f64::max);
    eprintln!(
        "centerline loft: sections within {section_dev:.3e} mm, {} skinned sections, largest \
         frame step {worst:.3} deg, steps {steps:.2?}",
        skinned.len()
    );
    assert!(worst <= 5.0, "frame step {worst} deg");
    // Volume close to the section area times the path length (Pappus, constant area).
    let len = path_curve.arc_length(None, 1e-9);
    let v = k.mass_props(&out.result.shape).unwrap().volume;
    let pappus = 12.0 * 7.0 * len;
    eprintln!("volume {v:.3}, area x length {pappus:.3}");
    assert!((v - pappus).abs() / pappus < 0.02, "{v} vs {pappus}");
}

#[test]
fn centerline_loft_follows_an_arc_better_than_without_it() {
    let Some(k) = kernel() else { return };
    // Constant circles perpendicular to a 120° arc of radius 40 (Pappus: area × arc length).
    let r_path = 40.0;
    let turn = 120f64.to_radians();
    let arc = CurveSeg {
        curve: Curve3::Circle {
            frame: Plane {
                origin: Point3::new(r_path, 0.0, 0.0),
                x: Dir3::new(Vec3::new(-1.0, 0.0, 0.0), &TOL).unwrap(),
                y: Dir3::Z,
                normal: Dir3::new(Vec3::new(0.0, 1.0, 0.0), &TOL).unwrap(),
            },
            radius: r_path,
        },
        t0: 0.0,
        t1: turn,
        tag: Tag(0),
    };
    let path = k.make_wire(&[arc], &TOL).unwrap().shape;
    let at = |phi: f64| {
        let p = Point3::new(r_path - r_path * phi.cos(), 0.0, r_path * phi.sin());
        let t = Vec3::new(phi.sin(), 0.0, phi.cos());
        (p, t)
    };
    let sections: Vec<Shape> = (0..4)
        .map(|i| {
            let (p, t) = at(turn * f64::from(i) / 3.0);
            circle(&k, frame(p, t), 5.0)
        })
        .collect();
    let mut spec = LoftSpec::new(sections.iter().cloned().map(SectionInput::Wire).collect());
    spec.guide = Guide::Centerline { path, per_gap: 4 };
    let out = run(&k, &spec).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
    assert_valid_solid(&k, &out.result.shape);
    let pappus = PI * 25.0 * r_path * turn;
    let v = k.mass_props(&out.result.shape).unwrap().volume;
    let mut plain = spec.clone();
    plain.guide = Guide::None;
    let vp = k
        .mass_props(&run(&k, &plain).unwrap().result.shape)
        .unwrap()
        .volume;
    let (e, ep) = ((v - pappus) / pappus, (vp - pappus) / pappus);
    eprintln!("arc centerline: volume error {e:.3e} with, {ep:.3e} without the centerline");
    assert!(e.abs() < 1e-3 && e.abs() < ep.abs(), "{e} {ep}");
}
