//! S20 KH-08: the loft builder `robust::loft::build`.
//!
//! - Done-when 1: the corpus run is `kernel_corpus::full_loft_corpus` (strategy `builder`).
//! - Done-when 2: every `Ok` here passes BRepCheck; closed sections give one closed solid
//!   (`closed_sections_give_closed_solids`), open ones a shell.
//! - Done-when 3: sections within `fit_tol` (`LoftOutput::max_section_error` and an independent
//!   B-rep measure); exact-oracle volumes (prism, frustum, cone) within 1e-6 relative.
//! - Done-when 4: G1/G2 end conditions to an adjacent planar and cylindrical face, measured on
//!   the B-rep with OCCT's `eval_surface` (`end_conditions_*`).
//! - Done-when 5: the engine is recorded (`fallback_*`), a final failure is dumped with its
//!   `LoftSpecRecord` (`failures_are_captured`).
//! - Done-when 6: `typical_loft_is_fast_enough` (6 sections × 8 edges; release numbers from the
//!   `loft_build` bench).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    reason = "tests"
)]

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use amg_brep::geom::{Curve3, CurveSeg, FaceBounds, Surface, Tag};
use amg_brep::robust::loft::{
    EndSpec, LoftEngine, LoftError, LoftSpec, LoftSpecRecord, SectionInput, SectionProblem, build,
};
use amg_brep::robust::{
    AttemptOutcome, Rejection, RetryPolicy, RobustCtx, StrategyId, Validation, validate,
};
use amg_brep::{
    BrepKernel, CheckOpts, FaceId, KernelConfig, OCCT_BACKEND, OcctKernel, Shape, SubKind,
};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_jobs::JobCtx;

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

fn plane_at(origin: Point3, normal: Dir3) -> Plane {
    Plane::from_normal(origin, normal)
}

fn xy(z: f64) -> Plane {
    Plane {
        origin: Point3::new(0.0, 0.0, z),
        x: Dir3::X,
        y: Dir3::Y,
        normal: Dir3::Z,
    }
}

/// A circle of radius `r` on `frame`, in `arcs` arcs.
fn circle(k: &dyn BrepKernel, frame: &Plane, r: f64, arcs: usize) -> Shape {
    let segs: Vec<CurveSeg> = (0..arcs)
        .map(|i| CurveSeg {
            curve: Curve3::Circle {
                frame: *frame,
                radius: r,
            },
            t0: TAU * i as f64 / arcs as f64,
            t1: TAU * (i + 1) as f64 / arcs as f64,
            tag: Tag(i as u64),
        })
        .collect();
    k.make_wire(&segs, &TOL).unwrap().shape
}

/// A polyline through `pts` (closed when `closed`).
fn polyline(k: &dyn BrepKernel, pts: &[Point3], closed: bool) -> Shape {
    let n = if closed { pts.len() } else { pts.len() - 1 };
    let segs: Vec<CurveSeg> = (0..n)
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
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

/// A regular `n`-gon of circumradius `r` at height `z`, turned by `phase`.
fn ngon(n: usize, r: f64, z: f64, phase: f64) -> Vec<Point3> {
    (0..n)
        .map(|i| {
            let a = phase + TAU * i as f64 / n as f64;
            Point3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

fn wire(s: Shape) -> SectionInput {
    SectionInput::Wire(s)
}

fn run(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
) -> Result<amg_brep::robust::loft::LoftOutput, LoftError> {
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    build(k, spec, &RetryPolicy::recompute(), &cx)
}

/// BRepCheck valid (self-interference included) and, for `solid`, one closed solid.
fn assert_valid(k: &dyn BrepKernel, s: &Shape, solid: bool) {
    let report = k.check(
        s,
        &CheckOpts {
            self_interference: true,
        },
    );
    assert!(report.valid, "{:?}", report.problems);
    let gate = Validation {
        require_solid: solid,
        ..Validation::default()
    };
    validate(k, s, &gate).unwrap();
    if solid {
        assert_eq!(s.solids().len(), 1);
    } else {
        assert!(s.solids().is_empty());
    }
}

/// The largest distance from points of `section` (its edges sampled on their curves) to `s`.
fn section_dev(k: &dyn BrepKernel, s: &Shape, section: &Shape) -> f64 {
    let mut worst: f64 = 0.0;
    for e in section.edges() {
        let (c, t0, t1) = section.curve(e).unwrap();
        for i in 0..=24 {
            let p = c.point_at(t0 + (t1 - t0) * f64::from(i) / 24.0).unwrap();
            worst = worst.max(k.closest_point(s, p).unwrap().distance);
        }
    }
    worst
}

fn volume(k: &dyn BrepKernel, s: &Shape) -> f64 {
    k.mass_props(s).unwrap().volume
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

// ---------------------------------------------------------------------------------------------
// Done-when 2 and 3

#[test]
fn square_to_circle_is_a_valid_solid_with_exact_sections() {
    let Some(k) = kernel() else { return };
    let square = polyline(&k, &ngon(4, 10.0, 0.0, PI / 4.0), true);
    let round = circle(&k, &xy(15.0), 6.0, 1);
    let top = polyline(&k, &ngon(4, 8.0, 30.0, 0.3), true);
    let spec = LoftSpec::new(vec![
        wire(square.clone()),
        wire(round.clone()),
        wire(top.clone()),
    ]);
    let out = run(&k, &spec).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
    assert_eq!(out.report.accepted, Some(StrategyId::LoftOwn));
    assert_valid(&k, &out.result.shape, true);
    let dev = [&square, &round, &top]
        .iter()
        .map(|w| section_dev(&k, &out.result.shape, w))
        .fold(0.0, f64::max);
    eprintln!(
        "square → circle → square: section error {:.3e} (builder) / {dev:.3e} mm (B-rep)",
        out.max_section_error
    );
    assert!(out.max_section_error <= FIT_TOL);
    assert!(dev <= FIT_TOL, "{dev}");
    // Roles: two caps, the rest lateral.
    let caps = out
        .result
        .history
        .roles
        .iter()
        .filter(|(_, r)| matches!(r, amg_brep::OpRole::LoftSection { .. }))
        .count();
    assert_eq!(caps, 2);
}

#[test]
fn exact_oracle_volumes() {
    let Some(k) = kernel() else { return };
    // Translated pentagon: a prism (smooth loft of two sections is ruled).
    let base = ngon(5, 7.0, 0.0, 0.1);
    let shift = Vec3::new(2.0, -1.0, 12.0);
    let top: Vec<Point3> = base.iter().map(|p| *p + shift).collect();
    let area = 0.5 * 5.0 * 49.0 * (TAU / 5.0).sin();
    let prism = LoftSpec::new(vec![
        wire(polyline(&k, &base, true)),
        wire(polyline(&k, &top, true)),
    ]);
    let out = run(&k, &prism).unwrap();
    assert_valid(&k, &out.result.shape, true);
    let v_prism = volume(&k, &out.result.shape);
    let e_prism = rel(v_prism, area * shift.z);
    // Similar ruled squares: a frustum, V = h/3 (A1 + A2 + √(A1 A2)).
    let (a, b, h) = (10.0, 4.0, 9.0);
    let mut frustum = LoftSpec::new(vec![
        wire(polyline(&k, &ngon(4, a, 0.0, 0.0), true)),
        wire(polyline(&k, &ngon(4, b, h, 0.0), true)),
    ]);
    frustum.ruled = true;
    let out = run(&k, &frustum).unwrap();
    assert_valid(&k, &out.result.shape, true);
    let (a1, a2) = (2.0 * a * a, 2.0 * b * b);
    let v_frustum = volume(&k, &out.result.shape);
    let e_frustum = rel(v_frustum, h / 3.0 * (a1 + a2 + (a1 * a2).sqrt()));
    // Circle to apex: a cone.
    let cone = LoftSpec::new(vec![
        wire(circle(&k, &xy(0.0), 5.0, 2)),
        SectionInput::Point(Point3::new(0.0, 0.0, 8.0)),
    ]);
    let out = run(&k, &cone).unwrap();
    assert_valid(&k, &out.result.shape, true);
    let v_cone = volume(&k, &out.result.shape);
    let e_cone = rel(v_cone, PI * 25.0 * 8.0 / 3.0);
    eprintln!("exact oracles: prism {e_prism:.2e}, frustum {e_frustum:.2e}, cone {e_cone:.2e}");
    for e in [e_prism, e_frustum, e_cone] {
        assert!(e <= 1e-6, "{e}");
    }
}

#[test]
fn closed_sections_give_closed_solids_and_open_ones_shells() {
    let Some(k) = kernel() else { return };
    // A closed loft: four circles around the z axis (a ring, no caps).
    let ring: Vec<SectionInput> = (0..4)
        .map(|i| {
            let a = TAU * f64::from(i) / 4.0;
            let centre = Point3::new(20.0 * a.cos(), 20.0 * a.sin(), 0.0);
            let normal = Dir3::new(Vec3::new(-a.sin(), a.cos(), 0.0), &TOL).unwrap();
            wire(circle(
                &k,
                &plane_at(centre, normal),
                4.0 + f64::from(i % 2),
                1,
            ))
        })
        .collect();
    let mut spec = LoftSpec::new(ring);
    spec.closed = true;
    let out = run(&k, &spec).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
    assert_valid(&k, &out.result.shape, true);
    // Open sections: a shell.
    let open = LoftSpec::new(vec![
        wire(polyline(
            &k,
            &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(10.0, 0.0, 0.0),
                Point3::new(10.0, 8.0, 0.0),
            ],
            false,
        )),
        wire(polyline(
            &k,
            &[
                Point3::new(0.0, 0.0, 9.0),
                Point3::new(12.0, 1.0, 9.0),
                Point3::new(11.0, 9.0, 9.0),
            ],
            false,
        )),
    ]);
    let out = run(&k, &open).unwrap();
    assert_valid(&k, &out.result.shape, false);
    // One face per matched segment (the corners are 46 % and 51 % along: split, not reused).
    assert_eq!(out.result.shape.count(SubKind::Face), 3);
}

#[test]
fn preprocessing_errors_do_not_fall_through() {
    let Some(k) = kernel() else { return };
    let a = polyline(&k, &ngon(4, 5.0, 0.0, 0.0), true);
    let b = polyline(
        &k,
        &[
            Point3::new(0.0, 0.0, 5.0),
            Point3::new(3.0, 0.0, 5.0),
            Point3::new(3.0, 3.0, 5.0),
        ],
        false,
    );
    let err = run(&k, &LoftSpec::new(vec![wire(a), wire(b)])).unwrap_err();
    assert!(
        matches!(
            err,
            LoftError::Section {
                section: 1,
                reason: SectionProblem::MixedClosedOpen
            }
        ),
        "{err:?}"
    );
}

#[test]
fn cancellation_is_reported() {
    let Some(k) = kernel() else { return };
    let spec = LoftSpec::new(vec![
        wire(circle(&k, &xy(0.0), 5.0, 1)),
        wire(circle(&k, &xy(5.0), 3.0, 1)),
    ]);
    let job = JobCtx::detached();
    job.cancel_token().cancel();
    let cx = RobustCtx::new(&job);
    let err = build(&k, &spec, &RetryPolicy::recompute(), &cx).unwrap_err();
    assert!(matches!(err, LoftError::Cancelled(_)), "{err:?}");
}

// ---------------------------------------------------------------------------------------------
// Done-when 4: end conditions measured on the B-rep

/// The faces of `s` on a B-spline surface.
fn bspline_faces(s: &Shape) -> Vec<FaceId> {
    s.faces()
        .filter(|f| matches!(s.surface(*f), Surface::BSpline(_)))
        .collect()
}

/// At `p` on the result's lateral boundary: (angle between the loft normal and `target_n`,
/// loft normal curvature along `d`, convex-positive against `target_n`'s side).
fn loft_at(k: &dyn BrepKernel, s: &Shape, p: Point3, target_n: Vec3, d: Vec3) -> (f64, f64) {
    for f in bspline_faces(s) {
        let (uv, q) = k.project_point_on_face(s, f, p).unwrap();
        if q.distance(p) > 1e-6 {
            continue;
        }
        let sp = k.eval_surface(s, f, uv).unwrap();
        let n = sp.normal.get();
        let flip = if n.dot(target_n) < 0.0 { -1.0 } else { 1.0 };
        let angle = (n.dot(target_n).abs()).min(1.0).acos();
        let t = (d - n * d.dot(n)).normalize();
        let c = t.dot(sp.dir_min.normalize());
        let kn = sp.k_min * c * c + sp.k_max * (1.0 - c * c);
        return (angle, flip * kn);
    }
    panic!("no lateral face at {p:?}");
}

#[test]
fn end_conditions_to_a_cylinder_side_face() {
    let Some(k) = kernel() else { return };
    let (r, h) = (10.0, 20.0);
    let cyl = k.make_cylinder(&xy(0.0), r, h, TAU).unwrap().shape;
    let side = cyl
        .faces()
        .find(|f| matches!(cyl.surface(*f), Surface::Cylinder { .. }))
        .unwrap();
    for smooth in [false, true] {
        let face = (cyl.clone(), side);
        let mut spec = LoftSpec::new(vec![
            wire(circle(&k, &xy(h), r, 2)),
            wire(circle(&k, &xy(h + 15.0), 6.0, 2)),
            wire(circle(&k, &xy(h + 25.0), 8.0, 2)),
        ]);
        spec.start = if smooth {
            EndSpec::Smooth { face, weight: 1.0 }
        } else {
            EndSpec::Tangent { face, weight: 1.0 }
        };
        let out = run(&k, &spec).unwrap();
        assert_eq!(out.engine, LoftEngine::Own);
        assert_valid(&k, &out.result.shape, true);
        let (mut g1, mut g2): (f64, f64) = (0.0, 0.0);
        for i in 0..100 {
            let a = TAU * (f64::from(i) + 0.37) / 100.0;
            let p = Point3::new(r * a.cos(), r * a.sin(), h);
            let radial = Vec3::new(a.cos(), a.sin(), 0.0);
            let (angle, kn) = loft_at(&k, &out.result.shape, p, radial, Vec3::Z);
            g1 = g1.max(angle);
            // The cylinder does not bend along its rulings: κ_n = 0 (relative to 1/r).
            g2 = g2.max(kn.abs() * r);
        }
        eprintln!("cylinder side, smooth = {smooth}: G1 {g1:.2e} rad, G2 {g2:.2e} relative");
        assert!(g1 <= 1e-6, "{g1}");
        if smooth {
            assert!(g2 <= 1e-5, "{g2}");
        }
    }
}

#[test]
fn end_conditions_to_a_planar_face() {
    let Some(k) = kernel() else { return };
    let (r, h) = (10.0, 20.0);
    let cyl = k.make_cylinder(&xy(0.0), r, h, TAU).unwrap().shape;
    let top = cyl
        .faces()
        .find(|f| match cyl.surface(*f) {
            Surface::Plane(p) => p.origin.z > h - 1e-9,
            _ => false,
        })
        .unwrap();
    for smooth in [false, true] {
        let face = (cyl.clone(), top);
        // Tangent to the top disc: the loft leaves the rim outward in the disc's plane.
        let mut spec = LoftSpec::new(vec![
            wire(circle(&k, &xy(h), r, 2)),
            wire(circle(&k, &xy(h + 10.0), 18.0, 2)),
            wire(circle(&k, &xy(h + 20.0), 20.0, 2)),
        ]);
        spec.start = if smooth {
            EndSpec::Smooth { face, weight: 0.5 }
        } else {
            EndSpec::Tangent { face, weight: 0.5 }
        };
        let out = run(&k, &spec).unwrap();
        assert_eq!(out.engine, LoftEngine::Own);
        assert_valid(&k, &out.result.shape, true);
        let (mut g1, mut g2): (f64, f64) = (0.0, 0.0);
        for i in 0..100 {
            let a = TAU * (f64::from(i) + 0.37) / 100.0;
            let p = Point3::new(r * a.cos(), r * a.sin(), h);
            let radial = Vec3::new(a.cos(), a.sin(), 0.0);
            let (angle, kn) = loft_at(&k, &out.result.shape, p, Vec3::Z, radial);
            g1 = g1.max(angle);
            g2 = g2.max(kn.abs() * r);
        }
        eprintln!("planar top, smooth = {smooth}: G1 {g1:.2e} rad, G2 {g2:.2e} relative");
        assert!(g1 <= 1e-6, "{g1}");
        if smooth {
            assert!(g2 <= 1e-5, "{g2}");
        }
    }
}

#[test]
fn smooth_end_condition_continues_a_cylinder_across_a_ruling() {
    // G2 where the target curvature is not zero: a half cylinder (axis z, y ≥ 0) continued
    // across its ruling x = r, y = 0 by an open loft (a shell).
    let Some(k) = kernel() else { return };
    let (r, len) = (10.0, 30.0);
    let half = k
        .make_face(
            &Surface::Cylinder {
                frame: xy(0.0),
                radius: r,
            },
            &FaceBounds::UvRect {
                u0: 0.0,
                u1: PI,
                v0: 0.0,
                v1: len,
            },
            1e-7,
        )
        .unwrap()
        .face;
    let line_at =
        |x: f64, y: f64| polyline(&k, &[Point3::new(x, y, 0.0), Point3::new(x, y, len)], false);
    for smooth in [false, true] {
        // Three sections: with two, `loft_surfaces` cannot fit G2 (its G1-only helper skin has
        // too few points for the cubic; KH-08 log).
        let mut spec = LoftSpec::new(vec![
            wire(line_at(r, 0.0)),
            wire(line_at(6.0, -12.0)),
            wire(line_at(-2.0, -18.0)),
        ]);
        spec.solid = false;
        let face = (half.clone(), FaceId(0));
        spec.start = if smooth {
            EndSpec::Smooth { face, weight: 1.0 }
        } else {
            EndSpec::Tangent { face, weight: 1.0 }
        };
        let out = run(&k, &spec).unwrap();
        assert_eq!(out.engine, LoftEngine::Own);
        assert_valid(&k, &out.result.shape, false);
        let (mut g1, mut g2): (f64, f64) = (0.0, 0.0);
        for i in 0..100 {
            let z = len * (f64::from(i) + 0.5) / 100.0;
            let p = Point3::new(r, 0.0, z);
            // Cylinder normal at the ruling: +x; the loft leaves toward −y; κ = 1/r (convex).
            let (angle, kn) = loft_at(&k, &out.result.shape, p, Vec3::X, Vec3::NEG_Y);
            g1 = g1.max(angle);
            g2 = g2.max((kn - 1.0 / r).abs() * r);
        }
        eprintln!("cylinder ruling, smooth = {smooth}: G1 {g1:.2e} rad, G2 {g2:.2e} relative");
        assert!(g1 <= 1e-6, "{g1}");
        if smooth {
            assert!(g2 <= 1e-5, "{g2}");
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Done-when 5: engines and failure capture

#[test]
fn fallback_records_the_engine() {
    let Some(k) = kernel() else { return };
    // Explicit v-parameters of the wrong count make the own skin fail (`Degenerate`):
    // `ThruSections` builds the loft.
    let mut spec = LoftSpec::new(vec![
        wire(polyline(&k, &ngon(6, 8.0, 0.0, 0.0), true)),
        wire(circle(&k, &xy(10.0), 5.0, 1)),
        wire(polyline(&k, &ngon(6, 7.0, 20.0, 0.2), true)),
    ]);
    spec.v_params = amg_nurbs::skin::VParams::Explicit(vec![0.0, 1.0]);
    let out = run(&k, &spec).unwrap();
    assert_eq!(out.engine, LoftEngine::OcctThruSections);
    assert_eq!(out.report.attempts.len(), 2);
    assert_eq!(out.report.attempts[0].strategy, StrategyId::LoftOwn);
    let AttemptOutcome::Failed(info) = &out.report.attempts[0].outcome else {
        panic!("{:?}", out.report.attempts[0]);
    };
    assert_eq!(
        info.class,
        amg_brep::capture::FailureClass::SurfaceConstruction
    );
    assert!(
        !out.report.warnings.is_empty(),
        "a non-direct acceptance warns"
    );
    assert_valid(&k, &out.result.shape, true);
    eprintln!(
        "ThruSections fallback: section error {:.3e} mm",
        out.max_section_error
    );
    assert!(out.max_section_error <= 1e-4);
}

#[test]
fn failures_are_captured() {
    let Some(k) = kernel() else { return };
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("kh08-capture");
    let _ = std::fs::remove_dir_all(&dir);
    let recorder =
        amg_brep::capture::FailureRecorder::new(amg_brep::capture::CaptureConfig::in_dir(&dir))
            .unwrap();
    let spec = LoftSpec::new(vec![
        wire(polyline(&k, &ngon(4, 5.0, 0.0, 0.0), true)),
        wire(circle(&k, &xy(10.0), 4.0, 1)),
    ]);
    // A volume bound no result meets: every engine's result is rejected.
    let mut policy = RetryPolicy::recompute();
    policy.validation.volume_bounds = Some((0.0, 1.0));
    let job = JobCtx::detached();
    let mut cx = RobustCtx::new(&job);
    cx.recorder = Some(&recorder);
    let err = build(&k, &spec, &policy, &cx).unwrap_err();
    let LoftError::AllEnginesFailed { report, .. } = &err else {
        panic!("{err:?}");
    };
    let strategies: Vec<StrategyId> = report.attempts.iter().map(|a| a.strategy).collect();
    assert_eq!(
        strategies,
        [
            StrategyId::LoftOwn,
            StrategyId::LoftThruSections,
            StrategyId::LoftPipeShell
        ]
    );
    for a in &report.attempts {
        assert!(
            matches!(
                a.outcome,
                AttemptOutcome::Rejected(Rejection::VolumeOutOfBounds { .. })
            ),
            "{a:?}"
        );
    }
    let dumps = recorder.dumps().unwrap();
    assert_eq!(dumps.len(), 1);
    let manifest = amg_brep::capture::read_manifest(&dumps[0]).unwrap();
    assert_eq!(manifest.op.kind(), "thru_sections");
    assert_eq!(manifest.attempts.len(), 3);
    // The spec record next to the manifest reads back into the same loft.
    let text = std::fs::read_to_string(dumps[0].join("loft").join("spec.json")).unwrap();
    let record: LoftSpecRecord = serde_json::from_str(&text).unwrap();
    let shapes: Vec<Shape> = (0..2)
        .map(|i| {
            let f = std::fs::File::open(dumps[0].join("loft").join(format!("{i}.brep"))).unwrap();
            Shape::read_text(std::io::BufReader::new(f)).unwrap()
        })
        .collect();
    let again = record.to_spec(&shapes).unwrap();
    assert_eq!(again.sections.len(), 2);
    let out = run(&k, &again).unwrap();
    assert_eq!(out.engine, LoftEngine::Own);
}

#[test]
fn spec_records_round_trip() {
    let Some(k) = kernel() else { return };
    let cyl = k.make_cylinder(&xy(0.0), 3.0, 2.0, TAU).unwrap().shape;
    let mut spec = LoftSpec::new(vec![
        wire(circle(&k, &xy(2.0), 3.0, 1)),
        SectionInput::Point(Point3::new(0.0, 0.0, 9.0)),
    ]);
    spec.start = EndSpec::Tangent {
        face: (cyl, FaceId(0)),
        weight: 0.7,
    };
    spec.end = EndSpec::PointTangent {
        normal: Dir3::Z,
        weight: 1.5,
    };
    let (record, shapes) = LoftSpecRecord::from_spec(&spec);
    assert_eq!(shapes.len(), 2);
    let json = serde_json::to_string(&record).unwrap();
    let back: LoftSpecRecord = serde_json::from_str(&json).unwrap();
    assert_eq!(back, record);
    let again = back.to_spec(&shapes).unwrap();
    assert_eq!(LoftSpecRecord::from_spec(&again).0, record);
    assert!(back.to_spec(&shapes[..1]).is_none());
}

// ---------------------------------------------------------------------------------------------
// Done-when 6

/// A typical loft: 6 sections × 8 edges (octagons, turned and scaled).
fn typical(k: &dyn BrepKernel) -> LoftSpec {
    LoftSpec::new(
        (0..6)
            .map(|i| {
                let f = f64::from(i);
                wire(polyline(
                    k,
                    &ngon(8, 10.0 + 3.0 * (f * 1.3).sin(), 8.0 * f, 0.05 * f),
                    true,
                ))
            })
            .collect(),
    )
}

#[test]
fn typical_loft_is_fast_enough() {
    let Some(k) = kernel() else { return };
    let spec = typical(&k);
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    let mut preview = RetryPolicy::interactive();
    preview.validation.brepcheck = false;
    let full = RetryPolicy::recompute();
    let median = |p: &RetryPolicy| {
        let mut times: Vec<f64> = (0..7)
            .map(|_| {
                let t = Instant::now();
                let out = build(&k, &spec, p, &cx).unwrap();
                assert_eq!(out.engine, LoftEngine::Own);
                t.elapsed().as_secs_f64() * 1e3
            })
            .collect();
        times.sort_by(f64::total_cmp);
        times[times.len() / 2]
    };
    let (m_preview, m_full) = (median(&preview), median(&full));
    eprintln!("loft 6 x 8: preview {m_preview:.1} ms, with validation {m_full:.1} ms");
    let (b_preview, b_full) = if cfg!(debug_assertions) {
        (1000.0, 3000.0)
    } else {
        (100.0, 300.0)
    };
    assert!(m_preview < b_preview, "{m_preview} ms");
    assert!(m_full < b_full, "{m_full} ms");
    let out = build(&k, &spec, &full, &cx).unwrap();
    assert_valid(&k, &out.result.shape, true);
    let check = |si: bool| {
        let t = Instant::now();
        let r = k.check(
            &out.result.shape,
            &CheckOpts {
                self_interference: si,
            },
        );
        assert!(r.valid);
        t.elapsed().as_secs_f64() * 1e3
    };
    eprintln!(
        "  BRepCheck {:.1} ms, with self-interference {:.1} ms",
        check(false),
        check(true)
    );
}

// ---------------------------------------------------------------------------------------------
// Done-when 2: self-interference is rejected

/// Runs `spec`; the own attempt must fail with `SelfInterference`, and the loft either fails
/// with interference points or an OCCT engine's result passes OCCT's own analyzer.
fn assert_interference_rejected(k: &dyn BrepKernel, spec: &LoftSpec, what: &str) {
    match run(k, spec) {
        Err(LoftError::AllEnginesFailed {
            diagnostics,
            report,
        }) => {
            let AttemptOutcome::Failed(info) = &report.attempts[0].outcome else {
                panic!("{what}: {:?}", report.attempts[0]);
            };
            assert_eq!(
                info.class,
                amg_brep::capture::FailureClass::SelfInterference,
                "{what}"
            );
            assert!(!diagnostics.self_interference.is_empty(), "{what}");
            eprintln!(
                "{what}: rejected by every engine, {} interference point(s), attempts {:?}",
                diagnostics.self_interference.len(),
                report
                    .attempts
                    .iter()
                    .map(|a| (a.strategy, &a.outcome))
                    .collect::<Vec<_>>()
            );
        }
        Ok(out) => {
            assert_ne!(out.engine, LoftEngine::Own, "{what}");
            let AttemptOutcome::Failed(info) = &out.report.attempts[0].outcome else {
                panic!("{what}: {:?}", out.report.attempts[0]);
            };
            assert_eq!(
                info.class,
                amg_brep::capture::FailureClass::SelfInterference,
                "{what}"
            );
            assert_valid(k, &out.result.shape, true);
            eprintln!("{what}: own engine rejected, {:?} accepted", out.engine);
        }
        Err(e) => panic!("{what}: {e:?}"),
    }
}

#[test]
fn a_loft_through_its_own_cap_is_rejected() {
    let Some(k) = kernel() else { return };
    // Up from a wide disc and back down through it.
    let spec = LoftSpec::new(vec![
        wire(circle(&k, &xy(0.0), 10.0, 1)),
        wire(circle(&k, &xy(10.0), 3.0, 1)),
        wire(circle(&k, &xy(-6.0), 3.0, 1)),
    ]);
    assert_interference_rejected(&k, &spec, "through the cap");
}

#[test]
fn a_loft_crossing_itself_is_rejected() {
    let Some(k) = kernel() else { return };
    // A tube up, over and back horizontally through its own vertical part.
    let at = |x: f64, z: f64, n: Vec3| {
        let n = Dir3::new(n, &TOL).unwrap();
        wire(circle(&k, &plane_at(Point3::new(x, 0.0, z), n), 2.0, 1))
    };
    let spec = LoftSpec::new(vec![
        at(0.0, 0.0, Vec3::Z),
        at(0.0, 20.0, Vec3::Z),
        at(10.0, 30.0, Vec3::X),
        at(20.0, 20.0, Vec3::NEG_Z),
        at(10.0, 10.0, Vec3::NEG_X),
        at(-10.0, 10.0, Vec3::NEG_X),
    ]);
    assert_interference_rejected(&k, &spec, "crossing itself");
}
