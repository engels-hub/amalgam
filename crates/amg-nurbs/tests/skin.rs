//! KH-14 Done-when 1–5: curve compatibility and skinning (S20, nurbs note §5, §8).
//!
//! Property tests (fixed seed, `AMG_SKIN_SEED` overrides) cover "every": exact compatibility,
//! section reproduction and bit-identical shared boundaries. End conditions are checked
//! against analytic planes and cylinders at 100 boundary samples per patch.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stdout,
    clippy::print_stderr,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

mod common;

use amg_nurbs::check;
use amg_nurbs::fit::{self, InterpOpts};
use amg_nurbs::skin::{
    self, CompatMethod, CompatOpts, CrossBoundaryField, EndCondition, Section, SkinOpts, VParams,
};
use amg_nurbs::{
    Dir3, KnotVector, NurbsCurve3, NurbsSurface3, Plane, Point3, Side, Tolerance, UV, Vec3,
    analytic,
};
use common::Rng;
use proptest::prelude::*;
use proptest::test_runner::RngSeed;

const SEED: u64 = 0x4b48_3134;
const TAU: f64 = std::f64::consts::TAU;

fn env_u64(name: &str, default: u64) -> u64 {
    std::env::var(name)
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(default)
}

/// The XY plane moved to `o`.
fn xy_at(o: Vec3) -> Plane {
    Plane {
        origin: o,
        ..Plane::XY
    }
}

fn eps(d: f64) -> f64 {
    1e-12 * d.max(1.0)
}

fn diag_of(curves: &[NurbsCurve3]) -> f64 {
    let pts: Vec<Point3> = curves.iter().flat_map(|c| c.poles().to_vec()).collect();
    common::diag(&pts)
}

/// `c` evaluated at the normalised parameter `t ∈ [0, 1]`.
fn at_unit(c: &NurbsCurve3, t: f64) -> Point3 {
    let (a, b) = c.domain();
    c.eval(if t >= 1.0 { b } else { a + (b - a) * t })
}

fn opts<'a>(v: &'a VParams, compat: &'a CompatOpts) -> SkinOpts<'a> {
    SkinOpts {
        degree_v: 3,
        v_params: v,
        start: EndCondition::Free,
        end: EndCondition::Free,
        closed: false,
        ruled: false,
        compat,
    }
}

// ---- generators ---------------------------------------------------------------------------

/// Random section chain of `k` segments around height `z` (consecutive segments share their
/// end pole exactly). Rational chains mix circular arcs (A7.1) with polynomial segments.
fn chain(r: &mut Rng, k: usize, z: f64, rational: bool) -> Vec<NurbsCurve3> {
    let mut start = Point3::new(r.range(-20.0, 20.0), r.range(-20.0, 20.0), z);
    let mut out = Vec::with_capacity(k);
    for _ in 0..k {
        if rational && r.f() < 0.7 {
            let rad = r.range(3.0, 15.0);
            let n = Dir3::new(
                Vec3::new(r.range(-0.3, 0.3), r.range(-0.3, 0.3), 1.0),
                &Tolerance::DEFAULT,
            )
            .unwrap();
            let x = n.any_orthogonal().get();
            let pl = Plane::from_normal_x(start - x * rad, n, x, &Tolerance::DEFAULT).unwrap();
            let c = analytic::circle_arc(&pl, rad, 0.0, r.range(0.3, 4.5)).unwrap();
            // The arc starts at `start` up to rounding: pin it.
            let mut poles = c.poles().to_vec();
            poles[0] = start;
            let c = NurbsCurve3::new(
                c.degree(),
                c.knots().clone(),
                poles,
                c.weights().map(<[f64]>::to_vec),
            )
            .unwrap();
            start = c.end();
            out.push(c);
            continue;
        }
        let p = r.usize(1, 4);
        let n = r.usize(p + 1, p + 5);
        let knots = common::knots(r, p, n);
        let mut poles = vec![start];
        for _ in 1..n {
            let last = *poles.last().unwrap();
            poles.push(
                last + Point3::new(r.range(-8.0, 12.0), r.range(-8.0, 12.0), r.range(-2.0, 2.0)),
            );
        }
        let c = NurbsCurve3::new(p, knots, poles, None).unwrap();
        start = c.end();
        out.push(c);
    }
    out
}

/// Random loft: 2–6 sections of `k` segments, optional apex ends.
fn sections(r: &mut Rng, k: usize, rational: bool, apex: bool) -> Vec<Section> {
    let ns = r.usize(2, 6);
    let mut s: Vec<Section> = (0..ns)
        .map(|j| {
            let rat = rational && r.f() < 0.7;
            Section::Chain(chain(r, k, 25.0 * j as f64, rat))
        })
        .collect();
    if apex && ns >= 3 {
        if r.f() < 0.5 {
            s[0] = Section::Point(Point3::new(r.range(-5.0, 5.0), r.range(-5.0, 5.0), -20.0));
        } else {
            s[ns - 1] = Section::Point(Point3::new(0.0, 0.0, 25.0 * ns as f64 + 10.0));
        }
    }
    s
}

/// Smooth curve: cubic interpolation of `n` samples of a perturbed ellipse-like arc.
fn smooth(r: &mut Rng, n: usize, z: f64, sweep: f64) -> NurbsCurve3 {
    let (a, b) = (r.range(8.0, 14.0), r.range(6.0, 12.0));
    let ph = r.range(0.0, TAU);
    let amp = r.range(0.0, 1.5);
    let pts: Vec<Point3> = (0..n)
        .map(|i| {
            let t = sweep * i as f64 / (n - 1) as f64;
            Point3::new(
                a * t.cos() + amp * (3.0 * t + ph).sin(),
                b * t.sin(),
                z + amp * (2.0 * t).cos(),
            )
        })
        .collect();
    fit::interpolate(&pts, &InterpOpts::default()).unwrap()
}

// ---- Done-when 1: compatibility ----------------------------------------------------------

fn exact_case(seed: u64) -> f64 {
    let mut r = Rng(seed);
    let m = r.usize(1, 6);
    let curves: Vec<NurbsCurve3> = (0..m)
        .map(|_| {
            let p = r.usize(1, 5);
            let rat = r.f() < 0.5;
            common::curve(&mut r, p, rat)
        })
        .collect();
    let o = CompatOpts {
        exact_pole_limit: Some(usize::MAX),
        ..CompatOpts::default()
    };
    let c = skin::make_compatible(&curves, &o).unwrap();
    assert_eq!(c.method, CompatMethod::Exact);
    let p = curves.iter().map(NurbsCurve3::degree).max().unwrap();
    let k0 = c.curves[0].knots().as_slice();
    let d = diag_of(&curves);
    let mut worst = 0.0f64;
    for (inp, out) in curves.iter().zip(&c.curves) {
        assert_eq!(out.degree(), p);
        assert_eq!(out.domain(), (0.0, 1.0));
        assert!(
            out.knots()
                .as_slice()
                .iter()
                .zip(k0)
                .all(|(a, b)| a.to_bits() == b.to_bits())
        );
        assert_eq!(out.is_rational(), inp.is_rational());
        for t in common::samples(0.0, 1.0, 1000, seed) {
            worst = worst.max((out.eval(t) - at_unit(inp, t)).length() / eps(d));
        }
    }
    assert!(worst <= 1.0, "exact compat deviation {worst}·ε");
    worst
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 256,
        failure_persistence: None,
        rng_seed: RngSeed::Fixed(env_u64("AMG_SKIN_SEED", SEED)),
        ..ProptestConfig::default()
    })]

    /// Every exact output equals its input (1000 samples) within 1e-12·max(1, D).
    #[test]
    fn prop_exact_compat(seed in any::<u64>()) {
        exact_case(seed);
    }
}

#[test]
fn exact_compat_measured_worst() {
    let worst = (0..256u64)
        .map(|s| exact_case(s ^ SEED))
        .fold(0.0, f64::max);
    println!("KH-14 exact compatibility: worst {worst:.3e}·ε over 256 sets");
}

/// Smooth sets with different knots on the approximated path: within `fit_tol`, ≤ max_poles.
fn approx_case(seed: u64) -> (f64, usize) {
    let mut r = Rng(seed);
    let m = r.usize(2, 6);
    let curves: Vec<NurbsCurve3> = (0..m)
        .map(|j| {
            let sweep = r.range(1.0, 5.0);
            smooth(&mut r, 9 + 3 * j, 5.0 * j as f64, sweep)
        })
        .collect();
    let o = CompatOpts {
        exact_pole_limit: Some(0),
        ..CompatOpts::default()
    };
    let c = skin::make_compatible(&curves, &o).unwrap();
    let CompatMethod::Approximated { max_error } = c.method else {
        panic!("expected the approximated path");
    };
    let n = c.curves[0].poles().len();
    assert!(n <= o.max_poles);
    assert!(max_error <= o.fit_tol);
    let tol = Tolerance::DEFAULT;
    let mut worst = 0.0f64;
    for (inp, out) in curves.iter().zip(&c.curves) {
        assert!(!out.is_rational());
        assert_eq!(out.knots(), c.curves[0].knots());
        assert_eq!(out.start(), inp.start());
        assert!((out.end() - inp.end()).length() <= 1e-12 * diag_of(&curves));
        worst = worst.max(check::curve_curve_deviation(out, inp, 400, &tol));
    }
    assert!(
        worst <= o.fit_tol,
        "approximated compat deviation {worst:e}"
    );
    (worst, n)
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 24,
        failure_persistence: None,
        rng_seed: RngSeed::Fixed(env_u64("AMG_SKIN_SEED", SEED)),
        ..ProptestConfig::default()
    })]

    /// Every approximated output is within fit_tol (sampled Hausdorff, 400 samples per side).
    #[test]
    fn prop_approximated_compat(seed in any::<u64>()) {
        approx_case(seed);
    }
}

#[test]
fn approximated_compat_measured() {
    let mut worst = 0.0f64;
    let mut poles = 0;
    for s in 0..24u64 {
        let (w, n) = approx_case(s.wrapping_mul(0x9E37) ^ SEED);
        worst = worst.max(w);
        poles = poles.max(n);
    }
    println!(
        "KH-14 approximated compatibility: worst {worst:.3e} mm (fit_tol 1e-5), max {poles} poles"
    );
}

#[test]
fn approximated_compat_keeps_rational_arcs_planar_and_end_tangents() {
    let a = analytic::circle_arc(&Plane::XY, 10.0, 0.0, 2.0).unwrap();
    let b = analytic::ellipse_arc(&Plane::XY, 14.0, 9.0, 0.3, 2.9).unwrap();
    let o = CompatOpts {
        exact_pole_limit: Some(0),
        ..CompatOpts::default()
    };
    let c = skin::make_compatible(&[a.clone(), b.clone()], &o).unwrap();
    for (inp, out) in [&a, &b].iter().zip(&c.curves) {
        assert!(out.poles().iter().all(|p| p.z.abs() < 1e-12));
        let ti = inp.reparametrized((0.0, 1.0)).derivs(0.0, 1)[1];
        let to = out.derivs(0.0, 1)[1];
        assert!((ti - to).length() <= 1e-9 * ti.length());
        assert!(check::curve_curve_deviation(out, inp, 400, &Tolerance::DEFAULT) <= o.fit_tol);
    }
}

/// Two cubics with disjoint interior knots: the union has `n` poles. The exact path runs at
/// `exact_pole_limit = n`, the approximated path at `n − 1`.
#[test]
fn exact_pole_limit_boundary() {
    let k = |inner: &[f64]| {
        let mut v = vec![0.0; 4];
        v.extend_from_slice(inner);
        v.extend([1.0; 4]);
        KnotVector::new(v).unwrap()
    };
    let mk = |inner: &[f64], dz: f64| {
        let kv = k(inner);
        let n = kv.len() - 4;
        let poles = (0..n)
            .map(|i| Point3::new(i as f64, (i as f64 * 0.7).sin(), dz))
            .collect();
        NurbsCurve3::new(3, kv, poles, None).unwrap()
    };
    let a = mk(&[0.2, 0.4, 0.6], 0.0);
    let b = mk(&[0.3, 0.5, 0.7, 0.8], 1.0);
    let n = 4 + 7;
    for (limit, exact) in [(n, true), (n - 1, false)] {
        let o = CompatOpts {
            exact_pole_limit: Some(limit),
            ..CompatOpts::default()
        };
        let c = skin::make_compatible(&[a.clone(), b.clone()], &o).unwrap();
        assert_eq!(c.method == CompatMethod::Exact, exact, "limit {limit}");
        if exact {
            assert_eq!(c.curves[0].poles().len(), n);
        }
    }
    // Default limit: max(64, 2 × max input poles).
    let c = skin::make_compatible(&[a, b], &CompatOpts::default()).unwrap();
    assert_eq!(c.method, CompatMethod::Exact);
    let many: Vec<NurbsCurve3> = (0..8)
        .map(|j| {
            let inner: Vec<f64> = (1..10)
                .map(|i| (i as f64 + 0.05 * j as f64) / 10.5)
                .collect();
            mk(&inner, j as f64)
        })
        .collect();
    // Union: 8 × 9 distinct interior knots + 4 = 76 poles > 64 = max(64, 2 × 13).
    let c = skin::make_compatible(&many, &CompatOpts::default()).unwrap();
    assert!(matches!(c.method, CompatMethod::Approximated { .. }));
    let o = CompatOpts {
        exact_pole_limit: Some(76),
        ..CompatOpts::default()
    };
    assert_eq!(
        skin::make_compatible(&many, &o).unwrap().method,
        CompatMethod::Exact
    );
}

#[test]
fn approximation_that_cannot_meet_tolerance_reports_too_many_poles() {
    let mut r = Rng(7);
    let curves: Vec<NurbsCurve3> = (0..3).map(|_| common::curve(&mut r, 1, false)).collect();
    let o = CompatOpts {
        fit_tol: 1e-9,
        max_poles: 6,
        exact_pole_limit: Some(0),
    };
    assert!(matches!(
        skin::make_compatible(&curves, &o),
        Err(amg_nurbs::NurbsError::TooManyPoles { limit: 6, .. })
    ));
}

// ---- Done-when 2 + 3: reproduction and shared boundaries ----------------------------------

fn weights_bits(s: &NurbsCurve3) -> Vec<u64> {
    s.weights().map_or_else(
        || vec![1f64.to_bits(); s.poles().len()],
        |w| w.iter().map(|x| x.to_bits()).collect(),
    )
}

fn assert_same_bits(a: &NurbsCurve3, b: &NurbsCurve3, what: &str) {
    let pa: Vec<[u64; 3]> = a
        .poles()
        .iter()
        .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
        .collect();
    let pb: Vec<[u64; 3]> = b
        .poles()
        .iter()
        .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
        .collect();
    assert_eq!(pa, pb, "{what}: poles differ");
    assert_eq!(weights_bits(a), weights_bits(b), "{what}: weights differ");
    assert_eq!(a.knots(), b.knots(), "{what}: knots differ");
}

/// Worst section error (in ε units on the exact path, in mm on the approximated path).
fn reproduction(sections: &[Section], l: &skin::LoftSurfaces, fit_tol: f64) -> f64 {
    let all: Vec<NurbsCurve3> = sections
        .iter()
        .flat_map(|s| match s {
            Section::Chain(c) => c.clone(),
            Section::Point(p) => vec![analytic::line(*p, *p + Vec3::X * 1e-9)],
        })
        .collect();
    let e = eps(diag_of(&all));
    let mut worst = 0.0f64;
    for (j, s) in sections.iter().enumerate() {
        let vj = l.v_params[j];
        for (k, patch) in l.patches.iter().enumerate() {
            match s {
                Section::Point(a) => {
                    for i in 0..=50 {
                        let u = i as f64 / 50.0;
                        let d = (patch.eval(u, vj) - *a).length();
                        assert!(d <= e, "apex {j} not reproduced: {d:e}");
                    }
                }
                Section::Chain(c) => match l.compat[k] {
                    CompatMethod::Exact => {
                        for t in common::samples(0.0, 1.0, 200, (j * 31 + k) as u64) {
                            let d = (patch.eval(t, vj) - at_unit(&c[k], t)).length();
                            worst = worst.max(d / e);
                        }
                    }
                    CompatMethod::Approximated { .. } => {
                        let iso = patch.iso_curve(UV::V, vj);
                        let d = check::curve_curve_deviation(&iso, &c[k], 200, &Tolerance::DEFAULT);
                        assert!(d <= fit_tol, "section {j} patch {k}: {d:e} > fit_tol");
                    }
                },
            }
        }
    }
    worst
}

fn shared_boundaries(l: &skin::LoftSurfaces, seam: bool) {
    let n = l.patches.len();
    for k in 0..n {
        let next = if k + 1 < n {
            k + 1
        } else if seam {
            0
        } else {
            continue;
        };
        assert_same_bits(
            &l.patches[k].boundary(Side::UMax),
            &l.patches[next].boundary(Side::UMin),
            &format!("patches {k}/{next}"),
        );
    }
}

fn skin_case(seed: u64, closed: bool) -> f64 {
    let mut r = Rng(seed);
    let k = r.usize(1, 3);
    let rational = r.f() < 0.5;
    let secs = sections(&mut r, k, rational, !closed);
    let ns = secs.len();
    let v = match r.usize(0, 3) {
        0 => VParams::Centripetal,
        1 => VParams::ChordLength,
        2 => VParams::Uniform,
        _ => {
            let n = if closed { ns + 1 } else { ns };
            VParams::Explicit((0..n).map(|j| j as f64 * 2.0 + r.range(0.0, 0.5)).collect())
        }
    };
    let compat = CompatOpts {
        exact_pole_limit: Some(10_000),
        ..CompatOpts::default()
    };
    let mut o = opts(&v, &compat);
    o.degree_v = r.usize(1, 5);
    o.closed = closed && ns >= 2;
    let l = skin::loft_surfaces(&secs, &o).unwrap();
    assert_eq!(l.patches.len(), k);
    // Only rational sections may fall back to the approximated path (non-positive weights).
    assert!(rational || l.compat.iter().all(|m| *m == CompatMethod::Exact));
    let worst = reproduction(&secs, &l, compat.fit_tol);
    assert!(worst <= 1.0, "section reproduction {worst}·ε");
    if l.compat.iter().all(|m| *m == CompatMethod::Exact) {
        assert!(l.max_section_error <= eps(1e3));
    } else {
        assert!(l.max_section_error <= compat.fit_tol);
    }
    shared_boundaries(&l, false);
    if o.closed {
        // The v-seam: first and last pole columns of every patch are bit-identical.
        for p in &l.patches {
            assert_same_bits(&p.boundary(Side::VMin), &p.boundary(Side::VMax), "v-seam");
        }
    }
    worst
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 128,
        failure_persistence: None,
        rng_seed: RngSeed::Fixed(env_u64("AMG_SKIN_SEED", SEED)),
        ..ProptestConfig::default()
    })]

    /// Every section (and apex) is reproduced at its v-parameter and neighbouring patches
    /// share bit-identical boundaries (open and closed lofts, rational and not).
    #[test]
    fn prop_skin_reproduces_sections(seed in any::<u64>(), closed in any::<bool>()) {
        skin_case(seed, closed);
    }
}

#[test]
fn skin_reproduction_measured_worst() {
    let worst = (0..128u64)
        .map(|s| skin_case(s ^ SEED, s % 3 == 0))
        .fold(0.0, f64::max);
    println!("KH-14 skin section reproduction (exact path): worst {worst:.3e}·ε over 128 lofts");
}

/// Approximated skins (smooth sections with incompatible knots): sections within fit_tol.
#[test]
fn approximated_skin_reproduces_sections() {
    let mut r = Rng(SEED);
    let secs: Vec<Section> = (0..5)
        .map(|j| {
            let z = 12.0 * j as f64;
            let a = smooth(&mut r, 9 + 2 * j, z, 2.0);
            let b = smooth(&mut r, 10 + j, z, 2.0);
            // Second segment starts where the first ends.
            let shift = a.end() - b.start();
            let b = b.transformed(&amg_nurbs::Transform::from_translation(shift));
            Section::Chain(vec![a, b])
        })
        .collect();
    let compat = CompatOpts {
        exact_pole_limit: Some(0),
        ..CompatOpts::default()
    };
    let v = VParams::Centripetal;
    let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    assert!(
        l.compat
            .iter()
            .all(|m| matches!(m, CompatMethod::Approximated { .. }))
    );
    reproduction(&secs, &l, compat.fit_tol);
    shared_boundaries(&l, false);
    assert!(l.max_section_error <= compat.fit_tol);
    println!(
        "KH-14 approximated skin: max_section_error {:.3e} mm",
        l.max_section_error
    );
}

// ---- Done-when 3: G1 across tangent-merged segments ---------------------------------------

/// Max G1 angle across every shared patch boundary (100 samples).
fn g1_across(l: &skin::LoftSurfaces, seam: bool) -> f64 {
    let n = l.patches.len();
    let mut worst = 0.0f64;
    for k in 0..n {
        let next = if k + 1 < n {
            k + 1
        } else if seam {
            0
        } else {
            continue;
        };
        let rep = check::boundary_continuity(
            &l.patches[k],
            Side::UMax,
            &l.patches[next],
            Side::UMin,
            100,
        );
        assert!(rep.g0_max <= 1e-12, "boundary gap {:e}", rep.g0_max);
        worst = worst.max(rep.g1_max_angle);
    }
    worst
}

/// A smooth closed curve split at `cuts` (normalised parameters) into G1 segments.
fn split_at(c: &NurbsCurve3, cuts: &[f64]) -> Vec<NurbsCurve3> {
    let (a, b) = c.domain();
    let mut out = Vec::new();
    let mut rest = c.clone();
    for &t in cuts {
        let (l, r) = rest.split(a + (b - a) * t).unwrap();
        out.push(l);
        rest = r;
    }
    out.push(rest);
    out
}

fn smooth_closed(r: &mut Rng, z: f64) -> NurbsCurve3 {
    let n = r.usize(9, 15);
    let (a, b) = (r.range(8.0, 14.0), r.range(6.0, 12.0));
    let amp = r.range(0.2, 1.5);
    let pts: Vec<Point3> = (0..n)
        .map(|i| {
            let t = TAU * i as f64 / n as f64;
            Point3::new(
                a * t.cos() + amp * (3.0 * t).sin(),
                b * t.sin(),
                z + amp * (2.0 * t).cos(),
            )
        })
        .collect();
    fit::interpolate(
        &pts,
        &InterpOpts {
            closed: true,
            ..InterpOpts::default()
        },
    )
    .unwrap()
}

#[test]
fn g1_across_tangent_merged_segments() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let mut worst_exact = 0.0f64;
    let mut worst_repair = 0.0f64;
    let mut worst_rational = 0.0f64;
    // (a) Exact path: circles split into equal arcs (consistent speed ratios).
    let secs: Vec<Section> = (0..4)
        .map(|j| {
            let pl = xy_at(Vec3::new(0.0, j as f64, 10.0 * j as f64));
            let r = 10.0 + 3.0 * (j as f64 * 1.3).sin();
            Section::Chain(
                (0..3)
                    .map(|i| analytic::circle_arc(&pl, r, i as f64 * TAU / 3.0, TAU / 3.0).unwrap())
                    .collect(),
            )
        })
        .collect();
    let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    assert!(l.compat.iter().all(|m| *m == CompatMethod::Exact));
    shared_boundaries(&l, true);
    worst_exact = worst_exact.max(g1_across(&l, true));
    // (b) Smooth closed splines split at different parameters per section: repair path.
    let mut r = Rng(SEED ^ 0x61);
    for case in 0..8 {
        let secs: Vec<Section> = (0..r.usize(2, 5))
            .map(|j| {
                let c = smooth_closed(&mut r, 9.0 * j as f64);
                let c1 = r.range(0.2, 0.4);
                let c2 = r.range(0.55, 0.8);
                Section::Chain(split_at(&c, &[c1, c2]))
            })
            .collect();
        let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
        // Different speed ratios per section: the repair re-approximates patches.
        assert!(
            l.compat
                .iter()
                .any(|m| matches!(m, CompatMethod::Approximated { .. }))
        );
        shared_boundaries(&l, true);
        reproduction(&secs, &l, compat.fit_tol);
        let g = g1_across(&l, true);
        assert!(g <= 1e-8, "case {case}: G1 {g:e} rad");
        worst_repair = worst_repair.max(g);
    }
    // (c) Rational arcs split at different angles (non-uniform weights): repair path.
    let secs: Vec<Section> = [(10.0, 1.0), (13.0, 2.2), (9.0, 1.7)]
        .iter()
        .enumerate()
        .map(|(j, &(rad, cut))| {
            let pl = xy_at(Vec3::new(0.0, 0.0, 8.0 * j as f64));
            Section::Chain(vec![
                analytic::circle_arc(&pl, rad, 0.0, cut).unwrap(),
                analytic::circle_arc(&pl, rad, cut, TAU - cut).unwrap(),
            ])
        })
        .collect();
    let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    assert!(
        l.compat
            .iter()
            .all(|m| matches!(m, CompatMethod::Approximated { .. }))
    );
    shared_boundaries(&l, true);
    reproduction(&secs, &l, compat.fit_tol);
    worst_rational = worst_rational.max(g1_across(&l, true));
    println!(
        "KH-14 G1 across tangent-merged segments (100 samples per boundary): exact path \
         {worst_exact:.3e} rad, repaired splines {worst_repair:.3e} rad, repaired rational arcs \
         {worst_rational:.3e} rad"
    );
    assert!(worst_exact <= 1e-8 && worst_rational <= 1e-8);
}

// ---- Done-when 4: end conditions ---------------------------------------------------------

/// Plane `n · (x − o) = 0`; directions in the plane, perpendicular to `du`, away from `center`.
struct PlaneField {
    n: Vec3,
    center: Point3,
}

impl CrossBoundaryField for PlaneField {
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3> {
        let d = self.n.cross(du);
        let d = if d.dot(p - self.center) < 0.0 { -d } else { d };
        Dir3::new(d, &Tolerance::DEFAULT)
    }
    fn normal_curvature(&self, _p: Point3, _dir: Dir3) -> Option<(f64, Dir3)> {
        Some((0.0, Dir3::new(self.n, &Tolerance::DEFAULT)?))
    }
}

/// Cylinder of radius `r` about the z axis; directions perpendicular to `du` in the tangent
/// plane, oriented along `toward`.
struct CylField {
    r: f64,
    toward: Vec3,
}

impl CylField {
    fn normal(p: Point3) -> Vec3 {
        Vec3::new(p.x, p.y, 0.0).normalize()
    }
}

impl CrossBoundaryField for CylField {
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3> {
        let d = Self::normal(p).cross(du);
        let d = if d.dot(self.toward) < 0.0 { -d } else { d };
        Dir3::new(d, &Tolerance::DEFAULT)
    }
    fn normal_curvature(&self, p: Point3, dir: Dir3) -> Option<(f64, Dir3)> {
        let n = Self::normal(p);
        let et = Vec3::Z.cross(n);
        let c = dir.get().dot(et);
        Some((-c * c / self.r, Dir3::new(n, &Tolerance::DEFAULT)?))
    }
}

struct EndStats {
    g1: f64,
    g2: f64,
}

/// G1 angle between the skin normal and the target normal, and the relative normal-curvature
/// mismatch along S_v, at 100 samples per patch on the boundary `v = v_end`.
fn end_stats(
    l: &skin::LoftSurfaces,
    at_end: bool,
    target: &dyn Fn(Point3) -> Vec3,
    kappa: &dyn Fn(Point3, Vec3) -> f64,
    d: f64,
) -> EndStats {
    let ve = if at_end {
        *l.v_params.last().unwrap()
    } else {
        l.v_params[0]
    };
    let (mut g1, mut g2) = (0.0f64, 0.0f64);
    for s in &l.patches {
        for i in 0..100 {
            let u = (i as f64 + 0.5) / 100.0;
            let sd = s.derivs(u, ve, 2);
            let p = s.eval(u, ve);
            let n = sd.d[1][0].cross(sd.d[0][1]).normalize();
            let t = target(p);
            g1 = g1.max(n.cross(t).length().atan2(n.dot(t).abs()));
            let sv = sd.d[0][1];
            let n = if n.dot(t) < 0.0 { -n } else { n };
            let k_skin = sd.d[0][2].dot(n) / sv.length_squared();
            let k_t = kappa(p, sv.normalize());
            g2 = g2.max((k_skin - k_t).abs() / k_t.abs().max(1.0 / d));
        }
    }
    EndStats { g1, g2 }
}

fn circle_section(r: f64, z: f64, dx: f64) -> Section {
    let pl = xy_at(Vec3::new(dx, 0.0, z));
    Section::Chain(
        (0..4)
            .map(|i| analytic::circle_arc(&pl, r, i as f64 * TAU / 4.0, TAU / 4.0).unwrap())
            .collect(),
    )
}

#[test]
fn g1_and_g2_to_planes() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let plane = PlaneField {
        n: Vec3::Z,
        center: Point3::ZERO,
    };
    // A non-circular planar spline on z = 0 as well (not exactly representable direction).
    let mut r = Rng(3);
    let spline = smooth_closed(&mut r, 0.0);
    let spline = NurbsCurve3::new(
        spline.degree(),
        spline.knots().clone(),
        spline
            .poles()
            .iter()
            .map(|p| Point3::new(p.x, p.y, 0.0))
            .collect(),
        None,
    )
    .unwrap();
    let starts = [
        circle_section(10.0, 0.0, 0.0),
        Section::Chain(split_at(&spline, &[0.25, 0.5, 0.75])),
    ];
    let mut worst = (0.0f64, 0.0f64);
    for s0 in starts {
        for smooth_end in [false, true] {
            let secs = vec![
                s0.clone(),
                circle_section(14.0, 4.0, 1.0),
                circle_section(15.0, 9.0, 0.0),
            ];
            let mut o = opts(&v, &compat);
            o.start = if smooth_end {
                EndCondition::Smooth {
                    field: &plane,
                    weight: 1.0,
                }
            } else {
                EndCondition::Tangent {
                    field: &plane,
                    weight: 1.0,
                }
            };
            let l = skin::loft_surfaces(&secs, &o).unwrap();
            reproduction(&secs, &l, compat.fit_tol);
            shared_boundaries(&l, true);
            let st = end_stats(&l, false, &|_| Vec3::Z, &|_, _| 0.0, 30.0);
            assert!(st.g1 <= 1e-8, "G1 to plane {:e}", st.g1);
            worst.0 = worst.0.max(st.g1);
            if smooth_end {
                assert!(st.g2 <= 1e-6, "G2 to plane {:e}", st.g2);
                worst.1 = worst.1.max(st.g2);
            }
        }
    }
    println!(
        "KH-14 end conditions vs plane: G1 {:.3e} rad, G2 {:.3e} relative",
        worst.0, worst.1
    );
}

#[test]
fn g1_and_g2_to_cylinders() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let rad = 10.0;
    let mut worst = (0.0f64, 0.0f64);
    // (a) Rim circle of the cylinder at z = 0 and at the end of the loft, leaving along ±z.
    for at_end in [false, true] {
        let field = CylField {
            r: rad,
            toward: if at_end { Vec3::NEG_Z } else { Vec3::Z },
        };
        let mut secs = vec![
            circle_section(rad, 0.0, 0.0),
            circle_section(13.0, 6.0, 2.0),
            circle_section(8.0, 12.0, -1.0),
        ];
        if at_end {
            secs.reverse();
        }
        for smooth_end in [false, true] {
            let c = if smooth_end {
                EndCondition::Smooth {
                    field: &field,
                    weight: 1.3,
                }
            } else {
                EndCondition::Tangent {
                    field: &field,
                    weight: 0.8,
                }
            };
            let mut o = opts(&v, &compat);
            if at_end {
                o.end = c;
            } else {
                o.start = c;
            }
            let l = skin::loft_surfaces(&secs, &o).unwrap();
            reproduction(&secs, &l, compat.fit_tol);
            let st = end_stats(
                &l,
                at_end,
                &|p| CylField::normal(p),
                &|p, d| {
                    let n = CylField::normal(p);
                    let c = d.dot(Vec3::Z.cross(n));
                    -c * c / rad
                },
                30.0,
            );
            assert!(st.g1 <= 1e-8, "G1 to cylinder rim {:e}", st.g1);
            worst.0 = worst.0.max(st.g1);
            if smooth_end {
                assert!(st.g2 <= 1e-6, "G2 to cylinder rim {:e}", st.g2);
                worst.1 = worst.1.max(st.g2);
            }
        }
    }
    // (b) A ruling of the cylinder, leaving circumferentially (κ_n = −1/R).
    let field = CylField {
        r: rad,
        toward: Vec3::Y,
    };
    let line = |x: f64, y: f64| {
        Section::Chain(vec![analytic::line(
            Point3::new(x, y, 0.0),
            Point3::new(x, y, 20.0),
        )])
    };
    let secs = vec![line(rad, 0.0), line(rad - 1.5, 6.0), line(rad - 5.0, 11.0)];
    for smooth_end in [false, true] {
        let mut o = opts(&v, &compat);
        o.start = if smooth_end {
            EndCondition::Smooth {
                field: &field,
                weight: 1.0,
            }
        } else {
            EndCondition::Tangent {
                field: &field,
                weight: 1.0,
            }
        };
        let l = skin::loft_surfaces(&secs, &o).unwrap();
        reproduction(&secs, &l, compat.fit_tol);
        let st = end_stats(
            &l,
            false,
            &|p| CylField::normal(p),
            &|p, d| {
                let n = CylField::normal(p);
                let c = d.dot(Vec3::Z.cross(n));
                -c * c / rad
            },
            30.0,
        );
        assert!(st.g1 <= 1e-8, "G1 to cylinder ruling {:e}", st.g1);
        worst.0 = worst.0.max(st.g1);
        if smooth_end {
            assert!(st.g2 <= 1e-6, "G2 to cylinder ruling {:e}", st.g2);
            worst.1 = worst.1.max(st.g2);
        }
    }
    println!(
        "KH-14 end conditions vs cylinder: G1 {:.3e} rad, G2 {:.3e} relative",
        worst.0, worst.1
    );
}

#[test]
fn point_tangent_apex_is_flat() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let mut worst = 0.0f64;
    for (at_end, normal) in [
        (true, Vec3::Z),
        (false, Vec3::new(0.2, -0.1, 1.0).normalize()),
    ] {
        let apex = Section::Point(Point3::new(0.5, 0.0, if at_end { 9.0 } else { -6.0 }));
        let mut secs = vec![
            circle_section(10.0, 0.0, 0.0),
            circle_section(7.0, 5.0, 0.5),
        ];
        if at_end {
            secs.push(apex);
        } else {
            secs.insert(0, apex);
        }
        let mut o = opts(&v, &compat);
        let c = EndCondition::PointTangent {
            normal: Dir3::new(normal, &Tolerance::DEFAULT).unwrap(),
            weight: 1.0,
        };
        if at_end {
            o.end = c;
        } else {
            o.start = c;
        }
        let l = skin::loft_surfaces(&secs, &o).unwrap();
        reproduction(&secs, &l, compat.fit_tol);
        shared_boundaries(&l, true);
        let ve = if at_end {
            *l.v_params.last().unwrap()
        } else {
            l.v_params[0]
        };
        for s in &l.patches {
            for i in 0..100 {
                let u = (i as f64 + 0.5) / 100.0;
                let sv = s.derivs(u, ve, 1).d[0][1];
                let a = (sv.dot(normal).abs() / sv.length()).asin();
                worst = worst.max(a);
            }
        }
    }
    println!("KH-14 PointTangent apex: S_v off the tangent plane by at most {worst:.3e} rad");
    assert!(worst <= 1e-9);
}

#[test]
fn direction_end_condition() {
    let compat = CompatOpts::default();
    let v = VParams::Uniform;
    let dir = Vec3::new(0.3, 0.0, 1.0).normalize();
    let secs = vec![
        circle_section(10.0, 0.0, 0.0),
        circle_section(8.0, 6.0, 2.0),
        circle_section(9.0, 11.0, 0.0),
    ];
    let mut o = opts(&v, &compat);
    o.start = EndCondition::Direction {
        dir: Dir3::new(dir, &Tolerance::DEFAULT).unwrap(),
        weight: 2.0,
    };
    o.end = EndCondition::Direction {
        dir: Dir3::new(Vec3::NEG_Z, &Tolerance::DEFAULT).unwrap(),
        weight: 1.0,
    };
    let l = skin::loft_surfaces(&secs, &o).unwrap();
    reproduction(&secs, &l, compat.fit_tol);
    for s in &l.patches {
        for i in 0..=20 {
            let u = i as f64 / 20.0;
            let a = s.derivs(u, 0.0, 1).d[0][1];
            assert!(a.normalize().cross(dir).length() < 1e-12);
            assert!(a.dot(dir) > 0.0);
            let b = s.derivs(u, 1.0, 1).d[0][1];
            // At the end, S_v points from the loft interior out through the last section.
            assert!(b.normalize().cross(Vec3::Z).length() < 1e-12 && b.z > 0.0);
        }
    }
}

// ---- Done-when 5: ruled, closed, validation -------------------------------------------------

#[test]
fn two_sections_without_end_conditions_are_ruled() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let mut r = Rng(11);
    for rational in [false, true] {
        let secs = vec![
            Section::Chain(chain(&mut r, 2, 0.0, rational)),
            Section::Chain(chain(&mut r, 2, 20.0, rational)),
        ];
        let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
        for (k, s) in l.patches.iter().enumerate() {
            assert_eq!(s.degree(UV::V), 1);
            assert_eq!(s.poles().nv(), 2);
            let (Section::Chain(a), Section::Chain(b)) = (&secs[0], &secs[1]) else {
                unreachable!()
            };
            let c = skin::make_compatible(&[a[k].clone(), b[k].clone()], &compat).unwrap();
            let ruled = analytic::ruled(&c.curves[0], &c.curves[1]).unwrap();
            let tol = 1e-12 * diag_of(&c.curves);
            for i in 0..=10 {
                for j in 0..=10 {
                    let (u, w) = (i as f64 / 10.0, j as f64 / 10.0);
                    let p = s.eval(u, w);
                    if rational {
                        // Same rulings; the weights of each section may be rescaled, which
                        // only reparametrises v.
                        let (a, b) = (c.curves[0].eval(u), c.curves[1].eval(u));
                        let d = (b - a).normalize();
                        let off = (p - a) - d * (p - a).dot(d);
                        assert!(off.length() < tol, "off the ruling by {:e}", off.length());
                    } else {
                        assert!((p - ruled.eval(u, w)).length() < tol);
                    }
                }
            }
        }
    }
    // `ruled` forces degree 1 for more sections too.
    let secs = vec![
        circle_section(10.0, 0.0, 0.0),
        circle_section(8.0, 6.0, 2.0),
        circle_section(9.0, 11.0, 0.0),
    ];
    let mut o = opts(&v, &compat);
    o.ruled = true;
    let l = skin::loft_surfaces(&secs, &o).unwrap();
    assert!(
        l.patches
            .iter()
            .all(|s| s.degree(UV::V) == 1 && s.poles().nv() == 3)
    );
    reproduction(&secs, &l, compat.fit_tol);
}

#[test]
fn closed_loft_is_periodic_in_v() {
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    // Four tilted circles around the z axis (a torus-like ring).
    let secs: Vec<Section> = (0..4)
        .map(|j| {
            let a = j as f64 * TAU / 4.0;
            let o = Point3::new(20.0 * a.cos(), 20.0 * a.sin(), 0.0);
            let x = Vec3::new(a.cos(), a.sin(), 0.0);
            let n = Dir3::new(Vec3::Z.cross(x), &Tolerance::DEFAULT).unwrap();
            let pl = Plane::from_normal_x(o, n, x, &Tolerance::DEFAULT).unwrap();
            Section::Chain(
                (0..2)
                    .map(|i| {
                        analytic::circle_arc(
                            &pl,
                            4.0 + j as f64 * 0.5,
                            i as f64 * TAU / 2.0,
                            TAU / 2.0,
                        )
                        .unwrap()
                    })
                    .collect(),
            )
        })
        .collect();
    let mut o = opts(&v, &compat);
    o.closed = true;
    let l = skin::loft_surfaces(&secs, &o).unwrap();
    assert_eq!(l.v_params.len(), 5);
    reproduction(&secs, &l, compat.fit_tol);
    shared_boundaries(&l, true);
    for s in &l.patches {
        assert_same_bits(&s.boundary(Side::VMin), &s.boundary(Side::VMax), "v-seam");
        // C1 across the v-seam.
        let [_, (v0, v1)] = s.domain();
        for i in 0..=10 {
            let u = i as f64 / 10.0;
            let a = s.derivs(u, v0, 1).d[0][1];
            let b = s.derivs(u, v1, 1).d[0][1];
            assert!((a - b).length() <= 1e-9 * a.length());
        }
    }
}

#[test]
fn invalid_lofts_are_rejected() {
    use amg_nurbs::NurbsError as E;
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let o = opts(&v, &compat);
    let c = |z| circle_section(10.0, z, 0.0);
    let pt = Section::Point(Point3::new(0.0, 0.0, 5.0));
    let one = Section::Chain(vec![analytic::line(Point3::ZERO, Point3::X)]);
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0)], &o),
        Err(E::Degenerate(_))
    ));
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), pt.clone(), c(9.0)], &o),
        Err(E::Incompatible(_))
    ));
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), one], &o),
        Err(E::Incompatible(_))
    ));
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(0.0)], &o),
        Err(E::Degenerate(_))
    ));
    let plane = PlaneField {
        n: Vec3::Z,
        center: Point3::ZERO,
    };
    let mut bad = o;
    bad.end = EndCondition::Tangent {
        field: &plane,
        weight: 1.0,
    };
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0), pt.clone()], &bad),
        Err(E::Degenerate(_))
    ));
    let mut bad = o;
    bad.start = EndCondition::PointTangent {
        normal: Dir3::Z,
        weight: 1.0,
    };
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0)], &bad),
        Err(E::Degenerate(_))
    ));
    let mut bad = o;
    bad.closed = true;
    bad.start = EndCondition::Direction {
        dir: Dir3::Z,
        weight: 1.0,
    };
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0), c(8.0)], &bad),
        Err(E::Degenerate(_))
    ));
    let mut bad = o;
    bad.ruled = true;
    bad.start = EndCondition::Direction {
        dir: Dir3::Z,
        weight: 1.0,
    };
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0)], &bad),
        Err(E::Degenerate(_))
    ));
    let mut bad = o;
    bad.degree_v = 2;
    bad.start = EndCondition::Smooth {
        field: &plane,
        weight: 1.0,
    };
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0), c(8.0)], &bad),
        Err(E::Degenerate(_))
    ));
    let mut bad = o;
    bad.degree_v = 0;
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0)], &bad),
        Err(E::Degree(0))
    ));
    let ex = VParams::Explicit(vec![0.0, 0.0]);
    let bad = opts(&ex, &compat);
    assert!(matches!(
        skin::loft_surfaces(&[c(0.0), c(4.0)], &bad),
        Err(E::Degenerate(_))
    ));
    // Segments that do not meet.
    let gap = Section::Chain(vec![
        analytic::line(Point3::ZERO, Point3::X),
        analytic::line(Point3::new(1.0, 0.1, 0.0), Point3::new(2.0, 0.0, 0.0)),
    ]);
    let ok = Section::Chain(vec![
        analytic::line(Point3::new(0.0, 0.0, 5.0), Point3::new(1.0, 0.0, 5.0)),
        analytic::line(Point3::new(1.0, 0.0, 5.0), Point3::new(2.0, 0.0, 5.0)),
    ]);
    assert!(matches!(
        skin::loft_surfaces(&[gap, ok], &o),
        Err(E::Incompatible(_))
    ));
}

#[test]
fn loft_is_deterministic() {
    let mut r = Rng(99);
    let secs = sections(&mut r, 3, true, true);
    let compat = CompatOpts::default();
    let v = VParams::Centripetal;
    let a = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    let b = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    for (x, y) in a.patches.iter().zip(&b.patches) {
        let bits = |s: &NurbsSurface3| -> Vec<u64> {
            s.poles()
                .as_slice()
                .iter()
                .flat_map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
                .collect()
        };
        assert_eq!(bits(x), bits(y));
    }
}

/// Conic sections with very different weights: homogeneous interpolation would give
/// non-positive skin weights, so the loft falls back to non-rational approximations.
#[test]
fn rational_weight_fallback() {
    let conic = |w: f64, z: f64| {
        let k = KnotVector::bezier(2);
        let poles = vec![
            Point3::new(10.0, 0.0, z),
            Point3::new(10.0, 10.0, z),
            Point3::new(0.0, 10.0, z),
        ];
        Section::Chain(vec![
            NurbsCurve3::new(2, k, poles, Some(vec![1.0, w, 1.0])).unwrap(),
        ])
    };
    let secs = vec![
        conic(0.02, 0.0),
        conic(30.0, 5.0),
        conic(0.02, 10.0),
        conic(30.0, 15.0),
    ];
    let compat = CompatOpts::default();
    let v = VParams::Uniform;
    let l = skin::loft_surfaces(&secs, &opts(&v, &compat)).unwrap();
    println!(
        "KH-14 rational fallback: {:?}, max_section_error {:.3e}",
        l.compat, l.max_section_error
    );
    assert!(matches!(l.compat[0], CompatMethod::Approximated { .. }));
    assert!(l.patches[0].weights().is_none());
    reproduction(&secs, &l, compat.fit_tol);
}
