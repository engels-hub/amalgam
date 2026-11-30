//! KH-15 Done-when 4 and 5: rotation-minimising frames (orthonormal to 1e-12, constant normal
//! on planar curves, helix rotation against Frenet = −∫τ ds within 1e-6 rad at 1000 steps)
//! and centerline sections (originals bit-identical, intermediates on the RMF).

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

use amg_nurbs::fit::{self, InterpOpts};
use amg_nurbs::frames::{self, Frame};
use amg_nurbs::skin::{CompatOpts, Section};
use amg_nurbs::{Dir3, NurbsCurve3, NurbsError, Point3, Tolerance, Vec3, analytic};
use common::Rng;

const TAU: f64 = std::f64::consts::TAU;
const TOL: Tolerance = Tolerance::DEFAULT;

fn params(c: &NurbsCurve3, n_steps: usize) -> Vec<f64> {
    let (a, b) = c.domain();
    (0..=n_steps)
        .map(|k| {
            if k == n_steps {
                b
            } else {
                a + (b - a) * (k as f64 / n_steps as f64)
            }
        })
        .collect()
}

fn orthonormal_err(f: &Frame) -> f64 {
    let (t, n, b) = (f.tangent.get(), f.normal.get(), f.binormal.get());
    [
        (t.length() - 1.0).abs(),
        (n.length() - 1.0).abs(),
        (b.length() - 1.0).abs(),
        t.dot(n).abs(),
        t.dot(b).abs(),
        n.dot(b).abs(),
        (t.cross(n) - b).length(),
    ]
    .into_iter()
    .fold(0.0, f64::max)
}

#[test]
fn frames_are_orthonormal() {
    let mut r = Rng(0x4b48_3135);
    let mut worst = 0.0f64;
    for k in 0..40 {
        let c = common::curve(&mut r, 1 + k % 5, k % 3 == 0);
        let n0 = Dir3::new(r.point(1.0), &TOL).unwrap_or(Dir3::X);
        let Ok(fs) = frames::rotation_minimizing(&c, &params(&c, 1000), n0, &TOL) else {
            continue; // random curve parallel to n0 at the start or with a cusp
        };
        for f in &fs {
            worst = worst.max(orthonormal_err(f));
            assert!((f.origin - c.eval(0.0)).is_finite());
        }
    }
    println!("RMF orthonormality: worst {worst:.2e}");
    assert!(worst <= 1e-12, "{worst}");
}

#[test]
fn planar_curve_keeps_the_plane_normal() {
    // A wiggly quintic in a tilted plane; normal0 = the plane normal.
    let u = Vec3::new(1.0, 0.3, -0.2).normalize();
    let w = Vec3::new(0.2, 0.1, 1.0).cross(u).normalize();
    let nrm = u.cross(w);
    let pts: Vec<Point3> = (0..25)
        .map(|k| {
            let s = k as f64 / 24.0;
            Point3::new(3.0, -2.0, 7.0)
                + u * (100.0 * s)
                + w * (20.0 * (5.0 * s).sin() + 4.0 * s * s)
        })
        .collect();
    let c = fit::interpolate(
        &pts,
        &InterpOpts {
            degree: 5,
            ..InterpOpts::default()
        },
    )
    .unwrap();
    let n0 = Dir3::new(nrm, &TOL).unwrap();
    let fs = frames::rotation_minimizing(&c, &params(&c, 1000), n0, &TOL).unwrap();
    let drift = fs
        .iter()
        .map(|f| (f.normal.get() - nrm).length())
        .fold(0.0, f64::max);
    println!("planar RMF normal drift: {drift:.2e}");
    assert!(drift <= 1e-12, "{drift}");
}

/// Gauss–Legendre (8 points) of `f` over every non-empty knot span of `c`.
fn integrate(c: &NurbsCurve3, f: impl Fn(f64) -> f64) -> f64 {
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
    let u = c.knots().as_slice();
    let p = c.degree();
    let mut sum = 0.0;
    for s in p..c.poles().len() {
        let (a, b) = (u[s], u[s + 1]);
        if b <= a {
            continue;
        }
        // Split every span into 8 pieces for headroom.
        for q in 0..8 {
            let (a1, b1) = (
                a + (b - a) * q as f64 / 8.0,
                a + (b - a) * (q + 1) as f64 / 8.0,
            );
            let (m, h) = (0.5 * (a1 + b1), 0.5 * (b1 - a1));
            for (x, w) in X.iter().zip(W) {
                sum += w * h * (f(m - h * x) + f(m + h * x));
            }
        }
    }
    sum
}

#[test]
fn helix_rotation_matches_minus_integral_of_torsion() {
    // Quintic interpolant of a helix (r 20, pitch 15, three turns); the reference uses the
    // spline's own torsion, so the check does not depend on how well it matches the helix.
    let pts: Vec<Point3> = (0..=180)
        .map(|k| {
            let a = 3.0 * TAU * k as f64 / 180.0;
            Point3::new(20.0 * a.cos(), 20.0 * a.sin(), 15.0 * a / TAU)
        })
        .collect();
    let c = fit::interpolate(
        &pts,
        &InterpOpts {
            degree: 5,
            ..InterpOpts::default()
        },
    )
    .unwrap();
    let ps = params(&c, 1000);
    let t0 = c.derivs(ps[0], 2);
    let n0 = Dir3::new(
        t0[2] - t0[1] * (t0[2].dot(t0[1]) / t0[1].length_squared()),
        &TOL,
    )
    .unwrap();
    let fs = frames::rotation_minimizing(&c, &ps, n0, &TOL).unwrap();
    // Angle of the RMF normal in the Frenet frame, unwrapped.
    let mut total = 0.0;
    let mut last = None::<f64>;
    for (f, &t) in fs.iter().zip(&ps) {
        let d = c.derivs(t, 2);
        let tg = d[1].normalize();
        let nn = (d[2] - tg * d[2].dot(tg)).normalize();
        let bb = tg.cross(nn);
        let r = f.normal.get();
        let ang = r.dot(bb).atan2(r.dot(nn));
        if let Some(l) = last {
            let mut da = ang - l;
            while da > std::f64::consts::PI {
                da -= TAU;
            }
            while da < -std::f64::consts::PI {
                da += TAU;
            }
            total += da;
        }
        last = Some(ang);
    }
    let int_tau = integrate(&c, |t| c.torsion(t) * c.derivs(t, 1)[1].length());
    let err = (total + int_tau).abs();
    println!(
        "helix: RMF vs Frenet {total:.12} rad, -∫τ ds {:.12} rad, error {err:.2e} rad",
        -int_tau
    );
    assert!(err <= 1e-6, "{err}");
    let worst = fs.iter().map(orthonormal_err).fold(0.0, f64::max);
    assert!(worst <= 1e-12);
}

/// A centerline that turns and climbs (cubic, non-planar).
fn centerline() -> NurbsCurve3 {
    let pts: Vec<Point3> = (0..=12)
        .map(|k| {
            let s = k as f64 / 12.0;
            Point3::new(120.0 * s, 60.0 * (2.0 * s).sin(), 40.0 * s * s)
        })
        .collect();
    fit::interpolate(&pts, &InterpOpts::default()).unwrap()
}

/// Reference RMF along `c` at `ts` with a fine step (4000 steps per unit parameter range).
fn fine_frames(c: &NurbsCurve3, ts: &[f64]) -> Vec<Frame> {
    let (a, b) = c.domain();
    let mut fine = vec![ts[0]];
    let mut pick = vec![0];
    for w in ts.windows(2) {
        let n = (((w[1] - w[0]).abs() / (b - a)) * 4000.0).ceil().max(8.0) as usize;
        for k in 1..=n {
            fine.push(w[0] + (w[1] - w[0]) * k as f64 / n as f64);
        }
        pick.push(fine.len() - 1);
    }
    let d = c.derivs(ts[0], 1)[1];
    let n0 = Dir3::new(d, &TOL).unwrap().any_orthogonal();
    let all = frames::rotation_minimizing(c, &fine, n0, &TOL).unwrap();
    pick.iter().map(|&k| all[k]).collect()
}

/// Rectangle (four lines) of `w × h`, rotated by `alpha` in the frame's normal plane.
fn rect(f: &Frame, w: f64, h: f64, alpha: f64) -> Section {
    let (ca, sa) = (alpha.cos(), alpha.sin());
    let corner = |x: f64, y: f64| {
        let (x, y) = (ca * x - sa * y, sa * x + ca * y);
        f.origin + f.normal.get() * x + f.binormal.get() * y
    };
    let c = [
        corner(-w / 2.0, -h / 2.0),
        corner(w / 2.0, -h / 2.0),
        corner(w / 2.0, h / 2.0),
        corner(-w / 2.0, h / 2.0),
    ];
    Section::Chain(
        (0..4)
            .map(|k| analytic::line(c[k], c[(k + 1) % 4]))
            .collect(),
    )
}

fn corners(s: &Section) -> Vec<Point3> {
    match s {
        Section::Chain(cs) => cs.iter().map(NurbsCurve3::start).collect(),
        Section::Point(p) => vec![*p],
    }
}

#[test]
fn centerline_sections_follow_the_rmf() {
    let c = centerline();
    let feet = [0.0, 0.3, 0.55, 1.0];
    let per_gap = 4;
    let ff = fine_frames(&c, &feet);
    let sections: Vec<Section> = ff.iter().map(|f| rect(f, 12.0, 7.0, 0.0)).collect();
    let out =
        frames::centerline_sections(&sections, &c, per_gap, &CompatOpts::default(), &TOL).unwrap();
    assert_eq!(out.len(), feet.len() + (feet.len() - 1) * per_gap);
    // Originals bit-identical at k·(per_gap + 1).
    for (k, s) in sections.iter().enumerate() {
        assert_eq!(&out[k * (per_gap + 1)], s, "original {k}");
    }
    // Intermediates: the same rectangle on the reference RMF at their parameters.
    let mut ts = Vec::new();
    for w in feet.windows(2) {
        for m in 0..=per_gap {
            ts.push(w[0] + (w[1] - w[0]) * m as f64 / (per_gap + 1) as f64);
        }
    }
    ts.push(1.0);
    let rf = fine_frames(&c, &ts);
    let mut worst = 0.0f64;
    for (k, s) in out.iter().enumerate() {
        let want = corners(&rect(&rf[k], 12.0, 7.0, 0.0));
        for (a, b) in corners(s).iter().zip(&want) {
            worst = worst.max((*a - *b).length());
        }
    }
    println!("centerline sections: worst corner deviation from the RMF {worst:.2e} mm");
    assert!(worst <= 1e-6, "{worst}");
}

#[test]
fn centerline_sections_with_twist_and_apex() {
    let c = centerline();
    let feet = [0.0, 0.25, 0.6, 1.0];
    let ff = fine_frames(&c, &feet);
    let mut sections: Vec<Section> = ff
        .iter()
        .enumerate()
        .map(|(k, f)| rect(f, 10.0 + 2.0 * k as f64, 6.0, 0.15 * k as f64))
        .collect();
    sections[3] = Section::Point(ff[3].origin);
    let per_gap = 6;
    let out =
        frames::centerline_sections(&sections, &c, per_gap, &CompatOpts::default(), &TOL).unwrap();
    for (k, s) in sections.iter().enumerate() {
        assert_eq!(&out[k * (per_gap + 1)], s);
    }
    // Twist: the first edge direction in the local frame turns smoothly (no flips).
    let mut ts = Vec::new();
    for w in feet.windows(2) {
        for m in 0..=per_gap {
            ts.push(w[0] + (w[1] - w[0]) * m as f64 / (per_gap + 1) as f64);
        }
    }
    ts.push(1.0);
    let rf = fine_frames(&c, &ts);
    let mut last = None::<f64>;
    let mut max_step = 0.0f64;
    for (k, s) in out.iter().enumerate().take(out.len() - 1) {
        let cs = corners(s);
        let e = cs[1] - cs[0];
        let a = e.dot(rf[k].binormal.get()).atan2(e.dot(rf[k].normal.get()));
        if let Some(l) = last {
            max_step = max_step.max((a - l).abs());
        }
        last = Some(a);
    }
    println!(
        "twisted centerline sections: largest frame-angle step {:.3}°",
        max_step.to_degrees()
    );
    assert!(max_step.to_degrees() <= 5.0);
}

#[test]
fn centerline_errors() {
    let c = centerline();
    let ff = fine_frames(&c, &[0.0, 0.5, 1.0]);
    let s: Vec<Section> = ff.iter().map(|f| rect(f, 5.0, 5.0, 0.0)).collect();
    let o = CompatOpts::default();
    assert!(matches!(
        frames::centerline_sections(&s[..1], &c, 3, &o, &TOL),
        Err(NurbsError::Degenerate(_))
    ));
    // Out of order.
    let swapped = vec![s[1].clone(), s[0].clone(), s[2].clone()];
    assert!(frames::centerline_sections(&swapped, &c, 3, &o, &TOL).is_err());
    // Different segment counts.
    let mut bad = s.clone();
    if let Section::Chain(cs) = &mut bad[1] {
        cs.pop();
    }
    assert!(frames::centerline_sections(&bad, &c, 3, &o, &TOL).is_err());
    // per_gap 0 returns the input.
    assert_eq!(frames::centerline_sections(&s, &c, 0, &o, &TOL).unwrap(), s);
}
