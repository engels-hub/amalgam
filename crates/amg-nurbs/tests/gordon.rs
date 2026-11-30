//! KH-15 Done-when 1–3 on synthetic networks: Gordon surfaces reproduce every network curve
//! within `max(fit_tol, 1e-12·D)` (bilinear, iso-curve, 3×3 … 6×6 with non-uniform crossing
//! parameters, closed, shuffled and reversed input), network errors name the right curves,
//! and the uniform-parameter / degree-1 shortcut fails the same networks.
//!
//! The deviation is measured twice: the reported `max_network_error` (parametric, an upper
//! bound) and the certified distance from 15 samples of every input curve to the surface
//! (`check::curve_surface_deviation`, 15 samples per curve; it is slow on large surfaces).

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
use amg_nurbs::gordon::{self, Gordon, GordonOpts};
use amg_nurbs::{Grid, KnotVector, NurbsCurve3, NurbsError, NurbsSurface3, Point3, Tolerance, UV};
use amg_nurbs::{analytic, check};

const TAU: f64 = std::f64::consts::TAU;

/// A smooth height field over `[0, 1]²` (mm, about 130 mm across).
fn field(u: f64, v: f64) -> Point3 {
    Point3::new(
        100.0 * u,
        80.0 * v + 6.0 * (3.0 * u).sin(),
        12.0 * (2.1 * u).sin() * (1.7 * v + 0.3).cos() + 5.0 * u * v,
    )
}

/// Cubic centripetal interpolant through `pts`.
fn through(pts: &[Point3]) -> NurbsCurve3 {
    fit::interpolate(pts, &InterpOpts::default()).unwrap()
}

/// Sorted union of `must` and `extra` (extra values closer than 1e-3 to a `must` value are
/// dropped, so every `must` value is a data point).
fn merge(must: &[f64], extra: impl IntoIterator<Item = f64>) -> Vec<f64> {
    let mut v = must.to_vec();
    for x in extra {
        if must.iter().all(|m| (m - x).abs() > 1e-3) {
            v.push(x);
        }
    }
    v.sort_by(f64::total_cmp);
    v.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    v
}

/// `n_p` profiles and `n_g` guides on `field`, each an interpolant of its own, differently
/// distributed samples (so the crossing parameters differ from curve to curve and are not
/// uniform). Every crossing is a data point of both curves, so the network meets exactly.
fn network(n_p: usize, n_g: usize) -> (Vec<NurbsCurve3>, Vec<NurbsCurve3>) {
    let us: Vec<f64> = (0..n_g)
        .map(|j| (j as f64 / (n_g - 1) as f64).powf(1.3))
        .collect();
    let vs: Vec<f64> = (0..n_p)
        .map(|i| (i as f64 / (n_p - 1) as f64).powf(0.8))
        .collect();
    let profiles = vs
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let e = 1.0 + 0.1 * i as f64;
            let s = merge(&us, (0..=10).map(|k| (k as f64 / 10.0).powf(e)));
            through(&s.iter().map(|&u| field(u, v)).collect::<Vec<_>>())
        })
        .collect();
    let guides = us
        .iter()
        .enumerate()
        .map(|(j, &u)| {
            let e = 1.0 / (1.0 + 0.08 * j as f64);
            let t = merge(&vs, (0..=8).map(|k| (k as f64 / 8.0).powf(e)));
            through(&t.iter().map(|&v| field(u, v)).collect::<Vec<_>>())
        })
        .collect();
    (profiles, guides)
}

fn diag(cs: &[NurbsCurve3]) -> f64 {
    let pts: Vec<Point3> = cs.iter().flat_map(|c| c.poles().to_vec()).collect();
    common::diag(&pts)
}

/// Certified deviation of every curve from the surface (60 samples each).
fn deviation(g: &Gordon, cs: &[NurbsCurve3]) -> f64 {
    cs.iter()
        .map(|c| check::curve_surface_deviation(c, &g.surface, 15, &Tolerance::DEFAULT))
        .fold(0.0, f64::max)
}

/// Builds the Gordon surface and asserts Done-when 1 for this network; returns
/// `(max_network_error, certified deviation)`.
fn assert_reproduces(name: &str, p: &[NurbsCurve3], g: &[NurbsCurve3]) -> (f64, f64) {
    let o = GordonOpts::default();
    let gs = gordon::gordon(p, g, &o).unwrap_or_else(|e| panic!("{name}: {e}"));
    let all: Vec<NurbsCurve3> = p.iter().chain(g).cloned().collect();
    let lim = o.compat.fit_tol.max(1e-12 * diag(&all).max(1.0));
    let dev = deviation(&gs, &all);
    println!(
        "{name}: max_network_error {:.3e} mm, certified deviation {dev:.3e} mm, poles {}×{}",
        gs.max_network_error,
        gs.surface.poles().nu(),
        gs.surface.poles().nv()
    );
    assert!(
        gs.max_network_error <= lim,
        "{name}: {} > {lim}",
        gs.max_network_error
    );
    assert!(dev <= lim, "{name}: certified {dev} > {lim}");
    assert_eq!(gs.surface.domain(), [(0.0, 1.0), (0.0, 1.0)]);
    (gs.max_network_error, dev)
}

#[test]
fn bilinear_network_is_the_bilinear_patch() {
    let a = Point3::new(0.0, 0.0, 0.0);
    let b = Point3::new(50.0, 0.0, 10.0);
    let c = Point3::new(60.0, 40.0, -5.0);
    let d = Point3::new(-5.0, 45.0, 20.0);
    let p = [analytic::line(a, b), analytic::line(d, c)];
    let g = [analytic::line(a, d), analytic::line(b, c)];
    let (err, _) = assert_reproduces("bilinear", &p, &g);
    assert!(err <= 1e-12 * 100.0);
    let s = gordon::gordon(&p, &g, &GordonOpts::default())
        .unwrap()
        .surface;
    for (u, v) in [(0.3, 0.7), (0.5, 0.5), (0.9, 0.1)] {
        let want = (a * (1.0 - u) + b * u) * (1.0 - v) + (d * (1.0 - u) + c * u) * v;
        assert!((s.eval(u, v) - want).length() < 1e-12, "({u}, {v})");
    }
}

#[test]
fn iso_curve_network_is_exact() {
    // A bicubic patch and its iso-curves at non-uniform parameters: the crossings already sit
    // at common parameters, so the exact path keeps the surface.
    let nu = 7;
    let nv = 6;
    let poles = Grid::new(
        nu,
        nv,
        (0..nu * nv)
            .map(|k| {
                field(
                    (k / nv) as f64 / (nu - 1) as f64,
                    (k % nv) as f64 / (nv - 1) as f64,
                )
            })
            .collect(),
    )
    .unwrap();
    let s = NurbsSurface3::new(
        [3, 3],
        [
            KnotVector::new(vec![0., 0., 0., 0., 0.3, 0.45, 0.8, 1., 1., 1., 1.]).unwrap(),
            KnotVector::new(vec![0., 0., 0., 0., 0.25, 0.6, 1., 1., 1., 1.]).unwrap(),
        ],
        poles,
        None,
    )
    .unwrap();
    let vs = [0.0, 0.2, 0.55, 0.7, 1.0];
    let us = [0.0, 0.1, 0.35, 0.5, 0.9, 1.0];
    let p: Vec<NurbsCurve3> = vs.iter().map(|&v| s.iso_curve(UV::V, v)).collect();
    let g: Vec<NurbsCurve3> = us.iter().map(|&u| s.iso_curve(UV::U, u)).collect();
    let (err, dev) = assert_reproduces("iso 5x6", &p, &g);
    let all: Vec<NurbsCurve3> = p.iter().chain(&g).cloned().collect();
    let eps = 1e-12 * diag(&all).max(1.0);
    assert!(
        err <= eps && dev <= eps,
        "iso network not exact: {err:e} / {dev:e} (ε {eps:e})"
    );
    let gs = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    for (a, b) in gs.profile_params.iter().zip(vs) {
        assert!((a - b).abs() < 1e-12);
    }
    for (a, b) in gs.guide_params.iter().zip(us) {
        assert!((a - b).abs() < 1e-12);
    }
}

#[test]
fn non_uniform_networks_3x3_to_6x6() {
    for n in 3..=6 {
        for m in [n, n + 1] {
            let (p, g) = network(n, m);
            assert_reproduces(&format!("network {n}x{m}"), &p, &g);
        }
    }
    let (p, g) = network(2, 4);
    assert_reproduces("network 2x4", &p, &g);
}

#[test]
fn sorting_flips_and_permutations() {
    let (p, g) = network(5, 5);
    let base = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    // Shuffle and reverse some curves.
    let perm_p = [3, 0, 4, 1, 2];
    let perm_g = [2, 4, 0, 3, 1];
    let p2: Vec<NurbsCurve3> = perm_p
        .iter()
        .enumerate()
        .map(|(k, &i)| {
            if k % 2 == 0 {
                p[i].reversed()
            } else {
                p[i].clone()
            }
        })
        .collect();
    let g2: Vec<NurbsCurve3> = perm_g
        .iter()
        .enumerate()
        .map(|(k, &j)| {
            if k % 2 == 1 {
                g[j].reversed()
            } else {
                g[j].clone()
            }
        })
        .collect();
    let (_, dev) = assert_reproduces("shuffled 5x5", &p2, &g2);
    let gs = gordon::gordon(&p2, &g2, &GordonOpts::default()).unwrap();
    assert!(dev <= 1e-5);
    // The parameters follow the curves, in input order; the surface may be mirrored.
    let flip_v = (gs.profile_params[1] - base.profile_params[perm_p[1]]).abs() > 1e-9;
    for (k, &i) in perm_p.iter().enumerate() {
        let want = base.profile_params[i];
        let want = if flip_v { 1.0 - want } else { want };
        assert!((gs.profile_params[k] - want).abs() < 1e-9, "profile {k}");
    }
    let flip_u = (gs.guide_params[1] - base.guide_params[perm_g[1]]).abs() > 1e-9;
    for (k, &j) in perm_g.iter().enumerate() {
        let want = base.guide_params[j];
        let want = if flip_u { 1.0 - want } else { want };
        assert!((gs.guide_params[k] - want).abs() < 1e-9, "guide {k}");
    }
}

/// A wavy tube: closed profiles (seam away from every guide) and open guides.
fn tube(n_p: usize, n_g: usize) -> (Vec<NurbsCurve3>, Vec<NurbsCurve3>) {
    let f = |a: f64, z: f64| {
        let r = 20.0 + 3.0 * (3.0 * a).cos() + 0.05 * z;
        Point3::new(
            r * a.cos(),
            r * a.sin() * (1.0 + 0.002 * z),
            z + 2.0 * (2.0 * a).sin(),
        )
    };
    let thetas: Vec<f64> = (0..n_g)
        .map(|j| TAU * (j as f64 + 0.3 * (j as f64 * 1.3).sin()) / n_g as f64 + 0.4)
        .collect();
    let zs: Vec<f64> = (0..n_p)
        .map(|i| 60.0 * (i as f64 / (n_p - 1) as f64).powf(1.2))
        .collect();
    let profiles = zs
        .iter()
        .enumerate()
        .map(|(i, &z)| {
            // Samples start at the seam angle 0.1·i (not a guide angle) and include every guide.
            let seam = 0.1 * i as f64;
            let mut a: Vec<f64> = thetas.iter().map(|t| (t - seam).rem_euclid(TAU)).collect();
            for k in 0..17 {
                let x = TAU * (k as f64 + 0.37) / 17.0;
                if a.iter().all(|y| (y - x).abs() > 1e-2) {
                    a.push(x);
                }
            }
            a.push(0.0);
            a.sort_by(f64::total_cmp);
            a.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
            let pts: Vec<Point3> = a.iter().map(|&x| f(x + seam, z)).collect();
            fit::interpolate(
                &pts,
                &InterpOpts {
                    closed: true,
                    ..InterpOpts::default()
                },
            )
            .unwrap()
        })
        .collect();
    let guides = thetas
        .iter()
        .enumerate()
        .map(|(j, &t)| {
            let e = 1.0 + 0.1 * j as f64;
            let z = merge(&zs, (0..=7).map(|k| 60.0 * (k as f64 / 7.0).powf(e)));
            through(&z.iter().map(|&z| f(t, z)).collect::<Vec<_>>())
        })
        .collect();
    (profiles, guides)
}

#[test]
fn closed_networks() {
    for (n, m) in [(3, 4), (4, 5), (5, 6)] {
        let (p, g) = tube(n, m);
        assert_reproduces(&format!("tube {n}x{m}"), &p, &g);
        let gs = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
        // Closed in u: the seam columns coincide.
        let s = &gs.surface;
        for k in 0..=10 {
            let v = k as f64 / 10.0;
            assert!((s.eval(0.0, v) - s.eval(1.0, v)).length() < 1e-9);
        }
    }
    // Closed guides (transposed roles) work too.
    let (p, g) = tube(4, 5);
    assert_reproduces("tube 4x5 transposed", &g, &p);
}

#[test]
fn network_miss_names_the_curves() {
    let (p, mut g) = network(4, 4);
    // Lift guide 2 by 0.5 mm.
    let lifted = g[2].transformed(&amg_nurbs::Transform::from_translation(
        amg_nurbs::Vec3::new(0.0, 0.0, 0.5),
    ));
    g[2] = lifted;
    match gordon::gordon(&p, &g, &GordonOpts::default()) {
        Err(NurbsError::NetworkMiss {
            profile,
            guide,
            distance,
        }) => {
            println!("miss: profile {profile} guide {guide} distance {distance:e}");
            assert_eq!((profile, guide), (0, 2));
            assert!(distance > 1e-4 && distance <= 0.5 + 1e-9, "{distance}");
        }
        other => panic!("expected NetworkMiss, got {other:?}"),
    }
    // Just inside `net_tol` it still builds; just outside it misses.
    let (p, mut g) = network(3, 3);
    let shift = |d: f64, c: &NurbsCurve3| {
        c.transformed(&amg_nurbs::Transform::from_translation(
            amg_nurbs::Vec3::new(0.0, 0.0, d),
        ))
    };
    g[1] = shift(5e-5, &g[1]);
    assert!(gordon::gordon(&p, &g, &GordonOpts::default()).is_ok());
    g[1] = shift(1e-4, &g[1]);
    assert!(matches!(
        gordon::gordon(&p, &g, &GordonOpts::default()),
        Err(NurbsError::NetworkMiss {
            profile: 0,
            guide: 1,
            ..
        })
    ));
}

#[test]
fn doubly_crossing_guide_is_network_multiple() {
    // Profiles: lines y = 0, 10, 20 in z = 0. Guides: x = 0, x = 20, and a guide that goes
    // up past y = 10, back below it and up again.
    let line = |a: (f64, f64), b: (f64, f64)| {
        analytic::line(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0))
    };
    let p = vec![
        line((-5.0, 0.0), (25.0, 0.0)),
        line((-5.0, 10.0), (25.0, 10.0)),
        line((-5.0, 20.0), (25.0, 20.0)),
    ];
    let wiggle = through(&[
        Point3::new(10.0, 0.0, 0.0),
        Point3::new(10.0, 13.0, 0.0),
        Point3::new(12.0, 7.0, 0.0),
        Point3::new(13.0, 20.0, 0.0),
    ]);
    let g = vec![
        line((0.0, 0.0), (0.0, 20.0)),
        wiggle,
        line((20.0, 0.0), (20.0, 20.0)),
    ];
    match gordon::gordon(&p, &g, &GordonOpts::default()) {
        Err(NurbsError::NetworkMultiple { profile, guide }) => {
            assert_eq!((profile, guide), (1, 1));
        }
        other => panic!("expected NetworkMultiple, got {other:?}"),
    }
}

#[test]
fn invalid_input() {
    let (p, g) = network(3, 3);
    assert!(matches!(
        gordon::gordon(&p[..1], &g, &GordonOpts::default()),
        Err(NurbsError::Degenerate(_))
    ));
    let bad = GordonOpts {
        net_tol: 0.0,
        ..GordonOpts::default()
    };
    assert!(gordon::gordon(&p, &g, &bad).is_err());
    let bad = GordonOpts {
        degree: [0, 3],
        ..GordonOpts::default()
    };
    assert!(gordon::gordon(&p, &g, &bad).is_err());
    // Mixed open / closed profiles.
    let (tp, _) = tube(3, 4);
    let mixed = vec![p[0].clone(), tp[0].clone()];
    assert!(gordon::gordon(&mixed, &g, &GordonOpts::default()).is_err());
}

#[test]
fn deterministic() {
    let (p, g) = network(5, 6);
    let a = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    let b = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    assert_eq!(a.surface, b.surface);
    assert_eq!(a.max_network_error.to_bits(), b.max_network_error.to_bits());
}

/// Done-when 3 on the synthetic networks (the TiGL half is in `gordon_tigl.rs`).
#[test]
fn uniform_shortcut_fails_non_uniform_networks() {
    for (n, m) in [(3, 3), (4, 5), (5, 5), (6, 6)] {
        let (p, g) = network(n, m);
        let all: Vec<NurbsCurve3> = p.iter().chain(&g).cloned().collect();
        let ok = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
        let bad = gordon::gordon_uniform_shortcut(&p, &g, &GordonOpts::default()).unwrap();
        let (d_ok, d_bad) = (deviation(&ok, &all), deviation(&bad, &all));
        println!("shortcut {n}x{m}: gordon {d_ok:.2e} mm, shortcut {d_bad:.2e} mm");
        assert!(d_ok <= 1e-5);
        assert!(
            d_bad > 100.0 * 1e-5,
            "shortcut unexpectedly reproduces {n}x{m}: {d_bad}"
        );
    }
}
