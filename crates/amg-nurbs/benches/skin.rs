//! KH-14 Done-when 6 (S20 / nurbs note §9 budgets): compatibility + skinning of 6 sections ×
//! 8 segments, exact path < 2 ms, approximated path < 10 ms. Also reported (no budget): the
//! same loft with G1 end conditions, `make_compatible` alone, and the `check` functions.
//! Run with `cargo bench -p amg-nurbs --bench skin`. Medians are printed always and asserted
//! only under `AMG_STRICT_TIMING=1`.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stderr,
    clippy::print_stdout,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::time::Instant;

use amg_core::{Dir3, Point3, Tolerance, Vec3};
use amg_nurbs::fit::{self, InterpOpts};
use amg_nurbs::skin::{
    self, CompatMethod, CompatOpts, CrossBoundaryField, EndCondition, Section, SkinOpts, VParams,
};
use amg_nurbs::{NurbsCurve3, Side, check};
use criterion::{Criterion, criterion_group, criterion_main};

const TAU: f64 = std::f64::consts::TAU;

/// One section: a rounded octagon at height `z` whose 8 edges are cubic interpolants of
/// `m_k` bulged points (different knot vectors per section and edge; corners at the
/// vertices, so no G1 repair).
fn section(j: usize) -> Section {
    let z = 15.0 * j as f64;
    let r = 20.0 + 3.0 * (j as f64 * 1.7).sin();
    let corner = |k: usize| {
        let a = TAU * k as f64 / 8.0 + 0.05 * j as f64;
        Point3::new(r * a.cos(), r * a.sin(), z + (j as f64 * 0.3 + a).sin())
    };
    let segs = (0..8)
        .map(|k| {
            let (a, b) = (corner(k), corner(k + 1));
            let mid = (a + b) * 0.5;
            let out = Vec3::new(mid.x, mid.y, 0.0).normalize() * (1.0 + 0.3 * k as f64);
            let m = 6 + (j + 2 * k) % 5;
            let pts: Vec<Point3> = (0..m)
                .map(|i| {
                    let t = i as f64 / (m - 1) as f64;
                    a + (b - a) * t + out * (std::f64::consts::PI * t).sin()
                })
                .collect();
            let mut c = fit::interpolate(&pts, &InterpOpts::default()).unwrap();
            if k == 7 {
                // Close the chain exactly on the first corner.
                let mut poles = c.poles().to_vec();
                *poles.last_mut().unwrap() = corner(0);
                c = NurbsCurve3::new(c.degree(), c.knots().clone(), poles, None).unwrap();
            }
            c
        })
        .collect::<Vec<_>>();
    // Consecutive edges share their corner poles exactly.
    let mut segs = segs;
    for k in 1..8 {
        let prev_end = segs[k - 1].end();
        let mut poles = segs[k].poles().to_vec();
        poles[0] = prev_end;
        segs[k] = NurbsCurve3::new(segs[k].degree(), segs[k].knots().clone(), poles, None).unwrap();
    }
    Section::Chain(segs)
}

/// G1 to the plane z = 0, leaving radially outward.
struct Flange;

impl CrossBoundaryField for Flange {
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3> {
        let d = Vec3::Z.cross(du);
        let d = if d.dot(Vec3::new(p.x, p.y, 0.0)) < 0.0 {
            -d
        } else {
            d
        };
        Dir3::new(d, &Tolerance::DEFAULT)
    }
}

/// Median µs per call over 31 runs of `reps` calls.
fn median_us(reps: usize, mut f: impl FnMut()) -> f64 {
    for _ in 0..reps {
        f();
    }
    let mut v: Vec<f64> = (0..31)
        .map(|_| {
            let s = Instant::now();
            for _ in 0..reps {
                f();
            }
            s.elapsed().as_secs_f64() * 1e6 / reps as f64
        })
        .collect();
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn bench(cr: &mut Criterion) {
    let secs: Vec<Section> = (0..6).map(section).collect();
    let v = VParams::Centripetal;
    let exact = CompatOpts::default();
    let forced = CompatOpts {
        exact_pole_limit: Some(0),
        ..CompatOpts::default()
    };
    let opts = |c: &'static CompatOpts| SkinOpts {
        degree_v: 3,
        v_params: Box::leak(Box::new(v.clone())),
        start: EndCondition::Free,
        end: EndCondition::Free,
        closed: false,
        ruled: false,
        compat: c,
    };
    let exact: &'static CompatOpts = Box::leak(Box::new(exact));
    let forced: &'static CompatOpts = Box::leak(Box::new(forced));
    let o_exact = opts(exact);
    let o_approx = opts(forced);
    let flange: &'static Flange = Box::leak(Box::new(Flange));
    let mut o_g1 = opts(exact);
    o_g1.start = EndCondition::Tangent {
        field: flange,
        weight: 1.0,
    };

    let le = skin::loft_surfaces(&secs, &o_exact).unwrap();
    assert!(le.compat.iter().all(|m| *m == CompatMethod::Exact));
    let la = skin::loft_surfaces(&secs, &o_approx).unwrap();
    assert!(
        la.compat
            .iter()
            .all(|m| matches!(m, CompatMethod::Approximated { .. }))
    );
    let poles_e: usize = le.patches.iter().map(|p| p.poles().as_slice().len()).sum();
    let poles_a: usize = la.patches.iter().map(|p| p.poles().as_slice().len()).sum();

    let exact_us = median_us(10, || {
        black_box(skin::loft_surfaces(black_box(&secs), &o_exact).unwrap());
    });
    let approx_us = median_us(3, || {
        black_box(skin::loft_surfaces(black_box(&secs), &o_approx).unwrap());
    });
    let g1_us = median_us(10, || {
        black_box(skin::loft_surfaces(black_box(&secs), &o_g1).unwrap());
    });
    let seg0: Vec<NurbsCurve3> = secs
        .iter()
        .map(|s| match s {
            Section::Chain(c) => c[0].clone(),
            Section::Point(_) => unreachable!(),
        })
        .collect();
    let compat_us = median_us(50, || {
        black_box(skin::make_compatible(black_box(&seg0), exact).unwrap());
    });
    let cont_us = median_us(3, || {
        black_box(check::boundary_continuity(
            &le.patches[0],
            Side::UMax,
            &le.patches[1],
            Side::UMin,
            100,
        ));
    });
    let iso = le.patches[0].iso_curve(amg_nurbs::UV::V, le.v_params[2]);
    let dev_us = median_us(3, || {
        black_box(check::curve_surface_deviation(
            &iso,
            &le.patches[0],
            100,
            &Tolerance::DEFAULT,
        ));
    });
    println!(
        "amg-nurbs skin medians (6 sections × 8 segments): exact path {:.3} ms (< 2, {poles_e} \
         poles), approximated path {:.3} ms (< 10, {poles_a} poles, max section error {:.2e} mm), \
         exact + G1 start condition {:.3} ms; make_compatible of 6 segments {compat_us:.1} µs; \
         boundary_continuity 100 samples {:.2} ms; curve_surface_deviation 100 samples {:.2} ms",
        exact_us / 1e3,
        approx_us / 1e3,
        la.max_section_error,
        g1_us / 1e3,
        cont_us / 1e3,
        dev_us / 1e3,
    );
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(exact_us < 2000.0, "exact skin {:.3} ms", exact_us / 1e3);
        assert!(
            approx_us < 10000.0,
            "approximated skin {:.3} ms",
            approx_us / 1e3
        );
    }

    let mut g = cr.benchmark_group("nurbs_skin");
    g.sample_size(20);
    g.bench_function("loft_6x8_exact", |b| {
        b.iter(|| black_box(skin::loft_surfaces(black_box(&secs), &o_exact).unwrap()));
    });
    g.bench_function("loft_6x8_approximated", |b| {
        b.iter(|| black_box(skin::loft_surfaces(black_box(&secs), &o_approx).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
