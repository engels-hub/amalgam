//! KH-15 Done-when 6 (S20 / nurbs note §9 budget): Gordon surface of a 5 × 5 network < 20 ms.
//! Also reported (no budget): an iso-curve 5 × 5 network (exact path), a 6 × 6 network,
//! 1000 rotation-minimising frames and centerline sections.
//! Run with `cargo bench -p amg-nurbs --bench gordon`. Medians are printed always and asserted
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

use amg_core::{Dir3, Point3, Tolerance};
use amg_nurbs::fit::{self, InterpOpts};
use amg_nurbs::frames;
use amg_nurbs::gordon::{self, GordonOpts};
use amg_nurbs::skin::{CompatOpts, Section};
use amg_nurbs::{NurbsCurve3, UV, analytic};
use criterion::{Criterion, criterion_group, criterion_main};

/// A loft-like height field, about 130 mm across.
fn field(u: f64, v: f64) -> Point3 {
    Point3::new(
        100.0 * u,
        80.0 * v + 6.0 * (3.0 * u).sin(),
        12.0 * (2.1 * u).sin() * (1.7 * v + 0.3).cos() + 5.0 * u * v,
    )
}

fn merge(must: &[f64], extra: impl IntoIterator<Item = f64>) -> Vec<f64> {
    let mut v = must.to_vec();
    for x in extra {
        if must.iter().all(|m| (m - x).abs() > 1e-3) {
            v.push(x);
        }
    }
    v.sort_by(f64::total_cmp);
    v
}

fn through(pts: &[Point3]) -> NurbsCurve3 {
    fit::interpolate(pts, &InterpOpts::default()).unwrap()
}

/// The `tests/gordon.rs` network: every curve interpolates its own, differently distributed
/// samples, so the crossing parameters are non-uniform and differ per curve.
fn network(n_p: usize, n_g: usize) -> (Vec<NurbsCurve3>, Vec<NurbsCurve3>) {
    let us: Vec<f64> = (0..n_g)
        .map(|j| (j as f64 / (n_g - 1) as f64).powf(1.3))
        .collect();
    let vs: Vec<f64> = (0..n_p)
        .map(|i| (i as f64 / (n_p - 1) as f64).powf(0.8))
        .collect();
    let p = vs
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let e = 1.0 + 0.1 * i as f64;
            let s = merge(&us, (0..=10).map(|k| (k as f64 / 10.0).powf(e)));
            through(&s.iter().map(|&u| field(u, v)).collect::<Vec<_>>())
        })
        .collect();
    let g = us
        .iter()
        .enumerate()
        .map(|(j, &u)| {
            let e = 1.0 / (1.0 + 0.08 * j as f64);
            let t = merge(&vs, (0..=8).map(|k| (k as f64 / 8.0).powf(e)));
            through(&t.iter().map(|&v| field(u, v)).collect::<Vec<_>>())
        })
        .collect();
    (p, g)
}

fn median_ms(mut f: impl FnMut(), n: usize) -> f64 {
    let mut v: Vec<f64> = (0..n)
        .map(|_| {
            let t = Instant::now();
            f();
            t.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    v.sort_by(f64::total_cmp);
    v[n / 2]
}

fn bench(c: &mut Criterion) {
    let strict = std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1");
    let o = GordonOpts::default();
    let (p, g) = network(5, 5);
    let gs = gordon::gordon(&p, &g, &o).unwrap();
    let ms = median_ms(|| drop(black_box(gordon::gordon(&p, &g, &o).unwrap())), 21);
    println!(
        "gordon 5x5 (non-uniform): median {ms:.2} ms (budget 20), poles {}x{}, max_network_error {:.2e} mm",
        gs.surface.poles().nu(),
        gs.surface.poles().nv(),
        gs.max_network_error
    );
    if strict {
        assert!(ms < 20.0, "gordon 5x5 {ms} ms");
    }
    c.bench_function("gordon_5x5", |b| {
        b.iter(|| gordon::gordon(black_box(&p), black_box(&g), &o).unwrap());
    });

    // Iso-curve network of a bicubic patch (exact path).
    let s = {
        let (p, g) = network(4, 4);
        gordon::gordon(&p, &g, &o).unwrap().surface
    };
    let ts = [0.0, 0.2, 0.45, 0.7, 1.0];
    let ip: Vec<NurbsCurve3> = ts.iter().map(|&v| s.iso_curve(UV::V, v)).collect();
    let ig: Vec<NurbsCurve3> = ts.iter().map(|&u| s.iso_curve(UV::U, u)).collect();
    let ms = median_ms(
        || drop(black_box(gordon::gordon(&ip, &ig, &o).unwrap())),
        21,
    );
    println!("gordon 5x5 iso-curves (exact path): median {ms:.2} ms");

    let (p6, g6) = network(6, 6);
    let ms = median_ms(
        || drop(black_box(gordon::gordon(&p6, &g6, &o).unwrap())),
        11,
    );
    println!("gordon 6x6 (non-uniform): median {ms:.2} ms");

    // Frames and centerline sections.
    let cl = through(
        &(0..=12)
            .map(|k| {
                let s = k as f64 / 12.0;
                Point3::new(120.0 * s, 60.0 * (2.0 * s).sin(), 40.0 * s * s)
            })
            .collect::<Vec<_>>(),
    );
    let tol = Tolerance::DEFAULT;
    let params: Vec<f64> = (0..=1000).map(|k| k as f64 / 1000.0).collect();
    let n0 = Dir3::new(cl.derivs(0.0, 1)[1], &tol)
        .unwrap()
        .any_orthogonal();
    let ms = median_ms(
        || {
            drop(black_box(
                frames::rotation_minimizing(&cl, &params, n0, &tol).unwrap(),
            ))
        },
        21,
    );
    println!("rotation_minimizing 1000 frames: median {ms:.3} ms");
    let fr = frames::rotation_minimizing(&cl, &[0.0, 0.3, 0.6, 1.0], n0, &tol).unwrap();
    let sections: Vec<Section> = fr
        .iter()
        .map(|f| {
            let q = |a: f64| {
                f.origin + f.normal.get() * (8.0 * a.cos()) + f.binormal.get() * (5.0 * a.sin())
            };
            Section::Chain(
                (0..4)
                    .map(|k| {
                        let a = std::f64::consts::FRAC_PI_2 * k as f64;
                        analytic::line(q(a), q(a + std::f64::consts::FRAC_PI_2))
                    })
                    .collect(),
            )
        })
        .collect();
    let co = CompatOpts::default();
    let ms = median_ms(
        || {
            drop(black_box(
                frames::centerline_sections(&sections, &cl, 4, &co, &tol).unwrap(),
            ))
        },
        21,
    );
    println!("centerline_sections 4 sections × 4 per gap: median {ms:.3} ms");
}

criterion_group! {
    name = benches;
    config = Criterion::default().sample_size(10);
    targets = bench
}
criterion_main!(benches);
