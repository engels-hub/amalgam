//! S20 KH-06 budget: `robust::loft::prepare` takes < 5 ms for 6 sections × 32 segments (the loft
//! dialog's live correspondence preview; Done-when 4). Pure Rust, no kernel.
//!
//! - `budget/loft-prepare-6x32`: six irregular 32-gons with shifted starts (alignment, matching
//!   to a common vertex list).
//! - `loft-prepare/6x32-mixed`: the same with every other section a circle of 32 arcs (tangent
//!   merge, free seams placed by the 1D twist minimisation).
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "bench code")]

use std::f64::consts::TAU;
use std::hint::black_box;

use amg_brep::robust::loft::{PrepareOpts, prepare_sections};
use amg_core::{Dir3, Plane, Point3, Tolerance};
use amg_nurbs::analytic::{circle_arc, line};
use amg_nurbs::skin::Section;
use criterion::{Criterion, criterion_group, criterion_main};

fn star(n: usize, r: f64, z: f64, seed: u64) -> Vec<Point3> {
    let mut s = seed;
    let mut next = || {
        s = s
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((s >> 11) as f64) / ((1u64 << 53) as f64)
    };
    (0..n)
        .map(|i| {
            let a = TAU * (i as f64 + 0.3 * next()) / n as f64;
            let rr = r * (0.7 + 0.3 * next());
            Point3::new(rr * a.cos(), rr * a.sin(), z)
        })
        .collect()
}

fn polygon(pts: &[Point3]) -> Section {
    Section::Chain(
        (0..pts.len())
            .map(|i| line(pts[i], pts[(i + 1) % pts.len()]))
            .collect(),
    )
}

fn circle(n: usize, r: f64, z: f64, phase: f64) -> Section {
    let p = Plane {
        origin: Point3::new(0.0, 0.0, z),
        x: Dir3::X,
        y: Dir3::Y,
        normal: Dir3::Z,
    };
    Section::Chain(
        (0..n)
            .map(|i| circle_arc(&p, r, phase + TAU * i as f64 / n as f64, TAU / n as f64).unwrap())
            .collect(),
    )
}

fn polygons() -> Vec<Section> {
    (0..6)
        .map(|i| {
            let mut pts = star(32, 10.0, 5.0 * i as f64, 17 + i as u64);
            pts.rotate_left(i * 5);
            polygon(&pts)
        })
        .collect()
}

fn mixed() -> Vec<Section> {
    (0..6)
        .map(|i| {
            if i % 2 == 0 {
                let mut pts = star(32, 10.0, 5.0 * i as f64, 17 + i as u64);
                pts.rotate_left(i * 5);
                polygon(&pts)
            } else {
                circle(32, 9.0, 5.0 * i as f64, 0.1 * i as f64)
            }
        })
        .collect()
}

fn bench(c: &mut Criterion) {
    let o = PrepareOpts::default();
    let tol = Tolerance::DEFAULT;
    let p = polygons();
    c.bench_function("budget/loft-prepare-6x32", |b| {
        b.iter(|| black_box(prepare_sections(black_box(&p), &o, &tol).unwrap()));
    });
    let m = mixed();
    c.bench_function("loft-prepare/6x32-mixed", |b| {
        b.iter(|| black_box(prepare_sections(black_box(&m), &o, &tol).unwrap()));
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
