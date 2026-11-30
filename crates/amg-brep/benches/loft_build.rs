//! S20 KH-08 budget: a typical loft (≤ 6 sections × ≤ 8 edges) builds in < 100 ms without
//! validation (the loft dialog's preview, S04) and < 300 ms with it (Done-when 6).
//!
//! - `budget/loft-build-6x8-preview`: six turned and scaled octagons, `RetryPolicy::interactive`
//!   with BRepCheck off (no gate: the preview).
//! - `budget/loft-build-6x8-validated`: the same under `RetryPolicy::recompute` (BRepCheck, the
//!   solid check and the own self-interference check).
//! - `loft-build/6x8-circles-g1`: six circles with a G1 start to a cylinder's side face.
//!
//! Without the `occt` feature the benchmarks are skipped.
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "bench code")]

use std::f64::consts::TAU;
use std::hint::black_box;

use amg_brep::geom::{Curve3, CurveSeg, Surface, Tag};
use amg_brep::robust::loft::{EndSpec, LoftSpec, SectionInput, build};
use amg_brep::robust::{RetryPolicy, RobustCtx};
use amg_brep::{BrepKernel, KernelConfig, OCCT_BACKEND, OcctKernel};
use amg_core::{Dir3, Plane, Point3, Tolerance};
use amg_jobs::JobCtx;
use criterion::{Criterion, criterion_group, criterion_main};

const TOL: Tolerance = Tolerance::DEFAULT;

fn xy(z: f64) -> Plane {
    Plane {
        origin: Point3::new(0.0, 0.0, z),
        x: Dir3::X,
        y: Dir3::Y,
        normal: Dir3::Z,
    }
}

fn octagon(k: &dyn BrepKernel, r: f64, z: f64, phase: f64) -> SectionInput {
    let pts: Vec<Point3> = (0..8)
        .map(|i| {
            let a = phase + TAU * f64::from(i) / 8.0;
            Point3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect();
    let segs: Vec<CurveSeg> = (0..8)
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % 8]);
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
    SectionInput::Wire(k.make_wire(&segs, &TOL).unwrap().shape)
}

fn circle(k: &dyn BrepKernel, r: f64, z: f64) -> SectionInput {
    let segs: Vec<CurveSeg> = (0..2_u32)
        .map(|i| CurveSeg {
            curve: Curve3::Circle {
                frame: xy(z),
                radius: r,
            },
            t0: TAU * f64::from(i) / 2.0,
            t1: TAU * f64::from(i + 1) / 2.0,
            tag: Tag(u64::from(i)),
        })
        .collect();
    SectionInput::Wire(k.make_wire(&segs, &TOL).unwrap().shape)
}

fn bench(c: &mut Criterion) {
    if !OCCT_BACKEND {
        eprintln!("SKIP: the loft_build bench needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig::default());
    let typical = LoftSpec::new(
        (0..6)
            .map(|i| {
                let f = f64::from(i);
                octagon(&k, 10.0 + 3.0 * (f * 1.3).sin(), 8.0 * f, 0.05 * f)
            })
            .collect(),
    );
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    let mut preview = RetryPolicy::interactive();
    preview.validation.brepcheck = false;
    let full = RetryPolicy::recompute();
    let mut g = c.benchmark_group("budget");
    g.sample_size(20);
    g.bench_function("loft-build-6x8-preview", |b| {
        b.iter(|| black_box(build(&k, black_box(&typical), &preview, &cx).unwrap()));
    });
    g.bench_function("loft-build-6x8-validated", |b| {
        b.iter(|| black_box(build(&k, black_box(&typical), &full, &cx).unwrap()));
    });
    g.finish();

    let cyl = k.make_cylinder(&xy(0.0), 10.0, 20.0, TAU).unwrap().shape;
    let side = cyl
        .faces()
        .find(|f| matches!(cyl.surface(*f), Surface::Cylinder { .. }))
        .unwrap();
    let mut g1 = LoftSpec::new(
        (0..6)
            .map(|i| {
                let f = f64::from(i);
                circle(
                    &k,
                    if i == 0 {
                        10.0
                    } else {
                        7.0 + 2.0 * (f * 0.9).sin()
                    },
                    20.0 + 6.0 * f,
                )
            })
            .collect(),
    );
    g1.start = EndSpec::Tangent {
        face: (cyl, side),
        weight: 1.0,
    };
    let mut g = c.benchmark_group("loft-build");
    g.sample_size(20);
    g.bench_function("6x8-circles-g1", |b| {
        b.iter(|| black_box(build(&k, black_box(&g1), &full, &cx).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
