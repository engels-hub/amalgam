//! S20 KH-08 budget: a typical loft (≤ 6 sections × ≤ 8 edges) builds in < 100 ms without
//! validation (the loft dialog's preview, S04) and < 300 ms with it (Done-when 6).
//!
//! - `budget/loft-build-6x8-preview`: six turned and scaled octagons, `RetryPolicy::interactive`
//!   with BRepCheck off (no gate: the preview).
//! - `budget/loft-build-6x8-validated`: the same under `RetryPolicy::recompute` (BRepCheck, the
//!   solid check and the own self-interference check).
//! - `loft-build/6x8-circles-g1`: six circles with a G1 start to a cylinder's side face.
//! - `loft-build/4x8-rails-2` (KH-18): four octagons with two bulging rails (Gordon patches),
//!   preview and validated.
//! - `loft-build/4x8-centerline` (KH-18): four octagons on a quarter-circle centerline with
//!   4 intermediate sections per gap, preview and validated.
//!
//! Without the `occt` feature the benchmarks are skipped.
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "bench code")]

use std::f64::consts::TAU;
use std::hint::black_box;

use amg_brep::geom::{Curve3, CurveSeg, Surface, Tag};
use amg_brep::robust::corpus::loft::spline_wire;
use amg_brep::robust::loft::{EndSpec, Guide, LoftSpec, SectionInput, build};
use amg_brep::robust::{RetryPolicy, RobustCtx};
use amg_brep::{BrepKernel, KernelConfig, OCCT_BACKEND, OcctKernel};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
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

/// A regular octagon of circumradius `r` on `frame` (KH-18 centerline bench).
fn octagon_on(k: &dyn BrepKernel, frame: &Plane, r: f64) -> SectionInput {
    let (x, y) = (frame.x.get(), frame.y.get());
    let pts: Vec<Point3> = (0..8)
        .map(|i| {
            let a = TAU * f64::from(i) / 8.0;
            frame.origin + x * (r * a.cos()) + y * (r * a.sin())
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

    // KH-18: rails (two bulging rails through vertices 0 and 3 of four octagons).
    let (zs, rs) = ([0.0, 10.0, 20.0, 30.0], [10.0, 8.0, 9.0, 10.0]);
    let rail = |j: u32, bulge: f64| {
        let a = TAU * f64::from(j) / 8.0;
        let d = Vec3::new(a.cos(), a.sin(), 0.0);
        let at = |z: f64, r: f64| Point3::new(0.0, 0.0, z) + d * r;
        let mut pts = vec![at(zs[0], rs[0])];
        for i in 1..4 {
            pts.push(at(
                0.5 * (zs[i - 1] + zs[i]),
                0.5 * (rs[i - 1] + rs[i]) + bulge,
            ));
            pts.push(at(zs[i], rs[i]));
        }
        spline_wire(&k, &pts).unwrap()
    };
    let mut railed = LoftSpec::new((0..4).map(|i| octagon(&k, rs[i], zs[i], 0.0)).collect());
    railed.guide = Guide::Rails(vec![rail(0, 2.0), rail(3, -1.0)]);
    g.bench_function("4x8-rails-2-preview", |b| {
        b.iter(|| black_box(build(&k, black_box(&railed), &preview, &cx).unwrap()));
    });
    g.bench_function("4x8-rails-2-validated", |b| {
        b.iter(|| black_box(build(&k, black_box(&railed), &full, &cx).unwrap()));
    });

    // KH-18: a centerline (a quarter circle of radius 40 in the XZ plane).
    let r_path = 40.0;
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
        t1: TAU / 4.0,
        tag: Tag(0),
    };
    let path = k.make_wire(&[arc], &TOL).unwrap().shape;
    let sections = (0..4_u32)
        .map(|i| {
            let phi = TAU / 4.0 * f64::from(i) / 3.0;
            let p = Point3::new(r_path - r_path * phi.cos(), 0.0, r_path * phi.sin());
            let t = Vec3::new(phi.sin(), 0.0, phi.cos());
            let frame = Plane::from_normal(p, Dir3::new(t, &TOL).unwrap());
            octagon_on(&k, &frame, 5.0 + f64::from(i))
        })
        .collect();
    let mut centered = LoftSpec::new(sections);
    centered.guide = Guide::Centerline { path, per_gap: 4 };
    g.bench_function("4x8-centerline-preview", |b| {
        b.iter(|| black_box(build(&k, black_box(&centered), &preview, &cx).unwrap()));
    });
    g.bench_function("4x8-centerline-validated", |b| {
        b.iter(|| black_box(build(&k, black_box(&centered), &full, &cx).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
