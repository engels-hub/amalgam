//! BREP-11: modelled thread costs. S02's budget: an M6×20 thread builds in < 200 ms (tool and
//! cut; the rod is built outside the timed loop). Also the helix alone, the groove tool alone,
//! and an M20×40 internal thread. Validation is off, as for a release build's default policy.
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "benchmark code")]

use std::f64::consts::TAU;
use std::hint::black_box;

use amg_brep::thread::{ThreadKind, ThreadSpec, cut_thread, thread_helix, thread_tool};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, JobCtx, KernelConfig, OcctKernel, Plane, Shape, Validate,
};
use criterion::{Criterion, criterion_group, criterion_main};

fn blank(k: &OcctKernel, spec: &ThreadSpec, ctx: &JobCtx) -> Shape {
    match spec.kind {
        ThreadKind::External => {
            k.make_cylinder(&spec.axis, spec.blank_radius(), spec.length, TAU)
                .unwrap()
                .shape
        }
        ThreadKind::Internal => {
            let outer = k
                .make_cylinder(&spec.axis, spec.major(), spec.length, TAU)
                .unwrap()
                .shape;
            let mut below = spec.axis;
            below.origin = spec.axis.origin - spec.axis.normal.get();
            let hole = k
                .make_cylinder(&below, spec.blank_radius(), spec.length + 2.0, TAU)
                .unwrap()
                .shape;
            k.boolean(BoolOp::Cut, &[outer], &[hole], &BoolOpts::default(), ctx)
                .unwrap()
                .shape
        }
    }
}

fn bench(c: &mut Criterion) {
    let k = OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    });
    let ctx = JobCtx::detached();
    let m6 = ThreadSpec::iso_coarse(Plane::XY, 6.0, 20.0, ThreadKind::External).unwrap();
    let rod = blank(&k, &m6, &ctx);
    let mut group = c.benchmark_group("brep-thread");
    group.sample_size(20);
    let helix = thread_helix(&m6);
    group.bench_function("helix-22-turns", |b| {
        b.iter(|| black_box(k.helix(&helix).unwrap()));
    });
    group.bench_function("m6x20-tool", |b| {
        b.iter(|| black_box(thread_tool(&k, &m6, &ctx).unwrap()));
    });
    group.bench_function("m6x20-external", |b| {
        b.iter(|| black_box(cut_thread(&k, &rod, &m6, &BoolOpts::default(), &ctx).unwrap()));
    });
    let m6i = ThreadSpec {
        kind: ThreadKind::Internal,
        ..m6.clone()
    };
    let nut6 = blank(&k, &m6i, &ctx);
    group.bench_function("m6x20-internal", |b| {
        b.iter(|| black_box(cut_thread(&k, &nut6, &m6i, &BoolOpts::default(), &ctx).unwrap()));
    });
    group.sample_size(10);
    let m20 = ThreadSpec::iso_coarse(Plane::XY, 20.0, 40.0, ThreadKind::Internal).unwrap();
    let nut20 = blank(&k, &m20, &ctx);
    group.bench_function("m20x40-internal", |b| {
        b.iter(|| black_box(cut_thread(&k, &nut20, &m20, &BoolOpts::default(), &ctx).unwrap()));
    });
    group.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
