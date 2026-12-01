//! IMP-02 budget (S08 Performance targets): R1 "csg-100" sampled at 512³ effective resolution
//! (band 2 cells) in < 1 s on the GPU and < 10 s on the CPU fallback.
//! Run with `cargo bench -p amg-implicit --bench sample`. The GPU case needs an adapter
//! (`AMG_WGPU_BACKEND` picks it) and is skipped without one.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_implicit::{Backend, GpuEvaluator, sample};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    // R1 seed 1 is the S08 reference; R1 seed 24 and `union_100` have more surface.
    let cases = [
        ("r1", common::csg::r1(1)),
        ("r1s24", common::csg::r1(24)),
        ("union100", common::csg::union_100(1)),
    ];
    let ctx = JobCtx::detached();
    let ev = amg_testkit::gpu_available().then(|| {
        let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed");
        GpuEvaluator::new(&gpu).expect("pipelines")
    });

    let mut grp = c.benchmark_group("budget");
    grp.sample_size(10);
    for (name, g) in &cases {
        let req = common::r1_request(g, 512);
        if let Some(ev) = &ev {
            // Warm-up outside the measurement (first-use driver work).
            sample(g, &req, Backend::Gpu, Some(ev), &ctx).expect("gpu sample");
            grp.bench_function(format!("implicit-{name}-sample-512-gpu"), |b| {
                b.iter(|| sample(black_box(g), &req, Backend::Gpu, Some(ev), &ctx).expect("gpu"))
            });
        }
        grp.bench_function(format!("implicit-{name}-sample-512-cpu"), |b| {
            b.iter(|| sample(black_box(g), &req, Backend::Cpu, None, &ctx).expect("cpu"))
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
