//! IMP-12 budget (S08 Done-when): baking a 1 M-tri, 100 mm part at 0.25 mm (band 1 mm) into a
//! `SampledGrid` takes < 5 s. Also the GPU `sample()` of the baked grid (the reason to bake).
//! Run with `cargo bench -p amg-implicit --bench grid`. The GPU case needs an adapter and is
//! skipped without one.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::sync::Arc;

use amg_core::{Aabb3, Vec3};
use amg_implicit::{Backend, GpuEvaluator, GraphBuilder, MeshSdf, Node, SampledGrid, sample};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let ctx = JobCtx::detached();
    let sdf = MeshSdf::new(common::spatial(common::budget_mesh()), 1.0);
    let a = sdf.spatial().mesh().aabb();
    let b = Aabb3::new(a.min - Vec3::splat(1.25), a.max + Vec3::splat(1.25));

    let mut grp = c.benchmark_group("budget");
    grp.sample_size(10);
    grp.bench_function("implicit-grid-bake-1m-tris-025mm", |bn| {
        bn.iter(|| SampledGrid::bake_mesh(black_box(&sdf), b, 0.25, 1.0, &ctx).expect("bake"))
    });

    if amg_testkit::gpu_available() {
        let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed");
        let ev = GpuEvaluator::new(&gpu).expect("pipelines");
        let g = SampledGrid::bake_mesh(&sdf, b, 0.25, 1.0, &ctx).expect("bake");
        let mut gb = GraphBuilder::new();
        let id = gb.add(Node::Grid(Arc::new(g))).expect("grid");
        let graph = gb.finish(id).expect("bounded");
        let req = common::r1_request(&graph, 512);
        sample(&graph, &req, Backend::Gpu, Some(&ev), &ctx).expect("warm-up");
        grp.bench_function("implicit-grid-sample-512-gpu", |bn| {
            bn.iter(|| sample(black_box(&graph), &req, Backend::Gpu, Some(&ev), &ctx).expect("gpu"))
        });
        grp.bench_function("implicit-grid-sample-512-cpu", |bn| {
            bn.iter(|| sample(black_box(&graph), &req, Backend::Cpu, None, &ctx).expect("cpu"))
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
