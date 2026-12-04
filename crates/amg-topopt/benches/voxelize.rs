//! GEN-02 budget (S14 Performance targets): voxelising a 1 M-triangle preserve set into 1 M
//! voxels < 5 s. Run with `cargo bench -p amg-topopt --bench voxelize`.
//!
//! - `topopt/voxelize-1m`: `build_grid` on the S07 1 M-triangle benchmark sphere (scaled to a
//!   100 mm part), `Voxels(1 M)`, spatial index prepared (the budget case).
//! - `topopt/voxelize-1m-with-index`: the same including the MESH-03 BVH and winding tree.

#![allow(clippy::expect_used, missing_docs, reason = "benchmark setup")]

use std::hint::black_box;
use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_topopt::grid::{DesignSpace, Resolution, SpaceBody, build_grid};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let ctx = JobCtx::detached();
    let mut m = benchmark_sphere(BenchSize::M1, 1);
    for p in &mut m.positions {
        *p *= 5.0;
    }
    let m = Arc::new(m);
    let space = DesignSpace {
        preserves: vec![SpaceBody::from_mesh(m.clone(), 0.0, "Budget", &ctx).expect("body")],
        resolution: Resolution::Voxels(1_000_000),
        ..DesignSpace::default()
    };
    let mut g = c.benchmark_group("topopt");
    g.sample_size(10);
    g.bench_function("voxelize-1m", |b| {
        b.iter(|| build_grid(black_box(&space), 0.5, &ctx).expect("grid"))
    });
    g.bench_function("voxelize-1m-with-index", |b| {
        b.iter(|| {
            let body = SpaceBody::from_mesh(m.clone(), 0.0, "Budget", &ctx).expect("body");
            let s = DesignSpace {
                preserves: vec![body],
                resolution: Resolution::Voxels(1_000_000),
                ..DesignSpace::default()
            };
            build_grid(black_box(&s), 0.5, &ctx).expect("grid")
        })
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
