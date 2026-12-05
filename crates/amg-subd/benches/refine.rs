//! S09 FRM-01 budget: `refine` of C2 at level 3 < 20 ms (reference machine, release).
//! Also C1 at level 3 and C2 at levels 1–2 for scale.
//! Run with `cargo bench -p amg-subd --bench refine`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_subd::eval::{limit_of_vertices, refine};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let c1 = common::c1();
    let c2 = common::c2();
    let mut grp = c.benchmark_group("refine");
    grp.sample_size(30);
    grp.bench_function("c2_level3", |b| b.iter(|| refine(black_box(&c2), 3)));
    grp.bench_function("c2_level2", |b| b.iter(|| refine(black_box(&c2), 2)));
    grp.bench_function("c2_level1", |b| b.iter(|| refine(black_box(&c2), 1)));
    grp.bench_function("c1_level3", |b| b.iter(|| refine(black_box(&c1), 3)));
    grp.bench_function("c2_limit_of_vertices", |b| {
        b.iter(|| limit_of_vertices(black_box(&c2)))
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
