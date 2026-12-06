//! S09 FRM-15 budgets (reference machine, release): `StencilTable::build` of C2 at level 3
//! < 100 ms; `StencilTable::apply` of C2 at level 3 (128 k points) < 2 ms on 8 cores.
//! Also `apply_partial` after moving 10 vertices, and C1 for scale.
//! Run with `RAYON_NUM_THREADS=8 cargo bench -p amg-subd --bench stencils`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_core::Vec3;
use amg_subd::VertId;
use amg_subd::eval::{StencilTable, refine};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let c1 = common::c1();
    let c2 = common::c2();
    let st2 = StencilTable::build(&c2, 3);
    let st1 = StencilTable::build(&c1, 3);
    let mut out2 = refine(&c2, 3);
    let mut out1 = refine(&c1, 3);
    // Ten vertices moved by 1 mm (a typical drag step).
    let ids: Vec<VertId> = c2.vertices().step_by(97).take(10).collect();
    let moved: Vec<_> = ids
        .iter()
        .map(|&v| (v, c2.position(v) + Vec3::new(1.0, 0.5, -0.25)))
        .collect();
    let edited = c2.with_positions(&moved).expect("edit");
    let mut grp = c.benchmark_group("stencils");
    grp.sample_size(30);
    grp.bench_function("c2_level3_build", |b| {
        b.iter(|| StencilTable::build(black_box(&c2), 3))
    });
    grp.bench_function("c2_level3_apply", |b| {
        b.iter(|| st2.apply(black_box(&c2), &mut out2))
    });
    grp.bench_function("c2_level3_apply_partial_10", |b| {
        b.iter(|| st2.apply_partial(black_box(&edited), &ids, &mut out2))
    });
    grp.bench_function("c1_level3_build", |b| {
        b.iter(|| StencilTable::build(black_box(&c1), 3))
    });
    grp.bench_function("c1_level3_apply", |b| {
        b.iter(|| st1.apply(black_box(&c1), &mut out1))
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
