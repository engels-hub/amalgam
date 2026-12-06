//! S09 FRM-15 patch table (no budget in the vision doc; recorded for FRM-14): build of C1 and
//! C2 at isolation level 6, `eval` on regular and end-cap patches, `closest_point`.
//! Run with `RAYON_NUM_THREADS=8 cargo bench -p amg-subd --bench patch_table`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_core::Point3;
use amg_subd::FaceId;
use amg_subd::eval::{DEFAULT_ISOLATION_LEVEL, PatchTable};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let c1 = common::c1();
    let c2 = common::c2();
    let pt = PatchTable::build(&c2, DEFAULT_ISOLATION_LEVEL);
    let faces: Vec<FaceId> = c2.faces().collect();
    let mut rng = common::Lcg(7);
    let params: Vec<(FaceId, [f64; 2])> = (0..1000)
        .map(|_| {
            (
                faces[(rng.next() * faces.len() as f64) as usize],
                [rng.next(), rng.next()],
            )
        })
        .collect();
    let queries: Vec<Point3> = params
        .iter()
        .map(|&(f, uv)| {
            let e = pt.eval(f, 0, uv);
            e.point + e.normal().expect("normal") * (2.0 * rng.next() - 1.0) * 4.0
        })
        .collect();
    let mut grp = c.benchmark_group("patch_table");
    grp.sample_size(20);
    grp.bench_function("c2_build_l6", |b| {
        b.iter(|| PatchTable::build(black_box(&c2), DEFAULT_ISOLATION_LEVEL))
    });
    grp.bench_function("c1_build_l6", |b| {
        b.iter(|| PatchTable::build(black_box(&c1), DEFAULT_ISOLATION_LEVEL))
    });
    grp.bench_function("c2_eval_1000_random", |b| {
        b.iter(|| {
            for &(f, uv) in &params {
                black_box(pt.eval(f, 0, uv));
            }
        })
    });
    grp.bench_function("c2_closest_point_1000", |b| {
        b.iter(|| {
            for &p in &queries {
                black_box(pt.closest_point(p, 6.0));
            }
        })
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
