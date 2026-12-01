//! IMP-01 budget (S08 Done-when): 1 M point evaluations of R1 "csg-100" < 200 ms on 8+ cores.
//! Run with `cargo bench -p amg-implicit --bench graph_eval` (add `--features fidget-bench`
//! for the fidget VM comparison).

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_core::{Aabb3, Point3, Vec3};
use criterion::{Criterion, criterion_group, criterion_main};
use rayon::prelude::*;

fn bench(c: &mut Criterion) {
    let g = common::csg::r1(1);
    let b = g.bounds();
    let mut rng = common::Rng(77);
    let pts: Vec<Point3> = (0..1_000_000).map(|_| rng.in_box(&b)).collect();
    let mut out = vec![0.0; pts.len()];
    let boxes: Vec<Aabb3> = pts[..100_000]
        .iter()
        .map(|p| Aabb3::new(*p - Vec3::splat(0.5), *p + Vec3::splat(0.5)))
        .collect();

    let mut grp = c.benchmark_group("graph_r1");
    grp.sample_size(20);
    grp.bench_function("eval_batch_1m", |bn| {
        bn.iter(|| g.eval_batch(black_box(&pts), &mut out))
    });
    grp.bench_function("eval_grad_100k", |bn| {
        bn.iter(|| {
            pts[..100_000]
                .par_iter()
                .map(|p| g.eval_grad(*p).0)
                .sum::<f64>()
        })
    });
    grp.bench_function("eval_interval_100k", |bn| {
        bn.iter(|| {
            boxes
                .par_iter()
                .map(|bx| g.eval_interval(bx).width())
                .sum::<f64>()
        })
    });
    #[cfg(feature = "fidget-bench")]
    {
        use fidget::shape::EzShape;
        use fidget::vm::VmShape;
        // R1 has cones; the closed-form comparison graph uses the same generator without them.
        let opts = common::csg::CsgOpts {
            prims: 100,
            extent: 100.0,
            smooth: true,
            modifiers: false,
            fields: false,
            all_prims: false,
            half_spaces: false,
            scale: false,
        };
        let g2 = common::csg::graph(1, &opts);
        let shape = VmShape::from(common::fidget_tree::to_tree(&g2).expect("closed form"));
        let xs: Vec<f32> = pts.iter().map(|p| p.x as f32).collect();
        let ys: Vec<f32> = pts.iter().map(|p| p.y as f32).collect();
        let zs: Vec<f32> = pts.iter().map(|p| p.z as f32).collect();
        grp.bench_function("ours_no_cones_1m", |bn| {
            bn.iter(|| g2.eval_batch(black_box(&pts), &mut out))
        });
        grp.bench_function("fidget_vm_no_cones_1m", |bn| {
            bn.iter(|| {
                xs.par_chunks(4096)
                    .zip(ys.par_chunks(4096))
                    .zip(zs.par_chunks(4096))
                    .map_init(
                        || (VmShape::new_float_slice_eval(), shape.ez_float_slice_tape()),
                        |(ev, tape), ((x, y), z)| {
                            ev.eval(tape, x, y, z).expect("fidget").iter().sum::<f32>()
                        },
                    )
                    .sum::<f32>()
            })
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
