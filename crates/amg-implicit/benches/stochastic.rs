//! IMP-14 budget (S08 Done-when): a 100 mm part at a 5 mm mean cell builds its Voronoi-foam beam
//! graph in < 5 s (`budget/implicit-stochastic-100mm-5mm`: a 100 mm cube rounded 5 mm, 0.5 mm
//! struts; jittered seeds, exact Delaunay, Voronoi edges, clipping). Also timed: the Delaunay
//! triangulation of 10 648 jittered seeds (`implicit/delaunay-10k`) and a 1 mm foam in the same
//! cube (`implicit/stochastic-100mm-1mm`, about 100× the seeds).
//! Run with `cargo bench -p amg-implicit --bench stochastic`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

use std::hint::black_box;
use std::time::Duration;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::lattice::stochastic::{Delaunay, jittered_seeds};
use amg_implicit::{BeamGraph, GraphBuilder, Node, Primitive};
use amg_jobs::JobCtx;
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let ctx = JobCtx::detached();
    let mut b = GraphBuilder::new();
    let cube = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::splat(50.0),
            corner_r: 5.0,
        }))
        .expect("box");
    let part = b.finish(cube).expect("bounded");
    let bounds = part.bounds();

    let g = BeamGraph::stochastic(&part, bounds, 5.0, 0.5, 2026, &ctx).expect("foam");
    eprintln!(
        "100 mm, 5 mm: {} nodes, {} beams",
        g.nodes.len(),
        g.beams.len()
    );
    let mut grp = c.benchmark_group("budget");
    grp.sample_size(20);
    grp.measurement_time(Duration::from_secs(10));
    grp.bench_function("implicit-stochastic-100mm-5mm", |bn| {
        bn.iter(|| {
            BeamGraph::stochastic(black_box(&part), bounds, 5.0, 0.5, 2026, &ctx).expect("foam")
        })
    });
    grp.finish();

    let mut grp = c.benchmark_group("implicit");
    grp.sample_size(10);
    grp.measurement_time(Duration::from_secs(20));
    let seeds = jittered_seeds(&Aabb3::new(Point3::splat(0.0), Point3::splat(21.5)), 1.0, 7)
        .expect("seeds");
    grp.bench_function("delaunay-10k", |bn| {
        bn.iter(|| Delaunay::new(black_box(seeds.clone()), &ctx).expect("delaunay"))
    });
    let g = BeamGraph::stochastic(&part, bounds, 1.0, 0.2, 2026, &ctx).expect("foam");
    eprintln!(
        "100 mm, 1 mm: {} nodes, {} beams",
        g.nodes.len(),
        g.beams.len()
    );
    grp.bench_function("stochastic-100mm-1mm", |bn| {
        bn.iter(|| {
            BeamGraph::stochastic(black_box(&part), bounds, 1.0, 0.2, 2026, &ctx).expect("foam")
        })
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
