//! IMP-04 `to_mesh` timings (no vision budget of its own; IMP-06's R2 "< 30 s" pipeline and
//! IMP-15's R3 build on it). Cases: a sphere (r 10 mm) at 0.1 mm, `union_100` (100 primitives,
//! 100 mm box) at 0.25 mm, and R1 seed 24 at 0.2 mm, raw and with the default decimation,
//! sampled on the CPU.
//! Run with `cargo bench -p amg-implicit --bench to_mesh`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use amg_implicit::{Backend, GraphBuilder, MeshOpts, Node, Primitive, to_mesh};
use amg_jobs::JobCtx;
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let sphere = {
        let mut b = GraphBuilder::new();
        let id = b
            .add(Node::Prim(Primitive::Sphere { r: 10.0 }))
            .expect("node");
        b.finish(id).expect("bounded")
    };
    let cases = [
        ("sphere-r10-h0.1", sphere, 0.1),
        ("union100-h0.25", common::csg::union_100(1), 0.25),
        ("r1s24-h0.2", common::csg::r1(24), 0.2),
    ];
    let ctx = JobCtx::detached();
    let mut grp = c.benchmark_group("to_mesh");
    grp.sample_size(10);
    for (name, g, h) in &cases {
        let raw = MeshOpts {
            decimate_tolerance: None,
            backend: Backend::Cpu,
            ..MeshOpts::new(*h)
        };
        let dec = MeshOpts {
            backend: Backend::Cpu,
            ..MeshOpts::new(*h)
        };
        let (m, rep) = to_mesh(g, &raw, None, &ctx).expect("mesh");
        eprintln!(
            "{name}: {} bricks, {} tris raw, fallback {:?}, SI {}",
            rep.bricks,
            m.tris.len(),
            rep.fallback,
            rep.self_intersections
        );
        grp.bench_function(format!("{name}-raw"), |b| {
            b.iter(|| to_mesh(black_box(g), &raw, None, &ctx).expect("mesh"))
        });
        grp.bench_function(format!("{name}-decimated"), |b| {
            b.iter(|| to_mesh(black_box(g), &dec, None, &ctx).expect("mesh"))
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
