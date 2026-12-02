//! IMP-06 budget (S08 Performance targets): R2 "lattice-bracket" full pipeline to a watertight
//! mesh < 30 s (rounded box 100 × 60 × 40 mm, gyroid sheet 8 mm cell, 0.8 mm wall, 1.5 mm
//! skin, meshed at 0.2 mm), CPU sampling, raw extraction (`budget/implicit-r2-lattice-h0.2`).
//! IMP-17: the same with the default options, decimation on
//! (`budget/implicit-r2-lattice-h0.2-default`, < 2× the raw case).
//! Also timed: the sampling step alone and lattice evaluation throughput per kind.
//! Run with `cargo bench -p amg-implicit --bench lattice`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::sync::Arc;
use std::time::Duration;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::{
    Backend, GraphBuilder, LatticeNode, MeshOpts, Node, Primitive, SampleRequest, Scalar,
    StrutCell, TpmsKind, TpmsMode, UnitCell, sample, to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::BoolOp;
use criterion::{Criterion, criterion_group, criterion_main};

fn clipped(l: LatticeNode) -> amg_implicit::SdfGraph {
    let mut b = GraphBuilder::new();
    let l = b.add(Node::Lattice(l)).expect("lattice");
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::splat(50.0),
            corner_r: 0.0,
        }))
        .expect("box");
    let r = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: l,
            b: bx,
            blend: 0.0,
        })
        .expect("bool");
    b.finish(r).expect("bounded")
}

fn bench(c: &mut Criterion) {
    let ctx = JobCtx::detached();
    let r2 = common::r2_lattice_bracket(1.0);
    let raw = MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(0.2)
    };
    let (m, rep) = to_mesh(&r2, &raw, None, &ctx).expect("mesh");
    eprintln!(
        "R2: {} bricks, {} tris, fallback {:?}, SI {}, {:.2} s",
        rep.bricks,
        m.tris.len(),
        rep.fallback,
        rep.self_intersections,
        rep.seconds
    );
    drop(m);
    let mut grp = c.benchmark_group("budget");
    grp.sample_size(10);
    grp.measurement_time(Duration::from_secs(60));
    grp.bench_function("implicit-r2-lattice-h0.2", |b| {
        b.iter(|| to_mesh(black_box(&r2), &raw, None, &ctx).expect("mesh"))
    });
    let default = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(0.2)
    };
    grp.bench_function("implicit-r2-lattice-h0.2-default", |b| {
        b.iter(|| to_mesh(black_box(&r2), &default, None, &ctx).expect("mesh"))
    });
    let bounds = r2.bounds();
    let req = SampleRequest {
        bounds: Aabb3::new(bounds.min - Vec3::splat(0.4), bounds.max + Vec3::splat(0.4)),
        cell_size: 0.2,
        band: 0.2,
    };
    grp.bench_function("implicit-r2-lattice-sample-h0.2", |b| {
        b.iter(|| sample(black_box(&r2), &req, Backend::Cpu, None, &ctx).expect("sample"))
    });
    grp.finish();

    // Evaluation throughput: 1 M points in a 100 mm box.
    let mut grp = c.benchmark_group("lattice_eval_1m");
    grp.sample_size(10);
    let mut rng = common::Rng(1);
    let pts: Vec<Point3> = (0..1_000_000)
        .map(|_| {
            Point3::new(
                rng.range(-50.0, 50.0),
                rng.range(-50.0, 50.0),
                rng.range(-50.0, 50.0),
            )
        })
        .collect();
    let mut out = vec![0.0; pts.len()];
    for kind in [TpmsKind::Gyroid, TpmsKind::Neovius] {
        let g = clipped(LatticeNode::tpms(
            kind,
            TpmsMode::Sheet,
            8.0,
            Scalar::Const(0.8),
        ));
        grp.bench_function(format!("{kind:?}"), |b| {
            b.iter(|| g.eval_batch(&pts, &mut out))
        });
    }
    for cell in [StrutCell::Cubic, StrutCell::Octet] {
        let g = clipped(LatticeNode::strut(
            Arc::new(UnitCell::builtin(cell)),
            6.0,
            Scalar::Const(1.0),
        ));
        grp.bench_function(format!("{cell:?}"), |b| {
            b.iter(|| g.eval_batch(&pts, &mut out))
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
