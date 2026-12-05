//! IMP-10 budget (S08 IMP-10 Done-when): each of the three automated-modeling reference cases
//! (`tests/common/connect_cases.rs`: A bridge, B tripod, C bracket) finishes in < 10 s:
//! `connect` (ports, free-space grid, Steiner tree, smoothing, graph) plus `to_mesh` of the
//! result at 0.5 mm with the default options, CPU (`budget/implicit-connect-<case>`). Also
//! timed: `connect` alone (`connect/<case>`).
//! Run with `cargo bench -p amg-implicit --bench connect`.

#![allow(clippy::expect_used, clippy::print_stderr, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_implicit::{
    Backend, ConnectInput, ConnectParams, GraphBuilder, MeshOpts, MeshSdf, Node, SdfGraph, connect,
    to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use common::connect_cases::{self, ConnectCase, face_mesh};
use criterion::{Criterion, criterion_group, criterion_main};

fn graph(m: &IndexedMesh) -> Arc<SdfGraph> {
    let ctx = JobCtx::detached();
    let s = MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx).expect("bvh");
    s.prepare_winding(&ctx).expect("winding");
    let mut b = GraphBuilder::new();
    let n = b
        .add(Node::MeshSdf(Arc::new(MeshSdf::new(Arc::new(s), 20.0))))
        .expect("node");
    Arc::new(b.finish(n).expect("graph"))
}

struct Inputs {
    faces: Vec<Arc<IndexedMesh>>,
    bodies: Vec<Arc<SdfGraph>>,
    obstacles: Vec<Arc<SdfGraph>>,
    params: ConnectParams,
}

fn inputs(c: &ConnectCase) -> Inputs {
    Inputs {
        faces: c
            .faces
            .iter()
            .map(|&(b, g)| Arc::new(face_mesh(&c.bodies[b], g)))
            .collect(),
        bodies: c.bodies.iter().map(graph).collect(),
        obstacles: c.obstacles.iter().map(graph).collect(),
        params: ConnectParams::new(0.5 * c.diameter, c.clearance, c.smoothness),
    }
}

fn input(i: &Inputs) -> ConnectInput<'_> {
    ConnectInput {
        faces: &i.faces,
        bodies: &i.bodies,
        obstacles: &i.obstacles,
        params: i.params,
    }
}

fn bench(c: &mut Criterion) {
    let ctx = JobCtx::detached();
    let opts = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(0.5)
    };
    let mut grp = c.benchmark_group("budget");
    grp.sample_size(10);
    grp.measurement_time(Duration::from_secs(20));
    let cases: Vec<(ConnectCase, Inputs)> = connect_cases::all()
        .into_iter()
        .map(|c| {
            let i = inputs(&c);
            (c, i)
        })
        .collect();
    for (case, i) in &cases {
        let t0 = Instant::now();
        let conn = connect(&input(i), &ctx).expect("connect");
        let t1 = Instant::now();
        let (m, rep) = to_mesh(&conn.graph, &opts, None, &ctx).expect("mesh");
        eprintln!(
            "IMP-10 {}: connect {:.3} s + to_mesh {:.3} s = {:.3} s ({} tris, fallback {:?})",
            case.name,
            (t1 - t0).as_secs_f64(),
            t1.elapsed().as_secs_f64(),
            t0.elapsed().as_secs_f64(),
            m.face_count(),
            rep.fallback
        );
        grp.bench_function(format!("implicit-connect-{}", case.name), |b| {
            b.iter(|| {
                let conn = connect(&input(black_box(i)), &ctx).expect("connect");
                to_mesh(&conn.graph, &opts, None, &ctx).expect("mesh")
            })
        });
    }
    grp.finish();
    let mut grp = c.benchmark_group("connect");
    grp.sample_size(10);
    for (case, i) in &cases {
        grp.bench_function(case.name, |b| {
            b.iter(|| connect(&input(black_box(i)), &ctx).expect("connect"))
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
