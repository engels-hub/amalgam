//! INS-05 budgets (S05 §Performance targets): draft and curvature fields of a 1 M-vertex mesh
//! < 200 ms, accessibility of 1 M vertices < 1 s (the spatial index already built, as the
//! signature takes it). Run with `cargo bench -p amg-features --bench inspect_fields`.

#![allow(missing_docs, clippy::expect_used, clippy::print_stderr)] // benchmark setup

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Transform, Vec3};
use amg_features::inspect::fields::{
    CurvatureKind, accessibility, curvatures, curvatures_from_normals, draft_field, mesh_curvature,
    vertex_normals,
};
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::geodesic_sphere;
use amg_mesh::{BvhOpts, MeshSpatial};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    // 10·316² + 2 = 998 562 vertices, 1 997 120 faces.
    let m = Arc::new(geodesic_sphere(316, 50.0, None));
    let t0 = Instant::now();
    let s = MeshSpatial::build(Arc::clone(&m), &BvhOpts::default(), &ctx).expect("bvh");
    eprintln!(
        "{} vertices, {} faces; BVH build {:?}",
        m.positions.len(),
        m.face_count(),
        t0.elapsed()
    );
    let normals = vertex_normals(&m, &ctx).expect("normals");
    let pull = Dir3::new(Vec3::new(0.2, -0.1, 1.0), &amg_core::Tolerance::DEFAULT).expect("dir");
    let mut g = cr.benchmark_group("inspect_fields");
    g.sample_size(20);
    g.measurement_time(Duration::from_secs(10));
    g.bench_function("curvature_1M", |b| {
        b.iter(|| curvatures(&m, &ctx).expect("curvature"));
    });
    g.bench_function("curvature_min_1M", |b| {
        b.iter(|| mesh_curvature(&m, CurvatureKind::Min, &ctx).expect("curvature"));
    });
    g.bench_function("curvature_from_normals_1M", |b| {
        b.iter(|| curvatures_from_normals(&m, &normals, &ctx).expect("curvature"));
    });
    g.bench_function("draft_1M", |b| {
        b.iter(|| draft_field(&m, &Transform::IDENTITY, pull, &ctx).expect("draft"));
    });
    g.bench_function("accessibility_1M", |b| {
        b.iter(|| accessibility(&s, &Transform::IDENTITY, pull, &ctx).expect("access"));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
