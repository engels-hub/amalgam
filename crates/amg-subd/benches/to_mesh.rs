//! S09 FRM-16 budget (reference machine, release): `SubdMesh::to_mesh_tol(0.01 mm)` of C2
//! < 300 ms. `cold` builds a fresh `SubdMesh` per iteration (patch table included, as after a
//! form edit); `warm` reuses one whose patch table is built. C1 and `to_mesh(3)` for scale.
//! Run with `RAYON_NUM_THREADS=8 cargo bench -p amg-subd --bench to_mesh`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_subd::SubdMesh;
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let c1 = Arc::new(common::c1());
    let c2 = Arc::new(common::c2());
    let ctx = JobCtx::detached();
    let warm = SubdMesh::new(Arc::clone(&c2));
    let (mesh, level) = warm.to_mesh_tol_level(0.01, &ctx).expect("mesh");
    eprintln!(
        "C2 to_mesh_tol(0.01): level {level}, {} triangles, estimate {:.3e} mm",
        mesh.face_count(),
        warm.chord_error(level)
    );
    let mut grp = c.benchmark_group("to_mesh");
    grp.sample_size(10);
    grp.bench_function("c2_tol_0.01_cold", |b| {
        b.iter(|| {
            SubdMesh::new(Arc::clone(black_box(&c2)))
                .to_mesh_tol(0.01, &ctx)
                .expect("mesh")
        })
    });
    grp.bench_function("c2_tol_0.01_warm", |b| {
        b.iter(|| warm.to_mesh_tol(black_box(0.01), &ctx).expect("mesh"))
    });
    grp.bench_function("c2_tol_0.05_cold", |b| {
        b.iter(|| {
            SubdMesh::new(Arc::clone(black_box(&c2)))
                .to_mesh_tol(0.05, &ctx)
                .expect("mesh")
        })
    });
    grp.bench_function("c1_tol_0.01_cold", |b| {
        b.iter(|| {
            SubdMesh::new(Arc::clone(black_box(&c1)))
                .to_mesh_tol(0.01, &ctx)
                .expect("mesh")
        })
    });
    grp.bench_function("c2_to_mesh_level3", |b| {
        b.iter(|| warm.to_mesh(black_box(3)))
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
