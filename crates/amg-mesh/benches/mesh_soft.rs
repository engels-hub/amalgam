//! MESH-15 budget: a manipulator drag previews at >= 30 fps on a 1 M-tri mesh, i.e. one
//! preview update (soft transform of the moved region's proxy) < 33 ms. Also times the
//! one-off weight computation per selection and the full-resolution apply used by the feature.
//! Run with `cargo bench -p amg-mesh --bench mesh_soft`.

#![allow(clippy::expect_used)] // benchmark setup panics on bad fixtures

use std::hint::black_box;
use std::time::Instant;

use amg_core::{Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{FaceId, Falloff, SOFT_PREVIEW_FACES, SoftPreview, soft_weights};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let m = benchmark_sphere(BenchSize::M1, 1);
    assert!(m.face_count() > 1_000_000);
    let ctx = JobCtx::detached();
    // A 3 mm cap on top of the 10 mm sphere (a face group of a scan).
    let top = Point3::new(0.0, 0.0, 10.0);
    let faces: Vec<FaceId> = (0..m.face_count() as u32)
        .map(FaceId)
        .filter(|&f| {
            let [a, b, d] = m.triangle(f);
            ((a + b + d) / 3.0).distance(top) < 3.0
        })
        .collect();
    let t = Transform::from_translation(Vec3::new(0.3, -0.2, 1.5))
        * Transform::from_axis_angle(Vec3::X, 0.05);
    let mut g = c.benchmark_group("soft_1m");
    g.sample_size(10);
    for (name, fo) in [
        ("smooth_r5", Falloff::Smooth { radius: 5.0 }),
        ("geodesic_r5", Falloff::Geodesic { radius: 5.0 }),
        ("smooth_r15_whole", Falloff::Smooth { radius: 15.0 }),
    ] {
        g.bench_function(format!("weights_{name}"), |b| {
            b.iter(|| soft_weights(black_box(&m), &faces, fo, &ctx).expect("weights"))
        });
        let w = soft_weights(&m, &faces, fo, &ctx).expect("weights");
        let mut out = m.positions.clone();
        g.bench_function(format!("apply_full_{name}"), |b| {
            b.iter(|| w.apply(&m.positions, black_box(&t), &mut out))
        });
        let start = Instant::now();
        let p = SoftPreview::from_weights(&m, &w, SOFT_PREVIEW_FACES, &ctx).expect("preview");
        eprintln!(
            "soft_1m/{name}: {} affected vertices, region {} faces -> proxy {} faces \
             (decimated {}), proxy build {:?}",
            w.len(),
            p.region_faces,
            p.mesh.face_count(),
            p.decimated,
            start.elapsed()
        );
        let mut buf = Vec::new();
        g.bench_function(format!("preview_update_{name}"), |b| {
            b.iter(|| p.update(black_box(&t), &mut buf))
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
