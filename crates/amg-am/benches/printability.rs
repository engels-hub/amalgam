//! AM-07 budget (S16): the printability check of a 1 M-triangle model at 0.2 mm layers runs in
//! < 10 s as a job. Inputs: the MESH-28 benchmark sphere (≈ 21 mm tall, ≈ 100 layers) and the
//! same mesh scaled ×5 (≈ 106 mm, ≈ 500 layers). Measured: the full check (MESH-11 thickness on
//! the CPU + sliced preview + layer checks; the MESH-03 index is built once, as the UI caches
//! it) and the placement-dependent part alone (thickness cached, as after a move). Run with
//! `cargo bench -p amg-am --bench printability`; medians are printed always and asserted only
//! under `AMG_STRICT_TIMING=1`.

#![allow(
    clippy::expect_used,
    clippy::print_stderr,
    clippy::print_stdout,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_am::place::{Placement, effective_transform};
use amg_am::printability::{PrintabilityOpts, check_printability};
use amg_core::glam::{DQuat, DVec2};
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, ComputeBackend, MeshSpatial, ThicknessOpts};
use criterion::{Criterion, criterion_group, criterion_main};

fn median_s(mut f: impl FnMut()) -> f64 {
    f();
    let mut t: Vec<f64> = (0..5)
        .map(|_| {
            let s = Instant::now();
            f();
            s.elapsed().as_secs_f64()
        })
        .collect();
    t.sort_by(f64::total_cmp);
    t[t.len() / 2]
}

fn opts() -> PrintabilityOpts {
    PrintabilityOpts {
        nozzle: 0.4,
        wall_factor: 2.0,
        min_feature: 0.4,
        layer_height: 0.2,
        first_layer_height: 0.2,
        raster: 0.0,
        max_rows: 4096,
        thickness: ThicknessOpts {
            backend: ComputeBackend::Cpu,
            ..ThicknessOpts::default()
        },
    }
}

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let o = opts();
    let mut g = cr.benchmark_group("printability_1M");
    g.sample_size(10);
    for (name, scale) in [("sphere", 1.0), ("sphere_x5", 5.0)] {
        let mut m = benchmark_sphere(BenchSize::M1, 7);
        for p in &mut m.positions {
            *p *= scale;
        }
        let mesh = Arc::new(m);
        let s = MeshSpatial::build(mesh.clone(), &BvhOpts::default(), &ctx).expect("bvh");
        let p = Placement::on_plate(DQuat::from_rotation_z(0.4), DVec2::splat(110.0));
        let t = effective_transform(&mesh, &p);
        let first = check_printability(&s, &t, &o, None, None, &ctx).expect("check");
        let field = Arc::clone(&first.thickness);
        let full = median_s(|| {
            black_box(check_printability(&s, &t, &o, None, None, &ctx).expect("check"));
        });
        let cached = median_s(|| {
            black_box(
                check_printability(&s, &t, &o, Some(Arc::clone(&field)), None, &ctx)
                    .expect("check"),
            );
        });
        eprintln!(
            "AM-07 {name}: {} tris, {} layers: full {full:.3} s (budget 10), thickness cached {cached:.3} s",
            mesh.face_count(),
            first.layer_count
        );
        if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
            assert!(full < 10.0, "{name}: {full:.3} s");
        }
        g.bench_function(format!("{name}_full"), |b| {
            b.iter(|| black_box(check_printability(&s, &t, &o, None, None, &ctx).expect("check")));
        });
        g.bench_function(format!("{name}_thickness_cached"), |b| {
            b.iter(|| {
                black_box(
                    check_printability(&s, &t, &o, Some(Arc::clone(&field)), None, &ctx)
                        .expect("check"),
                )
            });
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
