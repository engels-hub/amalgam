//! MESH-11 budget (S07): wall thickness (9 rays per vertex) of 100 k / 1 M triangles < 0.1 s /
//! 1 s on the GPU. The CPU path is measured too. The spatial index is built once outside the
//! timed loop (it is shared with the other MESH-03 queries). Without an adapter only the CPU
//! benches run. Run with `cargo bench -p amg-mesh --bench mesh_thickness`.

#![allow(clippy::expect_used, clippy::print_stderr)] // benchmark setup panics on bad fixtures

use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, ComputeBackend, MeshSpatial, ThicknessOpts, wall_thickness};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).ok();
    match &gpu {
        Some(g) => eprintln!("adapter: {} ({:?})", g.info().name, g.info().backend),
        None => eprintln!("no GPU adapter: CPU benches only"),
    }
    let mut g = cr.benchmark_group("mesh_thickness");
    g.sample_size(10);
    for (name, size) in [("100k", BenchSize::K100), ("1M", BenchSize::M1)] {
        let m = Arc::new(benchmark_sphere(size, 1));
        eprintln!(
            "{name}: {} tris, {} vertices",
            m.face_count(),
            m.vertex_count()
        );
        let s = MeshSpatial::build(m, &BvhOpts::default(), &ctx).expect("spatial");
        if let Some(gpu) = &gpu {
            let opts = ThicknessOpts {
                backend: ComputeBackend::Gpu,
                ..ThicknessOpts::default()
            };
            g.bench_function(format!("wall_thickness_gpu_{name}"), |b| {
                b.iter(|| wall_thickness(&s, &opts, Some(gpu), &ctx).expect("gpu"));
            });
        }
        let opts = ThicknessOpts {
            backend: ComputeBackend::Cpu,
            ..ThicknessOpts::default()
        };
        g.bench_function(format!("wall_thickness_cpu_{name}"), |b| {
            b.iter(|| wall_thickness(&s, &opts, None, &ctx).expect("cpu"));
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
