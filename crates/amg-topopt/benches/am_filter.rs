//! GEN-06 budget (S14 Performance targets): the AM filter forward + adjoint on 1 M voxels
//! < 0.1 s. Run with `cargo bench -p amg-topopt --bench am_filter`.
//!
//! - `topopt/am-filter-1m`: the CPU f64 filter as the optimisation loop runs it, 100³ cells
//!   (all `Design`), build +Z (100 layers of 10 000 cells; the grid's own order), one forward
//!   pass and one adjoint pass on design-like densities.
//! - `topopt/am-filter-1m-x`: the same along −X (layer-major copies in and out).
//! - `topopt/am-filter-1m-gpu`: the f32 GPU sweep (upload, 100 forward dispatches, 199 adjoint
//!   dispatches, readbacks) on the device `AMG_WGPU_BACKEND` selects; skipped without one.

#![allow(
    clippy::expect_used,
    clippy::print_stdout,
    clippy::cast_possible_truncation,
    missing_docs,
    reason = "benchmark binary"
)]

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_topopt::am::AmFilter;
use amg_topopt::am::gpu::GpuAmFilter;
use amg_topopt::grid::{Cell, GridFrame};
use amg_topopt::{Axis, AxisDir};
use criterion::{Criterion, criterion_group, criterion_main};

const DIMS: [u32; 3] = [100, 100, 100];

fn frame() -> GridFrame {
    GridFrame {
        origin: amg_core::Point3::ZERO,
        h: [1.0; 3],
        dims: DIMS,
    }
}

/// Smooth blobs in [0, 1] (a design-like field) and a pseudo-random sensitivity.
fn fields(f: &GridFrame) -> (Vec<f64>, Vec<f64>) {
    let n = f.elem_count();
    let x = (0..n)
        .map(|e| {
            let p = f.elem_center(e);
            let s = (p.x * 0.21).sin() * (p.y * 0.17).cos() + (p.z * 0.13).sin();
            1.0 / (1.0 + (-8.0 * s).exp())
        })
        .collect();
    let d = (0..n)
        .map(|e| -((e as f64 * 0.618_033_988_75).fract()))
        .collect();
    (x, d)
}

fn cpu(c: &mut Criterion, name: &str, build: AxisDir) {
    let f = frame();
    let n = f.elem_count();
    let cells = vec![Cell::Design; n];
    let am = AmFilter::new(&f, &cells, build).expect("filter");
    let (x, d) = fields(&f);
    let mut printed = vec![0.0; n];
    let mut dx = vec![0.0; n];
    let mut g = c.benchmark_group("topopt");
    g.sample_size(20);
    g.bench_function(name, |b| {
        b.iter(|| {
            am.apply(&x, &mut printed);
            am.apply_adjoint(&x, &printed, &d, &mut dx);
        });
    });
    g.finish();
}

fn gpu(c: &mut Criterion) {
    if !amg_testkit::gpu_available() {
        println!("topopt/am-filter-1m-gpu skipped: no GPU adapter");
        return;
    }
    let device = Gpu::new_blocking(&GpuConfig::from_env()).expect("device");
    println!(
        "adapter: {} ({:?})",
        device.info().name,
        device.info().backend
    );
    let f = frame();
    let n = f.elem_count();
    let cells = vec![Cell::Design; n];
    let mut am = GpuAmFilter::new(device, &f, &cells, AxisDir::PLUS_Z).expect("gpu filter");
    let (x, d) = fields(&f);
    let x32: Vec<f32> = x.iter().map(|v| *v as f32).collect();
    let d32: Vec<f32> = d.iter().map(|v| *v as f32).collect();
    let (mut p, mut dx) = (vec![0.0f32; n], vec![0.0f32; n]);
    let ctx = JobCtx::detached();
    let mut g = c.benchmark_group("topopt");
    g.sample_size(20);
    g.bench_function("am-filter-1m-gpu", |b| {
        b.iter(|| {
            am.apply_both(&x32, &d32, &mut p, &mut dx, &ctx)
                .expect("gpu sweep");
        });
    });
    g.finish();
}

fn bench(c: &mut Criterion) {
    cpu(c, "am-filter-1m", AxisDir::PLUS_Z);
    cpu(
        c,
        "am-filter-1m-x",
        AxisDir {
            axis: Axis::X,
            positive: false,
        },
    );
    gpu(c);
}

criterion_group!(benches, bench);
criterion_main!(benches);
