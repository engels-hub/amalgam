//! IMP-05 budget (S08 Performance targets): the ray-march pass of R2 "lattice-bracket" at
//! 1920 × 1080 takes ≤ 8 ms of GPU time on the reference machine. The fine preview grid is
//! sampled once; each iteration ray-marches one frame of an orbit. Criterion measures the wall
//! time of encode + submit + wait; the GPU time from timestamp queries is printed before
//! (p50 / p99 / max over 240 frames). Run with `cargo bench -p amg-implicit --bench raymarch`;
//! it needs an adapter (`AMG_WGPU_BACKEND` picks it) and is skipped without one.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use amg_core::Transform;
use amg_implicit::preview::{MarchOptions, PreviewTargets, preview_cells, preview_request};
use amg_implicit::{Backend, RayMarcher, sample};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: raymarch bench skipped");
        return;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed");
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let g = common::r2_lattice_bracket(1.0);
    let cells = preview_cells(g.bounds()).expect("bounded");
    let bricks = sample(
        &g,
        &preview_request(g.bounds(), cells.fine),
        Backend::Auto,
        None,
        &JobCtx::detached(),
    )
    .expect("fine grid");
    let vol = m
        .upload(&gpu, &bricks, Transform::IDENTITY, [0.6, 0.6, 0.6, 1.0])
        .expect("upload");
    let size = [1920, 1080];
    if gpu.has(wgpu::Features::TIMESTAMP_QUERY) {
        let mut t = common::time_raymarch(&gpu, &m, &[&vol], size, 240);
        t.sort_by(f64::total_cmp);
        eprintln!(
            "R2 ray march 1920x1080 ({} bricks, cell {:.3} mm) GPU: p50 {:.2} ms, p99 {:.2} ms, \
             max {:.2} ms",
            vol.brick_count(),
            cells.fine,
            t[t.len() / 2],
            t[t.len() * 99 / 100],
            t[t.len() - 1]
        );
    }
    let targets = PreviewTargets::new(&gpu, size);
    let mut frame = 0usize;
    c.bench_function("budget/implicit-raymarch-r2-1080p", |b| {
        b.iter(|| {
            let cam = common::r2_orbit_camera(frame, 240, size);
            frame += 1;
            let mut enc = gpu
                .device()
                .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
            m.encode_with(
                &mut enc,
                &cam,
                &[&vol],
                &targets.color_view,
                &targets.depth_view,
                size,
                &MarchOptions::default(),
            );
            let idx = gpu.queue().submit([enc.finish()]);
            gpu.device()
                .poll(wgpu::PollType::Wait {
                    submission_index: Some(idx),
                    timeout: None,
                })
                .expect("poll");
        });
    });
}

criterion_group! {
    name = benches;
    config = Criterion::default().sample_size(30);
    targets = bench
}
criterion_main!(benches);
