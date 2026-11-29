//! RND-17 ground grid bench (spec S10 RND-17 Done-when 4: the viewport frame budget is still met
//! with the grid on). Headless: no window, no egui.
//!
//! The S10 vision-budget scene (a 5 M-triangle sphere with 100 k edge segments,
//! `ShadedVisibleEdges`, 2560x1440, 4x MSAA) orbits for 600 frames, with at most two frames in
//! flight, without and with the grid. The camera looks down on the plane, so the grid covers the
//! whole background. Reported: the GPU time of the `ground grid` pass, the whole frame's GPU
//! time and the CPU time of `encode` (needs `TIMESTAMP_QUERY` for the GPU figures).
//!
//! Budgets, asserted with the grid on only with `AMG_STRICT_TIMING=1`: frame GPU p99 <= 12 ms and
//! wall p99 <= 16.6 ms (vision), grid pass GPU p99 <= 1 ms.
//! `cargo bench -p amg-render --bench ground_grid -- --test` runs a tiny version.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "bench code")]

use std::collections::HashMap;
use std::hint::black_box;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::{
    Camera, EdgeData, Instance, MeshData, Polyline, Projection, Renderer, RendererConfig, ViewId,
    ViewStyle, VisualStyle, upload_edges, upload_mesh, wgpu,
};
use criterion::{Criterion, criterion_group, criterion_main};

const FRAMES: usize = 600;
const SIZE: [u32; 2] = [2560, 1440];
/// Radius of the sphere, mm.
const RADIUS: f64 = 100.0;
/// Polylines of the edge set and segments per polyline: 100 k segments.
const EDGES: usize = 200;
const SEGMENTS: usize = 500;

fn test_mode() -> bool {
    std::env::args().any(|a| a == "--test")
}

fn strict() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn gpu() -> Option<Arc<Gpu>> {
    let mut cfg = GpuConfig::from_env();
    cfg.optional_features |= amg_render::OPTIONAL_FEATURES;
    match Gpu::new_blocking(&cfg) {
        Ok(gpu) => {
            eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
            Some(gpu)
        }
        Err(e) => {
            eprintln!("no GPU, skipping the ground grid bench: {e}");
            None
        }
    }
}

fn on_sphere(polar: f64, az: f64) -> Vec3 {
    Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos())
}

/// A UV sphere with about `2 * n * n` triangles.
fn sphere(n: u32) -> MeshData {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    for i in 0..=n {
        let polar = std::f64::consts::PI * f64::from(i) / f64::from(n);
        for j in 0..=n {
            let az = std::f64::consts::TAU * f64::from(j) / f64::from(n);
            let d = on_sphere(polar, az);
            positions.push((d * RADIUS).as_vec3().to_array());
            normals.push(d.as_vec3().to_array());
        }
    }
    let mut indices = Vec::new();
    let row = n + 1;
    for i in 0..n {
        for j in 0..n {
            let (a, b, c, d) = (
                i * row + j,
                i * row + j + 1,
                (i + 1) * row + j,
                (i + 1) * row + j + 1,
            );
            indices.extend_from_slice(&[a, c, b, b, c, d]);
        }
    }
    MeshData {
        origin: Point3::ZERO,
        positions,
        normals,
        indices,
        closed: true,
    }
}

/// Parallels of the sphere.
fn edges() -> EdgeData {
    let mut data = EdgeData::default();
    for i in 1..=EDGES {
        let polar = std::f64::consts::PI * i as f64 / (EDGES + 1) as f64;
        let first = data.points.len() as u32;
        for j in 0..=SEGMENTS {
            let az = std::f64::consts::TAU * j as f64 / SEGMENTS as f64;
            data.points
                .push((on_sphere(polar, az) * RADIUS).as_vec3().to_array());
        }
        data.polylines.push(Polyline {
            first,
            len: SEGMENTS as u32 + 1,
            id: i as u32,
            closed: false,
        });
    }
    data
}

fn orbit(i: usize, n: usize) -> Camera {
    let a = std::f64::consts::TAU * i as f64 / n as f64;
    Camera {
        eye: Point3::new(300.0 * a.cos(), 300.0 * a.sin(), 180.0),
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: Projection::Perspective { fov_y: 0.7 },
    }
}

#[derive(Default)]
struct Run {
    gpu_ms: Vec<f64>,
    passes: HashMap<&'static str, Vec<f64>>,
    cpu_ms: Vec<f64>,
    wall_ms: Vec<f64>,
}

fn run(r: &mut Renderer, view: ViewId, gpu: &Gpu, frames: usize, grid: bool) -> Run {
    let (device, queue) = (gpu.device(), gpu.queue());
    let mut out = Run::default();
    let mut in_flight: Option<wgpu::SubmissionIndex> = None;
    let harvest = |r: &mut Renderer, out: &mut Run| {
        for t in r.drain_gpu_timings(view) {
            out.gpu_ms.push(f64::from(t.total_ms));
            for (name, ms) in t.passes {
                out.passes.entry(name).or_default().push(f64::from(ms));
            }
        }
    };
    r.view_mut(view).unwrap().style.ground_grid = grid;
    // Drop the timings of earlier frames.
    device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    let _ = r.drain_gpu_timings(view);
    let mut last = Instant::now();
    for i in 0..frames {
        r.view_mut(view).unwrap().camera = orbit(i, frames);
        let start = Instant::now();
        let mut encoder = device.create_command_encoder(&Default::default());
        black_box(r.encode(view, &mut encoder).unwrap());
        out.cpu_ms.push(start.elapsed().as_secs_f64() * 1e3);
        let index = queue.submit([encoder.finish()]);
        if let Some(prev) = in_flight.replace(index) {
            device
                .poll(wgpu::PollType::Wait {
                    submission_index: Some(prev),
                    timeout: Some(Duration::from_secs(10)),
                })
                .unwrap();
        }
        harvest(r, &mut out);
        let now = Instant::now();
        out.wall_ms.push((now - last).as_secs_f64() * 1e3);
        last = now;
    }
    device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    harvest(r, &mut out);
    out
}

fn percentile(values: &[f64], p: f64) -> f64 {
    if values.is_empty() {
        return f64::NAN;
    }
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p).round() as usize]
}

fn grid_budget(_c: &mut Criterion) {
    let Some(gpu) = gpu() else {
        return;
    };
    let (size, frames, n) = if test_mode() {
        ([64, 64], 5, 16)
    } else {
        (SIZE, FRAMES, 1582)
    };
    let mut r = Renderer::new(
        Arc::clone(&gpu),
        &RendererConfig {
            msaa_samples: 4,
            ..Default::default()
        },
    )
    .unwrap();
    let ctx = JobCtx::detached();
    let mesh = upload_mesh(&gpu, &sphere(n), &ctx).unwrap();
    let tris = mesh.triangle_count();
    let edge_set = upload_edges(&gpu, &edges(), &ctx).unwrap();
    let segments = edge_set.segment_count();
    let key = r.scene_mut().insert_mesh(mesh);
    let edge_key = r.scene_mut().insert_edges(edge_set);
    let mut instance = Instance::new(key, Transform::IDENTITY);
    instance.edges = Some(edge_key);
    r.scene_mut().add_instance(instance);
    let view = r.create_view(size);
    r.view_mut(view).unwrap().style = ViewStyle {
        visual: VisualStyle::ShadedVisibleEdges,
        ground_grid: true,
        ..Default::default()
    };
    // Build the variants before measuring.
    assert!(r.prepare_view(view));
    r.capture(view).unwrap().wait().unwrap();
    assert!(r.prepare_view(view));

    let base = run(&mut r, view, &gpu, frames, false);
    let with = run(&mut r, view, &gpu, frames, true);
    let pass = with.passes.get("ground grid").cloned().unwrap_or_default();
    eprintln!(
        "ground grid bench: {}x{}, 4x MSAA, {tris} tris, {segments} edge segments, {frames} frames",
        size[0], size[1]
    );
    eprintln!(
        "  ground grid pass GPU: p50 {:.3} ms, p99 {:.3} ms, max {:.3} ms ({} frames timed)",
        percentile(&pass, 0.5),
        percentile(&pass, 0.99),
        percentile(&pass, 1.0),
        pass.len()
    );
    for (name, a, b) in [
        ("frame GPU", &base.gpu_ms, &with.gpu_ms),
        ("frame wall", &base.wall_ms, &with.wall_ms),
        ("CPU encode", &base.cpu_ms, &with.cpu_ms),
    ] {
        eprintln!(
            "  {name} without / with the grid: p50 {:.3} / {:.3} ms, p99 {:.3} / {:.3} ms",
            percentile(a, 0.5),
            percentile(b, 0.5),
            percentile(a, 0.99),
            percentile(b, 0.99),
        );
    }
    if strict() && !test_mode() {
        assert!(!pass.is_empty(), "no grid timings (TIMESTAMP_QUERY?)");
        let (grid, frame, wall) = (
            percentile(&pass, 0.99),
            percentile(&with.gpu_ms, 0.99),
            percentile(&with.wall_ms, 0.99),
        );
        assert!(grid <= 1.0, "ground grid GPU p99 {grid:.3} ms > 1 ms");
        assert!(frame <= 12.0, "frame GPU p99 {frame:.3} ms > 12 ms");
        assert!(wall <= 16.6, "frame wall p99 {wall:.3} ms > 16.6 ms");
    }
}

criterion_group!(benches, grid_budget);
criterion_main!(benches);
