//! RND-09 thumbnail bench (spec S10 RND-09 Done-when 4: a 256² thumbnail of a 1 M-triangle
//! scene takes < 100 ms on the owner GPU). Headless: no window, no egui.
//!
//! A UV sphere of about 1 M triangles is in the scene; each iteration calls
//! [`Renderer::thumbnail`] at 256x256 (temporary view, Home view fitted to the model, 4x MSAA,
//! default style, GPU render, read-back and PNG encode), the whole blocking call a document save
//! job makes. Reported: p50 / p99 / max of the whole call over 100 thumbnails after a warm-up,
//! the first (cold) call, which also builds the pipeline variants of the thumbnail style,
//! and the split into `begin_thumbnail` (CPU: view creation, encode, submit), the wait for the
//! read-back and the PNG encode.
//!
//! Budget: p99 < 100 ms, asserted only with `AMG_STRICT_TIMING=1`; the numbers are printed
//! always. `cargo bench -p amg-render --bench thumbnail -- --test` (CI on WARP) runs a tiny
//! version.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "bench code")]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::{
    Instance, MeshData, Renderer, RendererConfig, RgbaImage, ThumbnailOptions, upload_mesh,
};
use criterion::{Criterion, criterion_group, criterion_main};

const SIZE: [u32; 2] = [256, 256];
const RUNS: usize = 100;
const BUDGET_MS: f64 = 100.0;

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
            eprintln!("no GPU, skipping the thumbnail bench: {e}");
            None
        }
    }
}

/// A UV sphere of radius 100 mm with `2 * n * n` triangles, smooth normals.
fn sphere(n: u32) -> MeshData {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    for i in 0..=n {
        let polar = std::f64::consts::PI * f64::from(i) / f64::from(n);
        for j in 0..=n {
            let az = std::f64::consts::TAU * f64::from(j) / f64::from(n);
            let d = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
            positions.push((d * 100.0).as_vec3().to_array());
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
        origin: Point3::new(40.0, 25.0, 10.0),
        positions,
        normals,
        indices,
        closed: true,
    }
}

fn percentile(v: &[f64], p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((s.len() - 1) as f64 * p).round() as usize]
}

fn thumbnail_budget(_c: &mut Criterion) {
    let Some(gpu) = gpu() else { return };
    let (n, runs) = if test_mode() { (40, 3) } else { (708, RUNS) };
    let mut r = Renderer::new(Arc::clone(&gpu), &RendererConfig::default()).unwrap();
    let mesh = upload_mesh(&gpu, &sphere(n), &JobCtx::detached()).unwrap();
    let tris = mesh.triangle_count();
    let key = r.scene_mut().insert_mesh(mesh);
    r.scene_mut()
        .add_instance(Instance::new(key, Transform::IDENTITY));

    // Warm-up: builds the pipeline variants of the thumbnail style.
    let t0 = Instant::now();
    let png = r.thumbnail(SIZE).unwrap();
    let cold_ms = t0.elapsed().as_secs_f64() * 1e3;
    let img = RgbaImage::from_png(&png).unwrap();
    assert_eq!(img.size, SIZE);
    let centre = img.pixel(SIZE[0] / 2, SIZE[1] / 2);
    let corner = img.pixel(0, 0);
    assert_ne!(
        centre, corner,
        "the sphere is in the middle of the thumbnail"
    );

    let opts = ThumbnailOptions::new(SIZE);
    let (mut total, mut begin, mut wait, mut encode) = (vec![], vec![], vec![], vec![]);
    for _ in 0..runs {
        let t0 = Instant::now();
        black_box(r.thumbnail(SIZE).unwrap());
        total.push(t0.elapsed().as_secs_f64() * 1e3);

        // The same work in its three steps.
        let t0 = Instant::now();
        let pending = r.begin_thumbnail(&opts).unwrap();
        let t1 = Instant::now();
        let img = pending.wait_image().unwrap();
        let t2 = Instant::now();
        black_box(img.to_png());
        let t3 = Instant::now();
        begin.push((t1 - t0).as_secs_f64() * 1e3);
        wait.push((t2 - t1).as_secs_f64() * 1e3);
        encode.push((t3 - t2).as_secs_f64() * 1e3);
    }
    let stats = |v: &[f64]| {
        format!(
            "p50 {:.2} ms, p99 {:.2} ms, max {:.2} ms",
            percentile(v, 0.5),
            percentile(v, 0.99),
            percentile(v, 1.0)
        )
    };
    eprintln!(
        "thumbnail bench: {}x{}, {} MSAA, {tris} tris, {runs} runs",
        SIZE[0],
        SIZE[1],
        r.msaa_samples()
    );
    eprintln!("  first call (pipeline variants built): {cold_ms:.2} ms");
    eprintln!("  Renderer::thumbnail (whole call): {}", stats(&total));
    eprintln!("  begin_thumbnail (CPU encode + submit): {}", stats(&begin));
    eprintln!("  wait (GPU + read-back): {}", stats(&wait));
    eprintln!("  PNG encode: {}", stats(&encode));
    eprintln!("  PNG size: {} bytes", png.len());
    if strict() && !test_mode() {
        let p99 = percentile(&total, 0.99);
        assert!(
            p99 < BUDGET_MS,
            "thumbnail p99 {p99:.2} ms >= {BUDGET_MS} ms"
        );
    }
}

criterion_group!(benches, thumbnail_budget);
criterion_main!(benches);
