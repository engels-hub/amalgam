//! RND-02 / RND-12 viewport bench (spec S10: RND-02 Done-when 1 and 2, RND-12 Done-when 5;
//! vision row "viewport, 5 M-triangle mesh, orbit >= 60 fps"). Headless: no window, no egui.
//!
//! A displaced icosphere orbits for 600 frames at 2560x1440, 4x MSAA, Studio lighting, with at
//! most two frames in flight (like a swapchain). Reported per configuration:
//! - **wall**: time between the starts of consecutive frames (encode + submit + waiting for the
//!   frame before last), so it includes CPU work and GPU back-pressure;
//! - **GPU**: timestamp span of the frame's passes (`Renderer::drain_gpu_timings`; needs
//!   `TIMESTAMP_QUERY`).
//!
//! Budgets: 5 M tris GPU p99 <= 9 ms and wall p99 <= 16.6 ms; 1 M tris GPU p50 <= 3 ms. Each is
//! measured with and without the depth pre-pass (RND-02 Done-when 2), in `Shaded` (no edges).
//!
//! RND-12 adds 100 k edge segments lying on the sphere (50 latitude rings and 50 meridians,
//! 1000 segments each) and measures `Shaded`, `ShadedVisibleEdges` (the vision budget: GPU p99
//! <= 12 ms, wall p99 <= 16.6 ms), `ShadedHiddenEdges` and `ShadedVisibleEdges` with
//! silhouettes.
//!
//! RND-06 measures section planes on the 5 M sphere in `Shaded`: one plane through the centre
//! (half the sphere cut away, a hatched cap the size of the sphere's cross-section) and a
//! corner cut by three planes, against the same orbit without planes. Budget: caps cost
//! <= 1 ms GPU (p99 difference), asserted for the one-plane case; the corner cut is reported.
//! `AMG_BENCH_SECTIONS_ONLY=1` runs only these cases.
//!
//! RND-08 measures field and analysis shading on the 5 M sphere in `Shaded` against the material
//! baseline: a Rainbow scalar field with isolines, the same banded, an animated deformation,
//! zebra and the overhang mode. Budget: the RND-02 one (GPU p99 <= 9 ms, wall p99 <= 16.6 ms),
//! asserted for the field case. `AMG_BENCH_FIELDS_ONLY=1` runs only these cases.
//!
//! RND-04 measures picking on the 5 M sphere with its 100 k edge segments in
//! `ShadedVisibleEdges`: a point pick at the view centre on every orbit frame (budget: the pick
//! passes cost GPU p99 <= 2 ms, from `Renderer::drain_pick_timings`), a full-view crossing
//! rectangle on every frame, and the vertex-pulling backend (both reported only). Every pick
//! must be answered within two `encode` calls. `AMG_BENCH_PICKS_ONLY=1` runs only these cases.
//!
//! RND-05 measures weighted blended transparency on the 1 M sphere in `Shaded` against the same
//! orbit drawn opaque: the sphere at opacity 0.5, in the x-ray style, and at opacity 0.5 with
//! 100 k edge segments (`ShadedVisibleEdges`; the translucent depth pass and late edges) against
//! its own opaque baseline. Budget: the transparency pass costs <= 2 ms GPU (p99 difference),
//! asserted for the opacity case; with nothing translucent the pass is skipped (0 ms; the opaque
//! cases have no `transparency` span). `AMG_BENCH_TRANSPARENCY_ONLY=1` runs only these cases.
//!
//! The budgets are asserted only with `AMG_STRICT_TIMING=1`; the numbers are printed always.
//!
//! `cargo bench -p amg-render --bench viewport -- --test` (CI on WARP) runs a tiny version.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "bench code")]

use std::collections::HashMap;
use std::hint::black_box;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Plane, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::{
    Analysis, Animation, Camera, ColorMap, Deformation, EdgeData, FieldBinding, Instance,
    InstanceKey, Lighting, MeshData, PickBackend, PickFilter, PickId, PickRequest, PickTicket,
    Polyline, Projection, RectMode, Renderer, RendererConfig, SectionPlane, Shading, ViewId,
    ViewStyle, VisualStyle, upload_edges, upload_mesh, upload_scalar_field, upload_vector_field,
    wgpu,
};
use criterion::{Criterion, criterion_group, criterion_main};

const FRAMES: usize = 600;
const SIZE: [u32; 2] = [2560, 1440];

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
            eprintln!("no GPU, skipping the viewport benches: {e}");
            None
        }
    }
}

/// Radius of the displaced sphere in direction `d` (unit), mm.
fn displacement(d: Vec3) -> f64 {
    100.0
        * (1.0
            + 0.05 * (11.0 * d.x).sin() * (9.0 * d.y).sin()
            + 0.03 * (23.0 * d.z + 7.0 * d.x).sin()
            + 0.015 * (47.0 * d.y + 31.0 * d.z).sin())
}

/// `rings` latitude circles and `meridians` pole-to-pole curves on the displaced sphere, each
/// of `per` segments: `(rings + meridians) * per` segments.
fn sphere_edges(rings: usize, meridians: usize, per: usize) -> EdgeData {
    let mut points: Vec<[f32; 3]> = Vec::new();
    let mut polylines = Vec::new();
    let on_surface = |d: Vec3| (d * displacement(d)).as_vec3().to_array();
    for r in 0..rings {
        let polar = std::f64::consts::PI * (r as f64 + 1.0) / (rings as f64 + 1.0);
        let first = points.len() as u32;
        for k in 0..per {
            let az = std::f64::consts::TAU * k as f64 / per as f64;
            let d = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
            points.push(on_surface(d));
        }
        polylines.push(Polyline {
            first,
            len: per as u32,
            id: polylines.len() as u32,
            closed: true,
        });
    }
    for m in 0..meridians {
        let az = std::f64::consts::TAU * m as f64 / meridians as f64;
        let first = points.len() as u32;
        for k in 0..=per {
            let polar = std::f64::consts::PI * k as f64 / per as f64;
            let d = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
            points.push(on_surface(d));
        }
        polylines.push(Polyline {
            first,
            len: per as u32 + 1,
            id: polylines.len() as u32,
            closed: false,
        });
    }
    EdgeData {
        origin: Point3::ZERO,
        points,
        polylines,
    }
}

/// An icosahedron subdivided at frequency `f = ceil(sqrt(min_tris / 20))` (`20 f^2`
/// triangles), displaced radially by a few sine waves, radius about 100 mm, with area-weighted
/// vertex normals. The same generator as the `spin` example.
fn displaced_icosphere(min_tris: usize) -> MeshData {
    const T: f64 = 1.618_033_988_749_895;
    const CORNERS: [[f64; 3]; 12] = [
        [-1.0, T, 0.0],
        [1.0, T, 0.0],
        [-1.0, -T, 0.0],
        [1.0, -T, 0.0],
        [0.0, -1.0, T],
        [0.0, 1.0, T],
        [0.0, -1.0, -T],
        [0.0, 1.0, -T],
        [T, 0.0, -1.0],
        [T, 0.0, 1.0],
        [-T, 0.0, -1.0],
        [-T, 0.0, 1.0],
    ];
    const FACES: [[u32; 3]; 20] = [
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    let f = ((min_tris as f64 / 20.0).sqrt().ceil() as u32).max(1);
    let fu = f as usize;
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(10 * fu * fu + 2);
    let mut indices: Vec<u32> = Vec::with_capacity(20 * fu * fu * 3);
    let mut shared: HashMap<(u32, u32, u32), u32> = HashMap::new();
    let corner = |i: u32| Vec3::from_array(CORNERS[i as usize]);
    let edge_key = |a: u32, wa: u32, b: u32, wb: u32| if a < b { (a, b, wa) } else { (b, a, wb) };
    let mut row: Vec<Vec<u32>> = Vec::with_capacity(fu + 1);
    for [a, b, c] in FACES {
        row.clear();
        for i in 0..=f {
            let mut ids = Vec::with_capacity(i as usize + 1);
            for j in 0..=i {
                let (wa, wb, wc) = (f - i, i - j, j);
                let key = match (wa > 0, wb > 0, wc > 0) {
                    (true, false, false) => Some((a, a, f)),
                    (false, true, false) => Some((b, b, f)),
                    (false, false, true) => Some((c, c, f)),
                    (true, true, false) => Some(edge_key(a, wa, b, wb)),
                    (false, true, true) => Some(edge_key(b, wb, c, wc)),
                    (true, false, true) => Some(edge_key(a, wa, c, wc)),
                    _ => None,
                };
                let new_point = |positions: &mut Vec<[f32; 3]>| {
                    let dir = (corner(a) * f64::from(wa)
                        + corner(b) * f64::from(wb)
                        + corner(c) * f64::from(wc))
                    .normalize();
                    positions.push((dir * displacement(dir)).as_vec3().to_array());
                    (positions.len() - 1) as u32
                };
                ids.push(match key {
                    Some(key) => *shared
                        .entry(key)
                        .or_insert_with(|| new_point(&mut positions)),
                    None => new_point(&mut positions),
                });
            }
            row.push(ids);
        }
        for i in 0..fu {
            for j in 0..=i {
                indices.extend([row[i][j], row[i + 1][j], row[i + 1][j + 1]]);
                if j < i {
                    indices.extend([row[i][j], row[i + 1][j + 1], row[i][j + 1]]);
                }
            }
        }
    }
    let mut sum = vec![Vec3::ZERO; positions.len()];
    let p = |i: u32| Vec3::from_array(positions[i as usize].map(f64::from));
    for t in indices.chunks_exact(3) {
        let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
        for &v in t {
            sum[v as usize] += n;
        }
    }
    let normals = sum
        .iter()
        .map(|n| n.normalize_or_zero().as_vec3().to_array())
        .collect();
    MeshData {
        origin: Point3::ZERO,
        positions,
        normals,
        indices,
        closed: true,
    }
}

struct Fixture {
    renderer: Renderer,
    view: ViewId,
    inst: InstanceKey,
    triangles: u64,
    /// Advance the animation time every frame (RND-08 deformation).
    animate: bool,
}

/// What a fixture draws besides the mesh.
#[derive(Clone, Copy)]
struct Look {
    visual: VisualStyle,
    silhouettes: bool,
}

const SHADED: Look = Look {
    visual: VisualStyle::Shaded,
    silhouettes: false,
};

fn fixture(
    gpu: &Arc<Gpu>,
    mesh: &MeshData,
    edges: Option<&EdgeData>,
    size: [u32; 2],
    prepass: bool,
    look: Look,
) -> Fixture {
    fixture_with(gpu, mesh, edges, size, prepass, look, PickBackend::Auto)
}

fn fixture_with(
    gpu: &Arc<Gpu>,
    mesh: &MeshData,
    edges: Option<&EdgeData>,
    size: [u32; 2],
    prepass: bool,
    look: Look,
    pick_backend: PickBackend,
) -> Fixture {
    let mut renderer = Renderer::new(
        Arc::clone(gpu),
        &RendererConfig {
            msaa_samples: 4,
            depth_prepass: prepass,
            jobs: None,
            polygon_mode_line: true,
            pick_backend,
            ..Default::default()
        },
    )
    .unwrap();
    let gpu_mesh = upload_mesh(gpu, mesh, &JobCtx::detached()).unwrap();
    let triangles = u64::from(gpu_mesh.triangle_count());
    let key = renderer.scene_mut().insert_mesh(gpu_mesh);
    let mut inst = Instance::new(key, Transform::IDENTITY);
    // A non-zero pick id, so rectangle picks have an owner to flag.
    inst.pick = PickId(1);
    if let Some(e) = edges {
        let gpu_edges = upload_edges(gpu, e, &JobCtx::detached()).unwrap();
        inst.edges = Some(renderer.scene_mut().insert_edges(gpu_edges));
    }
    let inst = renderer.scene_mut().add_instance(inst);
    let view = renderer.create_view(size);
    renderer.view_mut(view).unwrap().style = ViewStyle {
        lighting: Lighting::Studio,
        visual: look.visual,
        silhouettes: look.silhouettes,
        ..ViewStyle::default()
    };
    assert!(renderer.prepare_view(view));
    Fixture {
        renderer,
        view,
        inst,
        triangles,
        animate: false,
    }
}

/// Camera of frame `i` of an `n`-frame orbit (one turn, slightly above the equator).
fn orbit(i: usize, n: usize) -> Camera {
    let a = std::f64::consts::TAU * i as f64 / n as f64;
    Camera {
        eye: Point3::new(330.0 * a.cos(), 330.0 * a.sin(), 110.0),
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: Projection::Perspective { fov_y: 0.7 },
    }
}

struct Run {
    wall_ms: Vec<f64>,
    gpu_ms: Vec<f64>,
    passes: HashMap<&'static str, Vec<f64>>,
    edge_segments: u64,
}

/// Renders `frames` orbit frames with at most two in flight.
fn run(f: &mut Fixture, gpu: &Gpu, frames: usize) -> Run {
    let device = gpu.device();
    let queue = gpu.queue();
    let mut out = Run {
        wall_ms: Vec::with_capacity(frames),
        gpu_ms: Vec::with_capacity(frames),
        passes: HashMap::new(),
        edge_segments: 0,
    };
    let mut in_flight: Option<wgpu::SubmissionIndex> = None;
    let mut last = Instant::now();
    for i in 0..=frames {
        let now = Instant::now();
        if i > 0 {
            out.wall_ms.push((now - last).as_secs_f64() * 1e3);
        }
        last = now;
        if i == frames {
            break;
        }
        f.renderer.view_mut(f.view).unwrap().camera = orbit(i, frames);
        if f.animate {
            f.renderer.set_animation_time(i as f32 / 60.0);
        }
        let mut encoder = device.create_command_encoder(&Default::default());
        let stats = black_box(f.renderer.encode(f.view, &mut encoder).unwrap());
        out.edge_segments = out.edge_segments.max(stats.edge_segments);
        let index = queue.submit([encoder.finish()]);
        if let Some(prev) = in_flight.replace(index) {
            device
                .poll(wgpu::PollType::Wait {
                    submission_index: Some(prev),
                    timeout: Some(Duration::from_secs(10)),
                })
                .unwrap();
        }
        for t in f.renderer.drain_gpu_timings(f.view) {
            out.gpu_ms.push(f64::from(t.total_ms));
            for (name, ms) in t.passes {
                out.passes.entry(name).or_default().push(f64::from(ms));
            }
        }
    }
    device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    for t in f.renderer.drain_gpu_timings(f.view) {
        out.gpu_ms.push(f64::from(t.total_ms));
        for (name, ms) in t.passes {
            out.passes.entry(name).or_default().push(f64::from(ms));
        }
    }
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

/// Done-when 1 and 2: the orbit budgets with and without the depth pre-pass.
fn orbit_budgets(c: &mut Criterion) {
    let Some(gpu) = gpu() else {
        return;
    };
    // `AMG_BENCH_PICKS_ONLY=1`: only the RND-04 pick cases.
    if std::env::var("AMG_BENCH_PICKS_ONLY").is_ok_and(|v| v == "1") {
        let (size, frames) = if test_mode() {
            ([64, 64], 5)
        } else {
            (SIZE, FRAMES)
        };
        pick_budgets(&gpu, size, frames);
        return;
    }
    // `AMG_BENCH_SECTIONS_ONLY=1`: only the RND-06 section cases.
    if std::env::var("AMG_BENCH_SECTIONS_ONLY").is_ok_and(|v| v == "1") {
        let (size, frames) = if test_mode() {
            ([64, 64], 5)
        } else {
            (SIZE, FRAMES)
        };
        section_budgets(&gpu, size, frames);
        return;
    }
    // `AMG_BENCH_TRANSPARENCY_ONLY=1`: only the RND-05 transparency cases.
    if std::env::var("AMG_BENCH_TRANSPARENCY_ONLY").is_ok_and(|v| v == "1") {
        let (size, frames) = if test_mode() {
            ([64, 64], 5)
        } else {
            (SIZE, FRAMES)
        };
        transparency_budgets(&gpu, size, frames);
        return;
    }
    // `AMG_BENCH_FIELDS_ONLY=1`: only the RND-08 field and analysis cases.
    if std::env::var("AMG_BENCH_FIELDS_ONLY").is_ok_and(|v| v == "1") {
        let (size, frames) = if test_mode() {
            ([64, 64], 5)
        } else {
            (SIZE, FRAMES)
        };
        field_budgets(&gpu, size, frames);
        return;
    }
    let (size, frames, sizes) = if test_mode() {
        ([64, 64], 5, vec![("20k", 20_000usize)])
    } else {
        (SIZE, FRAMES, vec![("1M", 1_000_000), ("5M", 5_000_000)])
    };
    for (name, tris) in sizes {
        let start = Instant::now();
        let mesh = displaced_icosphere(tris);
        eprintln!(
            "mesh {name}: {} triangles, generated in {:.1} s",
            mesh.indices.len() / 3,
            start.elapsed().as_secs_f64()
        );
        let mut p99s = Vec::new();
        for prepass in [false, true] {
            let mut f = fixture(&gpu, &mesh, None, size, prepass, SHADED);
            run(&mut f, &gpu, frames.min(60)); // warm-up
            let r = run(&mut f, &gpu, frames);
            let (w50, w99) = (percentile(&r.wall_ms, 0.5), percentile(&r.wall_ms, 0.99));
            let (g50, g99) = (percentile(&r.gpu_ms, 0.5), percentile(&r.gpu_ms, 0.99));
            let mut passes: Vec<_> = r
                .passes
                .iter()
                .map(|(k, v)| format!("{k} p50 {:.3}", percentile(v, 0.5)))
                .collect();
            passes.sort();
            eprintln!(
                "viewport {name} ({} tris) {}x{} 4x MSAA Studio prepass={prepass}: {} frames, wall p50 {w50:.3} ms p99 {w99:.3} ms; GPU p50 {g50:.3} ms p99 {g99:.3} ms ({} timed; {})",
                f.triangles,
                size[0],
                size[1],
                r.wall_ms.len(),
                r.gpu_ms.len(),
                passes.join(", ")
            );
            p99s.push((prepass, g50, g99, w99));
            if strict() && !prepass && !test_mode() {
                if name == "5M" {
                    assert!(g99 <= 9.0, "5M GPU p99 {g99:.3} ms > 9 ms");
                    assert!(w99 <= 16.6, "5M wall p99 {w99:.3} ms > 16.6 ms");
                } else {
                    assert!(g50 <= 3.0, "1M GPU p50 {g50:.3} ms > 3 ms");
                }
            }
        }
        if let [(_, off50, off99, _), (_, on50, on99, _)] = p99s[..] {
            let faster = if on50 < off50 {
                "pre-pass"
            } else {
                "no pre-pass"
            };
            eprintln!(
                "depth pre-pass {name}: GPU p50 {off50:.3} -> {on50:.3} ms, p99 {off99:.3} -> {on99:.3} ms; faster: {faster}"
            );
        }
    }

    edge_budgets(&gpu, size, frames);
    section_budgets(&gpu, size, frames);
    field_budgets(&gpu, size, frames);
    pick_budgets(&gpu, size, frames);
    transparency_budgets(&gpu, size, frames);

    // Criterion: wall time of one synchronous frame (encode, submit, wait).
    let tris = if test_mode() { 20_000 } else { 5_000_000 };
    let mut f = fixture(&gpu, &displaced_icosphere(tris), None, size, false, SHADED);
    let mut g = c.benchmark_group("viewport");
    g.sample_size(20);
    g.bench_function("frame_5m_studio_1440p_msaa4", |b| {
        let mut i = 0;
        b.iter_custom(|iters| {
            let start = Instant::now();
            for _ in 0..iters {
                f.renderer.view_mut(f.view).unwrap().camera = orbit(i, FRAMES);
                i += 1;
                let mut encoder = gpu.device().create_command_encoder(&Default::default());
                black_box(f.renderer.encode(f.view, &mut encoder).unwrap());
                gpu.queue().submit([encoder.finish()]);
                gpu.device()
                    .poll(wgpu::PollType::wait_indefinitely())
                    .unwrap();
            }
            start.elapsed()
        });
    });
    g.finish();
}

/// RND-12 Done-when 5: 5 M tris + 100 k edge segments in `ShadedVisibleEdges`.
fn edge_budgets(gpu: &Arc<Gpu>, size: [u32; 2], frames: usize) {
    let (tris, edges) = if test_mode() {
        (20_000, sphere_edges(10, 10, 100))
    } else {
        (5_000_000, sphere_edges(50, 50, 1000))
    };
    let mesh = displaced_icosphere(tris);
    let looks = [
        ("Shaded", SHADED),
        (
            "ShadedVisibleEdges",
            Look {
                visual: VisualStyle::ShadedVisibleEdges,
                silhouettes: false,
            },
        ),
        (
            "ShadedHiddenEdges",
            Look {
                visual: VisualStyle::ShadedHiddenEdges,
                silhouettes: false,
            },
        ),
        (
            "ShadedVisibleEdges+silhouettes",
            Look {
                visual: VisualStyle::ShadedVisibleEdges,
                silhouettes: true,
            },
        ),
    ];
    let mut baseline = None;
    for (name, look) in looks {
        let mut f = fixture(gpu, &mesh, Some(&edges), size, false, look);
        run(&mut f, gpu, frames.min(60)); // warm-up
        let r = run(&mut f, gpu, frames);
        let (w50, w99) = (percentile(&r.wall_ms, 0.5), percentile(&r.wall_ms, 0.99));
        let (g50, g99) = (percentile(&r.gpu_ms, 0.5), percentile(&r.gpu_ms, 0.99));
        let mut passes: Vec<_> = r
            .passes
            .iter()
            .map(|(k, v)| format!("{k} p50 {:.3}", percentile(v, 0.5)))
            .collect();
        passes.sort();
        let extra = baseline.map_or(String::new(), |(b50, b99): (f64, f64)| {
            format!(
                "; vs Shaded GPU p50 {:+.3} ms p99 {:+.3} ms",
                g50 - b50,
                g99 - b99
            )
        });
        eprintln!(
            "viewport edges {name} ({} tris, {} edge segments) {}x{} 4x MSAA Studio: {} frames, wall p50 {w50:.3} ms p99 {w99:.3} ms; GPU p50 {g50:.3} ms p99 {g99:.3} ms ({} timed; {}){extra}",
            f.triangles,
            r.edge_segments,
            size[0],
            size[1],
            r.wall_ms.len(),
            r.gpu_ms.len(),
            passes.join(", ")
        );
        if name == "Shaded" {
            baseline = Some((g50, g99));
        } else if !test_mode() {
            assert_eq!(r.edge_segments, 100_000, "every edge segment is planned");
        }
        if strict() && !test_mode() && name == "ShadedVisibleEdges" {
            assert!(g99 <= 12.0, "5M + edges GPU p99 {g99:.3} ms > 12 ms");
            assert!(w99 <= 16.6, "5M + edges wall p99 {w99:.3} ms > 16.6 ms");
        }
    }
}

/// RND-06 Done-when 6: section caps cost <= 1 ms GPU at 5 M tris.
fn section_budgets(gpu: &Arc<Gpu>, size: [u32; 2], frames: usize) {
    let tris = if test_mode() { 20_000 } else { 5_000_000 };
    let mesh = displaced_icosphere(tris);
    let plane =
        |origin: Point3, normal: Dir3| SectionPlane::new(Plane::from_normal(origin, normal));
    let cases: [(&str, Vec<SectionPlane>); 3] = [
        ("no planes", Vec::new()),
        ("1 plane", vec![plane(Point3::ZERO, Dir3::Z)]),
        (
            "3 planes (corner)",
            vec![
                plane(Point3::ZERO, Dir3::X),
                plane(Point3::ZERO, Dir3::Y),
                plane(Point3::ZERO, Dir3::Z),
            ],
        ),
    ];
    let mut baseline = None;
    for (name, planes) in cases {
        let mut f = fixture(gpu, &mesh, None, size, false, SHADED);
        for p in &planes {
            f.renderer.scene_mut().add_section(*p);
        }
        assert!(f.renderer.prepare_view(f.view));
        run(&mut f, gpu, frames.min(60)); // warm-up
        let r = run(&mut f, gpu, frames);
        let (w50, w99) = (percentile(&r.wall_ms, 0.5), percentile(&r.wall_ms, 0.99));
        let (g50, g99) = (percentile(&r.gpu_ms, 0.5), percentile(&r.gpu_ms, 0.99));
        let mut passes: Vec<_> = r
            .passes
            .iter()
            .map(|(k, v)| format!("{k} p50 {:.3}", percentile(v, 0.5)))
            .collect();
        passes.sort();
        let extra = baseline.map_or(String::new(), |(b50, b99): (f64, f64)| {
            format!(
                "; overhead GPU p50 {:+.3} ms p99 {:+.3} ms",
                g50 - b50,
                g99 - b99
            )
        });
        eprintln!(
            "viewport sections {name} ({} tris) {}x{} 4x MSAA Studio Shaded: {} frames, wall p50 {w50:.3} ms p99 {w99:.3} ms; GPU p50 {g50:.3} ms p99 {g99:.3} ms ({} timed; {}){extra}",
            f.triangles,
            size[0],
            size[1],
            r.wall_ms.len(),
            r.gpu_ms.len(),
            passes.join(", ")
        );
        match baseline {
            None => baseline = Some((g50, g99)),
            // The budget is asserted for one plane; the corner cut (three planes, the occluder
            // pass included) is reported only (S10 Refinement log, RND-06).
            Some((_, b99)) => {
                if strict() && !test_mode() && name == "1 plane" {
                    assert!(
                        g99 - b99 <= 1.0,
                        "sections {name}: GPU p99 overhead {:.3} ms > 1 ms",
                        g99 - b99
                    );
                }
            }
        }
    }
}

/// RND-05 Done-when 4: the transparency pass on 1 M translucent triangles costs <= 2 ms GPU, and
/// nothing when no instance is translucent.
fn transparency_budgets(gpu: &Arc<Gpu>, size: [u32; 2], frames: usize) {
    let tris = if test_mode() { 20_000 } else { 1_000_000 };
    let mesh = displaced_icosphere(tris);
    let edges = if test_mode() {
        sphere_edges(4, 4, 50)
    } else {
        sphere_edges(50, 50, 1000)
    };
    let edged = Look {
        visual: VisualStyle::ShadedVisibleEdges,
        silhouettes: false,
    };
    // (name, edges, look, opacity, x-ray); each opaque case is the baseline of those after it.
    let cases: [(&str, bool, Look, f32, bool); 5] = [
        ("opaque", false, SHADED, 1.0, false),
        ("opacity 0.5", false, SHADED, 0.5, false),
        ("x-ray", false, SHADED, 1.0, true),
        ("opaque + edges", true, edged, 1.0, false),
        ("opacity 0.5 + edges", true, edged, 0.5, false),
    ];
    let mut baseline = None;
    for (name, with_edges, look, opacity, xray) in cases {
        let mut f = fixture(gpu, &mesh, with_edges.then_some(&edges), size, false, look);
        f.renderer
            .scene_mut()
            .instance_mut(f.inst)
            .unwrap()
            .material
            .base_color[3] = opacity;
        f.renderer.view_mut(f.view).unwrap().style.xray = xray;
        assert!(f.renderer.prepare_view(f.view));
        run(&mut f, gpu, frames.min(60)); // warm-up
        let r = run(&mut f, gpu, frames);
        let (w50, w99) = (percentile(&r.wall_ms, 0.5), percentile(&r.wall_ms, 0.99));
        let (g50, g99) = (percentile(&r.gpu_ms, 0.5), percentile(&r.gpu_ms, 0.99));
        let mut passes: Vec<_> = r
            .passes
            .iter()
            .map(|(k, v)| format!("{k} p50 {:.3}", percentile(v, 0.5)))
            .collect();
        passes.sort();
        let span = r
            .passes
            .get("transparency")
            .map(|v| (percentile(v, 0.5), percentile(v, 0.99)));
        let translucent = opacity < 1.0 || xray;
        let extra = match (translucent, baseline) {
            (true, Some((b50, b99))) => format!(
                "; overhead GPU p50 {:+.3} ms p99 {:+.3} ms; transparency span p50 {:.3} ms p99 {:.3} ms",
                g50 - b50,
                g99 - b99,
                span.map_or(f64::NAN, |s| s.0),
                span.map_or(f64::NAN, |s| s.1),
            ),
            _ => String::new(),
        };
        eprintln!(
            "viewport transparency {name} ({} tris) {}x{} 4x MSAA Studio {:?}: {} frames, wall p50 {w50:.3} ms p99 {w99:.3} ms; GPU p50 {g50:.3} ms p99 {g99:.3} ms ({} timed; {}){extra}",
            f.triangles,
            size[0],
            size[1],
            look.visual,
            r.wall_ms.len(),
            r.gpu_ms.len(),
            passes.join(", ")
        );
        if translucent {
            assert!(
                r.gpu_ms.is_empty() || span.is_some(),
                "{name}: the transparency pass ran"
            );
            if strict()
                && !test_mode()
                && name == "opacity 0.5"
                && let Some((_, b99)) = baseline
            {
                assert!(
                    g99 - b99 <= 2.0,
                    "transparency {name}: GPU p99 overhead {:.3} ms > 2 ms",
                    g99 - b99
                );
            }
        } else {
            assert!(span.is_none(), "{name}: nothing translucent, no pass");
            baseline = Some((g50, g99));
        }
    }
}

/// RND-08 Done-when 8: field shading on 5 M tris stays inside the RND-02 budget.
fn field_budgets(gpu: &Arc<Gpu>, size: [u32; 2], frames: usize) {
    let tris = if test_mode() { 20_000 } else { 5_000_000 };
    let mesh = displaced_icosphere(tris);
    let scalar: Vec<f32> = mesh.positions.iter().map(|p| p[2]).collect();
    // A breathing displacement along the radius, up to 5 mm.
    let vector: Vec<[f32; 3]> = mesh
        .positions
        .iter()
        .map(|p| {
            let len = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-6);
            [5.0 * p[0] / len, 5.0 * p[1] / len, 5.0 * p[2] / len]
        })
        .collect();
    let (lo, hi) = scalar
        .iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), &v| {
            (a.min(v), b.max(v))
        });
    let rainbow = |fields: (amg_render::FieldKey, amg_render::FieldKey), bands, deform: bool| {
        let mut b = FieldBinding::new(Some(fields.0), (lo, hi));
        b.map = ColorMap::Rainbow;
        b.isolines = Some(10);
        b.bands = bands;
        if deform {
            b.deformation = Some(Deformation {
                field: fields.1,
                scale: 1.0,
                animation: Animation::Sine { period_s: 2.0 },
            });
        }
        Shading::Field(b)
    };
    let cases: [(&str, u8); 6] = [
        ("material", 0),
        ("field (Rainbow, 10 isolines)", 1),
        ("field banded (8 bands, 10 isolines)", 2),
        ("field + animated deformation", 3),
        ("zebra", 4),
        ("overhang", 5),
    ];
    let mut baseline = None;
    for (name, case) in cases {
        let mut f = fixture(gpu, &mesh, None, size, false, SHADED);
        let key = f.renderer.scene().instance(f.inst).unwrap().mesh.unwrap();
        let gpu_mesh = f.renderer.scene().mesh_ref(key).unwrap();
        let ctx = JobCtx::detached();
        let s = upload_scalar_field(gpu, gpu_mesh, &scalar, &ctx).unwrap();
        let v = upload_vector_field(gpu, gpu_mesh, &vector, &ctx).unwrap();
        let fields = (
            f.renderer.scene_mut().insert_field(s),
            f.renderer.scene_mut().insert_field(v),
        );
        let shading = match case {
            0 => Shading::Material,
            1 => rainbow(fields, None, false),
            2 => rainbow(fields, Some(8), false),
            3 => rainbow(fields, None, true),
            4 => Shading::Analysis(Analysis::Zebra {
                stripes: 12,
                vertical: false,
                world_locked: false,
            }),
            _ => Shading::Analysis(Analysis::Overhang {
                build_up: Dir3::Z,
                critical: 45f64.to_radians(),
                plate_height: -100.0,
                plate_tol: 1.0,
            }),
        };
        f.animate = case == 3;
        f.renderer.scene_mut().instance_mut(f.inst).unwrap().shading = shading;
        assert!(f.renderer.prepare_view(f.view));
        run(&mut f, gpu, frames.min(60)); // warm-up
        let r = run(&mut f, gpu, frames);
        let (w50, w99) = (percentile(&r.wall_ms, 0.5), percentile(&r.wall_ms, 0.99));
        let (g50, g99) = (percentile(&r.gpu_ms, 0.5), percentile(&r.gpu_ms, 0.99));
        let mut passes: Vec<_> = r
            .passes
            .iter()
            .map(|(k, v)| format!("{k} p50 {:.3}", percentile(v, 0.5)))
            .collect();
        passes.sort();
        let extra = baseline.map_or(String::new(), |(b50, b99): (f64, f64)| {
            format!(
                "; vs material GPU p50 {:+.3} ms p99 {:+.3} ms",
                g50 - b50,
                g99 - b99
            )
        });
        eprintln!(
            "viewport fields {name} ({} tris) {}x{} 4x MSAA Studio Shaded: {} frames, wall p50 {w50:.3} ms p99 {w99:.3} ms; GPU p50 {g50:.3} ms p99 {g99:.3} ms ({} timed; {}){extra}",
            f.triangles,
            size[0],
            size[1],
            r.wall_ms.len(),
            r.gpu_ms.len(),
            passes.join(", ")
        );
        if baseline.is_none() {
            baseline = Some((g50, g99));
        }
        if strict() && !test_mode() && case == 1 {
            assert!(g99 <= 9.0, "5M field GPU p99 {g99:.3} ms > 9 ms");
            assert!(w99 <= 16.6, "5M field wall p99 {w99:.3} ms > 16.6 ms");
        }
    }
}

/// One pick-bench configuration: what each frame asks for.
#[derive(Clone, Copy, Debug)]
enum PickLoad {
    /// A point pick at the view centre (hover).
    Point,
    /// A full-view crossing rectangle over bodies and faces.
    Rect,
}

/// Collects answered picks (and the largest `encode` count one waited for) and pick timings.
fn poll_bench_picks(
    f: &mut Fixture,
    asked: &mut HashMap<PickTicket, u64>,
    latency: &mut u64,
    pick_ms: &mut Vec<f64>,
) {
    for (t, res) in f.renderer.poll_picks() {
        black_box(res.unwrap());
        if let Some(at) = asked.remove(&t) {
            *latency = (*latency).max(f.renderer.encode_count() - at);
        }
    }
    pick_ms.extend(
        f.renderer
            .drain_pick_timings(f.view)
            .iter()
            .map(|t| f64::from(t.total_ms)),
    );
}

/// Orbit frames with one pick requested per frame (two frames in flight); returns the pick GPU
/// times, the frame GPU times and the largest number of `encode` calls a pick waited for.
fn run_picks(
    f: &mut Fixture,
    gpu: &Gpu,
    frames: usize,
    load: PickLoad,
) -> (Vec<f64>, Vec<f64>, u64) {
    let device = gpu.device();
    let queue = gpu.queue();
    let size = f.renderer.view(f.view).unwrap().size_px();
    let mut pick_ms = Vec::with_capacity(frames);
    let mut frame_ms = Vec::with_capacity(frames);
    let mut asked: HashMap<PickTicket, u64> = HashMap::new();
    let mut latency = 0u64;
    let mut in_flight: Option<wgpu::SubmissionIndex> = None;
    for i in 0..frames {
        f.renderer.view_mut(f.view).unwrap().camera = orbit(i, frames);
        let request = match load {
            PickLoad::Point => {
                PickRequest::point([size[0] as f32 * 0.5 + 0.25, size[1] as f32 * 0.5 + 0.25])
            }
            PickLoad::Rect => PickRequest::rect(
                [0, 0],
                size,
                RectMode::Crossing,
                PickFilter::BODIES | PickFilter::FACES,
            ),
        };
        let ticket = f.renderer.request_pick(f.view, request);
        asked.insert(ticket, f.renderer.encode_count());
        let mut encoder = device.create_command_encoder(&Default::default());
        black_box(f.renderer.encode(f.view, &mut encoder).unwrap());
        let index = queue.submit([encoder.finish()]);
        if let Some(prev) = in_flight.replace(index) {
            device
                .poll(wgpu::PollType::Wait {
                    submission_index: Some(prev),
                    timeout: Some(Duration::from_secs(10)),
                })
                .unwrap();
        }
        poll_bench_picks(f, &mut asked, &mut latency, &mut pick_ms);
        frame_ms.extend(
            f.renderer
                .drain_gpu_timings(f.view)
                .iter()
                .map(|t| f64::from(t.total_ms)),
        );
    }
    device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    poll_bench_picks(f, &mut asked, &mut latency, &mut pick_ms);
    assert!(asked.is_empty(), "every pick is answered");
    (pick_ms, frame_ms, latency)
}

/// RND-04 Done-when 8: the pick pass costs <= 2 ms GPU at 5 M tris (a point pick at the
/// cursor; the 100 k edge segments are in the pick pass too), plus the full-view rectangle and
/// the vertex-pulling backend (reported only).
fn pick_budgets(gpu: &Arc<Gpu>, size: [u32; 2], frames: usize) {
    let (tris, edges) = if test_mode() {
        (20_000, sphere_edges(10, 10, 100))
    } else {
        (5_000_000, sphere_edges(50, 50, 1000))
    };
    let mesh = displaced_icosphere(tris);
    let look = Look {
        visual: VisualStyle::ShadedVisibleEdges,
        silhouettes: false,
    };
    for (backend, load) in [
        (PickBackend::Auto, PickLoad::Point),
        (PickBackend::Auto, PickLoad::Rect),
        (PickBackend::VertexPulling, PickLoad::Point),
    ] {
        let mut f = fixture_with(gpu, &mesh, Some(&edges), size, false, look, backend);
        let core: f64 = f
            .renderer
            .core_pipeline_timings()
            .iter()
            .map(|t| t.ms)
            .sum();
        eprintln!("core pipeline set (incl. pick shader modules): {core:.1} ms (budget 150 ms)");
        run_picks(&mut f, gpu, frames.min(60), load); // warm-up
        let (pick, frame, latency) = run_picks(&mut f, gpu, frames, load);
        let (p50, p99) = (percentile(&pick, 0.5), percentile(&pick, 0.99));
        eprintln!(
            "pick {load:?} backend {:?} ({} tris + edges) {}x{} 4x MSAA: {} timed picks, pick GPU p50 {p50:.3} ms p99 {p99:.3} ms; frame GPU p50 {:.3} ms; latency <= {latency} encode(s)",
            f.renderer.pick_backend(),
            f.triangles,
            size[0],
            size[1],
            pick.len(),
            percentile(&frame, 0.5),
        );
        assert!(latency <= 2, "pick answered after {latency} encodes");
        if strict()
            && !test_mode()
            && matches!(load, PickLoad::Point)
            && backend == PickBackend::Auto
        {
            assert!(p99 <= 2.0, "5M point pick GPU p99 {p99:.3} ms > 2 ms");
        }
    }
}

criterion_group!(benches, orbit_budgets);
criterion_main!(benches);
