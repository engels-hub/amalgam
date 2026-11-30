//! MESH-11 wall thickness: the 2 mm plate, CPU vs GPU agreement, orientation, options and
//! cancellation. GPU tests are named `gpu_*` (nextest group `gpu`) and skip without an adapter
//! (they fail under `AMG_REQUIRE_GPU=1`).

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stderr,
    clippy::float_cmp
)] // test code

use std::sync::Arc;
use std::time::Instant;

use amg_core::Point3;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere, geodesic_sphere};
use amg_mesh::{
    BvhOpts, ComputeBackend, IndexedMesh, MeshError, MeshSpatial, ThicknessOpts, wall_thickness,
    wall_thickness_field,
};

fn spatial(m: IndexedMesh) -> MeshSpatial {
    MeshSpatial::build(Arc::new(m), &BvhOpts::default(), &JobCtx::detached()).unwrap()
}

fn cpu() -> ThicknessOpts {
    ThicknessOpts {
        backend: ComputeBackend::Cpu,
        ..ThicknessOpts::default()
    }
}

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    Some(Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens"))
}

/// A closed `w × w × h` plate (outward), `n × n` grid cells on top and bottom, one strip of
/// quads on the sides. Corner at the origin.
fn plate(w: f64, h: f64, n: u32) -> IndexedMesh {
    let side = n + 1;
    let mut p = Vec::new();
    for z in [0.0, h] {
        for j in 0..side {
            for i in 0..side {
                p.push(Point3::new(
                    w * f64::from(i) / f64::from(n),
                    w * f64::from(j) / f64::from(n),
                    z,
                ));
            }
        }
    }
    let id = |layer: u32, i: u32, j: u32| layer * side * side + j * side + i;
    let mut t = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (a, b, c, d) = (
                id(1, i, j),
                id(1, i + 1, j),
                id(1, i + 1, j + 1),
                id(1, i, j + 1),
            );
            t.push([a, b, c]);
            t.push([a, c, d]);
            let (a, b, c, d) = (
                id(0, i, j),
                id(0, i + 1, j),
                id(0, i + 1, j + 1),
                id(0, i, j + 1),
            );
            t.push([a, c, b]);
            t.push([a, d, c]);
        }
    }
    // Boundary ring counter-clockwise seen from +z.
    let mut ring = Vec::new();
    ring.extend((0..n).map(|i| (i, 0)));
    ring.extend((0..n).map(|j| (n, j)));
    ring.extend((0..n).map(|i| (n - i, n)));
    ring.extend((0..n).map(|j| (0, n - j)));
    for k in 0..ring.len() {
        let (i0, j0) = ring[k];
        let (i1, j1) = ring[(k + 1) % ring.len()];
        let (b0, b1, t0, t1) = (id(0, i0, j0), id(0, i1, j1), id(1, i0, j0), id(1, i1, j1));
        t.push([b0, b1, t1]);
        t.push([b0, t1, t0]);
    }
    IndexedMesh::new(p, t).unwrap()
}

/// Vertices of the plate at least `margin` from its rim.
fn interior(m: &IndexedMesh, w: f64, margin: f64) -> Vec<usize> {
    (0..m.positions.len())
        .filter(|&v| {
            let p = m.positions[v];
            p.x >= margin && p.x <= w - margin && p.y >= margin && p.y <= w - margin
        })
        .collect()
}

/// Outer sphere r 10 (outward) around an inner sphere r 8 (inward): a 2 mm hollow ball.
fn hollow_ball(k: u32) -> IndexedMesh {
    let mut m = geodesic_sphere(k, 10.0, None);
    let mut inner = geodesic_sphere(k, 8.0, None);
    for t in &mut inner.tris {
        t.swap(1, 2);
    }
    m.append(&inner).unwrap();
    m
}

#[test]
fn a_2mm_plate_reads_2mm_in_its_interior() {
    let w = 40.0;
    let m = plate(w, 2.0, 40);
    let inner = interior(&m, w, 4.0);
    assert!(inner.len() > 1000);
    let s = spatial(m);
    let t = wall_thickness(&s, &cpu(), None, &JobCtx::detached()).unwrap();
    let worst = inner
        .iter()
        .map(|&v| (t[v] - 2.0).abs())
        .fold(0.0, f64::max);
    eprintln!(
        "plate CPU: {} interior vertices, max |t - 2| = {worst:.3e} mm",
        inner.len()
    );
    assert!(worst <= 0.02, "max |t - 2| = {worst}");
    // Every vertex of a closed plate sees the opposite wall.
    assert!(t.iter().all(|v| v.is_finite() && *v > 0.0));
}

#[test]
fn gpu_a_2mm_plate_reads_2mm_in_its_interior() {
    let Some(g) = gpu() else { return };
    let w = 40.0;
    let m = plate(w, 2.0, 40);
    let inner = interior(&m, w, 4.0);
    let s = spatial(m);
    let f = wall_thickness_field(
        &s,
        &ThicknessOpts {
            backend: ComputeBackend::Gpu,
            ..ThicknessOpts::default()
        },
        Some(&g),
        &JobCtx::detached(),
    )
    .unwrap();
    assert_eq!(f.backend, ComputeBackend::Gpu);
    let worst = inner
        .iter()
        .map(|&v| (f.values[v] - 2.0).abs())
        .fold(0.0, f64::max);
    eprintln!("plate GPU: max |t - 2| = {worst:.3e} mm");
    assert!(worst <= 0.02, "max |t - 2| = {worst}");
}

#[test]
fn a_hollow_ball_reads_its_wall_and_the_cavity_side_too() {
    let m = hollow_ball(24);
    let n_outer = geodesic_sphere(24, 10.0, None).positions.len();
    let s = spatial(m);
    let t = wall_thickness(&s, &cpu(), None, &JobCtx::detached()).unwrap();
    // Outer vertices look inward to the inner sphere (inscribed polyhedron: >= 2 mm, the sag
    // of its faces is below 0.02 mm at this resolution); inner vertices look outward.
    for (v, x) in t.iter().enumerate() {
        assert!(
            (x - 2.0).abs() < 0.03,
            "vertex {v} (outer: {}): {x}",
            v < n_outer
        );
    }
}

#[test]
fn an_inverted_mesh_gives_the_same_field() {
    let m = hollow_ball(12);
    let mut inv = m.clone();
    for t in &mut inv.tris {
        t.swap(1, 2);
    }
    let a = wall_thickness(&spatial(m), &cpu(), None, &JobCtx::detached()).unwrap();
    let b = wall_thickness(&spatial(inv), &cpu(), None, &JobCtx::detached()).unwrap();
    for (x, y) in a.iter().zip(&b) {
        assert!((x - y).abs() < 1e-9, "{x} vs {y}");
    }
}

#[test]
fn max_distance_cuts_off_and_a_single_ray_is_allowed() {
    let m = plate(20.0, 2.0, 10);
    let s = spatial(m);
    let short = ThicknessOpts {
        max_distance: 1.5,
        ..cpu()
    };
    let t = wall_thickness(&s, &short, None, &JobCtx::detached()).unwrap();
    // Top and bottom face interiors see the other face at 2 mm only.
    let inner = interior(s.mesh(), 20.0, 3.0);
    assert!(inner.iter().all(|&v| t[v] == f64::INFINITY));
    let one = ThicknessOpts {
        rays_per_vertex: 1,
        ..cpu()
    };
    let t = wall_thickness(&s, &one, None, &JobCtx::detached()).unwrap();
    assert!(inner.iter().all(|&v| (t[v] - 2.0).abs() < 1e-9));
}

#[test]
fn bad_options_are_rejected() {
    let s = spatial(plate(10.0, 1.0, 2));
    for o in [
        ThicknessOpts {
            cone_half_angle: -0.1,
            ..cpu()
        },
        ThicknessOpts {
            cone_half_angle: 1.5,
            ..cpu()
        },
        ThicknessOpts {
            rays_per_vertex: 0,
            ..cpu()
        },
        ThicknessOpts {
            rays_per_vertex: 65,
            ..cpu()
        },
    ] {
        let e = wall_thickness(&s, &o, None, &JobCtx::detached()).unwrap_err();
        assert!(matches!(e, MeshError::InvalidOption { .. }), "{e:?}");
    }
    // Asking for the GPU without one is an error; Auto falls back to the CPU.
    let gpu_only = ThicknessOpts {
        backend: ComputeBackend::Gpu,
        ..ThicknessOpts::default()
    };
    assert!(matches!(
        wall_thickness(&s, &gpu_only, None, &JobCtx::detached()),
        Err(MeshError::Gpu(_))
    ));
    let f = wall_thickness_field(&s, &ThicknessOpts::default(), None, &JobCtx::detached()).unwrap();
    assert_eq!(f.backend, ComputeBackend::Cpu);
}

#[test]
fn an_open_mesh_and_unreferenced_vertices_do_not_fail() {
    let mut m = plate(10.0, 1.0, 4);
    let top = m.tris.len() / 2;
    m.tris.drain(0..top / 2);
    m.positions.push(Point3::new(100.0, 0.0, 0.0));
    let s = spatial(m);
    let t = wall_thickness(&s, &cpu(), None, &JobCtx::detached()).unwrap();
    assert_eq!(t.len(), s.mesh().positions.len());
    assert_eq!(*t.last().unwrap(), f64::INFINITY);
    assert!(t.iter().all(|v| *v > 0.0));
}

#[test]
fn cancellation_stops_the_cpu_path() {
    let s = spatial(benchmark_sphere(BenchSize::K100, 1));
    let token = CancelToken::new();
    token.cancel();
    let e = wall_thickness(&s, &cpu(), None, &JobCtx::with_token(token)).unwrap_err();
    assert!(matches!(e, MeshError::Cancelled));
}

#[test]
fn cpu_results_do_not_depend_on_the_thread_count() {
    let s = spatial(benchmark_sphere(BenchSize::K100, 3));
    let run = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
            .install(|| wall_thickness(&s, &cpu(), None, &JobCtx::detached()).unwrap())
    };
    let a = run(1);
    let b = run(4);
    assert!(a.iter().zip(&b).all(|(x, y)| x.to_bits() == y.to_bits()));
}

/// GPU vs CPU on `m`: largest difference over vertices where both are finite, and the number of
/// vertices where only one found a wall.
fn compare(g: &Gpu, m: IndexedMesh, name: &str) -> (f64, usize, f64) {
    let diag = m.aabb().diagonal();
    let s = spatial(m);
    let ctx = JobCtx::detached();
    let c = wall_thickness(&s, &cpu(), None, &ctx).unwrap();
    let opts = ThicknessOpts {
        backend: ComputeBackend::Gpu,
        ..ThicknessOpts::default()
    };
    let gv = wall_thickness(&s, &opts, Some(g), &ctx).unwrap();
    let mut worst = 0.0f64;
    let mut mismatch = 0;
    for (a, b) in c.iter().zip(&gv) {
        match (a.is_finite(), b.is_finite()) {
            (true, true) => worst = worst.max((a - b).abs()),
            (false, false) => {}
            _ => mismatch += 1,
        }
    }
    eprintln!(
        "{name}: {} vertices, max |gpu - cpu| = {worst:.3e} mm = {:.3e} x diag, {mismatch} hit/miss mismatches",
        c.len(),
        worst / diag
    );
    (worst, mismatch, diag)
}

#[test]
fn gpu_and_cpu_agree_within_1e3_of_the_diagonal() {
    let Some(g) = gpu() else { return };
    for (name, m) in [
        ("plate", plate(40.0, 2.0, 40)),
        ("hollow ball", hollow_ball(24)),
        (
            "benchmark sphere 100k",
            benchmark_sphere(BenchSize::K100, 1),
        ),
    ] {
        let (worst, mismatch, diag) = compare(&g, m, name);
        assert!(worst <= 1e-3 * diag, "{name}: {worst} > 1e-3 x {diag}");
        assert_eq!(mismatch, 0, "{name}");
    }
}

/// S07 budget: wall thickness of a 1 M-tri mesh < 1 s on the GPU (asserted under
/// `AMG_STRICT_TIMING=1`; measured in `benches/mesh_thickness.rs`). Also prints the CPU time.
#[test]
fn gpu_timing_wall_thickness_1m() {
    let Some(g) = gpu() else { return };
    let s = spatial(benchmark_sphere(BenchSize::M1, 1));
    let ctx = JobCtx::detached();
    let opts = ThicknessOpts {
        backend: ComputeBackend::Gpu,
        ..ThicknessOpts::default()
    };
    // Warm-up: pipeline compilation is cached per device.
    let _ = wall_thickness(&s, &opts, Some(&g), &ctx).unwrap();
    let t0 = Instant::now();
    let gv = wall_thickness(&s, &opts, Some(&g), &ctx).unwrap();
    let gpu_s = t0.elapsed().as_secs_f64();
    let t0 = Instant::now();
    let c = wall_thickness(&s, &cpu(), None, &ctx).unwrap();
    let cpu_s = t0.elapsed().as_secs_f64();
    let diag = s.mesh().aabb().diagonal();
    let worst = c
        .iter()
        .zip(&gv)
        .filter(|(a, b)| a.is_finite() && b.is_finite())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    eprintln!(
        "1M tris ({} vertices, {}): GPU {gpu_s:.3} s, CPU {cpu_s:.3} s, max diff {:.3e} x diag",
        s.mesh().positions.len(),
        g.info().name,
        worst / diag
    );
    assert!(worst <= 1e-3 * diag);
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(gpu_s < 1.0, "GPU {gpu_s} s");
    }
}
