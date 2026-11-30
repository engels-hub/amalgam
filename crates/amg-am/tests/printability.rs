//! AM-07 printability checks (S16): thin walls from the MESH-11 field, small features, layer
//! islands and bridges from the sliced preview, determinism, cancel and the 1 M-triangle
//! budget as an `amg-jobs` job.
//!
//! Timings are printed always and asserted only under `AMG_STRICT_TIMING=1` (shared machine);
//! the release-build numbers come from `cargo bench -p amg-am --bench printability`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stderr,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "test code"
)]

#[path = "overhang_shapes/mod.rs"]
mod overhang_shapes;

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_am::AmError;
use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::place::{Placement, effective_transform};
use amg_am::printability::{
    PrintabilityOpts, PrintabilityReport, check_layers, check_mesh_printability,
    check_printability, slice_preview, thin_walls,
};
use amg_core::Transform;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig, SpawnOptions};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, ComputeBackend, IndexedMesh, MeshSpatial, ThicknessOpts};
use overhang_shapes::box_union;

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

/// 0.4 mm nozzle, k = 2, min feature 0.4 mm, 0.2 mm layers (first 0.2 mm), CPU thickness.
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

fn b(min: [f64; 3], max: [f64; 3]) -> (DVec3, DVec3) {
    (DVec3::from(min), DVec3::from(max))
}

/// Boxes tiling `[min, max]` with cells of about `step` in x and z (a fine, conforming grid
/// for the thickness rays).
fn tiled(min: [f64; 3], max: [f64; 3], step: f64) -> Vec<(DVec3, DVec3)> {
    let nx = ((max[0] - min[0]) / step).round().max(1.0) as usize;
    let nz = ((max[2] - min[2]) / step).round().max(1.0) as usize;
    let mut out = Vec::new();
    for i in 0..nx {
        for k in 0..nz {
            let x0 = min[0] + (max[0] - min[0]) * i as f64 / nx as f64;
            let x1 = min[0] + (max[0] - min[0]) * (i + 1) as f64 / nx as f64;
            let z0 = min[2] + (max[2] - min[2]) * k as f64 / nz as f64;
            let z1 = min[2] + (max[2] - min[2]) * (k + 1) as f64 / nz as f64;
            out.push(b([x0, min[1], z0], [x1, max[1], z1]));
        }
    }
    out
}

/// A 20 × 20 × 2 base with a vertical fin of thickness `t` (20 long, 10 high) on top.
fn fin(t: f64) -> IndexedMesh {
    let mut boxes = vec![b([0.0, 0.0, 0.0], [20.0, 20.0, 2.0])];
    boxes.extend(tiled(
        [0.0, 10.0 - 0.5 * t, 2.0],
        [20.0, 10.0 + 0.5 * t, 12.0],
        1.0,
    ));
    box_union(&boxes)
}

fn report(m: IndexedMesh, t: &Transform) -> PrintabilityReport {
    check_mesh_printability(Arc::new(m), t, &opts(), &JobCtx::detached()).unwrap()
}

fn on_plate(m: &IndexedMesh, yaw_deg: f64) -> Transform {
    let p = Placement::on_plate(
        DQuat::from_rotation_z(yaw_deg.to_radians()),
        DVec2::new(110.0, 110.0),
    );
    effective_transform(m, &p)
}

// ---- Done-when 1: thin walls ------------------------------------------------------------------

#[test]
fn a_06mm_wall_on_a_04mm_nozzle_is_flagged_and_a_1mm_wall_is_not() {
    let o = opts();
    assert!((o.thin_wall_threshold() - 0.8).abs() < 1e-12);
    let thin = fin(0.6);
    let r = report(thin.clone(), &Transform::IDENTITY);
    let w = &r.thin_walls;
    eprintln!(
        "0.6 mm fin: {} thin vertices, thin area {:.1} mm², min {:?}",
        w.thin_vertices, w.thin_area, w.min
    );
    assert!(w.flagged());
    assert!((w.min.unwrap() - 0.6).abs() <= 0.02, "{:?}", w.min);
    // Every thin vertex is on the fin.
    for (v, &t) in r.thickness.values.iter().enumerate() {
        if t.is_finite() && t < w.threshold {
            let p = thin.positions[v];
            assert!(p.z >= 2.0 - 1e-9 && (p.y - 10.0).abs() <= 0.3 + 1e-9, "{p}");
        }
    }
    // The fin's two 20 × 10 faces (≈ 400 mm²) are thin; the base is not.
    assert!(
        w.thin_area > 300.0 && w.thin_area < 460.0,
        "{}",
        w.thin_area
    );

    let thick = fin(1.0);
    let r = report(thick, &Transform::IDENTITY);
    eprintln!(
        "1.0 mm fin: {} thin vertices, min {:?}",
        r.thin_walls.thin_vertices, r.thin_walls.min
    );
    assert!(!r.thin_walls.flagged());
    assert!(r.thin_walls.min.unwrap() >= 0.8);
}

#[test]
fn the_threshold_is_k_nozzle_or_min_feature_and_the_field_is_placement_free() {
    let mut o = opts();
    o.min_feature = 1.0;
    assert_eq!(o.thin_wall_threshold(), 1.0);
    o.min_feature = 0.4;
    o.wall_factor = 3.0;
    assert!((o.thin_wall_threshold() - 1.2).abs() < 1e-12);
    // The field passed in is used as is, and thin walls do not depend on the placement.
    let m = Arc::new(fin(0.6));
    let s = MeshSpatial::build(Arc::clone(&m), &BvhOpts::default(), &JobCtx::detached()).unwrap();
    let a = check_printability(
        &s,
        &Transform::IDENTITY,
        &opts(),
        None,
        None,
        &JobCtx::detached(),
    )
    .unwrap();
    let t = on_plate(&m, 37.0);
    let b = check_printability(
        &s,
        &t,
        &opts(),
        Some(Arc::clone(&a.thickness)),
        None,
        &JobCtx::detached(),
    )
    .unwrap();
    assert!(Arc::ptr_eq(&a.thickness, &b.thickness));
    assert_eq!(a.thin_walls, b.thin_walls);
    assert!(b.timings[0] < Duration::from_millis(50));
    assert_eq!(
        thin_walls(&m, &a.thickness, 0.8),
        a.thin_walls,
        "thin_walls is the report's"
    );
}

#[test]
fn machine_defaults_use_the_first_nozzle_and_the_layer_heights() {
    let lib = MachineLibrary::builtin();
    let ke = lib
        .get(&MachineKey("builtin:creality/ender-3-v3-ke".to_owned()))
        .expect("KE");
    let o = PrintabilityOpts::for_machine(ke);
    assert_eq!(o.wall_factor, 2.0);
    assert!(o.nozzle > 0.0 && o.layer_height > 0.0 && o.first_layer_height > 0.0);
    assert_eq!(o.min_feature, ke.min_feature);
    for m in lib.iter() {
        let o = PrintabilityOpts::for_machine(m);
        assert!(o.thin_wall_threshold() > 0.0, "{}", m.name);
        assert!(o.layer_height > 0.0, "{}", m.name);
    }
}

// ---- Done-when 2: small features and layer islands -------------------------------------------

/// A 10 × 10 × 5 block on the plate and another floating from z = 10 to 15.
fn floating() -> IndexedMesh {
    box_union(&[
        b([0.0, 0.0, 0.0], [10.0, 10.0, 5.0]),
        b([20.0, 0.0, 10.0], [30.0, 10.0, 15.0]),
    ])
}

#[test]
fn a_floating_island_at_10mm_is_reported_at_its_layer() {
    for yaw in [0.0, 37.0] {
        let m = floating();
        let t = on_plate(&m, yaw);
        let r = report(m, &t);
        assert_eq!(r.layer_count, 75);
        assert_eq!(r.islands.len(), 1, "{:?}", r.islands);
        let i = &r.islands[0];
        eprintln!(
            "yaw {yaw}: island at layer {} (z {:.3} mm), area {:.2} mm²",
            i.layer, i.z, i.area
        );
        // Layers are 0.2 mm from the plate: z = 10 is the bottom of layer 50.
        assert!(i.layer.abs_diff(50) <= 1, "{}", i.layer);
        assert!((i.z - 10.0).abs() <= 0.2 + 1e-9);
        assert!((i.area - 100.0).abs() < 1e-6);
        let c = t.transform_point3(DVec3::new(25.0, 5.0, 10.0));
        assert!((i.position.truncate() - c.truncate()).length() < 1e-6);
        assert!(r.bridges.is_empty(), "{:?}", r.bridges);
    }
}

#[test]
fn island_layer_follows_the_first_layer_height() {
    let m = floating();
    let mut o = opts();
    o.first_layer_height = 0.25;
    let r = check_mesh_printability(Arc::new(m), &Transform::IDENTITY, &o, &JobCtx::detached())
        .unwrap();
    // Planes at 0.125, 0.35, 0.55, …: the first one above 10 is 10.15 (layer 50, bottom 10.05).
    assert_eq!(r.islands.len(), 1);
    assert_eq!(r.islands[0].layer, 50);
    assert!((r.islands[0].z - 10.05).abs() < 1e-9);
}

#[test]
fn attached_overhangs_and_holes_are_not_islands() {
    // T: a stem with flanges (cantilevers) on both sides; a frame with a hole; a block in the
    // frame's hole one layer higher (an island: nothing under it).
    let m = box_union(&[
        b([0.0, 0.0, 0.0], [4.0, 10.0, 10.0]),
        b([-6.0, 0.0, 10.0], [10.0, 10.0, 12.0]),
    ]);
    let r = report(m, &Transform::IDENTITY);
    assert!(r.islands.is_empty(), "{:?}", r.islands);
    assert!(
        r.bridges.is_empty(),
        "cantilevers are not bridges: {:?}",
        r.bridges
    );
    let frame = box_union(&[
        b([0.0, 0.0, 0.0], [20.0, 4.0, 5.0]),
        b([0.0, 16.0, 0.0], [20.0, 20.0, 5.0]),
        b([0.0, 4.0, 0.0], [4.0, 16.0, 5.0]),
        b([16.0, 4.0, 0.0], [20.0, 16.0, 5.0]),
        b([8.0, 8.0, 3.0], [12.0, 12.0, 8.0]),
    ]);
    let r = report(frame, &Transform::IDENTITY);
    assert_eq!(r.islands.len(), 1, "{:?}", r.islands);
    assert_eq!(r.islands[0].layer, 15);
    assert!((r.islands[0].area - 16.0).abs() < 1e-6);
}

#[test]
fn small_features_are_merged_across_layers() {
    // A 0.3 × 0.3 pin (0.09 mm² < 0.4² mm²) from z = 2 to 5 and a 1 × 1 pin (not small).
    let m = box_union(&[
        b([0.0, 0.0, 0.0], [10.0, 10.0, 2.0]),
        b([2.0, 2.0, 2.0], [2.3, 2.3, 5.0]),
        b([6.0, 6.0, 2.0], [7.0, 7.0, 5.0]),
    ]);
    let r = report(m, &Transform::IDENTITY);
    assert_eq!(r.small_features.len(), 1, "{:?}", r.small_features);
    let f = &r.small_features[0];
    eprintln!(
        "pin: layers {}..={}, min area {:.3} mm²",
        f.first_layer, f.last_layer, f.min_area
    );
    assert_eq!((f.first_layer, f.last_layer), (10, 24));
    assert!((f.min_area - 0.09).abs() < 1e-9);
    assert!((f.position.truncate() - DVec2::new(2.15, 2.15)).length() < 1e-9);
}

// ---- Done-when 3: max bridge ------------------------------------------------------------------

/// Pillars 10 × 10 × 10 at x ∈ [0, 10] and [10 + gap, 20 + gap], a 2 mm deck over both.
fn bridge(gap: f64) -> IndexedMesh {
    box_union(&[
        b([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
        b([10.0 + gap, 0.0, 0.0], [20.0 + gap, 10.0, 10.0]),
        b([0.0, 0.0, 10.0], [20.0 + gap, 10.0, 12.0]),
    ])
}

#[test]
fn a_30mm_bridge_measures_30_within_a_line_width() {
    let line = opts().nozzle;
    for yaw in [0.0, 30.0, 37.0, 90.0] {
        let m = bridge(30.0);
        let t = on_plate(&m, yaw);
        let r = report(m, &t);
        let mb = r.max_bridge().expect("a bridge");
        eprintln!(
            "yaw {yaw}: bridge {:.4} mm at layer {} (z {:.2}), direction {:.2}°, area {:.1} mm², {} bridges",
            mb.length,
            mb.layer,
            mb.z,
            mb.direction.to_degrees(),
            mb.area,
            r.bridges.len()
        );
        assert!((mb.length - 30.0).abs() <= line, "{}", mb.length);
        assert_eq!(mb.layer, 50);
        assert!((mb.area - 300.0).abs() < 300.0 * 0.02, "{}", mb.area);
        assert!(r.islands.is_empty());
        // The ends lie on the pillar faces x = 10 and x = 40 (body-local).
        let inv = t.inverse();
        let mut xs: Vec<f64> = mb.ends.iter().map(|e| inv.transform_point3(*e).x).collect();
        xs.sort_by(f64::total_cmp);
        assert!(
            (xs[0] - 10.0).abs() < 1e-6 && (xs[1] - 40.0).abs() < 1e-6,
            "{xs:?}"
        );
    }
    // Shorter gaps measure their own length; the longest is reported first.
    let r = report(bridge(12.0), &Transform::IDENTITY);
    assert!((r.max_bridge().unwrap().length - 12.0).abs() <= line);
}

#[test]
fn a_covered_cavity_bridges_its_short_side() {
    // A 30 × 10 pocket closed by a lid: the lid rests on all four walls.
    let m = box_union(&[
        b([0.0, 0.0, 0.0], [40.0, 4.0, 6.0]),
        b([0.0, 14.0, 0.0], [40.0, 18.0, 6.0]),
        b([0.0, 4.0, 0.0], [5.0, 14.0, 6.0]),
        b([35.0, 4.0, 0.0], [40.0, 14.0, 6.0]),
        b([0.0, 0.0, 6.0], [40.0, 18.0, 8.0]),
    ]);
    let r = report(m, &Transform::IDENTITY);
    let mb = r.max_bridge().expect("lid");
    assert!((mb.length - 10.0).abs() <= opts().nozzle, "{}", mb.length);
    assert_eq!(mb.layer, 30);
}

// ---- golden cases ------------------------------------------------------------------------------

#[derive(serde::Deserialize)]
struct GoldenFile {
    case: Vec<GoldenCase>,
}

#[derive(serde::Deserialize)]
struct GoldenCase {
    name: String,
    boxes: Vec<[[f64; 3]; 2]>,
    tile: Option<f64>,
    yaw_deg: f64,
    islands: Vec<u32>,
    max_bridge: Option<[f64; 2]>,
    small_features: Vec<[u32; 2]>,
    thin: bool,
    thin_min: Option<[f64; 2]>,
}

#[test]
fn golden_printability_cases() {
    let path = amg_testkit::golden_dir()
        .join("am")
        .join("printability_cases.toml");
    let text = std::fs::read_to_string(path).unwrap();
    let file: GoldenFile = toml::from_str(&text).unwrap();
    assert!(file.case.len() >= 8);
    for c in &file.case {
        let boxes: Vec<(DVec3, DVec3)> = c
            .boxes
            .iter()
            .flat_map(|[lo, hi]| match c.tile {
                Some(d) => tiled(*lo, *hi, d),
                None => vec![b(*lo, *hi)],
            })
            .collect();
        let m = box_union(&boxes);
        let t = on_plate(&m, c.yaw_deg);
        let r = report(m, &t);
        let islands: Vec<u32> = r.islands.iter().map(|i| i.layer).collect();
        assert_eq!(islands, c.islands, "{}: islands", c.name);
        match (c.max_bridge, r.max_bridge()) {
            (None, None) => {}
            (Some([len, tol]), Some(mb)) => {
                assert!(
                    (mb.length - len).abs() <= tol,
                    "{}: bridge {}",
                    c.name,
                    mb.length
                );
            }
            (want, got) => panic!("{}: bridge {want:?} vs {got:?}", c.name),
        }
        let small: Vec<[u32; 2]> = r
            .small_features
            .iter()
            .map(|f| [f.first_layer, f.last_layer])
            .collect();
        assert_eq!(small, c.small_features, "{}: small features", c.name);
        assert_eq!(
            r.thin_walls.flagged(),
            c.thin,
            "{}: thin {:?}",
            c.name,
            r.thin_walls
        );
        if let Some([v, tol]) = c.thin_min {
            let got = r.thin_walls.min.unwrap();
            assert!((got - v).abs() <= tol, "{}: thinnest {got}", c.name);
        }
        assert!(!r.approximate(), "{}", c.name);
    }
}

// ---- determinism, cancel, options ---------------------------------------------------------------

#[test]
fn results_are_identical_across_thread_counts() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        pool.install(|| {
            let mut boxes = vec![
                b([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
                b([40.0, 0.0, 0.0], [50.0, 10.0, 10.0]),
                b([0.0, 0.0, 10.0], [50.0, 10.0, 12.0]),
                b([20.0, 20.0, 6.0], [30.0, 30.0, 9.0]),
                b([60.0, 0.0, 0.0], [60.3, 0.3, 4.0]),
            ];
            boxes.push(b([60.0, 10.0, 0.0], [64.0, 14.0, 3.0]));
            let m = box_union(&boxes);
            let t = on_plate(&m, 23.0);
            report(m, &t)
        })
    };
    let a = run(1);
    let b = run(4);
    assert_eq!(a.islands, b.islands);
    assert_eq!(a.bridges, b.bridges);
    assert_eq!(a.small_features, b.small_features);
    assert_eq!(a.thin_walls, b.thin_walls);
    assert_eq!(a.thickness.values, b.thickness.values);
    assert!(!a.islands.is_empty() && !a.bridges.is_empty() && !a.small_features.is_empty());
}

#[test]
fn invalid_options_and_cancel() {
    let m = floating();
    let ctx = JobCtx::detached();
    let mut o = opts();
    o.layer_height = 0.0;
    assert!(matches!(
        slice_preview(&m, &Transform::IDENTITY, &o, &ctx),
        Err(AmError::InvalidOption(_))
    ));
    let mut o = opts();
    o.nozzle = f64::NAN;
    assert!(matches!(
        slice_preview(&m, &Transform::IDENTITY, &o, &ctx),
        Err(AmError::InvalidOption(_))
    ));
    let token = CancelToken::new();
    token.cancel();
    let cancelled = JobCtx::with_token(token);
    assert!(matches!(
        slice_preview(&m, &Transform::IDENTITY, &opts(), &cancelled),
        Err(AmError::Cancelled)
    ));
    let p = slice_preview(&m, &Transform::IDENTITY, &opts(), &ctx).unwrap();
    assert!(matches!(
        check_layers(&p, &opts(), &cancelled),
        Err(AmError::Cancelled)
    ));
    // An empty mesh has no layers.
    let empty = IndexedMesh::new(Vec::new(), Vec::new()).unwrap();
    let p = slice_preview(&empty, &Transform::IDENTITY, &opts(), &ctx).unwrap();
    assert!(p.layers.is_empty());
}

#[test]
fn open_meshes_are_approximate() {
    // Drop one side triangle (it spans layers): the sections there do not close.
    let m = floating();
    let span = |t: &[u32; 3]| {
        let z = t.map(|v| m.positions[v as usize].z);
        z[0].max(z[1]).max(z[2]) - z[0].min(z[1]).min(z[2])
    };
    let drop = m.tris.iter().position(|t| span(t) > 1.0).unwrap();
    let mut tris = m.tris.clone();
    tris.remove(drop);
    let open = IndexedMesh::new(m.positions.clone(), tris).unwrap();
    let r = report(open, &Transform::IDENTITY);
    assert!(r.approximate());
}

// ---- budget: 1 M triangles at 0.2 mm layers as a cancellable job --------------------------------

fn timed_job(
    jobs: &JobSystem,
    mesh: Arc<IndexedMesh>,
    t: Transform,
    o: PrintabilityOpts,
) -> (PrintabilityReport, Duration) {
    let start = Instant::now();
    let h = jobs.spawn_fn(
        "Printability",
        SpawnOptions::default(),
        move |ctx| -> Result<PrintabilityReport, AmError> {
            let s = MeshSpatial::build(mesh, &BvhOpts::default(), ctx)?;
            check_printability(&s, &t, &o, None, None, ctx)
        },
    );
    let r = h.wait_blocking().unwrap();
    (r, start.elapsed())
}

#[test]
fn timing_printability_1m_tris_at_02mm_layers_is_a_cancellable_job() {
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let sphere = benchmark_sphere(BenchSize::M1, 7);
    let tris = sphere.tris.len();
    // The benchmark sphere (≈ 21 mm tall, ≈ 105 layers) and the same mesh scaled ×5 (≈ 106 mm,
    // ≈ 530 layers: a tall print).
    let mut tall = sphere.clone();
    for p in &mut tall.positions {
        *p *= 5.0;
    }
    for (name, m) in [("sphere 1M", sphere), ("sphere 1M ×5", tall)] {
        let m = Arc::new(m);
        let t = on_plate(&m, 23.0);
        let (r, wall) = timed_job(&jobs, Arc::clone(&m), t, opts());
        eprintln!(
            "{name}: {tris} tris, {} layers, total {:.2} s (thickness {:.2} s, slice {:.2} s, layers {:.2} s), raster {:.3} mm, islands {}, bridges {}, small {}",
            r.layer_count,
            wall.as_secs_f64(),
            r.timings[0].as_secs_f64(),
            r.timings[1].as_secs_f64(),
            r.timings[2].as_secs_f64(),
            r.raster,
            r.islands.len(),
            r.bridges.len(),
            r.small_features.len()
        );
        assert!(r.layer_count >= 100);
        assert!(!r.approximate());
        if strict_timing() {
            assert!(wall < Duration::from_secs(10), "{name}: {wall:?}");
        }
    }
    // Cancel: the job stops soon after the request.
    let m = Arc::new(benchmark_sphere(BenchSize::M1, 7));
    let t = on_plate(&m, 0.0);
    let o = opts();
    let h = jobs.spawn_fn(
        "Printability",
        SpawnOptions::default(),
        move |ctx| -> Result<PrintabilityReport, AmError> {
            let s = MeshSpatial::build(m, &BvhOpts::default(), ctx)?;
            check_printability(&s, &t, &o, None, None, ctx)
        },
    );
    std::thread::sleep(Duration::from_millis(150));
    let asked = Instant::now();
    h.cancel();
    let res = h.wait_blocking();
    let latency = asked.elapsed();
    eprintln!("cancel latency {:.1} ms", latency.as_secs_f64() * 1e3);
    assert!(matches!(res, Err(amg_jobs::JobError::Cancelled)), "{res:?}");
    if strict_timing() {
        assert!(latency < Duration::from_millis(500), "{latency:?}");
    }
}
