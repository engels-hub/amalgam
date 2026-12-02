//! AM-15 resin printability (S16): suction cups, trapped resin and enclosed cavities with
//! drain-hole suggestions, the per-layer cross-section area, islands at the pixel grid, the
//! Resin orientation terms, determinism, cancel and the 1 M-triangle budget as a job.
//!
//! Timings are printed always and asserted only under `AMG_STRICT_TIMING=1` (shared machine).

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
#[path = "resin_shapes/mod.rs"]
mod resin_shapes;

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_am::AmError;
use amg_am::machine::{Machine, MachineKey, MachineLibrary};
use amg_am::place::{Placement, ZMode, effective_transform};
use amg_am::resin::{
    RESIN_PRESET_WEIGHTS, ResinOpts, ResinReport, check_mesh_resin, check_resin,
    resin_orientation_terms,
};
use amg_core::Transform;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig, SpawnOptions};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use overhang_shapes::box_union;
use resin_shapes::{concat, cup, cylinder, flip, hollow_sphere, polygon_area};
use serde::Deserialize;

const MARS: &str = "builtin:elegoo/mars-3-pro";
const SEGS: usize = 256;

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

fn mars() -> Machine {
    MachineLibrary::builtin()
        .get(&MachineKey(MARS.to_owned()))
        .cloned()
        .expect("Mars 3 Pro")
}

fn opts() -> ResinOpts {
    ResinOpts::for_machine(&mars())
}

fn rotation(orient: &str) -> DQuat {
    match orient {
        "up" => DQuat::IDENTITY,
        "down" => DQuat::from_rotation_x(PI),
        "side" => DQuat::from_rotation_x(FRAC_PI_2),
        o => panic!("orient {o}"),
    }
}

fn placed(m: &IndexedMesh, orient: &str, elevation: f64) -> Transform {
    effective_transform(
        m,
        &Placement {
            rotation: rotation(orient),
            xy: DVec2::new(70.0, 45.0),
            z: ZMode::OnPlate { elevation },
        },
    )
}

fn check(m: IndexedMesh, t: &Transform) -> ResinReport {
    check_mesh_resin(Arc::new(m), t, &opts(), &JobCtx::detached()).unwrap()
}

fn rel(got: f64, want: f64) -> f64 {
    (got - want).abs() / want
}

fn the_cup() -> IndexedMesh {
    cup(12.0, 10.0, 20.0, 2.0, SEGS)
}

/// Cavity of the cup, exact for the tessellation (the Done-when compares with π r² h).
fn cup_cavity() -> f64 {
    PI * 100.0 * 18.0
}

// ---- Done-when 1: an upside-down cup is reported with its volume within 2 % ----------------------

#[test]
fn an_upside_down_cup_is_trapped_resin_with_its_volume_within_2_percent() {
    let want = cup_cavity();
    // Elevated on supports (the resin default, 5 mm): open towards the plate, the resin in it
    // cannot drain while the part hangs from the plate.
    let m = the_cup();
    let t = placed(&m, "down", 5.0);
    let r = check(m.clone(), &t);
    eprintln!(
        "cup down, elevated: trapped {:?}, suction {:?}, cavities {}, grid {:?}",
        r.trapped.iter().map(|c| c.volume).collect::<Vec<_>>(),
        r.suction_cups.iter().map(|c| c.volume).collect::<Vec<_>>(),
        r.cavities.len(),
        r.grid
    );
    assert!(!r.on_plate);
    assert_eq!(r.trapped.len(), 1, "{:?}", r.trapped);
    let e = rel(r.trapped[0].volume, want);
    assert!(e < 0.02, "trapped {} vs {want}: {e}", r.trapped[0].volume);
    // The pocket spans the cavity: from the rim (z = 5) to under the floor (z = 23).
    let (lo, hi) = r.trapped[0].z_range;
    assert!((lo - 5.0).abs() <= 2.0 * r.layer_height, "{lo}");
    assert!((hi - 23.0).abs() <= 2.0 * r.layer_height, "{hi}");
    assert!((r.trapped[0].position.truncate() - DVec2::new(70.0, 45.0)).length() < 0.1);
    assert!(r.suction_cups.is_empty(), "open below: no seal");
    assert!(r.cavities.is_empty());
    assert!(!r.faces.trapped.is_empty());
    // Every highlighted face is on the inside of the cup (radius ≤ 10 or the floor's inside).
    for &f in &r.faces.trapped {
        let c = m.tris[f as usize]
            .iter()
            .map(|&v| m.positions[v as usize])
            .sum::<DVec3>()
            / 3.0;
        assert!(
            c.truncate().length() <= 10.0 + 1e-6 && c.z >= 2.0 - 1e-6,
            "{c}"
        );
    }

    // On the plate: the plate seals it while the walls print, so it is also a suction cup.
    let t = placed(&m, "down", 0.0);
    let r = check(m.clone(), &t);
    assert!(r.on_plate);
    assert_eq!(r.trapped.len(), 1);
    assert!(rel(r.trapped[0].volume, want) < 0.02);
    assert_eq!(r.suction_cups.len(), 1, "{:?}", r.suction_cups);
    let c = &r.suction_cups[0];
    assert!(rel(c.volume, want) < 0.02, "{}", c.volume);
    // Peak sealed area: the cavity's cross-section π r_in² (raster).
    assert!(rel(c.peak_area, PI * 100.0) < 0.01, "{}", c.peak_area);
    assert_eq!(c.layers.0, 0);

    // Upright (open towards the vat film): the PreForm cup, sealed by its floor; it drains.
    let t = placed(&m, "up", 5.0);
    let r = check(m.clone(), &t);
    assert!(r.trapped.is_empty(), "{:?}", r.trapped);
    assert_eq!(r.suction_cups.len(), 1);
    assert!(rel(r.suction_cups[0].volume, want) < 0.02);
    // Sideways: neither.
    let t = placed(&m, "side", 5.0);
    let r = check(m, &t);
    assert!(r.trapped.is_empty() && r.suction_cups.is_empty() && r.cavities.is_empty());
}

// ---- Done-when 2: a hollow sphere has one cavity and a hole at its lowest point ------------------

#[test]
fn a_hollow_sphere_has_one_enclosed_cavity_and_a_drain_hole_at_its_lowest_point() {
    let m = hollow_sphere(10.0, 8.0, 128, SEGS);
    let t = placed(&m, "up", 5.0);
    let r = check(m.clone(), &t);
    assert_eq!(r.cavities.len(), 1, "{:?}", r.cavities);
    let c = &r.cavities[0];
    let want = 4.0 / 3.0 * PI * 512.0;
    assert!(rel(c.volume, want) < 0.02, "{} vs {want}", c.volume);
    // Centre at (70, 45, 15): the inner shell's lowest point is (70, 45, 7).
    let lowest = DVec3::new(70.0, 45.0, 7.0);
    let d = c.drain.as_ref().expect("a drain suggestion");
    eprintln!(
        "hollow sphere: cavity {:.1} mm³, lowest {:?}, drain {d:?}, vent {:?}",
        c.volume, c.lowest, c.vent
    );
    assert!((c.lowest - lowest).length() < 0.05, "{:?}", c.lowest);
    assert!((d.position - lowest).length() < 0.05, "{:?}", d.position);
    assert_eq!(
        d.direction,
        DVec3::NEG_Z,
        "straight down, towards the plate"
    );
    assert!((d.wall - 2.0).abs() < 0.01, "{}", d.wall);
    assert_eq!(d.diameter, opts().drain_diameter);
    // A vent at the top.
    let v = c.vent.as_ref().expect("a vent");
    assert!((v.position - DVec3::new(70.0, 45.0, 23.0)).length() < 0.05);
    assert_eq!(v.direction, DVec3::Z);
    // The inner shell is highlighted, the outer is not.
    assert!(!r.faces.cavity.is_empty());
    for &f in &r.faces.cavity {
        let p = m.positions[m.tris[f as usize][0] as usize];
        assert!(p.length() < 8.0 + 1e-6, "{p}");
    }
    // While it prints, the cavity is sealed below: a suction cup of the same volume.
    assert_eq!(r.suction_cups.len(), 1);
    assert!(rel(r.suction_cups[0].volume, want) < 0.02);
    assert!(r.trapped.is_empty());

    // On the plate the hole cannot go down (the plate): it goes sideways near the bottom.
    let t = placed(&m, "up", 0.0);
    let r = check(m, &t);
    assert_eq!(r.cavities.len(), 1);
    let d = r.cavities[0].drain.as_ref().expect("a sideways drain");
    assert_eq!(d.direction.z, 0.0);
    assert!(
        d.position.z < 2.0 + 0.5 * d.diameter + 0.1,
        "{:?}",
        d.position
    );
}

#[test]
fn a_drained_hollow_sphere_has_no_cavity_and_no_suction() {
    // The same hollow sphere with a 3 mm hole through the bottom (a hollow cylinder plug cut
    // as a box union is not available for spheres, so model the drained part as a hollow box).
    let outer = box_union(&[(DVec3::ZERO, DVec3::splat(20.0))]);
    let inner = box_union(&[(DVec3::splat(2.0), DVec3::splat(18.0))]);
    let closed = concat(&[outer, flip(&inner)]);
    let t = placed(&closed, "up", 5.0);
    let r = check(closed, &t);
    assert_eq!(r.cavities.len(), 1);
    assert!(rel(r.cavities[0].volume, 16.0f64.powi(3)) < 0.02);
    // Drilled: the bottom wall has a 3 × 3 mm hole at the lowest point.
    let mut boxes = vec![
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(20.0, 20.0, 2.0)),
        (DVec3::new(0.0, 0.0, 18.0), DVec3::new(20.0, 20.0, 20.0)),
        (DVec3::new(0.0, 0.0, 2.0), DVec3::new(2.0, 20.0, 18.0)),
        (DVec3::new(18.0, 0.0, 2.0), DVec3::new(20.0, 20.0, 18.0)),
        (DVec3::new(2.0, 0.0, 2.0), DVec3::new(18.0, 2.0, 18.0)),
        (DVec3::new(2.0, 18.0, 2.0), DVec3::new(18.0, 20.0, 18.0)),
    ];
    // Replace the bottom slab by four slabs around a 3 × 3 hole at (8.5..11.5)².
    boxes[0] = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(8.5, 20.0, 2.0));
    boxes.push((DVec3::new(11.5, 0.0, 0.0), DVec3::new(20.0, 20.0, 2.0)));
    boxes.push((DVec3::new(8.5, 0.0, 0.0), DVec3::new(11.5, 8.5, 2.0)));
    boxes.push((DVec3::new(8.5, 11.5, 0.0), DVec3::new(11.5, 20.0, 2.0)));
    let drained = box_union(&boxes);
    let t = placed(&drained, "up", 5.0);
    let r = check(drained, &t);
    assert!(r.cavities.is_empty(), "{:?}", r.cavities);
    assert!(
        r.suction_cups.is_empty(),
        "the hole vents the cavity: {:?}",
        r.suction_cups
    );
    // Hanging from the plate, the opening faces the plate: the resin inside is trapped (it
    // drains once the part is off the plate and turned).
    assert_eq!(r.trapped.len(), 1);
}

// ---- Done-when 3: cross-section of a 20 mm cylinder = π·10² ± 0.5 % per layer -----------------

#[test]
fn the_cross_section_of_a_20mm_cylinder_is_pi_r2_within_half_a_percent_on_every_layer() {
    let m = cylinder(10.0, 0.0, 20.0, 512);
    let want = PI * 100.0;
    for (orient, elevation) in [("up", 5.0), ("up", 0.0)] {
        let t = placed(&m, orient, elevation);
        let r = check(m.clone(), &t);
        assert_eq!(r.layers.len(), 400, "20 mm at 0.05 mm");
        let worst = r
            .layers
            .iter()
            .map(|l| rel(l.area, want))
            .fold(0.0, f64::max);
        eprintln!(
            "cylinder r 10: {} layers, worst {:.4} % (tessellation {:.4} %), peak {:.3} at layer {:?}",
            r.layers.len(),
            worst * 100.0,
            rel(polygon_area(10.0, 512), want) * 100.0,
            r.peak_area(),
            r.peak.as_ref().map(|p| p.layer)
        );
        assert!(worst < 0.005, "{worst}");
        let p = r.peak.as_ref().unwrap();
        assert!(rel(p.area, want) < 0.005);
        assert_eq!(p.loops.len(), 1);
        // The layers stack from the item's lowest point.
        assert!((r.layers[0].z - elevation).abs() < 1e-9);
        assert!(r.layers.iter().all(|l| l.sealed_area == 0.0));
    }
}

#[test]
fn the_peak_is_the_widest_layer() {
    // A cylinder of r 5 on a disc of r 15 (2 mm), elevated: the disc layers are the peak.
    let m = concat(&[
        cylinder(15.0, 0.0, 2.0, SEGS),
        cylinder(5.0, 2.0, 12.0, SEGS),
    ]);
    let t = placed(&m, "up", 5.0);
    let r = check(m, &t);
    let p = r.peak.as_ref().unwrap();
    assert!(p.layer < 40, "{}", p.layer);
    assert!(rel(p.area, PI * 225.0) < 0.005, "{}", p.area);
    // Upside down: the disc is at the top.
    let m = concat(&[
        cylinder(15.0, 0.0, 2.0, SEGS),
        cylinder(5.0, 2.0, 12.0, SEGS),
    ]);
    let t = placed(&m, "down", 5.0);
    let r = check(m, &t);
    assert!(r.peak.as_ref().unwrap().layer >= 200);
}

// ---- islands at the pixel grid -------------------------------------------------------------------

#[test]
fn islands_count_their_pixels_and_tiny_ones_are_too_small() {
    // A base on the plate, a 1 mm block floating at z = 5 and a 0.03 mm sliver at z = 5.
    let m = box_union(&[
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(10.0, 10.0, 2.0)),
        (DVec3::new(20.0, 0.0, 5.0), DVec3::new(21.0, 1.0, 6.0)),
        (DVec3::new(30.0, 0.0, 5.0), DVec3::new(30.03, 0.03, 6.0)),
    ]);
    let t = placed(&m, "up", 0.0);
    let r = check(m, &t);
    let o = opts();
    assert_eq!(
        o.min_island_pixels, 4,
        "Mars: min feature 0.07 mm = 2 × 2 px"
    );
    assert_eq!(r.islands.len(), 2, "{:?}", r.islands);
    let big = r.islands.iter().find(|i| i.area > 0.5).unwrap();
    let tiny = r.islands.iter().find(|i| i.area < 0.01).unwrap();
    assert_eq!(big.layer, tiny.layer);
    assert_eq!(big.layer, 100, "z = 5 at 0.05 mm layers");
    // 1 mm / 0.035 mm ≈ 28.6 pixel centres per side: 28 or 29.
    assert!((28 * 28..=29 * 29).contains(&big.pixels), "{}", big.pixels);
    assert!(!big.too_small);
    assert!(tiny.pixels <= 1 && tiny.too_small, "{tiny:?}");
    assert_eq!(r.small_islands().count(), 1);
    // Elevated, layer 0 of the base is an island too (it rests on supports).
    let m = box_union(&[(DVec3::ZERO, DVec3::new(10.0, 10.0, 2.0))]);
    let t = placed(&m, "up", 5.0);
    let r = check(m, &t);
    assert_eq!(r.islands.len(), 1);
    assert_eq!(r.islands[0].layer, 0);
    assert!((r.islands[0].pixels as f64 - 100.0 / 0.035f64.powi(2)).abs() < 600.0);
}

// ---- golden cases ----------------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
struct GoldenCase {
    name: String,
    cup: Option<[f64; 4]>,
    hollow_sphere: Option<[f64; 2]>,
    cylinder: Option<[f64; 2]>,
    orient: String,
    elevation: f64,
    suction: Option<f64>,
    trapped: f64,
    cavity: f64,
    tol: f64,
    scale: f64,
}

#[derive(Debug, Deserialize)]
struct GoldenFile {
    case: Vec<GoldenCase>,
}

#[test]
fn golden_resin_cases() {
    let path = amg_testkit::golden_dir()
        .join("am")
        .join("resin_cases.toml");
    let text = std::fs::read_to_string(path).unwrap();
    let file: GoldenFile = toml::from_str(&text).unwrap();
    assert!(file.case.len() >= 6);
    for c in &file.case {
        let m = if let Some([ro, ri, h, f]) = c.cup {
            cup(ro, ri, h, f, SEGS)
        } else if let Some([ro, ri]) = c.hollow_sphere {
            hollow_sphere(ro, ri, 128, SEGS)
        } else if let Some([r, h]) = c.cylinder {
            cylinder(r, 0.0, h, SEGS)
        } else {
            panic!("{}: no shape", c.name);
        };
        let t = placed(&m, &c.orient, c.elevation);
        let r = check(m, &t);
        let near = |got: f64, want: f64, what: &str| {
            if want == 0.0 {
                assert!(got < 0.005 * c.scale, "{}: {what} {got}", c.name);
            } else {
                assert!(rel(got, want) < c.tol, "{}: {what} {got} vs {want}", c.name);
            }
        };
        if let Some(s) = c.suction {
            near(r.suction_volume(), s, "suction");
        }
        near(r.trapped_volume(), c.trapped, "trapped");
        near(
            r.cavities.iter().map(|v| v.volume).sum(),
            c.cavity,
            "cavity",
        );
        assert!(!r.approximate(), "{}", c.name);
        eprintln!(
            "{}: suction {:.1}, trapped {:.1}, cavity {:.1}, peak {:.1} mm²",
            c.name,
            r.suction_volume(),
            r.trapped_volume(),
            r.cavities.iter().map(|v| v.volume).sum::<f64>(),
            r.peak_area()
        );
    }
}

// ---- Done-when 4: results feed the Resin orientation preset -----------------------------------------

#[test]
fn the_resin_terms_prefer_the_orientation_without_cups() {
    let m = Arc::new(the_cup());
    let s = MeshSpatial::build(Arc::clone(&m), &BvhOpts::default(), &JobCtx::detached()).unwrap();
    let o = opts();
    let ctx = JobCtx::detached();
    let score = |orient: &str, elevation: f64| {
        let terms = resin_orientation_terms(&s, rotation(orient), elevation, &o, &ctx).unwrap();
        (terms, terms.score(&RESIN_PRESET_WEIGHTS))
    };
    let (up, s_up) = score("up", 5.0);
    let (down, s_down) = score("down", 5.0);
    let (side, s_side) = score("side", 5.0);
    eprintln!(
        "resin terms: up {up:?} = {s_up:.3}; down {down:?} = {s_down:.3}; side {side:?} = {s_side:.3}"
    );
    assert!(up.suction > 1.0 && up.trapped < 0.01, "{up:?}");
    assert!(down.trapped > 1.0 && down.suction < 0.01, "{down:?}");
    assert!(side.suction < 0.01 && side.trapped < 0.01, "{side:?}");
    assert!(s_side < s_up && s_side < s_down);
    // The peel term follows the largest section: the 24 mm floor disc upright, at most a
    // 24 × 20 chord band sideways.
    assert!(side.peel < up.peel);
    assert_eq!(up.cavities, 0);
    // A hollow part keeps its cavity in every orientation.
    let h = Arc::new(hollow_sphere(10.0, 8.0, 64, 128));
    let s = MeshSpatial::build(Arc::clone(&h), &BvhOpts::default(), &JobCtx::detached()).unwrap();
    let t = resin_orientation_terms(&s, rotation("side"), 5.0, &o, &ctx).unwrap();
    assert_eq!(t.cavities, 1);
}

// ---- determinism, options, cancel ------------------------------------------------------------------

fn summary(r: &ResinReport) -> String {
    format!(
        "{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}",
        r.layers, r.peak, r.suction_cups, r.trapped, r.cavities, r.islands, r.faces, r.grid
    )
}

#[test]
fn results_are_identical_across_thread_counts() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        pool.install(|| {
            let m = concat(&[
                hollow_sphere(10.0, 8.0, 48, 96),
                translated(&cup(6.0, 5.0, 8.0, 1.0, 96), DVec3::new(30.0, 0.0, 0.0)),
            ]);
            let t = placed(&m, "down", 0.0);
            summary(&check(m, &t))
        })
    };
    let a = run(1);
    let b = run(4);
    assert_eq!(a, b);
    assert_eq!(a, run(4));
}

fn translated(m: &IndexedMesh, d: DVec3) -> IndexedMesh {
    IndexedMesh::new(m.positions.iter().map(|p| *p + d).collect(), m.tris.clone()).unwrap()
}

#[test]
fn invalid_options_cancel_and_empty_input() {
    let m = Arc::new(the_cup());
    let ctx = JobCtx::detached();
    let mut o = opts();
    o.layer_height = 0.0;
    assert!(matches!(
        check_mesh_resin(Arc::clone(&m), &Transform::IDENTITY, &o, &ctx),
        Err(AmError::InvalidOption(_))
    ));
    let mut o = opts();
    o.pixel_size.x = f64::NAN;
    assert!(matches!(
        check_mesh_resin(Arc::clone(&m), &Transform::IDENTITY, &o, &ctx),
        Err(AmError::InvalidOption(_))
    ));
    let s = MeshSpatial::build(Arc::clone(&m), &BvhOpts::default(), &ctx).unwrap();
    let token = CancelToken::new();
    token.cancel();
    assert!(matches!(
        check_resin(
            &s,
            &Transform::IDENTITY,
            &opts(),
            &JobCtx::with_token(token)
        ),
        Err(AmError::Cancelled)
    ));
    // Non-resin machines get resin defaults.
    let ke = MachineLibrary::builtin()
        .get(&MachineKey("builtin:creality/ender-3-v3-ke".to_owned()))
        .cloned()
        .unwrap();
    let o = ResinOpts::for_machine(&ke);
    assert_eq!(o.layer_height, 0.05);
    assert!(o.min_island_pixels >= 1);
}

// ---- budget: 1 M triangles at 0.05 mm layers < 15 s as a cancellable job -------------------------

fn timed_job(jobs: &JobSystem, mesh: Arc<IndexedMesh>, t: Transform) -> (ResinReport, Duration) {
    let start = Instant::now();
    let o = opts();
    let h = jobs.spawn_fn(
        "Resin check",
        SpawnOptions::default(),
        move |ctx| -> Result<ResinReport, AmError> {
            let s = MeshSpatial::build(mesh, &BvhOpts::default(), ctx)?;
            check_resin(&s, &t, &o, ctx)
        },
    );
    let r = h.wait_blocking().unwrap();
    (r, start.elapsed())
}

#[test]
fn timing_resin_1m_tris_at_005mm_layers_is_a_cancellable_job() {
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let sphere = benchmark_sphere(BenchSize::M1, 7);
    let tris = sphere.tris.len();
    // The benchmark sphere (≈ 21 mm, ≈ 420 layers), the same ×5 (≈ 106 mm, ≈ 2 100 layers) and a
    // hollowed one (outer + inward copy at 0.8: one cavity, suction, a drain suggestion).
    let mut tall = sphere.clone();
    for p in &mut tall.positions {
        *p *= 5.0;
    }
    let half = benchmark_sphere(BenchSize::M1, 7);
    let c = {
        let b = half.aabb();
        (b.min + b.max) * 0.5
    };
    let mut inner = half.clone();
    for p in &mut inner.positions {
        *p = c + (*p - c) * 0.8;
    }
    let hollow = concat(&[half, flip(&inner)]);
    let htris = hollow.tris.len();
    for (name, m, ntris) in [
        ("sphere 1M", sphere, tris),
        ("sphere 1M ×5", tall, tris),
        ("hollow sphere 2M", hollow, htris),
    ] {
        let m = Arc::new(m);
        let t = placed(&m, "up", 5.0);
        let (r, wall) = timed_job(&jobs, Arc::clone(&m), t);
        eprintln!(
            "{name}: {ntris} tris, {} layers, total {:.2} s (slice {:.2} s, grid+floods {:.2} s, islands+drains {:.2} s), cell {:.3} mm, grid {}×{}×{} ({} spans), peak {:.1} mm² at layer {:?}, cups {}, trapped {}, cavities {}, islands {}",
            r.layers.len(),
            wall.as_secs_f64(),
            r.timings[0].as_secs_f64(),
            r.timings[1].as_secs_f64(),
            r.timings[2].as_secs_f64(),
            r.grid.cell,
            r.grid.size[0],
            r.grid.size[1],
            r.grid.layers,
            r.grid.spans,
            r.peak_area(),
            r.peak.as_ref().map(|p| p.layer),
            r.suction_cups.len(),
            r.trapped.len(),
            r.cavities.len(),
            r.islands.len()
        );
        assert!(r.layers.len() >= 400);
        assert!(!r.approximate());
        if name.starts_with("hollow") {
            assert_eq!(r.cavities.len(), 1);
            assert!(r.cavities[0].drain.is_some());
        }
        if strict_timing() && ntris <= 1_100_000 {
            assert!(wall < Duration::from_secs(15), "{name}: {wall:?}");
        }
    }
    // Cancel: the job stops soon after the request (the tall sphere, cancelled once it is
    // slicing).
    let mut m = benchmark_sphere(BenchSize::M1, 7);
    for p in &mut m.positions {
        *p *= 5.0;
    }
    let m = Arc::new(m);
    let t = placed(&m, "up", 5.0);
    let o = opts();
    let h = jobs.spawn_fn(
        "Resin check",
        SpawnOptions::default(),
        move |ctx| -> Result<ResinReport, AmError> {
            let s = MeshSpatial::build(m, &BvhOpts::default(), ctx)?;
            check_resin(&s, &t, &o, ctx)
        },
    );
    let wait = Instant::now();
    while h.progress().fraction < 0.05 && wait.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(2));
    }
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
