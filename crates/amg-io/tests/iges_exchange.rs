//! IO-07: IGES import/export through `amg_io::brep` (bodies only; needs `--features occt`).
//!
//! - Done-when 1: the five public IGES samples in `testdata/io/iges/` (OCCT, TiGL and
//!   pythonocc-core files, see the folder README) and the three BREP-13 fixtures in
//!   `testdata/brep/iges/` sniff as IGES and import with the bodies, names and colours of the
//!   `ForeignModel` BREP-13 reads; every body passes BRepCheck after healing, and the health
//!   report lists what healing fixed (`public_iges_samples_import_with_healthy_bodies`,
//!   `brep13_iges_fixtures_import_with_names_and_colours`).
//! - Done-when 2: export → import keeps the volume of the 10 golden solids within 1e-6
//!   relative (the eight closed S02 `testdata/brep` solids plus the IO-09 blind hole and
//!   Steinmetz solid), with the solid and face counts in `tests/golden/io/iges_round_trip.toml`
//!   (`golden_solids_round_trip_through_iges`); assemblies are flattened into placed bodies
//!   (`assemblies_flatten_into_placed_bodies`).
//! - The import runs as a job with monotone progress and stops on cancel
//!   (`iges_import_reports_progress_and_cancels`); exports are atomic.
#![cfg(feature = "occt")]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    clippy::print_stderr,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    reason = "test code"
)]

mod step_common;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_brep::io::read_iges;
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, ImportOpts, KernelConfig, OcctKernel, Shape, SubKind, Transform,
    Vec3,
};
use amg_core::units::LengthUnit;
use amg_core::{Dir3, Plane, Point3};
use amg_io::brep::{
    BrepContent, BrepImportOptions, BrepNode, BrepObject, BrepScene, export_iges, import_iges,
    import_iges_with, import_step,
};
use amg_io::{Format, IoError, IoWarning};
use amg_jobs::{JobCtx, JobError, JobSystem, JobSystemConfig, SpawnOptions};
use step_common::{assert_matches_foreign, is_lfs_pointer, require_testdata, strict_timing, tmp};

/// The public samples of `testdata/io/iges/` (source and licence in its README).
const SAMPLES: [&str; 5] = [
    "bearing.iges",
    "hammer.iges",
    "example_45_faces.iges",
    "D150WithGuides_wing.igs",
    "D150WithGuides_fuselage.igs",
];

/// The BREP-13 IGES fixtures of `testdata/brep/iges/` (written by OCCT, with names/colours).
const FIXTURES: [&str; 3] = [
    "box_iges.igs",
    "coloured_cylinder.igs",
    "filleted_box_iges.igs",
];

/// The closed S02 fixtures that are golden solids (IO-09's set), then the built ones.
const BREP_SOLIDS: [&str; 8] = [
    "box",
    "cylinder",
    "cone",
    "sphere",
    "torus",
    "filleted_box",
    "located_compound",
    "cylinder_mirrored",
];

/// Done-when 2: relative volume bound of the IGES round trip.
const VOLUME_REL: f64 = 1e-6;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig::default())
}

/// A checked-in file, `None` (skip) for an un-fetched LFS pointer unless
/// `AMG_REQUIRE_TESTDATA=1`.
fn data(rel: &str) -> Option<PathBuf> {
    let p = amg_testkit::testdata_dir().join(rel);
    assert!(p.exists(), "{} is missing", p.display());
    if is_lfs_pointer(&p) {
        assert!(
            !require_testdata(),
            "{} is not fetched (git lfs pull)",
            p.display()
        );
        eprintln!("SKIP: {} is an un-fetched git-LFS pointer", p.display());
        return None;
    }
    Some(p)
}

fn sniffed(p: &Path) -> Option<Format> {
    let bytes = std::fs::read(p).unwrap();
    Format::sniff(&bytes[..bytes.len().min(4096)], bytes.len() as u64)
}

fn faces(s: &Shape) -> u32 {
    if s.is_null() {
        0
    } else {
        s.count(SubKind::Face)
    }
}

/// Done-when 1 for one file: IGES by content, no assemblies (every root a part), the scene
/// equals BREP-13's `ForeignModel`, every body passes BRepCheck after healing, failures (none
/// expected) are in the health report and the warnings.
fn check_import(path: &Path) -> (amg_io::brep::BrepImport, f64) {
    let what = path.file_name().unwrap().to_string_lossy().into_owned();
    assert_eq!(sniffed(path), Some(Format::Iges), "{what}: sniff");
    let started = Instant::now();
    let imported = import_iges_with(path, &BrepImportOptions::default(), &ctx())
        .unwrap_or_else(|e| panic!("{what}: {e}"));
    let seconds = started.elapsed().as_secs_f64();
    let model = read_iges(path, &ImportOpts::default(), &ctx()).unwrap();
    assert_matches_foreign(&imported.scene, &model, &what);
    let s = &imported.scene;
    assert!(!s.objects.is_empty(), "{what}: no bodies");
    assert!(!s.has_assemblies(), "{what}: IGES has no assemblies");
    assert!(
        s.roots
            .iter()
            .all(|r| matches!(r.content, BrepContent::Shape(_))),
        "{what}: every root is a body"
    );
    assert_eq!(imported.report.format, Some(Format::Iges));
    assert_eq!(imported.report.applied_unit, Some(LengthUnit::Millimetre));
    assert!(imported.report.declared_unit.is_some(), "{what}: unit");
    let h = &imported.health;
    assert_eq!(h.shapes.len(), s.objects.len());
    // The report lists every failure as a warning, whatever the count.
    let invalid = imported
        .report
        .warnings
        .iter()
        .filter(|w| matches!(w, IoWarning::ShapeInvalid { .. }))
        .count();
    assert_eq!(invalid, h.failed().count(), "{what}: failures listed");
    for sh in &h.shapes {
        assert!(sh.heal_error.is_none(), "{what}: {sh:?}");
        if sh.faces > 0 {
            assert_eq!(sh.valid, Some(true), "{what}: fails BRepCheck: {sh:?}");
        }
    }
    assert!(
        h.all_valid(),
        "{what}: {:?}",
        h.failed().collect::<Vec<_>>()
    );
    (imported, seconds)
}

fn describe(imported: &amg_io::brep::BrepImport) -> String {
    let s = &imported.scene;
    let h = &imported.health;
    let solids: u32 = h.shapes.iter().map(|x| x.solids).sum();
    let faces: u32 = h.shapes.iter().map(|x| x.faces).sum();
    let valid = h.shapes.iter().filter(|x| x.valid == Some(true)).count();
    let named = s.objects.iter().filter(|o| o.name.is_some()).count();
    let coloured = s.objects.iter().filter(|o| o.color.is_some()).count();
    format!(
        "{} bodies ({} instances), {solids} solids, {faces} faces, {valid} pass BRepCheck, \
         healing fixed {} bodies ({} fixes), {} failed; {named} named, {coloured} coloured; \
         unit {:?}",
        s.objects.len(),
        s.instances().len(),
        h.fixed().count(),
        h.shapes.iter().map(|x| x.fixes).sum::<u32>(),
        h.failed().count(),
        imported.report.declared_unit,
    )
}

// ---------------------------------------------------------------- Done-when 1

#[test]
fn public_iges_samples_import_with_healthy_bodies() {
    let mut total = 0;
    for name in SAMPLES {
        let Some(path) = data(&format!("io/iges/{name}")) else {
            continue;
        };
        let (imported, seconds) = check_import(&path);
        println!(
            "IO-07 DW1 {name} ({} bytes): {}; {seconds:.2} s",
            imported.report.bytes,
            describe(&imported)
        );
        total += 1;
    }
    println!("IO-07 DW1: {total} public samples imported");
}

#[test]
fn brep13_iges_fixtures_import_with_names_and_colours() {
    for name in FIXTURES {
        let Some(path) = data(&format!("brep/iges/{name}")) else {
            continue;
        };
        let (imported, seconds) = check_import(&path);
        let solids: u32 = imported.health.shapes.iter().map(|x| x.solids).sum();
        assert!(solids > 0, "{name}: solids");
        println!(
            "IO-07 DW1 fixture {name}: {}; {seconds:.2} s",
            describe(&imported)
        );
    }
}

// ---------------------------------------------------------------- Done-when 2

fn frame(origin: Point3, normal: Vec3, x: Vec3) -> Plane {
    Plane {
        origin,
        x: Dir3::new_unchecked(x),
        y: Dir3::new_unchecked(normal.cross(x)),
        normal: Dir3::new_unchecked(normal),
    }
}

fn boolean(op: BoolOp, a: Shape, b: Shape) -> Shape {
    kernel()
        .boolean(op, &[a], &[b], &BoolOpts::default(), &ctx())
        .unwrap()
        .shape
}

/// IO-09's box with a blind hole (plane and cylinder faces, one boolean).
fn blind_hole() -> Shape {
    let k = kernel();
    let block = k
        .make_box(&Plane::XY, Vec3::new(20.0, 20.0, 10.0))
        .unwrap()
        .shape;
    let at = frame(Point3::new(10.0, 10.0, 4.0), Vec3::Z, Vec3::X);
    let hole = k
        .make_cylinder(&at, 5.0, 10.0, std::f64::consts::TAU)
        .unwrap()
        .shape;
    boolean(BoolOp::Cut, block, hole)
}

/// IO-09's common of two crossing cylinders.
fn steinmetz() -> Shape {
    let k = kernel();
    let z = frame(Point3::new(0.0, 0.0, -15.0), Vec3::Z, Vec3::X);
    let x = frame(Point3::new(-15.0, 0.0, 0.0), Vec3::X, Vec3::Y);
    let tau = std::f64::consts::TAU;
    let a = k.make_cylinder(&z, 6.0, 30.0, tau).unwrap().shape;
    let b = k.make_cylinder(&x, 6.0, 30.0, tau).unwrap().shape;
    boolean(BoolOp::Common, a, b)
}

/// The 10 golden solids; empty when the fixtures are un-fetched LFS pointers.
fn golden_solids() -> Vec<(&'static str, Shape)> {
    let mut out = Vec::new();
    for name in BREP_SOLIDS {
        let Some(path) = data(&format!("brep/{name}.brep")) else {
            return Vec::new();
        };
        let file = std::fs::File::open(&path).unwrap();
        out.push((
            name,
            Shape::read_text(std::io::BufReader::new(file)).unwrap(),
        ));
    }
    out.push(("blind_hole", blind_hole()));
    out.push(("steinmetz", steinmetz()));
    out
}

fn one_body(name: &str, shape: Shape) -> BrepScene {
    BrepScene {
        objects: vec![BrepObject {
            name: Some(name.to_owned()),
            shape,
            color: None,
            face_colors: Vec::new(),
        }],
        roots: vec![BrepNode {
            name: Some(name.to_owned()),
            transform: Transform::IDENTITY,
            color: None,
            content: BrepContent::Shape(0),
        }],
        ..BrepScene::default()
    }
}

/// Volume, solid and face count of every body of a scene, summed.
fn totals(s: &BrepScene) -> (f64, usize, u32) {
    let mut volume = 0.0;
    let mut solids = 0;
    let mut faces_n = 0;
    for (o, t, _) in s.instances() {
        let shape = s.objects[o as usize].shape.transformed(&t).unwrap();
        volume += shape.volume_adaptive(1e-12).unwrap_or(0.0);
        solids += shape.solids().len();
        faces_n += faces(&shape);
    }
    (volume, solids, faces_n)
}

/// The golden file: per solid the volume, solid and face counts after the round trip.
#[derive(Debug, Default, serde::Serialize, serde::Deserialize)]
struct Golden {
    solids: BTreeMap<String, GoldenSolid>,
}

#[derive(Debug, serde::Serialize, serde::Deserialize, PartialEq)]
struct GoldenSolid {
    volume: f64,
    solids: usize,
    faces: u32,
}

fn golden_path() -> PathBuf {
    amg_testkit::golden_dir().join("io/iges_round_trip.toml")
}

#[test]
fn golden_solids_round_trip_through_iges() {
    let solids = golden_solids();
    if solids.is_empty() {
        return;
    }
    assert_eq!(solids.len(), 10);
    let mut measured = Golden::default();
    let mut worst: f64 = 0.0;
    for (name, shape) in solids {
        let scene = one_body(name, shape);
        let (v0, s0, f0) = totals(&scene);
        let out = tmp(&format!("{name}.igs"));
        let report = export_iges(&scene, &out, &ctx()).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(report.bytes > 0 && report.files == vec![out.clone()]);
        assert_eq!(sniffed(&out), Some(Format::Iges), "{name}: sniff");
        let (back, report) = import_iges(&out, &ctx()).unwrap();
        assert_eq!(report.declared_unit, Some(LengthUnit::Millimetre));
        assert!(
            !report
                .warnings
                .iter()
                .any(|w| matches!(w, IoWarning::ShapeInvalid { .. })),
            "{name}: {:?}",
            report.warnings
        );
        let (v1, s1, f1) = totals(&back);
        let rel = (v1 - v0).abs() / v0.abs();
        worst = worst.max(rel);
        println!(
            "IO-07 DW2 {name}: volume {v0} -> {v1} ({rel:.2e} relative), solids {s0} -> {s1}, \
             faces {f0} -> {f1}, {} bytes",
            std::fs::metadata(&out).unwrap().len()
        );
        assert!(v0 > 0.0, "{name}: volume {v0}");
        assert!(rel <= VOLUME_REL, "{name}: volume {v0} vs {v1} ({rel:e})");
        assert_eq!(s1, s0, "{name}: solid count");
        assert_eq!(back.objects[0].name.as_deref(), Some(name), "{name}: name");
        // Bounding boxes agree to the round trip's precision too.
        let (a, b) = (scene.objects[0].shape.bbox(), back.objects[0].shape.bbox());
        let d = (a.min - b.min)
            .abs()
            .max_element()
            .max((a.max - b.max).abs().max_element());
        assert!(d <= 1e-3, "{name}: bbox differs by {d} mm");
        measured.solids.insert(
            name.to_owned(),
            GoldenSolid {
                volume: v1,
                solids: s1,
                faces: f1,
            },
        );
    }
    println!("IO-07 DW2: worst relative volume change {worst:.2e} (bound {VOLUME_REL:e})");
    let path = golden_path();
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        assert!(std::env::var_os("CI").is_none(), "no blessing on CI");
        let text = format!(
            "# Golden IGES round trips (IO-07, S12 Done-when 2): volume (mm³), solid and face \
             counts of each\n# golden solid after export_iges -> import_iges. Volumes are \
             compared to 1e-6 relative, counts\n# exactly. Written by `AMG_BLESS=1`.\n\n{}",
            toml::to_string(&measured).unwrap()
        );
        std::fs::write(&path, text).unwrap();
        return;
    }
    let want: Golden = toml::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    assert_eq!(
        want.solids.keys().collect::<Vec<_>>(),
        measured.solids.keys().collect::<Vec<_>>()
    );
    for (name, m) in &measured.solids {
        let g = &want.solids[name];
        assert_eq!(
            (m.solids, m.faces),
            (g.solids, g.faces),
            "{name}: golden counts"
        );
        assert!(
            (m.volume - g.volume).abs() <= VOLUME_REL * g.volume.abs(),
            "{name}: golden volume {} vs {}",
            g.volume,
            m.volume
        );
    }
}

/// IGES has no assemblies: the BREP-13 `bolt_pattern` STEP assembly is written as placed
/// bodies (one per instance) with the same world volume.
#[test]
fn assemblies_flatten_into_placed_bodies() {
    let Some(path) = amg_testkit::testdata("brep/step/bolt_pattern.step") else {
        return;
    };
    let (scene, _) = import_step(&path, &ctx()).unwrap();
    assert!(scene.has_assemblies());
    let instances = scene.instances().len();
    let out = tmp("bolt_pattern.igs");
    export_iges(&scene, &out, &ctx()).unwrap();
    let (back, _) = import_iges(&out, &ctx()).unwrap();
    assert!(!back.has_assemblies());
    assert_eq!(back.instances().len(), instances);
    let (v0, s0, f0) = totals(&scene);
    let (v1, s1, f1) = totals(&back);
    let rel = (v1 - v0).abs() / v0;
    println!(
        "IO-07 bolt_pattern: {instances} instances, volume {v0} -> {v1} ({rel:.2e}), solids \
         {s0} -> {s1}, faces {f0} -> {f1}"
    );
    assert!(rel <= VOLUME_REL, "{rel:e}");
    assert_eq!((s1, f1), (s0, f0));
}

#[test]
fn iges_exports_are_atomic_and_bad_files_fail_cleanly() {
    let out = tmp("atomic.igs");
    std::fs::write(&out, b"old").unwrap();
    let bad = BrepScene {
        objects: vec![BrepObject {
            name: None,
            shape: kernel()
                .make_box(&Plane::XY, Vec3::new(1.0, 1.0, 1.0))
                .unwrap()
                .shape,
            color: None,
            face_colors: Vec::new(),
        }],
        roots: vec![BrepNode {
            name: None,
            transform: Transform::from_scale(Vec3::splat(2.0)),
            color: None,
            content: BrepContent::Shape(0),
        }],
        ..BrepScene::default()
    };
    let err = export_iges(&bad, &out, &ctx()).unwrap_err();
    assert!(matches!(err, IoError::InvalidScene { .. }), "{err:?}");
    assert_eq!(std::fs::read(&out).unwrap(), b"old");
    let leftovers: Vec<_> = std::fs::read_dir(out.parent().unwrap())
        .unwrap()
        .filter_map(Result::ok)
        .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
        .collect();
    assert!(leftovers.is_empty(), "{leftovers:?}");
    assert!(matches!(
        import_iges(&tmp("missing.igs"), &ctx()),
        Err(IoError::Read { .. })
    ));
    // An IGES-looking file without entities: an error or an empty scene, never a panic.
    let empty = tmp("empty.igs");
    std::fs::write(
        &empty,
        format!(
            "{:72}S0000001\n{:72}T0000001\n",
            "", "S      1G      0D      0P      0"
        ),
    )
    .unwrap();
    match import_iges(&empty, &ctx()) {
        Ok((s, _)) => assert!(s.objects.is_empty(), "{s:?}"),
        Err(e) => assert!(matches!(e, IoError::Brep(_)), "{e:?}"),
    }
}

// ---------------------------------------------------------------- progress and cancel

fn assert_monotone(samples: &[f64]) {
    assert!(
        samples.windows(2).all(|w| w[0] <= w[1]),
        "progress went back"
    );
}

/// The largest sample (3.7 MB fuselage) imports in a job with monotone progress, and a cancel
/// while reading and while healing returns `Cancelled` (latency < 500 ms under
/// `AMG_STRICT_TIMING=1`).
#[test]
fn iges_import_reports_progress_and_cancels() {
    let Some(path) = data("io/iges/D150WithGuides_fuselage.igs") else {
        return;
    };
    let js = JobSystem::new(JobSystemConfig::default()).unwrap();
    // Full run: monotone progress to the end.
    let job_path = path.clone();
    let mut handle = js.spawn_fn("IGES import", SpawnOptions::default(), move |ctx| {
        import_iges_with(&job_path, &BrepImportOptions::default(), ctx)
    });
    let started = Instant::now();
    let mut samples = Vec::new();
    let result = loop {
        samples.push(f64::from(handle.progress().fraction));
        if let Some(r) = handle.try_take() {
            break r;
        }
        std::thread::sleep(Duration::from_millis(2));
    };
    let imported = result.unwrap();
    let seconds = started.elapsed().as_secs_f64();
    assert!(imported.health.all_valid());
    assert_monotone(&samples);
    let read = samples.iter().filter(|&&f| f > 0.0 && f < 0.8).count();
    let heal = samples.iter().filter(|&&f| (0.8..1.0).contains(&f)).count();
    println!(
        "IO-07 fuselage import job: {seconds:.2} s, {} samples ({read} read, {heal} heal/check)",
        samples.len()
    );
    assert!(read >= 1, "no progress while reading");

    for (phase, cancel_at) in [("read", 0.01_f64), ("heal/check", 0.8)] {
        let returned: Arc<Mutex<Option<(Instant, bool)>>> = Arc::default();
        let in_job = Arc::clone(&returned);
        let job_path = path.clone();
        let mut handle = js.spawn_fn("IGES import", SpawnOptions::default(), move |ctx| {
            let r = import_iges_with(&job_path, &BrepImportOptions::default(), ctx);
            *in_job.lock().unwrap() = Some((Instant::now(), matches!(r, Err(IoError::Cancelled))));
            r.map(|_| ())
        });
        let started = Instant::now();
        let mut samples = Vec::new();
        let mut ended = false;
        loop {
            let f = f64::from(handle.progress().fraction);
            samples.push(f);
            if f >= cancel_at {
                break;
            }
            if handle.is_finished() {
                ended = true;
                break;
            }
            assert!(
                started.elapsed() < Duration::from_secs(300),
                "{phase}: stuck at {f}"
            );
            std::thread::sleep(Duration::from_micros(500));
        }
        if ended {
            println!("IO-07 {phase}: the job ended before the cancel point; skipped");
            continue;
        }
        let cancelled_at = Instant::now();
        handle.cancel();
        let result = loop {
            if let Some(r) = handle.try_take() {
                break r;
            }
            assert!(
                cancelled_at.elapsed() < Duration::from_secs(60),
                "{phase}: no stop"
            );
            std::thread::sleep(Duration::from_micros(200));
        };
        assert!(
            matches!(result, Err(JobError::Cancelled)),
            "{phase}: {result:?}"
        );
        let (at, cancelled) = returned.lock().unwrap().expect("job returned");
        assert!(cancelled, "{phase}: import did not return Cancelled");
        let latency = at.duration_since(cancelled_at);
        assert_monotone(&samples);
        println!(
            "IO-07 {phase}: cancelled at {:.3} after {:.2} s, returned {:.1} ms later",
            samples.last().unwrap(),
            cancelled_at.duration_since(started).as_secs_f64(),
            latency.as_secs_f64() * 1e3
        );
        if strict_timing() {
            assert!(latency < Duration::from_millis(500), "{phase}: {latency:?}");
        }
    }
}
