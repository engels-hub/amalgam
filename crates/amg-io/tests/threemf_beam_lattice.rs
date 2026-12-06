//! IO-18: 3MF Beam Lattice read and write.
//!
//! - Done-when 1: every `P_*` case of the 3MF Consortium suite 7 (beam lattice) loads in strict
//!   mode and every `N_*` case fails with a specific `IoError`. The cases also load in normal
//!   mode, where the lattices become capsule triangles with a `BeamsMeshed` warning, and the
//!   parallel scanner agrees with the pure quick-xml path on them. The suite is fetch-only
//!   (`testdata/io/fetch-3mf-suites.ps1`, or `AMG_3MF_SUITES`); without it these tests skip,
//!   unless `AMG_REQUIRE_TESTDATA=1`.
//! - Done-when 2: a 10 k-beam lattice (graded, tapered radii, every cap mode, balls) writes,
//!   passes `scripts/io/validate_3mf.py` (lib3mf strict + the consolidated XSD; skipped unless
//!   `AMG_3MF_PYTHON` is set, required with `AMG_REQUIRE_3MF_VALIDATOR=1`), and reads back
//!   with the same node and beam counts and bit-identical radii.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    clippy::print_stderr,
    reason = "test code; a failed expectation is a test failure"
)]

use std::path::{Path, PathBuf};
use std::sync::Arc;

use amg_core::{Point3, Transform};
use amg_io::threemf::{Tuning, read_with};
use amg_io::{
    BallMode, BeamCap, BeamLattice, CoordPrecision, ExportOptions, Format, ImportOptions, Imported,
    IoError, IoWarning, LatticeBall, LatticeBeam, ObjectKind, Scene, SceneNode, SceneObject, Sink,
    Source, export,
};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn require() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1")
}

fn suite_dir() -> Option<PathBuf> {
    let d = std::env::var_os("AMG_3MF_SUITES")
        .map(PathBuf::from)
        .unwrap_or_else(|| amg_testkit::testdata_dir().join("io/fetch/3mf-test-suites"));
    let s = d.join("suite7_beam");
    if s.is_dir() {
        return Some(s);
    }
    assert!(
        !require(),
        "3MF suite 7 not found at {} (run testdata/io/fetch-3mf-suites.ps1)",
        s.display()
    );
    eprintln!(
        "SKIP: 3MF suite 7 not found at {} (run testdata/io/fetch-3mf-suites.ps1 or set AMG_3MF_SUITES)",
        s.display()
    );
    None
}

/// Every case file: (path, positive?).
fn cases(root: &Path) -> Vec<(PathBuf, bool)> {
    let mut out = Vec::new();
    for (dir, positive) in [
        ("positive_test_cases", true),
        ("negative_test_cases", false),
    ] {
        let mut files: Vec<_> = std::fs::read_dir(root.join(dir))
            .unwrap()
            .flatten()
            .map(|f| f.path())
            .filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf")))
            .collect();
        files.sort();
        out.extend(files.into_iter().map(|p| (p, positive)));
    }
    out
}

fn opts(strict: bool, beams_as_mesh: bool) -> ImportOptions {
    let mut o = ImportOptions::default();
    o.threemf.strict = strict;
    o.threemf.beams_as_mesh = beams_as_mesh;
    o
}

fn read_path(path: &Path, o: &ImportOptions, reference_only: bool) -> Result<Imported, IoError> {
    let tuning = Tuning {
        reference_only,
        chunk_bytes: if reference_only { 4 << 20 } else { 4096 },
    };
    read_with(Source::Path(path), o, &ctx(), &tuning)
}

fn specific(e: &IoError) -> bool {
    matches!(
        e,
        IoError::Malformed { .. }
            | IoError::LimitExceeded { .. }
            | IoError::UnsupportedRequiredExtension { .. }
            | IoError::Empty
            | IoError::Mesh(_)
    )
}

fn name(p: &Path) -> String {
    p.file_name().unwrap().to_string_lossy().into_owned()
}

/// Done-when 1.
#[test]
fn suite7_positive_cases_load_and_negative_cases_fail() {
    let Some(root) = suite_dir() else { return };
    let all = cases(&root);
    let (npos, nneg) = (
        all.iter().filter(|c| c.1).count(),
        all.iter().filter(|c| !c.1).count(),
    );
    assert!(
        npos >= 80 && nneg >= 30,
        "{npos} positive / {nneg} negative cases"
    );
    let failures: Vec<String> = all
        .par_iter()
        .filter_map(|(p, positive)| {
            let strict = read_path(p, &opts(true, false), false);
            match (positive, strict) {
                (true, Ok(i)) => {
                    let beams: usize = i
                        .scene
                        .objects
                        .iter()
                        .filter_map(|o| o.beams.as_ref())
                        .map(|l| l.len())
                        .sum();
                    let tris = i.scene.triangle_count();
                    (beams == 0 && tris == 0)
                        .then(|| format!("{}: loaded without beams or triangles", name(p)))
                }
                (true, Err(e)) => Some(format!("{}: {e}", name(p))),
                (false, Ok(_)) => Some(format!("{}: loaded", name(p))),
                (false, Err(e)) if specific(&e) => None,
                (false, Err(e)) => Some(format!("{}: unspecific error {e:?}", name(p))),
            }
        })
        .collect();
    eprintln!(
        "3MF suite 7: {npos} positive cases load, {nneg} negative cases fail; {} unexpected",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{} unexpected results:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

/// Normal mode: the positive cases load, and their lattices become closed capsule shells with
/// a warning (no lattice is left on the scene).
#[test]
fn suite7_lattices_become_capsule_meshes_with_a_warning() {
    let Some(root) = suite_dir() else { return };
    let positive: Vec<_> = cases(&root).into_iter().filter(|c| c.1).collect();
    let meshed: usize = positive
        .par_iter()
        .map(|(p, _)| {
            let kept = read_path(p, &opts(false, false), false)
                .unwrap_or_else(|e| panic!("{}: {e}", name(p)));
            let had: usize = kept
                .scene
                .objects
                .iter()
                .filter_map(|o| o.beams.as_ref())
                .map(|l| l.len())
                .sum();
            let i = read_path(p, &opts(false, true), false)
                .unwrap_or_else(|e| panic!("{}: {e}", name(p)));
            assert!(
                i.scene.objects.iter().all(|o| o.beams.is_none()),
                "{}",
                name(p)
            );
            let w = i.report.warnings.iter().find_map(|w| match w {
                IoWarning::BeamsMeshed { beams, .. } => Some(*beams),
                _ => None,
            });
            if had > 0 {
                assert_eq!(w, Some(had as u64), "{}", name(p));
                // `>=`: P_BXX_2003_* have only beams shorter than `minlength`, which consumers
                // ignore (Beam Lattice §2.1), so nothing is added there.
                assert!(
                    i.scene.triangle_count() >= kept.scene.triangle_count(),
                    "{}",
                    name(p)
                );
                1
            } else {
                0
            }
        })
        .sum();
    eprintln!("{meshed} suite 7 files had their lattices meshed");
    assert!(meshed > 70);
}

/// The scanner and the quick-xml reference agree on suite 7 too (strict and normal mode).
#[test]
fn suite7_scanner_matches_pure_quick_xml() {
    let Some(root) = suite_dir() else { return };
    for (p, _) in cases(&root) {
        for strict in [false, true] {
            let o = opts(strict, false);
            let fast = read_path(&p, &o, false);
            let slow = read_path(&p, &o, true);
            match (fast, slow) {
                (Ok(f), Ok(s)) => {
                    let lat = |sc: &Scene| -> Vec<Option<BeamLattice>> {
                        sc.objects
                            .iter()
                            .map(|o| o.beams.as_deref().cloned())
                            .collect()
                    };
                    assert_eq!(lat(&f.scene), lat(&s.scene), "{}", name(&p));
                    assert_eq!(f.report.warnings, s.report.warnings, "{}", name(&p));
                }
                (Err(_), Err(_)) => {}
                (f, s) => panic!(
                    "{} strict={strict}: {:?} vs {:?}",
                    name(&p),
                    f.err(),
                    s.err()
                ),
            }
        }
    }
}

// ----------------------------------------------------------------------------- writing

/// A cubic grid lattice of `nx × ny × nz` nodes at `pitch` mm, with graded tapered radii and
/// every cap mode (deterministic), plus balls.
fn grid_lattice(n: [u32; 3], pitch: f64, balls: bool) -> BeamLattice {
    let idx = |i: u32, j: u32, k: u32| (k * n[1] + j) * n[0] + i;
    let mut nodes = Vec::new();
    for k in 0..n[2] {
        for j in 0..n[1] {
            for i in 0..n[0] {
                nodes.push(Point3::new(
                    f64::from(i) * pitch,
                    f64::from(j) * pitch,
                    f64::from(k) * pitch,
                ));
            }
        }
    }
    let caps = [BeamCap::Sphere, BeamCap::Hemisphere, BeamCap::Butt];
    let mut beams = Vec::new();
    let mut push = |a: u32, b: u32| {
        let k = beams.len();
        let x = k as f64;
        // Radii that are not short decimals: they must still read back bit for bit.
        let r_a = 0.3 + 0.1 * (0.37 * x).sin();
        let r_b = if k % 3 == 0 {
            r_a
        } else {
            0.25 + 0.05 * (0.11 * x).cos()
        };
        beams.push(LatticeBeam {
            a,
            b,
            r_a,
            r_b,
            cap_a: caps[k % 3],
            cap_b: caps[(k / 3) % 3],
        });
    };
    for k in 0..n[2] {
        for j in 0..n[1] {
            for i in 0..n[0] {
                if i + 1 < n[0] {
                    push(idx(i, j, k), idx(i + 1, j, k));
                }
                if j + 1 < n[1] {
                    push(idx(i, j, k), idx(i, j + 1, k));
                }
                if k + 1 < n[2] {
                    push(idx(i, j, k), idx(i, j, k + 1));
                }
            }
        }
    }
    let count = nodes.len() as u32;
    let mut l = BeamLattice::new(nodes, beams);
    if balls {
        l.ball_mode = BallMode::All;
        l.ball_radius = Some(0.45);
        l.balls = (0..5)
            .map(|k| LatticeBall {
                node: (k * 7) % count,
                radius: 0.5 + 0.01 * f64::from(k) + 1e-9,
            })
            .collect();
    }
    l
}

fn lattice_scene(l: BeamLattice, with_cube: bool) -> Scene {
    let mut o = SceneObject::new(Arc::new(IndexedMesh::default()));
    o.name = Some("lattice".into());
    o.beams = Some(Arc::new(l));
    let mut scene = Scene {
        objects: vec![o],
        roots: vec![SceneNode::mesh(
            0,
            Transform::from_translation([5.0, 6.0, 7.0].into()),
        )],
        ..Scene::default()
    };
    if with_cube {
        // A closed cube with a lattice of its own: the lattice nodes follow the cube's
        // vertices in the file.
        let s = 30.0;
        let pos = vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(s, 0.0, 0.0),
            Point3::new(s, s, 0.0),
            Point3::new(0.0, s, 0.0),
            Point3::new(0.0, 0.0, s),
            Point3::new(s, 0.0, s),
            Point3::new(s, s, s),
            Point3::new(0.0, s, s),
        ];
        let tris = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let mut c = SceneObject::new(Arc::new(IndexedMesh::new(pos, tris).unwrap()));
        c.name = Some("cube with struts".into());
        c.beams = Some(Arc::new(grid_lattice([3, 3, 3], 10.0, false)));
        scene.objects.push(c);
        scene.roots.push(SceneNode::mesh(
            1,
            Transform::from_translation([60.0, 0.0, 0.0].into()),
        ));
    }
    scene
}

fn write(scene: &Scene, o: &ExportOptions) -> Vec<u8> {
    let mut v = Vec::new();
    export(scene, Sink::Memory(&mut v), Format::ThreeMf, o, &ctx()).unwrap();
    v
}

fn read_kept(bytes: &[u8], strict: bool) -> Imported {
    amg_io::threemf::read(Source::Bytes(bytes), &opts(strict, false), &ctx()).unwrap()
}

fn model_xml(bytes: &[u8]) -> String {
    use std::io::Read;
    let mut z = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let mut s = String::new();
    z.by_name("3D/3dmodel.model")
        .unwrap()
        .read_to_string(&mut s)
        .unwrap();
    s
}

/// Asserts that `back` holds `l` with the same counts, bit-identical radii and caps, and node
/// positions within `tol`.
fn assert_same_lattice(l: &BeamLattice, back: &BeamLattice, tol: f64) {
    assert_eq!(back.nodes.len(), l.nodes.len(), "node count");
    assert_eq!(back.beams.len(), l.beams.len(), "beam count");
    for (k, (a, b)) in l.beams.iter().zip(&back.beams).enumerate() {
        assert_eq!((a.a, a.b), (b.a, b.b), "beam {k} nodes");
        assert_eq!(a.r_a.to_bits(), b.r_a.to_bits(), "beam {k} r_a");
        assert_eq!(a.r_b.to_bits(), b.r_b.to_bits(), "beam {k} r_b");
        assert_eq!((a.cap_a, a.cap_b), (b.cap_a, b.cap_b), "beam {k} caps");
    }
    let worst = l
        .nodes
        .iter()
        .zip(&back.nodes)
        .map(|(a, b)| (*a - *b).abs().max_element())
        .fold(0.0, f64::max);
    assert!(worst <= tol, "node error {worst} > {tol}");
    assert_eq!(back.ball_mode, l.ball_mode);
    assert_eq!(
        back.ball_radius.map(f64::to_bits),
        l.ball_radius.map(f64::to_bits)
    );
    assert_eq!(back.balls, l.balls);
}

/// Done-when 2 (round trip): 10 095 beams.
#[test]
fn a_10k_beam_lattice_round_trips_counts_and_radii_exactly() {
    let l = grid_lattice([15, 15, 16], 2.0, true);
    assert!(l.len() >= 10_000, "{}", l.len());
    let scene = lattice_scene(l.clone(), true);
    for precision in [CoordPrecision::Decimals(6), CoordPrecision::Roundtrip] {
        let o = ExportOptions {
            precision,
            ..ExportOptions::default()
        };
        let t0 = std::time::Instant::now();
        let bytes = write(&scene, &o);
        let tw = t0.elapsed();
        let t0 = std::time::Instant::now();
        let back = read_kept(&bytes, true);
        let tr = t0.elapsed();
        eprintln!(
            "{precision:?}: {} beams, {} bytes; write {:.1} ms, strict read {:.1} ms",
            l.len(),
            bytes.len(),
            tw.as_secs_f64() * 1e3,
            tr.as_secs_f64() * 1e3
        );
        let tol = match precision {
            CoordPrecision::Decimals(_) => 1e-6,
            CoordPrecision::Roundtrip => 0.0,
        };
        let objs = &back.scene.objects;
        assert_eq!(objs.len(), 2);
        assert_eq!(objs[0].mesh.face_count(), 0);
        assert_same_lattice(&l, objs[0].beams.as_ref().unwrap(), tol);
        assert_eq!(objs[1].mesh.face_count(), 12);
        let small = grid_lattice([3, 3, 3], 10.0, false);
        assert_same_lattice(&small, objs[1].beams.as_ref().unwrap(), tol);
        // Placements are kept.
        let inst = back.scene.instances();
        assert_eq!(inst[0].1.translation, amg_core::Vec3::new(5.0, 6.0, 7.0));
    }
}

/// The lattice part of the file: required namespaces, no `<triangles>` for a lattice-only
/// mesh, defaults used for uniform beams; a file without lattices does not mention them.
#[test]
fn written_lattices_use_the_extension_namespaces_and_defaults() {
    let mut l = grid_lattice([2, 2, 1], 5.0, false);
    for b in &mut l.beams {
        (b.r_a, b.r_b, b.cap_a, b.cap_b) = (0.5, 0.5, BeamCap::Sphere, BeamCap::Sphere);
    }
    let xml = model_xml(&write(&lattice_scene(l, false), &ExportOptions::default()));
    assert!(xml.contains("requiredextensions=\"b\""), "{xml}");
    assert!(
        xml.contains(
            "xmlns:b=\"http://schemas.microsoft.com/3dmanufacturing/beamlattice/2017/02\""
        )
    );
    assert!(!xml.contains("xmlns:b2"), "no balls, no balls namespace");
    assert!(!xml.contains("<triangles"), "{xml}");
    assert!(
        xml.contains("<b:beamlattice minlength=\"0.0001\" radius=\"0.5\" cap=\"sphere\">"),
        "{xml}"
    );
    assert!(xml.contains("<b:beam v1=\"0\" v2=\"1\"/>"), "{xml}");
    // Balls add the balls namespace to the required extensions.
    let xml = model_xml(&write(
        &lattice_scene(grid_lattice([2, 2, 2], 5.0, true), false),
        &ExportOptions::default(),
    ));
    assert!(xml.contains("requiredextensions=\"b b2\""));
    assert!(xml.contains("b2:ballmode=\"all\" b2:ballradius=\"0.45\""));
    assert!(
        xml.contains("<b2:ball vindex=\"0\" r=\"0.500000001\"/>"),
        "{xml}"
    );
    // No lattice: nothing of the extension.
    let mut plain = lattice_scene(grid_lattice([2, 2, 1], 5.0, false), true);
    plain.objects[1].beams = None;
    plain.roots.remove(0);
    let xml = model_xml(&write(&plain, &ExportOptions::default()));
    assert!(!xml.contains("beamlattice") && !xml.contains("requiredextensions"));
}

/// Same scene, same bytes: two runs and 1 vs 16 threads.
#[test]
fn lattice_files_are_deterministic() {
    let scene = lattice_scene(grid_lattice([12, 12, 12], 2.0, true), true);
    let o = ExportOptions::default();
    let one = rayon::ThreadPoolBuilder::new()
        .num_threads(1)
        .build()
        .unwrap()
        .install(|| write(&scene, &o));
    let many = rayon::ThreadPoolBuilder::new()
        .num_threads(16)
        .build()
        .unwrap()
        .install(|| write(&scene, &o));
    assert_eq!(one, many);
    assert_eq!(one, write(&scene, &o));
}

/// Normal reads mesh the lattice (closed shells, a warning); STL export meshes it too.
#[test]
fn lattices_become_triangles_for_mesh_readers_and_other_formats() {
    let l = grid_lattice([3, 3, 2], 4.0, true);
    let scene = lattice_scene(l.clone(), false);
    let bytes = write(&scene, &ExportOptions::default());
    let i = amg_io::import(
        Source::Bytes(&bytes),
        Some(Format::ThreeMf),
        &ImportOptions::default(),
        &ctx(),
    )
    .unwrap();
    let o = &i.scene.objects[0];
    assert!(o.beams.is_none());
    assert_eq!(
        o.mesh.face_count() as u64,
        l.mesh_triangle_count(amg_io::lattice::BEAM_MESH_SEGMENTS)
    );
    let a = amg_mesh::analyze(&o.mesh, &amg_mesh::AnalyzeOpts::default(), &ctx()).unwrap();
    assert_eq!(a.boundary_edges, 0);
    assert!(a.is_oriented && !a.is_inverted);
    assert!(
        i.report.warnings.iter().any(|w| matches!(
            w,
            IoWarning::BeamsMeshed {
                objects: 1,
                beams,
                balls: 18,
            } if *beams == l.len() as u64
        )),
        "{:?}",
        i.report.warnings
    );
    // STL has no beams: the export meshes them and says so.
    let mut stl = Vec::new();
    let r = export(
        &scene,
        Sink::Memory(&mut stl),
        Format::Stl,
        &ExportOptions::default(),
        &ctx(),
    )
    .unwrap();
    assert!(
        r.warnings
            .iter()
            .any(|w| matches!(w, IoWarning::BeamsMeshed { .. }))
    );
    let tris = u32::from_le_bytes(stl[80..84].try_into().unwrap());
    assert_eq!(
        u64::from(tris),
        l.mesh_triangle_count(amg_io::lattice::BEAM_MESH_SEGMENTS)
    );
}

/// Support objects cannot carry a lattice in 3MF: written without it, with a warning.
#[test]
fn lattices_of_support_objects_are_dropped_with_a_warning() {
    let mut scene = lattice_scene(grid_lattice([2, 2, 2], 5.0, false), true);
    scene.objects[1].kind = ObjectKind::Support;
    let mut v = Vec::new();
    let r = export(
        &scene,
        Sink::Memory(&mut v),
        Format::ThreeMf,
        &ExportOptions::default(),
        &ctx(),
    )
    .unwrap();
    assert!(r.warnings.iter().any(|w| matches!(
        w,
        IoWarning::UnsupportedContentIgnored { what, count: 1 } if what.contains("support")
    )));
    let back = read_kept(&v, false);
    assert!(
        back.scene
            .objects
            .iter()
            .filter(|o| o.beams.is_some())
            .count()
            == 1
    );
}

/// A unit other than mm scales the lattice: written in inches, read back in mm.
#[test]
fn lattices_follow_the_export_unit() {
    let l = grid_lattice([2, 2, 2], 25.4, false);
    let scene = lattice_scene(l.clone(), false);
    let o = ExportOptions {
        unit: amg_core::units::LengthUnit::Inch,
        precision: CoordPrecision::Roundtrip,
        ..ExportOptions::default()
    };
    let bytes = write(&scene, &o);
    assert!(model_xml(&bytes).contains("unit=\"inch\""));
    let i = amg_io::import(
        Source::Bytes(&bytes),
        Some(Format::ThreeMf),
        &opts(true, false),
        &ctx(),
    )
    .unwrap();
    let back = i.scene.objects[0].beams.as_ref().unwrap();
    assert_eq!(back.len(), l.len());
    for (a, b) in l.beams.iter().zip(&back.beams) {
        assert!(
            (a.r_a - b.r_a).abs() <= 1e-12 * a.r_a,
            "{} {}",
            a.r_a,
            b.r_a
        );
    }
    assert!((back.nodes[1].x - 25.4).abs() < 1e-12);
}

/// Done-when 2 (validation): the written files pass `scripts/io/validate_3mf.py`.
#[test]
fn lattice_files_pass_validate_3mf_py() {
    let python = std::env::var_os("AMG_3MF_PYTHON");
    let required = std::env::var("AMG_REQUIRE_3MF_VALIDATOR").is_ok_and(|v| v == "1");
    let Some(python) = python else {
        assert!(
            !required,
            "AMG_REQUIRE_3MF_VALIDATOR=1 but AMG_3MF_PYTHON is not set"
        );
        eprintln!("skipped: set AMG_3MF_PYTHON to a Python with lib3mf and xmlschema");
        return;
    };
    let dir = tempfile::tempdir().unwrap();
    let mut files = Vec::new();
    let cases = [
        (
            "io18-10k-beams.3mf",
            lattice_scene(grid_lattice([15, 15, 16], 2.0, true), true),
        ),
        (
            "io18-uniform.3mf",
            lattice_scene(grid_lattice([6, 6, 6], 3.0, false), false),
        ),
    ];
    for (name, scene) in cases {
        let p = dir.path().join(name);
        export(
            &scene,
            Sink::Path(&p),
            Format::ThreeMf,
            &ExportOptions::default(),
            &ctx(),
        )
        .unwrap();
        files.push(p);
    }
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scripts/io/validate_3mf.py");
    let out = std::process::Command::new(python)
        .arg("-I")
        .arg(&script)
        .args(&files)
        .output()
        .unwrap();
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    eprintln!("{text}");
    assert!(out.status.success(), "validate_3mf.py failed:\n{text}");
    assert_eq!(text.matches("OK ").count(), files.len(), "{text}");
}
