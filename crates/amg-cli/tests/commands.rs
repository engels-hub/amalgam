//! SCR-05 Done-when 1 (every subcommand on the SCR-07 fixtures, JSON against the snapshots),
//! 2 (exit codes) and 3 (`recompute --save`).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::path::{Path, PathBuf};

use amg_doc::testing::TestSlow;
use amg_doc::{Expr, FeatureBox};
use amg_jobs::CancelToken;
use amg_script::host::ScriptDoc;
use common::{cli, fixtures, json, text};
use predicates::prelude::*;
use serde_json::Value;

/// A temporary directory with the three SCR-07 designs, saved without a geometry cache.
struct Designs {
    dir: tempfile::TempDir,
    mesh_only: PathBuf,
    mixed: PathBuf,
    failing: PathBuf,
}

fn designs() -> Designs {
    let dir = tempfile::tempdir().unwrap();
    let mesh_only = fixtures::save(&fixtures::mesh_only(), dir.path(), "mesh-only");
    let mixed = fixtures::save(&fixtures::mixed().0, dir.path(), "mixed");
    let failing = fixtures::save(&fixtures::failing().0, dir.path(), "failing");
    Designs {
        dir,
        mesh_only,
        mixed,
        failing,
    }
}

fn healths(report: &Value) -> Vec<&str> {
    report["features"]
        .as_array()
        .unwrap()
        .iter()
        .map(|f| f["health"].as_str().unwrap())
        .collect()
}

fn counts(report: &Value) -> (u64, u64) {
    (
        report["computed"].as_u64().unwrap(),
        report["cached"].as_u64().unwrap(),
    )
}

#[test]
fn recompute_reports_every_fixture() {
    let d = designs();
    let cases = [
        (&d.mesh_only, 0, (2, 0), vec!["ok", "ok"]),
        (&d.mixed, 0, (3, 0), vec!["ok", "ok", "ok"]),
        (&d.failing, 3, (2, 0), vec!["ok", "ok", "error"]),
    ];
    for (path, code, want_counts, want_health) in cases {
        let before = std::fs::read(path).unwrap();
        let out = cli(d.dir.path())
            .arg("recompute")
            .arg(path)
            .arg("--json")
            .assert()
            .code(code)
            .get_output()
            .clone();
        let report = json(&out, "recompute_report");
        assert_eq!(counts(&report), want_counts, "{report:#}");
        assert_eq!(healths(&report), want_health);
        // Not saved: the file is as it was.
        assert_eq!(std::fs::read(path).unwrap(), before);
    }
}

#[test]
fn recompute_prints_text_without_json() {
    let d = designs();
    cli(d.dir.path())
        .arg("recompute")
        .arg(&d.mixed)
        .assert()
        .success()
        .stdout(predicate::str::contains("probe (test.counter)"))
        .stdout(predicate::str::contains("3 features: 3 computed, 0 cached"));
}

#[test]
fn recompute_save_writes_a_cache_that_loads_without_computing() {
    let d = designs();
    for (path, features) in [(&d.mesh_only, 2), (&d.mixed, 3)] {
        let before = std::fs::metadata(path).unwrap().len();
        let out = cli(d.dir.path())
            .arg("recompute")
            .arg(path)
            .args(["--save", "--json"])
            .assert()
            .success()
            .get_output()
            .clone();
        assert_eq!(counts(&json(&out, "recompute_report")), (features, 0));
        let after = std::fs::metadata(path).unwrap().len();
        assert!(after > before, "no cache in the file: {before} -> {after}");

        // Through the CLI ...
        let out = cli(d.dir.path())
            .arg("recompute")
            .arg(path)
            .arg("--json")
            .assert()
            .success()
            .get_output()
            .clone();
        let report = json(&out, "recompute_report");
        eprintln!(
            "[save] {}: {before} -> {after} bytes, reload computed {} cached {}",
            path.display(),
            report["computed"],
            report["cached"]
        );
        assert_eq!(counts(&report), (0, features));
        // ... and through the library.
        let mut doc = ScriptDoc::open(path, fixtures::jobs()).unwrap();
        assert!(doc.warnings().is_empty(), "{:?}", doc.warnings());
        let report = amg_script::ops::recompute(&mut doc, &CancelToken::new()).unwrap();
        assert_eq!(
            (report.computed as u64, report.cached as u64),
            (0, features)
        );
    }
}

#[test]
fn recompute_save_of_a_failing_design_saves_and_exits_3() {
    let d = designs();
    let run = |args: &[&str]| {
        cli(d.dir.path())
            .arg("recompute")
            .arg(&d.failing)
            .args(args)
            .assert()
            .code(3)
            .stderr(predicate::str::contains("`broken` (test.counter) failed"))
            .get_output()
            .clone()
    };
    run(&["--save"]);
    let report = json(&run(&["--json"]), "recompute_report");
    // The two good features come from the saved cache; the failing one is tried again.
    assert_eq!(counts(&report), (0, 2));
    assert_eq!(healths(&report), ["ok", "ok", "error"]);
}

#[test]
fn export_writes_meshes_and_a_summary() {
    let d = designs();
    for (file, format) in [("out.stl", "stl"), ("out.3mf", "3mf")] {
        let path = d.dir.path().join(file);
        let out = cli(d.dir.path())
            .arg("export")
            .arg(&d.mesh_only)
            .arg("-o")
            .arg(&path)
            .arg("--json")
            .assert()
            .success()
            .get_output()
            .clone();
        let summary = json(&out, "export_summary");
        assert_eq!(summary["format"], format);
        assert_eq!(summary["bodies"], 2);
        let back = fixtures::measure_file(&path);
        assert_eq!(summary["triangles"].as_u64().unwrap(), back.triangles);
        assert_eq!(
            summary["bytes"].as_u64().unwrap(),
            std::fs::metadata(&path).unwrap().len()
        );
    }
    // One body, a format that is not the extension, and text output.
    let path = d.dir.path().join("cube.dat");
    cli(d.dir.path())
        .arg("export")
        .arg(&d.mixed)
        .arg("--output")
        .arg(&path)
        .args([
            "--format",
            "ply",
            "--bodies",
            "cube",
            "--refinement",
            "high",
        ])
        .assert()
        .success()
        .stdout(predicate::str::contains("ply, 1 bodies, 12 triangles"));
    assert!(path.exists());
}

#[test]
fn export_errors_write_nothing() {
    let d = designs();
    let path = d.dir.path().join("none.stl");
    cli(d.dir.path())
        .arg("export")
        .arg(&d.mesh_only)
        .arg("-o")
        .arg(&path)
        .args(["--bodies", "cube,nope", "--json"])
        .assert()
        .code(1)
        .stdout("")
        .stderr(predicate::str::contains("no body named `nope`"));
    assert!(!path.exists());
    let unknown = d.dir.path().join("x.unknown");
    cli(d.dir.path())
        .arg("export")
        .arg(&d.mesh_only)
        .arg("-o")
        .arg(&unknown)
        .assert()
        .code(1)
        .stdout("");
    assert!(!unknown.exists());
}

#[test]
fn convert_round_trips_and_keeps_stdout_clean_with_logging_on() {
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("torus.stl");
    common::write_torus_stl(&stl, 40, 20);
    let threemf = dir.path().join("torus.3mf");
    let out = cli(dir.path())
        .env("AMG_LOG", "trace")
        .arg("convert")
        .arg(&stl)
        .arg(&threemf)
        .arg("--json")
        .assert()
        .success()
        .get_output()
        .clone();
    let summary = json(&out, "export_summary");
    assert_eq!(summary["format"], "3mf");
    assert_eq!(summary["triangles"], 1600);
    // The logs went to standard error.
    assert!(
        text(&out.stderr).contains("amg-cli convert"),
        "{}",
        text(&out.stderr)
    );

    let back = dir.path().join("back.stl");
    cli(dir.path())
        .arg("convert")
        .arg(&threemf)
        .arg(&back)
        .assert()
        .success()
        .stdout(predicate::str::contains("stl, 1 bodies, 1600 triangles"));
    let (a, b) = (fixtures::measure_file(&stl), fixtures::measure_file(&back));
    assert_eq!((a.triangles, a.bbox), (b.triangles, b.bbox));
}

#[test]
fn convert_unit_scales_the_input() {
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("torus.stl");
    common::write_torus_stl(&stl, 12, 8);
    let out = dir.path().join("inches.stl");
    cli(dir.path())
        .arg("convert")
        .arg(&stl)
        .arg(&out)
        .args(["--unit", "in"])
        .assert()
        .success();
    let (a, b) = (fixtures::measure_file(&stl), fixtures::measure_file(&out));
    assert!(fixtures::relative(b.bbox.1.x, a.bbox.1.x * 25.4) < 1e-6);
}

#[test]
fn props_reports_volume_and_area() {
    let d = designs();
    for path in [&d.mesh_only, &d.mixed] {
        let out = cli(d.dir.path())
            .arg("props")
            .arg(path)
            .args(["--bodies", "cube", "--json"])
            .assert()
            .success()
            .get_output()
            .clone();
        let report = json(&out, "props_report");
        let cube = &report["bodies"][0];
        assert!((cube["volume_mm3"].as_f64().unwrap() - 1000.0).abs() < 1e-9);
        assert!((cube["area_mm2"].as_f64().unwrap() - 600.0).abs() < 1e-9);
    }
    cli(d.dir.path())
        .arg("props")
        .arg(&d.mesh_only)
        .assert()
        .success()
        .stdout(predicate::str::contains("volume mm3:  1000.000000"))
        .stdout(predicate::str::contains("total (total)"));
    cli(d.dir.path())
        .arg("props")
        .arg(&d.mesh_only)
        .args(["--bodies", "nope"])
        .assert()
        .code(1)
        .stdout("");
}

#[test]
fn a_failing_feature_gives_exit_code_3_and_still_reports() {
    let d = designs();
    let failed = predicate::str::contains("`broken` (test.counter) failed");
    let out = cli(d.dir.path())
        .arg("props")
        .arg(&d.failing)
        .arg("--json")
        .assert()
        .code(3)
        .stderr(failed.clone())
        .get_output()
        .clone();
    json(&out, "props_report");
    let path = d.dir.path().join("failing.stl");
    let out = cli(d.dir.path())
        .arg("export")
        .arg(&d.failing)
        .arg("-o")
        .arg(&path)
        .arg("--json")
        .assert()
        .code(3)
        .stderr(failed)
        .get_output()
        .clone();
    json(&out, "export_summary");
    assert!(path.exists());
}

#[test]
fn missing_and_corrupt_files_exit_1_naming_the_format_error() {
    let d = designs();
    let dir = d.dir.path();
    let truncated = dir.join("truncated.amg");
    let bytes = std::fs::read(&d.mesh_only).unwrap();
    std::fs::write(&truncated, &bytes[..bytes.len() / 2]).unwrap();
    let garbage = dir.join("garbage.amg");
    std::fs::write(&garbage, b"this is not a design").unwrap();
    let missing = dir.join("missing.amg");
    let cases: [(&Path, &str); 3] = [
        (&missing, "FormatError::Io: "),
        (&truncated, "FormatError::Corrupt: file is corrupt"),
        (&garbage, "FormatError::NotAmalgam: not an Amalgam file"),
    ];
    for (path, message) in cases {
        for command in ["recompute", "props", "export"] {
            let mut c = cli(dir);
            c.arg(command).arg(path).arg("--json");
            if command == "export" {
                c.arg("-o").arg(dir.join("never.stl"));
            }
            c.assert()
                .code(1)
                .stdout("")
                .stderr(predicate::str::contains(message))
                .stderr(predicate::str::contains(path.display().to_string()));
        }
    }
    cli(dir)
        .arg("convert")
        .arg(dir.join("missing.stl"))
        .arg(dir.join("never.3mf"))
        .assert()
        .code(1)
        .stdout("")
        .stderr(predicate::str::contains("missing.stl"));
    assert!(!dir.join("never.stl").exists());
    assert!(!dir.join("never.3mf").exists());
}

#[test]
fn bad_usage_exits_2() {
    let dir = tempfile::tempdir().unwrap();
    let cases: [&[&str]; 9] = [
        &[],
        &["nonsense"],
        &["recompute"],
        &["recompute", "a.amg", "--nope"],
        &["export", "a.amg"],
        &["export", "a.amg", "-o", "b.stl", "--format", "step"],
        &["export", "a.amg", "-o", "b.stl", "--refinement", "finest"],
        &["convert", "a.stl"],
        &["convert", "a.stl", "b.3mf", "--unit", "yards"],
    ];
    for args in cases {
        cli(dir.path()).args(args).assert().code(2).stdout("");
    }
    cli(dir.path()).args(["props", "--help"]).assert().success();
}

#[test]
fn progress_goes_to_standard_error() {
    let dir = tempfile::tempdir().unwrap();
    let mut doc = fixtures::mesh_only();
    let slow = FeatureBox::new(TestSlow {
        ms: Expr::Inline("600".into()),
        tag: 0,
        panic: false,
    });
    fixtures::add_feature(&mut doc, slow, "sleeper");
    let path = fixtures::save(&doc, dir.path(), "slow");
    let out = cli(dir.path())
        .arg("recompute")
        .arg(&path)
        .arg("--json")
        .assert()
        .success()
        .get_output()
        .clone();
    json(&out, "recompute_report");
    let err = text(&out.stderr);
    // The third of three features is the slow one: the recompute job stands at 67 % while it
    // runs. (The message may lag: the job system limits message updates to 30 Hz.)
    assert!(
        err.lines()
            .any(|l| l.starts_with("progress: Recompute: ") && l.ends_with(" 67%")),
        "{err}"
    );
}
