//! S18 SCR-11: the Python scripts of `tests/scripts/` through `amg-cli run`.
//!
//! - Done-when 1: every SOL-29 Rust parity script (`amg-features/tests/solid_fusion/selfmade.rs`,
//!   `solid_recompute/part.rs`, compiled into this test) has a Python twin; both save the same
//!   `design.json` (blake3, with the per-document `meta.uuid` masked) and their bodies' volumes
//!   agree within 1e-12 relative.
//! - Done-when 3: the S04 golden rebuilds (`tests/scripts/s04_*.py`) and the owner's Fusion
//!   designs (`tests/scripts/fusion/<name>.py` against `$AMG_TESTDATA_DIR/fusion/<name>.step`,
//!   skipped when unset) run in the CI `golden` job: every test here is named `golden_*`.
//!
//! Needs the features `python` and `occt` (and a CPython >= 3.12 on PATH). The exit codes of
//! `amg-cli run` are tested in `tests/run.rs`.

#![cfg(all(feature = "python", feature = "occt"))]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

#[path = "../../amg-features/tests/solid_common/mod.rs"]
mod solid_common;

#[path = "../../amg-features/tests/solid_recompute/part.rs"]
mod part;

#[allow(dead_code, unused_imports, reason = "the SOL-29 harness, partly used")]
mod solid_fusion {
    #[path = "../../../amg-features/tests/solid_fusion/compare.rs"]
    pub mod compare;
    #[path = "../../../amg-features/tests/solid_fusion/harness.rs"]
    pub mod harness;
    #[path = "../../../amg-features/tests/solid_fusion/selfmade.rs"]
    pub mod selfmade;
}

mod scripts_common;

use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Instant;

use amg_doc::{BodyGeom, Document, SaveOptions};
use serde_json::Value;

use scripts_common::{repo_root, run_script};

/// Volumes of a Rust and a Python build of one design agree this closely (Done-when 1).
const VOLUME_REL: f64 = 1e-12;

fn scripts_dir() -> PathBuf {
    repo_root().join("tests").join("scripts")
}

/// `design.json` of a saved `.amg`.
fn design_json(amg: &Path) -> Vec<u8> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(amg).unwrap()).unwrap();
    let mut entry = zip.by_name("design.json").unwrap();
    let mut out = Vec::new();
    entry.read_to_end(&mut out).unwrap();
    out
}

/// `design.json` with `meta.uuid` (UUID v7 document identity, random per new document and
/// never part of the design's content or cache keys) replaced by zeros.
fn masked(json: &[u8]) -> Vec<u8> {
    let text = std::str::from_utf8(json).unwrap();
    let key = "\"uuid\": \"";
    let start = text.find(key).expect("meta.uuid") + key.len();
    let end = start + text[start..].find('"').unwrap();
    let mut out = String::with_capacity(text.len());
    out.push_str(&text[..start]);
    out.push_str("00000000-0000-0000-0000-000000000000");
    out.push_str(&text[end..]);
    out.into_bytes()
}

/// The first line where `a` and `b` differ, with some context.
fn first_difference(a: &[u8], b: &[u8]) -> String {
    let (a, b) = (String::from_utf8_lossy(a), String::from_utf8_lossy(b));
    let (la, lb): (Vec<&str>, Vec<&str>) = (a.lines().collect(), b.lines().collect());
    let i = la
        .iter()
        .zip(&lb)
        .position(|(x, y)| x != y)
        .unwrap_or(la.len().min(lb.len()));
    let from = i.saturating_sub(12);
    format!(
        "line {}:\n--- rust\n{}\n--- python\n{}",
        i + 1,
        la[from..(i + 3).min(la.len())].join("\n"),
        lb[from..(i + 3).min(lb.len())].join("\n")
    )
}

/// Volumes of the document's solid bodies, in body order.
fn rust_volumes(doc: &Document) -> Vec<f64> {
    doc.evaluated()
        .bodies()
        .filter_map(|(id, _)| match &doc.evaluated().body(id)?.geom {
            BodyGeom::Solid(s) => s.brep().map(solid_common::volume),
            _ => None,
        })
        .collect()
}

/// Saves `doc` (recomputed) as `<dir>/<name>-rust.amg`.
fn save_rust(doc: &Document, dir: &Path, name: &str) -> PathBuf {
    let path = dir.join(format!("{name}-rust.amg"));
    amg_doc::io::save(&path, &doc.snapshot(), &SaveOptions::default()).unwrap();
    path
}

/// Runs a script with `--out` and `--report` (plus `args`) and returns both.
fn run_python(script: &str, dir: &Path, name: &str, args: &[&str]) -> (PathBuf, Value) {
    let out = dir.join(format!("{name}-python.amg"));
    let report = dir.join(format!("{name}-python.json"));
    let mut all = vec![
        "--out".to_owned(),
        out.display().to_string(),
        "--report".to_owned(),
        report.display().to_string(),
    ];
    all.extend(args.iter().map(|s| (*s).to_owned()));
    let started = Instant::now();
    let o = run_script(&scripts_dir().join(script), &all, dir);
    let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
    assert!(
        o.status.success(),
        "{script} {args:?}: {}\n--- stdout\n{}\n--- stderr\n{}",
        o.status,
        text(&o.stdout),
        text(&o.stderr)
    );
    println!(
        "{script} {args:?}: {:.0} ms\n{}",
        started.elapsed().as_secs_f64() * 1e3,
        text(&o.stdout).trim_end()
    );
    let report: Value = serde_json::from_str(&std::fs::read_to_string(&report).unwrap()).unwrap();
    (out, report)
}

/// Done-when 1 for one design: same masked `design.json` hash, volumes within 1e-12.
fn assert_parity(name: &str, rust_doc: &Document, rust: &Path, python: &Path, report: &Value) {
    let (r, p) = (masked(&design_json(rust)), masked(&design_json(python)));
    let (hr, hp) = (blake3::hash(&r), blake3::hash(&p));
    if r != p {
        // Kept for a diff: <temp>/amg-scr11-diff/<name>-{rust,python}.json.
        let keep = std::env::temp_dir().join("amg-scr11-diff");
        std::fs::create_dir_all(&keep).unwrap();
        std::fs::write(keep.join(format!("{name}-rust.json")), &r).unwrap();
        std::fs::write(keep.join(format!("{name}-python.json")), &p).unwrap();
        panic!(
            "{name}: design.json differs (rust {hr}, python {hp}; both in {}), {}",
            keep.display(),
            first_difference(&r, &p)
        );
    }
    let want = rust_volumes(rust_doc);
    let got: Vec<f64> = report["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| b["volume"].as_f64().unwrap())
        .collect();
    assert_eq!(got.len(), want.len(), "{name}: bodies");
    let mut worst = 0.0_f64;
    for (g, w) in got.iter().zip(&want) {
        let rel = (g - w).abs() / w.abs();
        worst = worst.max(rel);
        assert!(rel <= VOLUME_REL, "{name}: volume {g} vs {w} ({rel:e} rel)");
    }
    println!(
        "{name}: design.json {} bytes, blake3 {hr} (uuid masked) in both; {} bodies, volumes {want:?}, largest difference {worst:e} rel",
        r.len(),
        want.len()
    );
}

fn scratch() -> tempfile::TempDir {
    tempfile::Builder::new()
        .prefix("amg-scr11-")
        .tempdir()
        .unwrap()
}

// ---- Done-when 1: the SOL-29 Rust scripts and their Python twins ------------------------------

#[test]
fn golden_scr11_parity_bracket() {
    use solid_fusion::selfmade;
    let dir = scratch();
    /// A design name, its Rust script and the Python script's arguments.
    type Variant = (&'static str, fn(&mut Document), &'static [&'static str]);
    let variants: [Variant; 4] = [
        ("bracket", selfmade::bracket, &[]),
        (
            "bracket_taller",
            selfmade::bracket_taller,
            &["--boss-top", "22.01"],
        ),
        (
            "bracket_wider_bore",
            selfmade::bracket_wider_bore,
            &["--bore", "3.05"],
        ),
        ("bracket_broken", selfmade::bracket_broken, &["--broken"]),
    ];
    for (name, script, args) in variants {
        let mut doc = Document::new("bracket");
        script(&mut doc);
        let rust = save_rust(&doc, dir.path(), name);
        let (python, report) = run_python("sol29_bracket.py", dir.path(), name, args);
        assert_parity(name, &doc, &rust, &python, &report);
    }
}

#[test]
fn golden_scr11_parity_recompute_50() {
    let dir = scratch();
    let p = part::build_part();
    assert_eq!(p.features.len(), part::FEATURES);
    let rust = save_rust(&p.doc, dir.path(), "recompute50");
    let (python, report) = run_python("sol29_recompute50.py", dir.path(), "recompute50", &[]);
    assert_eq!(report["features"], part::FEATURES);
    assert_parity("recompute50", &p.doc, &rust, &python, &report);
}

// ---- Done-when 3: the S04 golden rebuilds -----------------------------------------------------

/// Every `tests/scripts/s04_*.py` rebuilds S04 golden designs and checks them against
/// `tests/golden/solid/*.toml` itself (it fails with a traceback on a mismatch).
#[test]
fn golden_scr11_s04_rebuilds() {
    let dir = scratch();
    let mut scripts: Vec<PathBuf> = std::fs::read_dir(scripts_dir())
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("s04_") && n.ends_with(".py"))
        })
        .collect();
    scripts.sort();
    assert!(
        !scripts.is_empty(),
        "no s04_*.py in {}",
        scripts_dir().display()
    );
    let started = Instant::now();
    let mut goldens = 0;
    for script in &scripts {
        let name = script.file_stem().unwrap().to_string_lossy().into_owned();
        let (_, report) = run_python(
            script.file_name().unwrap().to_str().unwrap(),
            dir.path(),
            &name,
            &[],
        );
        goldens += report["goldens"].as_array().map_or(0, Vec::len);
    }
    println!(
        "{} S04 scripts, {goldens} goldens checked, {:.1} s",
        scripts.len(),
        started.elapsed().as_secs_f64()
    );
    assert!(goldens > 0);
}

// ---- the owner's Fusion designs (SOL-29) through Python ---------------------------------------

/// The Python script of each design of a harness run, by design name.
static PY_SCRIPTS: Mutex<Vec<(String, PathBuf, PathBuf)>> = Mutex::new(Vec::new());

/// A `harness::Script::Build` that runs the Python script of the document's design name and
/// loads what it saved.
fn python_build(doc: &mut Document) {
    let name = doc.design().meta().name.clone();
    let (script, dir) = PY_SCRIPTS
        .lock()
        .unwrap()
        .iter()
        .find(|(n, _, _)| *n == name)
        .map(|(_, s, d)| (s.clone(), d.clone()))
        .expect("a script for the design");
    let out = dir.join(format!("{name}-python.amg"));
    let o = run_script(
        &script,
        &["--out".to_owned(), out.display().to_string()],
        &dir,
    );
    assert!(
        o.status.success(),
        "{}: {}",
        script.display(),
        String::from_utf8_lossy(&o.stderr)
    );
    let loaded = amg_doc::io::load(&out).unwrap();
    *doc = Document::from_design(loaded.design);
    doc.recompute_blocking(solid_common::jobs()).unwrap();
}

/// Runs the SOL-29 harness on `fusion` with Python scripts (`(design name, script)`).
fn python_harness(
    fusion: &Path,
    scripts: Vec<(String, PathBuf)>,
    work: &Path,
) -> solid_fusion::harness::Report {
    use solid_fusion::harness::{Design, Script, run};
    let names: Vec<&'static str> = scripts
        .iter()
        .map(|(n, _)| &*Box::leak(n.clone().into_boxed_str()))
        .collect();
    *PY_SCRIPTS.lock().unwrap() = scripts
        .into_iter()
        .map(|(n, s)| (n, s, work.to_owned()))
        .collect();
    let designs: Vec<Design> = names
        .into_iter()
        .map(|name| Design {
            name,
            script: Script::Build(python_build),
            explained: None,
        })
        .collect();
    run(fusion, &designs).expect("the folder exists")
}

/// Python twins of the owner's designs: `tests/scripts/fusion/<name>.py`.
fn owner_scripts() -> Vec<(String, PathBuf)> {
    let dir = scripts_dir().join("fusion");
    let Ok(entries) = std::fs::read_dir(&dir) else {
        return Vec::new();
    };
    let mut out: Vec<(String, PathBuf)> = entries
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "py"))
        .filter_map(|p| Some((p.file_stem()?.to_string_lossy().into_owned(), p)))
        .filter(|(n, _)| !n.starts_with('_'))
        .collect();
    out.sort();
    out
}

#[test]
fn golden_scr11_owner_fusion_designs() {
    let Some(root) = std::env::var_os("AMG_TESTDATA_DIR").map(PathBuf::from) else {
        eprintln!("SKIP: AMG_TESTDATA_DIR is not set");
        return;
    };
    let fusion = root.join("fusion");
    if solid_fusion::harness::step_files(&fusion).is_none() {
        eprintln!("SKIP: {} is absent", fusion.display());
        return;
    }
    let work = scratch();
    let report = python_harness(&fusion, owner_scripts(), work.path());
    for line in report.lines() {
        println!("{line}");
    }
    let failed = report.failures(solid_fusion::harness::strict());
    assert!(failed.is_empty(), "{failed:?}");
}

/// The owner-design path without private data, as SOL-29's self-made test: the Rust bracket
/// written to STEP by our exporter, rebuilt by its Python twin and compared by the harness.
#[test]
fn golden_scr11_python_bracket_matches_the_step_of_the_rust_bracket() {
    use amg_features::io::{ExportSelection, brep_scene_from_document};
    use amg_io::brep::{StepSchema, export_step};
    use solid_fusion::harness::Outcome;

    amg_features::io::link();
    let work = scratch();
    let fusion = work.path().join("fusion");
    std::fs::create_dir_all(&fusion).unwrap();
    let mut doc = Document::new("bracket");
    solid_fusion::selfmade::bracket(&mut doc);
    let scene =
        brep_scene_from_document(doc.design(), doc.evaluated(), &ExportSelection::AllVisible)
            .unwrap();
    export_step(
        &scene,
        StepSchema::Ap242,
        &fusion.join("bracket.step"),
        &amg_jobs::JobCtx::detached(),
    )
    .unwrap();
    let report = python_harness(
        &fusion,
        vec![("bracket".to_owned(), scripts_dir().join("sol29_bracket.py"))],
        work.path(),
    );
    println!("{}", report.lines().join("\n"));
    let Some(Outcome::Matched(c)) = report.outcome("bracket") else {
        panic!("{:?}", report.lines());
    };
    assert!(
        c.volume_rel <= 1e-9 && c.area_rel <= 1e-9 && c.bbox_mm <= 1e-6,
        "{c:?}"
    );
}

/// Every script in `tests/scripts/` is run by one of the tests above.
#[test]
fn golden_scr11_scripts_list_is_complete() {
    let mut names: Vec<String> = std::fs::read_dir(scripts_dir())
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".py") && !n.starts_with('_'))
        .collect();
    names.sort();
    for n in &names {
        assert!(
            n.starts_with("sol29_") || n.starts_with("s04_"),
            "{n}: a script that no golden test runs (name it sol29_* with a parity test, or s04_*)"
        );
    }
}
