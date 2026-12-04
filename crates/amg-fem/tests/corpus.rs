//! FEM-02 meshing corpus (note §11, `testdata/fem/corpus.toml`): every body meshed at default
//! settings (10 % model-based size) with fTetWild, and with TetGen on clean bodies when the
//! `tetgen` feature is on.
//!
//! - `corpus_smoke` (default run): a handful of small bodies, the same checks.
//! - `corpus_full` (`--ignored`, run it with `--release`): all ≥ 40 bodies, Done-when 2 / 3
//!   numbers. Writes a Markdown table to `$AMG_FEM_CORPUS_REPORT` when set.
//! - `corpus_120k_tets` (`--ignored`): the 120k-tet timing case (< 30 s).
//! - `smoke_rows_identical_under_load` (default run, FEM-27): the smoke bodies give identical
//!   rows and meshes over 5 runs with every core busy and different thread counts.
//!
//! Done-when 2 (FEM-02): ≥ 95 % mesh with no error, 0 inverted TET4, volume within 1 % of the
//! input (where the input encloses a volume: watertight), ambiguous tags < 1 % of boundary facets.

#![cfg(feature = "tetwild")]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers: a failure is a test failure"
)]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;
use std::time::Instant;

use amg_core::Point3;
use amg_fem::mesh::{
    FTetWild, MeshSettings, MesherChoice, PatchInfo, SizeField, SizeMode, SurfaceBody,
    SurfaceInput, TetMesh, TetMesher, is_clean, tet_mesh, transfer_patches,
};
use amg_fem::{BodyIx, PatchId};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, WeldOpts};
use serde::Deserialize;

#[derive(Deserialize)]
struct Manifest {
    body: Vec<Entry>,
}

#[derive(Deserialize, Clone)]
struct Entry {
    id: String,
    file: String,
    kind: String,
    #[serde(default)]
    defects: Vec<String>,
}

fn manifest() -> Vec<Entry> {
    let path = amg_testkit::testdata_dir().join("fem/corpus.toml");
    let text = std::fs::read_to_string(path).expect("testdata/fem/corpus.toml");
    toml::from_str::<Manifest>(&text)
        .expect("corpus manifest")
        .body
}

/// OBJ with `g patch_<n>` groups (the cad bodies), welded at `Tolerance::mesh` (OCCT emits
/// nodes per B-rep face; the triangle order is kept, so the patch per triangle stays valid).
fn read_obj(path: &Path) -> SurfaceBody {
    let text = std::fs::read_to_string(path).expect("obj");
    let mut pos = Vec::new();
    let mut soup = Vec::new();
    let mut patch = Vec::new();
    let mut cur = 0u32;
    for line in text.lines() {
        let mut it = line.split_whitespace();
        match it.next() {
            Some("v") => {
                let c: Vec<f64> = it.map(|s| s.parse().expect("coord")).collect();
                pos.push(Point3::new(c[0], c[1], c[2]));
            }
            Some("g") => {
                cur = it
                    .next()
                    .and_then(|g| g.strip_prefix("patch_"))
                    .and_then(|n| n.parse().ok())
                    .expect("g patch_<n>");
            }
            Some("f") => {
                let i: Vec<usize> = it
                    .map(|s| {
                        s.split('/')
                            .next()
                            .expect("index")
                            .parse::<usize>()
                            .expect("index")
                            - 1
                    })
                    .collect();
                soup.push([pos[i[0]], pos[i[1]], pos[i[2]]]);
                patch.push(PatchId(cur));
            }
            _ => {}
        }
    }
    let m = IndexedMesh::from_soup(&soup, WeldOpts::default()).expect("weld");
    assert_eq!(
        m.tris.len(),
        patch.len(),
        "{}: weld changed the triangles",
        path.display()
    );
    surface(m.positions, m.tris, patch)
}

/// STL/PLY of the MESH-28 corpus; patches from `segment_face_groups` (default options).
fn read_mesh_body(path: &Path) -> SurfaceBody {
    let mut m = amg_mesh::corpus::read_mesh(path).expect("mesh");
    amg_mesh::segment_face_groups(
        &mut m,
        &amg_mesh::SegmentOpts::default(),
        &JobCtx::detached(),
    )
    .expect("segment");
    let patch = m.groups.per_face().iter().map(|g| PatchId(g.0)).collect();
    surface(m.positions, m.tris, patch)
}

fn surface(positions: Vec<Point3>, tris: Vec<[u32; 3]>, patch: Vec<PatchId>) -> SurfaceBody {
    let patch_info: BTreeMap<PatchId, PatchInfo> =
        patch.iter().map(|&p| (p, PatchInfo::Other)).collect();
    SurfaceBody {
        body: BodyIx(0),
        positions,
        tris,
        patch,
        patch_info,
    }
}

fn load(e: &Entry) -> Option<SurfaceBody> {
    let path = amg_testkit::testdata(&e.file)?;
    Some(if e.file.ends_with(".obj") {
        read_obj(&path)
    } else {
        read_mesh_body(&path)
    })
}

/// Enclosed volume of the input if it is watertight (else undefined).
fn reference_volume(b: &SurfaceBody) -> Option<f64> {
    let m = IndexedMesh::new(b.positions.clone(), b.tris.clone()).ok()?;
    let r = amg_mesh::analyze(&m, &amg_mesh::AnalyzeOpts::default(), &JobCtx::detached()).ok()?;
    r.is_watertight().then(|| b.signed_volume().abs())
}

struct Row {
    id: String,
    kind: String,
    mesher: &'static str,
    tris: usize,
    secs: f64,
    result: Result<Stats, String>,
}

struct Stats {
    tets: usize,
    inverted: usize,
    poor: usize,
    vol_err: Option<f64>,
    ambiguous: f64,
}

fn run(e: &Entry, body: &SurfaceBody, mesher: MesherChoice, settings: &MeshSettings) -> Row {
    let input = SurfaceInput {
        bodies: vec![body.clone()],
    };
    let name = amg_fem::mesh::mesher(mesher, &input).map_or("unavailable", |m| m.name());
    let settings = MeshSettings {
        mesher,
        ..settings.clone()
    };
    let t = Instant::now();
    let r = tet_mesh(&input, &settings, &JobCtx::detached());
    let secs = t.elapsed().as_secs_f64();
    let result = r.map_err(|e| e.to_string()).map(|m: TetMesh| {
        let q = m.quality(3);
        let vol = m.volume(BodyIx(0));
        Stats {
            tets: m.elem_count(),
            inverted: q.inverted,
            poor: q.poor,
            vol_err: reference_volume(body).map(|v| (vol - v).abs() / v),
            ambiguous: m.tags.ambiguous_fraction(),
        }
    });
    Row {
        id: e.id.clone(),
        kind: e.kind.clone(),
        mesher: name,
        tris: body.tris.len(),
        secs,
        result,
    }
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let i = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[i]
}

/// Markdown table and summary; panics with every failed criterion.
fn report(rows: &[Row], skipped: usize, title: &str) -> String {
    let mut s = String::new();
    writeln!(s, "### {title}\n").unwrap();
    writeln!(
        s,
        "| body | kind | mesher | input tris | time s | tets | inverted | poor | vol err % | ambiguous % | result |"
    )
    .unwrap();
    writeln!(s, "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|").unwrap();
    for r in rows {
        match &r.result {
            Ok(st) => writeln!(
                s,
                "| {} | {} | {} | {} | {:.2} | {} | {} | {} | {} | {:.3} | {} |",
                r.id,
                r.kind,
                r.mesher,
                r.tris,
                r.secs,
                st.tets,
                st.inverted,
                st.poor,
                st.vol_err
                    .map_or("n/a".to_owned(), |v| format!("{:.3}", 100.0 * v)),
                100.0 * st.ambiguous,
                {
                    let s = shortfalls(r);
                    if s.is_empty() {
                        "ok".to_owned()
                    } else {
                        s.join("; ")
                    }
                }
            ),
            Err(e) => writeln!(
                s,
                "| {} | {} | {} | {} | {:.2} | | | | | | error: {} |",
                r.id,
                r.kind,
                r.mesher,
                r.tris,
                r.secs,
                e.replace('|', "/")
            ),
        }
        .unwrap();
    }
    let ok: Vec<&Row> = rows.iter().filter(|r| r.result.is_ok()).collect();
    let mut times: Vec<f64> = ok.iter().map(|r| r.secs).collect();
    times.sort_by(f64::total_cmp);
    let success = rows.iter().filter(|r| shortfalls(r).is_empty()).count();
    writeln!(
        s,
        "\n{} bodies ({} skipped: LFS pointers), {} meshed, {} meet every criterion ({:.1} %); time median {:.2} s, p95 {:.2} s, max {:.2} s.",
        rows.len(),
        skipped,
        ok.len(),
        success,
        100.0 * success as f64 / rows.len().max(1) as f64,
        percentile(&times, 0.5),
        percentile(&times, 0.95),
        times.last().copied().unwrap_or(f64::NAN)
    )
    .unwrap();
    s
}

/// Why a meshed body does not count as "meshed without user intervention" (note §11): an
/// error, inverted elements, volume off by > 1 % (where the input encloses a volume), or
/// ambiguous tags ≥ 1 % of its boundary facets. Empty = success.
fn shortfalls(r: &Row) -> Vec<String> {
    let st = match &r.result {
        Ok(st) => st,
        Err(e) => return vec![format!("error: {e}")],
    };
    let mut out = Vec::new();
    if st.inverted > 0 {
        out.push(format!("{} inverted", st.inverted));
    }
    if let Some(v) = st.vol_err.filter(|&v| v > 0.01) {
        out.push(format!("volume error {:.3} %", 100.0 * v));
    }
    if st.ambiguous >= 0.01 {
        out.push(format!("ambiguous tags {:.3} %", 100.0 * st.ambiguous));
    }
    out
}

/// Done-when 2: ≥ 95 % of the bodies succeed (all criteria of [`shortfalls`]); inverted
/// elements fail the corpus whatever the rate (the solver refuses them).
fn failures(rows: &[Row]) -> Vec<String> {
    let mut bad = Vec::new();
    let ok = rows.iter().filter(|r| shortfalls(r).is_empty()).count();
    if !rows.is_empty() && (ok as f64) < 0.95 * rows.len() as f64 {
        bad.push(format!("success rate {ok}/{} < 95 %", rows.len()));
        for r in rows {
            let s = shortfalls(r);
            if !s.is_empty() {
                bad.push(format!("  {} ({}): {}", r.id, r.mesher, s.join(", ")));
            }
        }
    }
    for r in rows {
        if let Ok(st) = &r.result
            && st.inverted > 0
        {
            bad.push(format!("{} ({}): {} inverted", r.id, r.mesher, st.inverted));
        }
    }
    bad
}

fn run_corpus(filter: impl Fn(&Entry) -> bool, title: &str) {
    let settings = MeshSettings::default();
    let mut rows = Vec::new();
    let mut tg_rows = Vec::new();
    let mut skipped = 0;
    for e in manifest().into_iter().filter(|e| filter(e)) {
        let Some(body) = load(&e) else {
            skipped += 1;
            continue;
        };
        let row = run(&e, &body, MesherChoice::FTetWild, &settings);
        eprintln!(
            "{:<28} {:>8.2} s {}",
            row.id,
            row.secs,
            row.result
                .as_ref()
                .map_or_else(|e| e.clone(), |s| format!("{} tets", s.tets))
        );
        rows.push(row);
        if cfg!(feature = "tetgen") && is_clean(&body) {
            tg_rows.push(run(&e, &body, MesherChoice::TetGen, &settings));
        }
        let _ = &e.defects;
    }
    let mut text = report(&rows, skipped, &format!("{title}: fTetWild"));
    if cfg!(feature = "tetgen") {
        text.push('\n');
        text.push_str(&report(
            &tg_rows,
            0,
            &format!("{title}: TetGen (clean bodies)"),
        ));
    }
    eprintln!("{text}");
    if let Some(p) = std::env::var_os("AMG_FEM_CORPUS_REPORT") {
        std::fs::write(p, &text).expect("write report");
    }
    let bad = failures(&rows);
    assert!(
        bad.is_empty(),
        "fTetWild corpus criteria failed:\n{}",
        bad.join("\n")
    );
    // TetGen: reported only (it is the clean-input fast path; Auto falls back to fTetWild).
}

/// The `corpus_smoke` bodies.
const SMOKE: [&str; 5] = [
    "brep_box",
    "brep_cylinder",
    "l_bracket",
    "hex_nut",
    "thingi10k-122866",
];

#[test]
fn corpus_smoke() {
    run_corpus(|e| SMOKE.contains(&e.id.as_str()), "smoke");
}

/// Busy-loops on every hardware thread until dropped (the "parallel CPU load" of FEM-27).
struct CpuLoad {
    stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
    threads: Vec<std::thread::JoinHandle<u64>>,
}

impl CpuLoad {
    fn start() -> CpuLoad {
        use std::sync::atomic::{AtomicBool, Ordering};
        let n = std::thread::available_parallelism().map_or(4, |n| n.get());
        let stop = std::sync::Arc::new(AtomicBool::new(false));
        let threads = (0..n)
            .map(|_| {
                let stop = stop.clone();
                std::thread::spawn(move || {
                    let mut x = 1u64;
                    while !stop.load(Ordering::Relaxed) {
                        for _ in 0..1024 {
                            x = std::hint::black_box(
                                x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1),
                            );
                        }
                    }
                    x
                })
            })
            .collect();
        CpuLoad { stop, threads }
    }
}

impl Drop for CpuLoad {
    fn drop(&mut self) {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// One smoke row as FEM-27 compares it: tets, boundary facets, ambiguous facets and the mesh's
/// content hash (nodes, elements and patch tags).
#[derive(Debug, PartialEq, Eq)]
struct SmokeRow {
    id: String,
    tets: usize,
    facets: usize,
    ambiguous: usize,
    hash: [u8; 32],
}

/// FEM-27 Done-when 1 and 2: the `corpus_smoke` rows are identical over 5 runs while every
/// hardware thread is kept busy, and l_bracket stays below 1 % ambiguous tags. Runs 1, 3 and 5
/// mesh exactly like `corpus_smoke` (`tet_mesh`, fTetWild with its default of all hardware
/// threads, the user-facing setting); runs 2 and 4 force 1 and 3 TBB threads, so the result
/// does not depend on the thread count either. Before FEM-27, l_bracket alone gave 4.6k-5.4k
/// tets and 0.42-0.96 % ambiguous tags from run to run, at any thread count.
#[test]
fn smoke_rows_identical_under_load() {
    let bodies: Vec<(Entry, SurfaceBody)> = manifest()
        .into_iter()
        .filter(|e| SMOKE.contains(&e.id.as_str()))
        .filter_map(|e| load(&e).map(|b| (e, b)))
        .collect();
    if bodies.is_empty() {
        eprintln!("smoke bodies not fetched (git-LFS pointers): skipped");
        return;
    }
    let settings = MeshSettings {
        mesher: MesherChoice::FTetWild,
        ..MeshSettings::default()
    };
    let _load = CpuLoad::start();
    let mut runs: Vec<Vec<SmokeRow>> = Vec::new();
    for threads in [0u32, 1, 0, 3, 0] {
        let t = Instant::now();
        let rows: Vec<SmokeRow> = bodies
            .iter()
            .map(|(e, body)| {
                let input = SurfaceInput {
                    bodies: vec![body.clone()],
                };
                let m = if threads == 0 {
                    tet_mesh(&input, &settings, &JobCtx::detached()).expect("meshed")
                } else {
                    let size = SizeField::build(&input, &settings).expect("size field");
                    let mesher = FTetWild {
                        threads,
                        ..FTetWild::default()
                    };
                    let mut m = mesher
                        .mesh(&input, &size, &JobCtx::detached())
                        .expect("meshed");
                    transfer_patches(&mut m, &input, &JobCtx::detached()).expect("tags");
                    m
                };
                SmokeRow {
                    id: e.id.clone(),
                    tets: m.elem_count(),
                    facets: m.tags.facets,
                    ambiguous: m.tags.ambiguous,
                    hash: m.content_hash(),
                }
            })
            .collect();
        eprintln!(
            "run {} (threads {threads}, {:.1} s): {}",
            runs.len() + 1,
            t.elapsed().as_secs_f64(),
            rows.iter()
                .map(|r| format!(
                    "{} {} tets {}/{} ambiguous",
                    r.id, r.tets, r.ambiguous, r.facets
                ))
                .collect::<Vec<_>>()
                .join(", ")
        );
        runs.push(rows);
    }
    for (i, run) in runs.iter().enumerate().skip(1) {
        assert_eq!(run, &runs[0], "run {} differs from run 1", i + 1);
    }
    if let Some(r) = runs[0].iter().find(|r| r.id == "l_bracket") {
        assert!(
            r.ambiguous * 100 < r.facets,
            "l_bracket: {}/{} ambiguous tags (>= 1 %)",
            r.ambiguous,
            r.facets
        );
    }
}

#[test]
#[ignore = "≥ 40 bodies, minutes: run with --release --ignored (Done-when 2/3 numbers)"]
fn corpus_full() {
    let entries = manifest();
    assert!(entries.len() >= 40, "{} corpus bodies", entries.len());
    drop(entries);
    // `AMG_FEM_CORPUS_ONLY=id,id` / `AMG_FEM_CORPUS_SKIP=id,id` select bodies (diagnosis).
    let list = |var: &str| -> Option<Vec<String>> {
        std::env::var(var)
            .ok()
            .map(|s| s.split(',').map(|x| x.trim().to_owned()).collect())
    };
    let (only, skip) = (list("AMG_FEM_CORPUS_ONLY"), list("AMG_FEM_CORPUS_SKIP"));
    run_corpus(
        |e| {
            only.as_ref().is_none_or(|o| o.contains(&e.id))
                && !skip.as_ref().is_some_and(|s| s.contains(&e.id))
        },
        "full corpus",
    );
}

#[test]
#[ignore = "timing (120k tets < 30 s): run with --release --ignored on an idle machine"]
fn corpus_120k_tets() {
    // Done-when 3 as amended 2026-12-03: the 30 s budget holds for `Auto`, which is TetGen on
    // clean input when the `tetgen` feature is on. fTetWild (the default build) misses it on
    // this case (about 65 s) and is only reported. h per mesher so both give about 120k tets
    // (TetGen's volume constraint makes about twice as many tets as fTetWild at the same h).
    let e = manifest()
        .into_iter()
        .find(|e| e.id == "flange")
        .expect("flange entry");
    let Some(body) = load(&e) else { return };
    let size = |default: f64| -> f64 {
        std::env::var("AMG_FEM_120K_SIZE")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(default)
    };
    let mut cases = vec![(MesherChoice::FTetWild, size(1.5))];
    if cfg!(feature = "tetgen") {
        cases.push((MesherChoice::Auto, size(1.9)));
    }
    for (mesher, mm) in cases {
        let settings = MeshSettings {
            size: SizeMode::Absolute { mm },
            ..MeshSettings::default()
        };
        let row = run(&e, &body, mesher, &settings);
        let st = row.result.as_ref().expect("meshed");
        eprintln!(
            "120k case ({mesher:?} -> {}): flange at {mm} mm: {} tets in {:.2} s ({} inverted, vol err {:?})",
            row.mesher, st.tets, row.secs, st.inverted, st.vol_err
        );
        assert!(
            (100_000..=150_000).contains(&st.tets),
            "{} tets: tune AMG_FEM_120K_SIZE",
            st.tets
        );
        assert_eq!(st.inverted, 0);
        if mesher == MesherChoice::Auto {
            assert!(row.secs < 30.0, "{:.2} s", row.secs);
        }
    }
}
