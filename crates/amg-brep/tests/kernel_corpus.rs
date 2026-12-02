//! S20 KH-02: the fillet corpus and the process-isolated harness.
//!
//! - `corpus_meets_the_size_targets` (Done-when 1): ≥ 200 cases, ≥ 120 synthetic from
//!   `seeds.toml`, ≥ 50 handmade, a smoke subset of about 40; owner/harvested cases under
//!   `$AMG_TESTDATA_DIR/kernel/fillet/` when that is set.
//! - `exact_volume_oracle_matches_tessellation` (Done-when 2): the `prism_vertical_edges` volume
//!   formula against a fine tessellation of OCCT's result on 20 cases.
//! - `golden_fillet_smoke` (Done-when 4): the smoke subset in worker processes (raw and, since
//!   KH-03, hardened) against
//!   `tests/golden/kernel/fillet-baseline.toml`, under 2 minutes; the `golden_` prefix puts it in
//!   CI's golden selection. `golden_fillet_smoke_catches_a_broken_case`: a baseline-passing case
//!   broken on purpose is reported as a regression.
//! - `harness_survives_crashes_and_hangs` (Done-when 5): a worker that dies with
//!   `STATUS_ACCESS_VIOLATION` (and one that aborts) inside a case gives a `Crash` record, a
//!   hanging one a `Timeout`, and the run completes. Runs without OCCT too.
//! - `full_fillet_corpus` (ignored, Done-when 3): the whole corpus, the baseline numbers.
//!
//! S20 KH-05, the loft corpus (`tests/golden/kernel/loft/`):
//! - `loft_corpus_meets_the_size_targets` (Done-when 1): ≥ 150 cases, ≥ 100 synthetic, ≥ 30
//!   handmade, every generator in the smoke subset; owner lofts under
//!   `$AMG_TESTDATA_DIR/kernel/loft/owner/` when that is set.
//! - `golden_loft_smoke` (Done-when 4): the loft smoke subset with raw `ThruSections` and raw
//!   `MakePipeShell` against `tests/golden/kernel/loft-baseline.toml`;
//!   `golden_loft_smoke_catches_a_broken_case` checks the gate fires.
//! - `full_loft_corpus` (ignored, Done-when 2 and 3): the whole corpus with both strategies,
//!   every failing case labelled with its failure class, the numbers of `kernel-metrics.md`.
//!
//! S20 KH-06: both loft runs also run the `prepared` strategy (`robust::loft::prepare`, then
//! `ThruSections` on the prepared wires) and assert that none of its records fails in a
//! preprocessing class (Done-when 1; `assert_no_preprocessing_failures`).
//!
//! S20 KH-08: both loft runs also run the `builder` strategy (`robust::loft::build`, own engine
//! → `ThruSections` → `MakePipeShell`). `full_loft_corpus` asserts its Done-when numbers
//! (`assert_builder_done_when`): ≥ 98 % success without rails and centerlines, no Ok that fails
//! BRepCheck, closure or the self-interference cross-check, sections of own and `ThruSections`
//! results within `fit_tol`, exact-oracle volumes within 1e-6 (one documented exception);
//! `golden_loft_smoke` asserts the BRepCheck part on the smoke subset.
//!
//! S20 KH-18: the builder handles rails and centerlines; `full_loft_corpus` also asserts ≥ 98 %
//! success on the whole corpus and, for railed own results, rails within `fit_tol` and no
//! tolerance above it after sewing.
//!
//! S20 KH-22, the shell corpus (`tests/golden/kernel/shell/handmade/`, `gen_shell_corpus`):
//! `golden_shell_corpus` (Done-when 2 and 3) runs all of it raw and hardened: ≥ 10
//! `shell_filleted` parts, ≥ 90 % of them valid through the hardened kernel, no hardened invalid
//! `Ok`, no regression against `tests/golden/kernel/shell-baseline.toml`; `full_shell_corpus`
//! (ignored) writes the report and rewrites the baseline.
//!
//! The worker processes are this test binary run again with `--exact worker_entry`
//! ([`WORKER_ENV`] set), which serves the harness protocol on stdin/stdout.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers outside #[test] functions"
)]

use std::path::PathBuf;
use std::process::Command;
use std::time::{Duration, Instant};

use amg_brep::robust::corpus::case::{
    Case, CaseInput, CorpusSource, ExpectOutcome, Inject, golden_kernel_dir,
};
use amg_brep::robust::corpus::fillet::{FilletGenCase, FilletGenerator};
use amg_brep::robust::corpus::harness::{
    Baseline, HarnessConfig, Outcome, Report, Strategy, Verdict, run_isolated, select, serve_stdio,
};
use amg_brep::robust::corpus::loft::{LoftGenCase, LoftGenerator, taxonomy_markdown, unlabelled};
use amg_brep::{BrepKernel, JobCtx, KernelConfig, OCCT_BACKEND, OcctKernel, TessQuality, Validate};
use amg_testkit::{TriSoup, signed_volume};

/// Set in the worker processes this binary starts.
const WORKER_ENV: &str = "AMG_KERNEL_HARNESS_WORKER";

/// The worker side: idle in a normal test run.
#[test]
fn worker_entry() {
    if std::env::var(WORKER_ENV).is_ok_and(|v| v == "1") {
        serve_stdio().expect("serve");
    }
}

fn worker() -> Command {
    let mut c = Command::new(std::env::current_exe().expect("test binary"));
    c.args([
        "worker_entry",
        "--exact",
        "--nocapture",
        "--test-threads",
        "1",
    ])
    .env(WORKER_ENV, "1");
    c
}

fn baseline_path() -> PathBuf {
    golden_kernel_dir().join("fillet-baseline.toml")
}

fn loft_baseline_path() -> PathBuf {
    golden_kernel_dir().join("loft-baseline.toml")
}

/// Whether `path` is an un-fetched git-LFS pointer (the corpus `.brep` files are not in LFS
/// today; this keeps the test honest if they move there).
fn is_lfs_pointer(path: &std::path::Path) -> bool {
    std::fs::read(path).is_ok_and(|b| b.starts_with(b"version https://git-lfs.github.com/spec/v1"))
}

/// The fillet corpus, without cases whose inputs are un-fetched LFS pointers (which fail
/// instead with `AMG_REQUIRE_TESTDATA=1`).
fn corpus() -> Vec<Case> {
    load(&CorpusSource::fillet(), "fillet")
}

/// The loft corpus (KH-05), filtered as [`corpus`].
fn loft_corpus() -> Vec<Case> {
    load(&CorpusSource::loft(), "loft")
}

fn load(source: &CorpusSource, name: &str) -> Vec<Case> {
    let require = std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1");
    match std::env::var_os("AMG_TESTDATA_DIR") {
        None => eprintln!("SKIP: owner/harvested {name} cases need AMG_TESTDATA_DIR (unset)"),
        Some(d) => {
            let owner = PathBuf::from(d).join("kernel").join(name).join("owner");
            if !owner.is_dir() {
                eprintln!(
                    "SKIP: no owner {name} cases ({} is absent)",
                    owner.display()
                );
            }
        }
    }
    source
        .load()
        .expect("corpus")
        .into_iter()
        .filter(|c| match &c.input {
            CaseInput::Dir { dir, .. } => {
                let input = dir.join("inputs").join("0.brep");
                let pointer = is_lfs_pointer(&input);
                assert!(
                    !(pointer && require),
                    "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                    input.display()
                );
                if pointer {
                    eprintln!("SKIP: {} is an un-fetched git-LFS pointer", input.display());
                }
                !pointer
            }
            CaseInput::Fillet(_) | CaseInput::Loft(_) => true,
        })
        .collect()
}

fn cfg(jobs: usize) -> HarnessConfig {
    HarnessConfig {
        jobs,
        ..HarnessConfig::default()
    }
}

#[test]
fn corpus_meets_the_size_targets() {
    let cases = corpus();
    let synthetic = cases.iter().filter(|c| c.source == "synthetic").count();
    let handmade = cases.iter().filter(|c| c.source == "handmade").count();
    let smoke = cases.iter().filter(|c| c.has_tag("smoke")).count();
    eprintln!(
        "fillet corpus: {} cases, {synthetic} synthetic, {handmade} handmade, {smoke} smoke",
        cases.len()
    );
    assert!(cases.len() >= 200, "{} cases", cases.len());
    assert!(synthetic >= 120, "{synthetic} synthetic");
    assert!(handmade >= 50, "{handmade} handmade");
    assert!((30..=50).contains(&smoke), "{smoke} smoke cases");
    for g in FilletGenerator::ALL {
        assert!(
            cases
                .iter()
                .any(|c| c.has_tag(g.name()) && c.has_tag("smoke")),
            "no smoke case of {}",
            g.name()
        );
    }
    for c in cases.iter().filter(|c| c.source == "handmade") {
        let CaseInput::Dir { dir, op } = &c.input else {
            panic!("{} is not a directory case", c.id);
        };
        let name = dir.file_name().unwrap().to_string_lossy();
        assert_eq!(c.id, format!("fillet/handmade/{name}"));
        assert!(dir.join(op).is_file() && dir.join("inputs").join("0.brep").is_file());
    }
    let clean = cases
        .iter()
        .filter(|c| c.expect.outcome == ExpectOutcome::CleanFailure)
        .count();
    assert!(clean >= 20, "{clean} clean-failure cases");
}

#[test]
fn handmade_cases_load_and_keep_their_edge_indices() {
    // Every op.json edge keeps its index after the `.brep` round trip (fingerprints match).
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig::default());
    for c in corpus().iter().filter(|c| c.source == "handmade") {
        let p = c.prepare(&k).unwrap_or_else(|e| panic!("{}: {e}", c.id));
        assert_eq!(p.inputs.len(), 1, "{}", c.id);
    }
}

#[test]
fn generated_cases_are_deterministic() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig::default());
    for generator in FilletGenerator::ALL {
        let case = Case::synthetic(FilletGenCase { generator, seed: 3 });
        let a = case.prepare(&k).unwrap();
        let b = case.prepare(&k).unwrap();
        assert_eq!(
            serde_json::to_string(&a.op).unwrap(),
            serde_json::to_string(&b.op).unwrap()
        );
        let text = |s: &amg_brep::Shape| {
            let mut v = Vec::new();
            s.write_text(&mut v).unwrap();
            v
        };
        assert_eq!(text(&a.inputs[0]), text(&b.inputs[0]), "{}", case.id);
    }
}

#[test]
fn exact_volume_oracle_matches_tessellation() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    });
    let q = TessQuality {
        linear: 2e-4,
        angular: 0.01,
        relative: false,
        min_size: 0.0,
        max_linear_abs: None,
    };
    let ctx = JobCtx::detached();
    let mut worst: f64 = 0.0;
    let mut worst_props: f64 = 0.0;
    for seed in 0..20 {
        let case = FilletGenCase {
            generator: FilletGenerator::PrismVerticalEdges,
            seed,
        };
        let built = case.build(&k).unwrap();
        let oracle = built.expect.volume.unwrap();
        let out = k
            .fillet(&built.input, &built.edges, &built.opts, &ctx)
            .unwrap_or_else(|e| panic!("seed {seed}: {e}"));
        let mesh = k.tessellate(&out.shape, &q, &ctx).unwrap();
        // The divergence theorem needs a geometrically closed surface, not shared vertices,
        // so the per-face triangles are used as they are.
        let tris = &mesh.tris;
        let v_mesh = signed_volume(TriSoup {
            positions: &mesh.positions,
            triangles: tris,
        });
        let v_props = k.mass_props(&out.shape).unwrap().volume;
        let rel = (v_mesh - oracle).abs() / oracle;
        let rel_props = (v_props - oracle).abs() / oracle;
        eprintln!(
            "seed {seed:2}: {} fillets, oracle {oracle:.6}, mesh {v_mesh:.6} ({rel:.2e}), \
             mass props {v_props:.9} ({rel_props:.2e}), {} triangles",
            built.edges.len(),
            tris.len()
        );
        assert!(
            rel <= 1e-4,
            "seed {seed}: tessellation {v_mesh} vs oracle {oracle}"
        );
        assert!(
            rel_props <= 1e-9,
            "seed {seed}: mass props {v_props} vs {oracle}"
        );
        worst = worst.max(rel);
        worst_props = worst_props.max(rel_props);
    }
    eprintln!("worst relative deviation: tessellation {worst:.2e}, mass props {worst_props:.2e}");
}

fn injected(id: &str, inject: Option<Inject>) -> Case {
    let mut c = Case::synthetic(FilletGenCase {
        generator: FilletGenerator::PrismVerticalEdges,
        seed: 0,
    });
    c.id = id.to_owned();
    c.inject = inject;
    c
}

#[test]
fn harness_survives_crashes_and_hangs() {
    let cases = vec![
        injected("before", None),
        injected("access-violation", Some(Inject::AccessViolation)),
        injected("after-crash", None),
        injected("abort", Some(Inject::Abort)),
        injected("hang", Some(Inject::Hang)),
        injected("last", None),
    ];
    let config = HarnessConfig {
        jobs: 1,
        timeout: Duration::from_secs(5),
        ..HarnessConfig::default()
    };
    let start = Instant::now();
    let records = run_isolated(&cases, &config, &worker).unwrap();
    eprintln!("{} records in {:?}", records.len(), start.elapsed());
    let ids: Vec<&str> = records.iter().map(|r| r.id.as_str()).collect();
    assert_eq!(
        ids,
        [
            "before",
            "access-violation",
            "after-crash",
            "abort",
            "hang",
            "last"
        ]
    );
    let av = &records[1];
    assert_eq!(
        (av.outcome, av.verdict),
        (Outcome::Crash, Verdict::Crash),
        "{av:?}"
    );
    let msg = av.message.as_deref().unwrap();
    assert!(msg.contains("during op"), "{msg}");
    if cfg!(windows) {
        assert!(msg.contains("0xc0000005"), "{msg}");
    }
    assert_eq!(records[3].outcome, Outcome::Crash);
    assert_eq!(records[4].outcome, Outcome::Timeout);
    // The cases after a crash or hang run in a fresh worker as normal.
    let normal = if OCCT_BACKEND {
        Verdict::ValidOk
    } else {
        Verdict::SetupError
    };
    for i in [0, 2, 5] {
        assert_eq!(records[i].verdict, normal, "{:?}", records[i]);
    }
    let report = Report::new(records, vec!["injected".to_owned()]);
    let all = &report.summary(Strategy::Raw).unwrap().all;
    assert_eq!((all.crashes, all.timeouts), (2, 1));
}

fn smoke_run(cases: &[Case]) -> (Vec<amg_brep::robust::corpus::harness::CaseRecord>, Duration) {
    let start = Instant::now();
    let records = run_isolated(cases, &cfg(4), &worker).unwrap();
    (records, start.elapsed())
}

#[test]
fn golden_fillet_smoke() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: the fillet smoke subset needs the occt feature");
        return;
    }
    let cases = select(corpus(), &["smoke".to_owned()], None);
    // Both strategies: the baseline guards the KH-03 chain (`hardened`) as well as raw OCCT.
    let start = Instant::now();
    let both = HarnessConfig {
        strategies: Strategy::ALL.to_vec(),
        ..cfg(4)
    };
    let records = run_isolated(&cases, &both, &worker).unwrap();
    let elapsed = start.elapsed();
    let report = Report::new(records, vec!["fillet smoke".to_owned()]);
    eprintln!(
        "{}\n{} cases in {elapsed:?}",
        report.markdown(&[]),
        cases.len()
    );
    let base = Baseline::load(&baseline_path()).unwrap();
    let regressions = base.regressions(&report.cases);
    assert!(
        regressions.is_empty(),
        "baseline-passing cases now fail: {regressions:#?}"
    );
    // Every smoke case is in the baseline run, and most of them pass there.
    let passing = base.passing(Strategy::Raw);
    let in_base = cases
        .iter()
        .filter(|c| passing.contains(c.id.as_str()))
        .count();
    assert!(
        in_base * 10 >= cases.len() * 9,
        "{in_base} of {} smoke cases pass in the baseline",
        cases.len()
    );
    assert!(
        elapsed < Duration::from_secs(120),
        "smoke run took {elapsed:?}"
    );
}

#[test]
fn golden_fillet_smoke_catches_a_broken_case() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let base = Baseline::load(&baseline_path()).unwrap();
    let passing = base.passing(Strategy::Raw);
    let good = |c: &Case| {
        c.has_tag("smoke")
            && passing.contains(c.id.as_str())
            && c.expect.outcome == ExpectOutcome::Success
    };
    let all = corpus();
    let synthetic: Vec<Case> = all
        .iter()
        .filter(|c| good(c) && c.source == "synthetic")
        .take(2)
        .cloned()
        .collect();
    let handmade: Vec<Case> = all
        .iter()
        .filter(|c| good(c) && c.source == "handmade" && c.expect.volume.is_some())
        .take(2)
        .cloned()
        .collect();
    let mut cases = [synthetic, handmade].concat();
    assert_eq!(cases.len(), 4);
    // Break two baseline-passing cases on purpose: the op of one fails, the other's result no
    // longer matches its (edited) volume oracle.
    cases[0].inject = Some(Inject::NotDone);
    let v = cases[2].expect.volume.unwrap();
    cases[2].expect.volume = Some(v * 1.01);
    let (records, _) = smoke_run(&cases);
    let regressions = base.regressions(&records);
    let ids: Vec<&str> = regressions.iter().map(|r| r.id.as_str()).collect();
    assert_eq!(
        ids,
        [cases[0].id.as_str(), cases[2].id.as_str()],
        "{regressions:#?}"
    );
    assert_eq!(regressions[0].verdict, Verdict::ClassifiedErr);
    assert_eq!(regressions[1].verdict, Verdict::InvalidOk);
    assert!(records[1].passed && records[3].passed);
}

/// The whole corpus (Done-when 3). Writes the report to `$AMG_HARNESS_REPORT` (default
/// `<target tmp>/fillet-harness.json`) and, with `AMG_HARNESS_WRITE_BASELINE=1`, rewrites the
/// baseline file.
#[test]
#[ignore = "full corpus (about 220 cases); run before closing a fillet hardening WP"]
fn full_fillet_corpus() {
    if !OCCT_BACKEND {
        panic!("the full corpus run needs the occt feature");
    }
    let cases = corpus();
    let start = Instant::now();
    let cfg = HarnessConfig {
        strategies: Strategy::ALL.to_vec(),
        ..cfg(4)
    };
    let records = run_isolated(&cases, &cfg, &worker).unwrap();
    let elapsed = start.elapsed();
    // KH-03 Done-when 2 and 3: the chain returns no invalid `Ok`, and every error it returns
    // names ≥ 1 failing edge and a meaningful class (a crash ends the worker before any answer).
    for r in records.iter().filter(|r| r.strategy == Strategy::Hardened) {
        assert_ne!(r.verdict, Verdict::InvalidOk, "{}: {:?}", r.id, r.problems);
        if r.outcome == Outcome::Err {
            let classified = r
                .failure_class
                .is_some_and(amg_brep::robust::corpus::harness::is_classified);
            assert!(
                classified && !r.offending.is_empty(),
                "{}: {:?} {:?}",
                r.id,
                r.failure_class,
                r.offending
            );
        }
    }
    let report = Report::new(
        records,
        vec!["fillet corpus (seeds.toml + handmade)".to_owned()],
    );
    eprintln!(
        "{}\n{} cases in {elapsed:?}",
        report.markdown(&[
            "synthetic",
            "handmade",
            "smoke",
            "prism_vertical_edges",
            "prism_mixed_edges",
            "boolean_stack",
            "radius_too_large",
            "corner3",
            "concave",
            "near_limit",
        ]),
        cases.len()
    );
    for r in report.cases.iter().filter(|r| !r.passed) {
        eprintln!(
            "not passing: {} {} {:?} {:?} {}",
            r.strategy.name(),
            r.id,
            r.verdict,
            r.failure_class,
            r.message.clone().unwrap_or_else(|| r.problems.join("; "))
        );
    }
    let path = std::env::var_os("AMG_HARNESS_REPORT").map_or_else(
        || PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("fillet-harness.json"),
        PathBuf::from,
    );
    report.write(&path).unwrap();
    eprintln!("report: {}", path.display());
    if std::env::var("AMG_HARNESS_WRITE_BASELINE").is_ok_and(|v| v == "1") {
        let text = Baseline::from_records(&report.cases).to_toml().unwrap();
        std::fs::write(baseline_path(), text).unwrap();
        eprintln!("baseline rewritten: {}", baseline_path().display());
    } else {
        let base = Baseline::load(&baseline_path()).unwrap();
        let regressions = base.regressions(&report.cases);
        assert!(regressions.is_empty(), "{regressions:#?}");
    }
}

// ---------------------------------------------------------------------------------------------
// KH-05: the loft corpus

#[test]
fn loft_corpus_meets_the_size_targets() {
    let cases = loft_corpus();
    let synthetic = cases.iter().filter(|c| c.source == "synthetic").count();
    let handmade = cases.iter().filter(|c| c.source == "handmade").count();
    let owner = cases.iter().filter(|c| c.source == "owner").count();
    let smoke = cases.iter().filter(|c| c.has_tag("smoke")).count();
    eprintln!(
        "loft corpus: {} cases, {synthetic} synthetic, {handmade} handmade, {owner} owner, \
         {smoke} smoke",
        cases.len()
    );
    assert!(cases.len() >= 150, "{} cases", cases.len());
    assert!(synthetic >= 100, "{synthetic} synthetic");
    assert!(handmade >= 30, "{handmade} handmade");
    assert!((30..=50).contains(&smoke), "{smoke} smoke cases");
    for g in LoftGenerator::ALL {
        assert!(
            cases
                .iter()
                .any(|c| c.has_tag(g.name()) && c.has_tag("smoke")),
            "no smoke case of {}",
            g.name()
        );
    }
    for c in cases.iter().filter(|c| c.source == "handmade") {
        let CaseInput::Dir { dir, op } = &c.input else {
            panic!("{} is not a directory case", c.id);
        };
        let name = dir.file_name().unwrap().to_string_lossy();
        assert_eq!(c.id, format!("loft/handmade/{name}"));
        assert!(dir.join(op).is_file() && dir.join("inputs").join("0.brep").is_file());
        assert!(c.has_tag("loft"), "{}", c.id);
    }
    // Every preprocessing hazard is in the corpus, and the exact oracles are well represented.
    for h in amg_brep::robust::corpus::loft::Hazard::ALL {
        assert!(
            cases.iter().any(|c| c.has_tag(h.name())),
            "no case with hazard {}",
            h.name()
        );
    }
    let exact = cases.iter().filter(|c| c.expect.volume.is_some()).count();
    assert!(exact >= 40, "{exact} cases with an exact volume");
}

#[test]
fn loft_cases_prepare_and_are_deterministic() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig::default());
    for c in loft_corpus().iter().filter(|c| c.source == "handmade") {
        let p = c.prepare(&k).unwrap_or_else(|e| panic!("{}: {e}", c.id));
        assert!(!p.inputs.is_empty(), "{}", c.id);
        if c.has_tag("centerline") {
            assert!(p.spine.is_some(), "{}", c.id);
        }
        if c.has_tag("rails") {
            assert!(!p.rails.is_empty(), "{}", c.id);
        }
    }
    let text = |s: &amg_brep::Shape| {
        let mut v = Vec::new();
        s.write_text(&mut v).unwrap();
        v
    };
    for generator in LoftGenerator::ALL {
        let case = Case::loft_synthetic(LoftGenCase { generator, seed: 3 });
        let a = case.prepare(&k).unwrap();
        let b = case.prepare(&k).unwrap();
        assert_eq!(
            serde_json::to_string(&a.op).unwrap(),
            serde_json::to_string(&b.op).unwrap()
        );
        for (x, y) in a.inputs.iter().zip(&b.inputs) {
            assert_eq!(text(x), text(y), "{}", case.id);
        }
    }
}

/// KH-06 Done-when 1: no `prepared` record fails in a preprocessing class.
fn assert_no_preprocessing_failures(records: &[amg_brep::robust::corpus::harness::CaseRecord]) {
    use amg_brep::robust::corpus::loft::LoftStage;
    let bad: Vec<String> = records
        .iter()
        .filter(|r| r.strategy == Strategy::Prepared && !r.passed)
        .filter(|r| {
            r.loft_failure
                .is_some_and(|f| f.stage() == LoftStage::Preprocessing)
        })
        .map(|r| {
            format!(
                "{} {:?}: {}",
                r.id,
                r.loft_failure.map(|f| f.name()),
                r.message.clone().unwrap_or_else(|| r.problems.join("; "))
            )
        })
        .collect();
    assert!(bad.is_empty(), "prepared preprocessing failures: {bad:#?}");
}

/// The exact-oracle case whose own skin is re-approximated by `amg_nurbs`' G1 repair at its
/// tangent-merged seam (sections within 6.1e-7 mm, volume 2.4e-5 low; KH-08 log).
const BUILDER_VOLUME_EXCEPTIONS: [&str; 1] = ["loft/handmade/circle-3-arcs-to-4-arcs"];

/// KH-08: the `builder` records of a loft run. With `full`, Done-when 1 and 3 (the success
/// rate excluding rails and centerlines, section and volume accuracy); always Done-when 2: no
/// `Ok` with a problem other than an excepted volume.
fn assert_builder_done_when(records: &[amg_brep::robust::corpus::harness::CaseRecord], full: bool) {
    use amg_brep::robust::loft::LoftEngine;
    let builder: Vec<_> = records
        .iter()
        .filter(|r| r.strategy == Strategy::Builder)
        .collect();
    let invalid: Vec<String> = builder
        .iter()
        .filter(|r| r.verdict == Verdict::InvalidOk)
        .filter(|r| {
            !(BUILDER_VOLUME_EXCEPTIONS.contains(&r.id.as_str())
                && r.problems.iter().all(|p| p.starts_with("volume ")))
        })
        .map(|r| format!("{}: {}", r.id, r.problems.join("; ")))
        .collect();
    assert!(invalid.is_empty(), "invalid builder Ok: {invalid:#?}");
    if !full {
        return;
    }
    let scope: Vec<_> = builder
        .iter()
        .filter(|r| r.expect == ExpectOutcome::Success)
        .filter(|r| !r.has_tag("loft_rails") && !r.has_tag("rails"))
        .filter(|r| !r.has_tag("loft_centerline") && !r.has_tag("centerline"))
        .collect();
    let passed = scope.iter().filter(|r| r.passed).count();
    #[allow(clippy::cast_precision_loss, reason = "case counts")]
    let rate = passed as f64 / scope.len() as f64;
    eprintln!(
        "builder without rails/centerline: {passed} / {} = {:.1} %",
        scope.len(),
        100.0 * rate
    );
    assert!(rate >= 0.98, "builder success {rate}");
    // KH-18 Done-when 1: the whole corpus, rails and centerlines included.
    let all: Vec<_> = builder
        .iter()
        .filter(|r| r.expect == ExpectOutcome::Success)
        .collect();
    let all_passed = all.iter().filter(|r| r.passed).count();
    #[allow(clippy::cast_precision_loss, reason = "case counts")]
    let all_rate = all_passed as f64 / all.len() as f64;
    eprintln!(
        "builder, whole corpus: {all_passed} / {} = {:.1} %",
        all.len(),
        100.0 * all_rate
    );
    assert!(all_rate >= 0.98, "builder success {all_rate}");
    // KH-18 Done-when 2: rails within fit_tol, sewing adds no tolerance above it.
    for r in builder
        .iter()
        .filter(|r| r.has_tag("rails") && r.passed)
        .filter(|r| matches!(r.engine, Some(LoftEngine::Own | LoftEngine::OcctGordon)))
    {
        let rail = r.rail_dev.unwrap_or(f64::INFINITY);
        assert!(rail <= 1e-5, "{}: rail deviation {rail}", r.id);
        let tol = r.max_tolerance.unwrap_or(f64::INFINITY);
        assert!(tol <= 1e-5, "{}: tolerance {tol}", r.id);
    }
    for r in &builder {
        let Some(engine) = r.engine else { continue };
        let dev = r.section_dev.unwrap_or(0.0);
        if matches!(engine, LoftEngine::Own | LoftEngine::OcctThruSections) {
            assert!(dev <= 1e-5, "{}: section deviation {dev}", r.id);
        }
        if let Some(v) = r.volume_dev
            && r.has_tag("exact")
            && !BUILDER_VOLUME_EXCEPTIONS.contains(&r.id.as_str())
        {
            assert!(v.abs() <= 1e-6, "{}: volume deviation {v}", r.id);
        }
    }
}

/// KH-06, S20 Open question 5: the angles at every segment joint of every loft corpus section,
/// to place the tangent-merge threshold (`robust::loft::MERGE_ANGLE`) in the gap between G1
/// joints and corners.
#[test]
#[ignore = "measurement for kernel-metrics.md (builds every loft case)"]
fn loft_corpus_joint_angles() {
    use amg_brep::nurbs_conv::wire_to_chain;
    use amg_brep::robust::corpus::loft::section_wires;
    if !OCCT_BACKEND {
        panic!("needs the occt feature");
    }
    let k = OcctKernel::new(KernelConfig::default());
    let mut angles: Vec<f64> = Vec::new();
    for c in loft_corpus() {
        let Ok(p) = c.prepare(&k) else { continue };
        for w in section_wires(&p.op, &p.inputs) {
            let Ok(chain) = wire_to_chain(w) else {
                continue;
            };
            let n = chain.len();
            let closed = chain[0].start().distance(chain[n - 1].end()) < 1e-5;
            let joints = if closed { n } else { n - 1 };
            for j in 0..joints {
                let (a, b) = (&chain[j], &chain[(j + 1) % n]);
                let ta = a.derivs(a.domain().1, 1)[1].normalize();
                let tb = b.derivs(b.domain().0, 1)[1].normalize();
                angles.push(ta.cross(tb).length().atan2(ta.dot(tb)));
            }
        }
    }
    angles.sort_by(f64::total_cmp);
    let below = |x: f64| angles.iter().filter(|a| **a <= x).count();
    let g1_max = angles
        .iter()
        .copied()
        .filter(|a| *a <= 1e-3)
        .fold(0.0, f64::max);
    let corner_min = angles
        .iter()
        .copied()
        .find(|a| *a > 1e-3)
        .unwrap_or(f64::NAN);
    eprintln!(
        "{} joints: <= 1e-12: {}, <= 1e-9: {}, <= 1e-6: {}, <= 1e-4: {}, <= 1e-3: {};          largest G1 joint {g1_max:.3e} rad, smallest corner {corner_min:.3e} rad",
        angles.len(),
        below(1e-12),
        below(1e-9),
        below(1e-6),
        below(1e-4),
        below(1e-3)
    );
    // The merge angle sits in the gap.
    assert!(g1_max <= amg_brep::robust::loft::MERGE_ANGLE);
    assert!(corner_min > 1e-2);
}

fn loft_cfg() -> HarnessConfig {
    HarnessConfig {
        strategies: Strategy::LOFT.to_vec(),
        ..cfg(4)
    }
}

#[test]
fn golden_loft_smoke() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: the loft smoke subset needs the occt feature");
        return;
    }
    let cases = select(loft_corpus(), &["smoke".to_owned()], None);
    let start = Instant::now();
    let records = run_isolated(&cases, &loft_cfg(), &worker).unwrap();
    let elapsed = start.elapsed();
    let report = Report::new(records, vec!["loft smoke".to_owned()]);
    eprintln!(
        "{}\n\n{}\n{} cases in {elapsed:?}",
        report.markdown(&[]),
        taxonomy_markdown(&report.cases),
        cases.len()
    );
    for r in &report.cases {
        assert!(
            !unlabelled(r),
            "{} ({}) failed without a label",
            r.id,
            r.strategy.name()
        );
    }
    assert_no_preprocessing_failures(&report.cases);
    assert_builder_done_when(&report.cases, false);
    let base = Baseline::load(&loft_baseline_path()).unwrap();
    let regressions = base.regressions(&report.cases);
    assert!(
        regressions.is_empty(),
        "baseline-passing loft cases now fail: {regressions:#?}"
    );
    // Every smoke case was in the baseline run.
    let raw = base.strategy.get("raw").map_or(0, |e| e.cases);
    assert!(raw >= cases.len(), "baseline has {raw} cases");
    assert!(
        elapsed < Duration::from_secs(120),
        "loft smoke run took {elapsed:?}"
    );
}

#[test]
fn golden_loft_smoke_catches_a_broken_case() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let base = Baseline::load(&loft_baseline_path()).unwrap();
    let passing = base.passing(Strategy::Raw);
    let all = loft_corpus();
    let good = |c: &&Case| {
        c.has_tag("smoke")
            && passing.contains(c.id.as_str())
            && c.expect.outcome == ExpectOutcome::Success
            && c.expect.volume.is_some()
    };
    // A synthetic case (its oracle is rebuilt from the seed in the worker) and two handmade
    // ones (their oracle comes from `case.toml`, so an edited one reaches the worker).
    let synthetic = all.iter().filter(good).find(|c| c.source == "synthetic");
    let handmade = all
        .iter()
        .filter(good)
        .filter(|c| c.source == "handmade")
        .take(2);
    let mut cases: Vec<Case> = synthetic.into_iter().chain(handmade).cloned().collect();
    assert_eq!(cases.len(), 3, "three baseline-passing exact smoke cases");
    // The op of the first fails, the second's (edited) oracle no longer matches; the third is
    // untouched.
    cases[0].inject = Some(Inject::NotDone);
    let v = cases[1].expect.volume.unwrap();
    cases[1].expect.volume = Some(v * 1.01);
    let cfg = HarnessConfig {
        strategies: vec![Strategy::Raw],
        ..cfg(2)
    };
    let records = run_isolated(&cases, &cfg, &worker).unwrap();
    let regressions = base.regressions(&records);
    let ids: Vec<&str> = regressions.iter().map(|r| r.id.as_str()).collect();
    assert_eq!(
        ids,
        [cases[0].id.as_str(), cases[1].id.as_str()],
        "{regressions:#?}"
    );
    assert!(records[2].passed, "{:?}", records[2]);
    // The broken cases are labelled.
    assert!(records[0].loft_failure.is_some() && records[1].loft_failure.is_some());
}

/// The whole loft corpus with raw `ThruSections` and raw `MakePipeShell` (Done-when 2 and 3).
/// Writes the report to `$AMG_HARNESS_REPORT` (default `<target tmp>/loft-harness.json`) and,
/// with `AMG_HARNESS_WRITE_BASELINE=1`, rewrites the loft baseline file.
#[test]
#[ignore = "full loft corpus (about 160 cases x 2 strategies); run before closing a loft hardening WP"]
fn full_loft_corpus() {
    if !OCCT_BACKEND {
        panic!("the full corpus run needs the occt feature");
    }
    let cases = loft_corpus();
    let start = Instant::now();
    let records = run_isolated(&cases, &loft_cfg(), &worker).unwrap();
    let elapsed = start.elapsed();
    let report = Report::new(
        records,
        vec!["loft corpus (seeds.toml + handmade)".to_owned()],
    );
    eprintln!(
        "{}\n\n{}\n{} cases in {elapsed:?}",
        report.markdown(&[
            "synthetic",
            "handmade",
            "smoke",
            "loft_translated",
            "loft_similar_ruled",
            "loft_random_stack",
            "loft_tangent_chains",
            "loft_apex",
            "loft_rails",
            "loft_centerline",
            "exact",
            "ruled",
            "smooth",
            "orientation",
            "start_vertex",
            "edge_count",
            "tangent_chain",
            "point_section",
            "coincident",
            "open_closed",
            "g1",
            "centerline",
            "rails",
        ]),
        taxonomy_markdown(&report.cases),
        cases.len()
    );
    for r in report.cases.iter().filter(|r| !r.passed) {
        eprintln!(
            "not passing: {} {} {:?} {:?} {:?} {}",
            r.strategy.name(),
            r.id,
            r.verdict,
            r.loft_failure.map(|f| f.name()),
            r.failure_class,
            r.message.clone().unwrap_or_else(|| r.problems.join("; "))
        );
    }
    assert_no_preprocessing_failures(&report.cases);
    assert_builder_done_when(&report.cases, true);
    for r in &report.cases {
        assert_ne!(r.verdict, Verdict::SetupError, "{}: {:?}", r.id, r.message);
        assert!(
            !unlabelled(r),
            "{} ({}) failed without a label",
            r.id,
            r.strategy.name()
        );
    }
    let path = std::env::var_os("AMG_HARNESS_REPORT").map_or_else(
        || PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("loft-harness.json"),
        PathBuf::from,
    );
    report.write(&path).unwrap();
    eprintln!("report: {}", path.display());
    if std::env::var("AMG_HARNESS_WRITE_BASELINE").is_ok_and(|v| v == "1") {
        let text = Baseline::from_records(&report.cases)
            .to_toml_with(LOFT_BASELINE_HEADER)
            .unwrap();
        std::fs::write(loft_baseline_path(), text).unwrap();
        eprintln!("baseline rewritten: {}", loft_baseline_path().display());
    } else {
        let base = Baseline::load(&loft_baseline_path()).unwrap();
        let regressions = base.regressions(&report.cases);
        assert!(regressions.is_empty(), "{regressions:#?}");
    }
}

const LOFT_BASELINE_HEADER: &str = "\
# KH-05 loft regression baseline: the case ids each strategy passes (raw = OCCT ThruSections,
# pipe_shell = OCCT MakePipeShell through every section, prepared = OCCT ThruSections on the
# sections prepared by robust::loft::prepare, KH-06; builder = the loft builder
# robust::loft::build, KH-08). Regenerate after a run on the full
# corpus with the ignored test `kernel_corpus::full_loft_corpus` and AMG_HARNESS_WRITE_BASELINE=1,
# or `kernel-harness run --loft --write-baseline <this file>`.
# Never drop an id to make a regression pass.
";

#[test]
fn loft_g1_check_sees_a_crease() {
    // A loft of 3-arc circles is G1 across its lateral edges; one of 40-gons has 9° creases,
    // which the check reports (they are below its 15° "intended sharp edge" cut-off).
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    use amg_brep::robust::corpus::loft::{
        G1_TOL, LoftPart, Profile, Section, build_part, frame, g1_max,
    };
    use amg_brep::{LoftSection, Point3, Vec3};
    let k = OcctKernel::new(KernelConfig::default());
    let ctx = JobCtx::detached();
    let run = |profile: Profile| {
        let at = |z: f64, s: f64| {
            Section::Wire(amg_brep::robust::corpus::loft::SectionSpec {
                frame: frame(Point3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, 0.0),
                profile: amg_brep::robust::corpus::loft::scaled(&profile, s),
                shift: 0,
                reversed: false,
            })
        };
        let part = LoftPart::new(vec![at(0.0, 1.0), at(10.0, 1.3), at(20.0, 0.9)]);
        let built =
            build_part(&k, &part, amg_brep::robust::corpus::case::Expect::success()).unwrap();
        assert!(
            built
                .sections
                .iter()
                .all(|s| matches!(s, LoftSection::Wire(_)))
        );
        let out = k
            .thru_sections(&built.wires, &built.sections, &built.opts, &ctx)
            .unwrap();
        g1_max(&k, &out.shape)
    };
    let smooth = run(Profile::Circle { r: 5.0, arcs: 3 });
    let creased = run(Profile::Ngon {
        n: 40,
        r: 5.0,
        splits: 1,
    });
    eprintln!("g1_max: circle in 3 arcs {smooth:.3e} rad, 40-gon {creased:.3e} rad");
    assert!(smooth <= G1_TOL, "{smooth}");
    let nine = 9.0_f64.to_radians();
    assert!((creased - nine).abs() < 0.01, "{creased} vs {nine}");
}

// ---- S20 KH-22: the shell corpus (`tests/golden/kernel/shell/`) ---------------------------

fn shell_baseline_path() -> PathBuf {
    golden_kernel_dir().join("shell-baseline.toml")
}

const SHELL_BASELINE_HEADER: &str = "\
# KH-22 shell regression baseline: the case ids each strategy passes (raw = OCCT MakeThickSolid,
# hardened = the shell chain robust::shell::shell). Regenerate after a run on the shell corpus with
# `cargo run -p amg-brep --features occt --example kernel-harness -- run --shell --strategy all --write-baseline <this file>`
# (or the ignored test `kernel_corpus::full_shell_corpus` with AMG_HARNESS_WRITE_BASELINE=1).
# Never drop an id to make a regression pass.
";

/// The shell corpus (26 cases), raw and hardened, in worker processes.
fn shell_run() -> (Report, Duration) {
    let cases = load(&CorpusSource::shell(), "shell");
    let cfg = HarnessConfig {
        strategies: Strategy::ALL.to_vec(),
        ..cfg(4)
    };
    let start = Instant::now();
    let records = run_isolated(&cases, &cfg, &worker).unwrap();
    let elapsed = start.elapsed();
    let report = Report::new(records, vec!["shell".to_owned()]);
    eprintln!(
        "{}\n{} cases in {elapsed:?}",
        report.markdown(&[
            "shell_filleted",
            "collapse",
            "tangent_opening",
            "inward",
            "outward",
            "hollow",
            "sharp",
            "smoke",
        ]),
        cases.len()
    );
    (report, elapsed)
}

/// KH-22 Done-when 2 and 3 on the whole shell corpus (a few seconds, so not ignored; the
/// `golden_` prefix puts it in CI's golden selection): ≥ 10 `shell_filleted` parts, ≥ 90 % of
/// them valid through the hardened kernel, no hardened invalid `Ok`, and no baseline-passing
/// case of either strategy failing.
#[test]
fn golden_shell_corpus() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: the shell corpus needs the occt feature");
        return;
    }
    let (report, elapsed) = shell_run();
    let hardened: Vec<_> = report
        .cases
        .iter()
        .filter(|r| r.strategy == Strategy::Hardened)
        .collect();
    let filleted: Vec<_> = hardened
        .iter()
        .filter(|r| r.has_tag("shell_filleted"))
        .collect();
    let passed = filleted.iter().filter(|r| r.passed).count();
    #[allow(clippy::cast_precision_loss, reason = "small counts")]
    let rate = passed as f64 / filleted.len().max(1) as f64;
    eprintln!(
        "shell_filleted, hardened: {passed} / {} ({:.1} %)",
        filleted.len(),
        100.0 * rate
    );
    assert!(
        filleted.len() >= 10,
        "{} shell_filleted parts",
        filleted.len()
    );
    assert!(rate >= 0.9, "shell_filleted success {:.1} %", 100.0 * rate);
    for r in &hardened {
        assert_ne!(r.verdict, Verdict::InvalidOk, "{}: invalid Ok", r.id);
    }
    let base = Baseline::load(&shell_baseline_path()).unwrap();
    let regressions = base.regressions(&report.cases);
    assert!(
        regressions.is_empty(),
        "baseline-passing shell cases now fail: {regressions:#?}"
    );
    assert!(
        elapsed < Duration::from_secs(120),
        "shell corpus run took {elapsed:?}"
    );
}

/// The shell corpus with the report written to `$AMG_HARNESS_REPORT` (default
/// `<target tmp>/shell-harness.json`) and, with `AMG_HARNESS_WRITE_BASELINE=1`, the baseline
/// rewritten.
#[test]
#[ignore = "rewrites the shell baseline with AMG_HARNESS_WRITE_BASELINE=1; golden_shell_corpus checks it"]
fn full_shell_corpus() {
    if !OCCT_BACKEND {
        panic!("the shell corpus run needs the occt feature");
    }
    let (report, _) = shell_run();
    let path = std::env::var_os("AMG_HARNESS_REPORT").map_or_else(
        || std::env::temp_dir().join("shell-harness.json"),
        PathBuf::from,
    );
    report.write(&path).unwrap();
    eprintln!("report: {}", path.display());
    if std::env::var("AMG_HARNESS_WRITE_BASELINE").is_ok_and(|v| v == "1") {
        let text = Baseline::from_records(&report.cases)
            .to_toml_with(SHELL_BASELINE_HEADER)
            .unwrap();
        std::fs::write(shell_baseline_path(), text).unwrap();
        eprintln!("baseline rewritten: {}", shell_baseline_path().display());
    } else {
        let base = Baseline::load(&shell_baseline_path()).unwrap();
        let regressions = base.regressions(&report.cases);
        assert!(regressions.is_empty(), "{regressions:#?}");
    }
}
