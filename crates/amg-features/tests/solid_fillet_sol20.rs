//! SOL-20: `solid.fillet` on S20's robust chain, one test per Done-when item:
//! - Done-when 1 (no loss in the feature layer): S20's KH-02 fillet corpus driven through
//!   `solid.fillet` (each case becomes a feature on a baked body, `harness::run_fillet`, inside
//!   S20's process-isolated harness via the [`wrap::Wrap`] kernel) against KH-03's recorded
//!   hardened baseline: `golden_sol20_fillet_corpus_smoke` (the smoke subset, every run) and
//!   `sol20_full_fillet_corpus_through_the_feature` (ignored: the whole corpus).
//! - Done-when 2 (failures highlight ≥ 1 edge and show a max radius): `dw2_*` and the corpus
//!   failure checks.
//! - Done-when 3 (preview never exceeds the interactive deadline): `dw3_*` with an injected slow
//!   strategy.
//!
//! The worker processes are this test binary run again with `--exact worker_entry`
//! ([`WORKER_ENV`] set), as in `amg-brep/tests/kernel_corpus.rs`. Geometry needs the `occt`
//! feature; the policy, message and dialog tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

mod solid_common;
#[path = "solid_fillet_sol20/wrap.rs"]
mod wrap;

use amg_brep::capture::FailureClass;
use amg_brep::robust::RetryPolicy;
use amg_brep::robust::fillet::{FailingEdge, FilletDiagnosis, FilletFailure};
use amg_brep::{EdgeId, KernelConfig, OcctKernel, Validate};
use amg_doc::ComputeMode;
use amg_doc::naming::TopoName;
use amg_doc::{BodyId, FeatureId, TopoKind, TopoRef};
use amg_features::dialog;
use amg_features::solid::fillet::{
    EdgeMaxRadius, failure_message, fillet_policy, max_radius_message, preview_deadline,
};

/// Set in the worker processes this binary starts.
const WORKER_ENV: &str = "AMG_SOL20_HARNESS_WORKER";

/// The raw OCCT kernel of S20's harness (validation policy off).
fn raw() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    })
}

/// The worker side: idle in a normal test run. Serves S20's harness protocol with the
/// "hardened" strategy slot running `solid.fillet` (tangent chains off: the case's edges only,
/// as the op got them) and the "raw" slot running it with tangent chains on.
#[test]
fn worker_entry() {
    use amg_brep::robust::corpus::harness::{Kernels, serve};
    if std::env::var(WORKER_ENV).is_ok_and(|v| v == "1") {
        let kernels = Kernels {
            raw: Box::new(wrap::Wrap {
                inner: raw(),
                mode: wrap::Mode::Feature {
                    tangent_chain: true,
                },
            }),
            hardened: Box::new(wrap::Wrap {
                inner: raw(),
                mode: wrap::Mode::Feature {
                    tangent_chain: false,
                },
            }),
        };
        let stdin = std::io::stdin();
        serve(&kernels, stdin.lock(), std::io::stdout().lock()).expect("serve");
    }
}

// ---- policy, messages and dialog (everywhere) -----------------------------------------------

#[test]
fn previews_use_the_interactive_policy_without_brepcheck() {
    let preview = fillet_policy(ComputeMode::Preview);
    let mut want = RetryPolicy::interactive();
    want.validation.brepcheck = false;
    assert_eq!(preview, want);
    assert_eq!(fillet_policy(ComputeMode::Full), RetryPolicy::recompute());
    assert_eq!(
        preview_deadline(),
        RetryPolicy::interactive().attempt_deadline
    );
}

fn failing(edge: u32, max_radius: Option<f64>, approximate: bool) -> FailingEdge {
    FailingEdge {
        edge: EdgeId(edge),
        class: FailureClass::RadiusTooLarge,
        max_radius,
        approximate,
    }
}

fn failure(class: FailureClass, edges: Vec<FailingEdge>) -> FilletFailure {
    FilletFailure {
        diagnosis: FilletDiagnosis {
            failing: edges,
            report: amg_brep::robust::RobustReport::default(),
        },
        class,
        message: "edge 3 RadiusTooLarge".into(),
        error: None,
    }
}

#[test]
fn dw2_the_message_shows_the_smallest_max_radius() {
    let f = failure(
        FailureClass::RadiusTooLarge,
        vec![
            failing(3, Some(4.9987), false),
            failing(7, Some(2.5), false),
        ],
    );
    let m = failure_message(&f, false);
    assert!(m.starts_with("fillet failed on 2 edges"), "{m}");
    assert!(m.contains("largest workable radius is 2.500 mm"), "{m}");
    let approx = failure(
        FailureClass::VertexBlend,
        vec![failing(1, Some(1.25), true)],
    );
    let m = failure_message(&approx, false);
    assert!(m.contains("1 edge:") && m.contains("about 1.250 mm"), "{m}");
    // A preview failure has no radius yet (the background job computes it).
    let m = failure_message(
        &failure(FailureClass::RadiusTooLarge, vec![failing(1, None, false)]),
        false,
    );
    assert!(!m.contains("largest workable"), "{m}");
    let m = failure_message(&failure(FailureClass::Cancelled, Vec::new()), true);
    assert!(m.contains("took longer than 2.0 s"), "{m}");
}

#[test]
fn dw2_the_job_message_picks_the_smallest_radius_below_the_request() {
    let pick = TopoRef {
        body: BodyId {
            origin: FeatureId(1),
            slot: 0,
        },
        kind: TopoKind::Edge,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key: 1,
    };
    let e = |max: Option<f64>, requested: f64, approximate: bool| EdgeMaxRadius {
        pick: pick.clone(),
        body: pick.body,
        edge: EdgeId(0),
        requested,
        max_radius: max,
        approximate,
    };
    assert_eq!(
        max_radius_message(&[e(Some(7.0), 7.0, false), e(None, 7.0, false)]),
        None
    );
    assert_eq!(
        max_radius_message(&[e(Some(4.0), 7.0, false), e(Some(3.0), 7.0, true)]).as_deref(),
        Some("The largest workable radius is about 3.000 mm.")
    );
}

#[test]
fn the_radius_tooltip_says_what_a_failure_shows() {
    let reg = dialog::registration("solid.fillet").expect("registered");
    let schema = (reg.schema)();
    let radius = schema
        .fields
        .iter()
        .find(|f| f.key.0 == "radius")
        .expect("radius field");
    let tip = radius.tooltip.as_deref().unwrap_or_default();
    assert!(
        tip.contains("highlighted") && tip.contains("largest radius"),
        "{tip}"
    );
}

// ---- geometry (OCCT) ------------------------------------------------------------------------

#[cfg(feature = "occt")]
mod occt {
    use std::collections::BTreeSet;
    use std::path::PathBuf;
    use std::process::Command;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use amg_brep::capture::KernelOp;
    use amg_brep::robust::corpus::case::{Case, CaseInput, CorpusSource, golden_kernel_dir};
    use amg_brep::robust::corpus::harness::{
        Baseline, CaseRecord, HarnessConfig, Outcome, Report, Strategy, Verdict, run_isolated,
        select,
    };
    use amg_brep::{BrepKernel, FilletSpec, Shape};
    use amg_doc::{Document, EntityRef, FeatureBox, FeatureError, Health, RecomputeCtx};
    use amg_features::solid::fillet::harness::{FilletCase, FilletRunError, run_fillet};
    use amg_features::solid::{BodyOp, Fillet};
    use amg_jobs::{JobError, Priority, SpawnOptions};

    use super::solid_common::{add, body0, extrude_rects, health, jobs, kernel};
    use super::*;

    // ---- corpus plumbing (Done-when 1) ------------------------------------------------------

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

    fn baseline() -> Baseline {
        Baseline::load(&golden_kernel_dir().join("fillet-baseline.toml")).expect("baseline")
    }

    fn is_lfs_pointer(path: &std::path::Path) -> bool {
        std::fs::read(path)
            .is_ok_and(|b| b.starts_with(b"version https://git-lfs.github.com/spec/v1"))
    }

    /// S20's fillet corpus, without cases whose inputs are un-fetched LFS pointers (which fail
    /// instead with `AMG_REQUIRE_TESTDATA=1`), as `amg-brep/tests/kernel_corpus.rs` loads it.
    fn corpus() -> Vec<Case> {
        let require = std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1");
        if std::env::var_os("AMG_TESTDATA_DIR").is_none() {
            eprintln!("SKIP: owner/harvested fillet cases need AMG_TESTDATA_DIR (unset)");
        }
        CorpusSource::fillet()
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

    /// Records of the feature with tangent chains off (the "hardened" slot of the worker).
    fn feature_records(records: &[CaseRecord]) -> Vec<CaseRecord> {
        records
            .iter()
            .filter(|r| r.strategy == Strategy::Hardened)
            .cloned()
            .collect()
    }

    /// Done-when 1 on `records` (the feature, tangent chains off): every case KH-03's hardened
    /// baseline passes still passes, no `InvalidOk`, every error names ≥ 1 edge and a class.
    /// Returns (passing, judged) counts.
    fn check_no_loss(cases: &[Case], records: &[CaseRecord]) -> (usize, usize) {
        let base = baseline();
        let ids: BTreeSet<&str> = cases.iter().map(|c| c.id.as_str()).collect();
        let want: BTreeSet<&str> = base
            .passing(Strategy::Hardened)
            .into_iter()
            .filter(|id| ids.contains(id))
            .collect();
        let feature = feature_records(records);
        let got: BTreeSet<&str> = feature
            .iter()
            .filter(|r| r.passed)
            .map(|r| r.id.as_str())
            .collect();
        let lost: Vec<&&str> = want.difference(&got).collect();
        for r in &feature {
            assert_ne!(r.verdict, Verdict::InvalidOk, "{}: {:?}", r.id, r.problems);
            if r.outcome == Outcome::Err {
                assert!(
                    !r.offending.is_empty()
                        && r.failure_class
                            .is_some_and(amg_brep::robust::corpus::harness::is_classified),
                    "{}: {:?} {:?} {:?}",
                    r.id,
                    r.failure_class,
                    r.offending,
                    r.message
                );
            }
        }
        for r in feature.iter().filter(|r| !r.passed) {
            eprintln!(
                "not passing: {} {:?} {:?} {}",
                r.id,
                r.verdict,
                r.failure_class,
                r.message.clone().unwrap_or_else(|| r.problems.join("; "))
            );
        }
        assert!(lost.is_empty(), "lost in the feature layer: {lost:?}");
        (got.len(), feature.len())
    }

    #[test]
    fn golden_sol20_fillet_corpus_smoke() {
        let cases = select(corpus(), &["smoke".to_owned()], None);
        assert!(cases.len() >= 40, "{} smoke cases", cases.len());
        let cfg = HarnessConfig {
            jobs: 3,
            strategies: vec![Strategy::Hardened],
            ..HarnessConfig::default()
        };
        let start = Instant::now();
        let records = run_isolated(&cases, &cfg, &worker).unwrap();
        let (passing, judged) = check_no_loss(&cases, &records);
        let base = baseline();
        let ids: BTreeSet<&str> = cases.iter().map(|c| c.id.as_str()).collect();
        let want = base
            .passing(Strategy::Hardened)
            .into_iter()
            .filter(|id| ids.contains(id))
            .count();
        eprintln!(
            "SOL-20 smoke: solid.fillet {passing}/{judged} passing, KH-03 hardened {want}, in {:?}",
            start.elapsed()
        );
        assert_eq!(passing, want, "the same rate as KH-03 on the smoke subset");
    }

    /// The whole corpus (Done-when 1 measured): writes the report to `$AMG_HARNESS_REPORT`
    /// (default `<target tmp>/sol20-fillet-harness.json`). The "hardened" rows are the feature
    /// with tangent chains off, the "raw" rows the feature with tangent chains on.
    #[test]
    #[ignore = "full corpus (about 220 cases × 2); run before closing SOL-20"]
    fn sol20_full_fillet_corpus_through_the_feature() {
        let cases = corpus();
        let start = Instant::now();
        let cfg = HarnessConfig {
            jobs: 3,
            strategies: Strategy::ALL.to_vec(),
            ..HarnessConfig::default()
        };
        let records = run_isolated(&cases, &cfg, &worker).unwrap();
        let elapsed = start.elapsed();
        let (passing, judged) = check_no_loss(&cases, &records);
        let chained: Vec<&CaseRecord> = records
            .iter()
            .filter(|r| r.strategy == Strategy::Raw)
            .collect();
        let chained_pass = chained.iter().filter(|r| r.passed).count();
        let chained_invalid = chained
            .iter()
            .filter(|r| r.verdict == Verdict::InvalidOk)
            .count();
        let chained_len = chained.len();
        // Done-when 2 on the corpus: every failure the feature returned, rerun in process
        // (these cases answered in a worker, so they do not crash), highlights ≥ 1 edge and
        // shows the max radius the chain computed.
        let failed: BTreeSet<String> = feature_records(&records)
            .into_iter()
            .filter(|r| r.outcome == Outcome::Err)
            .map(|r| r.id)
            .collect();
        let failing_cases: Vec<&Case> = cases.iter().filter(|c| failed.contains(&c.id)).collect();
        let stats = dw2_on_cases(&failing_cases);
        let report = Report::new(
            records,
            vec!["fillet corpus (seeds.toml + handmade) through solid.fillet".to_owned()],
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
        eprintln!(
            "SOL-20 full: solid.fillet (tangent chains off) {passing}/{judged} passing; with \
             tangent chains {chained_pass}/{chained_len} passing, {chained_invalid} invalid Ok; failures: {stats:?}"
        );
        let path = std::env::var_os("AMG_HARNESS_REPORT").map_or_else(
            || PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sol20-fillet-harness.json"),
            PathBuf::from,
        );
        report.write(&path).unwrap();
        eprintln!("report: {}", path.display());
    }

    // ---- Done-when 2 ------------------------------------------------------------------------

    /// What [`dw2_on_cases`] counted.
    #[derive(Debug, Default)]
    struct Dw2 {
        /// Full-compute failures.
        failures: usize,
        /// … highlighting ≥ 1 edge.
        highlighted: usize,
        /// … whose chain computed a max radius.
        with_radius: usize,
        /// … whose message shows it.
        radius_shown: usize,
        /// Preview failures highlighting ≥ 1 edge.
        preview_highlighted: usize,
        /// Preview failures whose max-radius job found a radius below the request.
        job_found: usize,
    }

    /// The case's solid and fillet edges, as the op states them.
    fn case_input(c: &Case) -> (Shape, Vec<(EdgeId, FilletSpec)>) {
        let p = c.prepare(kernel()).expect("prepare");
        let KernelOp::Fillet { shape, edges, .. } = &p.op else {
            panic!("{}: not a fillet", c.id);
        };
        let s = p.inputs[shape.0 as usize].clone();
        (
            s,
            edges.iter().map(|(r, spec)| (r.id, spec.clone())).collect(),
        )
    }

    fn run(
        k: &dyn BrepKernel,
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
        mode: ComputeMode,
    ) -> Result<amg_features::solid::fillet::harness::FilletRun, FilletRunError> {
        run_fillet(
            k,
            &FilletCase {
                shape: s,
                edges,
                tangent_chain: false,
                mode,
            },
        )
    }

    /// Done-when 2 on failing corpus cases: full compute (recompute policy, max radius inline)
    /// and preview (interactive, then the max-radius job on the highlighted edges).
    fn dw2_on_cases(cases: &[&Case]) -> Dw2 {
        let k = raw();
        let mut d = Dw2::default();
        for c in cases {
            let (s, edges) = case_input(c);
            let Err(full) = run(&k, &s, &edges, ComputeMode::Full) else {
                continue;
            };
            d.failures += 1;
            assert!(!full.failing.is_empty(), "{}: no edge highlighted", c.id);
            d.highlighted += 1;
            let msg = full.error.to_string();
            let smallest = full.diagnosis.as_ref().and_then(|g| {
                g.failing
                    .iter()
                    .filter_map(|f| f.max_radius)
                    .reduce(f64::min)
            });
            if let Some(r) = smallest {
                d.with_radius += 1;
                assert!(msg.contains(&format!("{r:.3} mm")), "{}: {msg}", c.id);
                d.radius_shown += 1;
            }
            // The preview: same highlight rule; its max radius comes from the background job.
            if let Err(pre) = run(&k, &s, &edges, ComputeMode::Preview) {
                assert!(
                    !pre.failing.is_empty(),
                    "{}: preview highlights nothing",
                    c.id
                );
                d.preview_highlighted += 1;
                let found = job_radii(&s, &edges, &pre.failing);
                if max_radius_message(&found).is_some() {
                    d.job_found += 1;
                }
            }
        }
        d
    }

    /// The max-radius job on `failing` of a case, through a real `Fillet` and `RecomputeCtx`
    /// on the case body (the harness's one-body design).
    fn job_radii(
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
        failing: &[EdgeId],
    ) -> Vec<EdgeMaxRadius> {
        let (doc, before, fillet) = case_doc(s, edges);
        let ctx = RecomputeCtx::new(
            doc.design(),
            &before,
            FeatureId(2),
            doc.design().root(),
            ComputeMode::Preview,
        )
        .with_kernel(kernel());
        let picks: Vec<TopoRef> = failing
            .iter()
            .map(|e| {
                amg_doc::naming::topo_ref_at(&before, kernel(), CASE_BODY, TopoKind::Edge, e.0)
                    .unwrap()
            })
            .collect();
        let job = fillet
            .max_radius_job(&ctx, Arc::new(raw()), &picks)
            .expect("job");
        assert_eq!(job.len(), picks.len());
        jobs()
            .spawn_with(
                job,
                SpawnOptions {
                    priority: Priority::Background,
                    ..SpawnOptions::default()
                },
            )
            .wait_blocking()
            .expect("job result")
    }

    const CASE_BODY: BodyId = amg_features::solid::fillet::harness::CASE_BODY;

    /// The harness's design for a case: the solid as body `CASE_BODY` (faces `Face#i`) and the
    /// fillet with one set per edge.
    fn case_doc(
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
    ) -> (Document, amg_doc::Evaluated, Fillet) {
        use amg_doc::naming::{NamingBuilder, Role};
        use amg_doc::{BodyGeom, EvalBody};
        let doc = Document::new("sol20");
        let mut before = amg_doc::Evaluated::default();
        let mut b = NamingBuilder::new(CASE_BODY.origin);
        for i in 0..s.count(amg_brep::SubKind::Face) {
            b.generated(TopoKind::Face, i, Role::new("Face", i), None);
        }
        let naming = b.finish(kernel(), s).unwrap();
        before.set_body(
            CASE_BODY,
            Arc::new(EvalBody {
                component: doc.design().root(),
                geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(s.clone())),
                naming: Some(Arc::new(naming)),
            }),
        );
        let mut sets = Vec::new();
        for (pos, (e, spec)) in edges.iter().enumerate() {
            let mut r =
                amg_doc::naming::topo_ref_at(&before, kernel(), CASE_BODY, TopoKind::Edge, e.0)
                    .unwrap();
            r.key = u32::try_from(pos + 1).unwrap();
            let radius = match spec {
                FilletSpec::Constant(r) => amg_features::solid::FilletRadius::Constant(
                    amg_doc::Expr::Inline(amg_doc::ExprSrc(format!("{r} mm"))),
                ),
                FilletSpec::Chord(c) => amg_features::solid::FilletRadius::Chord(
                    amg_doc::Expr::Inline(amg_doc::ExprSrc(format!("{c} mm"))),
                ),
                FilletSpec::Variable(law) => amg_features::solid::FilletRadius::Variable(
                    law.iter()
                        .map(|(t, r)| amg_features::solid::VarRadius {
                            at: amg_doc::Expr::Inline(amg_doc::ExprSrc(format!("{t}"))),
                            radius: amg_doc::Expr::Inline(amg_doc::ExprSrc(format!("{r} mm"))),
                        })
                        .collect(),
                ),
            };
            sets.push(amg_features::solid::FilletSet {
                edges: vec![r],
                radius,
            });
        }
        let fillet = Fillet {
            sets,
            tangent_chain: false,
            corner: amg_features::solid::CornerType::RollingBall,
        };
        (doc, before, fillet)
    }

    /// Done-when 2 on every clean-failure case of the corpus (radius too large, beyond-limit
    /// corners), in process: every failure highlights ≥ 1 edge; every failure whose chain
    /// computed a max radius shows it; the preview's background job finds it too.
    #[test]
    fn dw2_every_corpus_failure_highlights_an_edge_and_shows_the_max_radius() {
        use amg_brep::robust::corpus::case::ExpectOutcome;
        let cases = corpus();
        let failing: Vec<&Case> = cases
            .iter()
            .filter(|c| c.expect.outcome == ExpectOutcome::CleanFailure && c.inject.is_none())
            .collect();
        assert!(failing.len() >= 20, "{} clean-failure cases", failing.len());
        let d = dw2_on_cases(&failing);
        eprintln!(
            "SOL-20 Done-when 2 on {} clean-failure cases: {d:?}",
            failing.len()
        );
        assert_eq!(d.failures, failing.len(), "every clean-failure case fails");
        assert_eq!(d.highlighted, d.failures);
        assert_eq!(d.radius_shown, d.with_radius);
        assert!(d.with_radius > 0);
        assert_eq!(d.preview_highlighted, d.failures);
    }

    /// The 5 mm plate of SOL-05's Done-when 3 with a 7 mm radius on its top-front edge.
    fn plate_with_too_large_fillet() -> (Document, FeatureId, BodyId, TopoRef) {
        let mut doc = Document::new("sol20-dw2");
        let (_, e) = extrude_rects(
            &mut doc,
            &[[0.0, 0.0, 40.0, 40.0]],
            5.0,
            BodyOp::NewBody,
            vec![],
        );
        let b = body0(e);
        let geom =
            amg_doc::naming::KernelGeom::new(&**doc.evaluated(), amg_doc::naming::default_kernel());
        let near = amg_core::Point3::new(20.0, 0.0, 5.0);
        let (_, idx) = amg_doc::naming::GeomSource::all(&geom, b, TopoKind::Edge)
            .into_iter()
            .map(|(i, fp)| ((fp.centroid - near).length(), i))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        let mut pick = amg_doc::naming::topo_ref_at(
            &**doc.evaluated(),
            amg_doc::naming::default_kernel(),
            b,
            TopoKind::Edge,
            idx,
        )
        .unwrap();
        pick.key = 1;
        let f = add(
            &mut doc,
            FeatureBox::new(Fillet::constant(vec![pick.clone()], "7 mm")),
        );
        (doc, f, b, pick)
    }

    /// The first number before " mm" after `after` in `msg`.
    fn radius_in(msg: &str, after: &str) -> f64 {
        let tail = &msg[msg.find(after).unwrap_or_else(|| panic!("{msg}")) + after.len()..];
        let num: String = tail
            .trim_start_matches("about ")
            .chars()
            .take_while(|c| c.is_ascii_digit() || *c == '.')
            .collect();
        num.parse().unwrap_or_else(|_| panic!("{msg}"))
    }

    #[test]
    fn dw2_a_full_failure_highlights_the_edge_and_gives_the_max_radius() {
        let (doc, f, b, pick) = plate_with_too_large_fillet();
        let Health::Error(d) = health(&doc, f) else {
            panic!("{:?}", health(&doc, f));
        };
        assert_eq!(d.entities.len(), 1, "{:?}", d.entities);
        let EntityRef::Topo(t) = &d.entities[0] else {
            panic!("{:?}", d.entities);
        };
        assert_eq!((t.body, t.kind), (b, TopoKind::Edge));
        assert_eq!(
            doc.evaluated().resolve(t).unwrap().index,
            doc.evaluated().resolve(&pick).unwrap().index
        );
        // The analytic limit is the 5 mm front face; S20 KH-03 promises 2 %.
        let r = radius_in(&d.message, "largest workable radius is ");
        assert!((r - 5.0).abs() / 5.0 < 0.02, "{r}: {}", d.message);
        assert!(d.message.contains("radius is too large"), "{}", d.message);
    }

    #[test]
    fn dw2_a_preview_failure_highlights_the_edge_and_the_job_finds_the_max_radius() {
        let (doc, f, _b, pick) = plate_with_too_large_fillet();
        let feature = Fillet::constant(vec![pick.clone()], "7 mm");
        let mut ctx = RecomputeCtx::new(
            doc.design(),
            doc.evaluated(),
            f,
            doc.design().root(),
            ComputeMode::Preview,
        );
        let start = Instant::now();
        let err = amg_doc::Feature::compute(&feature, &mut ctx).unwrap_err();
        let preview_ms = start.elapsed().as_secs_f64() * 1e3;
        let FeatureError::Kernel(msg) = &err else {
            panic!("{err:?}");
        };
        assert!(!msg.contains("largest workable"), "{msg}");
        let lit: Vec<TopoRef> = ctx
            .highlights()
            .into_iter()
            .filter_map(|e| match e {
                EntityRef::Topo(t) => Some(t),
                _ => None,
            })
            .collect();
        assert_eq!(lit.len(), 1, "{lit:?}");
        let job = feature.max_radius_job(&ctx, Arc::new(raw()), &lit).unwrap();
        let start = Instant::now();
        let found = jobs()
            .spawn_with(
                job,
                SpawnOptions {
                    priority: Priority::Background,
                    ..SpawnOptions::default()
                },
            )
            .wait_blocking()
            .unwrap();
        let job_ms = start.elapsed().as_secs_f64() * 1e3;
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].requested, 7.0);
        let r = found[0].max_radius.unwrap();
        assert!((r - 5.0).abs() / 5.0 < 0.02, "{r}");
        assert_eq!(
            doc.evaluated().resolve(&found[0].pick).unwrap().index,
            doc.evaluated().resolve(&pick).unwrap().index
        );
        let m = max_radius_message(&found).unwrap();
        assert!(m.contains(&format!("{r:.3} mm")), "{m}");
        eprintln!("SOL-20 preview failure {preview_ms:.1} ms; max-radius job {job_ms:.1} ms: {m}");
        // The job is cancellable.
        let job = feature.max_radius_job(&ctx, Arc::new(raw()), &lit).unwrap();
        let h = jobs().spawn(job);
        h.cancel();
        assert!(matches!(h.wait_blocking(), Err(JobError::Cancelled)));
    }

    // ---- Done-when 3 ------------------------------------------------------------------------

    /// A 20 mm cube and one top edge (r 1 mm), for the deadline tests.
    fn cube_case() -> (Shape, Vec<(EdgeId, FilletSpec)>) {
        let r = kernel()
            .make_box(&amg_core::Plane::XY, amg_core::Vec3::new(20.0, 20.0, 20.0))
            .unwrap();
        let s = r.shape;
        let mid = |e: EdgeId| {
            let ends = kernel().edge_ends(&s, e).unwrap();
            amg_core::Point3::new(
                0.5 * (ends.p0.x + ends.p1.x),
                0.5 * (ends.p0.y + ends.p1.y),
                0.5 * (ends.p0.z + ends.p1.z),
            )
        };
        let near = amg_core::Point3::new(10.0, 0.0, 20.0);
        let top = s
            .edges()
            .min_by(|a, b| {
                (mid(*a) - near)
                    .length()
                    .total_cmp(&(mid(*b) - near).length())
            })
            .unwrap();
        (s, vec![(top, FilletSpec::Constant(1.0))])
    }

    fn slow(delay_ms: u64, forward: bool) -> wrap::Wrap {
        wrap::Wrap {
            inner: raw(),
            mode: wrap::Mode::Slow {
                delay: Duration::from_millis(delay_ms),
                forward,
            },
        }
    }

    /// The slack allowed above the deadline: thread wake-up, isolation bookkeeping, naming.
    const SLACK: Duration = Duration::from_millis(750);

    #[test]
    fn dw3_a_hanging_strategy_stops_the_preview_at_the_deadline() {
        let (s, edges) = cube_case();
        let k = slow(60_000, true);
        let start = Instant::now();
        let e = run(&k, &s, &edges, ComputeMode::Preview).unwrap_err();
        let t = start.elapsed();
        eprintln!("SOL-20 Done-when 3, hanging strategy: preview ended after {t:?}");
        assert!(t < preview_deadline() + SLACK, "{t:?}");
        assert!(e.error.to_string().contains("took longer"), "{}", e.error);
        assert_eq!(
            e.failing,
            vec![edges[0].0],
            "the planned edges are highlighted"
        );
    }

    #[test]
    fn dw3_slow_attempts_under_the_attempt_deadline_still_end_at_the_preview_deadline() {
        // Each attempt fails after 1.5 s (< the 2 s attempt deadline), so the chain alone would
        // run its 4 interactive attempts and the isolation probes: well over 6 s.
        let (s, edges) = cube_case();
        let k = slow(1_500, false);
        let start = Instant::now();
        let e = run(&k, &s, &edges, ComputeMode::Preview).unwrap_err();
        let t = start.elapsed();
        eprintln!("SOL-20 Done-when 3, 1.5 s attempts: preview ended after {t:?}");
        assert!(t < preview_deadline() + SLACK, "{t:?}");
        assert!(!e.failing.is_empty());
        assert!(!matches!(e.error, FeatureError::Cancelled), "{:?}", e.error);
    }

    #[test]
    fn dw3_only_the_preview_is_bound_by_the_deadline() {
        // 2.5 s per fillet: the preview gives up at the deadline, a full compute (20 s attempt
        // deadline) finishes with the fillet.
        let (s, edges) = cube_case();
        let k = slow(2_500, true);
        let start = Instant::now();
        let pre = run(&k, &s, &edges, ComputeMode::Preview).unwrap_err();
        let t = start.elapsed();
        assert!(t < preview_deadline() + SLACK, "{t:?}");
        assert!(
            pre.error.to_string().contains("took longer"),
            "{}",
            pre.error
        );
        let full = run(&k, &s, &edges, ComputeMode::Full).unwrap();
        assert!(full.shape.volume().unwrap() < 8000.0);
        // A normal preview on OCCT is unaffected.
        let ok = run(&raw(), &s, &edges, ComputeMode::Preview).unwrap();
        assert!((ok.shape.volume().unwrap() - full.shape.volume().unwrap()).abs() < 1e-6);
    }
}
