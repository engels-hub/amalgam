//! S20 KH-04: the analytic fast path of the fillet chain, run after a failed or refused direct
//! attempt (owner decision, QUESTIONS #105).
//!
//! - `fast_path_results_are_exact_and_tight` (Done-when 2): every committed corpus case the fast
//!   path accepts when run alone (`analytic_only`) gives one BRepCheck-valid solid with
//!   `max_tolerance ≤ 1e-5 mm`, within 1e-6 relative of its exact volume where the case has one.
//! - `other_cases_equal_the_chain_alone` (Done-when 3 and 4): every corpus case the direct
//!   attempt solves, and every case the fast path does not accept (out of scope, or refused),
//!   gives through `fillet` the same `.brep` bytes and the same report (timings aside, a refused
//!   fast-path attempt second) as `chain_only`, the KH-03 chain alone; the fast path only ever
//!   runs right after a failed direct attempt.
//! - `parts::*`: built parts with exact volumes (cube edge → cylinder, rims → tori, concave
//!   edges, a loop's miter, a nearly flat crease, a face consumed whole), scope refusals
//!   (radius too large, overlapping strips, variable and chord specs, non-default blend
//!   shapes; three edges at a corner are in scope since KH-19, `robust_fillet_corner.rs`),
//!   `exact_only`, the history (blend faces `Generated` from their edge with the
//!   `FilletBlend` role) and determinism.
//! - `print_fast_path` (ignored): scope and outcome of every corpus case.
//!
//! Done-when 1, 3 and 5 are measured with the process-isolated harness
//! (`kernel_corpus::full_fillet_corpus`), see `docs/notes/kernel-metrics.md`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::result_large_err,
    reason = "test helpers outside #[test] functions; they return the chain's own Result"
)]

use amg_brep::capture::KernelOp;
use amg_brep::robust::corpus::case::{Case, CaseInput, CorpusSource};
use amg_brep::robust::fillet::{FilletFailure, analytic_only, analytic_scope, chain_only, fillet};
use amg_brep::robust::{
    AttemptOutcome, RetryPolicy, RobustCtx, RobustError, RobustOutput, StrategyId,
};
use amg_brep::{
    BrepKernel, CheckOpts, EdgeId, FilletOpts, FilletSpec, JobCtx, KernelConfig, OCCT_BACKEND,
    OcctKernel, Shape, SubKind, Validate,
};

/// Cases that crash OCCT inside `MakeFillet` (KH-09): only the isolated harness runs them.
const KNOWN_CRASHES: [&str; 1] = ["fillet/synthetic/boolean_stack-0005"];

fn raw() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    })
}

fn is_lfs_pointer(path: &std::path::Path) -> bool {
    std::fs::read(path).is_ok_and(|b| b.starts_with(b"version https://git-lfs.github.com/spec/v1"))
}

/// The committed fillet corpus without un-fetched LFS pointers (they fail the run with
/// `AMG_REQUIRE_TESTDATA=1`) and without [`KNOWN_CRASHES`].
fn corpus() -> Vec<Case> {
    let require = std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1");
    CorpusSource::fillet()
        .load()
        .expect("corpus")
        .into_iter()
        .filter(|c| !KNOWN_CRASHES.contains(&c.id.as_str()))
        .filter(|c| match &c.input {
            CaseInput::Dir { dir, .. } => {
                let input = dir.join("inputs").join("0.brep");
                let pointer = is_lfs_pointer(&input);
                assert!(
                    !(pointer && require),
                    "{} is an LFS pointer",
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

struct Input {
    shape: Shape,
    edges: Vec<(EdgeId, FilletSpec)>,
    opts: FilletOpts,
    volume: Option<(f64, f64)>,
}

fn fillet_input(k: &OcctKernel, c: &Case) -> Option<Input> {
    let p = c.prepare(k).unwrap();
    let volume = p
        .expect
        .volume
        .map(|v| (v, p.expect.volume_rel_tol.unwrap_or(1e-6)));
    match p.op {
        KernelOp::Fillet { edges, opts, .. } => Some(Input {
            shape: p.inputs[0].clone(),
            edges: edges.into_iter().map(|(r, s)| (r.id, s)).collect(),
            opts,
            volume,
        }),
        _ => None,
    }
}

fn run(
    k: &dyn BrepKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    opts: &FilletOpts,
    p: &RetryPolicy,
) -> Result<RobustOutput, FilletFailure> {
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    fillet(k, s, edges, opts, p, &cx)
}

fn text(s: &Shape) -> Vec<u8> {
    let mut bytes = Vec::new();
    s.write_text(&mut bytes).unwrap();
    bytes
}

/// The fast path alone (`None`: out of scope).
fn run_fast(
    k: &dyn BrepKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    opts: &FilletOpts,
    p: &RetryPolicy,
) -> Option<Result<RobustOutput, RobustError>> {
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    analytic_only(k, s, edges, opts, p, &cx)
}

fn accepted_fast<E>(r: &Result<RobustOutput, E>) -> bool {
    matches!(r, Ok(out) if out.report.accepted == Some(StrategyId::AnalyticFastPath))
}

/// The fast path's strategy ids: exact blends, or (KH-19) blends with corner patches.
fn is_fast(id: StrategyId) -> bool {
    matches!(id, StrategyId::AnalyticFastPath | StrategyId::CornerPatch)
}

fn accepted_any_fast<E>(r: &Result<RobustOutput, E>) -> bool {
    matches!(r, Ok(out) if out.report.accepted.is_some_and(is_fast))
}

/// Asserts a fast-path result is one valid solid within 1e-5 mm (or the input's own larger
/// tolerance) and returns its volume.
fn check_tight(k: &dyn BrepKernel, id: &str, input: &Shape, out: &RobustOutput) -> f64 {
    let s = &out.result.shape;
    let report = k.check(s, &CheckOpts::default());
    assert!(report.valid, "{id}: {report:?}");
    assert_eq!(s.solids().len(), 1, "{id}: one solid");
    let cap = 1e-5_f64.max(input.max_tolerance());
    assert!(
        s.max_tolerance() <= cap,
        "{id}: max tolerance {} above {cap}",
        s.max_tolerance()
    );
    s.volume().unwrap()
}

/// Done-when 2.
#[test]
fn fast_path_results_are_exact_and_tight() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = raw();
    let (mut accepted, mut exact, mut worst) = (0, 0, 0.0_f64);
    for c in corpus() {
        let Some(input) = fillet_input(&k, &c) else {
            continue;
        };
        let Some(r) = run_fast(
            &k,
            &input.shape,
            &input.edges,
            &input.opts,
            &RetryPolicy::recompute(),
        ) else {
            continue;
        };
        if !accepted_fast(&r) {
            continue;
        }
        accepted += 1;
        let out = r.unwrap();
        let v = check_tight(&k, &c.id, &input.shape, &out);
        if input.shape.max_tolerance() > 1e-5 {
            eprintln!(
                "{}: input tolerance {} above 1e-5 mm",
                c.id,
                input.shape.max_tolerance()
            );
        }
        if let Some((want, tol)) = input.volume {
            let dev = (v - want).abs() / want.abs();
            assert!(
                dev <= tol.min(1e-6),
                "{}: volume {v} vs {want} ({dev:e})",
                c.id
            );
            worst = worst.max(dev);
            exact += 1;
        }
    }
    eprintln!(
        "fast path accepted {accepted} corpus cases, {exact} with an exact volume, worst deviation {worst:e}"
    );
    assert!(accepted >= 100, "only {accepted} cases took the fast path");
}

/// Done-when 3 (as reworded by the owner) and 4.
#[test]
fn other_cases_equal_the_chain_alone() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = raw();
    let p = RetryPolicy::recompute();
    let (mut direct, mut gained, mut out_of_scope, mut refused) = (0, 0, 0, 0);
    for c in corpus() {
        let Some(input) = fillet_input(&k, &c) else {
            continue;
        };
        let (s, edges, opts) = (&input.shape, &input.edges, &input.opts);
        let in_scope = analytic_scope(&k, s, edges);
        let with = run(&k, s, edges, opts, &p);
        let job = JobCtx::detached();
        let cx = RobustCtx::new(&job);
        let alone = chain_only(&k, s, edges, opts, &p, &cx);
        let attempts = |r: &Result<RobustOutput, FilletFailure>| match r {
            Ok(o) => o.report.without_timing(),
            Err(f) => f.diagnosis.report.without_timing(),
        };
        let (mut a, b) = (attempts(&with), attempts(&alone));
        let direct_failed = b.attempts.first().is_some_and(|x| {
            x.strategy == StrategyId::Direct && x.outcome != AttemptOutcome::Accepted
        });
        if accepted_any_fast(&with) {
            // A gain: only after the chain's direct attempt failed, and only in scope.
            let id = with.as_ref().ok().and_then(|o| o.report.accepted);
            assert!(in_scope, "{}: accepted outside the scope", c.id);
            assert!(
                direct_failed,
                "{}: fast path without a direct failure",
                c.id
            );
            let strategies: Vec<_> = a.attempts.iter().map(|x| x.strategy).collect();
            assert_eq!(
                strategies.first().copied(),
                Some(StrategyId::Direct),
                "{}",
                c.id
            );
            assert_eq!(strategies.get(1).copied(), id, "{}", c.id);
            assert_eq!(strategies.len(), 2, "{}", c.id);
            assert_eq!(a.attempts[0], b.attempts[0], "{}: direct attempt", c.id);
            eprintln!("{}: gained by the fast path", c.id);
            gained += 1;
            continue;
        }
        if a.attempts.get(1).is_some_and(|x| is_fast(x.strategy)) {
            // A refused fast path logs its attempt right after the failed direct one.
            assert!(in_scope && direct_failed, "{}: fast path run wrongly", c.id);
            refused += 1;
            a.attempts.remove(1);
        } else if direct_failed {
            assert!(
                !in_scope || input.opts != FilletOpts::default(),
                "{}: in scope but not run after a direct failure",
                c.id
            );
            out_of_scope += 1;
        } else {
            direct += 1;
        }
        assert!(
            a.attempts.iter().all(|x| !is_fast(x.strategy)),
            "{}: {a:?}",
            c.id
        );
        assert_eq!(
            serde_json::to_string(&a).unwrap(),
            serde_json::to_string(&b).unwrap(),
            "{}: report",
            c.id
        );
        match (&with, &alone) {
            (Ok(x), Ok(y)) => {
                assert_eq!(text(&x.result.shape), text(&y.result.shape), "{}", c.id);
                assert_eq!(x.result.history, y.result.history, "{}", c.id);
            }
            (Err(x), Err(y)) => {
                assert_eq!(x.class, y.class, "{}", c.id);
                assert_eq!(x.diagnosis.failing, y.diagnosis.failing, "{}", c.id);
            }
            _ => panic!("{}: one Ok, one Err", c.id),
        }
    }
    eprintln!(
        "{direct} solved by the direct attempt, {gained} gained by the fast path, \
         {out_of_scope} direct failures out of scope, {refused} refused by the fast path: \
         all but the gains same as the chain"
    );
    assert!(direct >= 100, "{direct}");
    assert!(gained >= 2, "{gained}");
}

/// Scope and outcome per corpus case (`AMG_KH04_IDS`: comma-separated id suffixes, default all).
#[test]
#[ignore = "diagnostics for development"]
fn print_fast_path() {
    if !OCCT_BACKEND {
        return;
    }
    let ids = std::env::var("AMG_KH04_IDS").unwrap_or_default();
    let _ = tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .with_writer(std::io::stderr)
        .try_init();
    let k = raw();
    // The known crashes: scope only (running them would crash this process).
    for c in CorpusSource::fillet()
        .load()
        .expect("corpus")
        .iter()
        .filter(|c| KNOWN_CRASHES.contains(&c.id.as_str()))
    {
        if let Some(input) = fillet_input(&k, c) {
            let scope = analytic_scope(&k, &input.shape, &input.edges);
            eprintln!("{} scope={scope} (known crash, not run)", c.id);
        }
    }
    for c in corpus()
        .iter()
        .filter(|c| ids.is_empty() || ids.split(',').any(|i| c.id.ends_with(i)))
    {
        let Some(input) = fillet_input(&k, c) else {
            continue;
        };
        let scope = analytic_scope(&k, &input.shape, &input.edges);
        let r = run(
            &k,
            &input.shape,
            &input.edges,
            &input.opts,
            &RetryPolicy::recompute(),
        );
        let report = match &r {
            Ok(o) => &o.report,
            Err(f) => &f.diagnosis.report,
        };
        let first = report
            .attempts
            .first()
            .map(|a| format!("{} {} ms {:?}", a.strategy, a.millis, a.outcome));
        eprintln!(
            "{} scope={scope} accepted={:?} first={first:?}",
            c.id,
            r.as_ref().ok().and_then(|o| o.report.accepted)
        );
    }
}

mod parts {
    use super::*;
    use amg_brep::geom::Surface;
    use amg_brep::{FaceId, OpRole, Relation, SubShape};
    use amg_core::{Plane, Point3, Vec3};
    use std::f64::consts::PI;

    fn box_at(k: &OcctKernel, size: Vec3) -> Shape {
        k.make_box(&Plane::XY, size).unwrap().shape
    }

    /// The edge of `s` whose midpoint is nearest `p`.
    fn edge_near(k: &OcctKernel, s: &Shape, p: Point3) -> EdgeId {
        s.edges()
            .min_by(|a, b| {
                let d = |e: &EdgeId| {
                    let g = k
                        .sub_geom(
                            s,
                            SubShape {
                                kind: SubKind::Edge,
                                index: e.0,
                            },
                        )
                        .unwrap();
                    (g.centroid - p).length()
                };
                d(a).total_cmp(&d(b))
            })
            .unwrap()
    }

    /// The fast path alone (it must be in scope).
    fn fast(
        k: &OcctKernel,
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
    ) -> Result<RobustOutput, RobustError> {
        run_fast(
            k,
            s,
            edges,
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
        )
        .expect("in scope")
    }

    fn assert_fast_volume(k: &OcctKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)], want: f64) {
        assert!(analytic_scope(k, s, edges), "in scope");
        let r = fast(k, s, edges);
        assert!(accepted_fast(&r), "{:?}", r.as_ref().map(|o| &o.report));
        let v = check_tight(k, "part", s, &r.unwrap());
        assert!((v - want).abs() <= 1e-9 * want, "{v} vs {want}");
    }

    /// The material a blend of radius `r` removes from (adds to) a 90° edge, per mm.
    fn spandrel(r: f64) -> f64 {
        r * r * (1.0 - PI / 4.0)
    }

    #[test]
    fn cube_edge_is_a_cylinder_with_history() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        let e = edge_near(&k, &s, Point3::new(5.0, 0.0, 10.0));
        let edges = [(e, FilletSpec::Constant(2.0))];
        assert_fast_volume(&k, &s, &edges, 1000.0 - 10.0 * spandrel(2.0));
        let out = fast(&k, &s, &edges).unwrap();
        let h = &out.result.history;
        let input = amg_brep::InputSub {
            operand: 0,
            sub: SubShape {
                kind: SubKind::Edge,
                index: e.0,
            },
        };
        let blends: Vec<SubShape> = h
            .of_input(input)
            .filter_map(|r| match r {
                Relation::Generated(o) => Some(o.to_vec()),
                _ => None,
            })
            .flatten()
            .filter(|o| o.kind == SubKind::Face)
            .collect();
        assert_eq!(blends.len(), 1, "{h:?}");
        assert!(matches!(
            out.result.shape.surface(FaceId(blends[0].index)),
            Surface::Cylinder { radius, .. } if (radius - 2.0).abs() < 1e-12
        ));
        assert_eq!(
            h.role_of(blends[0]),
            Some(&OpRole::FilletBlend { contour: 0 })
        );
        assert_eq!(h.operand_counts.len(), 1);
        assert_eq!(out.result.shape.count(SubKind::Face), 7);
        // No warning from the fast path itself.
        assert!(out.report.warnings.is_empty(), "{:?}", out.report.warnings);
        // `MakeFillet` does this edge, so `fillet` keeps the KH-03 result (QUESTIONS #105).
        let r = run(
            &k,
            &s,
            &edges,
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
        )
        .unwrap();
        assert_eq!(r.report.accepted, Some(StrategyId::Direct));
        assert_eq!(r.report.attempts.len(), 1);
    }

    #[test]
    fn face_consumed_whole() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        let e = edge_near(&k, &s, Point3::new(5.0, 0.0, 0.0));
        assert_fast_volume(
            &k,
            &s,
            &[(e, FilletSpec::Constant(10.0))],
            1000.0 - 10.0 * spandrel(10.0),
        );
    }

    #[test]
    fn too_large_radius_is_out_of_scope() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        let e = edge_near(&k, &s, Point3::new(5.0, 0.0, 0.0));
        assert!(!analytic_scope(&k, &s, &[(e, FilletSpec::Constant(10.5))]));
        // Two parallel edges of a 4 mm wide face whose strips (3 mm each) overlap.
        let plate = box_at(&k, Vec3::new(20.0, 4.0, 10.0));
        let a = edge_near(&k, &plate, Point3::new(10.0, 0.0, 10.0));
        let b = edge_near(&k, &plate, Point3::new(10.0, 4.0, 10.0));
        let spec = FilletSpec::Constant(3.0);
        assert!(analytic_scope(&k, &plate, &[(a, spec.clone())]));
        assert!(!analytic_scope(&k, &plate, &[(a, spec.clone()), (b, spec)]));
    }

    #[test]
    fn other_specs_and_shapes_are_out_of_scope() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        let e = edge_near(&k, &s, Point3::new(5.0, 0.0, 10.0));
        assert!(!analytic_scope(&k, &s, &[(e, FilletSpec::Chord(1.0))]));
        assert!(!analytic_scope(
            &k,
            &s,
            &[(e, FilletSpec::Variable(vec![(0.0, 1.0), (1.0, 2.0)]))]
        ));
        // A three-edge corner is in scope since KH-19 (a corner patch).
        let c = [
            edge_near(&k, &s, Point3::new(5.0, 0.0, 10.0)),
            edge_near(&k, &s, Point3::new(0.0, 5.0, 10.0)),
            edge_near(&k, &s, Point3::new(0.0, 0.0, 5.0)),
        ];
        let corner: Vec<_> = c.iter().map(|e| (*e, FilletSpec::Constant(1.0))).collect();
        assert!(analytic_scope(&k, &s, &corner));
        // A polynomial blend runs the chain.
        let opts = FilletOpts {
            shape: amg_brep::FilletShape::Polynomial,
            ..FilletOpts::default()
        };
        let r = run(
            &k,
            &s,
            &[(e, FilletSpec::Constant(1.0))],
            &opts,
            &RetryPolicy::recompute(),
        );
        assert_eq!(r.unwrap().report.accepted, Some(StrategyId::Direct));
        // `exact_only` never takes the fast path.
        let r = run(
            &k,
            &s,
            &[(e, FilletSpec::Constant(1.0))],
            &FilletOpts::default(),
            &RetryPolicy::exact_only(),
        );
        assert_eq!(r.unwrap().report.accepted, Some(StrategyId::Direct));
    }

    #[test]
    fn top_loop_miters() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        let r = 2.0_f64;
        let loop_edges: Vec<_> = [
            Point3::new(5.0, 0.0, 10.0),
            Point3::new(10.0, 5.0, 10.0),
            Point3::new(5.0, 10.0, 10.0),
            Point3::new(0.0, 5.0, 10.0),
        ]
        .iter()
        .map(|p| (edge_near(&k, &s, *p), FilletSpec::Constant(r)))
        .collect();
        // Four spandrels less the four corner overlaps r³(5/3 − π/2).
        let want = 1000.0 - 4.0 * 10.0 * spandrel(r) + 4.0 * r.powi(3) * (5.0 / 3.0 - PI / 2.0);
        assert_fast_volume(&k, &s, &loop_edges, want);
    }

    #[test]
    fn concave_edge_adds_material() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        // An L: 20 × 10 × 10 plus 10 × 10 × 10 on top of one half.
        let base = box_at(&k, Vec3::new(20.0, 10.0, 10.0));
        let upper = k
            .make_box(
                &Plane {
                    origin: Point3::new(0.0, 0.0, 10.0),
                    ..Plane::XY
                },
                Vec3::new(10.0, 10.0, 10.0),
            )
            .unwrap()
            .shape;
        let l = k
            .boolean(
                amg_brep::BoolOp::Fuse,
                &[base],
                &[upper],
                &amg_brep::BoolOpts::default(),
                &JobCtx::detached(),
            )
            .unwrap();
        let l = k
            .unify_same_domain(&l.shape, &amg_brep::UnifyOpts::default())
            .unwrap()
            .shape;
        let e = edge_near(&k, &l, Point3::new(10.0, 5.0, 10.0));
        assert_fast_volume(
            &k,
            &l,
            &[(e, FilletSpec::Constant(1.5))],
            3000.0 + 10.0 * spandrel(1.5),
        );
    }

    #[test]
    fn rims_are_tori() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let cyl = k
            .make_cylinder(&Plane::XY, 5.0, 10.0, 2.0 * PI)
            .unwrap()
            .shape;
        let top = edge_near(&k, &cyl, Point3::new(0.0, 0.0, 10.0));
        // Pappus: the spandrel's centroid sits r(10 − 3π)/(12 − 3π) inside the rim.
        let r = 1.0_f64;
        let c = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        let want = PI * 25.0 * 10.0 - spandrel(r) * 2.0 * PI * (5.0 - c);
        assert_fast_volume(&k, &cyl, &[(top, FilletSpec::Constant(r))], want);
        // The convex rim of a through hole in a plate (plane / cylinder).
        let plate = box_at(&k, Vec3::new(20.0, 20.0, 5.0));
        let hole = k
            .make_cylinder(
                &Plane {
                    origin: Point3::new(10.0, 10.0, -1.0),
                    ..Plane::XY
                },
                3.0,
                7.0,
                2.0 * PI,
            )
            .unwrap()
            .shape;
        let holed = k
            .boolean(
                amg_brep::BoolOp::Cut,
                &[plate],
                &[hole],
                &amg_brep::BoolOpts::default(),
                &JobCtx::detached(),
            )
            .unwrap()
            .shape;
        let rim = edge_near(&k, &holed, Point3::new(10.0, 10.0, 5.0));
        let r = 0.5_f64;
        let c = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        let want = 2000.0 - PI * 9.0 * 5.0 - spandrel(r) * 2.0 * PI * (3.0 + c);
        assert_fast_volume(&k, &holed, &[(rim, FilletSpec::Constant(r))], want);
    }

    #[test]
    fn nearly_flat_crease() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        // A prism over (0,0) (10,−0.1745) (20,0) (20,10) (0,10): a 178° crease at x = 10.
        let dip = 10.0 * (1.0_f64).to_radians().tan();
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(10.0, -dip, 0.0),
            Point3::new(20.0, 0.0, 0.0),
            Point3::new(20.0, 10.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        ];
        let face = k
            .make_planar_polygon(&pts, &[], &amg_core::Tolerance::DEFAULT)
            .unwrap();
        let prism = k
            .prism(
                &face,
                &amg_brep::PrismExtent::Vector(Vec3::new(0.0, 0.0, 5.0)),
                &amg_brep::PrismOpts {
                    taper: 0.0,
                    merge_coplanar: false,
                },
                &JobCtx::detached(),
            )
            .unwrap()
            .shape;
        let e = edge_near(&k, &prism, Point3::new(10.0, -dip, 2.5));
        let r = 5.0_f64;
        let gamma = 0.5 * (PI - 2.0_f64.to_radians());
        let area = r * r * (1.0 / gamma.tan() - (0.5 * PI - gamma));
        let v0 = prism.volume().unwrap();
        assert_fast_volume(&k, &prism, &[(e, FilletSpec::Constant(r))], v0 - 5.0 * area);
        // Raw MakeFillet refuses the crease.
        assert!(
            k.fillet(
                &prism,
                &[(e, FilletSpec::Constant(r))],
                &FilletOpts::default(),
                &JobCtx::detached()
            )
            .is_err()
        );
        // So `fillet` takes the fast path right after the failed direct attempt, with a warning.
        let out = run(
            &k,
            &prism,
            &[(e, FilletSpec::Constant(r))],
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
        )
        .unwrap();
        assert_eq!(out.report.accepted, Some(StrategyId::AnalyticFastPath));
        let strategies: Vec<_> = out.report.attempts.iter().map(|a| a.strategy).collect();
        assert_eq!(
            strategies,
            [StrategyId::Direct, StrategyId::AnalyticFastPath]
        );
        assert!(
            out.report.warnings[0].contains("after 1 failed attempt"),
            "{:?}",
            out.report.warnings
        );
    }

    #[test]
    fn results_are_deterministic() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let s = box_at(&k, Vec3::new(10.0, 10.0, 10.0));
        // Two top edges meeting at a corner (a miter).
        let edges: Vec<_> = [Point3::new(5.0, 0.0, 10.0), Point3::new(10.0, 5.0, 10.0)]
            .iter()
            .map(|p| (edge_near(&k, &s, *p), FilletSpec::Constant(1.0)))
            .collect();
        let a = fast(&k, &s, &edges).unwrap();
        let b = fast(&k, &s, &edges).unwrap();
        assert_eq!(a.report.accepted, Some(StrategyId::AnalyticFastPath));
        assert_eq!(text(&a.result.shape), text(&b.result.shape));
        assert_eq!(a.result.history, b.result.history);
    }
}
