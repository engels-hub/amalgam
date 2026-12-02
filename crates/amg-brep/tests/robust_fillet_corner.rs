//! S20 KH-19: three-edge corner patches (setback blends, a G1 N-sided patch, sewing).
//!
//! - `corner3_cases_succeed` (Done-when 1): the fillet chain gives a valid solid that meets its
//!   volume oracle on ≥ 95 % of the committed `corner3` corpus cases.
//! - `corner_patches_are_g1` (Done-when 2): every corner patch the fast path builds on the
//!   corpus meets G0 ≤ 1e-5 mm and a normal angle ≤ 0.5° at 50 samples per patch edge, to the
//!   faces around it and between its own faces.
//! - `both_candidates_are_measured` (Done-when 3): `GeomPlate` and the own patch on every
//!   corpus corner, with their continuity and times (`--no-capture` prints the table that
//!   `docs/notes/kernel-metrics.md` quotes); the own patch, the default, passes on all.
//! - `parts::*`: box corners (equal and unequal radii), the corner's history (patch faces
//!   `Generated` from the vertex with the `CornerPatch` role), cancellation, determinism.
//! - `print_corner_patches` (ignored): both candidates on every corpus case, or on the ids in
//!   `AMG_KH19_IDS` (comma-separated suffixes); `AMG_KH19_CHAIN=1` runs the whole chain instead.
//!
//! Done-when 4 (zero corpus regressions) is the process-isolated harness against
//! `tests/golden/kernel/fillet-baseline.toml` (`kernel_corpus::full_fillet_corpus`); the
//! cases the fast path does not take are pinned by `robust_fillet_analytic.rs`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::result_large_err,
    reason = "test helpers outside #[test] functions; they return the chain's own Result"
)]

use std::time::Instant;

use amg_brep::capture::KernelOp;
use amg_brep::robust::corner::{
    MAX_G0, MAX_G1_DEG, PatchContinuity, PatchKind, continuity, patch_faces,
};
use amg_brep::robust::corpus::case::{Case, CaseInput, CorpusSource, Expect};
use amg_brep::robust::fillet::{analytic_only_with, analytic_scope, fillet};
use amg_brep::robust::{RetryPolicy, RobustCtx, RobustError, RobustOutput, StrategyId};
use amg_brep::{
    BrepKernel, CheckOpts, EdgeId, FilletOpts, FilletSpec, JobCtx, KernelConfig, OCCT_BACKEND,
    OcctKernel, Shape, Validate,
};

/// Cases that crash OCCT inside `MakeFillet` (KH-09): only the isolated harness runs them.
const KNOWN_CRASHES: [&str; 1] = ["fillet/synthetic/boolean_stack-0005"];

/// Samples per patch edge (Done-when 2).
const SAMPLES: usize = 50;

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
    expect: Expect,
}

fn fillet_input(k: &OcctKernel, c: &Case) -> Option<Input> {
    let p = c.prepare(k).unwrap();
    match p.op {
        KernelOp::Fillet { edges, opts, .. } => Some(Input {
            shape: p.inputs[0].clone(),
            edges: edges.into_iter().map(|(r, s)| (r.id, s)).collect(),
            opts,
            expect: p.expect,
        }),
        _ => None,
    }
}

fn run_patch(
    k: &dyn BrepKernel,
    i: &Input,
    patch: PatchKind,
) -> Option<Result<RobustOutput, RobustError>> {
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    analytic_only_with(
        k,
        &i.shape,
        &i.edges,
        &i.opts,
        &RetryPolicy::recompute(),
        &cx,
        patch,
    )
}

/// The number of corner patches of a result and their worst continuity.
fn worst_continuity(k: &dyn BrepKernel, out: &RobustOutput) -> (usize, PatchContinuity) {
    let mut worst = PatchContinuity::default();
    let corners = patch_faces(&out.result.history);
    for (_, faces) in &corners {
        let m = continuity(k, &out.result.shape, faces, SAMPLES).unwrap();
        worst.g0 = worst.g0.max(m.g0);
        worst.g1_deg = worst.g1_deg.max(m.g1_deg);
        worst.inner_g0 = worst.inner_g0.max(m.inner_g0);
        worst.inner_g1_deg = worst.inner_g1_deg.max(m.inner_g1_deg);
        worst.edges += m.edges;
        worst.samples += m.samples;
    }
    (corners.len(), worst)
}

fn meets_g1(m: &PatchContinuity) -> bool {
    m.g0 <= MAX_G0 && m.inner_g0 <= MAX_G0 && m.g1_deg <= MAX_G1_DEG && m.inner_g1_deg <= MAX_G1_DEG
}

/// Whether `s` is one valid solid that meets the case's volume oracle.
fn meets_oracle(k: &dyn BrepKernel, s: &Shape, expect: &Expect) -> Result<(), String> {
    let report = k.check(s, &CheckOpts::default());
    if !report.valid || s.solids().len() != 1 {
        return Err(format!("invalid: {report:?}"));
    }
    let v = s.volume().map_err(|e| e.to_string())?;
    if let Some(want) = expect.volume {
        let tol = expect.volume_rel_tol.unwrap_or(1e-3);
        if (v - want).abs() > tol * want.abs() {
            return Err(format!("volume {v} vs {want}"));
        }
    }
    if let Some([lo, hi]) = expect.volume_bounds
        && !(lo..=hi).contains(&v)
    {
        return Err(format!("volume {v} outside [{lo}, {hi}]"));
    }
    Ok(())
}

/// Done-when 1.
#[test]
fn corner3_cases_succeed() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = raw();
    let (mut total, mut passed) = (0_u32, 0_u32);
    for c in corpus().iter().filter(|c| c.has_tag("corner3")) {
        let Some(input) = fillet_input(&k, c) else {
            continue;
        };
        total += 1;
        let job = JobCtx::detached();
        let cx = RobustCtx::new(&job);
        let t = Instant::now();
        let r = fillet(
            &k,
            &input.shape,
            &input.edges,
            &input.opts,
            &RetryPolicy::recompute(),
            &cx,
        );
        let ms = t.elapsed().as_secs_f64() * 1e3;
        let verdict = match &r {
            Ok(out) => meets_oracle(&k, &out.result.shape, &input.expect),
            Err(f) => Err(f.message.clone()),
        };
        let by = r.as_ref().ok().and_then(|o| o.report.accepted);
        match verdict {
            Ok(()) => {
                passed += 1;
                eprintln!("{}: ok by {by:?} in {ms:.0} ms", c.id);
            }
            Err(e) => eprintln!("{}: FAILED in {ms:.0} ms: {e}", c.id),
        }
    }
    let rate = f64::from(passed) / f64::from(total.max(1));
    eprintln!("corner3: {passed} / {total} ({:.1} %)", 100.0 * rate);
    assert!(total >= 20, "only {total} corner3 cases");
    assert!(rate >= 0.95, "corner3 success {passed} / {total}");
}

/// Done-when 2.
#[test]
fn corner_patches_are_g1() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = raw();
    let (mut corners, mut worst) = (0, PatchContinuity::default());
    for c in corpus() {
        let Some(input) = fillet_input(&k, &c) else {
            continue;
        };
        let Some(Ok(out)) = run_patch(&k, &input, PatchKind::Own) else {
            continue;
        };
        if out.report.accepted != Some(StrategyId::CornerPatch) {
            continue;
        }
        let (n, m) = worst_continuity(&k, &out);
        assert!(n > 0, "{}: no patch faces in the history", c.id);
        assert!(meets_g1(&m), "{}: {m:?}", c.id);
        assert!(
            m.samples >= SAMPLES * m.edges,
            "{}: {} samples on {} edges",
            c.id,
            m.samples,
            m.edges
        );
        corners += n;
        worst.g0 = worst.g0.max(m.g0);
        worst.g1_deg = worst.g1_deg.max(m.g1_deg);
        worst.inner_g0 = worst.inner_g0.max(m.inner_g0);
        worst.inner_g1_deg = worst.inner_g1_deg.max(m.inner_g1_deg);
    }
    eprintln!(
        "{corners} corner patches: worst G0 {:.1e} mm, G1 {:.4}° to the faces around, {:.1e} mm, {:.4}° between patch faces",
        worst.g0, worst.g1_deg, worst.inner_g0, worst.inner_g1_deg
    );
    assert!(corners >= 30, "only {corners} corner patches measured");
}

/// Done-when 3: both candidates on every corpus corner.
#[test]
fn both_candidates_are_measured() {
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = raw();
    let mut cases = 0;
    let mut ok = [0_usize; 2];
    let mut millis = [Vec::new(), Vec::new()];
    eprintln!(
        "| case | corners | candidate | outcome | ms | ms / corner | G0 mm | G1° | inner G0 mm | inner G1° |"
    );
    eprintln!("|---|---|---|---|---|---|---|---|---|---|");
    for c in corpus() {
        let Some(input) = fillet_input(&k, &c) else {
            continue;
        };
        let mut counted = false;
        for (slot, patch) in PatchKind::ALL.into_iter().enumerate() {
            let t = Instant::now();
            let Some(r) = run_patch(&k, &input, patch) else {
                break;
            };
            let ms = t.elapsed().as_secs_f64() * 1e3;
            match r {
                Ok(out) if out.report.accepted == Some(StrategyId::CornerPatch) => {
                    let (n, m) = worst_continuity(&k, &out);
                    if !counted {
                        cases += 1;
                        counted = true;
                    }
                    let good =
                        meets_g1(&m) && k.check(&out.result.shape, &CheckOpts::default()).valid;
                    #[allow(clippy::cast_precision_loss, reason = "a few corners")]
                    let per = ms / n.max(1) as f64;
                    eprintln!(
                        "| {} | {n} | {} | {} | {ms:.0} | {per:.0} | {:.1e} | {:.4} | {:.1e} | {:.4} |",
                        c.id,
                        patch.name(),
                        if good { "ok" } else { "out of bounds" },
                        m.g0,
                        m.g1_deg,
                        m.inner_g0,
                        m.inner_g1_deg
                    );
                    if good {
                        ok[slot] += 1;
                        millis[slot].push(per);
                    }
                }
                // A plan without a corner: not a corner case.
                Ok(_) => break,
                Err(e) => {
                    if !counted {
                        cases += 1;
                        counted = true;
                    }
                    eprintln!(
                        "| {} | – | {} | {:?}: {} | {ms:.0} | | | | | |",
                        c.id,
                        patch.name(),
                        e.class,
                        e.message
                    );
                }
            }
        }
    }
    for (slot, patch) in PatchKind::ALL.into_iter().enumerate() {
        let v = &mut millis[slot];
        v.sort_by(f64::total_cmp);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            clippy::cast_precision_loss,
            reason = "an index into a short list"
        )]
        let p = |q: f64| {
            v.get((v.len().saturating_sub(1) as f64 * q).round() as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        eprintln!(
            "{}: {} / {cases} corner cases within bounds, ms per corner p50 {:.0}, p95 {:.0}",
            patch.name(),
            ok[slot],
            p(0.5),
            p(0.95)
        );
    }
    assert!(cases >= 15, "only {cases} corner cases");
    assert_eq!(ok[1], cases, "the own patch must pass on every corner case");
}

/// Both candidates on every corpus case with a three-edge corner (`AMG_KH19_IDS`: comma-
/// separated id suffixes, default all; `AMG_KH19_CHAIN=1`: the whole chain instead).
#[test]
#[ignore = "diagnostics for development"]
fn print_corner_patches() {
    if !OCCT_BACKEND {
        return;
    }
    let ids = std::env::var("AMG_KH19_IDS").unwrap_or_default();
    let _ = tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .with_writer(std::io::stderr)
        .try_init();
    let k = raw();
    for c in corpus()
        .iter()
        .filter(|c| ids.is_empty() || ids.split(',').any(|i| c.id.ends_with(i)))
    {
        let Some(input) = fillet_input(&k, c) else {
            continue;
        };
        let corner3 = c.has_tag("corner3");
        if std::env::var("AMG_KH19_CHAIN").is_ok() {
            let job = JobCtx::detached();
            let cx = RobustCtx::new(&job);
            match fillet(
                &k,
                &input.shape,
                &input.edges,
                &input.opts,
                &RetryPolicy::recompute(),
                &cx,
            ) {
                Ok(out) => eprintln!("{} chain: ok by {:?}", c.id, out.report.accepted),
                Err(f) => {
                    eprintln!("{} chain: FAILED {}", c.id, f.message);
                    for a in f.diagnosis.report.dump_attempts() {
                        eprintln!("    {}: {}", a.strategy, a.outcome);
                    }
                }
            }
            continue;
        }
        let scope = analytic_scope(&k, &input.shape, &input.edges);
        for patch in PatchKind::ALL {
            let t = Instant::now();
            let Some(r) = run_patch(&k, &input, patch) else {
                if corner3 {
                    eprintln!("{} corner3 scope={scope}: out of scope", c.id);
                }
                break;
            };
            let ms = t.elapsed().as_secs_f64() * 1e3;
            match r {
                Ok(out) if out.report.accepted == Some(StrategyId::CornerPatch) => {
                    let (n, m) = worst_continuity(&k, &out);
                    let valid = k.check(&out.result.shape, &CheckOpts::default()).valid;
                    eprintln!(
                        "{} {} corner3={corner3}: ok valid={valid} {n} corners {ms:.1} ms tol={:.1e} {m:?}",
                        c.id,
                        patch.name(),
                        out.result.shape.max_tolerance(),
                    );
                }
                Ok(_) => break,
                Err(e) => eprintln!(
                    "{} {} corner3={corner3}: FAILED {ms:.1} ms {:?}: {}",
                    c.id,
                    patch.name(),
                    e.class,
                    e.message
                ),
            }
        }
    }
}

mod parts {
    use super::*;
    use amg_brep::{InputSub, OpRole, Relation, SubKind, SubShape};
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

    /// The three edges at the origin corner of a cube of side `a`.
    fn corner_edges(k: &OcctKernel, s: &Shape, a: f64) -> [EdgeId; 3] {
        let h = 0.5 * a;
        [
            edge_near(k, s, Point3::new(h, 0.0, 0.0)),
            edge_near(k, s, Point3::new(0.0, h, 0.0)),
            edge_near(k, s, Point3::new(0.0, 0.0, h)),
        ]
    }

    fn with_radii(edges: [EdgeId; 3], radii: [f64; 3]) -> Vec<(EdgeId, FilletSpec)> {
        edges
            .into_iter()
            .zip(radii)
            .map(|(e, r)| (e, FilletSpec::Constant(r)))
            .collect()
    }

    /// The own-patch corner, checked: one patch, G1 at 50 samples, a valid solid.
    fn corner_fillet(k: &OcctKernel, s: &Shape, edges: &[(EdgeId, FilletSpec)]) -> RobustOutput {
        let job = JobCtx::detached();
        let cx = RobustCtx::new(&job);
        let out = analytic_only_with(
            k,
            s,
            edges,
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
            &cx,
            PatchKind::Own,
        )
        .expect("in scope")
        .expect("built");
        assert_eq!(out.report.accepted, Some(StrategyId::CornerPatch));
        let (n, m) = worst_continuity(k, &out);
        assert_eq!(n, 1);
        assert!(meets_g1(&m), "{m:?}");
        assert!(k.check(&out.result.shape, &CheckOpts::default()).valid);
        out
    }

    #[test]
    fn equal_radii_box_corner_is_close_to_the_rolling_ball() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let (a, r) = (10.0, 2.0);
        let s = box_at(&k, Vec3::new(a, a, a));
        let out = corner_fillet(&k, &s, &with_radii(corner_edges(&k, &s, a), [r; 3]));
        let v = out.result.shape.volume().unwrap();
        // The rolling ball's corner (a sphere octant): three edge wastes outside the corner
        // cube, and the cube less the octant.
        let r3 = r * r * r;
        let ball = a * a * a - 3.0 * r * r * (1.0 - PI / 4.0) * (a - r) - (r3 - PI * r3 / 6.0);
        let full = a * a * a - 3.0 * r * r * (1.0 - PI / 4.0) * a;
        eprintln!("volume {v}, rolling ball {ball}, full-length edge wastes {full}");
        // The setback patch spans more of the corner than the octant and dips a little below
        // it (measured: 0.069 r³ less volume than the ball at r = 2), but never as far as
        // three full-length edge wastes.
        assert!(v > full && v < ball, "{v}");
        assert!(ball - v <= 0.1 * r3, "{v} vs {ball}");
    }

    #[test]
    fn unequal_radii_box_corner_is_g1() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let a = 10.0;
        let s = box_at(&k, Vec3::new(a, a, a));
        corner_fillet(
            &k,
            &s,
            &with_radii(corner_edges(&k, &s, a), [1.0, 2.0, 3.0]),
        );
    }

    #[test]
    fn the_patch_faces_come_from_the_vertex() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let a = 10.0;
        let s = box_at(&k, Vec3::new(a, a, a));
        let edges = with_radii(corner_edges(&k, &s, a), [1.5; 3]);
        let out = corner_fillet(&k, &s, &edges);
        let h = &out.result.history;
        let corners = patch_faces(h);
        assert_eq!(corners.len(), 1, "{corners:?}");
        let (v, faces) = &corners[0];
        assert!(s.vertex_point(*v).length() < 1e-9, "the origin vertex");
        assert!(faces.len() >= 3, "{faces:?}");
        for f in faces {
            let o = SubShape {
                kind: SubKind::Face,
                index: f.0,
            };
            assert_eq!(h.role_of(o), Some(&OpRole::CornerPatch));
        }
        // Every blend face still comes from its edge.
        for (e, _) in &edges {
            let rel: Vec<&Relation> = h
                .of_input(InputSub {
                    operand: 0,
                    sub: SubShape {
                        kind: SubKind::Edge,
                        index: e.0,
                    },
                })
                .collect();
            assert!(
                rel.iter().any(|r| matches!(r, Relation::Generated(x)
                    if x.iter().any(|o| o.kind == SubKind::Face))),
                "edge {e:?}: {rel:?}"
            );
        }
    }

    #[test]
    fn corner_patches_are_deterministic() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let a = 10.0;
        let s = box_at(&k, Vec3::new(a, a, a));
        let edges = with_radii(corner_edges(&k, &s, a), [1.2, 1.8, 2.4]);
        let text = |s: &Shape| {
            let mut b = Vec::new();
            s.write_text(&mut b).unwrap();
            b
        };
        let x = corner_fillet(&k, &s, &edges);
        let y = corner_fillet(&k, &s, &edges);
        assert_eq!(text(&x.result.shape), text(&y.result.shape));
        assert_eq!(x.result.history, y.result.history);
    }

    #[test]
    fn a_cancelled_corner_stops() {
        if !OCCT_BACKEND {
            return;
        }
        let k = raw();
        let a = 10.0;
        let s = box_at(&k, Vec3::new(a, a, a));
        let edges = with_radii(corner_edges(&k, &s, a), [1.0; 3]);
        let job = JobCtx::detached();
        job.cancel_token().cancel();
        let cx = RobustCtx::new(&job);
        let r = analytic_only_with(
            &k,
            &s,
            &edges,
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
            &cx,
            PatchKind::Own,
        )
        .expect("in scope");
        assert!(r.is_err(), "a cancelled job gives no result");
    }
}
