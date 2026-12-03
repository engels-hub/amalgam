//! S04 SOL-21 on S20's fillet: `robust::fillet::setback` (the "setback" corner type on KH-19's
//! corner patches) and `setback_corners` (the corners and the setbacks that fit).
//!
//! - automatic setbacks give the KH-19 corner patch (accepted as `CornerPatch`, G1, valid);
//! - given setbacks: larger ones work, too small / too large ones fail `InvalidInput` naming the
//!   corner's three edges;
//! - edge sets without a three-edge corner give `fillet`'s result unchanged;
//! - corners the patch can't take fall back to rolling-ball corners with a report warning;
//! - `fillet` and `analytic_only` are unchanged (default setbacks).
//! - `print_setback_laps` (ignored): the corner pass's lap times on the 8-corner cube.

#![cfg(feature = "occt")]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::result_large_err,
    reason = "tests"
)]

use amg_brep::capture::FailureClass;
use amg_brep::robust::corner::{
    CHECK_SAMPLES, MAX_G0, MAX_G1_DEG, Setbacks, continuity, patch_faces,
};
use amg_brep::robust::fillet::{fillet, setback, setback_corners};
use amg_brep::robust::{RetryPolicy, RobustCtx, RobustOutput, StrategyId};
use amg_brep::{
    BrepKernel, CheckOpts, EdgeId, FilletOpts, FilletSpec, JobCtx, KernelConfig, OcctKernel, Shape,
    SubKind, SubShape, Validate,
};
use amg_core::{Plane, Point3, Vec3};

fn raw() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    })
}

fn cube(k: &OcctKernel, a: f64) -> Shape {
    k.make_box(&Plane::XY, Vec3::new(a, a, a)).unwrap().shape
}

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

/// The three edges at the origin corner of a cube of side `a`, radius `r`.
fn corner(k: &OcctKernel, s: &Shape, a: f64, r: [f64; 3]) -> Vec<(EdgeId, FilletSpec)> {
    let h = 0.5 * a;
    [
        Point3::new(h, 0.0, 0.0),
        Point3::new(0.0, h, 0.0),
        Point3::new(0.0, 0.0, h),
    ]
    .into_iter()
    .zip(r)
    .map(|(p, r)| (edge_near(k, s, p), FilletSpec::Constant(r)))
    .collect()
}

fn run(
    k: &OcctKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    sb: &Setbacks,
) -> Result<RobustOutput, amg_brep::robust::fillet::FilletFailure> {
    let job = JobCtx::detached();
    setback(
        k,
        s,
        edges,
        &FilletOpts::default(),
        &RetryPolicy::recompute(),
        &RobustCtx::new(&job),
        sb,
    )
}

#[track_caller]
fn check_patch(k: &OcctKernel, out: &RobustOutput) {
    assert_eq!(out.report.accepted, Some(StrategyId::CornerPatch));
    assert!(k.check(&out.result.shape, &CheckOpts::default()).valid);
    assert_eq!(out.result.shape.solids().len(), 1);
    let patches = patch_faces(&out.result.history);
    assert!(!patches.is_empty());
    for (_, faces) in patches {
        assert_eq!(faces.len(), 6);
        let c = continuity(k, &out.result.shape, &faces, CHECK_SAMPLES).unwrap();
        assert!(c.g0 <= MAX_G0 && c.g1_deg <= MAX_G1_DEG, "{c:?}");
        assert!(
            c.inner_g0 <= MAX_G0 && c.inner_g1_deg <= MAX_G1_DEG,
            "{c:?}"
        );
    }
}

#[test]
fn automatic_setbacks_patch_a_box_corner() {
    let k = raw();
    let s = cube(&k, 20.0);
    let edges = corner(&k, &s, 20.0, [2.0; 3]);
    let limits = setback_corners(&k, &s, &edges).unwrap();
    assert_eq!(limits.len(), 1);
    let l = &limits[0];
    assert!((l.point - Point3::ZERO).length() < 1e-9);
    assert_eq!(
        {
            let mut e = l.edges;
            e.sort();
            e
        },
        {
            let mut e: Vec<EdgeId> = edges.iter().map(|(e, _)| *e).collect();
            e.sort();
            [e[0], e[1], e[2]]
        }
    );
    // KH-19's rule on a right-angle corner with equal radii: 1.25 r.
    assert!(
        l.auto.iter().all(|a| (a - 2.5).abs() < 1e-9),
        "{:?}",
        l.auto
    );
    assert!((l.max - 19.8).abs() < 1e-6, "{}", l.max);
    let out = run(&k, &s, &edges, &Setbacks::default()).unwrap();
    check_patch(&k, &out);
    assert!(out.report.warnings.is_empty(), "{:?}", out.report.warnings);
    // Unequal radii: each edge has its own automatic setback; the smallest allowed is the
    // largest of them.
    let mixed = corner(&k, &s, 20.0, [1.0, 2.0, 3.0]);
    let l = &setback_corners(&k, &s, &mixed).unwrap()[0];
    assert!(l.auto.iter().any(|a| (a - l.min()).abs() < 1e-12));
    check_patch(&k, &run(&k, &s, &mixed, &Setbacks::default()).unwrap());
}

#[test]
fn given_setbacks_grow_the_patch_and_misfits_fail_naming_the_corner() {
    let k = raw();
    let s = cube(&k, 20.0);
    let edges = corner(&k, &s, 20.0, [2.0; 3]);
    let mut vols = Vec::new();
    for d in [2.5, 3.5, 5.0] {
        let out = run(
            &k,
            &s,
            &edges,
            &Setbacks {
                all: Some(d),
                at: Vec::new(),
            },
        )
        .unwrap_or_else(|e| panic!("{d}: {}", e.message));
        check_patch(&k, &out);
        vols.push(out.result.shape.volume().unwrap());
    }
    println!("SOL-21 setback 2.5 / 3.5 / 5 mm volumes: {vols:?}");
    assert!(vols.windows(2).all(|w| w[1] < w[0]), "{vols:?}");
    // The automatic setback equals the smallest given one.
    let auto = run(&k, &s, &edges, &Setbacks::default()).unwrap();
    assert!((auto.result.shape.volume().unwrap() - vols[0]).abs() < 1e-9);

    let mut want: Vec<EdgeId> = edges.iter().map(|(e, _)| *e).collect();
    want.sort();
    for (d, what) in [(2.0, "below the smallest"), (19.9, "above the largest")] {
        let e = run(
            &k,
            &s,
            &edges,
            &Setbacks {
                all: Some(d),
                at: Vec::new(),
            },
        )
        .unwrap_err();
        assert_eq!(e.class, FailureClass::InvalidInput);
        assert!(e.message.contains(what), "{}", e.message);
        let mut got: Vec<EdgeId> = e.diagnosis.failing.iter().map(|f| f.edge).collect();
        got.sort();
        assert_eq!(got, want);
    }
    // A per-vertex setback overrides `all`.
    let v = setback_corners(&k, &s, &edges).unwrap()[0].vertex;
    let per = Setbacks {
        all: Some(1.0),
        at: vec![(v, 3.5)],
    };
    assert_eq!(per.of(v), Some(3.5));
    let out = run(&k, &s, &edges, &per).unwrap();
    assert!((out.result.shape.volume().unwrap() - vols[1]).abs() < 1e-9);
}

#[test]
fn sets_without_corners_are_the_rolling_ball_fillet() {
    let k = raw();
    let s = cube(&k, 20.0);
    let one = vec![(
        edge_near(&k, &s, Point3::new(10.0, 0.0, 0.0)),
        FilletSpec::Constant(2.0),
    )];
    assert_eq!(setback_corners(&k, &s, &one).map(|l| l.len()), Some(0));
    let job = JobCtx::detached();
    let cx = RobustCtx::new(&job);
    let p = RetryPolicy::recompute();
    let a = setback(
        &k,
        &s,
        &one,
        &FilletOpts::default(),
        &p,
        &cx,
        &Setbacks::default(),
    )
    .unwrap();
    let b = fillet(&k, &s, &one, &FilletOpts::default(), &p, &cx).unwrap();
    assert_eq!(a.report.accepted, Some(StrategyId::Direct));
    assert!(a.report.warnings.is_empty());
    // The same `fillet` call: the same volume to the bit.
    assert_eq!(
        a.result.shape.volume().unwrap().to_bits(),
        b.result.shape.volume().unwrap().to_bits()
    );
}

#[test]
fn corners_the_patch_cannot_take_are_rolling_balls_with_a_warning() {
    // All 12 edges of a 10 mm cube with r 4.9: the automatic setback (6.1 mm) leaves no blend.
    let k = raw();
    let s = cube(&k, 10.0);
    let all: Vec<(EdgeId, FilletSpec)> =
        s.edges().map(|e| (e, FilletSpec::Constant(4.9))).collect();
    assert!(setback_corners(&k, &s, &all).is_none());
    let out = run(&k, &s, &all, &Setbacks::default()).unwrap();
    assert_eq!(out.report.accepted, Some(StrategyId::Direct));
    assert!(
        out.report.warnings[0].starts_with("8 corner(s) are rolling-ball blends"),
        "{:?}",
        out.report.warnings
    );
}

/// The corner pass's lap times (`tracing` debug lines) for the 8 corners of a 20 mm cube, r 1,
/// under the interactive (preview) and the recompute policy.
#[test]
#[ignore = "timing probe; run with --no-capture"]
fn print_setback_laps() {
    use std::time::Instant;
    let subscriber = tracing_subscriber::fmt()
        .with_max_level(tracing::Level::DEBUG)
        .with_test_writer()
        .finish();
    let _g = tracing::subscriber::set_default(subscriber);
    let k = raw();
    let s = cube(&k, 20.0);
    let all: Vec<(EdgeId, FilletSpec)> =
        s.edges().map(|e| (e, FilletSpec::Constant(1.0))).collect();
    for (name, mut p) in [
        ("interactive", RetryPolicy::interactive()),
        ("recompute", RetryPolicy::recompute()),
    ] {
        p.validation.brepcheck = name == "recompute";
        let job = JobCtx::detached();
        let t = Instant::now();
        let out = setback(
            &k,
            &s,
            &all,
            &FilletOpts::default(),
            &p,
            &RobustCtx::new(&job),
            &Setbacks::default(),
        );
        println!(
            "SOL-21 laps {name}: {:?} total, ok {}",
            t.elapsed(),
            out.is_ok()
        );
    }
}
