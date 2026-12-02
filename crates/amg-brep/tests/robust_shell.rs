//! S20 KH-22: shell on fully filleted parts (the IO-20 finding: `filleted_box.step` with its top
//! removed failed with "shell failed on 20 sub-shape(s)").
//!
//! - `filleted_box_step_shells` (Done-when 1): `filleted_box.step` (every edge r 1) shelled with
//!   its top removed, 0.5, 1 and 2 mm inward, through `robust::shell::shell` and through
//!   `HardenedKernel::shell`: one valid closed solid, volume within 0.5 % of the closed form
//!   (in practice ~1e-12).
//! - `rounded_boxes_shell` (Done-when 1): a modelled 30 × 20 × 15 box with every edge rounded by
//!   r 1, 2, 5 mm, top removed, walls thinner than, equal to and thicker than r, both joins.
//! - `outward_and_hollow_shells`: the outward shell with an opening (always invalid from OCCT)
//!   and closed (hollow) shells inward and outward.
//! - `shell_history_roles`: kept faces map 1:1, the removed face is not kept, walls are
//!   `ShellInner` generated from the part, the opening's faces `Lateral` generated from the
//!   removed face; the whole history passes the result's index space.
//! - `sharp_box_stays_direct`: the direct shell is accepted and identical to `MakeThickSolid`.
//! - `shell_is_deterministic`, `shell_honours_cancellation`.
//! - `closed_offset_of_a_blended_solid_is_a_solid`: the shim change behind the cavity (OCCT
//!   returns a closed shell, the shim makes it a solid), Steiner volumes.

#![cfg(feature = "occt")]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test code: a failing call is the failure"
)]

use std::f64::consts::PI;
use std::path::Path;

use amg_brep::capture::FailureClass;
use amg_brep::geom::GeomClass;
use amg_brep::robust::shell::{has_walls, shell};
use amg_brep::robust::{HardenedKernel, RetryPolicy, RobustCtx, RobustOutput, StrategyId};
use amg_brep::{
    BrepKernel, CheckOpts, FaceId, FilletOpts, FilletSpec, ImportOpts, InputSub, JobCtx,
    KernelConfig, OcctKernel, OffsetJoin, OpRole, Plane, Relation, Shape, ShellOpts, SubKind,
    SubShape, Validate, Vec3,
};

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    })
}

fn face(f: FaceId) -> SubShape {
    SubShape {
        kind: SubKind::Face,
        index: f.0,
    }
}

fn steiner(a: f64, b: f64, c: f64, r: f64) -> f64 {
    let (x, y, z) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
    x * y * z
        + 2.0 * r * (x * y + y * z + z * x)
        + PI * r * r * (x + y + z)
        + 4.0 / 3.0 * PI * r.powi(3)
}

/// The exact volume of an `a × b × c` box with every edge rounded by `r`, shelled `t`
/// (negative: inward) with `open` (0, 1 or 2) caps removed.
fn shell_volume(a: f64, b: f64, c: f64, r: f64, t: f64, open: f64) -> f64 {
    let d = t.abs();
    let part = steiner(a, b, c, r);
    if t > 0.0 {
        let core = steiner(a + 2.0 * d, b + 2.0 * d, c + 2.0 * d, r + d);
        return core - part - open * (a - 2.0 * r) * (b - 2.0 * r) * d;
    }
    let (x, y, z) = (a - 2.0 * d, b - 2.0 * d, c - 2.0 * d);
    let (core, cap) = if d < r {
        (steiner(x, y, z, r - d), (a - 2.0 * r) * (b - 2.0 * r))
    } else {
        (x * y * z, x * y)
    };
    part - core - open * cap * d
}

fn rounded_box(k: &dyn BrepKernel, a: f64, b: f64, c: f64, r: f64) -> Shape {
    let bx = k.make_box(&Plane::XY, Vec3::new(a, b, c)).unwrap().shape;
    let edges: Vec<_> = bx.edges().map(|e| (e, FilletSpec::Constant(r))).collect();
    k.fillet(&bx, &edges, &FilletOpts::default(), &JobCtx::detached())
        .unwrap()
        .shape
}

fn step_box() -> Shape {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/brep/step/filleted_box.step");
    let model = amg_brep::io::read_step(&path, &ImportOpts::default(), &JobCtx::detached())
        .expect("filleted_box.step");
    model
        .nodes()
        .into_iter()
        .find_map(|n| n.shape.clone())
        .expect("a part")
}

/// The planar face at the top (`top`) or the bottom of `s`.
fn cap(k: &dyn BrepKernel, s: &Shape, top: bool) -> FaceId {
    let bb = s.bbox();
    let z = if top { bb.max.z } else { bb.min.z };
    let hits: Vec<FaceId> = s
        .faces()
        .filter(|&f| {
            let g = k.sub_geom(s, face(f)).unwrap();
            g.class == GeomClass::Plane && (g.centroid.z - z).abs() < 1e-7
        })
        .collect();
    assert_eq!(hits.len(), 1);
    hits[0]
}

fn opts(t: f64, join: OffsetJoin) -> ShellOpts {
    ShellOpts {
        thickness: t,
        join,
        per_face: Vec::new(),
        tol: 0.0,
    }
}

/// One solid, BRepCheck-valid, every edge shared by two face uses (a seam by its face twice, a
/// degenerate edge by one).
fn assert_valid_closed_solid(k: &dyn BrepKernel, s: &Shape, what: &str) {
    assert_eq!(s.solids().len(), 1, "{what}: one solid");
    let check = k.check(s, &CheckOpts::default());
    assert!(check.valid, "{what}: {:?}", check.problems);
    for e in s.edges() {
        let faces = s.edge_faces(e);
        let ok = match faces {
            [_, _] => true,
            [f] => s.is_seam(e, *f) || s.curve(e).is_none(),
            _ => false,
        };
        assert!(ok, "{what}: edge {e:?} bounds {} face(s)", faces.len());
    }
}

/// Runs the chain and checks the result against the exact volume (Done-when 1: 0.5 %).
fn check_shell(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    o: &ShellOpts,
    want: f64,
    what: &str,
) -> RobustOutput {
    let job = JobCtx::detached();
    let start = std::time::Instant::now();
    let out = shell(
        k,
        s,
        remove,
        o,
        &RetryPolicy::recompute(),
        &RobustCtx::new(&job),
    )
    .unwrap_or_else(|e| panic!("{what}: {} ({:?})", e.message, e.report.attempts));
    let ms = start.elapsed().as_secs_f64() * 1e3;
    assert_valid_closed_solid(k, &out.result.shape, what);
    assert!(has_walls(&out.result), "{what}: no walls");
    let v = k.mass_props(&out.result.shape).unwrap().volume;
    let rel = (v - want).abs() / want;
    eprintln!(
        "{what}: {} faces, volume {v:.4} vs {want:.4} (rel {rel:.1e}), {:?}, {ms:.0} ms",
        out.result.shape.faces().len(),
        out.report.accepted
    );
    assert!(rel <= 5e-3, "{what}: volume {v} vs {want} (rel {rel:.2e})");
    out
}

#[test]
fn filleted_box_step_shells() {
    let k = kernel();
    let s = step_box();
    assert_eq!(s.faces().len(), 26);
    let top = cap(&k, &s, true);
    // The IO-20 failure: the raw kernel refuses or leaves the body unchanged.
    let raw = k.shell(
        &s,
        &[top],
        &opts(-1.0, OffsetJoin::Intersection),
        &JobCtx::detached(),
    );
    assert!(
        raw.as_ref().map_or(true, |r| !has_walls(r)),
        "MakeThickSolid now shells filleted_box.step: drop the cavity?"
    );
    let hardened = HardenedKernel::new(kernel(), RetryPolicy::recompute(), None);
    for t in [0.5, 1.0, 2.0] {
        let o = opts(-t, OffsetJoin::Intersection);
        let want = shell_volume(10.0, 20.0, 30.0, 1.0, -t, 1.0);
        let out = check_shell(
            &k,
            &s,
            &[top],
            &o,
            want,
            &format!("filleted_box.step t {t}"),
        );
        assert_eq!(out.report.accepted, Some(StrategyId::ShellCavity));
        // The hardened kernel routes shell through the chain.
        let via = hardened.shell(&s, &[top], &o, &JobCtx::detached()).unwrap();
        assert_valid_closed_solid(&k, &via.shape, "HardenedKernel::shell");
        let v = k.mass_props(&via.shape).unwrap().volume;
        assert!((v - want).abs() <= 5e-3 * want, "{v} vs {want}");
    }
}

#[test]
fn rounded_boxes_shell() {
    let k = kernel();
    let (a, b, c) = (30.0, 20.0, 15.0);
    for r in [1.0, 2.0, 5.0] {
        let s = rounded_box(&k, a, b, c, r);
        let top = cap(&k, &s, true);
        // Below, at and above the radius (5 mm: 6 mm, the widest that leaves a cavity).
        let walls: [f64; 3] = if r < 5.0 {
            [0.5 * r, r, 1.5 * r]
        } else {
            [1.0, 5.0, 6.0]
        };
        for t in walls {
            for join in [OffsetJoin::Intersection, OffsetJoin::Arc] {
                check_shell(
                    &k,
                    &s,
                    &[top],
                    &opts(-t, join),
                    shell_volume(a, b, c, r, -t, 1.0),
                    &format!("box r {r}, t {t}, {join:?}"),
                );
            }
        }
    }
}

#[test]
fn outward_and_hollow_shells() {
    let k = kernel();
    let (a, b, c) = (30.0, 20.0, 15.0);
    let s = rounded_box(&k, a, b, c, 2.0);
    let top = cap(&k, &s, true);
    let bottom = cap(&k, &s, false);
    for t in [1.0, 3.0] {
        check_shell(
            &k,
            &s,
            &[top],
            &opts(t, OffsetJoin::Intersection),
            shell_volume(a, b, c, 2.0, t, 1.0),
            &format!("outward t {t}"),
        );
    }
    for t in [-1.0, -3.0, 1.0] {
        check_shell(
            &k,
            &s,
            &[],
            &opts(t, OffsetJoin::Intersection),
            shell_volume(a, b, c, 2.0, t, 0.0),
            &format!("hollow t {t}"),
        );
    }
    check_shell(
        &k,
        &s,
        &[top, bottom],
        &opts(-1.0, OffsetJoin::Intersection),
        shell_volume(a, b, c, 2.0, -1.0, 2.0),
        "tube t 1",
    );
}

#[test]
fn shell_history_roles() {
    let k = kernel();
    let s = step_box();
    let top = cap(&k, &s, true);
    for t in [0.5, 1.0] {
        history_roles(&k, &s, top, t);
    }
}

fn history_roles(k: &dyn BrepKernel, s: &Shape, top: FaceId, t: f64) {
    let out = check_shell(
        k,
        s,
        &[top],
        &opts(-t, OffsetJoin::Intersection),
        shell_volume(10.0, 20.0, 30.0, 1.0, -t, 1.0),
        &format!("history t {t}"),
    );
    let r = &out.result;
    let h = &r.history;
    let n_faces = r.shape.count(SubKind::Face);
    let input = |f: FaceId| InputSub {
        operand: 0,
        sub: face(f),
    };
    // Every kept face of the part maps to faces of the result, the removed one does not.
    for f in s.faces() {
        let rel: Vec<&Relation> = h.of_input(input(f)).collect();
        let kept: Vec<SubShape> = rel
            .iter()
            .flat_map(|r| match r {
                Relation::Modified(v) => v.to_vec(),
                Relation::Kept(x) => vec![*x],
                _ => Vec::new(),
            })
            .collect();
        if f == top {
            assert!(kept.is_empty(), "the removed face is kept: {rel:?}");
        } else {
            assert_eq!(kept.len(), 1, "face {f:?}: {rel:?}");
            assert!(kept[0].index < n_faces);
            assert_eq!(h.role_of(kept[0]), None, "a part face has no role");
        }
    }
    // Every result face has a source and the walls and opening faces their roles.
    let mut walls = 0;
    let mut lateral = 0;
    for f in r.shape.faces() {
        assert!(
            !h.sources_of(face(f)).is_empty(),
            "result face {f:?} has no source"
        );
        match h.role_of(face(f)) {
            Some(OpRole::ShellInner) => walls += 1,
            Some(OpRole::Lateral) => {
                lateral += 1;
                assert!(
                    h.sources_of(face(f))
                        .iter()
                        .any(|(i, _)| i.sub == face(top)),
                    "an opening face not generated from the removed face"
                );
            }
            _ => {}
        }
    }
    // t < r: the walls are the offset of the 25 kept faces, and the opening leaves a planar rim
    // between the top blends' inner offsets and the part (Lateral). t = r: the blends erode to 5
    // planar walls and the opening's sweep meets the blends' boundary exactly: no rim face.
    eprintln!("t {t}: walls {walls}, opening faces {lateral}, faces {n_faces}");
    if t < 1.0 {
        assert!(walls >= 20, "{walls} walls");
        assert!(lateral >= 1, "{lateral} opening faces");
    } else {
        assert_eq!((walls, lateral, n_faces), (5, 0, 30));
    }
    assert_eq!(h.operand_counts.len(), 1);
}

#[test]
fn sharp_box_stays_direct() {
    let k = kernel();
    let s = k
        .make_box(&Plane::XY, Vec3::new(30.0, 20.0, 15.0))
        .unwrap()
        .shape;
    let top = cap(&k, &s, true);
    for t in [-1.0, 1.0] {
        let o = opts(t, OffsetJoin::Intersection);
        let raw = k.shell(&s, &[top], &o, &JobCtx::detached()).unwrap();
        let job = JobCtx::detached();
        let out = shell(
            &k,
            &s,
            &[top],
            &o,
            &RetryPolicy::recompute(),
            &RobustCtx::new(&job),
        )
        .unwrap();
        assert_eq!(out.report.accepted, Some(StrategyId::Direct));
        assert_eq!(out.report.attempts.len(), 1);
        assert_eq!(out.result.shape.faces().len(), raw.shape.faces().len());
        assert_eq!(out.result.history, raw.history);
        let (v, w) = (
            k.mass_props(&out.result.shape).unwrap().volume,
            k.mass_props(&raw.shape).unwrap().volume,
        );
        assert!((v - w).abs() <= 1e-9 * w, "{v} vs {w}");
    }
}

#[test]
fn shell_is_deterministic() {
    let k = kernel();
    let s = step_box();
    let top = cap(&k, &s, true);
    let o = opts(-1.0, OffsetJoin::Intersection);
    let run = || {
        let job = JobCtx::detached();
        shell(
            &k,
            &s,
            &[top],
            &o,
            &RetryPolicy::recompute(),
            &RobustCtx::new(&job),
        )
        .unwrap()
    };
    let (x, y) = (run(), run());
    assert_eq!(x.report.without_timing(), y.report.without_timing());
    assert_eq!(x.result.history, y.result.history);
    let mut bx = Vec::new();
    let mut by = Vec::new();
    x.result.shape.write_text(&mut bx).unwrap();
    y.result.shape.write_text(&mut by).unwrap();
    assert_eq!(bx, by, "the two results differ");
}

#[test]
fn shell_honours_cancellation() {
    let k = kernel();
    let s = step_box();
    let top = cap(&k, &s, true);
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let job = JobCtx::with_token(token);
    let err = shell(
        &k,
        &s,
        &[top],
        &opts(-1.0, OffsetJoin::Intersection),
        &RetryPolicy::recompute(),
        &RobustCtx::new(&job),
    )
    .unwrap_err();
    assert_eq!(err.class, FailureClass::Cancelled, "{}", err.message);
}

#[test]
fn closed_offset_of_a_blended_solid_is_a_solid() {
    let k = kernel();
    let s = rounded_box(&k, 30.0, 20.0, 15.0, 2.0);
    // Inward below the radius and outward: every face is offset, the result closes by itself.
    for (d, want) in [
        (-1.0, steiner(28.0, 18.0, 13.0, 1.0)),
        (1.0, steiner(32.0, 22.0, 17.0, 3.0)),
    ] {
        let r = k
            .offset(&s, d, OffsetJoin::Intersection, 0.0, &JobCtx::detached())
            .unwrap_or_else(|e| panic!("offset {d}: {e}"));
        assert_valid_closed_solid(&k, &r.shape, &format!("offset {d}"));
        let v = k.mass_props(&r.shape).unwrap().volume;
        assert!((v - want).abs() <= 1e-6 * want, "offset {d}: {v} vs {want}");
    }
}
