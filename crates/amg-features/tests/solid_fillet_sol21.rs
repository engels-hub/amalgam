//! SOL-21: setback corners for `solid.fillet` (`CornerType::Setback`, S20 KH-19's corner
//! patches through `robust::fillet::setback`), one test per Done-when item plus the record, the
//! dialog and the setback distances:
//! - Done-when 1 (`dw1_*`): S20's `corner3` corpus subset driven through `solid.fillet` with
//!   setback corners reaches KH-19's success rate (≥ 95 %; KH-19 hardened 22 / 23).
//! - Done-when 2 (`dw2_*`): TNP-27 (three fillets at a box corner of base B1, a probe on the
//!   corner patch, box height 40 → 50) with setback on: the probe still resolves `Exact` to the
//!   same patch face, moved with the corner.
//!
//! Geometry needs the `occt` feature; the record, migration and dialog tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::naming::TopoName;
use amg_doc::{
    Dim, Document, EntityRef, Expr, ExprSrc, Feature, FeatureBox, FeatureId, TopoKind, TopoRef,
};
use amg_features::dialog::{self, DialogInit, FieldKey, FieldKind, FieldValue};
use amg_features::solid::fillet::fillet_migrate;
use amg_features::solid::{CornerSetback, CornerType, Fillet, FilletRadius};
use solid_common::*;

fn expr(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// A syntactically valid reference (it resolves nowhere).
fn a_ref(kind: TopoKind, key: u32) -> TopoRef {
    TopoRef {
        body: body0(FeatureId(3)),
        kind,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key,
    }
}

// ---- record and migration (everywhere) -------------------------------------------------------

#[test]
fn old_records_load_with_rolling_ball_and_setback_records_round_trip() {
    // v1 records: no corner, "RollingBall", and the v1 unit "Setback" (which failed `NotYet`).
    let set = r#"[{"edges":[],"radius":{"Constant":{"Inline":"1 mm"}}}]"#;
    for (corner, want) in [
        ("", CornerType::RollingBall),
        (r#","corner":"RollingBall""#, CornerType::RollingBall),
        (r#","corner":"Setback""#, CornerType::setback()),
    ] {
        let json: serde_json::Value =
            serde_json::from_str(&format!(r#"{{"sets":{set}{corner}}}"#)).unwrap();
        let fb = FeatureBox::from_parts("solid.fillet", 1, json).unwrap();
        let f = fb
            .downcast_ref::<Fillet>()
            .expect("a v1 record loads as a fillet");
        assert_eq!(f.corner, want, "{corner}");
        assert!(f.tangent_chain);
    }
    assert!(fillet_migrate(2, serde_json::json!({})).is_err());
    assert!(fillet_migrate(1, serde_json::json!([])).is_err());

    // v2: setback with a common distance and a per-corner one.
    let mut f = Fillet::constant(vec![a_ref(TopoKind::Edge, 1)], "2 mm");
    f.corner = CornerType::Setback {
        distance: Some(expr("4 mm")),
        corners: vec![CornerSetback {
            vertex: a_ref(TopoKind::Vertex, 2),
            distance: expr("5 mm"),
        }],
    };
    let fb = FeatureBox::new(f.clone());
    assert_eq!(fb.version(), 2);
    let text = serde_json::to_string(&fb).unwrap();
    let back: FeatureBox = serde_json::from_str(&text).unwrap();
    assert_eq!(back.downcast_ref::<Fillet>().unwrap(), &f);
    assert_eq!(f.exprs().len(), 3);
    let mut g = f.clone();
    let dims: Vec<Dim> = g.exprs_mut().into_iter().map(|(_, d)| d).collect();
    assert_eq!(dims, vec![Dim::LENGTH; 3]);
    assert_eq!(
        f.inputs().len(),
        3,
        "one body + the edge + the corner vertex"
    );
    f.validate().unwrap();
    // Automatic setbacks serialize without distances; rolling ball as before.
    let auto = serde_json::to_value(CornerType::setback()).unwrap();
    assert_eq!(auto, serde_json::json!({ "Setback": {} }));
    let rb = serde_json::to_value(CornerType::RollingBall).unwrap();
    assert_eq!(rb, serde_json::json!("RollingBall"));
    // A per-corner pick that is not a vertex is a field error.
    let mut bad = f;
    if let CornerType::Setback { corners, .. } = &mut bad.corner {
        corners[0].vertex.kind = TopoKind::Edge;
    }
    assert!(matches!(
        bad.validate(),
        Err(amg_doc::FeatureError::InvalidValue {
            field: "corners",
            ..
        })
    ));
}

// ---- dialog (everywhere) ---------------------------------------------------------------------

#[test]
fn fillet_dialog_has_the_corner_type_and_setback_fields() {
    let doc = Document::new("sol21-dialog");
    let reg = dialog::registration("solid.fillet").unwrap();
    let schema = (reg.schema)();
    let corner = schema.field(FieldKey("corner_type")).unwrap();
    assert_eq!(corner.label, "Corner type");
    match &corner.kind {
        FieldKind::Choice { options, .. } => {
            let ids: Vec<&str> = options.iter().map(|o| o.id).collect();
            assert_eq!(ids, ["rolling_ball", "setback"]);
            let labels: Vec<&str> = options.iter().map(|o| o.label.as_str()).collect();
            assert_eq!(labels, ["Rolling ball", "Setback"]);
        }
        other => panic!("{other:?}"),
    }
    let mode = schema.field(FieldKey("setback_mode")).unwrap();
    let dist = schema.field(FieldKey("setback")).unwrap();
    assert!(matches!(
        dist.kind,
        FieldKind::Expr {
            dim: Dim::LENGTH,
            ..
        }
    ));

    let edge = EntityRef::Topo(a_ref(TopoKind::Edge, 1));
    let init = DialogInit {
        preselection: std::slice::from_ref(&edge),
        design: doc.design(),
        evaluated: doc.evaluated(),
    };
    let v = (reg.defaults)(&init);
    // Rolling ball is the default; the setback fields are hidden until Setback is chosen.
    assert_eq!(
        v.get("corner_type"),
        Some(&FieldValue::Choice("rolling_ball"))
    );
    let visible = |f: &dialog::FieldSpec, v: &dialog::FieldValues| {
        f.visible_if.as_ref().is_none_or(|c| c.holds(v))
    };
    assert!(!visible(mode, &v) && !visible(dist, &v));
    let f = (reg.build)(&v, None).unwrap();
    assert_eq!(
        f.downcast_ref::<Fillet>().unwrap().corner,
        CornerType::RollingBall
    );

    // Setback, automatic: the distance stays hidden.
    let auto = v.clone().with("corner_type", FieldValue::Choice("setback"));
    assert!(visible(mode, &auto) && !visible(dist, &auto));
    let g = (reg.build)(&auto, Some(f.get())).unwrap();
    assert_eq!(
        g.downcast_ref::<Fillet>().unwrap().corner,
        CornerType::setback()
    );
    assert_eq!((reg.read)(g.get(), doc.design()).unwrap(), auto);

    // Setback with a distance.
    let dist_v = auto
        .clone()
        .with("setback_mode", FieldValue::Choice("distance"))
        .with("setback", FieldValue::expr("4 mm"));
    assert!(visible(dist, &dist_v));
    let h = (reg.build)(&dist_v, Some(g.get())).unwrap();
    assert_eq!(
        h.downcast_ref::<Fillet>().unwrap().corner,
        CornerType::setback_of("4 mm")
    );
    assert_eq!((reg.read)(h.get(), doc.design()).unwrap(), dist_v);

    // Editing keeps per-corner setbacks from scripts; back to rolling ball drops them.
    let mut scripted = h.downcast_ref::<Fillet>().unwrap().clone();
    if let CornerType::Setback { corners, .. } = &mut scripted.corner {
        corners.push(CornerSetback {
            vertex: a_ref(TopoKind::Vertex, 9),
            distance: expr("6 mm"),
        });
    }
    let kept = (reg.build)(&dist_v, Some(&scripted)).unwrap();
    assert_eq!(kept.downcast_ref::<Fillet>().unwrap(), &scripted);
    let rolled = (reg.build)(&v, Some(&scripted)).unwrap();
    assert_eq!(
        rolled.downcast_ref::<Fillet>().unwrap().corner,
        CornerType::RollingBall
    );
    // An empty distance is a field error on `setback`.
    let empty = dist_v.with("setback", FieldValue::expr(""));
    assert_eq!(
        (reg.build)(&empty, None).unwrap_err().0[0].0,
        FieldKey("setback")
    );
    // The radius stays what it was.
    assert_eq!(
        h.downcast_ref::<Fillet>().unwrap().sets[0].radius,
        FilletRadius::Constant(expr("1 mm"))
    );
}

// ---- geometry (OCCT) -------------------------------------------------------------------------

#[cfg(feature = "occt")]
mod occt {
    use std::collections::BTreeMap;
    use std::time::{Duration, Instant};

    use amg_brep::robust::corner::{self, Setbacks};
    use amg_brep::robust::corpus::case::{Case, CaseInput, CorpusSource};
    use amg_brep::robust::corpus::harness::select;
    use amg_brep::robust::fillet::{self as rfillet, setback_corners};
    use amg_brep::robust::{RetryPolicy, RobustCtx, StrategyId, Validation, validate};
    use amg_brep::{BrepKernel, CheckOpts, EdgeId, FilletOpts, FilletSpec, Shape};
    use amg_core::Point3;
    use amg_doc::naming::{GeomClass, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::testing::brep::{TestBrepBox, TestProbe};
    use amg_doc::{
        BodyId, ComputeMode, Evaluated, GeomFingerprint, Health, MatchQuality, SetPolicy,
    };
    use amg_features::solid::BodyOp;
    use amg_features::solid::fillet::harness::{FilletCase, run_fillet, run_fillet_with};
    use amg_jobs::JobCtx;

    use super::*;

    // ---- helpers ------------------------------------------------------------------------------

    fn pick(ev: &Evaluated, body: BodyId, kind: TopoKind, near: [f64; 3], key: u32) -> TopoRef {
        let geom = KernelGeom::new(ev, default_kernel());
        let near = Point3::from_array(near);
        let mut found: Vec<(f64, u32)> = amg_doc::naming::GeomSource::all(&geom, body, kind)
            .into_iter()
            .map(|(i, fp)| ((fp.centroid - near).length(), i))
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(
            found.len() > 1 && found[1].0 - found[0].0 > 1e-6,
            "tied pick near {near:?}"
        );
        let mut r = topo_ref_at(ev, default_kernel(), body, kind, found[0].1).unwrap();
        r.key = key;
        r
    }

    /// The fingerprints of every face of `body`.
    fn face_prints(ev: &Evaluated, body: BodyId) -> Vec<(u32, GeomFingerprint)> {
        let geom = KernelGeom::new(ev, default_kernel());
        amg_doc::naming::GeomSource::all(&geom, body, TopoKind::Face)
    }

    fn edges(doc: &Document, body: BodyId, near: &[[f64; 3]]) -> Vec<TopoRef> {
        near.iter()
            .zip(1..)
            .map(|(p, key)| pick(doc.evaluated(), body, TopoKind::Edge, *p, key))
            .collect()
    }

    fn cube(doc: &mut Document) -> BodyId {
        let (_, e) = extrude_rects(
            doc,
            &[[0.0, 0.0, 20.0, 20.0]],
            20.0,
            BodyOp::NewBody,
            vec![],
        );
        body0(e)
    }

    /// The three edges of the 20 mm cube at (20, 0, 20).
    const CUBE_CORNER: [[f64; 3]; 3] = [[10.0, 0.0, 20.0], [20.0, 10.0, 20.0], [20.0, 0.0, 10.0]];

    fn fillet_with(edges: Vec<TopoRef>, r: &str, corner: CornerType) -> Fillet {
        let mut f = Fillet::constant(edges, r);
        f.corner = corner;
        f
    }

    /// Computed (warnings allowed).
    #[track_caller]
    fn ok(doc: &Document, f: FeatureId) {
        assert!(
            matches!(health(doc, f), Health::Ok | Health::Warning(_)),
            "feature {f:?}: {:?}",
            health(doc, f)
        );
    }

    /// The node's error diagnostic.
    #[track_caller]
    fn error(doc: &Document, f: FeatureId) -> amg_doc::Diagnostic {
        match health(doc, f) {
            Health::Error(d) => d,
            other => panic!("feature {f:?}: {other:?}"),
        }
    }

    fn valid(s: &Shape) -> bool {
        kernel().check(s, &CheckOpts::default()).valid
    }

    fn warnings(doc: &Document, f: FeatureId) -> Vec<String> {
        match health(doc, f) {
            Health::Warning(w) => w.into_iter().map(|d| d.message).collect(),
            _ => Vec::new(),
        }
    }

    fn sphere_faces(ev: &Evaluated, body: BodyId) -> usize {
        face_prints(ev, body)
            .iter()
            .filter(|(_, fp)| fp.class == GeomClass::Sphere)
            .count()
    }

    // ---- setback corners on a cube corner ------------------------------------------------------

    #[test]
    fn a_cube_corner_gets_a_setback_patch_instead_of_a_sphere() {
        let mut doc = Document::new("sol21-cube");
        let b = cube(&mut doc);
        let e = edges(&doc, b, &CUBE_CORNER);
        let rb = add(
            &mut doc,
            FeatureBox::new(fillet_with(e.clone(), "2 mm", CornerType::RollingBall)),
        );
        ok(&doc, rb);
        let rolling = brep(&doc, b);
        let rb_faces = faces(&rolling);
        assert_eq!(
            sphere_faces(doc.evaluated(), b),
            1,
            "rolling ball: one sphere"
        );
        // Same edges with setback corners (automatic setback): the sphere is gone, the 6-sided
        // hole is filled by 6 B-spline quads; valid, one solid, close to the rolling ball.
        edit(
            &mut doc,
            rb,
            FeatureBox::new(fillet_with(e.clone(), "2 mm", CornerType::setback())),
        );
        ok(&doc, rb);
        assert!(warnings(&doc, rb).is_empty(), "{:?}", warnings(&doc, rb));
        let sb = brep(&doc, b);
        assert!(valid(&sb));
        assert_eq!(sb.solids().len(), 1);
        assert_eq!(sphere_faces(doc.evaluated(), b), 0);
        assert_eq!(faces(&sb), rb_faces + 5, "one sphere → six patch quads");
        // The automatic setback of an equal-radius box corner is 1.25 r on every edge.
        let input = {
            let mut d = Document::new("in");
            let bb = cube(&mut d);
            brep(&d, bb)
        };
        let specs: Vec<(EdgeId, FilletSpec)> = {
            let mut d = Document::new("in2");
            let bb = cube(&mut d);
            edges(&d, bb, &CUBE_CORNER)
                .iter()
                .map(|r| {
                    (
                        EdgeId(d.evaluated().resolve(r).unwrap().index),
                        FilletSpec::Constant(2.0),
                    )
                })
                .collect()
        };
        let limits = setback_corners(kernel(), &input, &specs).expect("in scope");
        assert_eq!(limits.len(), 1);
        for a in limits[0].auto {
            assert!((a - 2.5).abs() < 1e-9, "{a}");
        }
        assert!((limits[0].min() - 2.5).abs() < 1e-9);
        assert!(
            (limits[0].max - (20.0 - 0.2)).abs() < 1e-6,
            "{}",
            limits[0].max
        );
        // The corner region differs from the rolling ball only inside the setback cube.
        let (vr, vs) = (volume(&rolling), volume(&sb));
        println!(
            "SOL-21 cube corner r 2: rolling ball {vr:.6}, setback {vs:.6} mm³ (Δ {:.4})",
            vs - vr
        );
        assert!((vs - vr).abs() < 2.5f64.powi(3), "{vr} {vs}");
        assert!(vs < 8000.0);
    }

    #[test]
    fn setback_distances_grow_the_patch_and_misfits_are_field_errors() {
        let mut doc = Document::new("sol21-dist");
        let b = cube(&mut doc);
        let e = edges(&doc, b, &CUBE_CORNER);
        let f = add(
            &mut doc,
            FeatureBox::new(fillet_with(e.clone(), "2 mm", CornerType::setback())),
        );
        ok(&doc, f);
        let mut vols = vec![volume(&brep(&doc, b))];
        // Larger setbacks: valid, and the convex corner loses more material each time (the
        // patch spans a larger region, it sags further below the sharp corner).
        for d in ["4 mm", "6 mm", "9 mm", "12 mm"] {
            edit(
                &mut doc,
                f,
                FeatureBox::new(fillet_with(e.clone(), "2 mm", CornerType::setback_of(d))),
            );
            ok(&doc, f);
            let s = brep(&doc, b);
            assert!(valid(&s), "{d}");
            assert!(warnings(&doc, f).is_empty(), "{d}: {:?}", warnings(&doc, f));
            vols.push(volume(&s));
        }
        println!("SOL-21 setback auto / 4 / 6 / 9 / 12 mm volumes: {vols:?}");
        assert!(vols.windows(2).all(|w| w[1] < w[0]), "{vols:?}");

        // Below the smallest that fits: a field error naming it, the corner's edges highlighted.
        edit(
            &mut doc,
            f,
            FeatureBox::new(fillet_with(
                e.clone(),
                "2 mm",
                CornerType::setback_of("1 mm"),
            )),
        );
        let d = error(&doc, f);
        assert!(
            d.message.contains("setback")
                && d.message.contains("smallest that fits")
                && d.message.contains("2.500 mm"),
            "{}",
            d.message
        );
        println!("SOL-21 too small: {}", d.message);
        assert_eq!(d.entities.len(), 3, "{:?}", d.entities);
        // Above the largest (the edge is 20 mm long): a field error naming the largest.
        edit(
            &mut doc,
            f,
            FeatureBox::new(fillet_with(
                e.clone(),
                "2 mm",
                CornerType::setback_of("25 mm"),
            )),
        );
        let d = error(&doc, f);
        assert!(d.message.contains("largest that fits"), "{}", d.message);
        println!("SOL-21 too large: {}", d.message);
    }

    #[test]
    fn per_corner_setbacks_override_the_common_one() {
        let mut doc = Document::new("sol21-corner");
        let b = cube(&mut doc);
        // The four top edges and the four vertical edges: four corners at the top.
        let all: Vec<[f64; 3]> = vec![
            [10.0, 0.0, 20.0],
            [20.0, 10.0, 20.0],
            [10.0, 20.0, 20.0],
            [0.0, 10.0, 20.0],
            [0.0, 0.0, 10.0],
            [20.0, 0.0, 10.0],
            [20.0, 20.0, 10.0],
            [0.0, 20.0, 10.0],
        ];
        let e = edges(&doc, b, &all);
        let v = pick(doc.evaluated(), b, TopoKind::Vertex, [20.0, 0.0, 20.0], 1);
        let bottom = pick(doc.evaluated(), b, TopoKind::Vertex, [20.0, 0.0, 0.0], 2);
        let f = add(
            &mut doc,
            FeatureBox::new(fillet_with(
                e.clone(),
                "1 mm",
                CornerType::setback_of("2 mm"),
            )),
        );
        ok(&doc, f);
        let common = volume(&brep(&doc, b));
        edit(
            &mut doc,
            f,
            FeatureBox::new(fillet_with(
                e.clone(),
                "1 mm",
                CornerType::Setback {
                    distance: Some(expr("2 mm")),
                    corners: vec![CornerSetback {
                        vertex: v.clone(),
                        distance: expr("5 mm"),
                    }],
                },
            )),
        );
        ok(&doc, f);
        let s = brep(&doc, b);
        assert!(valid(&s));
        let one_larger = volume(&s);
        println!("SOL-21 four top corners 2 mm: {common:.6}; one corner 5 mm: {one_larger:.6}");
        assert!(one_larger < common - 1e-6);
        // A picked vertex where no three filleted edges meet is ignored with a warning.
        edit(
            &mut doc,
            f,
            FeatureBox::new(fillet_with(
                e,
                "1 mm",
                CornerType::Setback {
                    distance: None,
                    corners: vec![CornerSetback {
                        vertex: bottom,
                        distance: expr("5 mm"),
                    }],
                },
            )),
        );
        ok(&doc, f);
        let w = warnings(&doc, f);
        assert!(
            w.iter().any(|m| m.contains("setback corner is ignored")),
            "{w:?}"
        );
    }

    #[test]
    fn corners_out_of_the_patch_scope_keep_rolling_balls_with_a_warning() {
        // A fully filleted cube with r 4.9: the automatic setback (1.25 r) does not fit on the
        // 10 mm edges, so the corners stay rolling-ball blends and the feature warns.
        let mut doc = Document::new("sol21-out");
        let (_, ex) = extrude_rects(
            &mut doc,
            &[[0.0, 0.0, 10.0, 10.0]],
            10.0,
            BodyOp::NewBody,
            vec![],
        );
        let b = body0(ex);
        let all: Vec<TopoRef> = {
            let s = brep(&doc, b);
            s.edges()
                .zip(1..)
                .map(|(e, key)| {
                    let mut r =
                        topo_ref_at(&**doc.evaluated(), default_kernel(), b, TopoKind::Edge, e.0)
                            .unwrap();
                    r.key = key;
                    r
                })
                .collect()
        };
        let f = add(
            &mut doc,
            FeatureBox::new(fillet_with(all, "4.9 mm", CornerType::setback())),
        );
        ok(&doc, f);
        assert!(valid(&brep(&doc, b)));
        assert_eq!(sphere_faces(doc.evaluated(), b), 8);
        let w = warnings(&doc, f);
        assert!(
            w.iter()
                .any(|m| m.contains("8 corner(s) are rolling-ball blends")),
            "{w:?}"
        );
    }

    #[test]
    fn setback_previews_run_as_jobs_under_the_preview_deadline() {
        // The 12 edges of a cube (8 setback corners), preview mode: the interactive policy.
        let mut d = Document::new("sol21-preview");
        let (_, ex) = extrude_rects(
            &mut d,
            &[[0.0, 0.0, 20.0, 20.0]],
            20.0,
            BodyOp::NewBody,
            vec![],
        );
        let s = brep(&d, body0(ex));
        let specs: Vec<(EdgeId, FilletSpec)> =
            s.edges().map(|e| (e, FilletSpec::Constant(1.0))).collect();
        let mut times = BTreeMap::new();
        for (mode, label) in [
            (ComputeMode::Preview, "preview"),
            (ComputeMode::Full, "full"),
        ] {
            let start = Instant::now();
            let run = run_fillet_with(
                kernel(),
                &FilletCase {
                    shape: &s,
                    edges: &specs,
                    tangent_chain: false,
                    mode,
                },
                &CornerType::setback(),
            )
            .unwrap_or_else(|e| panic!("{label}: {e}"));
            let t = start.elapsed();
            times.insert(label, t);
            assert!(run.warnings.is_empty(), "{label}: {:?}", run.warnings);
            assert_eq!(faces(&run.shape), 6 + 12 + 8 * 6, "{label}");
        }
        println!("SOL-21 cube, 12 edges r 1, 8 setback corners: {times:?}");
        assert!(
            times["preview"]
                < amg_features::solid::fillet::preview_deadline() + Duration::from_millis(750)
        );
    }

    #[test]
    fn a_cancelled_setback_compute_stops() {
        let mut d = Document::new("sol21-cancel");
        let (_, ex) = extrude_rects(
            &mut d,
            &[[0.0, 0.0, 20.0, 20.0]],
            20.0,
            BodyOp::NewBody,
            vec![],
        );
        let s = brep(&d, body0(ex));
        let specs: Vec<(EdgeId, FilletSpec)> =
            s.edges().map(|e| (e, FilletSpec::Constant(1.0))).collect();
        let job = JobCtx::detached();
        job.cancel_token().cancel();
        let r = rfillet::setback(
            kernel(),
            &s,
            &specs,
            &FilletOpts::default(),
            &RetryPolicy::recompute(),
            &RobustCtx::new(&job),
            &Setbacks::default(),
        );
        let err = r.expect_err("cancelled");
        assert_eq!(err.class, amg_brep::capture::FailureClass::Cancelled);
    }

    // ---- Done-when 1: the corner3 corpus subset -------------------------------------------------

    fn is_lfs_pointer(path: &std::path::Path) -> bool {
        std::fs::read(path)
            .is_ok_and(|b| b.starts_with(b"version https://git-lfs.github.com/spec/v1"))
    }

    /// S20's `corner3` fillet cases, without un-fetched LFS inputs (which fail instead with
    /// `AMG_REQUIRE_TESTDATA=1`), as `solid_fillet_sol20.rs` loads the corpus.
    fn corner3() -> Vec<Case> {
        let require = std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1");
        let all = CorpusSource::fillet().load().expect("corpus");
        let cases: Vec<Case> = all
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
            .collect();
        select(cases, &["corner3".to_owned()], None)
    }

    fn case_input(
        c: &Case,
    ) -> (
        Shape,
        Vec<(EdgeId, FilletSpec)>,
        amg_brep::robust::corpus::case::Expect,
    ) {
        let p = c.prepare(kernel()).expect("prepare");
        let amg_brep::capture::KernelOp::Fillet { shape, edges, .. } = &p.op else {
            panic!("{}: not a fillet", c.id);
        };
        let s = p.inputs[shape.0 as usize].clone();
        (
            s,
            edges.iter().map(|(r, spec)| (r.id, spec.clone())).collect(),
            p.expect,
        )
    }

    /// One corner3 case with setback corners.
    #[derive(Debug, Default)]
    struct Row {
        id: String,
        passed: bool,
        /// Corners patched (setback) / rolling-ball corners kept.
        patched: usize,
        rolling: bool,
        millis: u128,
        g0: f64,
        g1_faces: f64,
        g1_quads: f64,
        problem: String,
    }

    /// Done-when 1: every `corner3` case through `solid.fillet` with automatic setback corners
    /// (tangent chains off, the case's edges only, as SOL-20's corpus run), judged like S20's
    /// harness judges a fillet, with the case's volume oracle widened by the setback cube
    /// `sb³` of every patched corner (outside it the setback result is the rolling-ball one):
    /// a valid closed solid (BRepCheck, one solid, tolerance ≤ 1e-3 mm), the volume, the face
    /// count (+5 per patched corner: six quads for one sphere), and on patched corners the
    /// kernel's own G0/G1 at 50 samples per patch edge.
    #[test]
    fn dw1_the_corner3_subset_with_setback_reaches_kh19s_rate() {
        let cases = corner3();
        assert!(cases.len() >= 20, "{} corner3 cases", cases.len());
        let k = kernel();
        let mut rows = Vec::new();
        for c in &cases {
            let (s, specs, expect) = case_input(c);
            let mut row = Row {
                id: c.id.clone(),
                ..Row::default()
            };
            let limits = setback_corners(k, &s, &specs).unwrap_or_default();
            let start = Instant::now();
            let run = run_fillet_with(
                k,
                &FilletCase {
                    shape: &s,
                    edges: &specs,
                    tangent_chain: false,
                    mode: ComputeMode::Full,
                },
                &CornerType::setback(),
            );
            row.millis = start.elapsed().as_millis();
            let expects_ok =
                expect.outcome == amg_brep::robust::corpus::case::ExpectOutcome::Success;
            let run = match run {
                Ok(r) => r,
                Err(e) => {
                    row.passed = !expects_ok;
                    row.problem = format!("error: {e}");
                    rows.push(row);
                    continue;
                }
            };
            row.rolling = run
                .warnings
                .iter()
                .any(|w| w.message.contains("rolling-ball blends"));
            row.patched = if row.rolling { 0 } else { limits.len() };
            let mut problems = Vec::new();
            let gate = Validation {
                brepcheck: true,
                require_solid: true,
                max_tolerance: 1e-3,
                volume_bounds: None,
                self_interference: false,
                disjoint_solids: false,
            };
            if let Err(r) = validate(k, &run.shape, &gate) {
                problems.push(format!("{r}"));
            }
            if run.shape.solids().len() != 1 {
                problems.push(format!("{} solids", run.shape.solids().len()));
            }
            let widen: f64 = if row.patched > 0 {
                limits.iter().map(|l| l.min().powi(3)).sum()
            } else {
                0.0
            };
            let v = volume(&run.shape);
            if let Some((lo, hi)) = expect.volume_range()
                && !(lo - widen..=hi + widen).contains(&v)
            {
                problems.push(format!(
                    "volume {v} outside [{}, {}]",
                    lo - widen,
                    hi + widen
                ));
            }
            if let Some(want) = expect.faces {
                let want = want as usize + 5 * row.patched;
                if faces(&run.shape) as usize != want {
                    problems.push(format!("{} faces, expected {want}", faces(&run.shape)));
                }
            }
            if row.patched > 0 {
                // The kernel op itself (same setbacks) for the patch faces and their continuity.
                let job = JobCtx::detached();
                let out = rfillet::setback(
                    k,
                    &s,
                    &specs,
                    &FilletOpts::default(),
                    &RetryPolicy::recompute(),
                    &RobustCtx::new(&job),
                    &Setbacks::default(),
                )
                .expect("the kernel op succeeds like the feature");
                assert_eq!(
                    out.report.accepted,
                    Some(StrategyId::CornerPatch),
                    "{}",
                    c.id
                );
                for (_, patch) in corner::patch_faces(&out.result.history) {
                    let pc =
                        corner::continuity(k, &out.result.shape, &patch, corner::CHECK_SAMPLES)
                            .unwrap();
                    row.g0 = row.g0.max(pc.g0).max(pc.inner_g0);
                    row.g1_faces = row.g1_faces.max(pc.g1_deg);
                    row.g1_quads = row.g1_quads.max(pc.inner_g1_deg);
                }
                if row.g0 > corner::MAX_G0 || row.g1_faces.max(row.g1_quads) > corner::MAX_G1_DEG {
                    problems.push(format!(
                        "continuity G0 {} G1 {} / {}",
                        row.g0, row.g1_faces, row.g1_quads
                    ));
                }
            }
            row.passed = expects_ok && problems.is_empty();
            row.problem = problems.join("; ");
            rows.push(row);
        }
        let passed = rows.iter().filter(|r| r.passed).count();
        let patched_cases = rows.iter().filter(|r| r.patched > 0).count();
        let corners: usize = rows.iter().map(|r| r.patched).sum();
        println!(
            "| case | passed | setback corners | rolling ball | ms | G0 mm | G1° faces / quads | problem |"
        );
        println!("|---|---|---|---|---|---|---|---|");
        for r in &rows {
            println!(
                "| `{}` | {} | {} | {} | {} | {:.1e} | {:.4} / {:.3} | {} |",
                r.id,
                r.passed,
                r.patched,
                r.rolling,
                r.millis,
                r.g0,
                r.g1_faces,
                r.g1_quads,
                r.problem
            );
        }
        let mut ms: Vec<u128> = rows
            .iter()
            .filter(|r| r.patched > 0)
            .map(|r| r.millis)
            .collect();
        ms.sort_unstable();
        println!(
            "SOL-21 Done-when 1: corner3 with setback corners {passed}/{} passing ({:.1} %), \
             {patched_cases} cases / {corners} corners patched; patched-case ms {ms:?}; \
             KH-19 hardened 22/23",
            rows.len(),
            100.0 * passed as f64 / rows.len() as f64
        );
        assert!(
            passed as f64 >= 0.95 * rows.len() as f64,
            "{passed}/{} below 95 %",
            rows.len()
        );
        if rows.len() == 23 {
            assert!(passed >= 22, "KH-19's rate is 22/23");
        }
    }

    // ---- Done-when 2: TNP-27 with setback on ---------------------------------------------------

    fn probe(doc: &mut Document, body: BodyId, r: TopoRef) -> FeatureId {
        add(
            doc,
            FeatureBox::new(TestProbe {
                body,
                refs: vec![r],
                policy: SetPolicy::AllOrError,
            }),
        )
    }

    fn resolution(doc: &Document, f: FeatureId) -> (MatchQuality, GeomFingerprint) {
        let node = doc.evaluated().node(f).unwrap();
        let rec = &node.resolutions[0];
        let q = rec.result.as_ref().expect("resolved")[0].quality;
        let Some(EntityRef::Topo(t)) = rec.current.first() else {
            panic!("{rec:?}");
        };
        (q, t.fingerprint.clone().unwrap())
    }

    /// TNP-27's script (base B1: `test.brep_box` 100 × 60 × 40; three 5 mm fillets at the
    /// corner (100, 0, 40); a probe on the corner patch; box height 40 → 50) with setback corners.
    /// Every patch quad is probed: each still resolves `Exact` after the edit, to the same quad
    /// (B-spline, the same area) moved up by 10 mm with the corner.
    #[test]
    fn dw2_tnp27_the_setback_corner_patch_survives_a_height_edit() {
        let mut doc = Document::new("tnp27-setback");
        let bx = add(
            &mut doc,
            FeatureBox::new(TestBrepBox {
                size: [100.0, 60.0, 40.0],
            }),
        );
        let b = body0(bx);
        let e = edges(
            &doc,
            b,
            &[[50.0, 0.0, 40.0], [100.0, 30.0, 40.0], [100.0, 0.0, 20.0]],
        );
        let fil = add(
            &mut doc,
            FeatureBox::new(fillet_with(e, "5 mm", CornerType::setback())),
        );
        ok(&doc, fil);
        assert!(warnings(&doc, fil).is_empty(), "{:?}", warnings(&doc, fil));
        // The patch quads: faces near the corner that are not planes, cylinders or spheres.
        let corner = Point3::new(100.0, 0.0, 40.0);
        let quads: Vec<GeomFingerprint> = face_prints(doc.evaluated(), b)
            .into_iter()
            .map(|(_, fp)| fp)
            .filter(|fp| {
                !matches!(
                    fp.class,
                    GeomClass::Plane | GeomClass::Cylinder | GeomClass::Sphere
                ) && (fp.centroid - corner).length() < 10.0
            })
            .collect();
        assert_eq!(quads.len(), 6, "{quads:?}");
        let mut probes = Vec::new();
        for q in &quads {
            let r = pick(
                doc.evaluated(),
                b,
                TopoKind::Face,
                q.centroid.to_array(),
                probes.len() as u32 + 1,
            );
            let p = probe(&mut doc, b, r);
            ok(&doc, p);
            probes.push((p, q.clone()));
        }
        edit(
            &mut doc,
            bx,
            FeatureBox::new(TestBrepBox {
                size: [100.0, 60.0, 50.0],
            }),
        );
        ok(&doc, fil);
        let mut worst: (f64, f64) = (0.0, 0.0);
        for (p, before) in &probes {
            ok(&doc, *p);
            let (q, fp) = resolution(&doc, *p);
            assert_eq!(q, MatchQuality::Exact, "{before:?}");
            assert_eq!(fp.class, before.class);
            let want = before.centroid + amg_core::Vec3::new(0.0, 0.0, 10.0);
            let dc = (fp.centroid - want).length();
            let dm = (fp.measure - before.measure).abs();
            worst = (worst.0.max(dc), worst.1.max(dm));
            assert!(dc < 1e-4, "{fp:?} vs {before:?}");
            assert!(dm < 1e-4, "{fp:?} vs {before:?}");
        }
        println!(
            "SOL-21 TNP-27 setback: 6 patch quads, each Exact after 40 → 50; worst centroid \
             {:.2e} mm, area {:.2e} mm²",
            worst.0, worst.1
        );
    }

    /// TNP-27 itself (rolling ball, the corpus `expect`: a sphere) is unchanged: SOL-05's test
    /// `dw4_tnp27_the_corner_patch_survives_a_height_edit` still runs as it was. Here: the
    /// default corner type of a new fillet is still rolling ball, so TNP-27's script builds the
    /// sphere its `expect` names.
    #[test]
    fn tnp27s_default_corner_is_still_the_rolling_ball_sphere() {
        let f = Fillet::constant(Vec::new(), "5 mm");
        assert_eq!(f.corner, CornerType::RollingBall);
        let mut doc = Document::new("tnp27-rb");
        let bx = add(
            &mut doc,
            FeatureBox::new(TestBrepBox {
                size: [100.0, 60.0, 40.0],
            }),
        );
        let b = body0(bx);
        let e = edges(
            &doc,
            b,
            &[[50.0, 0.0, 40.0], [100.0, 30.0, 40.0], [100.0, 0.0, 20.0]],
        );
        let fil = add(&mut doc, FeatureBox::new(Fillet::constant(e, "5 mm")));
        ok(&doc, fil);
        assert_eq!(sphere_faces(doc.evaluated(), b), 1);
        let s = brep(&doc, b);
        assert!(valid(&s));
        // The rolling-ball harness entry point gives the same sphere as before SOL-21.
        let input = {
            let mut d = Document::new("tnp27-in");
            let bb = body0(add(
                &mut d,
                FeatureBox::new(TestBrepBox {
                    size: [100.0, 60.0, 40.0],
                }),
            ));
            brep(&d, bb)
        };
        let specs: Vec<(EdgeId, FilletSpec)> =
            [[50.0, 0.0, 40.0], [100.0, 30.0, 40.0], [100.0, 0.0, 20.0]]
                .iter()
                .map(|p| {
                    let p = Point3::from_array(*p);
                    let e = input
                        .edges()
                        .min_by(|a, b| {
                            let m = |e: EdgeId| {
                                let ends = kernel().edge_ends(&input, e).unwrap();
                                (Point3::new(
                                    0.5 * (ends.p0.x + ends.p1.x),
                                    0.5 * (ends.p0.y + ends.p1.y),
                                    0.5 * (ends.p0.z + ends.p1.z),
                                ) - p)
                                    .length()
                            };
                            m(*a).total_cmp(&m(*b))
                        })
                        .unwrap();
                    (e, FilletSpec::Constant(5.0))
                })
                .collect();
        let run = run_fillet(
            kernel(),
            &FilletCase {
                shape: &input,
                edges: &specs,
                tangent_chain: true,
                mode: ComputeMode::Full,
            },
        )
        .unwrap();
        assert!((volume(&run.shape) - volume(&s)).abs() < 1e-6);
    }
}
