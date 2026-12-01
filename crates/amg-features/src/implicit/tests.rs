//! IMP-11 tests: implicit primitives in a real `Document` (undo/redo, parametric edits, cache,
//! serialization) and implicit bodies through `.amg` save/load.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "tests")]

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use amg_core::{Point3, Quat, Transform, Vec3};
use amg_doc::{
    BodyGeom, BodyId, Command, CreatedId, Dependency, DesignMode, Document, Expr, FeatureBox,
    FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx, SaveOptions, load, save,
};
use amg_implicit::{GraphBuilder, GraphHash, Node, Scalar, SdfGraph};
use amg_jobs::{JobSystem, JobSystemConfig};
use serde::{Deserialize, Serialize};

use super::*;

/// Test-only downstream implicit feature (stands in for IMP-08's offset): offsets the body by
/// `distance` mm through the shared input lookup and emission.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TestImplicitOffset {
    body: BodyId,
    distance: f64,
    output: OutputMode,
}

impl amg_doc::Feature for TestImplicitOffset {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.body)]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let input = input_graph(ctx, self.body)?;
        let mut b = GraphBuilder::new();
        let root = b.import(&input);
        let root = if self.distance == 0.0 {
            root
        } else {
            b.add(Node::Offset {
                child: root,
                distance: Scalar::Const(self.distance),
            })
            .map_err(ImplicitFeatureError::from)?
        };
        let g = b.finish(root).map_err(ImplicitFeatureError::from)?;
        let mut out = FeatureOutput::default();
        emit(ctx, self.body, self.output, Some(&input), g, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(TestImplicitOffset, "test.implicit_offset", version = 1);

fn offset(body: BodyId, distance: f64) -> FeatureBox {
    FeatureBox::new(TestImplicitOffset {
        body,
        distance,
        output: OutputMode::Replace,
    })
}

struct Fixture {
    doc: Document,
    jobs: JobSystem,
}

impl Fixture {
    fn new() -> Fixture {
        link();
        amg_doc::testing::link();
        Fixture {
            doc: Document::new("implicit"),
            jobs: JobSystem::new(JobSystemConfig::default()).unwrap(),
        }
    }

    fn add(&mut self, f: FeatureBox) -> FeatureId {
        let root = self.doc.design().root();
        let out = self
            .doc
            .apply(Command::AddFeature {
                at: None,
                feature: f,
                context: root,
                name: None,
            })
            .unwrap();
        match out.created[0] {
            CreatedId::Feature(id) => id,
            ref other => panic!("{other:?}"),
        }
    }

    fn edit(&mut self, id: FeatureId, f: FeatureBox) {
        self.doc
            .apply(Command::EditFeature { id, feature: f })
            .unwrap();
    }

    fn recompute(&mut self) {
        self.doc.recompute_blocking(&self.jobs).unwrap();
    }

    fn graph(&self, id: BodyId) -> Arc<SdfGraph> {
        graph_of(&self.doc.evaluated().body(id).unwrap().geom)
    }

    fn hash(&self, id: BodyId) -> GraphHash {
        self.graph(id).hash()
    }

    fn health(&self, id: FeatureId) -> Health {
        self.doc.evaluated().node(id).unwrap().health.clone()
    }

    fn computed(&self) -> Vec<FeatureId> {
        self.doc.last_run().unwrap().computed.clone()
    }

    fn cached(&self) -> Vec<FeatureId> {
        self.doc.last_run().unwrap().cached.clone()
    }

    /// The stored (parameterised) primitive feature of node `id`.
    fn primitive(&self, id: FeatureId) -> ImplicitPrimitiveFeature {
        self.doc
            .design()
            .timeline()
            .node(id)
            .unwrap()
            .1
            .feature
            .downcast_ref::<ImplicitPrimitiveFeature>()
            .unwrap()
            .clone()
    }
}

fn graph_of(g: &BodyGeom) -> Arc<SdfGraph> {
    match g {
        BodyGeom::Implicit(g) => Arc::clone(g),
        other => panic!("not implicit: {other:?}"),
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn prim(shape: PrimitiveParams) -> FeatureBox {
    FeatureBox::new(ImplicitPrimitiveFeature::new(shape))
}

fn placed(shape: PrimitiveParams, p: PlacementParams) -> FeatureBox {
    FeatureBox::new(ImplicitPrimitiveFeature::placed(shape, p))
}

/// Deterministic points in `[-lim, lim]³` (SplitMix64).
fn points(n: usize, lim: f64, seed: u64) -> Vec<Point3> {
    let mut s = seed;
    let mut next = move || {
        s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    (0..n)
        .map(|_| Point3::new(next() * lim, next() * lim, next() * lim))
        .collect()
}

// ---------------------------------------------------------------- geometry of the primitive

#[test]
fn placed_primitives_match_their_closed_forms() {
    let mut fx = Fixture::new();
    let sphere = fx.add(placed(
        PrimitiveParams::sphere("7.5 mm"),
        PlacementParams::at(["1 mm", "-2 mm", "3 mm"]),
    ));
    let cyl = fx.add(placed(
        PrimitiveParams::cylinder("4 mm", "10 mm"),
        PlacementParams::at(["5 mm", "0 mm", "0 mm"]).rotated(["90 deg", "0 deg", "30 deg"]),
    ));
    let bx = fx.add(placed(
        PrimitiveParams::cuboid(["10 mm", "6 mm", "4 mm"]),
        PlacementParams::at(["0 mm", "0 mm", "2 mm"]).rotated(["0 deg", "0 deg", "45 deg"]),
    ));
    fx.recompute();
    for id in [sphere, cyl, bx] {
        assert_eq!(fx.health(id), Health::Ok);
    }
    let gs = fx.graph(body(sphere));
    let gc = fx.graph(body(cyl));
    let gb = fx.graph(body(bx));
    // Inverse placements, written independently of the feature's quaternion composition.
    let cyl_xf = Transform::from_translation(Vec3::new(5.0, 0.0, 0.0))
        * Transform::from_rotation_z(30f64.to_radians())
        * Transform::from_rotation_x(90f64.to_radians());
    let cyl_inv = cyl_xf.inverse();
    let box_inv = (Transform::from_translation(Vec3::new(0.0, 0.0, 2.0))
        * Transform::from_quat(Quat::from_rotation_z(45f64.to_radians())))
    .inverse();
    let mut worst = 0.0f64;
    for p in points(10_000, 15.0, 7) {
        let ds = (p - Point3::new(1.0, -2.0, 3.0)).length() - 7.5;
        worst = worst.max((gs.eval(p) - ds).abs());
        let q = cyl_inv.transform_point3(p);
        let d = Vec3::new(q.truncate().length() - 4.0, q.z.abs() - 5.0, 0.0);
        let dc = d.x.max(d.y).min(0.0) + Vec3::new(d.x.max(0.0), d.y.max(0.0), 0.0).length();
        worst = worst.max((gc.eval(p) - dc).abs());
        let q = box_inv.transform_point3(p);
        let e = q.abs() - Vec3::new(5.0, 3.0, 2.0);
        let db = e.max(Vec3::ZERO).length() + e.max_element().min(0.0);
        worst = worst.max((gb.eval(p) - db).abs());
    }
    eprintln!("closed-form worst |error| over 3 × 10 000 points: {worst:e} mm");
    assert!(worst < 1e-12, "{worst}");
    // An identity placement adds no transform node.
    assert_eq!(gs.nodes().len(), 2);
    let plain = fx.add(prim(PrimitiveParams::torus("10 mm", "2 mm")));
    fx.recompute();
    assert_eq!(fx.graph(body(plain)).nodes().len(), 1);
}

#[test]
fn every_shape_computes_and_out_of_range_values_fail_naming_the_field() {
    let mut fx = Fixture::new();
    let ok = [
        PrimitiveParams::sphere("1 mm"),
        PrimitiveParams::Box {
            size: ["2 mm", "3 mm", "4 mm"].map(|s| Expr::Inline(s.into())),
            corner_radius: Expr::Inline("1 mm".into()),
        },
        PrimitiveParams::cylinder("1 mm", "2 mm"),
        PrimitiveParams::capsule(["0 mm", "0 mm", "0 mm"], ["0 mm", "0 mm", "5 mm"], "1 mm"),
        PrimitiveParams::cone("2 mm", "0 mm", "3 mm"),
        PrimitiveParams::torus("0 mm", "1 mm"),
    ];
    let ids: Vec<_> = ok.into_iter().map(|s| fx.add(prim(s))).collect();
    fx.recompute();
    for id in &ids {
        assert_eq!(fx.health(*id), Health::Ok, "{id:?}");
        assert!(
            fx.graph(body(*id)).eval(Point3::ZERO) <= 0.0,
            "origin inside or on"
        );
    }
    let bad = [
        (PrimitiveParams::sphere("0 mm"), "radius"),
        (PrimitiveParams::cuboid(["1 mm", "-1 mm", "1 mm"]), "size_y"),
        (
            PrimitiveParams::Box {
                size: ["2 mm", "2 mm", "2 mm"].map(|s| Expr::Inline(s.into())),
                corner_radius: Expr::Inline("1.5 mm".into()),
            },
            "corner_radius",
        ),
        (PrimitiveParams::cylinder("1 mm", "0 mm"), "height"),
        (PrimitiveParams::cone("0 mm", "0 mm", "1 mm"), "top_radius"),
        (PrimitiveParams::torus("2 mm", "-1 mm"), "minor"),
    ];
    for (shape, field) in bad {
        let id = fx.add(prim(shape));
        fx.recompute();
        match fx.health(id) {
            Health::Error(e) => assert!(e.message.contains(field), "{field}: {}", e.message),
            other => panic!("{field}: {other:?}"),
        }
    }
}

// ---------------------------------------------------------------- undo / redo, parametric, cache

#[test]
fn primitive_is_undoable_and_undo_redo_restore_the_exact_graph_hash() {
    let mut fx = Fixture::new();
    let s = fx.add(prim(PrimitiveParams::sphere("10 mm")));
    fx.recompute();
    let h0 = fx.hash(body(s));
    let f = fx.primitive(s);
    let mut g = f.clone();
    g.shape = PrimitiveParams::sphere("12 mm");
    fx.edit(s, FeatureBox::new(g));
    fx.recompute();
    let h1 = fx.hash(body(s));
    assert_ne!(h0, h1);
    assert!((fx.graph(body(s)).eval(Point3::ZERO) + 12.0).abs() < 1e-12);

    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.hash(body(s)), h0, "undo: exact graph hash");
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.hash(body(s)), h1, "redo: exact graph hash");
    // Undo of the add removes the body.
    assert!(fx.doc.undo());
    assert!(fx.doc.undo());
    fx.recompute();
    assert!(fx.doc.evaluated().body(body(s)).is_none());
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.hash(body(s)), h0);
}

#[test]
fn editing_a_value_recomputes_it_and_its_dependents_only_and_unchanged_inputs_hit_the_cache() {
    let mut fx = Fixture::new();
    let a = fx.add(prim(PrimitiveParams::sphere("10 mm")));
    let xa = fx.add(offset(body(a), 1.0));
    // An independent chain.
    let b = fx.add(prim(PrimitiveParams::torus("8 mm", "2 mm")));
    let xb = fx.add(offset(body(b), -0.5));
    fx.recompute();
    assert_eq!(fx.computed(), vec![a, xa, b, xb]);
    let hb = fx.hash(body(b));
    // The offset sees the sphere: -(10 + 1) at the centre.
    assert!((fx.graph(body(a)).eval(Point3::ZERO) + 11.0).abs() < 1e-12);

    // Parametric: the inline radius became a model parameter; editing it re-runs the
    // primitive and the offset after it, the other chain comes from the cache.
    let f = fx.primitive(a);
    let PrimitiveParams::Sphere {
        radius: Expr::Param(r),
    } = f.shape
    else {
        panic!("{:?}", f.shape);
    };
    fx.doc
        .apply(Command::SetParamExpr {
            id: r,
            expr: "20 mm".to_owned(),
        })
        .unwrap();
    fx.recompute();
    assert_eq!(fx.computed(), vec![a, xa]);
    assert_eq!(fx.cached(), vec![b, xb]);
    assert!((fx.graph(body(a)).eval(Point3::ZERO) + 21.0).abs() < 1e-12);
    assert_eq!(fx.hash(body(b)), hb);

    // An edit of the feature itself (placement) does the same.
    let mut g = fx.primitive(a);
    g.placement = PlacementParams::at(["5 mm", "0 mm", "0 mm"]);
    fx.edit(a, FeatureBox::new(g));
    fx.recompute();
    assert_eq!(fx.computed(), vec![a, xa]);
    assert_eq!(fx.cached(), vec![b, xb]);
    assert!((fx.graph(body(a)).eval(Point3::new(5.0, 0.0, 0.0)) + 21.0).abs() < 1e-12);

    // Back to the earlier definition (undo the placement edit and the parameter edit):
    // everything is served from the cache. (A fresh edit with inline values would create new
    // model parameters, a different definition.)
    assert!(fx.doc.undo());
    fx.recompute();
    assert!(
        fx.computed().is_empty(),
        "r = 20 at the origin: {:?}",
        fx.computed()
    );
    assert!((fx.graph(body(a)).eval(Point3::ZERO) + 21.0).abs() < 1e-12);
    assert!(fx.doc.undo());
    fx.recompute();
    assert!(fx.computed().is_empty(), "{:?}", fx.computed());
    assert_eq!(fx.cached(), vec![a, xa, b, xb]);
    assert!((fx.graph(body(a)).eval(Point3::ZERO) + 11.0).abs() < 1e-12);
    // A no-op recompute computes nothing either.
    fx.recompute();
    assert!(fx.computed().is_empty());
}

#[test]
fn an_unchanged_downstream_result_keeps_the_input_allocation() {
    let mut fx = Fixture::new();
    let a = fx.add(prim(PrimitiveParams::sphere("3 mm")));
    fx.recompute();
    let before = fx.graph(body(a));
    fx.add(offset(body(a), 0.0));
    fx.recompute();
    assert!(Arc::ptr_eq(&before, &fx.graph(body(a))));
}

#[test]
fn non_implicit_input_is_unsupported() {
    let mut fx = Fixture::new();
    let s = fx.add(FeatureBox::new(amg_doc::testing::TestBox {
        size: [1.0, 2.0, 3.0],
    }));
    let x = fx.add(offset(body(s), 1.0));
    fx.recompute();
    match fx.health(x) {
        Health::Error(e) => assert!(e.message.contains("no geometry"), "{}", e.message),
        other => panic!("{other:?}"),
    }
    let e: FeatureError = ImplicitFeatureError::UnsupportedInput.into();
    assert!(matches!(
        e,
        FeatureError::InvalidValue { field: "body", .. }
    ));
    let c: FeatureError =
        ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Cancelled(amg_core::Cancelled))
            .into();
    assert!(matches!(c, FeatureError::Cancelled));
}

// ---------------------------------------------------------------- serialization

#[test]
fn feature_json_round_trips_for_every_shape() {
    link();
    let shapes = [
        PrimitiveParams::sphere("10 mm"),
        PrimitiveParams::Box {
            size: ["10 mm", "d1 * 2", "4 mm"].map(|s| Expr::Inline(s.into())),
            corner_radius: Expr::Inline("0.5 mm".into()),
        },
        PrimitiveParams::cylinder("4 mm", "10 mm"),
        PrimitiveParams::capsule(["0 mm", "1 mm", "2 mm"], ["3 mm", "4 mm", "5 mm"], "1 mm"),
        PrimitiveParams::cone("3 mm", "1 mm", "6 mm"),
        PrimitiveParams::torus("10 mm", "2 mm"),
    ];
    for shape in shapes {
        let f = placed(
            shape,
            PlacementParams::at(["1 mm", "2 mm", "3 mm"]).rotated(["10 deg", "0 deg", "-5 deg"]),
        );
        assert_eq!(f.kind(), "implicit.primitive");
        let s = serde_json::to_string(&f).unwrap();
        let back: FeatureBox = serde_json::from_str(&s).unwrap();
        assert!(!back.is_unknown(), "{s}");
        assert_eq!(back, f);
        assert_eq!(serde_json::to_string(&back).unwrap(), s);
    }
    // `placement` defaults when absent.
    let v = serde_json::json!({ "shape": { "sphere": { "radius": { "Inline": "1 mm" } } } });
    let f: ImplicitPrimitiveFeature = serde_json::from_value(v).unwrap();
    assert_eq!(f.placement, PlacementParams::default());
}

struct TempFile(PathBuf);

impl TempFile {
    fn new() -> TempFile {
        static N: AtomicU32 = AtomicU32::new(0);
        TempFile(std::env::temp_dir().join(format!(
            "amg-features-imp11-{}-{}.amg",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        )))
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
        let _ = std::fs::remove_file(self.0.with_extension("amg.bak"));
    }
}

fn three_bodies(fx: &mut Fixture) -> [FeatureId; 3] {
    let a = fx.add(placed(
        PrimitiveParams::capsule(["0 mm", "0 mm", "0 mm"], ["10 mm", "0 mm", "0 mm"], "2 mm"),
        PlacementParams::at(["1 mm", "2 mm", "3 mm"]).rotated(["15 deg", "25 deg", "35 deg"]),
    ));
    let xa = fx.add(offset(body(a), 0.75));
    let b = fx.add(prim(PrimitiveParams::cone("3 mm", "1 mm", "6 mm")));
    fx.recompute();
    [a, xa, b]
}

#[test]
fn a_history_document_round_trips_through_amg_with_equal_graph_hashes() {
    let mut fx = Fixture::new();
    let [a, xa, b] = three_bodies(&mut fx);
    let (ha, hb) = (fx.hash(body(a)), fx.hash(body(b)));

    // With the persisted cache: nothing recomputes, the hashes are equal.
    let f = TempFile::new();
    let opts = SaveOptions {
        cache: Some(fx.doc.cache_export()),
        ..SaveOptions::default()
    };
    save(&f.0, &fx.doc.snapshot(), &opts).unwrap();
    let mut doc = load(&f.0).unwrap().into_document();
    doc.recompute_blocking(&fx.jobs).unwrap();
    assert_eq!(
        doc.last_run().unwrap().computed,
        Vec::<FeatureId>::new(),
        "everything served from the persisted cache"
    );
    let g = |doc: &Document, id| graph_of(&doc.evaluated().body(body(id)).unwrap().geom).hash();
    assert_eq!(g(&doc, a), ha);
    assert_eq!(g(&doc, b), hb);
    assert_eq!(doc.evaluated().node(xa).unwrap().health, Health::Ok);

    // Compact save: the features recompute to the same graphs.
    let c = TempFile::new();
    save(&c.0, &fx.doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut doc = load(&c.0).unwrap().into_document();
    doc.recompute_blocking(&fx.jobs).unwrap();
    assert_eq!(doc.last_run().unwrap().computed, vec![a, xa, b]);
    assert_eq!(g(&doc, a), ha);
    assert_eq!(g(&doc, b), hb);
}

#[test]
fn a_baked_implicit_body_survives_save_and_load_with_an_equal_graph_hash() {
    let mut fx = Fixture::new();
    let [a, _, b] = three_bodies(&mut fx);
    let (ha, hb) = (fx.hash(body(a)), fx.hash(body(b)));

    // Bake: History -> Direct.
    fx.doc
        .apply(Command::SetDesignMode {
            mode: DesignMode::Direct,
        })
        .unwrap();
    let f = TempFile::new();
    save(&f.0, &fx.doc.snapshot(), &SaveOptions::default()).unwrap();
    let loaded = load(&f.0).unwrap();
    let mut hashes: Vec<_> = loaded
        .design
        .baked_bodies()
        .map(|(_, bb)| graph_of(bb.geom.as_ref().expect("geometry read")).hash())
        .collect();
    hashes.sort_by_key(|h| h.0);
    let mut want = vec![ha, hb];
    want.sort_by_key(|h| h.0);
    assert_eq!(hashes, want);

    // Saving the loaded design again gives the identical archive.
    let g = TempFile::new();
    save(
        &g.0,
        &Arc::new(loaded.design.clone()),
        &SaveOptions::default(),
    )
    .unwrap();
    assert_eq!(std::fs::read(&f.0).unwrap(), std::fs::read(&g.0).unwrap());

    // The loaded document evaluates to the same graphs.
    let mut doc = loaded.into_document();
    doc.recompute_blocking(&fx.jobs).unwrap();
    let mut back: Vec<_> = doc
        .evaluated()
        .bodies()
        .map(|(_, eb)| graph_of(&eb.geom).hash())
        .collect();
    back.sort_by_key(|h| h.0);
    assert_eq!(back, want);
}

#[test]
fn placement_composes_x_then_y_then_z() {
    let ctx_free = primitive_graph(
        amg_implicit::Primitive::Sphere { r: 1.0 },
        &Transform::IDENTITY,
    )
    .unwrap();
    assert_eq!(ctx_free.nodes().len(), 1);
    // A point on the local +Z axis of a frame rotated 90° about X then 90° about Z.
    let mut fx = Fixture::new();
    let c = fx.add(placed(
        PrimitiveParams::capsule(["0 mm", "0 mm", "0 mm"], ["0 mm", "0 mm", "10 mm"], "1 mm"),
        PlacementParams::default().rotated(["90 deg", "0 deg", "90 deg"]),
    ));
    fx.recompute();
    let g = fx.graph(body(c));
    // Rx(90°): +Z → -Y; then Rz(90°): -Y → +X.
    assert!((g.eval(Point3::new(10.0, 0.0, 0.0)) + 1.0).abs() < 1e-9);
    assert!(g.eval(Point3::new(0.0, 0.0, 10.0)) > 5.0);
}
