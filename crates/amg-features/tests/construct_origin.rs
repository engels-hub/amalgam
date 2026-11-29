//! CON-05: origin references (`EntityRef::Origin`) in a real `Document`: they resolve for
//! every item, are accepted as sketch planes and construction inputs, survive save / load and
//! never fail to resolve (also after a reload without the cache).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::sync::OnceLock;

use amg_core::{Plane, Point3, Transform, Vec3};
use amg_doc::{
    Command, ConstructionGeom, ConstructionId, CreatedId, Document, EntityRef, Expr, ExprSrc,
    FeatureBox, FeatureId, Health, OriginItem, SaveOptions, SketchId,
};
use amg_features::construct::resolve::resolve_in;
use amg_features::construct::{ConstructPlane, PlaneDef, RefGeom, RefInput, math};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_jobs::{JobSystem, JobSystemConfig};

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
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

fn offset(base: RefInput, d: &str) -> FeatureBox {
    FeatureBox::new(ConstructPlane {
        def: PlaneDef::Offset {
            base,
            distance: Expr::Inline(ExprSrc(d.to_owned())),
        },
    })
}

fn health(doc: &Document, id: FeatureId) -> Health {
    doc.evaluated().node(id).unwrap().health.clone()
}

fn construction_plane(doc: &Document, id: FeatureId) -> Plane {
    match doc.evaluated().construction(ConstructionId(id)) {
        Some(ConstructionGeom::Plane(p)) => *p,
        other => panic!("{other:?}"),
    }
}

fn sketch_plane(doc: &Document, id: FeatureId) -> Plane {
    doc.evaluated().sketch(SketchId(id)).unwrap().plane
}

#[test]
fn every_origin_reference_resolves_like_the_dialog_origin_entity() {
    amg_features::construct::link();
    let doc = Document::new("o");
    for o in OriginItem::ALL {
        let picked = resolve_in(
            doc.evaluated(),
            doc.design(),
            &RefInput::Ref(EntityRef::Origin(o)),
        )
        .unwrap();
        let chosen = resolve_in(doc.evaluated(), doc.design(), &RefInput::Origin(o)).unwrap();
        // `RefGeom` has no `PartialEq`; its debug form shows every coordinate.
        let dbg = |g: &RefGeom| format!("{g:?}");
        assert_eq!(dbg(&picked.geom), dbg(&chosen.geom), "{o:?}");
        assert_eq!(
            dbg(&picked.geom),
            dbg(&math::origin_geom(o, &Transform::IDENTITY))
        );
        // The component-space geometry is the same thing.
        let same = match (o.geom(), &picked.geom) {
            (ConstructionGeom::Point(a), RefGeom::Point(b)) => a == *b,
            (ConstructionGeom::Axis(a), RefGeom::Line(b)) => a == *b,
            (ConstructionGeom::Plane(a), RefGeom::Plane(b)) => a == *b,
            _ => false,
        };
        assert!(same, "{o:?}: {:?}", o.geom());
    }
    // A dialog origin entity and a picked origin reference serialize as before / the same.
    assert_eq!(
        serde_json::to_string(&RefInput::Origin(OriginItem::XZPlane)).unwrap(),
        r#"{"Origin":"XZPlane"}"#
    );
    assert_eq!(
        serde_json::to_string(&EntityRef::Origin(OriginItem::XZPlane)).unwrap(),
        r#"{"Origin":"XZPlane"}"#
    );
}

#[test]
fn origin_references_survive_save_and_load_and_always_resolve() {
    amg_features::construct::link();
    amg_features::sketch::link();
    let mut doc = Document::new("origin refs");
    let sketch = add(
        &mut doc,
        FeatureBox::new(SketchFeature::new(PlaneInput::Ref(EntityRef::Origin(
            OriginItem::XZPlane,
        )))),
    );
    let plane = add(
        &mut doc,
        offset(
            RefInput::Ref(EntityRef::Origin(OriginItem::YZPlane)),
            "7 mm",
        ),
    );
    // Same data, another item: the cache key tells them apart.
    let other = add(
        &mut doc,
        offset(
            RefInput::Ref(EntityRef::Origin(OriginItem::XYPlane)),
            "7 mm",
        ),
    );
    doc.recompute_blocking(jobs()).unwrap();
    for id in [sketch, plane, other] {
        assert_eq!(health(&doc, id), Health::Ok, "{id:?}");
    }
    assert_eq!(sketch_plane(&doc, sketch), Plane::XZ);
    assert_eq!(
        construction_plane(&doc, plane).origin,
        Point3::new(7.0, 0.0, 0.0)
    );
    assert_eq!(construction_plane(&doc, other).normal.get(), Vec3::Z);

    let dir = std::env::temp_dir().join(format!("amg-con05-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("origin.amg");
    let opts = SaveOptions {
        cache: Some(doc.cache_export()),
        ..SaveOptions::default()
    };
    amg_doc::save(&path, &doc.snapshot(), &opts).unwrap();
    let loaded = amg_doc::load(&path).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    let json = serde_json::to_value(&loaded.design).unwrap();
    assert_eq!(json, serde_json::to_value(doc.design()).unwrap());
    assert!(
        json.to_string().contains(r#""Origin":"XZPlane""#),
        "the reference is in the file"
    );
    // Reopened without the cache: everything recomputes and resolves to the same geometry.
    let mut fresh = Document::from_design(amg_doc::load(&path).unwrap().design);
    fresh.recompute_blocking(jobs()).unwrap();
    for id in [sketch, plane, other] {
        assert_eq!(health(&fresh, id), Health::Ok, "{id:?}");
    }
    assert_eq!(sketch_plane(&fresh, sketch), Plane::XZ);
    assert_eq!(
        construction_plane(&fresh, plane),
        construction_plane(&doc, plane)
    );
    std::fs::remove_dir_all(&dir).ok();
}
