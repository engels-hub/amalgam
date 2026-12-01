//! SOL-26: `solid.emboss` (profiles and text on planar faces, wrapped or projected onto
//! cylinders and cones); one test (or test group) per Done-when item, see the test names.
//! Geometry needs the `occt` feature (AMG_OCCT_DIR); the dialog and data tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::stub::ProfileKey;
use amg_doc::{
    BodyId, Dependency, Document, EntityRef, Expr, ExprSrc, Feature, FeatureId, SketchId, TopoKind,
    TopoRef,
};
use amg_features::dialog::{self, DialogInit, FieldValue, FieldValues};
use amg_features::solid::{Emboss, EmbossKind, EmbossPlacement};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn a_profile(n: u64) -> EntityRef {
    EntityRef::Profile {
        sketch: SketchId(FeatureId(7)),
        profile: ProfileKey(n),
        fingerprint: None,
    }
}

fn a_face() -> TopoRef {
    TopoRef {
        body: BodyId {
            origin: FeatureId(3),
            slot: 0,
        },
        kind: TopoKind::Face,
        name: amg_doc::naming::TopoName::default(),
        fingerprint: None,
        key: 1,
    }
}

// ---- dialog and data (every build) ------------------------------------------------------------

fn defaults(pre: &[EntityRef]) -> FieldValues {
    let doc = Document::new("defaults");
    let reg = dialog::registration("solid.emboss").unwrap();
    (reg.defaults)(&DialogInit {
        preselection: pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    })
}

#[test]
fn dialog_preselects_profiles_and_face_like_fusion() {
    let reg = dialog::registration("solid.emboss").unwrap();
    let schema = (reg.schema)();
    assert_eq!(schema.title, "Emboss");
    let keys: Vec<&str> = schema.fields.iter().map(|f| f.key.0).collect();
    assert_eq!(
        keys,
        [
            "profiles",
            "face",
            "depth",
            "effect",
            "placement",
            "horizontal",
            "vertical",
            "angle"
        ]
    );
    let v = defaults(&[a_profile(1), EntityRef::Topo(a_face()), a_profile(2)]);
    for field in &schema.fields {
        assert!(
            v.0.contains_key(&field.key),
            "{} has a default",
            field.key.0
        );
    }
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    f.validate().unwrap();
    let e = f.downcast_ref::<Emboss>().unwrap();
    assert_eq!(e.profiles, vec![a_profile(1), a_profile(2)]);
    assert_eq!(e.face, Some(a_face()));
    assert_eq!(e.depth, ex("1 mm"));
    assert_eq!(e.kind, EmbossKind::Emboss);
    assert_eq!(e.placement, EmbossPlacement::Wrap);
    // Unique labels; option labels differ from field labels (the UI harness finds by label).
    let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
    let mut sorted = labels.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), labels.len(), "unique labels");
    for f in &schema.fields {
        if let dialog::FieldKind::Choice { options, .. } = &f.kind {
            for o in options {
                assert!(!labels.contains(&o.label.as_str()), "{}", o.label);
            }
        }
    }
    // The command sits in Solid ▸ Create.
    assert_eq!(
        (reg.command.workspace, reg.command.tab, reg.command.group),
        ("design", "solid", "create")
    );
    assert!(reg.command.keywords.contains(&"deboss"));
}

#[test]
fn dialog_without_a_face_computes_to_a_face_error_and_needs_a_profile() {
    let reg = dialog::registration("solid.emboss").unwrap();
    // No face yet is valid data (the dialog opens without one); compute asks for it.
    let f = (reg.build)(&defaults(&[a_profile(1)]), None).unwrap();
    f.validate().unwrap();
    let e = f.downcast_ref::<Emboss>().unwrap();
    assert_eq!(e.face, None);
    assert!(!e.inputs().iter().any(|d| matches!(d, Dependency::Body(_))));
    let err = (reg.build)(&defaults(&[EntityRef::Topo(a_face())]), None).unwrap_err();
    assert!(err.0.iter().any(|(k, _)| k.0 == "profiles"), "{err:?}");
}

#[test]
fn dialog_round_trips_every_effect_and_placement() {
    let doc = Document::new("rt");
    let reg = dialog::registration("solid.emboss").unwrap();
    let base = defaults(&[a_profile(1), EntityRef::Topo(a_face())]);
    for (effect, kind) in [
        ("emboss", EmbossKind::Emboss),
        ("deboss", EmbossKind::Deboss),
    ] {
        for (placement, p) in [
            ("wrap", EmbossPlacement::Wrap),
            ("project", EmbossPlacement::Project),
        ] {
            let v = base
                .clone()
                .with("effect", FieldValue::Choice(effect))
                .with("placement", FieldValue::Choice(placement))
                .with("depth", FieldValue::expr("2.5 mm"))
                .with("horizontal", FieldValue::expr("3 mm"))
                .with("vertical", FieldValue::expr("-4 mm"))
                .with("angle", FieldValue::expr("30 deg"));
            let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
            f.validate().unwrap();
            assert_eq!(&(reg.read)(f.get(), doc.design()).unwrap(), &v);
            let e = f.downcast_ref::<Emboss>().unwrap();
            assert_eq!((e.kind, e.placement), (kind, p));
            assert_eq!(e.depth, ex("2.5 mm"));
            assert_eq!(e.offset, [ex("3 mm"), ex("-4 mm")]);
            assert_eq!(e.angle, ex("30 deg"));
        }
    }
}

#[test]
fn feature_data_round_trips_and_lists_its_inputs() {
    let mut e = Emboss::new(vec![a_profile(1)], a_face(), "1 mm", EmbossKind::Deboss);
    let json = serde_json::to_string(&e).unwrap();
    assert_eq!(serde_json::from_str::<Emboss>(&json).unwrap(), e);
    let inputs = e.inputs();
    assert!(inputs.contains(&Dependency::Entity(a_profile(1))));
    assert!(inputs.contains(&Dependency::Sketch(SketchId(FeatureId(7)))));
    assert!(inputs.contains(&Dependency::Entity(EntityRef::Topo(a_face()))));
    assert!(inputs.contains(&Dependency::Body(a_face().body)));
    assert_eq!(e.exprs().len(), 4);
    let dims: Vec<_> = e.exprs_mut().into_iter().map(|(_, d)| d).collect();
    assert_eq!(
        dims,
        [
            amg_doc::Dim::LENGTH,
            amg_doc::Dim::ANGLE,
            amg_doc::Dim::LENGTH,
            amg_doc::Dim::LENGTH
        ]
    );
    e.validate().unwrap();
    e.profiles.clear();
    assert!(e.validate().is_err());
}

#[cfg(feature = "occt")]
#[path = "solid_emboss/occt.rs"]
mod occt;
