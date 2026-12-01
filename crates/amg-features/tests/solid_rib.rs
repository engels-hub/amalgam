//! SOL-13: rib and web (open sketch curves, thickness and side, to next or a depth, normal and
//! parallel to the sketch, free curve ends extended to the body). One test (or test group) per
//! Done-when item, see the test names. Geometry needs the `occt` feature (AMG_OCCT_DIR); the
//! dialog and data tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    BodyId, ContextBodies, Dependency, Dim, Document, EntityRef, Expr, ExprSrc, Feature,
    FeatureBox, FeatureId, FeatureMeta, SketchId,
};
use amg_features::dialog::{self, DialogInit, FieldKind, FieldValue, FieldValues};
use amg_features::solid::{Rib, RibDepth, RibMode, ThinSide, Web};
use amg_sketch::EntityId;
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn curve_ref(sketch: FeatureId, curve: EntityId) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(sketch),
        curve: SketchEntityKey(u64::from(curve.0)),
    }
}

fn values(kind: &str, preselection: &[EntityRef]) -> FieldValues {
    let doc = Document::new("dialog");
    let reg = dialog::registration(kind).unwrap();
    (reg.defaults)(&DialogInit {
        design: doc.design(),
        evaluated: doc.evaluated(),
        preselection,
    })
}

fn round_trip(f: &dyn Feature) -> FeatureBox {
    let doc = Document::new("dialog");
    let reg = dialog::registration(f.kind()).unwrap();
    let v = (reg.read)(f, doc.design()).unwrap();
    (reg.build)(&v, Some(f)).unwrap()
}

#[test]
fn both_dialogs_are_fusion_style_with_unique_labels() {
    for (kind, title) in [("solid.rib", "Rib"), ("solid.web", "Web")] {
        let reg = dialog::registration(kind).unwrap();
        let schema = (reg.schema)();
        assert_eq!(schema.title, title);
        assert_eq!(
            (reg.command.workspace, reg.command.tab, reg.command.group),
            ("design", "solid", "create")
        );
        let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
        let mut sorted = labels.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), labels.len(), "{kind}: unique field labels");
        // The UI harness finds fields by label: no option may share one.
        for f in &schema.fields {
            if let FieldKind::Choice { options, .. } = &f.kind {
                for o in options {
                    assert!(!labels.contains(&o.label.as_str()), "{kind}: {}", o.label);
                }
            }
        }
        let want: &[&str] = if kind == "solid.rib" {
            &[
                "Curves",
                "Rib direction",
                "Thickness",
                "Thickness options",
                "Depth options",
                "Depth",
                "Flip direction",
                "Bodies",
            ]
        } else {
            &[
                "Curves",
                "Thickness",
                "Thickness options",
                "Depth options",
                "Depth",
                "Flip direction",
                "Bodies",
            ]
        };
        assert_eq!(labels, want, "{kind}");
        // The depth shows only for "Distance".
        let depth = schema.fields.iter().find(|f| f.key.0 == "depth").unwrap();
        let cond = depth.visible_if.as_ref().unwrap();
        let v = values(kind, &[]);
        assert!(!cond.holds(&v));
        assert!(cond.holds(&v.with("depth_type", FieldValue::Choice("distance"))));
    }
}

#[test]
fn the_defaults_take_the_preselected_curves_symmetric_to_next() {
    let c = curve_ref(FeatureId(4), EntityId(2));
    let pre = [c.clone(), EntityRef::Body(body0(FeatureId(9)))];
    for kind in ["solid.rib", "solid.web"] {
        let v = values(kind, &pre);
        assert_eq!(v.selection("curves").unwrap(), std::slice::from_ref(&c));
        assert_eq!(v.choice("side", "").unwrap(), "center");
        assert_eq!(v.choice("depth_type", "").unwrap(), "to_next");
        let reg = dialog::registration(kind).unwrap();
        let f = (reg.build)(&v, None).unwrap();
        assert_eq!(f.kind(), kind);
    }
    let v = values("solid.rib", &pre);
    assert_eq!(v.choice("mode", "").unwrap(), "normal");
}

#[test]
fn rib_and_web_values_round_trip_through_their_dialogs() {
    let curves = vec![
        curve_ref(FeatureId(7), EntityId(3)),
        curve_ref(FeatureId(7), EntityId(5)),
    ];
    let rib = Rib {
        curves: curves.clone(),
        thickness: ex("3 mm"),
        side: ThinSide::Side2,
        depth: RibDepth::Distance(ex("12 mm")),
        mode: RibMode::ParallelToSketch,
        flip: true,
        participants: vec![body0(FeatureId(2))],
    };
    let back = round_trip(&rib);
    assert_eq!(back.as_any().downcast_ref::<Rib>().unwrap(), &rib);
    let mut web = Web::new(curves, "1.5 mm");
    web.side = ThinSide::Side1;
    let back = round_trip(&web);
    assert_eq!(back.as_any().downcast_ref::<Web>().unwrap(), &web);
}

#[test]
fn dialog_errors_name_the_field() {
    let reg = dialog::registration("solid.rib").unwrap();
    let v = values("solid.rib", &[curve_ref(FeatureId(1), EntityId(1))]).with(
        "curves",
        FieldValue::Selection(vec![EntityRef::Body(body0(FeatureId(1)))]),
    );
    let errs = (reg.build)(&v, None).unwrap_err();
    assert!(errs.0.iter().any(|(k, _)| k.0 == "curves"), "{errs:?}");
}

#[test]
fn data_inputs_exprs_and_validation() {
    let c = curve_ref(FeatureId(7), EntityId(3));
    let mut rib = Rib::new(vec![c.clone()], "2 mm");
    assert_eq!(
        rib.inputs(),
        vec![
            Dependency::Entity(c.clone()),
            Dependency::Sketch(SketchId(FeatureId(7)))
        ]
    );
    // No participants: the bodies are searched in the context component.
    assert_eq!(rib.context_reads(), Some(ContextBodies::Context));
    rib.participants = vec![BodyId {
        origin: FeatureId(2),
        slot: 0,
    }];
    assert_eq!(rib.context_reads(), None);
    assert!(
        rib.inputs()
            .contains(&Dependency::Body(body0(FeatureId(2))))
    );
    rib.depth = RibDepth::Distance(ex("4 mm"));
    let dims: Vec<Dim> = rib.exprs_mut().into_iter().map(|(_, d)| d).collect();
    assert_eq!(dims, [Dim::LENGTH, Dim::LENGTH]);
    assert_eq!(rib.exprs().len(), 2);
    assert!(rib.validate().is_ok());
    let empty = Web::new(Vec::new(), "2 mm");
    // Empty is valid data (dialog defaults); compute asks for curves.
    assert!(empty.validate().is_ok());
    let region = Rib::new(vec![EntityRef::Body(body0(FeatureId(1)))], "2 mm");
    assert!(region.validate().is_err());
}

#[test]
fn serde_defaults_and_kinds() {
    let c = curve_ref(FeatureId(7), EntityId(3));
    let json = serde_json::json!({
        "curves": [serde_json::to_value(&c).unwrap()],
        "thickness": serde_json::to_value(ex("2 mm")).unwrap(),
    });
    let rib: Rib = serde_json::from_value(json.clone()).unwrap();
    assert_eq!(rib.side, ThinSide::Side1);
    assert_eq!(rib.depth, RibDepth::ToNext);
    assert_eq!(rib.mode, RibMode::NormalToSketch);
    assert!(!rib.flip && rib.participants.is_empty());
    let web: Web = serde_json::from_value(json).unwrap();
    assert_eq!(web.kind(), "solid.web");
    assert_eq!(rib.kind(), "solid.rib");
    let bad = serde_json::json!({
        "curves": [], "thickness": serde_json::to_value(ex("2 mm")).unwrap(), "mode": "NormalToSketch"
    });
    assert!(
        serde_json::from_value::<Web>(bad).is_err(),
        "a web has no mode"
    );
}

#[cfg(feature = "occt")]
#[path = "solid_rib/occt.rs"]
mod occt;
