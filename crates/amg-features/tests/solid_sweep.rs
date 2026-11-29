//! SOL-10: `solid.sweep` (path, guide rail, guide surface, distance, taper, twist,
//! orientation); one test (or test group) per Done-when item, see the test names. Geometry
//! needs the `occt` feature (AMG_OCCT_DIR); the dialog and data tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::stub::{ProfileKey, SketchEntityKey};
use amg_doc::{
    Dependency, Document, EntityRef, Expr, ExprSrc, Feature, FeatureId, SketchId, TopoKind, TopoRef,
};
use amg_features::dialog::{self, DialogInit, FieldValue, FieldValues};
use amg_features::solid::{BodyOp, OpTarget, RailScaling, Sweep, SweepMode, SweepOrientation};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn a_profile() -> EntityRef {
    EntityRef::Profile {
        sketch: SketchId(FeatureId(7)),
        profile: ProfileKey(42),
        fingerprint: None,
    }
}

fn a_curve(n: u64) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(FeatureId(8)),
        curve: SketchEntityKey(n),
    }
}

fn a_face() -> TopoRef {
    TopoRef {
        body: amg_doc::BodyId {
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

fn defaults() -> FieldValues {
    let doc = Document::new("defaults");
    let reg = dialog::registration("solid.sweep").unwrap();
    let pre = [a_profile(), a_curve(1)];
    (reg.defaults)(&DialogInit {
        preselection: &pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    })
}

#[test]
fn dialog_preselects_profile_and_path_and_hides_conditional_fields() {
    let reg = dialog::registration("solid.sweep").unwrap();
    let schema = (reg.schema)();
    let v = defaults();
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    f.validate().unwrap();
    let s = f.downcast_ref::<Sweep>().unwrap();
    assert_eq!(s.profiles, vec![a_profile()]);
    assert_eq!(s.path, vec![a_curve(1)]);
    assert!(s.chain);
    for field in &schema.fields {
        assert!(
            v.0.contains_key(&field.key),
            "{} has a default",
            field.key.0
        );
        if let Some(c) = &field.visible_if {
            assert!(!c.holds(&v), "{} is shown for the defaults", field.key.0);
        }
    }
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
    let guided = v.clone().with("mode", FieldValue::Choice("guide_rail"));
    for (key, shown) in [("rail", true), ("scaling", true), ("faces", false)] {
        let field = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        assert_eq!(
            field.visible_if.as_ref().unwrap().holds(&guided),
            shown,
            "{key}"
        );
    }
    for key in ["taper", "twist", "orientation"] {
        let field = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        let c = field.enabled_if.as_ref().unwrap();
        assert!(c.holds(&v) && !c.holds(&guided), "{key}");
    }
}

#[test]
fn dialog_round_trips_every_mode() {
    let doc = Document::new("rt");
    let reg = dialog::registration("solid.sweep").unwrap();
    let round_trip = |v: &FieldValues| -> Sweep {
        let f = (reg.build)(v, None).unwrap_or_else(|e| panic!("{e:?}"));
        f.validate().unwrap();
        assert_eq!(&(reg.read)(f.get(), doc.design()).unwrap(), v);
        f.downcast_ref::<Sweep>().unwrap().clone()
    };
    let base = defaults();
    let s = round_trip(
        &base
            .clone()
            .with("chain", FieldValue::Bool(false))
            .with("distance", FieldValue::expr("0.5"))
            .with("taper", FieldValue::expr("2 deg"))
            .with("orientation", FieldValue::Choice("parallel"))
            .with("operation", FieldValue::Choice("cut")),
    );
    assert_eq!(s.distance, ex("0.5"));
    assert_eq!(s.orientation, SweepOrientation::Parallel);
    assert_eq!(s.target.op, BodyOp::Cut);
    for (id, scaling) in [
        ("none", RailScaling::None),
        ("scale", RailScaling::Scale),
        ("stretch", RailScaling::Stretch),
    ] {
        let s = round_trip(
            &base
                .clone()
                .with("mode", FieldValue::Choice("guide_rail"))
                .with("rail", FieldValue::Selection(vec![a_curve(2)]))
                .with("scaling", FieldValue::Choice(id)),
        );
        assert_eq!(
            s.mode,
            SweepMode::GuideRail {
                rail: vec![a_curve(2)],
                scaling
            }
        );
    }
    let s = round_trip(
        &base
            .clone()
            .with("mode", FieldValue::Choice("guide_surface"))
            .with(
                "faces",
                FieldValue::Selection(vec![EntityRef::Topo(a_face())]),
            ),
    );
    assert_eq!(
        s.mode,
        SweepMode::GuideSurface {
            faces: vec![a_face()]
        }
    );
    // A rail sweep without a rail is a field error.
    let bad = base.with("mode", FieldValue::Choice("guide_rail"));
    let err = (reg.build)(&bad, None).unwrap_err();
    assert!(err.0.iter().any(|(k, _)| k.0 == "rail"), "{err:?}");
}

#[test]
fn feature_data_round_trips_and_lists_its_inputs() {
    let mut s = Sweep::along(vec![a_profile()], vec![a_curve(1)], OpTarget::default());
    s.mode = SweepMode::GuideRail {
        rail: vec![a_curve(2)],
        scaling: RailScaling::Stretch,
    };
    let json = serde_json::to_string(&s).unwrap();
    assert_eq!(serde_json::from_str::<Sweep>(&json).unwrap(), s);
    let inputs = s.inputs();
    for r in [a_profile(), a_curve(1), a_curve(2)] {
        assert!(inputs.contains(&Dependency::Entity(r)));
    }
    assert!(inputs.contains(&Dependency::Sketch(SketchId(FeatureId(8)))));
    assert_eq!(s.exprs().len(), 3);
    assert_eq!(s.clone().exprs_mut().len(), 3);
    s.validate().unwrap();
    // A path still to be picked is valid data; a missing profile or rail is not.
    s.path.clear();
    s.validate().unwrap();
    s.mode = SweepMode::GuideRail {
        rail: Vec::new(),
        scaling: RailScaling::None,
    };
    assert!(s.validate().is_err());
    s.mode = SweepMode::Path;
    s.profiles.clear();
    assert!(s.validate().is_err());
}

#[cfg(feature = "occt")]
#[path = "solid_sweep/occt.rs"]
mod occt;
