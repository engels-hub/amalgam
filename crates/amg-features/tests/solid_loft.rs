//! SOL-11: `solid.loft` on S20's loft builder; one test (or group) per Done-when item, see the
//! test names (`dw1_*` corpus, `dw2_*` preview policy and correspondence timing, `dw3_*`
//! warnings, `dw4_*` TNP-X4). Geometry needs the `occt` feature (AMG_OCCT_DIR); the dialog,
//! data and policy tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_brep::robust::RetryPolicy;
use amg_doc::stub::{ProfileKey, SketchEntityKey};
use amg_doc::{
    ComputeMode, Dependency, Document, EntityRef, Expr, ExprSrc, Feature, FeatureId, SketchId,
};
use amg_features::dialog::{self, DialogInit, FieldValue, FieldValues};
use amg_features::solid::loft::loft_policy;
use amg_features::solid::{BodyOp, Loft, LoftEnd, LoftGuide, LoftMapPoint, LoftSection, OpTarget};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn a_profile(n: u64) -> EntityRef {
    EntityRef::Profile {
        sketch: SketchId(FeatureId(7 + n)),
        profile: ProfileKey(42),
        fingerprint: None,
    }
}

fn a_curve(n: u64) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(FeatureId(20)),
        curve: SketchEntityKey(n),
    }
}

// ---- dialog and data (every build) ------------------------------------------------------------

fn defaults() -> FieldValues {
    let doc = Document::new("defaults");
    let reg = dialog::registration("solid.loft").unwrap();
    let pre = [a_profile(0), a_profile(1)];
    (reg.defaults)(&DialogInit {
        preselection: &pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    })
}

#[test]
fn dialog_preselects_the_profiles_in_order_and_hides_conditional_fields() {
    let reg = dialog::registration("solid.loft").unwrap();
    let schema = (reg.schema)();
    assert_eq!(schema.title, "Loft");
    let v = defaults();
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    f.validate().unwrap();
    let l = f.downcast_ref::<Loft>().unwrap();
    assert_eq!(
        l.sections
            .iter()
            .map(|s| s.entity.clone())
            .collect::<Vec<_>>(),
        vec![a_profile(0), a_profile(1)]
    );
    assert_eq!(l.guide, LoftGuide::None);
    assert!(!l.closed && !l.ruled && l.merge_tangent_edges);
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
    // Unique labels; no option label equals a field label (the UI harness finds by label).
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
    let field = |key: &str| schema.fields.iter().find(|f| f.key.0 == key).unwrap();
    // Guide type shows its rails or centerline.
    let rails = v.clone().with("guide", FieldValue::Choice("rails"));
    let centre = v.clone().with("guide", FieldValue::Choice("centerline"));
    assert!(field("rails").visible_if.as_ref().unwrap().holds(&rails));
    assert!(
        !field("centerline")
            .visible_if
            .as_ref()
            .unwrap()
            .holds(&rails)
    );
    assert!(
        field("centerline")
            .visible_if
            .as_ref()
            .unwrap()
            .holds(&centre)
    );
    // End conditions: angle only for direction, weight for every non-free end; disabled closed.
    let dir = v.clone().with("start", FieldValue::Choice("direction"));
    assert!(
        field("start_angle")
            .visible_if
            .as_ref()
            .unwrap()
            .holds(&dir)
    );
    assert!(
        field("start_weight")
            .visible_if
            .as_ref()
            .unwrap()
            .holds(&dir)
    );
    let tan = v.clone().with("end", FieldValue::Choice("tangent"));
    assert!(!field("end_angle").visible_if.as_ref().unwrap().holds(&tan));
    assert!(field("end_weight").visible_if.as_ref().unwrap().holds(&tan));
    let closed = v.clone().with("closed", FieldValue::Bool(true));
    assert!(!field("start").enabled_if.as_ref().unwrap().holds(&closed));
    // Operation shows the participants.
    let cut = v.clone().with("operation", FieldValue::Choice("cut"));
    assert!(field("bodies").visible_if.as_ref().unwrap().holds(&cut));
    // A Loft command in SOLID ▸ CREATE.
    assert_eq!(reg.command.workspace, "design");
    assert_eq!((reg.command.tab, reg.command.group), ("solid", "create"));
    assert!(reg.command.keywords.contains(&"loft"));
    // The live correspondence guides are registered.
    assert!(dialog::guides("solid.loft").is_some());
}

#[test]
fn dialog_round_trips_guides_ends_and_options() {
    let doc = Document::new("rt");
    let reg = dialog::registration("solid.loft").unwrap();
    let round_trip = |v: &FieldValues| -> Loft {
        let f = (reg.build)(v, None).unwrap_or_else(|e| panic!("{e:?}"));
        f.validate().unwrap();
        assert_eq!(&(reg.read)(f.get(), doc.design()).unwrap(), v);
        f.downcast_ref::<Loft>().unwrap().clone()
    };
    let base = defaults();
    let l = round_trip(
        &base
            .clone()
            .with("guide", FieldValue::Choice("rails"))
            .with("rails", FieldValue::Selection(vec![a_curve(1), a_curve(2)]))
            .with("start", FieldValue::Choice("direction"))
            .with("start_angle", FieldValue::expr("10 deg"))
            .with("start_weight", FieldValue::expr("1.5"))
            .with("end", FieldValue::Choice("smooth"))
            .with("end_weight", FieldValue::expr("2"))
            .with("ruled", FieldValue::Bool(true))
            .with("merge_tangent_edges", FieldValue::Bool(false))
            .with("operation", FieldValue::Choice("join")),
    );
    assert_eq!(
        l.guide,
        LoftGuide::Rails(vec![vec![a_curve(1)], vec![a_curve(2)]])
    );
    assert_eq!(
        l.sections[0].end,
        LoftEnd::Direction {
            angle: ex("10 deg"),
            weight: ex("1.5")
        }
    );
    assert_eq!(l.sections[1].end, LoftEnd::Smooth { weight: ex("2") });
    assert!(l.ruled && !l.merge_tangent_edges);
    assert_eq!(l.target.op, BodyOp::Join);
    let l = round_trip(
        &base
            .clone()
            .with("guide", FieldValue::Choice("centerline"))
            .with("centerline", FieldValue::Selection(vec![a_curve(3)]))
            .with("closed", FieldValue::Bool(true)),
    );
    assert_eq!(
        l.guide,
        LoftGuide::Centerline {
            path: vec![a_curve(3)]
        }
    );
    assert!(l.closed && l.sections.iter().all(|s| s.end == LoftEnd::Free));
    // One profile is valid data (the field's minimum of 2 keeps OK disabled); an empty rail
    // list is a field error.
    let one = base
        .clone()
        .with("profiles", FieldValue::Selection(vec![a_profile(0)]));
    (reg.build)(&one, None).unwrap().validate().unwrap();
    let profiles = (reg.schema)()
        .fields
        .iter()
        .find(|f| f.key.0 == "profiles")
        .unwrap();
    assert!(matches!(
        profiles.kind,
        dialog::FieldKind::Selection { min: 2, .. }
    ));
    let no_rail = base.clone().with("guide", FieldValue::Choice("rails"));
    let errs = (reg.build)(&no_rail, None).unwrap_err();
    assert!(errs.0.iter().any(|(k, _)| k.0 == "rails"), "{errs:?}");
}

#[test]
fn editing_keeps_mapping_and_chain_curves_of_unchanged_sections() {
    let reg = dialog::registration("solid.loft").unwrap();
    let mut old = Loft::through(vec![a_curve(1), a_profile(1)], OpTarget::default());
    old.sections[0].more = vec![a_curve(2)];
    old.mapping = vec![LoftMapPoint {
        section: 0,
        s_this: 0.0,
        s_next: 0.25,
    }];
    let doc = Document::new("edit");
    let v = (reg.read)(&old, doc.design()).unwrap();
    let f = (reg.build)(&v.clone().with("ruled", FieldValue::Bool(true)), Some(&old)).unwrap();
    let l = f.downcast_ref::<Loft>().unwrap();
    assert_eq!(l.sections[0].more, vec![a_curve(2)]);
    assert_eq!(l.mapping, old.mapping);
    // Other sections: the mapping no longer applies.
    let other = v.with(
        "profiles",
        FieldValue::Selection(vec![a_profile(1), a_curve(1)]),
    );
    let f = (reg.build)(&other, Some(&old)).unwrap();
    assert!(f.downcast_ref::<Loft>().unwrap().mapping.is_empty());
}

#[test]
fn data_round_trips_and_lists_inputs_and_exprs() {
    let mut l = Loft::through(vec![a_profile(0), a_curve(1)], OpTarget::default());
    l.sections[0].end = LoftEnd::Direction {
        angle: ex("5 deg"),
        weight: ex("1"),
    };
    l.sections[1].end = LoftEnd::Tangent { weight: ex("2") };
    l.guide = LoftGuide::Rails(vec![vec![a_curve(5), a_curve(6)]]);
    l.mapping = vec![LoftMapPoint {
        section: 0,
        s_this: 0.1,
        s_next: 0.2,
    }];
    let json = serde_json::to_string(&l).unwrap();
    assert_eq!(serde_json::from_str::<Loft>(&json).unwrap(), l);
    // Old files without the additive fields read with their defaults.
    let minimal = r#"{"sections":[{"entity":{"Body":{"origin":1,"slot":0}}},{"entity":{"Body":{"origin":2,"slot":0}}}]}"#;
    let m: Loft = serde_json::from_str(minimal).unwrap();
    assert!(m.merge_tangent_edges && m.mapping.is_empty() && m.guide == LoftGuide::None);
    let inputs = l.inputs();
    for r in [a_profile(0), a_curve(1), a_curve(5), a_curve(6)] {
        assert!(inputs.contains(&Dependency::Entity(r)));
    }
    assert!(inputs.contains(&Dependency::Sketch(SketchId(FeatureId(20)))));
    assert!(inputs.contains(&Dependency::Sketch(SketchId(FeatureId(7)))));
    assert_eq!(l.exprs().len(), 3);
    assert_eq!(l.clone().exprs_mut().len(), 3);
    l.validate().unwrap();
}

#[test]
fn validate_rejects_bad_sections_ends_guides_and_mapping() {
    let two = Loft::through(vec![a_profile(0), a_profile(1)], OpTarget::default());
    two.validate().unwrap();
    let mut l = two.clone();
    l.sections.pop();
    l.validate().unwrap();
    l.sections.pop();
    assert!(l.validate().is_err(), "no section");
    let mut l = Loft::through(
        vec![a_profile(0), a_profile(1), a_profile(2)],
        OpTarget::default(),
    );
    l.sections[1].end = LoftEnd::Tangent { weight: ex("1") };
    assert!(l.validate().is_err(), "a middle end condition");
    let mut l = two.clone();
    l.closed = true;
    l.sections[0].end = LoftEnd::Smooth { weight: ex("1") };
    assert!(l.validate().is_err(), "an end condition on a closed loft");
    let mut l = two.clone();
    l.guide = LoftGuide::Rails(vec![Vec::new()]);
    assert!(l.validate().is_err(), "an empty rail");
    let mut l = two.clone();
    l.guide = LoftGuide::Centerline { path: Vec::new() };
    assert!(l.validate().is_err(), "an empty centerline");
    let mut l = two.clone();
    l.mapping = vec![LoftMapPoint {
        section: 1,
        s_this: 0.0,
        s_next: 0.0,
    }];
    assert!(l.validate().is_err(), "a mapping past the last gap");
    let mut l = two;
    l.sections[0] = LoftSection::of(a_curve(1));
    l.validate().unwrap();
}

// ---- Done-when 2: the preview policy (every build) -------------------------------------------

#[test]
fn dw2_previews_use_the_interactive_policy_without_brepcheck() {
    let p = loft_policy(ComputeMode::Preview);
    let i = RetryPolicy::interactive();
    assert_eq!(p.attempt_deadline, i.attempt_deadline);
    assert_eq!(p.max_attempts, i.max_attempts);
    assert!(!p.validation.brepcheck);
    let f = loft_policy(ComputeMode::Full);
    let r = RetryPolicy::recompute();
    assert_eq!(f.attempt_deadline, r.attempt_deadline);
    assert_eq!(f.validation.brepcheck, r.validation.brepcheck);
}

#[cfg(feature = "occt")]
#[path = "solid_loft/occt.rs"]
mod occt;
