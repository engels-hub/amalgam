//! SOL-19: `solid.coil` (size types, sections, positions, taper, rotation) and `solid.pipe`
//! (path chain, sections, hollow, distance); one test (or test group) per Done-when item, see
//! the `dw*` names. Geometry needs the `occt` feature (AMG_OCCT_DIR); the dialog and data tests
//! run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::stub::SketchEntityKey;
use amg_doc::{Dependency, Document, EntityRef, Expr, ExprSrc, Feature, FeatureId, SketchId};
use amg_features::dialog::{self, DialogInit, FieldKind, FieldValue, FieldValues, ManipKind};
use amg_features::solid::{
    BodyOp, Coil, CoilSection, CoilSize, OpTarget, Pipe, PrimitiveFrame, SectionPosition,
};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn a_curve(n: u64) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(FeatureId(8)),
        curve: SketchEntityKey(n),
    }
}

fn defaults_of(kind: &str, pre: &[EntityRef]) -> FieldValues {
    let doc = Document::new("defaults");
    let reg = dialog::registration(kind).unwrap();
    (reg.defaults)(&DialogInit {
        preselection: pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    })
}

/// Every field has a default; labels are unique and no option label is a field label.
fn check_schema(kind: &str, v: &FieldValues) {
    let schema = (dialog::registration(kind).unwrap().schema)();
    for field in &schema.fields {
        assert!(
            v.0.contains_key(&field.key),
            "{} has a default",
            field.key.0
        );
    }
    let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
    let mut sorted = labels.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), labels.len(), "unique labels");
    for f in &schema.fields {
        if let FieldKind::Choice { options, .. } = &f.kind {
            for o in options {
                assert!(!labels.contains(&o.label.as_str()), "{}", o.label);
            }
        }
    }
}

fn visible(kind: &str, key: &str, v: &FieldValues) -> bool {
    let schema = (dialog::registration(kind).unwrap().schema)();
    let f = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
    f.visible_if.as_ref().is_none_or(|c| c.holds(v))
}

// ---- coil dialog and data (every build) -------------------------------------------------------

#[test]
fn coil_dialog_defaults_are_fusions_and_show_the_fields_of_each_type() {
    let v = defaults_of("solid.coil", &[]);
    check_schema("solid.coil", &v);
    let reg = dialog::registration("solid.coil").unwrap();
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    let c = f.downcast_ref::<Coil>().unwrap();
    assert_eq!(c.diameter, ex("20 mm"));
    assert_eq!(
        c.size,
        CoilSize::RevolutionsHeight {
            revolutions: ex("5"),
            height: ex("20 mm")
        }
    );
    assert_eq!(c.section, CoilSection::Circular);
    assert_eq!(c.position, SectionPosition::OnCenter);
    assert!(!c.left_handed);
    // Which size fields each type shows.
    for (ty, shown) in [
        ("rev_height", [true, true, false]),
        ("rev_pitch", [true, false, true]),
        ("height_pitch", [false, true, true]),
        ("spiral", [true, false, true]),
    ] {
        let v = v.clone().with("coil_type", FieldValue::Choice(ty));
        let got = ["revolutions", "height", "pitch"].map(|k| visible("solid.coil", k, &v));
        assert_eq!(got, shown, "{ty}");
        assert_eq!(visible("solid.coil", "angle", &v), ty != "spiral", "{ty}");
    }
    // Rotation, section and section position are icon rows with an icon per option.
    let schema = (reg.schema)();
    for key in ["handed", "section", "position"] {
        let field = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        let FieldKind::Choice { options, style } = &field.kind else {
            panic!("{key} is a choice")
        };
        assert_eq!(*style, dialog::ChoiceStyle::IconRow, "{key}");
        assert!(options.iter().all(|o| o.icon_svg.is_some()), "{key}");
    }
    // The diameter and height have distance manipulators.
    for key in ["diameter", "height"] {
        let field = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        assert_eq!(field.manipulator, Some(ManipKind::Distance), "{key}");
    }
}

#[test]
fn coil_dialog_round_trips_every_type_section_and_position() {
    let doc = Document::new("rt");
    let reg = dialog::registration("solid.coil").unwrap();
    let round_trip = |v: &FieldValues| -> Coil {
        let f = (reg.build)(v, None).unwrap_or_else(|e| panic!("{e:?}"));
        f.validate().unwrap();
        assert_eq!(&(reg.read)(f.get(), doc.design()).unwrap(), v);
        f.downcast_ref::<Coil>().unwrap().clone()
    };
    let base = defaults_of("solid.coil", &[]);
    let types = [
        ("rev_height", "rev_height"),
        ("rev_pitch", "rev_pitch"),
        ("height_pitch", "height_pitch"),
        ("spiral", "spiral"),
    ];
    for (ty, _) in types {
        let c = round_trip(&base.clone().with("coil_type", FieldValue::Choice(ty)));
        let ok = matches!(
            (ty, &c.size),
            ("rev_height", CoilSize::RevolutionsHeight { .. })
                | ("rev_pitch", CoilSize::RevolutionsPitch { .. })
                | ("height_pitch", CoilSize::HeightPitch { .. })
                | ("spiral", CoilSize::Spiral { .. })
        );
        assert!(ok, "{ty}: {:?}", c.size);
    }
    for (id, sec) in [
        ("circular", CoilSection::Circular),
        ("square", CoilSection::Square),
        ("triangular_external", CoilSection::TriangleExternal),
        ("triangular_internal", CoilSection::TriangleInternal),
    ] {
        for (pid, pos) in [
            ("inside", SectionPosition::Inside),
            ("on_center", SectionPosition::OnCenter),
            ("outside", SectionPosition::Outside),
        ] {
            let c = round_trip(
                &base
                    .clone()
                    .with("section", FieldValue::Choice(id))
                    .with("position", FieldValue::Choice(pid)),
            );
            assert_eq!((c.section, c.position), (sec, pos));
        }
    }
    let c = round_trip(
        &base
            .clone()
            .with("handed", FieldValue::Choice("cw"))
            .with("angle", FieldValue::expr("5 deg"))
            .with("plane", FieldValue::Choice("xz"))
            .with("offset_x", FieldValue::expr("3 mm"))
            .with("operation", FieldValue::Choice("cut")),
    );
    assert!(c.left_handed);
    assert_eq!(c.angle, ex("5 deg"));
    assert_eq!(c.frame.u, ex("3 mm"));
    assert_eq!(c.target.op, BodyOp::Cut);
    // "New component" is offered and committed through `new_component`.
    let v = base.with("operation", FieldValue::Choice("new_component"));
    assert_eq!(reg.new_component.unwrap()(&v), Some(String::new()));
}

#[test]
fn coil_data_round_trips_and_lists_its_exprs() {
    let mut c = Coil::new(
        PrimitiveFrame::xy(),
        "20 mm",
        CoilSize::HeightPitch {
            height: ex("20 mm"),
            pitch: ex("4 mm"),
        },
        "2 mm",
        OpTarget::default(),
    );
    c.section = CoilSection::TriangleInternal;
    c.position = SectionPosition::Outside;
    let json = serde_json::to_string(&c).unwrap();
    assert_eq!(serde_json::from_str::<Coil>(&json).unwrap(), c);
    // Frame (3), diameter, the two size values, angle, section size.
    assert_eq!(c.exprs().len(), 8);
    let dims: Vec<_> = c.clone().exprs_mut().into_iter().map(|(_, d)| d).collect();
    assert_eq!(dims.len(), 8);
    assert_eq!(dims[4], amg_doc::Dim::LENGTH, "height");
    let n = Coil::new(
        PrimitiveFrame::xy(),
        "20 mm",
        CoilSize::Spiral {
            revolutions: ex("3"),
            pitch: ex("4 mm"),
        },
        "2 mm",
        OpTarget::default(),
    );
    assert_eq!(
        n.clone().exprs_mut()[4].1,
        amg_doc::Dim::NONE,
        "revolutions"
    );
    assert!(c.inputs().is_empty(), "an origin plane is no dependency");
}

// ---- pipe dialog and data (every build) -------------------------------------------------------

#[test]
fn pipe_dialog_preselects_the_path_and_shows_the_thickness_when_hollow() {
    let v = defaults_of("solid.pipe", &[a_curve(1)]);
    check_schema("solid.pipe", &v);
    let reg = dialog::registration("solid.pipe").unwrap();
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    let p = f.downcast_ref::<Pipe>().unwrap();
    assert_eq!(p.path, vec![a_curve(1)]);
    assert!(p.chain);
    assert_eq!(p.hollow, None);
    assert_eq!(p.distance, ex("1"));
    assert!(!visible("solid.pipe", "thickness", &v));
    assert!(visible(
        "solid.pipe",
        "thickness",
        &v.clone().with("hollow", FieldValue::Bool(true))
    ));
    // Fusion's three sections, as icons.
    let schema = (reg.schema)();
    let field = schema.fields.iter().find(|f| f.key.0 == "section").unwrap();
    let FieldKind::Choice { options, style } = &field.kind else {
        panic!("a choice")
    };
    assert_eq!(*style, dialog::ChoiceStyle::IconRow);
    let labels: Vec<&str> = options.iter().map(|o| o.label.as_str()).collect();
    assert_eq!(labels, ["Circular", "Square", "Triangular"]);
}

#[test]
fn pipe_dialog_round_trips_hollow_sections_and_distance() {
    let doc = Document::new("rt");
    let reg = dialog::registration("solid.pipe").unwrap();
    let base = defaults_of("solid.pipe", &[a_curve(1)]);
    let v = base
        .clone()
        .with("hollow", FieldValue::Bool(true))
        .with("thickness", FieldValue::expr("0.7 mm"))
        .with("section", FieldValue::Choice("square"))
        .with("distance", FieldValue::expr("0.5"))
        .with("chain", FieldValue::Bool(false))
        .with("operation", FieldValue::Choice("join"));
    let f = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
    assert_eq!(&(reg.read)(f.get(), doc.design()).unwrap(), &v);
    let p = f.downcast_ref::<Pipe>().unwrap();
    assert_eq!(p.hollow, Some(ex("0.7 mm")));
    assert_eq!(p.section, CoilSection::Square);
    assert_eq!(p.distance, ex("0.5"));
    assert_eq!(p.target.op, BodyOp::Join);
    // An inward triangle made by script stays inward through a dialog edit.
    let mut inward = p.clone();
    inward.section = CoilSection::TriangleInternal;
    let shown = (reg.read)(&inward, doc.design()).unwrap();
    assert_eq!(
        shown.get("section"),
        Some(&FieldValue::Choice("triangular_external"))
    );
    let again = (reg.build)(&shown, Some(&inward)).unwrap();
    assert_eq!(
        again.downcast_ref::<Pipe>().unwrap().section,
        CoilSection::TriangleInternal
    );
}

#[test]
fn pipe_data_round_trips_and_lists_its_inputs() {
    let mut p = Pipe::along(
        vec![a_curve(1), a_curve(2)],
        CoilSection::Circular,
        "4 mm",
        OpTarget::default(),
    );
    p.hollow = Some(ex("0.5 mm"));
    let json = serde_json::to_string(&p).unwrap();
    assert_eq!(serde_json::from_str::<Pipe>(&json).unwrap(), p);
    let inputs = p.inputs();
    for r in [a_curve(1), a_curve(2)] {
        assert!(inputs.contains(&Dependency::Entity(r)));
    }
    assert!(inputs.contains(&Dependency::Sketch(SketchId(FeatureId(8)))));
    assert_eq!(p.exprs().len(), 3);
    p.hollow = None;
    assert_eq!(p.exprs().len(), 2);
    assert_eq!(p.clone().exprs_mut().len(), 2);
    // A path still to be picked is valid data (the dialog opens without one).
    p.path.clear();
    p.validate().unwrap();
}

#[cfg(feature = "occt")]
#[path = "solid_coil/occt.rs"]
mod occt;
