//! SOL-27: the surface repair tools `solid.patch`, `solid.stitch`, `solid.unstitch` and
//! `solid.reverse_normal`; one test (or test group) per Done-when item, see the test names.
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

use amg_doc::{
    BodyId, Dependency, Document, EntityRef, Feature, FeatureBox, FeatureId, TopoKind, TopoRef,
};
use amg_features::dialog::{self, DialogInit, FieldValue};
use amg_features::solid::{Patch, PatchContinuity, ReverseNormal, Stitch, Unstitch};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn a_body(n: u64) -> BodyId {
    BodyId {
        origin: FeatureId(n),
        slot: 0,
    }
}

fn a_ref(kind: TopoKind, key: u32) -> TopoRef {
    TopoRef {
        body: a_body(3),
        kind,
        name: amg_doc::naming::TopoName::default(),
        fingerprint: None,
        key,
    }
}

// ---- dialog and data (every build) ------------------------------------------------------------

#[test]
fn the_four_commands_sit_on_the_surface_tab() {
    for (kind, group, title) in [
        ("solid.patch", "create", "Patch"),
        ("solid.stitch", "modify", "Stitch"),
        ("solid.unstitch", "modify", "Unstitch"),
        ("solid.reverse_normal", "modify", "Reverse Surface Normal"),
    ] {
        let reg = dialog::registration(kind).unwrap_or_else(|| panic!("{kind}"));
        assert_eq!(reg.command.workspace, "design");
        assert_eq!(reg.command.tab, "surface", "{kind}");
        assert_eq!(reg.command.group, group, "{kind}");
        assert_eq!((reg.schema)().title, title);
    }
}

#[test]
fn dialogs_fill_from_the_preselection_and_build() {
    let doc = Document::new("defaults");
    let edge = EntityRef::Topo(a_ref(TopoKind::Edge, 1));
    let face = EntityRef::Topo(a_ref(TopoKind::Face, 2));
    let pre = [edge.clone(), face.clone(), EntityRef::Body(a_body(5))];
    let init = DialogInit {
        preselection: &pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    };
    let build = |kind: &str| {
        let reg = dialog::registration(kind).unwrap();
        let v = (reg.defaults)(&init);
        (reg.build)(&v, None).unwrap()
    };
    let p = build("solid.patch");
    let p = p.get().as_any().downcast_ref::<Patch>().unwrap();
    assert_eq!(p.boundary, vec![edge]);
    assert_eq!(p.continuity, PatchContinuity::Connected);
    let s = build("solid.stitch");
    let s = s.get().as_any().downcast_ref::<Stitch>().unwrap();
    assert_eq!(
        s.bodies,
        vec![a_body(3), a_body(5)],
        "the face's body, then the body"
    );
    let u = build("solid.unstitch");
    let u = u.get().as_any().downcast_ref::<Unstitch>().unwrap();
    assert_eq!(u.faces, vec![a_ref(TopoKind::Face, 2)]);
    let r = build("solid.reverse_normal");
    let r = r.get().as_any().downcast_ref::<ReverseNormal>().unwrap();
    assert_eq!(r.faces, vec![a_ref(TopoKind::Face, 2)]);

    // Continuity and merge from the fields.
    let reg = dialog::registration("solid.patch").unwrap();
    let v = (reg.defaults)(&init)
        .with("continuity", FieldValue::Choice("tangent"))
        .with("merge", FieldValue::Bool(true));
    let f = (reg.build)(&v, None).unwrap();
    let p = f.get().as_any().downcast_ref::<Patch>().unwrap();
    assert_eq!(p.continuity, PatchContinuity::Tangent);
    assert!(p.merge);
}

#[test]
fn feature_data_round_trips_and_lists_inputs() {
    let curve = EntityRef::SketchCurve {
        sketch: amg_doc::SketchId(FeatureId(7)),
        curve: amg_doc::stub::SketchEntityKey(4),
    };
    let p = Patch {
        boundary: vec![EntityRef::Topo(a_ref(TopoKind::Edge, 1)), curve.clone()],
        continuity: PatchContinuity::Curvature,
        merge: true,
    };
    let d = p.inputs();
    assert!(d.contains(&Dependency::Body(a_body(3))));
    assert!(d.contains(&Dependency::Sketch(amg_doc::SketchId(FeatureId(7)))));
    assert!(d.contains(&Dependency::Entity(curve)));
    for f in [
        FeatureBox::new(p),
        FeatureBox::new(Stitch::new(vec![a_body(1), a_body(2)], "0.05 mm")),
        FeatureBox::new(Unstitch {
            faces: vec![a_ref(TopoKind::Face, 1)],
        }),
        FeatureBox::new(ReverseNormal {
            faces: vec![a_ref(TopoKind::Face, 1)],
        }),
    ] {
        let json = serde_json::to_string(&f).unwrap();
        let back: FeatureBox = serde_json::from_str(&json).unwrap();
        assert_eq!(back, f, "{json}");
        f.validate().unwrap();
    }
    let s = Stitch::new(vec![a_body(1)], "0.05 mm");
    assert_eq!(s.exprs().len(), 1, "the tolerance");
}

#[cfg(feature = "occt")]
#[path = "solid_surface/occt.rs"]
mod occt;
