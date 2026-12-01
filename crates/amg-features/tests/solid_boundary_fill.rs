//! SOL-14: `solid.boundary_fill` (tools: bodies, faces, planes; cells from one split of all
//! tools; cells selected by fingerprint and bounding tools; body operation; remove tools). One
//! test (or test group) per Done-when item, see the test names. Geometry needs the `occt`
//! feature (AMG_OCCT_DIR); the dialog and data tests run everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::{BodyId, Dependency, Document, EntityRef, Feature, FeatureBox, FeatureId};
use amg_features::construct::{OriginEntity, RefInput};
use amg_features::dialog::{self, DialogInit, FieldKind, FieldValue};
use amg_features::solid::{BodyOp, BoundaryFill, OpTarget};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn body(origin: u64) -> BodyId {
    BodyId {
        origin: FeatureId(origin),
        slot: 0,
    }
}

// ---- dialog and data (every build) ------------------------------------------------------------

#[test]
fn the_dialog_is_fusion_style_and_round_trips() {
    let reg = dialog::registration("solid.boundary_fill").unwrap();
    let schema = (reg.schema)();
    assert_eq!(schema.title, "Boundary Fill");
    let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
    assert_eq!(
        labels,
        [
            "Tools",
            "Cell selection",
            "Remove tools",
            "Operation",
            "Objects"
        ]
    );
    assert!(matches!(
        schema.fields[0].kind,
        FieldKind::Selection { min: 1, .. }
    ));
    let list = dialog::check_list("solid.boundary_fill").unwrap();
    assert_eq!(list.title, "Cells");
    assert_eq!(list.field, "cells");
    assert_eq!(list.inputs, ["tools"]);
    assert_eq!(reg.command.tab, "solid");
    assert_eq!(reg.command.group, "create");

    let doc = Document::new("sol14");
    let pre = [
        EntityRef::Body(body(3)),
        EntityRef::Origin(OriginEntity::XYPlane),
    ];
    let v = (reg.defaults)(&DialogInit {
        preselection: &pre,
        design: doc.design(),
        evaluated: doc.evaluated(),
    });
    assert_eq!(v.get("remove_tools"), Some(&FieldValue::Bool(true)));
    let f = (reg.build)(&v, None).unwrap();
    let b = f.get().as_any().downcast_ref::<BoundaryFill>().unwrap();
    assert_eq!(
        b.tools,
        vec![
            RefInput::Ref(EntityRef::Body(body(3))),
            RefInput::Origin(OriginEntity::XYPlane)
        ]
    );
    assert!(b.cells.is_empty());
    assert_eq!((reg.read)(f.get(), doc.design()).unwrap(), v);
}

#[test]
fn inputs_validate_and_json() {
    let f = BoundaryFill::new(
        vec![
            RefInput::Ref(EntityRef::Body(body(1))),
            RefInput::Origin(OriginEntity::YZPlane),
        ],
        Vec::new(),
        OpTarget {
            op: BodyOp::Cut,
            participants: vec![body(2)],
        },
    );
    assert_eq!(
        f.inputs(),
        vec![Dependency::Body(body(1)), Dependency::Body(body(2))]
    );
    assert!(f.validate().is_ok(), "an empty pick fails in compute");
    let fb = FeatureBox::new(f);
    assert_eq!(fb.get().kind(), "solid.boundary_fill");
    let back: FeatureBox = serde_json::from_str(&serde_json::to_string(&fb).unwrap()).unwrap();
    assert_eq!(back, fb);
}

#[cfg(feature = "occt")]
#[path = "solid_boundary_fill/occt.rs"]
mod occt;
