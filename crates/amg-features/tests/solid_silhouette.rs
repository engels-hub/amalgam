//! SOL-22: `solid.silhouette_split` (R-S04-4): faces split along the silhouette for a view
//! direction, optionally the body split; one test per Done-when item (`dw1_*` sphere, `dw2_*`
//! cylinder and body split, `dw3_*` B-spline face), plus the failures, the picked-face subset and
//! the dialog. Geometry needs the `occt` feature (AMG_OCCT_DIR); the dialog and data tests run
//! everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use amg_doc::{BodyId, Document, EntityRef, FeatureId};
use amg_features::construct::{OriginEntity, RefInput};
use amg_features::dialog::{self, DialogInit};
use amg_features::solid::SilhouetteSplit;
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
fn the_dialog_registers_and_round_trips_with_a_preselected_body() {
    let doc = Document::new("sol22");
    for pre in [vec![], vec![EntityRef::Body(body(3))]] {
        let init = DialogInit {
            preselection: &pre,
            design: doc.design(),
            evaluated: doc.evaluated(),
        };
        let reg = dialog::registration("solid.silhouette_split").unwrap();
        let v = (reg.defaults)(&init);
        let f = (reg.build)(&v, None).unwrap();
        f.validate().unwrap();
        assert_eq!((reg.read)(f.get(), doc.design()).unwrap(), v);
        let s = f.get().as_any().downcast_ref::<SilhouetteSplit>().unwrap();
        assert_eq!(s.body, pre.first().map(|_| body(3)));
        assert_eq!(s.view, RefInput::Origin(OriginEntity::XYPlane));
        assert!(!s.split_body);
        assert_eq!(reg.command.group, "modify");
        let schema = (reg.schema)();
        assert_eq!(schema.title, "Silhouette Split");
        let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
        assert_eq!(
            labels,
            [
                "Target body",
                "View direction",
                "Direction reference",
                "Split body"
            ]
        );
        // The direction pick only shows for "Selected direction".
        for field in &schema.fields {
            if let Some(c) = &field.visible_if {
                assert!(!c.holds(&v), "`{}` is hidden by default", field.label);
            }
        }
    }
}

#[cfg(feature = "occt")]
#[path = "solid_silhouette/occt.rs"]
mod occt;
