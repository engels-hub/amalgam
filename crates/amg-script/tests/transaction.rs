//! SCR-01: `ScriptDoc` undo groups (`with doc.transaction()` in Python) and, with the `occt`
//! feature, solid-body properties through `ops::properties`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use amg_doc::{Command, CreatedId};
use amg_script::host::ScriptDoc;

fn add_param(name: &str, expr: &str) -> Command {
    Command::AddParam {
        name: name.to_owned(),
        expr: expr.to_owned(),
        unit: None,
        comment: String::new(),
    }
}

fn param_names(doc: &ScriptDoc) -> Vec<String> {
    doc.document()
        .design()
        .params()
        .iter()
        .map(|(_, p)| p.name.clone())
        .collect()
}

#[test]
fn a_group_is_one_undo_entry_and_cancel_restores() {
    let mut doc = ScriptDoc::new("t", common::jobs());
    doc.apply("first", vec![add_param("a", "1 mm")]).unwrap();

    let g = doc.begin_group("Script");
    assert!(doc.in_group());
    doc.apply("x", vec![add_param("b", "2 mm")]).unwrap();
    // Visible at once, inside the group.
    assert_eq!(param_names(&doc), ["a", "b"]);
    let inner = doc.begin_group("inner");
    let out = doc
        .apply("y", vec![add_param("c", "b * 2"), add_param("d", "3 mm")])
        .unwrap();
    assert!(matches!(out[0].created[..], [CreatedId::Param(_)]));
    doc.end_group(inner);
    doc.end_group(g);
    assert!(!doc.in_group());
    let history = doc.document().history();
    assert_eq!(history.stack().applied(), 2);
    assert_eq!(history.undo_label(), Some("Script"));
    assert_eq!(history.stack().entries().last().unwrap().commands.len(), 3);
    assert!(doc.undo());
    assert_eq!(param_names(&doc), ["a"]);
    assert!(doc.redo());
    assert_eq!(param_names(&doc), ["a", "b", "c", "d"]);

    // Cancel: back to the start of the group, no entry, no redo.
    let g = doc.begin_group("Failed");
    doc.apply("z", vec![add_param("e", "1 mm")]).unwrap();
    // A refused command inside the group changes nothing and keeps the group usable.
    assert!(doc.apply("bad", vec![add_param("e", "1 mm")]).is_err());
    assert!(doc.cancel_group(g));
    assert_eq!(param_names(&doc), ["a", "b", "c", "d"]);
    let history = doc.document().history();
    assert_eq!(history.stack().applied(), 2);
    assert!(!history.can_redo());
}

/// Solid bodies get exact properties through the kernel (S05 INS-10).
#[cfg(feature = "occt")]
#[test]
fn properties_of_a_solid_box() {
    use amg_doc::FeatureBox;
    use amg_jobs::CancelToken;
    use amg_script::ops::{BodyFilter, properties};

    amg_script::link().unwrap();
    let mut doc = ScriptDoc::new("box", common::jobs());
    let root = doc.document().design().root();
    let data = serde_json::json!({
        "frame": {
            "plane": {"Origin": "XYPlane"},
            "u": {"Inline": "1 mm"}, "v": {"Inline": "2 mm"}, "angle": {"Inline": "0 deg"}
        },
        "size": [{"Inline": "30 mm"}, {"Inline": "20 mm"}, {"Inline": "10 mm"}],
        "centered": false,
        "target": {"op": "NewBody", "participants": []}
    });
    let feature = FeatureBox::from_parts("solid.box", 1, data).unwrap();
    doc.apply("Box", vec![common::add_command(root, feature, "box")])
        .unwrap();
    let rep = properties(&mut doc, &BodyFilter::AllVisible, &CancelToken::new()).unwrap();
    let row = &rep.bodies[0];
    assert_eq!(row.kind, "solid");
    let rel = |a: f64, b: f64| (a - b).abs() / b;
    assert!(rel(row.volume_mm3.unwrap(), 6000.0) < 1e-9, "{row:?}");
    assert!(rel(row.area_mm2, 2200.0) < 1e-9, "{row:?}");
    let c = row.centroid.unwrap();
    assert!(rel(c[0], 16.0) < 1e-9 && rel(c[1], 12.0) < 1e-9 && rel(c[2], 5.0) < 1e-9);
    let (lo, hi) = (row.bbox_min.unwrap(), row.bbox_max.unwrap());
    for (got, want) in lo.iter().chain(&hi).zip([1.0, 2.0, 0.0, 31.0, 22.0, 10.0]) {
        assert!((got - want).abs() < 1e-6, "{lo:?} {hi:?}");
    }
    assert_eq!(row.watertight, Some(true));
}
