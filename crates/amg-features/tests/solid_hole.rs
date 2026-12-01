//! SOL-12: `solid.hole` (placements, hole types, tap types, drill point, extents, cosmetic and
//! modelled threads, print clearance) and the ISO metric standards table. One test (or test
//! group) per Done-when item, see the test names (`dwN_`). Geometry needs the `occt` feature
//! (AMG_OCCT_DIR); the table, dialog and data tests run everywhere.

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
    BodyId, Dependency, Dim, Document, EntityRef, Expr, ExprSrc, Feature, FeatureBox, FeatureId,
    SketchId, TopoKind, TopoName, TopoRef,
};
use amg_features::construct::{OriginEntity, RefInput};
use amg_features::dialog::{self, DialogInit, FieldKind, FieldValue, FieldValues};
use amg_features::solid::standards::{self, ThreadStandard, iso68_derived, rows};
use amg_features::solid::{
    DrillPoint, Extent, Fit, Hole, HolePlacement, HoleType, TapType, ThreadSize,
};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

// ---- Done-when 3: the ISO metric table -------------------------------------------------------

/// ISO 261 sizes (first and second choice, M1.6–M64; M2.2 has no ISO 273 clearance hole) with
/// the coarse pitch and the fine pitches.
const ISO261: &[(f64, f64, &[f64])] = &[
    (1.6, 0.35, &[0.2]),
    (1.8, 0.35, &[0.2]),
    (2.0, 0.4, &[0.25]),
    (2.5, 0.45, &[0.35]),
    (3.0, 0.5, &[0.35]),
    (3.5, 0.6, &[0.35]),
    (4.0, 0.7, &[0.5]),
    (4.5, 0.75, &[0.5]),
    (5.0, 0.8, &[0.5]),
    (6.0, 1.0, &[0.75]),
    (7.0, 1.0, &[0.75]),
    (8.0, 1.25, &[1.0, 0.75]),
    (10.0, 1.5, &[1.25, 1.0, 0.75]),
    (12.0, 1.75, &[1.5, 1.25, 1.0]),
    (14.0, 2.0, &[1.5, 1.25, 1.0]),
    (16.0, 2.0, &[1.5, 1.0]),
    (18.0, 2.5, &[2.0, 1.5, 1.0]),
    (20.0, 2.5, &[2.0, 1.5, 1.0]),
    (22.0, 2.5, &[2.0, 1.5, 1.0]),
    (24.0, 3.0, &[2.0, 1.5, 1.0]),
    (27.0, 3.0, &[2.0, 1.5, 1.0]),
    (30.0, 3.5, &[3.0, 2.0, 1.5, 1.0]),
    (33.0, 3.5, &[3.0, 2.0, 1.5]),
    (36.0, 4.0, &[3.0, 2.0, 1.5]),
    (39.0, 4.0, &[3.0, 2.0, 1.5]),
    (42.0, 4.5, &[4.0, 3.0, 2.0, 1.5]),
    (45.0, 4.5, &[4.0, 3.0, 2.0, 1.5]),
    (48.0, 5.0, &[4.0, 3.0, 2.0, 1.5]),
    (52.0, 5.0, &[4.0, 3.0, 2.0, 1.5]),
    (56.0, 5.5, &[4.0, 3.0, 2.0, 1.5]),
    (60.0, 5.5, &[4.0, 3.0, 2.0, 1.5]),
    (64.0, 6.0, &[4.0, 3.0, 2.0, 1.5]),
];

/// ISO 273 clearance holes (fine, medium, coarse) by nominal size.
const ISO273: &[(f64, [f64; 3])] = &[
    (1.6, [1.7, 1.8, 2.0]),
    (1.8, [2.0, 2.1, 2.2]),
    (2.0, [2.2, 2.4, 2.6]),
    (2.5, [2.7, 2.9, 3.1]),
    (3.0, [3.2, 3.4, 3.6]),
    (3.5, [3.7, 3.9, 4.2]),
    (4.0, [4.3, 4.5, 4.8]),
    (4.5, [4.8, 5.0, 5.3]),
    (5.0, [5.3, 5.5, 5.8]),
    (6.0, [6.4, 6.6, 7.0]),
    (7.0, [7.4, 7.6, 8.0]),
    (8.0, [8.4, 9.0, 10.0]),
    (10.0, [10.5, 11.0, 12.0]),
    (12.0, [13.0, 13.5, 14.5]),
    (14.0, [15.0, 15.5, 16.5]),
    (16.0, [17.0, 17.5, 18.5]),
    (18.0, [19.0, 20.0, 21.0]),
    (20.0, [21.0, 22.0, 24.0]),
    (22.0, [23.0, 24.0, 26.0]),
    (24.0, [25.0, 26.0, 28.0]),
    (27.0, [28.0, 30.0, 32.0]),
    (30.0, [31.0, 33.0, 35.0]),
    (33.0, [34.0, 36.0, 38.0]),
    (36.0, [37.0, 39.0, 42.0]),
    (39.0, [40.0, 42.0, 45.0]),
    (42.0, [43.0, 45.0, 48.0]),
    (45.0, [46.0, 48.0, 52.0]),
    (48.0, [50.0, 52.0, 56.0]),
    (52.0, [54.0, 56.0, 62.0]),
    (56.0, [58.0, 62.0, 66.0]),
    (60.0, [62.0, 66.0, 70.0]),
    (64.0, [66.0, 70.0, 74.0]),
];

/// Coarse tap drills, ISO 2306 / DIN 336 chart (6H).
const TAP_DRILLS: &[(f64, f64)] = &[
    (1.6, 1.25),
    (1.8, 1.45),
    (2.0, 1.6),
    (2.5, 2.05),
    (3.0, 2.5),
    (3.5, 2.9),
    (4.0, 3.3),
    (4.5, 3.7),
    (5.0, 4.2),
    (6.0, 5.0),
    (7.0, 6.0),
    (8.0, 6.8),
    (10.0, 8.5),
    (12.0, 10.2),
    (14.0, 12.0),
    (16.0, 14.0),
    (18.0, 15.5),
    (20.0, 17.5),
    (22.0, 19.5),
    (24.0, 21.0),
    (27.0, 24.0),
    (30.0, 26.5),
    (33.0, 29.5),
    (36.0, 32.0),
    (39.0, 35.0),
    (42.0, 37.5),
    (45.0, 40.5),
    (48.0, 43.0),
    (52.0, 47.0),
    (56.0, 50.5),
    (60.0, 54.5),
    (64.0, 58.0),
];

fn designation(d: f64, p: f64) -> String {
    format!("M{d}x{p}")
}

#[test]
fn dw3_the_table_covers_iso_261_m1_6_to_m64_coarse_and_fine() {
    let coarse = rows(ThreadStandard::IsoMetricCoarse);
    let fine = rows(ThreadStandard::IsoMetricFine);
    let want_coarse: Vec<String> = ISO261.iter().map(|(d, p, _)| designation(*d, *p)).collect();
    let got_coarse: Vec<&str> = coarse.iter().map(|r| r.designation).collect();
    assert_eq!(got_coarse, want_coarse);
    let want_fine: Vec<String> = ISO261
        .iter()
        .flat_map(|(d, _, fs)| fs.iter().map(move |p| designation(*d, *p)))
        .collect();
    let got_fine: Vec<&str> = fine.iter().map(|r| r.designation).collect();
    assert_eq!(got_fine, want_fine);
    assert_eq!(coarse.first().unwrap().nominal, 1.6);
    assert_eq!(coarse.last().unwrap().nominal, 64.0);
    // The coarse pitches agree with the kernel's ISO 261 list (BREP-11).
    for r in coarse {
        assert_eq!(amg_brep::thread::iso_coarse_pitch(r.nominal), Some(r.pitch));
    }
    println!(
        "SOL-12 table: {} coarse + {} fine rows",
        coarse.len(),
        fine.len()
    );
}

#[test]
fn dw3_derived_diameters_recompute_from_iso_68_1() {
    let mut worst = 0.0_f64;
    for std in [
        ThreadStandard::IsoMetricCoarse,
        ThreadStandard::IsoMetricFine,
    ] {
        for r in rows(std) {
            let (d1, d2, d3) = iso68_derived(r.nominal, r.pitch);
            for (got, want, what) in [
                (r.minor_internal, d1, "D1"),
                (r.pitch_diameter, d2, "D2"),
                (r.minor_external, d3, "d3"),
            ] {
                let e = (got - want).abs();
                worst = worst.max(e);
                assert!(e <= 1e-3, "{} {what}: {got} vs {want}", r.designation);
            }
        }
    }
    // The kernel's ISO 68-1 profile is the same formula.
    let m6 = amg_brep::thread::Iso68 {
        major: 6.0,
        pitch: 1.0,
    };
    assert!((m6.minor() - iso68_derived(6.0, 1.0).0).abs() < 1e-12);
    println!("SOL-12 table: worst D1/D2/d3 deviation from ISO 68-1 {worst:.2e} mm");
}

#[test]
fn dw3_tap_drills_and_clearance_holes_match_the_source_tables() {
    for r in rows(ThreadStandard::IsoMetricCoarse) {
        let tap = TAP_DRILLS.iter().find(|(d, _)| *d == r.nominal).unwrap().1;
        assert_eq!(r.tap_drill, tap, "{} tap drill", r.designation);
    }
    for std in [
        ThreadStandard::IsoMetricCoarse,
        ThreadStandard::IsoMetricFine,
    ] {
        for r in rows(std) {
            let cl = ISO273.iter().find(|(d, _)| *d == r.nominal).unwrap().1;
            assert_eq!(r.clearance, cl, "{} clearance", r.designation);
            // A tap drill is between the nut's minor and pitch diameters and within one drill
            // step (0.05 mm) of d − P.
            assert!(
                r.tap_drill >= r.minor_internal && r.tap_drill <= r.pitch_diameter,
                "{}",
                r.designation
            );
            assert!(
                (r.tap_drill - (r.nominal - r.pitch)).abs() <= 0.05 + 1e-9,
                "{}",
                r.designation
            );
            assert!(r.clearance[0] > r.nominal && r.clearance[0] < r.clearance[2]);
        }
    }
    // Fine tap drills are d − P (ISO 2306).
    for r in rows(ThreadStandard::IsoMetricFine) {
        assert!(
            (r.tap_drill - (r.nominal - r.pitch)).abs() < 1e-9,
            "{}",
            r.designation
        );
    }
    let m6 = standards::lookup(&ThreadSize::iso("M6x1")).unwrap();
    assert_eq!(m6.counterbore, Some((11.0, 6.4)));
    let (d, a) = m6.countersink.unwrap();
    assert_eq!(d, 13.44);
    assert!((a - 90f64.to_radians()).abs() < 1e-12);
}

// ---- data, validation, dialog ------------------------------------------------------------------

fn sketch_points(sketch: u64, keys: &[u64]) -> HolePlacement {
    HolePlacement::SketchPoints {
        sketch: SketchId(FeatureId(sketch)),
        points: keys.iter().map(|k| SketchEntityKey(*k)).collect(),
    }
}

fn topo(origin: u64, kind: TopoKind, key: u32) -> TopoRef {
    TopoRef {
        body: BodyId {
            origin: FeatureId(origin),
            slot: 0,
        },
        kind,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key,
    }
}

/// One hole of every placement, entry, tap type, drill point and extent.
fn variants() -> Vec<Hole> {
    let base = Hole::simple(
        SketchId(FeatureId(3)),
        vec![SketchEntityKey(1)],
        "5 mm",
        "10 mm",
    );
    let mut v = vec![base.clone()];
    let mut h = base.clone();
    h.placement = HolePlacement::OnFace {
        face: topo(2, TopoKind::Face, 1),
        refs: [
            (topo(2, TopoKind::Edge, 2), ex("8 mm")),
            (topo(2, TopoKind::Edge, 3), ex("12 mm")),
        ],
    };
    h.hole = HoleType::Counterbore {
        diameter: ex("11 mm"),
        depth: ex("6.4 mm"),
    };
    h.tap = TapType::Clearance {
        size: ThreadSize::iso("M6x1"),
        fit: Fit::Loose,
    };
    h.drill_point = DrillPoint::Flat;
    h.extent = Extent::All;
    v.push(h);
    let mut h = base.clone();
    h.placement = HolePlacement::AtPoint {
        point: RefInput::Ref(EntityRef::Topo(topo(2, TopoKind::Vertex, 4))),
        dir: Some(RefInput::Origin(OriginEntity::ZAxis)),
    };
    h.hole = HoleType::Countersink {
        diameter: ex("13.44 mm"),
        angle: ex("90 deg"),
    };
    h.tap = TapType::Tapped {
        size: ThreadSize::iso("M8x1"),
        modeled: true,
        thread_depth: Some(ex("8 mm")),
    };
    h.extent = Extent::ToObject {
        target: EntityRef::Body(BodyId {
            origin: FeatureId(2),
            slot: 0,
        }),
        offset: ex("1 mm"),
        extend: false,
    };
    h.flip = true;
    h.clearance = ex("0.2 mm");
    h.participants = vec![BodyId {
        origin: FeatureId(2),
        slot: 0,
    }];
    v.push(h);
    let mut h = base;
    h.tap = TapType::TaperTapped {
        size: ThreadSize::iso("M10x1.5"),
    };
    h.placement = HolePlacement::AtPoint {
        point: RefInput::Ref(EntityRef::SketchPoint {
            sketch: SketchId(FeatureId(3)),
            point: SketchEntityKey(2),
        }),
        dir: None,
    };
    v.push(h);
    v
}

#[test]
fn holes_serialize_round_trip_and_list_their_inputs_and_exprs() {
    for h in variants() {
        let json = serde_json::to_string(&h).unwrap();
        let back: Hole = serde_json::from_str(&json).unwrap();
        assert_eq!(back, h);
        h.validate().unwrap();
        // Every expression with its dimension; the clearance is always one (parameter-driven).
        let mut m = h.clone();
        let dims: Vec<Dim> = m.exprs_mut().into_iter().map(|(_, d)| d).collect();
        assert_eq!(dims.len(), h.exprs().len());
        assert!(h.exprs().contains(&&h.clearance));
    }
    let v = variants();
    // Sketch placement depends on the sketch, not on each point.
    assert!(
        v[0].inputs()
            .contains(&Dependency::Sketch(SketchId(FeatureId(3))))
    );
    assert!(
        !v[0]
            .inputs()
            .iter()
            .any(|d| matches!(d, Dependency::Entity(EntityRef::SketchPoint { .. })))
    );
    assert_eq!(
        v[1].inputs()
            .iter()
            .filter(|d| matches!(d, Dependency::Entity(EntityRef::Topo(_))))
            .count(),
        3
    );
    assert!(v[2].inputs().contains(&Dependency::Body(BodyId {
        origin: FeatureId(2),
        slot: 0
    })));
    assert_eq!(v[0].context_reads(), Some(amg_doc::ContextBodies::Context));
}

#[test]
fn validate_rejects_unknown_threads_and_a_full_extent() {
    let mut h = variants()[1].clone();
    h.tap = TapType::Clearance {
        size: ThreadSize::iso("M9x1"),
        fit: Fit::Normal,
    };
    assert!(h.validate().unwrap_err().to_string().contains("M9x1"));
    let mut h = variants()[0].clone();
    h.extent = Extent::Full;
    assert!(h.validate().is_err());
}

fn values(preselection: &[EntityRef]) -> FieldValues {
    let doc = Document::new("dialog");
    let reg = dialog::registration("solid.hole").unwrap();
    (reg.defaults)(&DialogInit {
        design: doc.design(),
        evaluated: doc.evaluated(),
        preselection,
    })
}

#[test]
fn the_dialog_is_fusion_style_with_icon_rows_and_unique_labels() {
    let reg = dialog::registration("solid.hole").unwrap();
    let schema = (reg.schema)();
    assert_eq!(schema.title, "Hole");
    assert_eq!(
        (reg.command.workspace, reg.command.tab, reg.command.group),
        ("design", "solid", "create")
    );
    assert_eq!(reg.command.shortcut, Some("H"));
    let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
    let mut sorted = labels.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), labels.len(), "unique field labels");
    for f in &schema.fields {
        if let FieldKind::Choice { options, style } = &f.kind {
            for o in options {
                assert!(!labels.contains(&o.label.as_str()), "{}", o.label);
            }
            // Placement, hole type, tap type and drill point are icon rows with an icon each.
            if ["placement", "hole_type", "tap", "drill_point"].contains(&f.key.0) {
                assert_eq!(*style, dialog::ChoiceStyle::IconRow, "{}", f.key.0);
                assert!(options.iter().all(|o| o.icon_svg.is_some()), "{}", f.key.0);
            }
        }
    }
    for want in [
        "Placement",
        "Sketch points",
        "Extents",
        "Depth",
        "Flip direction",
        "Hole type",
        "Hole tap type",
        "Drill point",
        "Drill point angle",
        "Thread type",
        "Size",
        "Class",
        "Modeled",
        "Print clearance",
        "Objects to cut",
    ] {
        assert!(labels.contains(&want), "{want}");
    }
    // Conditional fields.
    let v = values(&[]);
    let shown = |key: &str, v: &FieldValues| {
        let f = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        f.visible_if.as_ref().is_none_or(|c| c.holds(v))
    };
    assert!(shown("points", &v) && shown("diameter", &v) && shown("drill_angle", &v));
    assert!(!shown("size", &v) && !shown("cbore_diameter", &v) && !shown("face", &v));
    let tapped = v.clone().with("tap", FieldValue::Choice("tapped"));
    assert!(shown("size", &tapped) && shown("class", &tapped) && shown("modeled", &tapped));
    assert!(
        !shown("diameter", &tapped) && !shown("fit", &tapped) && !shown("thread_depth", &tapped)
    );
    let partial = tapped.clone().with("full_thread", FieldValue::Bool(false));
    assert!(shown("thread_depth", &partial));
    let fine = tapped.with("thread_type", FieldValue::Choice("fine"));
    assert!(shown("size_fine", &fine) && !shown("size", &fine));
    let cl = v.clone().with("tap", FieldValue::Choice("clearance"));
    assert!(shown("fit", &cl) && !shown("class", &cl));
    let cb = v
        .clone()
        .with("hole_type", FieldValue::Choice("counterbore"));
    assert!(shown("cbore_diameter", &cb) && shown("cbore_depth", &cb));
    let face = v.with("placement", FieldValue::Choice("face"));
    assert!(shown("face", &face) && shown("ref2", &face) && !shown("points", &face));
}

#[test]
fn the_defaults_take_preselected_sketch_points() {
    let p = EntityRef::SketchPoint {
        sketch: SketchId(FeatureId(4)),
        point: SketchEntityKey(7),
    };
    let v = values(&[p.clone(), EntityRef::Body(body0(FeatureId(2)))]);
    assert_eq!(v.selection("points").unwrap(), std::slice::from_ref(&p));
    let reg = dialog::registration("solid.hole").unwrap();
    let f = (reg.build)(&v, None).unwrap();
    let h = f.downcast_ref::<Hole>().unwrap();
    assert_eq!(h.placement, sketch_points(4, &[7]));
    assert_eq!(
        h.tap,
        TapType::Simple {
            diameter: ex("5 mm")
        }
    );
    assert_eq!(h.drill_point, DrillPoint::Angle(ex("118 deg")));
    assert_eq!(h.extent, Extent::Distance(ex("10 mm")));
    assert_eq!(h.clearance, ex("0 mm"));
    // No points: OK stays disabled through the selection minimum; build still gives data.
    let v = values(&[]);
    assert!((reg.build)(&v, None).is_ok());
}

#[test]
fn every_variant_round_trips_through_the_dialog() {
    let doc = Document::new("dialog");
    let reg = dialog::registration("solid.hole").unwrap();
    for h in variants() {
        let v = (reg.read)(&h, doc.design()).unwrap();
        let back = (reg.build)(&v, Some(&h)).unwrap();
        assert_eq!(back.downcast_ref::<Hole>().unwrap(), &h);
    }
    // A thread from the fine table and a partial tap depth.
    let mut h = variants()[0].clone();
    h.tap = TapType::Tapped {
        size: ThreadSize {
            standard: ThreadStandard::IsoMetricFine,
            designation: "M10x1.25".into(),
            class: "5H".into(),
        },
        modeled: false,
        thread_depth: None,
    };
    let v = (reg.read)(&h, doc.design()).unwrap();
    assert_eq!(v.choice("size_fine", "").unwrap(), "M10x1.25");
    let back = (reg.build)(&v, None).unwrap();
    assert_eq!(back.downcast_ref::<Hole>().unwrap(), &h);
}

#[test]
fn points_of_two_sketches_are_refused() {
    let reg = dialog::registration("solid.hole").unwrap();
    let v = values(&[]).with(
        "points",
        FieldValue::Selection(vec![
            EntityRef::SketchPoint {
                sketch: SketchId(FeatureId(4)),
                point: SketchEntityKey(1),
            },
            EntityRef::SketchPoint {
                sketch: SketchId(FeatureId(5)),
                point: SketchEntityKey(1),
            },
        ]),
    );
    let errs = (reg.build)(&v, None).unwrap_err();
    assert!(errs.0.iter().any(|(k, _)| k.0 == "points"));
}

#[test]
fn the_hole_is_registered_as_a_patternable_tool() {
    let h: FeatureBox = FeatureBox::new(variants()[0].clone());
    assert_eq!(h.kind(), "solid.hole");
    amg_features::solid::link();
    assert!(
        inventory::iter::<amg_features::solid::ToolRegistration>
            .into_iter()
            .any(|r| r.kind == "solid.hole")
    );
}

#[cfg(feature = "occt")]
#[path = "solid_hole/occt.rs"]
mod occt;
