//! SOL-25: `solid.thread` (cosmetic and modeled threads on cylindrical faces, full length or
//! length + offset, handedness, print clearance) and the UNC/UNF tables. One test (or group) per
//! Done-when item, see the test names (`dwN_`). Geometry needs the `occt` feature
//! (AMG_OCCT_DIR); the table, dialog and data tests run everywhere.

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
    BodyId, Document, EntityRef, Expr, ExprSrc, Feature, FeatureBox, FeatureId, TopoKind, TopoName,
    TopoRef,
};
use amg_features::dialog::{self, DialogInit, FieldValue, FieldValues};
use amg_features::solid::standards::{
    self, MM_PER_INCH, ThreadStandard, iso68_derived, rows, unr_minor,
};
use amg_features::solid::{Thread, ThreadSize};
#[allow(unused_imports, reason = "the occt tests use it through `super::*`")]
use solid_common::*;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

// ---- Done-when 3 (tables): UNC / UNF ----------------------------------------------------------

/// ASME B1.1 UNC and UNF: (designation stem, nominal in, threads per inch).
const UNC: &[(&str, f64, f64)] = &[
    ("#1-64", 0.073, 64.0),
    ("#2-56", 0.086, 56.0),
    ("#3-48", 0.099, 48.0),
    ("#4-40", 0.112, 40.0),
    ("#5-40", 0.125, 40.0),
    ("#6-32", 0.138, 32.0),
    ("#8-32", 0.164, 32.0),
    ("#10-24", 0.190, 24.0),
    ("#12-24", 0.216, 24.0),
    ("1/4-20", 0.25, 20.0),
    ("5/16-18", 0.3125, 18.0),
    ("3/8-16", 0.375, 16.0),
    ("7/16-14", 0.4375, 14.0),
    ("1/2-13", 0.5, 13.0),
    ("9/16-12", 0.5625, 12.0),
    ("5/8-11", 0.625, 11.0),
    ("3/4-10", 0.75, 10.0),
    ("7/8-9", 0.875, 9.0),
    ("1-8", 1.0, 8.0),
    ("1 1/8-7", 1.125, 7.0),
    ("1 1/4-7", 1.25, 7.0),
    ("1 3/8-6", 1.375, 6.0),
    ("1 1/2-6", 1.5, 6.0),
    ("1 3/4-5", 1.75, 5.0),
    ("2-4.5", 2.0, 4.5),
];

const UNF: &[(&str, f64, f64)] = &[
    ("#0-80", 0.060, 80.0),
    ("#1-72", 0.073, 72.0),
    ("#2-64", 0.086, 64.0),
    ("#3-56", 0.099, 56.0),
    ("#4-48", 0.112, 48.0),
    ("#5-44", 0.125, 44.0),
    ("#6-40", 0.138, 40.0),
    ("#8-36", 0.164, 36.0),
    ("#10-32", 0.190, 32.0),
    ("#12-28", 0.216, 28.0),
    ("1/4-28", 0.25, 28.0),
    ("5/16-24", 0.3125, 24.0),
    ("3/8-24", 0.375, 24.0),
    ("7/16-20", 0.4375, 20.0),
    ("1/2-20", 0.5, 20.0),
    ("9/16-18", 0.5625, 18.0),
    ("5/8-18", 0.625, 18.0),
    ("3/4-16", 0.75, 16.0),
    ("7/8-14", 0.875, 14.0),
    ("1-12", 1.0, 12.0),
    ("1 1/8-12", 1.125, 12.0),
    ("1 1/4-12", 1.25, 12.0),
    ("1 3/8-12", 1.375, 12.0),
    ("1 1/2-12", 1.5, 12.0),
];

#[test]
fn dw3_unified_tables_cover_asme_b1_1_unc_and_unf() {
    for (std, want, suffix) in [
        (ThreadStandard::Unc, UNC, "UNC"),
        (ThreadStandard::Unf, UNF, "UNF"),
    ] {
        let got = rows(std);
        assert_eq!(got.len(), want.len(), "{suffix}");
        for (r, (stem, d_in, tpi)) in got.iter().zip(want) {
            assert_eq!(r.designation, format!("{stem} {suffix}"));
            assert!(
                (r.nominal - d_in * MM_PER_INCH).abs() < 1e-12,
                "{}",
                r.designation
            );
            assert!(
                (r.pitch - MM_PER_INCH / tpi).abs() < 1e-12,
                "{}",
                r.designation
            );
            // Numbered sizes: d = 0.060 + 0.013 N in.
            if let Some(n) = stem.strip_prefix('#') {
                let n: f64 = n.split('-').next().unwrap().parse().unwrap();
                assert!((d_in - (0.060 + 0.013 * n)).abs() < 1e-12, "{stem}");
            }
        }
        assert!(
            ThreadSize::find(
                &format!("1/4-{} {suffix}", if suffix == "UNC" { 20 } else { 28 }),
                true
            )
            .is_some_and(|s| s.standard == std && s.class == "2B")
        );
    }
}

/// The derived columns are the ISO 68-1 basic profile (ASME B1.1 has the same 60° form) and the
/// UNR minor diameter; the tap drill lies between D1 and the pitch diameter (75 % thread charts
/// drill a little over D1); the clearance holes grow close < normal < loose, all over d.
#[test]
fn dw3_unified_derived_columns_tap_drills_and_clearances() {
    for std in [ThreadStandard::Unc, ThreadStandard::Unf] {
        for r in rows(std) {
            let (d1, d2, _) = iso68_derived(r.nominal, r.pitch);
            assert!((r.minor_internal - d1).abs() < 1e-12, "{}", r.designation);
            assert!((r.pitch_diameter - d2).abs() < 1e-12, "{}", r.designation);
            assert!(
                (r.minor_external - unr_minor(r.nominal, r.pitch)).abs() < 1e-12,
                "{}",
                r.designation
            );
            assert!(
                (r.nominal - r.minor_external - 1.190_785 * r.pitch).abs() < 1e-5,
                "{}",
                r.designation
            );
            assert!(
                r.tap_drill > r.minor_internal && r.tap_drill < r.pitch_diameter,
                "{}: tap {} not in ({}, {})",
                r.designation,
                r.tap_drill,
                r.minor_internal,
                r.pitch_diameter
            );
            let [c, n, l] = r.clearance;
            assert!(r.nominal < c && c < n && n < l, "{}", r.designation);
            if let Some((d, h)) = r.counterbore {
                assert!(d > l && (h - r.nominal).abs() < 1e-9, "{}", r.designation);
            }
        }
    }
    // ¼-20 UNC: the published basic sizes (in): D2 0.2175, D1 0.1959.
    let q = standards::lookup(&ThreadSize::find("1/4-20 UNC", true).unwrap()).unwrap();
    assert!((q.pitch_diameter / MM_PER_INCH - 0.2175).abs() < 5e-5);
    assert!((q.minor_internal / MM_PER_INCH - 0.1959).abs() < 5e-5);
    assert!((q.tap_drill / MM_PER_INCH - 0.201).abs() < 1e-12);
}

// ---- Done-when 2 (data): size inference ------------------------------------------------------

#[test]
fn dw2_sizes_are_inferred_from_the_diameter() {
    let d = |x: f64, internal: bool, s: Option<ThreadStandard>| {
        standards::infer(x, internal, s).map(|s| s.designation)
    };
    assert_eq!(d(6.0, false, None).as_deref(), Some("M6x1"));
    assert_eq!(d(3.0, false, None).as_deref(), Some("M3x0.5"));
    assert_eq!(d(20.0, false, None).as_deref(), Some("M20x2.5"));
    assert_eq!(d(6.35, false, None).as_deref(), Some("1/4-20 UNC"));
    assert_eq!(
        d(6.35, false, Some(ThreadStandard::Unf)).as_deref(),
        Some("1/4-28 UNF")
    );
    assert_eq!(
        d(8.0, false, Some(ThreadStandard::IsoMetricFine)).as_deref(),
        Some("M8x1")
    );
    // A hole: the tap drill or the minor diameter.
    assert_eq!(d(5.0, true, None).as_deref(), Some("M6x1"));
    assert_eq!(d(4.917, true, None).as_deref(), Some("M6x1"));
    assert_eq!(d(8.5, true, None).as_deref(), Some("M10x1.5"));
    // A ¼-20 tap drill hole also fits M6 (ISO coarse wins the tie), so pick the series.
    assert_eq!(d(0.201 * MM_PER_INCH, true, None).as_deref(), Some("M6x1"));
    assert_eq!(
        d(0.201 * MM_PER_INCH, true, Some(ThreadStandard::Unc)).as_deref(),
        Some("1/4-20 UNC")
    );
    // Nothing near.
    assert_eq!(d(500.0, false, None), None);
}

// ---- data, validation, dialog ----------------------------------------------------------------

fn face_ref(key: u32) -> TopoRef {
    TopoRef {
        body: BodyId {
            origin: FeatureId(2),
            slot: 0,
        },
        kind: TopoKind::Face,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key,
    }
}

fn variants() -> Vec<Thread> {
    let mut v = vec![Thread::new(vec![face_ref(1)])];
    let mut t = Thread::new(vec![face_ref(1), face_ref(2)]).modeled();
    t.size = Some(ThreadSize::find("1/4-20 UNC", false).unwrap());
    t.full_length = false;
    t.length = ex("8 mm");
    t.offset = ex("2 mm");
    t.right_handed = false;
    t.clearance = ex("0.2 mm");
    t.flip = true;
    v.push(t);
    let mut t = Thread::new(vec![face_ref(3)]);
    t.standard = Some(ThreadStandard::IsoMetricFine);
    v.push(t);
    let mut t = Thread::new(vec![face_ref(3)]).modeled();
    t.size = Some(ThreadSize {
        standard: ThreadStandard::IsoMetricCoarse,
        designation: "M10x1.5".into(),
        class: "4g".into(),
    });
    v.push(t);
    v
}

#[test]
fn threads_round_trip_through_serde_and_list_their_inputs() {
    for t in variants() {
        let text = serde_json::to_string(&t).unwrap();
        let back: Thread = serde_json::from_str(&text).unwrap();
        assert_eq!(back, t);
        assert_eq!(t.exprs().len(), 3);
        assert!(t.validate().is_ok());
        let faces = t
            .inputs()
            .iter()
            .filter(|d| matches!(d, amg_doc::Dependency::Entity(EntityRef::Topo(_))))
            .count();
        assert_eq!(faces, t.faces.len());
    }
    // Defaults: an old file without the optional fields reads as a cosmetic, full, right-hand
    // thread without clearance.
    let t: Thread = serde_json::from_str(
        r#"{"faces":[],"length":{"Inline":"10 mm"},"offset":{"Inline":"0 mm"}}"#,
    )
    .unwrap();
    assert!(!t.modeled && t.full_length && t.right_handed && !t.flip);
    assert_eq!(t.clearance, ex("0 mm"));
}

#[test]
fn validate_rejects_unknown_sizes() {
    let mut t = variants()[0].clone();
    t.size = Some(ThreadSize::iso("M9x1"));
    assert!(t.validate().unwrap_err().to_string().contains("M9x1"));
    let mut t = variants()[0].clone();
    t.faces[0].kind = TopoKind::Edge;
    assert!(t.validate().is_err());
}

fn values(preselection: &[EntityRef]) -> FieldValues {
    let doc = Document::new("dialog");
    let reg = dialog::registration("solid.thread").unwrap();
    (reg.defaults)(&DialogInit {
        design: doc.design(),
        evaluated: doc.evaluated(),
        preselection,
    })
}

/// Fusion's Thread: faces, Modeled, Full length (else Length, Offset), Thread type, Size,
/// Class, Direction; plus the print clearance.
#[test]
fn the_dialog_is_fusions_thread_with_unique_labels() {
    let reg = dialog::registration("solid.thread").unwrap();
    let schema = (reg.schema)();
    assert_eq!(schema.title, "Thread");
    assert_eq!(
        (reg.command.workspace, reg.command.tab, reg.command.group),
        ("design", "solid", "create")
    );
    let labels: Vec<&str> = schema.fields.iter().map(|f| f.label.as_str()).collect();
    let mut sorted = labels.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), labels.len(), "unique field labels");
    for want in [
        "Faces",
        "Modeled",
        "Full length",
        "Length",
        "Offset",
        "Thread type",
        "Size",
        "Class",
        "Direction",
        "Print clearance",
    ] {
        assert!(labels.contains(&want), "{want}");
    }
    let shown = |key: &str, v: &FieldValues| {
        let f = schema.fields.iter().find(|f| f.key.0 == key).unwrap();
        f.visible_if.as_ref().is_none_or(|c| c.holds(v))
    };
    let v = values(&[]);
    assert_eq!(v.choice("thread_type", "").unwrap(), "auto");
    assert!(!shown("length", &v) && !shown("offset", &v) && !shown("size", &v));
    assert!(shown("modeled", &v) && shown("direction", &v) && shown("clearance", &v));
    let partial = v.clone().with("full_length", FieldValue::Bool(false));
    assert!(shown("length", &partial) && shown("offset", &partial) && shown("flip", &partial));
    let coarse = v.clone().with("thread_type", FieldValue::Choice("coarse"));
    assert!(shown("size", &coarse) && shown("class", &coarse) && !shown("size_unc", &coarse));
    let unc = v.with("thread_type", FieldValue::Choice("unc"));
    assert!(shown("size_unc", &unc) && shown("class_unified", &unc) && !shown("class", &unc));
}

#[test]
fn the_defaults_take_preselected_faces_and_every_variant_round_trips() {
    let f = EntityRef::Topo(face_ref(5));
    let v = values(&[f.clone(), EntityRef::Body(body0(FeatureId(2)))]);
    assert_eq!(v.selection("faces").unwrap(), std::slice::from_ref(&f));
    let reg = dialog::registration("solid.thread").unwrap();
    let built = (reg.build)(&v, None).unwrap();
    let t = built.downcast_ref::<Thread>().unwrap();
    assert_eq!(t, &Thread::new(vec![face_ref(5)]));
    let doc = Document::new("dialog");
    for t in variants() {
        let v = (reg.read)(&t, doc.design()).unwrap();
        let back = (reg.build)(&v, Some(&t)).unwrap();
        assert_eq!(back.downcast_ref::<Thread>().unwrap(), &t);
    }
    // Picking a size in the dialog: type UNF, ¼-28, class 3A, left hand.
    let v = values(&[f])
        .with("thread_type", FieldValue::Choice("unf"))
        .with("size_unf", FieldValue::Choice("1/4-28 UNF"))
        .with("class_unified", FieldValue::Choice("3A"))
        .with("direction", FieldValue::Choice("left"))
        .with("modeled", FieldValue::Bool(true));
    let built = (reg.build)(&v, None).unwrap();
    let t = built.downcast_ref::<Thread>().unwrap();
    assert_eq!(
        t.size,
        Some(ThreadSize {
            standard: ThreadStandard::Unf,
            designation: "1/4-28 UNF".into(),
            class: "3A".into(),
        })
    );
    assert!(t.modeled && !t.right_handed && t.standard.is_none());
}

#[test]
fn the_hole_dialog_offers_unc_and_unf_taps() {
    let reg = dialog::registration("solid.hole").unwrap();
    let doc = Document::new("dialog");
    let v = (reg.defaults)(&DialogInit {
        design: doc.design(),
        evaluated: doc.evaluated(),
        preselection: &[],
    })
    .with("tap", FieldValue::Choice("tapped"))
    .with("thread_type", FieldValue::Choice("unc"))
    .with("size_unc", FieldValue::Choice("1/2-13 UNC"))
    .with("class_unified", FieldValue::Choice("3B"));
    let built = (reg.build)(&v, None).unwrap();
    let h = built.downcast_ref::<amg_features::solid::Hole>().unwrap();
    let size = h.tap.size().unwrap();
    assert_eq!(
        size,
        &ThreadSize {
            standard: ThreadStandard::Unc,
            designation: "1/2-13 UNC".into(),
            class: "3B".into(),
        }
    );
    let back = (reg.read)(h, doc.design()).unwrap();
    assert_eq!(back.choice("size_unc", "").unwrap(), "1/2-13 UNC");
    assert_eq!(back.choice("class_unified", "").unwrap(), "3B");
}

#[test]
fn the_thread_is_registered_as_a_patternable_tool() {
    let t: FeatureBox = FeatureBox::new(variants()[0].clone());
    assert_eq!(t.kind(), "solid.thread");
    amg_features::solid::link();
    assert!(
        inventory::iter::<amg_features::solid::ToolRegistration>
            .into_iter()
            .any(|r| r.kind == "solid.thread")
    );
}

#[cfg(feature = "occt")]
#[path = "solid_thread/occt.rs"]
mod occt;
