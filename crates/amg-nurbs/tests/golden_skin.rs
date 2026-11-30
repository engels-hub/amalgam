//! KH-14 golden skins: loft patches against `tests/golden/nurbs/skin_*.json` (serde form of
//! `NurbsSurface`). Knots must match within 1e-12, poles and weights within 1e-9·max(1, D)
//! (room for platform libm differences). `AMG_BLESS=1` rewrites the files.
#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

use std::path::PathBuf;

use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_nurbs::skin::{self, CompatOpts, EndCondition, LoftSurfaces, Section, SkinOpts, VParams};
use amg_nurbs::{NurbsSurface3, UV, analytic};

const TAU: f64 = std::f64::consts::TAU;

fn golden_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/golden/nurbs")
        .join(format!("{name}.json"))
}

fn check(name: &str, l: &LoftSurfaces) {
    let path = golden_path(name);
    let json = serde_json::to_string_pretty(&l.patches).unwrap();
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, json + "\n").unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e} (run with AMG_BLESS=1 to create)", path.display()));
    let want: Vec<NurbsSurface3> = serde_json::from_str(&text).unwrap();
    assert_eq!(want.len(), l.patches.len(), "{name}: patch count");
    for (k, (a, b)) in want.iter().zip(&l.patches).enumerate() {
        for d in [UV::U, UV::V] {
            assert_eq!(a.degree(d), b.degree(d), "{name}/{k}: degree");
            let (ka, kb) = (a.knots(d).as_slice(), b.knots(d).as_slice());
            assert_eq!(ka.len(), kb.len(), "{name}/{k}: knot count");
            for (x, y) in ka.iter().zip(kb) {
                assert!((x - y).abs() <= 1e-12, "{name}/{k}: knot {x} vs {y}");
            }
        }
        let pa = a.poles().as_slice();
        let pb = b.poles().as_slice();
        assert_eq!(pa.len(), pb.len(), "{name}/{k}: pole count");
        let dd = pa.iter().fold(1.0f64, |m, p| m.max(p.length()));
        for (i, (x, y)) in pa.iter().zip(pb).enumerate() {
            assert!(
                (*x - *y).length() <= 1e-9 * dd,
                "{name}/{k}: pole {i} {x:?} vs {y:?}"
            );
        }
        match (a.weights(), b.weights()) {
            (None, None) => {}
            (Some(wa), Some(wb)) => {
                for (x, y) in wa.as_slice().iter().zip(wb.as_slice()) {
                    assert!(
                        (x - y).abs() <= 1e-9 * x.abs().max(1.0),
                        "{name}/{k}: weight"
                    );
                }
            }
            _ => panic!("{name}/{k}: rational vs non-rational"),
        }
    }
}

fn circle(r: f64, z: f64, dx: f64) -> Section {
    let pl = Plane {
        origin: Point3::new(dx, 0.0, z),
        ..Plane::XY
    };
    Section::Chain(
        (0..4)
            .map(|i| analytic::circle_arc(&pl, r, i as f64 * TAU / 4.0, TAU / 4.0).unwrap())
            .collect(),
    )
}

fn opts<'a>(v: &'a VParams, c: &'a CompatOpts) -> SkinOpts<'a> {
    SkinOpts {
        degree_v: 3,
        v_params: v,
        start: EndCondition::Free,
        end: EndCondition::Free,
        closed: false,
        ruled: false,
        compat: c,
    }
}

/// Rational dome: two circles and an apex with a point-tangent end (exact path, 4 patches).
#[test]
fn golden_skin_dome() {
    let v = VParams::Centripetal;
    let c = CompatOpts::default();
    let secs = vec![
        circle(10.0, 0.0, 0.0),
        circle(7.0, 5.0, 0.5),
        Section::Point(Point3::new(0.5, 0.0, 9.0)),
    ];
    let mut o = opts(&v, &c);
    o.end = EndCondition::PointTangent {
        normal: Dir3::Z,
        weight: 1.0,
    };
    o.start = EndCondition::Direction {
        dir: Dir3::new(Vec3::new(0.0, 0.2, 1.0), &Tolerance::DEFAULT).unwrap(),
        weight: 1.0,
    };
    check("skin_dome", &skin::loft_surfaces(&secs, &o).unwrap());
}

/// Approximated path: two-segment sections with incompatible knots (forced), ruled flag off.
#[test]
fn golden_skin_approximated() {
    let v = VParams::ChordLength;
    let c = CompatOpts {
        exact_pole_limit: Some(0),
        ..CompatOpts::default()
    };
    let sec = |z: f64, s: f64| {
        let a = analytic::ellipse_arc(
            &Plane {
                origin: Point3::new(0.0, 0.0, z),
                ..Plane::XY
            },
            12.0 * s,
            8.0,
            0.0,
            2.0,
        )
        .unwrap();
        let b = analytic::line(a.end(), Point3::new(12.0 * s, 0.0, z));
        Section::Chain(vec![a, b])
    };
    let secs = vec![sec(0.0, 1.0), sec(6.0, 1.2), sec(14.0, 0.9)];
    check(
        "skin_approximated",
        &skin::loft_surfaces(&secs, &opts(&v, &c)).unwrap(),
    );
}
