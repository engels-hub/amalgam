//! KH-15 golden Gordon surfaces against `tests/golden/nurbs/gordon_*.json` (serde form of
//! `NurbsSurface`). Knots must match within 1e-12, poles within 1e-9·max(1, D) (room for
//! platform libm differences). `AMG_BLESS=1` rewrites the files.
#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

use std::path::PathBuf;

use amg_nurbs::fit::{self, InterpOpts};
use amg_nurbs::gordon::{self, GordonOpts};
use amg_nurbs::{NurbsCurve3, NurbsSurface3, Point3, UV};

fn golden_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/golden/nurbs")
        .join(format!("{name}.json"))
}

fn check(name: &str, s: &NurbsSurface3) {
    let path = golden_path(name);
    let json = serde_json::to_string_pretty(s).unwrap();
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, json + "\n").unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e} (run with AMG_BLESS=1 to create)", path.display()));
    let want: NurbsSurface3 = serde_json::from_str(&text).unwrap();
    for d in [UV::U, UV::V] {
        assert_eq!(want.degree(d), s.degree(d), "{name}: degree");
        let (ka, kb) = (want.knots(d).as_slice(), s.knots(d).as_slice());
        assert_eq!(ka.len(), kb.len(), "{name}: knot count");
        for (x, y) in ka.iter().zip(kb) {
            assert!((x - y).abs() <= 1e-12, "{name}: knot {x} vs {y}");
        }
    }
    let (pa, pb) = (want.poles().as_slice(), s.poles().as_slice());
    assert_eq!(pa.len(), pb.len(), "{name}: pole count");
    let dd = pa.iter().fold(1.0f64, |m, p| m.max(p.length()));
    for (i, (x, y)) in pa.iter().zip(pb).enumerate() {
        assert!(
            (*x - *y).length() <= 1e-9 * dd,
            "{name}: pole {i} {x:?} vs {y:?}"
        );
    }
}

fn through(pts: &[Point3]) -> NurbsCurve3 {
    fit::interpolate(pts, &InterpOpts::default()).unwrap()
}

/// A small 3 × 3 network with non-uniform crossings (exercises sorting, the Fritsch–Carlson
/// reparametrisation and the boolean sum).
#[test]
fn golden_gordon_3x3() {
    let f = |u: f64, v: f64| Point3::new(30.0 * u, 20.0 * v, 4.0 * (2.0 * u).sin() * (1.0 + v));
    let us = [0.0, 0.35, 1.0];
    let vs = [0.0, 0.6, 1.0];
    let p: Vec<NurbsCurve3> = vs
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let mut s = [0.0, 0.15, 0.35, 0.55 + 0.05 * i as f64, 0.8, 1.0];
            s.sort_by(f64::total_cmp);
            through(&s.iter().map(|&u| f(u, v)).collect::<Vec<_>>())
        })
        .collect();
    let g: Vec<NurbsCurve3> = us
        .iter()
        .map(|&u| through(&[0.0, 0.3, 0.6, 1.0].map(|v| f(u, v))))
        .collect();
    let gs = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    assert!(gs.max_network_error <= 1e-5);
    check("gordon_3x3", &gs.surface);
}

/// A closed 3 × 3 network (closed profiles, seam away from the guides).
#[test]
fn golden_gordon_closed() {
    let f = |a: f64, z: f64| Point3::new((10.0 + z * 0.1) * a.cos(), 8.0 * a.sin(), z);
    let thetas = [0.5, 2.6, 4.4];
    let zs = [0.0, 12.0, 30.0];
    let p: Vec<NurbsCurve3> = zs
        .iter()
        .map(|&z| {
            let mut a: Vec<f64> = thetas.to_vec();
            a.extend([0.0, 1.5, 3.4, 5.4]);
            a.sort_by(f64::total_cmp);
            let pts: Vec<Point3> = a.iter().map(|&x| f(x, z)).collect();
            fit::interpolate(
                &pts,
                &InterpOpts {
                    closed: true,
                    ..InterpOpts::default()
                },
            )
            .unwrap()
        })
        .collect();
    let g: Vec<NurbsCurve3> = thetas
        .iter()
        .map(|&t| through(&[0.0, 5.0, 12.0, 20.0, 30.0].map(|z| f(t, z))))
        .collect();
    let gs = gordon::gordon(&p, &g, &GordonOpts::default()).unwrap();
    assert!(gs.max_network_error <= 1e-5, "{}", gs.max_network_error);
    assert!((gs.surface.eval(0.0, 0.5) - gs.surface.eval(1.0, 0.5)).length() < 1e-9);
    check("gordon_closed", &gs.surface);
}
