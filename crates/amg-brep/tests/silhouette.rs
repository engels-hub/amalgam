//! SOL-22 / S04 R-S04-4: `silhouette_curves` and `silhouette_split`.
//!
//! Exact silhouettes of spheres and cylinders, traced ones of tori and of the `bspline_patch`
//! fixture compared with its analytic silhouette, the split of each face along them, and the
//! cases with no silhouette (planes, a cylinder seen along its axis) and bad inputs.
#![cfg(feature = "occt")]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

use std::f64::consts::{PI, TAU};

use amg_brep::geom::{Curve3, CurveSeg};
use amg_brep::{
    BrepKernel, Dir3, FaceId, JobCtx, KernelConfig, KernelError, OcctKernel, Plane, Point3, Shape,
    SubKind, Vec3,
};

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig::default())
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn dir(x: f64, y: f64, z: f64) -> Dir3 {
    Dir3::new_unchecked(Vec3::new(x, y, z).normalize())
}

fn load(name: &str) -> Option<Shape> {
    let path = amg_testkit::testdata(&format!("brep/{name}.brep"))?;
    let file = std::fs::File::open(path).expect("open fixture");
    Some(Shape::read_text(std::io::BufReader::new(file)).expect("read fixture"))
}

/// The face of `s` whose surface is not a plane.
fn curved_face(s: &Shape) -> FaceId {
    s.faces()
        .find(|f| !matches!(s.surface(*f), amg_brep::geom::Surface::Plane(_)))
        .unwrap()
}

/// Samples of every segment, `n + 1` per segment.
fn samples(segs: &[CurveSeg], n: u32) -> Vec<Point3> {
    let mut out = Vec::new();
    for s in segs {
        for k in 0..=n {
            let t = s.t0 + (s.t1 - s.t0) * f64::from(k) / f64::from(n);
            out.push(s.curve.point_at(t).unwrap());
        }
    }
    out
}

/// Samples of the edges of `after` not in `before` (the edges a split added), by their curves;
/// edges whose middle `on_old` puts on an old edge (pieces of a cut boundary) are skipped.
fn new_edge_samples(
    before: &Shape,
    after: &Shape,
    n: u32,
    on_old: impl Fn(Point3) -> bool,
) -> Vec<Vec<Point3>> {
    let mid = |s: &Shape, e| {
        let (c, t0, t1) = s.curve(e)?;
        c.point_at(0.5 * (t0 + t1))
    };
    let old: Vec<Point3> = (0..before.count(SubKind::Edge))
        .filter_map(|e| mid(before, amg_brep::EdgeId(e)))
        .collect();
    let mut out = Vec::new();
    for e in 0..after.count(SubKind::Edge) {
        let e = amg_brep::EdgeId(e);
        let Some(m) = mid(after, e) else { continue };
        if on_old(m) || old.iter().any(|o| (*o - m).length() < 1e-6) {
            continue;
        }
        let (c, t0, t1) = after.curve(e).unwrap();
        out.push(
            (0..=n)
                .map(|k| {
                    c.point_at(t0 + (t1 - t0) * f64::from(k) / f64::from(n))
                        .unwrap()
                })
                .collect(),
        );
    }
    out
}

// ---- spheres: the great circle normal to the view ----------------------------------------------

#[test]
fn a_sphere_seen_along_z_has_its_equator_and_splits_into_two_hemispheres() {
    let k = kernel();
    let s = k
        .make_sphere(
            &Plane::from_normal(Point3::new(1.0, 2.0, 3.0), Dir3::Z),
            10.0,
        )
        .unwrap()
        .shape;
    let f = curved_face(&s);
    let segs = k.silhouette_curves(&s, &[f], Dir3::Z).unwrap();
    assert_eq!(segs.len(), 1, "{segs:?}");
    let Curve3::Circle { frame, radius } = &segs[0].curve else {
        panic!("{segs:?}")
    };
    assert!((radius - 10.0).abs() < 1e-12);
    assert!((frame.origin - Point3::new(1.0, 2.0, 3.0)).length() < 1e-12);
    assert!(frame.normal.get().cross(Vec3::Z).length() < 1e-12);
    assert!(((segs[0].t1 - segs[0].t0).abs() - TAU).abs() < 1e-9);
    assert_eq!(segs[0].tag.0, u64::from(f.0));

    let r = k.silhouette_split(&s, &[f], Dir3::Z, &ctx()).unwrap().shape;
    assert!(k.check(&r, &Default::default()).valid);
    let areas: Vec<f64> = r.faces().map(|f| r.face_area(f)).collect();
    assert_eq!(areas.len(), 2, "{areas:?}");
    for a in areas {
        assert!(
            (a - 2.0 * PI * 100.0).abs() < 1e-6 * 2.0 * PI * 100.0,
            "{a}"
        );
    }
}

#[test]
fn an_oblique_view_tilts_the_sphere_silhouette() {
    let k = kernel();
    let s = k
        .make_sphere(&Plane::from_normal(Point3::ZERO, Dir3::Z), 5.0)
        .unwrap()
        .shape;
    let d = dir(1.0, -2.0, 0.5);
    let segs = k.silhouette_curves(&s, &[FaceId(0)], d).unwrap();
    for p in samples(&segs, 64) {
        assert!(((p - Point3::ZERO).length() - 5.0).abs() < 1e-9);
        assert!((p - Point3::ZERO).dot(d.get()).abs() < 1e-9, "{p:?}");
    }
}

// ---- cylinders: two rulings ---------------------------------------------------------------------

#[test]
fn a_cylinder_seen_side_on_has_two_rulings_and_splits_into_halves() {
    let k = kernel();
    let s = k
        .make_cylinder(&Plane::from_normal(Point3::ZERO, Dir3::Z), 10.0, 20.0, TAU)
        .unwrap()
        .shape;
    let f = curved_face(&s);
    let segs = k.silhouette_curves(&s, &[f], Dir3::Y).unwrap();
    assert_eq!(segs.len(), 2, "{segs:?}");
    let mut xs = Vec::new();
    for seg in &segs {
        let Curve3::Line { origin, dir } = &seg.curve else {
            panic!("{seg:?}")
        };
        assert!(dir.get().cross(Vec3::Z).length() < 1e-12);
        assert!(origin.y.abs() < 1e-12);
        xs.push(origin.x);
        // Trimmed to the face: z from 0 to 20.
        let (a, b) = (seg.start().unwrap().z, seg.end().unwrap().z);
        assert!(
            (a.min(b)).abs() < 1e-9 && (a.max(b) - 20.0).abs() < 1e-9,
            "{a} {b}"
        );
    }
    xs.sort_by(f64::total_cmp);
    assert!(
        (xs[0] + 10.0).abs() < 1e-12 && (xs[1] - 10.0).abs() < 1e-12,
        "{xs:?}"
    );

    let r = k.silhouette_split(&s, &[f], Dir3::Y, &ctx()).unwrap().shape;
    assert!(k.check(&r, &Default::default()).valid);
    assert_eq!(r.solids().len(), 1);
    let half = PI * 10.0 * 20.0;
    let curved: Vec<f64> = r
        .faces()
        .filter(|f| !matches!(r.surface(*f), amg_brep::geom::Surface::Plane(_)))
        .map(|f| r.face_area(f))
        .collect();
    assert_eq!(curved.len(), 2, "{curved:?}");
    for a in curved {
        assert!((a - half).abs() < 1e-9 * half, "{a}");
    }
}

#[test]
fn planes_and_a_cylinder_seen_along_its_axis_have_no_silhouette() {
    let k = kernel();
    let s = k
        .make_cylinder(&Plane::from_normal(Point3::ZERO, Dir3::Z), 10.0, 20.0, TAU)
        .unwrap()
        .shape;
    let all: Vec<FaceId> = s.faces().collect();
    assert!(k.silhouette_curves(&s, &all, Dir3::Z).unwrap().is_empty());
    assert!(matches!(
        k.silhouette_split(&s, &all, Dir3::Z, &ctx()),
        Err(KernelError::InvalidInput { what: "faces", .. })
    ));
    // Seen from the side, only the lateral face has a silhouette.
    let segs = k.silhouette_curves(&s, &all, Dir3::X).unwrap();
    let lateral = curved_face(&s);
    assert!(segs.iter().all(|s| s.tag.0 == u64::from(lateral.0)));
}

#[test]
fn bad_inputs_are_rejected() {
    let k = kernel();
    let s = k
        .make_sphere(&Plane::from_normal(Point3::ZERO, Dir3::Z), 5.0)
        .unwrap()
        .shape;
    for faces in [vec![], vec![FaceId(7)], vec![FaceId(0), FaceId(0)]] {
        assert!(
            matches!(
                k.silhouette_curves(&s, &faces, Dir3::Z),
                Err(KernelError::InvalidInput { what: "faces", .. })
            ),
            "{faces:?}"
        );
        assert!(matches!(
            k.silhouette_split(&s, &faces, Dir3::Z, &ctx()),
            Err(KernelError::InvalidInput { what: "faces", .. })
        ));
    }
}

// ---- traced: tori and B-splines -------------------------------------------------------------------

#[test]
fn a_torus_seen_along_its_axis_has_its_two_equators() {
    let k = kernel();
    let s = k
        .make_torus(&Plane::from_normal(Point3::ZERO, Dir3::Z), 20.0, 5.0, TAU)
        .unwrap()
        .shape;
    let segs = k.silhouette_curves(&s, &[FaceId(0)], Dir3::Z).unwrap();
    assert!(!segs.is_empty());
    let mut worst: f64 = 0.0;
    let (mut inner, mut outer) = (false, false);
    for p in samples(&segs, 200) {
        let rho = p.x.hypot(p.y);
        let off = p.z.abs().max((rho - 15.0).abs().min((rho - 25.0).abs()));
        worst = worst.max(off);
        inner |= (rho - 15.0).abs() < 1e-3;
        outer |= (rho - 25.0).abs() < 1e-3;
    }
    println!("torus: {} segments, max deviation {worst:e} mm", segs.len());
    assert!(worst < 1e-6, "{worst:e}");
    assert!(inner && outer);
    // Closed loops (the seam wraps).
    let r = k
        .silhouette_split(&s, &[FaceId(0)], Dir3::Z, &ctx())
        .unwrap()
        .shape;
    assert!(k.check(&r, &Default::default()).valid);
    let total: f64 = r.faces().map(|f| r.face_area(f)).sum();
    assert!(
        (total - 4.0 * PI * PI * 20.0 * 5.0).abs() < 1e-6 * total,
        "{total}"
    );
    assert_eq!(r.count(SubKind::Face), 2);
}

/// The `bspline_patch` fixture: z = 45 u(1−u) v(1−v) over [0, 30]² with x = 30u, y = 30v.
fn patch_z(x: f64, y: f64) -> f64 {
    let (u, v) = (x / 30.0, y / 30.0);
    45.0 * u * (1.0 - u) * v * (1.0 - v)
}

/// n · d of the patch (unnormalised normal (−z_x, −z_y, 1)).
fn patch_g(u: f64, v: f64, d: Vec3) -> f64 {
    let zx = 1.5 * (1.0 - 2.0 * u) * v * (1.0 - v);
    let zy = 1.5 * u * (1.0 - u) * (1.0 - 2.0 * v);
    -zx * d.x - zy * d.y + d.z
}

/// The true silhouette point on the row y = 30 v (for the view (1, 0, 0.2): one root in u in
/// [0, 0.5]), by bisection.
fn true_point(v: f64, d: Vec3) -> Option<Point3> {
    let (mut a, mut b) = (0.0, 0.5);
    let (ga, gb) = (patch_g(a, v, d), patch_g(b, v, d));
    if ga.signum() == gb.signum() {
        return None;
    }
    for _ in 0..200 {
        let m = 0.5 * (a + b);
        if patch_g(m, v, d).signum() == ga.signum() {
            a = m;
        } else {
            b = m;
        }
    }
    let u = 0.5 * (a + b);
    Some(Point3::new(30.0 * u, 30.0 * v, patch_z(30.0 * u, 30.0 * v)))
}

/// The largest distance of `pts` from the true silhouette (to the true point on the same row,
/// which bounds the distance to the curve).
fn patch_error(pts: &[Point3], d: Vec3) -> f64 {
    let mut worst: f64 = 0.0;
    for p in pts {
        let t = true_point(p.y / 30.0, d).unwrap_or_else(|| panic!("no silhouette at {p:?}"));
        worst = worst.max((*p - t).length());
    }
    worst
}

#[test]
fn bspline_patch_silhouette_and_split_follow_the_true_silhouette() {
    let Some(patch) = load("bspline_patch") else {
        return;
    };
    let k = kernel();
    let d = Vec3::new(1.0, 0.0, 0.2).normalize();
    let view = Dir3::new_unchecked(d);
    let segs = k.silhouette_curves(&patch, &[FaceId(0)], view).unwrap();
    assert!(!segs.is_empty());
    let pts = samples(&segs, 400);
    let err = patch_error(&pts, d);
    // The ends are on the x = 0 boundary, where the true curve meets it.
    let ends: Vec<Point3> = segs
        .iter()
        .flat_map(|s| [s.start().unwrap(), s.end().unwrap()])
        .filter(|p| p.x.abs() < 1e-6)
        .collect();
    println!(
        "bspline patch: {} segment(s), {} samples, max deviation {err:e} mm, ends {ends:?}",
        segs.len(),
        pts.len()
    );
    assert!(err < 1e-6, "{err:e}");
    assert_eq!(ends.len(), 2, "{segs:?}");

    let r = k
        .silhouette_split(&patch, &[FaceId(0)], view, &ctx())
        .unwrap()
        .shape;
    assert!(k.check(&r, &Default::default()).valid);
    assert_eq!(r.count(SubKind::Face), 2);
    let total: f64 = r.faces().map(|f| r.face_area(f)).sum();
    assert!((total - patch.face_area(FaceId(0))).abs() < 1e-6 * total);
    let on_boundary = |p: Point3| {
        [p.x, p.y, 30.0 - p.x, 30.0 - p.y]
            .iter()
            .any(|c| c.abs() < 1e-6)
    };
    let new = new_edge_samples(&patch, &r, 400, on_boundary);
    assert!(!new.is_empty());
    let split_err = new
        .iter()
        .map(|pts| patch_error(pts, d))
        .fold(0.0, f64::max);
    println!(
        "bspline patch split: {} new edge(s), max deviation {split_err:e} mm",
        new.len()
    );
    assert!(split_err < 1e-4, "{split_err:e}");
}
