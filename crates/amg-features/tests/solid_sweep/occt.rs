//! The OCCT half of the SOL-10 tests: goldens `tests/golden/solid/sol10_*.toml`, analytic
//! volumes, the guide rail and guide surface, distance, self-intersections and naming.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use amg_brep::geom::{BSplineSurfaceData, Curve3, FaceBounds, Surface};
use amg_brep::{BrepKernel, EdgeId, Shape, SubKind, SubShape};
use amg_core::{Point2, Point3, Vec3};
use amg_doc::naming::{
    GeomSource, KernelGeom, NameSeg, NameSource, Role, default_kernel, topo_ref_at,
};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, ConstructionId, Evaluated, FeatureBox,
    FeatureError, FeatureOutput, Health, MatchQuality, RecomputeCtx,
};
use amg_features::construct::{ConstructPlane, OriginEntity, PlaneDef, RefInput};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_nurbs::NurbsCurve3;
use amg_sketch::{EntityId, Sketch, SketchError};
use serde::{Deserialize, Serialize};

use super::*;

// ---- helpers ----------------------------------------------------------------------------------

fn sketch<T>(
    doc: &mut Document,
    plane: PlaneInput,
    draw: impl FnOnce(&mut Sketch) -> Result<T, SketchError>,
) -> (FeatureId, T) {
    let mut f = SketchFeature::new(plane);
    let out = f.edit_sketch(draw).unwrap();
    (add(doc, FeatureBox::new(f)), out)
}

/// A circle of radius `r` around the origin of XY, shifted to `(x, y)`.
fn circle(doc: &mut Document, x: f64, y: f64, r: f64) -> Vec<EntityRef> {
    let (s, _) = sketch(doc, PlaneInput::OriginXY, |s| {
        s.add_circle(Point2::new(x, y), r)
    });
    profiles(doc, s)
}

/// A rectangle centred on the origin of XY.
fn rect(doc: &mut Document, w: f64, h: f64) -> Vec<EntityRef> {
    let s = add(
        doc,
        FeatureBox::new(rect_sketch(&[[-w / 2.0, -h / 2.0, w / 2.0, h / 2.0]])),
    );
    profiles(doc, s)
}

fn curve_ref(sketch: FeatureId, e: EntityId) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(sketch),
        curve: SketchEntityKey(u64::from(e.0)),
    }
}

/// A line on XZ (u = world x, v = world z).
fn line(doc: &mut Document, a: [f64; 2], b: [f64; 2]) -> Vec<EntityRef> {
    let (s, e) = sketch(doc, PlaneInput::OriginXZ, |s| {
        s.add_line(Point2::from_array(a), Point2::from_array(b))
    });
    vec![curve_ref(s, e)]
}

/// A line up Z of length `l`.
fn up(doc: &mut Document, l: f64) -> Vec<EntityRef> {
    line(doc, [0.0, 0.0], [0.0, l])
}

/// A quarter circle of radius `r` from the origin (tangent +Z) to `(r, 0, r)`.
fn quarter(doc: &mut Document, r: f64) -> Vec<EntityRef> {
    let (s, e) = sketch(doc, PlaneInput::OriginXZ, |s| {
        s.add_arc(
            Point2::new(r, 0.0),
            Point2::new(r, r),
            Point2::new(0.0, 0.0),
        )
    });
    vec![curve_ref(s, e)]
}

/// A line up Z of length `l` at `x = -d`, then a quarter circle about `(r, l)` towards +X, as
/// two curves of one sketch (their shared end is one point): the sketch, the line, the arc.
/// `d = 0` is the elbow path, `d > 0` its parallel on the outside.
fn elbow_sketch(l: f64, r: f64, d: f64) -> (SketchFeature, EntityId, EntityId) {
    let mut f = SketchFeature::new(PlaneInput::OriginXZ);
    let (line, arc) = f
        .edit_sketch(|s| {
            let a = s.add_point(Point2::new(-d, 0.0))?;
            let b = s.add_point(Point2::new(-d, l))?;
            let line = s.add_line_between(a, b)?;
            let arc = s.add_arc(
                Point2::new(r, l),
                Point2::new(r, l + r + d),
                Point2::new(-d, l),
            )?;
            Ok((line, arc))
        })
        .unwrap();
    (f, line, arc)
}

/// The elbow path `(10, 20)` and a reference to its line.
fn elbow(doc: &mut Document) -> Vec<EntityRef> {
    let (f, line, _) = elbow_sketch(10.0, 20.0, 0.0);
    let s = add(doc, FeatureBox::new(f));
    vec![curve_ref(s, line)]
}

const ELBOW: f64 = 10.0 + 20.0 * FRAC_PI_2;

fn sweep(profiles: Vec<EntityRef>, path: Vec<EntityRef>) -> Sweep {
    Sweep::along(profiles, path, OpTarget::default())
}

fn ok(doc: &mut Document, s: Sweep) -> (FeatureId, Shape) {
    let f = add(doc, FeatureBox::new(s));
    assert_eq!(health(doc, f), Health::Ok);
    let shape = brep(doc, body0(f));
    let report = kernel().check(&shape, &Default::default());
    assert!(report.valid, "invalid solid: {report:?}");
    (f, shape)
}

fn error_of(doc: &mut Document, s: Sweep) -> String {
    let f = add(doc, FeatureBox::new(s));
    match health(doc, f) {
        Health::Error(d) => {
            assert!(doc.evaluated().body(body0(f)).is_none(), "no body on error");
            d.message
        }
        other => panic!("expected an error, got {other:?}"),
    }
}

#[track_caller]
fn golden(case: &str, s: &Shape, rel: f64) {
    check_golden_as("sol10", rel, case, s);
}

#[track_caller]
fn report(case: &str, got: f64, want: f64, rel: f64) {
    println!(
        "{case}: volume {got}, reference {want}, relative error {:.3e}",
        (got / want - 1.0).abs()
    );
    assert_rel(got, want, rel);
}

// ---- a test feature: a body with a 3D spline edge ---------------------------------------------

/// The curved edge of the test sheet (u direction), starting at the origin along +Z.
const C0: [[f64; 3]; 4] = [
    [0.0, 0.0, 0.0],
    [0.0, 0.0, 10.0],
    [5.0, 6.0, 20.0],
    [12.0, 10.0, 28.0],
];
/// The opposite edge: the surface normal turns along `C0`.
const C1: [[f64; 3]; 4] = [
    [10.0, 0.0, 0.0],
    [9.0, 4.0, 10.0],
    [10.0, 14.0, 18.0],
    [12.0, 22.0, 24.0],
];

/// A cubic × linear B-spline sheet between `C0` and `C1`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sol10Sheet {}

impl Feature for Sol10Sheet {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let k = ctx.kernel();
        let poles = (0..4)
            .flat_map(|i| [Point3::from_array(C0[i]), Point3::from_array(C1[i])])
            .collect();
        let s = Surface::BSpline(BSplineSurfaceData {
            u_degree: 3,
            v_degree: 1,
            u_knots: vec![0.0, 1.0],
            u_mults: vec![4, 4],
            v_knots: vec![0.0, 1.0],
            v_mults: vec![2, 2],
            poles,
            nu: 4,
            nv: 2,
            weights: None,
            u_periodic: false,
            v_periodic: false,
        });
        let shape = k
            .make_face(&s, &FaceBounds::Natural, 1e-6)
            .map_err(|e| FeatureError::Kernel(e.to_string()))?
            .face;
        let mut b = ctx.naming_builder();
        b.generated(TopoKind::Face, 0, Role::new("F", 0), None);
        let naming = b
            .finish(k, &shape)
            .map_err(|e| FeatureError::Kernel(e.to_string()))?;
        let mut out = FeatureOutput::default();
        out.bodies.push(BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created {
                geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(shape)),
                naming: Some(naming),
            },
        });
        Ok(out)
    }
}

amg_doc::register_feature!(Sol10Sheet, "sol10test.sheet", version = 1);

/// Point and derivative of a cubic Bezier.
fn bezier(p: &[[f64; 3]; 4], t: f64) -> (Point3, Vec3) {
    let p = p.map(Point3::from_array);
    let s = 1.0 - t;
    let point = p[0] * (s * s * s)
        + p[1] * (3.0 * s * s * t)
        + p[2] * (3.0 * s * t * t)
        + p[3] * (t * t * t);
    let d = (p[1] - p[0]) * (3.0 * s * s)
        + (p[2] - p[1]) * (6.0 * s * t)
        + (p[3] - p[2]) * (3.0 * t * t);
    (point, d)
}

/// Arc length of a cubic Bezier by Simpson's rule.
fn bezier_length(p: &[[f64; 3]; 4]) -> f64 {
    let n = 2000;
    let h = 1.0 / f64::from(n);
    (0..=n)
        .map(|i| {
            let w = if i == 0 || i == n {
                1.0
            } else if i % 2 == 1 {
                4.0
            } else {
                2.0
            };
            w * bezier(p, f64::from(i) * h).1.length()
        })
        .sum::<f64>()
        * h
        / 3.0
}

fn pick(ev: &Evaluated, body: BodyId, kind: TopoKind, near: Point3) -> TopoRef {
    let geom = KernelGeom::new(ev, default_kernel());
    let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, body, kind)
        .into_iter()
        .map(|(i, fp)| ((fp.centroid - near).length(), i))
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        found.len() == 1 || found[1].0 - found[0].0 > 1e-6,
        "tied pick"
    );
    let mut r = topo_ref_at(ev, default_kernel(), body, kind, found[0].1).unwrap();
    r.key = 1;
    r
}

fn sub_geom(s: &Shape, kind: SubKind, index: u32) -> amg_brep::SubShapeGeom {
    kernel().sub_geom(s, SubShape { kind, index }).unwrap()
}

/// The sheet body's `C0` edge and its face.
fn sheet(doc: &mut Document) -> (EntityRef, TopoRef) {
    let body = body0(add(doc, FeatureBox::new(Sol10Sheet {})));
    let shape = brep(doc, body);
    let length = bezier_length(&C0);
    let edge = (0..shape.count(SubKind::Edge))
        .find(|&e| (sub_geom(&shape, SubKind::Edge, e).measure - length).abs() < 1e-6)
        .expect("the C0 edge");
    let mut r = topo_ref_at(
        &**doc.evaluated(),
        default_kernel(),
        body,
        TopoKind::Edge,
        edge,
    )
    .unwrap();
    r.key = 1;
    let face = pick(doc.evaluated(), body, TopoKind::Face, bezier(&C0, 0.5).0);
    (EntityRef::Topo(r), face)
}

// ---- 1: circles along a line, an arc and a 3D spline ------------------------------------------

#[test]
fn dw1_circle_along_a_line() {
    let mut doc = Document::new("line");
    let c = circle(&mut doc, 0.0, 0.0, 2.0);
    let path = up(&mut doc, 30.0);
    let (_, s) = ok(&mut doc, sweep(c, path));
    report("circle_line", volume(&s), PI * 4.0 * 30.0, 1e-6);
    assert_eq!(faces(&s), 3);
    golden("circle_line", &s, 1e-6);
}

#[test]
fn dw1_circle_along_an_arc() {
    let mut doc = Document::new("arc");
    let c = circle(&mut doc, 0.0, 0.0, 2.0);
    let path = quarter(&mut doc, 20.0);
    let (_, s) = ok(&mut doc, sweep(c, path));
    report("circle_arc", volume(&s), PI * 4.0 * 20.0 * FRAC_PI_2, 1e-6);
    golden("circle_arc", &s, 1e-6);
}

#[test]
fn dw1_circle_around_a_full_circle() {
    let mut doc = Document::new("torus");
    let c = circle(&mut doc, 0.0, 0.0, 2.0);
    // A full circle of radius 20 in XZ, centred beside the profile.
    let (sk, e) = sketch(&mut doc, PlaneInput::OriginXZ, |s| {
        s.add_circle(Point2::new(20.0, 0.0), 20.0)
    });
    let (_, s) = ok(&mut doc, sweep(c, vec![curve_ref(sk, e)]));
    report("circle_torus", volume(&s), PI * 4.0 * TAU * 20.0, 1e-6);
    golden("circle_torus", &s, 1e-6);
}

#[test]
fn dw1_circle_along_a_3d_spline() {
    let mut doc = Document::new("spline");
    let c = circle(&mut doc, 0.0, 0.0, 1.0);
    let (edge, _) = sheet(&mut doc);
    let (_, s) = ok(&mut doc, sweep(c, vec![edge]));
    // Pappus: the circle's centre stays on the path.
    report("circle_spline", volume(&s), PI * bezier_length(&C0), 1e-3);
    golden("circle_spline", &s, 1e-6);
}

#[test]
fn dw1_circle_along_a_sketch_spline() {
    let mut doc = Document::new("sketch spline");
    let (sp, e) = sketch(&mut doc, PlaneInput::OriginXZ, |s| {
        s.add_spline(
            3,
            &[
                Point2::new(0.0, 0.0),
                Point2::new(0.0, 10.0),
                Point2::new(8.0, 18.0),
                Point2::new(20.0, 22.0),
            ],
            None,
            None,
        )
    });
    let c = circle(&mut doc, 0.0, 0.0, 1.5);
    let (_, s) = ok(&mut doc, sweep(c, vec![curve_ref(sp, e)]));
    let curve = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 10.0],
        [8.0, 0.0, 18.0],
        [20.0, 0.0, 22.0],
    ];
    report(
        "circle_sketch_spline",
        volume(&s),
        PI * 2.25 * bezier_length(&curve),
        1e-3,
    );
}

#[test]
fn a_ring_profile_sweeps_to_a_tube() {
    let mut doc = Document::new("tube");
    // Both loops of an annulus, the hole cut out.
    let (sk, ()) = sketch(&mut doc, PlaneInput::OriginXY, |s| {
        s.add_circle(Point2::ZERO, 3.0)?;
        s.add_circle(Point2::ZERO, 2.0)?;
        Ok(())
    });
    let ring: Vec<EntityRef> = profiles(&doc, sk)
        .into_iter()
        .filter(|p| match p {
            EntityRef::Profile { fingerprint, .. } => {
                (fingerprint.as_ref().unwrap().0.area - 5.0 * PI).abs() < 0.1
            }
            _ => false,
        })
        .collect();
    assert_eq!(ring.len(), 1);
    let path = elbow(&mut doc);
    let (_, s) = ok(&mut doc, sweep(ring, path));
    report("tube_elbow", volume(&s), 5.0 * PI * ELBOW, 1e-6);
    // The two caps and two lateral faces per path curve.
    assert_eq!(faces(&s), 6);
    golden("tube_elbow", &s, 1e-6);
}

// ---- 2: twist and taper -----------------------------------------------------------------------

/// The largest `|x|` and `|y|` of the vertices at height `z`.
fn extent_at(s: &Shape, z: f64) -> (f64, f64) {
    let mut x = 0.0_f64;
    let mut y = 0.0_f64;
    for v in 0..s.count(SubKind::Vertex) {
        let p = s.vertex_point(amg_brep::VertexId(v));
        if (p.z - z).abs() < 1e-5 {
            x = x.max(p.x.abs());
            y = y.max(p.y.abs());
        }
    }
    (x, y)
}

#[test]
fn dw2_twist_90_degrees() {
    let mut doc = Document::new("twist");
    let p = rect(&mut doc, 6.0, 2.0);
    let path = up(&mut doc, 20.0);
    let mut f = sweep(p, path);
    f.twist = ex("90 deg");
    let (_, s) = ok(&mut doc, f);
    // A twist about the path keeps every section's area: A · L.
    report("twist_90", volume(&s), 12.0 * 20.0, 1e-4);
    // The end section has turned: 6 × 2 is now 2 × 6.
    let (x, y) = extent_at(&s, 20.0);
    assert!((x - 1.0).abs() < 1e-4 && (y - 3.0).abs() < 1e-4, "{x} {y}");
    golden("twist_90", &s, 1e-4);
}

#[test]
fn dw2_taper_5_degrees_circle_and_square() {
    let t = 5.0_f64.to_radians().tan();
    let mut doc = Document::new("taper");
    let c = circle(&mut doc, 0.0, 0.0, 4.0);
    let path = up(&mut doc, 20.0);
    let mut f = sweep(c, path.clone());
    f.taper = ex("5 deg");
    let (_, s) = ok(&mut doc, f);
    let (r, big) = (4.0, 4.0 + 20.0 * t);
    let want = PI * 20.0 / 3.0 * (r * r + r * big + big * big);
    report("taper_circle", volume(&s), want, 1e-4);
    golden("taper_circle", &s, 1e-4);
    // A square grows by the offset on each side; a negative angle shrinks it.
    for (angle, sign, name) in [("5 deg", 1.0, "taper_square"), ("-5 deg", -1.0, "taper_in")] {
        let p = rect(&mut doc, 8.0, 8.0);
        let mut f = sweep(p, path.clone());
        f.taper = ex(angle);
        let (_, s) = ok(&mut doc, f);
        let (a, b) = (8.0, 8.0 + sign * 40.0 * t);
        let want = 20.0 / 3.0 * (a * a + a * b + b * b);
        report(name, volume(&s), want, 1e-4);
        let (x, y) = extent_at(&s, 20.0);
        assert!((x - b / 2.0).abs() < 1e-6 && (y - b / 2.0).abs() < 1e-6);
        golden(name, &s, 1e-4);
    }
}

#[test]
fn dw2_taper_and_twist_along_a_two_curve_path() {
    let t = 5.0_f64.to_radians().tan();
    let mut doc = Document::new("taper2");
    let c = circle(&mut doc, 0.0, 0.0, 3.0);
    let path = elbow(&mut doc);
    let mut f = sweep(c, path.clone());
    f.taper = ex("5 deg");
    let (_, s) = ok(&mut doc, f);
    // The radius grows linearly with the arc length: ∫π(r + s·tan θ)² ds.
    let (r, big) = (3.0, 3.0 + ELBOW * t);
    let want = PI * ELBOW / 3.0 * (r * r + r * big + big * big);
    report("taper_elbow", volume(&s), want, 1e-4);
    golden("taper_elbow", &s, 1e-4);
    // A twisted square keeps A · L (its centre stays on the path).
    let p = rect(&mut doc, 4.0, 4.0);
    let mut f = sweep(p, path);
    f.twist = ex("90 deg");
    let (_, s) = ok(&mut doc, f);
    report("twist_elbow", volume(&s), 16.0 * ELBOW, 1e-4);
    golden("twist_elbow", &s, 1e-4);
}

#[test]
fn dw2_twist_90_with_taper_5_degrees() {
    let t = 5.0_f64.to_radians().tan();
    // A square keeps its offset growth while it turns: ∫(a + 2s·tan θ)² ds.
    let want = |a: f64, l: f64| {
        let b = a + 2.0 * l * t;
        l / 3.0 * (a * a + a * b + b * b)
    };
    let mut doc = Document::new("twist taper");
    let p = rect(&mut doc, 6.0, 6.0);
    let path = up(&mut doc, 20.0);
    let mut f = sweep(p.clone(), path);
    f.twist = ex("90 deg");
    f.taper = ex("5 deg");
    let (_, s) = ok(&mut doc, f);
    report("twist_taper_line", volume(&s), want(6.0, 20.0), 1e-4);
    assert_eq!(faces(&s), 6);
    golden("twist_taper_line", &s, 1e-6);
    let path = elbow(&mut doc);
    let mut f = sweep(p, path);
    f.twist = ex("90 deg");
    f.taper = ex("5 deg");
    let (_, s) = ok(&mut doc, f);
    report("twist_taper_elbow", volume(&s), want(6.0, ELBOW), 1e-4);
    assert_eq!(faces(&s), 10);
    golden("twist_taper_elbow", &s, 1e-6);
}

#[test]
fn dw2_taper_grows_with_the_arc_length_of_a_spline_path() {
    let t = 5.0_f64.to_radians().tan();
    let mut doc = Document::new("taper spline");
    let c = circle(&mut doc, 0.0, 0.0, 1.0);
    let (edge, _) = sheet(&mut doc);
    let mut f = sweep(c, vec![edge]);
    f.taper = ex("5 deg");
    let (_, s) = ok(&mut doc, f);
    let l = bezier_length(&C0);
    let want = PI * l / 3.0 * (1.0 + (1.0 + l * t) + (1.0 + l * t).powi(2));
    report("taper_spline", volume(&s), want, 1e-4);
    golden("taper_spline", &s, 1e-6);
    // The twist, too: half way along the arc length the section has turned half the angle.
    // A profile tip at (1, 0, 0), against the same sweep without a twist.
    let (f, _, _) = polygon_sketch(&[[-0.3, -0.5], [1.0, 0.0], [-0.3, 0.5]]);
    let sk = add(&mut doc, FeatureBox::new(f));
    let p = profiles(&doc, sk);
    let (edge, _) = sheet(&mut doc);
    let (_, plain) = ok(&mut doc, sweep(p.clone(), vec![edge.clone()]));
    let mut f = sweep(p, vec![edge]);
    f.twist = ex("90 deg");
    let (_, twisted) = ok(&mut doc, f);
    // The parameter at half the arc length.
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        let n = 400;
        let part: f64 = (0..n)
            .map(|i| {
                let u = mid * (f64::from(i) + 0.5) / f64::from(n);
                bezier(&C0, u).1.length() * mid / f64::from(n)
            })
            .sum();
        if part < l / 2.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (c, d) = bezier(&C0, lo);
    let tip_at = |s: &Shape| {
        (crossing(s, tip_edge(s, Point3::new(1.0, 0.0, 0.0)), c, d.normalize()) - c).normalize()
    };
    let turned = tip_at(&plain).angle_between(tip_at(&twisted)).to_degrees();
    println!("twist at half the arc length: {turned} deg (parameter {lo})");
    assert!((turned - 45.0).abs() < 0.5, "{turned}");
}

#[test]
fn parallel_orientation_only_translates_the_profile() {
    let mut doc = Document::new("parallel");
    let p = rect(&mut doc, 4.0, 2.0);
    let path = quarter(&mut doc, 20.0);
    let mut f = sweep(p, path);
    f.orientation = SweepOrientation::Parallel;
    let (_, s) = ok(&mut doc, f);
    // Horizontal sections up to z = 20: A · height.
    report("parallel_arc", volume(&s), 8.0 * 20.0, 1e-6);
    golden("parallel_arc", &s, 1e-6);
}

#[test]
fn unsupported_combinations_fail_cleanly() {
    let mut doc = Document::new("combos");
    let p = rect(&mut doc, 2.0, 2.0);
    let path = up(&mut doc, 20.0);
    let rail = line(&mut doc, [5.0, 0.0], [5.0, 20.0]);
    let mut f = sweep(p.clone(), path.clone());
    f.twist = ex("30 deg");
    f.orientation = SweepOrientation::Parallel;
    assert!(error_of(&mut doc, f).contains("parallel"));
    let mut f = sweep(p.clone(), path.clone());
    f.taper = ex("-40 deg");
    assert!(error_of(&mut doc, f).contains("closes the profile"));
    let mut f = sweep(p.clone(), path.clone());
    f.mode = SweepMode::GuideRail {
        rail: rail.clone(),
        scaling: RailScaling::None,
    };
    f.taper = ex("2 deg");
    assert!(error_of(&mut doc, f).contains("without a guide"));
    for d in ["0", "1.5"] {
        let mut f = sweep(p.clone(), path.clone());
        f.distance = ex(d);
        assert!(error_of(&mut doc, f).contains("fraction"), "{d}");
    }
    assert!(error_of(&mut doc, sweep(p.clone(), Vec::new())).contains("at least one curve"));
    // Two paths that don't touch.
    let mut two = path.clone();
    two.extend(rail);
    assert!(error_of(&mut doc, sweep(p.clone(), two)).contains("connected"));
    // A short rail.
    let mut f = sweep(p, path);
    f.mode = SweepMode::GuideRail {
        rail: line(&mut doc, [5.0, 0.0], [5.0, 8.0]),
        scaling: RailScaling::Scale,
    };
    assert!(error_of(&mut doc, f).contains("reach"));
}

// ---- 3: guide rail and guide surface ----------------------------------------------------------

#[test]
fn dw3_guide_rail_none_scale_and_stretch() {
    let l = 20.0;
    for (scaling, name, factor, end) in [
        (RailScaling::None, "rail_none", 1.0, (2.0, 1.0)),
        // ∫(1 + s/L)² ds = 7/3 · L.
        (RailScaling::Scale, "rail_scale", 7.0 / 3.0, (4.0, 2.0)),
        // ∫(1 + s/L) ds = 3/2 · L.
        (RailScaling::Stretch, "rail_stretch", 1.5, (4.0, 1.0)),
    ] {
        let mut doc = Document::new(name);
        let p = rect(&mut doc, 4.0, 2.0);
        let path = up(&mut doc, l);
        // Twice as far from the path at the end as at the start, in the XZ plane.
        let rail = line(&mut doc, [5.0, 0.0], [10.0, l]);
        let mut f = sweep(p, path);
        f.mode = SweepMode::GuideRail { rail, scaling };
        let (_, s) = ok(&mut doc, f);
        report(name, volume(&s), 8.0 * l * factor, 1e-6);
        let (x, y) = extent_at(&s, l);
        assert!(
            (x - end.0).abs() < 1e-6 && (y - end.1).abs() < 1e-6,
            "{name}: end {x} × {y}"
        );
        assert_eq!(faces(&s), 6);
        golden(name, &s, 1e-6);
    }
}

#[test]
fn dw3_scaled_and_stretched_circles_along_a_two_curve_path() {
    // A rail parallel to the elbow keeps the factor at 1 on both curves.
    for (scaling, name) in [
        (RailScaling::Scale, "elbow_rail_scale"),
        (RailScaling::Stretch, "elbow_rail_stretch"),
    ] {
        let mut doc = Document::new(name);
        let c = circle(&mut doc, 0.0, 0.0, 2.0);
        let path = elbow(&mut doc);
        let (rail, rline, _) = elbow_sketch(10.0, 20.0, 6.0);
        let rail = add(&mut doc, FeatureBox::new(rail));
        let mut f = sweep(c, path);
        f.mode = SweepMode::GuideRail {
            rail: vec![curve_ref(rail, rline)],
            scaling,
        };
        let (_, s) = ok(&mut doc, f);
        report(name, volume(&s), 4.0 * PI * ELBOW, 1e-4);
        assert_eq!(faces(&s), 4);
        golden(name, &s, 1e-6);
    }
}

/// The long lateral edge that starts at the profile point `tip`.
fn tip_edge(s: &Shape, tip: Point3) -> EdgeId {
    (0..s.count(SubKind::Edge))
        .map(EdgeId)
        .find(|&e| {
            let [a, b] = s.edge_vertices(e).map(|v| s.vertex_point(v));
            ((a - tip).length() < 1e-6) != ((b - tip).length() < 1e-6) && (a - b).length() > 5.0
        })
        .expect("the lateral edge from the profile's tip")
}

/// A point of `edge` in the plane through `p` with normal `t`.
fn crossing(s: &Shape, edge: EdgeId, p: Point3, t: Vec3) -> Point3 {
    let (curve, t0, t1) = s.curve(edge).unwrap();
    let Curve3::BSpline(b) = curve else {
        panic!("a B-spline edge, got {curve:?}");
    };
    let c = NurbsCurve3::try_from(&b).unwrap();
    let g = |u: f64| (c.eval(u) - p).dot(t);
    let n = 400_u32;
    let at = |i: u32| t0 + (t1 - t0) * f64::from(i) / f64::from(n);
    let best = (0..=n)
        .min_by(|&a, &b| g(at(a)).abs().total_cmp(&g(at(b)).abs()))
        .unwrap();
    let (mut lo, mut hi) = (at(best.saturating_sub(1)), at((best + 1).min(n)));
    assert!(g(lo) * g(hi) < 0.0, "the edge doesn't cross the plane");
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if g(mid) * g(lo) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    c.eval(lo)
}

/// The worst angle (degrees), over 51 path samples, between the surface normal and the
/// direction from the path to the edge swept by the profile's tip.
fn worst_angle(s: &Shape) -> f64 {
    // The surface normal along C0: S_u × S_v with S_v = C1 − C0.
    let normal = |u: f64| {
        let (c0, d) = bezier(&C0, u);
        d.cross(bezier(&C1, u).0 - c0).normalize()
    };
    // The profile's tip (0, 1, 0) points along the normal (±Y) at the start.
    assert!(normal(0.0).y.abs() > 1.0 - 1e-12);
    let sign = normal(0.0).y.signum();
    let tip = Point3::new(0.0, sign, 0.0);
    let lateral = tip_edge(s, tip);
    let ends = s.edge_vertices(lateral).map(|v| s.vertex_point(v));
    let mut worst = 0.0_f64;
    for i in 0..=50 {
        let u = f64::from(i) / 50.0;
        let (c, d) = bezier(&C0, u);
        let t = d.normalize();
        // The ends are the caps' vertices.
        let q = if i == 0 || i == 50 {
            let [a, b] = ends;
            if (a - c).length() < (b - c).length() {
                a
            } else {
                b
            }
        } else {
            crossing(s, lateral, c, t)
        };
        let v = q - c;
        let v = (v - t * v.dot(t)).normalize();
        worst = worst.max(v.angle_between(normal(u) * sign).to_degrees());
    }
    worst
}

#[test]
fn dw3_guide_surface_stays_normal_to_the_surface() {
    let mut doc = Document::new("surface");
    let (edge, face) = sheet(&mut doc);
    // The surface normal at the start is C0' × (C1 − C0) = Z × X = +Y.
    let (f, _, _) = polygon_sketch(&[[-0.5, -0.3], [0.5, -0.3], [0.0, 1.0]]);
    let sk = add(&mut doc, FeatureBox::new(f));
    let p = profiles(&doc, sk);
    let mut f = sweep(p.clone(), vec![edge.clone()]);
    f.mode = SweepMode::GuideSurface {
        faces: vec![face.clone()],
    };
    let (_, s) = ok(&mut doc, f);
    let guided = worst_angle(&s);
    println!(
        "guide surface: worst angle {guided} deg, volume {}",
        volume(&s)
    );
    assert!(guided < 0.1, "{guided} deg");
    golden("guide_surface", &s, 1e-6);
    // The check is not vacuous: without the guide surface the profile leaves the normal.
    let (_, plain) = ok(&mut doc, sweep(p.clone(), vec![edge.clone()]));
    let free = worst_angle(&plain);
    println!("without the guide surface: worst angle {free} deg");
    assert!(free > 1.0, "{free} deg");
    // A partial distance is not available with a guide surface.
    let mut f = sweep(p.clone(), vec![edge]);
    f.mode = SweepMode::GuideSurface {
        faces: vec![face.clone()],
    };
    f.distance = ex("0.5");
    assert!(error_of(&mut doc, f).contains("not available"));
    // A path that is not an edge of the surface.
    let path = up(&mut doc, 20.0);
    let mut f = sweep(p, path);
    f.mode = SweepMode::GuideSurface { faces: vec![face] };
    assert!(error_of(&mut doc, f).contains("curved edges"));
}

#[test]
fn dw3_the_guide_rail_turns_the_profile_along_a_3d_path() {
    for scaling in [RailScaling::None, RailScaling::Scale] {
        let mut doc = Document::new("turning rail");
        let (edge, face) = sheet(&mut doc);
        let body = face.body;
        // The opposite sheet edge is the rail.
        let shape = brep(&doc, body);
        let length = bezier_length(&C1);
        let index = (0..shape.count(SubKind::Edge))
            .find(|&e| (sub_geom(&shape, SubKind::Edge, e).measure - length).abs() < 1e-6)
            .expect("the C1 edge");
        let rail = topo_ref_at(
            &**doc.evaluated(),
            default_kernel(),
            body,
            TopoKind::Edge,
            index,
        )
        .unwrap();
        // The tip (1, 0, 0) points at the rail's start (10, 0, 0).
        let (f, _, _) = polygon_sketch(&[[-0.3, -0.5], [1.0, 0.0], [-0.3, 0.5]]);
        let sk = add(&mut doc, FeatureBox::new(f));
        let p = profiles(&doc, sk);
        let mut f = sweep(p, vec![edge]);
        f.chain = false;
        f.mode = SweepMode::GuideRail {
            rail: vec![EntityRef::Topo(rail)],
            scaling,
        };
        let (_, s) = ok(&mut doc, f);
        let lateral = tip_edge(&s, Point3::new(1.0, 0.0, 0.0));
        let mut worst = 0.0_f64;
        let mut worst_size = 0.0_f64;
        for i in 1..50 {
            let (c, d) = bezier(&C0, f64::from(i) / 50.0);
            let t = d.normalize();
            // Where the rail crosses the path's normal plane.
            let g = |u: f64| (bezier(&C1, u).0 - c).dot(t);
            let (mut lo, mut hi) = (0.0, 1.0);
            assert!(g(lo) < 0.0 && g(hi) > 0.0, "one crossing");
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if g(mid) < 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let to_rail = bezier(&C1, lo).0 - c;
            let to_tip = crossing(&s, lateral, c, t) - c;
            worst = worst.max(to_tip.angle_between(to_rail).to_degrees());
            let factor = match scaling {
                RailScaling::None => 1.0,
                _ => to_rail.length() / 10.0,
            };
            worst_size = worst_size.max((to_tip.length() - factor).abs());
        }
        println!("rail {scaling:?}: worst angle {worst} deg, worst tip distance {worst_size} mm");
        assert!(worst < 0.1, "{scaling:?}: {worst} deg");
        assert!(worst_size < 1e-3, "{scaling:?}: {worst_size} mm");
    }
}

/// A 10 mm block whose top has an S of two tangent arcs of radius 20 from (0, 0) to (40, 40).
/// Returns the body, the two top arc edges and the two cylindrical faces under them.
fn s_block(doc: &mut Document) -> (BodyId, Vec<EntityRef>, Vec<TopoRef>) {
    let (sk, ()) = sketch(doc, PlaneInput::OriginXY, |s| {
        let p = Point2::new;
        s.add_arc(p(20.0, 0.0), p(20.0, 20.0), p(0.0, 0.0))?;
        s.add_arc(p(20.0, 40.0), p(20.0, 20.0), p(40.0, 40.0))?;
        for (from, to) in [
            ((40.0, 40.0), (60.0, 40.0)),
            ((60.0, 40.0), (60.0, -10.0)),
            ((60.0, -10.0), (-10.0, -10.0)),
            ((-10.0, -10.0), (0.0, 0.0)),
        ] {
            s.add_line(p(from.0, from.1), p(to.0, to.1))?;
        }
        Ok(())
    });
    let pr = profiles(doc, sk);
    assert_eq!(pr.len(), 1, "one closed region");
    let e = add(
        doc,
        FeatureBox::new(amg_features::solid::Extrude::distance(
            pr,
            "10 mm",
            OpTarget::default(),
        )),
    );
    let body = body0(e);
    // The arcs' mid points, 45° into each quarter turn.
    let h = 20.0 * std::f64::consts::FRAC_1_SQRT_2;
    let mids = [[20.0 - h, h], [20.0 + h, 40.0 - h]];
    let shape = brep(doc, body);
    let by_measure = |kind: SubKind, measure: f64, near: Point3| -> u32 {
        let n = shape.count(kind);
        (0..n)
            .filter(|&i| (sub_geom(&shape, kind, i).measure - measure).abs() < 1e-6)
            .min_by(|&a, &b| {
                let d = |i| (sub_geom(&shape, kind, i).centroid - near).length();
                d(a).total_cmp(&d(b))
            })
            .expect("the arc's edge or face")
    };
    let topo = |kind: TopoKind, i: u32| {
        let mut r = topo_ref_at(&**doc.evaluated(), default_kernel(), body, kind, i).unwrap();
        r.key = i + 1;
        r
    };
    let edges = mids
        .iter()
        .map(|m| {
            let i = by_measure(SubKind::Edge, 10.0 * PI, Point3::new(m[0], m[1], 10.0));
            EntityRef::Topo(topo(TopoKind::Edge, i))
        })
        .collect();
    let faces = mids
        .iter()
        .map(|m| {
            let i = by_measure(SubKind::Face, 100.0 * PI, Point3::new(m[0], m[1], 5.0));
            topo(TopoKind::Face, i)
        })
        .collect();
    (body, edges, faces)
}

#[test]
fn dw3_guide_surface_along_two_edges_from_either_end() {
    for (y, x) in [(0.0, 0.0), (40.0, 40.0)] {
        let mut doc = Document::new("s block");
        let (_, edges, faces) = s_block(&mut doc);
        // A circle in the plane y = const, around the path's end there.
        let plane = add(
            &mut doc,
            FeatureBox::new(ConstructPlane {
                def: PlaneDef::Offset {
                    base: RefInput::Origin(OriginEntity::XZPlane),
                    distance: ex(&format!("{} mm", -y)),
                },
            }),
        );
        let on = PlaneInput::Ref(EntityRef::Construction(ConstructionId(plane)));
        let (sk, _) = sketch(&mut doc, on, |s| s.add_circle(Point2::new(x, 10.0), 1.0));
        let c = profiles(&doc, sk);
        // One picked edge; chain selection adds the other.
        let mut f = sweep(c, vec![edges[0].clone()]);
        f.mode = SweepMode::GuideSurface { faces };
        let (_, s) = ok(&mut doc, f);
        report("surface_two_edges", volume(&s), PI * 20.0 * PI, 1e-4);
        // The sweep runs along the S, starting at the profile.
        let b = s.bbox();
        assert!(
            b.min.x > -1.1 && b.max.x < 41.1 && b.min.y > -1.1 && b.max.y < 41.1,
            "{b:?}"
        );
        assert!((b.min.z - 9.0).abs() < 1e-6 && (b.max.z - 11.0).abs() < 1e-6);
        assert_eq!(super::faces(&s), 4);
    }
}

// ---- 4: distance ------------------------------------------------------------------------------

#[test]
fn dw4_half_distance_is_half_the_length() {
    let mut doc = Document::new("distance");
    let c = circle(&mut doc, 0.0, 0.0, 2.0);
    let path = up(&mut doc, 30.0);
    let mut f = sweep(c.clone(), path);
    f.distance = ex("0.5");
    let (_, s) = ok(&mut doc, f);
    report("half_line", volume(&s), PI * 4.0 * 15.0, 1e-6);
    assert!((s.bbox().max.z - 15.0).abs() < 1e-6);
    golden("half_line", &s, 1e-6);
    // Across two curves: half of line + arc ends on the arc.
    let path = elbow(&mut doc);
    let mut f = sweep(c.clone(), path);
    f.distance = ex("0.5");
    let (_, s) = ok(&mut doc, f);
    report("half_elbow", volume(&s), PI * 4.0 * ELBOW / 2.0, 1e-6);
    golden("half_elbow", &s, 1e-6);
    // The 3D spline.
    let (edge, _) = sheet(&mut doc);
    let small = circle(&mut doc, 0.0, 0.0, 1.0);
    let mut f = sweep(small, vec![edge]);
    f.distance = ex("0.5");
    let (_, s) = ok(&mut doc, f);
    report(
        "half_spline",
        volume(&s),
        PI * bezier_length(&C0) / 2.0,
        1e-6,
    );
    // With a rail and scaling: ∫₀^{L/2} (1 + s/L)² ds = 19/24 · L.
    let path = up(&mut doc, 20.0);
    let rail = line(&mut doc, [5.0, 0.0], [10.0, 20.0]);
    let mut f = sweep(c, path);
    f.distance = ex("0.5");
    f.mode = SweepMode::GuideRail {
        rail,
        scaling: RailScaling::Scale,
    };
    let (_, s) = ok(&mut doc, f);
    report("half_rail", volume(&s), PI * 4.0 * 20.0 * 19.0 / 24.0, 1e-6);
}

// ---- 5: self-intersections --------------------------------------------------------------------

#[test]
fn dw5_a_tube_wider_than_the_bend_fails() {
    let mut doc = Document::new("fold");
    let c = circle(&mut doc, 0.0, 0.0, 5.0);
    let path = quarter(&mut doc, 3.0);
    let message = error_of(&mut doc, sweep(c.clone(), path));
    println!("fold: {message}");
    assert!(
        message.contains("intersects itself") || message.contains("sweep failed"),
        "{message}"
    );
    // The same profile on a wider bend is fine.
    let path = quarter(&mut doc, 8.0);
    ok(&mut doc, sweep(c, path));
}

#[test]
fn dw5_a_path_that_crosses_itself_fails() {
    let mut doc = Document::new("cross");
    // Up, a half turn, down, a quarter turn and back across the first leg.
    let mut f = SketchFeature::new(PlaneInput::OriginXZ);
    let first = f
        .edit_sketch(|s| {
            let p = Point2::new;
            let a = s.add_point(p(0.0, 0.0))?;
            let b = s.add_point(p(0.0, 30.0))?;
            let first = s.add_line_between(a, b)?;
            s.add_arc(p(10.0, 30.0), p(20.0, 30.0), p(0.0, 30.0))?;
            s.add_line(p(20.0, 30.0), p(20.0, 15.0))?;
            s.add_arc(p(15.0, 15.0), p(15.0, 10.0), p(20.0, 15.0))?;
            s.add_line(p(15.0, 10.0), p(-10.0, 10.0))?;
            Ok(first)
        })
        .unwrap();
    let sk = add(&mut doc, FeatureBox::new(f));
    let c = circle(&mut doc, 0.0, 0.0, 2.0);
    let message = error_of(&mut doc, sweep(c.clone(), vec![curve_ref(sk, first)]));
    println!("cross: {message}");
    assert!(message.contains("intersects itself"), "{message}");
    // Stopping before the crossing is a valid sweep of the same path.
    let mut f = sweep(c, vec![curve_ref(sk, first)]);
    f.distance = ex("0.7");
    ok(&mut doc, f);
}

// ---- 6: naming --------------------------------------------------------------------------------

/// `(role index, source curve)` of every lateral face, sorted.
fn laterals(doc: &Document, body: BodyId) -> Vec<(u32, u64)> {
    let naming = doc.evaluated().body(body).unwrap().naming.clone();
    let naming = naming.expect("names");
    let shape = brep(doc, body);
    let mut out = Vec::new();
    for i in 0..shape.count(SubKind::Face) {
        let name = naming.name_of(TopoKind::Face, i).unwrap();
        let [NameSeg::Gen { role, from, .. }] = name.segments() else {
            panic!("a plain generated name: {name:?}");
        };
        let text = format!("{role:?}");
        if !text.contains("Lateral") {
            assert!(text.contains("Cap"), "{text}");
            continue;
        }
        let Some(NameSource::SketchCurve { curve, .. }) = from else {
            panic!("a sketch curve source: {name:?}");
        };
        assert_eq!(*role, Role::new("Lateral", role.index));
        out.push((role.index, curve.0));
    }
    out.sort_unstable();
    out
}

/// Every face of `body` as a reference.
fn face_refs(doc: &Document, body: BodyId) -> Vec<TopoRef> {
    (0..brep(doc, body).count(SubKind::Face))
        .map(|i| {
            topo_ref_at(
                &**doc.evaluated(),
                default_kernel(),
                body,
                TopoKind::Face,
                i,
            )
            .unwrap()
        })
        .collect()
}

#[track_caller]
fn all_exact(doc: &Document, refs: &[TopoRef]) {
    for r in refs {
        let found = amg_doc::naming::resolve(
            &**doc.evaluated(),
            default_kernel(),
            &doc.design().meta().tolerance,
            r,
        );
        let m = found.result.unwrap_or_else(|e| panic!("{:?}: {e}", r.name));
        assert_eq!(m.len(), 1);
        assert_eq!(m[0].quality, MatchQuality::Exact, "{:?}", r.name);
    }
}

#[test]
fn dw6_laterals_of_a_multi_edge_path_are_named_by_path_curve() {
    let mut doc = Document::new("names");
    let p = rect(&mut doc, 4.0, 2.0);
    let (f, line, arc) = elbow_sketch(10.0, 20.0, 0.0);
    let path = add(&mut doc, FeatureBox::new(f));
    // Pick the arc: chain selection adds the line; ranks follow the sketch ids, not the picks.
    assert!(line.0 < arc.0);
    let along = || vec![curve_ref(path, arc)];
    let (f, s) = ok(&mut doc, sweep(p.clone(), along()));
    assert_eq!(faces(&s), 10);
    let body = body0(f);
    let names = laterals(&doc, body);
    let mut sources: Vec<u64> = names.iter().map(|n| n.1).collect();
    sources.sort_unstable();
    sources.dedup();
    assert_eq!(sources.len(), 4, "four profile edges");
    let want: Vec<(u32, u64)> = [0, 1]
        .iter()
        .flat_map(|&k| sources.iter().map(move |&c| (k, c)))
        .collect();
    assert_eq!(names, want);
    golden("rect_elbow", &s, 1e-6);
    // Rank 0 is the line (the lower entity id): its faces lie below z = 10.
    let naming = doc.evaluated().body(body).unwrap().naming.clone().unwrap();
    for i in 0..s.count(SubKind::Face) {
        let [NameSeg::Gen { role, .. }] = naming.name_of(TopoKind::Face, i).unwrap().segments()
        else {
            panic!("a plain name");
        };
        if format!("{role:?}").contains("Lateral") {
            let g = sub_geom(&s, SubKind::Face, i);
            assert_eq!(role.index == 0, g.centroid.z < 10.0, "{role:?}");
        }
    }
    // Edit and resolve: a longer line and wider bend, a twist, a taper and a shorter
    // distance keep every face reference exact.
    let refs = face_refs(&doc, body);
    let (longer, l2, a2) = elbow_sketch(14.0, 24.0, 0.0);
    assert_eq!((l2, a2), (line, arc));
    edit(&mut doc, path, FeatureBox::new(longer));
    let mut twisted = sweep(p.clone(), along());
    twisted.twist = ex("20 deg");
    let mut tapered = sweep(p.clone(), along());
    tapered.taper = ex("2 deg");
    let mut short = sweep(p.clone(), along());
    short.distance = ex("0.8");
    // Twist with taper is lofted through placed sections, with the same names.
    let mut both = twisted.clone();
    both.taper = ex("2 deg");
    for variant in [sweep(p, along()), twisted, tapered, short, both] {
        edit(&mut doc, f, FeatureBox::new(variant));
        assert_eq!(health(&doc, f), Health::Ok);
        assert_eq!(laterals(&doc, body), want);
        all_exact(&doc, &refs);
    }
}

#[test]
fn dw6_single_curve_paths_name_lateral_0_in_every_mode() {
    let mut doc = Document::new("single");
    let p = rect(&mut doc, 4.0, 2.0);
    let path = up(&mut doc, 20.0);
    let (f, _) = ok(&mut doc, sweep(p.clone(), path.clone()));
    let body = body0(f);
    let plain = laterals(&doc, body);
    assert_eq!(plain.len(), 4);
    assert!(plain.iter().all(|n| n.0 == 0));
    // Switching to a guide rail (pipe or loft) keeps the names and the references.
    let refs = face_refs(&doc, body);
    let rail = line(&mut doc, [5.0, 0.0], [10.0, 20.0]);
    for scaling in [RailScaling::None, RailScaling::Stretch] {
        // The rail sketch comes after the sweep, so sweep it as a new feature.
        let mut s = sweep(p.clone(), path.clone());
        s.mode = SweepMode::GuideRail {
            rail: rail.clone(),
            scaling,
        };
        let (g, _) = ok(&mut doc, s);
        assert_eq!(laterals(&doc, body0(g)), plain);
    }
    all_exact(&doc, &refs);
}

// ---- body operations, paths from edges, face profiles -----------------------------------------

#[test]
fn edge_paths_face_profiles_cut_and_chain_off() {
    let mut doc = Document::new("ops");
    let (_, plate) = extrude_rects(
        &mut doc,
        &[[-10.0, -10.0, 10.0, 10.0]],
        10.0,
        BodyOp::NewBody,
        vec![],
    );
    let body = body0(plate);
    // A vertical edge of the box as the path, the profile at its foot.
    let edge = pick(
        doc.evaluated(),
        body,
        TopoKind::Edge,
        Point3::new(10.0, 10.0, 5.0),
    );
    let c = circle(&mut doc, 10.0, 10.0, 3.0);
    let mut f = Sweep::along(
        c,
        vec![EntityRef::Topo(edge)],
        OpTarget {
            op: BodyOp::Cut,
            participants: vec![body],
        },
    );
    f.chain = false;
    let id = add(&mut doc, FeatureBox::new(f));
    assert_eq!(health(&doc, id), Health::Ok);
    assert_rel(
        volume(&brep(&doc, body)),
        4000.0 - PI * 9.0 * 10.0 / 4.0,
        1e-6,
    );
    // A face profile: the top of a second box swept further up.
    let (_, other) = extrude_rects(
        &mut doc,
        &[[20.0, 0.0, 24.0, 4.0]],
        5.0,
        BodyOp::NewBody,
        vec![],
    );
    let top = pick(
        doc.evaluated(),
        body0(other),
        TopoKind::Face,
        Point3::new(22.0, 2.0, 5.0),
    );
    // The path is drawn on y = 0: the profile keeps its offset from the path start.
    let path = line(&mut doc, [22.0, 5.0], [22.0, 17.0]);
    let (_, s) = ok(&mut doc, sweep(vec![EntityRef::Topo(top)], path));
    assert_rel(volume(&s), 16.0 * 12.0, 1e-6);
    let b = s.bbox();
    assert!((b.min.y).abs() < 1e-6 && (b.max.y - 4.0).abs() < 1e-6);
    // Without chain selection only the picked curve is swept.
    let path = elbow(&mut doc);
    let c = circle(&mut doc, 0.0, 0.0, 1.0);
    let mut one = sweep(c, path);
    one.chain = false;
    let (_, s) = ok(&mut doc, one);
    assert_rel(volume(&s), PI * 10.0, 1e-6);
}
