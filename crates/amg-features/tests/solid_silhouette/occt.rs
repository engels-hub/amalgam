//! The OCCT half of the SOL-22 tests: goldens `tests/golden/solid/sol22_*.toml`, the Done-when
//! measurements, the body split, picked faces and the failures.

use std::f64::consts::PI;

use amg_brep::geom::Surface;
use amg_brep::{BrepKernel, CheckOpts, FaceId, Shape, SubKind};
use amg_core::{Point2, Vec3};
use amg_doc::naming::{default_kernel, topo_ref_at};
use amg_doc::{ConstructionId, Expr, ExprSrc, Feature, FeatureBox, Health, TopoKind};
use amg_features::construct::{ConstructPlane, PlaneDef};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{
    BodyOp, CylinderPrim, Loft, OpTarget, PrimitiveFrame, SpherePrim, TorusPrim,
};

use super::*;

const REL: f64 = 1e-9;

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

#[track_caller]
fn golden(case: &str, s: &Shape) {
    check_golden_as("sol22", REL, case, s);
}

#[track_caller]
fn ok(doc: &Document, f: FeatureId) {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
}

#[track_caller]
fn valid(s: &Shape) {
    assert!(kernel().check(s, &CheckOpts::default()).valid, "valid");
}

#[track_caller]
fn error_of(doc: &Document, f: FeatureId) -> String {
    match health(doc, f) {
        Health::Error(d) => d.message,
        h => panic!("expected an error, got {h:?}"),
    }
}

fn origin(p: OriginEntity) -> RefInput {
    RefInput::Origin(p)
}

/// A sphere of radius `r` at the origin.
fn sphere(doc: &mut Document, r: f64) -> BodyId {
    body0(add(
        doc,
        FeatureBox::new(SpherePrim::new(
            PrimitiveFrame::on(origin(OriginEntity::XYPlane)),
            &format!("{r} mm"),
            OpTarget::default(),
        )),
    ))
}

/// A cylinder of radius `r`, `h` high, on XY at the origin (axis +Z).
fn cylinder(doc: &mut Document, r: f64, h: f64) -> BodyId {
    body0(add(
        doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::on(origin(OriginEntity::XYPlane)),
            &format!("{r} mm"),
            &format!("{h} mm"),
            OpTarget::default(),
        )),
    ))
}

fn split(doc: &mut Document, s: SilhouetteSplit) -> FeatureId {
    add(doc, FeatureBox::new(s))
}

/// Areas of the faces of `s` whose surface is not a plane, sorted.
fn curved_areas(s: &Shape) -> Vec<f64> {
    let mut a: Vec<f64> = s
        .faces()
        .filter(|f| !matches!(s.surface(*f), Surface::Plane(_)))
        .map(|f| s.face_area(f))
        .collect();
    a.sort_by(f64::total_cmp);
    a
}

// ---- Done-when 1: a sphere r 10 split for +Z ----------------------------------------------------

#[test]
fn dw1_a_sphere_split_for_z_gives_two_faces_of_half_the_area() {
    let mut doc = Document::new("sol22-sphere");
    let b = sphere(&mut doc, 10.0);
    let before = volume(&brep(&doc, b));
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::XYPlane)),
    );
    ok(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    assert_eq!(s.solids().len(), 1, "one solid");
    let areas = curved_areas(&s);
    assert_eq!(areas.len(), 2, "{areas:?}");
    let half = 2.0 * PI * 100.0;
    for a in &areas {
        assert_rel(*a, half, 1e-6);
    }
    let worst = areas
        .iter()
        .map(|a| (a - half).abs() / half)
        .fold(0.0, f64::max);
    println!("SOL-22 dw1: sphere r 10 split for +Z: areas {areas:?}, worst rel error {worst:e}");
    assert_rel(volume(&s), before, REL);
    golden("sphere_z", &s);
    // Seen along the Z axis (an axis instead of a plane) gives the same split.
    let mut doc = Document::new("sol22-sphere-axis");
    let b = sphere(&mut doc, 10.0);
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::ZAxis)),
    );
    ok(&doc, f);
    assert_eq!(curved_areas(&brep(&doc, b)), areas);
}

// ---- Done-when 2: a cylinder seen side-on, with and without split body -------------------------

#[test]
fn dw2_a_cylinder_seen_side_on_splits_into_two_half_cylinders() {
    let mut doc = Document::new("sol22-cyl");
    let b = cylinder(&mut doc, 10.0, 20.0);
    // The XZ plane's normal is the Y axis: side-on.
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::XZPlane)),
    );
    ok(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    assert_eq!(s.solids().len(), 1);
    assert_eq!(faces(&s), 4, "two half cylinders and the caps");
    let areas = curved_areas(&s);
    assert_eq!(areas.len(), 2);
    for a in &areas {
        assert_rel(*a, PI * 10.0 * 20.0, REL);
    }
    println!("SOL-22 dw2: side-on cylinder r 10 h 20: half areas {areas:?}");
    golden("cylinder_side", &s);
    // Seen along its axis a cylinder has no silhouette.
    let mut doc = Document::new("sol22-cyl-axis");
    let b = cylinder(&mut doc, 10.0, 20.0);
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::XYPlane)),
    );
    let msg = error_of(&doc, f);
    assert!(msg.contains("no silhouette"), "{msg}");
}

#[test]
fn dw2_split_body_cuts_the_cylinder_into_two_solids_of_equal_volume() {
    let mut doc = Document::new("sol22-cyl-body");
    let b = cylinder(&mut doc, 10.0, 20.0);
    let total = volume(&brep(&doc, b));
    let f = split(
        &mut doc,
        SilhouetteSplit {
            split_body: true,
            ..SilhouetteSplit::new(b, origin(OriginEntity::XZPlane))
        },
    );
    ok(&doc, f);
    let piece1 = BodyId { origin: f, slot: 1 };
    let (a, c) = (brep(&doc, b), brep(&doc, piece1));
    valid(&a);
    valid(&c);
    let (va, vc) = (volume(&a), volume(&c));
    println!(
        "SOL-22 dw2: split body volumes {va} + {vc} (total {total}), difference {:e} ({:e} relative)",
        (va - vc).abs(),
        (va - vc).abs() / total
    );
    assert!((va - vc).abs() <= REL * total, "{va} vs {vc}");
    assert_rel(va + vc, total, REL);
    assert_rel(va, PI * 100.0 * 20.0 / 2.0, REL);
    // Each piece: a half cylinder, two half discs and the flat cut.
    assert_eq!(faces(&a), 4);
    assert_eq!(faces(&c), 4);
    assert_eq!(curved_areas(&a).len(), 1);
    // Piece 0 (the kept id) lies towards the viewer side: before piece 1 along the view normal.
    let ca = kernel().mass_props(&a).unwrap().centroid;
    let cc = kernel().mass_props(&c).unwrap().centroid;
    assert!(ca.y.abs() > 1.0 && cc.y.abs() > 1.0 && (ca.y * cc.y) < 0.0);
    let lineage = doc.evaluated().body(piece1).unwrap();
    assert!(lineage.naming.is_some());
    golden("cylinder_body_piece0", &a);
    golden("cylinder_body_piece1", &c);
    // A sphere's split body gives two hemispheres.
    let mut doc = Document::new("sol22-sphere-body");
    let b = sphere(&mut doc, 10.0);
    let f = split(
        &mut doc,
        SilhouetteSplit {
            split_body: true,
            ..SilhouetteSplit::new(b, origin(OriginEntity::XYPlane))
        },
    );
    ok(&doc, f);
    let v0 = volume(&brep(&doc, b));
    let v1 = volume(&brep(&doc, BodyId { origin: f, slot: 1 }));
    assert_rel(v0, 2.0 / 3.0 * PI * 1000.0, 1e-9);
    assert_rel(v1, v0, 1e-9);
}

// ---- Done-when 3: a B-spline face against its sampled silhouette --------------------------------

/// A construction plane `z` mm above XY.
fn plane_at(doc: &mut Document, z: f64) -> PlaneInput {
    if z == 0.0 {
        return PlaneInput::OriginXY;
    }
    let p = add(
        doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: origin(OriginEntity::XYPlane),
                distance: ex(&format!("{z} mm")),
            },
        }),
    );
    PlaneInput::Ref(EntityRef::Construction(ConstructionId(p)))
}

/// A circle of radius `r` around `center` at height `z` (a sketch profile).
fn circle_at(doc: &mut Document, z: f64, center: [f64; 2], r: f64) -> EntityRef {
    let on = plane_at(doc, z);
    let mut sk = SketchFeature::new(on);
    sk.edit_sketch(|s| s.add_circle(Point2::new(center[0], center[1]), r))
        .unwrap();
    let id = add(doc, FeatureBox::new(sk));
    profiles(doc, id).remove(0)
}

/// The distance from `p` (on face `f` of `s`) to the true silhouette for `d`: `p` projected on
/// the face, then the root of n·d searched along the face's u and v lines through it (bracketed
/// within 5 % of the parameter range, bisected to 1e-14); the nearer root's point.
fn silhouette_distance(s: &Shape, f: FaceId, p: amg_core::Point3, d: Vec3) -> f64 {
    let k = default_kernel();
    let (uv, _) = k.project_point_on_face(s, f, p).unwrap();
    let [u0, u1, v0, v1] = s.face_uv_bounds(f);
    let g = |u: f64, v: f64| {
        k.eval_surface(s, f, Point2::new(u, v))
            .unwrap()
            .normal
            .get()
            .dot(d)
    };
    let mut best = f64::INFINITY;
    for along_u in [true, false] {
        let (lo, hi, at) = if along_u {
            (u0, u1, uv.x)
        } else {
            (v0, v1, uv.y)
        };
        let eval = |t: f64| if along_u { g(t, uv.y) } else { g(uv.x, t) };
        let reach = 0.05 * (hi - lo);
        let steps = 50;
        let mut found = None;
        let g0 = eval(at);
        if g0 == 0.0 {
            found = Some(at);
        }
        for i in 1..=steps {
            if found.is_some() {
                break;
            }
            for sign in [1.0, -1.0] {
                let t = (at + sign * reach * f64::from(i) / f64::from(steps)).clamp(lo, hi);
                let prev = (at + sign * reach * f64::from(i - 1) / f64::from(steps)).clamp(lo, hi);
                let (ga, gb) = (eval(prev), eval(t));
                if ga.signum() != gb.signum() {
                    let (mut a, mut b, ga0) = (prev, t, ga);
                    for _ in 0..80 {
                        let m = 0.5 * (a + b);
                        if eval(m).signum() == ga0.signum() {
                            a = m;
                        } else {
                            b = m;
                        }
                    }
                    found = Some(0.5 * (a + b));
                    break;
                }
            }
        }
        if let Some(t) = found {
            let (u, v) = if along_u { (t, uv.y) } else { (uv.x, t) };
            let q = k.eval_surface(s, f, Point2::new(u, v)).unwrap().point;
            best = best.min((q - p).length());
        }
    }
    best
}

/// A loft through off-axis circles: an irregular B-spline surface, no symmetry plane along X.
fn off_axis_loft(doc: &mut Document) -> FeatureId {
    let sections = vec![
        circle_at(doc, 0.0, [0.0, 0.0], 10.0),
        circle_at(doc, 20.0, [3.0, 2.0], 15.0),
        circle_at(doc, 40.0, [-2.0, 1.0], 8.0),
    ];
    add(
        doc,
        FeatureBox::new(Loft::through(sections, OpTarget::default())),
    )
}

#[test]
fn dw3_a_bspline_loft_face_split_matches_the_sampled_silhouette() {
    let mut doc = Document::new("sol22-loft");
    let b = body0(off_axis_loft(&mut doc));
    let before = brep(&doc, b);
    let lateral: Vec<FaceId> = before
        .faces()
        .filter(|f| matches!(before.surface(*f), Surface::BSpline(_)))
        .collect();
    assert!(!lateral.is_empty(), "the loft has B-spline faces");
    // Seen along X (the YZ plane's normal).
    let d = Vec3::X;
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::YZPlane)),
    );
    ok(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    assert_eq!(s.solids().len(), 1);
    assert!(faces(&s) > faces(&before), "the lateral faces are split");
    assert_rel(volume(&s), volume(&before), REL);
    // The new edges: those of the result not on an old edge (old edges keep their curves).
    let old_mids: Vec<amg_core::Point3> = (0..before.count(SubKind::Edge))
        .filter_map(|e| {
            let (c, t0, t1) = before.curve(amg_brep::EdgeId(e))?;
            c.point_at(0.5 * (t0 + t1))
        })
        .collect();
    let mut worst: f64 = 0.0;
    let mut samples = 0;
    let mut new_edges = 0;
    for e in 0..s.count(SubKind::Edge) {
        let e = amg_brep::EdgeId(e);
        let Some((c, t0, t1)) = s.curve(e) else {
            continue;
        };
        let mid = c.point_at(0.5 * (t0 + t1)).unwrap();
        if old_mids.iter().any(|m| (*m - mid).length() < 1e-6) {
            continue;
        }
        // Only edges inside the B-spline faces (not pieces of the cap circles).
        let on_cap = before.faces().any(|cf| {
            matches!(before.surface(cf), Surface::Plane(_))
                && default_kernel()
                    .project_point_on_face(&before, cf, mid)
                    .is_ok_and(|(_, q)| (q - mid).length() < 1e-6)
        });
        if on_cap {
            continue;
        }
        new_edges += 1;
        let face = lateral
            .iter()
            .copied()
            .min_by(|x, y| {
                let dx = default_kernel()
                    .project_point_on_face(&before, *x, mid)
                    .map_or(f64::INFINITY, |(_, q)| (q - mid).length());
                let dy = default_kernel()
                    .project_point_on_face(&before, *y, mid)
                    .map_or(f64::INFINITY, |(_, q)| (q - mid).length());
                dx.total_cmp(&dy)
            })
            .unwrap();
        for i in 0..=100 {
            let t = t0 + (t1 - t0) * f64::from(i) / 100.0;
            let p = c.point_at(t).unwrap();
            worst = worst.max(silhouette_distance(&before, face, p, d));
            samples += 1;
        }
    }
    println!(
        "SOL-22 dw3: loft B-spline faces split along X: {new_edges} new edge(s), {samples} \
         samples, max distance to the sampled silhouette {worst:e} mm"
    );
    assert!(new_edges >= 2, "{new_edges}");
    assert!(worst < 1e-4, "{worst:e}");
    golden("loft_bspline_x", &s);
}

// ---- picked faces, failures ---------------------------------------------------------------------

#[test]
fn picked_faces_limit_the_split_and_are_named_as_selections() {
    let mut doc = Document::new("sol22-faces");
    let b = cylinder(&mut doc, 10.0, 20.0);
    let s0 = brep(&doc, b);
    let lateral = s0
        .faces()
        .find(|f| !matches!(s0.surface(*f), Surface::Plane(_)))
        .unwrap();
    let t = topo_ref_at(
        &**doc.evaluated(),
        default_kernel(),
        b,
        TopoKind::Face,
        lateral.0,
    )
    .unwrap();
    let f = split(
        &mut doc,
        SilhouetteSplit {
            body: None,
            faces: vec![t],
            view: origin(OriginEntity::XAxis),
            split_body: false,
        },
    );
    ok(&doc, f);
    let s = brep(&doc, b);
    assert_eq!(faces(&s), 4);
    // A cap alone (planar) has no silhouette.
    let cap = s0
        .faces()
        .find(|f| matches!(s0.surface(*f), Surface::Plane(_)))
        .unwrap();
    let mut doc2 = Document::new("sol22-cap");
    let b2 = cylinder(&mut doc2, 10.0, 20.0);
    let t = topo_ref_at(
        &**doc2.evaluated(),
        default_kernel(),
        b2,
        TopoKind::Face,
        cap.0,
    )
    .unwrap();
    let f = split(
        &mut doc2,
        SilhouetteSplit {
            body: Some(b2),
            faces: vec![t],
            view: origin(OriginEntity::XAxis),
            split_body: false,
        },
    );
    assert!(error_of(&doc2, f).contains("no silhouette"));
}

#[test]
fn a_box_has_no_silhouette_and_a_non_planar_silhouette_cannot_split_the_body() {
    let mut doc = Document::new("sol22-box");
    let b = body0(
        extrude_rects(
            &mut doc,
            &[[0.0, 0.0, 10.0, 10.0]],
            10.0,
            BodyOp::NewBody,
            vec![],
        )
        .1,
    );
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::XYPlane)),
    );
    let msg = error_of(&doc, f);
    assert!(msg.contains("no silhouette"), "{msg}");

    // The off-axis loft's silhouette along X is not planar: no body split.
    let mut doc = Document::new("sol22-loft-body");
    let b = body0(off_axis_loft(&mut doc));
    let f = split(
        &mut doc,
        SilhouetteSplit {
            split_body: true,
            ..SilhouetteSplit::new(b, origin(OriginEntity::YZPlane))
        },
    );
    let msg = error_of(&doc, f);
    assert!(msg.contains("not planar"), "{msg}");
}

/// A torus R 20 r 5 about Z on XY.
fn torus(doc: &mut Document) -> BodyId {
    body0(add(
        doc,
        FeatureBox::new(TorusPrim::new(
            PrimitiveFrame::on(origin(OriginEntity::XYPlane)),
            "20 mm",
            "5 mm",
            OpTarget::default(),
        )),
    ))
}

#[test]
fn a_torus_seen_along_its_axis_splits_at_its_outer_and_inner_circles() {
    let mut doc = Document::new("sol22-torus");
    let t = torus(&mut doc);
    let before = volume(&brep(&doc, t));
    let f = split(
        &mut doc,
        SilhouetteSplit::new(t, origin(OriginEntity::XYPlane)),
    );
    ok(&doc, f);
    let s = brep(&doc, t);
    valid(&s);
    // Upper and lower halves of the tube: 4 π² R r each.
    let areas = curved_areas(&s);
    assert_eq!(areas.len(), 2, "{areas:?}");
    for a in &areas {
        assert_rel(*a, 2.0 * PI * PI * 20.0 * 5.0, 1e-9);
    }
    assert_rel(volume(&s), before, REL);
    golden("torus_z", &s);
    // Both circles lie in z = 0: the body splits into two equal halves.
    let mut doc = Document::new("sol22-torus-body");
    let t = torus(&mut doc);
    let f = split(
        &mut doc,
        SilhouetteSplit {
            split_body: true,
            ..SilhouetteSplit::new(t, origin(OriginEntity::XYPlane))
        },
    );
    ok(&doc, f);
    let v0 = volume(&brep(&doc, t));
    let v1 = volume(&brep(&doc, BodyId { origin: f, slot: 1 }));
    assert_rel(v0, before / 2.0, REL);
    assert_rel(v1, v0, REL);
}

#[test]
fn the_view_must_be_a_direction() {
    let mut doc = Document::new("sol22-view");
    let b = sphere(&mut doc, 5.0);
    let f = split(
        &mut doc,
        SilhouetteSplit::new(b, origin(OriginEntity::Point)),
    );
    let msg = error_of(&doc, f);
    assert!(msg.contains("view"), "{msg}");
    // No body: the feature fails to compute with a clear message.
    let f = split(
        &mut doc,
        SilhouetteSplit {
            body: None,
            ..SilhouetteSplit::default()
        },
    );
    assert!(error_of(&doc, f).contains("select the body"));
    // `inputs` list the body.
    assert_eq!(
        SilhouetteSplit::new(b, origin(OriginEntity::XYPlane)).inputs(),
        vec![amg_doc::Dependency::Body(b)]
    );
}
