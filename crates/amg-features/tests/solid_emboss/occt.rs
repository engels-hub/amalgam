//! The OCCT half of the SOL-26 tests: goldens `tests/golden/solid/sol26_*.toml`, analytic
//! volumes on planes, cylinders and cones, placement, naming and the freeform failure.

use std::f64::consts::{PI, TAU};

use amg_brep::geom::{Curve3, CurveSeg, Tag};
use amg_brep::{BrepKernel, Classification, LoftSection, Shape, SubKind, ThruSectionsOpts};
use amg_core::{Dir3, Plane, Point2, Point3};
use amg_doc::naming::{
    GeomSource, KernelGeom, NameSeg, NameSource, Role, default_kernel, topo_ref_at,
};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, ComputeMode, Evaluated, FeatureBox, FeatureError,
    FeatureOutput, Health, MatchQuality, RecomputeCtx,
};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{
    BoxPrim, CylinderPrim, OpTarget, PrimitiveFrame, SolidError, SpherePrim,
};
use amg_jobs::JobCtx;
use serde::{Deserialize, Serialize};

use super::*;

// ---- test bodies ------------------------------------------------------------------------------

/// A body from a kernel call (cone frustum or a B-spline barrel), faces named `F#i`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sol26Body {
    pub cone: bool,
}

impl Feature for Sol26Body {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let k = ctx.kernel();
        let kerr = |e: amg_brep::KernelError| FeatureError::Kernel(e.to_string());
        let shape = if self.cone {
            // r 20 at z = 0 to r 10 at z = 30.
            k.make_cone(&Plane::XY, 20.0, 10.0, 30.0, TAU)
                .map_err(kerr)?
                .shape
        } else {
            // Circles r 10, 14, 10 at z = 0, 10, 20, lofted smooth: a B-spline barrel.
            let tol = amg_core::Tolerance::default();
            let mut wires = Vec::new();
            for (z, r) in [(0.0, 10.0), (10.0, 14.0), (20.0, 10.0)] {
                let seg = CurveSeg {
                    curve: Curve3::Circle {
                        frame: Plane::from_normal(Point3::new(0.0, 0.0, z), Dir3::Z),
                        radius: r,
                    },
                    t0: 0.0,
                    t1: TAU,
                    tag: Tag(0),
                };
                wires.push(k.make_wire(&[seg], &tol).map_err(kerr)?.shape);
            }
            let opts = ThruSectionsOpts {
                solid: true,
                ruled: false,
                check_compatibility: false,
                smoothing: false,
                max_degree: 0,
            };
            let sections: Vec<LoftSection> = (0..3).map(LoftSection::Wire).collect();
            k.thru_sections(&wires, &sections, &opts, &JobCtx::detached())
                .map_err(kerr)?
                .shape
        };
        let mut b = ctx.naming_builder();
        for f in 0..shape.count(SubKind::Face) {
            b.generated(TopoKind::Face, f, Role::new("F", f), None);
        }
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

amg_doc::register_feature!(Sol26Body, "sol26test.body", version = 1);

// ---- helpers ----------------------------------------------------------------------------------

fn pick(ev: &Evaluated, body: BodyId, kind: TopoKind, near: [f64; 3]) -> TopoRef {
    let geom = KernelGeom::new(ev, default_kernel());
    let near = Point3::from_array(near);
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

fn font(name: &str) -> amg_sketch::text::Font {
    let path: std::path::PathBuf = [
        env!("CARGO_MANIFEST_DIR"),
        "..",
        "amg-sketch",
        "tests",
        "fixtures",
        "fonts",
        name,
    ]
    .iter()
    .collect();
    amg_sketch::text::Font::from_bytes(std::fs::read(path).unwrap()).unwrap()
}

/// "AgB" (Noto Sans, 10 mm) at `anchor` on `plane`: the sketch, its solid glyph regions and
/// their net area.
fn text(
    doc: &mut Document,
    plane: PlaneInput,
    anchor: [f64; 2],
) -> (FeatureId, Vec<EntityRef>, f64) {
    use amg_sketch::text::{FontSet, Placement, TextBlock, TextSpec};
    let set = FontSet {
        regular: font("NotoSans-Regular-ascii.ttf"),
        bold: None,
        italic: None,
        bold_italic: None,
    };
    let mut sk = SketchFeature::new(plane);
    let block = sk
        .edit_sketch(|s| {
            Ok(TextBlock::create(
                s,
                &set,
                TextSpec::new("AgB", 10.0, "Noto Sans"),
                &Placement::Free {
                    anchor: Point2::from_array(anchor),
                    angle: 0.0,
                },
            )
            .unwrap())
        })
        .unwrap();
    let sid = add(doc, FeatureBox::new(sk));
    let g = doc.evaluated().sketch(SketchId(sid)).unwrap();
    let regions = block.regions(&g.profiles);
    assert_eq!((regions.solid.len(), regions.counters.len()), (3, 4));
    let refs = regions
        .solid
        .iter()
        .map(|id| EntityRef::Profile {
            sketch: SketchId(sid),
            profile: ProfileKey(id.0),
            fingerprint: Some(amg_doc::naming::ProfileFp(
                g.profiles.get(*id).unwrap().fingerprint.clone(),
            )),
        })
        .collect();
    let net = regions
        .solid
        .iter()
        .map(|id| g.profiles.get(*id).unwrap().fingerprint.area)
        .sum();
    (sid, refs, net)
}

/// An axis-aligned rectangle `[x0, y0, x1, y1]` on `plane`.
fn rect_on(doc: &mut Document, plane: PlaneInput, r: [f64; 4]) -> Vec<EntityRef> {
    let mut f = SketchFeature::new(plane);
    f.edit_sketch(|s| {
        amg_sketch::build::rectangle_2pt(s, Point2::new(r[0], r[1]), Point2::new(r[2], r[3]))
    })
    .unwrap();
    let s = add(doc, FeatureBox::new(f));
    profiles(doc, s)
}

/// A 60 × 30 × 10 box with a corner at the origin.
fn plate(doc: &mut Document) -> BodyId {
    body0(add(
        doc,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["60 mm", "30 mm", "10 mm"],
            OpTarget::default(),
        )),
    ))
}

const PLATE: f64 = 60.0 * 30.0 * 10.0;

/// A cylinder r 20, 40 high, on XY.
fn cylinder(doc: &mut Document) -> BodyId {
    body0(add(
        doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "20 mm",
            "40 mm",
            OpTarget::default(),
        )),
    ))
}

const CYLINDER: f64 = PI * 400.0 * 40.0;

/// The one live solid of the document.
fn only_solid(doc: &Document) -> (BodyId, Shape) {
    let ids: Vec<BodyId> = doc.evaluated().bodies().map(|(id, _)| id).collect();
    assert_eq!(ids.len(), 1, "{ids:?}");
    (ids[0], brep(doc, ids[0]))
}

/// Adds `e`, expects it to compute cleanly and returns the resulting solid.
fn ok(doc: &mut Document, e: Emboss) -> (FeatureId, BodyId, Shape) {
    let f = add(doc, FeatureBox::new(e));
    assert_eq!(health(doc, f), Health::Ok, "{:?}", health(doc, f));
    let (id, shape) = only_solid(doc);
    let report = kernel().check(&shape, &Default::default());
    assert!(report.valid, "invalid solid: {report:?}");
    (f, id, shape)
}

fn golden(case: &str, s: &Shape, rel: f64) {
    check_golden_as("sol26", rel, case, s);
}

#[track_caller]
fn report(case: &str, got: f64, want: f64, rel: f64) {
    println!(
        "{case}: volume {got:.9}, reference {want:.9}, relative error {:.3e}",
        (got / want - 1.0).abs()
    );
    assert!(
        (got - want).abs() <= rel * want.abs(),
        "{case}: got {got}, want {want} (rel {rel})"
    );
}

fn inside(s: &Shape, p: [f64; 3]) -> bool {
    kernel().classify(s, Point3::from_array(p), 1e-7).unwrap() == Classification::Inside
}

// ---- Done-when 1: text on a plane -------------------------------------------------------------

#[test]
fn dw1_text_agb_embossed_1mm_on_a_plane_adds_text_area() {
    let mut doc = Document::new("dw1");
    let body = plate(&mut doc);
    // The text sketch is on XY (z = 0); the top face is at z = 10.
    let (_, glyphs, net) = text(&mut doc, PlaneInput::OriginXY, [8.0, 10.0]);
    let top = pick(doc.evaluated(), body, TopoKind::Face, [30.0, 15.0, 10.0]);
    let (_, id, s) = ok(
        &mut doc,
        Emboss::new(glyphs, top, "1 mm", EmbossKind::Emboss),
    );
    assert_eq!(id, body, "join keeps the plate's body id");
    report("dw1 emboss AgB", volume(&s) - PLATE, net, 1e-6);
    assert!((s.bbox().max.z - 11.0).abs() < 1e-6);
    golden("text_agb_emboss_plane", &s, 1e-6);
}

#[test]
fn dw1_text_agb_debossed_on_a_plane_removes_text_area() {
    let mut doc = Document::new("dw1-deboss");
    let body = plate(&mut doc);
    let (_, glyphs, net) = text(&mut doc, PlaneInput::OriginXY, [8.0, 10.0]);
    let top = pick(doc.evaluated(), body, TopoKind::Face, [30.0, 15.0, 10.0]);
    let (_, _, s) = ok(
        &mut doc,
        Emboss::new(glyphs, top, "1 mm", EmbossKind::Deboss),
    );
    report("dw1 deboss AgB", PLATE - volume(&s), net, 1e-6);
    golden("text_agb_deboss_plane", &s, 1e-6);
}

#[test]
fn planar_placement_turns_and_moves_the_profile() {
    let mut doc = Document::new("place");
    let body = plate(&mut doc);
    // A 5 × 5 square centred at (12.5, 12.5).
    let sq = rect_on(&mut doc, PlaneInput::OriginXY, [10.0, 10.0, 15.0, 15.0]);
    let top = pick(doc.evaluated(), body, TopoKind::Face, [30.0, 15.0, 10.0]);
    let mut e = Emboss::new(sq, top, "2 mm", EmbossKind::Emboss);
    e.angle = ex("45 deg");
    e.offset = [ex("3 mm"), ex("-2 mm")];
    let (_, _, s) = ok(&mut doc, e);
    report("turned square", volume(&s) - PLATE, 50.0, 1e-9);
    // Centre (15.5, 10.5); the turned square reaches 3.53 mm along x from it.
    assert!(inside(&s, [15.5, 10.5, 11.0]));
    assert!(inside(&s, [15.5 + 3.4, 10.5, 11.0]));
    assert!(!inside(&s, [15.5 + 2.3, 10.5 + 2.3, 11.0]));
    assert!(
        !inside(&s, [12.5, 12.5, 11.0]),
        "moved away from the sketch"
    );
}

#[test]
fn a_sketch_that_is_not_parallel_to_a_planar_face_fails() {
    let mut doc = Document::new("tilted");
    let body = plate(&mut doc);
    let sq = rect_on(&mut doc, PlaneInput::OriginXZ, [10.0, 2.0, 15.0, 7.0]);
    let top = pick(doc.evaluated(), body, TopoKind::Face, [30.0, 15.0, 10.0]);
    let f = add(
        &mut doc,
        FeatureBox::new(Emboss::new(sq, top, "1 mm", EmbossKind::Emboss)),
    );
    match health(&doc, f) {
        Health::Error(d) => assert!(d.message.contains("parallel"), "{}", d.message),
        other => panic!("{other:?}"),
    }
}

// ---- Done-when 2: wrapped on a cylinder ------------------------------------------------------

/// The 10 mm square centred at height 20 on XZ (through the axis).
fn square_on_xz(doc: &mut Document) -> Vec<EntityRef> {
    rect_on(doc, PlaneInput::OriginXZ, [-5.0, 15.0, 5.0, 25.0])
}

#[test]
fn dw2_square_wrapped_on_a_cylinder_r20_debossed_1mm() {
    let mut doc = Document::new("dw2");
    let body = cylinder(&mut doc);
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
    let (_, _, s) = ok(&mut doc, Emboss::new(sq, side, "1 mm", EmbossKind::Deboss));
    // θ span 10 / 20 rad between r 19 and 20, 10 high.
    let want = 0.5 * 0.5 * (400.0 - 361.0) * 10.0;
    report("dw2 wrapped deboss", CYLINDER - volume(&s), want, 1e-4);
    golden("square_deboss_cylinder", &s, 1e-6);
}

#[test]
fn square_wrapped_and_projected_on_a_cylinder_emboss_analytically() {
    for (placement, theta) in [
        (EmbossPlacement::Wrap, 0.5),
        (EmbossPlacement::Project, 2.0 * (0.25f64).asin()),
    ] {
        let mut doc = Document::new("cyl");
        let body = cylinder(&mut doc);
        let sq = square_on_xz(&mut doc);
        let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
        let mut e = Emboss::new(sq, side, "1 mm", EmbossKind::Emboss);
        e.placement = placement;
        let (_, _, s) = ok(&mut doc, e);
        let want = 0.5 * theta * (441.0 - 400.0) * 10.0;
        report(
            &format!("{placement:?} emboss on a cylinder"),
            volume(&s) - CYLINDER,
            want,
            1e-6,
        );
        assert!((s.bbox().max.z - 40.0).abs() < 1e-6);
    }
}

#[test]
fn wrapped_placement_moves_around_and_along_the_axis() {
    let mut doc = Document::new("cyl-move");
    let body = cylinder(&mut doc);
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
    let mut e = Emboss::new(sq, side, "2 mm", EmbossKind::Emboss);
    // A quarter turn round the axis (arc length 10π) and 5 mm up.
    e.offset = [ex(&format!("{} mm", 10.0 * PI)), ex("5 mm")];
    e.angle = ex("90 deg");
    let (_, _, s) = ok(&mut doc, e);
    let want = 0.5 * 0.5 * (484.0 - 400.0) * 10.0;
    report("moved wrap", volume(&s) - CYLINDER, want, 1e-6);
    // The boss is now at height 25, a quarter turn from where it started (on ±Y): on ±X.
    let on_x = inside(&s, [21.0, 0.0, 25.0]) || inside(&s, [-21.0, 0.0, 25.0]);
    assert!(on_x, "the boss moved a quarter turn");
    assert!(!inside(&s, [0.0, 21.0, 25.0]) && !inside(&s, [0.0, -21.0, 25.0]));
    assert!(!inside(&s, [21.0, 0.0, 18.0]) && !inside(&s, [-21.0, 0.0, 18.0]));
}

#[test]
fn text_wrapped_on_a_cylinder_matches_the_offset_volume() {
    for kind in [EmbossKind::Emboss, EmbossKind::Deboss] {
        let mut doc = Document::new("text-cyl");
        let body = cylinder(&mut doc);
        let (_, glyphs, net) = text(&mut doc, PlaneInput::OriginXZ, [-10.0, 15.0]);
        let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
        let t0 = std::time::Instant::now();
        let (_, _, s) = ok(&mut doc, Emboss::new(glyphs, side, "1 mm", kind));
        println!(
            "text wrap {kind:?}: full recompute with the feature {:?}",
            t0.elapsed()
        );
        // ∫∫ (r + w) / r dw dA over the unrolled glyphs.
        let (got, want) = match kind {
            EmbossKind::Emboss => (volume(&s) - CYLINDER, net * (1.0 + 1.0 / 40.0)),
            EmbossKind::Deboss => (CYLINDER - volume(&s), net * (1.0 - 1.0 / 40.0)),
        };
        report(&format!("text {kind:?} on a cylinder"), got, want, 1e-6);
        golden(
            &format!("text_agb_{kind:?}_cylinder").to_lowercase(),
            &s,
            1e-6,
        );
    }
}

// ---- cones ------------------------------------------------------------------------------------

/// ∫∫ cos α / r dA over the developed square `[−5, 5] × [ρc − 5, ρc + 5]` (Simpson).
fn cone_curvature_integral(rho_c: f64, sin_a: f64, cos_a: f64) -> f64 {
    let n = 400;
    let h = 10.0 / f64::from(n);
    let w = |i: u32| match i {
        0 => 1.0,
        i if i == n => 1.0,
        i if i % 2 == 1 => 4.0,
        _ => 2.0,
    };
    let mut sum = 0.0;
    for i in 0..=n {
        for j in 0..=n {
            let x = -5.0 + h * f64::from(i);
            let y = rho_c - 5.0 + h * f64::from(j);
            sum += w(i) * w(j) * cos_a / (x.hypot(y) * sin_a);
        }
    }
    sum * h * h / 9.0
}

#[test]
fn square_wrapped_on_a_cone_matches_the_developed_offset_volume() {
    let mut doc = Document::new("cone");
    let body = body0(add(&mut doc, FeatureBox::new(Sol26Body { cone: true })));
    let v0 = volume(&brep(&doc, body));
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 13.0]);
    let (_, _, s) = ok(&mut doc, Emboss::new(sq, side, "1 mm", EmbossKind::Emboss));
    // Radius 20 − z / 3: α = −atan(1/3); at the centre (z = 20) r = 13.33.
    let alpha = (1.0f64 / 3.0).atan();
    let r_c = 20.0 - 20.0 / 3.0;
    let rho_c = r_c / alpha.sin();
    let want = 100.0 + 0.5 * cone_curvature_integral(rho_c, alpha.sin(), alpha.cos());
    report("square emboss on a cone", volume(&s) - v0, want, 1e-4);
    golden("square_emboss_cone", &s, 1e-6);
    // Deboss: A d − d²/2 ∫ κ dA.
    let mut doc = Document::new("cone-deboss");
    let body = body0(add(&mut doc, FeatureBox::new(Sol26Body { cone: true })));
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 13.0]);
    let (_, _, s) = ok(&mut doc, Emboss::new(sq, side, "1 mm", EmbossKind::Deboss));
    let want = 100.0 - 0.5 * cone_curvature_integral(rho_c, alpha.sin(), alpha.cos());
    report("square deboss on a cone", v0 - volume(&s), want, 1e-4);
}

// ---- Done-when 3: naming ----------------------------------------------------------------------

/// The emboss's own faces of `body`: `(role, source)` per face index.
fn emboss_faces(doc: &Document, body: BodyId, feature: FeatureId) -> Vec<(u32, Role, NameSource)> {
    let naming = doc.evaluated().body(body).unwrap().naming.clone().unwrap();
    let shape = brep(doc, body);
    let mut out = Vec::new();
    for i in 0..shape.count(SubKind::Face) {
        let name = naming.name_of(TopoKind::Face, i).unwrap();
        for seg in name.segments() {
            if let NameSeg::Gen {
                feature: f,
                role,
                from: Some(from),
                ..
            } = seg
                && *f == feature
            {
                out.push((i, role.clone(), from.clone()));
            }
        }
    }
    out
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

/// Emboss `glyphs` on `face`, check glyph lateral names, edit the depth, and check every lateral
/// and floor reference still resolves exactly.
fn depth_edit_keeps_names(mut doc: Document, glyphs: Vec<EntityRef>, face: TopoRef, curves: usize) {
    let e = Emboss::new(glyphs, face, "1 mm", EmbossKind::Emboss);
    let (f, body, _) = ok(&mut doc, e.clone());
    let named = emboss_faces(&doc, body, f);
    let laterals: Vec<&(u32, Role, NameSource)> = named
        .iter()
        .filter(|(_, r, _)| *r == Role::new("Lateral", 0))
        .collect();
    assert_eq!(laterals.len(), curves, "one lateral per glyph curve");
    for (_, _, src) in &laterals {
        assert!(matches!(src, NameSource::SketchCurve { .. }), "{src:?}");
    }
    let mut sources: Vec<String> = laterals.iter().map(|(_, _, s)| format!("{s:?}")).collect();
    sources.sort();
    sources.dedup();
    assert_eq!(sources.len(), curves, "distinct glyph curves");
    let floors = named
        .iter()
        .filter(|(_, r, _)| *r == Role::new("EmbossFloor", 0))
        .count();
    assert_eq!(floors, 3, "one floor per glyph");
    let refs: Vec<TopoRef> = named
        .iter()
        .map(|(i, _, _)| {
            topo_ref_at(
                &**doc.evaluated(),
                default_kernel(),
                body,
                TopoKind::Face,
                *i,
            )
            .unwrap()
        })
        .collect();
    let mut deeper = e;
    deeper.depth = ex("2.5 mm");
    edit(&mut doc, f, FeatureBox::new(deeper));
    assert_eq!(health(&doc, f), Health::Ok);
    all_exact(&doc, &refs);
    println!(
        "{} emboss face refs resolve Exact after the depth edit",
        refs.len()
    );
}

/// Curves of the solid glyph regions (outer loops and counters) of "AgB".
fn glyph_curves(doc: &Document, glyphs: &[EntityRef]) -> usize {
    glyphs
        .iter()
        .map(|g| {
            let EntityRef::Profile {
                sketch, profile, ..
            } = g
            else {
                panic!("{g:?}")
            };
            let p = doc
                .evaluated()
                .sketch(*sketch)
                .unwrap()
                .profiles
                .get(amg_sketch::ProfileId(profile.0))
                .unwrap()
                .clone();
            p.outer.edges.len() + p.holes.iter().map(|h| h.edges.len()).sum::<usize>()
        })
        .sum()
}

#[test]
fn dw3_editing_the_depth_keeps_glyph_lateral_names_on_a_plane() {
    let mut doc = Document::new("dw3");
    let body = plate(&mut doc);
    let (_, glyphs, _) = text(&mut doc, PlaneInput::OriginXY, [8.0, 10.0]);
    let curves = glyph_curves(&doc, &glyphs);
    let top = pick(doc.evaluated(), body, TopoKind::Face, [30.0, 15.0, 10.0]);
    depth_edit_keeps_names(doc, glyphs, top, curves);
}

#[test]
fn dw3_editing_the_depth_keeps_glyph_lateral_names_on_a_cylinder() {
    let mut doc = Document::new("dw3-cyl");
    let body = cylinder(&mut doc);
    let (_, glyphs, _) = text(&mut doc, PlaneInput::OriginXZ, [-10.0, 15.0]);
    let curves = glyph_curves(&doc, &glyphs);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
    depth_edit_keeps_names(doc, glyphs, side, curves);
}

// ---- Done-when 4: freeform faces --------------------------------------------------------------

fn freeform_fails(doc: &Document, e: &Emboss) {
    let mut ctx = RecomputeCtx::new(
        doc.design(),
        doc.evaluated(),
        FeatureId(9999),
        doc.design().root(),
        ComputeMode::Full,
    );
    assert_eq!(
        e.compute(&mut ctx).unwrap_err(),
        FeatureError::from(SolidError::NotYet {
            what: "emboss on freeform faces"
        })
    );
}

#[test]
fn dw4_freeform_target_faces_fail_with_not_yet() {
    // A B-spline barrel (the freeform case) and a sphere.
    let mut doc = Document::new("dw4");
    let body = body0(add(&mut doc, FeatureBox::new(Sol26Body { cone: false })));
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 10.0]);
    let surf = brep(&doc, body).surface(amg_brep::FaceId(
        doc.evaluated().resolve(&side).unwrap().index,
    ));
    assert!(
        matches!(surf, amg_brep::geom::Surface::BSpline(_)),
        "{surf:?}"
    );
    let e = Emboss::new(sq.clone(), side, "1 mm", EmbossKind::Emboss);
    freeform_fails(&doc, &e);
    // In the timeline: an error, no change to the body.
    let f = add(&mut doc, FeatureBox::new(e));
    match health(&doc, f) {
        Health::Error(d) => {
            assert!(
                d.message.contains("emboss on freeform faces"),
                "{}",
                d.message
            );
        }
        other => panic!("{other:?}"),
    }
    let mut doc = Document::new("dw4-sphere");
    let ball = body0(add(
        &mut doc,
        FeatureBox::new(SpherePrim::new(
            PrimitiveFrame::xy(),
            "20 mm",
            OpTarget::default(),
        )),
    ));
    let sq = square_on_xz(&mut doc);
    let face = pick(doc.evaluated(), ball, TopoKind::Face, [0.0, 0.0, 0.0]);
    freeform_fails(&doc, &Emboss::new(sq, face, "1 mm", EmbossKind::Deboss));
}

#[test]
fn a_deboss_deeper_than_the_radius_fails_clearly() {
    let mut doc = Document::new("deep");
    let body = cylinder(&mut doc);
    let sq = square_on_xz(&mut doc);
    let side = pick(doc.evaluated(), body, TopoKind::Face, [0.0, 0.0, 20.0]);
    let f = add(
        &mut doc,
        FeatureBox::new(Emboss::new(sq, side, "25 mm", EmbossKind::Deboss)),
    );
    match health(&doc, f) {
        Health::Error(d) => assert!(d.message.contains("depth"), "{}", d.message),
        other => panic!("{other:?}"),
    }
}

#[test]
fn an_emboss_without_a_face_asks_for_one() {
    let mut doc = Document::new("no-face");
    let _ = cylinder(&mut doc);
    let sq = square_on_xz(&mut doc);
    let mut e = Emboss::new(sq, a_face(), "1 mm", EmbossKind::Emboss);
    e.face = None;
    let f = add(&mut doc, FeatureBox::new(e));
    match health(&doc, f) {
        Health::Error(d) => {
            assert!(
                d.message.contains("select the face to emboss"),
                "{}",
                d.message
            );
        }
        other => panic!("{other:?}"),
    }
    let (_, s) = only_solid(&doc);
    assert!(
        (volume(&s) - CYLINDER).abs() < 1e-6,
        "the body is unchanged"
    );
}
