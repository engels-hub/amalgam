//! The OCCT half of the SOL-13 tests: goldens `tests/golden/solid/sol13_*.toml` and closed-form
//! volumes.
//!
//! - U-channel: the profile `U` in XZ (outer 20 × 12, walls 2 thick, floor 2 thick, open at
//!   z = 0) extruded 30 along −Y; 2400 mm³. Its inside is x 2..18, z −10..0.
//! - Open box: 40 × 40 × 12 below z = 0 with a 36 × 36 × 10 pocket open at z = 0; 6240 mm³.
//! - L-bracket: legs 40 long and 5 thick in XZ, extruded 20 symmetric about XZ; 7500 mm³.

use std::f64::consts::PI;

use amg_brep::{BrepKernel, CheckOpts};
use amg_core::Point2;
use amg_doc::Health;
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{BodyOp, Direction, Extrude, OpTarget};

use super::*;

const REL: f64 = 1e-9;
const U_CHANNEL: f64 = 2400.0;

#[derive(Clone, Copy)]
enum Seg {
    Line([f64; 2], [f64; 2]),
    /// Centre, start, end (counter-clockwise).
    Arc([f64; 2], [f64; 2], [f64; 2]),
}

fn p(a: [f64; 2]) -> Point2 {
    Point2::new(a[0], a[1])
}

fn sketch_on(doc: &mut Document, plane: PlaneInput, segs: &[Seg]) -> (FeatureId, Vec<EntityId>) {
    let mut f = SketchFeature::new(plane);
    let ids = f
        .edit_sketch(|s| {
            segs.iter()
                .map(|seg| match *seg {
                    Seg::Line(a, b) => s.add_line(p(a), p(b)),
                    Seg::Arc(c, a, b) => s.add_arc(p(c), p(a), p(b)),
                })
                .collect::<Result<Vec<_>, _>>()
        })
        .unwrap();
    (add(doc, FeatureBox::new(f)), ids)
}

fn curves(sketch: FeatureId, ids: &[EntityId]) -> Vec<EntityRef> {
    ids.iter().map(|id| curve_ref(sketch, *id)).collect()
}

/// A closed polygon in `plane` extruded by `h` along the plane normal (new body).
fn prism(doc: &mut Document, plane: PlaneInput, pts: &[[f64; 2]], h: f64) -> FeatureId {
    let n = pts.len();
    let segs: Vec<Seg> = (0..n)
        .map(|i| Seg::Line(pts[i], pts[(i + 1) % n]))
        .collect();
    let (s, _) = sketch_on(doc, plane, &segs);
    let e = Extrude::distance(profiles(doc, s), &format!("{h} mm"), OpTarget::default());
    add(doc, FeatureBox::new(e))
}

fn u_channel(doc: &mut Document) -> FeatureId {
    prism(
        doc,
        PlaneInput::OriginXZ,
        &[
            [0.0, -12.0],
            [20.0, -12.0],
            [20.0, 0.0],
            [18.0, 0.0],
            [18.0, -10.0],
            [2.0, -10.0],
            [2.0, 0.0],
            [0.0, 0.0],
        ],
        30.0,
    )
}

/// The open box: a 40 × 40 block below z = 0 (flipped extrude) with a pocket cut from z = 0.
fn open_box(doc: &mut Document) -> FeatureId {
    let s = add(doc, FeatureBox::new(rect_sketch(&[[0.0, 0.0, 40.0, 40.0]])));
    let mut e = Extrude::distance(profiles(doc, s), "12 mm", OpTarget::default());
    e.flip = true;
    let block = add(doc, FeatureBox::new(e));
    let s = add(doc, FeatureBox::new(rect_sketch(&[[2.0, 2.0, 38.0, 38.0]])));
    let mut cut = Extrude::distance(
        profiles(doc, s),
        "10 mm",
        OpTarget {
            op: BodyOp::Cut,
            participants: vec![body0(block)],
        },
    );
    cut.flip = true;
    let c = add(doc, FeatureBox::new(cut));
    assert_eq!(health(doc, c), Health::Ok);
    block
}

/// Symmetric about the XZ plane (y −10..10), so a sketch on XZ is its mid-plane.
fn l_bracket(doc: &mut Document) -> FeatureId {
    let pts = [
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 5.0],
        [5.0, 5.0],
        [5.0, 40.0],
        [0.0, 40.0],
    ];
    let segs: Vec<Seg> = (0..pts.len())
        .map(|i| Seg::Line(pts[i], pts[(i + 1) % pts.len()]))
        .collect();
    let (s, _) = sketch_on(doc, PlaneInput::OriginXZ, &segs);
    let mut e = Extrude::distance(profiles(doc, s), "20 mm", OpTarget::default());
    e.direction = Direction::Symmetric {
        whole_length: false,
    };
    add(doc, FeatureBox::new(e))
}

#[track_caller]
fn solid_of(doc: &Document, f: FeatureId, body: BodyId) -> amg_brep::Shape {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
    let s = brep(doc, body);
    assert!(kernel().check(&s, &CheckOpts::default()).valid, "valid");
    assert_eq!(s.solids().len(), 1, "one solid");
    s
}

#[track_caller]
fn error(doc: &Document, f: FeatureId) -> String {
    match health(doc, f) {
        Health::Error(d) => d.message,
        other => panic!("expected an error, got {other:?}"),
    }
}

fn live_bodies(doc: &Document) -> usize {
    doc.evaluated().bodies().count()
}

/// `∫_{-a}^{a} sqrt(r² − u²) du`.
fn chord_area(r: f64, a: f64) -> f64 {
    a * (r * r - a * a).sqrt() + r * r * (a / r).asin()
}

// ---- Done-when 1: a straight rib in a U-channel fills to the floor ----------------------------

#[test]
fn dw1_a_straight_rib_between_the_walls_fills_to_the_floor() {
    for (label, side) in [
        ("center", ThinSide::Center),
        ("side1", ThinSide::Side1),
        ("side2", ThinSide::Side2),
    ] {
        let mut doc = Document::new("dw1");
        let ch = u_channel(&mut doc);
        assert_rel(volume(&brep(&doc, body0(ch))), U_CHANNEL, REL);
        // A short line in the middle of the channel's opening; its ends reach the walls.
        let (s, ids) = sketch_on(
            &mut doc,
            PlaneInput::OriginXY,
            &[Seg::Line([6.0, -15.0], [14.0, -15.0])],
        );
        let mut rib = Rib::new(curves(s, &ids), "2 mm");
        rib.side = side;
        let r = add(&mut doc, FeatureBox::new(rib));
        // Joined into the channel: one body that keeps the channel's id.
        let shape = solid_of(&doc, r, body0(ch));
        assert_eq!(live_bodies(&doc), 1, "{label}");
        // Inside 16 wide, 10 deep (floor top at z = −10), 2 thick.
        let want = U_CHANNEL + 16.0 * 2.0 * 10.0;
        let got = volume(&shape);
        assert_rel(got, want, REL);
        eprintln!(
            "dw1 {label}: volume {got} (want {want}, rel {:.1e})",
            (got - want).abs() / want
        );
        check_golden_as("sol13", REL, &format!("u_channel_rib_{label}"), &shape);
    }
}

#[test]
fn dw1_a_wall_to_wall_line_a_depth_and_a_thickness_edit() {
    let mut doc = Document::new("dw1b");
    let ch = u_channel(&mut doc);
    // Exactly from wall to wall.
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Line([2.0, -10.0], [18.0, -10.0])],
    );
    let mut rib = Rib::new(curves(s, &ids), "2 mm");
    let r = add(&mut doc, FeatureBox::new(rib.clone()));
    assert_rel(
        volume(&solid_of(&doc, r, body0(ch))),
        U_CHANNEL + 320.0,
        REL,
    );
    // A depth of 4 hangs between the walls.
    rib.depth = RibDepth::Distance(ex("4 mm"));
    edit(&mut doc, r, FeatureBox::new(rib.clone()));
    assert_rel(
        volume(&solid_of(&doc, r, body0(ch))),
        U_CHANNEL + 16.0 * 2.0 * 4.0,
        REL,
    );
    // A depth past the floor stops at it.
    rib.depth = RibDepth::Distance(ex("25 mm"));
    edit(&mut doc, r, FeatureBox::new(rib.clone()));
    assert_rel(
        volume(&solid_of(&doc, r, body0(ch))),
        U_CHANNEL + 320.0,
        REL,
    );
    // Thickness 3 mm.
    rib.depth = RibDepth::ToNext;
    rib.thickness = ex("3 mm");
    edit(&mut doc, r, FeatureBox::new(rib.clone()));
    assert_rel(
        volume(&solid_of(&doc, r, body0(ch))),
        U_CHANNEL + 16.0 * 3.0 * 10.0,
        REL,
    );
    // Flipped, the rib would grow up into the air.
    rib.flip = true;
    edit(&mut doc, r, FeatureBox::new(rib));
    let e = error(&doc, r);
    assert!(e.contains("flipped direction"), "{e}");
}

#[test]
fn dw1_naming_keeps_the_thin_wall_roles_across_a_thickness_edit() {
    use amg_doc::naming::{NameSeg, default_kernel, topo_ref_at};
    use amg_doc::{MatchQuality, TopoKind};
    let mut doc = Document::new("names");
    let ch = u_channel(&mut doc);
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Line([6.0, -15.0], [14.0, -15.0])],
    );
    let mut rib = Rib::new(curves(s, &ids), "2 mm");
    let r = add(&mut doc, FeatureBox::new(rib.clone()));
    let shape = solid_of(&doc, r, body0(ch));
    let body = doc.evaluated().body(body0(ch)).unwrap();
    let naming = body.naming.as_ref().unwrap();
    let mut roles = Vec::new();
    let mut refs = Vec::new();
    for i in 0..shape.count(amg_brep::SubKind::Face) {
        if let Some(NameSeg::Gen { role, .. }) = naming.name_of(TopoKind::Face, i).unwrap().origin()
        {
            if role.tag.to_string().starts_with("Thin") {
                refs.push(
                    topo_ref_at(
                        &**doc.evaluated(),
                        default_kernel(),
                        body0(ch),
                        TopoKind::Face,
                        i,
                    )
                    .unwrap(),
                );
            }
            roles.push(role.tag.to_string());
        }
    }
    // Both rib side faces are the SOL-18 wall names.
    assert!(roles.iter().any(|r| r == "ThinInner"), "{roles:?}");
    assert!(roles.iter().any(|r| r == "ThinOuter"), "{roles:?}");
    rib.thickness = ex("3 mm");
    edit(&mut doc, r, FeatureBox::new(rib));
    for rf in &refs {
        let res = doc.evaluated().resolve(rf).unwrap();
        assert_eq!(res.quality, MatchQuality::Exact, "{rf:?}");
    }
}

// ---- Done-when 2: a curved rib in normal mode ---------------------------------------------------

#[test]
fn dw2_a_curved_rib_in_normal_mode_matches_the_reference() {
    let mut doc = Document::new("dw2");
    let ch = u_channel(&mut doc);
    // An arc of radius 30 about (10, −35) from x = 22 to x = −2: it crosses both walls.
    let c = [10.0, -35.0];
    let y = -35.0 + (900.0_f64 - 144.0).sqrt();
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Arc(c, [22.0, y], [-2.0, y])],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")));
    let shape = solid_of(&doc, r, body0(ch));
    // The band 29 ≤ r ≤ 31 between the inner walls (|x − 10| ≤ 8), 10 deep.
    let area = chord_area(31.0, 8.0) - chord_area(29.0, 8.0);
    let want = U_CHANNEL + 10.0 * area;
    let got = volume(&shape);
    eprintln!(
        "dw2: volume {got} (want {want}, rel {:.1e})",
        (got - want).abs() / want
    );
    assert_rel(got, want, 1e-6);
    check_golden_as("sol13", 1e-6, "u_channel_arc_rib", &shape);
}

#[test]
fn dw2_a_short_arc_is_extended_tangentially_to_the_walls() {
    let mut doc = Document::new("dw2b");
    let ch = u_channel(&mut doc);
    // A semicircle of radius 4 about (10, −15) from (14, −15) to (6, −15); its tangent lines
    // run in −y from both ends, along the walls' direction: they never reach a wall, so the
    // rib leaves the channel through its open ends.
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Arc([10.0, -15.0], [14.0, -15.0], [6.0, -15.0])],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")));
    let e = error(&doc, r);
    assert!(e.contains("doesn't end on a body"), "{e}");
    let _ = ch;
    // A semicircle of radius 4 about (10, −15) from (10, −19) round the right to (10, −11): both
    // end tangents point to −x, so both ends are extended to the left wall (x = 2).
    let mut doc = Document::new("dw2c");
    let ch = u_channel(&mut doc);
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Arc([10.0, -15.0], [10.0, -19.0], [10.0, -11.0])],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")));
    let shape = solid_of(&doc, r, body0(ch));
    // Two straight 8 × 2 pieces and the half annulus 3 ≤ r ≤ 5, 10 deep.
    let want = U_CHANNEL + 10.0 * (2.0 * 8.0 * 2.0 + 0.5 * PI * (25.0 - 9.0));
    let got = volume(&shape);
    eprintln!("dw2 extended arc: volume {got} (want {want})");
    assert_rel(got, want, 1e-6);
}

// ---- Done-when 3: a web of crossing lines -----------------------------------------------------

#[test]
fn dw3_a_web_of_three_crossing_lines_is_one_body() {
    let mut doc = Document::new("dw3");
    let b = open_box(&mut doc);
    assert_rel(volume(&brep(&doc, body0(b))), 6240.0, REL);
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[
            Seg::Line([10.0, 15.0], [30.0, 15.0]),
            Seg::Line([10.0, 25.0], [30.0, 25.0]),
            Seg::Line([20.0, 8.0], [20.0, 32.0]),
        ],
    );
    let w = add(&mut doc, FeatureBox::new(Web::new(curves(s, &ids), "2 mm")));
    let shape = solid_of(&doc, w, body0(b));
    assert_eq!(live_bodies(&doc), 1);
    // Two 36-long walls and one 36-long wall less the two 2 × 2 crossings, all 10 deep.
    let want = 6240.0 + 10.0 * 2.0 * (36.0 + 36.0 + 36.0 - 4.0);
    let got = volume(&shape);
    assert_rel(got, want, REL);
    // Faces: outer 5 (bottom, 4 sides); the rim and the web tops are one face; the inner walls
    // 3 + 3 + 2 + 2; the floor in 6 cells; web sides 2·2 + 2·2 + 2·3.
    let faces = faces(&shape);
    eprintln!("dw3: volume {got} (want {want}), {faces} faces");
    assert_eq!(faces, 5 + 1 + 10 + 6 + 14);
    check_golden_as("sol13", REL, "open_box_web", &shape);
}

#[test]
fn dw3_a_web_with_a_junction_and_free_ends() {
    let mut doc = Document::new("dw3b");
    let b = open_box(&mut doc);
    // A T: the stem ends on the bar (a junction of three curve ends is not extended).
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[
            Seg::Line([10.0, 20.0], [20.0, 20.0]),
            Seg::Line([20.0, 20.0], [30.0, 20.0]),
            Seg::Line([20.0, 20.0], [20.0, 30.0]),
        ],
    );
    let w = add(&mut doc, FeatureBox::new(Web::new(curves(s, &ids), "2 mm")));
    let shape = solid_of(&doc, w, body0(b));
    // The bar wall to wall (36), the stem from y = 20 to the wall at y = 38 (18), less their
    // 1 × 2 overlap at the junction.
    let want = 6240.0 + 10.0 * (36.0 * 2.0 + 18.0 * 2.0 - 2.0);
    assert_rel(volume(&shape), want, REL);
}

// ---- Done-when 4: parallel mode ----------------------------------------------------------------

#[test]
fn dw4_parallel_mode_with_an_arc_fails_clearly() {
    let mut doc = Document::new("dw4");
    let _ch = u_channel(&mut doc);
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Arc([10.0, -15.0], [14.0, -15.0], [6.0, -15.0])],
    );
    let mut rib = Rib::new(curves(s, &ids), "2 mm");
    rib.mode = RibMode::ParallelToSketch;
    let r = add(&mut doc, FeatureBox::new(rib));
    match health(&doc, r) {
        Health::Error(d) => {
            assert!(d.message.contains("straight lines only"), "{}", d.message);
            // The arc is highlighted.
            assert!(
                d.entities.contains(&curve_ref(s, ids[0])),
                "{:?}",
                d.entities
            );
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn dw4_parallel_mode_with_a_line_fills_a_gusset() {
    for (label, side) in [("side1", ThinSide::Side1), ("center", ThinSide::Center)] {
        let mut doc = Document::new("gusset");
        let l = l_bracket(&mut doc);
        assert_rel(volume(&brep(&doc, body0(l))), 7500.0, REL);
        // A short diagonal across the inside corner, on the mid-plane (XZ, normal −Y).
        let (s, ids) = sketch_on(
            &mut doc,
            PlaneInput::OriginXZ,
            &[Seg::Line([10.0, 25.0], [25.0, 10.0])],
        );
        let mut rib = Rib::new(curves(s, &ids), "2 mm");
        rib.mode = RibMode::ParallelToSketch;
        rib.side = side;
        let r = add(&mut doc, FeatureBox::new(rib.clone()));
        let shape = solid_of(&doc, r, body0(l));
        // The triangle (5, 5), (5, 30), (30, 5): 312.5 mm², 2 thick.
        let want = 7500.0 + 312.5 * 2.0;
        let got = volume(&shape);
        eprintln!("dw4 gusset {label}: volume {got} (want {want})");
        assert_rel(got, want, REL);
        // Side 1 goes along the sketch normal (−Y); centred straddles the plane.
        let inside = |y: f64| {
            kernel()
                .classify(&shape, amg_core::Point3::new(8.0, y, 8.0), 1e-7)
                .unwrap()
                == amg_brep::Classification::Inside
        };
        let center = side == ThinSide::Center;
        assert!(inside(-0.5) && inside(-0.9), "{label}");
        assert_eq!(inside(-1.5), !center, "{label}");
        assert_eq!(inside(0.5), center, "{label}");
        check_golden_as("sol13", REL, &format!("l_bracket_gusset_{label}"), &shape);
        // Flipped, the rib would grow away from the corner, into the air.
        rib.flip = true;
        edit(&mut doc, r, FeatureBox::new(rib));
        assert!(error(&doc, r).contains("flipped"), "{label}");
    }
}

// ---- failures ------------------------------------------------------------------------------------

#[test]
fn failures_are_clear() {
    let mut doc = Document::new("fail");
    let _ch = u_channel(&mut doc);
    // A closed loop.
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[
            Seg::Line([6.0, -10.0], [14.0, -10.0]),
            Seg::Line([14.0, -10.0], [10.0, -20.0]),
            Seg::Line([10.0, -20.0], [6.0, -10.0]),
        ],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")));
    assert!(error(&doc, r).contains("open curves"), "{}", error(&doc, r));
    // A line along the channel: its ends leave through the open ends.
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Line([10.0, -10.0], [10.0, -20.0])],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")));
    assert!(
        error(&doc, r).contains("doesn't end on a body"),
        "{}",
        error(&doc, r)
    );
    // Zero thickness.
    let (s, ids) = sketch_on(
        &mut doc,
        PlaneInput::OriginXY,
        &[Seg::Line([6.0, -15.0], [14.0, -15.0])],
    );
    let r = add(&mut doc, FeatureBox::new(Rib::new(curves(s, &ids), "0 mm")));
    assert!(error(&doc, r).contains("thickness"), "{}", error(&doc, r));
    // No body at all.
    let mut empty = Document::new("empty");
    let (s, ids) = sketch_on(
        &mut empty,
        PlaneInput::OriginXY,
        &[Seg::Line([6.0, -15.0], [14.0, -15.0])],
    );
    let r = add(
        &mut empty,
        FeatureBox::new(Rib::new(curves(s, &ids), "2 mm")),
    );
    assert!(
        error(&empty, r).contains("no solid body"),
        "{}",
        error(&empty, r)
    );
}
