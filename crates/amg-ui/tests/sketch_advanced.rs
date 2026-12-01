//! UI-18 advanced sketch tools, kittest on the real app with the `NullViewport` and the S03
//! fixtures (`amg-sketch/tests/fixtures/{fonts,import}`).
//!
//! - Done-when 1: one test (or more) per tool. Fit Point / Control Point Spline and Conic Curve
//!   commit exactly the SK-08 entity of the same picks; Text commits the SK-10 block of the same
//!   spec; Insert DXF / Insert SVG commit the SK-11 import (count, scale, placement);
//!   Intersection Curve adds an SK-09 `IntersectionCurve` link (`occt` module, needs
//!   AMG_OCCT_DIR); Canvas and Project to Surface are reachable and disabled with the reason.
//! - Done-when 2: text "AgB" gives 3 outer profiles with 4 holes (and the 4 counters).
//! - Done-when 3: the R12 DXF sample shows and inserts 8 curves.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

use std::path::PathBuf;

use amg_core::{LengthUnit, Point2, Point3};
use amg_render::{Camera, Projection};
use amg_sketch::text::{FontSet, Placement as TextPlacement, TextBlock, TextSpec};
use amg_sketch::{ConstraintKind, EntityKind, EntityOrigin, Sketch, SplineDef};
use amg_ui::command::CmdId;
use amg_ui::sketch::curves::{CurveKind, CurveTool};
use amg_ui::sketch::insert::{CANVAS_DEF, CANVAS_PENDING, InsertKind, InsertTool};
use amg_ui::sketch::project::{PROJECT_TO_SURFACE_DEF, PROJECT_TO_SURFACE_PENDING, ProjectKind};
use amg_ui::sketch::text::{self, TEXT_DEF, TextAt, TextTool};
use amg_ui::sketch::{
    CREATE_SKETCH_CMD, CreateKind, SKETCH_SELECT_CMD, SketchLayer, SketchSession,
};
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable as _};
use amg_ui::testing::{AppHarness, FakeFileDialog};

const PRIM: egui::PointerButton = egui::PointerButton::Primary;
const NONE: egui::Modifiers = egui::Modifiers::NONE;
/// Screen picks come back through an f32 camera ray.
const EPS: f64 = 1e-3;

fn pt(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn session(h: &AppHarness) -> &SketchSession {
    h.app()
        .doc_layer::<SketchLayer>()
        .expect("sketch layer")
        .session()
        .expect("an open sketch session")
}

fn sketch(h: &AppHarness) -> Sketch {
    session(h).working().sketch.clone()
}

fn json(s: &Sketch) -> serde_json::Value {
    serde_json::to_value(s).expect("sketch json")
}

fn applied(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn fixtures(sub: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../amg-sketch/tests/fixtures")
        .join(sub)
}

/// A new XY sketch seen from the top.
fn open() -> AppHarness {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    h.run_command(CREATE_SKETCH_CMD);
    h.kittest().get_by_label("XY").click();
    h.drive_until_idle();
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(20.0, 15.0, 150.0),
        target: Point3::new(20.0, 15.0, 0.0),
        up: amg_core::Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();
    h
}

fn screen(h: &AppHarness, p: Point2) -> egui::Pos2 {
    h.world_to_screen(Point3::new(p.x, p.y, 0.0))
}

fn click_mods(h: &mut AppHarness, p: Point2, mods: egui::Modifiers) {
    let s = screen(h, p);
    h.hover_at(s);
    h.drive_until_idle();
    h.click_at(s, PRIM, mods);
    h.drive_until_idle();
}

fn click(h: &mut AppHarness, p: Point2) {
    click_mods(h, p, NONE);
}

fn start(h: &mut AppHarness, id: CmdId) {
    h.run_command(id);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(id));
}

/// The same entities (ids, kinds, construction, origin), parameters (EPS) and constraints.
#[track_caller]
fn assert_same(got: &Sketch, want: &Sketch, what: &str) {
    // Fit parameters are chord lengths of the clicked points (f32 rays): compared to 1e-5.
    let ents = |s: &Sketch| {
        s.entities()
            .map(|(id, e)| {
                let mut kind = e.kind.clone();
                if let EntityKind::Spline(SplineDef::Fit { params, .. }) = &mut kind {
                    for t in params.iter_mut() {
                        *t = (*t * 1e5).round() / 1e5;
                    }
                }
                (id, kind, e.construction, e.origin)
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(ents(got), ents(want), "{what}: entities");
    let (a, b) = (got.params().as_slice(), want.params().as_slice());
    assert_eq!(a.len(), b.len(), "{what}: parameter count");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert!((x - y).abs() < EPS, "{what}: parameter {i}: {x} vs {y}");
    }
    let cons = |s: &Sketch| {
        s.constraints()
            .map(|(id, c)| (id, c.kind.clone()))
            .collect::<Vec<_>>()
    };
    assert_eq!(cons(got), cons(want), "{what}: constraints");
}

fn curves(s: &Sketch) -> Vec<amg_sketch::EntityId> {
    s.entities()
        .filter(|(_, e)| !matches!(e.kind, EntityKind::Point { .. }))
        .map(|(id, _)| id)
        .collect()
}

// ---- splines and conic ----------------------------------------------------------------------

/// Runs curve tool `kind` with `picks` (Enter finishes a spline) and compares the result with
/// `builder` on the sketch as it was.
fn check_curve(
    h: &mut AppHarness,
    kind: CurveKind,
    picks: &[Point2],
    setup: impl FnOnce(&mut CurveTool),
    builder: impl FnOnce(&mut Sketch),
) {
    let mut want = sketch(h);
    builder(&mut want);
    let before = applied(h);
    start(h, kind.def().id);
    setup(h.app_mut().active_tool_as::<CurveTool>().unwrap());
    // Ctrl: no inference, so the picks land where clicked (the builders get the same points).
    for (i, p) in picks.iter().enumerate() {
        assert_eq!(applied(h), before, "{kind:?}: nothing before pick {i}");
        click_mods(h, *p, egui::Modifiers::CTRL);
    }
    if kind != CurveKind::Conic {
        assert_eq!(applied(h), before, "{kind:?}: Enter finishes");
        h.key(egui::Key::Enter);
        h.drive_until_idle();
    }
    assert_eq!(applied(h), before + 1, "{kind:?}: one undo entry");
    assert_eq!(h.document().undo_label(), Some(kind.def().label));
    assert_same(&sketch(h), &want, kind.def().label);
    assert_eq!(h.app().active_tool(), Some(kind.def().id), "stays active");
}

const SPLINE_PTS: [Point2; 4] = [
    Point2::new(3.0, 4.0),
    Point2::new(12.0, 17.0),
    Point2::new(25.0, 9.0),
    Point2::new(33.0, 21.0),
];

#[test]
fn fit_point_spline_matches_the_sketch_output() {
    let mut h = open();
    check_curve(
        &mut h,
        CurveKind::FitSpline,
        &SPLINE_PTS,
        |_| {},
        |s| {
            s.add_spline_fit(&SPLINE_PTS, None, None).unwrap();
        },
    );
    let s = sketch(&h);
    let c = curves(&s);
    assert_eq!(c.len(), 1);
    let curve = s.curve(c[0]).unwrap();
    // It passes through every fit point.
    for p in SPLINE_PTS {
        let d = amg_ui::sketch::view::sample(&curve)
            .iter()
            .map(|q| q.distance(p))
            .fold(f64::INFINITY, f64::min);
        assert!(d < 0.5, "{p:?}: {d}");
    }
}

#[test]
fn fit_point_spline_closes_on_its_first_point() {
    let mut h = open();
    let before = applied(&h);
    start(&mut h, CurveKind::FitSpline.def().id);
    for p in [pt(3.0, 4.0), pt(20.0, 25.0), pt(35.0, 6.0), pt(3.0, 4.0)] {
        click(&mut h, p);
    }
    assert_eq!(applied(&h), before + 1, "the closing click commits");
    let s = sketch(&h);
    let c = curves(&s);
    let EntityKind::Spline(SplineDef::Fit { points, .. }) = &s.entity(c[0]).unwrap().kind else {
        panic!("a fit spline");
    };
    assert_eq!(points.len(), 4);
    let (a, b) = (points[0], points[3]);
    assert!(
        s.constraints()
            .any(|(_, k)| k.kind == ConstraintKind::Coincident { a, b }
                || k.kind == ConstraintKind::Coincident { a: b, b: a })
    );
    assert!(s.point(a).unwrap().distance(s.point(b).unwrap()) < 1e-6);
    // A closed spline is a profile.
    assert_eq!(session(&h).profiles().profiles.len(), 1);
}

#[test]
fn control_point_spline_matches_the_sketch_output() {
    let mut h = open();
    check_curve(
        &mut h,
        CurveKind::ControlSpline,
        &SPLINE_PTS,
        |_| {},
        |s| {
            s.add_spline(3, &SPLINE_PTS, None, None).unwrap();
        },
    );
    // Degree 5 (the dialog's other choice) on six poles.
    let six = [
        pt(2.0, 30.0),
        pt(8.0, 42.0),
        pt(16.0, 31.0),
        pt(24.0, 44.0),
        pt(31.0, 33.0),
        pt(38.0, 41.0),
    ];
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    check_curve(
        &mut h,
        CurveKind::ControlSpline,
        &six,
        |t| t.options_mut().degree = 5,
        |s| {
            s.add_spline(5, &six, None, None).unwrap();
        },
    );
}

#[test]
fn conic_matches_the_sketch_output() {
    let mut h = open();
    let (a, b, apex) = (pt(2.0, 3.0), pt(30.0, 5.0), pt(15.0, 22.0));
    check_curve(
        &mut h,
        CurveKind::Conic,
        &[a, b, apex],
        |_| {},
        |s| {
            s.add_conic(a, apex, b, 0.5).unwrap();
        },
    );
    // Rho from the dialog.
    let (a, b, apex) = (pt(2.0, 33.0), pt(30.0, 35.0), pt(15.0, 48.0));
    check_curve(
        &mut h,
        CurveKind::Conic,
        &[a, b, apex],
        |t| t.options_mut().rho = 0.3,
        |s| {
            s.add_conic(a, apex, b, 0.3).unwrap();
        },
    );
}

#[test]
fn spline_end_snaps_to_existing_geometry() {
    let mut h = open();
    // A line, then a fit spline that starts on its end point.
    start(&mut h, CreateKind::Point.def().id);
    click(&mut h, pt(10.0, 10.0));
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    let existing = sketch(&h).entities().map(|(id, _)| id).next().unwrap();
    start(&mut h, CurveKind::FitSpline.def().id);
    for p in [pt(10.0, 10.0), pt(22.0, 18.0), pt(31.0, 7.0)] {
        click(&mut h, p);
    }
    h.key(egui::Key::Enter);
    h.drive_until_idle();
    let s = sketch(&h);
    let first = match &s.entity(curves(&s)[0]).unwrap().kind {
        EntityKind::Spline(SplineDef::Fit { points, .. }) => points[0],
        k => panic!("{k:?}"),
    };
    assert!(
        s.constraints().any(|(_, c)| {
            let e = c.kind.entities();
            e.contains(&first) && e.contains(&existing)
        }),
        "the snapped start is constrained to the point"
    );
}

#[test]
fn esc_mid_curve_leaves_the_sketch_unchanged() {
    let mut h = open();
    for kind in CurveKind::ALL {
        let (before, depth) = (json(&sketch(&h)), applied(&h));
        start(&mut h, kind.def().id);
        click(&mut h, pt(5.0, 5.0));
        click(&mut h, pt(18.0, 12.0));
        h.key(egui::Key::Escape);
        h.drive_until_idle();
        assert_eq!(
            h.app().active_tool(),
            Some(kind.def().id),
            "first Esc drops picks"
        );
        assert_eq!(
            h.app_mut().active_tool_as::<CurveTool>().unwrap().picks(),
            0
        );
        h.key(egui::Key::Escape);
        h.drive_until_idle();
        assert_ne!(
            h.app().active_tool(),
            Some(kind.def().id),
            "second Esc leaves"
        );
        assert_eq!(json(&sketch(&h)), before, "{kind:?}");
        assert_eq!(applied(&h), depth, "{kind:?}");
    }
}

// ---- text ------------------------------------------------------------------------------------

fn noto() -> FontSet {
    let fam = text::discover_fonts(&[fixtures("fonts")]);
    assert_eq!(fam.len(), 1, "{fam:?}");
    text::load_family(&fam[0]).unwrap()
}

/// Starts Text with the fixture fonts and waits for them.
fn start_text(h: &mut AppHarness) {
    text::set_font_dirs(Some(vec![fixtures("fonts")]));
    start(h, TEXT_DEF.id);
    let t = h.app_mut().active_tool_as::<TextTool>().unwrap();
    assert_eq!(t.loaded_font(), Some("NotoSans-ascii"), "{t:?}");
    let fam = &t.families().unwrap()[0];
    assert!(fam.bold.is_some() && fam.italic.is_some(), "{fam:?}");
}

#[test]
fn text_agb_gives_three_outer_profiles_with_four_holes() {
    let mut h = open();
    let before = applied(&h);
    let mut want = sketch(&h);
    start_text(&mut h);
    // OK waits for the placement.
    assert!(
        h.app_mut()
            .active_tool_as::<TextTool>()
            .unwrap()
            .problem()
            .is_some_and(|p| p.contains("click"))
    );
    click(&mut h, pt(5.0, 8.0));
    let at = match h.app_mut().active_tool_as::<TextTool>().unwrap().placed() {
        Some(TextAt::Point(p)) => p,
        other => panic!("{other:?}"),
    };
    assert!(at.distance(pt(5.0, 8.0)) < EPS);
    {
        let t = h.app_mut().active_tool_as::<TextTool>().unwrap();
        let f = t.form_mut();
        f.text = "AgB".to_owned();
        f.height = "10 mm".to_owned();
    }
    h.drive_until_idle();
    assert_eq!(applied(&h), before, "nothing before OK");
    assert!(
        h.app().tool_overlays().primitive_count() > 0,
        "the outline is previewed"
    );
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
    assert_eq!(applied(&h), before + 1, "one undo entry");
    assert_eq!(h.document().undo_label(), Some("Text"));
    assert_ne!(
        h.app().active_tool(),
        Some(TEXT_DEF.id),
        "OK closes the tool"
    );

    // The same block as SK-10 makes, with anchor and direction locked.
    let block = TextBlock::create(
        &mut want,
        &noto(),
        TextSpec::new("AgB", 10.0, "NotoSans-ascii"),
        &TextPlacement::Free {
            anchor: at,
            angle: 0.0,
        },
    )
    .unwrap();
    let got = sketch(&h);
    assert_same(&got, &want, "Text");
    for p in [block.anchor, block.direction] {
        let EntityKind::Point { x, y } = got.entity(p).unwrap().kind else {
            panic!()
        };
        assert!(got.params().flags(x).locked && got.params().flags(y).locked);
    }
    assert!(
        block
            .curves
            .iter()
            .all(|c| got.entity(*c).unwrap().origin == EntityOrigin::Imported)
    );

    // Done-when 2: 3 outer profiles carrying 4 holes, plus the 4 counters; no DOF added.
    let s = session(&h);
    let profiles = &s.profiles().profiles;
    let outer: Vec<_> = profiles.iter().filter(|p| !p.holes.is_empty()).collect();
    let holes: usize = outer.iter().map(|p| p.holes.len()).sum();
    assert_eq!(profiles.len(), 7, "{:?}", s.profiles().issues);
    assert_eq!((outer.len(), holes), (3, 4));
    let regions = block.regions(s.profiles());
    assert_eq!((regions.solid.len(), regions.counters.len()), (3, 4));
    assert_eq!(s.dof().map(|d| d.dof), Some(0));
    eprintln!(
        "UI-18 text AgB: {} curves, {} points, net solid area {:.9} mm2",
        block.curves.len(),
        block.points.len(),
        outer.iter().map(|p| p.fingerprint.area).sum::<f64>()
    );
}

#[test]
fn text_along_a_circle_and_cancel() {
    let mut h = open();
    // A circle to follow.
    start(&mut h, CreateKind::CircleCenter.def().id);
    click(&mut h, pt(20.0, 15.0));
    click(&mut h, pt(45.0, 15.0));
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    let circle = curves(&sketch(&h))[0];

    // Cancel leaves the sketch as it was.
    let (before, depth) = (json(&sketch(&h)), applied(&h));
    start_text(&mut h);
    click(&mut h, pt(5.0, 5.0));
    h.kittest().get_by_label("Cancel").click();
    h.drive_until_idle();
    assert_ne!(h.app().active_tool(), Some(TEXT_DEF.id));
    assert_eq!((json(&sketch(&h)), applied(&h)), (before, depth));

    // Along path: the click picks the circle.
    start_text(&mut h);
    h.app_mut()
        .active_tool_as::<TextTool>()
        .unwrap()
        .form_mut()
        .along_path = true;
    h.drive_until_idle();
    click(&mut h, pt(20.0, 40.0));
    assert_eq!(
        h.app_mut().active_tool_as::<TextTool>().unwrap().placed(),
        Some(TextAt::Curve(circle))
    );
    h.key(egui::Key::Enter);
    h.drive_until_idle();
    assert_eq!(applied(&h), depth + 1);
    let s = sketch(&h);
    let glyphs: Vec<_> = curves(&s)
        .into_iter()
        .filter(|c| s.entity(*c).unwrap().origin == EntityOrigin::Imported)
        .collect();
    assert!(!glyphs.is_empty());
    // "Text" sits on the circle: every outline point is near radius 25 (cap height 5).
    for c in glyphs {
        for p in amg_ui::sketch::view::sample(&s.curve(c).unwrap()) {
            let r = p.distance(pt(20.0, 15.0));
            assert!((18.0..=32.0).contains(&r), "{r}");
        }
    }
}

// ---- insert DXF / SVG ---------------------------------------------------------------------------

fn insert_harness() -> (AppHarness, std::sync::Arc<FakeFileDialog>) {
    let mut h = open();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    h.drive_until_idle();
    (h, fake)
}

fn insert_tool(h: &mut AppHarness) -> &mut InsertTool {
    h.app_mut().active_tool_as::<InsertTool>().unwrap()
}

#[test]
fn insert_dxf_shows_and_inserts_the_expected_entity_count() {
    let (mut h, fake) = insert_harness();
    let before = applied(&h);
    fake.answer(Some(fixtures("import/rect_hole_r12.dxf")));
    start(&mut h, InsertKind::Dxf.def().id);
    let req = fake.requests();
    assert_eq!(req.len(), 1);
    assert_eq!(req[0].filters[0].extensions, vec!["dxf".to_owned()]);
    // Done-when 3: the dialog shows the 8 curves (5 on PART, 3 on TRI).
    let summary = insert_tool(&mut h).summary().cloned().expect("previewed");
    assert_eq!(summary.curves, 8);
    assert!((summary.size.0 - 220.0).abs() < 1e-9 && (summary.size.1 - 60.0).abs() < 1e-9);
    assert!(
        h.kittest().query_by_label_contains("8 curves").is_some(),
        "the dialog shows the count"
    );
    assert!(h.app().tool_overlays().primitive_count() >= 8, "preview");
    // The file origin goes where the view is clicked.
    click(&mut h, pt(5.0, -3.0));
    let offset = insert_tool(&mut h).offset();
    assert!(offset.distance(pt(5.0, -3.0)) < EPS);
    assert_eq!(applied(&h), before, "nothing before OK");
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
    assert_eq!(applied(&h), before + 1, "one undo entry");
    assert_eq!(h.document().undo_label(), Some("Insert DXF"));
    assert_ne!(h.app().active_tool(), Some(InsertKind::Dxf.def().id));

    let s = sketch(&h);
    let c = curves(&s);
    assert_eq!(c.len(), 8);
    assert!(
        c.iter()
            .all(|e| s.entity(*e).unwrap().origin == EntityOrigin::Imported)
    );
    let min = c
        .iter()
        .flat_map(|e| amg_ui::sketch::view::sample(&s.curve(*e).unwrap()))
        .fold(pt(f64::INFINITY, f64::INFINITY), Point2::min);
    assert!(min.distance(pt(10.0, 20.0) + offset) < 1e-9, "{min:?}");
    // Plate with a hole, the disc in the hole, the triangle.
    assert_eq!(session(&h).profiles().profiles.len(), 3);
    eprintln!(
        "UI-18 DXF insert: {} curves, {} merged ends, bbox min {min:?}",
        c.len(),
        summary.merged
    );
}

#[test]
fn insert_svg_in_inches_and_with_a_unit_override() {
    let (mut h, fake) = insert_harness();
    fake.answer(Some(fixtures("import/rounded_rect_inch.svg")));
    start(&mut h, InsertKind::Svg.def().id);
    let s = insert_tool(&mut h).summary().cloned().unwrap();
    assert_eq!(s.curves, 8, "4 lines and 4 arcs");
    assert!((s.size.0 - 20.0 * 2.54).abs() < 1e-4 && (s.size.1 - 12.0 * 2.54).abs() < 1e-4);
    // Units: read the file's pixels as mm instead (the preview import runs again).
    let px = s.scale_to_mm;
    insert_tool(&mut h).set_units(Some(LengthUnit::Millimetre), 2.0);
    h.drive_until_idle();
    let o = insert_tool(&mut h).summary().cloned().unwrap();
    assert!((o.scale_to_mm - 2.0).abs() < 1e-12, "{o:?}");
    assert!((o.size.0 / s.size.0 - 2.0 / px).abs() < 1e-6);
    h.key(egui::Key::Enter);
    h.drive_until_idle();
    assert_eq!(h.document().undo_label(), Some("Insert SVG"));
    let sk = sketch(&h);
    assert_eq!(curves(&sk).len(), 8);
    assert_eq!(session(&h).profiles().profiles.len(), 1);
}

#[test]
fn insert_cancelled_in_the_file_dialog_or_the_tool_dialog_changes_nothing() {
    let (mut h, fake) = insert_harness();
    let (before, depth) = (json(&sketch(&h)), applied(&h));
    fake.answer(None);
    h.run_command(InsertKind::Dxf.def().id);
    h.drive_until_idle();
    assert_ne!(h.app().active_tool(), Some(InsertKind::Dxf.def().id));
    fake.answer(Some(fixtures("import/rect_hole_r12.dxf")));
    start(&mut h, InsertKind::Dxf.def().id);
    h.kittest().get_by_label("Cancel").click();
    h.drive_until_idle();
    assert_ne!(h.app().active_tool(), Some(InsertKind::Dxf.def().id));
    fake.answer(Some(fixtures("import/rounded_rect_inch.svg")));
    start(&mut h, InsertKind::Svg.def().id);
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert_ne!(h.app().active_tool(), Some(InsertKind::Svg.def().id));
    assert_eq!((json(&sketch(&h)), applied(&h)), (before, depth));
}

// ---- reachability, Canvas, Project to Surface, Intersection Curve -----------------------------

fn settle(h: &mut AppHarness) {
    for _ in 0..4 {
        h.kittest().step();
    }
}

/// Opens toolbar dropdown `menu` until `probe` shows (a click may only close another popup).
fn open_menu(h: &mut AppHarness, menu: &str, probe: &str) {
    for _ in 0..4 {
        if h.kittest()
            .query_all_by_label_contains(probe)
            .next()
            .is_some()
        {
            return;
        }
        h.kittest().get_by_label(menu).click();
        settle(h);
    }
    panic!("{probe} in {menu}");
}

/// Every UI-18 tool from the S-key search; the toolbar dropdowns list them.
#[test]
fn every_tool_is_in_the_toolbar_and_the_s_key_search() {
    let mut h = open();
    let tools: Vec<(CmdId, &str)> = CurveKind::ALL
        .iter()
        .map(|k| (k.def().id, k.def().label))
        .chain([(TEXT_DEF.id, TEXT_DEF.label)])
        .chain(InsertKind::ALL.iter().map(|k| (k.def().id, k.def().label)))
        .chain([(
            ProjectKind::IntersectionCurve.def().id,
            ProjectKind::IntersectionCurve.def().label,
        )])
        .collect();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    for (id, label) in &tools {
        h.run_command(SKETCH_SELECT_CMD);
        h.kittest().key_press(egui::Key::S);
        settle(&mut h);
        assert!(h.app().search().is_open(), "{label}");
        h.kittest().event(egui::Event::Text((*label).to_owned()));
        settle(&mut h);
        assert_eq!(
            h.app().search().results().first().map(|r| r.id),
            Some(*id),
            "{label}"
        );
        if InsertKind::from_id(*id).is_some() {
            fake.answer(Some(fixtures("import/rect_hole_r12.dxf")));
        }
        h.key(egui::Key::Enter);
        h.drive_until_idle();
        assert_eq!(h.app().active_tool(), Some(*id), "{label}");
    }
    h.run_command(SKETCH_SELECT_CMD);
    h.drive_until_idle();
    // Create ▸ (splines, conic, text, intersection curve, project to surface).
    open_menu(&mut h, "CREATE ⏷", "Conic Curve");
    for label in [
        "Fit Point Spline",
        "Control Point Spline",
        "Conic Curve",
        "Text",
        "Intersection Curve",
        "Project to Surface",
    ] {
        assert!(
            h.kittest()
                .query_all_by_label_contains(label)
                .next()
                .is_some(),
            "{label} in CREATE"
        );
    }
    // Insert ▸ DXF, SVG, Canvas (no Esc: with nothing to cancel it would finish the sketch).
    open_menu(&mut h, "INSERT ⏷", "Insert DXF");
    for label in ["Insert DXF", "Insert SVG", "Canvas"] {
        assert!(
            h.kittest()
                .query_all_by_label_contains(label)
                .next()
                .is_some(),
            "{label} in INSERT"
        );
    }
}

/// Canvas waits for S12 IO-10 and Project to Surface for S03: both are disabled, say why, and
/// running them changes nothing.
#[test]
fn canvas_and_project_to_surface_are_disabled_with_the_reason() {
    let mut h = open();
    let (before, depth) = (json(&sketch(&h)), applied(&h));
    for (def, why, menu) in [
        (CANVAS_DEF, CANVAS_PENDING, "INSERT ⏷"),
        (
            PROJECT_TO_SURFACE_DEF,
            PROJECT_TO_SURFACE_PENDING,
            "CREATE ⏷",
        ),
    ] {
        h.run_command(SKETCH_SELECT_CMD);
        h.drive_until_idle();
        h.run_command(def.id);
        h.drive_until_idle();
        assert_ne!(h.app().active_tool(), Some(def.id), "{}", def.label);
        open_menu(&mut h, menu, def.label);
        let item = h
            .kittest()
            .query_all_by_label_contains(def.label)
            .last()
            .unwrap_or_else(|| panic!("{} in {menu}", def.label));
        assert!(
            item.accesskit_node().is_disabled(),
            "{} is disabled",
            def.label
        );
        let hover = item.rect().center();
        h.hover_at(hover);
        for _ in 0..80 {
            h.kittest().step();
        }
        assert!(
            h.kittest().query_by_label_contains(why).is_some(),
            "{} explains why",
            def.label
        );
    }
    assert_eq!((json(&sketch(&h)), applied(&h)), (before, depth));
}

#[cfg(feature = "occt")]
mod occt {
    use super::*;
    use amg_doc::stub::ProfileKey;
    use amg_doc::{Command, CreatedId, Document, EntityRef, FeatureBox, FeatureId, SketchId};
    use amg_features::sketch::{PlaneInput, ProjectionMode, SketchFeature};
    use amg_features::solid::{BodyOp, Extrude, OpTarget};
    use amg_sketch::build;
    use amg_ui::sketch::{ProjectOutcome, ProjectTool};

    fn jobs() -> &'static amg_jobs::JobSystem {
        static JOBS: std::sync::OnceLock<amg_jobs::JobSystem> = std::sync::OnceLock::new();
        JOBS.get_or_init(|| amg_jobs::JobSystem::new(amg_jobs::JobSystemConfig::default()).unwrap())
    }

    fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
        let root = doc.design().root();
        let out = doc
            .apply(Command::AddFeature {
                at: None,
                feature: f,
                context: root,
                name: None,
            })
            .unwrap();
        out.created
            .iter()
            .find_map(|c| match c {
                CreatedId::Feature(f) => Some(*f),
                _ => None,
            })
            .unwrap()
    }

    /// A 40 × 20 rectangle centred on the origin of XY, extruded 30 mm, and an empty sketch on
    /// XZ, which cuts the box in half.
    fn box_doc() -> (Document, FeatureId) {
        amg_features::solid::link();
        let mut doc = Document::new("ui18-box");
        let mut rect = SketchFeature::new(PlaneInput::OriginXY);
        rect.edit_sketch(|s| build::rectangle_2pt(s, pt(-20.0, -10.0), pt(20.0, 10.0)))
            .unwrap();
        let rect = add(&mut doc, FeatureBox::new(rect));
        doc.recompute_blocking(jobs()).unwrap();
        let g = doc.evaluated().sketch(SketchId(rect)).unwrap();
        let pr = &g.profiles.profiles[0];
        let profile = EntityRef::Profile {
            sketch: SketchId(rect),
            profile: ProfileKey(pr.id.0),
            fingerprint: Some(amg_doc::naming::ProfileFp(pr.fingerprint.clone())),
        };
        let e = Extrude::distance(
            vec![profile],
            "30 mm",
            OpTarget {
                op: BodyOp::NewBody,
                participants: Vec::new(),
            },
        );
        add(&mut doc, FeatureBox::new(e));
        let sketch = add(
            &mut doc,
            FeatureBox::new(SketchFeature::new(PlaneInput::OriginXZ)),
        );
        doc.recompute_blocking(jobs()).unwrap();
        (doc, sketch)
    }

    #[test]
    fn intersection_curve_of_the_top_face_with_the_sketch_plane() {
        let (doc, sketch_id) = box_doc();
        let mut h = AppHarness::builder()
            .size(egui::vec2(1400.0, 900.0))
            .build();
        let id = h.app_mut().add_document("ui18".into(), doc);
        h.app_mut().activate(id);
        h.drive_until_idle();
        h.app_mut().edit_feature(sketch_id);
        h.drive_until_idle();
        // From above and in front, so the top face (z = 30) is visible.
        h.app_mut().active_document_mut().camera = Camera {
            eye: Point3::new(0.0, -90.0, 110.0),
            target: Point3::new(0.0, 0.0, 15.0),
            up: amg_core::Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
        h.drive_until_idle();
        let before = applied(&h);
        let kind = ProjectKind::IntersectionCurve;
        start(&mut h, kind.def().id);
        let top = h.world_to_screen(Point3::new(6.0, 4.0, 30.0));
        h.click_at(top, PRIM, NONE);
        h.drive_until_idle();
        let tool = h.app_mut().active_tool_as::<ProjectTool>().unwrap();
        let Some(ProjectOutcome::Added(created)) = tool.last().cloned() else {
            panic!("intersected: {:?}", tool.last());
        };
        assert_eq!(applied(&h), before + 1, "one undo entry");
        assert_eq!(h.document().undo_label(), Some("Intersection Curve"));
        let s = session(&h);
        let link = s.working().links.values().next().unwrap();
        assert_eq!(link.mode, ProjectionMode::IntersectionCurve);
        // The click picks the body (bodies win over their faces when the filter takes both):
        // its section by y = 0 is the 40 x 30 rectangle, x from -20 to 20, height 0 to 30.
        assert!(
            matches!(&link.source, EntityRef::Body(_)),
            "{:?}",
            link.source
        );
        let d = s.display();
        assert_eq!(created.len(), 4, "{created:?}");
        let mut length = 0.0;
        for e in &created {
            assert!(matches!(
                d.entity(*e).unwrap().kind,
                EntityKind::Line { .. }
            ));
            assert!(matches!(
                d.entity(*e).unwrap().origin,
                EntityOrigin::Projected(_)
            ));
            let c = d.curve(*e).unwrap();
            let (a, b) = (c.eval(c.param_range().0), c.eval(c.param_range().1));
            length += a.distance(b);
            for q in [a, b] {
                assert!(
                    (q.x.abs() - 20.0).abs() < 1e-6
                        || q.y.abs() < 1e-6
                        || (q.y.abs() - 30.0).abs() < 1e-6
                );
                assert!(
                    q.x.abs() <= 20.0 + 1e-6 && q.y.abs() <= 30.0 + 1e-6,
                    "{q:?}"
                );
            }
        }
        assert!((length - 140.0).abs() < 1e-6, "{length}");
        eprintln!(
            "UI-18 intersection curve: {} lines, perimeter {length:.9} mm",
            created.len()
        );
    }
}
