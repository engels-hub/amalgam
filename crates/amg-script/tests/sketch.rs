//! SCR-10: sketch scripting through `amg_script::sketch` (Python-free). One test per Done-when
//! item, plus the edit-block behaviour around them. The Python surface is tested by
//! `tests/py/test_sketch.py`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::f64::consts::PI;
use std::time::Instant;

use amg_core::Point2;
use amg_doc::{Command, CreatedId, Expr, ExprSrc, FeatureBox, FeatureId, ParamId, SketchId};
use amg_jobs::CancelToken;
use amg_script::ScriptError;
use amg_script::host::ScriptDoc;
use amg_script::sketch::{self, PlaneInput, PointArg, SketchEdit, SketchEditor, SketchFeature};
use amg_sketch::solve::{GroupKind, SolveStatus};
use amg_sketch::{ConstraintKind, DimensionKind, EntityId, EntityKind, HvTarget, Profile, Sketch};

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn new_doc() -> ScriptDoc {
    ScriptDoc::new("sketch", common::jobs())
}

fn add_param(doc: &mut ScriptDoc, name: &str, expr: &str) -> ParamId {
    let out = doc
        .apply(
            "Add parameter",
            vec![Command::AddParam {
                name: name.to_owned(),
                expr: expr.to_owned(),
                unit: None,
                comment: String::new(),
            }],
        )
        .unwrap();
    match out[0].created[0] {
        CreatedId::Param(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn set_param(doc: &mut ScriptDoc, id: ParamId, expr: &str) {
    doc.apply(
        "Edit parameter",
        vec![Command::SetParamExpr {
            id,
            expr: expr.to_owned(),
        }],
    )
    .unwrap();
}

fn add_sketch(doc: &mut ScriptDoc) -> FeatureId {
    let root = doc.document().design().root();
    let out = doc
        .apply(
            "Create Sketch",
            vec![sketch::new_command(PlaneInput::OriginXY, root, None)],
        )
        .unwrap();
    out[0]
        .created
        .iter()
        .find_map(|c| match c {
            CreatedId::Feature(f) => Some(*f),
            _ => None,
        })
        .unwrap()
}

fn lines(s: &Sketch, ids: &[EntityId]) -> Vec<EntityId> {
    ids.iter()
        .copied()
        .filter(|&e| matches!(s.entity(e).map(|e| &e.kind), Some(EntityKind::Line { .. })))
        .collect()
}

fn line_ends(s: &Sketch, l: EntityId) -> (EntityId, EntityId) {
    match s.entity(l).unwrap().kind {
        EntityKind::Line { start, end } => (start, end),
        ref k => panic!("{k:?}"),
    }
}

/// What the Done-when 1 script draws, deliberately off size so the solve must move it.
struct Drawn {
    bottom: EntityId,
    circle: EntityId,
    center: EntityId,
}

/// A fully constrained 40 × 20 rectangle (corner fixed at the origin, two length dimensions)
/// with a circle centred by a midpoint constraint on a construction diagonal and its diameter
/// driven by the parameter `d`. The geometry is drawn off size (38 × 21, circle Ø6 off centre).
fn draw_plate(ed: &mut SketchEditor) -> Drawn {
    let r = ed.rectangle(p(0.0, 0.0), p(38.0, 21.0), false).unwrap();
    let s = ed.sketch();
    let ls = lines(s, &r.entities);
    assert_eq!(ls.len(), 4);
    let (bottom, right) = (ls[0], ls[1]);
    let (p0, _) = line_ends(s, bottom);
    let (_, p2) = line_ends(s, right);
    ed.constraint(ConstraintKind::Fix { entity: p0 }).unwrap();
    ed.dimension(
        DimensionKind::Length { line: bottom },
        Some(inline("40 mm")),
    )
    .unwrap();
    ed.dimension(DimensionKind::Length { line: right }, Some(inline("20 mm")))
        .unwrap();
    let diag = ed
        .line(PointArg::Entity(p0), PointArg::Entity(p2), true)
        .unwrap();
    let diag = *diag.entities.last().unwrap();
    let c = ed.circle(PointArg::At(p(17.0, 12.0)), 3.0, false).unwrap();
    let (center, circle) = (c.entities[0], c.entities[1]);
    ed.constraint(ConstraintKind::Midpoint {
        point: center,
        line: diag,
    })
    .unwrap();
    ed.dimension(DimensionKind::Diameter { curve: circle }, Some(inline("d")))
        .unwrap();
    Drawn {
        bottom,
        circle,
        center,
    }
}

fn solved(doc: &mut ScriptDoc, id: FeatureId) -> std::sync::Arc<amg_doc::stub::SketchGeom> {
    let eval = doc.evaluated(&CancelToken::new()).unwrap();
    eval.sketch(SketchId(id)).cloned().unwrap()
}

/// Profile areas, sorted ascending.
fn areas(profiles: &[Profile]) -> Vec<f64> {
    let mut a: Vec<f64> = profiles.iter().map(|p| p.fingerprint.area).collect();
    a.sort_by(f64::total_cmp);
    a
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

fn feature_json(doc: &ScriptDoc, id: FeatureId) -> String {
    let (f, _) = sketch::sketch_feature(doc.document().design(), id).unwrap();
    serde_json::to_string(f).unwrap()
}

/// The Done-when 1 design: `d = 8 mm` and the plate sketch.
fn plate() -> (ScriptDoc, FeatureId, ParamId, Drawn) {
    let mut doc = new_doc();
    let d = add_param(&mut doc, "d", "8 mm");
    let id = add_sketch(&mut doc);
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let drawn = draw_plate(&mut ed);
    let rep = ed.commit(&mut doc, "Plate").unwrap();
    assert!(rep.committed);
    assert_eq!(rep.status, Some(SolveStatus::Converged));
    (doc, id, d, drawn)
}

#[test]
fn dw1_constrained_plate_with_a_parameter_driven_hole() {
    let (mut doc, id, d, drawn) = plate();
    let g = solved(&mut doc, id);
    assert_eq!(g.report.status, SolveStatus::Converged);
    assert_eq!(sketch::dof(&g.sketch), Some(0), "fully constrained");
    // The solve moved the geometry: a 40 × 20 rectangle with the circle at its centre.
    let c = g.sketch.point(drawn.center).unwrap();
    assert!(
        (c.x - 20.0).abs() < 1e-9 && (c.y - 10.0).abs() < 1e-9,
        "{c:?}"
    );
    assert_eq!(g.profiles.profiles.len(), 2);
    let a = areas(&g.profiles.profiles);
    let (hole, plate) = (16.0 * PI, 800.0 - 16.0 * PI);
    assert!(rel(a[0], hole) < 1e-9, "{} vs {hole}", a[0]);
    assert!(rel(a[1], plate) < 1e-9, "{} vs {plate}", a[1]);
    // The diameter is driven by `d` (the command layer made a model parameter `d<n> = d`).
    let (f, _) = sketch::sketch_feature(doc.document().design(), id).unwrap();
    let dia = f
        .sketch
        .constraints()
        .find(|(_, c)| matches!(&c.kind, ConstraintKind::Dimension(x) if matches!(x.kind, DimensionKind::Diameter { curve } if curve == drawn.circle)))
        .map(|(c, _)| c)
        .unwrap();
    let expr = f.dims.get(&dia).unwrap();
    let design = doc.document().design();
    let src = match expr {
        Expr::Param(pid) => design.params().get(*pid).unwrap().expr.as_str().to_owned(),
        Expr::Inline(s) => s.0.clone(),
    };
    assert_eq!(src.trim(), "d", "{expr:?}");

    // Changing `d` re-solves.
    set_param(&mut doc, d, "10 mm");
    let g = solved(&mut doc, id);
    assert_eq!(g.report.status, SolveStatus::Converged);
    let a = areas(&g.profiles.profiles);
    let (hole, plate) = (25.0 * PI, 800.0 - 25.0 * PI);
    assert!(rel(a[0], hole) < 1e-9, "{} vs {hole}", a[0]);
    assert!(rel(a[1], plate) < 1e-9, "{} vs {plate}", a[1]);
    let c = g.sketch.point(drawn.center).unwrap();
    assert!((c.x - 20.0).abs() < 1e-9 && (c.y - 10.0).abs() < 1e-9);
    let len = {
        let (a, b) = line_ends(&g.sketch, drawn.bottom);
        g.sketch
            .point(a)
            .unwrap()
            .distance(g.sketch.point(b).unwrap())
    };
    assert!((len - 40.0).abs() < 1e-9);
}

#[test]
fn dw1_center_rectangle_variant() {
    // The same plate from `center_rectangle` + a circle on its centre point.
    let mut doc = new_doc();
    add_param(&mut doc, "d", "8 mm");
    let id = add_sketch(&mut doc);
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let r = ed
        .center_rectangle(p(1.0, -1.0), 37.0, 23.0, false)
        .unwrap();
    let center = *r.entities.last().unwrap();
    let ls = lines(ed.sketch(), &r.entities);
    assert_eq!(ls.len(), 5, "4 sides and the construction diagonal");
    ed.constraint(ConstraintKind::Fix { entity: center })
        .unwrap();
    ed.dimension(DimensionKind::Length { line: ls[0] }, Some(inline("40 mm")))
        .unwrap();
    ed.dimension(DimensionKind::Length { line: ls[1] }, Some(inline("20 mm")))
        .unwrap();
    let c = ed.circle(PointArg::Entity(center), 3.0, false).unwrap();
    assert_eq!(c.entities.len(), 1, "no new centre point");
    ed.dimension(
        DimensionKind::Diameter {
            curve: c.entities[0],
        },
        Some(inline("d")),
    )
    .unwrap();
    ed.commit(&mut doc, "Plate").unwrap();
    let g = solved(&mut doc, id);
    assert_eq!(sketch::dof(&g.sketch), Some(0));
    let a = areas(&g.profiles.profiles);
    assert_eq!(a.len(), 2);
    assert!(rel(a[0], 16.0 * PI) < 1e-9 && rel(a[1], 800.0 - 16.0 * PI) < 1e-9);
}

#[test]
fn dw2_a_conflicting_constraint_raises_and_changes_nothing() {
    let (mut doc, id, _, drawn) = plate();
    let before = feature_json(&doc, id);
    let applied = doc.document().history().stack().applied();
    let revision = doc.document().history().revision();

    // The bottom line is horizontal; making it vertical contradicts that.
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let extra = ed.point(p(5.0, 5.0), false).unwrap();
    let vertical = ed
        .constraint(ConstraintKind::Vertical(HvTarget::Line(drawn.bottom)))
        .unwrap();
    let err = ed.commit(&mut doc, "Bad").unwrap_err();
    let ScriptError::SketchSolve(diag) = &err else {
        panic!("{err:?}");
    };
    assert_eq!(diag.status, SolveStatus::Inconsistent, "{}", diag.message);
    let conflicting: Vec<_> = diag
        .groups
        .iter()
        .filter(|g| g.kind == GroupKind::Conflicting)
        .collect();
    assert!(
        conflicting
            .iter()
            .any(|g| g.constraints.contains(&vertical)),
        "{diag:?}"
    );
    let msg = err.to_string();
    assert!(msg.contains("contradict"), "{msg}");
    assert!(
        msg.contains(&format!("c{} (vertical)", vertical.0)),
        "{msg}"
    );
    assert!(msg.contains("unchanged"), "{msg}");
    // Sketch and undo stack unchanged.
    assert_eq!(feature_json(&doc, id), before);
    assert_eq!(doc.document().history().stack().applied(), applied);
    assert_eq!(doc.document().history().revision(), revision);
    assert!(!doc.document().history().can_redo());
    let (f, _) = sketch::sketch_feature(doc.document().design(), id).unwrap();
    assert!(f.sketch.entity(extra).is_none());

    // A dimension that contradicts another dimension: the same.
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let (a, b) = line_ends(ed.sketch(), drawn.bottom);
    ed.dimension(
        DimensionKind::HorizontalDistance {
            a,
            b,
            side: amg_sketch::Side::Positive,
        },
        Some(inline("30 mm")),
    )
    .unwrap();
    let err = ed.commit(&mut doc, "Bad").unwrap_err();
    assert!(
        matches!(err, ScriptError::SketchSolve(ref d) if d.status == SolveStatus::Inconsistent)
    );
    assert_eq!(feature_json(&doc, id), before);
    assert_eq!(doc.document().history().stack().applied(), applied);

    // A redundant one (a second horizontal) is refused too: Fusion refuses over-constraining.
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    ed.constraint(ConstraintKind::Horizontal(HvTarget::Line(drawn.bottom)))
        .unwrap();
    let err = ed.commit(&mut doc, "Bad").unwrap_err();
    let ScriptError::SketchSolve(d) = &err else {
        panic!("{err:?}");
    };
    assert_eq!(d.status, SolveStatus::ConvergedRedundant, "{}", d.message);
    assert!(d.groups.iter().any(|g| g.kind == GroupKind::Redundant));
    assert_eq!(feature_json(&doc, id), before);
    assert_eq!(doc.document().history().stack().applied(), applied);

    // The design still evaluates to the plate.
    let g = solved(&mut doc, id);
    assert_eq!(g.report.status, SolveStatus::Converged);
    assert_eq!(g.profiles.profiles.len(), 2);
}

#[test]
fn a_refused_call_changes_nothing_and_a_broken_sketch_stays_editable() {
    let mut doc = new_doc();
    let id = add_sketch(&mut doc);
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let l = ed.line(PointArg::At(p(0.0, 0.0)), PointArg::At(p(10.0, 0.0)), false);
    let l = *l.unwrap().entities.last().unwrap();
    let n = ed.sketch().entities().count();
    // Degenerate rectangle, unknown entity, wrong kind: refused, working copy unchanged.
    assert!(matches!(
        ed.rectangle(p(0.0, 0.0), p(0.0, 5.0), false),
        Err(ScriptError::Sketch(_))
    ));
    assert!(matches!(
        ed.circle(PointArg::Entity(l), 2.0, false),
        Err(ScriptError::Sketch(_))
    ));
    assert!(matches!(
        ed.constraint(ConstraintKind::Horizontal(HvTarget::Line(EntityId(999)))),
        Err(ScriptError::Sketch(_))
    ));
    assert_eq!(ed.sketch().entities().count(), n);
    ed.commit(&mut doc, "Line").unwrap();

    // A sketch that is already contradictory (made by a raw command) may still be edited.
    let (f, _) = sketch::sketch_feature(doc.document().design(), id).unwrap();
    let mut broken: SketchFeature = f.clone();
    // Horizontal and vertical alone would collapse the line to a point; with a length they
    // contradict each other.
    broken
        .apply(SketchEdit::Batch(vec![
            SketchEdit::AddConstraint {
                kind: ConstraintKind::Horizontal(HvTarget::Line(l)),
                expr: None,
            },
            SketchEdit::AddConstraint {
                kind: ConstraintKind::Vertical(HvTarget::Line(l)),
                expr: None,
            },
            SketchEdit::AddConstraint {
                kind: ConstraintKind::Dimension(amg_sketch::Dimension {
                    kind: DimensionKind::Length { line: l },
                    value: 10.0,
                    driving: true,
                    label_pos: p(0.0, 0.0),
                }),
                expr: Some(inline("10 mm")),
            },
        ]))
        .unwrap();
    doc.apply(
        "Break",
        vec![Command::EditFeature {
            id,
            feature: FeatureBox::new(broken),
        }],
    )
    .unwrap();
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    ed.point(p(3.0, 3.0), false).unwrap();
    let rep = ed.commit(&mut doc, "Point").unwrap();
    assert!(rep.committed);
    assert_eq!(rep.status, Some(SolveStatus::Inconsistent));
}

#[test]
fn dw3_one_block_is_one_undo_entry() {
    let mut doc = new_doc();
    add_param(&mut doc, "d", "8 mm");
    let id = add_sketch(&mut doc);
    let empty = feature_json(&doc, id);
    let applied = doc.document().history().stack().applied();
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    draw_plate(&mut ed);
    assert_eq!(
        ed.edits(),
        8,
        "rectangle, fix, 2 lengths, diagonal, circle, midpoint, diameter"
    );
    let rep = ed.commit(&mut doc, "Plate").unwrap();
    assert_eq!(doc.document().history().stack().applied(), applied + 1);
    assert_eq!(doc.document().undo_label(), Some("Plate"));
    let full = feature_json(&doc, id);
    assert_eq!(
        rep.entities, 11,
        "4 corners, 4 sides, the diagonal, the circle and its centre"
    );
    // One undo removes the whole block, one redo brings it back.
    assert!(doc.undo());
    assert_eq!(feature_json(&doc, id), empty);
    assert!(doc.redo());
    assert_eq!(feature_json(&doc, id), full);

    // A block that changes nothing leaves no entry.
    let ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let rep = ed.commit(&mut doc, "Nothing").unwrap();
    assert!(!rep.committed);
    assert_eq!(doc.document().history().stack().applied(), applied + 1);

    // Two blocks inside an undo group (`with doc.transaction()`) are one entry.
    let token = doc.begin_group("Two blocks");
    for x in [50.0, 60.0] {
        let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
        ed.point(p(x, 0.0), false).unwrap();
        ed.commit(&mut doc, "Point").unwrap();
    }
    doc.end_group(token);
    assert_eq!(doc.document().history().stack().applied(), applied + 2);
    assert!(doc.undo());
    assert_eq!(feature_json(&doc, id), full);
}

#[test]
fn a_block_refuses_a_sketch_changed_meanwhile() {
    let mut doc = new_doc();
    let id = add_sketch(&mut doc);
    let mut a = SketchEditor::open(doc.document().design(), id).unwrap();
    let mut b = SketchEditor::open(doc.document().design(), id).unwrap();
    a.point(p(1.0, 1.0), false).unwrap();
    b.point(p(2.0, 2.0), false).unwrap();
    a.commit(&mut doc, "A").unwrap();
    let err = b.commit(&mut doc, "B").unwrap_err();
    assert!(
        matches!(&err, ScriptError::Field { field, .. } if field == "sketch"),
        "{err:?}"
    );
    // Not a sketch.
    assert!(matches!(
        SketchEditor::open(doc.document().design(), FeatureId(9999)),
        Err(ScriptError::NotFound { .. })
    ));
}

#[test]
fn builders_constraints_and_dimensions_by_name() {
    let mut doc = new_doc();
    let id = add_sketch(&mut doc);
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    let arc = ed
        .arc_3pt(p(10.0, 0.0), p(0.0, 10.0), p(-10.0, 0.0), false)
        .unwrap();
    assert_eq!(arc.entities.len(), 4, "centre, start, end, arc");
    let hex = ed.polygon(p(50.0, 0.0), 10.0, 6, true, false).unwrap();
    assert_eq!(lines(ed.sketch(), &hex.entities).len(), 6);
    let tri = ed.polygon(p(100.0, 0.0), 5.0, 3, false, true).unwrap();
    let s = ed.sketch();
    assert!(
        lines(s, &tri.entities)
            .iter()
            .all(|&l| s.entity(l).unwrap().construction),
        "construction polygon"
    );
    // A line tangent to a circle by name, and the default dimension kinds.
    let c = ed.circle(PointArg::At(p(0.0, 40.0)), 5.0, false).unwrap();
    let circle = c.entities[1];
    let l = ed
        .line(
            PointArg::At(p(-10.0, 35.5)),
            PointArg::At(p(10.0, 35.5)),
            false,
        )
        .unwrap();
    let l = *l.entities.last().unwrap();
    let k = sketch::constraint_kind(ed.sketch(), "tangent", &[l, circle]).unwrap();
    assert!(matches!(
        k,
        ConstraintKind::Tangent {
            kind: amg_sketch::TangentKind::External,
            ..
        }
    ));
    ed.constraint(k).unwrap();
    let k = sketch::dimension_kind(ed.sketch(), None, circle, None).unwrap();
    assert!(matches!(k, DimensionKind::Diameter { .. }));
    let dim = ed.dimension(k, None).unwrap();
    // `None`: the current value as a literal.
    match ed.feature().dims.get(&dim).unwrap() {
        Expr::Inline(s) => assert_eq!(s.0, "10 mm"),
        e => panic!("{e:?}"),
    }
    ed.set_construction(l, true).unwrap();
    let rep = ed.commit(&mut doc, "Shapes").unwrap();
    assert_eq!(rep.status, Some(SolveStatus::Converged));
    let g = solved(&mut doc, id);
    // The tangent line touches the circle after the solve.
    let (a, b) = line_ends(&g.sketch, l);
    let (pa, pb) = (g.sketch.point(a).unwrap(), g.sketch.point(b).unwrap());
    let EntityKind::Circle { center, radius } = g.sketch.entity(circle).unwrap().kind else {
        panic!()
    };
    let cc = g.sketch.point(center).unwrap();
    let r = g.sketch.params().get(radius);
    let dist = ((pb - pa).perp_dot(cc - pa) / (pb - pa).length()).abs();
    assert!((dist - r).abs() < 1e-8, "{dist} vs {r}");
    // The hexagon is a profile; the construction triangle and tangent line are not.
    assert!(
        g.profiles
            .profiles
            .iter()
            .any(|p| (p.fingerprint.area - 1.5 * 3f64.sqrt() * 100.0).abs() < 1e-6)
    );
}

/// Done-when 4: 1 000 lines in one block in < 200 ms, the solve excluded. Lines are drawn as
/// non-crossing segments (no profiles), as a script tracing imported geometry would.
fn thousand_lines(doc: &mut ScriptDoc, id: FeatureId) -> (f64, f64) {
    let t0 = Instant::now();
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    for i in 0..1000 {
        let y = f64::from(i) * 2.0;
        ed.line(
            PointArg::At(p(0.0, y)),
            PointArg::At(p(30.0, y + 1.0)),
            false,
        )
        .unwrap();
    }
    let rep = ed.commit(doc, "1000 lines").unwrap();
    let total = t0.elapsed().as_secs_f64() * 1e3;
    assert!(rep.committed);
    assert_eq!(rep.entities, 3000);
    (total, rep.solve_ms)
}

#[test]
fn dw4_a_thousand_lines_in_one_block() {
    let mut runs = Vec::new();
    for _ in 0..3 {
        let mut doc = new_doc();
        let id = add_sketch(&mut doc);
        runs.push(thousand_lines(&mut doc, id));
        let g = solved(&mut doc, id);
        assert_eq!(g.sketch.entities().count(), 3000);
        assert_eq!(doc.document().history().stack().applied(), 2);
    }
    let best = runs
        .iter()
        .map(|(t, s)| t - s)
        .fold(f64::INFINITY, f64::min);
    eprintln!(
        "SCR-10 DW4: 1000 lines (total ms, solve ms) = {runs:?}; best excl. solve {best:.1} ms"
    );
    // Budget for the release build (benches/sketch.rs records it); this debug-profile test
    // allows twice as much so a loaded machine does not fail it.
    assert!(best < 400.0, "{best} ms");
}
