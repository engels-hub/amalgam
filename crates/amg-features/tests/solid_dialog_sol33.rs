//! SOL-33: dialogs keep the feature values they do not show when an existing feature is edited
//! (the SOL-32 survey): (a) a hole's `extend`, (b) a variable fillet's points, (c) a pattern's
//! and a mirror's occurrences, (d) an align's / a point-to-point move's origin references.
//! For each case `build(read(f), Some(f))` is byte-identical to `f` (FeatureBox JSON), an edit
//! of one shown field keeps the hidden value, and a new feature (`old = None`) gets today's
//! defaults. Dialog and data tests only: they run in every build.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

use amg_doc::naming::TopoName;
use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    BodyId, Document, EntityRef, Expr, ExprSrc, FeatureBox, FeatureId, OccurrenceId, ParamId,
    SketchId, TopoKind, TopoRef,
};
use amg_features::construct::{OriginEntity, RefInput};
use amg_features::dialog::{self, DialogInit, DialogRegistration, FieldValue, FieldValues};
use amg_features::solid::{
    Align, AngleSpan, BodyOp, ComputeType, CornerType, Extent, Fillet, FilletRadius, FilletSet,
    Hole, Mirror, Move, MoveSpec, Pattern, PatternKind, PatternObjects, VarRadius,
};

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn json(f: &FeatureBox) -> String {
    serde_json::to_string(f).unwrap()
}

fn body(origin: u64) -> BodyId {
    BodyId {
        origin: FeatureId(origin),
        slot: 0,
    }
}

fn topo(kind: TopoKind, key: u32) -> TopoRef {
    TopoRef {
        body: body(2),
        kind,
        name: TopoName::new(Vec::new()),
        fingerprint: None,
        key,
    }
}

fn reg(kind: &str) -> &'static DialogRegistration {
    dialog::registration(kind).unwrap_or_else(|| panic!("{kind} registers a dialog"))
}

/// `read(f)`, checked to rebuild `f` byte for byte (Done-when 1's round trip).
fn read_round_trip(kind: &str, doc: &Document, f: &FeatureBox) -> FieldValues {
    let r = reg(kind);
    let v = (r.read)(f.get(), doc.design()).unwrap();
    let back = (r.build)(&v, Some(f.get())).unwrap();
    assert_eq!(json(&back), json(f), "{kind}: build(read(f), Some(f)) is f");
    v
}

fn edit<T: amg_doc::Feature + Clone>(kind: &str, f: &FeatureBox, v: FieldValues) -> T {
    let out = (reg(kind).build)(&v, Some(f.get())).unwrap();
    out.downcast_ref::<T>().unwrap().clone()
}

fn defaults(kind: &str, doc: &Document) -> FieldValues {
    (reg(kind).defaults)(&DialogInit {
        design: doc.design(),
        evaluated: doc.evaluated(),
        preselection: &[],
    })
}

// ---- (a) hole: extend ---------------------------------------------------------------------

fn extending_hole() -> Hole {
    let mut h = Hole::simple(
        SketchId(FeatureId(3)),
        vec![SketchEntityKey(1)],
        "5 mm",
        "10 mm",
    );
    h.extent = Extent::ToObject {
        target: EntityRef::Topo(topo(TopoKind::Face, 7)),
        offset: ex("1 mm"),
        extend: true,
    };
    h
}

fn extend_of(h: &Hole) -> Option<bool> {
    match h.extent {
        Extent::ToObject { extend, .. } => Some(extend),
        _ => None,
    }
}

#[test]
fn sol33_a_hole_keeps_its_extend_on_edit() {
    let doc = Document::new("sol33-hole");
    let f = FeatureBox::new(extending_hole());
    let v = read_round_trip("solid.hole", &doc, &f);
    // Shown fields edited: the offset, the diameter, the to-object target.
    for (key, value) in [
        ("offset", FieldValue::expr("2 mm")),
        ("diameter", FieldValue::expr("6 mm")),
        (
            "target",
            FieldValue::Selection(vec![EntityRef::Topo(topo(TopoKind::Face, 8))]),
        ),
    ] {
        let h: Hole = edit("solid.hole", &f, v.clone().with(key, value));
        assert_eq!(extend_of(&h), Some(true), "{key}");
    }
    // A switch to a depth and back is an edit of the extent: a distance has no extend, and the
    // to-object extent built from it starts without one.
    let h: Hole = edit(
        "solid.hole",
        &f,
        v.clone()
            .with("extent", FieldValue::Choice("distance"))
            .with("depth", FieldValue::expr("12 mm")),
    );
    assert_eq!(h.extent, Extent::Distance(ex("12 mm")));
    let g = FeatureBox::new(h);
    let h: Hole = edit("solid.hole", &g, v.clone());
    assert_eq!(extend_of(&h), Some(false));
    // A hole that does not extend round-trips and stays so.
    let mut h = extending_hole();
    h.extent = Extent::ToObject {
        target: EntityRef::Topo(topo(TopoKind::Face, 7)),
        offset: ex("1 mm"),
        extend: false,
    };
    read_round_trip("solid.hole", &doc, &FeatureBox::new(h));
}

#[test]
fn sol33_a_new_hole_to_an_object_does_not_extend() {
    let doc = Document::new("sol33-hole-new");
    let v = defaults("solid.hole", &doc)
        .with(
            "points",
            FieldValue::Selection(vec![EntityRef::SketchPoint {
                sketch: SketchId(FeatureId(3)),
                point: SketchEntityKey(1),
            }]),
        )
        .with("extent", FieldValue::Choice("to_object"))
        .with(
            "target",
            FieldValue::Selection(vec![EntityRef::Topo(topo(TopoKind::Face, 7))]),
        );
    let f = (reg("solid.hole").build)(&v, None).unwrap();
    assert_eq!(extend_of(f.downcast_ref::<Hole>().unwrap()), Some(false));
}

// ---- (b) fillet: variable radius points ---------------------------------------------------

fn variable_fillet(points: Vec<VarRadius>) -> Fillet {
    Fillet {
        sets: vec![FilletSet {
            edges: vec![topo(TopoKind::Edge, 1)],
            radius: FilletRadius::Variable(points),
        }],
        tangent_chain: true,
        corner: CornerType::RollingBall,
    }
}

fn pt(at: Expr, radius: &str) -> VarRadius {
    VarRadius {
        at,
        radius: ex(radius),
    }
}

fn points(f: &Fillet) -> Vec<VarRadius> {
    match &f.sets[0].radius {
        FilletRadius::Variable(p) => p.clone(),
        other => panic!("not variable: {other:?}"),
    }
}

#[test]
fn sol33_b_a_variable_fillet_keeps_its_points_on_edit() {
    let doc = Document::new("sol33-fillet");
    let mid = Expr::Param(ParamId(5));
    let three = vec![
        pt(ex("0.1"), "2 mm"),
        pt(mid.clone(), "3 mm"),
        pt(ex("0.9"), "4 mm"),
    ];
    let f = FeatureBox::new(variable_fillet(three.clone()));
    let v = read_round_trip("solid.fillet", &doc, &f);
    // The start radius edited: the first point's radius changes, every `at` and the middle
    // point stay.
    let e: Fillet = edit(
        "solid.fillet",
        &f,
        v.clone().with("start_radius", FieldValue::expr("2.5 mm")),
    );
    let mut want = three.clone();
    want[0].radius = ex("2.5 mm");
    assert_eq!(points(&e), want);
    // The end radius edited: the last point's.
    let e: Fillet = edit(
        "solid.fillet",
        &f,
        v.clone().with("end_radius", FieldValue::expr("5 mm")),
    );
    let mut want = three.clone();
    want[2].radius = ex("5 mm");
    assert_eq!(points(&e), want);
    // Another shown field (the tangent chain) keeps the points as they are.
    let e: Fillet = edit(
        "solid.fillet",
        &f,
        v.clone().with("tangent_chain", FieldValue::Bool(false)),
    );
    assert_eq!(points(&e), three);
    assert!(!e.tangent_chain);
    // A single point: whichever radius changed is its radius.
    let one = FeatureBox::new(variable_fillet(vec![pt(mid.clone(), "3 mm")]));
    let v1 = read_round_trip("solid.fillet", &doc, &one);
    for key in ["start_radius", "end_radius"] {
        let e: Fillet = edit(
            "solid.fillet",
            &one,
            v1.clone().with(key, FieldValue::expr("6 mm")),
        );
        assert_eq!(points(&e), vec![pt(mid.clone(), "6 mm")], "{key}");
    }
}

#[test]
fn sol33_b_a_new_variable_fillet_gets_points_at_0_and_1() {
    let doc = Document::new("sol33-fillet-new");
    let v = defaults("solid.fillet", &doc)
        .with(
            "edges",
            FieldValue::Selection(vec![EntityRef::Topo(topo(TopoKind::Edge, 1))]),
        )
        .with("radius_type", FieldValue::Choice("variable"))
        .with("start_radius", FieldValue::expr("2 mm"))
        .with("end_radius", FieldValue::expr("4 mm"));
    let want = vec![pt(ex("0"), "2 mm"), pt(ex("1"), "4 mm")];
    let f = (reg("solid.fillet").build)(&v, None).unwrap();
    assert_eq!(points(f.downcast_ref::<Fillet>().unwrap()), want);
    // An edit that turns a constant fillet variable starts the same way.
    let c = FeatureBox::new(Fillet {
        sets: vec![FilletSet {
            edges: vec![topo(TopoKind::Edge, 1)],
            radius: FilletRadius::Constant(ex("1 mm")),
        }],
        tangent_chain: true,
        corner: CornerType::RollingBall,
    });
    let e: Fillet = edit("solid.fillet", &c, v);
    assert_eq!(points(&e), want);
}

// ---- (c) pattern / mirror: occurrences ----------------------------------------------------

fn occurrences() -> PatternObjects {
    PatternObjects::Occurrences(vec![OccurrenceId(4), OccurrenceId(9)])
}

fn occurrence_pattern() -> Pattern {
    Pattern {
        objects: occurrences(),
        kind: PatternKind::Circular {
            axis: RefInput::Origin(OriginEntity::ZAxis),
            count: ex("6"),
            span: AngleSpan::Full,
            symmetric: false,
        },
        suppressed: Vec::new(),
        compute: ComputeType::Identical,
        target: None,
    }
}

fn occurrence_mirror() -> Mirror {
    Mirror {
        objects: occurrences(),
        plane: RefInput::Origin(OriginEntity::YZPlane),
        op: BodyOp::NewBody,
        target: None,
    }
}

#[test]
fn sol33_c_a_pattern_and_a_mirror_of_occurrences_keep_them_on_edit() {
    let doc = Document::new("sol33-pattern");
    let f = FeatureBox::new(occurrence_pattern());
    let v = read_round_trip("solid.pattern", &doc, &f);
    let e: Pattern = edit(
        "solid.pattern",
        &f,
        v.clone().with("count", FieldValue::expr("8")),
    );
    assert_eq!(e.objects, occurrences());
    assert!(matches!(&e.kind, PatternKind::Circular { count, .. } if *count == ex("8")));
    // Picking bodies replaces the occurrences.
    let e: Pattern = edit(
        "solid.pattern",
        &f,
        v.with(
            "bodies",
            FieldValue::Selection(vec![EntityRef::Body(body(1))]),
        ),
    );
    assert_eq!(e.objects, PatternObjects::Bodies(vec![body(1)]));

    let f = FeatureBox::new(occurrence_mirror());
    let v = read_round_trip("solid.mirror", &doc, &f);
    let e: Mirror = edit(
        "solid.mirror",
        &f,
        v.clone().with("plane", FieldValue::Choice("xz")),
    );
    assert_eq!(e.objects, occurrences());
    assert_eq!(e.plane, RefInput::Origin(OriginEntity::XZPlane));
    // Features typed in replace them.
    let e: Mirror = edit(
        "solid.mirror",
        &f,
        v.with("object_type", FieldValue::Choice("features"))
            .with("features", FieldValue::Text("12".into())),
    );
    assert_eq!(e.objects, PatternObjects::Features(vec![FeatureId(12)]));
}

#[test]
fn sol33_c_a_new_pattern_and_mirror_take_the_picked_bodies() {
    let doc = Document::new("sol33-pattern-new");
    for kind in ["solid.pattern", "solid.mirror"] {
        let f = (reg(kind).build)(&defaults(kind, &doc), None).unwrap();
        let objects = match kind {
            "solid.pattern" => f.downcast_ref::<Pattern>().unwrap().objects.clone(),
            _ => f.downcast_ref::<Mirror>().unwrap().objects.clone(),
        };
        assert_eq!(objects, PatternObjects::Bodies(Vec::new()), "{kind}");
    }
    // An edit of a body pattern with its bodies cleared stays a (bodiless) body pattern.
    let mut p = occurrence_pattern();
    p.objects = PatternObjects::Bodies(vec![body(1)]);
    let f = FeatureBox::new(p);
    let v = read_round_trip("solid.pattern", &doc, &f);
    let e: Pattern = edit(
        "solid.pattern",
        &f,
        v.with("bodies", FieldValue::Selection(Vec::new())),
    );
    assert_eq!(e.objects, PatternObjects::Bodies(Vec::new()));
}

// ---- (d) align / point-to-point move: origin references -----------------------------------

const ORIGIN: RefInput = RefInput::Origin(OriginEntity::Point);

fn vertex(key: u32) -> EntityRef {
    EntityRef::Topo(topo(TopoKind::Vertex, key))
}

#[test]
fn sol33_d_an_align_from_an_origin_point_keeps_it_on_edit() {
    let doc = Document::new("sol33-align");
    for to in [
        RefInput::Origin(OriginEntity::XYPlane),
        RefInput::Ref(vertex(3)),
        ORIGIN,
    ] {
        let a = Align::new(vec![body(1)], ORIGIN, to.clone());
        let f = FeatureBox::new(a);
        let v = read_round_trip("solid.align", &doc, &f);
        // The origin point shows as the picked `from`.
        assert_eq!(
            v.selection("from").unwrap(),
            &[EntityRef::Origin(OriginEntity::Point)]
        );
        for (key, value) in [
            ("angle", FieldValue::expr("30 deg")),
            ("flip", FieldValue::Bool(true)),
        ] {
            let e: Align = edit("solid.align", &f, v.clone().with(key, value));
            assert_eq!(e.from, Some(ORIGIN), "{key}");
            assert_eq!(e.to, to, "{key}");
        }
        // A new pick replaces it.
        let e: Align = edit(
            "solid.align",
            &f,
            v.with("from", FieldValue::Selection(vec![vertex(5)])),
        );
        assert_eq!(e.from, Some(RefInput::Ref(vertex(5))));
    }
}

#[test]
fn sol33_d_a_point_to_point_move_from_and_to_origin_points_keeps_them_on_edit() {
    let doc = Document::new("sol33-move");
    for (from, to) in [
        (ORIGIN, RefInput::Ref(vertex(3))),
        (RefInput::Ref(vertex(3)), ORIGIN),
    ] {
        let m = Move {
            bodies: vec![body(1)],
            spec: MoveSpec::PointToPoint {
                from: from.clone(),
                to: to.clone(),
            },
            copy: false,
        };
        let f = FeatureBox::new(m);
        let v = read_round_trip("solid.move", &doc, &f);
        // Another shown field edited: copy, the bodies.
        for (key, value) in [
            ("copy", FieldValue::Bool(true)),
            (
                "bodies",
                FieldValue::Selection(vec![EntityRef::Body(body(1)), EntityRef::Body(body(4))]),
            ),
        ] {
            let e: Move = edit("solid.move", &f, v.clone().with(key, value));
            assert_eq!(
                e.spec,
                MoveSpec::PointToPoint {
                    from: from.clone(),
                    to: to.clone()
                },
                "{key}"
            );
        }
        // The other point re-picked: the origin one stays.
        let (key, other) = if from == ORIGIN {
            ("to_point", "from")
        } else {
            ("from_point", "to")
        };
        let e: Move = edit(
            "solid.move",
            &f,
            v.with(key, FieldValue::Selection(vec![vertex(6)])),
        );
        let MoveSpec::PointToPoint { from: f2, to: t2 } = e.spec else {
            panic!("point to point")
        };
        if other == "from" {
            assert_eq!((f2, t2), (ORIGIN, RefInput::Ref(vertex(6))));
        } else {
            assert_eq!((f2, t2), (RefInput::Ref(vertex(6)), ORIGIN));
        }
    }
}

#[test]
fn sol33_d_new_aligns_and_moves_store_picks_as_before() {
    let doc = Document::new("sol33-new");
    let origin = EntityRef::Origin(OriginEntity::Point);
    // A picked origin point in a new feature is the picked entity, as before SOL-33.
    let v = defaults("solid.align", &doc)
        .with(
            "bodies",
            FieldValue::Selection(vec![EntityRef::Body(body(1))]),
        )
        .with("from", FieldValue::Selection(vec![origin.clone()]));
    let f = (reg("solid.align").build)(&v, None).unwrap();
    let a = f.downcast_ref::<Align>().unwrap();
    assert_eq!(a.from, Some(RefInput::Ref(origin.clone())));
    assert_eq!(a.to, RefInput::Origin(OriginEntity::XYPlane));
    // Without a pick an align has no `from` (it then fails to compute, as today).
    let v = defaults("solid.align", &doc);
    let f = (reg("solid.align").build)(&v, None).unwrap();
    assert_eq!(f.downcast_ref::<Align>().unwrap().from, None);

    let v = defaults("solid.move", &doc)
        .with(
            "bodies",
            FieldValue::Selection(vec![EntityRef::Body(body(1))]),
        )
        .with("move_type", FieldValue::Choice("point"))
        .with("from_point", FieldValue::Selection(vec![origin.clone()]))
        .with("to_point", FieldValue::Selection(vec![vertex(3)]));
    let f = (reg("solid.move").build)(&v, None).unwrap();
    assert_eq!(
        f.downcast_ref::<Move>().unwrap().spec,
        MoveSpec::PointToPoint {
            from: RefInput::Ref(origin),
            to: RefInput::Ref(vertex(3)),
        }
    );
    // Point to point without picks is still a field error.
    let v = defaults("solid.move", &doc).with("move_type", FieldValue::Choice("point"));
    assert!((reg("solid.move").build)(&v, None).is_err());
}
