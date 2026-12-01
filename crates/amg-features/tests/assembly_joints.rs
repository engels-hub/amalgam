//! ASM-03: joint origins, joint features, limits (S06). Sketch, construction and origin
//! references run everywhere; the box-with-hole + pin fixture on real B-rep solids needs the
//! `occt` feature (AMG_OCCT_DIR).
//!
//! Measured worst errors are printed (`--nocapture`) for the WP report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

// Shared with the SOL-01 tests; this binary doesn't use their goldens.
#[allow(unused_imports, reason = "shared test module")]
mod solid_common;

use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI};

use amg_core::{Mat3, Point2, Point3, Quat, Transform, Vec3};
use amg_doc::joints::{
    AsmItem, JointAxis, JointEval, JointKind, JointState, Limits, ValueSel, joint_values,
    residuals, snap_placement,
};
use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    Command, ComponentId, ConstructionGeom, ConstructionId, CreatedId, Document, EntityRef, Expr,
    ExprSrc, FeatureBox, FeatureId, Health, OccurrenceId, OriginItem, ParamId, SaveOptions,
    SketchId, load, save,
};
use amg_features::assembly::{
    Align, AsmPrepError, JointFeature, JointOrigin, JointOriginFeature, LimitSpec, OriginAt,
    keypoints, origin_frame_in,
};
use amg_features::construct::{
    ConstructPlane, ConstructPoint, OriginEntity, PlaneDef, PointDef, RefInput,
};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_sketch::{EntityId, EntityKind};
use solid_common::*;

const EPS: f64 = 1e-9;

fn expr(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn doc(name: &str) -> Document {
    amg_features::construct::link();
    amg_features::sketch::link();
    amg_features::solid::link();
    amg_features::assembly::link();
    Document::new(name)
}

/// Adds `f` in `context` and recomputes.
fn add_in(doc: &mut Document, f: FeatureBox, context: ComponentId) -> FeatureId {
    let o = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context,
            name: None,
        })
        .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    created_feature(&o)
}

fn new_component(doc: &mut Document, transform: Transform) -> (ComponentId, OccurrenceId) {
    let out = doc
        .apply(Command::NewComponent {
            parent: doc.design().root(),
            name: "Part".to_owned(),
            transform,
        })
        .unwrap();
    let (mut c, mut o) = (None, None);
    for id in &out.created {
        match id {
            CreatedId::Component(x) => c = Some(*x),
            CreatedId::Occurrence(x) => o = Some(*x),
            _ => {}
        }
    }
    (c.unwrap(), o.unwrap())
}

/// A frame from origin, z and x.
fn frame(p: Point3, z: Vec3, x: Vec3) -> Transform {
    Transform::from_mat3_translation(Mat3::from_cols(x, z.cross(x), z), p)
}

fn max_diff(a: &Transform, b: &Transform) -> f64 {
    a.to_cols_array()
        .iter()
        .zip(b.to_cols_array())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

#[track_caller]
fn assert_ok(doc: &Document, id: FeatureId) {
    assert_eq!(health(doc, id), Health::Ok);
}

#[track_caller]
fn error(doc: &Document, id: FeatureId) -> amg_doc::Diagnostic {
    match health(doc, id) {
        Health::Error(d) => d,
        other => panic!("expected an error, got {other:?}"),
    }
}

/// The frame of a joint-origin feature.
#[track_caller]
fn frame_of(doc: &Document, id: FeatureId) -> Transform {
    match doc.evaluated().construction(ConstructionId(id)) {
        Some(ConstructionGeom::Frame(f)) => *f,
        other => panic!("no frame: {other:?} ({:?})", health(doc, id)),
    }
}

#[track_caller]
fn joint_of(doc: &Document, id: FeatureId) -> JointEval {
    match doc.evaluated().asm_item(id) {
        Some(AsmItem::Joint(j)) => j.clone(),
        other => panic!("no joint: {other:?} ({:?})", health(doc, id)),
    }
}

fn origin_feature(o: JointOrigin) -> FeatureBox {
    FeatureBox::new(JointOriginFeature { origin: o })
}

fn aligned(mut o: JointOrigin, flip: bool, angle: &str, offset: [&str; 3]) -> JointOrigin {
    o.align = Align {
        flip,
        angle: expr(angle),
        offset: offset.map(expr),
        x_axis: None,
    };
    o
}

/// The turn Fusion's face-to-face mating adds to the "from" frame.
fn mate() -> Transform {
    Transform::from_rotation_x(PI)
}

/// Moves a sketch circle's centre (keeps its entity id, so references follow).
fn move_center(f: &mut SketchFeature, circle: EntityId, to: Point2) {
    f.edit_sketch(|s| {
        let EntityKind::Circle { center, .. } = s.entity(circle).unwrap().kind.clone() else {
            panic!("not a circle");
        };
        let EntityKind::Point { x, y } = s.entity(center).unwrap().kind.clone() else {
            panic!("no centre point");
        };
        s.params_mut().set(x, to.x);
        s.params_mut().set(y, to.y);
        Ok(())
    })
    .unwrap();
}

// ---- the sketch fixture (no kernel) ---------------------------------------------------------

/// A "plate" component (sketch: hole circle at (15, 12) r 6, an x line, a 45° line, a point)
/// placed by a quarter turn, and a "pin" component (sketch circle r 6 at 0) placed elsewhere.
struct Sketched {
    plate: ComponentId,
    p_occ: OccurrenceId,
    pin: ComponentId,
    q_occ: OccurrenceId,
    plate_sketch: FeatureId,
    plate_feature: SketchFeature,
    hole: EntityId,
    line: EntityId,
    diagonal: EntityId,
    point: EntityId,
    pin_circle: EntityId,
    pin_sketch: FeatureId,
}

impl Sketched {
    fn curve(&self, sketch: FeatureId, e: EntityId) -> EntityRef {
        EntityRef::SketchCurve {
            sketch: SketchId(sketch),
            curve: SketchEntityKey(u64::from(e.0)),
        }
    }
    fn hole_ref(&self) -> EntityRef {
        self.curve(self.plate_sketch, self.hole)
    }
    fn pin_ref(&self) -> EntityRef {
        self.curve(self.pin_sketch, self.pin_circle)
    }
}

fn quarter_turn() -> Transform {
    Transform::from_translation(Vec3::new(100.0, 0.0, 0.0)) * Transform::from_rotation_z(FRAC_PI_2)
}

fn sketched(doc: &mut Document) -> Sketched {
    let (plate, p_occ) = new_component(doc, quarter_turn());
    let (pin, q_occ) = new_component(
        doc,
        Transform::from_rotation_translation(
            Quat::from_axis_angle(Vec3::new(1.0, 1.0, 0.0).normalize(), 0.4),
            Vec3::new(-30.0, 40.0, 7.0),
        ),
    );
    let mut f = SketchFeature::new(PlaneInput::OriginXY);
    let (hole, line, diagonal, point) = f
        .edit_sketch(|s| {
            Ok((
                s.add_circle(Point2::new(15.0, 12.0), 6.0)?,
                s.add_line(Point2::new(0.0, 0.0), Point2::new(40.0, 0.0))?,
                s.add_line(Point2::new(0.0, 30.0), Point2::new(10.0, 40.0))?,
                s.add_point(Point2::new(5.0, 5.0))?,
            ))
        })
        .unwrap();
    let plate_sketch = add_in(doc, FeatureBox::new(f.clone()), plate);
    let mut g = SketchFeature::new(PlaneInput::OriginXY);
    let pin_circle = g
        .edit_sketch(|s| s.add_circle(Point2::new(0.0, 0.0), 6.0))
        .unwrap();
    let pin_sketch = add_in(doc, FeatureBox::new(g), pin);
    Sketched {
        plate,
        p_occ,
        pin,
        q_occ,
        plate_sketch,
        plate_feature: f,
        hole,
        line,
        diagonal,
        point,
        pin_circle,
        pin_sketch,
    }
}

/// Done-when 1 without a kernel: sketch, construction and origin snaps, the x-rule fallback,
/// a z hint and flip / angle / offset / x-axis alignment, each through an
/// `assembly.joint_origin` feature in the plate component and through `origin_frame_in`.
#[test]
fn sketch_construction_and_origin_snaps_give_the_expected_frames() {
    let mut doc = doc("sketch-origins");
    let s = sketched(&mut doc);
    let xy10 = add_in(
        &mut doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: RefInput::Origin(OriginEntity::XYPlane),
                distance: expr("10 mm"),
            },
        }),
        s.plate,
    );
    let yz3 = add_in(
        &mut doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: RefInput::Origin(OriginEntity::YZPlane),
                distance: expr("3 mm"),
            },
        }),
        s.plate,
    );
    let pt = add_in(
        &mut doc,
        FeatureBox::new(ConstructPoint {
            def: PointDef::AtCenter {
                entity: RefInput::Ref(s.hole_ref()),
            },
        }),
        s.plate,
    );
    let line = s.curve(s.plate_sketch, s.line);
    let point = EntityRef::SketchPoint {
        sketch: SketchId(s.plate_sketch),
        point: SketchEntityKey(u64::from(s.point.0)),
    };
    let p3 = Point3::new;
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    // The full circle starts on the x of `Plane::from_normal(centre, +Z)`.
    let circle_x = amg_core::Plane::from_normal(p3(15.0, 12.0, 0.0), amg_core::Dir3::Z)
        .x
        .get();
    let diag = Vec3::new(1.0, 1.0, 0.0).normalize();
    let hinted = JointOrigin {
        z_hint: Some(Vec3::new(2.0, 0.0, 0.0)),
        ..JointOrigin::new(vec![], OriginAt::Vertex(point.clone()))
    };
    let mut along_diag = JointOrigin::new(vec![], OriginAt::CircleCenter(s.hole_ref()));
    along_diag.align.x_axis = Some(s.curve(s.plate_sketch, s.diagonal));
    let base_hole = frame(p3(15.0, 12.0, 0.0), z, x);
    let cases: Vec<(&str, JointOrigin, Transform)> = vec![
        (
            "circle centre",
            JointOrigin::new(vec![], OriginAt::CircleCenter(s.hole_ref())),
            base_hole,
        ),
        (
            "circle start",
            JointOrigin::new(vec![], OriginAt::EdgeStart(s.hole_ref())),
            frame(p3(15.0, 12.0, 0.0) + circle_x * 6.0, z, x),
        ),
        (
            "line start: z along +X, x falls back to +Y",
            JointOrigin::new(vec![], OriginAt::EdgeStart(line.clone())),
            frame(p3(0.0, 0.0, 0.0), x, y),
        ),
        (
            "line middle",
            JointOrigin::new(vec![], OriginAt::EdgeMid(line.clone())),
            frame(p3(20.0, 0.0, 0.0), x, y),
        ),
        (
            "line end",
            JointOrigin::new(vec![], OriginAt::EdgeEnd(line.clone())),
            frame(p3(40.0, 0.0, 0.0), x, y),
        ),
        (
            "sketch point: z is the sketch normal",
            JointOrigin::new(vec![], OriginAt::Vertex(point.clone())),
            frame(p3(5.0, 5.0, 0.0), z, x),
        ),
        (
            "sketch point with a z hint",
            hinted,
            frame(p3(5.0, 5.0, 0.0), x, y),
        ),
        (
            "origin point",
            JointOrigin::new(
                vec![],
                OriginAt::Vertex(EntityRef::Origin(OriginItem::Point)),
            ),
            Transform::IDENTITY,
        ),
        (
            "origin z axis",
            JointOrigin::new(
                vec![],
                OriginAt::EdgeMid(EntityRef::Origin(OriginItem::ZAxis)),
            ),
            Transform::IDENTITY,
        ),
        (
            "component origin",
            JointOrigin::new(vec![], OriginAt::ComponentOrigin),
            Transform::IDENTITY,
        ),
        (
            "construction plane",
            JointOrigin::new(vec![], OriginAt::Construction(ConstructionId(xy10))),
            frame(p3(0.0, 0.0, 10.0), z, x),
        ),
        (
            "construction plane with normal +X: x falls back to +Y",
            JointOrigin::new(vec![], OriginAt::Construction(ConstructionId(yz3))),
            frame(p3(3.0, 0.0, 0.0), x, y),
        ),
        (
            "construction point",
            JointOrigin::new(vec![], OriginAt::Construction(ConstructionId(pt))),
            base_hole,
        ),
        (
            "flip, 30°, offset (1, 2, 3)",
            aligned(
                JointOrigin::new(vec![], OriginAt::CircleCenter(s.hole_ref())),
                true,
                "30 deg",
                ["1 mm", "2 mm", "3 mm"],
            ),
            base_hole
                * Transform::from_rotation_x(PI)
                * Transform::from_rotation_z(FRAC_PI_6)
                * Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
        ),
        (
            "x along the 45° line",
            along_diag,
            frame(p3(15.0, 12.0, 0.0), z, diag),
        ),
    ];
    let mut worst = 0.0f64;
    for (name, origin, want) in &cases {
        let id = add_in(&mut doc, origin_feature(origin.clone()), s.plate);
        assert_ok(&doc, id);
        let got = frame_of(&doc, id);
        let err = max_diff(&got, want);
        worst = worst.max(err);
        assert!(err < EPS, "{name}: {got:?} vs {want:?}");
        // The same origin for a tool: world space through the plate's placement.
        let mut tool = origin.clone();
        tool.path = vec![s.p_occ];
        let world = origin_frame_in(doc.design(), doc.evaluated(), &tool).unwrap();
        let err = max_diff(&world, &(quarter_turn() * *want));
        worst = worst.max(err);
        assert!(err < EPS, "{name} (tool): {world:?}");
    }
    println!(
        "ASM-03 DW1 (sketch fixture): {} cases, worst frame error {worst:e}",
        cases.len()
    );
}

#[test]
fn keypoints_list_the_snaps_of_a_hovered_entity_in_world_space() {
    let mut doc = doc("keypoints");
    let s = sketched(&mut doc);
    let kp = keypoints(doc.design(), doc.evaluated(), &[s.p_occ], &s.hole_ref());
    let kinds: Vec<&str> = kp
        .iter()
        .map(|(at, _)| match at {
            OriginAt::EdgeStart(_) => "start",
            OriginAt::EdgeMid(_) => "mid",
            OriginAt::EdgeEnd(_) => "end",
            OriginAt::CircleCenter(_) => "centre",
            other => panic!("unexpected keypoint {other:?}"),
        })
        .collect();
    assert_eq!(kinds, ["start", "mid", "end", "centre"]);
    let (_, centre) = &kp[3];
    let want = quarter_turn() * frame(Point3::new(15.0, 12.0, 0.0), Vec3::Z, Vec3::X);
    assert!(max_diff(centre, &want) < EPS);
    // A point offers only the vertex snap; a bad path offers nothing.
    let point = EntityRef::SketchPoint {
        sketch: SketchId(s.plate_sketch),
        point: SketchEntityKey(u64::from(s.point.0)),
    };
    let kp = keypoints(doc.design(), doc.evaluated(), &[s.p_occ], &point);
    assert_eq!(kp.len(), 1);
    assert!(matches!(kp[0].0, OriginAt::Vertex(_)));
    assert!(keypoints(doc.design(), doc.evaluated(), &[s.q_occ, s.p_occ], &point).is_empty());
}

fn revolute(s: &Sketched) -> JointFeature {
    JointFeature::new(
        JointKind::Revolute,
        JointOrigin::new(vec![s.q_occ], OriginAt::CircleCenter(s.pin_ref())),
        JointOrigin::new(vec![s.p_occ], OriginAt::CircleCenter(s.hole_ref())),
    )
}

/// Done-when 3 on the sketch fixture: the joint's frames are in component space; the snap
/// puts the pin circle on the hole circle (centres coincide, normals opposed: face to face).
#[test]
fn a_joint_outputs_component_space_frames_and_snaps_the_pin_onto_the_hole() {
    let mut doc = doc("joint");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let joint = add_in(&mut doc, FeatureBox::new(revolute(&s)), root);
    assert_ok(&doc, joint);
    let j = joint_of(&doc, joint);
    assert_eq!(j.kind, JointKind::Revolute);
    assert_eq!(
        (j.a_path.clone(), j.b_path.clone()),
        (vec![s.p_occ], vec![s.q_occ])
    );
    let hole = frame(Point3::new(15.0, 12.0, 0.0), Vec3::Z, Vec3::X);
    assert!(max_diff(&j.a, &hole) < EPS);
    assert!(max_diff(&j.b, &(Transform::IDENTITY * mate())) < EPS);

    let rot = JointState {
        values: vec![(ValueSel::Rotation, 0.75)],
    };
    let local = snap_placement(&j, doc.evaluated().placements(), &rot).unwrap();
    doc.apply(Command::SetOccurrenceTransforms {
        moves: vec![(s.q_occ, local)],
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let eval = doc.evaluated();
    let aw = eval.world_transform(&[s.p_occ]).unwrap() * j.a;
    let bw = eval.world_transform(&[s.q_occ]).unwrap() * j.b;
    assert!(residuals(&j, &aw, &bw, 100.0).iter().all(|r| r.abs() < EPS));
    let got = joint_values(&j, &aw, &bw, None);
    assert!((got.values[0].1 - 0.75).abs() < 1e-12, "{got:?}");
    // The pin's circle centre is on the hole centre, its normal opposite.
    let pin_world = eval.world_transform(&[s.q_occ]).unwrap();
    let hole_world = eval.world_transform(&[s.p_occ]).unwrap();
    let gap = pin_world
        .transform_point3(Point3::ZERO)
        .distance(hole_world.transform_point3(Point3::new(15.0, 12.0, 0.0)));
    assert!(gap < EPS, "{gap}");
    let dot = pin_world
        .transform_vector3(Vec3::Z)
        .dot(hole_world.transform_vector3(Vec3::Z));
    assert!((dot + 1.0).abs() < EPS, "{dot}");
}

/// Done-when 5: moving either occurrence (direct or pending) re-runs no feature, the joint
/// included, and its frames stay in component space.
#[test]
fn moving_an_occurrence_does_not_rerun_the_joint() {
    let mut doc = doc("no-rerun");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let joint = add_in(&mut doc, FeatureBox::new(revolute(&s)), root);
    let origin = add_in(
        &mut doc,
        origin_feature(JointOrigin::new(
            vec![],
            OriginAt::CircleCenter(s.hole_ref()),
        )),
        s.plate,
    );
    let before = joint_of(&doc, joint);
    let total = doc.design().timeline().len();
    for cmd in [
        Command::SetOccurrenceTransforms {
            moves: vec![(
                s.p_occ,
                Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
            )],
        },
        Command::SetOccurrenceTransform {
            occ: s.q_occ,
            transform: Transform::from_rotation_y(0.3),
        },
        Command::SetPendingPositions {
            moves: vec![(
                s.q_occ,
                Transform::from_translation(Vec3::new(0.0, 0.0, 9.0)),
            )],
            joint_states: Vec::new(),
        },
    ] {
        doc.apply(cmd).unwrap();
        doc.recompute_blocking(jobs()).unwrap();
        let run = doc.last_run().unwrap();
        assert!(run.computed.is_empty(), "computed {:?}", run.computed);
        assert_eq!(run.cached.len(), total);
        assert_ok(&doc, joint);
        assert_ok(&doc, origin);
        assert_eq!(joint_of(&doc, joint), before);
    }
    println!("ASM-03 DW5: 3 moves, 0 features computed, {total} cached each time");
}

fn param_of(e: &Expr) -> ParamId {
    match e {
        Expr::Param(p) => *p,
        Expr::Inline(src) => panic!("still inline: {}", src.as_str()),
    }
}

/// Done-when 6: offsets, angle and limits become model parameters; editing one changes the
/// frame (and re-runs only the joint).
#[test]
fn joint_offsets_and_limits_are_model_parameters() {
    let mut doc = doc("params");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let mut f = revolute(&s);
    f.to = aligned(f.to, false, "0 deg", ["0 mm", "0 mm", "5 mm"]);
    f.limits = vec![(
        ValueSel::Rotation,
        LimitSpec {
            min: Some(expr("-90 deg")),
            max: Some(expr("90 deg")),
            rest: Some(expr("10 deg")),
        },
    )];
    let joint = add_in(&mut doc, FeatureBox::new(f), root);
    assert_ok(&doc, joint);
    let j = joint_of(&doc, joint);
    assert!((j.a.translation - Vec3::new(15.0, 12.0, 5.0)).length() < EPS);
    assert_eq!(
        j.limits_of(ValueSel::Rotation),
        Some(&Limits {
            min: Some(-FRAC_PI_2),
            max: Some(FRAC_PI_2),
            rest: Some(10f64.to_radians()),
        })
    );
    let (_, node) = doc.design().timeline().node(joint).unwrap();
    let stored = node.feature.downcast_ref::<JointFeature>().unwrap().clone();
    // 4 + 4 align expressions and 3 limits, all owned model parameters now.
    let exprs = amg_doc::Feature::exprs(&stored);
    assert_eq!(exprs.len(), 11);
    let ids: Vec<ParamId> = exprs.iter().map(|e| param_of(e)).collect();
    for id in &ids {
        let p = doc.design().params().get(*id).unwrap();
        assert!(p.name.starts_with('d'), "{}", p.name);
    }
    let offset_z = param_of(&stored.to.align.offset[2]);
    doc.apply(Command::SetParamExpr {
        id: offset_z,
        expr: "8 mm".to_owned(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(doc.last_run().unwrap().computed, vec![joint]);
    let j = joint_of(&doc, joint);
    assert!((j.a.translation - Vec3::new(15.0, 12.0, 8.0)).length() < EPS);
    // The rotation limit too.
    let max = param_of(stored.limits[0].1.max.as_ref().unwrap());
    doc.apply(Command::SetParamExpr {
        id: max,
        expr: "45 deg".to_owned(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let l = joint_of(&doc, joint).limits[0].1;
    assert!((l.max.unwrap() - 45f64.to_radians()).abs() < 1e-15);
    // A minimum above the maximum is an error.
    doc.apply(Command::SetParamExpr {
        id: max,
        expr: "-100 deg".to_owned(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let d = error(&doc, joint);
    assert!(d.message.contains("minimum"), "{}", d.message);
    assert!(doc.evaluated().asm_item(joint).is_none());
}

/// Done-when 4 without a kernel: moving the hole circle moves the joint frame (naming keeps
/// the reference); deleting it gives the joint an error naming the reference.
#[test]
fn an_upstream_sketch_edit_moves_the_frame_and_a_delete_names_the_reference() {
    let mut doc = doc("upstream-sketch");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let joint = add_in(&mut doc, FeatureBox::new(revolute(&s)), root);
    let mut f = s.plate_feature.clone();
    move_center(&mut f, s.hole, Point2::new(25.0, 7.0));
    edit(&mut doc, s.plate_sketch, FeatureBox::new(f.clone()));
    assert_ok(&doc, joint);
    let j = joint_of(&doc, joint);
    assert!((j.a.translation - Vec3::new(25.0, 7.0, 0.0)).length() < EPS);

    f.edit_sketch(|k| k.remove_entities(&[s.hole]).map(|_| ()))
        .unwrap();
    edit(&mut doc, s.plate_sketch, FeatureBox::new(f));
    let d = error(&doc, joint);
    assert_eq!(d.entities, vec![s.hole_ref()], "{}", d.message);
    assert!(doc.evaluated().asm_item(joint).is_none());
}

#[test]
fn invalid_joints_are_refused_or_fail_with_a_reason() {
    let mut doc = doc("invalid");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let refuse = |doc: &mut Document, f: JointFeature| {
        doc.apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(f),
            context: root,
            name: None,
        })
        .unwrap_err()
    };
    let mut f = revolute(&s);
    f.kind = JointKind::PinSlot;
    refuse(&mut doc, f.clone());
    f.slide_axis = Some(JointAxis::Z);
    refuse(&mut doc, f.clone());
    let mut f = revolute(&s);
    f.limits = vec![(ValueSel::Slide, LimitSpec::default())];
    refuse(&mut doc, f);
    let mut f = revolute(&s);
    f.from.path = vec![s.p_occ];
    refuse(&mut doc, f);
    let mut f = revolute(&s);
    f.to.at = OriginAt::CircleCenter(EntityRef::InContext {
        path: vec![s.p_occ],
        target: Box::new(s.hole_ref()),
    });
    refuse(&mut doc, f);

    // A reference into another component than the path's leaf.
    let mut f = revolute(&s);
    f.to.path = vec![s.q_occ];
    f.from.path = vec![s.p_occ];
    let bad = add_in(&mut doc, FeatureBox::new(f), root);
    let d = error(&doc, bad);
    assert!(d.message.contains("component"), "{}", d.message);
    // A snap that does not fit the geometry: a face centre on a point.
    let mut f = revolute(&s);
    f.to.at = OriginAt::FaceCenter(EntityRef::SketchPoint {
        sketch: SketchId(s.plate_sketch),
        point: SketchEntityKey(u64::from(s.point.0)),
    });
    let bad = add_in(&mut doc, FeatureBox::new(f.clone()), root);
    let d = error(&doc, bad);
    assert!(d.message.contains("face"), "{}", d.message);
    let mut tool = f.to.clone();
    tool.path = vec![s.p_occ];
    assert!(matches!(
        origin_frame_in(doc.design(), doc.evaluated(), &tool),
        Err(AsmPrepError::Origin(_))
    ));
    tool.path = vec![OccurrenceId(999)];
    assert!(origin_frame_in(doc.design(), doc.evaluated(), &tool).is_err());
}

/// A joint between the context's own geometry and an occurrence, and through a joint-origin
/// feature; both kinds save and load (old files without joints are unaffected).
#[test]
fn joint_origin_features_feed_joints_and_designs_with_joints_save_and_load() {
    let mut doc = doc("save");
    let s = sketched(&mut doc);
    let root = doc.design().root();
    let hole_origin = add_in(
        &mut doc,
        origin_feature(aligned(
            JointOrigin::new(vec![], OriginAt::CircleCenter(s.hole_ref())),
            false,
            "0 deg",
            ["0 mm", "0 mm", "2 mm"],
        )),
        s.plate,
    );
    let mut f = revolute(&s);
    f.to.at = OriginAt::Construction(ConstructionId(hole_origin));
    let joint = add_in(&mut doc, FeatureBox::new(f), root);
    assert_ok(&doc, joint);
    let j = joint_of(&doc, joint);
    assert!((j.a.translation - Vec3::new(15.0, 12.0, 2.0)).length() < EPS);
    // The root's origin to the pin: an empty "to" path.
    let grounded = JointFeature::new(
        JointKind::Rigid,
        JointOrigin::new(vec![s.q_occ], OriginAt::CircleCenter(s.pin_ref())),
        JointOrigin::new(vec![], OriginAt::ComponentOrigin),
    );
    let rigid = add_in(&mut doc, FeatureBox::new(grounded), root);
    assert_ok(&doc, rigid);

    let file = std::env::temp_dir().join(format!("amg-asm03-{}.amg", std::process::id()));
    save(&file, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut back = load(&file).unwrap().into_document();
    let _ = std::fs::remove_file(&file);
    assert_eq!(
        serde_json::to_string(back.design()).unwrap(),
        serde_json::to_string(doc.design()).unwrap()
    );
    back.recompute_blocking(jobs()).unwrap();
    assert_eq!(joint_of(&back, joint), j);
    assert_eq!(joint_of(&back, rigid), joint_of(&doc, rigid));
    assert_eq!(frame_of(&back, hole_origin), frame_of(&doc, hole_origin));
    let _ = (s.pin, s.line);
}

// ---- the B-rep fixture: a box with a hole and a pin -----------------------------------------

#[cfg(feature = "occt")]
mod solid {
    use super::*;
    use amg_brep::geom::{Curve3, Surface};
    use amg_brep::{FaceId as BrepFace, Shape};
    use amg_doc::naming::{self, ProfileFp, TopoKind};
    use amg_doc::{BodyId, ErrorCause, ResolveError};
    use amg_features::assembly::AxisPos;
    use amg_features::solid::{BodyOp, Extrude, OpTarget};

    const HOLE: (f64, f64, f64) = (15.0, 12.0, 6.0);
    const PIN_H: f64 = 20.0;

    struct Fixture {
        plate: ComponentId,
        p_occ: OccurrenceId,
        pin: ComponentId,
        q_occ: OccurrenceId,
        sketch: FeatureId,
        feature: SketchFeature,
        circle: EntityId,
        extrude: FeatureId,
        body: BodyId,
        pin_body: BodyId,
    }

    fn extrude_of(doc: &Document, sketch: FeatureId, height: &str) -> FeatureBox {
        let g = doc.evaluated().sketch(SketchId(sketch)).unwrap();
        let region = g
            .profiles
            .profiles
            .iter()
            .max_by_key(|r| r.outer.edges.len())
            .unwrap();
        let profile = EntityRef::Profile {
            sketch: SketchId(sketch),
            profile: amg_doc::stub::ProfileKey(region.id.0),
            fingerprint: Some(ProfileFp(region.fingerprint.clone())),
        };
        FeatureBox::new(Extrude::distance(
            vec![profile],
            height,
            OpTarget {
                op: BodyOp::NewBody,
                participants: Vec::new(),
            },
        ))
    }

    fn plate_transform() -> Transform {
        Transform::from_rotation_translation(
            Quat::from_axis_angle(Vec3::new(0.2, -0.5, 1.0).normalize(), 0.9),
            Vec3::new(12.0, -7.0, 3.0),
        )
    }

    /// A 40 × 30 × 10 plate with a Ø12 through hole at (15, 12) in component "plate", a
    /// Ø12 × 20 pin in component "pin", both from `solid.extrude`.
    fn fixture(doc: &mut Document) -> Fixture {
        let (plate, p_occ) = new_component(doc, plate_transform());
        let (pin, q_occ) = new_component(
            doc,
            Transform::from_rotation_translation(
                Quat::from_axis_angle(Vec3::new(1.0, 0.3, 0.0).normalize(), 1.1),
                Vec3::new(-50.0, 30.0, 20.0),
            ),
        );
        let mut f = rect_sketch(&[[0.0, 0.0, 40.0, 30.0]]);
        let circle = f
            .edit_sketch(|s| s.add_circle(Point2::new(HOLE.0, HOLE.1), HOLE.2))
            .unwrap();
        let sketch = add_in(doc, FeatureBox::new(f.clone()), plate);
        let e = extrude_of(doc, sketch, "10 mm");
        let extrude = add_in(doc, e, plate);
        assert_ok(doc, extrude);
        let mut g = SketchFeature::new(PlaneInput::OriginXY);
        g.edit_sketch(|s| s.add_circle(Point2::new(0.0, 0.0), HOLE.2))
            .unwrap();
        let pin_sketch = add_in(doc, FeatureBox::new(g), pin);
        let e = extrude_of(doc, pin_sketch, &format!("{PIN_H} mm"));
        let pin_extrude = add_in(doc, e, pin);
        assert_ok(doc, pin_extrude);
        Fixture {
            plate,
            p_occ,
            pin,
            q_occ,
            sketch,
            feature: f,
            circle,
            extrude,
            body: body0(extrude),
            pin_body: body0(pin_extrude),
        }
    }

    fn topo(doc: &Document, body: BodyId, kind: TopoKind, index: u32) -> EntityRef {
        EntityRef::Topo(
            naming::topo_ref_at(&**doc.evaluated(), kernel(), body, kind, index)
                .expect("the sub-shape is named"),
        )
    }

    fn corners(shape: &Shape, f: BrepFace) -> Vec<Point3> {
        shape
            .face_edges(f)
            .iter()
            .flat_map(|&e| shape.edge_vertices(e))
            .map(|v| shape.vertex_point(v))
            .collect()
    }

    fn one<T: Copy>(found: &[T]) -> T {
        assert_eq!(found.len(), 1);
        found[0]
    }

    /// The planar face whose vertices all have `coordinate == value`.
    fn side(shape: &Shape, axis: usize, value: f64) -> u32 {
        let found: Vec<u32> = shape
            .faces()
            .filter(|&f| {
                matches!(shape.surface(f), Surface::Plane(_))
                    && corners(shape, f)
                        .iter()
                        .all(|v| (v[axis] - value).abs() < EPS)
            })
            .map(|f| f.0)
            .collect();
        one(&found)
    }

    fn cylinder(shape: &Shape) -> (u32, Vec3) {
        let found: Vec<(u32, Vec3)> = shape
            .faces()
            .filter_map(|f| match shape.surface(f) {
                Surface::Cylinder { frame, .. } => Some((f.0, frame.normal.get())),
                _ => None,
            })
            .collect();
        one(&found)
    }

    /// The circular edge at height `z`.
    fn circle_at(shape: &Shape, z: f64) -> u32 {
        let found: Vec<u32> = shape
            .edges()
            .filter(|&e| {
                matches!(shape.curve(e), Some((Curve3::Circle { frame, .. }, _, _))
                    if (frame.origin.z - z).abs() < EPS)
            })
            .map(|e| e.0)
            .collect();
        one(&found)
    }

    /// The straight edge from `a` to `b` (either direction), and its two ends in edge order.
    fn line_edge(shape: &Shape, a: Point3, b: Point3) -> (u32, Point3, Point3) {
        let found: Vec<(u32, Point3, Point3)> = shape
            .edges()
            .filter_map(|e| {
                let [p, q] = shape.edge_vertices(e).map(|v| shape.vertex_point(v));
                let hit = (p.distance(a) < EPS && q.distance(b) < EPS)
                    || (p.distance(b) < EPS && q.distance(a) < EPS);
                hit.then_some((e.0, p, q))
            })
            .collect();
        one(&found)
    }

    fn vertex_at(shape: &Shape, p: Point3) -> u32 {
        let found: Vec<u32> = (0..shape.count(amg_brep::SubKind::Vertex))
            .filter(|&v| shape.vertex_point(amg_brep::VertexId(v)).distance(p) < EPS)
            .collect();
        one(&found)
    }

    /// Done-when 1: every `OriginAt` variant on the box-with-hole + pin fixture gives the
    /// expected frame within 1e-9 (incl. the x-rule fallback and flip / angle / offset).
    #[test]
    fn every_origin_snap_on_the_box_with_hole_and_pin_gives_the_expected_frame() {
        let mut doc = doc("brep-origins");
        let fx = fixture(&mut doc);
        let xy25 = add_in(
            &mut doc,
            FeatureBox::new(ConstructPlane {
                def: PlaneDef::Offset {
                    base: RefInput::Origin(OriginEntity::XYPlane),
                    distance: expr("25 mm"),
                },
            }),
            fx.plate,
        );
        let shape = brep(&doc, fx.body);
        let pin = brep(&doc, fx.pin_body);
        let t = |kind, i| topo(&doc, fx.body, kind, i);
        let tp = |kind, i| topo(&doc, fx.pin_body, kind, i);
        let p3 = Point3::new;
        let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);

        let top = side(&shape, 2, 10.0);
        let x40 = side(&shape, 0, 40.0);
        let (hole, axis) = cylinder(&shape);
        let hole_top = circle_at(&shape, 10.0);
        let hole_bottom = circle_at(&shape, 0.0);
        let (front, f0, f1) = line_edge(&shape, p3(0.0, 0.0, 10.0), p3(40.0, 0.0, 10.0));
        let (left, l0, l1) = line_edge(&shape, p3(0.0, 0.0, 10.0), p3(0.0, 30.0, 10.0));
        let corner = vertex_at(&shape, p3(40.0, 30.0, 10.0));
        let origin_v = vertex_at(&shape, p3(0.0, 0.0, 0.0));
        let pin_bottom = circle_at(&pin, 0.0);
        let pin_top = side(&pin, 2, PIN_H);
        let (pin_face, pin_axis) = cylinder(&pin);

        // Expected values from the fixture's dimensions.
        let front_dir = (f1 - f0).normalize();
        let left_dir = (l1 - l0).normalize();
        let a_rect = 40.0 * 30.0;
        let a_hole = PI * HOLE.2 * HOLE.2;
        let centroid =
            (p3(20.0, 15.0, 10.0) * a_rect - p3(HOLE.0, HOLE.1, 10.0) * a_hole) / (a_rect - a_hole);
        // The hole's axis direction is the cylinder's (z = ±Z); its extent runs from the low
        // end to the high end along it.
        let s = axis.z.signum();
        let (lo, hi) = if s > 0.0 { (0.0, 10.0) } else { (10.0, 0.0) };
        let hole_at = |h: f64| frame(p3(HOLE.0, HOLE.1, h), z * s, x);
        let pin_s = pin_axis.z.signum();
        let Surface::Plane(top_plane) = shape.surface(BrepFace(top)) else {
            panic!("top is not planar");
        };
        let uv = [3.0, 4.0];
        let on_top = top_plane.to_world(Point2::new(uv[0], uv[1]));
        let top_center = frame(centroid, z, x);

        let mut x_left =
            JointOrigin::new(vec![], OriginAt::CircleCenter(t(TopoKind::Edge, hole_top)));
        x_left.align.x_axis = Some(t(TopoKind::Edge, left));

        let cases: Vec<(&str, ComponentId, JointOrigin, Transform)> = vec![
            (
                "vertex",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::Vertex(t(TopoKind::Vertex, corner))),
                frame(p3(40.0, 30.0, 10.0), z, x),
            ),
            (
                "vertex with a z hint",
                fx.plate,
                JointOrigin {
                    z_hint: Some(Vec3::NEG_Y),
                    ..JointOrigin::new(vec![], OriginAt::Vertex(t(TopoKind::Vertex, origin_v)))
                },
                frame(p3(0.0, 0.0, 0.0), -y, x),
            ),
            (
                "straight edge start (x-rule fallback to +Y)",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::EdgeStart(t(TopoKind::Edge, front))),
                frame(f0, front_dir, y),
            ),
            (
                "straight edge middle",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::EdgeMid(t(TopoKind::Edge, front))),
                frame(p3(20.0, 0.0, 10.0), front_dir, y),
            ),
            (
                "straight edge end",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::EdgeEnd(t(TopoKind::Edge, front))),
                frame(f1, front_dir, y),
            ),
            (
                "hole top rim centre: z out of the top face",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::CircleCenter(t(TopoKind::Edge, hole_top))),
                frame(p3(HOLE.0, HOLE.1, 10.0), z, x),
            ),
            (
                "hole bottom rim centre: z out of the bottom face",
                fx.plate,
                JointOrigin::new(
                    vec![],
                    OriginAt::CircleCenter(t(TopoKind::Edge, hole_bottom)),
                ),
                frame(p3(HOLE.0, HOLE.1, 0.0), -z, x),
            ),
            (
                "top face centre: the area centroid of the face with the hole",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::FaceCenter(t(TopoKind::Face, top))),
                top_center,
            ),
            (
                "side face centre: normal +X, x falls back to +Y",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::FaceCenter(t(TopoKind::Face, x40))),
                frame(p3(40.0, 15.0, 5.0), x, y),
            ),
            (
                "hole face centre: the middle of the axis",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::FaceCenter(t(TopoKind::Face, hole))),
                hole_at(5.0),
            ),
            (
                "hole axis start",
                fx.plate,
                JointOrigin::new(
                    vec![],
                    OriginAt::AxisPoint {
                        face: t(TopoKind::Face, hole),
                        at: AxisPos::Start,
                    },
                ),
                hole_at(lo),
            ),
            (
                "hole axis middle",
                fx.plate,
                JointOrigin::new(
                    vec![],
                    OriginAt::AxisPoint {
                        face: t(TopoKind::Face, hole),
                        at: AxisPos::Mid,
                    },
                ),
                hole_at(5.0),
            ),
            (
                "hole axis end",
                fx.plate,
                JointOrigin::new(
                    vec![],
                    OriginAt::AxisPoint {
                        face: t(TopoKind::Face, hole),
                        at: AxisPos::End,
                    },
                ),
                hole_at(hi),
            ),
            (
                "point on the top face",
                fx.plate,
                JointOrigin::new(
                    vec![],
                    OriginAt::PointOnFace {
                        face: t(TopoKind::Face, top),
                        uv,
                    },
                ),
                frame(on_top, z, x),
            ),
            (
                "construction plane",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::Construction(ConstructionId(xy25))),
                frame(p3(0.0, 0.0, 25.0), z, x),
            ),
            (
                "component origin",
                fx.plate,
                JointOrigin::new(vec![], OriginAt::ComponentOrigin),
                Transform::IDENTITY,
            ),
            (
                "pin bottom rim centre",
                fx.pin,
                JointOrigin::new(
                    vec![],
                    OriginAt::CircleCenter(tp(TopoKind::Edge, pin_bottom)),
                ),
                frame(p3(0.0, 0.0, 0.0), -z, x),
            ),
            (
                "pin top face centre",
                fx.pin,
                JointOrigin::new(vec![], OriginAt::FaceCenter(tp(TopoKind::Face, pin_top))),
                frame(p3(0.0, 0.0, PIN_H), z, x),
            ),
            (
                "pin cylinder centre",
                fx.pin,
                JointOrigin::new(vec![], OriginAt::FaceCenter(tp(TopoKind::Face, pin_face))),
                frame(p3(0.0, 0.0, PIN_H / 2.0), z * pin_s, x),
            ),
            (
                "top face centre, flipped, 30°, offset (1, 2, 3)",
                fx.plate,
                aligned(
                    JointOrigin::new(vec![], OriginAt::FaceCenter(t(TopoKind::Face, top))),
                    true,
                    "30 deg",
                    ["1 mm", "2 mm", "3 mm"],
                ),
                top_center
                    * Transform::from_rotation_x(PI)
                    * Transform::from_rotation_z(FRAC_PI_6)
                    * Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
            ),
            (
                "rim centre with x along the left edge",
                fx.plate,
                x_left,
                frame(p3(HOLE.0, HOLE.1, 10.0), z, left_dir),
            ),
        ];
        let rim_mid = JointOrigin::new(vec![], OriginAt::EdgeMid(t(TopoKind::Edge, hole_top)));
        let mut worst = 0.0f64;
        for (name, ctx, origin, want) in &cases {
            let id = add_in(&mut doc, origin_feature(origin.clone()), *ctx);
            assert_ok(&doc, id);
            let got = frame_of(&doc, id);
            let err = max_diff(&got, want);
            worst = worst.max(err);
            assert!(err < EPS, "{name}: {got:?} vs {want:?} (error {err:e})");
            // Through a tool, in world space.
            let mut tool = origin.clone();
            tool.path = vec![if *ctx == fx.plate { fx.p_occ } else { fx.q_occ }];
            let world = origin_frame_in(doc.design(), doc.evaluated(), &tool).unwrap();
            let place = doc.evaluated().world_transform(&tool.path).unwrap();
            let err = max_diff(&world, &(place * *want));
            worst = worst.max(err);
            assert!(err < EPS, "{name} (tool): error {err:e}");
        }
        // An edge middle on the circle: on the rim, in the top plane.
        let mid = add_in(&mut doc, origin_feature(rim_mid), fx.plate);
        let m = frame_of(&doc, mid);
        assert!((m.translation.z - 10.0).abs() < EPS);
        let r = (m.translation - p3(HOLE.0, HOLE.1, 10.0)).length();
        assert!((r - HOLE.2).abs() < EPS);
        assert!((m.matrix3.z_axis - z).length() < EPS);
        println!(
            "ASM-03 DW1 (B-rep fixture): {} cases + rim middle, worst frame error {worst:e}",
            cases.len()
        );
    }

    fn axis_line(shape: &Shape, face: u32, place: &Transform) -> (Point3, Vec3) {
        let Surface::Cylinder { frame, .. } = shape.surface(BrepFace(face)) else {
            panic!("not a cylinder");
        };
        (
            place.transform_point3(frame.origin),
            place.transform_vector3(frame.normal.get()),
        )
    }

    /// Distance of `p` from the line through `o` along unit `d`.
    fn off_line(p: Point3, o: Point3, d: Vec3) -> f64 {
        let v = p - o;
        (v - d * d.dot(v)).length()
    }

    /// Done-when 3: `snap_placement` puts the pin in the hole: axes coincide within 1e-9 mm,
    /// rim on rim (revolute) and centred in the hole (cylindrical on the axis middles).
    #[test]
    fn snap_placement_puts_the_pin_in_the_hole() {
        let mut doc = doc("brep-snap");
        let fx = fixture(&mut doc);
        let root = doc.design().root();
        let shape = brep(&doc, fx.body);
        let pin = brep(&doc, fx.pin_body);
        let (hole, _) = cylinder(&shape);
        let (pin_face, _) = cylinder(&pin);
        let hole_top = circle_at(&shape, 10.0);
        let pin_bottom = circle_at(&pin, 0.0);
        let rims = JointFeature::new(
            JointKind::Revolute,
            JointOrigin::new(
                vec![fx.q_occ],
                OriginAt::CircleCenter(topo(&doc, fx.pin_body, TopoKind::Edge, pin_bottom)),
            ),
            JointOrigin::new(
                vec![fx.p_occ],
                OriginAt::CircleCenter(topo(&doc, fx.body, TopoKind::Edge, hole_top)),
            ),
        );
        let mid = |body: BodyId, face: u32| OriginAt::AxisPoint {
            face: topo(&doc, body, TopoKind::Face, face),
            at: AxisPos::Mid,
        };
        let centred = JointFeature::new(
            JointKind::Cylindrical,
            JointOrigin::new(vec![fx.q_occ], mid(fx.pin_body, pin_face)),
            JointOrigin::new(vec![fx.p_occ], mid(fx.body, hole)),
        );
        let mut worst = 0.0f64;
        for (name, f, pin_ref_z, hole_ref_z) in [
            ("rim on rim", rims, 0.0, 10.0),
            ("centred", centred, PIN_H / 2.0, 5.0),
        ] {
            let joint = add_in(&mut doc, FeatureBox::new(f), root);
            assert_ok(&doc, joint);
            let j = joint_of(&doc, joint);
            let local =
                snap_placement(&j, doc.evaluated().placements(), &JointState::default()).unwrap();
            doc.apply(Command::SetOccurrenceTransforms {
                moves: vec![(fx.q_occ, local)],
            })
            .unwrap();
            doc.recompute_blocking(jobs()).unwrap();
            let eval = doc.evaluated();
            let pw = eval.world_transform(&[fx.p_occ]).unwrap();
            let qw = eval.world_transform(&[fx.q_occ]).unwrap();
            let (ho, hd) = axis_line(&shape, hole, &pw);
            let (po, pd) = axis_line(&pin, pin_face, &qw);
            // Axes coincide: two points of the pin axis lie on the hole axis, directions
            // parallel.
            let err = off_line(po, ho, hd)
                .max(off_line(po + pd * 10.0, ho, hd))
                .max(hd.cross(pd).length());
            worst = worst.max(err);
            assert!(err < EPS, "{name}: axis error {err:e}");
            // The reference points meet.
            let hole_p = pw.transform_point3(Point3::new(HOLE.0, HOLE.1, hole_ref_z));
            let pin_p = qw.transform_point3(Point3::new(0.0, 0.0, pin_ref_z));
            let gap = hole_p.distance(pin_p);
            worst = worst.max(gap);
            assert!(gap < EPS, "{name}: gap {gap:e}");
            // Rim on rim: the pin stands on the plate (its top 30 mm above the plate bottom).
            if name == "rim on rim" {
                let top = pw
                    .inverse()
                    .transform_point3(qw.transform_point3(Point3::new(0.0, 0.0, PIN_H)));
                assert!((top - Point3::new(HOLE.0, HOLE.1, 10.0 + PIN_H)).length() < EPS);
            }
            doc.apply(Command::DeleteFeatures { ids: vec![joint] })
                .unwrap();
            doc.recompute_blocking(jobs()).unwrap();
        }
        println!("ASM-03 DW3: worst axis / point error after the snap {worst:e} mm");
    }

    /// Done-when 4: editing the hole position upstream moves the joint frame (DOC-06 naming);
    /// deleting the hole face gives the joint an error naming the reference.
    #[test]
    fn the_joint_follows_the_hole_and_fails_naming_it_when_it_is_gone() {
        let mut doc = doc("brep-upstream");
        let fx = fixture(&mut doc);
        let root = doc.design().root();
        let shape = brep(&doc, fx.body);
        let (hole, _) = cylinder(&shape);
        let face = topo(&doc, fx.body, TopoKind::Face, hole);
        let rim = topo(&doc, fx.body, TopoKind::Edge, circle_at(&shape, 10.0));
        let pin_rim = topo(
            &doc,
            fx.pin_body,
            TopoKind::Edge,
            circle_at(&brep(&doc, fx.pin_body), 0.0),
        );
        let on_face = add_in(
            &mut doc,
            FeatureBox::new(JointFeature::new(
                JointKind::Cylindrical,
                JointOrigin::new(vec![fx.q_occ], OriginAt::CircleCenter(pin_rim.clone())),
                JointOrigin::new(
                    vec![fx.p_occ],
                    OriginAt::AxisPoint {
                        face: face.clone(),
                        at: AxisPos::Mid,
                    },
                ),
            )),
            root,
        );
        let on_rim = add_in(
            &mut doc,
            FeatureBox::new(JointFeature::new(
                JointKind::Revolute,
                JointOrigin::new(vec![fx.q_occ], OriginAt::CircleCenter(pin_rim)),
                JointOrigin::new(vec![fx.p_occ], OriginAt::CircleCenter(rim.clone())),
            )),
            root,
        );
        assert_ok(&doc, on_face);
        assert_ok(&doc, on_rim);

        // Move the hole to (25, 18).
        let mut f = fx.feature.clone();
        move_center(&mut f, fx.circle, Point2::new(25.0, 18.0));
        edit(&mut doc, fx.sketch, FeatureBox::new(f.clone()));
        let e = extrude_of(&doc, fx.sketch, "10 mm");
        edit(&mut doc, fx.extrude, e);
        assert_ok(&doc, fx.extrude);
        assert_ok(&doc, on_face);
        assert_ok(&doc, on_rim);
        let a = joint_of(&doc, on_face).a.translation;
        assert!((a - Vec3::new(25.0, 18.0, 5.0)).length() < EPS, "{a}");
        let a = joint_of(&doc, on_rim).a.translation;
        assert!((a - Vec3::new(25.0, 18.0, 10.0)).length() < EPS, "{a}");

        // Delete the circle: a plain box, no hole face.
        f.edit_sketch(|s| s.remove_entities(&[fx.circle]).map(|_| ()))
            .unwrap();
        edit(&mut doc, fx.sketch, FeatureBox::new(f));
        let e = extrude_of(&doc, fx.sketch, "10 mm");
        edit(&mut doc, fx.extrude, e);
        assert_ok(&doc, fx.extrude);
        assert_eq!(faces(&brep(&doc, fx.body)), 6);
        for (joint, reference) in [(on_face, face), (on_rim, rim)] {
            let d = error(&doc, joint);
            assert_eq!(d.entities, vec![reference], "{}", d.message);
            assert!(
                matches!(
                    d.cause,
                    Some(ErrorCause::Resolve(ResolveError::NotFound { .. }))
                ),
                "{:?}",
                d.cause
            );
            assert!(doc.evaluated().asm_item(joint).is_none());
        }
    }
}
