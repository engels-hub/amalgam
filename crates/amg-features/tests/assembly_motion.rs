//! ASM-06: motion links (`assembly.motion_link`), driving joints and motion studies
//! (`assembly.motion_study`). Origins sit at component origins with alignment offsets, so no
//! kernel is needed.
//!
//! Done-when coverage (3, the dialogs, is in `amg-ui/tests/assembly_motion.rs`):
//! 1. `dw1_a_gear_pair_linked_2_to_1_stays_in_phase_over_five_turns`
//! 2. `dw2_a_rack_and_pinion_tracks_2_pi_r_per_turn`
//! 4. `dw4_a_four_bar_study_of_360_steps_matches_the_golden_within_the_budget` (the 200 ms
//!    assertion runs under `AMG_STRICT_TIMING=1`; the time is always printed)
//! 5. `dw5_a_study_survives_save_load_and_undo`
//!
//! Measured worst errors are printed (`--nocapture`) for the WP report.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "tests"
)]

#[path = "../../amg-doc/tests/asm_fixtures/mod.rs"]
mod fixtures;

use std::f64::consts::{PI, TAU};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::Transform;
use amg_doc::joints::{AsmDrag, AsmError, ContactCheck, JointKind, Stop, ValueSel, items_in_order};
use amg_doc::{
    Command, ComponentId, CreatedId, Document, Expr, ExprSrc, FeatureBox, FeatureId, Health,
    OccPath, OccurrenceId, Placements, SaveOptions, load, save,
};
use amg_features::assembly::motion::{
    self, EvalTrack, MOTION_STUDY_KIND, MotionStudy, Playback, Track, joint_value, play, studies,
};
use amg_features::assembly::{
    JointFeature, JointOrigin, LimitSpec, MotionLinkFeature, OriginAt, motion_link,
};
use amg_jobs::{JobError, JobSystem};
use fixtures::{angle_z, at, dangle, four_bar, four_bar_locals, new_occ};

fn jobs() -> &'static JobSystem {
    static JOBS: std::sync::OnceLock<JobSystem> = std::sync::OnceLock::new();
    JOBS.get_or_init(fixtures::jobs)
}

fn expr(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn new_doc(name: &str) -> Document {
    amg_features::assembly::link();
    Document::new(name)
}

fn add(doc: &mut Document, context: ComponentId, feature: FeatureBox) -> FeatureId {
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature,
            context,
            name: None,
        })
        .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    out.created
        .iter()
        .find_map(|c| match c {
            CreatedId::Feature(f) => Some(*f),
            _ => None,
        })
        .unwrap()
}

fn health(doc: &Document, f: FeatureId) -> Health {
    doc.evaluated().node(f).unwrap().health.clone()
}

/// A joint of `o` (moves) to the root at x = `x`; the values grow with the part's own motion.
fn root_joint(kind: JointKind, o: OccurrenceId, x: f64) -> JointFeature {
    let mut from = JointOrigin::new(vec![o], OriginAt::ComponentOrigin);
    from.align.flip = true;
    let mut to = JointOrigin::new(vec![], OriginAt::ComponentOrigin);
    to.align.offset[0] = expr(&format!("{x} mm"));
    JointFeature::new(kind, from, to)
}

fn limits(min: Option<&str>, max: Option<&str>, rest: Option<&str>) -> LimitSpec {
    LimitSpec {
        min: min.map(expr),
        max: max.map(expr),
        rest: rest.map(expr),
    }
}

fn link_of(
    doc: &Document,
    a: (FeatureId, ValueSel),
    b: (FeatureId, ValueSel),
    ratio: (&str, &str),
    reverse: bool,
) -> MotionLinkFeature {
    let mut l = motion_link(doc.design(), doc.evaluated(), a, b).unwrap();
    l.ratio_a = expr(ratio.0);
    l.ratio_b = expr(ratio.1);
    l.reverse = reverse;
    l
}

fn local(doc: &Document, o: OccurrenceId) -> Transform {
    doc.evaluated().placements().local(o).unwrap()
}

fn value(doc: &Document, f: FeatureId, v: ValueSel) -> f64 {
    joint_value(doc.design(), doc.evaluated(), f, v).unwrap()
}

const ROT: ValueSel = ValueSel::Rotation;
const SLIDE: ValueSel = ValueSel::Slide;

fn run(doc: &Document, study: &MotionStudy) -> Result<Playback, JobError<AsmError>> {
    play(
        jobs(),
        doc.snapshot(),
        Arc::clone(doc.evaluated()),
        study.clone(),
        None,
    )
    .wait_blocking()
}

fn track(joint: FeatureId, value: ValueSel, keys: &[(f64, &str)]) -> Track {
    Track {
        joint,
        value,
        keys: keys.iter().map(|(s, e)| (*s, expr(e))).collect(),
    }
}

/// Two revolutes in the root, 30 mm apart.
fn two_gears(doc: &mut Document) -> ([OccurrenceId; 2], [FeatureId; 2]) {
    let root = doc.design().root();
    let (_, ga) = new_occ(doc, root, at(0.0, 0.0, 0.0));
    let (_, gb) = new_occ(doc, root, at(30.0, 0.0, 0.0));
    let ja = add(
        doc,
        root,
        FeatureBox::new(root_joint(JointKind::Revolute, ga, 0.0)),
    );
    let jb = add(
        doc,
        root,
        FeatureBox::new(root_joint(JointKind::Revolute, gb, 30.0)),
    );
    ([ga, gb], [ja, jb])
}

// ---- Done-when 1 ------------------------------------------------------------------------------

#[test]
fn dw1_a_gear_pair_linked_2_to_1_stays_in_phase_over_five_turns() {
    let mut doc = new_doc("gears");
    let root = doc.design().root();
    let ([ga, gb], [ja, jb]) = two_gears(&mut doc);
    let before = [local(&doc, ga), local(&doc, gb)];
    let l = link_of(&doc, (ja, ROT), (jb, ROT), ("360 deg", "180 deg"), true);
    let link = add(&mut doc, root, FeatureBox::new(l));
    assert_eq!(health(&doc, link), Health::Ok);
    assert_eq!(
        before,
        [local(&doc, ga), local(&doc, gb)],
        "creating the link moves nothing"
    );
    assert_eq!(doc.evaluated().asm_dof(), &[(root, 1)]);

    // 5° at a time.
    let eval = Arc::clone(doc.evaluated());
    let mut drag = AsmDrag::for_joint(doc.design(), &eval, ja).unwrap();
    let mut worst = 0.0f64;
    for step in 1..=360 {
        let th = f64::from(step * 5).to_radians();
        let f = drag.drive(ja, ROT, th);
        assert_eq!(f.stopped, None);
        let a = angle_z(&f.placements.local(ga).unwrap());
        let b = angle_z(&f.placements.local(gb).unwrap());
        worst = worst
            .max(dangle(a, th).abs())
            .max(dangle(b, -0.5 * th).abs());
        let (va, vb) = (
            drag.joint_state(ja).unwrap().values[0].1,
            drag.joint_state(jb).unwrap().values[0].1,
        );
        worst = worst.max((va - th).abs()).max((vb + 0.5 * th).abs());
    }
    // All five turns in one call, from the start (the ramp counts the turns).
    let mut once = AsmDrag::for_joint(doc.design(), &eval, ja).unwrap();
    assert_eq!(once.drive_steps(&[(ja, ROT, 10.0 * PI)]), 180);
    once.drive(ja, ROT, 10.0 * PI);
    let v = |d: &AsmDrag, f| d.joint_state(f).unwrap().values[0].1;
    let phase = (v(&once, jb) + 0.5 * v(&once, ja)).abs();
    assert_eq!(v(&once, ja), 10.0 * PI, "the driven value is the target");
    assert!((v(&once, jb) + 5.0 * PI).abs() < 1e-9);
    // Driving the slow gear turns the fast one twice as far.
    let mut back = AsmDrag::for_joint(doc.design(), &eval, jb).unwrap();
    assert_eq!(
        back.drive_steps(&[(jb, ROT, -5.0 * PI)]),
        180,
        "the fast gear counts"
    );
    back.drive(jb, ROT, -5.0 * PI);
    let other = (v(&back, ja) - 10.0 * PI).abs();
    worst = worst.max(phase).max(other);

    // Committed, recomputed, saved and loaded: still in phase, the turns are kept.
    doc.apply(drag.finish_driven()).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let path = std::env::temp_dir().join(format!("amg-asm06-gears-{}.amg", std::process::id()));
    save(&path, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut loaded = load(&path).unwrap().into_document();
    let _ = std::fs::remove_file(&path);
    loaded.recompute_blocking(jobs()).unwrap();
    for d in [&doc, &loaded] {
        assert_eq!(health(d, link), Health::Ok);
        let e = (value(d, ja, ROT) - 10.0 * PI)
            .abs()
            .max((value(d, jb, ROT) + 5.0 * PI).abs());
        worst = worst.max(e);
    }
    println!("ASM-06 DW1 (gear pair 2:1, 5 turns): worst angle / phase error {worst:e} rad");
    assert!(worst < 1e-9, "{worst:e}");
}

// ---- Done-when 2 ------------------------------------------------------------------------------

#[test]
fn dw2_a_rack_and_pinion_tracks_2_pi_r_per_turn() {
    let mut doc = new_doc("rack");
    let root = doc.design().root();
    let (_, pinion) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let (_, rack) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let jp = add(
        &mut doc,
        root,
        FeatureBox::new(root_joint(JointKind::Revolute, pinion, 0.0)),
    );
    let mut slider = root_joint(JointKind::Slider, rack, 0.0);
    slider.motion_axis = amg_features::assembly::JointAxis::X;
    let jr = add(&mut doc, root, FeatureBox::new(slider));
    let ratio = format!("{} mm", TAU * 10.0);
    let l = link_of(&doc, (jp, ROT), (jr, SLIDE), ("360 deg", &ratio), false);
    let link = add(&mut doc, root, FeatureBox::new(l));
    assert_eq!(health(&doc, link), Health::Ok);
    let eval = Arc::clone(doc.evaluated());
    let mut drag = AsmDrag::for_joint(doc.design(), &eval, jp).unwrap();
    let start = eval.placements().local(rack).unwrap().translation;
    let (mut worst, mut off) = (0.0f64, 0.0f64);
    let mut dir = None;
    for step in 1..=144 {
        let th = f64::from(step * 5).to_radians();
        let f = drag.drive(jp, ROT, th);
        let moved = f.placements.local(rack).unwrap().translation - start;
        // The slide direction is ±x (the joint's axis); it must not change.
        let d = *dir.get_or_insert(moved.x.signum());
        worst = worst
            .max((d * moved.x - 10.0 * th).abs())
            .max((drag.joint_state(jr).unwrap().values[0].1 - 10.0 * th).abs());
        off = off.max(moved.y.abs()).max(moved.z.abs());
    }
    // Driving the rack turns the pinion.
    let mut back = AsmDrag::for_joint(doc.design(), &eval, jr).unwrap();
    back.drive(jr, SLIDE, TAU * 10.0);
    let turn = (back.joint_state(jp).unwrap().values[0].1 - TAU).abs();
    println!(
        "ASM-06 DW2 (rack and pinion, 2 turns): worst slide error {worst:e} mm, off axis {off:e} mm, pinion from rack {turn:e} rad"
    );
    assert!(worst < 1e-9 && off < 1e-9 && turn < 1e-9);
}

// ---- Done-when 4 ------------------------------------------------------------------------------

#[test]
fn dw4_a_four_bar_study_of_360_steps_matches_the_golden_within_the_budget() {
    let mut fb = four_bar(0.0, 1.0);
    fb.doc.recompute_blocking(jobs()).unwrap();
    let study = MotionStudy {
        name: "Crank".into(),
        steps: 360,
        tracks: vec![track(
            fb.joints[0],
            ROT,
            &[(0.0, "0 deg"), (360.0, "360 deg")],
        )],
    };
    let mut times = Vec::new();
    let mut play = None;
    for _ in 0..7 {
        let t0 = Instant::now();
        play = Some(run(&fb.doc, &study).unwrap());
        times.push(t0.elapsed());
    }
    times.sort();
    let play = play.unwrap();
    assert_eq!(play.frames.len(), 361);
    assert!(play.stops.is_empty(), "{:?}", play.stops);

    let mut worst = 0.0f64;
    for (i, f) in play.frames.iter().enumerate() {
        let th = f64::from(u32::try_from(i).unwrap()).to_radians();
        for (o, want) in fb.occ.iter().zip(four_bar_locals(th, 1.0)) {
            let got = f.local(*o).unwrap().to_cols_array();
            for (g, w) in got.iter().zip(want.to_cols_array()) {
                worst = worst.max((g - w).abs());
            }
        }
    }
    // The ASM-04 golden rows of this branch (every 10°).
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/asm/four_bar.json"
    );
    let json: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let rows: Vec<Vec<f64>> = serde_json::from_value(json["rows"].clone()).unwrap();
    let mut matched = 0;
    let mut golden = 0.0f64;
    for r in rows.iter().filter(|r| r[0] == 1.0) {
        let i = (0..361usize)
            .find(|i| (f64::from(u32::try_from(*i).unwrap()).to_radians() - r[1]).abs() < 1e-12)
            .expect("a frame per golden angle");
        let got = angle_z(&play.frames[i].local(fb.occ[2]).unwrap());
        golden = golden.max(dangle(got, r[2]).abs());
        matched += 1;
    }
    println!(
        "ASM-06 DW4 (4-bar, 360 steps): playback job median {:?}, max {:?} (budget 200 ms); {matched} golden rows, worst rocker error {golden:e} rad; worst placement entry vs closed form {worst:e}",
        times[times.len() / 2],
        times[times.len() - 1]
    );
    assert_eq!(matched, 36);
    assert!(golden < 1e-9 && worst < 1e-9);
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(times[times.len() / 2] < Duration::from_millis(200));
    }
}

// ---- Done-when 5 ------------------------------------------------------------------------------

#[test]
fn dw5_a_study_survives_save_load_and_undo() {
    let mut doc = new_doc("study-io");
    let (_, [ja, jb]) = two_gears(&mut doc);
    let study = MotionStudy {
        name: "Sweep".into(),
        steps: 24,
        tracks: vec![
            track(
                ja,
                ROT,
                &[(0.0, "0 deg"), (12.5, "1 rad"), (24.0, "2 * 45 deg")],
            ),
            track(jb, ROT, &[(6.0, "-30 deg")]),
        ],
    };
    let one = |d: &Document| -> Vec<MotionStudy> {
        studies(d.design())
            .into_iter()
            .map(|(_, s)| s.unwrap())
            .collect()
    };
    assert_eq!(motion::next_name(doc.design()), "Motion Study 1");
    doc.apply(study.add_command()).unwrap();
    assert_eq!(one(&doc), std::slice::from_ref(&study));
    let key = studies(doc.design())[0].0.clone();
    assert_eq!(key.kind, MOTION_STUDY_KIND);

    let path = std::env::temp_dir().join(format!("amg-asm06-study-{}.amg", std::process::id()));
    save(&path, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut loaded = load(&path).unwrap().into_document();
    let _ = std::fs::remove_file(&path);
    loaded.recompute_blocking(jobs()).unwrap();
    assert_eq!(one(&loaded), std::slice::from_ref(&study), "save / load");
    let (a, b) = (
        run(&doc, &study).unwrap(),
        run(&loaded, &one(&loaded)[0]).unwrap(),
    );
    assert_eq!(a.frames.len(), 25);
    for (x, y) in a.frames.iter().zip(&b.frames) {
        for (o, _) in doc.design().occurrences() {
            assert_eq!(x.local(o), y.local(o), "the loaded study plays the same");
        }
    }

    // Edit, undo, redo, delete, undo.
    let mut edited = study.clone();
    edited.steps = 48;
    edited.tracks.truncate(1);
    doc.apply(edited.command(key.clone())).unwrap();
    assert_eq!(one(&doc), std::slice::from_ref(&edited));
    assert!(doc.undo());
    assert_eq!(one(&doc), std::slice::from_ref(&study), "undo of the edit");
    assert!(doc.redo());
    assert_eq!(one(&doc), std::slice::from_ref(&edited), "redo of the edit");
    doc.apply(motion::delete_command(key)).unwrap();
    assert!(one(&doc).is_empty());
    assert!(doc.undo());
    assert_eq!(
        one(&doc),
        std::slice::from_ref(&edited),
        "undo of the delete"
    );
    assert!(doc.undo());
    assert!(doc.undo());
    assert!(one(&doc).is_empty(), "undo of the creation");
    assert!(doc.redo());
    assert_eq!(
        one(&doc),
        std::slice::from_ref(&study),
        "redo of the creation"
    );
}

// ---- motion links -----------------------------------------------------------------------------

#[test]
fn a_link_on_one_cylindrical_joint_is_a_screw() {
    let mut doc = new_doc("screw");
    let root = doc.design().root();
    let (_, nut) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let j = add(
        &mut doc,
        root,
        FeatureBox::new(root_joint(JointKind::Cylindrical, nut, 0.0)),
    );
    let l = link_of(&doc, (j, ROT), (j, SLIDE), ("360 deg", "1.5 mm"), false);
    let link = add(&mut doc, root, FeatureBox::new(l));
    assert_eq!(health(&doc, link), Health::Ok);
    assert_eq!(doc.evaluated().asm_dof(), &[(root, 1)]);
    let eval = Arc::clone(doc.evaluated());
    let mut d = AsmDrag::for_joint(doc.design(), &eval, j).unwrap();
    let f = d.drive(j, ROT, 4.0 * TAU);
    let z = f.placements.local(nut).unwrap().translation.z;
    assert!((z.abs() - 6.0).abs() < 1e-9, "4 turns of 1.5 mm: {z}");
}

#[test]
fn a_link_captures_the_current_values_and_its_ratios_are_parameters() {
    let mut doc = new_doc("offset gears");
    let root = doc.design().root();
    let ([ga, gb], [ja, jb]) = two_gears(&mut doc);
    let mut d = AsmDrag::for_joint(doc.design(), doc.evaluated(), ja).unwrap();
    d.drive(ja, ROT, 0.7);
    doc.apply(d.finish_driven()).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let before = [local(&doc, ga), local(&doc, gb)];
    let l = link_of(&doc, (ja, ROT), (jb, ROT), ("360 deg", "180 deg"), false);
    assert!((l.v_a0 - 0.7).abs() < 1e-12);
    let link = add(&mut doc, root, FeatureBox::new(l));
    assert_eq!(before, [local(&doc, ga), local(&doc, gb)]);
    let owned = doc
        .design()
        .timeline()
        .node(link)
        .unwrap()
        .1
        .feature
        .get()
        .exprs()
        .iter()
        .filter(|e| matches!(e, Expr::Param(_)))
        .count();
    assert_eq!(owned, 2, "both motions are model parameters");
    let mut d = AsmDrag::for_joint(doc.design(), doc.evaluated(), ja).unwrap();
    d.drive(ja, ROT, 1.7);
    assert!((d.joint_state(jb).unwrap().values[0].1 - 0.5).abs() < 1e-9);
}

#[test]
fn bad_links_are_refused_or_fail_with_a_reason() {
    let mut doc = new_doc("bad links");
    let root = doc.design().root();
    let (_, [ja, jb]) = two_gears(&mut doc);
    let (d, e) = (doc.design(), doc.evaluated());
    assert!(motion_link(d, e, (ja, ROT), (ja, ROT)).is_err(), "itself");
    assert!(
        motion_link(d, e, (ja, ROT), (jb, SLIDE)).is_err(),
        "no such value"
    );
    let l = link_of(&doc, (ja, ROT), (jb, ROT), ("0 deg", "10 deg"), false);
    let zero = add(&mut doc, root, FeatureBox::new(l));
    let Health::Error(why) = health(&doc, zero) else {
        panic!("{:?}", health(&doc, zero));
    };
    assert!(why.message.contains("must not be zero"), "{}", why.message);
    assert!(doc.undo());

    // A linked joint that becomes rigid fails the link, not the joints.
    let l = link_of(&doc, (ja, ROT), (jb, ROT), ("1 deg", "1 deg"), false);
    let link = add(&mut doc, root, FeatureBox::new(l));
    let mut rigid = doc
        .design()
        .timeline()
        .node(jb)
        .unwrap()
        .1
        .feature
        .downcast_ref::<JointFeature>()
        .unwrap()
        .clone();
    rigid.kind = JointKind::Rigid;
    doc.apply(Command::EditFeature {
        id: jb,
        feature: FeatureBox::new(rigid),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    assert!(matches!(health(&doc, link), Health::Error(_)));
    assert_eq!(health(&doc, jb), Health::Ok);
    assert!(
        items_in_order(doc.design(), doc.evaluated())
            .iter()
            .all(|(f, _, _)| *f != link)
    );
}

// ---- driving ----------------------------------------------------------------------------------

#[test]
fn a_drive_stops_at_limits_and_dead_centres_and_ignores_rest_values() {
    // Its own limit.
    let mut doc = new_doc("limits");
    let root = doc.design().root();
    let (_, o) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let mut f = root_joint(JointKind::Revolute, o, 0.0);
    f.limits = vec![(ROT, limits(Some("0 deg"), Some("90 deg"), Some("30 deg")))];
    let j = add(&mut doc, root, FeatureBox::new(f));
    let mut d = AsmDrag::for_joint(doc.design(), doc.evaluated(), j).unwrap();
    assert_eq!(d.drive(j, ROT, 2.0).stopped, Some(Stop::Limit(j, ROT)));
    assert_eq!(d.joint_state(j).unwrap().values[0].1, PI / 2.0);
    let f = d.drive(j, ROT, PI / 4.0);
    assert_eq!(f.stopped, None);
    doc.apply(d.finish_driven()).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    assert!(
        (value(&doc, j, ROT) - PI / 4.0).abs() < 1e-12,
        "no rest value"
    );

    // Another joint's limit, through a link: b reaches 20° when a is at 40°.
    let mut doc = new_doc("linked limit");
    let (_, [ja, jb]) = two_gears(&mut doc);
    let mut f = doc
        .design()
        .timeline()
        .node(jb)
        .unwrap()
        .1
        .feature
        .downcast_ref::<JointFeature>()
        .unwrap()
        .clone();
    f.limits = vec![(ROT, limits(None, Some("20 deg"), None))];
    doc.apply(Command::EditFeature {
        id: jb,
        feature: FeatureBox::new(f),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let l = link_of(&doc, (ja, ROT), (jb, ROT), ("2 deg", "1 deg"), false);
    let root = doc.design().root();
    add(&mut doc, root, FeatureBox::new(l));
    let mut d = AsmDrag::for_joint(doc.design(), doc.evaluated(), ja).unwrap();
    let f = d.drive(ja, ROT, PI);
    assert_eq!(f.stopped, Some(Stop::Limit(jb, ROT)));
    let a = d.joint_state(ja).unwrap().values[0].1;
    println!(
        "ASM-06 drive into a linked limit: a at {} deg",
        a.to_degrees()
    );
    assert!((a - 40f64.to_radians()).abs() < 1e-6, "{a}");

    // A rocker cannot turn all the way round.
    let mut fb = four_bar(0.6, 1.0);
    fb.doc.recompute_blocking(jobs()).unwrap();
    let mut d = AsmDrag::for_joint(fb.doc.design(), fb.doc.evaluated(), fb.joints[3]).unwrap();
    let f = d.drive(fb.joints[3], ROT, 3.0);
    assert_eq!(f.stopped, Some(Stop::Blocked(fb.joints[3], ROT)));
    let th = angle_z(&f.placements.local(fb.occ[0]).unwrap());
    let mut worst = 0.0f64;
    for (o, want) in fb.occ.iter().zip(four_bar_locals(th, 1.0)) {
        let got = f.placements.local(*o).unwrap();
        worst = worst.max((got.translation - want.translation).length());
    }
    // Coupler and crank are in line at the dead centre.
    let coupler = angle_z(&f.placements.local(fb.occ[1]).unwrap());
    let line = (th - coupler).sin().abs();
    println!("ASM-06 rocker dead centre: in line within {line:e}, joints hold within {worst:e} mm");
    assert!(line < 1e-2, "{line}");
    assert!(worst < 1e-5, "{worst}");
}

#[test]
fn rigid_and_unknown_joints_cannot_be_driven() {
    let mut doc = new_doc("rigid");
    let root = doc.design().root();
    let (_, o) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let j = add(
        &mut doc,
        root,
        FeatureBox::new(root_joint(JointKind::Rigid, o, 0.0)),
    );
    let start = |f| AsmDrag::for_joint(doc.design(), doc.evaluated(), f).map(|_| ());
    assert_eq!(start(j), Err(AsmError::NoFreedom));
    assert_eq!(start(FeatureId(9999)), Err(AsmError::BadPath));
}

// ---- playback ---------------------------------------------------------------------------------

#[test]
fn independent_mechanisms_play_together_and_a_frame_becomes_a_pending_move() {
    let mut doc = new_doc("two tracks");
    let ([ga, gb], [ja, jb]) = two_gears(&mut doc);
    let study = MotionStudy {
        name: "Both".into(),
        steps: 10,
        tracks: vec![
            track(ja, ROT, &[(0.0, "0 deg"), (10.0, "720 deg")]),
            track(jb, ROT, &[(5.0, "0 deg"), (10.0, "-50 deg")]),
        ],
    };
    let p = run(&doc, &study).unwrap();
    let b = |i: usize| angle_z(&p.frames[i].local(gb).unwrap()).to_degrees();
    assert!(b(5).abs() < 1e-9 && (b(8) + 30.0).abs() < 1e-9);
    assert!(p.command(0).is_none(), "frame 0 is where the parts are");
    assert!(p.command(99).is_none());
    let depth = doc.history().stack().applied();
    let cmd = p.command(8).unwrap();
    assert!(matches!(cmd, Command::SetPendingPositions { .. }));
    doc.apply(cmd).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(doc.history().stack().applied(), depth + 1);
    assert!(local(&doc, ga).abs_diff_eq(p.frames[8].local(ga).unwrap(), 1e-12));
    assert!(
        (value(&doc, ja, ROT) - 576f64.to_radians()).abs() < 1e-12,
        "turns kept"
    );
    assert_eq!(
        p.joint_state(8, ja).unwrap().values[0].1,
        576f64.to_radians()
    );
}

/// Part `0` may not turn past `1` rad (a stand-in for ASM-07's meshes).
struct Wall(OccurrenceId, f64);

impl ContactCheck for Wall {
    fn penetrating(&self, p: &Placements) -> Option<(OccPath, OccPath)> {
        (angle_z(&p.local(self.0)?) > self.1).then(|| (vec![self.0], vec![]))
    }
}

#[test]
fn playback_stops_at_limits_and_contacts_and_goes_on_when_the_motion_turns_back() {
    let mut doc = new_doc("stops");
    let root = doc.design().root();
    let (_, o) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let mut f = root_joint(JointKind::Revolute, o, 0.0);
    f.limits = vec![(ROT, limits(None, Some("45 deg"), None))];
    let j = add(&mut doc, root, FeatureBox::new(f));
    let study = MotionStudy {
        name: "There and back".into(),
        steps: 12,
        tracks: vec![track(
            j,
            ROT,
            &[(0.0, "0 deg"), (6.0, "60 deg"), (12.0, "0 deg")],
        )],
    };
    let deg = |p: &Playback, i: usize| angle_z(&p.frames[i].local(o).unwrap()).to_degrees();
    let p = run(&doc, &study).unwrap();
    let at: Vec<u32> = p.stops.iter().map(|(s, _)| *s).collect();
    assert_eq!(at, [5, 6, 7]);
    assert_eq!(p.stop(6), Some(&Stop::Limit(j, ROT)));
    assert!((deg(&p, 6) - 45.0).abs() < 1e-9 && deg(&p, 12).abs() < 1e-9);

    let wall: Arc<dyn ContactCheck> = Arc::new(Wall(o, 0.6));
    let p = play(
        jobs(),
        doc.snapshot(),
        Arc::clone(doc.evaluated()),
        study,
        Some(wall),
    )
    .wait_blocking()
    .unwrap();
    assert!(matches!(p.stop(4), Some(Stop::Contact(_, _))));
    assert!((deg(&p, 6) - 30.0).abs() < 1e-9, "{}", deg(&p, 6));
    assert!((deg(&p, 11) - 10.0).abs() < 1e-9 && p.stop(11).is_none());
}

#[test]
fn a_playback_can_be_cancelled_and_bad_studies_say_why() {
    let mut doc = new_doc("cancel");
    let (_, [ja, jb]) = two_gears(&mut doc);
    let long = MotionStudy {
        name: "Long".into(),
        steps: motion::MAX_STEPS,
        tracks: vec![track(
            ja,
            ROT,
            &[(0.0, "0 deg"), (10_000.0, "100000000 deg")],
        )],
    };
    let h = play(
        jobs(),
        doc.snapshot(),
        Arc::clone(doc.evaluated()),
        long.clone(),
        None,
    );
    h.cancel();
    let t0 = Instant::now();
    assert!(matches!(h.wait_blocking(), Err(JobError::Cancelled)));
    assert!(t0.elapsed() < Duration::from_secs(2), "{:?}", t0.elapsed());

    let why = |s: &MotionStudy| match run(&doc, s) {
        Err(JobError::Failed(AsmError::Study(m))) => m,
        other => panic!("{other:?}"),
    };
    let study = |tracks: Vec<Track>| MotionStudy {
        name: "Bad".into(),
        steps: 10,
        tracks,
    };
    assert!(why(&study(vec![track(ja, SLIDE, &[(0.0, "1 mm")])])).contains("joint"));
    assert!(why(&study(vec![track(FeatureId(999), ROT, &[(0.0, "1 deg")])])).contains("deleted"));
    assert!(why(&study(vec![track(ja, ROT, &[(0.0, "nope + 1")])])).contains("nope"));
    assert!(why(&study(vec![track(ja, ROT, &[(11.0, "1 deg")])])).contains("outside"));
    assert!(why(&study(vec![track(ja, ROT, &[])])).contains("no point"));
    let twice = track(jb, ROT, &[(0.0, "1 deg")]);
    assert!(why(&study(vec![twice.clone(), twice])).contains("twice"));
    let same = track(ja, ROT, &[(1.0, "1 deg"), (1.0, "2 deg")]);
    assert!(why(&study(vec![same])).contains("same step"));
    let mut newer = long.to_record();
    newer.version = 2;
    assert!(MotionStudy::from_record(&newer).is_err());
    let t = EvalTrack {
        joint: ja,
        value: ROT,
        keys: vec![(0.0, 1.0)],
    };
    assert_eq!(t.at(5.0), 1.0);
}
