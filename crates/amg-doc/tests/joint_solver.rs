//! ASM-04: the joint solver, the assembly stage of recompute and the joint-aware drag.
//!
//! Done-when coverage (numbers printed with `--no-capture` for the WP report):
//! 1. `four_bar_crank_drag_through_360_degrees_follows_the_closed_form`
//! 2. `golden_*` (note §10 mechanisms 1–6; `tests/golden/asm/*.json`,
//!    `AMG_BLESS=1` rewrites them)
//! 3. FD Jacobian check: unit test `joints::tests` in the library
//! 4. `hundred_runs_give_bit_identical_placements`
//! 5. criterion bench `benches/joints.rs`
//! 6. `an_over_constrained_loop_reports_the_later_joint_and_keeps_the_earlier_result`,
//!    `golden_6_over_constrained_rigid_loop`
//! 7. `editing_a_joint_with_a_pending_move_keeps_its_branch_and_revert_uses_the_captured_seed`

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_lines,
    missing_docs,
    reason = "tests"
)]

#[path = "asm_fixtures/mod.rs"]
mod fixtures;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Mat3, Point3, Transform, Vec3};
use amg_doc::joints::{
    AsmDrag, AsmError, AsmIssue, AsmItem, DragTarget, JointAxis, JointKind, JointState,
    MotionLinkEval, SolveOptions, Stop, ValueSel, assembly_stage, items_in_order, residuals,
    solve_assembly,
};
use amg_doc::{Command, Design, Document, GeomCache, Health, OccurrenceId, Placements};
use fixtures::*;

fn bless() -> bool {
    std::env::var("AMG_BLESS").is_ok_and(|v| !v.is_empty() && v != "0")
}

/// Compares `got` with `tests/golden/asm/<name>.json` (1e-9) or rewrites it under `AMG_BLESS`.
fn golden(name: &str, got: &[Vec<f64>]) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/golden/asm")
        .join(format!("{name}.json"));
    if bless() {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        let text = serde_json::to_string_pretty(&serde_json::json!({ "rows": got })).unwrap();
        std::fs::write(&path, text + "\n").unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e} (run with AMG_BLESS=1)", path.display()));
    let want: serde_json::Value = serde_json::from_str(&text).unwrap();
    let want: Vec<Vec<f64>> = serde_json::from_value(want["rows"].clone()).unwrap();
    assert_eq!(want.len(), got.len(), "{name}: row count");
    for (i, (w, g)) in want.iter().zip(got).enumerate() {
        assert_eq!(w.len(), g.len(), "{name} row {i}");
        for (a, b) in w.iter().zip(g) {
            assert!(
                (a - b).abs() < 1e-9,
                "{name} row {i}: golden {w:?} vs solved {g:?}"
            );
        }
    }
}

fn p95(mut t: Vec<Duration>) -> Duration {
    t.sort();
    t[(t.len() * 95).div_ceil(100).saturating_sub(1)]
}

fn strict() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

/// Largest §5.2 row of every joint item at the evaluated placements (world space).
fn worst_row(doc: &Document) -> f64 {
    let eval = doc.evaluated();
    let mut worst = 0.0f64;
    for (_, _, item) in eval.asm_items() {
        if let AsmItem::Joint(j) = item {
            let a = eval.world_transform(&j.a_path).unwrap() * j.a;
            let b = eval.world_transform(&j.b_path).unwrap() * j.b;
            for r in residuals(j, &a, &b, 100.0) {
                worst = worst.max(r.abs());
            }
        }
    }
    worst
}

fn local(doc: &Document, o: OccurrenceId) -> Transform {
    doc.evaluated().placements().local(o).unwrap()
}

// ---- Done-when 1 -----------------------------------------------------------------------------

#[test]
fn four_bar_crank_drag_through_360_degrees_follows_the_closed_form() {
    let js = jobs();
    let mut fb = four_bar(0.0, 1.0);
    fb.doc.recompute_blocking(&js).unwrap();
    assert!(worst_row(&fb.doc) < 1e-9);
    assert_eq!(fb.doc.evaluated().asm_dof(), &[(fb.ctx, 1)]);
    let [crank, coupler, rocker] = fb.occ;
    let eval = Arc::clone(fb.doc.evaluated());
    let mut drag = AsmDrag::start(
        fb.doc.design(),
        &eval,
        &[crank],
        Point3::new(CRANK, 0.0, 0.0),
    )
    .unwrap();
    assert_eq!(drag.dof(), 1);
    assert_eq!(drag.moving(), vec![crank, coupler, rocker]);
    let mut times = Vec::new();
    let mut worst_rocker = 0.0f64;
    let mut worst_crank = 0.0f64;
    let mut last = None;
    for step in 1..=360 {
        let th = f64::from(step).to_radians();
        let t0 = Instant::now();
        let frame = drag.update(DragTarget::Pose(Transform::from_rotation_z(th)));
        times.push(t0.elapsed());
        assert!(frame.stopped.is_none());
        let p = &frame.placements;
        let (_, b, _, t4) = four_bar_pose(th, 1.0);
        worst_crank = worst_crank.max(dangle(angle_z(&p.local(crank).unwrap()), th).abs());
        let e = dangle(angle_z(&p.local(rocker).unwrap()), t4).abs();
        worst_rocker = worst_rocker.max(e);
        assert!(
            e < 1e-9,
            "step {step}: rocker off by {e:e} rad (branch flip?)"
        );
        // The coupler pin is where the closed form says.
        let pin = p
            .local(coupler)
            .unwrap()
            .transform_point3(Vec3::new(COUPLER, 0.0, 0.0));
        assert!((pin - b).length() < 1e-9, "step {step}: pin {pin} vs {b}");
        last = Some(frame);
    }
    let p95_t = p95(times.clone());
    println!(
        "ASM-04 DW1: 360 drag frames, worst rocker error {worst_rocker:e} rad, crank {worst_crank:e} rad, frame p95 {p95_t:?}, max {:?}",
        times.iter().max().unwrap()
    );
    if strict() {
        assert!(p95_t < Duration::from_millis(2), "drag frame p95 {p95_t:?}");
    }
    // Mouse-up: one pending move with every moved occurrence and the unwrapped states.
    let cmd = drag.finish();
    let Command::SetPendingPositions {
        moves,
        joint_states,
    } = &cmd
    else {
        panic!("{cmd:?}")
    };
    assert_eq!(moves.len(), 3);
    let crank_state = joint_states
        .iter()
        .find(|(f, _)| *f == fb.joints[0])
        .unwrap();
    assert!((crank_state.1.values[0].1 - std::f64::consts::TAU).abs() < 1e-9);
    let before = fb.doc.history().stack().applied();
    fb.doc.apply(cmd).unwrap();
    assert_eq!(fb.doc.history().stack().applied(), before + 1);
    fb.doc.recompute_blocking(&js).unwrap();
    let last = last.unwrap();
    for o in fb.occ {
        let a = local(&fb.doc, o);
        let b = last.placements.local(o).unwrap();
        assert!(a.abs_diff_eq(b, 1e-9), "{o}: {a:?} vs {b:?}");
    }
    // The solved state keeps the unwrapped turn.
    let st = fb.doc.evaluated().joint_state(fb.joints[0]).unwrap();
    assert!(
        (st.values[0].1 - std::f64::consts::TAU).abs() < 1e-9,
        "{st:?}"
    );
}

// ---- Done-when 2: golden mechanisms (note §10) -------------------------------------------------

/// Mechanism 1: 4-bar crank-rocker over 36 crank angles, both branches.
#[test]
fn golden_1_four_bar_both_branches() {
    let js = jobs();
    let mut rows = Vec::new();
    let mut worst = 0.0f64;
    for s in [1.0, -1.0] {
        let mut fb = four_bar(0.0, s);
        for k in 0..36 {
            let th = f64::from(k * 10).to_radians();
            let prev = four_bar_locals(th - 10f64.to_radians(), s);
            fb.doc
                .apply(Command::SetOccurrenceTransforms {
                    moves: fb.occ.iter().copied().zip(prev).collect(),
                })
                .unwrap();
            let mut j = fb.items[0].clone();
            lock(&mut j, ValueSel::Rotation, dangle(th, 0.0));
            edit_item(&mut fb.doc, fb.joints[0], &AsmItem::Joint(j));
            fb.doc.recompute_blocking(&js).unwrap();
            assert!(
                fb.doc
                    .evaluated()
                    .asm_diagnostics()
                    .iter()
                    .all(|d| d.issue == AsmIssue::Redundant),
                "{:?}",
                fb.doc.evaluated().asm_diagnostics()
            );
            let (_, _, _, t4) = four_bar_pose(th, s);
            let got = angle_z(&local(&fb.doc, fb.occ[2]));
            let e = dangle(got, t4).abs();
            worst = worst.max(e);
            assert!(e < 1e-9, "branch {s} θ {k}0°: rocker {got} vs {t4}");
            assert!(worst_row(&fb.doc) < 1e-9);
            rows.push(vec![s, th, got]);
        }
    }
    println!("ASM-04 golden 1 (4-bar, 2 branches × 36): worst rocker error {worst:e} rad");
    golden("four_bar", &rows);
}

/// Mechanism 2: slider-crank, piston position over 36 crank angles.
#[test]
fn golden_2_slider_crank() {
    const R: f64 = 15.0;
    const L: f64 = 50.0;
    let closed = |th: f64| {
        let x = R * th.cos() + (L * L - R * R * th.sin() * th.sin()).sqrt();
        let rod = (-R * th.sin()).atan2(x - R * th.cos());
        (x, rod)
    };
    let locals = |th: f64| {
        let (x, rod) = closed(th);
        [
            planar(0.0, 0.0, th),
            planar(R * th.cos(), R * th.sin(), rod),
            at(x, 0.0, 0.0),
        ]
    };
    let js = jobs();
    let mut doc = Document::new("slider-crank");
    let root = doc.design().root();
    let l0 = locals(0.0);
    let (_, crank) = new_occ(&mut doc, root, l0[0]);
    let (_, rod) = new_occ(&mut doc, root, l0[1]);
    let (_, piston) = new_occ(&mut doc, root, l0[2]);
    let occ = [crank, rod, piston];
    let j1 = joint(
        JointKind::Revolute,
        vec![],
        at(0.0, 0.0, 0.0),
        vec![crank],
        at(0.0, 0.0, 0.0),
    );
    let f1 = add_item(&mut doc, root, &AsmItem::Joint(j1.clone()));
    add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Revolute,
            vec![crank],
            at(R, 0.0, 0.0),
            vec![rod],
            at(0.0, 0.0, 0.0),
        )),
    );
    add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Revolute,
            vec![rod],
            at(L, 0.0, 0.0),
            vec![piston],
            at(0.0, 0.0, 0.0),
        )),
    );
    let mut slider = joint(
        JointKind::Slider,
        vec![],
        at(0.0, 0.0, 0.0),
        vec![piston],
        at(0.0, 0.0, 0.0),
    );
    slider.motion_axis = JointAxis::X;
    let fs = add_item(&mut doc, root, &AsmItem::Joint(slider));
    let mut rows = Vec::new();
    let mut worst = 0.0f64;
    for k in 0..36 {
        let th = f64::from(k * 10).to_radians();
        doc.apply(Command::SetOccurrenceTransforms {
            moves: occ
                .iter()
                .copied()
                .zip(locals(th - 10f64.to_radians()))
                .collect(),
        })
        .unwrap();
        let mut j = j1.clone();
        lock(&mut j, ValueSel::Rotation, dangle(th, 0.0));
        edit_item(&mut doc, f1, &AsmItem::Joint(j));
        doc.recompute_blocking(&js).unwrap();
        let x = local(&doc, piston).translation;
        let (want, _) = closed(th);
        let e = (x.x - want).abs().max(x.y.abs()).max(x.z.abs());
        worst = worst.max(e);
        assert!(e < 1e-9, "θ {k}0°: piston {x} vs {want}");
        let slide = doc.evaluated().joint_state(fs).unwrap().values[0].1;
        assert!((slide - want).abs() < 1e-9);
        rows.push(vec![th, x.x]);
    }
    println!("ASM-04 golden 2 (slider-crank × 36): worst piston error {worst:e} mm");
    golden("slider_crank", &rows);
}

/// Mechanism 3: gear pair by a 2:1 motion link, driven through 5 turns.
#[test]
fn golden_3_gear_pair_by_motion_link() {
    let js = jobs();
    let mut doc = Document::new("gears");
    let root = doc.design().root();
    let (_, ga) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let (_, gb) = new_occ(&mut doc, root, at(30.0, 0.0, 0.0));
    let ja = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Revolute,
            vec![],
            at(0.0, 0.0, 0.0),
            vec![ga],
            at(0.0, 0.0, 0.0),
        )),
    );
    let jb = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Revolute,
            vec![],
            at(30.0, 0.0, 0.0),
            vec![gb],
            at(0.0, 0.0, 0.0),
        )),
    );
    add_item(
        &mut doc,
        root,
        &AsmItem::MotionLink(MotionLinkEval {
            a: (ja, ValueSel::Rotation),
            b: (jb, ValueSel::Rotation),
            k: -0.5,
            c: 0.0,
        }),
    );
    doc.recompute_blocking(&js).unwrap();
    assert!(
        doc.evaluated().asm_diagnostics().is_empty(),
        "{:?}",
        doc.evaluated().asm_diagnostics()
    );
    let eval = Arc::clone(doc.evaluated());
    let mut drag = AsmDrag::start(doc.design(), &eval, &[ga], Point3::new(10.0, 0.0, 0.0)).unwrap();
    assert_eq!(drag.dof(), 1);
    let mut worst = 0.0f64;
    let mut rows = Vec::new();
    for step in 1..=360 {
        let th = f64::from(step * 5).to_radians();
        let frame = drag.drive(ja, ValueSel::Rotation, th);
        let a = angle_z(&frame.placements.local(ga).unwrap());
        let b = angle_z(&frame.placements.local(gb).unwrap());
        let e = dangle(a, th).abs().max(dangle(b, -0.5 * th).abs());
        worst = worst.max(e);
        assert!(e < 1e-9, "step {step}: a {a} b {b}");
        if step % 36 == 0 {
            rows.push(vec![th, a, b]);
        }
    }
    let Command::SetPendingPositions { joint_states, .. } = drag.finish() else {
        panic!()
    };
    let v = |f| joint_states.iter().find(|(x, _)| *x == f).unwrap().1.values[0].1;
    let phase = (v(jb) - (-0.5 * v(ja))).abs();
    println!(
        "ASM-04 golden 3 (gear pair 2:1, 5 turns): worst angle error {worst:e} rad, final phase error {phase:e} rad (a {} rad, b {} rad)",
        v(ja),
        v(jb)
    );
    assert!((v(ja) - 10.0 * std::f64::consts::PI).abs() < 1e-9);
    assert!(phase < 1e-9);
    rows.push(vec![v(ja), v(jb)]);
    golden("gear_pair", &rows);
}

/// Mechanism 4: a pin-slot joint with limits, dragged past them: the values stay inside.
#[test]
fn golden_4_pin_slot_with_limits() {
    let js = jobs();
    let mut doc = Document::new("pin-slot");
    let root = doc.design().root();
    let (_, part) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let mut j = joint(
        JointKind::PinSlot,
        vec![],
        at(0.0, 0.0, 0.0),
        vec![part],
        at(0.0, 0.0, 0.0),
    );
    j.slide_axis = Some(JointAxis::X);
    j.limits = vec![
        (
            ValueSel::Rotation,
            amg_doc::joints::Limits {
                min: Some(-0.5),
                max: Some(0.5),
                rest: None,
            },
        ),
        (
            ValueSel::Slide,
            amg_doc::joints::Limits {
                min: Some(-10.0),
                max: Some(10.0),
                rest: None,
            },
        ),
    ];
    let f = add_item(&mut doc, root, &AsmItem::Joint(j.clone()));
    doc.recompute_blocking(&js).unwrap();
    let eval = Arc::clone(doc.evaluated());
    let grab = Point3::new(5.0, 0.0, 0.0);
    let mut drag = AsmDrag::start(doc.design(), &eval, &[part], grab).unwrap();
    assert_eq!(drag.dof(), 2);
    let mut rows = Vec::new();
    let mut stops = 0;
    let mut worst_excess = 0.0f64;
    for step in 1..=60 {
        let t = f64::from(step);
        // Out along x and round: both limits are hit.
        let target = Point3::new(5.0 + 0.5 * t, 0.3 * t, 0.0);
        let frame = drag.update(DragTarget::Point(target));
        let p = frame.placements.local(part).unwrap();
        let st = amg_doc::joints::joint_values(&j, &Transform::IDENTITY, &p, None);
        let rot = st.values[0].1;
        let slide = st.values[1].1;
        worst_excess = worst_excess.max(rot.abs() - 0.5).max(slide.abs() - 10.0);
        assert!(
            rot.abs() <= 0.5 + 1e-9 && slide.abs() <= 10.0 + 1e-9,
            "step {step}: {st:?}"
        );
        if let Some(Stop::Limit(ff, _)) = frame.stopped {
            assert_eq!(ff, f);
            stops += 1;
        }
        if step % 10 == 0 {
            rows.push(vec![t, rot, slide]);
        }
    }
    println!(
        "ASM-04 golden 4 (pin-slot with limits, 60 frames): {stops} limit stops, worst excess {worst_excess:e}"
    );
    assert!(stops > 0);
    golden("pin_slot", &rows);
}

/// Mechanism 5: spatial RSSR (revolute–ball–ball–revolute) over 36 crank angles.
#[test]
fn golden_5_spatial_rssr() {
    const R1: f64 = 10.0;
    const R2: f64 = 30.0;
    let p0 = Vec3::new(40.0, 0.0, 30.0);
    let lc = 3500f64.sqrt();
    // Output angle φ from |B(φ) − A(θ)| = lc: −10 sinθ cos φ + 30 sin φ − (800/60) cos θ = 0,
    // by scalar Newton from the previous angle.
    let reference = |th: f64, guess: f64| {
        let mut phi = guess;
        for _ in 0..60 {
            let g = -10.0 * th.sin() * phi.cos() + 30.0 * phi.sin() - 800.0 / 60.0 * th.cos();
            let dg = 10.0 * th.sin() * phi.sin() + 30.0 * phi.cos();
            phi -= g / dg;
        }
        phi
    };
    let crank_tip = |th: f64| Vec3::new(R1 * th.cos(), R1 * th.sin(), 0.0);
    let rocker_tip = |phi: f64| p0 + Vec3::new(0.0, R2 * phi.cos(), R2 * phi.sin());
    let coupler_pose = |a: Vec3, b: Vec3| {
        let x = (b - a).normalize();
        let y = Vec3::Z.cross(x).normalize();
        let z = x.cross(y);
        Transform::from_mat3_translation(Mat3::from_cols(x, y, z), a)
    };
    let locals = |th: f64, phi: f64| {
        [
            planar(0.0, 0.0, th),
            coupler_pose(crank_tip(th), rocker_tip(phi)),
            Transform::from_translation(p0) * Transform::from_rotation_x(phi),
        ]
    };
    let js = jobs();
    let mut doc = Document::new("rssr");
    let root = doc.design().root();
    let mut phi = reference(0.0, 0.46);
    let l0 = locals(0.0, phi);
    let (_, crank) = new_occ(&mut doc, root, l0[0]);
    let (_, coupler) = new_occ(&mut doc, root, l0[1]);
    let (_, rocker) = new_occ(&mut doc, root, l0[2]);
    let occ = [crank, coupler, rocker];
    let j1 = joint(
        JointKind::Revolute,
        vec![],
        at(0.0, 0.0, 0.0),
        vec![crank],
        at(0.0, 0.0, 0.0),
    );
    let f1 = add_item(&mut doc, root, &AsmItem::Joint(j1.clone()));
    add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Ball,
            vec![crank],
            at(R1, 0.0, 0.0),
            vec![coupler],
            at(0.0, 0.0, 0.0),
        )),
    );
    add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Ball,
            vec![rocker],
            at(0.0, R2, 0.0),
            vec![coupler],
            at(lc, 0.0, 0.0),
        )),
    );
    let mut j4 = joint(
        JointKind::Revolute,
        vec![],
        Transform::from_translation(p0),
        vec![rocker],
        at(0.0, 0.0, 0.0),
    );
    j4.motion_axis = JointAxis::X;
    add_item(&mut doc, root, &AsmItem::Joint(j4));
    let mut rows = Vec::new();
    let (mut worst_phi, mut worst_rows) = (0.0f64, 0.0f64);
    for k in 0..36 {
        let th = f64::from(k * 10).to_radians();
        let prev = th - 10f64.to_radians();
        let seeds = locals(prev, reference(prev, phi));
        doc.apply(Command::SetOccurrenceTransforms {
            moves: occ.iter().copied().zip(seeds).collect(),
        })
        .unwrap();
        let mut j = j1.clone();
        lock(&mut j, ValueSel::Rotation, dangle(th, 0.0));
        edit_item(&mut doc, f1, &AsmItem::Joint(j));
        doc.recompute_blocking(&js).unwrap();
        phi = reference(th, phi);
        let y = local(&doc, rocker).matrix3.y_axis;
        let got = y.z.atan2(y.y);
        let e = dangle(got, phi).abs();
        let r = worst_row(&doc);
        worst_phi = worst_phi.max(e);
        worst_rows = worst_rows.max(r);
        assert!(e < 1e-9, "θ {k}0°: φ {got} vs {phi}");
        assert!(r <= 1e-9, "θ {k}0°: closure {r:e}");
        rows.push(vec![th, got]);
    }
    println!(
        "ASM-04 golden 5 (RSSR × 36): worst output error {worst_phi:e} rad, worst closure {worst_rows:e} mm"
    );
    golden("rssr", &rows);
}

/// Mechanism 6: an inconsistent rigid loop is reported on the joint that closes it.
#[test]
fn golden_6_over_constrained_rigid_loop() {
    let js = jobs();
    let mut doc = Document::new("rigid-loop");
    let root = doc.design().root();
    let (_, p1) = new_occ(&mut doc, root, planar(0.0, 0.0, 0.0));
    let (_, p2) = new_occ(&mut doc, root, planar(20.0, 0.0, 0.3));
    let (_, p3) = new_occ(&mut doc, root, planar(10.0, 20.0, -0.2));
    let f1 = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Rigid,
            vec![p1],
            at(10.0, 0.0, 0.0),
            vec![p2],
            planar(-10.0, 0.0, 0.0),
        )),
    );
    let f2 = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Rigid,
            vec![p2],
            at(0.0, 10.0, 0.0),
            vec![p3],
            at(0.0, -10.0, 0.0),
        )),
    );
    // Closes the loop 1 mm off.
    let f3 = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Rigid,
            vec![p3],
            at(-20.0, -20.0, 0.0),
            vec![p1],
            at(1.0, 0.0, 0.0),
        )),
    );
    doc.recompute_blocking(&js).unwrap();
    let eval = doc.evaluated();
    let d = eval.asm_diagnostics();
    assert_eq!(d.len(), 1, "{d:?}");
    assert_eq!(d[0].feature, f3);
    let AsmIssue::Overconstrained { residual } = d[0].issue else {
        panic!("{d:?}")
    };
    assert!(matches!(eval.node(f3).unwrap().health, Health::Warning(_)));
    assert!(matches!(eval.node(f1).unwrap().health, Health::Ok));
    assert!(matches!(eval.node(f2).unwrap().health, Health::Ok));
    assert_eq!(eval.asm_stats().clusters, 1);
    // The earlier joints hold exactly; p1 stays at its seed.
    let p = eval.placements();
    assert_eq!(p.local(p1).unwrap(), planar(0.0, 0.0, 0.0));
    let w2 = p.local(p1).unwrap() * at(10.0, 0.0, 0.0);
    let got2 = p.local(p2).unwrap() * planar(-10.0, 0.0, 0.0);
    assert!(w2.abs_diff_eq(got2, 1e-12));
    let w3 = p.local(p2).unwrap() * at(0.0, 10.0, 0.0);
    let got3 = p.local(p3).unwrap() * at(0.0, -10.0, 0.0);
    assert!(w3.abs_diff_eq(got3, 1e-12));
    println!(
        "ASM-04 golden 6 (rigid loop): Overconstrained on the closing joint, gap {residual} mm"
    );
    let mut rows = vec![vec![residual]];
    for o in [p1, p2, p3] {
        rows.push(p.local(o).unwrap().to_cols_array().to_vec());
    }
    golden("rigid_loop", &rows);
}

// ---- Done-when 4 -----------------------------------------------------------------------------

#[test]
fn hundred_runs_give_bit_identical_placements() {
    let js = jobs();
    let (mut doc, occs, _) = assembly_50();
    // Perturb one part per mechanism so the solver iterates.
    let moves: Vec<(OccurrenceId, Transform)> = occs
        .iter()
        .step_by(4)
        .map(|o| (*o, local_seed(doc.design(), *o) * planar(0.7, -0.4, 0.05)))
        .collect();
    doc.apply(Command::SetPendingPositions {
        moves,
        joint_states: Vec::new(),
    })
    .unwrap();
    doc.recompute_blocking(&js).unwrap();
    let design = doc.design().clone();
    let items = items_in_order(&design, doc.evaluated());
    let seed = Placements::from_design(&design);
    let bits = |p: &Placements| -> Vec<u64> {
        occs.iter()
            .flat_map(|o| p.local(*o).unwrap().to_cols_array().map(f64::to_bits))
            .collect()
    };
    let first = solve_assembly(&design, &items, &seed, &SolveOptions::default());
    assert!(first.stats.iterations > 0);
    assert_eq!(bits(&first.placements), bits(doc.evaluated().placements()));
    for _ in 1..100 {
        let again = solve_assembly(&design, &items, &seed, &SolveOptions::default());
        assert_eq!(bits(&again.placements), bits(&first.placements));
        assert_eq!(again.states, first.states);
    }
    println!(
        "ASM-04 DW4: 100 runs bit-identical ({} systems, {} unknowns, {} iterations, {} clusters)",
        first.stats.systems, first.stats.unknowns, first.stats.iterations, first.stats.clusters
    );
}

fn local_seed(d: &Design, o: OccurrenceId) -> Transform {
    d.seed_transform(o).unwrap()
}

// ---- Done-when 6 -----------------------------------------------------------------------------

#[test]
fn an_over_constrained_loop_reports_the_later_joint_and_keeps_the_earlier_result() {
    let js = jobs();
    let mut fb = four_bar(0.5, 1.0);
    let [_, coupler, _] = fb.occ;
    // A fifth revolute pins the coupler's middle to the ground 3 mm off its circle of motion.
    let (a, b, t3, _) = four_bar_pose(0.5, 1.0);
    let mid = (a + b) * 0.5 + Vec3::new(3.0, 0.0, 0.0);
    let extra = joint(
        JointKind::Revolute,
        vec![],
        at(mid.x, mid.y, 0.0),
        vec![coupler],
        at(COUPLER / 2.0, 0.0, 0.0),
    );
    let f5 = add_item(&mut fb.doc, fb.ctx, &AsmItem::Joint(extra));
    fb.doc.recompute_blocking(&js).unwrap();
    let eval = fb.doc.evaluated();
    let over: Vec<_> = eval
        .asm_diagnostics()
        .iter()
        .filter(|d| matches!(d.issue, AsmIssue::Overconstrained { .. }))
        .collect();
    assert_eq!(over.len(), 1, "{:?}", eval.asm_diagnostics());
    assert_eq!(over[0].feature, f5);
    assert!(matches!(eval.node(f5).unwrap().health, Health::Warning(_)));
    for f in fb.joints {
        assert!(
            !matches!(eval.node(f).unwrap().health, Health::Warning(_)),
            "{f}"
        );
    }
    // The 4-bar is where it was (seeded at its solution).
    let c = eval.placements().local(coupler).unwrap();
    assert!((angle_z(&c) - t3).abs() < 1e-9);
    for (i, item) in fb.items.iter().enumerate() {
        let a = eval.world_transform(&item.a_path).unwrap() * item.a;
        let b = eval.world_transform(&item.b_path).unwrap() * item.b;
        let r = residuals(item, &a, &b, 100.0)
            .iter()
            .fold(0.0f64, |m, v| m.max(v.abs()));
        assert!(r < 1e-9, "joint {i}: {r:e}");
    }
    println!("ASM-04 DW6: {:?}", over[0].issue);
}

// ---- Done-when 7 -----------------------------------------------------------------------------

#[test]
fn editing_a_joint_with_a_pending_move_keeps_its_branch_and_revert_uses_the_captured_seed() {
    let js = jobs();
    let th = 0.8;
    let mut fb = four_bar(th, 1.0);
    fb.doc.recompute_blocking(&js).unwrap();
    let [crank, coupler, rocker] = fb.occ;
    // Pending move: coupler and rocker to the other branch (the crank stays).
    let other = four_bar_locals(th, -1.0);
    fb.doc
        .apply(Command::SetPendingPositions {
            moves: vec![(coupler, other[1]), (rocker, other[2])],
            joint_states: Vec::new(),
        })
        .unwrap();
    fb.doc.recompute_blocking(&js).unwrap();
    let branch = |doc: &Document| {
        let p = doc.evaluated().placements();
        let pin = p
            .local(coupler)
            .unwrap()
            .transform_point3(Vec3::new(COUPLER, 0.0, 0.0));
        let a = p
            .local(crank)
            .unwrap()
            .transform_point3(Vec3::new(CRANK, 0.0, 0.0));
        let o4 = Vec3::new(GROUND, 0.0, 0.0);
        (pin - a).cross(o4 - a).z.signum()
    };
    let b_pending = branch(&fb.doc);
    // Edit a joint offset: the ground pivot of the rocker moves 2 mm along x.
    let mut j4 = fb.items[3].clone();
    j4.a = at(GROUND + 2.0, 0.0, 0.0);
    edit_item(&mut fb.doc, fb.joints[3], &AsmItem::Joint(j4));
    fb.doc.recompute_blocking(&js).unwrap();
    assert!(
        fb.doc.design().has_pending_positions(),
        "the move stays pending"
    );
    assert_eq!(
        fb.doc.design().pending_positions().get(rocker),
        Some(other[2])
    );
    assert!(worst_row(&fb.doc) < 1e-9);
    assert_eq!(
        branch(&fb.doc),
        b_pending,
        "same branch as the pending seed"
    );
    let pending_rocker = angle_z(&local(&fb.doc, rocker));
    // The positions differ from the seeds now: out of date.
    let ood = amg_doc::joints::out_of_date(fb.doc.design(), fb.doc.evaluated());
    assert!(ood.contains(&rocker), "{ood:?}");
    // Revert: back to the captured (base) seeds, the other branch.
    fb.doc.apply(Command::RevertPositions).unwrap();
    fb.doc.recompute_blocking(&js).unwrap();
    assert!(!fb.doc.design().has_pending_positions());
    assert!(worst_row(&fb.doc) < 1e-9);
    assert_eq!(branch(&fb.doc), -b_pending);
    let reverted_rocker = angle_z(&local(&fb.doc, rocker));
    println!(
        "ASM-04 DW7: pending branch {b_pending}, rocker {pending_rocker} rad; after Revert branch {}, rocker {reverted_rocker} rad",
        -b_pending
    );
}

// ---- other behaviour ---------------------------------------------------------------------------

#[test]
fn a_satisfied_assembly_keeps_its_seeds_bit_for_bit_and_reuses_an_unchanged_key() {
    let js = jobs();
    let mut fb = four_bar(0.3, 1.0);
    fb.doc.recompute_blocking(&js).unwrap();
    for (o, want) in fb.occ.iter().zip(four_bar_locals(0.3, 1.0)) {
        assert_eq!(local(&fb.doc, *o), want);
    }
    assert_eq!(fb.doc.evaluated().asm_stats().iterations, 0);
    assert!(amg_doc::joints::out_of_date(fb.doc.design(), fb.doc.evaluated()).is_empty());
    let design = fb.doc.design().clone();
    let items = items_in_order(&design, fb.doc.evaluated());
    let cache = GeomCache::new(1 << 20);
    let first = assembly_stage(&design, &items, &cache);
    assert!(!first.reused);
    let second = assembly_stage(&design, &items, &cache);
    assert!(second.reused);
    assert_eq!(first.key, second.key);
    // A pending move changes the key.
    let mut moved = design.clone();
    moved
        .merge_pending_positions(&[(fb.occ[0], planar(0.0, 0.0, 0.5))], &[])
        .unwrap();
    let third = assembly_stage(&moved, &items, &cache);
    assert!(!third.reused);
    assert_ne!(third.key, first.key);
}

#[test]
fn place_occurrences_writes_base_joint_states_that_survive_save_and_load() {
    let js = jobs();
    let mut fb = four_bar(0.0, 1.0);
    fb.doc.recompute_blocking(&js).unwrap();
    let st = JointState {
        values: vec![(ValueSel::Rotation, 4.0 * std::f64::consts::PI)],
    };
    fb.doc
        .apply(Command::PlaceOccurrences {
            moves: vec![(fb.occ[0], planar(0.0, 0.0, 0.0))],
            joint_states: vec![(fb.joints[0], st.clone())],
        })
        .unwrap();
    assert_eq!(fb.doc.design().base_joint_state(fb.joints[0]), Some(&st));
    assert_eq!(fb.doc.design().joint_state(fb.joints[0]), Some(&st));
    fb.doc.recompute_blocking(&js).unwrap();
    // The solved value unwraps to the stored turn.
    let solved = fb.doc.evaluated().joint_state(fb.joints[0]).unwrap();
    assert!((solved.values[0].1 - 4.0 * std::f64::consts::PI).abs() < 1e-9);
    let json = serde_json::to_string(fb.doc.design()).unwrap();
    assert!(json.contains("joint_states"));
    let back: Design = serde_json::from_str(&json).unwrap();
    assert_eq!(serde_json::to_string(&back).unwrap(), json);
    assert_eq!(back.base_joint_state(fb.joints[0]), Some(&st));
    // Undo removes it again; designs without states don't write the field.
    fb.doc.undo();
    assert!(fb.doc.design().base_joint_state(fb.joints[0]).is_none());
    assert!(
        !serde_json::to_string(fb.doc.design())
            .unwrap()
            .contains("joint_states")
    );
    // Empty placements are refused.
    assert!(
        fb.doc
            .apply(Command::PlaceOccurrences {
                moves: Vec::new(),
                joint_states: Vec::new()
            })
            .is_err()
    );
    // Deleting the joint drops its state.
    fb.doc.redo();
    fb.doc
        .apply(Command::DeleteFeatures {
            ids: vec![fb.joints[0]],
        })
        .unwrap();
    assert!(fb.doc.design().base_joint_state(fb.joints[0]).is_none());
}

#[test]
fn an_invalid_path_is_reported_as_bad_path() {
    let js = jobs();
    let mut doc = Document::new("bad-path");
    let root = doc.design().root();
    let (cx, ox) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let (_, oy) = new_occ(&mut doc, root, at(10.0, 0.0, 0.0));
    let f = add_item(
        &mut doc,
        root,
        &AsmItem::Joint(joint(
            JointKind::Revolute,
            vec![ox],
            at(0.0, 0.0, 0.0),
            vec![oy],
            at(0.0, 0.0, 0.0),
        )),
    );
    doc.recompute_blocking(&js).unwrap();
    assert!(doc.evaluated().asm_diagnostics().is_empty());
    // Reparent oy under ox's component: the stored path no longer walks the tree.
    doc.apply(Command::MoveOccurrence {
        occ: oy,
        parent: cx,
        keep_world: true,
    })
    .unwrap();
    doc.recompute_blocking(&js).unwrap();
    let d = doc.evaluated().asm_diagnostics();
    assert_eq!(d.len(), 1);
    assert_eq!((d[0].feature, &d[0].issue), (f, &AsmIssue::BadPath));
    assert!(matches!(
        doc.evaluated().node(f).unwrap().health,
        Health::Warning(_)
    ));
}

#[test]
fn drag_refuses_grounded_parts_and_moves_free_parts_freely() {
    let js = jobs();
    let mut doc = Document::new("free");
    let root = doc.design().root();
    let (_, a) = new_occ(&mut doc, root, at(0.0, 0.0, 0.0));
    let (_, b) = new_occ(&mut doc, root, at(50.0, 0.0, 0.0));
    doc.apply(Command::SetOccurrenceGrounded {
        occ: a,
        grounded: true,
    })
    .unwrap();
    doc.recompute_blocking(&js).unwrap();
    let eval = Arc::clone(doc.evaluated());
    assert_eq!(
        AsmDrag::start(doc.design(), &eval, &[a], Point3::ZERO).unwrap_err(),
        AsmError::Grounded(a)
    );
    let mut drag = AsmDrag::start(doc.design(), &eval, &[b], Point3::new(50.0, 0.0, 0.0)).unwrap();
    assert_eq!(drag.dof(), 6);
    let f = drag.update(DragTarget::Point(Point3::new(60.0, 5.0, 0.0)));
    let p = f.placements.local(b).unwrap().transform_point3(Vec3::ZERO);
    assert!((p - Vec3::new(60.0, 5.0, 0.0)).length() < 1e-9, "{p}");
    // A free part only translates (minimum-norm): its rotation is unchanged.
    assert!(
        f.placements
            .local(b)
            .unwrap()
            .matrix3
            .abs_diff_eq(Mat3::IDENTITY, 1e-9)
    );
    // A revolute part cannot leave its axis: the grab point stays on its circle.
    let mut fb = four_bar(0.0, 1.0);
    fb.doc.recompute_blocking(&js).unwrap();
    let eval = Arc::clone(fb.doc.evaluated());
    let mut drag = AsmDrag::start(
        fb.doc.design(),
        &eval,
        &[fb.occ[0]],
        Point3::new(CRANK, 0.0, 0.0),
    )
    .unwrap();
    let f = drag.update(DragTarget::Point(Point3::new(0.0, 100.0, 0.0)));
    let tip = f
        .placements
        .local(fb.occ[0])
        .unwrap()
        .transform_point3(Vec3::new(CRANK, 0.0, 0.0));
    assert!((tip.length() - CRANK).abs() < 1e-9);
    assert!(tip.y > 0.0);
}
