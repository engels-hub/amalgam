//! UI-26 tests: drag-to-change on number fields.
//!
//! - Done-when 1: a drag on each kind of field (length, angle, count, ratio) changes the
//!   value in the documented step, `Shift` fine and `Ctrl` coarse, clamped to the limits; the
//!   dialog framework (schema ranges, integer fields) and the hand-built widgets drag too,
//!   and no other drag widget is used in `amg-ui`.
//! - Done-when 2: a drag on an expression asks before it writes a number.
//! - Done-when 3: one drag is one commit and one undo step.
//!
//! Widget tests run in a plain kittest `Harness`; the rest in the real app (`AppHarness`).
//! The sketch dimension editor is tested in `sketch_constraints.rs`.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::f64::consts::PI;

use amg_core::{Dimension, Unit};
use amg_doc::model::Design;
use amg_doc::{Command, UnitPrefs};
use amg_features::dialog::FieldValue;
use amg_ui::CommitBatch;
use amg_ui::command::CmdId;
use amg_ui::feature_dialog::GenericFeatureTool;
use amg_ui::params::{DIALOG_TITLE, PARAMETERS_CMD};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::Harness;
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable as _};
use amg_ui::widgets::{
    ExprInput, IntField, KEEP_EXPRESSION, NumberField, NumberText, REPLACE_EXPRESSION, ScrubLimits,
};
use egui::{Modifiers, vec2};

const L: Dimension = Dimension::LENGTH;
const A: Dimension = Dimension::ANGLE;
const N: Dimension = Dimension::NONE;

// ---- one expression field -------------------------------------------------------------------

struct Field {
    design: Design,
    src: String,
    dim: Dimension,
    limits: ScrubLimits,
    commits: Vec<String>,
    changes: u32,
    value: Option<f64>,
}

fn field_ui(ui: &mut egui::Ui, st: &mut Field) {
    let prefs = UnitPrefs::default();
    let r = ExprInput::new(&mut st.src, st.dim, st.design.params(), &prefs)
        .label("Value")
        .limits(st.limits)
        .show(ui);
    if r.committed {
        st.commits.push(st.src.clone());
    }
    st.changes += u32::from(r.changed);
    st.value = r.value.ok().map(|q| q.value);
}

fn field(src: &str, dim: Dimension, limits: ScrubLimits) -> Harness<'static, Field> {
    let mut design = Design::new("scrub");
    design
        .add_param("d1", "10 mm", Some(Unit::Millimetre), "")
        .unwrap();
    let state = Field {
        design,
        src: src.to_owned(),
        dim,
        limits,
        commits: Vec::new(),
        changes: 0,
        value: None,
    };
    let mut h = Harness::builder()
        .with_size(vec2(600.0, 300.0))
        .build_ui_state(field_ui, state);
    h.run();
    h
}

/// Presses on the middle of `label`, moves `dx` points (in two moves) with `mods` held and
/// leaves the button down.
fn press_and_move<S>(h: &mut Harness<'_, S>, label: &str, dx: f32, mods: Modifiers) -> egui::Pos2 {
    let from = h.get_by_label(label).rect().center();
    h.event(egui::Event::ModifiersChanged(mods));
    h.hover_at(from);
    h.drag_at(from);
    h.hover_at(from + vec2(dx * 0.5, 0.0));
    h.hover_at(from + vec2(dx, 0.0));
    h.run();
    from + vec2(dx, 0.0)
}

fn release<S>(h: &mut Harness<'_, S>, at: egui::Pos2) {
    h.drop_at(at);
    h.event(egui::Event::ModifiersChanged(Modifiers::NONE));
    h.run();
}

fn drag<S>(h: &mut Harness<'_, S>, label: &str, dx: f32, mods: Modifiers) {
    let at = press_and_move(h, label, dx, mods);
    release(h, at);
}

/// The text after one drag of `dx` points over a fresh field.
fn dragged(src: &str, dim: Dimension, limits: ScrubLimits, dx: f32, mods: Modifiers) -> String {
    let mut h = field(src, dim, limits);
    drag(&mut h, "Value", dx, mods);
    let st = h.state();
    let expected: &[String] = if st.src == src {
        &[]
    } else {
        std::slice::from_ref(&st.src)
    };
    assert_eq!(st.commits, expected, "one commit per drag that changed it");
    st.src.clone()
}

#[test]
fn dw1_length_drag_steps_by_magnitude_with_shift_ctrl_and_limits() {
    let any = ScrubLimits::default();
    let m = Modifiers::NONE;
    assert_eq!(dragged("10 mm", L, any, 40.0, m), "20 mm");
    assert_eq!(dragged("10 mm", L, any, -40.0, m), "0 mm");
    assert_eq!(dragged("10 mm", L, any, 40.0, Modifiers::SHIFT), "11 mm");
    assert_eq!(dragged("10 mm", L, any, 40.0, Modifiers::CTRL), "110 mm");
    assert_eq!(dragged("5 mm", L, any, 40.0, m), "6 mm");
    // A typed unit is kept, and the step is in that unit.
    assert_eq!(dragged("2 in", L, any, 40.0, m), "3 in");
    // A bare number gets the document unit.
    assert_eq!(dragged("-20", L, any, 8.0, m), "-18 mm");
    let positive = ScrubLimits::range(0.5, 12.0);
    assert_eq!(dragged("10 mm", L, positive, 400.0, m), "12 mm");
    assert_eq!(dragged("10 mm", L, positive, -400.0, m), "0.5 mm");
    // The limits are canonical (mm) also for another unit.
    assert_eq!(
        dragged("1 in", L, ScrubLimits::range(0.0, 50.8), 400.0, m),
        "2 in"
    );
}

#[test]
fn dw1_angle_drag_steps_in_degrees_and_clamps() {
    let half = ScrubLimits::range(0.0, PI);
    let m = Modifiers::NONE;
    assert_eq!(dragged("30 deg", A, half, 40.0, m), "40 deg");
    assert_eq!(dragged("30 deg", A, half, 40.0, Modifiers::SHIFT), "31 deg");
    assert_eq!(dragged("30 deg", A, half, 40.0, Modifiers::CTRL), "130 deg");
    assert_eq!(dragged("30 deg", A, half, 2000.0, m), "180 deg");
    assert_eq!(dragged("30 deg", A, half, -400.0, m), "0 deg");
    let mut h = field("30 deg", A, half);
    drag(&mut h, "Value", 40.0, m);
    let v = h.state().value.unwrap();
    assert!((v - 40f64.to_radians()).abs() < 1e-12, "{v}");
}

#[test]
fn dw1_count_drag_stays_a_whole_number_of_at_least_one() {
    let count = ScrubLimits::at_least(1.0).integer();
    let m = Modifiers::NONE;
    assert_eq!(dragged("3", N, count, 40.0, m), "13");
    // `Shift` cannot go below whole steps.
    assert_eq!(dragged("3", N, count, 40.0, Modifiers::SHIFT), "13");
    assert_eq!(dragged("3", N, count, 40.0, Modifiers::CTRL), "103");
    assert_eq!(dragged("3", N, count, -400.0, m), "1");
}

#[test]
fn dw1_ratio_drag_uses_hundredths_and_clamps_to_one() {
    let ratio = ScrubLimits::range(0.001, 1.0);
    let m = Modifiers::NONE;
    assert_eq!(dragged("0.5", N, ratio, 40.0, m), "0.6");
    assert_eq!(dragged("0.5", N, ratio, 40.0, Modifiers::SHIFT), "0.51");
    assert_eq!(dragged("0.5", N, ratio, 40.0, Modifiers::CTRL), "1");
    assert_eq!(dragged("0.5", N, ratio, -400.0, m), "0.001");
}

#[test]
fn dw3_the_value_previews_during_the_drag_and_commits_once_on_release() {
    let mut h = field("10 mm", L, ScrubLimits::default());
    let at = press_and_move(&mut h, "Value", 40.0, Modifiers::NONE);
    assert_eq!(h.state().src, "20 mm", "live while the button is down");
    assert!(h.state().commits.is_empty(), "not committed yet");
    release(&mut h, at);
    assert_eq!(h.state().commits, ["20 mm"]);
    h.run();
    assert_eq!(h.state().commits.len(), 1);
    // A drag back to the start leaves the typed text and commits nothing.
    let mut h = field("1/4 in", L, ScrubLimits::default());
    let from = press_and_move(&mut h, "Value", 40.0, Modifiers::NONE) - vec2(40.0, 0.0);
    h.hover_at(from);
    h.run();
    release(&mut h, from);
    assert_eq!(h.state().src, "1/4 in");
    assert!(h.state().commits.is_empty());
}

#[test]
fn escape_during_a_drag_restores_the_text() {
    let mut h = field("10 mm", L, ScrubLimits::default());
    let at = press_and_move(&mut h, "Value", 40.0, Modifiers::NONE);
    h.key_press(egui::Key::Escape);
    h.run();
    assert_eq!(h.state().src, "10 mm");
    h.hover_at(at + vec2(20.0, 0.0));
    h.run();
    release(&mut h, at);
    assert_eq!(h.state().src, "10 mm");
    assert!(h.state().commits.is_empty());
}

#[test]
fn a_click_edits_the_text_and_a_drag_then_selects() {
    let mut h = field("10 mm", L, ScrubLimits::default());
    h.get_by_label("Value").click();
    h.run();
    assert!(h.get_by_label("Value").is_focused(), "click focuses");
    assert_eq!(h.state().src, "10 mm");
    h.key_press_modifiers(Modifiers::COMMAND, egui::Key::A);
    h.run();
    h.get_by_label("Value").type_text("7 mm");
    h.run();
    assert_eq!(h.state().src, "7 mm");
    // While editing, a drag selects text and changes nothing.
    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    assert_eq!(h.state().src, "7 mm");
    // Text without a value cannot be dragged.
    let mut h = field("12 kg", L, ScrubLimits::default());
    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    assert_eq!(h.state().src, "12 kg");
    assert!(h.state().commits.is_empty());
}

// ---- expressions ----------------------------------------------------------------------------

#[test]
fn dw2_a_drag_over_an_expression_asks_before_replacing_it() {
    let mut h = field("d1 * 2", L, ScrubLimits::default());
    let at = press_and_move(&mut h, "Value", 40.0, Modifiers::NONE);
    assert_eq!(h.state().src, "d1 * 2", "untouched while dragging");
    assert!(h.query_by_label("→ 30 mm").is_some(), "the offer is shown");
    release(&mut h, at);
    assert_eq!(h.state().src, "d1 * 2");
    assert!(
        h.query_by_label("Replace the expression d1 * 2 with 30 mm?")
            .is_some()
    );
    h.get_by_label(KEEP_EXPRESSION).click();
    h.run();
    assert_eq!(h.state().src, "d1 * 2");
    assert!(h.state().commits.is_empty());
    assert_eq!(h.state().changes, 0);
    assert!(h.query_by_label(REPLACE_EXPRESSION).is_none(), "closed");

    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    h.get_by_label(REPLACE_EXPRESSION).click();
    h.run();
    assert_eq!(h.state().src, "30 mm");
    assert_eq!(h.state().commits, ["30 mm"]);
    // Now it is a number: the next drag changes it at once.
    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    assert_eq!(h.state().src, "40 mm");
    assert_eq!(h.state().commits.len(), 2);
}

#[test]
fn dw2_escape_or_a_click_elsewhere_keeps_the_expression() {
    let mut h = field("d1", L, ScrubLimits::default());
    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    h.key_press(egui::Key::Escape);
    h.run();
    assert!(h.query_by_label(REPLACE_EXPRESSION).is_none());
    drag(&mut h, "Value", 40.0, Modifiers::NONE);
    assert!(h.query_by_label(REPLACE_EXPRESSION).is_some());
    let far = egui::pos2(580.0, 280.0);
    h.hover_at(far);
    h.drag_at(far);
    h.drop_at(far);
    h.run();
    assert!(h.query_by_label(REPLACE_EXPRESSION).is_none());
    assert_eq!(h.state().src, "d1");
    assert!(h.state().commits.is_empty());
}

// ---- hand-built widgets ---------------------------------------------------------------------

#[derive(Default)]
struct Hand {
    count: i64,
    angle: f64,
    ratio: f64,
    text: String,
}

fn hand() -> Harness<'static, Hand> {
    let state = Hand {
        count: 3,
        angle: 30.0,
        ratio: 0.5,
        text: "220".to_owned(),
    };
    let mut h = Harness::builder()
        .with_size(vec2(600.0, 300.0))
        .build_ui_state(
            |ui, st: &mut Hand| {
                IntField::new("Count", &mut st.count).range(1, 50).show(ui);
                ui.horizontal(|ui| {
                    let l = ui.label("Angle").id;
                    NumberField::new(&mut st.angle)
                        .dimension(A)
                        .range(-90.0..=90.0)
                        .show(ui)
                        .labelled_by(l);
                });
                ui.horizontal(|ui| {
                    let l = ui.label("Ratio").id;
                    NumberField::new(&mut st.ratio)
                        .range(0.0..=1.0)
                        .show(ui)
                        .labelled_by(l);
                });
                ui.horizontal(|ui| {
                    let l = ui.label("Bed").id;
                    NumberText::new(&mut st.text)
                        .dimension(L)
                        .limits(ScrubLimits::range(1.0, 1000.0))
                        .show(ui)
                        .labelled_by(l);
                });
            },
            state,
        );
    h.run();
    h
}

/// Drags the value widget (not its text label) named `label`.
fn drag_value(h: &mut Harness<'_, Hand>, label: &str, dx: f32, mods: Modifiers) {
    let from = h
        .get_by_role_and_label(egui::accesskit::Role::SpinButton, label)
        .rect()
        .center();
    h.event(egui::Event::ModifiersChanged(mods));
    h.hover_at(from);
    h.drag_at(from);
    // egui's drag widget applies the movement of each frame once the drag is recognised.
    h.hover_at(from + vec2(dx.signum() * 8.0, 0.0));
    h.hover_at(from + vec2(dx.signum() * 8.0 + dx, 0.0));
    h.run();
    release(h, from + vec2(dx.signum() * 8.0 + dx, 0.0));
}

#[test]
fn dw1_the_drag_widgets_share_the_steps_modifiers_and_clamping() {
    // The first 8 points start the drag and count too: 48 points are 12 steps.
    let mut h = hand();
    drag_value(&mut h, "Count", 40.0, Modifiers::NONE);
    assert_eq!(h.state().count, 15);
    drag_value(&mut h, "Count", 4000.0, Modifiers::NONE);
    assert_eq!(h.state().count, 50);
    drag_value(&mut h, "Angle", 40.0, Modifiers::NONE);
    assert!((h.state().angle - 42.0).abs() < 1e-9, "{}", h.state().angle);
    drag_value(&mut h, "Angle", -40.0, Modifiers::SHIFT);
    assert!((h.state().angle - 40.8).abs() < 1e-9, "{}", h.state().angle);
    drag_value(&mut h, "Angle", 40.0, Modifiers::CTRL);
    assert!((h.state().angle - 90.0).abs() < 1e-9, "clamped");
    drag_value(&mut h, "Ratio", 40.0, Modifiers::NONE);
    assert!((h.state().ratio - 0.62).abs() < 1e-9, "{}", h.state().ratio);
    drag_value(&mut h, "Ratio", -4000.0, Modifiers::NONE);
    assert!(h.state().ratio.abs() < 1e-9);
}

#[test]
fn dw1_a_bare_number_text_field_drags_and_clamps() {
    let mut h = hand();
    drag(&mut h, "Bed", 40.0, Modifiers::NONE);
    assert_eq!(h.state().text, "320", "steps of 10 at 220");
    drag(&mut h, "Bed", 40.0, Modifiers::SHIFT);
    assert_eq!(h.state().text, "330");
    drag(&mut h, "Bed", -4000.0, Modifiers::NONE);
    assert_eq!(h.state().text, "1");
    h.state_mut().text = "wide".to_owned();
    h.run();
    drag(&mut h, "Bed", 40.0, Modifiers::NONE);
    assert_eq!(h.state().text, "wide");
    h.get_by_label("Bed").click();
    h.run();
    assert!(h.get_by_label("Bed").is_focused());
}

#[test]
fn dw1_every_drag_widget_in_amg_ui_is_the_shared_one() {
    fn visit(dir: &std::path::Path, found: &mut Vec<String>) {
        for entry in std::fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                visit(&path, found);
            } else if path.extension().is_some_and(|e| e == "rs")
                && !path.ends_with("scrub.rs")
                && std::fs::read_to_string(&path)
                    .unwrap()
                    .contains("egui::DragValue")
            {
                found.push(path.display().to_string());
            }
        }
    }
    let mut found = Vec::new();
    visit(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src"),
        &mut found,
    );
    assert!(found.is_empty(), "use widgets::NumberField: {found:?}");
}

// ---- in the app -----------------------------------------------------------------------------

const PATTERN: CmdId = CmdId("feature.solid.pattern");

fn applied(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn app_drag(h: &mut AppHarness, label: &str, dx: f32) -> egui::Pos2 {
    let from = h.kittest().get_by_label(label).rect().center();
    let k = h.kittest();
    k.hover_at(from);
    k.step();
    k.drag_at(from);
    k.step();
    for part in [0.5, 1.0] {
        k.hover_at(from + vec2(dx * part, 0.0));
        k.step();
    }
    from + vec2(dx, 0.0)
}

fn app_release(h: &mut AppHarness, at: egui::Pos2) {
    h.kittest().drop_at(at);
    h.drive_until_idle();
}

fn expr_text(h: &mut AppHarness, key: &'static str) -> String {
    match h
        .app_mut()
        .active_tool_as::<GenericFeatureTool>()
        .expect("the generic dialog")
        .values()
        .get(key)
    {
        Some(FieldValue::Expr { src, .. }) => src.clone(),
        other => panic!("{key}: {other:?}"),
    }
}

#[test]
fn a_feature_dialog_drags_within_the_schema_range_and_escape_stays_in_the_field() {
    let mut h = AppHarness::builder().size(vec2(1400.0, 900.0)).build();
    h.drive_until_idle();
    h.run_command(PATTERN);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(PATTERN));
    let before = applied(&h);
    let count: f64 = expr_text(&mut h, "d1_count").parse().unwrap();
    let at = app_drag(&mut h, "Quantity 1", 40.0);
    assert_eq!(
        expr_text(&mut h, "d1_count"),
        format!("{}", count + 10.0),
        "live preview value"
    );
    app_release(&mut h, at);
    // A count never drops below one.
    let at = app_drag(&mut h, "Quantity 1", -600.0);
    app_release(&mut h, at);
    assert_eq!(expr_text(&mut h, "d1_count"), "1");
    // Esc during a drag restores the field and leaves the dialog open.
    let at = app_drag(&mut h, "Quantity 1", 40.0);
    h.key(egui::Key::Escape);
    h.kittest().step();
    app_release(&mut h, at);
    assert_eq!(h.app().active_tool(), Some(PATTERN), "the tool stays");
    assert_eq!(expr_text(&mut h, "d1_count"), "1");
    assert_eq!(applied(&h), before, "a dialog drag is no undo entry");
}

fn param_source(h: &AppHarness, name: &str) -> String {
    let params = h.document().design().params();
    let id = params.by_name(name).expect("parameter");
    params.get(id).unwrap().expr.as_str().to_owned()
}

#[test]
fn dw3_a_drag_in_the_parameters_table_is_one_undo_step() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let add = |name: &str, expr: &str| Command::AddParam {
        name: name.into(),
        expr: expr.into(),
        unit: Some(Unit::Millimetre),
        comment: String::new(),
    };
    h.app_mut().submit(CommitBatch {
        label: "Setup".into(),
        commands: vec![add("w", "10 mm"), add("v", "w * 2")],
    });
    h.drive_until_idle();
    h.run_command(PARAMETERS_CMD);
    assert_eq!(h.app().dialog_titles(), [DIALOG_TITLE]);
    let before = applied(&h);

    let at = app_drag(&mut h, "Expression w", 40.0);
    h.kittest().step();
    assert_eq!(param_source(&h, "w"), "10 mm", "no commit while dragging");
    assert_eq!(applied(&h), before);
    app_release(&mut h, at);
    assert_eq!(param_source(&h, "w"), "20 mm");
    assert_eq!(applied(&h), before + 1, "one undo entry");
    h.app_mut().active_document_mut().document.undo();
    h.drive_until_idle();
    assert_eq!(param_source(&h, "w"), "10 mm");

    // An expression asks first; the confirmed number is one undo entry.
    let before = applied(&h);
    let at = app_drag(&mut h, "Expression v", 40.0);
    app_release(&mut h, at);
    assert_eq!(applied(&h), before);
    h.kittest().get_by_label(REPLACE_EXPRESSION).click();
    h.drive_until_idle();
    assert_eq!(param_source(&h, "v"), "30 mm");
    assert_eq!(applied(&h), before + 1, "one undo entry");
    assert!(h.kittest().query_by_label(REPLACE_EXPRESSION).is_none());
    let node = h.kittest().get_by_label("Expression v");
    assert_eq!(node.accesskit_node().value().as_deref(), Some("30 mm"));
}
