//! IMP-08: the generic dialogs (UI-05) of the implicit modeling features in the app: every
//! command has its pictogram; the preselection fills the body fields; the dialog previews
//! live and commits one undo step; a formula that does not parse shows an input error with its
//! characters under the expression field; the slow steps (Implicit from Body of a mesh,
//! Convert to Mesh) run as preview jobs with the busy spinner while the UI keeps drawing.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code; measurements are printed"
)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::dialog::{FieldKey, FieldValue};
use amg_features::implicit::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams};
use amg_mesh::IndexedMesh;
use amg_ui::feature_dialog::{GenericFeatureTool, command_id};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;
use serde::{Deserialize, Serialize};

/// Test-only mesh body source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct MeshSource(IndexedMesh);

impl Feature for MeshSource {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.0.clone())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(MeshSource, "test.imp08_ui_mesh", version = 1);

const KINDS: [&str; 5] = [
    "implicit.from_body",
    "implicit.combine",
    "implicit.shell",
    "implicit.offset",
    "implicit.to_mesh",
];

fn add(doc: &mut Document, f: impl Feature + 'static) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(f),
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn sphere(r: &str, at: [&str; 3]) -> ImplicitPrimitiveFeature {
    ImplicitPrimitiveFeature::placed(PrimitiveParams::sphere(r), PlacementParams::at(at))
}

/// A harness on `doc` (recomputed) with `bodies` selected.
fn harness(doc: Document, bodies: &[BodyId]) -> AppHarness {
    amg_features::implicit::link();
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 1000.0))
        .build();
    let id = h.app_mut().add_document("imp08".into(), doc);
    h.app_mut().activate(id);
    h.drive_until_idle();
    let items: Vec<SelItem> = bodies
        .iter()
        .map(|b| {
            SelItem::from_target(PickTarget::Body {
                body: *b,
                instance: 0,
                sub: None,
            })
            .unwrap()
        })
        .collect();
    h.app_mut().active_document_mut().selection.set(items);
    h.drive_until_idle();
    h
}

fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
    h.app_mut()
        .active_tool_as::<GenericFeatureTool>()
        .expect("the generic dialog is active")
}

fn start(h: &mut AppHarness, kind: &str) {
    h.run_command(command_id(kind));
    for _ in 0..5 {
        h.kittest().step();
    }
}

fn shown(h: &mut AppHarness, label: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(label)
        .next()
        .is_some()
}

/// Steps frames until the preview of the current values is ready (or failed) and the dialog's
/// OK is enabled; returns (time, slowest frame, busy feedback shown).
fn settle(h: &mut AppHarness) -> (Duration, Duration, bool) {
    use amg_ui::preview::PreviewState;
    let t0 = Instant::now();
    let mut slowest = Duration::ZERO;
    let mut busy = false;
    loop {
        let f0 = Instant::now();
        h.kittest().step();
        slowest = slowest.max(f0.elapsed());
        let state = h.app_mut().preview_driver().state().clone();
        let t = tool(h);
        busy |= t.busy_shown();
        let settled = matches!(state, PreviewState::Ready(_) | PreviewState::Failed(_));
        if settled && !t.busy_shown() && t.ok_state().is_enabled() {
            if let PreviewState::Failed(m) = &state {
                panic!("the preview failed: {m}");
            }
            return (t0.elapsed(), slowest, busy);
        }
        assert!(
            t0.elapsed() < Duration::from_secs(300),
            "the preview never settles"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn ok(h: &mut AppHarness) {
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
}

fn nodes(h: &AppHarness) -> usize {
    h.document().design().timeline().nodes().count()
}

#[test]
fn every_imp08_command_is_in_the_modify_panel_with_its_own_pictogram() {
    amg_features::implicit::link();
    let reg = amg_ui::UiRegistry::build();
    for kind in KINDS {
        let id = command_id(kind);
        let c = reg
            .commands()
            .find(|c| c.id == id)
            .unwrap_or_else(|| panic!("{kind}: no command"));
        assert_ne!(c.icon, amg_ui::module::IconId::NONE, "{kind}");
        assert!(reg.has_icon(c.icon), "{kind}: icon {} registered", c.icon.0);
        assert!(
            c.icon.0.contains(&kind.replace(['.', '_'], "-")),
            "{kind}: {}",
            c.icon.0
        );
    }
}

/// Implicit Combine with two preselected implicit spheres: target and tool are filled, the
/// preview computes, OK commits one undo step, the target becomes the smooth union and the
/// tool is consumed.
#[test]
fn combine_dialog_fills_from_the_preselection_previews_and_commits() {
    let mut doc = Document::new("imp08");
    let a = add(&mut doc, sphere("10 mm", ["0 mm", "0 mm", "0 mm"]));
    let b = add(&mut doc, sphere("10 mm", ["16 mm", "0 mm", "0 mm"]));
    let mut h = harness(doc, &[body(a), body(b)]);
    start(&mut h, "implicit.combine");
    for label in [
        "Target body",
        "Tool bodies",
        "Operation",
        "Blend radius",
        "Keep tools",
    ] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    let v = tool(&mut h).values().clone();
    assert_eq!(
        v.get("target"),
        Some(&FieldValue::Selection(vec![amg_doc::EntityRef::Body(
            body(a)
        )]))
    );
    assert_eq!(
        v.get("tools"),
        Some(&FieldValue::Selection(vec![amg_doc::EntityRef::Body(
            body(b)
        )]))
    );
    {
        let t = tool(&mut h);
        t.values_mut()
            .0
            .insert(FieldKey("blend"), FieldValue::expr("3 mm"));
    }
    let (t_preview, slowest, _) = settle(&mut h);
    let before = nodes(&h);
    ok(&mut h);
    assert_eq!(nodes(&h), before + 1, "one feature");
    let ev = h.document().evaluated();
    let BodyGeom::Implicit(g) = &ev.body(body(a)).unwrap().geom else {
        panic!("implicit")
    };
    // The smooth union bulges at the neck: smin(-2, -2, 3) = -2 - 0.75.
    let neck = g.eval(Point3::new(8.0, 0.0, 6.0));
    assert!(
        (neck - (-(64f64 + 36.0).sqrt() + 10.0 - 0.75)).abs() < 1e-9,
        "{neck}"
    );
    assert!(ev.body(body(b)).is_none(), "the tool was consumed");
    println!("IMP-08 UI combine: preview settled in {t_preview:?}, slowest frame {slowest:?}");
    // One undo step removes it.
    assert!(h.app_mut().active_document_mut().document.undo());
    h.drive_until_idle();
    assert_eq!(nodes(&h), before);
}

/// Implicit Shell graded by a formula: a formula that does not parse shows the input error
/// with its characters under the field and keeps OK disabled; fixing it commits.
#[test]
fn shell_dialog_shows_a_formula_error_with_its_characters() {
    let mut doc = Document::new("imp08");
    let s = add(&mut doc, sphere("20 mm", ["0 mm", "0 mm", "0 mm"]));
    let mut h = harness(doc, &[body(s)]);
    start(&mut h, "implicit.shell");
    for label in ["Body", "Thickness type", "Thickness", "Direction", "Output"] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    assert!(
        !shown(&mut h, "Expression"),
        "the formula is hidden while uniform"
    );
    {
        let v = tool(&mut h).values_mut();
        v.0.insert(FieldKey("mode"), FieldValue::Choice("graded"));
        v.0.insert(FieldKey("field"), FieldValue::Choice("formula"));
        v.0.insert(
            FieldKey("expression"),
            FieldValue::Text("1 + sin(q)".into()),
        );
        v.0.insert(FieldKey("field_from"), FieldValue::expr("-20 mm"));
        v.0.insert(FieldKey("field_to"), FieldValue::expr("20 mm"));
    }
    for _ in 0..5 {
        h.kittest().step();
    }
    assert!(shown(&mut h, "Expression"));
    assert!(
        shown(&mut h, "characters 9-9"),
        "the error names the characters"
    );
    assert!(!tool(&mut h).ok_state().is_enabled(), "OK is disabled");
    {
        let v = tool(&mut h).values_mut();
        v.0.insert(FieldKey("expression"), FieldValue::Text("z".into()));
    }
    let (t_preview, slowest, _) = settle(&mut h);
    assert!(!shown(&mut h, "characters 9-9"));
    ok(&mut h);
    let ev = h.document().evaluated();
    let shell = h.document().design().timeline().nodes().last().unwrap().id;
    assert_eq!(ev.node(shell).unwrap().health, Health::Ok);
    let BodyGeom::Implicit(g) = &ev.body(body(s)).unwrap().geom else {
        panic!("implicit")
    };
    // Thickness 1 mm at z = -20 .. 3 mm at z = 20: at the equator 2 mm.
    assert!((g.eval(Point3::new(19.0, 0.0, 0.0)) + 1.0).abs() < 1e-9);
    assert!(g.eval(Point3::ZERO) > 0.0, "hollow");
    println!("IMP-08 UI shell: preview settled in {t_preview:?}, slowest frame {slowest:?}");
}

/// Implicit to Mesh of a torus at a fine cell: the preview job takes longer than the
/// busy grace, so the dialog shows its spinner while the UI keeps drawing; OK gives a mesh
/// body.
#[test]
fn to_mesh_dialog_shows_the_busy_spinner_while_meshing() {
    let mut doc = Document::new("imp08");
    let t = add(
        &mut doc,
        ImplicitPrimitiveFeature::new(PrimitiveParams::torus("20 mm", "5 mm")),
    );
    let mut h = harness(doc, &[body(t)]);
    h.run_command(command_id("implicit.to_mesh"));
    let t_open = Instant::now();
    let mut open_slowest = Duration::ZERO;
    let mut states = Vec::new();
    for _ in 0..5 {
        let f0 = Instant::now();
        h.kittest().step();
        open_slowest = open_slowest.max(f0.elapsed());
        let st = match h.app_mut().preview_driver().state() {
            amg_ui::preview::PreviewState::Ready(ev) => format!(
                "Ready(mesh: {})",
                ev.body(body(t))
                    .is_some_and(|b| matches!(b.geom, BodyGeom::Mesh(_)))
            ),
            other => format!("{other:?}"),
        };
        states.push(st);
    }
    println!(
        "IMP-08 UI to_mesh: first 5 frames {:?}, slowest {open_slowest:?}, states {states:?}",
        t_open.elapsed()
    );
    for label in ["Body", "Cell size", "Sharp edges", "Reduce triangles"] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    assert_eq!(
        tool(&mut h).values().get("cell_size"),
        Some(&FieldValue::expr("0.2 mm")),
        "the suggested cell"
    );
    let (t_preview, slowest, busy) = settle(&mut h);
    println!(
        "IMP-08 UI to_mesh: torus 20/5 at 0.2 mm, preview {t_preview:?}, slowest frame \
         {slowest:?}, busy feedback shown {busy}"
    );
    assert!(
        t_preview < amg_ui::busy::BUSY_GRACE || busy,
        "a slow preview shows the dialog spinner"
    );
    // The commit recomputes in a job: the status bar shows the activity spinner after the
    // grace while frames keep drawing.
    h.kittest().get_by_label("OK").click();
    let t0 = Instant::now();
    let (mut commit_slowest, mut activity) = (Duration::ZERO, None);
    loop {
        let f0 = Instant::now();
        h.kittest().step();
        commit_slowest = commit_slowest.max(f0.elapsed());
        if let Some(a) = h.app().activity() {
            activity.get_or_insert_with(|| (t0.elapsed(), a.label.clone()));
        }
        if !h.app().input_busy()
            && h.app().jobs().jobs().is_empty()
            && t0.elapsed() > Duration::from_millis(50)
        {
            let idle = h.document().recompute_status();
            if matches!(idle, amg_doc::RecomputeStatus::Idle) {
                break;
            }
        }
        assert!(
            t0.elapsed() < Duration::from_secs(300),
            "the recompute never ends"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    h.drive_until_idle();
    let t_commit = t0.elapsed();
    println!(
        "IMP-08 UI to_mesh: commit + recompute {t_commit:?}, slowest frame {commit_slowest:?}, status-bar activity {activity:?}"
    );
    assert!(
        commit_slowest < Duration::from_millis(250),
        "{commit_slowest:?}"
    );
    if t_commit > amg_ui::busy::BUSY_GRACE * 2 {
        assert!(
            activity.is_some(),
            "a slow recompute shows the activity spinner"
        );
    }
    let BodyGeom::Mesh(m) = &h.document().evaluated().body(body(t)).unwrap().geom else {
        panic!("mesh")
    };
    println!("IMP-08 UI to_mesh: {} triangles", m.face_count());
    assert!(m.face_count() > 100);
}

/// Implicit from Body of a preselected mesh body, then Implicit Offset of the result with a
/// typed negative distance: both commit; the body stays implicit.
#[test]
fn from_body_and_offset_dialogs_commit() {
    let mut doc = Document::new("imp08");
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, 10.0, 4);
    let vertex = s.positions[0];
    let m = add(
        &mut doc,
        MeshSource(IndexedMesh::new(s.positions, s.triangles).unwrap()),
    );
    let mut h = harness(doc, &[body(m)]);
    start(&mut h, "implicit.from_body");
    for label in ["Body", "Automatic band", "Band", "Output"] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    let (t_preview, _, busy) = settle(&mut h);
    ok(&mut h);
    assert!(matches!(
        h.document().evaluated().body(body(m)).unwrap().geom,
        BodyGeom::Implicit(_)
    ));
    println!("IMP-08 UI from_body: 5 120-triangle sphere, preview {t_preview:?} (busy {busy})");

    h.app_mut().active_document_mut().selection.set(vec![
        SelItem::from_target(PickTarget::Body {
            body: body(m),
            instance: 0,
            sub: None,
        })
        .unwrap(),
    ]);
    h.drive_until_idle();
    start(&mut h, "implicit.offset");
    for label in ["Distance type", "Distance"] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    tool(&mut h)
        .values_mut()
        .0
        .insert(FieldKey("value"), FieldValue::expr("-1 mm"));
    settle(&mut h);
    ok(&mut h);
    let BodyGeom::Implicit(g) = &h.document().evaluated().body(body(m)).unwrap().geom else {
        panic!("implicit")
    };
    // On the input surface (a vertex) the offset field reads +1 mm.
    let d = g.eval(vertex);
    assert!((d - 1.0).abs() < 1e-6, "{d}");
}
