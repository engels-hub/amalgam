//! IMP-10: the Automated Modeling dialog (`implicit.connect`, UI-05 generic renderer) in the
//! app: the command and its pictogram in Design > Solid > Create; the preselection fills the
//! connect faces (picked faces) and the obstacles (picked bodies), and the connection previews
//! in the preview job (busy spinner after the grace, frames keep drawing); OK commits one undo
//! step with a new implicit body; a face body picked as an obstacle shows an input error under
//! the obstacles and keeps OK disabled.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code; measurements are printed"
)]

#[path = "../../amg-implicit/tests/common/connect_cases.rs"]
mod connect_cases;

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_doc::naming::{BodyNaming, default_kernel, topo_ref_at};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    EntityRef, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
    TopoKind,
};
use amg_features::dialog::FieldValue;
use amg_features::implicit::{CONNECT_KIND, ImplicitConnectFeature};
use amg_mesh::IndexedMesh;
use amg_ui::feature_dialog::{GenericFeatureTool, command_id};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable as _;
use serde::{Deserialize, Serialize};

/// Test-only mesh body source with face-group naming.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct MeshSource(IndexedMesh);

impl Feature for MeshSource {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let naming = BodyNaming::for_mesh(ctx.feature_id(), &self.0.groups, None);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.0.clone())),
                    naming: Some(naming),
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(MeshSource, "test.imp10_ui_mesh", version = 1);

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

/// Steps frames until jobs and scene updates are done for 20 frames in a row.
fn settle_jobs(h: &mut AppHarness) {
    let t0 = Instant::now();
    let mut idle = 0;
    while idle < 20 {
        h.kittest().step();
        let busy = !h.app().jobs().jobs().is_empty()
            || h.app().input_busy()
            || h.app().scene().pending() > 0;
        idle = if busy { 0 } else { idle + 1 };
        assert!(t0.elapsed() < Duration::from_secs(300), "jobs never finish");
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// A harness on `doc` (recomputed) with `pick(evaluated)` selected.
fn harness(doc: Document, pick: impl Fn(&amg_doc::Evaluated) -> Vec<SelItem>) -> AppHarness {
    amg_features::implicit::link();
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 1000.0))
        .build();
    let id = h.app_mut().add_document("imp10".into(), doc);
    h.app_mut().activate(id);
    settle_jobs(&mut h);
    let items = pick(h.document().evaluated());
    h.app_mut().active_document_mut().selection.set(items);
    settle_jobs(&mut h);
    h
}

fn body_item(b: BodyId) -> SelItem {
    SelItem::from_target(PickTarget::Body {
        body: b,
        instance: 0,
        sub: None,
    })
    .unwrap()
}

/// The connect faces of case `c` as selection items: the target is a triangle of the face
/// group (what a viewport click hits), the reference the group's document name (as
/// `sim_workspace.rs` builds its items; the viewport pick path turns mesh triangles into
/// provisional triangle references, see the S08 IMP-10 leftovers).
fn face_items(
    ev: &amg_doc::Evaluated,
    blocks: &[FeatureId],
    c: &connect_cases::ConnectCase,
) -> Vec<SelItem> {
    c.faces
        .iter()
        .map(|&(b, g)| {
            let id = body(blocks[b]);
            let BodyGeom::Mesh(m) = &ev.body(id).unwrap().geom else {
                panic!("mesh body")
            };
            let tri = m.groups.faces_of(g).next().expect("group triangles");
            SelItem {
                target: PickTarget::Body {
                    body: id,
                    instance: 0,
                    sub: Some((TopoKind::Face, tri.0)),
                },
                entity: EntityRef::Topo(
                    topo_ref_at(ev, default_kernel(), id, TopoKind::FaceGroup, g.0)
                        .expect("named face group"),
                ),
            }
        })
        .collect()
}

fn tool(h: &mut AppHarness) -> &mut GenericFeatureTool {
    h.app_mut()
        .active_tool_as::<GenericFeatureTool>()
        .expect("the generic dialog is active")
}

fn steps(h: &mut AppHarness, n: usize) {
    for _ in 0..n {
        h.kittest().step();
    }
}

fn shown(h: &mut AppHarness, label: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(label)
        .next()
        .is_some()
}

/// Steps frames until the preview of the current values is ready and OK is enabled; returns
/// (time, slowest frame, busy feedback shown).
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

fn nodes(h: &AppHarness) -> usize {
    h.document().design().timeline().nodes().count()
}

/// Case A of the reference cases as a document: the two blocks and the cylinder.
fn bridge_doc() -> (
    Document,
    Vec<FeatureId>,
    FeatureId,
    connect_cases::ConnectCase,
) {
    let c = connect_cases::bridge();
    let mut doc = Document::new("imp10");
    let blocks: Vec<FeatureId> = c
        .bodies
        .iter()
        .map(|m| add(&mut doc, MeshSource(m.clone())))
        .collect();
    let obstacle = add(&mut doc, MeshSource(c.obstacles[0].clone()));
    (doc, blocks, obstacle, c)
}

#[test]
fn the_connect_command_is_in_the_create_panel_with_its_own_pictogram() {
    amg_features::implicit::link();
    let reg = amg_ui::UiRegistry::build();
    let id = command_id(CONNECT_KIND);
    let c = reg
        .commands()
        .find(|c| c.id == id)
        .expect("the Automated Modeling command");
    assert_ne!(c.icon, amg_ui::module::IconId::NONE);
    assert!(reg.has_icon(c.icon), "icon {} registered", c.icon.0);
    assert!(c.icon.0.contains("implicit-connect"), "{}", c.icon.0);
}

#[test]
fn connect_dialog_previews_and_commits() {
    let (doc, blocks, obstacle, c) = bridge_doc();
    // Preselection: the two faces and the cylinder.
    let mut h = harness(doc, |ev| {
        let mut items = face_items(ev, &blocks, &c);
        items.push(body_item(body(obstacle)));
        items
    });
    h.app_mut().request_command(command_id(CONNECT_KIND));
    steps(&mut h, 5);
    for label in [
        "Connect faces",
        "Obstacle bodies",
        "Clearance",
        "Tube diameter",
        "Smoothness",
        "Cover faces",
    ] {
        assert!(shown(&mut h, label), "{label} is shown");
    }
    assert_eq!(
        tool(&mut h).values().get("obstacles"),
        Some(&FieldValue::Selection(vec![EntityRef::Body(body(
            obstacle
        ))])),
        "the preselection fills the obstacles"
    );
    match tool(&mut h).values().get("faces") {
        Some(FieldValue::Selection(f)) => {
            assert_eq!(f.len(), 2, "the preselection fills the faces")
        }
        other => panic!("{other:?}"),
    }
    let (t_preview, slowest, busy) = settle(&mut h);
    println!(
        "IMP-10 UI: connect preview (bridge: 2 faces, 1 obstacle) settled in {t_preview:?}, \
         slowest frame {slowest:?}, busy shown {busy}"
    );
    assert!(slowest < Duration::from_millis(250), "{slowest:?}");
    assert!(
        t_preview < amg_ui::busy::BUSY_GRACE || busy,
        "a slow preview shows the dialog spinner"
    );
    let before = nodes(&h);
    h.kittest().get_by_label("OK").click();
    let t1 = Instant::now();
    let mut commit_slowest = Duration::ZERO;
    loop {
        let f0 = Instant::now();
        h.kittest().step();
        commit_slowest = commit_slowest.max(f0.elapsed());
        if !h.app().input_busy()
            && t1.elapsed() > Duration::from_millis(50)
            && h.app().jobs().jobs().is_empty()
            // A finished recompute job is installed by the next frame, not when it ends.
            && matches!(
                h.document().recompute_status(),
                amg_doc::RecomputeStatus::Idle
            )
            && h.app().scene().pending() == 0
        {
            break;
        }
        assert!(
            t1.elapsed() < Duration::from_secs(300),
            "the recompute never ends"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    println!(
        "IMP-10 UI: commit + recompute + display {:?}, slowest frame {commit_slowest:?}",
        t1.elapsed()
    );
    assert!(
        commit_slowest < Duration::from_millis(250),
        "{commit_slowest:?}"
    );
    assert_eq!(nodes(&h), before + 1, "one feature");
    let last = h.document().design().timeline().nodes().last().unwrap().id;
    let ev = h.document().evaluated();
    assert_eq!(ev.node(last).unwrap().health, Health::Ok);
    assert!(matches!(
        ev.body(body(last)).unwrap().geom,
        BodyGeom::Implicit(_)
    ));
    let f = h
        .document()
        .design()
        .timeline()
        .node(last)
        .unwrap()
        .1
        .feature
        .get()
        .as_any()
        .downcast_ref::<ImplicitConnectFeature>()
        .cloned()
        .unwrap();
    assert_eq!(f.faces.len(), 2);
    assert_eq!(f.obstacles, vec![body(obstacle)]);
    assert!(f.cover_faces, "pads on by default");
    assert!(h.app_mut().active_document_mut().document.undo());
    settle_jobs(&mut h);
    assert_eq!(nodes(&h), before, "one undo step");
}

#[test]
fn a_face_body_as_obstacle_is_an_input_error() {
    let (doc, blocks, _obstacle, c) = bridge_doc();
    let mut h = harness(doc, |ev| face_items(ev, &blocks, &c));
    h.app_mut().request_command(command_id(CONNECT_KIND));
    steps(&mut h, 5);
    assert_eq!(
        tool(&mut h).active_field().map(|k| k.0),
        Some("obstacles"),
        "the faces are filled, the obstacles field is next"
    );
    // The active field follows the document selection: pick the first block as an obstacle.
    h.app_mut()
        .active_document_mut()
        .selection
        .set(vec![body_item(body(blocks[0]))]);
    steps(&mut h, 5);
    assert_eq!(
        tool(&mut h).values().get("obstacles"),
        Some(&FieldValue::Selection(vec![EntityRef::Body(body(
            blocks[0]
        ))]))
    );
    assert!(
        shown(&mut h, "can't also be an obstacle"),
        "the error shows under the obstacles"
    );
    let ok = format!("{:?}", tool(&mut h).ok_state());
    assert!(ok.contains("can't also be an obstacle"), "{ok}");
}
