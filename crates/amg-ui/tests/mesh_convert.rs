//! MESH-13: the Convert Mesh dialog of the MESH tab in the real app (`AppHarness`, kittest).
//!
//! - Convert Mesh is a pinned MESH toolbar command (Prepare group), found by S-key search and
//!   offered in the viewport and browser context menus of a mesh body;
//! - the dialog shows Faceted with Prismatic disabled, previews as a job, and OK commits one
//!   undoable "Convert Mesh" batch: the `mesh.convert` feature and the hidden source mesh.
//!
//! The conversion itself needs the `occt` feature; without it the committed feature reports
//! the missing kernel and the tests check that instead.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

#[path = "../../amg-mesh/tests/segment_common/mod.rs"]
mod segment_common;

use std::sync::{Arc, Mutex};

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, FeatureBox, FeatureError,
    FeatureOutput, Health, RecomputeCtx,
};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::browser::NodeKey;
use amg_ui::command::Placement;
use amg_ui::marking::{ContextTarget, context_menu_commands};
use amg_ui::mesh::convert::{PRISMATIC_NOTE, UNDO_LABEL};
use amg_ui::mesh::{MESH_TAB, MeshOp};
use amg_ui::pick::PickTarget;
use amg_ui::preview::PreviewState;
use amg_ui::search::{Recency, SearchIndex};
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use serde::{Deserialize, Serialize};

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

/// A mesh body from a process-wide table.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Src(usize);

impl amg_doc::Feature for Src {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let geom = BodyGeom::Mesh(Arc::clone(&MESHES.lock().unwrap()[self.0]));
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming: None },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Src, "uitest.mesh13_source", version = 1);

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Source".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Src(key)),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    let ev = h.document().evaluated();
    ev.bodies().map(|(id, _)| id).max().expect("a body")
}

fn item(body: BodyId) -> SelItem {
    SelItem::from_target(PickTarget::Body {
        body,
        instance: 0,
        sub: None,
    })
    .unwrap()
}

fn select(h: &mut AppHarness, body: BodyId) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    sel.add(item(body));
}

fn start(h: &mut AppHarness) {
    h.run_command(MeshOp::Convert.cmd());
    h.drive_until_idle();
    h.kittest().step();
    assert_eq!(h.app().active_tool(), Some(MeshOp::Convert.cmd()));
}

fn shown(h: &mut AppHarness, text: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

/// The box with a square through hole (MESH-12 fixture `square_frame`, 8 192 triangles).
fn frame() -> IndexedMesh {
    let part = segment_common::build(18, false);
    assert_eq!(part.name, "square_frame");
    part.mesh
}

#[test]
fn convert_is_pinned_in_the_prepare_group_and_found_by_search() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let reg = h.app().registry();
    let id = MeshOp::Convert.cmd();
    let def = reg.command(id).expect("mesh.convert registered");
    assert_eq!(def.label, "Convert Mesh…");
    let (group, pinned) = def
        .placements
        .iter()
        .find_map(|p| match p {
            Placement::Toolbar { group, pinned, .. } => Some((*group, *pinned)),
            _ => None,
        })
        .expect("toolbar placement");
    assert_eq!(group, amg_ui::mesh::ops::GROUP_PREPARE);
    assert!(pinned, "a top-level button of the MESH tab");
    assert_eq!(reg.group(group).map(|g| g.tab), Some(MESH_TAB));
    let index = SearchIndex::build(reg);
    let recency = Recency::new();
    assert_eq!(
        index.search("Convert Mesh", &recency).first().map(|x| x.id),
        Some(id)
    );
    for k in ["brep", "faceted", "solid"] {
        assert!(index.search(k, &recency).iter().any(|x| x.id == id), "{k}");
    }
}

#[test]
fn convert_is_in_the_context_menus_of_a_mesh_body() {
    let mut h = AppHarness::new();
    let b = add_mesh(&mut h, frame());
    let it = item(b);
    let key = NodeKey::owned(format!("body/{}:{}", b.origin.0, b.slot));
    let (viewport, browser, nothing) = h.app_mut().with_cx(|cx| {
        let env = cx.env();
        (
            context_menu_commands(cx.registry(), &env, &ContextTarget::Viewport(Some(&it))),
            context_menu_commands(cx.registry(), &env, &ContextTarget::Browser(&key)),
            context_menu_commands(cx.registry(), &env, &ContextTarget::Viewport(None)),
        )
    });
    assert!(viewport.contains(&MeshOp::Convert.cmd()), "{viewport:?}");
    assert!(browser.contains(&MeshOp::Convert.cmd()), "{browser:?}");
    assert!(!nothing.contains(&MeshOp::Convert.cmd()), "{nothing:?}");
}

#[test]
fn the_convert_dialog_previews_and_commits_one_undoable_conversion() {
    let mut h = AppHarness::new();
    let b = add_mesh(&mut h, frame());
    let nodes = h.document().design().timeline().nodes().count();

    // The toolbar button of the MESH tab starts the dialog on the preselected body.
    select(&mut h, b);
    h.app_mut().select_tab(MESH_TAB);
    h.drive_until_idle();
    h.kittest().get_by_label(&MeshOp::Convert.label()).click();
    h.kittest().step();
    h.drive_until_idle();
    h.kittest().step();
    assert_eq!(h.app().active_tool(), Some(MeshOp::Convert.cmd()));
    assert!(shown(&mut h, "Convert Mesh"), "dialog titled");
    assert!(shown(&mut h, "Faceted"));
    assert!(shown(&mut h, "Prismatic"));
    assert!(PRISMATIC_NOTE.contains("MESH-25"));
    assert!(shown(&mut h, "Planar tolerance"));
    assert!(shown(&mut h, "Hide source mesh"));
    assert!(shown(&mut h, "8192 triangles"));
    assert!(
        matches!(
            h.app_mut().preview_driver().state(),
            PreviewState::Ready(_) | PreviewState::Failed(_)
        ),
        "the preview ran"
    );
    if cfg!(feature = "occt") {
        h.kittest().step();
        assert!(
            shown(&mut h, "Result: 1 solid with 10 planar faces"),
            "the dialog reports the previewed solid"
        );
    }
    assert_eq!(h.document().design().timeline().nodes().count(), nodes);

    // OK: one undo entry with the feature and the hidden source.
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(h.document().undo_label(), Some(UNDO_LABEL));
    let doc = h.document();
    let ids: Vec<_> = doc.design().timeline().nodes().map(|n| n.id).collect();
    assert_eq!(ids.len(), nodes + 1);
    let conv = *ids.last().unwrap();
    assert!(!doc.design().body_props(b).visible, "source hidden");
    let health = doc.evaluated().node(conv).unwrap().health.clone();
    let out = BodyId {
        origin: conv,
        slot: 0,
    };
    if cfg!(feature = "occt") {
        assert_eq!(health, Health::Ok);
        match &doc.evaluated().body(out).unwrap().geom {
            BodyGeom::Solid(s) => {
                let s = s.brep().unwrap();
                assert_eq!(s.count(amg_brep::SubKind::Face), 10);
                assert_eq!(s.solids().len(), 1);
            }
            other => panic!("{other:?}"),
        }
    } else {
        assert!(
            matches!(&health, Health::Error(d) if d.message.contains("not available")),
            "{health:?}"
        );
    }
    assert!(
        matches!(doc.evaluated().body(b).unwrap().geom, BodyGeom::Mesh(_)),
        "the mesh body stays"
    );

    // Undo removes the conversion and shows the mesh again.
    let doc_id = h.app().active_document().id;
    h.app_mut().request_undo(doc_id);
    h.drive_until_idle();
    let doc = h.document();
    assert_eq!(doc.design().timeline().nodes().count(), nodes);
    assert!(doc.design().body_props(b).visible);
    assert!(doc.evaluated().body(out).is_none());
}

#[test]
fn keeping_the_source_visible_and_esc() {
    let mut h = AppHarness::new();
    let b = add_mesh(&mut h, frame());
    let nodes = h.document().design().timeline().nodes().count();
    // Esc leaves the design unchanged.
    select(&mut h, b);
    start(&mut h);
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(h.document().design().timeline().nodes().count(), nodes);
    // Hide source mesh off: the mesh stays visible.
    select(&mut h, b);
    start(&mut h);
    h.kittest().get_by_label("Hide source mesh").click();
    h.kittest().step();
    h.drive_until_idle();
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.document().design().timeline().nodes().count(), nodes + 1);
    assert!(h.document().design().body_props(b).visible);
}

/// MESH-25: Prismatic is enabled and the default. With the kernel the preview reports the
/// fitted surface classes and OK commits a solid with curved faces; without it the prismatic
/// preview fails and the untouched dialog falls back to Faceted, saying why.
#[test]
fn prismatic_is_the_default_and_a_failed_fit_falls_back_to_faceted() {
    use amg_ui::mesh::convert::PRISMATIC_FALLBACK;
    let mut h = AppHarness::new();
    let part = segment_common::build(0, false);
    assert_eq!(part.name, "stepped_shaft");
    let b = add_mesh(&mut h, part.mesh);
    select(&mut h, b);
    start(&mut h);
    for _ in 0..3 {
        h.drive_until_idle();
        h.kittest().step();
    }
    assert!(shown(&mut h, "Prismatic"));
    let nodes = h.document().design().timeline().nodes().count();
    if cfg!(feature = "occt") {
        assert!(!shown(&mut h, PRISMATIC_FALLBACK), "the fit succeeded");
        assert!(
            shown(&mut h, "Result: 1 solid with") && shown(&mut h, "cylindrical"),
            "the dialog reports the fitted surfaces"
        );
    } else {
        assert!(
            shown(&mut h, PRISMATIC_FALLBACK),
            "a failed prismatic preview switches to Faceted"
        );
    }
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    h.drive_until_idle();
    let doc = h.document();
    let ids: Vec<_> = doc.design().timeline().nodes().map(|n| n.id).collect();
    assert_eq!(ids.len(), nodes + 1);
    let out = BodyId {
        origin: *ids.last().unwrap(),
        slot: 0,
    };
    if cfg!(feature = "occt") {
        match &doc.evaluated().body(out).unwrap().geom {
            BodyGeom::Solid(s) => {
                let s = s.brep().unwrap();
                assert_eq!(s.solids().len(), 1);
                assert!(
                    s.faces()
                        .any(|f| matches!(s.surface(f), amg_brep::geom::Surface::Cylinder { .. }))
                );
            }
            other => panic!("{other:?}"),
        }
    }
}
