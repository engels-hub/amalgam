//! MESH-33: the "Protect regions" controls of the Remesh and Reduce dialogs in the real app
//! (`AppHarness`, kittest): the toggle shows the auto-protect check box and the protected-face
//! and blocker-body fields, OK commits one undoable feature carrying the parameters.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

#[path = "../../amg-mesh/tests/protect_common/mod.rs"]
mod protect_common;

use std::sync::{Arc, Mutex};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, FeatureBox,
    FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_features::mesh::{MeshReduceFeature, MeshRemeshFeature, ProtectParams};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::mesh::MeshOp;
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use protect_common::{THICK, box_mesh, missing_faces, plate};
use serde::{Deserialize, Serialize};

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct ProtectTestMesh {
    key: usize,
}

impl amg_doc::Feature for ProtectTestMesh {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let m = Arc::clone(&MESHES.lock().unwrap()[self.key]);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(m),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(ProtectTestMesh, "uitest.mesh33_source", version = 1);

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Mesh".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(ProtectTestMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    h.document()
        .evaluated()
        .bodies()
        .filter(|(_, b)| matches!(b.geom, BodyGeom::Mesh(_)))
        .map(|(id, _)| id)
        .max()
        .expect("a mesh body")
}

fn mesh(ev: &Evaluated, body: BodyId) -> Arc<IndexedMesh> {
    match &ev.body(body).expect("body").geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        other => panic!("{other:?}"),
    }
}

fn body_item(body: BodyId) -> SelItem {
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
    sel.add(body_item(body));
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
    h.drive_until_idle();
}

fn last_feature(h: &AppHarness) -> FeatureBox {
    let doc = h.document();
    let id = doc.design().timeline().nodes().last().unwrap().id;
    doc.design().timeline().node(id).unwrap().1.feature.clone()
}

fn protect_of(f: &FeatureBox) -> ProtectParams {
    if let Some(r) = f.downcast_ref::<MeshReduceFeature>() {
        r.params.protect.clone()
    } else if let Some(r) = f.downcast_ref::<MeshRemeshFeature>() {
        r.params.protect.clone()
    } else {
        panic!("not a remesh / reduce feature")
    }
}

#[test]
fn protect_controls_commit_blockers_and_auto_protect() {
    for op in [MeshOp::Reduce, MeshOp::Remesh] {
        let mut h = AppHarness::new();
        let input = plate(12, 4, 3, false);
        let target = add_mesh(&mut h, input.clone());
        let blocker = add_mesh(
            &mut h,
            box_mesh(
                Point3::new(-31.0, -31.0, -1.0),
                Point3::new(-9.0, 1.0, THICK + 1.0),
            ),
        );
        let inside = amg_mesh::faces_inside(
            &input,
            &[mesh(h.document().evaluated(), blocker)],
            &amg_jobs::JobCtx::detached(),
        )
        .unwrap();
        select(&mut h, target);
        h.run_command(op.cmd());
        h.drive_until_idle();
        h.kittest().step();
        assert_eq!(h.app().active_tool(), Some(op.cmd()), "{op:?}");
        // Off by default: no protect fields.
        assert!(
            h.kittest().query_by_label("Blocker bodies").is_none(),
            "{op:?}"
        );
        click(&mut h, "Protect regions");
        assert!(
            h.kittest()
                .query_by_label("Auto-protect flat and cylindrical")
                .is_some(),
            "{op:?}"
        );
        assert!(h.kittest().query_by_label("Protected faces").is_some());
        // Auto-protect is on by default; turn it off and pick the box as a blocker.
        click(&mut h, "Auto-protect flat and cylindrical");
        click(&mut h, "Blocker bodies");
        h.app_mut()
            .active_document_mut()
            .selection
            .add(body_item(blocker));
        h.kittest().step();
        h.drive_until_idle();
        h.kittest().step();
        click(&mut h, "OK");
        assert_eq!(h.app().active_tool(), None, "{op:?} committed");

        let p = protect_of(&last_feature(&h));
        assert!(p.enabled && !p.auto_planar_cylindrical, "{op:?}: {p:?}");
        assert_eq!(p.blockers, vec![blocker], "{op:?}");
        let out = mesh(h.document().evaluated(), target);
        assert_ne!(out.face_count(), input.face_count(), "{op:?}");
        assert_eq!(missing_faces(&input, &inside, &out), 0, "{op:?}");

        // One undo entry.
        let doc = h.app().active_document().id;
        h.app_mut().request_undo(doc);
        h.drive_until_idle();
        assert_eq!(
            mesh(h.document().evaluated(), target).content_hash(),
            input.content_hash(),
            "{op:?}"
        );
    }
}
