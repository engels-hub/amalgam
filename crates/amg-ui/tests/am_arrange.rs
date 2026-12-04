//! AM-05: the Arrange command and dialog in the real app (`AppHarness`, kittest).
//!
//! - the command opens the dialog, which arranges at once as a job, previews the result on the
//!   plate and summarises it; OK applies it as one undo entry, Cancel drops the preview;
//! - changing an option arranges again; items that do not fit go to a new plate (or are
//!   reported when overflow is off);
//! - with part of the plate selected, only the selection moves and the rest is kept clear;
//! - a running arrangement shows its progress, OK reads "Computing…", and *Stop* stops it.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::print_stderr,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};

use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::orient::build_dir_of;
use amg_am::place::{Placement, effective_transform, footprint_hull, hulls_overlap};
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, FeatureBox, FeatureError,
    FeatureOutput, RecomputeCtx,
};
use amg_features::am::{PrintSetup, setups};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::am::arrange::{ARRANGE_AGAIN, ARRANGE_PROGRESS, SELECTED_ONLY, STOP_ARRANGE};
use amg_ui::am::{AM, ARRANGE, AmLayer, ArrangeDialog, ArrangePreview};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{NodeT, Queryable};
use serde::{Deserialize, Serialize};

const KCM: &str = "builtin:creality/ender-3-v3-ke-kcm";

// ---- fixtures ---------------------------------------------------------------------------------

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TestMesh {
    key: usize,
}

impl amg_doc::Feature for TestMesh {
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

amg_doc::register_feature!(TestMesh, "uitest.am05_source", version = 1);

/// An axis-aligned box `size` from the origin.
fn boxed(size: DVec3) -> IndexedMesh {
    let p = (0..8u32)
        .map(|i| {
            DVec3::new(
                if i & 1 == 0 { 0.0 } else { size.x },
                if i & 2 == 0 { 0.0 } else { size.y },
                if i & 4 == 0 { 0.0 } else { size.z },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    IndexedMesh::new(p, tris).unwrap()
}

/// A UV sphere of radius `r` with `n` × `n/2` quads.
fn sphere(n: u32, r: f64) -> IndexedMesh {
    let rows = n / 2;
    let mut pos = vec![DVec3::new(0.0, 0.0, -r)];
    for k in 1..rows {
        let th = std::f64::consts::PI * f64::from(k) / f64::from(rows);
        for j in 0..n {
            let ph = std::f64::consts::TAU * f64::from(j) / f64::from(n);
            pos.push(r * DVec3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), -th.cos()));
        }
    }
    pos.push(DVec3::new(0.0, 0.0, r));
    let top = pos.len() as u32 - 1;
    let ring = |k: u32, j: u32| 1 + (k - 1) * n + (j % n);
    let mut tris = Vec::new();
    for j in 0..n {
        tris.push([0, ring(1, j + 1), ring(1, j)]);
        tris.push([top, ring(rows - 1, j), ring(rows - 1, j + 1)]);
    }
    for k in 1..rows - 1 {
        for j in 0..n {
            let (a, b, c, d) = (
                ring(k, j),
                ring(k, j + 1),
                ring(k + 1, j),
                ring(k + 1, j + 1),
            );
            tris.push([a, b, d]);
            tris.push([a, d, c]);
        }
    }
    IndexedMesh::new(pos, tris).unwrap()
}

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    amg_features::am::link();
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
            feature: FeatureBox::new(TestMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    h.document()
        .evaluated()
        .bodies()
        .map(|(id, _)| id)
        .max()
        .expect("a mesh body")
}

/// A setup on the KCM with `bodies` on the plate at their placements.
fn with_setup(h: &mut AppHarness, bodies: &[(BodyId, Placement)]) {
    let m = MachineLibrary::builtin()
        .get(&MachineKey(KCM.to_owned()))
        .unwrap()
        .clone();
    let mut s = PrintSetup::new("Test", m);
    let plate = s.plates[0].id;
    for (b, p) in bodies {
        s.add_body(plate, *b, *p);
    }
    h.app_mut().submit(CommitBatch {
        label: "Setup".into(),
        commands: vec![s.add_command()],
    });
    h.app_mut().set_workspace(AM);
    h.drive_until_idle();
}

/// `n` boxes of `size`, all at the bed centre (overlapping), the first one tilted 30° about X
/// (an orientation Arrange must keep).
fn boxes(h: &mut AppHarness, n: usize, size: DVec3) -> Vec<BodyId> {
    let bodies: Vec<(BodyId, Placement)> = (0..n)
        .map(|k| {
            let b = add_mesh(h, boxed(size));
            let rot = if k == 0 {
                DQuat::from_rotation_x(30f64.to_radians())
            } else {
                DQuat::IDENTITY
            };
            (b, Placement::on_plate(rot, DVec2::new(110.0, 110.0)))
        })
        .collect();
    with_setup(h, &bodies);
    bodies.into_iter().map(|b| b.0).collect()
}

fn setup(h: &AppHarness) -> PrintSetup {
    setups(h.document().design())
        .pop()
        .expect("a setup")
        .1
        .expect("valid")
}

fn step(h: &mut AppHarness) {
    h.kittest().step();
    h.drive_until_idle();
    h.kittest().step();
}

/// Steps until the dialog's job has finished (bounded).
fn settle(h: &mut AppHarness) {
    for _ in 0..200 {
        step(h);
        if h.app()
            .dialog::<ArrangeDialog>()
            .is_none_or(|d| !d.running())
        {
            step(h);
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    panic!("the arrangement did not finish");
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    step(h);
}

fn shows(h: &mut AppHarness, text: &str) -> bool {
    h.kittest().query_all_by_label(text).next().is_some()
}

fn ok_disabled(h: &mut AppHarness) -> bool {
    h.kittest()
        .get_by_label("OK")
        .accesskit_node()
        .is_disabled()
}

fn dialog(h: &AppHarness) -> &ArrangeDialog {
    h.app()
        .dialog::<ArrangeDialog>()
        .expect("the Arrange dialog")
}

fn preview(h: &AppHarness) -> Option<ArrangePreview> {
    h.app()
        .doc_layer::<AmLayer>()
        .expect("plate layer")
        .arrange_preview()
        .cloned()
}

fn select(h: &mut AppHarness, bodies: &[BodyId]) {
    let ev = Arc::clone(h.document().evaluated());
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    for b in bodies {
        let it = SelItem::resolve(
            PickTarget::Body {
                body: *b,
                instance: 0,
                sub: None,
            },
            &ev,
        )
        .expect("a body reference");
        sel.add(it);
    }
}

/// Footprints of the items of plate `index` at their stored placements.
fn footprints(h: &AppHarness, s: &PrintSetup, index: usize) -> Vec<Vec<DVec2>> {
    let ev = Arc::clone(h.document().evaluated());
    s.plates[index]
        .items
        .iter()
        .map(|it| {
            let m = amg_ui::am::mesh_of(&ev, it.body).unwrap();
            footprint_hull(&m, &effective_transform(&m, &it.placement))
        })
        .collect()
}

fn assert_apart(hulls: &[Vec<DVec2>], spacing: f64) {
    for i in 0..hulls.len() {
        for j in i + 1..hulls.len() {
            assert!(
                !hulls_overlap(&hulls[i], &hulls[j], spacing - 1e-6),
                "items {i} and {j} closer than {spacing} mm"
            );
        }
    }
}

fn open(h: &mut AppHarness) {
    h.run_command(ARRANGE);
    h.kittest().step();
}

// ---- tests ------------------------------------------------------------------------------------

#[test]
fn arrange_previews_and_applies_as_one_undo_entry() {
    let mut h = AppHarness::new();
    boxes(&mut h, 3, DVec3::new(40.0, 30.0, 10.0));
    let before = setup(&h);

    // The dialog arranges at once, as a job.
    open(&mut h);
    assert!(
        dialog(&h).running() || dialog(&h).outcome().is_some(),
        "arranging starts when the dialog opens"
    );
    assert!(!h.app().jobs().jobs().is_empty() || dialog(&h).outcome().is_some());
    settle(&mut h);
    let o = dialog(&h)
        .outcome()
        .expect("finished")
        .as_ref()
        .expect("ok")
        .clone();
    assert_eq!(o.moves.len(), 3);
    assert!(o.moves.iter().all(|m| m.plate == 0));
    assert!(o.unplaced.is_empty());
    assert!(shows(&mut h, "3 items on Plate 1"));
    assert!(!ok_disabled(&mut h));

    // The preview shows the arrangement; the setup is untouched.
    let p = preview(&h).expect("preview");
    assert_eq!(p.placements.len(), 3);
    assert!(p.hidden.is_empty());
    assert_eq!(setup(&h), before);
    let status = h.app().doc_layer::<AmLayer>().unwrap().status().to_vec();
    assert_eq!(status.len(), 3);

    // OK applies it as one undo entry and drops the preview.
    let n = h.document().history().stack().applied();
    click(&mut h, "OK");
    assert_eq!(h.document().history().stack().applied(), n + 1);
    assert!(h.app().dialog::<ArrangeDialog>().is_none());
    assert!(preview(&h).is_none());
    let after = setup(&h);
    assert_eq!(after.plates.len(), 1);
    for m in &o.moves {
        let it = after.plates[0]
            .items
            .iter()
            .find(|i| i.id == m.item)
            .unwrap();
        assert_eq!(it.placement, m.placement);
        let was = before.plates[0]
            .items
            .iter()
            .find(|i| i.id == m.item)
            .unwrap();
        assert!(
            (build_dir_of(was.placement.rotation) - build_dir_of(it.placement.rotation)).length()
                < 1e-12,
            "the build orientation is kept"
        );
        assert_eq!(it.placement.z, was.placement.z);
    }
    assert_apart(&footprints(&h, &after, 0), 6.0);
    // Nothing is out of the volume any more.
    step(&mut h);
    let st = h.app().doc_layer::<AmLayer>().unwrap().status().to_vec();
    assert!(st.iter().all(|s| s.message.is_none()), "{st:?}");

    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(setup(&h), before);
}

#[test]
fn cancel_leaves_the_setup_and_drops_the_preview() {
    let mut h = AppHarness::new();
    boxes(&mut h, 2, DVec3::new(40.0, 30.0, 10.0));
    let before = setup(&h);
    open(&mut h);
    settle(&mut h);
    assert!(preview(&h).is_some());
    click(&mut h, "Cancel");
    assert!(h.app().dialog::<ArrangeDialog>().is_none());
    assert!(preview(&h).is_none());
    assert_eq!(setup(&h), before);
}

#[test]
fn options_rearrange_and_overflow_goes_to_a_new_plate() {
    let mut h = AppHarness::new();
    boxes(&mut h, 5, DVec3::new(100.0, 100.0, 10.0));
    let before = setup(&h);
    open(&mut h);
    settle(&mut h);
    let o = dialog(&h).outcome().unwrap().as_ref().unwrap().clone();
    assert_eq!(o.plates, 2);
    assert_eq!(o.new_plate_items(), 1);
    assert!(shows(&mut h, "4 on Plate 1, 1 on 1 new plate"));
    let p = preview(&h).unwrap();
    assert_eq!((p.placements.len(), p.hidden.len()), (4, 1));
    // The item going to the new plate is not drawn on this one.
    let shown = h.app().doc_layer::<AmLayer>().unwrap().status().len();
    assert_eq!(shown, 4);

    // Overflow off: arranged again, one item is reported and stays.
    h.app_mut()
        .dialog_mut::<ArrangeDialog>()
        .unwrap()
        .fields
        .overflow = false;
    settle(&mut h);
    let o2 = dialog(&h).outcome().unwrap().as_ref().unwrap().clone();
    assert_eq!(o2.plates, 1);
    assert_eq!(o2.unplaced.len(), 1);
    assert_eq!(o2.moves.len(), 4);
    assert!(shows(&mut h, "4 items on Plate 1"));

    // Overflow back on, OK: a new plate "Plate 2" holds the fifth item.
    h.app_mut()
        .dialog_mut::<ArrangeDialog>()
        .unwrap()
        .fields
        .overflow = true;
    settle(&mut h);
    let n = h.document().history().stack().applied();
    click(&mut h, "OK");
    assert_eq!(h.document().history().stack().applied(), n + 1);
    let after = setup(&h);
    assert_eq!(after.plates.len(), 2);
    assert_eq!(after.plates[1].name, "Plate 2");
    assert_eq!(after.plates[0].items.len(), 4);
    assert_eq!(after.plates[1].items.len(), 1);
    assert_eq!(after.active_plate, before.active_plate);
    assert_apart(&footprints(&h, &after, 0), 6.0);
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(setup(&h), before);
}

#[test]
fn only_the_selected_items_move_and_the_others_are_kept_clear() {
    let mut h = AppHarness::new();
    let bodies = boxes(&mut h, 3, DVec3::new(40.0, 30.0, 10.0));
    let before = setup(&h);
    select(&mut h, &bodies[1..]);
    open(&mut h);
    assert!(dialog(&h).fields.selected_only);
    assert!(shows(&mut h, SELECTED_ONLY));
    assert!(shows(
        &mut h,
        "2 selected items (the other 1 stay in place)"
    ));
    settle(&mut h);
    let o = dialog(&h).outcome().unwrap().as_ref().unwrap().clone();
    assert_eq!(o.moves.len(), 2);
    click(&mut h, "OK");
    let after = setup(&h);
    let fixed = &before.plates[0].items[0];
    assert_eq!(after.plates[0].items[0].placement, fixed.placement);
    assert_apart(&footprints(&h, &after, 0), 6.0);

    // Unticking the scope arranges all three.
    select(&mut h, &bodies[1..]);
    open(&mut h);
    click(&mut h, SELECTED_ONLY);
    assert!(!dialog(&h).fields.selected_only);
    settle(&mut h);
    assert_eq!(
        dialog(&h).outcome().unwrap().as_ref().unwrap().moves.len(),
        3
    );
}

#[test]
fn a_running_arrangement_shows_progress_and_stops() {
    let mut h = AppHarness::new();
    // 160 spheres of 40 000 triangles: the job runs long enough to stop it.
    let mut placed = Vec::new();
    for k in 0..160 {
        let r = 4.0 + f64::from(k % 7);
        let b = add_mesh(&mut h, sphere(200, r));
        placed.push((b, Placement::on_plate(DQuat::IDENTITY, DVec2::splat(110.0))));
    }
    with_setup(&mut h, &placed);
    // Open without driving the app until idle (that would wait for the job).
    h.app_mut().request_command(ARRANGE);
    let mut seen = false;
    for _ in 0..5 {
        h.kittest().step();
        if h.app()
            .dialog::<ArrangeDialog>()
            .is_some_and(ArrangeDialog::running)
        {
            seen = true;
            break;
        }
    }
    assert!(seen, "the dialog arranges at once, as a job");
    assert!(shows(&mut h, ARRANGE_PROGRESS));
    assert!(shows(&mut h, STOP_ARRANGE));
    assert!(
        h.kittest()
            .get_by_label(amg_ui::busy::COMPUTING_OK)
            .accesskit_node()
            .is_disabled()
    );
    h.kittest().get_by_label(STOP_ARRANGE).click();
    h.kittest().step();
    h.kittest().step();
    if dialog(&h).outcome().is_some() {
        // The machine finished first; nothing left to test about stopping.
        eprintln!("SKIP stop: the arrangement finished before Stop was clicked");
        return;
    }
    assert!(!dialog(&h).running());
    assert!(shows(&mut h, "Arrange stopped."));
    assert!(shows(&mut h, ARRANGE_AGAIN));
    assert!(ok_disabled(&mut h));
    // It does not restart by itself; "Arrange again" does.
    step(&mut h);
    assert!(!dialog(&h).running());
    click(&mut h, ARRANGE_AGAIN);
    assert!(dialog(&h).running() || dialog(&h).outcome().is_some());
    settle(&mut h);
    assert!(dialog(&h).outcome().unwrap().is_ok());
}
