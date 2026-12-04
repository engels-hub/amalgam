//! AM-04: the Auto-Orient dialog in the real app (`AppHarness`, kittest).
//!
//! - the command opens the dialog on the item; OK is disabled until there are results;
//! - *Find orientations* runs the search as a job (the dialog keeps drawing), ranks 5 results
//!   with the score breakdown and metrics, and previews the first on the plate;
//! - choosing another result moves the preview; OK applies it (one undo entry) with the
//!   position and elevation kept; Cancel leaves the setup and drops the preview;
//! - *Mark selected faces* stores the selected face group as cosmetic on the item (record v2);
//! - a running search shows its progress and stops with *Stop*.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};

use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::orient::build_dir_of;
use amg_am::place::{Placement, ZMode};
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, FeatureBox, FeatureError,
    FeatureOutput, RecomputeCtx, TopoKind,
};
use amg_features::am::{PRINT_SETUP_VERSION, PrintSetup, setups};
use amg_mesh::{FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh};
use amg_ui::CommitBatch;
use amg_ui::am::orient::{
    CLEAR_COSMETIC, FIND_ORIENTATIONS, MARK_COSMETIC, SEARCH_PROGRESS, STOP_SEARCH,
};
use amg_ui::am::{AM, AUTO_ORIENT, AmLayer, AutoOrientDialog};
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

amg_doc::register_feature!(TestMesh, "uitest.am04_source", version = 1);

/// A 30 × 20 × 10 box from the origin; its top (+z) face is face group `top`.
fn slab() -> (IndexedMesh, amg_mesh::FaceGroupId) {
    let s = DVec3::new(30.0, 20.0, 10.0);
    let p = (0..8u32)
        .map(|i| {
            DVec3::new(
                if i & 1 == 0 { 0.0 } else { s.x },
                if i & 2 == 0 { 0.0 } else { s.y },
                if i & 4 == 0 { 0.0 } else { s.z },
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
    let mut m = IndexedMesh::new(p, tris).unwrap();
    let top = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    m.groups.set(FaceId(2), top);
    m.groups.set(FaceId(3), top);
    (m, top)
}

/// A UV sphere of radius 20 with `n` × `n/2` quads (≈ n² triangles).
fn sphere(n: u32) -> IndexedMesh {
    let rows = n / 2;
    let mut pos = vec![DVec3::new(0.0, 0.0, -20.0)];
    for r in 1..rows {
        let th = std::f64::consts::PI * f64::from(r) / f64::from(rows);
        for k in 0..n {
            let ph = std::f64::consts::TAU * f64::from(k) / f64::from(n);
            pos.push(20.0 * DVec3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), -th.cos()));
        }
    }
    pos.push(DVec3::new(0.0, 0.0, 20.0));
    let top = pos.len() as u32 - 1;
    let ring = |r: u32, k: u32| 1 + (r - 1) * n + (k % n);
    let mut tris = Vec::new();
    for k in 0..n {
        tris.push([0, ring(1, k + 1), ring(1, k)]);
        tris.push([top, ring(rows - 1, k), ring(rows - 1, k + 1)]);
    }
    for r in 1..rows - 1 {
        for k in 0..n {
            let (a, b, c, d) = (
                ring(r, k),
                ring(r, k + 1),
                ring(r + 1, k),
                ring(r + 1, k + 1),
            );
            tris.push([a, b, d]);
            tris.push([a, d, c]);
        }
    }
    let m = IndexedMesh::new(pos, tris).unwrap();
    assert!(m.signed_volume() > 0.0);
    m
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

/// The tilted start orientation: the slab stands on an edge and needs support.
fn tilted() -> DQuat {
    DQuat::from_rotation_x(35f64.to_radians()) * DQuat::from_rotation_y(20f64.to_radians())
}

/// A setup on the KCM with `body` on the plate at (110, 100), tilted.
fn with_setup(h: &mut AppHarness, body: BodyId) {
    let m = MachineLibrary::builtin()
        .get(&MachineKey(KCM.to_owned()))
        .unwrap()
        .clone();
    let mut s = PrintSetup::new("Test", m);
    let plate = s.plates[0].id;
    s.add_body(
        plate,
        body,
        Placement::on_plate(tilted(), DVec2::new(110.0, 100.0)),
    );
    h.app_mut().submit(CommitBatch {
        label: "Setup".into(),
        commands: vec![s.add_command()],
    });
    h.app_mut().set_workspace(AM);
    h.drive_until_idle();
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

fn dialog(h: &AppHarness) -> &AutoOrientDialog {
    h.app()
        .dialog::<AutoOrientDialog>()
        .expect("the Auto-Orient dialog")
}

fn preview(h: &AppHarness) -> Option<(amg_features::am::ItemId, Placement)> {
    h.app()
        .doc_layer::<AmLayer>()
        .expect("plate layer")
        .preview()
}

fn open(h: &mut AppHarness) {
    h.run_command(AUTO_ORIENT);
    step(h);
}

/// The axis of the slab's local frame closest to the build direction of `rotation`.
fn axis_alignment(rotation: DQuat) -> f64 {
    let d = build_dir_of(rotation);
    d.x.abs().max(d.y.abs()).max(d.z.abs())
}

// ---- tests ------------------------------------------------------------------------------------

#[test]
fn find_preview_choose_and_apply_as_one_undo_entry() {
    let mut h = AppHarness::new();
    let (m, _) = slab();
    let body = add_mesh(&mut h, m);
    with_setup(&mut h, body);
    let before = setup(&h);
    let item = before.plates[0].items[0].clone();

    open(&mut h);
    assert!(shows(&mut h, FIND_ORIENTATIONS));
    assert!(ok_disabled(&mut h), "OK needs results");
    assert!(dialog(&h).outcome().is_none());

    // The click starts a job and returns at once; the dialog polls it.
    h.kittest().get_by_label(FIND_ORIENTATIONS).click();
    h.kittest().step();
    assert!(dialog(&h).running() || dialog(&h).outcome().is_some());
    step(&mut h);
    step(&mut h);
    let d = dialog(&h);
    assert!(!d.running());
    let o = d.outcome().expect("finished").as_ref().expect("ok").clone();
    assert_eq!(o.results.len(), 5);
    assert!(o.results.windows(2).all(|w| w[0].score <= w[1].score));
    assert!(
        o.results[0].score < 0.5 * o.current.score,
        "best {} vs current {}",
        o.results[0].score,
        o.current.score
    );
    assert!(axis_alignment(o.results[0].rotation) > 0.9999, "lies flat");
    assert_eq!(d.chosen(), Some(0));
    for t in [
        "#1",
        "#5",
        "Current",
        "Score breakdown",
        "Support volume",
        "Stability",
    ] {
        assert!(shows(&mut h, t), "{t} shown");
    }
    assert!(!ok_disabled(&mut h));

    // The first result is previewed, with the position and elevation kept.
    let p0 = dialog(&h).placement_of(&o.results[0]);
    assert_eq!(preview(&h), Some((item.id, p0)));
    assert_eq!(p0.xy, item.placement.xy);
    assert_eq!(p0.z, ZMode::OnPlate { elevation: 0.0 });

    // Choosing #2 moves the preview; the setup is not touched.
    click(&mut h, "#2");
    assert_eq!(dialog(&h).chosen(), Some(1));
    let p1 = dialog(&h).placement_of(&o.results[1]);
    assert_eq!(preview(&h), Some((item.id, p1)));
    assert_eq!(setup(&h), before);

    // OK applies #2 as one undo entry and drops the preview.
    let n = h.document().history().stack().applied();
    click(&mut h, "OK");
    assert_eq!(h.document().history().stack().applied(), n + 1);
    assert!(h.app().dialog::<AutoOrientDialog>().is_none());
    assert_eq!(preview(&h), None);
    let after = setup(&h);
    assert_eq!(after.plates[0].items[0].placement, p1);
    assert!(
        (build_dir_of(p1.rotation) - o.results[1].build_dir).length() < 1e-9,
        "the applied rotation builds along the result's direction"
    );
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(setup(&h), before);
}

#[test]
fn cancel_leaves_the_setup_and_drops_the_preview() {
    let mut h = AppHarness::new();
    let (m, _) = slab();
    let body = add_mesh(&mut h, m);
    with_setup(&mut h, body);
    let before = setup(&h);
    open(&mut h);
    click(&mut h, FIND_ORIENTATIONS);
    step(&mut h);
    assert!(preview(&h).is_some());
    click(&mut h, "Cancel");
    assert!(h.app().dialog::<AutoOrientDialog>().is_none());
    assert_eq!(preview(&h), None);
    assert_eq!(setup(&h), before);
}

#[test]
fn marked_cosmetic_faces_are_stored_on_the_item() {
    let mut h = AppHarness::new();
    let (m, top) = slab();
    let body = add_mesh(&mut h, m);
    with_setup(&mut h, body);
    open(&mut h);
    assert!(shows(&mut h, "None"));

    // Select a face of the top group and mark it.
    let ev = Arc::clone(h.document().evaluated());
    let face = SelItem::resolve(
        PickTarget::Body {
            body,
            instance: 0,
            sub: Some((TopoKind::Face, 3)),
        },
        &ev,
    )
    .expect("a face reference");
    {
        let sel = &mut h.app_mut().active_document_mut().selection;
        sel.clear();
        sel.add(face);
    }
    click(&mut h, MARK_COSMETIC);
    assert_eq!(dialog(&h).cosmetic().len(), 1);
    assert_eq!(dialog(&h).cosmetic()[0].group, top);
    assert!(shows(&mut h, "1 group (2 faces)"));
    assert_eq!(dialog(&h).opts().cosmetic_faces, vec![FaceId(2), FaceId(3)]);

    // Marking again adds nothing; Clear and mark again.
    click(&mut h, MARK_COSMETIC);
    assert_eq!(dialog(&h).cosmetic().len(), 1);
    click(&mut h, CLEAR_COSMETIC);
    assert!(dialog(&h).cosmetic().is_empty());
    click(&mut h, MARK_COSMETIC);

    click(&mut h, FIND_ORIENTATIONS);
    step(&mut h);
    assert!(dialog(&h).outcome().unwrap().is_ok());
    click(&mut h, "OK");
    let s = setup(&h);
    assert_eq!(s.to_record().version, PRINT_SETUP_VERSION);
    let it = &s.plates[0].items[0];
    assert_eq!(it.cosmetic.len(), 1);
    assert_eq!(it.cosmetic[0].group, top);
}

#[test]
fn a_running_search_shows_progress_and_stops() {
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, sphere(400));
    with_setup(&mut h, body);
    open(&mut h);
    h.kittest().get_by_label(FIND_ORIENTATIONS).click();
    h.kittest().step();
    h.kittest().step();
    assert!(dialog(&h).running());
    assert!(shows(&mut h, SEARCH_PROGRESS));
    assert!(shows(&mut h, STOP_SEARCH));
    assert!(!h.app().jobs().jobs().is_empty(), "the search is a job");
    // OK reads "Computing…" while the search runs and stays disabled (no results yet).
    assert!(
        h.kittest()
            .get_by_label(amg_ui::busy::COMPUTING_OK)
            .accesskit_node()
            .is_disabled()
    );
    h.kittest().get_by_label(STOP_SEARCH).click();
    step(&mut h);
    assert!(!dialog(&h).running());
    assert!(dialog(&h).outcome().is_none());
    assert!(shows(&mut h, "Search stopped."));
    assert!(shows(&mut h, FIND_ORIENTATIONS));
}
