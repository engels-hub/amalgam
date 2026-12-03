//! INS-04: the Interference dialog in the real app (`AppHarness`, kittest).
//!
//! - registered in INSPECT ▸ Inspect and SOLID ▸ Inspect, found by S-key search;
//! - the check runs as the "Interference" job; the table lists the interfering pairs with
//!   their volume, "Include coincident faces" adds the touching pairs, a row click highlights
//!   the pair (overlay), and "Create bodies" commits the shared volumes as one undo step;
//! - bodies in different components are checked in world space, but cannot become a body.
//!
//! Volumes and created mesh bodies need `--features manifold`; solids need `--features occt`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};

use amg_core::{Point3, Transform, Vec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, ComponentId, Dependency, Evaluated,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::command::Placement;
use amg_ui::inspect::interference::{CREATE_BODIES_LABEL, INCLUDE_COINCIDENT, RowText};
use amg_ui::inspect::{INTERFERENCE_CMD, InterferenceTool};
use amg_ui::module::GroupId;
use amg_ui::pick::PickTarget;
use amg_ui::search::{Recency, SearchIndex};
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use serde::{Deserialize, Serialize};

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

/// A mesh body from [`MESHES`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Src(usize);

impl amg_doc::Feature for Src {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let m = Arc::clone(&MESHES.lock().unwrap()[self.0]);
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

amg_doc::register_feature!(Src, "uitest.ins04_source", version = 1);

fn commit(h: &mut AppHarness, commands: Vec<Command>) {
    h.app_mut().submit(CommitBatch {
        label: "Setup".into(),
        commands,
    });
    h.drive_until_idle();
}

fn add_mesh_in(h: &mut AppHarness, context: ComponentId, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    commit(
        h,
        vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Src(key)),
            context,
            name: None,
        }],
    );
    let id = h.document().design().timeline().nodes().last().unwrap().id;
    BodyId {
        origin: id,
        slot: 0,
    }
}

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    let root = h.document().design().root();
    add_mesh_in(h, root, m)
}

fn cube(min: Point3, size: f64) -> IndexedMesh {
    let s = amg_testkit::shapes::cube(min, size);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

fn mesh(ev: &Evaluated, body: BodyId) -> Option<Arc<IndexedMesh>> {
    match &ev.body(body)?.geom {
        BodyGeom::Mesh(m) => Some(Arc::clone(m)),
        _ => None,
    }
}

fn select(h: &mut AppHarness, bodies: &[BodyId]) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    for &body in bodies {
        sel.add(
            SelItem::from_target(PickTarget::Body {
                body,
                instance: 0,
                sub: None,
            })
            .unwrap(),
        );
    }
}

fn start(h: &mut AppHarness) {
    h.run_command(INTERFERENCE_CMD);
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(INTERFERENCE_CMD));
}

fn tool(h: &mut AppHarness) -> &mut InterferenceTool {
    h.app_mut()
        .active_tool_as::<InterferenceTool>()
        .expect("the interference tool")
}

fn rows(h: &mut AppHarness) -> Vec<RowText> {
    tool(h).rows()
}

fn shown(h: &mut AppHarness, text: &str) -> bool {
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

fn timeline_len(h: &AppHarness) -> usize {
    h.document().design().timeline().nodes().count()
}

/// Two cubes overlapping by 2 mm, a third touching the second's face, a fourth far away.
fn scene(h: &mut AppHarness) -> [BodyId; 4] {
    [
        add_mesh(h, cube(Point3::ZERO, 10.0)),
        add_mesh(h, cube(Point3::new(8.0, 0.0, 0.0), 10.0)),
        add_mesh(h, cube(Point3::new(18.0, 0.0, 0.0), 10.0)),
        add_mesh(h, cube(Point3::new(100.0, 0.0, 0.0), 10.0)),
    ]
}

#[test]
fn interference_is_in_the_inspect_groups_and_found_by_search() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let reg = h.app().registry();
    let def = reg.command(INTERFERENCE_CMD).expect("registered");
    assert_eq!(def.label, "Interference");
    let groups: Vec<GroupId> = def
        .placements
        .iter()
        .filter_map(|p| match p {
            Placement::Toolbar { group, .. } => Some(*group),
            _ => None,
        })
        .collect();
    assert!(groups.contains(&GroupId("design.inspect.inspect")));
    assert!(groups.contains(&GroupId("design.solid.inspect")));
    let index = SearchIndex::build(reg);
    let recency = Recency::new();
    for k in ["Interference", "clash", "collision", "overlap"] {
        assert!(
            index
                .search(k, &recency)
                .iter()
                .any(|x| x.id == INTERFERENCE_CMD),
            "{k}"
        );
    }
}

/// The table, include-coincident, highlighting, and Create bodies as one undo step (mesh).
#[test]
fn the_dialog_lists_highlights_and_creates_bodies_in_one_undo_step() {
    let mut h = AppHarness::new();
    let [a, b, c, d] = scene(&mut h);
    let nodes = timeline_len(&h);
    // Nothing selected: the whole design is checked.
    select(&mut h, &[]);
    start(&mut h);
    assert!(!tool(&mut h).running(), "the job finished");
    assert!(tool(&mut h).error().is_none(), "{:?}", tool(&mut h).error());
    let r = rows(&mut h);
    assert_eq!(r.len(), 1, "{r:?}");
    assert_eq!(r[0].a, "Body 2.0");
    assert_eq!(r[0].b, "Body 3.0");
    assert_eq!(r[0].kind, "Interference");
    if cfg!(feature = "manifold") {
        assert_eq!(r[0].volume, "200 mm³");
        assert!(shown(&mut h, "200 mm³"));
    } else {
        assert_eq!(r[0].volume, "–");
    }
    let result = tool(&mut h).result().unwrap().clone();
    assert_eq!(result.bodies.len(), 4);
    assert_eq!(result.total_pairs, 6);

    // Include coincident faces: the touching pair joins the table.
    h.kittest().get_by_label(INCLUDE_COINCIDENT).click();
    h.kittest().step();
    h.drive_until_idle();
    h.kittest().step();
    let r = rows(&mut h);
    assert_eq!(r.len(), 2, "{r:?}");
    assert_eq!((r[1].a.as_str(), r[1].b.as_str()), ("Body 3.0", "Body 4.0"));
    assert_eq!(r[1].kind, "Touching");
    assert!(shown(&mut h, "Touching"));

    // A row click highlights the pair: its shared volume and bounds are drawn.
    let before = h.app().tool_overlays().primitive_count();
    h.kittest().get_by_label("1").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(tool(&mut h).selected_row(), Some(0));
    let after = h.app().tool_overlays().primitive_count();
    assert!(
        after > before,
        "highlight adds the bounds: {before} → {after}"
    );

    // Create bodies: only the interfering row can be checked; OK commits one undo step.
    h.kittest().get_by_label("Create bodies").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(
        tool(&mut h)
            .create_rows()
            .iter()
            .copied()
            .collect::<Vec<_>>(),
        [0]
    );
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(h.document().undo_label(), Some(CREATE_BODIES_LABEL));
    assert_eq!(timeline_len(&h), nodes + 1);
    let ev = h.document().evaluated().clone();
    for (body, x) in [(a, 0.0), (b, 8.0), (c, 18.0), (d, 100.0)] {
        let m = mesh(&ev, body).expect("the original bodies stay");
        assert!((m.signed_volume() - 1000.0).abs() < 1e-9);
        assert!((m.positions.iter().map(|p| p.x).fold(f64::MAX, f64::min) - x).abs() < 1e-12);
    }
    let new: Vec<BodyId> = ev
        .bodies()
        .map(|(id, _)| id)
        .filter(|id| ![a, b, c, d].contains(id))
        .collect();
    if cfg!(feature = "manifold") {
        assert_eq!(new.len(), 1, "one body from the interference");
        let v = mesh(&ev, new[0]).unwrap().signed_volume();
        assert!((v - 200.0).abs() < 1e-9, "{v}");
    }
    // One undo removes it.
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(timeline_len(&h), nodes);
    assert_eq!(h.document().evaluated().bodies().count(), 4);
}

/// Picked objects limit the check; OK without checked rows changes nothing; Cancel too.
#[test]
fn picked_objects_limit_the_check_and_ok_without_rows_commits_nothing() {
    let mut h = AppHarness::new();
    let [a, _, c, d] = scene(&mut h);
    let nodes = timeline_len(&h);
    let undo = h.document().undo_label().map(str::to_owned);
    select(&mut h, &[a, c, d]);
    start(&mut h);
    let r = tool(&mut h).result().unwrap().clone();
    assert_eq!(r.bodies.len(), 3);
    assert!(r.pairs.is_empty(), "{:?}", r.pairs);
    assert!(shown(&mut h, "No interference found."));
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(timeline_len(&h), nodes);
    assert_eq!(h.document().undo_label().map(str::to_owned), undo);
}

/// Bodies in two components (occurrences) are checked in world space; the pair cannot become a
/// body (different components).
#[test]
fn bodies_in_different_components_are_checked_in_world_space() {
    let mut h = AppHarness::new();
    let root = h.document().design().root();
    let mut comps = Vec::new();
    for (name, x) in [("left", 0.0), ("right", 15.0)] {
        commit(
            &mut h,
            vec![Command::NewComponent {
                parent: root,
                name: name.into(),
                transform: Transform::from_translation(Vec3::new(x, 0.0, 0.0)),
            }],
        );
        let c = h
            .document()
            .design()
            .components()
            .find(|(_, k)| k.name == name)
            .map(|(id, _)| id)
            .unwrap();
        comps.push(c);
    }
    // In component space both cubes sit at the origin: 15 mm apart in the world, so a 20 mm
    // cube in "left" overlaps "right"'s 10 mm cube by 5 mm.
    add_mesh_in(&mut h, comps[0], cube(Point3::ZERO, 20.0));
    add_mesh_in(&mut h, comps[1], cube(Point3::ZERO, 10.0));
    select(&mut h, &[]);
    start(&mut h);
    let r = rows(&mut h);
    assert_eq!(r.len(), 1, "{r:?}");
    assert!(r[0].a.contains(" in "), "{r:?}");
    if cfg!(feature = "manifold") {
        assert_eq!(r[0].volume, "500 mm³");
    }
    assert!(!shown(&mut h, "Create bodies"), "no creatable row");
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
}

#[cfg(feature = "occt")]
mod solid {
    use amg_doc::{Expr, ExprSrc};
    use amg_features::solid::{BoxPrim, OpTarget, PrimitiveFrame};

    use super::*;

    fn add_box(h: &mut AppHarness, x: f64) -> BodyId {
        amg_features::solid::link();
        let mut frame = PrimitiveFrame::xy();
        frame.u = Expr::Inline(ExprSrc(format!("{x} mm")));
        let root = h.document().design().root();
        commit(
            h,
            vec![Command::AddFeature {
                at: None,
                feature: FeatureBox::new(BoxPrim::new(
                    frame,
                    ["10 mm", "10 mm", "10 mm"],
                    OpTarget::default(),
                )),
                context: root,
                name: None,
            }],
        );
        let id = h.document().design().timeline().nodes().last().unwrap().id;
        BodyId {
            origin: id,
            slot: 0,
        }
    }

    fn volume(ev: &Evaluated, body: BodyId) -> f64 {
        use amg_brep::BrepKernel;
        let BodyGeom::Solid(s) = &ev.body(body).expect("body").geom else {
            panic!("not a solid");
        };
        let k = amg_brep::OcctKernel::new(amg_brep::KernelConfig::default());
        k.mass_props(s.brep().expect("brep")).unwrap().volume
    }

    /// Two solid boxes overlapping by 2 mm: 200 mm³, and "Create bodies" adds a copy and an
    /// intersect combine in one undo step, leaving both boxes as they were.
    #[test]
    fn solid_pair_volume_and_create_bodies() {
        let mut h = AppHarness::new();
        let a = add_box(&mut h, 0.0);
        let b = add_box(&mut h, 8.0);
        let nodes = timeline_len(&h);
        select(&mut h, &[a, b]);
        start(&mut h);
        let r = rows(&mut h);
        assert_eq!(r.len(), 1, "{r:?} {:?}", tool(&mut h).error());
        assert_eq!(r[0].volume, "200 mm³");
        h.kittest().get_by_label("Create bodies").click();
        h.kittest().step();
        h.drive_until_idle();
        h.kittest().get_by_label("OK").click();
        h.kittest().step();
        h.drive_until_idle();
        assert_eq!(h.document().undo_label(), Some(CREATE_BODIES_LABEL));
        assert_eq!(timeline_len(&h), nodes + 2, "copy + combine");
        let ev = h.document().evaluated().clone();
        for n in ev.nodes() {
            assert!(
                matches!(n.1.health, amg_doc::Health::Ok),
                "{:?}: {:?}",
                n.0,
                n.1.health
            );
        }
        assert!((volume(&ev, a) - 1000.0).abs() < 1e-6);
        assert!((volume(&ev, b) - 1000.0).abs() < 1e-6);
        let new: Vec<BodyId> = ev
            .bodies()
            .map(|(id, _)| id)
            .filter(|id| ![a, b].contains(id))
            .collect();
        assert_eq!(new.len(), 1, "{new:?}");
        let v = volume(&ev, new[0]);
        assert!((v - 200.0).abs() < 1e-6, "{v}");
        let doc = h.app().active_document().id;
        h.app_mut().request_undo(doc);
        h.drive_until_idle();
        assert_eq!(timeline_len(&h), nodes);
    }
}
