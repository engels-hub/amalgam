//! MESH-15: the Soft Move tool in the real app (`AppHarness`, kittest): the command in the MESH
//! tab's Modify group and S-key search, a triad drag that writes the move fields, the drag
//! preview on a proxy, OK committing one undoable parametric `mesh.soft_move`, Esc changing
//! nothing, and the frame time of a mouse drag on a 1 M-triangle mesh.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Dir3, Mat3, Point3, Vec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, Expr, FeatureBox,
    FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_features::mesh::{FalloffKind, MeshSoftMoveFeature};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere, geodesic_sphere};
use amg_mesh::{FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh};
use amg_render::{Camera, Projection};
use amg_ui::CommitBatch;
use amg_ui::command::Placement;
use amg_ui::manip::{self, DragValue, TriadPart};
use amg_ui::mesh::{MESH_TAB, SOFT_MOVE_CMD, SoftMoveTool};
use amg_ui::pick::PickTarget;
use amg_ui::search::{Recency, SearchIndex};
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use serde::{Deserialize, Serialize};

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

amg_doc::register_feature!(TestMesh, "uitest.mesh15_source", version = 1);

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
            feature: FeatureBox::new(TestMesh { key }),
            context: root,
            name: None,
        }],
    });
    settle(h);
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

/// `m` with a user group on the faces whose centroid is above `z`; returns one of its faces.
fn with_cap(mut m: IndexedMesh, z: f64) -> (IndexedMesh, u32) {
    let cap = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    let mut first = None;
    for f in 0..m.face_count() as u32 {
        if m.triangle(FaceId(f)).iter().map(|p| p.z).sum::<f64>() / 3.0 > z {
            m.groups.set(FaceId(f), cap);
            first.get_or_insert(f);
        }
    }
    (m, first.expect("cap faces"))
}

fn select_face(h: &mut AppHarness, body: BodyId, face: u32) {
    let item = SelItem::resolve(
        PickTarget::Body {
            body,
            instance: 0,
            sub: Some((amg_doc::TopoKind::Face, face)),
        },
        h.document().evaluated(),
    )
    .expect("mesh face item");
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    sel.add(item);
}

fn tool(h: &mut AppHarness) -> &mut SoftMoveTool {
    h.app_mut()
        .active_tool_as::<SoftMoveTool>()
        .expect("soft move tool")
}

fn undo_depth(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn top_z(m: &IndexedMesh) -> f64 {
    m.positions.iter().map(|p| p.z).fold(f64::MIN, f64::max)
}

/// Steps until no job runs (the 1 M-triangle proxy and preview jobs take longer than the
/// harness's 10 s idle timeout in a debug build), then until idle.
fn settle(h: &mut AppHarness) {
    let t0 = Instant::now();
    loop {
        h.kittest().step();
        if h.app().jobs().jobs().is_empty() && h.app().scene().pending() == 0 {
            break;
        }
        assert!(t0.elapsed() < Duration::from_secs(300), "did not settle");
        std::thread::sleep(Duration::from_millis(2));
    }
    h.drive_until_idle();
}

fn look(h: &mut AppHarness, target: Point3, from: Vec3, dist: f64) {
    let dir = from.normalize();
    let up = if dir.z.abs() > 0.9 { Dir3::Y } else { Dir3::Z };
    h.app_mut().active_document_mut().camera = Camera {
        eye: target + dir * dist,
        target,
        up,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    settle(h);
}

fn start(h: &mut AppHarness, body: BodyId, face: u32) {
    select_face(h, body, face);
    h.run_command(SOFT_MOVE_CMD);
    settle(h);
    h.kittest().step();
    assert_eq!(h.app().active_tool(), Some(SOFT_MOVE_CMD));
}

#[test]
fn the_command_is_in_the_modify_group_and_in_search() {
    let h = AppHarness::new();
    let reg = h.app().registry();
    let def = reg.command(SOFT_MOVE_CMD).expect("registered");
    let groups: Vec<_> = def
        .placements
        .iter()
        .filter_map(|p| match p {
            Placement::Toolbar { group, .. } => Some(*group),
            _ => None,
        })
        .collect();
    assert_eq!(groups, vec![amg_ui::mesh::ops::GROUP_MODIFY]);
    assert_eq!(reg.group(groups[0]).unwrap().tab, MESH_TAB);
    let index = SearchIndex::build(reg);
    let hits = index.search("Soft Move", &Recency::new());
    assert_eq!(hits.first().map(|x| x.id), Some(SOFT_MOVE_CMD));
    let hits = index.search("deform", &Recency::new());
    assert!(hits.iter().any(|x| x.id == SOFT_MOVE_CMD));
}

#[test]
fn a_triad_drag_writes_the_fields_and_ok_commits_one_undoable_parametric_feature() {
    let mut h = AppHarness::new();
    let (input, face) = with_cap(geodesic_sphere(16, 10.0, None), 8.0);
    let body = add_mesh(&mut h, input.clone());
    start(&mut h, body, face);
    // The triad sits at the cap's centroid.
    let pivot = tool(&mut h).pivot().expect("pivot");
    assert!(pivot.z > 8.0 && pivot.x.abs() < 1e-6 && pivot.y.abs() < 1e-6);
    assert!(matches!(
        tool(&mut h).triad(),
        Some(manip::GizmoPrim::Triad { origin, .. }) if origin.distance(pivot) < 1e-9
    ));
    // The dialog's fields.
    for label in [
        "Faces", "X", "Y", "Z", "Rotate X", "Falloff", "Radius", "OK",
    ] {
        assert!(h.kittest().query_by_label(label).is_some(), "{label}");
    }
    // The drag proxy is built by a job.
    assert!(tool(&mut h).drag_proxy().is_some());

    tool(&mut h).set_falloff(FalloffKind::Smooth, "6 mm");
    tool(&mut h).drag_part(TriadPart::AxisZ, DragValue::Move(Vec3::Z * 2.0), false);
    assert_eq!(tool(&mut h).texts()[2], "2 mm");
    settle(&mut h);
    // The triad follows the move.
    assert!(matches!(
        tool(&mut h).triad(),
        Some(manip::GizmoPrim::Triad { origin, .. })
            if origin.distance(pivot + Vec3::Z * 2.0) < 1e-9
    ));
    let depth = undo_depth(&h);
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    settle(&mut h);
    assert_eq!(h.app().active_tool(), None, "committed");
    assert_eq!(undo_depth(&h), depth + 1, "one undo entry");
    let out = mesh(h.document().evaluated(), body);
    assert!((top_z(&out) - 12.0).abs() < 1e-9, "{}", top_z(&out));
    assert_eq!(out.tris, input.tris);

    // The committed feature: the cap group, smooth 6 mm; its fields are model parameters.
    let doc = h.document();
    let id = doc.design().timeline().nodes().last().unwrap().id;
    let f = doc.design().timeline().node(id).unwrap().1.feature.clone();
    let f = f.downcast_ref::<MeshSoftMoveFeature>().expect("soft move");
    assert_eq!(f.groups.len(), 1);
    assert_eq!(f.params.falloff, FalloffKind::Smooth);
    assert!(matches!(f.params.translate[2], Expr::Param(_)));
    assert_eq!(doc.undo_label(), Some("Mesh Soft Move"));

    let d = h.app().active_document().id;
    h.app_mut().request_undo(d);
    settle(&mut h);
    assert_eq!(
        mesh(h.document().evaluated(), body).content_hash(),
        input.content_hash()
    );
}

#[test]
fn escape_and_a_cancelled_drag_change_nothing() {
    let mut h = AppHarness::new();
    let (input, face) = with_cap(geodesic_sphere(12, 10.0, None), 8.0);
    let body = add_mesh(&mut h, input.clone());
    let depth = undo_depth(&h);
    start(&mut h, body, face);
    tool(&mut h).drag_part(TriadPart::RotX, DragValue::Angle(0.2), false);
    assert_ne!(tool(&mut h).texts()[3], "0 deg");
    settle(&mut h);
    h.key(egui::Key::Escape);
    settle(&mut h);
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(undo_depth(&h), depth);
    assert_eq!(
        mesh(h.document().evaluated(), body).content_hash(),
        input.content_hash()
    );
}

/// Records how long each `amg_ui.frame` span was entered (the UI thread's frame time).
#[derive(Clone, Default)]
struct FrameTimes(Arc<Mutex<Vec<Duration>>>);

struct Entered(Instant);

impl<S> tracing_subscriber::Layer<S> for FrameTimes
where
    S: tracing::Subscriber + for<'a> tracing_subscriber::registry::LookupSpan<'a>,
{
    fn on_enter(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && span.name() == "amg_ui.frame"
        {
            span.extensions_mut().replace(Entered(Instant::now()));
        }
    }

    fn on_exit(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && let Some(Entered(t)) = span.extensions().get::<Entered>()
        {
            self.0.lock().unwrap().push(t.elapsed());
        }
    }
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

/// Done-when 3: a mouse drag of the triad on a 1 M-triangle mesh previews on the proxy without
/// a recompute; frame times are reported (asserted < 33 ms, 30 fps, with
/// `AMG_STRICT_TIMING=1` in a release build).
#[test]
fn mouse_drag_on_a_1m_triangle_mesh_previews_the_proxy_every_frame() {
    use tracing_subscriber::layer::SubscriberExt as _;

    let mut h = AppHarness::new();
    let (input, face) = with_cap(benchmark_sphere(BenchSize::M1, 1), 9.0);
    assert!(input.face_count() > 1_000_000);
    let body = add_mesh(&mut h, input.clone());
    look(
        &mut h,
        Point3::new(0.0, 0.0, 8.0),
        Vec3::new(1.0, -1.2, 0.6),
        60.0,
    );
    start(&mut h, body, face);
    // A large radius: most of the sphere moves, so the proxy is decimated to the budget.
    tool(&mut h).set_falloff(FalloffKind::Smooth, "14 mm");
    settle(&mut h);
    let proxy = Arc::clone(tool(&mut h).drag_proxy().expect("proxy"));
    assert!(proxy.decimated, "region {} faces", proxy.region_faces);
    assert!(proxy.mesh.face_count() <= amg_mesh::SOFT_PREVIEW_FACES);
    let runs = h.document().last_run().map(|r| r.computed.len());

    let origin = tool(&mut h).pivot().unwrap();
    let cam = h.camera_view();
    let size = manip::world_size(&cam, origin);
    let grab = TriadPart::AxisZ.grab_point(origin, &Mat3::IDENTITY, size);
    let from = h.world_to_screen(grab);
    let to = h.world_to_screen(grab + Vec3::Z * 3.0);
    let frames0 = tool(&mut h).drag_frames();

    let times = FrameTimes::default();
    let subscriber = tracing_subscriber::registry().with(times.clone());
    let guard = tracing::subscriber::set_default(subscriber);
    let t0 = Instant::now();
    h.drag(
        egui::PointerButton::Primary,
        egui::Modifiers::NONE,
        from,
        to,
        30,
    );
    let total = t0.elapsed();
    drop(guard);
    let drawn = tool(&mut h).drag_frames() - frames0;
    assert!(drawn >= 25, "the proxy was drawn on {drawn} drag frames");
    // No recompute ran during the drag (the document preview waits for the release).
    assert_eq!(h.document().last_run().map(|r| r.computed.len()), runs);
    let dz = tool(&mut h).texts()[2].clone();
    let dz: f64 = dz.trim_end_matches(" mm").parse().unwrap();
    assert!(dz > 1.0, "the drag moved the groups: {dz}");

    let mut t = times.0.lock().unwrap().clone();
    t.sort();
    let max = *t.last().unwrap();
    let p50 = t[t.len() / 2];
    let p95 = t[t.len() * 95 / 100];
    let over = t.iter().filter(|d| **d > Duration::from_millis(33)).count();
    eprintln!(
        "MESH-15 drag on {} triangles (proxy {} faces): {} frames in {total:?}; amg_ui.frame p50 {p50:?}, p95 {p95:?}, max {max:?}, {over} over 33 ms",
        input.face_count(),
        proxy.mesh.face_count(),
        t.len()
    );
    if strict_timing() {
        assert!(p95 < Duration::from_millis(33), "p95 frame {p95:?}");
    }
    // Release: the full feature previews, then OK moves the 1 M mesh.
    settle(&mut h);
    h.kittest().get_by_label("OK").click();
    h.kittest().step();
    settle(&mut h);
    let out = mesh(h.document().evaluated(), body);
    assert!((top_z(&out) - top_z(&input) - dz).abs() < 1e-6);
}
