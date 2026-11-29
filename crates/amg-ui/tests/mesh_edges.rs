//! MESH-31 tests: the edge set of mesh bodies through the scene adapter, on screen and in
//! picking and selection.
//!
//! App-level tests go through `AppHarness` (CPU scene and pick backends). `gpu_*` tests drive a
//! real S10 renderer and skip without an adapter.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(clippy::cast_possible_truncation)]
#![allow(clippy::float_cmp, reason = "exact box coordinates")]

use std::sync::{Arc, Mutex};
use std::thread::ThreadId;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Vec3};
use amg_doc::stub::IndexedMesh;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Document, EntityRef,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx, TopoKind,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig};
use amg_render::{
    Camera, PickFilter, PickRegion, PickRequest, PickResult, Projection, Renderer, RendererConfig,
    VisualStyle,
};
use amg_ui::CommitBatch;
use amg_ui::pick::PickTarget;
use amg_ui::scene::{
    BodyTessellator, CpuSceneBackend, DisplayGeometry, DisplayMesh, DisplayQuality,
    GpuSceneBackend, HighlightLayer, MeshTessellator, RenderSubKind, SceneAdapter, TessellateError,
};
use amg_ui::select::naming::mesh_edge;
use amg_ui::select::{SelItem, SelectPriority};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use egui::accesskit::Role;
use serde::{Deserialize, Serialize};

// ---- parts ----------------------------------------------------------------------------------

/// A mesh body: a 10 mm box (12 triangles) or a smooth sphere, at `x0`. `rev` changes the
/// feature without changing its mesh.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Mesh31Body {
    sphere: bool,
    x0: f64,
    rev: u32,
}

fn shape(b: &Mesh31Body) -> IndexedMesh {
    let at = Point3::new(b.x0, 0.0, 0.0);
    let s = if b.sphere {
        amg_testkit::shapes::icosphere(at, 5.0, 4)
    } else {
        amg_testkit::shapes::cube(at, 10.0)
    };
    IndexedMesh::new(s.positions, s.triangles).expect("valid mesh")
}

impl Feature for Mesh31Body {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(shape(self))),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Mesh31Body, "uitest.mesh31_body", version = 1);

fn boxed(x0: f64) -> Mesh31Body {
    Mesh31Body {
        sphere: false,
        x0,
        rev: 0,
    }
}

fn add_command(doc: &Document, f: Mesh31Body) -> Command {
    Command::AddFeature {
        at: None,
        feature: FeatureBox::new(f),
        context: doc.design().root(),
        name: None,
    }
}

// ---- helpers ------------------------------------------------------------------------------

fn jobs() -> JobSystem {
    JobSystem::new(JobSystemConfig::default()).unwrap()
}

fn show(doc: &mut Document, scene: &mut SceneAdapter, jobs: &JobSystem) {
    doc.recompute_blocking(jobs).unwrap();
    let events = doc.drain_events();
    scene.handle_events(&events, doc.design(), doc.evaluated(), jobs);
    let start = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        std::thread::sleep(Duration::from_millis(1));
        assert!(start.elapsed() < Duration::from_secs(60), "tessellation");
    }
}

fn cpu(scene: &SceneAdapter) -> &CpuSceneBackend {
    scene
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .expect("CPU backend")
}

fn bodies_of(doc: &Document) -> Vec<BodyId> {
    doc.evaluated().bodies().map(|(id, _)| id).collect()
}

/// Whether the segment is one of the 12 edges of the box at the origin.
fn is_box_edge(a: Point3, b: Point3) -> bool {
    let side = |x: f64| x == 0.0 || x == 10.0;
    (a - b).length() == 10.0 && (0..3).all(|k| side(a[k]) && side(b[k]))
}

fn target(body: BodyId, edge: u32) -> PickTarget {
    PickTarget::Body {
        body,
        instance: 0,
        sub: Some((TopoKind::Edge, edge)),
    }
}

// ---- Done-when 1: a box shows its 12 edges, a sphere none ------------------------------------

#[test]
fn a_box_mesh_has_its_twelve_edges_and_a_sphere_none() {
    let jobs = jobs();
    let mut scene = SceneAdapter::new(
        Box::new(CpuSceneBackend::new()),
        amg_ui::UiRegistry::build().tessellators(),
    );
    let mut doc = Document::new("edges");
    for f in [
        boxed(0.0),
        Mesh31Body {
            sphere: true,
            x0: 30.0,
            rev: 0,
        },
    ] {
        let cmd = add_command(&doc, f);
        doc.apply(cmd).unwrap();
    }
    show(&mut doc, &mut scene, &jobs);
    let [cube, sphere] = bodies_of(&doc)[..] else {
        panic!("two bodies");
    };
    let mesh = shape(&boxed(0.0));

    let lines = scene.display_edges(cube).unwrap();
    assert_eq!(lines.polylines.len(), 12);
    assert_eq!(
        cpu(&scene).mesh_edges(scene.mesh_slot(cube).unwrap()),
        Some(12)
    );
    let ids = scene.pick_map().edge_ids(cube).unwrap().to_vec();
    assert_eq!(ids.len(), 12);
    let key = scene.pick_map().body_key(cube, 0).unwrap();
    for (i, line) in lines.polylines.iter().enumerate() {
        // The polyline id is dense; the pick map turns it into the mesh edge id and back.
        assert_eq!((line.id as usize, line.len), (i, 2));
        let (a, b) = mesh_edge(&mesh, ids[i]).unwrap();
        assert!(is_box_edge(a, b), "{a} {b}");
        let drawn = [line.first, line.first + 1].map(|p| {
            let p = lines.points[p as usize];
            lines.origin + Point3::new(p[0].into(), p[1].into(), p[2].into())
        });
        assert_eq!(drawn, [a, b], "the polyline is that mesh edge");
        let want = target(cube, ids[i]);
        let (k, sub) = scene.pick_map().render(&want).unwrap();
        assert_eq!((k, sub.unwrap().index), (key, line.id));
        assert_eq!(scene.pick_map().target(key, sub), Some(want));
    }
    // A mesh edge that is not drawn has no render id (nothing wrong gets highlighted).
    let hidden = (0..36).find(|e| !ids.contains(e)).unwrap();
    assert_eq!(scene.pick_map().render(&target(cube, hidden)), None);

    assert!(scene.display_edges(sphere).unwrap().polylines.is_empty());
    assert_eq!(
        cpu(&scene).mesh_edges(scene.mesh_slot(sphere).unwrap()),
        None
    );
    assert_eq!(scene.pick_map().edge_ids(sphere), Some(&[][..]));

    // The tables go with the bodies.
    scene.clear();
    assert_eq!(scene.pick_map().edge_ids(cube), None);
}

// ---- Done-when 2: pick, highlight and keep the selection ------------------------------------

fn selected(h: &AppHarness) -> Vec<SelItem> {
    h.app().active_document().selection.items().to_vec()
}

fn commit(h: &mut AppHarness, command: Command) {
    h.app_mut().submit(CommitBatch {
        label: "Edit".into(),
        commands: vec![command],
    });
    h.drive_until_idle();
}

#[test]
fn edge_priority_click_selects_and_highlights_an_edge_that_survives_recomputes() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let cmd = add_command(h.document(), boxed(0.0));
    commit(&mut h, cmd);
    let feature: FeatureId = bodies_of(h.document())[0].origin;
    let body = bodies_of(h.document())[0];
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(5.0, 5.0, 60.0),
        target: Point3::new(5.0, 5.0, 0.0),
        up: Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();

    // The filter bar shows while the pointer is over the viewport.
    let centre = h.camera_view().rect.center();
    h.hover_at(centre);
    h.kittest().run();
    h.kittest()
        .get_by_role_and_label(Role::Button, "Edge")
        .click();
    h.kittest().run();
    assert_eq!(
        h.app().active_document().selection.priority(),
        SelectPriority::Edge
    );

    // Just inside the top face, next to its y = 0 edge.
    let at = h.world_to_screen(Point3::new(3.0, 0.02, 10.0));
    h.click_at(at, egui::PointerButton::Primary, egui::Modifiers::NONE);
    h.drive_until_idle();
    let items = selected(&h);
    let [item] = items.as_slice() else {
        panic!("one edge, got {items:?}");
    };
    let PickTarget::Body {
        body: got,
        sub: Some((TopoKind::Edge, edge)),
        ..
    } = item.target
    else {
        panic!("an edge, got {item:?}");
    };
    assert_eq!(got, body);
    let (a, b) = mesh_edge(&shape(&boxed(0.0)), edge).unwrap();
    assert!([a, b].iter().all(|p| p.y == 0.0 && p.z == 10.0), "{a} {b}");
    assert!(
        matches!(&item.entity, EntityRef::Topo(r) if r.kind == TopoKind::Edge && r.body == body)
    );
    let drawn = h
        .scene()
        .pick_map()
        .edge_ids(body)
        .unwrap()
        .iter()
        .position(|&e| e == edge)
        .expect("a shown edge") as u32;
    let highlight = |h: &AppHarness| {
        let items = h.scene().highlight(HighlightLayer::Selected);
        let [i] = items else {
            panic!("one highlight, got {items:?}");
        };
        let (kind, range) = i.sub.expect("a sub-entity");
        assert_eq!(Some(i.key), h.scene().pick_map().body_key(body, 0));
        (kind, range.start, range.end)
    };
    assert_eq!(highlight(&h), (RenderSubKind::Edge, drawn, drawn + 1));

    // A recompute that does not touch the mesh: another body appears.
    let before = h.scene().uploads_of(body);
    let cmd = add_command(h.document(), boxed(40.0));
    commit(&mut h, cmd);
    assert_eq!(h.scene().uploads_of(body), before);
    assert_eq!(selected(&h), items);
    assert_eq!(highlight(&h), (RenderSubKind::Edge, drawn, drawn + 1));

    // A recompute that builds the same mesh again: the new upload keeps the selection.
    commit(
        &mut h,
        Command::EditFeature {
            id: feature,
            feature: FeatureBox::new(Mesh31Body {
                rev: 1,
                ..boxed(0.0)
            }),
        },
    );
    assert_eq!(h.scene().uploads_of(body), before + 1, "tessellated again");
    assert_eq!(selected(&h), items);
    assert_eq!(highlight(&h), (RenderSubKind::Edge, drawn, drawn + 1));

    // A changed mesh drops it (S01: never silently another element).
    commit(
        &mut h,
        Command::EditFeature {
            id: feature,
            feature: FeatureBox::new(boxed(1.0)),
        },
    );
    assert!(selected(&h).is_empty());
    assert!(h.scene().highlight(HighlightLayer::Selected).is_empty());
}

// ---- Done-when 3: extraction runs on the job and can be cancelled ----------------------------

/// The framework's mesh tessellator, recording the thread and the edge count.
#[derive(Clone, Default)]
struct Spy(Arc<Mutex<Vec<(ThreadId, usize)>>>);

impl BodyTessellator for Spy {
    fn handles(&self, geom: &BodyGeom) -> bool {
        MeshTessellator.handles(geom)
    }

    fn tessellate(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError> {
        MeshTessellator.tessellate(geom, quality, ctx)
    }

    fn tessellate_display(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayGeometry, TessellateError> {
        let out = MeshTessellator.tessellate_display(geom, quality, ctx)?;
        let edges = out.edges.as_ref().map_or(0, |e| e.polylines.len());
        self.0
            .lock()
            .unwrap()
            .push((std::thread::current().id(), edges));
        Ok(out)
    }
}

#[test]
fn edges_are_extracted_on_the_tessellation_job() {
    let spy = Spy::default();
    let jobs = jobs();
    let mut scene = SceneAdapter::new(
        Box::new(CpuSceneBackend::new()),
        vec![Arc::new(spy.clone())],
    );
    let mut doc = Document::new("job");
    let cmd = add_command(&doc, boxed(0.0));
    doc.apply(cmd).unwrap();
    show(&mut doc, &mut scene, &jobs);
    let calls = spy.0.lock().unwrap();
    assert_eq!(calls.len(), 1);
    assert_ne!(calls[0].0, std::thread::current().id());
    assert_eq!(calls[0].1, 12);

    let token = CancelToken::new();
    token.cancel();
    let r = MeshTessellator.tessellate_display(
        &BodyGeom::Mesh(Arc::new(shape(&boxed(0.0)))),
        DisplayQuality::Normal,
        &JobCtx::with_token(token),
    );
    assert!(matches!(r, Err(TessellateError::Cancelled(_))), "{r:?}");
}

// ---- the real renderer ----------------------------------------------------------------------

#[test]
fn gpu_mesh_edges_are_drawn_picked_and_highlighted_and_wireframe_is_unchanged() {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    let renderer = Arc::new(Mutex::new(
        Renderer::new(gpu.clone(), &RendererConfig::default()).unwrap(),
    ));
    let access = Arc::clone(&renderer);
    let backend = GpuSceneBackend::new(
        gpu.clone(),
        Box::new(move |f| f(access.lock().unwrap().scene_mut())),
    );
    let mut scene = SceneAdapter::new(
        Box::new(backend),
        amg_ui::UiRegistry::build().tessellators(),
    );
    let jobs = jobs();
    let mut doc = Document::new("gpu mesh edges");
    let cmd = add_command(&doc, boxed(0.0));
    doc.apply(cmd).unwrap();
    show(&mut doc, &mut scene, &jobs);
    let body = bodies_of(&doc)[0];
    let key = scene.pick_map().body_key(body, 0).unwrap();
    let mesh = shape(&boxed(0.0));

    // An orthographic view along (-1, -1, -1): nine of the box edges face the eye.
    let centre = Point3::new(5.0, 5.0, 5.0);
    let camera = Camera {
        eye: centre + Vec3::ONE.normalize() * 200.0,
        target: centre,
        up: Dir3::Z,
        projection: Projection::Orthographic { height: 24.0 },
    };
    let size = [600, 600];
    let view = {
        let mut r = renderer.lock().unwrap();
        let view = r.create_view(size);
        r.view_mut(view).unwrap().camera = camera;
        assert!(r.prepare_view(view));
        view
    };
    let segments = |style: VisualStyle| {
        let mut r = renderer.lock().unwrap();
        r.view_mut(view).unwrap().style.visual = style;
        let mut encoder = gpu.device().create_command_encoder(&Default::default());
        let stats = r.encode(view, &mut encoder).unwrap();
        gpu.queue().submit([encoder.finish()]);
        stats.edge_segments
    };
    assert_eq!(segments(VisualStyle::Shaded), 0);
    assert_eq!(segments(VisualStyle::ShadedVisibleEdges), 12);
    // The wireframe styles still draw the triangle wireframe where the device can; without
    // `POLYGON_MODE_LINE` S10 falls back to the edge set.
    let wire = renderer.lock().unwrap().triangle_wireframe();
    for style in [VisualStyle::Wireframe, VisualStyle::WireframeVisibleEdges] {
        assert_eq!(segments(style), if wire { 0 } else { 12 }, "{style:?}");
    }
    assert_eq!(segments(VisualStyle::ShadedVisibleEdges), 12);

    // GPU picks report the drawn edge, which the pick map turns into the mesh edge id.
    let ids = scene.pick_map().edge_ids(body).unwrap().to_vec();
    let hidden_corner = Point3::ZERO;
    let mut r = renderer.lock().unwrap();
    let mut picked = 0;
    let mut probe = None;
    for &id in &ids {
        let (a, b) = mesh_edge(&mesh, id).unwrap();
        if a == hidden_corner || b == hidden_corner {
            continue;
        }
        // Off the middle: no other edge projects onto this point.
        let at = a.lerp(b, 0.3);
        let px = camera.project(at, size).unwrap();
        let ticket = r.request_pick(
            view,
            PickRequest {
                region: PickRegion::Point {
                    px: [px[0] as f32, px[1] as f32],
                },
                filter: PickFilter::EDGES,
            },
        );
        let mut hit = None;
        for _ in 0..4 {
            r.capture(view).unwrap().wait().unwrap();
            for (t, result) in r.poll_picks() {
                if t == ticket {
                    let PickResult::Point(hits) = result.unwrap() else {
                        panic!("a point pick");
                    };
                    hit = hits.first().copied();
                }
            }
            if hit.is_some() {
                break;
            }
        }
        let hit = hit.expect("an edge under the cursor");
        assert_eq!(hit.pick, key.pick_id());
        assert_eq!(hit.kind, amg_render::SubKind::Edge);
        let sub = amg_ui::scene::RenderSub {
            kind: RenderSubKind::Edge,
            index: hit.sub,
        };
        assert_eq!(
            scene.pick_map().target(key, Some(sub)),
            Some(target(body, id))
        );
        probe = Some((id, [px[0] as u32, px[1] as u32]));
        picked += 1;
    }
    assert_eq!(picked, 9);

    // Selecting an edge changes its pixels to the selection colour.
    let (id, [x, y]) = probe.unwrap();
    let plain = r.capture(view).unwrap().wait().unwrap().pixel(x, y);
    drop(r);
    scene.set_highlight(HighlightLayer::Selected, &[target(body, id)]);
    let mut r = renderer.lock().unwrap();
    let lit = r.capture(view).unwrap().wait().unwrap().pixel(x, y);
    eprintln!("edge pixel: plain {plain:?}, selected {lit:?}");
    assert_ne!(plain, lit);
    drop(r);
    scene.clear();
    let r = renderer.lock().unwrap();
    assert_eq!(r.scene().edges_count(), 0);
    assert_eq!(r.scene().gpu_bytes(), 0);
}
