//! MESH-11: the Wall Thickness panel in the real app (`AppHarness`, kittest): the command in
//! the MESH tab's Inspect group and S-key search, the cancellable job, the RND-08 field overlay
//! on the body's instance (through the scene adapter's field path) and the legend.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Evaluated, FeatureBox,
    FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_mesh::{ComputeBackend, IndexedMesh};
use amg_render::{ColorMap, OutOfRange, Shading};
use amg_ui::CommitBatch;
use amg_ui::command::Placement;
use amg_ui::mesh::thickness::THIN_COLOR;
use amg_ui::mesh::{MESH_TAB, THICKNESS_CMD, ThicknessLayer};
use amg_ui::scene::{CpuSceneBackend, InstanceDesc};
use amg_ui::search::{Recency, SearchIndex};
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

amg_doc::register_feature!(TestMesh, "uitest.mesh11_source", version = 1);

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
    h.drive_until_idle();
    newest_mesh_body(h.document().evaluated()).expect("a mesh body")
}

fn newest_mesh_body(ev: &Evaluated) -> Option<BodyId> {
    ev.bodies()
        .filter(|(_, b)| matches!(b.geom, BodyGeom::Mesh(_)))
        .map(|(id, _)| id)
        .max()
}

/// A closed `w × w × h` plate (outward), `n × n` cells on top and bottom.
fn plate(w: f64, h: f64, n: u32) -> IndexedMesh {
    let side = n + 1;
    let mut p = Vec::new();
    for z in [0.0, h] {
        for j in 0..side {
            for i in 0..side {
                p.push(Point3::new(
                    w * f64::from(i) / f64::from(n),
                    w * f64::from(j) / f64::from(n),
                    z,
                ));
            }
        }
    }
    let id = |layer: u32, i: u32, j: u32| layer * side * side + j * side + i;
    let mut t = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (a, b, c, d) = (
                id(1, i, j),
                id(1, i + 1, j),
                id(1, i + 1, j + 1),
                id(1, i, j + 1),
            );
            t.push([a, b, c]);
            t.push([a, c, d]);
            let (a, b, c, d) = (
                id(0, i, j),
                id(0, i + 1, j),
                id(0, i + 1, j + 1),
                id(0, i, j + 1),
            );
            t.push([a, c, b]);
            t.push([a, d, c]);
        }
    }
    let mut ring = Vec::new();
    ring.extend((0..n).map(|i| (i, 0)));
    ring.extend((0..n).map(|j| (n, j)));
    ring.extend((0..n).map(|i| (n - i, n)));
    ring.extend((0..n).map(|j| (0, n - j)));
    for k in 0..ring.len() {
        let (i0, j0) = ring[k];
        let (i1, j1) = ring[(k + 1) % ring.len()];
        let (b0, b1, t0, t1) = (id(0, i0, j0), id(0, i1, j1), id(1, i0, j0), id(1, i1, j1));
        t.push([b0, b1, t1]);
        t.push([b0, t1, t0]);
    }
    IndexedMesh::new(p, t).unwrap()
}

fn layer(h: &AppHarness) -> &ThicknessLayer {
    h.app()
        .doc_layer::<ThicknessLayer>()
        .expect("thickness layer")
}

/// Steps frames until the thickness layer is idle with an overlay decision made.
fn step_until_done(h: &mut AppHarness) {
    let t0 = Instant::now();
    loop {
        h.kittest().step();
        let app = h.app();
        let idle = app.jobs().jobs().is_empty()
            && app.scene().pending() == 0
            && app.doc_layer::<ThicknessLayer>().is_some_and(|l| !l.busy());
        if idle {
            // One more frame hands the finished overlay to the scene.
            h.kittest().step();
            h.kittest().step();
            return;
        }
        assert!(t0.elapsed() < Duration::from_secs(120), "did not settle");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn cpu_backend(h: &AppHarness) -> &CpuSceneBackend {
    h.scene()
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .unwrap()
}

fn instance_of(h: &AppHarness, body: BodyId) -> InstanceDesc {
    let keys = h.scene().pick_map().body_keys(body);
    cpu_backend(h)
        .instances()
        .find(|(_, i)| keys.contains(&i.key))
        .map(|(_, i)| i.clone())
        .expect("instance in the scene")
}

#[test]
fn wall_thickness_is_in_the_inspect_group_and_s_key_search() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let reg = h.app().registry();
    let def = reg.command(THICKNESS_CMD).expect("registered");
    let groups: Vec<_> = def
        .placements
        .iter()
        .filter_map(|p| match p {
            Placement::Toolbar { group, .. } => Some(*group),
            _ => None,
        })
        .collect();
    assert_eq!(groups.len(), 1);
    let g = reg.group(groups[0]).unwrap();
    assert_eq!(g.tab, MESH_TAB);
    assert_eq!(g.label, "Inspect");
    let index = SearchIndex::build(reg);
    let hits = index.search("Wall Thickness", &Recency::new());
    assert_eq!(hits.first().map(|x| x.id), Some(THICKNESS_CMD));
    for k in def.keywords {
        assert!(
            index
                .search(k, &Recency::new())
                .iter()
                .any(|x| x.id == THICKNESS_CMD),
            "keyword {k}"
        );
    }
}

#[test]
fn wall_thickness_overlay_with_legend_reaches_the_scene() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let body = add_mesh(&mut h, plate(30.0, 2.0, 30));
    let vertices = 2 * 31 * 31;
    h.run_command(THICKNESS_CMD);
    step_until_done(&mut h);

    // The job ran on the CPU (no GPU behind the CPU scene backend) and found the 2 mm wall.
    let r = Arc::clone(layer(&h).result().expect("a result"));
    assert_eq!(r.body, body);
    assert_eq!(r.field.backend, ComputeBackend::Cpu);
    assert_eq!(r.values.len(), vertices);
    let min = r.field.min().unwrap();
    assert!(min > 0.0 && min <= 2.02, "thinnest {min}");
    assert_eq!(layer(&h).computes(), 1);

    // RND-08: the instance draws the field through the colormap, thin walls in red.
    let inst = instance_of(&h, body);
    let Shading::Field(b) = &inst.shading else {
        panic!("expected a field overlay, got {:?}", inst.shading);
    };
    assert_eq!(b.map, ColorMap::Viridis);
    assert_eq!(b.range.0, 1.0);
    assert_eq!(b.range.1, r.field.max().unwrap() as f32);
    assert_eq!(b.below, OutOfRange::Color(THIN_COLOR));
    let slot = inst.field.expect("a field slot");
    assert_eq!(cpu_backend(&h).field_len(slot), Some(vertices as u32));

    // The panel shows the result and the legend.
    let _ = h.kittest().get_by_label("Legend");
    let _ = h.kittest().get_by_label("Thinner than 1.00 mm");
    let _ = h.kittest().get_by_label("No opposite wall found");
    let _ = h
        .kittest()
        .get_by_label_contains("Below minimum: 0 vertices");
    let _ = h.kittest().get_by_label_contains("Computed on the CPU");

    // A higher minimum rebinds the overlay without a recompute.
    h.app_mut()
        .doc_layer_mut::<ThicknessLayer>()
        .unwrap()
        .settings_mut()
        .min_thickness = 3.0;
    step_until_done(&mut h);
    assert_eq!(layer(&h).computes(), 1);
    let inst = instance_of(&h, body);
    let Shading::Field(b) = &inst.shading else {
        panic!("{:?}", inst.shading);
    };
    assert_eq!(b.range.0, 3.0);
    assert_eq!(inst.field, Some(slot), "same upload");
    let _ = h.kittest().get_by_label("Thinner than 3.00 mm");
    let thin = r.thin_vertices(layer(&h).settings());
    assert!(thin > 0);
    let _ = h
        .kittest()
        .get_by_label_contains(&format!("Below minimum: {thin} vertices"));

    // Hiding the overlay restores the material and drops the field from the scene; showing it
    // again uploads the values again (no recompute).
    h.kittest().get_by_label("Show on model").click();
    step_until_done(&mut h);
    let inst = instance_of(&h, body);
    assert_eq!(inst.shading, Shading::Material);
    assert_eq!(inst.field, None);
    assert_eq!(cpu_backend(&h).field_count(), 0);
    h.kittest().get_by_label("Show on model").click();
    step_until_done(&mut h);
    let inst = instance_of(&h, body);
    assert!(matches!(inst.shading, Shading::Field(_)));
    let slot2 = inst.field.expect("a field slot");
    assert_ne!(slot2, slot);
    assert_eq!(cpu_backend(&h).field_len(slot2), Some(vertices as u32));
    assert_eq!(cpu_backend(&h).field_count(), 1);
    assert_eq!(layer(&h).computes(), 1);

    // A ray setting recomputes.
    h.app_mut()
        .doc_layer_mut::<ThicknessLayer>()
        .unwrap()
        .settings_mut()
        .opts
        .rays_per_vertex = 1;
    step_until_done(&mut h);
    assert_eq!(layer(&h).computes(), 2);
    assert!(matches!(instance_of(&h, body).shading, Shading::Field(_)));
}

#[test]
fn a_running_computation_can_be_cancelled_from_the_panel() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    // Large enough that the job is still running a few frames in.
    let _body = add_mesh(
        &mut h,
        amg_mesh::corpus::bench::benchmark_sphere(amg_mesh::corpus::bench::BenchSize::M1, 1),
    );
    // Queue the command and step frames by hand (`run_command` would wait for the job).
    h.app_mut().request_command(THICKNESS_CMD);
    let t0 = Instant::now();
    while !layer(&h).busy() {
        h.kittest().step();
        assert!(t0.elapsed() < Duration::from_secs(30));
    }
    h.kittest().step();
    if layer(&h).busy() {
        h.kittest().get_by_label("Cancel wall thickness").click();
        h.kittest().step();
        // `cancel` drops the handle at once; the job itself stops at its next checkpoint.
        assert!(!layer(&h).busy());
        let t0 = Instant::now();
        while layer(&h).busy() || !h.app().jobs().jobs().is_empty() {
            h.kittest().step();
            assert!(
                t0.elapsed() < Duration::from_secs(5),
                "cancel did not stop the job"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        eprintln!("cancelled after {:?}", t0.elapsed());
        assert!(layer(&h).result().is_none());
        // Not restarted while nothing changes.
        for _ in 0..10 {
            h.kittest().step();
        }
        assert!(!layer(&h).busy());
        assert_eq!(layer(&h).computes(), 1);
    } else {
        eprintln!("the job finished before the cancel click");
    }
}

// ---- the real renderer ----------------------------------------------------------------------

/// The GPU path end to end below the app: the scene's uploader hands its device to the GPU
/// thickness kernel, the field is uploaded on that device, `set_body_fields` puts it in S10's
/// `RenderScene` and binds it to the body's instance (`Shading::Field` with the field key), a
/// frame encodes, and clearing the overlay removes the field and restores the material.
#[test]
fn gpu_thickness_field_is_bound_in_the_render_scene() {
    use amg_core::{Dir3, Vec3};
    use amg_doc::Document;
    use amg_jobs::gpu::{Gpu, GpuConfig};
    use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
    use amg_mesh::{BvhOpts, MeshSpatial, ThicknessOpts, wall_thickness_field};
    use amg_render::{Camera, FieldBinding, Projection, Renderer, RendererConfig};
    use amg_ui::scene::{BodyField, BodyFields, FieldUpload, GpuSceneBackend, SceneAdapter};

    if !amg_testkit::gpu_available() {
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
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    amg_features::mesh::link();
    let m = plate(30.0, 2.0, 30);
    let n = m.positions.len();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let mut doc = Document::new("gpu thickness");
    let root = doc.design().root();
    doc.apply(Command::AddFeature {
        at: None,
        feature: FeatureBox::new(TestMesh { key }),
        context: root,
        name: None,
    })
    .unwrap();
    doc.recompute_blocking(&jobs).unwrap();
    let events = doc.drain_events();
    scene.handle_events(&events, doc.design(), doc.evaluated(), &jobs);
    let t0 = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        std::thread::sleep(Duration::from_millis(1));
        assert!(t0.elapsed() < Duration::from_secs(60), "tessellation");
    }
    let body = newest_mesh_body(doc.evaluated()).unwrap();
    let BodyGeom::Mesh(mesh) = &doc.evaluated().body(body).unwrap().geom else {
        panic!("a mesh body");
    };

    // The uploader's device runs the kernel.
    let up = scene.uploader();
    let g = up.gpu().expect("the GPU backend exposes its device");
    let ctx = JobCtx::detached();
    let s = MeshSpatial::build(Arc::clone(mesh), &BvhOpts::default(), &ctx).unwrap();
    let f = wall_thickness_field(&s, &ThicknessOpts::default(), Some(&g), &ctx).unwrap();
    assert_eq!(f.backend, ComputeBackend::Gpu);
    let values: Vec<f32> = f.values.iter().map(|v| *v as f32).collect();
    let field = up.upload_field(&values, &ctx).unwrap();
    let fields = BodyFields::from([(
        body,
        BodyField {
            upload: Arc::new(FieldUpload::new(field)),
            binding: FieldBinding::new(None, (1.0, 3.0)),
        },
    )]);
    scene.set_body_fields(Some(Arc::new(fields)));
    let instance_keys: Vec<_> = {
        let b = scene
            .backend()
            .as_any()
            .downcast_ref::<GpuSceneBackend>()
            .unwrap();
        scene
            .instance_slots(body)
            .into_iter()
            .filter_map(|slot| b.instance_key(slot))
            .collect()
    };
    assert_eq!(instance_keys.len(), 1);
    {
        let r = renderer.lock().unwrap();
        assert_eq!(r.scene().field_count(), 1);
        let bound: Vec<_> = instance_keys
            .iter()
            .filter_map(|k| match &r.scene().instance(*k)?.shading {
                Shading::Field(b) => Some(b.scalar.expect("the field key is bound")),
                _ => None,
            })
            .collect();
        assert_eq!(bound.len(), 1);
        let gf = r.scene().field_ref(bound[0]).expect("live field");
        assert_eq!(gf.vertex_count() as usize, n);
        let (lo, hi) = gf.value_range().unwrap();
        assert!((f64::from(lo) - f.min().unwrap()).abs() < 1e-5);
        assert!((f64::from(hi) - f.max().unwrap()).abs() < 1e-5);
    }
    // One frame with the field shading.
    {
        let mut r = renderer.lock().unwrap();
        let view = r.create_view([256, 256]);
        let centre = Point3::new(15.0, 15.0, 1.0);
        r.view_mut(view).unwrap().camera = Camera {
            eye: centre + Vec3::ONE.normalize() * 200.0,
            target: centre,
            up: Dir3::Z,
            projection: Projection::Orthographic { height: 50.0 },
        };
        assert!(r.prepare_view(view));
        let mut encoder = gpu.device().create_command_encoder(&Default::default());
        r.encode(view, &mut encoder).unwrap();
        gpu.queue().submit([encoder.finish()]);
    }
    scene.set_body_fields(None);
    let r = renderer.lock().unwrap();
    assert_eq!(r.scene().field_count(), 0);
    for k in &instance_keys {
        assert_eq!(r.scene().instance(*k).unwrap().shading, Shading::Material);
    }
}
