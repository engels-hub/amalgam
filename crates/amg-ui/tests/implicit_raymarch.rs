//! IMP-05: the implicit ray-march preview through S10 and the app (S08 Done-when).
//!
//! - `gpu_golden_raymarch_r2`: WARP golden images of R2 (and of an open gyroid lattice, whose
//!   walls R2's skin hides) composited by the S10 renderer
//!   (`tests/golden/implicit/raymarch_*.png`, S10 note §15 thresholds; `AMG_BLESS=1` on WARP
//!   rewrites it).
//! - `gpu_raymarch_silhouettes_match_the_mesh`: ray march vs the IMP-04 mesh drawn by S10.
//! - `gpu_rebuilds_are_jobs_and_never_block_the_ui_thread`: coarse / fine rebuilds through
//!   `RayMarchPreview` (latest wins, UI-thread time per frame, coarse latency).
//! - CPU tests: lighting constants against `amg_render::shade_reference`, the camera block, the
//!   layer registration, the body selection and the fallback without a GPU.
//!
//! GPU tests carry `gpu` in their name (nextest's serial group); without an adapter they skip.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code; the camera block is copied bit for bit"
)]

use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_doc::{BodyGeom, BodyId, Command, CreatedId, Document, FeatureBox, FeatureId};
use amg_features::implicit::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams};
use amg_implicit::preview::{PreviewLighting, preview_cells, preview_request};
use amg_implicit::{
    Backend, GraphBuilder, LatticeNode, MeshOpts, Node, Primitive, RayMarcher, Scalar, SdfGraph,
    Skin, TpmsKind, TpmsMode, sample, to_mesh,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_render::{
    Background, Camera, Instance, Lighting, Material, MeshData, Projection, Renderer,
    RendererConfig, RgbaImage, ViewId, ViewStyle, upload_mesh,
};
use amg_ui::implicit::preview::{
    COARSE_LABEL, FINE_LABEL, Level, PreviewBody, PreviewSource, RayMarchPreview, build_volume,
    camera_block, raymarch_live, wanted_bodies,
};
use amg_ui::scene::{CpuSceneBackend, SceneAdapter};

const BG: [f32; 3] = [1.0, 0.0, 1.0];

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    Some(gpu)
}

fn is_warp(gpu: &Gpu) -> bool {
    gpu.info().name.contains("Basic Render")
}

/// R2 "lattice-bracket" (S08 Performance targets; as `amg-implicit`'s test helper).
fn r2(wall: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let body = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::new(50.0, 30.0, 20.0),
            corner_r: 5.0,
        }))
        .unwrap();
    let lat = b
        .add(Node::Lattice(LatticeNode::tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            8.0,
            Scalar::Const(wall),
        )))
        .unwrap();
    let root = b
        .add(Node::InBody {
            lattice: lat,
            body,
            skin: Some(Skin {
                thickness: Scalar::Const(1.5),
                open_groups: Vec::new(),
            }),
            solid_regions: Vec::new(),
        })
        .unwrap();
    b.finish(root).unwrap()
}

/// A gyroid sheet lattice in a sphere, without skin: many silhouette edges.
fn open_lattice() -> SdfGraph {
    let mut b = GraphBuilder::new();
    let body = b.add(Node::Prim(Primitive::Sphere { r: 20.0 })).unwrap();
    let lat = b
        .add(Node::Lattice(LatticeNode::tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            10.0,
            Scalar::Const(1.2),
        )))
        .unwrap();
    let root = b
        .add(Node::InBody {
            lattice: lat,
            body,
            skin: None,
            solid_regions: Vec::new(),
        })
        .unwrap();
    b.finish(root).unwrap()
}

fn iso_camera(dist: f64) -> Camera {
    let a: f64 = 0.6;
    Camera {
        eye: Point3::new(dist * a.cos() * 0.82, dist * a.sin() * 0.82, dist * 0.57),
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: Projection::Perspective { fov_y: 0.6 },
    }
}

fn renderer(gpu: &Arc<Gpu>, msaa: u32) -> Renderer {
    Renderer::new(
        Arc::clone(gpu),
        &RendererConfig {
            msaa_samples: msaa,
            ..RendererConfig::default()
        },
    )
    .unwrap()
}

fn view(r: &mut Renderer, camera: Camera, size: [u32; 2], background: Background) -> ViewId {
    let v = r.create_view(size);
    let view = r.view_mut(v).unwrap();
    view.camera = camera;
    view.style = ViewStyle {
        background,
        ..ViewStyle::default()
    };
    v
}

fn capture(r: &mut Renderer, v: ViewId) -> RgbaImage {
    r.capture(v).unwrap().wait().unwrap()
}

/// A ray-march source showing `g` on its `level` grid.
fn source(gpu: &Arc<Gpu>, g: &SdfGraph, level: Level) -> Arc<PreviewSource> {
    let m = Arc::new(RayMarcher::new(gpu).unwrap());
    let color = Material::default().base_color;
    let v = build_volume(gpu, &m, None, g, level, color, &JobCtx::detached()).unwrap();
    let s = Arc::new(PreviewSource::new(m));
    s.set_volumes(vec![v]);
    s
}

fn target_dir() -> PathBuf {
    std::env::var_os("CARGO_TARGET_DIR").map_or_else(
        || amg_testkit::golden_dir().join("../../target"),
        PathBuf::from,
    )
}

fn save_png(path: &std::path::Path, img: &RgbaImage) {
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    image::save_buffer(
        path,
        &img.pixels,
        img.size[0],
        img.size[1],
        image::ColorType::Rgba8,
    )
    .unwrap();
}

/// S10 note §15: a pixel mismatches when a channel differs by > 3; the image fails when more
/// than 0.1 % of the pixels mismatch or any channel differs by > 48.
fn compare_golden(case: &str, img: &RgbaImage, gpu: &Gpu) {
    let path = amg_testkit::golden_dir()
        .join("implicit")
        .join(format!("{case}.png"));
    let bless = std::env::var("AMG_BLESS").is_ok_and(|v| v == "1");
    if bless {
        assert!(is_warp(gpu), "render goldens are blessed on WARP (S10 §15)");
        save_png(&path, img);
        eprintln!("blessed {}", path.display());
        return;
    }
    let golden = image::open(&path)
        .unwrap_or_else(|e| panic!("{}: {e} (bless on WARP with AMG_BLESS=1)", path.display()))
        .to_rgba8();
    assert_eq!(
        [golden.width(), golden.height()],
        img.size,
        "golden size differs"
    );
    let (mut bad, mut worst) = (0usize, 0u8);
    let mut diff = img.clone();
    for (i, (a, b)) in img
        .pixels
        .chunks_exact(4)
        .zip(golden.as_raw().chunks_exact(4))
        .enumerate()
    {
        let d = (0..4).map(|k| a[k].abs_diff(b[k])).max().unwrap_or(0);
        worst = worst.max(d);
        if d > 3 {
            bad += 1;
        }
        let v = d.saturating_mul(5);
        diff.pixels[i * 4..i * 4 + 4].copy_from_slice(&[v, v, v, 255]);
    }
    let total = img.pixels.len() / 4;
    eprintln!(
        "golden {case}: {bad} of {total} pixels mismatch ({:.4} %), worst channel Δ {worst}",
        100.0 * bad as f64 / total as f64
    );
    if bad * 1000 > total || worst > 48 {
        let dir = target_dir().join("render-diff");
        save_png(&dir.join(format!("{case}_actual.png")), img);
        save_png(&dir.join(format!("{case}_diff.png")), &diff);
        panic!(
            "golden {case} fails: {bad} mismatching pixels, worst Δ {worst}; see {}",
            dir.display()
        );
    }
}

/// Done-when 3: a WARP golden image of R2 (fine grid, studio lighting, gradient background,
/// 4× MSAA) composited by the S10 renderer through the scene's external layer source.
#[test]
fn gpu_golden_raymarch_r2() {
    let Some(gpu) = gpu() else { return };
    let g = r2(0.8);
    let src = source(&gpu, &g, Level::Fine);
    let mut r = renderer(&gpu, 4);
    r.scene_mut()
        .set_external_source(Some(src.clone() as Arc<dyn amg_render::ExternalLayerSource>));
    let v = view(
        &mut r,
        iso_camera(190.0),
        [480, 270],
        ViewStyle::default().background,
    );
    let img = capture(&mut r, v);
    assert!(src.frames() >= 1, "the source drew the view");
    compare_golden("raymarch_r2", &img, &gpu);
    // R2's skin hides its lattice: an open gyroid lattice covers the march inside the solid.
    let src = source(&gpu, &open_lattice(), Level::Fine);
    r.scene_mut()
        .set_external_source(Some(src as Arc<dyn amg_render::ExternalLayerSource>));
    r.view_mut(v).unwrap().camera = iso_camera(80.0);
    let img = capture(&mut r, v);
    compare_golden("raymarch_gyroid", &img, &gpu);
}

/// Coverage mask of an image over a solid `BG` background.
fn coverage(img: &RgbaImage) -> Vec<bool> {
    let bg = img.pixels[..4].to_vec();
    img.pixels
        .chunks_exact(4)
        .map(|p| p != bg.as_slice())
        .collect()
}

/// Draws `g`'s IMP-04 mesh (on the preview grid's lattice) and its ray march with the same
/// camera; returns (pixels that differ, pixels covered by either, total).
fn silhouette_diff(
    gpu: &Arc<Gpu>,
    g: &SdfGraph,
    camera: Camera,
    size: [u32; 2],
) -> (usize, usize, usize) {
    let cells = preview_cells(g.bounds()).unwrap();
    let req = preview_request(g.bounds(), cells.coarse);
    let opts = MeshOpts {
        bounds: Some(req.bounds),
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(cells.coarse)
    };
    let t = Instant::now();
    let (mesh, report) = to_mesh(g, &opts, None, &JobCtx::detached()).unwrap();
    eprintln!(
        "mesh at {:.3} mm: {} triangles in {:.1} s",
        cells.coarse,
        report.triangles,
        t.elapsed().as_secs_f64()
    );
    let b = mesh.render_buffers(Point3::ZERO, false);
    let data = MeshData {
        origin: b.origin,
        positions: b.positions,
        normals: b.normals,
        indices: b.indices,
        closed: true,
    };
    let bg = Background::Solid(BG);
    // The mesh, drawn by S10 (1 sample, no FXAA, no silhouette lines).
    let mut r = renderer(gpu, 1);
    let key = r
        .scene_mut()
        .insert_mesh(upload_mesh(gpu, &data, &JobCtx::detached()).unwrap());
    r.scene_mut()
        .add_instance(Instance::new(key, Transform::IDENTITY));
    let v = view(&mut r, camera, size, bg);
    let mesh_img = capture(&mut r, v);
    // The ray march of the same grid, composited by S10.
    let m = Arc::new(RayMarcher::new(gpu).unwrap());
    let bricks = sample(g, &req, Backend::Cpu, None, &JobCtx::detached()).unwrap();
    let vol = m
        .upload(gpu, &bricks, Transform::IDENTITY, [0.6, 0.6, 0.6, 1.0])
        .unwrap();
    let src = Arc::new(PreviewSource::new(m));
    src.set_volumes(vec![vol]);
    let mut r = renderer(gpu, 1);
    r.scene_mut()
        .set_external_source(Some(src as Arc<dyn amg_render::ExternalLayerSource>));
    let v = view(&mut r, camera, size, bg);
    let march_img = capture(&mut r, v);
    let (a, b) = (coverage(&mesh_img), coverage(&march_img));
    let differ = a.iter().zip(&b).filter(|(x, y)| x != y).count();
    let either = a.iter().zip(&b).filter(|(x, y)| **x || **y).count();
    (differ, either, a.len())
}

/// Done-when 4: silhouettes of the ray march and of the IMP-04 mesh drawn by S10 differ in
/// ≤ 0.5 % of the pixels (R2; an open gyroid lattice is reported as well).
#[test]
fn gpu_raymarch_silhouettes_match_the_mesh() {
    let Some(gpu) = gpu() else { return };
    let size = if is_warp(&gpu) {
        [480, 270]
    } else {
        [960, 540]
    };
    let (d, e, n) = silhouette_diff(&gpu, &r2(0.8), iso_camera(190.0), size);
    let pct = 100.0 * d as f64 / n as f64;
    eprintln!(
        "R2 silhouettes {}x{}: {d} differing pixels = {pct:.3} % of the image ({:.3} % of the \
         {e} covered)",
        size[0],
        size[1],
        100.0 * d as f64 / e as f64
    );
    assert!(pct <= 0.5, "{pct:.3} %");
    let (d, e, n) = silhouette_diff(&gpu, &open_lattice(), iso_camera(80.0), size);
    eprintln!(
        "open gyroid lattice silhouettes: {d} differing pixels = {:.3} % of the image ({:.3} % \
         of the {e} covered)",
        100.0 * d as f64 / n as f64,
        100.0 * d as f64 / e as f64
    );
    assert!(100.0 * d as f64 / n as f64 <= 2.0);
}

/// Done-when 2 and 5: rebuilds are jobs (coarse, then fine; latest wins) and `sync` on the UI
/// thread stays cheap; the coarse rebuild after a parameter edit is reported and asserted
/// < 300 ms under `AMG_STRICT_TIMING=1`.
#[test]
fn gpu_rebuilds_are_jobs_and_never_block_the_ui_thread() {
    let Some(gpu) = gpu() else { return };
    amg_jobs::mark_ui_thread();
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let mut p = RayMarchPreview::new();
    let body = BodyId {
        origin: FeatureId(1),
        slot: 0,
    };
    let pb = |g: SdfGraph| PreviewBody {
        id: body,
        graph: Arc::new(g),
        instances: vec![Transform::IDENTITY],
    };
    let slowest = std::cell::Cell::new(Duration::ZERO);
    let frame = |p: &mut RayMarchPreview, bodies: &[PreviewBody]| {
        let t = Instant::now();
        let s = p.sync(bodies, Some(Arc::clone(&gpu)), &jobs);
        slowest.set(slowest.get().max(t.elapsed()));
        s
    };
    // The pipelines are created on a job: meshes are used until then.
    let bodies = [pb(r2(0.8))];
    assert!(frame(&mut p, &bodies).is_none());
    assert!(!raymarch_live() || p.source().is_some());
    let start = Instant::now();
    let mut saw_job = false;
    while p.shown_level(body) != Some(Level::Fine) {
        frame(&mut p, &bodies);
        saw_job |= jobs
            .jobs()
            .iter()
            .any(|j| j.label == COARSE_LABEL || j.label == FINE_LABEL);
        assert!(start.elapsed() < Duration::from_secs(120), "preview hangs");
        std::thread::sleep(Duration::from_millis(4));
    }
    assert!(raymarch_live());
    assert!(saw_job, "the status bar lists the preview jobs");
    let first = p.stats();
    eprintln!("first build: {first:?}");
    // Parameter edits: each new graph shows its coarse grid first; an edit during the fine
    // build cancels it (latest wins).
    let mut coarse = Vec::new();
    for wall in [0.9, 1.0, 1.1] {
        let bodies = [pb(r2(wall))];
        let before = p.stats().coarse_shown;
        let start = Instant::now();
        while p.stats().coarse_shown == before {
            frame(&mut p, &bodies);
            assert!(start.elapsed() < Duration::from_secs(60), "coarse hangs");
            std::thread::sleep(Duration::from_millis(2));
        }
        coarse.push(p.stats().last_coarse.unwrap());
        assert_eq!(p.shown_level(body), Some(Level::Coarse));
        let s = p.source().unwrap();
        assert_eq!(s.volumes().len(), 1);
    }
    let st = p.stats();
    eprintln!(
        "edits: coarse rebuilds {coarse:?}, superseded {}, slowest sync on the UI thread {:?}",
        st.superseded,
        slowest.get()
    );
    assert!(
        st.superseded >= 2,
        "fine builds of older edits were cancelled"
    );
    assert!(
        slowest.get() < Duration::from_millis(16),
        "UI thread {:?}",
        slowest.get()
    );
    if strict_timing() {
        let worst = coarse.iter().max().unwrap();
        assert!(
            *worst < Duration::from_millis(300),
            "coarse rebuild {worst:?}"
        );
    }
    // Removing the body clears the layer and cancels its job.
    assert!(frame(&mut p, &[]).is_none());
    assert!(!p.busy());
}

/// The copied lighting equals S10's CPU reference (drift check for the duplicated constants).
#[test]
fn lighting_matches_the_s10_reference() {
    let mut seed = 7u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        ((seed >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
    };
    let mut worst = 0.0f32;
    for (l, pl) in [
        (Lighting::Studio, PreviewLighting::Studio),
        (Lighting::Matcap, PreviewLighting::Matcap),
        (Lighting::Flat, PreviewLighting::Flat),
    ] {
        for _ in 0..2000 {
            let n = Vec3::new(
                f64::from(rnd()),
                f64::from(rnd()),
                f64::from(rnd()).abs() + 0.05,
            )
            .normalize()
            .as_vec3()
            .to_array();
            let v = Vec3::new(f64::from(rnd()) * 0.3, f64::from(rnd()) * 0.3, 1.0)
                .normalize()
                .as_vec3()
                .to_array();
            let up = Vec3::new(0.0, f64::from(rnd()), 1.0)
                .normalize()
                .as_vec3()
                .to_array();
            let base = [rnd().abs(), rnd().abs(), rnd().abs()];
            let (metallic, roughness) = (rnd().abs(), rnd().abs());
            let mat = Material {
                base_color: [base[0], base[1], base[2], 1.0],
                metallic,
                roughness,
                ..Material::default()
            };
            let want = amg_render::shade_reference(l, &mat, n, v, up);
            let got =
                amg_implicit::preview::shade_reference(pl, base, metallic, roughness, n, v, up);
            for k in 0..3 {
                worst = worst.max((want[k] - got[k]).abs() / want[k].abs().max(1.0));
            }
        }
    }
    eprintln!("lighting: worst relative difference {worst:.2e}");
    assert!(worst < 1e-4, "{worst}");
}

/// The S10 camera block reaches the ray march unchanged (S10 note §14 layout).
#[test]
fn camera_block_copies_the_s10_uniform() {
    let cam = iso_camera(150.0);
    let u = cam.uniform([640, 360], 0.5);
    let c = camera_block(&u);
    assert_eq!(c.view_rte, u.view_rte);
    assert_eq!(c.proj, u.proj);
    assert_eq!(c.inv_view_proj_rte, u.inv_view_proj_rte);
    assert_eq!(c.eye_hi, [u.eye_hi[0], u.eye_hi[1], u.eye_hi[2]]);
    assert_eq!(c.eye_lo, [u.eye_lo[0], u.eye_lo[1], u.eye_lo[2]]);
    assert_eq!(
        (c.size_px, c.pixel_size_at_1mm, c.ortho),
        (u.size_px, u.pixel_size_at_1mm, u.ortho)
    );
    assert!((c.eye() - cam.eye).length() < 1e-9);
}

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn sphere_feature(r: &str) -> FeatureBox {
    FeatureBox::new(ImplicitPrimitiveFeature::placed(
        PrimitiveParams::sphere(r),
        PlacementParams::at(["5 mm", "-3 mm", "2 mm"]),
    ))
}

/// The layer is registered; it picks dialog previews that differ from the committed bodies and
/// committed implicit bodies without a display mesh; without a GPU it draws nothing and the
/// meshes are used.
#[test]
fn layer_selects_previews_and_unmeshed_bodies_and_falls_back_without_a_gpu() {
    amg_features::implicit::link();
    let reg = amg_ui::UiRegistry::build();
    assert!(reg.doc_layers().iter().any(|d| d.id == "implicit.raymarch"));
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let mut doc = Document::new("imp05");
    let f = add(&mut doc, sphere_feature("10 mm"));
    let body = BodyId { origin: f, slot: 0 };
    doc.recompute_blocking(&jobs).unwrap();
    let mut scene = SceneAdapter::new(Box::new(CpuSceneBackend::new()), reg.tessellators());
    // Not meshed yet: the committed body is ray-marched, at its placement.
    let committed = Arc::clone(doc.evaluated());
    let w = wanted_bodies(&committed, None, &scene);
    assert_eq!(w.len(), 1);
    assert_eq!(w[0].id, body);
    assert_eq!(w[0].instances.len(), 1);
    assert!(matches!(
        committed.body(body).unwrap().geom,
        BodyGeom::Implicit(_)
    ));
    // Once its mesh is displayed, it is not.
    let events = doc.drain_events();
    scene.handle_events(&events, doc.design(), doc.evaluated(), &jobs);
    let start = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        assert!(start.elapsed() < Duration::from_secs(120));
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(scene.display_mesh(body).is_some());
    assert!(wanted_bodies(&committed, None, &scene).is_empty());
    // A preview with another radius differs from the committed body: it is ray-marched.
    let mut other = Document::new("imp05b");
    add(&mut other, sphere_feature("12 mm"));
    other.recompute_blocking(&jobs).unwrap();
    let preview = other.evaluated();
    let w = wanted_bodies(&committed, Some(preview), &scene);
    assert_eq!(w.len(), 1);
    assert_ne!(w[0].graph.hash(), {
        let BodyGeom::Implicit(g) = &committed.body(body).unwrap().geom else {
            unreachable!()
        };
        g.hash()
    });
    // The same evaluated state as preview: nothing differs.
    assert!(wanted_bodies(&committed, Some(&committed), &scene).is_empty());
    // No GPU (CPU scene backend): nothing to draw, meshes stay.
    let mut p = RayMarchPreview::new();
    assert!(p.sync(&w, scene.uploader().gpu(), &jobs).is_none());
    assert!(!raymarch_live());
    assert!(!p.busy());
    scene.set_external_source(None);
    let cpu = scene
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .unwrap();
    assert!(!cpu.has_external_source());
}
