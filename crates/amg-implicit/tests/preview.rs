//! IMP-05: the ray-march preview (`amg_implicit::preview`). GPU tests carry `gpu` in their
//! name (nextest's serial `gpu` group); without an adapter they skip, and under
//! `AMG_REQUIRE_GPU=1` they fail instead (CI runs them on WARP with `AMG_WGPU_BACKEND=warp`).
//!
//! The S08 Done-when items that need the S10 renderer (golden image, silhouettes against the
//! IMP-04 mesh, the scene wiring) are in `amg-ui/tests/implicit_raymarch.rs`.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Point3, Transform, Vec3};
use amg_implicit::preview::{
    CameraUniform, MarchOptions, PreviewLighting, PreviewTargets, preview_cells, preview_request,
    shade_reference,
};
use amg_implicit::{
    Backend, GraphBuilder, Node, PreviewVolume, Primitive, RayMarcher, SampleRequest, SdfGraph,
    Similarity, sample,
};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};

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

fn sphere_at(c: Point3, r: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r })).expect("sphere");
    let x = b
        .add(Node::Xform {
            child: s,
            xf: Similarity {
                rigid: Transform::from_translation(c),
                scale: 1.0,
            },
        })
        .expect("xform");
    b.finish(x).expect("bounded")
}

fn volume(m: &RayMarcher, g: &SdfGraph, cell: f64, xf: Transform) -> PreviewVolume {
    let req = SampleRequest {
        bounds: g.bounds().expanded(3.0 * cell),
        cell_size: cell,
        band: 2.0 * cell,
    };
    let bricks = sample(g, &req, Backend::Cpu, None, &JobCtx::detached()).expect("sample");
    m.upload(m.gpu(), &bricks, xf, [0.6, 0.62, 0.65, 1.0])
        .expect("upload")
}

/// Ray-marches `vols` and reads the layer back.
fn render(
    m: &RayMarcher,
    cam: &CameraUniform,
    vols: &[&PreviewVolume],
    size: [u32; 2],
    lighting: PreviewLighting,
) -> (Vec<[f32; 4]>, Vec<f32>) {
    let gpu = m.gpu();
    let t = PreviewTargets::new(gpu, size);
    let mut enc = gpu
        .device()
        .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    m.encode_with(
        &mut enc,
        cam,
        vols,
        &t.color_view,
        &t.depth_view,
        size,
        &MarchOptions {
            lighting,
            timestamps: None,
        },
    );
    gpu.queue().submit([enc.finish()]);
    t.read(gpu).expect("readback")
}

/// The f64 ray through the centre of pixel (x, y) of `CameraUniform::perspective`.
struct PerspectiveRays {
    fwd: Vec3,
    right: Vec3,
    up: Vec3,
    tan: f64,
    aspect: f64,
    size: [u32; 2],
    near: f64,
}

impl PerspectiveRays {
    fn new(eye: Point3, target: Point3, fov: f64, size: [u32; 2], near: f64) -> Self {
        let fwd = (target - eye).normalize();
        let right = fwd.cross(Vec3::Z).normalize();
        let up = right.cross(fwd);
        PerspectiveRays {
            fwd,
            right,
            up,
            tan: (fov * 0.5).tan(),
            aspect: f64::from(size[0]) / f64::from(size[1]),
            size,
            near,
        }
    }

    fn dir(&self, x: u32, y: u32) -> Vec3 {
        let nx = (f64::from(x) + 0.5) / f64::from(self.size[0]) * 2.0 - 1.0;
        let ny = 1.0 - (f64::from(y) + 0.5) / f64::from(self.size[1]) * 2.0;
        (self.fwd + self.right * (nx * self.tan * self.aspect) + self.up * (ny * self.tan))
            .normalize()
    }

    /// Distance along the ray of a reversed-Z depth.
    fn distance(&self, x: u32, y: u32, depth: f32) -> f64 {
        let z = self.near / f64::from(depth);
        z / self.dir(x, y).dot(self.fwd)
    }
}

fn ray_sphere(o: Point3, d: Vec3, c: Point3, r: f64) -> Option<f64> {
    let oc = o - c;
    let b = oc.dot(d);
    let disc = b * b - (oc.length_squared() - r * r);
    (disc >= 0.0).then(|| -b - disc.sqrt())
}

#[test]
fn gpu_raymarch_sphere_matches_the_analytic_hit_depth_and_shading() {
    let Some(gpu) = gpu() else { return };
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let (c, r) = (Point3::new(3.0, -2.0, 5.0), 10.0);
    let cell = 0.2;
    let vol = volume(&m, &sphere_at(c, r), cell, Transform::IDENTITY);
    let size = [320, 240];
    let (eye, fov, near) = (c + Vec3::new(40.0, -60.0, 30.0), 0.6, 0.1);
    let cam = CameraUniform::perspective(eye, c, Vec3::Z, fov, size, near);
    let rays = PerspectiveRays::new(eye, c, fov, size, near);
    let (color, depth) = render(&m, &cam, &[&vol], size, PreviewLighting::Studio);

    let hit = |x: u32, y: u32| ray_sphere(eye, rays.dir(x, y), c, r);
    let (mut covered, mut mismatched, mut off_edge) = (0usize, 0usize, 0usize);
    let (mut worst_t, mut worst_grazing, mut worst_c) = (0.0f64, 0.0f64, 0.0f32);
    let view_rot = amg_core::glam::Mat4::from_cols_array_2d(&cam.view_rte);
    for y in 0..size[1] {
        for x in 0..size[0] {
            let i = (y * size[0] + x) as usize;
            let want = hit(x, y);
            let got = depth[i] > 0.0;
            if want.is_some() {
                covered += 1;
            }
            if want.is_some() != got {
                mismatched += 1;
                // Only on the silhouette: some 4-neighbour disagrees analytically.
                let edge = [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)]
                    .iter()
                    .any(|(dx, dy)| {
                        let (nx, ny) = (x as i32 + dx, y as i32 + dy);
                        nx >= 0
                            && ny >= 0
                            && (nx as u32) < size[0]
                            && (ny as u32) < size[1]
                            && hit(nx as u32, ny as u32).is_some() != want.is_some()
                    });
                if !edge {
                    off_edge += 1;
                }
                continue;
            }
            let Some(t) = want else {
                assert_eq!(color[i], [0.0; 4], "empty pixels are transparent");
                continue;
            };
            let err = (rays.distance(x, y, depth[i]) - t).abs();
            let cos = -rays.dir(x, y).dot((eye + rays.dir(x, y) * t - c) / r);
            // Grazing rays turn a tiny value error into a long distance along the ray.
            if cos >= 0.3 {
                worst_t = worst_t.max(err);
            } else {
                worst_grazing = worst_grazing.max(err);
            }
            // Shading with the analytic normal (view space).
            let p = eye + rays.dir(x, y) * t;
            let n = ((p - c) / r).as_vec3();
            let nv = view_rot * n.extend(0.0);
            let pv = view_rot * (p - eye).as_vec3().extend(1.0);
            let v = (-pv.truncate()).normalize();
            let up = (view_rot * amg_core::glam::Vec4::Z).truncate();
            let want_rgb = shade_reference(
                PreviewLighting::Studio,
                [0.6, 0.62, 0.65],
                0.0,
                0.5,
                nv.truncate().normalize().to_array(),
                v.to_array(),
                up.to_array(),
            );
            for k in 0..3 {
                worst_c = worst_c.max((color[i][k] - want_rgb[k]).abs());
            }
            assert_eq!(color[i][3], 1.0);
        }
    }
    eprintln!(
        "sphere: {covered} covered px, {mismatched} coverage mismatches ({off_edge} off the \
         silhouette), worst |Δt| {worst_t:.2e} mm (cos ≥ 0.3; grazing \
         {worst_grazing:.2e}; cell {cell}), worst colour Δ {worst_c:.4}"
    );
    assert!(covered > 5_000);
    assert_eq!(off_edge, 0, "coverage differs only on the silhouette");
    assert!(mismatched * 100 <= covered, "{mismatched} of {covered}");
    assert!(worst_t <= 0.05 * cell, "depth error {worst_t} mm");
    assert!(
        worst_grazing <= 0.5 * cell,
        "grazing depth error {worst_grazing} mm"
    );
    assert!(worst_c <= 0.03, "shading error {worst_c}");
}

#[test]
fn gpu_raymarch_keeps_precision_far_from_the_origin() {
    let Some(gpu) = gpu() else { return };
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let (c, r) = (Point3::new(0.0, 0.0, 0.0), 2.0);
    let g = sphere_at(c, r);
    let near_vol = volume(&m, &g, 0.05, Transform::IDENTITY);
    let shift = Vec3::new(1.0e5, -2.0e5, 3.0e4);
    let far_vol = volume(&m, &g, 0.05, Transform::from_translation(shift));
    let size = [160, 120];
    let off = Vec3::new(6.0, -7.0, 4.0);
    let cam_near = CameraUniform::perspective(c + off, c, Vec3::Z, 0.5, size, 0.01);
    let cam_far = CameraUniform::perspective(c + shift + off, c + shift, Vec3::Z, 0.5, size, 0.01);
    let (_, d0) = render(&m, &cam_near, &[&near_vol], size, PreviewLighting::Studio);
    let (_, d1) = render(&m, &cam_far, &[&far_vol], size, PreviewLighting::Studio);
    let mut coverage_diff = 0;
    let mut worst = 0.0f32;
    for (a, b) in d0.iter().zip(&d1) {
        if (*a > 0.0) != (*b > 0.0) {
            coverage_diff += 1;
        } else if *a > 0.0 {
            worst = worst.max((a - b).abs() / a);
        }
    }
    eprintln!(
        "far origin: {coverage_diff} coverage differences, worst relative depth Δ {worst:.2e}"
    );
    assert!(coverage_diff <= 4, "{coverage_diff}");
    assert!(worst < 1e-3, "{worst}");
}

#[test]
fn gpu_raymarch_composites_volumes_by_depth_and_clears_without_any() {
    let Some(gpu) = gpu() else { return };
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let a = volume(&m, &sphere_at(Point3::ZERO, 5.0), 0.1, Transform::IDENTITY);
    let mut b = volume(&m, &sphere_at(Point3::ZERO, 4.0), 0.1, Transform::IDENTITY);
    b.set_world_from_volume(Transform::from_translation(Vec3::new(4.0, -3.0, 2.0)));
    b.set_color([0.9, 0.2, 0.1, 1.0]);
    let size = [200, 150];
    let cam = CameraUniform::perspective(
        Point3::new(30.0, -40.0, 20.0),
        Point3::ZERO,
        Vec3::Z,
        0.6,
        size,
        0.1,
    );
    let (_, da) = render(&m, &cam, &[&a], size, PreviewLighting::Flat);
    let (_, db) = render(&m, &cam, &[&b], size, PreviewLighting::Flat);
    let (cab, dab) = render(&m, &cam, &[&a, &b], size, PreviewLighting::Flat);
    let (_, dba) = render(&m, &cam, &[&b, &a], size, PreviewLighting::Flat);
    let mut both = 0;
    for i in 0..da.len() {
        assert_eq!(dab[i], da[i].max(db[i]), "pixel {i}: nearest wins");
        assert_eq!(dab[i], dba[i], "order independent");
        if da[i] > 0.0 && db[i] > 0.0 {
            both += 1;
        }
        // Where b is in front its colour (red) is shown.
        if db[i] > da[i] {
            assert!(cab[i][0] > cab[i][2], "pixel {i}: {:?}", cab[i]);
        }
    }
    assert!(both > 1000, "the spheres overlap on screen ({both} px)");
    let (c0, d0) = render(&m, &cam, &[], size, PreviewLighting::Flat);
    assert!(d0.iter().all(|d| *d == 0.0) && c0.iter().all(|c| *c == [0.0; 4]));
}

#[test]
fn gpu_raymarch_orthographic_and_inside_views() {
    let Some(gpu) = gpu() else { return };
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let r = 8.0;
    let vol = volume(&m, &sphere_at(Point3::ZERO, r), 0.2, Transform::IDENTITY);
    let size = [200, 200];
    // Orthographic, 40 mm tall: the disc has radius r / 40 * 200 = 40 px.
    let cam = CameraUniform::orthographic(
        Point3::new(0.0, -100.0, 0.0),
        Point3::ZERO,
        Vec3::Z,
        40.0,
        size,
        1.0,
        300.0,
    );
    let (_, d) = render(&m, &cam, &[&vol], size, PreviewLighting::Matcap);
    let covered = d.iter().filter(|v| **v > 0.0).count() as f64;
    let disc = std::f64::consts::PI * 40.0 * 40.0;
    eprintln!("ortho disc: {covered} px, analytic {disc:.0}");
    assert!((covered - disc).abs() / disc < 0.02, "{covered} vs {disc}");
    // The front of the sphere is at y = -8: view depth 92 mm.
    let centre = d[(100 * 200 + 100) as usize];
    let z = 300.0 - f64::from(centre) * (300.0 - 1.0);
    assert!((z - 92.0).abs() < 0.05, "front at {z} mm");
    // A camera inside the solid sees it at the near plane everywhere.
    let inside = CameraUniform::perspective(
        Point3::new(1.0, 0.5, 0.0),
        Point3::new(5.0, 0.0, 0.0),
        Vec3::Z,
        0.8,
        [64, 48],
        0.05,
    );
    let (_, d) = render(&m, &inside, &[&vol], [64, 48], PreviewLighting::Studio);
    assert!(
        d.iter().all(|v| *v > 0.99),
        "inside: hits at the near plane"
    );
}

/// The R2 preview grids (S08 Performance targets): cells, bricks, build times; the coarse
/// rebuild budget (< 300 ms) is asserted under `AMG_STRICT_TIMING=1` (release; CPU sampling,
/// since lattice ops have no GPU path).
#[test]
fn gpu_r2_preview_grids_build_within_the_coarse_budget() {
    let Some(gpu) = gpu() else { return };
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let g = common::r2_lattice_bracket(1.0);
    let cells = preview_cells(g.bounds()).expect("bounded");
    let ctx = JobCtx::detached();
    // Warm the rayon pool and the graph's lowering.
    let _ = sample(
        &g,
        &preview_request(g.bounds(), 4.0),
        Backend::Auto,
        None,
        &ctx,
    );
    let mut coarse_ms = Vec::new();
    for wall in [0.8, 0.9, 1.0] {
        // A parameter edit: a new graph with another wall thickness.
        let g = r2_with_wall(wall);
        let t = Instant::now();
        let bricks = sample(
            &g,
            &preview_request(g.bounds(), cells.coarse),
            Backend::Auto,
            None,
            &ctx,
        )
        .expect("coarse");
        let vol = m
            .upload(&gpu, &bricks, Transform::IDENTITY, [0.6, 0.6, 0.6, 1.0])
            .expect("upload");
        let ms = t.elapsed().as_secs_f64() * 1e3;
        eprintln!(
            "R2 coarse (wall {wall}): cell {:.3} mm, {} bricks, {:.1} MB GPU, {ms:.0} ms",
            cells.coarse,
            vol.brick_count(),
            vol.gpu_bytes() as f64 / 1e6
        );
        coarse_ms.push(ms);
    }
    let t = Instant::now();
    let bricks = sample(
        &g,
        &preview_request(g.bounds(), cells.fine),
        Backend::Auto,
        None,
        &ctx,
    )
    .expect("fine");
    let vol = m
        .upload(&gpu, &bricks, Transform::IDENTITY, [0.6, 0.6, 0.6, 1.0])
        .expect("upload");
    eprintln!(
        "R2 fine: cell {:.3} mm, {} bricks, {:.1} MB GPU, {:.0} ms",
        cells.fine,
        vol.brick_count(),
        vol.gpu_bytes() as f64 / 1e6,
        t.elapsed().as_secs_f64() * 1e3
    );
    let best = coarse_ms.iter().copied().fold(f64::INFINITY, f64::min);
    if strict_timing() {
        let worst = coarse_ms.iter().copied().fold(0.0, f64::max);
        assert!(
            worst < 300.0,
            "coarse rebuild {worst:.0} ms (budget 300 ms)"
        );
    }
    assert!(best.is_finite());
}

fn r2_with_wall(wall: f64) -> SdfGraph {
    use amg_implicit::{LatticeNode, Scalar, Skin, TpmsKind, TpmsMode};
    let mut b = GraphBuilder::new();
    let body = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::new(50.0, 30.0, 20.0),
            corner_r: 5.0,
        }))
        .expect("box");
    let lat = b
        .add(Node::Lattice(LatticeNode::tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            8.0,
            Scalar::Const(wall),
        )))
        .expect("gyroid");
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
        .expect("in body");
    b.finish(root).expect("bounded")
}

/// R2 at 1920 × 1080 on the fine grid: GPU time of the ray-march passes from timestamp
/// queries over an orbit of 60 frames (S08 budget ≤ 8 ms on the reference machine; asserted
/// under `AMG_STRICT_TIMING=1` on a non-WARP adapter). `cargo bench --bench raymarch` gives
/// the same measurement with criterion's wall clock.
#[test]
fn gpu_r2_raymarch_1080p_gpu_time() {
    let Some(gpu) = gpu() else { return };
    if !gpu.has(wgpu::Features::TIMESTAMP_QUERY) {
        eprintln!("no TIMESTAMP_QUERY: skipped");
        return;
    }
    let m = RayMarcher::new(&gpu).expect("pipelines");
    let g = common::r2_lattice_bracket(1.0);
    let cells = preview_cells(g.bounds()).expect("bounded");
    let ctx = JobCtx::detached();
    let bricks = sample(
        &g,
        &preview_request(g.bounds(), cells.fine),
        Backend::Auto,
        None,
        &ctx,
    )
    .expect("fine");
    let vol = m
        .upload(&gpu, &bricks, Transform::IDENTITY, [0.6, 0.6, 0.6, 1.0])
        .expect("upload");
    let warp = gpu.info().name.contains("Basic Render");
    let (size, frames) = if warp {
        ([480, 270], 4)
    } else {
        ([1920, 1080], 60)
    };
    let times = common::time_raymarch(&gpu, &m, &[&vol], size, frames);
    let mut sorted = times.clone();
    sorted.sort_by(f64::total_cmp);
    let p50 = sorted[sorted.len() / 2];
    let max = sorted[sorted.len() - 1];
    eprintln!(
        "R2 ray march {}x{}, fine cell {:.3} mm, {} bricks: GPU p50 {p50:.2} ms, max {max:.2} ms",
        size[0],
        size[1],
        cells.fine,
        vol.brick_count()
    );
    if strict_timing() && !warp {
        assert!(max <= 8.0, "GPU time {max:.2} ms (budget 8 ms)");
    }
}
