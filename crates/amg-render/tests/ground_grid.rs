//! RND-17 ground grid (spec S10): depth behaviour, picking, line spacing at three zoom levels
//! and overlays over it. Headless GPU tests: they skip without an adapter and fail under
//! `AMG_REQUIRE_GPU=1` (CI runs them on WARP).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Dir3, Point3, Transform};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::{
    Background, Camera, DepthMode, Instance, Lighting, LineStyle, MeshData, PickId, PickRequest,
    PickResult, Projection, Renderer, RendererConfig, RgbaImage, ViewId, ViewStyle, VisualStyle,
    ground_grid_spacing, upload_mesh,
};

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let mut cfg = GpuConfig::from_env();
    cfg.optional_features |= amg_render::OPTIONAL_FEATURES;
    let gpu = Gpu::new_blocking(&cfg).expect("adapter probed, device opens");
    let info = gpu.info();
    eprintln!("adapter: {} ({:?})", info.name, info.backend);
    Some(gpu)
}

fn renderer(gpu: &Arc<Gpu>, samples: u32) -> Renderer {
    Renderer::new(
        Arc::clone(gpu),
        &RendererConfig {
            msaa_samples: samples,
            ..Default::default()
        },
    )
    .unwrap()
}

/// A view with a black background and white grid lines.
fn add_view(r: &mut Renderer, camera: Camera, size: [u32; 2]) -> ViewId {
    let view = r.create_view(size);
    let v = r.view_mut(view).unwrap();
    v.camera = camera;
    v.style = ViewStyle {
        background: Background::Solid([0.0, 0.0, 0.0]),
        lighting: Lighting::Flat,
        visual: VisualStyle::Shaded,
        ground_grid_color: [1.0, 1.0, 1.0],
        ..Default::default()
    };
    view
}

fn capture_with_grid(r: &mut Renderer, view: ViewId, grid: bool) -> RgbaImage {
    r.view_mut(view).unwrap().style.ground_grid = grid;
    assert!(r.prepare_view(view), "pipeline variants did not finish");
    r.capture(view).unwrap().wait().unwrap()
}

/// A red horizontal square of side `2 h` at height `z`.
fn add_floor(r: &mut Renderer, gpu: &Gpu, z: f64, h: f64, pick: u32) {
    let p = |x: f64, y: f64| [x as f32, y as f32, 0.0];
    let data = MeshData {
        origin: Point3::new(0.0, 0.0, z),
        positions: vec![p(-h, -h), p(h, -h), p(h, h), p(-h, h)],
        normals: Vec::new(),
        indices: vec![0, 1, 2, 0, 2, 3],
        closed: false,
    };
    let mesh = upload_mesh(gpu, &data, &JobCtx::detached()).unwrap();
    let key = r.scene_mut().insert_mesh(mesh);
    let mut inst = Instance::new(key, Transform::IDENTITY);
    inst.material.base_color = [0.8, 0.05, 0.05, 1.0];
    inst.pick = PickId(pick);
    r.scene_mut().add_instance(inst);
}

/// An oblique camera 35° above the plane.
fn oblique(ortho: bool) -> Camera {
    Camera {
        eye: Point3::new(60.0, -90.0, 75.0),
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: if ortho {
            Projection::Orthographic { height: 90.0 }
        } else {
            Projection::Perspective { fov_y: 0.7 }
        },
    }
}

/// The pixels whose whole 5x5 neighbourhood is red in `img` (inside the floor, away from its
/// antialiased border).
fn red_interior(img: &RgbaImage) -> Vec<(u32, u32)> {
    let [w, h] = img.size;
    let red = |x: u32, y: u32| {
        let p = img.pixel(x, y);
        p[0] > 40 && p[0] > p[1].saturating_mul(2)
    };
    let mut out = Vec::new();
    for y in 2..h - 2 {
        for x in 2..w - 2 {
            if (y - 2..=y + 2).all(|v| (x - 2..=x + 2).all(|u| red(u, v))) {
                out.push((x, y));
            }
        }
    }
    out
}

fn changed(a: &RgbaImage, b: &RgbaImage, pixels: &[(u32, u32)]) -> usize {
    pixels
        .iter()
        .filter(|&&(x, y)| a.pixel(x, y) != b.pixel(x, y))
        .count()
}

fn all_pixels(size: [u32; 2]) -> Vec<(u32, u32)> {
    (0..size[1])
        .flat_map(|y| (0..size[0]).map(move |x| (x, y)))
        .collect()
}

/// Done-when 1: the grid is off unless asked for, shows in an empty scene, and geometry in front
/// of it or on it hides it, while geometry below the plane is crossed by its lines. Perspective
/// and orthographic (whose clip range is fitted to the geometry), 1x and 4x MSAA.
#[test]
fn gpu_ground_grid_shows_and_lies_behind_geometry() {
    let Some(gpu) = gpu() else { return };
    assert!(!ViewStyle::default().ground_grid, "off for headless users");
    let size = [320, 240];
    for samples in [1, 4] {
        for ortho in [false, true] {
            let case = format!("{samples}x, ortho {ortho}");
            // Empty scene.
            let mut r = renderer(&gpu, samples);
            let view = add_view(&mut r, oblique(ortho), size);
            let off = capture_with_grid(&mut r, view, false);
            let on = capture_with_grid(&mut r, view, true);
            let lit = changed(&off, &on, &all_pixels(size));
            assert!(lit > 2000, "{case}: {lit} grid pixels in an empty scene");

            // Above the plane (in front), on it (coplanar) and below it.
            for (z, hidden) in [(8.0, true), (0.0, true), (-8.0, false)] {
                let mut r = renderer(&gpu, samples);
                add_floor(&mut r, &gpu, z, 15.0, 1);
                let view = add_view(&mut r, oblique(ortho), size);
                let off = capture_with_grid(&mut r, view, false);
                let on = capture_with_grid(&mut r, view, true);
                let inside = red_interior(&off);
                assert!(inside.len() > 1500, "{case} z {z}: {}", inside.len());
                let crossed = changed(&off, &on, &inside);
                if hidden {
                    assert_eq!(crossed, 0, "{case} z {z}: grid over the geometry");
                } else {
                    assert!(crossed > 100, "{case} z {z}: {crossed} grid pixels over");
                }
                // The grid is still there around the body, also far outside its bounds (the
                // orthographic clip range does not cut it).
                let corner: Vec<_> = all_pixels(size)
                    .into_iter()
                    .filter(|&(x, y)| x < 60 && y > 180)
                    .collect();
                let around = changed(&off, &on, &corner);
                assert!(
                    around > 50,
                    "{case} z {z}: {around} grid pixels in a corner"
                );
            }
        }
    }
}

/// Done-when 1: the grid takes no picks (point picks with every filter on grid pixels find
/// nothing), and picking geometry through the same view is unchanged.
#[test]
fn gpu_ground_grid_is_never_picked() {
    let Some(gpu) = gpu() else { return };
    let size = [320, 240];
    let mut r = renderer(&gpu, 4);
    add_floor(&mut r, &gpu, 8.0, 10.0, 7);
    let view = add_view(&mut r, oblique(false), size);
    let off = capture_with_grid(&mut r, view, false);
    let on = capture_with_grid(&mut r, view, true);
    // The strongest grid pixels away from the body.
    let mut grid: Vec<(u32, u32)> = all_pixels(size)
        .into_iter()
        .filter(|&(x, y)| x < 80 && off.pixel(x, y) != on.pixel(x, y))
        .collect();
    grid.sort_by_key(|&(x, y)| std::cmp::Reverse(on.pixel(x, y)[0]));
    assert!(grid.len() >= 20);
    for &(x, y) in &grid[..20] {
        let hits = pick(&mut r, view, [x as f32 + 0.5, y as f32 + 0.5]);
        assert!(hits.is_empty(), "grid pixel ({x}, {y}): {hits:?}");
    }
    let centre = oblique(false)
        .project(Point3::new(0.0, 0.0, 8.0), size)
        .unwrap();
    let hits = pick(&mut r, view, [centre[0] as f32, centre[1] as f32]);
    assert_eq!(hits.first().map(|h| h.pick), Some(PickId(7)), "{hits:?}");
}

fn pick(r: &mut Renderer, view: ViewId, px: [f32; 2]) -> Vec<amg_render::PickHit> {
    let ticket = r.request_pick(view, PickRequest::point(px));
    let mut got: HashMap<_, _> = HashMap::new();
    for _ in 0..3 {
        r.capture(view).unwrap().wait().unwrap();
        got.extend(r.poll_picks());
        if got.contains_key(&ticket) {
            break;
        }
    }
    match got.remove(&ticket).expect("answered").unwrap() {
        PickResult::Point(h) => h,
        PickResult::Rect(_) => panic!("point result"),
    }
}

/// Columns of the lit lines along row `y` with at least `min` brightness.
fn line_columns(img: &RgbaImage, y: u32, min: u8) -> Vec<u32> {
    (0..img.size[0])
        .filter(|&x| img.pixel(x, y)[0] >= min)
        .collect()
}

fn gaps(columns: &[u32]) -> Vec<u32> {
    columns.windows(2).map(|w| w[1] - w[0]).collect()
}

/// Done-when 2: at three zoom levels the major lines are 1, 10 and 100 mm apart (minor lines a
/// tenth of that), measured in the pixels of a top view.
#[test]
fn gpu_ground_grid_spacing_adapts_at_three_zoom_levels() {
    let Some(gpu) = gpu() else { return };
    let size = [400u32, 400];
    for samples in [1, 4] {
        for (mm_per_px, major_mm) in [(0.01, 1.0), (0.1, 10.0), (1.0, 100.0)] {
            // Half a pixel off, so the lines run through pixel centres.
            let half = 0.5 * mm_per_px;
            let target = Point3::new(half, half, 0.0);
            let camera = Camera {
                eye: target + Point3::new(0.0, 0.0, 1000.0 * mm_per_px),
                target,
                up: Dir3::Y,
                projection: Projection::Orthographic {
                    height: mm_per_px * f64::from(size[1]),
                },
            };
            let spacing = ground_grid_spacing(camera.pixel_size_at(camera.target, size));
            assert!((spacing.major_mm / major_mm - 1.0).abs() < 1e-9);
            let mut r = renderer(&gpu, samples);
            let view = add_view(&mut r, camera, size);
            let img = capture_with_grid(&mut r, view, true);
            // A row between two horizontal minor lines (world y = 0 is on row 200).
            let row = 205;
            let (major_px, minor_px) = (
                (spacing.major_mm / mm_per_px).round() as u32,
                (spacing.minor_mm / mm_per_px).round() as u32,
            );
            assert_eq!((major_px, minor_px), (100, 10));
            let minor = line_columns(&img, row, 60);
            let brightest = img.pixel(minor.iter().copied().next().unwrap(), row)[0]
                .max(minor.iter().map(|&x| img.pixel(x, row)[0]).max().unwrap());
            // Major lines are clearly brighter than minor ones.
            let major = line_columns(&img, row, brightest - 20);
            eprintln!(
                "{samples}x, {mm_per_px} mm/px: major lines every {:?} px ({major_mm} mm), all \
                 lines every {:?} px",
                gaps(&major),
                gaps(&minor).first()
            );
            assert_eq!(major.len(), 4, "{major:?}");
            assert!(gaps(&major).iter().all(|&g| g == major_px), "{major:?}");
            assert_eq!(minor.len(), 40, "{minor:?}");
            assert!(gaps(&minor).iter().all(|&g| g == minor_px), "{minor:?}");
            // World x = 0 carries a major line (column 199 after the half-pixel offset).
            assert!(major.contains(&199), "{major:?}");
        }
    }
}

/// Overlay items on the plane (the origin axes of CON-05) are drawn over the grid lines.
#[test]
fn gpu_overlays_are_drawn_over_the_ground_grid() {
    let Some(gpu) = gpu() else { return };
    let size = [400u32, 400];
    let mut r = renderer(&gpu, 4);
    let camera = Camera {
        eye: Point3::new(0.05, 0.05, 100.0),
        target: Point3::new(0.05, 0.05, 0.0),
        up: Dir3::Y,
        projection: Projection::Orthographic { height: 40.0 },
    };
    let view = add_view(&mut r, camera, size);
    // A green axis along world X, on the plane, depth tested like the origin overlays.
    r.scene_mut().begin_overlays().polyline(
        &[Point3::new(-30.0, 0.0, 0.0), Point3::new(30.0, 0.0, 0.0)],
        LineStyle {
            width_px: 3.0,
            color: [0.0, 1.0, 0.0, 1.0],
            dash: None,
            depth: DepthMode::Test,
        },
        None,
    );
    let img = capture_with_grid(&mut r, view, true);
    // World y = 0 is on row 200; the grid line there would be white.
    for x in 0..size[0] {
        let p = img.pixel(x, 200);
        assert!(p[1] > 240 && p[0] < 15 && p[2] < 15, "column {x}: {p:?}");
    }
}
