//! RND-05 GPU tests: weighted blended order-independent transparency, per-instance opacity, the
//! ghost layer and the x-ray style (S10 RND-05 Done-when 1-4). Named `gpu_*` (nextest
//! test-group `gpu`, serial); they skip without an adapter and fail under `AMG_REQUIRE_GPU=1`
//! (CI runs them on WARP).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::{
    Background, Camera, EdgeData, GHOST_ALPHA, HighlightItem, HighlightLayer, Instance,
    InstanceKey, Layer, Lighting, LineStyle, MeshData, PickRequest, PickResult, Polyline,
    Projection, Range32, Renderer, RendererConfig, RgbaImage, SubKind, ViewId, ViewStyle,
    VisualStyle, upload_edges, upload_mesh,
};

const BG: [f32; 3] = [0.05, 0.05, 0.05];
const SIZE: [u32; 2] = [256, 256];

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

fn style() -> ViewStyle {
    ViewStyle {
        background: Background::Solid(BG),
        lighting: Lighting::Flat,
        visual: VisualStyle::Shaded,
        ..Default::default()
    }
}

/// Orthographic camera on −Y: view x = world X, view y = world Z.
fn front_ortho(height: f64) -> Camera {
    Camera {
        eye: Point3::new(0.0, -500.0, 0.0),
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: Projection::Orthographic { height },
    }
}

fn add_view(r: &mut Renderer, camera: Camera, style: ViewStyle) -> ViewId {
    let view = r.create_view(SIZE);
    let v = r.view_mut(view).unwrap();
    v.camera = camera;
    v.style = style;
    view
}

fn capture(r: &mut Renderer, view: ViewId) -> RgbaImage {
    assert!(r.prepare_view(view), "pipeline variants did not finish");
    r.capture(view).unwrap().wait().unwrap()
}

/// A square of half-size `h` in the XZ plane, facing −Y (towards the camera), centred on the
/// origin; open, so drawn double-sided.
fn quad(h: f32) -> MeshData {
    MeshData {
        positions: vec![[-h, 0.0, -h], [h, 0.0, -h], [h, 0.0, h], [-h, 0.0, h]],
        normals: vec![[0.0, -1.0, 0.0]; 4],
        indices: vec![0, 1, 2, 0, 2, 3],
        ..Default::default()
    }
}

/// A closed axis-aligned cube of half-size `h` (flat shaded: no normals).
fn cube(h: f32) -> MeshData {
    let p = |x: f32, y: f32, z: f32| [x * h, y * h, z * h];
    let positions = vec![
        p(-1.0, -1.0, -1.0),
        p(1.0, -1.0, -1.0),
        p(1.0, 1.0, -1.0),
        p(-1.0, 1.0, -1.0),
        p(-1.0, -1.0, 1.0),
        p(1.0, -1.0, 1.0),
        p(1.0, 1.0, 1.0),
        p(-1.0, 1.0, 1.0),
    ];
    // Counter-clockwise seen from outside.
    let indices = vec![
        0, 3, 2, 0, 2, 1, // -z
        4, 5, 6, 4, 6, 7, // +z
        0, 1, 5, 0, 5, 4, // -y
        3, 7, 6, 3, 6, 2, // +y
        0, 4, 7, 0, 7, 3, // -x
        1, 2, 6, 1, 6, 5, // +x
    ];
    MeshData {
        positions,
        indices,
        closed: true,
        ..Default::default()
    }
}

/// The 12 edges of [`cube`], edge `i` with id `i`.
fn cube_edges(h: f32) -> (EdgeData, Vec<[Point3; 2]>) {
    let mut data = EdgeData::default();
    let mut segs = Vec::new();
    let c = |x: f64, y: f64, z: f64| Point3::new(x, y, z) * f64::from(h);
    for a in 0..3 {
        for s in [[-1.0, -1.0], [-1.0, 1.0], [1.0, -1.0], [1.0, 1.0]] {
            let mut lo = [0.0; 3];
            let mut hi = [0.0; 3];
            let (b, d) = ((a + 1) % 3, (a + 2) % 3);
            lo[a] = -1.0;
            hi[a] = 1.0;
            lo[b] = s[0];
            hi[b] = s[0];
            lo[d] = s[1];
            hi[d] = s[1];
            let (p, q) = (c(lo[0], lo[1], lo[2]), c(hi[0], hi[1], hi[2]));
            data.polylines.push(Polyline {
                first: data.points.len() as u32,
                len: 2,
                id: segs.len() as u32,
                closed: false,
            });
            data.points.push(p.as_vec3().to_array());
            data.points.push(q.as_vec3().to_array());
            segs.push([p, q]);
        }
    }
    (data, segs)
}

fn srgb_to_linear(v: u8) -> f64 {
    let c = f64::from(v) / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(c: f64) -> f64 {
    let c = c.clamp(0.0, 1.0);
    255.0
        * if c <= 0.003_130_8 {
            12.92 * c
        } else {
            1.055 * c.powf(1.0 / 2.4) - 0.055
        }
}

/// `a·top + (1 − a)·under` blended in linear light, as sRGB 0-255 per channel.
fn over(top: [u8; 4], under: [u8; 4], a: f64) -> [f64; 3] {
    std::array::from_fn(|c| {
        linear_to_srgb(a * srgb_to_linear(top[c]) + (1.0 - a) * srgb_to_linear(under[c]))
    })
}

fn max_diff(a: &RgbaImage, b: &RgbaImage) -> u8 {
    a.pixels
        .iter()
        .zip(&b.pixels)
        .map(|(x, y)| x.abs_diff(*y))
        .max()
        .unwrap_or(0)
}

fn close(got: [u8; 4], want: [f64; 3], tol: f64) -> bool {
    (0..3).all(|c| (f64::from(got[c]) - want[c]).abs() <= tol)
}

fn pixel(img: &RgbaImage, p: [f64; 2]) -> [u8; 4] {
    img.pixel(p[0].floor() as u32, p[1].floor() as u32)
}

fn px(cam: &Camera, p: Point3) -> [f64; 2] {
    let q = cam.project(p, SIZE).unwrap();
    [q[0], q[1]]
}

fn instance(key: amg_render::MeshKey, t: Transform, rgba: [f32; 4]) -> Instance {
    let mut i = Instance::new(key, t);
    i.material.base_color = rgba;
    i
}

/// Done-when 1: three overlapping translucent quads, in all six submission orders, differ by at
/// most 2/255 per channel. The quads share one mesh and one bounding sphere (centred on the
/// origin, tilted against each other, so they interpenetrate and no sort could order them), so
/// they are drawn in insertion order (the draw plan breaks distance ties by slot).
#[test]
fn gpu_three_translucent_quads_in_all_six_orders_match() {
    let Some(gpu) = gpu() else { return };
    let tilts = [
        Transform::from_rotation_z(0.5),
        Transform::from_rotation_z(-0.5),
        Transform::from_rotation_x(0.5),
    ];
    let colours = [
        [0.9, 0.1, 0.1, 0.5],
        [0.1, 0.8, 0.2, 0.4],
        [0.1, 0.2, 0.9, 0.6],
    ];
    let orders = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    for samples in [1, 4] {
        let mut r = renderer(&gpu, samples);
        let mesh = upload_mesh(&gpu, &quad(40.0), &JobCtx::detached()).unwrap();
        let key = r.scene_mut().insert_mesh(mesh);
        let cam = front_ortho(120.0);
        let view = add_view(&mut r, cam, style());
        let mut images = Vec::new();
        for order in orders {
            let added: Vec<InstanceKey> = order
                .iter()
                .map(|&i| {
                    r.scene_mut()
                        .add_instance(instance(key, tilts[i], colours[i]))
                })
                .collect();
            let img = capture(&mut r, view);
            let stats = r.diagnostics(view).unwrap().frame;
            assert_eq!(
                stats.translucent, 3,
                "x{samples}: all three are translucent"
            );
            images.push(img);
            for k in added {
                r.scene_mut().remove_instance(k);
            }
        }
        // The scene is not trivial: the centre sees all three layers, away from the background.
        let centre = images[0].pixel(SIZE[0] / 2, SIZE[1] / 2);
        let bg = linear_to_srgb(f64::from(BG[0])).round() as u8;
        assert!(
            centre[..3].iter().any(|&c| c.abs_diff(bg) > 20),
            "{centre:?}"
        );
        let worst = images
            .iter()
            .map(|img| max_diff(&images[0], img))
            .max()
            .unwrap();
        eprintln!("x{samples}: worst channel difference over the six orders: {worst}/255");
        assert!(worst <= 2, "x{samples}: orders differ by {worst}/255");
    }
}

/// The composite: one translucent quad of opacity `a` over the background is `a·c + (1 − a)·bg`
/// in linear light (`c` the same quad drawn opaque), and two coincident layers of 0.5 cover
/// 0.75 of what is behind them (revealage is exact).
#[test]
fn gpu_translucent_quad_blends_over_the_background_by_its_opacity() {
    let Some(gpu) = gpu() else { return };
    for samples in [1, 4] {
        let mut r = renderer(&gpu, samples);
        let mesh = upload_mesh(&gpu, &quad(40.0), &JobCtx::detached()).unwrap();
        let key = r.scene_mut().insert_mesh(mesh);
        let view = add_view(&mut r, front_ortho(120.0), style());
        let rgb = [0.8, 0.5, 0.2];
        let k = r.scene_mut().add_instance(instance(
            key,
            Transform::IDENTITY,
            [rgb[0], rgb[1], rgb[2], 1.0],
        ));
        let opaque = capture(&mut r, view);
        let empty = {
            r.scene_mut().instance_mut(k).unwrap().visible = false;
            capture(&mut r, view)
        };
        r.scene_mut().instance_mut(k).unwrap().visible = true;
        let c = [SIZE[0] / 2, SIZE[1] / 2];
        let (top, bg) = (opaque.pixel(c[0], c[1]), empty.pixel(c[0], c[1]));
        for a in [0.25f32, 0.5, 0.8] {
            r.scene_mut().instance_mut(k).unwrap().material.base_color[3] = a;
            let img = capture(&mut r, view);
            let got = img.pixel(c[0], c[1]);
            let want = over(top, bg, f64::from(a));
            eprintln!("x{samples} a {a}: got {got:?}, want {want:?}");
            assert!(
                close(got, want, 1.5),
                "x{samples} a {a}: {got:?} vs {want:?}"
            );
        }
        // A second coincident layer of 0.5: coverage 1 − 0.5² = 0.75 (same colour, so the
        // weighted average is that colour).
        r.scene_mut().instance_mut(k).unwrap().material.base_color[3] = 0.5;
        let k2 = r.scene_mut().add_instance(instance(
            key,
            Transform::IDENTITY,
            [rgb[0], rgb[1], rgb[2], 0.5],
        ));
        let img = capture(&mut r, view);
        let got = img.pixel(c[0], c[1]);
        let want = over(top, bg, 0.75);
        assert!(
            close(got, want, 1.5),
            "x{samples} two layers: {got:?} vs {want:?}"
        );
        r.scene_mut().remove_instance(k2);
    }
}

/// Done-when 2: an opaque quad behind and an opaque quad in front of a translucent one. Where
/// the front quad covers the translucent one the image equals the scene without the translucent
/// quad; where the translucent quad covers the back quad (or the background) it blends over it
/// by its opacity; where only the back quad shows, nothing changes.
#[test]
fn gpu_opaque_objects_behind_and_in_front_of_translucent_ones_are_occluded() {
    let Some(gpu) = gpu() else { return };
    for samples in [1, 4] {
        let mut r = renderer(&gpu, samples);
        let back_mesh = upload_mesh(&gpu, &quad(50.0), &JobCtx::detached()).unwrap();
        let mid_mesh = upload_mesh(&gpu, &quad(35.0), &JobCtx::detached()).unwrap();
        let front_mesh = upload_mesh(&gpu, &quad(12.0), &JobCtx::detached()).unwrap();
        let (back_key, mid_key, front_key) = {
            let s = r.scene_mut();
            (
                s.insert_mesh(back_mesh),
                s.insert_mesh(mid_mesh),
                s.insert_mesh(front_mesh),
            )
        };
        let cam = front_ortho(140.0);
        let view = add_view(&mut r, cam, style());
        // Back (y = +40) red and opaque, middle (y = 0) green translucent, front (y = −40)
        // blue and opaque. The back quad is offset to +X so the middle one also covers the
        // background on the −X side.
        let back = Transform::from_translation(Vec3::new(30.0, 40.0, 0.0));
        let front = Transform::from_translation(Vec3::new(0.0, -40.0, 0.0));
        let a = 0.5f32;
        r.scene_mut()
            .add_instance(instance(back_key, back, [0.9, 0.1, 0.1, 1.0]));
        r.scene_mut()
            .add_instance(instance(front_key, front, [0.1, 0.2, 0.9, 1.0]));
        let without = capture(&mut r, view);
        let mid =
            r.scene_mut()
                .add_instance(instance(mid_key, Transform::IDENTITY, [0.1, 0.8, 0.2, a]));
        let with = capture(&mut r, view);
        assert_eq!(r.diagnostics(view).unwrap().frame.translucent, 1);
        // The middle quad's own colour, drawn opaque.
        r.scene_mut().instance_mut(mid).unwrap().material.base_color[3] = 1.0;
        let green = capture(&mut r, view);
        r.scene_mut().instance_mut(mid).unwrap().material.base_color[3] = a;

        let at = |x: f64, z: f64| px(&cam, Point3::new(x, 0.0, z));
        // Opaque in front: the translucent quad behind the front quad is hidden (exact).
        let p = at(0.0, 0.0);
        assert_eq!(
            pixel(&with, p),
            pixel(&without, p),
            "x{samples}: front quad"
        );
        // Opaque behind: green over red.
        let p = at(20.0, 20.0);
        let want = over(pixel(&green, p), pixel(&without, p), f64::from(a));
        assert!(
            close(pixel(&with, p), want, 1.5),
            "x{samples}: green over red {:?} vs {want:?}",
            pixel(&with, p)
        );
        // Green over the background.
        let p = at(-25.0, 20.0);
        let want = over(pixel(&green, p), pixel(&without, p), f64::from(a));
        assert!(
            close(pixel(&with, p), want, 1.5),
            "x{samples}: green over background {:?} vs {want:?}",
            pixel(&with, p)
        );
        // Only the back quad: unchanged.
        let p = at(60.0, 0.0);
        assert_eq!(pixel(&with, p), pixel(&without, p), "x{samples}: back only");
        // Every pixel the translucent quad does not cover is unchanged.
        let lo = at(-35.0, 35.0);
        let hi = at(35.0, -35.0);
        let mut changed_outside = 0;
        for y in 0..SIZE[1] {
            for x in 0..SIZE[0] {
                let (fx, fy) = (f64::from(x) + 0.5, f64::from(y) + 0.5);
                let inside =
                    fx > lo[0] - 1.0 && fx < hi[0] + 1.0 && fy > lo[1] - 1.0 && fy < hi[1] + 1.0;
                if !inside && with.pixel(x, y) != without.pixel(x, y) {
                    changed_outside += 1;
                }
            }
        }
        assert_eq!(
            changed_outside, 0,
            "x{samples}: pixels changed outside the quad"
        );
    }
}

/// The scene of the x-ray tests: a cube with its 12 edges (3 px, white), seen from above-front-
/// right, and the edges incident to its front and back corners.
struct CubeScene {
    r: Renderer,
    view: ViewId,
    inst: InstanceKey,
    cam: Camera,
    visible: Vec<[Point3; 2]>,
    hidden: Vec<[Point3; 2]>,
}

fn cube_scene(gpu: &Arc<Gpu>, samples: u32, style: ViewStyle) -> CubeScene {
    let h = 30.0f32;
    let mut r = renderer(gpu, samples);
    let mesh = upload_mesh(gpu, &cube(h), &JobCtx::detached()).unwrap();
    let (edge_data, segs) = cube_edges(h);
    let edges = upload_edges(gpu, &edge_data, &JobCtx::detached()).unwrap();
    let mesh = r.scene_mut().insert_mesh(mesh);
    let edges = r.scene_mut().insert_edges(edges);
    let mut i = instance(mesh, Transform::IDENTITY, [0.6, 0.65, 0.7, 1.0]);
    i.edges = Some(edges);
    i.edge_style = LineStyle {
        width_px: 3.0,
        color: [1.0, 1.0, 1.0, 1.0],
        ..LineStyle::default()
    };
    let inst = r.scene_mut().add_instance(i);
    let dir = Vec3::new(1.0, -1.3, 0.8).normalize();
    let cam = Camera {
        eye: Point3::ZERO + dir * 500.0,
        target: Point3::ZERO,
        up: Dir3::Z,
        projection: Projection::Orthographic { height: 140.0 },
    };
    let view = add_view(&mut r, cam, style);
    // The corner nearest the eye is (+, −, +), the farthest (−, +, −).
    let hh = f64::from(h);
    let front = Point3::new(hh, -hh, hh);
    let back = Point3::new(-hh, hh, -hh);
    let touches = |s: &[Point3; 2], p: Point3| s[0].distance(p) < 1e-6 || s[1].distance(p) < 1e-6;
    let visible = segs.iter().filter(|s| touches(s, front)).copied().collect();
    let hidden = segs.iter().filter(|s| touches(s, back)).copied().collect();
    CubeScene {
        r,
        view,
        inst,
        cam,
        visible,
        hidden,
    }
}

/// Pixel positions along the middle 60 % of `segs`, every pixel.
fn along(cam: &Camera, segs: &[[Point3; 2]]) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for s in segs {
        let (a, b) = (px(cam, s[0]), px(cam, s[1]));
        let n = (a[0] - b[0]).hypot(a[1] - b[1]).ceil() as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            if (0.2..=0.8).contains(&t) {
                out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
            }
        }
    }
    out
}

/// The screen distance (px) from `p` to the nearest of `segs`.
fn near_segments(cam: &Camera, segs: &[[Point3; 2]], p: [f64; 2]) -> f64 {
    segs.iter()
        .map(|s| {
            let (a, b) = (px(cam, s[0]), px(cam, s[1]));
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let len2 = (dx * dx + dy * dy).max(1e-12);
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
            (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Done-when 3: in x-ray the hidden edges show at the configured alpha (solid, over the
/// translucent body), the visible ones at full strength, and the body is translucent. Without
/// x-ray, a translucent body shows only its visible edges.
#[test]
fn gpu_xray_shows_hidden_edges_at_the_configured_alpha() {
    let Some(gpu) = gpu() else { return };
    for samples in [1, 4] {
        for edge_alpha in [0.6f32, 0.3] {
            let mut st = style();
            st.visual = VisualStyle::ShadedVisibleEdges;
            st.background = Background::Solid([0.0, 0.0, 0.0]);
            st.xray = true;
            st.xray_edge_alpha = edge_alpha;
            let mut s = cube_scene(&gpu, samples, st);
            let with_edges = capture(&mut s.r, s.view);
            let stats = s.r.diagnostics(s.view).unwrap().frame;
            assert_eq!(stats.translucent, 1, "the cube is x-rayed");
            let edges = s.r.scene().instance(s.inst).unwrap().edges;
            s.r.scene_mut().instance_mut(s.inst).unwrap().edges = None;
            let bodies = capture(&mut s.r, s.view);
            s.r.scene_mut().instance_mut(s.inst).unwrap().edges = edges;

            let white = [255u8; 4];
            // Where a hidden edge crosses a visible one on screen the visible edge is on top:
            // those pixels are left out.
            let hidden: Vec<[f64; 2]> = along(&s.cam, &s.hidden)
                .into_iter()
                .filter(|&p| near_segments(&s.cam, &s.visible, p) > 4.0)
                .collect();
            let ok = hidden
                .iter()
                .filter(|&&p| {
                    let want = over(white, pixel(&bodies, p), f64::from(edge_alpha));
                    close(pixel(&with_edges, p), want, 3.0)
                })
                .count();
            let share = ok as f64 / hidden.len() as f64;
            eprintln!(
                "x{samples} edge alpha {edge_alpha}: {ok}/{} hidden-edge pixels at the alpha",
                hidden.len()
            );
            assert!(share >= 0.95, "x{samples} {edge_alpha}: {share}");
            let visible = along(&s.cam, &s.visible);
            let full = visible
                .iter()
                .filter(|&&p| pixel(&with_edges, p)[..3].iter().all(|&c| c >= 250))
                .count();
            assert!(
                full as f64 >= 0.95 * visible.len() as f64,
                "x{samples}: visible edges at full strength: {full}/{}",
                visible.len()
            );
            // The body is translucent: a face pixel is darker than the opaque body (the
            // background is black) but not empty.
            let face = px(&s.cam, Point3::new(15.0, -30.0, -10.0));
            let x = pixel(&bodies, face);
            s.r.view_mut(s.view).unwrap().style.xray = false;
            let opaque = capture(&mut s.r, s.view);
            let o = pixel(&opaque, face);
            assert!(
                x[0] > 5 && x[0] + 20 < o[0],
                "x-ray face {x:?} vs opaque {o:?}"
            );
        }
        // Without x-ray, a translucent cube keeps its back edges hidden.
        let mut st = style();
        st.visual = VisualStyle::ShadedVisibleEdges;
        st.background = Background::Solid([0.0, 0.0, 0.0]);
        let mut s = cube_scene(&gpu, samples, st);
        s.r.scene_mut()
            .instance_mut(s.inst)
            .unwrap()
            .material
            .base_color[3] = 0.4;
        let with_edges = capture(&mut s.r, s.view);
        assert_eq!(s.r.diagnostics(s.view).unwrap().frame.translucent, 1);
        let edges = s.r.scene().instance(s.inst).unwrap().edges;
        s.r.scene_mut().instance_mut(s.inst).unwrap().edges = None;
        let bodies = capture(&mut s.r, s.view);
        s.r.scene_mut().instance_mut(s.inst).unwrap().edges = edges;
        let hidden: Vec<[f64; 2]> = along(&s.cam, &s.hidden)
            .into_iter()
            .filter(|&p| near_segments(&s.cam, &s.visible, p) > 4.0)
            .collect();
        let same = hidden
            .iter()
            .filter(|&&p| {
                let (a, b) = (pixel(&with_edges, p), pixel(&bodies, p));
                (0..3).all(|c| a[c].abs_diff(b[c]) <= 1)
            })
            .count();
        assert!(
            same as f64 >= 0.95 * hidden.len() as f64,
            "x{samples}: back edges of a translucent body stay hidden: {same}/{}",
            hidden.len()
        );
        let visible = along(&s.cam, &s.visible);
        let full = visible
            .iter()
            .filter(|&&p| pixel(&with_edges, p)[..3].iter().all(|&c| c >= 250))
            .count();
        assert!(full as f64 >= 0.95 * visible.len() as f64);
    }
}

/// Done-when 4 (the zero part): with nothing translucent the transparency pass is not recorded
/// (no `transparency` GPU span, no targets, `FrameStats::translucent` 0), and the image is
/// bit-identical before a translucent instance appears and after it goes away again.
#[test]
fn gpu_nothing_translucent_skips_the_pass() {
    let Some(gpu) = gpu() else { return };
    for samples in [1, 4] {
        let mut r = renderer(&gpu, samples);
        let mesh = upload_mesh(&gpu, &quad(40.0), &JobCtx::detached()).unwrap();
        let key = r.scene_mut().insert_mesh(mesh);
        let view = add_view(&mut r, front_ortho(120.0), style());
        let k =
            r.scene_mut()
                .add_instance(instance(key, Transform::IDENTITY, [0.7, 0.6, 0.5, 1.0]));
        let before = capture(&mut r, view);
        let vram_before = r.vram_usage().view_targets;
        let d = r.diagnostics(view).unwrap();
        assert_eq!(d.frame.translucent, 0);
        assert_eq!(d.frame.instances_drawn, 1);

        r.scene_mut().instance_mut(k).unwrap().material.base_color[3] = 0.5;
        let translucent = capture(&mut r, view);
        assert_eq!(r.diagnostics(view).unwrap().frame.translucent, 1);
        assert_eq!(r.diagnostics(view).unwrap().frame.instances_drawn, 1);
        assert!(
            r.vram_usage().view_targets > vram_before,
            "WBOIT targets made"
        );
        assert_ne!(before, translucent);

        r.scene_mut().instance_mut(k).unwrap().material.base_color[3] = 1.0;
        let after = capture(&mut r, view);
        assert_eq!(r.diagnostics(view).unwrap().frame.translucent, 0);
        assert_eq!(before, after, "x{samples}: the opaque frame is unchanged");

        // The GPU spans of the opaque frames have no `transparency` pass.
        if gpu.has(wgpu::Features::TIMESTAMP_QUERY) {
            let deadline = Instant::now() + Duration::from_secs(10);
            let mut timings = Vec::new();
            while timings.len() < 3 && Instant::now() < deadline {
                gpu.poll().unwrap();
                timings.extend(r.drain_gpu_timings(view));
            }
            let names: Vec<Vec<&str>> = timings
                .iter()
                .map(|t| t.passes.iter().map(|(n, _)| *n).collect())
                .collect();
            eprintln!("x{samples}: timed passes {names:?}");
            assert_eq!(names.len(), 3, "three frames timed");
            assert!(!names[0].contains(&"transparency"));
            assert!(names[1].contains(&"transparency"));
            assert!(!names[2].contains(&"transparency"));
        }
    }
}

/// The ghost layer: an opaque-coloured ghost is drawn at [`GHOST_ALPHA`] and never picked (the
/// pick goes through to what is behind it).
#[test]
fn gpu_ghost_layer_is_translucent_and_not_picked() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu, 4);
    let mesh = upload_mesh(&gpu, &quad(40.0), &JobCtx::detached()).unwrap();
    let key = r.scene_mut().insert_mesh(mesh);
    let cam = front_ortho(120.0);
    let view = add_view(&mut r, cam, style());
    let mut ghost = instance(key, Transform::IDENTITY, [0.8, 0.5, 0.2, 1.0]);
    ghost.pick = amg_render::PickId(7);
    let k = r.scene_mut().add_instance(ghost);
    let opaque = capture(&mut r, view);
    r.scene_mut().instance_mut(k).unwrap().visible = false;
    let empty = capture(&mut r, view);
    let g = r.scene_mut().instance_mut(k).unwrap();
    g.visible = true;
    g.layer = Layer::Ghost;
    let img = capture(&mut r, view);
    assert_eq!(r.diagnostics(view).unwrap().frame.translucent, 1);
    let c = [SIZE[0] / 2, SIZE[1] / 2];
    let want = over(
        opaque.pixel(c[0], c[1]),
        empty.pixel(c[0], c[1]),
        f64::from(GHOST_ALPHA),
    );
    assert!(
        close(img.pixel(c[0], c[1]), want, 1.5),
        "{:?} vs {want:?}",
        img.pixel(c[0], c[1])
    );

    let ticket = r.request_pick(view, PickRequest::point([c[0] as f32, c[1] as f32]));
    let deadline = Instant::now() + Duration::from_secs(10);
    let result = loop {
        r.capture(view).unwrap().wait().unwrap();
        if let Some((_, res)) = r.poll_picks().into_iter().find(|(t, _)| *t == ticket) {
            break res.unwrap();
        }
        assert!(Instant::now() < deadline, "pick answered");
    };
    match result {
        PickResult::Point(hits) => assert!(hits.is_empty(), "ghosts are not picked: {hits:?}"),
        other => panic!("{other:?}"),
    }
}

/// A face-range highlight on a translucent body is drawn on its nearest face after the
/// composite (x-ray keeps hover and selection visible).
#[test]
fn gpu_face_highlight_shows_on_a_translucent_body() {
    let Some(gpu) = gpu() else { return };
    let mut st = style();
    st.xray = true;
    let mut s = cube_scene(&gpu, 4, st);
    s.r.scene_mut().instance_mut(s.inst).unwrap().edges = None;
    s.r.scene_mut().instance_mut(s.inst).unwrap().pick = amg_render::PickId(3);
    let plain = capture(&mut s.r, s.view);
    // Triangles 2 and 3: the +z face (top), seen from above.
    s.r.scene_mut()
        .set_highlight_color(HighlightLayer::Selected, [0.0, 1.0, 0.0, 1.0]);
    s.r.scene_mut().set_highlight_layer(
        HighlightLayer::Selected,
        &[HighlightItem {
            pick: amg_render::PickId(3),
            sub: Some((SubKind::Face, Range32 { start: 2, end: 4 })),
        }],
    );
    let lit = capture(&mut s.r, s.view);
    let top = px(&s.cam, Point3::new(0.0, 0.0, 30.0));
    let (a, b) = (pixel(&plain, top), pixel(&lit, top));
    eprintln!("top face: plain {a:?}, highlighted {b:?}");
    assert!(
        b[1] > a[1] + 40 && b[0] + 20 < b[1],
        "highlight drawn: {a:?} -> {b:?}"
    );
    // A side face that is not highlighted is unchanged.
    let side = px(&s.cam, Point3::new(15.0, -30.0, -10.0));
    assert_eq!(pixel(&plain, side), pixel(&lit, side));
}
