//! RND-09 visual regression: golden images under `tests/golden/render/`, generated on WARP and
//! compared with the thresholds of design note §15 (`amg_testkit::assert_render_golden!`).
//!
//! - `gpu_golden_*` render one small scene each (the six visual styles, a section, a scalar
//!   field, analyses, overlays, x-ray, the ghost layer, a selection highlight, silhouettes with
//!   the ground grid and view cube, and the Home-view thumbnail). They run in the `gpu` test
//!   group and CI's `golden` job (WARP). Bless with
//!   `AMG_BLESS=1 AMG_WGPU_BACKEND=warp cargo nextest run -p amg-render -E 'test(golden_)'`.
//! - `gpu_golden_camera_shift_fails_with_diff_images`: a 1-px camera shift of a golden scene
//!   fails and writes the actual and diff images (Done-when 2).
//! - `gpu_render_bless_round_trip`: bless into a temporary directory, re-render and match,
//!   change, fail, re-bless (Done-when 3).
//!
//! Cases a hardware adapter renders beyond the thresholds are `warp_only` (note §15): they are
//! compared on WARP only.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::Arc;

use amg_core::{Dir3, Plane, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_render::nav::ViewCube;
use amg_render::{
    Analysis, Background, Camera, ColorMap, DepthMode, EdgeData, FieldBinding, HighlightItem,
    HighlightLayer, Instance, Layer, LineStyle, Material, MeshData, PickId, PointData, PointStyle,
    Polyline, Projection, Renderer, RendererConfig, RgbaImage, SectionPlane, Shading,
    ThumbnailOptions, ViewId, ViewStyle, VisualStyle, upload_edges, upload_mesh, upload_points,
    upload_scalar_field,
};
use amg_testkit::{ImageGolden, ImageOutcome, RgbaRef, assert_render_golden};

/// Size of every golden image: small, so the PNGs stay a few kB.
const SIZE: [u32; 2] = [240, 180];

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

// ----- geometry ------------------------------------------------------------------------------

/// An axis-aligned box `[min, max]` with flat faces (4 vertices per face), closed.
fn box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
    let c = |i: usize| {
        [
            if i & 1 == 0 { min[0] } else { max[0] },
            if i & 2 == 0 { min[1] } else { max[1] },
            if i & 4 == 0 { min[2] } else { max[2] },
        ]
    };
    // Faces as corner indices, counter-clockwise from outside, with their normals.
    let faces: [([usize; 4], [f32; 3]); 6] = [
        ([0, 2, 3, 1], [0.0, 0.0, -1.0]),
        ([4, 5, 7, 6], [0.0, 0.0, 1.0]),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
        ([2, 6, 7, 3], [0.0, 1.0, 0.0]),
        ([0, 4, 6, 2], [-1.0, 0.0, 0.0]),
        ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
    ];
    let mut m = MeshData {
        closed: true,
        ..MeshData::default()
    };
    for (quad, n) in faces {
        let base = m.positions.len() as u32;
        for i in quad {
            m.positions.push(c(i));
            m.normals.push(n);
        }
        m.indices
            .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    m
}

/// The 12 edges of the box as polylines (B-rep edges) and its 8 corners.
fn box_edges(min: [f32; 3], max: [f32; 3]) -> (EdgeData, PointData) {
    let c = |i: usize| {
        [
            if i & 1 == 0 { min[0] } else { max[0] },
            if i & 2 == 0 { min[1] } else { max[1] },
            if i & 4 == 0 { min[2] } else { max[2] },
        ]
    };
    let pairs = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut e = EdgeData::default();
    for (id, (a, b)) in pairs.into_iter().enumerate() {
        e.polylines.push(Polyline {
            first: e.points.len() as u32,
            len: 2,
            id: id as u32,
            closed: false,
        });
        e.points.extend([c(a), c(b)]);
    }
    let p = PointData {
        origin: Point3::ZERO,
        points: (0..8).map(c).collect(),
        ids: Vec::new(),
    };
    (e, p)
}

/// A capped cylinder around the Z axis through `(cx, cy)`, from `z0` to `z1`, `segs` sides:
/// smooth sides, flat caps, closed.
fn cylinder_mesh(cx: f32, cy: f32, r: f32, z0: f32, z1: f32, segs: u32) -> MeshData {
    let mut m = MeshData {
        closed: true,
        ..MeshData::default()
    };
    let ring = |k: u32| {
        let a = std::f32::consts::TAU * k as f32 / segs as f32;
        (a.cos(), a.sin())
    };
    // Sides.
    for k in 0..=segs {
        let (x, y) = ring(k);
        m.positions.push([cx + r * x, cy + r * y, z0]);
        m.positions.push([cx + r * x, cy + r * y, z1]);
        m.normals.push([x, y, 0.0]);
        m.normals.push([x, y, 0.0]);
    }
    for k in 0..segs {
        let (a, b) = (2 * k, 2 * k + 2);
        m.indices.extend([a, b, b + 1, a, b + 1, a + 1]);
    }
    // Caps: a centre vertex and a ring each.
    for (z, n) in [(z0, -1.0f32), (z1, 1.0)] {
        let centre = m.positions.len() as u32;
        m.positions.push([cx, cy, z]);
        m.normals.push([0.0, 0.0, n]);
        for k in 0..segs {
            let (x, y) = ring(k);
            m.positions.push([cx + r * x, cy + r * y, z]);
            m.normals.push([0.0, 0.0, n]);
        }
        for k in 0..segs {
            let (a, b) = (centre + 1 + k, centre + 1 + (k + 1) % segs);
            if n > 0.0 {
                m.indices.extend([centre, a, b]);
            } else {
                m.indices.extend([centre, b, a]);
            }
        }
    }
    m
}

/// The two cap circles of the cylinder as closed polylines.
fn cylinder_edges(cx: f32, cy: f32, r: f32, z0: f32, z1: f32, segs: u32) -> EdgeData {
    let mut e = EdgeData::default();
    for (id, z) in [z0, z1].into_iter().enumerate() {
        e.polylines.push(Polyline {
            first: e.points.len() as u32,
            len: segs,
            id: id as u32,
            closed: true,
        });
        for k in 0..segs {
            let a = std::f32::consts::TAU * k as f32 / segs as f32;
            e.points.push([cx + r * a.cos(), cy + r * a.sin(), z]);
        }
    }
    e
}

/// A UV sphere of radius `r` around the origin with smooth normals, closed.
fn sphere_mesh(r: f32, n: u32) -> MeshData {
    let mut m = MeshData {
        closed: true,
        ..MeshData::default()
    };
    for i in 0..=n {
        let polar = PI * f64::from(i) / f64::from(n);
        for j in 0..=2 * n {
            let az = PI * f64::from(j) / f64::from(n);
            let d = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
            m.positions.push((d * f64::from(r)).as_vec3().to_array());
            m.normals.push(d.as_vec3().to_array());
        }
    }
    let row = 2 * n + 1;
    for i in 0..n {
        for j in 0..2 * n {
            let (a, b, c, d) = (
                i * row + j,
                i * row + j + 1,
                (i + 1) * row + j,
                (i + 1) * row + j + 1,
            );
            m.indices.extend([a, c, b, b, c, d]);
        }
    }
    m
}

// ----- scenes --------------------------------------------------------------------------------

const BOX_MIN: [f32; 3] = [-30.0, -20.0, 0.0];
const BOX_MAX: [f32; 3] = [30.0, 20.0, 20.0];
const CYL: (f32, f32, f32, f32, f32, u32) = (10.0, 0.0, 12.0, 20.0, 50.0, 48);
/// Pick ids of the part's two bodies.
const BOX_ID: PickId = PickId(1);
const CYL_ID: PickId = PickId(2);

fn renderer(gpu: &Arc<Gpu>) -> Renderer {
    Renderer::new(Arc::clone(gpu), &RendererConfig::default()).unwrap()
}

/// The camera of the part scenes: perspective, from front-right-above.
fn part_camera() -> Camera {
    Camera {
        eye: Point3::new(72.0, -98.0, 84.0),
        target: Point3::new(2.0, 0.0, 16.0),
        up: Dir3::Z,
        projection: Projection::Perspective {
            fov_y: 40f64.to_radians(),
        },
    }
}

/// A block with a cylindrical boss: two closed bodies with B-rep-like edges and vertices.
/// Returns the instance keys (box, cylinder).
fn add_part(r: &mut Renderer, gpu: &Gpu) -> (amg_render::InstanceKey, amg_render::InstanceKey) {
    let ctx = JobCtx::detached();
    let (cx, cy, cr, z0, z1, segs) = CYL;
    let box_mesh = upload_mesh(gpu, &box_mesh(BOX_MIN, BOX_MAX), &ctx).unwrap();
    let (be, bp) = box_edges(BOX_MIN, BOX_MAX);
    let box_edges = upload_edges(gpu, &be, &ctx).unwrap();
    let box_points = upload_points(gpu, &bp, &ctx).unwrap();
    let cyl_mesh = upload_mesh(gpu, &cylinder_mesh(cx, cy, cr, z0, z1, segs), &ctx).unwrap();
    let cyl_edges = upload_edges(gpu, &cylinder_edges(cx, cy, cr, z0, z1, segs), &ctx).unwrap();

    let s = r.scene_mut();
    let mut b = Instance::new(s.insert_mesh(box_mesh), Transform::IDENTITY);
    b.edges = Some(s.insert_edges(box_edges));
    b.points = Some(s.insert_points(box_points));
    b.pick = BOX_ID;
    b.material = Material {
        base_color: [0.55, 0.6, 0.68, 1.0],
        ..Material::default()
    };
    let mut c = Instance::new(s.insert_mesh(cyl_mesh), Transform::IDENTITY);
    c.edges = Some(s.insert_edges(cyl_edges));
    c.pick = CYL_ID;
    c.material = Material {
        base_color: [0.8, 0.5, 0.25, 1.0],
        metallic: 0.0,
        roughness: 0.4,
        cap_color: Some([0.6, 0.15, 0.1]),
    };
    (s.add_instance(b), s.add_instance(c))
}

/// A view of `SIZE` with `camera` and `style`.
fn view(r: &mut Renderer, camera: Camera, style: ViewStyle) -> ViewId {
    let id = r.create_view(SIZE);
    let v = r.view_mut(id).unwrap();
    v.camera = camera;
    v.style = style;
    id
}

/// Builds every variant the view needs, then captures it.
fn capture(r: &mut Renderer, id: ViewId) -> RgbaImage {
    assert!(r.prepare_view(id), "pipeline variants did not finish");
    r.capture(id).unwrap().wait().unwrap()
}

/// The part in `visual`, default lighting and background.
fn part_image(gpu: &Arc<Gpu>, visual: VisualStyle, camera: Camera) -> RgbaImage {
    let mut r = renderer(gpu);
    add_part(&mut r, gpu);
    let id = view(
        &mut r,
        camera,
        ViewStyle {
            visual,
            ..ViewStyle::default()
        },
    );
    capture(&mut r, id)
}

// ----- Done-when 1: golden scenes --------------------------------------------------------------

#[test]
fn gpu_golden_style_shaded() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::Shaded, part_camera());
    assert_render_golden!("style_shaded", img);
}

#[test]
fn gpu_golden_style_shaded_visible_edges() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::ShadedVisibleEdges, part_camera());
    assert_render_golden!("style_shaded_visible_edges", img);
}

#[test]
fn gpu_golden_style_shaded_hidden_edges() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::ShadedHiddenEdges, part_camera());
    assert_render_golden!("style_shaded_hidden_edges", img);
}

#[test]
fn gpu_golden_style_wireframe() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::Wireframe, part_camera());
    assert_render_golden!("style_wireframe", img);
}

#[test]
fn gpu_golden_style_wireframe_hidden_edges() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::WireframeHiddenEdges, part_camera());
    assert_render_golden!("style_wireframe_hidden_edges", img);
}

#[test]
fn gpu_golden_style_wireframe_visible_edges() {
    let Some(gpu) = gpu() else { return };
    let img = part_image(&gpu, VisualStyle::WireframeVisibleEdges, part_camera());
    assert_render_golden!("style_wireframe_visible_edges", img);
}

/// RND-06: a plane through the boss axis removes the front half; both bodies show hatched caps
/// (the boss in its own cap colour).
#[test]
fn gpu_golden_section_caps() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    r.scene_mut()
        .add_section(SectionPlane::new(Plane::from_normal(
            Point3::new(0.0, 0.0, 0.0),
            Dir3::new_unchecked(Vec3::NEG_Y),
        )));
    let id = view(&mut r, part_camera(), ViewStyle::default());
    let img = capture(&mut r, id);
    assert_render_golden!("section_caps", img);
}

/// The sphere scenes' camera: from the side, slightly above.
fn sphere_camera() -> Camera {
    Camera {
        eye: Point3::new(120.0, -160.0, 70.0),
        target: Point3::new(0.0, 0.0, 40.0),
        up: Dir3::Z,
        projection: Projection::Perspective {
            fov_y: 35f64.to_radians(),
        },
    }
}

/// A sphere of radius 40 standing on the plate (centre at z = 40) with `shading`.
fn sphere_image(
    gpu: &Arc<Gpu>,
    camera: Camera,
    shading: impl FnOnce(&Gpu, &amg_render::GpuMesh) -> (Shading, Option<amg_render::GpuField>),
) -> RgbaImage {
    let mut r = renderer(gpu);
    let mesh = upload_mesh(gpu, &sphere_mesh(40.0, 48), &JobCtx::detached()).unwrap();
    let (shading, field) = shading(gpu, &mesh);
    let s = r.scene_mut();
    let shading = match (shading, field) {
        (Shading::Field(mut b), Some(f)) => {
            b.scalar = Some(s.insert_field(f));
            Shading::Field(b)
        }
        (other, _) => other,
    };
    let mut inst = Instance::new(
        s.insert_mesh(mesh),
        Transform::from_translation(Vec3::new(0.0, 0.0, 40.0)),
    );
    inst.shading = shading;
    s.add_instance(inst);
    let id = view(
        &mut r,
        camera,
        ViewStyle {
            visual: VisualStyle::Shaded,
            ..ViewStyle::default()
        },
    );
    capture(&mut r, id)
}

/// RND-08: a per-vertex scalar field (height) through the Rainbow map in 8 bands with isolines.
#[test]
fn gpu_golden_field_bands_isolines() {
    let Some(gpu) = gpu() else { return };
    let img = sphere_image(&gpu, sphere_camera(), |gpu, mesh| {
        let values: Vec<f32> = sphere_mesh(40.0, 48)
            .positions
            .iter()
            .map(|p| p[2] + 0.5 * p[0])
            .collect();
        let field = upload_scalar_field(gpu, mesh, &values, &JobCtx::detached()).unwrap();
        let binding = FieldBinding {
            map: ColorMap::Rainbow,
            bands: Some(8),
            isolines: Some(8),
            ..FieldBinding::new(None, (-50.0, 50.0))
        };
        (Shading::Field(binding), Some(field))
    });
    assert_render_golden!("field_bands_isolines", img);
}

/// RND-08: the zebra analysis (12 horizontal stripes, view locked).
#[test]
fn gpu_golden_analysis_zebra() {
    let Some(gpu) = gpu() else { return };
    let img = sphere_image(&gpu, sphere_camera(), |_, _| {
        (
            Shading::Analysis(Analysis::Zebra {
                stripes: 12,
                vertical: false,
                world_locked: false,
            }),
            None,
        )
    });
    assert_render_golden!("analysis_zebra", img);
}

/// RND-08 / AM-02: overhang classes (build +Z, 45°, plate at z = 0 with a 1 mm contact slab),
/// seen from below the equator.
#[test]
fn gpu_golden_analysis_overhang() {
    let Some(gpu) = gpu() else { return };
    let below = Camera {
        eye: Point3::new(120.0, -160.0, -25.0),
        ..sphere_camera()
    };
    let img = sphere_image(&gpu, below, |_, _| {
        (
            Shading::Analysis(Analysis::Overhang {
                build_up: Dir3::Z,
                critical: PI / 4.0,
                plate_height: 0.0,
                plate_tol: 1.0,
            }),
            None,
        )
    });
    assert_render_golden!("analysis_overhang", img);
}

/// RND-08: draft against the +Z pull, ±30° map, 3° required.
#[test]
fn gpu_golden_analysis_draft() {
    let Some(gpu) = gpu() else { return };
    let img = sphere_image(&gpu, sphere_camera(), |_, _| {
        (
            Shading::Analysis(Analysis::Draft {
                pull: Dir3::Z,
                max_angle: 30f64.to_radians(),
                required: 3f64.to_radians(),
            }),
            None,
        )
    });
    assert_render_golden!("analysis_draft", img);
}

/// RND-07: overlays over the part: a triad, an arrow, a ring, a translucent plane quad, an
/// always-on-top sketch polyline with points, an x-ray polyline, a filled polygon and a grid.
#[test]
fn gpu_golden_overlays() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    let o = r.scene_mut().begin_overlays();
    o.triad(
        &Transform::from_translation(Vec3::new(-30.0, -20.0, 20.0)),
        40.0,
        None,
    );
    let line = |rgba: [f32; 4], depth: DepthMode| LineStyle {
        width_px: 2.0,
        color: rgba,
        dash: None,
        depth,
    };
    o.arrow(
        Point3::new(10.0, 0.0, 50.0),
        Dir3::Z,
        45.0,
        line([0.95, 0.75, 0.1, 1.0], DepthMode::AlwaysOnTop),
        None,
    );
    o.ring(
        Point3::new(10.0, 0.0, 35.0),
        Dir3::Z,
        30.0,
        line([0.1, 0.8, 0.9, 1.0], DepthMode::Test),
        None,
    );
    let top = Plane::from_normal(Point3::new(0.0, 0.0, 20.0), Dir3::Z);
    o.plane_quad(
        &Plane::from_normal(Point3::new(-12.0, 0.0, 30.0), Dir3::X),
        [14.0, 8.0],
        [0.2, 0.5, 1.0, 0.35],
        line([0.2, 0.5, 1.0, 1.0], DepthMode::Test),
        None,
    );
    let sketch = [
        Point3::new(-25.0, -15.0, 20.0),
        Point3::new(-5.0, -15.0, 20.0),
        Point3::new(-5.0, 15.0, 20.0),
        Point3::new(-25.0, 15.0, 20.0),
        Point3::new(-25.0, -15.0, 20.0),
    ];
    o.polyline(
        &sketch,
        line([0.95, 0.95, 0.95, 1.0], DepthMode::AlwaysOnTop),
        None,
    );
    o.points(
        &sketch[..4],
        PointStyle {
            size_px: 6.0,
            color: [0.1, 0.9, 0.2, 1.0],
            depth: DepthMode::AlwaysOnTop,
        },
        None,
    );
    o.polygon(
        &[
            Point3::new(-22.0, -12.0, 20.0),
            Point3::new(-8.0, -12.0, 20.0),
            Point3::new(-15.0, 10.0, 20.0),
        ],
        &[[0, 1, 2]],
        [0.9, 0.3, 0.6, 0.6],
        DepthMode::AlwaysOnTop,
        None,
    );
    o.polyline(
        &[Point3::new(-40.0, 25.0, 5.0), Point3::new(40.0, 25.0, 5.0)],
        line([1.0, 0.4, 0.1, 1.0], DepthMode::XRay { hidden_alpha: 0.3 }),
        None,
    );
    o.grid(&top, [60.0, 40.0], [0.8, 0.8, 0.8, 0.5]);
    let id = view(&mut r, part_camera(), ViewStyle::default());
    let img = capture(&mut r, id);
    assert_render_golden!("overlays", img);
}

/// RND-05 / UI-31: the x-ray style (bodies translucent, hidden edges shown).
#[test]
fn gpu_golden_xray() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    let id = view(
        &mut r,
        part_camera(),
        ViewStyle {
            xray: true,
            ..ViewStyle::default()
        },
    );
    let img = capture(&mut r, id);
    assert_render_golden!("xray", img);
}

/// RND-05 / UI-31: the boss on the ghost layer, a translucent box at opacity 0.5.
#[test]
fn gpu_golden_ghost_and_opacity() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    let (b, c) = add_part(&mut r, &gpu);
    let s = r.scene_mut();
    s.instance_mut(c).unwrap().layer = Layer::Ghost;
    s.instance_mut(b).unwrap().material.base_color[3] = 0.5;
    let id = view(&mut r, part_camera(), ViewStyle::default());
    let img = capture(&mut r, id);
    assert_render_golden!("ghost_and_opacity", img);
}

/// RND-04: the boss selected and one box face range hovered.
#[test]
fn gpu_golden_highlight() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    let s = r.scene_mut();
    s.set_highlight_layer(
        HighlightLayer::Selected,
        &[HighlightItem {
            pick: CYL_ID,
            sub: None,
        }],
    );
    // The box's front face (-Y) is triangles 4 and 5.
    s.set_highlight_layer(
        HighlightLayer::Hover,
        &[HighlightItem {
            pick: BOX_ID,
            sub: Some((
                amg_render::SubKind::Face,
                amg_render::Range32 { start: 4, end: 6 },
            )),
        }],
    );
    let id = view(&mut r, part_camera(), ViewStyle::default());
    let img = capture(&mut r, id);
    assert_render_golden!("highlight", img);
}

/// RND-12 / RND-17 / RND-11: silhouettes in `Shaded`, the ground grid and a small view cube.
#[test]
fn gpu_golden_silhouettes_grid_view_cube() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    let id = view(
        &mut r,
        part_camera(),
        ViewStyle {
            visual: VisualStyle::Shaded,
            silhouettes: true,
            ground_grid: true,
            ..ViewStyle::default()
        },
    );
    let v = r.view_mut(id).unwrap();
    v.show_view_cube = true;
    v.view_cube = ViewCube::for_scale(0.5);
    let img = capture(&mut r, id);
    assert_render_golden!("silhouettes_grid_view_cube", img);
}

/// RND-09: the thumbnail of the part far from the origin, Home view fitted; the preview-layer
/// body, the section plane, the overlay and the selection are left out.
#[test]
fn gpu_golden_thumbnail_home() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    let (b, c) = add_part(&mut r, &gpu);
    let far = Transform::from_translation(Vec3::new(5000.0, -3000.0, 200.0));
    let s = r.scene_mut();
    s.instance_mut(b).unwrap().transform = far;
    s.instance_mut(c).unwrap().transform = far;
    extras_left_out_of_thumbnails(&mut r, &gpu);
    let png = r.thumbnail(SIZE).unwrap();
    let img = RgbaImage::from_png(&png).unwrap();
    assert_eq!(img.size, SIZE);
    assert_render_golden!("thumbnail_home", img);
}

/// A preview body far away, a section plane through everything, a red overlay line across the
/// world and a selection: none of them may show in a default thumbnail.
fn extras_left_out_of_thumbnails(r: &mut Renderer, gpu: &Gpu) {
    let ctx = JobCtx::detached();
    let mesh = upload_mesh(gpu, &box_mesh([0.0; 3], [10.0; 3]), &ctx).unwrap();
    let s = r.scene_mut();
    let mut preview = Instance::new(
        s.insert_mesh(mesh),
        Transform::from_translation(Vec3::new(-9000.0, 0.0, 0.0)),
    );
    preview.layer = Layer::Preview;
    s.add_instance(preview);
    s.add_section(SectionPlane::new(Plane::from_normal(
        Point3::new(5000.0, -3000.0, 210.0),
        Dir3::Z,
    )));
    s.begin_overlays().polyline(
        &[Point3::new(-1e4, -1e4, 0.0), Point3::new(1e4, 1e4, 300.0)],
        LineStyle {
            width_px: 8.0,
            color: [1.0, 0.0, 0.0, 1.0],
            dash: None,
            depth: DepthMode::AlwaysOnTop,
        },
        None,
    );
    s.set_highlight_layer(
        HighlightLayer::Selected,
        &[HighlightItem {
            pick: CYL_ID,
            sub: None,
        }],
    );
}

// ----- Done-when 2: a 1-px camera shift fails -------------------------------------------------

/// `cam` moved sideways (eye and target) by one pixel at the target's depth: the target's
/// image moves exactly one pixel left.
fn shifted_one_pixel(cam: Camera) -> Camera {
    let px = cam.pixel_size_at(cam.target, SIZE);
    let right = cam.forward().get().cross(cam.up.get()).normalize();
    let d = right * px;
    Camera {
        eye: cam.eye + d,
        target: cam.target + d,
        ..cam
    }
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("amg-render-rnd09-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

#[test]
fn gpu_golden_camera_shift_fails_with_diff_images() {
    let Some(gpu) = gpu() else { return };
    let case = "style_shaded_visible_edges";
    let diffs = temp_dir("shift");
    // The committed golden, never blessed here; failures go to a temporary directory.
    let golden = ImageGolden::render()
        .with_bless(false)
        .with_diff_dir(&diffs);

    let cam = part_camera();
    let moved = shifted_one_pixel(cam);
    let before = cam.project(cam.target, SIZE).unwrap();
    let after = moved.project(cam.target, SIZE).unwrap();
    assert!(
        ((before[0] - after[0]) - 1.0).abs() < 1e-6 && (before[1] - after[1]).abs() < 1e-6,
        "the shift is one pixel: {before:?} -> {after:?}"
    );

    let img = part_image(&gpu, VisualStyle::ShadedVisibleEdges, moved);
    let err = golden
        .check(
            case,
            RgbaRef {
                size: img.size,
                pixels: &img.pixels,
            },
        )
        .expect_err("a 1-px camera shift must fail the golden");
    eprintln!("{err}");
    let actual = std::fs::read(golden.actual_path(case)).expect("actual image written");
    let diff = std::fs::read(golden.diff_path(case)).expect("diff image written");
    assert_eq!(RgbaImage::from_png(&actual).unwrap(), img);
    let diff = RgbaImage::from_png(&diff).unwrap();
    assert_eq!(diff.size, SIZE);
    let red = diff
        .pixels
        .chunks_exact(4)
        .filter(|p| p[0] >= 128 && p[2] == 0)
        .count();
    assert!(red > 100, "{red} mismatching pixels marked in the diff");
    let _ = std::fs::remove_dir_all(&diffs);
}

// ----- Done-when 3: bless round trip ----------------------------------------------------------

#[test]
fn gpu_render_bless_round_trip() {
    let Some(gpu) = gpu() else { return };
    let root = temp_dir("bless");
    let dir = root.join("render");
    let checking = ImageGolden::new(&dir, root.join("diff"));
    let blessing = checking.clone().with_bless(true);

    // 1. Bless a fresh render: the PNG is written.
    let first = part_image(&gpu, VisualStyle::ShadedVisibleEdges, part_camera());
    let rgba = RgbaRef {
        size: first.size,
        pixels: &first.pixels,
    };
    assert_eq!(
        blessing.check("part", rgba).unwrap(),
        ImageOutcome::Blessed(dir.join("part.png"))
    );
    assert_eq!(
        RgbaImage::from_png(&std::fs::read(dir.join("part.png")).unwrap()).unwrap(),
        first,
        "the blessed PNG holds the render exactly"
    );

    // 2. A new renderer draws the same scene: it matches, bit for bit.
    let second = part_image(&gpu, VisualStyle::ShadedVisibleEdges, part_camera());
    match checking
        .check(
            "part",
            RgbaRef {
                size: second.size,
                pixels: &second.pixels,
            },
        )
        .unwrap()
    {
        ImageOutcome::Matched(c) => assert_eq!(c.mismatched, 0, "{c:?}"),
        other => panic!("expected a match, got {other:?}"),
    }

    // 3. A change (hidden edges shown) fails with actual and diff images.
    let changed = part_image(&gpu, VisualStyle::ShadedHiddenEdges, part_camera());
    let changed_ref = RgbaRef {
        size: changed.size,
        pixels: &changed.pixels,
    };
    assert!(checking.check("part", changed_ref).is_err());
    assert!(checking.actual_path("part").is_file());
    assert!(checking.diff_path("part").is_file());

    // 4. Re-blessing accepts the change and clears the failure images.
    blessing.check("part", changed_ref).unwrap();
    assert!(matches!(
        checking.check("part", changed_ref),
        Ok(ImageOutcome::Matched(_))
    ));
    assert!(!checking.diff_path("part").exists());
    let _ = std::fs::remove_dir_all(&root);
}

// ----- thumbnails -----------------------------------------------------------------------------

/// Bounding box `[x0, y0, x1, y1]` of the pixels that differ from `bg`.
fn content_bounds(img: &RgbaImage, bg: [u8; 4]) -> Option<[u32; 4]> {
    let mut b: Option<[u32; 4]> = None;
    for y in 0..img.size[1] {
        for x in 0..img.size[0] {
            if img.pixel(x, y) != bg {
                b = Some(match b {
                    None => [x, y, x, y],
                    Some([x0, y0, x1, y1]) => [x0.min(x), y0.min(y), x1.max(x), y1.max(y)],
                });
            }
        }
    }
    b
}

/// Done-when 4 (correctness; the timing is the `thumbnail` bench): the thumbnail fits the model
/// layer from the Home view, leaves out previews, sections, overlays and highlights, and leaves
/// the user's view and the scene's highlights as they were.
#[test]
fn gpu_thumbnail_fits_home_view_and_leaves_the_views_alone() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    let (b, c) = add_part(&mut r, &gpu);
    let far = Transform::from_translation(Vec3::new(5000.0, -3000.0, 200.0));
    r.scene_mut().instance_mut(b).unwrap().transform = far;
    r.scene_mut().instance_mut(c).unwrap().transform = far;
    extras_left_out_of_thumbnails(&mut r, &gpu);
    let user_view = view(&mut r, part_camera(), ViewStyle::default());
    let before = r.view(user_view).unwrap().clone();
    let view_targets = r.vram_usage().view_targets;
    let highlights = r.scene().highlight_layer(HighlightLayer::Selected).to_vec();

    let size = [256, 256];
    let mut opts = ThumbnailOptions::new(size);
    opts.style.background = Background::Solid([0.0, 0.0, 0.0]);
    let img = RgbaImage::from_png(&r.thumbnail_with(&opts).unwrap()).unwrap();
    assert_eq!(img.size, size);
    let [x0, y0, x1, y1] = content_bounds(&img, [0, 0, 0, 255]).expect("the part is drawn");
    eprintln!("content bounds {x0},{y0} .. {x1},{y1}");
    // Fitted: inside the image with a margin, filling a good part of it, about centred.
    assert!(
        x0 > 0 && y0 > 0 && x1 < size[0] - 1 && y1 < size[1] - 1,
        "not clipped"
    );
    let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
    assert!(w.max(h) >= 150, "fills the thumbnail: {w}x{h}");
    // Centred: the model bounds' centre projects to the image centre (perspective draws the
    // near, lower part of the block larger, so the pixel bounds sit a little low).
    let cam = r.thumbnail_camera(&opts);
    let bounds = r
        .scene()
        .visible_bounds_in(amg_render::LayerMask::only(Layer::Model));
    let c = cam.project(bounds.center(), size).unwrap();
    assert!(
        (c[0] - 128.0).abs() < 1e-6 && (c[1] - 128.0).abs() < 1e-6,
        "bounds centre at {c:?}"
    );
    let (cx, cy) = (f64::from(x0 + x1) / 2.0, f64::from(y0 + y1) / 2.0);
    assert!(
        (cx - 128.0).abs() < 40.0 && (cy - 128.0).abs() < 40.0,
        "centred: {cx},{cy}"
    );
    // No overlay (pure red) and no selection highlight colour.
    let red = img
        .pixels
        .chunks_exact(4)
        .filter(|p| p[0] > 200 && p[1] < 40 && p[2] < 40)
        .count();
    assert_eq!(red, 0, "overlay drawn into the thumbnail");
    // The orange boss is whole: the section plane at z = 210 (through the box) is ignored, so
    // its top (z 220..250 in world) is drawn with the boss colour.
    let orange = img
        .pixels
        .chunks_exact(4)
        .filter(|p| u16::from(p[0]) > u16::from(p[2]) + 40)
        .count();
    assert!(
        orange > 500,
        "boss drawn with its material colour: {orange} px"
    );

    // The Home direction: the camera looks along -(1, -1, 1).
    let f = cam.forward().get();
    let home = -Vec3::new(1.0, -1.0, 1.0).normalize();
    assert!((f - home).length() < 1e-9, "{f:?}");

    // The user's view and the highlights are unchanged, and no view was left behind.
    let after = r.view(user_view).unwrap();
    assert_eq!(after.camera, before.camera);
    assert_eq!(after.style, before.style);
    assert_eq!(after.size_px(), before.size_px());
    assert_eq!(
        r.scene().highlight_layer(HighlightLayer::Selected),
        &highlights[..]
    );
    assert_eq!(
        r.vram_usage().view_targets,
        view_targets,
        "the thumbnail view is gone"
    );
}

/// The non-blocking start: `begin_thumbnail` returns at once and `try_get` delivers the PNG
/// once; with sections, overlays and highlights switched on, they show.
#[test]
fn gpu_thumbnail_begin_and_poll() {
    let Some(gpu) = gpu() else { return };
    let mut r = renderer(&gpu);
    add_part(&mut r, &gpu);
    let mut opts = ThumbnailOptions::new([128, 96]);
    opts.style.background = Background::Solid([0.0, 0.0, 0.0]);
    let plain = RgbaImage::from_png(&r.thumbnail_with(&opts).unwrap()).unwrap();

    r.scene_mut().begin_overlays().polyline(
        &[
            Point3::new(-50.0, -50.0, 0.0),
            Point3::new(50.0, 50.0, 60.0),
        ],
        LineStyle {
            width_px: 6.0,
            color: [1.0, 0.0, 0.0, 1.0],
            dash: None,
            depth: DepthMode::AlwaysOnTop,
        },
        None,
    );
    opts.overlays = true;
    let mut pending = r.begin_thumbnail(&opts).unwrap();
    let png = loop {
        if let Some(png) = pending.try_get() {
            break png.unwrap();
        }
        // `try_get` polls the device itself.
        std::thread::yield_now();
    };
    assert!(pending.try_get().is_none(), "delivered once");
    let with_overlay = RgbaImage::from_png(&png).unwrap();
    assert_eq!(with_overlay.size, [128, 96]);
    let red = |img: &RgbaImage| {
        img.pixels
            .chunks_exact(4)
            .filter(|p| p[0] > 200 && p[1] < 40 && p[2] < 40)
            .count()
    };
    assert_eq!(red(&plain), 0);
    assert!(red(&with_overlay) > 50, "overlay drawn when asked for");

    assert!(matches!(
        r.thumbnail([0, 64]),
        Err(amg_render::RenderError::InvalidData(_))
    ));
}

/// `to_png` / `from_png` round-trip exactly, and garbage is an `Image` error.
#[test]
fn png_round_trip() {
    let img = RgbaImage {
        size: [5, 3],
        pixels: (0..60).map(|i| (i * 17 % 256) as u8).collect(),
    };
    assert_eq!(RgbaImage::from_png(&img.to_png()).unwrap(), img);
    assert!(matches!(
        RgbaImage::from_png(b"\x89PNG nope"),
        Err(amg_render::RenderError::Image(_))
    ));
}
