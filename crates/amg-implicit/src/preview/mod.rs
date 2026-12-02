//! IMP-05: viewport ray-march preview of sampled SDFs (S08 design note §8).
//!
//! [`sample`](crate::sample) gives an [`SdfBricks`] grid on a job; [`RayMarcher::upload`] turns
//! it into a [`PreviewVolume`] (the CMP-02 `GpuBrickGrid` plus a per-brick Lipschitz bound of
//! the trilinear samples), and [`RayMarcher::encode`] records compute passes that write the S10
//! external layer of a view: Rgba16Float premultiplied linear colour and R32Float reversed-Z
//! NDC depth of that view's projection (0 = empty; S10 note §14).
//!
//! - **Rays** come from the view's [`CameraUniform`] (relative to the eye). Each volume gets an
//!   `index_from_rte` affine map built in f64 every frame (eye, `world_from_volume`, origin,
//!   cell), so a volume far from the world origin keeps its precision.
//! - **Empty space** is skipped by a 3D DDA over the 8³-cell bricks: pruned outside bricks are
//!   stepped over, a pruned inside brick is a hit at its entry.
//! - **Inside a stored brick** the ray is sphere traced on the trilinear samples with step
//!   `v / L_brick` (cells), where `L_brick` bounds the gradient of the trilinear interpolant
//!   of that brick (largest neighbour difference per axis, so the step never passes a root),
//!   then bisected 6 times and refined by one secant step.
//! - **Normals** are central differences of the grid (half a cell), mapped to world by
//!   `Aᵀ g`; **lighting** copies S10's studio, matcap and flat models (constants below,
//!   checked against `amg_render::shade_reference` in amg-ui's tests: `amg-implicit` cannot
//!   depend on `amg-render`).
//! - **Several volumes** are marched one dispatch each into scratch buffers (a later volume
//!   writes only where it is nearer), then one resolve pass writes the two textures.
//!
//! Rebuild policy (design note §8): [`preview_cells`] gives a coarse cell (bounds diagonal /
//! 256) for the rebuild after every edit and a fine one (diagonal / 768, at most
//! [`FINE_MAX_BRICKS`] bricks) built in the background; [`preview_request`] the matching
//! [`SampleRequest`].

use std::sync::{Arc, Mutex};

use amg_compute::f16;
use amg_compute::grid::{GpuBrickGrid, GpuEncoding, brick_grid_wgsl};
use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_jobs::gpu::{ComputePipelineDesc, Gpu, wgpu};
use rayon::prelude::*;

use crate::eval::{SampleRequest, SdfBricks};
use crate::{ImplicitError, ImplicitResult};

const MARCH_WGSL: &str = include_str!("raymarch.wgsl");
const RESOLVE_WGSL: &str = include_str!("resolve.wgsl");

/// Workgroup edge of both passes (8 × 8 pixels).
const WG: u32 = 8;
/// Bindings of the brick grid in the march shader (meta, root, tiles, data).
const GRID_BINDING: u32 = 4;
/// Smallest sphere-tracing step, cells.
const MIN_STEP_CELLS: f32 = 0.05;
/// Brick edge in cells (CMP-02).
const BRICK: usize = 8;
/// Samples per brick axis (`BrickLayout::CORNERS`).
const SPA: usize = 9;

/// Cells along the bounds diagonal of the coarse preview grid.
pub const COARSE_CELLS_PER_DIAGONAL: f64 = 256.0;
/// Cells along the bounds diagonal of the fine preview grid.
pub const FINE_CELLS_PER_DIAGONAL: f64 = 768.0;
/// Brick budget of the coarse grid (cell made larger when the bounds would need more if full).
pub const COARSE_MAX_BRICKS: f64 = 16_384.0;
/// Brick budget of the fine grid (≈ 96 MB of f16 samples if every brick were stored).
pub const FINE_MAX_BRICKS: f64 = 65_536.0;
/// Narrow band of the preview grids, cells (values are clamped to it).
pub const BAND_CELLS: f64 = 2.0;

// ---- S10 lighting constants (copied from `amg_render::shading`; amg-ui tests compare) -------

/// Direction towards the studio key light (view space, unit).
pub const KEY_DIR: [f32; 3] = [-0.453_413_4, 0.604_551_3, 0.654_930_5];
/// Irradiance of the key light (linear RGB).
pub const KEY_RGB: [f32; 3] = [2.40, 2.35, 2.28];
/// Direction towards the studio fill light (view space, unit).
pub const FILL_DIR: [f32; 3] = [0.652_418_4, -0.150_558_1, 0.742_753_3];
/// Irradiance of the fill light (linear RGB).
pub const FILL_RGB: [f32; 3] = [0.62, 0.66, 0.72];
/// Hemisphere ambient towards world +Z.
pub const SKY_RGB: [f32; 3] = [0.30, 0.33, 0.38];
/// Hemisphere ambient towards world −Z.
pub const GROUND_RGB: [f32; 3] = [0.10, 0.09, 0.08];
/// Share of the specular colour lit by the hemisphere.
pub const AMBIENT_SPECULAR: f32 = 0.5;
/// Direction towards the matcap's light (view space, unit).
pub const MATCAP_DIR: [f32; 3] = [-0.400_923_2, 0.551_269_4, 0.731_684_8];
/// Smallest roughness used.
pub const MIN_ROUGHNESS: f32 = 0.045;

/// The view's lighting model (S10 `Lighting`: studio, matcap, flat).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum PreviewLighting {
    /// PBR-lite key + fill + hemisphere.
    #[default]
    Studio,
    /// Procedural clay matcap.
    Matcap,
    /// Headlight Lambert.
    Flat,
}

impl PreviewLighting {
    fn id(self) -> u32 {
        match self {
            PreviewLighting::Studio => 0,
            PreviewLighting::Matcap => 1,
            PreviewLighting::Flat => 2,
        }
    }
}

/// Must match `amg-render/src/shaders/camera.wgsl` (viewport-rendering note §14, 240 bytes).
/// Copied, not shared: `amg-implicit` cannot depend on `amg-render`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct CameraUniform {
    /// World-to-view rotation (RTE: the eye is the origin).
    pub view_rte: [[f32; 4]; 4],
    /// View-to-clip, reversed-Z.
    pub proj: [[f32; 4]; 4],
    /// Clip-to-RTE-world.
    pub inv_view_proj_rte: [[f32; 4]; 4],
    /// High part of the eye position.
    pub eye_hi: [f32; 3],
    /// Padding.
    pub _p0: f32,
    /// Low part of the eye position.
    pub eye_lo: [f32; 3],
    /// Padding.
    pub _p1: f32,
    /// Target size, pixels.
    pub size_px: [f32; 2],
    /// World size of one pixel at 1 mm depth (orthographic: the pixel size).
    pub pixel_size_at_1mm: f32,
    /// Non-zero for an orthographic camera.
    pub ortho: u32,
}

const _: () = assert!(size_of::<CameraUniform>() == 240);

impl CameraUniform {
    /// The eye position in f64 (`eye_hi + eye_lo`).
    pub fn eye(&self) -> Point3 {
        Point3::new(
            f64::from(self.eye_hi[0]) + f64::from(self.eye_lo[0]),
            f64::from(self.eye_hi[1]) + f64::from(self.eye_lo[1]),
            f64::from(self.eye_hi[2]) + f64::from(self.eye_lo[2]),
        )
    }

    /// A perspective camera looking from `eye` at `target` (reversed-Z, infinite far plane,
    /// `near` mm), for tests and tools that run without `amg-render`. Same conventions as
    /// `amg_render::Camera::uniform`: view space x right, y up, z towards the viewer.
    pub fn perspective(
        eye: Point3,
        target: Point3,
        up: Vec3,
        fov_y: f64,
        size_px: [u32; 2],
        near: f64,
    ) -> CameraUniform {
        use amg_core::glam::{DMat4, DVec4};
        let rot = view_rotation(eye, target, up);
        let aspect = f64::from(size_px[0].max(1)) / f64::from(size_px[1].max(1));
        let f = 1.0 / (fov_y * 0.5).tan();
        let proj = DMat4::from_cols(
            DVec4::new(f / aspect, 0.0, 0.0, 0.0),
            DVec4::new(0.0, f, 0.0, 0.0),
            DVec4::new(0.0, 0.0, 0.0, -1.0),
            DVec4::new(0.0, 0.0, near, 0.0),
        );
        let h = f64::from(size_px[1].max(1));
        Self::assemble(
            eye,
            rot,
            proj,
            size_px,
            2.0 * (fov_y * 0.5).tan() / h,
            false,
        )
    }

    /// An orthographic camera (`height` mm tall view, depth range `[near, far]` mm in front
    /// of the eye, reversed-Z), for tests.
    pub fn orthographic(
        eye: Point3,
        target: Point3,
        up: Vec3,
        height: f64,
        size_px: [u32; 2],
        near: f64,
        far: f64,
    ) -> CameraUniform {
        use amg_core::glam::{DMat4, DVec4};
        let rot = view_rotation(eye, target, up);
        let aspect = f64::from(size_px[0].max(1)) / f64::from(size_px[1].max(1));
        let (hh, hw) = (height * 0.5, height * 0.5 * aspect);
        // z_view in [-far, -near] -> depth in [0, 1], 1 at near.
        let s = 1.0 / (far - near);
        let proj = DMat4::from_cols(
            DVec4::new(1.0 / hw, 0.0, 0.0, 0.0),
            DVec4::new(0.0, 1.0 / hh, 0.0, 0.0),
            DVec4::new(0.0, 0.0, s, 0.0),
            DVec4::new(0.0, 0.0, far * s, 1.0),
        );
        let h = f64::from(size_px[1].max(1));
        Self::assemble(eye, rot, proj, size_px, height / h, true)
    }

    fn assemble(
        eye: Point3,
        rot: amg_core::glam::DMat4,
        proj: amg_core::glam::DMat4,
        size_px: [u32; 2],
        pixel_size_at_1mm: f64,
        ortho: bool,
    ) -> CameraUniform {
        let hi = eye.as_vec3();
        let lo = (eye - hi.as_dvec3()).as_vec3();
        CameraUniform {
            view_rte: rot.as_mat4().to_cols_array_2d(),
            proj: proj.as_mat4().to_cols_array_2d(),
            inv_view_proj_rte: (proj * rot).inverse().as_mat4().to_cols_array_2d(),
            eye_hi: hi.to_array(),
            _p0: 0.0,
            eye_lo: lo.to_array(),
            _p1: 0.0,
            size_px: [size_px[0] as f32, size_px[1] as f32],
            pixel_size_at_1mm: pixel_size_at_1mm as f32,
            ortho: u32::from(ortho),
        }
    }
}

fn view_rotation(eye: Point3, target: Point3, up: Vec3) -> amg_core::glam::DMat4 {
    use amg_core::glam::{DMat4, DVec4};
    let fwd = (target - eye).normalize();
    let right = fwd.cross(up).normalize();
    let u = right.cross(fwd);
    // Rows: right, up, -forward.
    DMat4::from_cols(
        DVec4::new(right.x, u.x, -fwd.x, 0.0),
        DVec4::new(right.y, u.y, -fwd.y, 0.0),
        DVec4::new(right.z, u.z, -fwd.z, 0.0),
        DVec4::W,
    )
}

/// Linear RGB of a lit surface point: the CPU reference of the shader's lighting (the S10
/// formulas). `n`: unit normal facing the viewer, `v`: unit direction to the eye, `up`:
/// world +Z in view space; all in view space.
pub fn shade_reference(
    lighting: PreviewLighting,
    base: [f32; 3],
    metallic: f32,
    roughness: f32,
    n: [f32; 3],
    v: [f32; 3],
    up: [f32; 3],
) -> [f32; 3] {
    use amg_core::glam::Vec3 as F3;
    let (n, v, up, base) = (
        F3::from_array(n),
        F3::from_array(v),
        F3::from_array(up),
        F3::from_array(base),
    );
    let rgb = match lighting {
        PreviewLighting::Flat => base * (0.12 + 0.88 * n.dot(v).max(0.0)),
        PreviewLighting::Matcap => {
            let l = F3::from_array(MATCAP_DIR);
            let wrap = ((n.dot(l) + 0.35) / 1.35).clamp(0.0, 1.0);
            let h = (l + F3::Z).normalize();
            let s = n.dot(h).max(0.0);
            let s16 = s.powi(16);
            let spec = s16 * s16 * s16 * 0.35;
            let e = 1.0 - n.z.clamp(0.0, 1.0);
            base * (0.10 + 0.85 * wrap * wrap) + F3::splat(spec + e * e * e * 0.18)
        }
        PreviewLighting::Studio => {
            let metallic = metallic.clamp(0.0, 1.0);
            let r = roughness.clamp(MIN_ROUGHNESS, 1.0);
            let a = r * r;
            let a2 = a * a;
            let diffuse = base * (1.0 - metallic);
            let f0 = F3::splat(0.04).lerp(base, metallic);
            let nv = n.dot(v).max(1e-4);
            let k = a * 0.5;
            let gv = nv / (nv * (1.0 - k) + k);
            let mut out = F3::ZERO;
            for (dir, rgb) in [(KEY_DIR, KEY_RGB), (FILL_DIR, FILL_RGB)] {
                let l = F3::from_array(dir);
                let nl = n.dot(l).max(0.0);
                let h = (l + v).normalize();
                let nh = n.dot(h).max(0.0);
                let vh = v.dot(h).max(0.0);
                let fresnel = f0 + (F3::ONE - f0) * (1.0 - vh).powi(5);
                let d = nh * nh * (a2 - 1.0) + 1.0;
                let ggx = a2 / (std::f32::consts::PI * d * d);
                let g = gv * (nl / (nl * (1.0 - k) + k));
                let spec = fresnel * (ggx * g / (4.0 * nl * nv).max(1e-4));
                let brdf = diffuse * (F3::ONE - fresnel) / std::f32::consts::PI + spec;
                out += brdf * F3::from_array(rgb) * nl;
            }
            let t = 0.5 + 0.5 * n.dot(up);
            let hemi = F3::from_array(GROUND_RGB).lerp(F3::from_array(SKY_RGB), t);
            out + hemi * (diffuse + f0 * AMBIENT_SPECULAR)
        }
    };
    rgb.to_array()
}

fn wgsl_vec3(name: &str, v: [f32; 3]) -> String {
    format!(
        "const {name}: vec3<f32> = vec3<f32>({:?}, {:?}, {:?});\n",
        v[0], v[1], v[2]
    )
}

fn lighting_wgsl() -> String {
    let mut s = String::new();
    s.push_str(&wgsl_vec3("KEY_DIR", KEY_DIR));
    s.push_str(&wgsl_vec3("KEY_RGB", KEY_RGB));
    s.push_str(&wgsl_vec3("FILL_DIR", FILL_DIR));
    s.push_str(&wgsl_vec3("FILL_RGB", FILL_RGB));
    s.push_str(&wgsl_vec3("SKY_RGB", SKY_RGB));
    s.push_str(&wgsl_vec3("GROUND_RGB", GROUND_RGB));
    s.push_str(&wgsl_vec3("MATCAP_DIR", MATCAP_DIR));
    s.push_str(&format!(
        "const AMBIENT_SPECULAR: f32 = {AMBIENT_SPECULAR:?};\nconst MIN_ROUGHNESS: f32 = {MIN_ROUGHNESS:?};\n"
    ));
    s
}

/// The full ray-march shader source (lighting constants, brick grid accessors, kernel).
pub fn march_wgsl() -> String {
    format!(
        "{}{}{MARCH_WGSL}",
        lighting_wgsl(),
        brick_grid_wgsl(0, GRID_BINDING, GpuEncoding::F16Packed, false)
    )
}

// ---- rebuild policy ----------------------------------------------------------------------

/// Cell sizes of the two preview grids of a body with `bounds` (design note §8).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PreviewCells {
    /// Rebuilt after every edit: diagonal / [`COARSE_CELLS_PER_DIAGONAL`], larger when the
    /// bounds filled with bricks would exceed [`COARSE_MAX_BRICKS`].
    pub coarse: f64,
    /// Built in the background afterwards: diagonal / [`FINE_CELLS_PER_DIAGONAL`], larger
    /// when the bounds filled with bricks would exceed [`FINE_MAX_BRICKS`].
    pub fine: f64,
}

/// [`PreviewCells`] of `bounds`; `None` for empty or non-finite bounds.
pub fn preview_cells(bounds: Aabb3) -> Option<PreviewCells> {
    if bounds.is_empty() {
        return None;
    }
    let s = bounds.size();
    let diag = s.length();
    if !(diag.is_finite() && diag > 0.0) {
        return None;
    }
    // A flat body still gets a slab one brick thick.
    let vol = s.x.max(diag * 1e-3) * s.y.max(diag * 1e-3) * s.z.max(diag * 1e-3);
    let cell_for = |max_bricks: f64| (vol / max_bricks).cbrt() / BRICK as f64;
    Some(PreviewCells {
        coarse: (diag / COARSE_CELLS_PER_DIAGONAL).max(cell_for(COARSE_MAX_BRICKS)),
        fine: (diag / FINE_CELLS_PER_DIAGONAL).max(cell_for(FINE_MAX_BRICKS)),
    })
}

/// The sample request of a preview grid: `bounds` grown by the band plus one cell, band
/// [`BAND_CELLS`] cells.
pub fn preview_request(bounds: Aabb3, cell: f64) -> SampleRequest {
    let band = BAND_CELLS * cell;
    SampleRequest {
        bounds: bounds.expanded(band + cell),
        cell_size: cell,
        band,
    }
}

/// Per stored brick (pool order, as uploaded): a bound of the gradient of its trilinear
/// interpolant, in cells per cell: `|(Dx, Dy, Dz)|` with `D` the largest difference between
/// neighbouring samples along each axis (each partial derivative of a trilinear patch is a
/// convex combination of those differences).
pub fn brick_lipschitz(bricks: &SdfBricks) -> Vec<f32> {
    let data: Vec<&[f16]> = bricks.grid().bricks().map(|(_, s)| s).collect();
    data.par_iter()
        .map(|s| {
            let v = |x: usize, y: usize, z: usize| s[x + SPA * (y + SPA * z)].to_f32();
            let mut d = [0.0f32; 3];
            for z in 0..SPA {
                for y in 0..SPA {
                    for x in 0..SPA {
                        let c = v(x, y, z);
                        if x + 1 < SPA {
                            d[0] = d[0].max((v(x + 1, y, z) - c).abs());
                        }
                        if y + 1 < SPA {
                            d[1] = d[1].max((v(x, y + 1, z) - c).abs());
                        }
                        if z + 1 < SPA {
                            d[2] = d[2].max((v(x, y, z + 1) - c).abs());
                        }
                    }
                }
            }
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
        })
        .collect()
}

// ---- GPU state -----------------------------------------------------------------------------

/// GPU copy of an [`SdfBricks`] for the ray march: the brick grid, the per-brick Lipschitz
/// bounds, placement and colour.
#[derive(Clone)]
pub struct PreviewVolume {
    grid: Arc<GpuBrickGrid>,
    brick_l: Arc<wgpu::Buffer>,
    origin: Point3,
    cell: f64,
    dims: [i32; 3],
    clamp: f64,
    world_from_volume: Transform,
    color: [f32; 4],
    metallic: f32,
    roughness: f32,
    bricks: usize,
}

impl std::fmt::Debug for PreviewVolume {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreviewVolume")
            .field("origin", &self.origin)
            .field("cell", &self.cell)
            .field("dims", &self.dims)
            .field("bricks", &self.bricks)
            .finish_non_exhaustive()
    }
}

impl PreviewVolume {
    /// Cell size of the grid, mm.
    pub fn cell_size(&self) -> f64 {
        self.cell
    }

    /// Stored bricks.
    pub fn brick_count(&self) -> usize {
        self.bricks
    }

    /// GPU bytes (index, payload, Lipschitz bounds).
    pub fn gpu_bytes(&self) -> u64 {
        self.grid.index_bytes() + self.grid.data_bytes() + self.brick_l.size()
    }

    /// Placement of the volume in the world.
    pub fn world_from_volume(&self) -> Transform {
        self.world_from_volume
    }

    /// Moves the volume (an occurrence transform change needs no new upload).
    pub fn set_world_from_volume(&mut self, xf: Transform) {
        self.world_from_volume = xf;
    }

    /// Base colour (linear RGB, opacity in `a`).
    pub fn color(&self) -> [f32; 4] {
        self.color
    }

    /// Changes the colour (no new upload).
    pub fn set_color(&mut self, color: [f32; 4]) {
        self.color = color;
    }

    /// Sets the PBR parameters of the studio lighting (defaults 0 and 0.5).
    pub fn set_material(&mut self, metallic: f32, roughness: f32) {
        self.metallic = metallic;
        self.roughness = roughness;
    }

    /// World bounds of the grid box.
    pub fn world_bounds(&self) -> Aabb3 {
        let max = self.origin
            + Vec3::new(
                f64::from(self.dims[0]),
                f64::from(self.dims[1]),
                f64::from(self.dims[2]),
            ) * self.cell;
        let mut b = Aabb3::EMPTY;
        for i in 0..8 {
            let p = Point3::new(
                if i & 1 == 0 { self.origin.x } else { max.x },
                if i & 2 == 0 { self.origin.y } else { max.y },
                if i & 4 == 0 { self.origin.z } else { max.z },
            );
            b.include_point(self.world_from_volume.transform_point3(p));
        }
        b
    }

    /// The `Vol` uniform for a camera at `eye`.
    fn uniform(&self, eye: Point3, size: [u32; 2], lighting: u32, first: bool) -> VolUniform {
        let inv = self.world_from_volume.inverse();
        let a = inv.matrix3 * (1.0 / self.cell);
        let t = (inv.transform_point3(eye) - self.origin) / self.cell;
        let col = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32, 0.0];
        VolUniform {
            a0: col(a.x_axis),
            a1: col(a.y_axis),
            a2: col(a.z_axis),
            t: col(t),
            dims: [
                self.dims[0] as f32,
                self.dims[1] as f32,
                self.dims[2] as f32,
                self.clamp as f32,
            ],
            color: self.color,
            mat: [self.metallic, self.roughness, MIN_STEP_CELLS, 0.0],
            misc: [size[0], size[1], lighting, u32::from(first)],
        }
    }
}

/// The `Vol` uniform of `raymarch.wgsl` (128 bytes).
#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
struct VolUniform {
    a0: [f32; 4],
    a1: [f32; 4],
    a2: [f32; 4],
    t: [f32; 4],
    dims: [f32; 4],
    color: [f32; 4],
    mat: [f32; 4],
    misc: [u32; 4],
}

/// Per-view scratch: the march output before the resolve.
struct Scratch {
    size: [u32; 2],
    depth: wgpu::Buffer,
    color: wgpu::Buffer,
}

/// Options of [`RayMarcher::encode_with`].
#[derive(Clone, Copy, Debug, Default)]
pub struct MarchOptions<'a> {
    /// The view's lighting model.
    pub lighting: PreviewLighting,
    /// Profiling: timestamps written at the start of the first pass (`index`) and the end of
    /// the last one (`index + 1`). The device needs `TIMESTAMP_QUERY`.
    pub timestamps: Option<(&'a wgpu::QuerySet, u32)>,
}

/// The two textures of an external layer for one view size (colour Rgba16Float, depth
/// R32Float), usable as storage (the march) and sampled textures (the S10 composite).
#[derive(Debug)]
pub struct PreviewTargets {
    /// Size, pixels.
    pub size_px: [u32; 2],
    /// Premultiplied linear colour.
    pub color: wgpu::Texture,
    /// Reversed-Z NDC depth, 0 = empty.
    pub depth: wgpu::Texture,
    /// View of `color`.
    pub color_view: wgpu::TextureView,
    /// View of `depth`.
    pub depth_view: wgpu::TextureView,
}

impl PreviewTargets {
    /// Allocates both textures (`TEXTURE_BINDING | STORAGE_BINDING | COPY_SRC`).
    pub fn new(gpu: &Gpu, size_px: [u32; 2]) -> PreviewTargets {
        let make = |label: &str, format: wgpu::TextureFormat| {
            gpu.device().create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width: size_px[0].max(1),
                    height: size_px[1].max(1),
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::TEXTURE_BINDING
                    | wgpu::TextureUsages::STORAGE_BINDING
                    | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            })
        };
        let color = make("implicit preview colour", wgpu::TextureFormat::Rgba16Float);
        let depth = make("implicit preview depth", wgpu::TextureFormat::R32Float);
        let color_view = color.create_view(&wgpu::TextureViewDescriptor::default());
        let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());
        PreviewTargets {
            size_px,
            color,
            depth,
            color_view,
            depth_view,
        }
    }

    /// Reads both textures back (blocking: job threads, tests and tools): premultiplied
    /// colour and depth per pixel, row-major from the top-left. Submits the work recorded so
    /// far on the queue first.
    ///
    /// # Errors
    /// [`ImplicitError::Gpu`] on device loss or a failed map.
    pub fn read(&self, gpu: &Gpu) -> ImplicitResult<(Vec<[f32; 4]>, Vec<f32>)> {
        let [w, h] = self.size_px;
        let rows = |bpp: u32| {
            let unpadded = w * bpp;
            let padded = unpadded.div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
                * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
            (unpadded as usize, padded)
        };
        let copy = |tex: &wgpu::Texture, bpp: u32| -> ImplicitResult<Vec<u8>> {
            let (unpadded, padded) = rows(bpp);
            let size = u64::from(padded) * u64::from(h);
            let buf = gpu.device().create_buffer(&wgpu::BufferDescriptor {
                label: Some("implicit preview readback"),
                size,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            });
            let mut enc = gpu
                .device()
                .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
            enc.copy_texture_to_buffer(
                tex.as_image_copy(),
                wgpu::TexelCopyBufferInfo {
                    buffer: &buf,
                    layout: wgpu::TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(padded),
                        rows_per_image: Some(h),
                    },
                },
                wgpu::Extent3d {
                    width: w,
                    height: h,
                    depth_or_array_layers: 1,
                },
            );
            gpu.queue().submit([enc.finish()]);
            let bytes = gpu.readback::<u8>(&buf, 0..size).wait().map_err(gpu_err)?;
            let mut out = Vec::with_capacity(unpadded * h as usize);
            for row in bytes.chunks_exact(padded as usize) {
                out.extend_from_slice(&row[..unpadded]);
            }
            Ok(out)
        };
        let c = copy(&self.color, 8)?;
        let d = copy(&self.depth, 4)?;
        let color = c
            .chunks_exact(8)
            .map(|p| {
                let ch = |i: usize| f16::from_le_bytes([p[2 * i], p[2 * i + 1]]).to_f32();
                [ch(0), ch(1), ch(2), ch(3)]
            })
            .collect();
        let depth = d
            .chunks_exact(4)
            .map(|p| f32::from_le_bytes([p[0], p[1], p[2], p[3]]))
            .collect();
        Ok((color, depth))
    }
}

/// The ray-march pipelines (created once; volumes and cameras only change buffers).
pub struct RayMarcher {
    gpu: Arc<Gpu>,
    march: Arc<wgpu::ComputePipeline>,
    resolve: Arc<wgpu::ComputePipeline>,
    scratch: Mutex<Option<Scratch>>,
}

impl std::fmt::Debug for RayMarcher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RayMarcher").finish_non_exhaustive()
    }
}

fn gpu_err(e: impl std::fmt::Display) -> ImplicitError {
    ImplicitError::Gpu(e.to_string())
}

impl RayMarcher {
    /// Creates the two pipelines (`march`, `resolve`) through the device's pipeline cache.
    ///
    /// # Errors
    /// [`ImplicitError::Gpu`] when a shader does not compile or the device is lost.
    pub fn new(gpu: &Arc<Gpu>) -> ImplicitResult<Self> {
        let src = march_wgsl();
        let march = gpu
            .compute_pipeline(&ComputePipelineDesc {
                label: "implicit ray march",
                wgsl: &src,
                entry_point: "march",
                constants: &[],
                zero_init_workgroup_memory: true,
            })
            .map_err(gpu_err)?;
        let resolve = gpu
            .compute_pipeline(&ComputePipelineDesc {
                label: "implicit ray march resolve",
                wgsl: RESOLVE_WGSL,
                entry_point: "resolve",
                constants: &[],
                zero_init_workgroup_memory: true,
            })
            .map_err(gpu_err)?;
        Ok(RayMarcher {
            gpu: Arc::clone(gpu),
            march,
            resolve,
            scratch: Mutex::new(None),
        })
    }

    /// The device.
    pub fn gpu(&self) -> &Arc<Gpu> {
        &self.gpu
    }

    /// Uploads `bricks` (job threads: computes the per-brick bounds, then copies the grid).
    ///
    /// # Errors
    /// [`ImplicitError::Gpu`] when a buffer exceeds the device limits.
    pub fn upload(
        &self,
        gpu: &Gpu,
        bricks: &SdfBricks,
        world_from_volume: Transform,
        color: [f32; 4],
    ) -> ImplicitResult<PreviewVolume> {
        let mut l = brick_lipschitz(bricks);
        if l.is_empty() {
            // wgpu refuses empty storage bindings.
            l.push(0.0);
        }
        let grid = GpuBrickGrid::upload(gpu, bricks.grid()).map_err(gpu_err)?;
        let brick_l = gpu.device().create_buffer(&wgpu::BufferDescriptor {
            label: Some("implicit preview brick bounds"),
            size: (l.len() * 4) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        gpu.queue()
            .write_buffer(&brick_l, 0, bytemuck::cast_slice(&l));
        Ok(PreviewVolume {
            grid: Arc::new(grid),
            brick_l: Arc::new(brick_l),
            origin: bricks.origin(),
            cell: bricks.cell_size(),
            dims: bricks.dims(),
            clamp: bricks.clamp(),
            world_from_volume,
            color,
            metallic: 0.0,
            roughness: 0.5,
            bricks: bricks.brick_count(),
        })
    }

    /// Records the ray march of `volumes` for the view `cam` into `enc`: writes the external
    /// layer textures `color` (Rgba16Float, premultiplied) and `depth` (R32Float reversed-Z,
    /// 0 = empty), both `size_px` and created with `STORAGE_BINDING` (see
    /// [`PreviewTargets`]). Studio lighting.
    pub fn encode(
        &self,
        enc: &mut wgpu::CommandEncoder,
        cam: &CameraUniform,
        volumes: &[&PreviewVolume],
        color: &wgpu::TextureView,
        depth: &wgpu::TextureView,
        size_px: [u32; 2],
    ) {
        self.encode_with(
            enc,
            cam,
            volumes,
            color,
            depth,
            size_px,
            &MarchOptions::default(),
        );
    }

    /// [`RayMarcher::encode`] with a lighting model and optional timestamps.
    #[allow(
        clippy::too_many_arguments,
        reason = "the S08 encode signature plus options"
    )]
    pub fn encode_with(
        &self,
        enc: &mut wgpu::CommandEncoder,
        cam: &CameraUniform,
        volumes: &[&PreviewVolume],
        color: &wgpu::TextureView,
        depth: &wgpu::TextureView,
        size_px: [u32; 2],
        opts: &MarchOptions<'_>,
    ) {
        use wgpu::util::DeviceExt as _;
        let [w, h] = size_px;
        if w == 0 || h == 0 {
            return;
        }
        let device = self.gpu.device();
        let pixels = u64::from(w) * u64::from(h);
        let mut guard = self
            .scratch
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if guard.as_ref().is_none_or(|s| s.size != size_px) {
            let buf = |label: &str, bytes: u64| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(label),
                    size: bytes,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            };
            *guard = Some(Scratch {
                size: size_px,
                depth: buf("implicit preview depth scratch", pixels * 4),
                color: buf("implicit preview colour scratch", pixels * 8),
            });
        }
        let Some(scratch) = guard.as_ref() else {
            return;
        };
        let groups = [w.div_ceil(WG), h.div_ceil(WG), 1];
        // Fresh small uniforms per call: several views may be encoded before one submit.
        let cam_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("implicit preview camera"),
            contents: bytemuck::bytes_of(cam),
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let eye = cam.eye();
        let march_layout = self.march.get_bind_group_layout(0);
        let n_passes = volumes.len() + 1;
        let ts_writes = |pass: usize| {
            opts.timestamps.and_then(|(set, index)| {
                let begin = (pass == 0).then_some(index);
                let end = (pass + 1 == n_passes).then_some(index + 1);
                (begin.is_some() || end.is_some()).then_some(wgpu::ComputePassTimestampWrites {
                    query_set: set,
                    beginning_of_pass_write_index: begin,
                    end_of_pass_write_index: end,
                })
            })
        };
        let mut pass_index = 0;
        if volumes.is_empty() {
            enc.clear_buffer(&scratch.depth, 0, None);
        }
        for (i, v) in volumes.iter().enumerate() {
            let u = v.uniform(eye, size_px, opts.lighting.id(), i == 0);
            let vol_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("implicit preview volume"),
                contents: bytemuck::bytes_of(&u),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let [meta, root, tiles, data] = v.grid.bindings();
            let entries = [
                (0, cam_buf.as_entire_binding()),
                (1, vol_buf.as_entire_binding()),
                (2, scratch.depth.as_entire_binding()),
                (3, scratch.color.as_entire_binding()),
                (GRID_BINDING, meta),
                (GRID_BINDING + 1, root),
                (GRID_BINDING + 2, tiles),
                (GRID_BINDING + 3, data),
                (8, v.brick_l.as_entire_binding()),
            ];
            let entries: Vec<wgpu::BindGroupEntry<'_>> = entries
                .into_iter()
                .map(|(binding, resource)| wgpu::BindGroupEntry { binding, resource })
                .collect();
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("implicit ray march"),
                layout: &march_layout,
                entries: &entries,
            });
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("implicit ray march"),
                timestamp_writes: ts_writes(pass_index),
            });
            pass_index += 1;
            pass.set_pipeline(&self.march);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(groups[0], groups[1], groups[2]);
        }
        let size_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("implicit preview size"),
            contents: bytemuck::bytes_of(&[w, h, 0u32, 0u32]),
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("implicit ray march resolve"),
            layout: &self.resolve.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: size_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: scratch.depth.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: scratch.color.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(color),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(depth),
                },
            ],
        });
        let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("implicit ray march resolve"),
            timestamp_writes: ts_writes(pass_index),
        });
        pass.set_pipeline(&self.resolve);
        pass.set_bind_group(0, &bind, &[]);
        pass.dispatch_workgroups(groups[0], groups[1], groups[2]);
    }
}

#[cfg(test)]
#[allow(
    clippy::float_cmp,
    clippy::expect_used,
    reason = "tests: exact by construction"
)]
mod tests {
    use super::*;

    #[test]
    fn camera_uniform_layout_matches_the_s10_camera_block() {
        // Offsets of camera.wgsl: 0, 64, 128, 192, 208, 224, 232, 236.
        let u = CameraUniform::default();
        let base = std::ptr::from_ref(&u) as usize;
        assert_eq!(std::ptr::from_ref(&u.view_rte) as usize - base, 0);
        assert_eq!(std::ptr::from_ref(&u.proj) as usize - base, 64);
        assert_eq!(
            std::ptr::from_ref(&u.inv_view_proj_rte) as usize - base,
            128
        );
        assert_eq!(std::ptr::from_ref(&u.eye_hi) as usize - base, 192);
        assert_eq!(std::ptr::from_ref(&u.eye_lo) as usize - base, 208);
        assert_eq!(std::ptr::from_ref(&u.size_px) as usize - base, 224);
        assert_eq!(
            std::ptr::from_ref(&u.pixel_size_at_1mm) as usize - base,
            232
        );
        assert_eq!(std::ptr::from_ref(&u.ortho) as usize - base, 236);
        assert_eq!(size_of::<VolUniform>(), 128);
    }

    #[test]
    fn preview_cells_follow_the_diagonal_and_the_brick_budget() {
        // R2 bounds: 100 × 60 × 40 mm, diagonal 123.3 mm.
        let r2 = Aabb3::new(
            Point3::new(-50.0, -30.0, -20.0),
            Point3::new(50.0, 30.0, 20.0),
        );
        let c = preview_cells(r2).expect("finite");
        let diag = r2.size().length();
        assert!((c.coarse - diag / 256.0).abs() < 1e-12, "{c:?}");
        // Fine: the brick budget wins over diagonal / 768 (0.16 mm).
        let budget = (240_000.0f64 / FINE_MAX_BRICKS).cbrt() / 8.0;
        assert!((c.fine - budget).abs() < 1e-12, "{c:?}");
        assert!(c.fine > diag / 768.0);
        // A thin plate keeps its cells finite.
        let plate = Aabb3::new(Point3::ZERO, Point3::new(100.0, 100.0, 0.0));
        let p = preview_cells(plate).expect("finite");
        assert!(p.coarse.is_finite() && p.coarse > 0.0 && p.fine <= p.coarse);
        assert!(preview_cells(Aabb3::EMPTY).is_none());
        let req = preview_request(r2, 0.5);
        assert_eq!(req.band, 1.0);
        assert_eq!(req.bounds.min, Point3::new(-51.5, -31.5, -21.5));
    }

    #[test]
    fn march_shader_has_the_lighting_constants_and_the_grid_accessors() {
        let s = march_wgsl();
        for name in [
            "KEY_DIR",
            "FILL_RGB",
            "MATCAP_DIR",
            "MIN_ROUGHNESS",
            "fn bg_trilinear",
        ] {
            assert!(s.contains(name), "{name}");
        }
    }

    #[test]
    fn perspective_camera_round_trips_through_the_inverse() {
        use amg_core::glam::{Mat4, Vec4};
        let cam = CameraUniform::perspective(
            Point3::new(100.0, -80.0, 60.0),
            Point3::ZERO,
            Vec3::Z,
            0.7,
            [640, 360],
            0.1,
        );
        let vp = Mat4::from_cols_array_2d(&cam.proj) * Mat4::from_cols_array_2d(&cam.view_rte);
        let inv = Mat4::from_cols_array_2d(&cam.inv_view_proj_rte);
        // The target projects to the centre with a depth in (0, 1).
        let t = -cam.eye().as_vec3();
        let c = vp * Vec4::new(t.x, t.y, t.z, 1.0);
        let ndc = c / c.w;
        assert!(ndc.x.abs() < 1e-5 && ndc.y.abs() < 1e-5, "{ndc}");
        assert!(ndc.z > 0.0 && ndc.z < 1.0);
        let back = inv * ndc;
        let back = back / back.w;
        assert!((back.truncate() - t).length() < 1e-3, "{back}");
    }
}
