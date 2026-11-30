//! Wall thickness (MESH-11): per vertex, the distance to the opposite wall along a cone of
//! inward rays.
//!
//! For vertex `v` with angle-weighted normal `n` (outward; flipped for an inverted mesh), rays
//! leave `p_v` along `−n` and along `rays_per_vertex − 1` directions on a cone of half-angle
//! `cone_half_angle` around it. A ray's hit counts when its face is not in the 1-ring of `v`
//! (does not use `v`), lies further than a small `t_min` (1e-5 × bbox diagonal, so unwelded
//! seams do not read as zero) and is seen from inside the solid (its outward normal points
//! along the ray). The vertex's thickness is the smallest such hit distance, or
//! `f64::INFINITY` when no ray finds one within `max_distance`.
//!
//! On a flat wall the axial ray is the perpendicular, so a plate of thickness `h` reads `h`;
//! the slanted rays only matter where the opposite wall is closer off-axis (ribs, fillets,
//! thin edges).
//!
//! Two backends give the same field within float tolerance: the CPU path traverses the MESH-03
//! BVH in f64 (rayon), the GPU path runs `thickness.wgsl` on the shared FND-09 device over the
//! same BVH (f32, positions rebased to the bounds centre). [`ComputeBackend::Auto`] uses the GPU
//! when one is given and the mesh fits its limits, else the CPU.

mod gpu;

use std::sync::atomic::{AtomicUsize, Ordering};

use amg_core::{Point3, Ray3, Vec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;
use rayon::prelude::*;

use crate::error::{MeshError, MeshResult};
use crate::indexed::NormalWeighting;
use crate::spatial::MeshSpatial;

/// Where a computation runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ComputeBackend {
    /// The GPU when one is given and usable, else the CPU.
    #[default]
    Auto,
    /// Always the CPU.
    Cpu,
    /// Always the GPU; an error if none is given or the mesh does not fit.
    Gpu,
}

/// Wall-thickness options.
#[derive(Clone, Debug, PartialEq)]
pub struct ThicknessOpts {
    /// Longest ray, mm. Not finite or `<= 0`: the bounds diagonal.
    pub max_distance: f64,
    /// Half-angle of the ray cone around `−n`, radians (default 15°), in `[0, 80°]`.
    pub cone_half_angle: f64,
    /// Rays per vertex, the axial one included (default 9 = 1 + 8), in `1..=64`.
    pub rays_per_vertex: u32,
    /// Where it runs.
    pub backend: ComputeBackend,
}

impl Default for ThicknessOpts {
    fn default() -> Self {
        ThicknessOpts {
            max_distance: f64::INFINITY,
            cone_half_angle: 15f64.to_radians(),
            rays_per_vertex: 9,
            backend: ComputeBackend::Auto,
        }
    }
}

/// A wall-thickness field and where it was computed.
#[derive(Clone, Debug, PartialEq)]
pub struct ThicknessField {
    /// Thickness per vertex, mm; `f64::INFINITY` where no opposite wall was found (and for
    /// unreferenced vertices).
    pub values: Vec<f64>,
    /// [`ComputeBackend::Cpu`] or [`ComputeBackend::Gpu`].
    pub backend: ComputeBackend,
}

impl ThicknessField {
    /// Smallest finite value, if any.
    pub fn min(&self) -> Option<f64> {
        self.values
            .iter()
            .copied()
            .filter(|v| v.is_finite())
            .min_by(f64::total_cmp)
    }

    /// Largest finite value, if any.
    pub fn max(&self) -> Option<f64> {
        self.values
            .iter()
            .copied()
            .filter(|v| v.is_finite())
            .max_by(f64::total_cmp)
    }

    /// Number of vertices thinner than `threshold`.
    pub fn count_below(&self, threshold: f64) -> usize {
        self.values.iter().filter(|&&v| v < threshold).count()
    }
}

/// Per-vertex thickness in mm; `f64::INFINITY` where no opposite surface lies within
/// `max_distance` (see the module docs). Runs on `gpu` per `opts.backend`; progress and
/// cancellation through `ctx`.
///
/// # Errors
/// [`MeshError::InvalidOption`] for options out of range; [`MeshError::Gpu`] when
/// [`ComputeBackend::Gpu`] is asked without a usable device; [`MeshError::Cancelled`].
pub fn wall_thickness(
    s: &MeshSpatial,
    opts: &ThicknessOpts,
    gpu: Option<&Gpu>,
    ctx: &JobCtx,
) -> MeshResult<Vec<f64>> {
    wall_thickness_field(s, opts, gpu, ctx).map(|f| f.values)
}

/// [`wall_thickness`] that also reports the backend used.
///
/// # Errors
/// As [`wall_thickness`].
pub fn wall_thickness_field(
    s: &MeshSpatial,
    opts: &ThicknessOpts,
    gpu: Option<&Gpu>,
    ctx: &JobCtx,
) -> MeshResult<ThicknessField> {
    let prep = Prep::new(s, opts, ctx)?;
    let use_gpu = match opts.backend {
        ComputeBackend::Cpu => None,
        ComputeBackend::Gpu => {
            let g = gpu.ok_or_else(|| MeshError::Gpu("no GPU device".into()))?;
            gpu::check(g, s)?;
            Some(g)
        }
        ComputeBackend::Auto => gpu.filter(|g| gpu::check(g, s).is_ok()),
    };
    if let Some(g) = use_gpu {
        match gpu::run(g, s, &prep, ctx) {
            Ok(values) => {
                return Ok(ThicknessField {
                    values,
                    backend: ComputeBackend::Gpu,
                });
            }
            Err(MeshError::Cancelled) => return Err(MeshError::Cancelled),
            Err(e) if opts.backend == ComputeBackend::Gpu => return Err(e),
            // Auto: a failed device (lost, out of memory) falls back to the CPU.
            Err(_) => {}
        }
    }
    let values = cpu(s, &prep, ctx)?;
    Ok(ThicknessField {
        values,
        backend: ComputeBackend::Cpu,
    })
}

/// What both backends share: normals, orientation and the ray set.
pub(crate) struct Prep {
    /// Unit vertex normals, pointing out of the solid (zero: no thickness).
    pub normals: Vec<Vec3>,
    /// `+1` for an outward mesh, `−1` for an inverted one (faces seen from inside).
    pub orient: f64,
    pub t_min: f64,
    pub t_max: f64,
    pub cos_a: f64,
    pub sin_a: f64,
    pub rays: u32,
}

impl Prep {
    fn new(s: &MeshSpatial, opts: &ThicknessOpts, ctx: &JobCtx) -> MeshResult<Prep> {
        let a = opts.cone_half_angle;
        if !(0.0..=80f64.to_radians()).contains(&a) {
            return Err(MeshError::InvalidOption {
                name: "cone_half_angle",
                reason: format!("{a} rad is outside [0, 80°]"),
            });
        }
        if !(1..=64).contains(&opts.rays_per_vertex) {
            return Err(MeshError::InvalidOption {
                name: "rays_per_vertex",
                reason: format!("{} is outside 1..=64", opts.rays_per_vertex),
            });
        }
        let m = s.mesh();
        let diag = m.aabb().diagonal();
        let diag = if diag.is_finite() { diag } else { 0.0 };
        let t_max = if opts.max_distance.is_finite() && opts.max_distance > 0.0 {
            opts.max_distance
        } else {
            diag.max(f64::MIN_POSITIVE)
        };
        ctx.checkpoint()?;
        let orient = if m.signed_volume() < 0.0 { -1.0 } else { 1.0 };
        let mut normals = m.vertex_normals(NormalWeighting::Angle);
        if orient < 0.0 {
            normals.par_iter_mut().for_each(|n| *n = -*n);
        }
        ctx.checkpoint()?;
        Ok(Prep {
            normals,
            orient,
            t_min: 1e-5 * diag,
            t_max,
            cos_a: a.cos(),
            sin_a: a.sin(),
            rays: if a == 0.0 { 1 } else { opts.rays_per_vertex },
        })
    }

    /// Ray directions of a vertex with unit normal `n`: `−n` first, then the cone.
    pub(crate) fn directions(&self, n: Vec3, out: &mut Vec<Vec3>) {
        out.clear();
        let d0 = -n;
        out.push(d0);
        let ring = self.rays.saturating_sub(1);
        if ring == 0 {
            return;
        }
        let (u, w) = onb(d0);
        for k in 0..ring {
            let phi = std::f64::consts::TAU * f64::from(k) / f64::from(ring);
            let d = self.cos_a * d0 + self.sin_a * (phi.cos() * u + phi.sin() * w);
            out.push(d.normalize());
        }
    }
}

/// Duff et al. (2017) branchless orthonormal basis `(u, w)` around unit `n` (the WGSL twin is
/// in `thickness.wgsl`).
fn onb(n: Vec3) -> (Vec3, Vec3) {
    let sign = if n.z >= 0.0 { 1.0 } else { -1.0 };
    let a = -1.0 / (sign + n.z);
    let b = n.x * n.y * a;
    (
        Vec3::new(1.0 + sign * n.x * n.x * a, sign * b, -sign * n.x),
        Vec3::new(b, sign + n.y * n.y * a, -n.y),
    )
}

/// Vertices per CPU work item (cancellation and progress granularity).
const CPU_CHUNK: usize = 2048;

fn cpu(s: &MeshSpatial, prep: &Prep, ctx: &JobCtx) -> MeshResult<Vec<f64>> {
    let n = prep.normals.len();
    let mut out = vec![f64::INFINITY; n];
    let done = AtomicUsize::new(0);
    out.par_chunks_mut(CPU_CHUNK)
        .enumerate()
        .for_each_init(Vec::new, |dirs, (c, chunk)| {
            if ctx.is_cancelled() {
                return;
            }
            let first = c * CPU_CHUNK;
            for (k, slot) in chunk.iter_mut().enumerate() {
                *slot = cpu_vertex(s, prep, (first + k) as u32, dirs);
            }
            let d = done.fetch_add(chunk.len(), Ordering::Relaxed) + chunk.len();
            ctx.progress(d as f32 / n.max(1) as f32);
        });
    ctx.checkpoint()?;
    Ok(out)
}

/// The thickness of vertex `v` (CPU twin of the kernel's `main`).
fn cpu_vertex(s: &MeshSpatial, prep: &Prep, v: u32, dirs: &mut Vec<Vec3>) -> f64 {
    let n = prep.normals[v as usize];
    if n.length_squared() < 0.25 {
        return f64::INFINITY;
    }
    let m = s.mesh();
    let o: Point3 = m.positions[v as usize];
    prep.directions(n, dirs);
    let mut best = prep.t_max;
    let mut found = false;
    for &d in dirs.iter() {
        let accept = |f: u32| {
            let t = m.tris[f as usize];
            if t.contains(&v) {
                return false;
            }
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            prep.orient * (b - a).cross(c - a).dot(d) > 0.0
        };
        let ray = Ray3 {
            origin: o,
            dir: amg_core::Dir3::new_unchecked(d),
        };
        if let Some(h) = s.ray_cast_filtered(&ray, prep.t_min, best, &accept) {
            best = h.t;
            found = true;
        }
    }
    if found { best } else { f64::INFINITY }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn onb_is_orthonormal() {
        for n in [
            Vec3::Z,
            Vec3::NEG_Z,
            Vec3::X,
            Vec3::new(0.3, -0.5, 0.8).normalize(),
            Vec3::new(1e-9, 0.0, -1.0).normalize(),
        ] {
            let (u, w) = onb(n);
            assert!((u.length() - 1.0).abs() < 1e-12);
            assert!((w.length() - 1.0).abs() < 1e-12);
            assert!(u.dot(w).abs() < 1e-12);
            assert!(u.dot(n).abs() < 1e-12);
            assert!(w.dot(n).abs() < 1e-12);
        }
    }

    #[test]
    fn cone_directions_have_the_half_angle() {
        let prep = Prep {
            normals: Vec::new(),
            orient: 1.0,
            t_min: 0.0,
            t_max: 1.0,
            cos_a: 15f64.to_radians().cos(),
            sin_a: 15f64.to_radians().sin(),
            rays: 9,
        };
        let n = Vec3::new(0.2, 0.4, -0.9).normalize();
        let mut d = Vec::new();
        prep.directions(n, &mut d);
        assert_eq!(d.len(), 9);
        assert!((d[0] + n).length() < 1e-15);
        for x in &d[1..] {
            assert!((x.dot(-n).acos() - 15f64.to_radians()).abs() < 1e-12);
        }
    }
}
