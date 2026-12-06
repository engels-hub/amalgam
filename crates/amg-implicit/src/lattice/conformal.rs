//! Conformal lattices (IMP-09; design note §11): lattice cells that follow a cylinder, a
//! sphere or a path curve instead of a fixed box grid.
//!
//! A [`UvwMap`] maps a lattice-frame point to lattice coordinates `(u, v, w)` in cells (one
//! cell = 1 along each axis). Three maps ship ([`ConformalMap`]):
//! - [`CylindricalMap`]: `u` radial, `v` around the frame's Z axis (a whole number of cells, so
//!   the lattice closes across the seam), `w` along the axis;
//! - [`SphericalMap`]: `u` radial, `v` around the polar (Z) axis, `w` from pole to pole;
//! - [`SweepMap`]: `u` and `v` across a path curve (along its rotation-minimising normal and
//!   binormal), `w` along it (a whole number of cells around a closed path).
//!
//! # Domain
//! Each map is regular (bounded Jacobian, unique inverse) only in its domain: between two
//! radii (cylinder, sphere), away from the poles (sphere: a cap of one polar cell is left out
//! at each pole), within a radius of the path (sweep). [`UvwMap::excess`] measures how far a
//! point lies outside (mm-like, ≤ 0 inside). A conformal lattice is empty outside its domain:
//! its value is `max(lattice, slope · excess)`, and the map is only evaluated where
//! `excess < margin` (a thin transition band where it is still regular), so the lattice keeps
//! a finite Lipschitz bound everywhere (see [`UvwMap::stretch`]).
//!
//! # TPMS through a map
//! The level-set function is `f(2π · map(p))`; its gradient is `2π Jᵀ ∇f` (`J` the map's
//! Jacobian). The distance estimate is the IMP-06 one taken in world space: the first-order
//! `f / |∇ₚf|` and, near the surface of the gyroid, Schwarz P and diamond, the distance to the
//! foot of damped Newton steps in world space (each step re-evaluates the map), so walls keep
//! their thickness where the cells are stretched or bent. The floor, clamp and Newton band use
//! `k = 2π σ` with the map's stretch bounds `σ_min`, `σ_max` in place of a cell's
//! wavenumbers; the Lipschitz bound is the cubic-cell one times `(σ_max / σ_min)²` times
//! [`MAP_LIPSCHITZ_FACTOR`] (measured, see `tests/conformal.rs`).
//!
//! # Struts through a map
//! [`BeamGraph::from_conformal`] instantiates unit cells in `(u, v, w)`, maps the nodes back to
//! the world ([`UvwMap::unmap`]) and joins them with straight beams (chords), merging nodes on
//! a periodic key (so the seam of a closed direction shares its nodes) and then on their world
//! position (poles, the axis), and clips the beams like [`BeamGraph::from_periodic`] to a
//! region intersected with the map's domain (the same domain a TPMS through the map fills).
//! The result is an ordinary beam graph (3MF beam lattices, IO-18).

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;

use super::periodic::{MAX_BEAMS, clip_to_region};
use super::{BeamGraph, TpmsKind, UnitCell, tpms};
use crate::{ImplicitError, ImplicitResult};

/// Most cells around a closed direction (cylinder, sphere, closed path).
pub const MAX_CELLS_AROUND: u32 = 100_000;

/// Largest ratio between the map's stretch bounds `σ_max / σ_min` over its domain (the same
/// 16 : 1 limit as anisotropic box cells).
pub const MAX_STRETCH_RATIO: f64 = 16.0;

/// Safety factor of the TPMS-through-a-map Lipschitz bound over the cubic-cell bound times
/// `(σ_max / σ_min)²`, for the bending of the cells. Measured (`tests/conformal.rs`,
/// `measure_conformal_lipschitz`: 2 M pairs at 1e-3 mm per map and kind) at most 0.47 of the
/// bound without it.
pub const MAP_LIPSCHITZ_FACTOR: f64 = 1.25;

/// Nodes closer than this (mm) after mapping are merged (poles, the axis).
pub const MERGE_DISTANCE: f64 = 1e-7;

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

fn positive(v: f64, field: &'static str, what: &str) -> ImplicitResult<f64> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(invalid(
            field,
            format!("{what} must be > 0 and finite, not {v}"),
        ))
    }
}

/// A map from lattice-frame points to lattice coordinates (cells); see the module docs.
pub trait UvwMap: Send + Sync + std::fmt::Debug {
    /// Lattice coordinates (cells) of a lattice-frame point.
    fn map(&self, p: Point3) -> Vec3 {
        self.map_jacobian(p).0
    }
    /// [`UvwMap::map`] and its Jacobian rows `(∇u, ∇v, ∇w)` (cells per mm).
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]);
    /// The lattice-frame point of lattice coordinates (the inverse of [`UvwMap::map`] in the
    /// domain).
    fn unmap(&self, uvw: Vec3) -> Point3;
    /// Cells around each closed axis (`Some(n)`: coordinates `x` and `x + n` are the same
    /// point), `None` for an open axis.
    fn period(&self) -> [Option<u32>; 3];
    /// How far `p` lies outside the domain (mm-like): ≤ 0 inside, Lipschitz with
    /// [`UvwMap::excess_lipschitz`], saturated at `2 ·` [`UvwMap::margin`].
    fn excess(&self, p: Point3) -> f64;
    /// Lipschitz bound of [`UvwMap::excess`].
    fn excess_lipschitz(&self) -> f64 {
        1.0
    }
    /// Width of the band outside the domain (in [`UvwMap::excess`] units) where the map is
    /// still regular.
    fn margin(&self) -> f64;
    /// Bounds `(σ_min, σ_max)` of the singular values of the Jacobian wherever
    /// `excess < margin` (cells per mm).
    fn stretch(&self) -> (f64, f64);
    /// Lipschitz bound of the map where it is regular (`σ_max`).
    fn lipschitz(&self) -> f64 {
        self.stretch().1
    }
    /// Inclusive cell index ranges whose cells may touch the lattice-frame box `b`, within
    /// the domain (`lo > hi` when none).
    fn cell_range(&self, b: &Aabb3) -> [[i64; 2]; 3];
    /// Content hash of the defining values.
    fn content_hash(&self) -> u64;
}

fn hash_f64s(tag: &[u8], ints: &[u64], vals: &[f64]) -> u64 {
    let mut h = blake3::Hasher::new();
    h.update(tag);
    for i in ints {
        h.update(&i.to_le_bytes());
    }
    for v in vals {
        h.update(&(v + 0.0).to_bits().to_le_bytes());
    }
    let b = h.finalize();
    let mut out = [0u8; 8];
    out.copy_from_slice(&b.as_bytes()[..8]);
    u64::from_le_bytes(out)
}

/// The distance from 0 to the interval `[a, b]`.
fn gap(a: f64, b: f64) -> f64 {
    if a > 0.0 {
        a
    } else if b < 0.0 {
        -b
    } else {
        0.0
    }
}

fn corners(b: &Aabb3) -> impl Iterator<Item = Point3> + '_ {
    (0..8).map(move |i| {
        Point3::new(
            if i & 1 == 0 { b.min.x } else { b.max.x },
            if i & 2 == 0 { b.min.y } else { b.max.y },
            if i & 4 == 0 { b.min.z } else { b.max.z },
        )
    })
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "cell indices of validated, finite domains"
)]
fn floor_i(v: f64) -> i64 {
    v.floor() as i64
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "cell indices of validated, finite domains"
)]
fn ceil_i(v: f64) -> i64 {
    v.ceil() as i64
}

/// Angle in `[0, 2π)`.
fn angle(y: f64, x: f64) -> f64 {
    let a = y.atan2(x);
    if a < 0.0 { a + TAU } else { a }
}

// ── cylindrical ──────────────────────────────────────────────────────────────────────────

/// Cells around the lattice frame's Z axis: `u = (r − r_start) / cell_radial`,
/// `v = θ · n / 2π` (θ from +X towards +Y, the seam on +X), `w = z / cell_axial`.
#[derive(Clone, Debug, PartialEq)]
pub struct CylindricalMap {
    cells_around: u32,
    cell_radial: f64,
    cell_axial: f64,
    r_start: f64,
    radius: [f64; 2],
    margin: f64,
    stretch: (f64, f64),
}

impl CylindricalMap {
    /// `cells_around` cells around (≥ 3), radial and axial cell sizes (mm), radial cells
    /// starting at `r_start` (≥ 0), and the domain `radius = [inner, outer]` (`0 < inner <
    /// outer`).
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for values out of range or cells that differ by more
    /// than [`MAX_STRETCH_RATIO`] over the domain (raise the inner radius).
    pub fn new(
        cells_around: u32,
        cell_radial: f64,
        cell_axial: f64,
        r_start: f64,
        radius: [f64; 2],
    ) -> ImplicitResult<CylindricalMap> {
        if !(3..=MAX_CELLS_AROUND).contains(&cells_around) {
            return Err(invalid(
                "cells_around",
                format!("needs 3 to {MAX_CELLS_AROUND} cells around, not {cells_around}"),
            ));
        }
        let cell_radial = positive(cell_radial, "cell", "the radial cell size")?;
        let cell_axial = positive(cell_axial, "cell", "the axial cell size")?;
        if !(r_start.is_finite() && r_start >= 0.0) {
            return Err(invalid("radius", "the radial start must be ≥ 0"));
        }
        let lo = positive(radius[0], "radius", "the inner radius")?;
        if !(radius[1].is_finite() && radius[1] > lo) {
            return Err(invalid(
                "radius",
                "the outer radius must exceed the inner one",
            ));
        }
        let margin = 0.25 * cell_radial.min(cell_axial).min(lo);
        let n = f64::from(cells_around);
        let around = |r: f64| n / (TAU * r);
        let fixed = [1.0 / cell_radial, 1.0 / cell_axial];
        let s_min = fixed[0].min(fixed[1]).min(around(radius[1] + margin));
        let s_max = fixed[0].max(fixed[1]).max(around(lo - margin));
        if s_max > MAX_STRETCH_RATIO * s_min {
            return Err(invalid(
                "radius",
                format!(
                    "the cells differ by more than {MAX_STRETCH_RATIO} : 1 between the inner and \
                     the outer radius ({:.3} mm to {:.3} mm); raise the inner radius or change \
                     the cell sizes",
                    1.0 / s_max,
                    1.0 / s_min
                ),
            ));
        }
        Ok(CylindricalMap {
            cells_around,
            cell_radial,
            cell_axial,
            r_start,
            radius: [lo, radius[1]],
            margin,
            stretch: (s_min, s_max),
        })
    }

    /// Cells around.
    pub fn cells_around(&self) -> u32 {
        self.cells_around
    }
    /// Radial cell size, mm.
    pub fn cell_radial(&self) -> f64 {
        self.cell_radial
    }
    /// Axial cell size, mm.
    pub fn cell_axial(&self) -> f64 {
        self.cell_axial
    }
    /// Radius where the radial cells start, mm.
    pub fn r_start(&self) -> f64 {
        self.r_start
    }
    /// Domain radii `[inner, outer]`, mm.
    pub fn radius(&self) -> [f64; 2] {
        self.radius
    }
    /// The arc length of one cell around at radius `r` (the local cell size around), mm.
    pub fn cell_around_at(&self, r: f64) -> f64 {
        TAU * r / f64::from(self.cells_around)
    }
}

impl UvwMap for CylindricalMap {
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]) {
        let r2 = p.x * p.x + p.y * p.y;
        let r = r2.sqrt();
        let n = f64::from(self.cells_around);
        let uvw = Vec3::new(
            (r - self.r_start) / self.cell_radial,
            angle(p.y, p.x) * n / TAU,
            p.z / self.cell_axial,
        );
        let (gu, gv) = if r2 > 0.0 {
            (
                Vec3::new(p.x / r, p.y / r, 0.0) / self.cell_radial,
                Vec3::new(-p.y, p.x, 0.0) * (n / (TAU * r2)),
            )
        } else {
            (Vec3::ZERO, Vec3::ZERO)
        };
        (uvw, [gu, gv, Vec3::new(0.0, 0.0, 1.0 / self.cell_axial)])
    }

    fn unmap(&self, uvw: Vec3) -> Point3 {
        let r = self.r_start + uvw.x * self.cell_radial;
        let (s, c) = (uvw.y * TAU / f64::from(self.cells_around)).sin_cos();
        Point3::new(r * c, r * s, uvw.z * self.cell_axial)
    }

    fn period(&self) -> [Option<u32>; 3] {
        [None, Some(self.cells_around), None]
    }

    fn excess(&self, p: Point3) -> f64 {
        let r = p.x.hypot(p.y);
        (self.radius[0] - r)
            .max(r - self.radius[1])
            .min(2.0 * self.margin)
    }

    fn margin(&self) -> f64 {
        self.margin
    }

    fn stretch(&self) -> (f64, f64) {
        self.stretch
    }

    fn cell_range(&self, b: &Aabb3) -> [[i64; 2]; 3] {
        let rmin = gap(b.min.x, b.max.x).hypot(gap(b.min.y, b.max.y));
        let rmax = corners(b).map(|c| c.x.hypot(c.y)).fold(0.0, f64::max);
        let (lo, hi) = (rmin.max(self.radius[0]), rmax.min(self.radius[1]));
        let n = i64::from(self.cells_around);
        if lo > hi || b.is_empty() {
            return [[0, -1], [0, n - 1], [0, -1]];
        }
        let u_lo = floor_i((lo - self.r_start) / self.cell_radial)
            .max(ceil_i(-self.r_start / self.cell_radial));
        let u_hi = floor_i((hi - self.r_start) / self.cell_radial);
        [
            [u_lo, u_hi],
            [0, n - 1],
            [
                floor_i(b.min.z / self.cell_axial),
                floor_i(b.max.z / self.cell_axial),
            ],
        ]
    }

    fn content_hash(&self) -> u64 {
        hash_f64s(
            b"AMGcyl",
            &[u64::from(self.cells_around)],
            &[
                self.cell_radial,
                self.cell_axial,
                self.r_start,
                self.radius[0],
                self.radius[1],
            ],
        )
    }
}

// ── spherical ────────────────────────────────────────────────────────────────────────────

/// Cells around the lattice frame's origin: `u = (ρ − r_start) / cell_radial`, `v = φ · n /
/// 2π` (azimuth about Z from +X, the seam on +X), `w = θ · m / π` (polar angle from +Z, `m`
/// cells from pole to pole). The domain leaves out a cap of one polar cell (`π / m`) at each
/// pole, where the cells around shrink to nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct SphericalMap {
    cells_around: u32,
    cells_polar: u32,
    cell_radial: f64,
    r_start: f64,
    radius: [f64; 2],
    cap: f64,
    margin: f64,
    stretch: (f64, f64),
}

impl SphericalMap {
    /// `cells_around` cells around the polar axis (≥ 3), `cells_polar` from pole to pole
    /// (≥ 3), radial cell size (mm), radial cells starting at `r_start` (≥ 0), domain
    /// `radius = [inner, outer]` (`0 < inner < outer`).
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for values out of range or cells that differ by more
    /// than [`MAX_STRETCH_RATIO`] over the domain.
    pub fn new(
        cells_around: u32,
        cells_polar: u32,
        cell_radial: f64,
        r_start: f64,
        radius: [f64; 2],
    ) -> ImplicitResult<SphericalMap> {
        for (n, what) in [(cells_around, "cells_around"), (cells_polar, "cells_polar")] {
            if !(3..=MAX_CELLS_AROUND).contains(&n) {
                return Err(invalid(
                    what,
                    format!("needs 3 to {MAX_CELLS_AROUND} cells, not {n}"),
                ));
            }
        }
        let cell_radial = positive(cell_radial, "cell", "the radial cell size")?;
        if !(r_start.is_finite() && r_start >= 0.0) {
            return Err(invalid("radius", "the radial start must be ≥ 0"));
        }
        let lo = positive(radius[0], "radius", "the inner radius")?;
        if !(radius[1].is_finite() && radius[1] > lo) {
            return Err(invalid(
                "radius",
                "the outer radius must exceed the inner one",
            ));
        }
        let m = f64::from(cells_polar);
        let cap = PI / m;
        let margin = 0.25 * cell_radial.min(lo * cap.sin());
        // In the transition band: ρ ≥ lo − margin and θ' ≥ cap − asin(margin / (lo − margin)).
        let rho_lo = lo - margin;
        let rho_hi = radius[1] + margin;
        let sin_min = (cap - (margin / rho_lo).asin()).sin();
        let n = f64::from(cells_around);
        let s_min = (1.0 / cell_radial)
            .min(n / (TAU * rho_hi))
            .min(m / (PI * rho_hi));
        let s_max = (1.0 / cell_radial)
            .max(n / (TAU * rho_lo * sin_min))
            .max(m / (PI * rho_lo));
        if s_max > MAX_STRETCH_RATIO * s_min {
            return Err(invalid(
                "radius",
                format!(
                    "the cells differ by more than {MAX_STRETCH_RATIO} : 1 over the sphere ({:.3} \
                     mm to {:.3} mm); raise the inner radius or use fewer cells around",
                    1.0 / s_max,
                    1.0 / s_min
                ),
            ));
        }
        Ok(SphericalMap {
            cells_around,
            cells_polar,
            cell_radial,
            r_start,
            radius: [lo, radius[1]],
            cap,
            margin,
            stretch: (s_min, s_max),
        })
    }

    /// Cells around the polar axis.
    pub fn cells_around(&self) -> u32 {
        self.cells_around
    }
    /// Cells from pole to pole.
    pub fn cells_polar(&self) -> u32 {
        self.cells_polar
    }
    /// Radial cell size, mm.
    pub fn cell_radial(&self) -> f64 {
        self.cell_radial
    }
    /// Radius where the radial cells start, mm.
    pub fn r_start(&self) -> f64 {
        self.r_start
    }
    /// Domain radii `[inner, outer]`, mm.
    pub fn radius(&self) -> [f64; 2] {
        self.radius
    }
    /// Half-angle of the cap left out at each pole (one polar cell), rad.
    pub fn pole_cap(&self) -> f64 {
        self.cap
    }
}

impl UvwMap for SphericalMap {
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]) {
        let s2 = p.x * p.x + p.y * p.y;
        let s = s2.sqrt();
        let rho2 = s2 + p.z * p.z;
        let rho = rho2.sqrt();
        let n = f64::from(self.cells_around);
        let m = f64::from(self.cells_polar);
        let theta = s.atan2(p.z);
        let uvw = Vec3::new(
            (rho - self.r_start) / self.cell_radial,
            angle(p.y, p.x) * n / TAU,
            theta * m / PI,
        );
        if s2 == 0.0 || rho2 == 0.0 {
            let gu = if rho2 > 0.0 {
                p / (rho * self.cell_radial)
            } else {
                Vec3::ZERO
            };
            return (uvw, [gu, Vec3::ZERO, Vec3::ZERO]);
        }
        let gu = p / (rho * self.cell_radial);
        let gv = Vec3::new(-p.y, p.x, 0.0) * (n / (TAU * s2));
        let gt = Vec3::new(p.x * p.z / s, p.y * p.z / s, -s) / rho2;
        (uvw, [gu, gv, gt * (m / PI)])
    }

    fn unmap(&self, uvw: Vec3) -> Point3 {
        let rho = self.r_start + uvw.x * self.cell_radial;
        let (sp, cp) = (uvw.y * TAU / f64::from(self.cells_around)).sin_cos();
        let (st, ct) = (uvw.z * PI / f64::from(self.cells_polar)).sin_cos();
        Point3::new(rho * st * cp, rho * st * sp, rho * ct)
    }

    fn period(&self) -> [Option<u32>; 3] {
        [None, Some(self.cells_around), None]
    }

    fn excess(&self, p: Point3) -> f64 {
        let rho = p.length();
        let theta = p.x.hypot(p.y).atan2(p.z);
        let t = theta.min(PI - theta);
        (self.radius[0] - rho)
            .max(rho - self.radius[1])
            .max(rho * (self.cap - t).sin())
            .min(2.0 * self.margin)
    }

    fn margin(&self) -> f64 {
        self.margin
    }

    fn stretch(&self) -> (f64, f64) {
        self.stretch
    }

    fn cell_range(&self, b: &Aabb3) -> [[i64; 2]; 3] {
        let rmin = Vec3::new(
            gap(b.min.x, b.max.x),
            gap(b.min.y, b.max.y),
            gap(b.min.z, b.max.z),
        )
        .length();
        let rmax = corners(b).map(Vec3::length).fold(0.0, f64::max);
        let (lo, hi) = (rmin.max(self.radius[0]), rmax.min(self.radius[1]));
        let n = i64::from(self.cells_around);
        let m = i64::from(self.cells_polar);
        if lo > hi || b.is_empty() {
            return [[0, -1], [0, n - 1], [1, m - 2]];
        }
        let u_lo = floor_i((lo - self.r_start) / self.cell_radial)
            .max(ceil_i(-self.r_start / self.cell_radial));
        let u_hi = floor_i((hi - self.r_start) / self.cell_radial);
        // Polar rows between the caps (one cell each).
        [[u_lo, u_hi], [0, n - 1], [1, m - 2]]
    }

    fn content_hash(&self) -> u64 {
        hash_f64s(
            b"AMGsph",
            &[u64::from(self.cells_around), u64::from(self.cells_polar)],
            &[
                self.cell_radial,
                self.r_start,
                self.radius[0],
                self.radius[1],
            ],
        )
    }
}

// ── sweep along a curve ──────────────────────────────────────────────────────────────────

/// Samples per input segment of the arc-length table.
const DENSIFY: usize = 32;
/// Most samples of the resampled path.
const MAX_PATH_SAMPLES: usize = 200_000;
/// Most grid cells per axis of the sweep's segment grid.
const MAX_GRID: usize = 128;

/// The closest point of a [`SweepMap`] path.
#[derive(Clone, Copy, Debug)]
struct Foot {
    /// Arc length (unbounded past the ends of an open path: linear extension).
    s: f64,
    /// Offset from the foot to the point.
    d: Vec3,
    /// Unit normal and binormal at the foot.
    n: Vec3,
    b: Vec3,
    /// ∇s.
    grad_s: Vec3,
}

/// Cells along a path curve: `u = d·N / cell[0]`, `v = d·B / cell[1]`, `w = s / cell[2]`, with
/// `s` the arc length of the closest path point, `d` the offset from it, and `(T, N, B)` a
/// rotation-minimising frame (double reflection, Wang et al. 2008; around a closed path the
/// frame's twist is spread evenly so it closes). The path is a smooth curve through the given
/// points (Catmull-Rom, resampled by arc length; cubic Hermite between samples). The domain is
/// the tube of `radius` around the path (between the end planes of an open path), which must
/// stay below the path's radius of curvature and must not reach another part of the path.
/// Around a closed path the cell size along is rounded so a whole number of cells fits.
#[derive(Clone, Debug)]
pub struct SweepMap {
    /// The defining points, closed flag, cells and radius (as given).
    input: Vec<Point3>,
    closed: bool,
    cell: [f64; 3],
    radius: f64,
    // Derived.
    cell_along: f64,
    cells_along: Option<u32>,
    length: f64,
    h: f64,
    pts: Vec<Point3>,
    tan: Vec<Vec3>,
    nrm: Vec<Vec3>,
    /// Curvature vectors `dT/ds` at the samples (interpolated for ∇s, so the Jacobian is
    /// continuous).
    curv: Vec<Vec3>,
    margin: f64,
    stretch: (f64, f64),
    excess_lip: f64,
    grid_min: Point3,
    grid_cell: f64,
    grid_dims: [usize; 3],
    grid_start: Vec<u32>,
    grid_items: Vec<u32>,
}

impl PartialEq for SweepMap {
    fn eq(&self, o: &SweepMap) -> bool {
        self.input == o.input
            && self.closed == o.closed
            && self.cell == o.cell
            && self.radius == o.radius
    }
}

/// Catmull-Rom point between `p1` and `p2` at `t ∈ [0, 1]`, with its first two derivatives.
fn catmull(p0: Point3, p1: Point3, p2: Point3, p3: Point3, t: f64) -> (Point3, Vec3, Vec3) {
    let (m1, m2) = ((p2 - p0) * 0.5, (p3 - p1) * 0.5);
    let (t2, t3) = (t * t, t * t * t);
    let p = p1 * (2.0 * t3 - 3.0 * t2 + 1.0)
        + m1 * (t3 - 2.0 * t2 + t)
        + p2 * (-2.0 * t3 + 3.0 * t2)
        + m2 * (t3 - t2);
    let d1 = p1 * (6.0 * t2 - 6.0 * t)
        + m1 * (3.0 * t2 - 4.0 * t + 1.0)
        + p2 * (-6.0 * t2 + 6.0 * t)
        + m2 * (3.0 * t2 - 2.0 * t);
    let d2 = p1 * (12.0 * t - 6.0)
        + m1 * (6.0 * t - 4.0)
        + p2 * (-12.0 * t + 6.0)
        + m2 * (6.0 * t - 2.0);
    (p, d1, d2)
}

/// Some unit vector perpendicular to the unit `t`, preferring the projection of `up`.
fn perpendicular(t: Vec3, up: Vec3) -> Vec3 {
    let p = up - t * up.dot(t);
    if p.length() > 1e-6 {
        p.normalize()
    } else {
        let a = if t.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (a - t * a.dot(t)).normalize()
    }
}

impl SweepMap {
    /// A sweep along the smooth curve through `path` (closed: the curve returns to the first
    /// point; a repeated last point is dropped), with cell sizes `cell = [across N, across B,
    /// along]` (mm) and the domain `radius` around the path (mm).
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`]: fewer than 2 distinct points (3 when closed), values
    /// that are not finite and positive, a radius not below 0.9 × the path's smallest radius
    /// of curvature (less the transition margin), a path that comes back within twice the
    /// radius of itself, or cells that differ by more than [`MAX_STRETCH_RATIO`].
    #[allow(clippy::too_many_lines, reason = "one construction pipeline")]
    pub fn new(
        path: &[Point3],
        closed: bool,
        cell: [f64; 3],
        radius: f64,
    ) -> ImplicitResult<SweepMap> {
        for c in cell {
            positive(c, "cell", "the cell size")?;
        }
        let radius = positive(radius, "radius", "the sweep radius")?;
        if path.iter().any(|p| !p.is_finite()) {
            return Err(invalid("path", "the path points must be finite"));
        }
        // Distinct consecutive points.
        let mut pts: Vec<Point3> = Vec::with_capacity(path.len());
        for p in path {
            if pts.last().is_none_or(|q| (*q - *p).length() > 1e-9) {
                pts.push(*p);
            }
        }
        if closed && pts.len() > 1 && (pts[0] - pts[pts.len() - 1]).length() <= 1e-9 {
            pts.pop();
        }
        let need = if closed { 3 } else { 2 };
        if pts.len() < need {
            return Err(invalid(
                "path",
                format!("needs at least {need} distinct points"),
            ));
        }
        // ── the smooth curve (Catmull-Rom through the points), arc-length table ──
        let np = pts.len();
        let at = |i: isize| -> Point3 {
            if closed {
                pts[i.rem_euclid(np as isize) as usize]
            } else if i < 0 {
                pts[0] * 2.0 - pts[1]
            } else if i as usize >= np {
                pts[np - 1] * 2.0 - pts[np - 2]
            } else {
                pts[i as usize]
            }
        };
        let segs = if closed { np } else { np - 1 };
        // Point and first two derivatives at the curve parameter x ∈ [0, segs].
        let spline = |x: f64| -> (Point3, Vec3, Vec3) {
            #[allow(
                clippy::cast_possible_truncation,
                reason = "0 ≤ x ≤ segs, a small count"
            )]
            let i = (x.floor() as isize).clamp(0, segs as isize - 1);
            catmull(at(i - 1), at(i), at(i + 1), at(i + 2), x - i as f64)
        };
        let n_dense = segs * DENSIFY;
        let xs: Vec<f64> = (0..=n_dense).map(|k| k as f64 / DENSIFY as f64).collect();
        let dense: Vec<Point3> = xs.iter().map(|x| spline(*x).0).collect();
        let mut cum = vec![0.0; dense.len()];
        for i in 1..dense.len() {
            cum[i] = cum[i - 1] + (dense[i] - dense[i - 1]).length();
        }
        let length = cum[cum.len() - 1];
        if !(length.is_finite() && length > 1e-6) {
            return Err(invalid("path", "the path has no length"));
        }
        let margin = 0.25 * cell[0].min(cell[1]).min(cell[2]).min(radius);
        let reach = radius + margin;
        let (cell_along, cells_along) = if closed {
            let n = (length / cell[2]).round().max(1.0);
            if n > f64::from(MAX_CELLS_AROUND) {
                return Err(invalid("cell", "too many cells along the closed path"));
            }
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "1 ≤ n ≤ MAX_CELLS_AROUND"
            )]
            (length / n, Some(n as u32))
        } else {
            (cell[2], None)
        };
        // ── resample by arc length, on the curve: points, unit tangents, curvature vectors ──
        let target = (cell_along / 16.0).min(reach / 8.0).min(length / 4.0);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to MAX_PATH_SAMPLES"
        )]
        let n_seg = ((length / target).ceil().min(MAX_PATH_SAMPLES as f64) as usize)
            .max(if closed { 3 } else { 1 });
        let h = length / n_seg as f64;
        let count = if closed { n_seg } else { n_seg + 1 };
        let mut samples = Vec::with_capacity(count);
        let mut tan = Vec::with_capacity(count);
        let mut curv = Vec::with_capacity(count);
        let mut j = 0usize;
        for i in 0..count {
            let s = (i as f64 * h).min(length);
            while j + 2 < cum.len() && cum[j + 1] < s {
                j += 1;
            }
            let span = cum[j + 1] - cum[j];
            let f = if span > 0.0 {
                ((s - cum[j]) / span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (p, d1, d2) = spline(xs[j] + (xs[j + 1] - xs[j]) * f);
            let speed2 = d1.length_squared();
            if speed2.is_nan() || speed2 <= 1e-24 {
                return Err(invalid("path", "the path doubles back on itself"));
            }
            let t = d1 / speed2.sqrt();
            samples.push(p);
            tan.push(t);
            curv.push((d2 - t * d2.dot(t)) / speed2);
        }
        let ns = samples.len();
        // The curvature the Hermite pieces between the samples actually have at each sample
        // (the mean of the two pieces meeting there), so the interpolated ∇s matches the
        // closest-point map closely.
        let n_pieces = if closed { ns } else { ns - 1 };
        let mut sum = vec![Vec3::ZERO; ns];
        let mut cnt = vec![0.0f64; ns];
        for j in 0..n_pieces {
            let b = (j + 1) % ns;
            let (p0, p1) = (samples[j], samples[b]);
            let (m0, m1) = (tan[j] * h, tan[b] * h);
            let d2_start = (p1 - p0) * 6.0 - m0 * 4.0 - m1 * 2.0;
            let d2_end = (p0 - p1) * 6.0 + m0 * 2.0 + m1 * 4.0;
            sum[j] += d2_start / (h * h);
            sum[b] += d2_end / (h * h);
            cnt[j] += 1.0;
            cnt[b] += 1.0;
        }
        for i in 0..ns {
            if cnt[i] > 0.0 {
                let k = sum[i] / cnt[i];
                curv[i] = k - tan[i] * k.dot(tan[i]);
            }
        }
        let kappa = curv.iter().map(|k| k.length()).fold(0.0, f64::max) * 1.2 + 1e-12;
        if reach * kappa >= 0.9 {
            return Err(invalid(
                "radius",
                format!(
                    "the sweep radius ({radius:.4} mm, {reach:.4} mm with the transition band) \
                     must stay below 0.9 × the path's smallest radius of curvature ({:.4} mm)",
                    1.0 / kappa
                ),
            ));
        }
        // ── rotation-minimising frame (double reflection) ──
        let mut nrm = Vec::with_capacity(ns);
        nrm.push(perpendicular(tan[0], Vec3::Z));
        for i in 0..ns - 1 + usize::from(closed) {
            let (a, b) = (i, (i + 1) % ns);
            let v1 = samples[b] - samples[a];
            let c1 = v1.dot(v1);
            let r = nrm[i];
            let (rl, tl) = if c1 > 0.0 {
                (
                    r - v1 * (2.0 / c1 * v1.dot(r)),
                    tan[a] - v1 * (2.0 / c1 * v1.dot(tan[a])),
                )
            } else {
                (r, tan[a])
            };
            let v2 = tan[b] - tl;
            let c2 = v2.dot(v2);
            let next = if c2 > 1e-30 {
                rl - v2 * (2.0 / c2 * v2.dot(rl))
            } else {
                rl
            };
            let next = perpendicular(tan[b], next);
            if i + 1 < ns {
                nrm.push(next);
            } else {
                // Closed: the frame carried around once vs the start frame; spread the
                // twist evenly.
                let t0 = tan[0];
                let alpha = t0.dot(next.cross(nrm[0])).atan2(next.dot(nrm[0]));
                for (k, nk) in nrm.iter_mut().enumerate() {
                    let a = alpha * k as f64 / ns as f64;
                    let tk = tan[k];
                    let bk = tk.cross(*nk);
                    *nk = perpendicular(tk, *nk * a.cos() + bk * a.sin());
                }
            }
        }
        // ── segment grid ──
        let n_segs = if closed { ns } else { ns - 1 };
        let inflate = radius + 2.0 * margin;
        let mut bb = Aabb3::from_points(samples.iter().copied());
        bb = bb.expanded(inflate);
        let ext = bb.max - bb.min;
        let mut g = inflate.max(h);
        if (ext.max_element() / g) > MAX_GRID as f64 {
            g = ext.max_element() / MAX_GRID as f64;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "≤ MAX_GRID + 1 by construction"
        )]
        let dims = [ext.x, ext.y, ext.z].map(|e| ((e / g).ceil() as usize).max(1));
        let cell_of = |p: Point3| -> [usize; 3] {
            let q = (p - bb.min) / g;
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "clamped to the grid"
            )]
            let c = |v: f64, d: usize| (v.floor().max(0.0) as usize).min(d - 1);
            [c(q.x, dims[0]), c(q.y, dims[1]), c(q.z, dims[2])]
        };
        let mut lists: Vec<Vec<u32>> = vec![Vec::new(); dims[0] * dims[1] * dims[2]];
        for sgi in 0..n_segs {
            let (a, b) = (samples[sgi], samples[(sgi + 1) % ns]);
            let sb = Aabb3::from_points([a, b]).expanded(inflate + 0.25 * h);
            let (lo, hi) = (cell_of(sb.min), cell_of(sb.max));
            for z in lo[2]..=hi[2] {
                for y in lo[1]..=hi[1] {
                    for x in lo[0]..=hi[0] {
                        lists[(z * dims[1] + y) * dims[0] + x].push(sgi as u32);
                    }
                }
            }
        }
        let mut grid_start = Vec::with_capacity(lists.len() + 1);
        let mut grid_items = Vec::new();
        for l in &lists {
            grid_start.push(grid_items.len() as u32);
            grid_items.extend_from_slice(l);
        }
        grid_start.push(grid_items.len() as u32);
        let s_ratio = 1.05;
        let s_min = (1.0 / cell[0])
            .min(1.0 / cell[1])
            .min(1.0 / (cell_along * (1.0 + reach * kappa) * s_ratio));
        let s_max = (1.0 / cell[0])
            .max(1.0 / cell[1])
            .max(s_ratio / (cell_along * (1.0 - reach * kappa)));
        if s_max > MAX_STRETCH_RATIO * s_min {
            return Err(invalid(
                "cell",
                format!("the cells differ by more than {MAX_STRETCH_RATIO} : 1 along the path"),
            ));
        }
        let map = SweepMap {
            input: path.to_vec(),
            closed,
            cell,
            radius,
            cell_along,
            cells_along,
            length,
            h,
            pts: samples,
            tan,
            nrm,
            curv,
            margin,
            stretch: (s_min, s_max),
            excess_lip: s_ratio / (1.0 - reach * kappa),
            grid_min: bb.min,
            grid_cell: g,
            grid_dims: dims,
            grid_start,
            grid_items,
        };
        map.check_self_approach()?;
        Ok(map)
    }

    /// The defining points (as given).
    pub fn path(&self) -> &[Point3] {
        &self.input
    }
    /// Whether the path is closed.
    pub fn is_closed(&self) -> bool {
        self.closed
    }
    /// The cell sizes as given `[across N, across B, along]`, mm.
    pub fn cell(&self) -> [f64; 3] {
        self.cell
    }
    /// The cell size along the path as used (rounded around a closed path), mm.
    pub fn cell_along(&self) -> f64 {
        self.cell_along
    }
    /// The domain radius around the path, mm.
    pub fn radius(&self) -> f64 {
        self.radius
    }
    /// The path length, mm.
    pub fn length(&self) -> f64 {
        self.length
    }
    /// The point of the path at arc length `s` (clamped to the path; wraps when closed).
    pub fn point_at(&self, s: f64) -> Point3 {
        self.frame_at(s).0
    }

    fn n_samples(&self) -> usize {
        self.pts.len()
    }

    fn n_segments(&self) -> usize {
        if self.closed {
            self.pts.len()
        } else {
            self.pts.len() - 1
        }
    }

    /// Hermite point and its first two derivatives (per unit `t`) on segment `j`.
    fn herm(&self, j: usize, t: f64) -> (Point3, Vec3, Vec3) {
        let ns = self.n_samples();
        let (p0, p1) = (self.pts[j], self.pts[(j + 1) % ns]);
        let (m0, m1) = (self.tan[j] * self.h, self.tan[(j + 1) % ns] * self.h);
        let (t2, t3) = (t * t, t * t * t);
        let p = p0 * (2.0 * t3 - 3.0 * t2 + 1.0)
            + m0 * (t3 - 2.0 * t2 + t)
            + p1 * (-2.0 * t3 + 3.0 * t2)
            + m1 * (t3 - t2);
        let d1 = p0 * (6.0 * t2 - 6.0 * t)
            + m0 * (3.0 * t2 - 4.0 * t + 1.0)
            + p1 * (-6.0 * t2 + 6.0 * t)
            + m1 * (3.0 * t2 - 2.0 * t);
        let d2 = p0 * (12.0 * t - 6.0)
            + m0 * (6.0 * t - 4.0)
            + p1 * (-12.0 * t + 6.0)
            + m1 * (6.0 * t - 2.0);
        (p, d1, d2)
    }

    /// Unit normal at segment `j`, parameter `t`, perpendicular to the unit tangent `t_hat`.
    fn normal(&self, j: usize, t: f64, t_hat: Vec3) -> Vec3 {
        let ns = self.n_samples();
        let n = self.nrm[j] * (1.0 - t) + self.nrm[(j + 1) % ns] * t;
        perpendicular(t_hat, n)
    }

    /// Point, unit tangent and unit normal at arc length `s` (linear extension past the ends
    /// of an open path; wraps around a closed one).
    fn frame_at(&self, s: f64) -> (Point3, Vec3, Vec3) {
        let ns = self.n_samples();
        if self.closed {
            let s = s.rem_euclid(self.length);
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "0 ≤ s / h < n"
            )]
            let j = ((s / self.h).floor() as usize).min(ns - 1);
            let t = s / self.h - j as f64;
            let (p, d1, _) = self.herm(j, t);
            let th = d1.normalize();
            return (p, th, self.normal(j, t, th));
        }
        if s <= 0.0 {
            return (self.pts[0] + self.tan[0] * s, self.tan[0], self.nrm[0]);
        }
        if s >= self.length {
            let e = ns - 1;
            return (
                self.pts[e] + self.tan[e] * (s - self.length),
                self.tan[e],
                self.nrm[e],
            );
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "0 < s / h < n"
        )]
        let j = ((s / self.h).floor() as usize).min(ns - 2);
        let t = s / self.h - j as f64;
        let (p, d1, _) = self.herm(j, t);
        let th = d1.normalize();
        (p, th, self.normal(j, t, th))
    }

    /// The candidate segments near `p` (`None` outside the grid).
    fn candidates(&self, p: Point3) -> Option<&[u32]> {
        let q = (p - self.grid_min) / self.grid_cell;
        if !(q.x >= 0.0 && q.y >= 0.0 && q.z >= 0.0) {
            return None;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "non-negative, checked against the dims"
        )]
        let c = [q.x as usize, q.y as usize, q.z as usize];
        let d = self.grid_dims;
        if c[0] >= d[0] || c[1] >= d[1] || c[2] >= d[2] {
            return None;
        }
        let i = (c[2] * d[1] + c[1]) * d[0] + c[0];
        let (a, b) = (self.grid_start[i] as usize, self.grid_start[i + 1] as usize);
        (a < b).then(|| &self.grid_items[a..b])
    }

    /// The closest point of the path (`None` when no segment is within the grid's reach).
    fn foot(&self, p: Point3) -> Option<Foot> {
        let cands = self.candidates(p)?;
        let ns = self.n_samples();
        let mut best = (f64::INFINITY, 0usize, 0.0f64);
        for &j in cands {
            let j = j as usize;
            let (a, b) = (self.pts[j], self.pts[(j + 1) % ns]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
            let d2 = (p - (a + ab * t)).length_squared();
            if d2 < best.0 {
                best = (d2, j, t);
            }
        }
        let (_, mut j, mut t) = best;
        let n_segs = self.n_segments();
        // Newton on (p − H(t))·H'(t) = 0, moving between segments.
        for _ in 0..12 {
            let (hp, d1, d2) = self.herm(j, t);
            let d = p - hp;
            let g = d.dot(d1);
            let gp = d.dot(d2) - d1.length_squared();
            if gp >= 0.0 {
                break;
            }
            let dt = (-g / gp).clamp(-0.5, 0.5);
            t += dt;
            if t < 0.0 {
                if j > 0 {
                    j -= 1;
                    t += 1.0;
                } else if self.closed {
                    j = n_segs - 1;
                    t += 1.0;
                } else {
                    // Before the start: linear extension.
                    let s = (p - self.pts[0]).dot(self.tan[0]);
                    if s < 0.0 {
                        return Some(self.extension(p, 0, s));
                    }
                    t = 0.0;
                }
            } else if t > 1.0 {
                if j + 1 < n_segs {
                    j += 1;
                    t -= 1.0;
                } else if self.closed {
                    j = 0;
                    t -= 1.0;
                } else {
                    let e = ns - 1;
                    let s = (p - self.pts[e]).dot(self.tan[e]);
                    if s > 0.0 {
                        return Some(self.extension(p, e, self.length + s));
                    }
                    t = 1.0;
                }
            }
            if dt.abs() < 1e-13 {
                break;
            }
        }
        let (hp, d1, _) = self.herm(j, t);
        let d = p - hp;
        let th = d1.normalize();
        let n = self.normal(j, t, th);
        // ∇s = T / (1 − κ·d) with the curvature interpolated between the samples: continuous
        // (the Hermite pieces are only C¹, their own curvature jumps between segments).
        let k = self.curv[j] * (1.0 - t) + self.curv[(j + 1) % ns] * t;
        let grad_s = th / (1.0 - k.dot(d)).max(0.05);
        Some(Foot {
            s: (j as f64 + t) * self.h,
            d,
            n,
            b: th.cross(n),
            grad_s,
        })
    }

    /// The foot on the linear extension past end sample `e` at arc length `s`.
    fn extension(&self, p: Point3, e: usize, s: f64) -> Foot {
        let base = if e == 0 {
            self.pts[0] + self.tan[0] * s
        } else {
            self.pts[e] + self.tan[e] * (s - self.length)
        };
        let n = self.nrm[e];
        let d = p - base;
        // The end curvature fades out over the margin, so ∇s stays continuous.
        let beyond = if e == 0 { -s } else { s - self.length };
        let k = self.curv[e] * (1.0 - beyond / self.margin).clamp(0.0, 1.0);
        Foot {
            s,
            d,
            n,
            b: self.tan[e].cross(n),
            grad_s: self.tan[e] / (1.0 - k.dot(d)).max(0.05),
        }
    }

    /// Refuses a path that comes back within `2 × (radius + 2 margin)` of itself (the closest
    /// point would jump between the two parts).
    fn check_self_approach(&self) -> ImplicitResult<()> {
        let reach = self.radius + 2.0 * self.margin;
        let ns = self.n_samples();
        let n_segs = self.n_segments();
        let far = PI * reach + 2.0 * self.h;
        for i in 0..ns {
            let p = self.pts[i];
            let si = i as f64 * self.h;
            let Some(cands) = self.candidates(p) else {
                continue;
            };
            for &j in cands {
                let j = j as usize;
                if j >= n_segs {
                    continue;
                }
                let sj = (j as f64 + 0.5) * self.h;
                let mut ds = (si - sj).abs();
                if self.closed {
                    ds = ds.min(self.length - ds);
                }
                if ds <= far {
                    continue;
                }
                let (a, b) = (self.pts[j], self.pts[(j + 1) % ns]);
                let ab = b - a;
                let t = ((p - a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
                if (p - (a + ab * t)).length() < 2.0 * reach {
                    return Err(invalid(
                        "radius",
                        format!(
                            "the path comes back within twice the sweep radius of itself \
                             (near {:.3} mm and {:.3} mm along it); use a smaller radius",
                            si, sj
                        ),
                    ));
                }
            }
        }
        Ok(())
    }
}

impl UvwMap for SweepMap {
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]) {
        let Some(f) = self.foot(p) else {
            return (Vec3::ZERO, [Vec3::ZERO; 3]);
        };
        let [ca, cb, _] = self.cell;
        let w = if self.closed {
            f.s.rem_euclid(self.length) / self.cell_along
        } else {
            f.s / self.cell_along
        };
        (
            Vec3::new(f.d.dot(f.n) / ca, f.d.dot(f.b) / cb, w),
            [f.n / ca, f.b / cb, f.grad_s / self.cell_along],
        )
    }

    fn unmap(&self, uvw: Vec3) -> Point3 {
        let (c, t, n) = self.frame_at(uvw.z * self.cell_along);
        let b = t.cross(n);
        c + n * (uvw.x * self.cell[0]) + b * (uvw.y * self.cell[1])
    }

    fn period(&self) -> [Option<u32>; 3] {
        [None, None, self.cells_along]
    }

    fn excess(&self, p: Point3) -> f64 {
        let sat = 2.0 * self.margin;
        let Some(f) = self.foot(p) else {
            return sat;
        };
        let mut e = f.d.length() - self.radius;
        if !self.closed {
            e = e.max(-f.s).max(f.s - self.length);
        }
        e.min(sat)
    }

    fn excess_lipschitz(&self) -> f64 {
        self.excess_lip
    }

    fn margin(&self) -> f64 {
        self.margin
    }

    fn stretch(&self) -> (f64, f64) {
        self.stretch
    }

    fn cell_range(&self, _b: &Aabb3) -> [[i64; 2]; 3] {
        let [ca, cb, _] = self.cell;
        let r = self.radius;
        let w = match self.cells_along {
            Some(n) => [0, i64::from(n) - 1],
            None => [0, ceil_i(self.length / self.cell_along) - 1],
        };
        [
            [floor_i(-r / ca), ceil_i(r / ca) - 1],
            [floor_i(-r / cb), ceil_i(r / cb) - 1],
            w,
        ]
    }

    fn content_hash(&self) -> u64 {
        let mut vals: Vec<f64> = Vec::with_capacity(self.input.len() * 3 + 4);
        for p in &self.input {
            vals.extend(p.to_array());
        }
        vals.extend(self.cell);
        vals.push(self.radius);
        hash_f64s(
            b"AMGswp",
            &[u64::from(self.closed), self.input.len() as u64],
            &vals,
        )
    }
}

// ── the enum the graph holds ─────────────────────────────────────────────────────────────

/// The conformal maps a [`LatticeNode`](super::LatticeNode) can carry (a closed set, so the
/// `AMGI` encoding can store and rebuild them).
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum ConformalMap {
    /// Around an axis.
    Cylindrical(CylindricalMap),
    /// Around a centre.
    Spherical(SphericalMap),
    /// Along a path curve (boxed: it holds the sampled path).
    Sweep(Box<SweepMap>),
}

macro_rules! each {
    ($s:expr, $m:ident => $e:expr) => {
        match $s {
            ConformalMap::Cylindrical($m) => $e,
            ConformalMap::Spherical($m) => $e,
            ConformalMap::Sweep($m) => $e,
        }
    };
}

impl UvwMap for ConformalMap {
    fn map(&self, p: Point3) -> Vec3 {
        each!(self, m => m.map(p))
    }
    fn map_jacobian(&self, p: Point3) -> (Vec3, [Vec3; 3]) {
        each!(self, m => m.map_jacobian(p))
    }
    fn unmap(&self, uvw: Vec3) -> Point3 {
        each!(self, m => m.unmap(uvw))
    }
    fn period(&self) -> [Option<u32>; 3] {
        each!(self, m => m.period())
    }
    fn excess(&self, p: Point3) -> f64 {
        each!(self, m => m.excess(p))
    }
    fn excess_lipschitz(&self) -> f64 {
        each!(self, m => m.excess_lipschitz())
    }
    fn margin(&self) -> f64 {
        each!(self, m => m.margin())
    }
    fn stretch(&self) -> (f64, f64) {
        each!(self, m => m.stretch())
    }
    fn cell_range(&self, b: &Aabb3) -> [[i64; 2]; 3] {
        each!(self, m => m.cell_range(b))
    }
    fn content_hash(&self) -> u64 {
        each!(self, m => m.content_hash())
    }
}

impl From<CylindricalMap> for ConformalMap {
    fn from(m: CylindricalMap) -> Self {
        ConformalMap::Cylindrical(m)
    }
}
impl From<SphericalMap> for ConformalMap {
    fn from(m: SphericalMap) -> Self {
        ConformalMap::Spherical(m)
    }
}
impl From<SweepMap> for ConformalMap {
    fn from(m: SweepMap) -> Self {
        ConformalMap::Sweep(Box::new(m))
    }
}

// ── TPMS through a map (tape kernels) ────────────────────────────────────────────────────

/// Number of tape parameters of a `MapTpms` op.
pub(crate) const TPMS_PARAMS: usize = 8;

/// `(k_min, k_max)` wavenumbers of a map (`2π σ`).
fn wavenumbers(map: &dyn UvwMap) -> (f64, f64) {
    let (a, b) = map.stretch();
    (TAU * a, TAU * b)
}

/// Lipschitz bound of the raw TPMS distance estimate through `map`.
pub(crate) fn tpms_lipschitz(kind: TpmsKind, map: &dyn UvwMap) -> f64 {
    let (a, b) = map.stretch();
    let r = b / a;
    kind.lipschitz() * r * r * MAP_LIPSCHITZ_FACTOR
}

/// Clamp of the raw TPMS distance estimate through `map` (mm).
pub(crate) fn tpms_clamp(map: &dyn UvwMap) -> f64 {
    tpms::CLAMP / wavenumbers(map).0
}

/// Slope of the empty value `slope · excess` outside the domain: at `excess = margin` it
/// exceeds every lattice value (the clamp plus the largest `|thickness|`).
pub(crate) fn empty_slope(map: &dyn UvwMap, thickness_abs_max: f64) -> f64 {
    (tpms_clamp(map) + thickness_abs_max) / map.margin()
}

/// Tape parameters of a `MapTpms` op:
/// `[map index, code, floor, clamp, lipschitz, near, far, margin]`.
pub(crate) fn tpms_params(index: u32, kind: TpmsKind, map: &dyn UvwMap) -> [f64; TPMS_PARAMS] {
    let (kmin, kmax) = wavenumbers(map);
    let (near, far) = tpms::near_far(kind);
    [
        f64::from(index),
        f64::from(kind.code()),
        kmin * kind.gradient_floor(),
        tpms::CLAMP / kmin,
        tpms_lipschitz(kind, map),
        near / kmax,
        far / kmax,
        map.margin(),
    ]
}

/// The raw TPMS distance estimate through `map` at a lattice-frame point (`k` =
/// [`tpms_params`]); the clamp outside the regular band (`excess ≥ margin`), where the empty
/// value dominates.
pub(crate) fn tpms_value(map: &dyn UvwMap, k: &[f64], p: [f64; 3]) -> f64 {
    let q = Point3::from_array(p);
    if map.excess(q) >= k[7] {
        return k[3];
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "kind code 0..5"
    )]
    let code = k[1] as u8;
    let eval = |x: [f64; 3]| -> (f64, [f64; 3]) {
        let (u, j) = map.map_jacobian(Point3::from_array(x));
        let (f, g) = tpms::f_grad(code, (u * TAU).to_array());
        let g = (j[0] * g[0] + j[1] * g[1] + j[2] * g[2]) * TAU;
        (f, g.to_array())
    };
    tpms::foot_value(eval, p, k[2], k[5], k[6], k[3])
}

/// The interval of [`tpms_value`] over the ball `(c, r)`: the whole clamp range when the ball
/// reaches past the regular band, else `v(c) ± L r`.
pub(crate) fn tpms_interval(map: &dyn UvwMap, k: &[f64], c: Point3, r: f64) -> (f64, f64) {
    let clamp = k[3];
    if map.excess(c) + map.excess_lipschitz() * r >= k[7] {
        return (-clamp, clamp);
    }
    let v = tpms_value(map, k, c.to_array());
    let lr = k[4] * r;
    ((v - lr).max(-clamp), (v + lr).min(clamp))
}

// ── struts through a map ─────────────────────────────────────────────────────────────────

impl BeamGraph {
    /// Instantiates the unit cell `unit` through `map` (lattice frame `frame`, rigid) inside
    /// `region` (`d ≤ 0`): every cell of [`UvwMap::cell_range`] over `bounds` (the bounds in
    /// the lattice frame) is placed in `(u, v, w)`, its nodes are mapped to the world
    /// (`frame · unmap`) and joined by straight beams of `diameter`. Nodes are merged on their
    /// lattice coordinates (2⁻²⁰ cell, wrapped around closed axes, so a seam shares its
    /// nodes), then on their world positions within [`MERGE_DISTANCE`] (poles, the axis);
    /// repeated and zero-length beams are dropped; the beams are then kept, cut or dropped
    /// exactly as in [`BeamGraph::from_periodic`] against `region` ∩ the map's domain
    /// ([`UvwMap::excess`] ≤ [`DOMAIN_SLACK`], the same domain a TPMS through the map fills).
    /// Deterministic.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for an invalid unit cell or diameter, empty or infinite
    /// bounds, a frame that is not rigid, or more than [`MAX_BEAMS`] beams;
    /// [`ImplicitError::Cancelled`].
    #[allow(clippy::too_many_lines, reason = "one instancing pipeline")]
    pub fn from_conformal(
        unit: &UnitCell,
        map: &ConformalMap,
        frame: &Transform,
        diameter: f64,
        region: &dyn ScalarField,
        bounds: Aabb3,
        ctx: &JobCtx,
    ) -> ImplicitResult<BeamGraph> {
        crate::graph::validate_unit_cell(unit)?;
        let radius = 0.5 * positive(diameter, "thickness", "the strut diameter")?;
        if bounds.is_empty() || !(bounds.min.is_finite() && bounds.max.is_finite()) {
            return Err(invalid("bounds", "must be finite and not empty"));
        }
        let det = frame.matrix3.determinant();
        let ortho = (frame.matrix3.transpose() * frame.matrix3 - amg_core::Mat3::IDENTITY)
            .to_cols_array()
            .iter()
            .all(|v| v.abs() < 1e-9);
        if !(ortho && (det - 1.0).abs() < 1e-9) {
            return Err(invalid(
                "frame",
                "the lattice frame must be rigid (no scale)",
            ));
        }
        let inv = frame.inverse();
        let lb = Aabb3::from_points(corners(&bounds).map(|p| inv.transform_point3(p)));
        let range = map.cell_range(&lb);
        let counts = range.map(|[a, b]| (b - a + 1).max(0));
        let total = counts.iter().map(|&c| c as f64).product::<f64>() * unit.beams.len() as f64;
        if total.is_nan() || total > MAX_BEAMS as f64 {
            return Err(invalid(
                "bounds",
                format!("more than {MAX_BEAMS} beams ({total:.0}) before clipping"),
            ));
        }
        let period = map.period();

        // ── instantiate in (u, v, w) (sequential: deterministic order) ──
        const Q: f64 = (1u64 << 20) as f64;
        #[allow(
            clippy::cast_possible_truncation,
            reason = "lattice coordinates of bounded cell ranges"
        )]
        let key_of = |l: [f64; 3]| -> [i64; 3] {
            let mut k = l.map(|v| (v * Q).round() as i64);
            for i in 0..3 {
                if let Some(n) = period[i] {
                    k[i] = k[i].rem_euclid(i64::from(n) * (1i64 << 20));
                }
            }
            k
        };
        let mut node_ids: HashMap<[i64; 3], u32> = HashMap::new();
        let mut positions: Vec<Point3> = Vec::new();
        let mut cell_beams: Vec<(u32, u32)> = Vec::new();
        let unit_nodes: Vec<[f64; 3]> = unit.nodes.iter().map(|n| n.to_array()).collect();
        let [ru, rv, rw] = range;
        let mut done = 0i64;
        for cw in rw[0]..=rw[1] {
            ctx.checkpoint()?;
            for cv in rv[0]..=rv[1] {
                for cu in ru[0]..=ru[1] {
                    let c = [cu as f64, cv as f64, cw as f64];
                    let mut id = |u: usize| -> u32 {
                        let l = [0, 1, 2].map(|i| c[i] + unit_nodes[u][i]);
                        *node_ids.entry(key_of(l)).or_insert_with(|| {
                            let p = map.unmap(Vec3::from_array(l));
                            positions.push(frame.transform_point3(p));
                            positions.len() as u32 - 1
                        })
                    };
                    for [a, b] in &unit.beams {
                        let (ia, ib) = (id(*a as usize), id(*b as usize));
                        cell_beams.push((ia, ib));
                    }
                }
            }
            done += 1;
            ctx.progress(0.25 * done as f32 / counts[2].max(1) as f32);
        }
        drop(node_ids);

        // ── merge coincident world positions (poles, the axis) ──
        let canon = merge_positions(&positions);
        ctx.checkpoint()?;
        let mut beam_set: HashMap<(u32, u32), ()> = HashMap::new();
        let mut beams: Vec<(u32, u32)> = Vec::new();
        for (a, b) in cell_beams {
            let (a, b) = (canon[a as usize], canon[b as usize]);
            let e = (a.min(b), a.max(b));
            if a != b && beam_set.insert(e, ()).is_none() {
                beams.push(e);
            }
        }
        drop(beam_set);
        ctx.progress(0.3);
        let clip = InDomain { region, map, inv };
        clip_to_region(&positions, &beams, radius, &clip, ctx)
    }
}

/// Slack of the domain clip of [`BeamGraph::from_conformal`] (mm): nodes on the domain's
/// boundary (the outer radius, the sphere's pole caps) stay whole despite rounding.
pub const DOMAIN_SLACK: f64 = 1e-6;

/// `region ∩ map domain`: `max(region(p), excess(frame⁻¹ p) − DOMAIN_SLACK)`.
struct InDomain<'a> {
    region: &'a dyn ScalarField,
    map: &'a ConformalMap,
    inv: Transform,
}

impl ScalarField for InDomain<'_> {
    fn value(&self, p: Point3) -> f64 {
        let e = self.map.excess(self.inv.transform_point3(p)) - DOMAIN_SLACK;
        self.region.value(p).max(e)
    }

    fn values(&self, ps: &[Point3], out: &mut [f64]) {
        self.region.values(ps, out);
        for (p, o) in ps.iter().zip(out.iter_mut()) {
            let e = self.map.excess(self.inv.transform_point3(*p)) - DOMAIN_SLACK;
            *o = o.max(e);
        }
    }
}

/// For each position, the index of the first position within [`MERGE_DISTANCE`] of it (its
/// canonical node).
fn merge_positions(positions: &[Point3]) -> Vec<u32> {
    let inv = 1.0 / MERGE_DISTANCE;
    #[allow(
        clippy::cast_possible_truncation,
        reason = "world coordinates far below 2^63 × MERGE_DISTANCE"
    )]
    let key = |p: Point3| -> [i64; 3] { (p * inv).floor().to_array().map(|v| v as i64) };
    let mut buckets: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let mut canon = Vec::with_capacity(positions.len());
    for (i, p) in positions.iter().enumerate() {
        let k = key(*p);
        let mut found = None;
        'search: for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(list) = buckets.get(&[k[0] + dx, k[1] + dy, k[2] + dz]) {
                        for &j in list {
                            if (positions[j as usize] - *p).length() <= MERGE_DISTANCE {
                                found = Some(j);
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
        match found {
            Some(j) => canon.push(j),
            None => {
                buckets.entry(k).or_default().push(i as u32);
                canon.push(i as u32);
            }
        }
    }
    canon
}
