//! Design-space grid: frame, resolution and sizing (note §4).
//!
//! GEN-01 added the frame and [`GridFrame::plan`] (the bounds → voxel size → dims step the study
//! precheck uses for its voxel count and memory estimate). GEN-02 adds
//! [`GridFrame::plan_aligned`] (symmetry planes on node planes, multigrid-friendly dims) and
//! [`build_grid`], which classifies every element as [`Cell::Preserve`], [`Cell::Obstacle`],
//! [`Cell::Design`] or [`Cell::Void`] from the bodies' [`MeshSdf`](amg_implicit::MeshSdf)s
//! (note §4.3).

mod build;

pub use build::{
    BOUNDS_PADDING, DesignGrid, DesignSpace, NO_OWNER, SpaceBody, THIN_PRESERVE_SHARE, build_grid,
    codes, default_bounds,
};

use amg_core::{Aabb3, Point3};
use serde::{Deserialize, Serialize};

use crate::{Axis, AxisDir, TopoptError};

/// Most multigrid levels [`GridFrame::plan_aligned`] rounds dims for (dims become multiples of
/// `2^(levels − 1)`).
pub const MAX_MG_LEVELS: u32 = 12;

/// State of one element of the design grid (note §4.3).
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Cell {
    /// Outside the design bounds (padding): not optimised, `x̄ = 0`.
    Void = 0,
    /// Optimised.
    Design = 1,
    /// Inside a preserve body (dilated by half a cell): not optimised, `x̄ = 1`.
    Preserve = 2,
    /// Inside an obstacle body plus its offset: not optimised, `x̄ = 0`.
    Obstacle = 3,
}

impl Cell {
    /// Classification priority (note §4.3 order): Preserve > Obstacle > Design > Void. Used
    /// when mirrored cells disagree.
    pub fn priority(self) -> u8 {
        match self {
            Cell::Void => 0,
            Cell::Design => 1,
            Cell::Obstacle => 2,
            Cell::Preserve => 3,
        }
    }

    /// The fixed physical density of a non-design cell (`None` for [`Cell::Design`]).
    pub fn fixed_density(self) -> Option<f32> {
        match self {
            Cell::Design => None,
            Cell::Preserve => Some(1.0),
            Cell::Void | Cell::Obstacle => Some(0.0),
        }
    }
}

/// A symmetry plane on node plane `node_plane` of the grid along `axis` (normal = axis). The
/// grid is mirror-symmetric about it: `dims[axis] == 2 · node_plane`, and element index `i`
/// along the axis mirrors to `dims[axis] − 1 − i`.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SymmetryPlane {
    /// The plane normal.
    pub axis: Axis,
    /// Node index of the plane along `axis`.
    pub node_plane: u32,
}

impl SymmetryPlane {
    /// The element index mirrored across the plane along its axis.
    pub fn mirror(&self, i: u32) -> u32 {
        (2 * self.node_plane).wrapping_sub(1).wrapping_sub(i)
    }
}

/// Largest supported grid, elements (S14 design: "up to 8 M voxels").
pub const MAX_VOXELS: u64 = 8_000_000;
/// Default voxel count of a final run (owner, QUESTIONS #92).
pub const DEFAULT_VOXELS: u64 = 1_000_000;
/// Voxel count of a "quick preview" run (owner, QUESTIONS #92).
pub const PREVIEW_VOXELS: u64 = 125_000;

/// Grid resolution: a target element count or an explicit cell size.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Resolution {
    /// About this many elements over the design bounds.
    Voxels(u64),
    /// Cell size in mm (the in-plane size for additive studies with α ≠ 45°).
    Size(f64),
}

impl Default for Resolution {
    fn default() -> Self {
        Resolution::Voxels(DEFAULT_VOXELS)
    }
}

impl Resolution {
    /// True if the value is usable (`Voxels(n)` with `n > 0`, `Size(h)` finite and positive).
    pub fn is_valid(&self) -> bool {
        match *self {
            Resolution::Voxels(n) => n > 0,
            Resolution::Size(h) => h.is_finite() && h > 0.0,
        }
    }
}

/// Axis-aligned element grid. Element `(i, j, k)` spans `origin + (i, j, k) ⊙ h` to
/// `origin + (i + 1, j + 1, k + 1) ⊙ h`; x is fastest in every flat array.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GridFrame {
    /// Minimum corner, mm.
    pub origin: Point3,
    /// Cell size per axis, mm.
    pub h: [f64; 3],
    /// Elements per axis.
    pub dims: [u32; 3],
}

impl GridFrame {
    /// Number of elements.
    pub fn elem_count(&self) -> usize {
        self.dims.iter().map(|&d| d as usize).product()
    }

    /// Number of nodes, `(nx + 1)(ny + 1)(nz + 1)`.
    pub fn node_count(&self) -> usize {
        self.dims.iter().map(|&d| d as usize + 1).product()
    }

    /// Flat index of element `ijk` (x fastest).
    pub fn elem_index(&self, ijk: [u32; 3]) -> usize {
        let [nx, ny, _] = self.dims.map(|d| d as usize);
        let [i, j, k] = ijk.map(|v| v as usize);
        i + nx * (j + ny * k)
    }

    /// `(i, j, k)` of flat element index `e`.
    pub fn elem_ijk(&self, e: usize) -> [u32; 3] {
        let [nx, ny, _] = self.dims.map(|d| d as usize);
        let i = e % nx;
        let j = (e / nx) % ny;
        let k = e / (nx * ny);
        // Each part is below its u32 dimension.
        [i, j, k].map(|v| u32::try_from(v).unwrap_or(u32::MAX))
    }

    /// Centre of element `e`.
    pub fn elem_center(&self, e: usize) -> Point3 {
        self.elem_center_ijk(self.elem_ijk(e))
    }

    /// Centre of element `ijk`: `origin + (ijk + ½) ⊙ h`, computed per axis exactly like this
    /// (the voxeliser classifies these points).
    pub fn elem_center_ijk(&self, ijk: [u32; 3]) -> Point3 {
        Point3::new(
            self.origin.x + (f64::from(ijk[0]) + 0.5) * self.h[0],
            self.origin.y + (f64::from(ijk[1]) + 0.5) * self.h[1],
            self.origin.z + (f64::from(ijk[2]) + 0.5) * self.h[2],
        )
    }

    /// Flat index of node `ijk` (`0 ≤ ijk ≤ dims`, x fastest).
    pub fn node_index(&self, ijk: [u32; 3]) -> usize {
        let [nx, ny, _] = self.dims.map(|d| d as usize + 1);
        let [i, j, k] = ijk.map(|v| v as usize);
        i + nx * (j + ny * k)
    }

    /// `(i, j, k)` of flat node index `n`.
    pub fn node_ijk(&self, n: usize) -> [u32; 3] {
        let [nx, ny, _] = self.dims.map(|d| d as usize + 1);
        let i = n % nx;
        let j = (n / nx) % ny;
        let k = n / (nx * ny);
        [i, j, k].map(|v| u32::try_from(v).unwrap_or(u32::MAX))
    }

    /// Position of node `ijk`: `origin + ijk ⊙ h`.
    pub fn node_position(&self, ijk: [u32; 3]) -> Point3 {
        Point3::new(
            self.origin.x + f64::from(ijk[0]) * self.h[0],
            self.origin.y + f64::from(ijk[1]) * self.h[1],
            self.origin.z + f64::from(ijk[2]) * self.h[2],
        )
    }

    /// The smallest cell size.
    pub fn h_min(&self) -> f64 {
        self.h[0].min(self.h[1]).min(self.h[2])
    }

    /// The element containing `p` (half-open cells; the max faces belong to the last cell).
    pub fn elem_at(&self, p: Point3) -> Option<[u32; 3]> {
        let mut out = [0u32; 3];
        for a in 0..3 {
            let t = (p[a] - self.origin[a]) / self.h[a];
            let n = f64::from(self.dims[a]);
            if !(t >= 0.0 && t <= n) {
                return None;
            }
            // `t` is in `0..=n` with `n < 2^32`, so the cast is exact after `floor`.
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "t is finite and in 0..=dims, checked above"
            )]
            let i = (t.floor() as u32).min(self.dims[a].saturating_sub(1));
            out[a] = i;
        }
        Some(out)
    }

    /// The box the grid covers.
    pub fn bounds(&self) -> Aabb3 {
        let ext = Point3::new(
            f64::from(self.dims[0]) * self.h[0],
            f64::from(self.dims[1]) * self.h[1],
            f64::from(self.dims[2]) * self.h[2],
        );
        Aabb3::new(self.origin, self.origin + ext)
    }

    /// A grid over `bounds` at `resolution` (note §4.2, without the symmetry and multigrid
    /// adjustments GEN-02 makes; those grow each dim by less than one coarse cell).
    ///
    /// `build` is the additive build direction and overhang angle α (radians): the cell size
    /// along the build axis is `h · tan α` (note §7.2). `Voxels(n)` picks `h` so the cell
    /// volume is `V / n`; dims are `ceil(size / h)`, at least 1.
    pub fn plan(
        bounds: &Aabb3,
        resolution: Resolution,
        build: Option<(AxisDir, f64)>,
    ) -> Result<GridFrame, TopoptError> {
        let size = bounds.size();
        if bounds.is_empty() || !size.is_finite() || size.min_element() <= 0.0 {
            return Err(TopoptError::Invalid(format!(
                "design bounds {bounds:?} are empty or not finite"
            )));
        }
        if !resolution.is_valid() {
            return Err(TopoptError::Invalid(format!(
                "resolution {resolution:?} must be positive"
            )));
        }
        let aspect = match build {
            Some((dir, alpha)) => {
                let t = alpha.tan();
                if !(t.is_finite() && t > 0.0) {
                    return Err(TopoptError::AngleRange(alpha.to_degrees()));
                }
                let mut a = [1.0; 3];
                a[dir.axis.index()] = t;
                a
            }
            None => [1.0; 3],
        };
        let h0 = match resolution {
            Resolution::Size(h) => h,
            Resolution::Voxels(n) => {
                // Cell volume h³·Π aspect = V / n.
                #[allow(
                    clippy::cast_precision_loss,
                    reason = "voxel counts are far below 2^53"
                )]
                let n = n as f64;
                let v = size.x * size.y * size.z;
                (v / (n * aspect[0] * aspect[1] * aspect[2])).cbrt()
            }
        };
        let h = aspect.map(|a| a * h0);
        let mut dims = [0u32; 3];
        for a in 0..3 {
            let n = (size[a] / h[a]).ceil().max(1.0);
            if !(n.is_finite() && n <= f64::from(u32::MAX)) {
                return Err(TopoptError::Invalid(format!(
                    "cell size {:.3e} mm is too small for {:.3} mm bounds",
                    h[a], size[a]
                )));
            }
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "n is a finite integer in 1..=u32::MAX, checked above"
            )]
            let n = n as u32;
            dims[a] = n;
        }
        Ok(GridFrame {
            origin: bounds.min,
            h,
            dims,
        })
    }

    /// The design grid over `bounds` (note §4.2): [`plan`](Self::plan)'s cell size, then per
    /// axis
    /// - with a symmetry plane `x_axis = at`: the bounds are mirrored across the plane (their
    ///   symmetric hull) and the grid is made symmetric about it, so the plane is node plane
    ///   `m` and `dims = 2m`;
    /// - every dim is rounded up to a multiple of `2^(mg_levels − 1)` (each multigrid level
    ///   halves cleanly). The extra cells go to both sides equally, except along an additive
    ///   build axis, where the grid starts exactly at the build-plate side of the bounds and
    ///   all extra cells go to the far side (the plate stays the grid's first layer, GEN-06).
    ///
    /// The cell size is planned on the symmetric hull. Returns the frame and one
    /// [`SymmetryPlane`] per input plane, in input order.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for empty bounds, a bad resolution, a non-finite plane, two
    /// planes on one axis, a plane outside the bounds, `mg_levels > MAX_MG_LEVELS`, or more
    /// than [`MAX_VOXELS`] elements; [`TopoptError::AngleRange`] for a bad build angle.
    pub fn plan_aligned(
        bounds: &Aabb3,
        resolution: Resolution,
        build: Option<(AxisDir, f64)>,
        symmetry: &[(Axis, f64)],
        mg_levels: u32,
    ) -> Result<(GridFrame, Vec<SymmetryPlane>), TopoptError> {
        if mg_levels > MAX_MG_LEVELS {
            return Err(TopoptError::Invalid(format!(
                "{mg_levels} multigrid levels (at most {MAX_MG_LEVELS})"
            )));
        }
        let hull = symmetric_hull(bounds, symmetry)?;
        let h = GridFrame::plan(&hull, resolution, build)?.h;
        let q = 1u32 << mg_levels.max(1).saturating_sub(1);
        let mut origin = hull.min;
        let mut dims = [0u32; 3];
        let mut planes = Vec::with_capacity(symmetry.len());
        for a in 0..3 {
            let (lo, hi) = (hull.min[a], hull.max[a]);
            if let Some(&(axis, at)) = symmetry.iter().find(|(ax, _)| ax.index() == a) {
                let half = (at - lo).max(hi - at);
                let mut m = cells_for(half, h[a])?;
                if q >= 2 {
                    m = round_up(m, q / 2)?;
                }
                dims[a] = m.checked_mul(2).ok_or_else(|| too_small(h[a], half))?;
                origin[a] = at - f64::from(m) * h[a];
                planes.push((axis, m));
            } else {
                let n = cells_for(hi - lo, h[a])?;
                let n2 = round_up(n, q)?;
                let extra = n2 - n;
                dims[a] = n2;
                origin[a] = match build {
                    // Build plate at the top: the grid's last node plane is the bounds' top.
                    Some((dir, _)) if dir.axis.index() == a && !dir.positive => {
                        hi - f64::from(n2) * h[a]
                    }
                    // Build plate at the bottom: the grid starts at the bounds' bottom.
                    Some((dir, _)) if dir.axis.index() == a => lo,
                    _ => lo - f64::from(extra / 2) * h[a],
                };
            }
        }
        // Input order for the returned planes.
        let planes = symmetry
            .iter()
            .map(|(axis, _)| SymmetryPlane {
                axis: *axis,
                node_plane: planes
                    .iter()
                    .find(|(ax, _)| ax == axis)
                    .map_or(0, |(_, m)| *m),
            })
            .collect();
        let frame = GridFrame { origin, h, dims };
        let n = frame.elem_count_u64();
        if n > MAX_VOXELS {
            return Err(TopoptError::Invalid(format!(
                "the grid would have {n} voxels (at most {MAX_VOXELS})"
            )));
        }
        Ok((frame, planes))
    }

    /// [`elem_count`](Self::elem_count) as `u64`, saturating (no overflow on 32-bit hosts).
    pub fn elem_count_u64(&self) -> u64 {
        self.dims
            .iter()
            .fold(1u64, |acc, &d| acc.saturating_mul(u64::from(d)))
    }

    /// [`node_count`](Self::node_count) as `u64`, saturating.
    pub fn node_count_u64(&self) -> u64 {
        self.dims
            .iter()
            .fold(1u64, |acc, &d| acc.saturating_mul(u64::from(d) + 1))
    }
}

/// `bounds` mirrored across every symmetry plane (their union), after checking the planes.
pub(crate) fn symmetric_hull(
    bounds: &Aabb3,
    symmetry: &[(Axis, f64)],
) -> Result<Aabb3, TopoptError> {
    let size = bounds.size();
    if bounds.is_empty() || !size.is_finite() || size.min_element() <= 0.0 {
        return Err(TopoptError::Invalid(format!(
            "design bounds {bounds:?} are empty or not finite"
        )));
    }
    let mut hull = *bounds;
    for (n, &(axis, at)) in symmetry.iter().enumerate() {
        let a = axis.index();
        if symmetry[..n].iter().any(|(ax, _)| *ax == axis) {
            return Err(TopoptError::Invalid(format!(
                "two symmetry planes normal to {}",
                axis.name()
            )));
        }
        let tol = 1e-9 * size.max_element();
        if !at.is_finite() || at < bounds.min[a] - tol || at > bounds.max[a] + tol {
            return Err(TopoptError::Invalid(format!(
                "symmetry plane {} = {at} lies outside the design bounds {:.3}..{:.3}",
                axis.name(),
                bounds.min[a],
                bounds.max[a]
            )));
        }
        hull.min[a] = bounds.min[a].min(2.0 * at - bounds.max[a]);
        hull.max[a] = bounds.max[a].max(2.0 * at - bounds.min[a]);
    }
    Ok(hull)
}

/// Cells of size `h` that cover `len` (at least 1); a length within 1e-9 cells of a whole
/// number of cells gets that number (no sliver layer from rounding).
fn cells_for(len: f64, h: f64) -> Result<u32, TopoptError> {
    let n = (len / h - 1e-9).ceil().max(1.0);
    if !(n.is_finite() && n <= f64::from(u32::MAX)) {
        return Err(too_small(h, len));
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "n is a finite integer in 1..=u32::MAX, checked above"
    )]
    Ok(n as u32)
}

/// `n` rounded up to a multiple of `q ≥ 1`.
fn round_up(n: u32, q: u32) -> Result<u32, TopoptError> {
    let q = q.max(1);
    n.div_ceil(q)
        .checked_mul(q)
        .ok_or_else(|| TopoptError::Invalid(format!("{n} cells overflow when rounded to {q}")))
}

fn too_small(h: f64, len: f64) -> TopoptError {
    TopoptError::Invalid(format!(
        "cell size {h:.3e} mm is too small for {len:.3} mm bounds"
    ))
}

#[cfg(test)]
mod tests {
    #![allow(clippy::float_cmp, reason = "exact values")]
    use super::*;
    use crate::Axis;

    fn cube(s: f64) -> Aabb3 {
        Aabb3::new(Point3::ZERO, Point3::splat(s))
    }

    #[test]
    fn plan_by_size_and_by_count() {
        let g = GridFrame::plan(&cube(10.0), Resolution::Size(1.0), None).unwrap();
        assert_eq!(g.dims, [10, 10, 10]);
        assert_eq!(g.elem_count(), 1000);
        assert_eq!(g.node_count(), 1331);
        assert_eq!(g.bounds(), cube(10.0));
        let g = GridFrame::plan(
            &Aabb3::new(Point3::ZERO, Point3::new(200.0, 100.0, 50.0)),
            Resolution::Voxels(DEFAULT_VOXELS),
            None,
        )
        .unwrap();
        let n = g.elem_count_u64();
        assert!(
            (DEFAULT_VOXELS..DEFAULT_VOXELS * 11 / 10).contains(&n),
            "{n}"
        );
        assert_eq!(g.h[0], g.h[1]);
    }

    #[test]
    fn additive_aspect() {
        let alpha = 55f64.to_radians();
        let g = GridFrame::plan(
            &cube(50.0),
            Resolution::Voxels(100_000),
            Some((AxisDir::PLUS_Z, alpha)),
        )
        .unwrap();
        assert!((g.h[2] / g.h[0] - alpha.tan()).abs() < 1e-12);
        let n = g.elem_count_u64();
        assert!((100_000..112_000).contains(&n), "{n}");
        let g = GridFrame::plan(
            &cube(50.0),
            Resolution::Size(1.0),
            Some((
                AxisDir {
                    axis: Axis::X,
                    positive: false,
                },
                alpha,
            )),
        )
        .unwrap();
        assert_eq!(g.h[1], 1.0);
        assert!((g.h[0] - alpha.tan()).abs() < 1e-15);
    }

    #[test]
    fn plan_rejects_bad_input() {
        for (b, r) in [
            (Aabb3::EMPTY, Resolution::Size(1.0)),
            (cube(1.0), Resolution::Size(0.0)),
            (cube(1.0), Resolution::Size(f64::NAN)),
            (cube(1.0), Resolution::Voxels(0)),
            (cube(1e9), Resolution::Size(1e-9)),
        ] {
            assert!(GridFrame::plan(&b, r, None).is_err(), "{b:?} {r:?}");
        }
    }

    #[test]
    fn indexing() {
        let g = GridFrame {
            origin: Point3::new(-1.0, 0.0, 2.0),
            h: [0.5, 1.0, 2.0],
            dims: [4, 3, 2],
        };
        for e in 0..g.elem_count() {
            let ijk = g.elem_ijk(e);
            assert_eq!(g.elem_index(ijk), e);
            assert_eq!(g.elem_at(g.elem_center(e)), Some(ijk));
        }
        assert_eq!(g.elem_at(g.bounds().max), Some([3, 2, 1]));
        assert_eq!(g.elem_at(Point3::new(-1.1, 0.0, 2.0)), None);
        assert_eq!(g.elem_at(Point3::NAN), None);
    }
}
