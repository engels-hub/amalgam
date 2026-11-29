//! The ground grid (RND-17): an adaptive grid on the world XY plane (Z up), drawn per view
//! ([`crate::ViewStyle::ground_grid`]) as one full-screen pass over the final image, before the
//! overlays (so overlay axes, sketch curves and gizmos lie over its lines).
//!
//! - **Plane.** `z = 0`. [`Camera::up`] is the view's up direction, not a world up axis, so it
//!   does not move the plane.
//! - **Spacing** ([`ground_grid_spacing`]) follows the view scale (the pixel size at the camera
//!   target) in powers of ten: minor lines 5 to 50 px apart, every tenth one major. Just before a
//!   level leaves, its lines fade out and the next ones turn from major into minor, so a
//!   change of level does not pop.
//! - **Depth.** The shader intersects each pixel's ray with the plane and compares the hit with
//!   the scene depth; geometry in front (or coplanar) hides the grid. Nothing is tessellated, so
//!   the grid does not depend on the orthographic clip range.
//! - **Fading.** With the distance from the middle of the view and at grazing view angles; lines
//!   too dense for the pixel grid (far away in perspective) fade out per pixel.
//! - **Picking.** The grid has no pick pipeline.

use amg_core::{Point3, Vec3};

use crate::camera::{Camera, DepthRange, Projection};

/// Minor lines are at least this far apart at the view scale, px (and less than ten times it).
pub const GROUND_GRID_MIN_PX: f64 = 5.0;
/// The grid fades from full strength at this many half view diagonals from the middle of the
/// view (so a face-on view is not faded) ...
const FADE_START: f64 = 1.5;
/// ... to nothing at this many.
const FADE_END: f64 = 6.0;
/// The middle of the view on the plane is at most this many target heights from the point below
/// the target (near-horizontal views).
const MAX_CENTER_SHIFT: f64 = 10.0;

/// The line spacing of the ground grid at one view scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundGridSpacing {
    /// Distance between minor lines, mm (a power of ten).
    pub minor_mm: f64,
    /// Distance between major lines, mm (`10 × minor_mm`).
    pub major_mm: f64,
    /// Where the view is within the level, in `[0, 1)`: 0 just before the minor lines
    /// disappear (zooming out), towards 1 as they spread to ten times [`GROUND_GRID_MIN_PX`].
    /// The level crossfade happens below 0.3.
    pub blend: f64,
}

/// The spacing for a view scale of `mm_per_px` (the pixel size at the camera target): the minor
/// spacing is the smallest power of ten at least [`GROUND_GRID_MIN_PX`] pixels wide. A scale
/// that is not a positive finite number counts as 1 mm per pixel.
pub fn ground_grid_spacing(mm_per_px: f64) -> GroundGridSpacing {
    let scale = if mm_per_px.is_finite() && mm_per_px > 0.0 {
        mm_per_px.clamp(1e-12, 1e12)
    } else {
        1.0
    };
    let wanted = (GROUND_GRID_MIN_PX * scale).log10();
    // The tolerance keeps an exact power of ten on its own level despite rounding.
    let level = (wanted - 1e-9).ceil();
    let minor_mm = 10f64.powf(level);
    GroundGridSpacing {
        minor_mm,
        major_mm: 10.0 * minor_mm,
        blend: (level - wanted).clamp(0.0, 1.0),
    }
}

/// The uniform of `shaders/ground_grid.wgsl` (`GroundGrid`). Plane coordinates are relative to
/// an offset snapped to a multiple of the coarsest spacing near the middle of the view, so they
/// stay small in f32 wherever the lines are visible.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct GroundGridUniform {
    /// The eye in plane coordinates `(u, v, height)`; w = 1 for an orthographic camera.
    pub eye: [f32; 4],
    /// Half the view width along the camera right (at depth 1 in perspective); w unused.
    pub right: [f32; 4],
    /// Half the view height along the camera up, likewise.
    pub up: [f32; 4],
    /// Unit viewing direction.
    pub forward: [f32; 4],
    /// Linear RGB of the lines; a = strength of the major lines.
    pub color: [f32; 4],
    /// x = minor spacing mm, y = level blend, z / w = distance fade start and end, mm.
    pub levels: [f32; 4],
    /// xy = middle of the fade (plane coordinates), zw = view size, px.
    pub center_size: [f32; 4],
    /// x = near, y = far (orthographic), mm: scene depth to view distance.
    pub depth: [f32; 4],
}

/// The uniform for a view of `size_px` seen by `camera` with the scene's depth range.
pub(crate) fn ground_grid_uniform(
    camera: &Camera,
    size_px: [u32; 2],
    range: DepthRange,
    color: [f32; 3],
) -> GroundGridUniform {
    let forward = camera.forward().get();
    let (right, up) = {
        let right = forward.cross(camera.up.get());
        // A view along its own up vector: any perpendicular direction.
        let right = if right.length_squared() > 1e-18 {
            right.normalize()
        } else {
            forward.any_orthonormal_vector()
        };
        (right, right.cross(forward))
    };
    let aspect = f64::from(size_px[0].max(1)) / f64::from(size_px[1].max(1));
    let (half_h, ortho) = match camera.projection {
        Projection::Perspective { fov_y } => ((fov_y * 0.5).tan(), false),
        Projection::Orthographic { height } => (height * 0.5, true),
    };
    let scale = camera.pixel_size_at(camera.target, size_px);
    let spacing = ground_grid_spacing(scale);

    // Where the central ray meets the plane, kept near the point below the target.
    let target = camera.target;
    let mut shift = Vec3::ZERO;
    if forward.z.abs() > 1e-9 {
        shift = forward * (-target.z / forward.z);
        shift.z = 0.0;
        let limit = MAX_CENTER_SHIFT * target.z.abs();
        let length = shift.length();
        if length > limit && length > 0.0 {
            shift *= limit / length;
        }
    }
    let center = Point3::new(target.x + shift.x, target.y + shift.y, 0.0);
    let snap = 10.0 * spacing.major_mm;
    let offset = Point3::new(
        (center.x / snap).floor() * snap,
        (center.y / snap).floor() * snap,
        0.0,
    );
    let half_diagonal = 0.5 * scale * f64::from(size_px[1].max(1)) * (1.0 + aspect * aspect).sqrt();
    let v4 = |v: Vec3, w: f64| [v.x as f32, v.y as f32, v.z as f32, w as f32];
    GroundGridUniform {
        eye: v4(camera.eye - offset, if ortho { 1.0 } else { 0.0 }),
        right: v4(right * (half_h * aspect), 0.0),
        up: v4(up * half_h, 0.0),
        forward: v4(forward, 0.0),
        color: [color[0], color[1], color[2], 1.0],
        levels: [
            spacing.minor_mm as f32,
            spacing.blend as f32,
            (FADE_START * half_diagonal) as f32,
            (FADE_END * half_diagonal) as f32,
        ],
        center_size: [
            (center.x - offset.x) as f32,
            (center.y - offset.y) as f32,
            size_px[0] as f32,
            size_px[1] as f32,
        ],
        depth: [
            range.near as f32,
            if range.far.is_finite() {
                range.far as f32
            } else {
                0.0
            },
            0.0,
            0.0,
        ],
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact values")]
mod tests {
    use super::*;
    use amg_core::Dir3;

    #[test]
    fn spacing_follows_the_view_scale_in_powers_of_ten() {
        // Three zoom levels: 1, 10 and 100 mm majors.
        for (mm_per_px, major) in [(0.01, 1.0), (0.1, 10.0), (1.0, 100.0)] {
            let s = ground_grid_spacing(mm_per_px);
            assert!((s.major_mm / major - 1.0).abs() < 1e-12, "{s:?}");
            assert!((s.minor_mm / (major / 10.0) - 1.0).abs() < 1e-12, "{s:?}");
        }
        // Over twelve decades the minor lines are 5 to 50 px apart.
        for k in 0..2000 {
            let mm_per_px = 10f64.powf(-6.0 + 12.0 * f64::from(k) / 2000.0);
            let s = ground_grid_spacing(mm_per_px);
            let px = s.minor_mm / mm_per_px;
            assert!(
                (5.0 - 1e-6..50.0 + 1e-6).contains(&px),
                "{mm_per_px}: {s:?}"
            );
            assert!((0.0..=1.0).contains(&s.blend));
        }
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(ground_grid_spacing(bad), ground_grid_spacing(1.0));
        }
    }

    #[test]
    fn level_blend_is_continuous_across_a_level_change() {
        // The level changes where the minor lines reach 5 px: 10 mm / 5 px = 2 mm per px.
        let before = ground_grid_spacing(2.0 * (1.0 - 1e-6));
        let after = ground_grid_spacing(2.0 * (1.0 + 1e-6));
        assert_eq!(before.minor_mm, 10.0);
        assert_eq!(after.minor_mm, 100.0);
        assert!(before.blend < 1e-5, "{before:?}");
        assert!(after.blend > 1.0 - 1e-5, "{after:?}");
    }

    #[test]
    fn plane_coordinates_stay_small_far_from_the_origin() {
        let target = Point3::new(123_456.7, -98_765.4, 0.0);
        let camera = Camera {
            eye: target + Vec3::new(0.0, -30.0, 40.0),
            target,
            up: Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.7 },
        };
        let u = ground_grid_uniform(&camera, [800, 600], camera.default_depth_range(), [0.5; 3]);
        let spacing = ground_grid_spacing(camera.pixel_size_at(target, [800, 600]));
        let snap = 10.0 * spacing.major_mm;
        for k in 0..2 {
            let c = f64::from(u.center_size[k]);
            assert!((0.0..snap).contains(&c), "{c} vs {snap}");
            // The offset removed from the eye is a whole number of coarsest spacings.
            let offset = [camera.eye.x, camera.eye.y][k] - f64::from(u.eye[k]);
            assert!((offset / snap - (offset / snap).round()).abs() < 1e-3);
        }
    }

    #[test]
    fn a_view_along_its_up_vector_still_gives_a_basis() {
        let camera = Camera {
            eye: Point3::new(0.0, 0.0, 100.0),
            target: Point3::ZERO,
            up: Dir3::Z,
            projection: Projection::Orthographic { height: 10.0 },
        };
        let u = ground_grid_uniform(&camera, [100, 100], camera.default_depth_range(), [0.5; 3]);
        assert!(u.right.iter().chain(&u.up).all(|v| v.is_finite()));
        assert_eq!(u.eye[3], 1.0);
    }
}
