//! Profiles on cylinders and cones (S04 SOL-26): the sketch is unrolled onto the face (wrap) or
//! projected onto it along the sketch normal (project), and the emboss solid between the face
//! and its offset by the depth is built from faces and sewn.
//!
//! - **Frame.** The sketch plane is parallel to the axis `A`. Sketch points get coordinates
//!   `u` (across the axis, along `U = A × r̂`) and `v` (along `A`, from the surface frame's
//!   origin); `r̂ ⊥ A` is the radial direction towards the sketch, where `u = 0`.
//! - **Wrap.** On a cylinder `θ = u / r`; on a cone the development is isometric: the plane
//!   point `(x, y) = (u, ρc + σ (v − vc))` (`ρc` the slant distance from the apex at the
//!   profile centre's height `vc`, `σ` the sign of the half angle) has polar coordinates
//!   `(ρ, φ)` about the apex, and lands at slant distance `ρ` and `θ = φ / |sin α|`.
//! - **Project.** `θ = asin(u / r(v))` at height `v`.
//! - **Solid.** Every profile curve becomes two cubic B-splines (C1 Hermite pieces, refined
//!   until they are within [`FIT_TOL`] of the exact image), one on each of the two surfaces
//!   (the face's surface and its offset by the depth). A ruled B-spline face joins them; the
//!   two cap faces lie on the two surfaces. The faces are sewn into a solid.

use std::f64::consts::PI;

use amg_brep::geom::{BSplineCurveData, BSplineSurfaceData, CurveSeg, FaceBounds, Surface, Tag};
use amg_brep::{BrepKernel, SewOpts, Shape};
use amg_core::{Plane, Point2, Point3, Vec3};
use amg_doc::FeatureError;

use crate::solid::error::{SolidError, kerr};

/// Largest distance (mm) between a fitted curve and the exact image of the profile curve.
pub(super) const FIT_TOL: f64 = 1e-7;
/// Most cubic pieces per profile curve.
const MAX_PIECES: usize = 4096;
/// Distance within which the curves lie on their surface and faces are sewn (mm).
const FACE_TOL: f64 = 1e-5;
/// The profile must stay this far (rad) from the back of the face, where it would overlap.
const SEAM_MARGIN: f64 = 1e-3;

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// How sketch points reach the face.
#[derive(Copy, Clone, Debug, PartialEq)]
pub(super) enum Mapping {
    /// Arc length preserved (unrolled).
    Wrap,
    /// Along the sketch normal.
    Project,
}

/// A cylinder or cone in the unroll frame.
#[derive(Clone, Debug)]
pub(super) struct Developable {
    /// A point of the axis (the surface frame's origin).
    origin: Point3,
    /// Unit axis.
    axis: Vec3,
    /// Unit radial direction towards the sketch (`u = 0`).
    r_hat: Vec3,
    /// `axis × r_hat`.
    u_dir: Vec3,
    /// Radius at `origin`.
    r0: f64,
    /// Half angle (0 for a cylinder; negative when the radius shrinks along `axis`).
    alpha: f64,
    /// +1 when the face's outward normal is the surface's natural normal, else −1.
    side: f64,
    mapping: Mapping,
    /// Wrap on a cone: the profile centre's height `vc`.
    v_centre: f64,
}

impl Developable {
    /// The frame of `surface` for a sketch plane `sketch` and a profile centre `centre`.
    /// `outward` is the face's outward normal at `probe`.
    ///
    /// # Errors
    /// `Invalid { field: "face" | "profiles" }` for a sketch plane that is not parallel to the
    /// axis, or a surface that is neither a cylinder nor a cone.
    pub(super) fn new(
        surface: &Surface,
        sketch: &Plane,
        centre: Point3,
        probe: Point3,
        outward: Vec3,
        mapping: Mapping,
    ) -> Result<Developable, FeatureError> {
        let (frame, r0, alpha) = match surface {
            Surface::Cylinder { frame, radius } => (frame, *radius, 0.0),
            Surface::Cone {
                frame,
                ref_radius,
                half_angle,
            } => (frame, *ref_radius, *half_angle),
            _ => return Err(invalid("face", "select a cylindrical or conical face")),
        };
        let axis = frame.normal.get();
        let n = sketch.normal.get();
        if n.dot(axis).abs() > 1e-6 {
            return Err(invalid(
                "profiles",
                "the sketch plane must be parallel to the face's axis",
            ));
        }
        // Towards the sketch: the sketch normal, turned to the side the profile is on.
        let off = centre - frame.origin;
        let radial = off - axis * off.dot(axis);
        let r_hat = if radial.dot(n) < 0.0 { -n } else { n };
        let u_dir = axis.cross(r_hat);
        let mut d = Developable {
            origin: frame.origin,
            axis,
            r_hat,
            u_dir,
            r0,
            alpha,
            side: 1.0,
            mapping,
            v_centre: off.dot(axis),
        };
        let (h, theta) = d.cylindrical(probe);
        d.side = if d.natural_normal(h, theta).dot(outward) < 0.0 {
            -1.0
        } else {
            1.0
        };
        Ok(d)
    }

    /// Height and angle (from `r_hat`, towards `u_dir`) of a point.
    fn cylindrical(&self, p: Point3) -> (f64, f64) {
        let o = p - self.origin;
        let h = o.dot(self.axis);
        let x = o.dot(self.r_hat);
        let y = o.dot(self.u_dir);
        (h, y.atan2(x))
    }

    fn is_cone(&self) -> bool {
        self.alpha.abs() > 1e-12
    }

    fn radius(&self, h: f64) -> f64 {
        self.r0 + h * self.alpha.tan()
    }

    fn natural_normal(&self, _h: f64, theta: f64) -> Vec3 {
        let radial = self.r_hat * theta.cos() + self.u_dir * theta.sin();
        radial * self.alpha.cos() - self.axis * self.alpha.sin()
    }

    /// The sketch coordinates `(u, v)` of a point of the sketch plane.
    pub(super) fn sketch_uv(&self, p: Point3) -> Point2 {
        let o = p - self.origin;
        Point2::new(o.dot(self.u_dir), o.dot(self.axis))
    }

    /// Height and angle on the face of the sketch point `(u, v)`.
    fn on_face(&self, q: Point2) -> Result<(f64, f64), FeatureError> {
        let (u, v) = (q.x, q.y);
        let (h, theta) = match self.mapping {
            Mapping::Project => {
                let r = self.radius(v);
                if !(r > 0.0 && u.abs() < r) {
                    return Err(invalid(
                        "profiles",
                        "the profile is wider than the face; it can't be projected onto it",
                    ));
                }
                (v, (u / r).asin())
            }
            Mapping::Wrap if !self.is_cone() => (v, u / self.r0),
            Mapping::Wrap => {
                let (sin, cos) = self.alpha.sin_cos();
                let sigma = sin.signum();
                let rho_c = self.radius(self.v_centre) / sin.abs();
                let y = rho_c + sigma * (v - self.v_centre);
                let rho = u.hypot(y);
                if !(y > 0.0 && rho > 0.0) {
                    return Err(invalid(
                        "profiles",
                        "the profile reaches past the cone's apex",
                    ));
                }
                let phi = u.atan2(y);
                let apex = -self.r0 / self.alpha.tan();
                (apex + sigma * rho * cos, phi / sin.abs())
            }
        };
        if !(theta.is_finite() && theta.abs() < PI - SEAM_MARGIN) {
            return Err(invalid(
                "profiles",
                "the profile is longer than the face's circumference",
            ));
        }
        Ok((h, theta))
    }

    /// The point of the sketch point `q` on the face offset by `w` (mm, along the face's
    /// outward normal).
    pub(super) fn point(&self, q: Point2, w: f64) -> Result<Point3, FeatureError> {
        let (h, theta) = self.on_face(q)?;
        let r = self.radius(h);
        let radial = self.r_hat * theta.cos() + self.u_dir * theta.sin();
        let p = self.origin + self.axis * h + radial * r;
        Ok(p + self.natural_normal(h, theta) * (self.side * w))
    }

    /// The face's surface offset by `w` (mm, outward), with its seam at the back.
    ///
    /// # Errors
    /// `Invalid { field: "depth" }` when the offset closes the surface.
    pub(super) fn surface(&self, w: f64) -> Result<Surface, FeatureError> {
        let x = -self.r_hat;
        let frame = Plane {
            origin: self.origin,
            x: amg_core::Dir3::new_unchecked(x),
            y: amg_core::Dir3::new_unchecked(self.axis.cross(x)),
            normal: amg_core::Dir3::new_unchecked(self.axis),
        };
        let r = self.r0 + self.side * w / self.alpha.cos();
        if !self.is_cone() && r <= 0.0 {
            return Err(invalid(
                "depth",
                "the depth is larger than the face's radius",
            ));
        }
        Ok(if self.is_cone() {
            Surface::Cone {
                frame,
                ref_radius: r,
                half_angle: self.alpha,
            }
        } else {
            Surface::Cylinder { frame, radius: r }
        })
    }

    /// +1 when a counter-clockwise turn in sketch coordinates `(u, v)` is counter-clockwise seen
    /// from outside the face, else −1.
    pub(super) fn turn_sign(&self) -> f64 {
        self.side
    }

    /// The outward unit normal of the face at the sketch point `q`.
    #[cfg(test)]
    pub(super) fn normal(&self, q: Point2) -> Result<Vec3, FeatureError> {
        let (h, theta) = self.on_face(q)?;
        Ok(self.natural_normal(h, theta) * self.side)
    }
}

/// A cubic B-spline of C1 Hermite pieces through `points` with derivatives `ders` (per
/// piece, i.e. already scaled by the piece's parameter length); knots `0, 1, …, n`.
fn hermite(points: &[Point3], ders: &[Vec3]) -> BSplineCurveData {
    let n = points.len() - 1;
    let mut poles = Vec::with_capacity(2 * n + 2);
    poles.push(points[0]);
    for i in 0..=n {
        if i > 0 {
            poles.push(points[i] - ders[i] / 3.0);
        }
        if i < n {
            poles.push(points[i] + ders[i] / 3.0);
        }
    }
    poles.push(points[n]);
    let mut mults = vec![2; n + 1];
    mults[0] = 4;
    mults[n] = 4;
    BSplineCurveData {
        degree: 3,
        knots: (0..=n).map(|i| i as f64).collect(),
        mults,
        poles,
        weights: None,
        periodic: false,
    }
}

/// The Hermite piece through `(p0, d0)`, `(p1, d1)` at `s ∈ [0, 1]`.
fn hermite_at(p0: Point3, d0: Vec3, p1: Point3, d1: Vec3, s: f64) -> Point3 {
    let (s2, s3) = (s * s, s * s * s);
    p0 * (2.0 * s3 - 3.0 * s2 + 1.0)
        + d0 * (s3 - 2.0 * s2 + s)
        + p1 * (-2.0 * s3 + 3.0 * s2)
        + d1 * (s3 - s2)
}

/// The derivative of `f` at `t` over `[lo, hi]` (central differences, one-sided at the ends).
fn derivative(
    f: &impl Fn(f64) -> Result<[Point3; 2], FeatureError>,
    t: f64,
    lo: f64,
    hi: f64,
) -> Result<[Vec3; 2], FeatureError> {
    let h = 1e-6 * (hi - lo).abs().max(1e-9);
    let d = |a: [Point3; 2], b: [Point3; 2], c: [Point3; 2], k: [f64; 3], den: f64| {
        [0, 1].map(|j| (a[j] * k[0] + b[j] * k[1] + c[j] * k[2]) / den)
    };
    Ok(if t - h < lo {
        d(
            f(t)?,
            f(t + h)?,
            f(t + 2.0 * h)?,
            [-3.0, 4.0, -1.0],
            2.0 * h,
        )
    } else if t + h > hi {
        d(f(t)?, f(t - h)?, f(t - 2.0 * h)?, [3.0, -4.0, 1.0], 2.0 * h)
    } else {
        d(f(t - h)?, f(t)?, f(t + h)?, [-1.0, 0.0, 1.0], 2.0 * h)
    })
}

/// Fits the images of `seg` on the two offsets `ws`, refining until both are within
/// [`FIT_TOL`].
pub(super) fn fit_pair(
    dev: &Developable,
    to_sketch: &impl Fn(Point3) -> Point2,
    seg: &CurveSeg,
    ws: [f64; 2],
) -> Result<[BSplineCurveData; 2], FeatureError> {
    let (t0, t1) = (seg.t0, seg.t1);
    let (lo, hi) = (t0.min(t1), t0.max(t1));
    let f = |t: f64| -> Result<[Point3; 2], FeatureError> {
        let p = seg
            .curve
            .point_at(t)
            .ok_or_else(|| invalid("profiles", "a profile curve can't be evaluated"))?;
        let q = to_sketch(p);
        Ok([dev.point(q, ws[0])?, dev.point(q, ws[1])?])
    };
    let mut n = 1usize;
    loop {
        let dt = (t1 - t0) / n as f64;
        let mut pts: [Vec<Point3>; 2] = [Vec::with_capacity(n + 1), Vec::with_capacity(n + 1)];
        let mut ders: [Vec<Vec3>; 2] = [Vec::with_capacity(n + 1), Vec::with_capacity(n + 1)];
        for i in 0..=n {
            let t = if i == n { t1 } else { t0 + dt * i as f64 };
            let p = f(t)?;
            let d = derivative(&f, t, lo, hi)?;
            for j in 0..2 {
                pts[j].push(p[j]);
                ders[j].push(d[j] * dt);
            }
        }
        let mut err: f64 = 0.0;
        for i in 0..n {
            for s in [0.25, 0.5, 0.75] {
                let exact = f(t0 + dt * (i as f64 + s))?;
                for j in 0..2 {
                    let h = hermite_at(pts[j][i], ders[j][i], pts[j][i + 1], ders[j][i + 1], s);
                    err = err.max((h - exact[j]).length());
                }
            }
        }
        if err <= FIT_TOL || n >= MAX_PIECES {
            if !err.is_finite() || err > 1e3 * FIT_TOL {
                return Err(invalid(
                    "profiles",
                    "a profile curve can't be placed on the face accurately",
                ));
            }
            return Ok([hermite(&pts[0], &ders[0]), hermite(&pts[1], &ders[1])]);
        }
        n *= 2;
    }
}

/// The ruled B-spline surface between two curves of one knot vector (`u` along them, `v`
/// from `a` to `b`).
pub(super) fn ruled(a: &BSplineCurveData, b: &BSplineCurveData) -> Surface {
    let nu = a.poles.len();
    let mut poles = Vec::with_capacity(2 * nu);
    for i in 0..nu {
        poles.push(a.poles[i]);
        poles.push(b.poles[i]);
    }
    Surface::BSpline(BSplineSurfaceData {
        u_degree: a.degree,
        v_degree: 1,
        u_knots: a.knots.clone(),
        u_mults: a.mults.clone(),
        v_knots: vec![0.0, 1.0],
        v_mults: vec![2, 2],
        poles,
        nu: u32::try_from(nu).unwrap_or(u32::MAX),
        nv: 2,
        weights: None,
        u_periodic: false,
        v_periodic: false,
    })
}

/// A curve as a whole-range segment tagged `tag`.
pub(super) fn seg_of(c: &BSplineCurveData, tag: Tag) -> CurveSeg {
    CurveSeg {
        curve: amg_brep::geom::Curve3::BSpline(c.clone()),
        t0: 0.0,
        t1: c.knots.last().copied().unwrap_or(1.0),
        tag,
    }
}

/// One face on `surface` bounded by `loops` (outer first).
pub(super) fn cap(
    k: &dyn BrepKernel,
    surface: &Surface,
    loops: Vec<Vec<CurveSeg>>,
) -> Result<Shape, FeatureError> {
    k.make_face(surface, &FaceBounds::Loops(loops), FACE_TOL)
        .map(|b| b.face)
        .map_err(kerr)
}

/// A face on the whole of `surface` (the ruled sides).
pub(super) fn side(k: &dyn BrepKernel, surface: &Surface) -> Result<Shape, FeatureError> {
    k.make_face(surface, &FaceBounds::Natural, FACE_TOL)
        .map(|b| b.face)
        .map_err(kerr)
}

/// The sewing options of the emboss solid.
pub(super) fn sew_opts() -> SewOpts {
    SewOpts {
        tol: FACE_TOL,
        non_manifold: false,
        make_solid: true,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, reason = "tests")]
mod tests {
    use super::*;
    use amg_core::Dir3;

    fn cylinder(r: f64) -> Surface {
        Surface::Cylinder {
            frame: Plane::from_normal(Point3::ZERO, Dir3::Z),
            radius: r,
        }
    }

    fn xz() -> Plane {
        Plane {
            origin: Point3::ZERO,
            x: Dir3::X,
            y: Dir3::Z,
            normal: Dir3::new_unchecked(-Vec3::Y),
        }
    }

    #[test]
    fn wrap_on_a_cylinder_keeps_arc_length_and_height() {
        let d = Developable::new(
            &cylinder(20.0),
            &xz(),
            Point3::new(0.0, 0.0, 5.0),
            Point3::new(0.0, -20.0, 5.0),
            -Vec3::Y,
            Mapping::Wrap,
        )
        .unwrap();
        // u = 0 lies on the side of the sketch normal (−Y).
        let p = d.point(Point2::new(0.0, 7.0), 0.0).unwrap();
        assert!((p - Point3::new(0.0, -20.0, 7.0)).length() < 1e-12, "{p}");
        // A quarter turn of arc length.
        let q = d
            .point(Point2::new(20.0 * std::f64::consts::FRAC_PI_2, 0.0), 1.0)
            .unwrap();
        assert!((q.truncate().length() - 21.0).abs() < 1e-12);
        assert!((q.x.abs() - 21.0).abs() < 1e-12, "{q}");
        // Past half way round fails.
        assert!(d.point(Point2::new(20.0 * 3.2, 0.0), 0.0).is_err());
    }

    #[test]
    fn a_hole_face_offsets_towards_the_axis() {
        let d = Developable::new(
            &cylinder(20.0),
            &xz(),
            Point3::new(0.0, 0.0, 5.0),
            Point3::new(0.0, -20.0, 5.0),
            Vec3::Y,
            Mapping::Wrap,
        )
        .unwrap();
        let p = d.point(Point2::new(0.0, 0.0), 2.0).unwrap();
        assert!((p.truncate().length() - 18.0).abs() < 1e-12);
        match d.surface(2.0).unwrap() {
            Surface::Cylinder { radius, .. } => assert!((radius - 18.0).abs() < 1e-12),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn cone_development_is_isometric() {
        // Radius 10 at z = 0, growing 1:2 (tan α = 0.5).
        let alpha = 0.5f64.atan();
        let cone = Surface::Cone {
            frame: Plane::from_normal(Point3::ZERO, Dir3::Z),
            ref_radius: 10.0,
            half_angle: alpha,
        };
        let d = Developable::new(
            &cone,
            &xz(),
            Point3::new(0.0, 0.0, 4.0),
            Point3::new(0.0, -12.0, 4.0),
            Vec3::new(0.0, -alpha.cos(), -alpha.sin()),
            Mapping::Wrap,
        )
        .unwrap();
        // Distances between nearby sketch points are kept on the cone (to first order).
        let a = Point2::new(1.0, 4.0);
        let e = 1e-4;
        for dir in [Point2::new(e, 0.0), Point2::new(0.0, e), Point2::new(e, e)] {
            let pa = d.point(a, 0.0).unwrap();
            let pb = d.point(a + dir, 0.0).unwrap();
            let l = (pb - pa).length();
            assert!((l - dir.length()).abs() < 1e-8 * e.max(1.0), "{l}");
        }
        // Points stay on the cone.
        for q in [Point2::new(-3.0, 2.0), Point2::new(2.0, 6.0)] {
            let p = d.point(q, 0.0).unwrap();
            let r = p.truncate().length();
            assert!((r - (10.0 + 0.5 * p.z)).abs() < 1e-9, "{p}");
            // And the offset is a normal offset by 1.
            let o = d.point(q, 1.0).unwrap();
            assert!(((o - p).length() - 1.0).abs() < 1e-12);
            assert!((o - p).dot(d.normal(q).unwrap()) > 0.999_999);
        }
        match d.surface(1.0).unwrap() {
            Surface::Cone { ref_radius, .. } => {
                assert!((ref_radius - (10.0 + 1.0 / alpha.cos())).abs() < 1e-12);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn projection_keeps_the_lateral_position() {
        let d = Developable::new(
            &cylinder(20.0),
            &xz(),
            Point3::ZERO,
            Point3::new(0.0, -20.0, 0.0),
            -Vec3::Y,
            Mapping::Project,
        )
        .unwrap();
        let p = d.point(Point2::new(12.0, 3.0), 0.0).unwrap();
        assert!(
            (p.x.abs() - 12.0).abs() < 1e-12 && (p.z - 3.0).abs() < 1e-12,
            "{p}"
        );
        assert!(d.point(Point2::new(21.0, 0.0), 0.0).is_err());
    }

    #[test]
    fn hermite_fit_of_a_wrapped_line_is_within_tolerance() {
        let d = Developable::new(
            &cylinder(20.0),
            &xz(),
            Point3::ZERO,
            Point3::new(0.0, -20.0, 0.0),
            -Vec3::Y,
            Mapping::Wrap,
        )
        .unwrap();
        // A slanted line across the face: a helix piece.
        let seg = CurveSeg {
            curve: amg_brep::geom::Curve3::Line {
                origin: Point3::new(-5.0, 0.0, 0.0),
                dir: Dir3::new_unchecked(Vec3::new(1.0, 0.0, 1.0).normalize()),
            },
            t0: 0.0,
            t1: 10.0,
            tag: Tag(3),
        };
        let to_sketch = |p: Point3| d.sketch_uv(p);
        let [a, b] = fit_pair(&d, &to_sketch, &seg, [0.0, 1.0]).unwrap();
        assert_eq!(a.knots, b.knots);
        let c = amg_brep::geom::Curve3::BSpline(a.clone());
        let n = a.knots.len() - 1;
        for i in 0..=40 {
            let t = n as f64 * f64::from(i) / 40.0;
            let p = c.point_at(t).unwrap();
            assert!((p.truncate().length() - 20.0).abs() < 2.0 * FIT_TOL, "{p}");
        }
    }
}
