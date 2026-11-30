//! End-condition fields of the loft builder (KH-08): [`FaceField`], the
//! [`CrossBoundaryField`] of a B-rep face (G1/G2 to an adjacent face, S20 request R13), and
//! [`DraftField`], the "Direction" end condition with a take-off angle.

use amg_core::{Dir3, Point2, Point3, Tolerance, Vec3};
use amg_nurbs::skin::CrossBoundaryField;

use crate::kernel::BrepKernel;
use crate::shape::{FaceId, Shape};

/// The cross-boundary field of face `face` of `shape`, for `EndSpec::Tangent` / `Smooth`.
///
/// At a section point `p` with section tangent `du` the direction is `n × du` (unit; `n` the
/// face normal at the point of the face nearest to `p`), signed so that it points **away from
/// the face**: the loft continues the face across its boundary. The side is found by projecting
/// `p ± h·d` onto the face (`h` = 1e-4 × the face's box diagonal): the side whose point lands
/// off the face (farther from its projection) is the outside. Where both sides are on the face
/// (a section inside the face rather than on its boundary) the direction points toward
/// `toward` (the neighbouring section's centre, the trait's "loft interior").
///
/// The normal curvature is Euler's formula over the face's principal curvatures, signed against
/// the returned outward normal (`κ_n = S_dd · n`, so a convex face gives negative values).
pub struct FaceField<'a> {
    k: &'a dyn BrepKernel,
    shape: &'a Shape,
    face: FaceId,
    toward: Point3,
    h: f64,
}

impl std::fmt::Debug for FaceField<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FaceField")
            .field("face", &self.face)
            .field("toward", &self.toward)
            .finish_non_exhaustive()
    }
}

impl<'a> FaceField<'a> {
    /// The field of `face` of `shape`; `toward` breaks ties (see the type docs).
    pub fn new(k: &'a dyn BrepKernel, shape: &'a Shape, face: FaceId, toward: Point3) -> Self {
        let diag = shape
            .sub_shape(crate::shape::SubShape {
                kind: crate::shape::SubKind::Face,
                index: face.0,
            })
            .map_or_else(|_| shape.bbox().diagonal(), |f| f.bbox().diagonal());
        FaceField {
            k,
            shape,
            face,
            toward,
            h: 1e-4 * diag.max(1e-3),
        }
    }

    /// The face's uv at the point nearest to `p` and the surface data there.
    fn at(&self, p: Point3) -> Option<(Point2, crate::query::SurfacePoint)> {
        let (uv, _) = self
            .k
            .project_point_on_face(self.shape, self.face, p)
            .ok()?;
        let sp = self.k.eval_surface(self.shape, self.face, uv).ok()?;
        Some((uv, sp))
    }

    /// Distance from `q` to the face.
    fn off(&self, q: Point3) -> f64 {
        self.k
            .project_point_on_face(self.shape, self.face, q)
            .map_or(f64::INFINITY, |(_, x)| x.distance(q))
    }
}

impl CrossBoundaryField for FaceField<'_> {
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3> {
        let (_, sp) = self.at(p)?;
        let n = sp.normal.get();
        let d = Dir3::new(n.cross(du), &Tolerance::DEFAULT)?.get();
        let plus = self.off(p + d * self.h);
        let minus = self.off(p - d * self.h);
        // Off the face by a clear margin on one side only (on the face both distances are of
        // order h²κ; across the boundary one is of order h).
        let margin = 0.1 * self.h;
        let sign = if plus > minus + margin {
            1.0
        } else if minus > plus + margin {
            -1.0
        } else if d.dot(self.toward - p) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        Dir3::new(d * sign, &Tolerance::DEFAULT)
    }

    fn normal_curvature(&self, p: Point3, dir: Dir3) -> Option<(f64, Dir3)> {
        let (_, sp) = self.at(p)?;
        let n = sp.normal.get();
        let t = dir.get() - n * dir.get().dot(n);
        let t = Dir3::new(t, &Tolerance::DEFAULT)?.get();
        let e1 = sp.dir_min;
        let c = if e1.length() > 0.0 {
            t.dot(e1.normalize())
        } else {
            1.0
        };
        let c2 = (c * c).min(1.0);
        let k_euler = sp.k_min * c2 + sp.k_max * (1.0 - c2);
        // Convex-positive (`SurfacePoint`) → `S_dd · n` with the outward normal.
        Some((-k_euler, sp.normal))
    }
}

/// `EndSpec::Direction` with a non-zero angle: at each section point the take-off direction is
/// `cos(angle) · normal + sin(angle) · r`, with `normal` the section plane normal toward the
/// loft interior and `r = normal × du` turned to point away from the section centre (a positive
/// angle flares outward, like a draft).
#[derive(Clone, Copy, Debug)]
pub struct DraftField {
    /// Section plane normal toward the loft interior.
    pub normal: Vec3,
    /// Section centre.
    pub centre: Point3,
    /// Angle to the normal, rad.
    pub angle: f64,
}

impl CrossBoundaryField for DraftField {
    fn direction(&self, p: Point3, du: Vec3) -> Option<Dir3> {
        let r = Dir3::new(self.normal.cross(du), &Tolerance::DEFAULT)?.get();
        let r = if r.dot(p - self.centre) >= 0.0 { r } else { -r };
        Dir3::new(
            self.normal * self.angle.cos() + r * self.angle.sin(),
            &Tolerance::DEFAULT,
        )
    }
}
