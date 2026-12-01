//! Scalar types the tape interpreter is generic over: `f64` for values and [`Dual`] (value +
//! gradient, forward-mode automatic differentiation) for gradients. Both run the same
//! primitive formulas, so values from [`SdfGraph::eval`](super::SdfGraph::eval) and
//! [`SdfGraph::eval_grad`](super::SdfGraph::eval_grad) are bit-identical.

use std::ops::{Add, Mul, Neg, Sub};

use amg_core::Vec3;

use crate::sdf::MeshSdf;

/// Gradient of a mesh SDF with value `d` at `p`: the unit vector from the closest point,
/// signed; zero beyond the band (the field is constant there). On the surface (the
/// closest point within rounding of `p`, where that direction is noise) it is the normal of
/// the closest face (IMP-04: the mesher reads gradients at surface crossings).
fn mesh_grad(m: &MeshSdf, p: Vec3, d: f64) -> Vec3 {
    if d.is_nan() || d.abs() >= m.band() {
        return Vec3::ZERO;
    }
    match m.spatial().closest_point(p, m.band()) {
        Some(c) => {
            let off = p - c.point;
            if off.length() <= ON_SURFACE * (1.0 + p.abs().max_element()) {
                return m.spatial().mesh().face_normal(c.face);
            }
            let u = off.normalize_or_zero();
            if d < 0.0 { -u } else { u }
        }
        None => Vec3::ZERO,
    }
}

/// Relative distance below which a point counts as on the mesh for [`mesh_grad`].
const ON_SURFACE: f64 = 1e-9;

/// The arithmetic the tape needs.
pub(crate) trait Real:
    Copy + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Neg<Output = Self>
{
    fn c(v: f64) -> Self;
    fn val(self) -> f64;
    fn sqrt(self) -> Self;
    fn abs(self) -> Self;
    fn min(self, o: Self) -> Self;
    fn max(self, o: Self) -> Self;
    /// `self / c` for a constant.
    fn div_c(self, c: f64) -> Self;
    /// Value `v` of an external function of the point `p`, with gradient `g` with respect to
    /// `p` (chain rule through `p`'s derivatives).
    fn ext(v: f64, g: Vec3, p: &[Self; 3]) -> Self;
    /// A mesh SDF at `p`.
    fn mesh(m: &MeshSdf, p: &[Self; 3]) -> Self {
        let v = Vec3::new(p[0].val(), p[1].val(), p[2].val());
        let d = m.signed(v);
        Self::ext(d, mesh_grad(m, v, d), p)
    }

    fn clamp01(self) -> Self {
        self.max(Self::c(0.0)).min(Self::c(1.0))
    }
}

impl Real for f64 {
    #[inline(always)]
    fn c(v: f64) -> Self {
        v
    }
    #[inline(always)]
    fn val(self) -> f64 {
        self
    }
    #[inline(always)]
    fn sqrt(self) -> Self {
        f64::sqrt(self)
    }
    #[inline(always)]
    fn abs(self) -> Self {
        f64::abs(self)
    }
    #[inline(always)]
    fn min(self, o: Self) -> Self {
        f64::min(self, o)
    }
    #[inline(always)]
    fn max(self, o: Self) -> Self {
        f64::max(self, o)
    }
    #[inline(always)]
    fn div_c(self, c: f64) -> Self {
        self / c
    }
    #[inline(always)]
    fn ext(v: f64, _g: Vec3, _p: &[Self; 3]) -> Self {
        v
    }
    fn mesh(m: &MeshSdf, p: &[Self; 3]) -> Self {
        m.signed(Vec3::new(p[0], p[1], p[2]))
    }
}

/// Value plus gradient with respect to the world point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Dual {
    pub v: f64,
    pub g: Vec3,
}

impl Dual {
    pub fn var(v: f64, axis: usize) -> Dual {
        let mut g = Vec3::ZERO;
        g[axis] = 1.0;
        Dual { v, g }
    }
}

impl Add for Dual {
    type Output = Dual;
    #[inline(always)]
    fn add(self, o: Dual) -> Dual {
        Dual {
            v: self.v + o.v,
            g: self.g + o.g,
        }
    }
}

impl Sub for Dual {
    type Output = Dual;
    #[inline(always)]
    fn sub(self, o: Dual) -> Dual {
        Dual {
            v: self.v - o.v,
            g: self.g - o.g,
        }
    }
}

impl Mul for Dual {
    type Output = Dual;
    #[inline(always)]
    fn mul(self, o: Dual) -> Dual {
        Dual {
            v: self.v * o.v,
            g: self.g * o.v + o.g * self.v,
        }
    }
}

impl Neg for Dual {
    type Output = Dual;
    #[inline(always)]
    fn neg(self) -> Dual {
        Dual {
            v: -self.v,
            g: -self.g,
        }
    }
}

impl Real for Dual {
    #[inline(always)]
    fn c(v: f64) -> Self {
        Dual { v, g: Vec3::ZERO }
    }
    #[inline(always)]
    fn val(self) -> f64 {
        self.v
    }
    #[inline(always)]
    fn sqrt(self) -> Self {
        let s = self.v.sqrt();
        // The derivative is unbounded at 0; the SDF formulas only take roots of squared
        // lengths, whose gradient is zero there, so 0 is the right one-sided choice.
        let g = if s > 0.0 {
            self.g / (2.0 * s)
        } else {
            Vec3::ZERO
        };
        Dual { v: s, g }
    }
    #[inline(always)]
    fn abs(self) -> Self {
        if self.v < 0.0 { -self } else { self }
    }
    #[inline(always)]
    fn min(self, o: Self) -> Self {
        // Same selection as f64::min for non-NaN values: ties keep `self`.
        if o.v < self.v || self.v.is_nan() {
            o
        } else {
            self
        }
    }
    #[inline(always)]
    fn max(self, o: Self) -> Self {
        if o.v > self.v || self.v.is_nan() {
            o
        } else {
            self
        }
    }
    #[inline(always)]
    fn div_c(self, c: f64) -> Self {
        Dual {
            v: self.v / c,
            g: self.g / c,
        }
    }
    #[inline(always)]
    fn ext(v: f64, g: Vec3, p: &[Self; 3]) -> Self {
        Dual {
            v,
            g: p[0].g * g.x + p[1].g * g.y + p[2].g * g.z,
        }
    }
}
