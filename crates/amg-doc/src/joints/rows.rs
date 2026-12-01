//! Residual rows of joints, joint values and motion links with analytic Jacobians (S06 note
//! §5.2, §6.1), as [`amg_sketch::solve::Residual`] blocks over pose increments.
//!
//! **Unknowns.** Every block reads the poses of up to four *slots* (rigid clusters, note
//! §6.2). Each slot contributes six parameters `ξ = (δ, ω)`: the pose moves as
//! `P(ξ) = T(c + δ) · Exp(ω) · T(−c) · P`, a rotation by `exp([ω]×)` about the slot's current
//! centre `c` followed by the translation `δ` (left increments in the context's space). The
//! solver evaluates at `ξ = 0` and folds the step into the poses after every iteration
//! (retraction). The Jacobians are exact for any `ξ` (the SO(3) left Jacobian is applied), so
//! they can be checked against finite differences away from 0.
//!
//! **Frames** are the joint frames already turned so the motion axis is z (`A·Q`, `B·Q`) and
//! expressed in the context component's space.
//!
//! **Units.** Rows are mm; angular rows and angle values are multiplied by the length scale `L`.

use amg_core::{Mat3, Transform, Vec3};
use amg_sketch::ParamId;
use amg_sketch::solve::Residual;

use super::{JointKind, ValueSel};

/// One side of a joint: which local slot moves it (`None`: fixed) and its frame at `ξ = 0`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Side {
    /// Index into the block's slot list, `None` for a fixed frame.
    pub slot: Option<usize>,
    /// The turned frame in the context's space at `ξ = 0`.
    pub frame: Transform,
}

/// A side after the increments: frame axes, origin, rotation centre and the SO(3) left
/// Jacobian of its slot's `ω`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub o: Vec3,
    /// Rotation centre after the increment (`c + δ`).
    pub c: Vec3,
    /// `J_l(ω)` (identity at ω = 0 and for fixed sides).
    pub jl: Mat3,
}

/// Gradient of a scalar with respect to one side's `δ` and (small left) rotation.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Grad {
    pub d: Vec3,
    pub w: Vec3,
}

impl std::ops::Mul<f64> for Grad {
    type Output = Grad;
    fn mul(self, k: f64) -> Grad {
        Grad {
            d: self.d * k,
            w: self.w * k,
        }
    }
}

impl std::ops::Add for Grad {
    type Output = Grad;
    fn add(self, o: Grad) -> Grad {
        Grad {
            d: self.d + o.d,
            w: self.w + o.w,
        }
    }
}

/// `[v]×`.
fn skew(v: Vec3) -> Mat3 {
    Mat3::from_cols(
        Vec3::new(0.0, v.z, -v.y),
        Vec3::new(-v.z, 0.0, v.x),
        Vec3::new(v.y, -v.x, 0.0),
    )
}

/// `exp([ω]×)`.
pub(crate) fn rot(w: Vec3) -> Mat3 {
    let t = w.length();
    if t < 1e-300 {
        return Mat3::IDENTITY;
    }
    Mat3::from_axis_angle(w / t, t)
}

/// SO(3) left Jacobian `J_l(ω) = I + (1−cos θ)/θ² [ω]× + (θ−sin θ)/θ³ [ω]×²`.
fn left_jacobian(w: Vec3) -> Mat3 {
    let t2 = w.length_squared();
    let k = skew(w);
    let (a, b) = if t2 < 1e-12 {
        // Series: (1−cos θ)/θ² ≈ 1/2 − θ²/24, (θ−sin θ)/θ³ ≈ 1/6 − θ²/120.
        (0.5 - t2 / 24.0, 1.0 / 6.0 - t2 / 120.0)
    } else {
        let t = t2.sqrt();
        ((1.0 - t.cos()) / t2, (t - t.sin()) / (t2 * t))
    };
    Mat3::IDENTITY + k * a + k * k * b
}

/// The pose increment of one slot applied to `p` (centre `c`).
pub(crate) fn apply_increment(p: &Transform, c: Vec3, d: Vec3, w: Vec3) -> Transform {
    let r = rot(w);
    Transform {
        matrix3: r * p.matrix3,
        translation: r * (p.translation - c) + c + d,
    }
}

/// Moves `side` by its slot's increments in `x` (`params[6k..6k+6]` for slot `k`).
pub(crate) fn moved(side: &Side, centres: &[Vec3], params: &[ParamId], x: &[f64]) -> Moved {
    let f = &side.frame;
    match side.slot {
        None => Moved {
            x: f.matrix3.x_axis,
            y: f.matrix3.y_axis,
            z: f.matrix3.z_axis,
            o: f.translation,
            c: Vec3::ZERO,
            jl: Mat3::IDENTITY,
        },
        Some(k) => {
            let v = |i: usize| x[params[6 * k + i].index()];
            let d = Vec3::new(v(0), v(1), v(2));
            let w = Vec3::new(v(3), v(4), v(5));
            let c = centres[k];
            let r = rot(w);
            Moved {
                x: r * f.matrix3.x_axis,
                y: r * f.matrix3.y_axis,
                z: r * f.matrix3.z_axis,
                o: r * (f.translation - c) + c + d,
                c: c + d,
                jl: left_jacobian(w),
            }
        }
    }
}

// ---- scalar building blocks (value + gradients for sides a and b) --------------------------

/// `e·(o_b − o_a)` for a constant direction `e`.
fn coord(e: Vec3, a: &Moved, b: &Moved) -> (f64, Grad, Grad) {
    let ra = a.o - a.c;
    let rb = b.o - b.c;
    (
        e.dot(b.o - a.o),
        Grad {
            d: -e,
            w: e.cross(ra),
        },
        Grad {
            d: e,
            w: rb.cross(e),
        },
    )
}

/// `u·(o_b − o_a)` for a direction `u` attached to side a.
fn along(u: Vec3, a: &Moved, b: &Moved) -> (f64, Grad, Grad) {
    let d = b.o - a.o;
    let rb = b.o - b.c;
    (
        u.dot(d),
        Grad {
            d: -u,
            w: u.cross(b.o - a.c),
        },
        Grad {
            d: u,
            w: rb.cross(u),
        },
    )
}

/// `u·v` for `u` attached to side a and `v` to side b.
fn dot(u: Vec3, v: Vec3) -> (f64, Grad, Grad) {
    (
        u.dot(v),
        Grad {
            d: Vec3::ZERO,
            w: u.cross(v),
        },
        Grad {
            d: Vec3::ZERO,
            w: v.cross(u),
        },
    )
}

/// `atan2(s, c)` of two scalars with gradients.
fn atan2g(s: (f64, Grad, Grad), c: (f64, Grad, Grad)) -> (f64, Grad, Grad) {
    let n = s.0 * s.0 + c.0 * c.0;
    let (ks, kc) = if n > 0.0 {
        (c.0 / n, -s.0 / n)
    } else {
        (0.0, 0.0)
    };
    (s.0.atan2(c.0), s.1 * ks + c.1 * kc, s.2 * ks + c.2 * kc)
}

/// The slide direction of a joint (in the turned frame's axes) attached to side a.
fn slide_vec(a: &Moved, local: Vec3) -> Vec3 {
    a.x * local.x + a.y * local.y + a.z * local.z
}

/// Rows of `kind` (note §5.2): pushes `(value, grad a, grad b)` per row.
pub(crate) fn joint_rows(
    kind: JointKind,
    slide_local: Vec3,
    a: &Moved,
    b: &Moved,
    l: f64,
    out: &mut Vec<(f64, Grad, Grad)>,
) {
    let scale = |(v, ga, gb): (f64, Grad, Grad)| (v * l, ga * l, gb * l);
    let coincident = |out: &mut Vec<_>| {
        for e in [Vec3::X, Vec3::Y, Vec3::Z] {
            out.push(coord(e, a, b));
        }
    };
    let z_par = |out: &mut Vec<_>| {
        out.push(scale(dot(a.z, b.x)));
        out.push(scale(dot(a.z, b.y)));
    };
    match kind {
        JointKind::Rigid => {
            coincident(out);
            z_par(out);
            out.push(scale(dot(a.x, b.y)));
        }
        JointKind::Revolute => {
            coincident(out);
            z_par(out);
        }
        JointKind::Slider => {
            out.push(along(a.x, a, b));
            out.push(along(a.y, a, b));
            z_par(out);
            out.push(scale(dot(a.x, b.y)));
        }
        JointKind::Cylindrical => {
            out.push(along(a.x, a, b));
            out.push(along(a.y, a, b));
            z_par(out);
        }
        JointKind::PinSlot => {
            let s = slide_vec(a, slide_local);
            out.push(along(a.z, a, b));
            out.push(along(a.z.cross(s), a, b));
            z_par(out);
        }
        JointKind::Planar => {
            out.push(along(a.z, a, b));
            z_par(out);
        }
        JointKind::Ball => coincident(out),
    }
}

/// One raw joint value (angles in (−π, π], not unwrapped) with gradients, in the units of
/// note §5.2 (rad, mm).
pub(crate) fn joint_value(
    sel: ValueSel,
    slide_local: Vec3,
    a: &Moved,
    b: &Moved,
) -> (f64, Grad, Grad) {
    match sel {
        ValueSel::Rotation | ValueSel::Yaw => atan2g(dot(a.y, b.x), dot(a.x, b.x)),
        ValueSel::Slide => along(slide_vec(a, slide_local), a, b),
        ValueSel::SlideX => along(a.x, a, b),
        ValueSel::SlideY => along(a.y, a, b),
        ValueSel::Roll => atan2g(dot(a.z, b.y), dot(a.z, b.z)),
        ValueSel::Pitch => {
            // atan2(−r20, hypot(r00, r10)).
            let r00 = dot(a.x, b.x);
            let r10 = dot(a.y, b.x);
            let r20 = dot(a.z, b.x);
            let h = r00.0.hypot(r10.0);
            let (k0, k1) = if h > 0.0 {
                (r00.0 / h, r10.0 / h)
            } else {
                (0.0, 0.0)
            };
            let hg = (h, r00.1 * k0 + r10.1 * k1, r00.2 * k0 + r10.2 * k1);
            atan2g((-r20.0, r20.1 * -1.0, r20.2 * -1.0), hg)
        }
    }
}

/// `v` moved by whole turns to the value nearest `reference`.
pub(crate) fn unwrap_near(v: f64, reference: f64) -> f64 {
    let turns = ((reference - v) / std::f64::consts::TAU).round();
    v + turns * std::f64::consts::TAU
}

// ---- residual blocks ------------------------------------------------------------------------

/// What one block computes.
#[derive(Clone, Debug)]
pub(crate) enum Rows {
    /// The note §5.2 rows of a joint between sides 0 (A) and 1 (B).
    Joint { kind: JointKind, slide: Vec3 },
    /// `value(sel) − target` of the joint between sides 0 and 1 (limit bound, drive). Angles
    /// are unwrapped near `target` and scaled by `L`.
    Value {
        sel: ValueSel,
        slide: Vec3,
        target: f64,
    },
    /// Motion link `v_b − k·v_a − c` between the joint on sides 0, 1 (value `a`) and the one
    /// on sides 2, 3 (value `b`). Angles are unwrapped near the references; the row is scaled
    /// by `L` when `v_b` is an angle.
    Link {
        a: (ValueSel, Vec3, f64),
        b: (ValueSel, Vec3, f64),
        k: f64,
        c: f64,
    },
}

/// A residual block over up to four sides and the slots they move.
#[derive(Clone, Debug)]
pub(crate) struct Block {
    pub rows: Rows,
    pub sides: Vec<Side>,
    /// Six parameters per local slot.
    pub params: Vec<ParamId>,
    /// Rotation centre of each local slot at ξ = 0.
    pub centres: Vec<Vec3>,
    /// Length scale.
    pub l: f64,
}

impl Block {
    /// Number of rows.
    pub fn len(&self) -> usize {
        match &self.rows {
            Rows::Joint { kind, .. } => 6 - kind.dof() as usize,
            Rows::Value { .. } | Rows::Link { .. } => 1,
        }
    }

    fn moved_sides(&self, x: &[f64]) -> Vec<Moved> {
        self.sides
            .iter()
            .map(|s| moved(s, &self.centres, &self.params, x))
            .collect()
    }

    /// Rows with gradients per side.
    fn compute(&self, x: &[f64]) -> (Vec<Moved>, Vec<Vec<(f64, Grad)>>) {
        let m = self.moved_sides(x);
        let mut out = Vec::new();
        let l = self.l;
        let value = |sel: ValueSel, slide: Vec3, a: &Moved, b: &Moved, reference: f64| {
            let (v, ga, gb) = joint_value(sel, slide, a, b);
            if sel.is_angle() {
                (unwrap_near(v, reference), ga, gb)
            } else {
                (v, ga, gb)
            }
        };
        let rows: Vec<Vec<(f64, Grad)>> = match &self.rows {
            Rows::Joint { kind, slide } => {
                joint_rows(*kind, *slide, &m[0], &m[1], l, &mut out);
                out.into_iter()
                    .map(|(v, ga, gb)| vec![(v, ga), (0.0, gb)])
                    .collect()
            }
            Rows::Value { sel, slide, target } => {
                let (v, ga, gb) = value(*sel, *slide, &m[0], &m[1], *target);
                let k = if sel.is_angle() { l } else { 1.0 };
                vec![vec![((v - target) * k, ga * k), (0.0, gb * k)]]
            }
            Rows::Link { a, b, k, c } => {
                let (va, gaa, gab) = value(a.0, a.1, &m[0], &m[1], a.2);
                let (vb, gba, gbb) = value(b.0, b.1, &m[2], &m[3], b.2);
                let s = if b.0.is_angle() { l } else { 1.0 };
                vec![vec![
                    ((vb - k * va - c) * s, gaa * (-k * s)),
                    (0.0, gab * (-k * s)),
                    (0.0, gba * s),
                    (0.0, gbb * s),
                ]]
            }
        };
        (m, rows)
    }
}

impl Residual for Block {
    fn rows(&self) -> usize {
        self.len()
    }

    fn params(&self) -> &[ParamId] {
        &self.params
    }

    fn eval(&self, x: &[f64], out: &mut [f64]) {
        let (_, rows) = self.compute(x);
        for (o, r) in out.iter_mut().zip(rows) {
            *o = r[0].0;
        }
    }

    fn jacobian(&self, x: &[f64], out: &mut [f64]) {
        let (m, rows) = self.compute(x);
        let n = self.params.len();
        out[..rows.len() * n].fill(0.0);
        for (i, r) in rows.iter().enumerate() {
            for (si, (side, (_, g))) in self.sides.iter().zip(r).enumerate() {
                let Some(k) = side.slot else { continue };
                let gw = m[si].jl.transpose() * g.w;
                let row = &mut out[i * n + 6 * k..i * n + 6 * k + 6];
                for (dst, v) in row.iter_mut().zip([g.d.x, g.d.y, g.d.z, gw.x, gw.y, gw.z]) {
                    *dst += v;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn left_jacobian_matches_finite_differences() {
        let w = Vec3::new(0.3, -0.7, 1.1);
        let v = Vec3::new(1.0, 2.0, -0.5);
        let jl = left_jacobian(w);
        for i in 0..3 {
            let mut e = Vec3::ZERO;
            e[i] = 1e-6;
            let fd = (rot(w + e) * v - rot(w - e) * v) / 2e-6;
            let an = (jl * e / 1e-6).cross(rot(w) * v);
            assert!((fd - an).length() < 1e-8, "{fd} {an}");
        }
        assert!((left_jacobian(Vec3::ZERO) - Mat3::IDENTITY).abs_diff_eq(Mat3::ZERO, 1e-15));
    }
}
