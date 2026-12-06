//! Triply periodic minimal surfaces (design note §7.1).
//!
//! With `u = k ⊙ p` (`k = 2π / cell` per axis) in the lattice frame, each kind has a level-set
//! function `f(u)` whose zero set is the surface. The base estimate is the first-order distance
//! `d̃ = f / max(|∇ₚ f|, k_min · g_floor)`, clamped to `±G / k_min` with `G =` [`CLAMP`]:
//! within the clamp it is the distance to the surface to first order (exact on the surface's
//! tangent plane), and the floor keeps it finite at the critical points of `f`.
//!
//! Near the surface the gyroid, Schwarz P and diamond use a better estimate, the distance to
//! the foot of a few Newton steps (see [`value`]); walls then measure within a few percent of
//! the target where the first-order value made them 8–16 % thin.
//!
//! The Lipschitz bounds ([`TpmsKind::lipschitz`], cubic cells) were measured on 3 M random
//! point pairs (steps 1e-3 cell) plus a local refinement around the worst pair, and are
//! stored with a ~15 % margin: gyroid 2.37, Schwarz P 2.12, diamond 2.64 (Newton foot);
//! Neovius 9.07 and Lidinoid 15.9 first order (a 256³ grid had found only 6.87 and 11.0).
//! Anisotropic cells measured at most 1.24 × `(k_max / k_min)²`.
//! `tests/lattice.rs` re-checks them (`tpms_lipschitz_bounds_hold`).

use super::TpmsKind;

/// Clamp of the normalised value, in radians of `u` (≈ 0.24 cell): `|d̃| ≤ G / k_min`.
pub(crate) const CLAMP: f64 = 1.5;

impl TpmsKind {
    /// All kinds, in code order.
    pub const ALL: [TpmsKind; 5] = [
        TpmsKind::Gyroid,
        TpmsKind::SchwarzP,
        TpmsKind::Diamond,
        TpmsKind::Neovius,
        TpmsKind::Lidinoid,
    ];

    pub(crate) fn code(self) -> u8 {
        match self {
            TpmsKind::Gyroid => 0,
            TpmsKind::SchwarzP => 1,
            TpmsKind::Diamond => 2,
            TpmsKind::Neovius => 3,
            TpmsKind::Lidinoid => 4,
        }
    }

    pub(crate) fn from_code(c: u8) -> Option<TpmsKind> {
        TpmsKind::ALL.get(usize::from(c)).copied()
    }

    /// Gradient floor `g_floor` (in `u` units): 0.9 × the smallest `|∇f|` on the surface
    /// (gyroid and diamond √2, Schwarz P and Neovius 1, Lidinoid 0.489).
    pub(crate) fn gradient_floor(self) -> f64 {
        match self {
            TpmsKind::Gyroid | TpmsKind::Diamond => 1.27,
            TpmsKind::SchwarzP => 0.9,
            TpmsKind::Neovius => 0.89,
            TpmsKind::Lidinoid => 0.41,
        }
    }

    /// Lipschitz bound of the distance estimate for a cubic cell (measured × ~1.15, see the
    /// module docs). Anisotropic cells multiply it by `(k_max / k_min)²`.
    pub fn lipschitz(self) -> f64 {
        match self {
            TpmsKind::Gyroid => 2.75,
            TpmsKind::SchwarzP => 2.45,
            TpmsKind::Diamond => 3.05,
            TpmsKind::Neovius => 10.5,
            TpmsKind::Lidinoid => 18.5,
        }
    }

    /// True when the near-surface Newton foot distance is used (gyroid, Schwarz P, diamond).
    /// Neovius and Lidinoid have critical points close to the surface where the Newton foot
    /// jumps between sheets (measured slopes above 100), so they stay first order.
    pub(crate) fn newton(self) -> bool {
        matches!(
            self,
            TpmsKind::Gyroid | TpmsKind::SchwarzP | TpmsKind::Diamond
        )
    }
}

/// `f(u)` and `∇ᵤf` of kind `code`.
#[inline]
pub(crate) fn f_grad(code: u8, u: [f64; 3]) -> (f64, [f64; 3]) {
    let (sx, cx) = u[0].sin_cos();
    let (sy, cy) = u[1].sin_cos();
    let (sz, cz) = u[2].sin_cos();
    match code {
        0 => (
            sx * cy + sy * cz + sz * cx,
            [cx * cy - sz * sx, cy * cz - sx * sy, cz * cx - sy * sz],
        ),
        1 => (cx + cy + cz, [-sx, -sy, -sz]),
        2 => (
            sx * sy * sz + sx * cy * cz + cx * sy * cz + cx * cy * sz,
            [
                cx * sy * sz + cx * cy * cz - sx * sy * cz - sx * cy * sz,
                sx * cy * sz - sx * sy * cz + cx * cy * cz - cx * sy * sz,
                sx * sy * cz - sx * cy * sz - cx * sy * sz + cx * cy * cz,
            ],
        ),
        3 => (
            3.0 * (cx + cy + cz) + 4.0 * cx * cy * cz,
            [
                -3.0 * sx - 4.0 * sx * cy * cz,
                -3.0 * sy - 4.0 * cx * sy * cz,
                -3.0 * sz - 4.0 * cx * cy * sz,
            ],
        ),
        _ => {
            let (s2x, c2x) = (2.0 * sx * cx, cx * cx - sx * sx);
            let (s2y, c2y) = (2.0 * sy * cy, cy * cy - sy * sy);
            let (s2z, c2z) = (2.0 * sz * cz, cz * cz - sz * sz);
            let f = 0.5 * (s2x * cy * sz + s2y * cz * sx + s2z * cx * sy)
                - 0.5 * (c2x * c2y + c2y * c2z + c2z * c2x)
                + 0.15;
            let gx =
                0.5 * (2.0 * c2x * cy * sz + s2y * cz * cx - s2z * sx * sy) + s2x * (c2y + c2z);
            let gy =
                0.5 * (-s2x * sy * sz + 2.0 * c2y * cz * sx + s2z * cx * cy) + s2y * (c2x + c2z);
            let gz =
                0.5 * (s2x * cy * cz - s2y * sz * sx + 2.0 * c2z * cx * sy) + s2z * (c2y + c2x);
            (f, [gx, gy, gz])
        }
    }
}

/// Number of tape parameters of a TPMS op.
pub(crate) const PARAMS: usize = 9;

/// Newton steps of the near-surface distance.
const NEWTON: usize = 4;

/// Near-surface band, in radians of `u` (divided by `k_max`): the Newton foot distance is used
/// up to [`NEAR`], blended into the first-order value up to [`FAR`].
const NEAR: f64 = 0.5;
/// See [`NEAR`].
const FAR: f64 = 0.8;

/// Tape parameters of a TPMS op:
/// `[code, kx, ky, kz, floor, clamp, lipschitz, near, far]`.
pub(crate) fn params(kind: TpmsKind, cell: [f64; 3]) -> [f64; PARAMS] {
    let tau = std::f64::consts::TAU;
    let k = cell.map(|a| tau / a);
    let kmin = k[0].min(k[1]).min(k[2]);
    let kmax = k[0].max(k[1]).max(k[2]);
    let aniso = kmax / kmin;
    [
        f64::from(kind.code()),
        k[0],
        k[1],
        k[2],
        kmin * kind.gradient_floor(),
        CLAMP / kmin,
        kind.lipschitz() * aniso * aniso,
        if kind.newton() { NEAR / kmax } else { 0.0 },
        if kind.newton() { FAR / kmax } else { 0.0 },
    ]
}

/// `f` and `∇ₚf` (world units) at a lattice-frame point.
#[inline]
fn f_grad_p(k: &[f64], p: [f64; 3]) -> (f64, [f64; 3]) {
    let (f, g) = f_grad(k[0] as u8, [p[0] * k[1], p[1] * k[2], p[2] * k[3]]);
    (f, [g[0] * k[1], g[1] * k[2], g[2] * k[3]])
}

/// The distance estimate `d̃` (mm) at a lattice-frame point; `k` = [`params`].
///
/// - First order: `d₁ = f / max(|∇ₚf|, floor)`.
/// - Near the surface (`|d₁| < far`): the distance to the foot of [`NEWTON`] damped Newton
///   steps `q ← q − f ∇f / max(|∇f|², floor²)`, signed like `f`. On TPMS walls this is
///   within ~2 % of the true distance where `d₁` is 10–16 % off (gyroid, diamond at 0.5 rad).
///   Between `near` and `far` the two are blended with a smoothstep, so the value is
///   continuous.
/// - Clamped to `±clamp`.
#[inline]
pub(crate) fn value(k: &[f64], p: [f64; 3]) -> f64 {
    foot_value(|q| f_grad_p(k, q), p, k[4], k[7], k[8], k[5])
}

/// The Newton band `(near, far)` of a kind, in radians of `u` (divide by `k_max`); zero for
/// the first-order kinds.
pub(crate) fn near_far(kind: TpmsKind) -> (f64, f64) {
    if kind.newton() {
        (NEAR, FAR)
    } else {
        (0.0, 0.0)
    }
}

/// The distance estimate of [`value`] for any `f` and world gradient (`eval(q) = (f, ∇ₚf)`;
/// IMP-09 evaluates it through a conformal map): first order, the Newton foot distance within
/// `far`, blended between `near` and `far`, clamped to `±clamp`.
#[inline]
pub(crate) fn foot_value(
    eval: impl Fn([f64; 3]) -> (f64, [f64; 3]),
    p: [f64; 3],
    floor: f64,
    near: f64,
    far: f64,
    clamp: f64,
) -> f64 {
    let (f, g) = eval(p);
    let n = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
    let d1 = f / n.max(floor);
    if d1.is_nan() {
        return d1;
    }
    let a1 = d1.abs();
    let d = if a1 >= far {
        d1
    } else {
        let mut q = p;
        let (mut fq, mut gq) = (f, g);
        for i in 0..NEWTON {
            let n2 = (gq[0] * gq[0] + gq[1] * gq[1] + gq[2] * gq[2]).max(floor * floor);
            // At most `far` per step (no jumps to another sheet).
            let s = (fq / n2).clamp(-far / n2.sqrt(), far / n2.sqrt());
            for j in 0..3 {
                q[j] -= s * gq[j];
            }
            if i + 1 < NEWTON {
                (fq, gq) = eval(q);
            }
        }
        let dist = ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
        let d3 = if f < 0.0 { -dist } else { dist };
        if a1 <= near {
            d3
        } else {
            let u = (a1 - near) / (far - near);
            d3 + (d1 - d3) * (u * u * (3.0 - 2.0 * u))
        }
    };
    d.clamp(-clamp, clamp)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The analytic gradients match central differences for every kind.
    #[test]
    fn gradients_match_central_differences() {
        let mut worst = 0.0f64;
        for kind in TpmsKind::ALL {
            for i in 0..2000u32 {
                let t = f64::from(i);
                let u = [
                    (t * 0.7311).sin() * 7.0,
                    (t * 1.913).cos() * 7.0,
                    (t * 0.377).sin() * 7.0 + 1.0,
                ];
                let (_, g) = f_grad(kind.code(), u);
                let h = 1e-6;
                for j in 0..3 {
                    let (mut a, mut b) = (u, u);
                    a[j] += h;
                    b[j] -= h;
                    let fd = (f_grad(kind.code(), a).0 - f_grad(kind.code(), b).0) / (2.0 * h);
                    worst = worst.max((fd - g[j]).abs());
                }
            }
        }
        assert!(worst < 1e-7, "gradient error {worst}");
    }

    #[test]
    fn codes_round_trip() {
        for k in TpmsKind::ALL {
            assert_eq!(TpmsKind::from_code(k.code()), Some(k));
        }
        assert_eq!(TpmsKind::from_code(5), None);
    }
}
