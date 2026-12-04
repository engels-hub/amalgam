//! Voxel boundary conditions (note §5.4): per-node constraint projectors and load cases.
//!
//! GEN-14 adds the types the voxel solver consumes ([`NodeConstraint`], [`VoxelCase`]); GEN-15
//! adds `voxel_case`, which maps an S13 load case onto the grid.
//!
//! A node's constraints define its *constrained subspace* `C` (a set of directions whose
//! displacement is zero); the solver works on the free subspace through the projector
//! `P = I − C`. Several constraints on one node combine to the span of their constrained
//! directions.

#![allow(
    clippy::needless_range_loop,
    reason = "3×3 matrix kernels read clearer with indices"
)]

use amg_core::{Point3, Vec3};

use crate::TopoptError;
use crate::grid::GridFrame;

/// Per-node linear constraint, applied as a projector onto the free subspace.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum NodeConstraint {
    /// Zero displacement along the world axes in `axes` (`amg_fem::model::Axes` bits: 1 = x,
    /// 2 = y, 4 = z).
    Fixed {
        /// Bit mask of the fixed world axes.
        axes: u8,
    },
    /// Remove the component along `n` (frictionless, symmetry). `n` need not be unit length.
    Normal {
        /// The constrained direction.
        n: Vec3,
    },
    /// Keep only the component along `t` (pin with radial and tangential fixed). `t` need not
    /// be unit length.
    Line {
        /// The free direction.
        t: Vec3,
    },
}

impl NodeConstraint {
    /// `C = I − P`: the projector onto the constrained directions, row-major 3×3.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for a zero or non-finite direction, or `axes` bits above 7.
    pub fn constrained(&self) -> Result<[f64; 9], TopoptError> {
        let unit = |v: Vec3, what: &str| {
            let len = v.length();
            if !len.is_finite() || len <= 0.0 {
                return Err(TopoptError::Invalid(format!(
                    "{what} direction {v:?} of a node constraint is not a direction"
                )));
            }
            Ok([v.x / len, v.y / len, v.z / len])
        };
        let outer = |u: [f64; 3]| {
            let mut m = [0.0; 9];
            for r in 0..3 {
                for c in 0..3 {
                    m[3 * r + c] = u[r] * u[c];
                }
            }
            m
        };
        match *self {
            NodeConstraint::Fixed { axes } => {
                if axes > 7 {
                    return Err(TopoptError::Invalid(format!(
                        "fixed-axes mask {axes:#b} has bits other than x, y, z"
                    )));
                }
                let mut m = [0.0; 9];
                for a in 0..3 {
                    if axes & (1 << a) != 0 {
                        m[4 * a] = 1.0;
                    }
                }
                Ok(m)
            }
            NodeConstraint::Normal { n } => Ok(outer(unit(n, "normal")?)),
            NodeConstraint::Line { t } => {
                let tt = outer(unit(t, "line")?);
                let mut m = [0.0; 9];
                for (i, v) in m.iter_mut().enumerate() {
                    *v = if i % 4 == 0 { 1.0 } else { 0.0 } - tt[i];
                }
                Ok(m)
            }
        }
    }
}

/// One load case on the voxel grid.
#[derive(Clone, Debug, Default)]
pub struct VoxelCase {
    /// Case name (diagnostics).
    pub name: String,
    /// Constraints by grid node index ([`GridFrame::node_index`]); several on one node combine.
    pub constraints: Vec<(u32, NodeConstraint)>,
    /// Nodal forces, N, by grid node index; several on one node add up.
    pub loads: Vec<(u32, [f64; 3])>,
    /// Gravity, mm/s²: a design-dependent body load `ρ x̄_e V_e g` per element, an eighth to
    /// each of its nodes (N with ρ in t/mm³).
    pub gravity: Option<Vec3>,
    /// Compliance weight (1.0).
    pub weight: f64,
}

impl VoxelCase {
    /// Resultant force of the nodal loads and its moment about the world origin (gravity not
    /// included: it depends on the densities). Nodes outside the frame are skipped.
    pub fn resultant(&self, frame: &GridFrame) -> (Vec3, Vec3) {
        let mut force = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        let count = frame.node_count();
        for &(n, f) in &self.loads {
            if n as usize >= count {
                continue;
            }
            let p: Point3 = frame.node_position(frame.node_ijk(n as usize));
            let f = Vec3::new(f[0], f[1], f[2]);
            force += f;
            moment += Vec3::new(p.x, p.y, p.z).cross(f);
        }
        (force, moment)
    }
}

/// Rank threshold of a combined constrained subspace (eigenvalues of `Σ Cₖ` above it count).
const RANK_TOL: f64 = 1e-9;

/// The free-subspace projector `P` (row-major 3×3) of a node whose constrained subspaces are
/// `cs`: `P = I − Σ v vᵀ` over the eigenvectors `v` of `Σ Cₖ` with a non-zero eigenvalue
/// (the span of every constrained direction). Exact (0/1 entries) for axis-aligned inputs.
pub(crate) fn node_projector<'a>(cs: impl IntoIterator<Item = &'a [f64; 9]>) -> [f64; 9] {
    let mut m = [0.0; 9];
    for c in cs {
        for (a, b) in m.iter_mut().zip(c) {
            *a += b;
        }
    }
    let (vals, vecs) = sym3_eigen(m);
    let mut p = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for k in 0..3 {
        if vals[k] > RANK_TOL {
            let v = [vecs[0][k], vecs[1][k], vecs[2][k]];
            for r in 0..3 {
                for c in 0..3 {
                    p[3 * r + c] -= v[r] * v[c];
                }
            }
        }
    }
    // Clean round-off so axis-aligned projectors stay exact.
    for v in &mut p {
        if v.abs() < 1e-15 {
            *v = 0.0;
        }
    }
    p
}

/// Eigenvalues and eigenvectors (columns of the returned matrix, `vecs[row][k]`) of a
/// symmetric 3×3 matrix by cyclic Jacobi rotations; exact for a diagonal input.
pub(crate) fn sym3_eigen(m: [f64; 9]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]];
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        let scale = a[0][0].abs() + a[1][1].abs() + a[2][2].abs();
        if off <= 1e-300 || off <= 1e-17 * scale {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in &mut a {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
            for k in 0..3 {
                let (x, y) = (a[p][k], a[q][k]);
                a[p][k] = c * x - s * y;
                a[q][k] = s * x + c * y;
            }
            for row in &mut v {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact projectors")]
mod tests {
    use super::*;

    fn apply(p: &[f64; 9], x: [f64; 3]) -> [f64; 3] {
        [0, 1, 2].map(|r| p[3 * r] * x[0] + p[3 * r + 1] * x[1] + p[3 * r + 2] * x[2])
    }

    #[test]
    fn axis_projectors_are_exact_masks() {
        let fx = NodeConstraint::Fixed { axes: 0b101 }.constrained().unwrap();
        let ny = NodeConstraint::Normal { n: Vec3::Y * 3.0 }
            .constrained()
            .unwrap();
        let p = node_projector([&fx]);
        assert_eq!(p, [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
        let p = node_projector([&fx, &ny]);
        assert_eq!(p, [0.0; 9]);
        let lz = NodeConstraint::Line { t: Vec3::Z }.constrained().unwrap();
        assert_eq!(
            node_projector([&lz]),
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(
            node_projector([]),
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        );
    }

    #[test]
    fn oblique_projectors_are_symmetric_idempotent_and_span_the_union() {
        let n = Vec3::new(1.0, 2.0, -0.5);
        let t = Vec3::new(0.3, -1.0, 2.0);
        let cn = NodeConstraint::Normal { n }.constrained().unwrap();
        let ct = NodeConstraint::Line { t }.constrained().unwrap();
        for (cs, rank) in [(vec![&cn], 2usize), (vec![&ct], 1), (vec![&cn, &cn], 2)] {
            let p = node_projector(cs);
            let trace = p[0] + p[4] + p[8];
            assert!((trace - rank as f64).abs() < 1e-12, "{trace} vs {rank}");
            for r in 0..3 {
                for c in 0..3 {
                    assert!((p[3 * r + c] - p[3 * c + r]).abs() < 1e-14);
                    let pp: f64 = (0..3).map(|k| p[3 * r + k] * p[3 * k + c]).sum();
                    assert!((pp - p[3 * r + c]).abs() < 1e-12);
                }
            }
        }
        // Normal: n is removed, a perpendicular vector kept.
        let p = node_projector([&cn]);
        assert!(apply(&p, [n.x, n.y, n.z]).iter().all(|v| v.abs() < 1e-12));
        let perp = n.cross(Vec3::X);
        let kept = apply(&p, [perp.x, perp.y, perp.z]);
        assert!(
            (kept[0] - perp.x).abs() + (kept[1] - perp.y).abs() + (kept[2] - perp.z).abs() < 1e-12
        );
        // Line: only t is kept; Line + Normal(t) leaves nothing.
        let p = node_projector([&ct]);
        let kept = apply(&p, [t.x, t.y, t.z]);
        assert!((kept[0] - t.x).abs() + (kept[1] - t.y).abs() + (kept[2] - t.z).abs() < 1e-12);
        let ctn = NodeConstraint::Normal { n: t }.constrained().unwrap();
        assert!(node_projector([&ct, &ctn]).iter().all(|v| v.abs() < 1e-12));
    }

    #[test]
    fn bad_directions_are_invalid() {
        for c in [
            NodeConstraint::Normal { n: Vec3::ZERO },
            NodeConstraint::Line {
                t: Vec3::new(f64::NAN, 0.0, 1.0),
            },
            NodeConstraint::Fixed { axes: 8 },
        ] {
            assert!(
                matches!(c.constrained(), Err(TopoptError::Invalid(_))),
                "{c:?}"
            );
        }
    }

    #[test]
    fn resultant_sums_forces_and_moments() {
        let frame = GridFrame {
            origin: Point3::new(1.0, 0.0, 0.0),
            h: [1.0; 3],
            dims: [2, 2, 2],
        };
        let case = VoxelCase {
            loads: vec![
                (frame.node_index([2, 0, 0]) as u32, [0.0, 0.0, -1.0]),
                (frame.node_index([2, 0, 0]) as u32, [0.0, 0.0, -1.0]),
                (999, [1.0, 0.0, 0.0]),
            ],
            ..VoxelCase::default()
        };
        let (f, m) = case.resultant(&frame);
        assert_eq!(f, Vec3::new(0.0, 0.0, -2.0));
        // r = (3, 0, 0), f = (0, 0, −2): r × f = (0, 6, 0).
        assert_eq!(m, Vec3::new(0.0, 6.0, 0.0));
    }
}
