//! Quadric error function of a patch (Lindstrom / Garland–Heckbert), solved with a
//! truncated eigen-decomposition and biased to the mass point (design note §6).

use amg_core::{Point3, Vec3};

/// Singular values below this fraction of the largest one are dropped (Lindstrom's 0.1).
const TRUNCATION: f64 = 0.1;

/// Minimiser of `Σ (nᵢ · (x − pᵢ))²` nearest to the mass point of the `pᵢ` (the
/// pseudo-inverse with small singular values dropped), and the mass point. Normals must be
/// unit length (or zero, which drops the plane).
pub(crate) fn solve(points: &[Point3], normals: &[Vec3]) -> (Point3, Point3) {
    let inv = 1.0 / points.len().max(1) as f64;
    let mass = points.iter().fold(Vec3::ZERO, |a, &p| a + p) * inv;
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    for (&p, &n) in points.iter().zip(normals) {
        let n = n.to_array();
        let d = Vec3::from_array(n).dot(p - mass);
        for i in 0..3 {
            for j in 0..3 {
                ata[i][j] += n[i] * n[j];
            }
            atb[i] += n[i] * d;
        }
    }
    let (vals, vecs) = eigen_sym(ata);
    let lmax = vals.iter().copied().fold(0.0f64, f64::max);
    if !(lmax.is_finite() && lmax > 0.0) {
        return (mass, mass);
    }
    let cut = TRUNCATION * TRUNCATION * lmax;
    let mut x = Vec3::ZERO;
    for k in 0..3 {
        if vals[k] > cut {
            let v = Vec3::from_array(vecs[k]);
            let c = v.dot(Vec3::from_array(atb)) / vals[k];
            x += v * c;
        }
    }
    let p = mass + x;
    if p.is_finite() {
        (p, mass)
    } else {
        (mass, mass)
    }
}

/// Eigenvalues and unit eigenvectors of a symmetric 3×3 matrix (cyclic Jacobi; fixed sweep
/// order, so the result is deterministic).
fn eigen_sym(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..16 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        let diag = a[0][0] * a[0][0] + a[1][1] * a[1][1] + a[2][2] * a[2][2];
        if off <= 1e-30 * diag || off == 0.0 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            // A ← Jᵀ A J for the rotation in the (p, q) plane.
            for row in &mut a {
                let (akp, akq) = (row[p], row[q]);
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            let (rp, rq) = (a[p], a[q]);
            a[p] = std::array::from_fn(|k| c * rp[k] - s * rq[k]);
            a[q] = std::array::from_fn(|k| s * rp[k] + c * rq[k]);
            for row in &mut v {
                let (vp, vq) = (row[p], row[q]);
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let vals = [a[0][0], a[1][1], a[2][2]];
    // Column k of `v` is the eigenvector of `vals[k]`.
    let vecs: [[f64; 3]; 3] = std::array::from_fn(|k| [v[0][k], v[1][k], v[2][k]]);
    (vals, vecs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_planes_give_their_corner() {
        let pts = [
            Point3::new(1.0, 0.3, 0.2),
            Point3::new(0.1, 2.0, 0.7),
            Point3::new(0.4, 0.9, -1.5),
        ];
        let ns = [Vec3::X, Vec3::Y, Vec3::Z];
        let (p, _) = solve(&pts, &ns);
        assert!((p - Point3::new(1.0, 2.0, -1.5)).length() < 1e-12, "{p}");
    }

    #[test]
    fn two_planes_give_the_edge_point_nearest_the_mass_point() {
        let pts = [Point3::new(1.0, 0.0, 0.3), Point3::new(0.0, 2.0, 0.9)];
        let ns = [Vec3::X, Vec3::Y];
        let (p, m) = solve(&pts, &ns);
        assert!((p - Point3::new(1.0, 2.0, m.z)).length() < 1e-12, "{p}");
    }

    #[test]
    fn nearly_parallel_planes_stay_at_the_mass_point_along_the_flat_direction() {
        let n2 = Vec3::new(0.0, 0.001, 1.0).normalize();
        let pts = [Point3::new(0.0, 0.0, 1.0), Point3::new(1.0, 1.0, 1.0)];
        let (p, m) = solve(&pts, &[Vec3::Z, n2]);
        // The tiny second singular value is truncated: no jump along y.
        assert!((p.y - m.y).abs() < 1e-6, "{p} vs {m}");
        assert!((p.z - 1.0).abs() < 1e-3);
    }

    #[test]
    fn rotated_matrix_eigen() {
        let (vals, vecs) = eigen_sym([[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 5.0]]);
        let mut s = vals;
        s.sort_by(f64::total_cmp);
        assert!((s[0] - 1.0).abs() < 1e-12 && (s[1] - 3.0).abs() < 1e-12);
        for v in vecs {
            assert!((Vec3::from_array(v).length() - 1.0).abs() < 1e-12);
        }
    }
}
