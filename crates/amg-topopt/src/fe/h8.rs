//! The trilinear 8-node hexahedron on an axis-aligned box (note §5.1).
//!
//! Node order (000, 100, 110, 010, 001, 101, 111, 011) in (x, y, z) offsets from the element's
//! lowest corner; DOF `3a + c` is component `c` of node `a`. Strains and stresses in Voigt
//! order `(xx, yy, zz, xy, yz, zx)` with engineering shear strains.

#![allow(
    clippy::needless_range_loop,
    reason = "small dense matrix kernels read clearer with indices"
)]

/// Offsets of the eight element nodes.
pub(crate) const NODE_OFFSETS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [1, 1, 1],
    [0, 1, 1],
];

/// Local node index of offset `(ox, oy, oz)` at `ox + 2·oy + 4·oz`.
pub(crate) const LOCAL_OF_OFFSET: [usize; 8] = [0, 1, 3, 2, 4, 5, 7, 6];

/// Isotropic elasticity matrix (Voigt, engineering shear) for modulus `e`.
pub(crate) fn elasticity(e: f64, nu: f64) -> [[f64; 6]; 6] {
    let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let (d11, d12, g) = (c * (1.0 - nu), c * nu, e / (2.0 * (1.0 + nu)));
    [
        [d11, d12, d12, 0.0, 0.0, 0.0],
        [d12, d11, d12, 0.0, 0.0, 0.0],
        [d12, d12, d11, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g],
    ]
}

/// Strain–displacement matrix of the box `h` at reference point `(ξ, η, ζ) ∈ [−1, 1]³`.
pub(crate) fn strain_displacement(h: [f64; 3], xi: [f64; 3]) -> [[f64; 24]; 6] {
    let mut b = [[0.0; 24]; 6];
    for (a, off) in NODE_OFFSETS.iter().enumerate() {
        let s = off.map(|o| if o == 0 { -1.0 } else { 1.0 });
        let f = [0, 1, 2].map(|k| 1.0 + s[k] * xi[k]);
        // dN/dx_k = (s_k/8)·Π_{m≠k} f_m · 2/h_k.
        let d = [
            s[0] * f[1] * f[2] / (4.0 * h[0]),
            s[1] * f[0] * f[2] / (4.0 * h[1]),
            s[2] * f[0] * f[1] / (4.0 * h[2]),
        ];
        let col = 3 * a;
        b[0][col] = d[0];
        b[1][col + 1] = d[1];
        b[2][col + 2] = d[2];
        b[3][col] = d[1];
        b[3][col + 1] = d[0];
        b[4][col + 1] = d[2];
        b[4][col + 2] = d[1];
        b[5][col] = d[2];
        b[5][col + 2] = d[0];
    }
    b
}

/// 24×24 stiffness of a unit-modulus `hx × hy × hz` H8 element with Poisson ratio `nu`, by
/// 2×2×2 Gauss integration (exact on a box), node order (000, 100, 110, 010, 001, 101, 111,
/// 011). Exactly symmetric. Meaningless for a non-positive size or `nu ∉ (−1, ½)`; callers
/// validate ([`VoxelMaterial::validate`](super::VoxelMaterial::validate)).
pub fn h8_stiffness(h: [f64; 3], nu: f64) -> [[f64; 24]; 24] {
    h8_stiffness_gauss(h, nu, 2)
}

/// [`h8_stiffness`] with an `n`-point Gauss rule per axis (`n` = 1, 2 or 3).
pub(crate) fn h8_stiffness_gauss(h: [f64; 3], nu: f64, n: usize) -> [[f64; 24]; 24] {
    let rule: &[(f64, f64)] = match n {
        1 => &[(0.0, 2.0)],
        2 => &[
            (-0.577_350_269_189_625_8, 1.0),
            (0.577_350_269_189_625_8, 1.0),
        ],
        _ => &[
            (-0.774_596_669_241_483_4, 5.0 / 9.0),
            (0.0, 8.0 / 9.0),
            (0.774_596_669_241_483_4, 5.0 / 9.0),
        ],
    };
    let d = elasticity(1.0, nu);
    let det_j = h[0] * h[1] * h[2] / 8.0;
    let mut k = [[0.0; 24]; 24];
    for &(z, wz) in rule {
        for &(y, wy) in rule {
            for &(x, wx) in rule {
                let b = strain_displacement(h, [x, y, z]);
                let w = wx * wy * wz * det_j;
                let mut db = [[0.0; 24]; 6];
                for r in 0..6 {
                    for c in 0..24 {
                        db[r][c] = (0..6).map(|m| d[r][m] * b[m][c]).sum();
                    }
                }
                for i in 0..24 {
                    for j in i..24 {
                        let v: f64 = (0..6).map(|m| b[m][i] * db[m][j]).sum();
                        k[i][j] += w * v;
                    }
                }
            }
        }
    }
    for i in 0..24 {
        for j in 0..i {
            k[i][j] = k[j][i];
        }
    }
    k
}

/// Von Mises equivalent stress of a Voigt stress vector.
pub(crate) fn von_mises(s: &[f64; 6]) -> f64 {
    let (a, b, c) = (s[0] - s[1], s[1] - s[2], s[2] - s[0]);
    (0.5 * (a * a + b * b + c * c) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_offsets_round_trip() {
        for (a, o) in NODE_OFFSETS.iter().enumerate() {
            assert_eq!(LOCAL_OF_OFFSET[o[0] + 2 * o[1] + 4 * o[2]], a);
        }
    }

    #[test]
    fn rigid_motions_have_zero_strain() {
        let h = [1.0, 2.0, 0.5];
        let b = strain_displacement(h, [0.3, -0.7, 0.1]);
        // Rotation about z: u = (−y, x, 0).
        let mut u = [0.0; 24];
        for (a, o) in NODE_OFFSETS.iter().enumerate() {
            let p = [0, 1, 2].map(|k| o[k] as f64 * h[k]);
            u[3 * a] = -p[1];
            u[3 * a + 1] = p[0];
        }
        for row in &b {
            let e: f64 = row.iter().zip(&u).map(|(p, q)| p * q).sum();
            assert!(e.abs() < 1e-14, "{e}");
        }
    }

    /// Eigenvalues of a symmetric matrix by cyclic Jacobi rotations (test reference).
    fn jacobi_eigenvalues<const N: usize>(m: &[[f64; N]; N]) -> Vec<f64> {
        let mut a = *m;
        for _ in 0..100 {
            let off: f64 = (0..N)
                .flat_map(|i| (0..N).filter(move |&j| j != i).map(move |j| (i, j)))
                .map(|(i, j)| a[i][j] * a[i][j])
                .sum();
            if off < 1e-30 {
                break;
            }
            for p in 0..N {
                for q in p + 1..N {
                    if a[p][q].abs() < 1e-300 {
                        continue;
                    }
                    let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                    let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                    let t = if theta == 0.0 { 1.0 } else { t };
                    let c = 1.0 / (t * t + 1.0).sqrt();
                    let s = t * c;
                    for row in a.iter_mut() {
                        let (x, y) = (row[p], row[q]);
                        row[p] = c * x - s * y;
                        row[q] = s * x + c * y;
                    }
                    for k in 0..N {
                        let (x, y) = (a[p][k], a[q][k]);
                        a[p][k] = c * x - s * y;
                        a[q][k] = s * x + c * y;
                    }
                }
            }
        }
        let mut ev: Vec<f64> = (0..N).map(|i| a[i][i]).collect();
        ev.sort_by(f64::total_cmp);
        ev
    }

    /// GEN-14 Done-when 1: `Ke` is symmetric, PSD with exactly 6 zero eigenvalues (relative
    /// 1e-10) and equals a 3×3×3-Gauss integration within 1e-12, for cubes and boxes.
    #[test]
    fn done_when_1_ke_symmetric_psd_six_rigid_modes_and_gauss_exact() {
        let cases = [
            ([1.0, 1.0, 1.0], 0.3),
            ([1.0, 2.0, 0.5], 0.3),
            ([0.3, 1.0, 4.2], 0.45),
            ([2.5, 2.5, 2.5 * 55f64.to_radians().tan()], 0.0),
            ([0.01, 0.02, 0.015], -0.2),
        ];
        for (h, nu) in cases {
            let k = h8_stiffness(h, nu);
            let k3 = h8_stiffness_gauss(h, nu, 3);
            let scale = (0..24).map(|i| k[i][i]).fold(0.0f64, f64::max);
            let mut max_gauss = 0.0f64;
            for i in 0..24 {
                for j in 0..24 {
                    assert_eq!(k[i][j].to_bits(), k[j][i].to_bits(), "symmetry ({i}, {j})");
                    max_gauss = max_gauss.max((k[i][j] - k3[i][j]).abs());
                }
            }
            assert!(
                max_gauss <= 1e-12 * scale,
                "{h:?}: 2- vs 3-point Gauss differ by {max_gauss:e} (scale {scale:e})"
            );
            let ev = jacobi_eigenvalues(&k);
            let top = ev[23];
            let zero = ev.iter().filter(|v| v.abs() <= 1e-10 * top).count();
            assert_eq!(zero, 6, "{h:?}, ν {nu}: eigenvalues {ev:?}");
            assert!(
                ev[0] >= -1e-10 * top,
                "{h:?}: negative eigenvalue {}",
                ev[0]
            );
            assert!(
                ev[6] > 1e-6 * top,
                "{h:?}: 7th eigenvalue {} too small",
                ev[6]
            );
            // Rows sum to zero (translations), and Ke scales linearly with a uniform size.
            for row in &k {
                for c in 0..3 {
                    let s: f64 = (0..8).map(|a| row[3 * a + c]).sum();
                    assert!(s.abs() <= 1e-12 * scale, "row sum {s}");
                }
            }
            let k2 = h8_stiffness(h.map(|v| 2.0 * v), nu);
            assert!((k2[5][5] - 2.0 * k[5][5]).abs() <= 1e-12 * scale);
        }
        // One-point Gauss is rank deficient (hourglass modes): it must differ.
        let k1 = h8_stiffness_gauss([1.0; 3], 0.3, 1);
        let ev = jacobi_eigenvalues(&k1);
        assert!(ev.iter().filter(|v| v.abs() <= 1e-10 * ev[23]).count() > 6);
    }

    #[test]
    fn von_mises_of_uniaxial_and_shear() {
        assert!((von_mises(&[3.0, 0.0, 0.0, 0.0, 0.0, 0.0]) - 3.0).abs() < 1e-15);
        assert!((von_mises(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0]) - 3f64.sqrt()).abs() < 1e-15);
        assert!(von_mises(&[2.0, 2.0, 2.0, 0.0, 0.0, 0.0]).abs() < 1e-15);
    }
}
