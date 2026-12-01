//! Small dense linear algebra for the joint solver (row-major, no dependency). Systems are
//! per connected component of the joint graph (note §6.2), so they stay small.

/// Cholesky factor `L` (lower, row-major) of a symmetric positive definite `n × n` matrix.
#[derive(Clone, Debug)]
pub(crate) struct Chol {
    l: Vec<f64>,
    n: usize,
}

impl Chol {
    /// Factors `a` (only the lower triangle is read). `None` if a pivot is not positive.
    pub fn new(mut a: Vec<f64>, n: usize) -> Option<Chol> {
        for j in 0..n {
            let mut s = a[j * n + j];
            for k in 0..j {
                s -= a[j * n + k] * a[j * n + k];
            }
            if s.is_nan() || s <= 0.0 {
                return None;
            }
            let d = s.sqrt();
            a[j * n + j] = d;
            for i in j + 1..n {
                let mut s = a[i * n + j];
                for k in 0..j {
                    s -= a[i * n + k] * a[j * n + k];
                }
                a[i * n + j] = s / d;
            }
        }
        Some(Chol { l: a, n })
    }

    /// Solves `L Lᵀ x = b` in place.
    pub fn solve(&self, b: &mut [f64]) {
        let (l, n) = (&self.l, self.n);
        for i in 0..n {
            let mut s = b[i];
            for k in 0..i {
                s -= l[i * n + k] * b[k];
            }
            b[i] = s / l[i * n + i];
        }
        for i in (0..n).rev() {
            let mut s = b[i];
            for k in i + 1..n {
                s -= l[k * n + i] * b[k];
            }
            b[i] = s / l[i * n + i];
        }
    }
}

/// `J Jᵀ + λ I` of the row-major `m × n` matrix `j`.
pub(crate) fn gram(j: &[f64], m: usize, n: usize, lambda: f64) -> Vec<f64> {
    let mut g = vec![0.0; m * m];
    for r in 0..m {
        let a = &j[r * n..(r + 1) * n];
        for c in 0..=r {
            let b = &j[c * n..(c + 1) * n];
            let s: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
            g[r * m + c] = s;
            g[c * m + r] = s;
        }
        g[r * m + r] += lambda;
    }
    g
}

/// `Jᵀ y`.
pub(crate) fn jt_mul(j: &[f64], m: usize, n: usize, y: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; n];
    for r in 0..m {
        let yr = y[r];
        for (o, v) in out.iter_mut().zip(&j[r * n..(r + 1) * n]) {
            *o += v * yr;
        }
    }
    out
}

/// `J v`.
pub(crate) fn j_mul(j: &[f64], m: usize, n: usize, v: &[f64]) -> Vec<f64> {
    (0..m)
        .map(|r| {
            j[r * n..(r + 1) * n]
                .iter()
                .zip(v)
                .map(|(a, b)| a * b)
                .sum()
        })
        .collect()
}

/// Largest diagonal entry of `J Jᵀ` (≥ 1e-300), the damping reference.
pub(crate) fn max_row_norm2(j: &[f64], m: usize, n: usize) -> f64 {
    (0..m)
        .map(|r| j[r * n..(r + 1) * n].iter().map(|v| v * v).sum::<f64>())
        .fold(1e-300, f64::max)
}

/// The damped minimum-norm step `Δ = Jᵀ (J Jᵀ + λI)⁻¹ r` (solves `J Δ ≈ r` with the
/// smallest `Δ`). `None` if the factorisation fails.
pub(crate) fn min_norm(j: &[f64], m: usize, n: usize, r: &[f64], lambda: f64) -> Option<Vec<f64>> {
    if m == 0 {
        return Some(vec![0.0; n]);
    }
    let chol = Chol::new(gram(j, m, n, lambda), m)?;
    let mut y = r.to_vec();
    chol.solve(&mut y);
    Some(jt_mul(j, m, n, &y))
}

/// Number of rows of the row-major `m × n` matrix `j` that are linearly independent of the
/// rows before them, per row (1 or 0), by modified Gram–Schmidt with the relative tolerance
/// `1e-9 · max(m, n)` of `numeric_rank`.
pub(crate) fn incremental_rank(j: &[f64], m: usize, n: usize) -> Vec<bool> {
    let scale = (0..m * n).map(|i| j[i].abs()).fold(0.0, f64::max);
    #[allow(clippy::cast_precision_loss, reason = "small sizes")]
    let tau = 1e-9 * m.max(n) as f64 * scale;
    let mut basis: Vec<Vec<f64>> = Vec::new();
    let mut out = Vec::with_capacity(m);
    for r in 0..m {
        let mut v = j[r * n..(r + 1) * n].to_vec();
        for b in &basis {
            let p: f64 = v.iter().zip(b).map(|(x, y)| x * y).sum();
            for (x, y) in v.iter_mut().zip(b) {
                *x -= p * y;
            }
        }
        let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if norm > tau && scale > 0.0 {
            for x in &mut v {
                *x /= norm;
            }
            basis.push(v);
            out.push(true);
        } else {
            out.push(false);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn min_norm_solves_underdetermined_systems_with_the_smallest_step() {
        // x + y = 2 → (1, 1).
        let d = min_norm(&[1.0, 1.0], 1, 2, &[2.0], 1e-14).unwrap();
        assert!((d[0] - 1.0).abs() < 1e-12 && (d[1] - 1.0).abs() < 1e-12);
        // Redundant consistent rows.
        let j = [1.0, 0.0, 2.0, 0.0];
        let d = min_norm(&j, 2, 2, &[1.0, 2.0], 1e-14).unwrap();
        assert!((d[0] - 1.0).abs() < 1e-9 && d[1].abs() < 1e-12);
        assert_eq!(incremental_rank(&j, 2, 2), vec![true, false]);
    }
}
