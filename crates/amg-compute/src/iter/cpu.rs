//! CPU preconditioners and the f64 CPU backend of the PCG loop.

use amg_jobs::JobCtx;
use rayon::prelude::*;

use super::backend::{Coef, PcgState, ScalarState, Step, V, VectorBackend, slot};
use super::{CpuPreconditioner, LinearOperator};
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// Entries per rayon task of the vector kernels. Dots sum fixed chunks in order, so results
/// are bit-identical for any thread count.
const CHUNK: usize = 4096;

/// `a·b`, deterministic for any thread count.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    debug_assert_eq!(a.len(), b.len());
    let partials: Vec<f64> = a
        .par_chunks(CHUNK)
        .zip(b.par_chunks(CHUNK))
        .map(|(x, y)| x.iter().zip(y).map(|(p, q)| p * q).sum::<f64>())
        .collect();
    partials.iter().sum()
}

/// `M = I`.
#[derive(Clone, Copy, Debug, Default)]
pub struct IdentityPreconditioner;

impl CpuPreconditioner for IdentityPreconditioner {
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        z.copy_from_slice(r);
    }
}

/// Jacobi: `z = D⁻¹ r`; rows with a zero diagonal pass through as 0.
#[derive(Clone, Debug)]
pub struct CpuJacobi {
    inv: Vec<f64>,
}

impl CpuJacobi {
    /// From the diagonal of `a`.
    pub fn new(a: &SymCsr) -> Self {
        Self::from_diagonal(&a.diagonal())
    }

    /// From a diagonal.
    pub fn from_diagonal(diag: &[f64]) -> Self {
        CpuJacobi {
            inv: diag
                .iter()
                .map(|&d| if d != 0.0 { 1.0 / d } else { 0.0 })
                .collect(),
        }
    }
}

impl CpuPreconditioner for CpuJacobi {
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        z.par_iter_mut()
            .zip(r.par_iter())
            .zip(self.inv.par_iter())
            .for_each(|((z, r), d)| *z = r * d);
    }
}

/// Inverse of a 3×3 block (row-major), or `None` when it is numerically singular.
pub(crate) fn invert3(m: &[f64; 9]) -> Option<[f64; 9]> {
    let c = [
        m[4] * m[8] - m[5] * m[7],
        m[5] * m[6] - m[3] * m[8],
        m[3] * m[7] - m[4] * m[6],
    ];
    let det = m[0] * c[0] + m[1] * c[1] + m[2] * c[2];
    let scale = m.iter().fold(0.0f64, |a, v| a.max(v.abs()));
    if det.is_nan() || det.abs() <= 1e-12 * scale * scale * scale {
        return None;
    }
    let inv_det = 1.0 / det;
    Some([
        c[0] * inv_det,
        (m[2] * m[7] - m[1] * m[8]) * inv_det,
        (m[1] * m[5] - m[2] * m[4]) * inv_det,
        c[1] * inv_det,
        (m[0] * m[8] - m[2] * m[6]) * inv_det,
        (m[2] * m[3] - m[0] * m[5]) * inv_det,
        c[2] * inv_det,
        (m[1] * m[6] - m[0] * m[7]) * inv_det,
        (m[0] * m[4] - m[1] * m[3]) * inv_det,
    ])
}

/// The inverse of a block, or of its diagonal (zero for a zero diagonal entry) when the block
/// is singular. The GPU kernel `block_invert` does the same in `real`.
pub(crate) fn invert3_or_diagonal(m: &[f64; 9]) -> [f64; 9] {
    invert3(m).unwrap_or_else(|| {
        let mut out = [0.0; 9];
        for c in 0..3 {
            let d = m[4 * c];
            out[4 * c] = if d != 0.0 { 1.0 / d } else { 0.0 };
        }
        out
    })
}

/// Block Jacobi on the 3×3 diagonal blocks of the nodes (rows `3p..3p + 3`).
#[derive(Clone, Debug)]
pub struct CpuBlockJacobi3 {
    inv: Vec<[f64; 9]>,
}

impl CpuBlockJacobi3 {
    /// From the node blocks of `a`.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] when `a.n()` is not a multiple of 3.
    pub fn new(a: &SymCsr) -> ComputeResult<Self> {
        if !a.n().is_multiple_of(3) {
            return Err(ComputeError::Shape(format!(
                "block Jacobi needs 3 DOFs per node; the matrix has {} rows",
                a.n()
            )));
        }
        let inv = (0..a.n() / 3)
            .into_par_iter()
            .map(|p| {
                let mut m = [0.0; 9];
                for r in 0..3 {
                    for c in 0..3 {
                        m[3 * r + c] = a.get(3 * p + r, 3 * p + c);
                    }
                }
                invert3_or_diagonal(&m)
            })
            .collect();
        Ok(CpuBlockJacobi3 { inv })
    }
}

impl CpuPreconditioner for CpuBlockJacobi3 {
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        z.par_chunks_mut(3)
            .zip(r.par_chunks(3))
            .zip(self.inv.par_iter())
            .for_each(|((z, r), m)| {
                for c in 0..3 {
                    z[c] = m[3 * c] * r[0] + m[3 * c + 1] * r[1] + m[3 * c + 2] * r[2];
                }
            });
    }
}

/// The f64 CPU backend: vectors on the host, the scalar state applied immediately.
pub(crate) struct CpuBackend<'a> {
    pub a: &'a dyn LinearOperator,
    pub m: &'a dyn CpuPreconditioner,
    /// `X, B, R, Z, P, Q` in the order of [`V`].
    pub v: [Vec<f64>; 6],
    pub state: ScalarState,
}

impl<'a> CpuBackend<'a> {
    pub(crate) fn new(
        a: &'a dyn LinearOperator,
        m: &'a dyn CpuPreconditioner,
        b: &[f64],
        x: &[f64],
        rel_tol: f64,
    ) -> Self {
        let n = b.len();
        CpuBackend {
            a,
            m,
            v: [
                x.to_vec(),
                b.to_vec(),
                vec![0.0; n],
                vec![0.0; n],
                vec![0.0; n],
                vec![0.0; n],
            ],
            state: ScalarState::new(rel_tol),
        }
    }

    /// `(&v[src], &mut v[dst])` for two different vectors.
    fn pair(&mut self, src: V, dst: V) -> (&[f64], &mut [f64]) {
        let (s, d) = (src as usize, dst as usize);
        assert_ne!(s, d, "a CPU vector operation reads and writes one vector");
        if s < d {
            let (lo, hi) = self.v.split_at_mut(d);
            (&lo[s], &mut hi[0])
        } else {
            let (lo, hi) = self.v.split_at_mut(s);
            (&hi[0], &mut lo[d])
        }
    }

    fn coef(&self, c: Coef) -> f64 {
        match c {
            Coef::Alpha => self.state.scal[slot::ALPHA],
            Coef::NegAlpha => -self.state.scal[slot::ALPHA],
            Coef::Beta => self.state.scal[slot::BETA],
        }
    }
}

impl VectorBackend for CpuBackend<'_> {
    type Pending = PcgState;
    const LAG: usize = 0;
    const CHECK_EACH: bool = true;

    fn apply_op(&mut self, x: V, y: V) -> ComputeResult<()> {
        let a = self.a;
        let (x, y) = self.pair(x, y);
        a.apply(x, y);
        Ok(())
    }

    fn apply_precond(&mut self, r: V, z: V) -> ComputeResult<()> {
        let m = self.m;
        let (r, z) = self.pair(r, z);
        m.apply(r, z);
        Ok(())
    }

    fn copy(&mut self, src: V, dst: V) -> ComputeResult<()> {
        let (s, d) = self.pair(src, dst);
        d.copy_from_slice(s);
        Ok(())
    }

    fn sub(&mut self, a: V, b: V, out: V) -> ComputeResult<()> {
        assert!(a != out && b != out, "sub writes one of its inputs");
        let mut o = std::mem::take(&mut self.v[out as usize]);
        o.par_iter_mut()
            .zip(self.v[a as usize].par_iter())
            .zip(self.v[b as usize].par_iter())
            .for_each(|((o, a), b)| *o = a - b);
        self.v[out as usize] = o;
        Ok(())
    }

    fn axpy(&mut self, c: Coef, x: V, y: V) -> ComputeResult<()> {
        let c = self.coef(c);
        let (x, y) = self.pair(x, y);
        y.par_iter_mut()
            .zip(x.par_iter())
            .for_each(|(y, x)| *y += c * x);
        Ok(())
    }

    fn xpby(&mut self, x: V, c: Coef, y: V) -> ComputeResult<()> {
        let c = self.coef(c);
        let (x, y) = self.pair(x, y);
        y.par_iter_mut()
            .zip(x.par_iter())
            .for_each(|(y, x)| *y = x + c * *y);
        Ok(())
    }

    fn dots(&mut self, step: Step, pairs: &[(V, V)]) -> ComputeResult<()> {
        let mut d = [0.0; 3];
        for (out, &(a, b)) in d.iter_mut().zip(pairs) {
            *out = dot(&self.v[a as usize], &self.v[b as usize]);
        }
        self.state.step(step, d);
        Ok(())
    }

    fn request(&mut self) -> ComputeResult<PcgState> {
        Ok(self.state.state())
    }

    fn wait(&mut self, pending: PcgState, _ctx: &JobCtx) -> ComputeResult<PcgState> {
        Ok(pending)
    }

    fn history(&mut self, k: u32, _ctx: &JobCtx) -> ComputeResult<Vec<f64>> {
        Ok(self.state.hist[..=k as usize].to_vec())
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact values")]
mod tests {
    use super::*;

    #[test]
    fn invert3_inverts_and_falls_back_on_singular_blocks() {
        let m = [4.0, 1.0, 0.5, 1.0, 3.0, 0.2, 0.5, 0.2, 2.0];
        let inv = invert3(&m).unwrap();
        for r in 0..3 {
            for c in 0..3 {
                let v: f64 = (0..3).map(|k| m[3 * r + k] * inv[3 * k + c]).sum();
                let want = if r == c { 1.0 } else { 0.0 };
                assert!((v - want).abs() < 1e-14, "({r}, {c}): {v}");
            }
        }
        let singular = [1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 0.0, 0.0, 0.0];
        assert!(invert3(&singular).is_none());
        assert_eq!(
            invert3_or_diagonal(&singular),
            [1.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0]
        );
    }

    #[test]
    fn dot_is_thread_count_independent() {
        let a: Vec<f64> = (0..100_003).map(|i| (i as f64 * 0.37).sin()).collect();
        let b: Vec<f64> = (0..100_003).map(|i| (i as f64 * 0.11).cos()).collect();
        let one = rayon::ThreadPoolBuilder::new()
            .num_threads(1)
            .build()
            .unwrap()
            .install(|| dot(&a, &b));
        let many = rayon::ThreadPoolBuilder::new()
            .num_threads(7)
            .build()
            .unwrap()
            .install(|| dot(&a, &b));
        assert_eq!(one.to_bits(), many.to_bits());
    }
}
