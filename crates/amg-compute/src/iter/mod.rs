//! Operators for the iterative and eigen solvers (S15 Interfaces, `amg_compute::iter`).
//!
//! CMP-04 adds only the CPU [`LinearOperator`] the eigen solver needs; CMP-08 adds the
//! preconditioner traits, the GPU operators and the PCG drivers here.

use crate::sparse::SymCsr;

/// A symmetric CPU operator in f64 (`y = A·x`).
pub trait LinearOperator: Send + Sync {
    /// Rows (= columns).
    fn dim(&self) -> usize;
    /// `y = A·x`; `y` is overwritten. Both slices have [`LinearOperator::dim`] entries.
    fn apply(&self, x: &[f64], y: &mut [f64]);
}

impl LinearOperator for SymCsr {
    fn dim(&self) -> usize {
        self.n()
    }

    fn apply(&self, x: &[f64], y: &mut [f64]) {
        self.spmv(x, y);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sparse::TripletBuilder;

    #[test]
    fn symcsr_is_an_operator() {
        let mut t = TripletBuilder::new(2);
        t.push(0, 0, 2.0);
        t.push(0, 1, 1.0);
        t.push(1, 1, 3.0);
        let a = t.build().unwrap();
        let op: &dyn LinearOperator = &a;
        let mut y = [0.0; 2];
        op.apply(&[1.0, 1.0], &mut y);
        assert_eq!(op.dim(), 2);
        assert_eq!(y.map(f64::to_bits), [3.0f64, 4.0].map(f64::to_bits));
    }
}
