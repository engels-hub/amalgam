//! Solves with the shifted matrix `K − σB`: the [`ShiftInvert`] callback and its CMP-03
//! implementations.

use std::borrow::Cow;
use std::fmt;
use std::sync::Arc;

use amg_jobs::JobCtx;

use crate::sparse::{Cholesky, FactorOpts, Inertia, Ldlt, PivotReport, SymCsr, SymbolicFactor};
use crate::{ComputeError, ComputeResult};

/// Solves with `K − σB`. Implemented by S13 (its own constraints and factorisation) or by
/// [`CholeskyShift`] / [`LdltShift`].
pub trait ShiftInvert {
    /// σ.
    fn shift(&self) -> f64;
    /// `rhs ← (K − σB)⁻¹ rhs`.
    ///
    /// # Errors
    /// Implementation-defined (e.g. a failed or cancelled solve).
    fn solve(&mut self, rhs: &mut [f64]) -> ComputeResult<()>;
    /// `nrhs` right-hand sides at once (`rhs` is `n × nrhs`, column-major). The default calls
    /// [`ShiftInvert::solve`] per column; a direct factorisation overrides it with a blocked
    /// solve, which the Lanczos iteration uses for its block steps.
    ///
    /// # Errors
    /// As [`ShiftInvert::solve`].
    fn solve_many(&mut self, rhs: &mut [f64], nrhs: usize) -> ComputeResult<()> {
        if nrhs == 0 {
            return Ok(());
        }
        let n = rhs.len() / nrhs;
        for col in rhs.chunks_mut(n) {
            self.solve(col)?;
        }
        Ok(())
    }
    /// Sturm count (pivot signs) of `K − σB`; `None` when the factorisation cannot report it.
    fn inertia(&self) -> Option<Inertia>;
}

/// `K − σB` on the union pattern of `k` and `b` (borrowed when that is `k` itself and σ = 0).
fn shifted<'a>(k: &'a SymCsr, b: &SymCsr, sigma: f64) -> ComputeResult<Cow<'a, SymCsr>> {
    if sigma == 0.0 && k.same_pattern(b) {
        Ok(Cow::Borrowed(k))
    } else {
        k.add_scaled(-sigma, b).map(Cow::Owned)
    }
}

fn check_dims(k: &SymCsr, b: &SymCsr) -> ComputeResult<()> {
    if k.n() == b.n() {
        Ok(())
    } else {
        Err(ComputeError::Shape(format!(
            "K is {0}×{0} but B is {1}×{1}",
            k.n(),
            b.n()
        )))
    }
}

/// `K − σB = L·Lᵀ` (CMP-03 [`Cholesky`]): the usual vibration shift (σ < 0, or σ below the
/// first eigenvalue) and the σ = 0 buckling shift. Its Sturm count is all positive.
pub struct CholeskyShift {
    sigma: f64,
    chol: Cholesky,
}

impl fmt::Debug for CholeskyShift {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CholeskyShift")
            .field("sigma", &self.sigma)
            .field("chol", &self.chol)
            .finish()
    }
}

impl CholeskyShift {
    /// Analyses and factors `K − σB`.
    ///
    /// # Errors
    /// [`ComputeError::NotPositiveDefinite`] when `K − σB` is not positive definite (σ above
    /// the first eigenvalue, or a singular `K` at σ = 0); [`ComputeError::Shape`];
    /// [`ComputeError::Cancelled`].
    pub fn new(
        k: &SymCsr,
        b: &SymCsr,
        sigma: f64,
        opts: &FactorOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        check_dims(k, b)?;
        let a = shifted(k, b, sigma)?;
        ctx.checkpoint()?;
        let sym = SymbolicFactor::analyze(&a, opts)?;
        Self::factor(&sym, &a, sigma, ctx)
    }

    fn factor(
        sym: &Arc<SymbolicFactor>,
        a: &SymCsr,
        sigma: f64,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        let chol = Cholesky::factor(sym, a, ctx)?;
        Ok(Self { sigma, chol })
    }

    /// The factorisation.
    pub fn cholesky(&self) -> &Cholesky {
        &self.chol
    }

    /// The smallest relative pivot of the factorisation.
    pub fn pivots(&self) -> PivotReport {
        self.chol.pivots()
    }
}

impl ShiftInvert for CholeskyShift {
    fn shift(&self) -> f64 {
        self.sigma
    }

    fn solve(&mut self, rhs: &mut [f64]) -> ComputeResult<()> {
        check_len(rhs.len(), self.chol.symbolic().n(), 1)?;
        self.chol.solve_in_place(rhs);
        Ok(())
    }

    fn solve_many(&mut self, rhs: &mut [f64], nrhs: usize) -> ComputeResult<()> {
        check_len(rhs.len(), self.chol.symbolic().n(), nrhs)?;
        self.chol.solve_many(rhs, nrhs);
        Ok(())
    }

    fn inertia(&self) -> Option<Inertia> {
        Some(Inertia {
            negative: 0,
            zero: 0,
            positive: self.chol.symbolic().n(),
        })
    }
}

/// `K − σB = L·B·Lᵀ` (CMP-03 [`Ldlt`], Bunch–Kaufman): any σ, with a Sturm count. Used for
/// shifts inside the spectrum, buckling shifts σ ≠ 0 and band searches.
pub struct LdltShift {
    sigma: f64,
    ldlt: Ldlt,
}

impl fmt::Debug for LdltShift {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LdltShift")
            .field("sigma", &self.sigma)
            .field("ldlt", &self.ldlt)
            .finish()
    }
}

impl LdltShift {
    /// Analyses and factors `K − σB`.
    ///
    /// # Errors
    /// [`ComputeError::Singular`] when σ is (numerically exactly) an eigenvalue, so a pivot is
    /// zero (its `row` is not known and reported as 0); [`ComputeError::Shape`];
    /// [`ComputeError::Cancelled`].
    pub fn new(
        k: &SymCsr,
        b: &SymCsr,
        sigma: f64,
        opts: &FactorOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        check_dims(k, b)?;
        let a = shifted(k, b, sigma)?;
        ctx.checkpoint()?;
        let sym = SymbolicFactor::analyze(&a, opts)?;
        Self::factor(&sym, &a, sigma, ctx)
    }

    fn factor(
        sym: &Arc<SymbolicFactor>,
        a: &SymCsr,
        sigma: f64,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        let ldlt = Ldlt::factor(sym, a, ctx)?;
        if ldlt.inertia().zero > 0 {
            return Err(ComputeError::Singular { row: 0 });
        }
        Ok(Self { sigma, ldlt })
    }

    /// The factorisation.
    pub fn ldlt(&self) -> &Ldlt {
        &self.ldlt
    }
}

impl ShiftInvert for LdltShift {
    fn shift(&self) -> f64 {
        self.sigma
    }

    fn solve(&mut self, rhs: &mut [f64]) -> ComputeResult<()> {
        check_len(rhs.len(), self.ldlt.symbolic().n(), 1)?;
        self.ldlt.solve_in_place(rhs);
        Ok(())
    }

    fn solve_many(&mut self, rhs: &mut [f64], nrhs: usize) -> ComputeResult<()> {
        check_len(rhs.len(), self.ldlt.symbolic().n(), nrhs)?;
        self.ldlt.solve_many(rhs, nrhs);
        Ok(())
    }

    fn inertia(&self) -> Option<Inertia> {
        Some(self.ldlt.inertia())
    }
}

fn check_len(len: usize, n: usize, nrhs: usize) -> ComputeResult<()> {
    if len == n * nrhs {
        Ok(())
    } else {
        Err(ComputeError::Shape(format!(
            "right-hand side has {len} entries, expected {n} × {nrhs}"
        )))
    }
}

/// Factors `K − σB` for many σ on one symbolic analysis of the union pattern (band searches
/// re-shift several times). Build the `reshift` callback of [`super::lanczos`] with
/// [`ShiftFactory::reshift`].
pub struct ShiftFactory<'a> {
    k: &'a SymCsr,
    b: &'a SymCsr,
    sym: Arc<SymbolicFactor>,
}

impl fmt::Debug for ShiftFactory<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ShiftFactory")
            .field("n", &self.k.n())
            .field("sym", &self.sym)
            .finish()
    }
}

impl<'a> ShiftFactory<'a> {
    /// Analyses the union pattern of `k` and `b` once.
    ///
    /// # Errors
    /// [`ComputeError::Shape`]; analysis errors of [`SymbolicFactor::analyze`].
    pub fn new(k: &'a SymCsr, b: &'a SymCsr, opts: &FactorOpts) -> ComputeResult<Self> {
        check_dims(k, b)?;
        // `add_scaled` keeps the union pattern for any α, so one analysis serves every σ.
        let union = k.add_scaled(1.0, b)?;
        let sym = SymbolicFactor::analyze(&union, opts)?;
        Ok(Self { k, b, sym })
    }

    /// The shared analysis.
    pub fn symbolic(&self) -> &Arc<SymbolicFactor> {
        &self.sym
    }

    /// [`CholeskyShift`] at σ (no re-analysis).
    ///
    /// # Errors
    /// As [`CholeskyShift::new`].
    pub fn cholesky(&self, sigma: f64, ctx: &JobCtx) -> ComputeResult<CholeskyShift> {
        let a = self.k.add_scaled(-sigma, self.b)?;
        CholeskyShift::factor(&self.sym, &a, sigma, ctx)
    }

    /// [`LdltShift`] at σ (no re-analysis).
    ///
    /// # Errors
    /// As [`LdltShift::new`].
    pub fn ldlt(&self, sigma: f64, ctx: &JobCtx) -> ComputeResult<LdltShift> {
        let a = self.k.add_scaled(-sigma, self.b)?;
        LdltShift::factor(&self.sym, &a, sigma, ctx)
    }

    /// The `reshift` callback of [`super::lanczos`]: an [`LdltShift`] at each requested σ.
    pub fn reshift(
        &self,
        ctx: &JobCtx,
    ) -> impl FnMut(f64) -> ComputeResult<Box<dyn ShiftInvert>> + '_ {
        let ctx = ctx.clone();
        move |sigma| Ok(Box::new(self.ldlt(sigma, &ctx)?) as Box<dyn ShiftInvert>)
    }
}
