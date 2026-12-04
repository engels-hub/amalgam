//! GPU preconditioners: Jacobi, 3×3 block Jacobi and Chebyshev–Jacobi.

use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

use super::{BindCache, GpuOperator, GpuPreconditioner, bind, check_len, uniform, wgsl};
use crate::gpu::{ComputeCtx, GpuVec, Kernel};
use crate::precision::{GpuReal, Precision};
use crate::prim::Primitives;
use crate::{ComputeError, ComputeResult};

fn kernel<R: GpuReal>(gpu: &Gpu, label: &str, src: &str) -> ComputeResult<Kernel> {
    Kernel::with_precision(gpu, label, src, "main", &[], R::PRECISION)
}

/// `out = 1/d` (`sqrt = false`) or `1/√d` (`sqrt = true`), 0 where undefined.
fn diag_inverse<R: GpuReal>(
    cx: &mut ComputeCtx,
    d: &GpuVec<R>,
    out: &GpuVec<R>,
    sqrt: bool,
) -> ComputeResult<()> {
    let gpu = cx.gpu_arc();
    let k = kernel::<R>(&gpu, "diag inverse", wgsl::DIAG_INVERSE)?;
    let n = d.len() as u32;
    let u = uniform(&gpu, "diag inverse params", [n, u32::from(sqrt), 0, 0]);
    let g = bind(&gpu, &k, &u, &[d.binding(), out.binding()]);
    cx.dispatch_1d(&k, &[&g], d.len());
    Ok(())
}

/// The inverse diagonal of `a` (0 where the diagonal is 0), recorded into `cx`.
fn inverse_diagonal<R: GpuReal>(
    cx: &mut ComputeCtx,
    a: &dyn GpuOperator<R>,
) -> ComputeResult<GpuVec<R>> {
    let gpu = cx.gpu_arc();
    let diag = GpuVec::<R>::zeroed(&gpu, "diagonal", a.dim())?;
    a.diagonal(cx, &diag)?;
    let inv = GpuVec::<R>::zeroed(&gpu, "inverse diagonal", a.dim())?;
    diag_inverse(cx, &diag, &inv, false)?;
    Ok(inv)
}

/// `out = a ⊙ b` with a cached bind group.
struct Mul {
    k: Kernel,
    params: wgpu::Buffer,
    binds: BindCache,
    n: u64,
}

impl Mul {
    fn new<R: GpuReal>(gpu: &Gpu, n: u64) -> ComputeResult<Self> {
        Ok(Mul {
            k: kernel::<R>(gpu, "multiply", wgsl::MUL)?,
            params: uniform(gpu, "multiply params", [n as u32, 0, 0, 0]),
            binds: BindCache::new(),
            n,
        })
    }

    fn run<R: GpuReal>(&self, cx: &mut ComputeCtx, a: &GpuVec<R>, b: &GpuVec<R>, out: &GpuVec<R>) {
        let gpu = cx.gpu_arc();
        let g = self.binds.get(&[a.buffer(), b.buffer(), out.buffer()], || {
            bind(
                &gpu,
                &self.k,
                &self.params,
                &[a.binding(), b.binding(), out.binding()],
            )
        });
        cx.dispatch_1d(&self.k, &[&g], self.n);
    }
}

/// Jacobi: `z = D⁻¹ r` (rows with a zero diagonal give 0).
pub struct Jacobi<R: GpuReal = f32> {
    inv: GpuVec<R>,
    mul: Mul,
}

impl<R: GpuReal> std::fmt::Debug for Jacobi<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Jacobi")
            .field("precision", &R::PRECISION)
            .field("n", &self.mul.n)
            .finish_non_exhaustive()
    }
}

impl<R: GpuReal> Jacobi<R> {
    /// From the diagonal of `a`. Records the setup into `cx` and submits it.
    ///
    /// # Errors
    /// [`ComputeError::Unsupported`] for f64 without `SHADER_F64`, and the errors of
    /// `a.diagonal`.
    pub fn new(cx: &mut ComputeCtx, a: &dyn GpuOperator<R>) -> ComputeResult<Self> {
        let inv = inverse_diagonal(cx, a)?;
        cx.submit();
        Ok(Jacobi {
            mul: Mul::new::<R>(cx.gpu(), a.dim())?,
            inv,
        })
    }

    /// The inverse diagonal.
    pub fn inverse_diagonal(&self) -> &GpuVec<R> {
        &self.inv
    }
}

impl<R: GpuReal> GpuPreconditioner<R> for Jacobi<R> {
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        check_len("Jacobi r", r, self.mul.n)?;
        check_len("Jacobi z", z, self.mul.n)?;
        self.mul.run(cx, &self.inv, r, z);
        Ok(())
    }
}

/// Block Jacobi on the 3×3 diagonal blocks of the nodes (rows `3p..3p + 3`): much better than
/// Jacobi for elasticity. A numerically singular block falls back to its diagonal.
pub struct BlockJacobi3<R: GpuReal = f32> {
    inv: GpuVec<R>,
    k: Kernel,
    params: wgpu::Buffer,
    binds: BindCache,
    n: u64,
}

impl<R: GpuReal> std::fmt::Debug for BlockJacobi3<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BlockJacobi3")
            .field("precision", &R::PRECISION)
            .field("n", &self.n)
            .finish_non_exhaustive()
    }
}

impl<R: GpuReal> BlockJacobi3<R> {
    /// From `a.block_diagonal`; an operator without one gets the blocks of its diagonal (so
    /// this degenerates to Jacobi). Records the setup into `cx` and submits it.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] when `a.dim()` is not a multiple of 3;
    /// [`ComputeError::Unsupported`] for f64 without `SHADER_F64`.
    pub fn new(cx: &mut ComputeCtx, a: &dyn GpuOperator<R>) -> ComputeResult<Self> {
        let n = a.dim();
        if !n.is_multiple_of(3) {
            return Err(ComputeError::Shape(format!(
                "block Jacobi needs 3 DOFs per node; the operator has {n} rows"
            )));
        }
        let gpu = cx.gpu_arc();
        let eps = match R::PRECISION {
            Precision::F32 => "1e-6",
            Precision::F64 => "1e-12",
        };
        let invert = kernel::<R>(&gpu, "block invert", &wgsl::block_invert(eps))?;
        let k = kernel::<R>(&gpu, "block apply", wgsl::BLOCK_APPLY)?;
        let blocks = GpuVec::<R>::zeroed(&gpu, "node blocks", 3 * n)?;
        if !a.block_diagonal(cx, &blocks)? {
            // Diagonal blocks from the diagonal: entries 0, 4, 8 of each block.
            let diag = GpuVec::<R>::zeroed(&gpu, "diagonal", n)?;
            a.diagonal(cx, &diag)?;
            cx.submit();
            let d = diag.read(&gpu).wait()?;
            let mut b = vec![R::from_f64(0.0); 3 * n as usize];
            for (i, v) in d.into_iter().enumerate() {
                b[9 * (i / 3) + 4 * (i % 3)] = v;
            }
            blocks.write(&gpu, 0, &b);
        }
        let inv = GpuVec::<R>::zeroed(&gpu, "inverse node blocks", 3 * n)?;
        let u = uniform(&gpu, "block invert params", [(n / 3) as u32, 0, 0, 0]);
        let g = bind(&gpu, &invert, &u, &[blocks.binding(), inv.binding()]);
        cx.dispatch_1d(&invert, &[&g], n / 3);
        cx.submit();
        Ok(BlockJacobi3 {
            inv,
            k,
            params: uniform(&gpu, "block apply params", [n as u32, 0, 0, 0]),
            binds: BindCache::new(),
            n,
        })
    }

    /// The inverted blocks (`9·dim/3` values, row-major).
    pub fn inverse_blocks(&self) -> &GpuVec<R> {
        &self.inv
    }
}

impl<R: GpuReal> GpuPreconditioner<R> for BlockJacobi3<R> {
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        check_len("BlockJacobi3 r", r, self.n)?;
        check_len("BlockJacobi3 z", z, self.n)?;
        let gpu = cx.gpu_arc();
        let g = self.binds.get(&[r.buffer(), z.buffer()], || {
            bind(
                &gpu,
                &self.k,
                &self.params,
                &[self.inv.binding(), r.binding(), z.binding()],
            )
        });
        cx.dispatch_1d(&self.k, &[&g], self.n);
        Ok(())
    }
}

/// Options of [`Chebyshev`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChebyshevOpts {
    /// Steps per application (applications of `A` as a smoother; `degree − 1` as a
    /// preconditioner, which starts from 0).
    pub degree: u32,
    /// The interval is `[λmax / ratio, 1.1·λmax]`.
    pub ratio: f64,
    /// Lanczos steps for the `λmax` estimate of `D⁻¹A`.
    pub estimate_steps: u32,
}

impl Default for ChebyshevOpts {
    fn default() -> Self {
        ChebyshevOpts {
            degree: 2,
            ratio: 30.0,
            estimate_steps: 10,
        }
    }
}

/// Chebyshev polynomial of degree `degree` in `D⁻¹A` on `[λmax/ratio, 1.1·λmax]`, `λmax` from
/// `estimate_steps` Lanczos steps on `D^{-1/2} A D^{-1/2}`. Used as smoother (S13 p-MG, CMP-05)
/// or preconditioner (Adams et al. 2003).
///
/// Holds two work vectors: one application at a time per instance.
pub struct Chebyshev<R: GpuReal = f32> {
    a: Arc<dyn GpuOperator<R>>,
    inv: GpuVec<R>,
    coef: GpuVec<R>,
    q: GpuVec<R>,
    d: GpuVec<R>,
    step: Kernel,
    /// One uniform per `(k, use_q, assign)`.
    params: Vec<wgpu::Buffer>,
    binds: BindCache,
    opts: ChebyshevOpts,
    lambda_max: f64,
    bounds: (f64, f64),
    n: u64,
    /// The buffers of the λmax estimate, kept for [`Chebyshev::update`] (CMP-05).
    work: Option<LanczosWork<R>>,
}

impl<R: GpuReal> std::fmt::Debug for Chebyshev<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Chebyshev")
            .field("precision", &R::PRECISION)
            .field("degree", &self.opts.degree)
            .field("bounds", &self.bounds)
            .finish_non_exhaustive()
    }
}

/// `(c1_k, c2_k)` of the Chebyshev steps on `[lo, hi]`: step 0 is `d = res / θ`, step
/// `k ≥ 1` is `d = ρ_k ρ_{k−1} d + (2ρ_k / δ) res` with `θ = (hi + lo)/2`, `δ = (hi − lo)/2`,
/// `σ = θ/δ`, `ρ_0 = 1/σ`, `ρ_k = 1/(2σ − ρ_{k−1})` (Saad, Alg. 12.1).
pub(crate) fn chebyshev_coefficients(lo: f64, hi: f64, degree: u32) -> Vec<(f64, f64)> {
    let theta = 0.5 * (hi + lo);
    let delta = 0.5 * (hi - lo);
    let sigma = theta / delta;
    let mut rho = 1.0 / sigma;
    let mut out = vec![(0.0, 1.0 / theta)];
    for _ in 1..degree {
        let next = 1.0 / (2.0 * sigma - rho);
        out.push((next * rho, 2.0 * next / delta));
        rho = next;
    }
    out
}

/// The largest eigenvalue of the symmetric tridiagonal matrix with diagonal `alpha` and
/// off-diagonal `beta` (`beta.len() + 1 == alpha.len()`).
fn tridiagonal_max(alpha: &[f64], beta: &[f64]) -> f64 {
    let m = alpha.len();
    let t = faer::Mat::<f64>::from_fn(m, m, |i, j| {
        if i == j {
            alpha[i]
        } else if i == j + 1 {
            beta[j]
        } else if j == i + 1 {
            beta[i]
        } else {
            0.0
        }
    });
    t.self_adjoint_eigenvalues(faer::Side::Lower)
        .map(|ev| ev.into_iter().fold(f64::MIN, f64::max))
        .unwrap_or(f64::NAN)
}

impl<R: GpuReal> Chebyshev<R> {
    /// Estimates `λmax(D⁻¹A)` with `opts.estimate_steps` Lanczos steps (each finishes `cx`
    /// and reads one or two scalars) from a fixed start vector, so the bounds are
    /// deterministic. `prim` is not used since CMP-05 (the estimate has its own fixed-tree
    /// dot products, so [`Chebyshev::update`] can reuse every buffer); it stays for the S15
    /// interface.
    ///
    /// # Errors
    /// [`ComputeError::Config`] for `degree == 0`, `ratio <= 1` or `estimate_steps == 0`;
    /// [`ComputeError::InvalidMatrix`] when the estimate is not positive (e.g. a zero
    /// operator); `Cancelled` through `ctx`; GPU errors.
    pub fn new(
        cx: &mut ComputeCtx,
        _prim: &Primitives,
        a: Arc<dyn GpuOperator<R>>,
        opts: ChebyshevOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        Self::build(cx, a, opts, ctx, false)
    }

    /// As [`Chebyshev::new`], keeping the buffers of the λmax estimate, so every
    /// [`Chebyshev::update`] reuses them (no allocation). Costs five more vectors of `dim`.
    pub(crate) fn new_keeping_workspace(
        cx: &mut ComputeCtx,
        a: Arc<dyn GpuOperator<R>>,
        opts: ChebyshevOpts,
        ctx: &JobCtx,
    ) -> ComputeResult<Self> {
        Self::build(cx, a, opts, ctx, true)
    }

    fn build(
        cx: &mut ComputeCtx,
        a: Arc<dyn GpuOperator<R>>,
        opts: ChebyshevOpts,
        ctx: &JobCtx,
        keep: bool,
    ) -> ComputeResult<Self> {
        if opts.degree == 0 || opts.ratio.is_nan() || opts.ratio <= 1.0 || opts.estimate_steps == 0
        {
            return Err(ComputeError::Config(format!("Chebyshev: invalid {opts:?}")));
        }
        let gpu = cx.gpu_arc();
        let n = a.dim();
        let step = kernel::<R>(&gpu, "chebyshev step", wgsl::CHEB_STEP)?;
        let n32 = n as u32;
        let mut params = Vec::new();
        for k in 0..opts.degree {
            for use_q in 0..2 {
                for assign in 0..2 {
                    params.push(uniform(&gpu, "chebyshev params", [n32, k, use_q, assign]));
                }
            }
        }
        let work = LanczosWork::new(&gpu, n)?;
        let mut cheb = Chebyshev {
            inv: GpuVec::zeroed(&gpu, "inverse diagonal", n)?,
            coef: GpuVec::zeroed(&gpu, "chebyshev coefficients", 2 * u64::from(opts.degree))?,
            q: GpuVec::zeroed(&gpu, "chebyshev A x", n)?,
            d: GpuVec::zeroed(&gpu, "chebyshev update", n)?,
            a,
            step,
            params,
            binds: BindCache::new(),
            opts,
            lambda_max: 0.0,
            bounds: (0.0, 0.0),
            n,
            work: None,
        };
        cheb.estimate(cx, &work, ctx)?;
        if keep {
            cheb.work = Some(work);
        }
        Ok(cheb)
    }

    /// Re-reads the diagonal and re-estimates `λmax` after the operator's values changed (S13
    /// Newton steps, CMP-05 `Gmg::update`), with the same steps as [`Chebyshev::new`], so the
    /// result equals that of a new instance on the changed operator. The first call on an
    /// instance made by `new` allocates the estimate's buffers and keeps them; later calls
    /// reuse them.
    ///
    /// # Errors
    /// As [`Chebyshev::new`].
    pub fn update(&mut self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<()> {
        let work = match self.work.take() {
            Some(w) => w,
            None => LanczosWork::new(cx.gpu(), self.n)?,
        };
        let result = self.estimate(cx, &work, ctx);
        self.work = Some(work);
        result
    }

    /// Inverse diagonal, λmax, bounds and coefficients from the current operator values.
    fn estimate(
        &mut self,
        cx: &mut ComputeCtx,
        work: &LanczosWork<R>,
        ctx: &JobCtx,
    ) -> ComputeResult<()> {
        let gpu = cx.gpu_arc();
        let lambda_max = work.lambda_max(
            cx,
            self.a.as_ref(),
            &self.inv,
            &self.d,
            &self.q,
            self.opts.estimate_steps,
            ctx,
        )?;
        if lambda_max <= 0.0 || !lambda_max.is_finite() {
            return Err(ComputeError::InvalidMatrix(format!(
                "Chebyshev: λmax(D⁻¹A) estimate {lambda_max} is not positive"
            )));
        }
        let bounds = (lambda_max / self.opts.ratio, 1.1 * lambda_max);
        let c = chebyshev_coefficients(bounds.0, bounds.1, self.opts.degree);
        let coef: Vec<R> = c
            .iter()
            .flat_map(|&(c1, c2)| [R::from_f64(c1), R::from_f64(c2)])
            .collect();
        self.coef.write(&gpu, 0, &coef);
        self.lambda_max = lambda_max;
        self.bounds = bounds;
        Ok(())
    }

    /// The interval `[λmax/ratio, 1.1·λmax]` the polynomial is built on.
    pub fn bounds(&self) -> (f64, f64) {
        self.bounds
    }

    /// The Lanczos estimate of `λmax(D⁻¹A)` (a lower bound of the true value).
    pub fn lambda_max(&self) -> f64 {
        self.lambda_max
    }

    /// Records step `k` on `x` for the right-hand side `rhs`.
    fn record_step(
        &self,
        cx: &mut ComputeCtx,
        rhs: &GpuVec<R>,
        x: &GpuVec<R>,
        k: u32,
        use_q: bool,
        assign: bool,
    ) {
        let gpu = cx.gpu_arc();
        let params = &self.params[(4 * k + 2 * u32::from(use_q) + u32::from(assign)) as usize];
        // Without `q` the binding is unused; bind `rhs` there (read-only twice is allowed).
        let q = if use_q { &self.q } else { rhs };
        let g = self
            .binds
            .get(&[params, rhs.buffer(), q.buffer(), x.buffer()], || {
                bind(
                    &gpu,
                    &self.step,
                    params,
                    &[
                        rhs.binding(),
                        q.binding(),
                        self.inv.binding(),
                        self.coef.binding(),
                        self.d.binding(),
                        x.binding(),
                    ],
                )
            });
        cx.dispatch_1d(&self.step, &[&g], self.n);
    }

    /// `sweeps` applications as a smoother on `x` (`A·x = b`), `x` updated in place.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] for wrong lengths; the operator's errors.
    pub fn smooth(
        &self,
        cx: &mut ComputeCtx,
        b: &GpuVec<R>,
        x: &GpuVec<R>,
        sweeps: u32,
    ) -> ComputeResult<()> {
        check_len("Chebyshev::smooth b", b, self.n)?;
        check_len("Chebyshev::smooth x", x, self.n)?;
        for _ in 0..sweeps {
            for k in 0..self.opts.degree {
                self.a.apply(cx, x, &self.q)?;
                self.record_step(cx, b, x, k, true, false);
            }
        }
        Ok(())
    }
}

impl<R: GpuReal> GpuPreconditioner<R> for Chebyshev<R> {
    /// `z = p(D⁻¹A) D⁻¹ r`: the smoother from `z = 0` (`degree − 1` applications of `A`).
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        check_len("Chebyshev r", r, self.n)?;
        check_len("Chebyshev z", z, self.n)?;
        self.record_step(cx, r, z, 0, false, true);
        for k in 1..self.opts.degree {
            self.a.apply(cx, z, &self.q)?;
            self.record_step(cx, r, z, k, true, false);
        }
        Ok(())
    }
}

/// The buffers and kernels of the λmax estimate: `D^{-1/2}`, three Lanczos vectors, a scratch
/// vector, the dot partials and the scalars. Created once per instance that keeps it, so
/// [`Chebyshev::update`] allocates nothing (CMP-05 Done-when 5).
struct LanczosWork<R: GpuReal> {
    dis: GpuVec<R>,
    w: GpuVec<R>,
    vs: [GpuVec<R>; 3],
    lin_coef: GpuVec<R>,
    part: GpuVec<R>,
    scalar: GpuVec<R>,
    mul: Mul,
    lin: Kernel,
    lin_params: wgpu::Buffer,
    diag_inv: Kernel,
    /// `diag_inverse` modes 0 (`1/d`) and 1 (`1/√d`).
    inv_params: [wgpu::Buffer; 2],
    dot_part: Kernel,
    dot_fin: Kernel,
    dot_params: wgpu::Buffer,
    fin_params: wgpu::Buffer,
    groups: u32,
    n: u64,
}

impl<R: GpuReal> LanczosWork<R> {
    fn new(gpu: &Gpu, n: u64) -> ComputeResult<Self> {
        let zeroed = |label: &str, len: u64| GpuVec::<R>::zeroed(gpu, label, len);
        let groups = n
            .div_ceil(super::backend::DOT_TILE)
            .clamp(1, super::backend::MAX_DOT_GROUPS);
        let chunk = n.div_ceil(groups).next_multiple_of(256);
        let n32 = n as u32;
        Ok(LanczosWork {
            dis: zeroed("lanczos D^-1/2", n)?,
            w: zeroed("lanczos w", n)?,
            vs: [
                zeroed("lanczos v0", n)?,
                zeroed("lanczos v1", n)?,
                zeroed("lanczos v2", n)?,
            ],
            lin_coef: zeroed("lincomb coefficients", 3)?,
            part: zeroed("lanczos dot partials", groups)?,
            scalar: zeroed("lanczos scalar", 1)?,
            mul: Mul::new::<R>(gpu, n)?,
            lin: kernel::<R>(gpu, "lincomb", wgsl::LINCOMB)?,
            lin_params: uniform(gpu, "lincomb params", [n32, 0, 0, 0]),
            diag_inv: kernel::<R>(gpu, "diag inverse", wgsl::DIAG_INVERSE)?,
            inv_params: [
                uniform(gpu, "diag inverse params", [n32, 0, 0, 0]),
                uniform(gpu, "diag inverse params", [n32, 1, 0, 0]),
            ],
            dot_part: kernel::<R>(gpu, "lanczos dot", &wgsl::dot_partials(1))?,
            dot_fin: kernel::<R>(gpu, "lanczos dot final", wgsl::DOT_FINAL_PLAIN)?,
            dot_params: uniform(
                gpu,
                "lanczos dot params",
                [n32, groups as u32, chunk as u32, 0],
            ),
            fin_params: uniform(gpu, "lanczos dot final params", [groups as u32, 0, 0, 0]),
            groups: groups as u32,
            n,
        })
    }

    /// `out = 1/d` (mode 0) or `1/√d` (mode 1), 0 where undefined.
    fn diag_inverse(&self, cx: &mut ComputeCtx, d: &GpuVec<R>, out: &GpuVec<R>, mode: usize) {
        let g = bind(
            cx.gpu(),
            &self.diag_inv,
            &self.inv_params[mode],
            &[d.binding(), out.binding()],
        );
        cx.dispatch_1d(&self.diag_inv, &[&g], self.n);
    }

    /// `a·b`, finished and read back (fixed tree: deterministic).
    fn dot(
        &self,
        cx: &mut ComputeCtx,
        a: &GpuVec<R>,
        b: &GpuVec<R>,
        ctx: &JobCtx,
    ) -> ComputeResult<f64> {
        let gpu = cx.gpu_arc();
        let g = bind(
            &gpu,
            &self.dot_part,
            &self.dot_params,
            &[a.binding(), b.binding(), self.part.binding()],
        );
        cx.dispatch(&self.dot_part, &[&g], [self.groups, 1, 1]);
        let g = bind(
            &gpu,
            &self.dot_fin,
            &self.fin_params,
            &[self.part.binding(), self.scalar.binding()],
        );
        cx.dispatch(&self.dot_fin, &[&g], [1, 1, 1]);
        cx.finish(ctx)?;
        Ok(self.scalar.read(&gpu).wait()?[0].to_f64())
    }

    /// `out = c0·a + c1·b + c2·d`; `lin_coef` is rewritten per call, so each combination is its
    /// own submission.
    #[allow(
        clippy::too_many_arguments,
        reason = "three vectors and their coefficients"
    )]
    fn lincomb(
        &self,
        cx: &mut ComputeCtx,
        c: [f64; 3],
        a: &GpuVec<R>,
        b: &GpuVec<R>,
        d: &GpuVec<R>,
        out: &GpuVec<R>,
    ) {
        let gpu = cx.gpu_arc();
        self.lin_coef.write(&gpu, 0, &c.map(R::from_f64));
        let g = bind(
            &gpu,
            &self.lin,
            &self.lin_params,
            &[
                a.binding(),
                b.binding(),
                d.binding(),
                self.lin_coef.binding(),
                out.binding(),
            ],
        );
        cx.dispatch_1d(&self.lin, &[&g], self.n);
        cx.submit();
    }

    /// Writes `inv = D⁻¹` and returns `λmax` of `S = D^{-1/2} A D^{-1/2}` (= of `D⁻¹A`) by
    /// `steps` Lanczos steps without reorthogonalisation (the largest Ritz value converges
    /// first), from a deterministic start vector. `u` and `q` are scratch vectors of `dim`.
    #[allow(
        clippy::too_many_arguments,
        reason = "the caller's output and scratch vectors"
    )]
    fn lambda_max(
        &self,
        cx: &mut ComputeCtx,
        a: &dyn GpuOperator<R>,
        inv: &GpuVec<R>,
        u: &GpuVec<R>,
        q: &GpuVec<R>,
        steps: u32,
        ctx: &JobCtx,
    ) -> ComputeResult<f64> {
        let gpu = cx.gpu_arc();
        let (n, vs, w) = (self.n, &self.vs, &self.w);
        // The diagonal goes through `w`, which is free until the first step.
        a.diagonal(cx, w)?;
        self.diag_inverse(cx, w, inv, 0);
        self.diag_inverse(cx, w, &self.dis, 1);
        // Start vector: splitmix64 in [0.5, 1.5) (positive, so it is not orthogonal to the
        // dominant smooth modes either).
        let mut state = 0x5eed_cafe_f00d_u64;
        let start: Vec<R> = (0..n)
            .map(|_| {
                state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
                let mut z = state;
                z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
                R::from_f64(0.5 + ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64)
            })
            .collect();
        vs[1].write(&gpu, 0, &start);
        drop(start);
        let norm = self.dot(cx, &vs[1], &vs[1], ctx)?.sqrt();
        // v = vs[1] / norm into vs[0]; vs[2] = 0 (it may hold an earlier estimate's vector);
        // then (prev, cur, free) = (2, 0, 1).
        self.lincomb(cx, [1.0 / norm, 0.0, 0.0], &vs[1], &vs[1], &vs[1], &vs[0]);
        self.lincomb(cx, [0.0, 0.0, 0.0], &vs[0], &vs[0], &vs[0], &vs[2]);
        let (mut prev, mut cur, mut free) = (2usize, 0usize, 1usize);
        let mut alpha = Vec::new();
        let mut beta: Vec<f64> = Vec::new();
        for _ in 0..steps {
            ctx.checkpoint()?;
            self.mul.run(cx, &self.dis, &vs[cur], u);
            a.apply(cx, u, q)?;
            self.mul.run(cx, &self.dis, q, w);
            let al = self.dot(cx, w, &vs[cur], ctx)?;
            alpha.push(al);
            let b_prev = beta.last().copied().unwrap_or(0.0);
            self.lincomb(cx, [1.0, -al, -b_prev], w, &vs[cur], &vs[prev], &vs[free]);
            let b = self.dot(cx, &vs[free], &vs[free], ctx)?.sqrt();
            if b.is_nan() || b <= 1e-10 * al.abs() {
                break; // invariant subspace: the Ritz values are exact
            }
            beta.push(b);
            // New v = w / b into `prev` (no longer needed); rotate.
            self.lincomb(
                cx,
                [1.0 / b, 0.0, 0.0],
                &vs[free],
                &vs[free],
                &vs[free],
                &vs[prev],
            );
            (prev, cur, free) = (cur, prev, free);
        }
        beta.truncate(alpha.len().saturating_sub(1));
        Ok(tridiagonal_max(&alpha, &beta))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chebyshev_coefficients_match_the_recurrence() {
        let c = chebyshev_coefficients(1.0, 3.0, 3);
        // θ = 2, δ = 1, σ = 2, ρ0 = 1/2, ρ1 = 1/(4 − 1/2) = 2/7, ρ2 = 1/(4 − 2/7) = 7/26.
        assert_eq!(c[0], (0.0, 0.5));
        assert!((c[1].0 - 0.5 * 2.0 / 7.0).abs() < 1e-15);
        assert!((c[1].1 - 4.0 / 7.0).abs() < 1e-15);
        assert!((c[2].0 - 2.0 / 7.0 * 7.0 / 26.0).abs() < 1e-15);
        assert!((c[2].1 - 14.0 / 26.0).abs() < 1e-15);
    }

    /// The Chebyshev residual polynomial is small on the interval: with `x0 = 0` and
    /// eigenvalue λ, the error factor after `degree` steps is `1 − λ·p(λ)`.
    #[test]
    fn chebyshev_damps_the_interval() {
        let (lo, hi) = (0.1, 2.0);
        for degree in [1u32, 2, 4] {
            let c = chebyshev_coefficients(lo, hi, degree);
            for i in 0..=50 {
                let lam = lo + (hi - lo) * f64::from(i) / 50.0;
                // Scalar iteration on λ x = 1 from x = 0 (D = 1).
                let (mut x, mut d) = (0.0f64, 0.0f64);
                for (k, &(c1, c2)) in c.iter().enumerate() {
                    let res = 1.0 - lam * x;
                    d = if k == 0 { c2 * res } else { c1 * d + c2 * res };
                    x += d;
                }
                let factor = (1.0 - lam * x).abs();
                assert!(factor < 1.0, "degree {degree}, λ {lam}: {factor}");
            }
        }
    }

    #[test]
    fn tridiagonal_max_of_a_known_matrix() {
        // [[2, 1], [1, 2]] has eigenvalues 1 and 3.
        assert!((tridiagonal_max(&[2.0, 2.0], &[1.0]) - 3.0).abs() < 1e-12);
        assert!((tridiagonal_max(&[5.0], &[]) - 5.0).abs() < 1e-12);
    }
}
