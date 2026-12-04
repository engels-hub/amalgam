//! `Q1Poisson<R>`: the variable-coefficient Q1 Poisson operator, matrix-free on a structured
//! grid, the reference `GridLevelOperator` of CMP-05 and a template for S14's H8 elasticity.

use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

use super::assemble::{assemble_q1, cells_of, check_q1_dims, coarse_nodes, node_count};
use super::{GridLevelOperator, uniform8, wgsl};
use crate::gpu::{ComputeCtx, GpuVec, Kernel};
use crate::grid::DenseGrid;
use crate::iter::GpuOperator;
use crate::iter::gpu::{BindCache, bind, check_len, uniform};
use crate::precision::GpuReal;
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// The level a coarse operator was made from: its cell coefficients and cell dims.
struct Source<R: GpuReal> {
    coeff: Arc<GpuVec<R>>,
    params: wgpu::Buffer,
    kernel: Kernel,
    cells: u64,
}

/// Variable-coefficient Q1 Poisson `−∇·(k∇u)` on a vertex-centred grid of trilinear cubes of
/// side `h`, one coefficient per cell, matrix-free (21-point stencil, the matrix of
/// [`q1_poisson_csr`](super::q1_poisson_csr)), in precision `R`.
///
/// Fixed (Dirichlet) nodes are decoupled rows: `(A x)_i = a_ii x_i` there, and free rows read
/// fixed neighbours as 0. With `b = 0` at fixed nodes the solution is 0 there. Coefficients
/// must be positive (a node whose cells are all 0 has a zero row).
///
/// [`Q1Poisson::coarsen`](GridLevelOperator::coarsen) re-discretises on the grid of
/// [`coarse_nodes`](super::coarse_nodes) with spacing `2h`: each coarse cell gets the mean of its
/// 8 children (padding cells past an odd fine axis count as 0, Wu, Dick and Westermann 2016),
/// and coarse node `c` is fixed when fine node `min(2c, n − 1)` is.
pub struct Q1Poisson<R: GpuReal = f32> {
    nodes: [u32; 3],
    h: f64,
    coeff: Arc<GpuVec<R>>,
    fixed: GpuVec<u32>,
    /// `[h/3, h/12]`.
    consts: GpuVec<R>,
    apply: Kernel,
    diag: Kernel,
    params: wgpu::Buffer,
    binds: BindCache,
    source: Option<Source<R>>,
}

impl<R: GpuReal> std::fmt::Debug for Q1Poisson<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Q1Poisson")
            .field("precision", &R::PRECISION)
            .field("nodes", &self.nodes)
            .field("h", &self.h)
            .field("coarsened", &self.source.is_some())
            .finish_non_exhaustive()
    }
}

impl<R: GpuReal> Q1Poisson<R> {
    /// The operator on `nodes` with cell side `h = 1` (grid units). `coeff` has one value per
    /// cell (`nodes − 1` per axis), `fixed` one flag per node (non-zero = fixed).
    ///
    /// # Errors
    /// [`ComputeError::Shape`] for inconsistent dims, fewer than 2 nodes on an axis or more
    /// than `u32::MAX` nodes; [`ComputeError::Unsupported`] for f64 without `SHADER_F64`;
    /// [`ComputeError::TooLarge`]; [`ComputeError::Gpu`].
    pub fn new(
        gpu: &Gpu,
        nodes: [u32; 3],
        coeff: &DenseGrid<f32>,
        fixed: &DenseGrid<u8>,
    ) -> ComputeResult<Self> {
        Self::with_spacing(gpu, nodes, coeff, fixed, 1.0)
    }

    /// As [`Q1Poisson::new`] with cell side `h` (CMP-05 addition; the operator scales with
    /// `h`).
    ///
    /// # Errors
    /// As [`Q1Poisson::new`]; [`ComputeError::Config`] for a non-positive or non-finite `h`.
    pub fn with_spacing(
        gpu: &Gpu,
        nodes: [u32; 3],
        coeff: &DenseGrid<f32>,
        fixed: &DenseGrid<u8>,
        h: f64,
    ) -> ComputeResult<Self> {
        check_q1_dims(nodes, coeff.dims, fixed.dims)?;
        if !(h.is_finite() && h > 0.0) {
            return Err(ComputeError::Config(format!(
                "Q1Poisson: cell side {h} is not positive"
            )));
        }
        let (apply, diag) = kernels::<R>(gpu)?;
        let values: Vec<R> = coeff
            .data
            .iter()
            .map(|&v| R::from_f64(f64::from(v)))
            .collect();
        let flags: Vec<u32> = fixed.data.iter().map(|&v| u32::from(v != 0)).collect();
        Ok(Q1Poisson {
            nodes,
            h,
            coeff: Arc::new(GpuVec::from_slice(gpu, "q1 coefficients", &values)?),
            fixed: GpuVec::from_slice(gpu, "q1 fixed", &flags)?,
            consts: consts::<R>(gpu, h)?,
            apply,
            diag,
            params: grid_params(gpu, nodes),
            binds: BindCache::new(),
            source: None,
        })
    }

    /// Overwrites the cell coefficients (same dims as at construction), e.g. each SIMP
    /// iteration; follow with `Gmg::update`. Takes effect before the next submission.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] for other dims.
    pub fn set_coefficients(&self, gpu: &Gpu, coeff: &DenseGrid<f32>) -> ComputeResult<()> {
        if coeff.dims != cells_of(self.nodes) {
            return Err(ComputeError::Shape(format!(
                "Q1Poisson::set_coefficients: grid {:?}, expected {:?}",
                coeff.dims,
                cells_of(self.nodes)
            )));
        }
        let values: Vec<R> = coeff
            .data
            .iter()
            .map(|&v| R::from_f64(f64::from(v)))
            .collect();
        self.coeff.write(gpu, 0, &values);
        Ok(())
    }

    /// The cell coefficients on the GPU (callers may also write them with a kernel).
    pub fn coefficients(&self) -> &GpuVec<R> {
        &self.coeff
    }

    /// Cell side.
    pub fn spacing(&self) -> f64 {
        self.h
    }

    fn bind_xy(&self, gpu: &Gpu, x: &GpuVec<R>, y: &GpuVec<R>) -> wgpu::BindGroup {
        self.binds.get(&[x.buffer(), y.buffer()], || {
            bind(
                gpu,
                &self.apply,
                &self.params,
                &[
                    self.coeff.binding(),
                    self.fixed.binding(),
                    self.consts.binding(),
                    x.binding(),
                    y.binding(),
                ],
            )
        })
    }
}

fn kernels<R: GpuReal>(gpu: &Gpu) -> ComputeResult<(Kernel, Kernel)> {
    Ok((
        Kernel::with_precision(
            gpu,
            "q1 apply",
            &wgsl::q1_apply(),
            "main",
            &[],
            R::PRECISION,
        )?,
        Kernel::with_precision(
            gpu,
            "q1 diagonal",
            wgsl::Q1_DIAGONAL,
            "main",
            &[],
            R::PRECISION,
        )?,
    ))
}

fn consts<R: GpuReal>(gpu: &Gpu, h: f64) -> ComputeResult<GpuVec<R>> {
    GpuVec::from_slice(
        gpu,
        "q1 constants",
        &[R::from_f64(h / 3.0), R::from_f64(h / 12.0)],
    )
}

fn grid_params(gpu: &Gpu, nodes: [u32; 3]) -> wgpu::Buffer {
    uniform(
        gpu,
        "q1 params",
        [nodes[0], nodes[1], nodes[2], node_count(nodes) as u32],
    )
}

impl<R: GpuReal> GpuOperator<R> for Q1Poisson<R> {
    fn dim(&self) -> u64 {
        node_count(self.nodes)
    }

    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()> {
        let n = self.dim();
        check_len("Q1Poisson::apply x", x, n)?;
        check_len("Q1Poisson::apply y", y, n)?;
        let g = self.bind_xy(cx.gpu(), x, y);
        cx.dispatch_1d(&self.apply, &[&g], n);
        Ok(())
    }

    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()> {
        let n = self.dim();
        check_len("Q1Poisson::diagonal", out, n)?;
        let g = bind(
            cx.gpu(),
            &self.diag,
            &self.params,
            &[self.coeff.binding(), self.consts.binding(), out.binding()],
        );
        cx.dispatch_1d(&self.diag, &[&g], n);
        Ok(())
    }
}

impl<R: GpuReal> GridLevelOperator<R> for Q1Poisson<R> {
    fn nodes(&self) -> [u32; 3] {
        self.nodes
    }

    fn dofs_per_node(&self) -> u32 {
        1
    }

    fn fixed(&self) -> &GpuVec<u32> {
        &self.fixed
    }

    fn coarsen(&self, cx: &mut ComputeCtx) -> ComputeResult<Box<dyn GridLevelOperator<R>>> {
        let gpu = cx.gpu_arc();
        let nodes = coarse_nodes(self.nodes);
        if nodes.iter().any(|&n| n < 2) {
            return Err(ComputeError::Shape(format!(
                "Q1Poisson::coarsen: {:?} nodes cannot be coarsened",
                self.nodes
            )));
        }
        let (fine_cells, cells) = (cells_of(self.nodes), cells_of(nodes));
        let n_cells = node_count(cells);
        let coeff = Arc::new(GpuVec::<R>::zeroed(&gpu, "q1 coefficients", n_cells)?);
        let fixed = GpuVec::<u32>::zeroed(&gpu, "q1 fixed", node_count(nodes))?;
        let cell_params = uniform8(
            &gpu,
            "q1 coarsen params",
            [
                cells[0],
                cells[1],
                cells[2],
                n_cells as u32,
                fine_cells[0],
                fine_cells[1],
                fine_cells[2],
                0,
            ],
        );
        let cell_kernel = Kernel::with_precision(
            &gpu,
            "q1 coarsen cells",
            wgsl::COARSEN_CELLS,
            "main",
            &[],
            R::PRECISION,
        )?;
        // The mask is fixed for the life of the hierarchy: computed once here.
        let fixed_kernel = Kernel::with_precision(
            &gpu,
            "q1 coarsen fixed",
            wgsl::COARSEN_FIXED,
            "main",
            &[],
            R::PRECISION,
        )?;
        let fixed_params = uniform8(
            &gpu,
            "q1 coarsen fixed params",
            [
                nodes[0],
                nodes[1],
                nodes[2],
                node_count(nodes) as u32,
                self.nodes[0],
                self.nodes[1],
                self.nodes[2],
                0,
            ],
        );
        let g = bind(
            &gpu,
            &fixed_kernel,
            &fixed_params,
            &[self.fixed.binding(), fixed.binding()],
        );
        cx.dispatch_1d(&fixed_kernel, &[&g], node_count(nodes));
        let (apply, diag) = kernels::<R>(&gpu)?;
        let h = 2.0 * self.h;
        let coarse = Q1Poisson {
            nodes,
            h,
            coeff,
            fixed,
            consts: consts::<R>(&gpu, h)?,
            apply,
            diag,
            params: grid_params(&gpu, nodes),
            binds: BindCache::new(),
            source: Some(Source {
                coeff: Arc::clone(&self.coeff),
                params: cell_params,
                kernel: cell_kernel,
                cells: n_cells,
            }),
        };
        coarse.update(cx)?;
        Ok(Box::new(coarse))
    }

    fn update(&self, cx: &mut ComputeCtx) -> ComputeResult<()> {
        // The fine level reads its coefficients directly; a coarse level re-averages them.
        if let Some(src) = &self.source {
            let g = bind(
                cx.gpu(),
                &src.kernel,
                &src.params,
                &[src.coeff.binding(), self.coeff.binding()],
            );
            cx.dispatch_1d(&src.kernel, &[&g], src.cells);
        }
        Ok(())
    }

    fn assemble(&self, cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<SymCsr> {
        cx.finish(ctx)?;
        let gpu = cx.gpu_arc();
        let coeff: Vec<f64> = self
            .coeff
            .read(&gpu)
            .wait()?
            .into_iter()
            .map(GpuReal::to_f64)
            .collect();
        let fixed: Vec<bool> = self
            .fixed
            .read(&gpu)
            .wait()?
            .into_iter()
            .map(|f| f != 0)
            .collect();
        ctx.checkpoint()?;
        Ok(assemble_q1(self.nodes, self.h, &coeff, &fixed))
    }
}
