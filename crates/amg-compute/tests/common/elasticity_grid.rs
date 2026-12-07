//! Q1 elasticity as a `GridLevelOperator`: the geometric-multigrid side of the CMP-11
//! comparison (shared by `tests/amg.rs` and `benches/amg.rs`). Every level is the assembled
//! `testprob::q1_elasticity` of its grid on the GPU as a `GpuCsr`: the problem re-discretised at
//! spacing 2h, which is what `GridLevelOperator::coarsen` asks for. (The production operator,
//! S14's matrix-free H8, is above this crate.)

use amg_compute::gpu::{ComputeCtx, GpuVec};
use amg_compute::iter::{GpuCsr, GpuOperator};
use amg_compute::mg::GridLevelOperator;
use amg_compute::precision::GpuReal;
use amg_compute::sparse::SymCsr;
use amg_compute::testprob::{Support, q1_elasticity};
use amg_compute::{ComputeError, ComputeResult};
use amg_jobs::JobCtx;

/// Clamped Q1 elasticity (ν = 0.3) on an `m³` node grid.
pub struct ElasticityGrid<R: GpuReal> {
    m: u32,
    csr: GpuCsr<R>,
    /// Kept on small levels only: `assemble` is called on the coarsest.
    matrix: Option<SymCsr>,
    fixed: GpuVec<u32>,
}

impl<R: GpuReal> ElasticityGrid<R> {
    /// The level and its load vector. `m − 1` should have many factors 2: an odd cell count
    /// cannot be coarsened here (no padding).
    pub fn new(cx: &ComputeCtx, m: u32) -> ComputeResult<(Self, Vec<f64>)> {
        let (k, mass, f) = q1_elasticity(m, Support::Clamped, 0.3);
        drop(mass);
        let fixed: Vec<u32> = (0..k.n())
            .map(|r| u32::from((r / 3).is_multiple_of(m as usize)))
            .collect();
        let op = ElasticityGrid {
            m,
            csr: GpuCsr::upload(cx.gpu(), &k)?,
            matrix: (k.n() < 20_000).then_some(k),
            fixed: GpuVec::from_slice(cx.gpu(), "fixed", &fixed)?,
        };
        Ok((op, f))
    }
}

impl<R: GpuReal> GpuOperator<R> for ElasticityGrid<R> {
    fn dim(&self) -> u64 {
        self.csr.dim()
    }
    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()> {
        self.csr.apply(cx, x, y)
    }
    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()> {
        self.csr.diagonal(cx, out)
    }
}

impl<R: GpuReal> GridLevelOperator<R> for ElasticityGrid<R> {
    fn nodes(&self) -> [u32; 3] {
        [self.m; 3]
    }
    fn dofs_per_node(&self) -> u32 {
        3
    }
    fn fixed(&self) -> &GpuVec<u32> {
        &self.fixed
    }
    fn coarsen(&self, cx: &mut ComputeCtx) -> ComputeResult<Box<dyn GridLevelOperator<R>>> {
        if self.m.is_multiple_of(2) {
            return Err(ComputeError::Shape(format!(
                "ElasticityGrid: {} cells per axis cannot be halved",
                self.m - 1
            )));
        }
        Ok(Box::new(Self::new(cx, self.m.div_ceil(2))?.0))
    }
    fn update(&self, _cx: &mut ComputeCtx) -> ComputeResult<()> {
        Ok(())
    }
    fn assemble(&self, _cx: &mut ComputeCtx, _ctx: &JobCtx) -> ComputeResult<SymCsr> {
        self.matrix
            .clone()
            .ok_or_else(|| ComputeError::Shape("ElasticityGrid: level too large".to_owned()))
    }
}
