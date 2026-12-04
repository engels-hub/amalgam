//! `GpuCsr<R>`: a symmetric matrix in full (both triangles) CSR storage on the GPU.

use std::marker::PhantomData;

use amg_jobs::gpu::{Gpu, wgpu};

use super::{BindCache, GpuOperator, bind, check_len, uniform, wgsl};
use crate::gpu::{ComputeCtx, GpuVec, Kernel};
use crate::precision::GpuReal;
use crate::sparse::SymCsr;
use crate::{ComputeError, ComputeResult};

/// Full (both triangles) storage: `R` values (rounded from the f64 [`SymCsr`] for f32), u32
/// row offsets and columns. Symmetric SpMV from one triangle would need float atomics (note
/// §7.1).
///
/// SpMV runs `lanes` threads per row (a power of two picked from the mean row length), each
/// summing its strided share of the row in order, then a fixed tree: bit-identical over runs
/// on one device.
pub struct GpuCsr<R: GpuReal = f32> {
    row_ptr: GpuVec<u32>,
    cols: GpuVec<u32>,
    vals: GpuVec<R>,
    n: u64,
    nnz: u64,
    /// Stored (upper) entries of the source matrix, to check `update_values`.
    upper_nnz: usize,
    lanes: u32,
    params: wgpu::Buffer,
    diag_params: wgpu::Buffer,
    block_params: wgpu::Buffer,
    spmv: Kernel,
    diag: Kernel,
    binds: BindCache,
    _r: PhantomData<R>,
}

impl<R: GpuReal> std::fmt::Debug for GpuCsr<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuCsr")
            .field("precision", &R::PRECISION)
            .field("n", &self.n)
            .field("nnz", &self.nnz)
            .field("lanes", &self.lanes)
            .finish_non_exhaustive()
    }
}

/// Threads per row for a mean row length of `mean` entries: about four entries per thread,
/// a power of two in 1..=32.
fn lanes_for(mean: f64) -> u32 {
    let want = (mean / 4.0).ceil().clamp(1.0, 32.0) as u32;
    want.next_power_of_two().min(32)
}

impl<R: GpuReal> GpuCsr<R> {
    /// Expands `a` to full storage and uploads it.
    ///
    /// # Errors
    /// [`ComputeError::Unsupported`] for f64 on a device without `SHADER_F64`;
    /// [`ComputeError::Shape`] when the full matrix has more than `u32::MAX` entries;
    /// [`ComputeError::TooLarge`] when a buffer exceeds the binding limit;
    /// [`ComputeError::Gpu`] when a kernel does not compile.
    pub fn upload(gpu: &Gpu, a: &SymCsr) -> ComputeResult<GpuCsr<R>> {
        // Kernels first: an f64 matrix on an f32-only device fails before any work.
        let n = a.n() as u64;
        let mean = if n > 0 {
            (2 * a.nnz()) as f64 / n as f64
        } else {
            1.0
        };
        let lanes = lanes_for(mean);
        let spmv = Kernel::with_precision(
            gpu,
            "csr spmv",
            wgsl::SPMV,
            "main",
            &[("LANES", f64::from(lanes))],
            R::PRECISION,
        )?;
        let diag = Kernel::with_precision(
            gpu,
            "csr diagonal",
            wgsl::CSR_DIAGONAL,
            "main",
            &[],
            R::PRECISION,
        )?;
        let full_ptr = a.full_row_ptr();
        let nnz = full_ptr[a.n()];
        if nnz > u64::from(u32::MAX) || n > u64::from(u32::MAX) / u64::from(lanes) {
            return Err(ComputeError::Shape(format!(
                "GpuCsr: {n} rows and {nnz} entries exceed the u32 indices of the kernels"
            )));
        }
        let ptr32: Vec<u32> = full_ptr.iter().map(|&p| p as u32).collect();
        let row_ptr = GpuVec::from_slice(gpu, "csr row_ptr", &ptr32)?;
        drop(ptr32);
        let cols = GpuVec::from_slice(gpu, "csr cols", &a.full_cols(&full_ptr))?;
        let vals = GpuVec::from_slice(gpu, "csr vals", &a.full_vals(&full_ptr, R::from_f64))?;
        let n32 = n as u32;
        Ok(GpuCsr {
            row_ptr,
            cols,
            vals,
            n,
            nnz,
            upper_nnz: a.nnz(),
            lanes,
            params: uniform(gpu, "csr spmv params", [n32, 0, 0, 0]),
            diag_params: uniform(gpu, "csr diagonal params", [n32, 0, 0, 0]),
            block_params: uniform(gpu, "csr block params", [n32, 1, 0, 0]),
            spmv,
            diag,
            binds: BindCache::new(),
            _r: PhantomData,
        })
    }

    /// Overwrites the values with those of `a`, which must have the pattern `upload` saw
    /// (Newton steps, SIMP updates). Takes effect before the next submission; work submitted
    /// earlier still sees the old values.
    ///
    /// # Errors
    /// [`ComputeError::Shape`] when `a` has a different size or number of entries (the
    /// pattern itself is not compared).
    pub fn update_values(&self, gpu: &Gpu, a: &SymCsr) -> ComputeResult<()> {
        if a.n() as u64 != self.n || a.nnz() != self.upper_nnz {
            return Err(ComputeError::Shape(format!(
                "GpuCsr::update_values: matrix of {} rows / {} entries, uploaded {} / {}",
                a.n(),
                a.nnz(),
                self.n,
                self.upper_nnz
            )));
        }
        let full_ptr = a.full_row_ptr();
        self.vals
            .write(gpu, 0, &a.full_vals(&full_ptr, R::from_f64));
        Ok(())
    }

    /// GPU bytes of the matrix (row offsets, columns, values).
    pub fn bytes(&self) -> u64 {
        (self.n + 1) * 4 + self.nnz * 4 + self.nnz * size_of::<R>() as u64
    }

    /// Stored entries (both triangles).
    pub fn nnz(&self) -> u64 {
        self.nnz
    }

    /// Threads per row of the SpMV kernel.
    pub fn lanes(&self) -> u32 {
        self.lanes
    }

    fn matrix_bind(
        &self,
        gpu: &Gpu,
        k: &Kernel,
        params: &wgpu::Buffer,
        x: &wgpu::Buffer,
        y: &wgpu::Buffer,
    ) -> wgpu::BindGroup {
        self.binds.get(&[params, x, y], || {
            bind(
                gpu,
                k,
                params,
                &[
                    self.row_ptr.binding(),
                    self.cols.binding(),
                    self.vals.binding(),
                    x.as_entire_binding(),
                    y.as_entire_binding(),
                ],
            )
        })
    }
}

impl<R: GpuReal> GpuOperator<R> for GpuCsr<R> {
    fn dim(&self) -> u64 {
        self.n
    }

    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()> {
        check_len("GpuCsr::apply x", x, self.n)?;
        check_len("GpuCsr::apply y", y, self.n)?;
        let g = self.matrix_bind(cx.gpu(), &self.spmv, &self.params, x.buffer(), y.buffer());
        cx.dispatch_1d(&self.spmv, &[&g], self.n * u64::from(self.lanes));
        Ok(())
    }

    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()> {
        check_len("GpuCsr::diagonal", out, self.n)?;
        let g = bind(
            cx.gpu(),
            &self.diag,
            &self.diag_params,
            &[
                self.row_ptr.binding(),
                self.cols.binding(),
                self.vals.binding(),
                out.binding(),
            ],
        );
        cx.dispatch_1d(&self.diag, &[&g], self.n);
        Ok(())
    }

    fn block_diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<bool> {
        if !self.n.is_multiple_of(3) {
            return Ok(false);
        }
        check_len("GpuCsr::block_diagonal", out, 3 * self.n)?;
        let g = bind(
            cx.gpu(),
            &self.diag,
            &self.block_params,
            &[
                self.row_ptr.binding(),
                self.cols.binding(),
                self.vals.binding(),
                out.binding(),
            ],
        );
        cx.dispatch_1d(&self.diag, &[&g], self.n);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lanes_follow_the_row_length() {
        assert_eq!(lanes_for(1.0), 1);
        assert_eq!(lanes_for(7.0), 2);
        assert_eq!(lanes_for(27.0), 8);
        assert_eq!(lanes_for(81.0), 32);
        assert_eq!(lanes_for(1e6), 32);
    }
}
