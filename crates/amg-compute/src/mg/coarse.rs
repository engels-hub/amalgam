//! The per-cycle direct solve on the coarsest level, shared by `Gmg` and `Amg`.

use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use amg_jobs::gpu::{Gpu, GpuError, wgpu};

use crate::ComputeResult;
use crate::gpu::{ComputeCtx, GpuVec, count_buffer};
use crate::precision::GpuReal;
use crate::sparse::Cholesky;

/// Longest single wait for the coarse residual: bounds how late device loss is noticed.
const WAIT_SLICE: Duration = Duration::from_millis(5);

const PENDING: u8 = 0;
const MAPPED: u8 = 1;
const FAILED: u8 = 2;

/// The host side of the coarse solve: the readback buffer and the CPU vectors.
pub(super) struct CoarseExchange<R: GpuReal> {
    /// `MAP_READ` copy of the coarse right-hand side.
    staging: wgpu::Buffer,
    host: Vec<f64>,
    out: Vec<R>,
}

impl<R: GpuReal> CoarseExchange<R> {
    pub(super) fn new(gpu: &Gpu, label: &str, n: usize) -> Self {
        count_buffer();
        let staging = gpu.device().create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: ((n * size_of::<R>()) as u64).max(4).next_multiple_of(4),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        CoarseExchange {
            staging,
            host: vec![0.0; n],
            out: vec![R::from_f64(0.0); n],
        }
    }

    /// `x = A⁻¹ b` with the factor `chol` of `A`: submits the recorded work, waits for `b`,
    /// solves in f64 and writes `x`.
    pub(super) fn solve(
        &mut self,
        cx: &mut ComputeCtx,
        chol: &Cholesky,
        b: &GpuVec<R>,
        x: &GpuVec<R>,
    ) -> ComputeResult<()> {
        let n = self.host.len();
        if n == 0 {
            return Ok(());
        }
        let bytes = (n * size_of::<R>()) as u64;
        cx.copy_buffer(b.buffer(), 0, &self.staging, 0, bytes);
        cx.submit();
        let gpu = cx.gpu_arc();
        let flag = Arc::new(AtomicU8::new(PENDING));
        {
            // On a device lost since the last poll, mapping raises a validation error (a panic
            // in the default handler); the scope discards it and the poll below reports the loss.
            let _scope = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
            let done = Arc::clone(&flag);
            self.staging
                .map_async(wgpu::MapMode::Read, ..bytes, move |r| {
                    done.store(if r.is_ok() { MAPPED } else { FAILED }, Ordering::Release);
                });
        }
        let submission = cx.last_submission();
        loop {
            match flag.load(Ordering::Acquire) {
                MAPPED => break,
                FAILED => {
                    gpu.poll()?;
                    return Err(GpuError::Map(wgpu::BufferAsyncError).into());
                }
                _ => {}
            }
            gpu.poll()?;
            if flag.load(Ordering::Acquire) != PENDING {
                continue;
            }
            match gpu.device().poll(wgpu::PollType::Wait {
                submission_index: submission.clone(),
                timeout: Some(WAIT_SLICE),
            }) {
                Ok(_) | Err(wgpu::PollError::Timeout) => {}
                Err(e) => return Err(GpuError::Poll(e.to_string()).into()),
            }
        }
        {
            let view = self
                .staging
                .get_mapped_range(..bytes)
                .map_err(|_| GpuError::Map(wgpu::BufferAsyncError))?;
            let vals: &[R] = bytemuck::cast_slice(&view);
            for (h, v) in self.host.iter_mut().zip(vals) {
                *h = v.to_f64();
            }
        }
        self.staging.unmap();
        chol.solve_in_place(&mut self.host);
        for (o, &h) in self.out.iter_mut().zip(&self.host) {
            *o = R::from_f64(h);
        }
        x.write(&gpu, 0, &self.out);
        Ok(())
    }
}
