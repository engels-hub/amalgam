//! CMP-08 Done-when 3: GPU PCG throughput on `q1_elasticity(70, Clamped)` (1 029 000 DOF) with
//! `BlockJacobi3`: ≥ 250 iterations/s on the F32 path on the default (DX12) device, GPU idle
//! ≤ 10 % (from per-dispatch timestamps). On a device with `SHADER_F64` (Vulkan) the F64 path's
//! iterations/s and both paths' `solve_gpu` times are recorded too (no bar). Not run in CI.
//!
//! Per path: upload and setup times, then `ITERS` PCG iterations (`rel_tol` 0, so exactly
//! `max_iter`) after a warm-up run; wall time from the call to its return (including the final
//! readback). GPU idle share = 1 − (union of dispatch intervals) / (first start .. last end)
//! over the timed run: every gap between dispatches counts, so it bounds the idle time between
//! submissions from above. Then `solve_gpu` to ‖r‖/‖b‖ ≤ 1e-8 (f64 CPU residual).
//!
//! - `AMG_BENCH_NODES` (default 70): grid size.
//! - `AMG_BENCH_ITERS` (default 500): timed iterations.
//! - `AMG_BENCH_SOLVE=0`: skip the `solve_gpu` runs.
//! - `AMG_STRICT_TIMING=1`: assert the 250 it/s and 10 % bars on the F32 path.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_compute::gpu::{ComputeCtx, DispatchSpan, GpuVec};
use amg_compute::iter::{
    BlockJacobi3, GpuCsr, GpuOperator, GpuSolveOpts, GpuSystem, PcgOpts, pcg_gpu, solve_gpu,
};
use amg_compute::precision::{GpuReal, Precision};
use amg_compute::prim::Primitives;
use amg_compute::sparse::SymCsr;
use amg_compute::testprob::{Support, q1_elasticity};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};

fn env_u32(name: &str, default: u32) -> u32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// `(idle share, busy, span)` of a run's dispatches.
fn idle_share(spans: &[DispatchSpan]) -> (f64, Duration, Duration) {
    let mut iv: Vec<(Duration, Duration)> = spans.iter().map(|s| (s.start, s.end)).collect();
    iv.sort();
    let Some(first) = iv.first().map(|i| i.0) else {
        return (0.0, Duration::ZERO, Duration::ZERO);
    };
    let last = iv.iter().map(|i| i.1).max().unwrap();
    let (mut busy, mut cur) = (Duration::ZERO, iv[0]);
    for &(s, e) in &iv[1..] {
        if s <= cur.1 {
            cur.1 = cur.1.max(e);
        } else {
            busy += cur.1 - cur.0;
            cur = (s, e);
        }
    }
    busy += cur.1 - cur.0;
    let span = last - first;
    (1.0 - busy.as_secs_f64() / span.as_secs_f64(), busy, span)
}

struct PathResult {
    its_per_s: f64,
    idle: f64,
}

fn throughput<R: GpuReal>(gpu: &Arc<Gpu>, k: &SymCsr, f: &[f64], iters: u32) -> PathResult {
    let job = JobCtx::detached();
    let t = Instant::now();
    let a = GpuCsr::<R>::upload(gpu, k).unwrap();
    let upload = t.elapsed();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench");
    let prim = Primitives::new(gpu).unwrap();
    let t = Instant::now();
    let m = BlockJacobi3::<R>::new(&mut cx, &a).unwrap();
    cx.finish(&job).unwrap();
    let setup = t.elapsed();
    let b: Vec<R> = f.iter().map(|&v| R::from_f64(v)).collect();
    let bv = GpuVec::from_slice(gpu, "b", &b).unwrap();
    let xv = GpuVec::<R>::zeroed(gpu, "x", a.dim()).unwrap();
    let opts = PcgOpts {
        rel_tol: 0.0,
        max_iter: iters,
        ..PcgOpts::default()
    };
    // Warm-up (pipelines, bind groups, clocks).
    let warm = PcgOpts {
        max_iter: 50,
        ..opts
    };
    pcg_gpu(&mut cx, &prim, &a, &m, &bv, &xv, &warm, &job).unwrap();
    cx.finish(&job).unwrap();
    cx.take_spans();
    let t = Instant::now();
    let s = pcg_gpu(&mut cx, &prim, &a, &m, &bv, &xv, &opts, &job).unwrap();
    let wall = t.elapsed();
    cx.finish(&job).unwrap();
    let spans = cx.take_spans();
    let (idle, busy, span) = idle_share(&spans);
    let its_per_s = f64::from(s.iterations) / wall.as_secs_f64();
    let per_label = |label: &str| {
        spans
            .iter()
            .filter(|s| s.label == label)
            .map(|s| s.end - s.start)
            .sum::<Duration>()
            / s.iterations.max(1)
    };
    eprintln!(
        "{:?} path on {} ({:?}): {} DOF, {} nnz (full), {} lanes, {:.0} MB on the GPU; upload {upload:.2?}, \
         block Jacobi setup {setup:.2?}",
        R::PRECISION,
        gpu.info().name,
        gpu.info().backend,
        a.dim(),
        a.nnz(),
        a.lanes(),
        a.bytes() as f64 / 1e6,
    );
    eprintln!(
        "  {} iterations in {wall:.3?}: {its_per_s:.1} iterations/s; GPU busy {busy:.3?} of {span:.3?} \
         ({} dispatches): idle {:.2} %; per iteration SpMV {:?}, block Jacobi {:?}",
        s.iterations,
        spans.len(),
        100.0 * idle,
        per_label("csr spmv"),
        per_label("block apply"),
    );
    PathResult { its_per_s, idle }
}

fn solve(gpu: &Arc<Gpu>, k: &SymCsr, f: &[f64], precision: Precision) {
    let job = JobCtx::detached();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench solve");
    let prim = Primitives::new(gpu).unwrap();
    let t = Instant::now();
    let sys = match precision {
        Precision::F32 => {
            let a = Arc::new(GpuCsr::<f32>::upload(gpu, k).unwrap());
            let m = Arc::new(BlockJacobi3::new(&mut cx, a.as_ref()).unwrap());
            GpuSystem::F32 { a, m }
        }
        Precision::F64 => {
            let a = Arc::new(GpuCsr::<f64>::upload(gpu, k).unwrap());
            let m = Arc::new(BlockJacobi3::new(&mut cx, a.as_ref()).unwrap());
            GpuSystem::F64 { a, m }
        }
    };
    let setup = t.elapsed();
    let mut x = vec![0.0; f.len()];
    let t = Instant::now();
    let s = solve_gpu(
        &mut cx,
        &prim,
        &sys,
        Some(k),
        f,
        &mut x,
        &GpuSolveOpts::default(),
        &job,
    )
    .unwrap();
    let time = t.elapsed();
    eprintln!(
        "  solve_gpu {:?} path: {} outer, {} inner iterations, residual {:.3e}, {time:.2?} \
         (+ upload and setup {setup:.2?}), converged {}",
        s.precision, s.outer, s.inner_iterations, s.rel_residual, s.converged
    );
}

fn main() {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let nodes = env_u32("AMG_BENCH_NODES", 70);
    let iters = env_u32("AMG_BENCH_ITERS", 500);
    let t = Instant::now();
    let (k, mass, f) = q1_elasticity(nodes, Support::Clamped, 0.3);
    drop(mass);
    eprintln!(
        "q1_elasticity({nodes}, Clamped): {} DOF, {} stored entries, assembled in {:.2?}",
        k.n(),
        k.nnz(),
        t.elapsed()
    );
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).unwrap();
    let has_f64 = gpu.has(wgpu::Features::SHADER_F64);
    eprintln!(
        "adapter: {} ({:?}, driver {}), SHADER_F64 {has_f64}",
        gpu.info().name,
        gpu.info().backend,
        gpu.info().driver_info
    );
    let f32_path = throughput::<f32>(&gpu, &k, &f, iters);
    if has_f64 {
        throughput::<f64>(&gpu, &k, &f, iters);
    }
    if std::env::var("AMG_BENCH_SOLVE").as_deref() != Ok("0") {
        solve(&gpu, &k, &f, Precision::F32);
        if has_f64 {
            solve(&gpu, &k, &f, Precision::F64);
        }
    }
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(
            f32_path.its_per_s >= 250.0,
            "{:.1} iterations/s (bar 250)",
            f32_path.its_per_s
        );
        assert!(
            f32_path.idle <= 0.10,
            "GPU idle {:.1} % (bar 10 %)",
            100.0 * f32_path.idle
        );
    }
}
