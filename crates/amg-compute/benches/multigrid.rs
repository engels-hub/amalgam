//! CMP-05 Done-when 2: MGPCG on 257³ nodes (16 974 593 DOF) — `Q1Poisson` with a
//! `testprob::simp_field` coefficient (contrast 1e3), the `x = 0` face fixed, unit load —
//! solved to a relative residual of 1e-6 by `pcg_gpu` with `Gmg` in < 2 s on the F32 path on the
//! default (DX12) device. On a device with `SHADER_F64` (Vulkan) the F64 path is timed too
//! (recorded, no bar). Not run in CI.
//!
//! Per path: setup (coefficient upload + `Gmg::build`: coarsening, Chebyshev λmax estimates,
//! coarse assembly and Cholesky), then `AMG_BENCH_RUNS` timed solves after a warm-up solve
//! (wall time from the `pcg_gpu` call to its return, `b` and the hierarchy on the GPU, `x`
//! zeroed), the per-iteration time, and the GPU busy time of one solve from the dispatch
//! timestamps (where the device has `TIMESTAMP_QUERY`).
//!
//! - `AMG_BENCH_NODES` (default 257): nodes per axis.
//! - `AMG_BENCH_CONTRAST` (default 1000): SIMP contrast.
//! - `AMG_BENCH_RUNS` (default 3): timed solves per path.
//! - `AMG_BENCH_COARSE` (default 1 000, the `GmgOpts` default): `GmgOpts::max_coarse_dofs`.
//! - `AMG_BENCH_REFINE_NODES=<n>` (off by default): also `solve_gpu` with the assembled f64
//!   matrix (`q1_poisson_csr`) to ‖r‖/‖b‖ ≤ 1e-8 on an `n³` grid, per path (input to S15 open
//!   question 8: F32 + refinement against F64). The CPU matrix of 257³ needs several GB, so
//!   use 129.
//! - `AMG_STRICT_TIMING=1`: assert the 2 s bar on the F32 path.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_compute::gpu::{ComputeCtx, DispatchSpan, GpuVec};
use amg_compute::grid::DenseGrid;
use amg_compute::iter::{
    GpuOperator, GpuPreconditioner, GpuSolveOpts, GpuSystem, PcgOpts, pcg_gpu, solve_gpu,
};
use amg_compute::mg::{Gmg, GmgOpts, Q1Poisson, q1_poisson_csr};
use amg_compute::precision::{GpuReal, Precision};
use amg_compute::prim::Primitives;
use amg_compute::testprob::simp_field;
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};

fn env_u64(name: &str, default: u64) -> u64 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Union of the dispatch intervals (GPU busy time).
fn busy(spans: &[DispatchSpan]) -> Duration {
    let mut iv: Vec<(Duration, Duration)> = spans.iter().map(|s| (s.start, s.end)).collect();
    iv.sort();
    let Some(&first) = iv.first() else {
        return Duration::ZERO;
    };
    let (mut total, mut cur) = (Duration::ZERO, first);
    for &(s, e) in &iv[1..] {
        if s <= cur.1 {
            cur.1 = cur.1.max(e);
        } else {
            total += cur.1 - cur.0;
            cur = (s, e);
        }
    }
    total + (cur.1 - cur.0)
}

struct PathResult {
    best: Duration,
}

fn run<R: GpuReal>(
    gpu: &Arc<Gpu>,
    coeff: &DenseGrid<f32>,
    fixed: &DenseGrid<u8>,
    b: &[f64],
    opts: &GmgOpts,
    runs: u64,
) -> PathResult {
    let job = JobCtx::detached();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench");
    let prim = Primitives::new(gpu).unwrap();
    // Warm the pipeline cache with a small hierarchy, so the setup time below is not compile time.
    {
        let small = DenseGrid::from_fn([8, 8, 8], |_| 1.0f32);
        let sfix = DenseGrid::from_fn([9, 9, 9], |p| u8::from(p[0] == 0));
        let a = Arc::new(Q1Poisson::<R>::new(gpu, [9, 9, 9], &small, &sfix).unwrap());
        let o = GmgOpts {
            max_coarse_dofs: 100,
            ..*opts
        };
        let m = Gmg::build(&mut cx, &prim, a.clone(), &o, &job).unwrap();
        let bv = GpuVec::from_slice(gpu, "b", &[R::from_f64(1.0); 729]).unwrap();
        let xv = GpuVec::<R>::zeroed(gpu, "x", 729).unwrap();
        pcg_gpu(
            &mut cx,
            &prim,
            a.as_ref(),
            &m,
            &bv,
            &xv,
            &PcgOpts::default(),
            &job,
        )
        .unwrap();
    }
    let t = Instant::now();
    let a = Arc::new(Q1Poisson::<R>::new(gpu, fixed.dims, coeff, fixed).unwrap());
    let upload = t.elapsed();
    let t = Instant::now();
    let m = Gmg::build(&mut cx, &prim, a.clone(), opts, &job).unwrap();
    cx.finish(&job).unwrap();
    let setup = t.elapsed();
    let bv = GpuVec::from_slice(
        gpu,
        "b",
        &b.iter().map(|&v| R::from_f64(v)).collect::<Vec<R>>(),
    )
    .unwrap();
    let xv = GpuVec::<R>::zeroed(gpu, "x", a.dim()).unwrap();
    let zeros = vec![R::from_f64(0.0); b.len()];
    let pcg = PcgOpts {
        rel_tol: 1e-6,
        max_iter: 500,
        check_every: 1,
    };
    eprintln!(
        "  {:?} path: levels {:?}, upload {upload:.2?}, Gmg::build {setup:.2?}",
        R::PRECISION,
        m.level_nodes()
    );
    let mut best = Duration::MAX;
    for i in 0..=runs {
        xv.write(gpu, 0, &zeros);
        cx.finish(&job).unwrap();
        let _ = cx.take_spans();
        let t = Instant::now();
        let s = pcg_gpu(&mut cx, &prim, a.as_ref(), &m, &bv, &xv, &pcg, &job).unwrap();
        let wall = t.elapsed();
        let gpu_busy = busy(&cx.take_spans());
        assert!(s.converged, "{s:?}");
        let label = if i == 0 { "warm-up" } else { "timed" };
        eprintln!(
            "    {label} solve: {} iterations, residual {:.2e}, {wall:.3?} ({:.1} ms/iteration), \
             GPU busy {gpu_busy:.3?}",
            s.iterations,
            s.rel_residual,
            wall.as_secs_f64() * 1e3 / f64::from(s.iterations.max(1))
        );
        if i > 0 {
            best = best.min(wall);
        }
    }
    eprintln!(
        "  {:?} path: best solve {best:.3?}; setup + best solve {:.3?}",
        R::PRECISION,
        upload + setup + best
    );
    PathResult { best }
}

/// `solve_gpu` to 1e-8 with refinement over the assembled f64 matrix, on `precision`'s path.
fn refine_solve(gpu: &Arc<Gpu>, n: u32, contrast: f32, precision: Precision, opts: &GmgOpts) {
    let job = JobCtx::detached();
    let coeff = DenseGrid {
        dims: [n - 1; 3],
        data: simp_field(n - 1, contrast, 1),
    };
    let fixed = DenseGrid::from_fn([n; 3], |p| u8::from(p[0] == 0));
    let b: Vec<f64> = fixed.data.iter().map(|&f| f64::from(1 - f)).collect();
    let csr = q1_poisson_csr(&coeff, &fixed, 1.0).unwrap();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench refine");
    let prim = Primitives::new(gpu).unwrap();
    let t = Instant::now();
    fn parts<R: GpuReal>(
        gpu: &Arc<Gpu>,
        cx: &mut ComputeCtx,
        prim: &Primitives,
        coeff: &DenseGrid<f32>,
        fixed: &DenseGrid<u8>,
        opts: &GmgOpts,
    ) -> (Arc<dyn GpuOperator<R>>, Arc<dyn GpuPreconditioner<R>>) {
        let job = JobCtx::detached();
        let a = Arc::new(Q1Poisson::<R>::new(gpu, fixed.dims, coeff, fixed).unwrap());
        let m = Arc::new(Gmg::build(cx, prim, a.clone(), opts, &job).unwrap());
        (a, m)
    }
    let sys = match precision {
        Precision::F32 => {
            let (a, m) = parts::<f32>(gpu, &mut cx, &prim, &coeff, &fixed, opts);
            GpuSystem::F32 { a, m }
        }
        Precision::F64 => {
            let (a, m) = parts::<f64>(gpu, &mut cx, &prim, &coeff, &fixed, opts);
            GpuSystem::F64 { a, m }
        }
    };
    let setup = t.elapsed();
    let sopts = GpuSolveOpts {
        pcg: PcgOpts {
            check_every: 1,
            ..PcgOpts::default()
        },
        ..GpuSolveOpts::default()
    };
    for label in ["warm-up", "timed"] {
        let mut x = vec![0.0; b.len()];
        let t = Instant::now();
        let s = solve_gpu(&mut cx, &prim, &sys, Some(&csr), &b, &mut x, &sopts, &job).unwrap();
        eprintln!(
            "  {label} solve_gpu {n}³ {:?} path to 1e-8: {} outer, {} inner iterations, residual {:.2e}, {:.3?} (+ setup {setup:.2?})",
            s.precision,
            s.outer,
            s.inner_iterations,
            s.rel_residual,
            t.elapsed()
        );
    }
}

fn main() {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let n = env_u64("AMG_BENCH_NODES", 257) as u32;
    let contrast = env_u64("AMG_BENCH_CONTRAST", 1000) as f32;
    let runs = env_u64("AMG_BENCH_RUNS", 3);
    let opts = GmgOpts {
        max_coarse_dofs: env_u64("AMG_BENCH_COARSE", 1_000),
        ..GmgOpts::default()
    };
    let t = Instant::now();
    let coeff = DenseGrid {
        dims: [n - 1; 3],
        data: simp_field(n - 1, contrast, 1),
    };
    let fixed = DenseGrid::from_fn([n; 3], |p| u8::from(p[0] == 0));
    let b: Vec<f64> = fixed.data.iter().map(|&f| f64::from(1 - f)).collect();
    eprintln!(
        "Q1Poisson {n}³ nodes ({} DOF), simp_field contrast {contrast:e}, x = 0 fixed; problem in {:.2?}",
        b.len(),
        t.elapsed()
    );
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).unwrap();
    let has_f64 = gpu.has(wgpu::Features::SHADER_F64);
    eprintln!(
        "adapter: {} ({:?}, driver {}), SHADER_F64 {has_f64}, TIMESTAMP_QUERY {}",
        gpu.info().name,
        gpu.info().backend,
        gpu.info().driver_info,
        gpu.has(wgpu::Features::TIMESTAMP_QUERY)
    );
    let f32_path = run::<f32>(&gpu, &coeff, &fixed, &b, &opts, runs);
    if has_f64 {
        run::<f64>(&gpu, &coeff, &fixed, &b, &opts, runs);
    }
    if let Some(rn) = std::env::var("AMG_BENCH_REFINE_NODES")
        .ok()
        .and_then(|v| v.parse::<u32>().ok())
    {
        refine_solve(&gpu, rn, contrast, Precision::F32, &opts);
        if has_f64 {
            refine_solve(&gpu, rn, contrast, Precision::F64, &opts);
        }
    }
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(
            f32_path.best < Duration::from_secs(2),
            "257³ MGPCG solve {:.3?} (bar 2 s)",
            f32_path.best
        );
    }
}
