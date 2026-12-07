//! CMP-11 Done-when 1–3: smoothed-aggregation AMG on `testprob::unstructured_elasticity` (Q1
//! elasticity, randomly moved nodes, random numbering), solved to a relative residual of 1e-6 by
//! `pcg_gpu`. Not run in CI.
//!
//! Per size: the CPU setup (`AmgHierarchy::build`: wall time, best and worst of
//! `AMG_BENCH_RUNS`) and the memory the hierarchy holds, then on the F32 path (and on the
//! F64 path where the device has `SHADER_F64`) the upload (`GpuCsr::upload` + `Amg::new`), the
//! iterations and the best solve time. The same system with `BlockJacobi3` and, on the
//! undistorted grid of `AMG_BENCH_GMG` nodes, geometric multigrid (`Gmg`) against AMG on the
//! distorted grid of that size are printed beside them. The first matrix upload and `Amg::new` of a
//! run include the shader compilation.
//!
//! - `AMG_BENCH_NODES` (default `35,70`: 128 625 and 1 029 000 DOF): nodes per axis, comma
//!   separated.
//! - `AMG_BENCH_GMG` (default `33,65`; `0` = off): nodes per axis of the `Gmg` comparison
//!   (2^k + 1).
//! - `AMG_BENCH_BRACKET` (default `16,32`; `0` = off): cells per unit of `testprob::tet4_bracket`
//!   (TET4 elasticity on a thin-walled bracket), AMG against `BlockJacobi3`.
//! - `AMG_BENCH_JITTER` (default 0.2): node movement in units of the grid spacing.
//! - `AMG_BENCH_STRENGTH`, `AMG_BENCH_COARSE`: `AmgOpts::{strength, max_coarse_dofs}` (defaults:
//!   those of `AmgOpts`).
//! - `AMG_BENCH_RUNS` (default 3): setups and timed solves.
//! - `AMG_STRICT_TIMING=1`: assert the 5 s setup bar at the largest size and the 1.5× iteration
//!   growth from the first to the last size.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

#[path = "../tests/common/elasticity_grid.rs"]
mod elasticity_grid;

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_compute::gpu::{ComputeCtx, GpuVec};
use amg_compute::iter::{BlockJacobi3, GpuCsr, GpuOperator, GpuPreconditioner, PcgOpts, pcg_gpu};
use amg_compute::mg::{Amg, AmgHierarchy, AmgOpts, Gmg, GmgOpts, NearNullSpace};
use amg_compute::precision::GpuReal;
use amg_compute::prim::Primitives;
use amg_compute::testprob::{UnstructuredElasticity, tet4_bracket, unstructured_elasticity};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};
use elasticity_grid::ElasticityGrid;

const SEED: u64 = 1;

fn env<T: std::str::FromStr>(name: &str, default: T) -> T {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn sizes(name: &str, default: &str) -> Vec<u32> {
    std::env::var(name)
        .unwrap_or_else(|_| default.to_owned())
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .filter(|&v| v > 1)
        .collect()
}

/// Iterations and best wall time of `runs` solves after a warm-up.
fn solve<R: GpuReal>(
    cx: &mut ComputeCtx,
    prim: &Primitives,
    a: &dyn GpuOperator<R>,
    m: &dyn GpuPreconditioner<R>,
    b: &[f64],
    check_every: u32,
    runs: u32,
) -> (u32, Duration) {
    let job = JobCtx::detached();
    let gpu = cx.gpu_arc();
    let to_r = |v: &[f64]| v.iter().map(|&x| R::from_f64(x)).collect::<Vec<R>>();
    let bv = GpuVec::from_slice(&gpu, "b", &to_r(b)).unwrap();
    let xv = GpuVec::<R>::zeroed(&gpu, "x", a.dim()).unwrap();
    let zeros = to_r(&vec![0.0; b.len()]);
    let opts = PcgOpts {
        check_every,
        ..PcgOpts::default()
    };
    let (mut best, mut iterations) = (Duration::MAX, 0);
    for i in 0..=runs {
        xv.write(&gpu, 0, &zeros);
        cx.finish(&job).unwrap();
        let t = Instant::now();
        let s = pcg_gpu(cx, prim, a, m, &bv, &xv, &opts, &job).unwrap();
        if i > 0 {
            best = best.min(t.elapsed());
        }
        assert!(s.converged, "{} iterations", s.iterations);
        iterations = s.iterations;
    }
    (iterations, best)
}

/// AMG and block-Jacobi solves of `u` in precision `R`; returns the AMG iterations.
fn run<R: GpuReal>(
    gpu: &Arc<Gpu>,
    u: &UnstructuredElasticity,
    h: &AmgHierarchy,
    runs: u32,
    jacobi: bool,
) -> u32 {
    let job = JobCtx::detached();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench");
    let prim = Primitives::new(gpu).unwrap();
    let t = Instant::now();
    let a = Arc::new(GpuCsr::<R>::upload(gpu, &u.k).unwrap());
    let upload = t.elapsed();
    let t = Instant::now();
    let m = Amg::new(&mut cx, a.clone(), h, &job).unwrap();
    cx.finish(&job).unwrap();
    let levels = t.elapsed();
    let (its, best) = solve(&mut cx, &prim, a.as_ref(), &m, &u.f, 1, runs);
    eprintln!(
        "  {:?} path: matrix upload {upload:.2?}, Amg::new {levels:.2?}; {its} iterations, \
         best solve {best:.3?} ({:.1} ms/iteration)",
        R::PRECISION,
        best.as_secs_f64() * 1e3 / f64::from(its.max(1))
    );
    if jacobi {
        let j = BlockJacobi3::new(&mut cx, a.as_ref()).unwrap();
        let (its, best) = solve(&mut cx, &prim, a.as_ref(), &j, &u.f, 8, runs);
        eprintln!("    BlockJacobi3: {its} iterations, best solve {best:.3?}");
    }
    its
}

fn run_gmg<R: GpuReal>(gpu: &Arc<Gpu>, m: u32, runs: u32) {
    let job = JobCtx::detached();
    let mut cx = ComputeCtx::new(gpu.clone(), "bench gmg");
    let prim = Primitives::new(gpu).unwrap();
    let (op, f) = ElasticityGrid::<R>::new(&cx, m).unwrap();
    let a = Arc::new(op);
    let g = Gmg::build(&mut cx, &prim, a.clone(), &GmgOpts::default(), &job).unwrap();
    let (its, best) = solve(&mut cx, &prim, a.as_ref(), &g, &f, 1, runs);
    eprintln!(
        "  {:?} path, Gmg on the undistorted grid: {its} iterations, best solve {best:.3?}",
        R::PRECISION
    );
}

/// The best CPU setup time of `runs`, and the hierarchy.
fn setup(u: &UnstructuredElasticity, opts: &AmgOpts, runs: u32) -> (Duration, AmgHierarchy) {
    let job = JobCtx::detached();
    let before = memory_stats::memory_stats().map_or(0, |s| s.physical_mem);
    let mut times = Vec::new();
    let mut last = None;
    for _ in 0..runs.max(1) {
        drop(last.take());
        let t = Instant::now();
        let h =
            AmgHierarchy::build(&u.k, 3, NearNullSpace::RigidBody(&u.coords), opts, &job).unwrap();
        times.push(t.elapsed());
        last = Some(h);
    }
    let held = memory_stats::memory_stats()
        .map_or(0, |s| s.physical_mem)
        .saturating_sub(before);
    times.sort();
    let h = last.unwrap();
    eprintln!(
        "  CPU setup {:.2?} (worst {:.2?}), levels {:?}, operator complexity {:.3}, {} MB held",
        times[0],
        times[times.len() - 1],
        h.level_dofs(),
        h.operator_complexity(),
        held >> 20
    );
    (times[0], h)
}

fn main() {
    let runs = env("AMG_BENCH_RUNS", 3u32);
    let jitter = env("AMG_BENCH_JITTER", 0.2);
    let d = AmgOpts::default();
    let opts = AmgOpts {
        strength: env("AMG_BENCH_STRENGTH", d.strength),
        max_coarse_dofs: env("AMG_BENCH_COARSE", d.max_coarse_dofs),
        ..d
    };
    let gpu = if amg_testkit::gpu_available() {
        let gpu = Gpu::new_blocking(&GpuConfig::from_env()).unwrap();
        eprintln!(
            "adapter: {} ({:?}, driver {})",
            gpu.info().name,
            gpu.info().backend,
            gpu.info().driver_info
        );
        Some(gpu)
    } else {
        eprintln!("no GPU adapter: CPU setup only");
        None
    };
    let has_f64 = gpu
        .as_ref()
        .is_some_and(|g| g.has(wgpu::Features::SHADER_F64));
    let mut its = Vec::new();
    let mut last_setup = Duration::ZERO;
    let main_sizes = sizes("AMG_BENCH_NODES", "35,70");
    let gmg_sizes = sizes("AMG_BENCH_GMG", "33,65");
    for (m, compare) in main_sizes
        .iter()
        .map(|&m| (m, false))
        .chain(gmg_sizes.iter().map(|&m| (m, true)))
    {
        let u = unstructured_elasticity(m, 0.3, jitter, SEED);
        eprintln!("{m}³ nodes ({} DOF), jitter {jitter}", u.k.n());
        let (t, h) = setup(&u, &opts, if compare { 1 } else { runs });
        if let Some(gpu) = &gpu {
            let i = run::<f32>(gpu, &u, &h, runs, !compare);
            let mut pair = vec![i];
            if has_f64 {
                pair.push(run::<f64>(gpu, &u, &h, runs, !compare));
            }
            if !compare {
                its.push(pair);
            }
        }
        if !compare {
            last_setup = t;
        }
        drop((u, h));
        if let (Some(gpu), true) = (&gpu, compare) {
            run_gmg::<f32>(gpu, m, runs);
            if has_f64 {
                run_gmg::<f64>(gpu, m, runs);
            }
        }
    }
    for s in sizes("AMG_BENCH_BRACKET", "16,32") {
        let u = tet4_bracket(s, 0.3, 0.1, SEED);
        eprintln!("TET4 bracket, {s} cells per unit ({} DOF)", u.k.n());
        let (_, h) = setup(&u, &opts, runs);
        if let Some(gpu) = &gpu {
            run::<f32>(gpu, &u, &h, runs, true);
            if has_f64 {
                run::<f64>(gpu, &u, &h, runs, true);
            }
        }
    }
    if env("AMG_STRICT_TIMING", 0u32) == 1 {
        assert!(
            last_setup < Duration::from_secs(5),
            "CPU setup {last_setup:.2?} (bar 5 s at 1 M DOF)"
        );
        if let [first, .., last] = &its[..] {
            for (a, b) in first.iter().zip(last) {
                assert!(
                    f64::from(*b) <= 1.5 * f64::from(*a),
                    "iterations grow from {a} to {b} (bar 1.5×)"
                );
            }
        }
    }
}
