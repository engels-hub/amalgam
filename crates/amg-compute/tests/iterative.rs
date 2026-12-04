//! CMP-08 iterative-solver tests. GPU tests are named `*gpu*` (nextest test-group `gpu`,
//! serial) and run once per precision through `common` (the f64 skip/require rule): the f32
//! case is the F32 path, the f64 case the F64 path (f64 gate). Under
//! `AMG_WGPU_BACKEND=vulkan` the f32 case is the `ForceF32` path on an f64 device.
//!
//! Large cases (Done-when 2 at 499 k and 1 M DOF) are `#[ignore]`: run them in release with
//! `--run-ignored only` (see the S15 Refinement log).

#![cfg(feature = "gpu")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(clippy::float_cmp, reason = "bit-identity checks are the point")]

#[macro_use]
mod common;

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering as AtomicOrdering};
use std::time::{Duration, Instant};

use amg_compute::gpu::{ComputeCtx, GpuVec};
use amg_compute::iter::{
    BlockJacobi3, Chebyshev, ChebyshevOpts, CpuBlockJacobi3, CpuJacobi, CpuPreconditioner, GpuCsr,
    GpuOperator, GpuPreconditioner, GpuSolveOpts, GpuSystem, Jacobi, LinearOperator, PcgOpts,
    SolveStats, pcg_cpu, pcg_gpu, solve_gpu,
};
use amg_compute::precision::{GpuReal, Precision, PrecisionPolicy, device_precision};
use amg_compute::prim::Primitives;
use amg_compute::sparse::{Cholesky, FactorOpts, SymCsr, SymbolicFactor};
use amg_compute::testprob::{Support, grid_coords, q1_elasticity, q1_poisson};
use amg_compute::{ComputeError, ComputeResult};
use amg_jobs::gpu::{Gpu, GpuError, wgpu};
use amg_jobs::{CancelToken, JobCtx};
use faer::{Mat, Side};

fn job() -> JobCtx {
    JobCtx::detached()
}

fn is_software(gpu: &Gpu) -> bool {
    gpu.info().device_type == wgpu::DeviceType::Cpu
}

fn strict_timing() -> bool {
    std::env::var_os("AMG_STRICT_TIMING").is_some()
}

fn to_r<R: GpuReal>(v: &[f64]) -> Vec<R> {
    v.iter().map(|&e| R::from_f64(e)).collect()
}

fn read<R: GpuReal>(gpu: &Gpu, v: &GpuVec<R>) -> Vec<f64> {
    v.read(gpu)
        .wait()
        .unwrap()
        .into_iter()
        .map(GpuReal::to_f64)
        .collect()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// `‖b − A·x‖ / ‖b‖` in f64.
fn rel_residual(a: &SymCsr, b: &[f64], x: &[f64]) -> f64 {
    let mut ax = vec![0.0; b.len()];
    a.spmv(x, &mut ax);
    let r: f64 = ax.iter().zip(b).map(|(p, q)| (q - p).powi(2)).sum();
    (r / dot(b, b)).sqrt()
}

/// `‖x − x_ref‖_A / ‖x_ref‖_A`.
fn energy_error(a: &SymCsr, x: &[f64], x_ref: &[f64]) -> f64 {
    let e: Vec<f64> = x.iter().zip(x_ref).map(|(p, q)| p - q).collect();
    let mut ae = vec![0.0; e.len()];
    a.spmv(&e, &mut ae);
    let mut ax = vec![0.0; e.len()];
    a.spmv(x_ref, &mut ax);
    (dot(&e, &ae) / dot(x_ref, &ax)).sqrt()
}

fn cholesky_solution(a: &SymCsr, b: &[f64], nodes: u32, dofs: usize) -> Vec<f64> {
    let opts = FactorOpts::for_mesh(&grid_coords(nodes, 1), dofs);
    let sym = SymbolicFactor::analyze(a, &opts).unwrap();
    let chol = Cholesky::factor(&sym, a, &job()).unwrap();
    let mut x = b.to_vec();
    chol.solve_in_place(&mut x);
    x
}

struct Setup<R: GpuReal> {
    cx: ComputeCtx,
    prim: Primitives,
    a: Arc<GpuCsr<R>>,
}

fn setup<R: GpuReal>(gpu: &Arc<Gpu>, a: &SymCsr) -> Setup<R> {
    Setup {
        cx: ComputeCtx::new(gpu.clone(), "iterative test"),
        prim: Primitives::new(gpu).unwrap(),
        a: Arc::new(GpuCsr::<R>::upload(gpu, a).unwrap()),
    }
}

/// `pcg_gpu` from `x = 0`; returns the stats and the solution in f64.
fn gpu_pcg<R: GpuReal>(
    s: &mut Setup<R>,
    m: &dyn GpuPreconditioner<R>,
    b: &[f64],
    opts: &PcgOpts,
) -> (SolveStats, Vec<f64>) {
    let gpu = s.cx.gpu_arc();
    let bv = GpuVec::from_slice(&gpu, "b", &to_r::<R>(b)).unwrap();
    let xv = GpuVec::<R>::zeroed(&gpu, "x", b.len() as u64).unwrap();
    let stats = pcg_gpu(&mut s.cx, &s.prim, s.a.as_ref(), m, &bv, &xv, opts, &job()).unwrap();
    s.cx.submit();
    (stats, read(&gpu, &xv))
}

fn cpu_pcg(
    a: &SymCsr,
    m: &dyn CpuPreconditioner,
    b: &[f64],
    opts: &PcgOpts,
) -> (SolveStats, Vec<f64>) {
    let mut x = vec![0.0; b.len()];
    let s = pcg_cpu(a, m, b, &mut x, opts, &job()).unwrap();
    (s, x)
}

// ───────────── kernels against the CPU ─────────────

/// `GpuCsr` SpMV, diagonal, block diagonal and `update_values` against `SymCsr`.
fn csr_matches_cpu<R: GpuReal>(gpu: Arc<Gpu>) {
    let eps = if R::PRECISION == Precision::F64 {
        1e-13
    } else {
        2e-6
    };
    for (a, label) in [
        (q1_poisson(9, None).0, "poisson"),
        (q1_elasticity(5, Support::Clamped, 0.3).0, "elasticity"),
    ] {
        let mut s = setup::<R>(&gpu, &a);
        let n = a.n();
        let x: Vec<f64> = (0..n)
            .map(|i| ((i * 7919) % 101) as f64 / 50.0 - 1.0)
            .collect();
        let xv = GpuVec::from_slice(&gpu, "x", &to_r::<R>(&x)).unwrap();
        let yv = GpuVec::<R>::zeroed(&gpu, "y", n as u64).unwrap();
        let dv = GpuVec::<R>::zeroed(&gpu, "d", n as u64).unwrap();
        let bv = GpuVec::<R>::zeroed(&gpu, "blocks", 3 * n as u64).unwrap();
        s.a.apply(&mut s.cx, &xv, &yv).unwrap();
        s.a.diagonal(&mut s.cx, &dv).unwrap();
        let has_blocks = s.a.block_diagonal(&mut s.cx, &bv).unwrap();
        s.cx.finish(&job()).unwrap();
        let mut y = vec![0.0; n];
        a.spmv(&x, &mut y);
        let scale = y.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let got = read(&gpu, &yv);
        let err = got
            .iter()
            .zip(&y)
            .fold(0.0f64, |m, (p, q)| m.max((p - q).abs()));
        assert!(
            err <= eps * scale * 10.0,
            "{label}: spmv error {err} (scale {scale})"
        );
        let diag = read(&gpu, &dv);
        for (g, c) in diag.iter().zip(a.diagonal()) {
            assert_eq!(*g, R::from_f64(c).to_f64(), "{label}: diagonal");
        }
        assert_eq!(has_blocks, n % 3 == 0, "{label}");
        if has_blocks {
            let blocks = read(&gpu, &bv);
            for p in 0..n / 3 {
                for r in 0..3 {
                    for c in 0..3 {
                        let want = R::from_f64(a.get(3 * p + r, 3 * p + c)).to_f64();
                        assert_eq!(blocks[9 * p + 3 * r + c], want, "{label}: block {p}");
                    }
                }
            }
        }
        // New values on the same pattern.
        let mut a2 = a.clone();
        a2.vals_mut().iter_mut().for_each(|v| *v *= 2.0);
        s.a.update_values(&gpu, &a2).unwrap();
        s.a.apply(&mut s.cx, &xv, &yv).unwrap();
        s.cx.finish(&job()).unwrap();
        let got2 = read(&gpu, &yv);
        let err = got2
            .iter()
            .zip(&y)
            .fold(0.0f64, |m, (p, q)| m.max((p - 2.0 * q).abs()));
        assert!(
            err <= eps * scale * 20.0,
            "{label}: update_values error {err}"
        );
        let (other, _) = q1_poisson(4, None);
        assert!(matches!(
            s.a.update_values(&gpu, &other),
            Err(ComputeError::Shape(_))
        ));
        assert!(s.a.bytes() > 0 && s.a.nnz() == (2 * a.nnz() - n) as u64);
    }
}

/// `Jacobi` and `BlockJacobi3` against `CpuJacobi` and `CpuBlockJacobi3`.
fn preconditioners_match_cpu<R: GpuReal>(gpu: Arc<Gpu>) {
    let tol = if R::PRECISION == Precision::F64 {
        1e-11
    } else {
        1e-4
    };
    let (a, _, _) = q1_elasticity(6, Support::Clamped, 0.3);
    let mut s = setup::<R>(&gpu, &a);
    let n = a.n();
    let r: Vec<f64> = (0..n).map(|i| ((i * 31) % 17) as f64 - 8.0).collect();
    let rv = GpuVec::from_slice(&gpu, "r", &to_r::<R>(&r)).unwrap();
    let zv = GpuVec::<R>::zeroed(&gpu, "z", n as u64).unwrap();
    let jac = Jacobi::<R>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let blk = BlockJacobi3::<R>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let cpu_j = CpuJacobi::new(&a);
    let cpu_b = CpuBlockJacobi3::new(&a).unwrap();
    for (m, c, label) in [
        (
            &jac as &dyn GpuPreconditioner<R>,
            &cpu_j as &dyn CpuPreconditioner,
            "jacobi",
        ),
        (&blk, &cpu_b, "block jacobi"),
    ] {
        m.apply(&mut s.cx, &rv, &zv).unwrap();
        s.cx.finish(&job()).unwrap();
        let got = read(&gpu, &zv);
        let mut want = vec![0.0; n];
        c.apply(&r, &mut want);
        let scale = want.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let err = got
            .iter()
            .zip(&want)
            .fold(0.0f64, |m, (p, q)| m.max((p - q).abs()));
        assert!(err <= tol * scale, "{label}: error {err} (scale {scale})");
    }
    // Not 3 DOFs per node.
    let (p, _) = q1_poisson(5, None);
    let mut s = setup::<R>(&gpu, &p);
    assert!(matches!(
        BlockJacobi3::<R>::new(&mut s.cx, s.a.as_ref()),
        Err(ComputeError::Shape(_))
    ));
}

gpu_test_per_precision!(csr_matches_cpu, preconditioners_match_cpu);

// ───────────── Done-when 1: CPU / GPU iteration parity ─────────────

fn parity<R: GpuReal>(gpu: &Arc<Gpu>, a: &SymCsr, b: &[f64], block: bool, label: &str) {
    let opts = PcgOpts {
        rel_tol: 1e-5,
        ..PcgOpts::default()
    };
    let t = Instant::now();
    let (cpu, x_cpu) = if block {
        cpu_pcg(a, &CpuBlockJacobi3::new(a).unwrap(), b, &opts)
    } else {
        cpu_pcg(a, &CpuJacobi::new(a), b, &opts)
    };
    let cpu_time = t.elapsed();
    let mut s = setup::<R>(gpu, a);
    let m: Box<dyn GpuPreconditioner<R>> = if block {
        Box::new(BlockJacobi3::<R>::new(&mut s.cx, s.a.as_ref()).unwrap())
    } else {
        Box::new(Jacobi::<R>::new(&mut s.cx, s.a.as_ref()).unwrap())
    };
    let t = Instant::now();
    let (g, x_gpu) = gpu_pcg(&mut s, m.as_ref(), b, &opts);
    let gpu_time = t.elapsed();
    let diff =
        (f64::from(g.iterations) - f64::from(cpu.iterations)).abs() / f64::from(cpu.iterations);
    eprintln!(
        "{label} ({} DOF, {:?}): CPU {} iterations ({cpu_time:.2?}), GPU {} iterations ({gpu_time:.2?}), \
         difference {:.2} %, GPU residual {:.3e} (f64 {:.3e}), CPU {:.3e}",
        a.n(),
        R::PRECISION,
        cpu.iterations,
        g.iterations,
        100.0 * diff,
        g.rel_residual,
        rel_residual(a, b, &x_gpu),
        rel_residual(a, b, &x_cpu),
    );
    assert!(cpu.converged && g.converged, "{label}: {cpu:?} / {g:?}");
    assert!(
        diff <= 0.02,
        "{label}: iteration counts {} vs {}",
        g.iterations,
        cpu.iterations
    );
    assert!(g.rel_residual <= 1e-5);
    // The f64 residual of the GPU solution. On the F32 path it is dominated by the rounding
    // of A to f32 (about 6e-8·κ; refinement removes it), so it is only reported there.
    if R::PRECISION == Precision::F64 {
        assert!(rel_residual(a, b, &x_gpu) <= 1.01e-5, "{label}");
    }
    assert_eq!(g.history.len(), g.iterations as usize + 1);
}

fn parity_poisson<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, b) = q1_poisson(65, None);
    parity::<R>(&gpu, &a, &b, false, "q1_poisson(65), Jacobi");
}

fn parity_elasticity<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, _, b) = q1_elasticity(40, Support::Clamped, 0.3);
    parity::<R>(&gpu, &a, &b, true, "q1_elasticity(40), BlockJacobi3");
}

gpu_test_per_precision!(parity_poisson, parity_elasticity);

// ───────────── Done-when 2: solve_gpu accuracy ─────────────

/// The policy of a case: `ForceF32` for f32 (on Vulkan that is the F32 path on an f64 device),
/// `RequireF64` for f64.
fn policy_of<R: GpuReal>() -> PrecisionPolicy {
    match R::PRECISION {
        Precision::F32 => PrecisionPolicy::ForceF32,
        Precision::F64 => PrecisionPolicy::RequireF64,
    }
}

/// A block-Jacobi `GpuSystem` in the precision `policy` resolves to on `gpu`.
fn block_jacobi_system(
    cx: &mut ComputeCtx,
    gpu: &Gpu,
    a: &SymCsr,
    policy: PrecisionPolicy,
) -> ComputeResult<GpuSystem> {
    Ok(match policy.resolve(gpu)? {
        Precision::F32 => {
            let op = Arc::new(GpuCsr::<f32>::upload(gpu, a)?);
            let m = Arc::new(BlockJacobi3::new(cx, op.as_ref())?);
            GpuSystem::F32 { a: op, m }
        }
        Precision::F64 => {
            let op = Arc::new(GpuCsr::<f64>::upload(gpu, a)?);
            let m = Arc::new(BlockJacobi3::new(cx, op.as_ref())?);
            GpuSystem::F64 { a: op, m }
        }
    })
}

/// `solve_gpu` with block Jacobi on `q1_elasticity(nodes)` to 1e-8 (f64 residual), against
/// `x_ref` in energy norm.
fn solve_against<R: GpuReal>(
    gpu: &Arc<Gpu>,
    a: &SymCsr,
    b: &[f64],
    x_ref: &[f64],
    energy_tol: f64,
    label: &str,
) {
    let mut cx = ComputeCtx::new(gpu.clone(), "solve_gpu test");
    let prim = Primitives::new(gpu).unwrap();
    let sys = block_jacobi_system(&mut cx, gpu, a, policy_of::<R>()).unwrap();
    assert_eq!(sys.precision(), R::PRECISION);
    let mut x = vec![0.0; a.n()];
    let t = Instant::now();
    let s = solve_gpu(
        &mut cx,
        &prim,
        &sys,
        Some(a),
        b,
        &mut x,
        &GpuSolveOpts::default(),
        &job(),
    )
    .unwrap();
    let time = t.elapsed();
    let res = rel_residual(a, b, &x);
    let energy = energy_error(a, &x, x_ref);
    eprintln!(
        "{label} ({} DOF, {:?} on {:?}): {} outer, {} inner iterations, {time:.2?}; \
         residual {res:.3e} (reported {:.3e}), energy error {energy:.3e}",
        a.n(),
        s.precision,
        gpu.info().backend,
        s.outer,
        s.inner_iterations,
        s.rel_residual,
    );
    assert!(
        s.converged && s.rel_residual <= 1e-8 && res <= 1e-8,
        "{label}: {s:?}"
    );
    assert_eq!(s.precision, R::PRECISION);
    if R::PRECISION == Precision::F64 {
        assert_eq!(s.outer, 1, "{label}: the F64 path needs one outer step");
    } else {
        assert!(s.outer >= 2, "{label}: the F32 path refines");
    }
    assert!(energy <= energy_tol, "{label}: energy error {energy:e}");
}

/// Done-when 2 at a size every device runs (24 000 DOF, Cholesky reference).
fn solve_gpu_matches_cholesky_small<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, _, b) = q1_elasticity(20, Support::Clamped, 0.3);
    let x_ref = cholesky_solution(&a, &b, 20, 3);
    solve_against::<R>(&gpu, &a, &b, &x_ref, 1e-7, "q1_elasticity(20)");
}

/// Done-when 2 (as amended 2026-12-04): `q1_elasticity(55)`, 499 125 DOF, against the CMP-03
/// Cholesky with nested dissection (≈ 7.7 GiB, ≈ 35 s factorisation). Release build.
fn solve_gpu_matches_cholesky_499k<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, mass, b) = q1_elasticity(55, Support::Clamped, 0.3);
    drop(mass);
    let t = Instant::now();
    let x_ref = cholesky_solution(&a, &b, 55, 3);
    eprintln!("Cholesky reference: {:.1?}", t.elapsed());
    solve_against::<R>(&gpu, &a, &b, &x_ref, 1e-7, "q1_elasticity(55)");
}

/// The f64 reference of `q1_elasticity(70)`: `pcg_cpu` with block Jacobi to 1e-12, cached in
/// the target's temporary directory (it takes minutes).
fn reference_1m(a: &SymCsr, b: &[f64]) -> Vec<f64> {
    let path =
        std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("cmp08_q1_elasticity70_ref.bin");
    if let Ok(bytes) = std::fs::read(&path)
        && bytes.len() == 8 * a.n()
    {
        return bytemuck::pod_collect_to_vec(&bytes);
    }
    let t = Instant::now();
    let opts = PcgOpts {
        rel_tol: 1e-12,
        max_iter: 100_000,
        ..PcgOpts::default()
    };
    let (s, x) = cpu_pcg(a, &CpuBlockJacobi3::new(a).unwrap(), b, &opts);
    eprintln!(
        "pcg_cpu reference: {} iterations, residual {:.3e}, {:.1?}",
        s.iterations,
        rel_residual(a, b, &x),
        t.elapsed()
    );
    assert!(s.converged);
    std::fs::write(&path, bytemuck::cast_slice(&x)).unwrap();
    x
}

/// Done-when 2 (amended): `q1_elasticity(70)`, 1 029 000 DOF: residual ≤ 1e-8 on the path and
/// energy-norm agreement with the f64 `pcg_cpu` reference at 1e-12. Release build.
fn solve_gpu_1m<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, mass, b) = q1_elasticity(70, Support::Clamped, 0.3);
    drop(mass);
    let x_ref = reference_1m(&a, &b);
    solve_against::<R>(&gpu, &a, &b, &x_ref, 1e-7, "q1_elasticity(70)");
}

gpu_test_per_precision!(solve_gpu_matches_cholesky_small);

mod large {
    #[test]
    #[ignore = "499 k DOF Cholesky (7.7 GiB); release build"]
    fn gpu_f32_499k() {
        crate::common::run_case::<f32>(super::solve_gpu_matches_cholesky_499k::<f32>);
    }
    #[test]
    #[ignore = "499 k DOF Cholesky (7.7 GiB); release build"]
    fn gpu_f64_499k() {
        crate::common::run_case::<f64>(super::solve_gpu_matches_cholesky_499k::<f64>);
    }
    #[test]
    #[ignore = "1 M DOF; minutes of CPU reference; release build"]
    fn gpu_f32_1m() {
        crate::common::run_case::<f32>(super::solve_gpu_1m::<f32>);
    }
    #[test]
    #[ignore = "1 M DOF; minutes of CPU reference; release build"]
    fn gpu_f64_1m() {
        crate::common::run_case::<f64>(super::solve_gpu_1m::<f64>);
    }
}

/// Done-when 2 (amended): the 1 M DOF Cholesky comparison, for a machine with ≥ 24 GB free
/// (ND factor ≈ 20.6 GiB). Not run by the implementing agent (≈ 15 GB free); set
/// `AMG_TEST_CHOLESKY_1M=1` and run in release on an idle machine.
#[test]
#[ignore = "1 M DOF Cholesky needs about 24 GB free RAM"]
fn gpu_cholesky_1m() {
    if std::env::var("AMG_TEST_CHOLESKY_1M").as_deref() != Ok("1") {
        eprintln!("SKIP: set AMG_TEST_CHOLESKY_1M=1 on a machine with >= 24 GB free RAM");
        return;
    }
    let Some(gpu) = common::gpu() else { return };
    let (a, mass, b) = q1_elasticity(70, Support::Clamped, 0.3);
    drop(mass);
    let x_ref = cholesky_solution(&a, &b, 70, 3);
    let check = |gpu: &Arc<Gpu>| {
        solve_against::<f32>(gpu, &a, &b, &x_ref, 1e-7, "q1_elasticity(70) vs Cholesky")
    };
    check(&gpu);
    if gpu.has(wgpu::Features::SHADER_F64) {
        solve_against::<f64>(&gpu, &a, &b, &x_ref, 1e-7, "q1_elasticity(70) vs Cholesky");
    }
}

// ───────────── Done-when 4: bit-identical reruns ─────────────

fn reruns_are_bit_identical<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, _, b) = q1_elasticity(16, Support::Clamped, 0.3);
    let mut runs = Vec::new();
    for _ in 0..3 {
        // A fresh context, primitives, matrix and preconditioner each run.
        let mut s = setup::<R>(&gpu, &a);
        let m = BlockJacobi3::<R>::new(&mut s.cx, s.a.as_ref()).unwrap();
        let (st, x) = gpu_pcg(&mut s, &m, &b, &PcgOpts::default());
        let mut cx = ComputeCtx::new(gpu.clone(), "rerun");
        let sys = block_jacobi_system(&mut cx, &gpu, &a, policy_of::<R>()).unwrap();
        let mut xs = vec![0.0; a.n()];
        let ss = solve_gpu(
            &mut cx,
            &s.prim,
            &sys,
            Some(&a),
            &b,
            &mut xs,
            &GpuSolveOpts::default(),
            &job(),
        )
        .unwrap();
        let bits = |v: &[f64]| v.iter().map(|e| e.to_bits()).collect::<Vec<_>>();
        runs.push((
            st.iterations,
            st.history.iter().map(|h| h.1.to_bits()).collect::<Vec<_>>(),
            bits(&x),
            (ss.outer, ss.inner_iterations, ss.rel_residual.to_bits()),
            bits(&xs),
        ));
    }
    eprintln!(
        "{:?}: pcg_gpu {} iterations, solve_gpu {:?} (outer, inner) over 3 runs",
        R::PRECISION,
        runs[0].0,
        (runs[0].3.0, runs[0].3.1)
    );
    assert!(
        runs[1] == runs[0] && runs[2] == runs[0],
        "{:?}: runs differ",
        R::PRECISION
    );
}

gpu_test_per_precision!(reruns_are_bit_identical);

// ───────────── Done-when 5: Chebyshev ─────────────

/// The dense spectrum of `D^{-1/2} A D^{-1/2}`.
fn dense_lambda_max(a: &SymCsr) -> f64 {
    let n = a.n();
    let d: Vec<f64> = a.diagonal().iter().map(|v| 1.0 / v.sqrt()).collect();
    let mut m = Mat::<f64>::zeros(n, n);
    for i in 0..n {
        for idx in a.row_ptr()[i]..a.row_ptr()[i + 1] {
            let j = a.cols()[idx] as usize;
            let v = a.vals()[idx] * d[i] * d[j];
            m[(i, j)] = v;
            m[(j, i)] = v;
        }
    }
    m.self_adjoint_eigenvalues(Side::Lower)
        .unwrap()
        .into_iter()
        .fold(f64::MIN, f64::max)
}

fn chebyshev_estimate_and_use<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, _, b) = q1_elasticity(10, Support::Clamped, 0.3);
    assert_eq!(a.n(), 3000);
    let exact = dense_lambda_max(&a);
    let mut s = setup::<R>(&gpu, &a);
    let op: Arc<dyn GpuOperator<R>> = s.a.clone();
    let cheb = Chebyshev::<R>::new(
        &mut s.cx,
        &s.prim,
        op.clone(),
        ChebyshevOpts::default(),
        &job(),
    )
    .unwrap();
    let est = cheb.lambda_max();
    let rel = (est - exact).abs() / exact;
    eprintln!(
        "{:?}: λmax(D⁻¹A) estimate {est:.6} vs dense {exact:.6} ({:.3} %), bounds {:?}",
        R::PRECISION,
        100.0 * rel,
        cheb.bounds()
    );
    assert!(rel <= 0.05, "estimate {est} vs {exact}");
    assert_eq!(cheb.bounds(), (est / 30.0, 1.1 * est));
    // Deterministic.
    let again = Chebyshev::<R>::new(
        &mut s.cx,
        &s.prim,
        op.clone(),
        ChebyshevOpts::default(),
        &job(),
    )
    .unwrap();
    assert_eq!(again.lambda_max().to_bits(), est.to_bits());

    // As a preconditioner: fewer iterations than Jacobi.
    let opts = PcgOpts {
        rel_tol: 1e-5,
        ..PcgOpts::default()
    };
    let jac = Jacobi::<R>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let (sj, _) = gpu_pcg(&mut s, &jac, &b, &opts);
    let cheb4 = Chebyshev::<R>::new(
        &mut s.cx,
        &s.prim,
        op,
        ChebyshevOpts {
            degree: 4,
            ..ChebyshevOpts::default()
        },
        &job(),
    )
    .unwrap();
    let (sc, xc) = gpu_pcg(&mut s, &cheb4, &b, &opts);
    eprintln!(
        "PCG iterations: Jacobi {}, Chebyshev(4) {}",
        sj.iterations, sc.iterations
    );
    assert!(sc.converged && sc.iterations < sj.iterations);
    assert!(rel_residual(&a, &b, &xc) <= 1e-4);

    // As a smoother: the error of A x = b drops with every sweep.
    let gpu2 = s.cx.gpu_arc();
    let bv = GpuVec::from_slice(&gpu2, "b", &to_r::<R>(&b)).unwrap();
    let xv = GpuVec::<R>::zeroed(&gpu2, "x", a.n() as u64).unwrap();
    let mut last = 1.0;
    for _ in 0..3 {
        cheb.smooth(&mut s.cx, &bv, &xv, 2).unwrap();
        s.cx.finish(&job()).unwrap();
        let r = rel_residual(&a, &b, &read(&gpu2, &xv));
        assert!(r < last, "smoothing residual {r} after {last}");
        last = r;
    }
}

gpu_test_per_precision!(chebyshev_estimate_and_use);

// ───────────── Done-when 6: cancel and device loss ─────────────

/// Cancel during a long `pcg_gpu`: returns `Cancelled` within 100 ms on hardware (1 s on a
/// software adapter, where recording itself is slow).
#[test]
fn timing_gpu_cancel_returns_quickly() {
    let Some(gpu) = common::gpu() else { return };
    let (a, _, b) = q1_elasticity(40, Support::Clamped, 0.3);
    let mut s = setup::<f32>(&gpu, &a);
    let m = BlockJacobi3::<f32>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let bv = GpuVec::from_slice(&gpu, "b", &to_r::<f32>(&b)).unwrap();
    let xv = GpuVec::<f32>::zeroed(&gpu, "x", a.n() as u64).unwrap();
    let token = CancelToken::new();
    let canceller = {
        let token = token.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(400));
            token.cancel();
            Instant::now()
        })
    };
    let opts = PcgOpts {
        rel_tol: 1e-30,
        max_iter: 1_000_000,
        ..PcgOpts::default()
    };
    let ctx = JobCtx::with_token(token);
    let err = pcg_gpu(&mut s.cx, &s.prim, s.a.as_ref(), &m, &bv, &xv, &opts, &ctx).unwrap_err();
    let returned = Instant::now();
    let cancelled_at = canceller.join().unwrap();
    let latency = returned.saturating_duration_since(cancelled_at);
    eprintln!("cancel latency: {latency:?} on {}", gpu.info().name);
    assert!(matches!(err, ComputeError::Cancelled(_)), "{err:?}");
    let bound = if is_software(&gpu) && !strict_timing() {
        Duration::from_secs(1)
    } else {
        Duration::from_millis(100)
    };
    assert!(latency <= bound, "cancel took {latency:?}");
}

/// Destroys the device at its `at`-th application (a loss in the middle of a solve).
struct LoseDevice<'a, R: GpuReal> {
    inner: &'a dyn GpuPreconditioner<R>,
    gpu: Arc<Gpu>,
    calls: AtomicU32,
    at: u32,
}

impl<R: GpuReal> GpuPreconditioner<R> for LoseDevice<'_, R> {
    fn apply(&self, cx: &mut ComputeCtx, r: &GpuVec<R>, z: &GpuVec<R>) -> ComputeResult<()> {
        if self.calls.fetch_add(1, AtomicOrdering::Relaxed) + 1 == self.at {
            self.gpu.device().destroy();
        }
        self.inner.apply(cx, r, z)
    }
}

#[test]
fn gpu_device_loss_returns_an_error() {
    // Lost before the solve.
    let Some(gpu) = common::gpu() else { return };
    let (a, _, b) = q1_elasticity(12, Support::Clamped, 0.3);
    let mut s = setup::<f32>(&gpu, &a);
    let m = BlockJacobi3::<f32>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let bv = GpuVec::from_slice(&gpu, "b", &to_r::<f32>(&b)).unwrap();
    let xv = GpuVec::<f32>::zeroed(&gpu, "x", a.n() as u64).unwrap();
    gpu.device().destroy();
    let t = Instant::now();
    let err = pcg_gpu(
        &mut s.cx,
        &s.prim,
        s.a.as_ref(),
        &m,
        &bv,
        &xv,
        &PcgOpts::default(),
        &job(),
    )
    .unwrap_err();
    eprintln!("lost before: `{err}` after {:?}", t.elapsed());
    // DX12 reports the loss on the first poll (`DeviceLost`); Vulkan and WARP first fail the
    // state readback (`Map`). Either way an error, no panic, no hang.
    assert!(
        matches!(
            err,
            ComputeError::Gpu(GpuError::DeviceLost(_) | GpuError::Map(_))
        ),
        "{err:?}"
    );

    // Lost during the solve (at the 20th preconditioner application).
    let gpu = common::gpu().unwrap();
    let mut s = setup::<f32>(&gpu, &a);
    let m = BlockJacobi3::<f32>::new(&mut s.cx, s.a.as_ref()).unwrap();
    let lose = LoseDevice {
        inner: &m,
        gpu: gpu.clone(),
        calls: AtomicU32::new(0),
        at: 20,
    };
    let bv = GpuVec::from_slice(&gpu, "b", &to_r::<f32>(&b)).unwrap();
    let xv = GpuVec::<f32>::zeroed(&gpu, "x", a.n() as u64).unwrap();
    let opts = PcgOpts {
        rel_tol: 1e-30,
        max_iter: 500,
        ..PcgOpts::default()
    };
    let t = Instant::now();
    let err = pcg_gpu(
        &mut s.cx,
        &s.prim,
        s.a.as_ref(),
        &lose,
        &bv,
        &xv,
        &opts,
        &job(),
    )
    .unwrap_err();
    let elapsed = t.elapsed();
    eprintln!("lost during: `{err}` after {elapsed:?}");
    assert!(matches!(err, ComputeError::Gpu(_)), "{err:?}");
    assert!(elapsed < Duration::from_secs(5), "{elapsed:?}");
}

// ───────────── Done-when 7: precision-path selection ─────────────

#[test]
fn gpu_auto_policy_selects_the_device_path() {
    let Some(gpu) = common::gpu() else { return };
    let (a, _, b) = q1_elasticity(8, Support::Clamped, 0.3);
    let mut cx = ComputeCtx::new(gpu.clone(), "auto");
    let prim = Primitives::new(&gpu).unwrap();
    let sys = block_jacobi_system(&mut cx, &gpu, &a, PrecisionPolicy::Auto).unwrap();
    let mut x = vec![0.0; a.n()];
    let s = solve_gpu(
        &mut cx,
        &prim,
        &sys,
        Some(&a),
        &b,
        &mut x,
        &GpuSolveOpts::default(),
        &job(),
    )
    .unwrap();
    let has_f64 = gpu.has(wgpu::Features::SHADER_F64);
    eprintln!(
        "Auto on {} ({:?}, SHADER_F64 {has_f64}): {:?} path, {} outer, residual {:.2e}",
        gpu.info().name,
        gpu.info().backend,
        s.precision,
        s.outer,
        s.rel_residual
    );
    assert_eq!(s.precision, device_precision(&gpu));
    assert_eq!(s.precision == Precision::F64, has_f64);
    if is_software(&gpu) {
        assert_eq!(s.precision, Precision::F32, "WARP takes the F32 path");
    }
    if common::require_f64() {
        assert_eq!(
            s.precision,
            Precision::F64,
            "the f64 gate takes the F64 path"
        );
    }
    assert!(s.converged && rel_residual(&a, &b, &x) <= 1e-8);
    // An f64 matrix on a device without SHADER_F64.
    let f64_csr = GpuCsr::<f64>::upload(&gpu, &a);
    if has_f64 {
        assert!(f64_csr.is_ok());
    } else {
        assert!(
            matches!(f64_csr, Err(ComputeError::Unsupported(_))),
            "{f64_csr:?}"
        );
    }
    // No `cpu_a`: one PCG to rel_tol on the device's path.
    let mut x = vec![0.0; a.n()];
    let opts = GpuSolveOpts {
        rel_tol: 1e-5,
        ..GpuSolveOpts::default()
    };
    let s = solve_gpu(&mut cx, &prim, &sys, None, &b, &mut x, &opts, &job()).unwrap();
    assert!(
        s.converged && s.outer == 1 && s.rel_residual <= 1e-5,
        "{s:?}"
    );
}

/// Shape errors and edge cases of the GPU solvers.
fn gpu_edge_cases<R: GpuReal>(gpu: Arc<Gpu>) {
    let (a, b) = q1_poisson(6, None);
    let mut s = setup::<R>(&gpu, &a);
    let m = Jacobi::<R>::new(&mut s.cx, s.a.as_ref()).unwrap();
    // Zero right-hand side: converged at 0.
    let (st, x) = gpu_pcg(&mut s, &m, &vec![0.0; a.n()], &PcgOpts::default());
    assert!(
        st.converged && st.iterations == 0 && x.iter().all(|&v| v == 0.0),
        "{st:?}"
    );
    // max_iter.
    let opts = PcgOpts {
        rel_tol: 1e-30,
        max_iter: 5,
        check_every: 2,
    };
    let (st, _) = gpu_pcg(&mut s, &m, &b, &opts);
    assert!(!st.converged && st.iterations == 5, "{st:?}");
    // check_every does not change the result.
    let mut prev: Option<(u32, Vec<u64>)> = None;
    for check_every in [1, 3, 8, 64] {
        let opts = PcgOpts {
            check_every,
            ..PcgOpts::default()
        };
        let (st, x) = gpu_pcg(&mut s, &m, &b, &opts);
        let cur = (st.iterations, x.iter().map(|v| v.to_bits()).collect());
        if let Some(p) = &prev {
            assert_eq!(p, &cur, "check_every {check_every}");
        }
        prev = Some(cur);
    }
    // Wrong lengths.
    let short = GpuVec::<R>::zeroed(&gpu, "short", 3).unwrap();
    let err = pcg_gpu(
        &mut s.cx,
        &s.prim,
        s.a.as_ref(),
        &m,
        &short,
        &short,
        &PcgOpts::default(),
        &job(),
    );
    assert!(matches!(err, Err(ComputeError::Shape(_))));
}

gpu_test_per_precision!(gpu_edge_cases);

/// `LinearOperator` is object safe and `SymCsr` implements it (used by `solve_gpu`'s `cpu_a`).
#[test]
fn symcsr_is_a_cpu_operator() {
    let (a, _) = q1_poisson(4, None);
    let op: &dyn LinearOperator = &a;
    assert_eq!(op.dim(), a.n());
}
