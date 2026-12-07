//! CMP-11 smoothed-aggregation AMG on the GPU. Tests run once per precision through `common`
//! (the f64 skip/require rule): the f32 case is the F32 path, the f64 case the F64 path (f64
//! gate). The setup and the CPU cycle have their own tests in `mg::amg`.
//!
//! The problem of the Done-when items is `testprob::unstructured_elasticity` (Q1 elasticity,
//! clamped at x = 0, nodes moved by up to 0.2 h per axis, random numbering), solved by
//! `pcg_gpu` to 1e-6. The 0.8 M and 1 M DOF cases need 2–3 GB of RAM and are `#[ignore]`: run
//! them in release with `--run-ignored all`. `benches/amg.rs` records the same numbers and
//! times the setup (Done-when 2).

#![cfg(feature = "gpu")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

#[macro_use]
mod common;
#[path = "common/elasticity_grid.rs"]
mod elasticity_grid;

use std::sync::Arc;

use amg_compute::ComputeError;
use amg_compute::gpu::{ComputeCtx, GpuVec};
use amg_compute::iter::{
    CpuPreconditioner, GpuCsr, GpuOperator, GpuPreconditioner, GpuSolveOpts, GpuSystem, PcgOpts,
    SolveStats, pcg_gpu, solve_gpu,
};
use amg_compute::mg::{Amg, AmgHierarchy, AmgOpts, Gmg, GmgOpts, NearNullSpace};
use amg_compute::precision::{GpuReal, Precision, device_precision};
use amg_compute::prim::Primitives;
use amg_compute::sparse::{Cholesky, FactorOpts, SymbolicFactor};
use amg_compute::testprob::{UnstructuredElasticity, tet4_bracket, unstructured_elasticity};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};
use elasticity_grid::ElasticityGrid;

const JITTER: f64 = 0.2;

fn job() -> JobCtx {
    JobCtx::detached()
}

/// WARP in CI: smaller grids.
fn is_software(gpu: &Gpu) -> bool {
    gpu.info().device_type == wgpu::DeviceType::Cpu
}

fn hierarchy(u: &UnstructuredElasticity, opts: &AmgOpts) -> AmgHierarchy {
    AmgHierarchy::build(&u.k, 3, NearNullSpace::RigidBody(&u.coords), opts, &job()).unwrap()
}

fn to_gpu<R: GpuReal>(gpu: &Gpu, v: &[f64]) -> GpuVec<R> {
    let v: Vec<R> = v.iter().map(|&x| R::from_f64(x)).collect();
    GpuVec::from_slice(gpu, "v", &v).unwrap()
}

fn read<R: GpuReal>(gpu: &Gpu, v: &GpuVec<R>) -> Vec<f64> {
    let v = v.read(gpu).wait().unwrap();
    v.into_iter().map(GpuReal::to_f64).collect()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn rel_diff(x: &[f64], y: &[f64]) -> f64 {
    let d: Vec<f64> = x.iter().zip(y).map(|(p, q)| p - q).collect();
    (dot(&d, &d) / dot(y, y)).sqrt()
}

fn random_vec(n: usize, mut state: u64) -> Vec<f64> {
    (0..n)
        .map(|_| {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            (state >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        })
        .collect()
}

/// `pcg_gpu` to 1e-6 from 0.
fn pcg<R: GpuReal>(
    cx: &mut ComputeCtx,
    a: &dyn GpuOperator<R>,
    m: &dyn GpuPreconditioner<R>,
    b: &[f64],
) -> (SolveStats, Vec<f64>) {
    let gpu = cx.gpu_arc();
    let prim = Primitives::new(&gpu).unwrap();
    let bv = to_gpu::<R>(&gpu, b);
    let xv = GpuVec::<R>::zeroed(&gpu, "x", a.dim()).unwrap();
    let opts = PcgOpts {
        rel_tol: 1e-6,
        max_iter: 200,
        check_every: 1,
    };
    let s = pcg_gpu(cx, &prim, a, m, &bv, &xv, &opts, &job()).unwrap();
    assert!(s.converged, "{} iterations", s.iterations);
    cx.finish(&job()).unwrap();
    (s, read(&gpu, &xv))
}

fn amg_solve<R: GpuReal>(gpu: &Arc<Gpu>, u: &UnstructuredElasticity) -> (u32, Vec<f64>) {
    let mut cx = ComputeCtx::new(gpu.clone(), "amg");
    let a = Arc::new(GpuCsr::<R>::upload(gpu, &u.k).unwrap());
    let h = hierarchy(u, &AmgOpts::default());
    let m = Amg::new(&mut cx, a.clone(), &h, &job()).unwrap();
    let dofs: Vec<usize> = m.level_dofs().iter().map(|&n| n as usize).collect();
    assert_eq!(dofs, h.level_dofs());
    let (s, x) = pcg(&mut cx, a.as_ref(), &m, &u.f);
    (s.iterations, x)
}

fn gmg_iterations<R: GpuReal>(gpu: &Arc<Gpu>, m: u32) -> u32 {
    let mut cx = ComputeCtx::new(gpu.clone(), "gmg");
    let prim = Primitives::new(gpu).unwrap();
    let (op, f) = ElasticityGrid::<R>::new(&cx, m).unwrap();
    let a = Arc::new(op);
    let g = Gmg::build(&mut cx, &prim, a.clone(), &GmgOpts::default(), &job()).unwrap();
    assert!(g.levels() >= 3);
    pcg(&mut cx, a.as_ref(), &g, &f).0.iterations
}

/// Done-when 1 on `m³` nodes.
fn compare_with_gmg<R: GpuReal>(gpu: &Arc<Gpu>, m: u32) {
    let (amg, _) = amg_solve::<R>(gpu, &unstructured_elasticity(m, 0.3, JITTER, 1));
    let gmg = gmg_iterations::<R>(gpu, m);
    eprintln!(
        "{:?} {:?}, {m}³ nodes: Amg (unstructured) {amg}, Gmg (grid) {gmg} iterations",
        R::PRECISION,
        gpu.info().backend
    );
    assert!(amg <= 2 * gmg, "Amg {amg}, Gmg {gmg}");
}

fn within_twice_gmg<R: GpuReal>(gpu: Arc<Gpu>) {
    compare_with_gmg::<R>(&gpu, if is_software(&gpu) { 17 } else { 33 });
}

/// Iteration growth between two sizes (Done-when 3: ≤ 1.5 from 125 k to 1 M DOF).
fn growth<R: GpuReal>(gpu: &Arc<Gpu>, small: u32, large: u32) {
    let [a, b] =
        [small, large].map(|m| amg_solve::<R>(gpu, &unstructured_elasticity(m, 0.3, JITTER, 1)).0);
    eprintln!(
        "{:?} {:?}: {a} iterations at {small}³ nodes, {b} at {large}³",
        R::PRECISION,
        gpu.info().backend
    );
    assert!(f64::from(b) <= 1.5 * f64::from(a), "{a} -> {b}");
}

fn iterations_grow_slowly<R: GpuReal>(gpu: Arc<Gpu>) {
    if is_software(&gpu) {
        growth::<R>(&gpu, 12, 20);
    } else {
        growth::<R>(&gpu, 18, 35);
    }
}

/// The GPU cycle is the CPU cycle (`CpuAmg`, f64) up to rounding, on both element types.
fn cycle_matches_the_cpu<R: GpuReal>(gpu: Arc<Gpu>) {
    for u in [
        unstructured_elasticity(13, 0.3, JITTER, 3),
        tet4_bracket(4, 0.3, 0.1, 3),
    ] {
        let opts = AmgOpts {
            max_coarse_dofs: 100,
            ..AmgOpts::default()
        };
        let h = hierarchy(&u, &opts);
        assert!(h.levels() >= 3, "{h:?}");
        let r = random_vec(u.k.n(), 5);
        let mut want = vec![0.0; r.len()];
        h.cpu_cycle(&u.k, &job()).unwrap().apply(&r, &mut want);
        let mut cx = ComputeCtx::new(gpu.clone(), "cycle");
        let a = Arc::new(GpuCsr::<R>::upload(&gpu, &u.k).unwrap());
        let m = Amg::new(&mut cx, a, &h, &job()).unwrap();
        let z = GpuVec::<R>::zeroed(&gpu, "z", r.len() as u64).unwrap();
        m.apply(&mut cx, &to_gpu(&gpu, &r), &z).unwrap();
        cx.finish(&job()).unwrap();
        let e = rel_diff(&read(&gpu, &z), &want);
        let tol = match R::PRECISION {
            Precision::F32 => 1e-3,
            Precision::F64 => 1e-9,
        };
        eprintln!("{:?}: GPU cycle vs CPU cycle {e:.1e}", R::PRECISION);
        assert!(e <= tol, "{e:e}");
        m.release_bindings();
    }
}

/// Symmetric and positive, as PCG needs.
fn cycle_is_spd<R: GpuReal>(gpu: Arc<Gpu>) {
    let u = unstructured_elasticity(12, 0.3, JITTER, 4);
    let opts = AmgOpts {
        max_coarse_dofs: 100,
        ..AmgOpts::default()
    };
    let h = hierarchy(&u, &opts);
    let mut cx = ComputeCtx::new(gpu.clone(), "spd");
    let a = Arc::new(GpuCsr::<R>::upload(&gpu, &u.k).unwrap());
    let m = Amg::new(&mut cx, a, &h, &job()).unwrap();
    let r = [random_vec(u.k.n(), 1), random_vec(u.k.n(), 2)];
    let z = [0, 1].map(|i| {
        let z = GpuVec::<R>::zeroed(&gpu, "z", u.k.n() as u64).unwrap();
        m.apply(&mut cx, &to_gpu(&gpu, &r[i]), &z).unwrap();
        cx.finish(&job()).unwrap();
        read(&gpu, &z)
    });
    let (d0, d1) = (dot(&r[0], &z[0]), dot(&r[1], &z[1]));
    assert!(d0 > 0.0 && d1 > 0.0, "{d0} {d1}");
    let skew = (dot(&r[0], &z[1]) - dot(&r[1], &z[0])).abs() / (d0 * d1).sqrt();
    let tol = match R::PRECISION {
        Precision::F32 => 1e-4,
        Precision::F64 => 1e-11,
    };
    assert!(skew <= tol, "{skew:e}");
}

/// Through `solve_gpu` (the precision path of `R`) the solution matches the direct solve on a
/// thin-walled tetrahedral part, and a rerun from scratch is bit-identical.
fn solve_gpu_matches_cholesky<R: GpuReal>(gpu: Arc<Gpu>) {
    let u = tet4_bracket(8, 0.3, 0.1, 1);
    let sym = SymbolicFactor::analyze(&u.k, &FactorOpts::for_mesh(&u.coords, 3)).unwrap();
    let mut want = u.f.clone();
    Cholesky::factor(&sym, &u.k, &job())
        .unwrap()
        .solve_in_place(&mut want);
    let run = || {
        let mut cx = ComputeCtx::new(gpu.clone(), "solve");
        let prim = Primitives::new(&gpu).unwrap();
        let h = hierarchy(&u, &AmgOpts::default());
        let sys = match R::PRECISION {
            Precision::F32 => {
                let a = Arc::new(GpuCsr::<f32>::upload(&gpu, &u.k).unwrap());
                let m = Arc::new(Amg::new(&mut cx, a.clone(), &h, &job()).unwrap());
                GpuSystem::F32 { a, m }
            }
            Precision::F64 => {
                let a = Arc::new(GpuCsr::<f64>::upload(&gpu, &u.k).unwrap());
                let m = Arc::new(Amg::new(&mut cx, a.clone(), &h, &job()).unwrap());
                GpuSystem::F64 { a, m }
            }
        };
        let opts = GpuSolveOpts {
            pcg: PcgOpts {
                max_iter: 200,
                check_every: 1,
                ..PcgOpts::default()
            },
            ..GpuSolveOpts::default()
        };
        let mut x = vec![0.0; u.k.n()];
        let s = solve_gpu(
            &mut cx,
            &prim,
            &sys,
            Some(&u.k),
            &u.f,
            &mut x,
            &opts,
            &job(),
        )
        .unwrap();
        (s, x)
    };
    let (s, x) = run();
    eprintln!("{s:?}, error {:.1e}", rel_diff(&x, &want));
    assert!(s.converged && s.rel_residual <= 1e-8, "{s:?}");
    assert!(s.inner_iterations <= 100, "{s:?}");
    assert!(rel_diff(&x, &want) <= 1e-5, "{:e}", rel_diff(&x, &want));
    let (s2, x2) = run();
    assert_eq!(s, s2);
    assert!(x.iter().zip(&x2).all(|(a, b)| a.to_bits() == b.to_bits()));
}

gpu_test_per_precision!(
    within_twice_gmg,
    iterations_grow_slowly,
    cycle_matches_the_cpu,
    cycle_is_spd,
    solve_gpu_matches_cholesky,
);

#[test]
fn gpu_errors() {
    let Some(gpu) = common::gpu() else {
        return;
    };
    let u = unstructured_elasticity(8, 0.3, JITTER, 1);
    let other = unstructured_elasticity(7, 0.3, JITTER, 1);
    let h = hierarchy(&u, &AmgOpts::default());
    let mut cx = ComputeCtx::new(gpu.clone(), "errors");
    let wrong = Arc::new(GpuCsr::<f32>::upload(&gpu, &other.k).unwrap());
    let e = Amg::new(&mut cx, wrong, &h, &job()).unwrap_err();
    assert!(matches!(e, ComputeError::Shape(_)), "{e}");
    let a = Arc::new(GpuCsr::<f32>::upload(&gpu, &u.k).unwrap());
    let m = Amg::new(&mut cx, a, &h, &job()).unwrap();
    let short = GpuVec::<f32>::zeroed(&gpu, "short", 5).unwrap();
    let z = GpuVec::<f32>::zeroed(&gpu, "z", u.k.n() as u64).unwrap();
    let e = m.apply(&mut cx, &short, &z).unwrap_err();
    assert!(matches!(e, ComputeError::Shape(_)), "{e}");
    if device_precision(&gpu) == Precision::F32 {
        let e = GpuCsr::<f64>::upload(&gpu, &u.k).unwrap_err();
        assert!(matches!(e, ComputeError::Unsupported(_)), "{e}");
    }
}

/// Runs a large case on hardware adapters only.
fn large<R: GpuReal>(test: impl FnOnce(&Arc<Gpu>)) {
    common::run_case::<R>(|gpu| {
        if is_software(&gpu) {
            eprintln!("SKIP: software adapter `{}`", gpu.info().name);
        } else {
            test(&gpu);
        }
    });
}

#[test]
#[ignore = "824 k DOF: about 3 GB of RAM; run in release"]
fn large_within_twice_gmg_gpu_f32() {
    large::<f32>(|gpu| compare_with_gmg::<f32>(gpu, 65));
}

#[test]
#[ignore = "824 k DOF: about 3 GB of RAM; run in release"]
fn large_within_twice_gmg_gpu_f64() {
    large::<f64>(|gpu| compare_with_gmg::<f64>(gpu, 65));
}

/// Done-when 3: 35³ nodes = 128 625 DOF, 70³ = 1 029 000 DOF.
#[test]
#[ignore = "1 M DOF: about 3 GB of RAM; run in release"]
fn large_growth_to_1m_gpu_f32() {
    large::<f32>(|gpu| growth::<f32>(gpu, 35, 70));
}

/// As `large_growth_to_1m_gpu_f32`, on the F64 path.
#[test]
#[ignore = "1 M DOF: about 3 GB of RAM; run in release"]
fn large_growth_to_1m_gpu_f64() {
    large::<f64>(|gpu| growth::<f64>(gpu, 35, 70));
}
