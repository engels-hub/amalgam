//! CMP-05 geometric-multigrid tests. GPU tests are named `*gpu*` (nextest test-group `gpu`,
//! serial) and run once per precision through `common` (the f64 skip/require rule): the f32
//! case is the F32 path, the f64 case the F64 path (f64 gate). Under
//! `AMG_WGPU_BACKEND=vulkan` the f32 case is the `ForceF32` path on an f64 device.
//!
//! The problem of Done-when 1–4 is `Q1Poisson` with a `testprob::simp_field` coefficient
//! (contrast 1e3 unless stated), the `x = 0` face fixed (Neumann elsewhere) and a unit load at
//! the free nodes, solved by `pcg_gpu` with `Gmg` (MGPCG) to a relative residual of 1e-6.
//! Grids of 129³ nodes and more run only on hardware adapters (a software adapter such as WARP
//! would take hours); they print their counts for the Refinement log.

#![cfg(feature = "gpu")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(clippy::float_cmp, reason = "bit-identity checks are the point")]

#[macro_use]
mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_compute::ComputeError;
use amg_compute::gpu::{ComputeCtx, GpuVec, buffers_created_on_this_thread};
use amg_compute::grid::DenseGrid;
use amg_compute::iter::{
    Chebyshev, ChebyshevOpts, CpuJacobi, GpuOperator, GpuPreconditioner, GpuSolveOpts, GpuSystem,
    PcgOpts, SolveStats, pcg_cpu, pcg_gpu, solve_gpu,
};
use amg_compute::mg::{Gmg, GmgOpts, GridLevelOperator, Q1Poisson, coarse_nodes, q1_poisson_csr};
use amg_compute::precision::{GpuReal, Precision, device_precision};
use amg_compute::prim::Primitives;
use amg_compute::sparse::{Cholesky, FactorOpts, SymCsr, SymbolicFactor};
use amg_compute::testprob::simp_field;
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

fn job() -> JobCtx {
    JobCtx::detached()
}

fn is_software(gpu: &Gpu) -> bool {
    gpu.info().device_type == wgpu::DeviceType::Cpu
}

/// Large grids only on hardware adapters; prints why when skipped.
fn hardware(gpu: &Gpu, what: &str) -> bool {
    if is_software(gpu) {
        eprintln!("SKIP {what}: software adapter `{}`", gpu.info().name);
        return false;
    }
    true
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

fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// `‖x − y‖ / ‖y‖`.
fn rel_diff(x: &[f64], y: &[f64]) -> f64 {
    let d: Vec<f64> = x.iter().zip(y).map(|(p, q)| p - q).collect();
    norm(&d) / norm(y)
}

/// `‖b − A·x‖ / ‖b‖` in f64.
fn rel_residual(a: &SymCsr, b: &[f64], x: &[f64]) -> f64 {
    let mut ax = vec![0.0; b.len()];
    a.spmv(x, &mut ax);
    let r: Vec<f64> = ax.iter().zip(b).map(|(p, q)| q - p).collect();
    norm(&r) / norm(b)
}

/// The Done-when problem on a cube of `n³` nodes: (coefficients, fixed mask, load).
fn problem(n: u32, contrast: f32, seed: u64) -> (DenseGrid<f32>, DenseGrid<u8>, Vec<f64>) {
    let coeff = DenseGrid {
        dims: [n - 1; 3],
        data: simp_field(n - 1, contrast, seed),
    };
    let fixed = DenseGrid::from_fn([n; 3], |p| u8::from(p[0] == 0));
    let b = fixed
        .data
        .iter()
        .map(|&f| if f == 0 { 1.0 } else { 0.0 })
        .collect();
    (coeff, fixed, b)
}

fn mg_pcg_opts() -> PcgOpts {
    PcgOpts {
        rel_tol: 1e-6,
        max_iter: 500,
        check_every: 1,
    }
}

/// What one MGPCG solve did.
struct Run {
    stats: SolveStats,
    x: Vec<f64>,
    levels: Vec<[u32; 3]>,
    build_s: f64,
    solve_s: f64,
}

/// Builds `Q1Poisson` + `Gmg` and solves with `pcg_gpu`.
fn mgpcg<R: GpuReal>(
    gpu: &Arc<Gpu>,
    coeff: &DenseGrid<f32>,
    fixed: &DenseGrid<u8>,
    b: &[f64],
    opts: &GmgOpts,
) -> Run {
    let nodes = fixed.dims;
    let mut cx = ComputeCtx::new(gpu.clone(), "mgpcg");
    let prim = Primitives::new(gpu).unwrap();
    let t = Instant::now();
    let a = Arc::new(Q1Poisson::<R>::new(gpu, nodes, coeff, fixed).unwrap());
    let gmg = Gmg::build(&mut cx, &prim, a.clone(), opts, &job()).unwrap();
    cx.finish(&job()).unwrap();
    let build_s = t.elapsed().as_secs_f64();
    let bv = GpuVec::from_slice(
        gpu,
        "b",
        &b.iter().map(|&v| R::from_f64(v)).collect::<Vec<R>>(),
    )
    .unwrap();
    let xv = GpuVec::<R>::zeroed(gpu, "x", a.dim()).unwrap();
    let t = Instant::now();
    let stats = pcg_gpu(
        &mut cx,
        &prim,
        a.as_ref(),
        &gmg,
        &bv,
        &xv,
        &mg_pcg_opts(),
        &job(),
    )
    .unwrap();
    let solve_s = t.elapsed().as_secs_f64();
    Run {
        stats,
        x: read(gpu, &xv),
        levels: gmg.level_nodes(),
        build_s,
        solve_s,
    }
}

fn path<R: GpuReal>(gpu: &Gpu) -> String {
    format!(
        "{:?} {:?} on {:?}",
        R::PRECISION,
        gpu.info().backend,
        gpu.info().name
    )
}

// ───────────── operator and transfer correctness ─────────────

/// A deterministic pseudo-random coefficient field in [0.1, 2.1) and a scattered fixed mask.
fn random_problem(nodes: [u32; 3], seed: u64) -> (DenseGrid<f32>, DenseGrid<u8>) {
    let mut state = seed;
    let mut next = move || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((state >> 33) as f64 / (1u64 << 31) as f64) as f32
    };
    let coeff = DenseGrid::from_fn(nodes.map(|n| n - 1), |_| 0.1 + 2.0 * next());
    let fixed = DenseGrid::from_fn(nodes, |p| u8::from(p[0] == 0 || (p[1] == 2 && p[2] == 1)));
    (coeff, fixed)
}

fn random_vec(n: usize, seed: u64) -> Vec<f64> {
    let mut state = seed;
    (0..n)
        .map(|_| {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            (state >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        })
        .collect()
}

/// `Q1Poisson::apply` and `diagonal` equal the assembled `q1_poisson_csr` (odd and even dims,
/// fixed nodes inside and on the boundary).
fn q1_apply_matches_csr<R: GpuReal>(gpu: Arc<Gpu>) {
    let nodes = [9u32, 6, 7];
    let (coeff, fixed) = random_problem(nodes, 7);
    let h = 0.25;
    let csr = q1_poisson_csr(&coeff, &fixed, h).unwrap();
    let a = Q1Poisson::<R>::with_spacing(&gpu, nodes, &coeff, &fixed, h).unwrap();
    let x = random_vec(csr.n(), 3);
    let xv = GpuVec::from_slice(
        &gpu,
        "x",
        &x.iter().map(|&v| R::from_f64(v)).collect::<Vec<R>>(),
    )
    .unwrap();
    let yv = GpuVec::<R>::zeroed(&gpu, "y", a.dim()).unwrap();
    let dv = GpuVec::<R>::zeroed(&gpu, "d", a.dim()).unwrap();
    let mut cx = ComputeCtx::new(gpu.clone(), "q1");
    a.apply(&mut cx, &xv, &yv).unwrap();
    a.diagonal(&mut cx, &dv).unwrap();
    cx.finish(&job()).unwrap();
    let xr: Vec<f64> = x.iter().map(|&v| R::from_f64(v).to_f64()).collect();
    let mut y_ref = vec![0.0; x.len()];
    csr.spmv(&xr, &mut y_ref);
    let tol = match R::PRECISION {
        Precision::F32 => 1e-5,
        Precision::F64 => 1e-13,
    };
    let scale = y_ref.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    for (i, (y, r)) in read(&gpu, &yv).iter().zip(&y_ref).enumerate() {
        assert!(
            (y - r).abs() <= tol * scale,
            "{}: row {i}: {y} vs {r}",
            path::<R>(&gpu)
        );
    }
    for (i, (d, r)) in read(&gpu, &dv).iter().zip(csr.diagonal()).enumerate() {
        assert!((d - r).abs() <= tol * r.abs(), "diag {i}: {d} vs {r}");
    }
    assert_eq!(a.nodes(), nodes);
    assert_eq!(a.dofs_per_node(), 1);
}

/// A coarse level equals the assembly of the averaged coefficients (padding cells as 0) on
/// `coarse_nodes` with spacing `2h`, with the clamped fixed rule.
fn coarsen_matches_cpu<R: GpuReal>(gpu: Arc<Gpu>) {
    let nodes = [8u32, 7, 6]; // 7 cells (odd: padded), 6 and 5 cells
    let (coeff, fixed) = random_problem(nodes, 11);
    let a = Q1Poisson::<R>::new(&gpu, nodes, &coeff, &fixed).unwrap();
    let mut cx = ComputeCtx::new(gpu.clone(), "coarsen");
    let coarse = a.coarsen(&mut cx).unwrap();
    let cn = coarse_nodes(nodes);
    assert_eq!(coarse.nodes(), cn);
    let got = coarse.assemble(&mut cx, &job()).unwrap();
    let fc = coeff.dims;
    let avg = DenseGrid::from_fn(cn.map(|n| n - 1), |c| {
        let mut s = 0.0f64;
        for dz in 0..2 {
            for dy in 0..2 {
                for dx in 0..2 {
                    let f = [2 * c[0] + dx, 2 * c[1] + dy, 2 * c[2] + dz];
                    if (0..3).all(|k| f[k] < fc[k]) {
                        s += f64::from(coeff.get(f));
                    }
                }
            }
        }
        (s / 8.0) as f32
    });
    let cfixed = DenseGrid::from_fn(cn, |c| {
        fixed.get([0, 1, 2].map(|k| (2 * c[k]).min(nodes[k] - 1)))
    });
    let want = q1_poisson_csr(&avg, &cfixed, 2.0).unwrap();
    // The reference coefficients are rounded to f32 (`DenseGrid<f32>`), on both paths.
    let tol = 1e-6;
    assert_eq!(got.n(), want.n());
    for i in 0..got.n() {
        for j in i..got.n() {
            let (g, w) = (got.get(i, j), want.get(i, j));
            assert!(
                (g - w).abs() <= tol * w.abs().max(1.0),
                "({i}, {j}): {g} vs {w}"
            );
        }
    }
}

/// The V-cycle is symmetric (`r₂·M r₁ = r₁·M r₂`) and positive (`r·M r > 0`) with odd dims,
/// four levels and scattered fixed nodes, as PCG needs.
fn vcycle_is_spd<R: GpuReal>(gpu: Arc<Gpu>) {
    let nodes = [24u32, 19, 17];
    let (coeff, fixed) = random_problem(nodes, 5);
    let a = Arc::new(Q1Poisson::<R>::new(&gpu, nodes, &coeff, &fixed).unwrap());
    let mut cx = ComputeCtx::new(gpu.clone(), "spd");
    let prim = Primitives::new(&gpu).unwrap();
    let opts = GmgOpts {
        max_coarse_dofs: 100,
        ..GmgOpts::default()
    };
    let gmg = Gmg::build(&mut cx, &prim, a.clone(), &opts, &job()).unwrap();
    assert_eq!(gmg.levels(), 4, "{:?}", gmg.level_nodes());
    let n = a.dim() as usize;
    let fx: Vec<bool> = fixed.data.iter().map(|&f| f != 0).collect();
    // Right-hand sides that are 0 at fixed nodes (as PCG's residuals are).
    let rs: Vec<Vec<f64>> = (0..2)
        .map(|s| {
            random_vec(n, 100 + s)
                .into_iter()
                .zip(&fx)
                .map(|(v, &f)| if f { 0.0 } else { v })
                .collect()
        })
        .collect();
    let apply = |cx: &mut ComputeCtx, r: &[f64]| -> Vec<f64> {
        let rv = GpuVec::from_slice(
            &gpu,
            "r",
            &r.iter().map(|&v| R::from_f64(v)).collect::<Vec<R>>(),
        )
        .unwrap();
        let zv = GpuVec::<R>::zeroed(&gpu, "z", n as u64).unwrap();
        gmg.apply(cx, &rv, &zv).unwrap();
        cx.finish(&job()).unwrap();
        read(&gpu, &zv)
    };
    let z0 = apply(&mut cx, &rs[0]);
    let z1 = apply(&mut cx, &rs[1]);
    let (a01, a10) = (dot(&rs[1], &z0), dot(&rs[0], &z1));
    let tol = match R::PRECISION {
        Precision::F32 => 1e-4,
        Precision::F64 => 1e-11,
    };
    assert!(
        (a01 - a10).abs() <= tol * a01.abs().max(a10.abs()),
        "{}: {a01} vs {a10}",
        path::<R>(&gpu)
    );
    assert!(dot(&rs[0], &z0) > 0.0 && dot(&rs[1], &z1) > 0.0);
    for (i, &f) in fx.iter().enumerate() {
        if f {
            assert_eq!(z0[i], 0.0, "fixed node {i}");
        }
    }
    // A second application of the same vector is bit-identical.
    assert_eq!(apply(&mut cx, &rs[0]), z0);
}

gpu_test_per_precision!(q1_apply_matches_csr, coarsen_matches_cpu, vcycle_is_spd);

// ───────────── Done-when 6: 33³ against pcg_cpu + Cholesky ─────────────

/// `solve_gpu` with `Q1Poisson` + `Gmg` (three levels) and the f64 CPU matrix for refinement
/// matches the Cholesky and `pcg_cpu` references within 1e-5 relative, on both paths (f32 also
/// on WARP). The plain MGPCG count is printed.
fn agreement_33<R: GpuReal>(gpu: Arc<Gpu>) {
    let n = 33u32;
    let (coeff, fixed, b) = problem(n, 1e3, 1);
    let csr = q1_poisson_csr(&coeff, &fixed, 1.0).unwrap();
    // References: Cholesky (f64) and Jacobi pcg_cpu to 1e-12.
    let coords: Vec<[f64; 3]> = (0..csr.n())
        .map(|p| {
            let p = p as u32;
            [p % n, (p / n) % n, p / (n * n)].map(f64::from)
        })
        .collect();
    let sym = SymbolicFactor::analyze(&csr, &FactorOpts::for_mesh(&coords, 1)).unwrap();
    let chol = Cholesky::factor(&sym, &csr, &job()).unwrap();
    let mut x_chol = b.clone();
    chol.solve_in_place(&mut x_chol);
    let mut x_cg = vec![0.0; b.len()];
    let s_cg = pcg_cpu(
        &csr,
        &CpuJacobi::new(&csr),
        &b,
        &mut x_cg,
        &PcgOpts {
            rel_tol: 1e-12,
            max_iter: 50_000,
            check_every: 1,
        },
        &job(),
    )
    .unwrap();
    assert!(s_cg.converged, "{s_cg:?}");
    assert!(
        rel_diff(&x_cg, &x_chol) <= 1e-8,
        "references differ: {}",
        rel_diff(&x_cg, &x_chol)
    );

    let opts = GmgOpts {
        max_coarse_dofs: 1_000,
        ..GmgOpts::default()
    };
    let run = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
    assert_eq!(run.levels, vec![[33; 3], [17; 3], [9; 3]]);
    assert!(run.stats.converged, "{:?}", run.stats);

    let mut cx = ComputeCtx::new(gpu.clone(), "agreement");
    let prim = Primitives::new(&gpu).unwrap();
    let a = Arc::new(Q1Poisson::<R>::new(&gpu, fixed.dims, &coeff, &fixed).unwrap());
    let m = Arc::new(Gmg::build(&mut cx, &prim, a.clone(), &opts, &job()).unwrap());
    let sys = match R::PRECISION {
        Precision::F32 => GpuSystem::F32 {
            a: as_f32(a),
            m: as_f32_m(m),
        },
        Precision::F64 => GpuSystem::F64 {
            a: as_f64(a),
            m: as_f64_m(m),
        },
    };
    let mut x = vec![0.0; b.len()];
    let sopts = GpuSolveOpts {
        rel_tol: 1e-9,
        pcg: PcgOpts {
            check_every: 1,
            ..PcgOpts::default()
        },
        ..GpuSolveOpts::default()
    };
    let s = solve_gpu(&mut cx, &prim, &sys, Some(&csr), &b, &mut x, &sopts, &job()).unwrap();
    let (e_chol, e_cg) = (rel_diff(&x, &x_chol), rel_diff(&x, &x_cg));
    eprintln!(
        "33³ {}: MGPCG {} iterations (1e-6, res {:.2e}, f64 res {:.2e}); solve_gpu {} outer / {} inner, \
         res {:.2e}; vs Cholesky {e_chol:.2e}, vs pcg_cpu {e_cg:.2e} ({} Jacobi iterations)",
        path::<R>(&gpu),
        run.stats.iterations,
        run.stats.rel_residual,
        rel_residual(&csr, &b, &run.x),
        s.outer,
        s.inner_iterations,
        s.rel_residual,
        s_cg.iterations
    );
    assert!(s.converged && s.rel_residual <= 1e-9, "{s:?}");
    assert!(e_chol <= 1e-5 && e_cg <= 1e-5, "{e_chol} {e_cg}");
    assert_eq!(s.precision, R::PRECISION);
}

/// `Arc<Q1Poisson<R>>` as the f32 trait object (`R` is f32 in that arm).
fn as_f32<R: GpuReal>(a: Arc<Q1Poisson<R>>) -> Arc<dyn GpuOperator<f32>> {
    let any: Arc<dyn std::any::Any + Send + Sync> = a;
    any.downcast::<Q1Poisson<f32>>().expect("f32 arm")
}

fn as_f64<R: GpuReal>(a: Arc<Q1Poisson<R>>) -> Arc<dyn GpuOperator<f64>> {
    let any: Arc<dyn std::any::Any + Send + Sync> = a;
    any.downcast::<Q1Poisson<f64>>().expect("f64 arm")
}

fn as_f32_m<R: GpuReal>(m: Arc<Gmg<R>>) -> Arc<dyn GpuPreconditioner<f32>> {
    let any: Arc<dyn std::any::Any + Send + Sync> = m;
    any.downcast::<Gmg<f32>>().expect("f32 arm")
}

fn as_f64_m<R: GpuReal>(m: Arc<Gmg<R>>) -> Arc<dyn GpuPreconditioner<f64>> {
    let any: Arc<dyn std::any::Any + Send + Sync> = m;
    any.downcast::<Gmg<f64>>().expect("f64 arm")
}

// ───────────── Done-when 1 and 3: iteration counts, h-independence, contrast 1e6 ─────────────

/// Done-when 1: ≤ 25 iterations at 129³, and the 257³ count ≤ 1.2× the 129³ count (contrast
/// 1e3). Done-when 3: the counts at contrast 1e6 (no limit). Hardware adapters only.
fn h_independence<R: GpuReal>(gpu: Arc<Gpu>) {
    if !hardware(&gpu, "129³/257³ MGPCG") {
        return;
    }
    let opts = GmgOpts::default();
    let mut counts = Vec::new();
    for contrast in [1e3f32, 1e6] {
        for n in [129u32, 257] {
            let (coeff, fixed, b) = problem(n, contrast, 1);
            let run = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
            eprintln!(
                "{n}³ contrast {contrast:e} {}: {} iterations, res {:.2e}, levels {:?}, \
                 build {:.2} s, solve {:.2} s",
                path::<R>(&gpu),
                run.stats.iterations,
                run.stats.rel_residual,
                run.levels,
                run.build_s,
                run.solve_s
            );
            assert!(run.stats.converged, "{:?}", run.stats.iterations);
            counts.push(run.stats.iterations);
        }
    }
    let (c129, c257) = (counts[0], counts[1]);
    assert!(c129 <= 25, "129³: {c129} iterations");
    assert!(
        f64::from(c257) <= 1.2 * f64::from(c129),
        "h-independence: 129³ {c129}, 257³ {c257}"
    );
}

// ───────────── Done-when 4: non-2^k·m + 1 dims ─────────────

/// 100³ nodes (99 cells, padded per level to 100 = 4·25) converges within 1.3× the 97³ case
/// (96 = 2⁵·3 cells, no padding), and a non-cubic odd grid converges too.
fn padded_dims<R: GpuReal>(gpu: Arc<Gpu>) {
    if !hardware(&gpu, "100³ MGPCG") {
        return;
    }
    let opts = GmgOpts::default();
    let mut counts = Vec::new();
    for n in [97u32, 100, 101] {
        let (coeff, fixed, b) = problem(n, 1e3, 1);
        let run = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
        eprintln!(
            "{n}³ {}: {} iterations, levels {:?}",
            path::<R>(&gpu),
            run.stats.iterations,
            run.levels
        );
        assert!(run.stats.converged);
        counts.push(run.stats.iterations);
    }
    assert!(
        f64::from(counts[1]) <= 1.3 * f64::from(counts[0]),
        "100³ {} vs 97³ {}",
        counts[1],
        counts[0]
    );
    // Non-cubic, every axis odd in cells at some level.
    let nodes = [100u32, 61, 46];
    let coeff = DenseGrid::from_fn(nodes.map(|n| n - 1), |c| {
        if (c[0] / 8 + c[1] / 8 + c[2] / 8) % 2 == 0 {
            1.0
        } else {
            1e-3
        }
    });
    let fixed = DenseGrid::from_fn(nodes, |p| u8::from(p[0] == 0));
    let b: Vec<f64> = fixed.data.iter().map(|&f| f64::from(1 - f)).collect();
    let run = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
    eprintln!(
        "{nodes:?} {}: {} iterations, levels {:?}",
        path::<R>(&gpu),
        run.stats.iterations,
        run.levels
    );
    assert!(run.stats.converged && run.stats.iterations <= 2 * counts[0]);
}

/// The same check on a small grid that also runs on WARP: 33³ (2⁵ + 1) against 35³ (34 cells,
/// padded on the second level).
fn padded_dims_small<R: GpuReal>(gpu: Arc<Gpu>) {
    let opts = GmgOpts {
        max_coarse_dofs: 1_000,
        ..GmgOpts::default()
    };
    let mut counts = Vec::new();
    for n in [33u32, 35] {
        let (coeff, fixed, b) = problem(n, 1e3, 1);
        let run = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
        assert!(run.stats.converged);
        counts.push(run.stats.iterations);
    }
    eprintln!("33³ / 35³ {}: {counts:?}", path::<R>(&gpu));
    assert!(
        f64::from(counts[1]) <= 1.3 * f64::from(counts[0]),
        "{counts:?}"
    );
}

// ───────────── Done-when 5: update ─────────────

/// After `set_coefficients` + `Gmg::update` no buffer is created, and the solve equals (count
/// and bits) that of a fresh `Q1Poisson` + `Gmg::build` on the new coefficients.
fn update_reuses_buffers<R: GpuReal>(gpu: Arc<Gpu>) {
    let n = if is_software(&gpu) { 33 } else { 65 };
    let opts = GmgOpts {
        max_coarse_dofs: if is_software(&gpu) { 1_000 } else { 5_000 },
        ..GmgOpts::default()
    };
    let (c1, fixed, b) = problem(n, 1e3, 1);
    let (c2, _, _) = problem(n, 1e3, 2);
    let mut cx = ComputeCtx::new(gpu.clone(), "update");
    let prim = Primitives::new(&gpu).unwrap();
    let a = Arc::new(Q1Poisson::<R>::new(&gpu, fixed.dims, &c1, &fixed).unwrap());
    let mut gmg = Gmg::build(&mut cx, &prim, a.clone(), &opts, &job()).unwrap();
    assert!(gmg.levels() >= 3, "{:?}", gmg.level_nodes());
    let bv = GpuVec::from_slice(
        &gpu,
        "b",
        &b.iter().map(|&v| R::from_f64(v)).collect::<Vec<R>>(),
    )
    .unwrap();
    let solve = |cx: &mut ComputeCtx, a: &Q1Poisson<R>, m: &Gmg<R>| {
        let xv = GpuVec::<R>::zeroed(&gpu, "x", a.dim()).unwrap();
        let s = pcg_gpu(cx, &prim, a, m, &bv, &xv, &mg_pcg_opts(), &job()).unwrap();
        assert!(s.converged);
        (s.iterations, read(&gpu, &xv))
    };
    let (it1, _) = solve(&mut cx, &a, &gmg);
    a.set_coefficients(&gpu, &c2).unwrap();
    let before = buffers_created_on_this_thread();
    gmg.update(&mut cx, &job()).unwrap();
    cx.finish(&job()).unwrap();
    let created = buffers_created_on_this_thread() - before;
    assert_eq!(created, 0, "Gmg::update created {created} buffers");
    let (it_upd, x_upd) = solve(&mut cx, &a, &gmg);

    let fresh_a = Arc::new(Q1Poisson::<R>::new(&gpu, fixed.dims, &c2, &fixed).unwrap());
    let fresh = Gmg::build(&mut cx, &prim, fresh_a.clone(), &opts, &job()).unwrap();
    let (it_fresh, x_fresh) = solve(&mut cx, &fresh_a, &fresh);
    eprintln!(
        "update {n}³ {}: before {it1}, after update {it_upd}, fresh build {it_fresh} iterations",
        path::<R>(&gpu)
    );
    assert_eq!(it_upd, it_fresh);
    assert!(x_upd == x_fresh, "updated and fresh solutions differ");
}

/// `Chebyshev::update` on an unchanged operator reproduces `new`'s estimate bit for bit, and a
/// second update allocates nothing.
fn chebyshev_update<R: GpuReal>(gpu: Arc<Gpu>) {
    let nodes = [12u32, 10, 9];
    let (coeff, fixed) = random_problem(nodes, 3);
    let a: Arc<dyn GpuOperator<R>> =
        Arc::new(Q1Poisson::<R>::new(&gpu, nodes, &coeff, &fixed).unwrap());
    let mut cx = ComputeCtx::new(gpu.clone(), "cheb");
    let prim = Primitives::new(&gpu).unwrap();
    let mut cheb = Chebyshev::new(&mut cx, &prim, a, ChebyshevOpts::default(), &job()).unwrap();
    let lambda = cheb.lambda_max();
    cheb.update(&mut cx, &job()).unwrap();
    assert_eq!(cheb.lambda_max().to_bits(), lambda.to_bits());
    let before = buffers_created_on_this_thread();
    cheb.update(&mut cx, &job()).unwrap();
    assert_eq!(buffers_created_on_this_thread(), before);
    assert_eq!(cheb.lambda_max().to_bits(), lambda.to_bits());
    assert_eq!(cheb.bounds(), (lambda / 30.0, 1.1 * lambda));
}

// ───────────── determinism and errors ─────────────

/// Two MGPCG runs give bit-identical counts and solutions.
fn deterministic<R: GpuReal>(gpu: Arc<Gpu>) {
    let (coeff, fixed, b) = problem(33, 1e3, 3);
    let opts = GmgOpts {
        max_coarse_dofs: 1_000,
        ..GmgOpts::default()
    };
    let r1 = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
    let r2 = mgpcg::<R>(&gpu, &coeff, &fixed, &b, &opts);
    assert_eq!(r1.stats.iterations, r2.stats.iterations);
    assert!(r1.x == r2.x);
}

gpu_test_per_precision!(
    agreement_33,
    h_independence,
    padded_dims,
    padded_dims_small,
    update_reuses_buffers,
    chebyshev_update,
    deterministic
);

#[test]
fn gpu_errors() {
    let Some(gpu) = common::gpu() else { return };
    let coeff = DenseGrid::new([4, 4, 4]);
    let fixed = DenseGrid::<u8>::new([5, 5, 5]);
    // Wrong dims.
    assert!(matches!(
        Q1Poisson::<f32>::new(&gpu, [5, 5, 6], &coeff, &fixed),
        Err(ComputeError::Shape(_))
    ));
    assert!(matches!(
        Q1Poisson::<f32>::new(
            &gpu,
            [1, 5, 5],
            &DenseGrid::new([0, 4, 4]),
            &DenseGrid::new([1, 5, 5])
        ),
        Err(ComputeError::Shape(_))
    ));
    assert!(matches!(
        Q1Poisson::<f32>::with_spacing(&gpu, [5, 5, 5], &coeff, &fixed, -1.0),
        Err(ComputeError::Config(_))
    ));
    // f64 without SHADER_F64.
    if device_precision(&gpu) == Precision::F32 {
        assert!(matches!(
            Q1Poisson::<f64>::new(&gpu, [5, 5, 5], &coeff, &fixed),
            Err(ComputeError::Unsupported(_))
        ));
    }
    let ones = DenseGrid::from_fn([4, 4, 4], |_| 1.0f32);
    let a = Arc::new(Q1Poisson::<f32>::new(&gpu, [5, 5, 5], &ones, &fixed).unwrap());
    assert!(matches!(
        a.set_coefficients(&gpu, &DenseGrid::new([4, 4, 5])),
        Err(ComputeError::Shape(_))
    ));
    let mut cx = ComputeCtx::new(gpu.clone(), "errors");
    let prim = Primitives::new(&gpu).unwrap();
    let bad = GmgOpts {
        max_coarse_dofs: 0,
        ..GmgOpts::default()
    };
    assert!(matches!(
        Gmg::build(&mut cx, &prim, a.clone(), &bad, &job()),
        Err(ComputeError::Config(_))
    ));
    // A single level (fine ≤ max_coarse_dofs) is a direct solve.
    let fixed1 = DenseGrid::from_fn([5, 5, 5], |p| u8::from(p[0] == 0));
    let a1 = Arc::new(Q1Poisson::<f32>::new(&gpu, [5, 5, 5], &ones, &fixed1).unwrap());
    let g1 = Gmg::build(&mut cx, &prim, a1.clone(), &GmgOpts::default(), &job()).unwrap();
    assert_eq!(g1.levels(), 1);
    let b = vec![1.0f32; 125];
    let bv = GpuVec::from_slice(&gpu, "b", &b).unwrap();
    let xv = GpuVec::<f32>::zeroed(&gpu, "x", 125).unwrap();
    let s = pcg_gpu(
        &mut cx,
        &prim,
        a1.as_ref(),
        &g1,
        &bv,
        &xv,
        &mg_pcg_opts(),
        &job(),
    )
    .unwrap();
    assert!(s.converged && s.iterations <= 2, "{s:?}");
}
