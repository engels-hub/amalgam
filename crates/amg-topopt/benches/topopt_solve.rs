//! GEN-03 budget (S14 Performance targets, vision §5): the GPU voxel FE solves 1 M voxels from
//! zero to relative residual 1e-4 in < 2 s. Run with `cargo bench -p amg-topopt --bench
//! topopt_solve` (`AMG_WGPU_BACKEND` picks the device; without an adapter it is skipped).
//!
//! The problem: a 100³ cantilever (unit cells, clamped at x = 0, unit end traction in −y) on a
//! SIMP field (`amg_compute::testprob::simp_field` blobs, x̄ ∈ {0.001, 1}, p = 3: modulus
//! contrast ≈ 10⁶), default `FeSettings`, the precision `PrecisionPolicy::Auto` resolves to
//! (f32 on the reference DX12 device).
//!
//! - `budget/topopt-solve-1m`: one solve from zero (the budget case; the model is built in the
//!   untimed setup of each sample).
//! - `topopt/setup-1m`: `VoxelFe::new` (host levels and constraints, device upload, multigrid
//!   with the smoother estimates).
//! - `topopt/set-densities-1m`: a design update (moduli of every level, smoother re-estimate).

#![allow(clippy::expect_used, missing_docs, reason = "benchmark setup")]

use std::hint::black_box;
use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, FeSettings, VoxelFe, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER};
use criterion::{BatchSize, Criterion, criterion_group, criterion_main};

const N: u32 = 100;

fn problem() -> (DesignGrid, VoxelCase) {
    let frame = GridFrame {
        origin: amg_core::Point3::ZERO,
        h: [1.0; 3],
        dims: [N; 3],
    };
    let field = amg_compute::testprob::simp_field(N, 1000.0, 1);
    let n = frame.elem_count();
    let grid = DesignGrid {
        frame,
        cells: vec![Cell::Design; n],
        owner: vec![NO_OWNER; n],
        initial: field,
        symmetry: Vec::new(),
        warnings: Vec::new(),
    };
    let f = &grid.frame;
    let mut constraints = Vec::new();
    let mut loads = Vec::new();
    for k in 0..=N {
        for j in 0..=N {
            constraints.push((
                f.node_index([0, j, k]) as u32,
                NodeConstraint::Fixed { axes: 7 },
            ));
            let edge = |i: u32| if i == 0 || i == N { 1.0 } else { 2.0 };
            let w = edge(j) * edge(k) / 4.0;
            loads.push((f.node_index([N, j, k]) as u32, [0.0, -w, 0.0]));
        }
    }
    let case = VoxelCase {
        name: "cantilever".to_owned(),
        constraints,
        loads,
        gravity: None,
        weight: 1.0,
    };
    (grid, case)
}

fn material() -> VoxelMaterial {
    VoxelMaterial {
        e: 1000.0,
        nu: 0.3,
        density: 1e-9,
        yield_strength: None,
    }
}

fn bench(c: &mut Criterion) {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("device");
    eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    let (grid, case) = problem();
    let cases = [case];
    let s = FeSettings::default();
    let ctx = JobCtx::detached();
    let build = || {
        VoxelFe::new(
            &grid,
            material(),
            &cases,
            Backend::Gpu(Arc::clone(&gpu)),
            &s,
            &ctx,
        )
        .expect("model")
    };
    {
        let mut fe = build();
        let info = fe.solve(0, s.rel_tol, &ctx).expect("solve");
        eprintln!(
            "{:?}: {} levels {:?}, coarse {:?} DOF; from zero to {:.0e}: {} PCG iterations, {:.3} s",
            fe.precision(),
            fe.level_cells().len(),
            fe.level_cells(),
            fe.coarse_dofs(0),
            s.rel_tol,
            info.iterations,
            info.seconds
        );
    }

    let mut g = c.benchmark_group("budget");
    g.sample_size(10);
    g.bench_function("topopt-solve-1m", |b| {
        b.iter_batched(
            build,
            |mut fe| {
                fe.solve(0, black_box(s.rel_tol), &ctx).expect("solve");
                fe
            },
            BatchSize::PerIteration,
        )
    });
    g.finish();

    let mut g = c.benchmark_group("topopt");
    g.sample_size(10);
    g.bench_function("setup-1m", |b| b.iter(build));
    let mut fe = build();
    let x: Vec<Vec<f32>> = [0.97f32, 1.0]
        .iter()
        .map(|f| grid.initial.iter().map(|v| (v * f).max(0.001)).collect())
        .collect();
    let mut k = 0;
    g.bench_function("set-densities-1m", |b| {
        b.iter(|| {
            k += 1;
            fe.set_densities(black_box(&x[k % 2]), 3.0)
                .expect("densities");
        })
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
