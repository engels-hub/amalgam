//! GEN-04 budget (S14 Performance targets, vision): max-stiffness topology optimisation of
//! 1 M voxels, 100 iterations, < 5 min on the GPU. Run with
//! `cargo bench -p amg-topopt --bench topopt_opt` (`AMG_WGPU_BACKEND` picks the device; without
//! an adapter it is skipped).
//!
//! `budget/topopt-1m-100it`: a 200 × 100 × 50 cantilever (unit cells, 1 000 000 voxels,
//! clamped at x = 0, −1 N per node on the bottom edge of the free end), mass target 30 %,
//! default `OptSettings` (p 3, cone filter r = 1.5 h, Heaviside projection β 1 → 16 every 20
//! iterations, OC, 100 iterations, loop tolerance 1e-4, final solve 1e-6), the device
//! precision `PrecisionPolicy::Auto` resolves to, a device created with
//! `MemoryHints::MemoryUsage` (note §5.6). One run (a few minutes; criterion's ten samples
//! would take an hour), timed end to end including the model setup and the final analysis;
//! the bench fails if it exceeds the budget. Also prints the per-iteration times and the
//! cost of one cone-filter application on the host.

#![allow(
    clippy::expect_used,
    clippy::print_stdout,
    missing_docs,
    reason = "benchmark binary"
)]

use std::sync::Arc;
use std::time::Instant;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER};
use amg_topopt::opt::filter::DensityFilter;
use amg_topopt::opt::{
    Limits, Manufacturing, MassTarget, Objective, OptSettings, Problem, optimize,
};

const DIMS: [u32; 3] = [200, 100, 50];
const BUDGET_S: f64 = 300.0;

fn problem() -> Problem {
    let frame = GridFrame {
        origin: amg_core::Point3::ZERO,
        h: [1.0; 3],
        dims: DIMS,
    };
    let n = frame.elem_count();
    let grid = DesignGrid {
        frame,
        cells: vec![Cell::Design; n],
        owner: vec![NO_OWNER; n],
        initial: vec![0.3; n],
        symmetry: Vec::new(),
        warnings: Vec::new(),
    };
    let f = &grid.frame;
    let mut constraints = Vec::new();
    for k in 0..=DIMS[2] {
        for j in 0..=DIMS[1] {
            constraints.push((
                f.node_index([0, j, k]) as u32,
                NodeConstraint::Fixed { axes: 7 },
            ));
        }
    }
    let loads = (0..=DIMS[2])
        .map(|k| (f.node_index([DIMS[0], 0, k]) as u32, [0.0, -1.0, 0.0]))
        .collect();
    Problem {
        grid: Arc::new(grid),
        material: VoxelMaterial {
            e: 1000.0,
            nu: 0.3,
            density: 1.2e-9,
            yield_strength: Some(50.0),
        },
        cases: vec![VoxelCase {
            name: "cantilever".into(),
            constraints,
            loads,
            gravity: None,
            weight: 1.0,
        }],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(0.3),
        },
        limits: Limits::default(),
        manufacturing: Manufacturing::Unrestricted {
            min_thickness: None,
        },
        settings: OptSettings::default(),
    }
}

fn main() {
    if !amg_testkit::gpu_available() {
        println!("no GPU adapter: skipped");
        return;
    }
    let config = GpuConfig {
        memory_hints: wgpu::MemoryHints::MemoryUsage,
        ..GpuConfig::from_env()
    };
    let gpu = Gpu::new_blocking(&config).expect("device");
    println!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    let p = problem();
    let n = p.grid.frame.elem_count();

    // One host filter application (OC applies the whole chain once per bisection probe).
    let filter = DensityFilter::new(&p.grid.frame, &p.grid.cells, 1.5).expect("filter");
    let x = vec![0.3; n];
    let mut out = vec![0.0; n];
    let t = Instant::now();
    for _ in 0..10 {
        filter.apply(&x, &mut out);
    }
    let per_filter = t.elapsed().as_secs_f64() / 10.0;
    println!(
        "cone filter (19-point stencil) on {n} cells: {:.1} ms",
        per_filter * 1e3
    );

    let mut previews = 0;
    let t = Instant::now();
    let o = optimize(
        &p,
        Backend::Gpu(Arc::clone(&gpu)),
        &mut |_| previews += 1,
        &JobCtx::detached(),
    )
    .expect("optimize");
    let total = t.elapsed().as_secs_f64();
    let iters: Vec<f64> = o.history.iter().map(|h| h.seconds).collect();
    let mean = iters.iter().sum::<f64>() / iters.len() as f64;
    let max = iters.iter().copied().fold(0.0, f64::max);
    let last = o.history.last().expect("history");
    println!(
        "budget/topopt-1m-100it: {total:.1} s for {} voxels, {} iterations (budget {BUDGET_S} s); \
         per iteration mean {mean:.2} s, max {max:.2} s, first {:.2} s; status {:?}; \
         compliance {:.4} mJ, volume fraction {:.4}, grey {:.4}, β {}; {previews} previews",
        n,
        o.history.len(),
        iters[0],
        o.status,
        o.metrics.compliance[0],
        o.metrics.volume / n as f64,
        last.grey,
        last.beta,
    );
    assert!(
        total < BUDGET_S,
        "budget/topopt-1m-100it: {total:.1} s > {BUDGET_S} s"
    );
}
