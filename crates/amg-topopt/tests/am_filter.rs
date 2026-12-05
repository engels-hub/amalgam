//! GEN-06: the additive overhang filter (`amg_topopt::am`, note §7).
//!
//! - Done-when 1: the adjoint passes central finite differences (CPU f64, 1e-5 relative to the
//!   largest sensitivity) on a mixed grid for all six build directions; the GPU sweep (f32)
//!   matches the CPU f64 filter for all six directions: forward within 1e-6 (absolute, on
//!   densities in [0, 1]); adjoint within 1e-5 (relative L2 and worst element relative to the
//!   largest |∂f/∂x|; coordinator amendment of 2026-12-05, pending the owner: WGSL has no f64
//!   `exp`/`log`, and f32 rounding of the smooth maximum is amplified up to 1/√ε = 100× by
//!   ∂smin/∂x near x = smax).
//! - Done-when 3: building along −X gives the mirror image of building along +X, bit for bit at
//!   the filter level (CPU and GPU) and within a tight tolerance for a whole optimisation of a
//!   mirror-symmetric bridge.
//! - The loop: `validate` checks the voxel aspect; an additive cantilever (+Z) comes out
//!   self-supporting at the voxel level while the unrestricted one does not.
//!
//! Done-when 2 (overhang area on the converted mesh, AM-02) is
//! `crates/amg-features/tests/sim_generative_am.rs`; Done-when 4 is `benches/am_filter.rs`.
//! GPU tests need an adapter; without one they are skipped (failed under `AMG_REQUIRE_GPU=1`).

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test code"
)]

use std::sync::Arc;
use std::time::Instant;

use amg_core::Point3;
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_topopt::am::{AmFilter, am_filter, am_filter_adjoint, check_aspect, gpu::GpuAmFilter};
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER};
use amg_topopt::opt::{
    Limits, Manufacturing, MassTarget, Objective, OptSettings, Outcome, Problem, codes, optimize,
};
use amg_topopt::{Axis, AxisDir};

// ───────────── helpers ─────────────

fn frame(dims: [u32; 3], h: [f64; 3]) -> GridFrame {
    GridFrame {
        origin: Point3::ZERO,
        h,
        dims,
    }
}

/// Deterministic pseudo-random values in [lo, hi).
fn field(n: usize, seed: f64, lo: f64, hi: f64) -> Vec<f64> {
    (0..n)
        .map(|e| lo + (hi - lo) * ((e as f64 + seed) * 0.754_877_666_246_693).fract())
        .collect()
}

/// A mixed cell pattern: a preserve block, a void pocket, the rest design.
fn mixed_cells(f: &GridFrame) -> Vec<Cell> {
    (0..f.elem_count())
        .map(|e| {
            let [i, j, k] = f.elem_ijk(e);
            if (1..3).contains(&i) && (1..3).contains(&j) && k == 2 {
                Cell::Preserve
            } else if i == f.dims[0] - 1 && j == 0 {
                Cell::Void
            } else {
                Cell::Design
            }
        })
        .collect()
}

fn with_fixed(cells: &[Cell], x: &mut [f64]) {
    for (c, v) in cells.iter().zip(x.iter_mut()) {
        if let Some(d) = c.fixed_density() {
            *v = f64::from(d);
        }
    }
}

/// Smoothly varying "design-like" densities: blobs in [0, 1] with sharp-ish edges.
fn blobs(f: &GridFrame) -> Vec<f64> {
    (0..f.elem_count())
        .map(|e| {
            let p = f.elem_center(e);
            let s = (p.x * 0.41).sin() * (p.y * 0.37).cos() + (p.z * 0.29).sin();
            1.0 / (1.0 + (-6.0 * s).exp())
        })
        .collect()
}

fn mirror_x(f: &GridFrame, x: &[f64]) -> Vec<f64> {
    (0..x.len())
        .map(|e| {
            let [i, j, k] = f.elem_ijk(e);
            x[f.elem_index([f.dims[0] - 1 - i, j, k])]
        })
        .collect()
}

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    Some(gpu)
}

const MINUS_X: AxisDir = AxisDir {
    axis: Axis::X,
    positive: false,
};
const PLUS_X: AxisDir = AxisDir {
    axis: Axis::X,
    positive: true,
};

// ───────────── Done-when 1 ─────────────

/// Done-when 1 (CPU f64): central differences on a mixed 7×6×8 grid (anisotropic voxels,
/// preserve and void cells), J = Σ aₑ ξₑ², every design element, all six build directions.
#[test]
fn done_when_1_adjoint_matches_finite_differences() {
    let f = frame([7, 6, 8], [1.0, 1.0, 1.43]);
    let n = f.elem_count();
    let cells = mixed_cells(&f);
    let mut x = field(n, 0.37, 0.02, 0.98);
    with_fixed(&cells, &mut x);
    let a = field(n, 0.11, -1.0, 1.0);
    let mut worst = 0.0f64;
    for build in AxisDir::ALL {
        let am = AmFilter::new(&f, &cells, build).unwrap();
        let j = |x: &[f64]| {
            let mut o = vec![0.0; n];
            am.apply(x, &mut o);
            o.iter().zip(&a).map(|(o, a)| a * o * o).sum::<f64>()
        };
        let mut printed = vec![0.0; n];
        am.apply(&x, &mut printed);
        let d: Vec<f64> = printed.iter().zip(&a).map(|(o, a)| 2.0 * a * o).collect();
        let mut g = vec![0.0; n];
        am.apply_adjoint(&x, &printed, &d, &mut g);
        // The one-call form agrees with the struct.
        let mut g2 = vec![0.0; n];
        am_filter_adjoint(&f, &cells, build, &x, &d, &mut g2).unwrap();
        assert_eq!(g, g2);
        let gmax = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        for e in (0..n).filter(|e| cells[*e] == Cell::Design) {
            let h = 1e-6;
            let mut xp = x.clone();
            xp[e] += h;
            let mut xm = x.clone();
            xm[e] -= h;
            let fd = (j(&xp) - j(&xm)) / (2.0 * h);
            let rel = (fd - g[e]).abs() / gmax;
            worst = worst.max(rel);
            assert!(
                rel < 1e-5,
                "{} elem {e}: {fd} vs {} ({rel:e})",
                build.label(),
                g[e]
            );
        }
    }
    eprintln!("AM filter FD: worst relative error {worst:.2e} (6 directions, {n} cells)");
}

/// Done-when 1 (GPU): the f32 layer sweep against the CPU f64 filter on the same (f32-exact)
/// inputs, random and blob fields, all six directions.
#[test]
fn done_when_1_gpu_matches_cpu() {
    let Some(gpu) = gpu() else {
        eprintln!("skipped: no GPU adapter");
        return;
    };
    let f = frame([36, 28, 24], [1.0, 1.0, 1.0]);
    let n = f.elem_count();
    let cells = mixed_cells(&f);
    let ctx = JobCtx::detached();
    let (mut worst_fwd, mut worst_adj, mut worst_adj_max) = (0.0f64, 0.0f64, 0.0f64);
    for (name, base) in [("random", field(n, 0.5, 0.0, 1.0)), ("blobs", blobs(&f))] {
        let mut x: Vec<f64> = base.iter().map(|v| f64::from(*v as f32)).collect();
        with_fixed(&cells, &mut x);
        let d: Vec<f64> = field(n, 0.21, -1.0, 1.0)
            .iter()
            .map(|v| f64::from(*v as f32))
            .collect();
        let x32: Vec<f32> = x.iter().map(|v| *v as f32).collect();
        let d32: Vec<f32> = d.iter().map(|v| *v as f32).collect();
        for build in AxisDir::ALL {
            let cpu = AmFilter::new(&f, &cells, build).unwrap();
            let mut printed = vec![0.0; n];
            cpu.apply(&x, &mut printed);
            let mut dx = vec![0.0; n];
            cpu.apply_adjoint(&x, &printed, &d, &mut dx);
            let mut g = GpuAmFilter::new(Arc::clone(&gpu), &f, &cells, build).unwrap();
            let mut p32 = vec![0.0f32; n];
            let mut dx32 = vec![0.0f32; n];
            g.apply_both(&x32, &d32, &mut p32, &mut dx32, &ctx).unwrap();
            let fwd = printed
                .iter()
                .zip(&p32)
                .map(|(a, b)| (a - f64::from(*b)).abs())
                .fold(0.0, f64::max);
            let dmax = dx.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            let adj_max = dx
                .iter()
                .zip(&dx32)
                .map(|(a, b)| (a - f64::from(*b)).abs())
                .fold(0.0, f64::max)
                / dmax;
            let num: f64 = dx
                .iter()
                .zip(&dx32)
                .map(|(a, b)| (a - f64::from(*b)).powi(2))
                .sum();
            let den: f64 = dx.iter().map(|a| a * a).sum();
            let adj = (num / den).sqrt();
            eprintln!(
                "{name} {}: forward max |Δ| {fwd:.2e}; adjoint rel. L2 {adj:.2e}, max |Δ|/max                  {adj_max:.2e}",
                build.label()
            );
            worst_fwd = worst_fwd.max(fwd);
            worst_adj = worst_adj.max(adj);
            worst_adj_max = worst_adj_max.max(adj_max);
        }
    }
    eprintln!(
        "GPU vs CPU: forward {worst_fwd:.2e}, adjoint rel. L2 {worst_adj:.2e}, worst element          {worst_adj_max:.2e} of the largest"
    );
    // Coordinator amendment (2026-12-05, pending the owner): adjoint within 1e-5 in f32.
    assert!(worst_fwd < 1e-6, "forward {worst_fwd:e}");
    assert!(
        worst_adj < 1e-5 && worst_adj_max < 1e-5,
        "adjoint {worst_adj:e} / {worst_adj_max:e}"
    );
    // The adjoint needs a forward pass first.
    let mut g = GpuAmFilter::new(gpu, &f, &cells, AxisDir::PLUS_Z).unwrap();
    let mut out = vec![0.0f32; n];
    assert!(
        g.apply_adjoint(&vec![0.0; n], &mut out, &ctx).is_err(),
        "adjoint before forward"
    );
}

// ───────────── Done-when 3 ─────────────

/// Done-when 3 (filter level): −X on x equals the mirror of +X on the mirrored x, bit for
/// bit, forward and adjoint (CPU; GPU too when there is an adapter).
#[test]
fn done_when_3_minus_x_mirrors_plus_x_bitwise() {
    let f = frame([12, 9, 7], [1.0, 1.0, 1.0]);
    let n = f.elem_count();
    // Cells mirror-symmetric in x.
    let cells: Vec<Cell> = (0..n)
        .map(|e| {
            let [i, j, k] = f.elem_ijk(e);
            if j == 4 && k == 3 && (i == 2 || i == 9) {
                Cell::Preserve
            } else {
                Cell::Design
            }
        })
        .collect();
    let mut x = field(n, 0.9, 0.0, 1.0);
    with_fixed(&cells, &mut x);
    let d = field(n, 0.4, -1.0, 1.0);
    let run = |build: AxisDir, x: &[f64], d: &[f64]| {
        let am = AmFilter::new(&f, &cells, build).unwrap();
        let mut p = vec![0.0; n];
        am.apply(x, &mut p);
        let mut g = vec![0.0; n];
        am.apply_adjoint(x, &p, d, &mut g);
        (p, g)
    };
    let (pm, gm) = run(MINUS_X, &x, &d);
    let (pp, gp) = run(PLUS_X, &mirror_x(&f, &x), &mirror_x(&f, &d));
    let (pp, gp) = (mirror_x(&f, &pp), mirror_x(&f, &gp));
    assert!(pm.iter().zip(&pp).all(|(a, b)| a.to_bits() == b.to_bits()));
    assert!(gm.iter().zip(&gp).all(|(a, b)| a.to_bits() == b.to_bits()));
    // Building along −X is not building along +X.
    let (p_plus, _) = run(PLUS_X, &x, &d);
    assert!(pm.iter().zip(&p_plus).any(|(a, b)| (a - b).abs() > 0.1));
    // The one-call form agrees.
    let mut p1 = vec![0.0; n];
    am_filter(&f, &cells, MINUS_X, &x, &mut p1).unwrap();
    assert_eq!(p1, pm);

    let Some(gpu) = gpu() else {
        eprintln!("GPU part skipped: no adapter");
        return;
    };
    let ctx = JobCtx::detached();
    let run_gpu = |build: AxisDir, x: &[f64], d: &[f64]| {
        let x32: Vec<f32> = x.iter().map(|v| *v as f32).collect();
        let d32: Vec<f32> = d.iter().map(|v| *v as f32).collect();
        let mut g = GpuAmFilter::new(Arc::clone(&gpu), &f, &cells, build).unwrap();
        let (mut p, mut dx) = (vec![0.0f32; n], vec![0.0f32; n]);
        g.apply_both(&x32, &d32, &mut p, &mut dx, &ctx).unwrap();
        (
            p.iter().map(|v| f64::from(*v)).collect::<Vec<_>>(),
            dx.iter().map(|v| f64::from(*v)).collect::<Vec<_>>(),
        )
    };
    let (pm, gm) = run_gpu(MINUS_X, &x, &d);
    let (pp, gp) = run_gpu(PLUS_X, &mirror_x(&f, &x), &mirror_x(&f, &d));
    assert!(
        pm.iter()
            .zip(&mirror_x(&f, &pp))
            .all(|(a, b)| a.to_bits() == b.to_bits())
    );
    assert!(
        gm.iter()
            .zip(&mirror_x(&f, &gp))
            .all(|(a, b)| a.to_bits() == b.to_bits())
    );
}

fn unit_material() -> VoxelMaterial {
    VoxelMaterial {
        e: 1.0,
        nu: 0.3,
        density: 1.0,
        yield_strength: Some(1.0),
    }
}

fn grid_with(f: GridFrame, cell: impl Fn([u32; 3]) -> Cell, vf: f32) -> DesignGrid {
    let n = f.elem_count();
    let cells: Vec<Cell> = (0..n).map(|e| cell(f.elem_ijk(e))).collect();
    let initial = cells
        .iter()
        .map(|c| c.fixed_density().unwrap_or(vf))
        .collect();
    DesignGrid {
        frame: f,
        cells,
        owner: vec![NO_OWNER; n],
        initial,
        symmetry: Vec::new(),
        warnings: Vec::new(),
    }
}

fn additive(build: AxisDir, deg: f64) -> Manufacturing {
    Manufacturing::Additive {
        build,
        overhang: deg.to_radians(),
        min_thickness: 2.0,
    }
}

fn run(p: &Problem) -> Outcome {
    optimize(p, Backend::Cpu, &mut |_| {}, &JobCtx::detached()).expect("optimize")
}

/// A bridge symmetric in x: both end faces clamped, a line load down at mid-span on top.
fn bridge(dims: [u32; 3]) -> (DesignGrid, VoxelCase) {
    let g = grid_with(frame(dims, [1.0; 3]), |_| Cell::Design, 0.3);
    let f = &g.frame;
    let mut constraints = Vec::new();
    for k in 0..=dims[2] {
        for j in 0..=dims[1] {
            for i in [0, dims[0]] {
                constraints.push((
                    f.node_index([i, j, k]) as u32,
                    NodeConstraint::Fixed { axes: 7 },
                ));
            }
        }
    }
    let loads = (0..=dims[1])
        .map(|j| {
            (
                f.node_index([dims[0] / 2, j, dims[2]]) as u32,
                [0.0, 0.0, -1.0],
            )
        })
        .collect();
    (
        g,
        VoxelCase {
            name: "bridge".into(),
            constraints,
            loads,
            gravity: None,
            weight: 1.0,
        },
    )
}

/// Done-when 3 (whole optimisation): the bridge built along −X is the mirror image of the
/// bridge built along +X. The FE solver's sums are not mirror-symmetric, so the two runs are
/// compared within a tolerance (largest density difference and compliance).
#[test]
fn done_when_3_minus_x_outcome_mirrors_plus_x() {
    let (g, case) = bridge([24, 6, 12]);
    let settings = OptSettings {
        max_iter: 40,
        beta_every: 10,
        preview_every: 0,
        ..OptSettings::default()
    };
    let problem = |build| Problem {
        grid: Arc::new(g.clone()),
        material: unit_material(),
        cases: vec![case.clone()],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(0.3),
        },
        limits: Limits::default(),
        manufacturing: additive(build, 45.0),
        settings: settings.clone(),
    };
    let t0 = Instant::now();
    let plus = run(&problem(PLUS_X));
    let minus = run(&problem(MINUS_X));
    let f = &plus.frame;
    let xp: Vec<f64> = plus.xbar.iter().map(|v| f64::from(*v)).collect();
    let xm: Vec<f64> = minus.xbar.iter().map(|v| f64::from(*v)).collect();
    let mirrored = mirror_x(f, &xp);
    let max_diff = xm
        .iter()
        .zip(&mirrored)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    let mean_diff = xm
        .iter()
        .zip(&mirrored)
        .map(|(a, b)| (a - b).abs())
        .sum::<f64>()
        / xm.len() as f64;
    let (cp, cm) = (plus.metrics.compliance[0], minus.metrics.compliance[0]);
    let unmirrored = xm
        .iter()
        .zip(&xp)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    eprintln!(
        "bridge ±X ({:.1} s, {} / {} it.): mirrored max |Δx̄| {max_diff:.2e}, mean {mean_diff:.2e}; \
         compliance {cp:.6} vs {cm:.6} ({:.2e} rel.); unmirrored max |Δx̄| {unmirrored:.3}",
        t0.elapsed().as_secs_f64(),
        plus.history.len(),
        minus.history.len(),
        (cp - cm).abs() / cp
    );
    assert!(max_diff < 1e-3, "mirrored densities differ by {max_diff:e}");
    assert!((cp - cm).abs() / cp < 1e-6);
    // The build direction matters: the unmirrored designs differ.
    assert!(unmirrored > 0.5);
}

// ───────────── the loop ─────────────

/// `validate`: an additive study needs `h_build / h_plane = tan α` (`overhang-aspect`), the
/// pending warning is gone, and the minimum thickness still sets the filter radius.
#[test]
fn validate_checks_the_voxel_aspect() {
    let (g, case) = bridge([8, 4, 6]);
    let mut p = Problem {
        grid: Arc::new(g),
        material: unit_material(),
        cases: vec![case],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(0.3),
        },
        limits: Limits::default(),
        manufacturing: additive(AxisDir::PLUS_Z, 45.0),
        settings: OptSettings::default(),
    };
    let codes_of = |p: &Problem| {
        p.validate(None)
            .into_iter()
            .map(|d| d.code)
            .collect::<Vec<_>>()
    };
    assert!(codes_of(&p).is_empty(), "{:?}", codes_of(&p));
    p.manufacturing = additive(AxisDir::PLUS_Z, 55.0);
    assert!(codes_of(&p).contains(&codes::OVERHANG_ASPECT.to_owned()));
    let mut g = p.grid.as_ref().clone();
    g.frame.h[2] = 55f64.to_radians().tan();
    p.grid = Arc::new(g);
    assert!(codes_of(&p).is_empty(), "{:?}", codes_of(&p));
    assert!(
        (check_aspect(&p.grid.frame, AxisDir::PLUS_Z, 55f64.to_radians()).unwrap()
            - 55f64.to_radians())
        .abs()
            < 1e-12
    );
    // Along X the in-plane sizes (y, z) differ: refused.
    p.manufacturing = additive(PLUS_X, 45.0);
    assert!(codes_of(&p).contains(&codes::OVERHANG_ASPECT.to_owned()));
    // Minimum thickness → filter radius: max(1.5 h_min, t_min / 2).
    p.manufacturing = Manufacturing::Additive {
        build: AxisDir::PLUS_Z,
        overhang: 55f64.to_radians(),
        min_thickness: 4.0,
    };
    assert_eq!(p.filter_radius(), 2.0);
}

/// Solid cells (x̄ ≥ 0.5, design, above the first layer) with no solid cell in their plus
/// stencil below, as a share of the solid design cells (preserves count as support).
fn unsupported_share(o: &Outcome, build: AxisDir) -> f64 {
    let f = &o.frame;
    let a = build.axis.index();
    let solid = |e: usize| o.xbar[e] >= 0.5;
    let (mut total, mut bad) = (0usize, 0usize);
    for e in 0..f.elem_count() {
        if o.cells[e] != Cell::Design || !solid(e) {
            continue;
        }
        total += 1;
        let ijk = f.elem_ijk(e);
        let layer0 = if build.positive {
            ijk[a] == 0
        } else {
            ijk[a] == f.dims[a] - 1
        };
        if layer0 {
            continue;
        }
        let mut below = ijk;
        below[a] = if build.positive {
            ijk[a] - 1
        } else {
            ijk[a] + 1
        };
        let mut supported = solid(f.elem_index(below));
        for (b, _) in f.dims.iter().enumerate().filter(|(b, _)| *b != a) {
            for s in [-1i64, 1] {
                let c = i64::from(below[b]) + s;
                if c < 0 || c >= i64::from(f.dims[b]) {
                    continue;
                }
                let mut q = below;
                q[b] = c as u32;
                supported |= solid(f.elem_index(q));
            }
        }
        if !supported {
            bad += 1;
        }
    }
    bad as f64 / total.max(1) as f64
}

/// The loop with the filter: a cantilever (clamped x = 0 face, load down at the bottom of the
/// tip, Langelaar's setting) built along +Z comes out self-supporting at the voxel level, at a
/// small compliance cost; the unrestricted design has hanging cells (its top chord).
#[test]
fn additive_cantilever_is_self_supporting_at_the_voxel_level() {
    let dims = [32, 4, 16];
    let g = grid_with(frame(dims, [1.0; 3]), |_| Cell::Design, 0.3);
    let f = g.frame.clone();
    let mut constraints = Vec::new();
    for k in 0..=dims[2] {
        for j in 0..=dims[1] {
            constraints.push((
                f.node_index([0, j, k]) as u32,
                NodeConstraint::Fixed { axes: 7 },
            ));
        }
    }
    let loads = (0..=dims[1])
        .map(|j| (f.node_index([dims[0], j, 0]) as u32, [0.0, 0.0, -1.0]))
        .collect();
    let case = VoxelCase {
        name: "tip".into(),
        constraints,
        loads,
        gravity: None,
        weight: 1.0,
    };
    let problem = |m: Manufacturing| Problem {
        grid: Arc::new(g.clone()),
        material: unit_material(),
        cases: vec![case.clone()],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(0.3),
        },
        limits: Limits::default(),
        manufacturing: m,
        settings: OptSettings {
            max_iter: 60,
            beta_every: 10,
            preview_every: 0,
            ..OptSettings::default()
        },
    };
    let t0 = Instant::now();
    let free = run(&problem(Manufacturing::Unrestricted {
        min_thickness: None,
    }));
    let t_free = t0.elapsed().as_secs_f64();
    let t0 = Instant::now();
    let am = run(&problem(additive(AxisDir::PLUS_Z, 45.0)));
    let t_am = t0.elapsed().as_secs_f64();
    let (s_free, s_am) = (
        unsupported_share(&free, AxisDir::PLUS_Z),
        unsupported_share(&am, AxisDir::PLUS_Z),
    );
    eprintln!(
        "cantilever 32×4×16: unrestricted {t_free:.1} s, C {:.4}, unsupported {:.1} %; \
         additive +Z 45° {t_am:.1} s, C {:.4}, unsupported {:.1} %, grey {:.4}, volume {:.4}",
        free.metrics.compliance[0],
        100.0 * s_free,
        am.metrics.compliance[0],
        100.0 * s_am,
        am.history.last().unwrap().grey,
        am.metrics.volume / f.elem_count() as f64
    );
    assert_eq!(
        s_am,
        0.0,
        "additive design: {:.2} % unsupported",
        100.0 * s_am
    );
    // `Optimizer::Auto` runs MMA for additive studies (OC oscillates with the filter): the
    // self-supporting design stays close to the unrestricted one.
    assert!(
        am.metrics.compliance[0] < 1.25 * free.metrics.compliance[0],
        "additive compliance {} vs {}",
        am.metrics.compliance[0],
        free.metrics.compliance[0]
    );
    assert!(am.history.last().unwrap().grey < 0.05);
    assert!(s_free > s_am);
    assert!((am.metrics.volume / f.elem_count() as f64 - 0.3).abs() < 3e-3);
}
