//! GEN-03: the GPU voxel FE (`fe::VoxelFe` with `Backend::Gpu`) against the GEN-14 CPU f64
//! reference, and its behaviour (warm starts, bit identity, cancel, device loss, memory).
//!
//! Every test needs an adapter: without one it is skipped (failed under `AMG_REQUIRE_GPU=1`).
//! The f32 path is forced with `PrecisionPolicy::ForceF32` and runs on any device (WARP
//! included); the f64 path runs where the device has `SHADER_F64` (S15's local f64 gate,
//! `AMG_WGPU_BACKEND=vulkan`) and is otherwise reported as skipped, or failed under
//! `AMG_REQUIRE_F64=1` / `AMG_COMPUTE_PRECISION=f64`. Test names contain `gpu` (nextest's
//! serial GPU group). Timing bounds apply under `AMG_STRICT_TIMING=1`; grids of 100³ cells and
//! more skip on software adapters.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(clippy::float_cmp, reason = "bit-exact comparisons are the point")]
#![allow(
    clippy::needless_range_loop,
    reason = "index loops over small fixed dims"
)]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_compute::precision::PrecisionPolicy;
use amg_core::{Point3, Vec3};
use amg_jobs::gpu::{Gpu, GpuConfig, wgpu};
use amg_jobs::{CancelToken, JobCtx};
use amg_topopt::TopoptError;
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, FeSettings, VoxelFe, VoxelMaterial, h8_stiffness};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER};

// ───────────── device harness ─────────────

/// The device selected by `AMG_WGPU_BACKEND`, or `None` without an adapter.
fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    let info = gpu.info();
    eprintln!(
        "adapter: {} ({:?}, {:?}, driver {} {}), SHADER_F64: {}",
        info.name,
        info.backend,
        info.device_type,
        info.driver,
        info.driver_info,
        gpu.has(wgpu::Features::SHADER_F64),
    );
    Some(gpu)
}

fn is_software(gpu: &Gpu) -> bool {
    gpu.info().device_type == wgpu::DeviceType::Cpu
}

/// `full` on a hardware adapter, `soft` on a software one (WARP runs the kernels about 50×
/// slower; CI uses it).
fn side(gpu: &Gpu, full: u32, soft: u32) -> u32 {
    if is_software(gpu) { soft } else { full }
}

fn strict_timing() -> bool {
    std::env::var_os("AMG_STRICT_TIMING").is_some()
}

/// The policies to run: F32 always; F64 where the device can (S15 skip/require rule).
fn policies(gpu: &Gpu) -> Vec<PrecisionPolicy> {
    let mut out = vec![PrecisionPolicy::ForceF32];
    let env = PrecisionPolicy::from_env().expect("valid AMG_COMPUTE_PRECISION");
    let require = std::env::var("AMG_REQUIRE_F64").is_ok_and(|v| v == "1")
        || env == PrecisionPolicy::RequireF64;
    let reason = if env == PrecisionPolicy::ForceF32 {
        Some("f64: AMG_COMPUTE_PRECISION=f32")
    } else if !gpu.has(wgpu::Features::SHADER_F64) {
        Some("f64: adapter has no SHADER_F64")
    } else {
        None
    };
    match reason {
        None => out.push(PrecisionPolicy::RequireF64),
        Some(r) if require => panic!("{r} (the f64 case is required here)"),
        Some(r) => eprintln!("SKIP: {r}"),
    }
    out
}

// ───────────── problems ─────────────

fn grid_with(dims: [u32; 3], h: [f64; 3], cell: impl Fn([u32; 3]) -> (Cell, f32)) -> DesignGrid {
    let frame = GridFrame {
        origin: Point3::ZERO,
        h,
        dims,
    };
    let n = frame.elem_count();
    let (cells, initial) = (0..n).map(|e| cell(frame.elem_ijk(e))).unzip();
    DesignGrid {
        frame,
        cells,
        owner: vec![NO_OWNER; n],
        initial,
        symmetry: Vec::new(),
        warnings: Vec::new(),
    }
}

fn material() -> VoxelMaterial {
    VoxelMaterial {
        e: 1000.0,
        nu: 0.3,
        density: 1e-9,
        yield_strength: None,
    }
}

fn node(f: &GridFrame, ijk: [u32; 3]) -> u32 {
    f.node_index(ijk) as u32
}

/// Nodes of the face `axis = at` with their bilinear area weights.
fn face(f: &GridFrame, axis: usize, at: u32) -> Vec<(u32, f64)> {
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    let mut out = Vec::new();
    for v in 0..=f.dims[b] {
        for u in 0..=f.dims[a] {
            let mult = |i: u32, n: u32| if i == 0 || i == n { 1.0 } else { 2.0 };
            let w = f.h[a] * f.h[b] / 4.0 * mult(u, f.dims[a]) * mult(v, f.dims[b]);
            let mut ijk = [0; 3];
            ijk[axis] = at;
            ijk[a] = u;
            ijk[b] = v;
            out.push((node(f, ijk), w));
        }
    }
    out
}

fn clamp_x0(f: &GridFrame) -> Vec<(u32, NodeConstraint)> {
    face(f, 0, 0)
        .into_iter()
        .map(|(n, _)| (n, NodeConstraint::Fixed { axes: 7 }))
        .collect()
}

fn end_traction(f: &GridFrame, t: [f64; 3]) -> Vec<(u32, [f64; 3])> {
    face(f, 0, f.dims[0])
        .into_iter()
        .map(|(n, w)| (n, t.map(|v| v * w)))
        .collect()
}

fn cantilever_case(f: &GridFrame, t: [f64; 3]) -> VoxelCase {
    VoxelCase {
        name: "cantilever".to_owned(),
        constraints: clamp_x0(f),
        loads: end_traction(f, t),
        gravity: None,
        weight: 1.0,
    }
}

fn settings(coarse_dofs: u32, max_iter: u32) -> FeSettings {
    FeSettings {
        coarse_dofs,
        max_iter,
        ..FeSettings::default()
    }
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

/// Deterministic pseudo-random numbers in [0, 1).
fn pseudo(n: usize, seed: u64) -> Vec<f64> {
    let mut s = seed;
    (0..n)
        .map(|_| {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (s >> 11) as f64 / (1u64 << 53) as f64
        })
        .collect()
}

/// A cube of `n³` design cells with random densities in [0.001, 1].
fn random_cube(n: u32, seed: u64) -> DesignGrid {
    let x = pseudo((n as usize).pow(3), seed);
    let frame_n = n;
    grid_with([n; 3], [1.0; 3], |ijk| {
        let e = ijk[0] + frame_n * (ijk[1] + frame_n * ijk[2]);
        (Cell::Design, (0.001 + 0.999 * x[e as usize]) as f32)
    })
}

/// `‖u − u_ref‖_K / ‖u_ref‖_K` with `K` assembled element by element from `h8_stiffness` and
/// the SIMP moduli of `g.initial` (p = 3): an independent check of the energy norm.
fn energy_error(
    g: &DesignGrid,
    m: &VoxelMaterial,
    e_min_ratio: f64,
    u_ref: &[f64],
    u: &[f64],
) -> f64 {
    let f = &g.frame;
    let ke = h8_stiffness(f.h, m.nu);
    const OFFS: [[u32; 3]; 8] = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0],
        [0, 0, 1],
        [1, 0, 1],
        [1, 1, 1],
        [0, 1, 1],
    ];
    let (mut num, mut den) = (0.0, 0.0);
    for e in 0..f.elem_count() {
        if !matches!(g.cells[e], Cell::Design | Cell::Preserve) {
            continue;
        }
        let x = f64::from(g.initial[e]);
        let modulus = m.e * (e_min_ratio + x.powi(3) * (1.0 - e_min_ratio));
        let ijk = f.elem_ijk(e);
        let mut du = [0.0; 24];
        let mut ur = [0.0; 24];
        for (a, o) in OFFS.iter().enumerate() {
            let q = f.node_index([ijk[0] + o[0], ijk[1] + o[1], ijk[2] + o[2]]);
            for c in 0..3 {
                du[3 * a + c] = u[3 * q + c] - u_ref[3 * q + c];
                ur[3 * a + c] = u_ref[3 * q + c];
            }
        }
        let quad = |v: &[f64; 24]| -> f64 {
            let mut s = 0.0;
            for i in 0..24 {
                let mut t = 0.0;
                for j in 0..24 {
                    t += ke[i][j] * v[j];
                }
                s += v[i] * t;
            }
            s
        };
        num += modulus * quad(&du);
        den += modulus * quad(&ur);
    }
    (num / den).sqrt()
}

fn max_rel_diff(a: &[f64], b: &[f64]) -> f64 {
    let scale = b.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    a.iter()
        .zip(b)
        .fold(0.0f64, |m, (x, y)| m.max((x - y).abs()))
        / scale
}

fn new_gpu(
    g: &DesignGrid,
    cases: &[VoxelCase],
    gpu: &Arc<Gpu>,
    policy: PrecisionPolicy,
    s: &FeSettings,
) -> VoxelFe {
    VoxelFe::with_precision(
        g,
        material(),
        cases,
        Backend::Gpu(Arc::clone(gpu)),
        policy,
        s,
        &ctx(),
    )
    .expect("GPU voxel model")
}

// ───────────── Done-when 1 and 6: agreement with the CPU reference ─────────────

/// 64³ cells, random x̄ ∈ [0.001, 1], clamped root, end traction: GPU displacements within
/// 1e-4 of the CPU f64 reference in the relative energy norm, on the f32 path (any device)
/// and the f64 path (devices with SHADER_F64).
#[test]
fn gpu_matches_the_cpu_reference_on_a_64_cube_random_field() {
    let Some(gpu) = gpu() else { return };
    let g = random_cube(64, 7);
    let case = cantilever_case(&g.frame, [0.3, -1.0, 0.5]);
    let s = settings(40_000, 3000);
    let t = Instant::now();
    let mut cpu = VoxelFe::new(
        &g,
        material(),
        std::slice::from_ref(&case),
        Backend::Cpu,
        &s,
        &ctx(),
    )
    .unwrap();
    let ci = cpu.solve(0, 1e-10, &ctx()).unwrap();
    let u_ref = cpu.displacement_f64(0).unwrap();
    eprintln!(
        "CPU f64 reference: {} iterations to {:.2e}, {:.1} s (levels {:?})",
        ci.iterations,
        ci.rel_residual,
        t.elapsed().as_secs_f64(),
        cpu.level_cells()
    );
    for policy in policies(&gpu) {
        let t = Instant::now();
        let mut fe = new_gpu(&g, std::slice::from_ref(&case), &gpu, policy, &s);
        let setup = t.elapsed();
        assert_eq!(fe.level_cells(), cpu.level_cells());
        assert_eq!(fe.coarse_dofs(0), cpu.coarse_dofs(0));
        // The optimisation loop's tolerance first (plain PCG on both paths), then tight.
        // (Skipped on software adapters, where one solve of this size takes minutes.)
        let (loose, e_loose) = if is_software(&gpu) {
            (None, f64::NAN)
        } else {
            let info = fe.solve(0, 1e-4, &ctx()).unwrap();
            let u = fe.displacement_f64(0).unwrap();
            (
                Some(info),
                energy_error(&g, &material(), s.e_min_ratio, &u_ref, &u),
            )
        };
        let tight = fe.solve(0, 1e-8, &ctx()).unwrap();
        let u = fe.displacement_f64(0).unwrap();
        let err = energy_error(&g, &material(), s.e_min_ratio, &u_ref, &u);
        let compl = (fe.compliance(0) - cpu.compliance(0)).abs() / cpu.compliance(0);
        eprintln!(
            "{:?}: setup {:.2} s; to 1e-4: {:?} iterations, {:?} s, energy error {e_loose:.2e}; to 1e-8: {} iterations, {:.3} s, residual {:.2e}, energy error {err:.2e}, compliance difference {compl:.2e}",
            fe.precision(),
            setup.as_secs_f64(),
            loose.as_ref().map(|l| l.iterations),
            loose.as_ref().map(|l| l.seconds),
            tight.iterations,
            tight.seconds,
            tight.rel_residual
        );
        assert!(
            err <= 1e-4,
            "{:?}: energy-norm error {err:e}",
            fe.precision()
        );
        assert!(
            compl <= 1e-4,
            "{:?}: compliance difference {compl:e}",
            fe.precision()
        );
    }
}

/// Oblique frictionless and pin constraints, a void pocket, an obstacle slab, gravity and two
/// cases with different constraint sets (two hierarchies, three levels) on both paths: the
/// displacements, element energies, von Mises stresses and an adjoint match the CPU reference.
#[test]
fn gpu_oblique_constraints_gravity_and_two_hierarchies_match_the_cpu() {
    let Some(gpu) = gpu() else { return };
    let dims = [20, 12, 10];
    let x = pseudo(20 * 12 * 10, 3);
    let g = grid_with(dims, [1.0, 1.2, 0.9], |ijk| {
        let e = (ijk[0] + 20 * (ijk[1] + 12 * ijk[2])) as usize;
        let cell = if (8..12).contains(&ijk[0]) && (4..8).contains(&ijk[1]) && ijk[2] >= 3 {
            Cell::Void
        } else if (14..17).contains(&ijk[0]) && ijk[2] == 0 {
            Cell::Obstacle
        } else {
            Cell::Design
        };
        (cell, (0.001 + 0.999 * x[e]) as f32)
    });
    let f = &g.frame;
    let mut a = cantilever_case(f, [0.0, -0.5, 0.2]);
    a.name = "oblique".to_owned();
    // Frictionless on a tilted plane along the top edge, a pin and a fixed-x support.
    for i in 0..=dims[0] {
        a.constraints.push((
            node(f, [i, dims[1], dims[2]]),
            NodeConstraint::Normal {
                n: Vec3::new(0.3, 1.0, -0.4),
            },
        ));
    }
    a.constraints.push((
        node(f, [dims[0], 0, 0]),
        NodeConstraint::Line {
            t: Vec3::new(0.2, 1.0, -0.7),
        },
    ));
    let b = VoxelCase {
        name: "gravity".to_owned(),
        constraints: face(f, 2, 0)
            .into_iter()
            .filter(|(n, _)| (*n as usize) % 3 != 1)
            .map(|(n, _)| (n, NodeConstraint::Fixed { axes: 7 }))
            .collect(),
        loads: vec![(node(f, [dims[0], dims[1], dims[2]]), [1.0, 0.0, -2.0])],
        gravity: Some(Vec3::new(0.0, 0.0, -9.81e6)),
        weight: 1.0,
    };
    let cases = [a, b];
    let s = settings(200, 2000);
    let mut cpu = VoxelFe::new(&g, material(), &cases, Backend::Cpu, &s, &ctx()).unwrap();
    assert_eq!(cpu.hierarchies(), 2);
    assert!(cpu.level_cells().len() >= 3, "{:?}", cpu.level_cells());
    let n_el = f.elem_count();
    let rhs: Vec<f64> = pseudo(3 * f.node_count(), 11)
        .iter()
        .map(|v| v - 0.5)
        .collect();
    let mut refs = Vec::new();
    for c in 0..2 {
        cpu.solve(c, 1e-11, &ctx()).unwrap();
        let mut en = vec![0.0; n_el];
        cpu.element_energy_f64(c, &mut en).unwrap();
        let mut vm = vec![0.0f32; n_el];
        cpu.element_von_mises(c, &mut vm).unwrap();
        let adj = cpu.solve_adjoint_f64(c, &rhs, 1e-11, &ctx()).unwrap();
        refs.push((
            cpu.displacement_f64(c).unwrap(),
            en,
            vm,
            adj,
            cpu.compliance(c),
        ));
    }
    for policy in policies(&gpu) {
        let mut fe = new_gpu(&g, &cases, &gpu, policy, &s);
        assert_eq!(fe.hierarchies(), 2);
        for c in 0..2 {
            let info = fe.solve(c, 1e-9, &ctx()).unwrap();
            let (u_ref, en_ref, vm_ref, adj_ref, compl) = &refs[c];
            let u = fe.displacement_f64(c).unwrap();
            let du = max_rel_diff(&u, u_ref);
            let mut en = vec![0.0; n_el];
            fe.element_energy_f64(c, &mut en).unwrap();
            let den = max_rel_diff(&en, en_ref);
            let mut vm = vec![0.0f32; n_el];
            fe.element_von_mises(c, &mut vm).unwrap();
            let vmf: Vec<f64> = vm.iter().map(|&v| f64::from(v)).collect();
            let vmr: Vec<f64> = vm_ref.iter().map(|&v| f64::from(v)).collect();
            let dvm = max_rel_diff(&vmf, &vmr);
            let adj = fe.solve_adjoint_f64(c, &rhs, 1e-9, &ctx()).unwrap();
            let dadj = max_rel_diff(&adj, adj_ref);
            let dc = (fe.compliance(c) - compl).abs() / compl.abs();
            eprintln!(
                "{:?} case {c}: {} iterations; max rel. difference u {du:.1e}, energy {den:.1e}, \
                 von Mises {dvm:.1e}, adjoint {dadj:.1e}, compliance {dc:.1e}",
                fe.precision(),
                info.iterations
            );
            for (what, d) in [
                ("u", du),
                ("energy", den),
                ("von Mises", dvm),
                ("adjoint", dadj),
                ("compliance", dc),
            ] {
                assert!(
                    d < 1e-6,
                    "{:?} case {c}: {what} differs by {d:e}",
                    fe.precision()
                );
            }
        }
    }
}

// ───────────── Done-when 4: bit-identical reruns; warm starts ─────────────

fn run_once(gpu: &Arc<Gpu>, policy: PrecisionPolicy) -> (Vec<u64>, Vec<u32>) {
    let g = random_cube(side(gpu, 32, 16), 5);
    let case = cantilever_case(&g.frame, [0.0, -1.0, 0.3]);
    let s = settings(1_000, 2000);
    let mut fe = new_gpu(&g, &[case], gpu, policy, &s);
    let mut iters = Vec::new();
    let mut bits = Vec::new();
    iters.push(fe.solve(0, 1e-4, &ctx()).unwrap().iterations);
    iters.push(fe.solve(0, 1e-7, &ctx()).unwrap().iterations);
    bits.extend(fe.displacement_f64(0).unwrap().iter().map(|v| v.to_bits()));
    // A design change and a warm re-solve.
    let x: Vec<f32> = g.initial.iter().map(|v| (v * 0.97).max(0.001)).collect();
    fe.set_densities(&x, 3.0).unwrap();
    iters.push(fe.solve(0, 1e-4, &ctx()).unwrap().iterations);
    bits.extend(fe.displacement_f64(0).unwrap().iter().map(|v| v.to_bits()));
    bits.push(fe.compliance(0).to_bits());
    (bits, iters)
}

#[test]
fn gpu_two_runs_are_bit_identical() {
    let Some(gpu) = gpu() else { return };
    for policy in policies(&gpu) {
        let (a, ia) = run_once(&gpu, policy);
        let (b, ib) = run_once(&gpu, policy);
        eprintln!("{policy:?}: iterations {ia:?}, {} values", a.len());
        assert_eq!(ia, ib, "{policy:?}: iteration counts differ");
        assert!(a == b, "{policy:?}: the two runs differ");
    }
}

#[test]
fn gpu_warm_starts_and_coarse_sizes() {
    let Some(gpu) = gpu() else { return };
    let g = random_cube(side(&gpu, 32, 16), 9);
    let case = cantilever_case(&g.frame, [0.0, -1.0, 0.0]);
    for policy in policies(&gpu) {
        let s = settings(1_000, 2000);
        let mut fe = new_gpu(&g, std::slice::from_ref(&case), &gpu, policy, &s);
        let cold = fe.solve(0, 1e-4, &ctx()).unwrap();
        // Converged warm start: nothing to do.
        let again = fe.solve(0, 1e-4, &ctx()).unwrap();
        assert!(again.iterations <= 1, "{policy:?}: {}", again.iterations);
        // A 5 % density change re-solves in fewer iterations than from zero.
        let x: Vec<f32> = g.initial.iter().map(|v| (v * 0.95).max(0.001)).collect();
        fe.set_densities(&x, 3.0).unwrap();
        let warm = fe.solve(0, 1e-4, &ctx()).unwrap();
        let mut fresh_grid = g.clone();
        fresh_grid.initial.clone_from(&x);
        let mut fresh = new_gpu(&fresh_grid, std::slice::from_ref(&case), &gpu, policy, &s);
        let from_zero = fresh.solve(0, 1e-4, &ctx()).unwrap();
        eprintln!(
            "{policy:?}: cold {}, converged warm start {}, after a 5 % change warm {} vs from zero {}",
            cold.iterations, again.iterations, warm.iterations, from_zero.iterations
        );
        assert!(warm.iterations < from_zero.iterations, "{policy:?}");
        // set_densities gives the same operator as a fresh model: same answer at 1e-8.
        fe.solve(0, 1e-8, &ctx()).unwrap();
        fresh.solve(0, 1e-8, &ctx()).unwrap();
        let d = max_rel_diff(
            &fe.displacement_f64(0).unwrap(),
            &fresh.displacement_f64(0).unwrap(),
        );
        assert!(d < 1e-6, "{policy:?}: {d:e}");
    }
}

// ───────────── Done-when 5: cancel and device loss ─────────────

/// A random-field model (48³, 20³ on software adapters) and settings for the cancel and
/// device-loss tests.
fn long_problem(gpu: &Gpu) -> (DesignGrid, VoxelCase, FeSettings) {
    let g = random_cube(side(gpu, 48, 20), 13);
    let case = cantilever_case(&g.frame, [0.0, -1.0, 0.0]);
    (g, case, settings(1_000, 100_000))
}

/// Design iterations (a density change, then a solve to 1e-6) until one fails, or 120 s: the
/// error, when it came and when the step that failed began (`set_densities` takes no
/// `JobCtx`, so a cancel during it is seen by the solve after it).
fn iterate_until_error(
    fe: &mut VoxelFe,
    g: &DesignGrid,
    job: &JobCtx,
    start: Instant,
) -> (TopoptError, Duration, Duration) {
    for i in 0u32.. {
        assert!(
            start.elapsed() < Duration::from_secs(120),
            "no error after 120 s"
        );
        let f = 1.0 - 0.02 * (i % 7) as f32;
        let x: Vec<f32> = g.initial.iter().map(|v| (v * f).max(0.001)).collect();
        let began = start.elapsed();
        if let Err(e) = fe.set_densities(&x, 3.0) {
            return (e, start.elapsed(), began);
        }
        let began = start.elapsed();
        if let Err(e) = fe.solve(0, 1e-6, job) {
            return (e, start.elapsed(), began);
        }
    }
    unreachable!()
}

#[test]
fn gpu_cancel_returns_cancelled_within_a_second() {
    let Some(gpu) = gpu() else { return };
    let (g, case, s) = long_problem(&gpu);
    let mut fe = new_gpu(&g, &[case], &gpu, PrecisionPolicy::ForceF32, &s);
    let token = CancelToken::new();
    let job = JobCtx::with_token(token.clone());
    let start = Instant::now();
    let t = token.clone();
    let canceller = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(300));
        t.cancel();
        start.elapsed()
    });
    let (err, end, began) = iterate_until_error(&mut fe, &g, &job, start);
    let cancelled_at = canceller.join().unwrap();
    // From the cancel, or from the start of the solve that saw it.
    let latency = end.saturating_sub(cancelled_at.max(began));
    eprintln!(
        "cancelled at {cancelled_at:?}; the failing step began at {began:?}: `{err}` {latency:?} after the later of the two"
    );
    assert!(matches!(err, TopoptError::Cancelled), "{err:?}");
    assert!(latency < Duration::from_secs(1), "{latency:?}");
    // The model stays usable after a cancel.
    fe.solve(0, 1e-4, &ctx()).unwrap();
    // Cancelled during construction too.
    let token = CancelToken::new();
    token.cancel();
    let r = VoxelFe::with_precision(
        &g,
        material(),
        &[cantilever_case(&g.frame, [0.0, -1.0, 0.0])],
        Backend::Gpu(Arc::clone(&gpu)),
        PrecisionPolicy::ForceF32,
        &s,
        &JobCtx::with_token(token),
    );
    assert!(matches!(r, Err(TopoptError::Cancelled)), "{r:?}");
}

#[test]
fn gpu_device_lost_before_a_solve_is_an_error() {
    let Some(gpu) = gpu() else { return };
    let (g, case, s) = long_problem(&gpu);
    let mut fe = new_gpu(&g, &[case], &gpu, PrecisionPolicy::ForceF32, &s);
    fe.solve(0, 1e-4, &ctx()).unwrap();
    gpu.device().destroy();
    let t = Instant::now();
    let r = fe.solve(0, 1e-8, &ctx());
    eprintln!("lost before the solve: {r:?} after {:?}", t.elapsed());
    assert!(matches!(r, Err(TopoptError::Gpu(_))), "{r:?}");
    let x = vec![0.5f32; g.frame.elem_count()];
    let r = fe.set_densities(&x, 3.0);
    assert!(matches!(r, Err(TopoptError::Gpu(_))), "{r:?}");
    let r = VoxelFe::with_precision(
        &g,
        material(),
        &[cantilever_case(&g.frame, [0.0, -1.0, 0.0])],
        Backend::Gpu(Arc::clone(&gpu)),
        PrecisionPolicy::ForceF32,
        &s,
        &ctx(),
    );
    assert!(matches!(r, Err(TopoptError::Gpu(_))), "{r:?}");
    // Host-side results stay readable.
    assert!(fe.compliance(0).is_finite());
}

#[test]
fn gpu_device_lost_during_a_solve_is_an_error_not_a_hang() {
    let Some(gpu) = gpu() else { return };
    let (g, case, s) = long_problem(&gpu);
    let mut fe = new_gpu(&g, &[case], &gpu, PrecisionPolicy::ForceF32, &s);
    let killer_gpu = Arc::clone(&gpu);
    let start = Instant::now();
    let killer = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(300));
        killer_gpu.device().destroy();
        start.elapsed()
    });
    let (err, end, began) = iterate_until_error(&mut fe, &g, &ctx(), start);
    let lost_at = killer.join().unwrap();
    let latency = end.saturating_sub(lost_at.max(began));
    eprintln!("device destroyed at {lost_at:?}: `{err}` {latency:?} later");
    assert!(matches!(err, TopoptError::Gpu(_)), "{err:?}");
    assert!(latency < Duration::from_secs(5), "{latency:?}");
}

// ───────────── Done-when 2: 1 M voxels from zero to 1e-4 ─────────────

/// The `budget/topopt-solve-1m` problem: a 100³ cantilever (clamped at x = 0, end traction) on
/// a SIMP field (`amg_compute::testprob::simp_field` blobs, x̄ ∈ {0.001, 1}: moduli contrast
/// 10⁶ with p = 3), and the same with uniform x̄ = 0.5.
pub fn solve_1m(
    gpu: &Arc<Gpu>,
    policy: PrecisionPolicy,
    field: &[f32],
    coarse: u32,
) -> (f64, u32, f64, Vec<[u32; 3]>) {
    let g = grid_with([100; 3], [1.0; 3], |ijk| {
        let e = ijk[0] + 100 * (ijk[1] + 100 * ijk[2]);
        (Cell::Design, field[e as usize])
    });
    let case = cantilever_case(&g.frame, [0.0, -1.0, 0.0]);
    let s = settings(coarse, 500);
    let t = Instant::now();
    let mut fe = new_gpu(&g, &[case], gpu, policy, &s);
    let setup = t.elapsed().as_secs_f64();
    let info = fe.solve(0, 1e-4, &ctx()).unwrap();
    (setup, info.iterations, info.seconds, fe.level_cells())
}

#[test]
fn gpu_budget_one_million_voxels_from_zero_to_1e_4() {
    let Some(gpu) = gpu() else { return };
    if is_software(&gpu) {
        eprintln!("SKIP: 100³ cells on a software adapter");
        return;
    }
    let simp = amg_compute::testprob::simp_field(100, 1000.0, 1);
    let uniform = vec![0.5f32; 1_000_000];
    for policy in policies(&gpu) {
        for coarse in [1_000, 10_000, 40_000] {
            for (name, field) in [("SIMP 1e6", &simp), ("uniform 0.5", &uniform)] {
                let (setup, it, secs, levels) = solve_1m(&gpu, policy, field, coarse);
                eprintln!(
                    "{policy:?} coarse ≤ {coarse} DOF ({} levels, coarsest {:?} cells), {name}: \
                     setup {setup:.2} s, solve {it} iterations {secs:.3} s",
                    levels.len(),
                    levels.last().unwrap()
                );
                if strict_timing()
                    && coarse == FeSettings::default().coarse_dofs
                    && name.starts_with("SIMP")
                {
                    assert!(secs < 2.0, "{policy:?}: {secs} s");
                }
            }
        }
    }
}

// ───────────── Done-when 3: 8 M voxels, device memory and time ─────────────

/// Peak reserved and allocated bytes, and the allocations at the allocated peak (label, bytes,
/// count).
type Peak = (u64, u64, Vec<(String, u64, usize)>);

/// Polls wgpu's allocator report every 2 ms and keeps the peak reserved and allocated bytes,
/// and the allocations (by label, largest first) at the allocated peak.
struct MemoryProbe {
    stop: Arc<AtomicBool>,
    handle: std::thread::JoinHandle<Peak>,
}

impl MemoryProbe {
    fn start(gpu: &Arc<Gpu>) -> Option<MemoryProbe> {
        gpu.device().generate_allocator_report()?;
        let stop = Arc::new(AtomicBool::new(false));
        let (s, g) = (Arc::clone(&stop), Arc::clone(gpu));
        let handle = std::thread::spawn(move || {
            let (mut reserved, mut allocated) = (0u64, 0u64);
            let mut at_peak = Vec::new();
            while !s.load(Ordering::SeqCst) {
                if let Some(r) = g.device().generate_allocator_report() {
                    // Device-local memory only: blocks of host-visible buffers (uploads,
                    // readbacks) live in system memory on a discrete GPU.
                    let host = |name: &str| name.contains("Staging") || name.contains("readback");
                    let (mut res, mut alloc) = (0u64, 0u64);
                    for b in &r.blocks {
                        let allocs = &r.allocations[b.allocations.clone()];
                        if allocs.iter().any(|a| host(&a.name)) {
                            continue;
                        }
                        res += b.size;
                        alloc += allocs.iter().map(|a| a.size).sum::<u64>();
                    }
                    reserved = reserved.max(res);
                    if alloc > allocated {
                        allocated = alloc;
                        let mut by: std::collections::BTreeMap<String, (u64, usize)> =
                            std::collections::BTreeMap::new();
                        for a in r.allocations.iter().filter(|a| !host(&a.name)) {
                            let e = by.entry(a.name.clone()).or_default();
                            e.0 += a.size;
                            e.1 += 1;
                        }
                        at_peak = by.into_iter().map(|(k, (b, c))| (k, b, c)).collect();
                        at_peak.sort_by_key(|a| std::cmp::Reverse(a.1));
                        at_peak.truncate(16);
                    }
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            (reserved, allocated, at_peak)
        });
        Some(MemoryProbe { stop, handle })
    }

    fn finish(self) -> Peak {
        self.stop.store(true, Ordering::SeqCst);
        self.handle.join().unwrap()
    }
}

#[test]
fn gpu_eight_million_voxels_fit_in_1_5_gb_and_solve_in_20_s() {
    eight_million(wgpu::MemoryHints::Performance);
}

#[test]
fn gpu_eight_million_voxels_with_the_memory_usage_hint() {
    eight_million(wgpu::MemoryHints::MemoryUsage);
}

fn eight_million(hints: wgpu::MemoryHints) {
    if gpu().is_none() {
        return;
    }
    let gpu = Gpu::new_blocking(&GpuConfig {
        memory_hints: hints.clone(),
        ..GpuConfig::from_env()
    })
    .unwrap();
    eprintln!("memory hints {hints:?}");
    if is_software(&gpu) {
        eprintln!("SKIP: 8 M cells on a software adapter");
        return;
    }
    let base = gpu
        .device()
        .generate_allocator_report()
        .map(|r| (r.total_reserved_bytes, r.total_allocated_bytes));
    // 400 × 200 × 100 cells (8 M), a SIMP blob field.
    let dims = [400u32, 200, 100];
    let blobs = amg_compute::testprob::simp_field(200, 1000.0, 3);
    let g = grid_with(dims, [1.0; 3], |ijk| {
        let e = (ijk[0] / 2) + 200 * (ijk[1] + 200 * (ijk[2] * 2));
        (Cell::Design, blobs[e as usize])
    });
    let case = cantilever_case(&g.frame, [0.0, -1.0, 0.0]);
    let s = FeSettings::default();
    let probe = MemoryProbe::start(&gpu);
    let t = Instant::now();
    let mut fe = new_gpu(&g, &[case], &gpu, PrecisionPolicy::Auto, &s);
    let setup = t.elapsed();
    let info = fe.solve(0, s.rel_tol, &ctx()).unwrap();
    let total = t.elapsed();
    let x: Vec<f32> = g.initial.iter().map(|v| (v * 0.97).max(0.001)).collect();
    let t2 = Instant::now();
    fe.set_densities(&x, 3.0).unwrap();
    let update = t2.elapsed();
    let warm = fe.solve(0, s.rel_tol, &ctx()).unwrap();
    let peak = probe.map(MemoryProbe::finish);
    eprintln!(
        "8 M voxels ({:?}, {} levels {:?}): setup {:.2} s, solve {} iterations {:.2} s, total {:.2} s; \
         set_densities {:.2} s, warm solve {} iterations {:.2} s; device memory before {base:?}, \
         peak reserved / allocated {:?} bytes",
        fe.precision(),
        fe.level_cells().len(),
        fe.level_cells(),
        setup.as_secs_f64(),
        info.iterations,
        info.seconds,
        total.as_secs_f64(),
        update.as_secs_f64(),
        warm.iterations,
        warm.seconds,
        peak.as_ref().map(|p| (p.0, p.1)),
    );
    if let Some((reserved, allocated, top)) = &peak {
        for (name, bytes, count) in top {
            eprintln!("  at the allocated peak: {bytes:>12} bytes in {count:>4} × `{name}`");
        }
        let (base_reserved, base_allocated) = base.unwrap_or((0, 0));
        let reserved = reserved.saturating_sub(base_reserved);
        let allocated = allocated.saturating_sub(base_allocated);
        eprintln!("added by the model: {reserved} bytes reserved, {allocated} bytes allocated");
        // Done-when 3 (amended 2026-12-04, coordinator): the buffers of the model (allocated)
        // fit in 1.5 GB on any device configuration; with the `MemoryUsage` hint (the study's
        // compute device for large grids) the allocator's blocks (reserved) do too. With the
        // default `Performance` hint the 256 MiB blocks hold two 98 MB vectors each, so the
        // reserved figure is ~30 % higher; it is recorded, not asserted.
        assert!(allocated <= 1_500_000_000, "{allocated} bytes allocated");
        if matches!(hints, wgpu::MemoryHints::MemoryUsage) {
            assert!(reserved <= 1_500_000_000, "{reserved} bytes reserved");
        }
    } else {
        eprintln!("no allocator report on this backend: memory not measured");
    }
    if strict_timing() {
        assert!(info.seconds < 20.0, "solve {} s", info.seconds);
    }
}
