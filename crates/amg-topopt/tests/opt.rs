//! GEN-04: the SIMP optimisation loop (`opt::optimize`), the density filter and projection.
//!
//! - Done-when 2: 3D cantilever 60×20×4 against `top3d.m` and the 3D MBB half beam 96×32×16
//!   against `top3D125.m` (references: `tests/golden/topopt/ref/*.json`, written by the numpy
//!   ports next to them; see the README there).
//! - Done-when 3: OC and MMA on the same cantilever.
//! - Done-when 4: grey measure with projection.
//! - Done-when 6: symmetric study (mirrored densities bit-identical), two runs and 1/4 threads
//!   bit-identical; the GPU variant is `done_when_6_gpu_*` (skipped without an adapter).
//! - Done-when 7: filter (cone and PDE) and projection sensitivities against central finite
//!   differences (the full chain with symmetry is a unit test in `src/opt/chain.rs`).
//! - API: previews, cancel, validation codes, mass targets, status.
//!
//! Done-when 1 is `tests/mma.rs`, Done-when 5 the bench `benches/topopt_opt.rs`. Measured
//! values go to `tests/golden/topopt/opt.toml` (checked with tolerances; `AMG_BLESS=1`
//! rewrites it).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(clippy::float_cmp, reason = "bit-exact comparisons are the point")]

use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, FeSettings, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER, SymmetryPlane};
use amg_topopt::opt::filter::{
    DensityFilter, ETA, FilterKind, grey_measure, heaviside, heaviside_derivative,
};
use amg_topopt::opt::{
    IterationSummary, Limits, Manufacturing, MassTarget, Objective, OptSettings, Optimizer,
    Outcome, OutcomeStatus, Preview, Problem, codes, optimize,
};
use amg_topopt::{Axis, AxisDir, TopoptError};

// ───────────── helpers ─────────────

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

fn unit_material() -> VoxelMaterial {
    VoxelMaterial {
        e: 1.0,
        nu: 0.3,
        density: 1.0,
        yield_strength: Some(1.0),
    }
}

fn node(f: &GridFrame, ijk: [u32; 3]) -> u32 {
    f.node_index(ijk) as u32
}

/// `top3d.m`'s cantilever: x = 0 face clamped, −1 N in y on each node of the line
/// x = nelx, y = 0, all z.
fn top3d_cantilever(dims: [u32; 3], vf: f32) -> (DesignGrid, VoxelCase) {
    let g = grid_with(dims, [1.0; 3], |_| (Cell::Design, vf));
    let f = &g.frame;
    let mut constraints = Vec::new();
    for k in 0..=dims[2] {
        for j in 0..=dims[1] {
            constraints.push((node(f, [0, j, k]), NodeConstraint::Fixed { axes: 7 }));
        }
    }
    let loads = (0..=dims[2])
        .map(|k| (node(f, [dims[0], 0, k]), [0.0, -1.0, 0.0]))
        .collect();
    let case = VoxelCase {
        name: "cantilever".into(),
        constraints,
        loads,
        gravity: None,
        weight: 1.0,
    };
    (g, case)
}

/// The MBB half beam of the top3D125 port (`tests/golden/topopt/ref/README.md`): u_x = 0 on
/// x = 0 (symmetry), u_y = u_z = 0 on the line x = nelx, y = 0, −1 N in y on each node of the
/// line x = 0, y = nely.
fn mbb_half(dims: [u32; 3], vf: f32) -> (DesignGrid, VoxelCase) {
    let g = grid_with(dims, [1.0; 3], |_| (Cell::Design, vf));
    let f = &g.frame;
    let mut constraints = Vec::new();
    for k in 0..=dims[2] {
        for j in 0..=dims[1] {
            constraints.push((node(f, [0, j, k]), NodeConstraint::Fixed { axes: 1 }));
        }
        constraints.push((node(f, [dims[0], 0, k]), NodeConstraint::Fixed { axes: 6 }));
    }
    let loads = (0..=dims[2])
        .map(|k| (node(f, [0, dims[1], k]), [0.0, -1.0, 0.0]))
        .collect();
    let case = VoxelCase {
        name: "mbb".into(),
        constraints,
        loads,
        gravity: None,
        weight: 1.0,
    };
    (g, case)
}

/// Settings matching the reference codes: p 3, r 1.5, no projection, OC, a fixed number of
/// iterations (`change_tol` 0), E_min 1e-6.
fn reference_settings(iterations: u32) -> OptSettings {
    OptSettings {
        penal: 3.0,
        filter_radius: Some(1.5),
        beta_max: 0.0,
        max_iter: iterations,
        change_tol: 0.0,
        optimizer: Optimizer::Oc,
        preview_every: 0,
        ..OptSettings::default()
    }
}

fn problem(g: DesignGrid, case: VoxelCase, vf: f64, settings: OptSettings) -> Problem {
    Problem {
        grid: Arc::new(g),
        material: unit_material(),
        cases: vec![case],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(vf),
        },
        limits: Limits::default(),
        manufacturing: Manufacturing::Unrestricted {
            min_thickness: None,
        },
        settings,
    }
}

fn run(p: &Problem) -> Outcome {
    optimize(p, Backend::Cpu, &mut |_| {}, &JobCtx::detached()).expect("optimize")
}

fn reference(name: &str) -> serde_json::Value {
    let path = amg_testkit::golden_dir()
        .join("topopt")
        .join("ref")
        .join(name);
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("reference {}: {e}", path.display()));
    serde_json::from_str(&text).expect("reference parses")
}

fn total_volume(o: &Outcome) -> f64 {
    let f = &o.frame;
    f.h[0] * f.h[1] * f.h[2] * f.elem_count() as f64
}

/// The history without wall times (for bit-identity checks).
fn history_bits(h: &[IterationSummary]) -> Vec<[u64; 7]> {
    h.iter()
        .map(|s| {
            [
                u64::from(s.iter),
                s.objective.to_bits(),
                s.mass.to_bits(),
                s.max_constraint.to_bits(),
                s.change.to_bits(),
                s.beta.to_bits(),
                s.grey.to_bits(),
            ]
        })
        .collect()
}

fn xbar_bits(o: &Outcome) -> Vec<u32> {
    o.xbar.iter().map(|v| v.to_bits()).collect()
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

// ───────────── golden file ─────────────

#[derive(Debug, Default, serde::Serialize, serde::Deserialize, PartialEq, Clone)]
struct Golden {
    value: f64,
    tol: f64,
    note: String,
}

const GOLDEN_HEADER: &str = "\
# GEN-04 golden: SIMP optimisation results (amg_topopt::opt::optimize, Backend::Cpu).
# Checked by crates/amg-topopt/tests/opt.rs: each measured value must stay within `tol` of
# `value`. The external references (top3d / top3D125 ports) are in ref/. Rewrite with
# AMG_BLESS=1 (refused in CI).
";

/// Checks (or with `AMG_BLESS=1` records) `value` under `name`.
fn check_golden(name: &str, value: f64, tol: f64, note: &str) {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _guard = LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let path = amg_testkit::golden_dir().join("topopt").join("opt.toml");
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let mut file: toml::Table = toml::from_str(&text).expect("golden file parses");
    let got = Golden {
        value,
        tol,
        note: note.to_owned(),
    };
    if std::env::var_os("AMG_BLESS").is_some_and(|v| v == "1") {
        assert!(
            std::env::var_os("CI").is_none(),
            "blessing is refused in CI"
        );
        file.insert(name.to_owned(), toml::Value::try_from(&got).unwrap());
        let body = toml::to_string(&file).unwrap();
        std::fs::write(&path, format!("{GOLDEN_HEADER}\n{body}")).unwrap();
        return;
    }
    let want: Golden = file
        .get(name)
        .unwrap_or_else(|| panic!("golden case `{name}` missing in {}", path.display()))
        .clone()
        .try_into()
        .expect("golden entry shape");
    assert!(
        (value - want.value).abs() <= want.tol,
        "golden `{name}`: measured {value}, recorded {} ± {}",
        want.value,
        want.tol
    );
}

// ───────────── Done-when 2: references ─────────────

#[test]
fn done_when_2_cantilever_matches_top3d() {
    let r = reference("top3d_cantilever.json");
    let iterations = r["iterations"].as_u64().unwrap() as u32;
    let c_ref = r["compliance_final"].as_f64().unwrap();
    let v_ref = r["volume_final"].as_f64().unwrap();
    assert_eq!(r["settings"]["Emin"].as_f64(), Some(1e-6));
    let (g, case) = top3d_cantilever([60, 20, 4], 0.3);
    let t = std::time::Instant::now();
    let o = run(&problem(g, case, 0.3, reference_settings(iterations)));
    let c = o.metrics.compliance[0];
    let v = o.metrics.volume / total_volume(&o);
    eprintln!(
        "cantilever 60×20×4, {iterations} iterations ({:.1} s): compliance {c:.4} (top3d {c_ref:.4}, {:+.3} %), \
         volume {v:.6} (top3d {v_ref:.6}, {:+.4} %), grey {:.4}",
        t.elapsed().as_secs_f64(),
        100.0 * (c / c_ref - 1.0),
        100.0 * (v / v_ref - 1.0),
        o.history.last().unwrap().grey,
    );
    assert_eq!(o.history.len(), iterations as usize);
    assert_eq!(o.status, OutcomeStatus::IterationLimit);
    assert!((c / c_ref - 1.0).abs() < 0.02, "compliance {c} vs {c_ref}");
    assert!((v / v_ref - 1.0).abs() < 0.001, "volume {v} vs {v_ref}");
    check_golden(
        "cantilever_60x20x4_compliance",
        c,
        1e-3 * c,
        "top3d cantilever, vf 0.3, p 3, r 1.5, no projection, OC, top3d's iteration count",
    );
}

#[test]
fn done_when_2_mbb_half_beam_matches_top3d125() {
    let r = reference("top3d125_mbb.json");
    let iterations = r["iterations"].as_u64().unwrap() as u32;
    let c_ref = r["compliance_final"].as_f64().unwrap();
    let v_ref = r["volume_final"].as_f64().unwrap();
    assert_eq!(r["settings"]["Emin"].as_f64(), Some(1e-6));
    assert_eq!(r["settings"]["ftBC"].as_str(), Some("D"));
    let (g, case) = mbb_half([96, 32, 16], 0.5);
    let t = std::time::Instant::now();
    let o = run(&problem(g, case, 0.5, reference_settings(iterations)));
    let c = o.metrics.compliance[0];
    let v = o.metrics.volume / total_volume(&o);
    eprintln!(
        "MBB half 96×32×16, {iterations} iterations ({:.1} s): compliance {c:.4} (top3D125 {c_ref:.4}, {:+.3} %), \
         volume {v:.6} (top3D125 {v_ref:.6})",
        t.elapsed().as_secs_f64(),
        100.0 * (c / c_ref - 1.0),
    );
    assert!((c / c_ref - 1.0).abs() < 0.02, "compliance {c} vs {c_ref}");
    // top3D125 constrains the mean of the design variables, not of the physical densities.
    assert!((v / v_ref - 1.0).abs() < 1e-3, "volume {v} vs {v_ref}");
    check_golden(
        "mbb_half_96x32x16_compliance",
        c,
        1e-3 * c,
        "top3D125 MBB half beam, vf 0.5, p 3, r 1.5, no projection, OC",
    );
}

// ───────────── Done-when 3: OC vs MMA ─────────────

/// Done-when 3, as amended by the coordinator on 2026-12-05 (pending the owner's review; S14
/// Refinement log): OC and MMA reach different local optima of the cantilever (MMA 2.3 % stiffer
/// without projection, 2.7–2.8 % with it), so the check is that MMA is never meaningfully worse:
/// `C_MMA ≤ 1.02 · C_OC`, both within 0.1 % of the mass target, with and without projection.
#[test]
fn done_when_3_oc_and_mma_agree() {
    let iterations = reference("top3d_cantilever.json")["iterations"]
        .as_u64()
        .unwrap() as u32;
    let (g, case) = top3d_cantilever([60, 20, 4], 0.3);
    let projected = |iters| OptSettings {
        filter_radius: Some(1.5),
        preview_every: 0,
        max_iter: iters,
        ..OptSettings::default()
    };
    for (label, base) in [
        ("no projection", reference_settings(iterations)),
        ("projection", projected(100)),
    ] {
        let oc = run(&problem(g.clone(), case.clone(), 0.3, base.clone()));
        let mut s = base;
        s.optimizer = Optimizer::Mma;
        let mma = run(&problem(g.clone(), case.clone(), 0.3, s));
        let (c_oc, c_mma) = (oc.metrics.compliance[0], mma.metrics.compliance[0]);
        let vol = |o: &Outcome| o.metrics.volume / total_volume(o);
        eprintln!(
            "{label}: OC {c_oc:.4} ({} it., volume {:.5}), MMA {c_mma:.4} ({} it., volume {:.5}): {:+.3} %",
            oc.history.len(),
            vol(&oc),
            mma.history.len(),
            vol(&mma),
            100.0 * (c_mma / c_oc - 1.0)
        );
        assert!(c_mma <= 1.02 * c_oc, "{label}: OC {c_oc}, MMA {c_mma}");
        for (name, o) in [("OC", &oc), ("MMA", &mma)] {
            assert!(
                (vol(o) / 0.3 - 1.0).abs() < 1e-3,
                "{label}: {name} volume fraction {}",
                vol(o)
            );
        }
        if label == "no projection" {
            check_golden(
                "cantilever_60x20x4_mma_compliance",
                c_mma,
                1e-3 * c_mma,
                "the Done-when 2 cantilever with MMA, top3d's iteration count",
            );
        }
    }
}

// ───────────── Done-when 4: grey measure ─────────────

#[test]
fn done_when_4_projection_gives_a_crisp_design() {
    let (g, case) = top3d_cantilever([60, 20, 4], 0.3);
    let s = OptSettings {
        filter_radius: Some(1.5),
        preview_every: 0,
        ..OptSettings::default()
    };
    let o = run(&problem(g.clone(), case.clone(), 0.3, s));
    let last = o.history.last().unwrap();
    let xb: Vec<f64> = o.xbar.iter().map(|v| f64::from(*v)).collect();
    let grey = grey_measure(&xb, &o.cells);
    let plain = run(&problem(g, case, 0.3, reference_settings(100)));
    let grey_plain = plain.history.last().unwrap().grey;
    eprintln!(
        "projection: {} iterations, β {}, status {:?}, final grey {grey:.4} (no projection: {grey_plain:.4}), \
         compliance {:.4} (no projection {:.4}), volume {:.5}",
        o.history.len(),
        last.beta,
        o.status,
        o.metrics.compliance[0],
        plain.metrics.compliance[0],
        o.metrics.volume / total_volume(&o),
    );
    assert!(grey < 0.05, "grey measure {grey}");
    assert!(grey < grey_plain / 3.0);
    assert_eq!(last.beta, 16.0);
    assert!(o.metrics.volume / total_volume(&o) <= 0.3 * 1.001);
    check_golden(
        "cantilever_projection_grey",
        grey,
        0.01,
        "Done-when 4, default settings",
    );
}

// ───────────── Done-when 6: symmetry and determinism ─────────────

/// Full beam 32×8×8 with symmetry planes x = 16 and z = 4, simply supported at both ends,
/// loaded at mid-span; projection on, a preserve pad under the load and a void pocket.
fn symmetric_beam() -> Problem {
    let mut g = grid_with([32, 8, 8], [1.0, 1.0, 1.5], |[i, j, _]| {
        if j == 7 && (14..18).contains(&i) {
            (Cell::Preserve, 1.0)
        } else if j < 2 && (13..19).contains(&i) {
            (Cell::Void, 0.0)
        } else {
            (Cell::Design, 0.4)
        }
    });
    g.symmetry = vec![
        SymmetryPlane {
            axis: Axis::X,
            node_plane: 16,
        },
        SymmetryPlane {
            axis: Axis::Z,
            node_plane: 4,
        },
    ];
    let f = g.frame.clone();
    let mut constraints = Vec::new();
    for k in 0..=8 {
        constraints.push((node(&f, [0, 0, k]), NodeConstraint::Fixed { axes: 6 }));
        constraints.push((node(&f, [32, 0, k]), NodeConstraint::Fixed { axes: 6 }));
    }
    constraints.push((node(&f, [0, 0, 4]), NodeConstraint::Fixed { axes: 7 }));
    let loads = (0..=8)
        .flat_map(|k| (15..=17).map(move |i| (i, k)))
        .map(|(i, k)| (node(&f, [i, 8, k]), [0.3, -1.0, 0.2]))
        .collect();
    let case = VoxelCase {
        name: "3-point bending".into(),
        constraints,
        loads,
        gravity: Some(Vec3::new(0.0, -9810.0, 0.0)),
        weight: 1.0,
    };
    let s = OptSettings {
        max_iter: 12,
        beta_every: 4,
        preview_every: 0,
        ..OptSettings::default()
    };
    let mut p = problem(g, case, 0.35, s);
    p.material.density = 1e-6;
    p
}

#[test]
fn done_when_6_symmetric_study_is_mirror_and_run_identical() {
    let p = symmetric_beam();
    let a = run(&p);
    let f = &a.frame;
    let mut pairs = 0;
    for e in 0..f.elem_count() {
        let [i, j, k] = f.elem_ijk(e);
        for m in [[31 - i, j, k], [i, j, 7 - k], [31 - i, j, 7 - k]] {
            let o = f.elem_index(m);
            assert_eq!(
                a.xbar[e].to_bits(),
                a.xbar[o].to_bits(),
                "{:?} vs {m:?}",
                [i, j, k]
            );
            pairs += 1;
        }
    }
    // Not a trivial field: the loads are not symmetric (x and z components), the densities are.
    let grey = a.history.last().unwrap().grey;
    assert!(grey > 0.0 && a.xbar.iter().any(|v| *v > 0.9) && a.xbar.iter().any(|v| *v < 0.1));
    // Two runs, and runs in pools of 1 and 4 threads, are bit-identical.
    let b = run(&p);
    let one = rayon::ThreadPoolBuilder::new()
        .num_threads(1)
        .build()
        .unwrap()
        .install(|| run(&p));
    let four = rayon::ThreadPoolBuilder::new()
        .num_threads(4)
        .build()
        .unwrap()
        .install(|| run(&p));
    for o in [&b, &one, &four] {
        assert_eq!(xbar_bits(&a), xbar_bits(o));
        assert_eq!(history_bits(&a.history), history_bits(&o.history));
        assert_eq!(a.metrics, o.metrics);
    }
    eprintln!(
        "symmetric beam: {pairs} mirrored pairs bit-identical; 4 runs (default, again, 1 and 4 threads) \
         bit-identical; compliance {:.6e}",
        a.metrics.compliance[0]
    );
}

#[test]
fn done_when_6_gpu_two_runs_are_bit_identical() {
    if !amg_testkit::gpu_available() {
        assert!(
            std::env::var("AMG_REQUIRE_GPU").as_deref() != Ok("1"),
            "AMG_REQUIRE_GPU=1 but no adapter"
        );
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let gpu = amg_jobs::gpu::Gpu::new_blocking(&amg_jobs::gpu::GpuConfig::from_env()).unwrap();
    eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    let p = symmetric_beam();
    let go = || {
        optimize(
            &p,
            Backend::Gpu(Arc::clone(&gpu)),
            &mut |_| {},
            &JobCtx::detached(),
        )
        .expect("optimize on the GPU")
    };
    let (a, b) = (go(), go());
    assert_eq!(xbar_bits(&a), xbar_bits(&b));
    assert_eq!(history_bits(&a.history), history_bits(&b.history));
    let f = &a.frame;
    for e in 0..f.elem_count() {
        let [i, j, k] = f.elem_ijk(e);
        let o = f.elem_index([31 - i, j, 7 - k]);
        assert_eq!(a.xbar[e].to_bits(), a.xbar[o].to_bits());
    }
    // Against the CPU f64 reference: same trajectory up to the loop tolerance.
    let cpu = run(&p);
    let rel = a.metrics.compliance[0] / cpu.metrics.compliance[0] - 1.0;
    eprintln!("GPU vs CPU compliance after 12 iterations: {rel:+.2e}");
    assert!(rel.abs() < 0.01, "{rel}");
}

// ───────────── Done-when 7: sensitivities ─────────────

/// 9×7×5 cells of 1 × 1.3 × 0.8 mm with preserve, void and obstacle cells.
fn mixed_grid() -> DesignGrid {
    grid_with([9, 7, 5], [1.0, 1.3, 0.8], |[i, j, k]| {
        let c = if i == 0 && j < 3 {
            Cell::Preserve
        } else if (4..6).contains(&i) && j == 3 && k == 2 {
            Cell::Void
        } else if i == 8 && k == 4 {
            Cell::Obstacle
        } else {
            Cell::Design
        };
        (c, c.fixed_density().unwrap_or(0.5))
    })
}

/// Central differences of `j` at the design entries listed, against `grad`.
/// Step 1e-4: the PDE filter's solves are accurate to 1e-12, which a smaller step would
/// amplify; the truncation error of the projected case stays below 1e-7.
fn fd_check(
    name: &str,
    x: &[f64],
    grad: &[f64],
    picks: &[usize],
    j: impl Fn(&[f64]) -> f64,
) -> f64 {
    let mut worst: f64 = 0.0;
    for &e in picks {
        let d = 1e-4;
        let mut xp = x.to_vec();
        xp[e] += d;
        let mut xm = x.to_vec();
        xm[e] -= d;
        let fd = (j(&xp) - j(&xm)) / (2.0 * d);
        let rel = (fd - grad[e]).abs() / grad[e].abs().max(1e-3);
        worst = worst.max(rel);
        assert!(
            rel < 1e-5,
            "{name}: element {e}: fd {fd:.12e} adjoint {:.12e} ({rel:.2e})",
            grad[e]
        );
    }
    eprintln!(
        "{name}: worst relative difference {worst:.2e} over {} elements",
        picks.len()
    );
    worst
}

fn design_picks(g: &DesignGrid, count: usize, seed: u64) -> Vec<usize> {
    let design: Vec<usize> = (0..g.cells.len())
        .filter(|e| g.cells[*e] == Cell::Design)
        .collect();
    pseudo(count, seed)
        .iter()
        .map(|r| design[(r * design.len() as f64) as usize])
        .collect()
}

#[test]
fn done_when_7_filter_sensitivities_match_finite_differences() {
    let g = mixed_grid();
    let n = g.cells.len();
    let x: Vec<f64> = pseudo(n, 3).iter().map(|v| 0.05 + 0.9 * v).collect();
    let a: Vec<f64> = pseudo(n, 5).iter().map(|v| v - 0.3).collect();
    let picks = design_picks(&g, 25, 7);
    for (kind, r) in [(FilterKind::Cone, 2.1), (FilterKind::Pde, 4.0)] {
        let f = DensityFilter::new(&g.frame, &g.cells, r).unwrap();
        assert_eq!(f.kind(), kind, "radius {r} with h_min 0.8");
        let filt = |x: &[f64]| {
            let mut out = vec![0.0; n];
            f.apply(x, &mut out);
            out
        };
        // Linear: J = Σ a x̃.
        let j_lin = |x: &[f64]| filt(x).iter().zip(&a).map(|(t, a)| t * a).sum::<f64>();
        let mut grad = vec![0.0; n];
        f.apply_adjoint(&a, &mut grad);
        fd_check(
            &format!("{kind:?} filter, linear"),
            &x,
            &grad,
            &picks,
            j_lin,
        );
        // Through the projection: J = Σ a H(x̃)², β = 8.
        let beta = 8.0;
        let j_proj = |x: &[f64]| {
            filt(x)
                .iter()
                .zip(&a)
                .zip(&g.cells)
                .filter(|(_, c)| **c == Cell::Design)
                .map(|((t, a), _)| a * heaviside(*t, beta, ETA).powi(2))
                .sum::<f64>()
        };
        let xt = filt(&x);
        let d: Vec<f64> = (0..n)
            .map(|e| {
                if g.cells[e] == Cell::Design {
                    a[e] * 2.0
                        * heaviside(xt[e], beta, ETA)
                        * heaviside_derivative(xt[e], beta, ETA)
                } else {
                    0.0
                }
            })
            .collect();
        f.apply_adjoint(&d, &mut grad);
        let worst = fd_check(
            &format!("{kind:?} filter + projection"),
            &x,
            &grad,
            &picks,
            j_proj,
        );
        check_golden(
            &format!("fd_{kind:?}_projection_worst").to_lowercase(),
            worst,
            1e-5,
            "Done-when 7: worst relative FD difference (must stay < 1e-5)",
        );
        // Fixed cells receive nothing; the cone filter is a weighted mean (1 → 1), the PDE
        // filter conserves the total.
        let ones = filt(&vec![1.0; n]);
        for (one, cell) in ones.iter().zip(&g.cells) {
            if *cell != Cell::Design {
                assert_eq!(*one, 0.0);
            } else if kind == FilterKind::Cone {
                assert!((one - 1.0).abs() < 1e-14);
            }
        }
        let masked = |v: &[f64]| {
            (0..n)
                .filter(|e| g.cells[*e] == Cell::Design)
                .map(|e| v[e])
                .sum::<f64>()
        };
        if kind == FilterKind::Pde {
            assert!((masked(&filt(&x)) / masked(&x) - 1.0).abs() < 1e-10);
            assert!((ones.iter().sum::<f64>() / masked(&vec![1.0; n]) - 1.0).abs() < 1e-10);
        }
    }
}

#[test]
fn done_when_7_projection_derivative_matches_finite_differences() {
    let mut worst: f64 = 0.0;
    for beta in [1.0, 2.0, 4.0, 8.0, 16.0, 32.0] {
        for i in 0..=40 {
            let x = f64::from(i) / 40.0;
            let d = 1e-6;
            let fd = (heaviside(x + d, beta, ETA) - heaviside(x - d, beta, ETA)) / (2.0 * d);
            let an = heaviside_derivative(x, beta, ETA);
            let rel = (fd - an).abs() / an.abs().max(1e-3);
            worst = worst.max(rel);
            assert!(rel < 1e-5, "β {beta}, x {x}: {fd} vs {an}");
        }
        assert!(heaviside(0.0, beta, ETA).abs() < 1e-15);
        assert!((heaviside(1.0, beta, ETA) - 1.0).abs() < 1e-15);
        assert!((heaviside(ETA, beta, ETA) - 0.5).abs() < 1e-15);
    }
    eprintln!("projection derivative: worst relative difference {worst:.2e}");
}

/// The PDE filter is the cone's large-radius substitute: on a field with structure larger
/// than the radius both give similar averages; the cone's stencil size matches the note.
#[test]
fn filter_kinds_and_stencils() {
    let g = grid_with([24, 24, 24], [1.0; 3], |_| (Cell::Design, 0.5));
    let cone = DensityFilter::new(&g.frame, &g.cells, 1.5).unwrap();
    assert_eq!((cone.kind(), cone.stencil_len()), (FilterKind::Cone, 19));
    let r4 = DensityFilter::new(&g.frame, &g.cells, 4.0).unwrap();
    assert_eq!(r4.kind(), FilterKind::Cone);
    assert!(r4.stencil_len() <= 257, "{}", r4.stencil_len());
    let pde = DensityFilter::new(&g.frame, &g.cells, 4.01).unwrap();
    assert_eq!(pde.kind(), FilterKind::Pde);
    let cone5 = DensityFilter::with_kind(&g.frame, &g.cells, 5.0, FilterKind::Cone).unwrap();
    let pde5 = DensityFilter::with_kind(&g.frame, &g.cells, 5.0, FilterKind::Pde).unwrap();
    let n = g.cells.len();
    let x: Vec<f64> = (0..n)
        .map(|e| {
            let [i, j, k] = g.frame.elem_ijk(e);
            if (i / 8 + j / 8 + k / 8) % 2 == 0 {
                1.0
            } else {
                0.0
            }
        })
        .collect();
    let (mut a, mut b) = (vec![0.0; n], vec![0.0; n]);
    cone5.apply(&x, &mut a);
    pde5.apply(&x, &mut b);
    let diff = a.iter().zip(&b).map(|(a, b)| (a - b).abs()).sum::<f64>() / n as f64;
    eprintln!("cone vs PDE at r = 5 on 8-cell blocks: mean |Δ| {diff:.4}");
    assert!(diff < 0.08, "{diff}");
    assert!(DensityFilter::new(&g.frame, &g.cells, 0.0).is_err());
    assert!(DensityFilter::new(&g.frame, &g.cells[1..], 1.5).is_err());
}

// ───────────── API ─────────────

#[test]
fn previews_progress_and_history() {
    let (g, case) = top3d_cantilever([12, 6, 4], 0.4);
    let s = OptSettings {
        max_iter: 9,
        preview_every: 3,
        ..OptSettings::default()
    };
    let p = problem(g, case, 0.4, s);
    let mut previews: Vec<Preview> = Vec::new();
    let o = optimize(
        &p,
        Backend::Cpu,
        &mut |pv| previews.push(pv),
        &JobCtx::detached(),
    )
    .unwrap();
    assert_eq!(
        previews.iter().map(|p| p.iter).collect::<Vec<_>>(),
        [3, 6, 9]
    );
    assert!(
        previews
            .iter()
            .all(|p| p.xbar.len() == o.frame.elem_count())
    );
    assert_eq!(o.history.len(), 9);
    assert_eq!(
        o.history.iter().map(|h| h.iter).collect::<Vec<_>>(),
        (1..=9).collect::<Vec<_>>()
    );
    // β doubles every 20 iterations by default, or once the change is small.
    assert_eq!(o.history[0].beta, 1.0);
    assert!(
        o.history
            .iter()
            .all(|h| h.max_constraint <= 1e-3 || h.iter == 1)
    );
    assert!(
        o.history
            .windows(2)
            .all(|w| w[1].objective < w[0].objective * 1.2)
    );
    assert!(o.snapshots.is_empty());
}

#[test]
fn cancel_returns_cancelled() {
    let (g, case) = top3d_cantilever([12, 6, 4], 0.4);
    let p = problem(g, case, 0.4, OptSettings::default());
    let token = CancelToken::new();
    token.cancel();
    let r = optimize(&p, Backend::Cpu, &mut |_| {}, &JobCtx::with_token(token));
    assert!(matches!(r, Err(TopoptError::Cancelled)), "{r:?}");
    // Cancel from the preview callback during the run.
    let token = CancelToken::new();
    let ctx = JobCtx::with_token(token.clone());
    let s = OptSettings {
        preview_every: 2,
        ..OptSettings::default()
    };
    let p = problem(p.grid.as_ref().clone(), p.cases[0].clone(), 0.4, s);
    let mut seen = 0;
    let r = optimize(
        &p,
        Backend::Cpu,
        &mut |_| {
            seen += 1;
            token.cancel();
        },
        &ctx,
    );
    assert!(matches!(r, Err(TopoptError::Cancelled)));
    assert_eq!(seen, 1);
}

#[test]
fn converges_with_status_and_metrics() {
    let (g, case) = top3d_cantilever([16, 8, 4], 0.4);
    let s = OptSettings {
        max_iter: 300,
        beta_max: 0.0,
        preview_every: 0,
        ..OptSettings::default()
    };
    let o = run(&problem(g, case, 0.4, s));
    let last = o.history.last().unwrap();
    eprintln!(
        "converged after {} iterations, status {:?}, metrics {:?}",
        o.history.len(),
        o.status,
        o.metrics
    );
    assert_eq!(o.status, OutcomeStatus::Converged);
    assert!(o.history.len() < 300);
    assert!(o.history.iter().rev().take(3).all(|h| h.change < 0.01));
    assert!(last.max_constraint <= 0.01);
    let m = &o.metrics;
    assert!((m.volume / total_volume(&o) - 0.4).abs() < 1e-3);
    assert_eq!(m.mass, m.volume * 1.0);
    assert!(m.max_von_mises[0] > 0.0 && m.max_displacement[0] > 0.0);
    assert_eq!(m.min_safety_factor, 1.0 / m.max_von_mises[0]);
    assert!(m.first_frequency_hz.is_none());
}

#[test]
fn mass_targets_account_for_preserves() {
    // 12×6×4 = 288 cells: 24 preserve, 264 design.
    let (mut g, case) = top3d_cantilever([12, 6, 4], 0.3);
    for e in 0..g.cells.len() {
        let [i, j, _] = g.frame.elem_ijk(e);
        if i == 11 && j < 6 {
            g.cells[e] = Cell::Preserve;
            g.initial[e] = 1.0;
        }
    }
    let s = OptSettings {
        max_iter: 6,
        preview_every: 0,
        ..OptSettings::default()
    };
    let mut p = problem(g, case, 0.3, s);
    p.material.density = 2.5e-9;
    let o = run(&p);
    // Fraction of the design-space (design + preserve) mass.
    assert!(
        (o.metrics.volume / 288.0 - 0.3).abs() < 1e-4,
        "{}",
        o.metrics.volume
    );
    p.objective = Objective::MaxStiffness {
        mass_target: MassTarget::Absolute(100.0 * 2.5e-9),
    };
    let o = run(&p);
    assert!(
        (o.metrics.volume - 100.0).abs() < 1e-2,
        "{}",
        o.metrics.volume
    );
    assert!((o.metrics.mass - 100.0 * 2.5e-9).abs() < 1e-12);
    // Preserve cells stay solid.
    assert!(
        o.cells
            .iter()
            .zip(o.xbar.iter())
            .all(|(c, x)| *c != Cell::Preserve || *x == 1.0)
    );
    // A target below the preserve mass is refused.
    p.objective = Objective::MaxStiffness {
        mass_target: MassTarget::Absolute(20.0 * 2.5e-9),
    };
    let codes_of = |p: &Problem| {
        p.validate(None)
            .into_iter()
            .map(|d| d.code)
            .collect::<Vec<_>>()
    };
    assert!(codes_of(&p).contains(&codes::INVALID_MASS_TARGET.to_owned()));
    assert!(
        matches!(run_err(&p), TopoptError::Invalid(m) if m.contains(codes::INVALID_MASS_TARGET))
    );
}

fn run_err(p: &Problem) -> TopoptError {
    optimize(p, Backend::Cpu, &mut |_| {}, &JobCtx::detached()).unwrap_err()
}

#[test]
fn pde_filter_inside_the_loop() {
    let (g, case) = top3d_cantilever([24, 8, 4], 0.4);
    let s = OptSettings {
        filter_radius: Some(5.0),
        max_iter: 8,
        preview_every: 0,
        ..OptSettings::default()
    };
    let o = run(&problem(g, case, 0.4, s));
    assert!(o.metrics.compliance[0].is_finite());
    assert!((o.metrics.volume / total_volume(&o) - 0.4).abs() < 1e-3);
}

#[test]
fn validate_names_each_problem() {
    let (g, case) = top3d_cantilever([8, 4, 4], 0.4);
    let base = problem(g, case, 0.4, OptSettings::default());
    let codes_of = |p: &Problem, avail: Option<u64>| {
        p.validate(avail)
            .into_iter()
            .map(|d| (d.code, d.severity))
            .collect::<Vec<_>>()
    };
    assert!(codes_of(&base, Some(u64::MAX)).is_empty());
    let has = |p: &Problem, code: &str| codes_of(p, Some(1_000)).iter().any(|(c, _)| c == code);
    let mut p = base.clone();
    p.cases[0].constraints.clear();
    assert!(has(&p, codes::NO_CONSTRAINTS));
    let mut p = base.clone();
    p.cases.clear();
    assert!(has(&p, codes::NO_LOAD_CASE));
    let mut p = base.clone();
    p.objective = Objective::MinMass;
    p.material.yield_strength = None;
    assert!(has(&p, codes::NO_YIELD) && has(&p, codes::MIN_MASS_PENDING));
    let mut p = base.clone();
    p.manufacturing = Manufacturing::Additive {
        build: AxisDir::PLUS_Z,
        overhang: 70f64.to_radians(),
        min_thickness: 2.0,
    };
    assert!(has(&p, codes::OVERHANG_ANGLE) && has(&p, codes::OVERHANG_ASPECT));
    assert!(
        !has(&p, codes::OVERHANG_FILTER_PENDING),
        "GEN-06 applies the filter"
    );
    let mut g = base.grid.as_ref().clone();
    g.symmetry = vec![SymmetryPlane {
        axis: Axis::Z,
        node_plane: 2,
    }];
    let mut p = base.clone();
    p.grid = Arc::new(g);
    p.manufacturing = Manufacturing::additive_default();
    assert!(has(&p, codes::SYMMETRY_ACROSS_BUILD));
    assert!(has(&base, codes::MEMORY));
    let mut p = base.clone();
    p.settings.penal = 0.5;
    assert!(has(&p, codes::INVALID_SETTINGS));
    let mut p = base.clone();
    p.objective = Objective::MaxStiffness {
        mass_target: MassTarget::Fraction(1.5),
    };
    assert!(has(&p, codes::INVALID_MASS_TARGET));
    let mut p = base.clone();
    p.grid = Arc::new(grid_with([8, 4, 4], [1.0; 3], |_| (Cell::Void, 0.0)));
    assert!(has(&p, codes::NO_DESIGN_CELLS));
    let mut p = base.clone();
    p.settings.robust = Some(amg_topopt::opt::Robust {
        eta_delta: 0.1,
        max_member: None,
    });
    p.limits.max_displacement = Some(1.0);
    assert!(has(&p, codes::ROBUST_PENDING) && has(&p, codes::LIMIT_PENDING));
    // Warnings do not block; errors do.
    let mut p = base.clone();
    p.manufacturing = Manufacturing::additive_default();
    p.settings.max_iter = 2;
    assert!(optimize(&p, Backend::Cpu, &mut |_| {}, &JobCtx::detached()).is_ok());
    let mut p = base.clone();
    p.objective = Objective::MinMass;
    assert!(matches!(run_err(&p), TopoptError::Invalid(_)));
    // Minimum thickness sets the default filter radius.
    let mut p = base;
    p.settings.filter_radius = None;
    assert_eq!(p.filter_radius(), 1.5);
    p.manufacturing = Manufacturing::Unrestricted {
        min_thickness: Some(5.0),
    };
    assert_eq!(p.filter_radius(), 2.5);
    let _ = FeSettings::default();
}
