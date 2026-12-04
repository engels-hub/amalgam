//! GEN-14: the CPU f64 voxel FE reference (`fe::VoxelFe` with `Backend::Cpu`).
//!
//! Done-when 1 (Ke symmetry, PSD, six rigid modes, Gauss agreement) is a unit test in
//! `src/fe/h8.rs` (it needs the crate-private 3×3×3 rule). This file covers Done-when 2–6 and
//! the API behaviour. Measured values are written to `tests/golden/topopt/voxel_fe.toml`
//! (checked with tolerances; `AMG_BLESS=1` rewrites it).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]
#![allow(
    clippy::float_cmp,
    reason = "exact zeros and bit-exact comparisons are the point"
)]
#![allow(
    clippy::needless_range_loop,
    reason = "index loops over small fixed dims"
)]

use amg_compute::sparse::{Cholesky, FactorOpts, SymbolicFactor, TripletBuilder};
use amg_core::{Point3, Vec3};
use amg_jobs::JobCtx;
use amg_topopt::TopoptError;
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::fe::{Backend, FeSettings, VoxelFe, VoxelMaterial, h8_stiffness};
use amg_topopt::grid::{Cell, DesignGrid, GridFrame, NO_OWNER};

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

fn solid(dims: [u32; 3], h: [f64; 3]) -> DesignGrid {
    grid_with(dims, h, |_| (Cell::Design, 1.0))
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

/// Nodes of the face `axis = at`, with the bilinear area weight of each (sum = face area).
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

/// Uniform traction `t` (N/mm²) on the face `x = nx`.
fn end_traction(f: &GridFrame, t: [f64; 3]) -> Vec<(u32, [f64; 3])> {
    face(f, 0, f.dims[0])
        .into_iter()
        .map(|(n, w)| (n, t.map(|v| v * w)))
        .collect()
}

fn settings(coarse_dofs: u32) -> FeSettings {
    FeSettings {
        coarse_dofs,
        max_iter: 500,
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

// ───────────── golden file ─────────────

#[derive(Debug, Default, serde::Serialize, serde::Deserialize, PartialEq, Clone)]
struct Golden {
    /// Measured quantity.
    value: f64,
    /// Accepted absolute difference from `value` when checking.
    tol: f64,
    /// What it is.
    note: String,
}

const GOLDEN_HEADER: &str = "\
# GEN-14 golden: CPU f64 voxel FE reference (amg_topopt::fe::VoxelFe, Backend::Cpu).
# Checked by crates/amg-topopt/tests/voxel_fe.rs: each measured value must stay within `tol` of
# `value`. Rewrite with AMG_BLESS=1 (refused in CI).
";

fn golden_path() -> std::path::PathBuf {
    amg_testkit::golden_dir()
        .join("topopt")
        .join("voxel_fe.toml")
}

/// Checks (or with `AMG_BLESS=1` records) `value` under `name`.
fn check_golden(name: &str, value: f64, tol: f64, note: &str) {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _guard = LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let path = golden_path();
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
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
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

// ───────────── Done-when 2: patch test ─────────────

/// Uniform stress σ (Voigt) on a block: consistent face tractions, six rigid-body supports;
/// every element's centroid stress must equal σ.
fn patch_test(coarse_dofs: u32) -> f64 {
    let h = [1.0, 1.3, 0.7];
    let g = solid([4, 4, 4], h);
    let f = &g.frame;
    let sigma = [10.0, -4.0, 6.0, 3.0, -2.0, 1.5];
    let tensor = [
        [sigma[0], sigma[3], sigma[5]],
        [sigma[3], sigma[1], sigma[4]],
        [sigma[5], sigma[4], sigma[2]],
    ];
    let mut loads = Vec::new();
    for axis in 0..3 {
        for (at, sign) in [(0, -1.0), (f.dims[axis], 1.0)] {
            for (n, w) in face(f, axis, at) {
                let t = [0, 1, 2].map(|r| tensor[r][axis] * sign * w);
                loads.push((n, t));
            }
        }
    }
    let [nx, ny, _] = f.dims;
    let case = VoxelCase {
        name: "patch".into(),
        constraints: vec![
            (node(f, [0, 0, 0]), NodeConstraint::Fixed { axes: 7 }),
            (node(f, [nx, 0, 0]), NodeConstraint::Fixed { axes: 6 }),
            (node(f, [0, ny, 0]), NodeConstraint::Fixed { axes: 4 }),
        ],
        loads,
        gravity: None,
        weight: 1.0,
    };
    let mut fe = VoxelFe::new(
        &g,
        material(),
        &[case],
        Backend::Cpu,
        &settings(coarse_dofs),
        &ctx(),
    )
    .unwrap();
    let info = fe.solve(0, 1e-13, &ctx()).unwrap();
    let mut s = vec![[0.0; 6]; f.elem_count()];
    fe.element_stress(0, &mut s).unwrap();
    let scale = sigma.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let mut worst = 0.0f64;
    for st in &s {
        for c in 0..6 {
            worst = worst.max((st[c] - sigma[c]).abs() / scale);
        }
    }
    let mut vm = vec![0.0f32; f.elem_count()];
    fe.element_von_mises(0, &mut vm).unwrap();
    let (a, b, c) = (
        sigma[0] - sigma[1],
        sigma[1] - sigma[2],
        sigma[2] - sigma[0],
    );
    let want = (0.5 * (a * a + b * b + c * c)
        + 3.0 * (sigma[3].powi(2) + sigma[4].powi(2) + sigma[5].powi(2)))
    .sqrt();
    assert!(
        vm.iter()
            .all(|&v| (f64::from(v) - want).abs() < 1e-5 * want)
    );
    eprintln!(
        "patch test (coarse_dofs {coarse_dofs}, levels {:?}): {} PCG iterations, max relative stress error {worst:e}",
        fe.level_cells(),
        info.iterations
    );
    worst
}

#[test]
fn done_when_2_patch_test_gives_exact_stress() {
    // One level: the coarse Cholesky is the whole preconditioner.
    let direct = patch_test(40_000);
    assert!(direct <= 1e-10, "direct: {direct:e}");
    // Two levels (4³ → 2³ cells): MG-preconditioned PCG.
    let mg = patch_test(100);
    assert!(mg <= 1e-10, "multigrid: {mg:e}");
}

// ───────────── Done-when 3: cantilever vs Timoshenko ─────────────

#[test]
fn done_when_3_cantilever_matches_timoshenko() {
    let (l, b, d) = (200u32, 20u32, 20u32);
    let g = solid([l, b, d], [1.0; 3]);
    let f = &g.frame;
    let m = material();
    let load = 1.0; // N, total, −z
    let area = f64::from(b * d);
    let case = VoxelCase {
        name: "tip".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, 0.0, -load / area]),
        gravity: None,
        weight: 1.0,
    };
    let s = FeSettings::default();
    let mut fe = VoxelFe::new(&g, m, &[case], Backend::Cpu, &s, &ctx()).unwrap();
    let info = fe.solve(0, 1e-8, &ctx()).unwrap();
    // Work-conjugate tip deflection: compliance / P = area-weighted mean of u_z on the end.
    let tip = fe.compliance(0) / load;
    let u = fe.displacement_f64(0).unwrap();
    let centre = node(f, [l, b / 2, d / 2]) as usize;
    let tip_centre = -u[3 * centre + 2];
    let (lf, bf, df) = (f64::from(l), f64::from(b), f64::from(d));
    let i = bf * df.powi(3) / 12.0;
    let g_mod = m.e / (2.0 * (1.0 + m.nu));
    let kappa = 10.0 * (1.0 + m.nu) / (12.0 + 11.0 * m.nu);
    let bending = load * lf.powi(3) / (3.0 * m.e * i);
    let shear = load * lf / (kappa * g_mod * bf * df);
    let timoshenko = bending + shear;
    let err = (tip - timoshenko) / timoshenko;
    eprintln!(
        "cantilever {l}×{b}×{d}: levels {:?}, coarse {} DOF, {} PCG iterations in {:.2} s; tip \
         {tip:.6} mm (centre node {tip_centre:.6}), Timoshenko {timoshenko:.6} (bending \
         {bending:.6}, shear {shear:.6}), error {:.3} %",
        fe.level_cells(),
        fe.coarse_dofs(0).unwrap(),
        info.iterations,
        info.seconds,
        100.0 * err
    );
    assert!(
        err.abs() < 0.03,
        "tip deflection off by {:.3} %",
        100.0 * err
    );
    assert!((tip_centre - timoshenko).abs() / timoshenko < 0.03);
    check_golden(
        "cantilever_tip_mm",
        tip,
        1e-6 * tip,
        "200x20x20 cantilever, E 1000, nu 0.3, 1 N tip load: work-conjugate tip deflection, mm",
    );
    check_golden(
        "cantilever_timoshenko_mm",
        timoshenko,
        1e-12,
        "Timoshenko beam (Cowper kappa) tip deflection, mm",
    );
}

// ───────────── Done-when 4: MG-PCG mesh independence ─────────────

/// Iterations from zero to 1e-8 on an n³ cube clamped at x = 0 with a shear traction at
/// x = n (physical size fixed at 64 mm).
fn cube_iterations(n: u32) -> (u32, f64, Vec<[u32; 3]>) {
    let h = 64.0 / f64::from(n);
    let g = solid([n; 3], [h; 3]);
    let f = &g.frame;
    let case = VoxelCase {
        name: "shear".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, 0.0, -1.0]),
        gravity: None,
        weight: 1.0,
    };
    let mut fe = VoxelFe::new(
        &g,
        material(),
        &[case],
        Backend::Cpu,
        &FeSettings::default(),
        &ctx(),
    )
    .unwrap();
    let info = fe.solve(0, 1e-8, &ctx()).unwrap();
    eprintln!(
        "cube {n}³: levels {:?}, coarse {} DOF, {} iterations, {:.2} s",
        fe.level_cells(),
        fe.coarse_dofs(0).unwrap(),
        info.iterations,
        info.seconds
    );
    (info.iterations, info.seconds, fe.level_cells())
}

#[test]
fn done_when_4_mg_pcg_iterations_are_mesh_independent() {
    let (i32_, _, _) = cube_iterations(32);
    let (i64_, _, _) = cube_iterations(64);
    let (i128, s128, levels) = cube_iterations(128);
    eprintln!("MG-PCG iterations to 1e-8: 32³ {i32_}, 64³ {i64_}, 128³ {i128} ({s128:.1} s)");
    assert_eq!(levels.len(), 4, "{levels:?}");
    assert!(
        f64::from(i128) < 1.5 * f64::from(i32_),
        "iterations grew from {i32_} (32³) to {i128} (128³)"
    );
    check_golden(
        "mg_iterations_32",
        f64::from(i32_),
        0.0,
        "MG-PCG iterations to 1e-8, 32^3 cube",
    );
    check_golden(
        "mg_iterations_64",
        f64::from(i64_),
        0.0,
        "MG-PCG iterations to 1e-8, 64^3 cube",
    );
    check_golden(
        "mg_iterations_128",
        f64::from(i128),
        0.0,
        "MG-PCG iterations to 1e-8, 128^3 cube",
    );
}

// ───────────── Done-when 5: projectors ─────────────

/// Mirror-symmetric density about the y mid-plane of a 16×8×6 beam.
fn sym_density(ijk: [u32; 3]) -> f32 {
    let j = ijk[1].min(7 - ijk[1]);
    let v = pseudo(1, u64::from(ijk[0] * 131 + j * 17 + ijk[2] * 7 + 1))[0];
    (0.05 + 0.95 * v) as f32
}

#[test]
fn done_when_5_symmetry_half_model_matches_full_model() {
    let full = grid_with([16, 8, 6], [1.0; 3], |ijk| (Cell::Design, sym_density(ijk)));
    let half = grid_with([16, 4, 6], [1.0; 3], |ijk| (Cell::Design, sym_density(ijk)));
    // Symmetric loads: x and z mirrored, y antisymmetric (zero on the plane j = 4).
    let load_at = |j: u32, k: u32| -> [f64; 3] {
        let r = pseudo(3, u64::from(j.min(8 - j) * 13 + k + 5));
        let sy = match j.cmp(&4) {
            std::cmp::Ordering::Less => 1.0,
            std::cmp::Ordering::Equal => 0.0,
            std::cmp::Ordering::Greater => -1.0,
        };
        [r[0] - 0.5, sy * (r[1] - 0.5), -1.0 - r[2]]
    };
    let ff = &full.frame;
    let mut full_loads = Vec::new();
    for k in 0..=6 {
        for j in 0..=8 {
            full_loads.push((node(ff, [16, j, k]), load_at(j, k)));
        }
    }
    let full_case = VoxelCase {
        name: "full".into(),
        constraints: clamp_x0(ff),
        loads: full_loads,
        gravity: Some(Vec3::new(0.0, 0.0, -9810.0)),
        weight: 1.0,
    };
    let hf = &half.frame;
    let mut half_loads = Vec::new();
    for k in 0..=6 {
        for j in 0..=4 {
            let l = load_at(j, k);
            let w = if j == 4 { 0.5 } else { 1.0 };
            half_loads.push((node(hf, [16, j, k]), l.map(|v| v * w)));
        }
    }
    let plane: Vec<u32> = (0..=6)
        .flat_map(|k| (0..=16).map(move |i| (i, k)))
        .map(|(i, k)| node(hf, [i, 4, k]))
        .collect();
    let s = settings(300);
    let mut results = Vec::new();
    let mut fe_full = VoxelFe::new(
        &full,
        VoxelMaterial {
            density: 7.85e-9,
            ..material()
        },
        &[full_case],
        Backend::Cpu,
        &s,
        &ctx(),
    )
    .unwrap();
    fe_full.solve(0, 1e-12, &ctx()).unwrap();
    let c_full = fe_full.compliance(0);
    for (label, sym) in [
        (
            "symmetry (Normal n = +y)",
            NodeConstraint::Normal { n: Vec3::Y },
        ),
        (
            "symmetry (Normal n = −2y)",
            NodeConstraint::Normal { n: Vec3::Y * -2.0 },
        ),
        ("fixed y", NodeConstraint::Fixed { axes: 2 }),
    ] {
        let mut constraints = clamp_x0(hf);
        constraints.extend(plane.iter().map(|&n| (n, sym)));
        let case = VoxelCase {
            name: "half".into(),
            constraints,
            loads: half_loads.clone(),
            gravity: Some(Vec3::new(0.0, 0.0, -9810.0)),
            weight: 1.0,
        };
        let mut fe = VoxelFe::new(
            &half,
            VoxelMaterial {
                density: 7.85e-9,
                ..material()
            },
            &[case],
            Backend::Cpu,
            &s,
            &ctx(),
        )
        .unwrap();
        fe.solve(0, 1e-12, &ctx()).unwrap();
        let c_half = fe.compliance(0);
        let rel = (2.0 * c_half - c_full).abs() / c_full;
        eprintln!(
            "{label}: full {c_full:.12e}, 2 × half {:.12e}, rel {rel:e}",
            2.0 * c_half
        );
        assert!(rel < 1e-6, "{label}: relative difference {rel:e}");
        // Plane nodes have no normal displacement.
        let u = fe.displacement_f64(0).unwrap();
        assert!(plane.iter().all(|&n| u[3 * n as usize + 1] == 0.0));
        results.push(c_half);
    }
    // The axis-aligned Normal and Fixed{y} projectors are the same exact mask.
    assert_eq!(results[0].to_bits(), results[2].to_bits());
}

/// Pins and frictionless supports with oblique directions against an independent reduction:
/// the unconstrained stiffness assembled from `h8_stiffness`, each constrained node
/// reduced to its free basis, solved by Cholesky.
#[test]
fn done_when_5_oblique_pin_and_frictionless_match_a_reduced_assembly() {
    let dims = [6u32, 4, 4];
    let h = [1.0, 1.2, 0.9];
    let dens = pseudo(96, 11);
    let g = grid_with(dims, h, |ijk| {
        let e = (ijk[0] + 6 * (ijk[1] + 4 * ijk[2])) as usize;
        (Cell::Design, (0.2 + 0.8 * dens[e]) as f32)
    });
    let f = &g.frame;
    let n_dir = Vec3::new(1.0, -2.0, 0.5);
    let t_dir = Vec3::new(0.3, 1.0, -0.7);
    let mut constraints = Vec::new();
    // x = 0 face: frictionless along an oblique normal on half the nodes, pins elsewhere.
    for (k, (n, _)) in face(f, 0, 0).into_iter().enumerate() {
        constraints.push((
            n,
            if k % 2 == 0 {
                NodeConstraint::Normal { n: n_dir }
            } else {
                NodeConstraint::Line { t: t_dir }
            },
        ));
    }
    // Two combined constraints and a fixed corner remove the remaining rigid motions.
    constraints.push((node(f, [0, 0, 0]), NodeConstraint::Fixed { axes: 7 }));
    constraints.push((node(f, [0, 4, 4]), NodeConstraint::Fixed { axes: 1 }));
    let loads = end_traction(f, [0.4, -0.3, -1.0]);
    let case = VoxelCase {
        name: "oblique".into(),
        constraints: constraints.clone(),
        loads: loads.clone(),
        gravity: None,
        weight: 1.0,
    };
    let m = material();
    let mut fe = VoxelFe::new(&g, m, &[case], Backend::Cpu, &settings(60), &ctx()).unwrap();
    assert!(fe.level_cells().len() >= 2, "{:?}", fe.level_cells());
    fe.solve(0, 1e-13, &ctx()).unwrap();
    let c_voxel = fe.compliance(0);

    // Reference: free basis per node (Gram–Schmidt of the projector's columns).
    let nn = f.node_count();
    let mut cmats: Vec<Vec<[f64; 9]>> = vec![Vec::new(); nn];
    for (n, c) in &constraints {
        cmats[*n as usize].push(c.constrained().unwrap());
    }
    let mut basis: Vec<Vec<[f64; 3]>> = Vec::with_capacity(nn);
    for cs in &cmats {
        // Orthonormal basis of the constrained span, then of its complement.
        let mut con: Vec<[f64; 3]> = Vec::new();
        for c in cs {
            for col in 0..3 {
                let mut v = [c[col], c[3 + col], c[6 + col]];
                for b in &con {
                    let d = v[0] * b[0] + v[1] * b[1] + v[2] * b[2];
                    for k in 0..3 {
                        v[k] -= d * b[k];
                    }
                }
                let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                if l > 1e-8 {
                    con.push(v.map(|x| x / l));
                }
            }
        }
        let mut free = Vec::new();
        for e in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
            let mut v = e;
            for b in con.iter().chain(free.iter()) {
                let d = v[0] * b[0] + v[1] * b[1] + v[2] * b[2];
                for k in 0..3 {
                    v[k] -= d * b[k];
                }
            }
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            if l > 1e-8 {
                free.push(v.map(|x| x / l));
            }
        }
        assert_eq!(con.len() + free.len(), 3);
        basis.push(free);
    }
    let mut offset = vec![0usize; nn + 1];
    for n in 0..nn {
        offset[n + 1] = offset[n] + basis[n].len();
    }
    let ndof = offset[nn];
    let ke = h8_stiffness(h, m.nu);
    let mut t = TripletBuilder::new(ndof);
    for e in 0..f.elem_count() {
        let ijk = f.elem_ijk(e);
        let modulus = m.e * (1e-6 + f64::from(g.initial[e]).powi(3) * (1.0 - 1e-6));
        let nodes: Vec<usize> = [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
            [0, 0, 1],
            [1, 0, 1],
            [1, 1, 1],
            [0, 1, 1],
        ]
        .iter()
        .map(|o| f.node_index([ijk[0] + o[0], ijk[1] + o[1], ijk[2] + o[2]]))
        .collect();
        for (a, &na) in nodes.iter().enumerate() {
            for (b, &nb) in nodes.iter().enumerate() {
                for (p, ba) in basis[na].iter().enumerate() {
                    for (q, bb) in basis[nb].iter().enumerate() {
                        let (ra, rb) = (offset[na] + p, offset[nb] + q);
                        if rb < ra {
                            continue;
                        }
                        let mut v = 0.0;
                        for r in 0..3 {
                            for c in 0..3 {
                                v += ba[r] * ke[3 * a + r][3 * b + c] * bb[c];
                            }
                        }
                        t.push(ra, rb, modulus * v);
                    }
                }
            }
        }
    }
    let k = t.build().unwrap();
    let mut rhs = vec![0.0; ndof];
    for (n, l) in &loads {
        for (p, b) in basis[*n as usize].iter().enumerate() {
            rhs[offset[*n as usize] + p] += b[0] * l[0] + b[1] * l[1] + b[2] * l[2];
        }
    }
    let sym = SymbolicFactor::analyze(&k, &FactorOpts::default()).unwrap();
    let chol = Cholesky::factor(&sym, &k, &ctx()).unwrap();
    let mut x = rhs.clone();
    chol.solve_in_place(&mut x);
    let c_ref: f64 = x.iter().zip(&rhs).map(|(a, b)| a * b).sum();
    let rel = (c_voxel - c_ref).abs() / c_ref;
    eprintln!("oblique supports: voxel {c_voxel:.12e}, reduced assembly {c_ref:.12e}, rel {rel:e}");
    assert!(rel < 1e-8, "relative difference {rel:e}");
    // The displacement of a frictionless node is perpendicular to n; of a pinned node along t.
    let u = fe.displacement_f64(0).unwrap();
    let fc = face(f, 0, 0);
    let (n0, n1) = (fc[2].0 as usize, fc[3].0 as usize);
    let dn = u[3 * n0] * n_dir.x + u[3 * n0 + 1] * n_dir.y + u[3 * n0 + 2] * n_dir.z;
    assert!(dn.abs() < 1e-12, "{dn}");
    let v1 = Vec3::new(u[3 * n1], u[3 * n1 + 1], u[3 * n1 + 2]);
    assert!(v1.cross(t_dir).length() < 1e-12 * v1.length().max(1e-30) + 1e-15);
}

// ───────────── Done-when 6: determinism over thread counts ─────────────

#[test]
fn done_when_6_bit_identical_across_1_4_16_threads() {
    let dims = [20u32, 12, 10];
    let rnd = pseudo(2400, 3);
    let g = grid_with(dims, [1.0, 1.0, 1.5], |ijk| {
        let e = (ijk[0] + 20 * (ijk[1] + 12 * ijk[2])) as usize;
        // A void pocket (inactive nodes) and an obstacle slab.
        if (8..12).contains(&ijk[0]) && (4..8).contains(&ijk[1]) && ijk[2] >= 6 {
            (Cell::Void, 0.0)
        } else if ijk[0] == 15 && ijk[2] < 3 {
            (Cell::Obstacle, 0.0)
        } else {
            (Cell::Design, (0.001 + 0.999 * rnd[e]) as f32)
        }
    });
    let f = g.frame.clone();
    let cases = [
        VoxelCase {
            name: "a".into(),
            constraints: clamp_x0(&f),
            loads: end_traction(&f, [0.0, 0.5, -1.0]),
            gravity: Some(Vec3::new(0.0, 0.0, -9810.0)),
            weight: 1.0,
        },
        VoxelCase {
            name: "b".into(),
            constraints: face(&f, 0, 0)
                .into_iter()
                .map(|(n, _)| {
                    (
                        n,
                        NodeConstraint::Normal {
                            n: Vec3::new(1.0, 0.2, 0.0),
                        },
                    )
                })
                .chain([(node(&f, [0, 0, 0]), NodeConstraint::Fixed { axes: 7 })])
                .chain([(node(&f, [0, 12, 0]), NodeConstraint::Fixed { axes: 4 })])
                .chain([(node(&f, [0, 0, 10]), NodeConstraint::Line { t: Vec3::Z })])
                .collect(),
            loads: end_traction(&f, [1.0, 0.0, 0.0]),
            gravity: None,
            weight: 1.0,
        },
    ];
    let run = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
            .install(|| {
                let mut fe =
                    VoxelFe::new(&g, material(), &cases, Backend::Cpu, &settings(500), &ctx())
                        .unwrap();
                assert_eq!(fe.hierarchies(), 2);
                let mut bits: Vec<u64> = Vec::new();
                let mut its = Vec::new();
                for c in 0..2 {
                    its.push(fe.solve(c, 1e-10, &ctx()).unwrap().iterations);
                    bits.push(fe.compliance(c).to_bits());
                    bits.extend(fe.displacement_f64(c).unwrap().iter().map(|v| v.to_bits()));
                    let mut e = vec![0.0; f.elem_count()];
                    fe.element_energy_f64(c, &mut e).unwrap();
                    bits.extend(e.iter().map(|v| v.to_bits()));
                    let mut vm = vec![0.0f32; f.elem_count()];
                    fe.element_von_mises(c, &mut vm).unwrap();
                    bits.extend(vm.iter().map(|v| u64::from(v.to_bits())));
                }
                // New densities, a warm-started re-solve and an adjoint.
                let x2: Vec<f32> = g.initial.iter().map(|v| (v * 0.7).max(0.0)).collect();
                fe.set_densities(&x2, 3.0).unwrap();
                its.push(fe.solve(0, 1e-10, &ctx()).unwrap().iterations);
                bits.push(fe.compliance(0).to_bits());
                let rhs: Vec<f64> = pseudo(3 * f.node_count(), 9);
                let adj = fe.solve_adjoint_f64(1, &rhs, 1e-10, &ctx()).unwrap();
                bits.extend(adj.iter().map(|v| v.to_bits()));
                (its, bits)
            })
    };
    let (its1, one) = run(1);
    let (its4, four) = run(4);
    let (its16, sixteen) = run(16);
    eprintln!(
        "levels {:?}; iterations 1/4/16 threads: {its1:?} {its4:?} {its16:?}; {} values compared",
        VoxelFe::new(&g, material(), &cases, Backend::Cpu, &settings(500), &ctx())
            .unwrap()
            .level_cells(),
        one.len()
    );
    assert_eq!(its1, its4);
    assert_eq!(its1, its16);
    assert!(one == four, "1 vs 4 threads differ");
    assert!(one == sixteen, "1 vs 16 threads differ");
}

// ───────────── behaviour ─────────────

/// Compliance sensitivity `dc/dx̄_e = −p x̄^{p−1} (E − E_min) uₑᵀKeuₑ` (unit-modulus energy)
/// against central differences: checks `element_energy` and the SIMP moduli.
#[test]
fn element_energy_gives_the_compliance_sensitivity() {
    let dims = [8u32, 4, 4];
    let rnd = pseudo(128, 21);
    let g = grid_with(dims, [1.0; 3], |ijk| {
        let e = (ijk[0] + 8 * (ijk[1] + 4 * ijk[2])) as usize;
        (Cell::Design, (0.3 + 0.6 * rnd[e]) as f32)
    });
    let f = &g.frame;
    let case = VoxelCase {
        name: "s".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, 0.0, -1.0]),
        gravity: None,
        weight: 1.0,
    };
    let m = material();
    let s = settings(100);
    let mut fe = VoxelFe::new(&g, m, &[case], Backend::Cpu, &s, &ctx()).unwrap();
    let penal = 3.0;
    fe.set_densities(&g.initial, penal).unwrap();
    fe.solve(0, 1e-13, &ctx()).unwrap();
    let mut energy = vec![0.0; f.elem_count()];
    fe.element_energy_f64(0, &mut energy).unwrap();
    for e in [0usize, 17, 63, 100, 127] {
        let x = f64::from(g.initial[e]);
        let dc = -penal * x.powf(penal - 1.0) * m.e * (1.0 - s.e_min_ratio) * energy[e];
        let step = 1e-3f32;
        let mut cs = [0.0; 2];
        for (k, sign) in [1.0f32, -1.0].iter().enumerate() {
            let mut xs = g.initial.clone();
            xs[e] += sign * step;
            fe.set_densities(&xs, penal).unwrap();
            fe.solve(0, 1e-13, &ctx()).unwrap();
            cs[k] = fe.compliance(0);
        }
        let h = f64::from(g.initial[e] + step) - f64::from(g.initial[e] - step);
        let fd = (cs[0] - cs[1]) / h;
        let rel = (fd - dc).abs() / dc.abs();
        assert!(
            rel < 1e-5,
            "element {e}: analytic {dc:e}, FD {fd:e}, rel {rel:e}"
        );
    }
}

#[test]
fn adjoint_with_the_load_gives_the_displacement_and_warm_starts_help() {
    let g = solid([16, 8, 8], [1.0; 3]);
    let f = &g.frame;
    let case = VoxelCase {
        name: "c".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, -0.2, -1.0]),
        gravity: None,
        weight: 1.0,
    };
    let loads = case.loads.clone();
    let mut fe = VoxelFe::new(
        &g,
        material(),
        &[case],
        Backend::Cpu,
        &settings(300),
        &ctx(),
    )
    .unwrap();
    let cold = fe.solve(0, 1e-10, &ctx()).unwrap();
    let again = fe.solve(0, 1e-10, &ctx()).unwrap();
    assert_eq!(
        again.iterations, 0,
        "a converged warm start needs no iteration"
    );
    let u = fe.displacement_f64(0).unwrap();
    let mut rhs = vec![0.0; 3 * f.node_count()];
    for (n, l) in &loads {
        for c in 0..3 {
            rhs[3 * *n as usize + c] += l[c];
        }
    }
    let lambda = fe.solve_adjoint_f64(0, &rhs, 1e-10, &ctx()).unwrap();
    let scale = u.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    for (a, b) in lambda.iter().zip(&u) {
        assert!((a - b).abs() < 1e-8 * scale);
    }
    let rhs32: Vec<f32> = rhs.iter().map(|&v| v as f32).collect();
    let l32 = fe.solve_adjoint(0, &rhs32, 1e-6, &ctx()).unwrap();
    assert_eq!(l32.len(), rhs.len());
    // A small density change re-solves faster from the previous solution.
    let x2: Vec<f32> = g.initial.iter().map(|v| v * 0.95).collect();
    fe.set_densities(&x2, 3.0).unwrap();
    let warm = fe.solve(0, 1e-10, &ctx()).unwrap();
    assert!(
        warm.iterations < cold.iterations,
        "warm {} vs cold {}",
        warm.iterations,
        cold.iterations
    );
    let d32 = fe.displacement(0).unwrap();
    assert_eq!(d32.len(), f.node_count());
}

#[test]
fn void_regions_are_inactive_and_gravity_scales_with_density() {
    // A 12×4×4 bar with a void column in the middle half: nodes inside stay at 0.
    let g = grid_with([12, 6, 4], [1.0; 3], |ijk| {
        if ijk[1] >= 4 {
            (Cell::Void, 0.0)
        } else {
            (Cell::Design, 0.5)
        }
    });
    let f = &g.frame;
    let m = VoxelMaterial {
        density: 7.85e-9,
        ..material()
    };
    let case = VoxelCase {
        name: "g".into(),
        constraints: clamp_x0(f)
            .into_iter()
            .filter(|(n, _)| f.node_ijk(*n as usize)[1] <= 4)
            .collect(),
        loads: Vec::new(),
        gravity: Some(Vec3::new(0.0, 0.0, -9810.0)),
        weight: 1.0,
    };
    let mut fe = VoxelFe::new(&g, m, &[case], Backend::Cpu, &settings(200), &ctx()).unwrap();
    fe.solve(0, 1e-10, &ctx()).unwrap();
    let u = fe.displacement_f64(0).unwrap();
    for n in 0..f.node_count() {
        if f.node_ijk(n)[1] >= 5 {
            assert_eq!([u[3 * n], u[3 * n + 1], u[3 * n + 2]], [0.0; 3], "node {n}");
        }
    }
    assert!(fe.compliance(0) > 0.0);
    // Gravity is linear in x̄: with p = 1 (and E_min ≈ 0) K ∝ x̄ and f ∝ x̄, so u is unchanged
    // and the compliance c = fᵀu ∝ x̄.
    let ones: Vec<f32> = g
        .cells
        .iter()
        .map(|c| if *c == Cell::Void { 0.0 } else { 1.0 })
        .collect();
    let halves: Vec<f32> = ones.iter().map(|v| v * 0.5).collect();
    let mut comp = Vec::new();
    for x in [&ones, &halves] {
        fe.set_densities(x, 1.0).unwrap();
        fe.solve(0, 1e-12, &ctx()).unwrap();
        comp.push(fe.compliance(0));
    }
    let ratio = comp[1] / comp[0];
    assert!((ratio - 0.5).abs() < 1e-5, "{ratio}");
}

#[test]
fn invalid_inputs_are_errors() {
    let g = solid([4, 4, 4], [1.0; 3]);
    let f = &g.frame;
    let ok = VoxelCase {
        name: "ok".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, 0.0, -1.0]),
        gravity: None,
        weight: 1.0,
    };
    let s = FeSettings::default();
    let new = |cases: &[VoxelCase], m: VoxelMaterial, s: &FeSettings| {
        VoxelFe::new(&g, m, cases, Backend::Cpu, s, &ctx())
    };
    let unconstrained = VoxelCase {
        name: "free".into(),
        constraints: Vec::new(),
        ..ok.clone()
    };
    assert!(matches!(
        new(&[ok.clone(), unconstrained], material(), &s),
        Err(TopoptError::Unconstrained(n)) if n == "free"
    ));
    assert!(matches!(
        new(&[], material(), &s),
        Err(TopoptError::Invalid(_))
    ));
    let bad_node = VoxelCase {
        loads: vec![(10_000, [1.0, 0.0, 0.0])],
        ..ok.clone()
    };
    assert!(matches!(
        new(&[bad_node], material(), &s),
        Err(TopoptError::Invalid(_))
    ));
    for m in [
        VoxelMaterial {
            e: 0.0,
            ..material()
        },
        VoxelMaterial {
            nu: 0.5,
            ..material()
        },
        VoxelMaterial {
            density: -1.0,
            ..material()
        },
    ] {
        assert!(
            matches!(
                new(std::slice::from_ref(&ok), m, &s),
                Err(TopoptError::Invalid(_))
            ),
            "{m:?}"
        );
    }
    let bad_s = FeSettings {
        e_min_ratio: 0.0,
        ..FeSettings::default()
    };
    assert!(matches!(
        new(std::slice::from_ref(&ok), material(), &bad_s),
        Err(TopoptError::Invalid(_))
    ));
    // A void grid cannot carry load.
    let void = grid_with([4, 4, 4], [1.0; 3], |_| (Cell::Void, 0.0));
    assert!(matches!(
        VoxelFe::new(
            &void,
            material(),
            std::slice::from_ref(&ok),
            Backend::Cpu,
            &s,
            &ctx()
        ),
        Err(TopoptError::EmptySpace(_))
    ));
    // A single pinned node leaves rigid rotations: the coarse factorisation reports it.
    let pinned = VoxelCase {
        constraints: vec![(0, NodeConstraint::Fixed { axes: 7 })],
        ..ok.clone()
    };
    assert!(matches!(
        new(&[pinned], material(), &s),
        Err(TopoptError::NoConvergence(_))
    ));
    let mut fe = new(&[ok], material(), &s).unwrap();
    assert!(matches!(
        fe.set_densities(&[0.5; 3], 3.0),
        Err(TopoptError::Invalid(_))
    ));
    assert!(matches!(
        fe.set_densities(&[1.5; 64], 3.0),
        Err(TopoptError::Invalid(_))
    ));
    assert!(matches!(
        fe.solve(3, 1e-6, &ctx()),
        Err(TopoptError::Invalid(_))
    ));
    assert!(fe.compliance(3).is_nan());
    let mut short = [0.0f32; 3];
    assert!(matches!(
        fe.element_energy(0, &mut short),
        Err(TopoptError::Invalid(_))
    ));
    // Not enough iterations: NoConvergence, not a panic.
    let mut tight = new(
        &[VoxelCase {
            name: "t".into(),
            constraints: clamp_x0(f),
            loads: end_traction(f, [0.0, 0.0, -1.0]),
            gravity: None,
            weight: 1.0,
        }],
        material(),
        &FeSettings {
            max_iter: 1,
            coarse_dofs: 10,
            ..FeSettings::default()
        },
    )
    .unwrap();
    assert!(matches!(
        tight.solve(0, 1e-12, &ctx()),
        Err(TopoptError::NoConvergence(_))
    ));
}

#[test]
fn cancel_is_honoured_and_the_estimate_delegates() {
    let g = solid([8, 8, 8], [1.0; 3]);
    let f = &g.frame;
    let case = VoxelCase {
        name: "c".into(),
        constraints: clamp_x0(f),
        loads: end_traction(f, [0.0, 0.0, -1.0]),
        gravity: None,
        weight: 1.0,
    };
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let cancelled = JobCtx::with_token(token);
    assert!(matches!(
        VoxelFe::new(
            &g,
            material(),
            std::slice::from_ref(&case),
            Backend::Cpu,
            &settings(100),
            &cancelled
        ),
        Err(TopoptError::Cancelled)
    ));
    let mut fe = VoxelFe::new(
        &g,
        material(),
        &[case],
        Backend::Cpu,
        &settings(100),
        &ctx(),
    )
    .unwrap();
    assert!(matches!(
        fe.solve(0, 1e-8, &cancelled),
        Err(TopoptError::Cancelled)
    ));
    assert_eq!(
        VoxelFe::estimate_bytes(f, 1, &FeSettings::default()),
        amg_topopt::fe::estimate_bytes(f, 1, 8)
    );
}

/// Informative (recorded in the GEN-14 log for GEN-03): MG-PCG on a high-contrast SIMP-like
/// field — solid with spherical holes of `x̄ = 0.001` placed in physical coordinates, so every
/// resolution sees the same structure. Growth is bounded loosely (coarse levels averaged from a
/// 10⁹ modulus contrast are the known weak spot of re-discretisation, note §5.3).
#[test]
fn mg_pcg_on_a_high_contrast_field() {
    let mut counts = Vec::new();
    for n in [32u32, 64] {
        let h = 64.0 / f64::from(n);
        let g = grid_with([n; 3], [h; 3], |ijk| {
            let p = ijk.map(|v| (f64::from(v) + 0.5) * h);
            // Holes of radius 9 mm on a 21 mm lattice.
            let q = p.map(|v| (v + 10.5).rem_euclid(21.0) - 10.5);
            let r = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
            (Cell::Design, if r < 9.0 { 0.001 } else { 1.0 })
        });
        let f = &g.frame;
        let case = VoxelCase {
            name: "holes".into(),
            constraints: clamp_x0(f),
            loads: end_traction(f, [0.0, 0.0, -1.0]),
            gravity: None,
            weight: 1.0,
        };
        let mut fe = VoxelFe::new(
            &g,
            material(),
            &[case],
            Backend::Cpu,
            &FeSettings::default(),
            &ctx(),
        )
        .unwrap();
        let info = fe.solve(0, 1e-8, &ctx()).unwrap();
        eprintln!(
            "high-contrast {n}³: levels {:?}, {} iterations, {:.2} s",
            fe.level_cells(),
            info.iterations,
            info.seconds
        );
        counts.push(info.iterations);
    }
    assert!(
        f64::from(counts[1]) < 2.0 * f64::from(counts[0]),
        "{counts:?}"
    );
}
