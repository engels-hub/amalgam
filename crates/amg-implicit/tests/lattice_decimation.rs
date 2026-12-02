//! IMP-17: default `to_mesh` options (decimation on) on lattice meshes. S08 Done-when: R2 at
//! 0.2 mm with the default options completes in < 2× the raw mesh time (timed under
//! `AMG_STRICT_TIMING=1`), reduces the triangle count by ≥ 30 % within the default tolerance,
//! stays watertight and manifold, and is identical across thread counts. The quarter-scale R2
//! runs the same checks on every test run.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::{
    Backend, GraphBuilder, LatticeNode, MeshOpts, MeshReport, Node, Primitive, Scalar, SdfGraph,
    StrutCell, TpmsKind, TpmsMode, UnitCell, to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::{
    AnalyzeOpts, BoolOp, BvhOpts, DecimateOpts, DecimateTarget, IndexedMesh, MeshSpatial,
    SelfIntersectOpts, analyze, decimate, self_intersections,
};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

const H: f64 = 0.2;

fn opts(decimate: bool) -> MeshOpts {
    let mut o = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(H)
    };
    if !decimate {
        o.decimate_tolerance = None;
    }
    o
}

fn mesh(g: &SdfGraph, o: &MeshOpts) -> (IndexedMesh, MeshReport, f64) {
    let t0 = Instant::now();
    let (m, rep) = to_mesh(g, o, None, &ctx()).expect("to_mesh");
    (m, rep, t0.elapsed().as_secs_f64())
}

/// Closed, manifold, oriented and outward.
fn assert_watertight(m: &IndexedMesh, what: &str) {
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(
        !m.tris.is_empty() && r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted,
        "{what}: closed {} manifold {} oriented {} inverted {}",
        r.is_closed,
        r.is_manifold,
        r.is_oriented,
        r.is_inverted,
    );
}

fn si(m: &IndexedMesh) -> usize {
    let s = MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx()).expect("bvh");
    self_intersections(&s, &SelfIntersectOpts::default(), &ctx())
        .expect("si")
        .len()
}

/// Largest `|f|` at the vertices, edge midpoints and centroids of `m` (the IMP-04 deviation
/// measure), skipping points on the faces of `caps` (where the surface is the bounds).
fn deviation(g: &SdfGraph, m: &IndexedMesh, caps: Option<Aabb3>) -> f64 {
    let mut pts = m.positions.clone();
    for t in &m.tris {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        pts.extend([
            (a + b) * 0.5,
            (b + c) * 0.5,
            (c + a) * 0.5,
            (a + b + c) / 3.0,
        ]);
    }
    if let Some(b) = caps {
        let s = 1e-6 * H;
        pts.retain(|p| {
            !(0..3).any(|k| (p[k] - b.min[k]).abs() <= s || (b.max[k] - p[k]).abs() <= s)
        });
    }
    let mut v = vec![0.0; pts.len()];
    g.eval_batch(&pts, &mut v);
    v.iter().fold(0.0f64, |a, x| a.max(x.abs()))
}

type Bits = (Vec<[u64; 3]>, Vec<[u32; 3]>);

fn bits(m: &IndexedMesh) -> Bits {
    (
        m.positions
            .iter()
            .map(|p| p.to_array().map(f64::to_bits))
            .collect(),
        m.tris.clone(),
    )
}

/// The Done-when checks of one R2 scale, default vs raw options. Returns (raw s, default s).
fn check_r2(scale: f64, what: &str) -> (f64, f64) {
    let g = common::r2_lattice_bracket(scale);
    let (raw, raw_rep, t_raw) = mesh(&g, &opts(false));
    let (m, rep, t_dec) = mesh(&g, &opts(true));
    let tol = 0.5 * H;
    let dev = deviation(&g, &m, None);
    let reduction = 1.0 - m.tris.len() as f64 / raw.tris.len() as f64;
    eprintln!(
        "{what}: raw {} tris {t_raw:.2} s; default {} tris {t_dec:.2} s (decimation {:.2} s, \
         {} chunks reverted), ratio {:.2}, reduction {:.1} %, deviation {dev:.4} mm (tol {tol}), \
         SI {} (raw {})",
        raw.tris.len(),
        m.tris.len(),
        rep.decimation_seconds,
        rep.decimation_reverted_chunks,
        t_dec / t_raw,
        100.0 * reduction,
        rep.self_intersections,
        raw_rep.self_intersections,
    );
    assert!(
        rep.fallback.is_none() && raw_rep.fallback.is_none(),
        "{what}"
    );
    assert_eq!(rep.faces_before_decimation, raw.tris.len(), "{what}");
    assert_eq!(rep.decimated_to, Some(tol), "{what}: decimation kept");
    assert!(reduction >= 0.30, "{what}: reduction {reduction}");
    assert!(dev <= tol, "{what}: deviation {dev} > {tol}");
    assert_watertight(&m, what);
    assert!(
        rep.self_intersections <= raw_rep.self_intersections,
        "{what}: {} intersecting pairs, raw {}",
        rep.self_intersections,
        raw_rep.self_intersections
    );
    assert_eq!(rep.triangles, m.tris.len());
    (t_raw, t_dec)
}

/// R2 at a quarter scale (25 × 15 × 10 mm, same cell, wall and skin) through the default
/// options: decimated within the tolerance, ≥ 30 % fewer triangles, watertight, no added
/// self-intersection; the reported count is the exact MESH-19 count.
#[test]
fn r2_quarter_default_options_decimate_within_tolerance() {
    check_r2(0.25, "R2/4");
    let g = common::r2_lattice_bracket(0.25);
    let (m, rep, _) = mesh(&g, &opts(true));
    assert_eq!(rep.self_intersections, si(&m));
}

/// The default pipeline on a lattice gives bit-identical meshes for 1, 4 and 16 threads.
#[test]
fn r2_quarter_default_options_identical_across_thread_counts() {
    let g = common::r2_lattice_bracket(0.25);
    let run = |n: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(n)
            .build()
            .expect("pool")
            .install(|| bits(&mesh(&g, &opts(true)).0))
    };
    let one = run(1);
    assert!(one == run(4), "1 vs 4 threads");
    assert!(one == run(16), "1 vs 16 threads");
}

fn in_sphere(l: LatticeNode, r: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let l = b.add(Node::Lattice(l)).expect("lattice");
    let s = b.add(Node::Prim(Primitive::Sphere { r })).expect("sphere");
    let root = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: l,
            b: s,
            blend: 0.0,
        })
        .expect("bool");
    b.finish(root).expect("bounded")
}

/// Other lattices through the default options: octet struts in a sphere, and a gyroid network
/// cut by the mesh bounds (flat caps): decimated within the tolerance, watertight, inside the
/// bounds, ≥ 30 % fewer triangles.
#[test]
fn other_lattices_decimate_with_default_options() {
    let octet = in_sphere(
        LatticeNode::strut(
            Arc::new(UnitCell::builtin(StrutCell::Octet)),
            5.0,
            Scalar::Const(0.8),
        ),
        9.0,
    );
    let gyroid = in_sphere(
        LatticeNode::tpms(TpmsKind::Gyroid, TpmsMode::Network, 6.0, Scalar::Const(0.0)),
        12.0,
    );
    // Whole cells (60 × 0.2 mm), so the caps are the faces of `cap`.
    let cap = Aabb3::new(Point3::splat(-6.03), Point3::splat(-6.03 + 60.0 * H));
    for (what, g, bounds) in [
        ("octet struts", octet, None),
        ("gyroid network, capped", gyroid, Some(cap)),
    ] {
        let (raw, raw_rep, _) = mesh(
            &g,
            &MeshOpts {
                bounds,
                ..opts(false)
            },
        );
        let (m, rep, _) = mesh(
            &g,
            &MeshOpts {
                bounds,
                ..opts(true)
            },
        );
        let dev = deviation(&g, &m, bounds);
        eprintln!(
            "{what}: {} -> {} tris, {} reverted, deviation {dev:.4}, SI {} (raw {})",
            raw.tris.len(),
            m.tris.len(),
            rep.decimation_reverted_chunks,
            rep.self_intersections,
            raw_rep.self_intersections
        );
        assert_eq!(rep.decimated_to, Some(0.5 * H), "{what}");
        assert!(m.tris.len() * 10 <= raw.tris.len() * 7, "{what}");
        assert!(dev <= 0.5 * H, "{what}: deviation {dev}");
        assert_watertight(&m, what);
        assert!(
            rep.self_intersections <= raw_rep.self_intersections,
            "{what}"
        );
        if let Some(b) = bounds {
            let a = m.aabb();
            let s = Vec3::splat(1e-9);
            assert!(
                a.min.cmpge(b.min - s).all() && a.max.cmple(b.max + s).all(),
                "{what}: {a:?} outside {b:?}"
            );
        }
    }
}

/// R2 "lattice-bracket" with the default options (decimation on) in < 2× the raw mesh time,
/// ≥ 30 % fewer triangles within the default tolerance, watertight; identical for 4 threads
/// and the whole pool. Runs only with `AMG_STRICT_TIMING=1` (release build): the raw mesh has
/// 13.9 M triangles.
#[test]
fn budget_r2_default_options_within_twice_the_raw_time() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the R2 decimation budget");
        return;
    }
    let (t_raw, t_dec) = check_r2(1.0, "R2");
    assert!(
        t_dec < 2.0 * t_raw,
        "R2 default options {t_dec:.1} s, raw {t_raw:.1} s (limit 2×)"
    );
    let g = common::r2_lattice_bracket(1.0);
    let four = rayon::ThreadPoolBuilder::new()
        .num_threads(4)
        .build()
        .expect("pool")
        .install(|| bits(&mesh(&g, &opts(true)).0));
    assert!(
        four == bits(&mesh(&g, &opts(true)).0),
        "R2: 4 threads vs the pool"
    );
}

/// Why IMP-17 was needed (release, `--run-ignored only`; `AMG_R2_SCALE`, default 0.25):
/// single-piece MESH-07 at 1, 1/2 and 1/4 of the default tolerance on the raw R2, with the
/// checks IMP-04 used to accept a result (deviation at vertices / midpoints / centroids,
/// added intersecting pairs).
#[test]
#[ignore = "measurement, not a check"]
fn measure_single_piece_mesh07_on_r2() {
    let scale: f64 = std::env::var("AMG_R2_SCALE")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.25);
    let g = common::r2_lattice_bracket(scale);
    let (raw, rep, t) = mesh(&g, &opts(false));
    eprintln!(
        "raw: {} tris, SI {}, deviation {:.4}, {t:.2} s",
        raw.tris.len(),
        rep.self_intersections,
        deviation(&g, &raw, None)
    );
    for t in [0.5 * H, 0.25 * H, 0.125 * H] {
        let d = DecimateOpts {
            target: DecimateTarget::MaxError(t),
            preserve_group_borders: false,
            preserve_attributes: false,
            ..DecimateOpts::default()
        };
        let t0 = Instant::now();
        let (dm, _) = decimate(&raw, &d, &ctx()).expect("decimate");
        let secs = t0.elapsed().as_secs_f64();
        let a = analyze(&dm, &AnalyzeOpts::default(), &ctx()).expect("analyze");
        eprintln!(
            "MESH-07 at {t}: {} tris, {secs:.2} s, watertight {}, deviation {:.4}, SI {}",
            dm.tris.len(),
            a.is_watertight(),
            deviation(&g, &dm, None),
            si(&dm)
        );
    }
}
