//! IMP-04: `to_mesh` (dual contouring with a MESH-17 fallback), S08 Done-when:
//! fuzz (closed, oriented, manifold; fallback ≤ 1 %), primitive corpus without
//! self-intersections, Hausdorff to analytic sphere and torus, sharp box edges and corners
//! (graph and `MeshSdf`), goldens, thread-count determinism. GPU tests carry `gpu` in their
//! name and skip without an adapter (fail under `AMG_REQUIRE_GPU=1`).

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;

use amg_core::{Aabb3, Point3, Quat, Transform, Vec3};
use amg_implicit::{
    Backend, GpuEvaluator, GraphBuilder, ImplicitError, MeshFallback, MeshOpts, MeshReport,
    MeshSdf, Node, NodeId, Primitive, SdfGraph, Similarity, to_mesh,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{AnalyzeOpts, BoolOp, IndexedMesh, analyze};
use amg_testkit::TriSoup;
use common::Rng;
use common::csg::{self, CsgOpts};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn single(p: Primitive) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let id = b.add(Node::Prim(p)).expect("node");
    b.finish(id).expect("bounded")
}

fn placed(p: Primitive, rigid: Transform) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let id = b.add(Node::Prim(p)).expect("node");
    let id = b
        .add(Node::Xform {
            child: id,
            xf: Similarity { rigid, scale: 1.0 },
        })
        .expect("xform");
    b.finish(id).expect("bounded")
}

fn raw_opts(h: f64) -> MeshOpts {
    MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    }
}

fn cpu_opts(h: f64) -> MeshOpts {
    MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    }
}

fn mesh(g: &SdfGraph, o: &MeshOpts) -> (IndexedMesh, MeshReport) {
    to_mesh(g, o, None, &ctx()).expect("to_mesh")
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

/// Closed, manifold, oriented and outward (or empty). Returns the MESH-02 report.
fn assert_watertight(m: &IndexedMesh, what: &str) -> Option<amg_mesh::AnalysisReport> {
    if m.tris.is_empty() {
        return None;
    }
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(
        r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted,
        "{what}: closed {} manifold {} oriented {} inverted {} (boundary {}, nm edges {}, nm verts {}, conflicts {})",
        r.is_closed,
        r.is_manifold,
        r.is_oriented,
        r.is_inverted,
        r.boundary_edges,
        r.non_manifold_edges.len(),
        r.non_manifold_vertices.len(),
        r.orientation_conflicts
    );
    Some(r)
}

/// Points on the triangles: corners, edge midpoints, centroid and a 3×3 barycentric grid.
fn mesh_samples(m: &IndexedMesh) -> Vec<Point3> {
    let mut out = Vec::with_capacity(m.tris.len() * 10);
    for t in &m.tris {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        out.extend([
            a,
            (a + b) * 0.5,
            (b + c) * 0.5,
            (c + a) * 0.5,
            (a + b + c) / 3.0,
        ]);
        for (u, v) in [(0.2, 0.2), (0.6, 0.2), (0.2, 0.6), (0.4, 0.4)] {
            out.push(a + (b - a) * u + (c - a) * v);
        }
    }
    out
}

/// Two-sided Hausdorff between a mesh and an analytic surface: mesh → surface through the
/// exact SDF, surface → mesh through closest points from `surface` samples.
fn hausdorff_analytic(m: &IndexedMesh, sdf: impl Fn(Point3) -> f64, surface: &[Point3]) -> f64 {
    let a = mesh_samples(m)
        .iter()
        .map(|&p| sdf(p).abs())
        .fold(0.0f64, f64::max);
    let sp = common::spatial(m.clone());
    let b = surface
        .iter()
        .map(|&p| {
            sp.closest_point(p, f64::INFINITY)
                .expect("closest point")
                .dist_sq
                .sqrt()
        })
        .fold(0.0f64, f64::max);
    a.max(b)
}

fn sphere_points(c: Point3, r: f64, n: usize) -> Vec<Point3> {
    // Fibonacci sphere.
    let ga = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - 2.0 * (i as f64 + 0.5) / n as f64;
            let rr = (1.0 - z * z).sqrt();
            let t = ga * i as f64;
            c + Vec3::new(rr * t.cos(), rr * t.sin(), z) * r
        })
        .collect()
}

fn torus_points(major: f64, minor: f64, n: usize) -> Vec<Point3> {
    let mut rng = Rng(77);
    (0..n)
        .map(|_| {
            let u = rng.range(0.0, std::f64::consts::TAU);
            let v = rng.range(0.0, std::f64::consts::TAU);
            let r = major + minor * v.cos();
            Point3::new(r * u.cos(), r * u.sin(), minor * v.sin())
        })
        .collect()
}

// ── Done-when 1: fuzz ──────────────────────────────────────────────────────────────────

/// A grid-aligned leaf: sphere or box with integer centre and size (cell size 1, integer
/// bounds), so the surface passes through grid points and box faces lie on grid planes.
fn aligned_leaf(b: &mut GraphBuilder, rng: &mut Rng) -> NodeId {
    let c = Vec3::new(
        (rng.below(9) as f64) - 4.0,
        (rng.below(9) as f64) - 4.0,
        (rng.below(9) as f64) - 4.0,
    );
    let p = match rng.below(3) {
        0 => Primitive::Sphere {
            r: 1.0 + rng.below(5) as f64,
        },
        1 => Primitive::Box {
            half: Vec3::new(
                1.0 + rng.below(4) as f64,
                1.0 + rng.below(4) as f64,
                1.0 + rng.below(4) as f64,
            ),
            corner_r: 0.0,
        },
        _ => Primitive::Cylinder {
            r: 1.0 + rng.below(4) as f64,
            half_h: 1.0 + rng.below(4) as f64,
        },
    };
    let id = b.add(Node::Prim(p)).expect("prim");
    b.add(Node::Xform {
        child: id,
        xf: Similarity::translation(c),
    })
    .expect("xform")
}

fn aligned_graph(seed: u64) -> SdfGraph {
    let mut rng = Rng(seed ^ 0x51);
    let mut b = GraphBuilder::new();
    let mut acc = aligned_leaf(&mut b, &mut rng);
    for _ in 0..rng.below(4) {
        let n = aligned_leaf(&mut b, &mut rng);
        let op = match rng.below(4) {
            0 | 1 => BoolOp::Union,
            2 => BoolOp::Difference,
            _ => BoolOp::Intersection,
        };
        acc = b
            .add(Node::Bool {
                op,
                a: acc,
                b: n,
                blend: 0.0,
            })
            .expect("bool");
    }
    b.finish(acc).expect("bounded")
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FuzzKind {
    /// Random CSG (every op), default bounds.
    Csg,
    /// Random CSG cut by bounds inside its box.
    Clipped,
    /// Grid-aligned primitives, integer bounds, sometimes cut.
    Aligned,
}

fn fuzz_case(i: u64) -> (FuzzKind, SdfGraph, MeshOpts) {
    let mut rng = Rng(0xF022 ^ i.wrapping_mul(0x9E37));
    match i % 5 {
        0..=2 => {
            let g = csg::graph(i, &CsgOpts::full(2 + rng.below(10), 40.0));
            let b = g.bounds();
            let h = if b.is_empty() {
                1.0
            } else {
                b.size().max_element() / rng.range(16.0, 40.0)
            };
            (FuzzKind::Csg, g, cpu_opts(h))
        }
        3 => {
            let g = csg::graph(i, &CsgOpts::full(2 + rng.below(10), 40.0));
            let b = g.bounds();
            let h = if b.is_empty() {
                1.0
            } else {
                b.size().max_element() / rng.range(16.0, 40.0)
            };
            let mut o = cpu_opts(h);
            if !b.is_empty() {
                let s = b.size();
                let lo = b.min
                    + s * Vec3::new(
                        rng.range(-0.1, 0.4),
                        rng.range(-0.1, 0.4),
                        rng.range(-0.1, 0.4),
                    );
                let hi = b.max
                    - s * Vec3::new(
                        rng.range(-0.1, 0.4),
                        rng.range(-0.1, 0.4),
                        rng.range(-0.1, 0.4),
                    );
                o.bounds = Some(Aabb3::new(lo, hi.max(lo + Vec3::splat(2.0 * h))));
            }
            (FuzzKind::Clipped, g, o)
        }
        _ => {
            let g = aligned_graph(i);
            let mut o = cpu_opts(1.0);
            let e = (2 + rng.below(8)) as f64;
            o.bounds = Some(Aabb3::new(Point3::splat(-e), Point3::splat(e)));
            (FuzzKind::Aligned, g, o)
        }
    }
}

/// 1 000 random graphs (random CSG with every op, cut by the bounds, and grid-aligned
/// shapes whose surfaces pass through grid points and touch the bounds): every output is
/// closed, oriented and manifold, and the MESH-17 fallback runs in at most 1 % of them.
#[test]
fn fuzz_1000_random_graphs_are_watertight_with_rare_fallback() {
    let mut fallbacks = Vec::new();
    let mut nonempty = 0;
    let mut si_cases = 0;
    let mut flipped = 0;
    let mut kinds = [0usize; 3];
    let mut i = 0u64;
    // Random CSGs are often empty (differences, intersections): count 1 000 non-empty ones.
    while nonempty < 1000 {
        assert!(i < 3000, "too many empty cases");
        let (kind, g, o) = fuzz_case(i);
        i += 1;
        let (m, rep) = mesh(&g, &o);
        flipped += rep.flipped_faces;
        if let Some(r) = assert_watertight(&m, &format!("case {i} ({kind:?})")) {
            nonempty += 1;
            kinds[kind as usize] += 1;
            assert_eq!(rep.triangles, r.faces);
            if let Some(b) = o.bounds {
                let grown = Aabb3::new(b.min - Vec3::splat(1e-9), b.max + Vec3::splat(1e-9));
                assert!(
                    r.aabb.min.cmpge(grown.min).all() && r.aabb.max.cmple(grown.max).all(),
                    "case {i}: output {:?} leaves the bounds {b:?}; {rep:?}",
                    r.aabb
                );
            }
        }
        if let Some(f) = rep.fallback {
            fallbacks.push((i - 1, kind, f));
        }
        if rep.self_intersections > 0 {
            si_cases += 1;
        }
    }
    eprintln!(
        "fuzz: {i} graphs, {nonempty} non-empty (csg {}, clipped {}, aligned {}), {flipped} faces flipped, {} fallbacks {:?}, {si_cases} with self-intersections left",
        kinds[0],
        kinds[1],
        kinds[2],
        fallbacks.len(),
        fallbacks
    );
    assert!(
        fallbacks.len() <= 10,
        "fallback in {} of 1000 cases",
        fallbacks.len()
    );
}

// ── Done-when 3: Hausdorff to analytic sphere and torus ─────────────────────────────────

#[test]
fn sphere_and_torus_hausdorff_within_a_tenth_of_a_cell() {
    for (h, c) in [(0.5, Vec3::ZERO), (0.37, Vec3::new(0.123, -0.31, 0.07))] {
        let r = 10.0;
        let g = placed(Primitive::Sphere { r }, Transform::from_translation(c));
        let (m, rep) = mesh(&g, &raw_opts(h));
        assert_watertight(&m, "sphere");
        assert!(rep.fallback.is_none());
        let d = hausdorff_analytic(&m, |p| (p - c).length() - r, &sphere_points(c, r, 20_000));
        eprintln!(
            "sphere r {r} h {h}: Hausdorff {d:.5} mm = {:.4} cells, {} tris",
            d / h,
            m.tris.len()
        );
        assert!(d <= 0.1 * h, "sphere Hausdorff {d} > 0.1 cell");
    }
    let (major, minor) = (10.0, 3.0);
    for h in [0.5, 0.3] {
        let g = single(Primitive::Torus { major, minor });
        let (m, rep) = mesh(&g, &raw_opts(h));
        assert_watertight(&m, "torus");
        assert!(rep.fallback.is_none());
        let sdf = |p: Point3| {
            let q = (p.x * p.x + p.y * p.y).sqrt() - major;
            (q * q + p.z * p.z).sqrt() - minor
        };
        let d = hausdorff_analytic(&m, sdf, &torus_points(major, minor, 20_000));
        eprintln!(
            "torus {major}/{minor} h {h}: Hausdorff {d:.5} mm = {:.4} cells, {} tris",
            d / h,
            m.tris.len()
        );
        assert!(d <= 0.1 * h, "torus Hausdorff {d} > 0.1 cell");
    }
    // With the default decimation (tolerance 0.5 cell) the mesh stays within the tolerance
    // of the sphere (two-sided).
    let g = single(Primitive::Sphere { r: 10.0 });
    let (m, rep) = mesh(&g, &cpu_opts(0.5));
    let d = hausdorff_analytic(
        &m,
        |p| p.length() - 10.0,
        &sphere_points(Point3::ZERO, 10.0, 20_000),
    );
    eprintln!(
        "sphere r 10 h 0.5 decimated ({:?}): Hausdorff {d:.4} mm = {:.3} cells, {} -> {} tris",
        rep.decimated_to,
        d / 0.5,
        rep.faces_before_decimation,
        m.tris.len()
    );
    assert!(d <= 0.25, "decimated sphere Hausdorff {d}");
}

// ── Done-when 4/5: sharp box edges and corners ─────────────────────────────────────────

fn box_corners(c: Vec3, rot: Quat, half: f64) -> Vec<Point3> {
    (0..8)
        .map(|i| {
            let s = Vec3::new(
                if i & 1 == 0 { -1.0 } else { 1.0 },
                if i & 2 == 0 { -1.0 } else { 1.0 },
                if i & 4 == 0 { -1.0 } else { 1.0 },
            );
            c + rot * (s * half)
        })
        .collect()
}

fn box_edges(corners: &[Point3]) -> Vec<(Point3, Point3)> {
    let mut out = Vec::new();
    for i in 0..8usize {
        for k in 0..3 {
            if i & (1 << k) == 0 {
                out.push((corners[i], corners[i | (1 << k)]));
            }
        }
    }
    out
}

/// Worst distance from the box corners to their nearest mesh vertex, and worst distance from
/// points along the 12 edges to the mesh surface.
fn box_feature_errors(m: &IndexedMesh, corners: &[Point3]) -> (f64, f64) {
    let corner = corners
        .iter()
        .map(|&c| {
            m.positions
                .iter()
                .map(|&p| p.distance(c))
                .fold(f64::INFINITY, f64::min)
        })
        .fold(0.0f64, f64::max);
    let sp = common::spatial(m.clone());
    let mut edge = 0.0f64;
    for (a, b) in box_edges(corners) {
        for i in 0..=200 {
            let p = a + (b - a) * (f64::from(i) / 200.0);
            let d = sp
                .closest_point(p, f64::INFINITY)
                .expect("cp")
                .dist_sq
                .sqrt();
            edge = edge.max(d);
        }
    }
    (corner, edge)
}

/// A 20 mm box at 0.5 mm cells: corners have a vertex within 0.01 mm, and the edges lie on
/// the mesh within 0.01 mm, grid-aligned and shifted off the grid.
#[test]
fn box_20mm_at_half_mm_keeps_edges_and_corners() {
    let half = 10.0;
    for c in [
        Vec3::ZERO,
        Vec3::new(0.137, -0.291, 0.053),
        Vec3::new(0.25, 0.25, 0.25),
    ] {
        let g = placed(
            Primitive::Box {
                half: Vec3::splat(half),
                corner_r: 0.0,
            },
            Transform::from_translation(c),
        );
        for o in [raw_opts(0.5), cpu_opts(0.5)] {
            let (m, rep) = mesh(&g, &o);
            assert_watertight(&m, "box");
            assert!(rep.fallback.is_none());
            assert_eq!(rep.self_intersections, 0);
            let (ce, ee) = box_feature_errors(&m, &box_corners(c, Quat::IDENTITY, half));
            eprintln!(
                "box at {c}, decimate {:?}: corners {ce:.2e} mm, edges {ee:.2e} mm, {} tris",
                o.decimate_tolerance,
                m.tris.len()
            );
            assert!(
                ce <= 0.01 && ee <= 0.01,
                "box at {c}: corner {ce}, edge {ee}"
            );
            let vol = amg_testkit::signed_volume(soup(&m));
            assert!((vol - 8000.0).abs() < 8000.0 * 1e-6, "volume {vol}");
        }
    }
}

/// Rotated box (reported, looser bound: a rotated edge can cross a cell without crossings of
/// both faces).
#[test]
fn rotated_box_edges_and_corners() {
    let half = 10.0;
    let rot = Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.3, -0.2, 0.5);
    let c = Vec3::new(0.11, 0.07, -0.13);
    let g = placed(
        Primitive::Box {
            half: Vec3::splat(half),
            corner_r: 0.0,
        },
        Transform::from_rotation_translation(rot, c),
    );
    let (m, rep) = mesh(&g, &raw_opts(0.5));
    assert_watertight(&m, "rotated box");
    let (ce, ee) = box_feature_errors(&m, &box_corners(c, rot, half));
    eprintln!(
        "rotated box: corners {ce:.2e} mm, edges {ee:.2e} mm, SI {}",
        rep.self_intersections
    );
    assert!(ce <= 0.25 && ee <= 0.25, "corner {ce}, edge {ee}");
}

/// The 20 mm box as a `MeshSdf` of a 12-triangle cube: corners within 0.02 mm.
#[test]
fn box_from_mesh_sdf_keeps_corners() {
    let half = 10.0;
    let c = Vec3::new(0.137, -0.291, 0.053);
    let cube = amg_testkit::shapes::cube(Point3::splat(-half), 2.0 * half);
    let cube = IndexedMesh::new(
        cube.positions.iter().map(|&p| p + c).collect(),
        cube.triangles.clone(),
    )
    .expect("cube");
    let sdf = MeshSdf::new(common::spatial(cube), 2.0);
    let mut b = GraphBuilder::new();
    let id = b.add(Node::MeshSdf(Arc::new(sdf))).expect("node");
    let g = b.finish(id).expect("bounded");
    for o in [raw_opts(0.5), cpu_opts(0.5)] {
        let (m, rep) = mesh(&g, &o);
        assert_watertight(&m, "mesh-sdf box");
        assert!(rep.fallback.is_none());
        let (ce, ee) = box_feature_errors(&m, &box_corners(c, Quat::IDENTITY, half));
        eprintln!(
            "MeshSdf box: corners {ce:.2e} mm, edges {ee:.2e} mm, {} tris, SI {}",
            m.tris.len(),
            rep.self_intersections
        );
        assert!(ce <= 0.02, "corner {ce}");
        assert!(ee <= 0.02, "edge {ee}");
    }
}

// ── Done-when 2: primitive corpus without self-intersections ────────────────────────────

fn primitive_corpus() -> Vec<(&'static str, SdfGraph, f64)> {
    let rot = Transform::from_rotation_translation(
        Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.4, 0.3, -0.7),
        Vec3::new(0.21, -0.13, 0.05),
    );
    let prims: Vec<(&'static str, Primitive)> = vec![
        ("sphere", Primitive::Sphere { r: 10.0 }),
        (
            "box",
            Primitive::Box {
                half: Vec3::new(10.0, 6.0, 4.0),
                corner_r: 0.0,
            },
        ),
        (
            "rounded_box",
            Primitive::Box {
                half: Vec3::new(10.0, 6.0, 4.0),
                corner_r: 2.0,
            },
        ),
        (
            "cylinder",
            Primitive::Cylinder {
                r: 6.0,
                half_h: 8.0,
            },
        ),
        (
            "capsule",
            Primitive::Capsule {
                a: Point3::new(-8.0, 0.0, 0.0),
                b: Point3::new(8.0, 2.0, 1.0),
                r: 3.0,
            },
        ),
        (
            "cone",
            Primitive::Cone {
                r0: 6.0,
                r1: 2.0,
                h: 12.0,
            },
        ),
        (
            "cone_apex",
            Primitive::Cone {
                r0: 6.0,
                r1: 0.0,
                h: 12.0,
            },
        ),
        (
            "torus",
            Primitive::Torus {
                major: 10.0,
                minor: 3.0,
            },
        ),
    ];
    let mut out = Vec::new();
    for (name, p) in prims {
        out.push((name, single(p.clone()), 0.5));
        out.push((name, placed(p.clone(), rot), 0.5));
        out.push((name, placed(p, rot), 0.31));
    }
    out
}

#[test]
fn primitive_corpus_has_no_self_intersections() {
    for (name, g, h) in primitive_corpus() {
        for o in [raw_opts(h), cpu_opts(h)] {
            let (m, rep) = mesh(&g, &o);
            assert_watertight(&m, name);
            assert!(
                rep.fallback.is_none(),
                "{name}: fallback {:?}",
                rep.fallback
            );
            // Independent recount.
            let sp = common::spatial(m.clone());
            let pairs = amg_mesh::self_intersections(&sp, &Default::default(), &ctx()).expect("si");
            eprintln!(
                "{name} h {h} decimate {:?}: {} tris, raw SI {}, SI {}",
                o.decimate_tolerance,
                m.tris.len(),
                rep.self_intersections_raw,
                pairs.len()
            );
            assert_eq!(pairs.len(), rep.self_intersections);
            assert_eq!(pairs.len(), 0, "{name} at h {h}");
        }
    }
}

// ── goldens ────────────────────────────────────────────────────────────────────────────

fn golden_case(name: &str, g: &SdfGraph, o: &MeshOpts, hausdorff: Option<(f64, f64)>) {
    let (m, rep) = mesh(g, o);
    assert_watertight(&m, name);
    assert!(rep.fallback.is_none());
    if let Some((d, limit)) = hausdorff {
        assert!(d <= limit, "{name}: Hausdorff {d} > {limit}");
    }
    amg_testkit::assert_golden!("implicit", name, soup(&m));
}

#[test]
fn goldens() {
    // Sphere and torus (raw, with Hausdorff to the analytic surface) and decimated.
    let r = 10.0;
    let g = single(Primitive::Sphere { r });
    let (m, _) = mesh(&g, &raw_opts(0.5));
    let d = hausdorff_analytic(
        &m,
        |p| p.length() - r,
        &sphere_points(Point3::ZERO, r, 5000),
    );
    golden_case(
        "to_mesh_sphere_r10_h05",
        &g,
        &raw_opts(0.5),
        Some((d, 0.05)),
    );
    golden_case("to_mesh_sphere_r10_h05_decimated", &g, &cpu_opts(0.5), None);

    let g = single(Primitive::Torus {
        major: 10.0,
        minor: 3.0,
    });
    let (m, _) = mesh(&g, &raw_opts(0.5));
    let sdf = |p: Point3| {
        let q = (p.x * p.x + p.y * p.y).sqrt() - 10.0;
        (q * q + p.z * p.z).sqrt() - 3.0
    };
    let d = hausdorff_analytic(&m, sdf, &torus_points(10.0, 3.0, 5000));
    golden_case(
        "to_mesh_torus_10_3_h05",
        &g,
        &raw_opts(0.5),
        Some((d, 0.05)),
    );

    // Box off the grid, with sharp features.
    let c = Vec3::new(0.137, -0.291, 0.053);
    let g = placed(
        Primitive::Box {
            half: Vec3::splat(10.0),
            corner_r: 0.0,
        },
        Transform::from_translation(c),
    );
    golden_case("to_mesh_box20_offset_h05", &g, &cpu_opts(0.5), None);

    // Sphere minus a through cylinder (the IMP-01 napkin ring), and a smooth union.
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 10.0 })).expect("s");
    let cyl = b
        .add(Node::Prim(Primitive::Cylinder {
            r: 4.0,
            half_h: 20.0,
        }))
        .expect("c");
    let d = b
        .add(Node::Bool {
            op: BoolOp::Difference,
            a: s,
            b: cyl,
            blend: 0.0,
        })
        .expect("d");
    let g = b.finish(d).expect("g");
    golden_case("to_mesh_napkin_ring_h04", &g, &cpu_opts(0.4), None);

    let mut b = GraphBuilder::new();
    let s1 = b.add(Node::Prim(Primitive::Sphere { r: 6.0 })).expect("s");
    let s2 = b.add(Node::Prim(Primitive::Sphere { r: 6.0 })).expect("s");
    let s2 = b
        .add(Node::Xform {
            child: s2,
            xf: Similarity::translation(Vec3::new(8.0, 0.0, 0.0)),
        })
        .expect("x");
    let u = b
        .add(Node::Bool {
            op: BoolOp::Union,
            a: s1,
            b: s2,
            blend: 2.0,
        })
        .expect("u");
    let g = b.finish(u).expect("g");
    golden_case("to_mesh_smooth_union_h04", &g, &cpu_opts(0.4), None);

    // Clipped by the bounds: the lower half of a sphere, capped at z = 0.
    let g = single(Primitive::Sphere { r: 10.0 });
    let mut o = cpu_opts(0.5);
    o.bounds = Some(Aabb3::new(
        Point3::splat(-12.0),
        Point3::new(12.0, 12.0, 0.0),
    ));
    golden_case("to_mesh_sphere_clipped_h05", &g, &o, None);
}

// ── Done-when 7: identical across thread counts ────────────────────────────────────────

#[test]
fn output_is_identical_across_thread_counts() {
    let graphs = [
        csg::graph(7, &CsgOpts::full(10, 40.0)),
        csg::r1(24),
        single(Primitive::Torus {
            major: 10.0,
            minor: 3.0,
        }),
    ];
    for (i, g) in graphs.iter().enumerate() {
        let h = g.bounds().size().max_element() / 48.0;
        let run = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .expect("pool");
            pool.install(|| mesh(g, &cpu_opts(h)))
        };
        let (m1, r1) = run(1);
        for t in [4, 16] {
            let (m, r) = run(t);
            assert_eq!(m.tris, m1.tris, "graph {i}, {t} threads: triangles differ");
            assert!(
                m.positions
                    .iter()
                    .zip(&m1.positions)
                    .all(|(a, b)| a.to_array().map(f64::to_bits) == b.to_array().map(f64::to_bits)),
                "graph {i}, {t} threads: positions differ"
            );
            assert_eq!(r.triangles, r1.triangles);
            assert_eq!(r.self_intersections, r1.self_intersections);
        }
        eprintln!(
            "graph {i}: {} tris, identical for 1/4/16 threads",
            m1.tris.len()
        );
    }
}

// ── options, errors, fallback ──────────────────────────────────────────────────────────

#[test]
fn sharp_features_off_places_mass_points() {
    let g = single(Primitive::Box {
        half: Vec3::splat(5.0),
        corner_r: 0.0,
    });
    let mut o = raw_opts(0.5);
    o.sharp_features = false;
    let (m, _) = mesh(&g, &o);
    assert_watertight(&m, "box, mass points");
    // Corners are cut off: no vertex reaches a box corner.
    let (ce, _) = box_feature_errors(&m, &box_corners(Vec3::ZERO, Quat::IDENTITY, 5.0));
    assert!(ce > 0.05, "{ce}");
}

#[test]
fn empty_graph_gives_an_empty_mesh() {
    let (m, rep) = mesh(&SdfGraph::default(), &cpu_opts(0.5));
    assert!(m.tris.is_empty() && m.positions.is_empty());
    assert_eq!(rep.triangles, 0);
    // Bounds that miss the solid.
    let g = single(Primitive::Sphere { r: 1.0 });
    let mut o = cpu_opts(0.5);
    o.bounds = Some(Aabb3::new(Point3::splat(10.0), Point3::splat(20.0)));
    let (m, _) = mesh(&g, &o);
    assert!(m.tris.is_empty());
}

#[test]
fn bounds_inside_the_solid_give_the_bounds_box() {
    let g = single(Primitive::Sphere { r: 50.0 });
    let mut o = raw_opts(0.5);
    o.bounds = Some(Aabb3::new(Point3::splat(-5.0), Point3::splat(5.0)));
    let (m, _) = mesh(&g, &o);
    let r = assert_watertight(&m, "bounds box").expect("non-empty");
    assert!((r.volume.expect("closed") - 1000.0).abs() < 1e-9);
    assert_eq!(r.aabb, Aabb3::new(Point3::splat(-5.0), Point3::splat(5.0)));
}

#[test]
fn invalid_options_are_rejected() {
    let g = single(Primitive::Sphere { r: 1.0 });
    for h in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let r = to_mesh(&g, &cpu_opts(h), None, &ctx());
        assert!(
            matches!(
                r,
                Err(ImplicitError::InvalidValue {
                    field: "cell_size",
                    ..
                })
            ),
            "{h}"
        );
    }
    let mut o = cpu_opts(0.5);
    o.decimate_tolerance = Some(-1.0);
    assert!(matches!(
        to_mesh(&g, &o, None, &ctx()),
        Err(ImplicitError::InvalidValue {
            field: "decimate_tolerance",
            ..
        })
    ));
    let mut o = cpu_opts(0.5);
    o.bounds = Some(Aabb3::new(Point3::ZERO, Point3::new(1.0, 1.0, 0.1)));
    assert!(matches!(
        to_mesh(&g, &o, None, &ctx()),
        Err(ImplicitError::InvalidValue {
            field: "bounds",
            ..
        })
    ));
    o.bounds = Some(Aabb3::EMPTY);
    assert!(matches!(
        to_mesh(&g, &o, None, &ctx()),
        Err(ImplicitError::InvalidValue {
            field: "bounds",
            ..
        })
    ));
}

#[test]
fn cancelled_context_is_reported() {
    let token = CancelToken::new();
    token.cancel();
    let r = to_mesh(
        &single(Primitive::Sphere { r: 5.0 }),
        &cpu_opts(0.25),
        None,
        &JobCtx::with_token(token),
    );
    assert!(
        matches!(
            r,
            Err(ImplicitError::Cancelled(_))
                | Err(ImplicitError::Mesh(amg_mesh::MeshError::Cancelled))
        ),
        "{r:?}"
    );
}

#[test]
fn fallback_reason_is_reported_when_dual_contouring_is_not_manifold() {
    // Search the fuzz space for a case that falls back; when one exists its output must still
    // be watertight (MESH-17) and the reason set. With none in range, nothing to check.
    for i in 0..300u64 {
        let (_, g, o) = fuzz_case(i);
        let (m, rep) = mesh(&g, &o);
        if let Some(f) = &rep.fallback {
            assert!(matches!(
                f,
                MeshFallback::NonManifold { .. }
                    | MeshFallback::NotClosed { .. }
                    | MeshFallback::NotOriented { .. }
            ));
            assert_watertight(&m, "fallback");
            return;
        }
    }
}

// ── GPU ────────────────────────────────────────────────────────────────────────────────

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    Some(Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens"))
}

/// The GPU sampling path gives a watertight mesh close to the CPU one.
#[test]
fn gpu_sampling_meshes_like_the_cpu() {
    let Some(gpu) = gpu() else {
        eprintln!("no GPU adapter: skipped");
        return;
    };
    let ev = GpuEvaluator::new(&gpu).expect("evaluator");
    for (i, g) in [
        single(Primitive::Sphere { r: 10.0 }),
        csg::graph(7, &CsgOpts::full(10, 40.0)),
    ]
    .iter()
    .enumerate()
    {
        let h = g.bounds().size().max_element() / 48.0;
        let mut o = raw_opts(h);
        o.backend = Backend::Gpu;
        let (mg, rg) = to_mesh(g, &o, Some(&ev), &ctx()).expect("gpu mesh");
        let (mc, _) = mesh(g, &raw_opts(h));
        assert_watertight(&mg, "gpu");
        let d = amg_testkit::hausdorff(soup(&mg), soup(&mc), 4);
        eprintln!(
            "graph {i}: GPU {} tris, CPU {} tris, Hausdorff {d:.2e} mm",
            mg.tris.len(),
            mc.tris.len()
        );
        assert!(rg.fallback.is_none());
        assert!(d <= 0.05 * h, "GPU vs CPU Hausdorff {d}");
    }
}
