//! IMP-14: stochastic (Voronoi foam) lattices. S08 Done-when: the Delaunay triangulation of
//! 10 k jittered seeds passes the empty-circumsphere check with exact predicates; the same seed
//! gives a bit-identical beam graph; the mean beam length is within ±15 % of the target cell
//! size; a 100 mm part at a 5 mm mean cell builds its beam graph in < 5 s (asserted under
//! `AMG_STRICT_TIMING=1`, recorded by `benches/stochastic.rs`); the meshed result is watertight
//! and manifold. Plus: an independent i128 exact check of the predicates on quantised seeds, a
//! degenerate (cospherical) grid, bad input, cancellation and a golden.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::lattice::stochastic::{
    Delaunay, JITTER, NO_TET, SEED_MARGIN, SPACING_PER_MEAN_CELL, jittered_seeds, seed_spacing,
};
use amg_implicit::{
    Backend, BeamGraph, GraphBuilder, ImplicitError, LatticeNode, MeshOpts, Node, Primitive,
    Scalar, SdfGraph, Similarity, Skin, to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;
use amg_mesh::{AnalyzeOpts, BoolOp, IndexedMesh, analyze};
use amg_testkit::TriSoup;
use robust::Coord3D;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn c3(p: Point3) -> Coord3D<f64> {
    Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}

fn in_box(b: &Aabb3, p: Point3) -> bool {
    p.cmpge(b.min).all() && p.cmple(b.max).all()
}

/// Everything is inside (no clipping).
struct Everywhere;

impl ScalarField for Everywhere {
    fn value(&self, _p: Point3) -> f64 {
        -1.0
    }
}

/// A rounded box `half` around `centre` as a bounded graph.
fn rounded_box(centre: Vec3, half: Vec3, corner_r: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let bx = b
        .add(Node::Prim(Primitive::Box { half, corner_r }))
        .expect("box");
    let r = b
        .add(Node::Xform {
            child: bx,
            xf: Similarity::translation(centre),
        })
        .expect("xform");
    b.finish(r).expect("bounded")
}

fn sphere(r: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r })).expect("sphere");
    b.finish(s).expect("bounded")
}

/// `beams ∩ region`.
fn beams_in(g: BeamGraph, region: &SdfGraph) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let l = b
        .add(Node::Lattice(LatticeNode::beams(Arc::new(g))))
        .expect("beams");
    let r = b.import(region);
    let root = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: l,
            b: r,
            blend: 0.0,
        })
        .expect("bool");
    b.finish(root).expect("bounded")
}

fn raw_opts(h: f64) -> MeshOpts {
    MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    }
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

/// Closed, manifold, oriented and outward.
fn assert_watertight(m: &IndexedMesh, what: &str) {
    assert!(!m.tris.is_empty(), "{what}: empty mesh");
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(
        r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted,
        "{what}: closed {} manifold {} oriented {} inverted {} (boundary {}, nm edges {}, nm verts {})",
        r.is_closed,
        r.is_manifold,
        r.is_oriented,
        r.is_inverted,
        r.boundary_edges,
        r.non_manifold_edges.len(),
        r.non_manifold_vertices.len(),
    );
}

// ── Delaunay checks ──────────────────────────────────────────────────────────────────────

/// Exact `insphere` on integer coordinates (i128; |coordinates| < 2^21): the determinant of
/// the rows `(q − e, |q − e|²)` for q = a, b, c, d (Shewchuk's convention: > 0 when `e` is
/// inside the sphere of a positively oriented a, b, c, d). An implementation independent of
/// `robust`.
fn insphere_i128(q: [[i64; 3]; 4], e: [i64; 3]) -> i128 {
    let r: Vec<[i128; 4]> = q
        .iter()
        .map(|p| {
            let d = [0, 1, 2].map(|k| i128::from(p[k] - e[k]));
            [d[0], d[1], d[2], d[0] * d[0] + d[1] * d[1] + d[2] * d[2]]
        })
        .collect();
    let det3 = |a: [i128; 4], b: [i128; 4], c: [i128; 4]| {
        a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    -r[0][3] * det3(r[1], r[2], r[3]) + r[1][3] * det3(r[0], r[2], r[3])
        - r[2][3] * det3(r[0], r[1], r[3])
        + r[3][3] * det3(r[0], r[1], r[2])
}

/// The structural and empty-circumsphere checks of a triangulation; returns (tets, insphere
/// tests). Candidates for each sphere come from a point grid (every point within 1.5 times the
/// f64 circumradius; a brute-force scan for ill-conditioned tetrahedra), then the exact
/// predicate decides.
/// `quantum`: with `Some(q)` every point is a multiple of `q` and the i128 predicate is checked
/// against `robust` too.
fn check_delaunay(dt: &Delaunay, cell: f64, quantum: Option<f64>) -> (usize, usize) {
    let pts = &dt.points;
    assert_eq!(dt.tets.len(), dt.neighbors.len());
    // Orientation and adjacency.
    for (t, v) in dt.tets.iter().enumerate() {
        let o = robust::orient3d(
            c3(pts[v[0] as usize]),
            c3(pts[v[1] as usize]),
            c3(pts[v[2] as usize]),
            c3(pts[v[3] as usize]),
        );
        assert!(o > 0.0, "tet {t} is not positively oriented ({o})");
        for i in 0..4 {
            let u = dt.neighbors[t][i];
            if u == NO_TET {
                continue;
            }
            let back = dt.neighbors[u as usize]
                .iter()
                .position(|&x| x as usize == t)
                .expect("symmetric adjacency");
            // The shared face: the three vertices other than v[i] are u's other three.
            let mut f: Vec<u32> = (0..4).filter(|&k| k != i).map(|k| v[k]).collect();
            let mut g: Vec<u32> = (0..4)
                .filter(|&k| k != back)
                .map(|k| dt.tets[u as usize][k])
                .collect();
            f.sort_unstable();
            g.sort_unstable();
            assert_eq!(f, g, "tets {t} and {u} share a face");
        }
    }
    // Every point is a vertex (no duplicates among jittered seeds).
    let mut used = vec![false; pts.len()];
    for v in &dt.tets {
        for &q in v {
            used[q as usize] = true;
        }
    }
    assert!(used.iter().all(|&u| u), "every point is a vertex");

    // The point grid.
    let b = Aabb3::from_points(pts.iter().copied());
    let key = |p: Point3| ((p - b.min) / cell).floor().to_array().map(|v| v as i64);
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    for (i, p) in pts.iter().enumerate() {
        grid.entry(key(*p)).or_default().push(i as u32);
    }
    let int = |p: Point3, q: f64| p.to_array().map(|v| (v / q).round() as i64);
    let mut tests = 0usize;
    for v in &dt.tets {
        let [a, bb, c, d] = v.map(|i| pts[i as usize]);
        let (ba, ca, da) = (bb - a, c - a, d - a);
        let den = 2.0 * ba.dot(ca.cross(da));
        let cond = den.abs() / (ba.length() * ca.length() * da.length()).max(1e-300);
        let cc = a
            + (ca.cross(da) * ba.length_squared()
                + da.cross(ba) * ca.length_squared()
                + ba.cross(ca) * da.length_squared())
                / den;
        let r = (a - cc).length();
        let candidates: Vec<u32> = if cond < 1e-6 || !cc.is_finite() {
            (0..pts.len() as u32).collect()
        } else {
            // Every point within 1.5 circumradii gets the exact test (points farther out are
            // outside by a wide margin over the f64 circumcentre's error).
            let rr = 1.5 * r + 1e-9;
            // The query box, clamped to the point set's box (flat hull tetrahedra have huge
            // spheres).
            let lo = key((cc - Vec3::splat(rr)).max(b.min));
            let hi = key((cc + Vec3::splat(rr)).min(b.max));
            let mut out = Vec::new();
            for z in lo[2]..=hi[2] {
                for y in lo[1]..=hi[1] {
                    for x in lo[0]..=hi[0] {
                        if let Some(ids) = grid.get(&[x, y, z]) {
                            out.extend(
                                ids.iter()
                                    .copied()
                                    .filter(|&i| (pts[i as usize] - cc).length() <= rr),
                            );
                        }
                    }
                }
            }
            out
        };
        for e in candidates {
            if v.contains(&e) {
                continue;
            }
            tests += 1;
            let s = robust::insphere(c3(a), c3(bb), c3(c), c3(d), c3(pts[e as usize]));
            assert!(
                s <= 0.0,
                "point {e} is strictly inside the circumsphere of {v:?} ({s})"
            );
            if let Some(q) = quantum {
                let x = insphere_i128([a, bb, c, d].map(|p| int(p, q)), int(pts[e as usize], q));
                assert_eq!(
                    x.signum() as f64,
                    if s == 0.0 { 0.0 } else { s.signum() },
                    "robust and the i128 predicate disagree: {:?} {:?} ({x}, {s})",
                    [a, bb, c, d],
                    pts[e as usize]
                );
                assert!(x <= 0, "i128: point {e} inside {v:?}");
            }
        }
    }
    (dt.tets.len(), tests)
}

/// Hull faces (no neighbour) only lie near the outside of the point set: the triangulation
/// fills the interior.
fn assert_no_inner_holes(dt: &Delaunay, margin: f64) {
    let b = Aabb3::from_points(dt.points.iter().copied());
    let inner = Aabb3::new(b.min + Vec3::splat(margin), b.max - Vec3::splat(margin));
    let mut hull = 0;
    for (t, v) in dt.tets.iter().enumerate() {
        for i in 0..4 {
            if dt.neighbors[t][i] != NO_TET {
                continue;
            }
            hull += 1;
            let inside = (0..4)
                .filter(|&k| k != i)
                .all(|k| in_box(&inner, dt.points[v[k] as usize]));
            assert!(!inside, "a hull face inside the point set: {v:?}");
        }
    }
    assert!(hull > 0);
}

/// Done-when 1: 10 648 jittered seeds (22³, spacing 1 mm); every tetrahedron's circumsphere
/// is empty by the exact `insphere`, the tetrahedra are positively oriented by the exact
/// `orient3d`, adjacency is symmetric, every seed is a vertex and the interior has no hole.
#[test]
fn delaunay_of_10k_jittered_seeds_has_empty_circumspheres() {
    let b = Aabb3::new(Point3::splat(0.0), Point3::splat(21.5));
    let seeds = jittered_seeds(&b, 1.0, 7).expect("seeds");
    assert_eq!(seeds.len(), 22 * 22 * 22);
    let t0 = Instant::now();
    let dt = Delaunay::new(seeds, &ctx()).expect("delaunay");
    let secs = t0.elapsed().as_secs_f64();
    let (tets, tests) = check_delaunay(&dt, 1.0, None);
    eprintln!(
        "10 648 jittered seeds: {tets} tets ({:.2} per seed) in {secs:.3} s; {tests} exact \
         insphere tests, none inside",
        tets as f64 / dt.points.len() as f64
    );
    assert_no_inner_holes(&dt, 1.5);
}

/// The same seeds on a 2⁻¹⁶ mm grid: the i128 determinant (independent of `robust`) agrees with
/// `robust::insphere` on every tested pair and finds every circumsphere empty.
#[test]
fn delaunay_passes_an_independent_i128_check_on_quantised_seeds() {
    let q = 1.0 / 65536.0;
    let b = Aabb3::new(Point3::splat(0.0), Point3::splat(13.5));
    let seeds: Vec<Point3> = jittered_seeds(&b, 1.0, 11)
        .expect("seeds")
        .into_iter()
        .map(|p| (p / q).round() * q)
        .collect();
    let dt = Delaunay::new(seeds, &ctx()).expect("delaunay");
    let (tets, tests) = check_delaunay(&dt, 1.0, Some(q));
    eprintln!("quantised 14³ seeds: {tets} tets, {tests} insphere pairs agree");
}

/// A perfect cubic grid (8 cospherical points per cube): exact predicates still give a valid
/// Delaunay triangulation (no flat tetrahedron, no point strictly inside a circumsphere).
#[test]
fn delaunay_of_a_degenerate_grid_is_valid() {
    let n = 9;
    let mut pts = Vec::new();
    for z in 0..n {
        for y in 0..n {
            for x in 0..n {
                pts.push(Point3::new(f64::from(x), f64::from(y), f64::from(z)) * 1.5);
            }
        }
    }
    // A duplicate is skipped.
    pts.push(Point3::splat(3.0));
    let dt = Delaunay::new(pts, &ctx()).expect("delaunay");
    let used: std::collections::HashSet<u32> = dt.tets.iter().flatten().copied().collect();
    assert_eq!(
        used.len(),
        (n * n * n) as usize,
        "the duplicate is not a vertex"
    );
    // Check without the duplicate (the last point, a vertex of no tetrahedron).
    let mut sub = dt.clone();
    sub.points.pop();
    let (tets, tests) = check_delaunay(&sub, 1.5, Some(0.5));
    let vol: f64 = dt
        .tets
        .iter()
        .map(|v| {
            let [a, b, c, d] = v.map(|i| dt.points[i as usize]);
            // Shewchuk's positive orientation is a negative right-handed triple product.
            -(b - a).dot((c - a).cross(d - a)) / 6.0
        })
        .sum();
    let cube = (1.5 * f64::from(n - 1)).powi(3);
    eprintln!("cubic grid: {tets} tets, volume {vol} of {cube}, {tests} cospherical tests");
    assert!(
        (vol - cube).abs() < 1e-9 * cube,
        "the tetrahedra fill the grid's box"
    );
}

// ── Beam graphs ──────────────────────────────────────────────────────────────────────────

/// Done-when 2: the same seed gives a bit-identical beam graph (twice, and on 1 and 4 threads);
/// another seed gives another graph.
#[test]
fn same_seed_gives_a_bit_identical_beam_graph() {
    let region = sphere(15.0);
    let b = region.bounds();
    let build =
        |seed: u64| BeamGraph::stochastic(&region, b, 3.0, 0.4, seed, &ctx()).expect("foam");
    let run = |n: usize, seed: u64| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(n)
            .build()
            .expect("pool")
            .install(|| build(seed))
    };
    let a = build(42);
    let bits = |g: &BeamGraph| {
        (
            g.nodes
                .iter()
                .map(|p| p.to_array().map(f64::to_bits))
                .collect::<Vec<_>>(),
            g.beams
                .iter()
                .map(|b| (b.a, b.b, b.r_a.to_bits(), b.r_b.to_bits()))
                .collect::<Vec<_>>(),
        )
    };
    for other in [build(42), run(1, 42), run(4, 42)] {
        assert_eq!(bits(&a), bits(&other));
        assert_eq!(a.content_hash(), other.content_hash());
    }
    let c = build(43);
    assert_ne!(a.content_hash(), c.content_hash(), "another seed");
    eprintln!(
        "sphere r 15, 3 mm cell: {} nodes, {} beams, hash {:016x}",
        a.nodes.len(),
        a.beams.len(),
        a.content_hash()
    );
    // Every kept end lies in the region.
    for n in &a.nodes {
        assert!(region.eval(*n) <= 1e-9, "{n}");
    }
}

/// Mean length of the beams of a foam over `bounds` with nothing clipped, counting the beams
/// whose midpoint lies in `bounds`; returns (mean, count).
fn unclipped_mean(bounds: Aabb3, mean_cell: f64, seed: u64) -> (f64, usize) {
    let g = BeamGraph::stochastic(&Everywhere, bounds, mean_cell, 0.3, seed, &ctx()).expect("foam");
    let (mut sum, mut n) = (0.0, 0usize);
    for b in &g.beams {
        let (p, q) = (g.nodes[b.a as usize], g.nodes[b.b as usize]);
        if in_box(&bounds, (p + q) * 0.5) {
            sum += (q - p).length();
            n += 1;
        }
    }
    (sum / n as f64, n)
}

/// Done-when 3: the mean beam length is within ±15 % of the target cell size (2, 5 and 8 mm
/// cells, several seeds; the foam's struts, not the stubs cut at the region boundary, which
/// are reported).
#[test]
fn mean_beam_length_matches_the_target_cell() {
    for (cell, size, seeds) in [
        (2.0, 40.0, [1u64, 2]),
        (5.0, 100.0, [3, 4]),
        (8.0, 120.0, [5, 6]),
    ] {
        for seed in seeds {
            let b = Aabb3::new(Point3::splat(-0.5 * size), Point3::splat(0.5 * size));
            let (mean, n) = unclipped_mean(b, cell, seed);
            let ratio = mean / cell;
            eprintln!("cell {cell} mm, seed {seed}: {n} beams, mean {mean:.4} mm ({ratio:.4})");
            assert!(n > 1000, "{n}");
            assert!(
                (ratio - 1.0).abs() < 0.15,
                "cell {cell}: mean {mean} ({ratio})"
            );
        }
    }
    // Clipped to a 100 mm cube: stubs at the boundary pull the mean down (reported).
    let region = rounded_box(Vec3::ZERO, Vec3::splat(50.0), 5.0);
    let g = BeamGraph::stochastic(&region, region.bounds(), 5.0, 0.5, 9, &ctx()).expect("foam");
    let total: f64 = g
        .beams
        .iter()
        .map(|b| (g.nodes[b.a as usize] - g.nodes[b.b as usize]).length())
        .sum();
    eprintln!(
        "100 mm cube, 5 mm cell: {} beams, mean over all (with clipped stubs) {:.4} mm",
        g.beams.len(),
        total / g.beams.len() as f64
    );
}

/// Done-when 4: a 100 mm part (a 100 mm cube, rounded 5 mm) at a 5 mm mean cell builds its
/// beam graph in < 5 s (asserted with `AMG_STRICT_TIMING=1`, release; always run and timed).
#[test]
fn budget_100mm_part_at_5mm_mean_cell() {
    let region = rounded_box(Vec3::ZERO, Vec3::splat(50.0), 5.0);
    let t0 = Instant::now();
    let g = BeamGraph::stochastic(&region, region.bounds(), 5.0, 0.5, 2026, &ctx()).expect("foam");
    let secs = t0.elapsed().as_secs_f64();
    let spacing = seed_spacing(5.0);
    eprintln!(
        "100 mm part, 5 mm mean cell (seed spacing {spacing:.2} mm, margin {SEED_MARGIN}): {} \
         nodes, {} beams in {secs:.3} s",
        g.nodes.len(),
        g.beams.len()
    );
    assert!(g.beams.len() > 5000);
    if strict_timing() {
        assert!(secs < 5.0, "{secs:.2} s (budget 5 s)");
    }
}

/// Done-when 5: the foam in a body with a skin (the feature's `InBody` form) and the bare foam
/// in a sphere mesh watertight and manifold.
#[test]
fn stochastic_foam_meshes_watertight_and_manifold() {
    // Foam in a 24 × 18 × 12 mm box with a 1 mm skin.
    let half = Vec3::new(12.0, 9.0, 6.0);
    let body = rounded_box(Vec3::new(0.3, -0.2, 0.1), half, 1.0);
    let g = BeamGraph::stochastic(&body, body.bounds(), 3.0, 0.45, 5, &ctx()).expect("foam");
    let mut b = GraphBuilder::new();
    let lat = b
        .add(Node::Lattice(LatticeNode::beams(Arc::new(g))))
        .expect("beams");
    let bn = b.import(&body);
    let root = b
        .add(Node::InBody {
            lattice: lat,
            body: bn,
            skin: Some(Skin {
                thickness: Scalar::Const(1.0),
                open_groups: Vec::new(),
            }),
            solid_regions: Vec::new(),
        })
        .expect("in body");
    let graph = b.finish(root).expect("bounded");
    let t0 = Instant::now();
    let (m, rep) = to_mesh(&graph, &raw_opts(0.15), None, &ctx()).expect("mesh");
    eprintln!(
        "foam in a skinned box: {} tris, SI {}, {:.2} s",
        m.tris.len(),
        rep.self_intersections,
        t0.elapsed().as_secs_f64()
    );
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "foam in body");

    // The bare foam in a sphere, open cells everywhere (default options: decimated).
    let s = sphere(10.0);
    let g = BeamGraph::stochastic(&s, s.bounds(), 2.5, 0.35, 8, &ctx()).expect("foam");
    let o = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(0.12)
    };
    let (m, _) = to_mesh(&beams_in(g, &s), &o, None, &ctx()).expect("mesh");
    assert_watertight(&m, "bare foam");
}

/// A golden of a clipped foam (12 mm box, 3 mm mean cell, 0.45 mm struts, meshed raw at
/// 0.25 mm).
#[test]
fn golden_stochastic_foam() {
    let region = rounded_box(Vec3::new(0.11, -0.07, 0.05), Vec3::splat(6.0), 0.0);
    let g = BeamGraph::stochastic(&region, region.bounds(), 3.0, 0.45, 1, &ctx()).expect("foam");
    let (m, rep) = to_mesh(&beams_in(g, &region), &raw_opts(0.25), None, &ctx()).expect("mesh");
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "golden");
    amg_testkit::assert_golden!("implicit", "lattice_stochastic_foam", soup(&m));
}

#[test]
fn stochastic_rejects_bad_input_and_cancels() {
    let region = sphere(5.0);
    let b = region.bounds();
    let field = |e: ImplicitError| match e {
        ImplicitError::InvalidValue { field, .. } => field,
        other => panic!("{other:?}"),
    };
    for (cell, r, f) in [
        (0.0, 0.5, "mean_cell"),
        (f64::NAN, 0.5, "mean_cell"),
        (2.0, 0.0, "thickness"),
        (2.0, f64::INFINITY, "thickness"),
        (1e-4, 0.5, "mean_cell"),
    ] {
        let e = BeamGraph::stochastic(&region, b, cell, r, 1, &ctx()).expect_err("bad");
        assert_eq!(field(e), f, "cell {cell}, r {r}");
    }
    let e = BeamGraph::stochastic(&region, Aabb3::EMPTY, 2.0, 0.5, 1, &ctx()).expect_err("bounds");
    assert_eq!(field(e), "bounds");
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let e = BeamGraph::stochastic(&region, b, 2.0, 0.5, 1, &JobCtx::with_token(token))
        .expect_err("cancelled");
    assert!(matches!(e, ImplicitError::Cancelled(_)));
    let e = Delaunay::new(vec![Point3::new(f64::NAN, 0.0, 0.0)], &ctx()).expect_err("nan");
    assert_eq!(field(e), "points");
}

/// The seed grid is anchored at the world origin: seeds of overlapping bounds agree, so an
/// edited body keeps its foam where the bounds overlap.
#[test]
fn seeds_do_not_depend_on_the_bounds() {
    let a =
        jittered_seeds(&Aabb3::new(Point3::splat(-3.0), Point3::splat(3.0)), 1.0, 5).expect("a");
    let b =
        jittered_seeds(&Aabb3::new(Point3::splat(-1.0), Point3::splat(7.0)), 1.0, 5).expect("b");
    let shared: Vec<&Point3> = a.iter().filter(|p| b.contains(p)).collect();
    assert!(shared.len() >= 4 * 4 * 4, "{}", shared.len());
    // Jitter amplitude.
    for p in &a {
        let off = *p - (*p).floor() - Vec3::splat(0.5);
        assert!(off.abs().max_element() <= 0.5 * JITTER + 1e-12, "{p}");
    }
}

/// How `SPACING_PER_MEAN_CELL` was measured: the mean Voronoi edge length over the seed
/// spacing for jittered grids (100 mm box, spacing 5 mm, 8 seeds). Run with
/// `--run-ignored only`.
#[test]
#[ignore = "measurement, not a check"]
fn measure_stochastic_edge_ratio() {
    let b = Aabb3::new(Point3::splat(-50.0), Point3::splat(50.0));
    let mut ratios = Vec::new();
    for seed in 0..8 {
        let (mean, n) = unclipped_mean(b, 5.0, seed);
        let r = mean / seed_spacing(5.0);
        eprintln!("seed {seed}: {n} beams, mean edge / spacing {r:.4}");
        ratios.push(r);
    }
    let m = ratios.iter().sum::<f64>() / ratios.len() as f64;
    eprintln!(
        "JITTER {JITTER}: mean edge / spacing {m:.4} → spacing per mean cell {:.4} (now \
         {SPACING_PER_MEAN_CELL})",
        1.0 / m
    );
}
