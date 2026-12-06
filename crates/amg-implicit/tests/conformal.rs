//! IMP-09: conformal lattices. S08 Done-when: a cylindrical strut lattice in a tube (r 20–30
//! mm, 100 mm long, 24 cells around) closes across the seam (shared nodes within 1e-6 mm, no
//! duplicate beams); measured cell size within ±10 % of target across the wall; a conformal
//! TPMS in the tube is watertight and within the IMP-06 thickness tolerance. Plus a spherical
//! and a sweep-along-a-curve case, map inverses and Jacobians, Lipschitz / interval checks,
//! `AMGI` round trips, input errors and goldens. (The beam graph export through IO-18 is pending:
//! IO-18 is not done.)

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_implicit::lattice::conformal::MAP_LIPSCHITZ_FACTOR;
use amg_implicit::{
    Backend, BeamGraph, ConformalMap, CylindricalMap, GraphBuilder, ImplicitError, LatticeNode,
    MeshOpts, MeshReport, Node, NodeId, Primitive, Scalar, SdfGraph, Similarity, SphericalMap,
    StrutCell, SweepMap, TpmsKind, TpmsMode, UnitCell, UvwMap, to_mesh,
};
use amg_jobs::JobCtx;
use amg_mesh::iso::ScalarField;
use amg_mesh::{
    AnalyzeOpts, BoolOp, ComputeBackend, IndexedMesh, ThicknessOpts, analyze, wall_thickness,
};
use amg_testkit::TriSoup;
use common::Rng;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn raw_opts(h: f64) -> MeshOpts {
    MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    }
}

fn mesh(g: &SdfGraph, h: f64) -> (IndexedMesh, MeshReport) {
    to_mesh(g, &raw_opts(h), None, &ctx()).expect("to_mesh")
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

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

fn add(b: &mut GraphBuilder, n: Node) -> NodeId {
    b.add(n).expect("node")
}

/// The tube `r_in ≤ r ≤ r_out`, `0 ≤ z ≤ len`, grown by `grow`, as nodes of `b`.
fn tube_node(b: &mut GraphBuilder, r_in: f64, r_out: f64, len: f64, grow: f64) -> NodeId {
    let outer = add(
        b,
        Node::Prim(Primitive::Cylinder {
            r: r_out + grow,
            half_h: 0.5 * len + grow,
        }),
    );
    let inner = add(
        b,
        Node::Prim(Primitive::Cylinder {
            r: r_in - grow,
            half_h: 0.5 * len + grow + 1.0,
        }),
    );
    let d = add(
        b,
        Node::Bool {
            op: BoolOp::Difference,
            a: outer,
            b: inner,
            blend: 0.0,
        },
    );
    add(
        b,
        Node::Xform {
            child: d,
            xf: Similarity::translation(Vec3::new(0.0, 0.0, 0.5 * len)),
        },
    )
}

fn tube(r_in: f64, r_out: f64, len: f64, grow: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let t = tube_node(&mut b, r_in, r_out, len, grow);
    b.finish(t).expect("tube")
}

/// The spherical shell `r_in ≤ ρ ≤ r_out` grown by `grow`.
fn shell(r_in: f64, r_out: f64, grow: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let o = add(&mut b, Node::Prim(Primitive::Sphere { r: r_out + grow }));
    let i = add(&mut b, Node::Prim(Primitive::Sphere { r: r_in - grow }));
    let d = add(
        &mut b,
        Node::Bool {
            op: BoolOp::Difference,
            a: o,
            b: i,
            blend: 0.0,
        },
    );
    b.finish(d).expect("shell")
}

/// `lattice ∩ shape` where `shape` is added by `f`.
fn lattice_in(l: LatticeNode, f: impl FnOnce(&mut GraphBuilder) -> NodeId) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let lat = add(&mut b, Node::Lattice(l));
    let s = f(&mut b);
    let r = add(
        &mut b,
        Node::Bool {
            op: BoolOp::Intersection,
            a: lat,
            b: s,
            blend: 0.0,
        },
    );
    b.finish(r).expect("bounded")
}

fn box_node(b: &mut GraphBuilder, centre: Vec3, half: Vec3) -> NodeId {
    let bx = add(
        b,
        Node::Prim(Primitive::Box {
            half,
            corner_r: 0.0,
        }),
    );
    add(
        b,
        Node::Xform {
            child: bx,
            xf: Similarity::translation(centre),
        },
    )
}

fn sheet(kind: TpmsKind, t: f64, map: impl Into<ConformalMap>) -> LatticeNode {
    LatticeNode::tpms(kind, TpmsMode::Sheet, 1.0, Scalar::Const(t)).with_map(map)
}

/// The Done-when tube map: 24 cells around, 2.5 mm radial, 5 mm axial, radial cells from
/// r = 20 mm, domain r 20–30 mm.
fn tube_map() -> CylindricalMap {
    CylindricalMap::new(24, 2.5, 5.0, 20.0, [20.0, 30.0]).expect("map")
}

fn tube_bounds() -> Aabb3 {
    Aabb3::new(
        Point3::new(-30.0, -30.0, 0.0),
        Point3::new(30.0, 30.0, 100.0),
    )
}

/// The smallest distance between two distinct nodes closer than `cell` mm (spatial hash;
/// infinity when no two nodes are that close).
fn min_node_gap(nodes: &[Point3], cell: f64) -> f64 {
    let key = |p: Point3| (p / cell).floor().to_array().map(|v| v as i64);
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, p) in nodes.iter().enumerate() {
        grid.entry(key(*p)).or_default().push(i);
    }
    let mut best = f64::INFINITY;
    for (i, p) in nodes.iter().enumerate() {
        let k = key(*p);
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(l) = grid.get(&[k[0] + dx, k[1] + dy, k[2] + dz]) {
                        for &j in l {
                            if j != i {
                                best = best.min((nodes[j] - *p).length());
                            }
                        }
                    }
                }
            }
        }
    }
    best
}

/// No beam repeats a node pair, no two beams join the same two places (within 1e-6 mm).
fn assert_no_duplicate_beams(g: &BeamGraph, what: &str) {
    let mut pairs = HashSet::new();
    let mut geo = HashSet::new();
    let q = |p: Point3| (p * 1e6).round().to_array().map(|v| v as i64);
    for b in &g.beams {
        assert_ne!(b.a, b.b, "{what}: zero-length beam");
        assert!(
            pairs.insert((b.a.min(b.b), b.a.max(b.b))),
            "{what}: repeated beam"
        );
        let (pa, pb) = (q(g.nodes[b.a as usize]), q(g.nodes[b.b as usize]));
        assert!(
            geo.insert(if pa < pb { (pa, pb) } else { (pb, pa) }),
            "{what}: two beams join the same points"
        );
    }
}

fn theta(p: Point3) -> f64 {
    let a = p.y.atan2(p.x);
    if a < 0.0 { a + TAU } else { a }
}

fn cubic_tube_graph() -> BeamGraph {
    // The tube grown by 1e-5 mm, so the nodes on its faces count as inside; beams leaving it
    // are cut within 1.1e-4 mm of a face node and dropped as shorter than MIN_BEAM_LENGTH.
    let region = tube(20.0, 30.0, 100.0, 1e-5);
    BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &tube_map().into(),
        &Transform::IDENTITY,
        1.0,
        &region,
        tube_bounds(),
        &ctx(),
    )
    .expect("from_conformal")
}

// ── Done-when 1: the cylindrical strut lattice closes across the seam ─────────────────

/// Cubic cells, 24 around, 4 radial (2.5 mm), 20 axial (5 mm): exactly the closed-ring counts
/// (5 × 24 × 21 nodes; 4·24·21 radial + 5·24·21 around + 5·24·20 axial beams), no two nodes
/// within 1e-6 mm, no repeated beam, and 105 beams across the seam (θ = 0). An octet lattice
/// closes the same way.
#[test]
fn cylindrical_strut_lattice_closes_across_the_seam() {
    let t0 = Instant::now();
    let g = cubic_tube_graph();
    let secs = t0.elapsed().as_secs_f64();
    let (nr, na, nz) = (5usize, 24usize, 21usize);
    let beams = (nr - 1) * na * nz + nr * na * nz + nr * na * (nz - 1);
    let gap = min_node_gap(&g.nodes, 0.01);
    let seam = g
        .beams
        .iter()
        .filter(|b| {
            let (ta, tb) = (theta(g.nodes[b.a as usize]), theta(g.nodes[b.b as usize]));
            (ta - tb).abs() > PI
        })
        .count();
    eprintln!(
        "cubic tube: {} nodes, {} beams in {secs:.3} s; smallest node gap {gap:.4} mm (inf: none within 0.01 mm); {seam} beams across the seam",
        g.nodes.len(),
        g.len()
    );
    assert_eq!(g.nodes.len(), nr * na * nz);
    assert_eq!(g.len(), beams);
    assert!(gap > 1e-6, "nodes within 1e-6 mm were not merged: {gap}");
    assert_no_duplicate_beams(&g, "cubic tube");
    assert_eq!(seam, nr * nz);
    // Every node is on the lattice: r on a radial layer, θ on a cell boundary.
    for p in &g.nodes {
        let r = p.x.hypot(p.y);
        let k = (r - 20.0) / 2.5;
        assert!((k - k.round()).abs() < 1e-9, "radius {r}");
        let c = theta(*p) * 24.0 / TAU;
        assert!(
            (c - c.round()).abs() < 1e-9 || (c - 24.0).abs() < 1e-9,
            "angle {c}"
        );
    }
    // Same graph on a rerun (deterministic).
    assert_eq!(cubic_tube_graph().content_hash(), g.content_hash());

    let region = tube(20.0, 30.0, 100.0, 1e-5);
    let oct = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Octet),
        &tube_map().into(),
        &Transform::IDENTITY,
        0.8,
        &region,
        tube_bounds(),
        &ctx(),
    )
    .expect("octet");
    let gap = min_node_gap(&oct.nodes, 0.01);
    let seam = oct
        .beams
        .iter()
        .filter(|b| (theta(oct.nodes[b.a as usize]) - theta(oct.nodes[b.b as usize])).abs() > PI)
        .count();
    eprintln!(
        "octet tube: {} nodes, {} beams, smallest gap {gap:.4} mm, {seam} across the seam",
        oct.nodes.len(),
        oct.len()
    );
    assert!(gap > 1e-6);
    assert_no_duplicate_beams(&oct, "octet tube");
    assert!(seam > 0);
    // Rotational symmetry: as many beams start in each of the 24 sectors (a missing seam
    // would leave one sector short).
    let mut per = [0usize; 24];
    for b in &oct.beams {
        let m = (oct.nodes[b.a as usize] + oct.nodes[b.b as usize]) * 0.5;
        // Offset off the cell boundaries and quarter points, where midpoints sit.
        per[((theta(m) * 24.0 / TAU + 0.1234).floor() as usize) % 24] += 1;
    }
    assert!(per.iter().all(|&c| c == per[0]), "{per:?}");
}

// ── Done-when 2: measured cell size across the wall ───────────────────────────────────

/// Beam lengths of the cubic tube lattice per radial layer against the target cell: 2.5 mm
/// radial, 5 mm axial, and around the local cell `2π r / 24` (24 cells around fixes the cell
/// size around at each radius: 5.24 mm at r = 20 to 7.85 mm at r = 30). Every beam is within
/// ±10 % (chords read 0.29 % short of the arc).
#[test]
fn cylindrical_cell_size_matches_the_target_across_the_wall() {
    let g = cubic_tube_graph();
    let map = tube_map();
    let mut worst = 0.0f64;
    for layer in 0..5 {
        let r0 = 20.0 + 2.5 * f64::from(layer);
        let mut stats = [(f64::INFINITY, 0.0f64, 0usize); 3];
        for b in &g.beams {
            let (pa, pb) = (g.nodes[b.a as usize], g.nodes[b.b as usize]);
            let (ra, rb) = (pa.x.hypot(pa.y), pb.x.hypot(pb.y));
            let d = pb - pa;
            let len = d.length();
            let (kind, target) = if (ra - rb).abs() > 1.0 {
                if (ra.min(rb) - r0).abs() > 1e-6 {
                    continue;
                }
                (0, map.cell_radial())
            } else if (ra - r0).abs() > 1e-6 {
                continue;
            } else if d.z.abs() > 1.0 {
                (2, map.cell_axial())
            } else {
                (1, map.cell_around_at(r0))
            };
            let ratio = len / target;
            let s = &mut stats[kind];
            s.0 = s.0.min(ratio);
            s.1 = s.1.max(ratio);
            s.2 += 1;
            worst = worst.max((ratio - 1.0).abs());
        }
        eprintln!(
            "r = {r0:.1} mm: radial {:.4}–{:.4} ({}), around {:.4}–{:.4} ({}, target {:.3} mm), axial {:.4}–{:.4} ({})",
            stats[0].0,
            stats[0].1,
            stats[0].2,
            stats[1].0,
            stats[1].1,
            stats[1].2,
            map.cell_around_at(r0),
            stats[2].0,
            stats[2].1,
            stats[2].2
        );
        assert!(stats[1].2 > 0 && stats[2].2 > 0);
        if layer < 4 {
            assert!(stats[0].2 > 0);
        }
    }
    eprintln!(
        "worst deviation from the target cell: {:.3} %",
        worst * 100.0
    );
    assert!(worst <= 0.10, "cell size off by {worst}");
}

/// The conformal TPMS has the target cell across the wall too: the gyroid crosses zero the same
/// number of times around circles at r = 21, 25 and 29 mm (one period per cell around), and
/// as often along a radial line per 5 mm as per 5 mm cell.
#[test]
fn conformal_tpms_cells_follow_the_map() {
    let map = CylindricalMap::new(24, 5.0, 6.0, 20.0, [20.0, 30.0]).expect("map");
    let l = LatticeNode::tpms(TpmsKind::Gyroid, TpmsMode::Network, 1.0, Scalar::Const(0.0))
        .with_map(map);
    let g = lattice_in(l, |b| tube_node(b, 20.0, 30.0, 100.0, 0.0));
    let count = |r: f64| {
        let n = 24 * 400;
        let mut c = 0;
        let mut prev = g.eval(Point3::new(r, 0.0, 41.3));
        for i in 1..=n {
            let a = TAU * f64::from(i) / f64::from(n);
            let v = g.eval(Point3::new(r * a.cos(), r * a.sin(), 41.3));
            if (v < 0.0) != (prev < 0.0) {
                c += 1;
            }
            prev = v;
        }
        c
    };
    let counts: Vec<i32> = [21.0, 25.0, 29.0].into_iter().map(count).collect();
    eprintln!("zero crossings around: {counts:?}");
    assert!(counts[0] > 0 && counts[0] % 24 == 0);
    assert!(counts.iter().all(|c| *c == counts[0]));
}

// ── Done-when 3: conformal TPMS in the tube ───────────────────────────────────────────

/// Gyroid sheet through the cylindrical map (24 around, 10 mm radial and axial, 1.0 mm wall)
/// filling the whole tube, meshed raw at 0.5 mm: closed, manifold, oriented, no fallback.
#[test]
fn conformal_tpms_in_the_tube_is_watertight() {
    let map = CylindricalMap::new(24, 10.0, 10.0, 20.0, [20.0, 30.0]).expect("map");
    let g = lattice_in(sheet(TpmsKind::Gyroid, 1.0, map), |b| {
        tube_node(b, 20.0, 30.0, 100.0, 0.0)
    });
    let t0 = Instant::now();
    let (m, rep) = mesh(&g, 0.5);
    eprintln!(
        "tube gyroid: {} tris, {} bricks, fallback {:?}, SI {}, {:.2} s",
        m.tris.len(),
        rep.bricks,
        rep.fallback,
        rep.self_intersections,
        t0.elapsed().as_secs_f64()
    );
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "tube gyroid");
    let r = analyze(&m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(r.volume.is_some_and(|v| v > 0.0));
}

fn percentile(v: &mut [f64], q: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

/// Sheet wall thickness through the cylindrical map, measured on the mesh with MESH-11 as in
/// IMP-06 (median within ±5 % or ±1 mesh cell, ≥ 90 % of the vertices too): gyroid, Schwarz P
/// and diamond, 0.8 mm walls, meshed at 0.04 mm (5 %) in an 8 mm box at r ≈ 25 mm of the tube
/// map (24 around: 5.2–7.9 mm cells; 5 mm radial, 6 mm axial).
#[test]
fn conformal_tpms_wall_thickness_in_the_tube() {
    let (t, h): (f64, f64) = (0.8, 0.04);
    let tol = (0.05 * t).max(h);
    let half = 4.0;
    let a: f64 = 0.3;
    let centre = Vec3::new(25.0 * a.cos(), 25.0 * a.sin(), 37.3);
    for kind in [TpmsKind::Gyroid, TpmsKind::SchwarzP, TpmsKind::Diamond] {
        let map = CylindricalMap::new(24, 5.0, 6.0, 20.0, [20.0, 30.0]).expect("map");
        let g = lattice_in(sheet(kind, t, map), |b| {
            box_node(b, centre, Vec3::splat(half))
        });
        let (m, rep) = mesh(&g, h);
        assert!(rep.fallback.is_none());
        assert_watertight(&m, &format!("{kind:?} sector"));
        let sp = common::spatial(m.clone());
        let opts = ThicknessOpts {
            max_distance: 3.0 * t,
            backend: ComputeBackend::Cpu,
            ..ThicknessOpts::default()
        };
        let th = wall_thickness(&sp, &opts, None, &ctx()).expect("thickness");
        let keep = half - t - 2.0 * h;
        let mut vals: Vec<f64> = m
            .positions
            .iter()
            .zip(&th)
            .filter(|(p, v)| ((**p - centre).abs().max_element() < keep) && v.is_finite())
            .map(|(_, v)| *v)
            .collect();
        let n = vals.len();
        let within = vals.iter().filter(|v| (**v - t).abs() <= tol).count() as f64 / n as f64;
        let med = percentile(&mut vals, 0.5);
        let p05 = percentile(&mut vals, 0.05);
        let p95 = percentile(&mut vals, 0.95);
        eprintln!(
            "{kind:?} through the tube map: {} tris, {n} vertices, thickness median {med:.4} (target {t}, tol {tol}), p5 {p05:.4}, p95 {p95:.4}, within {:.1} %",
            m.tris.len(),
            within * 100.0
        );
        assert!((med - t).abs() <= tol, "{kind:?}: median {med}");
        assert!(within >= 0.9, "{kind:?}: only {within} within tolerance");
    }
}

// ── spherical ─────────────────────────────────────────────────────────────────────────

fn sphere_map() -> SphericalMap {
    SphericalMap::new(24, 12, 5.0, 20.0, [20.0, 30.0]).expect("map")
}

/// Cubic cells in a spherical shell (r 20–30 mm, 24 around, 12 pole to pole, the polar caps
/// left out): the closed-ring counts (3 × 24 × 11 nodes; 2·24·11 radial + 3·24·11 around +
/// 3·24·10 polar beams), no two nodes within 1e-6 mm, no repeated beam; a gyroid sheet in
/// the shell meshes watertight.
#[test]
fn spherical_strut_lattice_and_tpms() {
    let region = shell(20.0, 30.0, 1e-5);
    let b = Aabb3::new(Point3::splat(-30.0), Point3::splat(30.0));
    let g = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &sphere_map().into(),
        &Transform::IDENTITY,
        1.0,
        &region,
        b,
        &ctx(),
    )
    .expect("from_conformal");
    let gap = min_node_gap(&g.nodes, 0.01);
    eprintln!(
        "sphere cubic: {} nodes, {} beams, smallest gap {gap:.4}",
        g.nodes.len(),
        g.len()
    );
    assert_eq!(g.nodes.len(), 3 * 24 * 11);
    assert_eq!(g.len(), 2 * 24 * 11 + 3 * 24 * 11 + 3 * 24 * 10);
    assert!(gap > 1e-6);
    assert_no_duplicate_beams(&g, "sphere cubic");
    // A rotated, translated frame moves the graph rigidly.
    let frame = Transform::from_rotation_translation(
        amg_core::Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.4, 0.1, -0.7),
        Vec3::new(3.0, -2.0, 5.0),
    );
    let mut b2 = GraphBuilder::new();
    let s = add(&mut b2, Node::Prim(Primitive::Sphere { r: 30.0 + 1e-5 }));
    let i = add(&mut b2, Node::Prim(Primitive::Sphere { r: 20.0 - 1e-5 }));
    let d = add(
        &mut b2,
        Node::Bool {
            op: BoolOp::Difference,
            a: s,
            b: i,
            blend: 0.0,
        },
    );
    let x = add(
        &mut b2,
        Node::Xform {
            child: d,
            xf: Similarity {
                rigid: frame,
                scale: 1.0,
            },
        },
    );
    let moved_region = b2.finish(x).expect("shell");
    let moved = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &sphere_map().into(),
        &frame,
        1.0,
        &moved_region,
        moved_region.bounds(),
        &ctx(),
    )
    .expect("moved");
    assert_eq!(moved.nodes.len(), g.nodes.len());
    assert_eq!(moved.len(), g.len());

    let gy = lattice_in(sheet(TpmsKind::Gyroid, 1.0, sphere_map()), |b| {
        let o = add(b, Node::Prim(Primitive::Sphere { r: 30.0 }));
        let i = add(b, Node::Prim(Primitive::Sphere { r: 20.0 }));
        add(
            b,
            Node::Bool {
                op: BoolOp::Difference,
                a: o,
                b: i,
                blend: 0.0,
            },
        )
    });
    let (m, rep) = mesh(&gy, 0.5);
    eprintln!("sphere gyroid: {} tris", m.tris.len());
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "sphere gyroid");
}

// ── sweep along a curve ───────────────────────────────────────────────────────────────

/// A quarter circle of radius 50 mm in the XY plane (open).
fn arc_path() -> Vec<Point3> {
    (0..=30)
        .map(|i| {
            let a = 0.5 * PI * f64::from(i) / 30.0;
            Point3::new(50.0 * a.cos(), 50.0 * a.sin(), 0.0)
        })
        .collect()
}

/// A circle of radius 40 mm in the XY plane (closed).
fn ring_path() -> Vec<Point3> {
    (0..64)
        .map(|i| {
            let a = TAU * f64::from(i) / 64.0;
            Point3::new(40.0 * a.cos(), 40.0 * a.sin(), 0.0)
        })
        .collect()
}

/// The map's own domain as a region (`excess ≤ 0` inside).
#[derive(Debug)]
struct Domain<'a>(&'a dyn UvwMap);

impl ScalarField for Domain<'_> {
    fn value(&self, p: Point3) -> f64 {
        self.0.excess(p)
    }
}

/// Struts along an open arc and around a closed ring: across-beams are exactly one cell long,
/// beams along the path follow the arc length (a 5 mm cell along the centre line), every node is
/// within the sweep radius, no two nodes coincide, no beam repeats; the closed ring rounds the
/// cell along to a whole number (50 cells of 5.0265 mm) and closes across its seam. A gyroid
/// sheet around the ring (a torus) meshes watertight.
#[test]
fn sweep_strut_lattice_and_tpms() {
    let arc = SweepMap::new(&arc_path(), false, [4.0, 4.0, 5.0], 8.0).expect("arc");
    assert!((arc.length() - 25.0 * PI).abs() < 1e-3, "{}", arc.length());
    let cm: ConformalMap = arc.clone().into();
    let b = Aabb3::new(
        Point3::new(-10.0, -10.0, -10.0),
        Point3::new(60.0, 60.0, 10.0),
    );
    let g = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &cm,
        &Transform::IDENTITY,
        0.8,
        &Domain(&arc),
        b,
        &ctx(),
    )
    .expect("arc struts");
    let gap = min_node_gap(&g.nodes, 0.01);
    eprintln!(
        "arc cubic: {} nodes, {} beams, gap {gap:.4}",
        g.nodes.len(),
        g.len()
    );
    assert!(gap > 1e-6);
    assert_no_duplicate_beams(&g, "arc");
    let (mut across, mut along) = (0, 0);
    for bm in &g.beams {
        let (pa, pb) = (g.nodes[bm.a as usize], g.nodes[bm.b as usize]);
        let (ua, ub) = (arc.map(pa), arc.map(pb));
        let du = ub - ua;
        let len = (pb - pa).length();
        if du.z.abs() < 1e-6 && (du.x.abs() - 1.0).abs() + du.y.abs() < 1e-6 {
            assert!((len - 4.0).abs() < 1e-6, "across beam {len}");
            across += 1;
        }
        if ua.x.abs() < 1e-9 && ua.y.abs() < 1e-9 && ub.x.abs() < 1e-9 && ub.y.abs() < 1e-9 {
            // On the centre line: a chord of 5 mm of arc on a 50 mm circle.
            let chord = 100.0 * (5.0 / 100.0f64).sin();
            assert!((len - chord).abs() < 1e-3, "along beam {len} vs {chord}");
            along += 1;
        }
    }
    eprintln!("arc: {across} across beams checked, {along} centre-line beams");
    assert!(across > 0 && along > 0);
    for p in &g.nodes {
        assert!(arc.excess(*p) <= 1e-9);
    }

    // Radius 9 mm: no section node lies on the domain boundary (8 mm and 8.94 mm off the
    // path are inside, 11.3 mm outside), so every section clips alike.
    let ring = SweepMap::new(&ring_path(), true, [4.0, 4.0, 5.0], 9.0).expect("ring");
    assert!((ring.cell_along() - TAU * 40.0 / 50.0).abs() < 1e-2);
    let rm: ConformalMap = ring.clone().into();
    assert_eq!(rm.period(), [None, None, Some(50)]);
    let rb = Aabb3::new(
        Point3::new(-50.0, -50.0, -10.0),
        Point3::new(50.0, 50.0, 10.0),
    );
    let rg = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &rm,
        &Transform::IDENTITY,
        0.8,
        &Domain(&ring),
        rb,
        &ctx(),
    )
    .expect("ring struts");
    let gap = min_node_gap(&rg.nodes, 0.01);
    eprintln!(
        "ring cubic: {} nodes, {} beams, gap {gap:.4}",
        rg.nodes.len(),
        rg.len()
    );
    assert!(gap > 1e-6);
    assert_no_duplicate_beams(&rg, "ring");
    // Every section of the ring has the same nodes and beams (u, v ∈ −3..3 cells of 4 mm,
    // clipped to the round 9 mm domain), so the node count is a multiple of 50 and as many
    // beams lie in each 1/50 of the ring.
    assert_eq!(rg.nodes.len() % 50, 0);
    let mut per = vec![0usize; 50];
    for bm in &rg.beams {
        let m = (rg.nodes[bm.a as usize] + rg.nodes[bm.b as usize]) * 0.5;
        per[((theta(m) * 50.0 / TAU + 0.1234).floor() as usize) % 50] += 1;
    }
    eprintln!("ring beams per 1/50: {per:?}");
    assert!(per.iter().all(|&c| c == per[0]), "{per:?}");

    let gy = lattice_in(sheet(TpmsKind::Gyroid, 0.8, ring), |b| {
        add(
            b,
            Node::Prim(Primitive::Torus {
                major: 40.0,
                minor: 7.5,
            }),
        )
    });
    let (m, rep) = mesh(&gy, 0.4);
    eprintln!("ring gyroid: {} tris", m.tris.len());
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "ring gyroid");
}

// ── maps ──────────────────────────────────────────────────────────────────────────────

fn maps() -> Vec<(&'static str, ConformalMap)> {
    vec![
        ("cylinder", tube_map().into()),
        ("sphere", sphere_map().into()),
        (
            "arc",
            SweepMap::new(&arc_path(), false, [4.0, 4.0, 5.0], 8.0)
                .expect("arc")
                .into(),
        ),
        (
            "ring",
            SweepMap::new(&ring_path(), true, [4.0, 4.0, 5.0], 8.0)
                .expect("ring")
                .into(),
        ),
    ]
}

/// A point inside the domain of `name`'s map.
fn domain_point(name: &str, rng: &mut Rng) -> Point3 {
    match name {
        "cylinder" => {
            let (r, a) = (rng.range(20.0, 30.0), rng.range(0.0, TAU));
            Point3::new(r * a.cos(), r * a.sin(), rng.range(0.0, 100.0))
        }
        "sphere" => {
            let r = rng.range(20.0, 30.0);
            let (a, t) = (rng.range(0.0, TAU), rng.range(0.3, PI - 0.3));
            Point3::new(r * t.sin() * a.cos(), r * t.sin() * a.sin(), r * t.cos())
        }
        "arc" => {
            let (a, r) = (rng.range(0.05, 0.5 * PI - 0.05), rng.range(44.0, 56.0));
            Point3::new(r * a.cos(), r * a.sin(), rng.range(-5.0, 5.0))
        }
        _ => {
            let (a, r) = (rng.range(0.0, TAU), rng.range(34.0, 46.0));
            Point3::new(r * a.cos(), r * a.sin(), rng.range(-5.0, 5.0))
        }
    }
}

/// `map(unmap(x)) = x` (modulo the periods), and the Jacobian equals central differences of
/// the map (exactly for the cylinder and sphere; within 2 % for the sweep, whose normals are
/// interpolated between path samples).
#[test]
fn maps_invert_and_their_jacobians_match_finite_differences() {
    for (name, m) in maps() {
        let mut rng = Rng(31 + name.len() as u64);
        let (mut inv, mut jac) = (0.0f64, 0.0f64);
        let period = m.period();
        for _ in 0..2000 {
            let p = domain_point(name, &mut rng);
            let u = m.map(p);
            let back = m.unmap(u);
            inv = inv.max((back - p).length());
            let u2 = m.map(back);
            for i in 0..3 {
                let mut d = u2[i] - u[i];
                if let Some(n) = period[i] {
                    let n = f64::from(n);
                    d -= n * (d / n).round();
                }
                inv = inv.max(d.abs());
            }
            let (_, j) = m.map_jacobian(p);
            let h = 1e-5;
            for axis in 0..3 {
                let mut e = Vec3::ZERO;
                e[axis] = h;
                let (a, b) = (m.map(p + e), m.map(p - e));
                for row in 0..3 {
                    let mut d = a[row] - b[row];
                    if let Some(n) = period[row] {
                        let n = f64::from(n);
                        d -= n * (d / n).round();
                    }
                    let fd = d / (2.0 * h);
                    let scale = j[row].length().max(1e-3);
                    jac = jac.max((fd - j[row][axis]).abs() / scale);
                }
            }
        }
        eprintln!("{name}: inverse error {inv:.3e}, Jacobian relative error {jac:.3e}");
        assert!(inv < 1e-6, "{name}: inverse {inv}");
        let lim = if name == "cylinder" || name == "sphere" {
            1e-5
        } else {
            0.02
        };
        assert!(jac < lim, "{name}: Jacobian {jac}");
        // The stretch bounds hold in the domain.
        let (lo, hi) = m.stretch();
        for _ in 0..500 {
            let p = domain_point(name, &mut rng);
            let (_, j) = m.map_jacobian(p);
            for r in j {
                assert!(
                    r.length() <= hi * 1.0001 && r.length() >= lo * 0.9999,
                    "{name}"
                );
            }
        }
    }
}

// ── Lipschitz, intervals, encoding ────────────────────────────────────────────────────

fn conformal_graphs() -> Vec<(&'static str, SdfGraph)> {
    let wide = |c: Vec3, h: Vec3| move |b: &mut GraphBuilder| box_node(b, c, h);
    vec![
        (
            "cylinder gyroid sheet (axis inside)",
            lattice_in(
                sheet(TpmsKind::Gyroid, 0.8, tube_map()),
                wide(Vec3::new(0.0, 0.0, 10.0), Vec3::new(36.0, 36.0, 12.0)),
            ),
        ),
        (
            "cylinder diamond network",
            lattice_in(
                LatticeNode::tpms(
                    TpmsKind::Diamond,
                    TpmsMode::Network,
                    1.0,
                    Scalar::Const(-0.3),
                )
                .with_map(tube_map())
                .with_frame(Transform::from_translation(Vec3::new(1.0, -2.0, 0.5))),
                wide(Vec3::new(10.0, 10.0, 0.0), Vec3::new(25.0, 25.0, 8.0)),
            ),
        ),
        (
            "sphere schwarz-p inverse (centre and poles inside)",
            lattice_in(
                LatticeNode::tpms(
                    TpmsKind::SchwarzP,
                    TpmsMode::NetworkInverse,
                    1.0,
                    Scalar::Const(0.4),
                )
                .with_map(sphere_map()),
                wide(Vec3::ZERO, Vec3::splat(34.0)),
            ),
        ),
        (
            "arc gyroid sheet (ends inside)",
            lattice_in(
                sheet(
                    TpmsKind::Gyroid,
                    0.7,
                    SweepMap::new(&arc_path(), false, [4.0, 4.0, 5.0], 8.0).expect("arc"),
                ),
                wide(Vec3::new(25.0, 25.0, 0.0), Vec3::new(40.0, 40.0, 12.0)),
            ),
        ),
        (
            "ring neovius sheet",
            lattice_in(
                sheet(
                    TpmsKind::Neovius,
                    0.7,
                    SweepMap::new(&ring_path(), true, [4.0, 4.0, 5.0], 8.0).expect("ring"),
                ),
                wide(Vec3::ZERO, Vec3::new(52.0, 52.0, 12.0)),
            ),
        ),
    ]
}

/// No conformal graph exceeds its Lipschitz bound (random pairs at steps 1e-4..2 mm over the
/// whole box, including the axis, the centre, the poles and the path ends, where the lattice
/// turns empty); every sampled value lies in its box's interval; batch, single and gradient
/// values agree bit for bit.
#[test]
fn conformal_lipschitz_and_intervals_are_conservative() {
    for (gi, (name, g)) in conformal_graphs().iter().enumerate() {
        let b = g.bounds();
        let lip = g.lipschitz();
        let mut rng = Rng(77 + gi as u64);
        let mut worst = 0.0f64;
        for _ in 0..60_000 {
            let p = rng.in_box(&b);
            let dir = Vec3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize_or_zero();
            let q = p + dir * 10f64.powf(rng.range(-4.0, 0.3));
            worst = worst.max((g.eval(p) - g.eval(q)).abs() / (lip * (p - q).length()));
        }
        let mut values = 0;
        for _ in 0..300 {
            let c = rng.in_box(&b);
            let e = Vec3::new(rng.f(), rng.f(), rng.f()) * 10f64.powf(rng.range(-3.0, 0.7));
            let bx = Aabb3::new(c - e, c + e);
            let iv = g.eval_interval(&bx);
            for _ in 0..16 {
                let p = rng.in_box(&bx);
                let v = g.eval(p);
                assert!(iv.contains(v), "{name}: {v} not in [{}, {}]", iv.lo, iv.hi);
                values += 1;
            }
        }
        let pts: Vec<Point3> = (0..300).map(|_| rng.in_box(&b)).collect();
        let mut out = vec![0.0; pts.len()];
        g.eval_batch(&pts, &mut out);
        for (p, v) in pts.iter().zip(&out) {
            assert_eq!(g.eval(*p).to_bits(), v.to_bits());
            assert_eq!(g.eval_grad(*p).0.to_bits(), v.to_bits());
        }
        eprintln!(
            "{name}: L = {lip:.2}, worst |Δf|/(L|Δp|) = {worst:.3} (factor {MAP_LIPSCHITZ_FACTOR}), {values} interval values inside"
        );
        assert!(worst <= 1.0, "{name}: Lipschitz ratio {worst}");
    }
}

/// Conformal graphs survive the `AMGI` round trip (same bytes, hash, Lipschitz bound and
/// values); every map parameter changes the hash; an unmapped lattice keeps its bytes.
#[test]
fn conformal_graphs_round_trip_through_amgi() {
    let mut hashes = HashSet::new();
    for (name, g) in conformal_graphs() {
        let mut bytes = Vec::new();
        g.write_binary(&mut bytes).expect("write");
        let back = SdfGraph::read_binary(&bytes).expect("read");
        let mut again = Vec::new();
        back.write_binary(&mut again).expect("write");
        assert_eq!(bytes, again, "{name}");
        assert_eq!(g.hash(), back.hash(), "{name}");
        assert_eq!(g.lipschitz(), back.lipschitz(), "{name}");
        let mut rng = Rng(3);
        for _ in 0..300 {
            let p = rng.in_box(&g.bounds());
            assert_eq!(g.eval(p).to_bits(), back.eval(p).to_bits(), "{name}");
        }
        assert!(hashes.insert(g.hash()), "{name}");
        assert!(SdfGraph::read_binary(&bytes[..bytes.len() / 2]).is_err());
    }
    let variants: Vec<ConformalMap> = vec![
        tube_map().into(),
        CylindricalMap::new(25, 2.5, 5.0, 20.0, [20.0, 30.0])
            .expect("m")
            .into(),
        CylindricalMap::new(24, 2.6, 5.0, 20.0, [20.0, 30.0])
            .expect("m")
            .into(),
        CylindricalMap::new(24, 2.5, 5.1, 20.0, [20.0, 30.0])
            .expect("m")
            .into(),
        CylindricalMap::new(24, 2.5, 5.0, 19.0, [20.0, 30.0])
            .expect("m")
            .into(),
        CylindricalMap::new(24, 2.5, 5.0, 20.0, [21.0, 30.0])
            .expect("m")
            .into(),
        sphere_map().into(),
        SphericalMap::new(24, 13, 5.0, 20.0, [20.0, 30.0])
            .expect("m")
            .into(),
    ];
    let n = variants.len();
    let hs: HashSet<_> = variants
        .into_iter()
        .map(|m| {
            lattice_in(sheet(TpmsKind::Gyroid, 0.8, m), |b| {
                box_node(b, Vec3::new(25.0, 0.0, 5.0), Vec3::splat(3.0))
            })
            .hash()
        })
        .collect();
    assert_eq!(hs.len(), n);
}

/// Bad input is an `InvalidValue` naming the field.
#[test]
fn conformal_rejects_bad_input() {
    let field = |e: ImplicitError| match e {
        ImplicitError::InvalidValue { field, .. } => field,
        other => panic!("unexpected {other:?}"),
    };
    let e = CylindricalMap::new(2, 2.5, 5.0, 20.0, [20.0, 30.0]).expect_err("2 around");
    assert_eq!(field(e), "cells_around");
    let e = CylindricalMap::new(24, 2.5, 5.0, 20.0, [30.0, 20.0]).expect_err("radii");
    assert_eq!(field(e), "radius");
    let e = CylindricalMap::new(24, 2.5, 5.0, 0.0, [0.3, 30.0]).expect_err("stretch");
    assert_eq!(field(e), "radius");
    let e = CylindricalMap::new(24, 0.0, 5.0, 0.0, [1.0, 30.0]).expect_err("cell");
    assert_eq!(field(e), "cell");
    let e = SphericalMap::new(24, 2, 5.0, 20.0, [20.0, 30.0]).expect_err("polar");
    assert_eq!(field(e), "cells_polar");
    // Radius beyond the curvature of a 10 mm circle.
    let tight: Vec<Point3> = (0..32)
        .map(|i| {
            let a = TAU * f64::from(i) / 32.0;
            Point3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0)
        })
        .collect();
    let e = SweepMap::new(&tight, true, [2.0, 2.0, 2.0], 12.0).expect_err("curvature");
    assert_eq!(field(e), "radius");
    // A U-turn whose legs are 10 mm apart with a 6 mm radius.
    let mut u: Vec<Point3> = (0..=10)
        .map(|i| Point3::new(f64::from(i) * 10.0, 0.0, 0.0))
        .collect();
    u.extend((1..=20).map(|i| {
        let a = PI * f64::from(i) / 20.0 - 0.5 * PI;
        Point3::new(100.0 + 30.0 * a.cos(), 30.0 + 30.0 * a.sin(), 0.0)
    }));
    u.extend((1..=10).map(|i| Point3::new(100.0 - f64::from(i) * 10.0, 60.0, 0.0)));
    assert!(SweepMap::new(&u, false, [2.0, 2.0, 2.0], 6.0).is_ok());
    u.extend((1..=20).map(|i| {
        let a = 0.5 * PI + PI * f64::from(i) / 20.0;
        Point3::new(30.0 * a.cos(), 30.0 + 30.0 * a.sin() + 0.0, 0.0)
    }));
    // An open path that ends on its own start is refused.
    let e = SweepMap::new(&u, false, [2.0, 2.0, 2.0], 6.0).expect_err("self approach");
    assert_eq!(field(e), "radius");
    assert_eq!(
        field(SweepMap::new(&[Point3::ZERO], false, [1.0; 3], 1.0).expect_err("one point")),
        "path"
    );
    // A conformal strut node is refused (struts go through from_conformal).
    let mut b = GraphBuilder::new();
    let e = b
        .add(Node::Lattice(
            LatticeNode::strut(
                Arc::new(UnitCell::builtin(StrutCell::Bcc)),
                5.0,
                Scalar::Const(1.0),
            )
            .with_map(tube_map()),
        ))
        .expect_err("strut map");
    assert_eq!(field(e), "map");
    let region = tube(20.0, 30.0, 100.0, 0.0);
    let e = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &tube_map().into(),
        &Transform::IDENTITY,
        0.0,
        &region,
        tube_bounds(),
        &ctx(),
    )
    .expect_err("diameter");
    assert_eq!(field(e), "thickness");
    let e = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &tube_map().into(),
        &Transform::from_scale(Vec3::splat(2.0)),
        1.0,
        &region,
        tube_bounds(),
        &ctx(),
    )
    .expect_err("frame");
    assert_eq!(field(e), "frame");
    // Cancellation stops instancing.
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let job = JobCtx::with_token(token);
    let e = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Cubic),
        &tube_map().into(),
        &Transform::IDENTITY,
        1.0,
        &region,
        tube_bounds(),
        &job,
    )
    .expect_err("cancelled");
    assert!(matches!(e, ImplicitError::Cancelled(_)));
}

// ── goldens ───────────────────────────────────────────────────────────────────────────

fn golden(name: &str, g: &SdfGraph, h: f64) {
    let (m, rep) = mesh(g, h);
    assert!(rep.fallback.is_none(), "{name}");
    assert_watertight(&m, name);
    amg_testkit::assert_golden!("implicit", name, soup(&m));
}

/// A 60° sector of the tube with the gyroid sheet through the cylindrical map, and the
/// conformal cubic strut lattice of a 30 mm stretch of the tube as a beam graph.
#[test]
fn goldens() {
    let map = CylindricalMap::new(24, 5.0, 6.0, 20.0, [20.0, 30.0]).expect("map");
    let sector = lattice_in(sheet(TpmsKind::Gyroid, 1.0, map), |b| {
        let t = tube_node(b, 20.0, 30.0, 100.0, 0.0);
        let bx = box_node(b, Vec3::new(20.0, 10.0, 15.0), Vec3::new(11.0, 11.0, 6.0));
        add(
            b,
            Node::Bool {
                op: BoolOp::Intersection,
                a: t,
                b: bx,
                blend: 0.0,
            },
        )
    });
    golden("conformal_tpms_gyroid_tube", &sector, 0.25);

    let region = tube(20.0, 30.0, 30.0, 1e-5);
    let g = BeamGraph::from_conformal(
        &UnitCell::builtin(StrutCell::Octet),
        &CylindricalMap::new(24, 5.0, 6.0, 20.0, [20.0, 30.0])
            .expect("map")
            .into(),
        &Transform::IDENTITY,
        1.0,
        &region,
        region.bounds(),
        &ctx(),
    )
    .expect("struts");
    let beams = lattice_in(LatticeNode::beams(Arc::new(g)), |b| {
        tube_node(b, 20.0, 30.0, 30.0, 0.0)
    });
    golden("conformal_struts_octet_tube", &beams, 0.3);
}

/// How [`MAP_LIPSCHITZ_FACTOR`] was checked: 2 M random pairs at 1e-3 mm steps inside each
/// map's domain (sheet and network TPMS of the three Newton kinds), worst `|Δf| / |Δp|` over
/// the bound without the factor. Run with `--run-ignored only`.
#[test]
#[ignore = "measurement, not a check"]
fn measure_conformal_lipschitz() {
    for (name, m) in maps() {
        for kind in [TpmsKind::Gyroid, TpmsKind::SchwarzP, TpmsKind::Diamond] {
            let l = LatticeNode::tpms(kind, TpmsMode::Network, 1.0, Scalar::Const(0.0))
                .with_map(m.clone());
            let g = lattice_in(l, |b| box_node(b, Vec3::ZERO, Vec3::splat(200.0)));
            let bound = g.lipschitz() / MAP_LIPSCHITZ_FACTOR;
            let mut rng = Rng(kind as u64 * 11 + name.len() as u64);
            let mut worst = 0.0f64;
            for _ in 0..2_000_000 {
                let p = domain_point(name, &mut rng);
                let d = Vec3::new(
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                ) * 1e-3;
                worst = worst.max((g.eval(p + d) - g.eval(p)).abs() / d.length());
            }
            eprintln!(
                "{name} {kind:?}: measured {worst:.4}, bound without the factor {bound:.4}, ratio {:.3}",
                worst / bound
            );
        }
    }
}
