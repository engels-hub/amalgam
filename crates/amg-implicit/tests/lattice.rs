//! IMP-06: lattices. S08 Done-when: TPMS network volume fraction 0.5 at `c = 0`, sheet wall
//! thickness on the mesh (MESH-11), strut volume vs a Monte Carlo of the explicit capsules,
//! `from_periodic` beam counts and clipped ends, R2 pipeline (timed under
//! `AMG_STRICT_TIMING=1`), goldens for every cell type. Plus exactness, Lipschitz and interval
//! checks, `InBody` skin / open faces / solid regions, `AMGI` round trips and the GPU fallback.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Quat, Transform, Vec3};
use amg_implicit::lattice::round_cone_distance;
use amg_implicit::{
    Backend, Beam, BeamGraph, GpuEvaluator, GraphBuilder, ImplicitError, LatticeNode, MeshOpts,
    MeshReport, MeshSdf, Node, NodeId, Primitive, Ramp, RampCurve, SampleRequest, Scalar, SdfGraph,
    Similarity, Skin, SolidRegion, StrutCell, TpmsKind, TpmsMode, UnitCell, sample, to_mesh,
};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_mesh::{
    AnalyzeOpts, BoolOp, ComputeBackend, FaceGroupId, FaceGroupInfo, FaceGroups, FaceId,
    GroupOrigin, IndexedMesh, ThicknessOpts, analyze, wall_thickness,
};
use amg_testkit::TriSoup;
use common::Rng;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn raw_opts(h: f64) -> MeshOpts {
    MeshOpts {
        decimate_tolerance: None,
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

/// `lattice ∩ box(centre, half)`.
fn clipped(lattice: LatticeNode, centre: Vec3, half: Vec3) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let l = b.add(Node::Lattice(lattice)).expect("lattice");
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half,
            corner_r: 0.0,
        }))
        .expect("box");
    let bx = b
        .add(Node::Xform {
            child: bx,
            xf: Similarity::translation(centre),
        })
        .expect("xform");
    let r = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: l,
            b: bx,
            blend: 0.0,
        })
        .expect("bool");
    b.finish(r).expect("bounded")
}

/// The lattice alone, readable inside a 2 km box (`max(lattice, box) = lattice` there).
fn lattice_only(l: LatticeNode) -> SdfGraph {
    clipped(l, Vec3::ZERO, Vec3::splat(1000.0))
}

fn tpms(kind: TpmsKind, mode: TpmsMode, cell: f64, t: f64) -> LatticeNode {
    LatticeNode::tpms(kind, mode, cell, Scalar::Const(t))
}

fn strut(c: StrutCell, cell: f64, d: f64) -> LatticeNode {
    LatticeNode::strut(Arc::new(UnitCell::builtin(c)), cell, Scalar::Const(d))
}

fn rotated_frame() -> Transform {
    Transform::from_rotation_translation(
        Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.3, -0.2, 0.45),
        Vec3::new(0.7, -1.3, 0.4),
    )
}

fn percentile(v: &mut [f64], q: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

// ── unit cells ─────────────────────────────────────────────────────────────────────────

#[test]
fn builtin_cells_have_the_documented_beams() {
    let expect = [
        (StrutCell::Cubic, 8, 12, 1.0),
        (StrutCell::Bcc, 9, 8, 0.75f64.sqrt()),
        (StrutCell::Fcc, 14, 24, 0.5f64.sqrt()),
        (StrutCell::Octet, 14, 36, 0.5f64.sqrt()),
        (StrutCell::Kelvin, 24, 36, 0.125f64.sqrt()),
        (StrutCell::Diamond, 14, 16, 0.1875f64.sqrt()),
    ];
    for (c, nodes, beams, len) in expect {
        let u = UnitCell::builtin(c);
        assert_eq!(u.nodes.len(), nodes, "{c:?} nodes");
        assert_eq!(u.beams.len(), beams, "{c:?} beams");
        for n in &u.nodes {
            assert!(
                n.cmpge(Vec3::ZERO).all() && n.cmple(Vec3::ONE).all(),
                "{c:?} {n}"
            );
        }
        let mut seen = std::collections::HashSet::new();
        for [a, b] in &u.beams {
            assert!(seen.insert((a.min(b), a.max(b))), "{c:?}: duplicate beam");
            let l = u.nodes[*a as usize].distance(u.nodes[*b as usize]);
            assert!((l - len).abs() < 1e-12, "{c:?}: beam length {l} ≠ {len}");
        }
    }
}

// ── Done-when 1: network volume fraction ───────────────────────────────────────────────

/// Network mode at `c = 0` fills half of every cell for the gyroid, Schwarz P and diamond
/// (1e6 Monte Carlo samples over 3 × 3 × 3 cells, rotated frame): 0.5 ± 0.005.
#[test]
fn tpms_network_at_zero_offset_fills_half_the_volume() {
    let a = 7.0;
    let frame = rotated_frame();
    for kind in [TpmsKind::Gyroid, TpmsKind::SchwarzP, TpmsKind::Diamond] {
        let g = lattice_only(tpms(kind, TpmsMode::Network, a, 0.0).with_frame(frame));
        let mut rng = Rng(11 + kind as u64);
        let n = 1_000_000;
        let pts: Vec<Point3> = (0..n)
            .map(|_| {
                let l = Point3::new(rng.f(), rng.f(), rng.f()) * (3.0 * a) - Vec3::splat(1.3);
                frame.transform_point3(l)
            })
            .collect();
        let mut v = vec![0.0; n];
        g.eval_batch(&pts, &mut v);
        let frac = v.iter().filter(|d| **d <= 0.0).count() as f64 / n as f64;
        eprintln!("{kind:?} network c = 0: volume fraction {frac:.5}");
        assert!((frac - 0.5).abs() <= 0.005, "{kind:?}: {frac}");
        // NetworkInverse is the complement.
        let gi = lattice_only(tpms(kind, TpmsMode::NetworkInverse, a, 0.0).with_frame(frame));
        let mut vi = vec![0.0; n];
        gi.eval_batch(&pts, &mut vi);
        let both = v
            .iter()
            .zip(&vi)
            .filter(|(x, y)| **x < 0.0 && **y < 0.0)
            .count();
        assert_eq!(both, 0, "{kind:?}: network and inverse overlap");
    }
}

// ── TPMS numerics ──────────────────────────────────────────────────────────────────────

/// The reported Lipschitz bound holds for every kind and mode, cubic and anisotropic cells,
/// constant and field-driven thickness (random point pairs, steps 1e-4 to 2 mm).
#[test]
fn tpms_lipschitz_bounds_hold() {
    let mut worst = 0.0f64;
    for kind in TpmsKind::ALL {
        for mode in [TpmsMode::Sheet, TpmsMode::Network, TpmsMode::NetworkInverse] {
            for (ci, cell) in [Vec3::splat(6.0), Vec3::new(5.0, 8.0, 11.0)]
                .into_iter()
                .enumerate()
            {
                let t = if mode == TpmsMode::Sheet { 0.9 } else { 0.3 };
                let l = tpms(kind, mode, 1.0, t)
                    .with_cell(cell)
                    .with_frame(rotated_frame());
                let g = lattice_only(l);
                let lip = g.lipschitz();
                let mut rng = Rng(7 + ci as u64 * 13 + kind as u64 * 101 + mode as u64);
                let mut w = 0.0f64;
                for _ in 0..40_000 {
                    let p = Point3::new(
                        rng.range(-20.0, 20.0),
                        rng.range(-20.0, 20.0),
                        rng.range(-20.0, 20.0),
                    );
                    let dir = Vec3::new(
                        rng.range(-1.0, 1.0),
                        rng.range(-1.0, 1.0),
                        rng.range(-1.0, 1.0),
                    )
                    .normalize_or_zero();
                    let step = 10f64.powf(rng.range(-4.0, 0.3));
                    let q = p + dir * step;
                    let r = (g.eval(p) - g.eval(q)).abs() / (lip * (q - p).length());
                    w = w.max(r);
                }
                eprintln!(
                    "{kind:?} {mode:?} cell {cell}: L = {lip:.3}, worst |Δf|/(L|Δp|) = {w:.4}"
                );
                worst = worst.max(w);
            }
        }
    }
    assert!(worst <= 1.0, "Lipschitz bound exceeded: {worst}");
}

/// The value is close to the true distance near the surface: from a surface point (Newton
/// steps along the gradient) 0.4 mm out along the normal (0.25 rad at a 10 mm cell) it reads
/// 0.4 mm within 1 % for the gyroid, Schwarz P and diamond (Newton foot distance) and within
/// 50 % for Neovius and Lidinoid (first order).
#[test]
fn tpms_gradient_points_across_the_wall() {
    for kind in TpmsKind::ALL {
        let g = lattice_only(tpms(kind, TpmsMode::Network, 10.0, 0.0));
        let mut rng = Rng(5 + kind as u64);
        let mut checked = 0;
        let mut worst = 0.0f64;
        for _ in 0..2000 {
            let p = Point3::new(
                rng.range(0.0, 10.0),
                rng.range(0.0, 10.0),
                rng.range(0.0, 10.0),
            );
            let (d, grad) = g.eval_grad(p);
            if d.abs() > 0.2 || grad.length() < 0.5 {
                continue;
            }
            // Step to the surface along the gradient, then 0.4 mm out along the normal.
            let mut s = p - grad.normalize() * d;
            for _ in 0..4 {
                let (d, gr) = g.eval_grad(s);
                s -= gr.normalize_or_zero() * d;
            }
            let (d0, n) = g.eval_grad(s);
            let n = n.normalize_or_zero();
            let off = 0.4;
            let d1 = g.eval(s + n * off);
            worst = worst.max((d1 - off).abs() / off);
            assert!(d0.abs() < 1e-6, "{kind:?}: not on the surface: {d0}");
            checked += 1;
        }
        eprintln!("{kind:?}: {checked} points, worst relative error at 0.4 mm {worst:.4}");
        assert!(checked > 100);
        let limit = match kind {
            TpmsKind::Neovius | TpmsKind::Lidinoid => 0.5,
            _ => 0.01,
        };
        assert!(worst < limit, "{kind:?}: distance off by {worst}");
    }
}

// ── Done-when 2: sheet wall thickness on the mesh ──────────────────────────────────────

/// Sheet wall thickness measured on the mesh with MESH-11 (axial and cone rays), on the
/// vertices away from the cut faces: the median within ±5 % of the target or ±1 cell, and
/// at least 90 % of the vertices too. Gyroid, Schwarz P and diamond at 1.6 mm walls meshed at
/// 0.08 mm (5 % = 1 cell) in a 10 mm cell; Neovius and Lidinoid (first-order distance) at
/// 1.0 mm walls in a 20 mm cell meshed at 0.1 mm (1 cell = 10 %). In a 10 mm cell the
/// first-order Lidinoid walls read 8 % thin (median; 60 % of vertices within 1 cell).
#[test]
fn tpms_sheet_wall_thickness_on_the_mesh() {
    for kind in TpmsKind::ALL {
        let (a, t, h): (f64, f64, f64) = match kind {
            TpmsKind::Neovius | TpmsKind::Lidinoid => (20.0, 1.0, 0.1),
            _ => (10.0, 1.6, 0.08),
        };
        let tol = (0.05 * t).max(h);
        // Off the symmetry points, where the surfaces are.
        let centre = Vec3::splat(0.31 + 0.25 * (a - 10.0));
        let g = clipped(tpms(kind, TpmsMode::Sheet, a, t), centre, Vec3::splat(6.0));
        let (m, rep) = mesh(&g, &raw_opts(h));
        assert!(rep.fallback.is_none());
        assert_watertight(&m, &format!("{kind:?} sheet"));
        let sp = common::spatial(m.clone());
        let opts = ThicknessOpts {
            max_distance: 3.0 * t,
            backend: ComputeBackend::Cpu,
            ..ThicknessOpts::default()
        };
        let th = wall_thickness(&sp, &opts, None, &ctx()).expect("thickness");
        // Vertices at least a wall and 2 cells from the cut faces.
        let keep = 6.0 - t - 2.0 * h;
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
            "{kind:?}: {} tris, {n} vertices, thickness median {med:.4} (target {t}, tol {tol}), p5 {p05:.4}, p95 {p95:.4}, within {:.1} %",
            m.tris.len(),
            within * 100.0
        );
        assert!((med - t).abs() <= tol, "{kind:?}: median {med}");
        assert!(within >= 0.9, "{kind:?}: only {within} within tolerance");
    }
}

// ── Done-when 3: struts vs explicit capsules ───────────────────────────────────────────

/// Explicit capsules of `cell` placed over every cell overlapping `b` (grown by a cell).
fn explicit_capsules(u: &UnitCell, a: f64, frame: &Transform, b: &Aabb3) -> Vec<(Point3, Point3)> {
    let inv = frame.inverse();
    let lb = Aabb3::from_points((0..8).map(|i| {
        inv.transform_point3(Point3::new(
            if i & 1 == 0 { b.min.x } else { b.max.x },
            if i & 2 == 0 { b.min.y } else { b.max.y },
            if i & 4 == 0 { b.min.z } else { b.max.z },
        ))
    }));
    let lo = (lb.min / a).floor() - Vec3::ONE;
    let hi = (lb.max / a).floor() + Vec3::ONE;
    let mut out = Vec::new();
    for z in lo.z as i64..=hi.z as i64 {
        for y in lo.y as i64..=hi.y as i64 {
            for x in lo.x as i64..=hi.x as i64 {
                let o = Vec3::new(x as f64, y as f64, z as f64);
                for [i, j] in &u.beams {
                    let p = frame.transform_point3((o + u.nodes[*i as usize]) * a);
                    let q = frame.transform_point3((o + u.nodes[*j as usize]) * a);
                    out.push((p, q));
                }
            }
        }
    }
    out
}

fn seg_dist(p: Point3, a: Point3, b: Point3) -> f64 {
    let ba = b - a;
    let t = ((p - a).dot(ba) / ba.length_squared()).clamp(0.0, 1.0);
    (p - (a + ba * t)).length()
}

/// A plain bucket grid over capsule boxes (test-only acceleration, independent of the crate).
struct Buckets {
    caps: Vec<(Point3, Point3)>,
    r: f64,
    origin: Point3,
    h: f64,
    n: [usize; 3],
    cells: Vec<Vec<u32>>,
}

impl Buckets {
    fn new(caps: Vec<(Point3, Point3)>, r: f64, b: &Aabb3, h: f64) -> Buckets {
        let n = [0, 1, 2].map(|i| ((b.max[i] - b.min[i]) / h).ceil().max(1.0) as usize);
        let mut cells = vec![Vec::new(); n[0] * n[1] * n[2]];
        for (k, (p, q)) in caps.iter().enumerate() {
            let bb = Aabb3::new(p.min(*q), p.max(*q)).expanded(r);
            let lo = [0, 1, 2]
                .map(|i| (((bb.min[i] - b.min[i]) / h).floor().max(0.0) as usize).min(n[i] - 1));
            let hi = [0, 1, 2]
                .map(|i| (((bb.max[i] - b.min[i]) / h).floor().max(0.0) as usize).min(n[i] - 1));
            if (0..3).any(|i| bb.max[i] < b.min[i] || bb.min[i] > b.max[i]) {
                continue;
            }
            for z in lo[2]..=hi[2] {
                for y in lo[1]..=hi[1] {
                    for x in lo[0]..=hi[0] {
                        cells[(z * n[1] + y) * n[0] + x].push(k as u32);
                    }
                }
            }
        }
        Buckets {
            caps,
            r,
            origin: b.min,
            h,
            n,
            cells,
        }
    }

    fn inside(&self, p: Point3) -> bool {
        let c = [0, 1, 2].map(|i| {
            (((p[i] - self.origin[i]) / self.h).floor().max(0.0) as usize).min(self.n[i] - 1)
        });
        self.cells[(c[2] * self.n[1] + c[1]) * self.n[0] + c[0]]
            .iter()
            .any(|&k| {
                let (a, b) = self.caps[k as usize];
                seg_dist(p, a, b) <= self.r
            })
    }
}

/// For every built-in cell (two rotated): the lattice value equals the brute-force minimum
/// over explicit capsules (1e-12 mm), and the meshed volume of `lattice ∩ box` matches a
/// Monte Carlo of the explicit capsule union ∩ box (1e6 samples) within 1 %.
#[test]
fn strut_lattice_matches_explicit_capsules() {
    let (a, d, h) = (5.0, 1.0, 0.1);
    let centre = Vec3::new(0.37, -0.21, 0.13);
    let half = Vec3::splat(5.0);
    let bx = Aabb3::new(centre - half, centre + half);
    for (i, c) in StrutCell::ALL.into_iter().enumerate() {
        let frame = if i % 2 == 1 {
            rotated_frame()
        } else {
            Transform::IDENTITY
        };
        let u = UnitCell::builtin(c);
        let caps = explicit_capsules(&u, a, &frame, &bx);
        // Pointwise exactness (lattice alone).
        let lone = lattice_only(strut(c, a, d).with_frame(frame));
        let mut rng = Rng(3 + i as u64);
        let mut worst = 0.0f64;
        for _ in 0..3000 {
            let p = rng.in_box(&bx);
            let brute = caps
                .iter()
                .map(|(x, y)| seg_dist(p, *x, *y))
                .fold(f64::INFINITY, f64::min)
                - 0.5 * d;
            worst = worst.max((lone.eval(p) - brute).abs());
        }
        assert!(
            worst < 1e-12,
            "{c:?}: value differs from the capsules by {worst}"
        );

        // Volumes.
        let g = clipped(strut(c, a, d).with_frame(frame), centre, half);
        let (m, rep) = mesh(&g, &raw_opts(h));
        assert!(rep.fallback.is_none(), "{c:?}: fallback {:?}", rep.fallback);
        assert_watertight(&m, &format!("{c:?}"));
        let vol = amg_testkit::signed_volume(soup(&m));
        let buckets = Buckets::new(caps, 0.5 * d, &bx, 0.5);
        let n = 1_000_000;
        let mut rng = Rng(100 + i as u64);
        let hits = (0..n).filter(|_| buckets.inside(rng.in_box(&bx))).count();
        let mc = hits as f64 / n as f64 * 1000.0;
        let rel = (vol - mc).abs() / mc;
        eprintln!(
            "{c:?}: mesh volume {vol:.3} mm³, Monte Carlo {mc:.3} mm³ ({hits} hits), rel {rel:.4}, {} tris",
            m.tris.len()
        );
        assert!(rel <= 0.01, "{c:?}: volume off by {rel}");
    }
}

// ── beam graphs ────────────────────────────────────────────────────────────────────────

/// Distance to the convex hull of two balls by ternary search over the ball family
/// (`|p − c(s)| − r(s)` is convex in `s`); exact for points outside the hull.
fn hull_dist_outside(p: Point3, a: Point3, b: Point3, ra: f64, rb: f64) -> f64 {
    let f = |s: f64| (p - (a + (b - a) * s)).length() - (ra + (rb - ra) * s);
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for _ in 0..200 {
        let m1 = lo + (hi - lo) / 3.0;
        let m2 = hi - (hi - lo) / 3.0;
        if f(m1) <= f(m2) {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    f(0.5 * (lo + hi)).min(f(0.0)).min(f(1.0))
}

#[test]
fn round_cone_is_exact() {
    let mut rng = Rng(42);
    let mut worst = 0.0f64;
    let mut inside = 0;
    for _ in 0..20_000 {
        let a = Point3::new(
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
        );
        let b = Point3::new(
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
        );
        let (ra, rb) = (rng.range(0.1, 2.0), rng.range(0.1, 2.0));
        let p = Point3::new(
            rng.range(-8.0, 8.0),
            rng.range(-8.0, 8.0),
            rng.range(-8.0, 8.0),
        );
        let d = round_cone_distance(p, a, b, ra, rb);
        let o = hull_dist_outside(p, a, b, ra, rb);
        if o > 0.0 {
            worst = worst.max((d - o).abs());
        } else {
            inside += 1;
            assert!(d <= 1e-12, "inside point reads {d}");
        }
    }
    eprintln!("round cone: worst outside error {worst:.2e} mm, {inside} inside points");
    assert!(worst < 1e-9);
    // Equal radii: the capsule.
    let (a, b) = (Point3::new(1.0, 2.0, 3.0), Point3::new(-2.0, 0.5, 4.0));
    for _ in 0..1000 {
        let p = Point3::new(
            rng.range(-6.0, 6.0),
            rng.range(-6.0, 6.0),
            rng.range(-6.0, 6.0),
        );
        let d = round_cone_distance(p, a, b, 0.7, 0.7);
        assert!((d - (seg_dist(p, a, b) - 0.7)).abs() < 1e-12);
    }
}

fn random_beam_graph(seed: u64, n_nodes: usize, n_beams: usize, ball: Option<f64>) -> BeamGraph {
    let mut rng = Rng(seed);
    let nodes: Vec<Point3> = (0..n_nodes)
        .map(|_| {
            Point3::new(
                rng.range(0.0, 20.0),
                rng.range(0.0, 15.0),
                rng.range(0.0, 10.0),
            )
        })
        .collect();
    let beams = (0..n_beams)
        .map(|_| {
            let a = rng.below(n_nodes) as u32;
            let mut b = rng.below(n_nodes) as u32;
            if b == a {
                b = (a + 1) % n_nodes as u32;
            }
            Beam {
                a,
                b,
                r_a: rng.range(0.2, 1.0),
                r_b: rng.range(0.2, 1.0),
            }
        })
        .collect();
    BeamGraph {
        nodes,
        beams,
        ball_radius: ball,
    }
}

/// A beam-graph lattice equals the brute-force minimum over its round cones and balls
/// (inside and far outside the graph), in a rotated frame.
#[test]
fn beam_graph_matches_brute_force() {
    for (seed, ball) in [(1u64, None), (2, Some(1.1))] {
        let bg = random_beam_graph(seed, 60, 150, ball);
        let frame = rotated_frame();
        let g = lattice_only(LatticeNode::beams(Arc::new(bg.clone())).with_frame(frame));
        assert_eq!(g.lipschitz(), 1.0);
        let inv = frame.inverse();
        let mut rng = Rng(seed + 9);
        let mut worst = 0.0f64;
        for k in 0..20_000 {
            let span = if k % 4 == 0 { 80.0 } else { 25.0 };
            let p = Point3::new(
                rng.range(-span, span),
                rng.range(-span, span),
                rng.range(-span, span),
            );
            let q = inv.transform_point3(p);
            let mut brute = bg
                .beams
                .iter()
                .map(|b| {
                    round_cone_distance(
                        q,
                        bg.nodes[b.a as usize],
                        bg.nodes[b.b as usize],
                        b.r_a,
                        b.r_b,
                    )
                })
                .fold(f64::INFINITY, f64::min);
            if let Some(r) = ball {
                for n in &bg.nodes {
                    brute = brute.min((q - *n).length() - r);
                }
            }
            worst = worst.max((g.eval(p) - brute).abs());
        }
        eprintln!("beam graph seed {seed}: worst |Δ| {worst:.2e} mm");
        assert!(worst < 1e-9, "beam graph differs by {worst}");
    }
}

// ── Done-when 4: from_periodic ─────────────────────────────────────────────────────────

/// A box region of `n` cells of size `a` starting at the origin.
fn cell_box(a: f64, n: [u32; 3]) -> SdfGraph {
    let size = Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])) * a;
    let mut b = GraphBuilder::new();
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half: size * 0.5,
            corner_r: 0.0,
        }))
        .expect("box");
    let bx = b
        .add(Node::Xform {
            child: bx,
            xf: Similarity::translation(size * 0.5),
        })
        .expect("xform");
    b.finish(bx).expect("box")
}

/// Analytic beam count of a cell-aligned box of `n` cells (beams on shared faces once).
fn analytic_beams(c: StrutCell, n: [u32; 3]) -> usize {
    let [x, y, z] = n.map(|v| v as usize);
    let cells = x * y * z;
    let faces = (x + 1) * y * z + x * (y + 1) * z + x * y * (z + 1);
    let inner_faces = (x - 1) * y * z + x * (y - 1) * z + x * y * (z - 1);
    match c {
        StrutCell::Cubic => x * (y + 1) * (z + 1) + (x + 1) * y * (z + 1) + (x + 1) * (y + 1) * z,
        StrutCell::Bcc => 8 * cells,
        StrutCell::Fcc => 4 * faces,
        StrutCell::Octet => 4 * faces + 12 * cells,
        StrutCell::Kelvin => 36 * cells - 4 * inner_faces,
        StrutCell::Diamond => 16 * cells,
    }
}

#[test]
fn from_periodic_gives_the_analytic_beam_count_on_a_cell_aligned_box() {
    let a = 4.0;
    for n in [[3u32, 2, 2], [1, 1, 1], [2, 3, 1]] {
        let region = cell_box(a, n);
        for c in StrutCell::ALL {
            let l = strut(c, a, 0.6);
            let bg = BeamGraph::from_periodic(&l, &region, region.bounds(), &ctx()).expect("beams");
            let want = analytic_beams(c, n);
            eprintln!(
                "{c:?} {n:?}: {} beams (analytic {want}), {} nodes",
                bg.beams.len(),
                bg.nodes.len()
            );
            assert_eq!(bg.beams.len(), want, "{c:?} {n:?}");
            for b in &bg.beams {
                assert_eq!((b.r_a, b.r_b), (0.3, 0.3));
                for e in [b.a, b.b] {
                    let d = region.eval(bg.nodes[e as usize]);
                    assert!(d <= 1e-4, "{c:?}: end outside by {d}");
                }
            }
            // Every node is used, no beam repeats.
            let mut used = vec![false; bg.nodes.len()];
            let mut seen = std::collections::HashSet::new();
            for b in &bg.beams {
                used[b.a as usize] = true;
                used[b.b as usize] = true;
                assert!(seen.insert((b.a.min(b.b), b.a.max(b.b))));
            }
            assert!(used.iter().all(|u| *u));
        }
    }
}

/// Clipping by a sphere in a rotated lattice: every kept end lies in the region (d ≤ 0), cut
/// ends lie within 1e-4 mm of the surface, beams are at least 1e-3 mm long, and the result is
/// deterministic.
#[test]
fn from_periodic_clips_at_the_region_boundary() {
    let mut b = GraphBuilder::new();
    let s = b
        .add(Node::Prim(Primitive::Sphere { r: 11.3 }))
        .expect("sphere");
    let region = b.finish(s).expect("sphere");
    for c in StrutCell::ALL {
        let l = strut(c, 3.7, 0.5).with_frame(rotated_frame());
        let bg = BeamGraph::from_periodic(&l, &region, region.bounds(), &ctx()).expect("beams");
        let again = BeamGraph::from_periodic(&l, &region, region.bounds(), &ctx()).expect("beams");
        assert_eq!(bg.content_hash(), again.content_hash());
        let mut cut = 0;
        let mut worst_cut = 0.0f64;
        for beam in &bg.beams {
            let (p, q) = (bg.nodes[beam.a as usize], bg.nodes[beam.b as usize]);
            assert!((p - q).length() >= 1e-3);
            for e in [p, q] {
                let d = region.eval(e);
                assert!(d <= 0.0, "{c:?}: end outside: {d}");
                if d > -1e-3 {
                    // A cut end: within the clip tolerance of the surface.
                    cut += 1;
                    worst_cut = worst_cut.max(-d);
                }
            }
        }
        eprintln!(
            "{c:?}: {} beams, {} nodes, {cut} ends on the surface (worst depth {worst_cut:.2e} mm)",
            bg.beams.len(),
            bg.nodes.len()
        );
        assert!(cut > 10);
        assert!(worst_cut <= 1e-4);
        // The clipped beam graph is a valid lattice and meshes watertight.
        if c == StrutCell::Octet {
            let g = lattice_only(LatticeNode::beams(Arc::new(bg)));
            let mut b = GraphBuilder::new();
            let root = b.import(&g);
            let g = b.finish(root).expect("bounded");
            let (m, _) = mesh(&clipped_by_sphere(&g, 12.5), &raw_opts(0.2));
            assert_watertight(&m, "clipped octet beams");
        }
    }
}

fn clipped_by_sphere(g: &SdfGraph, r: f64) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let a = b.import(g);
    let s = b.add(Node::Prim(Primitive::Sphere { r })).expect("sphere");
    let i = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a,
            b: s,
            blend: 0.0,
        })
        .expect("bool");
    b.finish(i).expect("bounded")
}

#[test]
fn from_periodic_rejects_bad_input() {
    let region = cell_box(4.0, [1, 1, 1]);
    let gy = tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 4.0, 0.5);
    assert!(matches!(
        BeamGraph::from_periodic(&gy, &region, region.bounds(), &ctx()),
        Err(ImplicitError::InvalidValue { field: "kind", .. })
    ));
    let mut b = GraphBuilder::new();
    let f = b.add(Node::Prim(Primitive::Sphere { r: 1.0 })).expect("s");
    let _ = f;
    let field = LatticeNode::strut(
        Arc::new(UnitCell::builtin(StrutCell::Bcc)),
        4.0,
        Scalar::Field {
            field: NodeId(0),
            ramp: Ramp {
                input: [0.0, 1.0],
                output: [0.5, 1.0],
                curve: RampCurve::Linear,
            },
        },
    );
    assert!(BeamGraph::from_periodic(&field, &region, region.bounds(), &ctx()).is_err());
    let l = strut(StrutCell::Bcc, 4.0, 0.5);
    assert!(BeamGraph::from_periodic(&l, &region, Aabb3::EMPTY, &ctx()).is_err());
    let cancel = amg_jobs::CancelToken::new();
    cancel.cancel();
    let cctx = JobCtx::with_token(cancel);
    assert!(matches!(
        BeamGraph::from_periodic(&l, &region, region.bounds(), &cctx),
        Err(ImplicitError::Cancelled(_))
    ));
}

// ── InBody: skin, open faces, solid regions ────────────────────────────────────────────

/// A 20 mm cube mesh centred at the origin with one face group per side:
/// returns the mesh SDF and the groups `[−x, +x, −y, +y, −z, +z]`.
fn grouped_cube() -> (Arc<MeshSdf>, [FaceGroupId; 6]) {
    let h = 10.0;
    let pos: Vec<Point3> = (0..8)
        .map(|i| {
            Point3::new(
                if i & 1 == 0 { -h } else { h },
                if i & 2 == 0 { -h } else { h },
                if i & 4 == 0 { -h } else { h },
            )
        })
        .collect();
    // Two triangles per side, outward (counter-clockwise seen from outside).
    let quads: [[u32; 4]; 6] = [
        [0, 4, 6, 2], // −x
        [1, 3, 7, 5], // +x
        [0, 1, 5, 4], // −y
        [2, 6, 7, 3], // +y
        [0, 2, 3, 1], // −z
        [4, 5, 7, 6], // +z
    ];
    let mut tris = Vec::new();
    for q in &quads {
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }
    let mut m = IndexedMesh::new(pos, tris).expect("cube");
    let mut groups = FaceGroups::new(12);
    let ids: [FaceGroupId; 6] =
        std::array::from_fn(|_| groups.alloc(FaceGroupInfo::new(GroupOrigin::User)));
    for (side, id) in ids.iter().enumerate() {
        groups.set(FaceId(2 * side as u32), *id);
        groups.set(FaceId(2 * side as u32 + 1), *id);
    }
    m.groups = groups;
    assert!(m.signed_volume() > 0.0);
    (Arc::new(MeshSdf::new(common::spatial(m), 6.0)), ids)
}

/// A cube with a 1.5 mm skin, the top (+z) open, a 3 mm solid region along −x and an
/// infill lattice that misses the cube (so skin and regions are visible alone).
fn skin_graph() -> SdfGraph {
    let (cube, g) = grouped_cube();
    let mut b = GraphBuilder::new();
    let body = b.add(Node::MeshSdf(cube)).expect("mesh");
    let far = strut(StrutCell::Cubic, 50.0, 1.0)
        .with_frame(Transform::from_translation(Vec3::splat(25.0)));
    let lat = b.add(Node::Lattice(far)).expect("lattice");
    let root = b
        .add(Node::InBody {
            lattice: lat,
            body,
            skin: Some(Skin {
                thickness: Scalar::Const(1.5),
                open_groups: vec![g[5]],
            }),
            solid_regions: vec![SolidRegion {
                groups: vec![g[0]],
                distance: 3.0,
            }],
        })
        .expect("in body");
    b.finish(root).expect("bounded")
}

#[test]
fn in_body_skin_open_faces_and_solid_regions() {
    let g = skin_graph();
    let solid = |x: f64, y: f64, z: f64| g.eval(Point3::new(x, y, z)) < 0.0;
    assert!(solid(0.0, 0.0, -9.5), "bottom skin");
    assert!(solid(0.0, 9.5, 0.0), "side skin");
    assert!(!solid(0.0, 0.0, 9.5), "open top has no skin");
    assert!(
        !solid(0.0, 0.0, 0.0),
        "the middle is empty (lattice misses the cube)"
    );
    assert!(!solid(0.0, 0.0, 10.5), "outside");
    assert!(solid(-8.0, 0.0, 0.0), "solid region (2 mm from −x)");
    assert!(
        !solid(-6.5, 3.0, 0.0),
        "beyond the solid region (3.5 mm from −x)"
    );
    // Near the top edge of the +y side: the skin belongs to the closer face.
    assert!(solid(0.0, 9.5, 9.0), "side skin below the bisector");
    assert!(
        !solid(0.0, 9.0, 9.5),
        "no skin where the open face is closer"
    );
    // Lipschitz (2: the open-face cut) and watertight meshing.
    assert_eq!(g.lipschitz(), 2.0);
    let mut rng = Rng(77);
    let mut worst = 0.0f64;
    for _ in 0..20_000 {
        let p = Point3::new(
            rng.range(-12.0, 12.0),
            rng.range(-12.0, 12.0),
            rng.range(-12.0, 12.0),
        );
        let q = p + Vec3::new(
            rng.range(-0.5, 0.5),
            rng.range(-0.5, 0.5),
            rng.range(-0.5, 0.5),
        );
        worst = worst.max((g.eval(p) - g.eval(q)).abs() / (2.0 * (p - q).length()));
    }
    assert!(worst <= 1.0 + 1e-9, "Lipschitz {worst}");
    let (m, rep) = mesh(&g, &raw_opts(0.25));
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "skin");
    let vol = amg_testkit::signed_volume(soup(&m));
    // Skin: bottom + 4 sides (open top); region 3 × 20 × 20 along −x (overlapping the skin).
    eprintln!("skin graph: {} tris, volume {vol:.1} mm³", m.tris.len());
    assert!(vol > 2600.0 && vol < 3500.0, "volume {vol}");
}

#[test]
fn in_body_rejects_bad_groups() {
    let (cube, g) = grouped_cube();
    let mut b = GraphBuilder::new();
    let body = b.add(Node::Prim(Primitive::Sphere { r: 5.0 })).expect("s");
    let lat = b
        .add(Node::Lattice(tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            4.0,
            0.5,
        )))
        .expect("l");
    // Groups on a body that is not a mesh SDF.
    let r = b.add(Node::InBody {
        lattice: lat,
        body,
        skin: Some(Skin {
            thickness: Scalar::Const(1.0),
            open_groups: vec![g[0]],
        }),
        solid_regions: Vec::new(),
    });
    assert!(matches!(
        r,
        Err(ImplicitError::InvalidValue {
            field: "open_groups",
            ..
        })
    ));
    // A group without faces.
    let mb = b.add(Node::MeshSdf(cube)).expect("mesh");
    let r = b.add(Node::InBody {
        lattice: lat,
        body: mb,
        skin: None,
        solid_regions: vec![SolidRegion {
            groups: vec![FaceGroupId(999)],
            distance: 1.0,
        }],
    });
    assert!(matches!(
        r,
        Err(ImplicitError::InvalidValue {
            field: "solid_regions",
            ..
        })
    ));
    // Zero skin, negative distance.
    for (skin, dist) in [(0.0, 1.0), (1.0, -1.0)] {
        let r = b.add(Node::InBody {
            lattice: lat,
            body: mb,
            skin: Some(Skin {
                thickness: Scalar::Const(skin),
                open_groups: Vec::new(),
            }),
            solid_regions: vec![SolidRegion {
                groups: vec![g[1]],
                distance: dist,
            }],
        });
        assert!(r.is_err());
    }
    // A lattice alone is unbounded.
    let mut b = GraphBuilder::new();
    let lat = b
        .add(Node::Lattice(tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            4.0,
            0.5,
        )))
        .expect("l");
    assert!(matches!(b.finish(lat), Err(ImplicitError::Unbounded)));
    // Bad lattice values.
    let mut b = GraphBuilder::new();
    for l in [
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 4.0, 0.0),
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, -4.0, 0.5),
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 1.0, 0.5).with_cell(Vec3::new(1.0, 1.0, 20.0)),
        strut(StrutCell::Bcc, 4.0, 0.5).with_frame(Transform::from_scale(Vec3::splat(2.0))),
        LatticeNode::strut(
            Arc::new(UnitCell {
                nodes: vec![Point3::ZERO, Point3::splat(1.5)],
                beams: vec![[0, 1]],
            }),
            4.0,
            Scalar::Const(0.5),
        ),
        LatticeNode::beams(Arc::new(BeamGraph {
            nodes: vec![Point3::ZERO, Point3::ONE],
            beams: vec![Beam {
                a: 0,
                b: 1,
                r_a: 0.0,
                r_b: 1.0,
            }],
            ball_radius: None,
        })),
    ] {
        assert!(b.add(Node::Lattice(l)).is_err());
    }
    // Network offsets may be negative.
    assert!(
        b.add(Node::Lattice(tpms(
            TpmsKind::Gyroid,
            TpmsMode::Network,
            4.0,
            -0.5
        )))
        .is_ok()
    );
}

// ── evaluation properties ──────────────────────────────────────────────────────────────

/// A set of lattice graphs covering every node and op added by IMP-06.
fn lattice_graphs() -> Vec<(&'static str, SdfGraph)> {
    let mut out = vec![("skin", skin_graph())];
    for kind in TpmsKind::ALL {
        out.push((
            "tpms",
            clipped(
                tpms(kind, TpmsMode::Sheet, 6.0, 0.8).with_frame(rotated_frame()),
                Vec3::ZERO,
                Vec3::splat(9.0),
            ),
        ));
    }
    for c in StrutCell::ALL {
        out.push((
            "strut",
            clipped(
                strut(c, 5.0, 0.9).with_frame(rotated_frame()),
                Vec3::new(1.0, 0.0, -1.0),
                Vec3::splat(8.0),
            ),
        ));
    }
    out.push((
        "beams",
        clipped(
            LatticeNode::beams(Arc::new(random_beam_graph(5, 40, 80, Some(0.9)))),
            Vec3::new(10.0, 7.0, 5.0),
            Vec3::splat(8.0),
        ),
    ));
    // Field-driven sheet thickness and strut diameter (a ramp of the distance to a sphere).
    for strut_kind in [false, true] {
        let mut b = GraphBuilder::new();
        let f = b.add(Node::Prim(Primitive::Sphere { r: 2.0 })).expect("f");
        let ramp = Ramp {
            input: [0.0, 10.0],
            output: [0.5, 1.5],
            curve: RampCurve::Smoothstep,
        };
        let t = Scalar::Field { field: f, ramp };
        let l = if strut_kind {
            LatticeNode::strut(Arc::new(UnitCell::builtin(StrutCell::Octet)), 5.0, t)
        } else {
            LatticeNode::tpms(TpmsKind::Diamond, TpmsMode::Sheet, 6.0, t)
        };
        let l = b.add(Node::Lattice(l)).expect("l");
        let s = b.add(Node::Prim(Primitive::Sphere { r: 10.0 })).expect("s");
        let r = b
            .add(Node::InBody {
                lattice: l,
                body: s,
                skin: Some(Skin {
                    thickness: Scalar::Field { field: f, ramp },
                    open_groups: Vec::new(),
                }),
                solid_regions: Vec::new(),
            })
            .expect("in body");
        out.push(("field", b.finish(r).expect("bounded")));
    }
    out
}

/// Interval evaluation is conservative for every lattice graph (random boxes, 21 points
/// each), and the Lipschitz bound holds on random pairs.
#[test]
fn lattice_intervals_and_lipschitz_are_conservative() {
    for (gi, (name, g)) in lattice_graphs().iter().enumerate() {
        let b = g.bounds();
        let mut rng = Rng(1000 + gi as u64);
        let mut values = 0;
        for _ in 0..400 {
            let c = rng.in_box(&b);
            let e = Vec3::new(rng.f(), rng.f(), rng.f()) * 10f64.powf(rng.range(-3.0, 0.8));
            let bx = Aabb3::new(c - e, c + e);
            let iv = g.eval_interval(&bx);
            let mut pts: Vec<Point3> = (0..8)
                .map(|i| {
                    Point3::new(
                        if i & 1 == 0 { bx.min.x } else { bx.max.x },
                        if i & 2 == 0 { bx.min.y } else { bx.max.y },
                        if i & 4 == 0 { bx.min.z } else { bx.max.z },
                    )
                })
                .collect();
            pts.push(bx.center());
            pts.extend((0..12).map(|_| rng.in_box(&bx)));
            for p in pts {
                let v = g.eval(p);
                assert!(
                    iv.contains(v),
                    "{name} #{gi}: {v} not in [{}, {}]",
                    iv.lo,
                    iv.hi
                );
                values += 1;
            }
        }
        let lip = g.lipschitz();
        let mut worst = 0.0f64;
        for _ in 0..5000 {
            let p = rng.in_box(&b);
            let q = p + Vec3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ) * 10f64.powf(rng.range(-3.0, 0.0));
            worst = worst.max((g.eval(p) - g.eval(q)).abs() / (lip * (p - q).length()));
        }
        assert!(worst <= 1.0 + 1e-9, "{name} #{gi}: Lipschitz ratio {worst}");
        // Batch, single and gradient values agree bit for bit.
        let pts: Vec<Point3> = (0..300).map(|_| rng.in_box(&b)).collect();
        let mut out = vec![0.0; pts.len()];
        g.eval_batch(&pts, &mut out);
        for (p, v) in pts.iter().zip(&out) {
            assert_eq!(g.eval(*p).to_bits(), v.to_bits());
            assert_eq!(g.eval_grad(*p).0.to_bits(), v.to_bits());
        }
        eprintln!(
            "{name} #{gi}: {values} interval values inside, Lipschitz ratio {worst:.3} (L = {lip})"
        );
    }
}

/// Lattice graphs survive the `AMGI` round trip: same bytes, hash, bounds and values; the
/// hash follows every lattice parameter.
#[test]
fn lattice_graphs_round_trip_through_amgi() {
    let mut hashes = std::collections::HashSet::new();
    for (name, g) in lattice_graphs() {
        let mut bytes = Vec::new();
        g.write_binary(&mut bytes).expect("write");
        let back = SdfGraph::read_binary(&bytes).expect("read");
        let mut again = Vec::new();
        back.write_binary(&mut again).expect("write");
        assert_eq!(bytes, again, "{name}: re-encoding differs");
        assert_eq!(g.hash(), back.hash(), "{name}");
        assert_eq!(g.bounds(), back.bounds());
        assert_eq!(g.lipschitz(), back.lipschitz());
        let mut rng = Rng(9);
        for _ in 0..500 {
            let p = rng.in_box(&g.bounds());
            assert_eq!(g.eval(p).to_bits(), back.eval(p).to_bits(), "{name}");
        }
        assert!(
            hashes.insert(g.hash()),
            "{name}: hash collides with another graph"
        );
        // Truncation is an encoding error, not a panic.
        let cut = &bytes[..bytes.len() / 2];
        assert!(SdfGraph::read_binary(cut).is_err());
    }
    // Each parameter changes the hash.
    let base = tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 6.0, 0.8);
    let variants = [
        base.clone(),
        tpms(TpmsKind::SchwarzP, TpmsMode::Sheet, 6.0, 0.8),
        tpms(TpmsKind::Gyroid, TpmsMode::Network, 6.0, 0.8),
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 6.5, 0.8),
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 6.0, 0.9),
        base.clone()
            .with_frame(Transform::from_translation(Vec3::X)),
        base.with_cell(Vec3::new(6.0, 6.0, 7.0)),
    ];
    let hs: std::collections::HashSet<_> = variants
        .into_iter()
        .map(|l| clipped(l, Vec3::ZERO, Vec3::splat(5.0)).hash())
        .collect();
    assert_eq!(hs.len(), 7);
}

// ── backends ───────────────────────────────────────────────────────────────────────────

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    Some(Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens"))
}

/// Lattice graphs run on the CPU: `Auto` falls back, `Gpu` reports it.
#[test]
fn gpu_backend_falls_back_to_the_cpu_for_lattices() {
    let Some(gpu) = gpu() else {
        eprintln!("no GPU adapter: skipped");
        return;
    };
    let ev = GpuEvaluator::new(&gpu).expect("evaluator");
    let g = clipped(
        tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 6.0, 0.8),
        Vec3::ZERO,
        Vec3::splat(6.0),
    );
    assert!(!ev.supports(&g));
    let req = SampleRequest {
        bounds: Aabb3::new(Point3::splat(-7.0), Point3::splat(7.0)),
        cell_size: 0.5,
        band: 0.5,
    };
    let s = sample(&g, &req, Backend::Auto, Some(&ev), &ctx()).expect("auto");
    assert_eq!(s.backend(), Backend::Cpu);
    assert!(matches!(
        sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()),
        Err(ImplicitError::Gpu(_))
    ));
}

/// Meshing a lattice gives the same mesh for 1 and 4 rayon threads.
#[test]
fn lattice_mesh_is_identical_across_thread_counts() {
    let g = clipped(
        strut(StrutCell::Kelvin, 4.0, 0.8).with_frame(rotated_frame()),
        Vec3::ZERO,
        Vec3::splat(5.0),
    );
    let run = |n: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(n)
            .build()
            .expect("pool")
            .install(|| mesh(&g, &raw_opts(0.2)).0)
    };
    let (a, b) = (run(1), run(4));
    assert_eq!(a.tris, b.tris);
    assert_eq!(
        a.positions
            .iter()
            .map(|p| p.to_array().map(f64::to_bits))
            .collect::<Vec<_>>(),
        b.positions
            .iter()
            .map(|p| p.to_array().map(f64::to_bits))
            .collect::<Vec<_>>()
    );
}

// ── Done-when 5: R2 pipeline ───────────────────────────────────────────────────────────

/// R2 at a quarter scale (25 × 15 × 10 mm, same cell, wall and skin) through the default
/// pipeline: watertight and manifold, no fallback.
#[test]
fn r2_small_lattice_bracket_is_watertight() {
    let g = common::r2_lattice_bracket(0.25);
    let o = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(0.2)
    };
    let t0 = Instant::now();
    let (m, rep) = mesh(&g, &o);
    eprintln!(
        "R2/4: {} bricks, {} tris ({} before decimation, accepted at {:?}), SI {}, {:.2} s",
        rep.bricks,
        m.tris.len(),
        rep.faces_before_decimation,
        rep.decimated_to,
        rep.self_intersections,
        t0.elapsed().as_secs_f64()
    );
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "R2/4");
}

/// R2 "lattice-bracket" full pipeline (sample + mesh at 0.2 mm, CPU, no decimation) under
/// 30 s, watertight and manifold. Runs only with `AMG_STRICT_TIMING=1` (release build): the
/// raw mesh has about 10 M triangles.
#[test]
fn budget_r2_lattice_bracket_pipeline() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the R2 budget");
        return;
    }
    let g = common::r2_lattice_bracket(1.0);
    let t0 = Instant::now();
    let (m, rep) = mesh(&g, &raw_opts(0.2));
    let secs = t0.elapsed().as_secs_f64();
    eprintln!(
        "R2: {} bricks, {} tris, {} vertices, fallback {:?}, SI {} (raw {}), flipped {}, {secs:.2} s",
        rep.bricks,
        m.tris.len(),
        m.positions.len(),
        rep.fallback,
        rep.self_intersections,
        rep.self_intersections_raw,
        rep.flipped_faces,
    );
    assert!(rep.fallback.is_none());
    assert_watertight(&m, "R2");
    assert!(secs < 30.0, "R2 took {secs:.1} s (budget 30 s)");
}

// ── Done-when 6: goldens ───────────────────────────────────────────────────────────────

fn golden(name: &str, g: &SdfGraph, h: f64) {
    let (m, rep) = mesh(g, &raw_opts(h));
    assert!(rep.fallback.is_none(), "{name}");
    assert_watertight(&m, name);
    amg_testkit::assert_golden!("implicit", name, soup(&m));
}

/// One golden per cell type: 6 strut cells and 5 TPMS sheets in a 12 mm box (6 mm cells,
/// meshed raw at 0.25 mm), the gyroid network, a clipped beam graph and the skin graph.
#[test]
fn goldens() {
    let c = Vec3::new(0.11, -0.07, 0.05);
    let half = Vec3::splat(6.0);
    for cell in StrutCell::ALL {
        let name = format!("lattice_strut_{}", format!("{cell:?}").to_lowercase());
        golden(&name, &clipped(strut(cell, 6.0, 1.2), c, half), 0.25);
    }
    for kind in TpmsKind::ALL {
        let name = format!("lattice_tpms_{}_sheet", format!("{kind:?}").to_lowercase());
        golden(
            &name,
            &clipped(tpms(kind, TpmsMode::Sheet, 6.0, 1.0), c, half),
            0.25,
        );
    }
    golden(
        "lattice_tpms_gyroid_network",
        &clipped(tpms(TpmsKind::Gyroid, TpmsMode::Network, 6.0, 0.0), c, half),
        0.25,
    );
    let bg = random_beam_graph(5, 40, 80, Some(0.9));
    golden(
        "lattice_beams",
        &clipped(
            LatticeNode::beams(Arc::new(bg)),
            Vec3::new(10.0, 7.0, 5.0),
            Vec3::splat(6.0),
        ),
        0.25,
    );
    golden("lattice_in_body_skin", &skin_graph(), 0.4);
}

/// How the TPMS Lipschitz constants were measured (`lattice::tpms` docs): 3 M random pairs at
/// 1e-3 cell steps over 2.3 cells plus a local refinement. Run with `--run-ignored only`.
#[test]
#[ignore = "measurement, not a check"]
fn measure_tpms_lipschitz() {
    for kind in TpmsKind::ALL {
        for cell in [Vec3::splat(1.0), Vec3::new(1.0, 1.6, 2.2)] {
            let g = lattice_only(
                LatticeNode::tpms(kind, TpmsMode::Network, 1.0, Scalar::Const(0.0)).with_cell(cell),
            );
            let mut rng = Rng(kind as u64 * 7 + 1);
            let mut worst = 0.0f64;
            let mut wp = Point3::ZERO;
            for _ in 0..3_000_000 {
                let p = Point3::new(rng.f(), rng.f(), rng.f()) * 2.3;
                let d = Vec3::new(
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                ) * 1e-3;
                let r = (g.eval(p + d) - g.eval(p)).abs() / d.length();
                if r > worst {
                    worst = r;
                    wp = p;
                }
            }
            // Local refinement around the worst point.
            for _ in 0..200_000 {
                let p = wp
                    + Vec3::new(
                        rng.range(-1.0, 1.0),
                        rng.range(-1.0, 1.0),
                        rng.range(-1.0, 1.0),
                    ) * 0.01;
                let d = Vec3::new(
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                ) * 1e-4;
                let r = (g.eval(p + d) - g.eval(p)).abs() / d.length();
                if r > worst {
                    worst = r;
                }
            }
            let k = cell.max_element() / cell.min_element();
            eprintln!(
                "{kind:?} cell {cell}: measured L {worst:.4} (per aniso² {:.4})",
                worst / (k * k)
            );
        }
    }
}

/// R2 timing breakdown for the report (release, `--run-ignored only`): the sampling step
/// alone at full scale, and the default pipeline (with MESH-07 decimation) against raw at
/// half scale (50 × 30 × 20 mm).
#[test]
#[ignore = "measurement, not a check"]
fn measure_r2_breakdown() {
    let g = common::r2_lattice_bracket(1.0);
    let b = g.bounds();
    let req = SampleRequest {
        bounds: Aabb3::new(b.min - Vec3::splat(0.4), b.max + Vec3::splat(0.4)),
        cell_size: 0.2,
        band: 0.2,
    };
    let t0 = Instant::now();
    let s = sample(&g, &req, Backend::Cpu, None, &ctx()).expect("sample");
    eprintln!(
        "R2 sample (CPU, h 0.2): {} bricks, {:.2} s",
        s.brick_count(),
        t0.elapsed().as_secs_f64()
    );
    drop(s);
    let g = common::r2_lattice_bracket(0.5);
    for (name, o) in [
        ("raw", raw_opts(0.2)),
        (
            "default decimation",
            MeshOpts {
                backend: Backend::Cpu,
                ..MeshOpts::new(0.2)
            },
        ),
    ] {
        let t0 = Instant::now();
        let (m, rep) = mesh(&g, &o);
        eprintln!(
            "R2/2 {name}: {} tris ({} before decimation, accepted at {:?}), {:.2} s",
            m.tris.len(),
            rep.faces_before_decimation,
            rep.decimated_to,
            t0.elapsed().as_secs_f64()
        );
    }
}
