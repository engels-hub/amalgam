//! GEN-07: outcome → body (`amg_topopt::convert`, note §8).
//!
//! The fixture is a real outcome: a 48×16×16-voxel cantilever (h = 1 mm) voxelised from two
//! exact box preserves (a clamped wall pad and a loaded tip pad, both off the lattice) and a
//! cylindrical obstacle with a 1 mm offset (GEN-02 `build_grid`), optimised on the CPU
//! (GEN-04 `optimize`, 60 iterations, β 1 → 16), then converted with the default options.
//!
//! - Done-when 1: the mesh is closed, oriented, has no non-manifold edges or vertices and no
//!   self-intersections (MESH-02 `analyze`, MESH-19 `self_intersections`); its volume is
//!   within 3 % of the outcome's material (Σ x̄ V of the design cells plus the exact
//!   preserve volumes; the plain Σ x̄ V over all cells is printed too, see the test).
//! - Done-when 2: preserve-face samples with no design material within the junction radius
//!   (bridge + blend, plus one voxel for the voxel-level material measure) are on the mesh
//!   within 0.05 mm (one-sided Hausdorff).
//! - Done-when 3: no mesh vertex is inside an obstacle's offset by more than half a
//!   conversion cell.
//! - Done-when 6: golden mesh stats (`tests/golden/topopt/convert_truss.toml`) of a synthetic
//!   truss outcome (analytic densities, so the golden does not move with the optimiser).
//!
//! Done-when 4 is the bench `benches/convert.rs`; Done-when 5 is
//! `crates/amg-features/tests/sim_generative_body.rs`.
//! Also: redistancing accuracy, volume-preserving smoothing, anisotropic (additive) voxels,
//! determinism, cancel, no material, option validation.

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

use std::collections::BTreeSet;
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_core::{Point3, Vec3};
use amg_implicit::MeshReport;
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{AnalyzeOpts, BvhOpts, IndexedMesh, MeshSpatial, SelfIntersectOpts, analyze};
use amg_topopt::TopoptError;
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::convert::{BRIDGE_VOXELS, ConvertOpts, outcome_grid, outcome_mesh, outcome_sdf};
use amg_topopt::fe::{Backend, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignSpace, GridFrame, Resolution, SpaceBody, build_grid};
use amg_topopt::opt::{
    Limits, Manufacturing, MassTarget, Objective, OptSettings, Outcome, OutcomeMetrics,
    OutcomeStatus, Problem, optimize,
};

// ───────────────────────────── fixtures ─────────────────────────────

fn ctx() -> JobCtx {
    JobCtx::detached()
}

/// Closed, outward-oriented box mesh (12 triangles).
fn box_mesh(min: Point3, max: Point3) -> IndexedMesh {
    let p = |x: bool, y: bool, z: bool| {
        Point3::new(
            if x { max.x } else { min.x },
            if y { max.y } else { min.y },
            if z { max.z } else { min.z },
        )
    };
    let positions = vec![
        p(false, false, false),
        p(true, false, false),
        p(true, true, false),
        p(false, true, false),
        p(false, false, true),
        p(true, false, true),
        p(true, true, true),
        p(false, true, true),
    ];
    let tris = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [3, 7, 6],
        [3, 6, 2],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    IndexedMesh::new(positions, tris).expect("box mesh")
}

/// Closed prism along Y (an `n`-gon of circumradius `r` around `(cx, ·, cz)`), y0..y1.
fn prism_y(cx: f64, cz: f64, r: f64, y0: f64, y1: f64, n: u32) -> IndexedMesh {
    let mut positions = Vec::new();
    for y in [y0, y1] {
        for k in 0..n {
            let a = std::f64::consts::TAU * f64::from(k) / f64::from(n);
            positions.push(Point3::new(cx + r * a.cos(), y, cz + r * a.sin()));
        }
    }
    positions.push(Point3::new(cx, y0, cz));
    positions.push(Point3::new(cx, y1, cz));
    let (c0, c1) = (2 * n, 2 * n + 1);
    let mut tris = Vec::new();
    for k in 0..n {
        let k1 = (k + 1) % n;
        // Side quad (outward normal points away from the axis).
        tris.push([k, n + k1, k1]);
        tris.push([k, n + k, n + k1]);
        // Caps: y0 faces −Y, y1 faces +Y.
        tris.push([c0, k, k1]);
        tris.push([c1, n + k1, n + k]);
    }
    IndexedMesh::new(positions, tris).expect("prism mesh")
}

fn space_body(m: IndexedMesh, offset: f64, label: &str) -> SpaceBody {
    SpaceBody::from_mesh(Arc::new(m), offset, label, &ctx()).expect("space body")
}

struct Cantilever {
    outcome: Outcome,
    obstacles: Vec<SpaceBody>,
    /// Exact preserve boxes (min, max).
    boxes: Vec<(Point3, Point3)>,
    mesh: IndexedMesh,
    report: MeshReport,
    opts: ConvertOpts,
    seconds_opt: f64,
    seconds_convert: f64,
}

const OB_CENTER: (f64, f64) = (24.0, 8.0);
const OB_RADIUS: f64 = 3.0;
const OB_OFFSET: f64 = 1.0;

fn cantilever() -> &'static Cantilever {
    static C: OnceLock<Cantilever> = OnceLock::new();
    C.get_or_init(|| {
        let boxes = vec![
            // Wall pad, clamped.
            (Point3::new(0.2, 2.2, 2.4), Point3::new(3.3, 13.7, 13.6)),
            // Tip pad, loaded in −Z.
            (Point3::new(43.3, 5.6, 5.6), Point3::new(47.6, 10.4, 10.4)),
        ];
        let preserves: Vec<SpaceBody> = boxes
            .iter()
            .zip(["Wall pad", "Tip pad"])
            .map(|((a, b), l)| space_body(box_mesh(*a, *b), 0.0, l))
            .collect();
        let obstacles = vec![space_body(
            prism_y(OB_CENTER.0, OB_CENTER.1, OB_RADIUS, -1.0, 17.0, 64),
            OB_OFFSET,
            "Bolt clearance",
        )];
        let space = DesignSpace {
            preserves: preserves.clone(),
            obstacles: obstacles.clone(),
            bounds: Some(amg_core::Aabb3::new(
                Point3::ZERO,
                Point3::new(48.0, 16.0, 16.0),
            )),
            resolution: Resolution::Size(1.0),
            mg_levels: 3,
            ..DesignSpace::default()
        };
        let grid = build_grid(&space, 0.25, &ctx()).expect("grid");
        let f = grid.frame.clone();
        assert_eq!(f.dims, [48, 16, 16]);
        let nodes_of = |owner: u16| -> BTreeSet<u32> {
            let mut s = BTreeSet::new();
            for e in 0..f.elem_count() {
                if grid.cells[e] == Cell::Preserve && grid.owner[e] == owner {
                    let [i, j, k] = f.elem_ijk(e);
                    for c in 0..8u32 {
                        let n = f.node_index([i + (c & 1), j + ((c >> 1) & 1), k + (c >> 2)]);
                        s.insert(n as u32);
                    }
                }
            }
            s
        };
        let fixed = nodes_of(0);
        let loaded = nodes_of(1);
        assert!(!fixed.is_empty() && !loaded.is_empty());
        let per = -1.0 / loaded.len() as f64;
        let case = VoxelCase {
            name: "tip".into(),
            constraints: fixed
                .iter()
                .map(|&n| (n, NodeConstraint::Fixed { axes: 7 }))
                .collect(),
            loads: loaded.iter().map(|&n| (n, [0.0, 0.0, per])).collect(),
            gravity: None,
            weight: 1.0,
        };
        let problem = Problem {
            grid: Arc::new(grid),
            material: VoxelMaterial {
                e: 1.0,
                nu: 0.3,
                density: 1.0,
                yield_strength: Some(1.0),
            },
            cases: vec![case],
            objective: Objective::MaxStiffness {
                mass_target: MassTarget::Fraction(0.25),
            },
            limits: Limits::default(),
            manufacturing: Manufacturing::Unrestricted {
                min_thickness: None,
            },
            settings: OptSettings {
                max_iter: 60,
                beta_every: 10,
                preview_every: 0,
                ..OptSettings::default()
            },
        };
        let t0 = Instant::now();
        let outcome = optimize(&problem, Backend::Cpu, &mut |_| {}, &ctx()).expect("optimize");
        let seconds_opt = t0.elapsed().as_secs_f64();
        let opts = ConvertOpts::default();
        let t0 = Instant::now();
        let g = outcome_sdf(&outcome, &preserves, &obstacles, &opts, &ctx()).expect("sdf");
        let (mesh, report) = outcome_mesh(&g, &preserves, &opts, None, &ctx()).expect("mesh");
        let seconds_convert = t0.elapsed().as_secs_f64();
        eprintln!(
            "cantilever: optimise {seconds_opt:.1} s ({} it., grey {:.4}), convert \
             {seconds_convert:.2} s, {} triangles, report {report:?}",
            outcome.history.len(),
            outcome.history.last().map_or(0.0, |h| h.grey),
            mesh.tris.len()
        );
        Cantilever {
            outcome,
            obstacles,
            boxes,
            mesh,
            report,
            opts,
            seconds_opt,
            seconds_convert,
        }
    })
}

fn cell_volume(f: &GridFrame) -> f64 {
    f.h[0] * f.h[1] * f.h[2]
}

/// Σ x̄ V over the cells in `which`.
fn material(o: &Outcome, which: impl Fn(Cell) -> bool) -> f64 {
    let v = cell_volume(&o.frame);
    o.cells
        .iter()
        .zip(o.xbar.iter())
        .filter(|(c, _)| which(**c))
        .map(|(_, x)| f64::from(*x) * v)
        .sum()
}

fn box_volume((a, b): &(Point3, Point3)) -> f64 {
    let d = *b - *a;
    d.x * d.y * d.z
}

fn spatial(m: &IndexedMesh) -> MeshSpatial {
    MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx()).expect("spatial")
}

/// Points on the six faces of a box at about `step` spacing (edges included).
fn face_samples((a, b): &(Point3, Point3), step: f64) -> Vec<Point3> {
    let mut out = Vec::new();
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let nu = ((b[u] - a[u]) / step).ceil() as usize;
        let nv = ((b[v] - a[v]) / step).ceil() as usize;
        for side in [a[axis], b[axis]] {
            for i in 0..=nu {
                for j in 0..=nv {
                    let mut p = Point3::ZERO;
                    p[axis] = side;
                    p[u] = a[u] + (b[u] - a[u]) * i as f64 / nu as f64;
                    p[v] = a[v] + (b[v] - a[v]) * j as f64 / nv as f64;
                    out.push(p);
                }
            }
        }
    }
    out
}

// ───────────────────────────── Done-when 1 ─────────────────────────────

#[test]
fn done_when_1_cantilever_mesh_is_watertight_and_keeps_the_volume() {
    let c = cantilever();
    let m = &c.mesh;
    assert!(m.tris.len() > 1000, "{} triangles", m.tris.len());
    let rep = analyze(
        m,
        &AnalyzeOpts {
            unwelded_tolerance: 0.0,
            ..AnalyzeOpts::default()
        },
        &ctx(),
    )
    .expect("analyze");
    assert_eq!(rep.boundary_edges, 0, "closed");
    assert!(rep.non_manifold_edges.is_empty(), "non-manifold edges");
    assert!(
        rep.non_manifold_vertices.is_empty(),
        "non-manifold vertices"
    );
    assert_eq!(rep.orientation_conflicts, 0, "oriented");
    assert!(c.report.fallback.is_none(), "{:?}", c.report.fallback);
    let pairs = amg_mesh::self_intersections(&spatial(m), &SelfIntersectOpts::default(), &ctx())
        .expect("self intersections");
    assert!(pairs.is_empty(), "{} intersecting pairs", pairs.len());
    assert_eq!(c.report.self_intersections, 0);
    let volume = rep.volume.expect("watertight volume");
    assert!(volume > 0.0, "outward normals");

    let o = &c.outcome;
    let design = material(o, |c| c == Cell::Design);
    let all = material(o, |_| true);
    let exact_preserves: f64 = c.boxes.iter().map(box_volume).sum();
    let reference = design + exact_preserves;
    let rel = (volume - reference) / reference;
    eprintln!(
        "Done-when 1: volume {volume:.1} mm³; Σ x̄ V design {design:.1} + exact preserves \
         {exact_preserves:.1} = {reference:.1} → {:+.2} %; plain Σ x̄ V (voxel preserves, \
         dilated half a cell) {all:.1} → {:+.2} %; {} shells, area {:.1} mm²",
        100.0 * rel,
        100.0 * (volume - all) / all,
        rep.shells.len(),
        rep.area
    );
    assert!(
        rel.abs() < 0.03,
        "volume {volume} vs {reference} ({rel:+.4})"
    );
    assert_eq!(rep.shells.len(), 1, "one connected body");
    // The outcome itself is a sound optimisation result (not a degenerate field).
    assert!(matches!(
        o.status,
        OutcomeStatus::Converged | OutcomeStatus::IterationLimit
    ));
    let _ = (c.seconds_opt, c.seconds_convert);
}

// ───────────────────────────── Done-when 2 ─────────────────────────────

#[test]
fn done_when_2_preserve_faces_away_from_junctions_are_exact() {
    let c = cantilever();
    let o = &c.outcome;
    let f = &o.frame;
    let h = f.h_min();
    let blend = c.opts.blend_for(f);
    let bridge = BRIDGE_VOXELS * h;
    // The design material alone (preserve cells left out, no preserve bodies, no bridge): the
    // distance from a preserve-face sample to its surface is the distance to the nearest
    // junction (where design material meets the preserve).
    let design = {
        let grid = outcome_grid(o, true, &c.opts, &ctx()).expect("design grid");
        let mut gb = amg_implicit::GraphBuilder::new();
        let root = gb.add(amg_implicit::Node::Grid(Arc::new(grid))).unwrap();
        let g = gb.finish(root).unwrap();
        let mut raw = c.opts.clone();
        raw.cell_size = Some(0.5 * c.opts.cell_for(f));
        outcome_mesh(&g, &[], &raw, None, &ctx())
            .expect("design mesh")
            .0
    };
    let design = spatial(&design);
    let body = spatial(&c.mesh);
    // (distance to design material, distance to the body mesh) per preserve-face sample.
    let samples: Vec<(f64, f64)> = c
        .boxes
        .iter()
        .flat_map(|b| face_samples(b, 0.25))
        .map(|p| {
            let near = design
                .closest_point(p, 50.0)
                .map_or(f64::INFINITY, |cp| cp.dist_sq.sqrt());
            let d = body
                .closest_point(p, 1.0)
                .map_or(f64::INFINITY, |cp| cp.dist_sq.sqrt());
            (near, d)
        })
        .collect();
    let worst_beyond = |r: f64| {
        let kept: Vec<f64> = samples.iter().filter(|s| s.0 > r).map(|s| s.1).collect();
        (kept.len(), kept.iter().copied().fold(0.0, f64::max))
    };
    for r in [
        blend,
        bridge + blend,
        bridge + blend + 0.5 * h,
        bridge + blend + h,
    ] {
        let (n, w) = worst_beyond(r);
        eprintln!(
            "Done-when 2: beyond {r:.2} mm of design material: {n} of {} samples, one-sided \
             Hausdorff {w:.5} mm",
            samples.len()
        );
    }
    // The blend radius of a junction: the fillet reaches bridge + blend from the design
    // material. `outcome_mesh` decimates finely near preserves (`PRESERVE_DECIMATE_*`), so
    // the faces are exact right beyond it.
    let junction = bridge + blend;
    let (kept, worst) = worst_beyond(junction);
    assert!(
        kept * 4 > samples.len(),
        "too few samples away from junctions: {kept}/{}",
        samples.len()
    );
    assert!(worst <= 0.05, "preserve faces off by {worst} mm");
}

// ───────────────────────────── Done-when 3 ─────────────────────────────

#[test]
fn done_when_3_no_vertex_inside_an_offset_obstacle() {
    let c = cantilever();
    let cell = c.opts.cell_for(&c.outcome.frame);
    let ob = &c.obstacles[0];
    let worst = c
        .mesh
        .positions
        .iter()
        .map(|&p| ob.offset - ob.sdf.signed(p))
        .fold(f64::NEG_INFINITY, f64::max);
    // Also the analytic cylinder (the prism is within 0.0036 mm of it, r 3, 64 sides).
    let worst_analytic = c
        .mesh
        .positions
        .iter()
        .map(|p| {
            let r = ((p.x - OB_CENTER.0).powi(2) + (p.z - OB_CENTER.1).powi(2)).sqrt();
            OB_RADIUS + OB_OFFSET - r
        })
        .fold(f64::NEG_INFINITY, f64::max);
    eprintln!(
        "Done-when 3: deepest vertex inside the offset obstacle {worst:.4} mm (analytic \
         {worst_analytic:.4}); limit half a cell = {} mm",
        0.5 * cell
    );
    assert!(
        worst <= 0.5 * cell,
        "vertex {worst} mm inside the obstacle offset"
    );
    // The obstacle really cuts the outcome: the mesh has vertices on the offset surface.
    assert!(worst > -0.5 * cell, "the obstacle does not touch the body");
}

// ───────────────────────────── Done-when 6 (golden) ─────────────────────────────

/// A synthetic outcome on `dims` voxels of size `h`: a truss of round members between a wall
/// pad and a tip pad, with a cylindrical obstacle across the middle (fixed cells classified
/// analytically like `build_grid`: preserve `d ≤ h/2`, obstacle `d ≤ offset`). Densities
/// ramp from 1 to 0 across one voxel at the member surface.
fn truss(dims: [u32; 3], h: f64) -> (Outcome, Vec<SpaceBody>, Vec<SpaceBody>) {
    let l = Vec3::new(
        f64::from(dims[0]) * h,
        f64::from(dims[1]) * h,
        f64::from(dims[2]) * h,
    );
    let at = |u: f64, v: f64, w: f64| Point3::new(u * l.x, v * l.y, w * l.z);
    let pads = [
        (at(0.02, 0.15, 0.15), at(0.08, 0.85, 0.85)),
        (at(0.88, 0.4, 0.4), at(0.96, 0.6, 0.6)),
    ];
    let (ocx, ocz, orad, ooff) = (0.5 * l.x, 0.5 * l.z, 0.12 * l.z, 0.03 * l.z);
    let r = 0.07 * l.y.min(l.z);
    let tip = at(0.9, 0.5, 0.5);
    let mid = [
        at(0.5, 0.5, 0.92),
        at(0.5, 0.5, 0.08),
        at(0.5, 0.1, 0.5),
        at(0.5, 0.9, 0.5),
    ];
    let mut members = Vec::new();
    for v in [0.2, 0.8] {
        for w in [0.2, 0.8] {
            let a = at(0.06, v, w);
            for m in &mid {
                members.push((a, *m));
            }
        }
    }
    for m in &mid {
        members.push((*m, tip));
    }
    let seg = |p: Point3, (a, b): &(Point3, Point3)| {
        let ab = *b - *a;
        let t = ((p - *a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
        (p - (*a + ab * t)).length()
    };
    let box_d = |p: Point3, (a, b): &(Point3, Point3)| {
        let c = (*a + *b) * 0.5;
        let e = (*b - *a) * 0.5;
        let q = (p - c).abs() - e;
        q.max(Vec3::ZERO).length() + q.x.max(q.y).max(q.z).min(0.0)
    };
    let frame = GridFrame {
        origin: Point3::ZERO,
        h: [h; 3],
        dims,
    };
    let n = frame.elem_count();
    let (cells, xbar): (Vec<Cell>, Vec<f32>) = (0..n)
        .map(|e| {
            let p = frame.elem_center(e);
            if pads.iter().any(|b| box_d(p, b) <= 0.5 * h) {
                return (Cell::Preserve, 1.0);
            }
            let ro = ((p.x - ocx).powi(2) + (p.z - ocz).powi(2)).sqrt();
            if ro - orad <= ooff {
                return (Cell::Obstacle, 0.0);
            }
            let d = members
                .iter()
                .map(|m| seg(p, m))
                .fold(f64::INFINITY, f64::min)
                - r;
            (Cell::Design, (0.5 - d / h).clamp(0.0, 1.0) as f32)
        })
        .unzip();
    let outcome = Outcome {
        frame,
        cells: cells.into(),
        xbar: xbar.into(),
        status: OutcomeStatus::Converged,
        metrics: OutcomeMetrics::default(),
        history: Vec::new(),
        snapshots: Vec::new(),
    };
    let preserves = pads
        .iter()
        .zip(["wall", "tip"])
        .map(|((a, b), lab)| space_body(box_mesh(*a, *b), 0.0, lab))
        .collect();
    let obstacles = vec![space_body(
        prism_y(ocx, ocz, orad, -h, l.y + h, 96),
        ooff,
        "obstacle",
    )];
    (outcome, preserves, obstacles)
}

#[test]
fn golden_convert_truss() {
    let (o, p, ob) = truss([48, 24, 24], 1.0);
    let opts = ConvertOpts::default();
    let g = outcome_sdf(&o, &p, &ob, &opts, &ctx()).expect("sdf");
    let (mesh, report) = outcome_mesh(&g, &p, &opts, None, &ctx()).expect("mesh");
    assert_eq!(report.self_intersections, 0);
    assert!(report.fallback.is_none());
    eprintln!(
        "golden truss: {} triangles, volume {:.1}, area {:.1}",
        mesh.tris.len(),
        mesh.signed_volume(),
        mesh.area()
    );
    amg_testkit::assert_golden!(
        "topopt",
        "convert_truss",
        amg_testkit::TriSoup {
            positions: &mesh.positions,
            triangles: &mesh.tris,
        }
    );
}

// ───────────────────────────── redistancing and smoothing ─────────────────────────────

/// A sphere of radius `rad` as a density field ramping across the largest voxel edge, on
/// `dims` voxels of size `h` (per axis).
fn sphere_outcome(dims: [u32; 3], h: [f64; 3], rad: f64) -> (Outcome, Point3) {
    let frame = GridFrame {
        origin: Point3::ZERO,
        h,
        dims,
    };
    let c = frame.bounds().center();
    let hm = frame.h[0].max(frame.h[1]).max(frame.h[2]);
    let xbar: Vec<f32> = (0..frame.elem_count())
        .map(|e| {
            let d = (frame.elem_center(e) - c).length() - rad;
            (0.5 - d / hm).clamp(0.0, 1.0) as f32
        })
        .collect();
    let n = xbar.len();
    (
        Outcome {
            frame,
            cells: vec![Cell::Design; n].into(),
            xbar: xbar.into(),
            status: OutcomeStatus::Converged,
            metrics: OutcomeMetrics::default(),
            history: Vec::new(),
            snapshots: Vec::new(),
        },
        c,
    )
}

#[test]
fn redistanced_grid_is_a_signed_distance() {
    let rad = 8.0;
    let (o, c) = sphere_outcome([24, 24, 24], [1.0; 3], rad);
    let opts = ConvertOpts {
        smoothing: 0.0,
        ..ConvertOpts::default()
    };
    let g = outcome_grid(&o, false, &opts, &ctx()).expect("grid");
    assert_eq!(g.cell_size(), 0.5);
    // Within the band the value is the distance to the sphere (the density surface of a
    // one-voxel ramp is the sphere itself up to the trilinear error), |error| < 0.1 h.
    let mut worst: f64 = 0.0;
    for k in 0..400 {
        let t = k as f64 * 0.61;
        let dir = Vec3::new(
            t.cos() * (0.3 * t).sin(),
            t.sin() * (0.3 * t).sin(),
            (0.3 * t).cos(),
        );
        let r = rad - 1.5 + 3.0 * (k as f64 / 400.0);
        let p = c + dir.normalize() * r;
        worst = worst.max((g.value(p) - (r - rad)).abs());
    }
    eprintln!("redistancing: worst |φ − d| within 1.5 mm of the surface {worst:.4} mm");
    assert!(worst < 0.1, "redistanced field off by {worst}");
    // The data-derived bound of a trilinear distance grid is between 1 and √3.
    assert!(g.lipschitz() < 1.75, "Lipschitz {}", g.lipschitz());
}

#[test]
fn smoothing_preserves_the_volume() {
    let (o, _) = sphere_outcome([28, 20, 20], [1.0; 3], 6.0);
    let volume_at = |smoothing: f64| {
        let opts = ConvertOpts {
            smoothing,
            ..ConvertOpts::default()
        };
        let g = outcome_sdf(&o, &[], &[], &opts, &ctx()).expect("sdf");
        let (m, _) = outcome_mesh(&g, &[], &opts, None, &ctx()).expect("mesh");
        m.signed_volume()
    };
    let exact = 4.0 / 3.0 * std::f64::consts::PI * 6.0f64.powi(3);
    let v0 = volume_at(0.0);
    let v1 = volume_at(1.0);
    eprintln!("smoothing: sphere r 6 volume {exact:.1}; smoothing 0 → {v0:.1}, 1 → {v1:.1}");
    // A one-voxel density ramp on a sphere of 6 voxels loses about 2 % to the trilinear
    // interpolation (convex rounding).
    assert!(((v0 - exact) / exact).abs() < 0.03, "{v0} vs {exact}");
    assert!(
        ((v1 - v0) / v0).abs() < 0.01,
        "smoothing changed the volume: {v0} → {v1}"
    );
}

#[test]
fn anisotropic_voxels_convert_like_cubic_ones() {
    // Additive aspect (h_z = h tan 55°): the cubic resample removes the anisotropy, so the
    // sphere converts to the same volume as from cubic voxels.
    let volume = |dims: [u32; 3], h: [f64; 3]| {
        let (o, _) = sphere_outcome(dims, h, 7.0);
        let opts = ConvertOpts::default();
        let g = outcome_sdf(&o, &[], &[], &opts, &ctx()).expect("sdf");
        let (m, rep) = outcome_mesh(&g, &[], &opts, None, &ctx()).expect("mesh");
        assert_eq!(rep.self_intersections, 0);
        (m.signed_volume(), material(&o, |_| true))
    };
    let hz = 55f64.to_radians().tan();
    let (va, sa) = volume([24, 24, 17], [1.0, 1.0, hz]);
    let (vc, sc) = volume([24, 24, 24], [1.0; 3]);
    let exact = 4.0 / 3.0 * std::f64::consts::PI * 7.0f64.powi(3);
    eprintln!(
        "anisotropic: volume {va:.1} (Σ x̄ V {sa:.1}); cubic {vc:.1} (Σ x̄ V {sc:.1}); sphere {exact:.1}"
    );
    assert!(((va - vc) / vc).abs() < 0.015, "{va} vs cubic {vc}");
    assert!(((va - exact) / exact).abs() < 0.05, "{va} vs {exact}");
}

// ───────────────────────────── API ─────────────────────────────

#[test]
fn conversion_is_deterministic() {
    let (o, p, ob) = truss([32, 16, 16], 1.0);
    let opts = ConvertOpts::default();
    let run = || {
        let g = outcome_sdf(&o, &p, &ob, &opts, &ctx()).unwrap();
        outcome_mesh(&g, &p, &opts, None, &ctx()).unwrap().0
    };
    let (a, b) = (run(), run());
    assert_eq!(a.tris, b.tris);
    let bits = |m: &IndexedMesh| -> Vec<[u64; 3]> {
        m.positions
            .iter()
            .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
            .collect()
    };
    assert_eq!(bits(&a), bits(&b));
}

#[test]
fn cancel_returns_cancelled() {
    let (o, p, ob) = truss([32, 16, 16], 1.0);
    let token = CancelToken::new();
    token.cancel();
    let cx = JobCtx::with_token(token);
    let r = outcome_sdf(&o, &p, &ob, &ConvertOpts::default(), &cx);
    assert!(matches!(r, Err(TopoptError::Cancelled)), "{r:?}");
    let g = outcome_sdf(&o, &p, &ob, &ConvertOpts::default(), &ctx()).unwrap();
    let r = outcome_mesh(&g, &p, &ConvertOpts::default(), None, &cx);
    assert!(
        matches!(r, Err(TopoptError::Cancelled)),
        "{:?}",
        r.map(|_| ())
    );
}

#[test]
fn empty_outcome_and_bad_inputs_are_errors() {
    let (mut o, _) = sphere_outcome([8, 8, 8], [1.0; 3], 2.0);
    o.xbar = vec![0.1f32; 512].into();
    let r = outcome_sdf(&o, &[], &[], &ConvertOpts::default(), &ctx());
    assert!(matches!(r, Err(TopoptError::Convert(_))), "{r:?}");
    let bad = ConvertOpts {
        smoothing: 2.0,
        ..ConvertOpts::default()
    };
    assert!(matches!(
        outcome_sdf(&o, &[], &[], &bad, &ctx()),
        Err(TopoptError::Invalid(_))
    ));
    o.xbar = vec![1.0f32; 3].into();
    assert!(matches!(
        outcome_sdf(&o, &[], &[], &ConvertOpts::default(), &ctx()),
        Err(TopoptError::Invalid(_))
    ));
    // A conversion grid above the dense limit is refused before allocating.
    let (o, _) = sphere_outcome([8, 8, 8], [1.0; 3], 2.0);
    let tiny = ConvertOpts {
        cell_size: Some(0.005),
        ..ConvertOpts::default()
    };
    assert!(matches!(
        outcome_grid(&o, false, &tiny, &ctx()),
        Err(TopoptError::Invalid(_))
    ));
}

#[test]
fn opts_round_trip_serde() {
    let o = ConvertOpts {
        iso: 0.4,
        smoothing: 0.25,
        cell_size: Some(0.3),
        blend: None,
    };
    let s = serde_json::to_string(&o).unwrap();
    assert_eq!(serde_json::from_str::<ConvertOpts>(&s).unwrap(), o);
}
