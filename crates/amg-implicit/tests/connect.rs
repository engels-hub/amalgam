//! IMP-10: automated modeling (`amg_implicit::connect`) on the three reference cases of
//! `common/connect_cases.rs` (S08 IMP-10 Done-when): the result touches every connect face
//! (gap ≤ 0.01 mm), keeps the clearance to every obstacle (≥ clearance − 1 cell, measured on
//! the mesh vertices with the exact mesh distance), is watertight (closed, manifold, oriented)
//! and finishes in < 10 s (connect + `to_mesh` at 0.5 mm; asserted with
//! `AMG_STRICT_TIMING=1`, recorded by `benches/connect.rs`). Also: goldens
//! `tests/golden/implicit/imp10_connect_*.toml`, the same graph for 1 and 16 threads,
//! cancellation.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stderr,
    reason = "tests; measurements are printed"
)]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::Point3;
use amg_implicit::{
    Backend, ConnectInput, ConnectParams, Connection, GraphBuilder, ImplicitError, MeshOpts,
    MeshReport, MeshSdf, Node, SdfGraph, to_mesh,
};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{AnalyzeOpts, BvhOpts, IndexedMesh, MeshSpatial, analyze};
use amg_testkit::{TriSoup, metrics};
use common::connect_cases::{self as cases, ConnectCase, face_gap, face_mesh};

/// Cell of the Done-when meshes, mm.
const CELL: f64 = 0.5;
/// Mesh distance band of bodies and obstacles, mm (≥ `ConnectParams::min_mesh_band`).
const BAND: f64 = 20.0;

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn sdf(m: &IndexedMesh, band: f64) -> Arc<MeshSdf> {
    let s = MeshSpatial::build(
        Arc::new(m.clone()),
        &BvhOpts::default(),
        &JobCtx::detached(),
    )
    .unwrap();
    s.prepare_winding(&JobCtx::detached()).unwrap();
    Arc::new(MeshSdf::new(Arc::new(s), band))
}

fn graph(m: &IndexedMesh) -> Arc<SdfGraph> {
    let mut b = GraphBuilder::new();
    let n = b.add(Node::MeshSdf(sdf(m, BAND))).unwrap();
    Arc::new(b.finish(n).unwrap())
}

struct Prepared {
    faces: Vec<Arc<IndexedMesh>>,
    bodies: Vec<Arc<SdfGraph>>,
    obstacles: Vec<Arc<SdfGraph>>,
    params: ConnectParams,
}

fn prepare(c: &ConnectCase) -> Prepared {
    for m in c.bodies.iter().chain(&c.obstacles) {
        let mm = metrics(soup(m));
        assert_eq!(mm.boundary_edges, 0, "{}: closed input", c.name);
        assert!(m.signed_volume() > 0.0, "{}: outward input", c.name);
    }
    Prepared {
        faces: c
            .faces
            .iter()
            .map(|&(b, g)| Arc::new(face_mesh(&c.bodies[b], g)))
            .collect(),
        bodies: c.bodies.iter().map(graph).collect(),
        obstacles: c.obstacles.iter().map(graph).collect(),
        params: ConnectParams::new(0.5 * c.diameter, c.clearance, c.smoothness),
    }
}

fn run_connect(p: &Prepared, ctx: &JobCtx) -> Result<Connection, ImplicitError> {
    amg_implicit::connect(
        &ConnectInput {
            faces: &p.faces,
            bodies: &p.bodies,
            obstacles: &p.obstacles,
            params: p.params,
        },
        ctx,
    )
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

struct Outcome {
    connection: Connection,
    mesh: IndexedMesh,
    report: MeshReport,
    t_connect: f64,
    t_mesh: f64,
}

fn run(c: &ConnectCase) -> (Prepared, Outcome) {
    let p = prepare(c);
    let t0 = Instant::now();
    let connection = run_connect(&p, &JobCtx::detached()).expect("connect");
    let t_connect = t0.elapsed().as_secs_f64();
    let t1 = Instant::now();
    let opts = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(CELL)
    };
    let (mesh, report) = to_mesh(&connection.graph, &opts, None, &JobCtx::detached()).unwrap();
    let t_mesh = t1.elapsed().as_secs_f64();
    (
        p,
        Outcome {
            connection,
            mesh,
            report,
            t_connect,
            t_mesh,
        },
    )
}

/// Every Done-when item of one case, measured and printed.
fn check_case(c: &ConnectCase) -> Outcome {
    let (p, o) = run(c);
    let m = &o.mesh;
    // Watertight: closed, manifold, oriented outward (MESH-02).
    let mm = metrics(soup(m));
    assert!(m.face_count() > 0, "{}: empty result", c.name);
    assert_eq!(mm.boundary_edges, 0, "{}: closed", c.name);
    assert_eq!(mm.non_manifold_edges, 0, "{}: manifold", c.name);
    let a = analyze(m, &AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert!(
        a.is_closed && a.is_manifold && a.is_oriented && !a.is_inverted,
        "{}: closed {} manifold {} oriented {} inverted {}",
        c.name,
        a.is_closed,
        a.is_manifold,
        a.is_oriented,
        a.is_inverted
    );
    assert!(m.signed_volume() > 0.0, "{}: outward", c.name);
    // One piece: every face is reached by the same body.
    assert_eq!(a.shells.len(), 1, "{}: one connected shell", c.name);
    // Touches every connect face.
    let mut gaps = Vec::new();
    for (i, f) in p.faces.iter().enumerate() {
        let (gap, near) = face_gap(m, f, 0.01);
        gaps.push((gap, near));
        assert!(gap <= 0.01, "{}: face {}: gap {gap} mm", c.name, i + 1);
        assert!(
            near >= 3,
            "{}: face {}: {near} vertices on it",
            c.name,
            i + 1
        );
    }
    // Clearance to every obstacle, exact mesh distance at the result's vertices.
    let mut clear = Vec::new();
    for (k, ob) in c.obstacles.iter().enumerate() {
        let s = sdf(ob, BAND);
        let d = m
            .positions
            .iter()
            .map(|&q| s.signed(q))
            .fold(f64::INFINITY, f64::min);
        clear.push(d);
        assert!(
            d >= c.clearance - CELL,
            "{}: obstacle {}: clearance {d} mm < {} − {CELL}",
            c.name,
            k + 1,
            c.clearance
        );
    }
    // The result rests on the connect bodies without entering them (reported).
    let enter = c
        .bodies
        .iter()
        .map(|b| {
            let s = sdf(b, BAND);
            m.positions
                .iter()
                .map(|&q| s.signed(q))
                .fold(f64::INFINITY, f64::min)
        })
        .fold(f64::INFINITY, f64::min);
    assert!(
        enter >= -CELL,
        "{}: enters a connect body by {enter}",
        c.name
    );
    let total = o.t_connect + o.t_mesh;
    eprintln!(
        "IMP-10 {}: {} faces, {} obstacles; route cell {:.3} mm ({:?} nodes, {:.1} % free), \
         {} chains, tube length {:.1} mm; connect {:.3} s, to_mesh {:.3} s ({} tris, \
         fallback {:?}, SI {}), total {total:.3} s; gaps {:?}; clearances {:?} (set {}); \
         deepest vertex in a connect body {enter:.2e} mm; notes {:?}",
        c.name,
        p.faces.len(),
        c.obstacles.len(),
        o.connection.route_cell,
        o.connection.route_dims,
        100.0 * o.connection.free_fraction,
        o.connection.chains.len(),
        o.connection.tube_length(),
        o.t_connect,
        o.t_mesh,
        m.face_count(),
        o.report.fallback,
        o.report.self_intersections,
        gaps,
        clear,
        c.clearance,
        o.connection.notes,
    );
    if strict_timing() {
        assert!(total < 10.0, "{}: {total} s (budget 10 s)", c.name);
    }
    o
}

#[test]
fn reference_case_a_bridge_meets_the_done_when() {
    let c = cases::bridge();
    let o = check_case(&c);
    // Around the cylinder, not through it: the tube leaves the straight line.
    let off_axis = o.connection.chains[0]
        .iter()
        .map(|p| p.y.abs())
        .fold(0.0, f64::max);
    assert!(off_axis > 10.0 + 2.0, "detour {off_axis} mm");
    amg_testkit::assert_golden!("implicit", "imp10_connect_bridge", soup(&o.mesh));
}

#[test]
fn reference_case_b_tripod_meets_the_done_when() {
    let c = cases::tripod();
    let o = check_case(&c);
    assert_eq!(o.connection.chains.len(), 3, "one Y-junction");
    amg_testkit::assert_golden!("implicit", "imp10_connect_tripod", soup(&o.mesh));
}

#[test]
fn reference_case_c_bracket_meets_the_done_when() {
    let c = cases::bracket();
    let o = check_case(&c);
    amg_testkit::assert_golden!("implicit", "imp10_connect_bracket", soup(&o.mesh));
}

#[test]
fn the_graph_is_identical_across_thread_counts() {
    let p = prepare(&cases::bracket());
    let in_pool = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
            .install(|| run_connect(&p, &JobCtx::detached()).unwrap())
    };
    let one = in_pool(1);
    for t in [4, 16] {
        let c = in_pool(t);
        assert_eq!(c.graph.hash(), one.graph.hash(), "{t} threads");
        assert_eq!(c.chains, one.chains);
    }
}

#[test]
fn cancellation_stops_the_connection() {
    let p = prepare(&cases::tripod());
    let token = CancelToken::new();
    token.cancel();
    match run_connect(&p, &JobCtx::with_token(token)) {
        Err(ImplicitError::Cancelled(_)) => {}
        other => panic!("expected cancellation, got {other:?}"),
    }
}

#[test]
fn a_clearance_that_closes_every_path_names_the_face() {
    // Case A with a clearance so large that the cylinder's keep-out reaches the blocks.
    let mut c = cases::bridge();
    c.clearance = 35.0;
    let mut p = prepare(&c);
    p.params.clearance = 35.0;
    p.obstacles = c
        .obstacles
        .iter()
        .map(|m| {
            let mut b = GraphBuilder::new();
            let n = b.add(Node::MeshSdf(sdf(m, 60.0))).unwrap();
            Arc::new(b.finish(n).unwrap())
        })
        .collect();
    match run_connect(&p, &JobCtx::detached()) {
        Err(ImplicitError::InvalidValue { field, msg }) => {
            assert_eq!(field, "faces");
            assert!(msg.contains("face"), "{msg}");
        }
        Ok(c) => panic!("expected no route, got {} chains", c.chains.len()),
        Err(other) => panic!("{other:?}"),
    }
}

#[test]
fn without_pads_the_tube_alone_meets_the_face() {
    let c = cases::bridge();
    let mut p = prepare(&c);
    p.params.pad = None;
    let conn = run_connect(&p, &JobCtx::detached()).unwrap();
    let opts = MeshOpts {
        backend: Backend::Cpu,
        ..MeshOpts::new(CELL)
    };
    let (m, _) = to_mesh(&conn.graph, &opts, None, &JobCtx::detached()).unwrap();
    for f in &p.faces {
        let (gap, near) = face_gap(&m, f, 0.01);
        assert!(gap <= 0.01 && near >= 3, "gap {gap}, {near} vertices");
    }
    // The contact is the tube's disk (r 3), not the whole 20 × 20 face.
    let on_face: Vec<Point3> = m
        .positions
        .iter()
        .copied()
        .filter(|q| (q.x + 40.0).abs() < 0.01)
        .collect();
    let spread = on_face
        .iter()
        .map(|q| (q.y * q.y + (q.z - 10.0) * (q.z - 10.0)).sqrt())
        .fold(0.0, f64::max);
    assert!(spread <= 3.0 + 0.6, "contact radius {spread}");
}

/// An obstacle next to a face pad: the routing keeps its distance, and where the pad itself
/// comes within the clearance the cut removes it, so the clearance still holds (≥ set value −
/// 1 cell) and the face is still touched.
#[test]
fn an_obstacle_beside_a_pad_is_cut_out_with_the_clearance() {
    let mut c = cases::bridge();
    // A small cube above the left block's face, overlapping the pad's corner region.
    let (cube, _) =
        cases::grouped_box(Point3::new(-38.5, 5.0, 17.0), Point3::new(-35.0, 9.0, 21.0));
    c.obstacles.push(cube.clone());
    let (p, o) = run(&c);
    let s = sdf(&cube, BAND);
    let d = o
        .mesh
        .positions
        .iter()
        .map(|&q| s.signed(q))
        .fold(f64::INFINITY, f64::min);
    eprintln!(
        "IMP-10 pad cut: clearance to the cube {d} mm (set {}), notes {:?}",
        c.clearance, o.connection.notes
    );
    assert!(d >= c.clearance - CELL, "{d}");
    // Without the cut the pad (3 mm thick over the whole 20 × 20 face) would reach the cube.
    assert!(d < c.clearance + 1.0, "the cut is active: {d}");
    for f in &p.faces {
        let (gap, near) = face_gap(&o.mesh, f, 0.01);
        assert!(gap <= 0.01 && near >= 3, "gap {gap}, {near}");
    }
    let mm = metrics(soup(&o.mesh));
    assert_eq!((mm.boundary_edges, mm.non_manifold_edges), (0, 0));
}
