//! GEN-02 design-space voxelisation (S14, note §4): one test per Done-when item plus the
//! edge cases (default bounds, band widening, starting shape, determinism, cancel).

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

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::MeshSdf;
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere, geodesic_sphere};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use amg_topopt::grid::{
    Cell, DesignGrid, DesignSpace, GridFrame, Resolution, SpaceBody, build_grid, codes,
    default_bounds,
};
use amg_topopt::{Axis, AxisDir, TopoptError};

// ───────────────────────────── fixtures ─────────────────────────────

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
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

/// Geodesic sphere (frequency `k`, `20 k²` triangles) at `center`.
fn sphere_mesh(center: Point3, r: f64, k: u32) -> IndexedMesh {
    let mut m = geodesic_sphere(k, r, None);
    for p in &mut m.positions {
        *p += center;
    }
    m
}

fn body(m: IndexedMesh, offset: f64, label: &str) -> SpaceBody {
    SpaceBody::from_mesh(Arc::new(m), offset, label, &ctx()).expect("body")
}

fn boxed(min: [f64; 3], max: [f64; 3], offset: f64, label: &str) -> SpaceBody {
    body(
        box_mesh(Point3::from(min), Point3::from(max)),
        offset,
        label,
    )
}

/// Exact signed distance to an axis-aligned box.
fn box_sd(p: Point3, min: Point3, max: Point3) -> f64 {
    let c = (min + max) * 0.5;
    let half = (max - min) * 0.5;
    let q = (p - c).abs() - half;
    q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
}

fn bounds(min: [f64; 3], max: [f64; 3]) -> Aabb3 {
    Aabb3::new(Point3::from(min), Point3::from(max))
}

fn mirrored(g: &DesignGrid, e: usize, axis: usize) -> usize {
    let mut ijk = g.frame.elem_ijk(e);
    ijk[axis] = g.frame.dims[axis] - 1 - ijk[axis];
    g.frame.elem_index(ijk)
}

fn has_warning(g: &DesignGrid, code: &str, target: &str) -> bool {
    g.warnings
        .iter()
        .any(|w| w.code == code && w.target.as_deref() == Some(target))
}

// ───────────────────────────── Done-when 1 ─────────────────────────────

/// Done-when 1: a 20 mm box preserve and an r = 10 mm sphere obstacle with offset 2 at h = 1:
/// every cell state equals the analytic rule of note §4.3 evaluated in f64 at the cell
/// centres (`d_box ≤ 0 + 0.5 h`, `|c − centre| ≤ 12`, inside the bounds → Design, else Void).
/// The box mesh is exact; the sphere is a tessellation, so cells whose analytic distance is
/// within the tessellation's deviation of the threshold may go either way (counted, and none
/// occur in this setup). Multigrid padding (3 levels) adds Void cells.
#[test]
fn done_when_1_cells_match_the_analytic_rule() {
    let (bmin, bmax) = (
        Point3::new(-10.27, -10.19, -9.93),
        Point3::new(9.73, 9.81, 10.07),
    );
    let (sc, r, off) = (Point3::new(25.1, 0.4, -0.3), 10.0, 2.0);
    let sphere = sphere_mesh(sc, r, 64);
    // Inscribed radius: the closest face plane to the centre.
    let r_in = (0..sphere.tris.len())
        .map(|f| {
            let [a, b, c] = sphere.triangle(amg_mesh::FaceId(f as u32));
            let n = (b - a).cross(c - a).normalize();
            (a - sc).dot(n).abs()
        })
        .fold(f64::INFINITY, f64::min);
    let dev = r - r_in;
    assert!(dev > 0.0 && dev < 2e-3, "{dev}");
    let design = bounds([-14.0, -14.0, -14.0], [40.0, 14.0, 14.0]);
    let space = DesignSpace {
        preserves: vec![body(box_mesh(bmin, bmax), 0.0, "Box")],
        obstacles: vec![body(sphere, off, "Sphere")],
        bounds: Some(design),
        resolution: Resolution::Size(1.0),
        mg_levels: 3,
        ..DesignSpace::default()
    };
    let g = build_grid(&space, 0.3, &ctx()).expect("grid");
    assert_eq!(g.frame.h, [1.0; 3]);
    assert_eq!(g.frame.dims, [56, 28, 28]); // 54 → 56 (multiple of 4)
    assert_eq!(g.frame.origin, Point3::new(-15.0, -14.0, -14.0));
    let t_pres = 0.5 * 1.0;
    let t_obst = r + off;
    let (mut ambiguous, mut min_margin) = (0usize, f64::INFINITY);
    for e in 0..g.frame.elem_count() {
        let c = g.frame.elem_center(e);
        let db = box_sd(c, bmin, bmax);
        let ds = (c - sc).length();
        let in_bounds = (0..3).all(|a| c[a] >= design.min[a] && c[a] <= design.max[a]);
        let expect = if db <= t_pres {
            Cell::Preserve
        } else if ds <= t_obst {
            Cell::Obstacle
        } else if in_bounds {
            Cell::Design
        } else {
            Cell::Void
        };
        min_margin = min_margin.min((db - t_pres).abs());
        if (ds - t_obst).abs() <= dev + 1e-9 && db > t_pres {
            ambiguous += 1;
        } else {
            min_margin = min_margin.min((ds - t_obst).abs());
        }
        assert_eq!(
            g.cells[e], expect,
            "cell {e} at {c:?}: box d {db}, sphere |c| {ds}"
        );
        let x = match expect {
            Cell::Preserve => 1.0,
            Cell::Design => 0.3,
            _ => 0.0,
        };
        assert_eq!(g.initial[e], x);
        let owner_ok = match expect {
            Cell::Preserve | Cell::Obstacle => g.owner[e] == 0,
            _ => g.owner[e] == amg_topopt::grid::NO_OWNER,
        };
        assert!(owner_ok, "owner of {e}");
    }
    eprintln!(
        "done-when 1: {} cells, {} preserve, {} obstacle, {} design, {} void; ambiguous {ambiguous}, \
         smallest margin to a threshold {min_margin:.3e} mm, sphere deviation {dev:.2e} mm",
        g.frame.elem_count(),
        g.count(Cell::Preserve),
        g.count(Cell::Obstacle),
        g.count(Cell::Design),
        g.count(Cell::Void)
    );
    // Cells within the sphere's tessellation deviation of the 12 mm shell were compared too
    // (the assertion above covers every cell); `ambiguous` only reports how many there were.
    assert!(g.count(Cell::Void) > 0 && g.count(Cell::Preserve) > 8000);
    assert!(g.warnings.is_empty(), "{:?}", g.warnings);
}

// ───────────────────────────── Done-when 2 ─────────────────────────────

fn symmetric_space(asymmetric: bool) -> DesignSpace {
    let mut preserves = vec![boxed([5.0, -4.0, -3.0], [15.0, 4.0, 3.0], 0.0, "Right")];
    if !asymmetric {
        preserves.push(boxed([-15.0, -4.0, -3.0], [-5.0, 4.0, 3.0], 0.0, "Left"));
    }
    DesignSpace {
        preserves,
        obstacles: vec![body(
            sphere_mesh(Point3::new(0.0, 0.0, 8.0), 4.0, 24),
            1.0,
            "Hole",
        )],
        // Asymmetric about x = 0 on purpose: the grid takes the symmetric hull.
        bounds: Some(bounds([-17.3, -6.0, -6.0], [16.1, 6.0, 14.0])),
        symmetry: vec![(Axis::X, 0.0)],
        resolution: Resolution::Voxels(20_000),
        mg_levels: 2,
        ..DesignSpace::default()
    }
}

/// Done-when 2: the symmetry plane x = 0 lies on a node plane and the cell states (and owners'
/// kinds, initial densities) are mirror-identical; mirrored design cells share a variable.
#[test]
fn done_when_2_symmetry_plane_on_node_plane_and_mirror_identical() {
    let g = build_grid(&symmetric_space(false), 0.4, &ctx()).expect("grid");
    let p = g.symmetry[0];
    assert_eq!(p.axis, Axis::X);
    assert_eq!(g.frame.dims[0], 2 * p.node_plane);
    assert_eq!(g.frame.dims[0] % 2, 0);
    let x = g.frame.node_position([p.node_plane, 0, 0]).x;
    assert!(x.abs() < 1e-12, "node plane at x = {x}");
    // Bounds: the symmetric hull of the input box is covered.
    let b = g.frame.bounds();
    assert!(b.min.x <= -17.3 && b.max.x >= 17.3, "{b:?}");
    for e in 0..g.frame.elem_count() {
        let f = mirrored(&g, e, 0);
        assert_eq!(g.cells[e], g.cells[f], "cells {e} / {f}");
        assert_eq!(g.initial[e], g.initial[f]);
    }
    // Symmetric input: mirroring is a no-op up to tessellation noise, so no warning.
    assert!(
        !g.warnings.iter().any(|w| w.code == codes::ASYMMETRIC_SPACE),
        "{:?}",
        g.warnings
    );
    let (map, n) = g.variable_map();
    assert_eq!(2 * n, g.count(Cell::Design));
    for e in 0..g.frame.elem_count() {
        assert_eq!(map[e], map[mirrored(&g, e, 0)]);
        assert_eq!(map[e] == u32::MAX, g.cells[e] != Cell::Design);
    }
    eprintln!(
        "done-when 2: dims {:?}, h {:.4}, plane node {} at x = {x:e}, {n} variables",
        g.frame.dims, g.frame.h[0], p.node_plane
    );

    // Asymmetric preserves: still mirror-identical (the preserve is mirrored), with a warning.
    let g = build_grid(&symmetric_space(true), 0.4, &ctx()).expect("grid");
    for e in 0..g.frame.elem_count() {
        assert_eq!(g.cells[e], g.cells[mirrored(&g, e, 0)]);
    }
    assert!(g.warnings.iter().any(|w| w.code == codes::ASYMMETRIC_SPACE));
}

/// Three planes off the bounds' centre, with multigrid rounding: every plane on a node plane,
/// every dim a multiple of 2^(4−1) = 8 and even about its plane, states mirror-identical.
#[test]
fn three_symmetry_planes_with_multigrid_rounding() {
    let c = Point3::new(1.25, -2.5, 3.75);
    let space = DesignSpace {
        preserves: vec![body(sphere_mesh(c, 6.0, 16), 0.0, "Ball")],
        obstacles: vec![
            boxed(
                [c.x - 2.0, c.y - 2.0, c.z + 7.0],
                [c.x + 2.0, c.y + 2.0, c.z + 10.0],
                0.5,
                "Top",
            ),
            boxed(
                [c.x - 2.0, c.y - 2.0, c.z - 10.0],
                [c.x + 2.0, c.y + 2.0, c.z - 7.0],
                0.5,
                "Bottom",
            ),
        ],
        symmetry: vec![(Axis::Z, c.z), (Axis::X, c.x), (Axis::Y, c.y)],
        resolution: Resolution::Voxels(30_000),
        mg_levels: 4,
        ..DesignSpace::default()
    };
    let g = build_grid(&space, 0.5, &ctx()).expect("grid");
    assert_eq!(g.symmetry.len(), 3);
    assert_eq!(g.symmetry[0].axis, Axis::Z); // input order kept
    for p in &g.symmetry {
        let a = p.axis.index();
        assert_eq!(g.frame.dims[a], 2 * p.node_plane);
        assert_eq!(g.frame.dims[a] % 8, 0);
        let mut ijk = [0; 3];
        ijk[a] = p.node_plane;
        assert!((g.frame.node_position(ijk)[a] - c[a]).abs() < 1e-12);
        for e in 0..g.frame.elem_count() {
            assert_eq!(g.cells[e], g.cells[mirrored(&g, e, a)]);
        }
    }
    let (map, n) = g.variable_map();
    assert!(n * 8 >= g.count(Cell::Design) && n * 8 <= g.count(Cell::Design) + 8);
    for e in 0..g.frame.elem_count() {
        assert_eq!(map[e], map[g.representative(e)]);
    }
}

// ───────────────────────────── Done-when 3 ─────────────────────────────

/// Done-when 3: a 0.5 mm plate preserve at h = 1 gets at least one cell layer wherever it is
/// and a thin-preserve warning naming it, for plate positions all across a cell.
#[test]
fn done_when_3_thin_plate_keeps_a_layer_and_warns() {
    for z0 in [0.0, 0.1, 0.25, 0.37, 0.5, 0.63, 0.75, 0.9, 0.999] {
        let space = DesignSpace {
            preserves: vec![boxed(
                [-15.0, -15.0, z0],
                [15.0, 15.0, z0 + 0.5],
                0.0,
                "Plate",
            )],
            bounds: Some(bounds([-20.0, -20.0, -5.0], [20.0, 20.0, 5.0])),
            resolution: Resolution::Size(1.0),
            ..DesignSpace::default()
        };
        let g = build_grid(&space, 0.5, &ctx()).expect("grid");
        let [nx, ny, nz] = g.frame.dims;
        let mut layers = (u32::MAX, 0);
        for j in 0..ny {
            for i in 0..nx {
                let c = g.frame.elem_center_ijk([i, j, 0]);
                if c.x.abs() >= 15.0 || c.y.abs() >= 15.0 {
                    continue;
                }
                let n = (0..nz)
                    .filter(|&k| g.cells[g.frame.elem_index([i, j, k])] == Cell::Preserve)
                    .count() as u32;
                layers = (layers.0.min(n), layers.1.max(n));
            }
        }
        assert!(layers.0 >= 1 && layers.1 <= 2, "z0 {z0}: layers {layers:?}");
        assert!(
            has_warning(&g, codes::THIN_PRESERVE, "Plate"),
            "z0 {z0}: {:?}",
            g.warnings
        );
    }
    // A thick box and a sphere of r = 10 cells: no thin-preserve warning.
    let space = DesignSpace {
        preserves: vec![
            boxed([-10.3, -10.0, -10.0], [9.7, 10.0, 10.0], 0.0, "Block"),
            body(
                sphere_mesh(Point3::new(30.0, 0.0, 0.0), 10.0, 32),
                0.0,
                "Ball",
            ),
        ],
        resolution: Resolution::Size(1.0),
        ..DesignSpace::default()
    };
    let g = build_grid(&space, 0.5, &ctx()).expect("grid");
    assert!(
        !g.warnings.iter().any(|w| w.code == codes::THIN_PRESERVE),
        "{:?}",
        g.warnings
    );
}

// ───────────────────────────── Done-when 4 ─────────────────────────────

/// Done-when 4: an overlapping preserve/obstacle pair is `PreserveInObstacle` naming both
/// (other, disjoint bodies are not named); touching bodies are fine.
#[test]
fn done_when_4_preserve_in_obstacle_names_both() {
    let space = DesignSpace {
        preserves: vec![
            boxed([-30.0, -5.0, -5.0], [-20.0, 5.0, 5.0], 0.0, "Foot"),
            boxed([0.0, -5.0, -5.0], [10.0, 5.0, 5.0], 0.0, "Boss"),
        ],
        obstacles: vec![
            boxed([20.0, -5.0, -5.0], [30.0, 5.0, 5.0], 1.0, "Clearance"),
            body(
                sphere_mesh(Point3::new(9.0, 0.0, 0.0), 3.0, 16),
                0.5,
                "Bolt",
            ),
        ],
        resolution: Resolution::Size(1.0),
        ..DesignSpace::default()
    };
    match build_grid(&space, 0.5, &ctx()) {
        Err(TopoptError::PreserveInObstacle { preserve, obstacle }) => {
            assert_eq!((preserve.as_str(), obstacle.as_str()), ("Boss", "Bolt"));
            let msg = TopoptError::PreserveInObstacle { preserve, obstacle }.to_string();
            assert!(msg.contains("Boss") && msg.contains("Bolt"), "{msg}");
        }
        other => panic!("expected PreserveInObstacle, got {other:?}"),
    }
    // Face contact and an obstacle offset reaching into the preserve: not an error; the
    // preserve keeps its cells, the obstacle gets the rest of its region.
    // The cell centred at x = 0.5 is inside the obstacle and in the preserve's half-cell
    // dilation: Preserve, no error.
    let space = DesignSpace {
        preserves: vec![boxed([-10.0, -5.0, -5.0], [0.2, 5.0, 5.0], 0.0, "Boss")],
        obstacles: vec![boxed([0.2, -5.0, -5.0], [10.0, 5.0, 5.0], 1.0, "Bolt")],
        bounds: Some(bounds([-12.0, -7.0, -7.0], [12.0, 7.0, 7.0])),
        resolution: Resolution::Size(1.0),
        ..DesignSpace::default()
    };
    let g = build_grid(&space, 0.5, &ctx()).expect("touching bodies");
    let at = |x: f64| {
        let ijk = g.frame.elem_at(Point3::new(x, 0.5, 0.5)).expect("in grid");
        g.cells[g.frame.elem_index(ijk)]
    };
    assert_eq!(at(-0.5), Cell::Preserve);
    assert_eq!(at(0.5), Cell::Preserve);
    assert_eq!(at(1.5), Cell::Obstacle);
    assert_eq!(at(-11.5), Cell::Design);
}

// ───────────────────────────── Done-when 5 ─────────────────────────────

/// Done-when 5: with `build = (+Z, 55°)`, `hz / hx = tan 55°` within 1e-12; the multigrid
/// padding goes away from the build plate (top for +Z, bottom for −Z).
#[test]
fn done_when_5_additive_aspect() {
    let alpha = 55f64.to_radians();
    let b = bounds([-20.0, -10.0, 0.0], [20.0, 10.0, 30.0]);
    for (dir, plate_low) in [
        (AxisDir::PLUS_Z, true),
        (
            AxisDir {
                axis: Axis::Z,
                positive: false,
            },
            false,
        ),
    ] {
        let space = DesignSpace {
            preserves: vec![boxed([-15.0, -5.0, 0.0], [15.0, 5.0, 25.0], 0.0, "Part")],
            bounds: Some(b),
            resolution: Resolution::Voxels(50_000),
            build: Some((dir, alpha)),
            mg_levels: 3,
            ..DesignSpace::default()
        };
        let g = build_grid(&space, 0.5, &ctx()).expect("grid");
        let h = g.frame.h;
        let ratio = h[2] / h[0];
        assert!((ratio - alpha.tan()).abs() < 1e-12, "{ratio}");
        assert_eq!(h[0], h[1]);
        assert!(
            g.frame.dims.iter().all(|d| d % 4 == 0),
            "{:?}",
            g.frame.dims
        );
        let fb = g.frame.bounds();
        if plate_low {
            assert_eq!(fb.min.z, b.min.z);
        } else {
            assert!((fb.max.z - b.max.z).abs() < 1e-12);
        }
        eprintln!(
            "done-when 5 ({}): h {h:?}, hz/hx − tan 55° = {:.1e}, dims {:?}",
            dir.label(),
            ratio - alpha.tan(),
            g.frame.dims
        );
    }
}

// ───────────────────────────── Done-when 6 ─────────────────────────────

fn budget_space(ctx: &JobCtx) -> (DesignSpace, f64) {
    let mut m = benchmark_sphere(BenchSize::M1, 1);
    for p in &mut m.positions {
        *p *= 5.0;
    }
    assert_eq!(m.face_count(), 1_003_520);
    let t = Instant::now();
    let pres = SpaceBody::from_mesh(Arc::new(m), 0.0, "Budget", ctx).expect("body");
    let setup = t.elapsed().as_secs_f64();
    (
        DesignSpace {
            preserves: vec![pres],
            resolution: Resolution::Voxels(1_000_000),
            ..DesignSpace::default()
        },
        setup,
    )
}

/// Done-when 6: a 1 M-triangle preserve into 1 M voxels < 5 s, including the spatial index
/// and winding tree. Measured always in release builds of `AMG_STRICT_TIMING=1` runs, asserted
/// only then; the criterion bench is `benches/voxelize.rs` (`topopt/voxelize-1m`).
#[test]
fn done_when_6_budget_voxelize_1m() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the 1 M voxel budget");
        return;
    }
    let ctx = ctx();
    let (space, setup) = budget_space(&ctx);
    let mut best = f64::INFINITY;
    let mut g = None;
    for _ in 0..3 {
        let t = Instant::now();
        g = Some(build_grid(&space, 0.5, &ctx).expect("grid"));
        best = best.min(t.elapsed().as_secs_f64());
    }
    let g = g.unwrap();
    let n = g.frame.elem_count();
    eprintln!(
        "voxelize-1m: {n} voxels, {} preserve; index {setup:.3} s + grid {best:.3} s = {:.3} s",
        g.count(Cell::Preserve),
        setup + best
    );
    assert!((1_000_000..1_100_000).contains(&n), "{n}");
    assert!(setup + best < 5.0, "{:.3} s, budget 5 s", setup + best);
}

// ───────────────────────────── other behaviour ─────────────────────────────

/// Default bounds: preserves (with offsets), the starting shape and extra boxes, padded 10 %
/// of the largest side per side.
#[test]
fn default_bounds_cover_preserves_start_and_extra() {
    let space = DesignSpace {
        preserves: vec![boxed([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], 1.0, "P")],
        starting_shape: Some(boxed([0.0, 0.0, 0.0], [20.0, 5.0, 5.0], 0.0, "S")),
        extra_bounds: vec![bounds([0.0, -30.0, 0.0], [1.0, 1.0, 1.0])],
        resolution: Resolution::Size(2.0),
        ..DesignSpace::default()
    };
    let b = default_bounds(&space).expect("bounds");
    let raw = bounds([-1.0, -30.0, -1.0], [20.0, 11.0, 11.0]);
    let pad = 0.1 * 41.0;
    for a in 0..3 {
        assert!((b.min[a] - (raw.min[a] - pad)).abs() < 1e-12);
        assert!((b.max[a] - (raw.max[a] + pad)).abs() < 1e-12);
    }
    let g = build_grid(&space, 0.5, &ctx()).expect("grid");
    let fb = g.frame.bounds();
    assert!(fb.min.cmple(b.min).all() && fb.max.cmpge(b.max).all());
    assert_eq!(g.frame.h, [2.0; 3]);
    assert!(default_bounds(&DesignSpace::default()).is_none());
    assert!(matches!(
        build_grid(&DesignSpace::default(), 0.5, &ctx()),
        Err(TopoptError::EmptySpace(_))
    ));
}

/// A body whose SDF band is narrower than its threshold classifies like a wide one.
#[test]
fn narrow_band_is_widened() {
    let m = Arc::new(box_mesh(
        Point3::new(-5.1, -5.2, -5.3),
        Point3::new(5.4, 5.5, 5.6),
    ));
    let spatial = Arc::new(MeshSpatial::build(m, &BvhOpts::default(), &ctx()).expect("bvh"));
    let narrow = SpaceBody::new(Arc::new(MeshSdf::new(spatial.clone(), 0.01)), 1.5, "B");
    let wide = SpaceBody::new(Arc::new(MeshSdf::new(spatial, 10.0)), 1.5, "B");
    let space = |o: SpaceBody| DesignSpace {
        obstacles: vec![o],
        bounds: Some(bounds([-10.0; 3], [10.0; 3])),
        resolution: Resolution::Size(0.7),
        ..DesignSpace::default()
    };
    let a = build_grid(&space(narrow), 0.5, &ctx()).expect("narrow");
    let b = build_grid(&space(wide), 0.5, &ctx()).expect("wide");
    assert_eq!(a.cells, b.cells);
    assert!(a.count(Cell::Obstacle) > 0);
}

/// Starting shape: initial density 1 inside it; restricting makes the outside void.
#[test]
fn starting_shape_initial_and_restrict() {
    let mk = |restrict: bool| DesignSpace {
        preserves: vec![boxed([-2.0, -2.0, -2.0], [2.0, 2.0, 2.0], 0.0, "Core")],
        starting_shape: Some(boxed([-8.0, -8.0, -8.0], [8.0, 8.0, 8.0], 0.0, "Start")),
        restrict_to_starting_shape: restrict,
        bounds: Some(bounds([-12.0; 3], [12.0; 3])),
        resolution: Resolution::Size(1.0),
        ..DesignSpace::default()
    };
    for restrict in [false, true] {
        let g = build_grid(&mk(restrict), 0.25, &ctx()).expect("grid");
        for e in 0..g.frame.elem_count() {
            let c = g.frame.elem_center(e);
            let inside = c.abs().max_element() < 8.0;
            match g.cells[e] {
                Cell::Design => {
                    assert!(inside || !restrict);
                    assert_eq!(g.initial[e], if inside { 1.0 } else { 0.25 });
                }
                Cell::Void => assert!(restrict && !inside, "{c:?}"),
                Cell::Preserve => assert_eq!(g.initial[e], 1.0),
                Cell::Obstacle => unreachable!(),
            }
        }
    }
    let bad = DesignSpace {
        starting_shape: None,
        ..mk(true)
    };
    assert!(matches!(
        build_grid(&bad, 0.5, &ctx()),
        Err(TopoptError::Invalid(_))
    ));
}

/// Warnings: a preserve clipped by explicit bounds, a preserve with no voxel.
#[test]
fn clipped_and_empty_preserves_warn() {
    let space = DesignSpace {
        preserves: vec![
            boxed([-5.0, -5.0, -5.0], [20.0, 5.0, 5.0], 0.0, "Long"),
            body(sphere_mesh(Point3::new(0.5, 0.5, 0.5), 0.05, 4), 0.0, "Dot"),
        ],
        bounds: Some(bounds([-16.0; 3], [16.0; 3])),
        resolution: Resolution::Size(4.0),
        ..DesignSpace::default()
    };
    let g = build_grid(&space, 0.5, &ctx()).expect("grid");
    assert!(
        has_warning(&g, codes::PRESERVE_CLIPPED, "Long"),
        "{:?}",
        g.warnings
    );
    assert!(
        has_warning(&g, codes::PRESERVE_NO_CELLS, "Dot"),
        "{:?}",
        g.warnings
    );
    assert!(!has_warning(&g, codes::PRESERVE_CLIPPED, "Dot"));
}

/// Bad inputs are `Invalid`, never a panic.
#[test]
fn invalid_inputs() {
    let ok = || DesignSpace {
        preserves: vec![boxed([0.0; 3], [5.0; 3], 0.0, "P")],
        resolution: Resolution::Size(1.0),
        ..DesignSpace::default()
    };
    let cases: Vec<(DesignSpace, f64)> = vec![
        (ok(), 1.5),
        (ok(), f64::NAN),
        (
            DesignSpace {
                resolution: Resolution::Size(0.0),
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                symmetry: vec![(Axis::X, 2.5), (Axis::X, 2.0)],
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                symmetry: vec![(Axis::Y, 100.0)],
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                symmetry: vec![(Axis::Y, f64::NAN)],
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                mg_levels: 40,
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                resolution: Resolution::Size(0.01),
                ..ok()
            },
            0.5,
        ),
        (
            DesignSpace {
                obstacles: vec![boxed([0.0; 3], [1.0; 3], -1.0, "O")],
                ..ok()
            },
            0.5,
        ),
    ];
    for (i, (s, f)) in cases.iter().enumerate() {
        assert!(
            matches!(build_grid(s, *f, &ctx()), Err(TopoptError::Invalid(_))),
            "case {i}"
        );
    }
    // A build angle with tan ≤ 0 is an angle error.
    let s = DesignSpace {
        build: Some((AxisDir::PLUS_Z, -0.2)),
        ..ok()
    };
    assert!(matches!(
        build_grid(&s, 0.5, &ctx()),
        Err(TopoptError::AngleRange(_))
    ));
}

/// The grid is bit-identical for 1, 4 and 16 threads.
#[test]
fn deterministic_across_thread_counts() {
    let space = symmetric_space(false);
    let run = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .expect("pool")
            .install(|| build_grid(&space, 0.4, &ctx()).expect("grid"))
    };
    let a = run(1);
    for t in [4, 16] {
        let b = run(t);
        assert_eq!(a.frame, b.frame);
        assert_eq!(a.cells, b.cells);
        assert_eq!(a.owner, b.owner);
        assert_eq!(a.initial, b.initial);
    }
}

/// A cancelled context returns `Cancelled`.
#[test]
fn cancel_returns_cancelled() {
    let token = CancelToken::new();
    token.cancel();
    let c = JobCtx::with_token(token);
    assert!(matches!(
        build_grid(&symmetric_space(false), 0.5, &c),
        Err(TopoptError::Cancelled)
    ));
}

/// `plan_aligned` without symmetry or levels matches `plan`'s cell size and covers the bounds.
#[test]
fn plan_aligned_matches_plan() {
    let b = bounds([-3.0, 1.0, 2.0], [40.0, 21.0, 12.5]);
    let p = GridFrame::plan(&b, Resolution::Voxels(40_000), None).expect("plan");
    let (a, planes) =
        GridFrame::plan_aligned(&b, Resolution::Voxels(40_000), None, &[], 1).expect("aligned");
    assert!(planes.is_empty());
    assert_eq!(a.h, p.h);
    assert_eq!(a.origin, b.min);
    let fb = a.bounds();
    assert!(fb.max.cmpge(b.max - Vec3::splat(1e-9)).all());
    for d in 0..3 {
        assert!(a.dims[d] <= p.dims[d]);
    }
}
