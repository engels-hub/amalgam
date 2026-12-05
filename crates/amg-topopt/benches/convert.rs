//! GEN-07 budget (S14 Performance targets): a 1 M-voxel outcome → mesh < 20 s. Run with
//! `cargo bench -p amg-topopt --bench convert`.
//!
//! - `topopt/convert-1m`: `outcome_sdf` + `outcome_mesh` (default options: smoothing 0.5,
//!   cell h/2, decimation to h/4) of a synthetic 200×100×50-voxel outcome (h = 1 mm): a truss
//!   of round members between a wall pad and a tip pad (exact box preserves) with a cylindrical
//!   obstacle across the middle, densities ramping across one voxel (the same generator as the
//!   golden in `tests/convert.rs`, at the budget size).
//! - `topopt/convert-1m-sdf`: the `outcome_sdf` part alone (resample, redistance, smooth,
//!   grid, graph).
//! - `topopt/convert-1m-additive` (GEN-21): the same outcome converted as from an additive study
//!   (+Z, 45°): support carve, redistance, overhang-aware decimation. Same < 20 s budget.
//! - `topopt/convert-1m-additive-55` (GEN-22): the generator on layered 55° voxels
//!   (`h_z = h tan 55°`, 200×100×50), converted as from a +Z 55° study: sheared resampling,
//!   exact redistance and carve; at this size the default cell is h/2 (`LAYERED_MAX_SAMPLES`).
//! - `topopt/convert-200k-additive-55` (GEN-22): the same at 100×50×40 voxels, the largest
//!   kind of layered outcome that still gets the finest default cell (h/4).

#![allow(
    clippy::expect_used,
    clippy::cast_possible_truncation,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_core::{Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use amg_topopt::convert::{ConvertOpts, outcome_mesh, outcome_sdf, outcome_sdf_with_report};
use amg_topopt::grid::{Cell, GridFrame, SpaceBody};
use amg_topopt::opt::{Manufacturing, Outcome, OutcomeMetrics, OutcomeStatus};
use criterion::{Criterion, criterion_group, criterion_main};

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

/// A synthetic outcome on `dims` voxels of size `h`: a truss of round members between a wall
/// pad and a tip pad, with a cylindrical obstacle across the middle (fixed cells classified
/// analytically like `build_grid`: preserve `d ≤ h/2`, obstacle `d ≤ offset`). Densities
/// ramp from 1 to 0 across one voxel at the member surface.
fn truss(dims: [u32; 3], hs: [f64; 3]) -> (Outcome, Vec<SpaceBody>, Vec<SpaceBody>) {
    let h = hs[0].min(hs[1]).min(hs[2]);
    let l = Vec3::new(
        f64::from(dims[0]) * hs[0],
        f64::from(dims[1]) * hs[1],
        f64::from(dims[2]) * hs[2],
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
        h: hs,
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

fn bench(c: &mut Criterion) {
    let (o, p, ob) = truss([200, 100, 50], [1.0; 3]);
    let opts = ConvertOpts::default();
    // One timed run with the split, for the record.
    let t0 = Instant::now();
    let g = outcome_sdf(&o, &p, &ob, &opts, &ctx()).expect("sdf");
    let t_sdf = t0.elapsed().as_secs_f64();
    let (m, rep) = outcome_mesh(&g, &p, &opts, None, &ctx()).expect("mesh");
    let t_all = t0.elapsed().as_secs_f64();
    eprintln!(
        "convert-1m: {} voxels, sdf {t_sdf:.2} s, mesh {:.2} s (decimation {:.2} s), total \
         {t_all:.2} s, {} triangles ({} before decimation), {} self-intersections",
        o.frame.elem_count(),
        t_all - t_sdf,
        rep.decimation_seconds,
        m.tris.len(),
        rep.faces_before_decimation,
        rep.self_intersections
    );
    let mut grp = c.benchmark_group("topopt");
    grp.sample_size(10);
    grp.bench_function("convert-1m", |b| {
        b.iter(|| {
            let g = outcome_sdf(black_box(&o), &p, &ob, &opts, &ctx()).expect("sdf");
            outcome_mesh(&g, &p, &opts, None, &ctx()).expect("mesh")
        })
    });
    grp.bench_function("convert-1m-sdf", |b| {
        b.iter(|| outcome_sdf(black_box(&o), &p, &ob, &opts, &ctx()).expect("sdf"))
    });
    // GEN-21: the same outcome as from an additive study (+Z, 45°): support carve and
    // overhang-aware decimation. The truss is not designed for +Z (round members across the
    // build direction), so the carve would remove ≈ 41 % and is undone: the worst case (carve,
    // redistance and the plain field's overhangs limiting the decimation).
    let add = ConvertOpts::default().for_method(&Manufacturing::additive_default());
    let t0 = Instant::now();
    let (g, carve) = outcome_sdf_with_report(&o, &p, &ob, &add, &ctx()).expect("sdf");
    let t_sdf = t0.elapsed().as_secs_f64();
    let (m, rep) = outcome_mesh(&g, &p, &add, None, &ctx()).expect("mesh");
    eprintln!(
        "convert-1m-additive: sdf {t_sdf:.2} s, total {:.2} s (decimation {:.2} s), {} \
         triangles, {} self-intersections; carve {carve:?}",
        t0.elapsed().as_secs_f64(),
        rep.decimation_seconds,
        m.tris.len(),
        rep.self_intersections
    );
    grp.bench_function("convert-1m-additive", |b| {
        b.iter(|| {
            let g = outcome_sdf(black_box(&o), &p, &ob, &add, &ctx()).expect("sdf");
            outcome_mesh(&g, &p, &add, None, &ctx()).expect("mesh")
        })
    });
    // GEN-22: layered 55° voxels, as from a +Z 55° study.
    let add55 = ConvertOpts::default().for_method(&Manufacturing::Additive {
        build: amg_topopt::AxisDir::PLUS_Z,
        overhang: 55f64.to_radians(),
        min_thickness: 2.0,
    });
    let hs = [1.0, 1.0, 55f64.to_radians().tan()];
    for (name, dims) in [
        ("convert-1m-additive-55", [200, 100, 50]),
        ("convert-200k-additive-55", [100, 50, 40]),
    ] {
        let (o, p, ob) = truss(dims, hs);
        let t0 = Instant::now();
        let (g, carve) = outcome_sdf_with_report(&o, &p, &ob, &add55, &ctx()).expect("sdf");
        let t_sdf = t0.elapsed().as_secs_f64();
        let (m, rep) = outcome_mesh(&g, &p, &add55, None, &ctx()).expect("mesh");
        eprintln!(
            "{name}: {} voxels, cell {:.3} mm, sdf {t_sdf:.2} s, total {:.2} s (decimation \
             {:.2} s), {} triangles, {} self-intersections; carve {carve:?}",
            o.frame.elem_count(),
            add55.cell_for(&o.frame),
            t0.elapsed().as_secs_f64(),
            rep.decimation_seconds,
            m.tris.len(),
            rep.self_intersections
        );
        grp.bench_function(name, |b| {
            b.iter(|| {
                let g = outcome_sdf(black_box(&o), &p, &ob, &add55, &ctx()).expect("sdf");
                outcome_mesh(&g, &p, &add55, None, &ctx()).expect("mesh")
            })
        });
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
