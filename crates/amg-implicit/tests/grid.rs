//! IMP-12: sampled grids (`SampledGrid`: bake, `from_dense`, trilinear value + interval), the
//! `Grid` node on the CPU and the GPU, and baked mesh SDFs for GPU use (S08 Done-when).
//! GPU tests carry `gpu` in their name; without an adapter they skip, and under
//! `AMG_REQUIRE_GPU=1` they fail instead.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_compute::f16;
use amg_core::{Aabb3, Point3, Quat, Transform, Vec3};
use amg_implicit::{
    Backend, GpuEvaluator, GraphBuilder, GridKind, ImplicitError, MeshOpts, MeshSdf, Node,
    Primitive, Ramp, RampCurve, SampledGrid, Scalar, SdfGraph, Similarity, sample, to_mesh,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::synth::{Shape, SynthSpec, generate};
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, quick_stats, read_mesh};
use amg_mesh::iso::ScalarField;
use amg_mesh::{AnalyzeOpts, BoolOp, IndexedMesh, analyze};
use amg_testkit::TriSoup;
use common::{Rng, near_surface, spatial};
use proptest::prelude::*;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1")
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

/// The device, or `None` (skip) without an adapter.
fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    eprintln!("adapter: {} ({:?})", gpu.info().name, gpu.info().backend);
    Some(gpu)
}

fn synth(shape: Shape) -> IndexedMesh {
    generate(&SynthSpec {
        shape,
        defects: vec![],
        seed: 1,
    })
    .mesh
}

/// Closed, outward test meshes of different character (the IMP-03 set).
fn closed_meshes() -> Vec<(&'static str, IndexedMesh)> {
    vec![
        (
            "icosphere",
            synth(Shape::Icosphere {
                frequency: 16,
                radius: 10.0,
            }),
        ),
        (
            "displaced_sphere",
            synth(Shape::DisplacedSphere {
                frequency: 16,
                radius: 10.0,
                amplitude: 0.06,
            }),
        ),
        (
            "torus",
            synth(Shape::Torus {
                major_segments: 40,
                minor_segments: 20,
                major: 10.0,
                minor: 3.0,
            }),
        ),
        (
            "torus_knot",
            synth(Shape::TorusKnot {
                segments: 240,
                sides: 12,
            }),
        ),
        (
            "box_with_holes",
            synth(Shape::BoxWithHoles {
                cells: 16,
                holes_per_side: 4,
                size: 40.0,
            }),
        ),
    ]
}

fn torus_mesh() -> IndexedMesh {
    synth(Shape::Torus {
        major_segments: 48,
        minor_segments: 24,
        major: 10.0,
        minor: 3.0,
    })
}

fn grown(b: Aabb3, by: f64) -> Aabb3 {
    Aabb3::new(b.min - Vec3::splat(by), b.max + Vec3::splat(by))
}

/// A mesh SDF with `band` and its bake at `h` (box = mesh bounds + band + one cell).
fn baked(m: IndexedMesh, h: f64, band: f64) -> (Arc<MeshSdf>, SampledGrid) {
    let sdf = Arc::new(MeshSdf::new(spatial(m), band));
    let b = grown(sdf.spatial().mesh().aabb(), band + h);
    let g = SampledGrid::bake_mesh(&sdf, b, h, band, &ctx()).expect("bake");
    (sdf, g)
}

/// The baked torus grid shared by several tests (h 0.5 mm, band 2 mm).
fn torus_grid() -> Arc<SampledGrid> {
    static G: OnceLock<Arc<SampledGrid>> = OnceLock::new();
    G.get_or_init(|| Arc::new(baked(torus_mesh(), 0.5, 2.0).1))
        .clone()
}

fn sphere_values(dims: [u32; 3], origin: Point3, h: f64, c: Point3, r: f64) -> Vec<f32> {
    let mut v = Vec::new();
    for k in 0..dims[2] {
        for j in 0..dims[1] {
            for i in 0..dims[0] {
                let p = origin + Vec3::new(f64::from(i), f64::from(j), f64::from(k)) * h;
                v.push(((p - c).length() - r) as f32);
            }
        }
    }
    v
}

/// A dense distance grid of a sphere (radius 8 mm at the origin), h 0.5 mm.
fn sphere_grid() -> Arc<SampledGrid> {
    static G: OnceLock<Arc<SampledGrid>> = OnceLock::new();
    G.get_or_init(|| {
        let o = Point3::splat(-10.0);
        let dims = [41, 41, 41];
        let v = sphere_values(dims, o, 0.5, Point3::ZERO, 8.0);
        Arc::new(SampledGrid::from_dense(o, 0.5, dims, &v, GridKind::Distance).expect("dense"))
    })
    .clone()
}

/// A dense scalar grid of smooth plus random values (a stand-in for an FEA field).
fn scalar_grid(seed: u64, dims: [u32; 3], h: f64) -> SampledGrid {
    let mut rng = Rng(seed);
    let n = dims.iter().map(|&d| d as usize).product::<usize>();
    let v: Vec<f32> = (0..n)
        .map(|i| {
            let x = (i % dims[0] as usize) as f64;
            (10.0 * (0.3 * x).sin() + rng.range(-3.0, 3.0)) as f32
        })
        .collect();
    SampledGrid::from_dense(Point3::new(-3.0, 1.0, 2.0), h, dims, &v, GridKind::Scalar)
        .expect("dense")
}

fn single(n: Node) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let id = b.add(n).expect("node");
    b.finish(id).expect("bounded")
}

// ── Done-when 1 (amended 2026-12-02): a baked mesh SDF vs the exact field ─────────────
//
// Corner samples + trilinear cannot hold every point within 0.5 h: for a 1-Lipschitz field the
// interpolation error reaches 0.5 h on a ridge, 0.71 h on a tube axis and 0.87 h (√3/2) at a
// point of the medial axis, and features thinner than a cell are lost. The amended criterion
// (coordinator, 2026-12-02): the bake is exact at its samples (f16), every band point is within
// √3/2 h, ≥ 99.9 % of band points are within 0.5 h, and the error at the surface (|d| ≤ 1 h)
// is reported (≤ 0.5 h asserted on the smooth synthetic shapes; the corpus worst is measured).

/// Bake accuracy over the band points of one or more models.
#[derive(Default)]
struct Accuracy {
    points: usize,
    over_half: usize,
    worst: f64,
    /// Worst over points with `|d| < h`.
    worst_near: f64,
    near: usize,
    near_over_half: usize,
    /// Worst `|grid − exact|` at the sample points, in h.
    worst_sample: f64,
}

impl Accuracy {
    fn add(&mut self, o: &Accuracy) {
        self.points += o.points;
        self.over_half += o.over_half;
        self.worst = self.worst.max(o.worst);
        self.worst_near = self.worst_near.max(o.worst_near);
        self.near += o.near;
        self.near_over_half += o.near_over_half;
        self.worst_sample = self.worst_sample.max(o.worst_sample);
    }

    fn report(&self, what: &str) {
        eprintln!(
            "{what}: {} band points, worst |Δ| = {:.3} h, {} ({:.4} %) over 0.5 h; \
             surface (|d| < h): {} points, worst {:.3} h, {} over 0.5 h; \
             at samples: worst {:.2e} h",
            self.points,
            self.worst,
            self.over_half,
            100.0 * self.over_half as f64 / self.points.max(1) as f64,
            self.near,
            self.worst_near,
            self.near_over_half,
            self.worst_sample
        );
    }

    /// Per model: exact at the samples, within √3/2 h everywhere in the band.
    fn assert_bounded(&self, what: &str) {
        assert!(
            self.worst_sample <= 2e-3,
            "{what}: samples off by {} h",
            self.worst_sample
        );
        assert!(
            self.worst <= 0.75f64.sqrt(),
            "{what}: {} h beyond √3/2 h",
            self.worst
        );
    }

    /// The amended Done-when 1 over a whole set: bounded, and ≥ 99.9 % of the band points
    /// within 0.5 h.
    fn assert_amended(&self, what: &str) {
        self.assert_bounded(what);
        assert!(
            self.over_half as f64 <= 1e-3 * self.points as f64,
            "{what}: {} of {} points over 0.5 h",
            self.over_half,
            self.points
        );
    }
}

/// Bake `m` at `h = diag / cells_across` (band 4 h) and compare with the exact mesh SDF at
/// points near the surface and uniform in the box (only those within the band), and at
/// sample points of the grid.
fn check_bake(name: &str, m: IndexedMesh, cells_across: f64, seed: u64) -> Accuracy {
    let diag = m.aabb().size().length();
    let h = diag / cells_across;
    let band = 4.0 * h;
    let (sdf, g) = baked(m, h, band);
    let mesh = sdf.spatial().mesh().clone();
    let mut rng = Rng(seed);
    let mut pts: Vec<Point3> = (0..10_000)
        .map(|_| near_surface(&mesh, &mut rng, band))
        .collect();
    let b = g.bounds();
    pts.extend((0..2_000).map(|_| rng.in_box(&b)));
    // Grid sample points nearest to the first 2000 points.
    let samples: Vec<Point3> = pts[..2000]
        .iter()
        .map(|p| g.origin() + ((*p - g.origin()) / h).round() * h)
        .filter(|s| s.cmpge(b.min).all() && s.cmple(b.max).all())
        .collect();
    let mut exact = vec![0.0; pts.len()];
    sdf.values(&pts, &mut exact);
    let mut at = vec![0.0; samples.len()];
    sdf.values(&samples, &mut at);
    let mut a = Accuracy::default();
    for (s, e) in samples.iter().zip(&at) {
        a.worst_sample = a.worst_sample.max((g.value(*s) - e).abs() / h);
    }
    for (p, e) in pts.iter().zip(&exact) {
        if e.abs() >= band {
            continue;
        }
        let r = (g.value(*p) - e).abs() / h;
        a.points += 1;
        a.worst = a.worst.max(r);
        a.over_half += usize::from(r > 0.5);
        if e.abs() < h {
            a.near += 1;
            a.worst_near = a.worst_near.max(r);
            a.near_over_half += usize::from(r > 0.5);
        }
    }
    eprintln!(
        "{name}: {} faces, h {h:.4} mm, {} bricks: worst {:.3} h ({} over 0.5 h), \
         surface worst {:.3} h, samples {:.1e} h",
        mesh.face_count(),
        g.brick_count(),
        a.worst,
        a.over_half,
        a.worst_near,
        a.worst_sample
    );
    a
}

#[test]
fn baked_synthetic_mesh_sdfs_meet_the_accuracy_bound() {
    let mut all = Accuracy::default();
    for (i, (name, m)) in closed_meshes().into_iter().enumerate() {
        for cells in [64.0, 160.0] {
            let a = check_bake(name, m.clone(), cells, 10 + i as u64);
            if name != "torus_knot" {
                // Smooth solids thicker than 2 h: within half a cell everywhere.
                assert!(a.worst <= 0.5, "{name} at diag/{cells}: {} h", a.worst);
            }
            assert!(
                a.worst_near <= 0.5,
                "{name} at diag/{cells}: surface {} h",
                a.worst_near
            );
            all.add(&a);
        }
    }
    all.report("synthetic");
    all.assert_amended("synthetic");
}

/// Committed corpus models above this size are skipped (debug-profile run time).
const CORPUS_MAX_FACES: usize = 120_000;

#[test]
fn baked_corpus_mesh_sdfs_meet_the_accuracy_bound() {
    let manifest = Manifest::load().expect("corpus.toml");
    let root = corpus_root();
    let (mut checked, mut skipped) = (0usize, 0usize);
    let mut all = Accuracy::default();
    for (i, e) in manifest.meshes.iter().enumerate() {
        let path = match e.locate(&root) {
            FileStatus::Ready(p) => p,
            FileStatus::LfsPointer(p) => {
                assert!(
                    !require_testdata(),
                    "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                    p.display()
                );
                skipped += 1;
                continue;
            }
            FileStatus::NotFetched(_) | FileStatus::Missing(_) => continue,
        };
        if e.faces > CORPUS_MAX_FACES {
            skipped += 1;
            continue;
        }
        let m = read_mesh(&path).expect("read");
        let q = quick_stats(&m);
        if q.boundary_edges != 0 || q.non_manifold_edges != 0 || q.inconsistent_edges != 0 {
            skipped += 1;
            continue;
        }
        let a = check_bake(&e.id, m, 128.0, 500 + i as u64);
        a.assert_bounded(&e.id);
        all.add(&a);
        checked += 1;
    }
    eprintln!(
        "corpus: {checked} watertight models baked at diag/128 (band 4 h); {skipped} skipped \
         (open, LFS or > {CORPUS_MAX_FACES} faces)"
    );
    all.report("corpus");
    if checked == 0 {
        assert!(!require_testdata(), "no corpus model was available");
        eprintln!("SKIP: no corpus file is available (git lfs pull)");
    } else {
        all.assert_amended("corpus");
    }
}

/// The mesh fast path stores the same values as the generic bake of the same `MeshSdf`.
#[test]
fn mesh_bake_equals_the_generic_bake() {
    for (name, m) in closed_meshes() {
        let diag = m.aabb().size().length();
        let h = diag / 96.0;
        let band = 3.0 * h;
        let (sdf, fast) = baked(m, h, band);
        let b = grown(sdf.spatial().mesh().aabb(), band + h);
        let slow = SampledGrid::bake(&*sdf, b, h, band, GridKind::Distance, &ctx()).expect("bake");
        assert_eq!(fast.brick_count(), slow.brick_count(), "{name}");
        assert_eq!(fast.content_hash(), slow.content_hash(), "{name}");
    }
}

#[test]
fn bake_is_identical_across_thread_counts() {
    let sdf = MeshSdf::new(spatial(torus_mesh()), 1.5);
    let b = grown(sdf.spatial().mesh().aabb(), 2.0);
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .expect("pool");
        pool.install(|| {
            let a = SampledGrid::bake_mesh(&sdf, b, 0.3, 1.5, &ctx()).expect("bake");
            let c = SampledGrid::bake(&sdf, b, 0.6, 1.5, GridKind::Distance, &ctx()).expect("b");
            let s = SampledGrid::bake(&sdf, b, 1.0, 0.0, GridKind::Scalar, &ctx()).expect("s");
            [a.content_hash(), c.content_hash(), s.content_hash()]
        })
    };
    let one = run(1);
    for t in [4, 16] {
        assert_eq!(run(t), one, "{t} threads");
    }
}

#[test]
fn bake_cancels_and_rejects_bad_input() {
    let sdf = MeshSdf::new(spatial(torus_mesh()), 1.5);
    let b = grown(sdf.spatial().mesh().aabb(), 2.0);
    let token = CancelToken::new();
    token.cancel();
    let cx = JobCtx::with_token(token);
    assert!(matches!(
        SampledGrid::bake_mesh(&sdf, b, 0.3, 1.5, &cx),
        Err(ImplicitError::Cancelled(_))
    ));
    assert!(matches!(
        SampledGrid::bake(&sdf, b, 0.3, 1.5, GridKind::Scalar, &cx),
        Err(ImplicitError::Cancelled(_))
    ));
    for (h, band) in [(0.0, 1.0), (f64::NAN, 1.0), (0.3, -1.0), (0.3, f64::NAN)] {
        assert!(
            matches!(
                SampledGrid::bake_mesh(&sdf, b, h, band, &ctx()),
                Err(ImplicitError::InvalidValue { .. })
            ),
            "h {h} band {band}"
        );
    }
    let empty = Aabb3 {
        min: Point3::splat(1.0),
        max: Point3::splat(-1.0),
    };
    assert!(SampledGrid::bake(&sdf, empty, 0.3, 1.0, GridKind::Distance, &ctx()).is_err());
}

/// The bake prunes: bricks only near the surface, fills with the right sign elsewhere.
#[test]
fn baked_grid_prunes_far_bricks_with_the_right_sign() {
    let g = torus_grid();
    let total = g
        .cells()
        .iter()
        .map(|c| (*c as usize).div_ceil(8))
        .product::<usize>();
    eprintln!(
        "torus h 0.5 band 2: {} of {total} bricks stored",
        g.brick_count()
    );
    assert!(g.brick_count() < total);
    assert!((g.band() - 2.0).abs() < 1e-12);
    // Tube centre (inside, far from the surface) and the hole centre (outside).
    assert!((g.value(Point3::new(10.0, 0.0, 0.0)) + 2.0).abs() < 1e-3);
    assert!((g.value(Point3::ZERO) - 2.0).abs() < 1e-3);
    // Outside the box the value keeps growing.
    let far = Point3::new(100.0, 0.0, 0.0);
    assert!(g.value(far) >= 80.0);
}

// ── from_dense ─────────────────────────────────────────────────────────────────────────

#[test]
fn from_dense_reproduces_samples_and_linear_fields() {
    // Scalar: samples within half an f16 step of the normalised range.
    let dims = [13, 7, 21];
    let g = scalar_grid(3, dims, 0.7);
    let r = g.range();
    let half = 0.5 * (r.hi - r.lo);
    let mut rng = Rng(3);
    let o = g.origin();
    for k in 0..dims[2] {
        for j in 0..dims[1] {
            for i in 0..dims[0] {
                let x = f64::from(i);
                let want = 10.0 * (0.3 * x).sin() + rng.range(-3.0, 3.0);
                let p = o + Vec3::new(f64::from(i), f64::from(j), f64::from(k)) * 0.7;
                let v = g.value(p);
                assert!(
                    (v - f64::from(want as f32)).abs() <= half * 2f64.powi(-11) + 1e-6,
                    "{i} {j} {k}: {v} vs {want}"
                );
            }
        }
    }
    assert_eq!(g.kind(), GridKind::Scalar);
    assert_eq!(g.cells(), [12, 6, 20]);

    // A linear field is reproduced everywhere inside (trilinear is exact for it).
    let dims = [9, 10, 11];
    let f = |p: Point3| 0.5 + 0.25 * p.x - 0.125 * p.y + 0.0625 * p.z;
    let mut v = Vec::new();
    for k in 0..dims[2] {
        for j in 0..dims[1] {
            for i in 0..dims[0] {
                v.push(f(Point3::new(f64::from(i), f64::from(j), f64::from(k))) as f32);
            }
        }
    }
    let g = SampledGrid::from_dense(Point3::ZERO, 1.0, dims, &v, GridKind::Scalar).expect("g");
    let half = 0.5 * (g.range().hi - g.range().lo);
    let mut rng = Rng(9);
    for _ in 0..2000 {
        let p = rng.in_box(&g.bounds());
        assert!(
            (g.value(p) - f(p)).abs() <= 2.0 * half * 2f64.powi(-11),
            "{p:?}"
        );
    }
    // Outside the box a scalar grid repeats its boundary value.
    assert_eq!(
        g.value(Point3::new(-5.0, 4.0, 4.0)),
        g.value(Point3::new(0.0, 4.0, 4.0))
    );

    // Distance: the sphere's samples are exact up to f16 (d / h), the grid is bounded.
    let s = sphere_grid();
    assert_eq!(s.kind(), GridKind::Distance);
    for p in [
        Point3::ZERO,
        Point3::new(8.0, 0.0, 0.0),
        Point3::new(3.0, -4.5, 6.0),
    ] {
        let e = p.length() - 8.0;
        assert!(
            (s.value(p) - e).abs() <= 0.5 * 2f64.powi(-10) * (e.abs() / 0.5 + 1.0),
            "{p:?}"
        );
    }
    let gb = single(Node::Grid(s.clone())).bounds();
    assert!(
        gb.min.x >= -10.0 - 1e-6 && gb.max.x <= 10.0 + 1e-6,
        "{gb:?}"
    );
    assert!(gb.min.x <= -8.0 && gb.max.x >= 8.0, "{gb:?}");
}

#[test]
fn from_dense_rejects_bad_input() {
    let ok = vec![0.0f32; 8];
    let o = Point3::ZERO;
    let bad = |r: Result<SampledGrid, ImplicitError>| {
        assert!(
            matches!(r, Err(ImplicitError::InvalidValue { .. })),
            "{r:?}"
        );
    };
    bad(SampledGrid::from_dense(
        o,
        1.0,
        [2, 2, 1],
        &ok[..4],
        GridKind::Scalar,
    ));
    bad(SampledGrid::from_dense(
        o,
        1.0,
        [2, 2, 2],
        &ok[..7],
        GridKind::Scalar,
    ));
    bad(SampledGrid::from_dense(
        o,
        0.0,
        [2, 2, 2],
        &ok,
        GridKind::Scalar,
    ));
    bad(SampledGrid::from_dense(
        o,
        -1.0,
        [2, 2, 2],
        &ok,
        GridKind::Distance,
    ));
    bad(SampledGrid::from_dense(
        Point3::NAN,
        1.0,
        [2, 2, 2],
        &ok,
        GridKind::Distance,
    ));
    let mut nan = ok.clone();
    nan[3] = f32::NAN;
    bad(SampledGrid::from_dense(
        o,
        1.0,
        [2, 2, 2],
        &nan,
        GridKind::Scalar,
    ));
    nan[3] = f32::INFINITY;
    bad(SampledGrid::from_dense(
        o,
        1.0,
        [2, 2, 2],
        &nan,
        GridKind::Distance,
    ));
    // A constant scalar grid is fine (Lipschitz 0).
    let c = SampledGrid::from_dense(o, 1.0, [2, 2, 2], &[2.5; 8], GridKind::Scalar).expect("c");
    assert_eq!(c.value(Point3::splat(0.3)), 2.5);
    assert_eq!(c.lipschitz(), 0.0);
}

// ── Done-when 2: interval evaluation is conservative ───────────────────────────────────

/// The grids of the property tests: dense scalar noise, a dense sphere distance, the baked
/// torus mesh SDF.
fn test_grids() -> Vec<Arc<SampledGrid>> {
    vec![
        Arc::new(scalar_grid(1, [17, 9, 12], 0.4)),
        Arc::new(scalar_grid(2, [3, 2, 40], 1.3)),
        sphere_grid(),
        torus_grid(),
    ]
}

/// 8 corners, the centre and 12 random points of `b`.
fn box_points(b: &Aabb3, rng: &mut Rng) -> Vec<Point3> {
    let mut v: Vec<Point3> = (0..8)
        .map(|c| {
            Point3::new(
                if c & 1 == 0 { b.min.x } else { b.max.x },
                if c & 2 == 0 { b.min.y } else { b.max.y },
                if c & 4 == 0 { b.min.z } else { b.max.z },
            )
        })
        .collect();
    v.push(b.center());
    v.extend((0..12).map(|_| rng.in_box(b)));
    v
}

fn random_box(rng: &mut Rng, around: &Aabb3) -> Aabb3 {
    let region = grown(*around, 0.3 * around.size().max_element());
    let c = rng.in_box(&region);
    let s = around.size().max_element() * 10f64.powf(rng.range(-4.0, -0.2));
    let half = Vec3::new(
        rng.range(0.1, 1.0),
        rng.range(0.1, 1.0),
        rng.range(0.1, 1.0),
    ) * s;
    Aabb3::new(c - half, c + half)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(400))]
    #[test]
    fn prop_grid_interval_is_conservative(which in 0usize..4, seed in any::<u64>()) {
        let g = &test_grids()[which];
        let mut rng = Rng(seed);
        for _ in 0..25 {
            let b = random_box(&mut rng, &g.bounds());
            let iv = g.interval(&b);
            for p in box_points(&b, &mut rng) {
                let v = g.value(p);
                prop_assert!(iv.lo <= v && v <= iv.hi, "grid {which} box {b:?}: {v} not in {iv:?}");
            }
        }
    }
}

/// Deterministic re-run with counts, plus graphs holding grid nodes (placed, combined, as a
/// field driver): every sampled value lies in the box's interval.
#[test]
fn grid_intervals_are_conservative_in_graphs_too() {
    let mut n = 0usize;
    for (gi, g) in test_grids().iter().enumerate() {
        let mut rng = Rng(77 + gi as u64);
        for _ in 0..2000 {
            let b = random_box(&mut rng, &g.bounds());
            let iv = g.interval(&b);
            for p in box_points(&b, &mut rng) {
                let v = g.value(p);
                assert!(iv.lo <= v && v <= iv.hi, "grid {gi}: {v} not in {iv:?}");
                n += 1;
            }
        }
    }
    for (gi, g) in grid_graphs().iter().enumerate() {
        let mut rng = Rng(300 + gi as u64);
        for _ in 0..1000 {
            let b = random_box(&mut rng, &g.bounds());
            let iv = g.eval_interval(&b);
            for p in box_points(&b, &mut rng) {
                let v = g.eval(p);
                assert!(iv.lo <= v && v <= iv.hi, "graph {gi}: {v} not in {iv:?}");
                n += 1;
            }
        }
    }
    eprintln!("{n} values, all inside their intervals");
}

/// A named field with its Lipschitz bound and box.
type Field = (String, Box<dyn Fn(Point3) -> f64>, f64, Aabb3);

/// Finite differences never exceed the data-derived Lipschitz bound (inside and outside the
/// box), on the grids and on graphs holding them.
#[test]
fn no_grid_exceeds_its_lipschitz_bound() {
    let mut worst = 0.0f64;
    let fields: Vec<Field> = test_grids()
        .into_iter()
        .enumerate()
        .map(|(i, g)| {
            let (l, b) = (g.lipschitz(), g.bounds());
            let f: Box<dyn Fn(Point3) -> f64> = Box::new(move |p| g.value(p));
            (format!("grid {i}"), f, l, b)
        })
        .chain(grid_graphs().into_iter().enumerate().map(|(i, g)| {
            let (l, b) = (g.lipschitz(), g.bounds());
            let f: Box<dyn Fn(Point3) -> f64> = Box::new(move |p| g.eval(p));
            (format!("graph {i}"), f, l, b)
        }))
        .collect();
    for (name, f, l, b) in &fields {
        let mut rng = Rng(5);
        let region = grown(*b, 0.2 * b.size().max_element());
        for _ in 0..20_000 {
            let p = rng.in_box(&region);
            let dir = Vec3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize_or_zero();
            let step = 10f64.powf(rng.range(-4.0, 0.5));
            let q = p + dir * step;
            let r = (f(q) - f(p)).abs() / (l * (q - p).length());
            assert!(r <= 1.0 + 1e-9, "{name}: ratio {r} (L {l})");
            worst = worst.max(r);
        }
        eprintln!("{name}: L = {l:.4}");
    }
    eprintln!("worst |Δf| / (L |Δp|) = {worst:.6}");
}

// ── graphs: Grid node, AMGI, hashing ─────────────────────────────────────────────────────

/// Graphs with grid nodes: the baked torus; a dense sphere smooth-unioned with a box; the
/// torus rotated, scaled and cut by a cylinder; a sphere offset by a scalar grid field.
fn grid_graphs() -> Vec<SdfGraph> {
    let mut out = vec![single(Node::Grid(torus_grid()))];

    let mut b = GraphBuilder::new();
    let s = b.add(Node::Grid(sphere_grid())).expect("grid");
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::new(4.0, 4.0, 12.0),
            corner_r: 1.0,
        }))
        .expect("box");
    let bx = b
        .add(Node::Xform {
            child: bx,
            xf: Similarity::translation(Vec3::new(6.0, 0.0, 0.0)),
        })
        .expect("x");
    let u = b
        .add(Node::Bool {
            op: BoolOp::Union,
            a: s,
            b: bx,
            blend: 2.0,
        })
        .expect("u");
    out.push(b.finish(u).expect("g"));

    let mut b = GraphBuilder::new();
    let t = b.add(Node::Grid(torus_grid())).expect("grid");
    let rigid = Transform::from_rotation_translation(
        Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.4, -0.3, 1.1),
        Vec3::new(3.0, -2.0, 5.0),
    );
    let t = b
        .add(Node::Xform {
            child: t,
            xf: Similarity { rigid, scale: 1.3 },
        })
        .expect("x");
    let c = b
        .add(Node::Prim(Primitive::Cylinder {
            r: 3.0,
            half_h: 30.0,
        }))
        .expect("c");
    let d = b
        .add(Node::Bool {
            op: BoolOp::Difference,
            a: t,
            b: c,
            blend: 0.0,
        })
        .expect("d");
    out.push(b.finish(d).expect("g"));

    let mut b = GraphBuilder::new();
    let f = b
        .add(Node::Grid(Arc::new(scalar_grid(4, [11, 11, 11], 2.0))))
        .expect("field");
    let s = b.add(Node::Prim(Primitive::Sphere { r: 8.0 })).expect("s");
    let x = b
        .add(Node::Xform {
            child: s,
            xf: Similarity::translation(Vec3::new(7.0, 11.0, 12.0)),
        })
        .expect("x");
    let o = b
        .add(Node::Offset {
            child: x,
            distance: Scalar::Field {
                field: f,
                ramp: Ramp {
                    input: [-12.0, 12.0],
                    output: [-1.0, 2.0],
                    curve: RampCurve::Smoothstep,
                },
            },
        })
        .expect("o");
    out.push(b.finish(o).expect("g"));
    out
}

#[test]
fn amgi_round_trip_with_grid_nodes() {
    for (i, g) in grid_graphs().iter().enumerate() {
        let mut bytes = Vec::new();
        g.write_binary(&mut bytes).expect("write");
        let back = SdfGraph::read_binary(&bytes).expect("read");
        assert_eq!(back.hash(), g.hash(), "graph {i}");
        assert_eq!(back.lipschitz(), g.lipschitz());
        assert_eq!(back.bounds(), g.bounds());
        let mut again = Vec::new();
        back.write_binary(&mut again).expect("write");
        assert_eq!(again, bytes, "graph {i}: re-encoding differs");
        let mut rng = Rng(i as u64);
        let b = grown(g.bounds(), 3.0);
        for _ in 0..1000 {
            let p = rng.in_box(&b);
            assert_eq!(back.eval(p).to_bits(), g.eval(p).to_bits());
        }
        // A flipped byte inside the grid payload is a checksum error.
        let mut bad = bytes.clone();
        let k = bad.len() / 2;
        bad[k] ^= 0x10;
        assert!(matches!(
            SdfGraph::read_binary(&bad),
            Err(ImplicitError::Encoding(_))
        ));
    }
}

#[test]
fn grid_content_changes_the_hash() {
    let dims = [5, 5, 5];
    let v = sphere_values(dims, Point3::ZERO, 1.0, Point3::splat(2.0), 1.5);
    let g0 = Arc::new(
        SampledGrid::from_dense(Point3::ZERO, 1.0, dims, &v, GridKind::Distance).expect("g"),
    );
    let same = SampledGrid::from_dense(Point3::ZERO, 1.0, dims, &v, GridKind::Distance).expect("g");
    assert_eq!(g0.content_hash(), same.content_hash());
    let mut w = v.clone();
    w[62] += 0.25;
    let changed = [
        SampledGrid::from_dense(Point3::ZERO, 1.0, dims, &w, GridKind::Distance),
        SampledGrid::from_dense(Point3::X, 1.0, dims, &v, GridKind::Distance),
        SampledGrid::from_dense(Point3::ZERO, 1.25, dims, &v, GridKind::Distance),
        SampledGrid::from_dense(Point3::ZERO, 1.0, dims, &v, GridKind::Scalar),
    ];
    let hg = single(Node::Grid(g0.clone())).hash();
    for (i, c) in changed.into_iter().enumerate() {
        let c = c.expect("g");
        assert_ne!(c.content_hash(), g0.content_hash(), "variant {i}");
        if c.kind() == GridKind::Distance {
            assert_ne!(single(Node::Grid(Arc::new(c))).hash(), hg, "variant {i}");
        }
    }
}

/// `with_baked_meshes` swaps mesh SDF nodes for grids (keeping the rest), and the result is
/// within half a cell of the mesh graph inside the band.
#[test]
fn with_baked_meshes_replaces_mesh_nodes() {
    let sdf = Arc::new(MeshSdf::new(spatial(torus_mesh()), 2.0));
    let mut b = GraphBuilder::new();
    let m = b.add(Node::MeshSdf(sdf.clone())).expect("m");
    let s = b
        .add(Node::Prim(Primitive::Sphere { r: 6.0 }))
        .expect("sphere");
    let s = b
        .add(Node::Xform {
            child: s,
            xf: Similarity::translation(Vec3::new(10.0, 0.0, 0.0)),
        })
        .expect("x");
    let u = b
        .add(Node::Bool {
            op: BoolOp::Union,
            a: m,
            b: s,
            blend: 1.0,
        })
        .expect("u");
    let g = b.finish(u).expect("g");
    let h = 0.4;
    let baked = g.with_baked_meshes(h, &ctx()).expect("bake");
    assert_eq!(baked.nodes().len(), g.nodes().len());
    assert!(matches!(baked.nodes()[0], Node::Grid(_)));
    assert!(!baked.nodes().iter().any(|n| matches!(n, Node::MeshSdf(_))));
    let mut rng = Rng(21);
    let mesh = sdf.spatial().mesh().clone();
    let mut worst = 0.0f64;
    for _ in 0..5000 {
        let p = near_surface(&mesh, &mut rng, 1.5);
        let (e, v) = (g.eval(p), baked.eval(p));
        if e.abs() < 1.5 {
            worst = worst.max((e - v).abs() / h);
        }
    }
    eprintln!("baked graph vs mesh graph: worst {worst:.3} h");
    assert!(worst <= 0.5);
    assert!(matches!(
        g.with_baked_meshes(0.0, &ctx()),
        Err(ImplicitError::InvalidValue { .. })
    ));
}

// ── Done-when 4: GPU sample() equals CPU sample() ──────────────────────────────────────

/// One ulp of the f16 nearest to `v`.
fn f16_ulp(v: f32) -> f32 {
    let h = f16::from_f32(v.abs());
    f16::from_bits(h.to_bits() + 1).to_f32() - h.to_f32()
}

#[test]
fn gpu_grid_graphs_sample_like_the_cpu() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let mut graphs = grid_graphs();
    // A mesh graph baked for the GPU.
    let sdf = Arc::new(MeshSdf::new(
        spatial(synth(Shape::BoxWithHoles {
            cells: 16,
            holes_per_side: 4,
            size: 40.0,
        })),
        2.0,
    ));
    let mut b = GraphBuilder::new();
    let m = b.add(Node::MeshSdf(sdf)).expect("m");
    let s = b.add(Node::Prim(Primitive::Sphere { r: 26.0 })).expect("s");
    let s = b
        .add(Node::Xform {
            child: s,
            xf: Similarity::translation(Vec3::splat(20.0)),
        })
        .expect("x");
    let i = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: m,
            b: s,
            blend: 0.0,
        })
        .expect("i");
    let mesh_graph = b.finish(i).expect("g");
    assert!(!ev.supports(&mesh_graph));
    let baked = mesh_graph.with_baked_meshes(0.5, &ctx()).expect("bake");
    assert!(ev.supports(&baked));
    graphs.push(baked);

    let (mut worst_pt, mut worst, mut excess, mut compared) = (0.0f64, 0.0f32, 0.0f32, 0usize);
    let mut created = ev.pipelines_created();
    for (gi, g) in graphs.iter().enumerate() {
        assert!(ev.supports(g), "graph {gi}");
        // Points: eval_points vs the f64 evaluator.
        let bb = grown(g.bounds(), 2.0);
        let mut rng = Rng(900 + gi as u64);
        let pts: Vec<Point3> = (0..10_000).map(|_| rng.in_box(&bb)).collect();
        let mut cpu = vec![0.0; pts.len()];
        g.eval_batch(&pts, &mut cpu);
        let got = ev.eval_points(g, &pts, &ctx()).expect("gpu eval");
        for (c, v) in cpu.iter().zip(&got) {
            let e = (c - f64::from(*v)).abs();
            assert!(e <= 1e-4, "graph {gi}: cpu {c} gpu {v}");
            worst_pt = worst_pt.max(e);
        }
        // sample(): every common sample within 1e-4 mm plus the f16 quantisation of both.
        let req = common::r1_request(g, 64);
        let c = sample(g, &req, Backend::Cpu, None, &ctx()).expect("cpu");
        let gg = sample(g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
        assert_eq!(gg.backend(), Backend::Gpu);
        assert!(
            gg.brick_count() >= c.brick_count(),
            "graph {gi}: GPU pruned more"
        );
        let h = c.cell_size() as f32;
        let d = c.dims();
        for k in 0..=d[2] {
            for j in 0..=d[1] {
                for i in 0..=d[0] {
                    let ijk = [i, j, k];
                    match (c.raw(ijk), gg.raw(ijk)) {
                        (Some(a), Some(b)) => {
                            let e = (a - b).abs();
                            let tol = 1e-4 / h + f16_ulp(a) + f16_ulp(b);
                            assert!(e <= tol, "graph {gi} {ijk:?}: cpu {a} gpu {b}");
                            worst = worst.max(e * h);
                            excess = excess.max((e - f16_ulp(a) - f16_ulp(b)) * h);
                            compared += 1;
                        }
                        (Some(_), None) => panic!("graph {gi} {ijk:?}: GPU pruned a CPU sample"),
                        (None, Some(b)) => {
                            assert_eq!(c.is_inside(ijk), b < 0.0, "graph {gi} {ijk:?}");
                        }
                        (None, None) => {
                            assert_eq!(c.is_inside(ijk), gg.is_inside(ijk), "graph {gi} {ijk:?}");
                        }
                    }
                }
            }
        }
        eprintln!(
            "graph {gi}: {} CPU / {} GPU bricks",
            c.brick_count(),
            gg.brick_count()
        );
        assert_eq!(
            ev.pipelines_created(),
            created,
            "a grid graph created a pipeline"
        );
        created = ev.pipelines_created();
    }
    eprintln!(
        "GPU vs CPU with grids: points worst |Δ| = {worst_pt:.3e} mm; sample(): {compared} \
         common samples, worst |Δ| = {worst:.3e} mm, beyond f16 = {excess:.3e} mm"
    );
}

// ── meshing and goldens ─────────────────────────────────────────────────────────────────

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn raw_mesh(g: &SdfGraph, h: f64) -> (IndexedMesh, f64) {
    let o = MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    };
    let (m, rep) = to_mesh(g, &o, None, &ctx()).expect("to_mesh");
    assert!(rep.fallback.is_none(), "{:?}", rep.fallback);
    let r = analyze(&m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted);
    (m, r.volume.expect("watertight"))
}

#[test]
fn goldens() {
    // The baked torus mesh SDF and the dense sphere, meshed raw at the grid's cell size.
    let g = single(Node::Grid(torus_grid()));
    let (m, v) = raw_mesh(&g, 0.5);
    let exact = 2.0 * std::f64::consts::PI.powi(2) * 10.0 * 9.0;
    eprintln!("baked torus: volume {v:.2} (analytic {exact:.2}, polygonal input smaller)");
    assert!((v - exact).abs() / exact < 0.02);
    amg_testkit::assert_golden!("implicit", "grid_baked_torus_h05", soup(&m));

    let g = single(Node::Grid(sphere_grid()));
    let (m, v) = raw_mesh(&g, 0.5);
    let exact = 4.0 / 3.0 * std::f64::consts::PI * 512.0;
    assert!((v - exact).abs() / exact < 0.01, "{v} vs {exact}");
    amg_testkit::assert_golden!("implicit", "grid_dense_sphere_h05", soup(&m));
}

// ── Done-when 3: bake budget ────────────────────────────────────────────────────────────

/// Baking a 1 M-tri, 100 mm part at 0.25 mm (band 1 mm) < 5 s. Measured and asserted only
/// under `AMG_STRICT_TIMING=1` (use `--release`); the criterion bench is `benches/grid.rs`.
#[test]
fn budget_bake_1m_tris_at_quarter_mm() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the bake budget");
        return;
    }
    let m = common::budget_mesh();
    let sdf = MeshSdf::new(spatial(m), 1.0);
    let b = grown(sdf.spatial().mesh().aabb(), 1.25);
    let mut best = f64::INFINITY;
    let mut g = None;
    for _ in 0..3 {
        let t = Instant::now();
        let r = SampledGrid::bake_mesh(&sdf, b, 0.25, 1.0, &ctx()).expect("bake");
        best = best.min(t.elapsed().as_secs_f64());
        g = Some(r);
    }
    let g = g.expect("baked");
    let t = Instant::now();
    let slow = SampledGrid::bake(&sdf, b, 0.25, 1.0, GridKind::Distance, &ctx()).expect("bake");
    let generic = t.elapsed().as_secs_f64();
    eprintln!(
        "bake 1 M tris (100 mm) at 0.25 mm, band 1 mm: {best:.3} s (generic bake {generic:.3} s); \
         {} bricks, {:.1} MB, L = {:.3}",
        g.brick_count(),
        g.bytes() as f64 / 1e6,
        g.lipschitz()
    );
    assert_eq!(g.content_hash(), slow.content_hash());
    assert!(best < 5.0, "{best:.3} s, budget 5 s");
}
