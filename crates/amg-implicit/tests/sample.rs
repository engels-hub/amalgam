//! IMP-02: `sample()` into `SdfBricks`, the GPU tape interpreter and the CPU fallback
//! (S08 Done-when). GPU tests carry `gpu` in their name (nextest's serial `gpu` group); without
//! an adapter they skip, and under `AMG_REQUIRE_GPU=1` they fail instead (CI runs them on WARP
//! with `AMG_WGPU_BACKEND=warp`).

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_compute::f16;
use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::{
    Backend, GpuEvaluator, GraphBuilder, ImplicitError, MeshSdf, Node, Primitive, SampleRequest,
    SdfBricks, SdfGraph, sample,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::synth::{Shape, SynthSpec, generate};
use common::Rng;
use common::csg::{self, CsgOpts};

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

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn single(p: Primitive) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let id = b.add(Node::Prim(p)).expect("node");
    b.finish(id).expect("bounded")
}

/// The IMP-01 property-test graphs: every op the GPU runs (smooth booleans, field-driven
/// offsets and shells, clipped half-spaces, cones, scales).
fn random_graph(seed: u64) -> SdfGraph {
    let mut rng = Rng(seed ^ 0xA5A5);
    let prims = 2 + rng.below(18);
    csg::graph(seed, &CsgOpts::full(prims, 60.0))
}

/// `n` random graphs from `seed` on whose bounds are not empty (some random CSGs are the empty
/// solid).
fn random_graphs(seed: u64, n: usize) -> Vec<SdfGraph> {
    (seed..)
        .map(random_graph)
        .filter(|g| !g.bounds().is_empty())
        .take(n)
        .collect()
}

fn grown(b: Aabb3, by: f64) -> Aabb3 {
    Aabb3::new(b.min - Vec3::splat(by), b.max + Vec3::splat(by))
}

/// One ulp of the f16 nearest to `v` (the spacing at its magnitude).
fn f16_ulp(v: f32) -> f32 {
    let h = f16::from_f32(v.abs());
    f16::from_bits(h.to_bits() + 1).to_f32() - h.to_f32()
}

// ── Done-when 1: GPU vs CPU ────────────────────────────────────────────────────────────

/// 200 random graphs × 10 000 points: the GPU's f32 values are within 1e-4 mm of the f64
/// reference.
#[test]
fn gpu_matches_cpu_on_200_random_graphs_x_10k_points() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let mut worst = (0.0f64, 0u64);
    let mut total = 0usize;
    for (seed, g) in random_graphs(0, 200).into_iter().enumerate() {
        let seed = seed as u64;
        assert!(ev.supports(&g), "graph {seed}: GPU cannot run the graph");
        let b = grown(g.bounds(), 2.0);
        let mut rng = Rng(seed + 1000);
        let pts: Vec<Point3> = (0..10_000).map(|_| rng.in_box(&b)).collect();
        let mut cpu = vec![0.0; pts.len()];
        g.eval_batch(&pts, &mut cpu);
        let got = ev.eval_points(&g, &pts, &ctx()).expect("gpu eval");
        for (c, v) in cpu.iter().zip(&got) {
            let e = (c - f64::from(*v)).abs();
            assert!(e.is_finite(), "graph {seed}: cpu {c} gpu {v}");
            if e > worst.0 {
                worst = (e, seed);
            }
        }
        total += pts.len();
    }
    eprintln!(
        "GPU vs CPU: {total} points on 200 graphs, worst |Δ| = {:.3e} mm (seed {})",
        worst.0, worst.1
    );
    assert!(worst.0 <= 1e-4, "worst difference {:.3e} mm", worst.0);
}

/// GPU and CPU `sample()` agree on every sample both store, within 1e-4 mm plus the f16
/// quantisation of both values; the pruning decisions (stored or not, inside or not) agree
/// except where the GPU's wider f32 intervals keep an extra brick.
#[test]
fn gpu_sample_matches_cpu_sample_within_f16_quantisation() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let mut worst = 0.0f32;
    let mut excess = 0.0f32;
    let mut compared = 0usize;
    let mut graphs = random_graphs(0, 20);
    graphs.push(csg::r1(1));
    for (gi, g) in graphs.iter().enumerate() {
        let req = common::r1_request(g, 64);
        let c = sample(g, &req, Backend::Cpu, None, &ctx()).expect("cpu");
        let gg = sample(g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
        assert_eq!(c.backend(), Backend::Cpu);
        assert_eq!(gg.backend(), Backend::Gpu);
        assert_eq!(c.dims(), gg.dims());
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
                            let tol = 1e-4 / h + f16_ulp(a) + f16_ulp(b);
                            let e = (a - b).abs();
                            assert!(e <= tol, "graph {gi} {ijk:?}: cpu {a} gpu {b}");
                            worst = worst.max(e * h);
                            excess = excess.max((e - f16_ulp(a) - f16_ulp(b)) * h);
                            compared += 1;
                        }
                        (Some(_), None) => panic!("graph {gi} {ijk:?}: GPU pruned a CPU sample"),
                        (None, Some(b)) => {
                            // An extra GPU brick: its value has the pruned brick's sign.
                            assert_eq!(c.is_inside(ijk), b < 0.0, "graph {gi} {ijk:?}");
                        }
                        (None, None) => {
                            assert_eq!(c.is_inside(ijk), gg.is_inside(ijk), "graph {gi} {ijk:?}");
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "GPU vs CPU sample(): {compared} common samples, worst |Δ| = {worst:.3e} mm, beyond the f16 quantisation = {excess:.3e} mm"
    );
}

// ── Done-when 2: conservative pruning ──────────────────────────────────────────────────

/// Dense CPU reference at 128 cells along the longest axis: every cell whose corners change
/// sign keeps all 8 corners, every pruned corner has the reference's sign, and CPU samples are
/// exactly the f16 of the reference value.
fn check_pruning(g: &SdfGraph, bricks: &SdfBricks, band: f64, exact: bool) -> (usize, usize) {
    let d = bricks.dims();
    let n = [0, 1, 2].map(|a| (d[a] + 1) as usize);
    let mut pts = Vec::with_capacity(n[0] * n[1] * n[2]);
    for k in 0..=d[2] {
        for j in 0..=d[1] {
            for i in 0..=d[0] {
                pts.push(bricks.point([i, j, k]));
            }
        }
    }
    let mut v = vec![0.0; pts.len()];
    g.eval_batch(&pts, &mut v);
    let at = |i: i32, j: i32, k: i32| v[i as usize + n[0] * (j as usize + n[1] * k as usize)];
    let h = bricks.cell_size();
    let mut crossing = 0;
    let mut pruned = 0;
    for k in 0..=d[2] {
        for j in 0..=d[1] {
            for i in 0..=d[0] {
                let r = at(i, j, k);
                match bricks.raw([i, j, k]) {
                    Some(s) if exact => {
                        let want = f16::from_f64((r / h).clamp(-bricks.clamp(), bricks.clamp()));
                        assert_eq!(s, want.to_f32(), "{:?}: reference {r}", [i, j, k]);
                    }
                    Some(_) => {}
                    None => {
                        pruned += 1;
                        assert_eq!(bricks.is_inside([i, j, k]), r < 0.0, "{:?}: {r}", [i, j, k]);
                        assert!(r.abs() > band, "{:?} pruned at d = {r}", [i, j, k]);
                    }
                }
            }
        }
    }
    for k in 0..d[2] {
        for j in 0..d[1] {
            for i in 0..d[0] {
                let corners: Vec<[i32; 3]> = (0..8)
                    .map(|c| [i + (c & 1), j + ((c >> 1) & 1), k + ((c >> 2) & 1)])
                    .collect();
                let neg = corners
                    .iter()
                    .filter(|c| at(c[0], c[1], c[2]) < 0.0)
                    .count();
                if neg != 0 && neg != 8 {
                    crossing += 1;
                    for c in &corners {
                        assert!(
                            bricks.raw(*c).is_some(),
                            "cell {:?} changes sign but corner {c:?} was pruned",
                            [i, j, k]
                        );
                    }
                }
            }
        }
    }
    (crossing, pruned)
}

/// R1 seeds 1 and 4 (seed 1 is the budget case; seed 4 has far more surface), a sphere, a
/// thin torus, then random graphs (asserted non-degenerate only as a group).
const FIXED_PRUNING_GRAPHS: usize = 4;

fn pruning_graphs() -> Vec<SdfGraph> {
    let mut gs = vec![
        csg::r1(1),
        csg::r1(4),
        single(Primitive::Sphere { r: 10.0 }),
        single(Primitive::Torus {
            major: 10.0,
            minor: 1.0,
        }),
    ];
    gs.extend(random_graphs(300, 12));
    gs
}

#[test]
fn cpu_pruning_is_conservative_against_dense_128() {
    let mut live = 0;
    for (i, g) in pruning_graphs().iter().enumerate() {
        let req = common::r1_request(g, 128);
        let b = sample(g, &req, Backend::Cpu, None, &ctx()).expect("cpu");
        let (crossing, pruned) = check_pruning(g, &b, req.band, true);
        eprintln!(
            "graph {i}: dims {:?}, {} bricks, {crossing} sign-change cells kept, {pruned} pruned samples",
            b.dims(),
            b.brick_count()
        );
        if i < FIXED_PRUNING_GRAPHS {
            assert!(
                crossing > 0 && pruned > 0,
                "graph {i}: degenerate test case"
            );
        }
        live += usize::from(crossing > 0);
    }
    assert!(live >= 10, "only {live} graphs have a surface");
}

#[test]
fn gpu_pruning_is_conservative_against_dense_128() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let mut live = 0;
    for (i, g) in pruning_graphs().iter().enumerate() {
        let req = common::r1_request(g, 128);
        let b = sample(g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
        let (crossing, pruned) = check_pruning(g, &b, req.band, false);
        eprintln!(
            "graph {i}: dims {:?}, {} bricks, {crossing} sign-change cells kept, {pruned} pruned samples",
            b.dims(),
            b.brick_count()
        );
        if i < FIXED_PRUNING_GRAPHS {
            assert!(
                crossing > 0 && pruned > 0,
                "graph {i}: degenerate test case"
            );
        }
        live += usize::from(crossing > 0);
    }
    assert!(live >= 10, "only {live} graphs have a surface");
}

// ── Done-when 3: R1 budget ─────────────────────────────────────────────────────────────

/// R1 at 512³ effective resolution (band 2 cells): < 1 s on the GPU, < 10 s on the CPU.
/// Asserted for R1 seed 1 (the IMP-01 reference), R1 seed 24 (the R1 seed with the most surface
/// among seeds 1–39) and `union_100` (unions only, much more surface). Timed only under
/// `AMG_STRICT_TIMING=1` (use `--release`); `benches/sample.rs` measures the same cases
/// (`budget/implicit-*-sample-512-*`).
#[test]
fn budget_r1_512_gpu_and_cpu() {
    if !strict_timing() {
        eprintln!("SKIP: set AMG_STRICT_TIMING=1 (release build) to run the R1 budget");
        return;
    }
    let cases = [
        ("R1 seed 1", csg::r1(1)),
        ("R1 seed 24", csg::r1(24)),
        ("union_100", csg::union_100(1)),
    ];
    let ev = gpu().map(|gpu| GpuEvaluator::new(&gpu).expect("pipelines"));
    for (name, g) in &cases {
        let req = common::r1_request(g, 512);
        if let Some(ev) = &ev {
            sample(g, &req, Backend::Gpu, Some(ev), &ctx()).expect("warm-up");
            let mut best = f64::INFINITY;
            let mut bricks = 0;
            for _ in 0..3 {
                let t = Instant::now();
                let b = sample(g, &req, Backend::Gpu, Some(ev), &ctx()).expect("gpu");
                best = best.min(t.elapsed().as_secs_f64());
                bricks = b.brick_count();
            }
            eprintln!(
                "{name} 512³ GPU ({}): {best:.3} s, {bricks} bricks",
                ev.gpu().info().name
            );
            assert!(best < 1.0, "{name}: GPU {best:.3} s");
        }
        let t = Instant::now();
        let b = sample(g, &req, Backend::Cpu, None, &ctx()).expect("cpu");
        let s = t.elapsed().as_secs_f64();
        eprintln!(
            "{name} 512³ CPU ({} threads): {s:.3} s, {} bricks, dims {:?}",
            rayon::current_num_threads(),
            b.brick_count(),
            b.dims()
        );
        assert!(s < 10.0, "{name}: CPU {s:.3} s");
    }
}

// ── Done-when 4: no pipeline per parameter edit ────────────────────────────────────────

#[test]
fn gpu_parameter_edit_creates_no_pipeline() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let created = ev.pipelines_created();
    assert_eq!(created, 3);
    let req = SampleRequest {
        bounds: Aabb3::new(Point3::splat(-16.0), Point3::splat(16.0)),
        cell_size: 0.5,
        band: 1.0,
    };
    let mut centre = Vec::new();
    for r in [10.0, 11.0, 12.5] {
        let g = single(Primitive::Sphere { r });
        let b = sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
        assert_eq!(ev.pipelines_created(), created, "edit r = {r}");
        // Sample 32 is the centre; r is beyond the band, so read a surface sample instead.
        let on_surface = [32 + (r / 0.5) as i32, 32, 32];
        centre.push(b.sample(on_surface).expect("surface sample kept"));
        assert!(b.is_inside([32, 32, 32]));
    }
    // A structural edit (new graph) creates none either.
    let g = csg::r1(3);
    sample(
        &g,
        &common::r1_request(&g, 64),
        Backend::Gpu,
        Some(&ev),
        &ctx(),
    )
    .expect("gpu");
    assert_eq!(ev.pipelines_created(), created);
    // The edits took effect: the sample at x = r is on the surface each time.
    for v in centre {
        assert!(v.abs() < 1e-3, "{v}");
    }
}

// ── Further behaviour ──────────────────────────────────────────────────────────────────

/// The CPU path gives bit-identical grids for 1, 4 and 16 threads.
#[test]
fn cpu_sample_is_identical_across_thread_counts() {
    let g = csg::r1(2);
    let req = common::r1_request(&g, 96);
    let hashes: Vec<[u8; 32]> = [1, 4, 16]
        .iter()
        .map(|&n| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .expect("pool");
            pool.install(|| sample(&g, &req, Backend::Cpu, None, &ctx()).expect("cpu"))
                .grid()
                .content_hash()
        })
        .collect();
    assert!(hashes.iter().all(|h| *h == hashes[0]));
}

#[test]
fn gpu_sample_is_deterministic() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let g = csg::r1(2);
    let req = common::r1_request(&g, 96);
    let a = sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
    let b = sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()).expect("gpu");
    assert_eq!(a.grid().content_hash(), b.grid().content_hash());
}

/// A far-off part: rebasing keeps the GPU within the tolerance at 1 000 mm from the origin.
#[test]
fn gpu_rebasing_keeps_precision_far_from_the_origin() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let mut b = GraphBuilder::new();
    let s = b
        .add(Node::Prim(Primitive::Sphere { r: 5.0 }))
        .expect("node");
    let xf = amg_implicit::Similarity {
        rigid: amg_core::Transform::from_translation(Vec3::new(1000.0, -2000.0, 500.0)),
        scale: 1.0,
    };
    let x = b.add(Node::Xform { child: s, xf }).expect("node");
    let g = b.finish(x).expect("bounded");
    let bx = grown(g.bounds(), 1.0);
    let mut rng = Rng(5);
    let pts: Vec<Point3> = (0..10_000).map(|_| rng.in_box(&bx)).collect();
    let got = ev.eval_points(&g, &pts, &ctx()).expect("gpu");
    let worst = pts
        .iter()
        .zip(&got)
        .map(|(p, v)| (g.eval(*p) - f64::from(*v)).abs())
        .fold(0.0, f64::max);
    eprintln!("sphere at 2 300 mm from the origin: worst |Δ| = {worst:.3e} mm");
    assert!(worst <= 1e-4, "{worst}");
}

#[test]
fn sphere_samples_match_the_closed_form() {
    let g = single(Primitive::Sphere { r: 10.0 });
    let req = SampleRequest {
        bounds: Aabb3::new(Point3::splat(-12.0), Point3::splat(12.0)),
        cell_size: 0.25,
        band: 0.5,
    };
    let b = sample(&g, &req, Backend::Auto, None, &ctx()).expect("cpu");
    assert_eq!(b.backend(), Backend::Cpu);
    assert_eq!(b.dims(), [96; 3]);
    assert_eq!(
        b.bounds(),
        Aabb3::new(Point3::splat(-12.0), Point3::splat(12.0))
    );
    let mut stored = 0;
    for k in 0..=96 {
        for j in 0..=96 {
            for i in 0..=96 {
                let p = b.point([i, j, k]);
                let exact = p.length() - 10.0;
                if let Some(v) = b.sample([i, j, k]) {
                    let want = exact.clamp(-0.5, 0.5);
                    assert!(
                        (f64::from(v) - want).abs() <= 2e-3 * 0.25 + 1e-6,
                        "{p}: {v}"
                    );
                    stored += 1;
                } else {
                    assert!(exact.abs() > 0.5, "{p} pruned at d = {exact}");
                    assert_eq!(b.is_inside([i, j, k]), exact < 0.0);
                }
            }
        }
    }
    assert!(stored > 0);
    // Outside the sampled range.
    assert_eq!(b.sample([-1, 0, 0]), None);
    assert!(!b.is_inside([97, 48, 48]));
}

#[test]
fn backend_selection_and_errors() {
    let g = single(Primitive::Sphere { r: 3.0 });
    let req = SampleRequest {
        bounds: Aabb3::new(Point3::splat(-4.0), Point3::splat(4.0)),
        cell_size: 0.5,
        band: 1.0,
    };
    let e = sample(&g, &req, Backend::Gpu, None, &ctx()).unwrap_err();
    assert!(matches!(e, ImplicitError::Gpu(_)), "{e}");
    let bad = SampleRequest {
        cell_size: -1.0,
        ..req
    };
    let e = sample(&g, &bad, Backend::Cpu, None, &ctx()).unwrap_err();
    assert!(matches!(e, ImplicitError::InvalidValue { .. }), "{e}");

    let token = CancelToken::new();
    token.cancel();
    let e = sample(&g, &req, Backend::Cpu, None, &JobCtx::with_token(token)).unwrap_err();
    assert!(matches!(e, ImplicitError::Cancelled(_)), "{e}");
}

/// Mesh SDF nodes are CPU-only: `Gpu` refuses them, `Auto` falls back to the CPU.
#[test]
fn gpu_mesh_sdf_graphs_fall_back_to_the_cpu() {
    let Some(gpu) = gpu() else { return };
    let ev = GpuEvaluator::new(&gpu).expect("pipelines");
    let m = generate(&SynthSpec {
        shape: Shape::Torus {
            major_segments: 32,
            minor_segments: 16,
            major: 10.0,
            minor: 3.0,
        },
        defects: vec![],
        seed: 1,
    })
    .mesh;
    let sdf = Arc::new(MeshSdf::new(common::spatial(m), 2.0));
    let mut b = GraphBuilder::new();
    let id = b.add(Node::MeshSdf(sdf)).expect("node");
    let g = b.finish(id).expect("bounded");
    assert!(!ev.supports(&g));
    let req = common::r1_request(&g, 32);
    let e = sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()).unwrap_err();
    assert!(matches!(e, ImplicitError::Gpu(_)), "{e}");
    let auto = sample(&g, &req, Backend::Auto, Some(&ev), &ctx()).expect("auto");
    assert_eq!(auto.backend(), Backend::Cpu);
    assert!(auto.brick_count() > 0);

    // A GPU-capable graph runs on the GPU with `Auto`.
    let s = single(Primitive::Sphere { r: 3.0 });
    let auto = sample(
        &s,
        &common::r1_request(&s, 32),
        Backend::Auto,
        Some(&ev),
        &ctx(),
    )
    .expect("auto");
    assert_eq!(auto.backend(), Backend::Gpu);
}
