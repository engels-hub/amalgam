//! AM-04 orientation optimisation (S16, note §5) on the test set:
//! - Done-when 1: the chosen score is ≤ the best of the 6 axis-aligned orientations on every
//!   model and ≥ 10 % lower on ≥ 40 % of them;
//! - Done-when 2: within 2 % of a brute-force optimum over 16 384 directions on ≥ 90 %;
//! - Done-when 3: identical output across runs and thread counts;
//! - Done-when 4: 100 k tris < 2 s, 1 M tris < 20 s (Min-support preset, CPU);
//! - the score reuses the AM-02 metrics; presets, cosmetic faces and guards behave.
//!
//! The test set is ≥ 25 models: synthetic brackets, bridges, mushrooms, T, L, shelf, overhang
//! ladder, arch, hook, cup, cone, sphere, cylinder (as built and in seeded random rotations,
//! like an STL that arrives in an arbitrary orientation) plus closed thingi10k corpus models.
//! Corpus files that are un-fetched git-LFS pointers are skipped unless
//! `AMG_REQUIRE_TESTDATA=1`. Timings are printed always and asserted only under
//! `AMG_STRICT_TIMING=1` (shared machine).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    clippy::print_stdout,
    missing_docs,
    reason = "test code"
)]

mod orient_shapes;
mod overhang_shapes;
mod resin_shapes;

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_am::machine::{Machine, MachineKey, MachineLibrary};
use amg_am::orient::{
    CandidateSource, GUARD_PENALTY, OrientOpts, OrientPreset, OrientResult, OrientScorer,
    axis_directions, build_dir_of, optimize_orientation, rotation_for, score_orientation,
    sphere::fibonacci_sphere,
};
use amg_am::overhang::{AnalysisSettings, analyze_overhang};
use amg_am::place::{Placement, ZMode, effective_transform};
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, read_mesh};
use amg_mesh::{BvhOpts, FaceId, IndexedMesh, MeshSpatial};
use orient_shapes::*;
use rayon::prelude::*;

const KCM: &str = "builtin:creality/ender-3-v3-ke-kcm";
const MARS: &str = "builtin:elegoo/mars-3-pro";

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").as_deref() == Ok("1")
}

fn machine(key: &str) -> Machine {
    MachineLibrary::builtin()
        .get(&MachineKey(key.to_owned()))
        .cloned()
        .unwrap_or_else(|| panic!("built-in {key}"))
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn spatial(m: IndexedMesh) -> MeshSpatial {
    MeshSpatial::build(Arc::new(m), &BvhOpts::default(), &ctx()).unwrap()
}

/// FFF (KCM, on the plate, Min supports) options with the setup defaults.
fn fff_opts(preset: OrientPreset) -> OrientOpts {
    let m = machine(KCM);
    OrientOpts::for_machine(&m, &AnalysisSettings::for_machine(&m), preset)
}

/// Elevated (Mars 3 Pro geometry: no stable-pose restriction) options with `preset`'s weights
/// but without the resin terms (they are scored on the final candidates only, see note §5.3).
fn elevated_opts(preset: OrientPreset) -> OrientOpts {
    let m = machine(MARS);
    let mut o = OrientOpts::for_machine(&m, &AnalysisSettings::for_machine(&m), preset);
    o.resin = None;
    o
}

// ---- test set --------------------------------------------------------------------------------

/// Corpus models that are closed (no defects), up to `max_faces`, scaled to a printable size:
/// the largest extent at most `max_extent` mm, and tiny parts (< 20 mm, e.g. files in inches)
/// to 40 mm.
fn corpus_models(count: usize, max_faces: usize, max_extent: f64) -> Vec<(String, IndexedMesh)> {
    let manifest = Manifest::load().expect("corpus.toml");
    let root = corpus_root();
    let mut out = Vec::new();
    for e in manifest
        .meshes
        .iter()
        .filter(|e| e.faces <= max_faces && e.defects.is_empty())
    {
        if out.len() >= count {
            break;
        }
        match e.locate(&root) {
            FileStatus::Ready(p) => {
                if let Ok(m) = read_mesh(&p) {
                    let ext = m.aabb().size().max_element();
                    let m = if ext > max_extent {
                        scaled(&m, max_extent / ext)
                    } else if ext < 20.0 {
                        scaled(&m, 40.0 / ext)
                    } else {
                        m
                    };
                    out.push((e.id.clone(), m));
                }
            }
            FileStatus::LfsPointer(p) => {
                assert!(
                    !require_testdata(),
                    "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                    p.display()
                );
            }
            FileStatus::NotFetched(_) => {}
            FileStatus::Missing(p) => panic!("committed corpus file {} is missing", p.display()),
        }
    }
    if out.is_empty() {
        eprintln!("SKIP corpus: no corpus mesh available (LFS pointers); synthetic models only");
    }
    out
}

fn mushroom() -> IndexedMesh {
    resin_shapes::revolve(
        &[
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 20.0),
            (15.0, 20.0),
            (15.0, 23.0),
            (10.0, 27.0),
            (0.0, 28.0),
        ],
        48,
        0.0,
        0.0,
    )
}

fn cone() -> IndexedMesh {
    resin_shapes::revolve(&[(0.0, 0.0), (12.0, 0.0), (0.0, 25.0)], 48, 0.0, 0.0)
}

/// Polyhedron from vertices and CCW faces (fan-triangulated).
fn polyhedron(v: &[DVec3], faces: &[&[u32]]) -> IndexedMesh {
    let mut tris = Vec::new();
    for f in faces {
        for k in 1..f.len() - 1 {
            tris.push([f[0], f[k], f[k + 1]]);
        }
    }
    let m = IndexedMesh::new(v.to_vec(), tris).unwrap();
    if m.signed_volume() < 0.0 {
        resin_shapes::flip(&m)
    } else {
        m
    }
}

/// Regular tetrahedron on alternate cube corners (edge 28 mm): no face is axis-aligned.
fn tetrahedron() -> IndexedMesh {
    let v = [
        DVec3::new(1.0, 1.0, 1.0),
        DVec3::new(1.0, -1.0, -1.0),
        DVec3::new(-1.0, 1.0, -1.0),
        DVec3::new(-1.0, -1.0, 1.0),
    ]
    .map(|p| p * 10.0);
    polyhedron(&v, &[&[0, 1, 2], &[0, 3, 1], &[0, 2, 3], &[1, 3, 2]])
}

/// Regular octahedron with its vertices on the axes (radius 15 mm).
fn octahedron() -> IndexedMesh {
    let v = [
        DVec3::X,
        DVec3::NEG_X,
        DVec3::Y,
        DVec3::NEG_Y,
        DVec3::Z,
        DVec3::NEG_Z,
    ]
    .map(|p| p * 15.0);
    polyhedron(
        &v,
        &[
            &[0, 2, 4],
            &[2, 1, 4],
            &[1, 3, 4],
            &[3, 0, 4],
            &[2, 0, 5],
            &[1, 2, 5],
            &[3, 1, 5],
            &[0, 3, 5],
        ],
    )
}

fn bridge() -> IndexedMesh {
    overhang_shapes::box_union(&[
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(5.0, 10.0, 20.0)),
        (DVec3::new(35.0, 0.0, 0.0), DVec3::new(40.0, 10.0, 20.0)),
        (DVec3::new(0.0, 0.0, 20.0), DVec3::new(40.0, 10.0, 23.0)),
    ])
}

fn frame() -> IndexedMesh {
    overhang_shapes::box_union(&[
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(30.0, 6.0, 4.0)),
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(4.0, 6.0, 30.0)),
        (DVec3::new(26.0, 0.0, 0.0), DVec3::new(30.0, 6.0, 30.0)),
        (DVec3::new(0.0, 0.0, 26.0), DVec3::new(30.0, 6.0, 30.0)),
    ])
}

fn stairs() -> IndexedMesh {
    let boxes: Vec<(DVec3, DVec3)> = (0..5)
        .map(|k| {
            let k = f64::from(k);
            (
                DVec3::new(k * 6.0, 0.0, 0.0),
                DVec3::new(k * 6.0 + 6.0, 15.0, 5.0 + k * 5.0),
            )
        })
        .collect();
    overhang_shapes::box_union(&boxes)
}

/// The synthetic part of the test set: shapes as built and seeded random rotations of them.
fn synthetic_models() -> Vec<(String, IndexedMesh)> {
    let base: Vec<(&str, IndexedMesh)> = vec![
        ("l_bracket", l_bracket()),
        ("gusset_bracket", gusset_bracket()),
        ("t_shape", overhang_shapes::t_shape()),
        ("shelf", overhang_shapes::shelf()),
        ("bridge", bridge()),
        ("mushroom", mushroom()),
        ("overhang_ladder", overhang_ladder()),
        ("arch", arch()),
        ("hook", hook()),
        ("leaning_arm", leaning_arm()),
        ("wedge", wedge()),
        ("frame", frame()),
        ("stairs", stairs()),
        ("cup", resin_shapes::cup(12.0, 10.0, 20.0, 2.0, 48)),
        ("cone", cone()),
        ("sphere", overhang_shapes::uv_sphere(10.0, 16)),
        ("cylinder", resin_shapes::cylinder(8.0, 0.0, 30.0, 48)),
        ("tetrahedron", tetrahedron()),
        ("octahedron", octahedron()),
    ];
    let mut out: Vec<(String, IndexedMesh)> = Vec::new();
    for (k, (name, m)) in base.iter().enumerate() {
        out.push(((*name).to_owned(), m.clone()));
        let q = random_rotation(1000 + k as u64);
        out.push((format!("{name}@rot"), rotated(m, q)));
    }
    out
}

fn test_set() -> Vec<(String, IndexedMesh)> {
    let mut v = synthetic_models();
    v.extend(corpus_models(10, 20_000, 120.0));
    v
}

// ---- Done-when 1 and 2 -----------------------------------------------------------------------

struct Row {
    name: String,
    faces: usize,
    best: f64,
    axis_best: f64,
    brute: Option<f64>,
    secs: f64,
    source: CandidateSource,
}

/// Runs the optimiser and the references on one model. The brute force scores the 16 384
/// Fibonacci directions with the same scorer; directions whose other terms already reach
/// `best / 1.02` skip their support pass (they cannot be more than 2 % better), so `brute` is
/// exact whenever it is below that bound and `None` (no direction is) otherwise.
fn evaluate(name: &str, m: IndexedMesh, opts: &OrientOpts) -> Row {
    let faces = m.face_count();
    let s = spatial(m);
    let t0 = Instant::now();
    let res = optimize_orientation(&s, opts, None, &ctx()).unwrap();
    let secs = t0.elapsed().as_secs_f64();
    assert!(!res.is_empty(), "{name}: no result");
    let best = res[0].score;
    let sc = OrientScorer::new(&s, opts, &ctx()).unwrap();
    let axis_best = axis_directions()
        .iter()
        .map(|&d| sc.score_dir(d, &ctx()).unwrap().0)
        .fold(f64::INFINITY, f64::min);
    let bound = best / 1.02;
    let brute = fibonacci_sphere(16_384)
        .par_iter()
        .map(|&d| {
            let (v, full) = sc.score_dir_bounded(d, bound, &ctx()).unwrap();
            if full && v < bound { v } else { f64::INFINITY }
        })
        .reduce(|| f64::INFINITY, f64::min);
    Row {
        name: name.to_owned(),
        faces,
        best,
        axis_best,
        brute: brute.is_finite().then_some(brute),
        secs,
        source: res[0].source,
    }
}

fn quality(label: &str, opts: &OrientOpts) {
    let set = test_set();
    assert!(set.len() >= 25, "test set has {} models", set.len());
    let rows: Vec<Row> = set
        .into_iter()
        .map(|(name, m)| evaluate(&name, m, opts))
        .collect();
    println!("AM-04 quality, {label}: {} models", rows.len());
    println!(
        "{:<26} {:>7} {:>10} {:>10} {:>8} {:>12} {:>7} source",
        "model", "faces", "best", "axis best", "vs axis", "brute<best/1.02", "secs"
    );
    let (mut le_axis, mut ten, mut within) = (0, 0, 0);
    let (mut asis, mut asis_ten, mut asis_within) = (0, 0, 0);
    for r in &rows {
        let gain = if r.axis_best > 0.0 {
            1.0 - r.best / r.axis_best
        } else {
            0.0
        };
        println!(
            "{:<26} {:>7} {:>10.5} {:>10.5} {:>7.1}% {:>12} {:>7.2} {:?}",
            r.name,
            r.faces,
            r.best,
            r.axis_best,
            100.0 * gain,
            r.brute.map_or("none".to_owned(), |b| format!("{b:.5}")),
            r.secs,
            r.source
        );
        if r.best <= r.axis_best * (1.0 + 1e-12) + 1e-15 {
            le_axis += 1;
        }
        if r.best <= 0.9 * r.axis_best {
            ten += 1;
        }
        if r.brute.is_none() {
            within += 1;
        }
        if !r.name.ends_with("@rot") {
            asis += 1;
            asis_ten += usize::from(r.best <= 0.9 * r.axis_best);
            asis_within += usize::from(r.brute.is_none());
        }
    }
    println!(
        "{label}, as built / as given only: ≥ 10 % lower on {asis_ten}/{asis}, within 2 % on {asis_within}/{asis}"
    );
    let n = rows.len();
    println!(
        "{label}: score ≤ best axis on {le_axis}/{n}, ≥ 10 % lower on {ten}/{n} ({:.0} %), within 2 % of the brute force on {within}/{n} ({:.0} %)",
        100.0 * ten as f64 / n as f64,
        100.0 * within as f64 / n as f64
    );
    assert_eq!(le_axis, n, "{label}: worse than the best axis orientation");
    assert!(10 * ten >= 4 * n, "{label}: ≥ 10 % lower on only {ten}/{n}");
    assert!(
        10 * within >= 9 * n,
        "{label}: within 2 % on only {within}/{n}"
    );
}

#[test]
fn done_when_1_2_min_support_fff_on_the_test_set() {
    quality(
        "Min supports, FFF (KCM)",
        &fff_opts(OrientPreset::MinSupport),
    );
}

#[test]
fn done_when_1_2_min_support_elevated_on_the_test_set() {
    quality(
        "Min supports, elevated (Mars 3 Pro)",
        &elevated_opts(OrientPreset::MinSupport),
    );
}

#[test]
fn done_when_1_2_surface_quality_fff_on_the_test_set() {
    quality(
        "Surface quality, FFF (KCM)",
        &fff_opts(OrientPreset::SurfaceQuality),
    );
}

// ---- Done-when 3 -----------------------------------------------------------------------------

fn fingerprint(r: &[OrientResult]) -> Vec<u64> {
    let mut v = Vec::new();
    for x in r {
        let t = &x.terms;
        for f in [
            x.rotation.x,
            x.rotation.y,
            x.rotation.z,
            x.rotation.w,
            x.score,
            t.support,
            t.overhang,
            t.height,
            t.contact,
            t.cosmetic,
            t.staircase,
            t.guards,
            t.peel,
            t.suction,
            t.trapped,
            x.metrics.overhang_area,
            x.metrics.support.as_ref().map_or(-1.0, |s| s.volume),
        ] {
            v.push(f.to_bits());
        }
    }
    v
}

#[test]
fn done_when_3_identical_across_runs_and_thread_counts() {
    let models: Vec<(String, IndexedMesh)> = synthetic_models()
        .into_iter()
        .filter(|(n, _)| {
            [
                "mushroom@rot",
                "t_shape@rot",
                "overhang_ladder",
                "cup",
                "arch@rot",
            ]
            .contains(&n.as_str())
        })
        .collect();
    assert_eq!(models.len(), 5);
    let fff = fff_opts(OrientPreset::MinSupport);
    let mut resin = OrientOpts::for_machine(
        &machine(MARS),
        &AnalysisSettings::for_machine(&machine(MARS)),
        OrientPreset::Resin,
    );
    resin.n_results = 5;
    for (name, m) in models {
        let s = spatial(m);
        // The Resin preset (AM-15 terms, slow on one thread) on two of the models.
        let presets: Vec<&OrientOpts> = if ["cup", "mushroom@rot"].contains(&name.as_str()) {
            vec![&fff, &resin]
        } else {
            vec![&fff]
        };
        for o in presets {
            let run = |threads: usize| {
                rayon::ThreadPoolBuilder::new()
                    .num_threads(threads)
                    .build()
                    .unwrap()
                    .install(|| optimize_orientation(&s, o, None, &ctx()).unwrap())
            };
            let a = fingerprint(&run(1));
            let b = fingerprint(&run(4));
            let c = fingerprint(&run(16));
            let d = fingerprint(&run(16));
            assert!(!a.is_empty());
            assert_eq!(a, b, "{name}: 1 vs 4 threads");
            assert_eq!(a, c, "{name}: 1 vs 16 threads");
            assert_eq!(c, d, "{name}: two runs");
        }
    }
}

// ---- Done-when 4 -----------------------------------------------------------------------------

#[test]
fn done_when_4_timing_100k_and_1m_tris_min_support() {
    let opts = fff_opts(OrientPreset::MinSupport);
    for (size, budget) in [
        (BenchSize::K100, Duration::from_secs(2)),
        (BenchSize::M1, Duration::from_secs(20)),
    ] {
        let m = benchmark_sphere(size, 7);
        let tris = m.face_count();
        let t0 = Instant::now();
        let s = spatial(m);
        let index = t0.elapsed();
        let t1 = Instant::now();
        let res = optimize_orientation(&s, &opts, None, &ctx()).unwrap();
        let wall = t1.elapsed();
        println!(
            "AM-04 timing: {tris} tris, Min supports (FFF): optimise {:.3} s (index {:.3} s), best {:.5} from {:?}, {} results",
            wall.as_secs_f64(),
            index.as_secs_f64(),
            res[0].score,
            res[0].source,
            res.len()
        );
        if strict_timing() {
            assert!(wall < budget, "{tris} tris: {wall:?} ≥ {budget:?}");
        }
    }
}

#[test]
fn optimisation_is_a_cancellable_job_with_progress() {
    let s = spatial(benchmark_sphere(BenchSize::K100, 3));
    let token = CancelToken::new();
    token.cancel();
    let r = optimize_orientation(
        &s,
        &fff_opts(OrientPreset::MinSupport),
        None,
        &JobCtx::with_token(token),
    );
    assert!(matches!(r, Err(amg_am::AmError::Cancelled)));
}

// ---- reuse of the AM-02 metrics, presets, guards, cosmetic faces -----------------------------

#[test]
fn the_score_reuses_the_am02_metrics() {
    for (name, m) in synthetic_models().into_iter().take(12) {
        let s = spatial(m.clone());
        let opts = fff_opts(OrientPreset::MinSupport);
        let sc = OrientScorer::new(&s, &opts, &ctx()).unwrap();
        let total: f64 = (0..m.face_count())
            .map(|f| m.face_area(FaceId(f as u32)))
            .sum();
        for (k, d) in fibonacci_sphere(24).into_iter().enumerate() {
            let rot = rotation_for(d);
            let (score, terms) = sc.score_dir(d, &ctx()).unwrap();
            let r = score_orientation(&s, rot, &opts, &ctx()).unwrap();
            assert_eq!(score.to_bits(), r.score.to_bits(), "{name} #{k}");
            let p = Placement {
                rotation: rot,
                xy: DVec2::ZERO,
                z: ZMode::OnPlate { elevation: 0.0 },
            };
            let rep =
                analyze_overhang(&s, &effective_transform(&m, &p), &opts.analysis, &ctx()).unwrap();
            let met = &rep.metrics;
            assert_eq!(r.metrics, *met, "{name} #{k}");
            let rel = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
            assert!(
                rel(terms.overhang * total, met.overhang_projected_area),
                "{name} #{k}"
            );
            let sup = met.support.as_ref().unwrap().volume;
            assert!(
                rel(terms.support * sc.reference_volume(), sup),
                "{name} #{k}"
            );
            let diag = m.aabb().size().length();
            assert!(rel(terms.height * diag, met.height), "{name} #{k}");
        }
    }
}

#[test]
fn presets_have_the_note_weights_and_change_the_choice() {
    let w = OrientPreset::MinSupport.weights();
    assert_eq!(
        [
            w.support_volume,
            w.overhang_area,
            w.height,
            w.contact,
            w.cosmetic,
            w.staircase
        ],
        [1.0, 0.5, 0.1, 0.3, 1.0, 0.0]
    );
    let w = OrientPreset::MinHeight.weights();
    assert_eq!(
        [
            w.support_volume,
            w.overhang_area,
            w.height,
            w.contact,
            w.cosmetic,
            w.staircase
        ],
        [0.3, 0.2, 1.0, 0.3, 0.5, 0.0]
    );
    let w = OrientPreset::SurfaceQuality.weights();
    assert_eq!(
        [
            w.support_volume,
            w.overhang_area,
            w.height,
            w.contact,
            w.cosmetic,
            w.staircase
        ],
        [0.5, 0.3, 0.1, 0.2, 3.0, 0.5]
    );
    let w = OrientPreset::Resin.weights();
    assert_eq!(
        [
            w.support_volume,
            w.overhang_area,
            w.height,
            w.contact,
            w.cosmetic,
            w.staircase
        ],
        [1.0, 0.5, 0.3, 0.0, 2.0, 0.0]
    );
    assert_eq!([w.peel, w.suction, w.trapped], [0.5, 2.0, 1.0]);

    // A tall thin post with a small side ledge: Min height lays it down, Min supports keeps
    // it standing on its foot (no support at all).
    let post =
        overhang_shapes::box_union(&[(DVec3::new(0.0, 0.0, 0.0), DVec3::new(10.0, 10.0, 60.0))]);
    let s = spatial(post);
    let h = optimize_orientation(&s, &fff_opts(OrientPreset::MinHeight), None, &ctx()).unwrap();
    assert!(h[0].metrics.height < 10.0 + 1e-9, "{}", h[0].metrics.height);
    let ms = optimize_orientation(&s, &fff_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    assert_eq!(ms[0].metrics.support.as_ref().unwrap().volume, 0.0);
}

#[test]
fn the_t_shape_is_turned_so_that_it_needs_no_support() {
    let s = spatial(overhang_shapes::t_shape());
    let r = optimize_orientation(&s, &fff_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    assert!(r.len() >= 3);
    let best = &r[0];
    assert_eq!(best.metrics.support.as_ref().unwrap().volume, 0.0);
    assert_eq!(best.terms.guards, 0.0);
    // Sorted, distinct by ≥ 2°.
    for w in r.windows(2) {
        assert!(w[0].score <= w[1].score);
    }
    for (i, a) in r.iter().enumerate() {
        for b in &r[i + 1..] {
            assert!(a.build_dir.dot(b.build_dir) < 2f64.to_radians().cos());
        }
    }
    // Upright (as built) needs the 4 000 mm³ of note §3.3.
    let up = score_orientation(
        &s,
        DQuat::IDENTITY,
        &fff_opts(OrientPreset::MinSupport),
        &ctx(),
    )
    .unwrap();
    assert!((up.metrics.support.as_ref().unwrap().volume - 4000.0).abs() < 1e-6);
    assert!(best.score < up.score);
}

#[test]
fn fff_results_stand_on_stable_poses_and_resin_results_need_no_bed_contact() {
    let s = spatial(rotated(&l_bracket(), random_rotation(5)));
    let fff = optimize_orientation(&s, &fff_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    // Results without a guard penalty stand on the bed; the best one has none.
    assert_eq!(fff[0].terms.guards, 0.0);
    for r in fff.iter().filter(|r| r.terms.guards == 0.0) {
        assert_eq!(r.metrics.stable, Some(true), "{:?}", r.source);
        assert!(r.metrics.contact_area >= 1.0);
    }
    let el =
        optimize_orientation(&s, &elevated_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    assert!(el[0].terms.contact == 0.0 || OrientPreset::MinSupport.weights().contact > 0.0);
    assert_eq!(el[0].terms.guards, 0.0);
}

#[test]
fn the_fit_guard_rejects_orientations_that_do_not_fit() {
    // A 320 × 10 × 10 bar does not fit the 220 × 220 × 240 KCM in any orientation (diagonally
    // it needs (320 + 10)/√2 = 233 mm): every result carries the fit guard.
    let bar = overhang_shapes::cuboid(DVec3::ZERO, DVec3::new(320.0, 10.0, 10.0));
    let s = spatial(bar);
    let r = optimize_orientation(&s, &fff_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    assert!(r[0].terms.guards >= GUARD_PENALTY);
    // A 250 mm bar is too tall standing (> 240) and fits lying diagonally (184 mm).
    let bar = overhang_shapes::cuboid(DVec3::ZERO, DVec3::new(250.0, 10.0, 10.0));
    let s = spatial(bar);
    let r = optimize_orientation(&s, &fff_opts(OrientPreset::MinSupport), None, &ctx()).unwrap();
    assert_eq!(r[0].terms.guards, 0.0);
    assert!(r[0].metrics.height <= 10.0 + 1e-9);
}

#[test]
fn cosmetic_faces_keep_support_off_them() {
    // Shelf upright: the support under the top plate stands on the base's top face.
    let m = overhang_shapes::shelf();
    let base_top: Vec<FaceId> = (0..m.face_count() as u32)
        .map(FaceId)
        .filter(|&f| {
            let n = m.face_normal(f);
            let c = m.tris[f.0 as usize].map(|i| m.positions[i as usize]);
            n.z > 0.999 && c.iter().all(|p| (p.z - 5.0).abs() < 1e-9)
        })
        .collect();
    assert!(!base_top.is_empty());
    let s = spatial(m.clone());
    let mut o = fff_opts(OrientPreset::SurfaceQuality);
    let plain = score_orientation(&s, DQuat::IDENTITY, &o, &ctx()).unwrap();
    assert_eq!(plain.terms.cosmetic, 0.0);
    o.cosmetic_faces = base_top;
    let up = score_orientation(&s, DQuat::IDENTITY, &o, &ctx()).unwrap();
    // All 875 mm² of the base top (outside the post) carry support.
    assert!(
        (up.terms.cosmetic - 1.0).abs() < 1e-6,
        "{}",
        up.terms.cosmetic
    );
    let r = optimize_orientation(&s, &o, None, &ctx()).unwrap();
    assert_eq!(r[0].terms.cosmetic, 0.0);
    assert!(r[0].score < up.score);

    // T upright: the bar's underside is an overhang; marked cosmetic it is avoided.
    let t = overhang_shapes::t_shape();
    let under: Vec<FaceId> = (0..t.face_count() as u32)
        .map(FaceId)
        .filter(|&f| {
            t.face_normal(f).z < -0.999 && t.positions[t.tris[f.0 as usize][0] as usize].z > 1.0
        })
        .collect();
    let s = spatial(t);
    let mut o = fff_opts(OrientPreset::SurfaceQuality);
    o.cosmetic_faces = under;
    let up = score_orientation(&s, DQuat::IDENTITY, &o, &ctx()).unwrap();
    assert!((up.terms.cosmetic - 1.0).abs() < 1e-9);
    let r = optimize_orientation(&s, &o, None, &ctx()).unwrap();
    assert_eq!(r[0].terms.cosmetic, 0.0);
}

#[test]
fn the_resin_preset_adds_the_am15_terms_and_avoids_cups() {
    // The cup of AM-15 Done-when 4: upright it is a suction cup, upside down it traps resin;
    // the Resin preset must avoid both (sideways / tilted).
    let s = spatial(resin_shapes::cup(12.0, 10.0, 20.0, 2.0, 64));
    let m = machine(MARS);
    let o = OrientOpts::for_machine(&m, &AnalysisSettings::for_machine(&m), OrientPreset::Resin);
    assert!(o.elevated && o.resin.is_some() && o.elevation > 0.0);
    let r = optimize_orientation(&s, &o, None, &ctx()).unwrap();
    let best = &r[0];
    let up = score_orientation(&s, DQuat::IDENTITY, &o, &ctx()).unwrap();
    let down =
        score_orientation(&s, DQuat::from_rotation_x(std::f64::consts::PI), &o, &ctx()).unwrap();
    println!(
        "best {:?}\nupright {:?}\nupside down {:?}",
        best.terms, up.terms, down.terms
    );
    assert!(up.terms.suction > 1.0, "{:?}", up.terms);
    assert!(down.terms.trapped > 1.0, "{:?}", down.terms);
    let cups = |t: &amg_am::orient::OrientTerms| t.suction + t.trapped;
    assert!(cups(&best.terms) < 0.5 * cups(&down.terms).min(cups(&up.terms)));
    assert!(best.score < up.score && best.score < down.score);
    // The resin terms are part of the score.
    let t = &best.terms;
    let w = OrientPreset::Resin.weights();
    let expect = w.support_volume * t.support
        + w.overhang_area * t.overhang
        + w.height * t.height
        + w.cosmetic * t.cosmetic
        + w.peel * t.peel
        + w.suction * t.suction
        + w.trapped * t.trapped
        + t.guards;
    assert!((best.score - expect).abs() < 1e-12);
}

#[test]
fn build_direction_and_rotation_agree_and_yaw_is_free() {
    let s = spatial(gusset_bracket());
    let o = fff_opts(OrientPreset::MinSupport);
    let r = optimize_orientation(&s, &o, None, &ctx()).unwrap();
    for x in &r {
        assert!((build_dir_of(x.rotation) - x.build_dir).length() < 1e-9);
        let yawed = DQuat::from_rotation_z(0.9) * x.rotation;
        let y = score_orientation(&s, yawed, &o, &ctx()).unwrap();
        assert!((y.score - x.score).abs() <= 1e-9 * x.score.abs().max(1.0));
    }
}

#[test]
fn invalid_options_are_refused() {
    let s = spatial(wedge());
    let mut o = fff_opts(OrientPreset::MinSupport);
    o.analysis.support = None;
    assert!(matches!(
        optimize_orientation(&s, &o, None, &ctx()),
        Err(amg_am::AmError::InvalidOption(_))
    ));
    let mut o = fff_opts(OrientPreset::MinSupport);
    o.weights.height = -1.0;
    assert!(optimize_orientation(&s, &o, None, &ctx()).is_err());
    let mut o = fff_opts(OrientPreset::MinSupport);
    o.backend = amg_mesh::ComputeBackend::Gpu;
    assert!(optimize_orientation(&s, &o, None, &ctx()).is_err());
}
