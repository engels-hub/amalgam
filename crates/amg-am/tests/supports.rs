//! AM-08 support preview (S16, note §3.4) on the test set:
//! - every support point is connected to the plate (raft) or the part;
//! - no branch (tips, branches, bases, foot tips) leans more than α from vertical;
//! - the preview supports do not intersect the part (MESH-19 on part + supports);
//! - the support volume is within 2× of the AM-02 estimate;
//! - a 100 k-tri model takes < 3 s;
//! - determinism, cancel, the export geometry (tips into the part), the resin raft.
//!
//! The test set is the AM-04 one: synthetic brackets, bridges, mushrooms, T, shelf, ladder,
//! arch, hook, cup, cone, sphere, … as built and in seeded random rotations, plus closed
//! thingi10k corpus models, each prepared for the KE (FFF, on the plate) and the Mars 3 Pro
//! (resin, lifted 5 mm, raft). Corpus files that are un-fetched git-LFS pointers are skipped
//! unless `AMG_REQUIRE_TESTDATA=1`. Timings are printed always and asserted only under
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
use std::time::Instant;

use amg_am::AmError;
use amg_am::machine::{Machine, MachineKey, MachineLibrary};
use amg_am::overhang::{
    AnalysisSettings, FaceClass, OverhangOpts, analyze_overhang, classify_faces,
};
use amg_am::place::{Placement, ZMode, effective_transform};
use amg_am::supports::{
    Foot, PointKind, SegmentKind, SupportTree, TreeOpts, Unsupported, generate_supports,
};
use amg_core::Transform;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, read_mesh};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial, SelfIntersectOpts, self_intersections};
use orient_shapes::*;

const KE: &str = "builtin:creality/ender-3-v3-ke";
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

// ---- test set (the AM-04 one) ------------------------------------------------------------------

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

// ---- helpers ---------------------------------------------------------------------------------

/// The item at the bed centre with `rotation`, dropped (FFF) or lifted (resin).
fn place(m: &IndexedMesh, mach: &Machine, rotation: DQuat) -> Transform {
    let elevation = match &mach.process {
        amg_am::machine::ProcessParams::Resin(r) => r.default_elevation,
        _ => 0.0,
    };
    let p = Placement {
        rotation,
        xy: mach.volume.centre(),
        z: ZMode::OnPlate { elevation },
    };
    effective_transform(m, &p)
}

fn opts_for(mach: &Machine) -> TreeOpts {
    TreeOpts::for_machine(mach, &AnalysisSettings::for_machine(mach))
}

/// The part in the plate frame.
fn plate_mesh(m: &IndexedMesh, t: &Transform) -> IndexedMesh {
    let pos = m.positions.iter().map(|&p| t.transform_point3(p)).collect();
    IndexedMesh::new(pos, m.tris.clone()).unwrap()
}

/// MESH-19 face pairs between the part and the supports.
fn part_support_pairs(part: &IndexedMesh, supports: &IndexedMesh) -> usize {
    let mut all = part.clone();
    all.append(supports).unwrap();
    let s = MeshSpatial::build(Arc::new(all), &BvhOpts::default(), &ctx()).unwrap();
    let pairs = self_intersections(&s, &SelfIntersectOpts::default(), &ctx()).unwrap();
    let nf = part.tris.len() as u32;
    pairs
        .iter()
        .filter(|[a, b]| (a.0 < nf) != (b.0 < nf))
        .count()
}

/// Done-when 1–3 on one tree; returns the problems found (empty = pass).
fn check_tree(name: &str, part: &IndexedMesh, tree: &SupportTree, alpha: f64) -> Vec<String> {
    let mut bad = Vec::new();
    // 1. connected
    for p in &tree.points {
        match tree.foot_of(p) {
            None => bad.push(format!("{name}: point at {:?} not connected", p.contact)),
            Some((n, Foot::Plate { .. })) => {
                let z = tree.nodes[n as usize].position.z;
                if z < tree.ground - 1e-9 {
                    bad.push(format!("{name}: plate foot below the ground ({z})"));
                }
            }
            Some((_, Foot::Part { point, .. })) => {
                if part.aabb().size().length() > 0.0 && !point.is_finite() {
                    bad.push(format!("{name}: bad part foot"));
                }
            }
        }
    }
    // 2. angles
    for s in tree.segments() {
        let a = s.angle_from_vertical();
        if a > alpha + 1e-9 {
            bad.push(format!(
                "{name}: {:?} segment at {:.4}° > α",
                s.kind,
                a.to_degrees()
            ));
        }
    }
    // Unsupported points are all counted, by reason.
    let st = &tree.stats;
    if st.no_room + st.blocked != st.unsupported || st.unsupported != tree.unsupported.len() {
        bad.push(format!("{name}: unsupported counts disagree: {st:?}"));
    }
    // 3. MESH-19
    let pairs = part_support_pairs(part, &tree.mesh);
    if pairs > 0 {
        bad.push(format!(
            "{name}: {pairs} part/support intersecting face pairs"
        ));
    }
    bad
}

struct Row {
    name: String,
    points: usize,
    unsupported: usize,
    no_room: usize,
    contacts: usize,
    volume: f64,
    estimate: f64,
    envelope: f64,
    secs: f64,
}

/// The tree's envelope: the AM-02 column integral sampled at the tree's support points. Every
/// `Overhang` face (the faces AM-02 counts) gives its projected area to the nearest support
/// point on an `Overhang` face, and each point contributes that area × its drop (to the first
/// surface below, else the plate). Points on faces AM-02 does not count (the bottom of a lifted
/// resin part) and islands are left out, so both sides measure the same faces.
fn envelope(
    m: &IndexedMesh,
    t: &Transform,
    part: &IndexedMesh,
    tree: &SupportTree,
    ov: &OverhangOpts,
) -> f64 {
    let (class, _) = classify_faces(m, t, ov, &ctx()).unwrap();
    let on_overhang =
        |f: Option<amg_mesh::FaceId>| f.is_some_and(|f| class[f.0 as usize] == FaceClass::Overhang);
    let pts: Vec<DVec3> = tree
        .points
        .iter()
        .filter(|p| on_overhang(p.face))
        .map(|p| p.contact)
        .chain(
            tree.unsupported
                .iter()
                .filter(|u| on_overhang(u.face))
                .map(|u| u.contact),
        )
        .collect();
    if pts.is_empty() {
        return 0.0;
    }
    let s = MeshSpatial::build(Arc::new(part.clone()), &BvhOpts::default(), &ctx()).unwrap();
    let drop: Vec<f64> = pts
        .iter()
        .map(|&c| {
            let o = c - DVec3::Z * 1e-6;
            let ray = amg_core::Ray3 {
                origin: o,
                dir: amg_core::Dir3::NEG_Z,
            };
            c.z - s.ray_cast(&ray, o.z).map_or(0.0, |h| o.z - h.t)
        })
        .collect();
    let mut v = 0.0;
    for (f, tri) in part.tris.iter().enumerate() {
        if class[f] != FaceClass::Overhang {
            continue;
        }
        let [a, b, c] = tri.map(|i| part.positions[i as usize]);
        let n = (b - a).cross(c - a);
        let proj = 0.5 * (-n.z).max(0.0);
        let cen = (a + b + c) / 3.0;
        let k = (0..pts.len())
            .min_by(|&i, &j| {
                (pts[i] - cen)
                    .length_squared()
                    .total_cmp(&(pts[j] - cen).length_squared())
            })
            .unwrap();
        v += proj * drop[k];
    }
    v
}

fn run_set(label: &str, key: &str) -> Vec<Row> {
    let mach = machine(key);
    let opts = opts_for(&mach);
    let settings = AnalysisSettings::for_machine(&mach);
    let ov = OverhangOpts::from_settings(&settings, &mach);
    let mut rows = Vec::new();
    let mut problems: Vec<String> = Vec::new();
    for (name, m) in test_set() {
        let t = place(&m, &mach, DQuat::IDENTITY);
        let t0 = Instant::now();
        let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
        let secs = t0.elapsed().as_secs_f64();
        let part = plate_mesh(&m, &t);
        problems.extend(check_tree(&name, &part, &tree, opts.critical_angle));
        let s = MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx()).unwrap();
        let est = analyze_overhang(&s, &t, &ov, &ctx())
            .unwrap()
            .metrics
            .support
            .map_or(0.0, |e| e.volume);
        let env = envelope(&m, &t, &part, &tree, &ov);
        rows.push(Row {
            envelope: env,
            name,
            points: tree.stats.points,
            unsupported: tree.stats.unsupported,
            no_room: tree
                .unsupported
                .iter()
                .filter(|u| u.reason == Unsupported::NoRoomForTip)
                .count(),
            contacts: tree.stats.contacts,
            volume: tree.stats.volume,
            estimate: est,
            secs,
        });
    }
    println!("== {label} ==");
    println!(
        "{:<28} {:>6} {:>5} {:>6} {:>11} {:>11} {:>7} {:>11} {:>7} {:>7}",
        "model",
        "points",
        "unsup",
        "contac",
        "tree mm³",
        "AM-02 mm³",
        "ratio",
        "envel mm³",
        "env/AM02",
        "s"
    );
    for r in &rows {
        println!(
            "{:<28} {:>6} {:>5} {:>6} {:>11.1} {:>11.1} {:>7.3} {:>11.1} {:>7.3} {:>7.3}",
            r.name,
            r.points,
            r.unsupported,
            r.contacts,
            r.volume,
            r.estimate,
            if r.estimate > 0.0 {
                r.volume / r.estimate
            } else {
                f64::NAN
            },
            r.envelope,
            if r.estimate > 0.0 {
                r.envelope / r.estimate
            } else {
                f64::NAN
            },
            r.secs
        );
    }
    let no_room: usize = rows.iter().map(|r| r.no_room).sum();
    println!("unsupported points without room for a tip: {no_room}");
    // Done-when (amended 2026-12-04): the tree's envelope is within 2× of the AM-02 estimate
    // on every model where both measure something; the material volume is reported next to
    // it (a tree is sparse).
    for r in rows.iter().filter(|r| r.estimate > 0.0 && r.envelope > 0.0) {
        let q = r.envelope / r.estimate;
        if !(0.5..=2.0).contains(&q) {
            problems.push(format!(
                "{}: envelope {:.1} vs AM-02 {:.1} mm³ ({q:.3}×)",
                r.name, r.envelope, r.estimate
            ));
        }
    }
    assert!(problems.is_empty(), "{label}:\n{}", problems.join("\n"));
    rows
}

// ---- Done-when -------------------------------------------------------------------------------

#[test]
fn done_when_fff_test_set_connected_within_alpha_and_clear_of_the_part() {
    let rows = run_set("FFF (KE, on the plate)", KE);
    let sup: usize = rows.iter().map(|r| r.points).sum();
    let uns: usize = rows.iter().map(|r| r.unsupported).sum();
    let share = uns as f64 / (sup + uns) as f64;
    println!(
        "supported {sup}, unsupported {uns} ({:.1} %)",
        100.0 * share
    );
    // Regression bound (measured 16.6 %, mostly two corpus models with crevices).
    assert!(share <= 0.20, "{share}");
}

#[test]
fn done_when_resin_test_set_connected_within_alpha_and_clear_of_the_part() {
    let rows = run_set("Resin (Mars 3 Pro, lifted 5 mm, raft)", MARS);
    let sup: usize = rows.iter().map(|r| r.points).sum();
    let uns: usize = rows.iter().map(|r| r.unsupported).sum();
    let share = uns as f64 / (sup + uns) as f64;
    println!(
        "supported {sup}, unsupported {uns} ({:.1} %)",
        100.0 * share
    );
    // Regression bound (measured 4.3 %).
    assert!(share <= 0.06, "{share}");
}

#[test]
fn done_when_timing_100k_tris_under_3_s() {
    // The MESH-28 benchmark sphere scaled to r = 30 mm (100 820 tris), on both machines.
    let m = scaled(&benchmark_sphere(BenchSize::K100, 7), 3.0);
    for key in [KE, MARS] {
        let mach = machine(key);
        let opts = opts_for(&mach);
        let t = place(&m, &mach, DQuat::IDENTITY);
        let _ = generate_supports(&m, &t, &opts, &ctx()).unwrap();
        let t0 = Instant::now();
        let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
        let secs = t0.elapsed().as_secs_f64();
        println!(
            "{key}: {} tris, {} points, {} unsupported, {} triangles, {:.3} s (points {:?}, tree {:?}, mesh {:?})",
            m.tris.len(),
            tree.stats.points,
            tree.stats.unsupported,
            tree.stats.triangles,
            secs,
            tree.stats.timings[0],
            tree.stats.timings[1],
            tree.stats.timings[2]
        );
        if strict_timing() {
            assert!(secs < 3.0, "{key}: {secs:.3} s");
        }
    }
}

// ---- behaviour -------------------------------------------------------------------------------

#[test]
fn a_shelf_gets_a_grid_of_tips_merged_into_trees_on_the_plate() {
    let mach = machine(KE);
    let opts = opts_for(&mach);
    let m = overhang_shapes::shelf();
    let t = place(&m, &mach, DQuat::IDENTITY);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    assert!(tree.stats.points > 20, "{:?}", tree.stats);
    // Three points sit within the branch clearance of the post: no room for a tip there.
    assert!(tree.stats.unsupported <= 3, "{:?}", tree.unsupported);
    assert!(
        tree.unsupported
            .iter()
            .all(|u| u.reason == Unsupported::NoRoomForTip)
    );
    assert!(tree.stats.merges > 0);
    assert!(tree.stats.plate_feet < tree.stats.points);
    assert!(tree.raft.is_none() && !tree.elevated);
    assert!(tree.points.iter().all(|p| p.kind != PointKind::Island));
}

#[test]
fn a_resin_part_stands_on_a_raft_and_its_bottom_is_supported() {
    let mach = machine(MARS);
    let opts = opts_for(&mach);
    let m = overhang_shapes::cuboid(DVec3::ZERO, DVec3::new(20.0, 10.0, 5.0));
    let t = place(&m, &mach, DQuat::IDENTITY);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    assert!(tree.elevated);
    let raft = tree.raft.as_ref().expect("raft");
    assert!((tree.ground - 1.0).abs() < 1e-12);
    // The flat bottom (lifted 5 mm) is sampled on the 2.5 mm grid: 8 × 4 points, plus its
    // lowest vertex (a corner, the plateau's island) which no grid point is close to.
    let grid = tree
        .points
        .iter()
        .filter(|p| p.kind == PointKind::Overhang)
        .count();
    assert_eq!(grid, 32, "{:?}", tree.stats);
    assert_eq!(tree.stats.points, 33, "{:?}", tree.stats);
    assert_eq!(tree.stats.unsupported, 0);
    assert!(tree.stats.raft_volume > 0.0);
    // The raft covers every foot.
    let inside = |p: DVec2| {
        raft.iter()
            .zip(raft.iter().cycle().skip(1))
            .all(|(a, b)| (*b - *a).perp_dot(p - *a) >= -1e-9)
    };
    for n in &tree.nodes {
        if matches!(n.foot, Some(Foot::Plate { .. })) {
            assert!(inside(n.position.truncate()));
            assert!((n.position.z - (tree.ground + opts.base_height)).abs() < 1e-9);
        }
    }
    let part = plate_mesh(&m, &t);
    assert!(check_tree("lifted box", &part, &tree, opts.critical_angle).is_empty());
}

#[test]
fn a_low_resin_part_gets_no_raft() {
    let mach = machine(MARS);
    let opts = opts_for(&mach);
    let m = overhang_shapes::shelf();
    let p = Placement {
        rotation: DQuat::IDENTITY,
        xy: mach.volume.centre(),
        z: ZMode::OnPlate { elevation: 0.0 },
    };
    let t = effective_transform(&m, &p);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    assert!(tree.raft.is_none() && tree.raft_skipped && !tree.elevated);
    assert_eq!(tree.ground, 0.0);
}

#[test]
fn overhangs_above_the_part_land_on_it() {
    // A plate with a roof above it (stacked overhang): the roof's supports stand on the slab.
    let m = overhang_shapes::box_union(&[
        (DVec3::new(0.0, 0.0, 0.0), DVec3::new(30.0, 30.0, 3.0)),
        (DVec3::new(0.0, 0.0, 3.0), DVec3::new(3.0, 30.0, 20.0)),
        (DVec3::new(0.0, 0.0, 20.0), DVec3::new(30.0, 30.0, 23.0)),
    ]);
    let mach = machine(KE);
    let opts = opts_for(&mach);
    let t = place(&m, &mach, DQuat::IDENTITY);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    assert!(tree.stats.part_feet > 0, "{:?}", tree.stats);
    let part = plate_mesh(&m, &t);
    let bad = check_tree("roof", &part, &tree, opts.critical_angle);
    assert!(bad.is_empty(), "{bad:?}");
    let foot_tips = tree
        .segments()
        .iter()
        .filter(|s| s.kind == SegmentKind::FootTip)
        .count();
    assert_eq!(foot_tips, tree.stats.part_feet);
}

#[test]
fn islands_get_a_point_at_their_lowest_vertex() {
    // A cone pointing down (tip at the bottom, lifted): its tip is an island even though the
    // steep sides need no support.
    let m = resin_shapes::revolve(&[(0.0, 0.0), (5.0, 30.0), (0.0, 30.0)], 48, 0.0, 0.0);
    let mach = machine(MARS);
    let opts = opts_for(&mach);
    let t = place(&m, &mach, DQuat::IDENTITY);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    let islands: Vec<_> = tree
        .points
        .iter()
        .filter(|p| p.kind == PointKind::Island)
        .collect();
    assert_eq!(islands.len(), 1, "{:?}", tree.stats);
    let lowest = t.transform_point3(DVec3::ZERO);
    assert!((islands[0].contact - lowest).length() < 1e-9);
    assert_eq!(islands[0].axis, DVec3::NEG_Z);
}

#[test]
fn the_export_mesh_reaches_into_the_part() {
    let mach = machine(MARS);
    let opts = opts_for(&mach);
    let m = overhang_shapes::t_shape();
    let t = place(&m, &mach, DQuat::IDENTITY);
    let tree = generate_supports(&m, &t, &opts, &ctx()).unwrap();
    let ex = tree.export_mesh();
    assert_eq!(ex.tris.len(), tree.mesh.tris.len());
    let part = plate_mesh(&m, &t);
    assert!(part_support_pairs(&part, &tree.mesh) == 0);
    // Every tip now overlaps the part: the export touches it, the preview does not.
    assert!(part_support_pairs(&part, &ex) > 0);
    let s = MeshSpatial::build(Arc::new(part), &BvhOpts::default(), &ctx()).unwrap();
    s.prepare_winding(&ctx()).unwrap();
    for p in &tree.points {
        let inside = p.contact - p.axis * (opts.contact_depth * 0.5);
        assert!(s.is_inside(inside), "{:?}", p.contact);
    }
    assert!(tree.stats.volume > 0.0);
}

#[test]
fn identical_across_runs_and_thread_counts() {
    let mach = machine(MARS);
    let opts = opts_for(&mach);
    let models = [
        mushroom(),
        rotated(&hook(), random_rotation(7)),
        scaled(&benchmark_sphere(BenchSize::K100, 3), 2.0),
    ];
    for m in &models {
        let t = place(m, &mach, DQuat::IDENTITY);
        let fp = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .unwrap();
            pool.install(|| {
                let tree = generate_supports(m, &t, &opts, &ctx()).unwrap();
                (
                    tree.mesh.content_hash(),
                    tree.stats.volume.to_bits(),
                    tree.stats.points,
                )
            })
        };
        let a = fp(1);
        assert_eq!(a, fp(4));
        assert_eq!(a, fp(16));
        assert_eq!(a, fp(4));
    }
}

#[test]
fn generation_is_a_cancellable_job() {
    let token = CancelToken::new();
    token.cancel();
    let c = JobCtx::with_token(token);
    let mach = machine(KE);
    let m = overhang_shapes::shelf();
    let t = place(&m, &mach, DQuat::IDENTITY);
    let r = generate_supports(&m, &t, &opts_for(&mach), &c);
    assert!(matches!(r, Err(AmError::Cancelled)));
}

#[test]
fn invalid_input_is_refused() {
    let mach = machine(KE);
    let m = overhang_shapes::shelf();
    let mut o = opts_for(&mach);
    o.spacing = -1.0;
    let t = place(&m, &mach, DQuat::IDENTITY);
    assert!(matches!(
        generate_supports(&m, &t, &o, &ctx()),
        Err(AmError::InvalidOption(_))
    ));
    let scaled_t = Transform::from_scale(DVec3::splat(2.0));
    assert!(matches!(
        generate_supports(&m, &scaled_t, &opts_for(&mach), &ctx()),
        Err(AmError::NotRigid)
    ));
    let _ = Unsupported::Blocked;
}
