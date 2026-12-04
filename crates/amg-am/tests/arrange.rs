//! AM-05: arrange (2D) on the plate.
//!
//! Done-when:
//! 1. 50 random corpus items on the KE bed: no overlaps (SAT, spacing ≥ requested − 1e-6), all
//!    inside the volume, plate utilisation within 15 % of an offline best-of-1000-random-orders
//!    reference (`tests/golden/am/arrange_reference.toml`, written by the ignored
//!    `arrange_reference_best_of_1000_random_orders` with `AMG_BLESS=1`).
//! 2. Deterministic (input order, thread count, repeated runs).
//! 3. 100 items < 2 s (asserted under `AMG_STRICT_TIMING=1`, printed always).
//!
//! Corpus files that are un-fetched git-LFS pointers are skipped unless
//! `AMG_REQUIRE_TESTDATA=1`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    missing_docs,
    reason = "tests"
)]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::Arc;
use std::time::Instant;

use amg_am::arrange::{
    Align, ArrangeItem, ArrangeOpts, ArrangeOrder, ArrangeResult, DEFAULT_SPACING_FFF, arrange,
};
use amg_am::machine::{BedShape, BuildVolume, Machine, MachineKey, MachineLibrary};
use amg_am::orient::build_dir_of;
use amg_am::place::{Placement, check_fit, effective_transform, footprint_hull, hulls_overlap};
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::IndexedMesh;
use amg_mesh::corpus::{FileStatus, Manifest, corpus_root, read_mesh};
use rayon::prelude::*;

const KE: &str = "builtin:creality/ender-3-v3-ke";
const SEED_50: u64 = 0x0A05_0050;
const SEED_100: u64 = 0x0A05_0100;
/// Corpus files up to this size (keeps hull extraction and the test fast).
const MAX_FACES: usize = 40_000;
/// Random orders of the offline reference.
const REFERENCE_ORDERS: usize = 1000;

// ------------------------------------------------------------------------------- helpers

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn f(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn quat(&mut self) -> DQuat {
        let z = self.range(-1.0, 1.0);
        let t = self.range(0.0, std::f64::consts::TAU);
        let s = (1.0 - z * z).sqrt();
        DQuat::from_axis_angle(
            DVec3::new(s * t.cos(), s * t.sin(), z),
            self.range(0.0, std::f64::consts::TAU),
        )
    }
    fn shuffle<T>(&mut self, v: &mut [T]) {
        for i in (1..v.len()).rev() {
            let j = self.below(i + 1);
            v.swap(i, j);
        }
    }
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1")
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn ke() -> Machine {
    MachineLibrary::builtin()
        .get(&MachineKey(KE.to_owned()))
        .expect("KE built-in")
        .clone()
}

fn rect_volume(w: f64, d: f64) -> BuildVolume {
    BuildVolume {
        bed: BedShape::Rect {
            size: DVec2::new(w, d),
        },
        height: 200.0,
        exclude: Vec::new(),
        slicer_origin: DVec2::ZERO,
    }
}

/// An axis-aligned box `size` from the origin.
fn boxed(size: DVec3) -> IndexedMesh {
    let p = (0..8u32)
        .map(|i| {
            DVec3::new(
                if i & 1 == 0 { 0.0 } else { size.x },
                if i & 2 == 0 { 0.0 } else { size.y },
                if i & 4 == 0 { 0.0 } else { size.z },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    IndexedMesh::new(p, tris).unwrap()
}

/// A regular `n`-gon prism of radius `r`.
fn prism(n: usize, r: f64, h: f64) -> IndexedMesh {
    let mut pos = Vec::new();
    for z in [0.0, h] {
        for i in 0..n {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            pos.push(DVec3::new(r * a.cos(), r * a.sin(), z));
        }
    }
    pos.push(DVec3::new(0.0, 0.0, 0.0));
    pos.push(DVec3::new(0.0, 0.0, h));
    let (n32, bc, tc) = (n as u32, 2 * n as u32, 2 * n as u32 + 1);
    let mut tris = Vec::new();
    for i in 0..n32 {
        let j = (i + 1) % n32;
        tris.push([i, j, n32 + j]);
        tris.push([i, n32 + j, n32 + i]);
        tris.push([bc, j, i]);
        tris.push([tc, n32 + i, n32 + j]);
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// A plate item for the tests: mesh and current placement.
#[derive(Clone)]
struct Item {
    name: String,
    mesh: Arc<IndexedMesh>,
    base: Placement,
}

fn items_of(list: &[Item]) -> Vec<ArrangeItem> {
    list.iter()
        .enumerate()
        .map(|(k, it)| ArrangeItem::from_mesh(k as u64, &it.mesh, &it.base))
        .collect()
}

/// Checks a result end to end through the stored placements: every placed item's effective
/// transform fits the volume, no two items on a plate are closer than `spacing − 1e-6` (SAT),
/// the build direction and the vertical mode are kept. Returns the smallest gap found.
fn verify(list: &[Item], r: &ArrangeResult, v: &BuildVolume, spacing: f64) -> f64 {
    let mut by_plate: BTreeMap<usize, Vec<(usize, Vec<DVec2>)>> = BTreeMap::new();
    for p in &r.placed {
        let it = &list[p.key as usize];
        let new = p.placement(&it.base);
        assert_eq!(new.z, it.base.z, "{}: vertical mode kept", it.name);
        let (d0, d1) = (build_dir_of(it.base.rotation), build_dir_of(new.rotation));
        assert!(
            (d0 - d1).length() < 1e-12,
            "{}: build direction kept",
            it.name
        );
        let t = effective_transform(&it.mesh, &new);
        let fit = check_fit(&it.mesh, &t, v, &ctx()).unwrap();
        assert!(
            fit.fits,
            "{} on plate {}: outside the volume ({} mm out, {} mm too tall, keep-out {})",
            it.name, p.plate, fit.max_outside_xy, fit.height_excess, fit.hits_exclude
        );
        let hull = footprint_hull(&it.mesh, &t);
        // The reported hull is the footprint at the new placement (same bounding box).
        let bb = |h: &[DVec2]| {
            h.iter()
                .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(a, b), p| {
                    (a.min(*p), b.max(*p))
                })
        };
        let (a, b) = (bb(&hull), bb(&p.hull));
        assert!(
            (a.0 - b.0).length() < 1e-6 && (a.1 - b.1).length() < 1e-6,
            "{}: reported hull {b:?} vs {a:?}",
            it.name
        );
        by_plate
            .entry(p.plate)
            .or_default()
            .push((p.key as usize, hull));
    }
    let mut min_gap = f64::INFINITY;
    for (plate, hulls) in &by_plate {
        for i in 0..hulls.len() {
            for j in i + 1..hulls.len() {
                let (a, b) = (&hulls[i], &hulls[j]);
                assert!(
                    !hulls_overlap(&a.1, &b.1, spacing - 1e-6),
                    "plate {plate}: {} and {} closer than {spacing} mm",
                    list[a.0].name,
                    list[b.0].name
                );
                min_gap = min_gap.min(gap(&a.1, &b.1));
            }
        }
    }
    min_gap
}

/// Distance between two disjoint convex polygons (vertex-to-edge both ways).
fn gap(a: &[DVec2], b: &[DVec2]) -> f64 {
    let seg = |p: DVec2, s: DVec2, e: DVec2| {
        let d = e - s;
        let t = if d.length_squared() > 0.0 {
            ((p - s).dot(d) / d.length_squared()).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p - (s + d * t)).length()
    };
    let one = |p: &[DVec2], q: &[DVec2]| {
        let mut best = f64::INFINITY;
        for x in p {
            for i in 0..q.len() {
                best = best.min(seg(*x, q[i], q[(i + 1) % q.len()]));
            }
        }
        best
    };
    one(a, b).min(one(b, a))
}

// ------------------------------------------------------------------------- corpus items

/// Readable corpus meshes (id, mesh), at most `MAX_FACES` faces each, in manifest order.
fn corpus_pool() -> Option<Vec<(String, IndexedMesh)>> {
    let manifest = Manifest::load().expect("corpus.toml");
    let root = corpus_root();
    let mut out = Vec::new();
    for e in manifest.meshes.iter().filter(|e| e.faces <= MAX_FACES) {
        match e.locate(&root) {
            FileStatus::Ready(p) => {
                if let Ok(m) = read_mesh(&p) {
                    let a = m.aabb();
                    let ext = a.max - a.min;
                    if m.positions.len() >= 4 && ext.min_element() > 1e-3 {
                        out.push((e.id.clone(), m));
                    }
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
    if out.len() < 20 {
        eprintln!(
            "SKIP corpus arrange: only {} corpus meshes available (LFS pointers)",
            out.len()
        );
        return None;
    }
    Some(out)
}

/// `n` random corpus items: drawn without replacement while the pool lasts, each in a random
/// orientation (as if Auto-Orient had chosen it), scaled so that its footprint is 15–70 mm
/// across (and at most 200 mm tall), and placed at a random spot on the bed.
fn random_items(pool: &[(String, IndexedMesh)], n: usize, seed: u64, v: &BuildVolume) -> Vec<Item> {
    let mut rng = Rng(seed);
    let mut order: Vec<usize> = (0..pool.len()).collect();
    rng.shuffle(&mut order);
    let (lo, hi) = v.bed_rect();
    (0..n)
        .map(|k| {
            let (id, m) = &pool[order[k % order.len()]];
            let rot = rng.quat();
            let rotated: Vec<DVec3> = m.positions.iter().map(|p| rot * *p).collect();
            let (rlo, rhi) = rotated
                .iter()
                .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| {
                    (a.min(*p), b.max(*p))
                });
            let ext = rhi - rlo;
            let across = rng.range(15.0, 70.0);
            let s = (across / ext.x.max(ext.y)).min(200.0 / ext.z);
            let scaled =
                IndexedMesh::new(m.positions.iter().map(|p| *p * s).collect(), m.tris.clone())
                    .unwrap();
            let xy = DVec2::new(rng.range(lo.x, hi.x), rng.range(lo.y, hi.y));
            Item {
                name: format!("{id}#{k}"),
                mesh: Arc::new(scaled),
                base: Placement::on_plate(rot, xy),
            }
        })
        .collect()
}

// -------------------------------------------------------------------------- the reference

struct Reference {
    items: Vec<String>,
    best: f64,
}

fn reference_path() -> std::path::PathBuf {
    amg_testkit::golden_dir()
        .join("am")
        .join("arrange_reference.toml")
}

fn read_reference() -> Option<Reference> {
    let text = std::fs::read_to_string(reference_path()).ok()?;
    let v: toml::Table = toml::from_str(&text).expect("arrange_reference.toml parses");
    Some(Reference {
        items: v["items"]
            .as_array()
            .unwrap()
            .iter()
            .map(|s| s.as_str().unwrap().to_owned())
            .collect(),
        best: v["best_utilisation"].as_float().unwrap(),
    })
}

fn names(list: &[Item]) -> Vec<String> {
    list.iter().map(|i| i.name.clone()).collect()
}

// -------------------------------------------------------------------------------- tests

#[test]
fn four_squares_fill_one_plate_and_the_fifth_overflows() {
    let v = rect_volume(220.0, 220.0);
    let list: Vec<Item> = (0..5)
        .map(|k| Item {
            name: format!("box{k}"),
            mesh: Arc::new(boxed(DVec3::new(100.0, 100.0, 10.0))),
            base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(110.0)),
        })
        .collect();
    let opts = ArrangeOpts::default();
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    assert_eq!(r.plates, 2);
    assert_eq!(r.on_plate(0).count(), 4);
    assert_eq!(r.on_plate(1).count(), 1);
    assert_eq!(r.overflowed(), 1);
    assert!(r.unplaced.is_empty());
    let gap = verify(&list, &r, &v, opts.spacing);
    assert!((gap - opts.spacing).abs() < 1e-9, "tight rows: {gap}");
    // The four are centred as a block: 206 mm wide, 7 mm from each edge.
    let mut xs: Vec<f64> = r.on_plate(0).map(|p| p.centre.x).collect();
    xs.sort_by(f64::total_cmp);
    assert!(
        (xs[0] - 57.0).abs() < 1e-9 && (xs[3] - 163.0).abs() < 1e-9,
        "{xs:?}"
    );
    // The overflow plate's single item sits in the centre.
    let last = r.on_plate(1).next().unwrap();
    assert!((last.centre - DVec2::splat(110.0)).length() < 1e-9);
    // Without overflow the fifth is reported, not placed.
    let no = ArrangeOpts {
        overflow: false,
        ..opts
    };
    let r = arrange(&items_of(&list), &v, &[], &no, &ctx()).unwrap();
    assert_eq!(r.plates, 1);
    assert_eq!(r.unplaced.len(), 1);
}

#[test]
fn front_left_alignment_packs_into_the_corner_and_margin_is_kept() {
    let v = rect_volume(220.0, 220.0);
    let list: Vec<Item> = (0..3)
        .map(|k| Item {
            name: format!("box{k}"),
            mesh: Arc::new(boxed(DVec3::new(40.0, 30.0, 10.0))),
            base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(110.0)),
        })
        .collect();
    let opts = ArrangeOpts {
        align: Align::FrontLeft,
        margin: 5.0,
        spacing: 4.0,
        ..ArrangeOpts::default()
    };
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    verify(&list, &r, &v, opts.spacing);
    let (lo, _) = r
        .placed
        .iter()
        .flat_map(|p| p.hull.iter())
        .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(a, b), p| {
            (a.min(*p), b.max(*p))
        });
    assert!((lo - DVec2::splat(5.0)).length() < 1e-9, "{lo:?}");
    // One row, long sides along x (lowest top edge), 4 mm apart.
    let mut c: Vec<DVec2> = r.placed.iter().map(|p| p.centre).collect();
    c.sort_by(|a, b| a.x.total_cmp(&b.x));
    assert!(c.iter().all(|p| (p.y - 20.0).abs() < 1e-9), "{c:?}");
    assert!((c[1].x - c[0].x - 44.0).abs() < 1e-9);
}

#[test]
fn a_long_part_is_turned_to_fit_and_without_rotation_it_does_not() {
    let v = rect_volume(220.0, 220.0);
    let list = vec![Item {
        name: "strip".into(),
        mesh: Arc::new(boxed(DVec3::new(250.0, 10.0, 5.0))),
        base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(110.0)),
    }];
    let opts = ArrangeOpts::default();
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    assert_eq!(r.placed.len(), 1);
    let yaw = r.placed[0].yaw.to_degrees();
    assert!(
        [45.0, 135.0, 225.0, 315.0]
            .iter()
            .any(|a| (yaw - a).abs() < 1e-9),
        "diagonal: {yaw}"
    );
    verify(&list, &r, &v, opts.spacing);
    let fixed = ArrangeOpts {
        rotation_step: None,
        ..opts
    };
    let r = arrange(&items_of(&list), &v, &[], &fixed, &ctx()).unwrap();
    assert!(r.placed.is_empty());
    assert_eq!(r.unplaced, vec![0]);
}

#[test]
fn keep_out_areas_fixed_items_circular_and_non_convex_beds_are_respected() {
    let mut rng = Rng(7);
    let shapes: Vec<IndexedMesh> = vec![
        boxed(DVec3::new(30.0, 18.0, 10.0)),
        prism(7, 14.0, 20.0),
        prism(64, 11.0, 8.0),
        boxed(DVec3::new(12.0, 45.0, 6.0)),
    ];
    let list: Vec<Item> = (0..24)
        .map(|k| Item {
            name: format!("s{k}"),
            mesh: Arc::new(shapes[k % shapes.len()].clone()),
            base: Placement::on_plate(
                DQuat::from_rotation_z(rng.range(0.0, 6.0)),
                DVec2::splat(100.0),
            ),
        })
        .collect();
    let opts = ArrangeOpts {
        spacing: 3.0,
        margin: 2.0,
        ..ArrangeOpts::default()
    };
    // A keep-out corner (Orca bed_exclude_area style) on a 200 × 200 bed.
    let mut v = rect_volume(200.0, 200.0);
    v.exclude = vec![vec![
        DVec2::new(0.0, 0.0),
        DVec2::new(60.0, 0.0),
        DVec2::new(60.0, 40.0),
        DVec2::new(0.0, 40.0),
    ]];
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    assert!(r.unplaced.is_empty());
    verify(&list, &r, &v, opts.spacing);
    for p in &r.placed {
        assert!(
            !hulls_overlap(&p.hull, &v.exclude[0], opts.margin - 1e-6),
            "keep-out margin"
        );
    }
    // Fixed items stay obstacles on the target plate.
    let v = rect_volume(200.0, 200.0);
    let fixed = vec![vec![
        DVec2::new(80.0, 80.0),
        DVec2::new(120.0, 80.0),
        DVec2::new(120.0, 120.0),
        DVec2::new(80.0, 120.0),
    ]];
    let r = arrange(&items_of(&list), &v, &fixed, &opts, &ctx()).unwrap();
    verify(&list, &r, &v, opts.spacing);
    for p in r.on_plate(0) {
        assert!(!hulls_overlap(&p.hull, &fixed[0], opts.spacing - 1e-6));
    }
    // Circular bed.
    let v = BuildVolume {
        bed: BedShape::Circle { diameter: 180.0 },
        ..rect_volume(1.0, 1.0)
    };
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    assert!(r.unplaced.is_empty());
    verify(&list, &r, &v, opts.spacing);
    // A non-convex (L-shaped) bed.
    let v = BuildVolume {
        bed: BedShape::Polygon {
            points: vec![
                DVec2::new(0.0, 0.0),
                DVec2::new(200.0, 0.0),
                DVec2::new(200.0, 90.0),
                DVec2::new(90.0, 90.0),
                DVec2::new(90.0, 200.0),
                DVec2::new(0.0, 200.0),
            ],
        },
        ..rect_volume(1.0, 1.0)
    };
    let r = arrange(&items_of(&list), &v, &[], &opts, &ctx()).unwrap();
    assert!(r.unplaced.is_empty());
    // Both arms of the L are used; the notch is checked exactly.
    assert!(r.on_plate(0).any(|p| p.centre.y > 100.0));
    assert!(r.on_plate(0).any(|p| p.centre.x > 100.0));
    verify(&list, &r, &v, opts.spacing);
}

#[test]
fn an_item_larger_than_the_bed_is_unplaced_and_empty_footprints_too() {
    let v = rect_volume(100.0, 100.0);
    let list = vec![
        Item {
            name: "big".into(),
            mesh: Arc::new(boxed(DVec3::new(150.0, 150.0, 5.0))),
            base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(50.0)),
        },
        Item {
            name: "small".into(),
            mesh: Arc::new(boxed(DVec3::new(10.0, 10.0, 5.0))),
            base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(50.0)),
        },
    ];
    let mut items = items_of(&list);
    items.push(ArrangeItem {
        key: 9,
        hull: Vec::new(),
    });
    let r = arrange(&items, &v, &[], &ArrangeOpts::default(), &ctx()).unwrap();
    assert_eq!(
        r.plates, 1,
        "no plate is opened for an item that never fits"
    );
    assert_eq!(r.placed.len(), 1);
    let mut un = r.unplaced.clone();
    un.sort_unstable();
    assert_eq!(un, vec![0, 9]);
}

#[test]
fn a_cancelled_arrange_stops() {
    let v = rect_volume(220.0, 220.0);
    let list = vec![Item {
        name: "b".into(),
        mesh: Arc::new(boxed(DVec3::splat(10.0))),
        base: Placement::on_plate(DQuat::IDENTITY, DVec2::splat(50.0)),
    }];
    let token = CancelToken::new();
    token.cancel();
    let r = arrange(
        &items_of(&list),
        &v,
        &[],
        &ArrangeOpts::default(),
        &JobCtx::with_token(token),
    );
    assert!(matches!(r, Err(amg_am::AmError::Cancelled)));
}

/// Done-when 1 and 2: 50 random corpus items on the KE bed.
#[test]
fn fifty_random_corpus_items_on_the_ke_bed() {
    let Some(pool) = corpus_pool() else { return };
    let m = ke();
    let v = &m.volume;
    let list = random_items(&pool, 50, SEED_50, v);
    let opts = ArrangeOpts::for_machine(&m);
    assert_eq!(opts.spacing, DEFAULT_SPACING_FFF);
    let items = items_of(&list);
    let t0 = Instant::now();
    let r = arrange(&items, v, &[], &opts, &ctx()).unwrap();
    let secs = t0.elapsed().as_secs_f64();
    assert!(r.unplaced.is_empty(), "unplaced: {:?}", r.unplaced);
    assert_eq!(r.placed.len(), 50);
    let gap = verify(&list, &r, v, opts.spacing);
    assert!(gap >= opts.spacing - 1e-6);
    eprintln!(
        "AM-05 50 corpus items: {} plates ({} overflowed), utilisation {:.4}, min gap {gap:.6} mm, {secs:.3} s",
        r.plates,
        r.overflowed(),
        r.utilisation
    );

    // Utilisation within 15 % of the offline best-of-1000-random-orders reference.
    let reference = read_reference().unwrap_or_else(|| {
        panic!(
            "{} is missing: run `AMG_BLESS=1 cargo nextest run -p amg-am --run-ignored only arrange_reference`",
            reference_path().display()
        )
    });
    assert_eq!(
        reference.items,
        names(&list),
        "the reference was made for other items: regenerate it (AMG_BLESS=1, ignored test arrange_reference_best_of_1000_random_orders)"
    );
    eprintln!(
        "AM-05 reference best of {REFERENCE_ORDERS} random orders: {:.4}; ours / best = {:.3}",
        reference.best,
        r.utilisation / reference.best
    );
    assert!(
        r.utilisation >= 0.85 * reference.best,
        "utilisation {} below 85 % of the reference {}",
        r.utilisation,
        reference.best
    );

    // Deterministic: repeated, shuffled input order, 1 / 4 / 16 threads.
    let again = arrange(&items, v, &[], &opts, &ctx()).unwrap();
    assert_eq!(again, r);
    let mut shuffled = items.clone();
    Rng(99).shuffle(&mut shuffled);
    assert_eq!(arrange(&shuffled, v, &[], &opts, &ctx()).unwrap(), r);
    for threads in [1, 4, 16] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let other = pool.install(|| {
            let items = items_of(&list);
            arrange(&items, v, &[], &opts, &ctx()).unwrap()
        });
        assert_eq!(other, r, "{threads} threads");
    }
}

/// Done-when 3: 100 items (hull extraction included) in under 2 s.
#[test]
fn hundred_items_under_two_seconds() {
    let Some(pool) = corpus_pool() else { return };
    let m = ke();
    let v = &m.volume;
    let list = random_items(&pool, 100, SEED_100, v);
    let opts = ArrangeOpts::for_machine(&m);
    let mut best = f64::INFINITY;
    let mut last = None;
    for _ in 0..3 {
        let t0 = Instant::now();
        let items = items_of(&list);
        let r = arrange(&items, v, &[], &opts, &ctx()).unwrap();
        best = best.min(t0.elapsed().as_secs_f64());
        last = Some(r);
    }
    let r = last.unwrap();
    assert!(r.unplaced.is_empty());
    verify(&list, &r, v, opts.spacing);
    let tris: usize = list.iter().map(|i| i.mesh.tris.len()).sum();
    eprintln!(
        "AM-05 100 items ({tris} triangles): {best:.3} s best of 3, {} plates, utilisation {:.4}",
        r.plates, r.utilisation
    );
    if strict_timing() {
        assert!(best < 2.0, "100 items took {best:.3} s");
    }
}

/// The offline reference of Done-when 1: the same 50 items in 1 000 random orders
/// (`ArrangeOrder::Given`), best utilisation. Slow; run with `--run-ignored only` and
/// `AMG_BLESS=1` to rewrite `tests/golden/am/arrange_reference.toml`, else it checks the file.
#[test]
#[ignore = "offline reference: 1 000 arrange runs"]
fn arrange_reference_best_of_1000_random_orders() {
    let Some(pool) = corpus_pool() else { return };
    let m = ke();
    let v = &m.volume;
    let list = random_items(&pool, 50, SEED_50, v);
    let items = items_of(&list);
    let opts = ArrangeOpts {
        order: ArrangeOrder::Given,
        ..ArrangeOpts::for_machine(&m)
    };
    let t0 = Instant::now();
    let runs: Vec<(f64, usize)> = (0..REFERENCE_ORDERS)
        .into_par_iter()
        .map(|k| {
            let mut order = items.clone();
            Rng(0xBEEF_0000 + k as u64).shuffle(&mut order);
            let r = arrange(&order, v, &[], &opts, &ctx()).unwrap();
            assert!(r.unplaced.is_empty());
            (r.utilisation, r.plates)
        })
        .collect();
    let (best, best_plates) = runs
        .iter()
        .copied()
        .fold((0.0, 0), |a, b| if b.0 > a.0 { b } else { a });
    let mean = runs.iter().map(|r| r.0).sum::<f64>() / runs.len() as f64;
    let ours = arrange(&items, v, &[], &ArrangeOpts::for_machine(&m), &ctx()).unwrap();
    eprintln!(
        "AM-05 reference: best {best:.4} ({best_plates} plates), mean {mean:.4}, ours {:.4} ({} plates), {:.1} s",
        ours.utilisation,
        ours.plates,
        t0.elapsed().as_secs_f64()
    );
    let mut text = String::new();
    text.push_str("# AM-05 arrange reference (S16 Done-when 1). Written by the ignored test\n");
    text.push_str(
        "# arrange_reference_best_of_1000_random_orders in crates/amg-am/tests/arrange.rs\n",
    );
    text.push_str("# with AMG_BLESS=1; read by fifty_random_corpus_items_on_the_ke_bed.\n");
    text.push_str(
        "# The same 50 corpus items (seeded orientation, scale and start position) on the\n",
    );
    text.push_str(
        "# Ender-3 V3 KE bed with the machine defaults (6 mm spacing, 15° yaw steps, overflow,\n",
    );
    text.push_str("# centred), packed in 1 000 random orders (ArrangeOrder::Given).\n");
    text.push_str("# Utilisation = footprint area / (full plates x bed area + bounding box of the last plate).\n");
    let _ = writeln!(text, "orders = {REFERENCE_ORDERS}");
    let _ = writeln!(text, "best_utilisation = {best}");
    let _ = writeln!(text, "best_plates = {best_plates}");
    let _ = writeln!(text, "mean_utilisation = {mean}");
    let _ = writeln!(text, "area_descending_utilisation = {}", ours.utilisation);
    let _ = writeln!(text, "area_descending_plates = {}", ours.plates);
    text.push_str("items = [\n");
    for n in names(&list) {
        let _ = writeln!(text, "  \"{n}\",");
    }
    text.push_str("]\n");
    let path = reference_path();
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        std::fs::write(&path, text).unwrap();
        eprintln!("wrote {}", path.display());
    } else {
        let stored = read_reference().expect("reference file (bless it first)");
        assert_eq!(stored.items, names(&list));
        assert!(
            (stored.best - best).abs() < 1e-12,
            "stored best {} vs {best}",
            stored.best
        );
    }
}
