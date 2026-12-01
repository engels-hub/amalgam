//! BREP-11: the helix and modelled ISO metric threads (`amg_brep::thread`).
//!
//! Done-when 1 (M3, M6, M10, M20 coarse, external and internal, valid solids), 2 (crest pitch,
//! measured in axial sections, within 1e-6 mm), 3 (major and minor diameters measured in axial
//! and cross sections within 1e-4 mm of ISO 68-1), 4 (M6×20 in < 200 ms; asserted under
//! `AMG_STRICT_TIMING=1`, the release number is the `brep-thread` bench). Also: the helix itself
//! (on its cylinder or cone, its pitch, handedness), the thread volume against the closed form,
//! the history of the cut, offsets (S04 clearance), blind ends, bad inputs and determinism.
#![cfg(feature = "occt")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

mod common;

use std::f64::consts::{PI, TAU};
use std::path::PathBuf;
use std::time::Instant;

use amg_brep::geom::CurveSeg;
use amg_brep::thread::{
    Iso68, ThreadEnd, ThreadKind, ThreadSpec, cut_thread, groove_profile, iso_coarse_pitch,
    thread_tool,
};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, HelixSpec, InputSub, JobCtx, KernelConfig, KernelError,
    OcctKernel, OpResult, PipeOpts, Plane, Point3, Relation, Shape, ShapeKind, SubKind, SubShape,
    Validate,
};

const SIZES: [f64; 4] = [3.0, 6.0, 10.0, 20.0];

/// Golden bound on the adaptive volume and area.
const REL: f64 = 1e-6;

// ---- goldens (`tests/golden/brep/thread_*.toml`, the BREP-15 format) -----------------------

#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct ThreadGolden {
    tolerances: GoldenTolerances,
    metrics: ThreadMetrics,
}

#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct GoldenTolerances {
    /// Relative bound on volume and area.
    rel: f64,
}

#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct ThreadMetrics {
    /// Adaptive `mass_props` volume and area.
    volume: f64,
    area: f64,
    faces: u32,
    edges: u32,
    vertices: u32,
    /// One letter per face class in index order (`common::face_classes`).
    classes: String,
}

fn golden_path(case: &str) -> PathBuf {
    amg_testkit::golden_dir()
        .join("brep")
        .join(format!("{case}.toml"))
}

/// Compares `s` with its golden; `AMG_BLESS=1` (never under `CI`) writes it instead.
#[track_caller]
fn check_golden(k: &OcctKernel, case: &str, s: &Shape) {
    let m = k.mass_props(s).unwrap();
    let metrics = ThreadMetrics {
        volume: m.volume,
        area: m.area,
        faces: s.count(SubKind::Face),
        edges: s.count(SubKind::Edge),
        vertices: s.count(SubKind::Vertex),
        classes: common::face_classes(s),
    };
    let path = golden_path(case);
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        assert!(
            std::env::var_os("CI").is_none_or(|v| v.is_empty()),
            "blessing is refused under CI"
        );
        let golden = ThreadGolden {
            tolerances: GoldenTolerances { rel: REL },
            metrics,
        };
        let text = format!(
            "# B-rep metrics of brep/{case} (S02 BREP-11). Written by `AMG_BLESS=1`.\n\n{}",
            toml::to_string(&golden).unwrap()
        );
        std::fs::write(&path, text).unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e}; bless it with AMG_BLESS=1", path.display()));
    let golden: ThreadGolden = toml::from_str(&text).unwrap();
    let want = &golden.metrics;
    assert_eq!(
        (
            metrics.faces,
            metrics.edges,
            metrics.vertices,
            &metrics.classes
        ),
        (want.faces, want.edges, want.vertices, &want.classes),
        "{case}: topology"
    );
    let rel = golden.tolerances.rel;
    for (what, got, golden) in [
        ("volume", metrics.volume, want.volume),
        ("area", metrics.area, want.area),
    ] {
        let err = (got - golden).abs() / golden.abs();
        assert!(
            err <= rel,
            "{case}: {what} {got} vs golden {golden} ({err:e})"
        );
    }
}

fn kernel() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Always,
        ..KernelConfig::default()
    })
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn at_z(z: f64) -> Plane {
    let mut p = Plane::XY;
    p.origin = Point3::new(0.0, 0.0, z);
    p
}

/// Thread length used for the size sweep: 4 pitches past a whole number, so the ends cut the
/// thread at an arbitrary angle.
fn length_of(pitch: f64) -> f64 {
    4.37 * pitch
}

/// The blank of `spec` on the z axis: a rod of the major diameter (external), or a cylinder of
/// twice the major diameter with a through hole of the minor diameter (internal).
fn blank(k: &OcctKernel, spec: &ThreadSpec) -> Shape {
    let len = spec.length;
    match spec.kind {
        ThreadKind::External => {
            k.make_cylinder(&spec.axis, spec.blank_radius(), len, TAU)
                .unwrap()
                .shape
        }
        ThreadKind::Internal => {
            let outer = k
                .make_cylinder(&spec.axis, spec.major(), len, TAU)
                .unwrap()
                .shape;
            let mut below = spec.axis;
            below.origin = spec.axis.origin - spec.axis.normal.get();
            let hole = k
                .make_cylinder(&below, spec.blank_radius(), len + 2.0, TAU)
                .unwrap()
                .shape;
            k.boolean(BoolOp::Cut, &[outer], &[hole], &BoolOpts::default(), &ctx())
                .unwrap()
                .shape
        }
    }
}

fn threaded(k: &OcctKernel, spec: &ThreadSpec) -> (Shape, OpResult) {
    let body = blank(k, spec);
    let r = cut_thread(k, &body, spec, &BoolOpts::default(), &ctx()).unwrap();
    (body, r)
}

fn spec(d: f64, kind: ThreadKind) -> ThreadSpec {
    let pitch = iso_coarse_pitch(d).unwrap();
    ThreadSpec::iso_coarse(Plane::XY, d, length_of(pitch), kind).unwrap()
}

/// `∫∫ r dA` of a polygon in (r, z): the first moment about the axis.
fn first_moment(poly: &[(f64, f64)]) -> f64 {
    let n = poly.len();
    let mut m = 0.0;
    for i in 0..n {
        let (x0, y0) = poly[i];
        let (x1, y1) = poly[(i + 1) % n];
        m += (x0 + x1) * (x0 * y1 - x1 * y0);
    }
    (m / 6.0).abs()
}

/// The groove of `spec` clipped to the blank (its part inside the material), as (r, z).
fn groove_in_material(spec: &ThreadSpec) -> Vec<(f64, f64)> {
    let poly = groove_profile(spec);
    let r_cut = spec.blank_radius();
    // The flanks are edges 1 and 3; clip them at the blank radius.
    let on = |a: amg_brep::Point2, b: amg_brep::Point2| {
        let t = (r_cut - a.x) / (b.x - a.x);
        (r_cut, a.y + t * (b.y - a.y))
    };
    vec![
        (poly[0].x, poly[0].y),
        (poly[1].x, poly[1].y),
        on(poly[1], poly[2]),
        on(poly[0], poly[3]),
    ]
}

/// Closed-form volume of the threaded blank over its (through) length: the blank minus
/// `2π · M · L / P`, `M` the first moment of the groove inside the material (a screw-symmetric
/// groove removes, per pitch of length, the volume of revolution of its section).
fn expected_volume(spec: &ThreadSpec) -> f64 {
    let len = spec.length;
    let blank = match spec.kind {
        ThreadKind::External => PI * spec.blank_radius().powi(2) * len,
        ThreadKind::Internal => PI * (spec.major().powi(2) - spec.blank_radius().powi(2)) * len,
    };
    blank - TAU * first_moment(&groove_in_material(spec)) * len / spec.profile.pitch
}

fn sample(seg: &CurveSeg, n: usize) -> Vec<Point3> {
    (0..=n)
        .map(|i| {
            let t = seg.t0 + (seg.t1 - seg.t0) * i as f64 / n as f64;
            seg.curve.point_at(t).expect("a sampled section curve")
        })
        .collect()
}

fn radius(p: Point3) -> f64 {
    p.x.hypot(p.y)
}

/// Section curves of `s` by `plane`, as sampled points.
fn section_points(k: &OcctKernel, s: &Shape, plane: &Plane) -> Vec<Vec<Point3>> {
    k.plane_section(s, plane)
        .unwrap()
        .iter()
        .map(|seg| sample(seg, 64))
        .collect()
}

/// The axial planes through the z axis at 0° and 90°, and two cross sections.
fn planes(len: f64) -> Vec<Plane> {
    vec![Plane::XZ, Plane::YZ, at_z(0.31 * len), at_z(0.77 * len)]
}

/// (min, max) radius of the thread's section points, away from the end planes and below
/// `r_cap` (the nut's outer wall).
fn thread_radii(k: &OcctKernel, s: &Shape, len: f64, r_cap: f64) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::INFINITY, 0.0_f64);
    for plane in planes(len) {
        for curve in section_points(k, s, &plane) {
            for p in curve {
                let r = radius(p);
                if p.z > 1e-6 && p.z < len - 1e-6 && r < r_cap {
                    lo = lo.min(r);
                    hi = hi.max(r);
                }
            }
        }
    }
    (lo, hi)
}

/// Axial positions of the centres of the crests cut by the half-plane `x > 0` of the XZ plane:
/// the section segments whose ends both lie at the crest radius (the blank's own cylinder),
/// clear of the end planes.
fn crest_centres(k: &OcctKernel, s: &Shape, spec: &ThreadSpec) -> Vec<f64> {
    let r_crest = spec.blank_radius();
    let mut zs: Vec<f64> = k
        .plane_section(s, &Plane::XZ)
        .unwrap()
        .iter()
        .filter_map(|seg| {
            let a = seg.curve.point_at(seg.t0)?;
            let b = seg.curve.point_at(seg.t1)?;
            let on_crest = |p: Point3| p.x > 0.0 && (p.x - r_crest).abs() < 1e-7;
            let inside = |p: Point3| p.z > 1e-6 && p.z < spec.length - 1e-6;
            (on_crest(a) && on_crest(b) && inside(a) && inside(b)).then_some(0.5 * (a.z + b.z))
        })
        .collect();
    zs.sort_by(f64::total_cmp);
    zs
}

// ---- the helix ---------------------------------------------------------------------------

fn helix_points(k: &OcctKernel, spec: &HelixSpec) -> Vec<Point3> {
    let r = k.helix(spec).unwrap();
    assert_eq!(r.shape.kind(), ShapeKind::Wire);
    let mut pts = Vec::new();
    for e in 0..r.shape.count(SubKind::Edge) {
        let (curve, t0, t1) = r.shape.curve(amg_brep::EdgeId(e)).unwrap();
        for i in 0..=50 {
            let t = t0 + (t1 - t0) * f64::from(i) / 50.0;
            pts.push(curve.point_at(t).unwrap());
        }
    }
    pts
}

#[test]
fn the_helix_lies_on_its_cylinder_and_climbs_one_pitch_per_turn() {
    let k = kernel();
    for left_handed in [false, true] {
        let spec = HelixSpec {
            axis: Plane::XY,
            radius: 3.0,
            pitch: 1.25,
            height: 7.6,
            taper: 0.0,
            left_handed,
        };
        let wire = k.helix(&spec).unwrap().shape;
        // 6.08 turns: 6 whole-turn edges and the rest.
        assert_eq!(wire.count(SubKind::Edge), 7);
        assert!(k.check(&wire, &amg_brep::CheckOpts::default()).valid);
        let mut worst: f64 = 0.0;
        for p in helix_points(&k, &spec) {
            // The angle the point is at, unwound by its height.
            let turns = p.z / spec.pitch;
            let angle = TAU * turns * if left_handed { -1.0 } else { 1.0 };
            let expected = Point3::new(3.0 * angle.cos(), 3.0 * angle.sin(), p.z);
            worst = worst.max((p - expected).length());
            assert!(p.z > -1e-9 && p.z < spec.height + 1e-9);
        }
        eprintln!("helix (left {left_handed}): worst deviation {worst:.2e} mm");
        assert!(worst < 1e-6, "{worst}");
        let ends = k.edge_ends(&wire, amg_brep::EdgeId(0)).unwrap();
        assert!((ends.p0 - Point3::new(3.0, 0.0, 0.0)).length() < 1e-9);
    }
}

#[test]
fn a_tapered_helix_lies_on_its_cone() {
    let k = kernel();
    let taper: f64 = 0.1;
    let spec = HelixSpec {
        axis: Plane::XY,
        radius: 4.0,
        pitch: 2.0,
        height: 10.0,
        taper,
        left_handed: false,
    };
    let mut worst: f64 = 0.0;
    for p in helix_points(&k, &spec) {
        let r = 4.0 + p.z * taper.tan();
        let angle = TAU * p.z / spec.pitch;
        let expected = Point3::new(r * angle.cos(), r * angle.sin(), p.z);
        worst = worst.max((p - expected).length());
    }
    eprintln!("tapered helix: worst deviation {worst:.2e} mm");
    assert!(worst < 1e-6, "{worst}");
}

#[test]
fn bad_helices_are_invalid_input() {
    let k = kernel();
    let good = HelixSpec {
        axis: Plane::XY,
        radius: 3.0,
        pitch: 1.0,
        height: 5.0,
        taper: 0.0,
        left_handed: false,
    };
    let cases: Vec<(&str, HelixSpec)> = vec![
        (
            "radius",
            HelixSpec {
                radius: -1.0,
                ..good.clone()
            },
        ),
        (
            "pitch",
            HelixSpec {
                pitch: 0.0,
                ..good.clone()
            },
        ),
        (
            "height",
            HelixSpec {
                height: f64::INFINITY,
                ..good.clone()
            },
        ),
        (
            "taper",
            HelixSpec {
                taper: -0.6,
                ..good.clone()
            },
        ),
        (
            "frame",
            HelixSpec {
                axis: Plane {
                    x: amg_brep::Dir3::Z,
                    ..Plane::XY
                },
                ..good.clone()
            },
        ),
    ];
    for (what, spec) in cases {
        match k.helix(&spec) {
            Err(KernelError::InvalidInput { what: w, .. }) => assert_eq!(w, what),
            other => panic!("{what}: {other:?}"),
        }
    }
}

// ---- Done-when 1-3 -----------------------------------------------------------------------

/// Done-when 1: every ISO coarse size, external and internal, gives one valid solid whose volume
/// matches the closed form.
#[test]
fn iso_coarse_threads_build_valid_solids() {
    let k = kernel();
    for d in SIZES {
        for kind in [ThreadKind::External, ThreadKind::Internal] {
            let spec = spec(d, kind);
            let t = Instant::now();
            let (_, r) = threaded(&k, &spec);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            assert_eq!(r.shape.solids().len(), 1, "M{d} {kind:?}");
            let report = k.check(&r.shape, &amg_brep::CheckOpts::default());
            assert!(report.valid, "M{d} {kind:?}: {:?}", report.problems);
            let volume = k.mass_props(&r.shape).unwrap().volume;
            let expected = expected_volume(&spec);
            let rel = (volume - expected).abs() / expected;
            eprintln!(
                "M{d}x{} {kind:?}: {} faces, volume {volume:.6} vs {expected:.6} (rel {rel:.1e}), {ms:.0} ms",
                spec.profile.pitch,
                r.shape.count(SubKind::Face)
            );
            assert!(rel < 1e-5, "M{d} {kind:?}: rel {rel:e}");
            let side = match kind {
                ThreadKind::External => "ext",
                ThreadKind::Internal => "int",
            };
            check_golden(&k, &format!("thread_m{d}_{side}"), &r.shape);
        }
    }
}

/// Done-when 2: the axial distance between neighbouring crests is the pitch within 1e-6 mm.
#[test]
fn crests_are_one_pitch_apart() {
    let k = kernel();
    for d in SIZES {
        for kind in [ThreadKind::External, ThreadKind::Internal] {
            let spec = spec(d, kind);
            let (_, r) = threaded(&k, &spec);
            let zs = crest_centres(&k, &r.shape, &spec);
            assert!(zs.len() >= 3, "M{d} {kind:?}: {} crests", zs.len());
            let worst = zs
                .windows(2)
                .map(|w| (w[1] - w[0] - spec.profile.pitch).abs())
                .fold(0.0_f64, f64::max);
            eprintln!(
                "M{d} {kind:?}: {} crests, worst pitch error {worst:.2e} mm",
                zs.len()
            );
            assert!(worst < 1e-6, "M{d} {kind:?}: {worst:e}");
        }
    }
}

/// Done-when 3: the largest and smallest radius over two axial and two cross sections give the
/// major and minor diameters of ISO 68-1 within 1e-4 mm.
#[test]
fn sections_measure_the_iso_diameters() {
    let k = kernel();
    for d in SIZES {
        for kind in [ThreadKind::External, ThreadKind::Internal] {
            let spec = spec(d, kind);
            let (_, r) = threaded(&k, &spec);
            let cap = spec.major() - 1e-3; // below the nut's outer wall at 2 · d/2
            let (lo, hi) = thread_radii(&k, &r.shape, spec.length, cap);
            let iso = Iso68 {
                major: d,
                pitch: spec.profile.pitch,
            };
            let (e_major, e_minor) = ((2.0 * hi - iso.major).abs(), (2.0 * lo - iso.minor()).abs());
            eprintln!(
                "M{d} {kind:?}: major {:.7} (ISO {:.7}, {e_major:.1e}), minor {:.7} (ISO {:.7}, {e_minor:.1e})",
                2.0 * hi,
                iso.major,
                2.0 * lo,
                iso.minor()
            );
            assert!(e_major < 1e-4, "M{d} {kind:?} major {e_major:e}");
            assert!(e_minor < 1e-4, "M{d} {kind:?} minor {e_minor:e}");
        }
    }
}

// ---- Done-when 4 -------------------------------------------------------------------------

/// Done-when 4: an M6×20 external thread (tool and cut, validation off) in < 200 ms. Timed here
/// for the log; asserted under `AMG_STRICT_TIMING=1`. The release figure is the bench's.
#[test]
fn an_m6x20_thread_builds_quickly() {
    let k = OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    });
    let spec = ThreadSpec::iso_coarse(Plane::XY, 6.0, 20.0, ThreadKind::External).unwrap();
    let body = blank(&k, &spec);
    let mut best = f64::INFINITY;
    for _ in 0..3 {
        let t = Instant::now();
        let r = cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx()).unwrap();
        best = best.min(t.elapsed().as_secs_f64() * 1e3);
        assert_eq!(r.shape.solids().len(), 1);
    }
    eprintln!("M6x20 external: best of 3 {best:.1} ms");
    if strict_timing() {
        assert!(best < 200.0, "{best} ms");
    }
}

// ---- the rest of the contract ------------------------------------------------------------

/// S04 clearance: an offset grows every diameter by twice its amount, measured.
#[test]
fn an_offset_shifts_the_diameters() {
    let k = kernel();
    for (kind, offset) in [(ThreadKind::Internal, 0.2), (ThreadKind::External, -0.2)] {
        let mut spec = spec(6.0, kind);
        spec.offset = offset;
        let (_, r) = threaded(&k, &spec);
        assert!(k.check(&r.shape, &amg_brep::CheckOpts::default()).valid);
        let (lo, hi) = thread_radii(&k, &r.shape, spec.length, spec.major() - 1e-3);
        let iso = spec.profile;
        assert!(
            (2.0 * hi - (iso.major + 2.0 * offset)).abs() < 1e-4,
            "{kind:?} {hi}"
        );
        assert!(
            (2.0 * lo - (iso.minor() + 2.0 * offset)).abs() < 1e-4,
            "{kind:?} {lo}"
        );
        let rel = (k.mass_props(&r.shape).unwrap().volume - expected_volume(&spec)).abs()
            / expected_volume(&spec);
        assert!(rel < 1e-5, "{kind:?}: {rel:e}");
    }
}

/// A left-handed thread mirrors a right-handed one: same volume, crests one pitch apart, and the
/// crest at angle 90° sits a quarter pitch lower instead of higher.
#[test]
fn left_handed_threads_turn_the_other_way() {
    let k = kernel();
    let right = spec(6.0, ThreadKind::External);
    let left = ThreadSpec {
        left_handed: true,
        ..right.clone()
    };
    let (_, rr) = threaded(&k, &right);
    let (_, rl) = threaded(&k, &left);
    let vr = k.mass_props(&rr.shape).unwrap().volume;
    let vl = k.mass_props(&rl.shape).unwrap().volume;
    assert!((vr - vl).abs() / vr < 1e-9, "{vr} {vl}");
    // At angle 0 (XZ plane, x > 0) the groove sits at z = k P for both; at 90° (YZ, y > 0)
    // it is at z = (k ± 1/4) P. The crest is half a pitch off the groove.
    let crest_phase = |r: &OpResult| {
        let zs: Vec<f64> = k
            .plane_section(&r.shape, &Plane::YZ)
            .unwrap()
            .iter()
            .filter_map(|seg| {
                let a = seg.curve.point_at(seg.t0)?;
                let b = seg.curve.point_at(seg.t1)?;
                let crest = |p: Point3| p.y > 0.0 && (p.y - 3.0).abs() < 1e-7;
                let inside = |p: Point3| p.z > 1e-6 && p.z < right.length - 1e-6;
                (crest(a) && crest(b) && inside(a) && inside(b)).then_some(0.5 * (a.z + b.z))
            })
            .collect();
        assert!(!zs.is_empty());
        (zs[0] - 0.5).rem_euclid(1.0)
    };
    let (pr, pl) = (crest_phase(&rr), crest_phase(&rl));
    eprintln!("crest phase at 90°: right {pr:.6}, left {pl:.6}");
    assert!((pr - 0.25).abs() < 1e-6, "{pr}");
    assert!((pl - 0.75).abs() < 1e-6, "{pl}");
}

/// A blind end stops the groove inside the material: a tapped length shorter than the hole.
#[test]
fn a_blind_thread_stops_inside_the_material() {
    let k = kernel();
    let mut spec = spec(6.0, ThreadKind::Internal);
    let full = spec.length;
    let body = blank(&k, &spec);
    spec.length = 0.5 * full;
    spec.ends = [ThreadEnd::Through, ThreadEnd::Blind];
    let r = cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx()).unwrap();
    assert!(k.check(&r.shape, &amg_brep::CheckOpts::default()).valid);
    assert_eq!(r.shape.solids().len(), 1);
    // The largest radius of the hole in a cross section at height z.
    let hole_radius = |z: f64| {
        section_points(&k, &r.shape, &at_z(z))
            .iter()
            .flatten()
            .map(|&p| radius(p))
            .filter(|&r| r < spec.major() - 1e-3)
            .fold(0.0_f64, f64::max)
    };
    // Past the blind end (more than half a groove width) the hole wall is untouched.
    let above = hole_radius(spec.length + 0.6);
    assert!(
        (above - spec.blank_radius()).abs() < 1e-7,
        "{above} vs {}",
        spec.blank_radius()
    );
    // Below it the thread is full depth.
    let below = hole_radius(0.5 * spec.length);
    assert!((2.0 * below - 6.0).abs() < 1e-4, "{below}");
}

/// History: the cut's operand 0 is the body, operand 1 the groove tool; every face of the
/// result comes from one of them, and the thread's faces come from the tool's lateral faces,
/// which the profile edges generated.
#[test]
fn thread_faces_trace_back_to_the_groove_profile() {
    let k = kernel();
    let spec = spec(6.0, ThreadKind::External);
    let tool = thread_tool(&k, &spec, &ctx()).unwrap();
    // Every lateral face of the tool comes from one of the 4 profile edges.
    let tool_faces = tool.shape.count(SubKind::Face);
    let mut from_profile = 0;
    for f in 0..tool_faces {
        let sources = tool.history.sources_of(SubShape {
            kind: SubKind::Face,
            index: f,
        });
        if sources
            .iter()
            .any(|(i, _)| i.operand == 0 && i.sub.kind == SubKind::Edge)
        {
            from_profile += 1;
        }
    }
    // 22 helix edges (one per turn) × 4 profile edges, plus 2 caps.
    eprintln!("tool: {tool_faces} faces, {from_profile} from profile edges");
    assert_eq!(from_profile, tool_faces - 2);
    let body = blank(&k, &spec);
    let r = cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx()).unwrap();
    assert_eq!(r.history.operand_counts.len(), 2);
    let faces = r.shape.count(SubKind::Face);
    let mut from_tool = 0;
    for f in 0..faces {
        let sources = r.history.sources_of(SubShape {
            kind: SubKind::Face,
            index: f,
        });
        assert!(!sources.is_empty(), "face {f} has no source");
        if sources.iter().any(|(InputSub { operand, .. }, rel)| {
            *operand == 1 && matches!(rel, Relation::Modified(_))
        }) {
            from_tool += 1;
        }
    }
    eprintln!("cut: {faces} faces, {from_tool} from the tool");
    assert!(from_tool > 0);
    assert!(r.history.unexplained_faces(faces).is_empty());
}

/// Ten runs give the same bytes, and the inputs are untouched.
#[test]
fn threads_are_deterministic() {
    let k = kernel();
    let spec = spec(3.0, ThreadKind::Internal);
    let body = blank(&k, &spec);
    let bin = |s: &Shape| {
        let mut v = Vec::new();
        s.write_bin(&mut v).unwrap();
        v
    };
    let before = bin(&body);
    let first = bin(&cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx())
        .unwrap()
        .shape);
    for _ in 0..9 {
        let again = cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx()).unwrap();
        assert!(bin(&again.shape) == first);
    }
    assert!(bin(&body) == before);
}

/// 8 threads cut threads into one shared body at once; every result equals the serial one.
#[test]
fn shared_bodies_survive_concurrent_threads() {
    let k = kernel();
    let spec = spec(3.0, ThreadKind::External);
    let body = blank(&k, &spec);
    let reference = k
        .mass_props(
            &cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx())
                .unwrap()
                .shape,
        )
        .unwrap()
        .volume;
    std::thread::scope(|s| {
        for _ in 0..8 {
            s.spawn(|| {
                for _ in 0..3 {
                    let r = cut_thread(&k, &body, &spec, &BoolOpts::default(), &ctx()).unwrap();
                    let v = k.mass_props(&r.shape).unwrap().volume;
                    assert!(v.to_bits() == reference.to_bits(), "{v} vs {reference}");
                }
            });
        }
    });
}

#[test]
fn bad_threads_are_invalid_input() {
    let k = kernel();
    let good = spec(6.0, ThreadKind::External);
    let cases: Vec<(&str, ThreadSpec)> = vec![
        (
            "length",
            ThreadSpec {
                length: 0.0,
                ..good.clone()
            },
        ),
        (
            "pitch",
            ThreadSpec {
                profile: Iso68 {
                    major: 6.0,
                    pitch: 0.0,
                },
                ..good.clone()
            },
        ),
        (
            "pitch",
            ThreadSpec {
                profile: Iso68 {
                    major: 2.0,
                    pitch: 3.0,
                },
                ..good.clone()
            },
        ),
        (
            "major",
            ThreadSpec {
                profile: Iso68 {
                    major: f64::NAN,
                    pitch: 1.0,
                },
                ..good.clone()
            },
        ),
        (
            "offset",
            ThreadSpec {
                offset: f64::INFINITY,
                ..good.clone()
            },
        ),
    ];
    for (what, spec) in cases {
        match thread_tool(&k, &spec, &ctx()) {
            Err(KernelError::InvalidInput { what: w, .. }) => assert_eq!(w, what),
            other => panic!("{what}: {other:?}"),
        }
    }
    // The sweep tolerance `PipeOpts::tol` this WP added must be finite and positive.
    let wire = k
        .helix(&HelixSpec {
            axis: Plane::XY,
            radius: 3.0,
            pitch: 1.0,
            height: 1.0,
            taper: 0.0,
            left_handed: false,
        })
        .unwrap()
        .shape;
    let circle = k.make_cylinder(&Plane::XY, 0.2, 1.0, TAU).unwrap().shape;
    for tol in [0.0, -1.0, f64::NAN] {
        let opts = PipeOpts {
            tol: Some(tol),
            ..PipeOpts::default()
        };
        match k.pipe(&[circle.clone(), wire.clone()], 1, &opts, &ctx()) {
            Err(KernelError::InvalidInput { what: "tol", .. }) => {}
            other => panic!("tol {tol}: {other:?}"),
        }
    }
    let cancelled = JobCtx::detached();
    cancelled.cancel_token().cancel();
    assert!(matches!(
        thread_tool(&k, &good, &cancelled),
        Err(KernelError::Cancelled)
    ));
    // The tool runs a pitch past both through ends (and half a groove width more).
    let tool = thread_tool(&k, &good, &ctx()).unwrap();
    let bb = tool.shape.bbox();
    assert!(bb.min.z < -1.0 && bb.max.z > good.length + 1.0, "{bb:?}");
}
