//! The OCCT half of the SOL-25 tests: modeled threads on rods and in holes, measured with the
//! BREP-11 checks (crest pitch in axial sections, major and minor diameters in axial and cross
//! sections or by ray casts), goldens `tests/golden/solid/sol25_*.toml`, size inference,
//! cosmetic threads, clearance, length + offset, handedness and closed ends.

use std::f64::consts::PI;
use std::time::{Duration, Instant};

use amg_brep::geom::{CurveSeg, Surface};
use amg_brep::thread::Iso68;
use amg_brep::{BrepKernel, CheckOpts, SubKind};
use amg_core::{Dir3, Plane, Point3, Ray3, Vec3};
use amg_doc::naming::{default_kernel, topo_ref_at};
use amg_doc::{Dependency, Health, SketchId};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{
    BodyOp, CylinderPrim, DrillPoint, Extent, Hole, OpTarget, PrimitiveFrame, cosmetic_threads,
};

use super::*;

/// Golden bound (adaptive mass properties of threads, as BREP-11's goldens).
const REL: f64 = 1e-6;

#[track_caller]
fn golden(case: &str, s: &amg_brep::Shape) {
    check_golden_as("sol25", REL, case, s);
}

#[track_caller]
fn ok(doc: &Document, f: FeatureId) {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
}

#[track_caller]
fn valid(s: &amg_brep::Shape) {
    assert!(kernel().check(s, &CheckOpts::default()).valid, "valid");
}

fn mm(v: f64) -> String {
    format!("{v} mm")
}

/// A rod of diameter `d` along +z from 0 to `len`; returns the document and its body.
fn rod(d: f64, len: f64) -> (Document, BodyId) {
    let mut doc = Document::new("sol25");
    let f = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            &mm(d / 2.0),
            &mm(len),
            OpTarget::default(),
        )),
    );
    (doc, body0(f))
}

/// The cylindrical faces of `body` (with radius), as refs.
fn cylinders(doc: &Document, body: BodyId) -> Vec<(TopoRef, f64)> {
    let s = brep(doc, body);
    let mut v = Vec::new();
    for i in 0..s.count(SubKind::Face) {
        if let Surface::Cylinder { radius, .. } = s.surface(amg_brep::FaceId(i)) {
            let mut r = topo_ref_at(
                &**doc.evaluated(),
                default_kernel(),
                body,
                TopoKind::Face,
                i,
            )
            .unwrap();
            r.key = u32::try_from(v.len() + 1).unwrap();
            v.push((r, radius));
        }
    }
    v
}

/// The cylindrical face of `body` with radius `r`.
fn cyl_face(doc: &Document, body: BodyId, r: f64) -> TopoRef {
    cylinders(doc, body)
        .into_iter()
        .find(|(_, radius)| (radius - r).abs() < 1e-9)
        .map(|(t, _)| t)
        .expect("a cylindrical face of that radius")
}

fn size(designation: &str) -> Option<ThreadSize> {
    Some(ThreadSize::find(designation, false).unwrap())
}

// ---- BREP-11's measurements (tests/thread.rs), for a thread on the z axis -----------------

fn sample(seg: &CurveSeg, n: usize) -> Vec<Point3> {
    (0..=n)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let t = seg.t0 + (seg.t1 - seg.t0) * i as f64 / n as f64;
            seg.curve.point_at(t).expect("a sampled section curve")
        })
        .collect()
}

fn radius(p: Point3) -> f64 {
    p.x.hypot(p.y)
}

fn at_z(z: f64) -> Plane {
    Plane {
        origin: Point3::new(0.0, 0.0, z),
        ..Plane::XY
    }
}

fn section_points(s: &amg_brep::Shape, plane: &Plane) -> Vec<Point3> {
    kernel()
        .plane_section(s, plane)
        .unwrap()
        .iter()
        .flat_map(|seg| sample(seg, 64))
        .collect()
}

/// (min, max) radius of the section points of two axial and two cross sections within
/// `(z0, z1)`, below `r_cap`.
fn thread_radii(s: &amg_brep::Shape, z0: f64, z1: f64, r_cap: f64) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::INFINITY, 0.0_f64);
    let planes = [
        Plane::XZ,
        Plane::YZ,
        at_z(z0 + 0.31 * (z1 - z0)),
        at_z(z0 + 0.77 * (z1 - z0)),
    ];
    for plane in planes {
        for p in section_points(s, &plane) {
            let r = radius(p);
            if p.z > z0 + 1e-6 && p.z < z1 - 1e-6 && r < r_cap {
                lo = lo.min(r);
                hi = hi.max(r);
            }
        }
    }
    (lo, hi)
}

/// Axial centres of the crests (section segments with both ends on the crest radius) in the
/// half-plane `coord(p) > 0` of `plane`, within `(z0, z1)`.
fn crest_centres(
    s: &amg_brep::Shape,
    plane: &Plane,
    coord: fn(Point3) -> f64,
    r_crest: f64,
    z0: f64,
    z1: f64,
) -> Vec<f64> {
    let mut zs: Vec<f64> = kernel()
        .plane_section(s, plane)
        .unwrap()
        .iter()
        .filter_map(|seg| {
            let a = seg.curve.point_at(seg.t0)?;
            let b = seg.curve.point_at(seg.t1)?;
            let on_crest = |p: Point3| coord(p) > 0.0 && (coord(p) - r_crest).abs() < 1e-7;
            let inside = |p: Point3| p.z > z0 + 1e-6 && p.z < z1 - 1e-6;
            (on_crest(a) && on_crest(b) && inside(a) && inside(b)).then_some(0.5 * (a.z + b.z))
        })
        .collect();
    zs.sort_by(f64::total_cmp);
    zs
}

/// Worst crest spacing error against `pitch` (mm) and the crest count.
fn crest_pitch_error(s: &amg_brep::Shape, r_crest: f64, len: f64, pitch: f64) -> (f64, usize) {
    let zs = crest_centres(s, &Plane::XZ, |p| p.x, r_crest, 0.0, len);
    let worst = zs
        .windows(2)
        .map(|w| (w[1] - w[0] - pitch).abs())
        .fold(0.0_f64, f64::max);
    (worst, zs.len())
}

/// A modeled external thread of `size` (or the inferred one) on a rod of `d` × `len`, checked
/// as BREP-11 checks its threads: valid, crest pitch within 1e-6 mm, major and minor diameters
/// within 1e-4 mm of ISO 68-1 (`iso`); a golden of the threaded rod. Returns the full
/// recompute time.
fn check_external(case: &str, d: f64, len: f64, size: Option<ThreadSize>, iso: Iso68) -> Duration {
    let (mut doc, body) = rod(d, len);
    let mut t = Thread::new(vec![cyl_face(&doc, body, d / 2.0)]).modeled();
    t.size = size;
    let t0 = Instant::now();
    let f = add(&mut doc, FeatureBox::new(t));
    let took = t0.elapsed();
    ok(&doc, f);
    let s = brep(&doc, body);
    valid(&s);
    let (worst, n) = crest_pitch_error(&s, d / 2.0, len, iso.pitch);
    let (lo, hi) = thread_radii(&s, 0.0, len, 2.0 * d);
    let (e_major, e_minor) = ((2.0 * hi - iso.major).abs(), (2.0 * lo - iso.minor()).abs());
    println!(
        "SOL-25 {case}: {n} crests, worst pitch error {worst:.2e} mm; major {:.7} (ISO {:.7}, \
         {e_major:.1e}), minor {:.7} (ISO {:.7}, {e_minor:.1e}); {} faces; recompute {took:?}",
        2.0 * hi,
        iso.major,
        2.0 * lo,
        iso.minor(),
        s.count(SubKind::Face)
    );
    assert!(n >= 3, "{case}: {n} crests");
    assert!(worst < 1e-6, "{case}: pitch {worst:e}");
    assert!(e_major < 1e-4, "{case}: major {e_major:e}");
    assert!(e_minor < 1e-4, "{case}: minor {e_minor:e}");
    assert!(
        named(&doc, body, f, "Thread") > 0,
        "{case}: the thread faces are named"
    );
    golden(case, &s);
    took
}

/// Faces of `body` generated by `feature` with role `tag`.
fn named(doc: &Document, body: BodyId, feature: FeatureId, tag: &str) -> usize {
    let naming = doc.evaluated().body(body).unwrap().naming.clone().unwrap();
    let s = brep(doc, body);
    (0..s.count(SubKind::Face))
        .filter_map(|i| naming.name_of(TopoKind::Face, i))
        .filter(|n| {
            matches!(n.origin(), Some(amg_doc::naming::NameSeg::Gen { feature: f, role, .. })
                if *f == feature && role.tag == tag)
        })
        .count()
}

/// Done-when 1: ISO M3, M6, M10, M20 external modeled threads on cylinders: crest pitch within
/// 1e-6 mm and diameters within 1e-4 mm of ISO 68-1 (BREP-11's checks), plus goldens.
#[test]
fn dw1_iso_m3_m6_m10_m20_external_modeled_threads_measure_iso_68_1() {
    for (d, p, len, case) in [
        (3.0, 0.5, 6.0, "m3_ext"),
        (6.0, 1.0, 10.0, "m6_ext"),
        (10.0, 1.5, 12.0, "m10_ext"),
        (20.0, 2.5, 20.0, "m20_ext"),
    ] {
        let designation = format!("M{d}x{p}");
        check_external(
            case,
            d,
            len,
            size(&designation),
            Iso68 { major: d, pitch: p },
        );
    }
}

/// Done-when 2: the size comes from the face diameter: a Ø6 rod is M6 × 1 (cosmetic: listed by
/// `cosmetic_threads` with that size; modeled: the M6 geometry), a Ø6.35 rod ¼-20 UNC.
#[test]
fn dw2_the_size_is_inferred_from_the_face_diameter() {
    let (mut doc, body) = rod(6.0, 20.0);
    let face = cyl_face(&doc, body, 3.0);
    let before = brep(&doc, body).count(SubKind::Face);
    let f = add(&mut doc, FeatureBox::new(Thread::new(vec![face])));
    ok(&doc, f);
    assert_eq!(
        brep(&doc, body).count(SubKind::Face),
        before,
        "cosmetic: no geometry"
    );
    let listed = cosmetic_threads(doc.design(), doc.evaluated());
    assert_eq!(listed.len(), 1);
    let c = &listed[0];
    assert_eq!(c.size.designation, "M6x1");
    assert_eq!(c.size.standard, ThreadStandard::IsoMetricCoarse);
    assert_eq!(c.size.class, "6g");
    assert!((c.length - 20.0).abs() < 1e-9, "length {}", c.length);
    assert_eq!((c.body, c.feature), (body, f));
    println!(
        "SOL-25 dw2: Ø6 → {} {} over {} mm",
        c.size.designation, c.size.class, c.length
    );
    // Modeled, size still inferred: the M6 × 1 geometry.
    check_external(
        "m6_inferred",
        6.0,
        10.0,
        None,
        Iso68 {
            major: 6.0,
            pitch: 1.0,
        },
    );
    // Ø6.35 → ¼-20 UNC (cosmetic listing).
    let (mut doc, body) = rod(6.35, 12.0);
    let face = cyl_face(&doc, body, 3.175);
    add(&mut doc, FeatureBox::new(Thread::new(vec![face])));
    let listed = cosmetic_threads(doc.design(), doc.evaluated());
    assert_eq!(listed[0].size.designation, "1/4-20 UNC");
    assert_eq!(listed[0].size.class, "2A");
}

/// Done-when 3: ¼-20 UNC and ¼-28 UNF pass the same checks (pitch 25.4/20 and 25.4/28 mm).
#[test]
fn dw3_quarter_20_unc_and_quarter_28_unf_measure_their_basic_profile() {
    let d = 0.25 * MM_PER_INCH;
    // UNC by inference, UNF by its size.
    let t_unc = check_external(
        "unc_1_4_20_ext",
        d,
        10.0,
        None,
        Iso68 {
            major: d,
            pitch: 25.4 / 20.0,
        },
    );
    let t_unf = check_external(
        "unf_1_4_28_ext",
        d,
        10.0,
        size("1/4-28 UNF"),
        Iso68 {
            major: d,
            pitch: 25.4 / 28.0,
        },
    );
    println!("SOL-25 dw3: ¼-20 UNC {t_unc:?}, ¼-28 UNF {t_unf:?}");
}

/// The smallest and largest distance from the axis `(x, y)` to the wall at height `z`, over
/// `n` ray casts.
fn wall_radii(s: &amg_brep::Shape, x: f64, y: f64, z: f64, n: usize) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = 0.0_f64;
    for i in 0..n {
        #[allow(clippy::cast_precision_loss)]
        let a = 2.0 * PI * i as f64 / n as f64;
        let ray = Ray3 {
            origin: Point3::new(x, y, z),
            dir: Dir3::new_unchecked(Vec3::new(a.cos(), a.sin(), 0.0)),
        };
        let hit = kernel().ray_cast(s, &ray, 100.0).unwrap().expect("a wall");
        lo = lo.min(hit.t);
        hi = hi.max(hit.t);
    }
    (lo, hi)
}

/// A 40 × 40 × 20 plate with a through hole of `d` at (20, 20) (a simple hole from a sketch
/// point on its bottom face); returns the document and the plate.
fn plate_with_hole(d: f64) -> (Document, BodyId) {
    let mut doc = Document::new("sol25");
    let (_, ext) = extrude_rects(
        &mut doc,
        &[[0.0, 0.0, 40.0, 40.0]],
        20.0,
        BodyOp::NewBody,
        vec![],
    );
    let mut s = SketchFeature::new(PlaneInput::OriginXY);
    let key = s
        .edit_sketch(|sk| sk.add_point(amg_core::Point2::new(20.0, 20.0)))
        .unwrap();
    let sk = add(&mut doc, FeatureBox::new(s));
    let mut h = Hole::simple(
        SketchId(sk),
        vec![amg_doc::stub::SketchEntityKey(u64::from(key.0))],
        &mm(d),
        "10 mm",
    );
    h.flip = true;
    h.extent = Extent::All;
    h.drill_point = DrillPoint::Flat;
    let hole = add(&mut doc, FeatureBox::new(h));
    ok(&doc, hole);
    (doc, body0(ext))
}

const M6_D1: f64 = 4.917_468_245_269_451;

/// Done-when 4: `clearance` on a modeled thread shifts its diameters by the radial amount: an
/// external M6 shrinks (major 6 − 2c, minor D1 − 2c), an internal M6 grows (minor D1 + 2c,
/// major 6 + 2c). Also an internal thread without clearance in a Ø4.9 hole (turned to D1
/// first).
#[test]
fn dw4_clearance_shifts_the_diameters_by_its_radial_amount() {
    let c = 0.2;
    // External: a Ø6 rod, clearance 0.2.
    let (mut doc, body) = rod(6.0, 10.0);
    let mut t = Thread::new(vec![cyl_face(&doc, body, 3.0)]).modeled();
    t.clearance = ex("0.2 mm");
    let f = add(&mut doc, FeatureBox::new(t));
    ok(&doc, f);
    let s = brep(&doc, body);
    valid(&s);
    let (lo, hi) = thread_radii(&s, 0.0, 10.0, 12.0);
    let (major, minor) = (2.0 * hi, 2.0 * lo);
    println!(
        "SOL-25 dw4 external c=0.2: major Ø {major:.7} (want {:.7}), minor Ø {minor:.7} (want {:.7})",
        6.0 - 2.0 * c,
        M6_D1 - 2.0 * c
    );
    assert!((major - (6.0 - 2.0 * c)).abs() < 1e-4, "major {major}");
    assert!((minor - (M6_D1 - 2.0 * c)).abs() < 1e-4, "minor {minor}");
    let (worst, n) = crest_pitch_error(&s, 3.0 - c, 10.0, 1.0);
    assert!(n >= 3 && worst < 1e-6, "pitch {worst:e} over {n} crests");
    assert!(
        named(&doc, body, f, "ThreadBlank") > 0,
        "turned to the blank"
    );
    // Internal: a Ø4.9 through hole in a plate, M6 inferred, clearance 0 and 0.2.
    for (clr, want_minor, want_major) in [(0.0, M6_D1, 6.0), (c, M6_D1 + 2.0 * c, 6.0 + 2.0 * c)] {
        let (mut doc, plate) = plate_with_hole(4.9);
        let mut t = Thread::new(vec![cyl_face(&doc, plate, 2.45)]).modeled();
        t.clearance = ex(&mm(clr));
        let t0 = Instant::now();
        let f = add(&mut doc, FeatureBox::new(t));
        let took = t0.elapsed();
        ok(&doc, f);
        let s = brep(&doc, plate);
        valid(&s);
        let (lo, hi) = wall_radii(&s, 20.0, 20.0, 10.0, 720);
        let (minor, major) = (2.0 * lo, 2.0 * hi);
        println!(
            "SOL-25 dw4 internal c={clr}: minor Ø {minor:.7} (want {want_minor:.7}), major Ø \
             {major:.7} (want {want_major:.7}); M6x20 internal recompute {took:?}"
        );
        assert!((minor - want_minor).abs() < 1e-4, "minor {minor}");
        assert!((major - want_major).abs() < 1e-4, "major {major}");
        if clr == 0.0 {
            golden("m6_int_in_4_9_hole", &s);
        }
    }
}

/// Length and offset: the thread starts at the rod's free (upper) end; `flip` starts it at the
/// other. Outside the range the rod keeps its Ø6.
#[test]
fn length_and_offset_place_the_thread_from_the_start_end() {
    for (flip, threaded_z, plain_z) in [(false, 14.0, 5.0), (true, 6.0, 15.0)] {
        let (mut doc, body) = rod(6.0, 20.0);
        let mut t = Thread::new(vec![cyl_face(&doc, body, 3.0)]).modeled();
        t.full_length = false;
        t.length = ex("8 mm");
        t.offset = ex("2 mm");
        t.flip = flip;
        let f = add(&mut doc, FeatureBox::new(t));
        ok(&doc, f);
        let s = brep(&doc, body);
        valid(&s);
        let r_at = |z: f64| {
            let pts = section_points(&s, &at_z(z));
            let lo = pts.iter().map(|p| radius(*p)).fold(f64::INFINITY, f64::min);
            let hi = pts.iter().map(|p| radius(*p)).fold(0.0, f64::max);
            (lo, hi)
        };
        let (lo, _) = r_at(threaded_z);
        assert!(
            (2.0 * lo - M6_D1).abs() < 1e-3,
            "flip {flip}: threaded at z={threaded_z}: {lo}"
        );
        for z in [plain_z, 19.5, 0.5] {
            let (lo, hi) = r_at(z);
            assert!(
                (lo - 3.0).abs() < 1e-6 && (hi - 3.0).abs() < 1e-6,
                "flip {flip}: plain at z={z}: {lo}..{hi}"
            );
        }
        // The thread ends inside the rod (both ends blind), 8 mm long from z = 18 (or 2).
        let (z0, z1) = if flip { (2.0, 10.0) } else { (10.0, 18.0) };
        let (lo, _) = thread_radii(&s, z0 + 1.0, z1 - 1.0, 12.0);
        assert!(
            (2.0 * lo - M6_D1).abs() < 1e-4,
            "flip {flip}: minor {}",
            2.0 * lo
        );
    }
    // Longer than the face: clamped with a warning.
    let (mut doc, body) = rod(6.0, 10.0);
    let mut t = Thread::new(vec![cyl_face(&doc, body, 3.0)]);
    t.full_length = false;
    t.length = ex("30 mm");
    let f = add(&mut doc, FeatureBox::new(t));
    assert!(matches!(health(&doc, f), Health::Warning(_)));
    let listed = cosmetic_threads(doc.design(), doc.evaluated());
    assert!((listed[0].length - 10.0).abs() < 1e-9);
}

/// Handedness: a right-hand crest at +y is a quarter pitch above the crest at +x (mod P), a
/// left-hand one three quarters.
#[test]
fn left_handed_threads_turn_the_other_way() {
    for (right, want) in [(true, 0.25), (false, 0.75)] {
        let (mut doc, body) = rod(6.0, 10.0);
        let mut t = Thread::new(vec![cyl_face(&doc, body, 3.0)]).modeled();
        t.right_handed = right;
        let f = add(&mut doc, FeatureBox::new(t));
        ok(&doc, f);
        let s = brep(&doc, body);
        let zx = crest_centres(&s, &Plane::XZ, |p| p.x, 3.0, 0.0, 10.0);
        let zy = crest_centres(&s, &Plane::YZ, |p| p.y, 3.0, 0.0, 10.0);
        let shift = (zy[0] - zx[0]).rem_euclid(1.0);
        println!("SOL-25 hand: right {right}: crest shift +x → +y {shift:.9} P");
        assert!((shift - want).abs() < 1e-6, "right {right}: {shift}");
    }
}

/// A rod standing on a wider disk: the thread starts at the free tip and stops half a pitch
/// before the shoulder, so the disk is not cut.
#[test]
fn a_thread_stops_before_a_shoulder() {
    let mut doc = Document::new("sol25");
    let disk = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "10 mm",
            "5 mm",
            OpTarget::default(),
        )),
    );
    let body = body0(disk);
    add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "3 mm",
            "25 mm",
            OpTarget {
                op: BodyOp::Join,
                participants: vec![body],
            },
        )),
    );
    let face = cyl_face(&doc, body, 3.0);
    let f = add(&mut doc, FeatureBox::new(Thread::new(vec![face]).modeled()));
    ok(&doc, f);
    let s = brep(&doc, body);
    valid(&s);
    // Inside the disk, just below the shoulder: only the disk's outer circle.
    for p in section_points(&s, &at_z(4.95)) {
        assert!(
            (radius(p) - 10.0).abs() < 1e-6,
            "the disk is cut at r {}",
            radius(p)
        );
    }
    let (lo, hi) = thread_radii(&s, 8.0, 24.0, 5.0);
    assert!((2.0 * lo - M6_D1).abs() < 1e-4 && (2.0 * hi - 6.0).abs() < 1e-4);
    golden("m6_ext_to_shoulder", &s);
}

/// Two rods in one feature: one cut, both threaded; the feature depends on both faces.
#[test]
fn several_faces_are_one_feature() {
    let mut doc = Document::new("sol25");
    let a = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "3 mm",
            "10 mm",
            OpTarget::default(),
        )),
    );
    // A second rod, Ø5, 20 mm along x.
    let mut frame = PrimitiveFrame::xy();
    frame.u = ex("20 mm");
    let b = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            frame,
            "2.5 mm",
            "10 mm",
            OpTarget::default(),
        )),
    );
    let fa = cyl_face(&doc, body0(a), 3.0);
    let mut fb = cyl_face(&doc, body0(b), 2.5);
    fb.key = 2;
    let t = Thread::new(vec![fa, fb]).modeled();
    let deps = t.inputs();
    assert!(deps.contains(&Dependency::Body(body0(a))));
    assert!(deps.contains(&Dependency::Body(body0(b))));
    let f = add(&mut doc, FeatureBox::new(t));
    ok(&doc, f);
    // Ø6 → M6, Ø5 → M5 (inferred per face).
    for (body, d, p) in [(body0(a), 6.0, 1.0), (body0(b), 5.0, 0.8)] {
        assert!(named(&doc, body, f, "Thread") > 0);
        let s = brep(&doc, body);
        valid(&s);
        let iso = Iso68 { major: d, pitch: p };
        let x0 = if body == body0(a) { 0.0 } else { 20.0 };
        let (lo, _) = wall_radii_from_outside(&s, x0, 5.0, d, 360);
        assert!(
            (2.0 * lo - iso.minor()).abs() < 1e-3,
            "Ø{d}: minor {}",
            2.0 * lo
        );
    }
}

/// The smallest distance from the axis `(x0, 0)` to a rod's surface at height `z`, by `n` ray
/// casts from outside (radius `d`) towards the axis; and the largest.
fn wall_radii_from_outside(s: &amg_brep::Shape, x0: f64, z: f64, d: f64, n: usize) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = 0.0_f64;
    for i in 0..n {
        #[allow(clippy::cast_precision_loss)]
        let a = 2.0 * PI * i as f64 / n as f64;
        let u = Vec3::new(a.cos(), a.sin(), 0.0);
        let ray = Ray3 {
            origin: Point3::new(x0, 0.0, z) + u * d,
            dir: Dir3::new_unchecked(-u),
        };
        let hit = kernel()
            .ray_cast(s, &ray, 2.0 * d)
            .unwrap()
            .expect("the rod");
        let r = d - hit.t;
        lo = lo.min(r);
        hi = hi.max(r);
    }
    (lo, hi)
}

/// Bad input fails with a clear message: a planar face, a cylinder no table fits.
#[test]
fn errors_are_clear() {
    let (mut doc, body) = rod(6.0, 10.0);
    let s = brep(&doc, body);
    let planar = (0..s.count(SubKind::Face))
        .find(|i| matches!(s.surface(amg_brep::FaceId(*i)), Surface::Plane(_)))
        .unwrap();
    let r = topo_ref_at(
        &**doc.evaluated(),
        default_kernel(),
        body,
        TopoKind::Face,
        planar,
    )
    .unwrap();
    let f = add(&mut doc, FeatureBox::new(Thread::new(vec![r])));
    match health(&doc, f) {
        Health::Error(d) => assert!(d.message.contains("cylindrical"), "{}", d.message),
        other => panic!("{other:?}"),
    }
    let (mut doc, body) = rod(200.0, 10.0);
    let face = cyl_face(&doc, body, 100.0);
    let f = add(&mut doc, FeatureBox::new(Thread::new(vec![face])));
    match health(&doc, f) {
        Health::Error(d) => assert!(d.message.contains("choose a size"), "{}", d.message),
        other => panic!("{other:?}"),
    }
}
