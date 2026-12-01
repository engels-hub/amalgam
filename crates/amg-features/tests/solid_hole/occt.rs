//! The OCCT half of the SOL-12 tests: goldens `tests/golden/solid/sol12_*.toml` with analytic
//! volumes, TNP-X5, the modelled M6 thread, cosmetic threads and the print clearance.

use std::f64::consts::PI;
use std::time::Instant;

use amg_brep::{BrepKernel, CheckOpts, SubKind};
use amg_core::{Dir3, Point2, Point3, Ray3, Vec3};
use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
use amg_doc::{Command, ConstructionId, Health, MatchQuality};
use amg_features::construct::{ConstructPlane, PlaneDef};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{BodyOp, Chamfer, cosmetic_threads};

use super::*;

const REL: f64 = 1e-9;
/// The plate: 40 × 40 × 20, holes from its bottom face (z = 0) upwards at (20, 20).
const T: f64 = 20.0;

#[track_caller]
fn golden(case: &str, s: &amg_brep::Shape) {
    check_golden_as("sol12", REL, case, s);
}

#[track_caller]
fn ok(doc: &Document, f: FeatureId) {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
}

#[track_caller]
fn valid(s: &amg_brep::Shape) {
    assert!(kernel().check(s, &CheckOpts::default()).valid, "valid");
}

/// A plate and a sketch on XY with points at `pts`; returns (doc, plate body, sketch, keys).
fn plate_with_points(pts: &[[f64; 2]]) -> (Document, BodyId, FeatureId, Vec<SketchEntityKey>) {
    let mut doc = Document::new("sol12");
    let (_, ext) = extrude_rects(
        &mut doc,
        &[[0.0, 0.0, 40.0, 40.0]],
        T,
        BodyOp::NewBody,
        vec![],
    );
    let mut s = SketchFeature::new(PlaneInput::OriginXY);
    let keys = s
        .edit_sketch(|sk| {
            pts.iter()
                .map(|p| sk.add_point(Point2::new(p[0], p[1])))
                .collect::<Result<Vec<_>, _>>()
        })
        .unwrap()
        .into_iter()
        .map(|e| SketchEntityKey(u64::from(e.0)))
        .collect();
    let s = add(&mut doc, FeatureBox::new(s));
    (doc, body0(ext), s, keys)
}

/// A hole at the plate's centre point, drilled up (+z) from the bottom face.
fn centre_hole(sketch: FeatureId, keys: &[SketchEntityKey]) -> Hole {
    let mut h = Hole::simple(SketchId(sketch), keys.to_vec(), "5 mm", "10 mm");
    h.flip = true;
    h
}

/// Volume of the polygon `(r, z)` (closed, edges on the axis included) revolved about z.
fn revolved_volume(pts: &[(f64, f64)]) -> f64 {
    let mut v = 0.0;
    for i in 0..pts.len() {
        let (r0, z0) = pts[i];
        let (r1, z1) = pts[(i + 1) % pts.len()];
        v += PI / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1) * (z1 - z0);
    }
    v.abs()
}

const M6_D1: f64 = 6.0 - 1.25 * 0.866_025_403_784_438_6;

#[derive(Clone, Copy, Debug)]
enum Type {
    Simple,
    CBore,
    CSink,
}
#[derive(Clone, Copy, Debug)]
enum Tap {
    Simple,
    Clearance,
    Tapped,
}
#[derive(Clone, Copy, Debug)]
enum Ext {
    Distance,
    To,
    All,
}

fn hole_of(
    t: Type,
    tap: Tap,
    angle: bool,
    e: Ext,
    sketch: FeatureId,
    keys: &[SketchEntityKey],
    plane: Option<ConstructionId>,
) -> Hole {
    let mut h = centre_hole(sketch, keys);
    h.hole = match t {
        Type::Simple => HoleType::Simple,
        Type::CBore => HoleType::Counterbore {
            diameter: ex("11 mm"),
            depth: ex("6.4 mm"),
        },
        Type::CSink => HoleType::Countersink {
            diameter: ex("13.44 mm"),
            angle: ex("90 deg"),
        },
    };
    h.tap = match tap {
        Tap::Simple => TapType::Simple {
            diameter: ex("5 mm"),
        },
        Tap::Clearance => TapType::Clearance {
            size: ThreadSize::iso("M6x1"),
            fit: Fit::Normal,
        },
        Tap::Tapped => TapType::Tapped {
            size: ThreadSize::iso("M6x1"),
            modeled: false,
            thread_depth: None,
        },
    };
    h.drill_point = if angle {
        DrillPoint::Angle(ex("118 deg"))
    } else {
        DrillPoint::Flat
    };
    h.extent = match e {
        Ext::Distance => Extent::Distance(ex("10 mm")),
        Ext::To => Extent::ToObject {
            target: EntityRef::Construction(plane.unwrap()),
            offset: ex("1 mm"),
            extend: false,
        },
        Ext::All => Extent::All,
    };
    h
}

/// The analytic section `(r, z)` of a hole `depth` deep (z up from the bottom face).
fn section(t: Type, tap: Tap, angle: bool, depth: f64) -> Vec<(f64, f64)> {
    let r = match tap {
        Tap::Simple => 2.5,
        Tap::Clearance => 3.3,
        Tap::Tapped => M6_D1 / 2.0,
    };
    let mut v = vec![(0.0, 0.0)];
    match t {
        Type::Simple => v.push((r, 0.0)),
        Type::CBore => v.extend([(5.5, 0.0), (5.5, 6.4), (r, 6.4)]),
        Type::CSink => v.extend([(6.72, 0.0), (r, 6.72 - r)]),
    }
    v.push((r, depth));
    if angle {
        v.push((0.0, depth + r / (59f64.to_radians()).tan()));
    } else {
        v.push((0.0, depth));
    }
    v
}

/// Done-when 1: every hole type × {simple, clearance, tapped} × {flat, 118°} on a distance, to an
/// offset plane, and through all: golden metrics and the analytic volume within 1e-9.
#[test]
fn dw1_goldens_for_every_type_tap_drill_point_and_extent() {
    let (mut doc, plate, sk, keys) = plate_with_points(&[[20.0, 20.0]]);
    let plane = add(
        &mut doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: RefInput::Origin(OriginEntity::XYPlane),
                distance: ex("14 mm"),
            },
        }),
    );
    let plane = ConstructionId(plane);
    let plate_volume = 40.0 * 40.0 * T;
    let mut hole_id: Option<FeatureId> = None;
    let mut n = 0;
    let t0 = Instant::now();
    for e in [Ext::Distance, Ext::To, Ext::All] {
        for t in [Type::Simple, Type::CBore, Type::CSink] {
            for tap in [Tap::Simple, Tap::Clearance, Tap::Tapped] {
                for angle in [false, true] {
                    // "All" has no drill point: one case per type and tap.
                    if matches!(e, Ext::All) && angle {
                        continue;
                    }
                    let h = hole_of(t, tap, angle, e, sk, &keys, Some(plane));
                    let id = match hole_id {
                        None => {
                            let id = add(&mut doc, FeatureBox::new(h));
                            hole_id = Some(id);
                            id
                        }
                        Some(id) => {
                            edit(&mut doc, id, FeatureBox::new(h));
                            id
                        }
                    };
                    ok(&doc, id);
                    let s = brep(&doc, plate);
                    let (depth, ang) = match e {
                        Ext::Distance => (10.0, angle),
                        Ext::To => (15.0, angle),
                        Ext::All => (T, false),
                    };
                    let want = plate_volume - revolved_volume(&section(t, tap, ang, depth));
                    assert_rel(volume(&s), want, REL);
                    valid(&s);
                    let case = format!(
                        "{}_{}_{}_{}",
                        format!("{e:?}").to_lowercase(),
                        format!("{t:?}").to_lowercase(),
                        format!("{tap:?}").to_lowercase(),
                        if ang { "118" } else { "flat" }
                    );
                    golden(&case, &s);
                    n += 1;
                }
            }
        }
    }
    assert_eq!(n, 45);
    println!("SOL-12 dw1: {n} golden cases in {:?}", t0.elapsed());
}

/// The faces of `body` named by `feature` with role `tag`, with their sources.
fn named(doc: &Document, body: BodyId, feature: FeatureId, tag: &str) -> Vec<String> {
    let ev: &amg_doc::Evaluated = doc.evaluated();
    let naming = ev.body(body).unwrap().naming.clone().unwrap();
    let s = brep(doc, body);
    (0..s.count(SubKind::Face))
        .filter_map(|i| naming.name_of(TopoKind::Face, i))
        .filter(|n| {
            matches!(n.origin(), Some(amg_doc::naming::NameSeg::Gen { feature: f, role, .. })
                if *f == feature && role.tag == tag)
        })
        .map(|n| format!("{n:?}"))
        .collect()
}

/// `$pick`: the edge whose centroid is nearest to `near`.
fn pick_edge(doc: &Document, body: BodyId, near: [f64; 3]) -> TopoRef {
    let ev: &amg_doc::Evaluated = doc.evaluated();
    let geom = KernelGeom::new(ev, default_kernel());
    let near = Point3::from_array(near);
    let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, body, TopoKind::Edge)
        .into_iter()
        .map(|(i, fp)| ((fp.centroid - near).length(), i))
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut r = topo_ref_at(ev, default_kernel(), body, TopoKind::Edge, found[0].1).unwrap();
    r.key = 1;
    r
}

/// Done-when 2 (TNP-X5): holes at sketch points P1..P3, a chamfer on hole P3's entry edge;
/// deleting P1 keeps the names of the other holes and the chamfer resolves `Exact`.
#[test]
fn dw2_tnp_x5_deleting_a_point_keeps_the_other_holes_names() {
    let (mut doc, plate, sk, keys) = plate_with_points(&[[10.0, 10.0], [20.0, 20.0], [30.0, 30.0]]);
    let mut h = centre_hole(sk, &keys);
    h.extent = Extent::Distance(ex("8 mm"));
    let hole = add(&mut doc, FeatureBox::new(h));
    ok(&doc, hole);
    assert_eq!(named(&doc, plate, hole, "Bore").len(), 3);
    let before: Vec<String> = named(&doc, plate, hole, "Bore");
    // Hole P3's entry circle at the bottom face: centroid (30, 30, 0).
    let e = pick_edge(&doc, plate, [30.0, 30.0, 0.0]);
    let ch = add(&mut doc, FeatureBox::new(Chamfer::equal(vec![e], "0.5 mm")));
    ok(&doc, ch);
    // Delete P1 from the sketch.
    let node = doc
        .design()
        .timeline()
        .nodes()
        .find(|n| n.id == sk)
        .unwrap();
    let mut s = node
        .feature
        .downcast_ref::<SketchFeature>()
        .unwrap()
        .clone();
    let p1 = amg_sketch::EntityId(u32::try_from(keys[0].0).unwrap());
    s.edit_sketch(|sk| sk.remove_entities(&[p1])).unwrap();
    edit(&mut doc, sk, FeatureBox::new(s));
    // The hole drops P1 with a warning; the other holes keep their names.
    assert!(
        matches!(health(&doc, hole), Health::Warning(_)),
        "{:?}",
        health(&doc, hole)
    );
    let after = named(&doc, plate, hole, "Bore");
    assert_eq!(after.len(), 2);
    assert!(
        after.iter().all(|n| before.contains(n)),
        "{after:?} ⊄ {before:?}"
    );
    ok(&doc, ch);
    let node = doc.evaluated().node(ch).unwrap();
    let rec = &node.resolutions[0];
    let res = &rec.result.as_ref().expect("resolved")[0];
    assert_eq!(res.quality, MatchQuality::Exact, "TNP-X5 expects Ok Exact");
    let Some(EntityRef::Topo(t)) = rec.current.first() else {
        panic!("{rec:?}");
    };
    let fp = t.fingerprint.clone().unwrap();
    assert!(
        (fp.centroid - Point3::new(30.0, 30.0, 0.0)).length() < 0.6,
        "{fp:?}"
    );
    // One hole fewer: between the plate minus two and minus three holes (the chamfer).
    let r = 2.5;
    let one = revolved_volume(&[
        (0.0, 0.0),
        (r, 0.0),
        (r, 8.0),
        (0.0, 8.0 + r / 59f64.to_radians().tan()),
    ]);
    let got = volume(&brep(&doc, plate));
    let plate_v = 40.0 * 40.0 * T;
    assert!(
        got < plate_v - 2.0 * one && got > plate_v - 3.0 * one,
        "{got}"
    );
}

/// Measured radius of the hole wall at height `z` on the axis through `(x, y)`: the nearest
/// wall over `n` directions (min) and the farthest (max).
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

fn modeled_m6(sk: FeatureId, keys: &[SketchEntityKey], clearance: &str) -> Hole {
    let mut h = centre_hole(sk, keys);
    h.tap = TapType::Tapped {
        size: ThreadSize::iso("M6x1"),
        modeled: true,
        thread_depth: None,
    };
    h.drill_point = DrillPoint::Flat;
    h.extent = Extent::Distance(ex("20 mm"));
    h.clearance = ex(clearance);
    h
}

/// Done-when 4: a modelled M6 tapped hole (M6 × 20 through the plate) is valid and its minor
/// diameter measures 4.917 ± 1e-3; the major (root) diameter 6.
#[test]
fn dw4_modeled_m6_tapped_hole_is_valid_with_the_iso_minor_diameter() {
    let (mut doc, plate, sk, keys) = plate_with_points(&[[20.0, 20.0]]);
    let t0 = Instant::now();
    let hole = add(&mut doc, FeatureBox::new(modeled_m6(sk, &keys, "0 mm")));
    let full = t0.elapsed();
    ok(&doc, hole);
    let s = brep(&doc, plate);
    valid(&s);
    let (minor, major) = wall_radii(&s, 20.0, 20.0, 10.0, 720);
    println!(
        "SOL-12 dw4: modeled M6x20 full recompute {full:?}; minor Ø {:.6}, major Ø {:.6}, {} faces",
        2.0 * minor,
        2.0 * major,
        s.count(SubKind::Face)
    );
    assert!((2.0 * minor - 4.917).abs() <= 1e-3, "minor {}", 2.0 * minor);
    assert!((2.0 * minor - M6_D1).abs() <= 1e-4, "minor {}", 2.0 * minor);
    assert!((2.0 * major - 6.0).abs() <= 1e-3, "major {}", 2.0 * major);
    assert!(
        !named(&doc, plate, hole, "Thread").is_empty(),
        "thread faces are named"
    );
    // No cosmetic thread for a modelled one.
    assert!(cosmetic_threads(doc.design(), doc.evaluated()).is_empty());
}

/// Done-when 5: `cosmetic_threads` lists a tapped hole with its size and length (the full bore,
/// or the tap depth), and a taper-tapped hole.
#[test]
fn dw5_cosmetic_threads_list_tapped_holes_with_size_and_length() {
    let (mut doc, plate, sk, keys) = plate_with_points(&[[20.0, 20.0]]);
    let h = hole_of(
        Type::CBore,
        Tap::Tapped,
        true,
        Ext::Distance,
        sk,
        &keys,
        None,
    );
    let hole = add(&mut doc, FeatureBox::new(h.clone()));
    ok(&doc, hole);
    let list = cosmetic_threads(doc.design(), doc.evaluated());
    assert_eq!(list.len(), 1, "{list:?}");
    let c = &list[0];
    assert_eq!(c.body, plate);
    assert_eq!(c.size, ThreadSize::iso("M6x1"));
    assert_eq!(c.feature, hole);
    // The bore runs from the counterbore floor (6.4) to the depth (10).
    assert!((c.length - 3.6).abs() < 1e-9, "{}", c.length);
    let s = brep(&doc, plate);
    match s.surface(c.face) {
        amg_brep::geom::Surface::Cylinder { radius, .. } => {
            assert!((radius - M6_D1 / 2.0).abs() < 1e-9);
        }
        other => panic!("{other:?}"),
    }
    // A shorter tap depth limits the length; a simple hole has none.
    let mut h2 = hole_of(
        Type::Simple,
        Tap::Tapped,
        true,
        Ext::Distance,
        sk,
        &keys,
        None,
    );
    h2.tap = TapType::Tapped {
        size: ThreadSize::iso("M6x1"),
        modeled: false,
        thread_depth: Some(ex("6 mm")),
    };
    edit(&mut doc, hole, FeatureBox::new(h2));
    let list = cosmetic_threads(doc.design(), doc.evaluated());
    assert_eq!(list.len(), 1);
    assert!((list[0].length - 6.0).abs() < 1e-9, "{}", list[0].length);
    // Taper tapped: a cosmetic M10 on a 1:16 cone, analytic volume.
    let mut h3 = centre_hole(sk, &keys);
    h3.tap = TapType::TaperTapped {
        size: ThreadSize::iso("M10x1.5"),
    };
    h3.drill_point = DrillPoint::Flat;
    edit(&mut doc, hole, FeatureBox::new(h3));
    ok(&doc, hole);
    let list = cosmetic_threads(doc.design(), doc.evaluated());
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].size.designation, "M10x1.5");
    assert!((list[0].length - 10.0).abs() < 1e-9, "{}", list[0].length);
    let r0 = amg_brep::thread::Iso68 {
        major: 10.0,
        pitch: 1.5,
    }
    .minor()
        / 2.0;
    let r1 = r0 - 10.0 / 32.0;
    let want = 40.0 * 40.0 * T - revolved_volume(&[(0.0, 0.0), (r0, 0.0), (r1, 10.0), (0.0, 10.0)]);
    assert_rel(volume(&brep(&doc, plate)), want, REL);
    golden("taper_tapped_m10", &brep(&doc, plate));
    // No thread on a clearance hole.
    edit(
        &mut doc,
        hole,
        FeatureBox::new(hole_of(
            Type::Simple,
            Tap::Clearance,
            true,
            Ext::Distance,
            sk,
            &keys,
            None,
        )),
    );
    assert!(cosmetic_threads(doc.design(), doc.evaluated()).is_empty());
}

/// Done-when 6: `clearance` = 0.2 mm on an M6 clearance hole and on a modelled M6 thread adds
/// exactly 0.2 mm to the measured radii; a parameter drives it; 0 gives the ISO values.
#[test]
fn dw6_print_clearance_enlarges_holes_and_threads_by_its_radial_amount() {
    let (mut doc, plate, sk, keys) = plate_with_points(&[[20.0, 20.0]]);
    let mut h = hole_of(
        Type::Simple,
        Tap::Clearance,
        false,
        Ext::All,
        sk,
        &keys,
        None,
    );
    let hole = add(&mut doc, FeatureBox::new(h.clone()));
    ok(&doc, hole);
    let (r0, _) = wall_radii(&brep(&doc, plate), 20.0, 20.0, 10.0, 16);
    assert!((r0 - 3.3).abs() < 1e-9, "ISO 273 medium M6 = 6.6: {r0}");
    // Through a parameter.
    let param = match doc
        .apply(Command::AddParam {
            name: "print_clr".into(),
            expr: "0.2 mm".into(),
            unit: None,
            comment: String::new(),
        })
        .unwrap()
        .created
        .first()
    {
        Some(amg_doc::CreatedId::Param(p)) => *p,
        other => panic!("{other:?}"),
    };
    h.clearance = ex("print_clr");
    edit(&mut doc, hole, FeatureBox::new(h));
    ok(&doc, hole);
    let (r1, _) = wall_radii(&brep(&doc, plate), 20.0, 20.0, 10.0, 16);
    println!("SOL-12 dw6: clearance hole radius {r0:.9} -> {r1:.9}");
    assert!((r1 - r0 - 0.2).abs() < 1e-9, "{r1}");
    doc.apply(Command::SetParamExpr {
        id: param,
        expr: "0.3 mm".into(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let (r2, _) = wall_radii(&brep(&doc, plate), 20.0, 20.0, 10.0, 16);
    assert!(
        (r2 - r0 - 0.3).abs() < 1e-9,
        "the parameter recomputes: {r2}"
    );
    // A modelled thread: minor and major radii both grow by the clearance.
    edit(
        &mut doc,
        hole,
        FeatureBox::new(modeled_m6(sk, &keys, "0.2 mm")),
    );
    ok(&doc, hole);
    let s = brep(&doc, plate);
    valid(&s);
    let (minor, major) = wall_radii(&s, 20.0, 20.0, 10.0, 720);
    println!(
        "SOL-12 dw6: modeled M6 with 0.2 clearance: minor r {minor:.6} (ISO {:.6}), major r {major:.6} (ISO 3)",
        M6_D1 / 2.0
    );
    assert!((minor - (M6_D1 / 2.0 + 0.2)).abs() <= 1e-4, "{minor}");
    assert!((major - 3.2).abs() <= 1e-3, "{major}");
}

/// Placement on a face by two edge distances, and at a vertex along an axis.
#[test]
fn single_hole_on_a_face_and_a_hole_at_a_point() {
    let mut doc = Document::new("sol12-face");
    let (_, ext) = extrude_rects(
        &mut doc,
        &[[0.0, 0.0, 40.0, 30.0]],
        T,
        BodyOp::NewBody,
        vec![],
    );
    let plate = body0(ext);
    let ev: &amg_doc::Evaluated = doc.evaluated();
    let geom = KernelGeom::new(ev, default_kernel());
    let face_at = |c: [f64; 3]| {
        let i = GeomSource::all(&geom, plate, TopoKind::Face)
            .into_iter()
            .find(|(_, fp)| (fp.centroid - Point3::from_array(c)).length() < 1e-6)
            .unwrap()
            .0;
        let mut r = topo_ref_at(ev, default_kernel(), plate, TopoKind::Face, i).unwrap();
        r.key = 1;
        r
    };
    let top = face_at([20.0, 15.0, T]);
    // The top face's edges along x (y = 0) and along y (x = 0).
    let ex_ = pick_edge(&doc, plate, [20.0, 0.0, T]);
    let ey = pick_edge(&doc, plate, [0.0, 15.0, T]);
    let mut h = Hole::simple(SketchId(FeatureId(0)), Vec::new(), "6 mm", "8 mm");
    h.placement = HolePlacement::OnFace {
        face: top,
        refs: [(ex_, ex("7 mm")), (ey, ex("12 mm"))],
    };
    h.drill_point = DrillPoint::Flat;
    let hole = add(&mut doc, FeatureBox::new(h));
    ok(&doc, hole);
    let s = brep(&doc, plate);
    // The hole axis is at x = 12, y = 7 (distance 7 from y = 0, 12 from x = 0).
    let (lo, hi) = wall_radii(&s, 12.0, 7.0, T - 4.0, 16);
    assert!(
        (lo - 3.0).abs() < 1e-9 && (hi - 3.0).abs() < 1e-9,
        "{lo} {hi}"
    );
    assert_rel(volume(&s), 40.0 * 30.0 * T - PI * 9.0 * 8.0, REL);
    golden("on_face_flat", &s);
    // At the plate's corner vertex (40, 30, 20), along −z: the hole's axis is the corner edge,
    // so it cuts a quarter cylinder.
    let v = {
        let ev: &amg_doc::Evaluated = doc.evaluated();
        let geom = KernelGeom::new(ev, default_kernel());
        let i = GeomSource::all(&geom, plate, TopoKind::Vertex)
            .into_iter()
            .find(|(_, fp)| (fp.centroid - Point3::new(40.0, 30.0, T)).length() < 1e-6)
            .unwrap()
            .0;
        let mut r = topo_ref_at(ev, default_kernel(), plate, TopoKind::Vertex, i).unwrap();
        r.key = 2;
        r
    };
    let mut h = Hole::simple(SketchId(FeatureId(0)), Vec::new(), "4 mm", "5 mm");
    h.placement = HolePlacement::AtPoint {
        point: RefInput::Ref(EntityRef::Topo(v)),
        dir: Some(RefInput::Origin(OriginEntity::ZAxis)),
    };
    h.flip = true;
    h.drill_point = DrillPoint::Flat;
    let corner = add(&mut doc, FeatureBox::new(h));
    ok(&doc, corner);
    let s2 = brep(&doc, plate);
    assert_rel(volume(&s2), volume(&s) - PI * 4.0 * 5.0 / 4.0, REL);
    valid(&s2);
}

/// Holes at several points are one tool and one cut, each named by its point.
#[test]
fn several_points_are_one_cut() {
    let (mut doc, plate, sk, keys) =
        plate_with_points(&[[10.0, 10.0], [30.0, 10.0], [10.0, 30.0], [30.0, 30.0]]);
    let mut h = centre_hole(sk, &keys);
    h.drill_point = DrillPoint::Flat;
    let hole = add(&mut doc, FeatureBox::new(h));
    ok(&doc, hole);
    let one = PI * 6.25 * 10.0;
    assert_rel(volume(&brep(&doc, plate)), 40.0 * 40.0 * T - 4.0 * one, REL);
    assert_eq!(named(&doc, plate, hole, "Bore").len(), 4);
    assert_eq!(named(&doc, plate, hole, "Tip").len(), 4);
}

/// Bad input fails with a clear message: a to-object target parallel to the axis, a counterbore
/// narrower than the hole.
#[test]
fn errors_are_clear() {
    let (mut doc, _, sk, keys) = plate_with_points(&[[20.0, 20.0]]);
    let mut h = centre_hole(sk, &keys);
    h.hole = HoleType::Counterbore {
        diameter: ex("4 mm"),
        depth: ex("2 mm"),
    };
    let hole = add(&mut doc, FeatureBox::new(h));
    match health(&doc, hole) {
        Health::Error(d) => assert!(d.message.contains("counterbore"), "{}", d.message),
        other => panic!("{other:?}"),
    }
    let mut h = centre_hole(sk, &keys);
    h.extent = Extent::ToObject {
        target: EntityRef::Origin(OriginEntity::XZPlane),
        offset: ex("0 mm"),
        extend: false,
    };
    edit(&mut doc, hole, FeatureBox::new(h));
    assert!(matches!(health(&doc, hole), Health::Error(_)));
}
