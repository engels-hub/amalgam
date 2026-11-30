//! The OCCT half of the SOL-11 tests: lofts in documents (exact volumes, names, end
//! conditions, failures), the loft corpus through `solid.loft` (Done-when 1), the
//! correspondence timing (Done-when 2), the warnings (Done-when 3) and TNP-X4 (Done-when 4).

use std::f64::consts::PI;
use std::time::{Duration, Instant};

use amg_brep::robust::corpus::case::{
    Case, CaseInput, CorpusSource, ExpectOutcome, golden_kernel_dir,
};
use amg_brep::robust::corpus::harness::{
    Baseline, CaseRecord, Strategy, Verdict, run_loft_with, select,
};
use amg_brep::robust::loft::LoftEngine;
use amg_brep::{BrepKernel, CheckOpts, KernelConfig, OcctKernel, Shape, SubKind, Validate};
use amg_core::Point2;
use amg_doc::naming::{NameSeg, default_kernel, topo_ref_at};
use amg_doc::{BodyId, ConstructionId, FeatureBox, FeatureId, Health, MatchQuality, TopoKind};
use amg_features::construct::{ConstructPlane, OriginEntity, PlaneDef, RefInput};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::Fillet;
use amg_features::solid::loft::harness::{correspondence, run_loft};
use amg_sketch::{EntityId, Sketch, SketchError};

use super::*;

// ---- helpers ----------------------------------------------------------------------------------

/// The raw kernel of S20's loft harness (validation policy off).
fn raw() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Off,
        ..KernelConfig::default()
    })
}

/// A construction plane `z` mm above XY.
fn plane_at(doc: &mut Document, z: f64) -> PlaneInput {
    if z == 0.0 {
        return PlaneInput::OriginXY;
    }
    let p = add(
        doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: RefInput::Origin(OriginEntity::XYPlane),
                distance: ex(&format!("{z} mm")),
            },
        }),
    );
    PlaneInput::Ref(EntityRef::Construction(ConstructionId(p)))
}

fn sketch_at<T>(
    doc: &mut Document,
    z: f64,
    draw: impl FnOnce(&mut Sketch) -> Result<T, SketchError>,
) -> (FeatureId, SketchFeature, T) {
    let on = plane_at(doc, z);
    let mut f = SketchFeature::new(on);
    let out = f.edit_sketch(draw).unwrap();
    (add(doc, FeatureBox::new(f.clone())), f, out)
}

/// A polygon through `pts` at height `z`: (sketch, feature, point ids, line ids).
fn polygon_at(
    doc: &mut Document,
    z: f64,
    pts: &[[f64; 2]],
) -> (FeatureId, SketchFeature, Vec<EntityId>, Vec<EntityId>) {
    let (id, f, (p, l)) = sketch_at(doc, z, |s| {
        let p: Vec<EntityId> = pts
            .iter()
            .map(|q| s.add_point(Point2::new(q[0], q[1])))
            .collect::<Result<_, _>>()?;
        let n = p.len();
        let l = (0..n)
            .map(|i| s.add_line_between(p[i], p[(i + 1) % n]))
            .collect::<Result<Vec<_>, _>>()?;
        Ok((p, l))
    });
    (id, f, p, l)
}

fn square(h: f64) -> Vec<[f64; 2]> {
    vec![[-h, -h], [h, -h], [h, h], [-h, h]]
}

fn circle_at(doc: &mut Document, z: f64, r: f64) -> EntityRef {
    let (s, _, _) = sketch_at(doc, z, |s| s.add_circle(Point2::new(0.0, 0.0), r));
    profiles(doc, s).remove(0)
}

fn loft_doc(doc: &mut Document, l: Loft) -> FeatureId {
    add(doc, FeatureBox::new(l))
}

#[track_caller]
fn solid_of(doc: &Document, f: FeatureId) -> Shape {
    match health(doc, f) {
        Health::Ok | Health::Warning(_) => {}
        h => panic!("loft failed: {h:?}"),
    }
    let s = brep(doc, body0(f));
    assert!(kernel().check(&s, &CheckOpts::default()).valid, "valid");
    assert_eq!(s.solids().len(), 1, "one solid");
    s
}

/// The face of `naming` whose name has a `Gen` segment `tag#index` of the loft.
fn named_face(doc: &Document, b: BodyId, tag: &str, index: u32) -> Vec<u32> {
    let naming = doc.evaluated().body(b).unwrap().naming.clone().unwrap();
    let s = brep(doc, b);
    (0..s.count(SubKind::Face))
        .filter(|&i| {
            naming.name_of(TopoKind::Face, i).is_some_and(|n| {
                n.segments().iter().any(|seg| {
                    matches!(seg, NameSeg::Gen { role, .. } if role.tag == tag && role.index == index)
                })
            })
        })
        .collect()
}

fn warnings_of(doc: &Document, f: FeatureId) -> Vec<String> {
    match health(doc, f) {
        Health::Warning(w) => w.into_iter().map(|d| d.message).collect(),
        _ => Vec::new(),
    }
}

// ---- lofts in documents ------------------------------------------------------------------------

#[test]
fn ruled_square_frustum_and_cone_have_exact_volumes() {
    let mut doc = Document::new("frustum");
    let (a, ..) = polygon_at(&mut doc, 0.0, &square(10.0));
    let (b, ..) = polygon_at(&mut doc, 30.0, &square(5.0));
    let mut l = Loft::through(
        vec![profiles(&doc, a).remove(0), profiles(&doc, b).remove(0)],
        OpTarget::default(),
    );
    l.ruled = true;
    let f = loft_doc(&mut doc, l);
    let s = solid_of(&doc, f);
    // h/3 (A1 + A2 + sqrt(A1 A2)) = 10 (400 + 100 + 200).
    assert_rel(volume(&s), 7000.0, 1e-9);
    assert_eq!(faces(&s), 6);
    check_golden_as("sol11", 1e-9, "ruled_frustum", &s);
    // Circle r = 10 to a sketch point 30 mm above: a cone, π r² h / 3.
    let mut doc = Document::new("cone");
    let c = circle_at(&mut doc, 0.0, 10.0);
    let (p, _, apex) = sketch_at(&mut doc, 30.0, |s| s.add_point(Point2::new(0.0, 0.0)));
    let apex = EntityRef::SketchPoint {
        sketch: SketchId(p),
        point: SketchEntityKey(u64::from(apex.0)),
    };
    let mut l = Loft::through(vec![c, apex], OpTarget::default());
    l.ruled = true;
    let f = loft_doc(&mut doc, l);
    let s = solid_of(&doc, f);
    assert_rel(volume(&s), PI * 100.0 * 30.0 / 3.0, 1e-6);
}

#[test]
fn square_to_circle_names_laterals_by_section_zero_edges_and_caps() {
    let mut doc = Document::new("names");
    let (a, _, _, lines) = polygon_at(&mut doc, 0.0, &square(10.0));
    let c = circle_at(&mut doc, 30.0, 8.0);
    let l = Loft::through(vec![profiles(&doc, a).remove(0), c], OpTarget::default());
    let f = loft_doc(&mut doc, l);
    let s = solid_of(&doc, f);
    assert_eq!(faces(&s), 6, "4 laterals and 2 caps");
    check_golden_as("sol11", 1e-6, "square_to_circle", &s);
    let b = body0(f);
    for k in 0..4 {
        assert_eq!(named_face(&doc, b, "Lateral", k).len(), 1, "Lateral#{k}");
    }
    for k in 0..2 {
        assert_eq!(named_face(&doc, b, "LoftCap", k).len(), 1, "LoftCap#{k}");
    }
    // Every lateral comes from one of the square's lines, each line once.
    let naming = doc.evaluated().body(b).unwrap().naming.clone().unwrap();
    let mut sources: Vec<u64> = Vec::new();
    for k in 0..4 {
        let i = named_face(&doc, b, "Lateral", k)[0];
        let name = naming.name_of(TopoKind::Face, i).unwrap();
        let from = name.segments().iter().find_map(|seg| match seg {
            NameSeg::Gen {
                from: Some(amg_doc::naming::NameSource::SketchCurve { curve, .. }),
                ..
            } => Some(curve.0),
            _ => None,
        });
        sources.push(from.expect("a sketch-curve source"));
    }
    sources.sort_unstable();
    let mut want: Vec<u64> = lines.iter().map(|l| u64::from(l.0)).collect();
    want.sort_unstable();
    assert_eq!(sources, want);
    // The volume lies between the circle's and the square's prisms.
    let v = volume(&s);
    assert!(v > PI * 64.0 * 30.0 && v < 400.0 * 30.0, "{v}");
    assert!(
        warnings_of(&doc, f).is_empty(),
        "{:?}",
        warnings_of(&doc, f)
    );
}

#[test]
fn tangent_end_continues_a_cylinder_and_direction_end_computes() {
    let mut doc = Document::new("tangent");
    // A cylinder r = 10, h = 10, its top face is the first section.
    let (cs, _, _) = sketch_at(&mut doc, 0.0, |s| s.add_circle(Point2::new(0.0, 0.0), 10.0));
    let e =
        amg_features::solid::Extrude::distance(profiles(&doc, cs), "10 mm", OpTarget::default());
    let cyl = add(&mut doc, FeatureBox::new(e));
    let top = {
        let ev = doc.evaluated();
        let s = brep(&doc, body0(cyl));
        let i = (0..s.count(SubKind::Face))
            .find(|&i| {
                matches!(s.surface(amg_brep::FaceId(i)), amg_brep::geom::Surface::Plane(p) if (p.origin.z - 10.0).abs() < 1e-9)
            })
            .unwrap();
        topo_ref_at(&**ev, default_kernel(), body0(cyl), TopoKind::Face, i).unwrap()
    };
    let c = circle_at(&mut doc, 40.0, 5.0);
    let mut l = Loft::through(vec![EntityRef::Topo(top), c.clone()], OpTarget::default());
    l.sections[0].end = LoftEnd::Tangent { weight: ex("1") };
    let f = loft_doc(&mut doc, l.clone());
    let s = solid_of(&doc, f);
    assert!(volume(&s) > PI * 25.0 * 30.0, "{}", volume(&s));
    assert!(
        warnings_of(&doc, f).is_empty(),
        "own engine, no warning: {:?}",
        warnings_of(&doc, f)
    );
    // A direction end on the circle instead.
    let mut d = l;
    d.sections[0].end = LoftEnd::Free;
    d.sections[1].end = LoftEnd::Direction {
        angle: ex("10 deg"),
        weight: ex("1"),
    };
    let f = loft_doc(&mut doc, d);
    solid_of(&doc, f);
}

#[test]
fn one_section_fails_at_compute() {
    let mut doc = Document::new("one");
    let (a, ..) = polygon_at(&mut doc, 0.0, &square(10.0));
    let l = Loft::through(vec![profiles(&doc, a).remove(0)], OpTarget::default());
    let f = loft_doc(&mut doc, l);
    let Health::Error(d) = health(&doc, f) else {
        panic!("{:?}", health(&doc, f));
    };
    assert!(d.message.contains("at least two sections"), "{}", d.message);
}

#[test]
fn coincident_sections_fail_and_highlight_the_section() {
    let mut doc = Document::new("coincident");
    let (a, ..) = polygon_at(&mut doc, 0.0, &square(10.0));
    let (b, ..) = polygon_at(&mut doc, 0.0, &square(5.0));
    let l = Loft::through(
        vec![profiles(&doc, a).remove(0), profiles(&doc, b).remove(0)],
        OpTarget::default(),
    );
    let f = loft_doc(&mut doc, l);
    let Health::Error(d) = health(&doc, f) else {
        panic!("{:?}", health(&doc, f));
    };
    assert!(d.message.contains("section 2"), "{}", d.message);
    assert!(
        d.entities
            .iter()
            .any(|e| matches!(e, EntityRef::Profile { sketch, .. } if *sketch == SketchId(b))),
        "{:?}",
        d.entities
    );
}

#[test]
fn a_loft_joins_and_cuts_like_every_solid_feature() {
    let mut doc = Document::new("ops");
    let (_, ext) = extrude_rects(
        &mut doc,
        &[[-20.0, -20.0, 20.0, 20.0]],
        5.0,
        BodyOp::NewBody,
        vec![],
    );
    let plate = body0(ext);
    let before = volume(&brep(&doc, plate));
    let (a, ..) = polygon_at(&mut doc, 5.0, &square(5.0));
    let c = circle_at(&mut doc, 25.0, 3.0);
    let joined = Loft::through(
        vec![profiles(&doc, a).remove(0), c],
        OpTarget {
            op: BodyOp::Join,
            participants: vec![plate],
        },
    );
    let f = loft_doc(&mut doc, joined);
    assert!(
        matches!(health(&doc, f), Health::Ok),
        "{:?}",
        health(&doc, f)
    );
    assert!(volume(&brep(&doc, plate)) > before + 900.0);
}

// ---- Done-when 3: warnings ---------------------------------------------------------------------

#[test]
fn dw3_high_twist_and_crossing_correspondence_are_feature_warnings() {
    let mut doc = Document::new("twist");
    let (a, ..) = polygon_at(&mut doc, 0.0, &square(10.0));
    let (b, ..) = polygon_at(&mut doc, 40.0, &square(10.0));
    let mut l = Loft::through(
        vec![profiles(&doc, a).remove(0), profiles(&doc, b).remove(0)],
        OpTarget::default(),
    );
    // A corner of the first square to a third of the way round the second: ≈ 120° of twist.
    l.mapping = vec![LoftMapPoint {
        section: 0,
        s_this: 0.0,
        s_next: 1.0 / 3.0,
    }];
    let f = loft_doc(&mut doc, l.clone());
    let w = warnings_of(&doc, f);
    eprintln!("SOL-11 dw3 warnings: {w:#?}");
    assert!(w.iter().any(|m| m.contains("twist by")), "{w:?}");
    assert!(w.iter().any(|m| m.contains("cross")), "{w:?}");
    let Health::Warning(d) = health(&doc, f) else {
        unreachable!()
    };
    // The warnings name both sections of the gap.
    let twist = d.iter().find(|x| x.message.contains("twist by")).unwrap();
    assert_eq!(twist.entities.len(), 2, "{:?}", twist.entities);
    solid_of(&doc, f);
    // The dialog's live read-out shows the same through the guide registration.
    let reg = dialog::guides("solid.loft").unwrap();
    let g = (reg.guides)(&l, doc.design(), doc.evaluated(), doc.design().root());
    assert!(!g.lines.is_empty());
    assert!(
        g.notes.iter().any(|n| n.starts_with("Twist 1 → 2")),
        "{:?}",
        g.notes
    );
    assert!(
        g.notes.iter().any(|n| n.contains("twist by")),
        "{:?}",
        g.notes
    );
    // Without the mapping: no twist, no warning.
    l.mapping.clear();
    let f = loft_doc(&mut doc, l);
    assert!(
        warnings_of(&doc, f).is_empty(),
        "{:?}",
        warnings_of(&doc, f)
    );
}

// ---- Done-when 2: preview and live correspondence ----------------------------------------------

#[test]
fn dw2_a_preview_computes_the_loft_and_the_guides_draw_the_correspondence() {
    let mut doc = Document::new("preview");
    let (a, ..) = polygon_at(&mut doc, 0.0, &square(10.0));
    let c = circle_at(&mut doc, 30.0, 8.0);
    let l = Loft::through(vec![profiles(&doc, a).remove(0), c], OpTarget::default());
    let reg = dialog::guides("solid.loft").unwrap();
    let start = Instant::now();
    let g = (reg.guides)(&l, doc.design(), doc.evaluated(), doc.design().root());
    let took = start.elapsed();
    eprintln!(
        "SOL-11 guides of square → circle: {} lines in {took:?}",
        g.lines.len()
    );
    // One line per matched vertex: the square's 4 corners.
    assert_eq!(g.lines.len(), 4, "{g:?}");
    for (p, q) in &g.lines {
        assert!(p.z.abs() < 1e-9 && (q.z - 30.0).abs() < 1e-9);
    }
    // The preview (interactive policy) builds the same solid.
    let root = doc.design().root();
    let ev = doc.evaluated();
    let mut ctx = amg_doc::RecomputeCtx::new(
        doc.design(),
        ev,
        FeatureId(9999),
        root,
        ComputeMode::Preview,
    );
    let mut class = None;
    let (out, engine) = l.compute_classified(&mut ctx, &mut class).unwrap();
    assert_eq!(engine, LoftEngine::Own);
    assert_eq!(out.bodies.len(), 1);
}

// ---- the corpus (Done-when 1 and 2) -------------------------------------------------------------

fn is_lfs_pointer(path: &std::path::Path) -> bool {
    std::fs::read(path).is_ok_and(|b| b.starts_with(b"version https://git-lfs.github.com/spec/v1"))
}

/// S20's loft corpus without un-fetched LFS pointers (which fail instead with
/// `AMG_REQUIRE_TESTDATA=1`), as `amg-brep/tests/kernel_corpus.rs` loads it.
fn corpus() -> Vec<Case> {
    let require = std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1");
    CorpusSource::loft()
        .load()
        .expect("corpus")
        .into_iter()
        .filter(|c| match &c.input {
            CaseInput::Dir { dir, .. } => {
                let input = dir.join("inputs").join("0.brep");
                let pointer = is_lfs_pointer(&input);
                assert!(
                    !(pointer && require),
                    "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1",
                    input.display()
                );
                if pointer {
                    eprintln!("SKIP: {} is an un-fetched git-LFS pointer", input.display());
                }
                !pointer
            }
            CaseInput::Fillet(_) | CaseInput::Loft(_) => true,
        })
        .collect()
}

/// KH-08's documented volume exception (`amg-brep/tests/kernel_corpus.rs`): `amg_nurbs`' G1
/// repair re-approximates this skin (2.4e-5 relative volume error); the builder baseline does
/// not pass it either.
const VOLUME_EXCEPTIONS: [&str; 1] = ["loft/handmade/circle-3-arcs-to-4-arcs"];

/// An invalid `Ok` that is not the excepted volume.
fn really_invalid(r: &CaseRecord) -> bool {
    r.verdict == Verdict::InvalidOk
        && !(VOLUME_EXCEPTIONS.contains(&r.id.as_str())
            && r.problems.iter().all(|p| p.starts_with("volume ")))
}

/// Every case through `solid.loft` (full compute), judged like the `builder` strategy.
fn through_feature(cases: &[Case]) -> Vec<CaseRecord> {
    let k = raw();
    cases
        .iter()
        .map(|c| {
            run_loft_with(&k, c, &mut |spec| {
                run_loft(&k, spec, ComputeMode::Full)
                    .map(|r| (r.shape, Some(r.engine)))
                    .map_err(|e| e.to_kernel_error())
            })
        })
        .collect()
}

/// The success rate over cases expecting success; prints the failures. Returns (passed, of).
fn rate(records: &[CaseRecord]) -> (usize, usize) {
    for r in records.iter().filter(|r| !r.passed) {
        eprintln!(
            "not passing: {} {:?} {:?} {}",
            r.id,
            r.verdict,
            r.failure_class,
            r.message.clone().unwrap_or_else(|| r.problems.join("; "))
        );
    }
    let ok: Vec<&CaseRecord> = records
        .iter()
        .filter(|r| r.expect == ExpectOutcome::Success)
        .collect();
    (ok.iter().filter(|r| r.passed).count(), ok.len())
}

/// The cases KH-18's builder baseline passes that the feature does not.
fn lost(records: &[CaseRecord]) -> Vec<String> {
    let base = Baseline::load(&golden_kernel_dir().join("loft-baseline.toml")).expect("baseline");
    let want = base.passing(Strategy::Builder);
    records
        .iter()
        .filter(|r| want.contains(r.id.as_str()) && !r.passed)
        .map(|r| r.id.clone())
        .collect()
}

/// The `solid.loft` correspondence time (S20 `prepare` through the feature) per case, sorted.
fn correspondence_times(cases: &[Case]) -> Vec<Duration> {
    let k = raw();
    let mut t: Vec<Duration> = cases
        .iter()
        .filter_map(|c| {
            let p = c.prepare(&k).ok()?;
            let spec = amg_brep::robust::corpus::loft::loft_spec(&p).ok()?;
            correspondence(&k, &spec).ok().map(|(_, d)| d)
        })
        .collect();
    t.sort_unstable();
    t
}

#[test]
fn golden_sol11_loft_corpus_smoke_through_the_feature() {
    let cases = select(corpus(), &["smoke".to_owned()], None);
    assert!(cases.len() >= 10, "{} smoke cases", cases.len());
    let start = Instant::now();
    let records = through_feature(&cases);
    let (passed, of) = rate(&records);
    eprintln!(
        "SOL-11 smoke: solid.loft {passed}/{of} in {:?}",
        start.elapsed()
    );
    for r in &records {
        assert!(!really_invalid(r), "{}: {:?}", r.id, r.problems);
    }
    let lost = lost(&records);
    assert!(
        lost.is_empty(),
        "lost against the builder baseline: {lost:?}"
    );
    // Done-when 2 on the smoke subset: the median correspondence time.
    let t = correspondence_times(&cases);
    let median = t[t.len() / 2];
    eprintln!(
        "SOL-11 smoke correspondence: median {median:?}, max {:?}",
        t[t.len() - 1]
    );
    assert!(median < Duration::from_millis(20), "median {median:?}");
}

/// The whole corpus (Done-when 1 and 2 measured).
#[test]
#[ignore = "full loft corpus (about 160 cases); run before closing SOL-11"]
fn sol11_full_loft_corpus_through_the_feature() {
    let cases = corpus();
    let start = Instant::now();
    let records = through_feature(&cases);
    let took = start.elapsed();
    let (passed, of) = rate(&records);
    #[allow(clippy::cast_precision_loss, reason = "case counts")]
    let pct = 100.0 * passed as f64 / of as f64;
    let clean: Vec<&CaseRecord> = records
        .iter()
        .filter(|r| r.expect == ExpectOutcome::CleanFailure)
        .collect();
    let clean_ok = clean.iter().filter(|r| r.passed).count();
    let invalid: Vec<&str> = records
        .iter()
        .filter(|r| r.verdict == Verdict::InvalidOk)
        .map(|r| r.id.as_str())
        .collect();
    assert!(
        !records.iter().any(really_invalid),
        "invalid Ok beyond the volume exception: {invalid:?}"
    );
    let mut engines: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    for r in records.iter().filter(|r| r.passed) {
        *engines.entry(format!("{:?}", r.engine)).or_default() += 1;
    }
    let lost = lost(&records);
    let t = correspondence_times(&cases);
    let median = t[t.len() / 2];
    let p90 = t[t.len() * 9 / 10];
    eprintln!(
        "SOL-11 full corpus: solid.loft {passed}/{of} = {pct:.1} % expecting success; clean \
         failures {clean_ok}/{}; invalid Ok {invalid:?}; engines {engines:?}; lost against \
         the builder baseline {lost:?}; {} cases in {took:?}; correspondence median {median:?}, \
         p90 {p90:?}, max {:?} over {} cases",
        clean.len(),
        records.len(),
        t[t.len() - 1],
        t.len()
    );
    assert!(pct >= 98.0, "success {pct}");
    assert!(
        lost.is_empty(),
        "lost against the builder baseline: {lost:?}"
    );
    assert!(median < Duration::from_millis(20), "median {median:?}");
}

// ---- Done-when 4: TNP-X4 ------------------------------------------------------------------------

#[test]
fn dw4_tnp_x4_fillet_on_a_lateral_cap_edge_after_square_to_pentagon() {
    let mut doc = Document::new("tnp-x4");
    let (sk, sq, pts, lines) = polygon_at(&mut doc, 0.0, &square(10.0));
    let c = circle_at(&mut doc, 30.0, 8.0);
    let l = Loft::through(
        vec![profiles(&doc, sk).remove(0), c.clone()],
        OpTarget::default(),
    );
    let loft = loft_doc(&mut doc, l);
    solid_of(&doc, loft);
    let b = body0(loft);
    // Lateral #2's edge on the square's cap.
    let lat = named_face(&doc, b, "Lateral", 2)[0];
    let cap = named_face(&doc, b, "LoftCap", 0)[0];
    let s = brep(&doc, b);
    let edge = s
        .face_edges(amg_brep::FaceId(lat))
        .iter()
        .copied()
        .find(|e| s.face_edges(amg_brep::FaceId(cap)).contains(e))
        .expect("a shared edge");
    let mut r = topo_ref_at(
        &**doc.evaluated(),
        default_kernel(),
        b,
        TopoKind::Edge,
        edge.0,
    )
    .unwrap();
    r.key = 1;
    let fil = add(&mut doc, FeatureBox::new(Fillet::constant(vec![r], "1 mm")));
    assert!(
        matches!(health(&doc, fil), Health::Ok),
        "{:?}",
        health(&doc, fil)
    );
    // Square → pentagon: a new corner below the bottom side (the line from corner 0 to 1).
    let mut penta = sq;
    penta
        .edit_sketch(|s| {
            s.remove_entities(&[lines[0]])?;
            let p = s.add_point(Point2::new(0.0, -16.0))?;
            s.add_line_between(pts[0], p)?;
            s.add_line_between(p, pts[1])?;
            Ok(())
        })
        .unwrap();
    edit(&mut doc, sk, FeatureBox::new(penta));
    // The loft takes the pentagon's region (as a user re-picking the profile would).
    let l = Loft::through(vec![profiles(&doc, sk).remove(0), c], OpTarget::default());
    edit(&mut doc, loft, FeatureBox::new(l));
    let s = solid_of(&doc, loft);
    let lat: Vec<Vec<u32>> = (0..6).map(|k| named_face(&doc, b, "Lateral", k)).collect();
    eprintln!(
        "SOL-11 TNP-X4: pentagon loft {} faces, laterals by index {lat:?}",
        faces(&s)
    );
    // 5 laterals, 2 caps and the fillet's blend (the fillet still applies, see below).
    assert_eq!(faces(&s), 8);
    assert!(
        lat[..5].iter().all(|f| f.len() == 1) && lat[5].is_empty(),
        "{lat:?}"
    );
    let h = health(&doc, fil);
    let quality = doc.evaluated().node(fil).and_then(|n| {
        n.resolutions
            .first()
            .and_then(|rec| rec.result.as_ref().ok())
            .and_then(|r| r.first().map(|x| x.quality))
    });
    eprintln!("SOL-11 TNP-X4: fillet health {h:?}, resolution quality {quality:?}");
    let expected = match &h {
        Health::Error(d) => {
            d.message.to_lowercase().contains("not found")
                || d.message.to_lowercase().contains("notfound")
        }
        Health::Warning(_) => true,
        _ => false,
    };
    assert!(
        expected && quality != Some(MatchQuality::Exact),
        "TNP-X4 expects Error NotFound or Warning, got {h:?} ({quality:?})"
    );
}
