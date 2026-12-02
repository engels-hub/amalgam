//! IO-20: topological naming of imported B-rep bodies (needs `--features occt`).
//!
//! `io.import_brep` names its bodies by index (`BodyNaming::for_import`, naming note §4.6), so
//! the faces, edges and vertices of an imported STEP part can be picked and referenced like
//! those of a modelled part. One test per Done-when item:
//!
//! 1. every face, edge and vertex of corpus STEP parts has a reference, and every reference
//!    resolves `Exact` to the same entity after save / load (with and without the cache) and
//!    after a recompute that moves the part;
//! 2. Fillet, Shell and Sketch-on-face on faces and edges of an imported STEP part, end to end
//!    (the Volumetric Lattice open face / solid region on `filleted_box.step` is
//!    `implicit_lattice.rs`, now on the real import path);
//! 3. imports in existing documents get names on their next recompute (the cache-key revision,
//!    `amg-doc/tests/output_revision.rs`), and the stored feature data keeps its format;
//! 4. naming adds ≤ 5 % to importing the largest corpus STEP file (`plate_with_holes.step`,
//!    1030 faces).
//!
//! Corpus files that are un-fetched git-LFS pointers are skipped unless
//! `AMG_REQUIRE_TESTDATA=1`.
#![cfg(feature = "occt")]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

mod solid_common;

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use amg_brep::{BrepKernel, CheckOpts, SubKind};
use amg_core::{Point2, Point3, Transform, Vec3};
use amg_doc::naming::{GeomSource, KernelGeom, NameSeg, default_kernel, resolve, topo_ref_at};
use amg_doc::{
    BodyId, BodyNaming, Document, EntityRef, FeatureBox, FeatureId, GeomClass, GeomFingerprint,
    Health, MatchQuality, SaveOptions, TopoKind, TopoRef, load, save,
};
use amg_features::io::{
    IMPORT_BREP_OUTPUT_REVISION, ImportBrepFeature, ImportChoices, ImportSource,
    import_brep_commands,
};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::{BodyOp, Extrude, Fillet, OpTarget, Shell};
use amg_io::Format;
use amg_io::brep::import_step_with;
use amg_jobs::JobCtx;
use amg_sketch::build;
use solid_common::{add, brep, edit, health, jobs, kernel, profiles, volume};

const KINDS: [TopoKind; 3] = [TopoKind::Face, TopoKind::Edge, TopoKind::Vertex];

fn fixture(name: &str) -> Option<PathBuf> {
    amg_features::io::link();
    amg_features::solid::link();
    amg_features::sketch::link();
    amg_testkit::testdata(&format!("brep/step/{name}.step"))
}

fn tmp(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("io20-naming");
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

/// `path` imported through `io.import_brep` (components when `as_components`) into a new
/// document and recomputed: the document, the import features and the solid bodies (sorted).
fn import(path: &Path, as_components: bool) -> (Document, Vec<FeatureId>, Vec<BodyId>) {
    let ctx = JobCtx::detached();
    let imported = import_step_with(path, &Default::default(), &ctx).unwrap();
    let source =
        ImportSource::from_path(path, Format::Step, imported.report.declared_unit, &ctx).unwrap();
    let mut doc = Document::new("io20");
    let root = doc.design().root();
    let mut choices = ImportChoices::new(root);
    choices.as_components = as_components;
    let plan = import_brep_commands(imported, source, &choices).unwrap();
    let out = plan.apply(&mut doc, root).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    for f in &out.features {
        assert_eq!(health(&doc, *f), Health::Ok, "import {f:?}");
    }
    let mut bodies: Vec<BodyId> = doc.evaluated().bodies().map(|(id, _)| id).collect();
    bodies.sort();
    (doc, out.features, bodies)
}

fn counts(doc: &Document, b: BodyId) -> [u32; 3] {
    let s = brep(doc, b);
    [SubKind::Face, SubKind::Edge, SubKind::Vertex].map(|k| s.count(k))
}

/// The reference of every face, edge and vertex of `b`, with the entity's fingerprint.
fn all_refs(doc: &Document, b: BodyId) -> Vec<(TopoKind, u32, TopoRef)> {
    let ev = &**doc.evaluated();
    let mut out = Vec::new();
    for (kind, n) in KINDS.into_iter().zip(counts(doc, b)) {
        assert!(kind != TopoKind::Face || n > 0, "{b:?} has faces");
        for i in 0..n {
            let r = topo_ref_at(ev, default_kernel(), b, kind, i)
                .unwrap_or_else(|| panic!("{b:?} {kind:?} {i} has no reference"));
            assert!(r.fingerprint.is_some(), "{b:?} {kind:?} {i} fingerprint");
            out.push((kind, i, r));
        }
    }
    out
}

/// Every reference resolves `Exact`, without a warning, to the entity it was made on.
#[track_caller]
fn assert_all_resolve(doc: &Document, refs: &[(TopoKind, u32, TopoRef)], what: &str) {
    let ev = &**doc.evaluated();
    let tol = &doc.design().meta().tolerance;
    for (kind, i, r) in refs {
        let rec = resolve(ev, default_kernel(), tol, r);
        let got = rec
            .result
            .as_ref()
            .unwrap_or_else(|e| panic!("{what}: {kind:?} {i}: {e:?}"));
        assert_eq!(got.len(), 1, "{what}: {kind:?} {i}");
        let x = &got[0];
        assert_eq!(
            (x.body, x.kind, x.index, x.quality, x.warning.is_none()),
            (r.body, *kind, *i, MatchQuality::Exact, true),
            "{what}: {kind:?} {i}"
        );
    }
}

/// The fingerprint of `(kind, i)` of `b` as it is now.
fn fingerprint(doc: &Document, b: BodyId, kind: TopoKind, i: u32) -> GeomFingerprint {
    KernelGeom::new(&**doc.evaluated(), default_kernel())
        .fingerprint(b, kind, i)
        .unwrap()
}

/// Replaces the placement of import feature `f` and recomputes; the import computes again.
fn move_import(doc: &mut Document, f: FeatureId, placement: Transform) {
    let (_, node) = doc.design().timeline().node(f).unwrap();
    let mut feat = node
        .feature
        .downcast_ref::<ImportBrepFeature>()
        .unwrap()
        .clone();
    feat.placement = placement;
    edit(doc, f, FeatureBox::new(feat));
    assert_eq!(health(doc, f), Health::Ok);
    assert!(
        doc.last_run().unwrap().computed.contains(&f),
        "the import recomputed"
    );
}

fn reopen(path: &Path) -> Document {
    let mut doc = load(path).unwrap().into_document();
    doc.recompute_blocking(jobs()).unwrap();
    doc
}

// ---------------------------------------------------------------- Done-when 1

#[test]
fn dw1_every_face_edge_and_vertex_of_an_imported_part_has_a_ref_that_survives_save_load_and_recompute()
 {
    for (name, as_components) in [
        ("filleted_box", true),
        ("box_ap242", true),
        ("bolt_pattern", true),
        ("two_roots", false),
        ("cylinder_ap203", true),
        ("nested_assembly", true),
        ("plate_with_holes", true),
    ] {
        let Some(path) = fixture(name) else {
            continue;
        };
        let (mut doc, features, bodies) = import(&path, as_components);
        let t0 = Instant::now();
        let refs: Vec<_> = bodies.iter().flat_map(|b| all_refs(&doc, *b)).collect();
        let t_refs = t0.elapsed();
        let per_kind = |k: TopoKind| refs.iter().filter(|r| r.0 == k).count();
        // Edges and vertices named by index (they share their faces with others).
        let own = refs
            .iter()
            .filter(|r| {
                r.0 != TopoKind::Face && matches!(r.2.name.origin(), Some(NameSeg::Gen { .. }))
            })
            .count();
        println!(
            "dw1 {name}: {} bodies, {} faces, {} edges, {} vertices ({own} edges and vertices named by index); refs made in {t_refs:?}",
            bodies.len(),
            per_kind(TopoKind::Face),
            per_kind(TopoKind::Edge),
            per_kind(TopoKind::Vertex)
        );
        // Names are unique per body and kind (a reference never names two entities).
        for b in &bodies {
            for k in KINDS {
                let mut names: Vec<_> = refs
                    .iter()
                    .filter(|r| r.2.body == *b && r.0 == k)
                    .map(|r| r.2.name.clone())
                    .collect();
                let n = names.len();
                names.sort();
                names.dedup();
                assert_eq!(names.len(), n, "{name} {b:?} {k:?}: duplicate names");
            }
        }
        assert_all_resolve(&doc, &refs, &format!("{name} as imported"));

        // Save / load, with the geometry cache (served from it) and compact (recomputed).
        for with_cache in [true, false] {
            let file = tmp(&format!("{name}-{with_cache}.amg"));
            let opts = SaveOptions {
                cache: with_cache.then(|| doc.cache_export()),
                ..SaveOptions::default()
            };
            save(&file, &doc.snapshot(), &opts).unwrap();
            let back = reopen(&file);
            let computed = &back.last_run().unwrap().computed;
            assert_eq!(
                features.iter().all(|f| computed.contains(f)),
                !with_cache,
                "{name}: cache {with_cache}, computed {computed:?}"
            );
            assert_all_resolve(
                &back,
                &refs,
                &format!("{name} reloaded (cache {with_cache})"),
            );
        }

        // A recompute that moves the part (rigid placement): every reference still resolves
        // to the same entity, which moved with the part.
        let t = Transform::from_translation(Vec3::new(12.5, -40.0, 7.25))
            * Transform::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let before = fingerprint(&doc, bodies[0], TopoKind::Face, 0);
        for f in &features {
            move_import(&mut doc, *f, t);
        }
        assert_all_resolve(&doc, &refs, &format!("{name} moved"));
        let after = fingerprint(&doc, bodies[0], TopoKind::Face, 0);
        let want = t.transform_point3(before.centroid);
        assert!(
            (after.centroid - want).length() < 1e-6,
            "{name}: face 0 moved with the part ({:?} vs {want:?})",
            after.centroid
        );
        assert!((after.measure - before.measure).abs() <= 1e-9 * before.measure.max(1.0));
    }
}

// ---------------------------------------------------------------- Done-when 2

/// The entity of `kind` of `b` whose fingerprint scores lowest under `score` (no ties).
fn pick(
    doc: &Document,
    b: BodyId,
    kind: TopoKind,
    score: impl Fn(&GeomFingerprint) -> f64,
) -> TopoRef {
    let ev = &**doc.evaluated();
    let geom = KernelGeom::new(ev, default_kernel());
    let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, b, kind)
        .into_iter()
        .map(|(i, fp)| (score(&fp), i))
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        found.len() > 1 && found[1].0 - found[0].0 > 1e-6,
        "tied pick"
    );
    let mut r = topo_ref_at(ev, default_kernel(), b, kind, found[0].1).unwrap();
    r.key = 1;
    r
}

/// The top face (largest centroid z among faces whose normal is +Z).
fn top_face(doc: &Document, b: BodyId) -> TopoRef {
    pick(doc, b, TopoKind::Face, |fp| match fp.axis {
        Some(a) if a.z > 0.999 => -fp.centroid.z,
        _ => f64::INFINITY,
    })
}

#[track_caller]
fn ok(doc: &Document, f: FeatureId) {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
}

#[track_caller]
fn valid(s: &amg_brep::Shape) {
    assert!(kernel().check(s, &CheckOpts::default()).valid, "valid");
}

#[track_caller]
fn assert_rel(got: f64, want: f64, rel: f64) {
    assert!(
        (got - want).abs() <= rel * want.abs(),
        "got {got}, want {want}"
    );
}

/// The only reference of feature `f` resolved `Exact`.
#[track_caller]
fn resolved_exact(doc: &Document, f: FeatureId) {
    let node = doc.evaluated().node(f).unwrap();
    assert!(!node.resolutions.is_empty(), "{f:?} has references");
    for rec in node.resolutions.iter() {
        let res = rec.result.as_ref().expect("resolved");
        assert!(
            res.iter().all(|x| x.quality == MatchQuality::Exact),
            "{rec:?}"
        );
    }
}

/// `box_ap242.step` (10 × 20 × 30 mm) as one imported body: (document, import, body).
fn imported_box() -> Option<(Document, FeatureId, BodyId)> {
    let path = fixture("box_ap242")?;
    let (doc, features, bodies) = import(&path, false);
    assert_eq!(bodies.len(), 1);
    let s = brep(&doc, bodies[0]);
    assert_rel(volume(&s), 6000.0, 1e-9);
    Some((doc, features[0], bodies[0]))
}

#[test]
fn dw2_fillet_on_an_edge_of_an_imported_step_part() {
    let Some((mut doc, imp, b)) = imported_box() else {
        return;
    };
    // The vertical (30 mm) edge at the box's (+x, +y) corner.
    let edge = pick(&doc, b, TopoKind::Edge, |fp| match fp.axis {
        Some(a) if a.z.abs() > 0.999 => -(fp.centroid.x + fp.centroid.y),
        _ => f64::INFINITY,
    });
    let len = edge.fingerprint.as_ref().unwrap().measure;
    let f = add(
        &mut doc,
        FeatureBox::new(Fillet::constant(vec![edge], "2 mm")),
    );
    ok(&doc, f);
    resolved_exact(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    assert_eq!(s.count(SubKind::Face), 7, "one fillet face added");
    let removed = (1.0 - std::f64::consts::FRAC_PI_4) * 4.0 * len;
    println!("dw2 fillet: edge {len} mm, volume {}", volume(&s));
    assert_rel(volume(&s), 6000.0 - removed, 1e-9);

    // The fillet follows the part when it moves, and after save / load.
    move_import(
        &mut doc,
        imp,
        Transform::from_translation(Vec3::new(0.0, 0.0, 50.0)),
    );
    ok(&doc, f);
    resolved_exact(&doc, f);
    assert_rel(volume(&brep(&doc, b)), 6000.0 - removed, 1e-9);
    let file = tmp("fillet.amg");
    save(&file, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let back = reopen(&file);
    ok(&back, f);
    resolved_exact(&back, f);
    assert_rel(volume(&brep(&back, b)), 6000.0 - removed, 1e-9);
}

#[test]
fn dw2_shell_removing_a_face_of_an_imported_step_part() {
    let Some((mut doc, _, b)) = imported_box() else {
        return;
    };
    let top = top_face(&doc, b);
    let f = add(&mut doc, FeatureBox::new(Shell::inside(vec![top], "1 mm")));
    ok(&doc, f);
    resolved_exact(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    // 10 × 20 × 30 open at the top, 1 mm walls and floor.
    let want = 6000.0 - 8.0 * 18.0 * 29.0;
    println!("dw2 shell: volume {} (want {want})", volume(&s));
    assert_rel(volume(&s), want, 1e-9);

    // An imported cylinder (`cylinder_ap203.step`), open at one planar end: curved walls.
    // (Not the filleted box: OCCT cannot shell it at all, every face being tangent to the
    // next; a kernel limit, see the IO-20 log.)
    let Some(path) = fixture("cylinder_ap203") else {
        return;
    };
    let (mut doc, _, bodies) = import(&path, false);
    let b = bodies[0];
    let v0 = volume(&brep(&doc, b));
    let side = pick(&doc, b, TopoKind::Face, |fp| match fp.class {
        GeomClass::Cylinder => 0.0,
        _ => 1.0,
    });
    let side = side.fingerprint.unwrap();
    let r = side.radius.unwrap();
    let h = side.measure / (2.0 * std::f64::consts::PI * r);
    let end = pick(&doc, b, TopoKind::Face, |fp| match fp.class {
        GeomClass::Plane => -(fp.centroid.x + 2.0 * fp.centroid.y + 3.0 * fp.centroid.z),
        _ => f64::INFINITY,
    });
    let f = add(&mut doc, FeatureBox::new(Shell::inside(vec![end], "1 mm")));
    ok(&doc, f);
    resolved_exact(&doc, f);
    let s = brep(&doc, b);
    valid(&s);
    let want = v0 - std::f64::consts::PI * (r - 1.0).powi(2) * (h - 1.0);
    println!(
        "dw2 shell on cylinder_ap203 (r {r}, h {h}): {v0} -> {} (want {want})",
        volume(&s)
    );
    assert_rel(volume(&s), want, 1e-6);
}

#[test]
fn dw2_sketch_on_a_face_of_an_imported_step_part() {
    let Some((mut doc, imp, b)) = imported_box() else {
        return;
    };
    let top = top_face(&doc, b);
    let c = top.fingerprint.as_ref().unwrap().centroid;
    // The planar-face frame of a +Z face is world X / Y (S03 `face_frame`), so a 4 × 4 mm
    // square around the face centroid.
    let mut sk = SketchFeature::new(PlaneInput::Ref(EntityRef::Topo(top)));
    sk.edit_sketch(|s| {
        build::rectangle_2pt(
            s,
            Point2::new(c.x - 2.0, c.y - 2.0),
            Point2::new(c.x + 2.0, c.y + 2.0),
        )
    })
    .unwrap();
    let s = add(&mut doc, FeatureBox::new(sk));
    ok(&doc, s);
    resolved_exact(&doc, s);
    let boss = Extrude::distance(
        profiles(&doc, s),
        "5 mm",
        OpTarget {
            op: BodyOp::Join,
            participants: vec![b],
        },
    );
    let e = add(&mut doc, FeatureBox::new(boss));
    ok(&doc, e);
    let shape = brep(&doc, b);
    valid(&shape);
    assert_eq!(shape.solids().len(), 1);
    assert_rel(volume(&shape), 6000.0 + 80.0, 1e-9);
    let top_z = |doc: &Document| brep(doc, b).bbox().max.z;
    assert!((top_z(&doc) - (c.z + 5.0)).abs() < 1e-6);
    println!("dw2 sketch on face: boss on z = {}", c.z);

    // Moving the part along the face normal: the sketch and the boss follow the face.
    move_import(
        &mut doc,
        imp,
        Transform::from_translation(Vec3::new(0.0, 0.0, 15.0)),
    );
    ok(&doc, s);
    ok(&doc, e);
    resolved_exact(&doc, s);
    assert_rel(volume(&brep(&doc, b)), 6080.0, 1e-9);
    assert!((top_z(&doc) - (c.z + 20.0)).abs() < 1e-6);
    let fp = top_face(&doc, b).fingerprint.unwrap();
    let boss_top = Point3::new(c.x, c.y, c.z + 20.0);
    assert!(
        (fp.centroid - boss_top).length() < 1e-6,
        "{:?}",
        fp.centroid
    );
}

// ---------------------------------------------------------------- Done-when 3

/// The stored data of `io.import_brep` keeps its v1 format: the same fields, no naming in
/// `design.json` (names live only in the evaluated output and its cache), and the feature
/// declares output revision 1 so outputs cached unnamed by older builds are computed again.
#[test]
fn dw3_stored_import_data_is_unchanged_and_old_cached_outputs_recompute() {
    let Some((doc, imp, b)) = imported_box() else {
        return;
    };
    let (_, node) = doc.design().timeline().node(imp).unwrap();
    assert_eq!(
        (node.feature.kind(), node.feature.version()),
        ("io.import_brep", 1)
    );
    let json = node.feature.to_json().unwrap();
    let mut keys: Vec<&str> = json
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    keys.sort_unstable();
    assert_eq!(keys, ["bodies", "placement", "source"]);
    let back: ImportBrepFeature = serde_json::from_value(json).unwrap();
    assert_eq!(
        Some(&back),
        node.feature.downcast_ref::<ImportBrepFeature>()
    );
    assert_eq!(IMPORT_BREP_OUTPUT_REVISION, 1);
    assert_eq!(node.feature.output_revision(), IMPORT_BREP_OUTPUT_REVISION);

    // A document written as IO-06 wrote it (the same `design.json`), opened compact: the
    // import computes and its body is named, so the faces can be picked at once.
    let file = tmp("io06-style.amg");
    save(&file, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let back = reopen(&file);
    assert!(back.last_run().unwrap().computed.contains(&imp));
    let naming = back.evaluated().body(b).unwrap().naming.clone().unwrap();
    assert_eq!(naming.faces.len(), 6);
    assert_eq!(naming.edges.len(), 12);
    assert_eq!(naming.vertices.len(), 8);
    assert!(topo_ref_at(&**back.evaluated(), default_kernel(), b, TopoKind::Face, 5).is_some());
}

// ---------------------------------------------------------------- Done-when 4

/// Importing `path` (read + plan + apply + first recompute) and naming its bodies alone (best
/// of 5): (import, naming, faces).
fn import_and_naming_time(path: &Path) -> (Duration, Duration, u32) {
    let t0 = Instant::now();
    let (doc, features, bodies) = import(path, true);
    let t_import = t0.elapsed();
    let shapes: Vec<_> = bodies.iter().map(|b| brep(&doc, *b)).collect();
    let faces = shapes.iter().map(|s| s.count(SubKind::Face)).sum();
    let naming = (0..5)
        .map(|_| {
            let t = Instant::now();
            for s in &shapes {
                std::hint::black_box(BodyNaming::for_import(features[0], s).unwrap());
            }
            t.elapsed()
        })
        .min()
        .unwrap();
    (t_import, naming, faces)
}

#[test]
fn dw4_naming_adds_at_most_5_percent_to_importing_the_largest_corpus_step_file() {
    let Some(path) = fixture("plate_with_holes") else {
        return;
    };
    // Warm up OCCT and the allocator once, then take the best of three imports.
    let _ = import_and_naming_time(&path);
    let (t_import, t_naming, faces) = (0..3)
        .map(|_| import_and_naming_time(&path))
        .min_by_key(|r| r.0)
        .unwrap();
    let without = t_import.saturating_sub(t_naming);
    let growth = t_naming.as_secs_f64() / without.as_secs_f64();
    println!(
        "dw4 plate_with_holes.step ({faces} faces, {} bytes): import {t_import:?} with naming, \
         naming {t_naming:?}, growth {:.2} %",
        std::fs::metadata(&path).unwrap().len(),
        growth * 100.0
    );
    assert!(growth <= 0.05, "naming adds {:.2} %", growth * 100.0);

    // The largest external STEP files, when present (owner corpus; reported, not gated).
    for rel in [
        "io/step/nist-mbe-pmi/nist_ftc_09_asme1_ap242-e1.stp",
        "io/step/nist-mbe-pmi/nist_stc_09_asme1_ap242-e3.stp",
    ] {
        let Some(p) = amg_testkit::external_testdata(rel) else {
            continue;
        };
        let (t_import, t_naming, faces) = import_and_naming_time(&p);
        let without = t_import.saturating_sub(t_naming);
        println!(
            "dw4 {rel} ({faces} faces): import {t_import:?}, naming {t_naming:?}, growth {:.2} %",
            100.0 * t_naming.as_secs_f64() / without.as_secs_f64()
        );
    }
}
