//! FRM-16 tests: Form features in a real `Document`, undo/redo, `design.json` and `.amg`
//! round trips, mesh conversion against the exact limit surface, the export mesh cache.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "tests")]

use std::collections::HashMap;
use std::io::Read as _;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Instant;

use amg_core::{Point3, Tolerance, Vec3};
use amg_doc::{
    BodyGeom, BodyId, Command, CreatedId, Document, FeatureBox, FeatureId, Health, SaveOptions,
    load, save,
};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::{AnalyzeOpts, IndexedMesh, analyze};
use amg_subd::{CageBuilder, SHARPNESS_INFINITE, SubdCage, SubdMesh, SubdOptions, VertId};

use super::*;
use crate::mesh::OutputMode;

// ----------------------------------------------------------------- reference cage C1

/// Box surface with `n × n` quads per side (same construction as `amg-subd`'s test cages).
fn lattice_box(n: u32) -> (Vec<[u32; 3]>, Vec<Vec<u32>>) {
    let mut index: HashMap<[u32; 3], u32> = HashMap::new();
    let mut lat = Vec::new();
    let mut faces = Vec::new();
    for a in 0..3 {
        for side in [0, n] {
            let (u, w) = if side == n {
                ((a + 1) % 3, (a + 2) % 3)
            } else {
                ((a + 2) % 3, (a + 1) % 3)
            };
            for p in 0..n {
                for r in 0..n {
                    let mut f = Vec::with_capacity(4);
                    for (du, dw) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
                        let mut c = [0u32; 3];
                        c[a] = side;
                        c[u] = p + du;
                        c[w] = r + dw;
                        let id = *index.entry(c).or_insert_with(|| {
                            lat.push(c);
                            (lat.len() - 1) as u32
                        });
                        f.push(id);
                    }
                    faces.push(f);
                }
            }
        }
    }
    (lat, faces)
}

/// S09 reference cage C1: 6×6×6 box form (60 mm cube, 216 faces) with 8 infinitely sharp
/// edges along two cube edges.
fn c1() -> SubdCage {
    let n = 6;
    let (lat, faces) = lattice_box(n);
    let mut b = CageBuilder::new(SubdOptions::default());
    for c in &lat {
        b.vertex(Point3::new(
            10.0 * f64::from(c[0]),
            10.0 * f64::from(c[1]),
            10.0 * f64::from(c[2]),
        ));
    }
    for f in &faces {
        let ids: Vec<VertId> = f.iter().map(|&i| VertId(i)).collect();
        b.face(&ids).unwrap();
    }
    let at = |c: [u32; 3]| VertId(lat.iter().position(|&l| l == c).unwrap() as u32);
    for i in 0..n {
        b.crease(at([i, 0, 0]), at([i + 1, 0, 0]), SHARPNESS_INFINITE)
            .unwrap();
    }
    for k in 0..2 {
        b.crease(at([0, 0, k]), at([0, 0, k + 1]), SHARPNESS_INFINITE)
            .unwrap();
    }
    b.finish(&Tolerance::DEFAULT).unwrap()
}

/// Deterministic pseudo-random numbers in [0, 1).
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// `cage` with vertex `k` (in id order, cycling) moved by a small offset: a cage edit.
fn edited(cage: &SubdCage, k: usize) -> SubdCage {
    let v = cage.vertices().nth((k * 37) % cage.vertex_count()).unwrap();
    let d = Vec3::new(0.5 + k as f64 * 0.1, -0.25, 0.75);
    cage.with_positions(&[(v, cage.position(v) + d)]).unwrap()
}

// ----------------------------------------------------------------- document fixture

struct Fixture {
    doc: Document,
    jobs: JobSystem,
}

impl Fixture {
    fn new() -> Fixture {
        link();
        crate::mesh::link();
        Fixture {
            doc: Document::new("form"),
            jobs: JobSystem::new(JobSystemConfig::default()).unwrap(),
        }
    }

    fn add<F: amg_doc::Feature>(&mut self, f: F) -> FeatureId {
        let root = self.doc.design().root();
        let out = self
            .doc
            .apply(Command::AddFeature {
                at: None,
                feature: FeatureBox::new(f),
                context: root,
                name: None,
            })
            .unwrap();
        match out.created[0] {
            CreatedId::Feature(id) => id,
            ref other => panic!("{other:?}"),
        }
    }

    fn edit<F: amg_doc::Feature>(&mut self, id: FeatureId, f: F) {
        self.doc
            .apply(Command::EditFeature {
                id,
                feature: FeatureBox::new(f),
            })
            .unwrap();
    }

    fn recompute(&mut self) {
        self.doc.recompute_blocking(&self.jobs).unwrap();
    }

    fn geom(&self, id: BodyId) -> Option<BodyGeom> {
        self.doc.evaluated().body(id).map(|b| b.geom.clone())
    }

    fn cage_hash(&self, id: BodyId) -> Option<[u8; 32]> {
        match self.geom(id)? {
            BodyGeom::Form(m) => Some(m.content_hash()),
            other => panic!("not a form: {other:?}"),
        }
    }

    fn mesh(&self, id: BodyId) -> Arc<IndexedMesh> {
        match self.geom(id) {
            Some(BodyGeom::Mesh(m)) => m,
            other => panic!("not a mesh: {other:?}"),
        }
    }

    fn health(&self, id: FeatureId) -> Health {
        self.doc.evaluated().node(id).unwrap().health.clone()
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

struct TempFile(PathBuf);

impl TempFile {
    fn new() -> TempFile {
        static N: AtomicU32 = AtomicU32::new(0);
        TempFile(std::env::temp_dir().join(format!(
            "amg-features-frm16-{}-{}.amg",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        )))
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
        let _ = std::fs::remove_file(self.0.with_extension("amg.bak"));
    }
}

fn design_json(path: &PathBuf) -> Vec<u8> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut e = zip.by_name("design.json").unwrap();
    let mut out = Vec::new();
    e.read_to_end(&mut out).unwrap();
    out
}

// ----------------------------------------------------------------- Done-when 1

/// Done-when 1: `form.create` with C1 is undoable (undo/redo restore the exact cage hash),
/// round-trips through `design.json` bit-exactly and survives `.amg` save/load with an equal
/// cage hash.
#[test]
fn form_create_undo_redo_design_json_and_amg_round_trip() {
    let mut fx = Fixture::new();
    let cage = c1();
    let h0 = cage.content_hash();
    let f = fx.add(FormFeature::new(cage.clone()));
    fx.recompute();
    assert_eq!(fx.health(f), Health::Ok);
    assert_eq!(fx.cage_hash(body(f)), Some(h0));

    // Undo the creation: no body; redo: the exact cage again.
    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.geom(body(f)).map(|_| ()), None, "undo removes the form");
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.cage_hash(body(f)), Some(h0), "redo: exact hash");

    // An edit, undone and redone.
    let e1 = edited(&cage, 1);
    let h1 = e1.content_hash();
    assert_ne!(h1, h0);
    fx.edit(f, FormFeature::new(e1));
    fx.recompute();
    assert_eq!(fx.cage_hash(body(f)), Some(h1));
    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.cage_hash(body(f)), Some(h0), "undo: exact hash");
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.cage_hash(body(f)), Some(h1), "redo: exact hash");

    // design.json holds the cage as base64 `AMGS`.
    let json = fx
        .doc
        .design()
        .timeline()
        .node(f)
        .unwrap()
        .1
        .feature
        .to_json()
        .unwrap();
    let b64 = json["cage"].as_str().unwrap();
    assert_eq!(b64, amg_subd::serde_b64::encode(&edited(&cage, 1)));
    let back: FormFeature = serde_json::from_value(json.clone()).unwrap();
    assert_eq!(back.cage.content_hash(), h1);
    assert_eq!(serde_json::to_value(&back).unwrap(), json, "bit-exact JSON");

    // .amg save / load: equal cage hash, identical design.json and archive on re-save.
    let a = TempFile::new();
    save(&a.0, &fx.doc.snapshot(), &SaveOptions::default()).unwrap();
    let text = String::from_utf8(design_json(&a.0)).unwrap();
    assert!(text.contains(b64), "the base64 cage is in design.json");
    let loaded = load(&a.0).unwrap();
    let b = TempFile::new();
    save(
        &b.0,
        &Arc::new(loaded.design.clone()),
        &SaveOptions::default(),
    )
    .unwrap();
    assert_eq!(
        design_json(&a.0),
        design_json(&b.0),
        "design.json bit-exact"
    );
    assert_eq!(std::fs::read(&a.0).unwrap(), std::fs::read(&b.0).unwrap());
    let mut doc = loaded.into_document();
    doc.recompute_blocking(&fx.jobs).unwrap();
    match &doc.evaluated().body(body(f)).unwrap().geom {
        BodyGeom::Form(m) => assert_eq!(m.content_hash(), h1, "equal cage hash after load"),
        other => panic!("{other:?}"),
    }
}

// ----------------------------------------------------------------- Done-when 2

/// Done-when 2: ten successive cage edits give ten undo steps, each restoring the previous
/// hash (and redo replays them).
#[test]
fn ten_cage_edits_are_ten_undo_steps() {
    let mut fx = Fixture::new();
    let mut cage = c1();
    let f = fx.add(FormFeature::new(cage.clone()));
    fx.recompute();
    let mut hashes = vec![cage.content_hash()];
    for k in 0..10 {
        cage = edited(&cage, k);
        fx.edit(f, FormFeature::new(cage.clone()));
        fx.recompute();
        hashes.push(cage.content_hash());
        assert_eq!(fx.cage_hash(body(f)), Some(*hashes.last().unwrap()));
    }
    let unique: std::collections::BTreeSet<_> = hashes.iter().collect();
    assert_eq!(unique.len(), 11, "every edit changes the cage");
    for k in (0..10).rev() {
        assert!(fx.doc.undo(), "undo step {k}");
        fx.recompute();
        assert_eq!(
            fx.cage_hash(body(f)),
            Some(hashes[k]),
            "after undo to edit {k}"
        );
    }
    // The next undo removes the form itself.
    assert!(fx.doc.undo());
    fx.recompute();
    assert!(fx.geom(body(f)).is_none());
    for (k, h) in hashes.iter().enumerate() {
        assert!(fx.doc.redo(), "redo step {k}");
        fx.recompute();
        assert_eq!(fx.cage_hash(body(f)), Some(*h), "after redo to edit {k}");
    }
    assert!(!fx.doc.redo());
}

// ----------------------------------------------------------------- Done-when 3

/// Done-when 3: `form.convert` (Mesh, chord 0.01 mm) on closed C1 gives a closed, oriented,
/// manifold mesh (MESH-02 report clean) whose max distance to the limit surface (FRM-15
/// `closest_point` on 10 k samples) is ≤ 0.01 mm.
#[test]
fn form_convert_to_mesh_is_watertight_and_within_chord_tolerance() {
    let mut fx = Fixture::new();
    let cage = c1();
    let f = fx.add(FormFeature::new(cage.clone()));
    let c = fx.add(FormConvertFeature::mesh(body(f), 0.01));
    fx.recompute();
    assert_eq!(fx.health(c), Health::Ok);
    let mesh = fx.mesh(body(f));

    let report = analyze(&mesh, &AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert!(report.is_closed, "closed");
    assert!(report.is_oriented, "oriented");
    assert!(report.is_manifold, "manifold");
    assert!(report.is_watertight() && !report.is_inverted);
    assert_eq!(report.shells.len(), 1);
    assert!(report.non_manifold_edges.is_empty() && report.non_manifold_vertices.is_empty());
    assert_eq!(report.orientation_conflicts, 0);
    assert_eq!(report.boundary_edges, 0);
    assert!(report.degenerate_faces.is_empty(), "degenerate faces");
    assert!(report.duplicate_faces.is_empty(), "duplicate faces");
    assert_eq!(report.unreferenced_vertices, 0);
    assert!(report.volume.unwrap() > 0.0);

    // 10 000 random points on the triangles, distance to the exact limit surface.
    let sm = SubdMesh::new(Arc::new(cage));
    let pt = sm.patches();
    let mut rng = Lcg(0x5EED_F016);
    let mut worst = 0.0f64;
    for _ in 0..10_000 {
        let t = ((rng.next() * mesh.tris.len() as f64) as usize).min(mesh.tris.len() - 1);
        let [a, b, c] = mesh.tris[t].map(|i| mesh.positions[i as usize]);
        let (mut r1, mut r2) = (rng.next(), rng.next());
        if r1 + r2 > 1.0 {
            r1 = 1.0 - r1;
            r2 = 1.0 - r2;
        }
        let p = a + (b - a) * r1 + (c - a) * r2;
        let cp = pt.closest_point(p, 1.0).expect("near the surface");
        worst = worst.max(cp.distance);
    }
    eprintln!(
        "C1 form.convert 0.01 mm: {} triangles, max sampled distance {worst:.3e} mm, estimate {:.3e} mm",
        mesh.face_count(),
        (0..=6u8)
            .map(|l| sm.chord_error(l))
            .find(|&e| e <= 0.01)
            .unwrap_or(f64::NAN)
    );
    assert!(worst <= 0.01, "max distance {worst:e} mm");
    // One face group per root cage face (group ids are the FaceIds).
    for face in sm.cage().faces() {
        assert!(
            mesh.groups
                .faces_of(amg_mesh::FaceGroupId(face.0))
                .next()
                .is_some()
        );
    }
}

#[test]
fn convert_new_body_keeps_the_form_and_bad_inputs_fail() {
    let mut fx = Fixture::new();
    let cage = c1();
    let f = fx.add(FormFeature::new(cage.clone()));
    let mut conv = FormConvertFeature::mesh(body(f), 0.1);
    conv.output = OutputMode::NewBody;
    let c = fx.add(conv);
    // NewBody keeps the form, so it can also be converted to a B-rep (FRM-06): a solid with
    // an OCCT backend, a kernel error without one.
    let brep = fx.add(FormConvertFeature {
        body: body(f),
        target: ConvertTarget::Brep(amg_subd::convert::BrepOpts::default()),
        output: OutputMode::NewBody,
    });
    fx.recompute();
    assert_eq!(fx.health(c), Health::Ok);
    assert_eq!(
        fx.cage_hash(body(f)),
        Some(cage.content_hash()),
        "form kept"
    );
    assert!(fx.mesh(body(c)).face_count() > 0);
    if amg_brep::kernel_version().starts_with("occt-none") {
        assert!(
            matches!(fx.health(brep), Health::Error(_)),
            "{:?}",
            fx.health(brep)
        );
    } else {
        assert_eq!(fx.health(brep), Health::Ok);
        assert!(matches!(fx.geom(body(brep)), Some(BodyGeom::Solid(_))));
    }
    // Converting the mesh body (not a form) fails with NotAForm.
    let again = fx.add(FormConvertFeature::mesh(body(c), 0.1));
    fx.recompute();
    match fx.health(again) {
        Health::Error(d) => assert!(d.message.contains("not a Form body"), "{}", d.message),
        other => panic!("{other:?}"),
    }
    // Invalid tolerance is refused before compute.
    let bad = FormConvertFeature::mesh(body(f), 0.0);
    assert!(amg_doc::Feature::validate(&bad).is_err());
    let nan = FormConvertFeature::mesh(body(f), f64::NAN);
    assert!(amg_doc::Feature::validate(&nan).is_err());
    let bad_sew = FormConvertFeature::brep(
        body(f),
        amg_subd::convert::BrepOpts {
            sew_tol: 0.0,
            ..Default::default()
        },
    );
    assert!(amg_doc::Feature::validate(&bad_sew).is_err());
}

#[test]
fn form_create_can_replace_an_existing_form_body() {
    let mut fx = Fixture::new();
    let cage = c1();
    let f = fx.add(FormFeature::new(cage.clone()));
    let e = edited(&cage, 3);
    let g = fx.add(FormFeature {
        cage: Arc::new(e.clone()),
        replaces: Some(body(f)),
    });
    fx.recompute();
    assert_eq!(fx.health(g), Health::Ok);
    assert_eq!(fx.cage_hash(body(f)), Some(e.content_hash()));
    assert!(fx.geom(body(g)).is_none(), "no new body");
}

#[test]
fn feature_json_shapes() {
    let t = ConvertTarget::Mesh { chord_tol: 0.01 };
    assert_eq!(
        serde_json::to_string(&t).unwrap(),
        r#"{"Mesh":{"chord_tol":0.01}}"#
    );
    assert_eq!(ConvertTarget::default(), t);
    let b = ConvertTarget::Brep(amg_subd::convert::BrepOpts::default());
    let back: ConvertTarget = serde_json::from_str(&serde_json::to_string(&b).unwrap()).unwrap();
    assert_eq!(back, b);
    // Unknown fields are refused; a damaged cage is a serde error.
    let mut json = serde_json::to_value(FormFeature::new(c1())).unwrap();
    json["extra"] = serde_json::json!(1);
    assert!(serde_json::from_value::<FormFeature>(json.clone()).is_err());
    json.as_object_mut().unwrap().remove("extra");
    json["cage"] = serde_json::json!("QU1HUw==");
    assert!(serde_json::from_value::<FormFeature>(json).is_err());
}

// ----------------------------------------------------------------- recompute scope

/// S09 performance target: after a form edit only the form node and its dependents recompute.
#[test]
fn a_form_edit_recomputes_only_the_form_and_its_dependents() {
    let mut fx = Fixture::new();
    let a = c1();
    let fa = fx.add(FormFeature::new(a.clone()));
    let ca = fx.add(FormConvertFeature::mesh(body(fa), 0.1));
    let fb = fx.add(FormFeature::new(edited(&a, 5)));
    let cb = fx.add(FormConvertFeature::mesh(body(fb), 0.1));
    fx.recompute();
    assert_eq!(
        fx.doc.last_run().unwrap().computed,
        vec![fa, ca, fb, cb],
        "first run computes everything"
    );
    fx.edit(fa, FormFeature::new(edited(&a, 7)));
    fx.recompute();
    assert_eq!(fx.doc.last_run().unwrap().computed, vec![fa, ca]);
    assert_eq!(fx.doc.last_run().unwrap().cached, vec![fb, cb]);
}

// ----------------------------------------------------------------- Done-when 4

/// Done-when 4: a second `mesh_for_export` call with the same inputs returns the same `Arc`
/// in < 1 ms (debug build; a cache lookup plus the memoised cage hash).
#[test]
fn timing_mesh_for_export_second_call_is_the_same_arc() {
    let m = SubdMesh::new(Arc::new(edited(&c1(), 11)));
    let ctx = JobCtx::detached();
    let first = mesh_for_export(&m, 0.05, &ctx).unwrap();
    let t = Instant::now();
    let second = mesh_for_export(&m, 0.05, &ctx).unwrap();
    let dt = t.elapsed();
    assert!(Arc::ptr_eq(&first, &second), "same Arc");
    eprintln!("second mesh_for_export call: {dt:?}");
    assert!(dt.as_secs_f64() < 1e-3, "{dt:?}");
    // A fresh SubdMesh of the same cage hits too (keyed by the cage hash) ...
    let other = SubdMesh::new(Arc::new(edited(&c1(), 11)));
    let t = Instant::now();
    let third = mesh_for_export(&other, 0.05, &ctx).unwrap();
    let dt3 = t.elapsed();
    assert!(Arc::ptr_eq(&first, &third));
    eprintln!("first call on an equal cage (hash computed): {dt3:?}");
    // ... and another tolerance does not.
    let coarse = mesh_for_export(&m, 0.2, &ctx).unwrap();
    assert!(!Arc::ptr_eq(&first, &coarse));
    assert!(coarse.face_count() < first.face_count());
}

#[test]
fn mesh_for_export_is_cancellable_and_stores_nothing_when_cancelled() {
    let m = SubdMesh::new(Arc::new(edited(&c1(), 13)));
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    assert!(mesh_for_export(&m, 0.02, &JobCtx::with_token(token)).is_err());
    // Not cached: the next call meshes (a new allocation equal to a direct mesh).
    let ok = mesh_for_export(&m, 0.02, &JobCtx::detached()).unwrap();
    assert_eq!(
        ok.content_hash(),
        m.to_mesh_tol(0.02, &JobCtx::detached())
            .unwrap()
            .content_hash()
    );
}

// ----------------------------------------------------------------- B-rep naming (FRM-06)

/// S09 FRM-06 Done-when 5: a fillet on a converted edge keeps its reference after a form edit
/// elsewhere (the B-rep faces are named from the cage faces, `FormFace#<face tag>`).
#[cfg(feature = "occt")]
mod brep_naming {
    use amg_brep::{BrepKernel, SubKind};
    use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
    use amg_doc::{EntityRef, MatchQuality, TopoKind, TopoRef};

    use super::*;
    use crate::solid::fillet::Fillet;
    use amg_subd::convert::BrepOpts;

    /// A 30 mm box form, 3 × 3 quads per side, all 12 cube edges infinitely sharp.
    fn creased_box() -> SubdCage {
        creased_box_of(3)
    }

    /// As [`creased_box`], `n × n` quads of 10 mm per side.
    fn creased_box_of(n: u32) -> SubdCage {
        let (lat, faces) = lattice_box(n);
        let mut b = CageBuilder::new(SubdOptions::default());
        for c in &lat {
            b.vertex(Point3::new(
                10.0 * f64::from(c[0]),
                10.0 * f64::from(c[1]),
                10.0 * f64::from(c[2]),
            ));
        }
        for f in &faces {
            let ids: Vec<VertId> = f.iter().map(|&i| VertId(i)).collect();
            b.face(&ids).unwrap();
        }
        // An edge is on a cube edge when both ends lie on the same two box sides.
        let on_cube_edge = |a: [u32; 3], c: [u32; 3]| {
            (0..3)
                .filter(|&k| a[k] == c[k] && (a[k] == 0 || a[k] == n))
                .count()
                >= 2
        };
        let mut done = std::collections::HashSet::new();
        for f in &faces {
            for i in 0..4 {
                let (p, q) = (f[i], f[(i + 1) % 4]);
                if on_cube_edge(lat[p as usize], lat[q as usize])
                    && done.insert((p.min(q), p.max(q)))
                {
                    b.crease(VertId(p), VertId(q), SHARPNESS_INFINITE).unwrap();
                }
            }
        }
        b.finish(&Tolerance::DEFAULT).unwrap()
    }

    /// The edge of `body` whose centroid is nearest `near`, as a picked reference.
    fn pick_edge(fx: &Fixture, body: BodyId, near: [f64; 3]) -> TopoRef {
        let ev: &amg_doc::Evaluated = fx.doc.evaluated();
        let geom = KernelGeom::new(ev, default_kernel());
        let near = Point3::from_array(near);
        let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, body, TopoKind::Edge)
            .into_iter()
            .map(|(i, fp)| ((fp.centroid - near).length(), i))
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(found[1].0 - found[0].0 > 1e-6, "tied pick near {near:?}");
        let mut r = topo_ref_at(ev, default_kernel(), body, TopoKind::Edge, found[0].1).unwrap();
        r.key = 1;
        r
    }

    fn shape(fx: &Fixture, b: BodyId) -> amg_brep::Shape {
        match fx.geom(b) {
            Some(BodyGeom::Solid(s)) => s.brep().expect("a B-rep").clone(),
            other => panic!("not a solid: {other:?}"),
        }
    }

    /// The fillet's first reference: match quality and the current reference.
    fn resolution(fx: &Fixture, f: FeatureId) -> (MatchQuality, TopoRef) {
        let node = fx.doc.evaluated().node(f).unwrap();
        let rec = &node.resolutions[0];
        let q = rec.result.as_ref().expect("resolved")[0].quality;
        let Some(EntityRef::Topo(t)) = rec.current.first() else {
            panic!("{rec:?}");
        };
        (q, t.clone())
    }

    #[test]
    fn subd_to_brep_fillet_keeps_its_edge_after_a_form_edit() {
        let mut fx = Fixture::new();
        crate::solid::link();
        let cage = creased_box();
        let f = fx.add(FormFeature::new(cage.clone()));
        let conv = fx.add(FormConvertFeature::brep(body(f), BrepOpts::default()));
        fx.recompute();
        assert_eq!(fx.health(conv), Health::Ok);
        let converted = shape(&fx, body(f));
        assert_eq!(converted.count(SubKind::Face), 54);
        // The middle piece of the top front cube edge (y = 0, z = 30).
        let e = pick_edge(&fx, body(f), [15.0, 0.0, 30.0]);
        assert!(
            format!("{:?}", e.name).contains(FORM_FACE_ROLE),
            "{:?}",
            e.name
        );
        let fil = fx.add(Fillet::constant(vec![e.clone()], "2 mm"));
        fx.recompute();
        assert_eq!(fx.health(fil), Health::Ok);
        let before = shape(&fx, body(f));
        let (q, _) = resolution(&fx, fil);
        assert_eq!(q, MatchQuality::Exact);

        // Edit the form far from that edge: pull the bottom face's inner vertices down.
        let moved: Vec<_> = cage
            .vertices()
            .filter(|&v| {
                let p = cage.position(v);
                p.z.abs() < 1e-9 && p.x > 1.0 && p.x < 29.0 && p.y > 1.0 && p.y < 29.0
            })
            .map(|v| (v, cage.position(v) - Vec3::new(0.0, 0.0, 6.0)))
            .collect();
        assert_eq!(moved.len(), 4);
        fx.edit(f, FormFeature::new(cage.with_positions(&moved).unwrap()));
        fx.recompute();
        assert_eq!(fx.health(conv), Health::Ok);
        assert_eq!(
            fx.health(fil),
            Health::Ok,
            "the fillet still finds its edge"
        );
        let (q, now) = resolution(&fx, fil);
        assert_eq!(q, MatchQuality::Exact, "resolved by name, not by geometry");
        assert_eq!(now.name, e.name, "the same name");
        let after = shape(&fx, body(f));
        let k = default_kernel();
        let (v0, v1) = (
            k.mass_props(&before).unwrap().volume,
            k.mass_props(&after).unwrap().volume,
        );
        eprintln!("fillet volume before {v0}, after the edit {v1}");
        assert!(v1 > v0, "the bottom moved down: more volume");
        assert_eq!(
            before.count(SubKind::Face),
            after.count(SubKind::Face),
            "the same fillet topology"
        );
        golden("subd_to_brep_fillet_after_edit", &after);
    }

    fn packed() -> BrepOpts {
        BrepOpts {
            packed: true,
            ..BrepOpts::default()
        }
    }

    fn volume(s: &amg_brep::Shape) -> f64 {
        default_kernel().mass_props(s).unwrap().volume
    }

    /// `cage` with every side bulged and its cube edges curved.
    fn bulged(cage: &SubdCage, size: f64) -> SubdCage {
        let c = Point3::splat(0.5 * size);
        let moved: Vec<_> = cage
            .vertices()
            .map(|v| {
                let d = cage.position(v) - c;
                let r = (d.length() / size).powi(2);
                (v, c + d * (1.25 - 0.35 * r))
            })
            .collect();
        cage.with_positions(&moved).unwrap()
    }

    /// A fillet on the edge nearest `near` of the converted `cage`: the volume it removed, the
    /// solid and the fillet's health, or why it failed.
    fn try_fillet(
        cage: &SubdCage,
        o: BrepOpts,
        near: [f64; 3],
        radius: &str,
    ) -> Result<(f64, amg_brep::Shape, Health), String> {
        let mut fx = Fixture::new();
        crate::solid::link();
        let f = fx.add(FormFeature::new(cage.clone()));
        fx.add(FormConvertFeature::brep(body(f), o));
        fx.recompute();
        let before = volume(&shape(&fx, body(f)));
        let e = pick_edge(&fx, body(f), near);
        let fil = fx.add(Fillet::constant(vec![e], radius));
        fx.recompute();
        match fx.health(fil) {
            Health::Error(d) => Err(d.message),
            h => {
                let s = shape(&fx, body(f));
                let check = default_kernel().check(&s, &amg_brep::CheckOpts::default());
                assert!(check.valid, "{check:?}");
                Ok((before - volume(&s), s, h))
            }
        }
    }

    /// FRM-11 Done-when 4: a 3 mm fillet (and larger ones) along a box-form edge works on the
    /// packed solid, in one kernel call. The unpacked solid is tried too; where it works, both
    /// remove the same volume (the table in the S09 refinement log has its outcomes).
    #[test]
    fn packed_fillet_along_a_box_form_edge() {
        let cases = [
            ("box 3", creased_box(), [15.0, 0.0, 30.0]),
            ("box 6", creased_box_of(6), [29.0, 0.0, 60.0]),
            (
                "bulged 6",
                bulged(&creased_box_of(6), 60.0),
                [29.0, -2.2, 62.2],
            ),
        ];
        for (name, cage, near) in &cases {
            for radius in ["3 mm", "8 mm", "12 mm"] {
                let pack = try_fillet(cage, packed(), *near, radius);
                let (v, s, h) = pack.unwrap_or_else(|e| panic!("{name} {radius} packed: {e}"));
                assert_eq!(h, Health::Ok, "{name} {radius}: the direct fillet");
                assert_eq!(s.count(SubKind::Face), 7, "{name} {radius}");
                match try_fillet(cage, BrepOpts::default(), *near, radius) {
                    Ok((v1, s1, h1)) => {
                        eprintln!(
                            "{name} {radius}: packed {v} mm3; unpacked {v1} mm3, {} faces, {h1:?}",
                            s1.count(SubKind::Face)
                        );
                        assert!((v - v1).abs() <= 1e-4 * v, "{name} {radius}: {v} vs {v1}");
                    }
                    Err(e) => eprintln!("{name} {radius}: packed {v} mm3; unpacked fails: {e}"),
                }
                if (*name, radius) == ("bulged 6", "3 mm") {
                    golden("subd_packed_fillet", &s);
                }
            }
        }
    }

    /// The warnings of a feature.
    fn warnings(h: &Health) -> Vec<String> {
        match h {
            Health::Ok => Vec::new(),
            Health::Warning(d) => d.iter().map(|d| d.message.clone()).collect(),
            other => panic!("{other:?}"),
        }
    }

    /// A 3 mm fillet on the top edge at y = 30 of the converted `from`, then the form edited to
    /// `to`: the fillet's health and the match of its edge (`None` when it is lost).
    fn fillet_after_edit(
        from: &SubdCage,
        to: &SubdCage,
        o: BrepOpts,
    ) -> (Health, Option<MatchQuality>) {
        let mut fx = Fixture::new();
        crate::solid::link();
        let f = fx.add(FormFeature::new(from.clone()));
        let conv = fx.add(FormConvertFeature::brep(body(f), o));
        fx.recompute();
        let merged = warnings(&fx.health(conv));
        assert_eq!(merged.len(), usize::from(o.packed), "{merged:?}");
        assert!(merged.iter().all(|w| w.contains("merged")), "{merged:?}");
        let e = pick_edge(&fx, body(f), [15.0, 30.0, 30.0]);
        assert!(format!("{:?}", e.name).contains(FORM_FACE_ROLE));
        let fil = fx.add(Fillet::constant(vec![e], "3 mm"));
        fx.recompute();
        assert_eq!(fx.health(fil), Health::Ok);
        fx.edit(f, FormFeature::new(to.clone()));
        fx.recompute();
        let record = &fx.doc.evaluated().node(fil).unwrap().resolutions[0];
        let quality = record.result.as_ref().ok().map(|r| r[0].quality);
        (fx.health(fil), quality)
    }

    /// Names of packed faces (note §7.6). Moving vertices keeps them. A crease that regroups the
    /// cage faces can change them: the edge is found by its shape when its old name is gone, and
    /// the fillet fails when the name now belongs to another face. The unpacked conversion keeps
    /// the reference in every case.
    #[test]
    fn packed_names_survive_moves_but_not_every_topology_edit() {
        let plain = creased_box();
        let moved: Vec<_> = plain
            .vertices()
            .filter(|&v| plain.position(v).z.abs() < 1e-9)
            .map(|v| (v, plain.position(v) - Vec3::new(0.0, 0.0, 6.0)))
            .collect();
        let moved = plain.with_positions(&moved).unwrap();
        // A crease across the top at y = 20: the filleted edge's side of it gets a new lowest
        // face, the other side keeps the name.
        let across: Vec<_> = plain
            .edges()
            .filter(|&e| {
                plain.edge_vertices(e).iter().all(|&v| {
                    let p = plain.position(v);
                    (p.z - 30.0).abs() < 1e-9 && (p.y - 20.0).abs() < 1e-9
                })
            })
            .collect();
        assert_eq!(across.len(), 3);
        let creased = plain
            .with_edge_sharpness(&across, SHARPNESS_INFINITE)
            .unwrap();
        for (from, to) in [(&plain, &moved), (&plain, &creased), (&creased, &plain)] {
            let (h, q) = fillet_after_edit(from, to, BrepOpts::default());
            assert_eq!((h, q), (Health::Ok, Some(MatchQuality::Exact)));
        }
        let (h, q) = fillet_after_edit(&plain, &moved, packed());
        assert_eq!((h, q), (Health::Ok, Some(MatchQuality::Exact)));
        let (h, q) = fillet_after_edit(&creased, &plain, packed());
        assert_eq!(q, Some(MatchQuality::FingerprintOnly), "{h:?}");
        assert!(!warnings(&h).is_empty());
        let (h, q) = fillet_after_edit(&plain, &creased, packed());
        assert_eq!(q, None);
        assert!(matches!(h, Health::Error(_)), "{h:?}");
    }

    /// Closed strips (two faces that share two edges) and faces with several neighbours along a
    /// side convert to a solid whose faces and edges all have different names. An unpacked
    /// conversion has no packed warning.
    #[test]
    fn packed_closed_strips_have_unique_names() {
        let (around, tube) = (12u32, 6u32);
        let mut pos = Vec::new();
        for i in 0..around {
            for j in 0..tube {
                let a = std::f64::consts::TAU * f64::from(i) / f64::from(around);
                let b = std::f64::consts::TAU * f64::from(j) / f64::from(tube);
                let r = 20.0 + 6.0 * b.cos();
                pos.push(Point3::new(r * a.cos(), r * a.sin(), 6.0 * b.sin()));
            }
        }
        let at = |i: u32, j: u32| (i % around) * tube + j % tube;
        let faces: Vec<Vec<u32>> = (0..around)
            .flat_map(|i| (0..tube).map(move |j| (i, j)))
            .map(|(i, j)| vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)])
            .collect();
        let torus =
            SubdCage::from_polygons(&pos, &faces, SubdOptions::default(), &Tolerance::DEFAULT)
                .unwrap();
        for (name, cage, want) in [("torus", torus, 4), ("c1", c1(), 34)] {
            let mut fx = Fixture::new();
            let f = fx.add(FormFeature::new(cage));
            let conv = fx.add(FormConvertFeature::brep(body(f), packed()));
            fx.recompute();
            assert_eq!(warnings(&fx.health(conv)).len(), 1, "{name}");
            let s = shape(&fx, body(f));
            assert_eq!(s.count(SubKind::Face), want, "{name}");
            let ev: &amg_doc::Evaluated = fx.doc.evaluated();
            for (kind, sub) in [
                (TopoKind::Face, SubKind::Face),
                (TopoKind::Edge, SubKind::Edge),
            ] {
                let names: std::collections::HashSet<String> = (0..s.count(sub))
                    .map(|i| {
                        let r = topo_ref_at(ev, default_kernel(), body(f), kind, i).unwrap();
                        format!("{:?}", r.name)
                    })
                    .collect();
                assert_eq!(names.len(), s.count(sub) as usize, "{name}: {kind:?} names");
            }
            fx.edit(conv, FormConvertFeature::brep(body(f), BrepOpts::default()));
            fx.recompute();
            assert_eq!(fx.health(conv), Health::Ok, "{name} unpacked");
        }
    }

    /// Topology and volume of `s` against `tests/golden/subd/<case>.toml` (`AMG_BLESS=1`
    /// writes it).
    fn golden(case: &str, s: &amg_brep::Shape) {
        #[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        struct Golden {
            faces: u32,
            edges: u32,
            vertices: u32,
            volume: f64,
            area: f64,
        }
        let mp = default_kernel().mass_props(s).unwrap();
        let got = Golden {
            faces: s.count(SubKind::Face),
            edges: s.count(SubKind::Edge),
            vertices: s.count(SubKind::Vertex),
            volume: mp.volume,
            area: mp.area,
        };
        let path = amg_testkit::golden_dir()
            .join("subd")
            .join(format!("{case}.toml"));
        if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
            assert!(std::env::var_os("CI").is_none_or(|v| v.is_empty()));
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            let text = format!(
                "# Fillet on a converted Form edge after a form edit (S09 FRM-06). Written by \
                 `AMG_BLESS=1`.\n\n{}",
                toml::to_string(&got).unwrap()
            );
            std::fs::write(&path, text).unwrap();
            return;
        }
        let text = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("{}: {e}; bless it with AMG_BLESS=1", path.display()));
        let want: Golden = toml::from_str(&text).unwrap();
        assert_eq!(
            (got.faces, got.edges, got.vertices),
            (want.faces, want.edges, want.vertices),
            "{case}: topology"
        );
        for (g, w) in [(got.volume, want.volume), (got.area, want.area)] {
            assert!((g - w).abs() <= 1e-6 * w.abs(), "{case}: {g} vs {w}");
        }
    }
}
