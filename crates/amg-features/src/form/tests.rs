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
    // A second convert of the (now converted? no: NewBody keeps it) form to B-rep: not yet.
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
    match fx.health(brep) {
        Health::Error(d) => assert!(d.message.contains("FRM-06"), "{}", d.message),
        other => panic!("{other:?}"),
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
