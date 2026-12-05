//! GEN-07 Done-when 5: the `gen.outcome_body` feature and the `CreateOutcomeBody` job.
//!
//! A document holds two box preserves and a cylinder obstacle (imported mesh bodies) and a
//! `gen.study` with one outcome header; the outcome's density is a synthetic two-chord beam
//! between the preserves (the job takes the outcome from the caller until GEN-18 stores blobs).
//! - Create body (mesh, the default) as a job → one undo entry; the body is watertight;
//!   undo/redo; `.amg` save → load keeps the feature data and the baked mesh bit for bit.
//! - Re-converting with other smoothing replaces the payload in one undo entry (same feature,
//!   new data and body); undo restores the old body; save → load keeps the new one.
//! - Implicit output: an implicit body whose graph (grid, mesh SDFs, field) survives
//!   save → load with the same hash.
//! - Errors: unknown outcome, re-convert of a feature of another kind, cancel.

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

use std::path::PathBuf;
use std::sync::{Arc, OnceLock};

use amg_core::units::LengthUnit;
use amg_core::{Point3, Transform, Vec3};
use amg_doc::testing::TestBox;
use amg_doc::{
    BlobRef, BodyGeom, BodyId, Command, CreatedId, Document, ExtKey, FeatureBox, FeatureId,
    SaveOptions, load, save,
};
use amg_features::io::{ImportMeshFeature, ImportSource, ImportedBodySpec};
use amg_features::sim::generative::{
    CreateOutcomeBody, GenError, GenStudy, OUTCOME_BODY_KIND, OutcomeBodyFeature, OutcomeBodyKind,
    OutcomeHeader, SpaceBodyDef, new_gen_study_command, payload_hash,
};
use amg_io::{Format, UpAxis};
use amg_jobs::{CancelToken, Job, JobCtx, JobSystem, JobSystemConfig};
use amg_materials::MaterialId;
use amg_mesh::{AnalyzeOpts, IndexedMesh, analyze};
use amg_topopt::convert::ConvertOpts;
use amg_topopt::grid::{Cell, GridFrame};
use amg_topopt::opt::{Manufacturing, Outcome, OutcomeMetrics, OutcomeStatus};
use amg_topopt::{Axis, AxisDir};

// ---- fixtures ------------------------------------------------------------------------------

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> TempDir {
        let p = std::env::temp_dir().join(format!(
            "amg-gen07-{tag}-{}-{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        std::fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn box_mesh(min: Point3, max: Point3) -> IndexedMesh {
    let p = |x: bool, y: bool, z: bool| {
        Point3::new(
            if x { max.x } else { min.x },
            if y { max.y } else { min.y },
            if z { max.z } else { min.z },
        )
    };
    let positions = vec![
        p(false, false, false),
        p(true, false, false),
        p(true, true, false),
        p(false, true, false),
        p(false, false, true),
        p(true, false, true),
        p(true, true, true),
        p(false, true, true),
    ];
    let tris = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [3, 7, 6],
        [3, 6, 2],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    IndexedMesh::new(positions, tris).unwrap()
}

/// Closed prism along Y around `(cx, ·, cz)`.
fn prism_y(cx: f64, cz: f64, r: f64, y0: f64, y1: f64, n: u32) -> IndexedMesh {
    let mut positions = Vec::new();
    for y in [y0, y1] {
        for k in 0..n {
            let a = std::f64::consts::TAU * f64::from(k) / f64::from(n);
            positions.push(Point3::new(cx + r * a.cos(), y, cz + r * a.sin()));
        }
    }
    positions.push(Point3::new(cx, y0, cz));
    positions.push(Point3::new(cx, y1, cz));
    let (c0, c1) = (2 * n, 2 * n + 1);
    let mut tris = Vec::new();
    for k in 0..n {
        let k1 = (k + 1) % n;
        tris.push([k, n + k1, k1]);
        tris.push([k, n + k, n + k1]);
        tris.push([c0, k, k1]);
        tris.push([c1, n + k1, n + k]);
    }
    IndexedMesh::new(positions, tris).unwrap()
}

const P1: (Point3, Point3) = (Point3::new(0.3, 2.3, 2.3), Point3::new(2.7, 9.7, 9.7));
const P2: (Point3, Point3) = (Point3::new(28.4, 4.4, 4.4), Point3::new(30.6, 7.6, 7.6));
const OB: (f64, f64, f64, f64) = (16.0, 6.0, 2.0, 0.5); // cx, cz, r, offset
const ALSI: &str = "amg.builtin/alsi10mg.lpbf";
const OUTCOME_BLOB: &str = "ext/gen.study/1/outcome-1.bin";

/// Imports `mesh` as one body (a baked mesh feature) named `name`; returns its body id.
fn import_body(doc: &mut Document, mesh: IndexedMesh, name: &str) -> BodyId {
    let f = ImportMeshFeature {
        source: ImportSource::from_bytes(format!("{name}.stl"), Format::Stl, None, name.as_bytes()),
        unit: LengthUnit::Millimetre,
        up_axis: UpAxis::Z,
        placement: Transform::IDENTITY,
        bodies: vec![ImportedBodySpec {
            slot: 0,
            name: name.to_owned(),
            transform: Transform::IDENTITY,
            material: None,
            filament: None,
        }],
        materials: Vec::new(),
    };
    let add = Command::AddFeature {
        at: None,
        feature: FeatureBox::new(f),
        context: doc.design().root(),
        name: None,
    };
    let out = doc
        .add_feature_baked(
            &format!("Insert {name}"),
            add,
            vec![(0, BodyGeom::Mesh(Arc::new(mesh)))],
            Vec::new(),
        )
        .unwrap();
    let CreatedId::Feature(fid) = out.created[0] else {
        panic!()
    };
    BodyId {
        origin: fid,
        slot: 0,
    }
}

/// The synthetic outcome on the 32×12×12 grid (h = 1): two round chords (r 1.6) from the
/// wall pad to the tip pad, above and below the obstacle; cells classified like `build_grid`.
fn outcome() -> Outcome {
    let frame = GridFrame {
        origin: Point3::ZERO,
        h: [1.0; 3],
        dims: [32, 12, 12],
    };
    let box_d = |p: Point3, (a, b): (Point3, Point3)| {
        let c = (a + b) * 0.5;
        let e = (b - a) * 0.5;
        let q = (p - c).abs() - e;
        q.max(Vec3::ZERO).length() + q.x.max(q.y).max(q.z).min(0.0)
    };
    let seg = |p: Point3, a: Point3, b: Point3| {
        let ab = b - a;
        let t = ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
        (p - (a + ab * t)).length()
    };
    let chords = [
        (Point3::new(2.0, 6.0, 3.6), Point3::new(29.0, 6.0, 5.2)),
        (Point3::new(2.0, 6.0, 8.4), Point3::new(29.0, 6.0, 6.8)),
    ];
    let n = frame.elem_count();
    let (cells, xbar): (Vec<Cell>, Vec<f32>) = (0..n)
        .map(|e| {
            let p = frame.elem_center(e);
            if box_d(p, P1) <= 0.5 || box_d(p, P2) <= 0.5 {
                return (Cell::Preserve, 1.0);
            }
            let ro = ((p.x - OB.0).powi(2) + (p.z - OB.1).powi(2)).sqrt();
            if ro - OB.2 <= OB.3 {
                return (Cell::Obstacle, 0.0);
            }
            let d = chords
                .iter()
                .map(|(a, b)| seg(p, *a, *b))
                .fold(f64::INFINITY, f64::min)
                - 1.6;
            (Cell::Design, (0.5 - d).clamp(0.0, 1.0) as f32)
        })
        .unzip();
    Outcome {
        frame,
        cells: cells.into(),
        xbar: xbar.into(),
        status: OutcomeStatus::Converged,
        metrics: OutcomeMetrics::default(),
        history: Vec::new(),
        snapshots: Vec::new(),
    }
}

struct Fixture {
    doc: Document,
    key: ExtKey,
    data: Arc<Outcome>,
}

fn fixture() -> Fixture {
    let mut doc = Document::new("gen07");
    let p1 = import_body(&mut doc, box_mesh(P1.0, P1.1), "Wall pad");
    let p2 = import_body(&mut doc, box_mesh(P2.0, P2.1), "Tip pad");
    let ob = import_body(&mut doc, prism_y(OB.0, OB.1, OB.2, -1.0, 13.0, 48), "Bolt");
    let mut s = GenStudy::new("Bracket");
    s.preserves = vec![SpaceBodyDef::new(p1), SpaceBodyDef::new(p2)];
    s.obstacles = vec![SpaceBodyDef {
        body: ob,
        offset: OB.3,
    }];
    s.methods = vec![Manufacturing::Additive {
        build: AxisDir {
            axis: Axis::X,
            positive: false,
        },
        overhang: 45f64.to_radians(),
        min_thickness: 2.0,
    }];
    let mat = MaterialId::parse(ALSI).unwrap();
    s.materials = vec![mat.clone()];
    s.outcomes = vec![OutcomeHeader {
        id: 1,
        material: mat,
        method: 0,
        status: OutcomeStatus::Converged,
        metrics: OutcomeMetrics::default(),
        iterations: 60,
        inputs_hash: blake3::hash(b"inputs").to_hex().to_string(),
        blob: BlobRef(OUTCOME_BLOB.to_owned()),
        blob_hash: blake3::hash(b"blob").to_hex().to_string(),
        validation: None,
    }];
    let (key, cmd) = new_gen_study_command(doc.design(), &s);
    doc.apply(cmd).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    Fixture {
        doc,
        key,
        data: Arc::new(outcome()),
    }
}

impl Fixture {
    fn job(&self, opts: ConvertOpts, output: OutcomeBodyKind) -> CreateOutcomeBody {
        CreateOutcomeBody {
            key: self.key.clone(),
            outcome: 1,
            opts,
            output,
            design: self.doc.snapshot(),
            eval: Arc::clone(self.doc.evaluated()),
            data: Arc::clone(&self.data),
            replace: None,
        }
    }

    /// Runs `job` on the job system and applies the plan; returns the feature id.
    fn create(&mut self, job: CreateOutcomeBody) -> FeatureId {
        let plan = jobs().spawn(job).wait_blocking().unwrap();
        let fid = plan.apply(&mut self.doc).unwrap();
        self.doc.recompute_blocking(jobs()).unwrap();
        fid
    }

    fn feature(&self, fid: FeatureId) -> OutcomeBodyFeature {
        let (_, node) = self.doc.design().timeline().node(fid).unwrap();
        node.feature
            .downcast_ref::<OutcomeBodyFeature>()
            .unwrap()
            .clone()
    }
}

fn body_of(fid: FeatureId) -> BodyId {
    BodyId {
        origin: fid,
        slot: 0,
    }
}

fn mesh_of(doc: &Document, fid: FeatureId) -> Arc<IndexedMesh> {
    match &doc.evaluated().body(body_of(fid)).unwrap().geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        other => panic!("not a mesh body: {other:?}"),
    }
}

fn bits(m: &IndexedMesh) -> Vec<[u64; 3]> {
    m.positions
        .iter()
        .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
        .collect()
}

/// Saves (with the outcome blob the study header names; GEN-18 will write real ones) and loads.
fn save_load(doc: &Document, dir: &TempDir, name: &str) -> Document {
    let path = dir.0.join(name);
    let mut opts = SaveOptions::default();
    opts.blobs
        .insert(BlobRef(OUTCOME_BLOB.to_owned()), Arc::from(&b"blob"[..]));
    save(&path, &doc.snapshot(), &opts).unwrap();
    let loaded = load(&path).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    let mut back = loaded.into_document();
    back.recompute_blocking(jobs()).unwrap();
    back
}

// ---- Done-when 5 ---------------------------------------------------------------------------

#[test]
fn done_when_5_create_body_is_one_undo_entry_and_round_trips() {
    let mut fx = fixture();
    let timeline = fx.doc.design().timeline().len();
    let applied = fx.doc.history().stack().applied();
    let fid = fx.create(fx.job(ConvertOpts::default(), OutcomeBodyKind::Mesh));
    assert_eq!(fx.doc.history().stack().applied(), applied + 1, "one entry");
    assert_eq!(
        fx.doc.history().undo_label(),
        Some("Create body from Bracket outcome 1")
    );
    assert_eq!(fx.doc.design().timeline().len(), timeline + 1);
    let (_, node) = fx.doc.design().timeline().node(fid).unwrap();
    assert_eq!(node.feature.kind(), OUTCOME_BODY_KIND);
    let f = fx.feature(fid);
    assert_eq!(f.study, fx.key);
    assert_eq!(f.outcome, 1);
    assert_eq!(f.blob_hash, blake3::hash(b"blob").to_hex().to_string());
    assert_eq!(f.output, OutcomeBodyKind::Mesh);
    assert_eq!(
        f.build,
        Some(AxisDir {
            axis: Axis::X,
            positive: false
        })
    );
    assert_eq!(
        fx.doc.design().body_props(body_of(fid)).name.as_deref(),
        Some("Bracket outcome 1")
    );

    // A watertight mesh body joined to both preserves (one shell).
    let m = mesh_of(&fx.doc, fid);
    assert_eq!(f.payload, payload_hash(&BodyGeom::Mesh(Arc::clone(&m))));
    let rep = analyze(&m, &AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(rep.boundary_edges, 0);
    assert!(rep.non_manifold_edges.is_empty());
    assert_eq!(rep.orientation_conflicts, 0);
    assert_eq!(rep.shells.len(), 1);
    let volume = rep.volume.unwrap();
    eprintln!(
        "outcome body: {} triangles, volume {volume:.1} mm³",
        m.tris.len()
    );
    assert!(volume > 100.0);

    // Undo removes feature and body together; redo restores the same body.
    assert!(fx.doc.undo());
    fx.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(fx.doc.design().timeline().len(), timeline);
    assert!(fx.doc.evaluated().body(body_of(fid)).is_none());
    assert!(fx.doc.design().baked(body_of(fid)).is_none());
    assert!(fx.doc.redo());
    fx.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(bits(&mesh_of(&fx.doc, fid)), bits(&m));

    // Save → load: the same feature data, body name and baked mesh, bit for bit.
    let dir = TempDir::new("create");
    let back = save_load(&fx.doc, &dir, "a.amg");
    let (_, node) = back.design().timeline().node(fid).unwrap();
    assert_eq!(
        node.feature.downcast_ref::<OutcomeBodyFeature>().unwrap(),
        &f
    );
    let mb = mesh_of(&back, fid);
    assert_eq!(bits(&mb), bits(&m));
    assert_eq!(mb.tris, m.tris);
    assert_eq!(
        back.design().body_props(body_of(fid)).name.as_deref(),
        Some("Bracket outcome 1")
    );
    // And a second save of the loaded document holds the same design.
    let design_json = |d: &amg_doc::Design| serde_json::to_vec(d).unwrap();
    let again = save_load(&back, &dir, "b.amg");
    assert_eq!(design_json(again.design()), design_json(back.design()));
}

#[test]
fn done_when_5_reconvert_replaces_the_payload() {
    let mut fx = fixture();
    let fid = fx.create(fx.job(ConvertOpts::default(), OutcomeBodyKind::Mesh));
    let before = mesh_of(&fx.doc, fid);
    let f_before = fx.feature(fid);
    let timeline = fx.doc.design().timeline().len();
    let applied = fx.doc.history().stack().applied();

    let mut job = fx.job(
        ConvertOpts {
            smoothing: 0.0,
            ..ConvertOpts::default()
        },
        OutcomeBodyKind::Mesh,
    );
    job.replace = Some(fid);
    let got = fx.create(job);
    assert_eq!(got, fid, "same feature");
    assert_eq!(fx.doc.history().stack().applied(), applied + 1, "one entry");
    assert_eq!(
        fx.doc.history().undo_label(),
        Some("Re-convert Bracket outcome 1")
    );
    assert_eq!(fx.doc.design().timeline().len(), timeline);
    let f = fx.feature(fid);
    assert_eq!(f.opts.smoothing, 0.0);
    assert_ne!(f.payload, f_before.payload);
    let after = mesh_of(&fx.doc, fid);
    assert_ne!(bits(&after), bits(&before), "the body changed");
    assert_eq!(f.payload, payload_hash(&BodyGeom::Mesh(Arc::clone(&after))));
    // Only this feature's payload exists (no stale copy).
    assert_eq!(
        fx.doc
            .design()
            .baked_bodies()
            .filter(|(id, _)| id.origin == fid)
            .count(),
        1
    );

    assert!(fx.doc.undo());
    fx.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(fx.feature(fid), f_before);
    assert_eq!(bits(&mesh_of(&fx.doc, fid)), bits(&before));
    assert!(fx.doc.redo());
    fx.doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(bits(&mesh_of(&fx.doc, fid)), bits(&after));

    let dir = TempDir::new("reconvert");
    let back = save_load(&fx.doc, &dir, "r.amg");
    assert_eq!(bits(&mesh_of(&back, fid)), bits(&after));
}

#[test]
fn implicit_output_round_trips() {
    let mut fx = fixture();
    let fid = fx.create(fx.job(ConvertOpts::default(), OutcomeBodyKind::Implicit));
    let graph = match &fx.doc.evaluated().body(body_of(fid)).unwrap().geom {
        BodyGeom::Implicit(g) => Arc::clone(g),
        other => panic!("{other:?}"),
    };
    assert_eq!(fx.feature(fid).output, OutcomeBodyKind::Implicit);
    // Inside a chord, outside in the obstacle's clearance.
    assert!(graph.eval(Point3::new(10.0, 6.0, 4.1)) < 0.0);
    assert!(graph.eval(Point3::new(16.0, 6.0, 6.0)) > 0.0);
    let dir = TempDir::new("implicit");
    let back = save_load(&fx.doc, &dir, "i.amg");
    match &back.evaluated().body(body_of(fid)).unwrap().geom {
        BodyGeom::Implicit(g) => assert_eq!(g.hash(), graph.hash()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn errors_and_cancel() {
    let mut fx = fixture();
    let mut job = fx.job(ConvertOpts::default(), OutcomeBodyKind::Mesh);
    job.outcome = 7;
    assert!(matches!(
        job.run(&JobCtx::detached()),
        Err(GenError::NoOutcome(7))
    ));

    // Re-convert of a feature that is not an outcome body.
    let out = fx
        .doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(TestBox { size: [1.0; 3] }),
            context: fx.doc.design().root(),
            name: None,
        })
        .unwrap();
    let CreatedId::Feature(other) = out.created[0] else {
        panic!()
    };
    let mut job = fx.job(ConvertOpts::default(), OutcomeBodyKind::Mesh);
    job.replace = Some(other);
    assert!(matches!(
        job.run(&JobCtx::detached()),
        Err(GenError::Command(_))
    ));

    let bad = fx.job(
        ConvertOpts {
            smoothing: 3.0,
            ..ConvertOpts::default()
        },
        OutcomeBodyKind::Mesh,
    );
    assert!(matches!(
        bad.run(&JobCtx::detached()),
        Err(GenError::Topopt(_))
    ));

    let token = CancelToken::new();
    token.cancel();
    let r = fx
        .job(ConvertOpts::default(), OutcomeBodyKind::Mesh)
        .run(&JobCtx::with_token(token));
    assert!(matches!(r, Err(GenError::Cancelled)), "{r:?}");
}
