//! IO-18 Done-when 3: a conformal strut lattice (`implicit.lattice` with a cylindrical mapping,
//! the IMP-09 tube: r 20–30 mm, 100 mm long, 24 cells around) exports through the app's 3MF
//! path (`scene_from_document` with `ExportPrep::lattice_beams`) as a beam lattice. The file
//! passes `scripts/io/validate_3mf.py` (lib3mf strict + the consolidated XSD; skipped unless
//! `AMG_3MF_PYTHON` is set, required with `AMG_REQUIRE_3MF_VALIDATOR=1`), and reads back with
//! the graph's node count, beam count and bit-identical radii. The option is off by default.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

use std::f64::consts::TAU;
use std::sync::{Arc, OnceLock};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::implicit::{ConformalParam, LatticeCellParam, LatticeFeature, OutputMode};
use amg_features::io::{ExportPrep, ExportSelection, beam_lattice_of, scene_from_document};
use amg_implicit::{LatticeKind, Node, SdfGraph, StrutCell};
use amg_io::{
    BallMode, BeamCap, CoordPrecision, ExportOptions, Format, ImportOptions, IoWarning, Sink,
    Source, export,
};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::IndexedMesh;
use serde::{Deserialize, Serialize};

/// Test-only mesh body source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TubeSrc {
    mesh: IndexedMesh,
}

impl Feature for TubeSrc {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.mesh.clone())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(TubeSrc, "test.io18_tube", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn add(doc: &mut Document, f: impl Feature + 'static) -> FeatureId {
    let root = doc.design().root();
    let out = doc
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

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

/// A closed tube mesh, radii `r_in`..`r_out`, z 0..`h`, `n` segments around.
fn tube_mesh(r_in: f64, r_out: f64, h: f64, n: u32) -> IndexedMesh {
    let mut pos = Vec::new();
    for i in 0..n {
        let a = TAU * f64::from(i) / f64::from(n);
        let (s, c) = a.sin_cos();
        pos.push(Point3::new(r_out * c, r_out * s, 0.0));
        pos.push(Point3::new(r_out * c, r_out * s, h));
        pos.push(Point3::new(r_in * c, r_in * s, 0.0));
        pos.push(Point3::new(r_in * c, r_in * s, h));
    }
    let mut tris = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let (ob, ot, ib, it) = (4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3);
        let (ob1, ot1, ib1, it1) = (4 * j, 4 * j + 1, 4 * j + 2, 4 * j + 3);
        tris.extend([[ob, ob1, ot], [ob1, ot1, ot]]);
        tris.extend([[ib, it, ib1], [ib1, it, it1]]);
        tris.extend([[ob, ib, ob1], [ib, ib1, ob1]]);
        tris.extend([[ot, ot1, it], [it, ot1, it1]]);
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// The IMP-09 tube with its conformal cubic strut lattice (a new body); returns the document
/// and the strut body.
fn tube_struts() -> (Document, BodyId) {
    amg_features::implicit::link();
    let mut doc = Document::new("io18");
    let src = add(
        &mut doc,
        TubeSrc {
            mesh: tube_mesh(20.0, 30.0, 100.0, 192),
        },
    );
    let struts = add(
        &mut doc,
        LatticeFeature {
            output: OutputMode::NewBody,
            ..LatticeFeature::new(
                body(src),
                LatticeCellParam::Strut(StrutCell::Cubic),
                "4 mm",
                "1 mm",
            )
            .with_cell_size(["4 mm", "5 mm", "12 mm"])
            .with_conformal(ConformalParam::cylindrical("24", "19 mm"))
        },
    );
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(doc.evaluated().node(struts).unwrap().health, Health::Ok);
    (doc, body(struts))
}

fn graph(doc: &Document, b: BodyId) -> Arc<SdfGraph> {
    match &doc.evaluated().body(b).unwrap().geom {
        BodyGeom::Implicit(g) => Arc::clone(g),
        other => panic!("not implicit: {other:?}"),
    }
}

/// Done-when 3.
#[test]
fn conformal_tube_struts_export_as_beams_and_round_trip_exactly() {
    let (doc, strut_body) = tube_struts();
    let g = graph(&doc, strut_body);
    let beams = g
        .nodes()
        .iter()
        .find_map(|n| match n {
            Node::Lattice(l) => match &l.kind {
                LatticeKind::Beams(b) => Some(Arc::clone(b)),
                _ => None,
            },
            _ => None,
        })
        .expect("the conformal struts are a beam graph");
    eprintln!(
        "tube struts: {} nodes, {} beams",
        beams.nodes.len(),
        beams.beams.len()
    );
    assert!(beams.beams.len() > 1000);
    let lattice = beam_lattice_of(&g).expect("an explicit strut lattice");
    assert_eq!(lattice.nodes.len(), beams.nodes.len());

    let prep = ExportPrep {
        lattice_beams: true,
        ..ExportPrep::default()
    };
    let sel = ExportSelection::Bodies(vec![strut_body]);
    let t0 = std::time::Instant::now();
    let scene = scene_from_document(doc.design(), doc.evaluated(), &sel, &prep, &ctx()).unwrap();
    let t_scene = t0.elapsed();
    assert_eq!(scene.objects.len(), 1);
    let o = &scene.objects[0];
    assert_eq!(o.mesh.face_count(), 0, "no mesh: the body is its beams");
    let l = o.beams.as_ref().unwrap();
    assert_eq!(l.beams.len(), beams.beams.len());

    let opts = ExportOptions {
        precision: CoordPrecision::Roundtrip,
        ..ExportOptions::default()
    };
    let mut bytes = Vec::new();
    let t0 = std::time::Instant::now();
    export(
        &scene,
        Sink::Memory(&mut bytes),
        Format::ThreeMf,
        &opts,
        &ctx(),
    )
    .unwrap();
    let t_write = t0.elapsed();
    let mut ro = ImportOptions::default();
    ro.threemf.strict = true;
    ro.threemf.beams_as_mesh = false;
    let t0 = std::time::Instant::now();
    let back = amg_io::threemf::read(Source::Bytes(&bytes), &ro, &ctx()).unwrap();
    let t_read = t0.elapsed();
    eprintln!(
        "scene {:.1} ms, write {:.1} ms ({} bytes), strict read {:.1} ms",
        t_scene.as_secs_f64() * 1e3,
        t_write.as_secs_f64() * 1e3,
        bytes.len(),
        t_read.as_secs_f64() * 1e3
    );
    let r = back.scene.objects[0].beams.as_ref().unwrap();
    assert_eq!(r.nodes.len(), beams.nodes.len(), "node count");
    assert_eq!(r.beams.len(), beams.beams.len(), "beam count");
    for (k, (a, b)) in beams.beams.iter().zip(&r.beams).enumerate() {
        assert_eq!((a.a, a.b), (b.a, b.b), "beam {k} nodes");
        assert_eq!(a.r_a.to_bits(), b.r_a.to_bits(), "beam {k} r_a");
        assert_eq!(a.r_b.to_bits(), b.r_b.to_bits(), "beam {k} r_b");
        assert_eq!((b.cap_a, b.cap_b), (BeamCap::Sphere, BeamCap::Sphere));
    }
    // Round-trip precision and an identity frame: node positions come back bit for bit too.
    for (a, b) in beams.nodes.iter().zip(&r.nodes) {
        assert_eq!(a, b);
    }
    assert_eq!(r.ball_mode, BallMode::None);
    assert!(beams.ball_radius.is_none());

    validate(&bytes, "io18-conformal-tube.3mf");
}

/// The option is off by default (the body then exports as its implicit mesh, IMP-13, which
/// those tests cover); other formats mesh the beams as capsules with a warning.
#[test]
fn beams_are_opt_in_and_other_formats_mesh_them() {
    assert!(!ExportPrep::default().lattice_beams);
    let (doc, strut_body) = tube_struts();
    let sel = ExportSelection::Bodies(vec![strut_body]);
    let prep = ExportPrep {
        lattice_beams: true,
        ..ExportPrep::default()
    };
    let beam_scene =
        scene_from_document(doc.design(), doc.evaluated(), &sel, &prep, &ctx()).unwrap();
    let mut stl = Vec::new();
    let r = export(
        &beam_scene,
        Sink::Memory(&mut stl),
        Format::Stl,
        &ExportOptions::default(),
        &ctx(),
    )
    .unwrap();
    assert!(
        r.warnings
            .iter()
            .any(|w| matches!(w, IoWarning::BeamsMeshed { objects: 1, .. }))
    );
    let tris = u32::from_le_bytes(stl[80..84].try_into().unwrap());
    let l = beam_scene.objects[0].beams.as_ref().unwrap();
    assert_eq!(
        u64::from(tris),
        l.mesh_triangle_count(amg_io::lattice::BEAM_MESH_SEGMENTS)
    );
}

fn validate(bytes: &[u8], name: &str) {
    let python = std::env::var_os("AMG_3MF_PYTHON");
    let required = std::env::var("AMG_REQUIRE_3MF_VALIDATOR").is_ok_and(|v| v == "1");
    let Some(python) = python else {
        assert!(
            !required,
            "AMG_REQUIRE_3MF_VALIDATOR=1 but AMG_3MF_PYTHON is not set"
        );
        eprintln!("validation skipped: set AMG_3MF_PYTHON to a Python with lib3mf and xmlschema");
        return;
    };
    let dir = std::env::temp_dir().join(format!("amg-io18-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(name);
    std::fs::write(&path, bytes).unwrap();
    let script =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scripts/io/validate_3mf.py");
    let out = std::process::Command::new(python)
        .arg("-I")
        .arg(&script)
        .arg(&path)
        .output()
        .unwrap();
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    eprintln!("{text}");
    let _ = std::fs::remove_dir_all(&dir);
    assert!(out.status.success(), "validate_3mf.py failed:\n{text}");
    assert!(text.contains("OK "), "{text}");
}
