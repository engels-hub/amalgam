//! MESH-33: protected regions of `mesh.reduce` and `mesh.remesh` in a real `Document`
//! (auto-protect, blocker bodies, face groups; undo, JSON round trip, save / load, old files).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

#[path = "../../amg-mesh/tests/protect_common/mod.rs"]
mod protect_common;

use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, OnceLock};

use amg_core::Point3;
use amg_doc::{
    BodyGeom, BodyId, Command, CreatedId, Dependency, Document, Expr, ExprSrc, Feature, FeatureBox,
    FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx, SaveOptions, load, save,
};
use amg_features::mesh::{
    EdgeLengthParam, MeshEntityRef, MeshReduceFeature, MeshRemeshFeature, OutputMode,
    ProtectParams, ReduceParams, ReduceTarget, RemeshParams, RemeshSizing,
};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_mesh::{FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh, faces_inside};
use protect_common::{THICK, box_mesh, missing_faces, plate, plate_shape, watertight};
use serde::{Deserialize, Serialize};

/// Test-only mesh source: creates body slot 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct ProtectMeshSource {
    mesh: IndexedMesh,
}

impl Feature for ProtectMeshSource {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![amg_doc::BodyChange {
                id: ctx.new_body_id(0),
                change: amg_doc::BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.mesh.clone())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(ProtectMeshSource, "test.mesh_protect_source", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn source(m: &IndexedMesh) -> FeatureBox {
    FeatureBox::new(ProtectMeshSource { mesh: m.clone() })
}

fn recompute(doc: &mut Document) {
    doc.recompute_blocking(jobs()).unwrap();
}

fn mesh(doc: &Document, id: BodyId) -> Arc<IndexedMesh> {
    match &doc.evaluated().body(id).unwrap().geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        other => panic!("{other:?}"),
    }
}

fn health(doc: &Document, id: FeatureId) -> Health {
    doc.evaluated().node(id).unwrap().health.clone()
}

fn stored(doc: &Document, id: FeatureId) -> FeatureBox {
    doc.design().timeline().node(id).unwrap().1.feature.clone()
}

struct TempFile(PathBuf);

impl TempFile {
    fn new() -> TempFile {
        static N: AtomicU32 = AtomicU32::new(0);
        TempFile(std::env::temp_dir().join(format!(
            "amg-features-mesh33-{}-{}.amg",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        )))
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn reduce(b: BodyId, protect: ProtectParams) -> MeshReduceFeature {
    MeshReduceFeature {
        body: b,
        params: ReduceParams {
            target: ReduceTarget::Ratio(inline("0.2")),
            // No feature edges: only the protection holds the hole rims.
            feature_angle: None,
            protect,
            ..ReduceParams::default()
        },
        output: OutputMode::Replace,
    }
}

fn remesh(b: BodyId, protect: ProtectParams) -> MeshRemeshFeature {
    MeshRemeshFeature {
        body: b,
        params: RemeshParams {
            sizing: RemeshSizing::Uniform(EdgeLengthParam::Absolute(inline("2.5 mm"))),
            iterations: 3,
            protect,
            ..RemeshParams::default()
        },
        output: OutputMode::Replace,
    }
}

fn auto() -> ProtectParams {
    ProtectParams {
        enabled: true,
        auto_planar_cylindrical: true,
        ..ProtectParams::default()
    }
}

/// Done-when 1, 3 and 4: auto-protect through the feature, the toggle is an undoable edit, and
/// the parameters survive JSON and save / load.
#[test]
fn reduce_auto_protect_toggle_undo_and_save() {
    amg_features::mesh::link();
    let input = plate(24, 1, 1, true);
    let mut doc = Document::new("mesh33");
    let a = add(&mut doc, source(&input));
    let op = add(&mut doc, FeatureBox::new(reduce(body(a), auto())));
    recompute(&mut doc);
    // Everything is planar or cylindrical: the body is unchanged (with a warning).
    assert!(
        matches!(health(&doc, op), Health::Warning(_)),
        "{:?}",
        health(&doc, op)
    );
    let on = mesh(&doc, body(a));
    let s_on = plate_shape(&on, 96);
    assert!(
        s_on.plane_dev <= 1e-9 && s_on.radius_dev <= 1e-3,
        "{s_on:?}"
    );
    assert_eq!(
        missing_faces(&input, &vec![true; input.face_count()], &on),
        0
    );
    assert!(watertight(&on));

    // Toggle off: the holes are butchered.
    let off = ProtectParams {
        enabled: false,
        ..auto()
    };
    doc.apply(Command::EditFeature {
        id: op,
        feature: FeatureBox::new(reduce(body(a), off.clone())),
    })
    .unwrap();
    recompute(&mut doc);
    let m_off = mesh(&doc, body(a));
    let s_off = plate_shape(&m_off, 96);
    eprintln!(
        "feature: on {} faces {s_on:?}; off {} faces {s_off:?}",
        on.face_count(),
        m_off.face_count()
    );
    assert!(
        s_off.radius_dev > 1e-3 || s_off.plane_dev > 1e-9,
        "{s_off:?}"
    );
    assert!(watertight(&m_off));

    // Undo / redo of the toggle.
    assert!(doc.undo());
    recompute(&mut doc);
    assert_eq!(mesh(&doc, body(a)).content_hash(), on.content_hash());
    assert!(doc.redo());
    recompute(&mut doc);
    assert_eq!(mesh(&doc, body(a)).content_hash(), m_off.content_hash());
    assert!(doc.undo());
    recompute(&mut doc);

    // JSON round trip of the stored feature keeps the block.
    let f = stored(&doc, op);
    let json = serde_json::to_string(&f).unwrap();
    assert!(json.contains("\"auto_planar_cylindrical\":true"), "{json}");
    let back: FeatureBox = serde_json::from_str(&json).unwrap();
    assert_eq!(back, f);

    // Save / load gives the same protected result.
    let file = TempFile::new();
    save(&file.0, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut reopened = load(&file.0).unwrap().into_document();
    reopened.recompute_blocking(jobs()).unwrap();
    assert_eq!(mesh(&reopened, body(a)).content_hash(), on.content_hash());
    assert_eq!(stored(&reopened, op), f);
}

/// Done-when 2 and 3: a blocker body keeps the triangles inside it bit-identical in Reduce and
/// Remesh.
#[test]
fn blocker_body_keeps_inside_triangles() {
    amg_features::mesh::link();
    let input = plate(12, 4, 3, false);
    let blocker = box_mesh(
        Point3::new(-31.0, -31.0, -1.0),
        Point3::new(-9.0, 1.0, THICK + 1.0),
    );
    let inside = faces_inside(
        &input,
        &[Arc::new(blocker.clone())],
        &amg_jobs::JobCtx::detached(),
    )
    .unwrap();
    let n_in = inside.iter().filter(|&&x| x).count();
    assert!(n_in > 500);
    for which in ["reduce", "remesh"] {
        let mut doc = Document::new(which);
        let a = add(&mut doc, source(&input));
        let b = add(&mut doc, source(&blocker));
        let protect = ProtectParams {
            enabled: true,
            blockers: vec![body(b)],
            ..ProtectParams::default()
        };
        let f = if which == "reduce" {
            FeatureBox::new(reduce(body(a), protect))
        } else {
            FeatureBox::new(remesh(body(a), protect))
        };
        let op = add(&mut doc, f);
        recompute(&mut doc);
        // Reduce may warn that the protected faces kept it above the target.
        assert!(
            matches!(health(&doc, op), Health::Ok | Health::Warning(_)),
            "{which}: {:?}",
            health(&doc, op)
        );
        let out = mesh(&doc, body(a));
        assert_eq!(missing_faces(&input, &inside, &out), 0, "{which}");
        assert_ne!(out.face_count(), input.face_count(), "{which}");
        assert!(watertight(&out), "{which}");
        // The blocker is an input: the feature depends on it.
        let (_, node) = doc.design().timeline().node(op).unwrap();
        assert!(
            node.feature
                .get()
                .inputs()
                .contains(&Dependency::Body(body(b)))
        );
        eprintln!(
            "{which}: {} -> {} faces, {n_in} kept",
            input.face_count(),
            out.face_count()
        );
    }
}

/// Selected face groups are kept bit-identical.
#[test]
fn protected_groups_are_kept() {
    amg_features::mesh::link();
    let mut input = plate(12, 4, 3, false);
    let g = input
        .groups
        .alloc(FaceGroupInfo::new(GroupOrigin::Segmentation));
    let picked: Vec<bool> = (0..input.face_count() as u32)
        .map(|f| input.triangle(FaceId(f)).iter().map(|p| p.x).sum::<f64>() / 3.0 > 10.0)
        .collect();
    for (f, _) in picked.iter().enumerate().filter(|(_, p)| **p) {
        input.groups.set(FaceId(f as u32), g);
    }
    let r = MeshEntityRef::new(&input, g).unwrap();
    for which in ["reduce", "remesh"] {
        let mut doc = Document::new(which);
        let a = add(&mut doc, source(&input));
        let protect = ProtectParams {
            enabled: true,
            regions: vec![r.clone()],
            ..ProtectParams::default()
        };
        let f = if which == "reduce" {
            FeatureBox::new(reduce(body(a), protect))
        } else {
            FeatureBox::new(remesh(body(a), protect))
        };
        let op = add(&mut doc, f);
        recompute(&mut doc);
        // Reduce may warn that the protected faces kept it above the target.
        assert!(
            matches!(health(&doc, op), Health::Ok | Health::Warning(_)),
            "{which}: {:?}",
            health(&doc, op)
        );
        let out = mesh(&doc, body(a));
        assert_eq!(missing_faces(&input, &picked, &out), 0, "{which}");
        assert!(watertight(&out), "{which}");
    }
}

/// Old files (no `protect` block) load and compute as before; the default block is not
/// written.
#[test]
fn old_files_without_protect_load_unchanged() {
    amg_features::mesh::link();
    let b = body(FeatureId(7));
    let f = MeshReduceFeature::ratio(b, "0.5");
    let json = serde_json::to_string(&f).unwrap();
    assert!(!json.contains("protect"), "{json}");
    let back: MeshReduceFeature = serde_json::from_str(&json).unwrap();
    assert_eq!(back, f);
    let f = MeshRemeshFeature::new(b, "1 mm");
    let json = serde_json::to_string(&f).unwrap();
    assert!(!json.contains("protect"), "{json}");
    let back: MeshRemeshFeature = serde_json::from_str(&json).unwrap();
    assert_eq!(back.params.protect, ProtectParams::default());

    // Same result with the block absent, disabled, or enabled with nothing in it.
    let input = plate(6, 2, 1, false);
    let mut hashes = Vec::new();
    for protect in [
        ProtectParams::default(),
        ProtectParams {
            enabled: false,
            ..auto()
        },
        ProtectParams {
            enabled: true,
            ..ProtectParams::default()
        },
    ] {
        let mut doc = Document::new("old");
        let a = add(&mut doc, source(&input));
        add(&mut doc, FeatureBox::new(reduce(body(a), protect)));
        recompute(&mut doc);
        hashes.push(mesh(&doc, body(a)).content_hash());
    }
    assert!(hashes.windows(2).all(|w| w[0] == w[1]), "{hashes:?}");
}

#[test]
fn blocker_rules() {
    amg_features::mesh::link();
    let b = body(FeatureId(3));
    let other = body(FeatureId(4));
    let mut f = reduce(
        b,
        ProtectParams {
            enabled: true,
            blockers: vec![b],
            ..ProtectParams::default()
        },
    );
    assert!(f.validate().is_err(), "the body itself");
    f.params.protect.blockers = vec![other, other];
    assert!(f.validate().is_err(), "listed twice");
    f.params.protect.blockers = vec![other];
    assert!(f.validate().is_ok());
    assert_eq!(
        f.inputs(),
        vec![Dependency::Body(b), Dependency::Body(other)]
    );
    // Off: the blockers are kept but not read.
    f.params.protect.enabled = false;
    assert_eq!(f.inputs(), vec![Dependency::Body(b)]);
    let r = remesh(b, f.params.protect.clone());
    assert_eq!(r.inputs(), vec![Dependency::Body(b)]);
}
