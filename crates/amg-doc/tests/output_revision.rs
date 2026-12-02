//! `Feature::output_revision` (S12 IO-20): a feature kind whose newer build computes a different
//! output from the same data (imported bodies gained their naming) bumps it, so outputs an older
//! build cached, also in a saved file's `cache/`, are computed again on open. Revision 0 (every
//! other feature) leaves the key as it was.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, BodyNaming, Dependency, Design, Document,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx, SaveOptions, load,
    save,
};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_mesh::IndexedMesh;
use serde::{Deserialize, Serialize};

/// The "build" the test runs as: the revision the feature declares, and whether its output is
/// named (0: the older build, no naming; 1: the newer build, named).
static REVISION: AtomicU32 = AtomicU32::new(0);

/// Stands in for `io.import_brep`: no inputs, one body, named only from revision 1 on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Revised {
    value: i64,
}

impl Feature for Revised {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn output_revision(&self) -> u32 {
        REVISION.load(Ordering::SeqCst)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let named = REVISION.load(Ordering::SeqCst) > 0;
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(IndexedMesh::default())),
                    naming: named.then(BodyNaming::default),
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Revised, "test.io20_output_revision", version = 1);

/// Reads the plain counter body: unrelated features keep their keys.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Plain {
    dep: BodyId,
}

impl Feature for Plain {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.dep)]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: ctx.body(self.dep)?.clone(),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Plain, "test.io20_plain", version = 1);

fn jobs() -> JobSystem {
    JobSystem::new(JobSystemConfig::default()).unwrap()
}

fn tmp(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("amg-doc-io20-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

fn named(doc: &Document, f: FeatureId) -> bool {
    doc.evaluated()
        .body(BodyId { origin: f, slot: 0 })
        .expect("the body exists")
        .naming
        .is_some()
}

/// Opens `path` and recomputes: the features that computed (the rest came from the file's
/// cache).
fn reopen(path: &Path) -> (Document, Vec<FeatureId>) {
    let mut doc = load(path).unwrap().into_document();
    doc.recompute_blocking(&jobs()).unwrap();
    let computed = doc.last_run().unwrap().computed.clone();
    (doc, computed)
}

#[test]
fn a_bumped_output_revision_recomputes_outputs_cached_by_an_older_build() {
    // The older build: revision 0, unnamed output, saved with its cache.
    REVISION.store(0, Ordering::SeqCst);
    let mut d = Design::new("io20");
    let root = d.root();
    let imp = d
        .add_feature(None, FeatureBox::new(Revised { value: 7 }), root, None)
        .unwrap();
    let unrelated = d
        .add_feature(None, FeatureBox::new(Revised { value: 8 }), root, None)
        .unwrap();
    let mut doc = Document::from_design(d);
    doc.recompute_blocking(&jobs()).unwrap();
    assert!(!named(&doc, imp));
    let old_key = doc.evaluated().node(imp).unwrap().key.unwrap();
    let path = tmp("old.amg");
    let opts = SaveOptions {
        cache: Some(doc.cache_export()),
        ..SaveOptions::default()
    };
    save(&path, &doc.snapshot(), &opts).unwrap();

    // Opened by the older build: everything comes from the file's cache.
    let (again, computed) = reopen(&path);
    assert!(computed.is_empty(), "{computed:?}");
    assert!(!named(&again, imp));

    // Opened by the newer build (revision 1): the cached unnamed output is not used; the
    // feature computes and its body is named. Nothing in the file changed.
    REVISION.store(1, Ordering::SeqCst);
    let (newer, computed) = reopen(&path);
    assert!(computed.contains(&imp), "{computed:?}");
    assert!(
        named(&newer, imp),
        "named on the first recompute after open"
    );
    assert!(named(&newer, unrelated));
    let new_key = newer.evaluated().node(imp).unwrap().key.unwrap();
    assert_ne!(old_key, new_key, "the revision is part of the key");

    // Saved again by the newer build and reopened: served from the cache, still named.
    let path2 = tmp("new.amg");
    let opts = SaveOptions {
        cache: Some(newer.cache_export()),
        ..SaveOptions::default()
    };
    save(&path2, &newer.snapshot(), &opts).unwrap();
    let (reopened, computed) = reopen(&path2);
    assert!(computed.is_empty(), "{computed:?}");
    assert!(named(&reopened, imp));
}

#[test]
fn revision_zero_keeps_every_key() {
    // Revision 0 hashes nothing (`if rev != 0` in `node_key`), so going 0 -> 1 -> 0 gives the
    // first keys back; a declared revision changes the feature's key and, through its body,
    // the keys of the features that read it.
    REVISION.store(0, Ordering::SeqCst);
    let keys = || {
        let mut d = Design::new("io20-zero");
        let root = d.root();
        let a = d
            .add_feature(None, FeatureBox::new(Revised { value: 1 }), root, None)
            .unwrap();
        let b = d
            .add_feature(
                None,
                FeatureBox::new(Plain {
                    dep: BodyId { origin: a, slot: 0 },
                }),
                root,
                None,
            )
            .unwrap();
        let mut doc = Document::from_design(d);
        doc.recompute_blocking(&jobs()).unwrap();
        let ev = doc.evaluated();
        (ev.node(a).unwrap().key, ev.node(b).unwrap().key)
    };
    let (a0, b0) = keys();
    REVISION.store(1, Ordering::SeqCst);
    let (a1, b1) = keys();
    REVISION.store(0, Ordering::SeqCst);
    let (a2, b2) = keys();
    assert_ne!(a0, a1, "a declared revision changes the feature's key");
    assert_ne!(b0, b1, "and the keys of features reading its bodies");
    assert_eq!((a0, b0), (a2, b2), "revision 0 is the key without the hook");
}
