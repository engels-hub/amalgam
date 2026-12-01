//! Recovery of extension records with blobs (additive, S12 IO-10: canvas pictures).
//!
//! The journal holds commands only; a record that lists blobs forces a snapshot, written from
//! the payloads handed to [`RecoverySession::add_blob`], and recovery returns them.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

use std::fs;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_doc::{
    BlobRef, Command, Document, ExtRecord, RecoveryConfig, RecoverySession, find_recoverable,
    recover_with_report,
};
use amg_jobs::{JobSystem, JobSystemConfig};

struct TempDir(PathBuf);

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn record(blob: &BlobRef) -> ExtRecord {
    ExtRecord {
        kind: "test.picture".into(),
        version: 1,
        data: serde_json::json!({ "name": "p" }),
        blobs: vec![blob.clone()],
    }
}

#[test]
fn a_record_with_a_blob_is_snapshotted_with_its_payload_and_recovered() {
    let tmp = TempDir(
        std::env::temp_dir().join(format!("amg-doc-recovery-blobs-{}", std::process::id())),
    );
    fs::create_dir_all(&tmp.0).unwrap();
    let cfg = RecoveryConfig {
        dir: tmp.0.clone(),
        // Only forced snapshots: the periodic ones must not be what writes the blob.
        snapshot_interval: Duration::from_secs(3600),
    };
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let mut doc = Document::new("D");
    let session = RecoverySession::start(&cfg, doc.design().meta().uuid).unwrap();
    session.attach(&mut doc);
    // The first snapshot (nothing listed yet).
    let t = Instant::now();
    while !session.has_snapshot() {
        session.tick(&doc, &jobs);
        assert!(t.elapsed() < Duration::from_secs(10));
        std::thread::sleep(Duration::from_millis(5));
    }
    let blob = BlobRef("ext/test.picture/abc.png".into());
    let payload: Arc<[u8]> = Arc::from(&b"\x89PNG picture bytes"[..]);
    session.add_blob(blob.clone(), Arc::clone(&payload));
    doc.apply(Command::AddExt {
        record: record(&blob),
    })
    .unwrap();
    // The commit forces a snapshot that contains the record and its payload.
    let t = Instant::now();
    loop {
        session.tick(&doc, &jobs);
        let newest = fs::read_dir(session.dir())
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().is_some_and(|x| x == "amg"))
            .max();
        if let Some(p) = newest
            && let Ok(l) = amg_doc::load(&p)
            && l.design.exts().count() == 1
        {
            assert_eq!(l.blobs.get(&blob).map(|b| &b[..]), Some(&payload[..]));
            break;
        }
        assert!(t.elapsed() < Duration::from_secs(10), "no forced snapshot");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(session.last_error(), None);
    session.flush();
    drop(session);
    let c = find_recoverable(&cfg).remove(0);
    let r = recover_with_report(&c).unwrap();
    assert_eq!(r.document.design().exts().count(), 1);
    assert_eq!(r.blobs.get(&blob).map(|b| &b[..]), Some(&payload[..]));
}
