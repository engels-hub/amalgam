//! FRM-16: Form bodies in the body codec and the `.amg` container.
//!
//! `BodyGeom::Form` holds the real `amg_subd::SubdMesh`; the codec stores its cage as `AMGS`
//! bytes and reads it back with the same cage hash. The legacy `stub:form` tag still decodes
//! (to the empty Form body) and re-encodes as the tag, so old files load and save unchanged.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use amg_core::{Point3, Tolerance};
use amg_doc::io::{BodyCodec, StubBodyCodec};
use amg_doc::stub::SubdMesh;
use amg_doc::testing::TestBox;
use amg_doc::{BakedBody, BlobRef, BodyGeom, BodyId, Design, FeatureBox, SaveOptions, load, save};
use amg_subd::{SHARPNESS_INFINITE, SubdCage, SubdOptions, VertId};

struct TempDir(PathBuf);

impl TempDir {
    fn new() -> TempDir {
        static N: AtomicU32 = AtomicU32::new(0);
        let p = std::env::temp_dir().join(format!(
            "amg-doc-form-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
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

/// A 20 mm cube cage with one infinitely sharp edge and one semi-sharp edge.
fn cage() -> SubdCage {
    let p = |x: f64, y: f64, z: f64| Point3::new(20.0 * x, 20.0 * y, 20.0 * z);
    let pos = [
        p(0.0, 0.0, 0.0),
        p(1.0, 0.0, 0.0),
        p(1.0, 1.0, 0.0),
        p(0.0, 1.0, 0.0),
        p(0.0, 0.0, 1.0),
        p(1.0, 0.0, 1.0),
        p(1.0, 1.0, 1.0),
        p(0.0, 1.0, 1.0),
    ];
    let faces = vec![
        vec![0, 3, 2, 1],
        vec![4, 5, 6, 7],
        vec![0, 1, 5, 4],
        vec![1, 2, 6, 5],
        vec![2, 3, 7, 6],
        vec![3, 0, 4, 7],
    ];
    let c =
        SubdCage::from_polygons(&pos, &faces, SubdOptions::default(), &Tolerance::DEFAULT).unwrap();
    let e0 = c.find_edge(VertId(0), VertId(1)).unwrap();
    let e1 = c.find_edge(VertId(6), VertId(7)).unwrap();
    c.with_edge_sharpness(&[e0], SHARPNESS_INFINITE)
        .unwrap()
        .with_edge_sharpness(&[e1], 1.5)
        .unwrap()
}

fn form_of(g: &BodyGeom) -> &Arc<SubdMesh> {
    match g {
        BodyGeom::Form(m) => m,
        other => panic!("not a form: {other:?}"),
    }
}

fn blob(p: &str) -> BlobRef {
    BlobRef(p.to_owned())
}

#[test]
fn codec_stores_amgs_and_reads_back_the_same_cage_hash() {
    let c = cage();
    let codec = StubBodyCodec;
    let b = blob("bodies/1-0.bin");
    let geom = BodyGeom::Form(Arc::new(SubdMesh::new(Arc::new(c.clone()))));
    let bytes = codec.encode(&b, &geom).unwrap();
    assert_eq!(&bytes[..4], b"AMGS");
    let mut direct = Vec::new();
    c.write_binary(&mut direct).unwrap();
    assert_eq!(bytes, direct, "the codec stores exactly `write_binary`");

    let back = codec.decode(&b, &bytes).unwrap();
    let back = form_of(&back);
    assert_eq!(back.content_hash(), c.content_hash());
    assert_eq!(**back.cage(), c);
    // Bit-exact re-encode.
    let again = codec.encode(&b, &BodyGeom::Form(Arc::clone(back))).unwrap();
    assert_eq!(again, bytes);
}

#[test]
fn legacy_stub_tag_decodes_to_the_empty_form_and_bad_bytes_fail() {
    let codec = StubBodyCodec;
    let b = blob("bodies/1-0.bin");
    let g = codec.decode(&b, b"stub:form").unwrap();
    assert!(form_of(&g).is_empty());
    assert_eq!(form_of(&g).to_mesh(2).face_count(), 0);
    // ... and is written back as the same tag (old files save unchanged).
    assert_eq!(codec.encode(&b, &g).unwrap(), b"stub:form");

    let mut bytes = codec
        .encode(
            &b,
            &BodyGeom::Form(Arc::new(SubdMesh::new(Arc::new(cage())))),
        )
        .unwrap();
    let n = bytes.len();
    bytes[n / 2] ^= 0x40;
    let err = codec.decode(&b, &bytes).unwrap_err();
    assert!(err.0.contains("form decode"), "{err}");
    assert!(codec.decode(&b, b"AMGS").is_err(), "truncated");
}

#[test]
fn baked_form_body_survives_save_and_load_with_an_equal_hash() {
    amg_doc::testing::link();
    let c = cage();
    let mut d = Design::new("Form");
    let root = d.root();
    let f = d
        .add_feature(
            None,
            FeatureBox::new(TestBox {
                size: [1.0, 2.0, 3.0],
            }),
            root,
            None,
        )
        .unwrap();
    let id = BodyId { origin: f, slot: 0 };
    d.set_baked(
        id,
        Some(BakedBody {
            component: root,
            blob: blob("bodies/1-0.subd"),
            geom: Some(BodyGeom::Form(Arc::new(SubdMesh::new(Arc::new(c.clone()))))),
        }),
    )
    .unwrap();
    let dir = TempDir::new();
    let p = dir.0.join("a.amg");
    save(&p, &Arc::new(d), &SaveOptions::default()).unwrap();
    let l = load(&p).unwrap();
    let (bid, baked) = l.design.baked_bodies().next().unwrap();
    assert_eq!(bid, id);
    let back = form_of(baked.geom.as_ref().expect("geometry read"));
    assert_eq!(back.content_hash(), c.content_hash(), "equal cage hash");

    // Saving the loaded design again gives the identical archive.
    let q = dir.0.join("b.amg");
    save(&q, &Arc::new(l.design.clone()), &SaveOptions::default()).unwrap();
    assert_eq!(std::fs::read(&p).unwrap(), std::fs::read(&q).unwrap());
}

#[test]
fn an_old_document_with_a_stub_form_body_loads_and_saves_unchanged() {
    amg_doc::testing::link();
    let mut d = Design::new("Old form");
    let root = d.root();
    let f = d
        .add_feature(
            None,
            FeatureBox::new(TestBox {
                size: [1.0, 1.0, 1.0],
            }),
            root,
            None,
        )
        .unwrap();
    let id = BodyId { origin: f, slot: 0 };
    // What a pre-FRM-16 build wrote: the data-less placeholder.
    d.set_baked(
        id,
        Some(BakedBody {
            component: root,
            blob: blob("bodies/1-0.bin"),
            geom: Some(BodyGeom::Form(Arc::new(SubdMesh::empty()))),
        }),
    )
    .unwrap();
    let dir = TempDir::new();
    let p = dir.0.join("old.amg");
    save(&p, &Arc::new(d), &SaveOptions::default()).unwrap();
    let mut zip = zip::ZipArchive::new(std::fs::File::open(&p).unwrap()).unwrap();
    let mut entry = zip.by_name("bodies/1-0.bin").unwrap();
    let mut stored = Vec::new();
    std::io::Read::read_to_end(&mut entry, &mut stored).unwrap();
    assert_eq!(stored, b"stub:form");
    drop(entry);

    let l = load(&p).unwrap();
    let (_, baked) = l.design.baked_bodies().next().unwrap();
    assert!(form_of(baked.geom.as_ref().unwrap()).is_empty());
    let q = dir.0.join("again.amg");
    save(&q, &Arc::new(l.design.clone()), &SaveOptions::default()).unwrap();
    assert_eq!(std::fs::read(&p).unwrap(), std::fs::read(&q).unwrap());
}
