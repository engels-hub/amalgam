//! IMP-11: implicit bodies in the body codec and the `.amg` container.
//!
//! `BodyGeom::Implicit` holds the real `amg_implicit::SdfGraph`; the codec stores it as `AMGI`
//! bytes and reads it back with the same graph hash. The legacy `stub:implicit` tag still
//! decodes (to the empty solid).

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use amg_core::{Transform, Vec3};
use amg_doc::io::{BodyCodec, StubBodyCodec};
use amg_doc::stub::SdfGraph;
use amg_doc::testing::TestBox;
use amg_doc::{BakedBody, BlobRef, BodyGeom, BodyId, Design, FeatureBox, SaveOptions, load, save};
use amg_implicit::{GraphBuilder, Node, Primitive, Similarity};
use amg_mesh::BoolOp;

struct TempDir(PathBuf);

impl TempDir {
    fn new() -> TempDir {
        static N: AtomicU32 = AtomicU32::new(0);
        let p = std::env::temp_dir().join(format!(
            "amg-doc-implicit-{}-{}",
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

/// A rounded box with a smooth-subtracted, rotated and scaled torus.
fn graph() -> SdfGraph {
    let mut b = GraphBuilder::new();
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::new(10.0, 6.0, 4.0),
            corner_r: 1.0,
        }))
        .unwrap();
    let t = b
        .add(Node::Prim(Primitive::Torus {
            major: 3.0,
            minor: 1.0 / 3.0,
        }))
        .unwrap();
    let xf = Similarity {
        rigid: Transform::from_rotation_x(0.7)
            * Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
        scale: 1.25,
    };
    let tx = b.add(Node::Xform { child: t, xf }).unwrap();
    let root = b
        .add(Node::Bool {
            op: BoolOp::Difference,
            a: bx,
            b: tx,
            blend: 0.5,
        })
        .unwrap();
    b.finish(root).unwrap()
}

fn implicit_of(g: &BodyGeom) -> &Arc<SdfGraph> {
    match g {
        BodyGeom::Implicit(g) => g,
        other => panic!("not implicit: {other:?}"),
    }
}

fn blob(p: &str) -> BlobRef {
    BlobRef(p.to_owned())
}

#[test]
fn codec_stores_amgi_and_reads_back_the_same_graph_hash() {
    let g = graph();
    let codec = StubBodyCodec;
    let b = blob("bodies/1-0.bin");
    let bytes = codec
        .encode(&b, &BodyGeom::Implicit(Arc::new(g.clone())))
        .unwrap();
    assert_eq!(&bytes[..4], b"AMGI");
    let mut direct = Vec::new();
    g.write_binary(&mut direct).unwrap();
    assert_eq!(bytes, direct, "the codec stores exactly `write_binary`");

    let back = codec.decode(&b, &bytes).unwrap();
    let back = implicit_of(&back);
    assert_eq!(back.hash(), g.hash());
    assert_eq!(back.nodes().len(), g.nodes().len());
    let p = amg_core::Point3::new(0.3, -1.2, 2.5);
    assert_eq!(back.eval(p).to_bits(), g.eval(p).to_bits());
    // Bit-exact re-encode.
    let again = codec
        .encode(&b, &BodyGeom::Implicit(Arc::clone(back)))
        .unwrap();
    assert_eq!(again, bytes);
}

#[test]
fn legacy_stub_tag_decodes_to_the_empty_solid_and_bad_bytes_fail() {
    let codec = StubBodyCodec;
    let b = blob("bodies/1-0.bin");
    let g = codec.decode(&b, b"stub:implicit").unwrap();
    let g = implicit_of(&g);
    assert_eq!(g.hash(), SdfGraph::default().hash());
    assert!(g.bounds().is_empty());

    let mut bytes = codec
        .encode(&b, &BodyGeom::Implicit(Arc::new(graph())))
        .unwrap();
    let n = bytes.len();
    bytes[n / 2] ^= 0x40;
    let err = codec.decode(&b, &bytes).unwrap_err();
    assert!(err.0.contains("implicit decode"), "{err}");
    assert!(codec.decode(&b, b"AMGI").is_err(), "truncated");
}

#[test]
fn baked_implicit_body_survives_save_and_load_with_an_equal_hash() {
    amg_doc::testing::link();
    let g = graph();
    let mut d = Design::new("Implicit");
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
            blob: blob("bodies/1-0.sdf"),
            geom: Some(BodyGeom::Implicit(Arc::new(g.clone()))),
        }),
    )
    .unwrap();
    let dir = TempDir::new();
    let p = dir.0.join("a.amg");
    save(&p, &Arc::new(d), &SaveOptions::default()).unwrap();
    let l = load(&p).unwrap();
    let (bid, baked) = l.design.baked_bodies().next().unwrap();
    assert_eq!(bid, id);
    let back = implicit_of(baked.geom.as_ref().expect("geometry read"));
    assert_eq!(back.hash(), g.hash(), "equal graph hash after save/load");

    // Saving the loaded design again gives the identical archive.
    let q = dir.0.join("b.amg");
    save(&q, &Arc::new(l.design.clone()), &SaveOptions::default()).unwrap();
    assert_eq!(std::fs::read(&p).unwrap(), std::fs::read(&q).unwrap());
}
