//! AM-04: print-setup record v2 (cosmetic face groups per item) and the v1 → v2 migration.
//!
//! - a committed v1 record (`am_fixtures/print_setup_v1.json`, the AM-01 wire format) decodes
//!   as v2 with no cosmetic groups and is written back as v2;
//! - the same through a `.amg` save/load, and an edit stores v2;
//! - cosmetic references round-trip and resolve by group id, else by fingerprint;
//! - malformed v1 data is refused with `Decode`, never a panic.
//!
//! Regenerate the fixture with `AMG_BLESS=1` (it is the v2 sample without the v2 field).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::path::PathBuf;
use std::sync::Arc;

use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::place::Placement;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_doc::{BodyId, CreatedId, Document, ExtRecord, FeatureId, SaveOptions, load, save};
use amg_features::am::{
    AmFeatureError, PRINT_SETUP_KIND, PRINT_SETUP_VERSION, PrintSetup, migrate_print_setup,
    resolve_cosmetic, setups,
};
use amg_features::mesh::MeshEntityRef;
use amg_mesh::{FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh};

fn body(n: u64) -> BodyId {
    BodyId {
        origin: FeatureId(n),
        slot: 0,
    }
}

/// The AM-01 sample: two plates, three items, filaments.
fn sample() -> PrintSetup {
    let m = MachineLibrary::builtin()
        .get(&MachineKey("builtin:creality/ender-3-v3-ke-kcm".into()))
        .unwrap()
        .clone();
    let mut s = PrintSetup::new("Test setup", m);
    let p1 = s.plates[0].id;
    let p2 = s.add_plate("Plate 2");
    let rot = DQuat::from_axis_angle(DVec3::new(1.0, 2.0, 3.0).normalize(), 0.7);
    let a = s.add_body(
        p1,
        body(2),
        Placement::on_plate(rot, DVec2::new(110.1, 90.3)),
    );
    s.add_body(
        p1,
        body(3),
        Placement::on_plate(DQuat::IDENTITY, DVec2::new(30.0, 40.0)),
    );
    let c = s.add_body(
        p2,
        body(4),
        Placement::on_plate(rot, DVec2::new(1.0 / 3.0, 2.0)),
    );
    s.item_mut(a).unwrap().filament = Some(2);
    s.item_mut(c).unwrap().filament = Some(3);
    s.active_plate = p2;
    s
}

fn fixture_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/am_fixtures/print_setup_v1.json")
}

/// The committed v1 record.
fn v1_record() -> ExtRecord {
    let path = fixture_path();
    if std::env::var("AMG_BLESS").as_deref() == Ok("1") {
        let mut data = sample().to_record().data;
        for p in data["plates"].as_array_mut().unwrap() {
            for it in p["items"].as_array_mut().unwrap() {
                it.as_object_mut().unwrap().remove("cosmetic");
            }
        }
        let r = ExtRecord {
            kind: PRINT_SETUP_KIND.to_owned(),
            version: 1,
            data,
            blobs: Vec::new(),
        };
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, serde_json::to_string_pretty(&r).unwrap() + "\n").unwrap();
    }
    let text = std::fs::read_to_string(&path).expect("v1 fixture (AMG_BLESS=1 writes it)");
    serde_json::from_str(&text).unwrap()
}

#[test]
fn the_record_is_version_2() {
    assert_eq!(PRINT_SETUP_VERSION, 2);
    assert_eq!(sample().to_record().version, 2);
}

#[test]
fn a_v1_record_migrates_to_v2_on_load() {
    let r1 = v1_record();
    assert_eq!(r1.version, 1);
    assert!(!r1.data.to_string().contains("cosmetic"));
    let s = PrintSetup::from_record(&r1).unwrap();
    assert_eq!(s, sample());
    assert!(
        s.plates
            .iter()
            .flat_map(|p| &p.items)
            .all(|i| i.cosmetic.is_empty())
    );
    let r2 = s.to_record();
    assert_eq!(r2.version, 2);
    assert!(r2.data.to_string().contains("\"cosmetic\":[]"));
    assert_eq!(PrintSetup::from_record(&r2).unwrap(), s);
    // The migration step itself: every item gains `cosmetic: []`, nothing else changes.
    let migrated = migrate_print_setup(1, r1.data.clone()).unwrap();
    let mut expect = r1.data.clone();
    for p in expect["plates"].as_array_mut().unwrap() {
        for it in p["items"].as_array_mut().unwrap() {
            it["cosmetic"] = serde_json::json!([]);
        }
    }
    assert_eq!(migrated, expect);
}

#[test]
fn a_v1_record_in_a_saved_design_loads_as_v2_and_is_written_back_as_v2() {
    let dir = std::env::temp_dir().join(format!("amg-am04-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut doc = Document::new("am");
    let out = doc
        .apply(amg_doc::Command::AddExt {
            record: v1_record(),
        })
        .unwrap();
    let CreatedId::Ext(key) = out.created[0].clone() else {
        panic!()
    };
    let path = dir.join("v1.amg");
    save(
        &path,
        &Arc::new(doc.design().clone()),
        &SaveOptions::default(),
    )
    .unwrap();
    let loaded = load(&path).unwrap();
    assert_eq!(loaded.design.ext(&key).unwrap().version, 1);
    let all = setups(&loaded.design);
    assert_eq!(all.len(), 1);
    let s = all[0].1.as_ref().unwrap().clone();
    assert_eq!(s, sample());
    // An edit stores the record as v2.
    let mut doc = Document::from_design(loaded.design);
    doc.apply(s.command(key.clone())).unwrap();
    assert_eq!(doc.design().ext(&key).unwrap().version, 2);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn malformed_v1_data_is_refused_without_panic() {
    let good = v1_record();
    for data in [
        serde_json::json!({}),
        serde_json::json!({"plates": 3}),
        serde_json::json!({"plates": [{"items": 1}]}),
        serde_json::json!({"plates": [{"items": [7]}]}),
    ] {
        let r = ExtRecord {
            data,
            ..good.clone()
        };
        assert!(matches!(
            PrintSetup::from_record(&r),
            Err(AmFeatureError::Decode(_))
        ));
    }
}

/// Two boxes side by side, each its own face group (ids 1 and 2).
fn grouped_mesh() -> (IndexedMesh, [amg_mesh::FaceGroupId; 2]) {
    let quad = |o: f64| {
        let p = vec![
            DVec3::new(o, 0.0, 0.0),
            DVec3::new(o + 10.0, 0.0, 0.0),
            DVec3::new(o + 10.0, 10.0, 0.0),
            DVec3::new(o, 10.0, 0.0),
        ];
        (p, vec![[0u32, 1, 2], [0, 2, 3]])
    };
    let (mut pos, mut tris) = quad(0.0);
    let (p2, t2) = quad(20.0);
    tris.extend(t2.iter().map(|t| t.map(|v| v + 4)));
    pos.extend(p2);
    let mut m = IndexedMesh::new(pos, tris).unwrap();
    let a = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    let b = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    for f in 0..2 {
        m.groups.set(FaceId(f), a);
    }
    for f in 2..4 {
        m.groups.set(FaceId(f), b);
    }
    (m, [a, b])
}

#[test]
fn cosmetic_groups_round_trip_and_resolve() {
    let (m, [_, b]) = grouped_mesh();
    let mut s = sample();
    let id = s.plates[0].items[0].id;
    s.item_mut(id).unwrap().cosmetic = vec![MeshEntityRef::new(&m, b).unwrap()];
    let back = PrintSetup::from_record(&s.to_record()).unwrap();
    assert_eq!(back, s);
    let item = &back.plates[0].items[0];
    let got = resolve_cosmetic(item, &m);
    assert_eq!(got.faces, vec![FaceId(2), FaceId(3)]);
    assert_eq!((got.by_fingerprint, got.unresolved), (0, 0));

    // An upstream edit re-allocates the groups (new ids, same geometry): found by fingerprint.
    let mut m2 = m.clone();
    let c = m2.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    let d = m2.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    for f in 0..2 {
        m2.groups.set(FaceId(f), c);
    }
    for f in 2..4 {
        m2.groups.set(FaceId(f), d);
    }
    let got = resolve_cosmetic(item, &m2);
    assert_eq!(got.faces, vec![FaceId(2), FaceId(3)]);
    assert_eq!((got.by_fingerprint, got.unresolved), (1, 0));
}
