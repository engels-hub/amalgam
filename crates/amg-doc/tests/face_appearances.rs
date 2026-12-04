//! MAT-02 (S17): per-face appearance overrides (`BodyProps::face_appearances`, additive S01
//! change): builders, appearance usage, mesh face groups through save / load (Done-when (d)),
//! and what does not resolve. The solid-face case (a fillet face across an upstream sketch
//! edit, Done-when (c)) runs on real S04 features in `amg-features/tests/materials_face_override.rs`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use amg_core::Point3;
use amg_doc::naming::default_kernel;
use amg_doc::stub::{AppearanceKey, IndexedMesh};
use amg_doc::testing::TestBox;
use amg_doc::{
    BodyGeom, BodyId, BodyProps, Command, CommandError, ComputeMode, Design, Evaluated,
    FaceOverrideProblem, FaceSelector, FeatureBox, GeomCache, SaveOptions, assign_appearance,
    assign_face_appearance, clear_face_appearances, load, recompute, remove_unused_materials,
    resolve_face_appearances, save,
};
use amg_jobs::JobCtx;
use amg_materials::{Appearance, AppearanceId, Srgba8, builtin};
use amg_mesh::{FaceGroupInfo, FaceId, GroupOrigin};

// ---- helpers ----------------------------------------------------------------------------

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> TempDir {
        static N: AtomicU32 = AtomicU32::new(0);
        let p = std::env::temp_dir().join(format!(
            "amg-doc-mat02-{tag}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn entries_of(path: &std::path::Path) -> BTreeMap<String, Vec<u8>> {
    let mut zip = zip::ZipArchive::new(File::open(path).unwrap()).unwrap();
    let mut out = BTreeMap::new();
    for i in 0..zip.len() {
        let mut f = zip.by_index(i).unwrap();
        let mut v = Vec::new();
        f.read_to_end(&mut v).unwrap();
        out.insert(f.name().unwrap().into_owned(), v);
    }
    out
}

fn builtin_app(local: &str) -> Arc<Appearance> {
    Arc::clone(
        builtin()
            .appearance(&AppearanceId::new("amg.builtin", local).unwrap())
            .unwrap(),
    )
}

/// Builds commands from the current design and applies them.
fn apply_with(d: &mut Design, build: impl FnOnce(&Design) -> Vec<Command>) {
    let cmds = build(d);
    apply_all(d, cmds);
}

fn apply_all(d: &mut Design, cmds: Vec<Command>) {
    for c in cmds {
        amg_doc::apply_command(d, c).unwrap();
    }
    d.validate().unwrap();
}

/// A unit cube as 12 triangles in three face groups: the default group (0) holds the four
/// side walls, group `top` the two top triangles, group `bottom` the two bottom ones.
fn grouped_cube() -> (IndexedMesh, u32, u32) {
    let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let positions = vec![
        p(0., 0., 0.),
        p(1., 0., 0.),
        p(1., 1., 0.),
        p(0., 1., 0.),
        p(0., 0., 1.),
        p(1., 0., 1.),
        p(1., 1., 1.),
        p(0., 1., 1.),
    ];
    let tris = vec![
        [0, 2, 1],
        [0, 3, 2], // bottom
        [4, 5, 6],
        [4, 6, 7], // top
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    let mut m = IndexedMesh::new(positions, tris).unwrap();
    let bottom = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    let top = m.groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    for f in [0, 1] {
        m.groups.set(FaceId(f), bottom);
    }
    for f in [2, 3] {
        m.groups.set(FaceId(f), top);
    }
    (m, top.0, bottom.0)
}

/// A direct-mode design holding one baked mesh body (the grouped cube).
fn mesh_design() -> (Design, BodyId, u32, u32) {
    amg_doc::testing::link();
    let mut d = Design::new("mat02");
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
    let body = BodyId { origin: f, slot: 0 };
    let (mesh, top, bottom) = grouped_cube();
    d.enter_direct_mode(vec![(body, root, BodyGeom::Mesh(Arc::new(mesh)))])
        .unwrap();
    (d, body, top, bottom)
}

fn evaluate(d: &Design) -> Evaluated {
    let cache = GeomCache::new(1 << 26);
    recompute(d, &cache, ComputeMode::Full, &JobCtx::detached())
        .unwrap()
        .evaluated
}

// ---- (d) mesh face groups through save / load ------------------------------------------------

#[test]
fn d_mesh_face_group_override_survives_save_and_load() {
    let (mut d, body, top, bottom) = mesh_design();
    let red = builtin_app("plastic.red");
    let glass = builtin_app("glass.clear");
    apply_with(&mut d, |d| {
        assign_appearance(d, &[body], &builtin_app("plastic.grey"))
    });
    apply_with(&mut d, |d| {
        assign_face_appearance(d, body, &[FaceSelector::MeshGroup(top)], &red)
    });
    apply_with(&mut d, |d| {
        assign_face_appearance(d, body, &[FaceSelector::MeshGroup(bottom)], &glass)
    });
    let props = d.body_props(body);
    assert_eq!(props.face_appearances.len(), 2);

    let dir = TempDir::new("mesh");
    let (pa, pb) = (dir.0.join("a.amg"), dir.0.join("b.amg"));
    save(&pa, &Arc::new(d.clone()), &SaveOptions::default()).unwrap();
    let loaded = load(&pa).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    let ld = loaded.design;
    assert_eq!(ld.body_props(body), props, "props survive");
    assert_eq!(**ld.appearance(&red.id).unwrap(), *red);
    assert_eq!(
        **ld.appearance(&glass.id).unwrap(),
        *glass,
        "MAT-02 fields survive"
    );

    // design.json is a fixed point and carries the overrides.
    save(&pb, &Arc::new(ld.clone()), &SaveOptions::default()).unwrap();
    let (ea, eb) = (entries_of(&pa), entries_of(&pb));
    assert_eq!(ea["design.json"], eb["design.json"]);
    let text = String::from_utf8(ea["design.json"].clone()).unwrap();
    assert!(text.contains("\"face_appearances\""), "{text}");
    assert!(text.contains("\"MeshGroup\""), "{text}");

    // The overrides land on the loaded mesh's groups, and on exactly their triangles.
    let eval = evaluate(&ld);
    let fa = resolve_face_appearances(&ld, &eval, default_kernel(), body);
    assert!(fa.problems.is_empty(), "{:?}", fa.problems);
    assert_eq!(fa.groups.len(), 2);
    assert_eq!(*fa.groups[&top], *red);
    assert_eq!(*fa.groups[&bottom], *glass);
    let Some(BodyGeom::Mesh(mesh)) = eval.body(body).map(|b| &b.geom) else {
        panic!("mesh body is evaluated");
    };
    let per_tri = fa.mesh_triangles(mesh);
    assert_eq!(per_tri.len(), 12);
    for (i, a) in per_tri.iter().enumerate() {
        let want = match i {
            0 | 1 => Some(&glass),
            2 | 3 => Some(&red),
            _ => None,
        };
        assert_eq!(
            a.as_ref().map(|a| &a.id),
            want.map(|a| &a.id),
            "triangle {i}"
        );
    }
    // Bodies without overrides resolve to nothing, cheaply.
    assert!(
        resolve_face_appearances(
            &ld,
            &eval,
            default_kernel(),
            BodyId {
                origin: body.origin,
                slot: 7,
            }
        )
        .is_empty()
    );
}

#[test]
fn designs_without_face_overrides_serialize_as_before() {
    let (mut d, body, ..) = mesh_design();
    apply_with(&mut d, |d| {
        assign_appearance(d, &[body], &builtin_app("plastic.red"))
    });
    let dir = TempDir::new("plain");
    let p = dir.0.join("a.amg");
    save(&p, &Arc::new(d), &SaveOptions::default()).unwrap();
    let text = String::from_utf8(entries_of(&p)["design.json"].clone()).unwrap();
    assert!(!text.contains("face_appearances"), "{text}");
    // BodyProps JSON without the key (pre-MAT-02 files) still loads.
    let old: BodyProps = serde_json::from_str(
        r#"{"name":null,"material":null,"appearance":"amg.builtin/plastic.red","visible":true,"opacity":1.0}"#,
    )
    .unwrap();
    assert!(old.face_appearances.is_empty());
}

// ---- builders, usage, problems ------------------------------------------------------------

#[test]
fn assign_replaces_the_same_face_is_idempotent_and_clears() {
    let (mut d, body, top, bottom) = mesh_design();
    let red = builtin_app("plastic.red");
    let blue = builtin_app("plastic.blue");
    let cmds = assign_face_appearance(&d, body, &[FaceSelector::MeshGroup(top)], &red);
    assert!(matches!(cmds[0], Command::SetAppearance { .. }));
    assert_eq!(cmds.len(), 2);
    apply_all(&mut d, cmds);
    // Same face, same appearance: nothing to do.
    assert!(assign_face_appearance(&d, body, &[FaceSelector::MeshGroup(top)], &red).is_empty());
    // Same face, another appearance: replaced, not appended.
    apply_with(&mut d, |d| {
        assign_face_appearance(
            d,
            body,
            &[
                FaceSelector::MeshGroup(top),
                FaceSelector::MeshGroup(bottom),
            ],
            &blue,
        )
    });
    let fa = &d.body_props(body).face_appearances;
    assert_eq!(fa.len(), 2);
    assert!(fa.iter().all(|(_, k)| *k == AppearanceKey::of(&blue.id)));
    // Empty face list: nothing.
    assert!(assign_face_appearance(&d, body, &[], &red).is_empty());

    apply_with(&mut d, |d| {
        clear_face_appearances(d, body, Some(&[FaceSelector::MeshGroup(top)]))
    });
    assert_eq!(d.body_props(body).face_appearances.len(), 1);
    apply_with(&mut d, |d| clear_face_appearances(d, body, None));
    assert!(d.body_props(body).face_appearances.is_empty());
    assert!(clear_face_appearances(&d, body, None).is_empty());
}

#[test]
fn face_overrides_count_as_appearance_users() {
    let (mut d, body, top, _) = mesh_design();
    let red = builtin_app("plastic.red");
    apply_with(&mut d, |d| {
        assign_face_appearance(d, body, &[FaceSelector::MeshGroup(top)], &red)
    });
    assert_eq!(d.appearance_users(&red.id), vec![body]);
    match amg_doc::apply_command(&mut d, Command::RemoveAppearance { id: red.id.clone() }) {
        Err(CommandError::InUse { what, .. }) => assert_eq!(what, "appearance"),
        other => panic!("{other:?}"),
    }
    assert!(
        remove_unused_materials(&d).is_empty(),
        "a face override keeps its appearance"
    );
    apply_with(&mut d, |d| clear_face_appearances(d, body, None));
    let cmds = remove_unused_materials(&d);
    assert!(matches!(&cmds[..], [Command::RemoveAppearance { id }] if *id == red.id));
}

#[test]
fn what_does_not_resolve_is_reported_not_guessed() {
    let (mut d, body, top, _) = mesh_design();
    let red = builtin_app("plastic.red");
    apply_with(&mut d, |d| {
        assign_face_appearance(
            d,
            body,
            &[FaceSelector::MeshGroup(top), FaceSelector::MeshGroup(99)],
            &red,
        )
    });
    // A key the design table lacks (hand-edited file).
    let mut p = d.body_props(body);
    p.face_appearances.push((
        FaceSelector::MeshGroup(0),
        AppearanceKey("user.gone/x".into()),
    ));
    apply_all(&mut d, vec![Command::SetBodyProps { body, props: p }]);
    let eval = evaluate(&d);
    let fa = resolve_face_appearances(&d, &eval, default_kernel(), body);
    assert_eq!(fa.groups.keys().copied().collect::<Vec<_>>(), vec![top]);
    assert_eq!(
        fa.problems,
        vec![
            (1, FaceOverrideProblem::MissingGroup(99)),
            (
                2,
                FaceOverrideProblem::UnknownAppearance(AppearanceKey("user.gone/x".into()))
            ),
        ]
    );
    assert!(fa.problems[0].1.to_string().contains("99"));
}

#[test]
fn a_face_reference_to_an_edge_is_rejected() {
    let (mut d, body, ..) = mesh_design();
    let mut tr = amg_doc::TopoRef {
        body,
        kind: amg_doc::TopoKind::Edge,
        name: amg_doc::TopoName::new(Vec::new()),
        fingerprint: None,
        key: 0,
    };
    let mut p = d.body_props(body);
    p.face_appearances.push((
        FaceSelector::Face(tr.clone()),
        AppearanceKey::of(&builtin_app("plastic.red").id),
    ));
    assert!(d.set_body_props(body, p.clone()).is_err());
    tr.kind = amg_doc::TopoKind::Face;
    p.face_appearances[0].0 = FaceSelector::Face(tr);
    d.set_body_props(body, p).unwrap();
    // On a mesh body a B-rep face reference does not fit.
    let red = builtin_app("plastic.red");
    apply_all(&mut d, vec![Command::SetAppearance { appearance: red }]);
    let eval = evaluate(&d);
    let fa = resolve_face_appearances(&d, &eval, default_kernel(), body);
    assert_eq!(fa.problems, vec![(0, FaceOverrideProblem::WrongBody)]);
}

#[test]
fn mat02_appearance_round_trips_through_design_json() {
    // An appearance with every extension is a bit-exact document copy.
    let (mut d, body, ..) = mesh_design();
    let mut a = Appearance::new(
        AppearanceId::parse("doc/lacquer").unwrap(),
        "Lacquer",
        Srgba8([10, 20, 30, 255]),
    );
    a.transmission = 0.25;
    a.ior = 1.49;
    a.emissive = [0.1, 0.2, 0.3];
    a.clearcoat = Some(amg_materials::Clearcoat {
        factor: 1.0,
        roughness: 0.04,
    });
    let a = Arc::new(a);
    apply_with(&mut d, |d| assign_appearance(d, &[body], &a));
    let dir = TempDir::new("json");
    let p = dir.0.join("a.amg");
    save(&p, &Arc::new(d), &SaveOptions::default()).unwrap();
    let l = load(&p).unwrap();
    assert_eq!(**l.design.appearance(&a.id).unwrap(), *a);
}
