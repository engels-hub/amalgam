//! MESH-13 with the OCCT kernel: solids, timing, goldens and the feature lifecycle.

use std::time::Instant;

use amg_brep::{BrepKernel, CheckOpts, Shape, SubKind};
use amg_doc::{SaveOptions, load, save};
use amg_features::mesh::to_brep::{Converted, convert};

use super::*;

fn kernel() -> &'static dyn BrepKernel {
    amg_doc::naming::default_kernel()
}

fn counts(s: &Shape) -> [u32; 3] {
    [
        s.count(SubKind::Face),
        s.count(SubKind::Edge),
        s.count(SubKind::Vertex),
    ]
}

fn run(m: &IndexedMesh) -> (Converted, f64) {
    let t = Instant::now();
    let c = convert(kernel(), m, &ConvertOpts::default(), &JobCtx::detached()).unwrap();
    (c, t.elapsed().as_secs_f64())
}

/// A valid closed solid with one face per region and the mesh's volume to `rel`.
fn assert_solid(name: &str, m: &IndexedMesh, c: &Converted, regions: usize, rel: f64) {
    let s = &c.result.shape;
    let report = kernel().check(s, &CheckOpts::default());
    assert!(report.valid, "{name}: {:?}", report.problems);
    assert_eq!(s.solids().len(), 1, "{name}: one solid");
    assert_eq!(s.count(SubKind::Face) as usize, regions, "{name}: faces");
    let v = kernel().mass_props(s).unwrap().volume;
    let mv = m.signed_volume();
    let err = (v - mv).abs() / mv;
    assert!(err <= rel, "{name}: volume {v} vs mesh {mv} ({err:.2e})");
    assert!(c.face_source.iter().all(|&i| i != u32::MAX), "{name}");
}

#[test]
fn a_10k_mechanical_mesh_gives_a_valid_closed_solid_in_budget() {
    let (m, regions) = mechanical();
    assert!(m.face_count() >= 10_000, "{} triangles", m.face_count());
    let _warm = run(&grid_box([1.0, 1.0, 1.0], 1));
    let (c, secs) = run(&m);
    assert_solid("hex_through_hole x4", &m, &c, regions, 1e-9);
    let v = kernel().mass_props(&c.result.shape).unwrap().volume;
    println!(
        "MESH-13 mechanical: {} tris -> {} faces / {} edges / {} vertices, volume {v} \
         (mesh {}), {secs:.3} s",
        m.face_count(),
        c.result.shape.count(SubKind::Face),
        c.result.shape.count(SubKind::Edge),
        c.result.shape.count(SubKind::Vertex),
        m.signed_volume()
    );
    assert!(secs < 5.0, "{secs} s (budget 5 s)");
}

#[test]
fn every_planar_mesh12_part_converts_to_its_planar_faces() {
    for part in planar_parts() {
        let (c, secs) = run(&part.mesh);
        assert_solid(part.name, &part.mesh, &c, prism_regions(&part), 1e-9);
        println!(
            "{}: {} tris -> {:?} in {secs:.3} s",
            part.name,
            part.mesh.face_count(),
            counts(&c.result.shape)
        );
    }
}

#[test]
fn a_tessellated_box_gives_six_faces_with_four_edges() {
    let m = grid_box([10.0, 20.0, 30.0], 5);
    let (c, _) = run(&m);
    assert_solid("box", &m, &c, 6, 1e-12);
    let s = &c.result.shape;
    assert_eq!(counts(s), [6, 12, 8]);
    for f in s.faces() {
        assert_eq!(s.face_edges(f).len(), 4);
    }
}

#[test]
fn a_box_with_a_through_hole_gives_ten_planar_faces_and_one_solid() {
    let part = segment_common::build(18, false);
    let (c, _) = run(&part.mesh);
    assert_solid("square_frame", &part.mesh, &c, 10, 1e-9);
    let s = &c.result.shape;
    assert_eq!(counts(s), [10, 24, 16]);
    let mut holed = 0;
    for f in s.faces() {
        assert!(matches!(s.surface(f), amg_brep::geom::Surface::Plane(_)));
        let wires = s.face_wires(f);
        match wires.len() {
            1 => assert_eq!(wires[0].len(), 4),
            2 => {
                holed += 1;
                assert!(wires.iter().all(|w| w.len() == 4));
            }
            n => panic!("{n} wires"),
        }
    }
    assert_eq!(
        holed, 2,
        "top and bottom carry the hole; its 4 walls are faces"
    );
    check_golden("convert_box_through_hole", s);
}

#[test]
fn an_open_mesh_gives_an_open_shell() {
    let mut m = grid_box([10.0, 10.0, 10.0], 2);
    m.tris.truncate(m.tris.len() - 8);
    let m = IndexedMesh::new(m.positions.clone(), m.tris.clone()).unwrap();
    let (c, _) = run(&m);
    let s = &c.result.shape;
    assert!(s.solids().is_empty());
    assert_eq!(counts(s), [5, 12, 8]);
    assert_eq!(c.faces.open_edges, 8);
}

#[test]
fn goldens() {
    let (m, _) = mechanical();
    let (c, _) = run(&m);
    check_golden("convert_hex_through_hole_x4", &c.result.shape);
    let (c, _) = run(&grid_box([10.0, 20.0, 30.0], 5));
    check_golden("convert_grid_box", &c.result.shape);
}

/// B-rep metrics against `tests/golden/mesh/<case>.toml` (`AMG_BLESS=1` writes it): volume
/// and area to 1e-9 relative, counts exact.
fn check_golden(case: &str, s: &Shape) {
    let mp = kernel().mass_props(s).unwrap();
    let [f, e, v] = counts(s);
    let path = amg_testkit::golden_dir()
        .join("mesh")
        .join(format!("{case}.toml"));
    if std::env::var("AMG_BLESS").as_deref() == Ok("1") {
        let text = format!(
            "# B-rep metrics of mesh/{case} (S07 MESH-13). Written by `AMG_BLESS=1`.\n\n\
             [tolerances]\nrel = 1e-9\n\n[metrics]\nvolume = {:?}\narea = {:?}\nfaces = {f}\n\
             edges = {e}\nvertices = {v}\n",
            mp.volume, mp.area
        );
        std::fs::write(&path, text).unwrap();
        return;
    }
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|_| panic!("{} missing; bless with AMG_BLESS=1", path.display()));
    let t: toml::Table = text.parse().unwrap();
    let rel = t["tolerances"]["rel"].as_float().unwrap();
    let g = &t["metrics"];
    for (k, x) in [("volume", mp.volume), ("area", mp.area)] {
        let want = g[k].as_float().unwrap();
        assert!(
            (x - want).abs() <= rel * want.abs(),
            "{case}.{k}: {x} vs golden {want}"
        );
    }
    for (k, x) in [("faces", f), ("edges", e), ("vertices", v)] {
        assert_eq!(g[k].as_integer().unwrap(), i64::from(x), "{case}.{k}");
    }
}

fn solid(doc: &Document, id: BodyId) -> Shape {
    match &doc.evaluated().body(id).unwrap().geom {
        BodyGeom::Solid(s) => s.brep().unwrap().clone(),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_convert_feature_is_undoable_parametric_and_survives_save_load() {
    amg_features::mesh::link();
    let part = segment_common::build(18, false);
    let mut doc = Document::new("convert");
    let a = add_feature(
        &mut doc,
        FeatureBox::new(ConvertMeshSource {
            mesh: part.mesh.clone(),
        }),
    );
    let c = add_feature(&mut doc, FeatureBox::new(MeshConvertFeature::new(body(a))));
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(health(&doc, c), Health::Ok);
    let out = BodyId { origin: c, slot: 0 };
    let s = solid(&doc, out);
    assert_eq!(counts(&s), [10, 24, 16]);
    let vol = kernel().mass_props(&s).unwrap().volume;
    assert!(
        doc.evaluated().body(out).unwrap().naming.is_some(),
        "the solid is named"
    );
    // The mesh body stays.
    assert!(matches!(
        doc.evaluated().body(body(a)).unwrap().geom,
        BodyGeom::Mesh(_)
    ));

    // Undo / redo.
    assert!(doc.undo());
    doc.recompute_blocking(jobs()).unwrap();
    assert!(doc.evaluated().body(out).is_none());
    assert!(doc.redo());
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(counts(&solid(&doc, out)), [10, 24, 16]);

    // The tolerance is a model parameter; an edit recomputes the conversion only.
    let (_, node) = doc.design().timeline().node(c).unwrap();
    let p = match node.feature.get().exprs().first() {
        Some(amg_doc::Expr::Param(p)) => *p,
        other => panic!("{other:?}"),
    };
    doc.apply(Command::SetParamExpr {
        id: p,
        expr: "0.01 mm".into(),
    })
    .unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(doc.last_run().unwrap().computed, vec![c]);
    assert_eq!(health(&doc, c), Health::Ok);
    assert_eq!(counts(&solid(&doc, out)), [10, 24, 16]);

    // Save / load: the reopened document recomputes the same solid.
    let path = std::env::temp_dir().join(format!("amg-mesh13-{}.amg", std::process::id()));
    save(&path, &doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut reopened = load(&path).unwrap().into_document();
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(path.with_extension("amg.bak"));
    reopened.recompute_blocking(jobs()).unwrap();
    assert_eq!(health(&reopened, c), Health::Ok);
    let s2 = solid(&reopened, out);
    assert_eq!(counts(&s2), [10, 24, 16]);
    let v2 = kernel().mass_props(&s2).unwrap().volume;
    assert!((v2 - vol).abs() <= 1e-9 * vol, "{v2} vs {vol}");
}

#[test]
fn an_open_or_non_manifold_body_gives_a_warning_or_an_error() {
    amg_features::mesh::link();
    let mut doc = Document::new("convert");
    let mut open = grid_box([10.0, 10.0, 10.0], 2);
    open.tris.truncate(open.tris.len() - 8);
    let open = IndexedMesh::new(open.positions.clone(), open.tris.clone()).unwrap();
    let mut bad = grid_box([10.0, 10.0, 10.0], 2);
    bad.tris[0].swap(1, 2);
    let a = add_feature(&mut doc, FeatureBox::new(ConvertMeshSource { mesh: open }));
    let b = add_feature(&mut doc, FeatureBox::new(ConvertMeshSource { mesh: bad }));
    let ca = add_feature(&mut doc, FeatureBox::new(MeshConvertFeature::new(body(a))));
    let cb = add_feature(&mut doc, FeatureBox::new(MeshConvertFeature::new(body(b))));
    doc.recompute_blocking(jobs()).unwrap();
    match health(&doc, ca) {
        Health::Warning(w) => {
            assert!(w.iter().any(|d| d.message.contains("open")), "{w:?}");
        }
        other => panic!("{other:?}"),
    }
    assert!(
        solid(
            &doc,
            BodyId {
                origin: ca,
                slot: 0
            }
        )
        .solids()
        .is_empty()
    );
    match health(&doc, cb) {
        Health::Error(d) => assert!(d.message.contains("non-manifold"), "{}", d.message),
        other => panic!("{other:?}"),
    }
}
