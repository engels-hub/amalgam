//! IMP-14: the Voronoi foam cell of the Volumetric Lattice feature (`implicit.lattice`,
//! `LatticeCellParam::Stochastic`) in a real `Document`: a foam in a mesh body (a beam graph,
//! deterministic for a seed, another seed gives another foam), seed and cell-size edits with
//! undo / redo, the JSON form, `implicit.to_mesh` watertight and manifold, graded struts with
//! per-node radii, the errors on the dialog's fields, and the 3MF beam export through the IO-18
//! path (`scene_from_document` with `ExportPrep::lattice_beams`), read back exactly.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

use std::sync::{Arc, OnceLock};

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::implicit::{
    ConformalParam, FieldParam, ImplicitToMeshFeature, LatticeCellParam, LatticeFeature,
    OutputMode, RampParams, ThicknessParam,
};
use amg_features::io::{ExportPrep, ExportSelection, scene_from_document};
use amg_implicit::{BeamGraph, LatticeKind, Node, SdfGraph};
use amg_io::{BeamCap, CoordPrecision, ExportOptions, Format, ImportOptions, Sink, Source, export};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::IndexedMesh;
use amg_testkit::{TriSoup, metrics};
use serde::{Deserialize, Serialize};

/// Test-only mesh body source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct MeshSrc {
    mesh: IndexedMesh,
}

impl Feature for MeshSrc {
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

amg_doc::register_feature!(MeshSrc, "test.imp14_mesh", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

struct Fx {
    doc: Document,
}

impl Fx {
    fn new() -> Fx {
        amg_features::implicit::link();
        Fx {
            doc: Document::new("imp14"),
        }
    }

    fn add(&mut self, f: impl Feature + 'static) -> FeatureId {
        let root = self.doc.design().root();
        let out = self
            .doc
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

    fn edit(&mut self, id: FeatureId, f: impl Feature + 'static) {
        self.doc
            .apply(Command::EditFeature {
                id,
                feature: FeatureBox::new(f),
            })
            .unwrap();
    }

    fn recompute(&mut self) {
        self.doc.recompute_blocking(jobs()).unwrap();
    }

    fn geom(&self, b: BodyId) -> &BodyGeom {
        &self.doc.evaluated().body(b).unwrap().geom
    }

    fn graph(&self, b: BodyId) -> Arc<SdfGraph> {
        match self.geom(b) {
            BodyGeom::Implicit(g) => Arc::clone(g),
            other => panic!("not implicit: {other:?}"),
        }
    }

    fn mesh(&self, b: BodyId) -> Arc<IndexedMesh> {
        match self.geom(b) {
            BodyGeom::Mesh(m) => Arc::clone(m),
            other => panic!("not a mesh: {other:?}"),
        }
    }

    fn health(&self, f: FeatureId) -> Health {
        self.doc.evaluated().node(f).unwrap().health.clone()
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn sphere(r: f64) -> MeshSrc {
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, r, 4);
    MeshSrc {
        mesh: IndexedMesh::new(s.positions, s.triangles).unwrap(),
    }
}

fn foam(b: BodyId, seed: u32, cell: &str, t: &str) -> LatticeFeature {
    LatticeFeature::new(b, LatticeCellParam::Stochastic { seed }, cell, t)
}

/// The beam graph of a lattice body.
fn beams_of(g: &SdfGraph) -> Arc<BeamGraph> {
    g.nodes()
        .iter()
        .find_map(|n| match n {
            Node::Lattice(l) => match &l.kind {
                LatticeKind::Beams(b) => Some(Arc::clone(b)),
                _ => None,
            },
            _ => None,
        })
        .expect("the foam is a beam graph")
}

fn error_field(h: &Health) -> String {
    match h {
        Health::Error(d) => d.message.clone(),
        other => panic!("expected an error, got {other:?}"),
    }
}

/// A foam in a 30 mm sphere mesh with a skin: a beam graph in the body, the same in another
/// document, another graph for another seed or cell size (edits, undo / redo), the JSON form,
/// and `implicit.to_mesh` watertight and manifold.
#[test]
fn foam_in_a_mesh_body_is_deterministic_editable_and_meshes_watertight() {
    let mut fx = Fx::new();
    let src = fx.add(sphere(15.0));
    let lat = fx.add(foam(body(src), 3, "3 mm", "0.6 mm").with_skin("1 mm", Vec::new()));
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(src), "0.25 mm")
    });
    let t0 = std::time::Instant::now();
    fx.recompute();
    eprintln!("foam + to_mesh: {:.2} s", t0.elapsed().as_secs_f64());
    assert_eq!(fx.health(lat), Health::Ok);
    assert!(matches!(fx.health(tm), Health::Ok | Health::Warning(_)));
    let g = fx.graph(body(src));
    let beams = beams_of(&g);
    let mean = beams
        .beams
        .iter()
        .map(|b| (beams.nodes[b.a as usize] - beams.nodes[b.b as usize]).length())
        .sum::<f64>()
        / beams.beams.len() as f64;
    eprintln!(
        "foam in the sphere: {} nodes, {} beams, mean beam {mean:.3} mm (with clipped stubs)",
        beams.nodes.len(),
        beams.beams.len()
    );
    assert!(beams.beams.len() > 500);
    assert!(beams.beams.iter().all(|b| b.r_a == 0.3 && b.r_b == 0.3));
    let m = fx.mesh(body(tm));
    let mm = metrics(TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    });
    eprintln!("to_mesh: {} triangles", m.face_count());
    assert!(m.face_count() > 0 && mm.boundary_edges == 0 && mm.non_manifold_edges == 0);
    let r = amg_mesh::analyze(&m, &amg_mesh::AnalyzeOpts::default(), &JobCtx::detached()).unwrap();
    assert!(r.is_closed && r.is_manifold && r.is_oriented, "{r:?}");

    // Another document, same feature: the same graph.
    let mut fy = Fx::new();
    let src2 = fy.add(sphere(15.0));
    fy.add(foam(body(src2), 3, "3 mm", "0.6 mm").with_skin("1 mm", Vec::new()));
    fy.recompute();
    assert_eq!(
        fy.graph(body(src2)).hash(),
        g.hash(),
        "same seed, same foam"
    );
    assert_eq!(
        beams_of(&fy.graph(body(src2))).content_hash(),
        beams.content_hash()
    );

    // Seed and cell-size edits; undo / redo restore the exact graphs.
    let h0 = g.hash();
    fx.edit(
        lat,
        foam(body(src), 4, "3 mm", "0.6 mm").with_skin("1 mm", Vec::new()),
    );
    fx.recompute();
    let h1 = fx.graph(body(src)).hash();
    assert_ne!(h1, h0, "another seed, another foam");
    fx.edit(
        lat,
        foam(body(src), 4, "4 mm", "0.6 mm").with_skin("1 mm", Vec::new()),
    );
    fx.recompute();
    let h2 = fx.graph(body(src)).hash();
    assert_ne!(h2, h1, "another cell size");
    assert!(beams_of(&fx.graph(body(src))).beams.len() < beams.beams.len());
    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.graph(body(src)).hash(), h1);
    assert!(fx.doc.undo());
    fx.recompute();
    assert_eq!(fx.graph(body(src)).hash(), h0);
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(fx.graph(body(src)).hash(), h1);

    // JSON: the cell is `{"stochastic": {"seed": 3}}` and round-trips byte-identically.
    let f = foam(body(src), 3, "3 mm", "0.6 mm");
    let s = serde_json::to_string(&FeatureBox::new(f.clone())).unwrap();
    assert!(s.contains(r#""cell":{"stochastic":{"seed":3}}"#), "{s}");
    let back: FeatureBox = serde_json::from_str(&s).unwrap();
    assert_eq!(back.downcast_ref::<LatticeFeature>(), Some(&f));
    assert_eq!(serde_json::to_string(&back).unwrap(), s);
}

/// A graded foam: each beam end gets the ramp's diameter at its node (`BeamGraph::graded`).
#[test]
fn graded_foam_struts_follow_the_ramp_at_the_nodes() {
    let mut fx = Fx::new();
    let src = fx.add(sphere(12.0));
    let lat = fx.add(
        foam(body(src), 7, "3 mm", "1 mm").with_thickness(ThicknessParam::graded(
            FieldParam::Expression("z".into()),
            RampParams::linear(["-12 mm", "12 mm"], ["0.4 mm", "1.2 mm"]),
        )),
    );
    fx.recompute();
    assert_eq!(fx.health(lat), Health::Ok);
    let g = beams_of(&fx.graph(body(src)));
    let diameter = |p: Point3| 0.4 + 0.8 * ((p.z + 12.0) / 24.0).clamp(0.0, 1.0);
    let mut worst = 0.0f64;
    for b in &g.beams {
        worst = worst.max((2.0 * b.r_a - diameter(g.nodes[b.a as usize])).abs());
        worst = worst.max((2.0 * b.r_b - diameter(g.nodes[b.b as usize])).abs());
    }
    eprintln!(
        "graded foam: {} beams, worst radius error {worst:.2e} mm",
        g.beams.len()
    );
    assert!(worst < 1e-12, "{worst}");
}

/// Per-axis cell sizes and a mapping are refused on their dialog fields.
#[test]
fn a_foam_refuses_per_axis_sizes_and_mappings() {
    let mut fx = Fx::new();
    let src = fx.add(sphere(10.0));
    let per_axis = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..foam(body(src), 1, "3 mm", "0.6 mm").with_cell_size(["3 mm", "4 mm", "3 mm"])
    });
    let same = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..foam(body(src), 1, "3 mm", "0.6 mm").with_cell_size(["3 mm", "3 mm", "3 mm"])
    });
    let mapped = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..foam(body(src), 1, "3 mm", "0.6 mm")
            .with_conformal(ConformalParam::cylindrical("12", "2 mm"))
    });
    let tiny = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..foam(body(src), 1, "0.001 mm", "0.6 mm")
    });
    fx.recompute();
    let m = error_field(&fx.health(per_axis));
    assert!(m.contains("one cell size"), "{m}");
    assert_eq!(
        fx.health(same),
        Health::Ok,
        "equal per-axis sizes are one size"
    );
    let m = error_field(&fx.health(mapped));
    assert!(m.contains("no mapping"), "{m}");
    let m = error_field(&fx.health(tiny));
    assert!(m.contains("seeds"), "{m}");
}

/// The foam exports through IO-18's 3MF path as a beam lattice and reads back with the same
/// nodes and bit-identical radii.
#[test]
fn foam_exports_as_3mf_beams_and_reads_back_exactly() {
    let mut fx = Fx::new();
    let src = fx.add(sphere(15.0));
    let lat = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..foam(body(src), 11, "3 mm", "0.6 mm")
    });
    fx.recompute();
    assert_eq!(fx.health(lat), Health::Ok);
    let beams = beams_of(&fx.graph(body(lat)));
    let prep = ExportPrep {
        lattice_beams: true,
        ..ExportPrep::default()
    };
    let sel = ExportSelection::Bodies(vec![body(lat)]);
    let ctx = JobCtx::detached();
    let scene =
        scene_from_document(fx.doc.design(), fx.doc.evaluated(), &sel, &prep, &ctx).unwrap();
    assert_eq!(scene.objects.len(), 1);
    let o = &scene.objects[0];
    assert_eq!(o.mesh.face_count(), 0, "the body is its beams");
    assert_eq!(o.beams.as_ref().unwrap().beams.len(), beams.beams.len());
    let opts = ExportOptions {
        precision: CoordPrecision::Roundtrip,
        ..ExportOptions::default()
    };
    let mut bytes = Vec::new();
    export(
        &scene,
        Sink::Memory(&mut bytes),
        Format::ThreeMf,
        &opts,
        &ctx,
    )
    .unwrap();
    let mut ro = ImportOptions::default();
    ro.threemf.strict = true;
    ro.threemf.beams_as_mesh = false;
    let back = amg_io::threemf::read(Source::Bytes(&bytes), &ro, &ctx).unwrap();
    let r = back.scene.objects[0].beams.as_ref().unwrap();
    eprintln!(
        "foam 3MF: {} nodes, {} beams, {} bytes",
        r.nodes.len(),
        r.beams.len(),
        bytes.len()
    );
    assert_eq!(r.nodes.len(), beams.nodes.len());
    assert_eq!(r.beams.len(), beams.beams.len());
    for (a, b) in beams.beams.iter().zip(&r.beams) {
        assert_eq!((a.a, a.b), (b.a, b.b));
        assert_eq!(a.r_a.to_bits(), b.r_a.to_bits());
        assert_eq!(a.r_b.to_bits(), b.r_b.to_bits());
        assert_eq!((b.cap_a, b.cap_b), (BeamCap::Sphere, BeamCap::Sphere));
    }
    for (a, b) in beams.nodes.iter().zip(&r.nodes) {
        assert_eq!(a, b);
    }
}
