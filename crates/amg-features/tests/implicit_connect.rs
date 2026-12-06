//! IMP-10: Automated Modeling (`implicit.connect`) in a real `Document`, on the three reference
//! cases of `amg-implicit/tests/common/connect_cases.rs` (connect faces are face groups of mesh
//! bodies picked by `TopoRef`; obstacles are mesh bodies, and in case B an implicit sphere): the
//! S08 Done-when through the feature and `implicit.to_mesh` at 0.5 mm (touches every face,
//! gap ≤ 0.01 mm; clearance ≥ set value − 1 cell; watertight; < 10 s, asserted with
//! `AMG_STRICT_TIMING=1`), registration and JSON round trip, undo / redo, a parametric
//! clearance edit, save / load, and the input errors.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

#[path = "../../amg-implicit/tests/common/connect_cases.rs"]
mod connect_cases;

use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_core::Point3;
use amg_doc::naming::{BodyNaming, default_kernel, topo_ref_at};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document, Expr,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx, SaveOptions,
    TopoKind, TopoRef, load, save,
};
use amg_features::implicit::{
    ImplicitConnectFeature, ImplicitPrimitiveFeature, ImplicitToMeshFeature, PlacementParams,
    PrimitiveParams,
};
use amg_implicit::{MeshSdf, SdfGraph};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use amg_testkit::{TriSoup, metrics};
use connect_cases::{ConnectCase, face_gap, face_mesh};
use serde::{Deserialize, Serialize};

/// Cell of the Done-when meshes, mm.
const CELL: &str = "0.5 mm";
const CELL_MM: f64 = 0.5;

/// Test-only mesh body source with face-group naming (stands in for a mesh import).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Src {
    mesh: IndexedMesh,
}

impl Feature for Src {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let naming = BodyNaming::for_mesh(ctx.feature_id(), &self.mesh.groups, None);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.mesh.clone())),
                    naming: Some(naming),
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Src, "test.imp10_source", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

struct Fx {
    doc: Document,
}

impl Fx {
    fn new() -> Fx {
        amg_features::implicit::link();
        Fx {
            doc: Document::new("imp10"),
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

    fn computed(&self) -> Vec<FeatureId> {
        self.doc.last_run().unwrap().computed.clone()
    }

    fn face_ref(&self, body: BodyId, index: u32) -> TopoRef {
        topo_ref_at(
            &**self.doc.evaluated(),
            default_kernel(),
            body,
            TopoKind::FaceGroup,
            index,
        )
        .expect("the face is named")
    }

    fn first_param(&self, f: FeatureId) -> amg_doc::ParamId {
        let node = self.doc.design().timeline().node(f).unwrap().1;
        node.feature
            .get()
            .exprs()
            .into_iter()
            .find_map(|e| match e {
                Expr::Param(p) => Some(*p),
                Expr::Inline(_) => None,
            })
            .expect("a parameter")
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn exact(m: &IndexedMesh) -> MeshSdf {
    let s = MeshSpatial::build(
        Arc::new(m.clone()),
        &BvhOpts::default(),
        &JobCtx::detached(),
    )
    .unwrap();
    s.prepare_winding(&JobCtx::detached()).unwrap();
    MeshSdf::new(Arc::new(s), 30.0)
}

fn error(h: &Health) -> String {
    match h {
        Health::Error(d) => d.message.clone(),
        other => panic!("expected an error, got {other:?}"),
    }
}

/// A case as a document: one source feature per body and obstacle, the connect feature and
/// `implicit.to_mesh` of its body. `implicit_sphere`: case B's obstacle as an implicit
/// primitive instead of its tessellation.
struct Built {
    fx: Fx,
    bodies: Vec<FeatureId>,
    connect: FeatureId,
    to_mesh: FeatureId,
}

fn build(c: &ConnectCase, implicit_sphere: bool) -> Built {
    let mut fx = Fx::new();
    let bodies: Vec<FeatureId> = c
        .bodies
        .iter()
        .map(|m| fx.add(Src { mesh: m.clone() }))
        .collect();
    let obstacles: Vec<FeatureId> = if implicit_sphere {
        vec![fx.add(ImplicitPrimitiveFeature::placed(
            PrimitiveParams::sphere("12 mm"),
            PlacementParams::at(["0 mm", "0 mm", "22 mm"]),
        ))]
    } else {
        c.obstacles
            .iter()
            .map(|m| fx.add(Src { mesh: m.clone() }))
            .collect()
    };
    fx.recompute();
    let faces: Vec<TopoRef> = c
        .faces
        .iter()
        .map(|&(b, g)| fx.face_ref(body(bodies[b]), g.0))
        .collect();
    let feature = ImplicitConnectFeature::new(faces, obstacles.iter().map(|&o| body(o)).collect())
        .with_sizes(
            &format!("{} mm", c.clearance),
            &format!("{} mm", c.diameter),
            &format!("{} mm", c.smoothness),
        );
    let connect = fx.add(feature);
    let to_mesh = fx.add(ImplicitToMeshFeature::new(body(connect), CELL));
    Built {
        fx,
        bodies,
        connect,
        to_mesh,
    }
}

/// Every Done-when item of one case through the document.
fn check(c: &ConnectCase, implicit_sphere: bool) -> Built {
    let mut b = build(c, implicit_sphere);
    let t0 = Instant::now();
    b.fx.recompute();
    let t = t0.elapsed().as_secs_f64();
    assert_eq!(b.fx.health(b.connect), Health::Ok, "{}", c.name);
    assert_eq!(b.fx.health(b.to_mesh), Health::Ok, "{}", c.name);
    let m = b.fx.mesh(body(b.connect));
    let mm = metrics(soup(&m));
    assert!(m.face_count() > 0);
    assert_eq!(mm.boundary_edges, 0, "{}: closed", c.name);
    assert_eq!(mm.non_manifold_edges, 0, "{}: manifold", c.name);
    assert!(m.signed_volume() > 0.0, "{}: outward", c.name);
    let mut gaps = Vec::new();
    for (i, &(bi, g)) in c.faces.iter().enumerate() {
        let face = face_mesh(&c.bodies[bi], g);
        let (gap, near) = face_gap(&m, &face, 0.01);
        gaps.push(gap);
        assert!(
            gap <= 0.01 && near >= 3,
            "{}: face {}: gap {gap}, {near} vertices",
            c.name,
            i + 1
        );
    }
    let mut clear = Vec::new();
    for (k, ob) in c.obstacles.iter().enumerate() {
        let d = if implicit_sphere {
            m.positions
                .iter()
                .map(|q| (*q - Point3::new(0.0, 0.0, 22.0)).length() - 12.0)
                .fold(f64::INFINITY, f64::min)
        } else {
            let s = exact(ob);
            m.positions
                .iter()
                .map(|&q| s.signed(q))
                .fold(f64::INFINITY, f64::min)
        };
        clear.push(d);
        assert!(
            d >= c.clearance - CELL_MM,
            "{}: obstacle {}: {d} mm",
            c.name,
            k + 1
        );
    }
    eprintln!(
        "IMP-10 feature {}{}: recompute (prepare + connect + to_mesh {CELL}) {t:.3} s, {} tris, \
         gaps {gaps:?}, clearances {clear:?} (set {})",
        c.name,
        if implicit_sphere {
            " (implicit sphere)"
        } else {
            ""
        },
        m.face_count(),
        c.clearance
    );
    if strict_timing() {
        assert!(t < 10.0, "{}: {t} s (budget 10 s)", c.name);
    }
    b
}

// ----------------------------------------------------------------------------- tests

#[test]
fn connect_feature_is_registered_and_round_trips_through_json() {
    amg_features::implicit::link();
    let reg = amg_doc::try_registry().unwrap();
    assert_eq!(reg.get("implicit.connect").unwrap().version, 1);
    assert!(amg_features::dialog::registration("implicit.connect").is_some());
    let b = build(&connect_cases::bridge(), false);
    let node = b.fx.doc.design().timeline().node(b.connect).unwrap().1;
    let f = &node.feature;
    assert_eq!(f.kind(), "implicit.connect");
    let s = serde_json::to_string(f).unwrap();
    let back: FeatureBox = serde_json::from_str(&s).unwrap();
    assert!(!back.is_unknown(), "{s}");
    assert_eq!(&back, f);
    assert_eq!(serde_json::to_string(&back).unwrap(), s, "byte-identical");
    // Older files without the optional fields read with the defaults.
    let mut v: serde_json::Value = serde_json::from_str(&s).unwrap();
    let data = v
        .as_object_mut()
        .and_then(|o| o.values_mut().find_map(|x| x.as_object_mut()))
        .unwrap();
    data.remove("cover_faces");
    data.remove("obstacles");
    let old: FeatureBox = serde_json::from_value(v).unwrap();
    let old = old
        .get()
        .as_any()
        .downcast_ref::<ImplicitConnectFeature>()
        .unwrap();
    assert!(old.cover_faces && old.obstacles.is_empty());
}

#[test]
fn reference_case_a_bridge_through_the_feature() {
    check(&connect_cases::bridge(), false);
}

#[test]
fn reference_case_b_tripod_through_the_feature_with_an_implicit_obstacle() {
    check(&connect_cases::tripod(), true);
}

#[test]
fn reference_case_c_bracket_through_the_feature() {
    check(&connect_cases::bracket(), false);
}

/// Undo / redo, a parametric clearance edit (recomputes the connection and its mesh only) and
/// a save / load round trip.
#[test]
fn connect_is_undoable_parametric_and_saves() {
    let c = connect_cases::bracket();
    let mut b = check(&c, false);
    let bid = body(b.connect);
    let h0 = b.fx.mesh(bid).content_hash();
    let p = b.fx.first_param(b.connect);
    b.fx.doc
        .apply(Command::SetParamExpr {
            id: p,
            expr: "3 mm".to_owned(),
        })
        .unwrap();
    b.fx.recompute();
    let mut computed = b.fx.computed();
    computed.sort_unstable();
    let mut expected = vec![b.connect, b.to_mesh];
    expected.sort_unstable();
    assert_eq!(computed, expected, "clearance edit");
    assert!(!computed.contains(&b.bodies[0]));
    assert_eq!(b.fx.health(b.connect), Health::Ok);
    let h1 = b.fx.mesh(bid).content_hash();
    assert_ne!(h0, h1, "the edit changed the shape");
    // The larger clearance holds.
    for ob in &c.obstacles {
        let s = exact(ob);
        let d =
            b.fx.mesh(bid)
                .positions
                .iter()
                .map(|&q| s.signed(q))
                .fold(f64::INFINITY, f64::min);
        assert!(d >= 3.0 - CELL_MM, "{d}");
    }
    assert!(b.fx.doc.undo());
    b.fx.recompute();
    assert_eq!(b.fx.mesh(bid).content_hash(), h0, "undo");
    assert!(b.fx.doc.redo());
    b.fx.recompute();
    assert_eq!(b.fx.mesh(bid).content_hash(), h1, "redo");
    // Save / load: the stored feature round-trips and recomputes to the same mesh.
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("imp10");
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("bracket.amg");
    save(&file, &b.fx.doc.snapshot(), &SaveOptions::default()).unwrap();
    let mut reopened = Fx {
        doc: load(&file).unwrap().into_document(),
    };
    reopened.recompute();
    assert_eq!(reopened.health(b.connect), Health::Ok);
    assert_eq!(reopened.mesh(bid).content_hash(), h1, "reopened");
    let stored = |fx: &Fx| {
        serde_json::to_string(
            &fx.doc
                .design()
                .timeline()
                .node(b.connect)
                .unwrap()
                .1
                .feature,
        )
        .unwrap()
    };
    assert_eq!(stored(&reopened), stored(&b.fx));
}

/// Without `implicit.to_mesh` the result stays implicit (nothing is meshed by the feature).
#[test]
fn the_result_is_an_implicit_body() {
    let c = connect_cases::bridge();
    let mut fx = Fx::new();
    let ids: Vec<FeatureId> = c
        .bodies
        .iter()
        .chain(&c.obstacles)
        .map(|m| fx.add(Src { mesh: m.clone() }))
        .collect();
    fx.recompute();
    let faces = c
        .faces
        .iter()
        .map(|&(bi, g)| fx.face_ref(body(ids[bi]), g.0))
        .collect();
    let conn = fx.add(ImplicitConnectFeature::new(faces, vec![body(ids[2])]));
    fx.recompute();
    assert_eq!(fx.health(conn), Health::Ok);
    let g = fx.graph(body(conn));
    assert!(!g.bounds().is_empty());
    // Solid just in front of each face centre, empty inside the obstacle.
    assert!(g.eval(Point3::new(-39.5, 0.0, 10.0)) < 0.0);
    assert!(g.eval(Point3::new(39.5, 0.0, 10.0)) < 0.0);
    assert!(g.eval(Point3::new(0.0, 0.0, 10.0)) > 0.0);
}

#[test]
fn bad_inputs_report_their_field() {
    let c = connect_cases::bridge();
    let mut fx = Fx::new();
    let ids: Vec<FeatureId> = c
        .bodies
        .iter()
        .chain(&c.obstacles)
        .map(|m| fx.add(Src { mesh: m.clone() }))
        .collect();
    fx.recompute();
    let f0 = fx.face_ref(body(ids[0]), c.faces[0].1.0);
    let f1 = fx.face_ref(body(ids[1]), c.faces[1].1.0);
    let one = fx.add(ImplicitConnectFeature::new(vec![f0.clone()], Vec::new()));
    // A face body listed as an obstacle is refused when the feature is added (`validate`).
    let root = fx.doc.design().root();
    let refused = fx.doc.apply(Command::AddFeature {
        at: None,
        feature: FeatureBox::new(ImplicitConnectFeature::new(
            vec![f0.clone(), f1.clone()],
            vec![body(ids[0])],
        )),
        context: root,
        name: None,
    });
    let e = format!("{:?}", refused.expect_err("refused"));
    assert!(e.contains("cannot also be an obstacle"), "{e}");
    let neg = fx.add(
        ImplicitConnectFeature::new(vec![f0.clone(), f1.clone()], Vec::new())
            .with_sizes("2 mm", "-1 mm", "3 mm"),
    );
    let closed = fx.add(
        ImplicitConnectFeature::new(vec![f0, f1], vec![body(ids[2])])
            .with_sizes("35 mm", "6 mm", "3 mm"),
    );
    fx.recompute();
    let e = error(&fx.health(one));
    assert!(e.contains("at least two faces"), "{e}");
    let e = error(&fx.health(neg));
    assert!(e.contains("greater than zero"), "{e}");
    let e = error(&fx.health(closed));
    assert!(e.contains("face 1"), "{e}");
}
