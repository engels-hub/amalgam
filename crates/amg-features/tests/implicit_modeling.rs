//! IMP-08: the implicit modeling features `implicit.from_body`, `implicit.combine`,
//! `implicit.shell`, `implicit.offset` and `implicit.to_mesh` in a real `Document`:
//! registration and JSON round trips, undo/redo and parametric edits, health, the Done-when
//! measurements (smooth-union Monte Carlo volume, field-driven shell thickness, watertight
//! `to_mesh`, cross-type inputs staying implicit) and the goldens
//! `tests/golden/implicit/imp08_*.toml`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    missing_docs,
    reason = "tests"
)]

use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_core::{Aabb3, Point3, Vec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document, Expr,
    Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::implicit::{
    FieldParam, ImplicitCombineFeature, ImplicitFromBodyFeature, ImplicitOffsetFeature,
    ImplicitPrimitiveFeature, ImplicitShellFeature, ImplicitToMeshFeature, MeshCache, OutputMode,
    PlacementParams, PrimitiveParams, RampParams, ThicknessParam,
};
use amg_implicit::{
    GraphBuilder, LatticeNode, Node, Primitive, Scalar, SdfGraph, StrutCell, UnitCell,
};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_mesh::{BoolOp, IndexedMesh, ShellSide};
use amg_testkit::{TriSoup, assert_golden, metrics, shapes};
use serde::{Deserialize, Serialize};

// ----------------------------------------------------------------------------- fixtures

/// Test-only body source: a mesh body, or the cubic strut lattice of [`lattice_graph`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
enum Source {
    Mesh(IndexedMesh),
    Lattice,
}

/// Cubic strut lattice: cell, strut diameter, and the half size of the box it fills.
const LATTICE_CELL: f64 = 5.0;
const LATTICE_D: f64 = 1.6;
const LATTICE_HALF: f64 = 10.0;

/// Cubic struts (cell 5 mm, diameter 1.6 mm, on the world grid) ∩ the box `±10 mm`.
fn lattice_graph() -> SdfGraph {
    let mut b = GraphBuilder::new();
    let lat = b
        .add(Node::Lattice(LatticeNode::strut(
            Arc::new(UnitCell::builtin(StrutCell::Cubic)),
            LATTICE_CELL,
            Scalar::Const(LATTICE_D),
        )))
        .unwrap();
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::splat(LATTICE_HALF),
            corner_r: 0.0,
        }))
        .unwrap();
    let root = b
        .add(Node::Bool {
            op: BoolOp::Intersection,
            a: lat,
            b: bx,
            blend: 0.0,
        })
        .unwrap();
    b.finish(root).unwrap()
}

impl Feature for Source {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let geom = match self {
            Source::Mesh(m) => BodyGeom::Mesh(Arc::new(m.clone())),
            Source::Lattice => BodyGeom::Implicit(Arc::new(lattice_graph())),
        };
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming: None },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Source, "test.imp08_source", version = 1);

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
            doc: Document::new("imp08"),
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

    /// The first model parameter of the stored feature `f`.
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

    fn set_param(&mut self, p: amg_doc::ParamId, src: &str) {
        self.doc
            .apply(Command::SetParamExpr {
                id: p,
                expr: src.to_owned(),
            })
            .unwrap();
    }
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn sphere(r: &str, at: [&str; 3]) -> ImplicitPrimitiveFeature {
    ImplicitPrimitiveFeature::placed(PrimitiveParams::sphere(r), PlacementParams::at(at))
}

fn icosphere(center: Point3, radius: f64, sub: u32) -> IndexedMesh {
    let s = shapes::icosphere(center, radius, sub);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

/// A closed cylinder on Z: radius `r`, `z0..z1`, `n` segments (outward triangles).
fn cylinder_mesh(r: f64, z0: f64, z1: f64, n: u32) -> IndexedMesh {
    let mut p = Vec::new();
    for z in [z0, z1] {
        for i in 0..n {
            let a = std::f64::consts::TAU * f64::from(i) / f64::from(n);
            p.push(Point3::new(r * a.cos(), r * a.sin(), z));
        }
    }
    let (cb, ct) = (2 * n, 2 * n + 1);
    p.push(Point3::new(0.0, 0.0, z0));
    p.push(Point3::new(0.0, 0.0, z1));
    let mut t = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        t.push([i, j, n + j]);
        t.push([i, n + j, n + i]);
        t.push([cb, j, i]);
        t.push([ct, n + i, n + j]);
    }
    IndexedMesh::new(p, t).unwrap()
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn watertight(m: &IndexedMesh) -> bool {
    let mm = metrics(soup(m));
    m.face_count() > 0 && mm.boundary_edges == 0 && mm.non_manifold_edges == 0
}

/// Deterministic uniform points in `b` (splitmix64).
fn points(b: &Aabb3, n: usize, seed: u64) -> Vec<Point3> {
    let mut s = seed;
    let mut next = move || {
        s = s.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    };
    let size = b.size();
    (0..n)
        .map(|_| b.min + Vec3::new(next() * size.x, next() * size.y, next() * size.z))
        .collect()
}

fn box_volume(b: &Aabb3) -> f64 {
    let s = b.size();
    s.x * s.y * s.z
}

/// Monte Carlo volume of `inside` over `b` and its standard error.
fn mc_volume(b: &Aabb3, pts: &[Point3], inside: &[bool]) -> (f64, f64) {
    let n = pts.len() as f64;
    let k = inside.iter().filter(|&&i| i).count() as f64;
    let p = k / n;
    let v = box_volume(b);
    (p * v, v * (p * (1.0 - p) / n).sqrt())
}

fn graph_inside(g: &SdfGraph, pts: &[Point3]) -> Vec<bool> {
    let mut d = vec![0.0; pts.len()];
    g.eval_batch(pts, &mut d);
    d.into_iter().map(|v| v < 0.0).collect()
}

// ----------------------------------------------------------------------------- registration

#[test]
fn every_imp08_feature_is_registered_and_round_trips_through_json() {
    amg_features::implicit::link();
    let reg = amg_doc::try_registry().unwrap();
    let b = |n| BodyId {
        origin: FeatureId(n),
        slot: 0,
    };
    let graded = ThicknessParam::graded(
        FieldParam::Expression("0.5 + z/40".into()),
        RampParams::linear(["0 mm", "40 mm"], ["1 mm", "2 mm"]).smooth(),
    );
    let features: Vec<FeatureBox> = vec![
        FeatureBox::new(ImplicitFromBodyFeature::new(b(1))),
        FeatureBox::new(ImplicitFromBodyFeature {
            body: Some(b(1)),
            band: Some(Expr::Inline("3 mm".into())),
            output: OutputMode::NewBody,
        }),
        FeatureBox::new(ImplicitCombineFeature::new(
            b(1),
            vec![b(2), b(3)],
            BoolOp::Difference,
            "1.5 mm",
        )),
        FeatureBox::new(ImplicitShellFeature {
            body: Some(b(1)),
            thickness: graded.clone(),
            side: ShellSide::Both,
            output: OutputMode::NewBody,
        }),
        FeatureBox::new(ImplicitOffsetFeature::new(
            b(1),
            ThicknessParam::graded(
                FieldParam::DistanceToBody(b(4)),
                RampParams::linear(["0 mm", "10 mm"], ["-1 mm", "1 mm"]),
            ),
        )),
        FeatureBox::new(ImplicitOffsetFeature::new(
            b(1),
            ThicknessParam::uniform("2 mm"),
        )),
        FeatureBox::new(ImplicitToMeshFeature::new(b(1), "0.3 mm")),
    ];
    let kinds: Vec<&str> = features.iter().map(|f| f.kind()).collect();
    for kind in [
        "implicit.from_body",
        "implicit.combine",
        "implicit.shell",
        "implicit.offset",
        "implicit.to_mesh",
    ] {
        assert_eq!(reg.get(kind).unwrap().version, 1, "{kind}");
        assert!(kinds.contains(&kind), "{kind}");
        assert!(amg_features::dialog::registration(kind).is_some(), "{kind}");
    }
    for f in features {
        let s = serde_json::to_string(&f).unwrap();
        let back: FeatureBox = serde_json::from_str(&s).unwrap();
        assert!(!back.is_unknown(), "{s}");
        assert_eq!(back, f);
        assert_eq!(serde_json::to_string(&back).unwrap(), s, "byte-identical");
    }
}

// ----------------------------------------------------------------------------- undo, params

/// The whole chain: mesh → from_body → combine (smooth) → offset → shell → to_mesh. Editing a
/// parameter of each feature recomputes that feature and the ones after it only; undo and redo
/// restore the exact graph hashes and the mesh.
#[test]
fn every_feature_is_undoable_and_parametric() {
    let mut fx = Fx::new();
    let m = fx.add(Source::Mesh(icosphere(Point3::ZERO, 10.0, 4)));
    let fb = fx.add(ImplicitFromBodyFeature {
        band: Some(Expr::Inline("6 mm".into())),
        ..ImplicitFromBodyFeature::new(body(m))
    });
    let s = fx.add(sphere("6 mm", ["9 mm", "0 mm", "0 mm"]));
    let c = fx.add(ImplicitCombineFeature::new(
        body(m),
        vec![body(s)],
        BoolOp::Union,
        "2 mm",
    ));
    let o = fx.add(ImplicitOffsetFeature::new(
        body(m),
        ThicknessParam::uniform("1 mm"),
    ));
    let sh = fx.add(ImplicitShellFeature::new(
        body(m),
        ThicknessParam::uniform("2 mm"),
    ));
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(m), "0.5 mm")
    });
    fx.recompute();
    for f in [m, fb, s, c, o, sh, tm] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    assert!(
        fx.doc.evaluated().body(body(s)).is_none(),
        "the tool was consumed"
    );
    let h0 = fx.graph(body(m)).hash();
    let mesh0 = fx.mesh(body(tm));
    assert!(watertight(&mesh0));

    // Each feature's first parameter: that feature and the ones after it recompute.
    let cases = [
        (fb, "8 mm", vec![fb, c, o, sh, tm]),
        (c, "3 mm", vec![c, o, sh, tm]),
        (o, "1.5 mm", vec![o, sh, tm]),
        (sh, "2.5 mm", vec![sh, tm]),
        (tm, "0.6 mm", vec![tm]),
    ];
    let mut hashes = vec![h0];
    for (f, value, expected) in &cases {
        let p = fx.first_param(*f);
        fx.set_param(p, value);
        fx.recompute();
        assert_eq!(&fx.computed(), expected, "edit of {f:?}");
        hashes.push(fx.graph(body(m)).hash());
    }
    // The graph changed with every edit before to_mesh, not with the to_mesh edit.
    for w in hashes[..5].windows(2) {
        assert_ne!(w[0], w[1]);
    }
    assert_eq!(hashes[4], hashes[5]);
    // Undo all five edits: back to the first graph and an identical mesh, from the cache.
    for _ in 0..5 {
        assert!(fx.doc.undo());
    }
    fx.recompute();
    assert_eq!(fx.graph(body(m)).hash(), h0, "undo: exact graph hash");
    assert_eq!(*fx.mesh(body(tm)), *mesh0, "undo: same mesh");
    assert!(fx.computed().is_empty(), "{:?}", fx.computed());
    for _ in 0..5 {
        assert!(fx.doc.redo());
    }
    fx.recompute();
    assert_eq!(
        fx.graph(body(m)).hash(),
        hashes[5],
        "redo: exact graph hash"
    );
    // Undo of an add removes the feature's effect (to_mesh's new body).
    for _ in 0..5 {
        assert!(fx.doc.undo());
    }
    assert!(fx.doc.undo());
    fx.recompute();
    assert!(fx.doc.evaluated().body(body(tm)).is_none());
    assert!(fx.doc.redo());
    fx.recompute();
    assert_eq!(*fx.mesh(body(tm)), *mesh0);
}

// ----------------------------------------------------------------------------- health

fn error_field(h: &Health) -> String {
    match h {
        Health::Error(d) => d.message.clone(),
        other => panic!("expected an error, got {other:?}"),
    }
}

#[test]
fn every_feature_reports_its_health() {
    let mut fx = Fx::new();
    // An open mesh (a sphere with one triangle removed) converts with a warning.
    let mut open = icosphere(Point3::ZERO, 10.0, 3);
    open.tris.pop();
    let open = IndexedMesh::new(open.positions, open.tris).unwrap();
    let om = fx.add(Source::Mesh(open));
    let fo = fx.add(ImplicitFromBodyFeature::new(body(om)));
    // A small band: an offset beyond it is an input error naming the distance.
    let m = fx.add(Source::Mesh(icosphere(Point3::ZERO, 10.0, 3)));
    let fb = fx.add(ImplicitFromBodyFeature {
        band: Some(Expr::Inline("2 mm".into())),
        ..ImplicitFromBodyFeature::new(body(m))
    });
    let far = fx.add(ImplicitOffsetFeature {
        output: OutputMode::NewBody,
        ..ImplicitOffsetFeature::new(body(m), ThicknessParam::uniform("3 mm"))
    });
    // Converting an implicit body again is refused.
    let again = fx.add(ImplicitFromBodyFeature::new(body(m)));
    // Disjoint intersect: empty result, a warning.
    let a = fx.add(sphere("2 mm", ["0 mm", "0 mm", "0 mm"]));
    let b = fx.add(sphere("2 mm", ["50 mm", "0 mm", "0 mm"]));
    let disjoint = fx.add(ImplicitCombineFeature {
        keep_tools: true,
        ..ImplicitCombineFeature::new(body(a), vec![body(b)], BoolOp::Intersection, "0 mm")
    });
    // A formula that does not parse: input error on the expression, with its characters.
    let s = fx.add(sphere("10 mm", ["0 mm", "0 mm", "40 mm"]));
    let bad = fx.add(ImplicitShellFeature::new(
        body(s),
        ThicknessParam::graded(
            FieldParam::Expression("1 + sin(q)".into()),
            RampParams::linear(["0 mm", "1 mm"], ["1 mm", "2 mm"]),
        ),
    ));
    // A thickness ramp reaching zero is refused.
    let zero = fx.add(ImplicitShellFeature {
        output: OutputMode::NewBody,
        ..ImplicitShellFeature::new(
            body(s),
            ThicknessParam::graded(
                FieldParam::Expression("z".into()),
                RampParams::linear(["0 mm", "1 mm"], ["0 mm", "2 mm"]),
            ),
        )
    });
    // to_mesh of a mesh body, and with a cell far too small.
    let mesh_body = fx.add(Source::Mesh(icosphere(Point3::ZERO, 5.0, 2)));
    let tm_mesh = fx.add(ImplicitToMeshFeature::new(body(mesh_body), "0.5 mm"));
    let tm_tiny = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(s), "0.001 mm")
    });
    fx.recompute();

    let Health::Warning(w) = fx.health(fo) else {
        panic!("{:?}", fx.health(fo))
    };
    assert!(w[0].message.contains("not closed"), "{w:?}");
    assert_eq!(fx.health(fb), Health::Ok);
    let e = error_field(&fx.health(far));
    assert!(e.contains("distance") && e.contains("band"), "{e}");
    assert!(error_field(&fx.health(again)).contains("already implicit"));
    let Health::Warning(w) = fx.health(disjoint) else {
        panic!("{:?}", fx.health(disjoint))
    };
    assert!(w[0].message.contains("empty"), "{w:?}");
    let e = error_field(&fx.health(bad));
    assert!(
        e.contains("expression") && e.contains("characters 9-9"),
        "{e}"
    );
    assert!(error_field(&fx.health(zero)).contains("thickness"));
    assert!(error_field(&fx.health(tm_mesh)).contains("body"));
    assert!(error_field(&fx.health(tm_tiny)).contains("cell_size"));
    println!(
        "IMP-08 health: far offset: {}",
        error_field(&fx.health(far))
    );
    println!(
        "IMP-08 health: bad formula: {}",
        error_field(&fx.health(bad))
    );
}

// ----------------------------------------------------------------------------- Done-when

/// Polynomial smooth min of `amg-implicit` (Quilez), written out independently.
fn smin(a: f64, b: f64, k: f64) -> f64 {
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

/// Smooth union of two r = 10 mm spheres (blend 2 mm): the meshed volume matches a Monte Carlo
/// volume of the analytic field within 0.5 %.
#[test]
fn golden_smooth_union_of_two_spheres_matches_monte_carlo() {
    let mut fx = Fx::new();
    let a = fx.add(sphere("10 mm", ["0 mm", "0 mm", "0 mm"]));
    let b = fx.add(sphere("10 mm", ["16 mm", "0 mm", "0 mm"]));
    let c = fx.add(ImplicitCombineFeature::new(
        body(a),
        vec![body(b)],
        BoolOp::Union,
        "2 mm",
    ));
    let t = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(a), "0.2 mm")
    });
    let t0 = Instant::now();
    fx.recompute();
    let t_all = t0.elapsed();
    assert_eq!(fx.health(c), Health::Ok);
    assert_eq!(fx.health(t), Health::Ok);
    let g = fx.graph(body(a));
    let mesh = fx.mesh(body(t));
    assert!(watertight(&mesh));
    let v_mesh = mesh.signed_volume();

    let bx = Aabb3::new(
        Point3::new(-11.0, -11.0, -11.0),
        Point3::new(27.0, 11.0, 11.0),
    );
    let n = 4_000_000;
    let pts = points(&bx, n, 0x1808);
    let c1 = Point3::new(16.0, 0.0, 0.0);
    let analytic: Vec<bool> = pts
        .iter()
        .map(|p| smin(p.length() - 10.0, (*p - c1).length() - 10.0, 2.0) < 0.0)
        .collect();
    let (v_mc, se) = mc_volume(&bx, &pts, &analytic);
    let rel = (v_mesh - v_mc).abs() / v_mc;
    // The field itself, on the same points: identical signs except at round-off.
    let field = graph_inside(&g, &pts);
    let differ = field.iter().zip(&analytic).filter(|(a, b)| a != b).count();
    println!(
        "IMP-08 DW smooth union: mesh volume {v_mesh:.3} mm³ ({} triangles), Monte Carlo \
         {v_mc:.3} ± {se:.3} mm³ (n = {n}), rel {:.4} %; graph vs analytic signs differ at \
         {differ} of {n} points; recompute (combine + to_mesh at 0.2 mm) {t_all:?}",
        mesh.face_count(),
        rel * 100.0
    );
    assert!(rel < 0.005, "{rel}");
    assert!(differ <= n / 100_000, "{differ}");
    assert_golden!("implicit", "imp08_combine_smooth_union", soup(&mesh));
}

/// A field-driven shell (inside, `t = ramp(z)`: 1 → 3 mm over z ∈ [−20, 20]) of an r = 20 mm
/// sphere: at every inner-wall vertex the measured wall (distance to the outer surface) is
/// within ±1 cell of `t` there.
#[test]
fn golden_field_driven_shell_thickness_follows_the_field_within_a_cell() {
    let mut fx = Fx::new();
    let s = fx.add(sphere("20 mm", ["0 mm", "0 mm", "0 mm"]));
    let sh = fx.add(ImplicitShellFeature::new(
        body(s),
        ThicknessParam::graded(
            FieldParam::Expression("z".into()),
            RampParams::linear(["-20 mm", "20 mm"], ["1 mm", "3 mm"]),
        ),
    ));
    let h = 0.25;
    // Raw dual contouring (every vertex is a field sample of the surface).
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        decimate: false,
        ..ImplicitToMeshFeature::new(body(s), "0.25 mm")
    });
    let t0 = Instant::now();
    fx.recompute();
    let t_all = t0.elapsed();
    assert_eq!(fx.health(sh), Health::Ok);
    // The raw extraction of a thin wall can keep a few intersecting pairs after IMP-04's
    // relaxation; that is the only acceptable warning.
    match fx.health(tm) {
        Health::Ok => {}
        Health::Warning(w) => {
            assert!(
                w.iter().all(|d| d.message.contains("intersecting")),
                "{w:?}"
            );
            println!("IMP-08 DW shell: to_mesh health warning {:?}", w[0].message);
        }
        other => panic!("{other:?}"),
    }
    let mesh = fx.mesh(body(tm));
    assert!(watertight(&mesh));
    let t = |z: f64| 1.0 + 2.0 * ((z + 20.0) / 40.0).clamp(0.0, 1.0);
    let (mut n, mut worst, mut sum) = (0usize, 0.0f64, 0.0);
    let mut used = vec![false; mesh.positions.len()];
    for tri in &mesh.tris {
        for &i in tri {
            used[i as usize] = true;
        }
    }
    for (p, _) in mesh.positions.iter().zip(&used).filter(|(_, u)| **u) {
        let r = p.length();
        if r > 20.0 - 0.5 {
            continue; // outer wall
        }
        let measured = 20.0 - r;
        let err = (measured - t(p.z)).abs();
        worst = worst.max(err);
        sum += err;
        n += 1;
    }
    println!(
        "IMP-08 DW shell: {n} inner-wall vertices, |measured − t(field)| worst {worst:.4} mm \
         ({:.3} cells), mean {:.4} mm; {} triangles; recompute (shell + to_mesh at {h} mm) \
         {t_all:?}",
        worst / h,
        sum / n as f64,
        mesh.face_count()
    );
    assert!(n > 1000);
    assert!(worst <= h, "{worst}");
    assert_golden!("implicit", "imp08_shell_graded_z", soup(&mesh));
}

/// The analytic cubic strut lattice ∩ box (the reference of [`lattice_graph`]).
fn lattice_inside(p: Point3) -> bool {
    let f = |v: f64| {
        let r = v.rem_euclid(LATTICE_CELL);
        r.min(LATTICE_CELL - r)
    };
    let (x, y, z) = (f(p.x), f(p.y), f(p.z));
    let line = x.hypot(y).min(y.hypot(z)).min(x.hypot(z));
    line < 0.5 * LATTICE_D
        && p.x.abs() < LATTICE_HALF
        && p.y.abs() < LATTICE_HALF
        && p.z.abs() < LATTICE_HALF
}

/// Lattice minus a cylinder (QUESTIONS #63): the result stays implicit, nothing is meshed for
/// it, and its Monte Carlo volume matches the analytic reference within 1 %. `cyl` is the
/// cylinder's (radius, z0, z1) on the Z axis.
fn lattice_minus_cylinder(fx: &mut Fx, tool: FeatureId, cyl: (f64, f64, f64), label: &str) {
    let lat = fx.add(Source::Lattice);
    let stats0 = MeshCache::shared().stats();
    let c = fx.add(ImplicitCombineFeature::new(
        body(lat),
        vec![body(tool)],
        BoolOp::Difference,
        "0 mm",
    ));
    let t0 = Instant::now();
    fx.recompute();
    let t_combine = t0.elapsed();
    assert_eq!(fx.health(c), Health::Ok, "{label}");
    let g = fx.graph(body(lat));
    assert!(
        g.nodes().iter().any(|n| matches!(n, Node::MeshSdf(_))),
        "{label}: the tool enters as a MeshSdf"
    );
    assert!(
        fx.doc.evaluated().body(body(tool)).is_none(),
        "tool consumed"
    );
    assert_eq!(
        MeshCache::shared().stats(),
        stats0,
        "{label}: no mesh was built for the result"
    );

    let bx = Aabb3::new(Point3::splat(-LATTICE_HALF), Point3::splat(LATTICE_HALF));
    let n = 4_000_000;
    let (r, z0, z1) = cyl;
    let reference = |p: &Point3| {
        let in_cyl = p.x.hypot(p.y) < r && p.z > z0 && p.z < z1;
        lattice_inside(*p) && !in_cyl
    };
    let pts_ref = points(&bx, n, 0xa11ce);
    let (v_ref, se_ref) = mc_volume(
        &bx,
        &pts_ref,
        &pts_ref.iter().map(reference).collect::<Vec<_>>(),
    );
    let t1 = Instant::now();
    let pts = points(&bx, n, 0xb0b);
    let inside = graph_inside(&g, &pts);
    let t_eval = t1.elapsed();
    let (v, se) = mc_volume(&bx, &pts, &inside);
    let same: Vec<bool> = pts.iter().map(reference).collect();
    let differ = inside.iter().zip(&same).filter(|(a, b)| a != b).count();
    let rel = (v - v_ref).abs() / v_ref;
    println!(
        "IMP-08 DW cross-type ({label}): result volume {v:.2} ± {se:.2} mm³ (Monte Carlo of the \
         graph), reference {v_ref:.2} ± {se_ref:.2} mm³, rel {:.3} %; same points: signs \
         differ at {differ} of {n}; combine recompute {t_combine:?}, {n} graph evaluations \
         {t_eval:?}",
        rel * 100.0
    );
    assert!(rel < 0.01, "{label}: {rel}");

    // Meshing happens only on demand: to_mesh gives a watertight mesh body.
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(lat), "0.25 mm")
    });
    let t2 = Instant::now();
    fx.recompute();
    let t_mesh = t2.elapsed();
    let mesh = fx.mesh(body(tm));
    assert!(watertight(&mesh), "{label}");
    assert!(matches!(fx.geom(body(lat)), BodyGeom::Implicit(_)));
    let rel_mesh = (mesh.signed_volume() - v_ref).abs() / v_ref;
    println!(
        "IMP-08 DW cross-type ({label}): to_mesh at 0.25 mm {t_mesh:?}, {} triangles, \
         watertight, volume {:.2} mm³ (rel {:.3} % to the reference); health {:?}",
        mesh.face_count(),
        mesh.signed_volume(),
        rel_mesh * 100.0,
        fx.health(tm)
    );
    assert!(rel_mesh < 0.02, "{label}: {rel_mesh}");
}

#[test]
fn lattice_minus_a_mesh_cylinder_stays_implicit_and_matches_monte_carlo() {
    let mut fx = Fx::new();
    let cyl = fx.add(Source::Mesh(cylinder_mesh(6.0, -15.0, 15.0, 256)));
    lattice_minus_cylinder(&mut fx, cyl, (6.0, -15.0, 15.0), "mesh cylinder");
}

#[cfg(feature = "occt")]
#[test]
fn lattice_minus_a_solid_cylinder_stays_implicit_and_matches_monte_carlo() {
    use amg_features::solid::{CylinderPrim, OpTarget, PrimitiveFrame};
    let mut fx = Fx::new();
    let cyl = fx.add(CylinderPrim::new(
        PrimitiveFrame::xy(),
        "6 mm",
        "30 mm",
        OpTarget::default(),
    ));
    fx.recompute();
    assert_eq!(fx.health(cyl), Health::Ok);
    let BodyGeom::Solid(shape) = fx.geom(body(cyl)) else {
        panic!("solid")
    };
    let bb = shape.brep().unwrap().bbox();
    println!("IMP-08 solid cylinder bbox {bb:?}");
    assert!((bb.max.x - 6.0).abs() < 1e-6 && (bb.min.x + 6.0).abs() < 1e-6);
    lattice_minus_cylinder(&mut fx, cyl, (6.0, bb.min.z, bb.max.z), "solid cylinder");
}

// ----------------------------------------------------------------------------- goldens

/// Implicit from Body of a mesh, then Implicit to Mesh: the round trip is watertight and close
/// to the input (golden `imp08_from_body_icosphere`).
#[test]
fn golden_from_body_then_to_mesh() {
    let mut fx = Fx::new();
    let input = icosphere(Point3::new(1.0, 2.0, 3.0), 12.0, 4);
    let m = fx.add(Source::Mesh(input.clone()));
    let fb = fx.add(ImplicitFromBodyFeature::new(body(m)));
    let tm = fx.add(ImplicitToMeshFeature {
        decimate: false,
        ..ImplicitToMeshFeature::new(body(m), "0.4 mm")
    });
    fx.recompute();
    assert_eq!(fx.health(fb), Health::Ok);
    assert_eq!(fx.health(tm), Health::Ok);
    let mesh = fx.mesh(body(m));
    assert!(watertight(&mesh));
    let rel = (mesh.signed_volume() - input.signed_volume()).abs() / input.signed_volume();
    println!(
        "IMP-08 from_body → to_mesh: input {:.2} mm³, output {:.2} mm³ (rel {:.4} %), {} \
         triangles",
        input.signed_volume(),
        mesh.signed_volume(),
        rel * 100.0,
        mesh.face_count()
    );
    assert!(rel < 0.005, "{rel}");
    assert_golden!("implicit", "imp08_from_body_icosphere", soup(&mesh));
}

/// Offset of a box by +2 mm (rounded edges) and by a field (`x`-ramp −1 → 2 mm).
#[test]
fn golden_offsets_uniform_and_field_driven() {
    let mut fx = Fx::new();
    let a = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::cuboid([
        "20 mm", "20 mm", "20 mm",
    ])));
    let o = fx.add(ImplicitOffsetFeature::new(
        body(a),
        ThicknessParam::uniform("2 mm"),
    ));
    let b = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::cuboid([
        "20 mm", "20 mm", "20 mm",
    ])));
    let og = fx.add(ImplicitOffsetFeature::new(
        body(b),
        ThicknessParam::graded(
            FieldParam::Expression("x".into()),
            RampParams::linear(["-10 mm", "10 mm"], ["-1 mm", "2 mm"]),
        ),
    ));
    let ta = fx.add(ImplicitToMeshFeature::new(body(a), "0.5 mm"));
    let tb = fx.add(ImplicitToMeshFeature::new(body(b), "0.5 mm"));
    fx.recompute();
    for f in [o, og, ta, tb] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    let ma = fx.mesh(body(a));
    let mb = fx.mesh(body(b));
    assert!(watertight(&ma) && watertight(&mb));
    // Uniform: box 24³ with edges rounded by 2 mm (Minkowski sum with a ball).
    let pi = std::f64::consts::PI;
    let exact = 20f64.powi(3) + 6.0 * 400.0 * 2.0 + 3.0 * 20.0 * pi * 4.0 + 4.0 / 3.0 * pi * 8.0;
    let rel = (ma.signed_volume() - exact).abs() / exact;
    let bb = metrics(soup(&mb)).bbox;
    println!(
        "IMP-08 offsets: uniform +2 mm volume {:.2} vs exact {exact:.2} (rel {:.4} %); graded \
         bbox x {:.3} .. {:.3} (expected −9.130 .. 12)",
        ma.signed_volume(),
        rel * 100.0,
        bb.min.x,
        bb.max.x
    );
    assert!(rel < 0.005, "{rel}");
    // The field is read at the surface point: -x - 10 = -1 + 3 (x + 10) / 20 gives
    // x = -10 + 1 / 1.15; beyond x = 10 the ramp is clamped at 2 mm.
    let min_x = -10.0 + 1.0 / 1.15;
    assert!((bb.min.x - min_x).abs() < 0.05 && (bb.max.x - 12.0).abs() < 0.05);
    assert_golden!("implicit", "imp08_offset_uniform", soup(&ma));
    assert_golden!("implicit", "imp08_offset_graded_x", soup(&mb));
}

/// Shell of a torus by distance to a body (thicker near a sphere), and a sharp to_mesh of a
/// box (golden `imp08_to_mesh_box_sharp`: corners within a small fraction of the cell).
#[test]
fn golden_shell_by_distance_and_sharp_to_mesh() {
    let mut fx = Fx::new();
    let tor = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::torus(
        "15 mm", "5 mm",
    )));
    let near = fx.add(sphere("1 mm", ["20 mm", "0 mm", "0 mm"]));
    let sh = fx.add(ImplicitShellFeature {
        side: ShellSide::Inside,
        output: OutputMode::Replace,
        body: Some(body(tor)),
        thickness: ThicknessParam::graded(
            FieldParam::DistanceToBody(body(near)),
            RampParams::linear(["0 mm", "30 mm"], ["2.5 mm", "0.8 mm"]),
        ),
    });
    let ts = fx.add(ImplicitToMeshFeature::new(body(tor), "0.3 mm"));
    let bx = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::cuboid([
        "20 mm", "10 mm", "6 mm",
    ])));
    let tb = fx.add(ImplicitToMeshFeature::new(body(bx), "0.5 mm"));
    fx.recompute();
    for f in [sh, ts, tb] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    let ms = fx.mesh(body(tor));
    let mb = fx.mesh(body(bx));
    assert!(watertight(&ms) && watertight(&mb));
    let bb = metrics(soup(&mb)).bbox;
    let corner = (bb.max - Point3::new(10.0, 5.0, 3.0))
        .abs()
        .max_element()
        .max((bb.min + Point3::new(10.0, 5.0, 3.0)).abs().max_element());
    println!(
        "IMP-08 sharp to_mesh: box bbox error {corner:.2e} mm, {} triangles; shell by distance: \
         {} triangles, volume {:.2} mm³",
        mb.face_count(),
        ms.face_count(),
        ms.signed_volume()
    );
    assert!(corner < 0.01, "{corner}");
    assert_golden!("implicit", "imp08_shell_distance_torus", soup(&ms));
    assert_golden!("implicit", "imp08_to_mesh_box_sharp", soup(&mb));
}

// ----------------------------------------------------------------------------- busy costs

/// The slow steps, timed: Implicit from Body of an 80 k-triangle mesh (spatial index) and
/// Convert to Mesh of the result. Both run in the recompute job (progress + cancel), so the
/// UI shows the busy feedback; the numbers go into the report.
#[test]
fn slow_steps_run_as_jobs_and_are_timed() {
    let mut fx = Fx::new();
    let m = fx.add(Source::Mesh(icosphere(Point3::ZERO, 50.0, 6)));
    let fb = fx.add(ImplicitFromBodyFeature::new(body(m)));
    let t0 = Instant::now();
    fx.recompute();
    let t_from = t0.elapsed();
    assert_eq!(fx.health(fb), Health::Ok);
    let raw = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        decimate: false,
        ..ImplicitToMeshFeature::new(body(m), "0.5 mm")
    });
    let t1 = Instant::now();
    fx.recompute();
    let t_raw = t1.elapsed();
    let tm = fx.add(ImplicitToMeshFeature::new(body(m), "0.5 mm"));
    let t2 = Instant::now();
    fx.recompute();
    let t_mesh = t2.elapsed();
    assert_eq!(fx.health(raw), Health::Ok);
    assert_eq!(fx.health(tm), Health::Ok);
    let mesh = fx.mesh(body(m));
    let raw_mesh = fx.mesh(body(raw));
    println!(
        "IMP-08 costs: from_body of a {}-triangle mesh {t_from:?}; to_mesh at 0.5 mm of the \
         r = 50 mm result: raw {t_raw:?} ({} triangles), decimated {t_mesh:?} ({} triangles)",
        icosphere(Point3::ZERO, 50.0, 6).face_count(),
        raw_mesh.face_count(),
        mesh.face_count()
    );
    assert!(watertight(&mesh) && watertight(&raw_mesh));
}
