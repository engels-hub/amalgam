//! IMP-09: the conformal option of the Volumetric Lattice feature (`implicit.lattice`) in a
//! real `Document`: JSON round trips (a feature without a mapping serialises as before),
//! cylindrical TPMS and strut lattices in a tube mesh (the cells repeat every 1/24 turn; the
//! TPMS meshes watertight), a spherical lattice in a sphere, TPMS and struts along a sketch
//! circle, graded conformal struts and the errors on the dialog's fields.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "tests"
)]

use std::f64::consts::TAU;
use std::sync::{Arc, OnceLock};

use amg_core::{Point2, Point3, Quat, Vec3};
use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, CreatedId, Dependency, Document,
    EntityRef, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, Health, RecomputeCtx,
    SketchId,
};
use amg_features::implicit::{
    ConformalParam, FieldParam, ImplicitPrimitiveFeature, ImplicitToMeshFeature, LatticeCellParam,
    LatticeFeature, OutputMode, PrimitiveParams, RampParams, ThicknessParam,
};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_implicit::{LatticeKind, Node, SdfGraph, StrutCell, TpmsKind, TpmsMode};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_mesh::IndexedMesh;
use amg_testkit::{TriSoup, metrics};
use serde::{Deserialize, Serialize};

// ----------------------------------------------------------------------------- fixtures

/// Test-only mesh body source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TubeSrc {
    mesh: IndexedMesh,
}

impl Feature for TubeSrc {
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

amg_doc::register_feature!(TubeSrc, "test.imp09_tube", version = 1);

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
            doc: Document::new("imp09"),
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
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn error(h: &Health) -> String {
    match h {
        Health::Error(d) => d.message.clone(),
        other => panic!("expected an error, got {other:?}"),
    }
}

/// A closed tube mesh, radii `r_in`..`r_out`, z 0..`h`, `n` segments around (vertices at
/// multiples of 2π/n from +X, so it is symmetric under turns of 2π/n).
fn tube_mesh(r_in: f64, r_out: f64, h: f64, n: u32) -> IndexedMesh {
    let mut pos = Vec::new();
    for i in 0..n {
        let a = TAU * f64::from(i) / f64::from(n);
        let (s, c) = a.sin_cos();
        pos.push(Point3::new(r_out * c, r_out * s, 0.0)); // 4i: outer bottom
        pos.push(Point3::new(r_out * c, r_out * s, h)); // 4i+1: outer top
        pos.push(Point3::new(r_in * c, r_in * s, 0.0)); // 4i+2: inner bottom
        pos.push(Point3::new(r_in * c, r_in * s, h)); // 4i+3: inner top
    }
    let mut tris = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let (ob, ot, ib, it) = (4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3);
        let (ob1, ot1, ib1, it1) = (4 * j, 4 * j + 1, 4 * j + 2, 4 * j + 3);
        tris.extend([[ob, ob1, ot], [ob1, ot1, ot]]); // outer wall, outward
        tris.extend([[ib, it, ib1], [ib1, it, it1]]); // inner wall, toward the axis
        tris.extend([[ob, ib, ob1], [ib, ib1, ob1]]); // bottom, −Z
        tris.extend([[ot, ot1, it], [it, ot1, it1]]); // top, +Z
    }
    IndexedMesh::new(pos, tris).unwrap()
}

fn watertight(m: &IndexedMesh) -> bool {
    let mm = metrics(TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    });
    m.face_count() > 0 && mm.boundary_edges == 0 && mm.non_manifold_edges == 0
}

/// A small deterministic generator.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
}

/// The lattice node of a feature's graph.
fn lattice_kind(g: &SdfGraph) -> &LatticeKind {
    g.nodes()
        .iter()
        .find_map(|n| match n {
            Node::Lattice(l) => Some(&l.kind),
            _ => None,
        })
        .expect("a lattice node")
}

/// The tube's lattice repeats every 1/24 turn: `|g(p) − g(R p)|` over random points in and
/// around the wall (the body field is the tube's distance, symmetric under the turn).
fn check_turn_symmetry(g: &SdfGraph, what: &str, min_inside: usize) -> f64 {
    let turn = Quat::from_rotation_z(TAU / 24.0);
    let mut rng = Rng(9);
    let mut worst = 0.0f64;
    let mut inside = 0;
    for _ in 0..4000 {
        let r = rng.range(16.0, 34.0);
        let a = rng.range(0.0, TAU);
        let p = Point3::new(r * a.cos(), r * a.sin(), rng.range(-4.0, 104.0));
        let v = g.eval(p);
        if v <= 0.0 {
            inside += 1;
        }
        let q = turn * p;
        worst = worst.max((v - g.eval(q)).abs());
    }
    eprintln!("{what}: worst |g(p) - g(turn p)| = {worst:.3e}, {inside} of 4000 inside");
    assert!(
        inside > min_inside,
        "{what}: the lattice is nearly empty ({inside})"
    );
    worst
}

// ----------------------------------------------------------------------------- tests

#[test]
fn conformal_lattices_round_trip_through_json_and_old_json_is_unchanged() {
    amg_features::implicit::link();
    let b = BodyId {
        origin: FeatureId(3),
        slot: 0,
    };
    let gyroid = LatticeCellParam::Tpms {
        kind: TpmsKind::Gyroid,
        mode: TpmsMode::Sheet,
    };
    let plain = LatticeFeature::new(b, gyroid.clone(), "6 mm", "0.8 mm");
    let s = serde_json::to_string(&FeatureBox::new(plain.clone())).unwrap();
    assert!(!s.contains("conformal"), "{s}");
    let path = EntityRef::SketchCurve {
        sketch: SketchId(FeatureId(2)),
        curve: SketchEntityKey(1),
    };
    for f in [
        plain.clone(),
        plain
            .clone()
            .with_conformal(ConformalParam::cylindrical("24", "20 mm")),
        LatticeFeature::new(b, LatticeCellParam::Strut(StrutCell::Octet), "5 mm", "1 mm")
            .with_conformal(ConformalParam::spherical("16", "0 mm")),
        plain.with_conformal(ConformalParam::path(vec![path.clone()], "8 mm")),
    ] {
        let f = FeatureBox::new(f);
        let s = serde_json::to_string(&f).unwrap();
        let back: FeatureBox = serde_json::from_str(&s).unwrap();
        assert!(!back.is_unknown(), "{s}");
        assert_eq!(back, f);
        assert_eq!(serde_json::to_string(&back).unwrap(), s, "byte-identical");
    }
    // The path curves are inputs; the mapping's expressions are model expressions.
    let f = LatticeFeature::new(b, gyroid, "6 mm", "0.8 mm")
        .with_conformal(ConformalParam::path(vec![path.clone()], "8 mm"));
    assert!(f.inputs().contains(&Dependency::Entity(path)));
    assert_eq!(f.exprs().len() + 1, {
        let g = f
            .clone()
            .with_conformal(ConformalParam::cylindrical("24", "20 mm"));
        g.exprs().len()
    });
}

/// Done-when (feature side): a cylindrical gyroid and cubic struts in the tube (r 20–30 mm,
/// 100 mm long, 24 cells around): the cells repeat every 1/24 turn, the struts are a beam
/// graph, the TPMS meshes watertight.
#[test]
fn cylindrical_lattices_in_a_tube() {
    let mut fx = Fx::new();
    let src = fx.add(TubeSrc {
        mesh: tube_mesh(20.0, 30.0, 100.0, 192),
    });
    let tube = body(src);
    let tpms = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(
            tube,
            LatticeCellParam::Tpms {
                kind: TpmsKind::Gyroid,
                mode: TpmsMode::Sheet,
            },
            "5 mm",
            "1.5 mm",
        )
        .with_cell_size(["5 mm", "5 mm", "10 mm"])
        .with_conformal(ConformalParam::cylindrical("24", "20 mm"))
    });
    let struts = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        // Node layers off the tube's surfaces (r 19 + 4k mm, z 50 ± 12k mm): a node exactly on
        // the surface is in or out by rounding, which would break the exact turn symmetry.
        ..LatticeFeature::new(
            tube,
            LatticeCellParam::Strut(StrutCell::Cubic),
            "4 mm",
            "1 mm",
        )
        .with_cell_size(["4 mm", "5 mm", "12 mm"])
        .with_conformal(ConformalParam::cylindrical("24", "19 mm"))
    });
    let t0 = std::time::Instant::now();
    fx.recompute();
    eprintln!("lattices: {:.2} s", t0.elapsed().as_secs_f64());
    assert_eq!(fx.health(tpms), Health::Ok);
    assert_eq!(fx.health(struts), Health::Ok);
    let tm = fx.add(ImplicitToMeshFeature {
        output: OutputMode::NewBody,
        ..ImplicitToMeshFeature::new(body(tpms), "1 mm")
    });
    let t0 = std::time::Instant::now();
    fx.recompute();
    eprintln!("to_mesh: {:.2} s", t0.elapsed().as_secs_f64());
    assert!(
        matches!(fx.health(tm), Health::Ok | Health::Warning(_)),
        "{:?}",
        fx.health(tm)
    );
    let s = fx.graph(body(struts));
    let LatticeKind::Beams(beams) = lattice_kind(&s) else {
        panic!("the conformal struts are a beam graph");
    };
    let (nodes, n_beams) = (beams.nodes.len(), beams.beams.len());
    eprintln!("tube struts: {nodes} nodes, {n_beams} beams");
    assert!(n_beams > 1000, "{n_beams}");
    // Every node lies in the tube wall (clipped to the body).
    for p in &beams.nodes {
        let r = p.x.hypot(p.y);
        assert!(
            (19.99..=30.01).contains(&r) && (-0.01..=100.01).contains(&p.z),
            "{p}"
        );
    }
    assert!(check_turn_symmetry(&fx.graph(body(tpms)), "tube gyroid", 200) < 1e-6);
    // Beams cut at the tube's surface end within the bisection tolerance of the crossing.
    let tol = 2.0 * amg_implicit::lattice::CLIP_TOLERANCE;
    assert!(check_turn_symmetry(&s, "tube struts", 40) < tol);
    let m = fx.mesh(body(tm));
    eprintln!("tube gyroid mesh: {} triangles", m.face_count());
    assert!(watertight(&m));
}

/// A spherical gyroid and spherical struts in an implicit sphere.
#[test]
fn spherical_lattices_in_a_sphere() {
    let mut fx = Fx::new();
    let src = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::Sphere {
        radius: amg_doc::Expr::Inline("30 mm".into()),
    }));
    let ball = body(src);
    let tpms = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(
            ball,
            LatticeCellParam::Tpms {
                kind: TpmsKind::SchwarzP,
                mode: TpmsMode::Sheet,
            },
            "6 mm",
            "1 mm",
        )
        .with_conformal(ConformalParam::spherical("12", "15 mm"))
    });
    let struts = fx.add(LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(
            ball,
            LatticeCellParam::Strut(StrutCell::Bcc),
            "6 mm",
            "1 mm",
        )
        .with_conformal(ConformalParam::spherical("12", "15 mm"))
    });
    fx.recompute();
    assert_eq!(fx.health(tpms), Health::Ok);
    assert_eq!(fx.health(struts), Health::Ok);
    let g = fx.graph(body(tpms));
    // Empty inside the inner radius and outside the ball, solid somewhere in the shell.
    let mut rng = Rng(3);
    let mut inside = 0;
    for _ in 0..4000 {
        let d = Vec3::new(
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
        )
        .normalize();
        let r = rng.range(0.0, 34.0);
        let v = g.eval(Point3::from(d * r));
        if !(14.0..=31.0).contains(&r) {
            assert!(v > 0.0, "solid at radius {r}");
        } else if v <= 0.0 {
            inside += 1;
        }
    }
    assert!(inside > 200, "{inside}");
    let sg = fx.graph(body(struts));
    let LatticeKind::Beams(beams) = lattice_kind(&sg) else {
        panic!("beams");
    };
    eprintln!(
        "sphere: {} nodes, {} beams; {inside} of 4000 shell points in the gyroid",
        beams.nodes.len(),
        beams.beams.len()
    );
    for p in &beams.nodes {
        let r = (*p - Point3::ZERO).length();
        assert!((14.99..=30.01).contains(&r), "{p}");
    }
}

/// TPMS and struts along a sketch circle (radius 40 mm) in an implicit plate; graded struts.
#[test]
fn lattices_along_a_sketch_circle() {
    let mut fx = Fx::new();
    let mut sk = SketchFeature::new(PlaneInput::OriginXY);
    let id = sk
        .edit_sketch(|s| s.add_circle(Point2::new(0.0, 0.0), 40.0))
        .unwrap();
    let sketch = fx.add(sk);
    let path = vec![EntityRef::SketchCurve {
        sketch: SketchId(sketch),
        curve: SketchEntityKey(u64::from(id.0)),
    }];
    let src = fx.add(ImplicitPrimitiveFeature::new(PrimitiveParams::Box {
        size: ["120 mm", "120 mm", "24 mm"].map(|s| amg_doc::Expr::Inline(s.into())),
        corner_radius: amg_doc::Expr::Inline("0 mm".into()),
    }));
    let plate = body(src);
    let along = |cell: LatticeCellParam| LatticeFeature {
        output: OutputMode::NewBody,
        ..LatticeFeature::new(plate, cell, "4 mm", "0.8 mm")
            .with_cell_size(["4 mm", "4 mm", "5 mm"])
            .with_conformal(ConformalParam::path(path.clone(), "8 mm"))
    };
    let tpms = fx.add(along(LatticeCellParam::Tpms {
        kind: TpmsKind::Gyroid,
        mode: TpmsMode::Sheet,
    }));
    let struts = fx.add(along(LatticeCellParam::Strut(StrutCell::Octet)));
    let graded = fx.add(
        along(LatticeCellParam::Strut(StrutCell::Cubic)).with_thickness(ThicknessParam::graded(
            FieldParam::Expression("z".into()),
            RampParams::linear(["-8 mm", "8 mm"], ["0.6 mm", "1.4 mm"]),
        )),
    );
    let graded_tpms = fx.add(
        along(LatticeCellParam::Tpms {
            kind: TpmsKind::Diamond,
            mode: TpmsMode::Sheet,
        })
        .with_thickness(ThicknessParam::graded(
            FieldParam::Expression("z".into()),
            RampParams::linear(["-8 mm", "8 mm"], ["0.6 mm", "1.2 mm"]),
        )),
    );
    fx.recompute();
    for f in [tpms, struts, graded, graded_tpms] {
        assert_eq!(fx.health(f), Health::Ok, "{f:?}");
    }
    // The graded sheet is thicker on top: more solid samples at z > 0 than at z < 0.
    let gt = fx.graph(body(graded_tpms));
    let (mut top, mut bottom) = (0, 0);
    let mut rng = Rng(11);
    for _ in 0..20_000 {
        let a = rng.range(0.0, TAU);
        let (r, z) = (40.0 + rng.range(-6.0, 6.0), rng.range(-6.0, 6.0));
        if gt.eval(Point3::new(r * a.cos(), r * a.sin(), z)) <= 0.0 {
            if z > 0.0 {
                top += 1;
            } else {
                bottom += 1;
            }
        }
    }
    eprintln!("graded diamond along the circle: {top} solid samples above, {bottom} below");
    assert!(f64::from(top) > 1.1 * f64::from(bottom), "{top} {bottom}");
    let g = fx.graph(body(tpms));
    let mut rng = Rng(5);
    let mut inside = 0;
    for _ in 0..4000 {
        let a = rng.range(0.0, TAU);
        let r = rng.range(20.0, 60.0);
        let z = rng.range(-12.0, 12.0);
        let off = (r - 40.0).hypot(z);
        let v = g.eval(Point3::new(r * a.cos(), r * a.sin(), z));
        if off > 8.0 + 1.01 {
            assert!(v > 0.0, "solid {off} mm from the path");
        } else if v <= 0.0 {
            inside += 1;
        }
    }
    assert!(inside > 200, "{inside}");
    for (f, what) in [(struts, "octet"), (graded, "graded cubic")] {
        let fg = fx.graph(body(f));
        let LatticeKind::Beams(beams) = lattice_kind(&fg) else {
            panic!("beams");
        };
        let mut radii = (f64::INFINITY, 0.0f64);
        for b in &beams.beams {
            radii = (radii.0.min(b.r_a.min(b.r_b)), radii.1.max(b.r_a.max(b.r_b)));
        }
        eprintln!(
            "{what} along the circle: {} nodes, {} beams, radii {:.3}..{:.3} mm",
            beams.nodes.len(),
            beams.beams.len(),
            radii.0,
            radii.1
        );
        for p in &beams.nodes {
            let off = (p.x.hypot(p.y) - 40.0).hypot(p.z);
            assert!(off <= 8.0 + 1e-3, "{what}: node {off} mm from the path");
        }
        if f == graded {
            assert!(radii.0 < 0.35 && radii.1 > 0.65, "{radii:?}");
        } else {
            assert!((radii.0 - 0.4).abs() < 1e-12 && (radii.1 - 0.4).abs() < 1e-12);
        }
    }
}

/// Bad mapping values are errors on the dialog's fields.
#[test]
fn bad_mappings_report_their_field() {
    let mut fx = Fx::new();
    let src = fx.add(TubeSrc {
        mesh: tube_mesh(20.0, 30.0, 100.0, 48),
    });
    let tube = body(src);
    let mut sk = SketchFeature::new(PlaneInput::OriginXY);
    let id = sk
        .edit_sketch(|s| s.add_circle(Point2::new(0.0, 0.0), 10.0))
        .unwrap();
    let sketch = fx.add(sk);
    let small_circle = vec![EntityRef::SketchCurve {
        sketch: SketchId(sketch),
        curve: SketchEntityKey(u64::from(id.0)),
    }];
    let gyroid = || {
        LatticeFeature::new(
            tube,
            LatticeCellParam::Tpms {
                kind: TpmsKind::Gyroid,
                mode: TpmsMode::Sheet,
            },
            "5 mm",
            "1 mm",
        )
    };
    let cases = [
        (
            gyroid().with_conformal(ConformalParam::cylindrical("2.5", "20 mm")),
            "cells around",
        ),
        (
            gyroid().with_conformal(ConformalParam::cylindrical("2", "20 mm")),
            "cells around",
        ),
        (
            gyroid().with_conformal(ConformalParam::cylindrical("24", "-1 mm")),
            "inner radius",
        ),
        (
            gyroid().with_conformal(ConformalParam::cylindrical("24", "80 mm")),
            "inner radius",
        ),
        (
            gyroid().with_conformal(ConformalParam::path(Vec::new(), "8 mm")),
            "path curves",
        ),
        (
            gyroid().with_conformal(ConformalParam::path(small_circle.clone(), "0 mm")),
            "path radius",
        ),
        (
            gyroid().with_conformal(ConformalParam::path(small_circle, "12 mm")),
            "radius of curvature",
        ),
    ];
    let ids: Vec<FeatureId> = cases
        .iter()
        .map(|(f, _)| {
            fx.add(LatticeFeature {
                output: OutputMode::NewBody,
                ..f.clone()
            })
        })
        .collect();
    fx.recompute();
    for (id, (_, want)) in ids.iter().zip(&cases) {
        let e = error(&fx.health(*id));
        eprintln!("{want}: {e}");
        let field = match *want {
            "cells around" => "cells_around",
            "inner radius" => "inner_radius",
            "path curves" => "path",
            _ => "path_radius",
        };
        assert!(e.contains(want) || e.contains(field), "{want}: got `{e}`");
    }
}
