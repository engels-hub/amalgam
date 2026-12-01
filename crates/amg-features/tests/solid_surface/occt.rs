//! The OCCT half of the SOL-27 tests: goldens `tests/golden/solid/sol27_*.toml`, the stitched
//! imported cube, planar and N-sided patches, unstitch / stitch round trips, reversed normals
//! and names across upstream edits.

use std::f64::consts::FRAC_1_SQRT_2;
use std::path::PathBuf;

use amg_brep::geom::{FaceBounds, Surface};
use amg_brep::{BrepKernel, CheckOpts, EdgeId, FaceId, SewOpts, Shape, SubKind};
use amg_core::{Plane, Point2, Point3, Tolerance, Transform, Vec3};
use amg_doc::naming::{GeomSource, KernelGeom, Role, default_kernel, topo_ref_at};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, FeatureError, FeatureOutput, Health, MatchQuality,
    RecomputeCtx,
};
use amg_features::io::{ImportChoices, ImportSource, import_brep_commands};
use amg_features::solid::{BoxPrim, DeleteFace, OpTarget, PrimitiveFrame};
use amg_io::Format;
use amg_io::brep::{
    BrepContent, BrepNode, BrepObject, BrepScene, StepSchema, export_step, import_step_with,
};
use amg_jobs::JobCtx;
use serde::{Deserialize, Serialize};

use super::*;

// ---- test bodies ------------------------------------------------------------------------------

/// Sphere radius of the curved sheet.
const R: f64 = 20.0;
/// Centre `(u, v)` of the sheet's hole on the sphere, and the hole's and the sheet's half-sizes.
const UV0: [f64; 2] = [1.4, 0.2];
const HOLE: f64 = 0.35;
const OUTER: f64 = 0.75;

/// A surface body from kernel calls, faces named `F#i`:
/// - `0`: a 40 × 30 plate on XY with a 10 × 10 square hole at (15..25, 10..20);
/// - `1`: a sphere sheet (r 20) of 8 faces around a 4-sided hole bounded by two meridian arcs
///   and two latitude arcs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sol27Body {
    pub kind: u8,
}

fn sheet(kind: u8) -> Shape {
    let k = kernel();
    let tol = Tolerance::default();
    if kind == 0 {
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let outer = [p(0.0, 0.0), p(40.0, 0.0), p(40.0, 30.0), p(0.0, 30.0)];
        let hole = vec![p(15.0, 10.0), p(25.0, 10.0), p(25.0, 20.0), p(15.0, 20.0)];
        return k.make_planar_polygon(&outer, &[hole], &tol).unwrap();
    }
    let surface = Surface::Sphere {
        frame: Plane::XY,
        radius: R,
    };
    let cuts = |c: f64| [c - OUTER, c - HOLE, c + HOLE, c + OUTER];
    let (us, vs) = (cuts(UV0[0]), cuts(UV0[1]));
    let mut faces = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            if i == 1 && j == 1 {
                continue;
            }
            let bounds = FaceBounds::UvRect {
                u0: us[i],
                u1: us[i + 1],
                v0: vs[j],
                v1: vs[j + 1],
            };
            faces.push(k.make_face(&surface, &bounds, 1e-7).unwrap().face);
        }
    }
    let opts = SewOpts {
        tol: 1e-6,
        non_manifold: false,
        make_solid: false,
    };
    k.sew(&faces, &opts, &JobCtx::detached()).unwrap().shape
}

impl Feature for Sol27Body {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let shape = sheet(self.kind);
        let mut b = ctx.naming_builder();
        for f in 0..shape.count(SubKind::Face) {
            b.generated(TopoKind::Face, f, Role::new("F", f), None);
        }
        let naming = b
            .finish(ctx.kernel(), &shape)
            .map_err(|e| FeatureError::Kernel(e.to_string()))?;
        let mut out = FeatureOutput::default();
        out.bodies.push(BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created {
                geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(shape)),
                naming: Some(naming),
            },
        });
        Ok(out)
    }
}

amg_doc::register_feature!(Sol27Body, "sol27test.body", version = 1);

// ---- helpers ----------------------------------------------------------------------------------

fn pick(doc: &Document, body: BodyId, kind: TopoKind, near: Point3) -> TopoRef {
    let ev: &amg_doc::Evaluated = doc.evaluated();
    let geom = KernelGeom::new(ev, default_kernel());
    let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, body, kind)
        .into_iter()
        .map(|(i, fp)| ((fp.centroid - near).length(), i))
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        found.len() == 1 || found[1].0 - found[0].0 > 1e-6,
        "tied pick near {near:?}"
    );
    let mut r = topo_ref_at(ev, default_kernel(), body, kind, found[0].1).unwrap();
    r.key = 1;
    r
}

fn edge_refs(doc: &Document, body: BodyId, near: &[Point3]) -> Vec<EntityRef> {
    near.iter()
        .zip(1u32..)
        .map(|(p, key)| {
            let mut r = pick(doc, body, TopoKind::Edge, *p);
            r.key = key;
            EntityRef::Topo(r)
        })
        .collect()
}

#[track_caller]
fn ok_health(doc: &Document, f: FeatureId) {
    match health(doc, f) {
        Health::Ok => {}
        other => panic!("feature {f:?}: {other:?}"),
    }
}

#[track_caller]
fn valid(s: &Shape) {
    let r = kernel().check(s, &CheckOpts::default());
    assert!(r.valid, "invalid: {:?}", r.problems);
}

#[track_caller]
fn exact(doc: &Document, r: &TopoRef) {
    let found = amg_doc::naming::resolve(
        &**doc.evaluated(),
        default_kernel(),
        &doc.design().meta().tolerance,
        r,
    );
    let m = found.result.unwrap_or_else(|e| panic!("{:?}: {e}", r.name));
    assert_eq!(m.len(), 1);
    assert_eq!(m[0].quality, MatchQuality::Exact, "{:?}", r.name);
}

fn free_edges(s: &Shape) -> Vec<EdgeId> {
    s.edges()
        .filter(|&e| match s.edge_faces(e) {
            [f] => !s.is_seam(e, *f),
            [] => true,
            _ => false,
        })
        .collect()
}

fn area(s: &Shape) -> f64 {
    kernel().mass_props(s).unwrap().area
}

/// The body a feature created at `slot`.
fn slot(f: FeatureId, slot: u32) -> BodyId {
    BodyId { origin: f, slot }
}

fn a_box(doc: &mut Document) -> FeatureId {
    add(
        doc,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["10 mm", "20 mm", "30 mm"],
            OpTarget::default(),
        )),
    )
}

fn box_height(doc: &mut Document, f: FeatureId, h: &str) {
    edit(
        doc,
        f,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["10 mm", "20 mm", h],
            OpTarget::default(),
        )),
    );
}

/// The top-edge midpoints of the 10 × 20 × `h` box.
fn top_edges(h: f64) -> [Point3; 4] {
    [
        Point3::new(5.0, 0.0, h),
        Point3::new(10.0, 10.0, h),
        Point3::new(5.0, 20.0, h),
        Point3::new(0.0, 10.0, h),
    ]
}

/// An open box: the 10 × 20 × 30 box without its top face. Returns (box, delete) features.
fn open_box(doc: &mut Document) -> (FeatureId, FeatureId) {
    let b = a_box(doc);
    let top = pick(doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let d = add(doc, FeatureBox::new(DeleteFace::new(vec![top], false)));
    ok_health(doc, d);
    (b, d)
}

// ---- Done-when 1: stitch an imported cube with 1e-4 mm gaps -----------------------------------

/// The six faces of the 20 mm cube centred on the origin, each moved in its own plane by
/// `gap` (in a different direction per face), or shrunk by `gap` on every side (`inset`).
fn gapped_cube_faces(gap: f64, inset: bool) -> Vec<Shape> {
    let k = kernel();
    let tol = Tolerance::default();
    let h = 10.0;
    // (normal axis, sign, in-plane shift along the two other axes)
    let shifts = [
        (0, 1.0, [1.0, 0.0]),
        (0, -1.0, [0.0, 1.0]),
        (1, 1.0, [-1.0, 0.0]),
        (1, -1.0, [0.0, -1.0]),
        (2, 1.0, [FRAC_1_SQRT_2, FRAC_1_SQRT_2]),
        (2, -1.0, [-FRAC_1_SQRT_2, FRAC_1_SQRT_2]),
    ];
    shifts
        .iter()
        .map(|&(axis, sign, d)| {
            let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
            let half = if inset { h - gap } else { h };
            let (da, db) = if inset {
                (0.0, 0.0)
            } else {
                (d[0] * gap, d[1] * gap)
            };
            let corner = |sa: f64, sb: f64| {
                let mut p = [0.0; 3];
                p[axis] = sign * h;
                p[a] = sa * half + da;
                p[b] = sb * half + db;
                Point3::from_array(p)
            };
            let mut loop_ = vec![
                corner(-1.0, -1.0),
                corner(1.0, -1.0),
                corner(1.0, 1.0),
                corner(-1.0, 1.0),
            ];
            if sign < 0.0 {
                loop_.reverse();
            }
            k.make_planar_polygon(&loop_, &[], &tol).unwrap()
        })
        .collect()
}

fn step_path(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sol27");
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

/// `faces` written to a STEP file (one part each) and imported into a new document: one body
/// per face.
fn import_faces(faces: Vec<Shape>, name: &str) -> (Document, Vec<BodyId>) {
    let ctx = JobCtx::detached();
    let scene = BrepScene {
        objects: faces
            .into_iter()
            .enumerate()
            .map(|(i, shape)| BrepObject {
                name: Some(format!("face{i}")),
                shape,
                color: None,
                face_colors: Vec::new(),
            })
            .collect(),
        roots: (0u32..6)
            .map(|i| BrepNode {
                name: Some(format!("face{i}")),
                transform: Transform::IDENTITY,
                color: None,
                content: BrepContent::Shape(i),
            })
            .collect(),
        metadata: Default::default(),
    };
    let path = step_path(name);
    export_step(&scene, StepSchema::Ap242, &path, &ctx).unwrap();
    let imported = import_step_with(&path, &Default::default(), &ctx).unwrap();
    let source =
        ImportSource::from_path(&path, Format::Step, imported.report.declared_unit, &ctx).unwrap();
    let mut doc = Document::new("imported cube");
    let root = doc.design().root();
    let plan = import_brep_commands(imported, source, &ImportChoices::new(root)).unwrap();
    plan.apply(&mut doc, root).unwrap();
    doc.recompute_blocking(jobs()).unwrap();
    let mut bodies: Vec<BodyId> = doc.evaluated().bodies().map(|(id, _)| id).collect();
    bodies.sort();
    (doc, bodies)
}

/// Largest distance from a face's vertex to the nearest vertex of another face.
fn largest_gap(doc: &Document, bodies: &[BodyId]) -> f64 {
    let shapes: Vec<Shape> = bodies.iter().map(|b| brep(doc, *b)).collect();
    let mut worst: f64 = 0.0;
    for (i, s) in shapes.iter().enumerate() {
        for v in s.vertices() {
            let p = s.vertex_point(v);
            let nearest = shapes
                .iter()
                .enumerate()
                .filter(|(j, _)| *j != i)
                .flat_map(|(_, o)| {
                    o.vertices()
                        .map(|w| (o.vertex_point(w) - p).length())
                        .collect::<Vec<_>>()
                })
                .fold(f64::INFINITY, f64::min);
            worst = worst.max(nearest);
        }
    }
    worst
}

#[test]
fn dw1_stitching_the_six_faces_of_an_imported_cube_with_gaps_gives_a_valid_solid() {
    let (mut doc, bodies) = import_faces(gapped_cube_faces(1e-4, false), "gapped_cube.step");
    assert_eq!(bodies.len(), 6, "one body per imported face");
    let gap = largest_gap(&doc, &bodies);
    println!("dw1: largest vertex gap between the imported faces {gap:.3e} mm");
    assert!(gap > 0.5e-4 && gap < 3e-4, "the faces have gaps ({gap})");
    let f = add(
        &mut doc,
        FeatureBox::new(Stitch::new(bodies.clone(), "0.001 mm")),
    );
    ok_health(&doc, f);
    let s = brep(&doc, bodies[0]);
    assert_eq!(s.solids().len(), 1, "a solid");
    valid(&s);
    assert_eq!(faces(&s), 6);
    let v = volume(&s);
    let rel = (v - 8000.0).abs() / 8000.0;
    println!("dw1: stitched volume {v:.9} mm³ (8000 exact), relative error {rel:.2e}");
    assert!(rel <= 1e-6, "volume {v}");
    for b in &bodies[1..] {
        assert!(doc.evaluated().body(*b).is_none(), "{b:?} was consumed");
    }
    check_golden_as("sol27", 1e-6, "stitched_cube", &s);

    // The same with every face shrunk by the gap (each pair 1.41e-4 apart): still a valid solid;
    // the sewn edges sit between the faces' edges, so the volume moves by O(gap · area).
    let (mut doc, bodies) = import_faces(gapped_cube_faces(1e-4, true), "inset_cube.step");
    let f = add(
        &mut doc,
        FeatureBox::new(Stitch::new(bodies.clone(), "0.001 mm")),
    );
    ok_health(&doc, f);
    let s = brep(&doc, bodies[0]);
    assert_eq!(s.solids().len(), 1);
    valid(&s);
    let v = volume(&s);
    println!(
        "dw1: inset faces: stitched volume {v:.9} mm³, relative error {:.2e}",
        (v - 8000.0).abs() / 8000.0
    );
    assert!((v - 8000.0).abs() / 8000.0 <= 1e-4);

    // Keep tools: the inputs stay and the solid is a new body.
    let (mut doc, bodies) = import_faces(gapped_cube_faces(1e-4, false), "gapped_cube2.step");
    let mut st = Stitch::new(bodies.clone(), "0.001 mm");
    st.keep_tools = true;
    let f = add(&mut doc, FeatureBox::new(st));
    ok_health(&doc, f);
    assert!(bodies.iter().all(|b| doc.evaluated().body(*b).is_some()));
    assert_eq!(brep(&doc, body0(f)).solids().len(), 1);

    // A tolerance below the gaps leaves an open surface body (no solid, no error).
    let (mut doc, bodies) = import_faces(gapped_cube_faces(1e-4, false), "gapped_cube3.step");
    let f = add(
        &mut doc,
        FeatureBox::new(Stitch::new(bodies.clone(), "0.00001 mm")),
    );
    ok_health(&doc, f);
    assert!(brep(&doc, bodies[0]).solids().is_empty());
}

#[test]
fn stitch_refuses_solid_bodies() {
    let mut doc = Document::new("solid");
    let b = a_box(&mut doc);
    let f = add(
        &mut doc,
        FeatureBox::new(Stitch::new(vec![body0(b)], "0.01 mm")),
    );
    assert!(
        matches!(health(&doc, f), Health::Error(_)),
        "{:?}",
        health(&doc, f)
    );
}

// ---- Done-when 2: planar and N-sided patches ---------------------------------------------------

fn hole_edges() -> [Point3; 4] {
    [
        Point3::new(20.0, 10.0, 0.0),
        Point3::new(25.0, 15.0, 0.0),
        Point3::new(20.0, 20.0, 0.0),
        Point3::new(15.0, 15.0, 0.0),
    ]
}

#[test]
fn dw2_a_planar_patch_closes_a_hole_in_a_sheet() {
    let mut doc = Document::new("plate");
    let plate = add(&mut doc, FeatureBox::new(Sol27Body { kind: 0 }));
    let before = brep(&doc, body0(plate));
    assert_eq!(free_edges(&before).len(), 8, "outer and hole boundaries");
    let boundary = edge_refs(&doc, body0(plate), &hole_edges());
    let mut p = Patch::new(boundary, PatchContinuity::Connected);
    let f = add(&mut doc, FeatureBox::new(p.clone()));
    ok_health(&doc, f);
    let patch = brep(&doc, body0(f));
    valid(&patch);
    assert_eq!(faces(&patch), 1);
    assert!(
        matches!(patch.surface(FaceId(0)), Surface::Plane(_)),
        "a planar face"
    );
    let a = area(&patch);
    println!("dw2: planar patch area {a:.12} mm² (100 exact)");
    assert_rel(a, 100.0, 1e-9);

    // Merge: the patch is stitched into the plate, which is now one sheet without a hole.
    p.merge = true;
    edit(&mut doc, f, FeatureBox::new(p));
    ok_health(&doc, f);
    assert!(doc.evaluated().body(body0(f)).is_none(), "no new body");
    let merged = brep(&doc, body0(plate));
    valid(&merged);
    assert_eq!(faces(&merged), 2);
    assert_eq!(
        free_edges(&merged).len(),
        4,
        "only the outer boundary is free"
    );
    assert_rel(area(&merged), 1200.0, 1e-9);
    check_golden_as("sol27", 1e-9, "patched_plate", &merged);
}

#[test]
fn dw2_merging_a_patch_into_an_open_box_makes_a_solid_again() {
    let mut doc = Document::new("open box");
    let (b, _) = open_box(&mut doc);
    let boundary = edge_refs(&doc, body0(b), &top_edges(30.0));
    let mut p = Patch::new(boundary, PatchContinuity::Connected);
    p.merge = true;
    let f = add(&mut doc, FeatureBox::new(p));
    ok_health(&doc, f);
    let s = brep(&doc, body0(b));
    assert_eq!(s.solids().len(), 1, "a closed result becomes a solid");
    valid(&s);
    assert_eq!(faces(&s), 6);
    assert_rel(volume(&s), 6000.0, 1e-9);
    check_golden_as("sol27", 1e-9, "patched_open_box", &s);
}

/// Points along an edge of `s`, `n` of them, ends excluded.
fn edge_samples(s: &Shape, e: EdgeId, n: usize) -> Vec<Point3> {
    let (c, t0, t1) = s.curve(e).expect("an edge with a curve");
    (1..=n)
        .map(|i| {
            let t = t0 + (t1 - t0) * i as f64 / (n + 1) as f64;
            c.point_at(t).expect("the curve evaluates")
        })
        .collect()
}

/// Normal of face `f` of `s` at its point nearest `p`, and that point.
fn normal_at(s: &Shape, f: FaceId, p: Point3) -> (Vec3, Point3) {
    let k = kernel();
    let (uv, q) = k.project_point_on_face(s, f, p).unwrap();
    (k.eval_surface(s, f, uv).unwrap().normal.get(), q)
}

/// The sheet's hole edges: free edges with their midpoint inside the hole's `(u, v)` box.
fn hole_boundary(s: &Shape) -> Vec<EdgeId> {
    free_edges(s)
        .into_iter()
        .filter(|&e| {
            let p = edge_samples(s, e, 1)[0];
            let u = p.y.atan2(p.x);
            let v = (p.z / R).asin();
            (u - UV0[0]).abs() < HOLE + 1e-6 && (v - UV0[1]).abs() < HOLE + 1e-6
        })
        .collect()
}

/// Per boundary edge of `sheet`: the largest angle between the sheet's and the patch's normals
/// (as lines, °) and the largest distance between the edge and the patch, at `n` samples.
fn boundary_deviation(sheet: &Shape, patch: &Shape, n: usize) -> (f64, f64) {
    let (mut g1, mut g0): (f64, f64) = (0.0, 0.0);
    for e in hole_boundary(sheet) {
        let f = sheet.edge_faces(e)[0];
        for p in edge_samples(sheet, e, n) {
            let (a, _) = normal_at(sheet, f, p);
            let (b, q) = normal_at(patch, FaceId(0), p);
            let cos = a.dot(b).abs().min(1.0);
            g1 = g1.max(cos.acos().to_degrees());
            g0 = g0.max((q - p).length());
        }
    }
    (g1, g0)
}

#[test]
fn dw2_an_n_sided_g1_patch_on_a_four_sided_curved_gap() {
    let mut doc = Document::new("sphere sheet");
    let sh = add(&mut doc, FeatureBox::new(Sol27Body { kind: 1 }));
    let sheet = brep(&doc, body0(sh));
    let hole = hole_boundary(&sheet);
    assert_eq!(hole.len(), 4, "a 4-sided gap");
    for &e in &hole {
        assert!(
            !matches!(
                sheet.curve(e).unwrap().0,
                amg_brep::geom::Curve3::Line { .. }
            ),
            "curved boundary"
        );
    }
    let mids: Vec<Point3> = hole
        .iter()
        .map(|&e| edge_samples(&sheet, e, 1)[0])
        .collect();
    let boundary = edge_refs(&doc, body0(sh), &mids);
    let mut results = Vec::new();
    for c in [
        PatchContinuity::Tangent,
        PatchContinuity::Curvature,
        PatchContinuity::Connected,
    ] {
        let f = add(&mut doc, FeatureBox::new(Patch::new(boundary.clone(), c)));
        if c == PatchContinuity::Curvature {
            // OCCT 8.0.1 has no G2 edge constraint: a tangent patch and a warning.
            match health(&doc, f) {
                Health::Warning(w) => assert!(w[0].message.contains("tangent (G1)"), "{w:?}"),
                other => panic!("{other:?}"),
            }
        } else {
            ok_health(&doc, f);
        }
        let patch = brep(&doc, body0(f));
        valid(&patch);
        assert_eq!(faces(&patch), 1);
        assert!(!matches!(patch.surface(FaceId(0)), Surface::Plane(_)));
        let (g1, g0) = boundary_deviation(&sheet, &patch, 50);
        // The exact spherical cap between the four arcs, for comparison.
        let cap = R * R * (2.0 * HOLE) * ((UV0[1] + HOLE).sin() - (UV0[1] - HOLE).sin());
        let a = area(&patch);
        println!(
            "dw2: {c:?} patch: max G1 deviation {g1:.4}° and G0 {g0:.2e} mm over 4 × 50 \
             samples; area {a:.6} (spherical cap {cap:.6}, rel {:.2e})",
            (a - cap).abs() / cap
        );
        results.push((c, g1, g0));
        if c != PatchContinuity::Connected {
            assert!(g1 <= 0.5, "{c:?}: G1 deviation {g1}°");
        }
        assert!(g0 <= 1e-3, "{c:?}: G0 deviation {g0} mm");
    }
    // Merged, the G1 patch closes the sheet into one surface whose only free edges are outside.
    let mut p = Patch::new(boundary, PatchContinuity::Tangent);
    p.merge = true;
    let f = add(&mut doc, FeatureBox::new(p));
    ok_health(&doc, f);
    let merged = brep(&doc, body0(sh));
    valid(&merged);
    assert_eq!(faces(&merged), 9);
    assert!(hole_boundary(&merged).is_empty(), "the gap is closed");
}

#[test]
fn a_tangent_patch_that_cannot_reach_tangency_warns() {
    use amg_features::solid::CylinderPrim;
    // A cylinder without its top: a cap tangent to the wall would need a vertical slope at the
    // rim, which the plate surface can't take; the patch is built and the feature warns.
    let mut doc = Document::new("cylinder");
    let c = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "10 mm",
            "20 mm",
            OpTarget::default(),
        )),
    );
    let top = pick(&doc, body0(c), TopoKind::Face, Point3::new(0.0, 0.0, 20.0));
    add(&mut doc, FeatureBox::new(DeleteFace::new(vec![top], false)));
    let rim = edge_refs(&doc, body0(c), &[Point3::new(0.0, 0.0, 20.0)]);
    let f = add(
        &mut doc,
        FeatureBox::new(Patch::new(rim, PatchContinuity::Tangent)),
    );
    match health(&doc, f) {
        Health::Warning(w) => {
            println!("cylinder rim: {}", w[0].message);
            assert!(w[0].message.contains("instead of tangentially"), "{w:?}");
        }
        other => panic!("{other:?}"),
    }
    valid(&brep(&doc, body0(f)));
}

#[test]
fn a_patch_over_sketch_curves_is_planar() {
    use amg_features::sketch::SketchFeature;
    let mut doc = Document::new("sketch patch");
    let (sk, _, lines): (SketchFeature, _, _) =
        polygon_sketch(&[[0.0, 0.0], [30.0, 0.0], [30.0, 20.0], [0.0, 20.0]]);
    let s = add(&mut doc, FeatureBox::new(sk));
    let curves: Vec<EntityRef> = lines[..1]
        .iter()
        .map(|l| EntityRef::SketchCurve {
            sketch: amg_doc::SketchId(s),
            curve: amg_doc::stub::SketchEntityKey(u64::from(l.0)),
        })
        .collect();
    // One picked line: chain selection grows it to the closed rectangle.
    let f = add(
        &mut doc,
        FeatureBox::new(Patch::new(curves, PatchContinuity::Connected)),
    );
    ok_health(&doc, f);
    let patch = brep(&doc, body0(f));
    assert!(matches!(patch.surface(FaceId(0)), Surface::Plane(_)));
    assert_rel(area(&patch), 600.0, 1e-9);
}

#[test]
fn a_boundary_that_does_not_close_fails_with_the_edges_highlighted() {
    let mut doc = Document::new("open loop");
    let plate = add(&mut doc, FeatureBox::new(Sol27Body { kind: 0 }));
    let boundary = edge_refs(&doc, body0(plate), &hole_edges()[..3]);
    let f = add(
        &mut doc,
        FeatureBox::new(Patch::new(boundary, PatchContinuity::Connected)),
    );
    match health(&doc, f) {
        Health::Error(d) => assert!(d.message.contains("one closed loop"), "{d:?}"),
        other => panic!("{other:?}"),
    }
}

// ---- Done-when 3: unstitch then stitch round-trips ------------------------------------------------

#[test]
fn dw3_unstitch_then_stitch_round_trips_volume_and_face_count() {
    let mut doc = Document::new("round trip");
    let b = a_box(&mut doc);
    let before = brep(&doc, body0(b));
    let (v0, n0) = (volume(&before), faces(&before));
    let centres = [
        Point3::new(5.0, 10.0, 0.0),
        Point3::new(5.0, 10.0, 30.0),
        Point3::new(0.0, 10.0, 15.0),
        Point3::new(10.0, 10.0, 15.0),
        Point3::new(5.0, 0.0, 15.0),
        Point3::new(5.0, 20.0, 15.0),
    ];
    let picks: Vec<TopoRef> = centres
        .iter()
        .zip(1u32..)
        .map(|(c, key)| {
            let mut r = pick(&doc, body0(b), TopoKind::Face, *c);
            r.key = key;
            r
        })
        .collect();
    let u = add(&mut doc, FeatureBox::new(Unstitch { faces: picks }));
    ok_health(&doc, u);
    let mut bodies = vec![body0(b)];
    bodies.extend((0..5).map(|k| slot(u, k)));
    for id in &bodies {
        let s = brep(&doc, *id);
        assert_eq!(faces(&s), 1, "{id:?} is one face");
        assert!(s.solids().is_empty());
    }
    let total: f64 = bodies.iter().map(|id| area(&brep(&doc, *id))).sum();
    assert_rel(total, 2.0 * (200.0 + 300.0 + 600.0), 1e-12);
    let st = add(
        &mut doc,
        FeatureBox::new(Stitch::new(bodies.clone(), "0.001 mm")),
    );
    ok_health(&doc, st);
    let after = brep(&doc, body0(b));
    valid(&after);
    assert_eq!(after.solids().len(), 1);
    let (v1, n1) = (volume(&after), faces(&after));
    println!(
        "dw3: box {v0} mm³ / {n0} faces → unstitch (6 bodies) → stitch {v1:.12} mm³ / {n1} faces \
         (rel {:.2e})",
        (v1 - v0).abs() / v0
    );
    assert_eq!(n1, n0);
    assert_rel(v1, v0, 1e-12);
    check_golden_as("sol27", 1e-9, "unstitch_stitch_box", &after);

    // Partial: one face off a box leaves a 5-face open shell and a 1-face body.
    let mut doc = Document::new("partial");
    let b = a_box(&mut doc);
    let top = pick(&doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let u = add(&mut doc, FeatureBox::new(Unstitch { faces: vec![top] }));
    ok_health(&doc, u);
    let rest = brep(&doc, body0(b));
    assert_eq!((faces(&rest), rest.solids().len()), (5, 0));
    assert_eq!(free_edges(&rest).len(), 4);
    assert_eq!(faces(&brep(&doc, slot(u, 0))), 1);
    // ... and stitching them back gives the solid again.
    let st = add(
        &mut doc,
        FeatureBox::new(Stitch::new(vec![body0(b), slot(u, 0)], "0.001 mm")),
    );
    ok_health(&doc, st);
    let back = brep(&doc, body0(b));
    assert_eq!((faces(&back), back.solids().len()), (6, 1));
    assert_rel(volume(&back), 6000.0, 1e-12);
}

// ---- Done-when 4: reverse normal flips the chosen faces -------------------------------------------

/// `(reversed flag, outward normal at the face's centre)` per face.
fn orientations(s: &Shape) -> Vec<(bool, Vec3)> {
    let k = kernel();
    s.faces()
        .map(|f| {
            let [u0, u1, v0, v1] = s.face_uv_bounds(f);
            let uv = Point2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1));
            (
                s.face_reversed(f),
                k.eval_surface(s, f, uv).unwrap().normal.get(),
            )
        })
        .collect()
}

#[test]
fn dw4_reverse_normal_flips_the_chosen_faces() {
    // A lone face: its orientation flag and its normal flip; geometry stays.
    let mut doc = Document::new("reverse");
    let plate = add(&mut doc, FeatureBox::new(Sol27Body { kind: 0 }));
    let before = orientations(&brep(&doc, body0(plate)));
    let flag0 = before[0].0;
    let face = pick(
        &doc,
        body0(plate),
        TopoKind::Face,
        Point3::new(20.0, 15.0, 0.0),
    );
    let r = add(
        &mut doc,
        FeatureBox::new(ReverseNormal {
            faces: vec![face.clone()],
        }),
    );
    ok_health(&doc, r);
    let s = brep(&doc, body0(plate));
    valid(&s);
    let after = orientations(&s);
    assert_eq!(after[0].0, !before[0].0, "orientation flag flipped");
    assert!(after[0].1.dot(before[0].1) < -0.999_999, "normal flipped");
    assert_rel(area(&s), 1100.0, 1e-12);
    println!("dw4: plate normal {:?} → {:?}", before[0].1, after[0].1);

    // A stitched 8-face sheet: picking one face flips every face of its shell, so the sheet
    // stays consistently oriented.
    let sh = add(&mut doc, FeatureBox::new(Sol27Body { kind: 1 }));
    let before = orientations(&brep(&doc, body0(sh)));
    let (u, v) = (UV0[0] + 0.55, UV0[1]);
    let p = Point3::new(R * v.cos() * u.cos(), R * v.cos() * u.sin(), R * v.sin());
    let one = pick(&doc, body0(sh), TopoKind::Face, p);
    let r = add(
        &mut doc,
        FeatureBox::new(ReverseNormal { faces: vec![one] }),
    );
    ok_health(&doc, r);
    let s = brep(&doc, body0(sh));
    valid(&s);
    let after = orientations(&s);
    assert_eq!(after.len(), 8);
    for (i, (b, a)) in before.iter().zip(&after).enumerate() {
        assert_eq!(a.0, !b.0, "face {i} flag");
        assert!(a.1.dot(b.1) < -0.999_999, "face {i} normal");
    }
    // Twice is the original again.
    let face_now = pick(
        &doc,
        body0(plate),
        TopoKind::Face,
        Point3::new(20.0, 15.0, 0.0),
    );
    let r2 = add(
        &mut doc,
        FeatureBox::new(ReverseNormal {
            faces: vec![face_now],
        }),
    );
    ok_health(&doc, r2);
    assert_eq!(brep(&doc, body0(plate)).face_reversed(FaceId(0)), flag0);

    // Faces of a solid are refused.
    let b = a_box(&mut doc);
    let top = pick(&doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let r = add(
        &mut doc,
        FeatureBox::new(ReverseNormal { faces: vec![top] }),
    );
    assert!(
        matches!(health(&doc, r), Health::Error(_)),
        "{:?}",
        health(&doc, r)
    );
}

// ---- names across upstream edits (naming note §5.2) ---------------------------------------------

#[test]
fn names_survive_a_box_height_edit() {
    let mut doc = Document::new("names");
    // Patch merged into an open box; reference the patch face and a side face.
    let (b, _) = open_box(&mut doc);
    let boundary = edge_refs(&doc, body0(b), &top_edges(30.0));
    let mut p = Patch::new(boundary, PatchContinuity::Connected);
    p.merge = true;
    let f = add(&mut doc, FeatureBox::new(p));
    ok_health(&doc, f);
    let patch_face = pick(&doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let side = pick(
        &doc,
        body0(b),
        TopoKind::Face,
        Point3::new(10.0, 10.0, 15.0),
    );
    let name = format!("{:?}", patch_face.name);
    assert!(name.contains("Patch"), "the patch face is Patch#0: {name}");
    box_height(&mut doc, b, "40 mm");
    ok_health(&doc, f);
    exact(&doc, &patch_face);
    exact(&doc, &side);
    assert_rel(volume(&brep(&doc, body0(b))), 8000.0, 1e-9);

    // Unstitch the top, reverse it, stitch it back: the references hold across the edit.
    let mut doc = Document::new("names 2");
    let b = a_box(&mut doc);
    let top = pick(&doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let u = add(&mut doc, FeatureBox::new(Unstitch { faces: vec![top] }));
    let lone = pick(
        &doc,
        slot(u, 0),
        TopoKind::Face,
        Point3::new(5.0, 10.0, 30.0),
    );
    let r = add(
        &mut doc,
        FeatureBox::new(ReverseNormal { faces: vec![lone] }),
    );
    let st = add(
        &mut doc,
        FeatureBox::new(Stitch::new(vec![body0(b), slot(u, 0)], "0.001 mm")),
    );
    let stitched_top = pick(&doc, body0(b), TopoKind::Face, Point3::new(5.0, 10.0, 30.0));
    let stitched_side = pick(&doc, body0(b), TopoKind::Face, Point3::new(0.0, 10.0, 15.0));
    for id in [u, r, st] {
        ok_health(&doc, id);
    }
    box_height(&mut doc, b, "45 mm");
    for id in [u, r, st] {
        ok_health(&doc, id);
    }
    // The unstitch and reverse picks re-resolved (health Ok above); the stitched solid's faces
    // resolve exactly.
    exact(&doc, &stitched_top);
    exact(&doc, &stitched_side);
    let s = brep(&doc, body0(b));
    assert_eq!(s.solids().len(), 1);
    assert_rel(volume(&s), 9000.0, 1e-9);
}

#[test]
fn surface_ops_are_one_undo_step_each() {
    let mut doc = Document::new("undo");
    let (b, _) = open_box(&mut doc);
    let boundary = edge_refs(&doc, body0(b), &top_edges(30.0));
    let mut p = Patch::new(boundary, PatchContinuity::Connected);
    p.merge = true;
    add(&mut doc, FeatureBox::new(p));
    assert_eq!(brep(&doc, body0(b)).solids().len(), 1);
    assert!(doc.undo());
    doc.recompute_blocking(jobs()).unwrap();
    assert!(
        brep(&doc, body0(b)).solids().is_empty(),
        "back to the open box"
    );
}
