//! MESH-25 with the OCCT kernel: 20 synthetic CAD parts (boxes, holes, bosses, fillets as
//! cylinders and tori, cones, spheres, cross holes) built as OCCT solids, tessellated, and
//! converted back with the prismatic method. Each result must be a valid closed solid whose
//! faces sit on fitted analytic surfaces (the same surface classes as the source solid), with
//! the source's volume within 0.5 %; a fillet and an extrude-cut on the result succeed. Also
//! the feature lifecycle, the hex part timing and goldens.

use std::f64::consts::TAU;
use std::time::Instant;

use amg_brep::geom::{Curve3, GeomClass, Surface};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, CheckOpts, FilletOpts, FilletSpec, PrismExtent, PrismOpts, Shape,
    SubKind, TessQuality, UnifyOpts,
};
use amg_core::{Dir3, Plane, Vec3};
use amg_features::mesh::to_brep::{
    ConvertMethod, PrismaticConverted, convert_prismatic, prismatic_faces,
};
use amg_mesh::PrimitiveKind;

use super::*;

fn kernel() -> &'static dyn BrepKernel {
    amg_doc::naming::default_kernel()
}

fn opts() -> ConvertOpts {
    ConvertOpts {
        method: ConvertMethod::Prismatic,
        ..ConvertOpts::default()
    }
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

// ----------------------------------------------------------------------- OCCT parts

fn at(x: f64, y: f64, z: f64) -> Plane {
    Plane {
        origin: Point3::new(x, y, z),
        ..Plane::XY
    }
}

fn frame(o: Point3, n: Vec3) -> Plane {
    Plane::from_normal(o, Dir3::new_unchecked(n.normalize()))
}

fn bx(o: [f64; 3], s: [f64; 3]) -> Shape {
    kernel()
        .make_box(&at(o[0], o[1], o[2]), Vec3::from_array(s))
        .unwrap()
        .shape
}

fn cyl(o: [f64; 3], axis: Vec3, r: f64, h: f64) -> Shape {
    kernel()
        .make_cylinder(&frame(Point3::from_array(o), axis), r, h, TAU)
        .unwrap()
        .shape
}

fn bool_op(op: BoolOp, a: &Shape, b: &[Shape]) -> Shape {
    kernel()
        .boolean(op, std::slice::from_ref(a), b, &BoolOpts::default(), &ctx())
        .unwrap()
        .shape
}

fn cut(a: &Shape, b: &[Shape]) -> Shape {
    bool_op(BoolOp::Cut, a, b)
}

fn fuse(a: &Shape, b: &[Shape]) -> Shape {
    bool_op(BoolOp::Fuse, a, b)
}

/// `s` with every edge `pick` accepts rounded by `r`.
fn fillet(s: &Shape, r: f64, pick: impl Fn(&Curve3, Point3, Point3) -> bool) -> Shape {
    let edges: Vec<_> = s
        .edges()
        .filter(|&e| {
            let Some((c, t0, t1)) = s.curve(e) else {
                return false;
            };
            let (Some(a), Some(b)) = (c.point_at(t0), c.point_at(t1)) else {
                return false;
            };
            pick(&c, a, b)
        })
        .map(|e| (e, FilletSpec::Constant(r)))
        .collect();
    assert!(!edges.is_empty(), "no edge to fillet");
    kernel()
        .fillet(s, &edges, &FilletOpts::default(), &ctx())
        .unwrap()
        .shape
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// A vertical line edge at (x, y).
fn vertical_at(x: f64, y: f64) -> impl Fn(&Curve3, Point3, Point3) -> bool {
    move |c, a, b| {
        matches!(c, Curve3::Line { .. })
            && near(a.x, x)
            && near(a.y, y)
            && near(b.x, x)
            && near(b.y, y)
    }
}

/// A prism of the polygon `pts` (z = 0, counter-clockwise) to height `h`.
fn polygon_prism(pts: &[[f64; 2]], h: f64) -> Shape {
    let outer: Vec<Point3> = pts.iter().map(|p| Point3::new(p[0], p[1], 0.0)).collect();
    let face = kernel()
        .make_planar_polygon(&outer, &[], &amg_core::Tolerance::DEFAULT)
        .unwrap();
    kernel()
        .prism(
            &face,
            &PrismExtent::Vector(Vec3::new(0.0, 0.0, h)),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            &ctx(),
        )
        .unwrap()
        .shape
}

/// The 20 parts: name and OCCT solid.
fn parts() -> Vec<(&'static str, Shape)> {
    let z = Vec3::Z;
    let x = Vec3::X;
    let mut out: Vec<(&'static str, Shape)> = Vec::new();
    out.push(("box", bx([0.0; 3], [30.0, 20.0, 10.0])));
    out.push((
        "box_through_hole",
        cut(
            &bx([0.0; 3], [30.0, 20.0, 10.0]),
            &[cyl([15.0, 10.0, -1.0], z, 4.0, 12.0)],
        ),
    ));
    out.push((
        "box_blind_hole",
        cut(
            &bx([0.0; 3], [30.0, 20.0, 10.0]),
            &[cyl([12.0, 8.0, 4.0], z, 3.0, 7.0)],
        ),
    ));
    out.push((
        "plate_four_holes",
        cut(
            &bx([0.0; 3], [40.0, 30.0, 5.0]),
            &[
                cyl([6.0, 6.0, -1.0], z, 2.5, 7.0),
                cyl([34.0, 6.0, -1.0], z, 2.5, 7.0),
                cyl([34.0, 24.0, -1.0], z, 2.5, 7.0),
                cyl([6.0, 24.0, -1.0], z, 2.5, 7.0),
            ],
        ),
    ));
    out.push((
        "box_boss",
        fuse(
            &bx([0.0; 3], [30.0, 20.0, 10.0]),
            &[cyl([15.0, 10.0, 10.0], z, 5.0, 8.0)],
        ),
    ));
    out.push((
        "boss_with_bore",
        cut(
            &fuse(
                &bx([0.0; 3], [30.0, 20.0, 10.0]),
                &[cyl([15.0, 10.0, 10.0], z, 6.0, 8.0)],
            ),
            &[cyl([15.0, 10.0, -1.0], z, 3.0, 20.0)],
        ),
    ));
    out.push((
        "box_one_fillet",
        fillet(
            &bx([0.0; 3], [30.0, 20.0, 10.0]),
            3.0,
            vertical_at(30.0, 20.0),
        ),
    ));
    out.push((
        "box_four_fillets",
        fillet(&bx([0.0; 3], [30.0, 20.0, 10.0]), 4.0, |c, a, b| {
            matches!(c, Curve3::Line { .. }) && near(a.x, b.x) && near(a.y, b.y)
        }),
    ));
    {
        let base = fuse(
            &bx([0.0; 3], [30.0, 30.0, 6.0]),
            &[cyl([15.0, 15.0, 6.0], z, 5.0, 10.0)],
        );
        out.push((
            "boss_base_fillet",
            fillet(&base, 2.0, |c, a, _| {
                matches!(c, Curve3::Circle { radius, .. } if near(*radius, 5.0)) && near(a.z, 6.0)
            }),
        ));
    }
    out.push(("cylinder", cyl([0.0; 3], z, 10.0, 20.0)));
    out.push((
        "cone_frustum",
        kernel()
            .make_cone(&Plane::XY, 10.0, 5.0, 12.0, TAU)
            .unwrap()
            .shape,
    ));
    out.push((
        "stepped_shaft",
        fuse(
            &cyl([0.0; 3], z, 10.0, 10.0),
            &[cyl([0.0, 0.0, 10.0], z, 6.0, 15.0)],
        ),
    ));
    {
        let sink = kernel()
            .make_cone(&at(15.0, 10.0, 2.0), 2.0, 6.0, 4.0, TAU)
            .unwrap()
            .shape;
        out.push((
            "countersunk_plate",
            cut(
                &bx([0.0; 3], [30.0, 20.0, 6.0]),
                &[fuse(&cyl([15.0, 10.0, -1.0], z, 2.0, 4.0), &[sink])],
            ),
        ));
    }
    {
        let l = fuse(
            &bx([0.0; 3], [30.0, 20.0, 5.0]),
            &[bx([0.0, 0.0, 0.0], [5.0, 20.0, 25.0])],
        );
        out.push((
            "l_bracket_inner_fillet",
            fillet(&l, 3.0, |c, a, b| {
                matches!(c, Curve3::Line { .. })
                    && near(a.x, 5.0)
                    && near(b.x, 5.0)
                    && near(a.z, 5.0)
                    && near(b.z, 5.0)
            }),
        ));
    }
    {
        let hex: Vec<[f64; 2]> = (0..6)
            .map(|i| {
                let a = TAU * f64::from(i) / 6.0;
                [12.0 * a.cos(), 12.0 * a.sin()]
            })
            .collect();
        out.push((
            "hex_with_hole",
            cut(
                &polygon_prism(&hex, 8.0),
                &[cyl([0.0, 0.0, -1.0], z, 4.0, 10.0)],
            ),
        ));
    }
    out.push((
        "cross_holes",
        cut(
            &bx([0.0; 3], [30.0, 30.0, 30.0]),
            &[
                cyl([15.0, 15.0, -1.0], z, 6.0, 32.0),
                cyl([-1.0, 15.0, 15.0], x, 4.0, 32.0),
            ],
        ),
    ));
    out.push((
        "tube",
        cut(
            &cyl([0.0; 3], z, 10.0, 15.0),
            &[cyl([0.0, 0.0, -1.0], z, 7.0, 17.0)],
        ),
    ));
    out.push((
        "domed_cylinder",
        fuse(
            &cyl([0.0; 3], z, 8.0, 12.0),
            &[kernel()
                .make_sphere(&at(0.0, 0.0, 12.0), 8.0)
                .unwrap()
                .shape],
        ),
    ));
    out.push((
        "slotted_block",
        cut(
            &bx([0.0; 3], [40.0, 20.0, 10.0]),
            &[
                bx([12.0, 7.0, -1.0], [16.0, 6.0, 12.0]),
                cyl([12.0, 10.0, -1.0], z, 3.0, 12.0),
                cyl([28.0, 10.0, -1.0], z, 3.0, 12.0),
            ],
        ),
    ));
    out.push((
        "grooved_pulley",
        cut(
            &cyl([0.0; 3], z, 15.0, 10.0),
            &[kernel()
                .make_torus(&at(0.0, 0.0, 5.0), 16.0, 3.0, TAU)
                .unwrap()
                .shape],
        ),
    ));
    out
}

/// The tessellation of `s` as a welded, watertight mesh.
fn tess(s: &Shape) -> IndexedMesh {
    let q = TessQuality {
        linear: 0.01,
        angular: 0.25,
        relative: false,
        min_size: 0.0,
        max_linear_abs: None,
    };
    let t = kernel().tessellate(s, &q, &ctx()).unwrap();
    let (p, tris, _) = t.to_indexed_parts();
    IndexedMesh::new(p, tris).unwrap()
}

fn classes(s: &Shape) -> Vec<GeomClass> {
    let mut c: Vec<GeomClass> = s.faces().map(|f| s.surface(f).class()).collect();
    c.sort_by_key(|k| format!("{k:?}"));
    c
}

fn run(m: &IndexedMesh) -> (PrismaticConverted, f64) {
    let t = Instant::now();
    let c = convert_prismatic(kernel(), m, &opts(), &ctx()).unwrap();
    (c, t.elapsed().as_secs_f64())
}

/// A straight edge between two planar faces of `s`.
fn plane_plane_edge(s: &Shape) -> Option<amg_brep::EdgeId> {
    s.edges().find(|&e| {
        matches!(s.curve(e), Some((Curve3::Line { .. }, _, _)))
            && s.edge_faces(e).len() == 2
            && s.edge_faces(e)
                .iter()
                .all(|&f| matches!(s.surface(f), Surface::Plane(_)))
    })
}

/// An extrude-cut across the top of `s`: a 1 mm wide slot over the whole x extent, 1 mm
/// below the top, slightly off the bbox centre in y (so it crosses material, not only a hole).
fn extrude_cut(s: &Shape) -> Shape {
    let b = s.bbox();
    let c = (b.min + b.max) * 0.5;
    let top = b.max.z;
    let (y0, y1) = (c.y + 0.21, c.y + 1.21);
    let pts = [
        [b.min.x - 1.0, y0],
        [b.max.x + 1.0, y0],
        [b.max.x + 1.0, y1],
        [b.min.x - 1.0, y1],
    ]
    .map(|p| Point3::new(p[0], p[1], top + 0.5));
    let face = kernel()
        .make_planar_polygon(&pts, &[], &amg_core::Tolerance::DEFAULT)
        .unwrap();
    let tool = kernel()
        .prism(
            &face,
            &PrismExtent::Vector(Vec3::new(0.0, 0.0, -1.5)),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            &ctx(),
        )
        .unwrap()
        .shape;
    cut(s, &[tool])
}

#[test]
fn twenty_tessellated_cad_parts_convert_to_valid_analytic_solids() {
    println!(
        "{:<24} {:>6} {:>5} {:>5} {:>8} {:>10} {:>8} {:>7}",
        "part", "tris", "faces", "anal.", "src fcs", "vol err", "edges", "secs"
    );
    let mut total_faces = 0;
    let mut total_analytic = 0;
    for (name, src) in parts() {
        let src_report = kernel().check(&src, &CheckOpts::default());
        assert!(src_report.valid, "{name}: source {:?}", src_report.problems);
        // The reference faces: OCCT's booleans can leave coplanar faces split.
        let unified = kernel()
            .unify_same_domain(
                &src,
                &UnifyOpts {
                    faces: true,
                    edges: true,
                    concat_bsplines: false,
                    lin_tol: 1e-6,
                    ang_tol: 1e-9,
                },
            )
            .unwrap()
            .shape;
        let v0 = kernel().mass_props(&src).unwrap().volume;
        let m = tess(&src);
        let (c, secs) = run(&m);
        let s = &c.result.shape;
        let report = kernel().check(s, &CheckOpts::default());
        assert!(report.valid, "{name}: {:?}", report.problems);
        assert_eq!(s.solids().len(), 1, "{name}: one solid");
        let v = kernel().mass_props(s).unwrap().volume;
        let err = (v - v0).abs() / v0;
        assert!(err <= 5e-3, "{name}: volume {v} vs {v0} ({err:.2e})");
        let faces = s.count(SubKind::Face) as usize;
        let analytic = c.faces.analytic_faces();
        assert_eq!(c.faces.facet_faces(), 0, "{name}: no planar facet fallback");
        assert_eq!(
            classes(s),
            classes(&unified),
            "{name}: the source's surface classes"
        );
        assert_eq!(
            faces,
            unified.count(SubKind::Face) as usize,
            "{name}: faces"
        );
        assert!(c.face_source.iter().all(|&i| i != u32::MAX), "{name}");
        let kinds = c.faces.edges.iter().fold([0; 3], |mut k, e| {
            k[*e as usize] += 1;
            k
        });
        println!(
            "{name:<24} {:>6} {faces:>5} {analytic:>5} {:>8} {err:>10.2e} {:>8} {secs:>7.3}",
            m.face_count(),
            unified.count(SubKind::Face),
            format!("{}/{}/{}", kinds[0], kinds[1], kinds[2]),
        );
        total_faces += faces;
        total_analytic += analytic;

        // A fillet and an extrude-cut on the result.
        if let Some(e) = plane_plane_edge(s) {
            let r = kernel()
                .fillet(
                    s,
                    &[(e, FilletSpec::Constant(0.5))],
                    &FilletOpts::default(),
                    &ctx(),
                )
                .unwrap_or_else(|err| panic!("{name}: fillet: {err}"));
            assert!(
                kernel().check(&r.shape, &CheckOpts::default()).valid,
                "{name}"
            );
        } else {
            // No straight plane-plane edge (round parts): fillet a circular edge.
            let e = s
                .edges()
                .find(|&e| matches!(s.curve(e), Some((Curve3::Circle { .. }, _, _))))
                .expect("a circular edge");
            let r = kernel()
                .fillet(
                    s,
                    &[(e, FilletSpec::Constant(0.5))],
                    &FilletOpts::default(),
                    &ctx(),
                )
                .unwrap_or_else(|err| panic!("{name}: fillet: {err}"));
            assert!(
                kernel().check(&r.shape, &CheckOpts::default()).valid,
                "{name}"
            );
        }
        let pocket = extrude_cut(s);
        assert!(
            kernel().check(&pocket, &CheckOpts::default()).valid,
            "{name}: extrude-cut"
        );
        let vp = kernel().mass_props(&pocket).unwrap().volume;
        assert!(
            vp < v - 1e-6,
            "{name}: the cut removed material ({vp} vs {v})"
        );
    }
    println!("analytic faces: {total_analytic} of {total_faces}");
    assert_eq!(total_analytic, total_faces);
}

#[test]
fn fitted_surfaces_carry_the_source_dimensions() {
    let (_, src) = parts()
        .into_iter()
        .find(|(n, _)| *n == "boss_base_fillet")
        .unwrap();
    let f = prismatic_faces(&tess(&src), &opts(), &ctx()).unwrap();
    let mut torus = None;
    for r in &f.regions {
        if let amg_mesh::Primitive::Torus { major, minor, .. } = r.primitive {
            torus = Some((major, minor));
        }
    }
    let (major, minor) = torus.expect("the base fillet is a torus");
    assert!(
        (major - 7.0).abs() < 1e-6 && (minor - 2.0).abs() < 1e-6,
        "{major} {minor}"
    );
    assert_eq!(f.faces_of_kind(PrimitiveKind::Torus), 1);
}

#[test]
fn the_hex_part_timing() {
    let (m, regions) = mechanical();
    let _warm = run(&grid_box([1.0, 1.0, 1.0], 1));
    let (c, secs) = run(&m);
    let s = &c.result.shape;
    assert!(kernel().check(s, &CheckOpts::default()).valid);
    println!(
        "MESH-25 hex part (default 0.001 mm): {} tris -> {} faces ({} cylindrical, {} facets), \
         {secs:.3} s; faceted regions {regions}",
        m.face_count(),
        s.count(SubKind::Face),
        c.faces.faces_of_kind(PrimitiveKind::Cylinder),
        c.faces.facet_faces(),
    );
    // The subdivided hole facets have their edge midpoints on the chords (up to 0.006 mm
    // inside the cylinder): with a 0.01 mm tolerance the hole is one cylinder.
    let t = Instant::now();
    let loose = ConvertOpts {
        fit_tolerance: 0.01,
        ..opts()
    };
    let c2 = convert_prismatic(kernel(), &m, &loose, &ctx()).unwrap();
    let secs2 = t.elapsed().as_secs_f64();
    let s2 = &c2.result.shape;
    assert!(kernel().check(s2, &CheckOpts::default()).valid);
    assert_eq!(s2.solids().len(), 1);
    assert_eq!(c2.faces.faces_of_kind(PrimitiveKind::Cylinder), 1);
    assert_eq!(s2.count(SubKind::Face), 9, "top, bottom, 6 sides, the hole");
    println!(
        "MESH-25 hex part (0.01 mm): {} faces, volume {} vs mesh {}, {secs2:.3} s",
        s2.count(SubKind::Face),
        kernel().mass_props(s2).unwrap().volume,
        m.signed_volume()
    );
    assert!(secs < 5.0 && secs2 < 5.0, "{secs} / {secs2} s");
}

/// B-rep metrics and surface classes against `tests/golden/mesh/<case>.toml` (`AMG_BLESS=1`
/// writes it): volume and area to 1e-7 relative, counts exact.
fn check_golden(case: &str, s: &Shape) {
    let mp = kernel().mass_props(s).unwrap();
    let f = s.count(SubKind::Face);
    let e = s.count(SubKind::Edge);
    let v = s.count(SubKind::Vertex);
    let cls = classes(s);
    let count = |k: GeomClass| cls.iter().filter(|&&c| c == k).count();
    let path = amg_testkit::golden_dir()
        .join("mesh")
        .join(format!("{case}.toml"));
    let kinds = [
        ("planes", GeomClass::Plane),
        ("cylinders", GeomClass::Cylinder),
        ("cones", GeomClass::Cone),
        ("spheres", GeomClass::Sphere),
        ("tori", GeomClass::Torus),
    ];
    if std::env::var("AMG_BLESS").as_deref() == Ok("1") {
        let mut text = format!(
            "# B-rep metrics of mesh/{case} (S07 MESH-25, prismatic). Written by `AMG_BLESS=1`.\n\n\
             [tolerances]\nrel = 1e-7\n\n[metrics]\nvolume = {:?}\narea = {:?}\nfaces = {f}\n\
             edges = {e}\nvertices = {v}\n",
            mp.volume, mp.area
        );
        for (k, c) in kinds {
            text.push_str(&format!("{k} = {}\n", count(c)));
        }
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
    for (k, c) in kinds {
        assert_eq!(
            g[k].as_integer().unwrap(),
            i64::try_from(count(c)).unwrap(),
            "{case}.{k}"
        );
    }
}

#[test]
fn prismatic_goldens() {
    for (name, src) in parts() {
        let golden = match name {
            "box_four_fillets" => "convert_prismatic_box_four_fillets",
            "boss_base_fillet" => "convert_prismatic_boss_base_fillet",
            "cross_holes" => "convert_prismatic_cross_holes",
            "domed_cylinder" => "convert_prismatic_domed_cylinder",
            _ => continue,
        };
        let (c, _) = run(&tess(&src));
        check_golden(golden, &c.result.shape);
    }
}

#[test]
fn the_prismatic_feature_is_undoable_and_survives_save_load() {
    amg_features::mesh::link();
    let (_, src) = parts()
        .into_iter()
        .find(|(n, _)| *n == "box_through_hole")
        .unwrap();
    let mut doc = Document::new("convert");
    let a = add_feature(
        &mut doc,
        FeatureBox::new(ConvertMeshSource { mesh: tess(&src) }),
    );
    let mut f = MeshConvertFeature::new(body(a));
    f.method = ConvertMethod::Prismatic;
    let c = add_feature(&mut doc, FeatureBox::new(f));
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(health(&doc, c), Health::Ok);
    let out = BodyId { origin: c, slot: 0 };
    let shape = |doc: &Document| match &doc.evaluated().body(out).unwrap().geom {
        BodyGeom::Solid(s) => s.brep().unwrap().clone(),
        other => panic!("{other:?}"),
    };
    let s = shape(&doc);
    assert_eq!(s.count(SubKind::Face), 7, "6 planes and the hole");
    assert!(doc.evaluated().body(out).unwrap().naming.is_some());
    let vol = kernel().mass_props(&s).unwrap().volume;
    assert!(doc.undo());
    doc.recompute_blocking(jobs()).unwrap();
    assert!(doc.evaluated().body(out).is_none());
    assert!(doc.redo());
    doc.recompute_blocking(jobs()).unwrap();
    assert_eq!(shape(&doc).count(SubKind::Face), 7);
    let path = std::env::temp_dir().join(format!("amg-mesh25-{}.amg", std::process::id()));
    amg_doc::save(&path, &doc.snapshot(), &amg_doc::SaveOptions::default()).unwrap();
    let mut reopened = amg_doc::load(&path).unwrap().into_document();
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(path.with_extension("amg.bak"));
    reopened.recompute_blocking(jobs()).unwrap();
    assert_eq!(health(&reopened, c), Health::Ok);
    let v2 = kernel().mass_props(&shape(&reopened)).unwrap().volume;
    assert!((v2 - vol).abs() <= 1e-9 * vol, "{v2} vs {vol}");
}
