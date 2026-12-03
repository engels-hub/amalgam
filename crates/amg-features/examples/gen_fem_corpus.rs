//! Regenerates the CAD part of the S13 meshing corpus, `testdata/fem/corpus/*.obj` (FEM-02,
//! note §11): B-rep solids tessellated by OCCT (BREP-08) with one OBJ group per B-rep face
//! (`g patch_<face id>`), the surface `amg_features::sim::study_geometry` will hand to the
//! mesher.
//!
//! ```sh
//! AMG_OCCT_DIR=... cargo run -p amg-features --features occt --example gen_fem_corpus
//! ```
//!
//! Sources: the S02 fixtures (`testdata/brep/*.brep`, `testdata/brep/step/*.step` solids) and
//! machine-part models built here with the kernel (brackets, flanges, shelled boxes, shafts,
//! ribs, thin fins). Tessellation follows note §4.2: linear deflection 1e-3 of the bounding-box
//! diagonal (≤ 0.1 × the smallest element at the default 10 % size), angular 15°.
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "corpus generator"
)]

use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use amg_brep::io::read_step;
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, ChamferSpec, EdgeId, FaceId, FilletOpts, FilletSpec, ImportOpts,
    JobCtx, KernelConfig, OcctKernel, OffsetJoin, PrismExtent, PrismOpts, Shape, ShellOpts,
    TessQuality,
};
use amg_core::{Dir3, Line3, Plane, Point3, Tolerance, Transform, Vec3};

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn k() -> &'static OcctKernel {
    static K: std::sync::OnceLock<OcctKernel> = std::sync::OnceLock::new();
    K.get_or_init(|| OcctKernel::new(KernelConfig::default()))
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn at(p: [f64; 3]) -> Plane {
    Plane {
        origin: Point3::from_array(p),
        ..Plane::XY
    }
}

fn bx(o: [f64; 3], s: [f64; 3]) -> Shape {
    k().make_box(&at(o), Vec3::from_array(s)).unwrap().shape
}

/// Cylinder along +z from `o`.
fn cyl(o: [f64; 3], r: f64, h: f64) -> Shape {
    k().make_cylinder(&at(o), r, h, TAU).unwrap().shape
}

/// Cylinder along `dir` from `o`.
fn cyl_dir(o: [f64; 3], dir: Vec3, r: f64, h: f64) -> Shape {
    let plane = Plane::from_normal(Point3::from_array(o), Dir3::new_unchecked(dir.normalize()));
    k().make_cylinder(&plane, r, h, TAU).unwrap().shape
}

fn fuse(a: Shape, b: &[Shape]) -> Shape {
    k().boolean(BoolOp::Fuse, &[a], b, &BoolOpts::default(), &ctx())
        .unwrap()
        .shape
}

fn cut(a: Shape, b: &[Shape]) -> Shape {
    k().boolean(BoolOp::Cut, &[a], b, &BoolOpts::default(), &ctx())
        .unwrap()
        .shape
}

/// Extrusion of a closed polygon in the plane z = z0 by `h` along +z.
fn prism(poly: &[[f64; 2]], z0: f64, h: f64) -> Shape {
    let pts: Vec<Point3> = poly.iter().map(|p| Point3::new(p[0], p[1], z0)).collect();
    let face = k()
        .make_planar_polygon(&pts, &[], &Tolerance::default())
        .unwrap();
    k().prism(
        &face,
        &PrismExtent::Vector(Vec3::new(0.0, 0.0, h)),
        &PrismOpts {
            taper: 0.0,
            merge_coplanar: true,
        },
        &ctx(),
    )
    .unwrap()
    .shape
}

/// Solid of revolution about z of a closed (r, z) polygon in the xz plane.
fn revolve(profile: &[[f64; 2]]) -> Shape {
    let pts: Vec<Point3> = profile
        .iter()
        .map(|p| Point3::new(p[0], 0.0, p[1]))
        .collect();
    let face = k()
        .make_planar_polygon(&pts, &[], &Tolerance::default())
        .unwrap();
    k().revol(
        &face,
        &Line3 {
            point: Point3::ZERO,
            dir: Dir3::Z,
        },
        TAU,
        &ctx(),
    )
    .unwrap()
    .shape
}

/// Edges of `s` whose both ends satisfy `pred`.
fn edges_where(s: &Shape, pred: impl Fn(Point3) -> bool) -> Vec<EdgeId> {
    s.edges()
        .filter(|&e| {
            k().edge_ends(s, e)
                .is_ok_and(|ends| pred(ends.p0) && pred(ends.p1))
        })
        .collect()
}

fn fillet(s: Shape, edges: &[EdgeId], r: f64) -> Shape {
    if edges.is_empty() {
        return s;
    }
    let spec: Vec<(EdgeId, FilletSpec)> = edges
        .iter()
        .map(|&e| (e, FilletSpec::Constant(r)))
        .collect();
    match k().fillet(&s, &spec, &FilletOpts::default(), &ctx()) {
        Ok(r) => r.shape,
        Err(e) => {
            println!("  (fillet skipped: {e})");
            s
        }
    }
}

fn chamfer(s: Shape, edges: &[EdgeId], d: f64) -> Shape {
    if edges.is_empty() {
        return s;
    }
    let spec: Vec<(EdgeId, ChamferSpec)> =
        edges.iter().map(|&e| (e, ChamferSpec::Equal(d))).collect();
    match k().chamfer(&s, &spec, &ctx()) {
        Ok(r) => r.shape,
        Err(e) => {
            println!("  (chamfer skipped: {e})");
            s
        }
    }
}

fn shell(s: Shape, remove: &[FaceId], t: f64) -> Shape {
    k().shell(
        &s,
        remove,
        &ShellOpts {
            thickness: -t,
            join: OffsetJoin::Arc,
            per_face: Vec::new(),
            tol: 1e-4,
        },
        &ctx(),
    )
    .unwrap()
    .shape
}

/// Faces of `s` whose centroid satisfies `pred` (by tessellation, coarse).
fn faces_where(s: &Shape, pred: impl Fn(Point3) -> bool) -> Vec<FaceId> {
    let t = k().tessellate(s, &TessQuality::preview(), &ctx()).unwrap();
    let (pos, tris, face) = t.to_indexed_parts();
    let mut sum = std::collections::BTreeMap::<u32, (Vec3, f64)>::new();
    for (tri, f) in tris.iter().zip(&face) {
        let c = (pos[tri[0] as usize] + pos[tri[1] as usize] + pos[tri[2] as usize]) / 3.0;
        let e = sum.entry(*f).or_insert((Vec3::ZERO, 0.0));
        e.0 += c;
        e.1 += 1.0;
    }
    sum.into_iter()
        .filter(|(_, (c, n))| pred(*c / *n))
        .map(|(f, _)| FaceId(f))
        .collect()
}

fn read_brep(name: &str) -> Shape {
    let path = repo().join(format!("testdata/brep/{name}.brep"));
    Shape::read_text(std::io::BufReader::new(std::fs::File::open(path).unwrap())).unwrap()
}

/// Solids of a STEP fixture, placed (instances get their transforms).
fn step_solids(name: &str) -> Vec<Shape> {
    let path = repo().join(format!("testdata/brep/step/{name}.step"));
    let model = read_step(&path, &ImportOpts::default(), &ctx()).unwrap();
    let mut out = Vec::new();
    fn walk(n: &amg_brep::ForeignNode, t: Transform, out: &mut Vec<Shape>) {
        let t = t * n.transform;
        if let Some(s) = &n.shape {
            for solid in s.solids() {
                out.push(solid.transformed(&t).unwrap());
            }
        }
        for c in &n.children {
            walk(c, t, out);
        }
    }
    for r in &model.roots {
        walk(r, Transform::IDENTITY, &mut out);
    }
    out
}

/// The CAD corpus: (id, description, solid).
fn parts() -> Vec<(&'static str, &'static str, Shape)> {
    let mut v: Vec<(&'static str, &'static str, Shape)> = Vec::new();
    // --- S02 fixtures ---
    for (id, name, desc) in [
        ("brep_box", "box", "S02 fixture box.brep"),
        ("brep_cylinder", "cylinder", "S02 fixture cylinder.brep"),
        ("brep_cone", "cone", "S02 fixture cone.brep"),
        ("brep_sphere", "sphere", "S02 fixture sphere.brep"),
        ("brep_torus", "torus", "S02 fixture torus.brep"),
        (
            "brep_filleted_box",
            "filleted_box",
            "S02 fixture filleted_box.brep (26 faces)",
        ),
        (
            "brep_plate_with_holes",
            "plate_with_holes",
            "S02 fixture plate_with_holes.brep (1030 faces)",
        ),
    ] {
        v.push((id, desc, read_brep(name)));
    }
    let base = step_solids("bolt_pattern").into_iter().next().unwrap();
    v.push((
        "step_bolt_pattern_base",
        "S02 STEP bolt_pattern.step, first solid",
        base,
    ));
    let inch = step_solids("inch_block").into_iter().next().unwrap();
    v.push((
        "step_inch_block",
        "S02 STEP inch_block.step (read in mm)",
        inch,
    ));

    // --- machine parts built with the kernel ---
    // L-bracket with two holes and a filleted inner edge.
    let l = fuse(
        bx([0.0, 0.0, 0.0], [60.0, 40.0, 6.0]),
        &[bx([0.0, 0.0, 0.0], [6.0, 40.0, 50.0])],
    );
    let l = cut(
        l,
        &[
            cyl([35.0, 12.0, -1.0], 3.5, 8.0),
            cyl([35.0, 28.0, -1.0], 3.5, 8.0),
            cyl_dir([-1.0, 20.0, 35.0], Vec3::X, 4.0, 8.0),
        ],
    );
    let inner = edges_where(&l, |p| (p.x - 6.0).abs() < 1e-6 && (p.z - 6.0).abs() < 1e-6);
    v.push((
        "l_bracket",
        "L-bracket 60×40×50, t 6, three holes, inner fillet r 4",
        fillet(l, &inner, 4.0),
    ));

    // Flange with hub, bore and six bolt holes.
    let fl = fuse(cyl([0.0; 3], 40.0, 8.0), &[cyl([0.0; 3], 16.0, 25.0)]);
    let mut holes = vec![cyl([0.0, 0.0, -1.0], 8.0, 30.0)];
    for i in 0..6 {
        let a = TAU * f64::from(i) / 6.0;
        holes.push(cyl([30.0 * a.cos(), 30.0 * a.sin(), -1.0], 3.2, 10.0));
    }
    v.push((
        "flange",
        "flange Ø80×8 with hub Ø32×25, bore Ø16, 6 × Ø6.4 holes",
        cut(fl, &holes),
    ));

    // Shelled box (thin walls 2 mm), open top.
    let sb = bx([0.0; 3], [60.0, 40.0, 30.0]);
    let top = faces_where(&sb, |c| (c.z - 30.0).abs() < 1e-6);
    v.push((
        "shelled_box",
        "box 60×40×30 shelled to 2 mm walls, open top",
        shell(sb, &top, 2.0),
    ));

    // Thin tube.
    v.push((
        "tube",
        "tube Ø24/Ø20 × 80",
        cut(
            cyl([0.0; 3], 12.0, 80.0),
            &[cyl([0.0, 0.0, -1.0], 10.0, 82.0)],
        ),
    ));

    // Stepped shaft with chamfered ends.
    let shaft = fuse(
        cyl([0.0; 3], 10.0, 40.0),
        &[
            cyl([0.0, 0.0, 40.0], 7.0, 30.0),
            cyl([0.0, 0.0, 70.0], 5.0, 20.0),
        ],
    );
    let ends = edges_where(&shaft, |p| p.z.abs() < 1e-6 || (p.z - 90.0).abs() < 1e-6);
    v.push((
        "stepped_shaft",
        "stepped shaft Ø20/Ø14/Ø10, chamfered ends",
        chamfer(shaft, &ends, 1.0),
    ));

    // Ribbed plate.
    let mut ribs = Vec::new();
    for i in 0..3 {
        ribs.push(bx(
            [10.0 + 29.0 * f64::from(i), 0.0, 4.0],
            [2.0, 60.0, 15.0],
        ));
    }
    v.push((
        "rib_plate",
        "plate 80×60×4 with three 2 mm ribs, 15 mm high",
        fuse(bx([0.0; 3], [80.0, 60.0, 4.0]), &ribs),
    ));

    // Block with a pocket and a filleted pocket floor edge.
    let pb = cut(
        bx([0.0; 3], [50.0, 50.0, 30.0]),
        &[bx([10.0, 10.0, 10.0], [30.0, 30.0, 21.0])],
    );
    v.push(("pocket_block", "block 50×50×30 with a 30×30×20 pocket", pb));

    // Clevis: block with slot and cross hole.
    let cl = cut(
        bx([0.0; 3], [30.0, 20.0, 40.0]),
        &[
            bx([-1.0, 6.0, 15.0], [32.0, 8.0, 26.0]),
            cyl_dir([15.0, -1.0, 30.0], Vec3::Y, 4.0, 22.0),
        ],
    );
    v.push(("clevis", "clevis 30×20×40, 8 mm slot, Ø8 cross hole", cl));

    // Bracket with a triangular gusset.
    let gb = fuse(
        bx([0.0; 3], [50.0, 30.0, 5.0]),
        &[bx([0.0, 0.0, 0.0], [5.0, 30.0, 50.0]), {
            let g = prism(&[[5.0, 5.0], [45.0, 5.0], [5.0, 45.0]], 0.0, 4.0);
            // Rotate the xy triangle into the xz plane at y = 13.
            g.transformed(&Transform::from_mat3_translation(
                amg_core::Mat3::from_rotation_x(PI / 2.0),
                Vec3::new(0.0, 17.0, 0.0),
            ))
            .unwrap()
        }],
    );
    v.push((
        "gusset_bracket",
        "angle bracket 50×30×50, t 5, with a 4 mm gusset",
        gb,
    ));

    // Hex nut.
    let hex: Vec<[f64; 2]> = (0..6)
        .map(|i| {
            let a = TAU * f64::from(i) / 6.0;
            [12.0 * a.cos(), 12.0 * a.sin()]
        })
        .collect();
    v.push((
        "hex_nut",
        "hex nut 24 a/c × 10, bore Ø12",
        cut(prism(&hex, 0.0, 10.0), &[cyl([0.0, 0.0, -1.0], 6.0, 12.0)]),
    ));

    // V-groove pulley.
    v.push((
        "pulley",
        "pulley Ø60 with a V groove and Ø12 bore",
        revolve(&[
            [6.0, 0.0],
            [30.0, 0.0],
            [30.0, 6.0],
            [24.0, 10.0],
            [30.0, 14.0],
            [30.0, 20.0],
            [6.0, 20.0],
        ]),
    ));

    // Bearing housing.
    let bh = fuse(
        bx([-35.0, -20.0, 0.0], [70.0, 40.0, 10.0]),
        &[cyl([0.0; 3], 20.0, 30.0)],
    );
    let bh = cut(
        bh,
        &[
            cyl([0.0, 0.0, -1.0], 13.0, 32.0),
            cyl([-27.0, 0.0, -1.0], 3.5, 12.0),
            cyl([27.0, 0.0, -1.0], 3.5, 12.0),
        ],
    );
    v.push((
        "bearing_housing",
        "bearing housing: base 70×40×10, boss Ø40×30, bore Ø26",
        bh,
    ));

    // Star "gear" (small features: 24 teeth).
    let star: Vec<[f64; 2]> = (0..48)
        .map(|i| {
            let a = TAU * f64::from(i) / 48.0;
            let r = if i % 2 == 0 { 25.0 } else { 22.0 };
            [r * a.cos(), r * a.sin()]
        })
        .collect();
    v.push((
        "star_gear",
        "24-tooth star gear Ø50 × 8, bore Ø10",
        cut(prism(&star, 0.0, 8.0), &[cyl([0.0, 0.0, -1.0], 5.0, 10.0)]),
    ));

    // Heat sink with thin fins.
    let mut fins = Vec::new();
    for i in 0..8 {
        fins.push(bx([2.0 + 5.0 * f64::from(i), 0.0, 3.0], [1.2, 40.0, 20.0]));
    }
    v.push((
        "heat_sink",
        "heat sink 40×40×3 base, eight 1.2 mm fins 20 mm high",
        fuse(bx([0.0; 3], [40.0, 40.0, 3.0]), &fins),
    ));

    // Filleted block (all edges).
    let fb = bx([0.0; 3], [40.0, 30.0, 20.0]);
    let all: Vec<EdgeId> = fb.edges().collect();
    v.push((
        "filleted_block",
        "block 40×30×20, all edges filleted r 3",
        fillet(fb, &all, 3.0),
    ));

    v
}

/// Writes `positions`, `tris` (0-based) grouped by face id as OBJ.
fn write_obj(path: &Path, header: &str, pos: &[Point3], tris: &[[u32; 3]], face: &[u32]) {
    let mut s = String::new();
    for line in header.lines() {
        writeln!(s, "# {line}").unwrap();
    }
    for p in pos {
        writeln!(s, "v {} {} {}", p.x, p.y, p.z).unwrap();
    }
    let mut order: Vec<usize> = (0..tris.len()).collect();
    order.sort_by_key(|&i| (face[i], i));
    let mut cur = u32::MAX;
    for i in order {
        if face[i] != cur {
            cur = face[i];
            writeln!(s, "g patch_{cur}").unwrap();
        }
        let t = tris[i];
        writeln!(s, "f {} {} {}", t[0] + 1, t[1] + 1, t[2] + 1).unwrap();
    }
    std::fs::write(path, s).unwrap();
}

fn main() {
    let dir = repo().join("testdata/fem/corpus");
    std::fs::create_dir_all(&dir).unwrap();
    let ctx = ctx();
    for (id, desc, shape) in parts() {
        let solids = shape.solids();
        assert_eq!(solids.len(), 1, "{id}: {} solids", solids.len());
        let report = k().check(&shape, &amg_brep::CheckOpts::default());
        let q = TessQuality {
            linear: 1e-3,
            angular: 15f64.to_radians(),
            relative: true,
            min_size: 0.0,
            max_linear_abs: None,
        };
        let t = k().tessellate(&shape, &q, &ctx).unwrap();
        let (pos, tris, face) = t.to_indexed_parts();
        let vol = k().mass_props(&shape).map(|m| m.volume).unwrap_or(f64::NAN);
        let header = format!(
            "S13 FEM-02 meshing corpus: {id}\n{desc}\nunits mm; one group per B-rep face (patch_<FaceId>)\n\
             B-rep volume {vol:.6} mm3, {} faces, valid {}\n\
             generated by `cargo run -p amg-features --features occt --example gen_fem_corpus`",
            shape.faces().len(),
            report.valid
        );
        let path = dir.join(format!("{id}.obj"));
        write_obj(&path, &header, &pos, &tris, &face);
        println!(
            "{id}: {} faces, {} triangles, volume {vol:.3}, valid {}",
            shape.faces().len(),
            tris.len(),
            report.valid
        );
    }
}
