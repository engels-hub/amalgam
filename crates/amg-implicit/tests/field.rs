//! IMP-16: fields and grading. S08 Done-when: a gyroid with its wall thickness ramped in z
//! (0.5 → 1.5 mm over 40 mm) measured per 5 mm slab on the mesh (MESH-11), graded strut radii
//! equal to the ramp at the beam end nodes, `FieldExpr` table tests (values and errors with
//! spans), image fields equal to the pixels at pixel centres, and a finite-difference test of
//! the Lipschitz bound of field-driven graphs. Plus interval conservativeness, `AMGI` round
//! trips, the GPU split, validation errors, goldens and (ignored) cost measurements.

#![allow(clippy::expect_used, clippy::float_cmp, reason = "tests")]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Quat, Transform, Vec3};
use amg_implicit::{
    Backend, BeamGraph, FieldExpr, FieldNode, GpuEvaluator, GraphBuilder, GrayImage, GridKind,
    ImplicitError, LatticeNode, MeshOpts, MeshReport, Node, NodeId, Primitive, Ramp, RampCurve,
    SampleRequest, SampledGrid, Scalar, SdfGraph, Similarity, Skin, StrutCell, TpmsKind, TpmsMode,
    UnitCell, sample, to_mesh,
};
use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::iso::ScalarField;
use amg_mesh::{
    AnalyzeOpts, BoolOp, ComputeBackend, IndexedMesh, ShellSide, ThicknessOpts, analyze,
    wall_thickness,
};
use amg_testkit::TriSoup;
use common::Rng;

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn raw_opts(h: f64) -> MeshOpts {
    MeshOpts {
        decimate_tolerance: None,
        backend: Backend::Cpu,
        ..MeshOpts::new(h)
    }
}

fn mesh(g: &SdfGraph, o: &MeshOpts) -> (IndexedMesh, MeshReport) {
    to_mesh(g, o, None, &ctx()).expect("to_mesh")
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn assert_watertight(m: &IndexedMesh, what: &str) {
    assert!(!m.tris.is_empty(), "{what}: empty mesh");
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).expect("analyze");
    assert!(
        r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted,
        "{what}: closed {} manifold {} oriented {} inverted {}",
        r.is_closed,
        r.is_manifold,
        r.is_oriented,
        r.is_inverted,
    );
}

fn expr(src: &str) -> Arc<FieldExpr> {
    Arc::new(FieldExpr::parse(src).expect("parses"))
}

fn expr_in(src: &str, domain: Aabb3) -> Arc<FieldExpr> {
    Arc::new(
        FieldExpr::parse(src)
            .expect("parses")
            .with_domain(domain)
            .expect("domain"),
    )
}

fn ramp(i0: f64, i1: f64, o0: f64, o1: f64, curve: RampCurve) -> Ramp {
    Ramp {
        input: [i0, i1],
        output: [o0, o1],
        curve,
    }
}

fn rotated(t: Vec3) -> Transform {
    Transform::from_rotation_translation(
        Quat::from_euler(amg_core::glam::EulerRot::XYZ, 0.3, -0.2, 0.45),
        t,
    )
}

/// `n ∩ box(centre, half)` in `b`.
fn clip(b: &mut GraphBuilder, n: NodeId, centre: Vec3, half: Vec3) -> NodeId {
    let bx = b
        .add(Node::Prim(Primitive::Box {
            half,
            corner_r: 0.0,
        }))
        .expect("box");
    let bx = b
        .add(Node::Xform {
            child: bx,
            xf: Similarity::translation(centre),
        })
        .expect("xform");
    b.add(Node::Bool {
        op: BoolOp::Intersection,
        a: n,
        b: bx,
        blend: 0.0,
    })
    .expect("bool")
}

fn percentile(v: &mut [f64], q: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

// ── Done-when 3: FieldExpr table ────────────────────────────────────────────────────────

/// Values at the point (2, 3, 4).
fn value_cases() -> Vec<(&'static str, f64)> {
    use std::f64::consts::{E, PI};
    let (x, y, z) = (2.0f64, 3.0f64, 4.0f64);
    vec![
        ("1", 1.0),
        ("x", x),
        ("y", y),
        ("z", z),
        ("x+y*z", x + y * z),
        ("(x+y)*z", (x + y) * z),
        ("x-y-z", x - y - z),
        ("x/y/z", x / y / z),
        ("2^3^2", 512.0),
        ("(2^3)^2", 64.0),
        ("-x^2", -(x * x)),
        ("(-x)^2", x * x),
        ("-2^2", -4.0),
        ("x^-1", 0.5),
        ("--x", x),
        ("+x", x),
        ("-(x+y)", -(x + y)),
        ("sin(pi/2)", 1.0),
        ("cos(0)", 1.0),
        ("tan(pi/4)", (PI / 4.0).tan()),
        ("sqrt(16)", 4.0),
        ("abs(-3)", 3.0),
        ("exp(0)", 1.0),
        ("min(x, y)", x),
        ("max(x, y)", y),
        ("clamp(z, 0, 3)", 3.0),
        ("clamp(-x, 0, 3)", 0.0),
        ("clamp(y, 0, 5)", y),
        ("hypot(3, 4)", 5.0),
        ("hypot(x, y, z)", (x * x + y * y + z * z).sqrt()),
        ("1e3", 1000.0),
        ("1.5e-3", 0.0015),
        (".5", 0.5),
        ("2.", 2.0),
        ("1E2", 100.0),
        ("  x   +\ty\n", x + y),
        ("pi", PI),
        ("2*pi*x", 2.0 * PI * x),
        ("sin(x)^2 + cos(x)^2", x.sin().powi(2) + x.cos().powi(2)),
        ("x*y*z", x * y * z),
        ("x - -y", x + y),
        ("x*-y", -x * y),
        ("x^0.5", x.sqrt()),
        ("(x+1)/(y-1)", (x + 1.0) / (y - 1.0)),
        ("abs(x - y)", 1.0),
        ("max(min(x, y), z)", z),
        ("0.5 + z/40", 0.5 + z / 40.0),
        ("exp(-x)", (-x).exp()),
        ("sqrt(x*x + y*y)", (x * x + y * y).sqrt()),
        ("sin(x)*cos(y)", x.sin() * y.cos()),
        ("2^-2", 0.25),
        ("z^2/2", z * z / 2.0),
        ("((((x))))", x),
        ("min(1, 2) + max(3, 4)", 5.0),
        ("x/0.5", x / 0.5),
        ("1 - 2 + 3", 2.0),
        ("8/4/2", 1.0),
        ("2*3^2", 18.0),
        ("-x*y", -x * y),
        ("abs(sin(x))", x.sin().abs()),
        ("clamp(x*10, -1, 1)", 1.0),
        ("tan(0)", 0.0),
        ("exp(1)", E),
        ("x^2^0.5", x.powf(2f64.sqrt())),
        ("hypot(x - 2, y - 3)", 0.0),
        ("cos(x) - cos(-x)", 0.0),
        ("3 * (x - 1) ^ 2", 3.0),
    ]
}

/// (source, error span, part of the message).
fn error_cases() -> Vec<(String, std::ops::Range<usize>, &'static str)> {
    let deep = format!("{}x{}", "(".repeat(70), ")".repeat(70));
    let long = "x+".repeat(9000) + "x";
    vec![
        (String::new(), 0..0, "empty expression"),
        ("   ".into(), 3..3, "empty expression"),
        ("x +".into(), 3..3, "found the end of the expression"),
        ("x + * y".into(), 4..5, "expected a number"),
        ("(x".into(), 2..2, "expected `)` to close the `(` at 0"),
        ("x)".into(), 1..2, "unmatched `)`"),
        ("2x".into(), 1..2, "missing operator before `x`"),
        ("x y".into(), 2..3, "missing operator"),
        ("w".into(), 0..1, "unknown variable `w`"),
        ("X".into(), 0..1, "unknown variable `X`"),
        ("x + foo(1)".into(), 4..7, "unknown function `foo`"),
        ("sin".into(), 0..3, "needs arguments"),
        ("sin(1, 2)".into(), 0..9, "`sin` takes 1 argument, found 2"),
        ("min(x)".into(), 0..6, "`min` takes 2 arguments, found 1"),
        (
            "clamp(x, 1)".into(),
            0..11,
            "`clamp` takes 3 arguments, found 2",
        ),
        (
            "hypot(x)".into(),
            0..8,
            "`hypot` takes 2 or 3 arguments, found 1",
        ),
        ("sin()".into(), 0..5, "found 0"),
        ("x(1)".into(), 0..1, "`x` is not a function"),
        ("pi(2)".into(), 0..2, "`pi` is not a function"),
        ("1e".into(), 0..2, "malformed number `1e`"),
        ("1e+".into(), 0..3, "malformed number `1e+`"),
        (".".into(), 0..1, "malformed number `.`"),
        ("1e999".into(), 0..5, "out of range"),
        ("x # y".into(), 2..3, "unexpected character `#`"),
        ("x + é".into(), 4..6, "unexpected character `é`"),
        ("1/0".into(), 0..3, "`1/0` is not a finite number"),
        ("x + sqrt(-1)".into(), 4..12, "is not a finite number"),
        ("exp(1000)".into(), 0..9, "is not a finite number"),
        ("min(x,)".into(), 6..7, "expected a number"),
        ("min(x y)".into(), 6..7, "expected `,` or `)`"),
        ("x ^".into(), 3..3, "expected a number"),
        (")".into(), 0..1, "expected a number"),
        ("x,y".into(), 1..2, "unexpected `,`"),
        (deep, 64..65, "nested more than 64 levels"),
        (long.clone(), 0..long.len(), "longer than"),
    ]
}

/// ≥ 60 value cases at (2, 3, 4) and ≥ 30 error cases with their byte spans. Every value
/// case prints canonically, and the canonical text parses back to the same program.
#[test]
fn field_expr_table() {
    let p = Point3::new(2.0, 3.0, 4.0);
    let values = value_cases();
    for (src, want) in &values {
        let e = FieldExpr::parse(src).unwrap_or_else(|e| panic!("{src:?}: {e}"));
        let got = e.eval(p);
        assert!(
            (got - want).abs() <= 1e-12 * (1.0 + want.abs()),
            "{src:?}: {got} != {want}"
        );
        // Canonical text round trip.
        let canon = e.to_string();
        let back = FieldExpr::parse(&canon).unwrap_or_else(|e| panic!("{canon:?}: {e}"));
        assert_eq!(back, e, "{src:?} → {canon:?}");
        assert_eq!(back.to_string(), canon);
        assert_eq!(back.eval(p).to_bits(), got.to_bits(), "{src:?}");
    }
    let errors = error_cases();
    for (src, span, msg) in &errors {
        match FieldExpr::parse(src) {
            Err(ImplicitError::FieldExpr(e)) => {
                assert_eq!(&e.span, span, "{src:?}: {}", e.msg);
                assert!(e.msg.contains(msg), "{src:?}: {:?} lacks {msg:?}", e.msg);
                // The span is a char-boundary range of the source.
                assert!(src.get(e.span.clone()).is_some(), "{src:?}");
            }
            other => panic!("{src:?}: expected a FieldExpr error, got {other:?}"),
        }
    }
    eprintln!(
        "FieldExpr table: {} value cases, {} error cases",
        values.len(),
        errors.len()
    );
    assert!(values.len() + errors.len() >= 60);
    assert!(values.len() >= 60);
}

/// Gradients match central differences; constant folding gives a single constant.
#[test]
fn field_expr_gradients_and_folding() {
    let mut rng = Rng(11);
    for (src, _) in value_cases() {
        let e = FieldExpr::parse(src).expect("parses");
        for _ in 0..20 {
            let p = Point3::new(
                rng.range(1.2, 2.8),
                rng.range(1.5, 3.5),
                rng.range(1.0, 4.5),
            );
            let (v, g) = e.eval_grad(p);
            assert_eq!(v.to_bits(), e.eval(p).to_bits(), "{src}");
            let h = 1e-6;
            for i in 0..3 {
                let mut a = p;
                let mut b = p;
                a[i] += h;
                b[i] -= h;
                let fd = (e.eval(a) - e.eval(b)) / (2.0 * h);
                assert!(
                    (fd - g[i]).abs() <= 1e-5 * (1.0 + fd.abs()),
                    "{src} at {p}: d/d{i} {} vs fd {fd}",
                    g[i]
                );
            }
        }
    }
    for src in ["min(1, 2) + max(3, 4)", "2*pi", "sin(pi/2)^2 + 1e-3"] {
        assert!(
            FieldExpr::parse(src).expect("parses").is_constant(),
            "{src}"
        );
    }
    assert!(!FieldExpr::parse("0*x").expect("parses").is_constant());
}

/// Expressions that are not Lipschitz everywhere become so on a domain box; the bound holds
/// on random pairs, and interval evaluation is conservative.
#[test]
fn field_expr_lipschitz_and_intervals() {
    let d = Aabb3::new(Point3::new(-5.0, -4.0, -3.0), Point3::new(6.0, 5.0, 4.0));
    let mut rng = Rng(21);
    let mut worst = 0.0f64;
    let mut checked = 0;
    let srcs = [
        "0.5 + z/40",
        "sin(x)*cos(y) + z/10",
        "x*x + y*y",
        "hypot(x, y)",
        "sqrt(x*x + y*y + 1)",
        "exp(-(x*x + y*y)/8)",
        "abs(x - y) + min(z, 1) - max(x, -2)",
        "clamp(x*y/10, -1, 1)",
        "(x + 6)^1.5",
        "1/(x*x + 1)",
        "tan(z/10)",
        "x^3 - 2*x*y",
    ];
    for src in srcs {
        let e0 = FieldExpr::parse(src).expect("parses");
        let e = e0.clone().with_domain(d).expect("domain");
        let lip = e.lipschitz();
        eprintln!(
            "{src}: L everywhere {:.4}, on the domain {lip:.4}",
            e0.lipschitz()
        );
        assert!(lip.is_finite(), "{src}");
        for _ in 0..4000 {
            let big = rng.in_box(&d.expanded(3.0));
            let q = big
                + Vec3::new(
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                ) * 10f64.powf(rng.range(-4.0, 0.5));
            let r = (e.eval(big) - e.eval(q)).abs() / (lip * (q - big).length());
            worst = worst.max(r);
            checked += 1;
        }
        for _ in 0..300 {
            let c = rng.in_box(&d.expanded(2.0));
            let h = Vec3::new(rng.f(), rng.f(), rng.f()) * 10f64.powf(rng.range(-3.0, 0.7));
            let b = Aabb3::new(c - h, c + h);
            let iv = e.interval(&b);
            for _ in 0..12 {
                let v = e.eval(rng.in_box(&b));
                assert!(iv.contains(v), "{src}: {v} not in [{}, {}]", iv.lo, iv.hi);
            }
            let iv0 = e0.interval(&b);
            for _ in 0..12 {
                let v = e0.eval(rng.in_box(&b));
                if v.is_finite() {
                    assert!(
                        iv0.contains(v),
                        "{src}: {v} not in [{}, {}]",
                        iv0.lo,
                        iv0.hi
                    );
                }
            }
        }
    }
    eprintln!("expressions on a domain: {checked} pairs, worst |Δf|/(L|Δp|) {worst:.4}");
    assert!(worst <= 1.0 + 1e-9, "Lipschitz bound exceeded: {worst}");
    // Without a domain these have no bound; linear and trigonometric ones do.
    assert!(
        FieldExpr::parse("x*x")
            .expect("p")
            .lipschitz()
            .is_infinite()
    );
    assert!(
        FieldExpr::parse("sqrt(x)")
            .expect("p")
            .lipschitz()
            .is_infinite()
    );
    assert!(
        FieldExpr::parse("1/x")
            .expect("p")
            .lipschitz()
            .is_infinite()
    );
    let l = FieldExpr::parse("3*x - 4*y + sin(z)")
        .expect("p")
        .lipschitz();
    assert!(l >= 26f64.sqrt() && l <= 26f64.sqrt() * (1.0 + 1e-9), "{l}");
}

// ── Done-when 4: image fields ───────────────────────────────────────────────────────────

fn test_image(w: u32, h: u32, seed: u64) -> GrayImage {
    let mut rng = Rng(seed);
    let px = (0..w * h).map(|_| rng.f() as f32).collect();
    GrayImage::new(w, h, px).expect("image")
}

fn image_graph(img: &Arc<GrayImage>, plane: Transform, size: [f64; 2]) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let f = b
        .add(Node::Field(FieldNode::Image {
            image: img.clone(),
            plane_to_world: plane,
            size,
        }))
        .expect("image field");
    b.finish_field(f).expect("field graph")
}

/// The image field equals the pixel value at every pixel centre, for any depth along the
/// projection axis: bit for bit on an axis-aligned plane with 1 mm pixels, within 1e-12 on a
/// rotated plane with non-square pixels. Between centres it is bilinear; outside it repeats
/// the border.
#[test]
fn image_field_equals_pixels_at_pixel_centres() {
    let img = Arc::new(test_image(37, 23, 3));
    // Axis-aligned, 1 mm pixels, centred at the origin: centre (i, j) at x = i + 0.5 − 18.5.
    let g = image_graph(&img, Transform::IDENTITY, [37.0, 23.0]);
    for j in 0..23 {
        for i in 0..37 {
            let p = Point3::new(i as f64 + 0.5 - 18.5, 11.5 - (j as f64 + 0.5), 7.25);
            assert_eq!(g.eval(p), f64::from(img.pixel(i, j)), "pixel ({i}, {j})");
        }
    }
    // Bilinear between neighbours, clamped outside.
    let mid = Point3::new(0.5 - 18.5 + 0.5, 11.5 - 0.5, 0.0);
    let want = 0.5 * (f64::from(img.pixel(0, 0)) + f64::from(img.pixel(1, 0)));
    assert!((g.eval(mid) - want).abs() < 1e-15);
    assert_eq!(
        g.eval(Point3::new(-100.0, 100.0, 3.0)),
        f64::from(img.pixel(0, 0))
    );
    // Rotated, translated plane, 0.37 × 0.81 mm pixels, random depths.
    let plane = rotated(Vec3::new(3.0, -2.0, 5.0));
    let size = [37.0 * 0.37, 23.0 * 0.81];
    let g = image_graph(&img, plane, size);
    let mut rng = Rng(9);
    let mut worst = 0.0f64;
    for j in 0..23 {
        for i in 0..37 {
            let local = Point3::new(
                (i as f64 + 0.5) * 0.37 - size[0] / 2.0,
                size[1] / 2.0 - (j as f64 + 0.5) * 0.81,
                rng.range(-20.0, 20.0),
            );
            let p = plane.transform_point3(local);
            let d = (g.eval(p) - f64::from(img.pixel(i, j))).abs();
            worst = worst.max(d);
        }
    }
    eprintln!("image field at 851 pixel centres (rotated plane): worst |Δ| {worst:e}");
    assert!(worst <= 1e-12, "{worst}");
    // Lipschitz bound and intervals.
    let lip = g.lipschitz();
    let mut rng = Rng(10);
    let b = Aabb3::new(Point3::splat(-15.0), Point3::splat(20.0));
    let mut w = 0.0f64;
    for _ in 0..20_000 {
        let p = rng.in_box(&b);
        let q = p + Vec3::new(
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
        ) * 10f64.powf(rng.range(-4.0, 0.0));
        w = w.max((g.eval(p) - g.eval(q)).abs() / (lip * (p - q).length()));
    }
    eprintln!("image field: L = {lip:.3}, worst ratio {w:.4}");
    assert!(w <= 1.0 + 1e-9);
}

// ── Done-when 1: graded gyroid ──────────────────────────────────────────────────────────

/// Cell of the graded gyroid. At 10 mm the thickest half-wall (0.75 mm) stays inside the
/// zone where IMP-06 reads the gyroid distance from the Newton foot (`0.5 / k` = 0.80 mm);
/// in an 8 mm cell (0.64 mm) the top slab reads 3.6 % thin (median) from the first-order
/// blend, a TPMS distance limit rather than a grading one.
const GYROID_CELL: f64 = 10.0;

/// Wall thickness `t(z) = ramp(z)`, 0.5 → 1.5 mm over z ∈ [0, 40] (an expression field `z`),
/// gyroid sheet in a 10 mm cell.
fn graded_gyroid(half_xy: f64, z: [f64; 2]) -> (SdfGraph, Vec3) {
    let mut b = GraphBuilder::new();
    let f = b
        .add(Node::Field(FieldNode::Expr(expr("z"))))
        .expect("field");
    let t = Scalar::Field {
        field: f,
        ramp: ramp(0.0, 40.0, 0.5, 1.5, RampCurve::Linear),
    };
    let l = b
        .add(Node::Lattice(LatticeNode::tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            GYROID_CELL,
            t,
        )))
        .expect("lattice");
    let c = Vec3::new(0.31 + 5.0, 0.31 + 5.0, 0.5 * (z[0] + z[1]));
    let r = clip(
        &mut b,
        l,
        c,
        Vec3::new(half_xy, half_xy, 0.5 * (z[1] - z[0])),
    );
    (b.finish(r).expect("bounded"), c)
}

/// The graded gyroid sheet, meshed per 5 mm slab (each slab with 2 mm of margin above and
/// below, cells of a twelfth of the slab's mean wall), its wall thickness measured with
/// MESH-11 on the vertices inside the slab and away from the side faces. Per slab the median
/// of `measured / t(z)` is within 1 ± 0.05, and ≥ 80 % of the vertices are within ±5 %.
#[test]
fn graded_gyroid_wall_thickness_follows_the_ramp() {
    let half = 5.0;
    let (g, c) = graded_gyroid(half, [-3.0, 43.0]);
    let t_of = |z: f64| 0.5 + (z / 40.0).clamp(0.0, 1.0);
    let mut worst = 0.0f64;
    let t0 = Instant::now();
    for k in 0..8 {
        let (z0, z1) = (5.0 * k as f64, 5.0 * (k + 1) as f64);
        let t_mid = t_of(0.5 * (z0 + z1));
        let h = t_mid / 12.0;
        let bounds = Aabb3::new(
            Point3::new(c.x - half - 2.0 * h, c.y - half - 2.0 * h, z0 - 2.0),
            Point3::new(c.x + half + 2.0 * h, c.y + half + 2.0 * h, z1 + 2.0),
        );
        let o = MeshOpts {
            bounds: Some(bounds),
            ..raw_opts(h)
        };
        let (m, rep) = mesh(&g, &o);
        assert!(rep.fallback.is_none(), "slab {k}");
        assert_watertight(&m, &format!("slab {k}"));
        let sp = common::spatial(m.clone());
        let opts = ThicknessOpts {
            max_distance: 3.0 * t_mid,
            backend: ComputeBackend::Cpu,
            ..ThicknessOpts::default()
        };
        let th = wall_thickness(&sp, &opts, None, &ctx()).expect("thickness");
        let keep = half - 1.5 - 2.0 * h;
        let mut ratios: Vec<f64> = m
            .positions
            .iter()
            .zip(&th)
            .filter(|(p, v)| {
                p.z >= z0
                    && p.z <= z1
                    && (p.x - c.x).abs() < keep
                    && (p.y - c.y).abs() < keep
                    && v.is_finite()
            })
            .map(|(p, v)| *v / t_of(p.z))
            .collect();
        let n = ratios.len();
        let within = ratios.iter().filter(|r| (**r - 1.0).abs() <= 0.05).count() as f64 / n as f64;
        let med = percentile(&mut ratios, 0.5);
        let p05 = percentile(&mut ratios, 0.05);
        let p95 = percentile(&mut ratios, 0.95);
        eprintln!(
            "slab {k} z [{z0}, {z1}] t {t_mid:.4} h {h:.4}: {} tris, {n} vertices, measured/ramp median {med:.4} (p5 {p05:.4}, p95 {p95:.4}), within ±5 %: {:.1} %",
            m.tris.len(),
            within * 100.0
        );
        assert!(n > 500, "slab {k}: {n} vertices");
        assert!((med - 1.0).abs() <= 0.05, "slab {k}: median ratio {med}");
        assert!(within >= 0.8, "slab {k}: {within}");
        worst = worst.max((med - 1.0).abs());
    }
    eprintln!(
        "graded gyroid: worst slab median deviation {:.2} % ({:.1} s)",
        worst * 100.0,
        t0.elapsed().as_secs_f64()
    );
}

// ── Done-when 2: graded strut radii ─────────────────────────────────────────────────────

fn sphere_graph(r: f64, at: Vec3) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r })).expect("s");
    let s = b
        .add(Node::Xform {
            child: s,
            xf: Similarity::translation(at),
        })
        .expect("x");
    b.finish(s).expect("sphere")
}

fn octet_in_sphere() -> BeamGraph {
    let region = sphere_graph(9.0, Vec3::new(0.3, -0.2, 0.1));
    let l = LatticeNode::strut(
        Arc::new(UnitCell::builtin(StrutCell::Octet)),
        5.0,
        Scalar::Const(1.0),
    )
    .with_frame(rotated(Vec3::new(0.2, 0.1, -0.3)));
    BeamGraph::from_periodic(&l, &region, region.bounds(), &ctx()).expect("beams")
}

/// Distance to a capsule (a field node of a graph), read through a field graph.
fn distance_field_graph() -> SdfGraph {
    let mut b = GraphBuilder::new();
    let c = b
        .add(Node::Prim(Primitive::Capsule {
            a: Point3::new(-10.0, 0.0, 0.0),
            b: Point3::new(10.0, 2.0, 0.0),
            r: 1.0,
        }))
        .expect("capsule");
    let f = b
        .add(Node::Field(FieldNode::Distance { sdf: c }))
        .expect("field");
    b.finish_field(f).expect("field graph")
}

/// Every beam end's radius is exactly `ramp(field(node)) / 2`, for an expression field and a
/// distance field (through `finish_field`); the meshed beams read `−r` at every node.
#[test]
fn graded_strut_radii_equal_the_ramp_at_the_end_nodes() {
    let base = octet_in_sphere();
    assert!(base.len() > 500);
    let e = expr("z");
    let rz = ramp(-9.0, 9.0, 0.4, 1.2, RampCurve::Linear);
    let dist = distance_field_graph();
    let rd = ramp(0.0, 8.0, 1.0, 0.3, RampCurve::Smoothstep);
    for (name, field, rp) in [
        ("expr z", &*e as &dyn ScalarField, rz),
        ("distance", &dist as &dyn ScalarField, rd),
    ] {
        let mut g = base.clone();
        g.graded(field, &rp, &ctx()).expect("graded");
        let mut ends = 0;
        for b in &g.beams {
            for (n, r) in [(b.a, b.r_a), (b.b, b.r_b)] {
                let want = 0.5 * rp.apply(field.value(g.nodes[n as usize]));
                assert_eq!(r.to_bits(), want.to_bits(), "{name}: node {n}");
                ends += 1;
            }
        }
        let radii: Vec<f64> = g.beams.iter().flat_map(|b| [b.r_a, b.r_b]).collect();
        let lo = radii.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = radii.iter().copied().fold(0.0, f64::max);
        eprintln!(
            "{name}: {} beams, {ends} beam ends equal the ramp bit for bit; radii {lo:.3}..{hi:.3}",
            g.len()
        );
        // The geometry: the beam union reads −r(node) at each node (all its beams share r).
        let mut b = GraphBuilder::new();
        let l = b
            .add(Node::Lattice(LatticeNode::beams(Arc::new(g.clone()))))
            .expect("beams");
        let r = clip(&mut b, l, Vec3::ZERO, Vec3::splat(12.0));
        let sdf = b.finish(r).expect("bounded");
        let mut node_r = vec![0.0f64; g.nodes.len()];
        for bm in &g.beams {
            node_r[bm.a as usize] = bm.r_a;
            node_r[bm.b as usize] = bm.r_b;
        }
        let mut w = 0.0f64;
        for (p, r) in g.nodes.iter().zip(&node_r) {
            w = w.max((sdf.eval(*p) + r).abs());
        }
        eprintln!("{name}: |eval(node) + r(node)| ≤ {w:e}");
        assert!(w <= 1e-12, "{name}: {w}");
    }
    // Bad ramps.
    let mut g = base.clone();
    assert!(matches!(
        g.graded(&*e, &ramp(1.0, 1.0, 0.4, 1.2, RampCurve::Linear), &ctx()),
        Err(ImplicitError::InvalidValue { .. })
    ));
    assert!(matches!(
        g.graded(&*e, &ramp(0.0, 1.0, 0.0, 1.2, RampCurve::Linear), &ctx()),
        Err(ImplicitError::InvalidValue { .. })
    ));
    let token = CancelToken::new();
    token.cancel();
    assert!(matches!(
        g.graded(&*e, &rz, &JobCtx::with_token(token)),
        Err(ImplicitError::Cancelled(_))
    ));
    assert_eq!(g, base, "failed grading leaves the graph unchanged");
}

// ── Done-when 5: Lipschitz bounds of field-driven graphs ────────────────────────────────

fn scalar_grid() -> Arc<SampledGrid> {
    let dims = [9u32, 9, 9];
    let mut rng = Rng(77);
    let v: Vec<f32> = (0..dims.iter().product::<u32>())
        .map(|_| rng.range(-2.0, 3.0) as f32)
        .collect();
    Arc::new(
        SampledGrid::from_dense(
            Point3::new(-8.0, -8.0, -8.0),
            2.0,
            dims,
            &v,
            GridKind::Scalar,
        )
        .expect("grid"),
    )
}

/// One of the four field kinds, added to `b` (the distance field reads `body`).
fn add_field(b: &mut GraphBuilder, kind: usize, body: NodeId, rng: &mut Rng) -> NodeId {
    let d = Aabb3::new(Point3::splat(-12.0), Point3::splat(12.0));
    let node = match kind % 5 {
        0 => FieldNode::Distance { sdf: body },
        1 => {
            let srcs = [
                "z",
                "0.3*x - 0.2*y + 0.1*z",
                "sin(x/3)*cos(y/2) + z/10",
                "hypot(x, y)",
                "abs(x) + min(y, z)",
            ];
            FieldNode::Expr(expr(srcs[rng.below(srcs.len())]))
        }
        2 => {
            let srcs = [
                "x*x/20 + y*y/30",
                "exp(-(x*x + y*y)/50)",
                "sqrt(x*x + y*y + z*z + 1)",
                "clamp(x*y/40, -1, 1)",
            ];
            FieldNode::Expr(expr_in(srcs[rng.below(srcs.len())], d))
        }
        3 => FieldNode::Image {
            image: Arc::new(test_image(16, 12, rng.next())),
            plane_to_world: rotated(Vec3::new(rng.range(-2.0, 2.0), 0.0, 1.0)),
            size: [rng.range(6.0, 20.0), rng.range(6.0, 20.0)],
        },
        _ => FieldNode::Grid(scalar_grid()),
    };
    b.add(Node::Field(node)).expect("field")
}

/// A random field-driven graph: an offset, shell, TPMS sheet, strut lattice or skin whose
/// value comes from a random field through a random ramp, around a random body.
fn random_field_graph(seed: u64) -> SdfGraph {
    let mut rng = Rng(seed);
    let mut b = GraphBuilder::new();
    let body = match rng.below(3) {
        0 => b.add(Node::Prim(Primitive::Sphere {
            r: rng.range(4.0, 8.0),
        })),
        1 => b.add(Node::Prim(Primitive::Box {
            half: Vec3::new(
                rng.range(3.0, 7.0),
                rng.range(3.0, 7.0),
                rng.range(3.0, 7.0),
            ),
            corner_r: 1.0,
        })),
        _ => b.add(Node::Prim(Primitive::Torus {
            major: rng.range(4.0, 6.0),
            minor: rng.range(1.0, 2.5),
        })),
    }
    .expect("body");
    let body = b
        .add(Node::Xform {
            child: body,
            xf: Similarity {
                rigid: rotated(Vec3::new(0.5, -0.3, 0.2)),
                scale: rng.range(0.8, 1.3),
            },
        })
        .expect("placed");
    let f = add_field(&mut b, rng.below(5), body, &mut rng);
    let curve = if rng.below(2) == 0 {
        RampCurve::Linear
    } else {
        RampCurve::Smoothstep
    };
    let (i0, i1) = (rng.range(-3.0, 2.0), rng.range(2.5, 12.0));
    let (o0, o1) = (rng.range(0.3, 1.5), rng.range(0.3, 2.5));
    let sc = Scalar::Field {
        field: f,
        ramp: ramp(i0, i1, o0, o1, curve),
    };
    let root = match rng.below(5) {
        0 => b.add(Node::Offset {
            child: body,
            distance: sc,
        }),
        1 => b.add(Node::Shell {
            child: body,
            thickness: sc,
            side: [ShellSide::Inside, ShellSide::Outside, ShellSide::Both][rng.below(3)],
        }),
        k => {
            let l = if k == 2 {
                LatticeNode::tpms(TpmsKind::Gyroid, TpmsMode::Sheet, 5.0, sc.clone())
            } else {
                LatticeNode::strut(Arc::new(UnitCell::builtin(StrutCell::Bcc)), 5.0, sc.clone())
            };
            let l = b.add(Node::Lattice(l)).expect("lattice");
            let skin = (k == 4).then(|| Skin {
                thickness: sc,
                open_groups: Vec::new(),
            });
            b.add(Node::InBody {
                lattice: l,
                body,
                skin,
                solid_regions: Vec::new(),
            })
        }
    }
    .expect("root");
    b.finish(root).expect("bounded")
}

/// 200 random field-driven graphs (every field kind × offset, shell, TPMS, struts, skin):
/// no finite difference exceeds the Lipschitz bound, intervals contain every sampled value,
/// and batch / gradient values equal `eval` bit for bit.
#[test]
fn field_driven_graphs_respect_their_lipschitz_bounds() {
    let mut worst = 0.0f64;
    let mut pairs = 0usize;
    let mut values = 0usize;
    for seed in 0..200u64 {
        let g = random_field_graph(seed);
        let lip = g.lipschitz();
        assert!(lip.is_finite() && lip >= 1.0, "#{seed}: {lip}");
        let b = g.bounds().expanded(2.0);
        let mut rng = Rng(5000 + seed);
        let mut w = 0.0f64;
        for _ in 0..1500 {
            let p = rng.in_box(&b);
            let q = p + Vec3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ) * 10f64.powf(rng.range(-4.0, 0.3));
            w = w.max((g.eval(p) - g.eval(q)).abs() / (lip * (p - q).length()));
            pairs += 1;
        }
        assert!(w <= 1.0 + 1e-9, "#{seed} {g:?}: ratio {w}");
        worst = worst.max(w);
        for _ in 0..60 {
            let c = rng.in_box(&b);
            let e = Vec3::new(rng.f(), rng.f(), rng.f()) * 10f64.powf(rng.range(-3.0, 0.7));
            let bx = Aabb3::new(c - e, c + e);
            let iv = g.eval_interval(&bx);
            for _ in 0..10 {
                let v = g.eval(rng.in_box(&bx));
                assert!(iv.contains(v), "#{seed}: {v} not in [{}, {}]", iv.lo, iv.hi);
                values += 1;
            }
        }
        let pts: Vec<Point3> = (0..130).map(|_| rng.in_box(&b)).collect();
        let mut out = vec![0.0; pts.len()];
        g.eval_batch(&pts, &mut out);
        for (p, v) in pts.iter().zip(&out) {
            assert_eq!(g.eval(*p).to_bits(), v.to_bits(), "#{seed}");
            assert_eq!(g.eval_grad(*p).0.to_bits(), v.to_bits(), "#{seed}");
        }
    }
    eprintln!(
        "200 field-driven graphs: {pairs} pairs, worst |Δf|/(L|Δp|) {worst:.4}; {values} interval values inside"
    );
}

// ── AMGI, hashing, validation ───────────────────────────────────────────────────────────

/// Field graphs survive `AMGI`: same bytes, hash and values; every field parameter changes
/// the hash.
#[test]
fn field_graphs_round_trip_through_amgi() {
    for seed in 0..60u64 {
        let g = random_field_graph(seed);
        let mut bytes = Vec::new();
        g.write_binary(&mut bytes).expect("write");
        let back = SdfGraph::read_binary(&bytes).expect("read");
        let mut again = Vec::new();
        back.write_binary(&mut again).expect("write");
        assert_eq!(bytes, again, "#{seed}");
        assert_eq!(g.hash(), back.hash(), "#{seed}");
        assert_eq!(g.lipschitz(), back.lipschitz());
        let mut rng = Rng(seed);
        for _ in 0..50 {
            let p = rng.in_box(&g.bounds());
            assert_eq!(g.eval(p).to_bits(), back.eval(p).to_bits());
        }
    }
    let field_hash = |f: FieldNode| {
        let mut b = GraphBuilder::new();
        let s = b.add(Node::Prim(Primitive::Sphere { r: 5.0 })).expect("s");
        let f = b.add(Node::Field(f)).expect("f");
        let o = b
            .add(Node::Offset {
                child: s,
                distance: Scalar::Field {
                    field: f,
                    ramp: ramp(0.0, 1.0, 0.0, 1.0, RampCurve::Linear),
                },
            })
            .expect("o");
        b.finish(o).expect("g").hash()
    };
    let img = Arc::new(test_image(4, 3, 1));
    let mut img2 = (*img).clone();
    img2.pixels[5] = 0.123;
    let d = Aabb3::new(Point3::splat(-1.0), Point3::splat(1.0));
    let im = |image: &Arc<GrayImage>, t: Vec3, size: [f64; 2]| FieldNode::Image {
        image: image.clone(),
        plane_to_world: Transform::from_translation(t),
        size,
    };
    let hs: std::collections::HashSet<_> = [
        field_hash(FieldNode::Expr(expr("x"))),
        field_hash(FieldNode::Expr(expr("y"))),
        field_hash(FieldNode::Expr(expr_in("x", d))),
        field_hash(FieldNode::Expr(expr_in("x", d.expanded(1.0)))),
        field_hash(im(&img, Vec3::ZERO, [4.0, 3.0])),
        field_hash(im(&Arc::new(img2), Vec3::ZERO, [4.0, 3.0])),
        field_hash(im(&img, Vec3::X, [4.0, 3.0])),
        field_hash(im(&img, Vec3::ZERO, [4.0, 3.5])),
        field_hash(FieldNode::Grid(scalar_grid())),
    ]
    .into_iter()
    .collect();
    assert_eq!(hs.len(), 9);
    // Equal sources (up to spacing and folding) hash equally.
    assert_eq!(
        field_hash(FieldNode::Expr(expr("2*x + 1"))),
        field_hash(FieldNode::Expr(expr(" (1+1) * x+1 ")))
    );
}

/// Validation: expressions without a Lipschitz bound, bad images and planes are refused; a
/// field root needs `finish_field`; the distance field is `|d|`.
#[test]
fn field_nodes_are_validated() {
    let mut b = GraphBuilder::new();
    let bad = |r: Result<NodeId, ImplicitError>| {
        assert!(
            matches!(r, Err(ImplicitError::InvalidValue { .. })),
            "{r:?}"
        );
    };
    bad(b.add(Node::Field(FieldNode::Expr(expr("x*y")))));
    bad(b.add(Node::Field(FieldNode::Expr(expr("sqrt(x*x + y*y)")))));
    bad(b.add(Node::Field(FieldNode::Distance { sdf: NodeId(7) })));
    let img = Arc::new(test_image(3, 2, 1));
    let im = |plane: Transform, size: [f64; 2]| {
        Node::Field(FieldNode::Image {
            image: img.clone(),
            plane_to_world: plane,
            size,
        })
    };
    bad(b.add(im(Transform::IDENTITY, [0.0, 1.0])));
    bad(b.add(im(Transform::IDENTITY, [f64::NAN, 1.0])));
    bad(b.add(im(Transform::from_scale(Vec3::splat(2.0)), [1.0, 1.0])));
    let broken = Arc::new(GrayImage {
        width: 3,
        height: 2,
        pixels: vec![0.5; 5],
    });
    bad(b.add(Node::Field(FieldNode::Image {
        image: broken,
        plane_to_world: Transform::IDENTITY,
        size: [1.0, 1.0],
    })));
    assert!(GrayImage::new(2, 1, vec![0.5, 1.5]).is_err());
    assert!(GrayImage::new(0, 1, vec![]).is_err());
    assert!(matches!(
        FieldExpr::parse("x").expect("p").with_domain(Aabb3::EMPTY),
        Err(ImplicitError::InvalidValue { .. })
    ));
    // A field is not a body.
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 2.0 })).expect("s");
    let f = b
        .add(Node::Field(FieldNode::Distance { sdf: s }))
        .expect("f");
    let b2 = {
        let mut b2 = GraphBuilder::new();
        let s = b2.add(Node::Prim(Primitive::Sphere { r: 2.0 })).expect("s");
        let f = b2
            .add(Node::Field(FieldNode::Distance { sdf: s }))
            .expect("f");
        (b2, f)
    };
    assert!(matches!(b2.0.finish(b2.1), Err(ImplicitError::Unbounded)));
    let g = b.finish_field(f).expect("field graph");
    let mut rng = Rng(4);
    for _ in 0..200 {
        let p = Point3::new(
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
        );
        assert_eq!(g.eval(p), (p.length() - 2.0).abs());
    }
    // Scalar::range.
    let sc = Scalar::Field {
        field: f,
        ramp: ramp(0.0, 1.0, 1.5, 0.4, RampCurve::Smoothstep),
    };
    assert_eq!(sc.range().lo, 0.4);
    assert_eq!(sc.range().hi, 1.5);
    assert_eq!(Scalar::Const(0.7).range().lo, 0.7);
}

// ── backends ───────────────────────────────────────────────────────────────────────────

fn gpu() -> Option<Arc<Gpu>> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    Some(Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens"))
}

/// Distance and grid fields run on the GPU (same values as the CPU within the IMP-02
/// tolerance); expression and image fields fall back to the CPU under `Auto`.
#[test]
fn gpu_runs_distance_and_grid_fields() {
    let Some(gpu) = gpu() else {
        eprintln!("no GPU adapter: skipped");
        return;
    };
    let ev = GpuEvaluator::new(&gpu).expect("evaluator");
    let build = |kind: usize| {
        let mut b = GraphBuilder::new();
        let s = b
            .add(Node::Prim(Primitive::Box {
                half: Vec3::new(5.0, 4.0, 3.0),
                corner_r: 0.5,
            }))
            .expect("s");
        let c = b
            .add(Node::Prim(Primitive::Capsule {
                a: Point3::new(-6.0, -1.0, 0.0),
                b: Point3::new(6.0, 2.0, 1.0),
                r: 0.5,
            }))
            .expect("c");
        let f = match kind {
            0 => FieldNode::Distance { sdf: c },
            1 => FieldNode::Grid(scalar_grid()),
            _ => FieldNode::Expr(expr("z/4")),
        };
        let f = b.add(Node::Field(f)).expect("f");
        let r = b
            .add(Node::Shell {
                child: s,
                thickness: Scalar::Field {
                    field: f,
                    ramp: ramp(0.0, 4.0, 0.4, 1.6, RampCurve::Smoothstep),
                },
                side: ShellSide::Inside,
            })
            .expect("shell");
        b.finish(r).expect("g")
    };
    let mut rng = Rng(3);
    for kind in 0..2 {
        let g = build(kind);
        assert!(ev.supports(&g), "kind {kind}");
        let pts: Vec<Point3> = (0..10_000).map(|_| rng.in_box(&g.bounds())).collect();
        let gv = ev.eval_points(&g, &pts, &ctx()).expect("gpu");
        let mut worst = 0.0f64;
        for (p, v) in pts.iter().zip(&gv) {
            worst = worst.max((f64::from(*v) - g.eval(*p)).abs());
        }
        eprintln!("field kind {kind} on the GPU: worst |GPU − CPU| {worst:e} mm");
        assert!(worst <= 1e-4, "kind {kind}: {worst}");
    }
    let g = build(2);
    assert!(!ev.supports(&g));
    let req = SampleRequest {
        bounds: g.bounds(),
        cell_size: 0.5,
        band: 0.5,
    };
    let s = sample(&g, &req, Backend::Auto, Some(&ev), &ctx()).expect("auto");
    assert_eq!(s.backend(), Backend::Cpu);
    assert!(matches!(
        sample(&g, &req, Backend::Gpu, Some(&ev), &ctx()),
        Err(ImplicitError::Gpu(_))
    ));
}

/// Builds a field node (given the builder and the shelled body).
type FieldMaker = dyn Fn(&mut GraphBuilder, NodeId) -> FieldNode;

// ── goldens ────────────────────────────────────────────────────────────────────────────

fn golden(name: &str, g: &SdfGraph, h: f64) {
    let (m, rep) = mesh(g, &raw_opts(h));
    assert!(rep.fallback.is_none(), "{name}");
    assert_watertight(&m, name);
    amg_testkit::assert_golden!("implicit", name, soup(&m));
}

/// Goldens for each field kind driving geometry: the graded gyroid (z expression), a sphere
/// offset by a trigonometric expression, a box shell graded by an image, a shell graded by
/// the distance to a capsule, an offset driven by a scalar grid, and graded beams.
#[test]
fn goldens() {
    golden(
        "field_gyroid_graded_z",
        &graded_gyroid(5.0, [0.0, 40.0]).0,
        0.2,
    );
    let offset = |f: FieldNode, r: Ramp| {
        let mut b = GraphBuilder::new();
        let s = b.add(Node::Prim(Primitive::Sphere { r: 8.0 })).expect("s");
        let f = b.add(Node::Field(f)).expect("f");
        let o = b
            .add(Node::Offset {
                child: s,
                distance: Scalar::Field { field: f, ramp: r },
            })
            .expect("o");
        b.finish(o).expect("g")
    };
    golden(
        "field_offset_expr",
        &offset(
            FieldNode::Expr(expr("sin(x/2)*cos(y/2)")),
            ramp(-1.0, 1.0, -1.0, 1.0, RampCurve::Linear),
        ),
        0.25,
    );
    golden(
        "field_offset_grid",
        &offset(
            FieldNode::Grid(scalar_grid()),
            ramp(-2.0, 3.0, -0.5, 1.5, RampCurve::Smoothstep),
        ),
        0.25,
    );
    let shell = |f: Box<FieldMaker>, r: Ramp| {
        let mut b = GraphBuilder::new();
        let s = b
            .add(Node::Prim(Primitive::Box {
                half: Vec3::new(10.0, 8.0, 6.0),
                corner_r: 2.0,
            }))
            .expect("s");
        let fnode = f(&mut b, s);
        let f = b.add(Node::Field(fnode)).expect("f");
        let sh = b
            .add(Node::Shell {
                child: s,
                thickness: Scalar::Field { field: f, ramp: r },
                side: ShellSide::Inside,
            })
            .expect("shell");
        let cut = b
            .add(Node::Prim(Primitive::HalfSpace {
                normal: Vec3::Y,
                offset: 0.0,
            }))
            .expect("cut");
        let r = b
            .add(Node::Bool {
                op: BoolOp::Intersection,
                a: sh,
                b: cut,
                blend: 0.0,
            })
            .expect("half");
        b.finish(r).expect("g")
    };
    let img = Arc::new(test_image(8, 6, 42));
    golden(
        "field_shell_image",
        &shell(
            Box::new(move |_, _| FieldNode::Image {
                image: img.clone(),
                plane_to_world: Transform::IDENTITY,
                size: [20.0, 16.0],
            }),
            ramp(0.0, 1.0, 0.6, 2.4, RampCurve::Linear),
        ),
        0.2,
    );
    golden(
        "field_shell_distance",
        &shell(
            Box::new(|b: &mut GraphBuilder, _| {
                let c = b
                    .add(Node::Prim(Primitive::Capsule {
                        a: Point3::new(-10.0, -8.0, 6.0),
                        b: Point3::new(10.0, -8.0, 6.0),
                        r: 0.1,
                    }))
                    .expect("c");
                FieldNode::Distance { sdf: c }
            }),
            ramp(0.0, 12.0, 3.0, 0.8, RampCurve::Smoothstep),
        ),
        0.2,
    );
    let mut bg = octet_in_sphere();
    bg.graded(
        &*expr("z"),
        &ramp(-9.0, 9.0, 0.4, 1.2, RampCurve::Linear),
        &ctx(),
    )
    .expect("graded");
    let mut b = GraphBuilder::new();
    let l = b
        .add(Node::Lattice(LatticeNode::beams(Arc::new(bg))))
        .expect("beams");
    let r = clip(&mut b, l, Vec3::ZERO, Vec3::splat(12.0));
    golden("field_graded_beams", &b.finish(r).expect("g"), 0.15);
}

// ── costs (busy feedback) ──────────────────────────────────────────────────────────────

/// Times of the potentially slow field steps (reported in the IMP-16 log). Run with
/// `--run-ignored only` in a release build.
#[test]
#[ignore = "measurement, not a check"]
fn measure_field_costs() {
    // A 4096² image field: validation + Lipschitz bound (add) and lowering (finish).
    let n = 4096u32;
    let mut rng = Rng(1);
    let px: Vec<f32> = (0..n * n).map(|_| rng.f() as f32).collect();
    let t = Instant::now();
    let img = Arc::new(GrayImage::new(n, n, px).expect("image"));
    let t_new = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 40.0 })).expect("s");
    let f = b
        .add(Node::Field(FieldNode::Image {
            image: img,
            plane_to_world: Transform::IDENTITY,
            size: [100.0, 100.0],
        }))
        .expect("f");
    let t_add = t.elapsed().as_secs_f64();
    let o = b
        .add(Node::Offset {
            child: s,
            distance: Scalar::Field {
                field: f,
                ramp: ramp(0.0, 1.0, 0.0, 1.0, RampCurve::Linear),
            },
        })
        .expect("o");
    let t = Instant::now();
    let g = b.finish(o).expect("g");
    let t_finish = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let mut bytes = Vec::new();
    g.write_binary(&mut bytes).expect("w");
    let t_write = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let _ = SdfGraph::read_binary(&bytes).expect("r");
    let t_read = t.elapsed().as_secs_f64();
    eprintln!(
        "image 4096²: GrayImage::new {t_new:.3} s, add (Lipschitz) {t_add:.3} s, finish {t_finish:.3} s, AMGI write {t_write:.3} s ({} MB), read {t_read:.3} s",
        bytes.len() / 1_000_000
    );
    // Expression with a domain: parse + Lipschitz over 512 sub-boxes.
    let src = "0.5 + 0.4*sin(x/7)*cos(y/5) + exp(-(x*x + y*y)/900) + clamp(z/50, 0, 1)^2";
    let d = Aabb3::new(Point3::splat(-50.0), Point3::splat(50.0));
    let t = Instant::now();
    let e = Arc::new(FieldExpr::parse(src).expect("p").with_domain(d).expect("d"));
    eprintln!(
        "expression parse + domain Lipschitz: {:.3} ms (L = {:.4})",
        t.elapsed().as_secs_f64() * 1e3,
        e.lipschitz()
    );
    // 1 M expression evaluations, and the bake to a scalar grid (100 mm at 0.5 mm).
    let pts: Vec<Point3> = (0..1_000_000).map(|_| rng.in_box(&d)).collect();
    let mut out = vec![0.0; pts.len()];
    let t = Instant::now();
    e.values(&pts, &mut out);
    eprintln!("1 M expression values: {:.3} s", t.elapsed().as_secs_f64());
    let t = Instant::now();
    let grid = SampledGrid::bake(&*e, d, 0.5, 0.0, GridKind::Scalar, &ctx()).expect("bake");
    eprintln!(
        "bake to a scalar grid (200³ cells): {:.3} s, {} bricks",
        t.elapsed().as_secs_f64(),
        grid.brick_count()
    );
    // Grading a large beam graph.
    let region = sphere_graph(50.0, Vec3::ZERO);
    let l = LatticeNode::strut(
        Arc::new(UnitCell::builtin(StrutCell::Octet)),
        3.0,
        Scalar::Const(1.0),
    );
    let mut bg = BeamGraph::from_periodic(&l, &region, region.bounds(), &ctx()).expect("beams");
    let t = Instant::now();
    bg.graded(&*e, &ramp(0.0, 2.0, 0.4, 1.2, RampCurve::Linear), &ctx())
        .expect("graded");
    eprintln!(
        "graded {} beams ({} nodes): {:.3} s",
        bg.len(),
        bg.nodes.len(),
        t.elapsed().as_secs_f64()
    );
}
