//! IMP-01: `SdfGraph` primitives against closed forms, smooth booleans, interval and Lipschitz
//! properties, bounds, gradients, the `AMGI` round trip, hash stability, validation and the
//! R1 evaluation budget.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

mod common;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Quat, Transform, Vec3};
use amg_implicit::graph::OpCode;
use amg_implicit::{
    GraphBuilder, ImplicitError, Interval, MeshSdf, Node, Primitive, Ramp, RampCurve, Scalar,
    SdfGraph, Similarity,
};
use amg_jobs::JobCtx;
use amg_mesh::corpus::quick_stats;
use amg_mesh::corpus::synth::{Shape, SynthSpec, generate};
use amg_mesh::iso::{IsoOpts, ScalarField, extract_isosurface};
use amg_mesh::{BoolOp, ShellSide};
use common::Rng;
use common::csg::{self, CsgOpts};
use proptest::prelude::*;

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn single(p: Primitive) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let id = b.add(Node::Prim(p)).unwrap();
    b.finish(id).unwrap()
}

fn cube(c: Point3, half: f64) -> Aabb3 {
    Aabb3::new(c - Vec3::splat(half), c + Vec3::splat(half))
}

// ── closed-form oracles (written independently of the crate's formulas) ─────────────────

/// Signed distance to the 2D rectangle `[0, w] × [-h, h]` for `x ≥ 0` (ρ, z half-plane).
fn rect_2d(x: f64, z: f64, w: f64, h: f64) -> f64 {
    let (cx, cz) = (x.min(w), z.abs().min(h));
    if x <= w && z.abs() <= h {
        -(w - x).min(h - z.abs())
    } else {
        ((x - cx).powi(2) + (z.abs() - cz).powi(2)).sqrt()
    }
}

fn seg_dist_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let ap = [p[0] - a[0], p[1] - a[1]];
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if l2 > 0.0 {
        ((ap[0] * ab[0] + ap[1] * ab[1]) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = [ap[0] - t * ab[0], ap[1] - t * ab[1]];
    (d[0] * d[0] + d[1] * d[1]).sqrt()
}

fn oracle(p: &Primitive, q: Point3) -> f64 {
    let rho = (q.x * q.x + q.y * q.y).sqrt();
    match p {
        Primitive::Sphere { r } => q.length() - r,
        Primitive::Box { half, corner_r } => {
            let inner = *half - Vec3::splat(*corner_r);
            let a = q.abs();
            let inside = a.x <= inner.x && a.y <= inner.y && a.z <= inner.z;
            let d = if inside {
                -(inner - a).min_element()
            } else {
                (a - a.min(inner)).length()
            };
            d - corner_r
        }
        Primitive::Cylinder { r, half_h } => rect_2d(rho, q.z, *r, *half_h),
        Primitive::Capsule { a, b, r } => {
            let ab = *b - *a;
            let l2 = ab.length_squared();
            let t = if l2 > 0.0 {
                ((q - *a).dot(ab) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (q - (*a + ab * t)).length() - r
        }
        Primitive::Cone { r0, r1, h } => {
            let pt = [rho, q.z];
            let d = seg_dist_2d(pt, [0.0, 0.0], [*r0, 0.0])
                .min(seg_dist_2d(pt, [*r0, 0.0], [*r1, *h]))
                .min(seg_dist_2d(pt, [*r1, *h], [0.0, *h]));
            let inside = q.z >= 0.0 && q.z <= *h && rho <= r0 + (r1 - r0) * q.z / h;
            if inside { -d } else { d }
        }
        Primitive::Torus { major, minor } => ((rho - major).powi(2) + q.z * q.z).sqrt() - minor,
        Primitive::HalfSpace { normal, offset } => normal.dot(q) - offset,
    }
}

fn reference_prims() -> Vec<Primitive> {
    vec![
        Primitive::Sphere { r: 3.0 },
        Primitive::Box {
            half: Vec3::new(4.0, 2.0, 3.0),
            corner_r: 0.0,
        },
        Primitive::Box {
            half: Vec3::new(4.0, 2.0, 3.0),
            corner_r: 1.5,
        },
        Primitive::Cylinder {
            r: 2.5,
            half_h: 4.0,
        },
        Primitive::Capsule {
            a: Point3::new(-3.0, 1.0, 0.5),
            b: Point3::new(2.0, -1.0, 2.0),
            r: 1.25,
        },
        Primitive::Capsule {
            a: Point3::new(1.0, 1.0, 1.0),
            b: Point3::new(1.0, 1.0, 1.0),
            r: 2.0,
        },
        Primitive::Cone {
            r0: 3.0,
            r1: 1.0,
            h: 5.0,
        },
        Primitive::Cone {
            r0: 0.0,
            r1: 2.0,
            h: 4.0,
        },
        Primitive::Cone {
            r0: 2.0,
            r1: 2.0,
            h: 3.0,
        },
        Primitive::Torus {
            major: 4.0,
            minor: 1.5,
        },
        Primitive::HalfSpace {
            normal: Vec3::new(0.6, -0.8, 0.0),
            offset: 1.5,
        },
    ]
}

#[test]
fn primitives_match_closed_forms() {
    let mut worst = 0.0f64;
    for (k, p) in reference_prims().into_iter().enumerate() {
        let g = if let Primitive::HalfSpace { .. } = p {
            // A half-space alone is unbounded: clip it with a big sphere far away from the
            // sample region's values (the sphere distance is < the half-space's everywhere
            // sampled... not needed: evaluate through the tape directly via an intersection
            // that the half-space dominates).
            let mut b = GraphBuilder::new();
            let h = b.add(Node::Prim(p.clone())).unwrap();
            let s = b.add(Node::Prim(Primitive::Sphere { r: 1000.0 })).unwrap();
            let i = b
                .add(Node::Bool {
                    op: BoolOp::Intersection,
                    a: h,
                    b: s,
                    blend: 0.0,
                })
                .unwrap();
            b.finish(i).unwrap()
        } else {
            single(p.clone())
        };
        let mut rng = Rng(100 + k as u64);
        for _ in 0..10_000 {
            let q = Point3::new(
                rng.range(-8.0, 8.0),
                rng.range(-8.0, 8.0),
                rng.range(-3.0, 8.0),
            );
            let want = oracle(&p, q);
            let got = g.eval(q);
            let err = (got - want).abs();
            worst = worst.max(err);
            assert!(err <= 1e-12, "{p:?} at {q}: {got} vs {want}");
        }
    }
    eprintln!("primitives: worst |eval − closed form| = {worst:e} mm (10 k points each)");
}

#[test]
fn placed_primitives_match_closed_forms_in_the_local_frame() {
    let mut rng = Rng(7);
    for p in reference_prims() {
        if matches!(p, Primitive::HalfSpace { .. }) {
            continue;
        }
        let q = Quat::from_axis_angle(Vec3::new(1.0, 2.0, -0.5).normalize(), 0.7);
        let xf = Similarity {
            rigid: Transform::from_rotation_translation(q, Vec3::new(3.0, -2.0, 1.0)),
            scale: 1.75,
        };
        let mut b = GraphBuilder::new();
        let id = b.add(Node::Prim(p.clone())).unwrap();
        let x = b.add(Node::Xform { child: id, xf }).unwrap();
        let g = b.finish(x).unwrap();
        let inv = xf.rigid.inverse();
        for _ in 0..2_000 {
            let w = Point3::new(
                rng.range(-12.0, 15.0),
                rng.range(-14.0, 12.0),
                rng.range(-10.0, 14.0),
            );
            let local = inv.transform_point3(w) / xf.scale;
            let want = xf.scale * oracle(&p, local);
            assert!(
                (g.eval(w) - want).abs() <= 1e-11,
                "{p:?} at {w}: {} vs {want}",
                g.eval(w)
            );
        }
    }
}

#[test]
fn smooth_booleans_with_zero_blend_are_exact_min_max() {
    let mut rng = Rng(3);
    for op in [BoolOp::Union, BoolOp::Intersection, BoolOp::Difference] {
        let build = |blend: f64| {
            let mut b = GraphBuilder::new();
            let s = b.add(Node::Prim(Primitive::Sphere { r: 3.0 })).unwrap();
            let c = b
                .add(Node::Prim(Primitive::Box {
                    half: Vec3::new(2.0, 4.0, 1.0),
                    corner_r: 0.5,
                }))
                .unwrap();
            let cx = b
                .add(Node::Xform {
                    child: c,
                    xf: Similarity::translation(Vec3::new(2.0, 0.0, 0.0)),
                })
                .unwrap();
            let r = b
                .add(Node::Bool {
                    op,
                    a: s,
                    b: cx,
                    blend,
                })
                .unwrap();
            b.finish(r).unwrap()
        };
        let g = build(0.0);
        let s = single(Primitive::Sphere { r: 3.0 });
        let bx = single(Primitive::Box {
            half: Vec3::new(2.0, 4.0, 1.0),
            corner_r: 0.5,
        });
        let smooth = build(1.0);
        for _ in 0..5_000 {
            let p = Point3::new(
                rng.range(-6.0, 6.0),
                rng.range(-6.0, 6.0),
                rng.range(-6.0, 6.0),
            );
            let (a, b) = (s.eval(p), bx.eval(p - Vec3::new(2.0, 0.0, 0.0)));
            let want = match op {
                BoolOp::Union => a.min(b),
                BoolOp::Intersection => a.max(b),
                BoolOp::Difference => a.max(-b),
            };
            assert_eq!(g.eval(p).to_bits(), want.to_bits(), "{op:?} at {p}");
            // The smooth version differs only within the blend band, by at most k/4.
            let d = smooth.eval(p) - want;
            match op {
                BoolOp::Union => assert!((-0.25 - 1e-12..=0.0).contains(&d)),
                _ => assert!((0.0..=0.25 + 1e-12).contains(&d)),
            }
            let other = match op {
                BoolOp::Difference => -b,
                _ => b,
            };
            if (a - other).abs() >= 1.0 {
                assert_eq!(smooth.eval(p), want);
            }
        }
    }
}

#[test]
fn offset_and_shell_formulas() {
    let s = single(Primitive::Sphere { r: 5.0 });
    let mk = |f: &dyn Fn(&mut GraphBuilder, amg_implicit::NodeId) -> amg_implicit::NodeId| {
        let mut b = GraphBuilder::new();
        let id = b.add(Node::Prim(Primitive::Sphere { r: 5.0 })).unwrap();
        let r = f(&mut b, id);
        b.finish(r).unwrap()
    };
    let off = mk(&|b, c| {
        b.add(Node::Offset {
            child: c,
            distance: Scalar::Const(1.5),
        })
        .unwrap()
    });
    let shell = |side| {
        mk(&move |b, c| {
            b.add(Node::Shell {
                child: c,
                thickness: Scalar::Const(1.0),
                side,
            })
            .unwrap()
        })
    };
    let (si, so, sb) = (
        shell(ShellSide::Inside),
        shell(ShellSide::Outside),
        shell(ShellSide::Both),
    );
    for r in [0.0, 2.0, 4.0, 4.5, 5.0, 5.5, 6.0, 9.0] {
        let p = Point3::new(r, 0.0, 0.0);
        let d = s.eval(p);
        assert_eq!(off.eval(p), d - 1.5);
        assert_eq!(si.eval(p), (d + 0.5).abs() - 0.5);
        assert_eq!(so.eval(p), (d - 0.5).abs() - 0.5);
        assert_eq!(sb.eval(p), d.abs() - 0.5);
    }
    // Inside shell occupies r ∈ [4, 5], outside [5, 6], both [4.5, 5.5].
    assert!(si.eval(Point3::new(4.5, 0.0, 0.0)) < 0.0 && si.eval(Point3::new(5.5, 0.0, 0.0)) > 0.0);
    assert!(so.eval(Point3::new(5.5, 0.0, 0.0)) < 0.0 && so.eval(Point3::new(4.5, 0.0, 0.0)) > 0.0);
    assert_eq!(off.bounds(), cube(Point3::ZERO, 6.5).union(&off.bounds()));
    assert!(off.bounds().max.x >= 6.5 && so.bounds().max.x >= 6.0);
}

#[test]
fn field_driven_offset_uses_the_ramp() {
    // Offset of a sphere by a ramp over x (a half-space field clipped by a big box is not
    // needed: fields need not be bounded).
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 10.0 })).unwrap();
    let fx = b
        .add(Node::Prim(Primitive::HalfSpace {
            normal: Vec3::X,
            offset: 0.0,
        }))
        .unwrap();
    let ramp = Ramp {
        input: [-10.0, 10.0],
        output: [0.0, 2.0],
        curve: RampCurve::Linear,
    };
    let o = b
        .add(Node::Offset {
            child: s,
            distance: Scalar::Field { field: fx, ramp },
        })
        .unwrap();
    let g = b.finish(o).unwrap();
    for x in [-15.0, -10.0, -3.0, 0.0, 4.0, 10.0, 12.0] {
        let p = Point3::new(x, 1.0, 0.0);
        let want = (p.length() - 10.0) - ramp.apply(x);
        assert_eq!(g.eval(p), want);
    }
    assert_eq!(ramp.apply(-20.0), 0.0);
    assert_eq!(ramp.apply(20.0), 2.0);
    // L = 1 + slope 0.1.
    assert!((g.lipschitz() - 1.1).abs() < 1e-15);
    // The bounds grow by the maximum offset.
    assert!(g.bounds().max.x >= 12.0 && g.bounds().max.x < 12.0 + 1e-9);
}

#[test]
fn finish_rejects_unbounded_graphs_and_add_rejects_non_uniform_scale() {
    let hs = Primitive::HalfSpace {
        normal: Vec3::new(1.0, 1.0, 0.0),
        offset: 2.0,
    };
    let mut b = GraphBuilder::new();
    let h = b.add(Node::Prim(hs.clone())).unwrap();
    assert!(matches!(b.finish(h), Err(ImplicitError::Unbounded)));

    // Union and difference with a half-space stay unbounded; intersection is bounded.
    for (op, bounded) in [
        (BoolOp::Union, false),
        (BoolOp::Difference, false),
        (BoolOp::Intersection, true),
    ] {
        let mut b = GraphBuilder::new();
        let h = b.add(Node::Prim(hs.clone())).unwrap();
        let s = b.add(Node::Prim(Primitive::Sphere { r: 1.0 })).unwrap();
        let r = b
            .add(Node::Bool {
                op,
                a: h,
                b: s,
                blend: 0.0,
            })
            .unwrap();
        assert_eq!(b.finish(r).is_ok(), bounded, "{op:?}");
    }
    // An axis-aligned half-space is half-bounded: intersecting two opposite ones with a
    // cylinder of infinite... a slab ∩ slab ∩ slab of six planes is bounded.
    let mut b = GraphBuilder::new();
    let mut acc = None;
    for (n, o) in [
        (Vec3::X, 1.0),
        (-Vec3::X, 1.0),
        (Vec3::Y, 2.0),
        (-Vec3::Y, 2.0),
        (Vec3::Z, 3.0),
        (-Vec3::Z, 3.0),
    ] {
        let id = b
            .add(Node::Prim(Primitive::HalfSpace {
                normal: n,
                offset: o,
            }))
            .unwrap();
        acc = Some(match acc {
            None => id,
            Some(a) => b
                .add(Node::Bool {
                    op: BoolOp::Intersection,
                    a,
                    b: id,
                    blend: 0.0,
                })
                .unwrap(),
        });
    }
    let slab = b.finish(acc.unwrap()).unwrap();
    assert!(slab.bounds().max.x >= 1.0 && slab.bounds().max.x < 1.0 + 1e-12);
    assert!(slab.bounds().min.z <= -3.0 && slab.bounds().min.z > -3.0 - 1e-12);

    // Non-uniform scale and shear are refused.
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 1.0 })).unwrap();
    for rigid in [
        Transform::from_scale(Vec3::new(1.0, 2.0, 1.0)),
        Transform::from_mat3(amg_core::Mat3::from_cols(
            Vec3::X,
            Vec3::new(0.3, 1.0, 0.0),
            Vec3::Z,
        )),
    ] {
        let r = b.add(Node::Xform {
            child: s,
            xf: Similarity { rigid, scale: 1.0 },
        });
        assert!(matches!(r, Err(ImplicitError::NonUniformScale)), "{r:?}");
    }
    // A uniform scale inside the matrix is accepted and moved into `scale`.
    let x = b
        .add(Node::Xform {
            child: s,
            xf: Similarity {
                rigid: Transform::from_scale(Vec3::splat(2.0)),
                scale: 1.5,
            },
        })
        .unwrap();
    let g = b.finish(x).unwrap();
    let Node::Xform { xf, .. } = &g.nodes()[1] else {
        panic!("xform expected")
    };
    assert!((xf.scale - 3.0).abs() < 1e-15);
    assert!((g.eval(Point3::new(5.0, 0.0, 0.0)) - 2.0).abs() < 1e-14);

    // Invalid values.
    let mut b = GraphBuilder::new();
    for p in [
        Primitive::Sphere { r: 0.0 },
        Primitive::Sphere { r: f64::NAN },
        Primitive::Box {
            half: Vec3::ONE,
            corner_r: 1.5,
        },
        Primitive::Cone {
            r0: 0.0,
            r1: 0.0,
            h: 1.0,
        },
        Primitive::HalfSpace {
            normal: Vec3::ZERO,
            offset: 0.0,
        },
    ] {
        assert!(matches!(
            b.add(Node::Prim(p)),
            Err(ImplicitError::InvalidValue { .. })
        ));
    }
    let s = b.add(Node::Prim(Primitive::Sphere { r: 1.0 })).unwrap();
    assert!(
        b.add(Node::Bool {
            op: BoolOp::Union,
            a: s,
            b: amg_implicit::NodeId(9),
            blend: 0.0
        })
        .is_err()
    );
    assert!(
        b.add(Node::Shell {
            child: s,
            thickness: Scalar::Const(0.0),
            side: ShellSide::Both
        })
        .is_err()
    );
}

// ── properties over random graphs ───────────────────────────────────────────────────────

fn sample_in(rng: &mut Rng, b: &Aabb3) -> Point3 {
    rng.in_box(b)
}

fn check_intervals(g: &SdfGraph, seed: u64, boxes: usize) -> usize {
    let mut rng = Rng(seed ^ 0xA5A5);
    let gb = g.bounds();
    let region = if gb.is_empty() {
        cube(Point3::ZERO, 30.0)
    } else {
        gb.expanded(5.0)
    };
    let mut checked = 0;
    for k in 0..boxes {
        let c = sample_in(&mut rng, &region);
        let half = match k % 4 {
            0 => rng.range(0.001, 0.05),
            1 => rng.range(0.05, 1.0),
            2 => rng.range(1.0, 5.0),
            _ => rng.range(5.0, 25.0),
        };
        let bx = Aabb3::new(
            c - Vec3::new(half, rng.range(0.2, 1.0) * half, half),
            c + Vec3::new(rng.range(0.2, 1.0) * half, half, half),
        );
        let iv = g.eval_interval(&bx);
        assert!(iv.lo <= iv.hi, "inverted interval {iv:?}");
        let mut pts: Vec<Point3> = (0..8)
            .map(|i| {
                Point3::new(
                    if i & 1 == 0 { bx.min.x } else { bx.max.x },
                    if i & 2 == 0 { bx.min.y } else { bx.max.y },
                    if i & 4 == 0 { bx.min.z } else { bx.max.z },
                )
            })
            .collect();
        pts.extend((0..12).map(|_| sample_in(&mut rng, &bx)));
        pts.push(bx.center());
        for p in pts {
            let v = g.eval(p);
            assert!(
                iv.contains(v),
                "value {v} at {p} outside {iv:?} for box {bx:?}"
            );
            assert!(g.may_cross(&bx, v));
            checked += 1;
        }
    }
    checked
}

fn check_lipschitz(g: &SdfGraph, seed: u64, pairs: usize) -> f64 {
    let mut rng = Rng(seed ^ 0x5A5A);
    let region = if g.bounds().is_empty() {
        cube(Point3::ZERO, 30.0)
    } else {
        g.bounds().expanded(5.0)
    };
    let l = g.lipschitz();
    let mut worst: f64 = 0.0;
    for k in 0..pairs {
        let p = sample_in(&mut rng, &region);
        let step = [1e-4, 1e-2, 0.3, 3.0][k % 4];
        let dir = Vec3::new(
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
        )
        .normalize_or_zero();
        let q = p + dir * step;
        let (fp, fq) = (g.eval(p), g.eval(q));
        let dist = (q - p).length();
        let ratio = (fp - fq).abs() / dist;
        worst = worst.max(ratio / l);
        assert!(
            (fp - fq).abs() <= l * dist * (1.0 + 1e-9) + 1e-9,
            "|Δf| = {} > L·|Δp| = {} (L = {l}) at {p}",
            (fp - fq).abs(),
            l * dist
        );
    }
    worst
}

fn check_bounds(g: &SdfGraph, seed: u64, n: usize) {
    let mut rng = Rng(seed ^ 0x77);
    let b0 = g.bounds();
    let b1 = g.bounds_at(1.0);
    let region = if b0.is_empty() {
        cube(Point3::ZERO, 30.0)
    } else {
        b0.expanded(4.0)
    };
    let tol = amg_core::Tolerance::default();
    for _ in 0..n {
        let p = sample_in(&mut rng, &region);
        let v = g.eval(p);
        if v <= 0.0 {
            assert!(
                b0.contains(p, &tol),
                "inside point {p} ({v}) outside {b0:?}"
            );
        }
        if v <= 1.0 && b1.min.is_finite() && b1.max.is_finite() {
            assert!(b1.contains(p, &tol), "level-1 point {p} outside {b1:?}");
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 1000, ..ProptestConfig::default() })]

    /// Done-when: 1 000 random graphs × 100 boxes, every sampled value in the box interval.
    #[test]
    fn interval_is_conservative(seed in any::<u64>()) {
        let g = csg::graph(seed, &CsgOpts::full(1 + (seed % 12) as usize, 40.0));
        check_intervals(&g, seed, 100);
    }

    /// Done-when: finite differences never exceed the Lipschitz bound.
    #[test]
    fn lipschitz_bound_holds(seed in any::<u64>()) {
        let g = csg::graph(seed, &CsgOpts::full(1 + (seed % 12) as usize, 40.0));
        check_lipschitz(&g, seed, 200);
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 300, ..ProptestConfig::default() })]

    #[test]
    fn bounds_contain_the_solid(seed in any::<u64>()) {
        let g = csg::graph(seed, &CsgOpts::full(1 + (seed % 10) as usize, 40.0));
        check_bounds(&g, seed, 400);
    }

    /// Done-when: binary round trip is bit-exact, hashes equal.
    #[test]
    fn binary_round_trip_is_bit_exact(seed in any::<u64>()) {
        let g = csg::graph(seed, &CsgOpts::full(1 + (seed % 16) as usize, 40.0));
        let mut bytes = Vec::new();
        g.write_binary(&mut bytes).unwrap();
        let h = SdfGraph::read_binary(&bytes).unwrap();
        let mut again = Vec::new();
        h.write_binary(&mut again).unwrap();
        prop_assert_eq!(&bytes, &again);
        prop_assert_eq!(g.hash(), h.hash());
        prop_assert_eq!(g.nodes().len(), h.nodes().len());
        prop_assert_eq!(g.lipschitz().to_bits(), h.lipschitz().to_bits());
        prop_assert_eq!(g.bounds(), h.bounds());
        let mut rng = Rng(seed);
        for _ in 0..50 {
            let p = rng.in_box(&cube(Point3::ZERO, 25.0));
            prop_assert_eq!(g.eval(p).to_bits(), h.eval(p).to_bits());
        }
    }

    /// The gradient's value is the point value, and the gradient matches central
    /// differences away from kinks.
    #[test]
    fn gradient_matches_values(seed in any::<u64>()) {
        let g = csg::graph(seed, &CsgOpts::full(1 + (seed % 8) as usize, 40.0));
        let mut rng = Rng(seed ^ 0x99);
        let region = cube(Point3::ZERO, 25.0);
        let mut agree = 0;
        let n = 100;
        for _ in 0..n {
            let p = rng.in_box(&region);
            let (v, gr) = g.eval_grad(p);
            prop_assert_eq!(v.to_bits(), g.eval(p).to_bits());
            prop_assert!(gr.length() <= g.lipschitz() * (1.0 + 1e-9) + 1e-9);
            let h = 1e-6;
            let fd = Vec3::new(
                g.eval(p + Vec3::X * h) - g.eval(p - Vec3::X * h),
                g.eval(p + Vec3::Y * h) - g.eval(p - Vec3::Y * h),
                g.eval(p + Vec3::Z * h) - g.eval(p - Vec3::Z * h),
            ) / (2.0 * h);
            if (fd - gr).length() < 1e-5 {
                agree += 1;
            }
        }
        // Kinks (sharp booleans, box edges, shells) are rare at random points.
        prop_assert!(agree >= n * 9 / 10, "{agree}/{n} gradients agree");
    }
}

#[test]
fn interval_property_summary() {
    // A deterministic re-run of the property tests' sizes, to report numbers.
    let mut checked = 0;
    let mut worst: f64 = 0.0;
    for seed in 0..1000u64 {
        let g = csg::graph(seed * 7919, &CsgOpts::full(1 + (seed % 12) as usize, 40.0));
        checked += check_intervals(&g, seed, 100);
        worst = worst.max(check_lipschitz(&g, seed, 200));
    }
    eprintln!(
        "interval: {checked} sampled values in 100 000 boxes of 1 000 graphs, all contained; \
         Lipschitz: max |Δf|/(L·|Δp|) = {worst:.6}"
    );
}

#[test]
fn interval_is_tight_for_a_sphere() {
    let g = single(Primitive::Sphere { r: 10.0 });
    let iv = g.eval_interval(&cube(Point3::new(20.0, 0.0, 0.0), 1.0));
    let r = 3f64.sqrt();
    assert!((iv.lo - (10.0 - r)).abs() < 1e-9 && (iv.hi - (10.0 + r)).abs() < 1e-9);
    assert!(!g.may_cross(&cube(Point3::new(20.0, 0.0, 0.0), 1.0), 0.0));
    assert!(g.may_cross(&cube(Point3::new(10.0, 0.0, 0.0), 1.0), 0.0));
    assert!(g.may_cross(&cube(Point3::new(10.0, 0.0, 0.0), 1.0), f64::NAN));
    assert_eq!(
        g.eval_interval(&Aabb3::new(Point3::ZERO, Point3::NAN)),
        Interval::EVERYTHING
    );
    assert!(g.eval(Point3::NAN).is_nan());
}

// ── encoding, hash, threads ─────────────────────────────────────────────────────────────

fn reference_graph() -> SdfGraph {
    csg::graph(0x1234_5678, &CsgOpts::full(24, 60.0))
}

/// The hash of a fixed graph is a constant: equal across runs, builds and platforms with
/// IEEE-754 f64 (the encoding hashes raw bits, never pointers or iteration order).
#[test]
fn hash_is_stable_across_runs() {
    let g = reference_graph();
    let hex = g.hash().to_hex();
    eprintln!("reference graph hash {hex}");
    assert_eq!(hex, REFERENCE_HASH);
    assert_eq!(reference_graph().hash(), g.hash());
}

const REFERENCE_HASH: &str = "c9a37851e904fcdf0d41fa4cc00b9a0df30ff38333481f1f02b6701c13ff0e01";

#[test]
fn hash_and_values_equal_across_thread_counts() {
    let mut rng = Rng(5);
    let pts: Vec<Point3> = (0..20_000)
        .map(|_| rng.in_box(&cube(Point3::ZERO, 40.0)))
        .collect();
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        pool.install(|| {
            let g = reference_graph();
            let mut out = vec![0.0; pts.len()];
            g.eval_batch(&pts, &mut out);
            let mut bytes = Vec::new();
            g.write_binary(&mut bytes).unwrap();
            (
                g.hash(),
                out.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                bytes,
            )
        })
    };
    let a = run(1);
    assert_eq!(a, run(4));
    assert_eq!(a, run(16));
    // eval_batch equals eval.
    let g = reference_graph();
    for (p, v) in pts.iter().zip(&a.1).take(2_000) {
        assert_eq!(g.eval(*p).to_bits(), *v);
    }
}

/// The blocked batch interpreter gives exactly the point evaluator's values (any length,
/// NaN points included), for every op kind.
#[test]
fn batch_equals_point_eval_bit_for_bit() {
    let mut checked = 0;
    for seed in 0..60u64 {
        let g = csg::graph(
            seed * 31 + 5,
            &CsgOpts::full(1 + (seed % 14) as usize, 40.0),
        );
        let mut rng = Rng(seed);
        let n = 1 + (seed as usize * 37) % 700;
        let mut pts: Vec<Point3> = (0..n)
            .map(|_| rng.in_box(&cube(Point3::ZERO, 30.0)))
            .collect();
        pts[n / 2] = Point3::new(f64::NAN, 0.0, 0.0);
        let mut out = vec![0.0; n];
        g.eval_batch(&pts, &mut out);
        for (p, v) in pts.iter().zip(&out) {
            assert_eq!(g.eval(*p).to_bits(), v.to_bits(), "seed {seed} at {p}");
            checked += 1;
        }
    }
    // Mesh SDF ops too.
    let m = torus_mesh_sdf();
    let mut b = GraphBuilder::new();
    let id = b.add(Node::MeshSdf(m)).unwrap();
    let g = b.finish(id).unwrap();
    let mut rng = Rng(1);
    let pts: Vec<Point3> = (0..300)
        .map(|_| rng.in_box(&cube(Point3::ZERO, 16.0)))
        .collect();
    let mut out = vec![0.0; pts.len()];
    g.eval_batch(&pts, &mut out);
    for (p, v) in pts.iter().zip(&out) {
        assert_eq!(g.eval(*p).to_bits(), v.to_bits());
    }
    assert!(checked > 10_000);
}

#[test]
fn equal_graphs_hash_equal_and_differences_change_the_hash() {
    let mk = |r: f64, extra: bool| {
        let mut b = GraphBuilder::new();
        if extra {
            // Unreachable nodes are dropped by `finish`.
            b.add(Node::Prim(Primitive::Torus {
                major: 3.0,
                minor: 1.0,
            }))
            .unwrap();
        }
        let s = b.add(Node::Prim(Primitive::Sphere { r })).unwrap();
        let x = b
            .add(Node::Xform {
                child: s,
                xf: Similarity::translation(Vec3::new(-0.0, 1.0, 2.0)),
            })
            .unwrap();
        b.finish(x).unwrap()
    };
    assert_eq!(mk(2.0, false).hash(), mk(2.0, true).hash());
    assert_eq!(mk(2.0, true).nodes().len(), 2);
    assert_ne!(mk(2.0, false).hash(), mk(2.0 + 1e-12, false).hash());
    // -0.0 is normalised.
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 2.0 })).unwrap();
    let x = b
        .add(Node::Xform {
            child: s,
            xf: Similarity::translation(Vec3::new(0.0, 1.0, 2.0)),
        })
        .unwrap();
    assert_eq!(b.finish(x).unwrap().hash(), mk(2.0, false).hash());
}

#[test]
fn import_shares_payloads_and_keeps_values() {
    let a = reference_graph();
    let s = single(Primitive::Sphere { r: 4.0 });
    let mut b = GraphBuilder::new();
    let ra = b.import(&a);
    let rs = b.import(&s);
    let u = b
        .add(Node::Bool {
            op: BoolOp::Union,
            a: ra,
            b: rs,
            blend: 0.0,
        })
        .unwrap();
    let g = b.finish(u).unwrap();
    let mut rng = Rng(9);
    for _ in 0..1000 {
        let p = rng.in_box(&cube(Point3::ZERO, 35.0));
        assert_eq!(g.eval(p), a.eval(p).min(s.eval(p)));
    }
    assert_eq!(g.nodes().len(), a.nodes().len() + 2);
    // Re-importing the imported graph alone gives the same hash.
    let mut b = GraphBuilder::new();
    let r = b.import(&a);
    assert_eq!(b.finish(r).unwrap().hash(), a.hash());
}

#[test]
fn decode_rejects_corrupt_data() {
    let g = reference_graph();
    let mut bytes = Vec::new();
    g.write_binary(&mut bytes).unwrap();
    assert_eq!(&bytes[..4], b"AMGI");
    let mut bad = bytes.clone();
    bad[0] = b'X';
    assert!(matches!(
        SdfGraph::read_binary(&bad),
        Err(ImplicitError::Encoding(_))
    ));
    let mut bad = bytes.clone();
    let mid = bad.len() / 2;
    bad[mid] ^= 1;
    assert!(matches!(
        SdfGraph::read_binary(&bad),
        Err(ImplicitError::Encoding(_))
    ));
    assert!(SdfGraph::read_binary(&bytes[..bytes.len() - 1]).is_err());
    assert!(SdfGraph::read_binary(&[]).is_err());
    // A future version is refused.
    let mut v2 = bytes[..bytes.len() - 32].to_vec();
    v2[4] = 2;
    let sum = *blake3::hash(&v2).as_bytes();
    v2.extend_from_slice(&sum);
    let e = SdfGraph::read_binary(&v2).unwrap_err();
    assert!(e.to_string().contains("version"), "{e}");
}

// ── mesh SDF nodes ──────────────────────────────────────────────────────────────────────

fn torus_mesh_sdf() -> Arc<MeshSdf> {
    let m = generate(&SynthSpec {
        shape: Shape::Torus {
            major_segments: 48,
            minor_segments: 24,
            major: 10.0,
            minor: 3.0,
        },
        defects: vec![],
        seed: 1,
    })
    .mesh;
    Arc::new(MeshSdf::new(common::spatial(m), 2.0))
}

#[test]
fn mesh_sdf_node_evaluates_round_trips_and_is_conservative() {
    let m = torus_mesh_sdf();
    let mut b = GraphBuilder::new();
    let id = b.add(Node::MeshSdf(m.clone())).unwrap();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 6.0 })).unwrap();
    let u = b
        .add(Node::Bool {
            op: BoolOp::Union,
            a: id,
            b: s,
            blend: 1.0,
        })
        .unwrap();
    let g = b.finish(u).unwrap();
    assert_eq!(g.tape().meshes().len(), 1);
    assert!(g.tape().ops().iter().any(|o| o.code == OpCode::MeshSdf));
    let mut rng = Rng(4);
    for _ in 0..500 {
        let p = rng.in_box(&cube(Point3::ZERO, 16.0));
        let want = prim_smin(m.signed(p), p.length() - 6.0, 1.0);
        assert!((g.eval(p) - want).abs() < 1e-12);
    }
    // Interval conservativeness and bounds with a mesh node.
    check_intervals(&g, 11, 300);
    check_bounds(&g, 12, 3000);
    // Gradient of the mesh part points away from the closest point.
    let p = Point3::new(14.5, 0.0, 0.0);
    let (_, gr) = g.eval_grad(p);
    assert!((gr - Vec3::X).length() < 1e-6, "{gr}");

    // Round trip: the mesh is embedded.
    let mut bytes = Vec::new();
    g.write_binary(&mut bytes).unwrap();
    let h = SdfGraph::read_binary(&bytes).unwrap();
    assert_eq!(h.hash(), g.hash());
    let mut again = Vec::new();
    h.write_binary(&mut again).unwrap();
    assert_eq!(bytes, again);
    for _ in 0..200 {
        let p = rng.in_box(&cube(Point3::ZERO, 16.0));
        assert_eq!(g.eval(p).to_bits(), h.eval(p).to_bits());
    }
    // Beyond the band the region is unbounded.
    assert!(!g.bounds_at(5.0).max.x.is_finite());
}

fn prim_smin(a: f64, b: f64, k: f64) -> f64 {
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

#[test]
fn isosurface_of_a_graph_is_closed_with_the_right_volume() {
    let mut b = GraphBuilder::new();
    let s = b.add(Node::Prim(Primitive::Sphere { r: 10.0 })).unwrap();
    let c = b
        .add(Node::Prim(Primitive::Cylinder {
            r: 4.0,
            half_h: 20.0,
        }))
        .unwrap();
    let d = b
        .add(Node::Bool {
            op: BoolOp::Difference,
            a: s,
            b: c,
            blend: 0.0,
        })
        .unwrap();
    let g = b.finish(d).unwrap();
    let opts = IsoOpts::new(g.bounds().expanded(1.0), 0.25);
    let out = extract_isosurface(&g, &opts, &JobCtx::detached()).unwrap();
    let q = quick_stats(&out);
    assert_eq!(
        (q.boundary_edges, q.non_manifold_edges, q.inconsistent_edges),
        (0, 0, 0)
    );
    // Sphere minus a through hole: 4/3 π R³ − (cylinder ∩ sphere) =
    // 4/3 π (R² − r²)^{3/2} (napkin ring).
    let want = 4.0 / 3.0 * std::f64::consts::PI * (100.0f64 - 16.0).powf(1.5);
    let rel = (out.signed_volume() - want).abs() / want;
    assert!(rel < 0.01, "volume {} vs {want}", out.signed_volume());
}

// ── budget ──────────────────────────────────────────────────────────────────────────────

/// Done-when: 1 M point evaluations of R1 < 200 ms on 8+ cores. Asserted only under
/// `AMG_STRICT_TIMING=1` (use `--release`); `benches/graph_eval.rs` measures it too.
#[test]
fn budget_r1_1m_points() {
    let g = csg::r1(1);
    let b = g.bounds();
    let mut rng = Rng(77);
    let pts: Vec<Point3> = (0..1_000_000).map(|_| rng.in_box(&b)).collect();
    let mut out = vec![0.0; pts.len()];
    let mut best = f64::INFINITY;
    for _ in 0..3 {
        let t = Instant::now();
        g.eval_batch(&pts, &mut out);
        best = best.min(t.elapsed().as_secs_f64());
    }
    eprintln!(
        "R1: {} nodes, {} tape ops, {} scalar / {} point registers; 1 M points in {:.1} ms \
         (best of 3, {} threads)",
        g.nodes().len(),
        g.tape().ops().len(),
        g.tape().scalar_registers(),
        g.tape().point_registers(),
        best * 1e3,
        rayon::current_num_threads()
    );
    assert!(out.iter().all(|v| v.is_finite()));
    // The budget is for 8+ cores.
    if strict_timing() && rayon::current_num_threads() >= 8 {
        assert!(best < 0.2, "R1 1 M points took {best} s");
    }
}

/// IMP-11: `SdfGraph::default()` is the empty solid (the `stub:implicit` placeholder).
#[test]
fn default_graph_is_the_empty_solid() {
    let g = SdfGraph::default();
    assert!(g.bounds().is_empty(), "{:?}", g.bounds());
    let mut rng = Rng(11);
    for _ in 0..10_000 {
        let p = Point3::new(
            rng.range(-20.0, 20.0),
            rng.range(-20.0, 20.0),
            rng.range(-20.0, 20.0),
        );
        assert!(g.eval(p) > 0.0, "{p:?}");
    }
    // Shared and stable: equal hash, round trip through `AMGI`.
    assert_eq!(g.hash(), SdfGraph::default().hash());
    let mut bytes = Vec::new();
    g.write_binary(&mut bytes).unwrap();
    assert_eq!(SdfGraph::read_binary(&bytes).unwrap().hash(), g.hash());
}
