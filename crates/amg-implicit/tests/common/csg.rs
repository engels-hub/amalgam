//! Seeded random `SdfGraph` generators: the R1 "csg-100" reference case (S08 Performance
//! targets) and the random graphs of the IMP-01 property tests.

use amg_core::{Point3, Quat, Transform, Vec3};
use amg_implicit::{
    GraphBuilder, Node, NodeId, Primitive, Ramp, RampCurve, Scalar, SdfGraph, Similarity,
};
use amg_mesh::{BoolOp, ShellSide};

use super::Rng;

/// What a random graph may contain.
#[derive(Clone, Copy, Debug)]
pub struct CsgOpts {
    /// Number of primitive leaves.
    pub prims: usize,
    /// Leaves are placed in `[-extent/2, extent/2]³`.
    pub extent: f64,
    /// Smooth booleans (blend > 0) are allowed.
    pub smooth: bool,
    /// Offsets and shells (constant) are allowed.
    pub modifiers: bool,
    /// Field-driven offsets and shells are allowed.
    pub fields: bool,
    /// Cones and half-spaces are allowed (fidget's converter skips cones).
    pub all_prims: bool,
    /// Some leaves are clipped by an extra half-space (needs `all_prims`).
    pub half_spaces: bool,
    /// Non-unit uniform scales are allowed.
    pub scale: bool,
}

impl CsgOpts {
    /// Everything enabled.
    pub fn full(prims: usize, extent: f64) -> Self {
        Self {
            prims,
            extent,
            smooth: true,
            modifiers: true,
            fields: true,
            all_prims: true,
            half_spaces: true,
            scale: true,
        }
    }
}

fn random_prim(rng: &mut Rng, size: f64, all: bool) -> Primitive {
    let kinds = if all { 7 } else { 5 };
    match rng.below(kinds) {
        0 => Primitive::Sphere {
            r: rng.range(0.2, 1.0) * size,
        },
        1 => {
            let half = Vec3::new(
                rng.range(0.2, 1.0) * size,
                rng.range(0.2, 1.0) * size,
                rng.range(0.2, 1.0) * size,
            );
            let corner_r = if rng.f() < 0.5 {
                0.0
            } else {
                rng.range(0.0, 1.0) * half.min_element()
            };
            Primitive::Box { half, corner_r }
        }
        2 => Primitive::Cylinder {
            r: rng.range(0.2, 1.0) * size,
            half_h: rng.range(0.2, 1.0) * size,
        },
        3 => {
            let a = Point3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ) * size;
            let b = if rng.f() < 0.1 {
                a
            } else {
                Point3::new(
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                    rng.range(-1.0, 1.0),
                ) * size
            };
            Primitive::Capsule {
                a,
                b,
                r: rng.range(0.1, 0.5) * size,
            }
        }
        4 => Primitive::Torus {
            major: rng.range(0.0, 1.0) * size,
            minor: rng.range(0.1, 0.5) * size,
        },
        5 => {
            let (r0, r1) = match rng.below(3) {
                0 => (0.0, rng.range(0.2, 1.0) * size),
                1 => (rng.range(0.2, 1.0) * size, 0.0),
                _ => (rng.range(0.2, 1.0) * size, rng.range(0.2, 1.0) * size),
            };
            Primitive::Cone {
                r0,
                r1,
                h: rng.range(0.3, 2.0) * size,
            }
        }
        _ => {
            // Only valid inside an intersection with a bounded shape (see `leaf`).
            Primitive::HalfSpace {
                normal: unit(rng),
                offset: rng.range(-0.5, 0.5) * size,
            }
        }
    }
}

fn unit(rng: &mut Rng) -> Vec3 {
    loop {
        let v = Vec3::new(
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
        );
        let l = v.length();
        if l > 0.1 && l <= 1.0 {
            return v / l;
        }
    }
}

fn placement(rng: &mut Rng, extent: f64, scale: bool) -> Similarity {
    let q = Quat::from_axis_angle(unit(rng), rng.range(0.0, std::f64::consts::TAU));
    let t = Vec3::new(
        rng.range(-0.5, 0.5),
        rng.range(-0.5, 0.5),
        rng.range(-0.5, 0.5),
    ) * extent;
    Similarity {
        rigid: Transform::from_rotation_translation(q, t),
        scale: if scale && rng.f() < 0.5 {
            rng.range(0.5, 2.0)
        } else {
            1.0
        },
    }
}

#[allow(
    clippy::expect_used,
    reason = "generated values are valid by construction"
)]
fn add(b: &mut GraphBuilder, n: Node) -> NodeId {
    b.add(n).expect("valid generated node")
}

/// A placed leaf: a primitive, or a half-space clipping a bounded primitive.
fn leaf(b: &mut GraphBuilder, rng: &mut Rng, o: &CsgOpts) -> NodeId {
    let size = o.extent * 0.08;
    let mut p = random_prim(rng, size, o.all_prims);
    while matches!(p, Primitive::HalfSpace { .. }) {
        p = random_prim(rng, size, o.all_prims);
    }
    let mut id = add(b, Node::Prim(p));
    if o.all_prims && o.half_spaces && rng.f() < 0.1 {
        let h = add(
            b,
            Node::Prim(Primitive::HalfSpace {
                normal: unit(rng),
                offset: rng.range(-0.5, 0.5) * size,
            }),
        );
        id = add(
            b,
            Node::Bool {
                op: BoolOp::Intersection,
                a: id,
                b: h,
                blend: 0.0,
            },
        );
    }
    let xf = placement(rng, o.extent, o.scale);
    add(b, Node::Xform { child: id, xf })
}

fn scalar(b: &mut GraphBuilder, rng: &mut Rng, o: &CsgOpts, lo: f64, hi: f64) -> Scalar {
    if o.fields && rng.f() < 0.5 {
        // A field from a separate placed primitive (its signed distance), ramped.
        let f = leaf(b, rng, o);
        let span = o.extent * 0.2;
        Scalar::Field {
            field: f,
            ramp: Ramp {
                input: [rng.range(-span, 0.0), rng.range(0.1, span)],
                output: [rng.range(lo, hi), rng.range(lo, hi)],
                curve: if rng.f() < 0.5 {
                    RampCurve::Linear
                } else {
                    RampCurve::Smoothstep
                },
            },
        }
    } else {
        Scalar::Const(rng.range(lo, hi))
    }
}

/// Adds a random graph to `b` and returns its root.
pub fn build(b: &mut GraphBuilder, seed: u64, o: &CsgOpts) -> NodeId {
    let mut rng = Rng(seed);
    let mut pool: Vec<NodeId> = (0..o.prims.max(1)).map(|_| leaf(b, &mut rng, o)).collect();
    let size = o.extent * 0.08;
    while pool.len() > 1 {
        let i = rng.below(pool.len());
        let a = pool.swap_remove(i);
        let j = rng.below(pool.len());
        let c = pool.swap_remove(j);
        let op = match rng.below(10) {
            0..=5 => BoolOp::Union,
            6..=7 => BoolOp::Difference,
            _ => BoolOp::Intersection,
        };
        let blend = if o.smooth && rng.f() < 0.5 {
            rng.range(0.05, 0.5) * size
        } else {
            0.0
        };
        let mut n = add(b, Node::Bool { op, a, b: c, blend });
        if o.modifiers && rng.f() < 0.15 {
            n = if rng.f() < 0.5 {
                let distance = scalar(b, &mut rng, o, -0.2 * size, 0.3 * size);
                add(b, Node::Offset { child: n, distance })
            } else {
                let thickness = scalar(b, &mut rng, o, 0.05 * size, 0.4 * size);
                let side = match rng.below(3) {
                    0 => ShellSide::Inside,
                    1 => ShellSide::Outside,
                    _ => ShellSide::Both,
                };
                add(
                    b,
                    Node::Shell {
                        child: n,
                        thickness,
                        side,
                    },
                )
            };
        }
        if o.scale && rng.f() < 0.1 {
            let xf = placement(&mut rng, o.extent * 0.1, true);
            n = add(b, Node::Xform { child: n, xf });
        }
        pool.push(n);
    }
    pool[0]
}

/// A finished random graph.
#[allow(
    clippy::expect_used,
    reason = "generated graphs are bounded by construction"
)]
pub fn graph(seed: u64, o: &CsgOpts) -> SdfGraph {
    let mut b = GraphBuilder::new();
    let root = build(&mut b, seed, o);
    b.finish(root).expect("bounded generated graph")
}

/// R1 "csg-100": seeded random CSG of 100 primitives (sharp and smooth booleans) in a 100 mm
/// box (S08 Performance targets).
pub fn r1(seed: u64) -> SdfGraph {
    graph(
        seed,
        &CsgOpts {
            prims: 100,
            extent: 100.0,
            smooth: true,
            modifiers: false,
            fields: false,
            all_prims: true,
            half_spaces: false,
            scale: false,
        },
    )
}

/// IMP-02 stress case next to R1: 100 primitives in a 100 mm box joined by unions only (half
/// of them smooth), so the surface is far larger than R1's (whose differences and
/// intersections leave little solid).
#[allow(
    clippy::expect_used,
    reason = "generated graphs are bounded by construction"
)]
pub fn union_100(seed: u64) -> SdfGraph {
    let o = CsgOpts {
        prims: 100,
        extent: 100.0,
        smooth: true,
        modifiers: false,
        fields: false,
        all_prims: true,
        half_spaces: false,
        scale: false,
    };
    let mut rng = Rng(seed);
    let mut b = GraphBuilder::new();
    let mut acc = leaf(&mut b, &mut rng, &o);
    for _ in 1..o.prims {
        let n = leaf(&mut b, &mut rng, &o);
        let blend = if rng.f() < 0.5 {
            rng.range(0.4, 4.0)
        } else {
            0.0
        };
        acc = add(
            &mut b,
            Node::Bool {
                op: BoolOp::Union,
                a: acc,
                b: n,
                blend,
            },
        );
    }
    b.finish(acc).expect("bounded generated graph")
}
