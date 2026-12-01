//! Converts closed-form `SdfGraph`s to fidget `Tree`s (feature `fidget-bench`, dev only).
//!
//! Every node becomes a tree in the node's own coordinates; an `Xform` remaps its child's
//! axes (world → local) and multiplies by the scale. Cones (branching formula) and mesh SDFs
//! have no conversion.

use amg_implicit::SdfGraph;
use amg_implicit::graph::{Node, Primitive, Ramp, RampCurve, Scalar};
use amg_mesh::{BoolOp, ShellSide};
use fidget::context::Tree;

fn c(v: f64) -> Tree {
    Tree::constant(v as f32)
}

fn len2(a: Tree, b: Tree) -> Tree {
    (a.square() + b.square()).sqrt()
}

fn len3(a: Tree, b: Tree, z: Tree) -> Tree {
    (a.square() + b.square() + z.square()).sqrt()
}

fn clamp01(t: Tree) -> Tree {
    t.max(c(0.0)).min(c(1.0))
}

fn smin(a: Tree, b: Tree, k: f64) -> Tree {
    let h = (c(k) - (a.clone() - b.clone()).abs()).max(c(0.0)) / c(k);
    a.min(b) - h.square() * c(0.25 * k)
}

fn prim(p: &Primitive) -> Option<Tree> {
    let (x, y, z) = Tree::axes();
    Some(match p {
        Primitive::Sphere { r } => len3(x, y, z) - c(*r),
        Primitive::Box { half, corner_r } => {
            let q = [
                x.abs() - c(half.x - corner_r),
                y.abs() - c(half.y - corner_r),
                z.abs() - c(half.z - corner_r),
            ];
            let outside = len3(q[0].max(c(0.0)), q[1].max(c(0.0)), q[2].max(c(0.0)));
            let inside = q[0].max(q[1].max(q[2].clone())).min(c(0.0));
            outside + inside - c(*corner_r)
        }
        Primitive::Cylinder { r, half_h } => {
            let dx = len2(x, y) - c(*r);
            let dy = z.abs() - c(*half_h);
            dx.max(dy.clone()).min(c(0.0)) + len2(dx.max(c(0.0)), dy.max(c(0.0)))
        }
        Primitive::Capsule { a, b, r } => {
            let pa = [x - c(a.x), y - c(a.y), z - c(a.z)];
            let ba = *b - *a;
            let bb = ba.length_squared();
            let h = if bb > 0.0 {
                clamp01(
                    (pa[0].clone() * c(ba.x) + pa[1].clone() * c(ba.y) + pa[2].clone() * c(ba.z))
                        / c(bb),
                )
            } else {
                c(0.0)
            };
            len3(
                pa[0].clone() - c(ba.x) * h.clone(),
                pa[1].clone() - c(ba.y) * h.clone(),
                pa[2].clone() - c(ba.z) * h,
            ) - c(*r)
        }
        Primitive::Torus { major, minor } => len2(len2(x, y) - c(*major), z) - c(*minor),
        Primitive::HalfSpace { normal, offset } => {
            x * c(normal.x) + y * c(normal.y) + z * c(normal.z) - c(*offset)
        }
        Primitive::Cone { .. } => return None,
    })
}

fn ramp(t: Tree, r: &Ramp) -> Tree {
    let u = clamp01((t - c(r.input[0])) / c(r.input[1] - r.input[0]));
    let u = match r.curve {
        RampCurve::Linear => u,
        RampCurve::Smoothstep => u.square() * (c(3.0) - u.clone() * c(2.0)),
    };
    c(r.output[0]) + u * c(r.output[1] - r.output[0])
}

/// The graph as a fidget tree, or `None` if it has a node without a closed form here.
pub fn to_tree(g: &SdfGraph) -> Option<Tree> {
    let mut t: Vec<Tree> = Vec::with_capacity(g.nodes().len());
    for n in g.nodes() {
        let scalar = |t: &[Tree], s: &Scalar| match s {
            Scalar::Const(v) => c(*v),
            Scalar::Field { field, ramp: r } => ramp(t[field.0 as usize].clone(), r),
        };
        let tree = match n {
            Node::Prim(p) => prim(p)?,
            Node::Xform { child, xf } => {
                let inv = xf.rigid.inverse();
                let s = 1.0 / xf.scale;
                let m = inv.matrix3 * s;
                let tr = inv.translation * s;
                let (x, y, z) = Tree::axes();
                let row = |i: usize| {
                    x.clone() * c(m.x_axis[i])
                        + y.clone() * c(m.y_axis[i])
                        + z.clone() * c(m.z_axis[i])
                        + c(tr[i])
                };
                t[child.0 as usize].remap_xyz(row(0), row(1), row(2)) * c(xf.scale)
            }
            Node::Bool { op, a, b, blend } => {
                let (a, b) = (t[a.0 as usize].clone(), t[b.0 as usize].clone());
                let b = if *op == BoolOp::Difference { -b } else { b };
                match (op, *blend > 0.0) {
                    (BoolOp::Union, false) => a.min(b),
                    (BoolOp::Union, true) => smin(a, b, *blend),
                    (_, false) => a.max(b),
                    (_, true) => -smin(-a, -b, *blend),
                }
            }
            Node::Offset { child, distance } => t[child.0 as usize].clone() - scalar(&t, distance),
            Node::Shell {
                child,
                thickness,
                side,
            } => {
                let d = t[child.0 as usize].clone();
                let th = scalar(&t, thickness);
                let k = match side {
                    ShellSide::Inside => 0.5,
                    ShellSide::Outside => -0.5,
                    ShellSide::Both => 0.0,
                };
                (d + th.clone() * c(k)).abs() - th * c(0.5)
            }
            _ => return None,
        };
        t.push(tree);
    }
    t.pop()
}
