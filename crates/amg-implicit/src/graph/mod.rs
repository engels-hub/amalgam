//! `SdfGraph`: the evaluated implicit body (IMP-01).
//!
//! A [`GraphBuilder`] collects [`Node`]s in an arena; a node refers only to earlier nodes, so
//! the graph is a DAG by construction. [`GraphBuilder::finish`] validates the graph, computes
//! its conservative bounds and Lipschitz bound, lowers it to a register [`Tape`] and hashes its
//! canonical encoding. The finished [`SdfGraph`] is immutable, cheap to clone and
//! `Send + Sync`.
//!
//! Design note `docs/notes/implicit-modeling.md` §1–§3.
//!
//! # Semantics
//! - Values are signed distances (or distance bounds) in mm, negative inside.
//! - [`Node::Xform`] places its child: `world = rigid(scale · local)`, and the value is
//!   `scale · child(local)`.
//! - Booleans are `min` / `max` (difference `max(a, −b)`); a positive `blend` makes them the
//!   quadratic polynomial smooth minimum / maximum with that radius.
//! - [`Scalar::Field`] values are evaluated at the same point (and in the same frame) as the
//!   node that uses them.

mod codec;
mod prim;
pub(crate) mod real;
mod tape;

use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_mesh::iso::ScalarField;
use amg_mesh::{BoolOp, ShellSide};

use crate::field::FieldNode;
use crate::grid::SampledGrid;
use crate::interval::Interval;
use crate::lattice::conformal::{self, UvwMap};
use crate::lattice::{BeamGraph, LatticeKind, LatticeNode, Skin, SolidRegion, TpmsMode, UnitCell};
use crate::sdf::MeshSdf;
use crate::{ImplicitError, ImplicitResult};

pub use tape::{OpCode, Tape, TapeOp};

/// Index of a node in a graph's arena.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(pub u32);

/// blake3 of the canonical encoding (payloads by content hash).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct GraphHash(pub [u8; 32]);

impl GraphHash {
    /// Lower-case hex string.
    pub fn to_hex(&self) -> String {
        self.0.iter().map(|b| format!("{b:02x}")).collect()
    }
}

/// Value that is constant or driven by a field node (IMP-16).
#[derive(Clone, Debug, PartialEq)]
pub enum Scalar {
    /// A constant, mm.
    Const(f64),
    /// `ramp(field(p))`, with the field node evaluated at the same point as the user.
    Field {
        /// The node whose value drives the scalar.
        field: NodeId,
        /// Maps field values to mm (output clamped).
        ramp: Ramp,
    },
}

impl Scalar {
    /// The range of values the scalar can take: the constant, or the ramp's output range
    /// (IMP-16; e.g. for a minimum-feature check of a graded thickness).
    pub fn range(&self) -> Interval {
        match self {
            Scalar::Const(v) => Interval::point(*v),
            Scalar::Field { ramp, .. } => ramp.output_range(),
        }
    }
}

/// Maps `input[0] → output[0]` and `input[1] → output[1]`; the output is clamped to the
/// output range.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ramp {
    /// Field values at the two ends (must differ).
    pub input: [f64; 2],
    /// Output values at the two ends.
    pub output: [f64; 2],
    /// Interpolation curve.
    pub curve: RampCurve,
}

/// Interpolation curve of a [`Ramp`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum RampCurve {
    /// Straight line.
    Linear,
    /// `3u² − 2u³`.
    Smoothstep,
}

impl Ramp {
    /// The range of values the ramp can produce.
    pub fn output_range(&self) -> Interval {
        Interval::new(
            self.output[0].min(self.output[1]),
            self.output[0].max(self.output[1]),
        )
    }

    /// Upper bound on the ramp's slope.
    pub fn lipschitz(&self) -> f64 {
        let s = (self.output[1] - self.output[0]).abs() / (self.input[1] - self.input[0]).abs();
        match self.curve {
            RampCurve::Linear => s,
            RampCurve::Smoothstep => 1.5 * s,
        }
    }

    /// The ramp applied to a field value.
    pub fn apply(&self, x: f64) -> f64 {
        prim::ramp(&self.params(), x)
    }

    fn params(&self) -> [f64; 5] {
        [
            self.input[0],
            self.input[1],
            self.output[0],
            self.output[1],
            match self.curve {
                RampCurve::Linear => 0.0,
                RampCurve::Smoothstep => 1.0,
            },
        ]
    }
}

/// Primitive shapes with exact signed distance functions (1-Lipschitz).
#[derive(Clone, Debug, PartialEq)]
pub enum Primitive {
    /// Sphere at the origin.
    Sphere {
        /// Radius, > 0.
        r: f64,
    },
    /// Box `[-half, half]` with edges and corners rounded by `corner_r`.
    Box {
        /// Half extents, each > 0.
        half: Vec3,
        /// Rounding radius, `0 ≤ corner_r ≤ min(half)`.
        corner_r: f64,
    },
    /// Capped cylinder on the Z axis, centred at the origin.
    Cylinder {
        /// Radius, > 0.
        r: f64,
        /// Half height, > 0.
        half_h: f64,
    },
    /// Segment `a–b` swept by a ball of radius `r`.
    Capsule {
        /// First end.
        a: Point3,
        /// Second end.
        b: Point3,
        /// Radius, > 0.
        r: f64,
    },
    /// Capped cone on the Z axis: radius `r0` at z = 0, `r1` at z = h.
    Cone {
        /// Base radius, ≥ 0.
        r0: f64,
        /// Top radius, ≥ 0 (not both zero).
        r1: f64,
        /// Height, > 0.
        h: f64,
    },
    /// Torus in the XY plane, centred at the origin.
    Torus {
        /// Distance from the centre to the tube centre, ≥ 0.
        major: f64,
        /// Tube radius, > 0.
        minor: f64,
    },
    /// `n·p − offset ≤ 0`. Unbounded. The normal is normalised by [`GraphBuilder::add`].
    HalfSpace {
        /// Outward normal (non-zero).
        normal: Vec3,
        /// Offset along the normal, mm.
        offset: f64,
    },
}

/// Rigid motion plus uniform scale (anything else is refused): `world = rigid(scale · local)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Similarity {
    /// Rotation (or reflection) plus translation. A uniform scale in its matrix is moved
    /// into `scale` by [`GraphBuilder::add`].
    pub rigid: Transform,
    /// Uniform scale, > 0.
    pub scale: f64,
}

impl Similarity {
    /// Pure translation.
    pub fn translation(t: Vec3) -> Similarity {
        Similarity {
            rigid: Transform::from_translation(t),
            scale: 1.0,
        }
    }

    /// `world = rigid(scale · local)`.
    pub fn transform_point(&self, p: Point3) -> Point3 {
        self.rigid.transform_point3(p * self.scale)
    }
}

/// A node of the graph. Children must be added before their parents.
///
/// Field nodes are added by IMP-16, hence `non_exhaustive`.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub enum Node {
    /// A primitive in its local frame.
    Prim(Primitive),
    /// A placed child.
    Xform {
        /// The placed node.
        child: NodeId,
        /// Its placement.
        xf: Similarity,
    },
    /// Boolean of two nodes.
    Bool {
        /// Union, difference (`a − b`) or intersection.
        op: BoolOp,
        /// First operand.
        a: NodeId,
        /// Second operand.
        b: NodeId,
        /// 0 = sharp; otherwise the smooth-min radius, mm.
        blend: f64,
    },
    /// `d − distance` (positive grows the solid).
    Offset {
        /// The offset node.
        child: NodeId,
        /// Offset distance, mm.
        distance: Scalar,
    },
    /// A wall of `thickness` along the child's surface: inside `|d + t/2| − t/2`, outside
    /// `|d − t/2| − t/2`, both `|d| − t/2`.
    Shell {
        /// The shelled node.
        child: NodeId,
        /// Wall thickness, mm, > 0 everywhere.
        thickness: Scalar,
        /// Which side of the surface the wall is on.
        side: ShellSide,
    },
    /// A mesh SDF (IMP-03), CPU only. Its Lipschitz bound is 1 on closed meshes; on open
    /// meshes the sign can jump away from the surface (winding number passing 0.5), where no
    /// finite bound holds. Interval evaluation stays conservative in both cases.
    MeshSdf(Arc<MeshSdf>),
    /// An unbounded lattice (IMP-06; see [`crate::lattice`]). CPU only.
    Lattice(LatticeNode),
    /// A lattice inside a body, with an optional skin and solid regions (IMP-06; design
    /// note §7.4). With `s` the body and `L` the lattice: infill `max(L, s)`; skin
    /// `max(s, −(s + t))`, cut back where the closest body face is open
    /// (`max(skin, d_closed − d_open)`, distances to the closed and open faces); each solid
    /// region `max(d_faces − distance, s)`; the value is the minimum of these. Face groups
    /// need `body` to be a [`Node::MeshSdf`] node. Bounded by the body.
    InBody {
        /// The lattice (any node; usually a [`Node::Lattice`]).
        lattice: NodeId,
        /// The body (negative inside).
        body: NodeId,
        /// Inward skin along the body surface.
        skin: Option<Skin>,
        /// Solid near chosen faces.
        solid_regions: Vec<SolidRegion>,
    },
    /// A sampled grid (IMP-12; see [`crate::grid`]): trilinear f16 samples, on the CPU and the
    /// GPU. A [`GridKind::Distance`](crate::GridKind::Distance) grid is bounded (its value grows
    /// away from its box); a scalar grid is unbounded as a solid. Lipschitz bound from the data.
    Grid(Arc<SampledGrid>),
    /// A field (IMP-16; see [`crate::field`]): a scalar function of the point that drives a
    /// [`Scalar::Field`]. Not a distance and unbounded as a solid: a graph rooted at a field is
    /// finished with [`GraphBuilder::finish_field`]. Expression and image fields run on the CPU
    /// only.
    Field(FieldNode),
}

impl Node {
    /// The nodes this node reads (operands, then field drivers).
    pub fn children(&self) -> Vec<NodeId> {
        let field = |s: &Scalar| match s {
            Scalar::Const(_) => None,
            Scalar::Field { field, .. } => Some(*field),
        };
        match self {
            Node::Prim(_) | Node::MeshSdf(_) | Node::Grid(_) => Vec::new(),
            Node::Field(f) => match f {
                FieldNode::Distance { sdf } => vec![*sdf],
                _ => Vec::new(),
            },
            Node::Xform { child, .. } => vec![*child],
            Node::Bool { a, b, .. } => vec![*a, *b],
            Node::Offset { child, distance } => {
                std::iter::once(*child).chain(field(distance)).collect()
            }
            Node::Shell {
                child, thickness, ..
            } => std::iter::once(*child).chain(field(thickness)).collect(),
            Node::Lattice(l) => field(&l.thickness).into_iter().collect(),
            Node::InBody {
                lattice,
                body,
                skin,
                ..
            } => [*lattice, *body]
                .into_iter()
                .chain(skin.as_ref().and_then(|s| field(&s.thickness)))
                .collect(),
        }
    }

    /// The same node with its node references mapped by `re`.
    fn remap(self, re: impl Fn(NodeId) -> NodeId) -> Node {
        let re_s = |s: Scalar| match s {
            Scalar::Const(v) => Scalar::Const(v),
            Scalar::Field { field, ramp } => Scalar::Field {
                field: re(field),
                ramp,
            },
        };
        match self {
            Node::Prim(_) | Node::MeshSdf(_) | Node::Grid(_) => self,
            Node::Field(FieldNode::Distance { sdf }) => {
                Node::Field(FieldNode::Distance { sdf: re(sdf) })
            }
            Node::Field(_) => self,
            Node::Xform { child, xf } => Node::Xform {
                child: re(child),
                xf,
            },
            Node::Bool { op, a, b, blend } => Node::Bool {
                op,
                a: re(a),
                b: re(b),
                blend,
            },
            Node::Offset { child, distance } => Node::Offset {
                child: re(child),
                distance: re_s(distance),
            },
            Node::Shell {
                child,
                thickness,
                side,
            } => Node::Shell {
                child: re(child),
                thickness: re_s(thickness),
                side,
            },
            Node::Lattice(mut l) => {
                l.thickness = re_s(l.thickness);
                Node::Lattice(l)
            }
            Node::InBody {
                lattice,
                body,
                skin,
                solid_regions,
            } => Node::InBody {
                lattice: re(lattice),
                body: re(body),
                skin: skin.map(|s| Skin {
                    thickness: re_s(s.thickness),
                    open_groups: s.open_groups,
                }),
                solid_regions,
            },
        }
    }
}

/// Collects nodes, then [`finish`](GraphBuilder::finish)es them into an [`SdfGraph`].
#[derive(Debug, Default)]
pub struct GraphBuilder {
    nodes: Vec<Node>,
    lipschitz: Vec<f64>,
}

impl GraphBuilder {
    /// An empty builder.
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of nodes added so far.
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    /// True if no node was added.
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Adds a node; its children must already exist. Values are validated and normalised
    /// (`-0.0 → +0.0`, half-space normals to unit length, a uniform scale inside
    /// `Similarity::rigid` moved to `scale`).
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a missing child or an invalid value,
    /// [`ImplicitError::NonUniformScale`] for a transform that is not a similarity.
    pub fn add(&mut self, node: Node) -> ImplicitResult<NodeId> {
        let node = self.validate(node)?;
        let l = self.node_lipschitz(&node);
        if self.nodes.len() >= u32::MAX as usize {
            return Err(invalid("node", "too many nodes"));
        }
        self.nodes.push(node);
        self.lipschitz.push(l);
        Ok(NodeId(self.nodes.len() as u32 - 1))
    }

    /// Imports another graph's nodes (payloads stay shared); returns its root here.
    pub fn import(&mut self, g: &SdfGraph) -> NodeId {
        let base = self.nodes.len() as u32;
        let re = |n: NodeId| NodeId(n.0 + base);
        for n in g.nodes() {
            let n = n.clone().remap(re);
            let l = self.node_lipschitz(&n);
            self.nodes.push(n);
            self.lipschitz.push(l);
        }
        re(g.root())
    }

    /// Finishes the graph at `root`: drops nodes `root` does not reach (keeping the order of
    /// the rest, so `root` becomes the last node), computes bounds and the Lipschitz bound,
    /// lowers the tape and hashes the canonical encoding.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for an unknown root, [`ImplicitError::Unbounded`] when
    /// the region `d ≤ 0` has no finite bounding box (lattices and half-spaces must be
    /// intersected with a bounded shape), [`ImplicitError::TapeTooLarge`].
    pub fn finish(self, root: NodeId) -> ImplicitResult<SdfGraph> {
        self.finish_impl(root, true)
    }

    /// [`finish`](Self::finish) for a field graph (IMP-16): the region `d ≤ 0` may be
    /// unbounded (a [`Node::Field`] root, a lattice alone). The result evaluates like any graph
    /// ([`SdfGraph::eval`], [`ScalarField`]), for example to read a field at beam nodes
    /// ([`crate::BeamGraph::graded`]) or to bake it ([`crate::SampledGrid::bake`]), but it is not
    /// a body: its [`bounds`](SdfGraph::bounds) may be infinite.
    ///
    /// # Errors
    /// As [`finish`](Self::finish), without [`ImplicitError::Unbounded`].
    pub fn finish_field(self, root: NodeId) -> ImplicitResult<SdfGraph> {
        self.finish_impl(root, false)
    }

    fn finish_impl(self, root: NodeId, bounded: bool) -> ImplicitResult<SdfGraph> {
        if root.0 as usize >= self.nodes.len() {
            return Err(invalid("root", format!("node {} does not exist", root.0)));
        }
        // Reachability: the arena is topologically ordered, so one backward sweep suffices.
        let n = root.0 as usize + 1;
        let mut reach = vec![false; n];
        reach[root.0 as usize] = true;
        for i in (0..n).rev() {
            if reach[i] {
                for c in self.nodes[i].children() {
                    reach[c.0 as usize] = true;
                }
            }
        }
        let mut new_id = vec![u32::MAX; n];
        let mut b = GraphBuilder::new();
        for (i, node) in self.nodes.into_iter().take(n).enumerate() {
            if !reach[i] {
                continue;
            }
            let node = node.remap(|id: NodeId| NodeId(new_id[id.0 as usize]));
            new_id[i] = b.nodes.len() as u32;
            b.lipschitz.push(self.lipschitz[i]);
            b.nodes.push(node);
        }
        let root = NodeId(b.nodes.len() as u32 - 1);
        let nodes = b.nodes;
        let lipschitz = b.lipschitz[root.0 as usize].max(1.0);

        let bounds = level_bounds(&nodes, root, 0.0);
        if bounded && !bounds.is_empty() && !(bounds.min.is_finite() && bounds.max.is_finite()) {
            return Err(ImplicitError::Unbounded);
        }
        let tape = tape::lower(&nodes, root)?;
        let hash =
            GraphHash(*blake3::hash(&codec::encode(&nodes, root, codec::Mode::Hash)?).as_bytes());
        Ok(SdfGraph {
            inner: Arc::new(Inner {
                nodes,
                root,
                bounds,
                lipschitz,
                hash,
                tape,
            }),
        })
    }

    fn get(&self, id: NodeId, field: &'static str) -> ImplicitResult<()> {
        if (id.0 as usize) < self.nodes.len() {
            Ok(())
        } else {
            Err(invalid(field, format!("node {} does not exist yet", id.0)))
        }
    }

    fn scalar(&self, s: Scalar, field: &'static str) -> ImplicitResult<Scalar> {
        match s {
            Scalar::Const(v) => Ok(Scalar::Const(finite(v, field)?)),
            Scalar::Field { field: f, ramp } => {
                self.get(f, field)?;
                let input = [finite(ramp.input[0], field)?, finite(ramp.input[1], field)?];
                let output = [
                    finite(ramp.output[0], field)?,
                    finite(ramp.output[1], field)?,
                ];
                if input[1] - input[0] == 0.0 {
                    return Err(invalid(field, "ramp input range is empty"));
                }
                let l = self.lipschitz[f.0 as usize];
                if !l.is_finite() {
                    return Err(invalid(field, "field has no finite Lipschitz bound"));
                }
                Ok(Scalar::Field {
                    field: f,
                    ramp: Ramp {
                        input,
                        output,
                        curve: ramp.curve,
                    },
                })
            }
        }
    }

    fn validate(&self, node: Node) -> ImplicitResult<Node> {
        Ok(match node {
            Node::Prim(p) => Node::Prim(validate_prim(p)?),
            Node::Xform { child, xf } => {
                self.get(child, "child")?;
                Node::Xform {
                    child,
                    xf: validate_similarity(xf)?,
                }
            }
            Node::Bool { op, a, b, blend } => {
                self.get(a, "a")?;
                self.get(b, "b")?;
                let blend = finite(blend, "blend")?;
                if blend < 0.0 {
                    return Err(invalid("blend", "must be ≥ 0"));
                }
                Node::Bool { op, a, b, blend }
            }
            Node::Offset { child, distance } => {
                self.get(child, "child")?;
                Node::Offset {
                    child,
                    distance: self.scalar(distance, "distance")?,
                }
            }
            Node::Shell {
                child,
                thickness,
                side,
            } => {
                self.get(child, "child")?;
                let thickness = self.scalar(thickness, "thickness")?;
                if scalar_range(&thickness).lo <= 0.0 {
                    return Err(invalid("thickness", "must be > 0 everywhere"));
                }
                Node::Shell {
                    child,
                    thickness,
                    side,
                }
            }
            Node::MeshSdf(m) => {
                if m.spatial().mesh().face_count() == 0 {
                    return Err(invalid("mesh", "mesh is empty"));
                }
                Node::MeshSdf(m)
            }
            Node::Grid(g) => Node::Grid(g),
            Node::Field(f) => Node::Field(self.validate_field(f)?),
            Node::Lattice(l) => Node::Lattice(validate_lattice_node(l, Some(self))?),
            Node::InBody {
                lattice,
                body,
                skin,
                solid_regions,
            } => {
                self.get(lattice, "lattice")?;
                self.get(body, "body")?;
                let mesh = match &self.nodes[body.0 as usize] {
                    Node::MeshSdf(m) => Some(m.clone()),
                    _ => None,
                };
                let groups = |gs: Vec<amg_mesh::FaceGroupId>,
                              field: &'static str|
                 -> ImplicitResult<Vec<amg_mesh::FaceGroupId>> {
                    let mut gs = gs;
                    gs.sort_unstable();
                    gs.dedup();
                    if gs.is_empty() {
                        return Ok(gs);
                    }
                    let Some(m) = &mesh else {
                        return Err(invalid(field, "face groups need a mesh SDF body node"));
                    };
                    let per_face = &m.spatial().mesh().groups.per_face();
                    for g in &gs {
                        if !per_face.contains(g) {
                            return Err(invalid(
                                field,
                                format!("face group {} has no faces in the body", g.0),
                            ));
                        }
                    }
                    Ok(gs)
                };
                let skin = match skin {
                    None => None,
                    Some(s) => {
                        let thickness = self.scalar(s.thickness, "skin")?;
                        if scalar_range(&thickness).lo <= 0.0 {
                            return Err(invalid("skin", "thickness must be > 0 everywhere"));
                        }
                        Some(Skin {
                            thickness,
                            open_groups: groups(s.open_groups, "open_groups")?,
                        })
                    }
                };
                let mut regions = Vec::with_capacity(solid_regions.len());
                for r in solid_regions {
                    let gs = groups(r.groups, "solid_regions")?;
                    if gs.is_empty() {
                        return Err(invalid("solid_regions", "a region needs face groups"));
                    }
                    regions.push(SolidRegion {
                        groups: gs,
                        distance: positive(r.distance, "solid_regions")?,
                    });
                }
                Node::InBody {
                    lattice,
                    body,
                    skin,
                    solid_regions: regions,
                }
            }
        })
    }

    fn validate_field(&self, f: FieldNode) -> ImplicitResult<FieldNode> {
        Ok(match f {
            FieldNode::Distance { sdf } => {
                self.get(sdf, "sdf")?;
                FieldNode::Distance { sdf }
            }
            FieldNode::Expr(e) => {
                if !e.lipschitz().is_finite() {
                    return Err(invalid(
                        "expr",
                        format!(
                            "`{e}` has no provable Lipschitz bound on its domain (unbounded slope,                              e.g. a product of coordinates without a domain box, or `sqrt` / `/`                              / `tan` near a singularity); give it a bounded domain or use                              hypot(x, y) for √(x² + y²)"
                        ),
                    ));
                }
                FieldNode::Expr(e)
            }
            FieldNode::Image {
                image,
                plane_to_world,
                size,
            } => {
                image.validate()?;
                let size = [positive(size[0], "size")?, positive(size[1], "size")?];
                let xf = validate_similarity(Similarity {
                    rigid: plane_to_world,
                    scale: 1.0,
                })?;
                if (xf.scale - 1.0).abs() > 1e-9 {
                    return Err(invalid(
                        "plane_to_world",
                        "the image plane must be placed rigidly (no scale)",
                    ));
                }
                FieldNode::Image {
                    image,
                    plane_to_world: xf.rigid,
                    size,
                }
            }
            FieldNode::Grid(g) => FieldNode::Grid(g),
        })
    }

    fn scalar_lipschitz(&self, s: &Scalar) -> f64 {
        match s {
            Scalar::Const(_) => 0.0,
            Scalar::Field { field, ramp } => self.lipschitz[field.0 as usize] * ramp.lipschitz(),
        }
    }

    /// Lipschitz bound of a validated node (§3.2).
    fn node_lipschitz(&self, n: &Node) -> f64 {
        let l = |id: &NodeId| self.lipschitz[id.0 as usize];
        match n {
            Node::Prim(_) | Node::MeshSdf(_) => 1.0,
            Node::Grid(g) => g.lipschitz(),
            Node::Field(f) => match f {
                // |d| is as Lipschitz as d.
                FieldNode::Distance { sdf } => l(sdf),
                FieldNode::Expr(e) => e.lipschitz(),
                FieldNode::Image { image, size, .. } => crate::field::image_lipschitz(image, *size),
                FieldNode::Grid(g) => g.lipschitz(),
            },
            Node::Xform { child, .. } => l(child),
            // Smooth min/max: partial derivatives in [0, 1] summing to 1.
            Node::Bool { a, b, .. } => l(a).max(l(b)),
            Node::Offset { child, distance } => l(child) + self.scalar_lipschitz(distance),
            Node::Shell {
                child, thickness, ..
            } => l(child) + self.scalar_lipschitz(thickness),
            Node::Lattice(lat) => {
                let ls = self.scalar_lipschitz(&lat.thickness);
                match &lat.kind {
                    LatticeKind::Tpms { kind, mode } => {
                        let raw = match &lat.map {
                            Some(m) => conformal::tpms_lipschitz(*kind, &**m),
                            None => crate::lattice::tpms::params(*kind, lat.cell.to_array())[6],
                        };
                        let v = raw
                            + if *mode == TpmsMode::Sheet {
                                0.5 * ls
                            } else {
                                ls
                            };
                        match &lat.map {
                            // max(lattice, slope · excess): excess is Lipschitz too.
                            Some(m) => v.max(
                                conformal::empty_slope(&**m, scalar_abs_max(&lat.thickness))
                                    * m.excess_lipschitz(),
                            ),
                            None => v,
                        }
                    }
                    LatticeKind::Strut(_) => 1.0 + 0.5 * ls,
                    LatticeKind::Beams(_) => 1.0,
                }
            }
            Node::InBody {
                lattice,
                body,
                skin,
                solid_regions,
            } => {
                let s = l(body);
                let mut v = l(lattice).max(s);
                if let Some(sk) = skin {
                    v = v.max(s + self.scalar_lipschitz(&sk.thickness));
                    if !sk.open_groups.is_empty() {
                        // d_closed − d_open: two 1-Lipschitz distances.
                        v = v.max(2.0);
                    }
                }
                if !solid_regions.is_empty() {
                    v = v.max(s.max(1.0));
                }
                v
            }
        }
    }
}

/// Validates and normalises a lattice node (`b`: the builder holding its field drivers;
/// `None` refuses field-driven values).
pub(crate) fn validate_lattice_node(
    l: LatticeNode,
    b: Option<&GraphBuilder>,
) -> ImplicitResult<LatticeNode> {
    let mut l = l;
    let xf = validate_similarity(Similarity {
        rigid: l.frame,
        scale: 1.0,
    })?;
    if (xf.scale - 1.0).abs() > 1e-9 {
        return Err(invalid(
            "frame",
            "the lattice frame must be rigid (no scale)",
        ));
    }
    l.frame = xf.rigid;
    if l.map.is_some() {
        if !matches!(l.kind, LatticeKind::Tpms { .. }) {
            return Err(invalid(
                "map",
                "a conformal map applies to TPMS lattices; conformal strut lattices are beam                  graphs (BeamGraph::from_conformal)",
            ));
        }
        // The map holds the cell sizes.
        l.cell = Vec3::ONE;
    }
    if let LatticeKind::Beams(g) = &l.kind {
        validate_beam_graph(g)?;
        l.cell = Vec3::ONE;
        l.thickness = Scalar::Const(0.0);
        return Ok(l);
    }
    let cell = Vec3::new(
        positive(l.cell.x, "cell")?,
        positive(l.cell.y, "cell")?,
        positive(l.cell.z, "cell")?,
    );
    if cell.max_element() > 16.0 * cell.min_element() {
        return Err(invalid("cell", "more than 16 : 1 between cell sizes"));
    }
    l.cell = cell;
    l.thickness = match (b, l.thickness) {
        (Some(b), t) => b.scalar(t, "thickness")?,
        (None, Scalar::Const(v)) => Scalar::Const(finite(v, "thickness")?),
        (None, Scalar::Field { .. }) => {
            return Err(invalid("thickness", "a field-driven value needs a graph"));
        }
    };
    let needs_positive = match &l.kind {
        LatticeKind::Tpms { mode, .. } => *mode == TpmsMode::Sheet,
        LatticeKind::Strut(u) => {
            validate_unit_cell(u)?;
            true
        }
        LatticeKind::Beams(_) => false,
    };
    if needs_positive && scalar_range(&l.thickness).lo <= 0.0 {
        return Err(invalid("thickness", "must be > 0 everywhere"));
    }
    Ok(l)
}

/// Most beams per unit cell.
const MAX_CELL_BEAMS: usize = 4096;

pub(crate) fn validate_unit_cell(u: &UnitCell) -> ImplicitResult<()> {
    if u.beams.is_empty() || u.beams.len() > MAX_CELL_BEAMS {
        return Err(invalid(
            "unit_cell",
            format!("needs 1 to {MAX_CELL_BEAMS} beams"),
        ));
    }
    let tol = 1e-12;
    for n in &u.nodes {
        if !(n.is_finite()
            && n.cmpge(Vec3::splat(-tol)).all()
            && n.cmple(Vec3::splat(1.0 + tol)).all())
        {
            return Err(invalid("unit_cell", "nodes must lie in [0, 1]³"));
        }
    }
    for [a, b] in &u.beams {
        if *a as usize >= u.nodes.len() || *b as usize >= u.nodes.len() {
            return Err(invalid("unit_cell", "beam refers to a missing node"));
        }
    }
    Ok(())
}

fn validate_beam_graph(g: &BeamGraph) -> ImplicitResult<()> {
    if g.beams.is_empty() {
        return Err(invalid("beams", "beam graph is empty"));
    }
    if g.nodes.iter().any(|n| !n.is_finite()) {
        return Err(invalid("beams", "node positions must be finite"));
    }
    for b in &g.beams {
        if b.a as usize >= g.nodes.len() || b.b as usize >= g.nodes.len() {
            return Err(invalid("beams", "beam refers to a missing node"));
        }
        if !(b.r_a.is_finite() && b.r_a > 0.0 && b.r_b.is_finite() && b.r_b > 0.0) {
            return Err(invalid("beams", "beam radii must be finite and > 0"));
        }
    }
    if g.ball_radius.is_some_and(|r| !(r.is_finite() && r > 0.0)) {
        return Err(invalid("ball_radius", "must be finite and > 0"));
    }
    Ok(())
}

struct Inner {
    nodes: Vec<Node>,
    root: NodeId,
    bounds: Aabb3,
    lipschitz: f64,
    hash: GraphHash,
    tape: Tape,
}

/// Evaluated implicit body: `BodyGeom::Implicit(Arc<SdfGraph>)`. Immutable, `Send + Sync`,
/// cheap to clone (shared).
#[derive(Clone)]
pub struct SdfGraph {
    inner: Arc<Inner>,
}

impl std::fmt::Debug for SdfGraph {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SdfGraph")
            .field("nodes", &self.inner.nodes.len())
            .field("root", &self.inner.root)
            .field("bounds", &self.inner.bounds)
            .field("lipschitz", &self.inner.lipschitz)
            .field("hash", &self.inner.hash.to_hex())
            .finish()
    }
}

impl SdfGraph {
    /// The root node (always the last one).
    pub fn root(&self) -> NodeId {
        self.inner.root
    }

    /// The node arena, children before parents.
    pub fn nodes(&self) -> &[Node] {
        &self.inner.nodes
    }

    /// Conservative box containing the region `d ≤ 0` (empty for an empty solid).
    pub fn bounds(&self) -> Aabb3 {
        self.inner.bounds
    }

    /// Conservative box containing the region `d ≤ level`. May be infinite for a large
    /// `level` (a half-space intersection, or beyond a mesh SDF's band). IMP-01 addition, for
    /// band-limited sampling (IMP-02).
    pub fn bounds_at(&self, level: f64) -> Aabb3 {
        level_bounds(&self.inner.nodes, self.inner.root, level)
    }

    /// Upper bound on the Lipschitz constant of the field, ≥ 1.
    pub fn lipschitz(&self) -> f64 {
        self.inner.lipschitz
    }

    /// blake3 of the canonical encoding (payloads by content hash). Equal across runs,
    /// thread counts and encode/decode round trips.
    pub fn hash(&self) -> GraphHash {
        self.inner.hash
    }

    /// The lowered register tape (IMP-02 uploads it to the GPU).
    pub fn tape(&self) -> &Tape {
        &self.inner.tape
    }

    /// CPU f64 reference value at `p`. NaN for a NaN point.
    pub fn eval(&self, p: Point3) -> f64 {
        self.inner.tape.eval(p)
    }

    /// Value and gradient at `p` (forward-mode automatic differentiation; the value equals
    /// [`eval`](Self::eval) bit for bit). At kinks the gradient of one side is returned.
    pub fn eval_grad(&self, p: Point3) -> (f64, Vec3) {
        self.inner.tape.eval_grad(p)
    }

    /// Evaluates `ps` into `out` (pairs up to the shorter length) in parallel. Each value
    /// equals [`eval`](Self::eval), for any thread count.
    pub fn eval_batch(&self, ps: &[Point3], out: &mut [f64]) {
        self.inner.tape.eval_batch(ps, out);
    }

    /// Conservative range of the field over the box `b`: every value [`eval`](Self::eval)
    /// returns for a point of `b` lies in it. The whole line for a non-finite or empty box.
    pub fn eval_interval(&self, b: &Aabb3) -> Interval {
        if b.is_empty() || !(b.min.is_finite() && b.max.is_finite()) {
            return Interval::EVERYTHING;
        }
        let c = b.center();
        let r = (b.max - b.min).length() * 0.5;
        let t = &self.inner.tape;
        let iv = t.eval_interval(c, r);
        // The whole graph is L-Lipschitz: |f(p) − f(c)| ≤ L·r.
        let fc = t.eval(c);
        if !fc.is_finite() {
            return iv;
        }
        let rel = if t.has_mesh() { 1e-8 } else { 1e-11 };
        let slack = rel * (1.0 + c.abs().max_element() + r + fc.abs());
        let lr = self.inner.lipschitz * r;
        let lip = Interval::new(fc - lr, fc + lr).widened(slack);
        iv.intersect(lip)
    }

    /// Writes the versioned, checksummed `AMGI` encoding. Mesh SDF payloads are embedded
    /// (`AMGM` mesh encoding plus band).
    ///
    /// # Errors
    /// [`ImplicitError::Encoding`] on an I/O error.
    pub fn write_binary(&self, w: &mut dyn std::io::Write) -> ImplicitResult<()> {
        let bytes = codec::encode(&self.inner.nodes, self.inner.root, codec::Mode::File)?;
        w.write_all(&bytes)
            .and_then(|()| w.flush())
            .map_err(|e| ImplicitError::Encoding(e.to_string()))
    }

    /// Reads an `AMGI` encoding and rebuilds (re-validates) the graph. The result has the
    /// same hash and re-encodes to the same bytes.
    ///
    /// # Errors
    /// [`ImplicitError::Encoding`] for a bad magic, version, checksum or truncated data; the
    /// errors of [`GraphBuilder::add`] / [`GraphBuilder::finish`] for invalid content.
    pub fn read_binary(bytes: &[u8]) -> ImplicitResult<SdfGraph> {
        codec::decode(bytes)
    }
}

/// The empty solid: the intersection of two disjoint unit spheres (field > 0 everywhere,
/// empty [`bounds`](SdfGraph::bounds)). The placeholder that `amg-doc` decodes the legacy
/// `stub:implicit` body tag to (IMP-11). Built once; clones share it.
impl Default for SdfGraph {
    #[allow(clippy::expect_used, reason = "constant graph, covered by a test")]
    fn default() -> Self {
        static EMPTY: std::sync::OnceLock<SdfGraph> = std::sync::OnceLock::new();
        EMPTY
            .get_or_init(|| {
                let mut b = GraphBuilder::new();
                let build = |b: &mut GraphBuilder| -> ImplicitResult<NodeId> {
                    let s = b.add(Node::Prim(Primitive::Sphere { r: 1.0 }))?;
                    let t = b.add(Node::Xform {
                        child: s,
                        xf: Similarity::translation(Vec3::new(4.0, 0.0, 0.0)),
                    })?;
                    b.add(Node::Bool {
                        op: BoolOp::Intersection,
                        a: s,
                        b: t,
                        blend: 0.0,
                    })
                };
                build(&mut b)
                    .and_then(|root| b.finish(root))
                    .expect("the empty graph is valid and bounded")
            })
            .clone()
    }
}

impl ScalarField for SdfGraph {
    fn value(&self, p: Point3) -> f64 {
        self.eval(p)
    }

    fn values(&self, ps: &[Point3], out: &mut [f64]) {
        self.eval_batch(ps, out);
    }

    fn may_cross(&self, b: &Aabb3, iso: f64) -> bool {
        iso.is_nan() || self.eval_interval(b).contains(iso)
    }
}

// ── validation helpers ──────────────────────────────────────────────────────────────────

fn invalid(field: &'static str, msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

/// Finite check; also turns `-0.0` into `+0.0` so equal graphs encode equally.
fn finite(v: f64, field: &'static str) -> ImplicitResult<f64> {
    if v.is_finite() {
        Ok(v + 0.0)
    } else {
        Err(invalid(field, format!("{v} is not finite")))
    }
}

fn positive(v: f64, field: &'static str) -> ImplicitResult<f64> {
    let v = finite(v, field)?;
    if v > 0.0 {
        Ok(v)
    } else {
        Err(invalid(field, format!("{v} must be > 0")))
    }
}

fn non_negative(v: f64, field: &'static str) -> ImplicitResult<f64> {
    let v = finite(v, field)?;
    if v >= 0.0 {
        Ok(v)
    } else {
        Err(invalid(field, format!("{v} must be ≥ 0")))
    }
}

fn finite_vec(v: Vec3, field: &'static str) -> ImplicitResult<Vec3> {
    Ok(Vec3::new(
        finite(v.x, field)?,
        finite(v.y, field)?,
        finite(v.z, field)?,
    ))
}

fn validate_prim(p: Primitive) -> ImplicitResult<Primitive> {
    Ok(match p {
        Primitive::Sphere { r } => Primitive::Sphere {
            r: positive(r, "r")?,
        },
        Primitive::Box { half, corner_r } => {
            let half = Vec3::new(
                positive(half.x, "half")?,
                positive(half.y, "half")?,
                positive(half.z, "half")?,
            );
            let corner_r = non_negative(corner_r, "corner_r")?;
            if corner_r > half.min_element() {
                return Err(invalid("corner_r", "must be ≤ the smallest half extent"));
            }
            Primitive::Box { half, corner_r }
        }
        Primitive::Cylinder { r, half_h } => Primitive::Cylinder {
            r: positive(r, "r")?,
            half_h: positive(half_h, "half_h")?,
        },
        Primitive::Capsule { a, b, r } => Primitive::Capsule {
            a: finite_vec(a, "a")?,
            b: finite_vec(b, "b")?,
            r: positive(r, "r")?,
        },
        Primitive::Cone { r0, r1, h } => {
            let r0 = non_negative(r0, "r0")?;
            let r1 = non_negative(r1, "r1")?;
            if r0 == 0.0 && r1 == 0.0 {
                return Err(invalid("r0", "r0 and r1 cannot both be 0"));
            }
            Primitive::Cone {
                r0,
                r1,
                h: positive(h, "h")?,
            }
        }
        Primitive::Torus { major, minor } => Primitive::Torus {
            major: non_negative(major, "major")?,
            minor: positive(minor, "minor")?,
        },
        Primitive::HalfSpace { normal, offset } => {
            let normal = finite_vec(normal, "normal")?;
            let len = normal.length();
            if !(len > 0.0 && len.is_finite()) {
                return Err(invalid("normal", "must be non-zero"));
            }
            let offset = finite(offset, "offset")?;
            // Normals already unit to 1e-12 are kept bit for bit, so that validating a
            // validated node (decoding) is the identity.
            if (len - 1.0).abs() <= 1e-12 {
                Primitive::HalfSpace { normal, offset }
            } else {
                Primitive::HalfSpace {
                    normal: (normal / len) + Vec3::ZERO,
                    offset: offset / len + 0.0,
                }
            }
        }
    })
}

fn validate_similarity(xf: Similarity) -> ImplicitResult<Similarity> {
    let m = xf.rigid.matrix3;
    let t = xf.rigid.translation;
    let scale = positive(xf.scale, "scale")?;
    if !(m.is_finite() && t.is_finite()) {
        return Err(invalid("xf", "transform is not finite"));
    }
    // M = c·Q with Q orthogonal ⇔ MᵀM = c²·I.
    let mtm = m.transpose() * m;
    let c2 = (mtm.x_axis.x + mtm.y_axis.y + mtm.z_axis.z) / 3.0;
    if c2.is_nan() || c2 <= 0.0 {
        return Err(ImplicitError::NonUniformScale);
    }
    let dev = (mtm - amg_core::Mat3::from_diagonal(Vec3::splat(c2)))
        .to_cols_array()
        .iter()
        .fold(0.0f64, |a, v| a.max(v.abs()));
    if dev > 1e-9 * c2 {
        return Err(ImplicitError::NonUniformScale);
    }
    let c = c2.sqrt();
    let (m, scale) = if (c - 1.0).abs() > 1e-12 {
        (m * (1.0 / c), scale * c)
    } else {
        (m, scale)
    };
    let canon = |v: Vec3| v + Vec3::ZERO;
    Ok(Similarity {
        rigid: Transform {
            matrix3: amg_core::Mat3::from_cols(canon(m.x_axis), canon(m.y_axis), canon(m.z_axis)),
            translation: canon(t),
        },
        scale: positive(scale, "scale")?,
    })
}

/// The largest `|value|` of a scalar.
pub(crate) fn scalar_abs_max(s: &Scalar) -> f64 {
    let r = scalar_range(s);
    r.lo.abs().max(r.hi.abs())
}

pub(crate) fn scalar_range(s: &Scalar) -> Interval {
    s.range()
}

// ── bounds (§3.2) ────────────────────────────────────────────────────────────────────────

const INF_BOX: Aabb3 = Aabb3 {
    min: Point3::NEG_INFINITY,
    max: Point3::INFINITY,
};

fn intersect_box(a: &Aabb3, b: &Aabb3) -> Aabb3 {
    let r = Aabb3 {
        min: a.min.max(b.min),
        max: a.max.min(b.max),
    };
    if r.is_empty() { Aabb3::EMPTY } else { r }
}

fn expand_box(b: &Aabb3, by: f64) -> Aabb3 {
    if b.is_empty() {
        return *b;
    }
    let e = Vec3::splat(by);
    Aabb3 {
        min: (b.min - e).map(f64::next_down),
        max: (b.max + e).map(f64::next_up),
    }
}

/// Image of `b` under `p ↦ M p + t` (exact AABB of the image, rounded outwards; infinite
/// extents stay infinite, zero coefficients ignore them).
fn affine_box(b: &Aabb3, m: &amg_core::Mat3, t: Vec3) -> Aabb3 {
    if b.is_empty() {
        return *b;
    }
    let mut out = Aabb3::EMPTY;
    for i in 0..3 {
        let mut iv = Interval::point(t[i]);
        for j in 0..3 {
            let c = m.col(j)[i];
            if c != 0.0 {
                iv = iv + Interval::new(b.min[j], b.max[j]).scale(c);
            }
        }
        out.min[i] = iv.lo;
        out.max[i] = iv.hi;
    }
    out
}

fn prim_box(p: &Primitive, level: f64) -> Aabb3 {
    let l = level.max(0.0);
    let sym = |h: Vec3| Aabb3 { min: -h, max: h };
    let b = match p {
        Primitive::Sphere { r } => sym(Vec3::splat(*r)),
        Primitive::Box { half, .. } => sym(*half),
        Primitive::Cylinder { r, half_h } => sym(Vec3::new(*r, *r, *half_h)),
        Primitive::Capsule { a, b, r } => Aabb3::new(*a, *b).expanded(*r),
        Primitive::Cone { r0, r1, h } => {
            let r = r0.max(*r1);
            Aabb3 {
                min: Vec3::new(-r, -r, 0.0),
                max: Vec3::new(r, r, *h),
            }
        }
        Primitive::Torus { major, minor } => sym(Vec3::new(major + minor, major + minor, *minor)),
        Primitive::HalfSpace { normal, offset } => {
            // n·p − offset ≤ level is half-bounded only for an axis-aligned normal.
            let mut b = INF_BOX;
            let axis = (0..3).find(|&i| normal[i].abs().to_bits() == 1.0f64.to_bits());
            if let Some(i) = axis {
                let lim = offset + l;
                if normal[i] > 0.0 {
                    b.max[i] = lim.next_up();
                } else {
                    b.min[i] = (-lim).next_down();
                }
            }
            return b;
        }
    };
    expand_box(&b, l)
}

/// Conservative box containing `{p : node(p) ≤ level}`.
fn level_bounds(nodes: &[Node], root: NodeId, level: f64) -> Aabb3 {
    // Iterative post-order with memo on (node, level bits): DAGs can share subgraphs and
    // chains can be deep.
    let mut memo: HashMap<(u32, u64), Aabb3> = HashMap::new();
    let key = |n: NodeId, l: f64| (n.0, (l + 0.0).to_bits());
    let mut stack: Vec<(NodeId, f64, bool)> = vec![(root, level, false)];
    // Requests (child, level) of a node for the given level.
    let requests = |n: &Node, l: f64| -> Vec<(NodeId, f64)> {
        match n {
            Node::Prim(_) | Node::MeshSdf(_) | Node::Grid(_) | Node::Field(_) => vec![],
            Node::Xform { child, xf } => vec![(*child, l / xf.scale)],
            Node::Bool { op, a, b, blend } => match op {
                BoolOp::Union => {
                    let l2 = l + 0.25 * blend;
                    vec![(*a, l2), (*b, l2)]
                }
                BoolOp::Intersection => vec![(*a, l), (*b, l)],
                BoolOp::Difference => vec![(*a, l)],
            },
            Node::Offset { child, distance } => vec![(*child, l + scalar_range(distance).hi)],
            Node::Shell {
                child,
                thickness,
                side,
            } => {
                let t = scalar_range(thickness).hi;
                let l2 = match side {
                    ShellSide::Inside => l,
                    ShellSide::Outside => l + t,
                    ShellSide::Both => l + 0.5 * t,
                };
                vec![(*child, l2)]
            }
            Node::Lattice(_) => vec![],
            // Every term is ≥ the body's value, so `d ≤ l` implies `s ≤ l`.
            Node::InBody { body, .. } => vec![(*body, l)],
        }
    };
    while let Some((id, l, expanded)) = stack.pop() {
        if memo.contains_key(&key(id, l)) {
            continue;
        }
        let n = &nodes[id.0 as usize];
        let req = requests(n, l);
        if !expanded {
            stack.push((id, l, true));
            for (c, cl) in req.iter().rev() {
                if !memo.contains_key(&key(*c, *cl)) {
                    stack.push((*c, *cl, false));
                }
            }
            continue;
        }
        let get = |i: usize| memo[&key(req[i].0, req[i].1)];
        let b = match n {
            Node::Prim(p) => prim_box(p, l),
            Node::MeshSdf(m) => {
                if l < m.band() {
                    let mb = Aabb3::from_points(m.spatial().mesh().positions.iter().copied());
                    expand_box(&mb, l.max(0.0))
                } else {
                    INF_BOX
                }
            }
            Node::Grid(g) => g.level_bounds(l),
            Node::Xform { xf, .. } => affine_box(
                &get(0),
                &(xf.rigid.matrix3 * xf.scale),
                xf.rigid.translation,
            ),
            Node::Bool { op, .. } => match op {
                BoolOp::Union => get(0).union(&get(1)),
                BoolOp::Intersection => intersect_box(&get(0), &get(1)),
                BoolOp::Difference => get(0),
            },
            Node::Offset { .. } | Node::Shell { .. } | Node::InBody { .. } => get(0),
            // Fields are not distances: no bound (a scalar grid repeats its border values).
            Node::Lattice(_) | Node::Field(_) => INF_BOX,
        };
        memo.insert(key(id, l), b);
    }
    memo[&key(root, level)]
}
