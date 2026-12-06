//! Lattices (IMP-06; design note §7): triply periodic minimal surfaces, periodic strut
//! lattices from unit cells, explicit beam graphs, and the [`Node::InBody`](crate::Node::InBody)
//! node that fills a body with a lattice plus skin and solid regions.
//!
//! A [`LatticeNode`] is unbounded: intersect it with a bounded shape (or use
//! [`Node::InBody`](crate::Node::InBody)) before [`GraphBuilder::finish`](crate::GraphBuilder::finish).
//!
//! # Values
//! - **TPMS** ([`LatticeKind::Tpms`]): `d̃` estimates the distance to the surface (Newton
//!   foot near the surface for gyroid, Schwarz P and diamond, first order otherwise; see
//!   [`TpmsKind`] and the `tpms` module docs). `Sheet`: `|d̃| − t/2` (a wall of thickness `t`
//!   centred on the surface). `Network`: `d̃ − c`, the solid on the `f < 0` side grown by `c`
//!   mm (`thickness` holds `c`, any sign; `c = 0` is half the volume for the gyroid, Schwarz P
//!   and diamond). `NetworkInverse`: `−d̃ − c`, the other side.
//! - **Struts** ([`LatticeKind::Strut`]): the exact distance to the periodic beam skeleton
//!   minus `t/2` (`thickness` = strut diameter): capsules, 1-Lipschitz.
//! - **Beams** ([`LatticeKind::Beams`]): the exact distance to the union of round cones (and
//!   balls); `cell` and `thickness` are ignored (normalised to 1 and 0).
//!
//! All kinds are evaluated in the lattice frame (`frame`: rigid, lattice → world). Lattice
//! nodes run on the CPU only; `Backend::Auto` falls back to it.
//!
//! A TPMS can follow a conformal map ([`LatticeNode::with_map`], IMP-09, see [`conformal`]);
//! conformal strut lattices are instanced as beam graphs ([`BeamGraph::from_conformal`]).
//!
//! Stochastic (Voronoi foam) lattices are beam graphs too ([`BeamGraph::stochastic`], IMP-14,
//! see [`stochastic`]): Voronoi edges of jittered seeds, from an exact Delaunay triangulation.

pub(crate) mod beams;
pub mod conformal;
mod periodic;
pub mod stochastic;
pub(crate) mod strut;
pub(crate) mod tpms;

pub use conformal::{ConformalMap, CylindricalMap, SphericalMap, SweepMap, UvwMap};
pub use periodic::{CLIP_TOLERANCE, MAX_BEAMS, MIN_BEAM_LENGTH};

use std::sync::Arc;

use amg_core::{Point3, Transform, Vec3};
use amg_mesh::FaceGroupId;

use crate::graph::{Ramp, Scalar};
use crate::{ImplicitError, ImplicitResult};

/// Triply periodic minimal surface kinds. Schwarz D and "diamond" are the same surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum TpmsKind {
    /// `sin x cos y + sin y cos z + sin z cos x`.
    Gyroid,
    /// `cos x + cos y + cos z`.
    SchwarzP,
    /// Schwarz D: `sin x sin y sin z + sin x cos y cos z + cos x sin y cos z + cos x cos y sin z`.
    Diamond,
    /// `3 (cos x + cos y + cos z) + 4 cos x cos y cos z`.
    Neovius,
    /// `½ (sin 2x cos y sin z + sin 2y cos z sin x + sin 2z cos x sin y)
    ///  − ½ (cos 2x cos 2y + cos 2y cos 2z + cos 2z cos 2x) + 0.15`.
    Lidinoid,
}

/// How a TPMS becomes a solid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum TpmsMode {
    /// A wall of the lattice thickness centred on the surface.
    Sheet,
    /// The solid on the `f < 0` side, grown by the thickness value (mm, any sign).
    Network,
    /// The solid on the `f > 0` side, grown by the thickness value.
    NetworkInverse,
}

/// Built-in strut unit cells (see [`UnitCell::builtin`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum StrutCell {
    /// Cube edges.
    Cubic,
    /// Body-centred cubic: centre to corners.
    Bcc,
    /// Face-centred cubic: face diagonals.
    Fcc,
    /// Octet truss: FCC plus the inner octahedron.
    Octet,
    /// Kelvin cell: truncated-octahedron edges.
    Kelvin,
    /// Diamond cubic bonds.
    Diamond,
}

/// Custom unit cell: nodes in `[0, 1]³`, beams as node index pairs. Beams on a cell face or
/// edge must be listed in every cell that contains them (they are, when each cell lists its
/// own copy, as the built-ins do).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UnitCell {
    /// Node positions in unit-cell coordinates.
    pub nodes: Vec<Point3>,
    /// Beams as pairs of node indices.
    pub beams: Vec<[u32; 2]>,
}

/// What a [`LatticeNode`] repeats.
#[derive(Clone, Debug)]
pub enum LatticeKind {
    /// A triply periodic minimal surface.
    Tpms {
        /// Which surface.
        kind: TpmsKind,
        /// Sheet or network.
        mode: TpmsMode,
    },
    /// A periodic strut lattice of capsules.
    Strut(Arc<UnitCell>),
    /// An explicit beam graph (lattice-frame coordinates, mm).
    Beams(Arc<BeamGraph>),
}

/// An unbounded lattice. Build it with [`LatticeNode::tpms`], [`LatticeNode::strut`] or
/// [`LatticeNode::beams`], then [`LatticeNode::with_cell`], [`LatticeNode::with_frame`] and
/// (TPMS only) [`LatticeNode::with_map`].
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct LatticeNode {
    /// What repeats.
    pub kind: LatticeKind,
    /// Cell size per axis, mm, each > 0 (ignored for beams). At most 16 : 1 anisotropy.
    pub cell: Vec3,
    /// Rigid lattice frame → world.
    pub frame: Transform,
    /// Wall thickness (TPMS sheet), strut diameter (struts), level offset `c` (TPMS network),
    /// mm; ignored for beams.
    pub thickness: Scalar,
    /// IMP-09: a conformal map (lattice frame → lattice coordinates in cells); `None` =
    /// periodic in `frame` with `cell`. TPMS only (`cell` is then ignored: the map holds the
    /// cell sizes); a conformal strut lattice is a beam graph
    /// ([`BeamGraph::from_conformal`]).
    pub map: Option<Arc<ConformalMap>>,
}

impl LatticeNode {
    /// A TPMS with a cubic `cell` of `cell` mm in the world frame.
    pub fn tpms(kind: TpmsKind, mode: TpmsMode, cell: f64, thickness: Scalar) -> LatticeNode {
        LatticeNode {
            kind: LatticeKind::Tpms { kind, mode },
            cell: Vec3::splat(cell),
            frame: Transform::IDENTITY,
            thickness,
            map: None,
        }
    }

    /// A periodic strut lattice with a cubic cell of `cell` mm and strut diameter `thickness`.
    pub fn strut(unit: Arc<UnitCell>, cell: f64, thickness: Scalar) -> LatticeNode {
        LatticeNode {
            kind: LatticeKind::Strut(unit),
            cell: Vec3::splat(cell),
            frame: Transform::IDENTITY,
            thickness,
            map: None,
        }
    }

    /// An explicit beam graph.
    pub fn beams(g: Arc<BeamGraph>) -> LatticeNode {
        LatticeNode {
            kind: LatticeKind::Beams(g),
            cell: Vec3::ONE,
            frame: Transform::IDENTITY,
            thickness: Scalar::Const(0.0),
            map: None,
        }
    }

    /// With per-axis cell sizes.
    pub fn with_cell(mut self, cell: Vec3) -> LatticeNode {
        self.cell = cell;
        self
    }

    /// With a rigid lattice frame (lattice → world).
    pub fn with_frame(mut self, frame: Transform) -> LatticeNode {
        self.frame = frame;
        self
    }

    /// With a conformal map (IMP-09; TPMS only, the map is applied in the lattice frame).
    pub fn with_map(mut self, map: impl Into<ConformalMap>) -> LatticeNode {
        self.map = Some(Arc::new(map.into()));
        self
    }
}

/// Skin of a [`Node::InBody`](crate::Node::InBody): an inward wall along the body surface,
/// left out next to the open face groups.
#[derive(Clone, Debug, PartialEq)]
pub struct Skin {
    /// Wall thickness, mm, > 0 everywhere.
    pub thickness: Scalar,
    /// Faces without skin (the body must be a mesh SDF node when non-empty).
    pub open_groups: Vec<FaceGroupId>,
}

/// Solid near the chosen faces of a [`Node::InBody`](crate::Node::InBody) body (Fusion's
/// offset regions, e.g. around bolt holes).
#[derive(Clone, Debug, PartialEq)]
pub struct SolidRegion {
    /// The faces (the body must be a mesh SDF node).
    pub groups: Vec<FaceGroupId>,
    /// Solid within this distance of the faces, mm, > 0.
    pub distance: f64,
}

/// Explicit strut lattice; maps 1:1 to a 3MF beam lattice (IO-18): sphere caps, balls of
/// `ball_radius` at every node when set.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamGraph {
    /// Node positions, mm.
    pub nodes: Vec<Point3>,
    /// Beams.
    pub beams: Vec<Beam>,
    /// Radius of a ball at every node, mm.
    pub ball_radius: Option<f64>,
}

/// A tapered beam with sphere caps: the convex hull of the balls `(nodes[a], r_a)` and
/// `(nodes[b], r_b)` (a round cone).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Beam {
    /// First node.
    pub a: u32,
    /// Second node.
    pub b: u32,
    /// Radius at `a`, mm, > 0.
    pub r_a: f64,
    /// Radius at `b`, mm, > 0.
    pub r_b: f64,
}

impl BeamGraph {
    /// Content hash (blake3 of the canonical bytes, first 8 bytes).
    pub fn content_hash(&self) -> u64 {
        let mut h = blake3::Hasher::new();
        h.update(b"AMGB");
        h.update(&(self.nodes.len() as u64).to_le_bytes());
        for n in &self.nodes {
            for v in n.to_array() {
                h.update(&(v + 0.0).to_bits().to_le_bytes());
            }
        }
        h.update(&(self.beams.len() as u64).to_le_bytes());
        for b in &self.beams {
            h.update(&b.a.to_le_bytes());
            h.update(&b.b.to_le_bytes());
            h.update(&(b.r_a + 0.0).to_bits().to_le_bytes());
            h.update(&(b.r_b + 0.0).to_bits().to_le_bytes());
        }
        match self.ball_radius {
            Some(r) => {
                h.update(&[1]);
                h.update(&(r + 0.0).to_bits().to_le_bytes());
            }
            None => {
                h.update(&[0]);
            }
        }
        let b = h.finalize();
        let mut out = [0u8; 8];
        out.copy_from_slice(&b.as_bytes()[..8]);
        u64::from_le_bytes(out)
    }

    /// Grades the strut radii by a field (IMP-16): every beam end at node `n` gets the radius
    /// `ramp.apply(field(n)) / 2` (the ramp gives the strut diameter, as
    /// [`LatticeNode::thickness`] does), so a beam is a round cone between the radii at its two
    /// nodes. The field is read with one [`ScalarField::values`] batch over the nodes (for an
    /// [`SdfGraph`](crate::SdfGraph) or a [`FieldExpr`](crate::FieldExpr) each value equals
    /// `value`); a field node of a graph is evaluated through a graph finished with
    /// [`GraphBuilder::finish_field`](crate::GraphBuilder::finish_field). Ball radii are kept.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for a ramp with an empty or non-finite input range or a
    /// diameter range that is not > 0, or a field value that is NaN at a node;
    /// [`ImplicitError::Cancelled`].
    pub fn graded(
        &mut self,
        field: &dyn amg_mesh::iso::ScalarField,
        ramp: &Ramp,
        ctx: &amg_jobs::JobCtx,
    ) -> ImplicitResult<()> {
        let bad = |msg: &str| ImplicitError::InvalidValue {
            field: "ramp",
            msg: msg.to_owned(),
        };
        let finite = ramp.input.iter().chain(&ramp.output).all(|v| v.is_finite());
        if !finite || ramp.input[1] - ramp.input[0] == 0.0 {
            return Err(bad("the ramp needs a finite, non-empty input range"));
        }
        if ramp.output_range().lo <= 0.0 {
            return Err(bad("strut diameters must be > 0 everywhere"));
        }
        ctx.checkpoint()?;
        let mut v = vec![0.0; self.nodes.len()];
        field.values(&self.nodes, &mut v);
        ctx.checkpoint()?;
        ctx.progress(0.8);
        if v.iter().any(|x| x.is_nan()) {
            return Err(ImplicitError::InvalidValue {
                field: "field",
                msg: "the field is NaN at a beam node".to_owned(),
            });
        }
        let r: Vec<f64> = v.iter().map(|x| 0.5 * ramp.apply(*x)).collect();
        for b in &mut self.beams {
            b.r_a = r[b.a as usize];
            b.r_b = r[b.b as usize];
        }
        ctx.progress(1.0);
        Ok(())
    }

    /// Total beam count.
    pub fn len(&self) -> usize {
        self.beams.len()
    }

    /// True without beams.
    pub fn is_empty(&self) -> bool {
        self.beams.is_empty()
    }
}

/// Exact signed distance to a round cone (beam with sphere caps); the evaluator's kernel, for
/// tests and other crates' previews.
pub fn round_cone_distance(p: Point3, a: Point3, b: Point3, r_a: f64, r_b: f64) -> f64 {
    beams::round_cone(p, a, b, r_a, r_b)
}
