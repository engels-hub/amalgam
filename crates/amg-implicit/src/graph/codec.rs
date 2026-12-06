//! `AMGI` binary encoding of an [`SdfGraph`] and the canonical bytes its hash covers.
//!
//! # `AMGI` v1 layout (all little-endian, floats as raw IEEE-754 bits)
//! ```text
//! magic       4 B   "AMGI" (file) or "AMGH" (hash input, never written to disk)
//! version     u32   1
//! n_payloads  u32
//! payloads    file: band f64, len u64, `AMGM` mesh encoding (len bytes)
//!             hash: band f64, MeshSdf::content_hash u64
//! n_nodes     u32
//! root        u32   (always n_nodes − 1)
//! nodes       n_nodes × (tag u8, fields; see `put_node`); IMP-06 added tags 6 (lattice) and
//!             7 (lattice in a body) without a version change (older files decode unchanged);
//!             IMP-12 added tag 8 (sampled grid: file `len u64` + `AMGG` grid bytes, hash the
//!             grid's content hash u64), also without a version change; IMP-16 added
//!             tag 9 (field: sub-tag 0 distance `id`; 1 expression: domain flag u8 [+ min,
//!             max], canonical text `len u32` + UTF-8; 2 image: width u32, height u32, file
//!             pixels as f32 bits / hash the image content hash u64, plane transform, size
//!             2 × f64; 3 grid as tag 8), again without a version change; IMP-09 added
//!             lattice kind 3 (a TPMS through a conformal map: kind u8, mode u8, map: 0
//!             cylindrical `n u32, cell_radial, cell_axial, r_start, r_in, r_out`; 1 spherical
//!             `n u32, m u32, cell_radial, r_start, r_in, r_out`; 2 sweep `closed u8, 3 cells,
//!             radius, count u32, points`), again without a version change
//! checksum    32 B  blake3 of every preceding byte (file only)
//! ```
//! Node ids are arena indices; the arena is the canonical one produced by
//! [`GraphBuilder::finish`], so encoding a decoded graph gives the same bytes.

use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Mat3, Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{BoolOp, BvhOpts, FaceGroupId, MeshBody, MeshSpatial, ShellSide};

use super::{GraphBuilder, Node, NodeId, Primitive, Ramp, RampCurve, Scalar, SdfGraph, Similarity};
use crate::field::{FieldExpr, FieldNode, GrayImage};
use crate::grid::SampledGrid;
use crate::lattice::{
    Beam, BeamGraph, ConformalMap, CylindricalMap, LatticeKind, LatticeNode, Skin, SolidRegion,
    SphericalMap, SweepMap, TpmsKind, TpmsMode, UnitCell,
};
use crate::sdf::MeshSdf;
use crate::{ImplicitError, ImplicitResult};

const MAGIC_FILE: [u8; 4] = *b"AMGI";
const MAGIC_HASH: [u8; 4] = *b"AMGH";
const VERSION: u32 = 1;
const CHECKSUM_LEN: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    File,
    Hash,
}

fn enc_err(msg: impl Into<String>) -> ImplicitError {
    ImplicitError::Encoding(msg.into())
}

struct W(Vec<u8>);

impl W {
    fn u8(&mut self, v: u8) {
        self.0.push(v);
    }
    fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.u64(v.to_bits());
    }
    fn vec3(&mut self, v: Vec3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }
    fn id(&mut self, n: NodeId) {
        self.u32(n.0);
    }
    fn transform(&mut self, t: &Transform) {
        for v in t.matrix3.to_cols_array() {
            self.f64(v);
        }
        self.vec3(t.translation);
    }
    fn grid(&mut self, g: &SampledGrid, mode: Mode) {
        match mode {
            Mode::File => {
                let bytes = g.encode();
                self.u64(bytes.len() as u64);
                self.0.extend_from_slice(&bytes);
            }
            Mode::Hash => self.u64(g.content_hash()),
        }
    }
    fn field(&mut self, f: &FieldNode, mode: Mode) {
        match f {
            FieldNode::Distance { sdf } => {
                self.u8(0);
                self.id(*sdf);
            }
            FieldNode::Expr(e) => {
                self.u8(1);
                match e.domain() {
                    Some(d) => {
                        self.u8(1);
                        self.vec3(d.min);
                        self.vec3(d.max);
                    }
                    None => self.u8(0),
                }
                let text = e.to_string();
                self.u32(text.len() as u32);
                self.0.extend_from_slice(text.as_bytes());
            }
            FieldNode::Image {
                image,
                plane_to_world,
                size,
            } => {
                self.u8(2);
                self.u32(image.width);
                self.u32(image.height);
                match mode {
                    Mode::File => {
                        self.0.reserve(image.pixels.len() * 4);
                        for p in &image.pixels {
                            self.u32(p.to_bits());
                        }
                    }
                    Mode::Hash => self.u64(image.content_hash()),
                }
                self.transform(plane_to_world);
                self.f64(size[0]);
                self.f64(size[1]);
            }
            FieldNode::Grid(g) => {
                self.u8(3);
                self.grid(g, mode);
            }
        }
    }
    fn groups(&mut self, gs: &[FaceGroupId]) {
        self.u32(gs.len() as u32);
        for g in gs {
            self.u32(g.0);
        }
    }
    fn map(&mut self, m: &ConformalMap) {
        match m {
            ConformalMap::Cylindrical(c) => {
                self.u8(0);
                self.u32(c.cells_around());
                self.f64(c.cell_radial());
                self.f64(c.cell_axial());
                self.f64(c.r_start());
                self.f64(c.radius()[0]);
                self.f64(c.radius()[1]);
            }
            ConformalMap::Spherical(c) => {
                self.u8(1);
                self.u32(c.cells_around());
                self.u32(c.cells_polar());
                self.f64(c.cell_radial());
                self.f64(c.r_start());
                self.f64(c.radius()[0]);
                self.f64(c.radius()[1]);
            }
            ConformalMap::Sweep(c) => {
                self.u8(2);
                self.u8(u8::from(c.is_closed()));
                for v in c.cell() {
                    self.f64(v);
                }
                self.f64(c.radius());
                self.u32(c.path().len() as u32);
                for p in c.path() {
                    self.vec3(*p);
                }
            }
        }
    }
    fn lattice(&mut self, l: &LatticeNode) {
        match &l.kind {
            // IMP-09: a TPMS through a conformal map (tag 3; unmapped lattices keep their bytes).
            LatticeKind::Tpms { kind, mode } if l.map.is_some() => {
                self.u8(3);
                self.u8(kind.code());
                self.u8(match mode {
                    TpmsMode::Sheet => 0,
                    TpmsMode::Network => 1,
                    TpmsMode::NetworkInverse => 2,
                });
                if let Some(m) = &l.map {
                    self.map(m);
                }
            }
            LatticeKind::Tpms { kind, mode } => {
                self.u8(0);
                self.u8(kind.code());
                self.u8(match mode {
                    TpmsMode::Sheet => 0,
                    TpmsMode::Network => 1,
                    TpmsMode::NetworkInverse => 2,
                });
            }
            LatticeKind::Strut(u) => {
                self.u8(1);
                self.u32(u.nodes.len() as u32);
                for n in &u.nodes {
                    self.vec3(*n);
                }
                self.u32(u.beams.len() as u32);
                for [a, b] in &u.beams {
                    self.u32(*a);
                    self.u32(*b);
                }
            }
            LatticeKind::Beams(g) => {
                self.u8(2);
                self.u32(g.nodes.len() as u32);
                for n in &g.nodes {
                    self.vec3(*n);
                }
                self.u32(g.beams.len() as u32);
                for b in &g.beams {
                    self.u32(b.a);
                    self.u32(b.b);
                    self.f64(b.r_a);
                    self.f64(b.r_b);
                }
                match g.ball_radius {
                    Some(r) => {
                        self.u8(1);
                        self.f64(r);
                    }
                    None => self.u8(0),
                }
            }
        }
        self.vec3(l.cell);
        self.transform(&l.frame);
        self.scalar(&l.thickness);
    }
    fn scalar(&mut self, s: &Scalar) {
        match s {
            Scalar::Const(v) => {
                self.u8(0);
                self.f64(*v);
            }
            Scalar::Field { field, ramp } => {
                self.u8(1);
                self.id(*field);
                for v in ramp.input.iter().chain(&ramp.output) {
                    self.f64(*v);
                }
                self.u8(match ramp.curve {
                    RampCurve::Linear => 0,
                    RampCurve::Smoothstep => 1,
                });
            }
        }
    }
}

pub(crate) fn encode(nodes: &[Node], root: NodeId, mode: Mode) -> ImplicitResult<Vec<u8>> {
    let mut w = W(Vec::with_capacity(64 + nodes.len() * 48));
    w.0.extend_from_slice(match mode {
        Mode::File => &MAGIC_FILE,
        Mode::Hash => &MAGIC_HASH,
    });
    w.u32(VERSION);

    // Payload table, in order of first use; the same Arc is stored once.
    let mut payloads: Vec<&Arc<MeshSdf>> = Vec::new();
    let mut index: HashMap<*const MeshSdf, u32> = HashMap::new();
    for n in nodes {
        if let Node::MeshSdf(m) = n {
            index.entry(Arc::as_ptr(m)).or_insert_with(|| {
                payloads.push(m);
                payloads.len() as u32 - 1
            });
        }
    }
    w.u32(payloads.len() as u32);
    for m in &payloads {
        w.f64(m.band());
        match mode {
            Mode::File => {
                let mut bytes = Vec::new();
                MeshBody::from_arc(m.spatial().mesh().clone())
                    .write_binary(&mut bytes)
                    .map_err(|e| enc_err(e.to_string()))?;
                w.u64(bytes.len() as u64);
                w.0.extend_from_slice(&bytes);
            }
            Mode::Hash => w.u64(m.content_hash()),
        }
    }

    w.u32(nodes.len() as u32);
    w.id(root);
    for n in nodes {
        put_node(&mut w, n, &index, mode);
    }
    if mode == Mode::File {
        let sum = *blake3::hash(&w.0).as_bytes();
        w.0.extend_from_slice(&sum);
    }
    Ok(w.0)
}

fn put_node(w: &mut W, n: &Node, payload: &HashMap<*const MeshSdf, u32>, mode: Mode) {
    match n {
        Node::Prim(p) => {
            w.u8(0);
            match p {
                Primitive::Sphere { r } => {
                    w.u8(0);
                    w.f64(*r);
                }
                Primitive::Box { half, corner_r } => {
                    w.u8(1);
                    w.vec3(*half);
                    w.f64(*corner_r);
                }
                Primitive::Cylinder { r, half_h } => {
                    w.u8(2);
                    w.f64(*r);
                    w.f64(*half_h);
                }
                Primitive::Capsule { a, b, r } => {
                    w.u8(3);
                    w.vec3(*a);
                    w.vec3(*b);
                    w.f64(*r);
                }
                Primitive::Cone { r0, r1, h } => {
                    w.u8(4);
                    w.f64(*r0);
                    w.f64(*r1);
                    w.f64(*h);
                }
                Primitive::Torus { major, minor } => {
                    w.u8(5);
                    w.f64(*major);
                    w.f64(*minor);
                }
                Primitive::HalfSpace { normal, offset } => {
                    w.u8(6);
                    w.vec3(*normal);
                    w.f64(*offset);
                }
            }
        }
        Node::Xform { child, xf } => {
            w.u8(1);
            w.id(*child);
            for v in xf.rigid.matrix3.to_cols_array() {
                w.f64(v);
            }
            w.vec3(xf.rigid.translation);
            w.f64(xf.scale);
        }
        Node::Bool { op, a, b, blend } => {
            w.u8(2);
            w.u8(match op {
                BoolOp::Union => 0,
                BoolOp::Difference => 1,
                BoolOp::Intersection => 2,
            });
            w.id(*a);
            w.id(*b);
            w.f64(*blend);
        }
        Node::Offset { child, distance } => {
            w.u8(3);
            w.id(*child);
            w.scalar(distance);
        }
        Node::Shell {
            child,
            thickness,
            side,
        } => {
            w.u8(4);
            w.id(*child);
            w.scalar(thickness);
            w.u8(match side {
                ShellSide::Inside => 0,
                ShellSide::Outside => 1,
                ShellSide::Both => 2,
            });
        }
        Node::MeshSdf(m) => {
            w.u8(5);
            w.u32(payload[&Arc::as_ptr(m)]);
        }
        Node::Lattice(l) => {
            w.u8(6);
            w.lattice(l);
        }
        Node::Grid(g) => {
            w.u8(8);
            w.grid(g, mode);
        }
        Node::Field(f) => {
            w.u8(9);
            w.field(f, mode);
        }
        Node::InBody {
            lattice,
            body,
            skin,
            solid_regions,
        } => {
            w.u8(7);
            w.id(*lattice);
            w.id(*body);
            match skin {
                Some(s) => {
                    w.u8(1);
                    w.scalar(&s.thickness);
                    w.groups(&s.open_groups);
                }
                None => w.u8(0),
            }
            w.u32(solid_regions.len() as u32);
            for r in solid_regions {
                w.groups(&r.groups);
                w.f64(r.distance);
            }
        }
    }
}

struct R<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> R<'a> {
    fn take(&mut self, n: usize) -> ImplicitResult<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|&e| e <= self.b.len())
            .ok_or_else(|| enc_err("truncated AMGI data"))?;
        let s = &self.b[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    fn u8(&mut self) -> ImplicitResult<u8> {
        Ok(self.take(1)?[0])
    }
    fn u32(&mut self) -> ImplicitResult<u32> {
        let mut a = [0u8; 4];
        a.copy_from_slice(self.take(4)?);
        Ok(u32::from_le_bytes(a))
    }
    fn u64(&mut self) -> ImplicitResult<u64> {
        let mut a = [0u8; 8];
        a.copy_from_slice(self.take(8)?);
        Ok(u64::from_le_bytes(a))
    }
    fn f64(&mut self) -> ImplicitResult<f64> {
        Ok(f64::from_bits(self.u64()?))
    }
    fn vec3(&mut self) -> ImplicitResult<Vec3> {
        Ok(Vec3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn id(&mut self) -> ImplicitResult<NodeId> {
        Ok(NodeId(self.u32()?))
    }
    /// A count of items of at least `item` bytes each, checked against the bytes left.
    fn count(&mut self, item: usize) -> ImplicitResult<usize> {
        let n = self.u32()? as usize;
        if n.saturating_mul(item) > self.b.len() - self.pos {
            return Err(enc_err("truncated AMGI data"));
        }
        Ok(n)
    }
    fn transform(&mut self) -> ImplicitResult<Transform> {
        let mut m = [0.0; 9];
        for v in &mut m {
            *v = self.f64()?;
        }
        Ok(Transform {
            matrix3: Mat3::from_cols_array(&m),
            translation: self.vec3()?,
        })
    }
    fn grid(&mut self) -> ImplicitResult<SampledGrid> {
        let len = usize::try_from(self.u64()?).map_err(|_| enc_err("grid too large"))?;
        SampledGrid::decode(self.take(len)?)
    }
    fn field(&mut self) -> ImplicitResult<FieldNode> {
        Ok(match self.u8()? {
            0 => FieldNode::Distance { sdf: self.id()? },
            1 => {
                let domain = match self.u8()? {
                    0 => None,
                    1 => Some(amg_core::Aabb3 {
                        min: self.vec3()?,
                        max: self.vec3()?,
                    }),
                    t => return Err(enc_err(format!("unknown domain tag {t}"))),
                };
                let n = self.count(1)?;
                let text = std::str::from_utf8(self.take(n)?)
                    .map_err(|_| enc_err("field expression is not UTF-8"))?;
                let e = FieldExpr::parse(text)?;
                let e = match domain {
                    Some(d) => e.with_domain(d)?,
                    None => e,
                };
                FieldNode::Expr(Arc::new(e))
            }
            2 => {
                let width = self.u32()?;
                let height = self.u32()?;
                let n = (width as usize)
                    .checked_mul(height as usize)
                    .filter(|n| n.saturating_mul(4) <= self.b.len() - self.pos)
                    .ok_or_else(|| enc_err("truncated AMGI data"))?;
                let bytes = self.take(n * 4)?;
                let pixels = bytes
                    .chunks_exact(4)
                    .map(|c| f32::from_bits(u32::from_le_bytes([c[0], c[1], c[2], c[3]])))
                    .collect();
                let image = Arc::new(GrayImage::new(width, height, pixels)?);
                FieldNode::Image {
                    image,
                    plane_to_world: self.transform()?,
                    size: [self.f64()?, self.f64()?],
                }
            }
            3 => FieldNode::Grid(Arc::new(self.grid()?)),
            t => return Err(enc_err(format!("unknown field tag {t}"))),
        })
    }
    fn groups(&mut self) -> ImplicitResult<Vec<FaceGroupId>> {
        let n = self.count(4)?;
        (0..n).map(|_| Ok(FaceGroupId(self.u32()?))).collect()
    }
    fn map(&mut self) -> ImplicitResult<ConformalMap> {
        let bad = |e: ImplicitError| enc_err(format!("conformal map: {e}"));
        Ok(match self.u8()? {
            0 => {
                let n = self.u32()?;
                let (cr, ca, rs, r0, r1) = (
                    self.f64()?,
                    self.f64()?,
                    self.f64()?,
                    self.f64()?,
                    self.f64()?,
                );
                CylindricalMap::new(n, cr, ca, rs, [r0, r1])
                    .map_err(bad)?
                    .into()
            }
            1 => {
                let (n, m) = (self.u32()?, self.u32()?);
                let (cr, rs, r0, r1) = (self.f64()?, self.f64()?, self.f64()?, self.f64()?);
                SphericalMap::new(n, m, cr, rs, [r0, r1])
                    .map_err(bad)?
                    .into()
            }
            2 => {
                let closed = match self.u8()? {
                    0 => false,
                    1 => true,
                    t => return Err(enc_err(format!("unknown closed flag {t}"))),
                };
                let cell = [self.f64()?, self.f64()?, self.f64()?];
                let radius = self.f64()?;
                let n = self.count(24)?;
                let pts: Vec<Point3> =
                    (0..n).map(|_| self.vec3()).collect::<ImplicitResult<_>>()?;
                SweepMap::new(&pts, closed, cell, radius)
                    .map_err(bad)?
                    .into()
            }
            t => return Err(enc_err(format!("unknown conformal map tag {t}"))),
        })
    }
    fn tpms_kind_mode(&mut self) -> ImplicitResult<LatticeKind> {
        let k = self.u8()?;
        let kind =
            TpmsKind::from_code(k).ok_or_else(|| enc_err(format!("unknown TPMS kind {k}")))?;
        let mode = match self.u8()? {
            0 => TpmsMode::Sheet,
            1 => TpmsMode::Network,
            2 => TpmsMode::NetworkInverse,
            t => return Err(enc_err(format!("unknown TPMS mode {t}"))),
        };
        Ok(LatticeKind::Tpms { kind, mode })
    }
    fn lattice(&mut self) -> ImplicitResult<LatticeNode> {
        let mut map = None;
        let kind = match self.u8()? {
            0 => self.tpms_kind_mode()?,
            3 => {
                let kind = self.tpms_kind_mode()?;
                map = Some(Arc::new(self.map()?));
                kind
            }
            1 => {
                let n = self.count(24)?;
                let nodes = (0..n).map(|_| self.vec3()).collect::<ImplicitResult<_>>()?;
                let n = self.count(8)?;
                let beams = (0..n)
                    .map(|_| Ok([self.u32()?, self.u32()?]))
                    .collect::<ImplicitResult<_>>()?;
                LatticeKind::Strut(Arc::new(UnitCell { nodes, beams }))
            }
            2 => {
                let n = self.count(24)?;
                let nodes = (0..n).map(|_| self.vec3()).collect::<ImplicitResult<_>>()?;
                let n = self.count(24)?;
                let beams = (0..n)
                    .map(|_| {
                        Ok(Beam {
                            a: self.u32()?,
                            b: self.u32()?,
                            r_a: self.f64()?,
                            r_b: self.f64()?,
                        })
                    })
                    .collect::<ImplicitResult<_>>()?;
                let ball_radius = match self.u8()? {
                    0 => None,
                    1 => Some(self.f64()?),
                    t => return Err(enc_err(format!("unknown ball tag {t}"))),
                };
                LatticeKind::Beams(Arc::new(BeamGraph {
                    nodes,
                    beams,
                    ball_radius,
                }))
            }
            t => return Err(enc_err(format!("unknown lattice tag {t}"))),
        };
        let cell = self.vec3()?;
        let frame = self.transform()?;
        let thickness = self.scalar()?;
        Ok(LatticeNode {
            kind,
            cell,
            frame,
            thickness,
            map,
        })
    }
    fn scalar(&mut self) -> ImplicitResult<Scalar> {
        Ok(match self.u8()? {
            0 => Scalar::Const(self.f64()?),
            1 => {
                let field = self.id()?;
                let input = [self.f64()?, self.f64()?];
                let output = [self.f64()?, self.f64()?];
                let curve = match self.u8()? {
                    0 => RampCurve::Linear,
                    1 => RampCurve::Smoothstep,
                    t => return Err(enc_err(format!("unknown ramp curve {t}"))),
                };
                Scalar::Field {
                    field,
                    ramp: Ramp {
                        input,
                        output,
                        curve,
                    },
                }
            }
            t => return Err(enc_err(format!("unknown scalar tag {t}"))),
        })
    }
}

pub(crate) fn decode(bytes: &[u8]) -> ImplicitResult<SdfGraph> {
    if bytes.len() < 8 + CHECKSUM_LEN || bytes[..4] != MAGIC_FILE {
        return Err(enc_err("not an AMGI graph (bad magic)"));
    }
    let (body, sum) = bytes.split_at(bytes.len() - CHECKSUM_LEN);
    if blake3::hash(body).as_bytes() != sum {
        return Err(enc_err("AMGI checksum mismatch"));
    }
    let mut r = R { b: body, pos: 4 };
    let version = r.u32()?;
    if version != VERSION {
        return Err(enc_err(format!(
            "unsupported AMGI version {version} (this build reads {VERSION})"
        )));
    }
    let n_payloads = r.u32()? as usize;
    let mut payloads: Vec<Arc<MeshSdf>> = Vec::with_capacity(n_payloads.min(1024));
    for _ in 0..n_payloads {
        let band = r.f64()?;
        let len = usize::try_from(r.u64()?).map_err(|_| enc_err("payload too large"))?;
        let mesh = MeshBody::read_binary(r.take(len)?)?;
        let spatial = MeshSpatial::build(
            mesh.mesh().clone(),
            &BvhOpts::default(),
            &JobCtx::detached(),
        )?;
        payloads.push(Arc::new(MeshSdf::new(Arc::new(spatial), band)));
    }
    let n_nodes = r.u32()? as usize;
    let root = r.id()?;
    let mut b = GraphBuilder::new();
    for i in 0..n_nodes {
        let node = match r.u8()? {
            0 => Node::Prim(match r.u8()? {
                0 => Primitive::Sphere { r: r.f64()? },
                1 => Primitive::Box {
                    half: r.vec3()?,
                    corner_r: r.f64()?,
                },
                2 => Primitive::Cylinder {
                    r: r.f64()?,
                    half_h: r.f64()?,
                },
                3 => Primitive::Capsule {
                    a: r.vec3()?,
                    b: r.vec3()?,
                    r: r.f64()?,
                },
                4 => Primitive::Cone {
                    r0: r.f64()?,
                    r1: r.f64()?,
                    h: r.f64()?,
                },
                5 => Primitive::Torus {
                    major: r.f64()?,
                    minor: r.f64()?,
                },
                6 => Primitive::HalfSpace {
                    normal: r.vec3()?,
                    offset: r.f64()?,
                },
                t => return Err(enc_err(format!("unknown primitive tag {t}"))),
            }),
            1 => {
                let child = r.id()?;
                let mut m = [0.0; 9];
                for v in &mut m {
                    *v = r.f64()?;
                }
                let translation: Point3 = r.vec3()?;
                Node::Xform {
                    child,
                    xf: Similarity {
                        rigid: Transform {
                            matrix3: Mat3::from_cols_array(&m),
                            translation,
                        },
                        scale: r.f64()?,
                    },
                }
            }
            2 => {
                let op = match r.u8()? {
                    0 => BoolOp::Union,
                    1 => BoolOp::Difference,
                    2 => BoolOp::Intersection,
                    t => return Err(enc_err(format!("unknown boolean tag {t}"))),
                };
                Node::Bool {
                    op,
                    a: r.id()?,
                    b: r.id()?,
                    blend: r.f64()?,
                }
            }
            3 => Node::Offset {
                child: r.id()?,
                distance: r.scalar()?,
            },
            4 => {
                let child = r.id()?;
                let thickness = r.scalar()?;
                let side = match r.u8()? {
                    0 => ShellSide::Inside,
                    1 => ShellSide::Outside,
                    2 => ShellSide::Both,
                    t => return Err(enc_err(format!("unknown shell side {t}"))),
                };
                Node::Shell {
                    child,
                    thickness,
                    side,
                }
            }
            5 => {
                let k = r.u32()? as usize;
                let m = payloads
                    .get(k)
                    .ok_or_else(|| enc_err(format!("payload {k} does not exist")))?;
                Node::MeshSdf(m.clone())
            }
            6 => Node::Lattice(r.lattice()?),
            8 => Node::Grid(Arc::new(r.grid()?)),
            9 => Node::Field(r.field()?),
            7 => {
                let lattice = r.id()?;
                let body = r.id()?;
                let skin = match r.u8()? {
                    0 => None,
                    1 => Some(Skin {
                        thickness: r.scalar()?,
                        open_groups: r.groups()?,
                    }),
                    t => return Err(enc_err(format!("unknown skin tag {t}"))),
                };
                let n = r.count(12)?;
                let solid_regions = (0..n)
                    .map(|_| {
                        Ok(SolidRegion {
                            groups: r.groups()?,
                            distance: r.f64()?,
                        })
                    })
                    .collect::<ImplicitResult<_>>()?;
                Node::InBody {
                    lattice,
                    body,
                    skin,
                    solid_regions,
                }
            }
            t => return Err(enc_err(format!("unknown node tag {t}"))),
        };
        let id = b.add(node)?;
        debug_assert_eq!(id.0 as usize, i);
    }
    if r.pos != body.len() {
        return Err(enc_err("trailing bytes after the AMGI graph"));
    }
    b.finish(root)
}
