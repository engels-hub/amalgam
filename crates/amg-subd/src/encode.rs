//! `AMGS` v1: the binary encoding of a [`SubdCage`] (note §1).
//!
//! Little-endian, f64 positions bit-exact, elements in ascending id order:
//!
//! ```text
//! "AMGS" | u32 version = 1
//! u8 boundary | u8 crease | u8 triangles | u8 0
//! u32 vertex slots | u32 edge slots | u32 face slots          (the id counters)
//! u32 n | n × (u32 id, f64 x, f64 y, f64 z, f32 sharpness, u8 flags (bit 0 frozen))
//! u32 n | n × (u32 id, u32 v0, u32 v1, f32 sharpness)
//! u32 n | n × (u32 id, u32 k, k × u32 vertex id)
//! u8 symmetry kind (0 none, 1 mirror, 2 circular)
//!    mirror:   12 × f64 (plane origin, x, y, normal)
//!    circular: 6 × f64 (axis origin, direction), u32 segments
//!    then u32 orbits | per orbit u32 k, k × u32 vertex id
//! 32 bytes blake3 of everything above
//! ```
//!
//! [`SubdCage::content_hash`] is blake3 over the whole encoding, so equal cages hash equal on
//! every machine and thread count.

use std::collections::HashSet;

use amg_core::{Dir3, Plane, Point3, Ray3, Tolerance, Vec3};
use smallvec::SmallVec;

use crate::SHARPNESS_INFINITE;
use crate::cage::{DEdge, DVert, Draft, EdgeId, SubdCage, VertId};
use crate::error::{SubdError, SubdResult};
use crate::options::{BoundaryInterp, CreaseMethod, SubdOptions, TriangleRule};
use crate::symmetry::{Symmetry, SymmetryKind};

const MAGIC: &[u8; 4] = b"AMGS";
const VERSION: u32 = 1;
const CHECKSUM_LEN: usize = 32;

struct Writer(Vec<u8>);

impl Writer {
    fn u8(&mut self, v: u8) {
        self.0.push(v);
    }
    fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.0.extend_from_slice(&v.to_bits().to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.0.extend_from_slice(&v.to_bits().to_le_bytes());
    }
    fn vec3(&mut self, v: Vec3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }
    fn len(&mut self, n: usize) {
        self.u32(n as u32);
    }
}

pub(crate) fn encode(c: &SubdCage) -> Vec<u8> {
    let mut w = Writer(Vec::with_capacity(
        64 + 40 * c.verts.len() + 32 * c.faces.len(),
    ));
    w.0.extend_from_slice(MAGIC);
    w.u32(VERSION);
    w.u8(match c.opts.boundary {
        BoundaryInterp::EdgeOnly => 0,
        BoundaryInterp::EdgeAndCorner => 1,
    });
    w.u8(match c.opts.crease {
        CreaseMethod::Uniform => 0,
        CreaseMethod::Chaikin => 1,
    });
    w.u8(match c.opts.triangles {
        TriangleRule::Catmark => 0,
        TriangleRule::Smooth => 1,
    });
    w.u8(0);
    w.len(c.verts.len());
    w.len(c.edges.len());
    w.len(c.faces.len());

    w.len(c.vertex_count());
    for (i, v) in c.verts.iter().enumerate() {
        if let Some(v) = v {
            w.u32(i as u32);
            w.vec3(v.pos);
            w.f32(v.sharpness);
            w.u8(u8::from(v.frozen));
        }
    }
    w.len(c.edge_count());
    for (i, e) in c.edges.iter().enumerate() {
        if let Some(e) = e {
            w.u32(i as u32);
            w.u32(e.v[0].0);
            w.u32(e.v[1].0);
            w.f32(e.sharpness);
        }
    }
    w.len(c.face_count());
    for (i, f) in c.faces.iter().enumerate() {
        if let Some(f) = f {
            w.u32(i as u32);
            w.len(f.verts.len());
            for v in &f.verts {
                w.u32(v.0);
            }
        }
    }
    match &c.symmetry {
        None => w.u8(0),
        Some(s) => {
            match &s.kind {
                SymmetryKind::Mirror(p) => {
                    w.u8(1);
                    w.vec3(p.origin);
                    w.vec3(p.x.get());
                    w.vec3(p.y.get());
                    w.vec3(p.normal.get());
                }
                SymmetryKind::Circular { axis, segments } => {
                    w.u8(2);
                    w.vec3(axis.origin);
                    w.vec3(axis.dir.get());
                    w.u32(*segments);
                }
            }
            w.len(s.orbits.len());
            for o in &s.orbits {
                w.len(o.len());
                for v in o {
                    w.u32(v.0);
                }
            }
        }
    }
    let sum = blake3::hash(&w.0);
    w.0.extend_from_slice(sum.as_bytes());
    w.0
}

fn err(msg: impl Into<String>) -> SubdError {
    SubdError::Encoding(msg.into())
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> SubdResult<&[u8]> {
        if self.b.len() - self.at < n {
            return Err(err("truncated"));
        }
        let s = &self.b[self.at..self.at + n];
        self.at += n;
        Ok(s)
    }
    fn arr<const N: usize>(&mut self) -> SubdResult<[u8; N]> {
        let mut a = [0u8; N];
        a.copy_from_slice(self.take(N)?);
        Ok(a)
    }
    fn u8(&mut self) -> SubdResult<u8> {
        Ok(self.arr::<1>()?[0])
    }
    fn u32(&mut self) -> SubdResult<u32> {
        Ok(u32::from_le_bytes(self.arr()?))
    }
    fn f32(&mut self) -> SubdResult<f32> {
        Ok(f32::from_bits(u32::from_le_bytes(self.arr()?)))
    }
    fn f64(&mut self) -> SubdResult<f64> {
        Ok(f64::from_bits(u64::from_le_bytes(self.arr()?)))
    }
    fn vec3(&mut self) -> SubdResult<Vec3> {
        Ok(Vec3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn dir(&mut self) -> SubdResult<Dir3> {
        Dir3::new(self.vec3()?, &Tolerance::DEFAULT).ok_or_else(|| err("zero direction"))
    }
    /// A count of records of at least `min_size` bytes each, checked against the rest.
    fn count(&mut self, min_size: usize) -> SubdResult<usize> {
        let n = self.u32()? as usize;
        if n.saturating_mul(min_size) > self.b.len() - self.at {
            return Err(err("count exceeds the data"));
        }
        Ok(n)
    }
}

fn sharpness(s: f32) -> SubdResult<f32> {
    if (0.0..=SHARPNESS_INFINITE).contains(&s) {
        Ok(s)
    } else {
        Err(err(format!("sharpness {s} out of range")))
    }
}

/// Upper bound on a slot (id) counter for `live` elements: deleted ids cost memory in the
/// arenas, so a crafted counter must not be able to ask for gigabytes.
fn max_slots(live: usize) -> usize {
    live.saturating_mul(64).saturating_add(1 << 22)
}

/// Ascending, unique, below the slot count.
fn check_id(id: u32, prev: &mut Option<u32>, slots: usize, what: &str) -> SubdResult<usize> {
    if id as usize >= slots || prev.is_some_and(|p| id <= p) {
        return Err(err(format!("bad {what} id {id}")));
    }
    *prev = Some(id);
    Ok(id as usize)
}

pub(crate) fn decode(bytes: &[u8]) -> SubdResult<SubdCage> {
    if bytes.len() < MAGIC.len() + 4 + CHECKSUM_LEN {
        return Err(err("truncated"));
    }
    if &bytes[..4] != MAGIC {
        return Err(err("not an AMGS cage (bad magic)"));
    }
    let (body, sum) = bytes.split_at(bytes.len() - CHECKSUM_LEN);
    if blake3::hash(body).as_bytes() != sum {
        return Err(err("checksum mismatch"));
    }
    let mut r = Reader { b: body, at: 4 };
    let version = r.u32()?;
    if version != VERSION {
        return Err(err(format!("unsupported version {version}")));
    }
    let boundary = match r.u8()? {
        0 => BoundaryInterp::EdgeOnly,
        1 => BoundaryInterp::EdgeAndCorner,
        b => return Err(err(format!("bad boundary option {b}"))),
    };
    let crease = match r.u8()? {
        0 => CreaseMethod::Uniform,
        1 => CreaseMethod::Chaikin,
        b => return Err(err(format!("bad crease option {b}"))),
    };
    let triangles = match r.u8()? {
        0 => TriangleRule::Catmark,
        1 => TriangleRule::Smooth,
        b => return Err(err(format!("bad triangle option {b}"))),
    };
    if r.u8()? != 0 {
        return Err(err("bad reserved byte"));
    }
    let opts = SubdOptions {
        boundary,
        crease,
        triangles,
    };
    let slots = [r.u32()? as usize, r.u32()? as usize, r.u32()? as usize];
    let mut d = Draft::new(opts);

    let n = r.count(33)?;
    if slots[0] < n || slots[0] > max_slots(n) {
        return Err(err("bad vertex slot count"));
    }
    d.verts = vec![None; slots[0]];
    let mut prev = None;
    for _ in 0..n {
        let id = check_id(r.u32()?, &mut prev, slots[0], "vertex")?;
        let pos: Point3 = r.vec3()?;
        let s = sharpness(r.f32()?)?;
        let flags = r.u8()?;
        if flags > 1 {
            return Err(err("bad vertex flags"));
        }
        d.verts[id] = Some(DVert {
            pos,
            sharpness: s,
            frozen: flags == 1,
        });
    }

    let n = r.count(16)?;
    if slots[1] < n || slots[1] > max_slots(n) {
        return Err(err("bad edge slot count"));
    }
    let mut edges: Vec<Option<DEdge>> = vec![None; slots[1]];
    let mut prev = None;
    let live = |v: u32, d: &Draft| matches!(d.verts.get(v as usize), Some(Some(_)));
    for _ in 0..n {
        let id = check_id(r.u32()?, &mut prev, slots[1], "edge")?;
        let (a, b) = (r.u32()?, r.u32()?);
        let s = sharpness(r.f32()?)?;
        if !live(a, &d) || !live(b, &d) || a == b {
            return Err(err(format!("edge {id} has bad vertices")));
        }
        edges[id] = Some(DEdge {
            v: [VertId(a), VertId(b)],
            sharpness: s,
        });
    }

    let n = r.count(8)?;
    if slots[2] < n || slots[2] > max_slots(n) {
        return Err(err("bad face slot count"));
    }
    let mut faces: Vec<Option<SmallVec<[VertId; 4]>>> = vec![None; slots[2]];
    let mut prev = None;
    for _ in 0..n {
        let id = check_id(r.u32()?, &mut prev, slots[2], "face")?;
        let k = r.count(4)?;
        let mut f = SmallVec::with_capacity(k);
        for _ in 0..k {
            let v = r.u32()?;
            if !live(v, &d) {
                return Err(err(format!("face {id} has a bad vertex")));
            }
            f.push(VertId(v));
        }
        faces[id] = Some(f);
    }

    let symmetry = match r.u8()? {
        0 => None,
        k @ (1 | 2) => {
            let kind = if k == 1 {
                SymmetryKind::Mirror(Plane {
                    origin: r.vec3()?,
                    x: r.dir()?,
                    y: r.dir()?,
                    normal: r.dir()?,
                })
            } else {
                let origin = r.vec3()?;
                let dir = r.dir()?;
                SymmetryKind::Circular {
                    axis: Ray3 { origin, dir },
                    segments: r.u32()?,
                }
            };
            let n = r.count(4)?;
            let mut orbits = Vec::with_capacity(n);
            for _ in 0..n {
                let k = r.count(4)?;
                let mut o = Vec::with_capacity(k);
                for _ in 0..k {
                    let v = r.u32()?;
                    if !live(v, &d) {
                        return Err(err("symmetry orbit has a bad vertex"));
                    }
                    o.push(VertId(v));
                }
                orbits.push(o);
            }
            Some(Symmetry::new(kind, orbits))
        }
        k => return Err(err(format!("bad symmetry kind {k}"))),
    };
    if r.at != body.len() {
        return Err(err("trailing bytes"));
    }

    // Rebuild the draft: edges with their stored ids, faces in id order. Every face side must
    // be a stored edge and every stored edge must be used.
    let mut pairs_seen = HashSet::new();
    for (i, e) in edges.iter().enumerate() {
        if let Some(e) = e {
            let p = (e.v[0].0.min(e.v[1].0), e.v[0].0.max(e.v[1].0));
            if !pairs_seen.insert(p) {
                return Err(err(format!("duplicate edge {i}")));
            }
        }
    }
    d.install_edges(edges);
    for f in faces.into_iter() {
        match f {
            Some(f) => {
                for (i, &v) in f.iter().enumerate() {
                    if d.find_edge(v, f[(i + 1) % f.len()]).is_none() {
                        return Err(err("face side without an edge record"));
                    }
                }
                d.push_face(f)?;
            }
            None => d.push_face_slot(),
        }
    }
    if let Some(e) = d.unused_edge() {
        return Err(err(format!("edge {} is not used by a face", e.0)));
    }
    d.symmetry = symmetry;
    // Decoding checks topology; only exactly coincident edge ends count as zero length.
    let tol = Tolerance {
        linear: 0.0,
        angular: 0.0,
    };
    d.assemble(&tol)
}

impl Draft {
    /// Installs decoded edges with their ids (no uses yet).
    fn install_edges(&mut self, edges: Vec<Option<DEdge>>) {
        self.reset_edges(edges);
    }

    /// Appends face `verts` at the next face slot (edges must exist).
    fn push_face(&mut self, verts: SmallVec<[VertId; 4]>) -> SubdResult<()> {
        self.add_face(&verts).map(|_| ())
    }

    fn push_face_slot(&mut self) {
        self.faces.push(None);
    }

    fn unused_edge(&self) -> Option<EdgeId> {
        self.first_unused_edge()
    }
}
