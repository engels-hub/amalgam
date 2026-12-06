//! The polygon control cage (S09 FRM-01, note §1): n-gon half-edge mesh with stable,
//! never-reused ids, sharpness and freeze tags.
//!
//! Storage: id-indexed arenas with tombstones (`Option` slots) for vertices, edges and faces;
//! the slot count is the id counter, so a new element always gets a fresh id. Half-edges are
//! derived: edge `e` owns half-edges `2e` (from `v[0]` to `v[1]`) and `2e + 1` (back), so
//! `twin(h) = h ^ 1`. Every cage is assembled through [`Draft::assemble`], which validates
//! and links the half-edges; that keeps one code path for construction, edits and decoding.

use std::collections::HashMap;

use amg_core::{Aabb3, Point3, Tolerance};
use smallvec::SmallVec;

use crate::SHARPNESS_INFINITE;
use crate::error::{SubdError, SubdResult};
use crate::options::SubdOptions;
use crate::symmetry::Symmetry;

/// Marker for "no element" in the internal index arrays.
pub(crate) const NONE: u32 = u32::MAX;

/// Stable vertex id: never reused within a cage, persisted in the encoding.
#[derive(
    Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub struct VertId(pub u32);

/// Stable edge id: never reused within a cage, persisted in the encoding.
#[derive(
    Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub struct EdgeId(pub u32);

/// Stable face id: never reused within a cage, persisted in the encoding.
#[derive(
    Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub struct FaceId(pub u32);

/// Half-edge id, `2·edge + side` (side 0 runs from the edge's first vertex to its second).
/// Valid within one cage only; not persisted.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct HalfEdgeId(pub u32);

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct VertRec {
    pub pos: Point3,
    pub sharpness: f32,
    pub frozen: bool,
    /// First outgoing half-edge of the CCW fan (OpenSubdiv order: the one in the lowest face
    /// for an interior vertex, the leading boundary edge's for a boundary vertex).
    pub he: u32,
    pub valence: u32,
    pub boundary: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct EdgeRec {
    pub v: [VertId; 2],
    pub sharpness: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FaceRec {
    pub verts: SmallVec<[VertId; 4]>,
    /// Half-edge from `verts[0]` to `verts[1]`.
    pub he: u32,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub(crate) struct HalfEdge {
    pub origin: u32,
    pub face: u32,
    pub next: u32,
    pub prev: u32,
}

impl HalfEdge {
    const DEAD: HalfEdge = HalfEdge {
        origin: NONE,
        face: NONE,
        next: NONE,
        prev: NONE,
    };
}

/// Polygon control cage: 2-manifold with boundary, consistently oriented. Immutable;
/// `Clone` is a deep copy, share it as `Arc<SubdCage>`. `Send + Sync`.
#[derive(Clone, Debug, PartialEq)]
pub struct SubdCage {
    pub(crate) opts: SubdOptions,
    pub(crate) verts: Vec<Option<VertRec>>,
    pub(crate) edges: Vec<Option<EdgeRec>>,
    pub(crate) faces: Vec<Option<FaceRec>>,
    pub(crate) hes: Vec<HalfEdge>,
    pub(crate) symmetry: Option<Symmetry>,
    pub(crate) counts: [usize; 3],
}

fn check_sharpness(s: f32) -> SubdResult<f32> {
    if (0.0..=SHARPNESS_INFINITE).contains(&s) {
        Ok(s)
    } else {
        Err(SubdError::InvalidSelection(format!(
            "sharpness {s} is outside [0, {SHARPNESS_INFINITE}]"
        )))
    }
}

impl SubdCage {
    /// Faces as vertex-index lists (CCW seen from outside). Validates (manifold, orientation,
    /// no repeated vertex in a face, no zero-length edge within `tol.linear`).
    ///
    /// Vertex `i` gets `VertId(i)` and face `i` gets `FaceId(i)`; edges are numbered in order
    /// of first appearance (faces in order, corners in order). Every position must be used by
    /// a face.
    pub fn from_polygons(
        positions: &[Point3],
        faces: &[Vec<u32>],
        opts: SubdOptions,
        tol: &Tolerance,
    ) -> SubdResult<SubdCage> {
        let mut b = CageBuilder::new(opts);
        for &p in positions {
            b.vertex(p);
        }
        let mut ids: SmallVec<[VertId; 8]> = SmallVec::new();
        for f in faces {
            ids.clear();
            for &i in f {
                if i as usize >= positions.len() {
                    return Err(SubdError::Missing(format!("vertex index {i}")));
                }
                ids.push(VertId(i));
            }
            b.face(&ids)?;
        }
        b.finish(tol)
    }

    /// A cage without elements: the payload of [`crate::SubdMesh::empty`] (placeholder Form
    /// bodies of old documents). Never produced by validation, which refuses empty cages.
    pub(crate) fn empty(opts: SubdOptions) -> SubdCage {
        SubdCage {
            opts,
            verts: Vec::new(),
            edges: Vec::new(),
            faces: Vec::new(),
            hes: Vec::new(),
            symmetry: None,
            counts: [0; 3],
        }
    }

    /// The subdivision options.
    pub fn options(&self) -> SubdOptions {
        self.opts
    }

    /// Number of live vertices.
    pub fn vertex_count(&self) -> usize {
        self.counts[0]
    }

    /// Number of live edges.
    pub fn edge_count(&self) -> usize {
        self.counts[1]
    }

    /// Number of live faces.
    pub fn face_count(&self) -> usize {
        self.counts[2]
    }

    /// Live vertices in ascending id order.
    pub fn vertices(&self) -> impl Iterator<Item = VertId> + '_ {
        live_ids(&self.verts).map(VertId)
    }

    /// Live edges in ascending id order.
    pub fn edges(&self) -> impl Iterator<Item = EdgeId> + '_ {
        live_ids(&self.edges).map(EdgeId)
    }

    /// Live faces in ascending id order.
    pub fn faces(&self) -> impl Iterator<Item = FaceId> + '_ {
        live_ids(&self.faces).map(FaceId)
    }

    /// The next ids this cage would hand out: `[vertex, edge, face]` (all ids so far are
    /// below these, live or deleted).
    pub fn id_counters(&self) -> [u32; 3] {
        [
            self.verts.len() as u32,
            self.edges.len() as u32,
            self.faces.len() as u32,
        ]
    }

    /// True if `v` is a live vertex.
    pub fn contains_vertex(&self, v: VertId) -> bool {
        self.verts.get(v.0 as usize).is_some_and(Option::is_some)
    }

    /// True if `e` is a live edge.
    pub fn contains_edge(&self, e: EdgeId) -> bool {
        self.edges.get(e.0 as usize).is_some_and(Option::is_some)
    }

    /// True if `f` is a live face.
    pub fn contains_face(&self, f: FaceId) -> bool {
        self.faces.get(f.0 as usize).is_some_and(Option::is_some)
    }

    pub(crate) fn vert(&self, v: VertId) -> &VertRec {
        match self.verts.get(v.0 as usize) {
            Some(Some(r)) => r,
            _ => panic!("{v:?} is not in this cage"),
        }
    }

    pub(crate) fn edge(&self, e: EdgeId) -> &EdgeRec {
        match self.edges.get(e.0 as usize) {
            Some(Some(r)) => r,
            _ => panic!("{e:?} is not in this cage"),
        }
    }

    pub(crate) fn face(&self, f: FaceId) -> &FaceRec {
        match self.faces.get(f.0 as usize) {
            Some(Some(r)) => r,
            _ => panic!("{f:?} is not in this cage"),
        }
    }

    /// Position of `v`. Panics if `v` is not in the cage.
    pub fn position(&self, v: VertId) -> Point3 {
        self.vert(v).pos
    }

    /// Vertices of `f` in CCW order. Panics if `f` is not in the cage.
    pub fn face_vertices(&self, f: FaceId) -> SmallVec<[VertId; 4]> {
        self.face(f).verts.clone()
    }

    /// Edges of `f`: edge `i` runs from vertex `i` to vertex `i + 1`. Panics if `f` is not in
    /// the cage.
    pub fn face_edges(&self, f: FaceId) -> SmallVec<[EdgeId; 4]> {
        let start = self.face(f).he;
        let mut out = SmallVec::new();
        let mut h = start;
        loop {
            out.push(EdgeId(h >> 1));
            h = self.hes[h as usize].next;
            if h == start {
                return out;
            }
        }
    }

    /// The two vertices of `e`. Panics if `e` is not in the cage.
    pub fn edge_vertices(&self, e: EdgeId) -> [VertId; 2] {
        self.edge(e).v
    }

    /// `[left, right]` faces of `e` walking from its first vertex to its second (left is the
    /// face whose CCW boundary runs that way); one `None` = boundary edge.
    pub fn edge_faces(&self, e: EdgeId) -> [Option<FaceId>; 2] {
        let _ = self.edge(e);
        let f = |h: usize| {
            let f = self.hes[h].face;
            (f != NONE).then_some(FaceId(f))
        };
        [f(2 * e.0 as usize), f(2 * e.0 as usize + 1)]
    }

    /// The edge between `a` and `b`, if any.
    pub fn find_edge(&self, a: VertId, b: VertId) -> Option<EdgeId> {
        if !self.contains_vertex(a) || !self.contains_vertex(b) {
            return None;
        }
        self.vertex_edges(a).into_iter().find(|&e| {
            let v = self.edge(e).v;
            (v[0] == a && v[1] == b) || (v[0] == b && v[1] == a)
        })
    }

    /// Calls `visit(outgoing half-edge, face of it or NONE)` around `v` in CCW order; the
    /// trailing boundary edge of a boundary vertex is reported with face `NONE`.
    pub(crate) fn walk_fan(&self, v: VertId, mut visit: impl FnMut(u32, u32)) {
        let start = self.vert(v).he;
        let mut h = start;
        loop {
            visit(h, self.hes[h as usize].face);
            let p = self.hes[h as usize].prev;
            let t = p ^ 1;
            if self.hes[t as usize].face == NONE {
                visit(t, NONE);
                return;
            }
            h = t;
            if h == start {
                return;
            }
        }
    }

    /// Edges around `v` in CCW fan order (seen from outside), starting as OpenSubdiv does: at
    /// the lowest face for an interior vertex, at the leading boundary edge for a boundary
    /// vertex. Panics if `v` is not in the cage.
    pub fn vertex_edges(&self, v: VertId) -> SmallVec<[EdgeId; 6]> {
        let mut out = SmallVec::new();
        self.walk_fan(v, |h, _| out.push(EdgeId(h >> 1)));
        out
    }

    /// Faces around `v` in the same CCW order as [`SubdCage::vertex_edges`] (face `i` lies
    /// between edges `i` and `i + 1`). Panics if `v` is not in the cage.
    pub fn vertex_faces(&self, v: VertId) -> SmallVec<[FaceId; 6]> {
        let mut out = SmallVec::new();
        self.walk_fan(v, |_, f| {
            if f != NONE {
                out.push(FaceId(f));
            }
        });
        out
    }

    /// Number of edges at `v`. Panics if `v` is not in the cage.
    pub fn valence(&self, v: VertId) -> usize {
        self.vert(v).valence as usize
    }

    /// True if `v` lies on a boundary loop. Panics if `v` is not in the cage.
    pub fn is_boundary_vertex(&self, v: VertId) -> bool {
        self.vert(v).boundary
    }

    /// Boundary loops, each in walking order (the face is on the left of the walk's twin,
    /// i.e. the loop runs CW seen from outside); loops ordered by their lowest half-edge.
    pub fn boundary_loops(&self) -> Vec<Vec<EdgeId>> {
        let mut seen = vec![false; self.hes.len()];
        let mut loops = Vec::new();
        for (h, he) in self.hes.iter().enumerate() {
            if he.origin == NONE || he.face != NONE || seen[h] {
                continue;
            }
            let mut lp = Vec::new();
            let mut c = h as u32;
            while !seen[c as usize] {
                seen[c as usize] = true;
                lp.push(EdgeId(c >> 1));
                c = self.hes[c as usize].next;
            }
            loops.push(lp);
        }
        loops
    }

    /// True if the cage has no boundary.
    pub fn is_closed(&self) -> bool {
        !self.hes.iter().any(|h| h.origin != NONE && h.face == NONE)
    }

    /// Sharpness of `e` as authored (boundary edges are infinitely sharp during refinement
    /// whatever this says). Panics if `e` is not in the cage.
    pub fn edge_sharpness(&self, e: EdgeId) -> f32 {
        self.edge(e).sharpness
    }

    /// Corner sharpness of `v` as authored. Panics if `v` is not in the cage.
    pub fn vertex_sharpness(&self, v: VertId) -> f32 {
        self.vert(v).sharpness
    }

    /// Fusion "Freeze" flag. Panics if `v` is not in the cage.
    pub fn is_frozen(&self, v: VertId) -> bool {
        self.vert(v).frozen
    }

    /// The symmetry map, if any (FRM-05).
    pub fn symmetry(&self) -> Option<&Symmetry> {
        self.symmetry.as_ref()
    }

    /// Bounding box of the control points.
    pub fn bbox(&self) -> Aabb3 {
        Aabb3::from_points(self.verts.iter().flatten().map(|v| v.pos))
    }

    /// Copy with some vertices moved. Topology and tags are unchanged, so stencil tables stay
    /// valid. Fails with `Missing` for an unknown vertex and `Degenerate` for a non-finite
    /// position.
    pub fn with_positions(&self, moved: &[(VertId, Point3)]) -> SubdResult<SubdCage> {
        let mut c = self.clone();
        for &(v, p) in moved {
            let Some(Some(r)) = c.verts.get_mut(v.0 as usize) else {
                return Err(SubdError::Missing(format!("{v:?}")));
            };
            if !p.is_finite() {
                return Err(SubdError::Degenerate(format!(
                    "position of {v:?} is not finite"
                )));
            }
            r.pos = p;
        }
        Ok(c)
    }

    /// Copy with the sharpness of `edges` set to `s` in `[0, SHARPNESS_INFINITE]`.
    pub fn with_edge_sharpness(&self, edges: &[EdgeId], s: f32) -> SubdResult<SubdCage> {
        let s = check_sharpness(s)?;
        let mut c = self.clone();
        for &e in edges {
            let Some(Some(r)) = c.edges.get_mut(e.0 as usize) else {
                return Err(SubdError::Missing(format!("{e:?}")));
            };
            r.sharpness = s;
        }
        Ok(c)
    }

    /// Copy with the corner sharpness of `verts` set to `s` in `[0, SHARPNESS_INFINITE]`.
    pub fn with_vertex_sharpness(&self, verts: &[VertId], s: f32) -> SubdResult<SubdCage> {
        let s = check_sharpness(s)?;
        let mut c = self.clone();
        for &v in verts {
            let Some(Some(r)) = c.verts.get_mut(v.0 as usize) else {
                return Err(SubdError::Missing(format!("{v:?}")));
            };
            r.sharpness = s;
        }
        Ok(c)
    }

    /// Copy with the freeze flag of `verts` set; ids not in the cage are ignored.
    pub fn with_frozen(&self, verts: &[VertId], frozen: bool) -> SubdCage {
        let mut c = self.clone();
        for &v in verts {
            if let Some(Some(r)) = c.verts.get_mut(v.0 as usize) {
                r.frozen = frozen;
            }
        }
        c
    }

    /// True if `other` has the same options, topology (ids, face vertex lists, edges) and
    /// sharpness tags, so stencil tables can be reused. Positions, freeze flags and symmetry
    /// are ignored.
    pub fn same_topology(&self, other: &SubdCage) -> bool {
        self.opts == other.opts
            && self.faces.len() == other.faces.len()
            && self.edges == other.edges
            && self.faces == other.faces
            && self.verts.len() == other.verts.len()
            && self
                .verts
                .iter()
                .zip(&other.verts)
                .all(|(a, b)| match (a, b) {
                    (None, None) => true,
                    (Some(a), Some(b)) => a.sharpness.to_bits() == b.sharpness.to_bits(),
                    _ => false,
                })
    }

    /// blake3 over the `AMGS` encoding.
    pub fn content_hash(&self) -> [u8; 32] {
        *blake3::hash(&crate::encode::encode(self)).as_bytes()
    }

    /// Writes the `AMGS` v1 encoding (checksummed; layout in the `encode` module docs).
    pub fn write_binary<W: std::io::Write>(&self, mut w: W) -> std::io::Result<()> {
        w.write_all(&crate::encode::encode(self))
    }

    /// Reads and validates an `AMGS` encoding. Damaged bytes fail with
    /// [`SubdError::Encoding`]; a well-formed but invalid cage with the validation error.
    pub fn read_binary<R: std::io::Read>(mut r: R) -> SubdResult<SubdCage> {
        let mut bytes = Vec::new();
        r.read_to_end(&mut bytes)
            .map_err(|e| SubdError::Encoding(e.to_string()))?;
        crate::encode::decode(&bytes)
    }

    pub(crate) fn halfedge(&self, h: u32) -> &HalfEdge {
        &self.hes[h as usize]
    }

    /// The two half-edges of `e`: `[v0 → v1, v1 → v0]`.
    pub fn edge_halfedges(&self, e: EdgeId) -> [HalfEdgeId; 2] {
        let _ = self.edge(e);
        [HalfEdgeId(2 * e.0), HalfEdgeId(2 * e.0 + 1)]
    }

    /// Origin vertex of `h`.
    pub fn halfedge_origin(&self, h: HalfEdgeId) -> VertId {
        VertId(self.halfedge(h.0).origin)
    }

    /// Face on the left of `h`, `None` on the boundary.
    pub fn halfedge_face(&self, h: HalfEdgeId) -> Option<FaceId> {
        let f = self.halfedge(h.0).face;
        (f != NONE).then_some(FaceId(f))
    }

    /// Next half-edge around the face (or along the boundary loop).
    pub fn halfedge_next(&self, h: HalfEdgeId) -> HalfEdgeId {
        HalfEdgeId(self.halfedge(h.0).next)
    }

    /// Previous half-edge around the face (or along the boundary loop).
    pub fn halfedge_prev(&self, h: HalfEdgeId) -> HalfEdgeId {
        HalfEdgeId(self.halfedge(h.0).prev)
    }

    /// Opposite half-edge.
    pub fn halfedge_twin(&self, h: HalfEdgeId) -> HalfEdgeId {
        HalfEdgeId(h.0 ^ 1)
    }
}

fn live_ids<T>(v: &[Option<T>]) -> impl Iterator<Item = u32> + '_ {
    v.iter()
        .enumerate()
        .filter(|(_, r)| r.is_some())
        .map(|(i, _)| i as u32)
}

/// For tests and primitives: incremental construction with explicit ids.
#[derive(Debug)]
pub struct CageBuilder {
    draft: Draft,
}

impl CageBuilder {
    /// Empty builder.
    pub fn new(opts: SubdOptions) -> Self {
        CageBuilder {
            draft: Draft::new(opts),
        }
    }

    /// Adds a vertex; ids count up from 0.
    pub fn vertex(&mut self, p: Point3) -> VertId {
        self.draft.add_vertex(p)
    }

    /// Adds a face (vertices CCW seen from outside); ids count up from 0. Edges are created
    /// on first use and shared with later faces.
    pub fn face(&mut self, verts: &[VertId]) -> SubdResult<FaceId> {
        self.draft.add_face(verts)
    }

    /// Sets the sharpness of the (existing) edge between `a` and `b`.
    pub fn crease(&mut self, a: VertId, b: VertId, s: f32) -> SubdResult<EdgeId> {
        let s = check_sharpness(s)?;
        let e = self
            .draft
            .find_edge(a, b)
            .ok_or_else(|| SubdError::Missing(format!("edge {a:?}-{b:?}")))?;
        if let Some(Some(r)) = self.draft.edges.get_mut(e.0 as usize) {
            r.sharpness = s;
        }
        Ok(e)
    }

    /// Sets the corner sharpness of `v`.
    pub fn corner(&mut self, v: VertId, s: f32) -> SubdResult<()> {
        let s = check_sharpness(s)?;
        match self.draft.verts.get_mut(v.0 as usize) {
            Some(Some(r)) => {
                r.sharpness = s;
                Ok(())
            }
            _ => Err(SubdError::Missing(format!("{v:?}"))),
        }
    }

    /// Validates and builds the cage.
    pub fn finish(self, tol: &Tolerance) -> SubdResult<SubdCage> {
        self.draft.assemble(tol)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DVert {
    pub pos: Point3,
    pub sharpness: f32,
    pub frozen: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DEdge {
    pub v: [VertId; 2],
    pub sharpness: f32,
}

/// Editable, unvalidated form of a cage: faces as vertex lists, edges keyed by vertex pair.
/// Topology ops (FRM-04) edit a draft and [`Draft::assemble`] it into a validated cage. Ids
/// come from the slot counters, so they are never reused.
#[derive(Clone, Debug)]
pub(crate) struct Draft {
    pub opts: SubdOptions,
    pub verts: Vec<Option<DVert>>,
    pub edges: Vec<Option<DEdge>>,
    pub faces: Vec<Option<SmallVec<[VertId; 4]>>>,
    pub symmetry: Option<Symmetry>,
    pairs: HashMap<(u32, u32), EdgeId>,
    edge_uses: Vec<u32>,
    vert_uses: Vec<u32>,
}

fn pair(a: VertId, b: VertId) -> (u32, u32) {
    if a.0 < b.0 { (a.0, b.0) } else { (b.0, a.0) }
}

impl Draft {
    pub fn new(opts: SubdOptions) -> Draft {
        Draft {
            opts,
            verts: Vec::new(),
            edges: Vec::new(),
            faces: Vec::new(),
            symmetry: None,
            pairs: HashMap::new(),
            edge_uses: Vec::new(),
            vert_uses: Vec::new(),
        }
    }

    /// Editable copy of `c` (same ids and counters).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn from_cage(c: &SubdCage) -> Draft {
        let mut d = Draft::new(c.opts);
        d.verts = c
            .verts
            .iter()
            .map(|v| {
                v.as_ref().map(|v| DVert {
                    pos: v.pos,
                    sharpness: v.sharpness,
                    frozen: v.frozen,
                })
            })
            .collect();
        d.vert_uses = vec![0; d.verts.len()];
        d.edges = c
            .edges
            .iter()
            .map(|e| {
                e.as_ref().map(|e| DEdge {
                    v: e.v,
                    sharpness: e.sharpness,
                })
            })
            .collect();
        d.edge_uses = vec![0; d.edges.len()];
        for (i, e) in d.edges.iter().enumerate() {
            if let Some(e) = e {
                d.pairs.insert(pair(e.v[0], e.v[1]), EdgeId(i as u32));
            }
        }
        d.faces = c
            .faces
            .iter()
            .map(|f| f.as_ref().map(|f| f.verts.clone()))
            .collect();
        for f in d.faces.iter().flatten() {
            for (i, &v) in f.iter().enumerate() {
                d.vert_uses[v.0 as usize] += 1;
                let e = d.pairs[&pair(v, f[(i + 1) % f.len()])];
                d.edge_uses[e.0 as usize] += 1;
            }
        }
        d.symmetry = c.symmetry.clone();
        d
    }

    pub fn add_vertex(&mut self, p: Point3) -> VertId {
        let id = VertId(self.verts.len() as u32);
        self.verts.push(Some(DVert {
            pos: p,
            sharpness: 0.0,
            frozen: false,
        }));
        self.vert_uses.push(0);
        id
    }

    pub fn find_edge(&self, a: VertId, b: VertId) -> Option<EdgeId> {
        self.pairs.get(&pair(a, b)).copied()
    }

    /// Ensures the edge `a`–`b` exists (fresh id if new) without using it.
    pub fn ensure_edge(&mut self, a: VertId, b: VertId) -> EdgeId {
        if let Some(e) = self.find_edge(a, b) {
            return e;
        }
        let e = EdgeId(self.edges.len() as u32);
        self.edges.push(Some(DEdge {
            v: [a, b],
            sharpness: 0.0,
        }));
        self.edge_uses.push(0);
        self.pairs.insert(pair(a, b), e);
        e
    }

    pub fn add_face(&mut self, verts: &[VertId]) -> SubdResult<FaceId> {
        if verts.len() < 3 {
            return Err(SubdError::Degenerate(format!(
                "face with {} vertices",
                verts.len()
            )));
        }
        for (i, &v) in verts.iter().enumerate() {
            if !matches!(self.verts.get(v.0 as usize), Some(Some(_))) {
                return Err(SubdError::Missing(format!("{v:?}")));
            }
            if verts[..i].contains(&v) {
                return Err(SubdError::Degenerate(format!("face repeats vertex {v:?}")));
            }
        }
        for (i, &v) in verts.iter().enumerate() {
            let e = self.ensure_edge(v, verts[(i + 1) % verts.len()]);
            self.edge_uses[e.0 as usize] += 1;
            self.vert_uses[v.0 as usize] += 1;
        }
        let f = FaceId(self.faces.len() as u32);
        self.faces.push(Some(verts.iter().copied().collect()));
        Ok(f)
    }

    /// Replaces the edge table (decoding: edges come with their stored ids).
    pub fn reset_edges(&mut self, edges: Vec<Option<DEdge>>) {
        self.pairs.clear();
        for (i, e) in edges.iter().enumerate() {
            if let Some(e) = e {
                self.pairs.insert(pair(e.v[0], e.v[1]), EdgeId(i as u32));
            }
        }
        self.edge_uses = vec![0; edges.len()];
        self.edges = edges;
        self.vert_uses = vec![0; self.verts.len()];
    }

    /// A live edge that no face uses, if any.
    pub fn first_unused_edge(&self) -> Option<EdgeId> {
        self.edges
            .iter()
            .enumerate()
            .find(|(i, e)| e.is_some() && self.edge_uses[*i] == 0)
            .map(|(i, _)| EdgeId(i as u32))
    }

    /// Removes a face; edges and vertices no other face uses go with it.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn remove_face(&mut self, f: FaceId) -> SubdResult<()> {
        let Some(slot) = self.faces.get_mut(f.0 as usize) else {
            return Err(SubdError::Missing(format!("{f:?}")));
        };
        let Some(verts) = slot.take() else {
            return Err(SubdError::Missing(format!("{f:?}")));
        };
        for (i, &v) in verts.iter().enumerate() {
            let w = verts[(i + 1) % verts.len()];
            if let Some(&e) = self.pairs.get(&pair(v, w)) {
                let u = &mut self.edge_uses[e.0 as usize];
                *u -= 1;
                if *u == 0 {
                    self.edges[e.0 as usize] = None;
                    self.pairs.remove(&pair(v, w));
                }
            }
            let u = &mut self.vert_uses[v.0 as usize];
            *u -= 1;
            if *u == 0 {
                self.verts[v.0 as usize] = None;
            }
        }
        if let Some(s) = &mut self.symmetry {
            let verts = &self.verts;
            for o in &mut s.orbits {
                o.retain(|v| matches!(verts.get(v.0 as usize), Some(Some(_))));
            }
            s.orbits.retain(|o| !o.is_empty());
        }
        Ok(())
    }

    /// Validates the draft and links the half-edges.
    pub fn assemble(self, tol: &Tolerance) -> SubdResult<SubdCage> {
        let nfaces = self.faces.iter().flatten().count();
        if nfaces == 0 {
            return Err(SubdError::Degenerate("cage has no faces".into()));
        }
        for (i, v) in self.verts.iter().enumerate() {
            let Some(v) = v else { continue };
            let id = VertId(i as u32);
            if !v.pos.is_finite() {
                return Err(SubdError::Degenerate(format!(
                    "position of {id:?} is not finite"
                )));
            }
            if self.vert_uses[i] == 0 {
                return Err(SubdError::Degenerate(format!(
                    "vertex {id:?} is not used by any face"
                )));
            }
        }
        let mut degree = vec![0u32; self.verts.len()];
        for (i, e) in self.edges.iter().enumerate() {
            let Some(e) = e else { continue };
            let id = EdgeId(i as u32);
            match self.edge_uses[i] {
                0 => {
                    return Err(SubdError::Degenerate(format!(
                        "edge {id:?} is not used by any face"
                    )));
                }
                1 | 2 => {}
                _ => return Err(SubdError::NonManifold(e.v[0])),
            }
            let (Some(Some(a)), Some(Some(b))) = (
                self.verts.get(e.v[0].0 as usize),
                self.verts.get(e.v[1].0 as usize),
            ) else {
                return Err(SubdError::Missing(format!("a vertex of {id:?}")));
            };
            if a.pos.distance(b.pos) <= tol.linear {
                return Err(SubdError::Degenerate(format!(
                    "edge {id:?} has zero length"
                )));
            }
            degree[e.v[0].0 as usize] += 1;
            degree[e.v[1].0 as usize] += 1;
        }

        let mut hes = vec![HalfEdge::DEAD; 2 * self.edges.len()];
        for (i, e) in self.edges.iter().enumerate() {
            if let Some(e) = e {
                hes[2 * i].origin = e.v[0].0;
                hes[2 * i + 1].origin = e.v[1].0;
            }
        }
        let mut first_out = vec![NONE; self.verts.len()];
        let mut faces: Vec<Option<FaceRec>> = Vec::with_capacity(self.faces.len());
        let mut ring: SmallVec<[u32; 8]> = SmallVec::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let Some(f) = f else {
                faces.push(None);
                continue;
            };
            ring.clear();
            let n = f.len();
            for i in 0..n {
                let (a, b) = (f[i], f[(i + 1) % n]);
                let Some(&e) = self.pairs.get(&pair(a, b)) else {
                    return Err(SubdError::Missing(format!("edge {a:?}-{b:?}")));
                };
                let side = u32::from(hes[2 * e.0 as usize].origin != a.0);
                let h = 2 * e.0 + side;
                if hes[h as usize].face != NONE {
                    return Err(SubdError::Orientation(e));
                }
                hes[h as usize].face = fi as u32;
                if first_out[a.0 as usize] == NONE {
                    first_out[a.0 as usize] = h;
                }
                ring.push(h);
            }
            for i in 0..n {
                let h = ring[i] as usize;
                hes[h].next = ring[(i + 1) % n];
                hes[h].prev = ring[(i + n - 1) % n];
            }
            faces.push(Some(FaceRec {
                verts: f.clone(),
                he: ring[0],
            }));
        }

        // Boundary half-edges: at most one leaving each vertex; link them into loops.
        let mut out_bnd = vec![NONE; self.verts.len()];
        for (h, he) in hes.iter().enumerate() {
            if he.origin != NONE && he.face == NONE {
                let o = &mut out_bnd[he.origin as usize];
                if *o != NONE {
                    return Err(SubdError::NonManifold(VertId(he.origin)));
                }
                *o = h as u32;
            }
        }
        for h in 0..hes.len() {
            if hes[h].origin == NONE || hes[h].face != NONE {
                continue;
            }
            let end = hes[h ^ 1].origin;
            let n = out_bnd[end as usize];
            if n == NONE {
                return Err(SubdError::NonManifold(VertId(end)));
            }
            hes[h].next = n;
            hes[n as usize].prev = h as u32;
        }

        // One fan per vertex.
        let mut verts: Vec<Option<VertRec>> = Vec::with_capacity(self.verts.len());
        for (i, v) in self.verts.iter().enumerate() {
            let Some(v) = v else {
                verts.push(None);
                continue;
            };
            let boundary = out_bnd[i] != NONE;
            let start = if boundary {
                hes[out_bnd[i] as usize].prev ^ 1
            } else {
                first_out[i]
            };
            let mut count = 0u32;
            let mut h = start;
            loop {
                count += 1;
                if count > degree[i] {
                    return Err(SubdError::NonManifold(VertId(i as u32)));
                }
                let t = hes[h as usize].prev ^ 1;
                if hes[t as usize].face == NONE {
                    count += 1;
                    break;
                }
                h = t;
                if h == start {
                    break;
                }
            }
            if count != degree[i] {
                return Err(SubdError::NonManifold(VertId(i as u32)));
            }
            verts.push(Some(VertRec {
                pos: v.pos,
                sharpness: v.sharpness,
                frozen: v.frozen,
                he: start,
                valence: degree[i],
                boundary,
            }));
        }

        let edges: Vec<Option<EdgeRec>> = self
            .edges
            .iter()
            .map(|e| {
                e.as_ref().map(|e| EdgeRec {
                    v: e.v,
                    sharpness: e.sharpness,
                })
            })
            .collect();
        let counts = [
            verts.iter().flatten().count(),
            edges.iter().flatten().count(),
            nfaces,
        ];
        let symmetry = match self.symmetry {
            Some(s) => {
                for &v in s.orbits.iter().flatten() {
                    if !matches!(verts.get(v.0 as usize), Some(Some(_))) {
                        return Err(SubdError::Missing(format!("symmetry vertex {v:?}")));
                    }
                }
                Some(s)
            }
            None => None,
        };
        Ok(SubdCage {
            opts: self.opts,
            verts,
            edges,
            faces,
            hes,
            symmetry,
            counts,
        })
    }
}

#[cfg(test)]
pub(crate) mod tests;
