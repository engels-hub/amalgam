//! The tet mesh ([`TetMesh`]), its boundary and its quality report (FEM-02).

use std::collections::HashMap;

use amg_core::Point3;
use smallvec::SmallVec;

use super::{QualityReport, TagReport};
use crate::{BodyIx, PatchId};

/// A mesh node.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NodeId(pub u32);

/// Patch of a boundary facet that [`super::transfer_patches`] has not assigned yet.
pub const UNASSIGNED_PATCH: PatchId = PatchId(u32::MAX);

/// Corner nodes of the four faces of a positively oriented tet, face `k` opposite corner `k`,
/// each counter-clockwise seen from outside (outward normal).
pub const TET_FACES: [[usize; 3]; 4] = [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]];

/// TET10 mid-node slot (4..10) of each corner pair, edge order (0-1, 1-2, 2-0, 0-3, 1-3, 2-3).
const TET10_EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]];

/// Elements of a [`TetMesh`].
#[derive(Clone, Debug, PartialEq)]
pub enum TetElems {
    /// Linear tets: 4 corner nodes, positive orientation
    /// (`(p1 − p0) · ((p2 − p0) × (p3 − p0)) > 0`).
    Tet4(Vec<[u32; 4]>),
    /// Quadratic tets: 4 corners + 6 mid-nodes in edge order (0-1, 1-2, 2-0, 0-3, 1-3, 2-3).
    Tet10(Vec<[u32; 10]>),
}

impl TetElems {
    /// Element count.
    pub fn len(&self) -> usize {
        match self {
            TetElems::Tet4(e) => e.len(),
            TetElems::Tet10(e) => e.len(),
        }
    }

    /// True without elements.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The 4 corner nodes of element `e`.
    ///
    /// # Panics
    /// If `e` is out of range.
    pub fn corners(&self, e: usize) -> [u32; 4] {
        match self {
            TetElems::Tet4(v) => v[e],
            TetElems::Tet10(v) => [v[e][0], v[e][1], v[e][2], v[e][3]],
        }
    }
}

/// One boundary facet: local face `face` (0..4, opposite corner `face`, see [`TET_FACES`]) of
/// element `elem`, on patch `patch` of body `body`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BoundaryFacet {
    /// Element index.
    pub elem: u32,
    /// Local face, opposite corner `face`.
    pub face: u8,
    /// The element's body.
    pub body: BodyIx,
    /// Patch from [`super::transfer_patches`] ([`UNASSIGNED_PATCH`] before).
    pub patch: PatchId,
}

/// A tet mesh of all study bodies (bodies do not share nodes).
#[derive(Clone, Debug)]
pub struct TetMesh {
    /// Node positions, mm.
    pub nodes: Vec<Point3>,
    /// The elements.
    pub elems: TetElems,
    /// Body of each element.
    pub elem_body: Vec<BodyIx>,
    /// Boundary facets (faces of exactly one element), ascending by (elem, face).
    pub boundary: Vec<BoundaryFacet>,
    /// Nodes on a patch-boundary edge (for edge/vertex BCs, note §6.1), ascending.
    pub edge_nodes: Vec<NodeId>,
    /// Largest distance the mesher may move the boundary from the input surface, mm (fTetWild's
    /// envelope ε; 0 for meshers that keep the input triangles, such as TetGen). Tag transfer
    /// uses it as its tolerance.
    pub envelope: f64,
    /// Result of the last [`super::transfer_patches`] (default until it ran).
    pub tags: TagReport,
}

impl TetMesh {
    /// A TET4 mesh from nodes and elements: element orientation is checked as given, the
    /// boundary is extracted (patches unassigned), no edge nodes.
    ///
    /// # Panics
    /// If `elem_body.len() != elems.len()` or an element refers to a missing node.
    pub fn from_tet4(
        nodes: Vec<Point3>,
        elems: Vec<[u32; 4]>,
        elem_body: Vec<BodyIx>,
        envelope: f64,
    ) -> TetMesh {
        assert_eq!(elems.len(), elem_body.len(), "one body per element");
        assert!(
            elems.iter().flatten().all(|&n| (n as usize) < nodes.len()),
            "element node out of range"
        );
        let boundary = boundary_facets(&elems, &elem_body);
        TetMesh {
            nodes,
            elems: TetElems::Tet4(elems),
            elem_body,
            boundary,
            edge_nodes: Vec::new(),
            envelope,
            tags: TagReport::default(),
        }
    }

    /// Node count.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Element count.
    pub fn elem_count(&self) -> usize {
        self.elems.len()
    }

    /// Degrees of freedom with `dofs_per_node` per node (3 structural, 1 thermal).
    pub fn dof_count(&self, dofs_per_node: usize) -> usize {
        self.nodes.len() * dofs_per_node
    }

    /// Corner-node volume of `body`'s elements, mm³ (signed: inverted elements subtract).
    pub fn volume(&self, body: BodyIx) -> f64 {
        (0..self.elems.len())
            .filter(|&e| self.elem_body[e] == body)
            .map(|e| self.corner_volume(e))
            .sum()
    }

    /// Signed corner volume of element `e`, mm³.
    ///
    /// # Panics
    /// If `e` is out of range.
    pub fn corner_volume(&self, e: usize) -> f64 {
        tet_volume(&self.elems.corners(e).map(|n| self.nodes[n as usize]))
    }

    /// Nodes of a boundary facet: 3 corners (counter-clockwise seen from outside) for TET4,
    /// then for TET10 the 3 mid-nodes of edges (c0, c1), (c1, c2), (c2, c0).
    ///
    /// # Panics
    /// If the facet's element is out of range.
    pub fn facet_nodes(&self, f: &BoundaryFacet) -> SmallVec<[u32; 6]> {
        let local = TET_FACES[usize::from(f.face & 3)];
        let e = f.elem as usize;
        match &self.elems {
            TetElems::Tet4(v) => local.iter().map(|&k| v[e][k]).collect(),
            TetElems::Tet10(v) => {
                let el = &v[e];
                let mut out: SmallVec<[u32; 6]> = local.iter().map(|&k| el[k]).collect();
                for i in 0..3 {
                    let (a, b) = (local[i], local[(i + 1) % 3]);
                    let slot = TET10_EDGES
                        .iter()
                        .position(|&[x, y]| (x, y) == (a, b) || (x, y) == (b, a))
                        .map_or(0, |s| s + 4);
                    out.push(el[slot]);
                }
                out
            }
        }
    }

    /// Corner positions of a boundary facet (outward, counter-clockwise).
    ///
    /// # Panics
    /// If the facet's element is out of range.
    pub fn facet_corners(&self, f: &BoundaryFacet) -> [Point3; 3] {
        let c = self.elems.corners(f.elem as usize);
        TET_FACES[usize::from(f.face & 3)].map(|k| self.nodes[c[k] as usize])
    }

    /// Element quality over the corner nodes (note §4.5). `curved` and `straightened` are 0
    /// here (TET10 promotion, FEM-14, fills them); `ambiguous_tags` comes from [`TetMesh::tags`].
    pub fn quality(&self, dofs_per_node: usize) -> QualityReport {
        let n = self.elems.len();
        let mut rr = Vec::with_capacity(n);
        let mut q = QualityReport {
            elements: n,
            nodes: self.nodes.len(),
            dofs: self.dof_count(dofs_per_node),
            radius_ratio_min: if n == 0 { 0.0 } else { f64::INFINITY },
            dihedral_min: if n == 0 { 0.0 } else { f64::INFINITY },
            ambiguous_tags: self.tags.ambiguous,
            ..QualityReport::default()
        };
        for e in 0..n {
            let p = self.elems.corners(e).map(|i| self.nodes[i as usize]);
            let m = tet_measures(&p);
            if m.volume <= 0.0 {
                q.inverted += 1;
                q.jacobian_ratio_hist[0] += 1;
            } else {
                // Straight-sided: the Jacobian is constant, ratio 1.
                q.jacobian_ratio_hist[9] += 1;
            }
            q.radius_ratio_min = q.radius_ratio_min.min(m.radius_ratio);
            q.dihedral_min = q.dihedral_min.min(m.dihedral_min);
            q.aspect_max = q.aspect_max.max(m.aspect);
            if m.volume <= 0.0 || m.radius_ratio < 0.1 || m.dihedral_min < 5f64.to_radians() {
                q.poor += 1;
            }
            rr.push(m.radius_ratio);
        }
        if !rr.is_empty() {
            rr.sort_unstable_by(f64::total_cmp);
            q.radius_ratio_median = rr[rr.len() / 2];
        }
        q
    }

    /// blake3 over nodes, elements, bodies and the tagged boundary (mesh cache, FEM-14).
    pub fn content_hash(&self) -> [u8; 32] {
        let mut h = blake3::Hasher::new();
        h.update(b"amg-fem TetMesh 1");
        h.update(&(self.nodes.len() as u64).to_le_bytes());
        for p in &self.nodes {
            for c in p.to_array() {
                h.update(&c.to_bits().to_le_bytes());
            }
        }
        match &self.elems {
            TetElems::Tet4(v) => {
                h.update(b"tet4");
                h.update(&(v.len() as u64).to_le_bytes());
                for el in v {
                    for n in el {
                        h.update(&n.to_le_bytes());
                    }
                }
            }
            TetElems::Tet10(v) => {
                h.update(b"tet10");
                h.update(&(v.len() as u64).to_le_bytes());
                for el in v {
                    for n in el {
                        h.update(&n.to_le_bytes());
                    }
                }
            }
        }
        for b in &self.elem_body {
            h.update(&b.0.to_le_bytes());
        }
        h.update(&(self.boundary.len() as u64).to_le_bytes());
        for f in &self.boundary {
            h.update(&f.elem.to_le_bytes());
            h.update(&[f.face]);
            h.update(&f.patch.0.to_le_bytes());
        }
        for n in &self.edge_nodes {
            h.update(&n.0.to_le_bytes());
        }
        *h.finalize().as_bytes()
    }
}

/// Faces that belong to exactly one element, ascending by (elem, face).
pub(crate) fn boundary_facets(elems: &[[u32; 4]], elem_body: &[BodyIx]) -> Vec<BoundaryFacet> {
    let mut seen: HashMap<[u32; 3], (u32, u8, u32)> = HashMap::with_capacity(elems.len() * 2);
    for (e, el) in elems.iter().enumerate() {
        for (k, f) in TET_FACES.iter().enumerate() {
            let mut key = f.map(|i| el[i]);
            key.sort_unstable();
            let entry = seen.entry(key).or_insert((e as u32, k as u8, 0));
            entry.2 += 1;
        }
    }
    let mut out: Vec<BoundaryFacet> = seen
        .into_values()
        .filter(|&(_, _, count)| count == 1)
        .map(|(elem, face, _)| BoundaryFacet {
            elem,
            face,
            body: elem_body[elem as usize],
            patch: UNASSIGNED_PATCH,
        })
        .collect();
    out.sort_unstable_by_key(|f| (f.elem, f.face));
    out
}

/// Signed volume of a tet, mm³.
pub fn tet_volume(p: &[Point3; 4]) -> f64 {
    (p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0])) / 6.0
}

/// Shape measures of one straight tet.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TetMeasures {
    pub volume: f64,
    /// 3 r_in / r_circ (1 = regular, 0 = flat).
    pub radius_ratio: f64,
    /// Smallest dihedral angle, rad.
    pub dihedral_min: f64,
    /// Longest edge / (2√6 r_in) (1 = regular).
    pub aspect: f64,
}

pub(crate) fn tet_measures(p: &[Point3; 4]) -> TetMeasures {
    let v = tet_volume(p);
    let area = |a: Point3, b: Point3, c: Point3| 0.5 * (b - a).cross(c - a).length();
    let faces = TET_FACES.map(|f| area(p[f[0]], p[f[1]], p[f[2]]));
    let sum_a: f64 = faces.iter().sum();
    let vol = v.abs();
    let r_in = if sum_a > 0.0 { 3.0 * vol / sum_a } else { 0.0 };
    // Circumradius: |a|²(b×c) + |b|²(c×a) + |c|²(a×b) / (12 V), edges from p0.
    let (a, b, c) = (p[1] - p[0], p[2] - p[0], p[3] - p[0]);
    let num = (b.cross(c) * a.length_squared()
        + c.cross(a) * b.length_squared()
        + a.cross(b) * c.length_squared())
    .length();
    let r_circ = if vol > 0.0 {
        num / (12.0 * vol)
    } else {
        f64::INFINITY
    };
    let radius_ratio = if r_circ.is_finite() && r_circ > 0.0 {
        (3.0 * r_in / r_circ).clamp(0.0, 1.0)
    } else {
        0.0
    };
    // Dihedral angle at edge (i, j) between the two faces that share it.
    let mut dihedral_min = std::f64::consts::PI;
    let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
    for (i, j) in pairs {
        let others: SmallVec<[usize; 2]> = (0..4).filter(|&k| k != i && k != j).collect();
        let (k, l) = (others[0], others[1]);
        let e = p[j] - p[i];
        let n1 = e.cross(p[k] - p[i]);
        let n2 = e.cross(p[l] - p[i]);
        let d = n1.length() * n2.length();
        let ang = if d > 0.0 {
            (n1.dot(n2) / d).clamp(-1.0, 1.0).acos()
        } else {
            0.0
        };
        dihedral_min = dihedral_min.min(ang);
    }
    let longest = pairs
        .iter()
        .map(|&(i, j)| (p[j] - p[i]).length())
        .fold(0.0, f64::max);
    let aspect = if r_in > 0.0 {
        longest / (2.0 * 6f64.sqrt() * r_in)
    } else {
        f64::INFINITY
    };
    TetMeasures {
        volume: v,
        radius_ratio,
        dihedral_min,
        aspect,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn regular() -> [Point3; 4] {
        [
            Point3::new(1.0, 1.0, 1.0),
            Point3::new(1.0, -1.0, -1.0),
            Point3::new(-1.0, 1.0, -1.0),
            Point3::new(-1.0, -1.0, 1.0),
        ]
    }

    #[test]
    fn regular_tet_measures_are_one() {
        let mut p = regular();
        if tet_volume(&p) < 0.0 {
            p.swap(1, 2);
        }
        let m = tet_measures(&p);
        assert!(m.volume > 0.0);
        assert!((m.radius_ratio - 1.0).abs() < 1e-12, "{}", m.radius_ratio);
        assert!((m.aspect - 1.0).abs() < 1e-12, "{}", m.aspect);
        assert!((m.dihedral_min - (1.0f64 / 3.0).acos()).abs() < 1e-12);
    }

    #[test]
    fn faces_point_outward() {
        let p = [Point3::ZERO, Point3::X, Point3::Y, Point3::Z];
        assert!(tet_volume(&p) > 0.0);
        let centroid = (p[0] + p[1] + p[2] + p[3]) / 4.0;
        for f in TET_FACES {
            let n = (p[f[1]] - p[f[0]]).cross(p[f[2]] - p[f[0]]);
            let c = (p[f[0]] + p[f[1]] + p[f[2]]) / 3.0;
            assert!(n.dot(c - centroid) > 0.0);
        }
    }

    #[test]
    fn two_tets_share_one_face() {
        // Tets (0,1,2,3) and (1,2,3,4) share face {1,2,3}: 6 boundary facets.
        let nodes = vec![Point3::ZERO, Point3::X, Point3::Y, Point3::Z, Point3::ONE];
        let mut b = [1, 2, 3, 4];
        if tet_volume(&b.map(|i| nodes[i as usize])) < 0.0 {
            b.swap(1, 2);
        }
        let m = TetMesh::from_tet4(nodes, vec![[0, 1, 2, 3], b], vec![BodyIx(0); 2], 0.0);
        assert_eq!(m.boundary.len(), 6);
        assert!(m.volume(BodyIx(0)) > 0.0);
        let q = m.quality(3);
        assert_eq!((q.elements, q.nodes, q.dofs, q.inverted), (2, 5, 15, 0));
        assert_eq!(q.jacobian_ratio_hist[9], 2);
        // Facet nodes follow the outward face order.
        for f in &m.boundary {
            assert_eq!(m.facet_nodes(f).len(), 3);
        }
        assert_eq!(m.content_hash(), m.clone().content_hash());
    }

    #[test]
    fn inverted_and_flat_elements_are_counted() {
        let nodes = vec![
            Point3::ZERO,
            Point3::X,
            Point3::Y,
            Point3::Z,
            Point3::new(1.0, 1.0, 0.0),
        ];
        // (0,2,1,3) is inverted, (0,1,4,2) is flat.
        let m = TetMesh::from_tet4(
            nodes,
            vec![[0, 2, 1, 3], [0, 1, 4, 2]],
            vec![BodyIx(0); 2],
            0.0,
        );
        let q = m.quality(3);
        assert_eq!(q.inverted, 2);
        assert_eq!(q.poor, 2);
        assert_eq!(q.jacobian_ratio_hist[0], 2);
    }

    #[test]
    fn tet10_facet_nodes_follow_the_edge_order() {
        let el: [u32; 10] = [0, 1, 2, 3, 10, 12, 20, 30, 13, 23];
        let m = TetMesh {
            nodes: vec![Point3::ZERO; 31],
            elems: TetElems::Tet10(vec![el]),
            elem_body: vec![BodyIx(0)],
            boundary: Vec::new(),
            edge_nodes: Vec::new(),
            envelope: 0.0,
            tags: TagReport::default(),
        };
        // Face 3 = corners (0, 2, 1): mids of (0,2) = 20, (2,1) = 12, (1,0) = 10.
        let f = BoundaryFacet {
            elem: 0,
            face: 3,
            body: BodyIx(0),
            patch: PatchId(0),
        };
        assert_eq!(m.facet_nodes(&f).as_slice(), &[0, 2, 1, 20, 12, 10]);
    }
}
