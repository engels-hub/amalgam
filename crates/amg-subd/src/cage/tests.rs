#![allow(clippy::float_cmp, reason = "exact tag values")]

use std::collections::HashSet;

use proptest::prelude::*;

use super::*;
use crate::symmetry::SymmetryKind;

const TOL: Tolerance = Tolerance::DEFAULT;

pub(crate) fn unit_cube(opts: SubdOptions) -> SubdCage {
    let p = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
    .map(|c| Point3::new(c[0], c[1], c[2]));
    let f = vec![
        vec![0, 3, 2, 1],
        vec![4, 5, 6, 7],
        vec![0, 1, 5, 4],
        vec![1, 2, 6, 5],
        vec![2, 3, 7, 6],
        vec![3, 0, 4, 7],
    ];
    SubdCage::from_polygons(&p, &f, opts, &TOL).unwrap()
}

/// `nx × ny` quad grid in the XY plane.
pub(crate) fn grid(nx: u32, ny: u32) -> SubdCage {
    let mut p = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            p.push(Point3::new(f64::from(i), f64::from(j), 0.0));
        }
    }
    let id = |i: u32, j: u32| j * (nx + 1) + i;
    let mut f = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            f.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    SubdCage::from_polygons(&p, &f, SubdOptions::default(), &TOL).unwrap()
}

#[test]
fn cube_topology() {
    let c = unit_cube(SubdOptions::default());
    assert_eq!(
        (c.vertex_count(), c.edge_count(), c.face_count()),
        (8, 12, 6)
    );
    assert!(c.is_closed());
    assert!(c.boundary_loops().is_empty());
    for v in c.vertices() {
        assert_eq!(c.valence(v), 3);
        assert!(!c.is_boundary_vertex(v));
        let es = c.vertex_edges(v);
        let fs = c.vertex_faces(v);
        assert_eq!((es.len(), fs.len()), (3, 3));
        // Interior fans start at the lowest face, and face i lies between edges i and i+1.
        assert_eq!(fs[0], *fs.iter().min().unwrap());
        for i in 0..3 {
            let fe = c.face_edges(fs[i]);
            assert!(fe.contains(&es[i]) && fe.contains(&es[(i + 1) % 3]));
        }
    }
    for e in c.edges() {
        let [l, r] = c.edge_faces(e);
        assert!(l.is_some() && r.is_some() && l != r);
    }
    // Vertex 0's fan is CCW seen from outside (−x −y −z corner): edges to 1, 3, 4 in some
    // rotation with (e0 × e1)·outward > 0.
    let v0 = VertId(0);
    let es = c.vertex_edges(v0);
    let dir = |e: EdgeId| {
        let [a, b] = c.edge_vertices(e);
        let o = if a == v0 { b } else { a };
        c.position(o) - c.position(v0)
    };
    let n = dir(es[0]).cross(dir(es[1]));
    assert!(n.dot(Point3::new(-1.0, -1.0, -1.0)) > 0.0);
}

#[test]
fn grid_boundary() {
    let c = grid(3, 2);
    assert!(!c.is_closed());
    let loops = c.boundary_loops();
    assert_eq!(loops.len(), 1);
    assert_eq!(loops[0].len(), 10);
    // Corner: one face, two edges; boundary fans start at the leading boundary edge.
    let corner = VertId(0);
    assert!(c.is_boundary_vertex(corner));
    assert_eq!(c.valence(corner), 2);
    assert_eq!(c.vertex_faces(corner).len(), 1);
    let mid = VertId(1);
    let es = c.vertex_edges(mid);
    assert_eq!(es.len(), 3);
    assert!(c.edge_faces(es[0]).contains(&None));
    assert!(c.edge_faces(es[2]).contains(&None));
    let e01 = c.find_edge(VertId(0), VertId(1));
    assert!(e01.is_some());
    assert_eq!(e01, c.find_edge(VertId(1), VertId(0)));
    assert_eq!(c.find_edge(VertId(0), VertId(5)), None);
}

#[test]
fn rejects_bad_input() {
    let p: Vec<Point3> = (0..6)
        .map(|i| Point3::new(f64::from(i), f64::from(i * i % 5), 0.0))
        .collect();
    // Repeated vertex.
    let e = SubdCage::from_polygons(&p, &[vec![0, 1, 1, 2]], SubdOptions::default(), &TOL);
    assert!(matches!(e, Err(SubdError::Degenerate(_))));
    // Unused vertex.
    let e = SubdCage::from_polygons(&p, &[vec![0, 1, 2]], SubdOptions::default(), &TOL);
    assert!(matches!(e, Err(SubdError::Degenerate(_))));
    // Index out of range.
    let e = SubdCage::from_polygons(&p, &[vec![0, 1, 9]], SubdOptions::default(), &TOL);
    assert!(matches!(e, Err(SubdError::Missing(_))));
    // Zero-length edge.
    let q = [Point3::ZERO, Point3::ZERO, Point3::X];
    let e = SubdCage::from_polygons(&q, &[vec![0, 1, 2]], SubdOptions::default(), &TOL);
    assert!(matches!(e, Err(SubdError::Degenerate(_))));
    // Empty.
    let e = SubdCage::from_polygons(&[], &[], SubdOptions::default(), &TOL);
    assert!(matches!(e, Err(SubdError::Degenerate(_))));
}

#[test]
fn tag_edits() {
    let c = unit_cube(SubdOptions::default());
    let e = c.edges().next().unwrap();
    let c2 = c.with_edge_sharpness(&[e], 2.5).unwrap();
    assert_eq!(c2.edge_sharpness(e), 2.5);
    assert!(!c.same_topology(&c2));
    assert!(c.with_edge_sharpness(&[e], 11.0).is_err());
    assert!(c.with_edge_sharpness(&[e], f32::NAN).is_err());
    assert!(matches!(
        c.with_edge_sharpness(&[EdgeId(99)], 1.0),
        Err(SubdError::Missing(_))
    ));
    let c3 = c.with_vertex_sharpness(&[VertId(2)], 10.0).unwrap();
    assert_eq!(c3.vertex_sharpness(VertId(2)), 10.0);
    let c4 = c.with_frozen(&[VertId(1), VertId(77)], true);
    assert!(c4.is_frozen(VertId(1)) && !c4.is_frozen(VertId(0)));
    assert!(c.same_topology(&c4));
    let c5 = c
        .with_positions(&[(VertId(0), Point3::new(-1.0, 0.0, 0.0))])
        .unwrap();
    assert!(c.same_topology(&c5));
    assert_eq!(c5.position(VertId(0)).x, -1.0);
    assert!(
        c.with_positions(&[(VertId(0), Point3::new(f64::NAN, 0.0, 0.0))])
            .is_err()
    );
    assert!(matches!(
        c.with_positions(&[(VertId(42), Point3::ZERO)]),
        Err(SubdError::Missing(_))
    ));
}

#[test]
fn builder_creases_and_corners() {
    let mut b = CageBuilder::new(SubdOptions::default());
    let v: Vec<VertId> = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [2.0, 0.5]]
        .iter()
        .map(|p| b.vertex(Point3::new(p[0], p[1], 0.0)))
        .collect();
    b.face(&[v[0], v[1], v[2], v[3]]).unwrap();
    b.face(&[v[1], v[4], v[2]]).unwrap();
    let e = b.crease(v[2], v[1], 1.5).unwrap();
    assert!(b.crease(v[0], v[2], 1.0).is_err());
    b.corner(v[4], 3.0).unwrap();
    let c = b.finish(&TOL).unwrap();
    assert_eq!(c.edge_sharpness(e), 1.5);
    assert_eq!(c.vertex_sharpness(v[4]), 3.0);
    assert_eq!(c.edge_vertices(e), [v[1], v[2]]);
}

fn round_trip(c: &SubdCage) {
    let mut bytes = Vec::new();
    c.write_binary(&mut bytes).unwrap();
    let back = SubdCage::read_binary(bytes.as_slice()).unwrap();
    assert_eq!(&back, c);
    let mut again = Vec::new();
    back.write_binary(&mut again).unwrap();
    assert_eq!(bytes, again);
}

#[test]
fn encoding_keeps_tombstones_and_symmetry() {
    let c = grid(3, 3);
    let mut d = Draft::from_cage(&c);
    d.remove_face(FaceId(8)).unwrap();
    d.remove_face(FaceId(0)).unwrap();
    // Face 0 took corner vertex 0 with it; fill part of the gap with a new triangle on the
    // now-boundary edge 4-5 (face 3 runs 4 -> 5, so the new face runs 5 -> 4).
    assert!(!d.verts[0].is_some());
    let v = d.add_vertex(Point3::new(0.5, 0.3, 0.2));
    d.add_face(&[VertId(5), VertId(4), v]).unwrap();
    d.symmetry = Some(Symmetry::new(
        SymmetryKind::Mirror(amg_core::Plane::YZ),
        vec![vec![VertId(1), VertId(2)], vec![VertId(5)]],
    ));
    let c = d.assemble(&TOL).unwrap();
    assert!(!c.contains_face(FaceId(0)));
    assert_eq!(c.id_counters(), [17, c.id_counters()[1], 10]);
    round_trip(&c);
    let c = c.with_frozen(&[VertId(3)], true);
    round_trip(&c);
    let mut d = Draft::from_cage(&c);
    d.symmetry = Some(Symmetry::new(
        SymmetryKind::Circular {
            axis: amg_core::Ray3 {
                origin: Point3::new(1.5, 1.5, 0.0),
                dir: amg_core::Dir3::Z,
            },
            segments: 4,
        },
        vec![vec![VertId(1), VertId(7), VertId(14), VertId(8)]],
    ));
    round_trip(&d.assemble(&TOL).unwrap());
}

#[test]
fn decode_rejects_garbage() {
    let c = unit_cube(SubdOptions::default());
    let mut bytes = Vec::new();
    c.write_binary(&mut bytes).unwrap();
    assert!(matches!(
        SubdCage::read_binary(&bytes[..10]),
        Err(SubdError::Encoding(_))
    ));
    let mut bad = bytes.clone();
    bad[0] = b'X';
    assert!(matches!(
        SubdCage::read_binary(bad.as_slice()),
        Err(SubdError::Encoding(_))
    ));
    // A structurally wrong body with a valid checksum.
    let mut body = bytes[..bytes.len() - 32].to_vec();
    body[4] = 2; // version
    let sum = blake3::hash(&body);
    body.extend_from_slice(sum.as_bytes());
    assert!(matches!(
        SubdCage::read_binary(body.as_slice()),
        Err(SubdError::Encoding(_))
    ));
}

/// One edit of the id-reuse property test.
#[derive(Clone, Debug)]
enum Edit {
    RemoveFace(u32),
    Extrude(u32),
    Move(u32, f64),
    Sharpen(u32, f32),
}

fn edit_strategy() -> impl Strategy<Value = Edit> {
    prop_oneof![
        2 => any::<u32>().prop_map(Edit::RemoveFace),
        3 => any::<u32>().prop_map(Edit::Extrude),
        1 => (any::<u32>(), -1.0..1.0f64).prop_map(|(v, d)| Edit::Move(v, d)),
        1 => (any::<u32>(), 0.0..=10.0f32).prop_map(|(e, s)| Edit::Sharpen(e, s)),
    ]
}

/// Applies `e` to `c`; `None` if the edit does not apply or would leave an invalid cage
/// (the cage is then kept unchanged, like a failed op).
fn apply(c: &SubdCage, e: &Edit) -> Option<SubdCage> {
    let pick = |n: usize, k: u32| (n > 0).then(|| k as usize % n);
    match *e {
        Edit::RemoveFace(k) => {
            if c.face_count() < 2 {
                return None;
            }
            let f = c.faces().nth(pick(c.face_count(), k)?)?;
            let mut d = Draft::from_cage(c);
            d.remove_face(f).ok()?;
            d.assemble(&TOL).ok()
        }
        Edit::Extrude(k) => {
            // Grow a quad outward from a boundary edge (two new vertices).
            let loops = c.boundary_loops();
            let all: Vec<EdgeId> = loops.into_iter().flatten().collect();
            let e = all[pick(all.len(), k)?];
            let [l, _] = c.edge_faces(e);
            let [a, b] = c.edge_vertices(e);
            // Boundary half-edge direction: the face side walks a → b if `l` is set.
            let (a, b) = if l.is_some() { (b, a) } else { (a, b) };
            let (pa, pb) = (c.position(a), c.position(b));
            let off = Point3::new(0.13, -0.07, 0.31) * (1.0 + f64::from(k % 7));
            let mut d = Draft::from_cage(c);
            let na = d.add_vertex(pa + off);
            let nb = d.add_vertex(pb + off);
            d.add_face(&[a, b, nb, na]).ok()?;
            d.assemble(&TOL).ok()
        }
        Edit::Move(k, dz) => {
            let v = c.vertices().nth(pick(c.vertex_count(), k)?)?;
            c.with_positions(&[(v, c.position(v) + Point3::new(0.0, 0.0, dz))])
                .ok()
        }
        Edit::Sharpen(k, s) => {
            let e = c.edges().nth(pick(c.edge_count(), k)?)?;
            c.with_edge_sharpness(&[e], s).ok()
        }
    }
}

fn live_sets(c: &SubdCage) -> [HashSet<u32>; 3] {
    [
        c.vertices().map(|v| v.0).collect(),
        c.edges().map(|e| e.0).collect(),
        c.faces().map(|f| f.0).collect(),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 16, ..ProptestConfig::default() })]

    /// FRM-01 Done-when 4: ids are never reused across 1 000 random edits.
    #[test]
    fn ids_never_reused(edits in prop::collection::vec(edit_strategy(), 1000)) {
        let mut c = grid(3, 3);
        let mut dead: [HashSet<u32>; 3] = Default::default();
        let mut applied = 0usize;
        for e in &edits {
            let Some(next) = apply(&c, e) else { continue };
            applied += 1;
            let before = live_sets(&c);
            let after = live_sets(&next);
            let counters = c.id_counters();
            let next_counters = next.id_counters();
            for k in 0..3 {
                prop_assert!(next_counters[k] >= counters[k], "counter went down");
                for id in &after[k] {
                    prop_assert!(!dead[k].contains(id), "id {id} of kind {k} was reused");
                    if !before[k].contains(id) {
                        prop_assert!(*id >= counters[k], "new id {id} below counter {}", counters[k]);
                    }
                    prop_assert!(*id < next_counters[k]);
                }
                for id in before[k].difference(&after[k]) {
                    dead[k].insert(*id);
                }
            }
            c = next;
        }
        prop_assert!(applied > 100, "only {applied} edits applied");
        // The edited cage still round-trips.
        round_trip(&c);
    }
}

#[test]
fn cage_is_send_sync() {
    fn check<T: Send + Sync + Clone + PartialEq>() {}
    check::<SubdCage>();
    check::<Symmetry>();
}
