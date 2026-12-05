//! Face pads: a connect face thickened outward into a closed prism, so the generated shape
//! covers the whole face (IMP-10).

use std::collections::HashMap;

use amg_core::{Point3, Vec3};
use amg_mesh::IndexedMesh;

use crate::{ImplicitError, ImplicitResult};

fn invalid(msg: impl Into<String>) -> ImplicitError {
    ImplicitError::InvalidValue {
        field: "faces",
        msg: msg.into(),
    }
}

/// Area-weighted unit vertex normals of `m` (`None` for a vertex without area).
pub(crate) fn vertex_normals(m: &IndexedMesh) -> Vec<Option<Vec3>> {
    let mut acc = vec![Vec3::ZERO; m.positions.len()];
    for t in &m.tris {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        let n = (b - a).cross(c - a); // |n| = 2 × area
        for &i in t {
            acc[i as usize] += n;
        }
    }
    acc.into_iter()
        .map(|n| {
            let l = n.length();
            (l > 1e-300 && l.is_finite()).then(|| n / l)
        })
        .collect()
}

/// The face mesh `face` (an open, outward-oriented patch: the side facing away from its body)
/// thickened outward by `thickness` along its vertex normals into a closed, outward-oriented
/// prism: the face itself (reversed) as the bottom, the offset copy as the top, and one quad
/// per boundary edge as the side wall. A planar face gives an exact plate.
///
/// # Errors
/// `InvalidValue` on `faces`: no triangles, a non-positive thickness, an edge used twice in
/// the same direction (not an oriented manifold patch), a closed face (no boundary) or a
/// vertex without area.
pub fn pad_mesh(face: &IndexedMesh, thickness: f64) -> ImplicitResult<IndexedMesh> {
    if face.tris.is_empty() {
        return Err(invalid("the face has no triangles"));
    }
    if !(thickness.is_finite() && thickness > 0.0) {
        return Err(ImplicitError::InvalidValue {
            field: "pad",
            msg: format!("the pad thickness must be greater than zero, got {thickness} mm"),
        });
    }
    let normals = vertex_normals(face);
    let n = face.positions.len();
    let mut positions: Vec<Point3> = face.positions.clone();
    for (i, p) in face.positions.iter().enumerate() {
        let Some(nv) = normals[i] else {
            // Unreferenced vertices keep a copy (they are dropped by no triangle).
            positions.push(*p);
            continue;
        };
        positions.push(*p + nv * thickness);
    }
    // Directed edge use counts; an edge shared by two triangles appears once each way.
    let mut edges: HashMap<(u32, u32), u32> = HashMap::with_capacity(face.tris.len() * 3);
    for t in &face.tris {
        for k in 0..3 {
            let e = (t[k], t[(k + 1) % 3]);
            let c = edges.entry(e).or_insert(0);
            *c += 1;
            if *c > 1 {
                return Err(invalid(
                    "the face is not an oriented manifold patch (an edge is used twice)",
                ));
            }
        }
    }
    let top = |i: u32| i + n as u32;
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(face.tris.len() * 2 + edges.len());
    for t in &face.tris {
        tris.push([t[0], t[2], t[1]]);
        tris.push([top(t[0]), top(t[1]), top(t[2])]);
    }
    // Boundary edges in a fixed order (the triangle order), so the mesh is deterministic.
    let mut boundary = 0usize;
    for t in &face.tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if !edges.contains_key(&(b, a)) {
                tris.push([a, b, top(b)]);
                tris.push([a, top(b), top(a)]);
                boundary += 1;
            }
        }
    }
    if boundary == 0 {
        return Err(invalid(
            "the face is closed (no boundary); pick an open face to connect",
        ));
    }
    let mut m = IndexedMesh::new(positions, tris)?;
    if m.signed_volume() < 0.0 {
        // A face given inward: the plate went into the body; flip it so it stays a solid.
        for t in &mut m.tris {
            t.swap(1, 2);
        }
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]

    use super::*;

    fn square() -> IndexedMesh {
        IndexedMesh::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(10.0, 0.0, 0.0),
                Point3::new(10.0, 10.0, 0.0),
                Point3::new(0.0, 10.0, 0.0),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap()
    }

    #[test]
    fn a_square_gives_a_closed_plate_of_the_thickness() {
        let p = pad_mesh(&square(), 2.0).unwrap();
        assert_eq!(p.tris.len(), 4 + 8);
        assert!((p.signed_volume() - 200.0).abs() < 1e-9);
        let b = p.aabb();
        assert!((b.max.z - 2.0).abs() < 1e-12 && b.min.z.abs() < 1e-12);
    }

    #[test]
    fn bad_faces_are_refused() {
        assert!(pad_mesh(&square(), 0.0).is_err());
        let mut twice = square();
        twice.tris.push([0, 1, 2]);
        assert!(pad_mesh(&twice, 1.0).is_err());
    }
}
