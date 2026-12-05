#![allow(clippy::float_cmp, reason = "exact values")]

use amg_core::{Point3, Tolerance};

use super::*;
use crate::SHARPNESS_INFINITE;
use crate::cage::tests::{grid, unit_cube};
use crate::options::SubdOptions;

#[test]
fn cube_refinement_counts() {
    let c = unit_cube(SubdOptions::default());
    for level in 0..=3u8 {
        let (pts, faces) = refine_points(&c, level);
        let nf = 6 * 4usize.pow(u32::from(level));
        assert_eq!(faces.len(), nf);
        // Closed quad mesh: V − E + F = 2, E = 2F.
        assert_eq!(pts.len(), 2 + nf);
        let m = refine(&c, level);
        assert_eq!(m.quads.len(), nf);
        assert_eq!(m.quad_face.len(), nf);
        assert_eq!(m.positions.len(), pts.len());
        assert_eq!(m.level, level);
    }
}

#[test]
fn quad_faces_remember_their_root() {
    let c = unit_cube(SubdOptions::default());
    let m = refine(&c, 2);
    for (q, f) in m.quads.iter().zip(&m.quad_face) {
        // Every refined quad of root face f has its centroid near that face of the cube.
        let cen = q.iter().map(|&v| m.positions[v as usize]).sum::<Point3>() / 4.0;
        let root = c.face_vertices(*f);
        let rc = root.iter().map(|&v| c.position(v)).sum::<Point3>() / 4.0;
        assert!(cen.distance(rc) < 0.6, "{f:?}");
    }
}

#[test]
fn planar_grid_reproduces_linear_functions() {
    // Uniform cubic B-splines reproduce linear functions: interior limit points of a regular
    // planar grid are the control points themselves.
    let c = grid(4, 4);
    let lim = limit_of_vertices(&c);
    for (v, s) in c.vertices().zip(&lim) {
        if c.valence(v) == 4 && !c.is_boundary_vertex(v) {
            assert!(s.point.distance(c.position(v)) < 1e-12);
            assert!(s.du.cross(s.dv).z > 0.0);
        }
        assert!(s.point.z.abs() < 1e-12);
    }
    // Boundary edge points and corners stay on the boundary (EdgeAndCorner).
    assert!(lim[0].point.distance(c.position(VertId(0))) < 1e-12);
}

#[test]
fn infinitely_sharp_cube_stays_a_cube() {
    let c = unit_cube(SubdOptions::default());
    let all: Vec<_> = c.edges().collect();
    let c = c.with_edge_sharpness(&all, SHARPNESS_INFINITE).unwrap();
    let m = refine(&c, 3);
    for p in &m.positions {
        let on_face = [p.x, p.y, p.z]
            .iter()
            .any(|&x| x.abs() < 1e-12 || (x - 1.0).abs() < 1e-12);
        assert!(on_face, "{p:?}");
    }
}

#[test]
fn cube_limit_normals_point_out() {
    let c = unit_cube(SubdOptions::default());
    let m = refine(&c, 2);
    let centre = Point3::splat(0.5);
    for (p, n) in m.positions.iter().zip(&m.normals) {
        assert!(n.get().dot(*p - centre) > 0.0);
    }
}

#[test]
fn level_zero_of_ngons_is_level_one() {
    let p = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(0.5, 1.6, 0.0),
    ];
    let c = SubdCage::from_polygons(
        &p,
        &[vec![0, 1, 2, 4, 3]],
        SubdOptions::default(),
        &Tolerance::DEFAULT,
    )
    .unwrap();
    let m = refine(&c, 0);
    assert_eq!(m.level, 1);
    assert_eq!(m.quads.len(), 5);
    let (_, f0) = refine_points(&c, 0);
    assert_eq!(f0, vec![vec![0, 1, 2, 4, 3]]);
}

use crate::cage::{SubdCage, VertId};
