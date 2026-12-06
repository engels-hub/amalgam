//! Unit tests of the conversion helpers (FRM-06).

#![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

use amg_core::Point3;
use amg_nurbs::{Grid, KnotVector, NurbsSurface};

use super::build::{blossom_weights, cell_net, dual};
use super::plan::{CORNER, DomainMap, face_edge_point, root_side_edge};
use super::*;

/// A bicubic polynomial evaluated through its Bézier net reproduces the samples it came from,
/// and the blossom at `(s, s, s)` is the point itself.
#[test]
fn cell_net_reproduces_a_bicubic() {
    let f = |st: [f64; 2]| {
        let [u, v] = st;
        Point3::new(
            u * u * u - 2.0 * u * v + v,
            3.0 * v * v * v * u + u * u,
            1.0 + u * v * v - v * v * v,
        )
    };
    let net = cell_net(f, [0.25, 0.5], [0.5, 1.0]);
    let bern = |t: f64| blossom_weights([t, t, t]);
    for (u, v) in [(0.25, 0.5), (0.3, 0.7), (0.5, 1.0), (0.41, 0.93)] {
        let (s, t) = ((u - 0.25) / 0.25, (v - 0.5) / 0.5);
        let (bu, bv) = (bern(s), bern(t));
        let mut p = Point3::ZERO;
        for i in 0..4 {
            for j in 0..4 {
                p += net[i][j] * (bu[i] * bv[j]);
            }
        }
        assert!((p - f([u, v])).length() < 1e-13, "{u} {v}");
    }
}

/// Blossom extraction of a clamped C2 cubic spline (with a double knot) from its own Bézier
/// pieces gives back its control points.
#[test]
fn dual_functionals_recover_control_points() {
    let knots = vec![
        0.0, 0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0,
    ];
    let lines = [0.0, 0.25, 0.5, 0.75, 1.0];
    let n = knots.len() - 4;
    let poles: Vec<Point3> = (0..n)
        .map(|i| Point3::new(i as f64, (i * i) as f64 * 0.3, (i as f64).sin()))
        .collect();
    // A surface constant in v, to use the 2D evaluator.
    let grid = Grid::new(n, 2, poles.iter().flat_map(|&p| [p, p]).collect()).unwrap();
    let s = NurbsSurface::new(
        [3, 1],
        [
            KnotVector::new(knots.clone()).unwrap(),
            KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).unwrap(),
        ],
        grid,
        None,
    )
    .unwrap();
    for corner in [false, true] {
        for (i, want) in poles.iter().enumerate() {
            let (cell, w) = dual(&knots, &lines, i, corner && i >= 2);
            let net = cell_net(
                |st| s.eval(st[0], 0.5),
                [lines[cell], lines[cell + 1]],
                [0.0, 1.0],
            );
            let got: Point3 = (0..4).map(|k| net[k][0] * w[k]).sum();
            assert!((got - *want).length() < 1e-12, "pole {i}: {got} vs {want}");
            if corner && i >= 2 {
                assert!(cell > 0, "pole {i} avoids the corner cell");
            }
        }
    }
}

#[test]
fn domain_map_round_trips_and_keeps_orientation() {
    for rot in 0..4 {
        let m = DomainMap {
            face: FaceId(0),
            root_sub: 0,
            n: 4,
            origin: [0.5, 0.0],
            size: 0.5,
            rot,
            h: 0.5,
        };
        for st in [[0.0, 0.0], [0.25, 0.75], [1.0, 0.5]] {
            let back = m.local(m.uv(st));
            assert!((back[0] - st[0]).abs() < 1e-15 && (back[1] - st[1]).abs() < 1e-15);
        }
        // (0, 0) of the patch is corner `rot` of the square; the axes turn CCW.
        let o = m.uv([0.0, 0.0]);
        let c = CORNER[rot as usize];
        assert_eq!(o, [0.5 + 0.5 * c[0], 0.5 * c[1]]);
        let du = [m.uv([1.0, 0.0])[0] - o[0], m.uv([1.0, 0.0])[1] - o[1]];
        let dv = [m.uv([0.0, 1.0])[0] - o[0], m.uv([0.0, 1.0])[1] - o[1]];
        assert!(
            du[0] * dv[1] - du[1] * dv[0] > 0.0,
            "rotation {rot} keeps orientation"
        );
    }
}

#[test]
fn face_edge_points_match_root_sides() {
    // Quad: side r at t ↔ edge r at t.
    for r in 0..4 {
        for t in [0.0, 0.25, 1.0] {
            let (sub, uv) = face_edge_point(4, r, t);
            assert_eq!(sub, 0);
            let (k, t2) = root_side_edge(4, 0, r, uv).unwrap();
            assert_eq!((k, t2), (r, t));
        }
    }
    // Pentagon: the first half of edge 2 is sub 2's v = 0 side, the second half sub 3's u = 0.
    let (s, uv) = face_edge_point(5, 2, 0.25);
    assert_eq!((s, uv), (2, [0.5, 0.0]));
    assert_eq!(root_side_edge(5, 2, 0, uv), Some((2, 0.25)));
    let (s, uv) = face_edge_point(5, 2, 0.75);
    assert_eq!((s, uv), (3, [0.0, 0.5]));
    assert_eq!(root_side_edge(5, 3, 3, uv), Some((2, 0.75)));
}

#[test]
fn tags_do_not_collide() {
    let f = face_tag(FaceId(7), 3);
    let e = edge_tag(EdgeId(7), 3);
    let i = inner_edge_tag(FaceId(7), 3, 0);
    assert_eq!(f.0, (7 << 8) | 3);
    assert!(e.0 >> 63 == 1 && (e.0 >> 62) & 1 == 0);
    assert!(i.0 >> 62 == 3);
    assert_ne!(f, e);
    assert_ne!(e, i);
}
