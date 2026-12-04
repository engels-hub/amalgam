//! Synthetic shapes of the AM-04 orientation test set: prisms extruded from simple polygons
//! (brackets, wedges, an arch, an overhang ladder, a hook) and seeded random rotations.

#![allow(dead_code, clippy::cast_precision_loss, reason = "test helpers")]

use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_mesh::IndexedMesh;

/// Closed, outward-oriented prism: the simple polygon `profile` (CCW in (u, v)) placed in the
/// plate's (x, z) plane and extruded along +y by `depth`.
pub fn extrude(profile: &[DVec2], depth: f64) -> IndexedMesh {
    let n = profile.len();
    assert!(n >= 3);
    let area2: f64 = (0..n)
        .map(|i| profile[i].perp_dot(profile[(i + 1) % n]))
        .sum();
    let p: Vec<DVec2> = if area2 > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().rev().copied().collect()
    };
    let mut pos = Vec::with_capacity(2 * n);
    for y in [0.0, depth] {
        for q in &p {
            pos.push(DVec3::new(q.x, y, q.y));
        }
    }
    let n32 = n as u32;
    let mut tris = Vec::new();
    for t in ear_clip(&p) {
        tris.push(t);
        tris.push([t[0] + n32, t[2] + n32, t[1] + n32]);
    }
    for i in 0..n32 {
        let j = (i + 1) % n32;
        let (a0, b0, a1, b1) = (i, j, i + n32, j + n32);
        tris.push([a0, b1, b0]);
        tris.push([a0, a1, b1]);
    }
    let m = IndexedMesh::new(pos, tris).expect("valid prism");
    assert!(m.signed_volume() > 0.0, "prism is inside out");
    m
}

/// Ear clipping of a simple CCW polygon (no repeated points).
fn ear_clip(p: &[DVec2]) -> Vec<[u32; 3]> {
    let mut idx: Vec<u32> = (0..p.len() as u32).collect();
    let mut out = Vec::new();
    let cross = |a: DVec2, b: DVec2, c: DVec2| (b - a).perp_dot(c - a);
    let inside = |q: DVec2, a: DVec2, b: DVec2, c: DVec2| {
        cross(a, b, q) >= 0.0 && cross(b, c, q) >= 0.0 && cross(c, a, q) >= 0.0
    };
    let mut guard = 0;
    while idx.len() > 3 {
        guard += 1;
        assert!(guard < 100_000, "ear clipping stuck");
        let n = idx.len();
        let mut clipped = false;
        for k in 0..n {
            let (ia, ib, ic) = (idx[(k + n - 1) % n], idx[k], idx[(k + 1) % n]);
            let (a, b, c) = (p[ia as usize], p[ib as usize], p[ic as usize]);
            if cross(a, b, c) <= 1e-12 {
                continue;
            }
            let blocked = idx
                .iter()
                .any(|&j| j != ia && j != ib && j != ic && inside(p[j as usize], a, b, c));
            if blocked {
                continue;
            }
            out.push([ia, ib, ic]);
            idx.remove(k);
            clipped = true;
            break;
        }
        assert!(clipped, "no ear found (polygon not simple?)");
    }
    out.push([idx[0], idx[1], idx[2]]);
    out
}

fn v(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// L bracket: 40 × 5 foot and a 30 mm upright, 20 deep.
pub fn l_bracket() -> IndexedMesh {
    extrude(
        &[
            v(0.0, 0.0),
            v(40.0, 0.0),
            v(40.0, 5.0),
            v(5.0, 5.0),
            v(5.0, 30.0),
            v(0.0, 30.0),
        ],
        20.0,
    )
}

/// L bracket with a 45° gusset in the corner.
pub fn gusset_bracket() -> IndexedMesh {
    extrude(
        &[
            v(0.0, 0.0),
            v(40.0, 0.0),
            v(40.0, 5.0),
            v(20.0, 5.0),
            v(5.0, 20.0),
            v(5.0, 30.0),
            v(0.0, 30.0),
        ],
        20.0,
    )
}

/// Right-angled wedge 40 × 20, 15 deep.
pub fn wedge() -> IndexedMesh {
    extrude(&[v(0.0, 0.0), v(40.0, 0.0), v(0.0, 20.0)], 15.0)
}

/// An arch: 50 × 25 block with a semicircular opening of radius 15 from below, 12 deep.
pub fn arch() -> IndexedMesh {
    let mut p = vec![v(0.0, 0.0), v(10.0, 0.0)];
    let segs = 24;
    for k in 1..segs {
        let th = std::f64::consts::PI * k as f64 / segs as f64;
        p.push(v(25.0 - 15.0 * th.cos(), 15.0 * th.sin()));
    }
    p.extend([v(40.0, 0.0), v(50.0, 0.0), v(50.0, 25.0), v(0.0, 25.0)]);
    extrude(&p, 12.0)
}

/// Overhang ladder: a 5 mm wall with eight ledges whose undersides slope at 10°, 20°, …, 80°
/// from the horizontal (rise ≤ 6 mm, reach ≤ 8 mm), 10 deep.
pub fn overhang_ladder() -> IndexedMesh {
    let mut right = Vec::new();
    let mut z = 2.0;
    for k in 0..8 {
        let a = (10.0 + 10.0 * k as f64).to_radians();
        let reach = (6.0 / a.tan()).min(8.0);
        let rise = reach * a.tan();
        right.push(v(5.0, z));
        right.push(v(5.0 + reach, z + rise));
        right.push(v(5.0 + reach, z + rise + 1.0));
        right.push(v(5.0, z + rise + 1.0));
        z += rise + 3.0;
    }
    let top = z + 2.0;
    let mut p = vec![v(0.0, 0.0), v(5.0, 0.0)];
    p.extend(right);
    p.extend([v(5.0, top), v(0.0, top)]);
    extrude(&p, 10.0)
}

/// A J hook: 6 mm bar, 40 mm shank, a 20 mm wide bend and a 12 mm lip, 8 deep.
pub fn hook() -> IndexedMesh {
    extrude(
        &[
            v(0.0, 0.0),
            v(26.0, 0.0),
            v(26.0, 18.0),
            v(20.0, 18.0),
            v(20.0, 6.0),
            v(6.0, 6.0),
            v(6.0, 40.0),
            v(0.0, 40.0),
        ],
        8.0,
    )
}

/// A base plate with an arm leaning out at 30° from the horizontal (a strong overhang).
pub fn leaning_arm() -> IndexedMesh {
    let a = 30f64.to_radians();
    let (c, s) = (a.cos(), a.sin());
    let len = 35.0;
    let t = 5.0;
    extrude(
        &[
            v(0.0, 0.0),
            v(20.0, 0.0),
            v(20.0, 5.0),
            v(10.0 + len * c, 5.0 + len * s),
            v(10.0 + len * c - t * s, 5.0 + len * s + t * c),
            v(10.0 - t * s, 5.0 + t * c),
            v(0.0, 5.0 + t * c),
        ],
        15.0,
    )
}

/// A seeded random rotation (Shoemake's uniform quaternion from an LCG).
pub fn random_rotation(seed: u64) -> DQuat {
    let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(1);
    let mut next = || {
        s = s
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let (u1, u2, u3) = (next(), next(), next());
    let tau = std::f64::consts::TAU;
    let (a, b) = ((1.0 - u1).sqrt(), u1.sqrt());
    DQuat::from_xyzw(
        a * (tau * u2).sin(),
        a * (tau * u2).cos(),
        b * (tau * u3).sin(),
        b * (tau * u3).cos(),
    )
    .normalize()
}

/// `m` rotated by `q` about the origin.
pub fn rotated(m: &IndexedMesh, q: DQuat) -> IndexedMesh {
    let pos = m.positions.iter().map(|&p| q * p).collect();
    IndexedMesh::new(pos, m.tris.clone()).expect("valid rotation")
}

/// `m` scaled about the origin.
pub fn scaled(m: &IndexedMesh, f: f64) -> IndexedMesh {
    let pos = m.positions.iter().map(|&p| p * f).collect();
    IndexedMesh::new(pos, m.tris.clone()).expect("valid scale")
}
