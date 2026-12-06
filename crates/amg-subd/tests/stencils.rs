//! FRM-15 Done-when 4: `StencilTable::apply` equals `refine` within 1e-12 × diagonal;
//! `apply_partial` after moving 10 vertices equals a full `apply` (also as a property test).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "tests")]

mod common;

use amg_core::{Point3, Tolerance, Vec3};
use amg_subd::eval::{LimitMesh, StencilTable, refine};
use amg_subd::{
    BoundaryInterp, CageBuilder, CreaseMethod, SHARPNESS_INFINITE, SubdCage, SubdOptions,
    TriangleRule, VertId,
};
use common::Lcg;
use proptest::prelude::*;

fn empty_mesh() -> LimitMesh {
    LimitMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        quads: Vec::new(),
        quad_face: Vec::new(),
        level: 0,
    }
}

fn assert_same(cage: &SubdCage, name: &str, a: &LimitMesh, b: &LimitMesh) -> f64 {
    let diag = cage.bbox().diagonal();
    assert_eq!(a.level, b.level, "{name}: level");
    assert_eq!(a.quads, b.quads, "{name}: quads");
    assert_eq!(a.quad_face, b.quad_face, "{name}: quad faces");
    assert_eq!(a.positions.len(), b.positions.len(), "{name}: vertex count");
    let mut worst = 0.0f64;
    for (i, (p, q)) in a.positions.iter().zip(&b.positions).enumerate() {
        let d = p.distance(*q) / diag;
        assert!(d <= 1e-12, "{name}: vertex {i} off by {d:e} x diag");
        worst = worst.max(d);
    }
    for (i, (n, m)) in a.normals.iter().zip(&b.normals).enumerate() {
        let c = n.get().dot(m.get());
        assert!(c >= 1.0 - 1e-12, "{name}: normal {i}: cos {c}");
    }
    worst
}

/// A pentagonal prism with a triangle-fan cap (n-gons, triangles, creases, boundary).
fn mixed_cage(opts: SubdOptions) -> SubdCage {
    use std::f64::consts::PI;
    let mut b = CageBuilder::new(opts);
    let mut ring = |z: f64, r: f64| -> Vec<VertId> {
        (0..5)
            .map(|i| {
                let a = 2.0 * PI * f64::from(i) / 5.0;
                b.vertex(Point3::new(r * a.cos(), r * a.sin(), z))
            })
            .collect::<Vec<_>>()
    };
    let lo = ring(0.0, 10.0);
    let mid = ring(8.0, 9.0);
    let hi = ring(15.0, 6.0);
    let apex = b.vertex(Point3::new(0.0, 0.0, 19.0));
    let rev: Vec<VertId> = lo.iter().rev().copied().collect();
    b.face(&rev).unwrap();
    for i in 0..5 {
        let j = (i + 1) % 5;
        b.face(&[lo[i], lo[j], mid[j], mid[i]]).unwrap();
        b.face(&[mid[i], mid[j], hi[j], hi[i]]).unwrap();
        b.face(&[hi[i], hi[j], apex]).unwrap();
    }
    b.crease(lo[0], lo[1], SHARPNESS_INFINITE).unwrap();
    b.crease(mid[1], mid[2], 1.5).unwrap();
    b.crease(mid[2], mid[3], 2.5).unwrap();
    b.corner(hi[3], 2.0).unwrap();
    b.finish(&Tolerance::DEFAULT).unwrap()
}

/// An open grid with boundary (both boundary rules).
fn open_grid(opts: SubdOptions) -> SubdCage {
    let n = 5u32;
    let mut b = CageBuilder::new(opts);
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (f64::from(i), f64::from(j));
            b.vertex(Point3::new(3.0 * x, 3.0 * y, (x * 0.7).sin() + 0.3 * y));
        }
    }
    let id = |i: u32, j: u32| VertId(i + (n + 1) * j);
    for j in 0..n {
        for i in 0..n {
            b.face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)])
                .unwrap();
        }
    }
    b.finish(&Tolerance::DEFAULT).unwrap()
}

#[test]
fn apply_equals_refine() {
    let chaikin = SubdOptions {
        crease: CreaseMethod::Chaikin,
        triangles: TriangleRule::Smooth,
        boundary: BoundaryInterp::EdgeOnly,
    };
    let cages = [
        ("c1", common::c1(), 4u8),
        ("c2", common::c2(), 3),
        ("mixed", mixed_cage(SubdOptions::default()), 4),
        ("mixed_chaikin", mixed_cage(chaikin), 4),
        ("grid", open_grid(SubdOptions::default()), 4),
        ("grid_edge_only", open_grid(chaikin), 3),
    ];
    for (name, cage, max_level) in &cages {
        for level in 0..=*max_level {
            let st = StencilTable::build(cage, level);
            let mut out = empty_mesh();
            st.apply(cage, &mut out);
            let want = refine(cage, level);
            let worst = assert_same(cage, &format!("{name} level {level}"), &out, &want);
            let (blocks, rows) = st.counts();
            eprintln!(
                "{name} level {level}: {} points ({blocks} block, {rows} sparse), max {worst:.2e} x diag",
                st.len()
            );
        }
    }
}

/// Moves `k` distinct random vertices by up to `amp` mm.
fn moved(cage: &SubdCage, rng: &mut Lcg, k: usize, amp: f64) -> Vec<(VertId, Point3)> {
    let ids: Vec<VertId> = cage.vertices().collect();
    let mut out: Vec<(VertId, Point3)> = Vec::new();
    while out.len() < k {
        let v = ids[(rng.next() * ids.len() as f64) as usize];
        if out.iter().any(|m| m.0 == v) {
            continue;
        }
        let d = Vec3::new(rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5) * (2.0 * amp);
        out.push((v, cage.position(v) + d));
    }
    out
}

fn check_partial(cage: &SubdCage, level: u8, mv: &[(VertId, Point3)], local: bool) {
    let st = StencilTable::build(cage, level);
    let mut before = empty_mesh();
    st.apply(cage, &mut before);
    let edited = cage.with_positions(mv).unwrap();
    assert!(cage.same_topology(&edited));
    let mut full = empty_mesh();
    st.apply(&edited, &mut full);
    let mut partial = before.clone();
    let ids: Vec<VertId> = mv.iter().map(|m| m.0).collect();
    let touched = st.apply_partial(&edited, &ids, &mut partial);
    assert_eq!(full.positions, partial.positions, "positions");
    assert_eq!(full.normals, partial.normals, "normals");
    // Every point that changed is reported, and the report is sorted and unique.
    for (i, (a, b)) in before.positions.iter().zip(&full.positions).enumerate() {
        if a != b {
            assert!(
                touched.binary_search(&(i as u32)).is_ok(),
                "changed {i} not reported"
            );
        }
    }
    assert!(touched.windows(2).all(|w| w[0] < w[1]));
    if local {
        assert!(
            touched.len() < full.positions.len() / 10,
            "a local edit touched too much: {} of {} ({} cage vertices)",
            touched.len(),
            full.positions.len(),
            cage.vertex_count()
        );
    }
    // And the stencils still reproduce `refine` on the edited cage.
    assert_same(&edited, "edited", &full, &refine(&edited, level));
}

#[test]
fn apply_partial_equals_full_apply_after_moving_ten_vertices() {
    let cage = common::c2();
    let mut rng = Lcg(0x10_0E5);
    for _ in 0..3 {
        let mv = moved(&cage, &mut rng, 10, 2.0);
        check_partial(&cage, 3, &mv, true);
    }
    let c1 = common::c1();
    let mv = moved(&c1, &mut rng, 10, 3.0);
    // C1 has 216 faces: ten moved vertices legitimately reach about half of them.
    check_partial(&c1, 3, &mv, false);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]
    #[test]
    fn apply_partial_equals_apply(seed in any::<u64>(), k in 1usize..12, level in 1u8..3) {
        let cage = mixed_cage(SubdOptions::default());
        let mut rng = Lcg(seed);
        let mv = moved(&cage, &mut rng, k.min(cage.vertex_count()), 2.0);
        // The cage has 16 vertices: a few moves may touch every display point.
        check_partial(&cage, level, &mv, false);
    }
}

#[test]
fn tables_are_send_sync() {
    fn check<T: Send + Sync>() {}
    check::<StencilTable>();
    check::<amg_subd::eval::PatchTable>();
}
