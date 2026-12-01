//! IMP-01: the CPU f64 evaluator against fidget (f32 VM) on random closed-form graphs.
//! Feature `fidget-bench` only (fidget is a dev oracle, S08 design note §2).

#![cfg(feature = "fidget-bench")]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::float_cmp,
    reason = "test code"
)]

mod common;

use amg_core::{Point3, Vec3};
use common::Rng;
use common::csg::{self, CsgOpts};
use common::fidget_tree::to_tree;
use fidget::shape::EzShape;
use fidget::vm::VmShape;

fn opts(prims: usize) -> CsgOpts {
    CsgOpts {
        prims,
        extent: 40.0,
        smooth: true,
        modifiers: true,
        fields: true,
        all_prims: false, // no cones (no closed form in the converter) and no half-spaces
        half_spaces: false,
        scale: true,
    }
}

/// Bounds + 5 mm, or a 40 mm cube for an empty solid.
fn region(g: &amg_implicit::SdfGraph) -> amg_core::Aabb3 {
    if g.bounds().is_empty() {
        amg_core::Aabb3::new(Point3::splat(-20.0), Point3::splat(20.0))
    } else {
        g.bounds().expanded(5.0)
    }
}

/// Done-when: values match fidget within 1e-5 relative on random closed-form graphs.
/// Relative to `max(|value|, 1 mm)`: fidget is f32, so near-zero values carry an absolute
/// error of a few f32 ulps of the coordinates.
#[test]
fn values_match_fidget() {
    let mut worst_rel: f64 = 0.0;
    let mut n_vals = 0usize;
    for seed in 0..300u64 {
        let g = csg::graph(
            seed.wrapping_mul(0x9E37_79B9),
            &opts(1 + (seed % 10) as usize),
        );
        let tree = to_tree(&g).expect("closed form");
        let shape = VmShape::from(tree);
        let tape = shape.ez_point_tape();
        let mut eval = VmShape::new_point_eval();
        let mut rng = Rng(seed);
        let b = region(&g);
        for _ in 0..200 {
            // Points on the f32 grid, so both evaluators see the same coordinates.
            let p = rng.in_box(&b);
            let pf = Vec3::new(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64);
            let (v, _) = eval
                .eval(&tape, pf.x as f32, pf.y as f32, pf.z as f32)
                .expect("fidget eval");
            let ours = g.eval(Point3::from(pf));
            let rel = (ours - f64::from(v)).abs() / ours.abs().max(1.0);
            worst_rel = worst_rel.max(rel);
            n_vals += 1;
            assert!(
                rel <= 1e-5,
                "seed {seed}: ours {ours}, fidget {v} at {pf} (rel {rel:e})"
            );
        }
    }
    eprintln!("fidget: {n_vals} values on 300 graphs, worst relative difference {worst_rel:e}");
}

/// Our intervals always overlap fidget's (both enclose the same function; fidget's are f32,
/// hence the 1e-3 mm slack).
#[test]
fn intervals_overlap_fidget() {
    for seed in 0..100u64 {
        let g = csg::graph(seed ^ 0xF1D6, &opts(1 + (seed % 8) as usize));
        let shape = VmShape::from(to_tree(&g).expect("closed form"));
        let tape = shape.ez_interval_tape();
        let mut eval = VmShape::new_interval_eval();
        let mut rng = Rng(seed);
        let region = region(&g);
        for _ in 0..50 {
            let c = rng.in_box(&region);
            let h = rng.range(0.01, 5.0);
            let bx = amg_core::Aabb3::new(c - Vec3::splat(h), c + Vec3::splat(h));
            let ours = g.eval_interval(&bx);
            let (theirs, _) = eval
                .eval(
                    &tape,
                    [bx.min.x as f32, bx.max.x as f32],
                    [bx.min.y as f32, bx.max.y as f32],
                    [bx.min.z as f32, bx.max.z as f32],
                )
                .expect("fidget interval");
            let (lo, hi) = (f64::from(theirs.lower()), f64::from(theirs.upper()));
            assert!(
                ours.lo <= hi + 1e-3 && lo - 1e-3 <= ours.hi,
                "seed {seed}: ours {ours:?}, fidget [{lo}, {hi}]"
            );
        }
    }
}
