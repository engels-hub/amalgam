//! FEM-02: meshing programmatic surfaces with fTetWild (feature `tetwild`): volume, orientation,
//! patch transfer, edge nodes, quality, multi-body, cancellation.

#![cfg(feature = "tetwild")]

mod common;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use amg_core::Point3;
use amg_fem::mesh::{
    FTetWild, MeshSettings, MesherChoice, SizeField, SizeMode, SurfaceInput, TetMesher,
    UNASSIGNED_PATCH, is_clean, mesher, tet_mesh, transfer_patches,
};
use amg_fem::{BodyIx, FemError, PatchId};
use amg_jobs::{CancelToken, JobCtx};

fn settings(mm: f64) -> MeshSettings {
    MeshSettings {
        size: SizeMode::Absolute { mm },
        mesher: MesherChoice::FTetWild,
        ..MeshSettings::default()
    }
}

#[test]
fn box_with_six_patches() {
    let b = common::box_body(Point3::ZERO, Point3::new(40.0, 20.0, 10.0), 4, 0);
    let input = SurfaceInput { bodies: vec![b] };
    let m = tet_mesh(&input, &settings(4.0), &JobCtx::detached()).unwrap();
    let q = m.quality(3);
    assert_eq!(q.inverted, 0, "{q:?}");
    let v = m.volume(BodyIx(0));
    assert!((v - 8000.0).abs() < 0.01 * 8000.0, "volume {v}");
    assert!(m.boundary.iter().all(|f| f.patch != UNASSIGNED_PATCH));
    assert_eq!(m.tags.facets, m.boundary.len());
    assert!(m.tags.ambiguous_fraction() < 0.01, "{:?}", m.tags);
    // Every face of the box got facets, and the tagged area matches the face area.
    for p in 0..6 {
        let area: f64 = m
            .boundary
            .iter()
            .filter(|f| f.patch == PatchId(p))
            .map(|f| {
                let [a, b, c] = m.facet_corners(f);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum();
        let want = input.bodies[0].patch_area(PatchId(p));
        assert!(
            (area - want).abs() < 0.02 * want,
            "patch {p}: {area} vs {want}"
        );
    }
    // Edge nodes lie on the box edges (two coordinates on the bounds, within the envelope).
    assert!(!m.edge_nodes.is_empty());
    let tol = 2.0 * m.envelope + 1e-9;
    for n in &m.edge_nodes {
        let p = m.nodes[n.0 as usize];
        let on = [
            (p.x.abs() < tol) || ((p.x - 40.0).abs() < tol),
            (p.y.abs() < tol) || ((p.y - 20.0).abs() < tol),
            (p.z.abs() < tol) || ((p.z - 10.0).abs() < tol),
        ];
        assert!(on.iter().filter(|&&b| b).count() >= 2, "{p}");
    }
    // Outward facets: the facet normal points away from the box centre.
    let c = Point3::new(20.0, 10.0, 5.0);
    for f in &m.boundary {
        let [a, b, d] = m.facet_corners(f);
        let n = (b - a).cross(d - a);
        assert!(n.dot((a + b + d) / 3.0 - c) > 0.0);
    }
    assert_eq!(m.content_hash(), m.clone().content_hash());
}

#[test]
fn cylinder_volume_and_patches() {
    let seg = 64;
    let b = common::cylinder(10.0, 30.0, seg, 0);
    let input = SurfaceInput { bodies: vec![b] };
    let m = tet_mesh(&input, &settings(3.0), &JobCtx::detached()).unwrap();
    let want = common::polygon_cylinder_volume(10.0, 30.0, seg);
    let v = m.volume(BodyIx(0));
    assert!((v - want).abs() < 0.01 * want, "volume {v} vs {want}");
    assert_eq!(m.quality(3).inverted, 0);
    let patches: std::collections::BTreeSet<_> = m.boundary.iter().map(|f| f.patch).collect();
    assert_eq!(patches.len(), 3);
    assert!(m.tags.ambiguous_fraction() < 0.01, "{:?}", m.tags);
}

#[test]
fn two_bodies_are_meshed_separately() {
    let a = common::box_body(Point3::ZERO, Point3::splat(10.0), 1, 0);
    let b = common::box_body(
        Point3::new(10.0, 0.0, 0.0),
        Point3::new(20.0, 10.0, 10.0),
        1,
        1,
    );
    let input = SurfaceInput { bodies: vec![a, b] };
    let m = tet_mesh(&input, &settings(2.5), &JobCtx::detached()).unwrap();
    for body in [BodyIx(0), BodyIx(1)] {
        let v = m.volume(body);
        assert!((v - 1000.0).abs() < 10.0, "body {body:?}: {v}");
    }
    // No node is shared between the bodies.
    let mut owner = vec![None; m.nodes.len()];
    for e in 0..m.elem_count() {
        for n in m.elems.corners(e) {
            let o = owner[n as usize].get_or_insert(m.elem_body[e]);
            assert_eq!(*o, m.elem_body[e]);
        }
    }
    assert!(
        m.boundary
            .iter()
            .all(|f| f.body == m.elem_body[f.elem as usize])
    );
}

#[test]
fn model_based_default_size() {
    // 100 mm cube at the default 10 %: about 10 mm edges.
    let b = common::box_body(Point3::ZERO, Point3::splat(100.0), 2, 0);
    let input = SurfaceInput { bodies: vec![b] };
    let s = MeshSettings {
        mesher: MesherChoice::FTetWild,
        ..MeshSettings::default()
    };
    assert!((SizeField::build(&input, &s).unwrap().global() - 10.0).abs() < 1e-12);
    let m = tet_mesh(&input, &s, &JobCtx::detached()).unwrap();
    assert!(
        m.elem_count() > 500 && m.elem_count() < 20_000,
        "{}",
        m.elem_count()
    );
}

#[test]
fn auto_picks_tetgen_only_for_clean_input() {
    // QUESTIONS #71: TetGen for clean closed input when built in, fTetWild otherwise.
    let mut open = common::box_body(Point3::ZERO, Point3::splat(10.0), 1, 0);
    open.tris.truncate(10);
    open.patch.truncate(10);
    assert!(!is_clean(&open));
    let dirty = SurfaceInput { bodies: vec![open] };
    assert_eq!(
        mesher(MesherChoice::Auto, &dirty).unwrap().name(),
        FTetWild::NAME
    );

    let b = common::box_body(Point3::ZERO, Point3::splat(10.0), 1, 0);
    assert!(is_clean(&b));
    let input = SurfaceInput { bodies: vec![b] };
    let m = mesher(MesherChoice::Auto, &input).unwrap();
    if cfg!(feature = "tetgen") {
        assert_eq!(m.name(), "TetGen");
    } else {
        assert_eq!(m.name(), FTetWild::NAME);
        assert!(matches!(
            mesher(MesherChoice::TetGen, &input),
            Err(FemError::MesherUnavailable("TetGen"))
        ));
    }
    assert!(FTetWild::default().version().starts_with("fTetWild "));
}

#[test]
fn transfer_patches_rejects_a_missing_body() {
    let b = common::box_body(Point3::ZERO, Point3::splat(10.0), 1, 0);
    let input = SurfaceInput { bodies: vec![b] };
    let mut m = FTetWild::default()
        .mesh(&input, &SizeField::uniform(3.0), &JobCtx::detached())
        .unwrap();
    assert!(m.boundary.iter().all(|f| f.patch == UNASSIGNED_PATCH));
    let r = transfer_patches(&mut m, &SurfaceInput::default(), &JobCtx::detached());
    assert!(matches!(r, Err(FemError::InvalidInput(_))), "{r:?}");
}

/// Done-when 4: a cancelled meshing job returns `Cancelled` within 1 s. Cancels a mesh of
/// the budget size (h = 1.8 mm on a Ø40 × 60 cylinder, about 130k tets, about 15 s of work) at
/// several points in time, every fTetWild stage included, and measures the latency. (The
/// longest gap between cancel polls grows with the mesh: 0.21 s at 140k tets, 1.4 s at 1M
/// tets, where TBB's parallel sort of all edges cannot be interrupted; FEM-02 report.)
#[test]
fn timing_cancel_returns_within_one_second() {
    let b = common::cylinder(20.0, 60.0, 128, 0);
    let input = Arc::new(SurfaceInput { bodies: vec![b] });
    let mut worst = Duration::ZERO;
    for delay_ms in [50u64, 300, 1500, 4000, 9000] {
        let token = CancelToken::new();
        let ctx = JobCtx::with_token(token.clone());
        let done = Arc::new(AtomicBool::new(false));
        let input2 = Arc::clone(&input);
        let done2 = Arc::clone(&done);
        let worker = std::thread::spawn(move || {
            let r = tet_mesh(&input2, &settings(1.8), &ctx);
            done2.store(true, Ordering::SeqCst);
            (r.map(|m| m.elem_count()), Instant::now())
        });
        std::thread::sleep(Duration::from_millis(delay_ms));
        let t0 = Instant::now();
        token.cancel();
        let (r, t1) = worker.join().unwrap();
        if done.load(Ordering::SeqCst) && r.is_ok() && t1 < t0 {
            // Finished before the cancel (fast machine): nothing to measure.
            continue;
        }
        let latency = t1.saturating_duration_since(t0);
        assert!(
            matches!(r, Err(FemError::Cancelled)),
            "delay {delay_ms} ms: {r:?}"
        );
        worst = worst.max(latency);
        eprintln!("cancel after {delay_ms} ms: returned in {latency:?}");
    }
    assert!(
        worst < Duration::from_secs(1),
        "worst cancel latency {worst:?}"
    );
}
