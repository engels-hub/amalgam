//! MESH-25 without a kernel: the prismatic face regions of the 20 MESH-12 parts (solids of
//! revolution with planes, cylinders, cones, spheres and a torus; K-gon prisms with round
//! holes; rectilinear extrusions) match their true faces, with no planar facet fallback;
//! determinism, the method check of `convert` and cancellation.

use amg_features::mesh::to_brep::{ConvertMethod, EdgeCurve, prismatic_faces};
use amg_mesh::PrimitiveKind;

use super::*;

fn opts() -> ConvertOpts {
    ConvertOpts {
        method: ConvertMethod::Prismatic,
        ..ConvertOpts::default()
    }
}

#[test]
fn prismatic_regions_are_the_true_faces_of_the_mesh12_parts() {
    for part in segment_common::all_parts(false) {
        let f = prismatic_faces(&part.mesh, &opts(), &JobCtx::detached()).unwrap();
        let true_faces = part.truth.iter().max().map_or(0, |&m| m as usize + 1);
        let pred: Vec<u32> = f.region_of_tri.clone();
        let matched = segment_common::matched_fraction(&part.truth, &pred);
        let kinds: Vec<String> = f
            .regions
            .iter()
            .map(|r| format!("{:?}", r.primitive.kind()))
            .collect();
        println!(
            "{:<22} {:>6} tris: {} regions ({} true), matched {matched:.4}, {} facets, \
             edges L/C/B {}/{}/{}, residual {:.1e}: {}",
            part.name,
            part.mesh.face_count(),
            f.regions.len(),
            true_faces,
            f.facet_faces(),
            f.edges.iter().filter(|&&e| e == EdgeCurve::Line).count(),
            f.edges.iter().filter(|&&e| e == EdgeCurve::Circle).count(),
            f.edges.iter().filter(|&&e| e == EdgeCurve::BSpline).count(),
            f.max_residual,
            kinds.join(" ")
        );
        assert!(f.is_closed(), "{}", part.name);
        assert_eq!(f.regions.len(), true_faces, "{}: regions", part.name);
        assert!((matched - 1.0).abs() < 1e-12, "{}: {matched}", part.name);
        assert_eq!(f.facet_faces(), 0, "{}", part.name);
        assert!(f.max_residual < 1e-6, "{}: {}", part.name, f.max_residual);
    }
}

#[test]
fn the_revolved_parts_get_their_curved_kinds() {
    let mut seen = std::collections::HashSet::new();
    for i in 0..10 {
        let part = segment_common::build(i, false);
        let f = prismatic_faces(&part.mesh, &opts(), &JobCtx::detached()).unwrap();
        for r in &f.regions {
            seen.insert(format!("{:?}", r.primitive.kind()));
        }
        assert!(
            f.faces_of_kind(PrimitiveKind::Plane) < f.faces.len(),
            "{}",
            part.name
        );
    }
    for k in ["Plane", "Cylinder", "Cone", "Sphere", "Torus"] {
        assert!(seen.contains(k), "{k} in {seen:?}");
    }
}

#[test]
fn prismatic_faces_are_deterministic() {
    let part = segment_common::build(3, false);
    let a = prismatic_faces(&part.mesh, &opts(), &JobCtx::detached()).unwrap();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(1)
        .build()
        .unwrap();
    let b = pool.install(|| prismatic_faces(&part.mesh, &opts(), &JobCtx::detached()).unwrap());
    assert_eq!(a, b);
}

#[test]
fn convert_stays_faceted_and_a_cancelled_job_stops_the_prismatic_faces() {
    let m = grid_box([10.0, 10.0, 10.0], 2);
    let e = amg_features::mesh::to_brep::convert(
        amg_doc::naming::default_kernel(),
        &m,
        &opts(),
        &JobCtx::detached(),
    )
    .unwrap_err();
    assert!(
        matches!(e, amg_features::mesh::MeshFeatureError::InvalidOption(_)),
        "{e:?}"
    );
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let ctx = JobCtx::with_token(token);
    let e = prismatic_faces(&segment_common::build(0, false).mesh, &opts(), &ctx).unwrap_err();
    assert!(amg_core::Diagnostic::is_cancelled(&e), "{e:?}");
}
