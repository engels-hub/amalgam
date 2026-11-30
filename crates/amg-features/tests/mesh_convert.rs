//! MESH-13: mesh → B-rep, faceted (`amg_features::mesh::to_brep`, `mesh.convert`).
//!
//! Without OCCT: the planar regions and loops (face counts, holes, collinear merging, open and
//! non-manifold input), and the feature's clean "kernel not available" error. With
//! `--features occt`: valid closed solids with one face per planar region and the mesh volume
//! to 1e-9, the timing budget, the box with a through hole, open input, and the feature's
//! undo / save / load lifecycle and goldens.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "tests"
)]

#[path = "../../amg-mesh/tests/segment_common/mod.rs"]
mod segment_common;

use std::sync::{Arc, OnceLock};

use amg_core::Point3;
use amg_doc::{
    BodyGeom, BodyId, Command, CreatedId, Dependency, Document, Feature, FeatureBox, FeatureError,
    FeatureId, FeatureOutput, Health, RecomputeCtx,
};
use amg_features::mesh::MeshConvertFeature;
use amg_features::mesh::to_brep::{ConvertOpts, planar_faces};
use amg_jobs::{JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::IndexedMesh;
use serde::{Deserialize, Serialize};

// ----------------------------------------------------------------------------- fixtures

/// Test-only mesh source: creates body slot 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct ConvertMeshSource {
    mesh: IndexedMesh,
}

impl Feature for ConvertMeshSource {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![amg_doc::BodyChange {
                id: ctx.new_body_id(0),
                change: amg_doc::BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(self.mesh.clone())),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(ConvertMeshSource, "test.mesh_convert_source", version = 1);

fn jobs() -> &'static JobSystem {
    static JOBS: OnceLock<JobSystem> = OnceLock::new();
    JOBS.get_or_init(|| JobSystem::new(JobSystemConfig::default()).unwrap())
}

fn body(origin: FeatureId) -> BodyId {
    BodyId { origin, slot: 0 }
}

fn add_feature(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

fn health(doc: &Document, id: FeatureId) -> Health {
    doc.evaluated().node(id).unwrap().health.clone()
}

/// An axis box `[0, s]` with `g` cells per side on each face, outward.
fn grid_box(s: [f64; 3], g: u32) -> IndexedMesh {
    let mut pos: Vec<Point3> = Vec::new();
    let mut look = std::collections::HashMap::new();
    let mut tris = Vec::new();
    let mut v = |p: [u32; 3], pos: &mut Vec<Point3>| -> u32 {
        *look.entry(p).or_insert_with(|| {
            pos.push(Point3::new(
                s[0] * f64::from(p[0]) / f64::from(g),
                s[1] * f64::from(p[1]) / f64::from(g),
                s[2] * f64::from(p[2]) / f64::from(g),
            ));
            u32::try_from(pos.len() - 1).unwrap()
        })
    };
    for axis in 0..3 {
        for side in [0, g] {
            for i in 0..g {
                for j in 0..g {
                    let (a1, a2) = ((axis + 1) % 3, (axis + 2) % 3);
                    let c = |di: u32, dj: u32| {
                        let mut p = [0u32; 3];
                        p[axis] = side;
                        p[a1] = i + di;
                        p[a2] = j + dj;
                        p
                    };
                    let q: Vec<u32> = [c(0, 0), c(1, 0), c(1, 1), c(0, 1)]
                        .iter()
                        .map(|&p| v(p, &mut pos))
                        .collect();
                    if side == g {
                        tris.push([q[0], q[1], q[2]]);
                        tris.push([q[0], q[2], q[3]]);
                    } else {
                        tris.push([q[0], q[2], q[1]]);
                        tris.push([q[0], q[3], q[2]]);
                    }
                }
            }
        }
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// 1-to-4 midpoint subdivision (stays welded and coplanar; every new boundary vertex is
/// collinear).
fn subdivide(m: &IndexedMesh) -> IndexedMesh {
    let mut pos = m.positions.clone();
    let mut mid = std::collections::HashMap::new();
    let mut tris = Vec::with_capacity(4 * m.tris.len());
    for t in &m.tris {
        let mut e = [0u32; 3];
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let key = (a.min(b), a.max(b));
            e[k] = *mid.entry(key).or_insert_with(|| {
                pos.push((m.positions[a as usize] + m.positions[b as usize]) * 0.5);
                u32::try_from(pos.len() - 1).unwrap()
            });
        }
        tris.push([t[0], e[0], e[2]]);
        tris.push([e[0], t[1], e[1]]);
        tris.push([e[2], e[1], t[2]]);
        tris.push([e[0], e[1], e[2]]);
    }
    IndexedMesh::new(pos, tris).unwrap()
}

/// Number of coplanar true faces of a MESH-12 part, when every true face is planar:
/// rectilinear extrusions (true face count) and prisms (top, bottom, sides, and one facet per
/// angular step of every hole wall).
fn prism_regions(part: &segment_common::Part) -> usize {
    match part.name {
        "square_counterbore" => 2 + 4 + 72 + 72 + 1, // top, bottom, 4 sides, 2 bores, step
        "hex_through_hole" => 2 + 6 + 72,
        "triangle_counterbore" => 2 + 3 + 72 + 72 + 1,
        "octagon_through_hole" => 2 + 8 + 80,
        _ => part.truth.iter().max().map_or(0, |&m| m as usize + 1),
    }
}

/// The MESH-12 parts whose true faces are all planar (prisms and rectilinear extrusions).
fn planar_parts() -> Vec<segment_common::Part> {
    (10..segment_common::PART_COUNT)
        .map(|i| segment_common::build(i, false))
        .collect()
}

/// The 10 k-triangle mechanical mesh of the Done-when: the hex prism with a through hole
/// (MESH-12 fixture), subdivided once.
fn mechanical() -> (IndexedMesh, usize) {
    let part = segment_common::build(11, false);
    assert_eq!(part.name, "hex_through_hole");
    let regions = prism_regions(&part);
    (subdivide(&part.mesh), regions)
}

// ----------------------------------------------------------------------------- no kernel

#[test]
fn planar_regions_match_the_true_faces_of_the_planar_parts() {
    for part in planar_parts() {
        let f = planar_faces(&part.mesh, &ConvertOpts::default(), &JobCtx::detached()).unwrap();
        assert!(f.is_closed(), "{}", part.name);
        assert_eq!(f.regions, prism_regions(&part), "{}", part.name);
        assert_eq!(f.faces.len(), f.regions, "{}", part.name);
        // Every triangle of one true face is in one region.
        let mut seen = std::collections::HashMap::new();
        for (t, &r) in part.truth.iter().zip(&f.region_of_tri) {
            if part.name.ends_with("hole") || part.name.ends_with("counterbore") {
                continue; // hole walls are several facets of one true face
            }
            assert_eq!(*seen.entry(*t).or_insert(r), r, "{}", part.name);
        }
    }
}

#[test]
fn a_box_with_a_through_hole_has_ten_faces_and_two_holed_caps() {
    let part = segment_common::build(18, false);
    assert_eq!(part.name, "square_frame");
    let f = planar_faces(&part.mesh, &ConvertOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(f.regions, 10);
    assert_eq!(f.faces.len(), 10);
    let holed: Vec<_> = f.faces.iter().filter(|x| !x.holes.is_empty()).collect();
    assert_eq!(holed.len(), 2, "top and bottom have the hole");
    for x in &f.faces {
        assert_eq!(x.outer.len(), 4, "collinear vertices merged");
        for h in &x.holes {
            assert_eq!(h.len(), 4);
        }
    }
}

#[test]
fn subdivision_only_adds_collinear_vertices() {
    let (m, regions) = mechanical();
    let f = planar_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(f.regions, regions);
    let base = segment_common::build(11, false);
    let g = planar_faces(&base.mesh, &ConvertOpts::default(), &JobCtx::detached()).unwrap();
    let count = |p: &amg_features::mesh::to_brep::PlanarFaces| -> usize {
        p.faces
            .iter()
            .map(|x| x.outer.len() + x.holes.iter().map(Vec::len).sum::<usize>())
            .sum()
    };
    assert_eq!(count(&f), count(&g));
    assert!(f.merged_vertices > g.merged_vertices);
}

#[test]
fn non_manifold_and_empty_meshes_are_refused() {
    let mut m = grid_box([10.0, 10.0, 10.0], 2);
    m.tris.push(m.tris[0]);
    let m = IndexedMesh::new(m.positions.clone(), m.tris.clone()).unwrap();
    let e = planar_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).unwrap_err();
    assert!(e.to_string().contains("non-manifold"), "{e}");
    let empty = IndexedMesh::new(Vec::new(), Vec::new()).unwrap();
    assert!(planar_faces(&empty, &ConvertOpts::default(), &JobCtx::detached()).is_err());
}

#[test]
fn a_cancelled_job_stops_the_conversion() {
    let (m, _) = mechanical();
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let ctx = JobCtx::with_token(token);
    let e = planar_faces(&m, &ConvertOpts::default(), &ctx).unwrap_err();
    assert!(amg_core::Diagnostic::is_cancelled(&e), "{e:?}");
}

#[test]
fn the_feature_is_registered_and_round_trips() {
    amg_features::mesh::link();
    let f = FeatureBox::new(MeshConvertFeature::new(body(FeatureId(3))));
    let s = serde_json::to_string(&f).unwrap();
    assert!(s.contains("mesh.convert"), "{s}");
    let back: FeatureBox = serde_json::from_str(&s).unwrap();
    assert!(!back.is_unknown());
    assert_eq!(back, f);
}

#[cfg(not(feature = "occt"))]
#[test]
fn without_a_kernel_the_feature_fails_cleanly() {
    amg_features::mesh::link();
    let mut doc = Document::new("convert");
    let a = add_feature(
        &mut doc,
        FeatureBox::new(ConvertMeshSource {
            mesh: grid_box([10.0, 10.0, 10.0], 2),
        }),
    );
    let c = add_feature(&mut doc, FeatureBox::new(MeshConvertFeature::new(body(a))));
    doc.recompute_blocking(jobs()).unwrap();
    match health(&doc, c) {
        Health::Error(d) => assert!(d.message.contains("not available"), "{}", d.message),
        other => panic!("{other:?}"),
    }
}

#[cfg(feature = "occt")]
#[path = "mesh_convert/occt.rs"]
mod occt;

#[path = "mesh_convert/prismatic_fit.rs"]
mod prismatic_fit;

#[cfg(feature = "occt")]
#[path = "mesh_convert/prismatic.rs"]
mod prismatic;
