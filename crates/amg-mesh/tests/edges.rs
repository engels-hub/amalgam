//! MESH-31 tests: boundary, non-manifold and feature edges (`extract_edges`).
//!
//! `timing_*` prints its measurement and asserts the 200 ms budget only under
//! `AMG_STRICT_TIMING=1`.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]
#![allow(clippy::cast_possible_truncation, clippy::print_stderr)]
#![allow(clippy::float_cmp, reason = "exact cube coordinates")]

mod segment_common;

use std::collections::HashMap;

use amg_core::{Point3, Vec3};
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{
    EdgeExtractOpts, FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh, MeshEdge, MeshEdgeKind,
    MeshError, SegmentOpts, extract_edges, segment_face_groups,
};
use segment_common as parts;

fn edges(m: &IndexedMesh) -> Vec<MeshEdge> {
    extract_edges(m, &EdgeExtractOpts::default(), &JobCtx::detached()).unwrap()
}

fn ends(m: &IndexedMesh, id: u32) -> (Point3, Point3) {
    let t = m.tris[(id / 3) as usize];
    let k = (id % 3) as usize;
    (
        m.positions[t[k] as usize],
        m.positions[t[(k + 1) % 3] as usize],
    )
}

/// A cube of side `size`, each triangle split into four (flat) `levels` times.
fn cube(size: f64, levels: u32) -> IndexedMesh {
    let c = amg_testkit::shapes::cube(Point3::ZERO, size);
    let (mut positions, mut tris) = (c.positions, c.triangles);
    for _ in 0..levels {
        let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
        let mut next = Vec::with_capacity(4 * tris.len());
        for [a, b, c] in tris {
            let mut half = |u: u32, v: u32| {
                *mid.entry((u.min(v), u.max(v))).or_insert_with(|| {
                    positions.push((positions[u as usize] + positions[v as usize]) * 0.5);
                    positions.len() as u32 - 1
                })
            };
            let (ab, bc, ca) = (half(a, b), half(b, c), half(c, a));
            next.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
        }
        tris = next;
    }
    IndexedMesh::new(positions, tris).unwrap()
}

/// A scan of a sphere: every vertex moved radially by up to `noise` mm (seeded by its index).
fn scanned_sphere(radius: f64, subdivisions: u32, noise: f64) -> IndexedMesh {
    let s = amg_testkit::shapes::icosphere(Point3::ZERO, radius, subdivisions);
    let positions = s
        .positions
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let h = (i as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 11;
            let u = h as f64 / (1u64 << 53) as f64;
            p * (1.0 + noise * (2.0 * u - 1.0) / radius)
        })
        .collect();
    IndexedMesh::new(positions, s.triangles).unwrap()
}

/// Whether the segment lies along one of the 12 edges of the cube `[0, size]^3`: two of the
/// three coordinates are on a side of the cube and equal at both ends.
fn on_a_cube_edge(a: Point3, b: Point3, size: f64) -> bool {
    let side = |x: f64| x == 0.0 || x == size;
    (0..3).filter(|&k| a[k] == b[k] && side(a[k])).count() == 2
}

#[test]
fn a_box_has_its_twelve_edges_and_nothing_else() {
    for levels in [0, 3] {
        let m = cube(10.0, levels);
        let found = edges(&m);
        assert_eq!(found.len(), 12 << levels, "levels {levels}");
        assert!(found.iter().all(|e| e.kind == MeshEdgeKind::Feature));
        assert!(found.windows(2).all(|w| w[0].id < w[1].id), "ascending ids");
        let mut length = 0.0;
        for e in &found {
            let (a, b) = ends(&m, e.id);
            assert!(on_a_cube_edge(a, b, 10.0), "{a} {b}");
            length += (b - a).length();
        }
        assert!((length - 120.0).abs() < 1e-9, "{length}");
    }
}

#[test]
fn an_edge_id_is_the_smallest_corner_that_shares_the_edge() {
    let m = cube(10.0, 1);
    let key = |id: u32| {
        let t = m.tris[(id / 3) as usize];
        let k = (id % 3) as usize;
        let (a, b) = (t[k], t[(k + 1) % 3]);
        (a.min(b), a.max(b))
    };
    for e in edges(&m) {
        let first = (0..3 * m.tris.len() as u32)
            .find(|&c| key(c) == key(e.id))
            .unwrap();
        assert_eq!(e.id, first);
    }
}

#[test]
fn smooth_and_scanned_spheres_have_no_edges() {
    for (subdivisions, noise) in [(3, 0.0), (5, 0.0), (5, 0.05), (6, 0.02)] {
        let m = scanned_sphere(20.0, subdivisions, noise);
        assert_eq!(edges(&m), [], "{subdivisions} subdivisions, noise {noise}");
        // Segmented, the sphere is one group: still no edges.
        let mut s = m.clone();
        let groups = segment_face_groups(&mut s, &SegmentOpts::default(), &JobCtx::detached());
        assert_eq!(groups.unwrap(), 1);
        assert_eq!(edges(&s), []);
    }
}

#[test]
fn the_crease_angle_decides_which_edges_are_features() {
    // An icosahedron: its face normals differ by 41.8 degrees.
    let m = scanned_sphere(5.0, 0, 0.0);
    assert_eq!(edges(&m).len(), 30);
    let wide = EdgeExtractOpts {
        crease_angle: 45f64.to_radians(),
    };
    assert_eq!(extract_edges(&m, &wide, &JobCtx::detached()).unwrap(), []);
    for bad in [0.0, -1.0, 4.0, f64::NAN] {
        let o = EdgeExtractOpts { crease_angle: bad };
        assert!(matches!(
            extract_edges(&m, &o, &JobCtx::detached()),
            Err(MeshError::InvalidOption { .. })
        ));
    }
}

#[test]
fn open_and_non_manifold_edges_are_found() {
    // Two flat triangles: four boundary edges, no crease on the shared diagonal.
    let quad = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 1.0),
    ];
    let flat = IndexedMesh::new(quad.clone(), vec![[0, 1, 2], [0, 2, 3]]).unwrap();
    let found = edges(&flat);
    assert_eq!(found.len(), 4);
    assert!(found.iter().all(|e| e.kind == MeshEdgeKind::Boundary));
    assert_eq!(found.iter().map(|e| e.id).collect::<Vec<_>>(), [0, 1, 4, 5]);

    // The second triangle the wrong way round: still flat, still no crease.
    let flipped = IndexedMesh::new(quad.clone(), vec![[0, 1, 2], [0, 3, 2]]).unwrap();
    assert!(
        edges(&flipped)
            .iter()
            .all(|e| e.kind == MeshEdgeKind::Boundary)
    );

    // A third triangle on the diagonal: non-manifold.
    let fan = IndexedMesh::new(quad, vec![[0, 1, 2], [0, 2, 3], [0, 2, 4]]).unwrap();
    let nm: Vec<_> = edges(&fan)
        .into_iter()
        .filter(|e| e.kind == MeshEdgeKind::NonManifold)
        .collect();
    assert_eq!(nm.len(), 1);
    assert_eq!(nm[0].id, 2, "corner 2 of triangle 0 is the diagonal");
}

#[test]
fn triangles_with_a_repeated_vertex_take_no_part() {
    let mut m = cube(10.0, 0);
    let v = m.tris[0];
    m.tris.push([v[0], v[0], v[1]]);
    m.groups = amg_mesh::FaceGroups::new(m.tris.len());
    let found = edges(&m);
    assert_eq!(found.len(), 12);
    assert!(found.iter().all(|e| e.kind == MeshEdgeKind::Feature));
    assert_eq!(edges(&IndexedMesh::new(vec![], vec![]).unwrap()), []);
}

#[test]
fn segmented_meshes_show_group_borders_instead_of_creases() {
    // A segmented box: the six groups' borders are the box edges.
    let mut m = cube(10.0, 3);
    let n = segment_face_groups(&mut m, &SegmentOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(n, 6);
    let found = edges(&m);
    assert_eq!(found.len(), 96);
    assert!(found.iter().all(|e| {
        let (a, b) = ends(&m, e.id);
        on_a_cube_edge(a, b, 10.0)
    }));

    // A border inside a flat face is shown too: the groups decide alone.
    let border = FaceId(0);
    let own = m
        .groups
        .alloc(FaceGroupInfo::new(GroupOrigin::Segmentation));
    m.groups.set(border, own);
    assert!(edges(&m).len() > 96);

    // The box in one segmentation group (too small to split): back to the creases.
    let mut coarse = cube(10.0, 0);
    let n = segment_face_groups(&mut coarse, &SegmentOpts::default(), &JobCtx::detached());
    assert_eq!(n.unwrap(), 1);
    assert_eq!(edges(&coarse).len(), 12);

    // Groups that do not come from a segmentation (import, boolean, fill) do not replace the
    // creases.
    let mut user = cube(10.0, 1);
    let own = user.groups.alloc(FaceGroupInfo::new(GroupOrigin::Cap));
    user.groups.set(FaceId(0), own);
    assert_eq!(edges(&user).len(), 24);
}

#[test]
fn tangent_regions_split_by_segmentation_get_a_border() {
    // A smooth sphere whose upper half is another segmentation group: the equator-like border
    // shows although no crease is above 30 degrees.
    let mut m = scanned_sphere(20.0, 4, 0.0);
    let upper = m
        .groups
        .alloc(FaceGroupInfo::new(GroupOrigin::Segmentation));
    for f in 0..m.tris.len() as u32 {
        if m.face_normal(FaceId(f)).dot(Vec3::Z) > 0.0 {
            m.groups.set(FaceId(f), upper);
        }
    }
    let found = edges(&m);
    assert!(found.len() > 16, "{}", found.len());
    assert!(found.iter().all(|e| {
        let (a, b) = ends(&m, e.id);
        a.z.abs() < 3.0 && b.z.abs() < 3.0
    }));
}

#[test]
fn the_result_does_not_depend_on_the_thread_count() {
    let p = parts::l_bracket_fine(4, true);
    let reference = edges(&p.mesh);
    assert!(!reference.is_empty());
    for threads in [1, 4, 13] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        assert_eq!(pool.install(|| edges(&p.mesh)), reference, "{threads}");
    }
}

#[test]
fn a_cancelled_extraction_returns_cancelled() {
    let token = CancelToken::new();
    token.cancel();
    let r = extract_edges(
        &cube(10.0, 2),
        &EdgeExtractOpts::default(),
        &JobCtx::with_token(token),
    );
    assert!(matches!(r, Err(MeshError::Cancelled)), "{r:?}");
}

/// Done-when 3: edge extraction on a 1 M-triangle mesh takes < 200 ms (also
/// `benches/mesh_edges.rs`).
#[test]
fn timing_one_million_triangles() {
    for (noise, segmented) in [(false, false), (true, false), (false, true)] {
        let mut m = parts::l_bracket_fine(15, noise).mesh;
        assert!(m.face_count() >= 1_000_000, "{}", m.face_count());
        if segmented {
            segment_face_groups(&mut m, &SegmentOpts::default(), &JobCtx::detached()).unwrap();
        }
        let t = std::time::Instant::now();
        let n = edges(&m).len();
        let ms = t.elapsed().as_secs_f64() * 1e3;
        eprintln!(
            "edges of {} tris (noise={noise}, segmented={segmented}): {n} edges in {ms:.1} ms",
            m.face_count()
        );
        assert!(n > 0);
        if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
            assert!(ms < 200.0, "edge extraction took {ms:.1} ms");
        }
    }
}
