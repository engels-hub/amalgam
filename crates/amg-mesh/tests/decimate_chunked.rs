//! IMP-17: MESH-07 with a collapse filter (`decimate_filtered`) and in parallel chunks
//! (`decimate_chunked`): closed manifold meshes stay watertight, the output is identical across
//! thread counts, the filter bounds every collapse, protected faces are kept, no intersecting
//! pair is added.

#![allow(clippy::unwrap_used, clippy::float_cmp)]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use amg_core::Point3;
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{
    AnalyzeOpts, BvhOpts, ChunkedDecimateOpts, CollapseFilter, DecimateOpts, DecimateTarget,
    IndexedMesh, MeshError, MeshSpatial, SelfIntersectOpts, analyze, decimate, decimate_chunked,
    decimate_filtered, reverse_normals, self_intersections,
};
use amg_testkit::{TriSoup, hausdorff, shapes};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn sphere(r: f64, sub: u32) -> IndexedMesh {
    let s = shapes::icosphere(Point3::ZERO, r, sub);
    IndexedMesh::new(s.positions, s.triangles).unwrap()
}

/// Icosphere with a smooth radial displacement (the MESH-07 benchmark shape).
fn displaced_sphere(sub: u32) -> IndexedMesh {
    let mut m = sphere(10.0, sub);
    for p in &mut m.positions {
        let u = *p / 10.0;
        let d = 1.0 + 0.08 * (3.0 * u.x).sin() * (2.0 * u.y).cos() + 0.04 * (5.0 * u.z).sin();
        *p *= d;
    }
    m
}

fn soup(m: &IndexedMesh) -> TriSoup<'_> {
    TriSoup {
        positions: &m.positions,
        triangles: &m.tris,
    }
}

fn max_error(e: f64) -> DecimateOpts {
    DecimateOpts {
        target: DecimateTarget::MaxError(e),
        preserve_group_borders: false,
        preserve_attributes: false,
        feature_angle: None,
        ..DecimateOpts::default()
    }
}

fn assert_watertight(m: &IndexedMesh, shells: usize) {
    m.validate().unwrap();
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).unwrap();
    assert!(
        r.is_closed && r.is_manifold && r.is_oriented && !r.is_inverted,
        "closed {} manifold {} oriented {} inverted {}",
        r.is_closed,
        r.is_manifold,
        r.is_oriented,
        r.is_inverted
    );
    assert_eq!(r.shells.len(), shells);
}

fn pairs(m: &IndexedMesh) -> usize {
    let s = MeshSpatial::build(Arc::new(m.clone()), &BvhOpts::default(), &ctx()).unwrap();
    self_intersections(&s, &SelfIntersectOpts::default(), &ctx())
        .unwrap()
        .len()
}

/// Many chunks (2.5 mm on a ~20 mm part): watertight, genus kept, close to the input, far
/// fewer faces, identical for 1, 4 and 13 threads; the report adds up.
#[test]
fn chunked_keeps_a_closed_mesh_closed_and_is_thread_independent() {
    let m = displaced_sphere(6);
    let opts = ChunkedDecimateOpts::new(max_error(0.01), 2.5);
    let run = || decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    let (out, rep) = run();
    assert_watertight(&out, 1);
    // Euler characteristic V - E + F with E = 3F / 2 (closed): genus 0.
    assert_eq!(2 * out.positions.len(), out.tris.len() + 4);
    assert_eq!(rep.faces_before, m.tris.len());
    assert_eq!(rep.faces_after, out.tris.len());
    assert!(rep.chunks > 50, "{} chunks", rep.chunks);
    assert_eq!(rep.self_intersections, Some(0));
    assert!(
        out.tris.len() * 4 < m.tris.len(),
        "{} of {}",
        out.tris.len(),
        m.tris.len()
    );
    let (v0, v1) = (m.signed_volume(), out.signed_volume());
    assert!((v0 - v1).abs() < 0.005 * v0, "{v0} vs {v1}");
    let diag = (m.aabb().max - m.aabb().min).length();
    let h = hausdorff(soup(&m), soup(&out), 50_000);
    assert!(h <= 0.002 * diag, "Hausdorff {h} vs diag {diag}");
    for n in [1, 4, 13] {
        let other = rayon::ThreadPoolBuilder::new()
            .num_threads(n)
            .build()
            .unwrap()
            .install(run);
        assert_eq!(other.0.positions, out.positions, "{n} threads");
        assert_eq!(other.0.tris, out.tris, "{n} threads");
        assert_eq!(other.1, rep);
    }
}

/// The chunked passes alone (no final pass) and with the final pass: both watertight; the
/// final pass removes the seam bands of the chunked passes.
#[test]
fn final_pass_removes_the_seams() {
    let m = sphere(10.0, 5);
    let mut opts = ChunkedDecimateOpts::new(max_error(0.05), 4.0);
    opts.final_pass = false;
    let (a, _) = decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    opts.final_pass = true;
    let (b, _) = decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    opts.second_pass = false;
    opts.final_pass = false;
    let (one, _) = decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    for x in [&a, &b, &one] {
        assert_watertight(x, 1);
    }
    let (whole, _) = decimate(&m, &max_error(0.05), &ctx()).unwrap();
    eprintln!(
        "one pass {}, two passes {}, + final {}, one piece {}",
        one.tris.len(),
        a.tris.len(),
        b.tris.len(),
        whole.tris.len()
    );
    assert!(a.tris.len() < one.tris.len());
    assert!(b.tris.len() < a.tris.len());
    // Greedy in pieces is a little worse than greedy over the whole mesh.
    assert!(b.tris.len() * 10 <= whole.tris.len() * 13);
}

/// Keeps every point a collapse creates within `e` of the sphere of radius `r`.
struct NearSphere {
    r: f64,
    e: f64,
    calls: AtomicUsize,
}

impl CollapseFilter for NearSphere {
    fn accept(&self, p: Point3, ring: &[[Point3; 3]]) -> bool {
        self.calls.fetch_add(1, Ordering::Relaxed);
        let ok = |q: Point3| (q.length() - self.r).abs() <= self.e;
        ring.iter().all(|t| t[0] == p) && ok(p) && ring.iter().all(|t| ok((t[0] + t[1]) * 0.5))
    }
}

/// The filter bounds every collapse: all vertices and the edge midpoints next to moved
/// vertices stay within `e` of the sphere, single-piece and chunked, although MESH-07's own
/// error target is ten times larger.
#[test]
fn filter_bounds_every_collapse() {
    let m = sphere(10.0, 5);
    let e = 0.01;
    let opts = max_error(0.1);
    let (plain, _) = decimate(&m, &opts, &ctx()).unwrap();
    let off = |x: &IndexedMesh| {
        x.positions
            .iter()
            .fold(0.0f64, |a, p| a.max((p.length() - 10.0).abs()))
    };
    assert!(
        off(&plain) > e,
        "the unfiltered result must need the filter"
    );
    let f = NearSphere {
        r: 10.0,
        e,
        calls: AtomicUsize::new(0),
    };
    let (one, _) = decimate_filtered(&m, &opts, &f, &ctx()).unwrap();
    assert!(f.calls.load(Ordering::Relaxed) > 0);
    let (chunked, _) = decimate_chunked(
        &m,
        &ChunkedDecimateOpts::new(opts.clone(), 4.0),
        Some(&f),
        &ctx(),
    )
    .unwrap();
    for (what, x) in [("one piece", &one), ("chunked", &chunked)] {
        assert_watertight(x, 1);
        assert!(off(x) <= e, "{what}: {}", off(x));
        assert!(x.tris.len() * 2 < m.tris.len(), "{what}: {}", x.tris.len());
    }
}

struct Always(bool);

impl CollapseFilter for Always {
    fn accept(&self, _: Point3, _: &[[Point3; 3]]) -> bool {
        self.0
    }
}

/// A filter that accepts everything changes nothing; one that rejects everything keeps the
/// input.
#[test]
fn trivial_filters() {
    let m = displaced_sphere(4);
    let opts = max_error(0.05);
    let (a, ra) = decimate(&m, &opts, &ctx()).unwrap();
    let (b, rb) = decimate_filtered(&m, &opts, &Always(true), &ctx()).unwrap();
    assert_eq!(a.positions, b.positions);
    assert_eq!(a.tris, b.tris);
    assert_eq!(ra.max_quadric_error, rb.max_quadric_error);
    let (c, _) = decimate_filtered(&m, &opts, &Always(false), &ctx()).unwrap();
    assert_eq!(c.positions, m.positions);
    assert_eq!(c.tris, m.tris);
    let (d, _) = decimate_chunked(
        &m,
        &ChunkedDecimateOpts::new(opts, 5.0),
        Some(&Always(false)),
        &ctx(),
    )
    .unwrap();
    assert_eq!(d.tris.len(), m.tris.len());
    let mut a: Vec<[u64; 3]> = d
        .positions
        .iter()
        .map(|p| p.to_array().map(f64::to_bits))
        .collect();
    let mut b: Vec<[u64; 3]> = m
        .positions
        .iter()
        .map(|p| p.to_array().map(f64::to_bits))
        .collect();
    a.sort_unstable();
    b.sort_unstable();
    assert_eq!(a, b, "same vertices, reordered by the stitching");
}

/// A 0.02 mm thin shell (two concentric spheres, the inner one reversed): coarse decimation
/// makes the walls cross. The chunked decimation adds no intersecting pair, still reduces the
/// faces, and redoes (demotes) the chunks that crossed.
#[test]
fn no_new_self_intersections_on_a_thin_shell() {
    let mut m = sphere(10.0, 5);
    let mut inner = sphere(9.98, 5);
    reverse_normals(&mut inner, None);
    m.append(&inner).unwrap();
    assert_eq!(pairs(&m), 0);
    let mut opts = ChunkedDecimateOpts::new(max_error(0.2), 4.0);
    opts.avoid_new_self_intersections = false;
    let (crossing, rep) = decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    assert_eq!(rep.self_intersections, None);
    let crossed = pairs(&crossing);
    assert!(crossed > 0, "the unchecked result must cross");
    opts.avoid_new_self_intersections = true;
    let (out, rep) = decimate_chunked(&m, &opts, None, &ctx()).unwrap();
    eprintln!(
        "{} -> {} faces ({} crossing pairs unchecked), {} demotions, {} reverted",
        m.tris.len(),
        out.tris.len(),
        crossed,
        rep.demotions,
        rep.reverted_chunks
    );
    assert_watertight(&out, 2);
    assert_eq!(pairs(&out), 0);
    assert_eq!(rep.self_intersections, Some(0));
    assert!(rep.demotions > 0);
    assert!(out.tris.len() * 2 < m.tris.len());
}

/// Faces that already intersect, protected, stay; a chunk is redone only for pairs the
/// decimation made, and the count never grows.
#[test]
fn existing_pairs_are_kept_not_multiplied() {
    let mut m = sphere(10.0, 5);
    let mut other = sphere(4.0, 4);
    for p in &mut other.positions {
        p.x += 9.0;
    }
    m.append(&other).unwrap();
    let before = pairs(&m);
    assert!(before > 0);
    let (out, rep) = decimate_chunked(
        &m,
        &ChunkedDecimateOpts::new(max_error(0.05), 3.0),
        None,
        &ctx(),
    )
    .unwrap();
    assert_eq!(rep.self_intersections, Some(pairs(&out)));
    assert!(pairs(&out) <= before, "{} > {before}", pairs(&out));
    assert!(out.tris.len() * 2 < m.tris.len());
}

/// Protected faces come out bit-identical (their corners are locked in every pass).
#[test]
fn protected_faces_are_kept() {
    let m = displaced_sphere(5);
    let protect: Vec<bool> = m
        .tris
        .iter()
        .map(|t| t.iter().all(|&v| m.positions[v as usize].z > 6.0))
        .collect();
    let kept: Vec<[Point3; 3]> = m
        .tris
        .iter()
        .zip(&protect)
        .filter(|(_, p)| **p)
        .map(|(t, _)| t.map(|v| m.positions[v as usize]))
        .collect();
    assert!(kept.len() > 100);
    let mut d = max_error(0.05);
    d.protected_faces = Some(protect);
    let (out, _) = decimate_chunked(&m, &ChunkedDecimateOpts::new(d, 3.0), None, &ctx()).unwrap();
    assert_watertight(&out, 1);
    let have: std::collections::HashSet<[[u64; 3]; 3]> = out
        .tris
        .iter()
        .map(|t| t.map(|v| out.positions[v as usize].to_array().map(f64::to_bits)))
        .collect();
    for t in &kept {
        let k = t.map(|p| p.to_array().map(f64::to_bits));
        let rotations = [k, [k[1], k[2], k[0]], [k[2], k[0], k[1]]];
        assert!(rotations.iter().any(|r| have.contains(r)), "lost {t:?}");
    }
    assert!(out.tris.len() * 2 < m.tris.len());
}

/// A `FaceCount` target becomes a ratio per chunk: the result is near the count.
#[test]
fn face_count_target() {
    let m = displaced_sphere(5);
    let d = DecimateOpts {
        target: DecimateTarget::FaceCount(4000),
        ..max_error(1.0)
    };
    let (out, _) = decimate_chunked(&m, &ChunkedDecimateOpts::new(d, 4.0), None, &ctx()).unwrap();
    assert_watertight(&out, 1);
    let n = out.tris.len();
    assert!((3900..=4400).contains(&n), "{n}");
}

#[test]
fn errors_and_cancellation() {
    let m = sphere(10.0, 3);
    let bad = |edge: f64, d: DecimateOpts| {
        decimate_chunked(&m, &ChunkedDecimateOpts::new(d, edge), None, &ctx())
    };
    for edge in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            bad(edge, max_error(0.1)),
            Err(MeshError::InvalidOption {
                name: "chunk_edge",
                ..
            })
        ));
    }
    assert!(matches!(
        bad(2.0, max_error(-1.0)),
        Err(MeshError::InvalidOption { name: "target", .. })
    ));
    let mut d = max_error(0.1);
    d.protected_faces = Some(vec![true; 3]);
    assert!(matches!(
        bad(2.0, d),
        Err(MeshError::InvalidOption {
            name: "protected_faces",
            ..
        })
    ));
    let empty = IndexedMesh::new(Vec::new(), Vec::new()).unwrap();
    assert!(matches!(
        decimate_chunked(
            &empty,
            &ChunkedDecimateOpts::new(max_error(0.1), 1.0),
            None,
            &ctx()
        ),
        Err(MeshError::Empty)
    ));
    let tok = CancelToken::new();
    tok.cancel();
    assert!(matches!(
        decimate_chunked(
            &m,
            &ChunkedDecimateOpts::new(max_error(0.1), 2.0),
            None,
            &JobCtx::with_token(tok)
        ),
        Err(MeshError::Cancelled)
    ));
}
