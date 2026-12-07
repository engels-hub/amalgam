//! S09 FRM-06 and FRM-11: SubD → NURBS B-rep conversion, one face per cage quad and packed.
//!
//! Patch-level Done-when items (G1, deviation) run everywhere; the B-rep items (`check`,
//! closed solid, volume, the C2 budget) need an OCCT backend (`--features amg-brep/occt`) and
//! skip themselves without one. Goldens: `tests/golden/subd/subd_to_brep_*.toml`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "tests"
)]

mod common;

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use amg_core::Vec3;
use amg_jobs::JobCtx;
use amg_nurbs::UV;
use amg_subd::convert::{
    BrepOpts, ConversionReport, DEVIATION_BUDGET_EV, DEVIATION_BUDGET_REGULAR, ExtraordinaryMode,
    G1_BUDGET_EV, G1_BUDGET_REGULAR, PatchSurface, to_patches,
};
use amg_subd::{EdgeId, FaceId, SHARPNESS_INFINITE, SubdCage, SubdMesh, VertId};
use common::*;

/// Every cage of the Done-when list (C1 and the primitives built from polygons; C2 has its
/// own tests): name and cage.
fn cages() -> Vec<(&'static str, SubdCage)> {
    vec![
        ("c1", c1()),
        ("box", prim_box(3, 30.0)),
        ("quadball", prim_quadball(4, 20.0)),
        ("cylinder", prim_cylinder(8, 3, 10.0, 30.0, true)),
        ("sphere", prim_sphere(8, 4, 10.0)),
        ("torus", prim_torus(12, 6, 20.0, 6.0)),
        ("plane", prim_plane(6, 4, 60.0)),
        ("face", prim_face()),
        ("pipe", prim_pipe(8, 6, 4.0)),
        ("tube", prim_cylinder(8, 3, 10.0, 30.0, false)),
    ]
}

fn convert(cage: SubdCage, mode: ExtraordinaryMode) -> (usize, ConversionReport) {
    let m = SubdMesh::new(Arc::new(cage));
    let o = BrepOpts {
        extraordinary: mode,
        ..BrepOpts::default()
    };
    let (p, r) = to_patches(&m, &o, &JobCtx::detached()).unwrap();
    (p.len(), r)
}

#[track_caller]
fn assert_budgets(name: &str, r: &ConversionReport) {
    assert!(
        r.max_g1_angle_regular <= G1_BUDGET_REGULAR,
        "{name}: regular G1 {:e} rad",
        r.max_g1_angle_regular
    );
    assert!(
        r.max_g1_angle_ev <= G1_BUDGET_EV,
        "{name}: EV G1 {:e} rad",
        r.max_g1_angle_ev
    );
    assert!(
        r.max_deviation_regular <= DEVIATION_BUDGET_REGULAR,
        "{name}: regular deviation {:e} mm",
        r.max_deviation_regular
    );
    assert!(
        r.max_deviation_ev <= DEVIATION_BUDGET_EV * r.bbox_diagonal,
        "{name}: EV deviation {:e} mm (diag {})",
        r.max_deviation_ev,
        r.bbox_diagonal
    );
    assert!(r.max_gap <= 1e-9, "{name}: gap {:e} mm", r.max_gap);
}

/// Done-when 2 and 3 on every cage: G1 and deviation budgets, measured as the report does.
#[test]
fn subd_to_patches_g1_and_deviation_budgets() {
    for (name, cage) in cages() {
        let (n, r) = convert(cage, ExtraordinaryMode::G1);
        eprintln!("{name}: {n} patches {r:?}");
        assert_budgets(name, &r);
    }
}

#[test]
fn subd_to_patches_c2_budgets() {
    let (n, r) = convert(c2(), ExtraordinaryMode::G1);
    eprintln!("c2: {n} patches {r:?}");
    assert_budgets("c2", &r);
}

/// `ExtraordinaryMode::Approximate` skips the G1 fit: same patches, larger corner angles.
#[test]
fn approximate_mode_has_no_g1_fit() {
    let (n_g1, g1) = convert(prim_quadball(4, 20.0), ExtraordinaryMode::G1);
    let (n_ap, ap) = convert(prim_quadball(4, 20.0), ExtraordinaryMode::Approximate);
    assert_eq!(n_g1, n_ap);
    assert!(ap.max_g1_angle_ev > g1.max_g1_angle_ev, "{ap:?} vs {g1:?}");
    assert!(ap.max_g1_angle_regular <= G1_BUDGET_REGULAR);
}

/// Patch structure: one patch per quad, n per n-gon, a face with two extraordinary corners
/// split in 4; face tags carry the root face; every patch side has an edge tag.
#[test]
fn patch_counts_and_tags() {
    use amg_subd::convert::{SPLIT_SUB_BASE, face_tag};
    // Box: every face is a quad, the 8 corners are valence 3 (one per corner face).
    let m = SubdMesh::new(Arc::new(prim_box(3, 30.0)));
    let (p, r) = to_patches(&m, &BrepOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(p.len(), 54);
    assert_eq!((r.extraordinary_vertices, r.ev_patches), (8, 24));
    // Sphere 8 × 4: 32 triangles → 3 sub-domains each, the pole one split in 4 (pole and
    // centre are extraordinary), 16 quads.
    let m = SubdMesh::new(Arc::new(prim_sphere(8, 4, 10.0)));
    let (p, _) = to_patches(&m, &BrepOpts::default(), &JobCtx::detached()).unwrap();
    assert_eq!(p.len(), 16 + 16 * (2 + 4));
    assert!(p.iter().any(|q| q.sub >= SPLIT_SUB_BASE));
    let mut tags: Vec<u64> = p.iter().map(|q| face_tag(q.face, q.sub).0).collect();
    tags.sort_unstable();
    tags.dedup();
    assert_eq!(tags.len(), p.len(), "face tags are unique");
    for q in &p {
        let mut e = q.edge_tags.map(|t| t.0);
        assert!(e.iter().all(|t| t >> 63 == 1));
        e.sort_unstable();
        assert!(e.windows(2).all(|w| w[0] != w[1]), "distinct side tags");
    }
}

/// Patches reproduce the limit surface where they are exact (spot check against the patch
/// table through `table_uv`).
#[test]
fn table_uv_maps_patch_parameters() {
    let m = SubdMesh::new(Arc::new(prim_cylinder(6, 2, 8.0, 20.0, true)));
    let (p, _) = to_patches(&m, &BrepOpts::default(), &JobCtx::detached()).unwrap();
    for q in &p {
        let h = q.corner_cell().unwrap_or(0.0);
        for st in [[0.9, 0.95], [0.6, 0.7], [1.0, 1.0]] {
            if st[0] < h && st[1] < h {
                continue;
            }
            let (sub, uv) = q.table_uv(st);
            let want = m.patches().eval(q.face, sub, uv).point;
            let got = q.surface.eval(st[0], st[1]);
            assert!((got - want).length() < 1e-9, "{:?} {st:?}", q.face);
        }
    }
}

/// A cancelled context stops the conversion.
#[test]
fn to_patches_cancels() {
    let token = amg_jobs::CancelToken::new();
    token.cancel();
    let m = SubdMesh::new(Arc::new(c1()));
    let r = to_patches(&m, &BrepOpts::default(), &JobCtx::with_token(token));
    assert!(matches!(r, Err(amg_subd::SubdError::Cancelled(_))), "{r:?}");
}

// ---- packed output (FRM-11) --------------------------------------------------------------

fn packed() -> BrepOpts {
    BrepOpts {
        packed: true,
        ..BrepOpts::default()
    }
}

fn patches(cage: &SubdCage, o: &BrepOpts) -> (Vec<PatchSurface>, ConversionReport) {
    let m = SubdMesh::new(Arc::new(cage.clone()));
    to_patches(&m, o, &JobCtx::detached()).unwrap()
}

/// The cages of [`cages`], the box of FRM-11 Done-when 1 and C2.
fn packed_cages() -> Vec<(&'static str, SubdCage)> {
    let mut all = cages();
    all.push(("box6", prim_box(6, 60.0)));
    all.push(("c2", c2()));
    all
}

/// Every cage: the packed patches cover each unpacked patch once, a merged grid has no crease
/// and no extraordinary vertex inside and never borders itself, its tag is its lowest face's,
/// and the surfaces equal the unpacked ones (Done-when 2, patch level). Patches that did not
/// merge are bit-identical.
#[test]
fn packed_patches_are_the_same_surface_on_larger_faces() {
    for (name, cage) in packed_cages() {
        let (single, r1) = patches(&cage, &BrepOpts::default());
        let (pack, r2) = patches(&cage, &packed());
        assert_budgets(name, &r2);
        assert_eq!(r2.patches, pack.len());
        assert!(single.iter().all(|p| p.grid_size() == [1, 1]));
        let by_tag: HashMap<(u32, u8), &PatchSurface> =
            single.iter().map(|p| ((p.face.0, p.sub), p)).collect();
        let mut covered = 0;
        let mut worst = 0.0f64;
        for p in &pack {
            let [w, h] = p.grid_size();
            let faces = p.root_faces();
            assert_eq!(faces.len(), w * h);
            covered += faces.len();
            if w * h == 1 {
                let q = by_tag[&(p.face.0, p.sub)];
                assert_eq!(p.surface, q.surface, "{name}: {:?} is unchanged", p.face);
                assert_eq!(p.edge_tags, q.edge_tags);
                continue;
            }
            assert_eq!((Some(&p.face), p.sub), (faces.iter().min(), 0));
            assert!(!p.extraordinary);
            let inside: HashSet<FaceId> = faces.iter().copied().collect();
            assert_eq!(inside.len(), w * h, "{name}: each face once");
            let verts: HashSet<VertId> =
                faces.iter().flat_map(|&f| cage.face_vertices(f)).collect();
            assert_eq!(verts.len(), (w + 1) * (h + 1), "{name}: borders itself");
            let edges: HashSet<EdgeId> = faces.iter().flat_map(|&f| cage.face_edges(f)).collect();
            let joined = edges.iter().filter(|&&e| {
                let both = cage
                    .edge_faces(e)
                    .iter()
                    .all(|f| f.is_some_and(|f| inside.contains(&f)));
                assert!(!both || cage.edge_sharpness(e) == 0.0, "{name}: {e:?}");
                both
            });
            assert_eq!(
                joined.count(),
                (w - 1) * h + w * (h - 1),
                "{name}: {w} x {h}"
            );
            // Simple interior knots.
            for d in [UV::U, UV::V] {
                let k = p.surface.knots(d).as_slice();
                assert!(
                    k[4..k.len() - 4].windows(2).all(|x| x[0] < x[1]),
                    "{name}: {k:?}"
                );
            }
            let n = 8;
            for i in 0..=n * w {
                for j in 0..=n * h {
                    let st = [i, j].map(|x| x as f64 / n as f64);
                    let (f, sub, uv) = p.table_at(st);
                    let q = by_tag[&(f.0, sub)].surface.eval(uv[0], uv[1]);
                    worst = worst.max((p.surface.eval(st[0], st[1]) - q).length());
                }
            }
        }
        eprintln!(
            "{name}: {} patches, {} packed, distance {worst:e} mm, deviation {:e} / {:e}, \
             regular G1 {:e}",
            single.len(),
            pack.len(),
            r1.max_deviation_regular,
            r2.max_deviation_regular,
            r2.max_g1_angle_regular,
        );
        assert_eq!(covered, single.len(), "{name}: every patch once");
        assert!(worst <= 1e-9, "{name}: {worst:e} mm");
        assert_eq!(r1.max_deviation_ev.to_bits(), r2.max_deviation_ev.to_bits());
    }
}

/// The expected faces of simple forms: FRM-11 Done-when 1, and closed strips in two halves.
#[test]
fn packed_face_counts() {
    let sizes = |cage: SubdCage| {
        let mut s: Vec<[usize; 2]> = patches(&cage, &packed())
            .0
            .iter()
            .map(|p| p.grid_size())
            .map(|[a, b]| [a.max(b), a.min(b)])
            .collect();
        s.sort_unstable();
        s.reverse();
        s
    };
    let b = sizes(prim_box(6, 60.0));
    eprintln!("box 6: {} faces {b:?}", b.len());
    assert!(b.len() <= 48, "{}", b.len());
    assert_eq!(b.iter().filter(|s| **s == [1, 1]).count(), 24, "{b:?}");
    assert_eq!(sizes(prim_plane(6, 4, 60.0)), [[6, 4]]);
    assert_eq!(sizes(prim_cylinder(8, 3, 10.0, 30.0, false)), [[4, 3]; 2]);
    assert_eq!(sizes(prim_torus(12, 6, 20.0, 6.0)), [[6, 3]; 4]);
}

/// KH-12 knot operations as a cross-check: a packed patch cut at its cage lines gives back the
/// Bézier patches of the unpacked conversion.
#[test]
fn packed_patches_split_into_the_unpacked_ones() {
    let cage = prim_box(6, 60.0);
    let (single, _) = patches(&cage, &BrepOpts::default());
    for p in patches(&cage, &packed()).0 {
        let [w, h] = p.grid_size();
        if w * h == 1 {
            continue;
        }
        let strips = p.surface.bezier_strips(UV::U);
        assert_eq!(strips.len(), w);
        for (i, s) in strips.iter().enumerate() {
            let cells = s.bezier_strips(UV::V);
            assert_eq!(cells.len(), h);
            for (j, c) in cells.iter().enumerate() {
                assert_eq!((c.poles().nu(), c.poles().nv()), (4, 4));
                let face = p.root_faces()[i * h + j];
                let q = single.iter().find(|q| q.face == face).unwrap();
                // The cell may be turned against the cage face: compare the sets of poles.
                for a in c.poles().as_slice() {
                    let d = q.surface.poles().as_slice().iter();
                    let d = d.map(|b| (*a - *b).length()).fold(f64::INFINITY, f64::min);
                    assert!(d < 1e-11, "{face:?}: {d:e}");
                }
            }
        }
    }
}

/// Done-when 3: the same faces and surfaces on every run and thread count, and the same faces
/// after vertices move.
#[test]
fn packed_grids_are_deterministic() {
    for (name, cage) in packed_cages() {
        let run = |threads: usize, cage: &SubdCage| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .unwrap();
            pool.install(|| patches(cage, &packed()).0)
        };
        let grids = |p: &[PatchSurface]| -> Vec<([usize; 2], Vec<FaceId>)> {
            p.iter().map(|p| (p.grid_size(), p.root_faces())).collect()
        };
        let first = run(1, &cage);
        for threads in [1, 3, 8] {
            let again = run(threads, &cage);
            assert_eq!(grids(&first), grids(&again), "{name}: {threads} threads");
            assert!(
                first
                    .iter()
                    .zip(&again)
                    .all(|(a, b)| a.surface == b.surface),
                "{name}: {threads} threads"
            );
        }
        let moved: Vec<_> = cage
            .vertices()
            .map(|v| {
                (
                    v,
                    cage.position(v) * 1.1 + Vec3::new(0.0, 0.2 * cage.position(v).x, 1.0),
                )
            })
            .collect();
        let moved = cage.with_positions(&moved).unwrap();
        assert_eq!(grids(&first), grids(&run(4, &moved)), "{name}: moved");
    }
}

/// Creases end a grid: a crease across the middle of a plane gives two faces, semi-sharp ones
/// keep the finely divided faces beside them apart from the plain ones.
#[test]
fn packed_grids_end_at_creases() {
    let cage = prim_plane(6, 4, 60.0);
    assert_eq!(patches(&cage, &packed()).0.len(), 1);
    // The edges between two faces whose vertices have the plane's middle x.
    let mid: Vec<EdgeId> = cage
        .edges()
        .filter(|&e| {
            cage.edge_vertices(e)
                .iter()
                .all(|&v| (cage.position(v).x - 30.0).abs() < 1e-9)
        })
        .collect();
    assert_eq!(mid.len(), 4);
    for (sharp, want) in [(SHARPNESS_INFINITE, 2), (1.5, 4)] {
        let c = cage.with_edge_sharpness(&mid, sharp).unwrap();
        let (p, r) = patches(&c, &packed());
        let sizes: Vec<_> = p.iter().map(|p| p.grid_size()).collect();
        assert_eq!(p.len(), want, "sharpness {sharp}: {sizes:?}");
        assert_budgets("creased plane", &r);
    }
}

// ---- B-rep (OCCT) ------------------------------------------------------------------------

mod brep {
    use std::time::{Duration, Instant};

    use amg_brep::{BrepKernel, CheckOpts, OcctKernel, Shape, ShapeKind, SubKind};
    use amg_jobs::{JobSystem, JobSystemConfig, SpawnOptions};
    use amg_subd::convert::to_brep;

    use super::*;

    /// The kernel, or `None` (test skipped) without an OCCT backend.
    fn kernel() -> Option<OcctKernel> {
        if amg_brep::kernel_version().starts_with("occt-none") {
            eprintln!("no OCCT backend: B-rep part skipped (build with --features amg-brep/occt)");
            return None;
        }
        Some(OcctKernel::new(amg_brep::KernelConfig::default()))
    }

    fn brep(k: &OcctKernel, cage: SubdCage) -> (Shape, ConversionReport, f64) {
        let m = SubdMesh::new(Arc::new(cage));
        let (res, rep) = to_brep(&m, k, &BrepOpts::default(), &JobCtx::detached()).unwrap();
        let mesh_volume = m.to_mesh(5).signed_volume();
        (res.shape, rep, mesh_volume)
    }

    #[track_caller]
    fn closed_solid(k: &OcctKernel, name: &str, s: &Shape, mesh_volume: f64) -> f64 {
        let c = k.check(s, &CheckOpts::default());
        assert!(c.valid, "{name}: check {c:?}");
        assert_eq!(s.kind(), ShapeKind::Solid, "{name}: a solid");
        let v = k.mass_props(s).unwrap().volume;
        let rel = (v - mesh_volume).abs() / mesh_volume.abs();
        eprintln!("{name}: volume {v} vs level-5 mesh {mesh_volume} (rel {rel:e})");
        assert!(rel <= 1e-3, "{name}: volume {v} vs {mesh_volume}");
        v
    }

    /// Done-when 1 and 4: C1 and every closed primitive give a valid closed solid whose
    /// volume equals the level-5 limit-mesh volume within 0.1 %; open primitives give a valid
    /// open shell. Goldens `subd_to_brep_<name>`.
    #[test]
    fn subd_to_brep_primitives() {
        let Some(k) = kernel() else { return };
        for (name, cage) in cages() {
            let closed = cage.is_closed();
            let (s, rep, mv) = brep(&k, cage);
            if closed {
                closed_solid(&k, name, &s, mv);
            } else {
                let c = k.check(&s, &CheckOpts::default());
                assert!(c.valid, "{name}: check {c:?}");
                assert!(s.solids().is_empty(), "{name}: no solid");
                assert!(
                    matches!(s.kind(), ShapeKind::Shell | ShapeKind::Face),
                    "{name}: open shell, got {:?}",
                    s.kind()
                );
            }
            assert_eq!(
                s.count(SubKind::Face) as usize,
                rep.patches,
                "{name}: one face per patch"
            );
            golden::check(&format!("subd_to_brep_{name}"), &k, &s, &rep);
        }
    }

    /// Done-when 1, 4 and 6 on C2: a valid closed solid, volume within 0.1 %, converted as a
    /// cancellable job with progress (the < 5 s budget is the `to_brep` bench; the time here
    /// is printed and only checked loosely, as this profile may be unoptimised).
    #[test]
    fn subd_to_brep_c2_job() {
        let Some(k) = kernel() else { return };
        let k = Arc::new(k);
        let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
        let m = Arc::new(SubdMesh::new(Arc::new(c2())));
        let run = |jobs: &JobSystem| {
            let (k, m) = (Arc::clone(&k), Arc::clone(&m));
            jobs.spawn_fn("subd to brep", SpawnOptions::default(), move |ctx| {
                to_brep(&m, k.as_ref(), &BrepOpts::default(), ctx)
            })
        };
        // Progress is visible while it runs.
        let t = Instant::now();
        let h = run(&jobs);
        let mut seen = Vec::new();
        while !h.is_finished() {
            let p = h.progress().fraction;
            if seen.last() != Some(&p) {
                seen.push(p);
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        let (res, rep) = h.wait_blocking().unwrap();
        let took = t.elapsed();
        eprintln!(
            "c2: {took:?}, progress {} distinct values, {rep:?}",
            seen.len()
        );
        assert!(
            seen.iter().any(|&p| p > 0.0 && p < 1.0),
            "intermediate progress {seen:?}"
        );
        assert!(took < Duration::from_secs(60), "C2 took {took:?}");
        assert_budgets("c2", &rep);
        let mv = m.to_mesh(5).signed_volume();
        closed_solid(&k, "c2", &res.shape, mv);
        golden::check("subd_to_brep_c2", &k, &res.shape, &rep);

        // Cancel while the faces are built or sewn: the job ends cancelled, quickly.
        let h = run(&jobs);
        while h.progress().fraction < 0.35 && !h.is_finished() {
            std::thread::sleep(Duration::from_millis(1));
        }
        let t = Instant::now();
        h.cancel();
        let r = h.wait_blocking();
        eprintln!(
            "cancel took {:?}: {:?}",
            t.elapsed(),
            r.as_ref().map(|_| ())
        );
        assert!(r.is_err(), "cancelled");
        assert!(t.elapsed() < Duration::from_secs(10));
    }

    /// FRM-11 Done-when 1 and 2: every cage packed gives a valid solid (or open shell) with one
    /// face per packed patch and the volume of the unpacked one within 1e-6, also where a face
    /// meets several neighbours along one side and where a strip closes (cylinder, torus).
    /// Face and edge tags are complete and unique. Goldens `subd_packed_<name>`.
    #[test]
    fn subd_packed_to_brep() {
        let Some(k) = kernel() else { return };
        for (name, cage) in packed_cages() {
            let closed = cage.is_closed();
            let m = SubdMesh::new(Arc::new(cage));
            let run = |o: &BrepOpts| {
                let t = Instant::now();
                let (res, rep) = to_brep(&m, &k, o, &JobCtx::detached()).unwrap();
                (res, rep, t.elapsed())
            };
            let (one, rep1, t1) = run(&BrepOpts::default());
            let (res, rep, t2) = run(&packed());
            let s = &res.shape;
            let c = k.check(s, &CheckOpts::default());
            assert!(c.valid, "{name}: check {c:?}");
            let props = |s: &Shape| {
                let p = k.mass_props(s).unwrap();
                if closed { p.volume } else { p.area }
            };
            let (a, b) = (props(&one.shape), props(s));
            let rel = (a - b).abs() / a.abs();
            eprintln!(
                "{name}: {} faces {} edges in {t1:?}; packed {} faces {} edges in {t2:?}; \
                 volume or area {a} vs {b} (rel {rel:e})",
                rep1.patches,
                one.shape.count(SubKind::Edge),
                rep.patches,
                s.count(SubKind::Edge),
            );
            assert!(rel <= 1e-6, "{name}: {a} vs {b}");
            assert_eq!(s.count(SubKind::Face) as usize, rep.patches, "{name}");
            assert_eq!(
                s.kind() == ShapeKind::Solid,
                closed,
                "{name}: {:?}",
                s.kind()
            );
            for kind in [SubKind::Face, SubKind::Edge] {
                let tags: Vec<u64> = res
                    .history
                    .tags
                    .iter()
                    .filter(|(o, _)| o.kind == kind)
                    .map(|(_, t)| t.0)
                    .collect();
                let distinct: HashSet<u64> = tags.iter().copied().collect();
                assert_eq!(tags.len(), s.count(kind) as usize, "{name}: {kind:?} tags");
                assert_eq!(distinct.len(), tags.len(), "{name}: distinct {kind:?} tags");
            }
            golden::check(&format!("subd_packed_{name}"), &k, s, &rep);
        }
    }

    /// Golden metrics (`tests/golden/subd/<case>.toml`); `AMG_BLESS=1` writes them.
    mod golden {
        use super::*;

        #[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        struct Golden {
            patches: Patches,
            brep: Brep,
        }

        #[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        struct Patches {
            patches: usize,
            ev_patches: usize,
            extraordinary_vertices: usize,
            max_g1_angle_ev: f64,
            max_deviation_ev: f64,
        }

        #[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        struct Brep {
            solids: usize,
            faces: u32,
            edges: u32,
            vertices: u32,
            volume: f64,
            area: f64,
            bbox_min: [f64; 3],
            bbox_max: [f64; 3],
        }

        #[track_caller]
        fn close(what: &str, got: f64, want: f64, rel: f64) {
            assert!(
                (got - want).abs() <= rel * want.abs().max(1e-6),
                "{what}: got {got}, want {want}"
            );
        }

        #[track_caller]
        pub fn check(case: &str, k: &OcctKernel, s: &Shape, r: &ConversionReport) {
            let mp = k.mass_props(s).unwrap();
            let b = s.bbox();
            let got = Golden {
                patches: Patches {
                    patches: r.patches,
                    ev_patches: r.ev_patches,
                    extraordinary_vertices: r.extraordinary_vertices,
                    max_g1_angle_ev: r.max_g1_angle_ev,
                    max_deviation_ev: r.max_deviation_ev,
                },
                brep: Brep {
                    solids: s.solids().len(),
                    faces: s.count(SubKind::Face),
                    edges: s.count(SubKind::Edge),
                    vertices: s.count(SubKind::Vertex),
                    volume: mp.volume,
                    area: mp.area,
                    bbox_min: b.min.to_array(),
                    bbox_max: b.max.to_array(),
                },
            };
            let path = amg_testkit::golden_dir()
                .join("subd")
                .join(format!("{case}.toml"));
            if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
                assert!(
                    std::env::var_os("CI").is_none_or(|v| v.is_empty()),
                    "blessing is refused under CI"
                );
                std::fs::create_dir_all(path.parent().unwrap()).unwrap();
                let text = format!(
                    "# SubD → B-rep conversion of {case} (S09 FRM-06). Written by `AMG_BLESS=1`.\n\n{}",
                    toml::to_string(&got).unwrap()
                );
                std::fs::write(&path, text).unwrap();
                return;
            }
            let text = std::fs::read_to_string(&path)
                .unwrap_or_else(|e| panic!("{}: {e}; bless it with AMG_BLESS=1", path.display()));
            let want: Golden = toml::from_str(&text).unwrap();
            let (g, w) = (&got.patches, &want.patches);
            assert_eq!(
                (g.patches, g.ev_patches, g.extraordinary_vertices),
                (w.patches, w.ev_patches, w.extraordinary_vertices),
                "{case}: patch structure"
            );
            close(
                "max_g1_angle_ev",
                g.max_g1_angle_ev,
                w.max_g1_angle_ev,
                1e-6,
            );
            close(
                "max_deviation_ev",
                g.max_deviation_ev,
                w.max_deviation_ev,
                1e-6,
            );
            let (g, w) = (&got.brep, &want.brep);
            assert_eq!(
                (g.solids, g.faces, g.edges, g.vertices),
                (w.solids, w.faces, w.edges, w.vertices),
                "{case}: topology"
            );
            close("volume", g.volume, w.volume, 1e-6);
            close("area", g.area, w.area, 1e-6);
            for i in 0..3 {
                close("bbox", g.bbox_min[i], w.bbox_min[i], 1e-6);
                close("bbox", g.bbox_max[i], w.bbox_max[i], 1e-6);
            }
        }
    }
}
