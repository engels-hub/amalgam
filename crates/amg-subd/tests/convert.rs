//! S09 FRM-06: SubD → NURBS B-rep conversion.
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

use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_subd::convert::{
    BrepOpts, ConversionReport, DEVIATION_BUDGET_EV, DEVIATION_BUDGET_REGULAR, ExtraordinaryMode,
    G1_BUDGET_EV, G1_BUDGET_REGULAR, to_patches,
};
use amg_subd::{SubdCage, SubdMesh};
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
