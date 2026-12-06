//! FRM-15 patch-table tests: Done-when 1 (eval vs `refine` limit points on the OpenSubdiv
//! fixture set, levels 1–4; analytic bicubic B-spline on regular faces) and Done-when 2 (eval
//! vs a test-only Stam evaluation near valence 3, 5 and 8 vertices, isolation level 6).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "tests")]

mod stam;

use std::path::{Path, PathBuf};

use amg_core::{Point3, Tolerance, Vec3};
use serde_json::Value;

use super::*;
use crate::eval::refine_to;
use crate::{
    BoundaryInterp, CageBuilder, CreaseMethod, SHARPNESS_INFINITE, SubdCage, TriangleRule, VertId,
};

fn fixture_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/subd/osd")
}

fn require_testdata() -> bool {
    std::env::var("AMG_REQUIRE_TESTDATA").is_ok_and(|v| v == "1")
}

fn nums(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_f64().expect("number"))
        .collect()
}

fn cage_of(j: &Value) -> SubdCage {
    let o = &j["options"];
    let opts = SubdOptions {
        boundary: match o["boundary"].as_str() {
            Some("EdgeOnly") => BoundaryInterp::EdgeOnly,
            _ => BoundaryInterp::EdgeAndCorner,
        },
        crease: match o["crease"].as_str() {
            Some("Chaikin") => CreaseMethod::Chaikin,
            _ => CreaseMethod::Uniform,
        },
        triangles: match o["triangles"].as_str() {
            Some("Smooth") => TriangleRule::Smooth,
            _ => TriangleRule::Catmark,
        },
    };
    let mut b = CageBuilder::new(opts);
    for c in nums(&j["positions"]).chunks_exact(3) {
        b.vertex(Point3::new(c[0], c[1], c[2]));
    }
    for f in j["faces"].as_array().expect("faces") {
        let ids: Vec<VertId> = nums(f).into_iter().map(|i| VertId(i as u32)).collect();
        b.face(&ids).expect("face");
    }
    for c in j["creases"].as_array().expect("creases") {
        let c = nums(c);
        b.crease(VertId(c[0] as u32), VertId(c[1] as u32), c[2] as f32)
            .expect("crease");
    }
    for c in j["corners"].as_array().expect("corners") {
        let c = nums(c);
        b.corner(VertId(c[0] as u32), c[1] as f32).expect("corner");
    }
    b.finish(&Tolerance::DEFAULT).expect("fixture cage")
}

/// The fixture cages (name, cage); LFS pointers are skipped.
fn fixtures() -> Vec<(String, SubdCage)> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(fixture_dir())
        .expect("fixture dir")
        .map(|e| e.expect("entry").path())
        .filter(|p| p.extension().is_some_and(|x| x == "json"))
        .collect();
    paths.sort();
    let mut out = Vec::new();
    for p in paths {
        let text = std::fs::read_to_string(&p).expect("read fixture");
        if text.starts_with("version https://git-lfs") {
            assert!(!require_testdata(), "{} is an LFS pointer", p.display());
            eprintln!("SKIP: {} is an LFS pointer", p.display());
            continue;
        }
        let j: Value = serde_json::from_str(&text).expect("fixture JSON");
        out.push((j["name"].as_str().expect("name").to_owned(), cage_of(&j)));
    }
    out
}

/// Root face, sub-domain and parameter frame of every face of refinement level `k`.
fn level_frames(cage: &SubdCage, k: u8) -> Vec<(FaceId, u8, Frame)> {
    let (lv0, _) = Level::from_cage(cage);
    let mut cur: Vec<Option<(FaceId, u8, Frame)>> = (0..lv0.num_faces())
        .map(|f| (lv0.face(f).len() == 4).then(|| (FaceId(lv0.face_root[f]), 0, Frame::ROOT)))
        .collect();
    let mut lv = lv0;
    for _ in 0..k {
        let child = lv.subdivide(&cage.opts);
        let mut next = vec![None; child.num_faces()];
        for (f, &at) in cur.iter().enumerate() {
            let n = lv.face(f).len();
            for j in 0..n {
                let c = lv.face_off[f] as usize + j;
                next[c] = Some(match at {
                    Some((face, sub, fr)) => (face, sub, fr.child(j)),
                    None => (FaceId(lv.face_root[f]), j as u8, Frame::ROOT),
                });
            }
        }
        cur = next;
        lv = child;
    }
    cur.into_iter().map(|x| x.expect("frame")).collect()
}

/// Done-when 1: `eval` at the parameters of the refined vertices equals the `refine` limit
/// points within 1e-9 × diagonal, levels 1–4, every fixture. Compared where the limit mask is
/// exact: OpenSubdiv's masks (which `refine` reproduces) treat a vertex next to a semi-sharp
/// edge as if the sharpness were already spent and a dart as smooth, so those vertices are
/// only approximately on the limit surface at that level.
#[test]
fn eval_matches_refine_limit_points_on_fixtures() {
    let mut total = 0usize;
    let mut skipped = 0usize;
    let mut worst = 0.0f64;
    for (name, cage) in fixtures() {
        let diag = cage.bbox().diagonal();
        let tol = 1e-9 * diag;
        let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
        let mut fixture_worst = 0.0f64;
        for k in 1..=4u8 {
            let m = super::super::refine(&cage, k);
            let (lv, pts) = refine_to(&cage, k);
            let loc = Local::full(lv, pts);
            let frames = level_frames(&cage, k);
            let mut seen = vec![false; m.positions.len()];
            for (q, &(face, sub, fr)) in frames.iter().enumerate() {
                for c in 0..4 {
                    let v = m.quads[q][c] as usize;
                    if seen[v] {
                        continue;
                    }
                    seen[v] = true;
                    if !exact_mask(&loc, v) {
                        skipped += 1;
                        continue;
                    }
                    let uv = fr.corner(c);
                    let e = pt.eval(face, sub, uv);
                    let d = e.point.distance(m.positions[v]);
                    assert!(
                        d <= tol,
                        "{name} level {k}: vertex {v} ({face:?} sub {sub} uv {uv:?}) off by {d:e} (tol {tol:e})"
                    );
                    fixture_worst = fixture_worst.max(d / diag);
                    total += 1;
                }
            }
        }
        eprintln!(
            "{name}: max |eval - refine| = {fixture_worst:.2e} x diag, {} patches, {} end caps",
            pt.patch_count(),
            pt.end_cap_count()
        );
        worst = worst.max(fixture_worst);
    }
    eprintln!(
        "checked {total} vertices, skipped {skipped} (inexact masks), worst {worst:.2e} x diag"
    );
    if !require_testdata() && total == 0 {
        return;
    }
    assert!(total > 10_000, "only {total} vertices checked");
}

/// Planar-ish `n × n` grid of quads with a bumpy height, vertex `(i, j)` at index `i + (n+1)·j`.
fn bumpy_grid(n: u32) -> SubdCage {
    let mut b = CageBuilder::new(SubdOptions::default());
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (f64::from(i), f64::from(j));
            b.vertex(Point3::new(
                x + 0.1 * (y * 1.7).sin(),
                y + 0.1 * (x * 0.9).cos(),
                0.4 * (x * 0.8).sin() * (y * 0.6).cos() + 0.05 * x * y,
            ));
        }
    }
    let id = |i: u32, j: u32| VertId(i + (n + 1) * j);
    for j in 0..n {
        for i in 0..n {
            b.face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)])
                .expect("face");
        }
    }
    b.finish(&Tolerance::DEFAULT).expect("grid")
}

/// Done-when 1 (second half): on regular faces `eval` equals the analytic bicubic uniform
/// B-spline of the cage's 4×4 grid within 1e-12 (× diagonal for positions; derivatives
/// relative to the same scale).
#[test]
fn regular_faces_equal_analytic_bicubic() {
    let n = 7u32;
    let cage = bumpy_grid(n);
    let diag = cage.bbox().diagonal();
    let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
    let basis = |t: f64| -> [[f64; 4]; 3] {
        let s = 1.0 - t;
        [
            [
                s * s * s / 6.0,
                (3.0 * t * t * t - 6.0 * t * t + 4.0) / 6.0,
                (-3.0 * t * t * t + 3.0 * t * t + 3.0 * t + 1.0) / 6.0,
                t * t * t / 6.0,
            ],
            [
                -s * s / 2.0,
                (3.0 * t * t - 4.0 * t) / 2.0,
                (-3.0 * t * t + 2.0 * t + 1.0) / 2.0,
                t * t / 2.0,
            ],
            [s, 3.0 * t - 2.0, 1.0 - 3.0 * t, t],
        ]
    };
    let mut worst = 0.0f64;
    let mut checked = 0;
    for j in 1..n - 1 {
        for i in 1..n - 1 {
            let face = FaceId(i + n * j);
            for (u, v) in [
                (0.0, 0.0),
                (0.3, 0.7),
                (1.0, 0.25),
                (0.5, 0.5),
                (0.91, 0.04),
                (1.0, 1.0),
            ] {
                let bu = basis(u);
                let bv = basis(v);
                let mut want = [Vec3::ZERO; 6];
                for a in 0..4u32 {
                    for c in 0..4u32 {
                        let p = cage.position(VertId((i - 1 + a) + (n + 1) * (j - 1 + c)));
                        let (a, c) = (a as usize, c as usize);
                        want[0] += p * (bu[0][a] * bv[0][c]);
                        want[1] += p * (bu[1][a] * bv[0][c]);
                        want[2] += p * (bu[0][a] * bv[1][c]);
                        want[3] += p * (bu[2][a] * bv[0][c]);
                        want[4] += p * (bu[1][a] * bv[1][c]);
                        want[5] += p * (bu[0][a] * bv[2][c]);
                    }
                }
                let e = pt.eval(face, 0, [u, v]);
                let got = [e.point, e.du, e.dv, e.duu, e.duv, e.dvv];
                for (g, w) in got.iter().zip(&want) {
                    let d = g.distance(*w) / diag;
                    assert!(d <= 1e-12, "face {face:?} uv ({u}, {v}): {d:e}");
                    worst = worst.max(d);
                }
                checked += 1;
            }
        }
    }
    assert_eq!(pt.end_cap_count(), 0);
    eprintln!("{checked} parameters on regular faces, worst {worst:.2e} x diag");
}

/// The limit surface is continuous across patch and root-face boundaries, and inside end
/// caps the exact evaluation agrees with the B-spline patches next to it.
#[test]
fn eval_is_continuous_across_faces() {
    for (name, cage) in fixtures() {
        if !name.contains("valence") && !name.contains("quadball") && !name.contains("zoo") {
            continue;
        }
        let diag = cage.bbox().diagonal();
        let pt = PatchTable::build(&cage, 4);
        for e in cage.edges() {
            let [Some(fa), Some(fb)] = cage.edge_faces(e) else {
                continue;
            };
            if cage.face_vertices(fa).len() != 4 || cage.face_vertices(fb).len() != 4 {
                continue;
            }
            let [a, b] = cage.edge_vertices(e);
            let param = |f: FaceId, t: f64| {
                let vs = cage.face_vertices(f);
                let corners = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
                let ia = vs.iter().position(|&x| x == a).unwrap();
                let ib = vs.iter().position(|&x| x == b).unwrap();
                let (pa, pb) = (corners[ia], corners[ib]);
                [pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])]
            };
            for t in [0.0, 1e-7, 0.013, 0.3, 0.5, 0.77, 0.999, 1.0] {
                let x = pt.eval(fa, 0, param(fa, t)).point;
                let y = pt.eval(fb, 0, param(fb, t)).point;
                assert!(
                    x.distance(y) <= 1e-12 * diag,
                    "{name}: edge {e:?} t {t}: {:e}",
                    x.distance(y) / diag
                );
            }
        }
    }
}

/// End-cap corners are fully known (the 2-ring walk never runs out of valid data).
#[test]
fn end_caps_have_valid_neighbourhoods() {
    for (name, cage) in fixtures() {
        let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
        for ec in &pt.endcaps {
            let lv = &ec.local.lv;
            for c in lv.face(ec.q) {
                let v = lv.face_verts[c] as usize;
                assert!(ec.local.good(v), "{name}: end-cap corner without full data");
                let (r, nfr) = lv.ring(v);
                for &f in &lv.ring_faces[r.start..r.start + nfr] {
                    for &w in &lv.face_verts[lv.face(f as usize)] {
                        assert!(ec.local.valid[w as usize], "{name}: invalid support point");
                    }
                }
            }
        }
    }
}

/// Second derivatives agree with finite differences of first derivatives (regular and
/// end-cap regions).
#[test]
fn second_derivatives_match_finite_differences() {
    let cage = stam::sector_disc(5, 4);
    let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
    let h = 1e-6;
    for face in cage.faces().take(5) {
        for (u, v) in [(0.3, 0.4), (0.02, 0.05), (0.6, 0.01), (0.005, 0.007)] {
            let e = pt.eval(face, 0, [u, v]);
            let eu = pt.eval(face, 0, [u + h, v]);
            let ev = pt.eval(face, 0, [u, v + h]);
            let scale = e.duu.length().max(e.dvv.length()).max(1.0);
            assert!(((eu.du - e.du) / h - e.duu).length() <= 1e-3 * scale);
            assert!(((ev.du - e.du) / h - e.duv).length() <= 1e-3 * scale);
            assert!(((ev.dv - e.dv) / h - e.dvv).length() <= 1e-3 * scale);
            assert!(((eu.point - e.point) / h - e.du).length() <= 1e-4 * e.du.length().max(1.0));
        }
    }
}

/// Done-when 2: near extraordinary vertices of valence 3, 5 and 8, `eval` differs from Stam's
/// exact evaluation (test-only, [`stam`]) by ≤ 1e-6 × diagonal with isolation level 6. Also
/// reports what the plain Gregory end caps would give.
#[test]
fn eval_matches_stam_near_extraordinary_vertices() {
    let params = [
        1e-9, 1e-6, 1e-4, 1e-3, 0.004, 0.0078125, 0.01, 0.0156, 0.03, 0.0625, 0.1, 0.25, 0.4, 0.5,
        0.77, 1.0,
    ];
    for n in [3usize, 5, 8] {
        let cage = stam::sector_disc(n, 4);
        let diag = cage.bbox().diagonal();
        let pt = PatchTable::build(&cage, DEFAULT_ISOLATION_LEVEL);
        let mut worst = 0.0f64;
        let mut worst_gregory = 0.0f64;
        let mut worst_endcap_gregory = 0.0f64;
        let mut count = 0;
        for s in 0..n {
            let state = stam::State::for_sector(&cage, n, 4, s);
            let face = stam::ev_face(n, 4, s);
            for &u in &params {
                for &v in &params {
                    let want = state.eval(u, v);
                    let got = pt.eval(face, 0, [u, v]);
                    let d = got.point.distance(want.point) / diag;
                    assert!(
                        d <= 1e-6,
                        "valence {n} sector {s} uv ({u}, {v}): {d:e} x diag"
                    );
                    worst = worst.max(d);
                    let g = pt
                        .eval_gregory_only(face, 0, [u, v])
                        .point
                        .distance(want.point)
                        / diag;
                    worst_gregory = worst_gregory.max(g);
                    if u < 1.0 / 64.0 && v < 1.0 / 64.0 {
                        worst_endcap_gregory = worst_endcap_gregory.max(g);
                    }
                    // Tangent directions agree away from the vertex.
                    if u.max(v) > 1e-3 {
                        let nd = got.normal().unwrap().dot(want.normal().unwrap());
                        assert!(nd > 1.0 - 1e-9, "valence {n} normal ({u}, {v}): {nd}");
                    }
                    count += 1;
                }
            }
        }
        eprintln!(
            "valence {n}: {count} params, exact eval vs Stam {worst:.2e} x diag; plain Gregory end caps {worst_gregory:.2e} (inside end caps {worst_endcap_gregory:.2e})"
        );
    }
}

/// The table is deterministic: two builds (parallel) evaluate bit-identically.
#[test]
fn build_is_deterministic() {
    let cage = stam::sector_disc(5, 4);
    let a = PatchTable::build(&cage, 5);
    let b = PatchTable::build(&cage, 5);
    assert_eq!(a.patch_count(), b.patch_count());
    for f in cage.faces() {
        for uv in [[0.1, 0.2], [0.001, 0.0003], [0.9, 0.5]] {
            assert_eq!(a.eval(f, 0, uv), b.eval(f, 0, uv));
        }
    }
}

/// Infinitely sharp creases: a creased cube stays a cube (exact phantom-point patches).
#[test]
fn creased_cube_faces_are_flat() {
    let c = crate::cage::tests::unit_cube(SubdOptions::default());
    let all: Vec<_> = c.edges().collect();
    let c = c.with_edge_sharpness(&all, SHARPNESS_INFINITE).unwrap();
    let pt = PatchTable::build(&c, DEFAULT_ISOLATION_LEVEL);
    for f in c.faces() {
        let vs = c.face_vertices(f);
        let p0 = c.position(vs[0]);
        let nrm = (c.position(vs[1]) - p0)
            .cross(c.position(vs[3]) - p0)
            .normalize();
        for uv in [[0.0, 0.0], [0.5, 0.5], [0.123, 0.987], [1e-5, 0.3]] {
            let e = pt.eval(f, 0, uv);
            assert!((e.point - p0).dot(nrm).abs() < 1e-12, "{f:?} {uv:?}");
        }
    }
}
