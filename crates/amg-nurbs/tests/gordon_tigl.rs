//! KH-15 Done-when 1 and 3 on the TiGL `CurveNetworks` fixtures (Apache-2.0, vendored under
//! `testdata/kernel/loft/tigl/` with attribution).
//!
//! The fixtures are OCCT BRep text files with one B-spline edge per curve; a small reader for
//! the subset they use (type 7 B-splines and type 8 trimmed curves) is below. Like TiGL's own
//! test, every edge's full curve is used.
//!
//! The curves of these networks meet only approximately (TiGL builds them with a spatial
//! tolerance of 3e-4 model units), so no surface can reproduce every curve closer than about
//! half the crossing mismatch. The test measures the mismatch `m` (largest closest distance
//! of a profile × guide pair) and asserts the certified deviation of every curve from the
//! surface (the reported `max_network_error`, an upper bound from 101 local foot points per
//! curve, plus a certified check of 7 samples per curve on surfaces up to 40 000 poles) is
//! within `max(fit_tol, 1e-12·D, m)`; networks that meet within `fit_tol` are held
//! to `max(fit_tol, 1e-12·D)` exactly as the synthetic ones.
//!
//! Un-fetched git-LFS pointers are skipped unless `AMG_REQUIRE_TESTDATA=1`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stdout,
    clippy::print_stderr,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::path::PathBuf;
use std::time::Instant;

use amg_nurbs::gordon::{self, GordonOpts};
use amg_nurbs::skin::CompatOpts;
use amg_nurbs::{KnotVector, NurbsCurve3, Point3, Tolerance, check};

const NETWORKS: [&str; 12] = [
    "nacelle",
    "full_nacelle",
    "wing2",
    "spiralwing",
    "test_surface4_sorted",
    "test_surface4",
    "wing3",
    "bellyfairing",
    "helibody",
    "fuselage1",
    "fuselage2",
    "ffd",
];

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../testdata/kernel/loft/tigl")
}

/// Reads a fixture file; `None` for an un-fetched LFS pointer (panics instead under
/// `AMG_REQUIRE_TESTDATA=1`).
fn read(name: &str, file: &str) -> Option<String> {
    let path = dir().join(name).join(file);
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if text.starts_with("version https://git-lfs") {
        assert!(
            std::env::var("AMG_REQUIRE_TESTDATA").as_deref() != Ok("1"),
            "{} is an un-fetched git-LFS pointer and AMG_REQUIRE_TESTDATA=1; run `git lfs pull`",
            path.display()
        );
        eprintln!("SKIP: {} is an un-fetched git-LFS pointer", path.display());
        return None;
    }
    Some(text)
}

/// Whitespace token stream over a section of the file.
struct Tokens<'a>(std::iter::Peekable<std::str::SplitWhitespace<'a>>);

impl Tokens<'_> {
    fn f(&mut self) -> f64 {
        self.0.next().unwrap().parse().unwrap()
    }
    fn u(&mut self) -> usize {
        self.0.next().unwrap().parse().unwrap()
    }
}

/// One curve of the `Curves` section (B-spline, or trimmed B-spline).
fn read_curve(t: &mut Tokens<'_>) -> NurbsCurve3 {
    match t.u() {
        7 => {
            let rational = t.u() == 1;
            let periodic = t.u() == 1;
            assert!(!periodic, "periodic fixture curves are not used");
            let degree = t.u();
            let n_poles = t.u();
            let n_knots = t.u();
            let mut poles = Vec::with_capacity(n_poles);
            let mut weights = Vec::with_capacity(n_poles);
            for _ in 0..n_poles {
                poles.push(Point3::new(t.f(), t.f(), t.f()));
                if rational {
                    weights.push(t.f());
                }
            }
            let mut ks = Vec::new();
            let mut ms = Vec::new();
            for _ in 0..n_knots {
                ks.push(t.f());
                ms.push(t.u());
            }
            let kv = KnotVector::from_knots_mults(&ks, &ms).unwrap();
            NurbsCurve3::new(degree, kv, poles, rational.then_some(weights)).unwrap()
        }
        8 => {
            let (a, b) = (t.f(), t.f());
            let basis = read_curve(t);
            let (c0, c1) = basis.domain();
            if (a - c0).abs() <= 1e-12 * (c1 - c0) && (b - c1).abs() <= 1e-12 * (c1 - c0) {
                basis
            } else {
                basis.segment(a.max(c0), b.min(c1)).unwrap()
            }
        }
        k => panic!("curve type {k} is not used by the fixtures"),
    }
}

/// The curve of every edge (`Ed` record, in file order; an edge listed twice is used twice).
fn load(name: &str, file: &str) -> Option<Vec<NurbsCurve3>> {
    let text = read(name, file)?;
    let start = text.find("\nCurves ").unwrap() + 1;
    let end = text[start..].find("\nPolygon3D").unwrap() + start;
    let mut t = Tokens(text[start..end].split_whitespace().peekable());
    assert_eq!(t.0.next(), Some("Curves"));
    let n = t.u();
    let curves: Vec<NurbsCurve3> = (0..n).map(|_| read_curve(&mut t)).collect();
    // Edges: "Ed", a tolerance line, then representation lines until "0".
    let mut out = Vec::new();
    let mut lines = text.lines();
    while let Some(l) = lines.next() {
        if l.trim() != "Ed" {
            continue;
        }
        lines.next();
        for r in lines.by_ref() {
            let r = r.trim();
            if r == "0" {
                break;
            }
            let mut tk = r.split_whitespace();
            if tk.next() == Some("1") {
                let idx: usize = tk.next().unwrap().parse().unwrap();
                out.push(curves[idx - 1].clone());
            }
        }
    }
    Some(out)
}

/// Largest closest distance over all profile × guide pairs (the network's own mismatch).
fn mismatch(p: &[NurbsCurve3], g: &[NurbsCurve3]) -> f64 {
    let tol = Tolerance::DEFAULT;
    let mut worst = 0.0f64;
    for a in p {
        for b in g {
            let (s0, s1) = a.domain();
            let d = |s: f64| b.closest_point(a.eval(s), &tol).distance;
            let n = 48;
            let (mut best, mut bs) = (f64::INFINITY, s0);
            for k in 0..=n {
                let s = s0 + (s1 - s0) * k as f64 / n as f64;
                let v = d(s);
                if v < best {
                    best = v;
                    bs = s;
                }
            }
            // Golden-section refinement around the best sample.
            let h = (s1 - s0) / n as f64;
            let (mut lo, mut hi) = ((bs - h).max(s0), (bs + h).min(s1));
            let r = 0.618_033_988_749_895;
            for _ in 0..60 {
                let x1 = hi - r * (hi - lo);
                let x2 = lo + r * (hi - lo);
                if d(x1) < d(x2) {
                    hi = x2;
                } else {
                    lo = x1;
                }
            }
            worst = worst.max(best.min(d(0.5 * (lo + hi))));
        }
    }
    worst
}

fn opts() -> GordonOpts {
    GordonOpts {
        // TiGL's intersection tolerance for these networks (model units).
        net_tol: 1e-3,
        // ffd has a 416-pole guide; its family needs 1484 poles.
        compat: CompatOpts {
            max_poles: 2000,
            ..CompatOpts::default()
        },
        ..GordonOpts::default()
    }
}

#[test]
fn tigl_networks() {
    let mut failures = Vec::new();
    // `AMG_TIGL_ONLY=a,b` restricts the run (debugging).
    let only = std::env::var("AMG_TIGL_ONLY").ok();
    for name in NETWORKS {
        if only
            .as_deref()
            .is_some_and(|o| !o.split(',').any(|x| x == name))
        {
            continue;
        }
        let (Some(p), Some(g)) = (load(name, "profiles.brep"), load(name, "guides.brep")) else {
            continue;
        };
        let all: Vec<NurbsCurve3> = p.iter().chain(&g).cloned().collect();
        let pts: Vec<Point3> = all.iter().flat_map(|c| c.poles().to_vec()).collect();
        let d = amg_core::Aabb3::from_points(pts.iter().copied()).diagonal();
        let closed_p = p
            .iter()
            .filter(|c| {
                c.is_closed(&Tolerance {
                    linear: 1e-3,
                    angular: 1e-9,
                })
            })
            .count();
        let closed_g = g
            .iter()
            .filter(|c| {
                c.is_closed(&Tolerance {
                    linear: 1e-3,
                    angular: 1e-9,
                })
            })
            .count();
        let o = opts();
        let t0 = Instant::now();
        let r = gordon::gordon(&p, &g, &o);
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        match r {
            Ok(gs) => {
                // Certified check (slow) on moderate surfaces; `max_network_error` (a local
                // foot point per sample, so an upper bound) on all.
                let small = gs.surface.poles().nu() * gs.surface.poles().nv() <= 40_000;
                let dev: f64 = if small {
                    all.iter()
                        .map(|c| {
                            check::curve_surface_deviation(c, &gs.surface, 7, &Tolerance::DEFAULT)
                        })
                        .fold(0.0, f64::max)
                } else {
                    0.0
                };
                let base = o.compat.fit_tol.max(1e-12 * d.max(1.0));
                // The network's own mismatch only matters when the deviation exceeds fit_tol.
                let worst = dev.max(gs.max_network_error);
                let m = if worst > base { mismatch(&p, &g) } else { 0.0 };
                println!(
                    "{name}: {}x{} (closed {closed_p}/{closed_g}), D {d:.3e},                      max_network_error {:.2e}, certified {dev:.2e}, poles {}x{}, {ms:.0} ms, mismatch {m:.2e}",
                    p.len(),
                    g.len(),
                    gs.max_network_error,
                    gs.surface.poles().nu(),
                    gs.surface.poles().nv()
                );
                let lim = base.max(m);
                if worst > lim {
                    failures.push(format!("{name}: deviation {worst:e} > {lim:e}"));
                }
            }
            Err(e) => {
                println!(
                    "{name}: {}x{} (closed {closed_p}/{closed_g}), D {d:.3e}: ERROR {e}",
                    p.len(),
                    g.len()
                );
                failures.push(format!("{name}: {e}"));
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Done-when 3 on the fixtures: the uniform-parameter / degree-1 shortcut misses the network
/// curves by far more than `fit_tol` (the KH-15 Gordon reproduces them, `tigl_networks`).
#[test]
fn uniform_shortcut_fails_tigl_networks() {
    let only = std::env::var("AMG_TIGL_ONLY").ok();
    let mut passed = Vec::new();
    for name in NETWORKS {
        if only
            .as_deref()
            .is_some_and(|o| !o.split(',').any(|x| x == name))
        {
            continue;
        }
        let (Some(p), Some(g)) = (load(name, "profiles.brep"), load(name, "guides.brep")) else {
            continue;
        };
        let all: Vec<NurbsCurve3> = p.iter().chain(&g).cloned().collect();
        let s = gordon::gordon_uniform_shortcut(&p, &g, &opts())
            .unwrap()
            .surface;
        // Stop at the first sample that misses by more than 100·fit_tol.
        let lim = 100.0 * opts().compat.fit_tol;
        let mut dev = 0.0f64;
        for c in &all {
            dev = dev.max(interior_deviation(c, &s, lim));
            if dev > lim {
                break;
            }
        }
        println!(
            "{name}: uniform/degree-1 shortcut misses a network curve by {dev:.2e} (first sample over 100·fit_tol, else the largest)"
        );
        if dev <= lim {
            passed.push(name);
        }
    }
    assert!(passed.is_empty(), "the shortcut reproduces {passed:?}");
}

/// Certified distance from 5 interior samples of `c` (ends excluded: they lie on any
/// surface through the corner points) to `s`; returns early once one exceeds `stop`.
fn interior_deviation(c: &NurbsCurve3, s: &amg_nurbs::NurbsSurface3, stop: f64) -> f64 {
    let (a, b) = c.domain();
    let mut worst = 0.0f64;
    for k in [3, 1, 5, 2, 4] {
        let t = a + (b - a) * (k as f64 / 6.0);
        worst = worst.max(
            s.closest_point(c.eval(t), None, &Tolerance::DEFAULT)
                .distance,
        );
        if worst > stop {
            break;
        }
    }
    worst
}
