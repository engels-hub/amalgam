//! S20 KH-06: loft section preprocessing (`robust::loft::prepare_sections`, kernel-free).
//!
//! - Done-when 2: proptests (`props`): matched segment counts equal, arc length kept within
//!   1e-9 relative, user-mapped points are matched vertices exactly, alignment invariant under
//!   cyclic relabelling and reversal of the inputs.
//! - Done-when 3: one fixture per `SectionProblem` variant with the right section index.
//! - Done-when 4: `prepare_is_fast_enough` (6 sections × 32 segments; the release number comes
//!   from the `loft_prepare` bench).
//! - Behaviour: orientation, start alignment, tangent merge, edge-count matching, point
//!   sections, mapping, twist and crossing warnings.
//!
//! The corpus run (Done-when 1) is `kernel_corpus::full_loft_corpus` (strategy `prepared`), and
//! `prepare` on OCCT wires and faces is in `loft_prepare_occt` below.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers outside #[test] functions"
)]

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use amg_brep::robust::loft::{
    LoftError, LoftWarning, MapPoint, PrepareOpts, SectionProblem, prepare_sections,
};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_nurbs::NurbsCurve3;
use amg_nurbs::analytic::{circle_arc, line};
use amg_nurbs::skin::Section;
use proptest::prelude::*;

const TOL: Tolerance = Tolerance::DEFAULT;

/// The xy plane through `origin`.
fn xy(origin: Point3) -> Plane {
    Plane {
        origin,
        x: Dir3::X,
        y: Dir3::Y,
        normal: Dir3::Z,
    }
}

fn at_z(z: f64) -> Plane {
    xy(Point3::new(0.0, 0.0, z))
}

/// A closed polygon through `pts`.
fn polygon(pts: &[Point3]) -> Vec<NurbsCurve3> {
    (0..pts.len())
        .map(|i| line(pts[i], pts[(i + 1) % pts.len()]))
        .collect()
}

/// A regular `n`-gon of radius `r` at height `z`, first vertex at angle `phase`.
fn ngon(n: usize, r: f64, z: f64, phase: f64) -> Vec<Point3> {
    (0..n)
        .map(|i| {
            let a = phase + TAU * i as f64 / n as f64;
            Point3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

fn chain(s: &Section) -> &[NurbsCurve3] {
    match s {
        Section::Chain(c) => c,
        Section::Point(_) => panic!("a point section"),
    }
}

fn length(c: &[NurbsCurve3]) -> f64 {
    c.iter().map(|s| s.arc_length(None, 1e-14)).sum()
}

/// The point at arc-length fraction `f` of a chain.
fn point_at(c: &[NurbsCurve3], f: f64) -> Point3 {
    let total = length(c);
    let mut target = f * total;
    for s in c {
        let l = s.arc_length(None, 1e-14);
        if target <= l {
            return s.eval(s.param_at_length(target, 1e-13));
        }
        target -= l;
    }
    c[c.len() - 1].end()
}

fn prep(
    sections: &[Section],
    o: &PrepareOpts,
) -> (Vec<Section>, amg_brep::robust::loft::LoftDiagnostics) {
    prepare_sections(sections, o, &TOL).unwrap()
}

fn problem(sections: &[Section], o: &PrepareOpts) -> (usize, SectionProblem) {
    match prepare_sections(sections, o, &TOL) {
        Err(LoftError::Section { section, reason }) => (section, reason),
        other => panic!("expected a section problem, got {other:?}"),
    }
}

fn square(side: f64, z: f64) -> Section {
    Section::Chain(polygon(&ngon(4, side / 2f64.sqrt(), z, PI / 4.0)))
}

fn counts(out: &[Section]) -> Vec<usize> {
    out.iter()
        .filter_map(|s| match s {
            Section::Chain(c) => Some(c.len()),
            Section::Point(_) => None,
        })
        .collect()
}

/// A rounded rectangle (lines + quarter arcs, G1 everywhere) at height `z`.
fn rounded_rect(w: f64, h: f64, r: f64, z: f64) -> Vec<NurbsCurve3> {
    let (a, b) = (w / 2.0 - r, h / 2.0 - r);
    let p = |x: f64, y: f64| Point3::new(x, y, z);
    let arc =
        |cx: f64, cy: f64, start: f64| circle_arc(&xy(p(cx, cy)), r, start, PI / 2.0).unwrap();
    vec![
        line(p(-a, -h / 2.0), p(a, -h / 2.0)),
        arc(a, -b, -PI / 2.0),
        line(p(w / 2.0, -b), p(w / 2.0, b)),
        arc(a, b, 0.0),
        line(p(a, h / 2.0), p(-a, h / 2.0)),
        arc(-a, b, PI / 2.0),
        line(p(-w / 2.0, b), p(-w / 2.0, -b)),
        arc(-a, -b, PI),
    ]
}

// ---------------------------------------------------------------------------------------------
// Done-when 3: one fixture per SectionProblem

#[test]
fn every_section_problem_has_a_fixture_with_the_right_index() {
    let o = PrepareOpts::default();
    let mut seen = Vec::new();
    let mut check = |sections: &[Section], o: &PrepareOpts, want: (usize, SectionProblem)| {
        assert_eq!(problem(sections, o), want);
        seen.push(want.1);
    };
    // Mixed closed and open: the open middle section.
    let open = Section::Chain(vec![line(
        Point3::new(0.0, 0.0, 1.0),
        Point3::new(1.0, 0.0, 1.0),
    )]);
    check(
        &[square(2.0, 0.0), open, square(2.0, 2.0)],
        &o,
        (1, SectionProblem::MixedClosedOpen),
    );
    // A bow tie crosses itself.
    let p = |x: f64, y: f64| Point3::new(x, y, 1.0);
    let bowtie = Section::Chain(polygon(&[
        p(0.0, 0.0),
        p(1.0, 1.0),
        p(1.0, 0.0),
        p(0.0, 1.0),
    ]));
    check(
        &[square(2.0, 0.0), square(2.0, 0.5), bowtie],
        &o,
        (2, SectionProblem::SelfIntersecting),
    );
    // A crossing open section.
    let zig = Section::Chain(vec![
        line(p(0.0, 0.0), p(2.0, 2.0)),
        line(p(2.0, 2.0), p(2.0, 0.0)),
        line(p(2.0, 0.0), p(0.0, 2.0)),
    ]);
    let flat = Section::Chain(vec![line(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
    )]);
    check(&[flat, zig], &o, (1, SectionProblem::SelfIntersecting));
    // A zero-length section.
    let dot = Section::Chain(vec![line(
        Point3::new(0.0, 0.0, 1.0),
        Point3::new(0.0, 0.0, 1.0),
    )]);
    check(
        &[square(2.0, 0.0), dot],
        &o,
        (1, SectionProblem::ZeroLength),
    );
    // A point in the middle; a point in a closed loft.
    let apex = Section::Point(Point3::new(0.0, 0.0, 1.0));
    check(
        &[square(2.0, 0.0), apex.clone(), square(2.0, 2.0)],
        &o,
        (1, SectionProblem::PointNotAtEnd),
    );
    let closed = PrepareOpts {
        closed: true,
        ..PrepareOpts::default()
    };
    check(
        &[apex.clone(), square(2.0, 1.0), square(2.0, 2.0)],
        &closed,
        (0, SectionProblem::PointNotAtEnd),
    );
    // A gap between two segments.
    let mut gappy = polygon(&ngon(4, 1.0, 1.0, 0.0));
    gappy[2] = line(gappy[2].start() + Vec3::new(0.01, 0.0, 0.0), gappy[2].end());
    check(
        &[square(2.0, 0.0), Section::Chain(gappy)],
        &o,
        (1, SectionProblem::NotConnected),
    );
    // Mapping: a gap that does not exist, a fraction outside the section, a point section.
    let three = [square(2.0, 0.0), square(2.0, 1.0), square(2.0, 2.0)];
    let map = |m: Vec<MapPoint>| PrepareOpts {
        mapping: m,
        ..PrepareOpts::default()
    };
    let mp = |section, s_this, s_next| MapPoint {
        section,
        s_this,
        s_next,
    };
    check(
        &three,
        &map(vec![mp(2, 0.1, 0.1)]),
        (2, SectionProblem::MappingOutOfRange),
    );
    check(
        &three,
        &map(vec![mp(1, 1.5, 0.1)]),
        (1, SectionProblem::MappingOutOfRange),
    );
    check(
        &[square(2.0, 0.0), apex.clone()],
        &map(vec![mp(0, 0.1, 0.0)]),
        (0, SectionProblem::MappingOutOfRange),
    );
    // Two mapping points of one gap that cross.
    check(
        &three,
        &map(vec![mp(1, 0.1, 0.1), mp(1, 0.4, 0.7), mp(1, 0.7, 0.4)]),
        (1, SectionProblem::MappingConflict),
    );
    // Two sections in one plane; an apex in the last section's plane.
    check(
        &[square(2.0, 0.0), square(3.0, 0.0)],
        &o,
        (1, SectionProblem::Coincident),
    );
    check(
        &[
            square(2.0, 0.0),
            square(2.0, 1.0),
            Section::Point(Point3::new(0.1, 0.2, 1.0)),
        ],
        &o,
        (2, SectionProblem::Coincident),
    );
    // Too few sections; no curve section.
    check(&[square(2.0, 0.0)], &o, (1, SectionProblem::TooFew));
    check(
        &[apex.clone(), Section::Point(Point3::new(0.0, 0.0, 3.0))],
        &o,
        (2, SectionProblem::TooFew),
    );
    for p in SectionProblem::ALL {
        assert!(seen.contains(&p), "no fixture for {p:?}");
    }
}

#[test]
fn errors_carry_the_preprocess_class() {
    let e = prepare_sections(&[square(2.0, 0.0)], &PrepareOpts::default(), &TOL).unwrap_err();
    assert_eq!(
        e.class(),
        amg_brep::capture::FailureClass::SectionPreprocess
    );
    assert_eq!(e.section(), Some(1));
    let k = e.to_kernel_error();
    assert_eq!(
        amg_brep::capture::FailureClass::of(&k),
        amg_brep::capture::FailureClass::SectionPreprocess
    );
    assert!(amg_core::Diagnostic::hint(&e).is_some());
}

#[test]
fn near_coincident_sections_are_fine() {
    let (out, _) = prep(
        &[square(1.0, 0.0), square(1.0, 0.005)],
        &PrepareOpts::default(),
    );
    assert_eq!(counts(&out), [4, 4]);
}

// ---------------------------------------------------------------------------------------------
// Behaviour

/// The largest correspondence line length of gap `g` minus the section distance `h`.
fn max_skew(d: &amg_brep::robust::loft::LoftDiagnostics, g: usize, h: f64) -> f64 {
    d.correspondence[g]
        .iter()
        .map(|(a, b)| a.distance(*b) - h)
        .fold(0.0, f64::max)
}

#[test]
fn shifted_and_reversed_squares_are_aligned() {
    // Section 1 starts two vertices later and runs the other way.
    let mut pts = ngon(4, 1.0, 1.0, PI / 4.0);
    pts.rotate_left(2);
    pts.reverse();
    let (out, d) = prep(
        &[square(2f64.sqrt(), 0.0), Section::Chain(polygon(&pts))],
        &PrepareOpts::default(),
    );
    assert_eq!(counts(&out), [4, 4]);
    assert!(max_skew(&d, 0, 1.0) < 1e-12, "{:?}", d.correspondence);
    assert!(d.twist_deg[0].abs() < 1e-9);
    assert!(d.warnings.is_empty(), "{:?}", d.warnings);
    // Same direction: both counter-clockwise about +z (the loft direction).
    for s in &out {
        let c = chain(s);
        let (a, b) = (c[0].start(), c[0].end());
        assert!(a.cross(b).z > 0.0);
    }
}

#[test]
fn twisted_squares_report_their_twist() {
    let a = square(2.0, 0.0);
    let b = Section::Chain(polygon(&ngon(4, 2f64.sqrt(), 1.0, PI / 4.0 + 0.5)));
    let (_, d) = prep(&[a, b], &PrepareOpts::default());
    assert!(
        (d.twist_deg[0] - 0.5f64.to_degrees()).abs() < 0.5,
        "{:?}",
        d.twist_deg
    );
}

#[test]
fn square_to_triangle_matches_counts_and_keeps_corners() {
    let tri = Section::Chain(polygon(&ngon(3, 1.0, 1.0, 0.3)));
    let (out, d) = prep(&[square(1.5, 0.0), tri], &PrepareOpts::default());
    let n = counts(&out);
    assert_eq!(n[0], n[1]);
    // The union of corners at different fractions: 4 + 3 - (shared start) = 6.
    assert_eq!(n[0], 6);
    assert_eq!(d.correspondence[0].len(), 6);
}

#[test]
fn eight_edges_snap_onto_four() {
    // A square whose edges are split at their midpoints.
    let corners = ngon(4, 1.0, 1.0, PI / 4.0);
    let mut pts = Vec::new();
    for i in 0..4 {
        pts.push(corners[i]);
        pts.push(corners[i].lerp(corners[(i + 1) % 4], 0.5));
    }
    let (out, _) = prep(
        &[square(2f64.sqrt(), 0.0), Section::Chain(polygon(&pts))],
        &PrepareOpts::default(),
    );
    // The midpoints are collinear (G1) joints: merged away, unless merging is off.
    assert_eq!(counts(&out), [4, 4]);
    let off = PrepareOpts {
        merge_tangent_edges: false,
        ..PrepareOpts::default()
    };
    let (out, _) = prep(
        &[square(2f64.sqrt(), 0.0), Section::Chain(polygon(&pts))],
        &off,
    );
    assert_eq!(counts(&out), [8, 8]);
}

#[test]
fn tangent_chains_merge_into_one_curve() {
    let a = Section::Chain(rounded_rect(4.0, 2.0, 0.5, 0.0));
    let b = Section::Chain(rounded_rect(3.0, 3.0, 1.0, 2.0));
    let (out, _) = prep(&[a.clone(), b.clone()], &PrepareOpts::default());
    assert_eq!(counts(&out), [1, 1]);
    // Merged chains keep the length.
    assert!((length(chain(&out[0])) - length(chain(&a))).abs() <= 1e-9 * length(chain(&a)));
    let off = PrepareOpts {
        merge_tangent_edges: false,
        ..PrepareOpts::default()
    };
    let (out, _) = prep(&[a, b], &off);
    let n = counts(&out);
    // 8 corners each at different fractions (only the starts are shared).
    assert!(n[0] == n[1] && n[0] >= 8, "{n:?}");
}

#[test]
fn circles_from_three_and_four_arcs_are_one_curve() {
    let arcs = |n: usize, z: f64, phase: f64| {
        let p = at_z(z);
        (0..n)
            .map(|i| {
                circle_arc(&p, 1.0, phase + TAU * i as f64 / n as f64, TAU / n as f64).unwrap()
            })
            .collect::<Vec<_>>()
    };
    let (out, d) = prep(
        &[
            Section::Chain(arcs(3, 0.0, 0.2)),
            Section::Chain(arcs(4, 1.0, 1.3)),
        ],
        &PrepareOpts::default(),
    );
    assert_eq!(counts(&out), [1, 1]);
    // The free seam of the second circle moved under the first one's.
    assert!(max_skew(&d, 0, 1.0) < 1e-6, "{:?}", d.correspondence);
}

#[test]
fn circle_seam_follows_the_square_corner() {
    let circle = Section::Chain(vec![circle_arc(&at_z(1.0), 1.0, 2.0, TAU).unwrap()]);
    let (out, d) = prep(&[square(2f64.sqrt(), 0.0), circle], &PrepareOpts::default());
    assert_eq!(counts(&out), [4, 4]);
    // The circle is split under the corners: corner at 45°, circle point at 45° too.
    for (a, b) in &d.correspondence[0] {
        let (pa, pb) = (Vec3::new(a.x, a.y, 0.0), Vec3::new(b.x, b.y, 0.0));
        assert!(pa.normalize().dot(pb.normalize()) > 1.0 - 1e-6, "{a} {b}");
    }
}

#[test]
fn apex_sections_pass_through() {
    let apex = Point3::new(0.2, 0.1, 3.0);
    let (out, d) = prep(
        &[square(2.0, 0.0), square(1.0, 1.5), Section::Point(apex)],
        &PrepareOpts::default(),
    );
    assert_eq!(out[2], Section::Point(apex));
    assert_eq!(d.correspondence.len(), 2);
    assert!(d.correspondence[1].iter().all(|l| l.1 == apex));
    let (out, _) = prep(
        &[Section::Point(Point3::ZERO), square(2.0, 1.0)],
        &PrepareOpts::default(),
    );
    assert_eq!(counts(&out), [4]);
}

#[test]
fn open_sections_are_oriented_by_their_ends() {
    let a = vec![line(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0))];
    let b = vec![
        line(Point3::new(2.0, 0.0, 1.0), Point3::new(1.0, 0.5, 1.0)),
        line(Point3::new(1.0, 0.5, 1.0), Point3::new(0.0, 0.0, 1.0)),
    ];
    let (out, d) = prep(
        &[Section::Chain(a), Section::Chain(b)],
        &PrepareOpts::default(),
    );
    assert_eq!(counts(&out), [2, 2]);
    assert!(
        chain(&out[1])[0]
            .start()
            .distance(Point3::new(0.0, 0.0, 1.0))
            < 1e-12
    );
    assert!(
        !d.warnings
            .iter()
            .any(|w| matches!(w, LoftWarning::CrossingCorrespondence { .. }))
    );
}

#[test]
fn mapping_forces_a_half_turn_with_warnings() {
    // Corner 0 of the first square ↔ corner 2 of the second.
    let o = PrepareOpts {
        mapping: vec![MapPoint {
            section: 0,
            s_this: 0.0,
            s_next: 0.5,
        }],
        ..PrepareOpts::default()
    };
    let (out, d) = prep(&[square(2.0, 0.0), square(2.0, 1.0)], &o);
    assert_eq!(counts(&out), [4, 4]);
    assert!(
        (d.twist_deg[0].abs() - 180.0).abs() < 1e-6,
        "{:?}",
        d.twist_deg
    );
    assert!(d.warnings.contains(&LoftWarning::HighTwist {
        gap: 0,
        deg: d.twist_deg[0]
    }));
    assert!(
        d.warnings
            .contains(&LoftWarning::CrossingCorrespondence { gap: 0 })
    );
}

#[test]
fn closed_loft_reports_the_closing_gap() {
    let o = PrepareOpts {
        closed: true,
        ..PrepareOpts::default()
    };
    // Three squares around the y axis (a ring).
    let sec = |a: f64| {
        let f = Plane::from_normal(
            Point3::new(5.0 * a.cos(), 0.0, 5.0 * a.sin()),
            Dir3::try_from(Vec3::new(-a.sin(), 0.0, a.cos())).unwrap(),
        );
        let pts: Vec<Point3> = ngon(4, 1.0, 0.0, PI / 4.0)
            .into_iter()
            .map(|p| f.origin + f.x.get() * p.x + f.y.get() * p.y)
            .collect();
        Section::Chain(polygon(&pts))
    };
    let (out, d) = prep(&[sec(0.0), sec(2.0), sec(4.0)], &o);
    assert_eq!(counts(&out), [4, 4, 4]);
    assert_eq!(d.correspondence.len(), 3);
}

// ---------------------------------------------------------------------------------------------
// Done-when 4

fn star(n: usize, r: f64, z: f64, seed: u64) -> Vec<Point3> {
    let mut s = seed;
    let mut next = || {
        s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((s >> 11) as f64) / ((1u64 << 53) as f64)
    };
    (0..n)
        .map(|i| {
            let a = TAU * (i as f64 + 0.3 * next()) / n as f64;
            let rr = r * (0.7 + 0.3 * next());
            Point3::new(rr * a.cos(), rr * a.sin(), z)
        })
        .collect()
}

#[test]
fn prepare_is_fast_enough() {
    // 6 sections × 32 segments (the dialog's live preview, budget 5 ms in release).
    let sections: Vec<Section> = (0..6)
        .map(|i| {
            let mut pts = star(32, 10.0, 5.0 * i as f64, 17 + i as u64);
            pts.rotate_left(i * 5);
            Section::Chain(polygon(&pts))
        })
        .collect();
    let o = PrepareOpts::default();
    let mut times = Vec::new();
    for _ in 0..15 {
        let t = Instant::now();
        let (out, _) = prep(&sections, &o);
        times.push(t.elapsed().as_secs_f64() * 1e3);
        assert!(counts(&out).iter().all(|c| *c == counts(&out)[0]));
    }
    times.sort_by(f64::total_cmp);
    let median = times[times.len() / 2];
    eprintln!("prepare 6 x 32: median {median:.3} ms");
    let budget = if cfg!(debug_assertions) { 100.0 } else { 5.0 };
    assert!(median < budget, "median {median} ms");
}

// ---------------------------------------------------------------------------------------------
// Done-when 2: proptests

/// A random section, tilted a little about x at height `z`, with a random start vertex and
/// direction: a star-shaped polygon (`n` corners, radius about `r`) or, when `circle` is set, a
/// circle of radius `r` split into `n` arcs at the angles of the corners (G1 everywhere: merged
/// into one curve with a free seam).
#[derive(Clone, Debug)]
struct Poly {
    pts: Vec<Point3>,
    circle: Option<(Plane, f64)>,
}

fn poly_strategy(z: f64) -> impl Strategy<Value = Poly> {
    (
        3usize..12,
        1.0f64..5.0,
        any::<u64>(),
        -0.2f64..0.2,
        0usize..12,
        any::<bool>(),
        prop::bool::weighted(0.25),
    )
        .prop_map(move |(n, r, seed, tilt, shift, rev, circle)| {
            let tilted = |p: Point3| Point3::new(p.x, p.y * tilt.cos(), z + p.y * tilt.sin());
            let plane = Plane {
                origin: Point3::new(0.0, 0.0, z),
                x: Dir3::X,
                y: Dir3::try_from(Vec3::new(0.0, tilt.cos(), tilt.sin())).unwrap(),
                normal: Dir3::try_from(Vec3::new(0.0, -tilt.sin(), tilt.cos())).unwrap(),
            };
            let mut pts: Vec<Point3> = star(n, r, 0.0, seed)
                .into_iter()
                .map(|p| {
                    if circle {
                        let a = p.y.atan2(p.x);
                        tilted(Point3::new(r * a.cos(), r * a.sin(), 0.0))
                    } else {
                        tilted(p)
                    }
                })
                .collect();
            pts.rotate_left(shift % n);
            if rev {
                pts.reverse();
            }
            Poly {
                pts,
                circle: circle.then_some((plane, r)),
            }
        })
}

fn sections_strategy() -> impl Strategy<Value = Vec<Poly>> {
    (2usize..6).prop_flat_map(|n| {
        (0..n)
            .map(|i| poly_strategy(3.0 * i as f64).boxed())
            .collect::<Vec<_>>()
    })
}

fn to_sections(p: &[Poly]) -> Vec<Section> {
    p.iter().map(|x| Section::Chain(curves(x))).collect()
}

fn curves(p: &Poly) -> Vec<NurbsCurve3> {
    let Some((plane, r)) = p.circle else {
        return polygon(&p.pts);
    };
    let angle = |q: Point3| {
        let d = q - plane.origin;
        d.dot(plane.y.get()).atan2(d.dot(plane.x.get()))
    };
    let n = p.pts.len();
    // The direction of travel: counter-clockwise when the angles mostly increase.
    let ccw = (0..n)
        .map(|i| (angle(p.pts[(i + 1) % n]) - angle(p.pts[i])).rem_euclid(TAU))
        .filter(|d| *d < PI)
        .count()
        * 2
        > n;
    (0..n)
        .map(|i| {
            let (a0, a1) = (angle(p.pts[i]), angle(p.pts[(i + 1) % n]));
            let sweep = if ccw {
                (a1 - a0).rem_euclid(TAU)
            } else {
                -(a0 - a1).rem_euclid(TAU)
            };
            circle_arc(&plane, r, a0, sweep).unwrap()
        })
        .collect()
}

fn lines_close(
    a: &[Vec<(Point3, Point3)>],
    b: &[Vec<(Point3, Point3)>],
    tol: f64,
) -> Result<(), String> {
    if a.len() != b.len() {
        return Err(format!("{} vs {} gaps", a.len(), b.len()));
    }
    for (g, (x, y)) in a.iter().zip(b).enumerate() {
        if x.len() != y.len() {
            return Err(format!("gap {g}: {} vs {} lines", x.len(), y.len()));
        }
        for (l, m) in x.iter().zip(y) {
            if l.0.distance(m.0) > tol || l.1.distance(m.1) > tol {
                return Err(format!("gap {g}: {l:?} vs {m:?}"));
            }
        }
    }
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 256,
        failure_persistence: None,
        rng_seed: proptest::test_runner::RngSeed::Fixed(0x0006),
        ..ProptestConfig::default()
    })]

    #[test]
    fn counts_match_and_length_is_kept(polys in sections_strategy()) {
        let input = to_sections(&polys);
        let (out, d) = prepare_sections(&input, &PrepareOpts::default(), &TOL).unwrap();
        let n = counts(&out);
        prop_assert!(n.iter().all(|c| *c == n[0]), "{n:?}");
        prop_assert_eq!(d.correspondence.len(), input.len() - 1);
        for ((a, b), p) in input.iter().zip(&out).zip(&polys) {
            let (la, lb) = (length(chain(a)), length(chain(b)));
            prop_assert!((la - lb).abs() <= 1e-9 * la, "{la} vs {lb}");
            // Every polygon corner is still a vertex (circle joints and straight corners, which
            // turn by at most the merge angle, are merged away).
            if p.circle.is_none() {
                let verts: Vec<Point3> = chain(b).iter().map(NurbsCurve3::start).collect();
                let segs = chain(a);
                for (i, c) in segs.iter().enumerate() {
                    let prev = &segs[(i + segs.len() - 1) % segs.len()];
                    let (u, w) = ((prev.end() - prev.start()).normalize(), (c.end() - c.start()).normalize());
                    if u.cross(w).length() <= 1e-5 && u.dot(w) > 0.0 {
                        continue;
                    }
                    prop_assert!(verts.iter().any(|v| v.distance(c.start()) < 1e-9), "corner {i} lost");
                }
            }
        }
    }

    #[test]
    fn mapped_points_are_matched_vertices(
        polys in sections_strategy(),
        fr in prop::collection::vec((0.0f64..1.0, 0.0f64..1.0), 5),
    ) {
        let input = to_sections(&polys);
        let mapping: Vec<MapPoint> = (0..input.len() - 1)
            .map(|g| MapPoint { section: g, s_this: fr[g].0, s_next: fr[g].1 })
            .collect();
        let o = PrepareOpts { mapping: mapping.clone(), ..PrepareOpts::default() };
        let (out, _) = prepare_sections(&input, &o, &TOL).unwrap();
        let n = counts(&out);
        prop_assert!(n.iter().all(|c| *c == n[0]), "{n:?}");
        for m in &mapping {
            let pa = point_at(chain(&input[m.section]), m.s_this);
            let pb = point_at(chain(&input[m.section + 1]), m.s_next);
            let va: Vec<Point3> = chain(&out[m.section]).iter().map(NurbsCurve3::start).collect();
            let vb: Vec<Point3> = chain(&out[m.section + 1]).iter().map(NurbsCurve3::start).collect();
            let ia = va.iter().position(|v| v.distance(pa) < 1e-8);
            let ib = vb.iter().position(|v| v.distance(pb) < 1e-8);
            prop_assert!(ia.is_some() && ia == ib, "{m:?}: {ia:?} vs {ib:?}");
        }
    }

    #[test]
    fn alignment_is_invariant_under_relabelling_and_reversal(
        polys in sections_strategy(),
        shifts in prop::collection::vec(0usize..12, 6),
        revs in prop::collection::vec(any::<bool>(), 6),
        reverse_all in any::<bool>(),
    ) {
        let input = to_sections(&polys);
        let (_, d0) = prepare_sections(&input, &PrepareOpts::default(), &TOL).unwrap();
        // Relabel and reverse every section but the alignment anchor (the first section with
        // corners keeps its start: every other start follows from it), and optionally reverse
        // the anchor too, keeping its start (its direction is normalised).
        let anchor = polys.iter().position(|p| p.circle.is_none()).unwrap_or(0);
        let changed: Vec<Poly> = polys
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let mut pts = p.pts.clone();
                if i != anchor {
                    let k = shifts[i] % pts.len();
                    pts.rotate_left(k);
                    if revs[i] {
                        pts.reverse();
                    }
                } else if reverse_all {
                    // Reversal keeps the start vertex.
                    pts[1..].reverse();
                }
                Poly { pts, circle: p.circle }
            })
            .collect();
        let (_, d1) = prepare_sections(&to_sections(&changed), &PrepareOpts::default(), &TOL).unwrap();
        // A free seam is placed by a 1D minimisation (golden section on the sampled twist
        // cost), so it is reproduced to about 1e-6 of the radius; corners exactly.
        let tol = if polys.iter().any(|p| p.circle.is_some()) { 1e-5 } else { 1e-8 };
        let close = lines_close(&d0.correspondence, &d1.correspondence, tol);
        prop_assert!(close.is_ok(), "{close:?}");
    }
}

// ---------------------------------------------------------------------------------------------
// `prepare` on kernel shapes (OCCT)

#[test]
fn loft_prepare_occt_reads_wires_faces_and_points() {
    use amg_brep::robust::loft::{LoftSpec, SectionInput, prepare};
    use amg_brep::{BrepKernel, KernelConfig, OCCT_BACKEND, OcctKernel};
    if !OCCT_BACKEND {
        eprintln!("SKIP: needs the occt feature");
        return;
    }
    let k = OcctKernel::new(KernelConfig::default());
    // A square face, a hexagon wire (shifted start, reversed) and an apex.
    let face = k
        .make_planar_polygon(&ngon(4, 1.0, 0.0, PI / 4.0), &[], &TOL)
        .unwrap();
    let mut hex = ngon(6, 1.0, 1.0, 0.4);
    hex.rotate_left(2);
    hex.reverse();
    let segs: Vec<amg_brep::geom::CurveSeg> = polygon(&hex)
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let (t0, t1) = c.domain();
            amg_brep::geom::CurveSeg {
                curve: amg_brep::geom::Curve3::BSpline(c.into()),
                t0,
                t1,
                tag: amg_brep::geom::Tag(i as u64),
            }
        })
        .collect();
    let wire = k.make_wire(&segs, &TOL).unwrap().shape;
    let spec = LoftSpec::new(vec![
        SectionInput::Face {
            shape: face.clone(),
            face: amg_brep::FaceId(0),
        },
        SectionInput::Wire(wire),
        SectionInput::Point(Point3::new(0.0, 0.0, 2.0)),
    ]);
    let (out, d) = prepare(&k, &spec, &TOL).unwrap();
    let n = counts(&out);
    assert_eq!(n[0], n[1]);
    assert!(n[0] >= 6, "{n:?}");
    assert_eq!(d.correspondence.len(), 2);
    assert!(d.twist_deg[0].abs() < 30.0, "{:?}", d.twist_deg);
    // A shell, not a wire: an Input error naming the section.
    let bad = LoftSpec::new(vec![
        SectionInput::Wire(face),
        SectionInput::Point(Point3::new(0.0, 0.0, 2.0)),
    ]);
    match prepare(&k, &bad, &TOL) {
        Err(LoftError::Input { section: 0, .. }) => {}
        other => panic!("{other:?}"),
    }
}
