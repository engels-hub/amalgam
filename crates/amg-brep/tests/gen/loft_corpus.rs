//! `gen_loft_corpus`: writes the handmade loft corpus (S20 KH-05) to
//! `tests/golden/kernel/loft/handmade/<name>/` (or the directory given as the first argument):
//! `case.toml` (schema 1), `op.json` (`KernelOp::ThruSections` on `InputRef(0..n)`),
//! `inputs/<i>.brep` (the section wires) and, where the case has them, `inputs/spine.brep` (its
//! centerline) and `inputs/rail-<j>.brep` (rails).
//!
//! ```text
//! cargo run -p amg-brep --features occt --example gen_loft_corpus [-- <out-dir>]
//! ```
//!
//! The cases are loft classics (design note `kernel-robustness.md` §5.3): twisted squares,
//! shifted start vertices, reversed sections, 4-edge to 3-edge sections, a circle to a square, a
//! star to a circle, the same circle split differently, tangent chains, nearly coincident and
//! coincident sections, mixed open and closed sections, open sections lofted into a shell, cones,
//! bicones and domes on point sections, extreme scales and scale ratios, tilted sections, a
//! centerline arc and S-bend, and a pinched loft with rails. Each has an exact volume where
//! geometry gives one (the untwisted prism a correct alignment produces, a frustum, a cone,
//! Pappus), volume bounds otherwise. The `.brep` files are committed, so the harness does not need
//! this program; rerun it only to change the handmade set.
#![allow(
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "command-line tool"
)]
#![allow(
    clippy::expect_used,
    reason = "a generator: a failing build is a bug here"
)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::fs;
use std::path::{Path, PathBuf};

use amg_brep::capture::{FailureClass, InputRef, KernelOp};
use amg_brep::robust::corpus::case::{CASE_SCHEMA, CaseToml, Expect, loft_corpus_dir};
use amg_brep::robust::corpus::loft::{
    Centerline, EXACT_VOLUME_REL_TOL, Hazard, LoftPart, PAPPUS_REL_TOL, PathArc, Profile, Section,
    SectionSpec, build_part, frame, part_expect, part_tags,
};
use amg_brep::{KernelConfig, OcctKernel, Point2, Point3, Vec3};

struct Hand {
    name: &'static str,
    description: &'static str,
    extra: Vec<&'static str>,
    part: LoftPart,
    expect: Expect,
}

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A section in the plane `z`, turned by `rot` about +z.
fn at(z: f64, rot: f64, profile: Profile) -> Section {
    Section::Wire(SectionSpec {
        frame: frame(p(0.0, 0.0, z), Vec3::Z, Vec3::X, rot),
        profile,
        shift: 0,
        reversed: false,
    })
}

fn with(s: Section, shift: usize, reversed: bool) -> Section {
    match s {
        Section::Wire(mut w) => {
            w.shift = shift;
            w.reversed = reversed;
            Section::Wire(w)
        }
        other => other,
    }
}

/// An axis-aligned square of side `a` (vertex 0 at the (+, −) corner after the 45° turn).
fn square(a: f64) -> Profile {
    Profile::Ngon {
        n: 4,
        r: a / 2.0_f64.sqrt(),
        splits: 1,
    }
}

const SQ: f64 = FRAC_PI_4;

fn circle(r: f64) -> Profile {
    Profile::Circle { r, arcs: 1 }
}

fn ngon(n: usize, r: f64) -> Profile {
    Profile::Ngon { n, r, splits: 1 }
}

fn star(n: usize, outer: f64, inner: f64) -> Profile {
    Profile::Star { n, outer, inner }
}

/// A part with its hazards derived (plus `extra`), smooth unless `ruled`.
fn part(sections: Vec<Section>, ruled: bool, extra: &[Hazard]) -> LoftPart {
    let mut part = LoftPart::new(sections);
    part.ruled = ruled;
    part.derive_hazards();
    for h in extra {
        part.hazard(*h);
    }
    part
}

fn exact(mut part: LoftPart, v: f64) -> LoftPart {
    part.volume = Some((v, EXACT_VOLUME_REL_TOL));
    part.tag("exact");
    part
}

fn bounded(mut part: LoftPart, lo: f64, hi: f64) -> LoftPart {
    part.area_bounds(lo, hi);
    part
}

fn hand(
    name: &'static str,
    description: &'static str,
    extra: &[&'static str],
    part: LoftPart,
) -> Hand {
    let expect = part_expect(&part);
    Hand {
        name,
        description,
        extra: extra.to_vec(),
        part,
        expect,
    }
}

fn frustum(a1: f64, a2: f64, h: f64) -> f64 {
    h / 3.0 * (a1 + a2 + (a1 * a2).sqrt())
}

#[allow(clippy::too_many_lines, reason = "the case list")]
fn cases() -> Vec<Hand> {
    let mut out = Vec::new();
    let (sq_a, h) = (10.0, 15.0);

    // Start vertex and twist.
    out.push(hand(
        "twisted-squares-45",
        "a 10 mm square and the same square turned 45°, 15 mm apart",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, SQ, square(sq_a)),
                    at(h, SQ + FRAC_PI_4, square(sq_a)),
                ],
                false,
                &[Hazard::StartVertex],
            ),
            0.5,
            1.5,
        ),
    ));
    out.push(hand(
        "twisted-squares-90-ruled",
        "a square and the same square turned 90° (start vertex one corner on), ruled: aligned, it is a prism",
        &["smoke"],
        exact(
            part(
                vec![at(0.0, SQ, square(sq_a)), at(h, SQ + FRAC_PI_2, square(sq_a))],
                true,
                &[Hazard::StartVertex],
            ),
            sq_a * sq_a * h,
        ),
    ));
    out.push(hand(
        "twisted-squares-three-30",
        "three squares turned 0°, 30°, 60°",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, SQ, square(sq_a)),
                    at(h, SQ + PI / 6.0, square(sq_a)),
                    at(2.0 * h, SQ + PI / 3.0, square(sq_a)),
                ],
                false,
                &[Hazard::StartVertex],
            ),
            0.5,
            1.5,
        ),
    ));
    out.push(hand(
        "square-start-shifted",
        "two identical squares, the second wire starting one edge on: a prism",
        &["smoke"],
        exact(
            part(
                vec![
                    at(0.0, SQ, square(sq_a)),
                    with(at(h, SQ, square(sq_a)), 1, false),
                ],
                false,
                &[],
            ),
            sq_a * sq_a * h,
        ),
    ));
    out.push(hand(
        "hexagon-start-shifted-3",
        "two identical hexagons, the second wire starting three edges on: a prism",
        &[],
        exact(
            part(
                vec![
                    at(0.0, 0.0, ngon(6, 6.0)),
                    with(at(h, 0.0, ngon(6, 6.0)), 3, false),
                ],
                true,
                &[],
            ),
            ngon(6, 6.0).area() * h,
        ),
    ));
    out.push(hand(
        "star-twisted-36",
        "a 5-point star and the same star turned 36° (inner points over outer points)",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, 0.0, star(5, 8.0, 4.0)),
                    at(h, PI / 5.0, star(5, 8.0, 4.0)),
                ],
                true,
                &[Hazard::StartVertex],
            ),
            0.4,
            1.5,
        ),
    ));
    out.push(hand(
        "ellipse-to-circle-turned",
        "an ellipse with its major axis on y to a circle",
        &[],
        bounded(
            part(
                vec![
                    at(
                        0.0,
                        FRAC_PI_2,
                        Profile::Ellipse {
                            a: 8.0,
                            b: 4.0,
                            arcs: 2,
                        },
                    ),
                    at(h, 0.0, circle(5.0)),
                ],
                false,
                &[Hazard::StartVertex],
            ),
            0.5,
            1.5,
        ),
    ));

    // Orientation.
    out.push(hand(
        "square-reversed",
        "two identical squares, the second running clockwise: a prism",
        &["smoke"],
        exact(
            part(
                vec![
                    at(0.0, SQ, square(sq_a)),
                    with(at(h, SQ, square(sq_a)), 0, true),
                ],
                false,
                &[],
            ),
            sq_a * sq_a * h,
        ),
    ));
    out.push(hand(
        "circle-reversed",
        "two identical circles, the second running clockwise: a cylinder",
        &[],
        exact(
            part(
                vec![
                    at(0.0, 0.0, circle(5.0)),
                    with(at(h, 0.0, circle(5.0)), 0, true),
                ],
                false,
                &[],
            ),
            PI * 25.0 * h,
        ),
    ));
    out.push(hand(
        "star-reversed-shifted",
        "two identical stars, the second clockwise and starting three edges on: a prism",
        &[],
        exact(
            part(
                vec![
                    at(0.0, 0.0, star(5, 8.0, 4.0)),
                    with(at(h, 0.0, star(5, 8.0, 4.0)), 3, true),
                ],
                true,
                &[],
            ),
            star(5, 8.0, 4.0).area() * h,
        ),
    ));
    out.push(hand(
        "middle-section-reversed",
        "three circles of radius 5, 6, 4, the middle one clockwise",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, 0.0, circle(5.0)),
                    with(at(h, 0.0, circle(6.0)), 0, true),
                    at(2.0 * h, 0.0, circle(4.0)),
                ],
                false,
                &[],
            ),
            0.8,
            1.3,
        ),
    ));

    // Edge counts.
    out.push(hand(
        "square-to-triangle",
        "a 4-edge square to a 3-edge triangle",
        &["smoke"],
        bounded(
            part(
                vec![at(0.0, SQ, square(sq_a)), at(h, FRAC_PI_2, ngon(3, 7.0))],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));
    out.push(hand(
        "pentagon-to-square",
        "a pentagon to a square",
        &[],
        bounded(
            part(
                vec![at(0.0, FRAC_PI_2, ngon(5, 7.0)), at(h, SQ, square(sq_a))],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));
    out.push(hand(
        "circle-to-square",
        "a circle (one edge) to a square (four edges)",
        &["smoke"],
        bounded(
            part(
                vec![at(0.0, 0.0, circle(6.0)), at(h, SQ, square(sq_a))],
                false,
                &[],
            ),
            0.6,
            1.4,
        ),
    ));
    out.push(hand(
        "square-circle-square",
        "a square, a circle, a square",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, SQ, square(sq_a)),
                    at(h, 0.0, circle(6.0)),
                    at(2.0 * h, SQ, square(sq_a)),
                ],
                false,
                &[],
            ),
            0.6,
            1.4,
        ),
    ));
    out.push(hand(
        "star-to-circle",
        "a 6-point star to a circle",
        &["smoke"],
        bounded(
            part(
                vec![at(0.0, 0.0, star(6, 9.0, 5.0)), at(h, 0.0, circle(6.0))],
                false,
                &[],
            ),
            0.6,
            1.4,
        ),
    ));
    out.push(hand(
        "hexagon-to-circle",
        "a hexagon to a circle",
        &[],
        bounded(
            part(
                vec![at(0.0, 0.0, ngon(6, 7.0)), at(h, 0.0, circle(6.0))],
                false,
                &[],
            ),
            0.6,
            1.4,
        ),
    ));
    out.push(hand(
        "circle-3-arcs-to-4-arcs",
        "the same circle split into 3 and into 4 arcs: a cylinder",
        &["smoke"],
        exact(
            part(
                vec![
                    at(0.0, 0.0, Profile::Circle { r: 5.0, arcs: 3 }),
                    at(h, 0.0, Profile::Circle { r: 5.0, arcs: 4 }),
                ],
                false,
                &[],
            ),
            PI * 25.0 * h,
        ),
    ));
    out.push(hand(
        "square-8-edges-to-4-edges",
        "a square with split edges to the same square with 4 edges: a prism",
        &[],
        exact(
            part(
                vec![
                    at(
                        0.0,
                        SQ,
                        Profile::Ngon {
                            n: 4,
                            r: sq_a / 2.0_f64.sqrt(),
                            splits: 2,
                        },
                    ),
                    at(h, SQ, square(sq_a)),
                ],
                true,
                &[],
            ),
            sq_a * sq_a * h,
        ),
    ));
    let l_shape = Profile::Polygon {
        points: vec![
            Point2::new(-5.0, -5.0),
            Point2::new(5.0, -5.0),
            Point2::new(5.0, 0.0),
            Point2::new(0.0, 0.0),
            Point2::new(0.0, 5.0),
            Point2::new(-5.0, 5.0),
        ],
    };
    out.push(hand(
        "l-shape-to-square",
        "a concave L (6 edges) to a square",
        &[],
        bounded(
            part(
                vec![at(0.0, 0.0, l_shape), at(h, SQ, square(sq_a))],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));
    out.push(hand(
        "d-shape-to-circle",
        "a D (half circle and its diameter, sharp joints) to a circle",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, 0.0, Profile::DShape { r: 6.0 }),
                    at(h, 0.0, circle(4.0)),
                ],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));

    // Tangent chains.
    let rr = |w: f64, hh: f64, r: f64| Profile::RoundedRect { w, h: hh, r };
    let mut g1 = part(
        vec![
            at(0.0, 0.0, rr(16.0, 10.0, 2.0)),
            at(h, 0.0, rr(12.0, 12.0, 4.0)),
            at(2.0 * h, 0.0, rr(18.0, 8.0, 1.0)),
        ],
        false,
        &[],
    );
    g1.tag("g1");
    out.push(hand(
        "rounded-rect-stack-tangent",
        "three rounded rectangles with different corner radii (line + arc chains, G1 joints)",
        &["smoke"],
        bounded(g1, 0.5, 1.5),
    ));
    let mut g1 = part(
        vec![
            at(0.0, 0.0, Profile::Slot { len: 10.0, r: 3.0 }),
            at(h, 0.0, Profile::Slot { len: 6.0, r: 5.0 }),
        ],
        false,
        &[],
    );
    g1.tag("g1");
    out.push(hand(
        "slot-to-slot-tangent",
        "a long slot to a short wide slot (G1 joints)",
        &[],
        bounded(g1, 0.5, 1.5),
    ));
    out.push(hand(
        "rounded-rect-to-slot",
        "a rounded rectangle (8 segments) to a slot (4 segments)",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, 0.0, rr(16.0, 10.0, 2.0)),
                    at(h, 0.0, Profile::Slot { len: 8.0, r: 4.0 }),
                ],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));
    let mut g1 = part(
        vec![
            at(
                0.0,
                0.0,
                Profile::RoundedNgon {
                    n: 3,
                    r: 8.0,
                    fillet: 1.5,
                },
            ),
            at(
                h,
                0.0,
                Profile::RoundedNgon {
                    n: 3,
                    r: 6.0,
                    fillet: 2.5,
                },
            ),
        ],
        false,
        &[],
    );
    g1.tag("g1");
    out.push(hand(
        "rounded-triangles-tangent",
        "two rounded triangles with different fillet radii (G1 joints)",
        &[],
        bounded(g1, 0.5, 1.5),
    ));

    // Near-coincident and coincident sections.
    out.push(hand(
        "near-coincident-sections",
        "two squares 0.005 mm apart: a 0.5 mm³ prism",
        &[],
        exact(
            part(
                vec![at(0.0, SQ, square(sq_a)), at(0.005, SQ, square(sq_a))],
                false,
                &[Hazard::Coincident],
            ),
            sq_a * sq_a * 0.005,
        ),
    ));
    out.push(hand(
        "near-coincident-middle",
        "three circles at z = 0, 15, 15.002",
        &[],
        bounded(
            part(
                vec![
                    at(0.0, 0.0, circle(5.0)),
                    at(h, 0.0, circle(6.0)),
                    at(h + 0.002, 0.0, circle(6.0)),
                ],
                false,
                &[Hazard::Coincident],
            ),
            0.8,
            1.3,
        ),
    ));
    let coincident = part(
        vec![at(0.0, SQ, square(sq_a)), at(0.0, SQ, square(8.0))],
        false,
        &[Hazard::Coincident],
    );
    out.push(Hand {
        name: "coincident-sections",
        description: "two squares in the same plane: no loft exists",
        extra: vec!["smoke"],
        part: coincident,
        expect: Expect::clean_failure(FailureClass::SectionPreprocess),
    });

    // Open sections.
    let mixed = part(
        vec![
            at(0.0, 0.0, circle(5.0)),
            at(h, 0.0, Profile::OpenArc { r: 5.0, sweep: PI }),
        ],
        false,
        &[],
    );
    out.push(Hand {
        name: "mixed-open-closed",
        description: "a closed circle and an open half arc: no loft exists",
        extra: vec!["smoke"],
        part: mixed,
        expect: Expect::clean_failure(FailureClass::SectionPreprocess),
    });
    let mut open = part(
        vec![
            at(0.0, 0.0, Profile::OpenArc { r: 5.0, sweep: PI }),
            at(
                h,
                0.0,
                Profile::OpenArc {
                    r: 8.0,
                    sweep: 0.8 * PI,
                },
            ),
            at(
                2.0 * h,
                0.0,
                Profile::OpenArc {
                    r: 4.0,
                    sweep: 1.2 * PI,
                },
            ),
        ],
        false,
        &[],
    );
    open.solid = false;
    let expect = part_expect(&open);
    out.push(Hand {
        name: "open-arcs-shell",
        description: "three open arcs lofted into a shell",
        extra: vec!["smoke", "shell"],
        part: open,
        expect,
    });
    let zig = |s: f64| Profile::OpenPolyline {
        points: vec![
            Point2::new(-8.0 * s, 0.0),
            Point2::new(-4.0 * s, 3.0 * s),
            Point2::new(0.0, 0.0),
            Point2::new(4.0 * s, 3.0 * s),
            Point2::new(8.0 * s, 0.0),
        ],
    };
    let mut open = part(
        vec![at(0.0, 0.0, zig(1.0)), at(h, 0.0, zig(0.7))],
        false,
        &[],
    );
    open.solid = false;
    let expect = part_expect(&open);
    out.push(Hand {
        name: "open-zigzags-shell",
        description: "two open zigzag polylines lofted into a shell",
        extra: vec!["shell"],
        part: open,
        expect,
    });

    // Point sections.
    out.push(hand(
        "cone-apex-square-ruled",
        "a square to a point 12 mm above its centre, ruled: a pyramid",
        &["smoke"],
        exact(
            part(
                vec![at(0.0, SQ, square(sq_a)), Section::Point(p(0.0, 0.0, 12.0))],
                true,
                &[],
            ),
            sq_a * sq_a * 12.0 / 3.0,
        ),
    ));
    out.push(hand(
        "apex-offset-circle",
        "a circle to a point off its axis, ruled: an oblique cone",
        &[],
        exact(
            part(
                vec![
                    at(0.0, 0.0, circle(5.0)),
                    Section::Point(p(4.0, -2.0, 10.0)),
                ],
                true,
                &[],
            ),
            PI * 25.0 * 10.0 / 3.0,
        ),
    ));
    out.push(hand(
        "bicone-hexagon",
        "a point, a hexagon, a point, ruled: a bipyramid",
        &[],
        exact(
            part(
                vec![
                    Section::Point(p(0.0, 0.0, -8.0)),
                    at(0.0, 0.0, ngon(6, 6.0)),
                    Section::Point(p(0.0, 0.0, 10.0)),
                ],
                true,
                &[],
            ),
            ngon(6, 6.0).area() * 18.0 / 3.0,
        ),
    ));
    let dome_r = 10.0;
    let dome: Vec<Section> = [0.0, 0.4, 0.7, 0.9]
        .iter()
        .map(|t: &f64| at(t * dome_r, 0.0, circle(dome_r * (1.0 - t * t).sqrt())))
        .chain(std::iter::once(Section::Point(p(0.0, 0.0, dome_r))))
        .collect();
    let mut dome = part(dome, false, &[]);
    let hemi = 2.0 / 3.0 * PI * dome_r.powi(3);
    dome.volume_bounds = Some([0.9 * hemi, 1.05 * hemi]);
    out.push(hand(
        "dome-circles-apex",
        "four circles on a hemisphere of radius 10 closed by its pole, smooth",
        &["smoke"],
        dome,
    ));
    let mut cone = part(
        vec![at(0.0, 0.0, circle(6.0)), Section::Point(p(0.0, 0.0, 12.0))],
        false,
        &[],
    );
    let v = PI * 36.0 * 12.0 / 3.0;
    cone.volume_bounds = Some([0.95 * v, 1.05 * v]);
    out.push(hand(
        "cone-apex-smooth",
        "a circle to its apex, smooth (two sections)",
        &[],
        cone,
    ));

    // Scales and many sections.
    out.push(hand(
        "large-scale-ratio",
        "a circle of radius 50 to one of radius 0.5, 40 mm apart, ruled: a frustum",
        &[],
        exact(
            part(
                vec![at(0.0, 0.0, circle(50.0)), at(40.0, 0.0, circle(0.5))],
                true,
                &[],
            ),
            frustum(PI * 2500.0, PI * 0.25, 40.0),
        ),
    ));
    out.push(hand(
        "tiny-loft",
        "two 0.05 mm squares 0.1 mm apart: a prism",
        &[],
        exact(
            part(
                vec![at(0.0, SQ, square(0.05)), at(0.1, SQ, square(0.05))],
                false,
                &[],
            ),
            0.05 * 0.05 * 0.1,
        ),
    ));
    out.push(hand(
        "huge-loft",
        "circles of radius 500 and 400, 1000 mm apart, ruled: a frustum",
        &[],
        exact(
            part(
                vec![at(0.0, 0.0, circle(500.0)), at(1000.0, 0.0, circle(400.0))],
                true,
                &[],
            ),
            frustum(PI * 250_000.0, PI * 160_000.0, 1000.0),
        ),
    ));
    let many: Vec<Section> = (0..24)
        .map(|i| {
            let z = 2.0 * f64::from(i);
            at(
                z,
                0.0,
                Profile::Ngon {
                    n: 12,
                    r: 5.0 + (0.4 * z).sin(),
                    splits: 1,
                },
            )
        })
        .collect();
    out.push(hand(
        "many-sections-24",
        "24 twelve-gons of radius 5 + sin(0.4 z), 2 mm apart",
        &[],
        bounded(part(many, false, &[]), 0.9, 1.1),
    ));
    let tilted = |z: f64, a: f64| {
        Section::Wire(SectionSpec {
            frame: frame(
                p(0.0, 0.0, z),
                Vec3::new(0.0, a.sin(), a.cos()),
                Vec3::X,
                SQ,
            ),
            profile: square(sq_a),
            shift: 0,
            reversed: false,
        })
    };
    out.push(hand(
        "tilted-sections",
        "three squares tilted -35°, 0°, +35° about x, 20 mm apart",
        &[],
        bounded(
            part(
                vec![tilted(0.0, -0.61), tilted(20.0, 0.0), tilted(40.0, 0.61)],
                false,
                &[],
            ),
            0.5,
            1.5,
        ),
    ));

    // Centerline and rails.
    let arc = Centerline {
        arcs: vec![PathArc {
            radius: 40.0,
            turn: FRAC_PI_2,
        }],
    };
    let len = arc.length();
    let sections: Vec<Section> = (0..4)
        .map(|i| {
            Section::Wire(SectionSpec {
                frame: arc.frame(len * f64::from(i) / 3.0),
                profile: circle(5.0),
                shift: 0,
                reversed: false,
            })
        })
        .collect();
    let mut bend = part(sections, false, &[]);
    bend.volume = Some((PI * 25.0 * len, PAPPUS_REL_TOL));
    bend.centerline = Some(arc);
    bend.tag("centerline");
    bend.tag("pappus");
    out.push(hand(
        "arc-centerline-circles",
        "four circles of radius 5 perpendicular to a 90° arc of radius 40 (Pappus)",
        &["smoke"],
        bend,
    ));
    let s_bend = Centerline {
        arcs: vec![
            PathArc {
                radius: 50.0,
                turn: 0.6,
            },
            PathArc {
                radius: 50.0,
                turn: -0.6,
            },
        ],
    };
    let len = s_bend.length();
    let sections: Vec<Section> = (0..5)
        .map(|i| {
            Section::Wire(SectionSpec {
                frame: s_bend.frame(len * f64::from(i) / 4.0),
                profile: rr(10.0, 6.0, 1.5),
                shift: 0,
                reversed: false,
            })
        })
        .collect();
    let a = rr(10.0, 6.0, 1.5).area();
    let mut s = part(sections, false, &[]);
    s.volume = Some((a * len, PAPPUS_REL_TOL));
    s.centerline = Some(s_bend);
    s.tag("centerline");
    s.tag("pappus");
    out.push(hand(
        "s-bend-rounded-rects",
        "five rounded rectangles perpendicular to an S-bend of two 50 mm arcs (Pappus)",
        &[],
        s,
    ));
    let mut pinched = part(
        vec![at(0.0, SQ, square(sq_a)), at(20.0, SQ, square(sq_a))],
        false,
        &[],
    );
    let c = sq_a / 2.0;
    pinched.rails = vec![
        vec![p(c, c, 0.0), p(c - 2.0, c - 2.0, 10.0), p(c, c, 20.0)],
        vec![p(-c, -c, 0.0), p(-c + 2.0, -c + 2.0, 10.0), p(-c, -c, 20.0)],
    ];
    pinched.tag("rails");
    out.push(hand(
        "rails-pinched-square",
        "two squares with two rails pinching opposite corners by 2 mm half way",
        &[],
        bounded(pinched, 0.6, 1.2),
    ));
    out
}

fn write_case(dir: &Path, k: &OcctKernel, h: &Hand) {
    let case = dir.join(h.name);
    let inputs = case.join("inputs");
    if case.exists() {
        fs::remove_dir_all(&case).expect("old case dir");
    }
    fs::create_dir_all(&inputs).expect("case dir");
    let built = build_part(k, &h.part, h.expect.clone()).expect("build");
    let write = |name: String, s: &amg_brep::Shape| {
        let mut file = fs::File::create(inputs.join(name)).expect("brep file");
        s.write_text(&mut file).expect("brep");
    };
    for (i, w) in built.wires.iter().enumerate() {
        write(format!("{i}.brep"), w);
    }
    if let Some(s) = &built.spine {
        write("spine.brep".to_owned(), s);
    }
    for (j, r) in built.rails.iter().enumerate() {
        write(format!("rail-{j}.brep"), r);
    }
    #[allow(clippy::cast_possible_truncation, reason = "a handful of sections")]
    let op = KernelOp::ThruSections {
        wires: (0..built.wires.len()).map(|i| InputRef(i as u32)).collect(),
        sections: built.sections,
        opts: built.opts,
    };
    fs::write(
        case.join("op.json"),
        serde_json::to_string_pretty(&op).expect("op json") + "\n",
    )
    .expect("op.json");
    let mut tags = part_tags(&h.part, &["handmade"]);
    tags.extend(h.extra.iter().map(|t| (*t).to_owned()));
    let toml = CaseToml {
        schema: CASE_SCHEMA,
        id: format!("loft/handmade/{}", h.name),
        op: "op.json".to_owned(),
        source: "handmade".to_owned(),
        licence: "LicenseRef-Amalgam-Personal".to_owned(),
        tags,
        description: Some(h.description.to_owned()),
        recorded_class: None,
        kernel_version: None,
        expect: h.expect.clone(),
    };
    fs::write(
        case.join("case.toml"),
        format!(
            "# Written by `cargo run -p amg-brep --features occt --example gen_loft_corpus`.\n{}",
            toml::to_string(&toml).expect("case toml")
        ),
    )
    .expect("case.toml");
}

fn main() {
    let dir = std::env::args()
        .nth(1)
        .map_or_else(|| loft_corpus_dir().join("handmade"), PathBuf::from);
    let k = OcctKernel::new(KernelConfig::default());
    let cases = cases();
    let mut names: Vec<&str> = cases.iter().map(|c| c.name).collect();
    names.sort_unstable();
    names.dedup();
    assert_eq!(names.len(), cases.len(), "case names must be unique");
    for h in &cases {
        write_case(&dir, &k, h);
    }
    let smoke = cases.iter().filter(|c| c.extra.contains(&"smoke")).count();
    eprintln!(
        "wrote {} handmade loft cases ({smoke} smoke) to {}",
        cases.len(),
        dir.display()
    );
}
