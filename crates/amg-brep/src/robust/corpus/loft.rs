//! Loft corpus generators, loft judging and the loft failure taxonomy (KH-05, design note
//! `kernel-robustness.md` §5.3).
//!
//! Every generator is a pure function of `(generator, seed)`: [`LoftGenCase::part`] draws the
//! sections (and a centerline or rails) without a kernel, so tags, hazards and the expectation
//! are known when the corpus is loaded, and [`LoftGenCase::build`] builds the wires on a kernel.
//! A loft case's op is always the raw [`KernelOp::ThruSections`]; the `pipe_shell` strategy
//! rewrites it into a multi-section [`KernelOp::Pipe`] ([`to_pipe`]), the `prepared` strategy
//! (KH-06) into a `ThruSections` on the sections prepared by `robust::loft::prepare`
//! ([`to_prepared`]).
//!
//! | generator | sections | oracle |
//! |---|---|---|
//! | `loft_translated` | 2–6 copies of one profile translated along a line (up to 30° oblique), smooth or ruled | **exact** prism volume `A·h` (`h` along the section normal) |
//! | `loft_similar_ruled` | a profile and a copy scaled by 0.3–2.5 about its centre (shifted sideways), ruled | **exact** frustum `h/3·(A₁ + A₂ + √(A₁A₂))` |
//! | `loft_random_stack` | 2–6 sections from {circle, ellipse, rounded rect, n-gon 3–8, star, slot, spline blob}, ±30° in-plane rotation, ±10° tilt, random start vertex, direction and segment counts | volume bounds from the section areas |
//! | `loft_tangent_chains` | 2–4 rounded rects, slots or rounded n-gons (line + arc chains, G1 joints) | volume bounds; G1 across lateral faces (`g1` tag) |
//! | `loft_apex` | a cone or bicone on a point section (ruled, exact `A·h/3`) or a dome of shrinking sections closed by a point | exact or bounds |
//! | `loft_rails` | 2–4 n-gons with 1–4 rails through corresponding vertices, bulging between the sections | rails reproduced (`rail_dev`), volume bounds |
//! | `loft_centerline` | 3–6 sections perpendicular to an arc or S-shaped centerline (the `pipe_shell` spine) | Pappus `∫A ds` (exact for a constant section), bounds otherwise |
//!
//! **Hazards** are the preprocessing problems a case carries on purpose (KH-06's classes), as
//! tags: `orientation` (a section runs the other way), `start_vertex` (shifted start vertex or
//! twist), `edge_count` (different segment counts), `tangent_chain` (G1 joints between segments),
//! `point_section`, `open_closed` (open and closed sections mixed) and `coincident` (sections
//! closer than 0.01 mm).
//!
//! **Taxonomy** ([`LoftFailure`], [`label_record`]). Every loft record that does not pass gets
//! a failure class: the case's preprocessing hazard where it has one (in the priority order of
//! [`Hazard::ALL`]; the hypothesis KH-06 tests by running the corpus on its prepared wires),
//! otherwise the stage the failure showed up in: `surface` (the op failed, crashed or timed out,
//! or the result misses a section or a rail), `sewing` (the result is not a closed solid: open
//! shells, free edges, several solids) or `validity` (BRepCheck problems, the volume outside the
//! oracle). The observed stage is recorded as well ([`CaseRecord::loft_stage`]).
//!
//! The `prepared` strategy (KH-06) is labelled by what failed: a preprocessing error
//! (`SectionPreprocess`) gets the case's hazard (or `preprocessing:input`), while a failure of
//! the op on the prepared wires is labelled by its observed stage only, since the sections were
//! prepared (the KH-05 hypothesis: a failure that stays after preparation is not a preprocessing
//! failure). A G1 break on a `tangent_chain` case stays `preprocessing:tangent_chain`.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use amg_core::{Dir3, Plane, Point2, Point3, Tolerance, Vec2, Vec3};

use super::case::{Expect, Prepared};
use super::harness::{CaseRecord, Strategy, Verdict};
use super::{int, uniform};
use crate::capture::{FailureClass, InputRef, KernelOp};
use crate::error::{KResult, KernelError};
use crate::geom::{BSplineCurveData, Curve3, CurveSeg, Tag};
use crate::kernel::BrepKernel;
use crate::opts::{LoftSection, PipeMode, PipeOpts, TessQuality, ThruSectionsOpts, Transition};
use crate::shape::{Shape, SubKind, SubShape};

/// Section points may be this far from the result, mm (OCCT interpolates the sections; the
/// slack covers its curve conversions; KH-08's own builder targets `fit_tol = 1e-5`).
pub const SECTION_TOL: f64 = 1e-4;
/// Rail points may be this far from the result, mm.
pub const RAIL_TOL: f64 = 1e-3;
/// Largest normal jump across a lateral edge of a `g1` case, rad (design note §5.3).
pub const G1_TOL: f64 = 1e-6;
/// Edges whose normals differ by more than this are treated as intended sharp edges (caps,
/// corners) by the G1 check, rad.
pub const SHARP_ANGLE: f64 = 15.0 * PI / 180.0;
/// Relative slack of the exact (prism, frustum, cone) volume oracles.
pub const EXACT_VOLUME_REL_TOL: f64 = 1e-6;
/// Relative slack of the Pappus oracle of a constant section along an arc centerline (the
/// smooth loft only interpolates the path between the sections).
pub const PAPPUS_REL_TOL: f64 = 5e-3;

/// The loft generators.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum LoftGenerator {
    /// Identical sections translated along a line: exact prism volume.
    LoftTranslated,
    /// Two similar sections, ruled: exact frustum volume.
    LoftSimilarRuled,
    /// Random planar sections with every preprocessing hazard.
    LoftRandomStack,
    /// Line + arc chains with G1 joints.
    LoftTangentChains,
    /// Point sections: cones, bicones and domes.
    LoftApex,
    /// Sections with rails through their vertices.
    LoftRails,
    /// Sections along an arc or S-shaped centerline.
    LoftCenterline,
}

impl LoftGenerator {
    /// Every generator.
    pub const ALL: [LoftGenerator; 7] = [
        LoftGenerator::LoftTranslated,
        LoftGenerator::LoftSimilarRuled,
        LoftGenerator::LoftRandomStack,
        LoftGenerator::LoftTangentChains,
        LoftGenerator::LoftApex,
        LoftGenerator::LoftRails,
        LoftGenerator::LoftCenterline,
    ];

    /// The `seeds.toml` name.
    pub fn name(self) -> &'static str {
        match self {
            LoftGenerator::LoftTranslated => "loft_translated",
            LoftGenerator::LoftSimilarRuled => "loft_similar_ruled",
            LoftGenerator::LoftRandomStack => "loft_random_stack",
            LoftGenerator::LoftTangentChains => "loft_tangent_chains",
            LoftGenerator::LoftApex => "loft_apex",
            LoftGenerator::LoftRails => "loft_rails",
            LoftGenerator::LoftCenterline => "loft_centerline",
        }
    }

    /// The generator called `name`.
    pub fn from_name(name: &str) -> Option<LoftGenerator> {
        LoftGenerator::ALL.into_iter().find(|g| g.name() == name)
    }

    fn salt(self) -> u64 {
        match self {
            LoftGenerator::LoftTranslated => 0x4b48_0501,
            LoftGenerator::LoftSimilarRuled => 0x4b48_0502,
            LoftGenerator::LoftRandomStack => 0x4b48_0503,
            LoftGenerator::LoftTangentChains => 0x4b48_0504,
            LoftGenerator::LoftApex => 0x4b48_0505,
            LoftGenerator::LoftRails => 0x4b48_0506,
            LoftGenerator::LoftCenterline => 0x4b48_0507,
        }
    }
}

/// A preprocessing hazard a case carries on purpose (module docs).
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum Hazard {
    /// Open and closed sections mixed.
    OpenClosed,
    /// Sections (nearly) on top of each other.
    Coincident,
    /// A section runs the other way round.
    Orientation,
    /// Different segment counts.
    EdgeCount,
    /// A shifted start vertex or a twist between neighbours.
    StartVertex,
    /// A point section.
    PointSection,
    /// G1 joints between the segments of a section.
    TangentChain,
}

impl Hazard {
    /// Every hazard, in labelling priority order.
    pub const ALL: [Hazard; 7] = [
        Hazard::OpenClosed,
        Hazard::Coincident,
        Hazard::Orientation,
        Hazard::EdgeCount,
        Hazard::StartVertex,
        Hazard::PointSection,
        Hazard::TangentChain,
    ];

    /// The tag.
    pub fn name(self) -> &'static str {
        match self {
            Hazard::OpenClosed => "open_closed",
            Hazard::Coincident => "coincident",
            Hazard::Orientation => "orientation",
            Hazard::EdgeCount => "edge_count",
            Hazard::StartVertex => "start_vertex",
            Hazard::PointSection => "point_section",
            Hazard::TangentChain => "tangent_chain",
        }
    }

    /// The failure class of a case failing with this hazard.
    pub fn failure(self) -> LoftFailure {
        match self {
            Hazard::OpenClosed => LoftFailure::OpenClosed,
            Hazard::Coincident => LoftFailure::Coincident,
            Hazard::Orientation => LoftFailure::Orientation,
            Hazard::EdgeCount => LoftFailure::EdgeCount,
            Hazard::StartVertex => LoftFailure::StartVertex,
            Hazard::PointSection => LoftFailure::PointSection,
            Hazard::TangentChain => LoftFailure::TangentChain,
        }
    }
}

/// The stage a loft failure belongs to (S20 KH-05 Done-when 2).
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum LoftStage {
    /// Section preparation (KH-06's job).
    Preprocessing,
    /// Surface construction (KH-08, KH-18).
    Surface,
    /// Sewing the faces into a closed solid.
    Sewing,
    /// The result's validity (BRepCheck, the volume oracle).
    Validity,
}

impl LoftStage {
    /// Its name.
    pub fn name(self) -> &'static str {
        match self {
            LoftStage::Preprocessing => "preprocessing",
            LoftStage::Surface => "surface",
            LoftStage::Sewing => "sewing",
            LoftStage::Validity => "validity",
        }
    }
}

/// The failure class of a failing loft record (module docs).
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum LoftFailure {
    /// Preprocessing: open and closed sections mixed.
    OpenClosed,
    /// Preprocessing: coincident sections.
    Coincident,
    /// Preprocessing: section orientation.
    Orientation,
    /// Preprocessing: segment counts.
    EdgeCount,
    /// Preprocessing: start vertex alignment, twist.
    StartVertex,
    /// Preprocessing: point sections.
    PointSection,
    /// Preprocessing: tangent chains not merged.
    TangentChain,
    /// Preprocessing: the kernel rejected the sections (`InvalidInput`) without a known hazard.
    Input,
    /// Surface construction.
    Surface,
    /// Sewing.
    Sewing,
    /// Validity.
    Validity,
}

impl LoftFailure {
    /// Every class.
    pub const ALL: [LoftFailure; 11] = [
        LoftFailure::OpenClosed,
        LoftFailure::Coincident,
        LoftFailure::Orientation,
        LoftFailure::EdgeCount,
        LoftFailure::StartVertex,
        LoftFailure::PointSection,
        LoftFailure::TangentChain,
        LoftFailure::Input,
        LoftFailure::Surface,
        LoftFailure::Sewing,
        LoftFailure::Validity,
    ];

    /// `<stage>:<class>`, for example `preprocessing:start_vertex` or `surface`.
    pub fn name(self) -> &'static str {
        match self {
            LoftFailure::OpenClosed => "preprocessing:open_closed",
            LoftFailure::Coincident => "preprocessing:coincident",
            LoftFailure::Orientation => "preprocessing:orientation",
            LoftFailure::EdgeCount => "preprocessing:edge_count",
            LoftFailure::StartVertex => "preprocessing:start_vertex",
            LoftFailure::PointSection => "preprocessing:point_section",
            LoftFailure::TangentChain => "preprocessing:tangent_chain",
            LoftFailure::Input => "preprocessing:input",
            LoftFailure::Surface => "surface",
            LoftFailure::Sewing => "sewing",
            LoftFailure::Validity => "validity",
        }
    }

    /// The stage.
    pub fn stage(self) -> LoftStage {
        match self {
            LoftFailure::Surface => LoftStage::Surface,
            LoftFailure::Sewing => LoftStage::Sewing,
            LoftFailure::Validity => LoftStage::Validity,
            _ => LoftStage::Preprocessing,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// 2D profiles

/// One 2D segment of a profile, run from its start to its end.
#[derive(Clone, Debug, PartialEq)]
pub enum Seg2 {
    /// A straight segment.
    Line(Point2, Point2),
    /// A circular arc: centre, radius, start angle, counter-clockwise sweep (> 0).
    Arc {
        /// Centre.
        c: Point2,
        /// Radius, mm.
        r: f64,
        /// Start angle from +x, rad.
        start: f64,
        /// Sweep, rad, positive.
        sweep: f64,
    },
    /// An elliptic arc: centre, semi-axes `a ≥ b`, major-axis angle, eccentric angles
    /// `t0 < t1` in `[0, 2π]`.
    Ellipse {
        /// Centre.
        c: Point2,
        /// Major semi-axis, mm.
        a: f64,
        /// Minor semi-axis, mm.
        b: f64,
        /// Major-axis angle from +x, rad.
        rot: f64,
        /// Start eccentric angle.
        t0: f64,
        /// End eccentric angle.
        t1: f64,
    },
    /// A C1 cubic Bézier chain: `3m + 1` poles, piece `i` = poles `3i ..= 3i + 3`.
    Bezier(Vec<Point2>),
}

fn dir2(a: f64) -> Vec2 {
    Vec2::new(a.cos(), a.sin())
}

impl Seg2 {
    /// The point and derivative at `u` ∈ `[0, 1]`.
    pub fn eval(&self, u: f64) -> (Point2, Vec2) {
        match self {
            Seg2::Line(a, b) => (*a + (*b - *a) * u, *b - *a),
            Seg2::Arc { c, r, start, sweep } => {
                let t = start + sweep * u;
                (
                    *c + dir2(t) * *r,
                    Vec2::new(-t.sin(), t.cos()) * (*r * *sweep),
                )
            }
            Seg2::Ellipse {
                c,
                a,
                b,
                rot,
                t0,
                t1,
            } => {
                let t = t0 + (t1 - t0) * u;
                let (x, y) = (dir2(*rot), dir2(*rot + FRAC_PI_2));
                (
                    *c + x * (a * t.cos()) + y * (b * t.sin()),
                    (x * (-a * t.sin()) + y * (b * t.cos())) * (t1 - t0),
                )
            }
            Seg2::Bezier(poles) => {
                let m = (poles.len() - 1) / 3;
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    clippy::cast_precision_loss,
                    reason = "a piece index within the chain"
                )]
                let (i, s) = {
                    let x = u.clamp(0.0, 1.0) * m as f64;
                    let i = (x.floor() as usize).min(m - 1);
                    (i, x - i as f64)
                };
                let [b0, b1, b2, b3] = [
                    poles[3 * i],
                    poles[3 * i + 1],
                    poles[3 * i + 2],
                    poles[3 * i + 3],
                ];
                let v = 1.0 - s;
                let p = b0 * (v * v * v)
                    + b1 * (3.0 * v * v * s)
                    + b2 * (3.0 * v * s * s)
                    + b3 * (s * s * s);
                #[allow(clippy::cast_precision_loss, reason = "a piece count")]
                let d = ((b1 - b0) * (v * v) + (b2 - b1) * (2.0 * v * s) + (b3 - b2) * (s * s))
                    * (3.0 * m as f64);
                (p, d)
            }
        }
    }

    /// The start point.
    pub fn start(&self) -> Point2 {
        self.eval(0.0).0
    }

    /// The end point.
    pub fn end(&self) -> Point2 {
        self.eval(1.0).0
    }
}

/// The signed area enclosed by a closed chain of segments (Green's theorem, 16-point
/// Gauss-Legendre per segment), mm²; positive counter-clockwise.
pub fn signed_area(segs: &[Seg2]) -> f64 {
    let (nodes, weights) = gauss16();
    let mut a = 0.0;
    for s in segs {
        // Bézier chains integrate per piece (the derivative jumps in magnitude at joints).
        let pieces = match s {
            Seg2::Bezier(p) => (p.len() - 1) / 3,
            _ => 1,
        };
        for k in 0..pieces {
            #[allow(clippy::cast_precision_loss, reason = "piece counts")]
            let (u0, du) = (k as f64 / pieces as f64, 1.0 / pieces as f64);
            for (x, w) in nodes.iter().zip(&weights) {
                let u = u0 + du * 0.5 * (x + 1.0);
                let (p, d) = s.eval(u);
                a += 0.5 * w * 0.5 * du * (p.x * d.y - p.y * d.x);
            }
        }
    }
    a
}

/// 16-point Gauss-Legendre nodes and weights on `[-1, 1]` (Newton on the Legendre polynomial).
pub fn gauss16() -> (Vec<f64>, Vec<f64>) {
    let n = 16_usize;
    let mut nodes = Vec::with_capacity(n);
    let mut weights = Vec::with_capacity(n);
    #[allow(clippy::cast_precision_loss, reason = "small integers")]
    for i in 0..n {
        let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut dp = 1.0;
        for _ in 0..100 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let k = k as f64;
                let p2 = ((2.0 * k - 1.0) * x * p1 - (k - 1.0) * p0) / k;
                p0 = p1;
                p1 = p2;
            }
            dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let dx = p1 / dp;
            x -= dx;
            if dx.abs() < 1e-15 {
                break;
            }
        }
        nodes.push(x);
        weights.push(2.0 / ((1.0 - x * x) * dp * dp));
    }
    (nodes, weights)
}

/// The poles of the closed C1 Catmull-Rom chain through `points` (cyclic tangents).
pub fn catmull_rom_closed2(points: &[Point2]) -> Vec<Point2> {
    let n = points.len();
    let t = |i: usize| (points[(i + 1) % n] - points[(i + n - 1) % n]) * 0.5;
    let mut poles = vec![points[0]];
    for i in 0..n {
        let (p0, p1) = (points[i], points[(i + 1) % n]);
        poles.extend([p0 + t(i) / 3.0, p1 - t(i + 1) / 3.0, p1]);
    }
    poles
}

/// The poles of the open C1 Catmull-Rom chain through `points` (≥ 2; one-sided end tangents).
pub fn catmull_rom_open3(points: &[Point3]) -> Vec<Point3> {
    let n = points.len();
    let t = |i: usize| {
        if i == 0 {
            points[1] - points[0]
        } else if i == n - 1 {
            points[n - 1] - points[n - 2]
        } else {
            (points[i + 1] - points[i - 1]) * 0.5
        }
    };
    let mut poles = vec![points[0]];
    for i in 0..n - 1 {
        poles.extend([
            points[i] + t(i) / 3.0,
            points[i + 1] - t(i + 1) / 3.0,
            points[i + 1],
        ]);
    }
    poles
}

/// A planar section profile, centred on the 2D origin, counter-clockwise.
#[derive(Clone, Debug, PartialEq)]
pub enum Profile {
    /// A circle split into `arcs` equal arcs.
    Circle {
        /// Radius, mm.
        r: f64,
        /// Arc count, ≥ 1.
        arcs: usize,
    },
    /// An ellipse split into `arcs` equal parameter ranges.
    Ellipse {
        /// Major semi-axis, mm (along x).
        a: f64,
        /// Minor semi-axis, mm.
        b: f64,
        /// Arc count, ≥ 1.
        arcs: usize,
    },
    /// A `w × h` rectangle with corner radius `r` (8 segments, G1 joints).
    RoundedRect {
        /// Width, mm.
        w: f64,
        /// Height, mm.
        h: f64,
        /// Corner radius, mm, `< min(w, h) / 2`.
        r: f64,
    },
    /// A regular `n`-gon of circumradius `r`, each edge split into `splits` pieces.
    Ngon {
        /// Vertex count, ≥ 3.
        n: usize,
        /// Circumradius, mm.
        r: f64,
        /// Pieces per edge, ≥ 1.
        splits: usize,
    },
    /// A regular `n`-gon of circumradius `r` with corner fillets of radius `fillet` (2n
    /// segments, G1 joints).
    RoundedNgon {
        /// Vertex count, ≥ 3.
        n: usize,
        /// Circumradius, mm.
        r: f64,
        /// Fillet radius, mm.
        fillet: f64,
    },
    /// An `n`-pointed star (2n lines).
    Star {
        /// Points, ≥ 3.
        n: usize,
        /// Outer radius, mm.
        outer: f64,
        /// Inner radius, mm.
        inner: f64,
    },
    /// A slot: two semicircles of radius `r` joined by lines of length `len` (4 segments, G1).
    Slot {
        /// Straight length, mm.
        len: f64,
        /// End radius, mm.
        r: f64,
    },
    /// A smooth blob: the closed C1 spline through points at `radii` (equal angles), one edge.
    Blob {
        /// Radii, ≥ 3.
        radii: Vec<f64>,
    },
    /// A polygon, counter-clockwise.
    Polygon {
        /// Vertices.
        points: Vec<Point2>,
    },
    /// A D: the right half of a circle closed by its diameter (2 segments, sharp joints).
    DShape {
        /// Radius, mm.
        r: f64,
    },
    /// An open circular arc centred on the origin, from angle `-sweep/2` to `sweep/2` (open
    /// section).
    OpenArc {
        /// Radius, mm.
        r: f64,
        /// Sweep, rad.
        sweep: f64,
    },
    /// An open polyline (open section).
    OpenPolyline {
        /// Vertices.
        points: Vec<Point2>,
    },
}

impl Profile {
    /// The segments, counter-clockwise for closed profiles.
    pub fn segs(&self) -> Vec<Seg2> {
        match self {
            Profile::Circle { r, arcs } => {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let sweep = TAU / *arcs as f64;
                (0..*arcs)
                    .map(|i| {
                        #[allow(clippy::cast_precision_loss, reason = "small counts")]
                        let start = sweep * i as f64;
                        Seg2::Arc {
                            c: Point2::ZERO,
                            r: *r,
                            start,
                            sweep,
                        }
                    })
                    .collect()
            }
            Profile::Ellipse { a, b, arcs } => {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let step = TAU / *arcs as f64;
                (0..*arcs)
                    .map(|i| {
                        #[allow(clippy::cast_precision_loss, reason = "small counts")]
                        let t0 = step * i as f64;
                        Seg2::Ellipse {
                            c: Point2::ZERO,
                            a: *a,
                            b: *b,
                            rot: 0.0,
                            t0,
                            t1: if i + 1 == *arcs { TAU } else { t0 + step },
                        }
                    })
                    .collect()
            }
            Profile::RoundedRect { w, h, r } => {
                let (x, y) = (0.5 * w, 0.5 * h);
                let (cx, cy) = (x - r, y - r);
                let arc = |c: Point2, start: f64| Seg2::Arc {
                    c,
                    r: *r,
                    start,
                    sweep: FRAC_PI_2,
                };
                vec![
                    Seg2::Line(Point2::new(x, -cy), Point2::new(x, cy)),
                    arc(Point2::new(cx, cy), 0.0),
                    Seg2::Line(Point2::new(cx, y), Point2::new(-cx, y)),
                    arc(Point2::new(-cx, cy), FRAC_PI_2),
                    Seg2::Line(Point2::new(-x, cy), Point2::new(-x, -cy)),
                    arc(Point2::new(-cx, -cy), PI),
                    Seg2::Line(Point2::new(-cx, -y), Point2::new(cx, -y)),
                    arc(Point2::new(cx, -cy), 1.5 * PI),
                ]
            }
            Profile::Ngon { n, r, splits } => {
                let v = ngon(*n, *r);
                let mut out = Vec::with_capacity(n * splits);
                for i in 0..*n {
                    let (a, b) = (v[i], v[(i + 1) % n]);
                    for k in 0..*splits {
                        #[allow(clippy::cast_precision_loss, reason = "small counts")]
                        let (s0, s1) = (k as f64 / *splits as f64, (k + 1) as f64 / *splits as f64);
                        out.push(Seg2::Line(a + (b - a) * s0, a + (b - a) * s1));
                    }
                }
                out
            }
            Profile::RoundedNgon { n, r, fillet } => {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let step = TAU / *n as f64;
                let alpha = PI - step; // interior angle
                let v = ngon(*n, *r);
                let centre = |i: usize| {
                    let u = (v[i] - Point2::ZERO).normalize();
                    v[i] - u * (fillet / (0.5 * alpha).sin())
                };
                // Vertex i sits at angle i·step; its outward edge normals are at ±step/2.
                let arc_start = |i: usize| {
                    #[allow(clippy::cast_precision_loss, reason = "small counts")]
                    let a = step * i as f64 - 0.5 * step;
                    a
                };
                let mut out = Vec::with_capacity(2 * n);
                for i in 0..*n {
                    let c = centre(i);
                    let start = arc_start(i);
                    out.push(Seg2::Arc {
                        c,
                        r: *fillet,
                        start,
                        sweep: step,
                    });
                    let j = (i + 1) % n;
                    let a_end = c + dir2(start + step) * *fillet;
                    let b_start = centre(j) + dir2(arc_start(j)) * *fillet;
                    out.push(Seg2::Line(a_end, b_start));
                }
                out
            }
            Profile::Star { n, outer, inner } => {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let step = PI / *n as f64;
                let pts: Vec<Point2> = (0..2 * n)
                    .map(|i| {
                        let rho = if i % 2 == 0 { *outer } else { *inner };
                        #[allow(clippy::cast_precision_loss, reason = "small counts")]
                        let a = step * i as f64;
                        Point2::ZERO + dir2(a) * rho
                    })
                    .collect();
                closed_polyline(&pts)
            }
            Profile::Slot { len, r } => {
                let x = 0.5 * len;
                vec![
                    Seg2::Arc {
                        c: Point2::new(x, 0.0),
                        r: *r,
                        start: -FRAC_PI_2,
                        sweep: PI,
                    },
                    Seg2::Line(Point2::new(x, *r), Point2::new(-x, *r)),
                    Seg2::Arc {
                        c: Point2::new(-x, 0.0),
                        r: *r,
                        start: FRAC_PI_2,
                        sweep: PI,
                    },
                    Seg2::Line(Point2::new(-x, -r), Point2::new(x, -r)),
                ]
            }
            Profile::Blob { radii } => {
                let m = radii.len();
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let pts: Vec<Point2> = radii
                    .iter()
                    .enumerate()
                    .map(|(i, rho)| Point2::ZERO + dir2(TAU * i as f64 / m as f64) * *rho)
                    .collect();
                vec![Seg2::Bezier(catmull_rom_closed2(&pts))]
            }
            Profile::Polygon { points } => closed_polyline(points),
            Profile::DShape { r } => vec![
                Seg2::Arc {
                    c: Point2::ZERO,
                    r: *r,
                    start: -FRAC_PI_2,
                    sweep: PI,
                },
                Seg2::Line(Point2::new(0.0, *r), Point2::new(0.0, -r)),
            ],
            Profile::OpenArc { r, sweep } => vec![Seg2::Arc {
                c: Point2::ZERO,
                r: *r,
                start: -0.5 * sweep,
                sweep: *sweep,
            }],
            Profile::OpenPolyline { points } => {
                points.windows(2).map(|w| Seg2::Line(w[0], w[1])).collect()
            }
        }
    }

    /// Whether the profile is closed.
    pub fn closed(&self) -> bool {
        !matches!(self, Profile::OpenArc { .. } | Profile::OpenPolyline { .. })
    }

    /// The enclosed area, mm² (0 for open profiles).
    pub fn area(&self) -> f64 {
        if self.closed() {
            signed_area(&self.segs()).abs()
        } else {
            0.0
        }
    }

    /// Whether neighbouring segments meet tangentially somewhere (a tangent chain).
    pub fn has_g1_joints(&self) -> bool {
        match self {
            Profile::Circle { arcs, .. } | Profile::Ellipse { arcs, .. } => *arcs > 1,
            Profile::Ngon { splits, .. } => *splits > 1,
            Profile::RoundedRect { .. } | Profile::RoundedNgon { .. } | Profile::Slot { .. } => {
                true
            }
            _ => false,
        }
    }

    /// A short tag naming the profile kind.
    pub fn kind(&self) -> &'static str {
        match self {
            Profile::Circle { .. } => "circle",
            Profile::Ellipse { .. } => "ellipse",
            Profile::RoundedRect { .. } => "rounded_rect",
            Profile::Ngon { .. } => "ngon",
            Profile::RoundedNgon { .. } => "rounded_ngon",
            Profile::Star { .. } => "star",
            Profile::Slot { .. } => "slot",
            Profile::Blob { .. } => "blob",
            Profile::Polygon { .. } => "polygon",
            Profile::DShape { .. } => "d_shape",
            Profile::OpenArc { .. } | Profile::OpenPolyline { .. } => "open",
        }
    }

    /// The largest distance of a profile point from the origin, mm.
    pub fn extent(&self) -> f64 {
        self.segs()
            .iter()
            .flat_map(|s| (0..=8).map(move |k| s.eval(f64::from(k) / 8.0).0.length()))
            .fold(0.0, f64::max)
    }
}

/// The vertices of the regular `n`-gon of circumradius `r`, vertex 0 on +x.
pub fn ngon(n: usize, r: f64) -> Vec<Point2> {
    #[allow(clippy::cast_precision_loss, reason = "small counts")]
    (0..n)
        .map(|i| Point2::ZERO + dir2(TAU * i as f64 / n as f64) * r)
        .collect()
}

fn closed_polyline(points: &[Point2]) -> Vec<Seg2> {
    let n = points.len();
    (0..n)
        .map(|i| Seg2::Line(points[i], points[(i + 1) % n]))
        .collect()
}

// ---------------------------------------------------------------------------------------------
// Sections and parts

/// A section: a profile placed in a frame, its segment list started at `shift` and possibly
/// reversed.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionSpec {
    /// The section plane (`x`, `y` carry the profile's axes; `x × y = normal`).
    pub frame: Plane,
    /// The profile.
    pub profile: Profile,
    /// The segment the wire starts with (cyclic).
    pub shift: usize,
    /// Whether the wire runs clockwise.
    pub reversed: bool,
}

/// One section of a loft.
#[derive(Clone, Debug, PartialEq)]
pub enum Section {
    /// A wire.
    Wire(SectionSpec),
    /// A point section.
    Point(Point3),
}

/// An arc of a planar centerline in the world XZ plane (a turtle path starting at the origin
/// heading +z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathArc {
    /// Radius, mm.
    pub radius: f64,
    /// Signed turn angle, rad (positive turns toward +x).
    pub turn: f64,
}

/// A G1 chain of arcs in the XZ plane, from the origin heading +z.
#[derive(Clone, Debug, PartialEq)]
pub struct Centerline {
    /// The arcs.
    pub arcs: Vec<PathArc>,
}

impl Centerline {
    /// The length, mm.
    pub fn length(&self) -> f64 {
        self.arcs.iter().map(|a| a.radius * a.turn.abs()).sum()
    }

    /// The start point and heading (angle of the tangent from +z toward +x) of each arc, plus
    /// the end.
    fn states(&self) -> Vec<(Vec2, f64)> {
        let mut out = vec![(Vec2::ZERO, 0.0)];
        for a in &self.arcs {
            let &(p, psi) = out.last().unwrap_or(&(Vec2::ZERO, 0.0));
            out.push(arc_at(p, psi, *a, a.turn.abs()));
        }
        out
    }

    /// The point and unit tangent at arc length `s` ∈ `[0, length]`.
    pub fn at(&self, s: f64) -> (Point3, Vec3) {
        let states = self.states();
        let mut left = s.max(0.0);
        let last = self.arcs.len().saturating_sub(1);
        for (i, (a, &(p, psi))) in self.arcs.iter().zip(&states).enumerate() {
            let len = a.radius * a.turn.abs();
            if left <= len || i == last {
                let (q, h) = arc_at(p, psi, *a, (left / a.radius).min(a.turn.abs()));
                return (xz(q), Vec3::new(h.sin(), 0.0, h.cos()));
            }
            left -= len;
        }
        (Point3::ZERO, Vec3::Z)
    }

    /// The wire segments (one circular arc each).
    pub fn segs(&self) -> Vec<CurveSeg> {
        let states = self.states();
        self.arcs
            .iter()
            .zip(&states)
            .enumerate()
            .map(|(i, (a, &(p, psi)))| {
                let sign = a.turn.signum();
                let d = Vec2::new(psi.sin(), psi.cos());
                let m = Vec2::new(psi.cos(), -psi.sin());
                let c = p + m * (a.radius * sign);
                let x = (xz(p) - xz(c)).normalize();
                let y = Vec3::new(d.x, 0.0, d.y);
                let frame = Plane {
                    origin: xz(c),
                    x: Dir3::new_unchecked(x),
                    y: Dir3::new_unchecked(y),
                    normal: Dir3::new_unchecked(x.cross(y).normalize()),
                };
                CurveSeg {
                    curve: Curve3::Circle {
                        frame,
                        radius: a.radius,
                    },
                    t0: 0.0,
                    t1: a.turn.abs(),
                    tag: Tag(900 + i as u64),
                }
            })
            .collect()
    }

    /// The section frame at arc length `s`: normal along the tangent, `y` = world +y.
    pub fn frame(&self, s: f64) -> Plane {
        let (p, t) = self.at(s);
        let y = Vec3::Y;
        let x = y.cross(t).normalize();
        Plane {
            origin: p,
            x: Dir3::new_unchecked(x),
            y: Dir3::new_unchecked(y),
            normal: Dir3::new_unchecked(x.cross(y).normalize()),
        }
    }
}

fn xz(p: Vec2) -> Point3 {
    Point3::new(p.x, 0.0, p.y)
}

/// The turtle state after `phi` rad along arc `a` from `(p, psi)`.
fn arc_at(p: Vec2, psi: f64, a: PathArc, phi: f64) -> (Vec2, f64) {
    let sign = a.turn.signum();
    let m0 = Vec2::new(psi.cos(), -psi.sin());
    let c = p + m0 * (a.radius * sign);
    let psi1 = psi + sign * phi;
    let m1 = Vec2::new(psi1.cos(), -psi1.sin());
    (c - m1 * (a.radius * sign), psi1)
}

/// What a loft generator drew.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftPart {
    /// The sections in loft order.
    pub sections: Vec<Section>,
    /// Ruled rather than smooth.
    pub ruled: bool,
    /// A solid rather than a shell.
    pub solid: bool,
    /// The centerline (the `pipe_shell` spine), if any.
    pub centerline: Option<Centerline>,
    /// Rails: the points each rail interpolates (C1 Catmull-Rom), through section vertices.
    pub rails: Vec<Vec<Point3>>,
    /// The hazards the case carries.
    pub hazards: Vec<Hazard>,
    /// Extra tags (`exact`, `g1`, profile kinds, ...).
    pub tags: Vec<String>,
    /// The exact volume and its relative slack, mm³.
    pub volume: Option<(f64, f64)>,
    /// Volume bounds, mm³.
    pub volume_bounds: Option<[f64; 2]>,
}

impl LoftPart {
    /// A smooth solid loft through `sections`, nothing else set.
    pub fn new(sections: Vec<Section>) -> LoftPart {
        LoftPart {
            sections,
            ruled: false,
            solid: true,
            centerline: None,
            rails: Vec::new(),
            hazards: Vec::new(),
            tags: Vec::new(),
            volume: None,
            volume_bounds: None,
        }
    }

    /// Adds a hazard (once).
    pub fn hazard(&mut self, h: Hazard) {
        if !self.hazards.contains(&h) {
            self.hazards.push(h);
        }
    }

    /// Adds an extra tag (once).
    pub fn tag(&mut self, t: &str) {
        if !self.tags.iter().any(|x| x == t) {
            self.tags.push(t.to_owned());
        }
    }

    /// Sets the hazards that follow from the sections: segment counts, orientation, shifted
    /// start vertices, point sections, tangent chains, open/closed mixes. Twists (in-plane
    /// rotation differences) are added by the generators that draw them.
    pub fn derive_hazards(&mut self) {
        let wires: Vec<SectionSpec> = self
            .sections
            .iter()
            .filter_map(|s| match s {
                Section::Wire(w) => Some(w.clone()),
                Section::Point(_) => None,
            })
            .collect();
        let counts: Vec<usize> = wires.iter().map(|w| w.profile.segs().len()).collect();
        if counts.windows(2).any(|c| c[0] != c[1]) {
            self.hazard(Hazard::EdgeCount);
        }
        if wires.windows(2).any(|w| w[0].reversed != w[1].reversed) {
            self.hazard(Hazard::Orientation);
        }
        if wires
            .iter()
            .any(|w| w.shift % w.profile.segs().len().max(1) != 0)
        {
            self.hazard(Hazard::StartVertex);
        }
        if self.sections.iter().any(|s| matches!(s, Section::Point(_))) {
            self.hazard(Hazard::PointSection);
        }
        if wires.iter().any(|w| w.profile.has_g1_joints()) {
            self.hazard(Hazard::TangentChain);
        }
        if wires
            .windows(2)
            .any(|w| w[0].profile.closed() != w[1].profile.closed())
        {
            self.hazard(Hazard::OpenClosed);
        }
        for w in &wires {
            let kind = w.profile.kind();
            self.tag(kind);
        }
    }

    /// The trapezoid volume bounds from the section areas and centre spacing: `[lo·Σ h·min A,
    /// hi·Σ h·max A]` over neighbouring sections.
    pub fn area_bounds(&mut self, lo: f64, hi: f64) {
        let pts: Vec<(Point3, f64)> = self
            .sections
            .iter()
            .map(|s| match s {
                Section::Wire(w) => (w.frame.origin, w.profile.area()),
                Section::Point(p) => (*p, 0.0),
            })
            .collect();
        let (mut a, mut b) = (0.0, 0.0);
        for w in pts.windows(2) {
            let h = w[0].0.distance(w[1].0);
            a += h * w[0].1.min(w[1].1);
            b += h * w[0].1.max(w[1].1);
        }
        self.volume_bounds = Some([lo * a, hi * b]);
    }
}

/// A frame at `origin` with normal `n`, its `x` axis `x_hint` made orthogonal, then turned by
/// `rot` about the normal.
pub fn frame(origin: Point3, n: Vec3, x_hint: Vec3, rot: f64) -> Plane {
    let n = n.normalize();
    let x0 = (x_hint - n * x_hint.dot(n)).normalize();
    let y0 = n.cross(x0);
    let x = x0 * rot.cos() + y0 * rot.sin();
    let y = n.cross(x);
    Plane {
        origin,
        x: Dir3::new_unchecked(x.normalize()),
        y: Dir3::new_unchecked(y.normalize()),
        normal: Dir3::new_unchecked(n),
    }
}

fn map(f: &Plane, p: Point2) -> Point3 {
    f.origin + f.x.get() * p.x + f.y.get() * p.y
}

fn map_dir(f: &Plane, a: f64) -> Vec3 {
    f.x.get() * a.cos() + f.y.get() * a.sin()
}

fn in_plane(f: &Plane, x: Vec3, y: Vec3) -> Plane {
    Plane {
        origin: f.origin,
        x: Dir3::new_unchecked(x.normalize()),
        y: Dir3::new_unchecked(y.normalize()),
        normal: f.normal,
    }
}

/// The poles of a C1 cubic Bézier chain as B-spline data (knots `0..=m`, inner knots triple).
pub fn bezier_chain(poles: Vec<Point3>) -> BSplineCurveData {
    let m = (poles.len() - 1) / 3;
    let mut mults = vec![3_u32; m + 1];
    mults[0] = 4;
    mults[m] = 4;
    #[allow(clippy::cast_precision_loss, reason = "small counts")]
    BSplineCurveData {
        degree: 3,
        knots: (0..=m).map(|i| i as f64).collect(),
        mults,
        poles,
        weights: None,
        periodic: false,
    }
}

fn curve_seg(f: &Plane, s: &Seg2, reversed: bool, tag: u64) -> CurveSeg {
    let (curve, t0, t1) = match s {
        Seg2::Line(a, b) => {
            let (a3, b3) = (map(f, *a), map(f, *b));
            (
                Curve3::Line {
                    origin: a3,
                    dir: Dir3::new_unchecked((b3 - a3).normalize()),
                },
                0.0,
                (b3 - a3).length(),
            )
        }
        Seg2::Arc { c, r, start, sweep } => {
            let x = map_dir(f, *start);
            let y = map_dir(f, *start + FRAC_PI_2);
            let mut fr = in_plane(f, x, y);
            fr.origin = map(f, *c);
            (
                Curve3::Circle {
                    frame: fr,
                    radius: *r,
                },
                0.0,
                *sweep,
            )
        }
        Seg2::Ellipse {
            c,
            a,
            b,
            rot,
            t0,
            t1,
        } => {
            let x = map_dir(f, *rot);
            let y = map_dir(f, *rot + FRAC_PI_2);
            let mut fr = in_plane(f, x, y);
            fr.origin = map(f, *c);
            (
                Curve3::Ellipse {
                    frame: fr,
                    major_radius: *a,
                    minor_radius: *b,
                },
                *t0,
                *t1,
            )
        }
        Seg2::Bezier(poles) => {
            let data = bezier_chain(poles.iter().map(|p| map(f, *p)).collect());
            #[allow(clippy::cast_precision_loss, reason = "small counts")]
            let end = ((poles.len() - 1) / 3) as f64;
            (Curve3::BSpline(data), 0.0, end)
        }
    };
    let (t0, t1) = if reversed { (t1, t0) } else { (t0, t1) };
    CurveSeg {
        curve,
        t0,
        t1,
        tag: Tag(tag),
    }
}

impl SectionSpec {
    /// The 3D wire segments in wire order (shifted, possibly reversed).
    pub fn curve_segs(&self) -> Vec<CurveSeg> {
        let mut segs = self.profile.segs();
        let n = segs.len();
        if self.profile.closed() && n > 0 {
            segs.rotate_left(self.shift % n);
        }
        let mapped: Vec<CurveSeg> = segs
            .iter()
            .enumerate()
            .map(|(i, s)| curve_seg(&self.frame, s, self.reversed, 10 + i as u64))
            .collect();
        if self.reversed {
            mapped.into_iter().rev().collect()
        } else {
            mapped
        }
    }

    /// The profile's area, mm².
    pub fn area(&self) -> f64 {
        self.profile.area()
    }
}

/// Builds the wire of `spec`.
///
/// # Errors
/// The kernel's `make_wire` error (`BackendUnavailable` without OCCT).
pub fn build_section(k: &dyn BrepKernel, spec: &SectionSpec) -> KResult<Shape> {
    Ok(k.make_wire(&spec.curve_segs(), &Tolerance::DEFAULT)?.shape)
}

/// The wire of the open C1 spline through `points` (a straight edge for two points).
///
/// # Errors
/// The kernel's `make_wire` error.
pub fn spline_wire(k: &dyn BrepKernel, points: &[Point3]) -> KResult<Shape> {
    let seg = if points.len() == 2 {
        let (a, b) = (points[0], points[1]);
        CurveSeg {
            curve: Curve3::Line {
                origin: a,
                dir: Dir3::try_from(b - a).map_err(|_| corpus_error("zero-length spine"))?,
            },
            t0: 0.0,
            t1: a.distance(b),
            tag: Tag(800),
        }
    } else {
        let data = bezier_chain(catmull_rom_open3(points));
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        let end = (points.len() - 1) as f64;
        CurveSeg {
            curve: Curve3::BSpline(data),
            t0: 0.0,
            t1: end,
            tag: Tag(800),
        }
    };
    Ok(k.make_wire(&[seg], &Tolerance::DEFAULT)?.shape)
}

/// A vertex shape at `p` (the start vertex of a short line wire), for point profiles of a pipe.
///
/// # Errors
/// The kernel's errors.
pub fn vertex_shape(k: &dyn BrepKernel, p: Point3) -> KResult<Shape> {
    let seg = CurveSeg {
        curve: Curve3::Line {
            origin: p,
            dir: Dir3::Z,
        },
        t0: 0.0,
        t1: 1.0,
        tag: Tag(0),
    };
    let w = k.make_wire(&[seg], &Tolerance::DEFAULT)?.shape;
    let v = w
        .vertices()
        .find(|&v| w.vertex_point(v).distance(p) < 1e-9)
        .ok_or_else(|| corpus_error("no start vertex"))?;
    w.sub_shape(SubShape {
        kind: SubKind::Vertex,
        index: v.0,
    })
}

fn corpus_error(reason: &str) -> KernelError {
    KernelError::InvalidInput {
        what: "corpus",
        reason: reason.to_owned(),
        offending: Vec::new(),
    }
}

// ---------------------------------------------------------------------------------------------
// Generators

/// One synthetic loft case: a generator and a seed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct LoftGenCase {
    /// The generator.
    pub generator: LoftGenerator,
    /// The seed.
    pub seed: u64,
}

/// A generated loft case built on a kernel.
#[derive(Clone, Debug)]
pub struct LoftBuilt {
    /// The section wires (`LoftSection::Wire(i)` = `wires[i]`).
    pub wires: Vec<Shape>,
    /// The sections.
    pub sections: Vec<LoftSection>,
    /// The loft options.
    pub opts: ThruSectionsOpts,
    /// The centerline wire.
    pub spine: Option<Shape>,
    /// The rail wires.
    pub rails: Vec<Shape>,
    /// The expectation.
    pub expect: Expect,
}

/// Builds the wires of `part`.
///
/// # Errors
/// The kernel's errors.
pub fn build_part(k: &dyn BrepKernel, part: &LoftPart, expect: Expect) -> KResult<LoftBuilt> {
    let mut wires = Vec::new();
    let mut sections = Vec::with_capacity(part.sections.len());
    for s in &part.sections {
        match s {
            Section::Wire(w) => {
                sections.push(LoftSection::Wire(wires.len()));
                wires.push(build_section(k, w)?);
            }
            Section::Point(p) => sections.push(LoftSection::Point(*p)),
        }
    }
    let spine = match &part.centerline {
        Some(c) => Some(k.make_wire(&c.segs(), &Tolerance::DEFAULT)?.shape),
        None => None,
    };
    let rails = part
        .rails
        .iter()
        .map(|r| spline_wire(k, r))
        .collect::<KResult<Vec<_>>>()?;
    Ok(LoftBuilt {
        wires,
        sections,
        opts: ThruSectionsOpts {
            solid: part.solid,
            ruled: part.ruled,
            ..ThruSectionsOpts::default()
        },
        spine,
        rails,
        expect,
    })
}

/// A profile from the random-stack family: circle, ellipse, rounded rect, n-gon 3–8, star, slot
/// or spline blob, of size about `size`, with random segment counts.
fn random_profile(state: &mut u64, size: f64) -> Profile {
    match int(state, 0, 6) {
        0 => Profile::Circle {
            r: size,
            arcs: int(state, 1, 4),
        },
        1 => {
            let a = size * uniform(state, 1.0, 1.4);
            Profile::Ellipse {
                a,
                b: a * uniform(state, 0.45, 0.9),
                arcs: int(state, 2, 4),
            }
        }
        2 => {
            let (w, h) = (
                2.0 * size * uniform(state, 0.8, 1.3),
                2.0 * size * uniform(state, 0.6, 1.1),
            );
            Profile::RoundedRect {
                w,
                h,
                r: w.min(h) * uniform(state, 0.08, 0.4),
            }
        }
        3 => Profile::Ngon {
            n: int(state, 3, 8),
            r: size * 1.1,
            splits: if uniform(state, 0.0, 1.0) < 0.25 {
                2
            } else {
                1
            },
        },
        4 => Profile::Star {
            n: int(state, 4, 7),
            outer: size * 1.2,
            inner: size * uniform(state, 0.5, 0.8),
        },
        5 => {
            let r = size * uniform(state, 0.45, 0.7);
            Profile::Slot {
                len: 2.0 * (size * 1.2 - r),
                r,
            }
        }
        _ => Profile::Blob {
            radii: (0..int(state, 5, 9))
                .map(|_| size * uniform(state, 0.75, 1.25))
                .collect(),
        },
    }
}

/// A random symmetric profile (centroid on the origin): circle, ellipse, rounded rect, n-gon,
/// star or slot.
fn symmetric_profile(state: &mut u64, size: f64) -> Profile {
    loop {
        let p = random_profile(state, size);
        if !matches!(p, Profile::Blob { .. }) {
            return p;
        }
    }
}

/// The same profile kind scaled by `s` (keeps segment counts).
pub fn scaled(p: &Profile, s: f64) -> Profile {
    match p {
        Profile::Circle { r, arcs } => Profile::Circle {
            r: r * s,
            arcs: *arcs,
        },
        Profile::Ellipse { a, b, arcs } => Profile::Ellipse {
            a: a * s,
            b: b * s,
            arcs: *arcs,
        },
        Profile::RoundedRect { w, h, r } => Profile::RoundedRect {
            w: w * s,
            h: h * s,
            r: r * s,
        },
        Profile::Ngon { n, r, splits } => Profile::Ngon {
            n: *n,
            r: r * s,
            splits: *splits,
        },
        Profile::RoundedNgon { n, r, fillet } => Profile::RoundedNgon {
            n: *n,
            r: r * s,
            fillet: fillet * s,
        },
        Profile::Star { n, outer, inner } => Profile::Star {
            n: *n,
            outer: outer * s,
            inner: inner * s,
        },
        Profile::Slot { len, r } => Profile::Slot {
            len: len * s,
            r: r * s,
        },
        Profile::Blob { radii } => Profile::Blob {
            radii: radii.iter().map(|r| r * s).collect(),
        },
        Profile::Polygon { points } => Profile::Polygon {
            points: points.iter().map(|p| *p * s).collect(),
        },
        Profile::DShape { r } => Profile::DShape { r: r * s },
        Profile::OpenArc { r, sweep } => Profile::OpenArc {
            r: r * s,
            sweep: *sweep,
        },
        Profile::OpenPolyline { points } => Profile::OpenPolyline {
            points: points.iter().map(|p| *p * s).collect(),
        },
    }
}

fn spec(frame: Plane, profile: Profile) -> SectionSpec {
    SectionSpec {
        frame,
        profile,
        shift: 0,
        reversed: false,
    }
}

fn at_z(z: f64, rot: f64) -> Plane {
    frame(Point3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, rot)
}

fn translated(state: &mut u64) -> LoftPart {
    let size = uniform(state, 3.0, 10.0);
    let profile = if uniform(state, 0.0, 1.0) < 0.3 {
        Profile::Polygon {
            points: super::fillet::star_polygon(state)
                .into_iter()
                .map(|p| p * (size / 9.0))
                .collect(),
        }
    } else {
        random_profile(state, size)
    };
    let n = int(state, 2, 6);
    let tilt = uniform(state, 0.0, 30.0_f64.to_radians());
    let az = uniform(state, 0.0, TAU);
    let dir = Vec3::new(tilt.sin() * az.cos(), tilt.sin() * az.sin(), tilt.cos());
    let rot = uniform(state, 0.0, TAU);
    let mut t = 0.0;
    let mut sections = Vec::with_capacity(n);
    for i in 0..n {
        if i > 0 {
            t += uniform(state, 4.0, 15.0);
        }
        sections.push(Section::Wire(spec(
            frame(Point3::ZERO + dir * t, Vec3::Z, Vec3::X, rot),
            profile.clone(),
        )));
    }
    let mut part = LoftPart::new(sections);
    part.ruled = uniform(state, 0.0, 1.0) < 0.4;
    part.volume = Some((profile.area() * t * dir.z, EXACT_VOLUME_REL_TOL));
    part.derive_hazards();
    // Identical sections: their joints are matched one to one, nothing to merge.
    part.hazards.retain(|h| *h != Hazard::TangentChain);
    part.tag("exact");
    part
}

fn similar(state: &mut u64) -> LoftPart {
    let size = uniform(state, 3.0, 10.0);
    let profile = random_profile(state, size);
    let s = uniform(state, 0.3, 2.5);
    let h = uniform(state, 4.0, 25.0);
    let shift = Vec3::new(
        uniform(state, -0.3, 0.3) * size,
        uniform(state, -0.3, 0.3) * size,
        h,
    );
    let rot = uniform(state, 0.0, TAU);
    let a1 = profile.area();
    let a2 = a1 * s * s;
    let mut part = LoftPart::new(vec![
        Section::Wire(spec(at_z(0.0, rot), profile.clone())),
        Section::Wire(spec(
            frame(Point3::ZERO + shift, Vec3::Z, Vec3::X, rot),
            scaled(&profile, s),
        )),
    ]);
    part.ruled = true;
    part.volume = Some((h / 3.0 * (a1 + a2 + (a1 * a2).sqrt()), EXACT_VOLUME_REL_TOL));
    part.derive_hazards();
    part.hazards.retain(|h| *h != Hazard::TangentChain);
    part.tag("exact");
    part
}

fn random_stack(state: &mut u64) -> LoftPart {
    let n = int(state, 2, 6);
    let mut z = 0.0;
    let mut sections = Vec::with_capacity(n);
    let mut twist = false;
    let base_rot = uniform(state, 0.0, TAU);
    for i in 0..n {
        let size = uniform(state, 4.0, 10.0);
        if i > 0 {
            z += uniform(state, 8.0, 16.0);
        }
        let rot = uniform(state, -30.0_f64.to_radians(), 30.0_f64.to_radians());
        if rot.abs() > 15.0_f64.to_radians() {
            twist = true;
        }
        let tilt = uniform(state, 0.0, 10.0_f64.to_radians());
        let az = uniform(state, 0.0, TAU);
        let normal = Vec3::new(tilt.sin() * az.cos(), tilt.sin() * az.sin(), tilt.cos());
        let origin = Point3::new(uniform(state, -1.5, 1.5), uniform(state, -1.5, 1.5), z);
        let profile = random_profile(state, size);
        let count = profile.segs().len();
        let shift = if uniform(state, 0.0, 1.0) < 0.5 {
            int(state, 0, count.saturating_sub(1))
        } else {
            0
        };
        let reversed = i > 0 && uniform(state, 0.0, 1.0) < 0.25;
        sections.push(Section::Wire(SectionSpec {
            frame: frame(origin, normal, Vec3::X, base_rot + rot),
            profile,
            shift,
            reversed,
        }));
    }
    let mut part = LoftPart::new(sections);
    part.derive_hazards();
    if twist {
        part.hazard(Hazard::StartVertex);
    }
    part.area_bounds(0.5, 1.5);
    part
}

fn tangent_chains(state: &mut u64) -> LoftPart {
    let kind = int(state, 0, 2);
    let n = int(state, 2, 4);
    // Rounded n-gons keep their vertex count across the sections.
    let verts = int(state, 3, 6);
    let mut z = 0.0;
    let mut sections = Vec::with_capacity(n);
    for i in 0..n {
        if i > 0 {
            z += uniform(state, 6.0, 14.0);
        }
        let size = uniform(state, 4.0, 10.0);
        let shape = uniform(state, 0.55, 1.0);
        let profile = match kind {
            0 => {
                let (w, h) = (2.0 * size, 2.0 * size * shape);
                Profile::RoundedRect {
                    w,
                    h,
                    r: w.min(h) * uniform(state, 0.1, 0.4),
                }
            }
            1 => {
                let r = size * 0.4 * shape;
                Profile::Slot {
                    len: 2.0 * size - 2.0 * r,
                    r,
                }
            }
            _ => Profile::RoundedNgon {
                n: verts,
                r: size,
                fillet: size * uniform(state, 0.1, 0.3),
            },
        };
        sections.push(Section::Wire(spec(at_z(z, 0.0), profile)));
    }
    let mut part = LoftPart::new(sections);
    part.derive_hazards();
    part.tag("g1");
    part.area_bounds(0.5, 1.5);
    part
}

fn apex(state: &mut u64) -> LoftPart {
    let size = uniform(state, 3.0, 10.0);
    let base = symmetric_profile(state, size);
    let h = uniform(state, 5.0, 25.0);
    let a = base.area();
    let mut part = match int(state, 0, 2) {
        0 => {
            // A cone (or pyramid) with its tip anywhere above the base: V = A·h/3.
            let tip = Point3::new(
                uniform(state, -0.5, 0.5) * size,
                uniform(state, -0.5, 0.5) * size,
                h,
            );
            let mut p = LoftPart::new(vec![
                Section::Wire(spec(at_z(0.0, 0.0), base)),
                Section::Point(tip),
            ]);
            p.ruled = true;
            p.volume = Some((a * h / 3.0, EXACT_VOLUME_REL_TOL));
            p.tag("exact");
            p.tag("cone");
            p
        }
        1 => {
            // A bicone: point, base, point.
            let h2 = uniform(state, 5.0, 25.0);
            let mut p = LoftPart::new(vec![
                Section::Point(Point3::new(0.0, 0.0, -h2)),
                Section::Wire(spec(at_z(0.0, 0.0), base)),
                Section::Point(Point3::new(0.0, 0.0, h)),
            ]);
            p.ruled = true;
            p.volume = Some((a * (h + h2) / 3.0, EXACT_VOLUME_REL_TOL));
            p.tag("exact");
            p.tag("bicone");
            p
        }
        _ => {
            // A dome: sections on a half ellipsoid, closed by its tip, smooth. V ≈ 2/3·A·h.
            let m = int(state, 2, 4);
            let mut sections = Vec::with_capacity(m + 1);
            for i in 0..m {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let t = i as f64 / m as f64;
                let s = (1.0 - t * t).sqrt();
                sections.push(Section::Wire(spec(at_z(t * h, 0.0), scaled(&base, s))));
            }
            sections.push(Section::Point(Point3::new(0.0, 0.0, h)));
            let mut p = LoftPart::new(sections);
            let v = 2.0 / 3.0 * a * h;
            p.volume_bounds = Some([0.8 * v, 1.1 * v]);
            p.tag("dome");
            p
        }
    };
    part.derive_hazards();
    part
}

fn rails(state: &mut u64) -> LoftPart {
    let n = int(state, 2, 4);
    let verts = int(state, 3, 6);
    let mut z = 0.0;
    let mut sections = Vec::with_capacity(n);
    let mut sizes = Vec::with_capacity(n);
    for i in 0..n {
        if i > 0 {
            z += uniform(state, 8.0, 16.0);
        }
        let size = uniform(state, 4.0, 10.0);
        sizes.push((z, size));
        sections.push(Section::Wire(spec(
            at_z(z, 0.0),
            Profile::Ngon {
                n: verts,
                r: size,
                splits: 1,
            },
        )));
    }
    let count = int(state, 1, verts.min(4));
    let mut chosen: Vec<usize> = (0..verts).collect();
    let mut rail_vertices = Vec::with_capacity(count);
    for _ in 0..count {
        rail_vertices.push(chosen.remove(int(state, 0, chosen.len() - 1)));
    }
    rail_vertices.sort_unstable();
    let rails = rail_vertices
        .iter()
        .map(|&j| {
            #[allow(clippy::cast_precision_loss, reason = "small counts")]
            let d = dir2(TAU * j as f64 / verts as f64);
            let at = |z: f64, r: f64| Point3::new(d.x * r, d.y * r, z);
            let mut pts = vec![at(sizes[0].0, sizes[0].1)];
            for w in sizes.windows(2) {
                let ((z0, r0), (z1, r1)) = (w[0], w[1]);
                let bulge = uniform(state, -0.15, 0.3) * r0.min(r1);
                pts.push(at(0.5 * (z0 + z1), 0.5 * (r0 + r1) + bulge));
                pts.push(at(z1, r1));
            }
            pts
        })
        .collect();
    let mut part = LoftPart::new(sections);
    part.rails = rails;
    part.derive_hazards();
    part.tag("rails");
    part.area_bounds(0.5, 1.6);
    part
}

fn centerline(state: &mut u64) -> LoftPart {
    let r0 = uniform(state, 40.0, 80.0);
    let path = if uniform(state, 0.0, 1.0) < 0.5 {
        Centerline {
            arcs: vec![PathArc {
                radius: r0,
                turn: uniform(state, 30.0, 120.0).to_radians(),
            }],
        }
    } else {
        Centerline {
            arcs: vec![
                PathArc {
                    radius: r0,
                    turn: uniform(state, 25.0, 60.0).to_radians(),
                },
                PathArc {
                    radius: uniform(state, 40.0, 80.0),
                    turn: -uniform(state, 25.0, 60.0).to_radians(),
                },
            ],
        }
    };
    let len = path.length();
    let n = int(state, 3, 6);
    let size = uniform(state, 3.0, 8.0);
    let base = symmetric_profile(state, size);
    let constant = uniform(state, 0.0, 1.0) < 0.5;
    let mut sections = Vec::with_capacity(n);
    let mut areas = Vec::with_capacity(n);
    for i in 0..n {
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        let s = len * i as f64 / (n - 1) as f64;
        let k = if constant {
            1.0
        } else {
            uniform(state, 0.7, 1.3)
        };
        let p = scaled(&base, k);
        areas.push(p.area());
        sections.push(Section::Wire(spec(path.frame(s), p)));
    }
    let mut part = LoftPart::new(sections);
    if constant {
        part.volume = Some((base.area() * len, PAPPUS_REL_TOL));
        part.tag("pappus");
    } else {
        let lo = areas.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = areas.iter().copied().fold(0.0, f64::max);
        part.volume_bounds = Some([0.9 * lo * len, 1.1 * hi * len]);
    }
    part.centerline = Some(path);
    part.derive_hazards();
    part.tag("centerline");
    part
}

impl LoftGenCase {
    /// The case id: `loft/synthetic/<generator>-<seed>`.
    pub fn id(&self) -> String {
        format!("loft/synthetic/{}-{:04}", self.generator.name(), self.seed)
    }

    /// The sections (and centerline or rails) this case draws; no kernel needed.
    pub fn part(&self) -> LoftPart {
        let mut state = self.seed ^ (self.generator.salt() << 32);
        match self.generator {
            LoftGenerator::LoftTranslated => translated(&mut state),
            LoftGenerator::LoftSimilarRuled => similar(&mut state),
            LoftGenerator::LoftRandomStack => random_stack(&mut state),
            LoftGenerator::LoftTangentChains => tangent_chains(&mut state),
            LoftGenerator::LoftApex => apex(&mut state),
            LoftGenerator::LoftRails => rails(&mut state),
            LoftGenerator::LoftCenterline => centerline(&mut state),
        }
    }

    /// The tags: `loft`, the generator name, `synthetic`, `ruled`/`smooth`, the hazards and the
    /// part's extra tags.
    pub fn tags(&self) -> Vec<String> {
        part_tags(&self.part(), &[self.generator.name(), "synthetic"])
    }

    /// The expectation: success, with the part's volume oracle.
    pub fn expect(&self) -> Expect {
        part_expect(&self.part())
    }

    /// Builds the wires on `k`.
    ///
    /// # Errors
    /// The kernel's error (`BackendUnavailable` without OCCT).
    pub fn build(&self, k: &dyn BrepKernel) -> KResult<LoftBuilt> {
        let part = self.part();
        build_part(k, &part, part_expect(&part))
    }
}

/// The tags of `part`: `loft`, `first`, `ruled`/`smooth`, the hazards, the extra tags.
pub fn part_tags(part: &LoftPart, first: &[&str]) -> Vec<String> {
    let mut tags = vec!["loft".to_owned()];
    tags.extend(first.iter().map(|s| (*s).to_owned()));
    tags.push(if part.ruled { "ruled" } else { "smooth" }.to_owned());
    for h in Hazard::ALL {
        if part.hazards.contains(&h) {
            tags.push(h.name().to_owned());
        }
    }
    for t in &part.tags {
        if !tags.contains(t) {
            tags.push(t.clone());
        }
    }
    tags
}

/// The expectation of `part`: success with its volume oracle (none for a shell).
pub fn part_expect(part: &LoftPart) -> Expect {
    let mut e = Expect::success();
    if part.solid {
        if let Some((v, tol)) = part.volume {
            e.volume = Some(v);
            e.volume_rel_tol = Some(tol);
        }
        e.volume_bounds = part.volume_bounds;
    }
    e
}

// ---------------------------------------------------------------------------------------------
// Pipe-shell conversion, judging, labelling

/// Whether a result of `op` must be a closed solid (false for lofts and pipes asked for a shell).
pub fn wants_solid(op: &KernelOp) -> bool {
    match op {
        KernelOp::ThruSections { opts, .. } => opts.solid,
        KernelOp::Pipe { opts, .. } => opts.solid,
        _ => true,
    }
}

/// Whether `op` is a loft or pipe.
pub fn is_loft_op(op: &KernelOp) -> bool {
    matches!(op, KernelOp::ThruSections { .. } | KernelOp::Pipe { .. })
}

/// The section wires of a loft or pipe op (not point sections, not the spine).
pub fn section_wires<'a>(op: &KernelOp, inputs: &'a [Shape]) -> Vec<&'a Shape> {
    let get = |r: &InputRef| inputs.get(r.0 as usize);
    match op {
        KernelOp::ThruSections { wires, .. } => wires.iter().filter_map(get).collect(),
        KernelOp::Pipe {
            operands, profiles, ..
        } => operands
            .iter()
            .take(*profiles)
            .filter_map(get)
            .filter(|s| s.count(SubKind::Edge) > 0)
            .collect(),
        _ => Vec::new(),
    }
}

const SAMPLE_Q: TessQuality = TessQuality {
    linear: 0.02,
    angular: 0.15,
    relative: false,
    min_size: 0.0,
    max_linear_abs: None,
};

/// Up to `n` points of `s`'s edge polylines per edge (ends included), evenly by index.
fn edge_samples(k: &dyn BrepKernel, s: &Shape, n: usize) -> Vec<Point3> {
    let mut out = Vec::new();
    for e in s.edges() {
        let Ok(pts) = k.tessellate_edge(s, e, &SAMPLE_Q) else {
            continue;
        };
        if pts.is_empty() {
            continue;
        }
        let m = pts.len();
        for i in 0..n.min(m) {
            let j = if n.min(m) == 1 {
                0
            } else {
                i * (m - 1) / (n.min(m) - 1)
            };
            out.push(pts[j]);
        }
    }
    out
}

/// The length-weighted centre of a wire's edge polylines (a point for a vertex shape).
fn wire_centre(k: &dyn BrepKernel, w: &Shape) -> Option<Point3> {
    let mut sum = Vec3::ZERO;
    let mut total = 0.0;
    for e in w.edges() {
        let Ok(pts) = k.tessellate_edge(w, e, &SAMPLE_Q) else {
            continue;
        };
        for seg in pts.windows(2) {
            let l = seg[0].distance(seg[1]);
            sum += (seg[0] + seg[1]) * (0.5 * l);
            total += l;
        }
    }
    if total > 0.0 {
        Some(Point3::ZERO + sum / total)
    } else {
        w.vertices().next().map(|v| w.vertex_point(v))
    }
}

/// The spine through the section centres: a line when they are collinear, else the C1
/// Catmull-Rom spline through them.
///
/// # Errors
/// `InvalidInput { what: "corpus" }` for coincident end centres; the kernel's errors.
pub fn centroid_spine(k: &dyn BrepKernel, centres: &[Point3]) -> KResult<Shape> {
    let (first, last) = match (centres.first(), centres.last()) {
        (Some(a), Some(b)) if a.distance(*b) > 1e-6 => (*a, *b),
        _ => return Err(corpus_error("the section centres coincide: no spine")),
    };
    let axis = (last - first).normalize();
    let len = first.distance(last);
    let collinear = centres.iter().all(|c| {
        let d = *c - first;
        (d - axis * d.dot(axis)).length() <= 1e-6 * len.max(1.0)
    });
    // A spline needs distinct consecutive points.
    let mut pts: Vec<Point3> = Vec::with_capacity(centres.len());
    for c in centres {
        if pts.last().is_none_or(|p: &Point3| p.distance(*c) > 1e-6) {
            pts.push(*c);
        }
    }
    if collinear || pts.len() < 3 {
        spline_wire(k, &[first, last])
    } else {
        spline_wire(k, &pts)
    }
}

/// Rewrites a loft case into the `pipe_shell` strategy's multi-section `pipe`: every section in
/// order as a profile (point sections as vertices), along the case's centerline or the spine
/// through the section centres, corrected Frenet, transformed corners, a solid when the loft
/// asked for one.
///
/// # Errors
/// `InvalidInput { what: "strategy" }` for a non-loft op; `InvalidInput { what: "corpus" }` for
/// a closed loft (pipe-shell cannot close one) or coincident centres; the kernel's errors.
pub fn to_pipe(k: &dyn BrepKernel, p: Prepared) -> KResult<Prepared> {
    let KernelOp::ThruSections {
        wires,
        sections,
        opts,
    } = &p.op
    else {
        return Err(KernelError::InvalidInput {
            what: "strategy",
            reason: "pipe_shell runs loft cases only".to_owned(),
            offending: Vec::new(),
        });
    };
    let mut profiles: Vec<Shape> = Vec::with_capacity(sections.len());
    let mut centres = Vec::with_capacity(sections.len());
    let mut used = Vec::new();
    for s in sections {
        match s {
            LoftSection::Wire(i) => {
                if used.contains(i) {
                    return Err(corpus_error("a closed loft has no pipe-shell form"));
                }
                used.push(*i);
                let r = wires
                    .get(*i)
                    .ok_or_else(|| corpus_error("section index out of range"))?;
                let w = p
                    .inputs
                    .get(r.0 as usize)
                    .ok_or_else(|| corpus_error("input out of range"))?
                    .clone();
                centres.push(wire_centre(k, &w).ok_or_else(|| corpus_error("empty section"))?);
                profiles.push(w);
            }
            LoftSection::Point(pt) => {
                centres.push(*pt);
                profiles.push(vertex_shape(k, *pt)?);
            }
        }
    }
    let spine = match &p.spine {
        Some(s) => s.clone(),
        None => centroid_spine(k, &centres)?,
    };
    let n = profiles.len();
    let mut inputs = profiles;
    inputs.push(spine);
    #[allow(clippy::cast_possible_truncation, reason = "a handful of operands")]
    let operands = (0..=n).map(|i| InputRef(i as u32)).collect();
    Ok(Prepared {
        op: KernelOp::Pipe {
            operands,
            profiles: n,
            opts: PipeOpts {
                mode: PipeMode::CorrectedFrenet,
                twist: None,
                scale: None,
                solid: opts.solid,
                transition: Transition::Transformed,
            },
        },
        inputs,
        expect: p.expect,
        spine: p.spine,
        rails: p.rails,
    })
}

/// Rewrites a loft case into the `prepared` strategy's op (KH-06): the sections go through
/// [`crate::robust::loft::prepare`] (a closed loft repeats its first wire last, as in the case
/// ops; merged tangent chains first, unmerged when OCCT fails on the merged form), each
/// prepared segment becomes an edge on its input
/// edge's curve where it lies on one ([`prepared_seg`]; a B-spline otherwise), and the case's
/// `ThruSections` options run on those wires (KH-08's builder stubbed by OCCT).
///
/// # Errors
/// `InvalidInput { what: "strategy" }` for a non-loft op; the preprocessing error as
/// [`crate::robust::loft::LoftError::to_kernel_error`] (class `SectionPreprocess`); the
/// kernel's errors building the wires.
pub fn to_prepared(k: &dyn BrepKernel, p: Prepared) -> KResult<Prepared> {
    use crate::robust::loft::{LoftSpec, SectionInput};
    let KernelOp::ThruSections {
        wires,
        sections,
        opts,
    } = &p.op
    else {
        return Err(KernelError::InvalidInput {
            what: "strategy",
            reason: "prepared runs loft cases only".to_owned(),
            offending: Vec::new(),
        });
    };
    let mut inputs = Vec::with_capacity(sections.len());
    let mut originals: Vec<Vec<Original>> = Vec::with_capacity(sections.len());
    let mut used: Vec<usize> = Vec::new();
    let mut closed = false;
    for (n, s) in sections.iter().enumerate() {
        match s {
            LoftSection::Wire(i) => {
                if used.first() == Some(i) && n + 1 == sections.len() {
                    closed = true;
                    continue;
                }
                used.push(*i);
                let r = wires
                    .get(*i)
                    .ok_or_else(|| corpus_error("section index out of range"))?;
                let w = p
                    .inputs
                    .get(r.0 as usize)
                    .ok_or_else(|| corpus_error("input out of range"))?;
                inputs.push(SectionInput::Wire(w.clone()));
                originals.push(originals_of(w));
            }
            LoftSection::Point(pt) => {
                inputs.push(SectionInput::Point(*pt));
                originals.push(Vec::new());
            }
        }
    }
    let mut spec = LoftSpec::new(inputs);
    spec.closed = closed;
    spec.ruled = opts.ruled;
    spec.solid = opts.solid;
    // Merged tangent chains first (one lateral face per chain, G1 by construction). OCCT's
    // `ThruSections` fails (`NotDone`) on some stacks whose merged chains are rational
    // B-splines with C0 knots at the joints; then the unmerged preparation is used (KH-06 log).
    // This stands in for KH-08's engine fallback.
    let merged = prepared_op(k, &spec, &originals, opts, closed)?;
    let ctx = amg_jobs::JobCtx::detached();
    let (op, inputs) = if merged.0.run(k, &merged.1, &ctx).is_ok() {
        merged
    } else {
        spec.merge_tangent_edges = false;
        prepared_op(k, &spec, &originals, opts, closed).unwrap_or(merged)
    };
    Ok(Prepared {
        op,
        inputs,
        expect: p.expect,
        spine: p.spine,
        rails: p.rails,
    })
}

/// `prepare` on `spec`, then the `ThruSections` op on the prepared wires and those wires.
fn prepared_op(
    k: &dyn BrepKernel,
    spec: &crate::robust::loft::LoftSpec,
    originals: &[Vec<Original>],
    opts: &ThruSectionsOpts,
    closed: bool,
) -> KResult<(KernelOp, Vec<Shape>)> {
    use amg_nurbs::skin::Section as Prep;
    let (prepared, _) = crate::robust::loft::prepare(k, spec, &Tolerance::DEFAULT)
        .map_err(|e| e.to_kernel_error())?;
    let mut out_wires = Vec::new();
    let mut out_sections = Vec::with_capacity(prepared.len() + usize::from(closed));
    for (s, orig) in prepared.iter().zip(originals) {
        match s {
            Prep::Point(pt) => out_sections.push(LoftSection::Point(*pt)),
            Prep::Chain(chain) => {
                let segs: Vec<CurveSeg> = chain
                    .iter()
                    .zip(900u64..)
                    .map(|(c, tag)| prepared_seg(c, orig, Tag(tag)))
                    .collect();
                out_sections.push(LoftSection::Wire(out_wires.len()));
                out_wires.push(k.make_wire(&segs, &Tolerance::DEFAULT)?.shape);
            }
        }
    }
    if closed {
        out_sections.push(LoftSection::Wire(0));
    }
    #[allow(clippy::cast_possible_truncation, reason = "a handful of sections")]
    let refs = (0..out_wires.len()).map(|i| InputRef(i as u32)).collect();
    Ok((
        KernelOp::ThruSections {
            wires: refs,
            sections: out_sections,
            opts: opts.clone(),
        },
        out_wires,
    ))
}

/// An edge of an input section: its curve and, for B-splines, its exact NURBS.
type Original = (Curve3, Option<amg_nurbs::NurbsCurve3>);

fn originals_of(w: &Shape) -> Vec<Original> {
    w.edges()
        .filter_map(|e| {
            let (c, _, _) = w.curve(e)?;
            let n = match &c {
                Curve3::BSpline(_) => crate::nurbs_conv::edge_to_nurbs(w, e).ok(),
                _ => None,
            };
            Some((c, n))
        })
        .collect()
}

/// The parameter of `p` on `c` and the point of `c` there (`None` for curves without a closed
/// form here).
fn on_curve(c: &Original, p: Point3) -> Option<(f64, Point3)> {
    match &c.0 {
        Curve3::Line { origin, dir } => {
            let t = (p - *origin).dot(dir.get());
            Some((t, *origin + dir.get() * t))
        }
        Curve3::Circle { frame, radius } => {
            let d = p - frame.origin;
            let t = d.dot(frame.y.get()).atan2(d.dot(frame.x.get()));
            Some((
                t,
                frame.origin + (frame.x.get() * t.cos() + frame.y.get() * t.sin()) * *radius,
            ))
        }
        Curve3::Ellipse {
            frame,
            major_radius,
            minor_radius,
        } => {
            let d = p - frame.origin;
            let t =
                (d.dot(frame.y.get()) / minor_radius).atan2(d.dot(frame.x.get()) / major_radius);
            Some((
                t,
                frame.origin
                    + frame.x.get() * (major_radius * t.cos())
                    + frame.y.get() * (minor_radius * t.sin()),
            ))
        }
        Curve3::BSpline(_) => {
            let cp = c.1.as_ref()?.closest_point(p, &Tolerance::DEFAULT);
            Some((cp.t, cp.point))
        }
        Curve3::Other => None,
    }
}

/// The `prepared` strategy's edge for a prepared segment `c`: when `c` lies on the curve of one
/// input edge (a whole edge, a piece of one, or a merged run of edges on one line or circle),
/// that curve over the matching parameter range; otherwise `c` as a B-spline. OCCT's
/// `ThruSections` fails on some loft stacks whose circle and ellipse edges are given as their
/// (exact, rational) B-spline copies, while the analytic originals loft (KH-06 log), so the stub
/// keeps the input geometry wherever it can.
fn prepared_seg(c: &amg_nurbs::NurbsCurve3, originals: &[Original], tag: Tag) -> CurveSeg {
    let (a, b) = c.domain();
    let probes: Vec<Point3> = (0..=8)
        .map(|i| c.eval(a + (b - a) * f64::from(i) / 8.0))
        .collect();
    let close = 1e-7;
    for o in originals {
        let Some(params) = probes
            .iter()
            .map(|p| {
                on_curve(o, *p)
                    .filter(|(_, q)| q.distance(*p) <= close)
                    .map(|x| x.0)
            })
            .collect::<Option<Vec<f64>>>()
        else {
            continue;
        };
        let (ps, pq, pe) = (params[0], params[2], params[8]);
        let (t0, t1) = match o.0 {
            Curve3::Circle { .. } | Curve3::Ellipse { .. } => {
                let wrap = |x: f64| (x + PI).rem_euclid(TAU) - PI;
                let sign = wrap(pq - ps).signum();
                let mut span = (sign * (pe - ps)).rem_euclid(TAU);
                if span < 1e-9 {
                    span = TAU;
                }
                (ps, ps + sign * span)
            }
            _ => (ps, pe),
        };
        let seg = CurveSeg {
            curve: o.0.clone(),
            t0,
            t1,
            tag,
        };
        if let Ok(n) = crate::nurbs_conv::curve_seg_to_nurbs(&seg)
            && n.start().distance(probes[0]) <= close
            && n.end().distance(probes[8]) <= close
            && [0.25, 0.5, 0.75].iter().all(|f| {
                let (n0, n1) = n.domain();
                c.closest_point(n.eval(n0 + f * (n1 - n0)), &Tolerance::DEFAULT)
                    .distance
                    <= close
            })
        {
            return seg;
        }
    }
    CurveSeg {
        curve: Curve3::BSpline(c.into()),
        t0: a,
        t1: b,
        tag,
    }
}

/// The loft-specific checks of a result `s` of a loft case (sections and rails reproduced, G1
/// on `g1` cases), recorded in `rec` and added to its problems.
pub(crate) fn judge(k: &dyn BrepKernel, p: &Prepared, s: &Shape, rec: &mut CaseRecord) {
    let max_dev = |pts: &[Point3]| {
        pts.iter()
            .filter_map(|pt| k.closest_point(s, *pt).ok())
            .map(|d| d.distance)
            .fold(0.0, f64::max)
    };
    let mut samples = Vec::new();
    for w in section_wires(&p.op, &p.inputs) {
        samples.extend(edge_samples(k, w, 6));
    }
    if !samples.is_empty() {
        let dev = max_dev(&samples);
        rec.section_dev = Some(dev);
        if dev > SECTION_TOL {
            rec.problems.push(format!(
                "section deviation {dev:.3e} mm above {SECTION_TOL:e}"
            ));
        }
    }
    if !p.rails.is_empty() {
        let pts: Vec<Point3> = p
            .rails
            .iter()
            .flat_map(|r| edge_samples(k, r, 24))
            .collect();
        let dev = max_dev(&pts);
        rec.rail_dev = Some(dev);
        if dev > RAIL_TOL {
            rec.problems
                .push(format!("rail deviation {dev:.3e} mm above {RAIL_TOL:e}"));
        }
    }
    if rec.has_tag("g1") {
        let g1 = g1_max(k, s);
        rec.g1_max = Some(g1);
        if g1 > G1_TOL {
            rec.problems
                .push(format!("G1 break {g1:.3e} rad across a lateral edge"));
        }
    }
}

/// The largest normal angle across the smooth edges of `s` (edges below [`SHARP_ANGLE`]
/// everywhere), sampled at 7 interior points of each edge's curve, rad.
pub fn g1_max(k: &dyn BrepKernel, s: &Shape) -> f64 {
    let mut worst: f64 = 0.0;
    for e in s.edges() {
        let faces = s.edge_faces(e);
        let &[f0, f1] = faces else { continue };
        if f0 == f1 {
            continue;
        }
        // Interior points on the edge's curve (a polyline of a straight edge has no interior
        // points; chord midpoints of a curved one are off the edge).
        let pts: Vec<Point3> = match s.curve(e) {
            Some((c, t0, t1)) => (1..8)
                .filter_map(|i| c.point_at(t0 + (t1 - t0) * f64::from(i) / 8.0))
                .collect(),
            None => Vec::new(),
        };
        let pts = if pts.is_empty() {
            k.tessellate_edge(s, e, &SAMPLE_Q)
                .ok()
                .and_then(|p| p.get(1..p.len().saturating_sub(1)).map(<[Point3]>::to_vec))
                .unwrap_or_default()
        } else {
            pts
        };
        let mut edge_max: f64 = 0.0;
        for pt in &pts {
            let normal = |f| {
                k.project_point_on_face(s, f, *pt)
                    .and_then(|(uv, _)| k.eval_surface(s, f, uv))
                    .map(|sp| sp.normal.get())
            };
            if let (Ok(a), Ok(b)) = (normal(f0), normal(f1)) {
                edge_max = edge_max.max(a.dot(b).clamp(-1.0, 1.0).acos());
            }
        }
        if edge_max < SHARP_ANGLE {
            worst = worst.max(edge_max);
        }
    }
    worst
}

/// The hazards named by `tags`, in priority order.
pub fn hazards_of(tags: &[String]) -> Vec<Hazard> {
    Hazard::ALL
        .into_iter()
        .filter(|h| tags.iter().any(|t| t == h.name()))
        .collect()
}

fn is_sewing_problem(p: &str) -> bool {
    [
        "not a closed solid",
        "NotClosed",
        "FreeEdge",
        "InvalidMultiConnexity",
        "solids from",
        "no result shape",
        "NoCurveOnSurface",
    ]
    .iter()
    .any(|k| p.contains(k))
}

/// The stage a failing record's failure showed up in.
pub fn observed_stage(rec: &CaseRecord) -> Option<LoftStage> {
    match rec.verdict {
        Verdict::ValidOk => Some(LoftStage::Preprocessing),
        Verdict::ClassifiedErr | Verdict::UnclassifiedErr => {
            if matches!(
                rec.failure_class,
                Some(FailureClass::InvalidInput | FailureClass::SectionPreprocess)
            ) {
                Some(LoftStage::Preprocessing)
            } else {
                Some(LoftStage::Surface)
            }
        }
        Verdict::Crash | Verdict::Timeout => Some(LoftStage::Surface),
        Verdict::InvalidOk => {
            if rec.problems.iter().any(|p| is_sewing_problem(p)) {
                Some(LoftStage::Sewing)
            } else if rec
                .problems
                .iter()
                .all(|p| p.starts_with("section deviation") || p.starts_with("rail deviation"))
            {
                Some(LoftStage::Surface)
            } else {
                Some(LoftStage::Validity)
            }
        }
        Verdict::SetupError => None,
    }
}

/// Labels a loft record that did not pass (module docs): sets [`CaseRecord::loft_failure`] and
/// [`CaseRecord::loft_stage`]. Records of other corpora, passing records and setup errors are
/// left alone.
pub fn label_record(rec: &mut CaseRecord) {
    if rec.passed || !rec.id.starts_with("loft/") {
        return;
    }
    let Some(stage) = observed_stage(rec) else {
        return;
    };
    rec.loft_stage = Some(stage);
    // The prepared strategy (KH-06): only a preprocessing error is a preprocessing failure.
    let prepared_ok = rec.strategy == Strategy::Prepared
        && rec.failure_class != Some(FailureClass::SectionPreprocess);
    let hazards = if prepared_ok {
        Vec::new()
    } else {
        hazards_of(&rec.tags)
    };
    let g1_break = rec.problems.iter().any(|p| p.starts_with("G1 break"));
    let rails_only =
        !rec.problems.is_empty() && rec.problems.iter().all(|p| p.starts_with("rail deviation"));
    // A centerline case off its (Pappus) volume did not follow the centerline: the surface.
    let path_only = rec.has_tag("centerline")
        && !rec.problems.is_empty()
        && rec.problems.iter().all(|p| p.starts_with("volume "));
    let failure = if g1_break && rec.has_tag(Hazard::TangentChain.name()) {
        LoftFailure::TangentChain
    } else if rails_only || path_only {
        LoftFailure::Surface
    } else if let Some(h) = hazards.first() {
        h.failure()
    } else {
        match stage {
            LoftStage::Preprocessing => LoftFailure::Input,
            LoftStage::Surface => LoftFailure::Surface,
            LoftStage::Sewing => LoftFailure::Sewing,
            LoftStage::Validity => LoftFailure::Validity,
        }
    };
    rec.loft_failure = Some(failure);
}

/// A markdown table of the loft failure classes per strategy of `records`: `| class | stage |
/// <strategy>… |`.
pub fn taxonomy_markdown(records: &[CaseRecord]) -> String {
    let mut strategies: Vec<_> = records.iter().map(|r| r.strategy).collect();
    strategies.sort_unstable();
    strategies.dedup();
    let mut out = String::from("| class | stage |");
    for s in &strategies {
        out.push_str(&format!(" {} |", s.name()));
    }
    out.push_str("\n|---|---|");
    for _ in &strategies {
        out.push_str("---|");
    }
    for f in LoftFailure::ALL {
        let counts: Vec<usize> = strategies
            .iter()
            .map(|s| {
                records
                    .iter()
                    .filter(|r| r.strategy == *s && r.loft_failure == Some(f))
                    .count()
            })
            .collect();
        if counts.iter().all(|c| *c == 0) {
            continue;
        }
        out.push_str(&format!("\n| `{}` | {} |", f.name(), f.stage().name()));
        for c in counts {
            out.push_str(&format!(" {c} |"));
        }
    }
    out
}

/// Whether the record expects success but is not labelled although it failed (a gap in the
/// taxonomy; the corpus test asserts there is none).
pub fn unlabelled(rec: &CaseRecord) -> bool {
    rec.id.starts_with("loft/")
        && !rec.passed
        && rec.verdict != Verdict::SetupError
        && rec.loft_failure.is_none()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn areas_match_closed_forms() {
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
        let c = Profile::Circle { r: 2.0, arcs: 3 };
        assert!(close(c.area(), PI * 4.0));
        let e = Profile::Ellipse {
            a: 3.0,
            b: 2.0,
            arcs: 4,
        };
        assert!(close(e.area(), PI * 6.0));
        let rr = Profile::RoundedRect {
            w: 10.0,
            h: 6.0,
            r: 1.0,
        };
        assert!(close(rr.area(), 60.0 - (4.0 - PI)));
        let ng = Profile::Ngon {
            n: 6,
            r: 2.0,
            splits: 2,
        };
        assert!(close(ng.area(), 3.0 * 4.0 * (TAU / 6.0).sin()));
        let slot = Profile::Slot { len: 4.0, r: 1.0 };
        assert!(close(slot.area(), 8.0 + PI));
        let star = Profile::Star {
            n: 5,
            outer: 2.0,
            inner: 1.0,
        };
        assert!(close(star.area(), 5.0 * 2.0 * 1.0 * (PI / 5.0).sin()));
        let d = Profile::DShape { r: 2.0 };
        assert!(close(d.area(), 2.0 * PI));
        // A rounded n-gon: the n-gon minus n corner spandrels.
        let (n, r, f) = (4, 5.0, 1.0);
        let rn = Profile::RoundedNgon { n, r, fillet: f };
        let square = 2.0 * r * r;
        let alpha: f64 = FRAC_PI_2;
        let spandrel = f * f * (1.0 / (0.5 * alpha).tan() - 0.5 * (PI - alpha));
        assert!(close(rn.area(), square - 4.0 * spandrel), "{}", rn.area());
    }

    #[test]
    fn profiles_are_closed_chains() {
        let profiles = [
            Profile::Circle { r: 2.0, arcs: 3 },
            Profile::Ellipse {
                a: 3.0,
                b: 2.0,
                arcs: 3,
            },
            Profile::RoundedRect {
                w: 10.0,
                h: 6.0,
                r: 1.0,
            },
            Profile::RoundedNgon {
                n: 5,
                r: 5.0,
                fillet: 1.0,
            },
            Profile::Slot { len: 4.0, r: 1.0 },
            Profile::Blob {
                radii: vec![3.0, 4.0, 3.5, 5.0, 4.0],
            },
            Profile::Star {
                n: 5,
                outer: 2.0,
                inner: 1.0,
            },
        ];
        for p in &profiles {
            let segs = p.segs();
            for i in 0..segs.len() {
                let a = segs[i].end();
                let b = segs[(i + 1) % segs.len()].start();
                assert!(a.distance(b) < 1e-9, "{p:?}: gap {} at {i}", a.distance(b));
            }
            assert!(signed_area(&segs) > 0.0, "{p:?} is not counter-clockwise");
        }
        // Tangent joints where promised.
        let rn = Profile::RoundedNgon {
            n: 3,
            r: 5.0,
            fillet: 1.0,
        }
        .segs();
        for i in 0..rn.len() {
            let t0 = rn[i].eval(1.0).1.normalize();
            let t1 = rn[(i + 1) % rn.len()].eval(0.0).1.normalize();
            assert!(t0.distance(t1) < 1e-9, "joint {i}");
        }
    }

    #[test]
    fn centerline_frames_follow_the_path() {
        let c = Centerline {
            arcs: vec![
                PathArc {
                    radius: 50.0,
                    turn: 0.5,
                },
                PathArc {
                    radius: 40.0,
                    turn: -0.7,
                },
            ],
        };
        let len = c.length();
        assert!((len - (25.0 + 28.0)).abs() < 1e-12);
        let (p0, t0) = c.at(0.0);
        assert!(p0.length() < 1e-12 && t0.distance(Vec3::Z) < 1e-12);
        // The derivative of the position is the tangent.
        for s in [1.0, 20.0, 30.0, 50.0] {
            let (a, t) = c.at(s);
            let (b, _) = c.at(s + 1e-6);
            assert!(((b - a) / 1e-6).distance(t) < 1e-5, "s = {s}");
            let f = c.frame(s);
            assert!(f.normal.get().distance(t) < 1e-9);
        }
        // The arc segments chain.
        let segs = c.segs();
        let end0 = segs[0].end().unwrap();
        let start1 = segs[1].start().unwrap();
        assert!(end0.distance(start1) < 1e-9, "{end0:?} {start1:?}");
        assert!(segs[1].end().unwrap().distance(c.at(len).0) < 1e-9);
    }

    #[test]
    fn generators_are_deterministic_and_sane() {
        for seed in 0..120 {
            for g in LoftGenerator::ALL {
                let case = LoftGenCase { generator: g, seed };
                let part = case.part();
                assert_eq!(part, case.part(), "deterministic");
                assert!(part.sections.len() >= 2, "{}", case.id());
                for s in &part.sections {
                    if let Section::Wire(w) = s {
                        assert!(w.area() > 0.0, "{}", case.id());
                        let segs = w.curve_segs();
                        for i in 0..segs.len() {
                            let a = segs[i].end().unwrap();
                            let b = segs[(i + 1) % segs.len()].start().unwrap();
                            assert!(a.distance(b) < 1e-9, "{}: gap at {i}", case.id());
                        }
                    }
                }
                let e = case.expect();
                if let Some(v) = e.volume {
                    assert!(v > 0.0, "{}", case.id());
                }
                if let Some([lo, hi]) = e.volume_bounds {
                    assert!(0.0 <= lo && lo < hi, "{}: {lo} {hi}", case.id());
                }
                let tags = case.tags();
                assert!(tags.contains(&"loft".to_owned()) && tags.contains(&g.name().to_owned()));
                if g == LoftGenerator::LoftTranslated || g == LoftGenerator::LoftSimilarRuled {
                    assert!(e.volume.is_some());
                    assert!(part.hazards.is_empty(), "{}: {:?}", case.id(), part.hazards);
                }
                if g == LoftGenerator::LoftRails {
                    assert!(!part.rails.is_empty());
                }
            }
        }
    }

    #[test]
    fn generator_names_round_trip() {
        for g in LoftGenerator::ALL {
            assert_eq!(LoftGenerator::from_name(g.name()), Some(g));
            assert_eq!(
                serde_json::to_string(&g).unwrap(),
                format!("\"{}\"", g.name())
            );
        }
        assert_eq!(LoftGenerator::from_name("prism_vertical_edges"), None);
    }

    fn record(tags: &[&str], verdict: Verdict, problems: &[&str]) -> CaseRecord {
        let json = serde_json::json!({
            "id": "loft/synthetic/x-0000",
            "strategy": "raw",
            "tags": tags,
            "expect": "success",
            "outcome": "ok",
            "verdict": verdict,
            "passed": false,
            "problems": problems,
            "millis": 1.0,
        });
        serde_json::from_value(json).unwrap()
    }

    #[test]
    fn failing_records_are_labelled() {
        let mut r = record(
            &["loft", "start_vertex", "edge_count"],
            Verdict::InvalidOk,
            &["SelfIntersectingWire"],
        );
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::EdgeCount));
        assert_eq!(r.loft_stage, Some(LoftStage::Validity));
        let mut r = record(&["loft"], Verdict::InvalidOk, &["not a closed solid"]);
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::Sewing));
        let mut r = record(
            &["loft", "tangent_chain", "g1"],
            Verdict::InvalidOk,
            &["G1 break 1e-3 rad across a lateral edge"],
        );
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::TangentChain));
        let mut r = record(
            &["loft", "rails"],
            Verdict::InvalidOk,
            &["rail deviation 1 mm above 1e-3"],
        );
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::Surface));
        assert_eq!(r.loft_stage, Some(LoftStage::Surface));
        let mut r = record(&["loft"], Verdict::Crash, &[]);
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::Surface));
        let mut r = record(&["loft"], Verdict::InvalidOk, &["volume 1 outside [2, 3]"]);
        label_record(&mut r);
        assert_eq!(r.loft_failure, Some(LoftFailure::Validity));
        assert!(!unlabelled(&r));
        // Passing records and other corpora are left alone.
        let mut r = record(&["loft"], Verdict::ValidOk, &[]);
        r.passed = true;
        label_record(&mut r);
        assert_eq!(r.loft_failure, None);
        let mut r = record(&[], Verdict::Crash, &[]);
        r.id = "fillet/synthetic/x".to_owned();
        label_record(&mut r);
        assert_eq!(r.loft_failure, None);
        let md = taxonomy_markdown(&[{
            let mut r = record(&["loft", "orientation"], Verdict::Crash, &[]);
            label_record(&mut r);
            r
        }]);
        assert!(
            md.contains("`preprocessing:orientation` | preprocessing | 1 |"),
            "{md}"
        );
    }
}
