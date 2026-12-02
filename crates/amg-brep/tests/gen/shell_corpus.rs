//! `gen_shell_corpus`: writes the handmade shell corpus (S20 KH-22) to
//! `tests/golden/kernel/shell/handmade/<name>/` (or the directory given as the first argument):
//! `case.toml` (schema 1), `op.json` (`KernelOp::Shell` on `InputRef(0)`) and `inputs/0.brep`.
//!
//! ```text
//! cargo run -p amg-brep --features occt --example gen_shell_corpus [-- <out-dir>]
//! ```
//!
//! The `shell_filleted` cases are shells of filleted parts (enclosures and housings): the fully
//! filleted `filleted_box.step` of the IO-20 finding, boxes with every edge rounded (r 1, 2,
//! 5 mm, walls thinner and thicker than the radius, inward and outward, open at the top, the
//! bottom, both or closed), a box with only its top edges rounded, a box with rounded vertical
//! edges and a puck with rounded rims. Two sharp boxes guard the direct path. Every case has an
//! exact volume: rounded boxes by Steiner's formula, the top-rounded box by the KH-02 top-loop
//! formula, the puck by Pappus. The `.brep` files are committed, so the harness does not need
//! this program; rerun it only to change the set.
#![allow(
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "command-line tool"
)]
#![allow(
    clippy::expect_used,
    reason = "a generator: a failing part build is a bug here"
)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::fs;
use std::path::{Path, PathBuf};

use amg_brep::capture::{InputRef, KernelOp};
use amg_brep::geom::GeomClass;
use amg_brep::robust::corpus::case::{CASE_SCHEMA, CaseToml, Expect, shell_corpus_dir};
use amg_brep::{
    BrepKernel, FaceId, FilletOpts, FilletSpec, ImportOpts, JobCtx, KernelConfig, OcctKernel,
    OffsetJoin, Plane, Shape, ShellOpts, SubKind, SubShape, Vec3,
};

/// The rounded boxes' size, mm.
const A: f64 = 30.0;
const B: f64 = 20.0;
const C: f64 = 15.0;

/// `filleted_box.step`: a 10 × 20 × 30 box with every edge rounded by 1 mm.
const STEP_DIMS: [f64; 4] = [10.0, 20.0, 30.0, 1.0];

/// Cross-section area of a radius-`r` fillet's spandrel at a right angle.
fn spandrel(r: f64) -> f64 {
    (1.0 - FRAC_PI_4) * r * r
}

/// Distance of the spandrel's centroid from either face.
fn spandrel_centroid(r: f64) -> f64 {
    r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI)
}

/// An `a × b × c` box with every edge rounded by `r` (Steiner's formula).
fn rounded_box(a: f64, b: f64, c: f64, r: f64) -> f64 {
    let (x, y, z) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
    x * y * z
        + 2.0 * r * (x * y + y * z + z * x)
        + PI * r * r * (x + y + z)
        + 4.0 / 3.0 * PI * r.powi(3)
}

/// An `a × b × c` box with its four top edges rounded by `r` (the KH-02 top-loop formula with
/// four right angles).
fn top_rounded_box(a: f64, b: f64, c: f64, r: f64) -> f64 {
    a * b * c - 2.0 * (a + b) * spandrel(r) + 4.0 * (5.0 / 3.0 - FRAC_PI_2) * r.powi(3)
}

/// An `a × b` rectangle with its corners rounded by `r`.
fn rounded_rect(a: f64, b: f64, r: f64) -> f64 {
    a * b - (4.0 - PI) * r * r
}

/// A cylinder of radius `big_r` and height `h` with both rims rounded by `r` (Pappus).
fn puck(big_r: f64, h: f64, r: f64) -> f64 {
    PI * big_r * big_r * h - 4.0 * PI * (big_r - spandrel_centroid(r)) * spandrel(r)
}

/// What a part is, for its shell's exact volume.
#[derive(Clone, Copy)]
enum Part {
    /// `a × b × c`, every edge rounded by `r`.
    Rounded([f64; 4]),
    /// The top edges rounded.
    TopRounded([f64; 4]),
    /// The vertical edges rounded.
    VerticalRounded([f64; 4]),
    /// Radius, height, rim radius.
    Puck([f64; 3]),
    /// A sharp box.
    Sharp([f64; 3]),
}

/// Which faces are removed.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Open {
    None,
    Top,
    Bottom,
    TopBottom,
}

impl Open {
    fn count(self) -> f64 {
        match self {
            Open::None => 0.0,
            Open::Top | Open::Bottom => 1.0,
            Open::TopBottom => 2.0,
        }
    }
}

impl Part {
    fn volume(self) -> f64 {
        match self {
            Part::Rounded([a, b, c, r]) => rounded_box(a, b, c, r),
            Part::TopRounded([a, b, c, r]) => top_rounded_box(a, b, c, r),
            Part::VerticalRounded([a, b, c, r]) => rounded_rect(a, b, r) * c,
            Part::Puck([big_r, h, r]) => puck(big_r, h, r),
            Part::Sharp([a, b, c]) => a * b * c,
        }
    }

    /// The exact volume of the part shelled `t` (negative inward) open at `open`: inward the
    /// part minus the offset core minus the opening sweeps (the core's image of each removed
    /// face swept `|t|` back to the face), outward the core minus the part minus the sweeps.
    #[allow(clippy::too_many_lines, reason = "one closed form per part kind")]
    fn shell_volume(self, t: f64, open: Open) -> f64 {
        let d = t.abs();
        let n = open.count();
        if t > 0.0 {
            let (core, opening) = match self {
                Part::Rounded([a, b, c, r]) => (
                    rounded_box(a + 2.0 * d, b + 2.0 * d, c + 2.0 * d, r + d),
                    (a - 2.0 * r) * (b - 2.0 * r),
                ),
                Part::Sharp([a, b, c]) => (
                    (a + 2.0 * d) * (b + 2.0 * d) * (c + 2.0 * d),
                    (a + 2.0 * d) * (b + 2.0 * d),
                ),
                _ => unreachable!("outward cases are rounded or sharp boxes"),
            };
            return core - self.volume() - n * opening * d;
        }
        let (core, opening) = match self {
            Part::Rounded([a, b, c, r]) => {
                let (x, y, z) = (a - 2.0 * d, b - 2.0 * d, c - 2.0 * d);
                if d < r {
                    (rounded_box(x, y, z, r - d), (a - 2.0 * r) * (b - 2.0 * r))
                } else {
                    (x * y * z, x * y)
                }
            }
            Part::TopRounded([a, b, c, r]) => {
                let (x, y, z) = (a - 2.0 * d, b - 2.0 * d, c - 2.0 * d);
                if d < r {
                    (
                        top_rounded_box(x, y, z, r - d),
                        (a - 2.0 * r) * (b - 2.0 * r),
                    )
                } else {
                    (x * y * z, x * y)
                }
            }
            Part::VerticalRounded([a, b, c, r]) => {
                let section = if d < r {
                    rounded_rect(a - 2.0 * d, b - 2.0 * d, r - d)
                } else {
                    (a - 2.0 * d) * (b - 2.0 * d)
                };
                (section * (c - 2.0 * d), section)
            }
            Part::Puck([big_r, h, r]) => {
                let (rr, hh) = (big_r - d, h - 2.0 * d);
                if d < r {
                    (puck(rr, hh, r - d), PI * (big_r - r).powi(2))
                } else {
                    (PI * rr * rr * hh, PI * rr * rr)
                }
            }
            Part::Sharp([a, b, c]) => {
                let (x, y, z) = (a - 2.0 * d, b - 2.0 * d, c - 2.0 * d);
                (x * y * z, x * y)
            }
        };
        self.volume() - core - n * opening * d
    }
}

/// One row of the rounded-box table: name, part, r, t, join, opening, tags.
type Row<'a> = (
    &'a str,
    &'a Shape,
    f64,
    f64,
    OffsetJoin,
    Open,
    &'a [&'static str],
);

struct Hand {
    name: String,
    description: String,
    tags: Vec<&'static str>,
    input: Shape,
    remove: Vec<FaceId>,
    opts: ShellOpts,
    expect: Expect,
    part: Part,
}

fn job() -> JobCtx {
    JobCtx::detached()
}

fn sharp(k: &dyn BrepKernel, a: f64, b: f64, c: f64) -> Shape {
    k.make_box(&Plane::XY, Vec3::new(a, b, c))
        .expect("box")
        .shape
}

/// `s` with the edges `pick` accepts (by their end points) rounded by `r`.
fn rounded(k: &dyn BrepKernel, s: &Shape, r: f64, pick: impl Fn(Vec3, Vec3) -> bool) -> Shape {
    let edges: Vec<_> = s
        .edges()
        .filter(|&e| {
            let [v0, v1] = s.edge_vertices(e);
            let (p, q) = (s.vertex_point(v0), s.vertex_point(v1));
            pick(Vec3::new(p.x, p.y, p.z), Vec3::new(q.x, q.y, q.z))
        })
        .map(|e| (e, FilletSpec::Constant(r)))
        .collect();
    k.fillet(s, &edges, &FilletOpts::default(), &job())
        .expect("fillet")
        .shape
}

fn cylinder_rims(k: &dyn BrepKernel, big_r: f64, h: f64, r: f64) -> Shape {
    let s = k
        .make_cylinder(&Plane::XY, big_r, h, std::f64::consts::TAU)
        .expect("cylinder")
        .shape;
    let edges: Vec<_> = s
        .edges()
        .filter(|&e| {
            k.sub_geom(
                &s,
                SubShape {
                    kind: SubKind::Edge,
                    index: e.0,
                },
            )
            .expect("edge geom")
            .class
                == GeomClass::Circle
        })
        .map(|e| (e, FilletSpec::Constant(r)))
        .collect();
    assert_eq!(edges.len(), 2, "two rims");
    k.fillet(&s, &edges, &FilletOpts::default(), &job())
        .expect("fillet")
        .shape
}

fn step_box(_k: &dyn BrepKernel) -> Shape {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/brep/step/filleted_box.step");
    let model = amg_brep::io::read_step(&path, &ImportOpts::default(), &job()).expect("step");
    model
        .nodes()
        .into_iter()
        .find_map(|n| n.shape.clone())
        .expect("a part")
}

/// The planar face whose centroid is highest (`top`) or lowest.
fn cap(k: &dyn BrepKernel, s: &Shape, top: bool) -> FaceId {
    let bb = s.bbox();
    let z = if top { bb.max.z } else { bb.min.z };
    let hits: Vec<FaceId> = s
        .faces()
        .filter(|&f| {
            let g = k
                .sub_geom(
                    s,
                    SubShape {
                        kind: SubKind::Face,
                        index: f.0,
                    },
                )
                .expect("face geom");
            g.class == GeomClass::Plane && (g.centroid.z - z).abs() < 1e-7
        })
        .collect();
    assert_eq!(hits.len(), 1, "one cap");
    hits[0]
}

fn opening(k: &dyn BrepKernel, s: &Shape, open: Open) -> Vec<FaceId> {
    match open {
        Open::None => Vec::new(),
        Open::Top => vec![cap(k, s, true)],
        Open::Bottom => vec![cap(k, s, false)],
        Open::TopBottom => vec![cap(k, s, true), cap(k, s, false)],
    }
}

fn mm(v: f64) -> String {
    format!("{v}").replace('.', "p")
}

#[allow(clippy::too_many_arguments, reason = "one row of the case table")]
fn case(
    k: &dyn BrepKernel,
    name: String,
    description: String,
    tags: &[&'static str],
    input: &Shape,
    part: Part,
    t: f64,
    join: OffsetJoin,
    open: Open,
) -> Hand {
    let mut expect = Expect::success();
    expect.volume = Some(part.shell_volume(t, open));
    expect.volume_rel_tol = Some(1e-6);
    Hand {
        name,
        description,
        tags: tags.to_vec(),
        input: input.clone(),
        remove: opening(k, input, open),
        opts: ShellOpts {
            thickness: t,
            join,
            per_face: Vec::new(),
            tol: 0.0,
        },
        expect,
        part,
    }
}

#[allow(clippy::too_many_lines, reason = "the case table")]
fn cases(k: &dyn BrepKernel) -> Vec<Hand> {
    let x = OffsetJoin::Intersection;
    let mut out = Vec::new();

    // filleted_box.step (IO-20 finding): r 1 mm, top removed.
    let step = step_box(k);
    let [sa, sb, sc, sr] = STEP_DIMS;
    for (t, tags) in [
        (
            1.0,
            &[
                "shell_filleted",
                "step",
                "collapse",
                "tangent_opening",
                "inward",
                "smoke",
            ][..],
        ),
        (
            0.5,
            &["shell_filleted", "step", "tangent_opening", "inward"][..],
        ),
        (
            2.0,
            &[
                "shell_filleted",
                "step",
                "collapse",
                "tangent_opening",
                "inward",
            ][..],
        ),
    ] {
        out.push(case(
            k,
            format!("step-filleted-box-t{}", mm(t)),
            format!("filleted_box.step (10 × 20 × 30, every edge r 1), top removed, {t} mm inward"),
            tags,
            &step,
            Part::Rounded([sa, sb, sc, sr]),
            -t,
            x,
            Open::Top,
        ));
    }

    // Boxes with every edge rounded, top removed, inward.
    for (r, t) in [
        (1.0, 1.0),
        (2.0, 1.0),
        (5.0, 1.0),
        (1.0, 2.0),
        (2.0, 3.0),
        (5.0, 6.0),
    ] {
        let s = rounded(k, &sharp(k, A, B, C), r, |_, _| true);
        let mut tags = vec!["shell_filleted", "tangent_opening", "inward"];
        if t >= r {
            tags.push("collapse");
        }
        if (r, t) == (1.0, 1.0) || (r, t) == (2.0, 1.0) {
            tags.push("smoke");
        }
        out.push(case(
            k,
            format!("rbox-r{}-t{}", mm(r), mm(t)),
            format!("30 × 20 × 15 box, every edge r {r}, top removed, {t} mm inward"),
            &tags,
            &s,
            Part::Rounded([A, B, C, r]),
            -t,
            x,
            Open::Top,
        ));
    }
    let r2 = rounded(k, &sharp(k, A, B, C), 2.0, |_, _| true);
    let r1 = rounded(k, &sharp(k, A, B, C), 1.0, |_, _| true);
    let more: [Row<'_>; 9] = [
        (
            "rbox-r2-t1-bottom",
            &r2,
            2.0,
            -1.0,
            x,
            Open::Bottom,
            &["tangent_opening", "inward"],
        ),
        (
            "rbox-r2-t1-tube",
            &r2,
            2.0,
            -1.0,
            x,
            Open::TopBottom,
            &["tangent_opening", "inward"],
        ),
        (
            "rbox-r2-t3-tube",
            &r2,
            2.0,
            -3.0,
            x,
            Open::TopBottom,
            &["tangent_opening", "collapse", "inward"],
        ),
        (
            "rbox-r2-t1-hollow",
            &r2,
            2.0,
            -1.0,
            x,
            Open::None,
            &["hollow", "inward"],
        ),
        (
            "rbox-r1-t2-hollow",
            &r1,
            1.0,
            -2.0,
            x,
            Open::None,
            &["hollow", "collapse", "inward"],
        ),
        (
            "rbox-r2-t1-arc",
            &r2,
            2.0,
            -1.0,
            OffsetJoin::Arc,
            Open::Top,
            &["tangent_opening", "inward", "arc"],
        ),
        (
            "rbox-r2-out-t1",
            &r2,
            2.0,
            1.0,
            x,
            Open::Top,
            &["tangent_opening", "outward", "smoke"],
        ),
        (
            "rbox-r1-out-t3",
            &r1,
            1.0,
            3.0,
            x,
            Open::Top,
            &["tangent_opening", "outward"],
        ),
        (
            "rbox-r2-out-t1-hollow",
            &r2,
            2.0,
            1.0,
            x,
            Open::None,
            &["hollow", "outward"],
        ),
    ];
    for (name, s, r, t, join, open, extra) in more {
        let mut tags = vec!["shell_filleted"];
        tags.extend_from_slice(extra);
        let side = if t < 0.0 { "inward" } else { "outward" };
        let what = match open {
            Open::None => "closed (hollow)",
            Open::Top => "top removed",
            Open::Bottom => "bottom removed",
            Open::TopBottom => "top and bottom removed",
        };
        out.push(case(
            k,
            name.to_owned(),
            format!(
                "30 × 20 × 15 box, every edge r {r}, {what}, {} mm {side}, {join:?} join",
                t.abs()
            ),
            &tags,
            s,
            Part::Rounded([A, B, C, r]),
            t,
            join,
            open,
        ));
    }

    // Only the top edges rounded (the opening is tangent to them; the vertical edges are sharp).
    let top_rounded = rounded(k, &sharp(k, A, B, C), 2.0, |p, q| {
        (p.z - C).abs() < 1e-9 && (q.z - C).abs() < 1e-9
    });
    for t in [1.0, 3.0] {
        let mut tags = vec!["shell_filleted", "tangent_opening", "inward"];
        if t >= 2.0 {
            tags.push("collapse");
        }
        out.push(case(
            k,
            format!("toprim-r2-t{}", mm(t)),
            format!("30 × 20 × 15 box, top edges r 2, top removed, {t} mm inward"),
            &tags,
            &top_rounded,
            Part::TopRounded([A, B, C, 2.0]),
            -t,
            x,
            Open::Top,
        ));
    }

    // Only the vertical edges rounded (OCCT's own shell for the thin wall).
    let vertical = rounded(k, &sharp(k, A, B, C), 3.0, |p, q| {
        (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9
    });
    for t in [1.0, 4.0] {
        let mut tags = vec!["shell_filleted", "inward"];
        if t >= 3.0 {
            tags.push("collapse");
        }
        out.push(case(
            k,
            format!("vbox-r3-t{}", mm(t)),
            format!("30 × 20 × 15 box, vertical edges r 3, top removed, {t} mm inward"),
            &tags,
            &vertical,
            Part::VerticalRounded([A, B, C, 3.0]),
            -t,
            x,
            Open::Top,
        ));
    }

    // A puck with both rims rounded (torus blends).
    let disc = cylinder_rims(k, 10.0, 20.0, 2.0);
    for t in [1.0, 3.0] {
        let mut tags = vec!["shell_filleted", "tangent_opening", "inward"];
        if t >= 2.0 {
            tags.push("collapse");
        }
        out.push(case(
            k,
            format!("puck-r2-t{}", mm(t)),
            format!("cylinder R 10, H 20, both rims r 2, top removed, {t} mm inward"),
            &tags,
            &disc,
            Part::Puck([10.0, 20.0, 2.0]),
            -t,
            x,
            Open::Top,
        ));
    }

    // Sharp boxes: the direct shell must stay the one accepted.
    let plain = sharp(k, A, B, C);
    out.push(case(
        k,
        "sharp-box-t1".to_owned(),
        "30 × 20 × 15 sharp box, top removed, 1 mm inward".to_owned(),
        &["sharp", "inward", "smoke"],
        &plain,
        Part::Sharp([A, B, C]),
        -1.0,
        x,
        Open::Top,
    ));
    out.push(case(
        k,
        "sharp-box-out-t1".to_owned(),
        "30 × 20 × 15 sharp box, top removed, 1 mm outward".to_owned(),
        &["sharp", "outward"],
        &plain,
        Part::Sharp([A, B, C]),
        1.0,
        x,
        Open::Top,
    ));
    out
}

fn write_case(dir: &Path, h: &Hand) {
    let case = dir.join(&h.name);
    let inputs = case.join("inputs");
    fs::create_dir_all(&inputs).expect("case dir");
    let mut file = fs::File::create(inputs.join("0.brep")).expect("brep file");
    h.input.write_text(&mut file).expect("brep");
    let op = KernelOp::Shell {
        shape: InputRef(0),
        remove: h.remove.clone(),
        opts: h.opts.clone(),
    };
    fs::write(
        case.join("op.json"),
        serde_json::to_string_pretty(&op).expect("op json") + "\n",
    )
    .expect("op.json");
    let mut tags = vec!["handmade".to_owned(), "shell".to_owned()];
    tags.extend(h.tags.iter().map(|t| (*t).to_owned()));
    let toml = CaseToml {
        schema: CASE_SCHEMA,
        id: format!("shell/handmade/{}", h.name),
        op: "op.json".to_owned(),
        source: "handmade".to_owned(),
        licence: "LicenseRef-Amalgam-Personal".to_owned(),
        tags,
        description: Some(h.description.clone()),
        recorded_class: None,
        kernel_version: None,
        expect: h.expect.clone(),
    };
    fs::write(
        case.join("case.toml"),
        format!(
            "# Written by `cargo run -p amg-brep --features occt --example gen_shell_corpus`.\n{}",
            toml::to_string(&toml).expect("case toml")
        ),
    )
    .expect("case.toml");
}

fn main() {
    let dir = std::env::args()
        .nth(1)
        .map_or_else(|| shell_corpus_dir().join("handmade"), PathBuf::from);
    let k = OcctKernel::new(KernelConfig::default());
    let cases = cases(&k);
    let mut names: Vec<&str> = cases.iter().map(|c| c.name.as_str()).collect();
    names.sort_unstable();
    names.dedup();
    assert_eq!(names.len(), cases.len(), "case names must be unique");
    for h in &cases {
        // The part's own volume must match its closed form (guards the oracle).
        let v = h.input.volume().expect("volume");
        let want = h.part.volume();
        assert!(
            (v - want).abs() <= 1e-6 * want,
            "{}: part volume {v} vs closed form {want}",
            h.name
        );
        write_case(&dir, h);
    }
    let filleted = cases
        .iter()
        .filter(|c| c.tags.contains(&"shell_filleted"))
        .count();
    eprintln!(
        "wrote {} handmade shell cases ({filleted} shell_filleted) to {}",
        cases.len(),
        dir.display()
    );
}
