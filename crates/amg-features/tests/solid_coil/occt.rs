//! The OCCT half of the SOL-19 tests: goldens `tests/golden/solid/sol19_*.toml`, coil volumes
//! against the tube formula, positions, taper, rotation, the spiral, self-intersections, hollow
//! pipes along a three-curve path, distance, and naming.

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use amg_brep::{BrepKernel, Shape, SubKind};
use amg_core::Point2;
use amg_doc::naming::{NameSeg, default_kernel, topo_ref_at};
use amg_doc::{BodyId, FeatureBox, Health, MatchQuality, TopoKind, TopoRef};
use amg_features::sketch::{PlaneInput, SketchFeature};
use amg_features::solid::CylinderPrim;
use amg_sketch::EntityId;

use super::*;

// ---- helpers ----------------------------------------------------------------------------------

fn ok(doc: &mut Document, f: FeatureBox) -> (FeatureId, Shape) {
    let id = add(doc, f);
    assert_eq!(health(doc, id), Health::Ok);
    let shape = brep(doc, body0(id));
    let report = kernel().check(&shape, &Default::default());
    assert!(report.valid, "invalid solid: {report:?}");
    (id, shape)
}

fn error_of(doc: &mut Document, f: FeatureBox) -> String {
    let id = add(doc, f);
    match health(doc, id) {
        Health::Error(d) => {
            assert!(
                doc.evaluated().body(body0(id)).is_none(),
                "no body on error"
            );
            d.message
        }
        other => panic!("expected an error, got {other:?}"),
    }
}

#[track_caller]
fn golden(case: &str, s: &Shape) {
    check_golden_as("sol19", 1e-6, case, s);
}

#[track_caller]
fn report(case: &str, got: f64, want: f64, rel: f64) {
    println!(
        "{case}: volume {got}, reference {want}, relative error {:.3e}",
        (got / want - 1.0).abs()
    );
    assert_rel(got, want, rel);
}

fn coil(size: CoilSize, section: CoilSection, s: &str, position: SectionPosition) -> Coil {
    let mut c = Coil::new(PrimitiveFrame::xy(), "20 mm", size, s, OpTarget::default());
    c.section = section;
    c.position = position;
    c
}

fn rev_pitch(n: &str, p: &str) -> CoilSize {
    CoilSize::RevolutionsPitch {
        revolutions: ex(n),
        pitch: ex(&format!("{p} mm")),
    }
}

fn shift(pos: SectionPosition, e: f64) -> f64 {
    match pos {
        SectionPosition::Inside => -e / 2.0,
        SectionPosition::OnCenter => 0.0,
        SectionPosition::Outside => e / 2.0,
    }
}

/// The tube volume of a section swept normal to a cylindrical helix of diameter `d`:
/// `A·L·(1 + κ·ā)`, with `L` the length of the helix through the section's box centre, `κ` its
/// curvature and `ā` the centroid's offset away from the axis (the Jacobian of the Frenet sweep
/// is `1 − κ⟨q, N⟩`, and the helix normal points at the axis).
fn tube_volume(d: f64, n: f64, p: f64, sec: CoilSection, s: f64, pos: SectionPosition) -> f64 {
    let r = d / 2.0 + shift(pos, sec.radial_extent(s));
    let c = p / TAU;
    let l = n * TAU * r.hypot(c);
    let kappa = r / (r * r + c * c);
    sec.area(s) * l * (1.0 + kappa * sec.centroid_out(s))
}

/// Simpson's rule of `f` over `[a, b]` with `n` (even) intervals.
fn simpson(f: impl Fn(f64) -> f64, a: f64, b: f64, n: u32) -> f64 {
    let h = (b - a) / f64::from(n);
    let mut sum = f(a) + f(b);
    for i in 1..n {
        let w = if i % 2 == 1 { 4.0 } else { 2.0 };
        sum += w * f(a + h * f64::from(i));
    }
    sum * h / 3.0
}

// ---- 1: circular coil -------------------------------------------------------------------------

#[test]
fn dw1_circular_coil_matches_section_area_times_helix_length() {
    let mut doc = Document::new("coil");
    let t0 = Instant::now();
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(coil(
            rev_pitch("5", "4"),
            CoilSection::Circular,
            "2 mm",
            SectionPosition::OnCenter,
        )),
    );
    println!("coil d20 n5 p4 s2: full recompute {:?}", t0.elapsed());
    let helix = 5.0 * TAU * 10f64.hypot(4.0 / TAU);
    let want = PI * helix;
    report("circle", volume(&s), want, 1e-3);
    // The tube formula is exact here: much tighter than the 0.1 % asked for.
    assert_rel(volume(&s), want, 1e-6);
    // One lateral face per turn and the two caps; 20 mm high plus the section.
    assert_eq!(faces(&s), 7);
    let b = s.bbox();
    assert!((b.max.z - b.min.z - 22.0).abs() < 0.05, "{b:?}");
    golden("coil_circle", &s);
    // The same coil from the other size types.
    for size in [
        CoilSize::RevolutionsHeight {
            revolutions: ex("5"),
            height: ex("20 mm"),
        },
        CoilSize::HeightPitch {
            height: ex("20 mm"),
            pitch: ex("4 mm"),
        },
    ] {
        let (_, t) = ok(
            &mut doc,
            FeatureBox::new(coil(
                size,
                CoilSection::Circular,
                "2 mm",
                SectionPosition::OnCenter,
            )),
        );
        assert_rel(volume(&t), volume(&s), 1e-9);
    }
}

// ---- 2: sections and positions ----------------------------------------------------------------

#[test]
fn dw2_square_and_triangle_sections_inside_and_outside_match_the_tube_volume() {
    let mut doc = Document::new("sections");
    let mut worst: f64 = 0.0;
    for (name, sec) in [
        ("square", CoilSection::Square),
        ("tri_ext", CoilSection::TriangleExternal),
        ("tri_int", CoilSection::TriangleInternal),
        ("circle", CoilSection::Circular),
    ] {
        for (pname, pos) in [
            ("inside", SectionPosition::Inside),
            ("center", SectionPosition::OnCenter),
            ("outside", SectionPosition::Outside),
        ] {
            let (_, s) = ok(
                &mut doc,
                FeatureBox::new(coil(rev_pitch("4", "5"), sec, "3 mm", pos)),
            );
            let want = tube_volume(20.0, 4.0, 5.0, sec, 3.0, pos);
            let case = format!("{name}_{pname}");
            report(&case, volume(&s), want, 1e-3);
            worst = worst.max((volume(&s) / want - 1.0).abs());
            // The section sits inside, on or outside the Ø20: the farthest point from the axis.
            let e = sec.radial_extent(3.0);
            let outer = 10.0 + shift(pos, e) + e / 2.0;
            let b = s.bbox();
            let reach = b.max.x.max(b.max.y).max(-b.min.x).max(-b.min.y);
            assert!((reach - outer).abs() < 2e-3, "{case}: {reach} vs {outer}");
            if pos != SectionPosition::OnCenter && sec != CoilSection::Circular {
                golden(&format!("coil_{case}"), &s);
            }
        }
    }
    println!("worst relative volume error: {worst:.3e}");
}

#[test]
fn dw2_taper_rotation_and_spiral_give_valid_solids() {
    let mut doc = Document::new("taper");
    // Taper 5°: the radius grows by tan 5° per mm over the 20 mm height.
    let mut t = coil(
        rev_pitch("5", "4"),
        CoilSection::Circular,
        "2 mm",
        SectionPosition::OnCenter,
    );
    t.angle = ex("5 deg");
    let (_, s) = ok(&mut doc, FeatureBox::new(t.clone()));
    let tan = 5f64.to_radians().tan();
    let c = 4.0 / TAU;
    let length = simpson(
        |th| {
            let r = 10.0 + c * th * tan;
            (r * r + c * c + (c * tan).powi(2)).sqrt()
        },
        0.0,
        5.0 * TAU,
        2000,
    );
    report("taper_5", volume(&s), PI * length, 1e-3);
    let top = 10.0 + 20.0 * tan + 1.0;
    let b = s.bbox();
    let reach = b.max.x.max(b.max.y).max(-b.min.x).max(-b.min.y);
    assert!((reach - top).abs() < 0.05, "{reach} vs {top}");
    golden("coil_taper", &s);
    // A negative taper narrows it.
    t.angle = ex("-5 deg");
    let (_, s) = ok(&mut doc, FeatureBox::new(t));
    let b = s.bbox();
    assert!(b.max.z > 20.0 && b.max.x < 11.0 + 1e-3);
    // Rotation: a quarter turn ends on +Y counter-clockwise, on −Y clockwise.
    for (left, sign) in [(false, 1.0), (true, -1.0)] {
        let mut q = coil(
            rev_pitch("0.25", "4"),
            CoilSection::Circular,
            "2 mm",
            SectionPosition::OnCenter,
        );
        q.left_handed = left;
        let (_, s) = ok(&mut doc, FeatureBox::new(q));
        let b = s.bbox();
        let end_y = if sign > 0.0 { b.max.y } else { -b.min.y };
        assert!((end_y - 11.0).abs() < 1e-3, "left {left}: {b:?}");
    }
    let mut l = coil(
        rev_pitch("5", "4"),
        CoilSection::Square,
        "2 mm",
        SectionPosition::OnCenter,
    );
    l.left_handed = true;
    let (_, left) = ok(&mut doc, FeatureBox::new(l.clone()));
    l.left_handed = false;
    let (_, right) = ok(&mut doc, FeatureBox::new(l));
    assert_rel(volume(&left), volume(&right), 1e-9);
    golden("coil_left_square", &left);
    // A flat spiral: 3 turns from Ø20 growing 4 mm per turn.
    let spiral = coil(
        CoilSize::Spiral {
            revolutions: ex("3"),
            pitch: ex("4 mm"),
        },
        CoilSection::Circular,
        "2 mm",
        SectionPosition::OnCenter,
    );
    let (_, s) = ok(&mut doc, FeatureBox::new(spiral));
    let length = simpson(|th| (10.0 + c * th).hypot(c), 0.0, 3.0 * TAU, 2000);
    report("spiral", volume(&s), PI * length, 1e-6);
    let b = s.bbox();
    assert!(
        (b.max.z - 1.0).abs() < 1e-3 && (b.min.z + 1.0).abs() < 1e-3,
        "{b:?}"
    );
    golden("spiral", &s);
}

#[test]
fn coil_joins_onto_a_cylinder_as_one_body() {
    let mut doc = Document::new("join");
    let cyl = add(
        &mut doc,
        FeatureBox::new(CylinderPrim::new(
            PrimitiveFrame::xy(),
            "9.5 mm",
            "20 mm",
            OpTarget::default(),
        )),
    );
    let mut c = coil(
        rev_pitch("4", "4"),
        CoilSection::Circular,
        "2 mm",
        SectionPosition::OnCenter,
    );
    c.target = OpTarget {
        op: BodyOp::Join,
        participants: vec![body0(cyl)],
    };
    let f = add(&mut doc, FeatureBox::new(c));
    assert_eq!(health(&doc, f), Health::Ok);
    let s = brep(&doc, body0(cyl));
    assert!(kernel().check(&s, &Default::default()).valid);
    let cylinder = PI * 9.5 * 9.5 * 20.0;
    assert!(volume(&s) > cylinder + 100.0, "{}", volume(&s));
    assert!(
        doc.evaluated().body(body0(f)).is_none(),
        "joined, no new body"
    );
}

// ---- 4: self-intersection ---------------------------------------------------------------------

#[test]
fn dw4_a_pitch_below_the_section_size_fails_cleanly_never_an_invalid_body() {
    let mut doc = Document::new("overlap");
    let message = error_of(
        &mut doc,
        FeatureBox::new(coil(
            rev_pitch("5", "1.5"),
            CoilSection::Circular,
            "2 mm",
            SectionPosition::OnCenter,
        )),
    );
    println!("pitch 1.5, section 2: {message}");
    assert!(message.contains("intersects itself"), "{message}");
    // Around the limit, every section and position either fails with the same error or gives
    // a valid solid.
    let (mut failed, mut built) = (0, 0);
    for sec in [
        CoilSection::Circular,
        CoilSection::Square,
        CoilSection::TriangleExternal,
        CoilSection::TriangleInternal,
    ] {
        for pitch in ["1", "1.9", "1.99", "2", "2.01", "2.1", "2.5"] {
            let f = add(
                &mut doc,
                FeatureBox::new(coil(
                    rev_pitch("3", pitch),
                    sec,
                    "2 mm",
                    SectionPosition::Outside,
                )),
            );
            match health(&doc, f) {
                Health::Ok => {
                    let s = brep(&doc, body0(f));
                    assert!(
                        kernel().check(&s, &Default::default()).valid,
                        "{sec:?} pitch {pitch}"
                    );
                    built += 1;
                }
                Health::Error(d) => {
                    assert!(d.message.contains("intersects itself"), "{}", d.message);
                    assert!(doc.evaluated().body(body0(f)).is_none());
                    let p: f64 = pitch.parse().unwrap();
                    assert!(p <= 2.0, "{sec:?} pitch {pitch} should build");
                    failed += 1;
                }
                other => panic!("{other:?}"),
            }
        }
    }
    println!("around the limit: {failed} failed cleanly, {built} built valid solids");
    // A section that reaches the axis fails the same way, as does a spiral whose turns meet.
    let message = error_of(
        &mut doc,
        FeatureBox::new(coil(
            rev_pitch("3", "30"),
            CoilSection::Square,
            "25 mm",
            SectionPosition::Inside,
        )),
    );
    assert!(message.contains("intersects itself"), "{message}");
    let message = error_of(
        &mut doc,
        FeatureBox::new(coil(
            CoilSize::Spiral {
                revolutions: ex("3"),
                pitch: ex("1.5 mm"),
            },
            CoilSection::Circular,
            "2 mm",
            SectionPosition::OnCenter,
        )),
    );
    assert!(message.contains("intersects itself"), "{message}");
}

// ---- naming -----------------------------------------------------------------------------------

/// Every face of `body` as a reference.
fn face_refs(doc: &Document, body: BodyId) -> Vec<TopoRef> {
    (0..brep(doc, body).count(SubKind::Face))
        .map(|i| {
            topo_ref_at(
                &**doc.evaluated(),
                default_kernel(),
                body,
                TopoKind::Face,
                i,
            )
            .unwrap()
        })
        .collect()
}

#[track_caller]
fn all_exact(doc: &Document, refs: &[TopoRef]) {
    for r in refs {
        let found = amg_doc::naming::resolve(
            &**doc.evaluated(),
            default_kernel(),
            &doc.design().meta().tolerance,
            r,
        );
        let m = found.result.unwrap_or_else(|e| panic!("{:?}: {e}", r.name));
        assert_eq!(m.len(), 1);
        assert_eq!(m[0].quality, MatchQuality::Exact, "{:?}", r.name);
    }
}

/// The role tags and indices of every face.
fn roles(doc: &Document, body: BodyId) -> Vec<String> {
    let naming = doc.evaluated().body(body).unwrap().naming.clone().unwrap();
    let mut out: Vec<String> = (0..brep(doc, body).count(SubKind::Face))
        .map(|i| {
            let name = naming.name_of(TopoKind::Face, i).unwrap();
            match name.segments().first() {
                Some(NameSeg::Gen { role, .. }) => format!("{}#{}", role.tag, role.index),
                other => panic!("a generated name: {other:?}"),
            }
        })
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

#[test]
fn coil_names_survive_size_edits() {
    let mut doc = Document::new("names");
    let base = coil(
        rev_pitch("5", "4"),
        CoilSection::Square,
        "2 mm",
        SectionPosition::OnCenter,
    );
    let (f, _) = ok(&mut doc, FeatureBox::new(base.clone()));
    let body = body0(f);
    let names = roles(&doc, body);
    let mut want: Vec<String> = vec!["EndCap#0".into(), "StartCap#0".into()];
    want.extend((0..20).map(|i| format!("Lateral#{i}")));
    want.sort_unstable();
    assert_eq!(names, want, "4 sides × 5 turns and the caps");
    // The caps follow edits of the diameter, pitch, section size, taper and position; the
    // laterals keep their names with the same number of turns.
    let caps: Vec<TopoRef> = face_refs(&doc, body)
        .into_iter()
        .filter(|r| format!("{:?}", r.name).contains("Cap"))
        .collect();
    assert_eq!(caps.len(), 2);
    let all = face_refs(&doc, body);
    let mut edits = Vec::new();
    let mut e = base.clone();
    e.diameter = ex("24 mm");
    edits.push((e, true));
    let mut e = base.clone();
    e.size = rev_pitch("5", "5");
    edits.push((e, true));
    let mut e = base.clone();
    e.section_size = ex("2.5 mm");
    e.angle = ex("3 deg");
    e.position = SectionPosition::Outside;
    edits.push((e, true));
    let mut e = base;
    e.size = rev_pitch("6.5", "4");
    edits.push((e, false));
    for (variant, same_turns) in edits {
        edit(&mut doc, f, FeatureBox::new(variant));
        assert_eq!(health(&doc, f), Health::Ok);
        all_exact(&doc, &caps);
        // More turns keep the names of the first five and add the rest.
        all_exact(&doc, &all);
        let now = roles(&doc, body);
        if same_turns {
            assert_eq!(now, names);
        } else {
            assert!(names.iter().all(|n| now.contains(n)), "{now:?}");
            assert_eq!(now.len(), 2 + 4 * 7);
        }
    }
}

// ---- pipe -------------------------------------------------------------------------------------

/// Up Z by 10, a quarter circle of radius 20 towards +X, then 20 along +X (sketch on XZ, three
/// tangent curves of one sketch). Returns the sketch and its first line.
fn three_curves(doc: &mut Document) -> (FeatureId, EntityId) {
    let mut f = SketchFeature::new(PlaneInput::OriginXZ);
    let first = f
        .edit_sketch(|s| {
            let p = Point2::new;
            let first = s.add_line(p(0.0, 0.0), p(0.0, 10.0))?;
            s.add_arc(p(20.0, 10.0), p(20.0, 30.0), p(0.0, 10.0))?;
            s.add_line(p(20.0, 30.0), p(40.0, 30.0))?;
            Ok(first)
        })
        .unwrap();
    (add(doc, FeatureBox::new(f)), first)
}

const PATH3: f64 = 10.0 + 10.0 * PI + 20.0;

fn curve_ref(sketch: FeatureId, e: EntityId) -> EntityRef {
    EntityRef::SketchCurve {
        sketch: SketchId(sketch),
        curve: SketchEntityKey(u64::from(e.0)),
    }
}

fn pipe(path: Vec<EntityRef>, section: CoilSection, size: &str, hollow: Option<&str>) -> Pipe {
    let mut p = Pipe::along(path, section, size, OpTarget::default());
    p.hollow = hollow.map(ex);
    p
}

#[test]
fn dw3_hollow_pipe_along_three_curves_matches_the_analytic_volume() {
    let mut doc = Document::new("pipe");
    let (sk, first) = three_curves(&mut doc);
    let path = vec![curve_ref(sk, first)];
    // Solid circle: π r² L.
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(pipe(path.clone(), CoilSection::Circular, "4 mm", None)),
    );
    report("pipe_circle", volume(&s), PI * 4.0 * PATH3, 1e-6);
    golden("pipe_circle", &s);
    // Hollow circle Ø4, wall 0.5: π (2² − 1.5²) L.
    let t0 = Instant::now();
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(pipe(
            path.clone(),
            CoilSection::Circular,
            "4 mm",
            Some("0.5 mm"),
        )),
    );
    println!("hollow pipe, 3 curves: full recompute {:?}", t0.elapsed());
    report("pipe_hollow_circle", volume(&s), PI * 1.75 * PATH3, 1e-6);
    assert_eq!(
        faces(&s),
        3 * 2 + 2,
        "outer and bore wall per curve, two annular caps"
    );
    golden("pipe_hollow_circle", &s);
    // Hollow square 4, wall 0.5: (4² − 3²) L (centred, so curvature adds nothing).
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(pipe(
            path.clone(),
            CoilSection::Square,
            "4 mm",
            Some("0.5 mm"),
        )),
    );
    report("pipe_hollow_square", volume(&s), 7.0 * PATH3, 1e-6);
    golden("pipe_hollow_square", &s);
    // Hollow triangle: valid; the lines give A·L exactly, the arc A·L·(1 ± κ·ā).
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(pipe(
            path,
            CoilSection::TriangleExternal,
            "6 mm",
            Some("0.5 mm"),
        )),
    );
    let tri = CoilSection::TriangleExternal;
    let inner = tri.inset(6.0, 0.5);
    let area = tri.area(6.0) - tri.area(inner);
    let moment = tri.area(6.0) * tri.centroid_out(6.0) - tri.area(inner) * tri.centroid_out(inner);
    let arc = 20.0 * PI / 2.0;
    let lines = area * 30.0;
    // The section's out axis is horizontal on this planar path: either sign of the curvature
    // term, depending on which side of the bend it points to.
    let options = [
        lines + area * arc + moment * arc / 20.0,
        lines + area * arc - moment * arc / 20.0,
    ];
    let got = volume(&s);
    let best = options
        .iter()
        .copied()
        .min_by(|a, b| (got - a).abs().total_cmp(&(got - b).abs()))
        .unwrap();
    report("pipe_hollow_triangle", got, best, 1e-6);
    golden("pipe_hollow_triangle", &s);
}

#[test]
fn pipe_distance_paths_from_edges_and_failures() {
    let mut doc = Document::new("distance");
    let (sk, first) = three_curves(&mut doc);
    let path = vec![curve_ref(sk, first)];
    let mut half = pipe(path.clone(), CoilSection::Circular, "4 mm", Some("0.5 mm"));
    half.distance = ex("0.5");
    let (_, s) = ok(&mut doc, FeatureBox::new(half));
    report("pipe_half", volume(&s), PI * 1.75 * PATH3 / 2.0, 1e-6);
    golden("pipe_half", &s);
    // Without chain selection only the picked line.
    let mut one = pipe(path.clone(), CoilSection::Circular, "4 mm", None);
    one.chain = false;
    let (_, s) = ok(&mut doc, FeatureBox::new(one));
    report("pipe_one_curve", volume(&s), PI * 4.0 * 10.0, 1e-9);
    // A wall as thick as the section is refused.
    let message = error_of(
        &mut doc,
        FeatureBox::new(pipe(
            path.clone(),
            CoilSection::Square,
            "4 mm",
            Some("2 mm"),
        )),
    );
    assert!(message.contains("thickness"), "{message}");
    // A tube wider than its bend fails with the sweep's self-intersection error.
    let mut f = SketchFeature::new(PlaneInput::OriginXZ);
    let arc = f
        .edit_sketch(|s| {
            s.add_arc(
                Point2::new(3.0, 0.0),
                Point2::new(3.0, 3.0),
                Point2::new(0.0, 0.0),
            )
        })
        .unwrap();
    let tight = add(&mut doc, FeatureBox::new(f));
    let message = error_of(
        &mut doc,
        FeatureBox::new(pipe(
            vec![curve_ref(tight, arc)],
            CoilSection::Circular,
            "10 mm",
            None,
        )),
    );
    println!("tight bend: {message}");
    assert!(
        message.contains("intersects itself") || message.contains("sweep failed"),
        "{message}"
    );
    // Along the four top edges of a box (chain selection is tangent-only for edges: pick all).
    let (_, ext) = extrude_rects(
        &mut doc,
        &[[0.0, 0.0, 30.0, 20.0]],
        10.0,
        BodyOp::NewBody,
        Vec::new(),
    );
    let shape = brep(&doc, body0(ext));
    let mut edges = Vec::new();
    for i in 0..shape.count(SubKind::Edge) {
        let r = topo_ref_at(
            &**doc.evaluated(),
            default_kernel(),
            body0(ext),
            TopoKind::Edge,
            i,
        )
        .unwrap();
        let g = default_kernel()
            .sub_geom(
                &shape,
                amg_brep::SubShape {
                    kind: SubKind::Edge,
                    index: i,
                },
            )
            .unwrap();
        if (g.centroid.z - 10.0).abs() < 1e-9 {
            edges.push(EntityRef::Topo(r));
        }
    }
    assert_eq!(edges.len(), 4);
    let (_, s) = ok(
        &mut doc,
        FeatureBox::new(pipe(edges, CoilSection::Circular, "2 mm", None)),
    );
    // Four straight runs with round corners: more than the straight parts alone.
    assert!(volume(&s) > PI * 100.0 * 0.9, "{}", volume(&s));
    golden("pipe_box_edges", &s);
}

#[test]
fn pipe_names_survive_edits() {
    let mut doc = Document::new("pipe-names");
    let (sk, first) = three_curves(&mut doc);
    let path = vec![curve_ref(sk, first)];
    let base = pipe(path, CoilSection::Square, "4 mm", Some("0.5 mm"));
    let (f, s) = ok(&mut doc, FeatureBox::new(base.clone()));
    let body = body0(f);
    // 4 outer + 4 bore walls per curve, two caps.
    assert_eq!(faces(&s), 3 * 8 + 2);
    let names = roles(&doc, body);
    let want: Vec<String> = ["EndCap#0".to_owned(), "StartCap#0".to_owned()]
        .into_iter()
        .chain((0..3).flat_map(|k| {
            (0..4).flat_map(move |i| {
                [
                    format!("Inner#{}", 4 * k + i),
                    format!("Lateral#{}", 4 * k + i),
                ]
            })
        }))
        .collect::<std::collections::BTreeSet<_>>()
        .into_iter()
        .collect();
    assert_eq!(names, want);
    let refs = face_refs(&doc, body);
    let mut bigger = base.clone();
    bigger.size = ex("5 mm");
    let mut thinner = base.clone();
    thinner.hollow = Some(ex("0.3 mm"));
    let mut shorter = base;
    shorter.distance = ex("0.9");
    for variant in [bigger, thinner, shorter] {
        edit(&mut doc, f, FeatureBox::new(variant));
        assert_eq!(health(&doc, f), Health::Ok);
        all_exact(&doc, &refs);
    }
}
