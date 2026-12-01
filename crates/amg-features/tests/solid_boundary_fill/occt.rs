//! The OCCT half of the SOL-14 tests: goldens `tests/golden/solid/sol14_*.toml`, the Steinmetz
//! tricylinder, cell selection through edits, gone cells, body operations and remove tools.
//!
//! - Three cylinders r 10, 60 long, along X, Y and Z through (30, 30, 30): 19 cells (the
//!   common tricylinder, 12 lobes where exactly two cylinders overlap, 6 arms).
//! - A 20 mm cube at the origin and a construction plane z = 10 (offset from XY): 2 cells.

use std::f64::consts::PI;

use amg_brep::{BoolOp, BoolOpts, BrepKernel, CheckOpts};
use amg_core::Point3;
use amg_doc::naming::{GeomSource, KernelGeom, default_kernel, topo_ref_at};
use amg_doc::{
    ComputeMode, ConstructionId, Expr, ExprSrc, Health, MatchQuality, RecomputeCtx, TopoKind,
    TopoRef,
};
use amg_features::construct::{ConstructPlane, PlaneDef};
use amg_features::solid::boundary_fill::{Cell, cells};
use amg_features::solid::{BoxPrim, CellRef, CylinderPrim, Fillet, PrimitiveFrame};
use amg_jobs::JobCtx;

use super::*;

const REL: f64 = 1e-9;
const R: f64 = 10.0;
const CENTER: [f64; 3] = [30.0, 30.0, 30.0];

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

#[track_caller]
fn ok(doc: &Document, f: FeatureId) {
    assert_eq!(health(doc, f), Health::Ok, "feature {f:?}");
}

#[track_caller]
fn error_of(doc: &Document, f: FeatureId) -> String {
    match health(doc, f) {
        Health::Error(d) => d.message,
        h => panic!("expected an error, got {h:?}"),
    }
}

#[track_caller]
fn valid_solid(doc: &Document, b: BodyId) -> amg_brep::Shape {
    let s = brep(doc, b);
    assert!(kernel().check(&s, &CheckOpts::default()).valid, "valid");
    s
}

/// A cylinder of radius `r` and length 60 along the normal of `plane`, its axis through
/// (30, 30) of the plane's (u, v) — X, Y and Z cylinders all pass through (30, 30, 30).
fn cylinder(plane: OriginEntity, r: f64) -> CylinderPrim {
    // XZ's normal is −Y: a negative height runs along +Y.
    let h = if plane == OriginEntity::XZPlane {
        "-60 mm"
    } else {
        "60 mm"
    };
    let mut frame = PrimitiveFrame::on(RefInput::Origin(plane));
    frame.u = ex("30 mm");
    frame.v = ex("30 mm");
    CylinderPrim::new(frame, &format!("{r} mm"), h, OpTarget::default())
}

/// The X, Y and Z cylinders as features.
fn three_cylinders(doc: &mut Document) -> [FeatureId; 3] {
    [
        OriginEntity::YZPlane,
        OriginEntity::XZPlane,
        OriginEntity::XYPlane,
    ]
    .map(|p| add(doc, FeatureBox::new(cylinder(p, R))))
}

fn body_tools(fs: &[FeatureId]) -> Vec<RefInput> {
    fs.iter()
        .map(|f| RefInput::Ref(EntityRef::Body(body0(*f))))
        .collect()
}

/// The cells of `tools` in the document's current state.
fn cells_of(doc: &Document, tools: &[RefInput]) -> Vec<Cell> {
    let ctx = RecomputeCtx::new(
        doc.design(),
        doc.evaluated(),
        FeatureId(u64::MAX),
        doc.design().root(),
        ComputeMode::Full,
    );
    cells::enumerate(&ctx, tools).unwrap()
}

/// The cell whose centroid is nearest to `p`.
fn cell_at(cells: &[Cell], p: [f64; 3]) -> &Cell {
    let p = Point3::from_array(p);
    cells
        .iter()
        .min_by(|a, b| {
            (a.fingerprint.centroid - p)
                .length()
                .total_cmp(&(b.fingerprint.centroid - p).length())
        })
        .unwrap()
}

fn fill_body(f: FeatureId) -> BodyId {
    body0(f)
}

/// The analytic Steinmetz tricylinder volume, 8 (2 − √2) r³.
fn tricylinder(r: f64) -> f64 {
    8.0 * (2.0 - 2f64.sqrt()) * r.powi(3)
}

// ---- Done-when 1 ------------------------------------------------------------------------------

#[test]
fn dw1_three_cylinders_give_19_cells_and_the_common_cell_is_the_steinmetz_solid() {
    let mut doc = Document::new("sol14");
    let cyl = three_cylinders(&mut doc);
    let tools = body_tools(&cyl);
    let t0 = std::time::Instant::now();
    let cells = cells_of(&doc, &tools);
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    // 1 common + 3 pairs × 4 lobes + 3 cylinders × 2 arms.
    assert_eq!(
        cells.len(),
        19,
        "{:#?}",
        cells.iter().map(|c| &c.fingerprint).collect::<Vec<_>>()
    );
    eprintln!("SOL-14 dw1: 19 cells enumerated in {ms:.1} ms");
    for c in &cells {
        assert_eq!(
            c.tools,
            vec![0, 1, 2],
            "every cell touches all three cylinders"
        );
        assert!(kernel().check(&c.shape, &CheckOpts::default()).valid);
    }
    // The union of all cells is the union of the cylinders.
    let k = kernel();
    let shapes: Vec<amg_brep::Shape> = cyl.iter().map(|f| brep(&doc, body0(*f))).collect();
    let union = k
        .boolean(
            BoolOp::Fuse,
            &shapes[..1],
            &shapes[1..],
            &BoolOpts::default(),
            &JobCtx::detached(),
        )
        .unwrap();
    let sum: f64 = cells.iter().map(|c| c.fingerprint.measure).sum();
    assert_rel(sum, volume(&union.shape), 1e-9);

    let common = cell_at(&cells, CENTER);
    let want = tricylinder(R);
    let rel = (common.fingerprint.measure - want).abs() / want;
    eprintln!(
        "SOL-14 dw1: common cell {:.9} mm³, analytic {want:.9}, rel {rel:.2e}",
        common.fingerprint.measure
    );
    assert!(rel <= 1e-6, "rel {rel}");

    // Fill it as a new body.
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            tools.clone(),
            vec![common.cell_ref()],
            OpTarget::default(),
        )),
    );
    ok(&doc, fill);
    let s = valid_solid(&doc, fill_body(fill));
    let got = volume(&s);
    let rel = (got - want).abs() / want;
    eprintln!("SOL-14 dw1: filled tricylinder {got:.9} mm³, rel {rel:.2e}");
    assert!(rel <= 1e-6, "rel {rel}");
    check_golden_as("sol14", 1e-6, "tricylinder", &s);
    for f in cyl {
        assert!(doc.evaluated().body(body0(f)).is_some(), "tools kept");
    }
}

#[test]
fn dw1_filling_every_cell_and_removing_the_tools_leaves_the_union() {
    let mut doc = Document::new("sol14");
    let cyl = three_cylinders(&mut doc);
    let tools = body_tools(&cyl);
    let cells = cells_of(&doc, &tools);
    let want: f64 = cells.iter().map(|c| c.fingerprint.measure).sum();
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill {
            remove_tools: true,
            ..BoundaryFill::new(
                tools,
                cells.iter().map(Cell::cell_ref).collect(),
                OpTarget::default(),
            )
        }),
    );
    ok(&doc, fill);
    let s = valid_solid(&doc, fill_body(fill));
    assert_eq!(s.solids().len(), 1, "adjacent cells fuse into one solid");
    assert_rel(volume(&s), want, 1e-9);
    check_golden_as("sol14", 1e-6, "three_cylinders_union", &s);
    for f in cyl {
        assert!(
            doc.evaluated().body(body0(f)).is_none(),
            "tool body {f:?} removed"
        );
    }
    assert_eq!(doc.evaluated().bodies().count(), 1);
}

// ---- Done-when 2 ------------------------------------------------------------------------------

#[test]
fn dw2_a_cell_selection_survives_a_ten_percent_tool_edit() {
    let mut doc = Document::new("sol14");
    let cyl = three_cylinders(&mut doc);
    let tools = body_tools(&cyl);
    let stored = cell_at(&cells_of(&doc, &tools), CENTER).cell_ref();
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            tools.clone(),
            vec![stored.clone()],
            OpTarget::default(),
        )),
    );
    ok(&doc, fill);
    let before = volume(&brep(&doc, fill_body(fill)));
    // Every cylinder radius +10 % (10 → 11 mm).
    for (f, p) in cyl.iter().zip([
        OriginEntity::YZPlane,
        OriginEntity::XZPlane,
        OriginEntity::XYPlane,
    ]) {
        edit(&mut doc, *f, FeatureBox::new(cylinder(p, 11.0)));
    }
    ok(&doc, fill);
    let now = cells_of(&doc, &tools);
    assert_eq!(now.len(), 19);
    let current: Vec<CellRef> = now.iter().map(Cell::cell_ref).collect();
    let m = cells::match_cell(&stored, &current, &amg_core::Tolerance::default()).unwrap();
    eprintln!(
        "SOL-14 dw2: radius 10 → 11: matched cell {} at d = {:.4} (FAR 1.0), ratio {:.4} (QUIET 0.25)",
        m.cell + 1,
        m.distance,
        m.ratio
    );
    assert!(m.distance < 1.0 && m.ratio <= 0.25);
    let s = valid_solid(&doc, fill_body(fill));
    let got = volume(&s);
    let want = tricylinder(11.0);
    let rel = (got - want).abs() / want;
    eprintln!("SOL-14 dw2: refilled {got:.6} mm³ (was {before:.6}), analytic r 11 rel {rel:.2e}");
    assert!(rel <= 1e-6);
    let c = kernel().mass_props(&s).unwrap().centroid;
    assert!((c - Point3::from_array(CENTER)).length() < 1e-6);
}

/// A small box inside a big one; the small box's cell is picked and the small box moved.
#[test]
fn dw2_a_far_move_warns_above_the_naming_threshold() {
    let mut doc = Document::new("sol14");
    let big = add(
        &mut doc,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["100 mm", "100 mm", "100 mm"],
            OpTarget::default(),
        )),
    );
    let plane = add(
        &mut doc,
        FeatureBox::new(ConstructPlane {
            def: PlaneDef::Offset {
                base: RefInput::Origin(OriginEntity::XYPlane),
                distance: ex("50 mm"),
            },
        }),
    );
    let small_at = |u: f64| {
        let mut frame = PrimitiveFrame::on(RefInput::Ref(EntityRef::Construction(ConstructionId(
            plane,
        ))));
        frame.u = ex(&format!("{u} mm"));
        frame.v = ex("10 mm");
        BoxPrim::new(frame, ["10 mm", "10 mm", "10 mm"], OpTarget::default())
    };
    let small = add(&mut doc, FeatureBox::new(small_at(10.0)));
    let tools = body_tools(&[big, small]);
    let cells = cells_of(&doc, &tools);
    assert_eq!(cells.len(), 2);
    let inner = cell_at(&cells, [15.0, 15.0, 55.0]);
    assert_eq!(inner.tools, vec![1]);
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            tools,
            vec![inner.cell_ref()],
            OpTarget::default(),
        )),
    );
    ok(&doc, fill);
    // 5 mm (d ≈ 0.29): quiet.
    edit(&mut doc, small, FeatureBox::new(small_at(15.0)));
    ok(&doc, fill);
    // 30 mm (d ≈ 1.73 > FAR): the same cell (the only one bounded by the small box alone),
    // with a warning.
    edit(&mut doc, small, FeatureBox::new(small_at(40.0)));
    match health(&doc, fill) {
        Health::Warning(w) => {
            assert!(w[0].message.contains("loosely"), "{w:?}");
            eprintln!("SOL-14 dw2: {}", w[0].message);
        }
        h => panic!("expected a warning, got {h:?}"),
    }
    let s = valid_solid(&doc, fill_body(fill));
    assert_rel(volume(&s), 1000.0, REL);
    let c = kernel().mass_props(&s).unwrap().centroid;
    assert!((c - Point3::new(45.0, 15.0, 55.0)).length() < 1e-9);
}

// ---- Done-when 3 ------------------------------------------------------------------------------

/// The 20 mm cube and the plane z = `z` (offset from XY): returns the cube, the plane feature.
fn cube_and_plane(doc: &mut Document, z: f64) -> (FeatureId, FeatureId) {
    let cube = add(
        doc,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["20 mm", "20 mm", "20 mm"],
            OpTarget::default(),
        )),
    );
    let plane = add(doc, FeatureBox::new(offset_plane(z)));
    (cube, plane)
}

fn offset_plane(z: f64) -> ConstructPlane {
    ConstructPlane {
        def: PlaneDef::Offset {
            base: RefInput::Origin(OriginEntity::XYPlane),
            distance: ex(&format!("{z} mm")),
        },
    }
}

fn cube_tools(cube: FeatureId, plane: FeatureId) -> Vec<RefInput> {
    vec![
        RefInput::Ref(EntityRef::Body(body0(cube))),
        RefInput::Ref(EntityRef::Construction(ConstructionId(plane))),
    ]
}

#[test]
fn dw3_a_cell_that_no_longer_exists_is_a_clear_error() {
    let mut doc = Document::new("sol14");
    let (cube, plane) = cube_and_plane(&mut doc, 10.0);
    let tools = cube_tools(cube, plane);
    let cells = cells_of(&doc, &tools);
    assert_eq!(cells.len(), 2);
    let upper = cell_at(&cells, [10.0, 10.0, 15.0]);
    assert_eq!(upper.tools, vec![0, 1]);
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            tools.clone(),
            vec![upper.cell_ref()],
            OpTarget::default(),
        )),
    );
    ok(&doc, fill);
    let s = valid_solid(&doc, fill_body(fill));
    assert_rel(volume(&s), 4000.0, REL);
    check_golden_as("sol14", REL, "cube_upper_half", &s);
    // The plane moves up to z = 12: still the upper cell, now 3200 mm³.
    edit(&mut doc, plane, FeatureBox::new(offset_plane(12.0)));
    ok(&doc, fill);
    assert_rel(volume(&brep(&doc, fill_body(fill))), 3200.0, REL);
    // Above the cube: the cube alone is one cell, bounded by the cube only.
    edit(&mut doc, plane, FeatureBox::new(offset_plane(30.0)));
    let msg = error_of(&doc, fill);
    eprintln!("SOL-14 dw3: {msg}");
    assert!(msg.contains("selected cell 1"), "{msg}");
    assert!(msg.contains("no longer exists"), "{msg}");
    assert!(msg.contains("check the cells to fill again"), "{msg}");
    assert!(doc.evaluated().body(fill_body(fill)).is_none());
    // Back below the top: it comes back.
    edit(&mut doc, plane, FeatureBox::new(offset_plane(10.0)));
    ok(&doc, fill);
}

#[test]
fn dw3_tools_that_enclose_nothing_and_empty_picks_fail_clearly() {
    let mut doc = Document::new("sol14");
    let (cube, plane) = cube_and_plane(&mut doc, 10.0);
    // Planes alone.
    let only_planes = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            vec![
                RefInput::Origin(OriginEntity::XYPlane),
                RefInput::Origin(OriginEntity::YZPlane),
            ],
            Vec::new(),
            OpTarget::default(),
        )),
    );
    assert!(error_of(&doc, only_planes).contains("planes alone"));
    // No cell checked.
    let none = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            cube_tools(cube, plane),
            Vec::new(),
            OpTarget::default(),
        )),
    );
    assert!(error_of(&doc, none).contains("check at least one cell"));
    // An axis is not a tool.
    let axis = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            vec![
                RefInput::Ref(EntityRef::Body(body0(cube))),
                RefInput::Origin(OriginEntity::ZAxis),
            ],
            Vec::new(),
            OpTarget::default(),
        )),
    );
    assert!(error_of(&doc, axis).contains("body, a face or a plane"));
}

// ---- OpTarget, remove tools, faces as tools, naming ---------------------------------------------

#[test]
fn the_fill_goes_through_the_body_operation() {
    let mut doc = Document::new("sol14");
    let (cube, plane) = cube_and_plane(&mut doc, 10.0);
    let tools = cube_tools(cube, plane);
    let cells = cells_of(&doc, &tools);
    let upper = cell_at(&cells, [10.0, 10.0, 15.0]).cell_ref();
    // Cut the upper cell out of the cube: the cube keeps its id and its lower half.
    let cut = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(
            tools.clone(),
            vec![upper.clone()],
            OpTarget {
                op: BodyOp::Cut,
                participants: vec![body0(cube)],
            },
        )),
    );
    ok(&doc, cut);
    let s = valid_solid(&doc, body0(cube));
    assert_rel(volume(&s), 4000.0, REL);
    assert_eq!(faces(&s), 6);
    assert!(
        doc.evaluated().body(fill_body(cut)).is_none(),
        "no new body"
    );
    check_golden_as("sol14", REL, "cube_cut_upper", &s);

    // Remove tools with a new body: the cube goes, the plane (not a body) stays.
    let mut doc = Document::new("sol14");
    let (cube, plane) = cube_and_plane(&mut doc, 10.0);
    let lower = cell_at(&cells, [10.0, 10.0, 5.0]).cell_ref();
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill {
            remove_tools: true,
            ..BoundaryFill::new(cube_tools(cube, plane), vec![lower], OpTarget::default())
        }),
    );
    ok(&doc, fill);
    assert!(doc.evaluated().body(body0(cube)).is_none());
    let bodies: Vec<BodyId> = doc.evaluated().bodies().map(|(id, _)| id).collect();
    assert_eq!(bodies, vec![fill_body(fill)]);
    assert_rel(volume(&brep(&doc, fill_body(fill))), 4000.0, REL);
}

/// `$pick`: the entity of `kind` whose centroid is nearest to `near` (no ties).
fn pick(doc: &Document, body: BodyId, kind: TopoKind, near: [f64; 3], key: u32) -> TopoRef {
    let ev: &amg_doc::Evaluated = doc.evaluated();
    let geom = KernelGeom::new(ev, default_kernel());
    let near = Point3::from_array(near);
    let mut found: Vec<(f64, u32)> = GeomSource::all(&geom, body, kind)
        .into_iter()
        .map(|(i, fp)| ((fp.centroid - near).length(), i))
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(found.len() > 1 && found[1].0 - found[0].0 > 1e-6);
    let mut r = topo_ref_at(ev, default_kernel(), body, kind, found[0].1).unwrap();
    r.key = key;
    r
}

#[test]
fn faces_bound_cells_and_fill_names_survive_a_tool_edit() {
    let mut doc = Document::new("sol14");
    let (cube, plane) = cube_and_plane(&mut doc, 10.0);
    // A face tool: the cube's top face with the plane bounds nothing new, but the cube's
    // own faces do: tools = the cube's six faces as faces.
    let face_tools: Vec<RefInput> = [
        [10.0, 10.0, 0.0],
        [10.0, 10.0, 20.0],
        [0.0, 10.0, 10.0],
        [20.0, 10.0, 10.0],
        [10.0, 0.0, 10.0],
        [10.0, 20.0, 10.0],
    ]
    .iter()
    .enumerate()
    .map(|(i, p)| {
        RefInput::Ref(EntityRef::Topo(pick(
            &doc,
            body0(cube),
            TopoKind::Face,
            *p,
            u32::try_from(i + 1).unwrap(),
        )))
    })
    .chain([RefInput::Ref(EntityRef::Construction(ConstructionId(
        plane,
    )))])
    .collect();
    let cells = cells_of(&doc, &face_tools);
    assert_eq!(cells.len(), 2, "six faces and the plane enclose two cells");
    let total: f64 = cells.iter().map(|c| c.fingerprint.measure).sum();
    assert_rel(total, 8000.0, REL);

    // Naming: fill the upper cell bounded by the cube body and the plane, fillet a top edge
    // of the fill, widen the cube 20 → 24: the fillet's edge still resolves exactly.
    let tools = cube_tools(cube, plane);
    let upper = cell_at(&cells_of(&doc, &tools), [10.0, 10.0, 15.0]).cell_ref();
    let fill = add(
        &mut doc,
        FeatureBox::new(BoundaryFill::new(tools, vec![upper], OpTarget::default())),
    );
    ok(&doc, fill);
    let edge = pick(&doc, fill_body(fill), TopoKind::Edge, [10.0, 0.0, 20.0], 7);
    let fil = add(
        &mut doc,
        FeatureBox::new(Fillet::constant(vec![edge], "2 mm")),
    );
    ok(&doc, fil);
    edit(
        &mut doc,
        cube,
        FeatureBox::new(BoxPrim::new(
            PrimitiveFrame::xy(),
            ["24 mm", "20 mm", "20 mm"],
            OpTarget::default(),
        )),
    );
    ok(&doc, fill);
    ok(&doc, fil);
    let node = doc.evaluated().node(fil).unwrap();
    let res = &node.resolutions[0].result.as_ref().unwrap()[0];
    assert_eq!(res.quality, MatchQuality::Exact);
    let s = valid_solid(&doc, fill_body(fill));
    // Upper cell z 10..20 of 24 × 20, minus the 2 mm fillet along the 24 mm edge.
    let want = 24.0 * 20.0 * 10.0 - (4.0 - PI) * 24.0;
    assert_rel(volume(&s), want, 1e-6);
}
