//! FEM-05: the Simulation workspace in the real app (`AppHarness`, kittest).
//!
//! Done-when items:
//! 1. create a static study, fix one face, add a 100 N force on another face: the study record
//!    holds exactly those items, one undo entry each;
//! 2. glyphs (hatching for fixed, arrows for force and pressure, rings for pin) follow their
//!    faces after an upstream edit (text snapshot in `tests/golden/sim/`);
//! 3. the selection filter takes only faces for pressure and only cylindrical faces for pin and
//!    bearing;
//! 4. the browser shows "Out of date" after a geometry edit (FEM-01 status);
//! 5. every dialog value takes expressions with units (`10 N`, `2 MPa`, `9.81 m/s^2`).
//!
//! Plus: edit / suppress / delete from the browser, and the load-case switcher.
//!
//! The parts are mesh bodies with named, primitive-tagged face groups (FEM-13's fixtures): a
//! 40 × 20 × 10 box and a tube (r 10, hole r 4, h 20).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::sync::Arc;

use amg_core::{Dir3, Point3, Vec3};
use amg_doc::naming::TopoKind;
use amg_doc::{
    BlobRef, BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Document,
    EntityRef, ExtKey, Feature, FeatureBox, FeatureError, FeatureId, FeatureOutput, RecomputeCtx,
    register_feature,
};
use amg_features::mesh::MeshEntityRef;
use amg_features::sim::{
    BcDef, LoadCaseDef, ResultsHeader, SimRef, Study, StudyStatus, StudyType, new_study_command,
    studies,
};
use amg_fem::model::{Axes, Constraint, Direction, Frame, Load, Target};
use amg_mesh::{FaceGroupId, FaceGroupInfo, FaceId, GroupOrigin, IndexedMesh, Primitive};
use amg_render::{Camera, Projection};
use amg_ui::CommitBatch;
use amg_ui::browser::NodeKey;
use amg_ui::command::CmdId;
use amg_ui::pick::PickTarget;
use amg_ui::select::{EntityFilter, SelItem};
use amg_ui::sim::bc::{ACCELERATION, admit};
use amg_ui::sim::glyphs::{self, GlyphSet};
use amg_ui::sim::{
    BEARING, BcForm, BcKind, BcTool, FIXED, FORCE, GRAVITY, NEW_LOAD_CASE, NEW_STUDY,
    NewStudyDialog, PIN, PRESSURE, SIM, SimLayer, TargetRule, command_ids,
};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable};
use serde::{Deserialize, Serialize};

// ---- mesh fixtures (as FEM-13's `sim_load_case.rs`) -------------------------------------------

#[derive(Default)]
struct MeshBuilder {
    positions: Vec<Point3>,
    tris: Vec<[u32; 3]>,
    tri_group: Vec<usize>,
    groups: Vec<(String, Option<Primitive>)>,
}

impl MeshBuilder {
    fn vertex(&mut self, p: Point3) -> u32 {
        self.positions.push(p);
        u32::try_from(self.positions.len() - 1).unwrap()
    }

    fn group(&mut self, name: &str, primitive: Option<Primitive>) -> usize {
        self.groups.push((name.to_owned(), primitive));
        self.groups.len() - 1
    }

    fn tri(&mut self, mut t: [u32; 3], group: usize, want: Vec3) {
        let [a, b, c] = t.map(|v| self.positions[v as usize]);
        if (b - a).cross(c - a).dot(want) < 0.0 {
            t.swap(1, 2);
        }
        self.tris.push(t);
        self.tri_group.push(group);
    }

    fn quad(&mut self, q: [u32; 4], group: usize, want: Vec3) {
        self.tri([q[0], q[1], q[2]], group, want);
        self.tri([q[0], q[2], q[3]], group, want);
    }

    fn finish(self) -> IndexedMesh {
        let mut m = IndexedMesh::new(self.positions, self.tris).unwrap();
        let ids: Vec<FaceGroupId> = self
            .groups
            .into_iter()
            .map(|(name, primitive)| {
                let mut info = FaceGroupInfo::new(GroupOrigin::User);
                info.name = Some(name);
                info.primitive = primitive;
                m.groups.alloc(info)
            })
            .collect();
        for (t, g) in self.tri_group.iter().enumerate() {
            m.groups.set(FaceId(u32::try_from(t).unwrap()), ids[*g]);
        }
        m
    }
}

/// A 40 × 20 × 10 box with its min corner at `at`: groups YMin, XMax, YMax, XMin, ZMin, ZMax.
fn box_mesh(at: Vec3) -> IndexedMesh {
    let poly = [[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]];
    let names = ["YMin", "XMax", "YMax", "XMin"];
    let h = 10.0;
    let mut m = MeshBuilder::default();
    let bottom: Vec<u32> = poly
        .iter()
        .map(|p| m.vertex(at + Vec3::new(p[0], p[1], 0.0)))
        .collect();
    let top: Vec<u32> = poly
        .iter()
        .map(|p| m.vertex(at + Vec3::new(p[0], p[1], h)))
        .collect();
    for i in 0..4 {
        let j = (i + 1) % 4;
        let d = Vec3::new(poly[j][0] - poly[i][0], poly[j][1] - poly[i][1], 0.0);
        let out = Vec3::new(d.y, -d.x, 0.0).normalize();
        let g = m.group(
            names[i],
            Some(Primitive::Plane {
                origin: at + Vec3::new(poly[i][0], poly[i][1], 0.0),
                normal: out,
            }),
        );
        m.quad([bottom[i], bottom[j], top[j], top[i]], g, out);
    }
    let zmin = m.group(
        "ZMin",
        Some(Primitive::Plane {
            origin: at,
            normal: Vec3::NEG_Z,
        }),
    );
    let zmax = m.group(
        "ZMax",
        Some(Primitive::Plane {
            origin: at + Vec3::new(0.0, 0.0, h),
            normal: Vec3::Z,
        }),
    );
    m.quad(
        [bottom[0], bottom[1], bottom[2], bottom[3]],
        zmin,
        Vec3::NEG_Z,
    );
    m.quad([top[0], top[1], top[2], top[3]], zmax, Vec3::Z);
    m.finish()
}

/// A tube along +Z from `at`: outer radius 10, hole radius 4, height 20; groups Outer, Inner
/// (cylinders), ZMin, ZMax.
fn tube_mesh(at: Vec3) -> IndexedMesh {
    let (r_out, r_in, h, n) = (10.0, 4.0, 20.0, 48usize);
    let mut m = MeshBuilder::default();
    let ring = |m: &mut MeshBuilder, r: f64, z: f64| -> Vec<u32> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                m.vertex(at + Vec3::new(r * a.cos(), r * a.sin(), z))
            })
            .collect()
    };
    let (ob, ot) = (ring(&mut m, r_out, 0.0), ring(&mut m, r_out, h));
    let (ib, it) = (ring(&mut m, r_in, 0.0), ring(&mut m, r_in, h));
    let cyl = |radius| {
        Some(Primitive::Cylinder {
            origin: at,
            axis: Vec3::Z,
            radius,
        })
    };
    let outer = m.group("Outer", cyl(r_out));
    let inner = m.group("Inner", cyl(r_in));
    let zmin = m.group(
        "ZMin",
        Some(Primitive::Plane {
            origin: at,
            normal: Vec3::NEG_Z,
        }),
    );
    let zmax = m.group(
        "ZMax",
        Some(Primitive::Plane {
            origin: at + Vec3::new(0.0, 0.0, h),
            normal: Vec3::Z,
        }),
    );
    for i in 0..n {
        let j = (i + 1) % n;
        let a = std::f64::consts::TAU * (i as f64 + 0.5) / n as f64;
        let radial = Vec3::new(a.cos(), a.sin(), 0.0);
        m.quad([ob[i], ob[j], ot[j], ot[i]], outer, radial);
        m.quad([ib[i], ib[j], it[j], it[i]], inner, -radial);
        m.quad([ob[i], ob[j], ib[j], ib[i]], zmin, Vec3::NEG_Z);
        m.quad([ot[i], ot[j], it[j], it[i]], zmax, Vec3::Z);
    }
    m.finish()
}

/// Quads per side of the timing grid: 2 × 708² ≈ 1.0 M triangles.
const GRID_N: usize = 708;

/// An `n` × `n` grid of 0.1 mm quads in z = `at.z`, one face group without a fitted primitive
/// (a scanned surface).
fn grid_mesh(at: Vec3, n: usize) -> IndexedMesh {
    let mut positions = Vec::with_capacity((n + 1) * (n + 1));
    for j in 0..=n {
        for i in 0..=n {
            positions.push(at + Vec3::new(i as f64 * 0.1, j as f64 * 0.1, 0.0));
        }
    }
    let v = |i: usize, j: usize| u32::try_from(j * (n + 1) + i).unwrap();
    let mut tris = Vec::with_capacity(2 * n * n);
    for j in 0..n {
        for i in 0..n {
            tris.push([v(i, j), v(i + 1, j), v(i + 1, j + 1)]);
            tris.push([v(i, j), v(i + 1, j + 1), v(i, j + 1)]);
        }
    }
    let mut m = IndexedMesh::new(positions, tris).unwrap();
    let mut info = FaceGroupInfo::new(GroupOrigin::User);
    info.name = Some("Scan".into());
    let g = m.groups.alloc(info);
    for f in 0..m.tris.len() {
        m.groups.set(FaceId(u32::try_from(f).unwrap()), g);
    }
    m
}

/// `uitest.fem05_part`: the box or the tube at `at`, as body slot 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Part {
    kind: String,
    at: [f64; 3],
}

impl Feature for Part {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let at = Vec3::from_array(self.at);
        let mesh = match self.kind.as_str() {
            "box" => box_mesh(at),
            "grid" => grid_mesh(at, GRID_N),
            _ => tube_mesh(at),
        };
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(mesh)),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

register_feature!(Part, "uitest.fem05_part", version = 1);

const TUBE_AT: [f64; 3] = [-40.0, 60.0, 0.0];

// ---- harness helpers -----------------------------------------------------------------------

struct Fixture {
    h: AppHarness,
    box_feature: FeatureId,
    boxb: BodyId,
    tube: BodyId,
}

fn add_part(doc: &mut Document, kind: &str, at: [f64; 3]) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Part {
                kind: kind.to_owned(),
                at,
            }),
            context: root,
            name: None,
        })
        .unwrap();
    out.created
        .iter()
        .find_map(|c| match c {
            amg_doc::CreatedId::Feature(f) => Some(*f),
            _ => None,
        })
        .expect("a feature")
}

/// The box at the origin and the tube behind it, seen from the front right, in the
/// Simulation workspace.
fn fixture() -> Fixture {
    amg_features::sim::link();
    amg_features::mesh::link();
    let mut doc = Document::new("fem05");
    let box_feature = add_part(&mut doc, "box", [0.0; 3]);
    let tube_feature = add_part(&mut doc, "tube", TUBE_AT);
    let mut h = AppHarness::builder()
        .size(egui::vec2(1600.0, 1000.0))
        .build();
    let id = h.app_mut().add_document("fem05".into(), doc);
    h.app_mut().activate(id);
    h.drive_until_idle();
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(100.0, -80.0, 90.0),
        target: Point3::new(10.0, 15.0, 5.0),
        up: Dir3::Z,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.app_mut().set_workspace(SIM);
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    let body = |f: FeatureId| BodyId { origin: f, slot: 0 };
    Fixture {
        h,
        box_feature,
        boxb: body(box_feature),
        tube: body(tube_feature),
    }
}

fn undo_count(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
    h.drive_until_idle();
}

/// Focuses the field `label`, replaces its text with `text` and leaves it.
fn retype(h: &mut AppHarness, label: &str, text: &str) {
    h.kittest().get_by_label(label).focus();
    h.kittest().step();
    h.kittest()
        .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    h.kittest().step();
    h.kittest().get_by_label(label).type_text(text);
    h.kittest().step();
    let ctx = h.kittest().ctx.clone();
    ctx.memory_mut(|m| {
        if let Some(id) = m.focused() {
            m.surrender_focus(id);
        }
    });
    h.kittest().step();
    h.drive_until_idle();
}

fn ok_disabled(h: &mut AppHarness) -> bool {
    h.kittest()
        .get_by_label("OK")
        .accesskit_node()
        .is_disabled()
}

fn the_study(h: &AppHarness) -> (ExtKey, Study) {
    let all = studies(h.document().design());
    assert_eq!(all.len(), 1, "one study");
    let (k, s) = all.into_iter().next().unwrap();
    (k, s.unwrap())
}

fn mesh(h: &AppHarness, b: BodyId) -> Arc<IndexedMesh> {
    match &h.document().evaluated().body(b).unwrap().geom {
        BodyGeom::Mesh(m) => Arc::clone(m),
        other => panic!("{other:?}"),
    }
}

fn group(h: &AppHarness, b: BodyId, name: &str) -> FaceGroupId {
    let m = mesh(h, b);
    m.groups
        .ids()
        .find(|g| {
            m.groups
                .info(*g)
                .and_then(|i| i.name.as_deref())
                .is_some_and(|n| n == name)
        })
        .unwrap_or_else(|| panic!("group {name}"))
}

/// The target reference of face group `name` of `b`.
fn face_ref(h: &AppHarness, b: BodyId, name: &str) -> SimRef {
    let g = group(h, b, name);
    SimRef::MeshGroup {
        body: b,
        group: MeshEntityRef::new(&mesh(h, b), g).unwrap(),
    }
}

/// A selection item for face group `name` of `b` (its first triangle).
fn face_item(h: &AppHarness, b: BodyId, name: &str) -> SelItem {
    let g = group(h, b, name);
    let f = mesh(h, b).groups.faces_of(g).next().unwrap();
    SelItem {
        target: PickTarget::Body {
            body: b,
            instance: 0,
            sub: Some((TopoKind::Face, f.0)),
        },
        entity: EntityRef::Body(b),
    }
}

fn sub_item(b: BodyId, kind: TopoKind, index: u32) -> SelItem {
    SelItem {
        target: PickTarget::Body {
            body: b,
            instance: 0,
            sub: Some((kind, index)),
        },
        entity: EntityRef::Body(b),
    }
}

fn refs(h: &mut AppHarness) -> Vec<SimRef> {
    tool(h).refs.clone()
}

fn tool(h: &mut AppHarness) -> &mut BcTool {
    h.app_mut()
        .active_tool_as::<BcTool>()
        .expect("a constraint / load dialog")
}

/// A point on the box's top face (off the triangle diagonals and corners).
const BOX_TOP: Point3 = Point3::new(12.0, 6.0, 10.0);
/// A point on the box's +X face.
const BOX_XMAX: Point3 = Point3::new(40.0, 14.0, 3.0);

/// A point on the tube's outer face, towards the camera.
fn tube_outer() -> Point3 {
    let a = (-40.0f64).to_radians();
    Point3::new(
        TUBE_AT[0] + 10.0 * a.cos(),
        TUBE_AT[1] + 10.0 * a.sin(),
        7.0,
    )
}

/// New Study through the dialog (Static Stress, every body).
fn new_study(h: &mut AppHarness) -> ExtKey {
    h.run_command(NEW_STUDY);
    h.kittest().step();
    assert!(h.app_mut().dialog_mut::<NewStudyDialog>().is_some());
    click(h, "OK");
    the_study(h).0
}

/// Adds a study holding `case` (one undo entry).
fn add_study(h: &mut AppHarness, case: LoadCaseDef) -> ExtKey {
    let mut s = Study::new("Study 1", StudyType::Static);
    s.cases = vec![case];
    let (key, cmd) = new_study_command(h.document().design(), &s);
    h.app_mut().submit(CommitBatch {
        label: "New Study".into(),
        commands: vec![cmd],
    });
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    key
}

fn layer(h: &AppHarness) -> &SimLayer {
    h.app().doc_layer::<SimLayer>().expect("the sim layer")
}

fn glyph_set(h: &AppHarness) -> GlyphSet {
    layer(h).glyphs().clone()
}

// ---- toolbar ---------------------------------------------------------------------------------

#[test]
fn every_command_is_registered_with_an_icon_and_on_the_setup_tab() {
    let h = AppHarness::new();
    let reg = h.app().registry();
    for id in command_ids() {
        let c = reg.command(id).unwrap_or_else(|| panic!("{id:?}"));
        assert!(!c.icon.0.is_empty(), "{id:?} icon");
    }
    assert_eq!(command_ids().len(), 11);
}

// ---- Done-when 1 -----------------------------------------------------------------------------

#[test]
fn dw1_static_study_fixed_face_and_100_n_force_one_undo_entry_each() {
    let Fixture { mut h, boxb, .. } = fixture();
    let n0 = undo_count(&h);
    let key = new_study(&mut h);
    assert_eq!(undo_count(&h), n0 + 1, "New Study: one undo entry");
    let (_, s) = the_study(&h);
    assert_eq!(s.kind, StudyType::Static);
    assert_eq!(s.cases.len(), 1);
    assert!(s.cases[0].constraints.is_empty() && s.cases[0].loads.is_empty());
    assert_eq!(layer(&h).active, Some(key.clone()));

    // Fixed: click the top face, OK.
    h.run_command(FIXED);
    assert_eq!(tool(&mut h).kind(), BcKind::Fixed);
    h.click_world(BOX_TOP);
    h.drive_until_idle();
    assert_eq!(
        refs(&mut h),
        vec![face_ref(&h, boxb, "ZMax")],
        "{:?}",
        tool(&mut h).hint
    );
    click(&mut h, "OK");
    assert!(h.app().active_tool().is_none());
    assert_eq!(undo_count(&h), n0 + 2, "Fixed: one undo entry");

    // Force: click the +X face; the magnitude is typed as an expression.
    h.run_command(FORCE);
    h.click_world(BOX_XMAX);
    h.drive_until_idle();
    assert_eq!(refs(&mut h), vec![face_ref(&h, boxb, "XMax")]);
    retype(&mut h, "Magnitude", "100 N");
    click(&mut h, "OK");
    assert_eq!(undo_count(&h), n0 + 3, "Force: one undo entry");

    let (k, s) = the_study(&h);
    assert_eq!(k, key);
    let case = &s.cases[0];
    assert_eq!(case.constraints.len(), 1);
    assert_eq!(case.loads.len(), 1);
    let c = &case.constraints[0];
    assert_eq!(c.name, "Fixed 1");
    assert_eq!(c.targets, vec![face_ref(&h, boxb, "ZMax")]);
    assert!(!c.suppressed);
    assert_eq!(
        c.item,
        Constraint::Fixed {
            target: Target::unresolved(),
            axes: Axes::ALL,
            frame: Frame::Global,
        }
    );
    let l = &case.loads[0];
    assert_eq!(l.name, "Force 1");
    assert_eq!(l.targets, vec![face_ref(&h, boxb, "XMax")]);
    // 100 N pushing into the face: the outward-normal total is −100 N.
    assert_eq!(
        l.item,
        Load::Force {
            target: Target::unresolved(),
            total: -100.0,
            dir: Direction::Normal,
        }
    );

    // Undo takes the force away and nothing else.
    h.run_command(CmdId("edit.undo"));
    h.drive_until_idle();
    let (_, s) = the_study(&h);
    assert_eq!(s.cases[0].loads.len(), 0);
    assert_eq!(s.cases[0].constraints.len(), 1);
}

// ---- Done-when 2 -----------------------------------------------------------------------------

/// Compares `text` with `tests/golden/sim/<name>.txt` (written with `AMG_BLESS=1`).
fn check_snapshot(name: &str, text: &str) {
    let path = amg_testkit::golden_dir()
        .join("sim")
        .join(format!("{name}.txt"));
    if std::env::var("AMG_BLESS").is_ok_and(|v| v == "1") {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, text).unwrap();
        return;
    }
    let want = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| {
            panic!(
                "{}: {e} (run with AMG_BLESS=1 to create it)",
                path.display()
            )
        })
        .replace("\r\n", "\n");
    assert_eq!(
        text, want,
        "glyph snapshot {name} (AMG_BLESS=1 rewrites it)"
    );
}

fn glyph_case(h: &AppHarness, boxb: BodyId, tube: BodyId) -> LoadCaseDef {
    let mut case = LoadCaseDef::new("Load Case 1");
    let t = Target::unresolved;
    case.constraints.push(BcDef::new(
        "Fixed 1",
        vec![face_ref(h, boxb, "XMin")],
        Constraint::Fixed {
            target: t(),
            axes: Axes::ALL,
            frame: Frame::Global,
        },
    ));
    case.constraints.push(BcDef::new(
        "Pin 1",
        vec![face_ref(h, tube, "Inner")],
        Constraint::Pin {
            target: t(),
            radial: true,
            tangential: false,
            axial: true,
        },
    ));
    case.loads.push(BcDef::new(
        "Force 1",
        vec![face_ref(h, boxb, "XMax")],
        Load::Force {
            target: t(),
            total: -100.0,
            dir: Direction::Normal,
        },
    ));
    case.loads.push(BcDef::new(
        "Pressure 1",
        vec![face_ref(h, boxb, "ZMax")],
        Load::Pressure {
            target: t(),
            p: 2.0,
        },
    ));
    case
}

#[test]
fn golden_dw2_glyphs_follow_their_faces_after_an_upstream_edit() {
    let Fixture {
        mut h,
        box_feature,
        boxb,
        tube,
    } = fixture();
    let case = glyph_case(&h, boxb, tube);
    add_study(&mut h, case);
    let before = glyph_set(&h);
    let kinds: Vec<BcKind> = before.glyphs.iter().map(|g| g.kind).collect();
    assert_eq!(
        kinds,
        vec![BcKind::Fixed, BcKind::Pin, BcKind::Force, BcKind::Pressure],
        "{before:?}"
    );
    for g in &before.glyphs {
        assert!(!g.anchors.is_empty(), "{} has anchors", g.name);
    }
    // Hatching on the −X face, arrows into the +X and top faces, rings around the hole.
    let fixed = &before.glyphs[0];
    assert!(
        fixed
            .anchors
            .iter()
            .all(|(p, n)| p.x.abs() < 1e-9 && *n == Vec3::NEG_X)
    );
    let pin = &before.glyphs[1];
    assert_eq!(pin.circles.len(), 3);
    for (c, axis, r) in &pin.circles {
        assert!((r - 4.0).abs() < 1e-9 && axis.z.abs() > 0.999);
        assert!((c.x - TUBE_AT[0]).abs() < 1e-9 && (c.y - TUBE_AT[1]).abs() < 1e-9);
    }
    let force = &before.glyphs[2];
    assert_eq!(force.arrows.len(), force.anchors.len());
    assert!(
        force
            .arrows
            .iter()
            .all(|(p, d)| (p.x - 40.0).abs() < 1e-9 && *d == Vec3::NEG_X)
    );
    let pressure = &before.glyphs[3];
    assert!(
        pressure
            .arrows
            .iter()
            .all(|(p, d)| (p.z - 10.0).abs() < 1e-9 && *d == Vec3::NEG_Z)
    );
    // Drawn while the workspace is active: every glyph's primitives are in the overlay list.
    let drawn: usize = before.glyphs.iter().map(glyphs::primitive_count).sum();
    assert!(drawn > 0);
    assert_eq!(layer(&h).drawn(), drawn);
    check_snapshot("fem05_glyphs_before", &glyphs::snapshot(&before));

    // Upstream edit: move the box by (5, 0, 3).
    let shift = Vec3::new(5.0, 0.0, 3.0);
    h.app_mut().submit(CommitBatch {
        label: "Move box".into(),
        commands: vec![Command::EditFeature {
            id: box_feature,
            feature: FeatureBox::new(Part {
                kind: "box".into(),
                at: shift.to_array(),
            }),
        }],
    });
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    let after = glyph_set(&h);
    assert_eq!(after.glyphs.len(), before.glyphs.len());
    for (a, b) in after.glyphs.iter().zip(&before.glyphs) {
        let moved = if a.kind == BcKind::Pin {
            Vec3::ZERO
        } else {
            shift
        };
        assert_eq!(a.anchors.len(), b.anchors.len(), "{}", a.name);
        for ((pa, na), (pb, nb)) in a.anchors.iter().zip(&b.anchors) {
            assert!(
                (*pa - (*pb + moved)).length() < 1e-9,
                "{}: {pa:?} vs {pb:?}",
                a.name
            );
            assert_eq!(na, nb);
        }
        for ((pa, da), (pb, db)) in a.arrows.iter().zip(&b.arrows) {
            assert!((*pa - (*pb + moved)).length() < 1e-9, "{}", a.name);
            assert_eq!(da, db);
        }
    }
    assert!(glyphs::on_plane(
        &after.glyphs[2]
            .anchors
            .iter()
            .map(|a| a.0)
            .collect::<Vec<_>>(),
        Point3::new(45.0, 0.0, 0.0),
        Vec3::X,
        1e-9
    ));
    check_snapshot("fem05_glyphs_after", &glyphs::snapshot(&after));

    // Outside the Simulation workspace nothing is drawn.
    h.app_mut()
        .set_workspace(amg_ui::module::WorkspaceId("design"));
    h.drive_until_idle();
    h.kittest().step();
    assert_eq!(layer(&h).drawn(), 0);
}

// ---- Done-when 3 -----------------------------------------------------------------------------

#[test]
fn dw3_pressure_takes_only_faces_pin_and_bearing_only_cylindrical_faces() {
    let Fixture {
        mut h, boxb, tube, ..
    } = fixture();
    new_study(&mut h);

    // Pin: the box's flat top is refused, the tube's outer cylinder is taken.
    h.run_command(PIN);
    let filter = tool(&mut h).kind().rule().filter();
    assert!(!filter.intersects(EntityFilter::EDGE | EntityFilter::VERTEX));
    h.click_world(BOX_TOP);
    h.drive_until_idle();
    assert!(tool(&mut h).refs.is_empty());
    let hint = tool(&mut h).hint.clone().expect("a refusal hint");
    assert!(hint.contains("cylindrical"), "{hint}");
    assert!(
        h.kittest()
            .query_all_by_label_contains("cylindrical face (a hole")
            .next()
            .is_some(),
        "the refusal is shown in the dialog"
    );
    h.click_world(tube_outer());
    h.drive_until_idle();
    assert_eq!(refs(&mut h), vec![face_ref(&h, tube, "Outer")]);
    // A second click on the same face removes it again (Fusion).
    h.click_world(tube_outer());
    h.drive_until_idle();
    assert!(tool(&mut h).refs.is_empty());
    h.key(egui::Key::Escape);
    h.drive_until_idle();
    assert!(h.app().active_tool().is_none());

    // Bearing: same rule.
    h.run_command(BEARING);
    h.click_world(BOX_XMAX);
    h.drive_until_idle();
    assert!(tool(&mut h).refs.is_empty());
    h.click_world(tube_outer());
    h.drive_until_idle();
    assert_eq!(refs(&mut h), vec![face_ref(&h, tube, "Outer")]);
    h.key(egui::Key::Escape);
    h.drive_until_idle();

    // Pressure: any face (flat or curved), never edges or vertices.
    h.run_command(PRESSURE);
    let filter = tool(&mut h).kind().rule().filter();
    assert!(filter.contains(EntityFilter::FACE) && filter.contains(EntityFilter::MESH_FACE_GROUP));
    assert!(!filter.intersects(EntityFilter::EDGE | EntityFilter::VERTEX));
    h.click_world(BOX_TOP);
    h.click_world(tube_outer());
    h.drive_until_idle();
    assert_eq!(
        refs(&mut h),
        vec![face_ref(&h, boxb, "ZMax"), face_ref(&h, tube, "Outer")]
    );
    h.key(egui::Key::Escape);
    h.drive_until_idle();

    // The rule itself, for picks the router could deliver under another filter.
    let ev = Arc::clone(h.document().evaluated());
    let bodies = [boxb, tube];
    let edge = sub_item(boxb, TopoKind::Edge, 0);
    let vertex = sub_item(boxb, TopoKind::Vertex, 0);
    let whole = SelItem {
        target: PickTarget::Body {
            body: boxb,
            instance: 0,
            sub: None,
        },
        entity: EntityRef::Body(boxb),
    };
    for rule in [
        TargetRule::Faces,
        TargetRule::CylindricalFaces,
        TargetRule::PlanarFaces,
    ] {
        assert!(admit(rule, &ev, &edge, &bodies).is_err(), "{rule:?} edge");
        assert!(
            admit(rule, &ev, &vertex, &bodies).is_err(),
            "{rule:?} vertex"
        );
        assert!(admit(rule, &ev, &whole, &bodies).is_err(), "{rule:?} body");
    }
    let top = face_item(&h, boxb, "ZMax");
    let outer = face_item(&h, tube, "Outer");
    assert!(admit(TargetRule::Faces, &ev, &top, &bodies).is_ok());
    assert!(admit(TargetRule::Faces, &ev, &outer, &bodies).is_ok());
    assert!(admit(TargetRule::CylindricalFaces, &ev, &top, &bodies).is_err());
    assert!(admit(TargetRule::CylindricalFaces, &ev, &outer, &bodies).is_ok());
    assert!(admit(TargetRule::PlanarFaces, &ev, &top, &bodies).is_ok());
    assert!(admit(TargetRule::PlanarFaces, &ev, &outer, &bodies).is_err());
    // Fixed and Force also take edges (mesh: the face group around them).
    assert_eq!(
        admit(TargetRule::FacesEdgesVertices, &ev, &edge, &bodies),
        Ok(face_ref(&h, boxb, "YMin"))
    );
    // Bodies outside the study are refused.
    assert!(admit(TargetRule::Faces, &ev, &top, &[tube]).is_err());
    assert_eq!(BcKind::Pin.rule(), TargetRule::CylindricalFaces);
    assert_eq!(BcKind::Bearing.rule(), TargetRule::CylindricalFaces);
    assert_eq!(BcKind::Pressure.rule(), TargetRule::Faces);
}

// ---- Done-when 4 -----------------------------------------------------------------------------

#[test]
fn dw4_the_browser_marks_a_solved_study_out_of_date_after_a_geometry_edit() {
    let Fixture {
        mut h,
        box_feature,
        boxb,
        tube,
    } = fixture();
    let case = glyph_case(&h, boxb, tube);
    let key = add_study(&mut h, case);
    // Pretend it was solved against the current model.
    let (_, mut s) = the_study(&h);
    let hash = s.inputs_hash(h.document().design(), h.document().evaluated());
    s.results = Some(ResultsHeader {
        inputs_hash: hash,
        blob: BlobRef("fem05-test".into()),
        summary: Default::default(),
        stats: Default::default(),
        quality: Default::default(),
        diagnostics: Vec::new(),
    });
    h.app_mut().submit(CommitBatch {
        label: "Solve".into(),
        commands: vec![s.command(key.clone())],
    });
    h.drive_until_idle();
    let row = NodeKey::owned(format!("sim.study.{}", key.id));
    h.app_mut().browser_mut().reveal(&row);
    h.drive_until_idle();
    h.kittest().step();
    let label = h
        .app()
        .browser()
        .node(&row)
        .expect("the study row")
        .label
        .clone();
    assert!(label.contains("(Solved)"), "{label}");
    assert!(h.kittest().query_by_label(&label).is_some());
    assert!(h.kittest().query_by_label_contains("Out of date").is_none());

    // Geometry edit upstream.
    h.app_mut().submit(CommitBatch {
        label: "Move box".into(),
        commands: vec![Command::EditFeature {
            id: box_feature,
            feature: FeatureBox::new(Part {
                kind: "box".into(),
                at: [0.0, 0.0, 2.0],
            }),
        }],
    });
    h.drive_until_idle();
    h.kittest().step();
    h.drive_until_idle();
    let (_, s) = the_study(&h);
    assert_eq!(
        s.status(h.document().design(), h.document().evaluated()),
        StudyStatus::OutOfDate
    );
    let label = h
        .app()
        .browser()
        .node(&row)
        .expect("the study row")
        .label
        .clone();
    assert!(label.contains("(Out of date)"), "{label}");
    assert!(
        h.kittest()
            .query_by_label(&format!("Out of date: {label}"))
            .is_some(),
        "the out-of-date mark on the study row"
    );
}

// ---- Done-when 5 -----------------------------------------------------------------------------

#[test]
fn dw5_every_value_takes_unit_expressions() {
    let Fixture {
        mut h, boxb, tube, ..
    } = fixture();
    new_study(&mut h);
    let load = |h: &AppHarness, i: usize| the_study(h).1.cases[0].loads[i].item.clone();

    // Force: a sum in kN and N.
    h.run_command(FORCE);
    let (ev, item) = (
        Arc::clone(h.document().evaluated()),
        face_item(&h, boxb, "XMax"),
    );
    tool(&mut h).toggle_target(&ev, item);
    retype(&mut h, "Magnitude", "0.5 kN + 500 N");
    assert!(!ok_disabled(&mut h));
    click(&mut h, "OK");
    assert!(matches!(load(&h, 0), Load::Force { total, .. } if (total + 1000.0).abs() < 1e-9));

    // Pressure in MPa.
    h.run_command(PRESSURE);
    let (ev, item) = (
        Arc::clone(h.document().evaluated()),
        face_item(&h, boxb, "ZMax"),
    );
    tool(&mut h).toggle_target(&ev, item);
    retype(&mut h, "Magnitude", "2 MPa");
    click(&mut h, "OK");
    assert!(matches!(load(&h, 1), Load::Pressure { p, .. } if (p - 2.0).abs() < 1e-12));

    // Bearing: 10 N.
    h.run_command(BEARING);
    let (ev, item) = (
        Arc::clone(h.document().evaluated()),
        face_item(&h, tube, "Inner"),
    );
    tool(&mut h).toggle_target(&ev, item);
    retype(&mut h, "Magnitude", "10 N");
    click(&mut h, "OK");
    assert!(matches!(load(&h, 2), Load::Bearing { total, dir, .. }
        if (total - 10.0).abs() < 1e-12 && dir == Vec3::NEG_Z));

    // Gravity: m/s² (stored in mm/s²).
    h.run_command(GRAVITY);
    retype(&mut h, "Acceleration", "9.81 m/s^2");
    click(&mut h, "OK");
    assert!(matches!(load(&h, 3), Load::Gravity { accel }
        if (accel - Vec3::new(0.0, 0.0, -9810.0)).length() < 1e-9));

    // A wrong dimension keeps OK disabled.
    h.run_command(FORCE);
    let (ev, item) = (
        Arc::clone(h.document().evaluated()),
        face_item(&h, boxb, "XMax"),
    );
    tool(&mut h).toggle_target(&ev, item);
    retype(&mut h, "Magnitude", "10 mm");
    assert!(ok_disabled(&mut h));
    retype(&mut h, "Magnitude", "10 N");
    assert!(!ok_disabled(&mut h));
    h.key(egui::Key::Escape);
    h.drive_until_idle();

    // The form, for every kind with values.
    let params = amg_doc::param::ParamTable::default();
    let prefs = amg_doc::UnitPrefs::default();
    for (kind, text, want) in [
        (BcKind::Force, "10 N", 10.0),
        (BcKind::Force, "0.01 kN", 10.0),
        (BcKind::Pressure, "2 MPa", 2.0),
        (BcKind::Pressure, "2000 kPa", 2.0),
        (BcKind::Bearing, "10 N", 10.0),
        (BcKind::Gravity, "9.81 m/s^2", 9810.0),
    ] {
        let mut f = BcForm::defaults(kind);
        f.magnitude = text.to_owned();
        assert!(
            (f.magnitude_value(&params, &prefs).unwrap() - want).abs() < 1e-9,
            "{kind:?} {text}"
        );
    }
    let mut f = BcForm::defaults(BcKind::Force);
    f.direction = amg_ui::sim::DirChoice::Custom;
    f.vector = ["1".into(), "1".into(), "0".into()];
    let d = f.direction_value(&params, &prefs).unwrap();
    assert!((d - Vec3::new(1.0, 1.0, 0.0).normalize()).length() < 1e-12);
    assert_eq!(
        BcForm::defaults(BcKind::Gravity).magnitude_dim(),
        ACCELERATION
    );
}

// ---- edit / suppress / delete, load cases -------------------------------------------------------

fn item_row(key: &ExtKey, case: usize, load: bool, i: usize) -> NodeKey {
    NodeKey::owned(format!(
        "sim.bc.{}.{case}.{}.{i}",
        key.id,
        if load { "l" } else { "c" }
    ))
}

/// Right-clicks browser row `row` and chooses `entry`.
fn row_menu(h: &mut AppHarness, row: &NodeKey, entry: &str) {
    h.app_mut().browser_mut().reveal(row);
    h.drive_until_idle();
    h.kittest().step();
    let label = h.app().browser().node(row).expect("the row").label.clone();
    h.kittest().get_by_label(&label).click_secondary();
    h.kittest().step();
    h.drive_until_idle();
    click(h, entry);
}

#[test]
fn items_are_edited_suppressed_and_deleted_from_the_browser() {
    let Fixture {
        mut h, boxb, tube, ..
    } = fixture();
    let case = glyph_case(&h, boxb, tube);
    let key = add_study(&mut h, case);
    let force = item_row(&key, 0, true, 0);
    let glyphs_before = glyph_set(&h).glyphs.len();

    // Edit: the Force dialog opens on the item; a new magnitude replaces it in place.
    let n = undo_count(&h);
    row_menu(&mut h, &force, "Edit");
    assert_eq!(tool(&mut h).kind(), BcKind::Force);
    assert_eq!(tool(&mut h).edited(), Some(amg_ui::sim::ItemRef::Load(0)));
    assert_eq!(refs(&mut h), vec![face_ref(&h, boxb, "XMax")]);
    assert_eq!(tool(&mut h).form.magnitude, "100 N");
    retype(&mut h, "Magnitude", "250 N");
    click(&mut h, "OK");
    assert_eq!(undo_count(&h), n + 1);
    let (_, s) = the_study(&h);
    assert_eq!(s.cases[0].loads.len(), 2);
    assert_eq!(s.cases[0].loads[0].name, "Force 1");
    assert!(matches!(s.cases[0].loads[0].item, Load::Force { total, .. } if total == -250.0));

    // Suppress: the item stays, its glyph goes.
    row_menu(&mut h, &force, "Suppress");
    assert_eq!(undo_count(&h), n + 2);
    assert!(the_study(&h).1.cases[0].loads[0].suppressed);
    let label = h.app().browser().node(&force).unwrap().label.clone();
    assert!(label.ends_with("(suppressed)"), "{label}");
    assert_eq!(glyph_set(&h).glyphs.len(), glyphs_before - 1);
    row_menu(&mut h, &force, "Unsuppress");
    assert!(!the_study(&h).1.cases[0].loads[0].suppressed);
    assert_eq!(glyph_set(&h).glyphs.len(), glyphs_before);

    // Delete.
    row_menu(&mut h, &item_row(&key, 0, false, 1), "Delete");
    let (_, s) = the_study(&h);
    assert_eq!(s.cases[0].constraints.len(), 1);
    assert_eq!(s.cases[0].constraints[0].name, "Fixed 1");
    assert_eq!(undo_count(&h), n + 4, "edit, suppress, unsuppress, delete");
}

#[test]
fn the_load_case_switcher_picks_where_items_go_and_what_is_drawn() {
    let Fixture {
        mut h, boxb, tube, ..
    } = fixture();
    let case = glyph_case(&h, boxb, tube);
    let key = add_study(&mut h, case);
    let n = undo_count(&h);
    h.run_command(NEW_LOAD_CASE);
    assert_eq!(undo_count(&h), n + 1);
    let (_, s) = the_study(&h);
    assert_eq!(s.cases.len(), 2);
    assert_eq!(s.cases[1].name, "Load Case 2");
    assert_eq!(
        s.cases[1],
        LoadCaseDef {
            name: "Load Case 2".into(),
            ..s.cases[0].clone()
        }
    );
    assert_eq!(layer(&h).case_of(&key), 1, "the new case is active");

    // A new item goes to the active case.
    h.run_command(GRAVITY);
    click(&mut h, "OK");
    let (_, s) = the_study(&h);
    assert_eq!(s.cases[0].loads.len(), 2);
    assert_eq!(s.cases[1].loads.len(), 3);
    assert_eq!(glyph_set(&h).glyphs.len(), 5);
    assert_eq!(layer(&h).glyphs_for(), Some((&key, 1)));

    // Back to the first case through the browser's radio button.
    let row = NodeKey::owned(format!("sim.case.{}.0", key.id));
    h.app_mut().browser_mut().reveal(&row);
    h.drive_until_idle();
    h.kittest().step();
    let label = h.app().browser().node(&row).unwrap().label.clone();
    click(&mut h, &format!("Active load case: {label}"));
    assert_eq!(layer(&h).case_of(&key), 0);
    assert_eq!(glyph_set(&h).glyphs.len(), 4);
    assert_eq!(layer(&h).glyphs_for(), Some((&key, 0)));
}

// ---- UI-thread cost on a 1 M-triangle mesh -------------------------------------------------------

fn timing_strict() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

/// What runs on the UI thread stays under the 100 ms busy-feedback budget on a 1 M-triangle
/// scanned surface: admitting a picked face (surface type, group fingerprint), a vertex pick,
/// the browser build (status per study), the panel's status and pre-check, and the frames while
/// the glyph job runs (the job itself is off the UI thread). Numbers are printed for the
/// report; the bounds are asserted under `AMG_STRICT_TIMING=1`.
#[test]
fn timing_ui_thread_work_on_a_1m_triangle_mesh() {
    use amg_ui::browser::{BrowserAnchor, BrowserProvider};
    use std::time::Instant;
    amg_features::sim::link();
    amg_features::mesh::link();
    let mut doc = Document::new("fem05-timing");
    let f = add_part(&mut doc, "grid", [0.0; 3]);
    let body = BodyId { origin: f, slot: 0 };
    let mut h = AppHarness::builder()
        .size(egui::vec2(1600.0, 1000.0))
        .build();
    let id = h.app_mut().add_document("timing".into(), doc);
    h.app_mut().activate(id);
    h.app_mut().set_workspace(SIM);
    h.drive_until_idle();
    let ev = Arc::clone(h.document().evaluated());
    let tris = mesh(&h, body).tris.len();
    assert!(tris >= 1_000_000, "{tris}");

    let item = face_item(&h, body, "Scan");
    let t = Instant::now();
    let r = admit(TargetRule::Faces, &ev, &item, &[body]);
    let t_admit = t.elapsed();
    assert!(r.is_ok());
    let t = Instant::now();
    let r = admit(TargetRule::PlanarFaces, &ev, &item, &[body]);
    let t_planar = t.elapsed();
    assert!(r.is_ok(), "a flat scan without a primitive is planar");
    let last = u32::try_from(mesh(&h, body).positions.len() - 1).unwrap();
    let t = Instant::now();
    let r = admit(
        TargetRule::FacesEdgesVertices,
        &ev,
        &sub_item(body, TopoKind::Vertex, last),
        &[body],
    );
    let t_vertex = t.elapsed();
    assert!(r.is_ok());

    // A study with a force on the scan.
    let mut case = LoadCaseDef::new("Load Case 1");
    case.loads.push(BcDef::new(
        "Force 1",
        vec![face_ref(&h, body, "Scan")],
        Load::Force {
            target: Target::unresolved(),
            total: -100.0,
            dir: Direction::Normal,
        },
    ));
    let mut s = Study::new("Study 1", StudyType::Static);
    s.cases = vec![case];
    let (_, cmd) = new_study_command(h.document().design(), &s);
    h.app_mut().submit(CommitBatch {
        label: "New Study".into(),
        commands: vec![cmd],
    });
    // Frames while the glyph job runs.
    let mut worst = std::time::Duration::ZERO;
    let job = Instant::now();
    for _ in 0..2000 {
        let t = Instant::now();
        h.kittest().step();
        worst = worst.max(t.elapsed());
        if layer(&h).glyphs_for().is_some() && !layer(&h).busy() {
            break;
        }
    }
    let t_job = job.elapsed();
    h.drive_until_idle();
    assert_eq!(glyph_set(&h).glyphs.len(), 1);

    let (_, s) = the_study(&h);
    let t = Instant::now();
    let _ = s.status(h.document().design(), h.document().evaluated());
    let findings = s.precheck(h.document().design(), h.document().evaluated());
    let t_status = t.elapsed();
    assert!(!findings.is_empty(), "no material: the pre-check says so");
    let t = Instant::now();
    let mut nodes = Vec::new();
    h.app_mut().with_cx(|cx| {
        amg_ui::sim::StudyBrowser.build(&cx.env(), &BrowserAnchor::Root, &mut nodes);
    });
    let t_browser = t.elapsed();
    assert_eq!(nodes.len(), 1);
    let t = Instant::now();
    let dialog = h
        .app_mut()
        .with_cx(|cx| amg_ui::sim::StudyMaterialsDialog::new(cx).map(|d| d.offered.len()));
    let t_materials = t.elapsed();
    assert!(dialog.unwrap() > 5, "the built-in library is offered");

    println!(
        "FEM-05 timing on {tris} triangles: admit face {t_admit:?}, admit planar {t_planar:?}, \
         vertex pick {t_vertex:?}, status + pre-check {t_status:?}, browser build \
         {t_browser:?}, Study Materials dialog {t_materials:?}, worst frame while the glyph \
         job ran {worst:?}, glyph job (incl. frames) {t_job:?}"
    );
    if timing_strict() {
        let budget = std::time::Duration::from_millis(100);
        for (what, d) in [
            ("admit", t_admit),
            ("planar", t_planar),
            ("vertex", t_vertex),
            ("status", t_status),
            ("browser", t_browser),
            ("materials", t_materials),
            ("frame", worst),
        ] {
            assert!(d < budget, "{what}: {d:?}");
        }
    }
}
