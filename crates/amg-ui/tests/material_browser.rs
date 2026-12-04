//! MAT-03: the material browser in the real app (`AppHarness`, kittest).
//!
//! The Done-when's manual test script as kittests:
//! - assign PLA to 2 selected bodies ("Assign to selection"), undo / redo;
//! - drag Ti-6Al-4V onto a third body in the viewport, undo / redo;
//!   also onto a real OCCT solid (Solid ▸ Box) with the `occt` feature;
//! - drop a material onto a body row of the browser tree (mesh and solid bodies), undo;
//! - the drift badge appears after the library file was edited (reload button and window
//!   focus), "Update from library" replaces the copy, undo brings the badge back;
//! - the panel draws in < 2 ms per frame with 5000 materials, and searches only when the
//!   input changes;
//! - every action is one undo step (each test compares the design before and after undo).
//!
//! Plus: the property sheet in display units with provenance tooltips and estimate glyphs,
//! filters, "Remove unused materials", the appearance colours in the viewport, and the
//! command placements.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stderr,
    missing_docs,
    reason = "test code"
)]

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Point3, Vec3};
use amg_doc::stub::Shape;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, Design, Evaluated,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_materials::{
    Library, LibraryMeta, LibrarySet, Material, MaterialId, builtin, default_material_id,
};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::browser::NodeKey;
use amg_ui::command::Placement;
use amg_ui::marking::{ContextTarget, context_menu_commands};
use amg_ui::materials::panel::{BrowserStats, IN_DESIGN_SUFFIX, MaterialBrowser, stats};
use amg_ui::materials::{MATERIALS_PANEL, PHYSICAL_MATERIAL_CMD, libs};
use amg_ui::panel::Panel;
use amg_ui::pick::PickTarget;
use amg_ui::search::{Recency, SearchIndex};
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{Queryable, by};
use egui::accesskit::Role;
use serde::{Deserialize, Serialize};

// ---- fixtures ---------------------------------------------------------------------------------

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

/// A mesh body from [`MESHES`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Mat03Mesh {
    key: usize,
}

impl amg_doc::Feature for Mat03Mesh {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let m = Arc::clone(&MESHES.lock().unwrap()[self.key]);
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(m),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Mat03Mesh, "uitest.mat03_mesh", version = 1);

/// A solid body without a B-rep shape (no OCCT needed): listed in the browser tree, not drawn.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Mat03Solid;

impl amg_doc::Feature for Mat03Solid {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Solid(Shape::new()),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Mat03Solid, "uitest.mat03_solid", version = 1);

fn link() {
    amg_features::mesh::link();
    amg_features::io::link();
}

fn add_feature(h: &mut AppHarness, feature: FeatureBox) -> BodyId {
    link();
    let before: Vec<BodyId> = h
        .document()
        .evaluated()
        .bodies()
        .map(|(id, _)| id)
        .collect();
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Body".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature,
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    let ev: &Evaluated = h.document().evaluated();
    ev.bodies()
        .map(|(id, _)| id)
        .find(|id| !before.contains(id))
        .expect("a new body")
}

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    add_feature(h, FeatureBox::new(Mat03Mesh { key }))
}

/// An axis-aligned cube with outward, counter-clockwise triangles.
fn cube(min: Point3, s: f64) -> IndexedMesh {
    let v = (0..8)
        .map(|i| {
            min + Vec3::new(
                f64::from(i & 1),
                f64::from((i >> 1) & 1),
                f64::from((i >> 2) & 1),
            ) * s
        })
        .collect();
    let t = vec![
        [0, 2, 3],
        [0, 3, 1],
        [4, 5, 7],
        [4, 7, 6],
        [0, 1, 5],
        [0, 5, 4],
        [2, 6, 7],
        [2, 7, 3],
        [0, 4, 6],
        [0, 6, 2],
        [1, 3, 7],
        [1, 7, 5],
    ];
    IndexedMesh::new(v, t).unwrap()
}

/// Three 10 mm cubes along X (centres at x = 5, 25, 45).
fn three_cubes(h: &mut AppHarness) -> [BodyId; 3] {
    [0.0, 20.0, 40.0].map(|x| add_mesh(h, cube(Point3::new(x, 0.0, 0.0), 10.0)))
}

fn select(h: &mut AppHarness, bodies: &[BodyId]) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    for &body in bodies {
        sel.add(
            SelItem::from_target(PickTarget::Body {
                body,
                instance: 0,
                sub: None,
            })
            .unwrap(),
        );
    }
}

fn id(s: &str) -> MaterialId {
    MaterialId::parse(s).unwrap()
}

fn body_material(h: &AppHarness, body: BodyId) -> Option<MaterialId> {
    h.document()
        .design()
        .body_material(body)
        .map(|m| m.id.clone())
}

/// The authored state that an assignment touches: the material and appearance tables and the
/// body properties (undo must restore exactly this).
fn material_state(d: &Design) -> String {
    let mats: Vec<String> = d
        .materials()
        .map(|m| format!("{}@{}", m.id, m.revision))
        .collect();
    let apps: Vec<String> = d.appearances().map(|a| a.id.to_string()).collect();
    let props: Vec<String> = d
        .explicit_body_props()
        .map(|(b, p)| format!("{b:?}:{:?}:{:?}", p.material, p.appearance))
        .collect();
    format!("{mats:?} {apps:?} {props:?}")
}

fn undo(h: &mut AppHarness) {
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
}

fn redo(h: &mut AppHarness) {
    let doc = h.app().active_document().id;
    h.app_mut().request_redo(doc);
    h.drive_until_idle();
}

fn undo_label(h: &AppHarness) -> Option<String> {
    h.document().undo_label().map(str::to_owned)
}

// ---- panel helpers ------------------------------------------------------------------------------

/// A fresh, empty user library folder (only this test process uses it; nextest runs each test
/// in its own process).
fn user_dir(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("mat03-{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    libs::set_user_library_dir(Some(dir.clone()));
    dir
}

fn panel_stats(h: &mut AppHarness) -> BrowserStats {
    stats(&h.kittest().ctx).expect("the material browser was drawn")
}

/// Opens the panel and waits until the user libraries loaded.
fn open(h: &mut AppHarness) {
    h.run_command(PHYSICAL_MATERIAL_CMD);
    h.drive_until_idle();
    wait_loaded(h, 1);
}

fn wait_loaded(h: &mut AppHarness, loads: u64) {
    let start = Instant::now();
    loop {
        h.kittest().step();
        if let Some(s) = stats(&h.kittest().ctx)
            && s.loads >= loads
            && !s.loading
        {
            h.drive_until_idle();
            return;
        }
        assert!(
            start.elapsed() < Duration::from_secs(20),
            "the libraries did not load: {:?}",
            stats(&h.kittest().ctx)
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn shown(h: &mut AppHarness, text: &str) -> bool {
    h.kittest().step();
    h.kittest()
        .query_all_by_label_contains(text)
        .next()
        .is_some()
}

/// The list row of a material (the widest node with this exact label: rows span the panel).
fn row_rect(h: &mut AppHarness, label: &str) -> egui::Rect {
    h.kittest().step();
    let rects: Vec<egui::Rect> = h
        .kittest()
        .query_all_by_label(label)
        .map(|n| n.rect())
        .collect();
    rects
        .into_iter()
        .max_by(|a, b| a.width().total_cmp(&b.width()))
        .unwrap_or_else(|| panic!("no row {label:?}"))
}

fn click_row(h: &mut AppHarness, label: &str) {
    let r = row_rect(h, label);
    h.click_at(
        r.left_center() + egui::vec2(40.0, 0.0),
        egui::PointerButton::Primary,
        egui::Modifiers::NONE,
    );
    h.drive_until_idle();
}

/// The detail line of a material row (its accessible value: family, process, body count).
fn row_detail(h: &mut AppHarness, label: &str) -> String {
    h.kittest().step();
    h.kittest()
        .query_all_by_label(label)
        .filter_map(|n| n.value())
        .max_by_key(String::len)
        .unwrap_or_else(|| panic!("no row {label:?}"))
}

/// Types `text` into the search field (cleared first) the way a user does, and leaves the
/// field with Enter (a focused field blinks its cursor, so the app never goes idle).
fn search(h: &mut AppHarness, text: &str) {
    h.kittest().step();
    if h.kittest().query_by_label("Clear search").is_some() {
        h.kittest().get_by_label("Clear search").click();
        h.kittest().step();
    }
    if !text.is_empty() {
        h.kittest().get_by_label("Search materials").click();
        h.kittest().step();
        h.kittest().get_by_label("Search materials").type_text(text);
        h.kittest().step();
        h.kittest().key_press(egui::Key::Enter);
        h.kittest().step();
    }
    h.drive_until_idle();
}

/// Clicks the combo box showing `value`, then the entry `pick`.
fn choose(h: &mut AppHarness, value: &str, pick: &str) {
    h.kittest().step();
    let combos: Vec<Option<String>> = h
        .kittest()
        .query_all(by().role(Role::ComboBox))
        .map(|n| n.value())
        .collect();
    assert!(
        combos.iter().any(|c| c.as_deref() == Some(value)),
        "no combo box {value:?}: {combos:?}"
    );
    h.kittest()
        .get(by().role(Role::ComboBox).value(value))
        .click();
    h.kittest().step();
    h.kittest().step();
    click_label(h, pick);
}

/// Clicks the widget labelled `label`, scrolled into view first (the sheet is a scroll area).
fn click_label(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).scroll_to_me();
    // Scrolling is animated and starts a frame later: wait until the target has not moved
    // for a few frames.
    let mut last = egui::Rect::NOTHING;
    let mut still = 0;
    for _ in 0..60 {
        h.kittest().step();
        let r = h.kittest().get_by_label(label).rect();
        still = if r == last { still + 1 } else { 0 };
        last = r;
        if still >= 4 {
            break;
        }
    }
    h.kittest().get_by_label(label).click();
    h.kittest().step();
    h.drive_until_idle();
}

/// Drags the row `label` to `to`, hovering there until the hover pick settled, and releases.
fn drag_row_to(h: &mut AppHarness, label: &str, to: egui::Pos2) {
    let from = row_rect(h, label).left_center() + egui::vec2(40.0, 0.0);
    h.hover_at(from);
    h.button(
        from,
        egui::PointerButton::Primary,
        true,
        egui::Modifiers::NONE,
    );
    for i in 1..=12 {
        let t = i as f32 / 12.0;
        h.hover_at(from + (to - from) * t);
    }
    // Small moves over the target so the hover pick runs and lands.
    for d in [1.0, -1.0, 0.5, 0.0] {
        h.hover_at(to + egui::vec2(d, 0.0));
        h.drive_until_idle();
    }
    h.button(
        to,
        egui::PointerButton::Primary,
        false,
        egui::Modifiers::NONE,
    );
    h.drive_until_idle();
}

/// A user library file with `materials` (ids re-keyed into `lib_id`), saved in `dir`.
fn write_library(
    dir: &std::path::Path,
    lib_id: &str,
    name: &str,
    materials: Vec<Material>,
) -> PathBuf {
    let mut lib = Library::new(LibraryMeta {
        id: lib_id.into(),
        name: name.into(),
        version: "1".into(),
        data_licence: None,
        description: None,
    });
    for m in materials {
        lib.upsert_material(m).unwrap();
    }
    let path = dir.join(format!("{lib_id}.toml"));
    lib.set_path(&path);
    lib.save().unwrap();
    path
}

/// The built-in PLA under another id and name.
fn pla_as(lib: &str, local: &str, name: &str) -> Material {
    let mut m = (**builtin().material(&default_material_id()).unwrap()).clone();
    m.id = MaterialId::new(lib, local).unwrap();
    m.name = name.into();
    m
}

// ---- command --------------------------------------------------------------------------------------

#[test]
fn physical_material_is_in_solid_and_mesh_modify_search_and_body_menus() {
    user_dir("command");
    let mut h = AppHarness::new();
    {
        let reg = h.app().registry();
        let def = reg.command(PHYSICAL_MATERIAL_CMD).expect("registered");
        let groups: Vec<&str> = def
            .placements
            .iter()
            .filter_map(|p| match p {
                Placement::Toolbar { group, .. } => Some(group.0),
                _ => None,
            })
            .collect();
        assert_eq!(groups, ["design.solid.modify", "mesh.modify"]);
        assert!(reg.panel(MATERIALS_PANEL).is_some());
        let index = SearchIndex::build(reg);
        for q in ["Physical Material", "material", "density"] {
            assert!(
                index
                    .search(q, &Recency::new())
                    .iter()
                    .any(|x| x.id == PHYSICAL_MATERIAL_CMD),
                "search {q}"
            );
        }
    }
    let body = add_mesh(&mut h, cube(Point3::ZERO, 10.0));
    let item = SelItem::from_target(PickTarget::Body {
        body,
        instance: 0,
        sub: None,
    })
    .unwrap();
    let viewport = h.app_mut().with_cx(|cx| {
        let env = cx.env();
        context_menu_commands(cx.registry(), &env, &ContextTarget::Viewport(Some(&item)))
    });
    assert!(viewport.contains(&PHYSICAL_MATERIAL_CMD), "{viewport:?}");
    let key = NodeKey::owned(format!("body/{}:{}", body.origin.0, body.slot));
    let row = h.app_mut().with_cx(|cx| {
        let env = cx.env();
        context_menu_commands(cx.registry(), &env, &ContextTarget::Browser(&key))
    });
    assert!(row.contains(&PHYSICAL_MATERIAL_CMD), "{row:?}");
    let empty = h.app_mut().with_cx(|cx| {
        let env = cx.env();
        context_menu_commands(cx.registry(), &env, &ContextTarget::Viewport(None))
    });
    assert!(!empty.contains(&PHYSICAL_MATERIAL_CMD));
    // The command opens the panel with its sections.
    open(&mut h);
    assert!(shown(&mut h, "In this design"));
    assert!(shown(&mut h, "Built-in"));
    assert!(shown(&mut h, "No materials assigned yet"));
    assert!(shown(&mut h, "PLA (FFF printed)"));
    // The list is virtualised: rows further down show once searched (or scrolled) for.
    search(&mut h, "Ti-6Al-4V");
    assert!(shown(&mut h, "Ti-6Al-4V (LPBF)"));
    assert!(shown(&mut h, "Ti-6Al-4V Grade 5 (wrought)"));
    assert!(!shown(&mut h, "PLA (FFF printed)"));
}

// ---- manual test script, step 1: assign to the selection -----------------------------------

#[test]
fn assign_pla_to_two_selected_bodies_is_one_undo_step() {
    user_dir("assign");
    let mut h = AppHarness::new();
    let [a, b, c] = three_cubes(&mut h);
    open(&mut h);
    select(&mut h, &[a, b]);
    h.drive_until_idle();
    assert!(shown(&mut h, "2 bodies selected"));
    click_row(&mut h, "PLA (FFF printed)");
    let before = material_state(h.document().design());
    click_label(&mut h, "Assign to selection");
    let pla = default_material_id();
    assert_eq!(body_material(&h, a), Some(pla.clone()));
    assert_eq!(body_material(&h, b), Some(pla.clone()));
    assert_eq!(body_material(&h, c), None);
    assert_eq!(
        undo_label(&h).as_deref(),
        Some("Physical Material: PLA (FFF printed)")
    );
    // The design copy and its default appearance came along.
    assert!(h.document().design().material(&pla).is_some());
    assert!(h.document().design().body_appearance(a).is_some());
    let after = material_state(h.document().design());
    // "In this design" lists it with its body count.
    assert!(shown(
        &mut h,
        &format!("PLA (FFF printed){IN_DESIGN_SUFFIX}")
    ));
    assert!(
        row_detail(&mut h, &format!("PLA (FFF printed){IN_DESIGN_SUFFIX}")).ends_with("2 bodies"),
        "{}",
        row_detail(&mut h, &format!("PLA (FFF printed){IN_DESIGN_SUFFIX}"))
    );

    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );
    assert_eq!(body_material(&h, a), None);
    assert!(shown(&mut h, "No materials assigned yet"));
    redo(&mut h);
    assert_eq!(material_state(h.document().design()), after);
}

#[test]
fn assign_is_disabled_without_a_selection_or_a_material() {
    user_dir("disabled");
    let mut h = AppHarness::new();
    let [a, ..] = three_cubes(&mut h);
    open(&mut h);
    let before = material_state(h.document().design());
    // No material picked yet: clicking does nothing.
    select(&mut h, &[a]);
    click_label(&mut h, "Assign to selection");
    assert_eq!(material_state(h.document().design()), before);
    // A material but no bodies.
    click_row(&mut h, "PETG (FFF printed)");
    select(&mut h, &[]);
    h.drive_until_idle();
    click_label(&mut h, "Assign to selection");
    assert_eq!(material_state(h.document().design()), before);
    assert!(shown(&mut h, "No bodies selected"));
}

// ---- manual test script, step 2: drag onto a viewport body ---------------------------------------

#[test]
fn drag_ti6al4v_onto_a_body_in_the_viewport_is_one_undo_step() {
    user_dir("viewport");
    let mut h = AppHarness::new();
    let [a, b, c] = three_cubes(&mut h);
    open(&mut h);
    // Step 1 of the script first: PLA on the first two.
    select(&mut h, &[a, b]);
    click_row(&mut h, "PLA (FFF printed)");
    click_label(&mut h, "Assign to selection");
    select(&mut h, &[]);
    h.drive_until_idle();
    let before = material_state(h.document().design());

    let target = h.world_to_screen(Point3::new(45.0, 5.0, 5.0));
    let view = h.camera_view().rect;
    assert!(
        view.contains(target),
        "the third cube is in view: {target:?} {view:?}"
    );
    search(&mut h, "Ti-6Al-4V (LPBF)");
    drag_row_to(&mut h, "Ti-6Al-4V (LPBF)", target);
    let ti = id("amg.builtin/ti6al4v.lpbf");
    assert_eq!(
        body_material(&h, c),
        Some(ti.clone()),
        "dropped on the third body"
    );
    assert_eq!(body_material(&h, a), Some(default_material_id()));
    assert_eq!(body_material(&h, b), Some(default_material_id()));
    assert_eq!(
        undo_label(&h).as_deref(),
        Some("Physical Material: Ti-6Al-4V (LPBF)")
    );
    let after = material_state(h.document().design());
    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );
    redo(&mut h);
    assert_eq!(material_state(h.document().design()), after);
    assert_eq!(body_material(&h, c), Some(ti));
}

#[test]
fn a_drop_on_empty_space_or_on_the_panel_assigns_nothing() {
    user_dir("miss");
    let mut h = AppHarness::new();
    three_cubes(&mut h);
    open(&mut h);
    let before = material_state(h.document().design());
    let view = h.camera_view().rect;
    // Far above the cubes: empty background.
    drag_row_to(
        &mut h,
        "PETG (FFF printed)",
        view.center_top() + egui::vec2(0.0, 30.0),
    );
    assert_eq!(material_state(h.document().design()), before);
    // Back onto the panel.
    let other = row_rect(&mut h, "ABS (FFF printed)").center();
    drag_row_to(&mut h, "PETG (FFF printed)", other);
    assert_eq!(material_state(h.document().design()), before);
}

// ---- drop on browser-tree rows (mesh and solid bodies) -------------------------------------------

#[test]
fn dropping_on_browser_tree_body_rows_assigns_mesh_and_solid_bodies() {
    user_dir("tree");
    let mut h = AppHarness::new();
    let mesh = add_mesh(&mut h, cube(Point3::ZERO, 10.0));
    let solid = add_feature(&mut h, FeatureBox::new(Mat03Solid));
    let root = h.document().design().root();
    h.app_mut()
        .browser_mut()
        .set_expanded(&NodeKey::owned(format!("bodies/{}", root.0)), true);
    open(&mut h);
    let labels: Vec<String> = h
        .app()
        .browser()
        .row_labels()
        .iter()
        .map(|s| (*s).to_owned())
        .collect();
    assert!(labels.contains(&"Body1".to_owned()), "{labels:?}");
    assert!(labels.contains(&"Body2".to_owned()), "{labels:?}");

    let before = material_state(h.document().design());
    let row = row_rect(&mut h, "Body1").center();
    drag_row_to(&mut h, "PETG (FFF printed)", row);
    assert_eq!(body_material(&h, mesh), Some(id("amg.builtin/petg.fff")));
    assert_eq!(body_material(&h, solid), None);
    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );

    // The solid body (no display needed for the tree).
    let row = row_rect(&mut h, "Body2").center();
    drag_row_to(&mut h, "Aluminium 6061-T6", row);
    assert_eq!(
        body_material(&h, solid),
        Some(id("amg.builtin/aluminium.6061-t6"))
    );
    assert_eq!(body_material(&h, mesh), None);
    // And "Assign to selection" on a solid.
    select(&mut h, &[solid]);
    click_row(&mut h, "Stainless steel 316L (LPBF)");
    click_label(&mut h, "Assign to selection");
    assert_eq!(body_material(&h, solid), Some(id("amg.builtin/316l.lpbf")));
}

// ---- manual test script, step 3: drift badge after editing the library file -----------------------

#[test]
fn the_drift_badge_appears_after_the_library_file_changed_and_update_is_undoable() {
    let dir = user_dir("drift");
    let path = write_library(
        &dir,
        "user.shop",
        "Shop materials",
        vec![pla_as("user.shop", "pla-house", "House PLA")],
    );
    let mut h = AppHarness::new();
    let [a, ..] = three_cubes(&mut h);
    open(&mut h);
    search(&mut h, "House PLA");
    assert!(shown(&mut h, "Shop materials"), "the user library section");
    select(&mut h, &[a]);
    click_row(&mut h, "House PLA");
    click_label(&mut h, "Assign to selection");
    let mid = id("user.shop/pla-house");
    assert_eq!(body_material(&h, a), Some(mid.clone()));
    assert!(
        !shown(&mut h, "Update from library: House PLA"),
        "up to date"
    );

    // Edit the library file (another density: revision 2).
    let mut lib = Library::load(&path).unwrap();
    let mut m = (**lib.material(&mid).unwrap()).clone();
    m.density = amg_core::units::Density::g_per_cm3(1.30);
    lib.upsert_material(m).unwrap();
    lib.save().unwrap();
    assert_eq!(lib.material(&mid).unwrap().revision, 2);

    // "Reload libraries" (a job: spinner while it runs).
    click_label(&mut h, "Reload libraries");
    wait_loaded(&mut h, 2);
    assert!(
        shown(&mut h, "Update from library: House PLA"),
        "drift badge"
    );
    let before = material_state(h.document().design());

    click_label(&mut h, "Update from library: House PLA");
    let copy = h.document().design().material(&mid).unwrap().clone();
    assert_eq!(copy.revision, 2);
    assert_eq!(copy.density, amg_core::units::Density::g_per_cm3(1.30));
    assert!(!shown(&mut h, "Update from library: House PLA"));
    assert_eq!(
        undo_label(&h).as_deref(),
        Some("Update from library: House PLA")
    );
    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );
    assert_eq!(h.document().design().material(&mid).unwrap().revision, 1);
    assert!(
        shown(&mut h, "Update from library: House PLA"),
        "badge back"
    );

    // Coming back to the window reloads too: a third revision shows without a click.
    let mut m = (**lib.material(&mid).unwrap()).clone();
    m.density = amg_core::units::Density::g_per_cm3(1.31);
    lib.upsert_material(m).unwrap();
    lib.save().unwrap();
    h.kittest().input_mut().focused = false;
    h.kittest().step();
    h.kittest().input_mut().focused = true;
    h.kittest().step();
    wait_loaded(&mut h, 3);
    click_row(&mut h, &format!("House PLA{IN_DESIGN_SUFFIX}"));
    assert!(shown(
        &mut h,
        "The library has a newer revision (3; this design: 1)"
    ));
}

#[test]
fn a_locally_modified_copy_asks_before_update() {
    let dir = user_dir("local");
    write_library(
        &dir,
        "user.shop",
        "Shop materials",
        vec![pla_as("user.shop", "pla-house", "House PLA")],
    );
    let mut h = AppHarness::new();
    let [a, ..] = three_cubes(&mut h);
    open(&mut h);
    search(&mut h, "House PLA");
    select(&mut h, &[a]);
    click_row(&mut h, "House PLA");
    click_label(&mut h, "Assign to selection");
    // Edit the design's copy (same revision, other values) through a command.
    let mid = id("user.shop/pla-house");
    let mut copy = (**h.document().design().material(&mid).unwrap()).clone();
    copy.density = amg_core::units::Density::g_per_cm3(1.5);
    h.app_mut().submit(CommitBatch {
        label: "Edit".into(),
        commands: vec![Command::SetMaterial {
            material: Arc::new(copy),
        }],
    });
    h.drive_until_idle();
    assert!(
        shown(&mut h, "Update from library: House PLA"),
        "Edited badge"
    );
    let before = material_state(h.document().design());
    click_label(&mut h, "Update from library: House PLA");
    // Nothing changed yet: the sheet asks first.
    assert_eq!(material_state(h.document().design()), before);
    assert!(shown(&mut h, "Updating discards this design's changes."));
    click_label(&mut h, "Discard changes and update");
    let copy = h.document().design().material(&mid).unwrap().clone();
    assert_eq!(copy.density, amg_core::units::Density::g_per_cm3(1.24));
    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );
}

// ---- search and filters, frame cost with 5000 materials -----------------------------------------

/// 5000 generated materials in one user library (copies of the built-in PLA).
fn bulk_library(dir: &std::path::Path) {
    let materials = (0..5000)
        .map(|i| {
            pla_as(
                "user.bulk",
                &format!("m{i:04}"),
                &format!("Bulk material {i:04}"),
            )
        })
        .collect();
    write_library(dir, "user.bulk", "Bulk", materials);
}

#[test]
fn search_runs_only_on_input_change_with_5000_materials() {
    let dir = user_dir("bulk");
    bulk_library(&dir);
    let mut h = AppHarness::new();
    let [a, b, _] = three_cubes(&mut h);
    open(&mut h);
    let s0 = panel_stats(&mut h);
    assert!(s0.materials >= 5017, "{s0:?}");
    let searches = s0.searches;
    // Idle frames, pointer moves, selection and document changes do not search again.
    for i in 0..30 {
        h.hover_at(egui::pos2(300.0 + i as f32, 300.0));
    }
    select(&mut h, &[a, b]);
    h.drive_until_idle();
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Param".into(),
        commands: vec![Command::RenameComponent {
            id: root,
            name: "Renamed".into(),
        }],
    });
    h.drive_until_idle();
    let s1 = panel_stats(&mut h);
    assert_eq!(s1.searches, searches, "no input change, no search");
    assert!(
        s1.design_rebuilds > s0.design_rebuilds,
        "the design section follows edits"
    );

    // Typing searches once per change.
    search(&mut h, "bulk material 004");
    let s2 = panel_stats(&mut h);
    assert_eq!(s2.searches, searches + 1, "{s2:?}");
    assert_eq!(s2.materials, 10, "Bulk material 0040..0049");
    for _ in 0..10 {
        h.kittest().step();
    }
    assert_eq!(panel_stats(&mut h).searches, searches + 1);
    search(&mut h, "");
    assert_eq!(
        panel_stats(&mut h).searches,
        searches + 2,
        "clearing is one more"
    );
    assert!(panel_stats(&mut h).materials >= 5017);
}

#[test]
fn filters_narrow_the_list() {
    user_dir("filters");
    let mut h = AppHarness::new();
    open(&mut h);
    let all = panel_stats(&mut h).materials;
    assert_eq!(all, 17, "the built-in library");
    choose(&mut h, "All processes", "Powder bed fusion, metal (LPBF)");
    assert_eq!(
        panel_stats(&mut h).materials,
        3,
        "Ti64, AlSi10Mg, 316L LPBF"
    );
    assert!(shown(&mut h, "AlSi10Mg (LPBF)"));
    assert!(!shown(&mut h, "PLA (FFF printed)"));
    choose(&mut h, "LPBF", "All processes");
    assert_eq!(panel_stats(&mut h).materials, all);
    choose(&mut h, "All categories", "Photopolymer");
    assert_eq!(panel_stats(&mut h).materials, 2, "the two resins");
    choose(&mut h, "Photopolymer", "All categories");
    assert_eq!(panel_stats(&mut h).materials, all);
}

/// Done-when: the panel draws in < 2 ms per frame with 5000 materials (the panel alone, like
/// the UI-07 browser bench; release-like `test` profile). The budget is asserted under
/// `AMG_STRICT_TIMING=1`; the numbers are printed (`--no-capture`).
#[test]
fn timing_panel_frame_with_5000_materials() {
    let dir = user_dir("timing");
    bulk_library(&dir);
    let mut set = LibrarySet::builtin_only();
    let t = Instant::now();
    assert!(set.load_user_dir(&dir).is_empty());
    // BUSY FEEDBACK: this is what the "Loading material libraries" job does off the UI thread.
    eprintln!("loading the 5000-material user library: {:?}", t.elapsed());
    let mut panel = MaterialBrowser::with_libraries(set);
    panel.select_library_material(&default_material_id());
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let ctx = egui::Context::default();
    let frame = |panel: &mut MaterialBrowser, h: &mut AppHarness| {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(320.0, 900.0),
            )),
            ..egui::RawInput::default()
        };
        let mut out = ctx.run_ui(input, |ui| h.app_mut().with_cx(|cx| panel.ui(ui, cx)));
        out.textures_delta.clear();
    };
    for _ in 0..3 {
        frame(&mut panel, &mut h);
    }
    assert!(panel.row_count() > 5000, "{}", panel.row_count());
    let searches = panel.searches();
    let mut times: Vec<Duration> = (0..200)
        .map(|_| {
            let t = Instant::now();
            frame(&mut panel, &mut h);
            t.elapsed()
        })
        .collect();
    times.sort();
    let median = times[times.len() / 2];
    let p95 = times[times.len() * 95 / 100];
    eprintln!(
        "material browser frame, {} rows: median {median:?}, p95 {p95:?}, max {:?}",
        panel.row_count(),
        times[times.len() - 1]
    );
    assert_eq!(panel.searches(), searches, "steady frames never search");
    // A keystroke: the frame that searches all 5021 materials again.
    let mut typed: Vec<Duration> = (0..50)
        .map(|i| {
            panel.set_search_text(if i % 2 == 0 {
                "bulk material 1"
            } else {
                "bulk"
            });
            let t = Instant::now();
            frame(&mut panel, &mut h);
            t.elapsed()
        })
        .collect();
    typed.sort();
    assert_eq!(panel.searches(), searches + 50, "one search per change");
    eprintln!(
        "material browser frame with a search: median {:?}, max {:?}",
        typed[typed.len() / 2],
        typed[typed.len() - 1]
    );
    if std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1") {
        assert!(
            median < Duration::from_millis(2),
            "median {median:?} ≥ 2 ms"
        );
    }
}

// ---- property sheet ------------------------------------------------------------------------------

#[test]
fn the_sheet_shows_display_units_provenance_and_estimates() {
    user_dir("sheet");
    let mut h = AppHarness::new();
    open(&mut h);
    click_row(&mut h, "PLA (FFF printed)");
    assert!(shown(&mut h, "1.24 g/cm³"));
    assert!(shown(&mut h, "2.68 GPa"));
    assert!(shown(&mut h, "39 MPa"));
    assert!(shown(&mut h, "60 °C"));
    // The provenance tooltip of a value.
    h.kittest()
        .ctx
        .global_style_mut(|s| s.interaction.tooltip_delay = 0.0);
    h.kittest().get_by_label("2.68 GPa").scroll_to_me();
    for _ in 0..4 {
        h.kittest().step();
    }
    h.kittest().get_by_label("2.68 GPa").hover();
    let mut steps = 0;
    while !shown(
        &mut h,
        "Source: Bambu Filament Technical Data Sheet: PLA Basic",
    ) {
        steps += 1;
        assert!(steps < 40, "no tooltip");
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(shown(&mut h, "Specimen: XYZ (in the layer plane)"));
    assert!(shown(&mut h, "Standard: ISO 527"));
    assert!(
        !shown(&mut h, "Estimate: Poisson's ratio"),
        "PLA ν is cited"
    );
    // An estimate gets a warning glyph.
    search(&mut h, "Ti-6Al-4V (LPBF)");
    click_row(&mut h, "Ti-6Al-4V (LPBF)");
    assert!(shown(&mut h, "Estimate: Poisson's ratio"));
}

#[test]
fn an_inch_design_shows_ksi_and_fahrenheit() {
    user_dir("inch");
    let mut h = AppHarness::new();
    h.drive_until_idle();
    h.app_mut().submit(CommitBatch {
        label: "Units".into(),
        commands: vec![Command::SetDesignMeta {
            name: None,
            default_units: Some(amg_doc::UnitPrefs {
                length: amg_core::LengthUnit::Inch,
            }),
        }],
    });
    h.drive_until_idle();
    open(&mut h);
    click_row(&mut h, "PLA (FFF printed)");
    assert!(shown(&mut h, "ksi"));
    assert!(shown(&mut h, "140 °F"));
}

// ---- remove unused, appearance colours -------------------------------------------------------------

#[test]
fn remove_unused_materials_is_one_undo_step() {
    user_dir("unused");
    let mut h = AppHarness::new();
    let [a, ..] = three_cubes(&mut h);
    open(&mut h);
    select(&mut h, &[a]);
    click_row(&mut h, "PLA (FFF printed)");
    click_label(&mut h, "Assign to selection");
    click_row(&mut h, "PETG (FFF printed)");
    click_label(&mut h, "Assign to selection");
    assert_eq!(
        h.document().design().materials().count(),
        2,
        "PLA stays as a copy"
    );
    assert_eq!(
        row_detail(&mut h, &format!("PLA (FFF printed){IN_DESIGN_SUFFIX}")),
        "unused"
    );
    let before = material_state(h.document().design());
    let header = row_rect(&mut h, "In this design").center();
    h.click_at(
        header,
        egui::PointerButton::Secondary,
        egui::Modifiers::NONE,
    );
    h.drive_until_idle();
    click_label(&mut h, "Remove unused materials");
    let ids: Vec<MaterialId> = h
        .document()
        .design()
        .materials()
        .map(|m| m.id.clone())
        .collect();
    assert_eq!(ids, [id("amg.builtin/petg.fff")]);
    undo(&mut h);
    assert_eq!(
        material_state(h.document().design()),
        before,
        "one undo step"
    );
}

#[test]
fn assigned_bodies_show_their_appearance_colour_until_component_colours_are_on() {
    user_dir("tint");
    let mut h = AppHarness::new();
    let [a, b, c] = three_cubes(&mut h);
    assert!(h.scene().body_tints().is_none(), "no appearances, no tints");
    open(&mut h);
    select(&mut h, &[a, b]);
    click_row(&mut h, "PETG (FFF printed)");
    click_label(&mut h, "Assign to selection");
    let tints = h.scene().body_tints().cloned().expect("tints");
    let blue = h
        .document()
        .design()
        .body_appearance(a)
        .unwrap()
        .base_color
        .to_linear_f32();
    assert_eq!(tints.get(&a), Some(&[blue[0], blue[1], blue[2]]));
    assert!(tints.contains_key(&b));
    assert!(!tints.contains_key(&c));
    // INS-10 component colours win while they are on.
    h.run_command(amg_ui::inspect::colors::COMPONENT_COLORS_CMD);
    h.drive_until_idle();
    let comp = h.scene().body_tints().cloned().expect("component colours");
    assert!(comp.contains_key(&c), "component colours cover every body");
    h.run_command(amg_ui::inspect::colors::COMPONENT_COLORS_CMD);
    h.drive_until_idle();
    assert_eq!(h.scene().body_tints().cloned(), Some(tints));
    // Undo removes the colours.
    undo(&mut h);
    assert!(h.scene().body_tints().is_none());
}

/// The panel fits its dock slot: no widget of it (row badges, "Reload libraries", the
/// filters, the sheet) reaches past the window edge, with a material selected and a user
/// library section shown.
#[test]
fn the_panel_fits_the_window() {
    use amg_ui::testing::egui_kittest::kittest::NodeT as _;
    let dir = user_dir("fit");
    let edited = pla_as("user.shop", "pla-house", "House PLA");
    write_library(&dir, "user.shop", "Shop materials", vec![edited]);
    let mut h = AppHarness::new();
    let [a, ..] = three_cubes(&mut h);
    open(&mut h);
    search(&mut h, "House PLA");
    select(&mut h, &[a]);
    click_row(&mut h, "House PLA");
    click_label(&mut h, "Assign to selection");
    click_row(&mut h, &format!("House PLA{IN_DESIGN_SUFFIX}"));
    h.kittest().step();
    let width = f64::from(h.kittest().ctx.content_rect().width());
    let off: Vec<String> = h
        .kittest()
        .root()
        .children_recursive()
        .filter_map(|n| {
            let a = n.accesskit_node();
            let b = a.bounding_box()?;
            (b.x1 > width + 0.5).then(|| {
                format!(
                    "{:?} {:?} {:?} x1 = {}",
                    a.role(),
                    a.label().unwrap_or_default(),
                    a.value().unwrap_or_default(),
                    b.x1
                )
            })
        })
        .collect();
    assert!(
        off.is_empty(),
        "past the window edge:
{}",
        off.join(
            "
"
        )
    );
}

// ---- a real OCCT solid in the viewport ------------------------------------------------------

#[cfg(feature = "occt")]
mod occt_solid {
    use amg_doc::{Expr, ExprSrc};
    use amg_features::solid::{BoxPrim, OpTarget, PrimitiveFrame};

    use super::*;

    /// A real Solid ▸ Box feature: a 10 mm OCCT box with a corner at (`x`, 0, 0).
    fn add_box(h: &mut AppHarness, x: f64) -> BodyId {
        amg_features::solid::link();
        let mut frame = PrimitiveFrame::xy();
        frame.u = Expr::Inline(ExprSrc(format!("{x} mm")));
        add_feature(
            h,
            FeatureBox::new(BoxPrim::new(
                frame,
                ["10 mm", "10 mm", "10 mm"],
                OpTarget::default(),
            )),
        )
    }

    /// The manual script's step 2 on a B-rep body: drag Ti-6Al-4V onto an OCCT box in the
    /// viewport (the router's hover pick on the tessellated solid), one undo step.
    #[test]
    fn drag_ti6al4v_onto_an_occt_solid_in_the_viewport_is_one_undo_step() {
        user_dir("occt");
        let mut h = AppHarness::new();
        let a = add_mesh(&mut h, cube(Point3::ZERO, 10.0));
        let solid = add_box(&mut h, 40.0);
        let BodyGeom::Solid(shape) = &h.document().evaluated().body(solid).unwrap().geom else {
            panic!("the box is a solid body");
        };
        assert!(shape.brep().is_some(), "a real OCCT B-rep");
        assert_eq!(body_material(&h, solid), None);
        open(&mut h);
        let before = material_state(h.document().design());

        let target = h.world_to_screen(Point3::new(45.0, 5.0, 5.0));
        let view = h.camera_view().rect;
        assert!(
            view.contains(target),
            "the box is in view: {target:?} {view:?}"
        );
        search(&mut h, "Ti-6Al-4V (LPBF)");
        drag_row_to(&mut h, "Ti-6Al-4V (LPBF)", target);
        let ti = id("amg.builtin/ti6al4v.lpbf");
        assert_eq!(
            body_material(&h, solid),
            Some(ti.clone()),
            "dropped on the box"
        );
        assert_eq!(body_material(&h, a), None, "the mesh cube is untouched");
        assert_eq!(
            undo_label(&h).as_deref(),
            Some("Physical Material: Ti-6Al-4V (LPBF)")
        );
        let after = material_state(h.document().design());
        undo(&mut h);
        assert_eq!(
            material_state(h.document().design()),
            before,
            "one undo step"
        );
        assert_eq!(body_material(&h, solid), None);
        redo(&mut h);
        assert_eq!(material_state(h.document().design()), after);
        assert_eq!(body_material(&h, solid), Some(ti));
    }
}
