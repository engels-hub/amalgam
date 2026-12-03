//! UI-31 (S11): transparency controls on the real app (`AppHarness`, kittest, CPU scene backend
//! unless a test says GPU).
//!
//! - Done-when 1: a body to 40 % opacity and back through the Opacity Control dialog (one undo
//!   step each), per-occurrence opacity, ghosting a component, X-ray from the nav bar's Visual
//!   Style menu and from its command; the scene the adapter sends carries the alpha, the layer and
//!   (through the viewport backend) the x-ray style.
//! - Done-when 2: the overrides save and load through File ▸ Save As / Open with a byte-identical
//!   round trip; a file without them (every file older than UI-31) loads opaque, and so does a
//!   damaged record.
//! - Done-when 4: with nothing translucent the adapter sends no override, every instance is
//!   opaque on the model layer, idle frames send no scene op, and (GPU) the renderer skips the
//!   transparency pass for the scene the adapter built.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::cell::{Cell, RefCell};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3, Ray3, Transform, Vec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, ComponentId, Dependency, Design,
    Document, EntityRef, Feature, FeatureBox, FeatureError, FeatureOutput, OccurrenceId,
    RecomputeCtx, register_feature,
};
use amg_mesh::IndexedMesh;
use amg_render::egui_glue::{self, CameraAction};
use amg_render::nav::NavMode;
use amg_render::{Camera, Layer, ViewStyle};
use amg_ui::CommitBatch;
use amg_ui::command::CmdId;
use amg_ui::display::{
    self, DisplayLayer, DisplayTarget, GHOST_CMD, OPACITY_CMD, OpacityTool, XRAY_CMD, XRAY_FLAG,
};
use amg_ui::marking::{ContextTarget, context_menu_commands};
use amg_ui::pick::{PickMode, PickTarget};
use amg_ui::scene::{CpuSceneBackend, InstanceDesc, SceneAdapter};
use amg_ui::select::SelItem;
use amg_ui::testing::egui_kittest::kittest::{NodeT, Queryable};
use amg_ui::testing::{AppHarness, FakeFileDialog};
use amg_ui::viewport::{NullViewport, ViewportBackend, ViewportFrame};
use egui::{Modifiers, PointerButton};
use serde::{Deserialize, Serialize};

// ---- fixtures ---------------------------------------------------------------------------------

/// A 10 mm tetrahedron mesh body at x = 20 × `serial`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Tet {
    serial: u32,
}

fn tet_mesh(serial: u32) -> IndexedMesh {
    let x = 20.0 * f64::from(serial);
    let positions = vec![
        Point3::new(x, 0.0, 0.0),
        Point3::new(x + 10.0, 0.0, 0.0),
        Point3::new(x, 10.0, 0.0),
        Point3::new(x, 0.0, 10.0),
    ];
    let tris = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
    IndexedMesh::new(positions, tris).unwrap()
}

impl Feature for Tet {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(tet_mesh(self.serial))),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

register_feature!(Tet, "uitest.ui31_tet", version = 1);

fn harness() -> AppHarness {
    amg_features::mesh::link();
    let mut h = AppHarness::new();
    h.drive_until_idle();
    h
}

fn commit(h: &mut AppHarness, command: Command) {
    h.app_mut().submit(CommitBatch {
        label: "Fixture".into(),
        commands: vec![command],
    });
    h.drive_until_idle();
}

fn design(h: &AppHarness) -> &Design {
    h.document().design()
}

fn root(h: &AppHarness) -> ComponentId {
    design(h).root()
}

/// Adds a component `name` in `parent`; returns it and its occurrence.
fn component(h: &mut AppHarness, parent: ComponentId, name: &str) -> (ComponentId, OccurrenceId) {
    commit(
        h,
        Command::NewComponent {
            parent,
            name: name.into(),
            transform: Transform::IDENTITY,
        },
    );
    design(h)
        .occurrences()
        .find(|(_, o)| {
            design(h)
                .component(o.component)
                .is_some_and(|c| c.name == name)
        })
        .map(|(id, o)| (o.component, id))
        .expect("the new component")
}

/// Another occurrence of `component` in `parent`, moved by `dy` along Y.
fn place(h: &mut AppHarness, parent: ComponentId, component: ComponentId, dy: f64) -> OccurrenceId {
    let before: Vec<OccurrenceId> = design(h).occurrences().map(|(id, _)| id).collect();
    commit(
        h,
        Command::AddOccurrence {
            parent,
            component,
            transform: Transform::from_translation(Vec3::new(0.0, dy, 0.0)),
            name: None,
        },
    );
    design(h)
        .occurrences()
        .map(|(id, _)| id)
        .find(|id| !before.contains(id))
        .expect("the new occurrence")
}

fn tet(h: &mut AppHarness, context: ComponentId, serial: u32) -> BodyId {
    commit(
        h,
        Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Tet { serial }),
            context,
            name: None,
        },
    );
    h.document()
        .evaluated()
        .bodies()
        .map(|(id, _)| id)
        .max()
        .expect("a body")
}

fn undo_depth(h: &AppHarness) -> usize {
    h.document().history().stack().applied()
}

fn last_label(h: &AppHarness) -> String {
    let stack = h.document().history().stack();
    stack
        .entries()
        .nth(stack.applied() - 1)
        .expect("an undo entry")
        .label
        .clone()
}

fn undo(h: &mut AppHarness) {
    let id = h.app().active_document().id;
    h.app_mut().request_undo(id);
    h.drive_until_idle();
}

fn redo(h: &mut AppHarness) {
    let id = h.app().active_document().id;
    h.app_mut().request_redo(id);
    h.drive_until_idle();
}

fn select(h: &mut AppHarness, items: Vec<SelItem>) {
    h.app_mut().active_document_mut().selection.set(items);
    h.drive_until_idle();
}

fn body_item(body: BodyId, instance: u32) -> SelItem {
    SelItem::from_target(PickTarget::Body {
        body,
        instance,
        sub: None,
    })
    .unwrap()
}

fn occ_item(occ: OccurrenceId, body: BodyId) -> SelItem {
    SelItem {
        target: PickTarget::Occurrence(occ),
        entity: EntityRef::InContext {
            path: vec![occ],
            target: Box::new(EntityRef::Body(body)),
        },
    }
}

fn cpu(scene: &SceneAdapter) -> &CpuSceneBackend {
    scene
        .backend()
        .as_any()
        .downcast_ref::<CpuSceneBackend>()
        .expect("default backend")
}

/// What the adapter sent for every instance of `body`: occurrence path and description.
fn sent(h: &AppHarness, body: BodyId) -> Vec<(Vec<OccurrenceId>, InstanceDesc)> {
    let scene = h.scene();
    scene
        .pick_map()
        .instances_of(body)
        .into_iter()
        .map(|i| {
            let key = scene.pick_map().body_key(body, i).unwrap();
            let desc = cpu(scene)
                .instances()
                .find(|(_, d)| d.key == key)
                .map(|(_, d)| d.clone())
                .expect("the instance was sent");
            (scene.occurrence_path(i).unwrap().clone(), desc)
        })
        .collect()
}

/// `(alpha, layer)` of the one instance of `body`.
fn alpha_layer(h: &AppHarness, body: BodyId) -> (f32, Layer) {
    let s = sent(h, body);
    assert_eq!(s.len(), 1, "one instance");
    (s[0].1.material.base_color[3], s[0].1.layer)
}

/// `(alpha, layer)` of the instance of `body` placed through `occ` (last on its path).
fn alpha_layer_in(h: &AppHarness, body: BodyId, occ: OccurrenceId) -> (f32, Layer) {
    let s = sent(h, body);
    let (_, d) = s
        .iter()
        .find(|(p, _)| p.last() == Some(&occ))
        .expect("an instance under the occurrence");
    (d.material.base_color[3], d.layer)
}

fn close(a: f32, b: f32) -> bool {
    (a - b).abs() < 1e-6
}

/// Opens Opacity Control on the selection, sets `percent`, and clicks OK (or Cancel).
fn opacity_dialog(h: &mut AppHarness, percent: f64, ok: bool) {
    h.run_command(OPACITY_CMD);
    assert_eq!(
        h.app().active_tool(),
        Some(OPACITY_CMD),
        "the dialog opened"
    );
    h.app_mut()
        .active_tool_as::<OpacityTool>()
        .unwrap()
        .set_percent(percent);
    h.drive_until_idle();
    h.kittest()
        .get_by_label(if ok { "OK" } else { "Cancel" })
        .click();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None, "the dialog closed");
}

// ---- Done-when 1: body opacity, one undo step each ------------------------------------------

#[test]
fn a_body_goes_to_40_percent_and_back_with_one_undo_step_each() {
    let mut h = harness();
    let root = root(&h);
    let body = tet(&mut h, root, 0);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));
    select(&mut h, vec![body_item(body, 0)]);

    // The viewport context menu offers it for the selection.
    let offered = h.app_mut().with_cx(|cx| {
        context_menu_commands(cx.registry(), &cx.env(), &ContextTarget::Viewport(None))
    });
    assert!(offered.contains(&OPACITY_CMD), "{offered:?}");

    // Dragging the slider previews: the view changes, the document and undo stack do not.
    let depth = undo_depth(&h);
    h.run_command(OPACITY_CMD);
    assert_eq!(
        h.app_mut()
            .active_tool_as::<OpacityTool>()
            .unwrap()
            .percent(),
        100.0
    );
    assert_eq!(
        h.app_mut()
            .active_tool_as::<OpacityTool>()
            .unwrap()
            .targets(),
        [DisplayTarget::Body(body)]
    );
    h.app_mut()
        .active_tool_as::<OpacityTool>()
        .unwrap()
        .set_percent(40.0);
    h.drive_until_idle();
    assert!(close(alpha_layer(&h, body).0, 0.4), "previewed");
    assert_eq!(design(&h).body_props(body).opacity, 1.0);
    assert_eq!(undo_depth(&h), depth, "a preview is not an undo step");
    assert!(
        h.kittest()
            .query_all_by_label("Opacity Control")
            .next()
            .is_some()
    );
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
    assert_eq!(undo_depth(&h), depth + 1, "OK is one undo step");
    assert_eq!(last_label(&h), display::OPACITY_LABEL);
    assert_eq!(design(&h).body_props(body).opacity, 0.4);
    let (a, layer) = alpha_layer(&h, body);
    assert!(close(a, 0.4) && layer == Layer::Model, "{a} {layer:?}");

    // Back to 100 %: one more step, opaque again.
    opacity_dialog(&mut h, 100.0, true);
    assert_eq!(undo_depth(&h), depth + 2);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));

    // Each undo takes one step back.
    undo(&mut h);
    assert!(close(alpha_layer(&h, body).0, 0.4));
    undo(&mut h);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));
    redo(&mut h);
    assert!(close(alpha_layer(&h, body).0, 0.4));
    undo(&mut h);

    // Cancel restores the view and adds nothing; OK without a change adds nothing.
    let depth = undo_depth(&h);
    opacity_dialog(&mut h, 10.0, false);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));
    assert_eq!(undo_depth(&h), depth);
    opacity_dialog(&mut h, 100.0, true);
    assert_eq!(undo_depth(&h), depth, "nothing changed, no undo step");
    assert!(h.scene().display_overrides().is_none());
}

// ---- Done-when 1: occurrence opacity, multiplied ----------------------------------------------

#[test]
fn occurrence_opacity_is_per_occurrence_and_multiplies_with_the_body_and_the_parent() {
    let mut h = harness();
    let root = root(&h);
    let (bracket, first) = component(&mut h, root, "Bracket");
    let body = tet(&mut h, bracket, 0);
    let second = place(&mut h, root, bracket, 30.0);
    assert_eq!(sent(&h, body).len(), 2, "two instances");

    // The first occurrence to 50 %: only its instance changes.
    select(&mut h, vec![occ_item(first, body)]);
    let depth = undo_depth(&h);
    opacity_dialog(&mut h, 50.0, true);
    assert_eq!(undo_depth(&h), depth + 1);
    assert_eq!(display::occurrence_opacity(design(&h), first), 0.5);
    assert!(close(alpha_layer_in(&h, body, first).0, 0.5));
    assert_eq!(alpha_layer_in(&h, body, second), (1.0, Layer::Model));

    // The body to 40 %: every instance, multiplied by its occurrence's opacity.
    select(&mut h, vec![body_item(body, 0)]);
    opacity_dialog(&mut h, 40.0, true);
    assert!(close(alpha_layer_in(&h, body, first).0, 0.2));
    assert!(close(alpha_layer_in(&h, body, second).0, 0.4));

    // Both at once from a mixed selection: one undo step for a body and an occurrence.
    select(&mut h, vec![body_item(body, 0), occ_item(second, body)]);
    let depth = undo_depth(&h);
    opacity_dialog(&mut h, 80.0, true);
    assert_eq!(undo_depth(&h), depth + 1);
    assert!(close(alpha_layer_in(&h, body, first).0, 0.4));
    assert!(close(alpha_layer_in(&h, body, second).0, 0.64));
    undo(&mut h);
    assert!(close(alpha_layer_in(&h, body, second).0, 0.4));

    // A nested occurrence multiplies with its parent's opacity.
    let (assembly, outer) = component(&mut h, root, "Assembly");
    let (inner_c, inner) = component(&mut h, assembly, "Inner");
    let nested = tet(&mut h, inner_c, 2);
    select(&mut h, vec![occ_item(outer, nested)]);
    opacity_dialog(&mut h, 50.0, true);
    select(&mut h, vec![occ_item(inner, nested)]);
    opacity_dialog(&mut h, 50.0, true);
    assert!(close(alpha_layer(&h, nested).0, 0.25));
}

// ---- Done-when 1: ghost a component -----------------------------------------------------------

#[test]
fn ghosting_a_component_puts_its_bodies_on_the_ghost_layer_and_out_of_canvas_picks() {
    let mut h = harness();
    let root = root(&h);
    let (bracket, occ) = component(&mut h, root, "Bracket");
    let ghosted = tet(&mut h, bracket, 0);
    let other = tet(&mut h, root, 1);
    let down = |x: f64| Ray3 {
        origin: Point3::new(x, 2.0, 100.0),
        dir: Dir3::NEG_Z,
    };
    assert_eq!(h.scene().raycast(&down(2.0), PickMode::Nearest).len(), 1);

    // A body inside the component is enough: Ghost acts on its occurrence.
    let instance = h.scene().pick_map().instances_of(ghosted)[0];
    select(&mut h, vec![body_item(ghosted, instance)]);
    let offered = h.app_mut().with_cx(|cx| {
        context_menu_commands(cx.registry(), &cx.env(), &ContextTarget::Viewport(None))
    });
    assert!(offered.contains(&GHOST_CMD), "{offered:?}");
    let depth = undo_depth(&h);
    h.run_command(GHOST_CMD);
    assert_eq!(undo_depth(&h), depth + 1, "one undo step");
    assert_eq!(last_label(&h), display::GHOST_LABEL);
    assert!(display::is_ghosted(design(&h), occ));
    assert_eq!(alpha_layer(&h, ghosted), (1.0, Layer::Ghost));
    assert_eq!(alpha_layer(&h, other), (1.0, Layer::Model));
    assert!(h.scene().is_ghost(ghosted, instance));
    // Not picked in the canvas (the renderer's GPU pick skips `Layer::Ghost` as well).
    assert!(h.scene().raycast(&down(2.0), PickMode::Nearest).is_empty());
    assert_eq!(h.scene().raycast(&down(22.0), PickMode::Nearest).len(), 1);

    // The Ghost command is a check: running it again un-ghosts.
    h.run_command(GHOST_CMD);
    assert_eq!(alpha_layer(&h, ghosted), (1.0, Layer::Model));
    undo(&mut h);
    assert_eq!(alpha_layer(&h, ghosted), (1.0, Layer::Ghost));
    undo(&mut h);
    assert_eq!(alpha_layer(&h, ghosted), (1.0, Layer::Model));
    assert!(h.scene().display_overrides().is_none());

    // A body of the root component has no occurrence to ghost.
    let root_instance = h.scene().pick_map().instances_of(other)[0];
    assert_eq!(h.scene().occurrence_path(root_instance), Some(&Vec::new()));
    select(&mut h, vec![body_item(other, root_instance)]);
    let enabled = h.app().command_enablement(GHOST_CMD).unwrap();
    assert!(!enabled.is_enabled(), "{enabled:?}");
}

// ---- Done-when 1: the browser row menu ------------------------------------------------------

/// The centre of the browser row labelled `label`.
fn browser_row(h: &mut AppHarness, label: &str) -> egui::Pos2 {
    for _ in 0..4 {
        let closed: Vec<egui::Pos2> = h
            .kittest()
            .query_all_by_label_contains("Expand ")
            .map(|n| n.rect().center())
            .filter(|p| p.x < 230.0)
            .collect();
        for p in closed.into_iter().rev() {
            h.click_at(p, PointerButton::Primary, Modifiers::NONE);
            h.drive_until_idle();
        }
    }
    h.kittest()
        .query_all_by_label(label)
        .map(|n| n.rect().center())
        .find(|p| p.x < 230.0)
        .unwrap_or_else(|| panic!("no browser row {label:?}"))
}

fn right_click(h: &mut AppHarness, at: egui::Pos2) {
    h.click_at(at, PointerButton::Secondary, Modifiers::NONE);
    for _ in 0..3 {
        h.kittest().step();
    }
}

#[test]
fn the_browser_row_menu_ghosts_a_component_and_opens_opacity_control_for_the_row() {
    let mut h = harness();
    let root = root(&h);
    let (bracket, occ) = component(&mut h, root, "Bracket");
    let body = tet(&mut h, bracket, 0);
    select(&mut h, Vec::new());

    // Ghost from the row's context menu; the row shows a "Ghosted" mark.
    let row = browser_row(&mut h, "Bracket");
    right_click(&mut h, row);
    h.kittest().get_by_label("Ghost").click();
    h.drive_until_idle();
    assert!(display::is_ghosted(design(&h), occ));
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Ghost));
    assert!(h.kittest().query_by_label("Ghosted").is_some(), "row mark");
    right_click(&mut h, row);
    h.kittest().get_by_label("Ghost").click();
    h.drive_until_idle();
    assert!(!display::is_ghosted(design(&h), occ));
    assert!(h.kittest().query_by_label("Ghosted").is_none());

    // Opacity Control from the row, with nothing selected: the dialog edits that occurrence.
    right_click(&mut h, row);
    h.kittest().get_by_label("Opacity Control…").click();
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(OPACITY_CMD));
    assert_eq!(
        h.app_mut()
            .active_tool_as::<OpacityTool>()
            .unwrap()
            .targets(),
        [DisplayTarget::Occurrence(occ)]
    );
    h.app_mut()
        .active_tool_as::<OpacityTool>()
        .unwrap()
        .set_percent(30.0);
    h.drive_until_idle();
    h.kittest().get_by_label("OK").click();
    h.drive_until_idle();
    assert!(close(alpha_layer(&h, body).0, 0.3));
    assert!(
        h.kittest().query_by_label("Opacity 30 %").is_some(),
        "row mark"
    );
    // The hand-over is used once: the next frame forgets it.
    assert!(
        h.app()
            .doc_layer::<DisplayLayer>()
            .is_some_and(|l| l.preview.is_none())
    );
    assert!(
        !h.app()
            .command_enablement(OPACITY_CMD)
            .unwrap()
            .is_enabled()
    );
}

// ---- Done-when 1: the Properties panel slider -----------------------------------------------

#[test]
fn the_properties_slider_commits_one_undo_step_per_change() {
    let mut h = AppHarness::builder()
        .size(egui::vec2(1400.0, 900.0))
        .build();
    amg_features::mesh::link();
    h.drive_until_idle();
    let root = root(&h);
    let body = tet(&mut h, root, 0);
    select(&mut h, vec![body_item(body, 0)]);
    h.run_command(amg_ui::inspect::props::PROPERTIES_CMD);
    h.drive_until_idle();
    let slider = h
        .kittest()
        .query_all_by_label("Opacity")
        .find(|n| n.accesskit_node().role() == egui::accesskit::Role::Slider)
        .map(|n| n.rect())
        .expect("the opacity slider");
    let depth = undo_depth(&h);
    // A click a quarter along the slider sets about 25 % and commits it.
    let at = egui::pos2(slider.left() + slider.width() * 0.25, slider.center().y);
    h.click_at(at, PointerButton::Primary, Modifiers::NONE);
    h.drive_until_idle();
    assert_eq!(undo_depth(&h), depth + 1, "one undo step");
    let stored = design(&h).body_props(body).opacity;
    assert!(stored > 0.05 && stored < 0.5, "{stored}");
    assert!(close(alpha_layer(&h, body).0, stored));
    undo(&mut h);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));
}

// ---- Done-when 1: X-ray -------------------------------------------------------------------------

/// `NullViewport` plus S10's real nav bar, drawn with the x-ray state the shell hands over
/// (wired like `RenderViewport`).
#[derive(Default)]
struct XRayViewport {
    xray: Rc<Cell<bool>>,
    handed: Rc<RefCell<Vec<bool>>>,
    actions: Vec<CameraAction>,
    bar: Option<egui::Rect>,
    mode: Option<NavMode>,
}

impl ViewportBackend for XRayViewport {
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
        let response = NullViewport.show(ui, frame);
        let bar = egui::Rect::from_center_size(
            egui::pos2(response.rect.center().x, response.rect.bottom() - 18.0),
            egui::vec2(410.0, 28.0),
        );
        let mut bar_ui = ui.new_child(egui::UiBuilder::new().max_rect(bar));
        let style = ViewStyle {
            xray: self.xray.get(),
            ..ViewStyle::default()
        };
        self.actions.extend(egui_glue::nav_bar_with_mode(
            &mut bar_ui,
            &style,
            frame.camera,
            self.mode,
        ));
        self.bar = Some(bar.union(bar_ui.min_rect()));
        response
    }

    fn set_nav_mode(&mut self, mode: Option<NavMode>) {
        self.mode = mode;
    }

    fn set_xray(&mut self, on: bool) {
        self.xray.set(on);
        let mut h = self.handed.borrow_mut();
        if h.last() != Some(&on) {
            h.push(on);
        }
    }

    fn take_camera_actions(&mut self) -> Vec<CameraAction> {
        std::mem::take(&mut self.actions)
    }

    fn input_exclusions(&self) -> Vec<egui::Rect> {
        self.bar.into_iter().collect()
    }
}

fn text_pos(h: &mut AppHarness, text: &str) -> Option<egui::Pos2> {
    h.kittest()
        .output()
        .shapes
        .iter()
        .find_map(|c| match &c.shape {
            egui::Shape::Text(t) if t.galley.text() == text => {
                Some(t.visual_bounding_rect().center())
            }
            _ => None,
        })
}

fn click_text(h: &mut AppHarness, text: &str) {
    let at = text_pos(h, text).unwrap_or_else(|| panic!("no {text:?}"));
    h.click_at(at, PointerButton::Primary, Modifiers::NONE);
    for _ in 0..3 {
        h.kittest().step();
    }
}

#[test]
fn xray_from_the_visual_style_menu_and_the_command_reaches_the_view_style() {
    let vp = XRayViewport::default();
    let (xray, handed) = (Rc::clone(&vp.xray), Rc::clone(&vp.handed));
    let mut h = AppHarness::builder().viewport(Box::new(vp)).build();
    h.drive_until_idle();
    let root = root(&h);
    let body = tet(&mut h, root, 0);
    let depth = undo_depth(&h);
    assert!(!xray.get());

    // The Visual Style menu: open it, click X-ray.
    let style = "Shaded with visible edges";
    click_text(&mut h, style);
    click_text(&mut h, egui_glue::XRAY_LABEL);
    h.drive_until_idle();
    assert!(
        h.app().active_document().view_flag(XRAY_FLAG),
        "the document is in x-ray"
    );
    assert!(
        xray.get(),
        "the viewport got it (RenderViewport: ViewStyle::xray)"
    );
    assert!(
        text_pos(&mut h, &format!("{style}, {}", egui_glue::XRAY_LABEL)).is_some(),
        "the closed menu says so"
    );
    // And back.
    click_text(&mut h, &format!("{style}, {}", egui_glue::XRAY_LABEL));
    click_text(&mut h, egui_glue::XRAY_LABEL);
    h.drive_until_idle();
    assert!(!xray.get());

    // The command (S-key search) toggles the same flag.
    h.run_command(XRAY_CMD);
    assert!(xray.get());
    h.run_command(XRAY_CMD);
    assert!(!xray.get());
    assert_eq!(*handed.borrow(), [false, true, false, true, false]);

    // View state: no undo step, and the bodies' own opacity is untouched (RND-05 applies
    // `xray_alpha` in the renderer).
    assert_eq!(undo_depth(&h), depth);
    assert_eq!(alpha_layer(&h, body), (1.0, Layer::Model));
}

// ---- Done-when 2: save / load ----------------------------------------------------------------

fn temp_dir(tag: &str) -> PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("amg-ui31-{tag}-{}-{nanos}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn entry(path: &Path, name: &str) -> Option<Vec<u8>> {
    use std::io::Read;
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut e = zip.by_name(name).ok()?;
    let mut out = Vec::new();
    e.read_to_end(&mut out).unwrap();
    Some(out)
}

/// Bracket (two occurrences) and a root body.
fn assembly(h: &mut AppHarness) -> (BodyId, BodyId, OccurrenceId, OccurrenceId) {
    let root = root(h);
    let (bracket, first) = component(h, root, "Bracket");
    let body = tet(h, bracket, 0);
    let second = place(h, root, bracket, 30.0);
    let plain = tet(h, root, 1);
    (body, plain, first, second)
}

#[test]
fn overrides_save_and_load_byte_identically_and_older_files_load_opaque() {
    let dir = temp_dir("save");
    let mut h = harness();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    let (body, plain, first, second) = assembly(&mut h);

    // A file without overrides: what every build before UI-31 writes for this design.
    let old = dir.join("old.amg");
    fake.answer(Some(old.clone()));
    h.run_command(CmdId("file.save_as"));
    assert!(old.exists());
    let old_json = String::from_utf8(entry(&old, "design.json").unwrap()).unwrap();
    assert!(!old_json.contains(display::DISPLAY_KIND));

    // Body 40 %, first occurrence 50 %, second ghosted.
    select(&mut h, vec![body_item(body, 0)]);
    opacity_dialog(&mut h, 40.0, true);
    select(&mut h, vec![occ_item(first, body)]);
    opacity_dialog(&mut h, 50.0, true);
    select(&mut h, vec![occ_item(second, body)]);
    h.run_command(GHOST_CMD);
    let want = |h: &AppHarness| {
        assert!(close(alpha_layer_in(h, body, first).0, 0.2));
        assert_eq!(alpha_layer_in(h, body, first).1, Layer::Model);
        let (a, l) = alpha_layer_in(h, body, second);
        assert!(close(a, 0.4) && l == Layer::Ghost, "{a} {l:?}");
        assert_eq!(alpha_layer(h, plain), (1.0, Layer::Model));
    };
    want(&h);
    let a = dir.join("a.amg");
    fake.answer(Some(a.clone()));
    h.run_command(CmdId("file.save_as"));
    let json = String::from_utf8(entry(&a, "design.json").unwrap()).unwrap();
    assert!(json.contains(display::DISPLAY_KIND), "{json}");
    assert!(json.contains("0.4") && json.contains("0.5"));

    // Open it in a fresh app: the same view; Save As again: the same bytes.
    let mut g = harness();
    let fake2 = FakeFileDialog::new();
    g.app_mut().set_file_dialog_backend(fake2.clone());
    fake2.answer(Some(a.clone()));
    g.run_command(CmdId("file.open"));
    g.drive_until_idle();
    assert_eq!(g.app().active_document().name, "a");
    want(&g);
    let b = dir.join("b.amg");
    fake2.answer(Some(b.clone()));
    g.run_command(CmdId("file.save_as"));
    assert_eq!(entry(&a, "design.json"), entry(&b, "design.json"));
    assert_eq!(
        std::fs::read(&a).unwrap(),
        std::fs::read(&b).unwrap(),
        "byte-identical archive"
    );

    // The older file loads opaque: no override, every instance opaque on the model layer.
    fake2.answer(Some(old.clone()));
    g.run_command(CmdId("file.open"));
    g.drive_until_idle();
    assert_eq!(g.app().active_document().name, "old");
    assert!(g.scene().display_overrides().is_none());
    for (_, d) in sent(&g, body).into_iter().chain(sent(&g, plain)) {
        assert_eq!((d.material.base_color[3], d.layer), (1.0, Layer::Model));
    }

    // A damaged (or newer) record loads opaque too, without an error.
    let mut doc = Document::new("damaged");
    doc.apply(Command::AddExt {
        record: amg_doc::ExtRecord {
            kind: display::DISPLAY_KIND.to_owned(),
            version: 99,
            data: serde_json::json!({ "opacity": "everything", "ghost": {"x": 1} }),
            blobs: Vec::new(),
        },
    })
    .unwrap();
    let root_c = doc.design().root();
    doc.apply(Command::AddFeature {
        at: None,
        feature: FeatureBox::new(Tet { serial: 0 }),
        context: root_c,
        name: None,
    })
    .unwrap();
    amg_features::mesh::link();
    let jobs = amg_jobs::JobSystem::new(amg_jobs::JobSystemConfig::default()).unwrap();
    doc.recompute_blocking(&jobs).unwrap();
    let mut d = AppHarness::with_document(doc);
    d.drive_until_idle();
    let b = d.document().evaluated().bodies().next().unwrap().0;
    assert_eq!(alpha_layer(&d, b), (1.0, Layer::Model));
    assert!(display::stored_overrides(d.document().design()).is_empty());
}

// ---- Done-when 4: nothing translucent ----------------------------------------------------------

#[test]
fn with_nothing_translucent_the_scene_is_unchanged_and_idle_frames_send_nothing() {
    let mut h = harness();
    let root = root(&h);
    let (bracket, _) = component(&mut h, root, "Bracket");
    let mut bodies = Vec::new();
    for i in 0..40 {
        let c = if i % 2 == 0 { root } else { bracket };
        bodies.push(tet(&mut h, c, i));
    }
    assert!(h.scene().display_overrides().is_none());
    for b in &bodies {
        assert_eq!(alpha_layer(&h, *b), (1.0, Layer::Model));
    }
    // Idle frames: no scene op.
    let ops = cpu(h.scene()).ops_applied();
    let frame_ms = |h: &mut AppHarness| {
        let mut t: Vec<Duration> = (0..120)
            .map(|_| {
                let s = Instant::now();
                h.kittest().step();
                s.elapsed()
            })
            .collect();
        t.sort();
        (
            t[t.len() / 2].as_secs_f64() * 1e3,
            t[t.len() * 99 / 100].as_secs_f64() * 1e3,
        )
    };
    let opaque = frame_ms(&mut h);
    assert_eq!(
        cpu(h.scene()).ops_applied(),
        ops,
        "idle frames send no scene op"
    );

    // With overrides in force the idle frames send nothing either (the layer compares the
    // record, the scene the overrides).
    select(&mut h, vec![body_item(bodies[0], 0)]);
    opacity_dialog(&mut h, 50.0, true);
    let instance = h.scene().pick_map().instances_of(bodies[1])[0];
    select(&mut h, vec![body_item(bodies[1], instance)]);
    h.run_command(GHOST_CMD);
    select(&mut h, Vec::new());
    let ops = cpu(h.scene()).ops_applied();
    let translucent = frame_ms(&mut h);
    assert_eq!(cpu(h.scene()).ops_applied(), ops);
    eprintln!(
        "UI frame (40 bodies, CPU scene, kittest): nothing translucent p50 {:.3} ms p99 {:.3} ms; \
         with a 50 % body and a ghosted component p50 {:.3} ms p99 {:.3} ms",
        opaque.0, opaque.1, translucent.0, translucent.1
    );
}

/// GPU: the scene the adapter builds from a document makes the renderer skip the transparency
/// pass while nothing is translucent, and draw it once an occurrence is at 40 % or ghosted
/// (RND-05 `FrameStats::translucent`).
#[test]
fn gpu_the_adapter_scene_skips_the_transparency_pass_while_nothing_is_translucent() {
    use amg_jobs::gpu::{Gpu, GpuConfig};
    use amg_jobs::{JobSystem, JobSystemConfig};
    use amg_render::{Projection, Renderer, RendererConfig};
    use amg_ui::scene::GpuSceneBackend;

    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    let mut cfg = GpuConfig::from_env();
    cfg.optional_features |= amg_render::OPTIONAL_FEATURES;
    let gpu = Gpu::new_blocking(&cfg).expect("adapter probed, device opens");
    let renderer = Rc::new(RefCell::new(
        Renderer::new(Arc::clone(&gpu), &RendererConfig::default()).unwrap(),
    ));
    let view = renderer.borrow_mut().create_view([320, 240]);
    {
        let mut r = renderer.borrow_mut();
        let v = r.view_mut(view).unwrap();
        v.camera = Camera {
            eye: Point3::new(15.0, -120.0, 40.0),
            target: Point3::new(15.0, 5.0, 3.0),
            up: Dir3::Z,
            projection: Projection::Perspective { fov_y: 0.8 },
        };
    }
    let shared = Rc::clone(&renderer);
    let backend = GpuSceneBackend::new(
        Arc::clone(&gpu),
        Box::new(move |f| f(shared.borrow_mut().scene_mut())),
    );
    let mut scene = SceneAdapter::new(
        Box::new(backend),
        amg_ui::UiRegistry::build().tessellators(),
    );
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let mut doc = Document::new("gpu");
    let root_c = doc.design().root();
    doc.apply(Command::NewComponent {
        parent: root_c,
        name: "Bracket".into(),
        transform: Transform::IDENTITY,
    })
    .unwrap();
    let (occ, comp) = doc
        .design()
        .occurrences()
        .map(|(id, o)| (id, o.component))
        .next()
        .unwrap();
    for (serial, context) in [(0, comp), (1, root_c)] {
        doc.apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(Tet { serial }),
            context,
            name: None,
        })
        .unwrap();
    }
    doc.recompute_blocking(&jobs).unwrap();
    let ev = doc.drain_events();
    scene.handle_events(&ev, doc.design(), doc.evaluated(), &jobs);
    let start = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        assert!(start.elapsed() < Duration::from_secs(20));
        std::thread::sleep(Duration::from_millis(1));
    }
    let frame = |renderer: &Rc<RefCell<Renderer>>| {
        let mut r = renderer.borrow_mut();
        let deadline = Instant::now() + Duration::from_secs(60);
        while !r.prepare_view(view) {
            assert!(Instant::now() < deadline, "pipeline variants");
            std::thread::sleep(Duration::from_millis(5));
        }
        let img = r.capture(view).unwrap().wait().unwrap();
        let d = r.diagnostics(view).unwrap();
        (d.frame.translucent, d.frame.instances_drawn, img)
    };
    let (translucent, drawn, opaque) = frame(&renderer);
    assert_eq!(
        (translucent, drawn),
        (0, 2),
        "nothing translucent: no WBOIT pass"
    );

    // The record's overrides, as the display layer hands them over.
    for c in display::opacity_commands(doc.design(), &[DisplayTarget::Occurrence(occ)], 0.4) {
        doc.apply(c).unwrap();
    }
    scene.set_display_overrides(Some(Arc::new(display::stored_overrides(doc.design()))));
    let (translucent, drawn, _) = frame(&renderer);
    assert_eq!((translucent, drawn), (1, 2), "the 40 % occurrence");
    let ghost = display::ghost_command(doc.design(), &[occ], true).unwrap();
    doc.apply(ghost).unwrap();
    for c in display::opacity_commands(doc.design(), &[DisplayTarget::Occurrence(occ)], 1.0) {
        doc.apply(c).unwrap();
    }
    scene.set_display_overrides(Some(Arc::new(display::stored_overrides(doc.design()))));
    let (translucent, _, _) = frame(&renderer);
    assert_eq!(translucent, 1, "the ghost");

    // X-ray on the view: every model body goes through the pass.
    renderer.borrow_mut().view_mut(view).unwrap().style.xray = true;
    let (translucent, _, _) = frame(&renderer);
    assert_eq!(translucent, 2, "x-ray");
    renderer.borrow_mut().view_mut(view).unwrap().style.xray = false;

    // Back to nothing: the pass is skipped again and the image is the opaque one.
    scene.set_display_overrides(None);
    let (translucent, _, again) = frame(&renderer);
    assert_eq!(translucent, 0);
    assert_eq!(opaque, again, "bit-identical opaque frame");
}
