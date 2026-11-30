//! UI-25: every clickable target is at least 24 × 24 pt at 100 % scale (WCAG 2.2 "target size,
//! minimum") and nothing clips at 1280 × 720.
//!
//! The walk reads every widget egui registered in the last frame (its public `WidgetRects`), so
//! it also sees custom rects that have no AccessKit label. It drives the real app through every
//! workspace and toolbar tab, every menu, every registered command (tool dialogs, app dialogs
//! and panels), sketch mode, the Manufacture workspace, the browser, the timeline and the
//! overlays, plus S10's nav bar. The view cube is exempt and is not drawn here.
//!
//! Not targets, and skipped:
//! - text selection on plain labels (switched off here, it changes no layout);
//! - splitters and scroll bars (thin strips and resize corners: dragged, not buttons).
//!
//! Clipping: a target whose visible part is smaller than 24 × 24 pt is reported, unless it is a
//! row cut by the edge of a scroll list ([`cut_by_scroll_list`]).

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stdout,
    reason = "test code"
)]

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use amg_core::Point3;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, ConstructionGeom, Dependency,
    FeatureBox, FeatureError, FeatureOutput, RecomputeCtx,
};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::command::CmdId;
use amg_ui::module::WorkspaceId;
use amg_ui::notify::Notification;
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::egui_kittest::kittest::{NodeT as _, Queryable as _};
use amg_ui::testing::{AppHarness, FakeFileDialog};
use amg_ui::theme::{MIN_TARGET_PT, apply_hit_targets};
use serde::{Deserialize, Serialize};

const SCREEN: egui::Vec2 = egui::vec2(1280.0, 720.0);

/// Commands the walk does not run: they hand files to an external program.
const SKIPPED: [&str; 1] = ["am.send_to_slicer"];

// ---- fixtures ---------------------------------------------------------------------------------

/// A 10 mm box mesh at `x`, plus a construction plane.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Box10 {
    x: f64,
}

fn cuboid(at: f64) -> IndexedMesh {
    let p = (0..8u32)
        .map(|i| {
            Point3::new(
                at + f64::from(i & 1) * 10.0,
                f64::from((i >> 1) & 1) * 10.0,
                f64::from((i >> 2) & 1) * 10.0,
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    IndexedMesh::new(p, tris).expect("a cuboid")
}

impl amg_doc::Feature for Box10 {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: BodyGeom::Mesh(Arc::new(cuboid(self.x))),
                    naming: None,
                },
            }],
            construction: Some(ConstructionGeom::Plane(amg_core::Plane::XY)),
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(Box10, "uitest.ui25_box", version = 1);

fn link() {
    amg_features::mesh::link();
    amg_features::am::link();
    amg_features::io::link();
    amg_features::sketch::link();
}

/// A folder of this test process under Cargo's test temp folder.
fn scratch_dir() -> PathBuf {
    let d = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("ui25-{}", std::process::id()));
    std::fs::create_dir_all(&d).expect("temp dir");
    d
}

/// Keeps the AM settings and machine library of this test run out of the user's folders.
fn isolate_settings() {
    use amg_ui::am::settings::{self, AmSettings};
    let d = scratch_dir();
    settings::set_settings_path(Some(d.join("am-settings.json")));
    settings::save(AmSettings {
        slicer: None,
        handoff_dir: Some(d.join("handoff")),
        machines_dir: Some(d.join("machines")),
    });
}

fn empty() -> AppHarness {
    link();
    isolate_settings();
    let mut h = AppHarness::builder().size(SCREEN).build();
    // Selectable labels sense drags (text selection); they are text, not targets.
    h.kittest()
        .ctx
        .all_styles_mut(|s| s.interaction.selectable_labels = false);
    h.app_mut().set_file_dialog_backend(FakeFileDialog::new());
    h.app_mut().set_folder_opener(|_| {});
    h.drive_until_idle();
    h
}

fn commit(h: &mut AppHarness, command: Command) {
    h.app_mut().submit(CommitBatch {
        label: "Setup".into(),
        commands: vec![command],
    });
    h.drive_until_idle();
}

/// Four boxes (so the timeline and the browser have rows), two of them in a timeline group,
/// and a user parameter.
fn document() -> AppHarness {
    let mut h = empty();
    let root = h.document().design().root();
    for i in 0..4 {
        commit(
            &mut h,
            Command::AddFeature {
                at: None,
                feature: FeatureBox::new(Box10 {
                    x: 20.0 * f64::from(i),
                }),
                context: root,
                name: None,
            },
        );
    }
    let ids: Vec<_> = h
        .document()
        .design()
        .timeline()
        .nodes()
        .map(|n| n.id)
        .collect();
    commit(
        &mut h,
        Command::GroupFeatures {
            ids: vec![ids[0], ids[1]],
            name: "Group1".into(),
        },
    );
    commit(
        &mut h,
        Command::AddParam {
            name: "w".into(),
            expr: "10 mm".into(),
            unit: None,
            comment: String::new(),
        },
    );
    h
}

fn bodies(h: &AppHarness) -> Vec<BodyId> {
    let mut ids: Vec<BodyId> = h
        .document()
        .evaluated()
        .bodies()
        .map(|(id, _)| id)
        .collect();
    ids.sort();
    ids
}

/// Replaces the selection with `picked`.
fn select(h: &mut AppHarness, picked: &[BodyId]) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    for &body in picked {
        sel.add(
            SelItem::from_target(PickTarget::Body {
                body,
                instance: 0,
                sub: None,
            })
            .expect("a body item"),
        );
    }
}

/// A few frames without waiting for idle: a focused text field repaints for ever.
fn steps(h: &mut AppHarness) {
    for _ in 0..6 {
        h.kittest().step();
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn run(h: &mut AppHarness, id: CmdId) {
    h.app_mut().request_command(id);
    steps(h);
}

fn click_label(h: &mut AppHarness, label: &str) -> bool {
    let Some(node) = h.kittest().query_all_by_label(label).next() else {
        return false;
    };
    node.click();
    steps(h);
    true
}

fn right_click(h: &mut AppHarness, pos: egui::Pos2) {
    h.click_at(pos, egui::PointerButton::Secondary, egui::Modifiers::NONE);
    steps(h);
}

fn escape(h: &mut AppHarness) {
    h.key(egui::Key::Escape);
    steps(h);
}

// ---- the walk ----------------------------------------------------------------------------------

/// Every widget of the last frame.
fn widgets(ctx: &egui::Context) -> Vec<egui::WidgetRect> {
    ctx.viewport(|v| {
        v.prev_pass
            .widgets
            .layers()
            .flat_map(|(_, w)| w.iter().copied())
            .collect()
    })
}

#[derive(Default)]
struct Walk {
    /// Description of a too-small target → the first scene that showed it.
    small: BTreeMap<String, String>,
    /// Description of a clipped target → the first scene that showed it.
    clipped: BTreeMap<String, String>,
    /// Names of every target checked (coverage).
    seen: BTreeSet<String>,
    scenes: usize,
}

/// Whether `w` is a row that the top or bottom edge of a scroll list cuts: its full width
/// shows, and a vertical scroll bar of the same layer to its right ends on the same edge.
fn cut_by_scroll_list(w: &egui::WidgetRect, bars: &[egui::WidgetRect]) -> bool {
    let (full, shown) = (w.rect, w.interact_rect);
    (full.width() - shown.width()).abs() < 0.5
        && bars.iter().any(|b| {
            let bottom =
                (b.rect.bottom() - shown.bottom()).abs() < 4.5 && full.bottom() > shown.bottom();
            let top = (b.rect.top() - shown.top()).abs() < 4.5 && full.top() < shown.top();
            b.layer_id == w.layer_id && b.rect.left() >= shown.right() - 0.5 && (bottom || top)
        })
}

impl Walk {
    fn check(&mut self, h: &mut AppHarness, scene: &str) {
        let names: Vec<(egui::Rect, String)> = h
            .kittest()
            .root()
            .children_recursive()
            .filter_map(|n| {
                let a = n.accesskit_node();
                let r = a.bounding_box()?;
                #[allow(clippy::cast_possible_truncation, reason = "screen points")]
                let r = egui::Rect::from_min_max(
                    egui::pos2(r.x0 as f32, r.y0 as f32),
                    egui::pos2(r.x1 as f32, r.y1 as f32),
                );
                let label = a.label().or_else(|| a.value()).unwrap_or_default();
                Some((r, format!("{:?} \"{label}\"", a.role())))
            })
            .collect();
        let widgets = widgets(&h.kittest().ctx);
        self.check_widgets(&widgets, &names, scene);
    }

    fn check_widgets(
        &mut self,
        widgets: &[egui::WidgetRect],
        names: &[(egui::Rect, String)],
        scene: &str,
    ) {
        self.scenes += 1;
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, SCREEN);
        let min = MIN_TARGET_PT - 0.01;
        let named = |w: &egui::WidgetRect| {
            names
                .iter()
                .find(|(r, n)| {
                    !n.starts_with("Unknown")
                        && r.center().distance(w.rect.center()) < 1.0
                        && (r.size() - w.rect.size()).length() < 2.0
                })
                .map(|(_, n)| n.as_str())
        };
        let bars: Vec<egui::WidgetRect> = widgets
            .iter()
            .filter(|w| named(w).is_some_and(|n| n.starts_with("ScrollBar")))
            .copied()
            .collect();
        for w in widgets {
            if !(w.sense.senses_click() || w.sense.senses_drag()) {
                continue;
            }
            let name = named(w);
            // Splitters (egui's panel edges have no name) and scroll bars.
            let (short, long) = (w.rect.size().min_elem(), w.rect.size().max_elem());
            if name.is_none() && short <= 12.0 && long >= 40.0
                || name.is_some_and(|n| n.starts_with("ScrollBar") || n.starts_with("Splitter"))
            {
                continue;
            }
            let name = name.unwrap_or("unnamed");
            self.seen.insert(name.to_owned());
            if w.rect.width() < min || w.rect.height() < min {
                self.small
                    .entry(format!(
                        "{name}: {:.1} x {:.1}",
                        w.rect.width(),
                        w.rect.height()
                    ))
                    .or_insert_with(|| format!("{scene} at {:?}", w.rect.min));
                continue;
            }
            let visible = w.interact_rect.intersect(screen);
            let cut = visible.width() < min || visible.height() < min;
            let off_screen = !screen.expand(0.5).contains_rect(w.interact_rect);
            // Fully hidden rows of a scroll list are not drawn targets.
            let hidden = !w.interact_rect.is_positive() && screen.contains_rect(w.rect);
            if (cut || off_screen) && !hidden && !cut_by_scroll_list(w, &bars) {
                self.clipped
                    .entry(name.to_owned())
                    .or_insert_with(|| format!("{scene}: {:?} shows {:?}", w.rect, visible));
            }
        }
    }

    fn finish(self) {
        println!(
            "UI-25 walk: {} scenes, {} distinct named targets",
            self.scenes,
            self.seen.len()
        );
        let report = |m: &BTreeMap<String, String>| {
            m.iter()
                .map(|(k, v)| format!("  {k}  [{v}]\n"))
                .collect::<String>()
        };
        assert!(
            self.small.is_empty() && self.clipped.is_empty(),
            "targets under {MIN_TARGET_PT} pt:\n{}clipped at {SCREEN:?}:\n{}",
            report(&self.small),
            report(&self.clipped)
        );
    }
}

/// Every workspace and toolbar tab, each toolbar dropdown, and the app bar menus.
#[test]
fn toolbars_and_menus() {
    let mut walk = Walk::default();
    let mut h = document();
    let workspaces: Vec<WorkspaceId> = h
        .app()
        .registry()
        .workspaces()
        .iter()
        .map(|w| w.id)
        .collect();
    for ws in workspaces {
        h.app_mut().set_workspace(ws);
        steps(&mut h);
        let tabs: Vec<_> = h
            .app()
            .registry()
            .visible_tabs(ws, &[])
            .iter()
            .map(|t| t.id)
            .collect();
        for tab in tabs {
            h.app_mut().select_tab(tab);
            steps(&mut h);
            walk.check(&mut h, tab.0);
            let menus: Vec<String> = h
                .app()
                .registry()
                .groups(tab)
                .iter()
                .map(|g| format!("{} ⏷", g.label.to_uppercase()))
                .collect();
            for menu in menus {
                assert!(click_label(&mut h, &menu), "{menu}");
                walk.check(&mut h, &format!("{} {menu}", tab.0));
                escape(&mut h);
            }
        }
        let label = h
            .app()
            .registry()
            .workspace(ws)
            .map(|w| format!("{} ⏷", w.label.to_uppercase()))
            .expect("workspace");
        assert!(click_label(&mut h, &label), "{label}");
        walk.check(&mut h, &label);
        escape(&mut h);
    }
    for menu in ["File", "Theme"] {
        assert!(click_label(&mut h, menu), "{menu}");
        walk.check(&mut h, menu);
        escape(&mut h);
    }
    for sub in ["Open Recent", "Import", "Export"] {
        assert!(click_label(&mut h, "File"));
        let at = h
            .kittest()
            .query_all_by_label_contains(sub)
            .next()
            .map(|n| n.rect().center())
            .unwrap_or_else(|| panic!("File/{sub}"));
        h.hover_at(at);
        steps(&mut h);
        walk.check(&mut h, &format!("File/{sub}"));
        escape(&mut h);
        escape(&mut h);
    }
    walk.finish();
}

/// Every registered command, with a body selected: tool dialogs, app dialogs and panels.
#[test]
fn every_command() {
    let mut walk = Walk::default();
    let ids: Vec<CmdId> = empty().app().registry().commands().map(|c| c.id).collect();
    let mut opened = 0;
    for id in ids {
        if SKIPPED.contains(&id.0) || id.0.starts_with("sketch.") {
            continue;
        }
        let mut h = document();
        let first = bodies(&h)[0];
        select(&mut h, &[first]);
        if id.0.starts_with("am.") {
            h.app_mut().set_workspace(WorkspaceId("manufacture"));
            steps(&mut h);
        }
        run(&mut h, id);
        opened +=
            usize::from(h.app().active_tool().is_some() || !h.app().dialog_titles().is_empty());
        walk.check(&mut h, id.0);
    }
    println!("commands that left a tool or dialog open: {opened}");
    assert!(opened >= 50, "the commands ran: {opened}");
    walk.finish();
}

/// Sketch mode: the SKETCH tab, the palette and every sketch command's dialog.
#[test]
fn sketch_mode() {
    let mut walk = Walk::default();
    let ids: Vec<CmdId> = empty()
        .app()
        .registry()
        .commands()
        .map(|c| c.id)
        .filter(|c| c.0.starts_with("sketch."))
        .collect();
    for id in ids {
        let mut h = empty();
        h.run_command(amg_ui::sketch::CREATE_SKETCH_CMD);
        walk.check(&mut h, "create sketch");
        h.kittest().get_by_label("XY").click();
        h.drive_until_idle();
        assert!(
            h.app()
                .active_document()
                .contexts
                .contains(&amg_ui::design::SKETCH_CONTEXT)
        );
        walk.check(&mut h, "sketch mode");
        run(&mut h, id);
        walk.check(&mut h, id.0);
    }
    walk.finish();
}

/// The Manufacture workspace with a print setup: its browser rows, dialogs and the machine
/// editor.
#[test]
fn manufacture_with_a_setup() {
    let mut walk = Walk::default();
    let mut h = document();
    let body = bodies(&h)[0];
    select(&mut h, &[body]);
    run(&mut h, CmdId("am.new_setup"));
    walk.check(&mut h, "new setup");
    let editor = amg_ui::am::EDIT_MACHINE_SETTINGS;
    assert!(click_label(&mut h, editor), "open the machine editor");
    walk.check(&mut h, "machine editor");
    assert!(click_label(&mut h, "Cancel"));
    assert!(click_label(&mut h, "OK"), "create the setup");
    h.app_mut().set_workspace(WorkspaceId("manufacture"));
    steps(&mut h);
    walk.check(&mut h, "manufacture");
    for id in [
        "am.settings",
        "am.overhang_settings",
        "am.overhang_toggle",
        "am.move_rotate",
        "am.place_face_down",
        "am.arrange",
        "am.auto_orient",
        "am.edit_machine",
        "am.add_bodies",
        "am.export_3mf",
    ] {
        select(&mut h, &[body]);
        run(&mut h, CmdId(id));
        walk.check(&mut h, &format!("manufacture {id}"));
        escape(&mut h);
        click_label(&mut h, "Cancel");
        click_label(&mut h, "Close");
    }
    walk.finish();
}

/// The browser (expanded, context menu, rename field), the timeline (group, context menus,
/// rename field) and the overlays: toasts, jobs, search, selection bar, marking menu.
#[test]
fn browser_timeline_and_overlays() {
    let mut walk = Walk::default();
    let mut h = document();
    // Open the browser folders, bottom first so the rows above do not move.
    for _ in 0..4 {
        let closed: Vec<egui::Pos2> = h
            .kittest()
            .query_all_by_label_contains("Expand ")
            .map(|n| n.rect().center())
            .filter(|p| p.x < 230.0 && p.y < 600.0)
            .collect();
        for p in closed.into_iter().rev() {
            h.click_at(p, egui::PointerButton::Primary, egui::Modifiers::NONE);
            steps(&mut h);
        }
    }
    walk.check(&mut h, "browser expanded");
    // The root row, below the app bar (the document tab has the same name).
    let row = h
        .kittest()
        .query_all_by_label("Untitled 1")
        .map(|n| n.rect().center())
        .find(|p| p.x < 230.0 && p.y > 90.0)
        .expect("the root row");
    right_click(&mut h, row);
    walk.check(&mut h, "browser context menu");
    assert!(click_label(&mut h, "Rename"));
    walk.check(&mut h, "browser rename");
    escape(&mut h);
    // Timeline: the open group's bracket, a node's context menu and rename, a collapsed group.
    walk.check(&mut h, "timeline");
    let last = h
        .document()
        .design()
        .timeline()
        .nodes()
        .last()
        .expect("a node")
        .id;
    let node = h
        .app()
        .timeline()
        .drawn_node(last)
        .expect("drawn")
        .rect
        .center();
    right_click(&mut h, node);
    walk.check(&mut h, "timeline context menu");
    assert!(click_label(&mut h, "Rename"));
    walk.check(&mut h, "timeline rename");
    escape(&mut h);
    assert!(click_label(&mut h, "Collapse Group1"));
    walk.check(&mut h, "collapsed group");
    // Toasts, with details open.
    h.app_mut().with_cx(|cx| {
        cx.notify(
            Notification::error("Boom", "it broke")
                .with_details("line one\nline two")
                .sticky(),
        );
    });
    steps(&mut h);
    assert!(click_label(&mut h, "Details"));
    walk.check(&mut h, "toast");
    h.app_mut().set_jobs_panel_open(true);
    steps(&mut h);
    walk.check(&mut h, "jobs panel");
    // Selection filter bar and marking menu.
    h.hover_at(egui::pos2(640.0, 400.0));
    steps(&mut h);
    walk.check(&mut h, "selection bar");
    right_click(&mut h, egui::pos2(640.0, 400.0));
    walk.check(&mut h, "marking menu");
    escape(&mut h);
    run(&mut h, CmdId("app.search"));
    h.kittest().event(egui::Event::Text("e".into()));
    steps(&mut h);
    walk.check(&mut h, "search popup");
    walk.finish();
}

/// The Insert Mesh import dialog with a file chosen, and Measure with two bodies picked.
#[test]
fn import_dialog_and_measure_results() {
    let mut walk = Walk::default();
    let mut h = document();
    let stl = scratch_dir().join("facet.stl");
    std::fs::write(
        &stl,
        "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\n\
         vertex 0 1 0\nendloop\nendfacet\nendsolid t\n",
    )
    .expect("write the STL");
    let files = FakeFileDialog::new();
    files.answer(Some(stl));
    h.app_mut().set_file_dialog_backend(files);
    run(&mut h, CmdId("io.insert_mesh"));
    for _ in 0..20 {
        steps(&mut h);
    }
    assert!(h.app().dialog_titles().iter().any(|t| t == "Insert Mesh"));
    walk.check(&mut h, "insert mesh");
    assert!(click_label(&mut h, "Cancel"));
    let two = bodies(&h);
    select(&mut h, &two[..2]);
    run(&mut h, CmdId("inspect.measure"));
    for _ in 0..20 {
        steps(&mut h);
    }
    walk.check(&mut h, "measure results");
    walk.finish();
}

/// S10's viewport nav bar (egui widgets drawn by `amg-render`) under the app's hit-target
/// spacing.
#[test]
fn nav_bar() {
    let mut walk = Walk::default();
    let ctx = egui::Context::default();
    ctx.all_styles_mut(|s| apply_hit_targets(&mut s.spacing));
    let camera = amg_render::Camera {
        eye: Point3::new(0.0, 0.0, 100.0),
        target: Point3::new(0.0, 0.0, 0.0),
        up: amg_core::Dir3::Y,
        projection: amg_render::Projection::Perspective { fov_y: 0.8 },
    };
    let style = amg_render::ViewStyle::default();
    for _ in 0..3 {
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            let _ = amg_render::egui_glue::nav_bar(ui, &style, &camera);
        });
        // No renderer here: the font atlas upload is dropped on purpose.
        out.textures_delta.clear();
    }
    let widgets = widgets(&ctx);
    let targets = widgets.iter().filter(|w| w.sense.senses_click()).count();
    assert!(
        targets >= 7,
        "orbit, pan, zoom, fit, projection, style, grid: {targets}"
    );
    walk.check_widgets(&widgets, &[], "nav bar");
    walk.finish();
}
