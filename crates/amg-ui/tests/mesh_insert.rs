//! MESH-32: the MESH tab's Insert Mesh button in the real app (`AppHarness`, egui_kittest). It
//! runs IO-15's File ▸ Import ▸ Insert Mesh… command.
//!
//! - Done-when 1: `the_mesh_toolbar_starts_with_insert_mesh_and_its_own_icon`,
//!   `the_button_opens_the_same_dialog_as_the_file_menu`.
//! - Done-when 2: `clicking_the_button_inserts_a_test_stl`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_doc::BodyGeom;
use amg_io::{ExportOptions, Format, Scene, SceneNode, SceneObject, Sink, ValidityPolicy};
use amg_ui::command::Placement;
use amg_ui::file::FileDialogRequest;
use amg_ui::icons::{self, IconCache};
use amg_ui::io::{INSERT_MESH_CMD, ImportDialog, set_prefs_path};
use amg_ui::mesh::{MESH_TAB, ops::GROUP_CREATE};
use amg_ui::module::IconId;
use amg_ui::testing::egui_kittest::kittest::Queryable;
use amg_ui::testing::{AppHarness, FakeFileDialog};
use egui::accesskit::Role;

const BUTTON: &str = "Insert Mesh…";

/// A fresh temporary folder, also holding the import preferences (never the user's).
struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Dir {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir =
            std::env::temp_dir().join(format!("amg-mesh32-{tag}-{}-{nanos}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        set_prefs_path(Some(dir.join("io-prefs.json")));
        Dir(dir)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// The app on the MESH tab with a fake native file dialog.
fn harness() -> (AppHarness, Arc<FakeFileDialog>) {
    amg_features::io::link();
    amg_features::mesh::link();
    let mut h = AppHarness::new();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    h.drive_until_idle();
    h.app_mut().select_tab(MESH_TAB);
    h.drive_until_idle();
    (h, fake)
}

/// Writes a closed sphere (radius 10 mm) as an STL file; returns its triangle count.
fn write_stl(path: &Path) -> usize {
    let mesh = amg_mesh::corpus::bench::geodesic_sphere(4, 10.0, None);
    let faces = mesh.face_count();
    let mut scene = Scene::default();
    scene.objects.push(SceneObject::new(Arc::new(mesh)));
    scene
        .roots
        .push(SceneNode::mesh(0, amg_core::Transform::IDENTITY));
    let opts = ExportOptions {
        validity: Some(ValidityPolicy::AllowInvalid),
        ..ExportOptions::default()
    };
    amg_io::export(
        &scene,
        Sink::Path(path),
        Format::Stl,
        &opts,
        &amg_jobs::JobCtx::detached(),
    )
    .unwrap();
    faces
}

/// Steps frames until `f` holds, panics after a minute.
fn wait(h: &mut AppHarness, what: &str, mut f: impl FnMut(&mut AppHarness) -> bool) {
    let t = Instant::now();
    loop {
        h.kittest().step();
        if f(h) {
            return;
        }
        assert!(t.elapsed() < Duration::from_secs(60), "timed out: {what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
}

fn click_toolbar_button(h: &mut AppHarness) {
    h.kittest().step();
    h.kittest()
        .get_by_role_and_label(Role::Button, BUTTON)
        .click();
    h.kittest().step();
}

fn wait_ready(h: &mut AppHarness) {
    wait(h, "import dialog ready", |h| {
        h.app()
            .dialog::<ImportDialog>()
            .is_some_and(ImportDialog::is_ready)
    });
}

fn textures_drawn(h: &mut AppHarness, id: IconId) -> bool {
    fn collect(shape: &egui::Shape, out: &mut Vec<egui::TextureId>) {
        match shape {
            egui::Shape::Vec(v) => v.iter().for_each(|s| collect(s, out)),
            egui::Shape::Mesh(m) => out.push(m.texture_id),
            egui::Shape::Rect(r) => out.push(r.fill_texture_id()),
            _ => {}
        }
    }
    let cache: IconCache = icons::cache(&h.kittest().ctx).expect("icon cache");
    let want = cache.texture_ids(id);
    let mut used = Vec::new();
    for s in &h.kittest().output().shapes {
        collect(&s.shape, &mut used);
    }
    want.iter().any(|t| used.contains(t))
}

#[test]
fn the_mesh_toolbar_starts_with_insert_mesh_and_its_own_icon() {
    let _dir = Dir::new("toolbar");
    let (mut h, _) = harness();
    let icon = {
        let reg = h.app().registry();
        assert_eq!(reg.groups(MESH_TAB)[0].id, GROUP_CREATE);
        let (pinned, def) = reg
            .group_commands(GROUP_CREATE)
            .next()
            .expect("a command in Create");
        assert_eq!(def.id, INSERT_MESH_CMD);
        assert!(pinned, "a top-level button");
        // One command in both places: no second flow.
        assert!(
            def.placements
                .iter()
                .any(|p| matches!(p, Placement::Menu { path, .. } if *path == "File/Import"))
        );
        assert_eq!(reg.commands().filter(|c| c.label == BUTTON).count(), 1);
        assert!(reg.has_icon(def.icon));
        let sharing: Vec<_> = reg
            .commands()
            .filter(|c| c.icon == def.icon)
            .map(|c| c.id)
            .collect();
        assert_eq!(sharing, [INSERT_MESH_CMD], "the icon is its own");
        def.icon
    };
    assert!(textures_drawn(&mut h, icon), "icon drawn in the toolbar");
    assert!(
        h.kittest()
            .query_by_role_and_label(Role::Button, BUTTON)
            .is_some()
    );
}

#[test]
fn the_button_opens_the_same_dialog_as_the_file_menu() {
    let dir = Dir::new("same");
    let file = dir.0.join("p.stl");
    write_stl(&file);
    let (mut h, fake) = harness();

    // What the dialog asked the file chooser for, and its window, then Cancel.
    let observe = |h: &mut AppHarness| -> FileDialogRequest {
        wait_ready(h);
        h.kittest().step();
        assert!(h.kittest().query_by_label("Insert Mesh").is_some(), "title");
        let request = fake.requests().pop().expect("a file request");
        click(h, "Cancel");
        h.drive_until_idle();
        assert!(h.app().dialog::<ImportDialog>().is_none());
        request
    };

    // The File menu runs the command by id.
    fake.answer(Some(file.clone()));
    h.app_mut().request_command(INSERT_MESH_CMD);
    let from_menu = observe(&mut h);

    fake.answer(Some(file.clone()));
    click_toolbar_button(&mut h);
    let from_toolbar = observe(&mut h);

    assert_eq!(fake.requests().len(), 2, "one file request per start");
    assert_eq!(format!("{from_toolbar:?}"), format!("{from_menu:?}"));
    assert_eq!(h.document().design().timeline().nodes().count(), 0);
}

#[test]
fn clicking_the_button_inserts_a_test_stl() {
    let dir = Dir::new("insert");
    let file = dir.0.join("part.stl");
    let faces = write_stl(&file);
    let (mut h, fake) = harness();
    // Enabled in an empty design (the other MESH commands need a mesh body).
    assert_eq!(h.document().evaluated().bodies().count(), 0);

    fake.answer(Some(file));
    click_toolbar_button(&mut h);
    wait_ready(&mut h);
    click(&mut h, "OK");
    wait(&mut h, "inserted", |h| {
        h.app().dialog::<ImportDialog>().is_none() && h.document().is_evaluated()
    });
    h.drive_until_idle();

    let ev = h.document().evaluated();
    let meshes: Vec<usize> = ev
        .bodies()
        .filter_map(|(_, b)| match &b.geom {
            BodyGeom::Mesh(m) => Some(m.face_count()),
            _ => None,
        })
        .collect();
    assert_eq!(meshes, [faces]);
    assert_eq!(h.document().undo_label(), Some("Insert part.stl"));
}
