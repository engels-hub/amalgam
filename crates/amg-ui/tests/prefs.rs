//! UI-11: preferences. `prefs.toml` round trips (unknown keys kept), the Navigation presets
//! through the dialog, the shortcut editor's conflict confirmation and the module-page API
//! (the implicit display quality).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::path::PathBuf;
use std::time::{Duration, Instant};

use amg_core::units::LengthUnit;
use amg_doc::{BodyId, Command, CreatedId, Document, FeatureBox};
use amg_features::implicit::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams};
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_ui::CmdId;
use amg_ui::nav::{NavAction, NavButton, NavMods, NavPreset};
use amg_ui::prefs::{
    GeneralPrefs, GpuBackendPref, GraphicsPrefs, NavDrag, NavPrefs, Prefs, PrefsPage,
};
use amg_ui::scene::{CpuSceneBackend, DisplayQuality, SceneAdapter};
use amg_ui::shortcut::ShortcutScope;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{Queryable as _, by};
use amg_ui::theme::Theme;
use egui::accesskit::Role;

const PREFERENCES: CmdId = CmdId("app.preferences");

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("amg-ui11-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn steps(h: &mut AppHarness) {
    for _ in 0..4 {
        h.kittest().step();
    }
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().get_by_label(label).click();
    steps(h);
}

/// Clicks the combo box showing `value`, then the entry `pick`.
fn choose(h: &mut AppHarness, value: &str, pick: &str) {
    h.kittest()
        .get(by().role(Role::ComboBox).value(value))
        .click();
    steps(h);
    click(h, pick);
}

fn open_prefs(h: &mut AppHarness) {
    h.app_mut().request_command(PREFERENCES);
    steps(h);
    assert!(h.app().preferences().is_some(), "the dialog is open");
    assert!(
        h.kittest().query_by_label("Preferences").is_some(),
        "the window is drawn"
    );
}

fn centre(h: &AppHarness) -> egui::Pos2 {
    h.camera_view().rect.center()
}

// ---- Done-when 1 -------------------------------------------------------------------------------

/// Every preference, set through the dialog's working copy and OK, is written to `prefs.toml`,
/// read back equal and applied to the running app; unknown keys of the file (an unloaded
/// module's table, a key a newer build wrote, a key the implicit page does not know) survive
/// the save.
#[test]
fn dw1_every_preference_round_trips_through_prefs_toml_and_unknown_keys_survive() {
    let dir = scratch("dw1");
    let path = dir.join("prefs.toml");
    std::fs::write(
        &path,
        r#"version = 1

[general]
theme = "Dark"
from_a_newer_build = "kept"

[unloaded_module]
answer = 42
nested = { list = [1, 2, 3] }

[implicit]
display_quality = "graphics"
page_does_not_know = true
"#,
    )
    .unwrap();
    let mut h = AppHarness::new();
    h.app_mut().set_prefs_path(Some(path.clone()));
    h.app_mut().set_prefs(Prefs::load(&path).unwrap());
    h.app_mut()
        .set_recovery(Some(amg_doc::RecoveryConfig::new(dir.join("recovery"))));
    h.drive_until_idle();
    assert_eq!(h.app().theme(), Theme::Dark, "loaded and applied");

    open_prefs(&mut h);
    // Every page is listed and draws.
    for (label, page) in [
        ("Navigation", PrefsPage::Navigation),
        ("Shortcuts", PrefsPage::Shortcuts),
        ("Graphics", PrefsPage::Graphics),
        ("Implicit", PrefsPage::Module("implicit")),
        ("General", PrefsPage::General),
    ] {
        click(&mut h, label);
        assert_eq!(h.app().preferences().unwrap().page(), page);
    }
    // The theme through its combo box, the rest in the working copy.
    choose(&mut h, "Dark", "Light");
    let general = GeneralPrefs {
        theme: Theme::Light,
        default_length_unit: LengthUnit::Inch,
        preview_debounce_ms: 275,
        autosave_s: 120,
    };
    let navigation = NavPrefs {
        preset: NavPreset::Custom,
        custom: vec![
            NavDrag {
                button: NavButton::Secondary,
                mods: NavMods::CTRL,
                action: NavAction::Orbit,
            },
            NavDrag {
                button: NavButton::Middle,
                mods: NavMods::NONE,
                action: NavAction::Pan,
            },
        ],
        orbit_about_cursor: false,
        zoom_to_cursor: false,
        reverse_wheel_zoom: true,
    };
    let graphics = GraphicsPrefs {
        display_quality: DisplayQuality::Fine,
        backend: GpuBackendPref::Vulkan,
        msaa: 1,
    };
    {
        let d = h.app_mut().preferences_mut().unwrap();
        assert_eq!(
            d.draft().general.theme,
            Theme::Light,
            "the combo box edits it"
        );
        let p = d.draft_mut();
        p.general = general.clone();
        p.navigation = navigation.clone();
        p.graphics = graphics.clone();
        p.shortcuts
            .insert("select.clear".into(), "Ctrl+Shift+K".into());
        d.module_mut("implicit")
            .unwrap()
            .insert("display_quality".into(), "preview".into());
    }
    // The pages draw the changed values.
    for label in ["Navigation", "Graphics", "Implicit", "Shortcuts", "General"] {
        click(&mut h, label);
    }
    assert!(h.kittest().query_by_label("Add binding").is_none());
    click(&mut h, "Navigation");
    assert!(
        h.kittest().query_by_label("Add binding").is_some(),
        "the custom table shows"
    );
    let t = Instant::now();
    click(&mut h, "OK");
    let ok_frames = t.elapsed();
    assert!(h.app().preferences().is_none(), "OK closes");

    // Written, and read back equal.
    let back = Prefs::load(&path).unwrap();
    assert_eq!(back.general, general);
    assert_eq!(back.navigation, navigation);
    assert_eq!(back.graphics, graphics);
    assert_eq!(
        back.shortcuts.get("select.clear").map(String::as_str),
        Some("Ctrl+Shift+K")
    );
    assert_eq!(
        back.module("implicit").unwrap()["display_quality"].as_str(),
        Some("preview")
    );
    assert_eq!(back.general, h.app().prefs().general);
    assert_eq!(back.navigation, h.app().prefs().navigation);
    assert_eq!(back.graphics, h.app().prefs().graphics);
    assert_eq!(back.shortcuts, h.app().prefs().shortcuts);
    assert_eq!(back.modules, h.app().prefs().modules);
    // Unknown keys survived.
    let raw: toml::Table = std::fs::read_to_string(&path).unwrap().parse().unwrap();
    assert_eq!(raw["version"].as_integer(), Some(1));
    assert_eq!(raw["general"]["from_a_newer_build"].as_str(), Some("kept"));
    assert_eq!(raw["unloaded_module"]["answer"].as_integer(), Some(42));
    assert_eq!(
        raw["unloaded_module"]["nested"]["list"]
            .as_array()
            .map(Vec::len),
        Some(3)
    );
    assert_eq!(raw["implicit"]["page_does_not_know"].as_bool(), Some(true));

    // Applied to the running app.
    let app = h.app();
    assert_eq!(app.theme(), Theme::Light);
    assert_eq!(app.navigator().bindings(), &navigation.bindings());
    assert_eq!(app.scene().quality(), DisplayQuality::Fine);
    assert_eq!(
        app.scene().quality_overrides().get("implicit"),
        Some(&DisplayQuality::Preview)
    );
    assert_eq!(
        app.shortcuts().resolve(
            egui::Key::K,
            egui::Modifiers::COMMAND | egui::Modifiers::SHIFT,
            &[ShortcutScope::Global]
        ),
        Some(CmdId("select.clear"))
    );
    assert_eq!(
        app.recovery_config().unwrap().snapshot_interval,
        Duration::from_secs(120)
    );
    assert_eq!(
        h.app_mut().preview_driver().debounce(),
        Duration::from_millis(275)
    );
    // New documents: the unit, the navigation and the preview delay; no undo step, not dirty.
    h.app_mut().new_document();
    h.drive_until_idle();
    let doc = h.app().active_document();
    assert_eq!(
        doc.document.design().meta().default_units.length,
        LengthUnit::Inch
    );
    assert!(!doc.document.history().can_undo());
    assert!(!doc.document.is_dirty());
    assert_eq!(h.app().navigator().bindings(), &navigation.bindings());
    assert_eq!(
        h.app_mut().preview_driver().debounce(),
        Duration::from_millis(275)
    );
    // A fresh app built from the file is configured the same.
    let mut fresh = AppHarness::new();
    fresh.app_mut().set_prefs(Prefs::load(&path).unwrap());
    assert_eq!(fresh.app().prefs().general, general);
    assert_eq!(fresh.app().navigator().bindings(), &navigation.bindings());
    println!("UI-11 DW1: OK (apply + save + 4 frames) took {ok_frames:?}");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Cancel and Esc drop the working copy; Restore Defaults resets the shown page only.
#[test]
fn cancel_esc_and_restore_defaults() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    open_prefs(&mut h);
    h.app_mut()
        .preferences_mut()
        .unwrap()
        .draft_mut()
        .general
        .preview_debounce_ms = 999;
    click(&mut h, "Cancel");
    assert!(h.app().preferences().is_none());
    assert_eq!(h.app().prefs().general.preview_debounce_ms, 150);

    open_prefs(&mut h);
    h.app_mut()
        .preferences_mut()
        .unwrap()
        .draft_mut()
        .general
        .preview_debounce_ms = 999;
    h.key(egui::Key::Escape);
    steps(&mut h);
    assert!(h.app().preferences().is_none(), "Esc closes");
    assert_eq!(h.app().prefs().general.preview_debounce_ms, 150);

    open_prefs(&mut h);
    {
        let p = h.app_mut().preferences_mut().unwrap().draft_mut();
        p.general.preview_debounce_ms = 999;
        p.graphics.msaa = 1;
    }
    click(&mut h, "Restore Defaults");
    let d = h.app().preferences().unwrap().draft();
    assert_eq!(
        d.general,
        GeneralPrefs::default(),
        "the shown page is reset"
    );
    assert_eq!(d.graphics.msaa, 1, "other pages are not");
    click(&mut h, "Graphics");
    assert!(
        h.kittest()
            .query_by_label("Restart Amalgam to use the new graphics settings.")
            .is_some()
    );
    // Apply keeps the dialog open.
    click(&mut h, "Apply");
    assert!(h.app().preferences().is_some());
    assert_eq!(h.app().prefs().graphics.msaa, 1);
}

// ---- Done-when 2 -------------------------------------------------------------------------------

/// Picking Blender on the Navigation page (combo box, OK) makes a middle drag orbit and
/// Shift+middle pan; under the default Fusion preset the same drags did the opposite.
#[test]
fn dw2_blender_preset_makes_middle_drag_orbit_and_shift_middle_pan() {
    let dir = scratch("dw2");
    let path = dir.join("prefs.toml");
    let mut h = AppHarness::new();
    h.app_mut().set_prefs_path(Some(path.clone()));
    h.drive_until_idle();
    let c = centre(&h);
    let mid = egui::PointerButton::Middle;

    // Fusion first: plain middle pans.
    let before = h.app().active_document().camera;
    h.drag(mid, egui::Modifiers::NONE, c, c + egui::vec2(60.0, 0.0), 5);
    let after = h.app().active_document().camera;
    assert!(
        after.target.distance(before.target) > 1.0,
        "Fusion: MMB pans"
    );

    open_prefs(&mut h);
    click(&mut h, "Navigation");
    choose(&mut h, "Fusion", "Blender");
    assert!(
        h.kittest()
            .query_by_label("Pan: Shift+Middle drag")
            .is_some(),
        "the page shows the preset's table"
    );
    click(&mut h, "OK");
    assert_eq!(h.app().prefs().navigation.preset, NavPreset::Blender);
    assert_eq!(
        Prefs::load(&path).unwrap().navigation.preset,
        NavPreset::Blender,
        "saved"
    );
    h.drive_until_idle();

    // Middle drag orbits: the target stays, the distance stays, the view turns.
    let before = h.app().active_document().camera;
    h.drag(mid, egui::Modifiers::NONE, c, c + egui::vec2(80.0, 0.0), 6);
    let after = h.app().active_document().camera;
    let d0 = before.eye - before.target;
    let d1 = after.eye - after.target;
    assert!(
        after.target.distance(before.target) < 1e-9,
        "orbit keeps the target"
    );
    assert!(
        (d0.length() - d1.length()).abs() < 1e-6,
        "orbit keeps the distance"
    );
    let turned = d0.normalize().dot(d1.normalize()).clamp(-1.0, 1.0).acos();
    assert!(turned > 0.1, "the view turned by {turned} rad");
    println!("UI-11 DW2: Blender MMB orbit turned the view by {turned:.3} rad");

    // Shift+middle pans: eye and target move together.
    let before = after;
    h.drag(mid, egui::Modifiers::SHIFT, c, c + egui::vec2(0.0, 50.0), 5);
    let after = h.app().active_document().camera;
    let moved = after.target.distance(before.target);
    assert!(moved > 1.0, "Shift+MMB pans ({moved} mm)");
    assert!(((after.eye - after.target) - (before.eye - before.target)).length() < 1e-6);
    println!("UI-11 DW2: Blender Shift+MMB pan moved the target {moved:.2} mm");

    // Ctrl+middle zooms: same direction, shorter or longer distance.
    let before = after;
    h.drag(
        mid,
        egui::Modifiers::COMMAND,
        c,
        c + egui::vec2(0.0, 40.0),
        5,
    );
    let after = h.app().active_document().camera;
    let r = after.eye.distance(after.target) / before.eye.distance(before.target);
    assert!((r - 1.0).abs() > 1e-3, "Ctrl+MMB zooms (ratio {r})");
    std::fs::remove_dir_all(&dir).unwrap();
}

// ---- Done-when 3 -------------------------------------------------------------------------------

/// Assigning `S` (Search commands) to "Clear selection" names the owner and changes nothing
/// until "Reassign"; "Keep current" drops it; reassigning moves the key on OK.
#[test]
fn dw3_an_in_use_shortcut_shows_the_conflict_and_keeps_the_old_binding_until_confirmed() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let s = |h: &AppHarness| {
        h.app().shortcuts().resolve(
            egui::Key::S,
            egui::Modifiers::NONE,
            &[ShortcutScope::Global],
        )
    };
    assert_eq!(s(&h), Some(CmdId("app.search")));

    open_prefs(&mut h);
    click(&mut h, "Shortcuts");
    h.app_mut()
        .preferences_mut()
        .unwrap()
        .set_shortcut_filter("clear selection");
    steps(&mut h);

    // Capture S for "Clear selection".
    click(&mut h, "Change shortcut: Clear selection");
    assert_eq!(
        h.app().preferences().unwrap().capturing(),
        Some(CmdId("select.clear"))
    );
    h.key(egui::Key::S);
    steps(&mut h);
    let d = h.app().preferences().unwrap().draft();
    assert_eq!(h.app().preferences().unwrap().capturing(), None);
    assert_eq!(
        h.app().preferences().unwrap().pending_conflict(),
        Some((CmdId("select.clear"), "S".to_owned(), CmdId("app.search")))
    );
    assert!(
        h.kittest()
            .query_by_label_contains("is already assigned to “Search commands”")
            .is_some(),
        "the conflict is shown"
    );
    // Nothing changed yet: not in the working copy, not in the app, and S did not run search.
    assert!(!d.shortcuts.contains_key("select.clear"));
    assert!(!d.shortcuts.contains_key("app.search"));
    assert_eq!(s(&h), Some(CmdId("app.search")));
    assert!(
        !h.app().search().is_open(),
        "the key went to the editor only"
    );

    // "Keep current" drops the new binding.
    click(&mut h, "Keep current");
    let d = h.app().preferences().unwrap();
    assert_eq!(d.pending_conflict(), None);
    assert!(d.draft().shortcuts.is_empty());

    // Again, then confirm.
    click(&mut h, "Change shortcut: Clear selection");
    h.key(egui::Key::S);
    steps(&mut h);
    assert!(h.app().preferences().unwrap().pending_conflict().is_some());
    click(&mut h, "Reassign");
    let d = h.app().preferences().unwrap().draft();
    assert_eq!(
        d.shortcuts.get("select.clear").map(String::as_str),
        Some("S")
    );
    assert_eq!(d.shortcuts.get("app.search").map(String::as_str), Some(""));
    assert_eq!(
        s(&h),
        Some(CmdId("app.search")),
        "the app changes on OK only"
    );
    click(&mut h, "OK");
    assert_eq!(s(&h), Some(CmdId("select.clear")));
    assert!(
        h.app()
            .shortcuts()
            .shortcuts_of(CmdId("app.search"))
            .is_empty()
    );
    assert!(h.app().shortcuts().conflicts().is_empty());

    // A free key is assigned at once; Esc while capturing cancels only the capture.
    open_prefs(&mut h);
    click(&mut h, "Shortcuts");
    h.app_mut()
        .preferences_mut()
        .unwrap()
        .set_shortcut_filter("search commands");
    steps(&mut h);
    click(&mut h, "Change shortcut: Search commands");
    h.key(egui::Key::Escape);
    steps(&mut h);
    let d = h
        .app()
        .preferences()
        .expect("Esc cancelled the capture, not the dialog");
    assert_eq!(d.capturing(), None);
    click(&mut h, "Change shortcut: Search commands");
    h.kittest().key_press_modifiers(
        egui::Modifiers::COMMAND | egui::Modifiers::SHIFT,
        egui::Key::F,
    );
    steps(&mut h);
    let d = h.app().preferences().unwrap();
    assert_eq!(d.pending_conflict(), None);
    assert_eq!(
        d.draft().shortcuts.get("app.search").map(String::as_str),
        Some("Ctrl+Shift+F")
    );
    click(&mut h, "Reset shortcut: Search commands");
    assert!(
        !h.app()
            .preferences()
            .unwrap()
            .draft()
            .shortcuts
            .contains_key("app.search"),
        "Reset goes back to the default"
    );
    click(&mut h, "Cancel");
}

// ---- module pages ------------------------------------------------------------------------------

fn implicit_doc() -> (Document, BodyId) {
    amg_features::implicit::link();
    let mut doc = Document::new("ui11");
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(ImplicitPrimitiveFeature::placed(
                PrimitiveParams::torus("15 mm", "4 mm"),
                PlacementParams::at(["0 mm", "0 mm", "0 mm"]),
            )),
            context: root,
            name: None,
        })
        .unwrap();
    let CreatedId::Feature(f) = out.created[0] else {
        panic!("{:?}", out.created)
    };
    (doc, BodyId { origin: f, slot: 0 })
}

fn wait_idle(scene: &mut SceneAdapter) {
    let start = Instant::now();
    while scene.pending() > 0 {
        scene.poll();
        assert!(start.elapsed() < Duration::from_secs(300), "display hangs");
        std::thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(scene.take_failures(), Vec::new());
}

/// The scene side of the implicit page: a quality override re-meshes only the implicit
/// bodies, in jobs, and following the Graphics quality again changes nothing when it is
/// equal.
#[test]
fn a_quality_override_remeshes_implicit_bodies_in_jobs() {
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let (mut doc, body) = implicit_doc();
    let mut scene = SceneAdapter::new(
        Box::new(CpuSceneBackend::new()),
        amg_ui::UiRegistry::build().tessellators(),
    );
    doc.recompute_blocking(&jobs).unwrap();
    let events = doc.drain_events();
    scene.handle_events(&events, doc.design(), doc.evaluated(), &jobs);
    wait_idle(&mut scene);
    let normal = scene.display_mesh(body).unwrap().triangle_count();

    let t = Instant::now();
    scene.set_quality_override("implicit", Some(DisplayQuality::Fine), &jobs);
    let ui = t.elapsed();
    assert!(scene.pending() > 0, "re-meshed on a job");
    wait_idle(&mut scene);
    let fine = scene.display_mesh(body).unwrap().triangle_count();
    assert!(fine > normal, "finer: {fine} > {normal} triangles");
    println!("UI-11 implicit override: UI thread {ui:?}; {normal} -> {fine} triangles");

    // Same quality again: nothing to do.
    scene.set_quality_override("implicit", Some(DisplayQuality::Fine), &jobs);
    assert_eq!(scene.pending(), 0);
    // The Graphics quality does not reach overridden bodies.
    scene.change_quality(DisplayQuality::Preview, &jobs);
    assert_eq!(scene.pending(), 0, "the implicit body keeps its override");
    // Back to "Same as Graphics" (Preview now): re-meshed.
    scene.set_quality_override("implicit", None, &jobs);
    assert!(scene.pending() > 0);
    wait_idle(&mut scene);
    assert!(scene.quality_overrides().is_empty());
}

/// The Implicit page (registered by `amg-ui::implicit` through `Registrar::prefs_page`):
/// picking "Fine (slow)" and Apply sets the scene override and stores `[implicit]`.
#[test]
fn the_implicit_module_page_sets_the_display_quality() {
    let pages = amg_ui::UiRegistry::build().prefs_pages();
    assert!(
        pages
            .iter()
            .any(|p| p.id == "implicit" && p.title == "Implicit"),
        "registered"
    );
    let mut h = AppHarness::new();
    h.drive_until_idle();
    assert!(
        h.app().scene().quality_overrides().is_empty(),
        "default: follow Graphics"
    );
    open_prefs(&mut h);
    click(&mut h, "Implicit");
    choose(&mut h, "Same as Graphics", "Fine (slow)");
    click(&mut h, "Apply");
    assert_eq!(
        h.app().scene().quality_overrides().get("implicit"),
        Some(&DisplayQuality::Fine)
    );
    assert_eq!(
        h.app().prefs().module("implicit").unwrap()["display_quality"].as_str(),
        Some("fine")
    );
    // Restore Defaults on the page, OK: back to following the Graphics page.
    click(&mut h, "Restore Defaults");
    click(&mut h, "OK");
    assert!(h.app().scene().quality_overrides().is_empty());
    // A new scene backend keeps the preference.
    h.app_mut().scene_mut().set_quality_override(
        "implicit",
        Some(DisplayQuality::Preview),
        &JobSystem::new(JobSystemConfig::default()).unwrap(),
    );
    h.app_mut()
        .set_scene_backend(Box::new(CpuSceneBackend::new()));
    assert_eq!(
        h.app().scene().quality_overrides().get("implicit"),
        Some(&DisplayQuality::Preview)
    );
}

/// The command is in the File menu with Ctrl+, and search finds it by "settings".
#[test]
fn preferences_command_menu_shortcut_and_search() {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    assert_eq!(
        h.app().shortcuts().resolve(
            egui::Key::Comma,
            egui::Modifiers::COMMAND,
            &[ShortcutScope::Global]
        ),
        Some(PREFERENCES)
    );
    h.kittest()
        .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::Comma);
    steps(&mut h);
    assert!(h.app().preferences().is_some(), "Ctrl+, opens it");
    // While it is open, shortcuts are off: S does not open search.
    h.key(egui::Key::S);
    steps(&mut h);
    assert!(!h.app().search().is_open());
    click(&mut h, "Cancel");
    let index = amg_ui::search::SearchIndex::build(h.app().registry());
    let hits = index.search("settings", &amg_ui::search::Recency::new());
    assert!(
        hits.iter().take(5).any(|hit| hit.id == PREFERENCES),
        "search finds it: {hits:?}"
    );
}
