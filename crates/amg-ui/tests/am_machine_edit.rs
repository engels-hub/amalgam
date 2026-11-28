//! AM-16: the Edit Machine dialog in the real app (`AppHarness`, kittest). The settings and the
//! user machine folder are temporary; the real user profile folder is never touched.
//!
//! - editing a built-in's bed in the New Setup picker saves a user copy that the setup uses;
//! - values that are ≤ 0 or not numbers are refused with a message;
//! - the saved profile reloads after a restart and is updated in place;
//! - the plate scene and the out-of-volume check follow an edit of the active setup's machine.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "test code"
)]

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use amg_am::machine::{
    BedShape, Machine, MachineKey, MachineLibrary, MachineSource, ProcessParams, machine_from_toml,
};
use amg_core::glam::{DVec2, DVec3};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Command, Dependency, FeatureBox, FeatureError,
    FeatureOutput, RecomputeCtx,
};
use amg_features::am::{PrintSetup, setups};
use amg_mesh::IndexedMesh;
use amg_ui::CommitBatch;
use amg_ui::am::settings::{self, AmSettings};
use amg_ui::am::{
    AM, AmLayer, EDIT_MACHINE, EDIT_MACHINE_SETTINGS, EditMachineDialog, ItemStatus, NEW_SETUP,
    NewSetupDialog, OUT_OF_VOLUME_TINT, active_setup,
};
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::kittest::{NodeT, Queryable};
use serde::{Deserialize, Serialize};

const KCM: &str = "builtin:creality/ender-3-v3-ke-kcm";
const COPY: &str = "user:builtin-creality-ender-3-v3-ke-kcm";
const COPY_FILE: &str = "builtin-creality-ender-3-v3-ke-kcm.toml";

// ---- fixtures ---------------------------------------------------------------------------------

static MESHES: Mutex<Vec<Arc<IndexedMesh>>> = Mutex::new(Vec::new());

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct TestMesh {
    key: usize,
}

impl amg_doc::Feature for TestMesh {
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

amg_doc::register_feature!(TestMesh, "uitest.am16_source", version = 1);

/// An axis-aligned box from the origin to `s`.
fn cuboid(s: DVec3) -> IndexedMesh {
    let p = (0..8u32)
        .map(|i| {
            DVec3::new(
                if i & 1 == 0 { 0.0 } else { s.x },
                if i & 2 == 0 { 0.0 } else { s.y },
                if i & 4 == 0 { 0.0 } else { s.z },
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
    IndexedMesh::new(p, tris).unwrap()
}

fn add_mesh(h: &mut AppHarness, m: IndexedMesh) -> BodyId {
    amg_features::mesh::link();
    amg_features::am::link();
    let key = {
        let mut t = MESHES.lock().unwrap();
        t.push(Arc::new(m));
        t.len() - 1
    };
    let root = h.document().design().root();
    h.app_mut().submit(CommitBatch {
        label: "Mesh".into(),
        commands: vec![Command::AddFeature {
            at: None,
            feature: FeatureBox::new(TestMesh { key }),
            context: root,
            name: None,
        }],
    });
    h.drive_until_idle();
    h.document()
        .evaluated()
        .bodies()
        .map(|(id, _)| id)
        .max()
        .expect("a mesh body")
}

/// A fresh temporary folder holding the settings and the user machine folder.
fn configure(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("amg-am16-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    settings::set_settings_path(Some(d.join("am-settings.json")));
    settings::save(AmSettings {
        slicer: None,
        handoff_dir: Some(d.join("handoff")),
        machines_dir: Some(d.join("machines")),
    });
    d
}

fn files(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .map(|r| {
            r.map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

fn builtin_kcm() -> Machine {
    MachineLibrary::builtin()
        .get(&MachineKey(KCM.to_owned()))
        .unwrap()
        .clone()
}

fn step(h: &mut AppHarness) {
    h.kittest().step();
    h.drive_until_idle();
    h.kittest().step();
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    step(h);
}

/// Replaces the text of the field `label` by typing.
fn type_over(h: &mut AppHarness, label: &str, text: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).focus();
    h.kittest().step();
    h.kittest()
        .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    h.kittest().step();
    if text.is_empty() {
        h.kittest().key_press(egui::Key::Backspace);
    } else {
        h.kittest().get_by_label(label).type_text(text);
    }
    h.kittest().step();
    h.kittest().step();
}

fn value(h: &mut AppHarness, label: &str) -> String {
    h.kittest()
        .get_by_label(label)
        .accesskit_node()
        .value()
        .unwrap_or_default()
}

fn shows(h: &mut AppHarness, text: &str) -> bool {
    h.kittest().query_all_by_label(text).next().is_some()
}

fn ok_disabled(h: &mut AppHarness) -> bool {
    h.kittest()
        .get_by_label("OK")
        .accesskit_node()
        .is_disabled()
}

fn select(h: &mut AppHarness, body: BodyId) {
    let sel = &mut h.app_mut().active_document_mut().selection;
    sel.clear();
    sel.add(
        SelItem::from_target(PickTarget::Body {
            body,
            instance: 0,
            sub: None,
        })
        .unwrap(),
    );
}

fn open_new_setup(h: &mut AppHarness) {
    h.run_command(NEW_SETUP);
    step(h);
}

fn picker(h: &AppHarness) -> &NewSetupDialog {
    h.app().dialog::<NewSetupDialog>().expect("the picker")
}

fn newest_setup(h: &AppHarness) -> PrintSetup {
    let (_, s) = setups(h.document().design()).pop().expect("a setup");
    s.expect("a valid record")
}

fn rect(m: &Machine) -> DVec2 {
    match &m.volume.bed {
        BedShape::Rect { size } => *size,
        other => panic!("{other:?}"),
    }
}

fn layer(h: &AppHarness) -> &AmLayer {
    h.app().doc_layer::<AmLayer>().expect("plate layer")
}

fn status(h: &AppHarness) -> ItemStatus {
    layer(h).status().first().cloned().expect("item status")
}

/// Whether the scene draws an item in the out-of-volume tint.
fn tinted(h: &mut AppHarness) -> bool {
    h.scene()
        .backend()
        .as_any()
        .downcast_ref::<amg_ui::scene::CpuSceneBackend>()
        .expect("CPU backend")
        .instances()
        .any(|(_, d)| d.visible && d.material.base_color == OUT_OF_VOLUME_TINT)
}

// ---- Done-when 1 ------------------------------------------------------------------------------

#[test]
fn editing_a_built_in_bed_saves_a_user_copy_that_the_setup_uses() {
    let dir = configure("builtin");
    let machines = dir.join("machines");
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../amg-am/data/machines/creality-ender-3-v3-ke-kcm.toml");
    let source_before = std::fs::read(&source).unwrap();

    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, cuboid(DVec3::splat(10.0)));
    select(&mut h, body);
    open_new_setup(&mut h);
    assert_eq!(picker(&h).machine.0, KCM);

    // Cancel in the editor writes nothing and returns to the picker.
    click(&mut h, EDIT_MACHINE_SETTINGS);
    assert_eq!(value(&mut h, "Bed X"), "220");
    assert_eq!(value(&mut h, "Bed Y"), "220");
    assert_eq!(value(&mut h, "Height (Z)"), "240");
    assert_eq!(value(&mut h, "Filament slots"), "4");
    type_over(&mut h, "Bed X", "150");
    click(&mut h, "Cancel");
    assert!(files(&machines).is_empty());
    assert_eq!(picker(&h).machine.0, KCM);

    // OK without a change writes nothing either.
    click(&mut h, EDIT_MACHINE_SETTINGS);
    click(&mut h, "OK");
    assert!(files(&machines).is_empty());
    assert_eq!(picker(&h).machine.0, KCM);

    click(&mut h, EDIT_MACHINE_SETTINGS);
    type_over(&mut h, "Bed X", "200");
    click(&mut h, "OK");
    assert_eq!(files(&machines), [COPY_FILE]);
    assert_eq!(picker(&h).machine.0, COPY, "the copy is selected");
    assert!(matches!(picker(&h).save_message(), Some(Ok(_))));

    click(&mut h, "OK");
    assert!(h.app().dialog::<NewSetupDialog>().is_none());
    let s = newest_setup(&h);
    assert_eq!(s.machine.key.0, COPY);
    assert_eq!(rect(&s.machine), DVec2::new(200.0, 220.0));
    assert_eq!(s.plates[0].items[0].placement.xy, DVec2::new(100.0, 110.0));

    // The built-in is as it was.
    assert_eq!(std::fs::read(&source).unwrap(), source_before);
    assert_eq!(rect(&builtin_kcm()), DVec2::new(220.0, 220.0));
    open_new_setup(&mut h);
    let kept = picker(&h)
        .machines()
        .find(|m| m.key.0 == KCM)
        .expect("still listed");
    assert_eq!(*kept, builtin_kcm());
}

// ---- Done-when 2 ------------------------------------------------------------------------------

#[test]
fn invalid_values_are_refused_with_a_message() {
    let dir = configure("invalid");
    let mut h = AppHarness::new();
    h.drive_until_idle();
    open_new_setup(&mut h);
    click(&mut h, EDIT_MACHINE_SETTINGS);
    assert!(!ok_disabled(&mut h));

    let not_a_number = |label: &str, text: &str| {
        format!("{label}: \"{text}\" is not a number (use . for decimals)")
    };
    let positive = |label: &str| format!("{label} must be greater than 0 mm");
    let slots = "Filament slots must be a whole number from 1 to 255".to_owned();
    let cases: Vec<(&str, &str, String)> = vec![
        ("Bed X", "0", positive("Bed X")),
        ("Bed X", "-200", positive("Bed X")),
        ("Bed X", "abc", not_a_number("Bed X", "abc")),
        ("Bed X", "", not_a_number("Bed X", "")),
        ("Bed X", "nan", not_a_number("Bed X", "nan")),
        ("Bed X", "inf", not_a_number("Bed X", "inf")),
        ("Bed X", "1e9", "Bed X must be at most 10000 mm".to_owned()),
        ("Bed Y", "0", positive("Bed Y")),
        ("Bed Y", "220,5", not_a_number("Bed Y", "220,5")),
        ("Height (Z)", "-1", positive("Height (Z)")),
        ("Height (Z)", "tall", not_a_number("Height (Z)", "tall")),
        ("Origin X", "left", not_a_number("Origin X", "left")),
        ("Origin Y", "", not_a_number("Origin Y", "")),
        ("Filament slots", "0", slots.clone()),
        ("Filament slots", "-1", slots.clone()),
        ("Filament slots", "2.5", slots.clone()),
        ("Filament slots", "four", slots.clone()),
        ("Filament slots", "256", slots),
    ];
    for (field, text, message) in cases {
        let good = value(&mut h, field);
        type_over(&mut h, field, text);
        assert_eq!(value(&mut h, field), text, "{field}");
        assert!(shows(&mut h, &message), "{field} = {text:?}: {message}");
        assert!(ok_disabled(&mut h), "{field} = {text:?}");
        click(&mut h, "OK");
        let d = h.app_mut().dialog_mut::<NewSetupDialog>().expect("open");
        let editor = d.editor_mut().expect("the editor stays open");
        assert!(editor.save().is_err(), "{field} = {text:?}");
        type_over(&mut h, field, &good);
        assert!(!ok_disabled(&mut h), "{field} restored to {good:?}");
    }
    assert!(files(&dir.join("machines")).is_empty(), "nothing written");

    // A zero or negative origin is a position, not a size.
    type_over(&mut h, "Origin X", "-5");
    type_over(&mut h, "Origin Y", "0");
    assert!(!ok_disabled(&mut h));
    click(&mut h, "OK");
    assert_eq!(files(&dir.join("machines")), [COPY_FILE]);
}

// ---- Done-when 3 ------------------------------------------------------------------------------

#[test]
fn the_edited_profile_round_trips_and_reloads_after_a_restart() {
    let dir = configure("restart");
    let machines = dir.join("machines");
    let edited = {
        let mut h = AppHarness::new();
        h.drive_until_idle();
        open_new_setup(&mut h);
        click(&mut h, EDIT_MACHINE_SETTINGS);
        for (field, text) in [
            ("Bed X", "200.25"),
            ("Bed Y", "219.5"),
            ("Height (Z)", "236"),
            ("Origin X", "-1.5"),
            ("Origin Y", "2"),
            ("Filament slots", "5"),
        ] {
            type_over(&mut h, field, text);
        }
        click(&mut h, "OK");
        let d = picker(&h);
        d.machines()
            .find(|m| m.key == d.machine)
            .expect("the copy")
            .clone()
    };
    assert_eq!(edited.key.0, COPY);
    assert_eq!(rect(&edited), DVec2::new(200.25, 219.5));
    assert_eq!(edited.volume.height, 236.0);
    assert_eq!(edited.volume.slicer_origin, DVec2::new(-1.5, 2.0));
    let ProcessParams::Fff(f) = &edited.process else {
        panic!()
    };
    assert_eq!(f.filament_slots, 5);
    let path = machines.join(COPY_FILE);
    assert_eq!(edited.source, MachineSource::User { path: path.clone() });
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(machine_from_toml(&text).unwrap(), edited);

    // Restart: the settings are read again and a new app loads the user folder.
    settings::set_settings_path(Some(dir.join("am-settings.json")));
    let mut h = AppHarness::new();
    h.drive_until_idle();
    open_new_setup(&mut h);
    assert!(picker(&h).warnings().is_empty());
    let loaded = picker(&h)
        .machines()
        .find(|m| m.key.0 == COPY)
        .expect("listed after the restart")
        .clone();
    assert_eq!(loaded, edited);
    h.app_mut().dialog_mut::<NewSetupDialog>().unwrap().machine = loaded.key.clone();

    // Editing a user profile rewrites its own file.
    click(&mut h, EDIT_MACHINE_SETTINGS);
    assert_eq!(value(&mut h, "Bed X"), "200.25");
    type_over(&mut h, "Bed X", "201");
    click(&mut h, "OK");
    assert_eq!(files(&machines), [COPY_FILE]);
    assert_eq!(picker(&h).machine.0, COPY);
    click(&mut h, "OK");
    assert_eq!(rect(&newest_setup(&h).machine), DVec2::new(201.0, 219.5));
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(
        rect(&machine_from_toml(&text).unwrap()),
        DVec2::new(201.0, 219.5)
    );
}

// ---- Done-when 4 ------------------------------------------------------------------------------

#[test]
fn the_plate_scene_and_fit_check_use_the_edited_size() {
    let dir = configure("scene");
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, cuboid(DVec3::new(210.0, 10.0, 30.0)));
    select(&mut h, body);
    open_new_setup(&mut h);
    click(&mut h, "OK");
    h.app_mut().set_workspace(AM);
    step(&mut h);
    step(&mut h);
    assert_eq!(status(&h).message, None, "210 mm fits the 220 mm bed");
    assert!(!tinted(&mut h));
    let drawn = |h: &AppHarness| {
        let v = layer(h).drawn_volume().expect("a drawn plate").clone();
        (v.bed_rect().1, v.height)
    };
    assert_eq!(drawn(&h), (DVec2::new(220.0, 220.0), 240.0));
    let undo = h.document().history().stack().applied();

    // A narrower and lower machine: the item sticks out 5 mm on each side and is too tall.
    h.run_command(EDIT_MACHINE);
    step(&mut h);
    assert!(h.app().dialog::<EditMachineDialog>().is_some());
    type_over(&mut h, "Bed X", "200");
    type_over(&mut h, "Height (Z)", "25");
    click(&mut h, "OK");
    step(&mut h);
    assert!(h.app().dialog::<EditMachineDialog>().is_none());
    assert_eq!(files(&dir.join("machines")), [COPY_FILE]);
    assert_eq!(
        h.document().history().stack().applied(),
        undo + 1,
        "one undo entry"
    );
    let (_, s) = active_setup(h.document().design(), None).unwrap();
    assert_eq!(s.machine.key.0, COPY);
    assert_eq!(rect(&s.machine), DVec2::new(200.0, 220.0));
    assert_eq!(drawn(&h), (DVec2::new(200.0, 220.0), 25.0));
    // Centred at x = 110 on the old bed: 5 .. 215 against 0 .. 200.
    assert_eq!(
        status(&h).message.as_deref(),
        Some("5.0 mm too tall, 15.0 mm outside the bed")
    );
    assert!(tinted(&mut h));

    // Undo restores the setup's machine (the saved profile stays); redo applies it again.
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    step(&mut h);
    assert_eq!(status(&h).message, None);
    assert_eq!(drawn(&h), (DVec2::new(220.0, 220.0), 240.0));
    assert!(!tinted(&mut h));
    assert_eq!(files(&dir.join("machines")), [COPY_FILE]);
    h.app_mut().request_redo(doc);
    step(&mut h);
    assert!(status(&h).message.is_some());

    // Widening it again edits the user profile in place and the item fits.
    h.run_command(EDIT_MACHINE);
    step(&mut h);
    type_over(&mut h, "Bed X", "230");
    type_over(&mut h, "Height (Z)", "240");
    click(&mut h, "OK");
    step(&mut h);
    assert_eq!(files(&dir.join("machines")), [COPY_FILE]);
    assert_eq!(drawn(&h), (DVec2::new(230.0, 220.0), 240.0));
    assert_eq!(status(&h).message, None);
    assert!(!tinted(&mut h));
}

#[test]
fn the_slot_count_stays_above_the_slots_the_plate_uses() {
    let dir = configure("slots");
    let mut h = AppHarness::new();
    let body = add_mesh(&mut h, cuboid(DVec3::splat(10.0)));
    select(&mut h, body);
    open_new_setup(&mut h);
    click(&mut h, "OK");
    let (key, mut s) = active_setup(h.document().design(), None).unwrap();
    s.plates[0].items[0].filament = Some(3);
    h.app_mut().submit(CommitBatch {
        label: "Filament".into(),
        commands: vec![s.command(key)],
    });
    h.drive_until_idle();
    h.app_mut().set_workspace(AM);
    step(&mut h);

    h.run_command(EDIT_MACHINE);
    step(&mut h);
    type_over(&mut h, "Filament slots", "2");
    assert!(shows(
        &mut h,
        "Filament slots must be a whole number from 3 to 255 (a plate item uses that slot)"
    ));
    assert!(ok_disabled(&mut h));
    type_over(&mut h, "Filament slots", "3");
    click(&mut h, "OK");
    assert_eq!(files(&dir.join("machines")), [COPY_FILE]);
    let ProcessParams::Fff(f) = newest_setup(&h).machine.process else {
        panic!()
    };
    assert_eq!(f.filament_slots, 3);
}
