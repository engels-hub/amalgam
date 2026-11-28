//! AM-16: editing machine settings and saving them as user profiles. Temporary folders only.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use std::path::Path;

use amg_am::machine::{
    BedShape, MAX_EDIT_MM, Machine, MachineEdit, MachineKey, MachineLibrary, MachineSource,
    ProcessParams, machine_from_toml, machine_to_toml, profile_to_update, save_edited_profile,
};
use amg_core::glam::DVec2;

const KCM: &str = "builtin:creality/ender-3-v3-ke-kcm";

fn builtin(key: &str) -> Machine {
    MachineLibrary::builtin()
        .get(&MachineKey(key.to_owned()))
        .unwrap()
        .clone()
}

/// The owner's tweak: a 200 x 220 bed, here with height, origin and slots changed too.
fn tweak(base: &Machine) -> MachineEdit {
    MachineEdit {
        bed: BedShape::Rect {
            size: DVec2::new(200.0, 220.0),
        },
        height: 235.5,
        slicer_origin: DVec2::new(-2.5, 0.0),
        filament_slots: MachineEdit::of(base).filament_slots.map(|_| 5),
    }
}

fn toml_files(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    v.sort();
    v
}

#[test]
fn an_edit_changes_only_the_editable_settings() {
    let base = builtin(KCM);
    assert_eq!(base.edited(&MachineEdit::of(&base)).unwrap(), base);
    let m = base.edited(&tweak(&base)).unwrap();
    assert_eq!(m.volume.bed, tweak(&base).bed);
    assert_eq!(m.volume.height, 235.5);
    assert_eq!(m.volume.slicer_origin, DVec2::new(-2.5, 0.0));
    let mut back = m.clone();
    back.volume = base.volume.clone();
    let ProcessParams::Fff(f) = &mut back.process else {
        panic!()
    };
    assert_eq!(f.filament_slots, 5);
    f.filament_slots = 4;
    assert_eq!(back, base);
}

#[test]
fn invalid_edits_are_refused_naming_the_field() {
    let base = builtin(KCM);
    let ok = MachineEdit::of(&base);
    let rect = |x: f64, y: f64| MachineEdit {
        bed: BedShape::Rect {
            size: DVec2::new(x, y),
        },
        ..ok.clone()
    };
    let height = |height: f64| MachineEdit {
        height,
        ..ok.clone()
    };
    let origin = |x: f64| MachineEdit {
        slicer_origin: DVec2::new(x, 0.0),
        ..ok.clone()
    };
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, MAX_EDIT_MM + 1.0] {
        for (edit, field) in [
            (rect(bad, 220.0), "volume.bed"),
            (rect(220.0, bad), "volume.bed"),
            (height(bad), "volume.height"),
        ] {
            let e = base.edited(&edit).unwrap_err().to_string();
            assert!(e.contains(field), "{bad}: {e}");
        }
    }
    for bad in [
        f64::NAN,
        f64::INFINITY,
        MAX_EDIT_MM + 1.0,
        -MAX_EDIT_MM - 1.0,
    ] {
        let e = base.edited(&origin(bad)).unwrap_err().to_string();
        assert!(e.contains("volume.slicer_origin"), "{bad}: {e}");
    }
    let slots = MachineEdit {
        filament_slots: Some(0),
        ..ok.clone()
    };
    let e = base.edited(&slots).unwrap_err().to_string();
    assert!(e.contains("filament_slots"), "{e}");
    let resin = builtin("builtin:elegoo/mars-3-pro");
    let mut edit = MachineEdit::of(&resin);
    assert_eq!(edit.filament_slots, None);
    edit.filament_slots = Some(2);
    assert!(resin.edited(&edit).is_err());
}

#[test]
fn editing_a_built_in_saves_a_copy_that_round_trips_and_reloads() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path().join("machines");
    let base = builtin(KCM);
    let edited = base.edited(&tweak(&base)).unwrap();
    assert_eq!(profile_to_update(&base, &dir), None);

    let (saved, path) = save_edited_profile(&base, &edited, &dir).unwrap();
    assert_eq!(path, dir.join("builtin-creality-ender-3-v3-ke-kcm.toml"));
    assert_eq!(saved.key.0, "user:builtin-creality-ender-3-v3-ke-kcm");
    assert_eq!(saved.source, MachineSource::User { path: path.clone() });
    assert_eq!(saved.volume, edited.volume);
    assert_eq!(saved.process, edited.process);
    // The built-in is unchanged.
    assert_eq!(builtin(KCM), base);

    // TOML round trip, and a fresh library (a restart) loads the same machine.
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(machine_from_toml(&text).unwrap(), saved);
    assert_eq!(machine_from_toml(&machine_to_toml(&saved)).unwrap(), saved);
    let mut lib = MachineLibrary::builtin();
    assert!(lib.load_user_dir(&dir).is_empty());
    assert_eq!(lib.get(&saved.key), Some(&saved));
    assert_eq!(lib.get(&base.key), Some(&base));

    // A second edit of the built-in never replaces the first copy.
    let (second, _) = save_edited_profile(&base, &edited, &dir).unwrap();
    assert_eq!(second.key.0, "user:builtin-creality-ender-3-v3-ke-kcm-2");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
}

#[test]
fn editing_a_user_profile_updates_its_file_unless_it_changed() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    // A hand-written name with a space: the file is rewritten, not a sanitised sibling.
    std::fs::write(dir.join("My KE.toml"), machine_to_toml(&builtin(KCM))).unwrap();
    let mut lib = MachineLibrary::default();
    assert!(lib.load_user_dir(dir).is_empty());
    let base = lib.get(&MachineKey("user:My KE".into())).unwrap().clone();
    assert_eq!(profile_to_update(&base, dir), Some(dir.join("My KE.toml")));
    let edited = base.edited(&tweak(&base)).unwrap();
    let (saved, path) = save_edited_profile(&base, &edited, dir).unwrap();
    assert_eq!(saved.key, base.key);
    assert_eq!(path, dir.join("My KE.toml"));
    assert_eq!(saved, edited);
    assert_eq!(toml_files(dir), ["My KE.toml"], "no temporary file is left");
    let mut again = MachineLibrary::default();
    assert!(again.load_user_dir(dir).is_empty());
    assert_eq!(again.get(&base.key), Some(&saved));

    // `base` is now out of date: saving from it keeps the file and writes a new one.
    let before = std::fs::read_to_string(&path).unwrap();
    assert_eq!(profile_to_update(&base, dir), None);
    let mut other = MachineEdit::of(&base);
    other.height = 100.0;
    let (copy, copy_path) = save_edited_profile(&base, &base.edited(&other).unwrap(), dir).unwrap();
    assert_ne!(copy_path, path);
    assert_ne!(copy.key, base.key);
    assert_eq!(std::fs::read_to_string(&path).unwrap(), before);

    // The same profile with another machine folder in force is copied there, not rewritten.
    let elsewhere = dir.join("elsewhere");
    assert_eq!(profile_to_update(&saved, &elsewhere), None);
}
