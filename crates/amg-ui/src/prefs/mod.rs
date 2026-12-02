//! User preferences (UI-11, spec §16): the [`Prefs`] model, `prefs.toml` persistence, the
//! module-page API ([`PrefsPageDef`], registered with
//! [`Registrar::prefs_page`](crate::module::Registrar::prefs_page)) and the Preferences
//! dialog ([`dialog`]).
//!
//! # File
//! `%APPDATA%\Amalgam\prefs.toml` ([`default_prefs_path`]). One table per page:
//!
//! ```toml
//! version = 1
//! [general]      # theme, units of new documents, preview debounce, autosave
//! [navigation]   # preset, custom drag table, orbit / zoom about the cursor, wheel direction
//! [graphics]     # display quality; backend and MSAA (after restart)
//! [shortcuts]    # command id = "Ctrl+K" (the shortcuts.toml shape; "" unbinds)
//! [implicit]     # one table per module page, owned by the module
//! ```
//!
//! **Unknown keys are kept.** A top-level table no page knows (a module that is not loaded, a
//! newer version) is carried in [`Prefs::modules`]; unknown keys inside the known tables are
//! carried in the raw table the file was read from. Both are written back on save.
//!
//! **Versioned.** [`PREFS_VERSION`] is written to `version`. Older files are migrated by
//! [`Prefs::from_toml`]; a file from a newer version is read as far as it is understood and
//! keeps its version number on save.
//!
//! **Damaged values never fail start-up.** A table that does not deserialise falls back to
//! its defaults (with a warning) and the rest of the file is still used.

pub mod dialog;
mod shortcuts;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Duration;

use amg_core::units::LengthUnit;
use serde::{Deserialize, Serialize};

use crate::nav::{NavAction, NavBindings, NavButton, NavMods, NavPreset};
use crate::scene::{DisplayQuality, SceneAdapter};
use crate::theme::Theme;

pub use dialog::{PrefsDialog, PrefsPage};

/// The schema version this build writes.
pub const PREFS_VERSION: u32 = 1;

/// Table names the framework pages own; a module page may not use them.
pub const RESERVED_TABLES: [&str; 5] =
    ["version", "general", "navigation", "graphics", "shortcuts"];

/// Everything in `prefs.toml`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Prefs {
    /// Schema version ([`PREFS_VERSION`] for files this build wrote).
    pub version: u32,
    /// General page.
    pub general: GeneralPrefs,
    /// Navigation page.
    pub navigation: NavPrefs,
    /// Graphics page.
    pub graphics: GraphicsPrefs,
    /// Shortcut overrides, command id → binding text (`""` unbinds); the `shortcuts.toml`
    /// shape, laid over that file's overrides.
    pub shortcuts: BTreeMap<String, String>,
    /// Module pages' tables and any top-level table no page knows, by name.
    #[serde(flatten)]
    pub modules: BTreeMap<String, toml::Value>,
    /// The table the file was read from (unknown keys inside the known tables).
    #[serde(skip)]
    raw: toml::Table,
}

impl Default for Prefs {
    fn default() -> Self {
        Prefs {
            version: PREFS_VERSION,
            general: GeneralPrefs::default(),
            navigation: NavPrefs::default(),
            graphics: GraphicsPrefs::default(),
            shortcuts: BTreeMap::new(),
            modules: BTreeMap::new(),
            raw: toml::Table::new(),
        }
    }
}

/// The General page.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GeneralPrefs {
    /// Light, dark or follow the OS.
    pub theme: Theme,
    /// Length unit of new documents.
    pub default_length_unit: LengthUnit,
    /// Delay between a dialog edit and its preview computation, ms.
    pub preview_debounce_ms: u32,
    /// Crash-recovery snapshot interval of documents with unsaved changes, seconds.
    pub autosave_s: u32,
}

impl Default for GeneralPrefs {
    fn default() -> Self {
        GeneralPrefs {
            theme: Theme::System,
            default_length_unit: LengthUnit::Millimetre,
            preview_debounce_ms: duration_ms(crate::preview::DEFAULT_PREVIEW_DEBOUNCE),
            autosave_s: u32::try_from(amg_doc::recovery::DEFAULT_SNAPSHOT_INTERVAL.as_secs())
                .unwrap_or(300),
        }
    }
}

impl GeneralPrefs {
    /// The preview debounce as a duration.
    pub fn preview_debounce(&self) -> Duration {
        Duration::from_millis(u64::from(self.preview_debounce_ms))
    }

    /// The autosave (recovery snapshot) interval; at least one second.
    pub fn autosave_interval(&self) -> Duration {
        Duration::from_secs(u64::from(self.autosave_s.max(1)))
    }
}

fn duration_ms(d: Duration) -> u32 {
    u32::try_from(d.as_millis()).unwrap_or(u32::MAX)
}

/// One row of a custom navigation table.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct NavDrag {
    /// The mouse button.
    pub button: NavButton,
    /// Modifiers held (exact match).
    #[serde(default)]
    pub mods: NavMods,
    /// What the drag does.
    pub action: NavAction,
}

/// The Navigation page.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct NavPrefs {
    /// Fusion, SolidWorks, Blender or Custom.
    pub preset: NavPreset,
    /// The drag table of [`NavPreset::Custom`] (empty: the Fusion table).
    pub custom: Vec<NavDrag>,
    /// Orbit about the point under the cursor (else the scene centre).
    pub orbit_about_cursor: bool,
    /// Zoom about the point under the cursor (else the view centre).
    pub zoom_to_cursor: bool,
    /// Reverse the wheel: turning it towards the user zooms in.
    pub reverse_wheel_zoom: bool,
}

impl Default for NavPrefs {
    fn default() -> Self {
        NavPrefs {
            preset: NavPreset::Fusion,
            custom: Vec::new(),
            orbit_about_cursor: true,
            zoom_to_cursor: true,
            reverse_wheel_zoom: false,
        }
    }
}

impl NavPrefs {
    /// The drag table of the chosen preset (the custom one for `Custom`).
    pub fn drags(&self) -> Vec<NavDrag> {
        if self.preset == NavPreset::Custom && !self.custom.is_empty() {
            return self.custom.clone();
        }
        let preset = match self.preset {
            NavPreset::Custom => NavPreset::Fusion,
            p => p,
        };
        preset
            .bindings()
            .drags
            .into_iter()
            .map(|(button, mods, action)| NavDrag {
                button,
                mods,
                action,
            })
            .collect()
    }

    /// The navigator's bindings.
    pub fn bindings(&self) -> NavBindings {
        NavBindings {
            drags: self
                .drags()
                .into_iter()
                .map(|d| (d.button, d.mods, d.action))
                .collect(),
            wheel_zoom_in_is_up: !self.reverse_wheel_zoom,
            orbit_about_cursor: self.orbit_about_cursor,
            zoom_to_cursor: self.zoom_to_cursor,
        }
    }
}

/// The graphics backend chosen at start-up.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GpuBackendPref {
    /// The platform default (DX12 on Windows); `AMG_WGPU_BACKEND` still wins.
    #[default]
    Auto,
    /// Direct3D 12.
    Dx12,
    /// Vulkan.
    Vulkan,
    /// WARP, the Windows software renderer (slow; for broken drivers).
    Warp,
}

impl GpuBackendPref {
    /// Every choice, in menu order.
    pub const ALL: [GpuBackendPref; 4] = [
        GpuBackendPref::Auto,
        GpuBackendPref::Dx12,
        GpuBackendPref::Vulkan,
        GpuBackendPref::Warp,
    ];

    /// Menu label.
    pub fn label(self) -> &'static str {
        match self {
            GpuBackendPref::Auto => "Automatic",
            GpuBackendPref::Dx12 => "DirectX 12",
            GpuBackendPref::Vulkan => "Vulkan",
            GpuBackendPref::Warp => "WARP (software)",
        }
    }

    /// The `AMG_WGPU_BACKEND` value (`amg_jobs::gpu::BackendSelection::parse`); `None` for
    /// the platform default.
    pub fn env_value(self) -> Option<&'static str> {
        match self {
            GpuBackendPref::Auto => None,
            GpuBackendPref::Dx12 => Some("dx12"),
            GpuBackendPref::Vulkan => Some("vulkan"),
            GpuBackendPref::Warp => Some("warp"),
        }
    }
}

/// The Graphics page.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GraphicsPrefs {
    /// Tessellation quality of displayed bodies (live).
    pub display_quality: DisplayQuality,
    /// Backend (applies after a restart).
    pub backend: GpuBackendPref,
    /// MSAA samples of the 3D view, 1 or 4 (applies after a restart).
    pub msaa: u32,
}

impl Default for GraphicsPrefs {
    fn default() -> Self {
        GraphicsPrefs {
            display_quality: DisplayQuality::Normal,
            backend: GpuBackendPref::Auto,
            msaa: 4,
        }
    }
}

impl GraphicsPrefs {
    /// The MSAA sample count the renderer accepts (1 or 4).
    pub fn msaa_samples(&self) -> u32 {
        if self.msaa <= 1 { 1 } else { 4 }
    }
}

/// `prefs.toml` cannot be read or written.
#[derive(Debug, thiserror::Error)]
pub enum PrefsError {
    /// Reading or writing the file.
    #[error("{path}: {source}")]
    Io {
        /// The file.
        path: PathBuf,
        /// The I/O error.
        source: std::io::Error,
    },
    /// The file is not TOML.
    #[error("prefs.toml is not valid TOML: {0}")]
    Parse(#[from] toml::de::Error),
    /// The preferences do not serialise (a module value TOML cannot hold).
    #[error("prefs.toml: {0}")]
    Serialize(#[from] toml::ser::Error),
}

impl Prefs {
    /// Parses `prefs.toml`. Older versions are migrated; a table that does not deserialise
    /// falls back to its defaults with a warning.
    ///
    /// # Errors
    /// [`PrefsError::Parse`] when the text is not TOML at all.
    pub fn from_toml(text: &str) -> Result<Prefs, PrefsError> {
        let mut raw: toml::Table = text.parse()?;
        migrate(&mut raw);
        let version = raw
            .get("version")
            .and_then(toml::Value::as_integer)
            .and_then(|v| u32::try_from(v).ok())
            .unwrap_or(PREFS_VERSION);
        if version > PREFS_VERSION {
            tracing::warn!(
                "prefs.toml is version {version}, this build knows {PREFS_VERSION}: unknown \
                 settings are kept but not used"
            );
        }
        let mut modules = BTreeMap::new();
        for (k, v) in &raw {
            if !RESERVED_TABLES.contains(&k.as_str()) {
                modules.insert(k.clone(), v.clone());
            }
        }
        Ok(Prefs {
            version,
            general: section(&raw, "general"),
            navigation: section(&raw, "navigation"),
            graphics: section(&raw, "graphics"),
            shortcuts: section(&raw, "shortcuts"),
            modules,
            raw,
        })
    }

    /// The `prefs.toml` text: the known values over the table the file was read from, so
    /// unknown keys survive.
    ///
    /// # Errors
    /// [`PrefsError::Serialize`] if a value cannot be written as TOML.
    pub fn to_toml(&self) -> Result<String, PrefsError> {
        Ok(toml::to_string(&self.to_table()?)?)
    }

    fn to_table(&self) -> Result<toml::Table, PrefsError> {
        let mut out = toml::Table::new();
        out.insert(
            "version".into(),
            toml::Value::Integer(i64::from(self.version.max(PREFS_VERSION))),
        );
        for (name, known) in [
            ("general", toml::Table::try_from(&self.general)?),
            ("navigation", toml::Table::try_from(&self.navigation)?),
            ("graphics", toml::Table::try_from(&self.graphics)?),
        ] {
            // Keys a newer version wrote come first; the values this build knows win.
            let mut t = self
                .raw
                .get(name)
                .and_then(toml::Value::as_table)
                .cloned()
                .unwrap_or_default();
            t.extend(known);
            out.insert(name.into(), toml::Value::Table(t));
        }
        if !self.shortcuts.is_empty() {
            out.insert(
                "shortcuts".into(),
                toml::Value::Table(toml::Table::try_from(&self.shortcuts)?),
            );
        }
        for (k, v) in &self.modules {
            if !RESERVED_TABLES.contains(&k.as_str()) {
                out.insert(k.clone(), v.clone());
            }
        }
        Ok(out)
    }

    /// Reads `path`. A missing file gives the defaults.
    ///
    /// # Errors
    /// [`PrefsError::Io`] when the file exists but cannot be read, [`PrefsError::Parse`] when
    /// it is not TOML.
    pub fn load(path: &Path) -> Result<Prefs, PrefsError> {
        match std::fs::read_to_string(path) {
            Ok(text) => Prefs::from_toml(&text),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Prefs::default()),
            Err(source) => Err(PrefsError::Io {
                path: path.to_owned(),
                source,
            }),
        }
    }

    /// Like [`Prefs::load`], but never fails: an unreadable or damaged file is logged, moved
    /// aside to `prefs.toml.bad` (so the next save does not lose it) and the defaults are used.
    pub fn load_or_default(path: &Path) -> Prefs {
        match Prefs::load(path) {
            Ok(p) => p,
            Err(e) => {
                tracing::warn!("{e}; using the default preferences");
                let bad = path.with_extension("toml.bad");
                if let Err(e) = std::fs::rename(path, &bad) {
                    tracing::warn!("cannot move the damaged file aside: {e}");
                }
                Prefs::default()
            }
        }
    }

    /// Writes `path` through a temporary file, creating the folder.
    ///
    /// # Errors
    /// [`PrefsError`] for a value TOML cannot hold or an I/O failure.
    pub fn save(&self, path: &Path) -> Result<(), PrefsError> {
        let text = self.to_toml()?;
        let io = |source| PrefsError::Io {
            path: path.to_owned(),
            source,
        };
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(io)?;
        }
        let tmp = path.with_extension("toml.tmp");
        std::fs::write(&tmp, text).map_err(io)?;
        std::fs::rename(&tmp, path).map_err(io)
    }

    /// A module page's table as stored (no defaults filled in).
    pub fn module(&self, id: &str) -> Option<&toml::Table> {
        self.modules.get(id).and_then(toml::Value::as_table)
    }

    /// A module page's table, created (empty) if missing. A non-table value under the name
    /// is replaced.
    pub fn module_mut(&mut self, id: &str) -> &mut toml::Table {
        let v = self
            .modules
            .entry(id.to_owned())
            .or_insert_with(|| toml::Value::Table(toml::Table::new()));
        if !v.is_table() {
            *v = toml::Value::Table(toml::Table::new());
        }
        match v {
            toml::Value::Table(t) => t,
            _ => unreachable!("replaced by a table above"),
        }
    }

    /// The table a module page edits: its defaults overlaid with the stored values (stored
    /// keys the page does not know are kept).
    pub fn module_effective(&self, page: &PrefsPageDef) -> toml::Table {
        let mut t = (page.defaults)();
        if let Some(stored) = self.module(page.id) {
            t.extend(stored.clone());
        }
        t
    }

    /// The shortcut overrides of this file laid over `base` (`shortcuts.toml`).
    pub fn shortcut_overrides(
        &self,
        base: &crate::shortcut::ShortcutOverrides,
    ) -> crate::shortcut::ShortcutOverrides {
        base.overlaid(self.shortcuts.iter().map(|(k, v)| (k.as_str(), v.as_str())))
    }
}

/// Deserialises one table, falling back to the defaults if it is missing or damaged.
fn section<T: Default + serde::de::DeserializeOwned>(raw: &toml::Table, name: &str) -> T {
    let Some(v) = raw.get(name) else {
        return T::default();
    };
    match v.clone().try_into() {
        Ok(t) => t,
        Err(e) => {
            tracing::warn!("prefs.toml [{name}]: {e}; using its defaults");
            T::default()
        }
    }
}

/// Brings an older file to [`PREFS_VERSION`]. Version 0 is a file without `version` (nothing
/// was written before version 1, so there is nothing to convert yet).
fn migrate(raw: &mut toml::Table) {
    let version = raw
        .get("version")
        .and_then(toml::Value::as_integer)
        .unwrap_or(0);
    if version < i64::from(PREFS_VERSION) {
        raw.insert(
            "version".into(),
            toml::Value::Integer(i64::from(PREFS_VERSION)),
        );
    }
}

/// `<config dir>/Amalgam/prefs.toml` (`%APPDATA%\Amalgam\prefs.toml` on Windows).
pub fn default_prefs_path() -> Option<PathBuf> {
    directories::BaseDirs::new().map(|d| d.config_dir().join("Amalgam").join("prefs.toml"))
}

// ---- module pages ---------------------------------------------------------------------------

/// A preferences page added by a module ([`Registrar::prefs_page`]).
///
/// The page owns the top-level table `id` of `prefs.toml`. The dialog hands `ui` a working
/// copy of the table ([`Prefs::module_effective`]: defaults overlaid with the stored values);
/// Apply / OK store it and call `apply`, which also runs at start-up. Keys the page does not
/// know are kept.
///
/// [`Registrar::prefs_page`]: crate::module::Registrar::prefs_page
#[derive(Clone, Copy, Debug)]
pub struct PrefsPageDef {
    /// Page id and table name (a module id, e.g. `"implicit"`); not one of
    /// [`RESERVED_TABLES`].
    pub id: &'static str,
    /// Title in the page list ("Implicit").
    pub title: &'static str,
    /// Sort key among the module pages (then the id); they follow the framework pages.
    pub order: i32,
    /// The page's default values.
    pub defaults: fn() -> toml::Table,
    /// Draws the page's widgets over the working copy.
    pub ui: fn(&mut egui::Ui, &mut toml::Table),
    /// Applies the stored values (start-up, Apply, OK). `None`: the module reads its table
    /// itself.
    pub apply: Option<fn(&toml::Table, &mut PrefsApplyCx<'_>)>,
}

/// What a module page may change when its preferences are applied.
pub struct PrefsApplyCx<'a> {
    pub(crate) scene: &'a mut SceneAdapter,
    pub(crate) jobs: &'a amg_jobs::JobSystem,
}

impl std::fmt::Debug for PrefsApplyCx<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PrefsApplyCx").finish_non_exhaustive()
    }
}

impl PrefsApplyCx<'_> {
    /// Sets (`Some`) or clears (`None`, the Graphics page's quality) the display quality of
    /// bodies whose tessellator has `key` as its
    /// [`quality_key`](crate::scene::BodyTessellator::quality_key). Bodies already shown are
    /// tessellated again in jobs.
    pub fn set_display_quality(&mut self, key: &'static str, q: Option<DisplayQuality>) {
        self.scene.set_quality_override(key, q, self.jobs);
    }

    /// The Graphics page's display quality (bodies without an override).
    pub fn display_quality(&self) -> DisplayQuality {
        self.scene.quality()
    }
}

/// Reads a string key of a module table (helper for module pages).
pub fn table_str<'a>(t: &'a toml::Table, key: &str) -> Option<&'a str> {
    t.get(key).and_then(toml::Value::as_str)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn everything_changed() -> Prefs {
        let mut p = Prefs {
            general: GeneralPrefs {
                theme: Theme::Light,
                default_length_unit: LengthUnit::Inch,
                preview_debounce_ms: 275,
                autosave_s: 42,
            },
            navigation: NavPrefs {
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
                        action: NavAction::Zoom,
                    },
                ],
                orbit_about_cursor: false,
                zoom_to_cursor: false,
                reverse_wheel_zoom: true,
            },
            graphics: GraphicsPrefs {
                display_quality: DisplayQuality::Fine,
                backend: GpuBackendPref::Vulkan,
                msaa: 1,
            },
            ..Prefs::default()
        };
        p.shortcuts
            .insert("sketch.line".into(), "Ctrl+Shift+L".into());
        p.shortcuts.insert("edit.redo".into(), String::new());
        p.module_mut("implicit")
            .insert("display_quality".into(), "fine".into());
        p
    }

    #[test]
    fn every_preference_round_trips_through_the_text() {
        let p = everything_changed();
        let text = p.to_toml().unwrap();
        let back = Prefs::from_toml(&text).unwrap();
        assert_eq!(back.general, p.general);
        assert_eq!(back.navigation, p.navigation);
        assert_eq!(back.graphics, p.graphics);
        assert_eq!(back.shortcuts, p.shortcuts);
        assert_eq!(back.modules, p.modules);
        assert_eq!(back.version, PREFS_VERSION);
        // And it is stable: a second trip writes the same text.
        assert_eq!(back.to_toml().unwrap(), text);
        // Defaults too.
        let d = Prefs::from_toml(&Prefs::default().to_toml().unwrap()).unwrap();
        assert_eq!(d.general, GeneralPrefs::default());
        assert_eq!(d.navigation, NavPrefs::default());
        assert_eq!(d.graphics, GraphicsPrefs::default());
    }

    #[test]
    fn unknown_keys_survive_a_save() {
        let text = r#"
version = 1
future_top_level = "kept"

[general]
theme = "Dark"
from_a_newer_build = 7

[graphics]
msaa = 1
ray_tracing = true

[unloaded_module]
answer = 42
nested = { deep = [1, 2, 3] }

[implicit]
display_quality = "preview"
not_known_by_the_page = "x"
"#;
        let mut p = Prefs::from_toml(text).unwrap();
        assert_eq!(p.general.theme, Theme::Dark);
        assert_eq!(p.graphics.msaa, 1);
        // Change something and save again.
        p.general.theme = Theme::Light;
        p.module_mut("implicit")
            .insert("display_quality".into(), "fine".into());
        let out = Prefs::from_toml(&p.to_toml().unwrap()).unwrap();
        let raw: toml::Table = p.to_toml().unwrap().parse().unwrap();
        assert_eq!(out.general.theme, Theme::Light);
        assert_eq!(raw["future_top_level"].as_str(), Some("kept"));
        assert_eq!(raw["general"]["from_a_newer_build"].as_integer(), Some(7));
        assert_eq!(raw["graphics"]["ray_tracing"].as_bool(), Some(true));
        assert_eq!(raw["unloaded_module"]["answer"].as_integer(), Some(42));
        assert_eq!(
            raw["unloaded_module"]["nested"]["deep"]
                .as_array()
                .map(Vec::len),
            Some(3)
        );
        assert_eq!(raw["implicit"]["display_quality"].as_str(), Some("fine"));
        assert_eq!(raw["implicit"]["not_known_by_the_page"].as_str(), Some("x"));
    }

    #[test]
    fn versions_migrate_and_newer_files_keep_their_version() {
        // Version 0: no `version` key.
        let p = Prefs::from_toml("[general]\ntheme = \"Light\"\n").unwrap();
        assert_eq!(p.version, PREFS_VERSION);
        assert_eq!(p.general.theme, Theme::Light);
        let raw: toml::Table = p.to_toml().unwrap().parse().unwrap();
        assert_eq!(raw["version"].as_integer(), Some(i64::from(PREFS_VERSION)));
        // A newer file keeps its number.
        let p = Prefs::from_toml("version = 9\n").unwrap();
        let raw: toml::Table = p.to_toml().unwrap().parse().unwrap();
        assert_eq!(raw["version"].as_integer(), Some(9));
    }

    #[test]
    fn a_damaged_table_falls_back_to_its_defaults_only() {
        let p = Prefs::from_toml(
            "[general]\ntheme = \"Purple\"\n[graphics]\nmsaa = 1\n[navigation]\npreset = \"Blender\"\n",
        )
        .unwrap();
        assert_eq!(p.general, GeneralPrefs::default());
        assert_eq!(p.graphics.msaa, 1);
        assert_eq!(p.navigation.preset, NavPreset::Blender);
        assert!(Prefs::from_toml("this is = = not toml").is_err());
    }

    #[test]
    fn files_round_trip_and_damaged_files_move_aside() {
        let dir = std::env::temp_dir().join(format!("amg-prefs-unit-{}", std::process::id()));
        let path = dir.join("nested").join("prefs.toml");
        assert_eq!(Prefs::load(&path).unwrap(), Prefs::default());
        let p = everything_changed();
        let t = std::time::Instant::now();
        p.save(&path).unwrap();
        let saved = t.elapsed();
        let back = Prefs::load(&path).unwrap();
        assert_eq!(back.general, p.general);
        assert_eq!(back.navigation, p.navigation);
        assert_eq!(back.graphics, p.graphics);
        assert_eq!(back.shortcuts, p.shortcuts);
        assert_eq!(back.modules, p.modules);
        println!("UI-11 prefs.toml save took {saved:?}");
        std::fs::write(&path, "not = = toml").unwrap();
        assert_eq!(Prefs::load_or_default(&path), Prefs::default());
        assert!(path.with_extension("toml.bad").exists());
        assert!(!path.exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn nav_prefs_build_the_navigator_table() {
        let mut n = NavPrefs {
            preset: NavPreset::Blender,
            ..NavPrefs::default()
        };
        assert_eq!(n.bindings(), NavPreset::Blender.bindings());
        n.reverse_wheel_zoom = true;
        n.orbit_about_cursor = false;
        let b = n.bindings();
        assert!(!b.wheel_zoom_in_is_up && !b.orbit_about_cursor && b.zoom_to_cursor);
        // Custom without rows is the Fusion table.
        n.preset = NavPreset::Custom;
        assert_eq!(n.bindings().drags, NavPreset::Fusion.bindings().drags);
    }

    #[test]
    fn module_tables_fill_in_defaults_and_keep_their_own_keys() {
        fn defaults() -> toml::Table {
            let mut t = toml::Table::new();
            t.insert("a".into(), 1.into());
            t.insert("b".into(), 2.into());
            t
        }
        let page = PrefsPageDef {
            id: "m",
            title: "M",
            order: 0,
            defaults,
            ui: |_, _| {},
            apply: None,
        };
        let mut p = Prefs::default();
        assert_eq!(p.module_effective(&page), defaults());
        p.module_mut("m").insert("b".into(), 5.into());
        p.module_mut("m").insert("c".into(), 9.into());
        let t = p.module_effective(&page);
        assert_eq!(t["a"].as_integer(), Some(1));
        assert_eq!(t["b"].as_integer(), Some(5));
        assert_eq!(t["c"].as_integer(), Some(9));
    }
}
