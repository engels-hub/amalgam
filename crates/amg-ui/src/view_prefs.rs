//! The user's view preferences (RND-17): settings of the 3D view that persist between runs,
//! kept apart from the documents.
//!
//! One JSON file (`view-prefs.json` in the user's config folder). Reads never fail the UI: a
//! missing or damaged file gives the defaults. The app passes the path to
//! [`crate::viewport::RenderViewport::with_prefs_path`]; without one nothing is read or written,
//! so tests never touch the user's file.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Everything remembered about the view.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ViewPrefs {
    /// Draw the ground grid. Default: on.
    pub ground_grid: bool,
}

impl Default for ViewPrefs {
    fn default() -> Self {
        ViewPrefs { ground_grid: true }
    }
}

impl ViewPrefs {
    /// The preferences in `path`; the defaults if it is missing or damaged.
    pub fn load(path: &Path) -> ViewPrefs {
        match std::fs::read(path) {
            Ok(bytes) => serde_json::from_slice(&bytes).unwrap_or_else(|e| {
                tracing::warn!(
                    "{}: {e}; using the default view preferences",
                    path.display()
                );
                ViewPrefs::default()
            }),
            Err(_) => ViewPrefs::default(),
        }
    }

    /// Writes the preferences to `path` (through a temporary file, creating the folder).
    ///
    /// # Errors
    /// The I/O error of the folder, the write or the rename.
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let tmp = path.with_extension("json.tmp");
        let json = serde_json::to_vec_pretty(self).map_err(std::io::Error::other)?;
        std::fs::write(&tmp, json)?;
        std::fs::rename(&tmp, path)
    }
}

/// `<config dir>/Amalgam/view-prefs.json`.
pub fn default_view_prefs_path() -> Option<PathBuf> {
    directories::BaseDirs::new().map(|d| d.config_dir().join("Amalgam").join("view-prefs.json"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_grid_setting_round_trips_and_defaults_to_on() {
        let dir = std::env::temp_dir().join(format!("amg-view-prefs-{}", std::process::id()));
        let path = dir.join("nested").join("view-prefs.json");
        assert!(ViewPrefs::load(&path).ground_grid, "no file: the default");
        for shown in [false, true] {
            ViewPrefs { ground_grid: shown }.save(&path).unwrap();
            assert_eq!(ViewPrefs::load(&path).ground_grid, shown);
        }
        // A file from before a setting existed, and a damaged one.
        std::fs::write(&path, "{}").unwrap();
        assert_eq!(ViewPrefs::load(&path), ViewPrefs::default());
        std::fs::write(&path, "not json").unwrap();
        assert_eq!(ViewPrefs::load(&path), ViewPrefs::default());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
