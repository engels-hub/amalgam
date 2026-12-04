//! Where the user material libraries live and how they load (MAT-03).
//!
//! The folder is `<config dir>/Amalgam/materials` (`*.toml`, one library each, MAT-07 format);
//! tests and the MAT-08 library management point it elsewhere with
//! [`set_user_library_dir`]. Loading runs on a Background job ([`load_libraries`] is the job
//! body): parsing many or large libraries must never block the UI thread.

use std::path::{Path, PathBuf};
use std::sync::Mutex;

use amg_materials::LibrarySet;

/// The folder override (`None` = the default folder).
static USER_DIR: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Points the user library folder at `dir` (`None`: back to the default). Process-wide;
/// panels pick it up at their next reload.
pub fn set_user_library_dir(dir: Option<PathBuf>) {
    *USER_DIR
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = dir;
}

/// `<config dir>/Amalgam/materials`.
pub fn default_user_library_dir() -> Option<PathBuf> {
    directories::BaseDirs::new().map(|d| d.config_dir().join("Amalgam").join("materials"))
}

/// The user library folder in force (`None` without a config folder).
pub fn user_library_dir() -> Option<PathBuf> {
    USER_DIR
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .clone()
        .or_else(default_user_library_dir)
}

/// The result of a library load.
#[derive(Debug)]
pub struct LoadedLibraries {
    /// The built-in library plus every user library that loaded.
    pub set: LibrarySet,
    /// One line per file that did not load ("<file>: <reason>").
    pub warnings: Vec<String>,
}

/// Loads the built-in library and the user libraries of `dir` (the job body). A missing
/// folder is not created and gives no warning: until the user makes a library there is
/// nothing to load.
pub fn load_libraries(dir: Option<&Path>) -> LoadedLibraries {
    let mut set = LibrarySet::builtin_only();
    let warnings = match dir {
        Some(d) if d.is_dir() => set
            .load_user_dir(d)
            .into_iter()
            .map(|e| e.to_string())
            .collect(),
        _ => Vec::new(),
    };
    LoadedLibraries { set, warnings }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "test code")]

    use super::*;

    #[test]
    fn a_missing_folder_is_not_created_and_loads_only_the_builtin_library() {
        let dir = std::env::temp_dir().join("amg-mat03-no-such-folder-xyz");
        let _ = std::fs::remove_dir_all(&dir);
        let l = load_libraries(Some(&dir));
        assert!(!dir.exists());
        assert!(l.warnings.is_empty());
        assert_eq!(l.set.libraries().count(), 1);
        let none = load_libraries(None);
        assert_eq!(none.set.libraries().count(), 1);
    }
}
