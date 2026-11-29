//! Editing a machine profile (AM-16): the settings a user may tweak (bed size, height, bed
//! origin, filament slots) and saving the result as a user profile. Built-in and imported
//! profiles are never written; editing one saves a user copy.

use std::path::{Path, PathBuf};

use amg_core::glam::DVec2;

use super::library::{profile_error, user_copy_toml};
use super::{BedShape, Machine, MachineLibrary, MachineSource, ProcessParams, machine_from_toml};
use crate::AmError;

/// Largest bed size, height or origin offset (either sign) an edit accepts, mm. The plate grid
/// is drawn every 10 mm, so a mistyped huge size must not get through.
pub const MAX_EDIT_MM: f64 = 10_000.0;

/// The editable settings of a [`Machine`].
#[derive(Clone, Debug, PartialEq)]
pub struct MachineEdit {
    /// Bed outline.
    pub bed: BedShape,
    /// Printable height, mm.
    pub height: f64,
    /// Plate-frame position of the slicer origin (0, 0); may be zero or negative.
    pub slicer_origin: DVec2,
    /// Filament slots (FFF only; `None` leaves them, and is the only valid value otherwise).
    pub filament_slots: Option<u8>,
}

impl MachineEdit {
    /// The current settings of `m`.
    pub fn of(m: &Machine) -> MachineEdit {
        MachineEdit {
            bed: m.volume.bed.clone(),
            height: m.volume.height,
            slicer_origin: m.volume.slicer_origin,
            filament_slots: match &m.process {
                ProcessParams::Fff(f) => Some(f.filament_slots),
                _ => None,
            },
        }
    }
}

impl Machine {
    /// A validated copy of `self` with the settings of `edit`; key, source and everything else
    /// are kept (keep-out areas included).
    ///
    /// # Errors
    /// [`AmError::Machine`] naming the field: a size that is not positive, a value beyond
    /// [`MAX_EDIT_MM`], fewer slots than nozzles, or slots on a machine that has none.
    pub fn edited(&self, edit: &MachineEdit) -> Result<Machine, AmError> {
        let invalid = |reason: String| AmError::Machine {
            key: self.key.0.clone(),
            reason,
        };
        let mut m = self.clone();
        m.volume.bed = edit.bed.clone();
        m.volume.height = edit.height;
        m.volume.slicer_origin = edit.slicer_origin;
        if let Some(slots) = edit.filament_slots {
            match &mut m.process {
                ProcessParams::Fff(f) => f.filament_slots = slots,
                _ => {
                    return Err(invalid(
                        "`process.filament_slots` exists on FFF machines only".into(),
                    ));
                }
            }
        }
        m.validate()?;
        let (lo, hi) = m.volume.bed_rect();
        let origin = m.volume.slicer_origin;
        for (field, v) in [
            ("volume.bed", (hi - lo).max_element()),
            ("volume.height", m.volume.height),
            ("volume.slicer_origin", origin.abs().max_element()),
        ] {
            if v > MAX_EDIT_MM {
                return Err(invalid(format!(
                    "`{field}` must be at most {MAX_EDIT_MM} mm, got {v}"
                )));
            }
        }
        Ok(m)
    }
}

/// True if the file `path` still holds exactly `base`.
fn holds(path: &Path, base: &Machine) -> bool {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|s| machine_from_toml(&s).ok())
        .is_some_and(|mut m| {
            m.key = base.key.clone();
            m.source = base.source.clone();
            m == *base
        })
}

/// The file [`save_edited_profile`] would rewrite: `base` is a user profile of `dir` and its
/// file still holds it. `None` means a new copy is written.
pub fn profile_to_update(base: &Machine, dir: &Path) -> Option<PathBuf> {
    let MachineSource::User { path } = &base.source else {
        return None;
    };
    let stem = path.file_stem()?.to_str()?;
    (path.parent() == Some(dir)
        && base.key.0.strip_prefix("user:") == Some(stem)
        && holds(path, base))
    .then(|| path.clone())
}

/// Saves `edited` (made from `base` with [`Machine::edited`]) as a user profile in `dir` and
/// returns it with its new key and source, and the file.
///
/// A user profile of `dir` is rewritten in place (atomically) if its file still holds `base`.
/// Anything else (built-in, imported, a file that changed or is gone) becomes a new file
/// through [`MachineLibrary::save_user_new`], which never replaces one.
///
/// # Errors
/// The profile is invalid or the file cannot be written.
pub fn save_edited_profile(
    base: &Machine,
    edited: &Machine,
    dir: &Path,
) -> Result<(Machine, PathBuf), AmError> {
    edited.validate()?;
    let (key, path) = match profile_to_update(base, dir) {
        Some(path) => {
            let stem = base.key.0.trim_start_matches("user:");
            let tmp = path.with_extension(format!("toml.{}.tmp", std::process::id()));
            std::fs::write(&tmp, user_copy_toml(edited, stem, &path))
                .and_then(|()| std::fs::rename(&tmp, &path))
                .map_err(|e| {
                    let _ = std::fs::remove_file(&tmp);
                    profile_error(&path, e)
                })?;
            (base.key.clone(), path)
        }
        None => {
            let mut one = MachineLibrary::default();
            one.insert(edited.clone())?;
            one.save_user_new(&edited.key, dir)?
        }
    };
    let mut saved = edited.clone();
    saved.key = key;
    saved.source = MachineSource::User { path: path.clone() };
    Ok((saved, path))
}
