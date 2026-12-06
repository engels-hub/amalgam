//! SubD → NURBS B-rep conversion options (S09 Interfaces).
//!
//! FRM-16 adds only the option types, so `form.convert`'s `ConvertTarget::Brep` has its final
//! serde form; the conversion itself (`to_patches`, `to_brep`, `ConversionReport`) is FRM-06.

use serde::{Deserialize, Serialize};

/// How patches at extraordinary vertices are built.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ExtraordinaryMode {
    /// G1 bicubic patches with a double knot (Peters 2000; note §7).
    #[default]
    G1,
    /// Plain bicubic approximation.
    Approximate,
}

/// Options of the B-rep conversion.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BrepOpts {
    /// Extraordinary-vertex construction.
    pub extraordinary: ExtraordinaryMode,
    /// Merge regular patch grids into larger faces (FRM-11).
    pub packed: bool,
    /// Sewing tolerance, mm.
    pub sew_tol: f64,
}

impl Default for BrepOpts {
    /// G1, unpacked, `sew_tol` 1e-6 mm.
    fn default() -> Self {
        BrepOpts {
            extraordinary: ExtraordinaryMode::G1,
            packed: false,
            sew_tol: 1e-6,
        }
    }
}
