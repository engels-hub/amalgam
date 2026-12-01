//! Thread and hole standards (S04 §8, note §7): ISO metric coarse and fine threads (ISO 261 sizes
//! M1.6–M64, the ISO 68-1 basic profile, tap drills, ISO 273 clearance holes, counterbore and
//! countersink defaults for ISO 4762 / ISO 10642 screws). UNC/UNF come with SOL-25.
//!
//! The data lives in `crates/amg-features/data/threads/*.toml` (sources in the file headers),
//! embedded with `include_str!` and parsed once. The SOL-12 table test recomputes every derived
//! column from [`iso68_derived`].

use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

/// A thread standard (a table).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ThreadStandard {
    /// ISO metric, coarse pitch (ISO 261).
    IsoMetricCoarse,
    /// ISO metric, fine pitch (ISO 261).
    IsoMetricFine,
    /// Unified coarse (SOL-25; no table yet).
    Unc,
    /// Unified fine (SOL-25; no table yet).
    Unf,
}

impl ThreadStandard {
    /// The name shown in dialogs ("ISO Metric coarse").
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            ThreadStandard::IsoMetricCoarse => "ISO Metric coarse",
            ThreadStandard::IsoMetricFine => "ISO Metric fine",
            ThreadStandard::Unc => "UNC",
            ThreadStandard::Unf => "UNF",
        }
    }
}

/// A thread size: standard, designation (`"M6x1"`) and tolerance class (`"6H"` internal,
/// `"6g"` external). The class does not change the modelled (basic) geometry.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThreadSize {
    /// The table.
    pub standard: ThreadStandard,
    /// Designation as in the table (`"M6x1"`, `"M8x0.75"`).
    pub designation: String,
    /// Tolerance class (`"6H"`).
    pub class: String,
}

impl ThreadSize {
    /// An ISO metric size: `designation` is looked up in the coarse table first, then in the
    /// fine one; class `6H`.
    #[must_use]
    pub fn iso(designation: &str) -> ThreadSize {
        let standard = if rows(ThreadStandard::IsoMetricCoarse)
            .iter()
            .any(|r| r.designation == designation)
        {
            ThreadStandard::IsoMetricCoarse
        } else {
            ThreadStandard::IsoMetricFine
        };
        ThreadSize {
            standard,
            designation: designation.to_owned(),
            class: "6H".to_owned(),
        }
    }
}

/// One row of a thread table (mm; angles in radians).
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadRow {
    /// `"M6x1"`.
    pub designation: &'static str,
    /// Nominal (major) diameter `d = D`.
    pub nominal: f64,
    /// Pitch `P`.
    pub pitch: f64,
    /// Internal minor diameter `D1` (basic).
    pub minor_internal: f64,
    /// Pitch diameter `D2` (basic).
    pub pitch_diameter: f64,
    /// External minor diameter `d3` (basic).
    pub minor_external: f64,
    /// Tap drill diameter.
    pub tap_drill: f64,
    /// ISO 273 clearance hole diameters: fine, medium, coarse.
    pub clearance: [f64; 3],
    /// Counterbore `(diameter, depth)` for an ISO 4762 socket head cap screw, if it exists.
    pub counterbore: Option<(f64, f64)>,
    /// Countersink `(diameter, included angle in rad)` for an ISO 10642 screw, if it exists.
    pub countersink: Option<(f64, f64)>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRow {
    designation: String,
    nominal: f64,
    pitch: f64,
    minor_internal: f64,
    pitch_diameter: f64,
    minor_external: f64,
    tap_drill: f64,
    clearance: [f64; 3],
    #[serde(default)]
    counterbore: Option<[f64; 2]>,
    #[serde(default)]
    countersink: Option<[f64; 2]>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTable {
    row: Vec<RawRow>,
}

const ISO_COARSE: &str = include_str!("../../data/threads/iso_metric_coarse.toml");
const ISO_FINE: &str = include_str!("../../data/threads/iso_metric_fine.toml");

fn parse(text: &'static str) -> Vec<ThreadRow> {
    // The tables are embedded and checked by the unit tests, so a parse failure is a build bug.
    #[allow(clippy::expect_used, reason = "embedded data, covered by tests")]
    let raw: RawTable = toml::from_str(text).expect("embedded thread table parses");
    raw.row
        .into_iter()
        .map(|r| ThreadRow {
            // Parsed once per process (`OnceLock`), so the leak is bounded.
            designation: Box::leak(r.designation.into_boxed_str()),
            nominal: r.nominal,
            pitch: r.pitch,
            minor_internal: r.minor_internal,
            pitch_diameter: r.pitch_diameter,
            minor_external: r.minor_external,
            tap_drill: r.tap_drill,
            clearance: r.clearance,
            counterbore: r.counterbore.map(|[d, h]| (d, h)),
            countersink: r.countersink.map(|[d, a]| (d, a.to_radians())),
        })
        .collect()
}

/// The rows of a table, by nominal size then pitch descending; empty for a standard without a
/// table yet (UNC/UNF, SOL-25).
#[must_use]
pub fn rows(std: ThreadStandard) -> &'static [ThreadRow] {
    static COARSE: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    static FINE: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    match std {
        ThreadStandard::IsoMetricCoarse => COARSE.get_or_init(|| parse(ISO_COARSE)),
        ThreadStandard::IsoMetricFine => FINE.get_or_init(|| parse(ISO_FINE)),
        ThreadStandard::Unc | ThreadStandard::Unf => &[],
    }
}

/// The row of `size` (by standard and designation).
#[must_use]
pub fn lookup(size: &ThreadSize) -> Option<&'static ThreadRow> {
    rows(size.standard)
        .iter()
        .find(|r| r.designation == size.designation)
}

/// The ISO 68-1 basic profile of nominal diameter `nominal` and pitch `pitch`: `(D1, D2, d3)`
/// with `H = √3/2 P`, `D1 = D − 5/4 H`, `D2 = D − 3/4 H`, `d3 = d − 17/12 H`.
#[must_use]
pub fn iso68_derived(nominal: f64, pitch: f64) -> (f64, f64, f64) {
    let h = 3.0_f64.sqrt() / 2.0 * pitch;
    (
        nominal - 1.25 * h,
        nominal - 0.75 * h,
        nominal - 17.0 / 12.0 * h,
    )
}

/// Internal thread classes offered for tapped holes (ISO 965-1).
pub const INTERNAL_CLASSES: [&str; 5] = ["4H", "5H", "6H", "7H", "6G"];

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "table values are exact decimals")]
mod tests {
    use super::*;

    #[test]
    fn tables_parse_and_lookup_works() {
        assert_eq!(rows(ThreadStandard::IsoMetricCoarse).len(), 32);
        assert!(rows(ThreadStandard::IsoMetricFine).len() > 60);
        let m6 = lookup(&ThreadSize::iso("M6x1")).unwrap();
        assert_eq!(m6.tap_drill, 5.0);
        assert_eq!(m6.clearance, [6.4, 6.6, 7.0]);
        assert_eq!(
            ThreadSize::iso("M8x1").standard,
            ThreadStandard::IsoMetricFine
        );
        assert!(lookup(&ThreadSize::iso("M9x1")).is_none());
        assert!(rows(ThreadStandard::Unc).is_empty());
    }
}
