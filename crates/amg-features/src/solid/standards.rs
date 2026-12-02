//! Thread and hole standards (S04 §8, note §7): ISO metric coarse and fine threads (ISO 261 sizes
//! M1.6–M64, the ISO 68-1 basic profile, tap drills, ISO 273 clearance holes, counterbore and
//! countersink defaults for ISO 4762 / ISO 10642 screws) and, since SOL-25, the Unified inch
//! series UNC and UNF (ASME B1.1 sizes, tap drills, clearance holes, counterbores for ASME B18.3
//! screws). Pipe threads (BSP/NPT) only on request (QUESTIONS #54).
//!
//! The data lives in `crates/amg-features/data/threads/*.toml` (sources in the file headers),
//! embedded with `include_str!` and parsed once. The SOL-12 table test recomputes every derived
//! column from [`iso68_derived`]. The Unified tables hold the published inch values; their basic
//! profile is the same 60° form as ISO 68-1, so `D1`/`D2` come from [`iso68_derived`] in mm and
//! `d3` is the UNR external minor diameter [`unr_minor`].
//!
//! [`infer`] picks the size that fits a cylinder (SOL-25: "Ø6 → M6×1").

use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

/// A thread standard (a table).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ThreadStandard {
    /// ISO metric, coarse pitch (ISO 261).
    IsoMetricCoarse,
    /// ISO metric, fine pitch (ISO 261).
    IsoMetricFine,
    /// Unified coarse, inch (ASME B1.1 UNC).
    Unc,
    /// Unified fine, inch (ASME B1.1 UNF).
    Unf,
}

impl ThreadStandard {
    /// Every standard, in the order sizes are inferred: ISO coarse, UNC, ISO fine, UNF (a
    /// coarse series wins a tie).
    pub const ALL: [ThreadStandard; 4] = [
        ThreadStandard::IsoMetricCoarse,
        ThreadStandard::Unc,
        ThreadStandard::IsoMetricFine,
        ThreadStandard::Unf,
    ];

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

    /// Unified (inch) rather than ISO metric.
    #[must_use]
    pub fn is_unified(self) -> bool {
        matches!(self, ThreadStandard::Unc | ThreadStandard::Unf)
    }

    /// The tolerance classes of this standard for an internal (nut, tapped hole) or external
    /// (bolt) thread; the first is the default (`6H` / `6g`, `2B` / `2A`).
    #[must_use]
    pub fn classes(self, internal: bool) -> &'static [&'static str] {
        match (self.is_unified(), internal) {
            (false, true) => &INTERNAL_CLASSES_DEFAULT_FIRST,
            (false, false) => &EXTERNAL_CLASSES,
            (true, true) => &UNIFIED_INTERNAL_CLASSES,
            (true, false) => &UNIFIED_EXTERNAL_CLASSES,
        }
    }

    /// The default tolerance class (`6H` / `6g`, `2B` / `2A`).
    #[must_use]
    pub fn default_class(self, internal: bool) -> &'static str {
        self.classes(internal)[0]
    }
}

/// A thread size: standard, designation (`"M6x1"`, `"1/4-20 UNC"`) and tolerance class (`"6H"`
/// internal, `"6g"` external, `"2B"` / `"2A"` Unified). The class does not change the modelled
/// (basic) geometry.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThreadSize {
    /// The table.
    pub standard: ThreadStandard,
    /// Designation as in the table (`"M6x1"`, `"M8x0.75"`, `"1/4-20 UNC"`).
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

    /// The size with `designation` in any table (ISO coarse, UNC, ISO fine, UNF; first match),
    /// with the standard's default internal or external class.
    #[must_use]
    pub fn find(designation: &str, internal: bool) -> Option<ThreadSize> {
        ThreadStandard::ALL.into_iter().find_map(|std| {
            rows(std)
                .iter()
                .any(|r| r.designation == designation)
                .then(|| ThreadSize {
                    standard: std,
                    designation: designation.to_owned(),
                    class: std.default_class(internal).to_owned(),
                })
        })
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
    /// External minor diameter `d3` (ISO 965-1; UNR for Unified).
    pub minor_external: f64,
    /// Tap drill diameter.
    pub tap_drill: f64,
    /// Clearance hole diameters: fine, medium, coarse (ISO 273; close, normal, loose for
    /// Unified).
    pub clearance: [f64; 3],
    /// Counterbore `(diameter, depth)` for an ISO 4762 / ASME B18.3 socket head cap screw, if
    /// it exists.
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

/// A Unified row as published (inches, threads per inch).
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawUnifiedRow {
    designation: String,
    nominal_in: f64,
    tpi: f64,
    tap_drill_in: f64,
    clearance_in: [f64; 3],
    #[serde(default)]
    counterbore_in: Option<[f64; 2]>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawUnifiedTable {
    row: Vec<RawUnifiedRow>,
}

const ISO_COARSE: &str = include_str!("../../data/threads/iso_metric_coarse.toml");
const ISO_FINE: &str = include_str!("../../data/threads/iso_metric_fine.toml");
const UNC: &str = include_str!("../../data/threads/unc.toml");
const UNF: &str = include_str!("../../data/threads/unf.toml");

/// Millimetres per inch.
pub const MM_PER_INCH: f64 = 25.4;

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

fn parse_unified(text: &'static str) -> Vec<ThreadRow> {
    #[allow(clippy::expect_used, reason = "embedded data, covered by tests")]
    let raw: RawUnifiedTable = toml::from_str(text).expect("embedded thread table parses");
    raw.row
        .into_iter()
        .map(|r| {
            let nominal = r.nominal_in * MM_PER_INCH;
            let pitch = MM_PER_INCH / r.tpi;
            let (d1, d2, _) = iso68_derived(nominal, pitch);
            ThreadRow {
                // Parsed once per process (`OnceLock`), so the leak is bounded.
                designation: Box::leak(r.designation.into_boxed_str()),
                nominal,
                pitch,
                minor_internal: d1,
                pitch_diameter: d2,
                minor_external: unr_minor(nominal, pitch),
                tap_drill: r.tap_drill_in * MM_PER_INCH,
                clearance: r.clearance_in.map(|c| c * MM_PER_INCH),
                counterbore: r
                    .counterbore_in
                    .map(|[d, h]| (d * MM_PER_INCH, h * MM_PER_INCH)),
                countersink: None,
            }
        })
        .collect()
}

/// The rows of a table (mm), by nominal size then pitch descending.
#[must_use]
pub fn rows(std: ThreadStandard) -> &'static [ThreadRow] {
    static COARSE: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    static FINE: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    static UNC_ROWS: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    static UNF_ROWS: OnceLock<Vec<ThreadRow>> = OnceLock::new();
    match std {
        ThreadStandard::IsoMetricCoarse => COARSE.get_or_init(|| parse(ISO_COARSE)),
        ThreadStandard::IsoMetricFine => FINE.get_or_init(|| parse(ISO_FINE)),
        ThreadStandard::Unc => UNC_ROWS.get_or_init(|| parse_unified(UNC)),
        ThreadStandard::Unf => UNF_ROWS.get_or_init(|| parse_unified(UNF)),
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

/// UNR external minor diameter (ASME B1.1, rounded root): `d3 = d − 11/8 H = d − 1.190785 P`.
#[must_use]
pub fn unr_minor(nominal: f64, pitch: f64) -> f64 {
    nominal - 11.0 / 8.0 * (3.0_f64.sqrt() / 2.0 * pitch)
}

/// Internal thread classes offered for tapped holes (ISO 965-1).
pub const INTERNAL_CLASSES: [&str; 5] = ["4H", "5H", "6H", "7H", "6G"];

/// [`INTERNAL_CLASSES`] with the default (`6H`) first.
const INTERNAL_CLASSES_DEFAULT_FIRST: [&str; 5] = ["6H", "4H", "5H", "7H", "6G"];

/// External thread classes (ISO 965-1), the default (`6g`) first.
pub const EXTERNAL_CLASSES: [&str; 6] = ["6g", "4g", "6e", "6f", "6h", "8g"];

/// Unified internal classes (ASME B1.1), the default (`2B`) first.
pub const UNIFIED_INTERNAL_CLASSES: [&str; 3] = ["2B", "1B", "3B"];

/// Unified external classes (ASME B1.1), the default (`2A`) first.
pub const UNIFIED_EXTERNAL_CLASSES: [&str; 3] = ["2A", "1A", "3A"];

/// How far a cylinder may be from the best size, relative to the size's nominal diameter,
/// before [`infer`] gives up (10 %).
pub const INFER_REL: f64 = 0.10;

/// The size that fits a cylinder of `diameter` (mm). An external thread (a rod) goes by the
/// nominal (major) diameter. An internal one (a hole) fits a size when the diameter lies between
/// its minor diameter `D1` and pitch diameter `D2` (a hole drilled with the tap drill fits), else
/// goes by the nearer of `D1` and the tap drill. Searches `standard`, or every table in
/// [`ThreadStandard::ALL`] order (on a tie within 1 µm the earlier standard and the coarser
/// pitch win). `None` when the best size misses by more than [`INFER_REL`] of its nominal
/// diameter. The class is the standard's default for the side.
#[must_use]
pub fn infer(
    diameter: f64,
    internal: bool,
    standard: Option<ThreadStandard>,
) -> Option<ThreadSize> {
    if !(diameter.is_finite() && diameter > 0.0) {
        return None;
    }
    let stds: &[ThreadStandard] = match &standard {
        Some(s) => std::slice::from_ref(s),
        None => &ThreadStandard::ALL,
    };
    let mut best: Option<(f64, ThreadStandard, &'static ThreadRow)> = None;
    for &std in stds {
        for row in rows(std) {
            let miss = if !internal {
                (diameter - row.nominal).abs()
            } else if (row.minor_internal..=row.pitch_diameter).contains(&diameter) {
                0.0
            } else {
                (diameter - row.minor_internal)
                    .abs()
                    .min((diameter - row.tap_drill).abs())
            };
            if best.is_none_or(|(m, _, _)| miss < m - 1e-3) {
                best = Some((miss, std, row));
            }
        }
    }
    let (miss, std, row) = best?;
    (miss <= INFER_REL * row.nominal).then(|| ThreadSize {
        standard: std,
        designation: row.designation.to_owned(),
        class: std.default_class(internal).to_owned(),
    })
}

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
        assert_eq!(rows(ThreadStandard::Unc).len(), 25);
        assert_eq!(rows(ThreadStandard::Unf).len(), 24);
        let q = lookup(&ThreadSize::find("1/4-20 UNC", false).unwrap()).unwrap();
        assert!((q.nominal - 6.35).abs() < 1e-12);
        assert!((q.pitch - 1.27).abs() < 1e-12);
    }

    #[test]
    fn infer_picks_the_size_of_a_cylinder() {
        let d = |x: f64, internal: bool| infer(x, internal, None).map(|s| s.designation);
        assert_eq!(d(6.0, false).as_deref(), Some("M6x1"));
        assert_eq!(d(6.35, false).as_deref(), Some("1/4-20 UNC"));
        assert_eq!(d(5.0, true).as_deref(), Some("M6x1"));
        assert_eq!(d(4.917, true).as_deref(), Some("M6x1"));
        assert_eq!(d(1000.0, false), None);
        let fine = infer(6.35, false, Some(ThreadStandard::Unf)).unwrap();
        assert_eq!(fine.designation, "1/4-28 UNF");
        assert_eq!(fine.class, "2A");
        assert_eq!(infer(6.0, true, None).unwrap().class, "6H");
        assert_eq!(infer(6.0, false, None).unwrap().class, "6g");
    }
}
