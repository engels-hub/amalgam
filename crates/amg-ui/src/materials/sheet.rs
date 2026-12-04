//! The property sheet of the material browser (MAT-03): every value of a [`Material`] as text
//! in the user's display units, with its provenance (source title, quality, specimen,
//! standard, note) for the tooltip and a flag for `estimate` values.
//!
//! Pure functions over the material; the panel draws the rows and builds them only when the
//! shown material or the display units change.

use amg_core::units::{FormatSpec, FormatStyle, LengthUnit, Quantity, Unit, format_quantity};
use amg_doc::UnitPrefs;
use amg_materials::{
    AmProcess, Category, Directional, Elastic, Hardness, Material, MaterialFamily, Plasticity,
    Quality, SourceKind, TempRange, ValueProv,
};

/// The unit family values are shown in: metric, or US customary for designs in inches or feet.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UnitSystem {
    /// g/cm³, GPa / MPa, °C (the units of the datasheets).
    Metric,
    /// g/cm³ (the unit table has no lb/in³), Msi / ksi as ksi, °F.
    Imperial,
}

impl UnitSystem {
    /// The system of a design's default units: inches and feet are imperial.
    pub fn of(prefs: &UnitPrefs) -> UnitSystem {
        match prefs.length {
            LengthUnit::Inch | LengthUnit::Foot => UnitSystem::Imperial,
            _ => UnitSystem::Metric,
        }
    }
}

/// One line of the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetRow {
    /// Property name ("Young's modulus").
    pub label: String,
    /// Value with unit ("2.68 GPa").
    pub value: String,
    /// Provenance tooltip lines; `None` for descriptive rows (name, category, ...).
    pub provenance: Option<Vec<String>>,
    /// The value is an `estimate` (drawn with a warning glyph).
    pub estimate: bool,
}

/// A titled group of rows ("Mechanical").
#[derive(Clone, Debug, PartialEq)]
pub struct SheetGroup {
    /// Group title.
    pub title: &'static str,
    /// Rows, in display order.
    pub rows: Vec<SheetRow>,
}

/// Display name of a category.
pub fn category_label(c: Category) -> &'static str {
    match c {
        Category::Polymer => "Polymer",
        Category::PolymerComposite => "Polymer composite",
        Category::Elastomer => "Elastomer",
        Category::Photopolymer => "Photopolymer",
        Category::Metal => "Metal",
        Category::Ceramic => "Ceramic",
        Category::Other => "Other",
    }
}

/// Display name of an ISO/ASTM 52900 process, with the common names.
pub fn process_label(p: AmProcess) -> &'static str {
    match p {
        AmProcess::MaterialExtrusion => "Material extrusion (FFF)",
        AmProcess::VatPhotopolymerization => "Vat photopolymerization (SLA/MSLA)",
        AmProcess::PowderBedFusionPolymer => "Powder bed fusion, polymer (SLS/MJF)",
        AmProcess::PowderBedFusionMetal => "Powder bed fusion, metal (LPBF)",
        AmProcess::MaterialJetting => "Material jetting",
        AmProcess::BinderJetting => "Binder jetting",
        AmProcess::DirectedEnergyDeposition => "Directed energy deposition",
    }
}

/// Short process name for list rows and filters ("FFF", "LPBF").
pub fn process_short(p: AmProcess) -> &'static str {
    match p {
        AmProcess::MaterialExtrusion => "FFF",
        AmProcess::VatPhotopolymerization => "Resin",
        AmProcess::PowderBedFusionPolymer => "SLS/MJF",
        AmProcess::PowderBedFusionMetal => "LPBF",
        AmProcess::MaterialJetting => "Jetting",
        AmProcess::BinderJetting => "Binder jet",
        AmProcess::DirectedEnergyDeposition => "DED",
    }
}

/// Display name of a family (`pa_cf` → "PA-CF", `other:foo` → "foo").
pub fn family_label(f: &MaterialFamily) -> String {
    let s = f.as_str();
    if let Some(o) = s.strip_prefix("other:") {
        return o.to_owned();
    }
    let special = match s.as_ref() {
        "pa_cf" => Some("PA-CF"),
        "pa_gf" => Some("PA-GF"),
        "pla_cf" => Some("PLA-CF"),
        "petg_cf" => Some("PETG-CF"),
        "resin_standard" => Some("Standard resin"),
        "resin_tough" => Some("Tough resin"),
        "resin_flexible" => Some("Flexible resin"),
        "resin_high_temp" => Some("High-temp resin"),
        "ti6al4v" => Some("Ti-6Al-4V"),
        "alsi10mg" => Some("AlSi10Mg"),
        "ss316l" => Some("316L"),
        "in718" => Some("IN718"),
        "maraging_steel" => Some("Maraging steel"),
        "carbon_steel" => Some("Carbon steel"),
        "stainless_steel" => Some("Stainless steel"),
        "aluminium_alloy" => Some("Aluminium alloy"),
        "titanium_alloy" => Some("Titanium alloy"),
        _ => None,
    };
    special.map_or_else(|| s.to_ascii_uppercase(), str::to_owned)
}

/// Every family that has a label of its own, for the family filter.
pub fn known_families() -> Vec<MaterialFamily> {
    [
        "pla",
        "petg",
        "pctg",
        "abs",
        "asa",
        "pc",
        "pa6",
        "pa11",
        "pa12",
        "pa_cf",
        "pa_gf",
        "pla_cf",
        "petg_cf",
        "tpu",
        "resin_standard",
        "resin_tough",
        "resin_flexible",
        "resin_high_temp",
        "ti6al4v",
        "alsi10mg",
        "ss316l",
        "in718",
        "maraging_steel",
        "carbon_steel",
        "stainless_steel",
        "aluminium_alloy",
        "titanium_alloy",
    ]
    .iter()
    .filter_map(|s| MaterialFamily::parse(s))
    .collect()
}

// ---- value formatting ---------------------------------------------------------------------

/// What kind of value a quantity is, which picks its display unit.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Kind {
    Density,
    Modulus,
    Stress,
    Temperature,
    Conductivity,
    SpecificHeat,
    Expansion,
}

/// The unit a kind is shown in, and its printed symbol.
fn unit_of(kind: Kind, sys: UnitSystem) -> (Unit, &'static str) {
    match (kind, sys) {
        (Kind::Density, _) => (Unit::GramPerCubicCentimetre, "g/cm³"),
        (Kind::Modulus, UnitSystem::Metric) => (Unit::Gigapascal, "GPa"),
        (Kind::Stress, UnitSystem::Metric) => (Unit::Megapascal, "MPa"),
        (Kind::Modulus | Kind::Stress, UnitSystem::Imperial) => (Unit::Ksi, "ksi"),
        (Kind::Temperature, UnitSystem::Metric) => (Unit::DegreeCelsius, "°C"),
        (Kind::Temperature, UnitSystem::Imperial) => (Unit::DegreeFahrenheit, "°F"),
        (Kind::Conductivity, _) => (Unit::WattPerMetreKelvin, "W/(m·K)"),
        (Kind::SpecificHeat, _) => (Unit::JoulePerKilogramKelvin, "J/(kg·K)"),
        (Kind::Expansion, _) => (Unit::PpmPerKelvin, "ppm/K"),
    }
}

/// A number with up to 3 decimals, trailing zeros trimmed (`2.68`, `39`, `0.001`).
fn number(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".to_owned()
    } else {
        s.to_owned()
    }
}

/// `q` in the display unit of `kind` (`"2.68 GPa"`). Values whose dimension does not fit
/// (corrupt data) print in canonical units rather than failing.
fn quantity(q: Quantity, kind: Kind, sys: UnitSystem) -> String {
    let (unit, symbol) = unit_of(kind, sys);
    let spec = FormatSpec {
        style: FormatStyle::Decimal,
        precision: if matches!(kind, Kind::Temperature) {
            1
        } else {
            3
        },
        trim_zeros: true,
        show_unit: false,
    };
    match format_quantity(q, unit, &spec) {
        Ok(s) => format!("{s} {symbol}"),
        Err(_) => format!("{} {}", number(q.value), q.dim),
    }
}

/// A fraction as a percentage (`0.122` → `"12.2 %"`).
fn percent(f: f64) -> String {
    format!("{} %", number(f * 100.0))
}

// ---- provenance ---------------------------------------------------------------------------

/// The provenance of the value at `path`: its own entry, else the material's default source
/// (quality `measured`).
fn provenance(m: &Material, path: &str) -> (Vec<String>, bool) {
    let default = ValueProv {
        source: None,
        quality: Quality::Measured,
        specimen: None,
        standard: None,
        note: None,
    };
    let vp = m.provenance_of(path).unwrap_or(&default);
    let key = vp.source.as_ref().or(m.provenance.default_source.as_ref());
    let mut lines = Vec::new();
    match key {
        Some(k) => match m.provenance.sources.get(k) {
            Some(src) => {
                let mut s = format!("Source: {}", src.title);
                let extra: Vec<&str> = [src.publisher.as_deref(), src.version.as_deref()]
                    .into_iter()
                    .flatten()
                    .collect();
                if !extra.is_empty() {
                    s.push_str(&format!(" ({})", extra.join(", ")));
                }
                lines.push(s);
                if src.kind == SourceKind::Estimate {
                    lines.push("Source kind: engineering estimate".to_owned());
                }
            }
            None => lines.push(format!("Source: {}", k.0)),
        },
        None => lines.push("Source: not given".to_owned()),
    }
    let quality = match vp.quality {
        Quality::Measured => "measured",
        Quality::Derived => "derived",
        Quality::Typical => "typical",
        Quality::Estimate => "estimate",
    };
    lines.push(format!("Quality: {quality}"));
    if let Some(s) = vp.specimen {
        let dir = if s.is_z() {
            "build direction (Z)"
        } else {
            "in the layer plane"
        };
        lines.push(format!("Specimen: {} ({dir})", s.as_str()));
    }
    if let Some(std) = &vp.standard {
        lines.push(format!("Standard: {std}"));
    }
    if let Some(note) = &vp.note {
        lines.push(format!("Note: {note}"));
    }
    let estimate = vp.quality == Quality::Estimate;
    if estimate {
        lines.push("Estimate: engineering judgement, verify before relying on it.".to_owned());
    }
    (lines, estimate)
}

/// Collects rows of one group.
struct Rows<'m> {
    m: &'m Material,
    sys: UnitSystem,
    rows: Vec<SheetRow>,
}

impl Rows<'_> {
    fn info(&mut self, label: &str, value: impl Into<String>) {
        self.rows.push(SheetRow {
            label: label.to_owned(),
            value: value.into(),
            provenance: None,
            estimate: false,
        });
    }

    fn value(&mut self, label: &str, value: String, path: &str) {
        let (lines, estimate) = provenance(self.m, path);
        self.rows.push(SheetRow {
            label: label.to_owned(),
            value,
            provenance: Some(lines),
            estimate,
        });
    }

    fn q(&mut self, label: &str, q: Quantity, kind: Kind, path: &str) {
        let v = quantity(q, kind, self.sys);
        self.value(label, v, path);
    }

    /// A directional quantity: one row, or XY and Z rows when `z` is given.
    fn dir<T: Copy + Into<Quantity>>(
        &mut self,
        label: &str,
        d: &Directional<T>,
        kind: Kind,
        path: &str,
    ) {
        match d.z {
            None => {
                // A plain value in the file has the path itself; `.xy` covers the table form.
                let p = if self.m.provenance_of(path).is_some() {
                    path.to_owned()
                } else {
                    format!("{path}.xy")
                };
                self.q(label, d.xy.into(), kind, &p);
            }
            Some(z) => {
                self.q(
                    &format!("{label} (XY)"),
                    d.xy.into(),
                    kind,
                    &format!("{path}.xy"),
                );
                self.q(
                    &format!("{label} (Z)"),
                    z.into(),
                    kind,
                    &format!("{path}.z"),
                );
            }
        }
    }

    fn dir_frac(&mut self, label: &str, d: &Directional<f64>, path: &str) {
        match d.z {
            None => {
                let p = if self.m.provenance_of(path).is_some() {
                    path.to_owned()
                } else {
                    format!("{path}.xy")
                };
                self.value(label, percent(d.xy), &p);
            }
            Some(z) => {
                self.value(
                    &format!("{label} (XY)"),
                    percent(d.xy),
                    &format!("{path}.xy"),
                );
                self.value(&format!("{label} (Z)"), percent(z), &format!("{path}.z"));
            }
        }
    }

    fn range(&mut self, label: &str, r: &TempRange, path: &str) {
        let lo = quantity(r.min.into(), Kind::Temperature, self.sys);
        let hi = quantity(r.max.into(), Kind::Temperature, self.sys);
        self.value(label, format!("{lo} – {hi}"), path);
    }

    fn take(&mut self, title: &'static str, out: &mut Vec<SheetGroup>) {
        if !self.rows.is_empty() {
            out.push(SheetGroup {
                title,
                rows: std::mem::take(&mut self.rows),
            });
        }
    }
}

/// The sheet of `m` in the display units of `sys`.
pub fn sheet(m: &Material, sys: UnitSystem) -> Vec<SheetGroup> {
    let mut out = Vec::new();
    let mut r = Rows {
        m,
        sys,
        rows: Vec::new(),
    };
    r.info("Name", m.name.clone());
    r.info("Id", m.id.as_str());
    r.info("Revision", m.revision.to_string());
    r.info("Category", category_label(m.category));
    if let Some(f) = &m.family {
        r.info("Family", family_label(f));
    }
    if let Some(c) = &m.condition {
        r.info("Condition", c.clone());
    }
    if let Some(d) = &m.description {
        r.info("Description", d.clone());
    }
    r.q("Density", m.density.into(), Kind::Density, "density");
    r.take("General", &mut out);

    if let Some(mech) = &m.mechanical {
        const E: &str = "mechanical.elastic";
        match &mech.elastic {
            Elastic::Isotropic { youngs, poisson } => {
                r.q(
                    "Young's modulus",
                    (*youngs).into(),
                    Kind::Modulus,
                    &format!("{E}.youngs"),
                );
                r.value("Poisson's ratio", number(*poisson), &format!("{E}.poisson"));
            }
            Elastic::TransverselyIsotropic {
                e_p,
                e_t,
                nu_p,
                nu_pt,
                g_pt,
            } => {
                r.q(
                    "Young's modulus (XY)",
                    (*e_p).into(),
                    Kind::Modulus,
                    &format!("{E}.e_p"),
                );
                r.q(
                    "Young's modulus (Z)",
                    (*e_t).into(),
                    Kind::Modulus,
                    &format!("{E}.e_t"),
                );
                r.value("Poisson's ratio (XY)", number(*nu_p), &format!("{E}.nu_p"));
                r.value(
                    "Poisson's ratio (XY-Z)",
                    number(*nu_pt),
                    &format!("{E}.nu_pt"),
                );
                r.q(
                    "Shear modulus (XY-Z)",
                    (*g_pt).into(),
                    Kind::Modulus,
                    &format!("{E}.g_pt"),
                );
            }
            Elastic::Orthotropic { e, nu, g } => {
                for (i, v) in e.iter().enumerate() {
                    r.q(
                        &format!("Young's modulus E{}", i + 1),
                        (*v).into(),
                        Kind::Modulus,
                        &format!("{E}.e.{}", i + 1),
                    );
                }
                for (v, ij) in nu.iter().zip(["12", "13", "23"]) {
                    r.value(
                        &format!("Poisson's ratio ν{ij}"),
                        number(*v),
                        &format!("{E}.nu.{ij}"),
                    );
                }
                for (v, ij) in g.iter().zip(["12", "13", "23"]) {
                    r.q(
                        &format!("Shear modulus G{ij}"),
                        (*v).into(),
                        Kind::Modulus,
                        &format!("{E}.g.{ij}"),
                    );
                }
            }
        }
        const S: &str = "mechanical.strength";
        let s = &mech.strength;
        if let Some(d) = &s.yield_tensile {
            r.dir(
                "Yield strength",
                d,
                Kind::Stress,
                &format!("{S}.yield_tensile"),
            );
        }
        if let Some(d) = &s.ultimate_tensile {
            r.dir(
                "Tensile strength",
                d,
                Kind::Stress,
                &format!("{S}.ultimate_tensile"),
            );
        }
        if let Some(d) = &s.ultimate_compressive {
            r.dir(
                "Compressive strength",
                d,
                Kind::Stress,
                &format!("{S}.ultimate_compressive"),
            );
        }
        if let Some(v) = s.shear {
            r.q(
                "Shear strength",
                v.into(),
                Kind::Stress,
                &format!("{S}.shear"),
            );
        }
        if let Some(v) = s.flexural {
            r.q(
                "Flexural strength",
                v.into(),
                Kind::Stress,
                &format!("{S}.flexural"),
            );
        }
        if let Some(d) = &mech.elongation_at_break {
            r.dir_frac("Elongation at break", d, "mechanical.elongation_at_break");
        }
        if let Some(h) = mech.hardness {
            let text = match h {
                Hardness::ShoreA(v) => format!("{} Shore A", number(v)),
                Hardness::ShoreD(v) => format!("{} Shore D", number(v)),
                Hardness::Vickers(v) => format!("{} HV", number(v)),
                Hardness::Brinell(v) => format!("{} HB", number(v)),
            };
            r.value("Hardness", text, "mechanical.hardness");
        }
        if let Some(p) = &mech.plasticity {
            let text = match p {
                Plasticity::Bilinear {
                    yield_stress,
                    tangent_modulus,
                } => format!(
                    "bilinear, yield {}, tangent {}",
                    quantity((*yield_stress).into(), Kind::Stress, sys),
                    quantity((*tangent_modulus).into(), Kind::Modulus, sys)
                ),
                Plasticity::Table { points } => format!("table, {} points", points.len()),
            };
            r.value("Plasticity", text, "mechanical.plasticity");
        }
        r.take("Mechanical", &mut out);
    }

    if let Some(t) = &m.thermal {
        const T: &str = "thermal";
        if let Some(d) = &t.conductivity {
            r.dir(
                "Thermal conductivity",
                d,
                Kind::Conductivity,
                &format!("{T}.conductivity"),
            );
        }
        if let Some(v) = t.specific_heat {
            r.q(
                "Specific heat",
                v.into(),
                Kind::SpecificHeat,
                &format!("{T}.specific_heat"),
            );
        }
        if let Some(d) = &t.expansion {
            r.dir(
                "Thermal expansion",
                d,
                Kind::Expansion,
                &format!("{T}.expansion"),
            );
        }
        if let Some(v) = t.expansion_reference {
            r.q(
                "Expansion reference",
                v.into(),
                Kind::Temperature,
                &format!("{T}.expansion_reference"),
            );
        }
        let temps = [
            ("Glass transition", t.glass_transition, "glass_transition"),
            ("Melting", t.melting, "melting"),
            (
                "Heat deflection (0.45 MPa)",
                t.heat_deflection_045,
                "heat_deflection_045",
            ),
            ("Max. service temperature", t.max_service, "max_service"),
        ];
        for (label, v, key) in temps {
            if let Some(v) = v {
                r.q(label, v.into(), Kind::Temperature, &format!("{T}.{key}"));
            }
        }
        r.take("Thermal", &mut out);
    }

    if let Some(am) = &m.am {
        r.info("Process", process_label(am.process));
        if let Some(s) = &am.slicer_type {
            r.info("Slicer filament type", s.clone());
        }
        if let Some(x) = &am.nozzle_temp {
            r.range("Nozzle temperature", x, "am.nozzle_temp");
        }
        if let Some(x) = &am.bed_temp {
            r.range("Bed temperature", x, "am.bed_temp");
        }
        if let Some(x) = &am.chamber_temp {
            r.range("Chamber temperature", x, "am.chamber_temp");
        }
        if let Some(d) = &am.shrinkage {
            r.dir_frac("Shrinkage", d, "am.shrinkage");
        }
        if let Some(c) = &am.cost {
            r.value(
                "Cost",
                format!("{:.2} {}/kg", c.per_kg, c.currency),
                "am.cost",
            );
        }
        r.take("Additive manufacturing", &mut out);
    }
    out
}

/// The "Appearance" group of a material's default appearance (MAT-02): name, colour and the
/// glTF parameters; the MAT-02 extensions only where they are set.
pub fn appearance_group(a: &amg_materials::Appearance) -> SheetGroup {
    let info = |label: &str, value: String| SheetRow {
        label: label.to_owned(),
        value,
        provenance: None,
        estimate: false,
    };
    let [r, g, b, alpha] = a.base_color.0;
    let mut colour = format!("#{r:02X}{g:02X}{b:02X}");
    if alpha < 255 {
        colour.push_str(&format!(" ({} opaque)", percent(f64::from(alpha) / 255.0)));
    }
    let mut rows = vec![
        info("Appearance", a.name.clone()),
        info("Colour", colour),
        info("Metallic", number(f64::from(a.metallic))),
        info("Roughness", number(f64::from(a.roughness))),
    ];
    if a.transmission > 0.0 {
        rows.push(info("Transmission", percent(f64::from(a.transmission))));
    }
    if a.transmission > 0.0 || a.ior != amg_materials::DEFAULT_IOR {
        rows.push(info("Index of refraction", number(f64::from(a.ior))));
    }
    if a.emissive.iter().any(|c| *c != 0.0) {
        let [er, eg, eb] = a.emissive.map(|v| number(f64::from(v)));
        rows.push(info("Emission (linear RGB)", format!("{er}, {eg}, {eb}")));
    }
    if let Some(c) = &a.clearcoat {
        rows.push(info(
            "Clear coat",
            format!(
                "{}, roughness {}",
                percent(f64::from(c.factor)),
                number(f64::from(c.roughness))
            ),
        ));
    }
    if let Some(t) = &a.textures {
        let maps: Vec<&str> = [
            ("base colour", &t.base_color),
            ("normal", &t.normal),
            ("ORM", &t.orm),
        ]
        .into_iter()
        .filter_map(|(n, v)| v.as_ref().map(|_| n))
        .collect();
        let projection = if t.triplanar { ", triplanar" } else { "" };
        rows.push(info(
            "Textures",
            format!(
                "{} ({} mm{projection})",
                if maps.is_empty() {
                    "none".to_owned()
                } else {
                    maps.join(", ")
                },
                number(t.scale_mm)
            ),
        ));
    }
    SheetGroup {
        title: "Appearance",
        rows,
    }
}

/// `Dimension` of a value the sheet shows (tests).
#[cfg(test)]
fn dim_of(kind: Kind) -> amg_core::units::Dimension {
    unit_of(kind, UnitSystem::Metric).0.dimension()
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

    use super::*;
    use amg_materials::{LibrarySet, MaterialId};

    fn builtin(id: &str) -> std::sync::Arc<Material> {
        LibrarySet::builtin_only()
            .material(&MaterialId::parse(id).unwrap())
            .unwrap()
            .clone()
    }

    fn row<'a>(groups: &'a [SheetGroup], label: &str) -> &'a SheetRow {
        groups
            .iter()
            .flat_map(|g| &g.rows)
            .find(|r| r.label == label)
            .unwrap_or_else(|| panic!("no row {label:?}"))
    }

    #[test]
    fn pla_values_show_in_metric_display_units_with_provenance() {
        let pla = builtin("amg.builtin/pla.fff");
        let s = sheet(&pla, UnitSystem::Metric);
        assert_eq!(row(&s, "Density").value, "1.24 g/cm³");
        assert_eq!(row(&s, "Young's modulus").value, "2.68 GPa");
        assert_eq!(row(&s, "Poisson's ratio").value, "0.35");
        assert_eq!(row(&s, "Tensile strength (XY)").value, "39 MPa");
        assert_eq!(row(&s, "Tensile strength (Z)").value, "35 MPa");
        assert_eq!(row(&s, "Elongation at break (XY)").value, "12.2 %");
        assert_eq!(row(&s, "Glass transition").value, "60 °C");
        assert_eq!(row(&s, "Nozzle temperature").value, "190 °C – 230 °C");
        let e = row(&s, "Young's modulus").provenance.clone().unwrap();
        assert!(
            e[0].starts_with("Source: Bambu Filament Technical Data Sheet: PLA Basic"),
            "{e:?}"
        );
        assert!(e.contains(&"Quality: measured".to_owned()), "{e:?}");
        assert!(e.contains(&"Specimen: XYZ (in the layer plane)".to_owned()));
        assert!(e.contains(&"Standard: ISO 527".to_owned()));
        let z = row(&s, "Tensile strength (Z)").provenance.clone().unwrap();
        assert!(z.contains(&"Specimen: ZXY (build direction (Z))".to_owned()));
        let nu = row(&s, "Poisson's ratio");
        assert!(!nu.estimate);
        assert!(
            nu.provenance
                .as_ref()
                .unwrap()
                .contains(&"Quality: typical".to_owned())
        );
        assert!(row(&s, "Name").provenance.is_none());
        let titles: Vec<_> = s.iter().map(|g| g.title).collect();
        assert_eq!(
            titles,
            ["General", "Mechanical", "Thermal", "Additive manufacturing"]
        );
    }

    #[test]
    fn estimates_are_flagged() {
        // MAT-05: the Ti-6Al-4V LPBF Poisson's ratio is an estimate.
        let ti = builtin("amg.builtin/ti6al4v.lpbf");
        let s = sheet(&ti, UnitSystem::Metric);
        let nu = row(&s, "Poisson's ratio");
        assert!(nu.estimate, "{nu:?}");
        let lines = nu.provenance.as_ref().unwrap();
        assert!(lines.contains(&"Quality: estimate".to_owned()), "{lines:?}");
        assert!(lines.iter().any(|l| l.starts_with("Estimate:")));
        assert!(!row(&s, "Density").estimate);
        // Every estimate in the built-in library is a Poisson's ratio (MAT-05 rule), and the
        // sheet flags exactly those.
        for m in LibrarySet::builtin_only().search(&Default::default()) {
            for r in sheet(m, UnitSystem::Metric).iter().flat_map(|g| &g.rows) {
                if r.estimate {
                    assert!(r.label.starts_with("Poisson"), "{}: {}", m.id, r.label);
                }
            }
        }
    }

    #[test]
    fn imperial_designs_show_ksi_and_fahrenheit() {
        let pla = builtin("amg.builtin/pla.fff");
        let s = sheet(&pla, UnitSystem::Imperial);
        assert_eq!(row(&s, "Young's modulus").value, "388.701 ksi");
        assert_eq!(row(&s, "Tensile strength (XY)").value, "5.656 ksi");
        assert_eq!(row(&s, "Glass transition").value, "140 °F");
        assert_eq!(row(&s, "Density").value, "1.24 g/cm³");
        assert_eq!(
            UnitSystem::of(&UnitPrefs {
                length: LengthUnit::Inch
            }),
            UnitSystem::Imperial
        );
        assert_eq!(UnitSystem::of(&UnitPrefs::default()), UnitSystem::Metric);
    }

    #[test]
    fn every_builtin_material_has_a_full_sheet() {
        for m in LibrarySet::builtin_only().search(&Default::default()) {
            let s = sheet(m, UnitSystem::Metric);
            assert!(row(&s, "Density").value.ends_with("g/cm³"), "{}", m.id);
            for r in s.iter().flat_map(|g| &g.rows) {
                assert!(!r.value.is_empty(), "{}: {}", m.id, r.label);
                if let Some(p) = &r.provenance {
                    assert!(p[0].starts_with("Source: "), "{}: {}", m.id, r.label);
                    assert!(!p[0].contains("not given"), "{}: {}", m.id, r.label);
                }
            }
        }
    }

    #[test]
    fn appearance_group_shows_the_extensions_that_are_set() {
        let lib = amg_materials::builtin();
        let app = |local: &str| {
            std::sync::Arc::clone(
                lib.appearance(&amg_materials::AppearanceId::new("amg.builtin", local).unwrap())
                    .unwrap(),
            )
        };
        let plain = appearance_group(&app("metal.steel"));
        assert_eq!(plain.title, "Appearance");
        let labels: Vec<&str> = plain.rows.iter().map(|r| r.label.as_str()).collect();
        assert_eq!(labels, ["Appearance", "Colour", "Metallic", "Roughness"]);
        assert_eq!(plain.rows[1].value, "#8F9399");

        let glass = appearance_group(&app("glass.clear"));
        let row =
            |g: &SheetGroup, l: &str| g.rows.iter().find(|r| r.label == l).unwrap().value.clone();
        assert_eq!(row(&glass, "Transmission"), "100 %");
        assert_eq!(row(&glass, "Index of refraction"), "1.52");
        let paint = appearance_group(&app("paint.gloss-red"));
        assert_eq!(row(&paint, "Clear coat"), "100 %, roughness 0.03");
        let led = appearance_group(&app("emissive.white"));
        assert_eq!(row(&led, "Emission (linear RGB)"), "1, 1, 1");
        let clear = appearance_group(&app("resin.clear"));
        assert_eq!(row(&clear, "Colour"), "#E6EEF2 (70.196 % opaque)");
    }

    #[test]
    fn labels() {
        assert_eq!(family_label(&MaterialFamily::PaCf), "PA-CF");
        assert_eq!(family_label(&MaterialFamily::Pla), "PLA");
        assert_eq!(
            family_label(&MaterialFamily::Other("my-alloy".into())),
            "my-alloy"
        );
        assert_eq!(known_families().len(), 27);
        assert_eq!(number(2.680_000_1), "2.68");
        assert_eq!(number(-0.0001), "0");
        assert_eq!(percent(0.122), "12.2 %");
        assert_eq!(dim_of(Kind::Modulus), amg_core::units::Dimension::PRESSURE);
    }
}
