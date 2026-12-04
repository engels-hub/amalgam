# S17 — Materials & appearances

| | |
|---|---|
| **Status** | Ready |
| **Priority** | P0 (basic) / P1 (full) / P2 (anisotropic printed models) |
| **Crates** | `amg-materials`, `amg-ui::materials` (material browser and editor); additive changes in `amg-core::units` (MAT-01) and `amg-doc` (MAT-06), flagged as interface changes |
| **Lane** | G |
| **Depends on** | S00 (FND-10 units, agreed repoint from FND-03); S01 (DOC-05 commands, DOC-07 `.amg` container, DOC-06 for per-face overrides); S11 (UI-01, UI-04, UI-07) for UI |
| **Parity** | Data & other: "Physical materials + appearances library" (P0 basic / P1 full); "Export 3MF with colors/materials" (P0, with S12) |

## Summary
Physical materials and appearances in user-editable libraries:
- physical: density, elastic, strength, thermal, plasticity and AM process data;
- printing materials: PLA, PETG, ABS, ASA, PA12, PA-CF, TPU, standard and tough resins,
  Ti-6Al-4V, AlSi10Mg and 316L, plus reference wrought metals;
- appearances: PBR parameters and colours.

Every built-in value cites its source. Materials are assigned per body and copied into the
document, so a design opens with identical results anywhere. They are used by:
- mass properties (S05);
- FEA (S13) and generative design (S14);
- print setup and slicer hand-off (S16);
- 3MF colours and materials (S12);
- rendering (S10).

Property model, provenance policy, file format and anisotropy conventions are in the design note
[`docs/notes/materials-data.md`](../notes/materials-data.md). Units are the coherent mm–t–s–K–rad
system of [`docs/notes/units-and-quantities.md`](../notes/units-and-quantities.md).

## Scope
**In:**
- `amg-materials`:
  - material model: `Material`, three elastic models (isotropic, transversely isotropic,
    orthotropic), strength, plasticity, thermal and AM data, and per-value provenance;
  - appearance model: glTF-style metallic-roughness, plus transmission, clearcoat and
    textures at MAT-02;
  - TOML library format v1 with unit strings, migrations, validation;
  - the embedded built-in library;
  - user libraries (directory of TOML files, atomic save);
  - `LibrarySet` search and name matching;
  - library drift detection;
  - anisotropic stiffness math and directional failure inputs (MAT-04).
- Document integration (MAT-06):
  - material and appearance tables inside `Design`, as an additive S01 change;
  - commands;
  - assignment helper;
  - default-material preference.
- `amg-ui::materials`: browser (MAT-03) and editor / user library management (MAT-08).

**Out:**
- infill, print settings and the build direction of a body: S16 print setup (a material
  describes fully dense printed material);
- the 3MF XML itself: S12 (S17 provides colour/PBR values and name matching);
- shaders and environment lighting: S10 (RND-10);
- FEA element formulation and failure-criterion selection: S13;
- fatigue, creep, viscoelastic and temperature-dependent property curves: later (S19);
- reading proprietary libraries (Fusion `.adsklib`, MatWeb, CAMPUS): not planned.

## Design

### Decisions (evidence in the design note)
1. **Property set** = the union of consumer needs (note §1):
   - density (required);
   - optional `Mechanical`: elastic model, strength, elongation, hardness, plasticity;
   - optional `Thermal`: conductivity, specific heat, CTE + reference temperature, Tg, melting,
     HDT, max service temperature;
   - optional `AmInfo`: ISO/ASTM 52900 process, Orca `filament_type` string, temperature
     ranges, shrinkage, cost per kg.
2. **Anisotropy.** Material axis 3 is the layer normal (build direction).
   - `Elastic::TransverselyIsotropic` (5 constants) is the P2 FFF model asked for in
     QUESTIONS #3. `Orthotropic` (9 constants) is available. Resins and metals are isotropic.
   - Directional values (`Directional { xy, z }`) carry inter-layer strengths and CTE.
   - Engineering-constant conventions follow Abaqus/CalculiX. Admissibility follows
     Lempriere (1968).
   - The material frame is mapped to the body by S16's build direction. The material never
     stores a body orientation.
   - The serialized schema for all three models is fixed in format v1, so MAT-04 needs no
     migration.
3. **Isotropic reduction is explicit.** A P1 isotropic solver calls
   `Elastic::isotropic_equivalent(IsoPolicy)`, and the S13 UI warns. Nothing is silently dropped.
4. **Units.**
   - Library files store strings with units (`"1.24 g/cm^3"`), parsed by
     `amg_core::parse_quantity` and dimension-checked. Bare numbers are rejected for
     dimensioned properties.
   - In memory, values are FND-10 typed quantities (canonical mm–t–s–K). `design.json` stores
     canonical `f64` and is bit-exact.
   - MAT-01 adds thermal-transport units, `ppm/K`, `%` and power to `amg_core::units`. This is
     additive; note §2.5 has the table.
5. **Provenance.**
   - Every built-in value has `{source, quality, specimen orientation (ISO/ASTM 52921), test
     standard, note}`.
   - Values come from individually cited datasheets, standards, handbooks or papers. Nothing is
     bulk-copied from MatWeb, CAMPUS, Granta or the Fusion library (EU database right; note §3.1).
   - Only `Z**`-oriented specimens may fill a `z` slot. This catches the "vertical (XZ)"
     datasheet pitfall.
6. **Documents are self-contained.**
   - Assigning a material copies it into the design's material table. `BodyProps.material`
     (S01) is a `MaterialKey` into that table.
   - Library changes never alter a document silently. Drift is detected per material through
     `(id, revision, content hash)` and fixed by an explicit "Update from library" command.
7. **Ids.**
   - `MaterialId` = `"<library-id>/<local-id>"`, for example `amg.builtin/pla.fff`.
   - User libraries start with `user.`.
   - Materials created only inside a document use `doc/<local>`.
   - The same scheme applies to `AppearanceId`.
8. **Appearance.**
   - sRGB 8-bit base colour as authored, plus `metallic` and `roughness`, which map 1:1 to 3MF
     `displaycolor` and `pbmetallic`.
   - MAT-02 adds glTF `KHR_materials_transmission`/`ior`, clearcoat, emissive and texture
     references, all with serde defaults.
   - `amg-render` gets plain linear floats through the `amg-ui` adapter (no crate dependency).
9. **Default material.** Unassigned bodies use the preference `default_material` for mass
   properties, default `amg.builtin/pla.fff` (AM focus; open question 1). FEA refuses
   unassigned bodies.
10. **Threading.** The built-in library parses lazily (`OnceLock`) in < 5 ms. User libraries
    load off the UI thread as a Background job at startup. `Material`/`Appearance` are
    immutable `Arc`s (`Send + Sync`).

### Built-in library v1 (MAT-05)
About 17 materials. The candidate sources per material are in note §3.3:
- FFF (process `material_extrusion`): `pla.fff`, `petg.fff`, `abs.fff`, `asa.fff`,
  `pa12.fff`, `pa-cf.fff`, `tpu-95a.fff`;
- polymer powder bed: `pa12.pbf`;
- resin (vat photopolymerisation): `resin.standard`, `resin.tough`;
- LPBF metals: `ti6al4v.lpbf`, `alsi10mg.lpbf`, `316l.lpbf`;
- wrought reference metals: `steel.s235`, `aluminium.6061-t6`, `stainless.1.4404`,
  `ti6al4v.wrought`.

Each material has a default appearance. FFF entries are `Isotropic` (XY values) with
directional strengths where the TDS gives Z specimens. MAT-04 upgrades them to
`TransverselyIsotropic` with a revision bump. Plausibility bounds per family (note §3.4) are
test-enforced.

### Document integration (MAT-06)
- `Design` gains two persistent tables and four commands (additive; see Interfaces
  §`amg-doc` additions).
- `assign_material(design, bodies, &Arc<Material>) -> Vec<Command>` builds one transaction:
  1. upsert the copy if absent or different;
  2. `SetBodyProps` for each body;
  3. set the material's default appearance on bodies without an explicit appearance.
- It lives in `amg-doc` next to the commands so UI, CLI and Python (S18) share it.
- `RemoveMaterial` is refused while referenced. "Remove unused" is a separate command.
- Fallback if the S01 owner declines typed tables: a single extension record
  `ExtKey { kind: "amg.materials", id: 0 }` carrying the same JSON (note §5). The public
  `amg-materials` API is identical either way.

### UI (`amg-ui::materials`, MAT-03 / MAT-08)
- **Browser panel** has three sections: "In this design", "Built-in" and one per user library.
  - Search and filters: category, process, family.
  - Property sheet: values in the user's display units (FND-10 formatter); a provenance tooltip
    per value (source title, quality, specimen, standard); a warning glyph for `estimate`.
  - Drift badge with "Update from library".
- **Assignment:** "Assign to selection" (UI-04 selection), drag-drop onto browser-tree bodies
  (UI-07) and onto viewport bodies (RND-04 pick on drop).
- **Editor:** duplicate to a user library, edit with unit-aware fields and live validation
  (same rules as the loader), create and rename user libraries.
- Phase 1 has no browser. Assignment comes from Python/CLI and a minimal "Physical material"
  combo in the body context menu, built by MAT-06 on UI-07, or hand-built like MESH-23
  (QUESTIONS #22).

## Interfaces
Provisional Rust signatures. `amg-materials` depends only on `amg-core` (plus `serde`,
`serde_json`, `toml`, `blake3`, `thiserror`), as the architecture table requires.

```rust
// ───────────────────── amg_core::units additions (MAT-01, additive to FND-10) ─────────────
impl Dimension {
    pub const THERMAL_CONDUCTIVITY: Dimension; // (1, 1,-3,-1, 0)  W/(m·K) = canonical exactly
    pub const SPECIFIC_HEAT: Dimension;        // (2, 0,-2,-1, 0)  1 J/(kg·K) = 1e6 canonical
    pub const THERMAL_EXPANSION: Dimension;    // (0, 0, 0,-1, 0)
    pub const POWER: Dimension;                // (2, 1,-3, 0, 0)  mW canonical
}
// New `Unit` variants: WattPerMetreKelvin `W/(m*K)` `W/mK`; JoulePerKilogramKelvin `J/(kg*K)`
// `J/kgK`; PerKelvin `1/K`; PpmPerKelvin `ppm/K` `um/(m*K)`; Milliwatt `mW`; Watt `W`;
// Percent `%` (dimensionless, 0.01). Typed quantities (same macro as FND-10):
// ThermalConductivity [w_per_m_k], SpecificHeat [j_per_kg_k], ThermalExpansion [per_k, ppm_per_k].

// ───────────────────────────── amg_materials (lib.rs re-exports) ─────────────────────────────
use std::{collections::BTreeMap, path::{Path, PathBuf}, sync::Arc};
use amg_core::units::{Density, Pressure, Temperature, ThermalConductivity, SpecificHeat,
                      ThermalExpansion, Volume, Mass};

// ── ids ──
/// "<library-id>/<local-id>", both `[a-z0-9._-]+`. Library ids: "amg.builtin", "user.<name>", "doc".
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct MaterialId(Arc<str>);
impl MaterialId {
    pub fn new(library: &str, local: &str) -> Result<MaterialId, MaterialError>;
    pub fn parse(s: &str) -> Result<MaterialId, MaterialError>;
    pub fn library(&self) -> &str;
    pub fn local(&self) -> &str;
    pub fn as_str(&self) -> &str;
}
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct AppearanceId(Arc<str>);              // same API as MaterialId
/// Names used by S01 `BodyProps` (`material: Option<MaterialKey>`, `appearance: Option<AppearanceKey>`).
pub type MaterialKey = MaterialId;
pub type AppearanceKey = AppearanceId;

// ── physical material ──
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Material {
    pub id: MaterialId,
    pub revision: u32,
    pub name: String,
    pub category: Category,
    pub family: Option<MaterialFamily>,
    /// "printed, 100 % infill, dry, 23 degC", "post-cured 60 min 60 degC", "stress relieved".
    pub condition: Option<String>,
    pub description: Option<String>,
    pub density: Density,
    pub mechanical: Option<Mechanical>,
    pub thermal: Option<Thermal>,
    pub am: Option<AmInfo>,
    /// Default appearance applied on assignment when the body has none.
    pub appearance: Option<AppearanceId>,
    pub tags: Vec<String>,
    pub provenance: Provenance,
}
impl Material {
    pub fn validate(&self) -> Result<(), MaterialError>;          // all rules in note §2.1–2.4
    /// blake3 over canonical JSON of everything except `provenance` (values only).
    pub fn content_hash(&self) -> [u8; 32];
    pub fn mass_of(&self, v: Volume) -> Mass;
    /// Errors with `MissingProperty` if `mechanical` is absent.
    pub fn elastic(&self) -> Result<&Elastic, MaterialError>;
    pub fn is_anisotropic(&self) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Category { Polymer, PolymerComposite, Elastomer, Photopolymer, Metal, Ceramic, Other }

#[derive(Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum MaterialFamily {
    Pla, Petg, Pctg, Abs, Asa, Pc, Pa6, Pa11, Pa12, PaCf, PaGf, PlaCf, PetgCf, Tpu,
    ResinStandard, ResinTough, ResinFlexible, ResinHighTemp,
    Ti6Al4V, AlSi10Mg, Ss316L, In718, MaragingSteel,
    CarbonSteel, StainlessSteel, AluminiumAlloy, TitaniumAlloy,
    Other(String),
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mechanical {
    pub elastic: Elastic,
    pub strength: Strength,
    pub elongation_at_break: Option<Directional<f64>>, // fraction (0.12 = 12 %)
    pub hardness: Option<Hardness>,
    pub plasticity: Option<Plasticity>,
}

/// Material axes 1,2,3; axis 3 = layer normal (build direction) for printed materials.
/// ν_ij = −ε_j/ε_i under σ_i (Abaqus/CalculiX engineering constants).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum Elastic {
    Isotropic { youngs: Pressure, poisson: f64 },
    /// Isotropic in the 1-2 (layer) plane. G12 = e_p / (2(1+nu_p)) derived; G13 = G23 = g_pt.
    TransverselyIsotropic { e_p: Pressure, e_t: Pressure, nu_p: f64, nu_pt: f64, g_pt: Pressure },
    /// e = [E1,E2,E3], nu = [ν12,ν13,ν23], g = [G12,G13,G23].
    Orthotropic { e: [Pressure; 3], nu: [f64; 3], g: [Pressure; 3] },
}
/// Voigt index order used by `stiffness_voigt`/`compliance_voigt` (engineering shear strains).
pub const VOIGT_ORDER: [(u8, u8); 6] = [(1, 1), (2, 2), (3, 3), (2, 3), (1, 3), (1, 2)];
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineeringConstants { pub e: [Pressure; 3], pub nu: [f64; 3], pub g: [Pressure; 3] }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IsoPolicy {
    /// min E_i, in-plane ν, min of directional strengths.
    Conservative,
    /// Layer-plane values.
    InPlane,
}
impl Elastic {
    pub fn validate(&self) -> Result<(), String>;                 // Lempriere bounds (note §2.1)
    pub fn is_isotropic(&self) -> bool;
    /// Some((E, ν)) only for `Isotropic` — what P1 solvers call.
    pub fn as_isotropic(&self) -> Option<(Pressure, f64)>;
    pub fn isotropic_equivalent(&self, policy: IsoPolicy) -> (Pressure, f64);
    pub fn engineering_constants(&self) -> EngineeringConstants;
    /// MAT-04. Canonical MPa entries, material frame.
    pub fn compliance_voigt(&self) -> [[f64; 6]; 6];
    pub fn stiffness_voigt(&self) -> [[f64; 6]; 6];
}
/// MAT-04: rotate a material-frame Voigt stiffness into the frame whose axes are the columns
/// of `r` (orthonormal). S13 passes the build-direction frame from the S16 print setup.
pub fn rotate_stiffness(c: &[[f64; 6]; 6], r: glam::DMat3) -> [[f64; 6]; 6];

/// `xy` = in-layer (axes 1-2); `z` = along axis 3. `z == None` ⇒ isotropic.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Directional<T> { pub xy: T, pub z: Option<T> }
impl<T: Copy + PartialOrd> Directional<T> {
    pub fn iso(v: T) -> Self;
    pub fn z_or_xy(&self) -> T;
    pub fn min(&self) -> T;
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strength {
    pub yield_tensile: Option<Directional<Pressure>>,      // Rp0.2 for metals
    pub ultimate_tensile: Option<Directional<Pressure>>,
    pub ultimate_compressive: Option<Directional<Pressure>>,
    pub shear: Option<Pressure>,
    pub flexural: Option<Pressure>,
}
/// MAT-04: Tsai-Wu coefficients (canonical MPa^-1 / MPa^-2) for transversely isotropic data;
/// `f13` defaults to −0.5·sqrt(F11·F33) unless given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TsaiWu { pub f1: f64, pub f3: f64, pub f11: f64, pub f33: f64, pub f44: f64, pub f66: f64, pub f12: f64, pub f13: f64 }
impl Strength { pub fn tsai_wu(&self, f13: Option<f64>) -> Result<TsaiWu, MaterialError>; }

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "scale", content = "value", rename_all = "snake_case")]
pub enum Hardness { ShoreA(f64), ShoreD(f64), Vickers(f64), Brinell(f64) }

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum Plasticity {
    Bilinear { yield_stress: Pressure, tangent_modulus: Pressure },
    /// (true plastic strain, true stress); strain strictly increasing, starts at 0.
    Table { points: Vec<(f64, Pressure)> },
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Thermal {
    pub conductivity: Option<Directional<ThermalConductivity>>,
    pub specific_heat: Option<SpecificHeat>,
    pub expansion: Option<Directional<ThermalExpansion>>,
    pub expansion_reference: Option<Temperature>,
    pub glass_transition: Option<Temperature>,
    pub melting: Option<Temperature>,               // solidus for alloys
    pub heat_deflection_045: Option<Temperature>,   // ISO 75 at 0.45 MPa
    pub max_service: Option<Temperature>,
}

/// ISO/ASTM 52900 process categories.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AmProcess {
    MaterialExtrusion, VatPhotopolymerization, PowderBedFusionPolymer, PowderBedFusionMetal,
    MaterialJetting, BinderJetting, DirectedEnergyDeposition,
}
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TempRange { pub min: Temperature, pub max: Temperature }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cost { pub per_kg: f64, pub currency: String /* ISO 4217, e.g. "EUR" */ }
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AmInfo {
    pub process: AmProcess,
    /// OrcaSlicer `filament_type` ("PLA", "PETG", "PA-CF", "TPU", …); None for resin/metal.
    pub slicer_type: Option<String>,
    pub nozzle_temp: Option<TempRange>,
    pub bed_temp: Option<TempRange>,
    pub chamber_temp: Option<TempRange>,
    /// Linear shrinkage fraction (SLS, resin compensation).
    pub shrinkage: Option<Directional<f64>>,
    pub cost: Option<Cost>,
}

// ── provenance ──
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct SourceKey(pub String);
/// Dotted property path, e.g. "density", "mechanical.elastic.youngs", "mechanical.strength.ultimate_tensile.z".
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct PropPath(pub String);
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Provenance {
    pub default_source: Option<SourceKey>,
    pub values: BTreeMap<PropPath, ValueProv>,
    /// Copies of the `Source` records used, so a document copy keeps its citations.
    pub sources: BTreeMap<SourceKey, Source>,
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ValueProv {
    pub source: Option<SourceKey>,
    pub quality: Quality,
    pub specimen: Option<SpecimenOrientation>,
    pub standard: Option<String>,                // "ISO 527-2", "ASTM D638"
    pub note: Option<String>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Quality { Measured, Derived, Typical, Estimate }
/// ISO/ASTM 52921 orthogonal orientation notation; first letter = specimen long (load) axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum SpecimenOrientation { Xyz, Xzy, Yxz, Yzx, Zxy, Zyx }   // serialized "XYZ", …
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Source {
    pub key: SourceKey, pub kind: SourceKind, pub title: String, pub publisher: Option<String>,
    pub version: Option<String>, pub date: Option<String>, pub url: Option<String>,
    pub accessed: Option<String>, pub licence: Option<String>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind { Datasheet, Standard, Handbook, Paper, CommunityDb, UserMeasured, Estimate }
impl Material { pub fn provenance_of(&self, p: &str) -> Option<&ValueProv>; }

// ── appearance ──
/// sRGB, straight alpha, as authored and as stored in 3MF (`#RRGGBBAA`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct Srgba8(pub [u8; 4]);
impl Srgba8 {
    pub fn from_hex(s: &str) -> Result<Srgba8, MaterialError>;   // "#RRGGBB" | "#RRGGBBAA"
    pub fn to_hex(self) -> String;                               // always "#RRGGBBAA"
    pub fn to_linear_f32(self) -> [f32; 4];                      // IEC 61966-2-1, alpha linear
    pub fn from_linear_f32(c: [f32; 4]) -> Srgba8;
}
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub struct Appearance {
    pub id: AppearanceId,
    pub revision: u32,
    pub name: String,
    pub base_color: Srgba8,          // alpha = coverage (blended)
    pub metallic: f32,               // 0..=1
    pub roughness: f32,              // 0..=1
    // ---- MAT-02: serde defaults keep MAT-01 files valid; defaults are not serialized
    //      (JSON, TOML) and not hashed, so MAT-01 files, documents and hashes are unchanged ----
    #[serde(default, skip_serializing_if = "is_black")] pub emissive: [f32; 3],   // linear RGB, >= 0
    #[serde(default, skip_serializing_if = "is_zero")] pub transmission: f32,     // KHR_materials_transmission, 0..=1
    #[serde(default = "ior_default", skip_serializing_if = "is_default_ior")] pub ior: f32, // 1..=MAX_IOR, default 1.5
    #[serde(default, skip_serializing_if = "Option::is_none")] pub clearcoat: Option<Clearcoat>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub textures: Option<TextureSet>, // RND-10 (P2)
}
pub const DEFAULT_IOR: f32 = 1.5;
pub const MAX_IOR: f32 = 5.0;
/// Reference thickness of the 3MF `translucent` mapping (attenuation in 1/mm, Beer–Lambert).
pub const TRANSLUCENT_REFERENCE_MM: f32 = 10.0;
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clearcoat { pub factor: f32, pub roughness: f32 }        // both 0..=1
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TextureSet { pub base_color: Option<String>, pub normal: Option<String>,
                        pub orm: Option<String>, pub scale_mm: f64 /* > 0 */, pub triplanar: bool }
impl Appearance {
    pub fn new(id: AppearanceId, name: impl Into<String>, base_color: Srgba8) -> Appearance;
    pub fn has_extensions(&self) -> bool;            // any MAT-02 field not at its default
    pub fn validate(&self) -> Result<(), MaterialError>;
    pub fn content_hash(&self) -> [u8; 32];
    /// 3MF mapping helpers for S12 (strings/values only, no XML). `displaycolor` = base colour;
    /// `pbmetallic` = (metallic, roughness) always; `translucent` when transmission > 0:
    /// attenuation_c = −ln(transmission · base_linear_c) / TRANSLUCENT_REFERENCE_MM,
    /// refractive_index = [ior; 3], roughness. Emissive, clear coat, textures: no 3MF carrier.
    pub fn to_3mf(&self) -> ThreeMfDisplay;
    /// Inverse; clamps foreign values so the result validates.
    pub fn from_3mf(id: AppearanceId, name: &str, d: &ThreeMfDisplay) -> Appearance;
}
/// A writer emits `translucentdisplayproperties` when `translucent` is set, else
/// `pbmetallicdisplayproperties` (3MF has one display-properties group per base material).
#[derive(Clone, Debug, PartialEq)]
pub struct ThreeMfDisplay {
    pub displaycolor: String,                       // "#RRGGBBAA" sRGB
    pub pbmetallic: Option<(f32, f32)>,              // (metallicness, roughness)
    pub translucent: Option<ThreeMfTranslucent>,     // MAT-02
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreeMfTranslucent { pub attenuation: [f32; 3], pub refractive_index: [f32; 3], pub roughness: f32 }

// ── libraries ──
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LibraryMeta { pub id: String, pub name: String, pub version: String,
                         pub data_licence: Option<String>, pub description: Option<String> }
pub const FORMAT_VERSION: u32 = 1;
#[derive(Clone, Debug)]
pub struct Library { /* meta, sources, materials, appearances: BTreeMap<_, Arc<_>>; path; read_only */ }
impl Library {
    pub fn new(meta: LibraryMeta) -> Library;
    pub fn from_toml_str(src: &str, origin: &str /* path or "builtin" for errors */) -> Result<Library, MaterialError>;
    pub fn to_toml_string(&self) -> String;
    pub fn load(path: &Path) -> Result<Library, MaterialError>;
    /// Atomic (tmp + fsync + rename). Err(ReadOnly) for the built-in library.
    pub fn save(&self) -> Result<(), MaterialError>;
    pub fn meta(&self) -> &LibraryMeta;
    pub fn is_read_only(&self) -> bool;
    pub fn path(&self) -> Option<&Path>;
    pub fn material(&self, id: &MaterialId) -> Option<&Arc<Material>>;
    pub fn materials(&self) -> impl Iterator<Item = &Arc<Material>> + '_;
    pub fn appearance(&self, id: &AppearanceId) -> Option<&Arc<Appearance>>;
    pub fn appearances(&self) -> impl Iterator<Item = &Arc<Appearance>> + '_;
    pub fn source(&self, key: &SourceKey) -> Option<&Source>;
    /// Validates; re-keys the id into this library; bumps `revision` if the content hash changed.
    pub fn upsert_material(&mut self, m: Material) -> Result<&Arc<Material>, MaterialError>;
    pub fn remove_material(&mut self, id: &MaterialId) -> Option<Arc<Material>>;
    pub fn upsert_appearance(&mut self, a: Appearance) -> Result<&Arc<Appearance>, MaterialError>;
    pub fn remove_appearance(&mut self, id: &AppearanceId) -> Option<Arc<Appearance>>;
    pub fn upsert_source(&mut self, s: Source);
}
/// The embedded, validated built-in library (lazy, parsed once).
pub fn builtin() -> &'static Library;
pub const BUILTIN_LIBRARY_ID: &str = "amg.builtin";
pub fn default_material_id() -> MaterialId;          // "amg.builtin/pla.fff"

#[derive(Clone, Debug, Default)]
pub struct MaterialQuery { pub text: Option<String>, pub category: Option<Category>,
                           pub process: Option<AmProcess>, pub family: Option<MaterialFamily> }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drift { UpToDate, LibraryNewer { library_revision: u32 }, LocallyModified, NotInLibrary }

/// Built-in + user libraries. Not used for resolving a document's materials (the document copy is
/// authoritative); used for picking, search, import matching and drift.
pub struct LibrarySet { /* builtin: &'static Library, user: Vec<Library> */ }
impl LibrarySet {
    pub fn builtin_only() -> LibrarySet;
    /// Loads every `*.toml` in `dir` (created if missing). Bad files are skipped and returned.
    pub fn load_user_dir(&mut self, dir: &Path) -> Vec<MaterialError>;
    pub fn create_user_library(&mut self, dir: &Path, id: &str, name: &str) -> Result<&mut Library, MaterialError>;
    pub fn libraries(&self) -> impl Iterator<Item = &Library> + '_;
    pub fn library_mut(&mut self, id: &str) -> Option<&mut Library>;   // None for builtin
    pub fn material(&self, id: &MaterialId) -> Option<&Arc<Material>>;
    pub fn appearance(&self, id: &AppearanceId) -> Option<&Arc<Appearance>>;
    pub fn search(&self, q: &MaterialQuery) -> Vec<&Arc<Material>>;   // stable order: library, name
    /// Import matching (3MF `base/@name`, STEP names): case-insensitive exact name, then
    /// `slicer_type`, then family keyword. Built-in last, so user libraries win.
    pub fn match_name(&self, name: &str) -> Option<&Arc<Material>>;
    pub fn drift(&self, doc_copy: &Material) -> Drift;
}

// ── errors ──
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum MaterialError {
    #[error("{origin}: TOML syntax error: {message}")]
    Toml { origin: String, message: String, span: Option<std::ops::Range<usize>> },
    #[error("{origin}: `{path}`: {source}")]
    Quantity { origin: String, path: String, #[source] source: amg_core::units::ParseQuantityError },
    #[error("{origin}: `{path}`: expected {expected}, got {found}")]
    Dimension { origin: String, path: String, expected: amg_core::units::Dimension, found: amg_core::units::Dimension },
    #[error("{origin}: `{path}` needs a unit")]
    MissingUnit { origin: String, path: String },
    #[error("material `{id}`: invalid `{property}`: {reason}")]
    Invalid { id: String, property: String, reason: String },
    #[error("material `{id}` has no `{property}`")]
    MissingProperty { id: String, property: &'static str },
    #[error("invalid id `{0}`")] InvalidId(String),
    #[error("{origin}: duplicate id `{id}`")] Duplicate { origin: String, id: String },
    #[error("{origin}: unknown source `{key}`")] UnknownSource { origin: String, key: String },
    #[error("{origin}: format version {found} is newer than supported {supported}")]
    TooNew { origin: String, found: u32, supported: u32 },
    #[error("library `{0}` is read-only")] ReadOnly(String),
    #[error(transparent)] Io(#[from] std::io::Error),
}
impl amg_core::Diagnostic for MaterialError { /* hints: "write `1.24 g/cm^3`", "Z values need a Z** specimen" */ }
```

### `amg-doc` additions (MAT-06; additive change to S01, flagged)
```rust
// Design (authored state) gains two persistent tables:
//   materials:   PMap<MaterialId, Arc<amg_materials::Material>>
//   appearances: PMap<AppearanceId, Arc<amg_materials::Appearance>>
impl Design {
    pub fn material(&self, id: &MaterialId) -> Option<&Arc<Material>>;
    pub fn materials(&self) -> impl Iterator<Item = &Arc<Material>> + '_;
    pub fn appearance(&self, id: &AppearanceId) -> Option<&Arc<Appearance>>;
    pub fn appearances(&self) -> impl Iterator<Item = &Arc<Appearance>> + '_;
    /// BodyProps.material resolved against the document table; None if unassigned.
    pub fn body_material(&self, body: BodyId) -> Option<&Arc<Material>>;
    pub fn body_appearance(&self, body: BodyId) -> Option<&Arc<Appearance>>;
    /// Bodies whose props reference `id`.
    pub fn material_users(&self, id: &MaterialId) -> Vec<BodyId>;
}
// Command enum (additive variants):
//   SetMaterial { material: Arc<Material> }      // upsert; Err if validate() fails
//   RemoveMaterial { id: MaterialId }             // Err(CommandError::InUse) if referenced
//   SetAppearance { appearance: Arc<Appearance> }
//   RemoveAppearance { id: AppearanceId }
// DocEvent (additive): MaterialChanged(MaterialId), AppearanceChanged(AppearanceId)
/// One transaction's worth of commands: upsert copy (if absent/different) + SetBodyProps per body
/// (+ default appearance where the body has none).
pub fn assign_material(design: &Design, bodies: &[BodyId], m: &Arc<Material>) -> Vec<Command>;
pub fn assign_appearance(design: &Design, bodies: &[BodyId], a: &Arc<Appearance>) -> Vec<Command>;
/// Removes every table entry no body references (one command list).
pub fn remove_unused_materials(design: &Design) -> Vec<Command>;
```
Per-face overrides (MAT-02; additive S01 change, recorded in S01 Interface changes 2026-12-04):
```rust
// BodyProps gains (serde default, omitted while empty):
//   pub face_appearances: Vec<(FaceSelector, AppearanceKey)>,   // later entries win
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FaceSelector {
    Face(TopoRef),     // B-rep face of a solid, DOC-06 persistent reference (kind Face)
    MeshGroup(u32),    // S07 FaceGroupId of a mesh body
}
impl FaceSelector { pub fn same_target(&self, other: &FaceSelector) -> bool; }
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceAppearances {
    pub faces: BTreeMap<u32, Arc<Appearance>>,     // B-rep face index → appearance
    pub groups: BTreeMap<u32, Arc<Appearance>>,    // mesh face-group id → appearance
    pub warnings: Vec<(usize, ResolveWarning)>,    // applied, but the match needs a look
    pub problems: Vec<(usize, FaceOverrideProblem)>, // not applied
}
impl FaceAppearances {
    pub fn is_empty(&self) -> bool;
    pub fn mesh_triangles(&self, mesh: &IndexedMesh) -> Vec<Option<Arc<Appearance>>>;
}
pub enum FaceOverrideProblem { Unresolved(ResolveError), OtherBody(BodyId), MissingGroup(u32),
                               WrongBody, UnknownAppearance(AppearanceKey) }
pub fn resolve_face_appearances(design: &Design, eval: &Evaluated,
                                kernel: &dyn amg_brep::BrepKernel, body: BodyId) -> FaceAppearances;
pub fn assign_face_appearance(design: &Design, body: BodyId, faces: &[FaceSelector],
                              a: &Arc<Appearance>) -> Vec<Command>;
pub fn clear_face_appearances(design: &Design, body: BodyId,
                              faces: Option<&[FaceSelector]>) -> Vec<Command>;
// appearance_users / remove_unused_materials count face overrides as users.
```

### `amg-ui::materials::render` (MAT-02 render adapter)
```rust
/// Plain linear floats for RND-10 (`amg-render` has no `amg-materials` dependency).
pub struct RenderAppearance { pub base_color: [f32; 4] /* linear RGB + coverage */, pub metallic: f32,
    pub roughness: f32, pub emissive: [f32; 3], pub transmission: f32, pub ior: f32,
    pub clearcoat: f32, pub clearcoat_roughness: f32 }
pub fn render_appearance(a: &Appearance) -> RenderAppearance;
impl RenderAppearance {
    pub fn preview_opacity(&self) -> f32;               // alpha · (1 − 0.75 · transmission)
    pub fn to_material(&self) -> amg_render::Material;  // RND-02: emission added to the base
                                                        // colour, coat pulls roughness by factor/2
}
pub fn render_material(a: &Appearance) -> amg_render::Material;
pub fn swatch_color(a: &Appearance) -> egui::Color32;   // browser swatch, see-through if transmissive
```

## Work packages
| ID | Title | Deps | Pri | Status | Done when |
|---|---|---|---|---|---|
| MAT-01 | `amg-materials` core: ids, `Material` + all sub-types (three elastic models with validation, `Directional`, strength, plasticity, thermal, `AmInfo`), minimal `Appearance` + `Srgba8`, `Provenance`, TOML format v1 reader/writer (unit strings, inline provenance tables, migration hook, `TooNew`), `Library` (in-memory, load/save atomic), `builtin()` embedding with a 2-material fixture, `MaterialError` + `Diagnostic`. Additive `amg-core::units` rows and typed quantities from note §2.5 (PR flagged as S00 interface change). | FND-10 | P0 | Done | Tests pass. (a) A fixture library using every property kind loads; load→save→load keeps all values within 2 ulp, and a second save is byte-identical. (b) `serde_json` round-trip of every `Material` is bit-exact. (c) Each validation rule in note §2.1–2.4 has a failing fixture giving the expected error with the TOML key path: ν = 0.5 isotropic, transversely isotropic `(1+ν_p)(1−ν_p−2ν_ptν_tp) ≤ 0`, orthotropic determinant ≤ 0, negative E, non-monotone plasticity table, `z` value with an `XZY` specimen. (d) `density = "1.24 MPa"` gives `Dimension` naming `material[0].density`. `density = "1.24"` gives `MissingUnit`. (e) An unknown `src` gives `UnknownSource`. `format_version = 2` gives `TooNew`. (f) New unit rows parse: `0.2 W/(m*K)`, `1800 J/(kg*K)` = 1.8e9 canonical, `68 ppm/K` = 6.8e-5, `12 %` = 0.12. (g) `Srgba8` hex round-trips for all 2^24 colours (alpha FF), and sRGB→linear→sRGB is identity for all 256 levels. (h) A 1000-material generated library parses in < 20 ms (criterion). `clippy -D warnings` is clean. |
| MAT-05 | Built-in library v1 data: the 17 materials of §Design "Built-in library v1" with cited `[[source]]` records, per-value provenance, conditions, AM info (Orca `slicer_type`, temperature ranges) and one default appearance each, plus ~12 generic appearances (plastics in common filament colours, brushed aluminium, steel, titanium, grey and clear resin) | MAT-01 | P0 | Done | `builtin()` loads and validates. Provenance tests (note §3.2) pass: density, in-plane E and one tensile strength are `measured` for every material; no `estimate` on density; every `src` resolves; every material has a `condition`. Plausibility-bounds test (note §3.4) passes for every material. Each FFF material whose TDS reports Z specimens has `z` strengths. Every material's `appearance` resolves. The PR description lists 10 randomly chosen values (seeded) next to the page or table of the cited document, checked by the reviewer. No source is MatWeb, CAMPUS, Granta or the Fusion library. |
| MAT-07 | `LibrarySet`: user library directory (load, create, skip-and-report bad files), `library_mut` + `upsert`/`remove` with revision bump, `search`, `match_name` (3MF/STEP import), `drift` | MAT-01 | P0 | Done | Tests pass. (a) A temp dir with 3 valid files and 1 broken file loads 3 libraries and returns exactly one error naming the broken file. (b) Editing a value via `upsert_material` bumps `revision` by 1; an unchanged upsert does not. (c) `save` with a simulated crash between write and rename (test hook) leaves the old file intact. (d) `match_name("PLA")`, `("pla")` and `("PETG Basic")` (via `slicer_type`/family) return the expected built-ins; a user material with the same name wins. (e) `drift` returns each of the 4 variants in a fixture. (f) `search` over 5000 materials < 1 ms median (criterion). (g) The built-in library rejects `library_mut`. |
| MAT-06 | Document integration (additive `amg-doc` change, flagged): `Design` material/appearance tables, 4 commands + 2 events, `body_material`/`body_appearance`/`material_users`, `assign_material`/`assign_appearance`/`remove_unused_materials`, "Update from library" command builder, `default_material` preference read by mass-property callers; minimal Phase 1 assignment (Python/CLI command + body context-menu combo if UI-07 is done, else deferred to MAT-03) | MAT-07, DOC-05, DOC-07 | P0 | Done | Tests pass. (a) `assign_material` of a built-in to 3 bodies applied as one transaction; one undo restores both the props and the table. (b) Save→load→save of the `.amg` keeps byte-identical `design.json` including materials. Loading with an empty `LibrarySet` resolves all body materials. (c) `RemoveMaterial` of a referenced material gives `CommandError::InUse`; `remove_unused_materials` removes exactly the unreferenced ones. (d) Bumping the library revision gives `Drift::LibraryNewer`, and the update command replaces the copy, undoable. (e) `BodyPropsChanged`/`MaterialChanged` events fire minimally (no `BodyGeometryChanged`). (f) A `Design` with 100 materials clones in < 1 µs (persistent map). |
| MAT-02 | Full appearance: emissive, transmission/IOR, clearcoat, `TextureSet` refs; appearance library entries; `to_3mf`/`from_3mf` incl. `pbmetallic` and `translucent`; per-face appearance overrides (`BodyProps.face_appearances`, additive S01 request) for solids (`EntityRef`) and meshes (face groups); render adapter conversion in `amg-ui::materials` | MAT-06, DOC-06 | P1 | Review | Tests pass. (a) MAT-01 appearance files still load unchanged. (b) `to_3mf`→`from_3mf` round-trips colour exactly and metallic/roughness within 1/255. (c) A per-face override on a fillet face survives an upstream sketch edit (DOC-06 resolution) in a golden test. (d) The mesh face-group override survives save/load. (e) The adapter output for a fixture appearance matches expected linear floats within 1e-6. |
| MAT-03 | Material browser (`amg-ui::materials`): "In this design" / built-in / user sections, search + filters, property sheet in display units with provenance tooltips and `estimate` warnings, drift badge + update, assign to selection, drag-drop onto browser-tree bodies and viewport bodies | UI-01, UI-04, UI-07, MAT-06 | P1 | Review | Manual test script (in the PR) passes: assign PLA to 2 selected bodies, drag Ti-6Al-4V onto a third in the viewport, undo/redo each, and drift badge appears after editing the library file. The panel draws in < 2 ms per frame with 5000 materials (search runs only on input change). Every action goes through `Command`s (verified by an undo test). |
| MAT-08 | Material and appearance editor + user library management UI: duplicate to user library, edit with unit-aware fields (FND-10 parse/format) and live validation, provenance fields, colour picker, create/rename user libraries | MAT-03, MAT-07 | P1 | Todo | Manual test script passes: duplicate `petg.fff` into a new user library, change E in GPa, see validation reject ν = 0.6, save, restart, and the edited value is shown with `revision` 2. The library file diff contains only the changed lines. Invalid input never reaches `Library::upsert_*` (unit test on the form model). |
| MAT-04 | Anisotropic printed-material models: `compliance_voigt`/`stiffness_voigt` for all three models, `rotate_stiffness` (Bond transformation), `isotropic_equivalent`, `Strength::tsai_wu`; upgrade FFF built-ins to `TransverselyIsotropic` (Z modulus from TDS, ν_pt/G_pt from cited literature, revision bump); CalculiX `*ELASTIC, TYPE=ENGINEERING CONSTANTS` line export for S13 cross-checks | MAT-01, MAT-05 | P2 | Todo | Tests pass. (a) `C · S = I` within 1e-12 (relative) for random admissible materials (proptest). (b) Isotropic `C` equals the Lamé form. (c) A transversely isotropic `C` is invariant under rotation about axis 3; a 90° rotation about axis 1 swaps E2/E3 in `engineering_constants` of the rotated compliance. (d) Tsai-Wu gives failure index 1 at uniaxial `Xt`, `Xc`, `Zt`, `Zc` and `S`. (e) Every FFF built-in has `e_t ≤ e_p` and passes admissibility. (f) The exported CalculiX line matches a hand-checked fixture. S13 consumes it (FEM orthotropic WP). |

Phase placement for MAT-05..08 is proposed in the Refinement log. The roadmap is not edited
here.

## Testing
- **Unit tests** per module, with the cases in each WP's Done-when.
- **Property tests (`proptest`):**
  - TOML and JSON round-trips of random valid materials;
  - admissibility: random engineering constants accepted iff `compliance_voigt` is positive
    definite (Cholesky), from MAT-04;
  - `C·S = I`;
  - rotation invariants.
- **Data tests (MAT-05):** provenance completeness, plausibility bounds, source resolution and
  appearance resolution run in CI on `builtin()`.
- **Golden:** `tests/golden/materials/builtin.toml` holds the content hash of every built-in
  material, so data changes are visible in review. `AMG_BLESS=1` updates it, and a changed hash
  without a `revision` bump fails.
- **Integration (MAT-06):** `.amg` round-trip; open on a machine profile with no user library;
  undo of assignment.
- **Benchmarks:** library parse (1000 materials), search (5000), `content_hash`.

## Performance targets
| Operation | Target |
|---|---|
| `builtin()` first call (≈ 17 materials + 30 appearances) | < 5 ms (cold-start budget 2 s) |
| Parse a 1000-material library | < 20 ms; user libraries load as a Background job, never on the UI thread |
| `LibrarySet::search` over 5000 materials | < 1 ms median |
| `Material::content_hash` | < 10 µs |
| Browser panel frame (5000 materials) | < 2 ms (UI budget 16 ms) |
| `Design` clone with 100 materials | < 1 µs (persistent map) |

## Open questions
1. **Owner:** default material for unassigned bodies (mass properties only). It could be
   `PLA (FFF)`, recommended for the AM focus, or Steel as in Fusion. *Default:* PLA, changeable
   in preferences. Not blocking (MAT-06).
   **Resolved 2026-10-20 (owner, QUESTIONS #28):** PLA (FFF), changeable in preferences; mass
   displays in g.
2. **Owner:** which resin brand and type do you print with on the MSLA printer, and which
   filament brands most often? MAT-05 then cites those TDS first, or adds them as extra
   entries. *Default:* the generic set in note §3.3. Not blocking.
   **Resolved 2026-10-20 (owner, QUESTIONS #36):** generic set; no brand preference given.
3. **Owner:** default currency for material cost (`AmInfo::cost`, used by S16 estimates).
   *Default:* EUR. Not blocking.
   **Resolved 2026-10-20 (owner, QUESTIONS #37):** EUR.
4. **Owner:** licence of the built-in library data file. Amalgam's own licence is still open
   (ADR-012). *Default:* same as the code, with the per-value source citations kept. Not
   blocking.
   **Resolved 2026-10-20 (owner, QUESTIONS #38):** same licence as the code, citations kept.
5. **S01 owner (lane E):** accept typed `materials`/`appearances` tables + 4 commands in
   `Design` (MAT-06), or use the extension-record fallback? *Recommended:* typed tables. Not
   blocking: MAT-06 can start on the fallback.
   **Resolved 2026-10-20 (owner, QUESTIONS #39):** typed tables. MAT-06 implements them as an
   additive S01 change (see S01 Interface changes); the extension-record fallback is not used.
6. Resolved in refinement: anisotropy representation (transversely isotropic about the build
   axis, orthotropic available; QUESTIONS #3), file format (TOML + unit strings), document
   embedding, appearance model (glTF MR core). See the Refinement log.

## Refinement log
- **2026-10-20 (S17 refinement):**
  - **Read.** AGENTS.md, vision, architecture, ADRs, roadmap, QUESTIONS (#2, #3, #10, #13
    and #22 are binding here), S00 (FND-10 units API), the units note, S01 (`BodyProps`,
    commands, extension records, `.amg` container), S05/S10/S12/S13/S14/S16 material uses.
  - **Dependency repoint.** MAT-01 now depends on **FND-10** (units), not FND-03. This is the
    agreed cross-spec repoint already recorded in S00. MAT-02's FND-03 dependency is replaced
    by MAT-06/DOC-06, since per-face overrides need persistent naming.
  - **Property set.** Derived from consumer needs (note §1).
    - S13 Q2 answer → transversely isotropic with the build axis as material axis 3, plus a
      directional failure criterion (Tsai-Wu or Z allowables).
    - S16 Q1 answer → Orca `filament_type` mapping and resin/FFF process split.
    - Owner: resin is isotropic.
    - Conventions taken from Abaqus/CalculiX, so values map one-to-one to CalculiX
      cross-checks.
  - **Units.** FND-10 lacks thermal transport units. MAT-01 adds them additively (note §2.5).
    Library files are strict about units, unlike expressions, because silent unit defaults in
    data files are a classic ×1000 error source.
  - **Sources researched.**
    - Bambu Lab PLA Basic TDS V2.0 (XY vs Z specimens, ISO 527).
    - Prusament PETG TDS v1.1. Its "vertical (XZ)" is an in-plane specimen, which led to the
      specimen-orientation rule.
    - EOS Ti64 Grade 5 MDS (heat-treated Rp0.2 945/965 MPa).
    - Formlabs Standard resin TDS (green vs post-cured).
    - Elegoo Standard resin TDS. Its modulus has no unit, so the policy needs per-value quality
      flags.
    - Eurocode values for reference metals.
    - SpoolmanDB (MIT, verified), Open Filament Database and OpenPrintTag (MIT stated, data
      licence not verified). These are cross-check sources only for now.
    - The licence policy follows from the EU database right: individual citations, no bulk
      extraction (note §3.1).
  - **Format.** TOML chosen over JSON for libraries: comments, diffs and hand editing, and
    `toml` is already a workspace dependency. JSON stays for the document copy (S01, bit-exact).
    Versioning works at three levels: `format_version` with a migration chain,
    `library.version`, and per-material `revision`.
  - **Appearance.** glTF 2.0 metallic-roughness core, because it maps 1:1 to 3MF
    `displaycolor` + `pbmetallic`. 3MF Materials Extension v1.2.1 was read: displaycolor is sRGB
    `#RRGGBB[AA]`, and pbmetallic defaults are metallicness 0 and roughness 1. OpenPBR was
    considered and rejected for now (no 3MF/glTF carriage).
  - **WP changes.**
    - MAT-01 rescoped as the crate core plus format; new MAT-05 (data), MAT-06 (document
      integration), MAT-07 (user libraries and `LibrarySet`) and MAT-08 (editor UI).
    - MAT-02 adds 3MF display helpers and per-face overrides. MAT-03 deps add UI-04, UI-07 and
      MAT-06. MAT-04 is the math plus data upgrade.
    - Proposed phases: MAT-01, MAT-05, MAT-07, MAT-06 in Phase 1 (lane G). IO-03 and AM-06 need
      per-body materials and colours in the document. MAT-02, MAT-03 and MAT-08 in Phase 3.
      MAT-04 in Phase 5.
  - **Cross-spec requests (in the report, not edited here):**
    - S00: unit rows (additive).
    - S01: typed tables, commands and `face_appearances` (additive).
    - S12: IO-03 should depend on MAT-06 for document colours/materials, and use
      `Appearance::to_3mf`/`from_3mf` + `LibrarySet::match_name`.
    - S05: INS-03 should depend on MAT-06 (body → material resolution) instead of MAT-01.
    - S16: print setup supplies the build direction used as material axis 3 and reads `AmInfo`.
    - S13: the orthotropic FEM WP depends on MAT-04, and P1 solvers use `Elastic::as_isotropic`
      or an explicit `isotropic_equivalent` with a warning.
    - Roadmap: lane G should own `amg-features::materials` if it is ever needed; currently not,
      because the helpers live in `amg-doc`.
  - **Status.** Draft → Refined.

### 2026-11-09 - MAT-01 `amg-materials` core (lane G; status Review)
**Landed** (`crates/amg-materials`, additive `amg-core::units`, no commit; see the handoff
report for the evidence per Done-when item):
- Ids (`MaterialId`, `AppearanceId`, `MaterialKey`/`AppearanceKey`), `Material` and all
  sub-types, `Elastic` (three models with Lempriere admissibility, `as_isotropic`,
  `isotropic_equivalent(IsoPolicy)`, `engineering_constants`), `Directional<T>`, `Strength`,
  `Hardness`, `Plasticity`, `Thermal`, `AmInfo`, `Provenance` (+ `Source`, `Quality`,
  `SpecimenOrientation` with the Z** rule), `Appearance` + `Srgba8`, `MaterialError` +
  `Diagnostic`.
- TOML format v1 reader and writer (unit strings, inline provenance tables, migration hook,
  `TooNew`), `Library` (in-memory edit with revision bump, atomic `save`), embedded `builtin()`
  with a two-material fixture (`pla.fff`, `ti6al4v.lpbf`; clearly labelled placeholders, values
  flagged `typical`, one `estimate` source; MAT-05 replaces them).
- `amg-core::units`: thermal-transport rows and typed quantities; recorded in S00 Interface
  changes (2026-11-09).

**Deviations and clarifications**
- **Own TOML front end.** The `toml` crate alone needs 15-20 ms to parse the 1000-material
  library (Done-when (h) budget: 20 ms for the whole load), so `format/doc.rs` has a borrowing
  parser for the subset the writer emits (and hand editing needs). It falls back to the `toml`
  crate for anything else (multi-line strings, datetimes, `inf`, hex numbers, reopened tables,
  any syntax error), which also supplies all syntax-error messages and spans. A differential unit
  test checks that both paths build the same tree. Load: 13.6 ms (criterion, release).
- `Material::content_hash` excludes `id` and `revision` as well as `provenance`. Otherwise the
  hash would change when a library re-keys the id or bumps the revision, and "bump `revision`
  if the hash changed" would be circular. Values only.
- `MaterialFamily` is serialised as a string (`pla`, `pa_cf`, `ti6al4v`, `other:<name>`) in JSON
  and TOML; the derived externally tagged form was unusable for `Other(String)`.
- `Appearance` has the MAT-01 core only (`#[non_exhaustive]`, `Appearance::new`);
  `to_3mf`/`from_3mf` and the MAT-02 fields are MAT-02. `MaterialError` gained `NoPath`
  (`Library::save` without a path); `Library` gained `set_path` and `sources()`.
- `Library::load` requires the `user.` library-id prefix; `from_toml_str` does not (it is also
  the built-in reader).
- Strict reader: unknown keys are errors (`Invalid`, with the key path). Structural errors reuse
  `Invalid` with the file as `id`. `Dimension`/`MissingUnit`/`Quantity` errors name the property
  (`material[0].density`), also for `{ v = ... }` tables. Validation errors from the loader are
  `Invalid { property: "material[0].mechanical.elastic.poisson", .. }`.
- TOML shapes the note left open: orthotropic `e`/`nu`/`g` are 3-element arrays (provenance
  paths `mechanical.elastic.e.1`, `nu.12`, `g.23`); `hardness = { scale = "shore_a", v = 95 }`;
  plasticity table `points = [{ strain = 0.0, stress = "47 MPa" }, ...]` (no per-point
  provenance); `cost = { per_kg = 24.5, currency = "EUR" }`; temperature ranges are inline
  tables `{ min = "190 degC", max = "230 degC" }`. A directional value is `k.xy`/`k.z`, or a
  plain value (isotropic).
- Writer: every quantity is written in the library unit through `FormatSpec::EXACT`, so load,
  save and load is bit-exact (stronger than the 2 ulp requirement) and the second save is
  byte-identical; where no `f64` in the library unit maps back exactly the value is written in
  the canonical unit.
- `Material::is_anisotropic` is true for a non-isotropic elastic model or any directional value
  whose `z` differs from its `xy`.
- `serde_json` is used with `float_roundtrip` (as in `amg-doc`), which `design.json` needs for a
  bit-exact copy.

**Leftovers.** Not in MAT-01 by design: `compliance_voigt`/`stiffness_voigt`,
`rotate_stiffness`, `TsaiWu` (MAT-04); `LibrarySet`, `MaterialQuery`, `Drift` (MAT-07);
`to_3mf`/`from_3mf` (MAT-02); the real built-in data and `tests/golden/materials/builtin.toml`
hash golden (MAT-05). The `Interface changes` entry of S00 documents the unit-table additions.

### 2026-11-10 - owner keeps the MAT-01 TOML front end
- The owner keeps the custom borrowing TOML reader (`format/doc.rs`) that MAT-01 added to meet the
  20 ms parse budget (13.6 ms; the `toml` crate alone is 15-20 ms). The `toml` crate stays the
  fallback for unsupported input and all syntax errors, and the differential tests that keep both
  paths identical are required for any change to the reader.

### 2026-11-11 - MAT-07 `LibrarySet` (lane G; status Review)
**Landed** (`crates/amg-materials/src/library_set.rs`, `tests/library_set.rs`, bench in
`benches/library.rs`; no commit):
- `LibrarySet` (`builtin_only`, `with_builtin`, `load_user_dir`, `create_user_library`,
  `libraries`, `library_mut`, `material`, `appearance`, `search`, `match_name`, `drift`),
  `MaterialQuery`, `Drift`.
- `Library::save_with_hook` + `SavePhase` (`#[doc(hidden)]`): fault-injection hook between the temp
  write and the rename, for the crash test.
- Evidence: (a)-(e) and (g) in `tests/library_set.rs`. (f) search over 5000 materials, release:
  0.24 ms (text query), 0.21 ms (tag query), 0.11 ms (no filter) test medians; criterion 215 us
  (text) and 126 us (all). Timing is asserted only under `AMG_STRICT_TIMING=1` (passes).

**Deviations and clarifications**
- `with_builtin(&'static Library)` is extra API. The built-in fixture has no PETG yet (MAT-05), so
  (d) `"PETG Basic"` is tested against a stand-in base library with PETG; `"PLA"`/`"pla"` also run
  against the real built-in.
- `match_name`: exact name (ASCII case-insensitive), then `slicer_type` equal to the whole name or
  one of its words, then a family keyword among the words (case and punctuation insensitive, so
  `PA-CF` matches `pa_cf`). Within each step user libraries beat the built-in one; ties go to the
  lowest id.
- `drift`: equal content hash is `UpToDate` whatever the revision; otherwise library revision >
  copy revision is `LibraryNewer` (even if the copy was also edited), else `LocallyModified`.
- `load_user_dir` creates the directory, skips non-`*.toml` files (so a stale `.toml.tmp` left by a
  crash is ignored), reloads by path, and reports a library id already loaded from another file as
  `Duplicate`. `create_user_library` requires the `user.` prefix, refuses an existing file and
  saves the empty library at once.
- `search` order: built-in first, then user libraries by id; within a library by name, then id.
  Text matches name, id, description and tags (ASCII case-insensitive).
- No new dependency; the custom TOML reader is untouched.

**Leftovers.** None for MAT-07. MAT-05 data lets the `PETG Basic` check run on the real built-in.

### 2026-11-11 - MAT-05 built-in library v1 data (lane G; status Review)
**Landed** (`crates/amg-materials/data/builtin/{materials,appearances}.toml`,
`tests/builtin_data.rs`, `tests/golden/materials/builtin.toml`; no commit, no new dependency):
- The 17 materials of §Design "Built-in library v1" with 27 `[[source]]` records (URL of the copy
  actually fetched, accessed 2026-11-11) and a page/table note on almost every value; 18 generic
  appearances (8 plastic colours, carbon-black, SLS white, grey/dark-grey/clear resin, titanium,
  brushed and as-built aluminium, steel, stainless).
- Primary documents: Bambu Lab TDS (PLA Basic V2.0, PETG HF V1.0, ABS V2.0, ASA V2.0, PAHT-CF
  V2.0, TPU 95A V3.0; XY and Z specimens), Stratasys FDM Nylon 12 (XZ/ZX), EOS PA 2200 Balance
  PDS, Formlabs Grey Resin V5 and Tough 2000 V2 TDS plus the Formlabs density white paper, EOS
  MDS for Ti64 (07.2022), AlSi10Mg (12.2017) and 316L, AddUp AlSi10Mg (modulus only),
  thyssenkrupp S235Jxx and 1.4404, Ovako S235JR (ν), Smiths Metal Centres 6061 and Ti-6Al-4V,
  ATI Ti-6Al-4V (density); ν of PLA, PETG and ABS from open-access papers (Gaweł 2023, Wikło
  2025, Cantrell et al.).
- Tests: v1 id set and validation, note §3.2 provenance rules, §3.4 bounds, Z strengths for all 7
  FFF entries (all their TDS have Z specimens), appearance resolution, no aggregator/Fusion source,
  content-hash golden (`AMG_BLESS=1`; a changed hash without a revision bump fails), the seeded
  10-value review sample (`test(seeded_review_sample) --no-capture`), `match_name("PETG Basic")`
  on the real built-in (MAT-07 leftover), and the < 5 ms parse budget under `AMG_STRICT_TIMING=1`
  (0.57 ms median, test profile).

**Deviations and clarifications**
- **Poisson's ratio.** No fetched datasheet gives ν. PLA, PETG, ABS and S235 use cited values
  (`typical`). The other 13 use `q = "estimate"` with the `amg-estimate` source record and a note
  (ASA reuses the ABS paper value, also flagged `estimate`). The test only allows `estimate` on ν.
  MAT-04, or a later data pass, can replace them with cited values.
- **Sources other than note §3.3.** The S17 candidates are not all freely fetchable: the
  Eurocodes, EN 10025/10088 and ASTM B348/F-series are paywalled, so producer datasheets that
  quote them replace them. The EOS AlSi10Mg and current 316L sheets give no modulus, so E comes
  from AddUp (AlSi10Mg, FormUp 350) and the EOS 316L 05.2014 sheet. Formlabs Grey V5 has no
  post-cured density, so the green-state value (1.21 g/cm³) is used, and the note says so.
  The Smiths 6061 sheet does not name the temper; its values are the T6 level, and the condition
  says so. Neat PA12 filament data is Stratasys FDM Nylon 12; in-plane values come from on-edge
  (`XZY`) specimens and have no nozzle/bed temperature (Stratasys printers only).
- **Extra plausibility row.** Sintered PA12 (0.93 g/cm³) is below the unfilled-FFF density bound,
  so the test adds a "PBF polymer" row (ρ 0.85-1.10, E 1.0-2.5 GPa, ν 0.30-0.42, UTS 30-60 MPa).
  The note's §3.4 table is not edited here; the owner may copy the row into the note.
- "One tensile strength" is the in-plane ultimate strength, or the yield strength where only that
  is given (PA12 FFF, S235, 1.4404; the steel values are specified minimums, flagged in the note).
- `pla.fff` and `ti6al4v.lpbf` keep `revision = 1`: no document can hold a copy of the MAT-01
  fixture before MAT-06, so the v1 data starts the revision history (golden).
- Two MAT-01 tests in `tests/library.rs` asserted fixture specifics and were updated: material
  count 2 → 17, and the PLA source key `mat01-fixture` → `bambu-pla-basic-tds-v2`. Everything else
  is unchanged.

**Leftovers.** Cited ν for the 13 `estimate` entries; per-material AM defaults (S16 request);
`cost` (no cited prices). MAT-04 upgrades the FFF entries to transversely isotropic.

### 2026-11-15 - MAT-06 document integration (lane G; status Review)
What landed (`amg-doc` additive change, recorded in S01 Interface changes 2026-11-15 - MAT-06):
- `Design` gains `materials`/`appearances` persistent tables (`PMap<Id, Arc<_>>`), written to
  `design.json` as arrays of values sorted by id, omitted when empty. Files without materials
  serialize exactly as before and `FORMAT_VERSION` is unchanged. Load rejects duplicate ids,
  invalid entries and key/id mismatches (`Design::validate`).
- Read API as in Interfaces, plus `appearance_users` and
  `mass_material(body, &MaterialPrefs, &LibrarySet) -> Option<MassMaterial>` (the assigned copy,
  else the `default_material` preference from the design table, then the libraries;
  `defaulted` tells callers which). Low-level `set_/remove_material`, `set_/remove_appearance`.
- Commands `SetMaterial`/`RemoveMaterial`/`SetAppearance`/`RemoveAppearance`; events
  `MaterialChanged`/`AppearanceChanged` from the authored diff (no geometry events).
- Builders `assign_material`, `assign_material_in` (with a `LibrarySet` for the default
  appearance), `assign_material_by_id` (id in design, then libraries, then `match_name`: the
  Python/CLI entry point), `assign_appearance`, `remove_unused_materials`,
  `update_from_library`.
- `amg_materials::MaterialPrefs { default_material }` (default `amg.builtin/pla.fff`, serde,
  missing fields default).

Deviations:
- `BodyProps.material`/`appearance` keep the `MaterialKey(String)`/`AppearanceKey(String)` stub
  newtypes (wire-identical, `serde(transparent)`), with `MaterialKey::of`/`id()` converters;
  a key that does not parse or is not in the table resolves to `None`. Replacing the types would
  break an existing S01 test that uses a free-form key.
- `CommandError::InUse` for materials/appearances reports `id: 0` (string ids do not fit `u64`)
  and the users' body origin ids in `by`.
- `assign_material` sets the material's default appearance only on bodies with no appearance or
  with the previous material's default appearance; an explicitly chosen appearance is kept.
- `body_appearance` falls back to the material's default appearance when the body has none.
- `update_from_library` also applies to `Drift::LocallyModified` (the browser asks first);
  `UpToDate` gives no commands, `NotInLibrary` gives `CommandError::Invalid`.
- `remove_unused_materials` also removes appearances that no body uses and that are not the
  default appearance of a kept material.

Leftovers:
- Python/CLI wiring of `assign_material_by_id` in `amg-script`/`amg-cli` (S18, lane E: both
  are stubs today).
- Body context-menu combo: UI-07 is `Todo`, so it moves to MAT-03.
- Storing `MaterialPrefs` in the application preference file (app shell).

### 2026-12-03 - MAT-03 material browser (lane G; status Review)
What landed (`amg-ui::materials`, small additive `amg-materials` additions):
- **Command and panel.** "Physical Material" (`materials.physical_material`, own pictogram
  `materials-physical`) in Design ▸ Solid ▸ Modify and Mesh ▸ Modify, in command search
  (keywords material, physical, density, …) and on the context menu of a body (viewport pick or
  browser body row; this is MAT-06's deferred body context-menu entry). It opens the right-dock
  panel `materials.browser`, available in every workspace.
- **Panel** (`materials::panel::MaterialBrowser`), modelled on Fusion's Physical Material
  dialog: search field (with clear button) and category / process / family filters (only the
  values present in the loaded libraries); "Assign to selection" with the selected-body count
  and the reason it is disabled; "Reload libraries" (a spinner, `busy::spinner_labeled`, while
  the job runs); collapsible sections "In this design" (body counts, "unused"), "Built-in" and
  one per user library, virtualised with `ScrollArea::show_rows`; a resizable property sheet of
  the selected material below.
- **Property sheet** (`materials::sheet`): General / Mechanical / Thermal / Additive
  manufacturing groups. Values are in display units by the design's length unit (mm/cm/m:
  g/cm³, GPa, MPa, °C; in/ft: g/cm³, ksi, °F; W/(m·K), J/(kg·K), ppm/K, % unchanged), through
  `amg_core::units::format_quantity`. Directional strengths show as "(XY)" / "(Z)" rows. Each
  value has a provenance tooltip (source title, publisher and version, quality, specimen
  orientation, standard, note); `estimate` values carry a ⚠ glyph (accessible label
  "Estimate: <property>") and a tooltip line.
- **Drift.** Design rows show a badge from `LibrarySet::drift`: "⚠ Update" (library newer) or
  "⚠ Edited" (local changes; accessible label "Update from library: <name>"). Update for a newer
  library entry is one click; for a locally modified copy the sheet asks first ("Discard changes
  and update"). Libraries reload on "Reload libraries" and whenever the window regains focus
  (so editing the library file in another program and coming back shows the badge).
- **Assign.** "Assign to selection", the row context menu, a drag from a row onto a viewport
  body, or a drop on a browser-tree body row (mesh and solid bodies). Every action is one
  `CommitBatch` (one undo step) built with `assign_material_in` / `update_from_library` /
  `RemoveMaterial` / `remove_unused_materials`; labels "Physical Material: <name>",
  "Update from library: <name>", "Remove material", "Remove unused materials".
- **Drag and drop** (`materials::drop`): the row puts a `MaterialDrag` into
  `egui::DragAndDrop`; a chip follows the pointer ("Drop to assign" over a body, "Drop on a
  body" elsewhere). Viewport: the router's hover pick (`CmdEnv::hovered`) highlights the body
  under the pointer during the drag and the panel assigns on release. Browser tree: the new
  additive `BrowserProvider::{accepts_drop, on_drop}` hook (S11 Interface changes 2026-12-03 -
  MAT-03) outlines the row and highlights its body.
- **Appearance colours** (`materials::tint`): a per-document layer sets `LayerOut::body_tints`
  to each body's appearance base colour, so an assignment shows in the viewport at once. INS-10
  "Display Component Colours" wins while it is on. Rebuilt only on document changes.
- **User library folder** (`materials::libs`): `<config dir>/Amalgam/materials` (override with
  `set_user_library_dir`, used by tests). A missing folder is not created; files that fail to
  load are listed in one warning toast.
- `amg-materials`: `Category::ALL`, `AmProcess::ALL`, `MaterialQuery::{is_empty, matches}` (the
  same filter `LibrarySet::search` uses, for the design section).

Done-when evidence (`crates/amg-ui/tests/material_browser.rs`, 17 kittests on the real app,
one of them needs the `occt` feature):
- Manual test script as kittests: `assign_pla_to_two_selected_bodies_is_one_undo_step`,
  `drag_ti6al4v_onto_a_body_in_the_viewport_is_one_undo_step` (real pointer drag from the row
  to the third cube's screen position), `occt_solid::drag_ti6al4v_onto_an_occt_solid_in_the_viewport_is_one_undo_step`
  (the same drag onto a real OCCT box from Solid ▸ Box, `--features testing,occt`), `the_drift_badge_appears_after_the_library_file_changed_and_update_is_undoable`
  (edits the library file on disk, reload button and window refocus), plus
  `dropping_on_browser_tree_body_rows_assigns_mesh_and_solid_bodies`,
  `a_locally_modified_copy_asks_before_update`, `remove_unused_materials_is_one_undo_step`.
  Each compares the material tables and body properties before an action with the state after
  undo, and after redo with the state after the action.
- 5000 materials: `timing_panel_frame_with_5000_materials` (5021 rows, sheet shown, 320 × 900 pt,
  test profile) median 0.15 ms, p95 0.20–0.35 ms, max 0.4–0.6 ms over runs (budget 2 ms,
  asserted on the median under `AMG_STRICT_TIMING=1`). A frame that also searches (a
  keystroke) takes 1.54 ms median, 2.5 ms max. `search_runs_only_on_input_change_with_5000_materials`
  checks that idle frames, pointer moves, selection and document edits do not search, one typed
  string is one search and clearing is one more. Criterion bench
  `amg-ui/benches/materials.rs` (`material_browser_5000/{steady_frame, search_frame}`).
- BUSY FEEDBACK: loading a 5000-material user library takes 158 ms, so it runs as the
  Background job "Loading material libraries" with a spinner in the panel. Everything else the
  panel does on the UI thread stays under 3 ms (above).
- Also: provenance tooltip, estimate glyph, inch design in ksi / °F, filters, appearance colours
  vs component colours, the command's placements and context menus, and
  `the_panel_fits_the_window` (no widget past the window edge). The UI-25 audit
  (`hit_targets`) walks the panel too.

Manual test script (owner GUI check):
1. Create or import three bodies. Select two, open Physical Material (Modify menu, body context
   menu or search), click "PLA (FFF printed)", "Assign to selection". Both bodies turn PLA's
   colour; "In this design" lists PLA with "2 bodies". Undo removes it, redo brings it back.
2. Search "Ti-6", drag "Ti-6Al-4V (LPBF)" onto the third body in the viewport (the body
   highlights under the pointer). Undo / redo.
3. Duplicate a built-in into a user library file in `%APPDATA%/Amalgam/materials/` (by hand
   until MAT-08), assign it, edit a value and bump `revision` in the file, switch back to
   Amalgam: the row shows "⚠ Update"; click it; undo brings the badge back.

Deviations:
- Libraries reload on window focus and on the button; there is no file watcher (no new
  dependency; editing happens outside the app until MAT-08).
- The panel's appearance colours are flat base colours through the INS-10 tint hook, not the
  MAT-02 PBR adapter.

Leftovers:
- Preferences page for the user library folder and `default_material` (MAT-08 / app shell).
- Full PBR appearance in the viewport (MAT-02).
- The browser-tree right-click does not select the clicked body first, so "Assign to selection"
  from there needs the body selected (UI-07 behaviour, unchanged).
- Lane D note: the dock hosts panels inside a two-way scroll area, so a panel whose content is
  wider than its slot scrolls sideways instead of shrinking. The browser sizes its filters to
  the slot and lays the list and sheet out in the visible part only.

### 2026-12-04 - MAT-02 full appearance, 3MF display mapping, per-face overrides, render adapter (lane G; status Review)
**Landed** (no commit, no new dependency):
- **`amg-materials` appearance model** (`appearance.rs`): `emissive` (linear RGB, ≥ 0, above 1
  allowed like `KHR_materials_emissive_strength`), `transmission` (0..=1), `ior` (1..=5, default
  1.5), `clearcoat: Option<Clearcoat { factor, roughness }>`, `textures:
  Option<TextureSet { base_color, normal, orm, scale_mm, triplanar }>` (references only),
  `has_extensions`, validation with field paths (`clearcoat.roughness`, `emissive.1`). Every
  MAT-02 field is left out of JSON, TOML and `content_hash` while it has its default, so MAT-01 /
  MAT-05 files, `design.json` copies and hashes are unchanged (no drift for existing documents).
- **TOML** (reader/writer, format v1 unchanged): optional keys `emissive = [r, g, b]`,
  `transmission`, `ior`, `clearcoat = { factor, roughness }`, `textures = { base_color, normal,
  orm, scale_mm, triplanar }`, written only when not default (fixed point kept); unknown keys stay
  errors. The custom TOML front end is untouched (only the appearance reader uses its existing
  array / inline-table / bool values); its differential test still passes.
- **3MF display mapping**: `to_3mf`/`from_3mf` with `ThreeMfDisplay`/`ThreeMfTranslucent` (see
  Interfaces). `pbmetallic` is always filled, `translucent` when `transmission > 0`: per linear
  channel `attenuation = −ln(transmission · base) / 10 mm` (`TRANSLUCENT_REFERENCE_MM`; 3MF stores
  a Beer–Lambert coefficient in 1/mm, glTF a surface factor, so one reference wall thickness
  links them; transmitted fractions below 1e-4 are clamped), `refractive_index = [ior; 3]`.
  `from_3mf` inverts it from the channel with the most base colour and clamps foreign values.
  Emissive, clear coat and textures have no 3MF carrier.
- **Built-in appearance entries** (15 new, 33 in all; the 18 MAT-05 entries are unchanged):
  `glass.clear`, `glass.frosted`, `resin.clear-transmissive`, `plastic.pmma-clear`,
  `plastic.pc-clear`, `plastic.petg-translucent-blue`, `plastic.rubber-black`,
  `paint.gloss-red`, `paint.metallic-blue` (clear coat), `emissive.white`, `emissive.red`,
  `metal.chrome`, `metal.gold`, `metal.copper`, `metal.brass`. IORs are typical handbook values
  (soda-lime 1.52, PMMA 1.49, PC 1.585, PETG 1.57); polished-metal colours are approximate
  published linear F0 values converted to sRGB (file header). No material's default appearance
  changed (that would need revision bumps).
- **Per-face overrides** (`amg-doc`, additive S01 change, S01 Interface changes 2026-12-04):
  `BodyProps.face_appearances: Vec<(FaceSelector, AppearanceKey)>`, `FaceSelector::{Face(TopoRef),
  MeshGroup(u32)}`, `resolve_face_appearances` (DOC-06 resolution for solid faces, group ids for
  meshes; unresolved overrides are reported, the face keeps the body appearance),
  `assign_face_appearance` / `clear_face_appearances`; face overrides count as appearance users
  (`RemoveAppearance` → `InUse`, "remove unused" keeps them).
- **Render adapter** (`amg-ui::materials::render`): `RenderAppearance` (all parameters as linear
  `f32`) for RND-10, and `to_material()` → RND-02 `amg_render::Material` with deterministic
  approximations (opacity `alpha · (1 − 0.75 · transmission)`, emission added to the base colour,
  roughness pulled towards the coat roughness by `factor / 2`). `swatch_color` for the browser.
- **Material browser** (MAT-03 panel): swatches come from the adapter (clear and translucent
  appearances look see-through), and the property sheet has an "Appearance" group for the
  material's default appearance (name, colour with opacity, metallic, roughness, plus
  transmission / IOR / emission / clear coat / textures where set). Visible UI change: the row
  stays at **Review** for the owner's look.

**Done-when evidence**
- (a) `amg-materials/tests/appearance.rs`: `a_mat01_appearance_file_loads_with_defaults_and_saves_byte_identical`
  (a MAT-01-written file loads with every extension at its default and the MAT-02 writer
  reproduces it byte for byte), `a_mat01_fixture_library_still_loads` (the MAT-01 "every property
  kind" fixture), `a_mat01_hashes_and_json_are_unchanged` (content hash = the MAT-01 formula and
  `design.json` keys = the MAT-01 keys for the MAT-01 file and all 18 MAT-05 built-ins),
  `a_mat01_document_json_deserializes` (a MAT-06 `design.json` appearance copy round-trips to the
  same text). All earlier MAT-01/05/06/07 tests pass unchanged.
- (b) `b_builtin_appearances_round_trip_through_3mf` (all 33 built-ins), `b_mapping_values`, and
  the proptest `b_random_appearances_round_trip_through_3mf` (2000 cases): colour exact,
  metallic / roughness within 1/255 (also after printing every number with 6 decimals as an XML
  writer would), transmission within 1/255, IOR within 1e-5.
- (c) Golden `tests/golden/materials/face_override_fillet.json`, run by
  `amg-features/tests/materials_face_override.rs` (`--features occt`) with the DOC-13 corpus
  harness on real S04 features: a 100 × 60 sketch extruded 40 mm, top front edge filleted r 5; the
  override is put on the fillet face (Cylinder, 785.398 mm²); the sketch is widened to 140 mm
  (`sketch_edit` moves three lines) and the design is saved and reloaded; the stored reference
  resolves `Exact` with no warning and the override lands on exactly one face, the new fillet
  face (Cylinder, centroid (70, 1.8169, 38.1831), 1099.557 mm², checked by fingerprint); the rest
  of the body keeps its appearance.
- (d) `amg-doc/tests/face_appearances.rs::d_mesh_face_group_override_survives_save_and_load`: a
  direct-mode mesh body with three face groups, two group overrides (one transmissive glass),
  `.amg` save → load: equal `BodyProps`, MAT-02 fields of the copies intact, `design.json` a fixed
  point, and after recompute the overrides cover exactly the triangles of their groups.
- (e) `amg-ui` `materials::render::tests::e_adapter_output_matches_expected_linear_floats`: a
  tinted, translucent, clear-coated, emissive fixture; every float within 1e-6 of hand values
  (sRGB decoded independently in f64) for `RenderAppearance` and the RND-02 `Material`.

**Deviations and clarifications**
- `FaceSelector::Face` stores the `TopoRef` of `EntityRef::Topo` (the spec said `EntityRef`
  faces): only face references make sense there, and `BodyProps::check` rejects a non-face kind.
- Face overrides are resolved at the end of the timeline, on demand
  (`resolve_face_appearances`), not inside recompute; the stored reference is not rewritten
  ("Accept match" is not needed for an exact or warned match).
- 3MF: the S17 helpers produce values only; `amg-io`'s 3MF writer and reader are not changed
  (S12 owns the XML; request below). `ior = 1.0` comes back from 3MF as 1.5, because 3MF's default
  refractive index is 1 (means "not given").

**Leftovers** (proposed follow-ups)
- **Viewport.** The viewport still draws flat base colours through the INS-10 tint hook (MAT-03);
  drawing the full RND-02 material per body (metallic, roughness, transmission as opacity) needs
  an additive per-body `Material` hook in the `amg-ui` scene adapter (lane D), and per-face
  overrides need per-face materials in one instance (S10 / S11). Requests recorded under Interface
  changes below.
- **Appearance dialog** (Fusion's Appearance command: appearance library, drag onto bodies and
  faces, "In this design" list, replace) as a new lane-G UI WP on top of the builders here; the
  face pick uses `topo_ref_at` + `assign_face_appearance` (one undo step).
- **3MF** (S12): write `pbmetallic`/`translucent` display properties from `to_3mf` and read them
  with `from_3mf`; export per-face overrides of meshes and solids as per-triangle base-material
  indices.

## Interface changes

### 2026-10-20: requests from the wave-2 refinements (S02, S05, S10, S11, S12, S16, S17, S20)

Additive requests recorded by the integration pass; the owning lane confirms or adjusts them when it implements the affected WP.

- **From S16 (AM), optional P1.** Per-material AM defaults: `technology`,
  `critical_overhang_angle: Option<Angle>`, `min_wall: Option<f64>` (S16 proposed
  `PhysicalMaterial::am: Option<AmProps>`; adding them to the existing `AmInfo` is equivalent), so
  α can default per material (PLA / PETG / resin). Not blocking.
- **From S05 (inspection).** INS-03 depends on MAT-06 for density lookup per `MaterialKey` and the
  design default material (QUESTIONS #28).
- **From S12 (import/export).** IO-14 depends on MAT-06 (S17's IO-03 request retargeted to the
  document adapter); S12 converts `Srgba8` ↔ `amg_mesh::Rgba8`.

### 2026-11-09: MAT-01 landed (additive `amg-core::units` rows)
The unit rows, `Dimension` constants and typed quantities of note §2.5 are in `amg-core`, with
the one deviation (`/K` instead of `1/K`) and the two extra canonical-unit rows. Details are in
the S00 spec's Interface changes (2026-11-09 - MAT-01).

### 2026-11-15: MAT-06 landed (additive `amg-doc` change)
Material/appearance tables, 4 commands, 2 events and the builders are in `amg-doc`, as
requested above under Interfaces, with the deviations of the Refinement log (2026-11-15 -
MAT-06). Details are in the S01 spec's Interface changes (2026-11-15 - MAT-06).

### 2026-12-03: MAT-03 landed (additive)
- `amg-materials`: `Category::ALL`, `AmProcess::ALL` (declaration order),
  `MaterialQuery::is_empty`, `MaterialQuery::matches(&Material)` (the filter of
  `LibrarySet::search`, for lists that are not a `LibrarySet`).
- `amg-ui` framework (lane D): `BrowserProvider::{accepts_drop, on_drop}` default methods,
  `icons::cmd::MATERIALS_SET`; details in S11 Interface changes (2026-12-03 - MAT-03).

### 2026-12-04: MAT-02 landed (additive)
- `amg-materials`: `Appearance` MAT-02 fields, `Clearcoat`, `TextureSet`, `ThreeMfDisplay`,
  `ThreeMfTranslucent`, `DEFAULT_IOR`, `MAX_IOR`, `TRANSLUCENT_REFERENCE_MM`,
  `Appearance::{has_extensions, to_3mf, from_3mf}` (lane G's own crate).
- `amg-doc` (lane E): `BodyProps.face_appearances`, `FaceSelector`, `FaceAppearances`,
  `FaceOverrideProblem`, `resolve_face_appearances`, `assign_face_appearance`,
  `clear_face_appearances`; `appearance_users` / `remove_unused_materials` count face overrides.
  Details in the S01 spec's Interface changes (2026-12-04 - MAT-02).
- **Requests (open):**
  - **S11 (lane D), `amg-ui` scene adapter:** an additive per-body material hook next to
    `LayerOut::body_tints` (for example `body_materials: Option<Arc<BTreeMap<BodyId,
    amg_render::Material>>>`), so the materials layer can draw metallic, roughness and
    transmission (`materials::render::render_material`) instead of a flat tint; INS-10 keeps
    precedence as today.
  - **S10 / S11, per-face appearance:** a way to draw a B-rep face range or a set of mesh
    triangles of one instance with another `Material` (for example per-face material indices in
    `MeshData` plus a small per-instance material table), fed from
    `amg_doc::resolve_face_appearances` (B-rep face index / mesh group → appearance).
  - **S12 (lane G, IO):** `amg-io` 3MF: write `pbmetallicdisplayproperties` /
    `translucentdisplayproperties` from `Appearance::to_3mf` and read them with `from_3mf`
    (today they are skipped); export per-face overrides as per-triangle base-material indices.
