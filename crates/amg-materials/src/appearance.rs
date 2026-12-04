//! Appearance (note §6): sRGB base colour plus glTF 2.0 metallic-roughness (MAT-01), and the
//! MAT-02 extensions: emissive colour, `KHR_materials_transmission` / `KHR_materials_ior`,
//! `KHR_materials_clearcoat` and texture references. Every MAT-02 field has a serde default
//! and is left out of JSON, TOML and the content hash while it has its default value, so MAT-01
//! files, documents and hashes are unchanged.
//!
//! [`Appearance::to_3mf`] / [`Appearance::from_3mf`] map to the 3MF Materials Extension v1.2.1
//! display properties (`displaycolor`, `pbmetallic`, `translucent`); S12 writes the XML.

use crate::error::MaterialError;
use crate::id::AppearanceId;

/// sRGB, straight alpha, as authored and as stored in 3MF (`#RRGGBBAA`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct Srgba8(pub [u8; 4]);

fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn srgb_to_linear(c: f64) -> f64 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(l: f64) -> f64 {
    if l <= 0.003_130_8 {
        l * 12.92
    } else {
        1.055 * l.powf(1.0 / 2.4) - 0.055
    }
}

impl Srgba8 {
    /// Parses `#RRGGBB` (alpha FF) or `#RRGGBBAA`.
    pub fn from_hex(s: &str) -> Result<Srgba8, MaterialError> {
        let bad = || MaterialError::Invalid {
            id: s.to_owned(),
            property: "base_color".to_owned(),
            reason: "expected #RRGGBB or #RRGGBBAA".to_owned(),
        };
        let b = s.as_bytes();
        if !matches!(b.len(), 7 | 9) || b[0] != b'#' {
            return Err(bad());
        }
        let mut out = [0xFF_u8; 4];
        for (i, pair) in b[1..].chunks_exact(2).enumerate() {
            let (hi, lo) = (
                hex_val(pair[0]).ok_or_else(bad)?,
                hex_val(pair[1]).ok_or_else(bad)?,
            );
            out[i] = hi << 4 | lo;
        }
        Ok(Srgba8(out))
    }

    /// Always `#RRGGBBAA`, upper case.
    pub fn to_hex(self) -> String {
        const D: &[u8; 16] = b"0123456789ABCDEF";
        let mut s = String::with_capacity(9);
        s.push('#');
        for v in self.0 {
            s.push(char::from(D[usize::from(v >> 4)]));
            s.push(char::from(D[usize::from(v & 15)]));
        }
        s
    }

    /// Linear-light floats (IEC 61966-2-1 transfer curve); alpha stays linear.
    pub fn to_linear_f32(self) -> [f32; 4] {
        let [r, g, b, a] = self.0;
        let f = |v: u8| srgb_to_linear(f64::from(v) / 255.0) as f32;
        [f(r), f(g), f(b), f64::from(a) as f32 / 255.0]
    }

    /// Inverse of [`to_linear_f32`](Srgba8::to_linear_f32), rounded to the nearest level.
    pub fn from_linear_f32(c: [f32; 4]) -> Srgba8 {
        let enc = |l: f32| (linear_to_srgb(f64::from(l).clamp(0.0, 1.0)) * 255.0).round() as u8;
        Srgba8([
            enc(c[0]),
            enc(c[1]),
            enc(c[2]),
            (f64::from(c[3]).clamp(0.0, 1.0) * 255.0).round() as u8,
        ])
    }
}

impl TryFrom<String> for Srgba8 {
    type Error = MaterialError;
    fn try_from(s: String) -> Result<Srgba8, MaterialError> {
        Srgba8::from_hex(&s)
    }
}

impl From<Srgba8> for String {
    fn from(c: Srgba8) -> String {
        c.to_hex()
    }
}

/// Default index of refraction (glTF `KHR_materials_ior`, typical glass and plastics).
pub const DEFAULT_IOR: f32 = 1.5;

/// Highest accepted index of refraction (germanium is about 4; nothing ordinary is above 5).
pub const MAX_IOR: f32 = 5.0;

/// Thickness, mm, at which a 3MF `translucent` attenuation gives the appearance's transmitted
/// colour (`transmission × base colour`, linear). 3MF stores an attenuation coefficient
/// (1/mm, Beer–Lambert); glTF-style appearances store a surface transmission factor, so the
/// mapping fixes one reference thickness: a typical wall of a printed part.
pub const TRANSLUCENT_REFERENCE_MM: f32 = 10.0;

/// Smallest transmitted fraction written to 3MF: keeps the attenuation finite (≈ 0.92/mm at
/// the reference thickness).
const MIN_TRANSMITTANCE: f32 = 1e-4;

fn ior_default() -> f32 {
    DEFAULT_IOR
}

fn is_default_ior(v: &f32) -> bool {
    *v == DEFAULT_IOR
}

fn is_zero(v: &f32) -> bool {
    *v == 0.0
}

fn is_black(v: &[f32; 3]) -> bool {
    v.iter().all(|c| *c == 0.0)
}

/// `KHR_materials_clearcoat`: a thin, clear, dielectric layer on top (car paint, lacquer).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clearcoat {
    /// Layer strength, 0..=1 (0 = no clear coat).
    pub factor: f32,
    /// Perceptual roughness of the layer, 0..=1.
    pub roughness: f32,
}

/// Texture references (RND-10, P2). Each map is a path relative to the library file or the
/// document's `textures/` folder; the appearance holds references only, never image data.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TextureSet {
    /// sRGB base-colour map (multiplies `base_color`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_color: Option<String>,
    /// Tangent-space normal map.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<String>,
    /// Occlusion (R), roughness (G), metallic (B), as in glTF.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub orm: Option<String>,
    /// Size of one texture repeat on the part, mm (> 0).
    pub scale_mm: f64,
    /// Triplanar projection (no UVs needed; the usual choice for CAD bodies).
    pub triplanar: bool,
}

/// glTF metallic-roughness appearance with the MAT-02 extensions. The core maps 1:1 to 3MF
/// `displaycolor` + `pbmetallic`; see [`Appearance::to_3mf`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub struct Appearance {
    /// Id (`<library>/<local>`).
    pub id: AppearanceId,
    /// Bumped on any value change.
    pub revision: u32,
    /// Display name.
    pub name: String,
    /// sRGB base colour; alpha is coverage (blended transparency, like glTF `BLEND`).
    pub base_color: Srgba8,
    /// Metallic factor, 0..=1.
    pub metallic: f32,
    /// Roughness factor, 0..=1.
    pub roughness: f32,
    // ---- MAT-02 (serde defaults keep MAT-01 files valid; defaults are not written) ----
    /// Emitted radiance, linear RGB, each ≥ 0 (glTF `emissiveFactor`; above 1 like
    /// `KHR_materials_emissive_strength`). Black = not emissive.
    #[serde(default, skip_serializing_if = "is_black")]
    pub emissive: [f32; 3],
    /// `KHR_materials_transmission`: fraction of light passing through the surface, 0..=1
    /// (glass, clear resin). Tinted by the base colour.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub transmission: f32,
    /// `KHR_materials_ior`: index of refraction, 1..=[`MAX_IOR`], default [`DEFAULT_IOR`].
    #[serde(default = "ior_default", skip_serializing_if = "is_default_ior")]
    pub ior: f32,
    /// Clear-coat layer, if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearcoat: Option<Clearcoat>,
    /// Texture maps, if any (drawn from RND-10; until then the factors alone are used).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub textures: Option<TextureSet>,
}

/// The 3MF display values of an appearance (3MF Materials Extension v1.2.1): strings and
/// numbers only, S12 writes the XML.
///
/// A 3MF base material has one `displaypropertiesid`, so a writer emits `translucent` when it
/// is present and `pbmetallic` otherwise; [`Appearance::to_3mf`] fills both so that a reader
/// that only understands one of them still gets the roughness.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreeMfDisplay {
    /// `displaycolor`: `#RRGGBBAA`, sRGB.
    pub displaycolor: String,
    /// `<pbmetallic metallicness roughness>`.
    pub pbmetallic: Option<(f32, f32)>,
    /// `<translucent attenuation refractiveindex roughness>`.
    pub translucent: Option<ThreeMfTranslucent>,
}

/// 3MF `translucent` display properties.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreeMfTranslucent {
    /// Attenuation coefficient per linear RGB channel, 1/mm (Beer–Lambert).
    pub attenuation: [f32; 3],
    /// Index of refraction per channel (3MF default `1 1 1`).
    pub refractive_index: [f32; 3],
    /// Surface roughness, 0..=1 (3MF default 0).
    pub roughness: f32,
}

impl Appearance {
    /// A dielectric, fully rough appearance (3MF defaults: metallic 0, roughness 1) with every
    /// MAT-02 extension at its default.
    pub fn new(id: AppearanceId, name: impl Into<String>, base_color: Srgba8) -> Appearance {
        Appearance {
            id,
            revision: 1,
            name: name.into(),
            base_color,
            metallic: 0.0,
            roughness: 1.0,
            emissive: [0.0; 3],
            transmission: 0.0,
            ior: DEFAULT_IOR,
            clearcoat: None,
            textures: None,
        }
    }

    /// True if any MAT-02 extension differs from its default.
    pub fn has_extensions(&self) -> bool {
        !is_black(&self.emissive)
            || self.transmission != 0.0
            || self.ior != DEFAULT_IOR
            || self.clearcoat.is_some()
            || self.textures.is_some()
    }

    /// Range checks (same rules as the loader). `property` of the error is the field path
    /// (`clearcoat.roughness`, `emissive.1`).
    pub fn validate(&self) -> Result<(), MaterialError> {
        let bad = |property: &str, reason: &str| MaterialError::Invalid {
            id: self.id.to_string(),
            property: property.to_owned(),
            reason: reason.to_owned(),
        };
        let unit = |v: f32, property: &str| {
            if (0.0..=1.0).contains(&v) {
                Ok(())
            } else {
                Err(bad(property, "must be within 0..=1"))
            }
        };
        if self.name.trim().is_empty() {
            return Err(bad("name", "must not be empty"));
        }
        if self.revision == 0 {
            return Err(bad("revision", "must be at least 1"));
        }
        unit(self.metallic, "metallic")?;
        unit(self.roughness, "roughness")?;
        for (i, e) in self.emissive.iter().enumerate() {
            if !(e.is_finite() && *e >= 0.0) {
                return Err(bad(&format!("emissive.{i}"), "must be finite and >= 0"));
            }
        }
        unit(self.transmission, "transmission")?;
        if !(1.0..=MAX_IOR).contains(&self.ior) {
            return Err(bad("ior", "must be within 1..=5"));
        }
        if let Some(c) = &self.clearcoat {
            unit(c.factor, "clearcoat.factor")?;
            unit(c.roughness, "clearcoat.roughness")?;
        }
        if let Some(t) = &self.textures {
            if !(t.scale_mm.is_finite() && t.scale_mm > 0.0) {
                return Err(bad("textures.scale_mm", "must be finite and > 0"));
            }
            for (key, v) in [
                ("textures.base_color", &t.base_color),
                ("textures.normal", &t.normal),
                ("textures.orm", &t.orm),
            ] {
                if v.as_deref().is_some_and(|p| p.trim().is_empty()) {
                    return Err(bad(key, "must not be empty"));
                }
            }
        }
        Ok(())
    }

    /// blake3 over the canonical JSON of the values (not `id` or `revision`). MAT-02 fields
    /// at their defaults are left out, so MAT-01 appearances keep their hash.
    pub fn content_hash(&self) -> [u8; 32] {
        #[derive(serde::Serialize)]
        struct View<'a> {
            name: &'a str,
            base_color: Srgba8,
            metallic: f32,
            roughness: f32,
            #[serde(skip_serializing_if = "is_black")]
            emissive: [f32; 3],
            #[serde(skip_serializing_if = "is_zero")]
            transmission: f32,
            #[serde(skip_serializing_if = "is_default_ior")]
            ior: f32,
            #[serde(skip_serializing_if = "Option::is_none")]
            clearcoat: Option<Clearcoat>,
            #[serde(skip_serializing_if = "Option::is_none")]
            textures: Option<&'a TextureSet>,
        }
        crate::material::hash_json(&View {
            name: &self.name,
            base_color: self.base_color,
            metallic: self.metallic,
            roughness: self.roughness,
            emissive: self.emissive,
            transmission: self.transmission,
            ior: self.ior,
            clearcoat: self.clearcoat,
            textures: self.textures.as_ref(),
        })
    }

    /// The 3MF display values (S12 writes them as `<base displaycolor>` plus a
    /// `pbmetallicdisplayproperties` or `translucentdisplayproperties` group):
    /// - `displaycolor` = `base_color` exactly;
    /// - `pbmetallic` = (metallic, roughness), always;
    /// - `translucent` only when `transmission > 0`: per linear channel the transmitted
    ///   fraction `T = transmission × base` at [`TRANSLUCENT_REFERENCE_MM`] gives the
    ///   attenuation `−ln T / reference`; refractive index = `ior` on all channels; roughness =
    ///   `roughness`.
    ///
    /// Emissive, clear coat and textures have no 3MF carrier and are not exported.
    pub fn to_3mf(&self) -> ThreeMfDisplay {
        let translucent = (self.transmission > 0.0).then(|| {
            let lin = self.base_color.to_linear_f32();
            let att = |c: f32| {
                let t = (self.transmission * c).clamp(MIN_TRANSMITTANCE, 1.0);
                // `+ 0.0` turns −0 (from ln 1) into 0.
                -f64::from(t).ln() as f32 / TRANSLUCENT_REFERENCE_MM + 0.0
            };
            ThreeMfTranslucent {
                attenuation: [att(lin[0]), att(lin[1]), att(lin[2])],
                refractive_index: [self.ior; 3],
                roughness: self.roughness,
            }
        });
        ThreeMfDisplay {
            displaycolor: self.base_color.to_hex(),
            pbmetallic: Some((self.metallic, self.roughness)),
            translucent,
        }
    }

    /// An appearance from 3MF display values (the inverse of [`to_3mf`](Appearance::to_3mf)).
    /// `displaycolor` is `#RRGGBB` or `#RRGGBBAA` (an unreadable colour gives mid grey);
    /// without `pbmetallic` the 3MF defaults apply (metallic 0, roughness 1, or the
    /// translucent roughness). Out-of-range values are clamped, so the result always
    /// validates (given a valid `name`).
    pub fn from_3mf(id: AppearanceId, name: &str, d: &ThreeMfDisplay) -> Appearance {
        let color = Srgba8::from_hex(d.displaycolor.trim()).unwrap_or(Srgba8([128, 128, 128, 255]));
        let mut a = Appearance::new(id, name, color);
        let unit = |v: f32| {
            if v.is_finite() {
                v.clamp(0.0, 1.0)
            } else {
                0.0
            }
        };
        if let Some(t) = &d.translucent {
            a.roughness = unit(t.roughness);
            let lin = color.to_linear_f32();
            // The channel with the most base colour carries the transmission best.
            let c = (0..3)
                .max_by(|&i, &j| lin[i].total_cmp(&lin[j]))
                .unwrap_or(0);
            let att = t.attenuation[c];
            let tr = if att.is_finite() && att >= 0.0 {
                (-(f64::from(att) * f64::from(TRANSLUCENT_REFERENCE_MM))).exp() as f32
            } else {
                0.0
            };
            a.transmission = if lin[c] > 0.0 {
                unit(tr / lin[c])
            } else {
                unit(tr)
            };
            let n = t.refractive_index;
            let ior = (n[0] + n[1] + n[2]) / 3.0;
            // 3MF's default index is 1 (no refraction info); keep the appearance default then.
            a.ior = if ior.is_finite() && ior > 1.0 {
                ior.min(MAX_IOR)
            } else {
                DEFAULT_IOR
            };
        }
        if let Some((m, r)) = d.pbmetallic {
            a.metallic = unit(m);
            a.roughness = unit(r);
        }
        a
    }
}
