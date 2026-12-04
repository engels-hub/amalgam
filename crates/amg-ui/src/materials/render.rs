//! Appearance → renderer adapter (S17 MAT-02, S10 §Interfaces "plain linear floats"):
//! `amg-render` has no dependency on `amg-materials`, so the conversion lives here.
//!
//! - [`render_appearance`] turns an S17 [`Appearance`] into [`RenderAppearance`]: every
//!   parameter as linear-light `f32` (sRGB decoded with the IEC 61966-2-1 curve, alpha linear),
//!   ready for the RND-10 material system (emissive, transmission, IOR, clear coat).
//! - [`RenderAppearance::to_material`] folds it into the RND-02 [`amg_render::Material`] the
//!   viewport draws today (base colour, metallic, roughness, opacity). The extensions are
//!   approximated, deterministically, so a glass or an LED appearance reads as such:
//!   - transmission lowers the opacity (drawn by the transparency pass): `alpha × (1 −
//!     `[`TRANSMISSION_OPACITY_DROP`]` × transmission)`;
//!   - emission is added to the base colour (clamped to 1);
//!   - a clear coat pulls the roughness towards the coat's roughness by half its factor (one
//!     specular lobe stands in for two).

use amg_materials::Appearance;

/// Share of the opacity a fully transmissive appearance loses in the RND-02 preview: clear
/// glass is drawn at 25 % opacity, so it stays visible but see-through.
pub const TRANSMISSION_OPACITY_DROP: f32 = 0.75;

/// An appearance as plain linear floats (what RND-10 consumes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderAppearance {
    /// Linear RGB; alpha = coverage (straight).
    pub base_color: [f32; 4],
    /// 0..=1.
    pub metallic: f32,
    /// Perceptual roughness, 0..=1.
    pub roughness: f32,
    /// Emitted radiance, linear RGB.
    pub emissive: [f32; 3],
    /// `KHR_materials_transmission` factor, 0..=1.
    pub transmission: f32,
    /// Index of refraction.
    pub ior: f32,
    /// Clear-coat strength, 0..=1 (0 = none).
    pub clearcoat: f32,
    /// Clear-coat roughness, 0..=1.
    pub clearcoat_roughness: f32,
}

/// The linear-float form of `a`.
pub fn render_appearance(a: &Appearance) -> RenderAppearance {
    let (clearcoat, clearcoat_roughness) =
        a.clearcoat.map_or((0.0, 0.0), |c| (c.factor, c.roughness));
    RenderAppearance {
        base_color: a.base_color.to_linear_f32(),
        metallic: a.metallic,
        roughness: a.roughness,
        emissive: a.emissive,
        transmission: a.transmission,
        ior: a.ior,
        clearcoat,
        clearcoat_roughness,
    }
}

impl RenderAppearance {
    /// Opacity of the RND-02 preview (alpha lowered by transmission).
    pub fn preview_opacity(&self) -> f32 {
        let t = self.transmission.clamp(0.0, 1.0);
        self.base_color[3] * (1.0 - TRANSMISSION_OPACITY_DROP * t)
    }

    /// The RND-02 material of the viewport (see the module docs for the approximations).
    pub fn to_material(&self) -> amg_render::Material {
        let [r, g, b, _] = self.base_color;
        let [er, eg, eb] = self.emissive;
        let roughness = if self.clearcoat > 0.0 {
            let w = 0.5 * self.clearcoat.clamp(0.0, 1.0);
            self.roughness + (self.clearcoat_roughness - self.roughness) * w
        } else {
            self.roughness
        };
        amg_render::Material {
            base_color: [
                (r + er).min(1.0),
                (g + eg).min(1.0),
                (b + eb).min(1.0),
                self.preview_opacity(),
            ],
            metallic: self.metallic,
            roughness,
            cap_color: None,
        }
    }
}

/// The RND-02 material of `a` (shorthand for `render_appearance(a).to_material()`).
pub fn render_material(a: &Appearance) -> amg_render::Material {
    render_appearance(a).to_material()
}

/// A panel swatch of `a`: its sRGB base colour with the preview opacity, so clear and
/// translucent appearances look see-through in the material browser too.
pub fn swatch_color(a: &Appearance) -> egui::Color32 {
    let [r, g, b, _] = a.base_color.0;
    let alpha = (render_appearance(a).preview_opacity().clamp(0.0, 1.0) * 255.0).round() as u8;
    egui::Color32::from_rgba_unmultiplied(r, g, b, alpha)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

    use amg_materials::{AppearanceId, Clearcoat, Srgba8};

    use super::*;

    /// IEC 61966-2-1 decoding written out independently of `amg-materials`.
    fn lin(v: u8) -> f64 {
        let c = f64::from(v) / 255.0;
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    }

    fn close(a: f32, b: f64, what: &str) {
        assert!(
            (f64::from(a) - b).abs() <= 1e-6,
            "{what}: {a} vs expected {b}"
        );
    }

    /// The fixture of MAT-02 Done-when (e): a tinted, translucent, clear-coated, emissive
    /// appearance.
    fn fixture() -> Appearance {
        let mut a = Appearance::new(
            AppearanceId::parse("doc/fixture").unwrap(),
            "Fixture",
            Srgba8([0x33, 0x99, 0xCC, 0xCC]),
        );
        a.metallic = 0.25;
        a.roughness = 0.6;
        a.emissive = [0.05, 0.0, 0.5];
        a.transmission = 0.4;
        a.ior = 1.49;
        a.clearcoat = Some(Clearcoat {
            factor: 0.8,
            roughness: 0.1,
        });
        a
    }

    #[test]
    fn e_adapter_output_matches_expected_linear_floats() {
        let a = fixture();
        let r = render_appearance(&a);
        // 0x33 = 51 → 0.0331048, 0x99 = 153 → 0.3185468, 0xCC = 204 → 0.6038273 (linear).
        let expect_rgb = [lin(0x33), lin(0x99), lin(0xCC)];
        close(r.base_color[0], 0.033_104_766, "r (hand value)");
        close(r.base_color[1], 0.318_546_778, "g (hand value)");
        close(r.base_color[2], 0.603_827_339, "b (hand value)");
        for (got, want) in r.base_color.iter().zip(expect_rgb) {
            close(*got, want, "rgb");
        }
        close(r.base_color[3], 0.8, "alpha (linear)");
        close(r.metallic, 0.25, "metallic");
        close(r.roughness, 0.6, "roughness");
        close(r.emissive[2], 0.5, "emissive");
        close(r.transmission, 0.4, "transmission");
        close(r.ior, 1.49, "ior");
        close(r.clearcoat, 0.8, "clearcoat");
        close(r.clearcoat_roughness, 0.1, "clearcoat roughness");

        // The RND-02 material: emission added, opacity from transmission, coat roughness.
        let m = r.to_material();
        close(m.base_color[0], lin(0x33) + 0.05, "r + emissive");
        close(m.base_color[1], lin(0x99), "g");
        close(
            m.base_color[2],
            (lin(0xCC) + 0.5).min(1.0),
            "b + emissive, clamped",
        );
        close(m.base_color[3], 0.8 * (1.0 - 0.75 * 0.4), "opacity");
        close(m.metallic, 0.25, "metallic");
        close(m.roughness, 0.6 + (0.1 - 0.6) * 0.4, "roughness with coat");
        assert_eq!(m.cap_color, None);
    }

    #[test]
    fn a_plain_appearance_maps_one_to_one() {
        let mut a = Appearance::new(
            AppearanceId::parse("doc/steel").unwrap(),
            "Steel",
            Srgba8([0x8F, 0x93, 0x99, 0xFF]),
        );
        a.metallic = 1.0;
        a.roughness = 0.45;
        let m = render_material(&a);
        let lin_c = a.base_color.to_linear_f32();
        assert_eq!(m.base_color, lin_c);
        assert_eq!((m.metallic, m.roughness), (1.0, 0.45));
        assert_eq!(swatch_color(&a), egui::Color32::from_rgb(0x8F, 0x93, 0x99));
    }

    #[test]
    fn every_builtin_appearance_converts_to_a_valid_material() {
        for a in amg_materials::builtin().appearances() {
            let m = render_material(a);
            for v in m.base_color {
                assert!((0.0..=1.0).contains(&v), "{}: {v}", a.id);
            }
            assert!((0.0..=1.0).contains(&m.roughness));
            if a.transmission > 0.0 {
                assert!(m.base_color[3] < 1.0, "{} is see-through", a.id);
                assert!(swatch_color(a).a() < 255);
            }
        }
    }
}
