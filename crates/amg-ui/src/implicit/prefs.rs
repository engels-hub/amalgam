//! The "Implicit" preferences page (UI-11 module-page API): the display quality of implicit
//! bodies, which IMP-13 left fixed at the scene quality (Normal).
//!
//! `prefs.toml`:
//!
//! ```toml
//! [implicit]
//! display_quality = "graphics" # or "preview", "normal", "fine"
//! ```
//!
//! `"graphics"` follows the Graphics page. Applying sets the scene's quality override for
//! [`QUALITY_KEY`]; the bodies already shown are meshed again in jobs (latest-wins).

use crate::prefs::{PrefsApplyCx, PrefsPageDef, table_str};
use crate::scene::DisplayQuality;

/// The [`BodyTessellator::quality_key`](crate::scene::BodyTessellator::quality_key) of
/// implicit bodies.
pub const QUALITY_KEY: &str = "implicit";

/// The `display_quality` key of the `[implicit]` table.
pub const DISPLAY_QUALITY: &str = "display_quality";

/// The page.
pub const PAGE: PrefsPageDef = PrefsPageDef {
    id: "implicit",
    title: "Implicit",
    order: 30,
    defaults,
    ui,
    apply: Some(apply),
};

const CHOICES: [(&str, &str); 4] = [
    ("graphics", "Same as Graphics"),
    ("preview", "Coarse (fast)"),
    ("normal", "Normal"),
    ("fine", "Fine (slow)"),
];

fn defaults() -> toml::Table {
    let mut t = toml::Table::new();
    t.insert(DISPLAY_QUALITY.into(), "graphics".into());
    t
}

/// The quality a table asks for (`None`: follow the Graphics page; unknown text too).
pub fn quality_of(t: &toml::Table) -> Option<DisplayQuality> {
    match table_str(t, DISPLAY_QUALITY)? {
        "preview" => Some(DisplayQuality::Preview),
        "normal" => Some(DisplayQuality::Normal),
        "fine" => Some(DisplayQuality::Fine),
        _ => None,
    }
}

fn ui(ui: &mut egui::Ui, t: &mut toml::Table) {
    let current = table_str(t, DISPLAY_QUALITY)
        .unwrap_or("graphics")
        .to_owned();
    let label = CHOICES
        .iter()
        .find(|(k, _)| *k == current)
        .map_or("Same as Graphics", |(_, l)| *l);
    let mut picked = None;
    ui.horizontal(|ui| {
        ui.label("Display quality of implicit bodies");
        egui::ComboBox::from_id_salt("prefs.implicit.quality")
            .width(200.0)
            .selected_text(label)
            .show_ui(ui, |ui| {
                for (k, l) in CHOICES {
                    if ui.selectable_label(current == k, l).clicked() {
                        picked = Some(k);
                    }
                }
            });
    });
    ui.label("Finer meshes look smoother and take longer to build (in the background).");
    if let Some(k) = picked {
        t.insert(DISPLAY_QUALITY.into(), k.into());
    }
}

fn apply(t: &toml::Table, cx: &mut PrefsApplyCx<'_>) {
    cx.set_display_quality(QUALITY_KEY, quality_of(t));
}
