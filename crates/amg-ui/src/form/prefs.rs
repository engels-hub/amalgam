//! The "Form" preferences page: what Finish Form leaves in the timeline (QUESTIONS #101).
//!
//! `prefs.toml`:
//!
//! ```toml
//! [form]
//! finish_output = "brep" # or "subd"
//! ```

use std::sync::atomic::{AtomicBool, Ordering};

use super::FinishOutput;
use crate::prefs::{PrefsApplyCx, PrefsPageDef, table_str};

/// The `finish_output` key of the `[form]` table.
pub const FINISH_OUTPUT: &str = "finish_output";

/// The page.
pub const PAGE: PrefsPageDef = PrefsPageDef {
    id: "form",
    title: "Form",
    order: 25,
    defaults,
    ui,
    apply: Some(apply),
};

const CHOICES: [(&str, &str); 2] = [
    ("brep", "Solid or surface body (B-rep)"),
    ("subd", "Form body (SubD)"),
];

/// Whether the preference in force is [`FinishOutput::Subd`]. Preferences are per process, and
/// a document layer has no access to them, so the page stores the value here when it is applied.
static SUBD: AtomicBool = AtomicBool::new(false);

/// The preference in force.
pub fn finish_output() -> FinishOutput {
    if SUBD.load(Ordering::Relaxed) {
        FinishOutput::Subd
    } else {
        FinishOutput::Brep
    }
}

fn defaults() -> toml::Table {
    let mut t = toml::Table::new();
    t.insert(FINISH_OUTPUT.into(), "brep".into());
    t
}

/// The output a table asks for (unknown text: the default).
pub fn output_of(t: &toml::Table) -> FinishOutput {
    match table_str(t, FINISH_OUTPUT) {
        Some("subd") => FinishOutput::Subd,
        _ => FinishOutput::Brep,
    }
}

fn ui(ui: &mut egui::Ui, t: &mut toml::Table) {
    let current = match output_of(t) {
        FinishOutput::Brep => 0,
        FinishOutput::Subd => 1,
    };
    let mut picked = None;
    ui.label("Finish Form creates");
    for (i, (key, label)) in CHOICES.iter().enumerate() {
        if ui.radio(i == current, *label).clicked() {
            picked = Some(*key);
        }
    }
    ui.label(
        "A Form body can be converted later with Solid > Modify > Convert Form. Forms that are \
         already converted keep their conversion.",
    );
    if let Some(k) = picked {
        t.insert(FINISH_OUTPUT.into(), k.into());
    }
}

fn apply(t: &toml::Table, _cx: &mut PrefsApplyCx<'_>) {
    SUBD.store(output_of(t) == FinishOutput::Subd, Ordering::Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_reads_back_and_unknown_text_is_the_default() {
        assert_eq!(output_of(&defaults()), FinishOutput::Brep);
        assert_eq!(output_of(&toml::Table::new()), FinishOutput::Brep);
        let mut t = defaults();
        t.insert(FINISH_OUTPUT.into(), "subd".into());
        assert_eq!(output_of(&t), FinishOutput::Subd);
        t.insert(FINISH_OUTPUT.into(), "nurbs".into());
        assert_eq!(output_of(&t), FinishOutput::Brep);
    }
}
