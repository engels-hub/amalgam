//! [`ChoiceField`], [`toggle`], [`IntField`] and [`flip`] (spec §9).

use super::NumberField;

/// A choice between a few values: a dropdown, or a row of (icon) buttons.
#[derive(Debug)]
#[must_use = "call `show`"]
pub struct ChoiceField<'a, T> {
    label: &'a str,
    value: &'a mut T,
    options: &'a [(T, &'a str)],
    buttons: bool,
    /// Per-option icons for the button row (additive, S04 SOL-12); `None` entries show text only.
    icons: &'a [Option<crate::module::IconId>],
}

/// Most buttons in one row of a [`ChoiceField::buttons`] row; longer rows wrap into balanced
/// rows (a gallery).
pub const MAX_ROW_BUTTONS: usize = 4;

impl<'a, T: Clone + PartialEq> ChoiceField<'a, T> {
    /// A dropdown labelled `label` over `options` (value, text).
    pub fn new(label: &'a str, value: &'a mut T, options: &'a [(T, &'a str)]) -> Self {
        ChoiceField {
            label,
            value,
            options,
            buttons: false,
            icons: &[],
        }
    }

    /// Icons for the options of a button row, in option order (the label stays the button's
    /// text and accessible name; an icon that cannot be drawn leaves the text alone).
    pub fn icons(mut self, icons: &'a [Option<crate::module::IconId>]) -> Self {
        self.icons = icons;
        self
    }

    /// Show the options as a row of buttons (icon text such as `⬆`) instead of a dropdown.
    pub fn buttons(mut self) -> Self {
        self.buttons = true;
        self
    }

    /// Draws the field; `changed()` when the value changed.
    pub fn show(self, ui: &mut egui::Ui) -> egui::Response {
        let ChoiceField {
            label,
            value,
            options,
            buttons,
            icons,
        } = self;
        ui.horizontal(|ui| {
            let label_id = ui.label(label).id;
            if buttons {
                let mut changed = None::<egui::Response>;
                let mut row: Option<egui::Response> = None;
                let mut button = |ui: &mut egui::Ui, i: usize| {
                    let (v, text) = &options[i];
                    let image =
                        icons.get(i).copied().flatten().and_then(|id| {
                            crate::icons::image(ui, id, crate::icons::SIZE_PT, true)
                        });
                    let r = match image {
                        Some(img) => {
                            ui.add(egui::Button::image_and_text(img, *text).selected(*value == *v))
                        }
                        None => ui.selectable_label(*value == *v, *text),
                    };
                    if r.clicked() && *value != *v {
                        *value = v.clone();
                        let mut r = r.clone();
                        r.mark_changed();
                        changed = Some(r);
                    }
                    row = Some(match row.take() {
                        Some(acc) => acc.union(r),
                        None => r,
                    });
                };
                if options.len() <= MAX_ROW_BUTTONS {
                    for i in 0..options.len() {
                        button(ui, i);
                    }
                } else {
                    // A gallery (IMP-15 lattice cells): balanced rows of at most
                    // `MAX_ROW_BUTTONS`, so a long row does not widen the dialog.
                    let rows = options.len().div_ceil(MAX_ROW_BUTTONS);
                    let per_row = options.len().div_ceil(rows);
                    ui.vertical(|ui| {
                        for start in (0..options.len()).step_by(per_row) {
                            ui.horizontal(|ui| {
                                for i in start..(start + per_row).min(options.len()) {
                                    button(ui, i);
                                }
                            });
                        }
                    });
                }
                let row = changed.or(row).unwrap_or_else(|| ui.label(""));
                row.labelled_by(label_id)
            } else {
                let current = options
                    .iter()
                    .find(|(v, _)| *v == *value)
                    .map_or("", |(_, t)| *t);
                let mut changed = false;
                let inner = egui::ComboBox::from_id_salt(("amg_choice", label))
                    .selected_text(current)
                    .show_ui(ui, |ui| {
                        for (v, text) in options {
                            if ui.selectable_label(*value == *v, *text).clicked() && *value != *v {
                                *value = v.clone();
                                changed = true;
                            }
                        }
                    });
                let mut r = inner.response.labelled_by(label_id);
                if changed {
                    r.mark_changed();
                }
                r
            }
        })
        .inner
    }
}

/// A labelled check box.
pub fn toggle(ui: &mut egui::Ui, label: &str, value: &mut bool) -> egui::Response {
    ui.checkbox(value, label)
}

/// An integer field with optional bounds (drag or type).
#[derive(Debug)]
#[must_use = "call `show`"]
pub struct IntField<'a> {
    label: &'a str,
    value: &'a mut i64,
    min: i64,
    max: i64,
}

impl<'a> IntField<'a> {
    /// An unbounded integer field labelled `label`.
    pub fn new(label: &'a str, value: &'a mut i64) -> Self {
        IntField {
            label,
            value,
            min: i64::MIN,
            max: i64::MAX,
        }
    }

    /// Clamp to `min ..= max`.
    pub fn range(mut self, min: i64, max: i64) -> Self {
        self.min = min;
        self.max = max.max(min);
        self
    }

    /// Draws the field.
    pub fn show(self, ui: &mut egui::Ui) -> egui::Response {
        let IntField {
            label,
            value,
            min,
            max,
        } = self;
        ui.horizontal(|ui| {
            let label_id = ui.label(label).id;
            let r = NumberField::new(value).range(min..=max).show(ui);
            r.labelled_by(label_id)
        })
        .inner
    }
}

/// A direction flip button (`⇄ label`), shown pressed while `flipped`.
pub fn flip(ui: &mut egui::Ui, label: &str, flipped: &mut bool) -> egui::Response {
    let mut r = ui
        .add(egui::Button::new(format!("⇄ {label}")).selected(*flipped))
        .on_hover_text("Flip the direction");
    r.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Button, true, *flipped, label));
    if r.clicked() {
        *flipped = !*flipped;
        r.mark_changed();
    }
    r
}
