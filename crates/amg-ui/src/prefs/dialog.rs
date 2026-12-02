//! The Preferences dialog (UI-11), laid out like Fusion's: a page list on the left (General,
//! Navigation, Shortcuts, Graphics, then the module pages), the page on the right, and
//! Restore Defaults / Apply / OK / Cancel along the bottom.
//!
//! The dialog edits a working copy of the preferences. Apply and OK apply it to the app and
//! write `prefs.toml`; Cancel (or Esc) drops it. Restore Defaults resets the shown page only.
//! The dialog is an `egui::Modal`: the shell behind it takes no input, and the app's shortcuts
//! and tool keys are off, so a key pressed for the shortcut editor never runs a command.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use amg_core::units::{LengthUnit, Unit};

use super::shortcuts::ShortcutEditor;
use super::{
    GeneralPrefs, GpuBackendPref, GraphicsPrefs, NavDrag, NavPrefs, Prefs, PrefsApplyCx,
    PrefsError, PrefsPageDef,
};
use crate::app::AmalgamApp;
use crate::nav::{NavAction, NavButton, NavMods, NavPreset};
use crate::notify::Notification;
use crate::scene::DisplayQuality;
use crate::theme::Theme;
use crate::widgets::NumberField;

/// Window title (and its accessible label).
pub const PREFS_TITLE: &str = "Preferences";

/// Size of the dialog's page area, points (fits 1280 × 720 with the shell around it).
const PAGE_SIZE: egui::Vec2 = egui::vec2(560.0, 400.0);
/// Width of the page list.
const LIST_WIDTH: f32 = 150.0;
/// Width of the dialog's content: the list, a separator, the page.
const DIALOG_WIDTH: f32 = LIST_WIDTH + PAGE_SIZE.x + 16.0;
/// Height of the Restore Defaults / Apply / OK / Cancel row.
const BUTTON_ROW_HEIGHT: f32 = 28.0;

/// A page of the dialog.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PrefsPage {
    /// Theme, units, preview delay, autosave.
    General,
    /// Navigation preset and options.
    Navigation,
    /// The shortcut editor.
    Shortcuts,
    /// Display quality, backend, MSAA.
    Graphics,
    /// A module page by id.
    Module(&'static str),
}

impl PrefsPage {
    /// The framework pages, in list order.
    pub const FRAMEWORK: [PrefsPage; 4] = [
        PrefsPage::General,
        PrefsPage::Navigation,
        PrefsPage::Shortcuts,
        PrefsPage::Graphics,
    ];

    fn title(self, modules: &[PrefsPageDef]) -> &'static str {
        match self {
            PrefsPage::General => "General",
            PrefsPage::Navigation => "Navigation",
            PrefsPage::Shortcuts => "Shortcuts",
            PrefsPage::Graphics => "Graphics",
            PrefsPage::Module(id) => modules.iter().find(|p| p.id == id).map_or(id, |p| p.title),
        }
    }
}

/// The open dialog: the working copy and the page state.
#[derive(Debug)]
pub struct PrefsDialog {
    page: PrefsPage,
    draft: Prefs,
    /// Module pages' working tables (defaults filled in), by page id.
    modules: BTreeMap<&'static str, toml::Table>,
    pub(crate) shortcuts: ShortcutEditor,
}

/// What a frame of the dialog asked for.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Action {
    Apply,
    Ok,
    Cancel,
}

impl PrefsDialog {
    /// A dialog over a copy of `prefs`, on the General page.
    pub fn new(prefs: &Prefs, pages: &[PrefsPageDef]) -> PrefsDialog {
        PrefsDialog {
            page: PrefsPage::General,
            draft: prefs.clone(),
            modules: pages
                .iter()
                .map(|p| (p.id, prefs.module_effective(p)))
                .collect(),
            shortcuts: ShortcutEditor::default(),
        }
    }

    /// The page shown.
    pub fn page(&self) -> PrefsPage {
        self.page
    }

    /// Shows another page.
    pub fn set_page(&mut self, page: PrefsPage) {
        self.page = page;
    }

    /// The working copy (what Apply would apply), module tables included.
    pub fn draft(&self) -> Prefs {
        let mut p = self.draft.clone();
        for (id, t) in &self.modules {
            *p.module_mut(id) = t.clone();
        }
        p
    }

    /// The working copy, mutable (module tables are edited through [`Self::module_mut`]).
    pub fn draft_mut(&mut self) -> &mut Prefs {
        &mut self.draft
    }

    /// A module page's working table.
    pub fn module_mut(&mut self, id: &str) -> Option<&mut toml::Table> {
        self.modules.get_mut(id)
    }

    /// Sets the Shortcuts page's command filter (what typing into it does).
    pub fn set_shortcut_filter(&mut self, filter: &str) {
        self.shortcuts.set_filter(filter);
    }

    /// The command whose new shortcut is being captured.
    pub fn capturing(&self) -> Option<crate::command::CmdId> {
        self.shortcuts.capturing()
    }

    /// The conflict waiting for confirmation: (command, new shortcut text, current owner).
    pub fn pending_conflict(
        &self,
    ) -> Option<(crate::command::CmdId, String, crate::command::CmdId)> {
        self.shortcuts.pending()
    }

    /// Resets the shown page to its defaults (unknown keys of a module table stay).
    fn restore_defaults(&mut self, pages: &[PrefsPageDef]) {
        match self.page {
            PrefsPage::General => self.draft.general = GeneralPrefs::default(),
            PrefsPage::Navigation => self.draft.navigation = NavPrefs::default(),
            PrefsPage::Graphics => self.draft.graphics = GraphicsPrefs::default(),
            PrefsPage::Shortcuts => {
                self.draft.shortcuts.clear();
                self.shortcuts.cancel();
            }
            PrefsPage::Module(id) => {
                if let (Some(def), Some(t)) =
                    (pages.iter().find(|p| p.id == id), self.modules.get_mut(id))
                {
                    t.extend((def.defaults)());
                }
            }
        }
    }
}

// ---- the app side ------------------------------------------------------------------------------

impl AmalgamApp {
    /// The applied preferences (UI-11).
    pub fn prefs(&self) -> &Prefs {
        &self.prefs
    }

    /// Where Apply / OK write `prefs.toml` (`None`, the default: nowhere).
    pub fn set_prefs_path(&mut self, path: Option<PathBuf>) {
        self.prefs_path = path;
    }

    /// The `prefs.toml` path, if the preferences are persisted.
    pub fn prefs_path(&self) -> Option<&Path> {
        self.prefs_path.as_deref()
    }

    /// Applies preferences to the running app: theme, navigation of every document, preview
    /// delay, shortcuts, display quality, autosave interval of new documents and every module
    /// page's `apply`. Graphics backend and MSAA are read at start-up only; the default unit
    /// applies to new documents. Nothing is written; see [`Self::save_prefs`].
    pub fn set_prefs(&mut self, prefs: Prefs) {
        self.prefs = prefs;
        self.set_theme(self.prefs.general.theme);
        let nav = self.prefs.navigation.bindings();
        let debounce = self.prefs.general.preview_debounce();
        for d in &mut self.docs {
            d.nav.set_bindings(nav.clone());
            d.tools.frame.preview.set_debounce(debounce);
        }
        self.rebuild_shortcuts();
        self.scene
            .change_quality(self.prefs.graphics.display_quality, &self.jobs);
        self.set_recovery_interval(self.prefs.general.autosave_interval());
        for page in self.registry.prefs_pages() {
            let Some(apply) = page.apply else {
                continue;
            };
            let table = self.prefs.module_effective(&page);
            let mut cx = PrefsApplyCx {
                scene: &mut self.scene,
                jobs: &self.jobs,
            };
            apply(&table, &mut cx);
        }
        if let Some(ctx) = &self.ctx {
            ctx.request_repaint();
        }
    }

    /// Writes the applied preferences to [`Self::prefs_path`] (nothing without a path). A
    /// few kB of TOML (about 4 ms measured, below the 100 ms busy threshold), so it runs on the UI
    /// thread.
    ///
    /// # Errors
    /// [`PrefsError`] when the file cannot be written.
    pub fn save_prefs(&self) -> Result<(), PrefsError> {
        match &self.prefs_path {
            Some(p) => self.prefs.save(p),
            None => Ok(()),
        }
    }

    /// Opens the Preferences dialog on a copy of the applied preferences (a no-op when it is
    /// open already).
    pub fn open_preferences(&mut self) {
        if self.prefs_dialog.is_none() {
            let pages = self.registry.prefs_pages();
            self.prefs_dialog = Some(PrefsDialog::new(&self.prefs, &pages));
        }
        if let Some(ctx) = &self.ctx {
            ctx.request_repaint();
        }
    }

    /// The open Preferences dialog.
    pub fn preferences(&self) -> Option<&PrefsDialog> {
        self.prefs_dialog.as_ref()
    }

    /// The open Preferences dialog, mutable (tests).
    pub fn preferences_mut(&mut self) -> Option<&mut PrefsDialog> {
        self.prefs_dialog.as_mut()
    }

    /// Applies and saves a working copy; a write error becomes a toast.
    fn apply_prefs_from_dialog(&mut self, prefs: Prefs) {
        self.set_prefs(prefs);
        if let Err(e) = self.save_prefs() {
            tracing::warn!("{e}");
            self.notify(Notification::error(
                "Preferences not saved",
                format!("They apply until Amalgam closes. {e}"),
            ));
        }
    }

    /// Draws the dialog if it is open and carries out Apply / OK / Cancel.
    pub(crate) fn draw_preferences(&mut self, ctx: &egui::Context) {
        let Some(mut dlg) = self.prefs_dialog.take() else {
            return;
        };
        let pages = self.registry.prefs_pages();
        let action = show(ctx, &mut dlg, &pages, self);
        match action {
            Some(Action::Cancel) => {}
            Some(Action::Ok) => self.apply_prefs_from_dialog(dlg.draft()),
            Some(Action::Apply) => {
                self.apply_prefs_from_dialog(dlg.draft());
                self.prefs_dialog = Some(dlg);
            }
            None => self.prefs_dialog = Some(dlg),
        }
        if action.is_some() {
            ctx.request_repaint();
        }
    }
}

// ---- drawing ---------------------------------------------------------------------------------

fn show(
    ctx: &egui::Context,
    dlg: &mut PrefsDialog,
    pages: &[PrefsPageDef],
    app: &AmalgamApp,
) -> Option<Action> {
    let mut action = None;
    // A modal over the whole shell, like Fusion's: the rest of the app waits until it closes.
    egui::Modal::new(egui::Id::new("amg_prefs_dialog")).show(ctx, |ui| {
        // A fixed size: an auto-sized modal with a right-to-left row would grow every frame.
        ui.set_width(DIALOG_WIDTH);
        ui.heading(PREFS_TITLE);
        ui.separator();
        let body = egui::vec2(DIALOG_WIDTH, PAGE_SIZE.y);
        ui.allocate_ui_with_layout(body, egui::Layout::left_to_right(egui::Align::Min), |ui| {
            ui.set_min_size(body);
            page_list(ui, dlg, pages);
            ui.separator();
            ui.vertical(|ui| {
                ui.set_min_size(PAGE_SIZE);
                ui.set_max_width(PAGE_SIZE.x);
                ui.heading(dlg.page.title(pages));
                ui.add_space(4.0);
                if dlg.page == PrefsPage::Shortcuts {
                    dlg.shortcuts.ui(
                        ui,
                        &app.registry,
                        &app.file_shortcuts,
                        &mut dlg.draft.shortcuts,
                        PAGE_SIZE.y - 90.0,
                    );
                } else {
                    egui::ScrollArea::vertical()
                        .id_salt("amg_prefs_page")
                        .max_height(PAGE_SIZE.y - 40.0)
                        .auto_shrink([false, false])
                        .show(ui, |ui| page_ui(ui, dlg, pages, &app.prefs));
                }
            });
        });
        ui.separator();
        ui.horizontal(|ui| {
            if ui
                .button("Restore Defaults")
                .on_hover_text("Reset this page to its default values")
                .clicked()
            {
                dlg.restore_defaults(pages);
            }
            let size = egui::vec2(ui.available_width(), BUTTON_ROW_HEIGHT);
            ui.allocate_ui_with_layout(
                size,
                egui::Layout::right_to_left(egui::Align::Center),
                |ui| {
                    if ui.button("Cancel").clicked() {
                        action = Some(Action::Cancel);
                    }
                    if ui.button("OK").clicked() {
                        action = Some(Action::Ok);
                    }
                    if ui
                        .button("Apply")
                        .on_hover_text("Apply and save without closing")
                        .clicked()
                    {
                        action = Some(Action::Apply);
                    }
                },
            );
        });
    });
    // Esc closes, unless the shortcut editor is capturing a key or asking about a conflict
    // (it takes Esc itself).
    if action.is_none()
        && !dlg.shortcuts.is_busy()
        && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
    {
        action = Some(Action::Cancel);
    }
    action
}

fn page_list(ui: &mut egui::Ui, dlg: &mut PrefsDialog, pages: &[PrefsPageDef]) {
    ui.vertical(|ui| {
        ui.set_width(LIST_WIDTH);
        let all = PrefsPage::FRAMEWORK
            .into_iter()
            .chain(pages.iter().map(|p| PrefsPage::Module(p.id)));
        for (i, page) in all.enumerate() {
            if i == PrefsPage::FRAMEWORK.len() {
                ui.separator();
            }
            let r = ui.add_sized(
                [LIST_WIDTH, 24.0],
                egui::Button::selectable(dlg.page == page, page.title(pages)),
            );
            if r.clicked() {
                dlg.page = page;
            }
        }
    });
}

fn page_ui(ui: &mut egui::Ui, dlg: &mut PrefsDialog, pages: &[PrefsPageDef], applied: &Prefs) {
    match dlg.page {
        PrefsPage::General => general_ui(ui, &mut dlg.draft.general),
        PrefsPage::Navigation => navigation_ui(ui, &mut dlg.draft.navigation),
        PrefsPage::Graphics => graphics_ui(ui, &mut dlg.draft.graphics, &applied.graphics),
        PrefsPage::Shortcuts => {}
        PrefsPage::Module(id) => {
            if let (Some(def), Some(t)) =
                (pages.iter().find(|p| p.id == id), dlg.modules.get_mut(id))
            {
                (def.ui)(ui, t);
            }
        }
    }
}

/// A labelled row in a two-column grid.
fn row(ui: &mut egui::Ui, label: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.label(label);
    add(ui);
    ui.end_row();
}

fn combo<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    id: &str,
    value: &mut T,
    choices: &[T],
    label: impl Fn(T) -> String,
) {
    egui::ComboBox::from_id_salt(id)
        .width(200.0)
        .selected_text(label(*value))
        .show_ui(ui, |ui| {
            for &c in choices {
                ui.selectable_value(value, c, label(c));
            }
        });
}

fn general_ui(ui: &mut egui::Ui, g: &mut GeneralPrefs) {
    egui::Grid::new("amg_prefs_general")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            row(ui, "Theme", |ui| {
                combo(ui, "prefs.theme", &mut g.theme, &Theme::ALL, |t| {
                    t.label().to_owned()
                });
            });
            row(ui, "Units of new designs", |ui| {
                combo(
                    ui,
                    "prefs.units",
                    &mut g.default_length_unit,
                    &LengthUnit::ALL,
                    unit_label,
                );
            });
            row(ui, "Preview delay", |ui| {
                NumberField::new(&mut g.preview_debounce_ms)
                    .range(0..=2000)
                    .suffix(" ms")
                    .show(ui)
                    .on_hover_text("Time after a dialog edit before its preview is computed");
            });
            row(ui, "Recovery snapshot every", |ui| {
                NumberField::new(&mut g.autosave_s)
                    .range(10..=3600)
                    .suffix(" s")
                    .show(ui)
                    .on_hover_text(
                        "How often unsaved changes are snapshotted for crash recovery (documents \
                     opened from now on)",
                    );
            });
        });
}

fn unit_label(u: LengthUnit) -> String {
    let name = match u {
        LengthUnit::Micrometre => "Micrometre",
        LengthUnit::Millimetre => "Millimetre",
        LengthUnit::Centimetre => "Centimetre",
        LengthUnit::Metre => "Metre",
        LengthUnit::Inch => "Inch",
        LengthUnit::Foot => "Foot",
    };
    format!("{name} ({})", Unit::from(u).symbol())
}

/// Label of a navigation preset.
pub fn preset_label(p: NavPreset) -> &'static str {
    match p {
        NavPreset::Fusion => "Fusion",
        NavPreset::SolidWorks => "SolidWorks",
        NavPreset::Blender => "Blender",
        NavPreset::Custom => "Custom",
    }
}

fn button_label(b: NavButton) -> &'static str {
    match b {
        NavButton::Primary => "Left",
        NavButton::Secondary => "Right",
        NavButton::Middle => "Middle",
    }
}

fn action_label(a: NavAction) -> &'static str {
    match a {
        NavAction::Orbit => "Orbit",
        NavAction::Pan => "Pan",
        NavAction::Zoom => "Zoom",
    }
}

fn drag_text(d: NavDrag) -> String {
    let mut s = String::new();
    if d.mods.ctrl {
        s.push_str("Ctrl+");
    }
    if d.mods.alt {
        s.push_str("Alt+");
    }
    if d.mods.shift {
        s.push_str("Shift+");
    }
    s.push_str(button_label(d.button));
    s.push_str(" drag");
    s
}

const PRESETS: [NavPreset; 4] = [
    NavPreset::Fusion,
    NavPreset::SolidWorks,
    NavPreset::Blender,
    NavPreset::Custom,
];

fn navigation_ui(ui: &mut egui::Ui, n: &mut NavPrefs) {
    egui::Grid::new("amg_prefs_nav")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            row(ui, "Preset", |ui| {
                let before = n.preset;
                combo(ui, "prefs.nav_preset", &mut n.preset, &PRESETS, |p| {
                    preset_label(p).to_owned()
                });
                // Custom starts from the table that was shown.
                if n.preset == NavPreset::Custom
                    && before != NavPreset::Custom
                    && n.custom.is_empty()
                {
                    n.custom = NavPrefs {
                        preset: before,
                        ..n.clone()
                    }
                    .drags();
                }
            });
        });
    ui.add_space(6.0);
    if n.preset == NavPreset::Custom {
        custom_table(ui, &mut n.custom);
    } else {
        for a in [NavAction::Orbit, NavAction::Pan, NavAction::Zoom] {
            let drags: Vec<String> = n
                .drags()
                .into_iter()
                .filter(|d| d.action == a)
                .map(drag_text)
                .collect();
            let mut text = drags.join(", ");
            if a == NavAction::Zoom {
                if !text.is_empty() {
                    text.push_str(", ");
                }
                text.push_str("wheel");
            }
            ui.label(format!("{}: {text}", action_label(a)));
        }
    }
    ui.add_space(6.0);
    ui.checkbox(
        &mut n.orbit_about_cursor,
        "Orbit about the point under the cursor",
    );
    ui.checkbox(&mut n.zoom_to_cursor, "Zoom to the point under the cursor");
    ui.checkbox(
        &mut n.reverse_wheel_zoom,
        "Reverse zoom direction (wheel towards you zooms in)",
    );
}

fn custom_table(ui: &mut egui::Ui, rows: &mut Vec<NavDrag>) {
    let mut remove = None;
    egui::Grid::new("amg_prefs_nav_custom")
        .num_columns(6)
        .spacing([8.0, 6.0])
        .show(ui, |ui| {
            for h in ["Button", "Shift", "Ctrl", "Alt", "Does", ""] {
                ui.strong(h);
            }
            ui.end_row();
            for (i, d) in rows.iter_mut().enumerate() {
                egui::ComboBox::from_id_salt(("prefs.nav_button", i))
                    .width(90.0)
                    .selected_text(button_label(d.button))
                    .show_ui(ui, |ui| {
                        for b in [NavButton::Middle, NavButton::Primary, NavButton::Secondary] {
                            ui.selectable_value(&mut d.button, b, button_label(b));
                        }
                    });
                ui.checkbox(&mut d.mods.shift, "");
                ui.checkbox(&mut d.mods.ctrl, "");
                ui.checkbox(&mut d.mods.alt, "");
                egui::ComboBox::from_id_salt(("prefs.nav_action", i))
                    .width(80.0)
                    .selected_text(action_label(d.action))
                    .show_ui(ui, |ui| {
                        for a in [NavAction::Orbit, NavAction::Pan, NavAction::Zoom] {
                            ui.selectable_value(&mut d.action, a, action_label(a));
                        }
                    });
                if ui.button("Remove").clicked() {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
    if let Some(i) = remove {
        rows.remove(i);
    }
    if ui.button("Add binding").clicked() {
        rows.push(NavDrag {
            button: NavButton::Middle,
            mods: NavMods::NONE,
            action: NavAction::Orbit,
        });
    }
    // The first exact match wins; later duplicates do nothing.
    for (i, d) in rows.iter().enumerate() {
        if rows[..i]
            .iter()
            .any(|e| e.button == d.button && e.mods == d.mods)
        {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "{} is bound twice; only the first row is used.",
                    drag_text(*d)
                ),
            );
        }
    }
}

fn quality_label(q: DisplayQuality) -> String {
    match q {
        DisplayQuality::Preview => "Coarse (fast)",
        DisplayQuality::Normal => "Normal",
        DisplayQuality::Fine => "Fine (slow)",
    }
    .to_owned()
}

fn graphics_ui(ui: &mut egui::Ui, g: &mut GraphicsPrefs, applied: &GraphicsPrefs) {
    egui::Grid::new("amg_prefs_graphics")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            row(ui, "Display quality", |ui| {
                combo(
                    ui,
                    "prefs.quality",
                    &mut g.display_quality,
                    &[
                        DisplayQuality::Preview,
                        DisplayQuality::Normal,
                        DisplayQuality::Fine,
                    ],
                    quality_label,
                );
            });
        });
    ui.add_space(8.0);
    ui.strong("Applies after a restart");
    egui::Grid::new("amg_prefs_graphics_restart")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            row(ui, "Graphics backend", |ui| {
                combo(
                    ui,
                    "prefs.backend",
                    &mut g.backend,
                    &GpuBackendPref::ALL,
                    |b| b.label().to_owned(),
                );
            });
            row(ui, "Anti-aliasing", |ui| {
                let mut msaa = g.msaa_samples();
                combo(ui, "prefs.msaa", &mut msaa, &[1, 4], |m| {
                    if m == 1 {
                        "Off".into()
                    } else {
                        format!("{m}× MSAA")
                    }
                });
                g.msaa = msaa;
            });
        });
    if g.backend != applied.backend || g.msaa_samples() != applied.msaa_samples() {
        ui.label("Restart Amalgam to use the new graphics settings.");
    }
}
