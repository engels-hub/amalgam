//! The Shortcuts page: every command with its binding, a filter, and Change / Clear / Reset
//! per row.
//!
//! "Change…" captures the next key press. A shortcut that another command already uses in the
//! same scope is not assigned: the page names the owner and asks. Until "Reassign" is
//! pressed both commands keep their old bindings; "Keep current" (or Esc) drops the new one.
//! Reassigning gives the shortcut to the new command and removes it from the old one (which
//! keeps its other bindings, if any).

use std::collections::BTreeMap;

use crate::command::CmdId;
use crate::registry::UiRegistry;
use crate::shortcut::{Shortcut, ShortcutMap, ShortcutOverrides, ShortcutScope};

/// A new shortcut that collides with another command's.
#[derive(Clone, Debug)]
struct Pending {
    cmd: CmdId,
    shortcut: Shortcut,
    owner: CmdId,
}

/// The editor's state (filter, capture, pending conflict).
#[derive(Clone, Debug, Default)]
pub(crate) struct ShortcutEditor {
    filter: String,
    capture: Option<CmdId>,
    pending: Option<Pending>,
}

/// Row height of the command list, points.
const ROW_HEIGHT: f32 = 28.0;

impl ShortcutEditor {
    pub(crate) fn capturing(&self) -> Option<CmdId> {
        self.capture
    }

    pub(crate) fn pending(&self) -> Option<(CmdId, String, CmdId)> {
        self.pending
            .as_ref()
            .map(|p| (p.cmd, p.shortcut.to_text(), p.owner))
    }

    /// Capturing a key or asking about a conflict (Esc belongs to the editor then).
    pub(crate) fn is_busy(&self) -> bool {
        self.capture.is_some() || self.pending.is_some()
    }

    pub(crate) fn set_filter(&mut self, filter: &str) {
        filter.clone_into(&mut self.filter);
    }

    pub(crate) fn cancel(&mut self) {
        self.capture = None;
        self.pending = None;
    }

    /// Draws the page over `draft` (the `[shortcuts]` table of the working copy) laid over
    /// `file` (`shortcuts.toml`).
    pub(crate) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        reg: &UiRegistry,
        file: &ShortcutOverrides,
        draft: &mut BTreeMap<String, String>,
        list_height: f32,
    ) {
        let overrides = file.overlaid(draft.iter().map(|(k, v)| (k.as_str(), v.as_str())));
        let map = ShortcutMap::build(reg, &overrides);
        self.capture_key(ui, reg, &map, draft);

        if let Some(p) = self.pending.clone() {
            let owner = label_of(reg, p.owner);
            let new = label_of(reg, p.cmd);
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "{} is already assigned to “{owner}”. Reassign it to “{new}”?",
                    p.shortcut.display()
                ),
            );
            ui.horizontal(|ui| {
                if ui.button("Reassign").clicked() {
                    self.reassign(&p, &map, draft);
                }
                if ui.button("Keep current").clicked()
                    || ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
                {
                    self.pending = None;
                }
            });
        } else if let Some(cmd) = self.capture {
            ui.label(format!(
                "Press the new shortcut for “{}” (Esc cancels).",
                label_of(reg, cmd)
            ));
        } else if !map.conflicts().is_empty() {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "{} shortcut conflict(s): the later binding is ignored.",
                    map.conflicts().len()
                ),
            )
            .on_hover_text(
                map.conflicts()
                    .iter()
                    .map(|c| {
                        format!(
                            "{}: {} keeps it, {} loses it",
                            c.shortcut, c.kept, c.ignored
                        )
                    })
                    .collect::<Vec<_>>()
                    .join("\n"),
            );
        } else {
            ui.label("Pick “Change…” and press the new key.");
        }

        ui.add(
            egui::TextEdit::singleline(&mut self.filter)
                .hint_text("Filter commands")
                .desired_width(260.0),
        );
        let needle = self.filter.to_lowercase();
        let mut rows: Vec<(CmdId, String)> = reg
            .commands()
            .filter(|c| {
                needle.is_empty()
                    || c.label.to_lowercase().contains(&needle)
                    || c.id.0.contains(&needle)
            })
            .map(|c| (c.id, c.label.to_string()))
            .collect();
        rows.sort_by_key(|(id, label)| (label.to_lowercase(), *id));
        let busy = self.is_busy();
        egui::ScrollArea::vertical()
            .id_salt("amg_prefs_shortcuts")
            .max_height(list_height)
            .auto_shrink([false, false])
            .show_rows(ui, ROW_HEIGHT, rows.len(), |ui, range| {
                for (id, label) in &rows[range] {
                    let (id, label) = (*id, label.as_str());
                    ui.horizontal(|ui| {
                        ui.set_height(ROW_HEIGHT - 4.0);
                        ui.add_sized([210.0, 24.0], egui::Label::new(label).truncate())
                            .on_hover_text(id.0);
                        let text = if self.capture == Some(id) {
                            "Press keys…".to_owned()
                        } else {
                            let s: Vec<String> =
                                map.shortcuts_of(id).iter().map(Shortcut::to_text).collect();
                            if s.is_empty() {
                                "—".to_owned()
                            } else {
                                s.join(", ")
                            }
                        };
                        ui.add_sized([120.0, 24.0], egui::Label::new(text).truncate());
                        let change = ui.add_enabled(!busy, egui::Button::new("Change…"));
                        labelled(&change, format!("Change shortcut: {label}"));
                        if change.clicked() {
                            self.capture = Some(id);
                        }
                        let bound = !map.shortcuts_of(id).is_empty();
                        let clear = ui.add_enabled(!busy && bound, egui::Button::new("Clear"));
                        labelled(&clear, format!("Clear shortcut: {label}"));
                        if clear.clicked() {
                            draft.insert(id.0.to_owned(), String::new());
                        }
                        if draft.contains_key(id.0) {
                            let reset = ui.add_enabled(!busy, egui::Button::new("Reset"));
                            labelled(&reset, format!("Reset shortcut: {label}"));
                            if reset.on_hover_text("Back to the default").clicked() {
                                draft.remove(id.0);
                            }
                        }
                    });
                }
            });
    }

    /// Takes the key pressed while capturing: assigns it, or holds it as a conflict.
    fn capture_key(
        &mut self,
        ui: &mut egui::Ui,
        reg: &UiRegistry,
        map: &ShortcutMap,
        draft: &mut BTreeMap<String, String>,
    ) {
        let Some(cmd) = self.capture else {
            return;
        };
        let pressed = ui.input_mut(|i| {
            let found = i.events.iter().find_map(|e| match e {
                egui::Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } => Some((*key, *modifiers)),
                _ => None,
            });
            if let Some((key, mods)) = found {
                i.consume_key(mods, key);
            }
            found
        });
        let Some((key, mods)) = pressed else {
            return;
        };
        self.capture = None;
        if key == egui::Key::Escape && mods.is_none() {
            return;
        }
        // The command keeps the scope of its default binding (sketch tools stay sketch-only).
        let scope = reg
            .command(cmd)
            .and_then(|c| c.shortcut)
            .map_or(ShortcutScope::Global, |s| s.scope);
        let mut sc = Shortcut::new(mods, key);
        sc.scope = scope;
        // Normalise the modifiers through the text form (Ctrl and Cmd are one key).
        let Ok(sc) = Shortcut::parse(&sc.to_text()) else {
            return;
        };
        match map.resolve(sc.key, sc.mods, &[sc.scope]) {
            Some(owner) if owner != cmd => {
                self.pending = Some(Pending {
                    cmd,
                    shortcut: sc,
                    owner,
                });
            }
            _ => {
                draft.insert(cmd.0.to_owned(), sc.to_text());
            }
        }
    }

    /// Confirms a pending conflict.
    fn reassign(&mut self, p: &Pending, map: &ShortcutMap, draft: &mut BTreeMap<String, String>) {
        let rest: Vec<String> = map
            .shortcuts_of(p.owner)
            .iter()
            .filter(|s| {
                !(s.key == p.shortcut.key
                    && s.scope == p.shortcut.scope
                    && s.mods_match(p.shortcut.mods))
            })
            .map(Shortcut::to_text)
            .collect();
        // One override text per command: the owner keeps its first other binding.
        draft.insert(
            p.owner.0.to_owned(),
            rest.into_iter().next().unwrap_or_default(),
        );
        draft.insert(p.cmd.0.to_owned(), p.shortcut.to_text());
        self.pending = None;
    }
}

fn label_of(reg: &UiRegistry, id: CmdId) -> String {
    reg.command(id)
        .map_or_else(|| id.0.to_owned(), |c| c.label.to_string())
}

/// Gives a row button an accessible label that names its command (kittest and screen
/// readers tell the rows apart by it).
fn labelled(r: &egui::Response, label: String) {
    let enabled = r.enabled();
    r.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, enabled, &label));
}
