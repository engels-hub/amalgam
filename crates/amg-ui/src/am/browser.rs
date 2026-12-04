//! The setup browser (Print Setups → setup → plates → items) and the Plate panel.

use amg_doc::{DocEvent, ExtKey};
use amg_features::am::{PRINT_SETUP_KIND, PlateId, PrintSetup, delete_setup_command, setups};

use super::layer::AmLayer;
use super::overhang::{self, Quality};
use super::printability;
use super::resin;
use super::supports;
use super::{
    ADD_BODIES, CENTRE, DROP, EXPORT_3MF, MOVE_ROTATE, NEW_SETUP, OVERHANG_SETTINGS,
    PLACE_FACE_DOWN, SEND_TO_SLICER, SETTINGS, active_setup, dialogs::machine_summary,
    selected_bodies, submit_setup,
};
use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::browser::{BrowserAnchor, BrowserNode, BrowserProvider, NodeKey};
use crate::panel::Panel;
use crate::pick::PickTarget;
use crate::select::SelItem;
use amg_core::Severity;

const ROOT: &str = "am.setups";

fn setup_key(k: &ExtKey) -> NodeKey {
    NodeKey::owned(format!("am.setup.{}", k.id))
}

fn parse_setup(node: &NodeKey) -> Option<ExtKey> {
    let id = node.as_str().strip_prefix("am.setup.")?.parse().ok()?;
    Some(ExtKey {
        kind: PRINT_SETUP_KIND.to_owned(),
        id,
    })
}

/// The browser provider of print setups.
#[derive(Debug)]
pub struct SetupBrowser;

impl BrowserProvider for SetupBrowser {
    fn id(&self) -> &'static str {
        "am"
    }

    fn affected_by(&self, ev: &DocEvent) -> bool {
        match ev {
            DocEvent::ExtChanged(k) => k.kind == PRINT_SETUP_KIND,
            DocEvent::BodyAdded(_)
            | DocEvent::BodyRemoved(_)
            | DocEvent::BodyPropsChanged(_)
            | DocEvent::DocumentReplaced => true,
            _ => false,
        }
    }

    fn build(&self, env: &CmdEnv<'_>, anchor: &BrowserAnchor, out: &mut Vec<BrowserNode>) {
        if !matches!(anchor, BrowserAnchor::Root) {
            return;
        }
        let all = setups(env.design);
        if all.is_empty() {
            return;
        }
        let mut root = BrowserNode::new(NodeKey::new(ROOT), "Print Setups");
        root.icon = crate::icons::ids::PRINTER;
        for (k, s) in all {
            let node = match s {
                Ok(s) => setup_node(env, &k, &s),
                Err(e) => {
                    let mut n =
                        BrowserNode::new(setup_key(&k), format!("Setup {} (unreadable)", k.id));
                    n.badge = Some(Severity::Error);
                    tracing::debug!("am: setup {}: {e}", k.id);
                    n
                }
            };
            root.children.push(node);
        }
        out.push(root);
    }

    fn rename(&self, node: &NodeKey, name: &str, cx: &mut AppCx<'_>) {
        let Some(key) = parse_setup(node) else { return };
        let Some(Ok(mut s)) = setups(cx.env().design)
            .into_iter()
            .find(|(k, _)| *k == key)
            .map(|(_, s)| s)
        else {
            return;
        };
        name.clone_into(&mut s.name);
        submit_setup(cx, "Rename Print Setup", key, &s);
    }

    fn double_click(&self, node: &NodeKey, cx: &mut AppCx<'_>) {
        if let Some(key) = parse_setup(node)
            && let Some(l) = cx.doc_layer::<AmLayer>()
        {
            l.set_active(Some(key));
        }
    }

    fn context_menu(&self, node: &NodeKey, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let Some(key) = parse_setup(node) else { return };
        if ui.button("Activate").clicked() {
            if let Some(l) = cx.doc_layer::<AmLayer>() {
                l.set_active(Some(key.clone()));
            }
            ui.close();
        }
        if ui.button("Delete Setup").clicked() {
            cx.submit(CommitBatch {
                label: "Delete Print Setup".to_owned(),
                commands: vec![delete_setup_command(key)],
            });
            ui.close();
        }
    }
}

fn setup_node(env: &CmdEnv<'_>, k: &ExtKey, s: &PrintSetup) -> BrowserNode {
    let mut n = BrowserNode::new(setup_key(k), format!("{} — {}", s.name, s.machine.name));
    n.icon = crate::icons::ids::PRINTER;
    n.renamable = true;
    for p in &s.plates {
        n.children.push(plate_node(env, k, s, p.id));
    }
    n
}

fn plate_node(env: &CmdEnv<'_>, k: &ExtKey, s: &PrintSetup, plate: PlateId) -> BrowserNode {
    let Some(p) = s.plates.iter().find(|p| p.id == plate) else {
        return BrowserNode::new(
            NodeKey::owned(format!("am.plate.{}.{}", k.id, plate.0)),
            "Plate",
        );
    };
    let active = if p.id == s.active_plate {
        " (active)"
    } else {
        ""
    };
    let mut n = BrowserNode::new(
        NodeKey::owned(format!("am.plate.{}.{}", k.id, p.id.0)),
        format!("{}{active}", p.name),
    );
    n.icon = crate::icons::ids::ARRANGE;
    for it in &p.items {
        let props = env.design.body_props(it.body);
        let name = props
            .name
            .clone()
            .unwrap_or_else(|| format!("Body {}.{}", it.body.origin.0, it.body.slot));
        let label = match it.filament {
            Some(f) => format!("{name} [filament {f}]"),
            None => name,
        };
        let mut c = BrowserNode::new(
            NodeKey::owned(format!("am.item.{}.{}", k.id, it.id.0)),
            label,
        );
        c.icon = crate::icons::ids::BODY;
        c.target = SelItem::from_target(PickTarget::Body {
            body: it.body,
            instance: 0,
            sub: None,
        });
        let printable = env
            .evaluated
            .body(it.body)
            .is_some_and(|b| matches!(b.geom, amg_doc::BodyGeom::Mesh(_)));
        if !printable {
            c.badge = Some(Severity::Warning);
        }
        n.children.push(c);
    }
    n
}

/// The Resin block of one item: findings and the per-layer cross-section plot (AM-15).
fn resin_ui(ui: &mut egui::Ui, k: usize, r: &resin::ItemResin) {
    ui.add_space(2.0);
    ui.label(egui::RichText::new("Resin").italics());
    rows_grid(ui, &format!("am.resin.{k}"), &resin::report_rows(&r.report));
    if r.report.approximate() {
        ui.weak("Approximate: some sections do not close (open mesh).");
    }
    if r.highlight.thinned {
        ui.weak("Large pockets: the highlight shows every n-th face.");
    }
    ui.label("Cross-section per layer");
    resin::area_plot(ui, &r.highlight, &r.report);
}

// ---- Plate panel --------------------------------------------------------------------------

/// The Plate panel: the active setup and machine, the items with their fit, the main commands
/// the overhang metrics (AM-12) of the selected item or the whole plate and the printability
/// findings (AM-07) per item.
#[derive(Debug, Default)]
pub struct PlatePanel {
    /// Show the plate's metrics instead of the selected item's.
    pub plate_scope: bool,
}

pub(crate) fn create_panel() -> Box<dyn Panel> {
    Box::new(PlatePanel::default())
}

fn rows_grid(ui: &mut egui::Ui, id: &str, rows: &[(&'static str, String)]) {
    egui::Grid::new(id).num_columns(2).show(ui, |ui| {
        for (l, v) in rows {
            ui.label(*l);
            ui.label(v);
            ui.end_row();
        }
    });
}

impl PlatePanel {
    /// The Printability section: toggle, findings per item, the wall-thickness legend.
    fn printability_ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let mut on = printability::check_enabled();
        if ui.checkbox(&mut on, "Printability Check").changed() {
            printability::set_check_enabled(on);
        }
        if !printability::check_enabled() {
            return;
        }
        let Some(l) = cx.doc_layer::<AmLayer>() else {
            return;
        };
        let p = l.printability();
        let rs = l.resin();
        if let Some(f) = p.progress() {
            ui.horizontal(|ui| {
                crate::busy::spinner(ui);
                ui.label(format!("Checking… {:.0} %", f * 100.0));
            });
        }
        if let Some(f) = rs.progress() {
            ui.horizontal(|ui| {
                crate::busy::spinner(ui);
                ui.label(format!("Resin check… {:.0} %", f * 100.0));
            });
        }
        for e in [p.error(), rs.error()].into_iter().flatten() {
            ui.colored_label(ui.visuals().error_fg_color, e.to_owned());
        }
        let status = l.status().to_vec();
        let mut legend = None;
        for (k, s) in status.iter().enumerate() {
            if s.unresolved.is_some() {
                continue;
            }
            ui.label(egui::RichText::new(&s.name).strong());
            let Some(r) = p.result(s.item) else {
                ui.weak("Waiting for the item to hold still…");
                continue;
            };
            rows_grid(
                ui,
                &format!("am.printability.{k}"),
                &printability::report_rows(&r.report),
            );
            if r.report.approximate() {
                ui.weak("Approximate: some sections do not close (open mesh).");
            }
            if let Some(rr) = rs.result(s.item) {
                resin_ui(ui, k, rr);
            }
            if legend.is_none() {
                legend = Some((
                    printability::thickness_legend(r.thickest, r.report.thin_walls.threshold),
                    r.report.thin_walls.threshold,
                ));
            }
        }
        if let Some((lg, threshold)) = legend {
            crate::mesh::thickness::legend_ui(ui, &lg, threshold);
            ui.weak("Markers: orange = layer island, yellow = small feature, cyan = bridge.");
        }
        if !rs.results().is_empty() {
            ui.weak(
                "Resin: yellow = suction cup, blue = trapped resin, red = enclosed cavity,                  green = drain / vent hole, magenta = island too small for the pixel grid,                  orange outline = peak cross-section.",
            );
        }
    }

    /// The Supports section (AM-08): toggle, progress, a block per item, the resin export
    /// option and the marker legend.
    fn supports_ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>, resin_machine: bool) {
        let mut on = supports::preview_enabled();
        if ui.checkbox(&mut on, "Support Preview").changed() {
            supports::set_preview_enabled(on);
        }
        if resin_machine {
            let mut export = supports::export_with_supports();
            if ui
                .checkbox(&mut export, "Export with supports")
                .on_hover_text(
                    "Send to Slicer and Export 3MF write each item's support tree and raft into its object",
                )
                .changed()
            {
                supports::set_export_with_supports(export);
            }
        }
        if !supports::preview_enabled() {
            return;
        }
        let Some(l) = cx.doc_layer::<AmLayer>() else {
            return;
        };
        let st = l.supports();
        if let Some(f) = st.progress() {
            ui.horizontal(|ui| {
                crate::busy::spinner_labeled(ui, "Generating supports");
                ui.label(format!("Generating supports… {:.0} %", f * 100.0));
            });
        }
        if let Some(e) = st.error() {
            ui.colored_label(ui.visuals().error_fg_color, e.to_owned());
        }
        let status = l.status().to_vec();
        let mut any_missing = false;
        let mut any_lines = false;
        for (k, s) in status.iter().enumerate() {
            if s.unresolved.is_some() {
                continue;
            }
            ui.label(egui::RichText::new(&s.name).strong());
            let Some(r) = st.result(s.item) else {
                ui.weak("Waiting for the item to hold still…");
                continue;
            };
            rows_grid(ui, &format!("am.supports.{k}"), &supports::report_rows(r));
            any_missing |= r.tree.stats.unsupported > 0;
            any_lines |= !r.view.lines.is_empty();
        }
        if any_lines {
            ui.weak("Large tree: drawn as axis lines.");
        }
        if any_missing {
            ui.weak("Markers: red = no room for a contact tip, orange = no way down to the plate or part.");
        }
    }

    /// The Overhang section: toggle, settings, metrics.
    fn overhang_ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        ui.horizontal(|ui| {
            let mut on = overhang::overlay_enabled();
            if ui.checkbox(&mut on, "Overhang Analysis").changed() {
                overhang::set_overlay_enabled(on);
            }
            if ui.button("Overhang Settings…").clicked() {
                cx.run_command(OVERHANG_SETTINGS);
            }
        });
        if !overhang::overlay_enabled() {
            return;
        }
        let Some(l) = cx.doc_layer::<AmLayer>() else {
            return;
        };
        if let Some(s) = l.shown_settings() {
            ui.weak(format!(
                "α = {:.1}°{}",
                s.critical_angle.to_degrees(),
                if l.settings_preview().is_some() {
                    " (preview)"
                } else {
                    ""
                }
            ));
        }
        let status = l.status().to_vec();
        let items: Vec<_> = status
            .iter()
            .filter(|s| s.unresolved.is_none())
            .map(|s| s.item)
            .collect();
        let busy = l.overhang().busy();
        let plate = l.overhang().plate_metrics(&items);
        let per_item: Vec<_> = status
            .iter()
            .map(|s| {
                (
                    s.body,
                    s.name.clone(),
                    l.overhang().analysis(s.item).cloned(),
                )
            })
            .collect();
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.plate_scope, false, "Selected item");
            ui.selectable_value(&mut self.plate_scope, true, "Plate");
            if busy {
                crate::busy::spinner(ui);
            }
        });
        if self.plate_scope {
            rows_grid(ui, "am.overhang.plate", &overhang::plate_rows(&plate));
            if plate.approximate {
                ui.weak("Some numbers are coarse or approximate (open mesh).");
            }
            return;
        }
        let sel = selected_bodies(cx);
        let one = match per_item.as_slice() {
            [only] => Some(only),
            _ => per_item.iter().find(|(b, _, _)| sel.contains(b)),
        };
        match one {
            None => {
                ui.weak("Select an item (or show the plate).");
            }
            Some((_, name, None)) => {
                ui.label(name);
                ui.weak("Analysing…");
            }
            Some((_, name, Some(a))) => {
                ui.label(egui::RichText::new(name).strong());
                rows_grid(ui, "am.overhang.item", &overhang::metric_rows(a.metrics()));
                ui.weak(match (a.quality, a.metrics().approximate) {
                    (Quality::Coarse, _) => "Coarse (updating while you move it)",
                    (Quality::Fine, true) => "Approximate: the mesh is open",
                    (Quality::Fine, false) => "Fine",
                });
            }
        }
    }
}

impl Panel for PlatePanel {
    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let chosen = cx.doc_layer::<AmLayer>().and_then(|l| l.active.clone());
        let all = setups(cx.env().design);
        let current = active_setup(cx.env().design, chosen.as_ref());
        let Some((key, s)) = current else {
            ui.label("No print setup yet.");
            if ui.button("New Setup…").clicked() {
                cx.run_command(NEW_SETUP);
            }
            return;
        };
        let mut pick = key.clone();
        egui::ComboBox::from_label("Setup")
            .selected_text(s.name.clone())
            .show_ui(ui, |ui| {
                for (k, r) in &all {
                    if let Ok(o) = r {
                        ui.selectable_value(&mut pick, k.clone(), o.name.clone());
                    }
                }
            });
        if pick != key
            && let Some(l) = cx.doc_layer::<AmLayer>()
        {
            l.set_active(Some(pick));
        }
        ui.label(format!("Machine: {}", s.machine.name));
        ui.weak(machine_summary(&s.machine));
        ui.separator();
        let status = cx
            .doc_layer::<AmLayer>()
            .map(|l| l.status().to_vec())
            .unwrap_or_default();
        if status.is_empty() {
            ui.weak("The plate is empty: select bodies and Add Bodies.");
        }
        for st in &status {
            ui.horizontal(|ui| {
                let sel = ui.selectable_label(false, &st.name);
                if sel.clicked()
                    && let Some(item) = SelItem::from_target(PickTarget::Body {
                        body: st.body,
                        instance: 0,
                        sub: None,
                    })
                {
                    let s = cx.selection_mut();
                    s.clear();
                    s.add(item);
                }
                match (&st.message, st.pending) {
                    (Some(m), _) => {
                        ui.colored_label(ui.visuals().error_fg_color, m);
                    }
                    (None, true) => {
                        crate::busy::spinner(ui);
                    }
                    (None, false) => {
                        ui.weak("fits");
                    }
                }
            });
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            for (id, label) in [
                (ADD_BODIES, "Add Bodies"),
                (PLACE_FACE_DOWN, "Place on Plate"),
                (DROP, "Drop"),
                (MOVE_ROTATE, "Move/Rotate…"),
                (CENTRE, "Centre"),
            ] {
                if ui.button(label).clicked() {
                    cx.run_command(id);
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui.button("Send to Slicer").clicked() {
                cx.run_command(SEND_TO_SLICER);
            }
            if ui.button("Export 3MF…").clicked() {
                cx.run_command(EXPORT_3MF);
            }
            if ui.button("Settings…").clicked() {
                cx.run_command(SETTINGS);
            }
        });
        ui.separator();
        self.overhang_ui(ui, cx);
        ui.separator();
        self.supports_ui(ui, cx, supports::export_applies(&s.machine));
        ui.separator();
        self.printability_ui(ui, cx);
        if let Some(o) = cx
            .doc_layer::<AmLayer>()
            .and_then(|l| l.last_output().cloned())
        {
            ui.weak(format!("Last hand-off: {}", o.path.display()));
        }
    }
}
