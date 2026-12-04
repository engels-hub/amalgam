//! The study browser: Studies → study → Model, Study Materials, load cases → Constraints /
//! Loads → items, then Contacts, Mesh and Results (Fusion's Simulation browser).
//!
//! - A study row shows its type and status; a study whose results no longer match the model
//!   (FEM-01 [`Study::status`] `OutOfDate`) gets a warning badge and an "Out of date" mark.
//! - Load-case rows carry a radio button: the active case (the one the dialogs and glyphs
//!   work on). Double-click also activates it.
//! - Item rows: double-click edits (opens the kind's dialog on the item), the context menu
//!   offers Edit, Suppress / Unsuppress and Delete; F2 renames. Suppressed items show
//!   "(suppressed)". Every change is one undo entry.

use amg_core::Severity;
use amg_doc::{DocEvent, ExtKey};
use amg_features::sim::{STUDY_KIND, SimRef, Study, StudyStatus, delete_study_command, studies};

use super::layer::SimLayer;
use super::{
    ItemRef, body_name, case_index, case_items, edit_item, next_case_name, study_by_key,
    submit_study, type_label,
};
use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::browser::{
    BrowserAnchor, BrowserNode, BrowserProvider, NodeKey, RowDecoration, RowItem, RowItemKind,
};
use crate::pick::PickTarget;
use crate::select::SelItem;

const ROOT: &str = "sim.studies";

/// Label of the out-of-date mark (and the status text of such a study).
pub const OUT_OF_DATE: &str = "Out of date";

/// A parsed node key.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Row {
    Study(u64),
    Case(u64, usize),
    Item(u64, usize, ItemRef),
}

fn study_key(id: u64) -> ExtKey {
    ExtKey {
        kind: STUDY_KIND.to_owned(),
        id,
    }
}

fn parse(node: &NodeKey) -> Option<Row> {
    let s = node.as_str();
    if let Some(rest) = s.strip_prefix("sim.study.") {
        return rest.parse().ok().map(Row::Study);
    }
    if let Some(rest) = s.strip_prefix("sim.case.") {
        let (id, ci) = rest.split_once('.')?;
        return Some(Row::Case(id.parse().ok()?, ci.parse().ok()?));
    }
    if let Some(rest) = s.strip_prefix("sim.bc.") {
        let mut p = rest.split('.');
        let id = p.next()?.parse().ok()?;
        let ci = p.next()?.parse().ok()?;
        let kind = p.next()?;
        let i = p.next()?.parse().ok()?;
        let item = match kind {
            "c" => ItemRef::Constraint(i),
            "l" => ItemRef::Load(i),
            _ => return None,
        };
        return Some(Row::Item(id, ci, item));
    }
    None
}

fn item_key(id: u64, ci: usize, item: ItemRef) -> NodeKey {
    let (k, i) = match item {
        ItemRef::Constraint(i) => ("c", i),
        ItemRef::Load(i) => ("l", i),
    };
    NodeKey::owned(format!("sim.bc.{id}.{ci}.{k}.{i}"))
}

/// The status text of a study row.
pub fn status_text(st: &StudyStatus) -> &str {
    match st {
        StudyStatus::NotSolved => "Not solved",
        StudyStatus::Solved => "Solved",
        StudyStatus::OutOfDate => OUT_OF_DATE,
        StudyStatus::Invalid(_) => "Invalid",
    }
}

/// The browser provider of simulation studies.
#[derive(Debug)]
pub struct StudyBrowser;

fn folder(key: String, label: &str) -> BrowserNode {
    let mut n = BrowserNode::new(NodeKey::owned(key), label);
    n.icon = crate::icons::ids::FOLDER;
    n
}

fn ref_target(r: &SimRef) -> Option<SelItem> {
    let body = r.body()?;
    Some(SelItem {
        target: PickTarget::Body {
            body,
            instance: 0,
            sub: None,
        },
        entity: amg_doc::EntityRef::Body(body),
    })
}

fn study_node(env: &CmdEnv<'_>, k: &ExtKey, s: &Study) -> BrowserNode {
    let st = s.status(env.design, env.evaluated);
    let id = k.id;
    let mut n = BrowserNode::new(
        NodeKey::owned(format!("sim.study.{id}")),
        format!("{} — {} ({})", s.name, type_label(s.kind), status_text(&st)),
    );
    n.icon = crate::icons::cmd::SIM_NEW_STUDY;
    n.renamable = true;
    n.badge = match st {
        StudyStatus::OutOfDate => Some(Severity::Warning),
        StudyStatus::Invalid(_) => Some(Severity::Error),
        _ => None,
    };
    let bodies = s.study_bodies(env.design, env.evaluated);
    let mut model = folder(format!("sim.model.{id}"), "Model");
    for b in &bodies {
        let mut bn = BrowserNode::new(
            NodeKey::owned(format!("sim.body.{id}.{}.{}", b.origin.0, b.slot)),
            body_name(env.design, *b),
        );
        bn.icon = crate::icons::ids::BODY;
        bn.target = Some(SelItem {
            target: PickTarget::Body {
                body: *b,
                instance: 0,
                sub: None,
            },
            entity: amg_doc::EntityRef::Body(*b),
        });
        model.children.push(bn);
    }
    n.children.push(model);
    let mut mats = folder(format!("sim.mats.{id}"), "Study Materials");
    mats.icon = crate::icons::cmd::SIM_STUDY_MATERIALS;
    for b in &bodies {
        let m = s.body_material(env.design, *b);
        let name = m.map_or_else(|| "No material".to_owned(), |m| m.name.clone());
        let over = s.materials.contains_key(b);
        let mut mn = BrowserNode::new(
            NodeKey::owned(format!("sim.mat.{id}.{}.{}", b.origin.0, b.slot)),
            format!(
                "{}: {name}{}",
                body_name(env.design, *b),
                if over { "" } else { " (same as model)" }
            ),
        );
        if m.is_none() {
            mn.badge = Some(Severity::Error);
        }
        mats.children.push(mn);
    }
    n.children.push(mats);
    for (ci, case) in s.cases.iter().enumerate() {
        let mut cn = BrowserNode::new(NodeKey::owned(format!("sim.case.{id}.{ci}")), &case.name);
        cn.icon = crate::icons::ids::FOLDER;
        cn.renamable = true;
        let mut cons = folder(format!("sim.cons.{id}.{ci}"), "Constraints");
        let mut loads = folder(format!("sim.loads.{id}.{ci}"), "Loads");
        for (item, name, suppressed) in case_items(case) {
            let label = if suppressed {
                format!("{name} (suppressed)")
            } else {
                name.to_owned()
            };
            let mut iname = BrowserNode::new(item_key(id, ci, item), label);
            iname.renamable = true;
            iname.icon = item
                .kind(case)
                .map_or(crate::icons::ids::GENERIC, |k| k.icon());
            iname.target = super::item_targets(case, item)
                .and_then(|t| t.first())
                .and_then(ref_target);
            match item {
                ItemRef::Constraint(_) => cons.children.push(iname),
                ItemRef::Load(_) => loads.children.push(iname),
            }
        }
        cn.children.push(cons);
        cn.children.push(loads);
        n.children.push(cn);
    }
    n.children.push(folder(
        format!("sim.contacts.{id}"),
        if s.contacts.auto {
            "Contacts (automatic)"
        } else {
            "Contacts"
        },
    ));
    n.children.push(folder(format!("sim.mesh.{id}"), "Mesh"));
    let mut res = folder(format!("sim.results.{id}"), "Results");
    res.icon = crate::icons::ids::ANALYSIS_FOLDER;
    if s.results.is_none() {
        res.label = "Results (not solved)".to_owned();
    }
    n.children.push(res);
    n
}

impl BrowserProvider for StudyBrowser {
    fn id(&self) -> &'static str {
        "sim"
    }

    fn affected_by(&self, ev: &DocEvent) -> bool {
        match ev {
            DocEvent::ExtChanged(k) => k.kind == STUDY_KIND,
            DocEvent::BodyAdded(_)
            | DocEvent::BodyRemoved(_)
            | DocEvent::BodyGeometryChanged(_)
            | DocEvent::BodyPropsChanged(_)
            | DocEvent::MaterialChanged(_)
            | DocEvent::DocumentReplaced => true,
            _ => false,
        }
    }

    fn build(&self, env: &CmdEnv<'_>, anchor: &BrowserAnchor, out: &mut Vec<BrowserNode>) {
        if !matches!(anchor, BrowserAnchor::Root) {
            return;
        }
        let all = studies(env.design);
        if all.is_empty() {
            return;
        }
        let mut root = BrowserNode::new(NodeKey::new(ROOT), "Studies");
        root.icon = crate::icons::cmd::SIM_NEW_STUDY;
        for (k, s) in all {
            let node = match s {
                Ok(s) => study_node(env, &k, &s),
                Err(e) => {
                    let mut n = BrowserNode::new(
                        NodeKey::owned(format!("sim.study.{}", k.id)),
                        format!("Study {} (unreadable)", k.id),
                    );
                    n.badge = Some(Severity::Error);
                    tracing::debug!("sim: study {}: {e}", k.id);
                    n
                }
            };
            root.children.push(node);
        }
        out.push(root);
    }

    fn rename(&self, node: &NodeKey, name: &str, cx: &mut AppCx<'_>) {
        match parse(node) {
            Some(Row::Study(id)) => {
                let Some((k, mut s)) = study_by_key(cx.env().design, &study_key(id)) else {
                    return;
                };
                name.clone_into(&mut s.name);
                submit_study(cx, "Rename Study", k, &s);
            }
            Some(Row::Case(id, ci)) => {
                let Some((k, mut s)) = study_by_key(cx.env().design, &study_key(id)) else {
                    return;
                };
                if let Some(c) = s.cases.get_mut(ci) {
                    name.clone_into(&mut c.name);
                    submit_study(cx, "Rename Load Case", k, &s);
                }
            }
            Some(Row::Item(id, ci, item)) => {
                edit_item(cx, &study_key(id), ci, "Rename", |c| item.rename(c, name));
            }
            None => {}
        }
    }

    fn double_click(&self, node: &NodeKey, cx: &mut AppCx<'_>) {
        match parse(node) {
            Some(Row::Study(id)) => activate(cx, id, None),
            Some(Row::Case(id, ci)) => activate(cx, id, Some(ci)),
            Some(Row::Item(id, ci, item)) => edit(cx, id, ci, item),
            None => {}
        }
    }

    fn context_menu(&self, node: &NodeKey, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        match parse(node) {
            Some(Row::Study(id)) => {
                if ui.button("Activate").clicked() {
                    activate(cx, id, None);
                    ui.close();
                }
                if ui.button("Delete Study").clicked() {
                    cx.submit(CommitBatch {
                        label: "Delete Study".to_owned(),
                        commands: vec![delete_study_command(study_key(id))],
                    });
                    ui.close();
                }
            }
            Some(Row::Case(id, ci)) => {
                if ui.button("Activate").clicked() {
                    activate(cx, id, Some(ci));
                    ui.close();
                }
                if ui.button("Clone Load Case").clicked() {
                    clone_case(cx, id, ci);
                    ui.close();
                }
                let n =
                    study_by_key(cx.env().design, &study_key(id)).map_or(0, |(_, s)| s.cases.len());
                if ui
                    .add_enabled(n > 1, egui::Button::new("Delete Load Case"))
                    .on_disabled_hover_text("A study keeps at least one load case")
                    .clicked()
                {
                    delete_case(cx, id, ci);
                    ui.close();
                }
            }
            Some(Row::Item(id, ci, item)) => {
                let key = study_key(id);
                let suppressed = study_by_key(cx.env().design, &key)
                    .and_then(|(_, s)| s.cases.get(ci).map(|c| item.suppressed(c)))
                    .unwrap_or(false);
                if ui.button("Edit").clicked() {
                    edit(cx, id, ci, item);
                    ui.close();
                }
                let (label, undo) = if suppressed {
                    ("Unsuppress", "Unsuppress")
                } else {
                    ("Suppress", "Suppress")
                };
                if ui.button(label).clicked() {
                    edit_item(cx, &key, ci, undo, |c| item.set_suppressed(c, !suppressed));
                    ui.close();
                }
                if ui.button("Delete").clicked() {
                    edit_item(cx, &key, ci, "Delete", |c| item.remove(c));
                    ui.close();
                }
            }
            None => {}
        }
    }

    fn decorate(&self, env: &CmdEnv<'_>, node: &BrowserNode, out: &mut RowDecoration) {
        match parse(&node.key) {
            Some(Row::Study(id)) => {
                if node.badge == Some(Severity::Warning) {
                    out.items.push(RowItem {
                        id: "out_of_date",
                        icon: crate::assembly::icon_ids::OUT_OF_DATE,
                        fallback: "!",
                        label: format!("{OUT_OF_DATE}: {}", node.label),
                        kind: RowItemKind::Mark,
                    });
                }
                let layer = env.doc_layer::<SimLayer>();
                let active = super::active_study(env.design, layer.and_then(|l| l.active.as_ref()))
                    .is_some_and(|(k, _)| k.id == id);
                out.emphasized = active;
            }
            Some(Row::Case(id, ci)) => {
                let layer = env.doc_layer::<SimLayer>();
                let key = study_key(id);
                let selected =
                    layer.map_or(0, |l| l.case_of(&key)) == ci || (ci == 0 && layer.is_none());
                out.items.push(RowItem {
                    id: "active_case",
                    icon: crate::module::IconId::NONE,
                    fallback: if selected { "●" } else { "○" },
                    label: format!("Active load case: {}", node.label),
                    kind: RowItemKind::Radio { selected },
                });
                out.emphasized = selected;
            }
            _ => {}
        }
    }

    fn item_clicked(&self, node: &NodeKey, item: &'static str, cx: &mut AppCx<'_>) {
        if item == "active_case"
            && let Some(Row::Case(id, ci)) = parse(node)
        {
            activate(cx, id, Some(ci));
        }
    }
}

/// Makes study `id` active (and load case `case` of it).
fn activate(cx: &mut AppCx<'_>, id: u64, case: Option<usize>) {
    let key = study_key(id);
    if let Some(l) = cx.doc_layer::<SimLayer>() {
        l.set_active(Some(key.clone()));
        if let Some(c) = case {
            l.set_case(&key, c);
        }
    }
    cx.invalidate_browser();
}

/// Opens the dialog of item `item` (the kind's command, in edit mode).
fn edit(cx: &mut AppCx<'_>, id: u64, ci: usize, item: ItemRef) {
    let key = study_key(id);
    let Some(kind) = study_by_key(cx.env().design, &key)
        .and_then(|(_, s)| s.cases.get(ci).and_then(|c| item.kind(c)))
    else {
        return;
    };
    if let Some(l) = cx.doc_layer::<SimLayer>() {
        l.set_active(Some(key.clone()));
        l.set_case(&key, ci);
        l.request_edit(key, ci, item);
    }
    cx.invalidate_browser();
    cx.run_command(kind.command());
}

fn clone_case(cx: &mut AppCx<'_>, id: u64, ci: usize) {
    let key = study_key(id);
    let Some((k, mut s)) = study_by_key(cx.env().design, &key) else {
        return;
    };
    let Some(mut c) = s.cases.get(ci).cloned() else {
        return;
    };
    c.name = next_case_name(&s);
    s.cases.push(c);
    let new = s.cases.len() - 1;
    submit_study(cx, "Clone Load Case", k, &s);
    if let Some(l) = cx.doc_layer::<SimLayer>() {
        l.set_case(&key, new);
    }
    cx.invalidate_browser();
}

fn delete_case(cx: &mut AppCx<'_>, id: u64, ci: usize) {
    let key = study_key(id);
    let Some((k, mut s)) = study_by_key(cx.env().design, &key) else {
        return;
    };
    if s.cases.len() < 2 || ci >= s.cases.len() {
        return;
    }
    s.cases.remove(ci);
    let layer = cx.doc_layer::<SimLayer>().map(|l| &*l);
    let active = case_index(layer, &key, &s);
    submit_study(cx, "Delete Load Case", k, &s);
    if let Some(l) = cx.doc_layer::<SimLayer>() {
        let cur = l.case_of(&key);
        let next = if cur > ci {
            cur - 1
        } else {
            active.min(s.cases.len() - 1)
        };
        l.set_case(&key, next);
    }
    cx.invalidate_browser();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_round_trip() {
        assert_eq!(
            parse(&NodeKey::owned("sim.study.7".into())),
            Some(Row::Study(7))
        );
        assert_eq!(
            parse(&NodeKey::owned("sim.case.7.2".into())),
            Some(Row::Case(7, 2))
        );
        assert_eq!(
            parse(&item_key(7, 1, ItemRef::Load(3))),
            Some(Row::Item(7, 1, ItemRef::Load(3)))
        );
        assert_eq!(
            parse(&item_key(7, 0, ItemRef::Constraint(0))),
            Some(Row::Item(7, 0, ItemRef::Constraint(0)))
        );
        assert_eq!(parse(&NodeKey::owned("sim.mesh.7".into())), None);
    }
}
