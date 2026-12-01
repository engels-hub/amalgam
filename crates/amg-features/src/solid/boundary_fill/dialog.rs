//! The `solid.boundary_fill` dialog (Fusion's Boundary Fill): Tools (bodies, faces, planes),
//! the Cells list (a check box per closed cell, outlined in the viewport while the dialog is
//! open; [`CheckListRegistration`]), Remove tools, Operation and the bodies it applies to.
//!
//! The checked cells live in the `cells` field as JSON (a list of [`CellRef`]s), which the
//! generic dialog shows as the check list and scripts can set directly.

use std::sync::OnceLock;

use amg_doc::{
    BodyId, Command, ComponentId, ComputeMode, Design, EntityRef, Evaluated, Feature, FeatureBox,
    FeatureId, GeomCache, RecomputeCtx,
};
use amg_jobs::JobCtx;

use super::{BoundaryFill, CellRef};
use crate::construct::RefInput;
use crate::dialog::{
    CheckItem, CheckListRegistration, CommandMeta, DialogInit, DialogRegistration, DialogSchema,
    EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
    ManipAnchor,
};
use crate::solid::common::op_kernel;
use crate::solid::extrude::dialog::{
    OPS, choice, new_component_of, op_of, op_options, take_choice, uses_participants,
};

const TOOLS: &str = "tools";
const CELLS: &str = "cells";
const REMOVE_TOOLS: &str = "remove_tools";
const OPERATION: &str = "operation";
const BODIES: &str = "bodies";

/// The id of a feature not yet in the timeline (the cell list's recompute context).
const PENDING: FeatureId = FeatureId(u64::MAX);

/// What the tools field accepts.
fn tool_filter() -> EntityFilter {
    EntityFilter::BODY
        | EntityFilter::FACE
        | EntityFilter::PLANAR_FACE
        | EntityFilter::CONSTRUCTION_PLANE
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut tools = FieldSpec::new(
            TOOLS,
            "Tools",
            FieldKind::Selection {
                filter: tool_filter(),
                min: 1,
                max: None,
            },
        );
        tools.tooltip =
            Some("Bodies, faces and planes that together enclose the regions to fill.".into());
        let mut cells = FieldSpec::new(CELLS, "Cell selection", FieldKind::Text);
        cells.tooltip = Some(
            "The closed regions of the tools; check the ones to fill. The checked cells are \
             found again by size and position after edits."
                .into(),
        );
        let mut remove = FieldSpec::new(REMOVE_TOOLS, "Remove tools", FieldKind::Bool);
        remove.tooltip = Some("Delete the tool bodies once the cells are filled.".into());
        let operation = choice(OPERATION, "Operation", &op_options());
        let mut bodies = FieldSpec::new(
            BODIES,
            "Objects",
            FieldKind::Selection {
                filter: EntityFilter::BODY,
                min: 0,
                max: None,
            },
        );
        bodies.tooltip = Some("Bodies the operation applies to.".into());
        bodies.visible_if = Some(uses_participants());
        DialogSchema {
            kind: "solid.boundary_fill",
            title: "Boundary Fill".into(),
            help: Some("solid.boundary_fill"),
            fields: vec![tools, cells, remove, operation, bodies],
        }
    })
}

/// A dialog pick as a feature input (origin planes as [`RefInput::Origin`]).
fn ref_input(e: &EntityRef) -> RefInput {
    match e {
        EntityRef::Origin(o) => RefInput::Origin(*o),
        other => RefInput::Ref(other.clone()),
    }
}

fn entity(r: &RefInput) -> EntityRef {
    match r {
        RefInput::Origin(o) => EntityRef::Origin(*o),
        RefInput::Ref(e) => e.clone(),
    }
}

/// The JSON text of `cells`.
pub(crate) fn cells_text(cells: &[CellRef]) -> String {
    serde_json::to_string(cells).unwrap_or_else(|_| "[]".into())
}

/// The cells of the `cells` field (`[]` when missing or empty).
///
/// # Errors
/// The field error for text that isn't a list of cells.
fn read_cells(v: &FieldValues) -> Result<Vec<CellRef>, (FieldKey, String)> {
    match v.get(CELLS) {
        None => Ok(Vec::new()),
        Some(FieldValue::Text(s)) if s.trim().is_empty() => Ok(Vec::new()),
        Some(FieldValue::Text(s)) => serde_json::from_str(s)
            .map_err(|e| (FieldKey(CELLS), format!("not a list of cells: {e}"))),
        Some(_) => Err((FieldKey(CELLS), "expected the cell list".into())),
    }
}

fn values_of(f: &BoundaryFill) -> FieldValues {
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == f.target.op)
        .map_or("new_body", |(id, _, _)| id);
    FieldValues::default()
        .with(
            TOOLS,
            FieldValue::Selection(f.tools.iter().map(entity).collect()),
        )
        .with(CELLS, FieldValue::Text(cells_text(&f.cells)))
        .with(REMOVE_TOOLS, FieldValue::Bool(f.remove_tools))
        .with(OPERATION, FieldValue::Choice(op))
        .with(
            BODIES,
            FieldValue::Selection(
                f.target
                    .participants
                    .iter()
                    .map(|b| EntityRef::Body(*b))
                    .collect(),
            ),
        )
}

/// Preselected bodies, faces and planes become the tools; tool bodies are removed by default
/// (as in Fusion).
fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let tools: Vec<RefInput> = init
        .preselection
        .iter()
        .filter(|e| tool_filter().admits(e))
        .map(ref_input)
        .collect();
    values_of(&BoundaryFill {
        tools,
        remove_tools: true,
        ..BoundaryFill::default()
    })
}

fn read(f: &dyn Feature, _design: &Design) -> Option<FieldValues> {
    let b = f.as_any().downcast_ref::<BoundaryFill>()?;
    Some(values_of(b))
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut f = BoundaryFill::default();
    match v.selection(TOOLS) {
        Ok(sel) => {
            for e in sel {
                if tool_filter().admits(e) {
                    f.tools.push(ref_input(e));
                } else {
                    errs.0
                        .push((FieldKey(TOOLS), "select bodies, faces or planes".into()));
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    match read_cells(v) {
        Ok(c) => f.cells = c,
        Err(e) => errs.0.push(e),
    }
    match v.flag(REMOVE_TOOLS) {
        Ok(b) => f.remove_tools = b,
        Err(e) => errs.0.push(e),
    }
    let id = take_choice(v, OPERATION, "new_body", &mut errs);
    match op_of(id) {
        Some(op) => f.target.op = op,
        None => errs
            .0
            .push((FieldKey(OPERATION), format!("unknown operation `{id}`"))),
    }
    match v.selection(BODIES) {
        Ok(b) => {
            let mut ids: Vec<BodyId> = Vec::new();
            for e in b {
                match e {
                    EntityRef::Body(id) => ids.push(*id),
                    _ => errs.0.push((FieldKey(BODIES), "select bodies".into())),
                }
            }
            f.target.participants = ids;
        }
        Err(e) => errs.0.push(e),
    }
    if errs.is_empty() {
        Ok(FeatureBox::new(f))
    } else {
        Err(errs)
    }
}

fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

/// The cells of the dialog's tools as check-list items: label with the volume, the cell's
/// edges as outline, its [`CellRef`] as key. When editing, the list is taken from the design
/// rolled back to just before the edited feature (its own result, and tool bodies it removed,
/// must not count).
///
/// # Errors
/// A message for tools that bound nothing or can't be resolved.
fn items(
    values: &FieldValues,
    design: &Design,
    eval: &Evaluated,
    context: ComponentId,
    editing: Option<FeatureId>,
    job: &JobCtx,
) -> Result<Vec<CheckItem>, String> {
    let tools: Vec<RefInput> = values
        .selection(TOOLS)
        .map_err(|(_, m)| m)?
        .iter()
        .filter(|e| tool_filter().admits(e))
        .map(ref_input)
        .collect();
    if tools.is_empty() {
        return Ok(Vec::new());
    }
    let f = BoundaryFill {
        tools,
        ..BoundaryFill::default()
    };
    // The state the feature computes against.
    let rolled: Option<(Design, Evaluated, ComponentId)> = match editing
        .and_then(|id| design.timeline().node(id).map(|(i, n)| (i, n.context)))
    {
        Some((index, ctx_of)) => {
            let mut work = design.clone();
            amg_doc::apply_command(&mut work, Command::SetMarker { index })
                .map_err(|e| e.to_string())?;
            let r = amg_doc::recompute(&work, &GeomCache::new(1 << 28), ComputeMode::Preview, job)
                .map_err(|_| "cancelled".to_owned())?;
            Some((work, r.evaluated, ctx_of))
        }
        None => None,
    };
    let (d, ev, cx, id) = match &rolled {
        Some((d, ev, c)) => (d, ev, *c, editing.unwrap_or(PENDING)),
        None => (design, eval, context, PENDING),
    };
    let ctx = RecomputeCtx::new(d, ev, id, cx, ComputeMode::Preview).with_job(job);
    let cells = f.cells(&ctx).map_err(|e| e.to_string())?;
    let k = op_kernel(&ctx);
    cells
        .iter()
        .enumerate()
        .map(|(i, c)| {
            Ok(CheckItem {
                label: format!("Cell {} · {:.2} mm³", i + 1, c.fingerprint.measure),
                outline: super::cells::outline(k, &c.shape).map_err(|e| e.to_string())?,
                key: serde_json::to_string(&c.cell_ref()).map_err(|e| e.to_string())?,
            })
        })
        .collect()
}

fn item_refs(items: &[CheckItem]) -> Vec<Option<CellRef>> {
    items
        .iter()
        .map(|i| serde_json::from_str(&i.key).ok())
        .collect()
}

/// The items the stored cells select (each stored cell matched like the feature does).
fn checked(values: &FieldValues, items: &[CheckItem]) -> Vec<bool> {
    let mut on = vec![false; items.len()];
    // An item whose key doesn't parse matches nothing (its tools match no stored cell).
    let current: Vec<CellRef> = item_refs(items)
        .into_iter()
        .map(|r| {
            r.unwrap_or_else(|| CellRef {
                fingerprint: amg_doc::GeomFingerprint {
                    class: amg_doc::GeomClass::Point,
                    measure: 0.0,
                    centroid: amg_core::Point3::ZERO,
                    axis: None,
                    radius: None,
                    bbox: amg_core::Aabb3::EMPTY,
                },
                tools: vec![u32::MAX],
            })
        })
        .collect();
    let tol = amg_core::Tolerance::default();
    for r in read_cells(values).unwrap_or_default() {
        if let Ok(m) = super::cells::match_cell(&r, &current, &tol) {
            on[m.cell] = true;
        }
    }
    on
}

/// Checks or unchecks item `index`: the stored list is rewritten from the items' current
/// fingerprints (so stored cells follow the latest geometry), plus or minus this one.
fn set(values: &mut FieldValues, items: &[CheckItem], index: usize, on: bool) {
    let mut flags = checked(values, items);
    if let Some(f) = flags.get_mut(index) {
        *f = on;
    }
    let refs = item_refs(items);
    let cells: Vec<CellRef> = flags
        .iter()
        .zip(refs)
        .filter_map(|(f, r)| if *f { r } else { None })
        .collect();
    values
        .0
        .insert(FieldKey(CELLS), FieldValue::Text(cells_text(&cells)));
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.boundary_fill",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 60,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["boundary", "fill", "cell", "region", "enclosed", "volume", "cavity"],
        },
        new_component: Some(new_component_of),
    }
}

inventory::submit! {
    CheckListRegistration {
        kind: "solid.boundary_fill",
        title: "Cells",
        field: CELLS,
        inputs: &[TOOLS],
        items,
        checked,
        set,
        none_checked: "check at least one cell",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::OriginEntity;
    use crate::solid::OpTarget;
    use amg_core::{Aabb3, Point3, Vec3};
    use amg_doc::{Document, GeomClass, GeomFingerprint};

    fn body(origin: u64) -> BodyId {
        BodyId {
            origin: FeatureId(origin),
            slot: 0,
        }
    }

    fn cell(v: f64, x: f64) -> CellRef {
        let c = Point3::new(x, 0.0, 0.0);
        CellRef {
            tools: vec![0, 1],
            fingerprint: GeomFingerprint {
                class: GeomClass::Other,
                measure: v,
                centroid: c,
                axis: None,
                radius: None,
                bbox: Aabb3::new(c - Vec3::splat(1.0), c + Vec3::splat(1.0)),
            },
        }
    }

    #[test]
    fn preselection_fills_tools_and_values_round_trip() {
        let doc = Document::new("bf");
        let pre = [
            EntityRef::Body(body(1)),
            EntityRef::Origin(OriginEntity::XYPlane),
            EntityRef::Origin(OriginEntity::XAxis),
        ];
        let init = DialogInit {
            preselection: &pre,
            design: doc.design(),
            evaluated: doc.evaluated(),
        };
        let v = defaults(&init);
        let f = build(&v, None).unwrap();
        let b = f.get().as_any().downcast_ref::<BoundaryFill>().unwrap();
        assert_eq!(
            b.tools,
            vec![
                RefInput::Ref(EntityRef::Body(body(1))),
                RefInput::Origin(OriginEntity::XYPlane)
            ],
            "the axis is not a tool"
        );
        assert!(b.remove_tools, "Fusion removes the tools by default");
        assert_eq!(read(f.get(), doc.design()).unwrap(), v);
        for (id, op, _) in OPS {
            let fill = BoundaryFill {
                tools: vec![RefInput::Ref(EntityRef::Body(body(1)))],
                cells: vec![cell(8.0, 1.0), cell(2.0, 5.0)],
                target: OpTarget {
                    op,
                    participants: vec![body(2)],
                },
                remove_tools: false,
            };
            let v = values_of(&fill);
            assert_eq!(v.get(OPERATION), Some(&FieldValue::Choice(id)));
            let f = build(&v, None).unwrap();
            assert_eq!(f.get().as_any().downcast_ref::<BoundaryFill>(), Some(&fill));
            assert_eq!(read(f.get(), doc.design()).unwrap(), v);
        }
    }

    #[test]
    fn bad_cell_text_is_a_field_error() {
        let v = values_of(&BoundaryFill::default()).with(CELLS, FieldValue::Text("nope".into()));
        let e = build(&v, None).unwrap_err();
        assert_eq!(e.0[0].0, FieldKey(CELLS));
    }

    #[test]
    fn checking_items_rewrites_the_cell_list() {
        let items: Vec<CheckItem> = [cell(8.0, 0.0), cell(8.0, 10.0), cell(1.0, 20.0)]
            .iter()
            .enumerate()
            .map(|(i, c)| CheckItem {
                label: format!("Cell {}", i + 1),
                outline: Vec::new(),
                key: serde_json::to_string(c).unwrap(),
            })
            .collect();
        let mut v = values_of(&BoundaryFill::default());
        assert_eq!(checked(&v, &items), vec![false, false, false]);
        set(&mut v, &items, 1, true);
        assert_eq!(checked(&v, &items), vec![false, true, false]);
        set(&mut v, &items, 2, true);
        assert_eq!(checked(&v, &items), vec![false, true, true]);
        set(&mut v, &items, 1, false);
        assert_eq!(checked(&v, &items), vec![false, false, true]);
        let f = build(&v, None).unwrap();
        let b = f.get().as_any().downcast_ref::<BoundaryFill>().unwrap();
        assert_eq!(b.cells, vec![cell(1.0, 20.0)]);
        // A stored cell that moved a little still checks its item.
        let v = v.with(CELLS, FieldValue::Text(cells_text(&[cell(8.4, 10.3)])));
        assert_eq!(checked(&v, &items), vec![false, true, false]);
    }

    #[test]
    fn labels_are_unique_and_the_list_is_registered() {
        let s = schema();
        let mut labels: Vec<&str> = s.fields.iter().map(|f| f.label.as_str()).collect();
        labels.push("Cells");
        let n = labels.len();
        labels.sort_unstable();
        labels.dedup();
        assert_eq!(labels.len(), n);
        let l = crate::dialog::check_list("solid.boundary_fill").unwrap();
        assert_eq!(l.field, CELLS);
        assert!(s.field(FieldKey(l.field)).is_some());
    }
}
