//! The `solid.pipe` dialog (Fusion's Pipe): path, chain selection, distance, section (icon row:
//! circular, square, triangular), section size, hollow with its section thickness, and the
//! body operation.

use std::sync::OnceLock;

use amg_doc::{Design, Dim, EntityRef, Evaluated, Feature, FeatureBox, TopoKind};

use super::Pipe;
use crate::dialog::{
    CommandMeta, Condition, DialogInit, DialogRegistration, DialogSchema, DragRange, EntityFilter,
    FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor,
};
use crate::solid::coil::CoilSection;
use crate::solid::coil::dialog::{SECTIONS, icon_row};
use crate::solid::common::OpTarget;
use crate::solid::extrude::dialog::{
    OPS, choice, expr, new_component_of, op_of, op_options, take_choice, take_expr,
    uses_participants,
};
use crate::solid::shell::dialog::{bodies_value, body_ids};

const PATH: &str = "path";
const CHAIN: &str = "chain";
const DISTANCE: &str = "distance";
const SECTION: &str = "section";
const SIZE: &str = "size";
const HOLLOW: &str = "hollow";
const THICKNESS: &str = "thickness";
const OPERATION: &str = "operation";
const BODIES: &str = "bodies";

const DEFAULT_SIZE: &str = "4 mm";
const DEFAULT_THICKNESS: &str = "0.5 mm";

/// Fusion's pipe sections: the coil's without the inward triangle (kept when editing one).
fn sections() -> impl Iterator<Item = (&'static str, CoilSection, &'static str, &'static [u8])> {
    SECTIONS
        .into_iter()
        .filter(|s| s.1 != CoilSection::TriangleInternal)
        .map(|(id, s, l, i)| {
            let label = if s == CoilSection::TriangleExternal {
                "Triangular"
            } else {
                l
            };
            (id, s, label, i)
        })
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut path = FieldSpec::new(
            PATH,
            "Path",
            FieldKind::Selection {
                filter: EntityFilter::SKETCH_CURVE | EntityFilter::EDGE,
                min: 1,
                max: None,
            },
        );
        path.tooltip = Some("Sketch curves or edges the pipe follows.".into());
        let mut chain = FieldSpec::new(CHAIN, "Chain selection", FieldKind::Bool);
        chain.tooltip =
            Some("Also take the connected sketch curves or tangent edges of the picks.".into());
        let mut distance = expr(DISTANCE, "Distance", Dim::NONE, "1");
        distance.tooltip = Some("Fraction of the path, 0 to 1.".into());
        distance.drag_range = Some(DragRange {
            min: 0.0,
            max: 1.0,
            integer: false,
        });
        let section = icon_row(
            SECTION,
            "Section",
            sections().map(|(id, _, l, i)| (id, l, i)),
        );
        let mut size = expr(SIZE, "Section size", Dim::LENGTH, DEFAULT_SIZE);
        size.tooltip = Some("Diameter of a circular section, side of a square or triangle.".into());
        let mut hollow = FieldSpec::new(HOLLOW, "Hollow", FieldKind::Bool);
        hollow.tooltip = Some("A tube with walls of the section thickness.".into());
        let mut thickness = expr(
            THICKNESS,
            "Section thickness",
            Dim::LENGTH,
            DEFAULT_THICKNESS,
        );
        thickness.visible_if = Some(Condition::Is(FieldKey(HOLLOW), FieldValue::Bool(true)));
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
            kind: "solid.pipe",
            title: "Pipe".into(),
            help: Some("solid.pipe"),
            fields: vec![
                path, chain, distance, section, size, hollow, thickness, operation, bodies,
            ],
        }
    })
}

fn values_of(p: &Pipe, design: &Design) -> FieldValues {
    let section = SECTIONS
        .iter()
        .find(|s| s.1 == p.section)
        .map_or("circular", |s| s.0);
    // The internal triangle shows as "Triangular" (Fusion has one triangle).
    let section = if section == "triangular_internal" {
        "triangular_external"
    } else {
        section
    };
    let thickness = match &p.hollow {
        Some(t) => FieldValue::from_expr(t, design),
        None => FieldValue::expr(DEFAULT_THICKNESS),
    };
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == p.target.op)
        .map_or("new_body", |(id, _, _)| id);
    FieldValues::default()
        .with(PATH, FieldValue::Selection(p.path.clone()))
        .with(CHAIN, FieldValue::Bool(p.chain))
        .with(DISTANCE, FieldValue::from_expr(&p.distance, design))
        .with(SECTION, FieldValue::Choice(section))
        .with(SIZE, FieldValue::from_expr(&p.size, design))
        .with(HOLLOW, FieldValue::Bool(p.hollow.is_some()))
        .with(THICKNESS, thickness)
        .with(OPERATION, FieldValue::Choice(op))
        .with(BODIES, bodies_value(&p.target.participants))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let path: Vec<EntityRef> = init
        .preselection
        .iter()
        .filter(|e| match e {
            EntityRef::SketchCurve { .. } => true,
            EntityRef::Topo(t) => t.kind == TopoKind::Edge,
            _ => false,
        })
        .cloned()
        .collect();
    let p = Pipe::along(
        path,
        CoilSection::Circular,
        DEFAULT_SIZE,
        OpTarget::default(),
    );
    values_of(&p, init.design)
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let p = f.as_any().downcast_ref::<Pipe>()?;
    Some(values_of(p, design))
}

fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let old = old.and_then(|o| o.as_any().downcast_ref::<Pipe>());
    let mut f = Pipe::along(
        Vec::new(),
        CoilSection::Circular,
        DEFAULT_SIZE,
        OpTarget::default(),
    );
    // An empty path is kept (the dialog opens without one); compute asks for it.
    match v.selection(PATH) {
        Ok(p) => f.path = p.to_vec(),
        Err(e) => errs.0.push(e),
    }
    match v.flag(CHAIN) {
        Ok(b) => f.chain = b,
        Err(e) => errs.0.push(e),
    }
    if let Some(e) = take_expr(v, DISTANCE, &mut errs) {
        f.distance = e;
    }
    let id = take_choice(v, SECTION, "circular", &mut errs);
    match SECTIONS.iter().find(|s| s.0 == id) {
        Some(s) => {
            f.section = s.1;
            // An inward triangle stays inward through an edit.
            if s.1 == CoilSection::TriangleExternal
                && old.is_some_and(|o| o.section == CoilSection::TriangleInternal)
            {
                f.section = CoilSection::TriangleInternal;
            }
        }
        None => errs
            .0
            .push((FieldKey(SECTION), format!("unknown section `{id}`"))),
    }
    if let Some(e) = take_expr(v, SIZE, &mut errs) {
        f.size = e;
    }
    match v.flag(HOLLOW) {
        Ok(true) => f.hollow = take_expr(v, THICKNESS, &mut errs),
        Ok(false) => f.hollow = None,
        Err(e) => errs.0.push(e),
    }
    let id = take_choice(v, OPERATION, "new_body", &mut errs);
    match op_of(id) {
        Some(op) => f.target.op = op,
        None => errs
            .0
            .push((FieldKey(OPERATION), format!("unknown operation `{id}`"))),
    }
    f.target.participants = body_ids(v, BODIES, &mut errs);
    if errs.is_empty() {
        Ok(FeatureBox::new(f))
    } else {
        Err(errs)
    }
}

/// No manipulators yet (the size is measured on the path start; UI-06).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.pipe",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 45,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["pipe", "tube", "hose", "wire", "sweep", "hollow", "primitive"],
        },
        new_component: Some(new_component_of),
    }
}
