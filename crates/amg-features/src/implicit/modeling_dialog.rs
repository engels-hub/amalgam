//! Generic dialogs (UI-05) of the IMP-08 modeling features, Design > Solid > Modify:
//! Implicit from Body (`implicit.from_body`), Implicit Combine (`implicit.combine`), Implicit
//! Shell (`implicit.shell`), Implicit Offset (`implicit.offset`) and Implicit to Mesh
//! (`implicit.to_mesh`).
//!
//! Fusion-style: pick the body (the preselection fills it), numeric fields with live preview
//! (the preview recompute runs as a job; the dialog shows its busy spinner after the grace),
//! a mode choice that shows only the fields it needs. Graded values (shell thickness, offset
//! distance) choose a field (a formula in `x, y, z` or the distance to another body) and a
//! ramp; a formula that does not parse is an input error under the expression field, with the
//! characters it concerns (IMP-16 leftover).

use std::sync::OnceLock;

use amg_core::Aabb3;
use amg_doc::{
    BodyGeom, BodyId, Design, Dim, EntityRef, Evaluated, Expr, ExprSrc, Feature, FeatureBox,
    TopoKind, TopoRef,
};
use amg_implicit::RampCurve;
use amg_mesh::{BoolOp, ShellSide};

use super::{
    FieldParam, ImplicitCombineFeature, ImplicitFromBodyFeature, ImplicitOffsetFeature,
    ImplicitShellFeature, ImplicitToMeshFeature, OutputMode, RampParams, ThicknessParam,
    check_expression,
};
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogInit, DialogRegistration,
    DialogSchema, DragRange, EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue,
    FieldValues, ManipAnchor,
};

// ---- shared pieces ---------------------------------------------------------------------------

pub(super) const BODY: &str = "body";
pub(super) const OUTPUT: &str = "output";
const OUTPUTS: [(&str, &str); 2] = [("replace", "Replace body"), ("new_body", "New body")];

pub(super) fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

pub(super) fn bodies(key: &'static str, label: &str, min: u32, max: Option<u32>) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Selection {
            filter: EntityFilter::BODY,
            min,
            max,
        },
    )
}

pub(super) fn choice(
    key: &'static str,
    label: &str,
    options: &[(&'static str, &str)],
) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Choice {
            options: options
                .iter()
                .map(|(id, l)| ChoiceOption::new(id, l))
                .collect(),
            style: ChoiceStyle::Dropdown,
        },
    )
}

pub(super) fn expr(
    key: &'static str,
    label: &str,
    default: &'static str,
    drag: DragRange,
) -> FieldSpec {
    let mut f = FieldSpec::new(
        key,
        label,
        FieldKind::Expr {
            dim: Dim::LENGTH,
            default,
        },
    );
    f.drag_range = Some(drag);
    f
}

pub(super) fn output_field() -> FieldSpec {
    let mut f = choice(OUTPUT, "Output", &OUTPUTS);
    f.tooltip = Some("Replace the body, or keep it and create a new body.".into());
    f
}

pub(super) fn output_id(m: OutputMode) -> &'static str {
    match m {
        OutputMode::Replace => "replace",
        OutputMode::NewBody => "new_body",
    }
}

pub(super) fn read_output(v: &FieldValues, errs: &mut FieldErrors) -> OutputMode {
    match v.choice(OUTPUT, "replace") {
        Ok("new_body") => OutputMode::NewBody,
        Ok("replace") => OutputMode::Replace,
        Ok(other) => {
            errs.0
                .push((FieldKey(OUTPUT), format!("unknown option `{other}`")));
            OutputMode::Replace
        }
        Err(e) => {
            errs.0.push(e);
            OutputMode::Replace
        }
    }
}

pub(super) fn body_refs(ids: impl IntoIterator<Item = BodyId>) -> FieldValue {
    FieldValue::Selection(ids.into_iter().map(EntityRef::Body).collect())
}

pub(super) fn read_bodies(
    v: &FieldValues,
    key: &'static str,
    errs: &mut FieldErrors,
) -> Vec<BodyId> {
    let mut out = Vec::new();
    match v.selection(key) {
        Ok(sel) => {
            for e in sel {
                match e {
                    EntityRef::Body(b) => out.push(*b),
                    _ => errs.0.push((FieldKey(key), "select bodies".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    out
}

/// Exactly one body in `key`.
pub(super) fn read_body(
    v: &FieldValues,
    key: &'static str,
    errs: &mut FieldErrors,
) -> Option<BodyId> {
    let b = read_bodies(v, key, errs);
    match b.as_slice() {
        [one] => Some(*one),
        // Unpicked: builds (the field's `min: 1` keeps OK off), `compute` reports it.
        [] => None,
        _ => {
            errs.0.push((FieldKey(key), "select one body".into()));
            None
        }
    }
}

pub(super) fn read_expr(v: &FieldValues, key: &'static str, errs: &mut FieldErrors) -> Expr {
    v.expr(key).unwrap_or_else(|e| {
        errs.0.push(e);
        inline("0")
    })
}

pub(super) fn read_flag(v: &FieldValues, key: &'static str, errs: &mut FieldErrors) -> bool {
    v.flag(key).unwrap_or_else(|e| {
        errs.0.push(e);
        false
    })
}

/// The bodies of the preselection, in pick order.
pub(super) fn preselected(init: &DialogInit<'_>) -> Vec<BodyId> {
    init.preselection
        .iter()
        .filter_map(|e| match e {
            EntityRef::Body(b) => Some(*b),
            _ => None,
        })
        .collect()
}

pub(super) fn no_anchors(_: &dyn Feature, _: &Design, _: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

const fn command(order: i32, keywords: &'static [&'static str]) -> CommandMeta {
    CommandMeta {
        workspace: "design",
        tab: "solid",
        group: "modify",
        order,
        pinned: false,
        icon_svg: &[],
        shortcut: None,
        keywords,
    }
}

// ---- graded values (shell thickness, offset distance) ---------------------------------------

pub(super) const MODE: &str = "mode";
pub(super) const VALUE: &str = "value";
const FIELD: &str = "field";
/// Key of the field-expression text field.
pub const EXPRESSION: &str = "expression";
const FIELD_BODY: &str = "field_body";
const FIELD_FROM: &str = "field_from";
const FIELD_TO: &str = "field_to";
const VALUE_FROM: &str = "value_from";
const VALUE_TO: &str = "value_to";
const CURVE: &str = "curve";

const MODES: [(&str, &str); 2] = [("uniform", "Uniform"), ("graded", "Graded by a field")];
const FIELDS: [(&str, &str); 2] = [
    ("formula", "Formula in x, y, z"),
    ("distance", "Distance to a body"),
];
/// [`FIELDS`] plus the distance to picked faces (IMP-15 lattice thickness).
const FIELDS_WITH_FACES: [(&str, &str); 3] = [
    ("formula", "Formula in x, y, z"),
    ("distance", "Distance to a body"),
    ("faces", "Distance to faces"),
];
/// Key of the field-faces selection (graded by the distance to faces).
pub(super) const FIELD_FACES: &str = "field_faces";
const CURVES: [(&str, &str); 2] = [("linear", "Linear"), ("smooth", "Smoothstep")];

/// The defaults of a graded value: the uniform value and the ramp outputs.
#[derive(Clone, Copy)]
pub(super) struct GradedDefaults {
    pub(super) noun: &'static str,
    pub(super) value: &'static str,
    pub(super) from: &'static str,
    pub(super) to: &'static str,
    /// Values may be negative (offsets).
    pub(super) signed: bool,
    /// Offer the distance to picked faces as a field (IMP-15).
    pub(super) faces: bool,
}

pub(super) fn graded_fields(d: GradedDefaults) -> Vec<FieldSpec> {
    let is = |k: &'static str, id: &'static str| Condition::Is(FieldKey(k), FieldValue::Choice(id));
    let graded = is(MODE, "graded");
    let drag = if d.signed {
        DragRange::between(f64::NEG_INFINITY, f64::INFINITY)
    } else {
        DragRange::positive()
    };
    let mut mode = choice(MODE, &format!("{} type", d.noun), &MODES);
    mode.tooltip = Some(format!(
        "Uniform: one {0}. Graded: the {0} follows a field through a ramp.",
        d.noun.to_lowercase()
    ));
    let mut value = expr(VALUE, d.noun, d.value, drag);
    value.visible_if = Some(is(MODE, "uniform"));
    let mut field = if d.faces {
        choice(FIELD, "Field", &FIELDS_WITH_FACES)
    } else {
        choice(FIELD, "Field", &FIELDS)
    };
    field.visible_if = Some(graded.clone());
    let mut text = FieldSpec::new(EXPRESSION, "Expression", FieldKind::Text);
    text.tooltip = Some(
        "A formula of the point x, y, z in mm (world), e.g. `z`, `hypot(x, y)`, \
         `10 + 5*sin(x/8)`. Its value is mapped through the ramp."
            .into(),
    );
    text.visible_if = Some(Condition::All(vec![graded.clone(), is(FIELD, "formula")]));
    let mut body = bodies(FIELD_BODY, "Field body", 1, Some(1));
    body.tooltip = Some("The field is the distance to this body's surface.".into());
    body.visible_if = Some(Condition::All(vec![graded.clone(), is(FIELD, "distance")]));
    let any = DragRange::between(f64::NEG_INFINITY, f64::INFINITY);
    let mut ramp = vec![
        expr(FIELD_FROM, "Field value A", "0 mm", any),
        expr(FIELD_TO, "Field value B", "20 mm", any),
        expr(VALUE_FROM, &format!("{} at A", d.noun), d.from, drag),
        expr(VALUE_TO, &format!("{} at B", d.noun), d.to, drag),
        choice(CURVE, "Ramp curve", &CURVES),
    ];
    for f in &mut ramp {
        f.visible_if = Some(graded.clone());
        f.group = Some("Ramp".to_owned());
    }
    let mut out = vec![mode, value, field, text, body];
    if d.faces {
        let mut faces = FieldSpec::new(
            FIELD_FACES,
            "Field faces",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::MESH_FACE_GROUP,
                min: 1,
                max: None,
            },
        );
        faces.tooltip = Some(
            "The field is the distance to these faces (solid faces or mesh face groups).".into(),
        );
        faces.visible_if = Some(Condition::All(vec![graded.clone(), is(FIELD, "faces")]));
        out.push(faces);
    }
    out.extend(ramp);
    out
}

/// Face picks of a selection field (B-rep faces and mesh face groups).
pub(super) fn read_faces(
    v: &FieldValues,
    key: &'static str,
    errs: &mut FieldErrors,
) -> Vec<TopoRef> {
    let mut out = Vec::new();
    match v.selection(key) {
        Ok(sel) => {
            for e in sel {
                match e {
                    EntityRef::Topo(t)
                        if matches!(t.kind, TopoKind::Face | TopoKind::FaceGroup) =>
                    {
                        out.push(t.clone());
                    }
                    _ => errs.0.push((FieldKey(key), "select faces".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    out
}

/// A selection value of face picks.
pub(super) fn faces_value(refs: &[TopoRef]) -> FieldValue {
    FieldValue::Selection(refs.iter().cloned().map(EntityRef::Topo).collect())
}

pub(super) fn graded_values(t: &ThicknessParam, d: GradedDefaults, design: &Design) -> FieldValues {
    let mut v = FieldValues::default()
        .with(MODE, FieldValue::Choice("uniform"))
        .with(VALUE, FieldValue::expr(d.value))
        .with(FIELD, FieldValue::Choice("formula"))
        .with(EXPRESSION, FieldValue::Text("z".into()))
        .with(FIELD_BODY, FieldValue::Selection(Vec::new()))
        .with(FIELD_FROM, FieldValue::expr("0 mm"))
        .with(FIELD_TO, FieldValue::expr("20 mm"))
        .with(VALUE_FROM, FieldValue::expr(d.from))
        .with(VALUE_TO, FieldValue::expr(d.to))
        .with(CURVE, FieldValue::Choice("linear"));
    if d.faces {
        v = v.with(FIELD_FACES, FieldValue::Selection(Vec::new()));
    }
    match t {
        ThicknessParam::Uniform(e) => v = v.with(VALUE, FieldValue::from_expr(e, design)),
        ThicknessParam::Graded { field, ramp } => {
            v = v.with(MODE, FieldValue::Choice("graded"));
            v = match field {
                FieldParam::DistanceToBody(b) => v
                    .with(FIELD, FieldValue::Choice("distance"))
                    .with(FIELD_BODY, body_refs([*b])),
                FieldParam::Expression(s) => v
                    .with(FIELD, FieldValue::Choice("formula"))
                    .with(EXPRESSION, FieldValue::Text(s.clone())),
                FieldParam::DistanceToFaces(refs) => v
                    .with(FIELD, FieldValue::Choice("faces"))
                    .with(FIELD_FACES, faces_value(refs)),
            };
            for (k, e) in [FIELD_FROM, FIELD_TO, VALUE_FROM, VALUE_TO]
                .into_iter()
                .zip(ramp.input.iter().chain(&ramp.output))
            {
                v = v.with(k, FieldValue::from_expr(e, design));
            }
            let curve = match ramp.curve {
                RampCurve::Linear => "linear",
                RampCurve::Smoothstep => "smooth",
            };
            v = v.with(CURVE, FieldValue::Choice(curve));
        }
    }
    v
}

pub(super) fn read_graded(v: &FieldValues, errs: &mut FieldErrors) -> Option<ThicknessParam> {
    match v.choice(MODE, "uniform") {
        Ok("uniform") => Some(ThicknessParam::Uniform(read_expr(v, VALUE, errs))),
        Ok("graded") => {
            let field = match v.choice(FIELD, "formula") {
                Ok("formula") => {
                    let src = match v.get(EXPRESSION) {
                        Some(FieldValue::Text(s)) => s.trim().to_owned(),
                        _ => String::new(),
                    };
                    if src.is_empty() {
                        errs.0
                            .push((FieldKey(EXPRESSION), "enter a formula in x, y, z".into()));
                        None
                    } else if let Some(msg) = check_expression(&src) {
                        errs.0.push((FieldKey(EXPRESSION), msg));
                        None
                    } else {
                        Some(FieldParam::Expression(src))
                    }
                }
                Ok("distance") => read_body(v, FIELD_BODY, errs).map(FieldParam::DistanceToBody),
                Ok("faces") => {
                    let refs = read_faces(v, FIELD_FACES, errs);
                    (!refs.is_empty()).then_some(FieldParam::DistanceToFaces(refs))
                }
                Ok(other) => {
                    errs.0
                        .push((FieldKey(FIELD), format!("unknown option `{other}`")));
                    None
                }
                Err(e) => {
                    errs.0.push(e);
                    None
                }
            };
            let curve = match v.choice(CURVE, "linear") {
                Ok("smooth") => RampCurve::Smoothstep,
                _ => RampCurve::Linear,
            };
            let ramp = RampParams {
                input: [read_expr(v, FIELD_FROM, errs), read_expr(v, FIELD_TO, errs)],
                output: [read_expr(v, VALUE_FROM, errs), read_expr(v, VALUE_TO, errs)],
                curve,
            };
            field.map(|field| ThicknessParam::Graded { field, ramp })
        }
        Ok(other) => {
            errs.0
                .push((FieldKey(MODE), format!("unknown option `{other}`")));
            None
        }
        Err(e) => {
            errs.0.push(e);
            None
        }
    }
}

// ---- Implicit from Body (implicit.from_body) ------------------------------------------------

const AUTO_BAND: &str = "auto_band";
const BAND: &str = "band";

fn from_body_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut body = bodies(BODY, "Body", 1, Some(1));
        body.tooltip = Some("A mesh or solid body.".into());
        let mut auto = FieldSpec::new(AUTO_BAND, "Automatic band", FieldKind::Bool);
        auto.tooltip = Some(
            "The distance field is exact up to the band from the surface (offsets, shells and \
             blends beyond it are not). Automatic: a quarter of the body's diagonal, at least \
             5 mm."
                .into(),
        );
        let mut band = expr(BAND, "Band", "5 mm", DragRange::positive());
        band.enabled_if = Some(Condition::Is(FieldKey(AUTO_BAND), FieldValue::Bool(false)));
        DialogSchema {
            kind: "implicit.from_body",
            title: "Implicit from Body".into(),
            help: Some("implicit.from_body"),
            fields: vec![body, auto, band, output_field()],
        }
    })
}

fn from_body_values(f: &ImplicitFromBodyFeature, design: &Design) -> FieldValues {
    FieldValues::default()
        .with(BODY, body_refs(f.body))
        .with(AUTO_BAND, FieldValue::Bool(f.band.is_none()))
        .with(
            BAND,
            f.band.as_ref().map_or_else(
                || FieldValue::expr("5 mm"),
                |e| FieldValue::from_expr(e, design),
            ),
        )
        .with(OUTPUT, FieldValue::Choice(output_id(f.output)))
}

fn from_body_defaults(init: &DialogInit<'_>) -> FieldValues {
    FieldValues::default()
        .with(BODY, body_refs(preselected(init).into_iter().take(1)))
        .with(AUTO_BAND, FieldValue::Bool(true))
        .with(BAND, FieldValue::expr("5 mm"))
        .with(OUTPUT, FieldValue::Choice("replace"))
}

fn from_body_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitFromBodyFeature>()?;
    Some(from_body_values(f, design))
}

fn from_body_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let body = read_body(v, BODY, &mut errs);
    let auto = matches!(v.get(AUTO_BAND), None | Some(FieldValue::Bool(true)));
    let band = (!auto).then(|| read_expr(v, BAND, &mut errs));
    let output = read_output(v, &mut errs);
    match body {
        body if errs.is_empty() => Ok(FeatureBox::new(ImplicitFromBodyFeature {
            body,
            band,
            output,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "implicit.from_body",
        schema: from_body_schema,
        defaults: from_body_defaults,
        read: from_body_read,
        build: from_body_build,
        anchors: no_anchors,
        command: command(
            91,
            &["implicit", "sdf", "distance field", "volumetric", "field from body"],
        ),
        new_component: None,
    }
}

// ---- Implicit Combine (implicit.combine) -----------------------------------------------------

const TARGET: &str = "target";
const TOOLS: &str = "tools";
const OPERATION: &str = "operation";
const BLEND: &str = "blend";
const KEEP_TOOLS: &str = "keep_tools";
const OPS: [(&str, BoolOp, &str); 3] = [
    ("join", BoolOp::Union, "Join"),
    ("cut", BoolOp::Difference, "Cut"),
    ("intersect", BoolOp::Intersection, "Intersect"),
];

fn combine_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut target = bodies(TARGET, "Target body", 1, Some(1));
        target.tooltip = Some(
            "Implicit, mesh or solid; the result is an implicit body that replaces it.".into(),
        );
        let mut tools = bodies(TOOLS, "Tool bodies", 1, None);
        tools.tooltip = Some("Implicit, mesh or solid bodies.".into());
        let ops: Vec<(&'static str, &str)> = OPS.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut blend = expr(
            BLEND,
            "Blend radius",
            "2 mm",
            DragRange::between(0.0, f64::INFINITY),
        );
        blend.tooltip = Some("0 gives sharp edges; larger values blend the bodies.".into());
        let mut keep = FieldSpec::new(KEEP_TOOLS, "Keep tools", FieldKind::Bool);
        keep.tooltip = Some("Keep the tool bodies instead of consuming them.".into());
        DialogSchema {
            kind: "implicit.combine",
            title: "Implicit Combine".into(),
            help: Some("implicit.combine"),
            fields: vec![
                target,
                tools,
                choice(OPERATION, "Operation", &ops),
                blend,
                keep,
            ],
        }
    })
}

fn combine_values(f: &ImplicitCombineFeature, design: &Design) -> FieldValues {
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == f.op)
        .map_or("join", |(id, _, _)| *id);
    FieldValues::default()
        .with(TARGET, body_refs(f.target))
        .with(TOOLS, body_refs(f.tools.iter().copied()))
        .with(OPERATION, FieldValue::Choice(op))
        .with(BLEND, FieldValue::from_expr(&f.blend, design))
        .with(KEEP_TOOLS, FieldValue::Bool(f.keep_tools))
}

/// The first preselected body is the target, the others are tools.
fn combine_defaults(init: &DialogInit<'_>) -> FieldValues {
    let picked = preselected(init);
    let (target, tools) = match picked.split_first() {
        Some((t, rest)) => (vec![*t], rest.to_vec()),
        None => (Vec::new(), Vec::new()),
    };
    FieldValues::default()
        .with(TARGET, body_refs(target))
        .with(TOOLS, body_refs(tools))
        .with(OPERATION, FieldValue::Choice("join"))
        .with(BLEND, FieldValue::expr("2 mm"))
        .with(KEEP_TOOLS, FieldValue::Bool(false))
}

fn combine_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitCombineFeature>()?;
    Some(combine_values(f, design))
}

fn combine_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let target = read_body(v, TARGET, &mut errs);
    let tools = read_bodies(v, TOOLS, &mut errs);
    if let Some(t) = target
        && tools.contains(&t)
    {
        errs.0.push((
            FieldKey(TOOLS),
            "the target body can't also be a tool".into(),
        ));
    }
    let op = match v.choice(OPERATION, "join") {
        Ok(id) => OPS.iter().find(|(o, _, _)| *o == id).map(|(_, op, _)| *op),
        Err(e) => {
            errs.0.push(e);
            None
        }
    };
    if op.is_none() {
        errs.0
            .push((FieldKey(OPERATION), "choose an operation".into()));
    }
    let blend = read_expr(v, BLEND, &mut errs);
    let keep_tools = read_flag(v, KEEP_TOOLS, &mut errs);
    match (target, op) {
        (target, Some(op)) if errs.is_empty() => Ok(FeatureBox::new(ImplicitCombineFeature {
            target,
            tools,
            op,
            blend,
            keep_tools,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "implicit.combine",
        schema: combine_schema,
        defaults: combine_defaults,
        read: combine_read,
        build: combine_build,
        anchors: no_anchors,
        command: command(
            92,
            &["implicit", "sdf", "combine", "smooth", "blend", "boolean", "union", "join", "cut",
              "intersect", "subtract"],
        ),
        new_component: None,
    }
}

// ---- Implicit Shell (implicit.shell) ---------------------------------------------------------

const SIDE: &str = "side";
const SIDES: [(&str, ShellSide, &str); 3] = [
    ("inside", ShellSide::Inside, "Inside"),
    ("outside", ShellSide::Outside, "Outside"),
    ("both", ShellSide::Both, "Both sides"),
];
const SHELL: GradedDefaults = GradedDefaults {
    noun: "Thickness",
    value: "2 mm",
    from: "1 mm",
    to: "3 mm",
    signed: false,
    faces: false,
};

fn shell_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut body = bodies(BODY, "Body", 1, Some(1));
        body.tooltip = Some("Implicit, mesh or solid; the result is implicit.".into());
        let sides: Vec<(&'static str, &str)> = SIDES.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut fields = vec![body];
        fields.extend(graded_fields(SHELL));
        fields.push(choice(SIDE, "Direction", &sides));
        fields.push(output_field());
        DialogSchema {
            kind: "implicit.shell",
            title: "Implicit Shell".into(),
            help: Some("implicit.shell"),
            fields,
        }
    })
}

fn shell_values(f: &ImplicitShellFeature, design: &Design) -> FieldValues {
    let side = SIDES
        .iter()
        .find(|(_, s, _)| *s == f.side)
        .map_or("inside", |(id, _, _)| *id);
    let mut v = graded_values(&f.thickness, SHELL, design);
    v = v
        .with(BODY, body_refs(f.body))
        .with(SIDE, FieldValue::Choice(side))
        .with(OUTPUT, FieldValue::Choice(output_id(f.output)));
    v
}

fn shell_defaults(init: &DialogInit<'_>) -> FieldValues {
    graded_values(&ThicknessParam::uniform(SHELL.value), SHELL, init.design)
        .with(BODY, body_refs(preselected(init).into_iter().take(1)))
        .with(SIDE, FieldValue::Choice("inside"))
        .with(OUTPUT, FieldValue::Choice("replace"))
}

fn shell_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitShellFeature>()?;
    Some(shell_values(f, design))
}

fn shell_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let body = read_body(v, BODY, &mut errs);
    let thickness = read_graded(v, &mut errs);
    let side = match v.choice(SIDE, "inside") {
        Ok(id) => SIDES.iter().find(|(s, _, _)| *s == id).map(|(_, s, _)| *s),
        Err(e) => {
            errs.0.push(e);
            None
        }
    };
    let output = read_output(v, &mut errs);
    match (body, thickness, side) {
        (body, Some(thickness), Some(side)) if errs.is_empty() => {
            Ok(FeatureBox::new(ImplicitShellFeature {
                body,
                thickness,
                side,
                output,
            }))
        }
        _ => {
            if errs.is_empty() {
                errs.0.push((FieldKey(SIDE), "choose a direction".into()));
            }
            Err(errs)
        }
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "implicit.shell",
        schema: shell_schema,
        defaults: shell_defaults,
        read: shell_read,
        build: shell_build,
        anchors: no_anchors,
        command: command(
            93,
            &["implicit", "sdf", "shell", "hollow", "wall", "thickness", "variable", "graded"],
        ),
        new_component: None,
    }
}

// ---- Implicit Offset (implicit.offset) -------------------------------------------------------

const OFFSET: GradedDefaults = GradedDefaults {
    noun: "Distance",
    value: "1 mm",
    from: "0 mm",
    to: "2 mm",
    signed: true,
    faces: false,
};

fn offset_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut body = bodies(BODY, "Body", 1, Some(1));
        body.tooltip = Some("Implicit, mesh or solid; the result is implicit.".into());
        let mut fields = vec![body];
        fields.extend(graded_fields(OFFSET));
        if let Some(d) = fields.iter_mut().find(|f| f.key == FieldKey(VALUE)) {
            d.tooltip = Some("Positive grows the body, negative shrinks it.".into());
        }
        fields.push(output_field());
        DialogSchema {
            kind: "implicit.offset",
            title: "Implicit Offset".into(),
            help: Some("implicit.offset"),
            fields,
        }
    })
}

fn offset_values(f: &ImplicitOffsetFeature, design: &Design) -> FieldValues {
    graded_values(&f.distance, OFFSET, design)
        .with(BODY, body_refs(f.body))
        .with(OUTPUT, FieldValue::Choice(output_id(f.output)))
}

fn offset_defaults(init: &DialogInit<'_>) -> FieldValues {
    graded_values(&ThicknessParam::uniform(OFFSET.value), OFFSET, init.design)
        .with(BODY, body_refs(preselected(init).into_iter().take(1)))
        .with(OUTPUT, FieldValue::Choice("replace"))
}

fn offset_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitOffsetFeature>()?;
    Some(offset_values(f, design))
}

fn offset_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let body = read_body(v, BODY, &mut errs);
    let distance = read_graded(v, &mut errs);
    let output = read_output(v, &mut errs);
    match (body, distance) {
        (body, Some(distance)) if errs.is_empty() => Ok(FeatureBox::new(ImplicitOffsetFeature {
            body,
            distance,
            output,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "implicit.offset",
        schema: offset_schema,
        defaults: offset_defaults,
        read: offset_read,
        build: offset_build,
        anchors: no_anchors,
        command: command(
            94,
            &["implicit", "sdf", "offset", "grow", "shrink", "inflate", "variable", "graded"],
        ),
        new_component: None,
    }
}

// ---- Implicit to Mesh (implicit.to_mesh) ---------------------------------------------

const CELL: &str = "cell_size";
const SHARP: &str = "sharp_features";
const DECIMATE: &str = "decimate";

fn to_mesh_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut body = bodies(BODY, "Body", 1, Some(1));
        body.tooltip = Some("An implicit body.".into());
        let mut cell = expr(CELL, "Cell size", "0.2 mm", DragRange::positive());
        cell.tooltip = Some(
            "Sampling cell; smaller is more accurate and slower (the mesh stays within a \
             fraction of a cell of the surface)."
                .into(),
        );
        let mut sharp = FieldSpec::new(SHARP, "Sharp edges", FieldKind::Bool);
        sharp.tooltip = Some("Keep sharp edges and corners (feature-preserving vertices).".into());
        let mut decimate = FieldSpec::new(DECIMATE, "Reduce triangles", FieldKind::Bool);
        decimate.tooltip = Some(
            "Merge triangles where the surface stays within half a cell (as export does). Off              keeps every triangle."
                .into(),
        );
        DialogSchema {
            kind: "implicit.to_mesh",
            title: "Implicit to Mesh".into(),
            help: Some("implicit.to_mesh"),
            fields: vec![body, cell, sharp, decimate, output_field()],
        }
    })
}

/// A cell size for a body with bounds `b`: 0.2 mm, coarser for large bodies (at most 400
/// cells along the longest side), rounded to two significant digits.
pub fn suggested_cell_size(b: &Aabb3) -> f64 {
    let s = b.size();
    let longest = s.x.max(s.y).max(s.z);
    let c = if b.is_empty() || !longest.is_finite() {
        0.2
    } else {
        (longest / 400.0).max(0.2)
    };
    let p = 10f64.powf(c.log10().floor() - 1.0);
    // Round again to whole micrometres so the text reads `2.5 mm`, not `2.5000000000000004`.
    ((c / p).round() * p * 1000.0).round() / 1000.0
}

fn to_mesh_values(f: &ImplicitToMeshFeature, design: &Design) -> FieldValues {
    FieldValues::default()
        .with(BODY, body_refs(f.body))
        .with(CELL, FieldValue::from_expr(&f.cell_size, design))
        .with(SHARP, FieldValue::Bool(f.sharp_features))
        .with(DECIMATE, FieldValue::Bool(f.decimate))
        .with(OUTPUT, FieldValue::Choice(output_id(f.output)))
}

fn to_mesh_defaults(init: &DialogInit<'_>) -> FieldValues {
    let body = preselected(init).into_iter().next();
    let cell = body
        .and_then(|b| init.evaluated.body(b))
        .and_then(|b| match &b.geom {
            BodyGeom::Implicit(g) => Some(suggested_cell_size(&g.bounds())),
            _ => None,
        })
        .unwrap_or(0.2);
    FieldValues::default()
        .with(BODY, body_refs(body))
        .with(CELL, FieldValue::expr(&format!("{cell} mm")))
        .with(SHARP, FieldValue::Bool(true))
        .with(DECIMATE, FieldValue::Bool(true))
        .with(OUTPUT, FieldValue::Choice("replace"))
}

fn to_mesh_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitToMeshFeature>()?;
    Some(to_mesh_values(f, design))
}

fn to_mesh_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let body = read_body(v, BODY, &mut errs);
    let cell_size = read_expr(v, CELL, &mut errs);
    let sharp_features = read_flag(v, SHARP, &mut errs);
    let decimate = matches!(v.get(DECIMATE), None | Some(FieldValue::Bool(true)));
    let output = read_output(v, &mut errs);
    match body {
        body if errs.is_empty() => Ok(FeatureBox::new(ImplicitToMeshFeature {
            body,
            cell_size,
            sharp_features,
            decimate,
            output,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "implicit.to_mesh",
        schema: to_mesh_schema,
        defaults: to_mesh_defaults,
        read: to_mesh_read,
        build: to_mesh_build,
        anchors: no_anchors,
        command: command(
            95,
            &["implicit", "sdf", "tessellate", "dual contouring", "triangles", "stl"],
        ),
        new_component: None,
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]

    use amg_doc::{Document, FeatureId};

    use super::*;

    fn body(origin: u64) -> BodyId {
        BodyId {
            origin: FeatureId(origin),
            slot: 0,
        }
    }

    const KINDS: [&str; 5] = [
        "implicit.from_body",
        "implicit.combine",
        "implicit.shell",
        "implicit.offset",
        "implicit.to_mesh",
    ];

    fn round_trip<F: Feature + PartialEq + std::fmt::Debug + 'static>(kind: &str, f: &F) {
        let reg = crate::dialog::registration(kind).unwrap();
        let doc = Document::new("dialog");
        let v = (reg.read)(f, doc.design()).unwrap();
        let built = (reg.build)(&v, None).unwrap_or_else(|e| panic!("{kind}: {e:?}"));
        assert_eq!(
            built.get().as_any().downcast_ref::<F>().unwrap(),
            f,
            "{kind}"
        );
    }

    #[test]
    fn every_modeling_dialog_reads_back_what_it_builds() {
        let graded = |src: &str| {
            ThicknessParam::graded(
                FieldParam::Expression(src.into()),
                RampParams::linear(["0 mm", "40 mm"], ["0.5 mm", "2 mm"]).smooth(),
            )
        };
        let by_body = ThicknessParam::graded(
            FieldParam::DistanceToBody(body(7)),
            RampParams::linear(["0 mm", "10 mm"], ["-1 mm", "1 mm"]),
        );
        round_trip("implicit.from_body", &ImplicitFromBodyFeature::new(body(1)));
        round_trip(
            "implicit.from_body",
            &ImplicitFromBodyFeature {
                body: Some(body(1)),
                band: Some(inline("3 mm")),
                output: OutputMode::NewBody,
            },
        );
        for (_, op, _) in OPS {
            let mut c = ImplicitCombineFeature::new(body(1), vec![body(2), body(3)], op, "1.5 mm");
            c.keep_tools = true;
            round_trip("implicit.combine", &c);
        }
        for (_, side, _) in SIDES {
            let mut s = ImplicitShellFeature::new(body(1), ThicknessParam::uniform("2 mm"));
            s.side = side;
            round_trip("implicit.shell", &s);
        }
        let mut s = ImplicitShellFeature::new(body(1), graded("0.5 + z/40"));
        s.output = OutputMode::NewBody;
        round_trip("implicit.shell", &s);
        round_trip(
            "implicit.shell",
            &ImplicitShellFeature::new(body(1), by_body.clone()),
        );
        round_trip(
            "implicit.offset",
            &ImplicitOffsetFeature::new(body(1), ThicknessParam::uniform("-1 mm")),
        );
        round_trip(
            "implicit.offset",
            &ImplicitOffsetFeature::new(body(1), by_body),
        );
        round_trip(
            "implicit.offset",
            &ImplicitOffsetFeature::new(body(1), graded("x")),
        );
        let mut m = ImplicitToMeshFeature::new(body(1), "0.3 mm");
        m.sharp_features = false;
        m.decimate = false;
        m.output = OutputMode::NewBody;
        round_trip("implicit.to_mesh", &m);
    }

    #[test]
    fn schemas_have_unique_keys_and_labels_and_defaults_build_with_a_preselection() {
        let doc = Document::new("dialog");
        let pre = [EntityRef::Body(body(1)), EntityRef::Body(body(2))];
        let init = DialogInit {
            preselection: &pre,
            design: doc.design(),
            evaluated: doc.evaluated(),
        };
        for kind in KINDS {
            let reg = crate::dialog::registration(kind).unwrap();
            let s = (reg.schema)();
            let mut keys: Vec<_> = s.fields.iter().map(|f| f.key).collect();
            keys.sort();
            keys.dedup();
            assert_eq!(keys.len(), s.fields.len(), "{kind}: keys");
            let mut labels: Vec<String> = s.fields.iter().map(|f| f.label.clone()).collect();
            for f in &s.fields {
                if let FieldKind::Choice { options, .. } = &f.kind {
                    labels.extend(options.iter().map(|o| o.label.clone()));
                }
            }
            let n = labels.len();
            labels.sort();
            labels.dedup();
            assert_eq!(labels.len(), n, "{kind}: labels (fields and options)");
            let v = (reg.defaults)(&init);
            assert!((reg.build)(&v, None).is_ok(), "{kind} defaults build");
            assert_eq!(reg.command.group, "modify");
        }
    }

    #[test]
    fn a_bad_formula_is_an_input_error_with_its_characters() {
        let reg = crate::dialog::registration("implicit.shell").unwrap();
        let doc = Document::new("dialog");
        let s = ImplicitShellFeature::new(
            body(1),
            ThicknessParam::graded(
                FieldParam::Expression("z".into()),
                RampParams::linear(["0 mm", "40 mm"], ["0.5 mm", "2 mm"]),
            ),
        );
        let v = (reg.read)(&s, doc.design())
            .unwrap()
            .with(EXPRESSION, FieldValue::Text("1 + sin(q)".into()));
        let e = (reg.build)(&v, None).unwrap_err();
        assert_eq!(e.0.len(), 1, "{e:?}");
        assert_eq!(e.0[0].0, FieldKey(EXPRESSION));
        assert!(e.0[0].1.contains("characters 9-9"), "{}", e.0[0].1);
        // Uniform mode ignores the hidden formula.
        let v = v.with(MODE, FieldValue::Choice("uniform"));
        assert!((reg.build)(&v, None).is_ok());
    }

    #[test]
    fn suggested_cells_follow_the_body_size() {
        let b = |s: f64| Aabb3::new(amg_core::Point3::ZERO, amg_core::Point3::splat(s));
        assert!((suggested_cell_size(&b(30.0)) - 0.2).abs() < 1e-12);
        assert!((suggested_cell_size(&b(200.0)) - 0.5).abs() < 1e-12);
        assert!((suggested_cell_size(&b(1000.0)) - 2.5).abs() < 1e-12);
        assert!((suggested_cell_size(&Aabb3::EMPTY) - 0.2).abs() < 1e-12);
    }
}
