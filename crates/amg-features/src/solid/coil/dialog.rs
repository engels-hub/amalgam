//! The `solid.coil` dialog (Fusion's Coil): placement plane and centre (offsets on the plane),
//! diameter, the size type (revolution and height, revolution and pitch, height and pitch,
//! spiral) with its two values, rotation (counter-clockwise / clockwise icons), taper angle,
//! section and section position as icon rows, section size and the body operation.

use std::sync::OnceLock;

use amg_doc::{Design, Dim, Evaluated, Expr, Feature, FeatureBox};

use super::{Coil, CoilSection, CoilSize, SectionPosition};
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogInit, DialogRegistration,
    DialogSchema, DragRange, EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue,
    FieldValues, ManipAnchor, ManipKind,
};
use crate::solid::common::OpTarget;
use crate::solid::extrude::dialog::{
    OPS, choice, expr, is, new_component_of, not, op_of, op_options, take_choice, take_expr,
    uses_participants,
};
use crate::solid::pattern::dialog::{axis_values, read_axis};
use crate::solid::primitive::PrimitiveFrame;
use crate::solid::primitive::dialog::{
    PLANES, arrow, frame_of, preselected_frame, preselected_target, value,
};
use crate::solid::shell::dialog::{bodies_value, body_ids};

const PLANE: &str = "plane";
const PLANE_REF: &str = "plane_ref";
const OFFSET_X: &str = "offset_x";
const OFFSET_Y: &str = "offset_y";
const ROTATION: &str = "rotation";
const DIAMETER: &str = "diameter";
const TYPE: &str = "coil_type";
const REVOLUTIONS: &str = "revolutions";
const HEIGHT: &str = "height";
const PITCH: &str = "pitch";
const HANDED: &str = "handed";
const ANGLE: &str = "angle";
const SECTION: &str = "section";
const POSITION: &str = "position";
const SECTION_SIZE: &str = "section_size";
const OPERATION: &str = "operation";
const BODIES: &str = "bodies";

const DEFAULT_DIAMETER: &str = "20 mm";
const DEFAULT_REVOLUTIONS: &str = "5";
const DEFAULT_HEIGHT: &str = "20 mm";
const DEFAULT_PITCH: &str = "4 mm";
const DEFAULT_SECTION: &str = "2 mm";

// Option labels differ from every field label (the UI harness finds fields by label).
const TYPES: [(&str, &str); 4] = [
    ("rev_height", "Revolution and height"),
    ("rev_pitch", "Revolution and pitch"),
    ("height_pitch", "Height and pitch"),
    ("spiral", "Spiral"),
];

// ---- option icons (24x24, the UI-24 style: result filled at 35 %; the coil axis dashed) -------

macro_rules! svg {
    ($($body:literal)*) => {
        concat!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">"#,
            $($body,)*
            "</svg>"
        )
        .as_bytes()
    };
}

const ICON_CCW: &[u8] = svg!(r#"<path d="M19 12a7 7 0 1 1-2.05-4.95"/><path d="M17.5 3v4.5H13"/>"#);
const ICON_CW: &[u8] = svg!(r#"<path d="M5 12a7 7 0 1 0 2.05-4.95"/><path d="M6.5 3v4.5H11"/>"#);
const ICON_CIRCULAR: &[u8] = svg!(
    r#"<path d="M3 2v20" stroke-dasharray="4 2 1 2"/>"#
    r#"<circle cx="14" cy="12" r="6" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_SQUARE: &[u8] = svg!(
    r#"<path d="M3 2v20" stroke-dasharray="4 2 1 2"/>"#
    r#"<path d="M8 6h12v12H8z" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_TRI_EXT: &[u8] = svg!(
    r#"<path d="M3 2v20" stroke-dasharray="4 2 1 2"/>"#
    r#"<path d="M8 5v14l12-7z" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_TRI_INT: &[u8] = svg!(
    r#"<path d="M3 2v20" stroke-dasharray="4 2 1 2"/>"#
    r#"<path d="M20 5v14L8 12z" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_INSIDE: &[u8] = svg!(
    r#"<path d="M17 2v20" stroke-dasharray="2 2"/>"#
    r#"<circle cx="12" cy="12" r="5" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_ON_CENTER: &[u8] = svg!(
    r#"<path d="M12 2v20" stroke-dasharray="2 2"/>"#
    r#"<circle cx="12" cy="12" r="5" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_OUTSIDE: &[u8] = svg!(
    r#"<path d="M7 2v20" stroke-dasharray="2 2"/>"#
    r#"<circle cx="12" cy="12" r="5" fill="currentColor" fill-opacity=".35"/>"#
);

const HANDS: [(&str, bool, &str, &[u8]); 2] = [
    ("ccw", false, "Counterclockwise", ICON_CCW),
    ("cw", true, "Clockwise", ICON_CW),
];
pub(crate) const SECTIONS: [(&str, CoilSection, &str, &[u8]); 4] = [
    ("circular", CoilSection::Circular, "Circular", ICON_CIRCULAR),
    ("square", CoilSection::Square, "Square", ICON_SQUARE),
    (
        "triangular_external",
        CoilSection::TriangleExternal,
        "Triangular (external)",
        ICON_TRI_EXT,
    ),
    (
        "triangular_internal",
        CoilSection::TriangleInternal,
        "Triangular (internal)",
        ICON_TRI_INT,
    ),
];
const POSITIONS: [(&str, SectionPosition, &str, &[u8]); 3] = [
    ("inside", SectionPosition::Inside, "Inside", ICON_INSIDE),
    (
        "on_center",
        SectionPosition::OnCenter,
        "On center",
        ICON_ON_CENTER,
    ),
    ("outside", SectionPosition::Outside, "Outside", ICON_OUTSIDE),
];

pub(crate) fn icon_row(
    key: &'static str,
    label: &str,
    opts: impl IntoIterator<Item = (&'static str, &'static str, &'static [u8])>,
) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Choice {
            options: opts
                .into_iter()
                .map(|(id, l, icon)| ChoiceOption {
                    id,
                    label: l.to_owned(),
                    icon_svg: Some(icon),
                })
                .collect(),
            style: ChoiceStyle::IconRow,
        },
    )
}

fn any_of(key: &'static str, ids: &[&'static str]) -> Condition {
    Condition::Any(ids.iter().map(|id| is(key, id)).collect())
}

// ---- schema ---------------------------------------------------------------------------------

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut plane_ref = FieldSpec::new(
            PLANE_REF,
            "Plane reference",
            FieldKind::Selection {
                filter: EntityFilter::CONSTRUCTION_PLANE | EntityFilter::PLANAR_FACE,
                min: 1,
                max: Some(1),
            },
        );
        plane_ref.tooltip = Some("Construction plane or planar face the coil starts on.".into());
        plane_ref.visible_if = Some(is(PLANE, "picked"));
        let mut offset_x = expr(OFFSET_X, "Offset X", Dim::LENGTH, "0 mm");
        offset_x.tooltip = Some("Centre of the coil along the plane's x axis.".into());
        let mut offset_y = expr(OFFSET_Y, "Offset Y", Dim::LENGTH, "0 mm");
        offset_y.tooltip = Some("Centre of the coil along the plane's y axis.".into());
        let mut rotation = expr(ROTATION, "Plane rotation", Dim::ANGLE, "0 deg");
        rotation.tooltip = Some("Where the coil starts, turned about its axis.".into());
        let mut diameter = expr(DIAMETER, "Diameter", Dim::LENGTH, DEFAULT_DIAMETER);
        diameter.manipulator = Some(ManipKind::Distance);
        let kind = choice(TYPE, "Type", &TYPES);
        let mut revolutions = expr(REVOLUTIONS, "Revolutions", Dim::NONE, DEFAULT_REVOLUTIONS);
        revolutions.visible_if = Some(not(is(TYPE, "height_pitch")));
        revolutions.drag_range = Some(DragRange {
            min: 0.25,
            max: 100.0,
            integer: false,
        });
        let mut height = expr(HEIGHT, "Height", Dim::LENGTH, DEFAULT_HEIGHT);
        height.visible_if = Some(any_of(TYPE, &["rev_height", "height_pitch"]));
        height.manipulator = Some(ManipKind::Distance);
        let mut pitch = expr(PITCH, "Pitch", Dim::LENGTH, DEFAULT_PITCH);
        pitch.visible_if = Some(any_of(TYPE, &["rev_pitch", "height_pitch", "spiral"]));
        pitch.tooltip = Some("Rise per revolution (spiral: growth of the radius).".into());
        let mut handed = icon_row(HANDED, "Rotation", HANDS.map(|(id, _, l, i)| (id, l, i)));
        handed.tooltip = Some("Direction of the turns, seen from above the plane.".into());
        let mut angle = expr(ANGLE, "Angle", Dim::ANGLE, "0 deg");
        angle.visible_if = Some(not(is(TYPE, "spiral")));
        angle.tooltip = Some("Taper: positive angles widen the coil towards its top.".into());
        let section = icon_row(SECTION, "Section", SECTIONS.map(|(id, _, l, i)| (id, l, i)));
        let mut position = icon_row(
            POSITION,
            "Section position",
            POSITIONS.map(|(id, _, l, i)| (id, l, i)),
        );
        position.tooltip = Some("The section inside, on or outside the diameter.".into());
        let mut section_size = expr(SECTION_SIZE, "Section size", Dim::LENGTH, DEFAULT_SECTION);
        section_size.tooltip =
            Some("Diameter of a circular section, side of a square or triangle.".into());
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
            kind: "solid.coil",
            title: "Coil".into(),
            help: Some("solid.coil"),
            fields: vec![
                choice(PLANE, "Plane", &PLANES),
                plane_ref,
                offset_x,
                offset_y,
                rotation,
                diameter,
                kind,
                revolutions,
                height,
                pitch,
                handed,
                angle,
                section,
                position,
                section_size,
                operation,
                bodies,
            ],
        }
    })
}

// ---- values ---------------------------------------------------------------------------------

fn inline(s: &str) -> Expr {
    Expr::Inline(amg_doc::ExprSrc(s.to_owned()))
}

fn values_of(c: &Coil, design: &Design) -> FieldValues {
    let (plane, plane_ref) = axis_values(&c.frame.plane, "xy");
    let defaults = [
        inline(DEFAULT_REVOLUTIONS),
        inline(DEFAULT_HEIGHT),
        inline(DEFAULT_PITCH),
    ];
    let [mut n, mut h, mut p] = defaults
        .each_ref()
        .map(|e| FieldValue::from_expr(e, design));
    let kind = match &c.size {
        CoilSize::RevolutionsHeight {
            revolutions,
            height,
        } => {
            n = FieldValue::from_expr(revolutions, design);
            h = FieldValue::from_expr(height, design);
            "rev_height"
        }
        CoilSize::RevolutionsPitch { revolutions, pitch } => {
            n = FieldValue::from_expr(revolutions, design);
            p = FieldValue::from_expr(pitch, design);
            "rev_pitch"
        }
        CoilSize::HeightPitch { height, pitch } => {
            h = FieldValue::from_expr(height, design);
            p = FieldValue::from_expr(pitch, design);
            "height_pitch"
        }
        CoilSize::Spiral { revolutions, pitch } => {
            n = FieldValue::from_expr(revolutions, design);
            p = FieldValue::from_expr(pitch, design);
            "spiral"
        }
    };
    let handed = HANDS
        .iter()
        .find(|h| h.1 == c.left_handed)
        .map_or("ccw", |h| h.0);
    let section = SECTIONS
        .iter()
        .find(|s| s.1 == c.section)
        .map_or("circular", |s| s.0);
    let position = POSITIONS
        .iter()
        .find(|s| s.1 == c.position)
        .map_or("on_center", |s| s.0);
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == c.target.op)
        .map_or("new_body", |(id, _, _)| id);
    FieldValues::default()
        .with(PLANE, FieldValue::Choice(plane))
        .with(PLANE_REF, FieldValue::Selection(plane_ref))
        .with(OFFSET_X, FieldValue::from_expr(&c.frame.u, design))
        .with(OFFSET_Y, FieldValue::from_expr(&c.frame.v, design))
        .with(ROTATION, FieldValue::from_expr(&c.frame.angle, design))
        .with(DIAMETER, FieldValue::from_expr(&c.diameter, design))
        .with(TYPE, FieldValue::Choice(kind))
        .with(REVOLUTIONS, n)
        .with(HEIGHT, h)
        .with(PITCH, p)
        .with(HANDED, FieldValue::Choice(handed))
        .with(ANGLE, FieldValue::from_expr(&c.angle, design))
        .with(SECTION, FieldValue::Choice(section))
        .with(POSITION, FieldValue::Choice(position))
        .with(SECTION_SIZE, FieldValue::from_expr(&c.section_size, design))
        .with(OPERATION, FieldValue::Choice(op))
        .with(BODIES, bodies_value(&c.target.participants))
}

/// A coil with the dialog's defaults: Ø20, 5 revolutions, 20 mm high (pitch 4), a Ø2 circle.
pub(crate) fn default_coil(frame: PrimitiveFrame, target: OpTarget) -> Coil {
    Coil::new(
        frame,
        DEFAULT_DIAMETER,
        CoilSize::RevolutionsHeight {
            revolutions: inline(DEFAULT_REVOLUTIONS),
            height: inline(DEFAULT_HEIGHT),
        },
        DEFAULT_SECTION,
        target,
    )
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let c = default_coil(preselected_frame(init), preselected_target(init));
    values_of(&c, init.design)
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let c = f.as_any().downcast_ref::<Coil>()?;
    Some(values_of(c, design))
}

/// The option of `table` with id `id`, or an error under `key`.
fn pick<T: Copy>(
    v: &FieldValues,
    key: &'static str,
    default: &'static str,
    table: &[(&'static str, T, &str, &[u8])],
    errs: &mut FieldErrors,
) -> Option<T> {
    let id = take_choice(v, key, default, errs);
    let found = table.iter().find(|o| o.0 == id).map(|o| o.1);
    if found.is_none() {
        errs.0
            .push((FieldKey(key), format!("unknown option `{id}`")));
    }
    found
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let plane = read_axis(v, PLANE, PLANE_REF, "xy")
        .map_err(|e| errs.0.push(e))
        .ok();
    let u = take_expr(v, OFFSET_X, &mut errs);
    let v_ = take_expr(v, OFFSET_Y, &mut errs);
    let rotation = take_expr(v, ROTATION, &mut errs);
    let diameter = take_expr(v, DIAMETER, &mut errs);
    let kind = take_choice(v, TYPE, "rev_height", &mut errs);
    let mut size_expr = |key| take_expr(v, key, &mut errs);
    let size = match kind {
        "rev_height" => {
            size_expr(REVOLUTIONS)
                .zip(size_expr(HEIGHT))
                .map(|(revolutions, height)| CoilSize::RevolutionsHeight {
                    revolutions,
                    height,
                })
        }
        "rev_pitch" => size_expr(REVOLUTIONS)
            .zip(size_expr(PITCH))
            .map(|(revolutions, pitch)| CoilSize::RevolutionsPitch { revolutions, pitch }),
        "height_pitch" => size_expr(HEIGHT)
            .zip(size_expr(PITCH))
            .map(|(height, pitch)| CoilSize::HeightPitch { height, pitch }),
        "spiral" => size_expr(REVOLUTIONS)
            .zip(size_expr(PITCH))
            .map(|(revolutions, pitch)| CoilSize::Spiral { revolutions, pitch }),
        other => {
            errs.0
                .push((FieldKey(TYPE), format!("unknown coil type `{other}`")));
            None
        }
    };
    let left_handed = pick(v, HANDED, "ccw", &HANDS, &mut errs);
    let angle = take_expr(v, ANGLE, &mut errs);
    let section = pick(v, SECTION, "circular", &SECTIONS, &mut errs);
    let position = pick(v, POSITION, "on_center", &POSITIONS, &mut errs);
    let section_size = take_expr(v, SECTION_SIZE, &mut errs);
    let id = take_choice(v, OPERATION, "new_body", &mut errs);
    let op = op_of(id);
    if op.is_none() {
        errs.0
            .push((FieldKey(OPERATION), format!("unknown operation `{id}`")));
    }
    let participants = body_ids(v, BODIES, &mut errs);
    let frame = match (plane, u, v_, rotation) {
        (Some(plane), Some(u), Some(v), Some(angle)) => Some(PrimitiveFrame { plane, u, v, angle }),
        _ => None,
    };
    match (
        frame,
        diameter,
        size,
        left_handed,
        angle,
        section,
        position,
        section_size,
        op,
    ) {
        (
            Some(frame),
            Some(diameter),
            Some(size),
            Some(left_handed),
            Some(angle),
            Some(section),
            Some(position),
            Some(section_size),
            Some(op),
        ) if errs.is_empty() => Ok(FeatureBox::new(Coil {
            frame,
            diameter,
            size,
            angle,
            left_handed,
            section,
            section_size,
            position,
            target: OpTarget { op, participants },
        })),
        _ => Err(errs),
    }
}

// ---- manipulator anchors --------------------------------------------------------------------

/// A diameter arrow across the base circle (its tip on the coil's start) and a height arrow up
/// the axis when the type has a height.
fn anchors(f: &dyn Feature, design: &Design, eval: &Evaluated) -> Vec<ManipAnchor> {
    let build = || {
        let c = f.as_any().downcast_ref::<Coil>()?;
        let p = frame_of(&c.frame, design, eval)?;
        let d = value(design, &c.diameter, Dim::LENGTH)?;
        let x = p.x.get();
        let mut v = vec![arrow(DIAMETER, p.origin - x * (d / 2.0), x)];
        if matches!(
            c.size,
            CoilSize::RevolutionsHeight { .. } | CoilSize::HeightPitch { .. }
        ) {
            v.push(arrow(HEIGHT, p.origin, p.normal.get()));
        }
        Some(v)
    };
    build().unwrap_or_default()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.coil",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 44,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["coil", "spring", "helix", "spiral", "thread", "primitive"],
        },
        new_component: Some(new_component_of),
    }
}
