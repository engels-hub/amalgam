//! The `solid.rib` and `solid.web` dialogs (Fusion's Rib and Web): the curves, the rib
//! direction (rib only), thickness and thickness options, depth options with the depth, flip
//! and the bodies the rib meets (empty = all bodies).

use std::sync::OnceLock;

use amg_doc::{BodyId, Design, Dim, EntityRef, Evaluated, Expr, ExprSrc, Feature, FeatureBox};

use super::{Rib, RibDepth, RibMode, Web};
use crate::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors, FieldKey,
    FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor, ManipKind,
};
use crate::solid::extent::ThinSide;
use crate::solid::extrude::dialog::{choice, expr, is, take_choice, take_expr};

const CURVES: &str = "curves";
const MODE: &str = "mode";
const THICKNESS: &str = "thickness";
const SIDE: &str = "side";
const DEPTH_TYPE: &str = "depth_type";
const DEPTH: &str = "depth";
const FLIP: &str = "flip";
const BODIES: &str = "bodies";

const DEFAULT_THICKNESS: &str = "2 mm";
const DEFAULT_DEPTH: &str = "10 mm";

// Option labels differ from every field label (the UI harness finds fields by label).
const MODES: [(&str, RibMode, &str); 2] = [
    ("normal", RibMode::NormalToSketch, "Normal to sketch"),
    ("parallel", RibMode::ParallelToSketch, "Parallel to sketch"),
];
const SIDES: [(&str, ThinSide, &str); 3] = [
    ("center", ThinSide::Center, "Symmetric"),
    ("side1", ThinSide::Side1, "One side"),
    ("side2", ThinSide::Side2, "Other side"),
];
const DEPTHS: [(&str, &str); 2] = [("to_next", "To next"), ("distance", "Distance")];

fn options<T>(v: &[(&'static str, T, &'static str)]) -> Vec<(&'static str, &'static str)> {
    v.iter().map(|(id, _, l)| (*id, *l)).collect()
}

/// The fields of either dialog; `rib` adds the direction chooser.
fn fields(rib: bool) -> Vec<FieldSpec> {
    let what = if rib { "rib" } else { "web" };
    let mut curves = FieldSpec::new(
        CURVES,
        "Curves",
        FieldKind::Selection {
            filter: EntityFilter::SKETCH_CURVE,
            min: 1,
            max: None,
        },
    );
    curves.tooltip = Some(if rib {
        "Open sketch curves. Free ends are extended until they meet the body.".into()
    } else {
        "Open sketch curves that cross or meet; each one becomes a wall, free ends are \
         extended until they meet the body."
            .into()
    });
    let mut mode = choice(MODE, "Rib direction", &options(&MODES));
    mode.tooltip = Some(
        "Normal to sketch: the curves are thickened in the sketch and the rib grows along the \
         sketch normal. Parallel to sketch: the rib grows in the sketch plane from straight \
         lines, its thickness along the normal."
            .into(),
    );
    let mut thickness = expr(THICKNESS, "Thickness", Dim::LENGTH, DEFAULT_THICKNESS);
    thickness.tooltip = Some(format!("Wall thickness of the {what}."));
    let mut side = choice(SIDE, "Thickness options", &options(&SIDES));
    side.tooltip = Some(
        "Symmetric about the curve (or sketch plane), or all of it to one side or the other."
            .into(),
    );
    let mut depth_type = choice(DEPTH_TYPE, "Depth options", &DEPTHS);
    depth_type.tooltip = Some(format!(
        "To next fills the {what} until the body closes it; Distance stops it at a depth."
    ));
    let mut depth = expr(DEPTH, "Depth", Dim::LENGTH, DEFAULT_DEPTH);
    depth.visible_if = Some(is(DEPTH_TYPE, "distance"));
    depth.manipulator = Some(ManipKind::Distance);
    depth.tooltip = Some("How far from the curves.".into());
    let mut flip = FieldSpec::new(FLIP, "Flip direction", FieldKind::Bool);
    flip.tooltip = Some(format!(
        "Grow the {what} the other way (it goes towards the body by default)."
    ));
    let mut bodies = FieldSpec::new(
        BODIES,
        "Bodies",
        FieldKind::Selection {
            filter: EntityFilter::BODY,
            min: 0,
            max: None,
        },
    );
    bodies.tooltip = Some(format!(
        "The bodies the {what} meets and joins; none selected means every body."
    ));
    let mut v = vec![curves];
    if rib {
        v.push(mode);
    }
    v.extend([thickness, side, depth_type, depth, flip, bodies]);
    v
}

fn rib_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.rib",
        title: "Rib".into(),
        help: Some("solid.rib"),
        fields: fields(true),
    })
}

fn web_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.web",
        title: "Web".into(),
        help: Some("solid.web"),
        fields: fields(false),
    })
}

/// The values both dialogs share.
#[allow(
    clippy::too_many_arguments,
    reason = "the shared fields of two feature types"
)]
fn common_values(
    curves: &[EntityRef],
    thickness: &Expr,
    side: ThinSide,
    depth: &RibDepth,
    flip: bool,
    participants: &[BodyId],
    design: &Design,
) -> FieldValues {
    let side = SIDES
        .iter()
        .find(|(_, s, _)| *s == side)
        .map_or("center", |(id, _, _)| id);
    let (depth_type, d) = match depth {
        RibDepth::ToNext => ("to_next", FieldValue::expr(DEFAULT_DEPTH)),
        RibDepth::Distance(e) => ("distance", FieldValue::from_expr(e, design)),
    };
    FieldValues::default()
        .with(CURVES, FieldValue::Selection(curves.to_vec()))
        .with(THICKNESS, FieldValue::from_expr(thickness, design))
        .with(SIDE, FieldValue::Choice(side))
        .with(DEPTH_TYPE, FieldValue::Choice(depth_type))
        .with(DEPTH, d)
        .with(FLIP, FieldValue::Bool(flip))
        .with(
            BODIES,
            FieldValue::Selection(participants.iter().map(|b| EntityRef::Body(*b)).collect()),
        )
}

fn rib_values(r: &Rib, design: &Design) -> FieldValues {
    let mode = MODES
        .iter()
        .find(|(_, m, _)| *m == r.mode)
        .map_or("normal", |(id, _, _)| id);
    common_values(
        &r.curves,
        &r.thickness,
        r.side,
        &r.depth,
        r.flip,
        &r.participants,
        design,
    )
    .with(MODE, FieldValue::Choice(mode))
}

fn web_values(w: &Web, design: &Design) -> FieldValues {
    common_values(
        &w.curves,
        &w.thickness,
        w.side,
        &w.depth,
        w.flip,
        &w.participants,
        design,
    )
}

fn preselected_curves(init: &DialogInit<'_>) -> Vec<EntityRef> {
    init.preselection
        .iter()
        .filter(|e| matches!(e, EntityRef::SketchCurve { .. }))
        .cloned()
        .collect()
}

fn rib_defaults(init: &DialogInit<'_>) -> FieldValues {
    rib_values(
        &Rib::new(preselected_curves(init), DEFAULT_THICKNESS),
        init.design,
    )
}

fn web_defaults(init: &DialogInit<'_>) -> FieldValues {
    web_values(
        &Web::new(preselected_curves(init), DEFAULT_THICKNESS),
        init.design,
    )
}

fn rib_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    f.as_any()
        .downcast_ref::<Rib>()
        .map(|r| rib_values(r, design))
}

fn web_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    f.as_any()
        .downcast_ref::<Web>()
        .map(|w| web_values(w, design))
}

/// The fields both dialogs share.
struct Common {
    curves: Vec<EntityRef>,
    thickness: Expr,
    side: ThinSide,
    depth: RibDepth,
    flip: bool,
    participants: Vec<BodyId>,
}

fn take_common(v: &FieldValues, errs: &mut FieldErrors) -> Common {
    let curves = match v.selection(CURVES) {
        Ok(s) => {
            if s.iter()
                .any(|e| !matches!(e, EntityRef::SketchCurve { .. }))
            {
                errs.0
                    .push((FieldKey(CURVES), "select open sketch curves".into()));
            }
            s.to_vec()
        }
        Err(e) => {
            errs.0.push(e);
            Vec::new()
        }
    };
    let thickness = take_expr(v, THICKNESS, errs)
        .unwrap_or_else(|| Expr::Inline(ExprSrc(DEFAULT_THICKNESS.to_owned())));
    let id = take_choice(v, SIDE, "center", errs);
    let side = match SIDES.iter().find(|(s, _, _)| *s == id) {
        Some((_, s, _)) => *s,
        None => {
            errs.0
                .push((FieldKey(SIDE), format!("unknown side `{id}`")));
            ThinSide::Center
        }
    };
    let depth = match take_choice(v, DEPTH_TYPE, "to_next", errs) {
        "to_next" => RibDepth::ToNext,
        "distance" => RibDepth::Distance(
            take_expr(v, DEPTH, errs)
                .unwrap_or_else(|| Expr::Inline(ExprSrc(DEFAULT_DEPTH.to_owned()))),
        ),
        other => {
            errs.0.push((
                FieldKey(DEPTH_TYPE),
                format!("unknown depth option `{other}`"),
            ));
            RibDepth::ToNext
        }
    };
    let flip = v.flag(FLIP).unwrap_or_else(|e| {
        errs.0.push(e);
        false
    });
    let mut participants = Vec::new();
    match v.selection(BODIES) {
        Ok(b) => {
            for e in b {
                match e {
                    EntityRef::Body(id) => participants.push(*id),
                    _ => errs.0.push((FieldKey(BODIES), "select bodies".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    Common {
        curves,
        thickness,
        side,
        depth,
        flip,
        participants,
    }
}

fn rib_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let c = take_common(v, &mut errs);
    let id = take_choice(v, MODE, "normal", &mut errs);
    let mode = match MODES.iter().find(|(m, _, _)| *m == id) {
        Some((_, m, _)) => *m,
        None => {
            errs.0
                .push((FieldKey(MODE), format!("unknown rib direction `{id}`")));
            RibMode::NormalToSketch
        }
    };
    if !errs.is_empty() {
        return Err(errs);
    }
    Ok(FeatureBox::new(Rib {
        curves: c.curves,
        thickness: c.thickness,
        side: c.side,
        depth: c.depth,
        mode,
        flip: c.flip,
        participants: c.participants,
    }))
}

fn web_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let c = take_common(v, &mut errs);
    if !errs.is_empty() {
        return Err(errs);
    }
    Ok(FeatureBox::new(Web {
        curves: c.curves,
        thickness: c.thickness,
        side: c.side,
        depth: c.depth,
        flip: c.flip,
        participants: c.participants,
    }))
}

/// No manipulators yet (UI-06: a depth arrow needs the direction the compute picked).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.rib",
        schema: rib_schema,
        defaults: rib_defaults,
        read: rib_read,
        build: rib_build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 40,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["rib", "gusset", "stiffener", "support", "wall"],
        },
        new_component: None,
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.web",
        schema: web_schema,
        defaults: web_defaults,
        read: web_read,
        build: web_build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 41,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["web", "ribs", "grid", "network", "stiffener", "honeycomb"],
        },
        new_component: None,
    }
}
