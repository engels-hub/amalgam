//! The `solid.sweep` dialog: profiles, path, chain selection, the sweep type with its rail or
//! guide surface, distance, taper, twist, orientation and operation. Fields that only apply to
//! another sweep type are hidden or disabled.

use std::sync::OnceLock;

use amg_doc::{BodyId, Design, Dim, EntityRef, Evaluated, Feature, FeatureBox, TopoKind};

use super::{RailScaling, Sweep, SweepMode, SweepOrientation};
use crate::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors, FieldKey,
    FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor,
};
use crate::solid::common::OpTarget;
use crate::solid::extrude::dialog::{
    OPS, choice, expr, is, new_component_of, op_of, op_options, take_choice, take_expr,
    uses_participants,
};

const PROFILES: &str = "profiles";
const PATH: &str = "path";
const CHAIN: &str = "chain";
const MODE: &str = "mode";
const RAIL: &str = "rail";
const SCALING: &str = "scaling";
const FACES: &str = "faces";
const DISTANCE: &str = "distance";
const TAPER: &str = "taper";
const TWIST: &str = "twist";
const ORIENTATION: &str = "orientation";
const OPERATION: &str = "operation";
const BODIES: &str = "bodies";

// Option labels differ from every field label (the UI harness finds fields by label).
const MODES: [(&str, &str); 3] = [
    ("path", "Single path"),
    ("guide_rail", "Path and guide rail"),
    ("guide_surface", "Path and guide surface"),
];
const SCALINGS: [(&str, RailScaling, &str); 3] = [
    ("none", RailScaling::None, "No scaling"),
    ("scale", RailScaling::Scale, "Scale"),
    ("stretch", RailScaling::Stretch, "Stretch"),
];
const ORIENTATIONS: [(&str, SweepOrientation, &str); 2] = [
    (
        "perpendicular",
        SweepOrientation::Perpendicular,
        "Perpendicular",
    ),
    ("parallel", SweepOrientation::Parallel, "Parallel"),
];

fn curves(key: &'static str, label: &str) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Selection {
            filter: EntityFilter::SKETCH_CURVE | EntityFilter::EDGE,
            min: 1,
            max: None,
        },
    )
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut profiles = FieldSpec::new(
            PROFILES,
            "Profiles",
            FieldKind::Selection {
                filter: EntityFilter::PROFILE | EntityFilter::PLANAR_FACE,
                min: 1,
                max: None,
            },
        );
        profiles.tooltip = Some("Sketch profiles or planar faces to sweep.".into());
        let mut path = curves(PATH, "Path");
        path.tooltip = Some("Sketch curves or edges the profile follows.".into());
        let mut chain = FieldSpec::new(CHAIN, "Chain selection", FieldKind::Bool);
        chain.tooltip =
            Some("Also take the connected sketch curves or tangent edges of the picks.".into());
        let mode = choice(MODE, "Sweep type", &MODES);
        let mut rail = curves(RAIL, "Guide rail");
        rail.visible_if = Some(is(MODE, "guide_rail"));
        let scalings: Vec<(&'static str, &str)> =
            SCALINGS.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut scaling = choice(SCALING, "Profile scaling", &scalings);
        scaling.visible_if = Some(is(MODE, "guide_rail"));
        let mut faces = FieldSpec::new(
            FACES,
            "Guide faces",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::PLANAR_FACE,
                min: 1,
                max: None,
            },
        );
        faces.tooltip = Some("The profile stays normal to these faces.".into());
        faces.visible_if = Some(is(MODE, "guide_surface"));
        let mut distance = expr(DISTANCE, "Distance", Dim::NONE, "1");
        distance.tooltip = Some("Fraction of the path, 0 to 1.".into());
        let mut taper = expr(TAPER, "Taper angle", Dim::ANGLE, "0 deg");
        taper.enabled_if = Some(is(MODE, "path"));
        let mut twist = expr(TWIST, "Twist angle", Dim::ANGLE, "0 deg");
        twist.enabled_if = Some(is(MODE, "path"));
        let orientations: Vec<(&'static str, &str)> =
            ORIENTATIONS.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut orientation = choice(ORIENTATION, "Orientation", &orientations);
        orientation.enabled_if = Some(is(MODE, "path"));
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
            kind: "solid.sweep",
            title: "Sweep".into(),
            help: Some("solid.sweep"),
            fields: vec![
                profiles,
                path,
                chain,
                mode,
                rail,
                scaling,
                faces,
                distance,
                taper,
                twist,
                orientation,
                operation,
                bodies,
            ],
        }
    })
}

fn values_of(s: &Sweep, design: &Design) -> FieldValues {
    let (mode, rail, scaling, faces) = match &s.mode {
        SweepMode::Path => ("path", Vec::new(), RailScaling::None, Vec::new()),
        SweepMode::GuideRail { rail, scaling } => {
            ("guide_rail", rail.clone(), *scaling, Vec::new())
        }
        SweepMode::GuideSurface { faces } => (
            "guide_surface",
            Vec::new(),
            RailScaling::None,
            faces.iter().cloned().map(EntityRef::Topo).collect(),
        ),
    };
    let scaling = SCALINGS
        .iter()
        .find(|(_, v, _)| *v == scaling)
        .map_or("none", |(id, _, _)| id);
    let orientation = ORIENTATIONS
        .iter()
        .find(|(_, v, _)| *v == s.orientation)
        .map_or("perpendicular", |(id, _, _)| id);
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == s.target.op)
        .map_or("new_body", |(id, _, _)| id);
    let bodies = s
        .target
        .participants
        .iter()
        .map(|b| EntityRef::Body(*b))
        .collect();
    FieldValues::default()
        .with(PROFILES, FieldValue::Selection(s.profiles.clone()))
        .with(PATH, FieldValue::Selection(s.path.clone()))
        .with(CHAIN, FieldValue::Bool(s.chain))
        .with(MODE, FieldValue::Choice(mode))
        .with(RAIL, FieldValue::Selection(rail))
        .with(SCALING, FieldValue::Choice(scaling))
        .with(FACES, FieldValue::Selection(faces))
        .with(DISTANCE, FieldValue::from_expr(&s.distance, design))
        .with(TAPER, FieldValue::from_expr(&s.taper, design))
        .with(TWIST, FieldValue::from_expr(&s.twist, design))
        .with(ORIENTATION, FieldValue::Choice(orientation))
        .with(OPERATION, FieldValue::Choice(op))
        .with(BODIES, FieldValue::Selection(bodies))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let picked = |want: fn(&EntityRef) -> bool| -> Vec<EntityRef> {
        init.preselection
            .iter()
            .filter(|e| want(e))
            .cloned()
            .collect()
    };
    let profiles = picked(|e| match e {
        EntityRef::Profile { .. } => true,
        EntityRef::Topo(t) => t.kind == TopoKind::Face,
        _ => false,
    });
    let path = picked(|e| match e {
        EntityRef::SketchCurve { .. } => true,
        EntityRef::Topo(t) => t.kind == TopoKind::Edge,
        _ => false,
    });
    values_of(
        &Sweep::along(profiles, path, OpTarget::default()),
        init.design,
    )
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let s = f.as_any().downcast_ref::<Sweep>()?;
    Some(values_of(s, design))
}

/// A non-empty selection, or an error under `key`.
fn some_of(
    v: &FieldValues,
    key: &'static str,
    missing: &str,
    errs: &mut FieldErrors,
) -> Vec<EntityRef> {
    match v.selection(key) {
        Ok([]) => {
            errs.0.push((FieldKey(key), missing.to_owned()));
            Vec::new()
        }
        Ok(s) => s.to_vec(),
        Err(e) => {
            errs.0.push(e);
            Vec::new()
        }
    }
}

fn build_mode(v: &FieldValues, errs: &mut FieldErrors) -> SweepMode {
    match take_choice(v, MODE, "path", errs) {
        "path" => SweepMode::Path,
        "guide_rail" => {
            let rail = some_of(v, RAIL, "select a guide rail", errs);
            let id = take_choice(v, SCALING, "none", errs);
            let scaling = SCALINGS.iter().find(|(s, _, _)| *s == id);
            if scaling.is_none() {
                errs.0
                    .push((FieldKey(SCALING), format!("unknown scaling `{id}`")));
            }
            SweepMode::GuideRail {
                rail,
                scaling: scaling.map_or(RailScaling::None, |s| s.1),
            }
        }
        "guide_surface" => {
            let mut faces = Vec::new();
            for r in some_of(v, FACES, "select the guide surface", errs) {
                match r {
                    EntityRef::Topo(t) if t.kind == TopoKind::Face => faces.push(t),
                    _ => errs.0.push((FieldKey(FACES), "select faces".into())),
                }
            }
            SweepMode::GuideSurface { faces }
        }
        other => {
            errs.0
                .push((FieldKey(MODE), format!("unknown sweep type `{other}`")));
            SweepMode::Path
        }
    }
}

fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut f = old
        .and_then(|o| o.as_any().downcast_ref::<Sweep>())
        .cloned()
        .unwrap_or_else(|| Sweep::along(Vec::new(), Vec::new(), OpTarget::default()));
    f.profiles = some_of(v, PROFILES, "select a profile", &mut errs);
    // An empty path is kept (the dialog opens without one); compute asks for it.
    match v.selection(PATH) {
        Ok(p) => f.path = p.to_vec(),
        Err(e) => errs.0.push(e),
    }
    match v.flag(CHAIN) {
        Ok(b) => f.chain = b,
        Err(e) => errs.0.push(e),
    }
    f.mode = build_mode(v, &mut errs);
    if let Some(e) = take_expr(v, DISTANCE, &mut errs) {
        f.distance = e;
    }
    if let Some(e) = take_expr(v, TAPER, &mut errs) {
        f.taper = e;
    }
    if let Some(e) = take_expr(v, TWIST, &mut errs) {
        f.twist = e;
    }
    let id = take_choice(v, ORIENTATION, "perpendicular", &mut errs);
    match ORIENTATIONS.iter().find(|(o, _, _)| *o == id) {
        Some(o) => f.orientation = o.1,
        None => errs
            .0
            .push((FieldKey(ORIENTATION), format!("unknown orientation `{id}`"))),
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

/// No manipulators yet (the distance is a fraction; UI-06).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.sweep",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 30,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["sweep", "path", "rail", "twist", "taper", "pipe"],
        },
        new_component: Some(new_component_of),
    }
}
