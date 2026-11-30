//! The `solid.loft` dialog (Fusion's Loft): the profile list (one section per pick, in pick
//! order), the guide type with its rails or centerline, start and end conditions with their
//! angle and weight, closed, ruled, tangent-edge merging, operation. User mapping points and
//! extra chain curves are kept from the edited feature (no widget yet). While the dialog is
//! open the viewport shows S20's correspondence lines and the dialog the twist per gap
//! ([`GuideRegistration`]).

use std::sync::OnceLock;

use amg_doc::{
    BodyId, ComponentId, ComputeMode, Design, Dim, EntityRef, Evaluated, Feature, FeatureBox,
    FeatureId, RecomputeCtx, TopoKind,
};

use super::{Loft, LoftEnd, LoftGuide, LoftSection, inline, warning_message};
use crate::dialog::{
    CommandMeta, Condition, DialogGuides, DialogInit, DialogRegistration, DialogSchema,
    EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
    GuideRegistration, ManipAnchor,
};
use crate::solid::common::OpTarget;
use crate::solid::extrude::dialog::{
    OPS, choice, expr, is, new_component_of, not, op_of, op_options, take_choice, take_expr,
    uses_participants,
};

const PROFILES: &str = "profiles";
const GUIDE: &str = "guide";
const RAILS: &str = "rails";
const CENTERLINE: &str = "centerline";
const START: &str = "start";
const START_ANGLE: &str = "start_angle";
const START_WEIGHT: &str = "start_weight";
const END: &str = "end";
const END_ANGLE: &str = "end_angle";
const END_WEIGHT: &str = "end_weight";
const CLOSED: &str = "closed";
const RULED: &str = "ruled";
const MERGE: &str = "merge_tangent_edges";
const OPERATION: &str = "operation";
const BODIES: &str = "bodies";

/// The id of a feature not yet in the timeline (the guides' recompute context).
const PENDING: FeatureId = FeatureId(u64::MAX);

// Option labels differ from every field label (the UI harness finds fields by label).
const GUIDES: [(&str, &str); 3] = [
    ("none", "No guide"),
    ("rails", "Guide rails"),
    ("centerline", "Guide centerline"),
];
const ENDS: [(&str, &str); 5] = [
    ("free", "Free"),
    ("direction", "Direction"),
    ("tangent", "Tangent (G1)"),
    ("smooth", "Smooth (G2)"),
    ("point_tangent", "Point tangent"),
];
const DEFAULT_WEIGHT: &str = "1";
const DEFAULT_ANGLE: &str = "0 deg";

fn curves(key: &'static str, label: &str, min: u32) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Selection {
            filter: EntityFilter::SKETCH_CURVE | EntityFilter::EDGE,
            min,
            max: None,
        },
    )
}

/// The condition chooser of one end and its angle and weight.
fn end_fields(
    key: &'static str,
    angle: &'static str,
    weight: &'static str,
    label: &str,
) -> [FieldSpec; 3] {
    let open = Condition::Is(FieldKey(CLOSED), FieldValue::Bool(false));
    let mut c = choice(key, &format!("{label} condition"), &ENDS);
    c.tooltip = Some(format!(
        "How the loft leaves the {} section: free, at an angle to its normal, tangent (G1) or \
         smooth (G2) to the body face it borders, or a dome at a point.",
        label.to_lowercase()
    ));
    c.enabled_if = Some(open.clone());
    let mut a = expr(angle, &format!("{label} angle"), Dim::ANGLE, DEFAULT_ANGLE);
    a.visible_if = Some(is(key, "direction"));
    a.tooltip = Some("Angle to the section normal.".into());
    let mut w = expr(
        weight,
        &format!("{label} weight"),
        Dim::NONE,
        DEFAULT_WEIGHT,
    );
    w.visible_if = Some(not(is(key, "free")));
    w.enabled_if = Some(open);
    w.tooltip = Some("How far the condition reaches into the loft (> 0).".into());
    [c, a, w]
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut profiles = FieldSpec::new(
            PROFILES,
            "Profiles",
            FieldKind::Selection {
                filter: EntityFilter::PROFILE
                    | EntityFilter::FACE
                    | EntityFilter::SKETCH_CURVE
                    | EntityFilter::EDGE
                    | EntityFilter::SKETCH_POINT
                    | EntityFilter::VERTEX,
                min: 2,
                max: None,
            },
        );
        profiles.tooltip = Some(
            "The sections in order: profiles, faces, sketch curves or edges (each pick takes its \
             connected chain), or a point first or last."
                .into(),
        );
        let mut guide = choice(GUIDE, "Guide type", &GUIDES);
        guide.tooltip = Some("Shape the loft with rails or orient it along a centerline.".into());
        let mut rails = curves(RAILS, "Rails", 1);
        rails.tooltip = Some("Each pick is one rail; it must touch every section.".into());
        rails.visible_if = Some(is(GUIDE, "rails"));
        let mut centerline = curves(CENTERLINE, "Centerline", 1);
        centerline.tooltip = Some("The sections stay normal to this curve.".into());
        centerline.visible_if = Some(is(GUIDE, "centerline"));
        let [start, start_angle, start_weight] =
            end_fields(START, START_ANGLE, START_WEIGHT, "Start");
        let [end, end_angle, end_weight] = end_fields(END, END_ANGLE, END_WEIGHT, "End");
        let mut closed = FieldSpec::new(CLOSED, "Closed", FieldKind::Bool);
        closed.tooltip = Some("Loop back from the last section to the first.".into());
        let mut ruled = FieldSpec::new(RULED, "Ruled", FieldKind::Bool);
        ruled.tooltip = Some("Straight between neighbouring sections.".into());
        let mut merge = FieldSpec::new(MERGE, "Merge tangent edges", FieldKind::Bool);
        merge.tooltip =
            Some("Tangent edges of a section give one face instead of one face each.".into());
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
            kind: "solid.loft",
            title: "Loft".into(),
            help: Some("solid.loft"),
            fields: vec![
                profiles,
                guide,
                rails,
                centerline,
                start,
                start_angle,
                start_weight,
                end,
                end_angle,
                end_weight,
                closed,
                ruled,
                merge,
                operation,
                bodies,
            ],
        }
    })
}

/// The choice id, angle and weight of an end condition.
fn end_values(e: &LoftEnd) -> (&'static str, Option<&amg_doc::Expr>, Option<&amg_doc::Expr>) {
    match e {
        LoftEnd::Free => ("free", None, None),
        LoftEnd::Direction { angle, weight } => ("direction", Some(angle), Some(weight)),
        LoftEnd::Tangent { weight } => ("tangent", None, Some(weight)),
        LoftEnd::Smooth { weight } => ("smooth", None, Some(weight)),
        LoftEnd::PointTangent { weight } => ("point_tangent", None, Some(weight)),
    }
}

fn values_of(l: &Loft, design: &Design) -> FieldValues {
    let (guide, rails, centerline) = match &l.guide {
        LoftGuide::None => ("none", Vec::new(), Vec::new()),
        // One pick per rail: the head of each rail's curve list (chain selection grows it).
        LoftGuide::Rails(r) => (
            "rails",
            r.iter().filter_map(|c| c.first().cloned()).collect(),
            Vec::new(),
        ),
        LoftGuide::Centerline { path } => ("centerline", Vec::new(), path.clone()),
    };
    let free = LoftEnd::Free;
    let first = l.sections.first().map_or(&free, |s| &s.end);
    let last = if l.sections.len() > 1 {
        l.sections.last().map_or(&free, |s| &s.end)
    } else {
        &free
    };
    let angle = |e: Option<&amg_doc::Expr>| match e {
        Some(e) => FieldValue::from_expr(e, design),
        None => FieldValue::expr(DEFAULT_ANGLE),
    };
    let weight = |e: Option<&amg_doc::Expr>| match e {
        Some(e) => FieldValue::from_expr(e, design),
        None => FieldValue::expr(DEFAULT_WEIGHT),
    };
    let (s, sa, sw) = end_values(first);
    let (e, ea, ew) = end_values(last);
    let op = OPS
        .iter()
        .find(|(_, o, _)| *o == l.target.op)
        .map_or("new_body", |(id, _, _)| id);
    let bodies = l
        .target
        .participants
        .iter()
        .map(|b| EntityRef::Body(*b))
        .collect();
    FieldValues::default()
        .with(
            PROFILES,
            FieldValue::Selection(l.sections.iter().map(|s| s.entity.clone()).collect()),
        )
        .with(GUIDE, FieldValue::Choice(guide))
        .with(RAILS, FieldValue::Selection(rails))
        .with(CENTERLINE, FieldValue::Selection(centerline))
        .with(START, FieldValue::Choice(s))
        .with(START_ANGLE, angle(sa))
        .with(START_WEIGHT, weight(sw))
        .with(END, FieldValue::Choice(e))
        .with(END_ANGLE, angle(ea))
        .with(END_WEIGHT, weight(ew))
        .with(CLOSED, FieldValue::Bool(l.closed))
        .with(RULED, FieldValue::Bool(l.ruled))
        .with(MERGE, FieldValue::Bool(l.merge_tangent_edges))
        .with(OPERATION, FieldValue::Choice(op))
        .with(BODIES, FieldValue::Selection(bodies))
}

/// Whether `e` can be a section.
fn is_section(e: &EntityRef) -> bool {
    match e {
        EntityRef::Profile { .. }
        | EntityRef::SketchCurve { .. }
        | EntityRef::SketchPoint { .. } => true,
        EntityRef::Topo(t) => matches!(t.kind, TopoKind::Face | TopoKind::Edge | TopoKind::Vertex),
        _ => false,
    }
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let sections = init
        .preselection
        .iter()
        .filter(|e| is_section(e))
        .cloned()
        .collect();
    values_of(&Loft::through(sections, OpTarget::default()), init.design)
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let l = f.as_any().downcast_ref::<Loft>()?;
    Some(values_of(l, design))
}

fn take_end(
    v: &FieldValues,
    key: &'static str,
    angle: &'static str,
    weight: &'static str,
    errs: &mut FieldErrors,
) -> LoftEnd {
    let id = take_choice(v, key, "free", errs);
    let w = |errs: &mut FieldErrors| {
        take_expr(v, weight, errs).unwrap_or_else(|| inline(DEFAULT_WEIGHT))
    };
    match id {
        "free" => LoftEnd::Free,
        "direction" => LoftEnd::Direction {
            angle: take_expr(v, angle, errs).unwrap_or_else(|| inline(DEFAULT_ANGLE)),
            weight: w(errs),
        },
        "tangent" => LoftEnd::Tangent { weight: w(errs) },
        "smooth" => LoftEnd::Smooth { weight: w(errs) },
        "point_tangent" => LoftEnd::PointTangent { weight: w(errs) },
        other => {
            errs.0
                .push((FieldKey(key), format!("unknown end condition `{other}`")));
            LoftEnd::Free
        }
    }
}

fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let old = old.and_then(|o| o.as_any().downcast_ref::<Loft>());
    let mut f = old
        .cloned()
        .unwrap_or_else(|| Loft::through(Vec::new(), OpTarget::default()));
    let picks: Vec<EntityRef> = match v.selection(PROFILES) {
        Ok(s) => s.to_vec(),
        Err(e) => {
            errs.0.push(e);
            Vec::new()
        }
    };
    // Fewer than two picks are valid data (the defaults of a partial preselection); the
    // field's `min: 2` keeps OK disabled and compute asks for the rest.
    // Keep each section's extra chain curves when its pick is unchanged.
    f.sections = picks
        .into_iter()
        .map(|entity| {
            let more = old
                .and_then(|o| o.sections.iter().find(|s| s.entity == entity))
                .map(|s| s.more.clone())
                .unwrap_or_default();
            LoftSection {
                entity,
                more,
                end: LoftEnd::Free,
            }
        })
        .collect();
    match v.flag(CLOSED) {
        Ok(b) => f.closed = b,
        Err(e) => errs.0.push(e),
    }
    let start = take_end(v, START, START_ANGLE, START_WEIGHT, &mut errs);
    let end = take_end(v, END, END_ANGLE, END_WEIGHT, &mut errs);
    if !f.closed {
        let n = f.sections.len();
        if let Some(s) = f.sections.first_mut() {
            s.end = start;
        }
        if n > 1
            && let Some(s) = f.sections.last_mut()
        {
            s.end = end;
        }
    }
    let list = |key: &'static str, errs: &mut FieldErrors| -> Vec<EntityRef> {
        match v.selection(key) {
            Ok([]) => {
                errs.0.push((FieldKey(key), "select the curve".into()));
                Vec::new()
            }
            Ok(s) => s.to_vec(),
            Err(e) => {
                errs.0.push(e);
                Vec::new()
            }
        }
    };
    f.guide = match take_choice(v, GUIDE, "none", &mut errs) {
        "none" => LoftGuide::None,
        "rails" => {
            let picks = list(RAILS, &mut errs);
            // A rail of the edited feature keeps its curves when its head is still picked.
            let kept: Vec<Vec<EntityRef>> = picks
                .into_iter()
                .map(|head| {
                    if let Some(LoftGuide::Rails(r)) = old.map(|o| &o.guide)
                        && let Some(c) = r.iter().find(|c| c.first() == Some(&head))
                    {
                        return c.clone();
                    }
                    vec![head]
                })
                .collect();
            LoftGuide::Rails(kept)
        }
        "centerline" => LoftGuide::Centerline {
            path: list(CENTERLINE, &mut errs),
        },
        other => {
            errs.0
                .push((FieldKey(GUIDE), format!("unknown guide type `{other}`")));
            LoftGuide::None
        }
    };
    match v.flag(RULED) {
        Ok(b) => f.ruled = b,
        Err(e) => errs.0.push(e),
    }
    match v.flag(MERGE) {
        Ok(b) => f.merge_tangent_edges = b,
        Err(e) => errs.0.push(e),
    }
    // Mapping points stay valid only for the same sections.
    if old.is_some_and(|o| {
        o.sections
            .iter()
            .map(|s| &s.entity)
            .ne(f.sections.iter().map(|s| &s.entity))
    }) {
        f.mapping.clear();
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

/// No manipulators (UI-06; weights are typed).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

/// The live correspondence lines of the loft (S20 `prepare`), the twist per gap and the
/// warnings; a section problem as a note.
pub fn guides(
    f: &dyn Feature,
    design: &Design,
    eval: &Evaluated,
    context: ComponentId,
) -> DialogGuides {
    let Some(l) = f.as_any().downcast_ref::<Loft>() else {
        return DialogGuides::default();
    };
    let ctx = RecomputeCtx::new(design, eval, PENDING, context, ComputeMode::Preview);
    match l.correspondence(&ctx) {
        Ok(d) => {
            let mut notes: Vec<String> = d
                .twist_deg
                .iter()
                .enumerate()
                .map(|(g, t)| {
                    let n = l.sections.len().max(1);
                    format!("Twist {} → {}: {t:.1}°", g + 1, (g + 1) % n + 1)
                })
                .collect();
            notes.extend(d.warnings.iter().map(warning_message));
            DialogGuides {
                lines: d.correspondence.into_iter().flatten().collect(),
                points: d.self_interference,
                notes,
            }
        }
        Err(e) => DialogGuides {
            notes: vec![e.to_string()],
            ..DialogGuides::default()
        },
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.loft",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 35,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["loft", "blend", "transition", "sections", "rails", "skin"],
        },
        new_component: Some(new_component_of),
    }
}

inventory::submit! {
    GuideRegistration { kind: "solid.loft", guides }
}
