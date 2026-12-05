//! The `solid.hole` dialog (Fusion's Hole): placement (from sketch points, a single hole on a
//! face at two edge distances, at a point), extents (distance, to an object, all), flip, hole
//! type and tap type as icon rows, drill point, the diameter or the thread (type, size, class,
//! fit, modeled, tap depth), the print clearance and the bodies to cut.

use std::sync::OnceLock;

use amg_doc::{
    BodyId, Design, Dim, EntityRef, Evaluated, Expr, ExprSrc, Feature, FeatureBox, TopoRef,
};

use super::{DrillPoint, Fit, Hole, HolePlacement, HoleType, TapType};
use crate::construct::RefInput;
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogInit, DialogRegistration,
    DialogSchema, EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue,
    FieldValues, ManipAnchor, ManipKind,
};
use crate::solid::extent::Extent;
use crate::solid::extrude::dialog::{
    choice, expr, is, not, one_ref, take_choice, take_expr, target_filter,
};
use crate::solid::standards::{
    self, INTERNAL_CLASSES, ThreadSize, ThreadStandard, UNIFIED_INTERNAL_CLASSES,
};

const PLACEMENT: &str = "placement";
const POINTS: &str = "points";
const FACE: &str = "face";
const REF1: &str = "ref1";
const DIST1: &str = "dist1";
const REF2: &str = "ref2";
const DIST2: &str = "dist2";
const POINT: &str = "point";
const DIRECTION: &str = "direction";
const EXTENT: &str = "extent";
const DEPTH: &str = "depth";
const TARGET: &str = "target";
const OFFSET: &str = "offset";
const FLIP: &str = "flip";
const HOLE_TYPE: &str = "hole_type";
const CB_DIAMETER: &str = "cbore_diameter";
const CB_DEPTH: &str = "cbore_depth";
const CS_DIAMETER: &str = "csink_diameter";
const CS_ANGLE: &str = "csink_angle";
const TAP: &str = "tap";
const DRILL: &str = "drill_point";
const DRILL_ANGLE: &str = "drill_angle";
const DIAMETER: &str = "diameter";
const THREAD_TYPE: &str = "thread_type";
const SIZE: &str = "size";
const SIZE_FINE: &str = "size_fine";
const SIZE_UNC: &str = "size_unc";
const SIZE_UNF: &str = "size_unf";
const CLASS: &str = "class";
const CLASS_UNIFIED: &str = "class_unified";
const FIT: &str = "fit";
const MODELED: &str = "modeled";
const FULL: &str = "full_thread";
const TAP_DEPTH: &str = "thread_depth";
const CLEARANCE: &str = "clearance";
const BODIES: &str = "bodies";

const DEFAULT_DIAMETER: &str = "5 mm";
const DEFAULT_DEPTH: &str = "10 mm";
const DEFAULT_SIZE: &str = "M6x1";
const DEFAULT_FINE: &str = "M8x1";
const DEFAULT_UNC: &str = "1/4-20 UNC";
const DEFAULT_UNF: &str = "1/4-28 UNF";
const ZERO_MM: &str = "0 mm";

// ---- option icons (24x24 sections, the UI-24 style: result filled at 35 %) ---------------------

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

const ICON_SIMPLE: &[u8] = svg!(
    r#"<path d="M2 4h7v16H2zM15 4h7v16h-7z" fill="currentColor" fill-opacity=".35"/>"#
    r#"<path d="M12 2v20" stroke-dasharray="4 2 1 2"/>"#
);
const ICON_CBORE: &[u8] = svg!(
    r#"<path d="M2 4h3v6h4v10H2zM19 4h3v16h-7V10h4z" fill="currentColor" fill-opacity=".35"/>"#
    r#"<path d="M12 2v20" stroke-dasharray="4 2 1 2"/>"#
);
const ICON_CSINK: &[u8] = svg!(
    r#"<path d="M2 4h2l5 6v10H2zM20 4h2v16h-7V10z" fill="currentColor" fill-opacity=".35"/>"#
    r#"<path d="M12 2v20" stroke-dasharray="4 2 1 2"/>"#
);
const ICON_TAP_SIMPLE: &[u8] =
    svg!(r#"<path d="M3 4h5v16H3zM16 4h5v16h-5z" fill="currentColor" fill-opacity=".35"/>"#);
const ICON_TAP_CLEARANCE: &[u8] = svg!(
    r#"<path d="M3 4h5v16H3zM16 4h5v16h-5z" fill="currentColor" fill-opacity=".35"/>"#
    r#"<path d="M10 3v18M14 3v18" stroke-dasharray="2 2"/>"#
);
const ICON_TAPPED: &[u8] = svg!(
    r#"<path d="M3 4h5l1 2-1 2 1 2-1 2 1 2-1 2 1 2-1 2H3zM21 4h-5l-1 2 1 2-1 2 1 2-1 2 1 2-1 2 1 2h5z" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_TAPER: &[u8] = svg!(
    r#"<path d="M3 4h4l1 2 0 2 1 2 0 2 1 2 0 2 1 2 0 2H3zM21 4h-4l-1 2 0 2-1 2 0 2-1 2 0 2-1 2 0 2h8z" fill="currentColor" fill-opacity=".35"/>"#
);
const ICON_FLAT: &[u8] =
    svg!(r#"<path d="M3 3h4v14h10V3h4v18H3z" fill="currentColor" fill-opacity=".35"/>"#);
const ICON_ANGLE: &[u8] =
    svg!(r#"<path d="M3 3h4v12l5 4 5-4V3h4v18H3z" fill="currentColor" fill-opacity=".35"/>"#);
const ICON_SKETCH: &[u8] = svg!(
    r#"<path d="M3 17l6 4 12-6-6-4z"/>"#
    r#"<circle cx="9" cy="16" r="1" fill="currentColor"/><circle cx="14" cy="15" r="1" fill="currentColor"/>"#
    r#"<path d="M9 16V5M14 15V4" stroke-dasharray="2 2"/>"#
);
const ICON_FACE: &[u8] = svg!(
    r#"<path d="M3 17l6 4 12-6-6-4z" fill="currentColor" fill-opacity=".35"/>"#
    r#"<path d="M5 15l8-4M8 19l8-4" stroke-dasharray="2 2"/><circle cx="12" cy="16" r="1.5"/>"#
);
const ICON_POINT: &[u8] = svg!(
    r#"<circle cx="12" cy="7" r="2" fill="currentColor"/><path d="M12 9v12"/><path d="M9 18l3 3 3-3"/>"#
);

fn icon_row(
    key: &'static str,
    label: &str,
    opts: &[(&'static str, &str, &'static [u8])],
) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Choice {
            options: opts
                .iter()
                .map(|(id, l, icon)| ChoiceOption {
                    id,
                    label: (*l).to_owned(),
                    icon_svg: Some(icon),
                })
                .collect(),
            style: ChoiceStyle::IconRow,
        },
    )
}

// ---- options ----------------------------------------------------------------------------------

const PLACEMENTS: [(&str, &str, &[u8]); 3] = [
    ("sketch", "From sketch", ICON_SKETCH),
    ("face", "Single hole", ICON_FACE),
    ("point", "At point", ICON_POINT),
];
const EXTENTS: [(&str, &str); 3] = [
    ("distance", "Distance"),
    ("to_object", "To"),
    ("all", "All"),
];
const HOLE_TYPES: [(&str, &str, &[u8]); 3] = [
    ("simple", "Simple hole", ICON_SIMPLE),
    ("counterbore", "Counterbore", ICON_CBORE),
    ("countersink", "Countersink", ICON_CSINK),
];
const TAPS: [(&str, &str, &[u8]); 4] = [
    ("simple", "Simple", ICON_TAP_SIMPLE),
    ("clearance", "Clearance", ICON_TAP_CLEARANCE),
    ("tapped", "Tapped", ICON_TAPPED),
    ("taper", "Taper tapped", ICON_TAPER),
];
const DRILLS: [(&str, &str, &[u8]); 2] =
    [("flat", "Flat", ICON_FLAT), ("angle", "Angle", ICON_ANGLE)];
const THREAD_TYPES: [(&str, ThreadStandard); 4] = [
    ("coarse", ThreadStandard::IsoMetricCoarse),
    ("fine", ThreadStandard::IsoMetricFine),
    ("unc", ThreadStandard::Unc),
    ("unf", ThreadStandard::Unf),
];

/// The size field and default size of a thread type.
fn size_field(std: ThreadStandard) -> (&'static str, &'static str) {
    match std {
        ThreadStandard::IsoMetricCoarse => (SIZE, DEFAULT_SIZE),
        ThreadStandard::IsoMetricFine => (SIZE_FINE, DEFAULT_FINE),
        ThreadStandard::Unc => (SIZE_UNC, DEFAULT_UNC),
        ThreadStandard::Unf => (SIZE_UNF, DEFAULT_UNF),
    }
}
const FITS: [(&str, Fit, &str); 3] = [
    ("close", Fit::Close, "Close (fine)"),
    ("normal", Fit::Normal, "Normal (medium)"),
    ("loose", Fit::Loose, "Loose (coarse)"),
];

fn sizes(std: ThreadStandard) -> Vec<(&'static str, &'static str)> {
    standards::rows(std)
        .iter()
        .map(|r| (r.designation, r.designation))
        .collect()
}

fn all(c: Vec<Condition>) -> Condition {
    Condition::All(c)
}

fn any(c: Vec<Condition>) -> Condition {
    Condition::Any(c)
}

fn selection(
    key: &'static str,
    label: &str,
    filter: EntityFilter,
    min: u32,
    max: Option<u32>,
) -> FieldSpec {
    FieldSpec::new(key, label, FieldKind::Selection { filter, min, max })
}

#[allow(clippy::too_many_lines, reason = "one block per dialog field")]
fn fields() -> Vec<FieldSpec> {
    let mut v = Vec::new();
    let mut placement = icon_row(PLACEMENT, "Placement", &PLACEMENTS);
    placement.tooltip = Some(
        "From sketch: a hole at every selected sketch point. Single hole: on a planar face, \
         placed by two distances from straight edges. At point: at a vertex or point."
            .into(),
    );
    v.push(placement);
    let mut points = selection(POINTS, "Sketch points", EntityFilter::SKETCH_POINT, 1, None);
    points.visible_if = Some(is(PLACEMENT, "sketch"));
    points.tooltip =
        Some("Sketch points of one sketch; the holes go against the sketch normal.".into());
    v.push(points);
    let on_face = is(PLACEMENT, "face");
    let mut face = selection(FACE, "Face", EntityFilter::PLANAR_FACE, 1, Some(1));
    face.visible_if = Some(on_face.clone());
    face.tooltip = Some("The planar face the hole starts on.".into());
    v.push(face);
    for (rk, rl, dk, dl) in [
        (REF1, "Reference 1", DIST1, "Distance 1"),
        (REF2, "Reference 2", DIST2, "Distance 2"),
    ] {
        let mut r = selection(rk, rl, EntityFilter::EDGE, 1, Some(1));
        r.visible_if = Some(on_face.clone());
        r.tooltip = Some("A straight edge the hole is placed from.".into());
        let mut d = expr(dk, dl, Dim::LENGTH, DEFAULT_DEPTH);
        d.visible_if = Some(on_face.clone());
        d.tooltip = Some("Distance of the hole's centre from the edge, towards the face.".into());
        v.extend([r, d]);
    }
    let at_point = is(PLACEMENT, "point");
    let mut point = selection(
        POINT,
        "Point",
        EntityFilter::VERTEX | EntityFilter::SKETCH_POINT | EntityFilter::CONSTRUCTION_POINT,
        1,
        Some(1),
    );
    point.visible_if = Some(at_point.clone());
    v.push(point);
    let mut dir = selection(
        DIRECTION,
        "Direction",
        EntityFilter::CONSTRUCTION_AXIS
            | EntityFilter::EDGE
            | EntityFilter::CONSTRUCTION_PLANE
            | EntityFilter::PLANAR_FACE,
        0,
        Some(1),
    );
    dir.visible_if = Some(at_point);
    dir.tooltip = Some(
        "Along an axis or straight edge, or into a plane or face. None: into the sketch.".into(),
    );
    v.push(dir);
    let mut ext = choice(EXTENT, "Extents", &EXTENTS);
    ext.tooltip = Some(
        "Distance: the depth of the full-diameter hole. To: up to a plane, face, body or point. \
         All: through every body."
            .into(),
    );
    v.push(ext);
    let mut depth = expr(DEPTH, "Depth", Dim::LENGTH, DEFAULT_DEPTH);
    depth.visible_if = Some(is(EXTENT, "distance"));
    depth.manipulator = Some(ManipKind::Distance);
    v.push(depth);
    let mut target = selection(TARGET, "Object", target_filter(), 1, Some(1));
    target.visible_if = Some(is(EXTENT, "to_object"));
    v.push(target);
    let mut off = expr(OFFSET, "Offset", Dim::LENGTH, ZERO_MM);
    off.visible_if = Some(is(EXTENT, "to_object"));
    v.push(off);
    let mut flip = FieldSpec::new(FLIP, "Flip direction", FieldKind::Bool);
    flip.tooltip = Some("Drill the other way.".into());
    v.push(flip);
    v.push(icon_row(HOLE_TYPE, "Hole type", &HOLE_TYPES));
    let cbore = is(HOLE_TYPE, "counterbore");
    let csink = is(HOLE_TYPE, "countersink");
    for (k, l, dim, d, c) in [
        (
            CB_DIAMETER,
            "Counterbore diameter",
            Dim::LENGTH,
            "11 mm",
            cbore.clone(),
        ),
        (CB_DEPTH, "Counterbore depth", Dim::LENGTH, "6.4 mm", cbore),
        (
            CS_DIAMETER,
            "Countersink diameter",
            Dim::LENGTH,
            "13.44 mm",
            csink.clone(),
        ),
        (CS_ANGLE, "Countersink angle", Dim::ANGLE, "90 deg", csink),
    ] {
        let mut f = expr(k, l, dim, d);
        f.visible_if = Some(c);
        v.push(f);
    }
    let mut tap = icon_row(TAP, "Hole tap type", &TAPS);
    tap.tooltip = Some(
        "Simple: a typed diameter. Clearance: the clearance hole for a screw (ISO 273, or \
         ASME B18.2.8 for UNC/UNF). Tapped: an ISO metric or Unified thread (cosmetic, or \
         modeled). Taper tapped: a 1:16 tapered thread (cosmetic)."
            .into(),
    );
    v.push(tap);
    let mut drill = icon_row(DRILL, "Drill point", &DRILLS);
    drill.tooltip = Some("Flat bottom, or a drill point cone (not for All).".into());
    v.push(drill);
    let mut drill_angle = expr(DRILL_ANGLE, "Drill point angle", Dim::ANGLE, "118 deg");
    drill_angle.visible_if = Some(is(DRILL, "angle"));
    v.push(drill_angle);
    let mut diameter = expr(DIAMETER, "Diameter", Dim::LENGTH, DEFAULT_DIAMETER);
    diameter.visible_if = Some(is(TAP, "simple"));
    v.push(diameter);
    let threaded = not(is(TAP, "simple"));
    let mut tt = choice(
        THREAD_TYPE,
        "Thread type",
        &THREAD_TYPES
            .iter()
            .map(|(id, s)| (*id, s.label()))
            .collect::<Vec<_>>(),
    );
    tt.visible_if = Some(threaded.clone());
    v.push(tt);
    let mut size = choice(SIZE, "Size", &sizes(ThreadStandard::IsoMetricCoarse));
    size.visible_if = Some(all(vec![threaded.clone(), is(THREAD_TYPE, "coarse")]));
    v.push(size);
    let mut fine = choice(
        SIZE_FINE,
        "Fine size",
        &sizes(ThreadStandard::IsoMetricFine),
    );
    fine.visible_if = Some(all(vec![threaded.clone(), is(THREAD_TYPE, "fine")]));
    v.push(fine);
    for (key, label, std, id) in [
        (SIZE_UNC, "UNC size", ThreadStandard::Unc, "unc"),
        (SIZE_UNF, "UNF size", ThreadStandard::Unf, "unf"),
    ] {
        let mut s = choice(key, label, &sizes(std));
        s.visible_if = Some(all(vec![threaded.clone(), is(THREAD_TYPE, id)]));
        v.push(s);
    }
    let tapped_or_taper = any(vec![is(TAP, "tapped"), is(TAP, "taper")]);
    let unified = any(vec![is(THREAD_TYPE, "unc"), is(THREAD_TYPE, "unf")]);
    let mut class = choice(
        CLASS,
        "Class",
        &INTERNAL_CLASSES
            .iter()
            .map(|c| (*c, *c))
            .collect::<Vec<_>>(),
    );
    class.visible_if = Some(all(vec![tapped_or_taper.clone(), not(unified.clone())]));
    v.push(class);
    let mut class_u = choice(
        CLASS_UNIFIED,
        "Unified class",
        &UNIFIED_INTERNAL_CLASSES
            .iter()
            .map(|c| (*c, *c))
            .collect::<Vec<_>>(),
    );
    class_u.visible_if = Some(all(vec![tapped_or_taper, unified]));
    v.push(class_u);
    let mut fit = choice(
        FIT,
        "Fit",
        &FITS.iter().map(|(id, _, l)| (*id, *l)).collect::<Vec<_>>(),
    );
    fit.visible_if = Some(is(TAP, "clearance"));
    fit.tooltip = Some("ISO 273 clearance hole series.".into());
    v.push(fit);
    let mut modeled = FieldSpec::new(MODELED, "Modeled", FieldKind::Bool);
    modeled.visible_if = Some(is(TAP, "tapped"));
    modeled.tooltip = Some(
        "Model the thread geometry (slower: about half a second per M6 x 20 thread) instead of \
         a cosmetic thread."
            .into(),
    );
    v.push(modeled);
    let mut full = FieldSpec::new(FULL, "Full tap depth", FieldKind::Bool);
    full.visible_if = Some(is(TAP, "tapped"));
    v.push(full);
    let mut tap_depth = expr(TAP_DEPTH, "Tap depth", Dim::LENGTH, DEFAULT_DEPTH);
    tap_depth.visible_if = Some(all(vec![
        is(TAP, "tapped"),
        Condition::Is(FieldKey(FULL), FieldValue::Bool(false)),
    ]));
    tap_depth.tooltip = Some("Thread length from the start of the bore.".into());
    v.push(tap_depth);
    let mut clearance = expr(CLEARANCE, "Print clearance", Dim::LENGTH, ZERO_MM);
    clearance.tooltip = Some(
        "Radial allowance added to the hole and thread for 3D printing (0 = pure ISO sizes)."
            .into(),
    );
    v.push(clearance);
    let mut bodies = selection(BODIES, "Objects to cut", EntityFilter::BODY, 0, None);
    bodies.tooltip = Some("The bodies to cut; none selected means every body.".into());
    v.push(bodies);
    v
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.hole",
        title: "Hole".into(),
        help: Some("solid.hole"),
        fields: fields(),
    })
}

// ---- feature -> values ------------------------------------------------------------------------

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn sel(refs: Vec<EntityRef>) -> FieldValue {
    FieldValue::Selection(refs)
}

fn entity(r: &RefInput) -> EntityRef {
    match r {
        RefInput::Origin(o) => EntityRef::Origin(*o),
        RefInput::Ref(e) => e.clone(),
    }
}

fn ref_input(e: &EntityRef) -> RefInput {
    match e {
        EntityRef::Origin(o) => RefInput::Origin(*o),
        other => RefInput::Ref(other.clone()),
    }
}

/// The table designation as a `'static` choice id (the default size when unknown).
fn size_id(std: ThreadStandard, designation: &str) -> &'static str {
    standards::rows(std)
        .iter()
        .find(|r| r.designation == designation)
        .map_or(size_field(std).1, |r| r.designation)
}

/// The class field and choice id of `class` (the default class when unknown).
fn class_id(std: ThreadStandard, class: &str) -> (&'static str, &'static str) {
    let (key, list, default): (_, &[&'static str], _) = if std.is_unified() {
        (CLASS_UNIFIED, &UNIFIED_INTERNAL_CLASSES, "2B")
    } else {
        (CLASS, &INTERNAL_CLASSES, "6H")
    };
    let id = list
        .iter()
        .find(|c| **c == class)
        .copied()
        .unwrap_or(default);
    (key, id)
}

#[allow(clippy::too_many_lines, reason = "one block per dialog field")]
fn values_of(h: &Hole, design: &Design) -> FieldValues {
    let e = |x: &Expr| FieldValue::from_expr(x, design);
    let mut v = FieldValues::default()
        .with(POINTS, sel(Vec::new()))
        .with(FACE, sel(Vec::new()))
        .with(REF1, sel(Vec::new()))
        .with(REF2, sel(Vec::new()))
        .with(DIST1, FieldValue::expr(DEFAULT_DEPTH))
        .with(DIST2, FieldValue::expr(DEFAULT_DEPTH))
        .with(POINT, sel(Vec::new()))
        .with(DIRECTION, sel(Vec::new()));
    v = match &h.placement {
        HolePlacement::SketchPoints { sketch, points } => {
            v.with(PLACEMENT, FieldValue::Choice("sketch")).with(
                POINTS,
                sel(points
                    .iter()
                    .map(|p| EntityRef::SketchPoint {
                        sketch: *sketch,
                        point: *p,
                    })
                    .collect()),
            )
        }
        HolePlacement::OnFace { face, refs } => v
            .with(PLACEMENT, FieldValue::Choice("face"))
            .with(FACE, sel(vec![EntityRef::Topo(face.clone())]))
            .with(REF1, sel(vec![EntityRef::Topo(refs[0].0.clone())]))
            .with(DIST1, e(&refs[0].1))
            .with(REF2, sel(vec![EntityRef::Topo(refs[1].0.clone())]))
            .with(DIST2, e(&refs[1].1)),
        HolePlacement::AtPoint { point, dir } => v
            .with(PLACEMENT, FieldValue::Choice("point"))
            .with(POINT, sel(vec![entity(point)]))
            .with(DIRECTION, sel(dir.iter().map(entity).collect())),
    };
    let (extent, depth, target, offset) = match &h.extent {
        Extent::Distance(d) => ("distance", e(d), Vec::new(), FieldValue::expr(ZERO_MM)),
        Extent::ToObject { target, offset, .. } => (
            "to_object",
            FieldValue::expr(DEFAULT_DEPTH),
            vec![target.clone()],
            e(offset),
        ),
        Extent::All | Extent::Full => (
            "all",
            FieldValue::expr(DEFAULT_DEPTH),
            Vec::new(),
            FieldValue::expr(ZERO_MM),
        ),
    };
    v = v
        .with(EXTENT, FieldValue::Choice(extent))
        .with(DEPTH, depth)
        .with(TARGET, sel(target))
        .with(OFFSET, offset)
        .with(FLIP, FieldValue::Bool(h.flip));
    // Counterbore and countersink defaults: the ISO 4762 / ISO 10642 sizes of the hole's screw
    // (M6 when it has none).
    let row = h
        .tap
        .size()
        .and_then(standards::lookup)
        .or_else(|| standards::lookup(&ThreadSize::iso(DEFAULT_SIZE)));
    let cb = row.and_then(|r| r.counterbore).unwrap_or((11.0, 6.4));
    let cs = row
        .and_then(|r| r.countersink)
        .unwrap_or((13.44, 90f64.to_radians()));
    let mut cb_d = FieldValue::expr(&format!("{} mm", cb.0));
    let mut cb_h = FieldValue::expr(&format!("{} mm", cb.1));
    let mut cs_d = FieldValue::expr(&format!("{} mm", cs.0));
    let mut cs_a = FieldValue::expr(&format!("{} deg", cs.1.to_degrees().round()));
    let hole_type = match &h.hole {
        HoleType::Simple => "simple",
        HoleType::Counterbore { diameter, depth } => {
            cb_d = e(diameter);
            cb_h = e(depth);
            "counterbore"
        }
        HoleType::Countersink { diameter, angle } => {
            cs_d = e(diameter);
            cs_a = e(angle);
            "countersink"
        }
    };
    v = v
        .with(HOLE_TYPE, FieldValue::Choice(hole_type))
        .with(CB_DIAMETER, cb_d)
        .with(CB_DEPTH, cb_h)
        .with(CS_DIAMETER, cs_d)
        .with(CS_ANGLE, cs_a);
    let (drill, angle) = match &h.drill_point {
        DrillPoint::Flat => ("flat", FieldValue::expr("118 deg")),
        DrillPoint::Angle(a) => ("angle", e(a)),
    };
    v = v
        .with(DRILL, FieldValue::Choice(drill))
        .with(DRILL_ANGLE, angle)
        .with(DIAMETER, FieldValue::expr(DEFAULT_DIAMETER))
        .with(THREAD_TYPE, FieldValue::Choice("coarse"))
        .with(SIZE, FieldValue::Choice(DEFAULT_SIZE))
        .with(SIZE_FINE, FieldValue::Choice(DEFAULT_FINE))
        .with(SIZE_UNC, FieldValue::Choice(DEFAULT_UNC))
        .with(SIZE_UNF, FieldValue::Choice(DEFAULT_UNF))
        .with(CLASS, FieldValue::Choice("6H"))
        .with(CLASS_UNIFIED, FieldValue::Choice("2B"))
        .with(FIT, FieldValue::Choice("normal"))
        .with(MODELED, FieldValue::Bool(false))
        .with(FULL, FieldValue::Bool(true))
        .with(TAP_DEPTH, FieldValue::expr(DEFAULT_DEPTH));
    if let Some(size) = h.tap.size() {
        let tt = THREAD_TYPES
            .iter()
            .find(|(_, s)| *s == size.standard)
            .map_or("coarse", |(id, _)| id);
        let (key, _) = size_field(size.standard);
        let (class_key, class) = class_id(size.standard, &size.class);
        v = v
            .with(THREAD_TYPE, FieldValue::Choice(tt))
            .with(
                key,
                FieldValue::Choice(size_id(size.standard, &size.designation)),
            )
            .with(class_key, FieldValue::Choice(class));
    }
    let tap = match &h.tap {
        TapType::Simple { diameter } => {
            v = v.with(DIAMETER, e(diameter));
            "simple"
        }
        TapType::Clearance { fit, .. } => {
            let id = FITS
                .iter()
                .find(|(_, f, _)| f == fit)
                .map_or("normal", |(id, _, _)| id);
            v = v.with(FIT, FieldValue::Choice(id));
            "clearance"
        }
        TapType::Tapped {
            modeled,
            thread_depth,
            ..
        } => {
            v = v
                .with(MODELED, FieldValue::Bool(*modeled))
                .with(FULL, FieldValue::Bool(thread_depth.is_none()));
            if let Some(t) = thread_depth {
                v = v.with(TAP_DEPTH, e(t));
            }
            "tapped"
        }
        TapType::TaperTapped { .. } => "taper",
    };
    v.with(TAP, FieldValue::Choice(tap))
        .with(CLEARANCE, e(&h.clearance))
        .with(
            BODIES,
            sel(h.participants.iter().map(|b| EntityRef::Body(*b)).collect()),
        )
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let points: Vec<EntityRef> = init
        .preselection
        .iter()
        .filter(|e| matches!(e, EntityRef::SketchPoint { .. }))
        .cloned()
        .collect();
    let face = init
        .preselection
        .iter()
        .find(|e| matches!(e, EntityRef::Topo(t) if t.kind == amg_doc::TopoKind::Face));
    let h = Hole::simple(
        amg_doc::SketchId(amg_doc::FeatureId(0)),
        Vec::new(),
        DEFAULT_DIAMETER,
        DEFAULT_DEPTH,
    );
    let mut v = values_of(&h, init.design);
    if !points.is_empty() {
        v = v.with(POINTS, sel(points));
    } else if let Some(f) = face {
        v = v
            .with(PLACEMENT, FieldValue::Choice("face"))
            .with(FACE, sel(vec![f.clone()]));
    }
    v
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    f.as_any()
        .downcast_ref::<Hole>()
        .map(|h| values_of(h, design))
}

// ---- values -> feature ------------------------------------------------------------------------

fn take_bool(v: &FieldValues, key: &'static str, errs: &mut FieldErrors) -> bool {
    v.flag(key).unwrap_or_else(|e| {
        errs.0.push(e);
        false
    })
}

fn one_topo(
    v: &FieldValues,
    key: &'static str,
    errs: &mut FieldErrors,
    what: &str,
) -> Option<TopoRef> {
    match one_ref(v, key, errs)? {
        EntityRef::Topo(t) => Some(t),
        _ => {
            errs.0.push((FieldKey(key), format!("select {what}")));
            None
        }
    }
}

fn placement(v: &FieldValues, errs: &mut FieldErrors) -> Option<HolePlacement> {
    match take_choice(v, PLACEMENT, "sketch", errs) {
        "sketch" => {
            let picks = v.selection(POINTS).map_err(|e| errs.0.push(e)).ok()?;
            let mut sketch = None;
            let mut points = Vec::new();
            for p in picks {
                match p {
                    EntityRef::SketchPoint { sketch: s, point }
                        if sketch.is_none_or(|x| x == *s) =>
                    {
                        sketch = Some(*s);
                        points.push(*point);
                    }
                    EntityRef::SketchPoint { .. } => {
                        errs.0
                            .push((FieldKey(POINTS), "select points of one sketch".into()));
                        return None;
                    }
                    _ => {
                        errs.0
                            .push((FieldKey(POINTS), "select sketch points".into()));
                        return None;
                    }
                }
            }
            Some(HolePlacement::SketchPoints {
                // An empty pick list keeps OK disabled (`min: 1`); the id is never read then.
                sketch: sketch.unwrap_or(amg_doc::SketchId(amg_doc::FeatureId(0))),
                points,
            })
        }
        "face" => {
            let face = one_topo(v, FACE, errs, "a planar face");
            let r1 = one_topo(v, REF1, errs, "a straight edge");
            let d1 = take_expr(v, DIST1, errs);
            let r2 = one_topo(v, REF2, errs, "a straight edge");
            let d2 = take_expr(v, DIST2, errs);
            Some(HolePlacement::OnFace {
                face: face?,
                refs: [(r1?, d1?), (r2?, d2?)],
            })
        }
        "point" => {
            let point = one_ref(v, POINT, errs)?;
            let dir = match v.selection(DIRECTION) {
                Ok([]) => None,
                Ok([d]) => Some(ref_input(d)),
                Ok(_) => {
                    errs.0
                        .push((FieldKey(DIRECTION), "select one direction".into()));
                    return None;
                }
                Err(e) => {
                    errs.0.push(e);
                    return None;
                }
            };
            Some(HolePlacement::AtPoint {
                point: ref_input(&point),
                dir,
            })
        }
        other => {
            errs.0
                .push((FieldKey(PLACEMENT), format!("unknown placement `{other}`")));
            None
        }
    }
}

fn thread_size(v: &FieldValues, errs: &mut FieldErrors) -> ThreadSize {
    let tt = take_choice(v, THREAD_TYPE, "coarse", errs);
    let std = THREAD_TYPES
        .iter()
        .find(|(id, _)| *id == tt)
        .map_or(ThreadStandard::IsoMetricCoarse, |(_, s)| *s);
    let (key, default) = size_field(std);
    let (class_key, class_default) = if std.is_unified() {
        (CLASS_UNIFIED, "2B")
    } else {
        (CLASS, "6H")
    };
    ThreadSize {
        standard: std,
        designation: take_choice(v, key, default, errs).to_owned(),
        class: take_choice(v, class_key, class_default, errs).to_owned(),
    }
}

#[allow(clippy::too_many_lines, reason = "one block per dialog field")]
fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let placement = placement(v, &mut errs);
    // The dialog has no extend field: an edit keeps the extend of a hole that already extends
    // to an object (scripts set it, SOL-33); a new to-object extent does not extend.
    let extend = old
        .and_then(|f| f.as_any().downcast_ref::<Hole>())
        .is_some_and(|h| matches!(h.extent, Extent::ToObject { extend: true, .. }));
    let extent = match take_choice(v, EXTENT, "distance", &mut errs) {
        "distance" => take_expr(v, DEPTH, &mut errs).map(Extent::Distance),
        "to_object" => {
            let target = one_ref(v, TARGET, &mut errs);
            let offset = take_expr(v, OFFSET, &mut errs);
            target.zip(offset).map(|(target, offset)| Extent::ToObject {
                target,
                offset,
                extend,
            })
        }
        "all" => Some(Extent::All),
        other => {
            errs.0
                .push((FieldKey(EXTENT), format!("unknown extent `{other}`")));
            None
        }
    };
    let flip = take_bool(v, FLIP, &mut errs);
    let hole = match take_choice(v, HOLE_TYPE, "simple", &mut errs) {
        "counterbore" => HoleType::Counterbore {
            diameter: take_expr(v, CB_DIAMETER, &mut errs).unwrap_or_else(|| ex("11 mm")),
            depth: take_expr(v, CB_DEPTH, &mut errs).unwrap_or_else(|| ex("6.4 mm")),
        },
        "countersink" => HoleType::Countersink {
            diameter: take_expr(v, CS_DIAMETER, &mut errs).unwrap_or_else(|| ex("13.44 mm")),
            angle: take_expr(v, CS_ANGLE, &mut errs).unwrap_or_else(|| ex("90 deg")),
        },
        _ => HoleType::Simple,
    };
    let tap = match take_choice(v, TAP, "simple", &mut errs) {
        "clearance" => {
            let size = thread_size(v, &mut errs);
            let id = take_choice(v, FIT, "normal", &mut errs);
            let fit = FITS
                .iter()
                .find(|(f, _, _)| *f == id)
                .map_or(Fit::Normal, |(_, f, _)| *f);
            TapType::Clearance { size, fit }
        }
        "tapped" => {
            let size = thread_size(v, &mut errs);
            let modeled = take_bool(v, MODELED, &mut errs);
            let full = v.flag(FULL).unwrap_or(true);
            let thread_depth = if full {
                None
            } else {
                take_expr(v, TAP_DEPTH, &mut errs)
            };
            TapType::Tapped {
                size,
                modeled,
                thread_depth,
            }
        }
        "taper" => TapType::TaperTapped {
            size: thread_size(v, &mut errs),
        },
        _ => TapType::Simple {
            diameter: take_expr(v, DIAMETER, &mut errs).unwrap_or_else(|| ex(DEFAULT_DIAMETER)),
        },
    };
    let drill_point = match take_choice(v, DRILL, "angle", &mut errs) {
        "flat" => DrillPoint::Flat,
        _ => {
            DrillPoint::Angle(take_expr(v, DRILL_ANGLE, &mut errs).unwrap_or_else(|| ex("118 deg")))
        }
    };
    let clearance = take_expr(v, CLEARANCE, &mut errs).unwrap_or_else(|| ex(ZERO_MM));
    let mut participants: Vec<BodyId> = Vec::new();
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
    match (placement, extent) {
        (Some(placement), Some(extent)) if errs.is_empty() => Ok(FeatureBox::new(Hole {
            placement,
            hole,
            tap,
            drill_point,
            clearance,
            extent,
            flip,
            participants,
        })),
        _ => Err(errs),
    }
}

/// No manipulators yet (UI-06: a depth arrow needs the hole axis the compute picked).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.hole",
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
            shortcut: Some("H"),
            keywords: &["hole", "drill", "tap", "thread", "counterbore", "countersink", "bore"],
        },
        new_component: None,
    }
}
