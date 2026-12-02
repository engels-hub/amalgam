//! The `solid.thread` dialog (Fusion's Thread): faces, Modeled, Full length (else Length and
//! Offset, and which end the thread starts from), Thread type, Size (or "From diameter"),
//! Class, Direction (right / left hand) and the print clearance.

use std::sync::OnceLock;

use amg_doc::{Design, Dim, EntityRef, Evaluated, Expr, ExprSrc, Feature, FeatureBox, TopoKind};

use super::Thread;
use crate::dialog::{
    CommandMeta, Condition, DialogInit, DialogRegistration, DialogSchema, EntityFilter,
    FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor,
};
use crate::solid::extrude::dialog::{choice, expr, is, not, take_choice, take_expr};
use crate::solid::standards::{self, ThreadSize, ThreadStandard};

const FACES: &str = "faces";
const MODELED: &str = "modeled";
const FULL: &str = "full_length";
const LENGTH: &str = "length";
const OFFSET: &str = "offset";
const FLIP: &str = "flip";
const THREAD_TYPE: &str = "thread_type";
const SIZE_COARSE: &str = "size";
const SIZE_FINE: &str = "size_fine";
const SIZE_UNC: &str = "size_unc";
const SIZE_UNF: &str = "size_unf";
const CLASS_ISO: &str = "class";
const CLASS_UNIFIED: &str = "class_unified";
const DIRECTION: &str = "direction";
const CLEARANCE: &str = "clearance";

/// Choice id of "From diameter" (size) and "Default" (class).
const AUTO: &str = "auto";
const DEFAULT_LENGTH: &str = "10 mm";
const ZERO_MM: &str = "0 mm";

/// Thread type choices: `auto` searches every table.
const THREAD_TYPES: [(&str, Option<ThreadStandard>); 5] = [
    (AUTO, None),
    ("coarse", Some(ThreadStandard::IsoMetricCoarse)),
    ("fine", Some(ThreadStandard::IsoMetricFine)),
    ("unc", Some(ThreadStandard::Unc)),
    ("unf", Some(ThreadStandard::Unf)),
];

fn size_key(std: ThreadStandard) -> &'static str {
    match std {
        ThreadStandard::IsoMetricCoarse => SIZE_COARSE,
        ThreadStandard::IsoMetricFine => SIZE_FINE,
        ThreadStandard::Unc => SIZE_UNC,
        ThreadStandard::Unf => SIZE_UNF,
    }
}

/// Field labels are unique per dialog (as in the Hole dialog).
fn size_label(std: ThreadStandard) -> &'static str {
    match std {
        ThreadStandard::IsoMetricCoarse => "Size",
        ThreadStandard::IsoMetricFine => "Fine size",
        ThreadStandard::Unc => "UNC size",
        ThreadStandard::Unf => "UNF size",
    }
}

fn type_id(std: Option<ThreadStandard>) -> &'static str {
    THREAD_TYPES
        .iter()
        .find(|(_, s)| *s == std)
        .map_or(AUTO, |(id, _)| id)
}

fn class_key(std: ThreadStandard) -> &'static str {
    if std.is_unified() {
        CLASS_UNIFIED
    } else {
        CLASS_ISO
    }
}

/// The class choices of a family: "Default" (by the face's side), then the external and the
/// internal classes.
fn classes(unified: bool) -> Vec<(&'static str, &'static str)> {
    let std = if unified {
        ThreadStandard::Unc
    } else {
        ThreadStandard::IsoMetricCoarse
    };
    let mut v = vec![(AUTO, "Default")];
    for internal in [false, true] {
        v.extend(std.classes(internal).iter().map(|c| (*c, *c)));
    }
    v
}

fn sizes(std: ThreadStandard) -> Vec<(&'static str, &'static str)> {
    let mut v = vec![(AUTO, "From diameter")];
    v.extend(
        standards::rows(std)
            .iter()
            .map(|r| (r.designation, r.designation)),
    );
    v
}

fn fields() -> Vec<FieldSpec> {
    let mut v = Vec::new();
    let mut faces = FieldSpec::new(
        FACES,
        "Faces",
        FieldKind::Selection {
            filter: EntityFilter::FACE,
            min: 1,
            max: None,
        },
    );
    faces.tooltip =
        Some("Cylindrical faces: a rod gets an external thread, a hole an internal one.".into());
    v.push(faces);
    let mut modeled = FieldSpec::new(MODELED, "Modeled", FieldKind::Bool);
    modeled.tooltip = Some(
        "Model the thread geometry (slower: about half a second per M6 x 20 thread) instead of \
         a cosmetic thread."
            .into(),
    );
    v.push(modeled);
    let mut full = FieldSpec::new(FULL, "Full length", FieldKind::Bool);
    full.tooltip = Some("Thread the whole face.".into());
    v.push(full);
    let partial = Condition::Is(FieldKey(FULL), FieldValue::Bool(false));
    let mut length = expr(LENGTH, "Length", Dim::LENGTH, DEFAULT_LENGTH);
    length.visible_if = Some(partial.clone());
    v.push(length);
    let mut offset = expr(OFFSET, "Offset", Dim::LENGTH, ZERO_MM);
    offset.visible_if = Some(partial.clone());
    offset.tooltip = Some("Distance of the thread's start from the face's end.".into());
    v.push(offset);
    let mut flip = FieldSpec::new(FLIP, "Start at other end", FieldKind::Bool);
    flip.visible_if = Some(partial);
    flip.tooltip = Some(
        "The thread starts at the face's free end (a rod's tip, a hole's entry); start at the \
         other end instead."
            .into(),
    );
    v.push(flip);
    let mut tt = choice(
        THREAD_TYPE,
        "Thread type",
        &THREAD_TYPES
            .iter()
            .map(|(id, s)| (*id, s.map_or("Any (from diameter)", ThreadStandard::label)))
            .collect::<Vec<_>>(),
    );
    tt.tooltip = Some(
        "ISO metric coarse or fine, Unified coarse (UNC) or fine (UNF); Any picks the size that \
         fits the face from every table."
            .into(),
    );
    v.push(tt);
    for (id, std) in THREAD_TYPES {
        let Some(std) = std else { continue };
        let mut size = choice(size_key(std), size_label(std), &sizes(std));
        size.visible_if = Some(is(THREAD_TYPE, id));
        size.tooltip = Some("The designation; From diameter fits the face.".into());
        v.push(size);
    }
    let unified = Condition::Any(vec![is(THREAD_TYPE, "unc"), is(THREAD_TYPE, "unf")]);
    let mut class = choice(CLASS_ISO, "Class", &classes(false));
    class.visible_if = Some(Condition::All(vec![
        not(is(THREAD_TYPE, AUTO)),
        not(unified.clone()),
    ]));
    v.push(class);
    let mut class_u = choice(CLASS_UNIFIED, "Unified class", &classes(true));
    class_u.visible_if = Some(unified);
    v.push(class_u);
    v.push(choice(
        DIRECTION,
        "Direction",
        &[("right", "Right hand"), ("left", "Left hand")],
    ));
    let mut clearance = expr(CLEARANCE, "Print clearance", Dim::LENGTH, ZERO_MM);
    clearance.tooltip = Some(
        "Radial allowance for 3D printing: an internal thread grows by it, an external one \
         shrinks (0 = pure standard sizes)."
            .into(),
    );
    v.push(clearance);
    v
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.thread",
        title: "Thread".into(),
        help: Some("solid.thread"),
        fields: fields(),
    })
}

// ---- feature -> values ------------------------------------------------------------------------

fn values_of(t: &Thread, design: &Design) -> FieldValues {
    let e = |x: &Expr| FieldValue::from_expr(x, design);
    let mut v = FieldValues::default()
        .with(
            FACES,
            FieldValue::Selection(t.faces.iter().cloned().map(EntityRef::Topo).collect()),
        )
        .with(MODELED, FieldValue::Bool(t.modeled))
        .with(FULL, FieldValue::Bool(t.full_length))
        .with(LENGTH, e(&t.length))
        .with(OFFSET, e(&t.offset))
        .with(FLIP, FieldValue::Bool(t.flip))
        .with(
            DIRECTION,
            FieldValue::Choice(if t.right_handed { "right" } else { "left" }),
        )
        .with(CLEARANCE, e(&t.clearance))
        .with(CLASS_ISO, FieldValue::Choice(AUTO))
        .with(CLASS_UNIFIED, FieldValue::Choice(AUTO));
    for (_, std) in THREAD_TYPES {
        if let Some(std) = std {
            v = v.with(size_key(std), FieldValue::Choice(AUTO));
        }
    }
    match &t.size {
        None => v.with(THREAD_TYPE, FieldValue::Choice(type_id(t.standard))),
        Some(size) => {
            let std = size.standard;
            let id = standards::rows(std)
                .iter()
                .find(|r| r.designation == size.designation)
                .map_or(AUTO, |r| r.designation);
            let class = std
                .classes(false)
                .iter()
                .chain(std.classes(true))
                .find(|c| **c == size.class)
                .copied()
                .unwrap_or(AUTO);
            v.with(THREAD_TYPE, FieldValue::Choice(type_id(Some(std))))
                .with(size_key(std), FieldValue::Choice(id))
                .with(class_key(std), FieldValue::Choice(class))
        }
    }
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let faces = init
        .preselection
        .iter()
        .filter_map(|e| match e {
            EntityRef::Topo(t) if t.kind == TopoKind::Face => Some(t.clone()),
            _ => None,
        })
        .collect();
    values_of(&Thread::new(faces), init.design)
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    f.as_any()
        .downcast_ref::<Thread>()
        .map(|t| values_of(t, design))
}

// ---- values -> feature ------------------------------------------------------------------------

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn take_bool(v: &FieldValues, key: &'static str, default: bool, errs: &mut FieldErrors) -> bool {
    v.flag(key).unwrap_or_else(|e| {
        errs.0.push(e);
        default
    })
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut faces = Vec::new();
    match v.selection(FACES) {
        Ok(picks) => {
            for p in picks {
                match p {
                    EntityRef::Topo(t) if t.kind == TopoKind::Face => faces.push(t.clone()),
                    _ => errs
                        .0
                        .push((FieldKey(FACES), "select cylindrical faces".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    let modeled = take_bool(v, MODELED, false, &mut errs);
    let full_length = take_bool(v, FULL, true, &mut errs);
    let length = take_expr(v, LENGTH, &mut errs).unwrap_or_else(|| ex(DEFAULT_LENGTH));
    let offset = take_expr(v, OFFSET, &mut errs).unwrap_or_else(|| ex(ZERO_MM));
    let flip = take_bool(v, FLIP, false, &mut errs);
    let type_choice = take_choice(v, THREAD_TYPE, AUTO, &mut errs);
    let standard = THREAD_TYPES
        .iter()
        .find(|(id, _)| *id == type_choice)
        .and_then(|(_, s)| *s);
    let size = standard.and_then(|std| {
        let d = take_choice(v, size_key(std), AUTO, &mut errs);
        (d != AUTO).then(|| {
            let class = take_choice(v, class_key(std), AUTO, &mut errs);
            ThreadSize {
                standard: std,
                designation: d.to_owned(),
                // "Default": the external default; the class does not change the geometry.
                class: if class == AUTO {
                    std.default_class(false).to_owned()
                } else {
                    class.to_owned()
                },
            }
        })
    });
    let right_handed = take_choice(v, DIRECTION, "right", &mut errs) != "left";
    let clearance = take_expr(v, CLEARANCE, &mut errs).unwrap_or_else(|| ex(ZERO_MM));
    if !errs.is_empty() {
        return Err(errs);
    }
    // The standard is stored only with an inferred size (an explicit size carries its own).
    let standard = if size.is_none() { standard } else { None };
    Ok(FeatureBox::new(Thread {
        faces,
        size,
        standard,
        modeled,
        full_length,
        length,
        offset,
        right_handed,
        clearance,
        flip,
    }))
}

/// No manipulators yet (a length arrow needs the thread axis the compute picked).
fn anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.thread",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 31,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["thread", "screw", "bolt", "tap", "die", "unc", "unf", "metric", "cosmetic"],
        },
        new_component: None,
    }
}
