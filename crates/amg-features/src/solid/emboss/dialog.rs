//! The `solid.emboss` dialog, laid out like Fusion's Emboss: sketch profiles (and text), the
//! face, depth, emboss or deboss, wrap or project, then the placement on the face (horizontal
//! and vertical distance, rotation angle). A depth arrow sits on the face below the first
//! profile.

use std::sync::OnceLock;

use amg_brep::geom::Surface;
use amg_brep::{BrepKernel, FaceId};
use amg_core::{Dir3, Point3};
use amg_doc::{BodyGeom, Design, Dim, EntityRef, Evaluated, Feature, FeatureBox, TopoKind};

use super::{Emboss, EmbossKind, EmbossPlacement};
use crate::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors, FieldKey,
    FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor, ManipKind,
};
use crate::solid::extrude::dialog::{choice, expr, take_choice, take_expr};

const PROFILES: &str = "profiles";
const FACE: &str = "face";
const DEPTH: &str = "depth";
const EFFECT: &str = "effect";
const PLACEMENT: &str = "placement";
const HORIZONTAL: &str = "horizontal";
const VERTICAL: &str = "vertical";
const ANGLE: &str = "angle";

const DEFAULT_DEPTH: &str = "1 mm";

// Option labels differ from every field label (the UI harness finds fields by label).
const EFFECTS: [(&str, EmbossKind, &str); 2] = [
    ("emboss", EmbossKind::Emboss, "Emboss (raise)"),
    ("deboss", EmbossKind::Deboss, "Deboss (sink)"),
];
const PLACEMENTS: [(&str, EmbossPlacement, &str); 2] = [
    ("wrap", EmbossPlacement::Wrap, "Wrap to face"),
    ("project", EmbossPlacement::Project, "Project onto face"),
];

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut profiles = FieldSpec::new(
            PROFILES,
            "Sketch profiles",
            FieldKind::Selection {
                filter: EntityFilter::PROFILE,
                min: 1,
                max: None,
            },
        );
        profiles.tooltip = Some("Sketch profiles or text to emboss.".into());
        let mut face = FieldSpec::new(
            FACE,
            "Face",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::PLANAR_FACE,
                min: 1,
                max: Some(1),
            },
        );
        face.tooltip = Some("A planar, cylindrical or conical face.".into());
        let mut depth = expr(DEPTH, "Depth", Dim::LENGTH, DEFAULT_DEPTH);
        depth.tooltip = Some("How far the profiles rise from or sink into the face.".into());
        depth.manipulator = Some(ManipKind::Distance);
        let effects: Vec<(&'static str, &str)> =
            EFFECTS.iter().map(|(id, _, l)| (*id, *l)).collect();
        let effect = choice(EFFECT, "Effect", &effects);
        let placements: Vec<(&'static str, &str)> =
            PLACEMENTS.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut placement = choice(PLACEMENT, "Placement", &placements);
        placement.tooltip = Some(
            "On curved faces: unroll the sketch onto the face (lengths kept) or project it \
             along the sketch normal. The same on planar faces."
                .into(),
        );
        let mut horizontal = expr(HORIZONTAL, "Horizontal distance", Dim::LENGTH, "0 mm");
        horizontal.tooltip =
            Some("Moves the profiles along the sketch x, or around the face's axis.".into());
        let mut vertical = expr(VERTICAL, "Vertical distance", Dim::LENGTH, "0 mm");
        vertical.tooltip =
            Some("Moves the profiles along the sketch y, or along the face's axis.".into());
        let mut angle = expr(ANGLE, "Rotation angle", Dim::ANGLE, "0 deg");
        angle.tooltip = Some("Turns the profiles about their centre.".into());
        DialogSchema {
            kind: "solid.emboss",
            title: "Emboss".into(),
            help: Some("solid.emboss"),
            fields: vec![
                profiles, face, depth, effect, placement, horizontal, vertical, angle,
            ],
        }
    })
}

fn effect_id(k: EmbossKind) -> &'static str {
    EFFECTS
        .iter()
        .find(|(_, v, _)| *v == k)
        .map_or("emboss", |(id, _, _)| id)
}

fn placement_id(p: EmbossPlacement) -> &'static str {
    PLACEMENTS
        .iter()
        .find(|(_, v, _)| *v == p)
        .map_or("wrap", |(id, _, _)| id)
}

fn values_of(e: &Emboss, design: &Design) -> FieldValues {
    FieldValues::default()
        .with(PROFILES, FieldValue::Selection(e.profiles.clone()))
        .with(
            FACE,
            FieldValue::Selection(e.face.iter().cloned().map(EntityRef::Topo).collect()),
        )
        .with(DEPTH, FieldValue::from_expr(&e.depth, design))
        .with(EFFECT, FieldValue::Choice(effect_id(e.kind)))
        .with(PLACEMENT, FieldValue::Choice(placement_id(e.placement)))
        .with(HORIZONTAL, FieldValue::from_expr(&e.offset[0], design))
        .with(VERTICAL, FieldValue::from_expr(&e.offset[1], design))
        .with(ANGLE, FieldValue::from_expr(&e.angle, design))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let profiles: Vec<EntityRef> = init
        .preselection
        .iter()
        .filter(|e| matches!(e, EntityRef::Profile { .. }))
        .cloned()
        .collect();
    let face: Vec<EntityRef> = init
        .preselection
        .iter()
        .find(|e| matches!(e, EntityRef::Topo(t) if t.kind == TopoKind::Face))
        .cloned()
        .into_iter()
        .collect();
    FieldValues::default()
        .with(PROFILES, FieldValue::Selection(profiles))
        .with(FACE, FieldValue::Selection(face))
        .with(DEPTH, FieldValue::expr(DEFAULT_DEPTH))
        .with(EFFECT, FieldValue::Choice("emboss"))
        .with(PLACEMENT, FieldValue::Choice("wrap"))
        .with(HORIZONTAL, FieldValue::expr("0 mm"))
        .with(VERTICAL, FieldValue::expr("0 mm"))
        .with(ANGLE, FieldValue::expr("0 deg"))
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let e = f.as_any().downcast_ref::<Emboss>()?;
    Some(values_of(e, design))
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let profiles = match v.selection(PROFILES) {
        Ok([]) => {
            errs.0
                .push((FieldKey(PROFILES), "select a profile or text".into()));
            Vec::new()
        }
        Ok(s) => s.to_vec(),
        Err(e) => {
            errs.0.push(e);
            Vec::new()
        }
    };
    // No face yet is valid data (the dialog opens without one); compute asks for it.
    let face = match v.selection(FACE) {
        Ok([EntityRef::Topo(t)]) if t.kind == TopoKind::Face => Some(t.clone()),
        Ok([]) => None,
        Ok(_) => {
            errs.0.push((FieldKey(FACE), "select one face".into()));
            None
        }
        Err(e) => {
            errs.0.push(e);
            None
        }
    };
    let depth = take_expr(v, DEPTH, &mut errs);
    let id = take_choice(v, EFFECT, "emboss", &mut errs);
    let kind = EFFECTS.iter().find(|(e, _, _)| *e == id).map(|e| e.1);
    if kind.is_none() {
        errs.0
            .push((FieldKey(EFFECT), format!("unknown effect `{id}`")));
    }
    let id = take_choice(v, PLACEMENT, "wrap", &mut errs);
    let placement = PLACEMENTS.iter().find(|(p, _, _)| *p == id).map(|p| p.1);
    if placement.is_none() {
        errs.0
            .push((FieldKey(PLACEMENT), format!("unknown placement `{id}`")));
    }
    let h = take_expr(v, HORIZONTAL, &mut errs);
    let vv = take_expr(v, VERTICAL, &mut errs);
    let angle = take_expr(v, ANGLE, &mut errs);
    match (depth, kind, placement, h, vv, angle) {
        (Some(depth), Some(kind), Some(placement), Some(h), Some(vv), Some(angle))
            if errs.is_empty() =>
        {
            Ok(FeatureBox::new(Emboss {
                profiles,
                face,
                depth,
                kind,
                placement,
                angle,
                offset: [h, vv],
            }))
        }
        _ => Err(errs),
    }
}

/// The depth arrow: on the face below the first profile's centroid, along the face's outward
/// normal (inward for a deboss).
fn anchors(f: &dyn Feature, _design: &Design, eval: &Evaluated) -> Vec<ManipAnchor> {
    let Some(e) = f.as_any().downcast_ref::<Emboss>() else {
        return Vec::new();
    };
    let Some(EntityRef::Profile {
        sketch, profile, ..
    }) = e.profiles.first()
    else {
        return Vec::new();
    };
    let Some(g) = eval.sketch(*sketch) else {
        return Vec::new();
    };
    let Some(p) = g.profiles.get(amg_sketch::ProfileId(profile.0)) else {
        return Vec::new();
    };
    let Some(Ok(r)) = e.face.as_ref().map(|t| eval.resolve(t)) else {
        return Vec::new();
    };
    let Some(BodyGeom::Solid(s)) = eval.body(r.body).map(|b| &b.geom) else {
        return Vec::new();
    };
    let Some(shape) = s.brep() else {
        return Vec::new();
    };
    let c = p.fingerprint.centroid;
    let pl = g.plane;
    let centroid: Point3 = pl.origin + pl.x.get() * c.x + pl.y.get() * c.y;
    let k = amg_doc::naming::default_kernel();
    let face = FaceId(r.index);
    let Ok((uv, near)) = k.project_point_on_face(shape, face, centroid) else {
        return Vec::new();
    };
    let Ok(at) = k.eval_surface(shape, face, uv) else {
        return Vec::new();
    };
    // Under the profile centre on the untrimmed surface (the preview's face already has the
    // emboss's opening in it), with the face's outward normal there.
    let n0 = at.normal.get();
    let (origin, n) = match shape.surface(face) {
        Surface::Plane(p) => (p.project(centroid), n0),
        Surface::Cylinder { frame, radius } => {
            let a = frame.normal.get();
            let o = centroid - frame.origin;
            match Dir3::new(o - a * o.dot(a), &amg_core::Tolerance::default()) {
                Some(r) => {
                    let r = r.get();
                    let n = if r.dot(n0) < 0.0 { -r } else { r };
                    (frame.origin + a * o.dot(a) + r * radius, n)
                }
                None => (near, n0),
            }
        }
        _ => (near, n0),
    };
    let axis = match e.kind {
        EmbossKind::Emboss => n,
        EmbossKind::Deboss => -n,
    };
    vec![ManipAnchor {
        field: FieldKey(DEPTH),
        origin,
        axis: Dir3::new_unchecked(axis),
        ref_dir: None,
        base: 0.0,
    }]
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.emboss",
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 50,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &["emboss", "deboss", "engrave", "text", "logo", "wrap", "raise", "stamp"],
        },
        new_component: None,
    }
}
