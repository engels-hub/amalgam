//! Dialog registrations of the surface repair tools (S11 §B schemas, rendered by UI-05), laid
//! out like Fusion's SURFACE tab: Create ▸ Patch (boundary edges, continuity, merge) and
//! Modify ▸ Stitch (surfaces, tolerance, keep tools), Unstitch (faces) and Reverse Normal
//! (surfaces). None has a manipulator.

use std::sync::OnceLock;

use amg_doc::{BodyId, Design, Dim, EntityRef, Evaluated, Feature, FeatureBox, TopoKind, TopoRef};

use super::{Patch, PatchContinuity, ReverseNormal, STITCH_TOLERANCE, Stitch, Unstitch};
use crate::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, EntityFilter, FieldErrors, FieldKey,
    FieldKind, FieldSpec, FieldValue, FieldValues, ManipAnchor,
};
use crate::solid::extrude::dialog::{choice, expr, take_choice, take_expr};

const BOUNDARY: &str = "boundary";
const CONTINUITY: &str = "continuity";
const MERGE: &str = "merge";
const BODIES: &str = "bodies";
const TOLERANCE: &str = "tolerance";
const KEEP_TOOLS: &str = "keep_tools";
const FACES: &str = "faces";

// Option labels differ from every field label (the UI harness finds fields by label).
const CONTINUITIES: [(&str, PatchContinuity, &str); 3] = [
    ("connected", PatchContinuity::Connected, "Connected (G0)"),
    ("tangent", PatchContinuity::Tangent, "Tangent (G1)"),
    ("curvature", PatchContinuity::Curvature, "Curvature (G2)"),
];

const fn command(
    group: &'static str,
    order: i32,
    keywords: &'static [&'static str],
) -> CommandMeta {
    CommandMeta {
        workspace: "design",
        tab: "surface",
        group,
        order,
        pinned: false,
        icon_svg: &[],
        shortcut: None,
        keywords,
    }
}

fn no_anchors(_f: &dyn Feature, _design: &Design, _eval: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

fn flag(v: &FieldValues, key: &'static str, errs: &mut FieldErrors) -> bool {
    v.flag(key).unwrap_or_else(|e| {
        errs.0.push(e);
        false
    })
}

fn faces_field(label: &str, tooltip: &str) -> FieldSpec {
    let mut f = FieldSpec::new(
        FACES,
        label,
        FieldKind::Selection {
            filter: EntityFilter::FACE | EntityFilter::PLANAR_FACE,
            min: 1,
            max: None,
        },
    );
    f.tooltip = Some(tooltip.into());
    f
}

fn faces_value(faces: &[TopoRef]) -> FieldValue {
    FieldValue::Selection(faces.iter().cloned().map(EntityRef::Topo).collect())
}

fn preselected_faces(init: &DialogInit<'_>) -> Vec<TopoRef> {
    init.preselection
        .iter()
        .filter_map(|e| match e {
            EntityRef::Topo(t) if t.kind == TopoKind::Face => Some(t.clone()),
            _ => None,
        })
        .collect()
}

fn read_faces(v: &FieldValues, errs: &mut FieldErrors) -> Vec<TopoRef> {
    let mut out = Vec::new();
    match v.selection(FACES) {
        Ok(sel) => {
            for e in sel {
                match e {
                    EntityRef::Topo(t) if t.kind == TopoKind::Face => out.push(t.clone()),
                    _ => errs.0.push((FieldKey(FACES), "select faces".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    out
}

// ---- patch --------------------------------------------------------------------------------------

fn patch_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut boundary = FieldSpec::new(
            BOUNDARY,
            "Boundary edges",
            FieldKind::Selection {
                filter: EntityFilter::EDGE | EntityFilter::SKETCH_CURVE,
                min: 1,
                max: None,
            },
        );
        boundary.tooltip = Some(
            "The edges or sketch curves around the opening; together they must form one \
             closed loop."
                .into(),
        );
        let options: Vec<(&'static str, &str)> =
            CONTINUITIES.iter().map(|(id, _, l)| (*id, *l)).collect();
        let mut continuity = choice(CONTINUITY, "Continuity", &options);
        continuity.tooltip = Some(
            "Connected: through the boundary (a planar boundary gives a planar face). \
             Tangent / Curvature: smooth with the faces along the boundary edges."
                .into(),
        );
        let mut merge = FieldSpec::new(MERGE, "Merge", FieldKind::Bool);
        merge.tooltip = Some(
            "Stitch the patch into the surface bodies of the boundary edges (a closed result \
             becomes a solid)."
                .into(),
        );
        DialogSchema {
            kind: "solid.patch",
            title: "Patch".into(),
            help: Some("solid.patch"),
            fields: vec![boundary, continuity, merge],
        }
    })
}

fn continuity_id(c: PatchContinuity) -> &'static str {
    CONTINUITIES
        .iter()
        .find(|(_, v, _)| *v == c)
        .map_or("connected", |(id, _, _)| id)
}

fn patch_values(p: &Patch) -> FieldValues {
    FieldValues::default()
        .with(BOUNDARY, FieldValue::Selection(p.boundary.clone()))
        .with(CONTINUITY, FieldValue::Choice(continuity_id(p.continuity)))
        .with(MERGE, FieldValue::Bool(p.merge))
}

fn patch_defaults(init: &DialogInit<'_>) -> FieldValues {
    let boundary: Vec<EntityRef> = init
        .preselection
        .iter()
        .filter(|e| {
            matches!(e, EntityRef::Topo(t) if t.kind == TopoKind::Edge)
                || matches!(e, EntityRef::SketchCurve { .. })
        })
        .cloned()
        .collect();
    patch_values(&Patch::new(boundary, PatchContinuity::Connected))
}

fn patch_read(f: &dyn Feature, _design: &Design) -> Option<FieldValues> {
    f.as_any().downcast_ref::<Patch>().map(patch_values)
}

fn patch_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let boundary = match v.selection(BOUNDARY) {
        // No pick yet is valid data (the dialog opens without one); compute asks for it.
        Ok(sel) => {
            let ok = |e: &EntityRef| {
                matches!(e, EntityRef::Topo(t) if t.kind == TopoKind::Edge)
                    || matches!(e, EntityRef::SketchCurve { .. })
            };
            if !sel.iter().all(ok) {
                errs.0
                    .push((FieldKey(BOUNDARY), "select edges or sketch curves".into()));
            }
            sel.to_vec()
        }
        Err(e) => {
            errs.0.push(e);
            Vec::new()
        }
    };
    let id = take_choice(v, CONTINUITY, "connected", &mut errs);
    let continuity = CONTINUITIES.iter().find(|(c, _, _)| *c == id).map(|c| c.1);
    if continuity.is_none() {
        errs.0
            .push((FieldKey(CONTINUITY), format!("unknown continuity `{id}`")));
    }
    let merge = flag(v, MERGE, &mut errs);
    match continuity {
        Some(continuity) if errs.is_empty() => Ok(FeatureBox::new(Patch {
            boundary,
            continuity,
            merge,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.patch",
        schema: patch_schema,
        defaults: patch_defaults,
        read: patch_read,
        build: patch_build,
        anchors: no_anchors,
        command: command("create", 40, &["patch", "fill", "cap", "close", "hole", "surface", "n-sided", "boundary"]),
        new_component: None,
    }
}

// ---- stitch -------------------------------------------------------------------------------------

fn stitch_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut bodies = FieldSpec::new(
            BODIES,
            "Stitch surfaces",
            FieldKind::Selection {
                filter: EntityFilter::BODY,
                min: 1,
                max: None,
            },
        );
        bodies.tooltip =
            Some("The surface bodies to sew together; a closed result becomes a solid.".into());
        let mut tolerance = expr(TOLERANCE, "Tolerance", Dim::LENGTH, STITCH_TOLERANCE);
        tolerance.tooltip = Some("The largest gap between edges that is closed.".into());
        let mut keep = FieldSpec::new(KEEP_TOOLS, "Keep tools", FieldKind::Bool);
        keep.tooltip = Some("Keep the selected bodies and make the stitched one new.".into());
        DialogSchema {
            kind: "solid.stitch",
            title: "Stitch".into(),
            help: Some("solid.stitch"),
            fields: vec![bodies, tolerance, keep],
        }
    })
}

fn stitch_values(s: &Stitch, design: &Design) -> FieldValues {
    FieldValues::default()
        .with(
            BODIES,
            FieldValue::Selection(s.bodies.iter().copied().map(EntityRef::Body).collect()),
        )
        .with(TOLERANCE, FieldValue::from_expr(&s.tolerance, design))
        .with(KEEP_TOOLS, FieldValue::Bool(s.keep_tools))
}

fn stitch_defaults(init: &DialogInit<'_>) -> FieldValues {
    let mut bodies: Vec<BodyId> = Vec::new();
    for e in init.preselection {
        let b = match e {
            EntityRef::Body(b) => *b,
            EntityRef::Topo(t) if t.kind == TopoKind::Face => t.body,
            _ => continue,
        };
        if !bodies.contains(&b) {
            bodies.push(b);
        }
    }
    FieldValues::default()
        .with(
            BODIES,
            FieldValue::Selection(bodies.into_iter().map(EntityRef::Body).collect()),
        )
        .with(TOLERANCE, FieldValue::expr(STITCH_TOLERANCE))
        .with(KEEP_TOOLS, FieldValue::Bool(false))
}

fn stitch_read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let s = f.as_any().downcast_ref::<Stitch>()?;
    Some(stitch_values(s, design))
}

fn stitch_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut bodies = Vec::new();
    match v.selection(BODIES) {
        Ok(sel) => {
            for e in sel {
                match e {
                    EntityRef::Body(b) => {
                        if !bodies.contains(b) {
                            bodies.push(*b);
                        }
                    }
                    _ => errs.0.push((FieldKey(BODIES), "select bodies".into())),
                }
            }
        }
        Err(e) => errs.0.push(e),
    }
    let tolerance = take_expr(v, TOLERANCE, &mut errs);
    let keep_tools = flag(v, KEEP_TOOLS, &mut errs);
    match tolerance {
        Some(tolerance) if errs.is_empty() => Ok(FeatureBox::new(Stitch {
            bodies,
            tolerance,
            keep_tools,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.stitch",
        schema: stitch_schema,
        defaults: stitch_defaults,
        read: stitch_read,
        build: stitch_build,
        anchors: no_anchors,
        command: command("modify", 60, &["stitch", "sew", "knit", "join", "surface", "solid", "close", "heal"]),
        new_component: None,
    }
}

// ---- unstitch -----------------------------------------------------------------------------------

fn unstitch_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.unstitch",
        title: "Unstitch".into(),
        help: Some("solid.unstitch"),
        fields: vec![faces_field(
            "Faces",
            "Each selected face becomes its own surface body.",
        )],
    })
}

fn unstitch_defaults(init: &DialogInit<'_>) -> FieldValues {
    FieldValues::default().with(FACES, faces_value(&preselected_faces(init)))
}

fn unstitch_read(f: &dyn Feature, _design: &Design) -> Option<FieldValues> {
    let u = f.as_any().downcast_ref::<Unstitch>()?;
    Some(FieldValues::default().with(FACES, faces_value(&u.faces)))
}

fn unstitch_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let faces = read_faces(v, &mut errs);
    if errs.is_empty() {
        Ok(FeatureBox::new(Unstitch { faces }))
    } else {
        Err(errs)
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.unstitch",
        schema: unstitch_schema,
        defaults: unstitch_defaults,
        read: unstitch_read,
        build: unstitch_build,
        anchors: no_anchors,
        command: command("modify", 61, &["unstitch", "separate", "split", "detach", "face", "surface"]),
        new_component: None,
    }
}

// ---- reverse normal -----------------------------------------------------------------------------

fn reverse_schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| DialogSchema {
        kind: "solid.reverse_normal",
        title: "Reverse Surface Normal".into(),
        help: Some("solid.reverse_normal"),
        fields: vec![faces_field(
            "Surfaces",
            "Faces of surface bodies; a face of a stitched surface flips the whole surface.",
        )],
    })
}

fn reverse_defaults(init: &DialogInit<'_>) -> FieldValues {
    FieldValues::default().with(FACES, faces_value(&preselected_faces(init)))
}

fn reverse_read(f: &dyn Feature, _design: &Design) -> Option<FieldValues> {
    let r = f.as_any().downcast_ref::<ReverseNormal>()?;
    Some(FieldValues::default().with(FACES, faces_value(&r.faces)))
}

fn reverse_build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let faces = read_faces(v, &mut errs);
    if errs.is_empty() {
        Ok(FeatureBox::new(ReverseNormal { faces }))
    } else {
        Err(errs)
    }
}

inventory::submit! {
    DialogRegistration {
        kind: "solid.reverse_normal",
        schema: reverse_schema,
        defaults: reverse_defaults,
        read: reverse_read,
        build: reverse_build,
        anchors: no_anchors,
        command: command("modify", 62, &["flip", "orientation", "surface", "face", "invert"]),
        new_component: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::{Document, FeatureId};

    fn topo(kind: TopoKind, key: u32) -> TopoRef {
        TopoRef {
            body: BodyId {
                origin: FeatureId(1),
                slot: 0,
            },
            kind,
            name: amg_doc::naming::TopoName::default(),
            fingerprint: None,
            key,
        }
    }

    fn round_trip(kind: &str, f: FeatureBox) {
        let doc = Document::new("rt");
        let reg = crate::dialog::registration(kind).unwrap();
        let v = (reg.read)(f.get(), doc.design()).unwrap();
        let back = (reg.build)(&v, None).unwrap();
        let v2 = (reg.read)(back.get(), doc.design()).unwrap();
        assert_eq!(v, v2, "{kind}");
    }

    #[test]
    fn every_dialog_round_trips() {
        for c in [
            PatchContinuity::Connected,
            PatchContinuity::Tangent,
            PatchContinuity::Curvature,
        ] {
            for merge in [false, true] {
                round_trip(
                    "solid.patch",
                    FeatureBox::new(Patch {
                        boundary: vec![EntityRef::Topo(topo(TopoKind::Edge, 1))],
                        continuity: c,
                        merge,
                    }),
                );
            }
        }
        let mut s = Stitch::new(vec![topo(TopoKind::Face, 1).body], "0.1 mm");
        round_trip("solid.stitch", FeatureBox::new(s.clone()));
        s.keep_tools = true;
        round_trip("solid.stitch", FeatureBox::new(s));
        round_trip(
            "solid.unstitch",
            FeatureBox::new(Unstitch {
                faces: vec![topo(TopoKind::Face, 1), topo(TopoKind::Face, 2)],
            }),
        );
        round_trip(
            "solid.reverse_normal",
            FeatureBox::new(ReverseNormal {
                faces: vec![topo(TopoKind::Face, 3)],
            }),
        );
    }

    #[test]
    fn defaults_take_the_preselection() {
        let doc = Document::new("defaults");
        let pre = [
            EntityRef::Topo(topo(TopoKind::Edge, 1)),
            EntityRef::Topo(topo(TopoKind::Face, 2)),
        ];
        let init = DialogInit {
            preselection: &pre,
            design: doc.design(),
            evaluated: doc.evaluated(),
        };
        let p = patch_defaults(&init);
        assert_eq!(p.selection(BOUNDARY).unwrap().len(), 1, "only the edge");
        let s = stitch_defaults(&init);
        assert_eq!(
            s.selection(BODIES).unwrap().len(),
            1,
            "the face's body once"
        );
        let r = reverse_defaults(&init);
        assert_eq!(r.selection(FACES).unwrap().len(), 1, "only the face");
    }

    #[test]
    fn bad_picks_are_field_errors() {
        let p = patch_values(&Patch::new(vec![], PatchContinuity::Connected));
        assert!(patch_build(&p, None).is_ok(), "no pick yet builds");
        let face = p.clone().with(
            BOUNDARY,
            FieldValue::Selection(vec![EntityRef::Topo(topo(TopoKind::Face, 1))]),
        );
        assert_eq!(
            patch_build(&face, None).err().unwrap().0[0].0,
            FieldKey(BOUNDARY)
        );
        let bad = p.with(CONTINUITY, FieldValue::Choice("sideways"));
        assert!(patch_build(&bad, None).is_err());
        let doc = Document::new("d");
        let s = stitch_defaults(&DialogInit {
            preselection: &[],
            design: doc.design(),
            evaluated: doc.evaluated(),
        })
        .with(
            BODIES,
            FieldValue::Selection(vec![EntityRef::Topo(topo(TopoKind::Edge, 1))]),
        );
        assert_eq!(
            stitch_build(&s, None).err().unwrap().0[0].0,
            FieldKey(BODIES)
        );
    }
}
