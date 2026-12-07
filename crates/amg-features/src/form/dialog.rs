//! Generic dialog (UI-05) of `form.convert`, Design > Solid > Modify: Convert Form.

use std::sync::OnceLock;

use amg_doc::{
    BodyId, Design, Dim, EntityRef, Evaluated, Feature, FeatureBox, FeatureId, ParamTable,
    UnitPrefs,
};
use amg_subd::convert::{BrepOpts, ExtraordinaryMode};

use super::{ConvertTarget, DEFAULT_CHORD_TOL, FormConvertFeature};
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogInit, DialogRegistration,
    DialogSchema, DragRange, EntityFilter, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue,
    FieldValues, ManipAnchor,
};
use crate::mesh::OutputMode;

const BODY: &str = "body";
const TARGET: &str = "target";
const STAR_POINTS: &str = "star_points";
const PACKED: &str = "packed";
const TOLERANCE: &str = "tolerance";
const OUTPUT: &str = "output";

const BREP: &str = "brep";
const MESH: &str = "mesh";
const SMOOTH: &str = "smooth";
const APPROXIMATE: &str = "approximate";
const REPLACE: &str = "replace";
const NEW_BODY: &str = "new_body";

/// No body picked yet: the feature builds (the field's `min: 1` keeps OK off). Documents never
/// give a feature the id 0 and refuse inputs from it.
const UNPICKED: BodyId = BodyId {
    origin: FeatureId(0),
    slot: 0,
};

fn choice(
    key: &'static str,
    label: &str,
    tooltip: &str,
    options: [(&'static str, &str); 2],
) -> FieldSpec {
    let mut f = FieldSpec::new(
        key,
        label,
        FieldKind::Choice {
            options: options
                .iter()
                .map(|(id, l)| ChoiceOption::new(id, l))
                .collect(),
            style: ChoiceStyle::Dropdown,
        },
    );
    f.tooltip = Some(tooltip.to_owned());
    f
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let target_is =
            |id: &'static str| Some(Condition::Is(FieldKey(TARGET), FieldValue::Choice(id)));
        let mut body = FieldSpec::new(
            BODY,
            "Body",
            FieldKind::Selection {
                filter: EntityFilter::BODY,
                min: 1,
                max: Some(1),
            },
        );
        body.tooltip = Some("A Form body.".into());
        let target = choice(
            TARGET,
            "Convert to",
            "B-rep: a solid (or a surface, if the form is open). Mesh: triangles.",
            [(BREP, "B-rep"), (MESH, "Mesh")],
        );
        let mut star = choice(
            STAR_POINTS,
            "Star points",
            "How the faces meet where other than four cage edges join.",
            [(SMOOTH, "Smooth (G1)"), (APPROXIMATE, "Approximate")],
        );
        star.visible_if = target_is(BREP);
        let mut packed = FieldSpec::new(PACKED, "Merge regular faces", FieldKind::Bool);
        packed.tooltip = Some(
            "Fewer, larger faces: one for each grid of faces without creases or star points. \
             Adding or removing form faces or creases can change which faces are merged."
                .into(),
        );
        packed.visible_if = target_is(BREP);
        let mut tol = FieldSpec::new(
            TOLERANCE,
            "Tolerance",
            FieldKind::Expr {
                dim: Dim::LENGTH,
                default: "0.01 mm",
            },
        );
        tol.tooltip = Some("Largest distance between the triangles and the smooth surface.".into());
        tol.drag_range = Some(DragRange::positive());
        tol.visible_if = target_is(MESH);
        let output = choice(
            OUTPUT,
            "Output",
            "Replace the body, or keep it and create a new body.",
            [(REPLACE, "Replace body"), (NEW_BODY, "New body")],
        );
        DialogSchema {
            kind: "form.convert",
            title: "Convert Form".into(),
            help: Some("form.convert"),
            fields: vec![body, target, star, packed, tol, output],
        }
    })
}

fn values(body: Option<BodyId>, target: ConvertTarget, output: OutputMode) -> FieldValues {
    let (kind, brep, tol) = match target {
        ConvertTarget::Brep(o) => (BREP, o, DEFAULT_CHORD_TOL),
        ConvertTarget::Mesh { chord_tol } => (MESH, BrepOpts::default(), chord_tol),
    };
    let star = match brep.extraordinary {
        ExtraordinaryMode::G1 => SMOOTH,
        ExtraordinaryMode::Approximate => APPROXIMATE,
    };
    let output = match output {
        OutputMode::Replace => REPLACE,
        OutputMode::NewBody => NEW_BODY,
    };
    FieldValues::default()
        .with(
            BODY,
            FieldValue::Selection(body.into_iter().map(EntityRef::Body).collect()),
        )
        .with(TARGET, FieldValue::Choice(kind))
        .with(STAR_POINTS, FieldValue::Choice(star))
        .with(PACKED, FieldValue::Bool(brep.packed))
        .with(TOLERANCE, FieldValue::expr(&format!("{tol} mm")))
        .with(OUTPUT, FieldValue::Choice(output))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let body = init.preselection.iter().find_map(|e| match e {
        EntityRef::Body(b) => Some(*b),
        _ => None,
    });
    values(
        body,
        ConvertTarget::Brep(BrepOpts::default()),
        OutputMode::Replace,
    )
}

fn read(f: &dyn Feature, _design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<FormConvertFeature>()?;
    let body = (f.body != UNPICKED).then_some(f.body);
    Some(values(body, f.target, f.output))
}

/// A constant length, mm. The feature stores a number, so parameters cannot drive it, and the
/// unit must be written because `build` does not know the document's default unit.
fn constant_length(v: &FieldValues, key: &'static str) -> Result<f64, (FieldKey, String)> {
    let hint = || {
        (
            FieldKey(key),
            "enter a length with its unit, e.g. 0.01 mm".to_owned(),
        )
    };
    let src = match v.get(key) {
        None => return Ok(DEFAULT_CHORD_TOL),
        Some(FieldValue::Expr { src, .. }) => src,
        Some(_) => return Err(hint()),
    };
    let q = ParamTable::default()
        .try_eval(src, None, &UnitPrefs::default())
        .map_err(|_| hint())?;
    if q.dim != Dim::LENGTH {
        return Err(hint());
    }
    if !(q.value.is_finite() && q.value > 0.0) {
        return Err((FieldKey(key), "must be greater than 0".to_owned()));
    }
    Ok(q.value)
}

fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut pick = |key: &'static str, default: &'static str| {
        v.choice(key, default).unwrap_or_else(|e| {
            errs.0.push(e);
            default
        })
    };
    let target = pick(TARGET, BREP);
    let star = pick(STAR_POINTS, SMOOTH);
    let output = match pick(OUTPUT, REPLACE) {
        NEW_BODY => OutputMode::NewBody,
        _ => OutputMode::Replace,
    };
    let body = match v.selection(BODY) {
        Ok([]) => UNPICKED,
        Ok([EntityRef::Body(b)]) => *b,
        Ok(_) => {
            errs.0.push((FieldKey(BODY), "select one Form body".into()));
            UNPICKED
        }
        Err(e) => {
            errs.0.push(e);
            UNPICKED
        }
    };
    let target = if target == MESH {
        let chord_tol = constant_length(v, TOLERANCE).unwrap_or_else(|e| {
            errs.0.push(e);
            DEFAULT_CHORD_TOL
        });
        ConvertTarget::Mesh { chord_tol }
    } else {
        // Options without a field keep the edited feature's value.
        let old = old
            .and_then(|f| f.as_any().downcast_ref::<FormConvertFeature>())
            .and_then(|f| match f.target {
                ConvertTarget::Brep(o) => Some(o),
                ConvertTarget::Mesh { .. } => None,
            })
            .unwrap_or_default();
        ConvertTarget::Brep(BrepOpts {
            extraordinary: if star == APPROXIMATE {
                ExtraordinaryMode::Approximate
            } else {
                ExtraordinaryMode::G1
            },
            packed: v.flag(PACKED).unwrap_or_else(|e| {
                errs.0.push(e);
                false
            }),
            ..old
        })
    };
    if !errs.is_empty() {
        return Err(errs);
    }
    Ok(FeatureBox::new(FormConvertFeature {
        body,
        target,
        output,
    }))
}

fn no_anchors(_: &dyn Feature, _: &Design, _: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: "form.convert",
        schema,
        defaults,
        read,
        build,
        anchors: no_anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "modify",
            order: 100,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            // Not "mesh": a search for "Convert Mesh" has to find that command first.
            keywords: &["subd", "nurbs", "brep", "solid"],
        },
        new_component: None,
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "test code")]

    use amg_doc::{Command, Document};

    use super::*;

    const B: BodyId = BodyId {
        origin: FeatureId(1),
        slot: 0,
    };

    fn build_one(v: &FieldValues, old: Option<&dyn Feature>) -> FormConvertFeature {
        let b = build(v, old).unwrap();
        b.get()
            .as_any()
            .downcast_ref::<FormConvertFeature>()
            .unwrap()
            .clone()
    }

    #[test]
    fn the_dialog_reads_back_what_it_builds() {
        let doc = Document::new("dialog");
        let mut new_body = FormConvertFeature::mesh(B, 0.025);
        new_body.output = OutputMode::NewBody;
        let custom = FormConvertFeature::brep(
            B,
            BrepOpts {
                extraordinary: ExtraordinaryMode::Approximate,
                packed: true,
                sew_tol: 1e-5,
            },
        );
        for f in [
            FormConvertFeature::brep(B, BrepOpts::default()),
            FormConvertFeature::mesh(B, 1e-4),
            new_body,
            custom,
        ] {
            let v = read(&f, doc.design()).unwrap();
            assert_eq!(build_one(&v, Some(&f)), f);
        }
        // The "Merge regular faces" checkbox, off by default.
        let packed = BrepOpts {
            packed: true,
            ..BrepOpts::default()
        };
        let f = FormConvertFeature::brep(B, packed);
        assert_eq!(build_one(&read(&f, doc.design()).unwrap(), None), f);
        assert!(!BrepOpts::default().packed);
    }

    #[test]
    fn defaults_convert_the_preselected_body_to_a_brep() {
        let doc = Document::new("dialog");
        let init = |pre| DialogInit {
            preselection: pre,
            design: doc.design(),
            evaluated: doc.evaluated(),
        };
        let v = defaults(&init(&[EntityRef::Body(B)]));
        assert_eq!(
            build_one(&v, None),
            FormConvertFeature::brep(B, BrepOpts::default())
        );
        // Nothing picked: builds and reads back as nothing picked, but no document takes it.
        let v = defaults(&init(&[]));
        let f = build_one(&v, None);
        assert_eq!(read(&f, doc.design()).unwrap(), v);
        let mut other = Document::new("refuses");
        let context = other.design().root();
        let add = Command::AddFeature {
            at: None,
            feature: FeatureBox::new(f),
            context,
            name: None,
        };
        assert!(other.apply(add).is_err());
        // Two bodies are refused at once.
        let two = v.with(BODY, FieldValue::Selection(vec![EntityRef::Body(B); 2]));
        assert_eq!(build(&two, None).unwrap_err().0[0].0, FieldKey(BODY));
    }

    #[test]
    fn the_tolerance_is_a_positive_length_with_a_unit() {
        let mesh = |src: &str| {
            values(
                Some(B),
                ConvertTarget::Mesh { chord_tol: 0.01 },
                OutputMode::Replace,
            )
            .with(TOLERANCE, FieldValue::expr(src))
        };
        assert_eq!(
            build_one(&mesh("0.001 in"), None),
            FormConvertFeature::mesh(B, 0.0254)
        );
        for bad in ["", "0.01", "d1", "0 mm", "-1 mm", "2 deg"] {
            let e = build(&mesh(bad), None).unwrap_err();
            assert_eq!(e.0.len(), 1, "{bad}");
            assert_eq!(e.0[0].0, FieldKey(TOLERANCE), "{bad}");
        }
    }
}
