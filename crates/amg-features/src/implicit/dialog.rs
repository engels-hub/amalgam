//! The `implicit.primitive` dialog (IMP-13, so implicit bodies can be made in the app): a shape
//! chooser with the shape's values, and the placement (origin, rotation about X, Y, Z) in a
//! collapsible group. Rendered by the UI-05 generic feature dialog with live preview.

use std::sync::OnceLock;

use amg_doc::{Design, Dim, Evaluated, Expr, Feature, FeatureBox};

use super::{ImplicitPrimitiveFeature, PlacementParams, PrimitiveParams};
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogInit, DialogRegistration,
    DialogSchema, DragRange, FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
    ManipAnchor,
};

/// The feature kind.
pub const KIND: &str = "implicit.primitive";

const SHAPE: &str = "shape";
const PLACEMENT: &str = "Placement";

// Option labels differ from every field label (the UI harness finds fields by label).
const SHAPES: [(&str, &str); 6] = [
    ("sphere", "Sphere"),
    ("box", "Box"),
    ("cylinder", "Cylinder"),
    ("capsule", "Capsule"),
    ("cone", "Cone"),
    ("torus", "Torus"),
];

/// Value fields: key, label, dimension, default, the shapes that show it.
const VALUES: [(&str, &str, Dim, &str, &[&str]); 16] = [
    (
        "radius",
        "Radius",
        Dim::LENGTH,
        "10 mm",
        &["sphere", "cylinder", "capsule"],
    ),
    ("size_x", "Size X", Dim::LENGTH, "20 mm", &["box"]),
    ("size_y", "Size Y", Dim::LENGTH, "20 mm", &["box"]),
    ("size_z", "Size Z", Dim::LENGTH, "20 mm", &["box"]),
    (
        "corner_radius",
        "Corner radius",
        Dim::LENGTH,
        "0 mm",
        &["box"],
    ),
    (
        "height",
        "Height",
        Dim::LENGTH,
        "20 mm",
        &["cylinder", "cone"],
    ),
    ("a_x", "Start X", Dim::LENGTH, "0 mm", &["capsule"]),
    ("a_y", "Start Y", Dim::LENGTH, "0 mm", &["capsule"]),
    ("a_z", "Start Z", Dim::LENGTH, "-10 mm", &["capsule"]),
    ("b_x", "End X", Dim::LENGTH, "0 mm", &["capsule"]),
    ("b_y", "End Y", Dim::LENGTH, "0 mm", &["capsule"]),
    ("b_z", "End Z", Dim::LENGTH, "10 mm", &["capsule"]),
    (
        "base_radius",
        "Base radius",
        Dim::LENGTH,
        "10 mm",
        &["cone"],
    ),
    ("top_radius", "Top radius", Dim::LENGTH, "0 mm", &["cone"]),
    ("major", "Major radius", Dim::LENGTH, "15 mm", &["torus"]),
    ("minor", "Minor radius", Dim::LENGTH, "4 mm", &["torus"]),
];

/// Placement fields: key, label, dimension, default.
const PLACE: [(&str, &str, Dim, &str); 6] = [
    ("origin_x", "Origin X", Dim::LENGTH, "0 mm"),
    ("origin_y", "Origin Y", Dim::LENGTH, "0 mm"),
    ("origin_z", "Origin Z", Dim::LENGTH, "0 mm"),
    ("rotation_x", "Rotation X", Dim::ANGLE, "0 deg"),
    ("rotation_y", "Rotation Y", Dim::ANGLE, "0 deg"),
    ("rotation_z", "Rotation Z", Dim::ANGLE, "0 deg"),
];

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut fields = vec![FieldSpec::new(
            SHAPE,
            "Shape",
            FieldKind::Choice {
                options: SHAPES
                    .iter()
                    .map(|(id, l)| ChoiceOption::new(id, l))
                    .collect(),
                style: ChoiceStyle::Dropdown,
            },
        )];
        for &(key, label, dim, default, shapes) in &VALUES {
            let mut f = FieldSpec::new(key, label, FieldKind::Expr { dim, default });
            f.visible_if = Some(Condition::Any(
                shapes
                    .iter()
                    .map(|s| Condition::Is(FieldKey(SHAPE), FieldValue::Choice(s)))
                    .collect(),
            ));
            if !key.starts_with("a_") && !key.starts_with("b_") {
                f.drag_range = Some(if key == "corner_radius" || key == "top_radius" {
                    DragRange::between(0.0, f64::INFINITY)
                } else {
                    DragRange::positive()
                });
            }
            fields.push(f);
        }
        for &(key, label, dim, default) in &PLACE {
            let mut f = FieldSpec::new(key, label, FieldKind::Expr { dim, default });
            f.group = Some(PLACEMENT.to_owned());
            fields.push(f);
        }
        DialogSchema {
            kind: KIND,
            title: "Implicit Primitive".into(),
            help: Some(KIND),
            fields,
        }
    })
}

fn inline(s: &str) -> Expr {
    Expr::Inline(amg_doc::ExprSrc(s.to_owned()))
}

/// The dialog values of a primitive feature (hidden fields keep their defaults).
fn values_of(f: &ImplicitPrimitiveFeature, design: &Design) -> FieldValues {
    let mut v = FieldValues::default();
    for &(key, _, _, default, _) in &VALUES {
        v = v.with(key, FieldValue::from_expr(&inline(default), design));
    }
    let set =
        |v: FieldValues, key: &'static str, e: &Expr| v.with(key, FieldValue::from_expr(e, design));
    let shape = match &f.shape {
        PrimitiveParams::Sphere { radius } => {
            v = set(v, "radius", radius);
            "sphere"
        }
        PrimitiveParams::Box {
            size,
            corner_radius,
        } => {
            for (k, e) in ["size_x", "size_y", "size_z"].into_iter().zip(size) {
                v = set(v, k, e);
            }
            v = set(v, "corner_radius", corner_radius);
            "box"
        }
        PrimitiveParams::Cylinder { radius, height } => {
            v = set(v, "radius", radius);
            v = set(v, "height", height);
            "cylinder"
        }
        PrimitiveParams::Capsule { a, b, radius } => {
            for (k, e) in ["a_x", "a_y", "a_z"].into_iter().zip(a) {
                v = set(v, k, e);
            }
            for (k, e) in ["b_x", "b_y", "b_z"].into_iter().zip(b) {
                v = set(v, k, e);
            }
            v = set(v, "radius", radius);
            "capsule"
        }
        PrimitiveParams::Cone {
            base_radius,
            top_radius,
            height,
        } => {
            v = set(v, "base_radius", base_radius);
            v = set(v, "top_radius", top_radius);
            v = set(v, "height", height);
            "cone"
        }
        PrimitiveParams::Torus { major, minor } => {
            v = set(v, "major", major);
            v = set(v, "minor", minor);
            "torus"
        }
    };
    let place = f.placement.origin.iter().chain(&f.placement.rotation);
    for (&(key, ..), e) in PLACE.iter().zip(place) {
        v = set(v, key, e);
    }
    v.with(SHAPE, FieldValue::Choice(shape))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    values_of(
        &ImplicitPrimitiveFeature::new(PrimitiveParams::sphere("10 mm")),
        init.design,
    )
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let p = f.as_any().downcast_ref::<ImplicitPrimitiveFeature>()?;
    Some(values_of(p, design))
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let mut take = |key: &'static str| match v.expr(key) {
        Ok(e) => e,
        Err(e) => {
            errs.0.push(e);
            inline("0")
        }
    };
    let shape_id = v.choice(SHAPE, "sphere");
    let shape = match shape_id {
        Ok("sphere") => Some(PrimitiveParams::Sphere {
            radius: take("radius"),
        }),
        Ok("box") => Some(PrimitiveParams::Box {
            size: ["size_x", "size_y", "size_z"].map(&mut take),
            corner_radius: take("corner_radius"),
        }),
        Ok("cylinder") => Some(PrimitiveParams::Cylinder {
            radius: take("radius"),
            height: take("height"),
        }),
        Ok("capsule") => Some(PrimitiveParams::Capsule {
            a: ["a_x", "a_y", "a_z"].map(&mut take),
            b: ["b_x", "b_y", "b_z"].map(&mut take),
            radius: take("radius"),
        }),
        Ok("cone") => Some(PrimitiveParams::Cone {
            base_radius: take("base_radius"),
            top_radius: take("top_radius"),
            height: take("height"),
        }),
        Ok("torus") => Some(PrimitiveParams::Torus {
            major: take("major"),
            minor: take("minor"),
        }),
        Ok(other) => {
            errs.0
                .push((FieldKey(SHAPE), format!("unknown shape `{other}`")));
            None
        }
        Err(e) => {
            errs.0.push(e);
            None
        }
    };
    let mut place = PLACE.map(|(key, ..)| match v.expr(key) {
        Ok(e) => e,
        Err(e) => {
            errs.0.push(e);
            inline("0")
        }
    });
    let rotation = [3, 4, 5].map(|i| std::mem::replace(&mut place[i], inline("0")));
    let origin = [0, 1, 2].map(|i| std::mem::replace(&mut place[i], inline("0")));
    match shape {
        Some(shape) if errs.is_empty() => Ok(FeatureBox::new(ImplicitPrimitiveFeature::placed(
            shape,
            PlacementParams { origin, rotation },
        ))),
        _ => Err(errs),
    }
}

fn anchors(_: &dyn Feature, _: &Design, _: &Evaluated) -> Vec<ManipAnchor> {
    Vec::new()
}

inventory::submit! {
    DialogRegistration {
        kind: KIND,
        schema,
        defaults,
        read,
        build,
        anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 90,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &[
                "implicit", "sdf", "primitive", "sphere", "box", "cylinder", "capsule", "cone",
                "torus", "field",
            ],
        },
        new_component: None,
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "test code")]

    use super::*;

    fn every_shape() -> Vec<ImplicitPrimitiveFeature> {
        [
            PrimitiveParams::sphere("7 mm"),
            PrimitiveParams::Box {
                size: ["1 mm", "2 mm", "3 mm"].map(inline),
                corner_radius: inline("0.25 mm"),
            },
            PrimitiveParams::cylinder("4 mm", "9 mm"),
            PrimitiveParams::capsule(["1 mm", "2 mm", "3 mm"], ["4 mm", "5 mm", "6 mm"], "2 mm"),
            PrimitiveParams::cone("5 mm", "1 mm", "8 mm"),
            PrimitiveParams::torus("12 mm", "3 mm"),
        ]
        .into_iter()
        .map(|s| {
            ImplicitPrimitiveFeature::placed(
                s,
                PlacementParams::at(["1 mm", "-2 mm", "3 mm"])
                    .rotated(["10 deg", "0 deg", "45 deg"]),
            )
        })
        .collect()
    }

    #[test]
    fn read_then_build_gives_the_same_feature_for_every_shape() {
        let design = Design::new("dialog");
        for f in every_shape() {
            let v = values_of(&f, &design);
            let built = build(&v, None).unwrap();
            let back = built
                .as_any()
                .downcast_ref::<ImplicitPrimitiveFeature>()
                .unwrap();
            assert_eq!(back, &f);
        }
    }

    #[test]
    fn schema_keys_and_labels_are_unique_and_defaults_build() {
        let s = schema();
        let mut keys: Vec<_> = s.fields.iter().map(|f| f.key).collect();
        let mut labels: Vec<_> = s.fields.iter().map(|f| f.label.clone()).collect();
        keys.sort();
        keys.dedup();
        labels.sort();
        labels.dedup();
        assert_eq!(keys.len(), s.fields.len());
        assert_eq!(labels.len(), s.fields.len());
        let design = Design::new("dialog");
        let v = values_of(
            &ImplicitPrimitiveFeature::new(PrimitiveParams::sphere("10 mm")),
            &design,
        );
        assert!(build(&v, None).is_ok());
        assert!(crate::dialog::registration(KIND).is_some());
    }
}
