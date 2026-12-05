//! Generic dialog (UI-05) of Automated Modeling (`implicit.connect`, IMP-10), Design > Solid >
//! Create: connect faces, obstacle bodies, clearance, tube diameter, smoothness and whether the
//! faces are covered. The preselection fills the faces (picked faces) and the obstacles
//! (picked bodies). The preview recomputes in the dialog's preview job (busy spinner after the
//! grace); the result is ray-marched (IMP-05) until it is meshed for display.

use std::sync::OnceLock;

use amg_doc::{Design, EntityRef, Feature, FeatureBox, TopoKind, TopoRef};

use super::connect::{
    CONNECT_KIND, DEFAULT_CLEARANCE, DEFAULT_SMOOTHNESS, DEFAULT_TUBE_DIAMETER,
    ImplicitConnectFeature,
};
use super::modeling_dialog::{
    bodies, body_refs, expr, faces_value, no_anchors, preselected, read_bodies, read_expr,
    read_faces, read_flag,
};
use crate::dialog::{
    CommandMeta, DialogInit, DialogRegistration, DialogSchema, DragRange, EntityFilter,
    FieldErrors, FieldKey, FieldKind, FieldSpec, FieldValue, FieldValues,
};

/// Key of the connect-faces selection.
pub const FACES: &str = "faces";
/// Key of the obstacle-bodies selection.
pub const OBSTACLES: &str = "obstacles";
const CLEARANCE: &str = "clearance";
const TUBE_DIAMETER: &str = "tube_diameter";
const SMOOTHNESS: &str = "smoothness";
const COVER_FACES: &str = "cover_faces";

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut faces = FieldSpec::new(
            FACES,
            "Connect faces",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::MESH_FACE_GROUP,
                min: 2,
                max: None,
            },
        );
        faces.tooltip = Some(
            "Faces the generated shape connects (solid faces or mesh face groups); at least two."
                .into(),
        );
        let mut obstacles = bodies(OBSTACLES, "Obstacle bodies", 0, None);
        obstacles.tooltip = Some(
            "Bodies the shape keeps the clearance away from (implicit, mesh or solid).".into(),
        );
        let mut clearance = expr(
            CLEARANCE,
            "Clearance",
            DEFAULT_CLEARANCE,
            DragRange::between(0.0, f64::INFINITY),
        );
        clearance.tooltip = Some("Smallest distance from the shape to every obstacle.".into());
        let mut tube = expr(
            TUBE_DIAMETER,
            "Tube diameter",
            DEFAULT_TUBE_DIAMETER,
            DragRange::positive(),
        );
        tube.tooltip = Some("Diameter of the generated tubes; face pads are half as thick.".into());
        let mut smooth = expr(
            SMOOTHNESS,
            "Smoothness",
            DEFAULT_SMOOTHNESS,
            DragRange::between(0.0, f64::INFINITY),
        );
        smooth.tooltip = Some(
            "Blend radius where tubes meet each other and the faces; also rounds the cuts \
             around obstacles. 0 gives sharp joins."
                .into(),
        );
        let mut cover = FieldSpec::new(COVER_FACES, "Cover faces", FieldKind::Bool);
        cover.tooltip =
            Some("Cover each connect face with a pad; off: the tube alone meets the face.".into());
        DialogSchema {
            kind: CONNECT_KIND,
            title: "Automated Modeling".into(),
            help: Some(CONNECT_KIND),
            fields: vec![faces, obstacles, clearance, tube, smooth, cover],
        }
    })
}

fn values(f: &ImplicitConnectFeature, design: &Design) -> FieldValues {
    FieldValues::default()
        .with(FACES, faces_value(&f.faces))
        .with(OBSTACLES, body_refs(f.obstacles.iter().copied()))
        .with(CLEARANCE, FieldValue::from_expr(&f.clearance, design))
        .with(
            TUBE_DIAMETER,
            FieldValue::from_expr(&f.tube_diameter, design),
        )
        .with(SMOOTHNESS, FieldValue::from_expr(&f.smoothness, design))
        .with(COVER_FACES, FieldValue::Bool(f.cover_faces))
}

/// Picked faces become the connect faces, picked bodies the obstacles.
fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let faces: Vec<TopoRef> = init
        .preselection
        .iter()
        .filter_map(|e| match e {
            EntityRef::Topo(t) if matches!(t.kind, TopoKind::Face | TopoKind::FaceGroup) => {
                Some(t.clone())
            }
            _ => None,
        })
        .collect();
    FieldValues::default()
        .with(FACES, faces_value(&faces))
        .with(OBSTACLES, body_refs(preselected(init)))
        .with(CLEARANCE, FieldValue::expr(DEFAULT_CLEARANCE))
        .with(TUBE_DIAMETER, FieldValue::expr(DEFAULT_TUBE_DIAMETER))
        .with(SMOOTHNESS, FieldValue::expr(DEFAULT_SMOOTHNESS))
        .with(COVER_FACES, FieldValue::Bool(true))
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<ImplicitConnectFeature>()?;
    Some(values(f, design))
}

fn build(v: &FieldValues, _old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let mut errs = FieldErrors::default();
    let faces = read_faces(v, FACES, &mut errs);
    let obstacles = read_bodies(v, OBSTACLES, &mut errs);
    if faces.iter().any(|r| obstacles.contains(&r.body)) {
        errs.0.push((
            FieldKey(OBSTACLES),
            "a body with a connect face can't also be an obstacle".into(),
        ));
    }
    let clearance = read_expr(v, CLEARANCE, &mut errs);
    let tube_diameter = read_expr(v, TUBE_DIAMETER, &mut errs);
    let smoothness = read_expr(v, SMOOTHNESS, &mut errs);
    let cover_faces = read_flag(v, COVER_FACES, &mut errs);
    if errs.is_empty() {
        Ok(FeatureBox::new(ImplicitConnectFeature {
            faces,
            obstacles,
            clearance,
            tube_diameter,
            smoothness,
            cover_faces,
        }))
    } else {
        Err(errs)
    }
}

inventory::submit! {
    DialogRegistration {
        kind: CONNECT_KIND,
        schema,
        defaults,
        read,
        build,
        anchors: no_anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 92,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &[
                "automated modeling", "connect", "connect faces", "bridge", "generate",
                "obstacle", "avoid", "clearance", "tube", "organic", "implicit",
            ],
        },
        new_component: None,
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]

    use super::*;

    #[test]
    fn the_dialog_round_trips_a_feature() {
        let design = Design::new("imp10");
        let f = ImplicitConnectFeature::new(Vec::new(), Vec::new())
            .with_sizes("1.5 mm", "4 mm", "0 mm");
        let mut g = f.clone();
        g.cover_faces = false;
        for f in [f, g] {
            let v = values(&f, &design);
            let back = build(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
            let back = back.downcast_ref::<ImplicitConnectFeature>().cloned();
            assert_eq!(back.as_ref(), Some(&f));
        }
        let keys: Vec<&str> = schema().fields.iter().map(|f| f.key.0).collect();
        assert_eq!(
            keys,
            [
                FACES,
                OBSTACLES,
                CLEARANCE,
                TUBE_DIAMETER,
                SMOOTHNESS,
                COVER_FACES
            ]
        );
    }
}
