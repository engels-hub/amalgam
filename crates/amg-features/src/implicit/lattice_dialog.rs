//! The Volumetric Lattice dialog (UI-05 generic renderer; Design > Solid > Create), Fusion /
//! nTop style:
//!
//! - **Body**: the solid, mesh or implicit body to fill (the preselection fills it).
//! - **Cell**: the family (surface = TPMS, or struts) as an icon row, then the cell gallery of
//!   that family with pictograms generated from the cell geometry ([`super::cell_pictogram`]),
//!   and for surfaces the mode (sheet, network, inverse network) with its own pictograms.
//! - **Cell size** (one value, or one per axis) and the **Orientation** of the lattice frame.
//! - **Thickness**: uniform, or graded by a field (a formula in x, y, z, the distance to a body
//!   or to picked faces) through a ramp.
//! - **Skin** with its thickness and the open faces, **Solid regions** (faces and distance),
//!   the **minimum feature** size; the **Advanced** body-field choice shows only when a feature
//!   uses a non-automatic field (scripts), so the dialog fits a 720 pt screen (UI-25).
//!
//! The preview recompute runs as a job (the dialog shows its busy spinner after the grace) and
//! the preview body is ray-marched (IMP-05). Live guides draw one lattice cell at the body's
//! centre in the lattice frame (so cell size and rotation are visible before the preview
//! lands) and list the cell count and the minimum-feature warnings under the fields; the
//! committed feature reports the same warnings as its health.

use std::sync::OnceLock;

use amg_core::{Aabb3, Dimension, Point3, Transform, Vec3};
use amg_doc::{BodyGeom, ComponentId, Design, Evaluated, Expr, Feature, FeatureBox, FeatureError};
use amg_implicit::{StrutCell, TpmsKind, TpmsMode};

use super::DEFAULT_MIN_FEATURE;
#[cfg(test)]
use super::ThicknessParam;
use super::lattice::{
    BodyFieldParam, CellSizeParam, LatticeCellParam, LatticeFeature, SkinParams, SolidRegionParams,
    lattice_rotation, lattice_values, min_feature_warnings,
};
use super::modeling_dialog::{
    BODY, GradedDefaults, OUTPUT, bodies, body_refs, choice, expr, faces_value, graded_fields,
    graded_values, no_anchors, output_field, output_id, preselected, read_body, read_expr,
    read_faces, read_flag, read_graded, read_output,
};
use super::pictogram::{
    cell_pictogram, mode_pictogram, strut_family_pictogram, surface_family_pictogram,
};
use crate::dialog::{
    ChoiceOption, ChoiceStyle, CommandMeta, Condition, DialogGuides, DialogInit,
    DialogRegistration, DialogSchema, DragRange, EntityFilter, FieldErrors, FieldKey, FieldKind,
    FieldSpec, FieldValue, FieldValues, GuideRegistration,
};

/// The feature kind.
pub const LATTICE_KIND: &str = "implicit.lattice";

const FAMILY: &str = "family";
const TPMS_CELL: &str = "tpms_cell";
const TPMS_MODE: &str = "tpms_mode";
const STRUT_CELL: &str = "strut_cell";
const CELL_SIZE: &str = "cell_size";
const PER_AXIS: &str = "per_axis";
const CELL_Y: &str = "cell_y";
const CELL_Z: &str = "cell_z";
const ROT: [&str; 3] = ["rotation_x", "rotation_y", "rotation_z"];
const SKIN: &str = "skin";
const SKIN_THICKNESS: &str = "skin_thickness";
const OPEN_FACES: &str = "open_faces";
const SOLID_FACES: &str = "solid_faces";
const SOLID_DISTANCE: &str = "solid_distance";
const MIN_FEATURE: &str = "min_feature";
const BODY_FIELD: &str = "body_field";
const BODY_CELL: &str = "body_cell";

const FAMILIES: [(&str, &str); 2] = [("surface", "Surface (TPMS)"), ("strut", "Struts")];
const TPMS_CELLS: [(&str, &str, TpmsKind); 5] = [
    ("gyroid", "Gyroid", TpmsKind::Gyroid),
    ("schwarz_p", "Schwarz P", TpmsKind::SchwarzP),
    ("diamond", "Schwarz D", TpmsKind::Diamond),
    ("neovius", "Neovius", TpmsKind::Neovius),
    ("lidinoid", "Lidinoid", TpmsKind::Lidinoid),
];
const TPMS_MODES: [(&str, &str, TpmsMode); 3] = [
    ("sheet", "Sheet", TpmsMode::Sheet),
    ("network", "Network", TpmsMode::Network),
    ("inverse", "Inverse network", TpmsMode::NetworkInverse),
];
const STRUT_CELLS: [(&str, &str, StrutCell); 6] = [
    ("cubic", "Cubic", StrutCell::Cubic),
    ("bcc", "BCC", StrutCell::Bcc),
    ("fcc", "FCC", StrutCell::Fcc),
    ("octet", "Octet", StrutCell::Octet),
    ("kelvin", "Kelvin", StrutCell::Kelvin),
    ("diamond", "Diamond", StrutCell::Diamond),
];
/// Choice id of a custom strut cell (made by a script; kept when the dialog edits it).
const CUSTOM: &str = "custom";
const BODY_FIELDS: [(&str, &str); 3] = [
    ("auto", "Automatic"),
    ("exact", "Exact"),
    ("sampled", "Sampled grid"),
];

const THICKNESS: GradedDefaults = GradedDefaults {
    noun: "Thickness",
    value: "0.8 mm",
    from: "0.6 mm",
    to: "1.2 mm",
    signed: false,
    faces: true,
};

/// The option ids of the cell gallery: (field key, option id, cell) for every built-in cell.
pub fn cell_option_ids() -> Vec<(&'static str, &'static str, LatticeCellParam)> {
    let mut out: Vec<(&'static str, &'static str, LatticeCellParam)> = TPMS_CELLS
        .iter()
        .map(|(id, _, k)| {
            (
                TPMS_CELL,
                *id,
                LatticeCellParam::Tpms {
                    kind: *k,
                    mode: TpmsMode::Sheet,
                },
            )
        })
        .collect();
    out.extend(
        STRUT_CELLS
            .iter()
            .map(|(id, _, c)| (STRUT_CELL, *id, LatticeCellParam::Strut(*c))),
    );
    out
}

/// Leaks generated SVG bytes once (the schema is built once and lives for the program).
fn leak(svg: Vec<u8>) -> &'static [u8] {
    Box::leak(svg.into_boxed_slice())
}

fn icon_row(
    key: &'static str,
    label: &str,
    opts: Vec<(&'static str, &str, &'static [u8])>,
) -> FieldSpec {
    FieldSpec::new(
        key,
        label,
        FieldKind::Choice {
            options: opts
                .into_iter()
                .map(|(id, l, icon)| ChoiceOption {
                    id,
                    label: l.to_owned(),
                    icon_svg: Some(icon),
                })
                .collect(),
            style: ChoiceStyle::IconRow,
        },
    )
}

fn is(k: &'static str, id: &'static str) -> Condition {
    Condition::Is(FieldKey(k), FieldValue::Choice(id))
}

fn schema() -> &'static DialogSchema {
    static S: OnceLock<DialogSchema> = OnceLock::new();
    S.get_or_init(|| {
        let mut body = bodies(BODY, "Body", 1, Some(1));
        body.tooltip = Some(
            "The solid, mesh or implicit body to fill; the result is an implicit body.".into(),
        );
        let mut family = icon_row(
            FAMILY,
            "Cell family",
            vec![
                ("surface", FAMILIES[0].1, leak(surface_family_pictogram())),
                ("strut", FAMILIES[1].1, leak(strut_family_pictogram())),
            ],
        );
        family.tooltip = Some(
            "Surface: triply periodic minimal surfaces (smooth, self-supporting walls). \
             Struts: beam cells."
                .into(),
        );
        let mut tpms = icon_row(
            TPMS_CELL,
            "Surface cell",
            TPMS_CELLS
                .iter()
                .map(|(id, l, k)| {
                    let c = LatticeCellParam::Tpms {
                        kind: *k,
                        mode: TpmsMode::Sheet,
                    };
                    (*id, *l, leak(cell_pictogram(&c)))
                })
                .collect(),
        );
        tpms.visible_if = Some(is(FAMILY, "surface"));
        let mut mode = icon_row(
            TPMS_MODE,
            "Surface mode",
            TPMS_MODES
                .iter()
                .map(|(id, l, m)| (*id, *l, leak(mode_pictogram(*m))))
                .collect(),
        );
        mode.visible_if = Some(is(FAMILY, "surface"));
        mode.tooltip = Some(
            "Sheet: a wall of the thickness on the surface. Network: the solid on one side of \
             the surface; the thickness is then an offset of the surface (0 = half the volume)."
                .into(),
        );
        let mut strut = icon_row(
            STRUT_CELL,
            "Strut cell",
            STRUT_CELLS
                .iter()
                .map(|(id, l, c)| (*id, *l, leak(cell_pictogram(&LatticeCellParam::Strut(*c)))))
                .collect(),
        );
        strut.visible_if = Some(is(FAMILY, "strut"));
        let mut size = expr(CELL_SIZE, "Cell size", "8 mm", DragRange::positive());
        size.tooltip = Some("Edge of one lattice cell (the X size with per-axis sizes on).".into());
        let mut per_axis = FieldSpec::new(PER_AXIS, "Size per axis", FieldKind::Bool);
        per_axis.tooltip = Some("Different cell sizes along the lattice X, Y and Z.".into());
        let per = Condition::Is(FieldKey(PER_AXIS), FieldValue::Bool(true));
        let mut cy = expr(CELL_Y, "Cell size Y", "8 mm", DragRange::positive());
        cy.visible_if = Some(per.clone());
        let mut cz = expr(CELL_Z, "Cell size Z", "8 mm", DragRange::positive());
        cz.visible_if = Some(per);
        let mut fields = vec![body, family, tpms, mode, strut, size, per_axis, cy, cz];
        for (k, l) in ROT.iter().zip(["Rotation X", "Rotation Y", "Rotation Z"]) {
            let mut f = FieldSpec::new(
                k,
                l,
                FieldKind::Expr {
                    dim: Dimension::ANGLE,
                    default: "0 deg",
                },
            );
            f.tooltip = Some(
                "Rotation of the lattice about world X, then Y, then Z (the lattice is centred \
                 on the body)."
                    .into(),
            );
            fields.push(f);
        }
        fields.extend(graded_fields(THICKNESS));
        let mut skin = FieldSpec::new(SKIN, "Skin", FieldKind::Bool);
        skin.tooltip = Some("A solid wall along the body surface around the lattice.".into());
        let skin_on = Condition::Is(FieldKey(SKIN), FieldValue::Bool(true));
        let mut skin_t = expr(
            SKIN_THICKNESS,
            "Skin thickness",
            "1 mm",
            DragRange::positive(),
        );
        skin_t.enabled_if = Some(skin_on.clone());
        let mut open = FieldSpec::new(
            OPEN_FACES,
            "Open faces",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::MESH_FACE_GROUP,
                min: 0,
                max: None,
            },
        );
        open.enabled_if = Some(skin_on);
        open.tooltip = Some(
            "Faces of the body without skin: the lattice shows there (powder removal, \
             open-cell designs)."
                .into(),
        );
        let mut solid = FieldSpec::new(
            SOLID_FACES,
            "Solid faces",
            FieldKind::Selection {
                filter: EntityFilter::FACE | EntityFilter::MESH_FACE_GROUP,
                min: 0,
                max: None,
            },
        );
        solid.tooltip =
            Some("Faces of the body kept solid around (bolt holes, mounting faces).".into());
        let mut solid_d = expr(
            SOLID_DISTANCE,
            "Solid distance",
            "2 mm",
            DragRange::positive(),
        );
        solid_d.visible_if = Some(Condition::NonEmpty(FieldKey(SOLID_FACES)));
        let mut min_f = expr(
            MIN_FEATURE,
            "Minimum feature",
            DEFAULT_MIN_FEATURE,
            DragRange::between(0.0, f64::INFINITY),
        );
        min_f.tooltip = Some(
            "Walls, struts and skins thinner than this are reported (the smallest feature the \
             printer makes reliably)."
                .into(),
        );
        let mut field = choice(BODY_FIELD, "Body field", &BODY_FIELDS);
        field.group = Some("Advanced".to_owned());
        // Shown when the feature uses a non-automatic body field (set by a script); the dialog
        // keeps to one screen at 720 pt otherwise (UI-25 hit targets).
        field.visible_if = Some(Condition::Not(Box::new(is(BODY_FIELD, "auto"))));
        field.tooltip = Some(
            "How a mesh or solid body becomes a distance field. Automatic: exact for small \
             meshes and with picked faces, a sampled grid for large meshes (fast)."
                .into(),
        );
        let mut cell = expr(BODY_CELL, "Sampling cell", "0.25 mm", DragRange::positive());
        cell.group = Some("Advanced".to_owned());
        cell.visible_if = Some(is(BODY_FIELD, "sampled"));
        fields.extend([
            skin,
            skin_t,
            open,
            solid,
            solid_d,
            min_f,
            field,
            cell,
            output_field(),
        ]);
        DialogSchema {
            kind: LATTICE_KIND,
            title: "Volumetric Lattice".into(),
            help: Some(LATTICE_KIND),
            fields,
        }
    })
}

fn cell_choices(c: &LatticeCellParam) -> (&'static str, &'static str, &'static str, &'static str) {
    // (family, tpms cell, tpms mode, strut cell)
    match c {
        LatticeCellParam::Tpms { kind, mode } => (
            "surface",
            TPMS_CELLS
                .iter()
                .find(|(_, _, k)| k == kind)
                .map_or("gyroid", |(id, _, _)| *id),
            TPMS_MODES
                .iter()
                .find(|(_, _, m)| m == mode)
                .map_or("sheet", |(id, _, _)| *id),
            "octet",
        ),
        LatticeCellParam::Strut(s) => (
            "strut",
            "gyroid",
            "sheet",
            STRUT_CELLS
                .iter()
                .find(|(_, _, c)| c == s)
                .map_or("octet", |(id, _, _)| *id),
        ),
        LatticeCellParam::Custom(_) => ("strut", "gyroid", "sheet", CUSTOM),
    }
}

fn values(f: &LatticeFeature, design: &Design) -> FieldValues {
    let (family, tc, tm, sc) = cell_choices(&f.cell);
    let mut v = graded_values(&f.thickness, THICKNESS, design)
        .with(BODY, body_refs(f.body))
        .with(FAMILY, FieldValue::Choice(family))
        .with(TPMS_CELL, FieldValue::Choice(tc))
        .with(TPMS_MODE, FieldValue::Choice(tm))
        .with(STRUT_CELL, FieldValue::Choice(sc));
    v = match &f.cell_size {
        CellSizeParam::Uniform(e) => v
            .with(CELL_SIZE, FieldValue::from_expr(e, design))
            .with(PER_AXIS, FieldValue::Bool(false))
            .with(CELL_Y, FieldValue::from_expr(e, design))
            .with(CELL_Z, FieldValue::from_expr(e, design)),
        CellSizeParam::PerAxis([x, y, z]) => v
            .with(CELL_SIZE, FieldValue::from_expr(x, design))
            .with(PER_AXIS, FieldValue::Bool(true))
            .with(CELL_Y, FieldValue::from_expr(y, design))
            .with(CELL_Z, FieldValue::from_expr(z, design)),
    };
    for (k, e) in ROT.iter().zip(&f.rotation) {
        v = v.with(k, FieldValue::from_expr(e, design));
    }
    v = match &f.skin {
        Some(s) => v
            .with(SKIN, FieldValue::Bool(true))
            .with(SKIN_THICKNESS, FieldValue::from_expr(&s.thickness, design))
            .with(OPEN_FACES, faces_value(&s.open_faces)),
        None => v
            .with(SKIN, FieldValue::Bool(false))
            .with(SKIN_THICKNESS, FieldValue::expr("1 mm"))
            .with(OPEN_FACES, FieldValue::Selection(Vec::new())),
    };
    // The dialog edits one solid region (scripts may add more; they are kept on edit).
    v = match f.solid_regions.first() {
        Some(r) => v
            .with(SOLID_FACES, faces_value(&r.faces))
            .with(SOLID_DISTANCE, FieldValue::from_expr(&r.distance, design)),
        None => v
            .with(SOLID_FACES, FieldValue::Selection(Vec::new()))
            .with(SOLID_DISTANCE, FieldValue::expr("2 mm")),
    };
    v = v.with(MIN_FEATURE, FieldValue::from_expr(&f.min_feature, design));
    v = match &f.body_field {
        BodyFieldParam::Auto => v
            .with(BODY_FIELD, FieldValue::Choice("auto"))
            .with(BODY_CELL, FieldValue::expr("0.25 mm")),
        BodyFieldParam::Exact => v
            .with(BODY_FIELD, FieldValue::Choice("exact"))
            .with(BODY_CELL, FieldValue::expr("0.25 mm")),
        BodyFieldParam::Sampled(e) => v
            .with(BODY_FIELD, FieldValue::Choice("sampled"))
            .with(BODY_CELL, FieldValue::from_expr(e, design)),
    };
    v.with(OUTPUT, FieldValue::Choice(output_id(f.output)))
}

fn defaults(init: &DialogInit<'_>) -> FieldValues {
    let body = preselected(init).into_iter().next();
    let mut f = LatticeFeature::new(
        body.unwrap_or(amg_doc::BodyId {
            origin: amg_doc::FeatureId(0),
            slot: 0,
        }),
        LatticeCellParam::Tpms {
            kind: TpmsKind::Gyroid,
            mode: TpmsMode::Sheet,
        },
        "8 mm",
        "0.8 mm",
    )
    .with_skin("1 mm", Vec::new());
    f.body = body;
    values(&f, init.design)
}

fn read(f: &dyn Feature, design: &Design) -> Option<FieldValues> {
    let f = f.as_any().downcast_ref::<LatticeFeature>()?;
    Some(values(f, design))
}

fn read_cell(
    v: &FieldValues,
    old: Option<&LatticeFeature>,
    errs: &mut FieldErrors,
) -> Option<LatticeCellParam> {
    let pick = |key: &'static str, default: &'static str, errs: &mut FieldErrors| {
        v.choice(key, default).unwrap_or_else(|e| {
            errs.0.push(e);
            default
        })
    };
    match pick(FAMILY, "surface", errs) {
        "surface" => {
            let c = pick(TPMS_CELL, "gyroid", errs);
            let m = pick(TPMS_MODE, "sheet", errs);
            let kind = TPMS_CELLS.iter().find(|(id, _, _)| *id == c).map(|x| x.2);
            let mode = TPMS_MODES.iter().find(|(id, _, _)| *id == m).map(|x| x.2);
            match (kind, mode) {
                (Some(kind), Some(mode)) => Some(LatticeCellParam::Tpms { kind, mode }),
                (None, _) => {
                    errs.0
                        .push((FieldKey(TPMS_CELL), "choose a surface cell".into()));
                    None
                }
                (_, None) => {
                    errs.0.push((FieldKey(TPMS_MODE), "choose a mode".into()));
                    None
                }
            }
        }
        "strut" => {
            let c = pick(STRUT_CELL, "octet", errs);
            if c == CUSTOM {
                match old.map(|o| &o.cell) {
                    Some(cell @ LatticeCellParam::Custom(_)) => Some(cell.clone()),
                    _ => {
                        errs.0.push((
                            FieldKey(STRUT_CELL),
                            "a custom cell is defined by a script; choose a built-in cell".into(),
                        ));
                        None
                    }
                }
            } else if let Some((_, _, s)) = STRUT_CELLS.iter().find(|(id, _, _)| *id == c) {
                Some(LatticeCellParam::Strut(*s))
            } else {
                errs.0
                    .push((FieldKey(STRUT_CELL), "choose a strut cell".into()));
                None
            }
        }
        other => {
            errs.0
                .push((FieldKey(FAMILY), format!("unknown option `{other}`")));
            None
        }
    }
}

fn build(v: &FieldValues, old: Option<&dyn Feature>) -> Result<FeatureBox, FieldErrors> {
    let old = old.and_then(|o| o.as_any().downcast_ref::<LatticeFeature>());
    let mut errs = FieldErrors::default();
    let body = read_body(v, BODY, &mut errs);
    let cell = read_cell(v, old, &mut errs);
    let x = read_expr(v, CELL_SIZE, &mut errs);
    let cell_size = if read_flag(v, PER_AXIS, &mut errs) {
        CellSizeParam::PerAxis([
            x,
            read_expr(v, CELL_Y, &mut errs),
            read_expr(v, CELL_Z, &mut errs),
        ])
    } else {
        CellSizeParam::Uniform(x)
    };
    let rotation = ROT.map(|k| read_expr(v, k, &mut errs));
    let thickness = read_graded(v, &mut errs);
    let skin = read_flag(v, SKIN, &mut errs).then(|| SkinParams {
        thickness: read_expr(v, SKIN_THICKNESS, &mut errs),
        open_faces: read_faces(v, OPEN_FACES, &mut errs),
    });
    let solid_faces = read_faces(v, SOLID_FACES, &mut errs);
    let mut solid_regions = Vec::new();
    if !solid_faces.is_empty() {
        solid_regions.push(SolidRegionParams {
            faces: solid_faces,
            distance: read_expr(v, SOLID_DISTANCE, &mut errs),
        });
    }
    // Regions beyond the first (scripts) are kept.
    if let Some(o) = old {
        solid_regions.extend(o.solid_regions.iter().skip(1).cloned());
    }
    let min_feature = read_expr(v, MIN_FEATURE, &mut errs);
    let body_field = match v.choice(BODY_FIELD, "auto") {
        Ok("exact") => BodyFieldParam::Exact,
        Ok("sampled") => BodyFieldParam::Sampled(read_expr(v, BODY_CELL, &mut errs)),
        Ok(_) => BodyFieldParam::Auto,
        Err(e) => {
            errs.0.push(e);
            BodyFieldParam::Auto
        }
    };
    let output = read_output(v, &mut errs);
    match (cell, thickness) {
        (Some(cell), Some(thickness)) if errs.is_empty() => Ok(FeatureBox::new(LatticeFeature {
            body,
            cell,
            cell_size,
            rotation,
            thickness,
            skin,
            solid_regions,
            min_feature,
            body_field,
            output,
        })),
        _ => Err(errs),
    }
}

inventory::submit! {
    DialogRegistration {
        kind: LATTICE_KIND,
        schema,
        defaults,
        read,
        build,
        anchors: no_anchors,
        command: CommandMeta {
            workspace: "design",
            tab: "solid",
            group: "create",
            order: 91,
            pinned: false,
            icon_svg: &[],
            shortcut: None,
            keywords: &[
                "lattice", "volumetric", "infill", "gyroid", "tpms", "struts", "octet",
                "lightweight", "additive", "cellular",
            ],
        },
        new_component: None,
    }
}

// ---- live guides ------------------------------------------------------------------------------

/// The bounds of a body as the dialog sees it (cheap: no tessellation).
fn body_bounds(geom: &BodyGeom) -> Option<Aabb3> {
    let b = match geom {
        BodyGeom::Implicit(g) => g.bounds(),
        BodyGeom::Mesh(m) => m.aabb(),
        BodyGeom::Solid(s) => s.brep()?.bbox(),
        BodyGeom::Form(_) => return None,
    };
    (!b.is_empty() && b.diagonal().is_finite()).then_some(b)
}

/// One lattice cell at the body's centre in the lattice frame, the approximate cell count and
/// the minimum-feature warnings. Cheap (no geometry work): evaluates the expressions and reads
/// the body's box.
fn guides(
    feature: &dyn Feature,
    design: &Design,
    eval: &Evaluated,
    _context: ComponentId,
) -> DialogGuides {
    let Some(f) = feature.as_any().downcast_ref::<LatticeFeature>() else {
        return DialogGuides::default();
    };
    let prefs = &design.meta().default_units;
    let length = |e: &Expr| -> Result<f64, FeatureError> {
        Ok(design.params().resolve(e, Dimension::LENGTH, prefs)?.value)
    };
    let angle = |e: &Expr| -> Result<f64, FeatureError> {
        Ok(design.params().resolve(e, Dimension::ANGLE, prefs)?.value)
    };
    let v = match lattice_values(f, &length, &angle) {
        Ok(v) => v,
        Err(e) => {
            return DialogGuides {
                notes: vec![e.to_string()],
                ..DialogGuides::default()
            };
        }
    };
    let mut g = DialogGuides::default();
    if let Some(b) = f
        .body
        .and_then(|id| eval.body(id))
        .and_then(|b| body_bounds(&b.geom))
    {
        let frame = Transform::from_rotation_translation(lattice_rotation(v.rotation), b.center());
        let half = v.cell * 0.5;
        let corner = |i: u32| {
            let s = Vec3::new(
                if i & 1 == 0 { -1.0 } else { 1.0 },
                if i & 2 == 0 { -1.0 } else { 1.0 },
                if i & 4 == 0 { -1.0 } else { 1.0 },
            );
            frame.transform_point3(Point3::from(half * s))
        };
        for a in 0..8u32 {
            for bit in [1u32, 2, 4] {
                if a & bit == 0 {
                    g.lines.push((corner(a), corner(a | bit)));
                }
            }
        }
        g.points.push(b.center());
        let s = b.size();
        let n = [s.x / v.cell.x, s.y / v.cell.y, s.z / v.cell.z];
        g.notes.push(format!(
            "About {:.0} × {:.0} × {:.0} cells across the body's box",
            n[0].max(1.0),
            n[1].max(1.0),
            n[2].max(1.0)
        ));
    }
    for w in min_feature_warnings(&f.cell, &v) {
        g.notes.push(format!("Warning: {w}"));
    }
    g
}

inventory::submit! {
    GuideRegistration { kind: LATTICE_KIND, guides }
}

/// The values the dialog shows for a thickness (tests).
#[cfg(test)]
fn thickness_of(v: &FieldValues) -> Option<ThicknessParam> {
    read_graded(v, &mut FieldErrors::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::{BodyId, FeatureId};

    fn b(n: u64) -> BodyId {
        BodyId {
            origin: FeatureId(n),
            slot: 0,
        }
    }

    #[test]
    fn every_feature_round_trips_through_the_dialog_values() {
        let design = Design::new("lattice");
        let features = [
            LatticeFeature::new(
                b(1),
                LatticeCellParam::Tpms {
                    kind: TpmsKind::Diamond,
                    mode: TpmsMode::Network,
                },
                "6 mm",
                "0.2 mm",
            ),
            LatticeFeature::new(
                b(2),
                LatticeCellParam::Strut(StrutCell::Kelvin),
                "5 mm",
                "1 mm",
            )
            .with_cell_size(["5 mm", "6 mm", "7 mm"])
            .rotated(["10 deg", "0 deg", "45 deg"])
            .with_skin("1.5 mm", Vec::new()),
        ];
        for f in features {
            let v = values(&f, &design);
            let back = build(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
            let back = back.downcast_ref::<LatticeFeature>().cloned();
            assert_eq!(back.as_ref(), Some(&f));
            assert!(thickness_of(&v).is_some());
        }
    }

    #[test]
    fn the_schema_has_a_pictogram_for_every_cell_and_mode() {
        let s = schema();
        for key in [FAMILY, TPMS_CELL, TPMS_MODE, STRUT_CELL] {
            let Some(FieldKind::Choice { options, style }) =
                s.field(FieldKey(key)).map(|f| &f.kind)
            else {
                panic!("{key}")
            };
            assert_eq!(*style, ChoiceStyle::IconRow, "{key}");
            assert!(
                options
                    .iter()
                    .all(|o| o.icon_svg.is_some_and(|b| !b.is_empty())),
                "{key}"
            );
        }
        assert_eq!(cell_option_ids().len(), 11);
    }

    #[test]
    fn a_custom_cell_is_kept_on_edit_and_refused_without_one() {
        let design = Design::new("lattice");
        let custom = LatticeCellParam::Custom(amg_implicit::UnitCell::builtin(StrutCell::Bcc));
        let f = LatticeFeature::new(b(1), custom, "5 mm", "1 mm");
        let v = values(&f, &design);
        assert_eq!(v.get(STRUT_CELL), Some(&FieldValue::Choice(CUSTOM)));
        let kept = build(&v, Some(&f)).unwrap_or_else(|e| panic!("{e:?}"));
        assert_eq!(kept.downcast_ref::<LatticeFeature>(), Some(&f));
        let refused = build(&v, None);
        assert!(refused.is_err());
    }
}
