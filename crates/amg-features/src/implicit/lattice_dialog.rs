//! The Volumetric Lattice dialog (UI-05 generic renderer; Design > Solid > Create), Fusion /
//! nTop style:
//!
//! - **Body**: the solid, mesh or implicit body to fill (the preselection fills it).
//! - **Cell**: the family (surface = TPMS, struts, or Voronoi foam) as an icon row, then the
//!   cell gallery of that family with pictograms generated from the cell geometry
//!   ([`super::cell_pictogram`]), for surfaces the mode (sheet, network, inverse network) with its
//!   own pictograms, and for a foam (IMP-14) its **Seed** (the foam has one cell size, the mean
//!   strut length, and neither a mapping nor a rotation, so those fields hide).
//! - **Cell size** (one value, or one per axis) and the **Orientation** of the lattice frame
//!   (the rotation fields show with **Rotate lattice**, on when the feature is rotated).
//! - **Mapping** (IMP-09): a box grid, or cells bent around the lattice Z axis (cylindrical:
//!   cells around and inner radius), around the body's centre (spherical) or along path curves
//!   (path curves and reach); the orientation fields hide for a path.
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
use amg_doc::{
    BodyGeom, ComponentId, Design, EntityRef, Evaluated, Expr, Feature, FeatureBox, FeatureError,
};
use amg_implicit::lattice::stochastic::seed_spacing;
use amg_implicit::{StrutCell, TpmsKind, TpmsMode};

use super::DEFAULT_MIN_FEATURE;
#[cfg(test)]
use super::ThicknessParam;
use super::lattice::{
    BodyFieldParam, CellSizeParam, ConformalParam, ConformalValues, LatticeCellParam,
    LatticeFeature, SkinParams, SolidRegionParams, conformal_values, lattice_rotation,
    lattice_values, min_feature_warnings,
};
use super::modeling_dialog::{
    BODY, GradedDefaults, OUTPUT, bodies, body_refs, choice, expr, faces_value, graded_fields,
    graded_values, no_anchors, output_field, output_id, preselected, read_body, read_expr,
    read_faces, read_flag, read_graded, read_output,
};
use super::pictogram::{
    cell_pictogram, foam_family_pictogram, mode_pictogram, strut_family_pictogram,
    surface_family_pictogram,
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
/// IMP-14: the seed of a Voronoi foam.
const SEED: &str = "seed";
const DEFAULT_SEED: u32 = 1;
const CELL_SIZE: &str = "cell_size";
const PER_AXIS: &str = "per_axis";
const CELL_Y: &str = "cell_y";
const CELL_Z: &str = "cell_z";
const ROT: [&str; 3] = ["rotation_x", "rotation_y", "rotation_z"];
/// Shows the rotation fields (IMP-09: one row instead of three while the lattice is not
/// rotated, so the dialog with the Mapping row still fits a 720 pt screen, UI-25).
const ROTATE: &str = "rotate";
const SKIN: &str = "skin";
const SKIN_THICKNESS: &str = "skin_thickness";
const OPEN_FACES: &str = "open_faces";
const SOLID_FACES: &str = "solid_faces";
const SOLID_DISTANCE: &str = "solid_distance";
const MIN_FEATURE: &str = "min_feature";
const BODY_FIELD: &str = "body_field";
const BODY_CELL: &str = "body_cell";
const MAPPING: &str = "mapping";
const CELLS_AROUND: &str = "cells_around";
const INNER_RADIUS: &str = "inner_radius";
const PATH: &str = "path";
const PATH_RADIUS: &str = "path_radius";

const MAPPINGS: [(&str, &str); 4] = [
    ("box", "Box grid"),
    ("cylindrical", "Cylindrical"),
    ("spherical", "Spherical"),
    ("path", "Along path"),
];
const DEFAULT_CELLS_AROUND: &str = "24";
const DEFAULT_INNER_RADIUS: &str = "0 mm";
const DEFAULT_PATH_RADIUS: &str = "10 mm";

const FAMILIES: [(&str, &str); 3] = [
    ("surface", "Surface (TPMS)"),
    ("strut", "Struts"),
    ("foam", "Voronoi foam"),
];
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

fn not(c: Condition) -> Condition {
    Condition::Not(Box::new(c))
}

/// Not a Voronoi foam (it has one cell size, no mapping and no rotation).
fn not_foam() -> Condition {
    not(is(FAMILY, "foam"))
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
                ("foam", FAMILIES[2].1, leak(foam_family_pictogram())),
            ],
        );
        family.tooltip = Some(
            "Surface: triply periodic minimal surfaces (smooth, self-supporting walls). \
             Struts: beam cells. Voronoi foam: a random open-cell foam (struts along the \
             edges of Voronoi cells), like bone or metal foam."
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
        let mut seed = FieldSpec::new(
            SEED,
            "Seed",
            FieldKind::Int {
                min: 0,
                max: i64::from(u32::MAX),
            },
        );
        seed.visible_if = Some(is(FAMILY, "foam"));
        seed.tooltip = Some(
            "Random seed of the foam: the same seed always gives the same foam; another seed \
             gives another arrangement of the same density."
                .into(),
        );
        let mut size = expr(CELL_SIZE, "Cell size", "8 mm", DragRange::positive());
        size.tooltip = Some(
            "Edge of one lattice cell (the X size with per-axis sizes on). For a Voronoi foam: \
             the mean strut length (the foam cells are about 2.3 times as wide)."
                .into(),
        );
        let mut per_axis = FieldSpec::new(PER_AXIS, "Size per axis", FieldKind::Bool);
        per_axis.tooltip = Some("Different cell sizes along the lattice X, Y and Z.".into());
        per_axis.visible_if = Some(not_foam());
        let per = Condition::All(vec![
            not_foam(),
            Condition::Is(FieldKey(PER_AXIS), FieldValue::Bool(true)),
        ]);
        let mut cy = expr(CELL_Y, "Cell size Y", "8 mm", DragRange::positive());
        cy.visible_if = Some(per.clone());
        let mut cz = expr(CELL_Z, "Cell size Z", "8 mm", DragRange::positive());
        cz.visible_if = Some(per);
        let mut fields = vec![body, family, tpms, mode, strut, seed, size, per_axis, cy, cz];
        fields.extend(mapping_fields());
        let not_path = Condition::All(vec![not(is(MAPPING, "path")), not_foam()]);
        let mut rotate = FieldSpec::new(ROTATE, "Rotate lattice", FieldKind::Bool);
        rotate.tooltip = Some(
            "Turn the lattice frame (and a cylindrical or spherical mapping) about world X, Y              and Z."
                .into(),
        );
        rotate.visible_if = Some(not_path.clone());
        let rotated = Condition::All(vec![
            not_path,
            Condition::Is(FieldKey(ROTATE), FieldValue::Bool(true)),
        ]);
        fields.push(rotate);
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
                 on the body; a cylindrical or spherical mapping turns with it)."
                    .into(),
            );
            f.visible_if = Some(rotated.clone());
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

/// The mapping fields (IMP-09): the choice, then the fields of the chosen mapping.
fn mapping_fields() -> Vec<FieldSpec> {
    let mut mapping = choice(MAPPING, "Mapping", &MAPPINGS);
    mapping.visible_if = Some(not_foam());
    mapping.tooltip = Some(
        "How the cells are laid out. Box grid: straight rows in the lattice frame. \
         Cylindrical: around the lattice Z axis through the body's centre (cell size X \
         radially, Z along the axis). Spherical: around the body's centre. Along path: \
         following path curves (X and Y across, Z along the path)."
            .into(),
    );
    let round = Condition::All(vec![
        not_foam(),
        Condition::Any(vec![is(MAPPING, "cylindrical"), is(MAPPING, "spherical")]),
    ]);
    let mut around = FieldSpec::new(
        CELLS_AROUND,
        "Cells around",
        FieldKind::Expr {
            dim: Dimension::NONE,
            default: DEFAULT_CELLS_AROUND,
        },
    );
    around.drag_range = Some(DragRange::count(3.0));
    around.visible_if = Some(round.clone());
    around.tooltip = Some(
        "Whole cells around the axis (the lattice closes on itself); the cells widen with the \
         radius."
            .into(),
    );
    let mut inner = expr(
        INNER_RADIUS,
        "Inner radius",
        DEFAULT_INNER_RADIUS,
        DragRange::between(0.0, f64::INFINITY),
    );
    inner.visible_if = Some(round);
    inner.tooltip = Some(
        "Where the radial cells start; the lattice is empty nearer the centre (0: from where \
         a cell around is half a radial cell)."
            .into(),
    );
    let along = Condition::All(vec![not_foam(), is(MAPPING, "path")]);
    let mut path = FieldSpec::new(
        PATH,
        "Path curves",
        FieldKind::Selection {
            filter: EntityFilter::EDGE | EntityFilter::SKETCH_CURVE,
            min: 1,
            max: None,
        },
    );
    path.visible_if = Some(along.clone());
    path.tooltip = Some("Edges or sketch curves, connected end to end.".into());
    let mut reach = expr(
        PATH_RADIUS,
        "Path radius",
        DEFAULT_PATH_RADIUS,
        DragRange::positive(),
    );
    reach.visible_if = Some(along);
    reach.tooltip = Some(
        "How far from the path the lattice reaches (below the path's smallest bend radius).".into(),
    );
    vec![mapping, around, inner, path, reach]
}

fn mapping_values(v: FieldValues, c: Option<&ConformalParam>, design: &Design) -> FieldValues {
    let v = v
        .with(CELLS_AROUND, FieldValue::expr(DEFAULT_CELLS_AROUND))
        .with(INNER_RADIUS, FieldValue::expr(DEFAULT_INNER_RADIUS))
        .with(PATH, FieldValue::Selection(Vec::new()))
        .with(PATH_RADIUS, FieldValue::expr(DEFAULT_PATH_RADIUS));
    match c {
        None => v.with(MAPPING, FieldValue::Choice("box")),
        Some(ConformalParam::Cylindrical {
            cells_around,
            inner_radius,
        }) => v
            .with(MAPPING, FieldValue::Choice("cylindrical"))
            .with(CELLS_AROUND, FieldValue::from_expr(cells_around, design))
            .with(INNER_RADIUS, FieldValue::from_expr(inner_radius, design)),
        Some(ConformalParam::Spherical {
            cells_around,
            inner_radius,
        }) => v
            .with(MAPPING, FieldValue::Choice("spherical"))
            .with(CELLS_AROUND, FieldValue::from_expr(cells_around, design))
            .with(INNER_RADIUS, FieldValue::from_expr(inner_radius, design)),
        Some(ConformalParam::Path { path, radius }) => v
            .with(MAPPING, FieldValue::Choice("path"))
            .with(PATH, FieldValue::Selection(path.clone()))
            .with(PATH_RADIUS, FieldValue::from_expr(radius, design)),
    }
}

fn read_mapping(v: &FieldValues, errs: &mut FieldErrors) -> Option<ConformalParam> {
    match v.choice(MAPPING, "box") {
        Ok("box") => None,
        Ok("cylindrical") => Some(ConformalParam::Cylindrical {
            cells_around: read_expr(v, CELLS_AROUND, errs),
            inner_radius: read_expr(v, INNER_RADIUS, errs),
        }),
        Ok("spherical") => Some(ConformalParam::Spherical {
            cells_around: read_expr(v, CELLS_AROUND, errs),
            inner_radius: read_expr(v, INNER_RADIUS, errs),
        }),
        Ok("path") => {
            let path: Vec<EntityRef> = match v.selection(PATH) {
                Ok(sel) => sel.to_vec(),
                Err(e) => {
                    errs.0.push(e);
                    Vec::new()
                }
            };
            Some(ConformalParam::Path {
                path,
                radius: read_expr(v, PATH_RADIUS, errs),
            })
        }
        Ok(other) => {
            errs.0
                .push((FieldKey(MAPPING), format!("unknown option `{other}`")));
            None
        }
        Err(e) => {
            errs.0.push(e);
            None
        }
    }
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
        LatticeCellParam::Stochastic { .. } => ("foam", "gyroid", "sheet", "octet"),
    }
}

/// An inline angle that is literally zero (`0`, `0 deg`, `0 rad`, …); a parameter or another
/// expression counts as rotated, so the dialog shows it.
fn is_zero_angle(e: &Expr) -> bool {
    match e {
        Expr::Inline(src) => {
            let t = src.as_str().trim();
            let num = t
                .trim_end_matches(|c: char| c.is_alphabetic() || c == '°')
                .trim();
            num.parse::<f64>().is_ok_and(|x| x == 0.0)
        }
        Expr::Param(_) => false,
    }
}

fn values(f: &LatticeFeature, design: &Design) -> FieldValues {
    let (family, tc, tm, sc) = cell_choices(&f.cell);
    let mut v = graded_values(&f.thickness, THICKNESS, design)
        .with(BODY, body_refs(f.body))
        .with(FAMILY, FieldValue::Choice(family))
        .with(TPMS_CELL, FieldValue::Choice(tc))
        .with(TPMS_MODE, FieldValue::Choice(tm))
        .with(STRUT_CELL, FieldValue::Choice(sc))
        .with(
            SEED,
            FieldValue::Int(i64::from(match f.cell {
                LatticeCellParam::Stochastic { seed } => seed,
                _ => DEFAULT_SEED,
            })),
        );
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
    v = v.with(
        ROTATE,
        FieldValue::Bool(f.rotation.iter().any(|e| !is_zero_angle(e))),
    );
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
    v = mapping_values(v, f.conformal.as_ref(), design);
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
        "foam" => match v.get(SEED) {
            None => Some(LatticeCellParam::Stochastic { seed: DEFAULT_SEED }),
            Some(FieldValue::Int(i)) => match u32::try_from(*i) {
                Ok(seed) => Some(LatticeCellParam::Stochastic { seed }),
                Err(_) => {
                    errs.0.push((
                        FieldKey(SEED),
                        format!("the seed must be between 0 and {}", u32::MAX),
                    ));
                    None
                }
            },
            Some(_) => {
                errs.0
                    .push((FieldKey(SEED), "expected a whole number".into()));
                None
            }
        },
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
    // A foam has one cell size, no mapping and no rotation (their fields are hidden).
    let foam = cell.as_ref().is_some_and(LatticeCellParam::is_stochastic);
    let x = read_expr(v, CELL_SIZE, &mut errs);
    let cell_size = if read_flag(v, PER_AXIS, &mut errs) && !foam {
        CellSizeParam::PerAxis([
            x,
            read_expr(v, CELL_Y, &mut errs),
            read_expr(v, CELL_Z, &mut errs),
        ])
    } else {
        CellSizeParam::Uniform(x)
    };
    // Not rotated: no rotation (hidden fields edited earlier don't apply).
    let rotation = if read_flag(v, ROTATE, &mut errs) && !foam {
        ROT.map(|k| read_expr(v, k, &mut errs))
    } else {
        ROT.map(|_| Expr::Inline(amg_doc::ExprSrc("0 deg".into())))
    };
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
    let conformal = read_mapping(v, &mut errs).filter(|_| !foam);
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
            conformal,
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
    let count = |e: &Expr| -> Result<f64, FeatureError> {
        Ok(design.params().resolve(e, Dimension::NONE, prefs)?.value)
    };
    let conformal = match conformal_values(f, &length, &count) {
        Ok(c) => c,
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
        // A foam: one foam cell (the seed spacing) and no rotation (IMP-14).
        let foam = f.cell.is_stochastic();
        let rotation = if foam { [0.0; 3] } else { v.rotation };
        let frame = Transform::from_rotation_translation(lattice_rotation(rotation), b.center());
        let half = if foam {
            Vec3::splat(0.5 * seed_spacing(v.cell.x))
        } else {
            v.cell * 0.5
        };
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
        match &conformal {
            None if foam => {
                let s = b.size();
                let w = seed_spacing(v.cell.x);
                g.notes.push(format!(
                    "Voronoi foam: mean strut {:.2} mm, cells about {w:.2} mm wide, about {:.0}                      cells in the body's box",
                    v.cell.x,
                    (s.x * s.y * s.z / (w * w * w)).max(1.0)
                ));
            }
            None => {
                let s = b.size();
                let n = [s.x / v.cell.x, s.y / v.cell.y, s.z / v.cell.z];
                g.notes.push(format!(
                    "About {:.0} × {:.0} × {:.0} cells across the body's box",
                    n[0].max(1.0),
                    n[1].max(1.0),
                    n[2].max(1.0)
                ));
            }
            Some(c) => g.notes.push(mapping_note(c, &v.cell, b, &frame)),
        }
    }
    for w in min_feature_warnings(&f.cell, &v) {
        g.notes.push(format!("Warning: {w}"));
    }
    g
}

/// The guide note of a conformal mapping: the cell size around across the body.
fn mapping_note(c: &ConformalValues, cell: &Vec3, b: Aabb3, frame: &Transform) -> String {
    let inv = frame.inverse();
    let corners: Vec<Point3> = (0..8)
        .map(|i| {
            inv.transform_point3(Point3::new(
                if i & 1 == 0 { b.min.x } else { b.max.x },
                if i & 2 == 0 { b.min.y } else { b.max.y },
                if i & 4 == 0 { b.min.z } else { b.max.z },
            ))
        })
        .collect();
    let tau = std::f64::consts::TAU;
    match c {
        ConformalValues::Cylindrical {
            cells_around,
            inner_radius,
        }
        | ConformalValues::Spherical {
            cells_around,
            inner_radius,
        } => {
            let spherical = matches!(c, ConformalValues::Spherical { .. });
            let rmax = corners
                .iter()
                .map(|p| {
                    if spherical {
                        p.length()
                    } else {
                        p.x.hypot(p.y)
                    }
                })
                .fold(0.0, f64::max);
            let r = super::lattice::conformal_radii(*cells_around, cell.x, *inner_radius, rmax);
            let n = f64::from(*cells_around);
            format!(
                "{} cells around (cell around {:.2}–{:.2} mm from radius {:.2} to {:.2} mm), \
                 about {:.0} radial cells",
                cells_around,
                tau * r[0] / n,
                tau * r[1] / n,
                r[0],
                r[1],
                ((r[1] - r[0]) / cell.x).max(1.0)
            )
        }
        ConformalValues::Path { radius } => format!(
            "Cells along the path within {radius:.2} mm (about {:.0} × {:.0} across)",
            (2.0 * radius / cell.x).max(1.0),
            (2.0 * radius / cell.y).max(1.0)
        ),
    }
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
            LatticeFeature::new(
                b(3),
                LatticeCellParam::Tpms {
                    kind: TpmsKind::Gyroid,
                    mode: TpmsMode::Sheet,
                },
                "10 mm",
                "1 mm",
            )
            .with_conformal(ConformalParam::cylindrical("24", "20 mm")),
            LatticeFeature::new(
                b(4),
                LatticeCellParam::Strut(StrutCell::Cubic),
                "5 mm",
                "1 mm",
            )
            .with_conformal(ConformalParam::spherical("16", "0 mm")),
            LatticeFeature::new(
                b(5),
                LatticeCellParam::Strut(StrutCell::Octet),
                "4 mm",
                "1 mm",
            )
            .with_conformal(ConformalParam::path(vec![EntityRef::Body(b(6))], "8 mm")),
            LatticeFeature::new(
                b(7),
                LatticeCellParam::Stochastic {
                    seed: 4_000_000_000,
                },
                "3 mm",
                "0.6 mm",
            )
            .with_skin("1 mm", Vec::new()),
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
    fn rotate_lattice_shows_for_rotations_and_off_means_none() {
        let design = Design::new("lattice");
        let plain = LatticeFeature::new(
            b(1),
            LatticeCellParam::Strut(StrutCell::Cubic),
            "5 mm",
            "1 mm",
        );
        let v = values(&plain, &design);
        assert_eq!(v.get(ROTATE), Some(&FieldValue::Bool(false)));
        let turned = plain.clone().rotated(["0 deg", "15 deg", "0"]);
        assert_eq!(
            values(&turned, &design).get(ROTATE),
            Some(&FieldValue::Bool(true))
        );
        // Rotation values left in hidden fields don't apply.
        let v = values(&turned, &design).with(ROTATE, FieldValue::Bool(false));
        let back = build(&v, None).unwrap_or_else(|e| panic!("{e:?}"));
        assert_eq!(back.downcast_ref::<LatticeFeature>(), Some(&plain));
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
    fn a_foam_drops_hidden_mapping_rotation_and_per_axis_values() {
        let design = Design::new("lattice");
        let foam = LatticeFeature::new(
            b(1),
            LatticeCellParam::Stochastic { seed: 9 },
            "4 mm",
            "0.8 mm",
        );
        let v = values(&foam, &design);
        assert_eq!(v.get(FAMILY), Some(&FieldValue::Choice("foam")));
        assert_eq!(v.get(SEED), Some(&FieldValue::Int(9)));
        // Values left in the hidden fields don't apply to a foam.
        let edited = v
            .clone()
            .with(MAPPING, FieldValue::Choice("cylindrical"))
            .with(PER_AXIS, FieldValue::Bool(true))
            .with(CELL_Y, FieldValue::expr("9 mm"))
            .with(ROTATE, FieldValue::Bool(true))
            .with(ROT[0], FieldValue::expr("30 deg"));
        let back = build(&edited, None).unwrap_or_else(|e| panic!("{e:?}"));
        assert_eq!(back.downcast_ref::<LatticeFeature>(), Some(&foam));
        // Another family keeps them.
        let struts = edited.with(FAMILY, FieldValue::Choice("strut"));
        let back = build(&struts, None).unwrap_or_else(|e| panic!("{e:?}"));
        let back = back.downcast_ref::<LatticeFeature>().cloned();
        let back = back.unwrap_or_else(|| panic!("a lattice"));
        assert!(back.conformal.is_some());
        assert!(matches!(back.cell_size, CellSizeParam::PerAxis(_)));
        // A seed out of range is refused on its field.
        let bad = v.with(SEED, FieldValue::Int(-1));
        let e = build(&bad, None).err().unwrap_or_default();
        assert!(e.0.iter().any(|(k, _)| *k == FieldKey(SEED)), "{e:?}");
        // The seed field is an integer shown for foams only.
        let f = schema()
            .field(FieldKey(SEED))
            .unwrap_or_else(|| panic!("seed"));
        assert!(matches!(f.kind, FieldKind::Int { min: 0, .. }));
        assert_eq!(f.visible_if, Some(is(FAMILY, "foam")));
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
