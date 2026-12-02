//! `implicit.lattice`: the Volumetric Lattice (IMP-15, the S08 `LatticeFeature`).
//!
//! Fills a solid, mesh or implicit body with a periodic lattice, Fusion / nTop style: a cell
//! from the library ([`LatticeCellParam`]: five TPMS surfaces in sheet or network mode, six
//! strut cells, or a custom unit cell), a cell size per axis, a rotation of the lattice frame,
//! a uniform or field-graded wall / strut thickness ([`ThicknessParam`]), an optional skin along
//! the body surface with open faces left without skin ([`SkinParams`]), solid regions near
//! chosen faces ([`SolidRegionParams`]) and a minimum-feature check that warns about walls,
//! struts or skins too thin to print.
//!
//! The result is an implicit body (`amg_implicit::Node::InBody`, design note §7.4); nothing is
//! meshed until display, `implicit.to_mesh` or export (lattices are meshed without decimation,
//! see `MeshPurpose::opts_for`). The lattice frame is centred on the body's bounding box and
//! rotated about world X, then Y, then Z.
//!
//! Mesh and solid bodies enter as distance fields (QUESTIONS #63): solids through the BREP-08
//! tessellation with one face group per B-rep face, so picked faces become open-face and
//! solid-region groups. The body field is exact (`MeshSdf`) when faces are picked or the mesh is
//! small, and baked to a sampled grid (IMP-12) for large meshes ([`BodyFieldParam`]), which is
//! what keeps a million-triangle body fast to sample (R3). Preparing a body (tessellation, BVH,
//! winding numbers) and baking it are cached per body geometry, so the dialog's live preview
//! and the commit do them once.

use std::sync::Arc;

use amg_core::{Aabb3, Dimension, Quat, Transform, Vec3};
use amg_doc::{
    BodyGeom, BodyId, Dependency, Diagnostic, EntityRef, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, TopoRef,
};
use amg_implicit::{
    GraphBuilder, LatticeNode, Node, Scalar, SdfGraph, Skin, SolidRegion, StrutCell, TpmsKind,
    TpmsMode, UnitCell,
};
use amg_mesh::FaceGroupId;
use serde::{Deserialize, Serialize};

use super::base::emit;
use super::faces::{self, FacePick, PreparedBody};
use super::from_body::warning;
use super::{ImplicitFeatureError, OutputMode, ThicknessParam};

/// Default minimum feature size, mm (a typical laser powder-bed limit for walls and struts).
pub const DEFAULT_MIN_FEATURE: &str = "0.4 mm";

/// Meshes with more triangles than this get a baked body field under
/// [`BodyFieldParam::Auto`] (exact mesh distances cost ~0.5 µs per sample on such meshes; a
/// grid lookup is ~20× cheaper).
pub const AUTO_BAKE_TRIANGLES: usize = 100_000;

/// The finest automatic bake cell is the body diagonal over this.
pub const BAKE_CELLS_ACROSS: f64 = 1024.0;

/// The coarsest automatic bake cell, mm.
pub const MAX_AUTO_BAKE_CELL: f64 = 0.25;

/// The cell a lattice repeats.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum LatticeCellParam {
    /// A triply periodic minimal surface: a wall of the lattice thickness centred on the
    /// surface (`Sheet`), or the solid on one side grown by the thickness value (`Network`,
    /// `NetworkInverse`; the thickness is then a level offset in mm, 0 = half the volume for
    /// gyroid, Schwarz P and diamond).
    Tpms {
        /// Which surface.
        kind: TpmsKind,
        /// Sheet or network.
        mode: TpmsMode,
    },
    /// A built-in strut cell; the thickness is the strut diameter.
    Strut(StrutCell),
    /// A custom strut cell (nodes in `[0, 1]³`, beams as node pairs; scripts).
    Custom(UnitCell),
}

impl LatticeCellParam {
    /// Whether the thickness is a wall or strut size (sheet, struts), as opposed to a level
    /// offset (TPMS network modes): only sizes are checked against the minimum feature.
    pub fn thickness_is_size(&self) -> bool {
        !matches!(
            self,
            LatticeCellParam::Tpms {
                mode: TpmsMode::Network | TpmsMode::NetworkInverse,
                ..
            }
        )
    }

    /// "wall" (sheet), "strut" (struts) or "offset" (network) for messages.
    pub fn thickness_noun(&self) -> &'static str {
        match self {
            LatticeCellParam::Tpms {
                mode: TpmsMode::Sheet,
                ..
            } => "wall",
            LatticeCellParam::Tpms { .. } => "offset",
            LatticeCellParam::Strut(_) | LatticeCellParam::Custom(_) => "strut",
        }
    }
}

/// A skin along the body surface (`amg_implicit::Skin`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SkinParams {
    /// Skin thickness (inward from the surface, > 0).
    pub thickness: Expr,
    /// Faces of the body left without skin (B-rep faces of a solid, face groups of a mesh):
    /// the lattice shows there.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub open_faces: Vec<TopoRef>,
}

/// Solid material within `distance` of chosen faces of the body (Fusion's offset regions,
/// e.g. around bolt holes; `amg_implicit::SolidRegion`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SolidRegionParams {
    /// Faces of the body (B-rep faces of a solid, face groups of a mesh).
    pub faces: Vec<TopoRef>,
    /// Solid within this distance of the faces (> 0).
    pub distance: Expr,
}

/// How a mesh or solid body becomes the distance field the lattice is clipped to.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BodyFieldParam {
    /// Exact for meshes up to [`AUTO_BAKE_TRIANGLES`] triangles and whenever faces are picked
    /// (open faces, solid regions); otherwise baked at [`auto_bake_cell`].
    #[default]
    Auto,
    /// Always the exact mesh distance (slow to sample on very large meshes).
    Exact,
    /// Baked to a sampled grid of this cell size (not with picked faces, which need the exact
    /// field: they use it and warn).
    Sampled(Expr),
}

/// The Volumetric Lattice feature (S08 Interfaces `LatticeFeature`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LatticeFeature {
    /// The body to fill (solid, mesh or implicit). `None` while unpicked: the dialog builds
    /// and validates, `compute` reports it.
    pub body: Option<BodyId>,
    /// The cell.
    pub cell: LatticeCellParam,
    /// Cell size: one value (a cubic cell, one model parameter) or one per lattice axis (> 0,
    /// at most 16 : 1). The S08 struct has `[Expr; 3]`; a cubic cell as three parameters would
    /// make editing "the cell size" change only X.
    pub cell_size: CellSizeParam,
    /// Rotation of the lattice frame about world X, then Y, then Z (angles).
    pub rotation: [Expr; 3],
    /// Wall thickness (TPMS sheet), strut diameter (struts) or level offset (TPMS network);
    /// uniform or graded by a field.
    pub thickness: ThicknessParam,
    /// Skin along the body surface; `None` = no skin (the lattice is cut open everywhere).
    #[serde(default)]
    pub skin: Option<SkinParams>,
    /// Solid regions near chosen faces.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub solid_regions: Vec<SolidRegionParams>,
    /// Walls, struts and skins thinner than this give a warning (default 0.4 mm).
    pub min_feature: Expr,
    /// How a mesh or solid body becomes a distance field (IMP-15 addition to the S08 struct).
    #[serde(default)]
    pub body_field: BodyFieldParam,
    /// Replace the body (default) or keep it and create a new body.
    #[serde(default)]
    pub output: OutputMode,
}

/// The cell size of a lattice.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CellSizeParam {
    /// A cubic cell.
    Uniform(Expr),
    /// Sizes along the lattice X, Y, Z axes.
    PerAxis([Expr; 3]),
}

impl CellSizeParam {
    /// The expressions (lengths).
    pub fn exprs(&self) -> Vec<&Expr> {
        match self {
            CellSizeParam::Uniform(e) => vec![e],
            CellSizeParam::PerAxis(es) => es.iter().collect(),
        }
    }

    fn exprs_mut(&mut self) -> Vec<&mut Expr> {
        match self {
            CellSizeParam::Uniform(e) => vec![e],
            CellSizeParam::PerAxis(es) => es.iter_mut().collect(),
        }
    }

    /// The X, Y, Z expressions.
    pub fn xyz(&self) -> [&Expr; 3] {
        match self {
            CellSizeParam::Uniform(e) => [e, e, e],
            CellSizeParam::PerAxis([x, y, z]) => [x, y, z],
        }
    }
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

impl LatticeFeature {
    /// A lattice of `cell` in `body` with a cubic `cell_size` (length expression) and a uniform
    /// `thickness`, no skin, no rotation, replacing the body.
    pub fn new(body: BodyId, cell: LatticeCellParam, cell_size: &str, thickness: &str) -> Self {
        LatticeFeature {
            body: Some(body),
            cell,
            cell_size: CellSizeParam::Uniform(inline(cell_size)),
            rotation: ["0 deg", "0 deg", "0 deg"].map(inline),
            thickness: ThicknessParam::uniform(thickness),
            skin: None,
            solid_regions: Vec::new(),
            min_feature: inline(DEFAULT_MIN_FEATURE),
            body_field: BodyFieldParam::Auto,
            output: OutputMode::Replace,
        }
    }

    /// With a skin of `thickness` and the open faces `open_faces`.
    #[must_use]
    pub fn with_skin(mut self, thickness: &str, open_faces: Vec<TopoRef>) -> Self {
        self.skin = Some(SkinParams {
            thickness: inline(thickness),
            open_faces,
        });
        self
    }

    /// With a solid region within `distance` of `faces`.
    #[must_use]
    pub fn with_solid_region(mut self, faces: Vec<TopoRef>, distance: &str) -> Self {
        self.solid_regions.push(SolidRegionParams {
            faces,
            distance: inline(distance),
        });
        self
    }

    /// With the lattice frame rotated about X, Y, Z (angle expressions).
    #[must_use]
    pub fn rotated(mut self, rotation: [&str; 3]) -> Self {
        self.rotation = rotation.map(inline);
        self
    }

    /// With per-axis cell sizes.
    #[must_use]
    pub fn with_cell_size(mut self, cell_size: [&str; 3]) -> Self {
        self.cell_size = CellSizeParam::PerAxis(cell_size.map(inline));
        self
    }

    /// With a thickness (uniform or graded).
    #[must_use]
    pub fn with_thickness(mut self, t: ThicknessParam) -> Self {
        self.thickness = t;
        self
    }

    /// Every face pick (open faces, then solid regions).
    fn face_refs(&self) -> impl Iterator<Item = &TopoRef> {
        self.skin
            .iter()
            .flat_map(|s| s.open_faces.iter())
            .chain(self.solid_regions.iter().flat_map(|r| r.faces.iter()))
    }
}

/// Evaluated lattice values (shared by `compute` and the dialog's live notes).
#[derive(Clone, Debug, PartialEq)]
pub struct LatticeValues {
    /// Cell size per axis, mm.
    pub cell: Vec3,
    /// Rotation angles about X, Y, Z, rad.
    pub rotation: [f64; 3],
    /// Smallest and largest thickness value (mm; a graded value's ramp outputs).
    pub thickness: (f64, f64),
    /// Skin thickness, mm.
    pub skin: Option<f64>,
    /// Solid region distances, mm.
    pub regions: Vec<f64>,
    /// Minimum feature size, mm.
    pub min_feature: f64,
}

fn finite(field: &'static str, v: f64) -> Result<f64, FeatureError> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(invalid(field, "must be a finite number"))
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    FeatureError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

fn positive(field: &'static str, v: f64, what: &str) -> Result<f64, FeatureError> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(invalid(field, format!("{what} must be greater than zero")))
    }
}

/// Evaluates the values of `f` with `length` / `angle` evaluators (a `RecomputeCtx`, or the
/// design's parameter table in the dialog).
///
/// # Errors
/// Expression errors; values out of range (`InvalidValue` naming the field).
pub fn lattice_values(
    f: &LatticeFeature,
    length: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
    angle: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
) -> Result<LatticeValues, FeatureError> {
    let mut cell = [0.0; 3];
    for (v, e) in cell.iter_mut().zip(f.cell_size.xyz()) {
        *v = positive("cell_size", length(e)?, "the cell size")?;
    }
    let (lo, hi) = (
        cell.iter().copied().fold(f64::INFINITY, f64::min),
        cell.iter().copied().fold(0.0, f64::max),
    );
    if hi > 16.0 * lo {
        return Err(invalid(
            "cell_size",
            format!("the cell sizes differ by more than 16 : 1 ({lo} mm to {hi} mm)"),
        ));
    }
    let mut rotation = [0.0; 3];
    for (v, e) in rotation.iter_mut().zip(&f.rotation) {
        *v = finite("rotation", angle(e)?)?;
    }
    let thickness = match &f.thickness {
        ThicknessParam::Uniform(e) => {
            let t = finite("thickness", length(e)?)?;
            (t, t)
        }
        ThicknessParam::Graded { ramp, .. } => {
            let a = finite("ramp_output", length(&ramp.output[0])?)?;
            let b = finite("ramp_output", length(&ramp.output[1])?)?;
            (a.min(b), a.max(b))
        }
    };
    if f.cell.thickness_is_size() && thickness.0 <= 0.0 {
        return Err(invalid(
            "thickness",
            format!(
                "the {} thickness must be greater than zero everywhere (it can reach {} mm)",
                f.cell.thickness_noun(),
                thickness.0
            ),
        ));
    }
    let skin = match &f.skin {
        Some(s) => Some(positive(
            "skin_thickness",
            length(&s.thickness)?,
            "the skin",
        )?),
        None => None,
    };
    let mut regions = Vec::with_capacity(f.solid_regions.len());
    for r in &f.solid_regions {
        regions.push(positive(
            "solid_distance",
            length(&r.distance)?,
            "the distance",
        )?);
    }
    let min_feature = finite("min_feature", length(&f.min_feature)?)?;
    if min_feature < 0.0 {
        return Err(invalid("min_feature", "must not be negative"));
    }
    Ok(LatticeValues {
        cell: Vec3::from(cell),
        rotation,
        thickness,
        skin,
        regions,
        min_feature,
    })
}

/// The minimum-feature warnings of `v` for `cell` (empty when everything is thick enough).
pub fn min_feature_warnings(cell: &LatticeCellParam, v: &LatticeValues) -> Vec<String> {
    let mut out = Vec::new();
    let mf = v.min_feature;
    if cell.thickness_is_size() && v.thickness.0 < mf {
        let noun = cell.thickness_noun();
        out.push(if v.thickness.0 < v.thickness.1 {
            format!(
                "the {noun} thickness goes down to {} mm, below the minimum feature size of \
                 {} mm: thinner {noun}s may not print",
                fmt_mm(v.thickness.0),
                fmt_mm(mf)
            )
        } else {
            format!(
                "the {noun} thickness of {} mm is below the minimum feature size of {} mm: it \
                 may not print",
                fmt_mm(v.thickness.0),
                fmt_mm(mf)
            )
        });
    }
    if let Some(s) = v.skin
        && s < mf
    {
        out.push(format!(
            "the skin thickness of {} mm is below the minimum feature size of {} mm: it may \
             not print",
            fmt_mm(s),
            fmt_mm(mf)
        ));
    }
    out
}

/// A length for messages: up to 4 decimals, trailing zeros dropped.
fn fmt_mm(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" {
        "0".to_owned()
    } else {
        s.to_owned()
    }
}

/// Rotation about world X, then Y, then Z.
pub fn lattice_rotation([rx, ry, rz]: [f64; 3]) -> Quat {
    Quat::from_rotation_z(rz) * Quat::from_rotation_y(ry) * Quat::from_rotation_x(rx)
}

/// The automatic bake cell of a body with bounds `b` and skin `skin`: a quarter of the skin
/// (so the skin stays within an eighth of itself), at most [`MAX_AUTO_BAKE_CELL`] mm, at least
/// the diagonal over [`BAKE_CELLS_ACROSS`].
pub fn auto_bake_cell(b: &Aabb3, skin: Option<f64>) -> f64 {
    let fine = skin.map_or(MAX_AUTO_BAKE_CELL, |s| (0.25 * s).min(MAX_AUTO_BAKE_CELL));
    let d = b.diagonal();
    if d.is_finite() && d > 0.0 {
        fine.max(d / BAKE_CELLS_ACROSS)
    } else {
        fine
    }
}

/// The distance band of a mesh body field: the skin and the solid regions must be exact, plus
/// two cells and a margin; whole millimetres, so small edits keep a cached bake.
fn body_band(v: &LatticeValues, cell: f64) -> f64 {
    let need = v
        .regions
        .iter()
        .copied()
        .fold(v.skin.unwrap_or(0.0), f64::max);
    (need + 2.0 * cell + 1.0).ceil().max(2.0)
}

/// The body field graph of a prepared mesh / solid body: its exact `MeshSdf`, or the grid it
/// is baked to (see [`BodyFieldParam`]).
fn body_field(
    ctx: &RecomputeCtx<'_>,
    f: &LatticeFeature,
    p: &PreparedBody,
    v: &LatticeValues,
    picks: bool,
    out: &mut FeatureOutput,
) -> Result<SdfGraph, FeatureError> {
    let bounds = p.bounds();
    let bake = match &f.body_field {
        BodyFieldParam::Exact => None,
        BodyFieldParam::Auto if picks || p.mesh.face_count() <= AUTO_BAKE_TRIANGLES => None,
        BodyFieldParam::Auto => Some(auto_bake_cell(&bounds, v.skin)),
        BodyFieldParam::Sampled(e) => {
            let h = positive("body_cell", ctx.eval_length(e)?, "the sampling cell")?;
            if picks {
                out.warnings.push(warning(
                    "open faces and solid regions need the exact body field: the sampled \
                     field is not used"
                        .to_owned(),
                ));
                None
            } else {
                Some(h)
            }
        }
    };
    let mut b = GraphBuilder::new();
    let root = match bake {
        Some(h) => {
            let band = body_band(v, h);
            ctx.progress(0.5, "bake body field");
            let (grid, _seconds) = match ctx.job() {
                Some(job) => p.grid(h, band, &job.sub(0.5, 0.9)),
                None => p.grid(h, band, &amg_jobs::JobCtx::detached()),
            }?;
            b.add(Node::Grid(grid))
                .map_err(ImplicitFeatureError::from)?
        }
        None => {
            // The finest automatic bake cell gives a sensible exact band too.
            let band = body_band(v, auto_bake_cell(&bounds, v.skin));
            b.add(Node::MeshSdf(Arc::new(p.sdf(band))))
                .map_err(ImplicitFeatureError::from)?
        }
    };
    Ok(b.finish(root).map_err(ImplicitFeatureError::from)?)
}

/// The groups of `picks` on `body`, checked against the prepared mesh.
fn groups_on(
    picks: &[FacePick],
    body: BodyId,
    p: Option<&PreparedBody>,
    field: &'static str,
) -> Result<Vec<FaceGroupId>, FeatureError> {
    let mut out = Vec::new();
    for pick in picks {
        if pick.body != body {
            return Err(invalid(field, "pick faces of the lattice body"));
        }
        let Some(p) = p else {
            return Err(invalid(
                field,
                "an implicit body has no faces; fill a solid or mesh body to leave faces open \
                 or keep them solid",
            ));
        };
        if !p.has_group(pick.group) {
            return Err(ImplicitFeatureError::UnresolvedFace.into());
        }
        if !out.contains(&pick.group) {
            out.push(pick.group);
        }
    }
    Ok(out)
}

/// Renames `amg-implicit` validation fields to the feature's.
fn rename(e: ImplicitFeatureError) -> FeatureError {
    match e {
        ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::InvalidValue {
            field,
            msg,
        }) => {
            let field = match field {
                "cell" => "cell_size",
                "open_groups" => "open_faces",
                "solid_regions" => "solid_faces",
                "skin" => "skin_thickness",
                other => other,
            };
            FeatureError::InvalidValue { field, msg }
        }
        other => other.into(),
    }
}

impl Feature for LatticeFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = self.body.into_iter().map(Dependency::Body).collect();
        for r in self.face_refs() {
            let b = Dependency::Body(r.body);
            if !d.contains(&b) {
                d.push(b);
            }
        }
        d.extend(
            self.face_refs()
                .map(|r| Dependency::Entity(EntityRef::Topo(r.clone()))),
        );
        for dep in self.thickness.inputs() {
            if !d.contains(&dep) {
                d.push(dep);
            }
        }
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut v: Vec<&Expr> = self.cell_size.exprs();
        v.extend(&self.rotation);
        v.extend(self.thickness.exprs());
        if let Some(s) = &self.skin {
            v.push(&s.thickness);
        }
        v.extend(self.solid_regions.iter().map(|r| &r.distance));
        v.push(&self.min_feature);
        if let BodyFieldParam::Sampled(e) = &self.body_field {
            v.push(e);
        }
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let mut v: Vec<(&mut Expr, Dimension)> = self
            .cell_size
            .exprs_mut()
            .into_iter()
            .map(|e| (e, Dimension::LENGTH))
            .collect();
        v.extend(self.rotation.iter_mut().map(|e| (e, Dimension::ANGLE)));
        v.extend(self.thickness.exprs_mut());
        if let Some(s) = &mut self.skin {
            v.push((&mut s.thickness, Dimension::LENGTH));
        }
        v.extend(
            self.solid_regions
                .iter_mut()
                .map(|r| (&mut r.distance, Dimension::LENGTH)),
        );
        v.push((&mut self.min_feature, Dimension::LENGTH));
        if let BodyFieldParam::Sampled(e) = &mut self.body_field {
            v.push((e, Dimension::LENGTH));
        }
        v
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select the body to fill")?;
        let mut out = FeatureOutput::default();
        let v = {
            let c: &RecomputeCtx<'_> = ctx;
            lattice_values(self, &|e| c.eval_length(e), &|e| c.eval_angle(e))?
        };
        let open = match &self.skin {
            Some(s) => faces::resolve_faces(ctx, &s.open_faces, "open_faces")?,
            None => Vec::new(),
        };
        let mut region_picks = Vec::with_capacity(self.solid_regions.len());
        for r in &self.solid_regions {
            let picks = faces::resolve_faces(ctx, &r.faces, "solid_faces")?;
            if picks.is_empty() {
                return Err(invalid("solid_faces", "pick the faces to keep solid"));
            }
            region_picks.push(picks);
        }
        let picks = !open.is_empty() || !region_picks.is_empty();
        ctx.check_cancelled()?;

        // The body as a distance field.
        let geom = ctx.body(body)?;
        let (body_graph, prepared, before) = match geom {
            BodyGeom::Implicit(g) => (Arc::clone(g), None, Some(Arc::clone(g))),
            BodyGeom::Mesh(_) | BodyGeom::Solid(_) => {
                let p = faces::prepare(ctx, body)?;
                out.warnings.extend(p.notes.iter().cloned().map(warning));
                let graph = body_field(ctx, self, &p, &v, picks, &mut out)?;
                (Arc::new(graph), Some(p), None)
            }
            _ => return Err(ImplicitFeatureError::UnsupportedInput.into()),
        };
        let bounds = match &prepared {
            Some(p) => p.bounds(),
            None => body_graph.bounds(),
        };
        if bounds.is_empty() {
            return Err(invalid("body", "the body is empty"));
        }
        let open_groups = groups_on(&open, body, prepared.as_deref(), "open_faces")?;
        let mut regions = Vec::with_capacity(region_picks.len());
        for (p, d) in region_picks.iter().zip(&v.regions) {
            regions.push(SolidRegion {
                groups: groups_on(p, body, prepared.as_deref(), "solid_faces")?,
                distance: *d,
            });
        }
        ctx.check_cancelled()?;
        ctx.progress(0.9, "build lattice");

        let mut b = GraphBuilder::new();
        let body_node = b.import(&body_graph);
        let domain = bounds.expanded(1.0);
        let thickness = self.thickness.scalar(ctx, &mut b, "thickness", domain)?;
        if self.cell.thickness_is_size() {
            let r = thickness.range();
            if r.lo.is_nan() || r.lo <= 0.0 {
                return Err(invalid(
                    "thickness",
                    format!(
                        "the {} thickness must be greater than zero everywhere (it can reach {} \
                         mm)",
                        self.cell.thickness_noun(),
                        r.lo
                    ),
                ));
            }
        }
        let frame =
            Transform::from_rotation_translation(lattice_rotation(v.rotation), bounds.center());
        let node = match &self.cell {
            LatticeCellParam::Tpms { kind, mode } => {
                LatticeNode::tpms(*kind, *mode, 1.0, thickness)
            }
            LatticeCellParam::Strut(c) => {
                LatticeNode::strut(Arc::new(UnitCell::builtin(*c)), 1.0, thickness)
            }
            LatticeCellParam::Custom(u) => LatticeNode::strut(Arc::new(u.clone()), 1.0, thickness),
        }
        .with_cell(v.cell)
        .with_frame(frame);
        let lattice = b.add(Node::Lattice(node)).map_err(|e| rename(e.into()))?;
        let skin = v.skin.map(|t| Skin {
            thickness: Scalar::Const(t),
            open_groups: open_groups.clone(),
        });
        let root = b
            .add(Node::InBody {
                lattice,
                body: body_node,
                skin,
                solid_regions: regions,
            })
            .map_err(|e| rename(e.into()))?;
        let graph = b.finish(root).map_err(|e| rename(e.into()))?;

        for msg in min_feature_warnings(&self.cell, &v) {
            out.warnings.push(Diagnostic {
                message: msg,
                cause: None,
                entities: vec![EntityRef::Body(body)],
            });
        }
        emit(ctx, body, self.output, before.as_ref(), graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(LatticeFeature, "implicit.lattice", version = 1);
