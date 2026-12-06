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
//! meshed until display, `implicit.to_mesh` or export (decimated like any implicit body since
//! IMP-17). The lattice frame is centred on the body's bounding box and
//! rotated about world X, then Y, then Z.
//!
//! A conformal mapping (IMP-09, [`ConformalParam`]) bends the cells around an axis, a centre
//! or along path curves: TPMS lattices are evaluated through the map
//! (`amg_implicit::lattice::conformal`), strut lattices are instanced through it into a beam
//! graph (`BeamGraph::from_conformal`, clipped to the body; graded struts get per-node radii)
//! in the recompute job, with progress and cancellation.
//!
//! A Voronoi foam (IMP-14, [`LatticeCellParam::Stochastic`]) is an open-cell stochastic
//! lattice: `BeamGraph::stochastic` (jittered seeds, exact Delaunay, Voronoi edges as struts,
//! clipped to the body) is built in the recompute job with progress and cancellation; the cell
//! size is the foam's mean strut length (one value; no mapping; the rotation does not apply to
//! an isotropic foam), the seed picks the arrangement (same seed, same foam), and a graded
//! thickness gives per-node radii.
//!
//! Mesh and solid bodies enter as distance fields (QUESTIONS #63): solids through the BREP-08
//! tessellation with one face group per B-rep face, so picked faces become open-face and
//! solid-region groups. The body field is exact (`MeshSdf`) when faces are picked or the mesh is
//! small, and baked to a sampled grid (IMP-12) for large meshes ([`BodyFieldParam`]), which is
//! what keeps a million-triangle body fast to sample (R3). Preparing a body (tessellation, BVH,
//! winding numbers) and baking it are cached per body geometry, so the dialog's live preview
//! and the commit do them once.

use std::sync::Arc;

use amg_core::{Aabb3, Dimension, Point3, Quat, Transform, Vec3};
use amg_doc::{
    BodyGeom, BodyId, Dependency, Diagnostic, EntityRef, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, TopoRef,
};
use amg_implicit::{
    BeamGraph, ConformalMap, CylindricalMap, GraphBuilder, ImplicitError, LatticeNode, Node,
    Scalar, SdfGraph, Skin, SolidRegion, SphericalMap, StrutCell, SweepMap, TpmsKind, TpmsMode,
    UnitCell,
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
    /// IMP-14: a stochastic Voronoi foam (open cells; the thickness is the strut diameter and
    /// the cell size the mean strut length). The same `seed` gives the same foam.
    Stochastic {
        /// Random seed of the jittered foam seeds.
        seed: u32,
    },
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
            LatticeCellParam::Strut(_)
            | LatticeCellParam::Custom(_)
            | LatticeCellParam::Stochastic { .. } => "strut",
        }
    }

    /// Whether this is a Voronoi foam (IMP-14).
    pub fn is_stochastic(&self) -> bool {
        matches!(self, LatticeCellParam::Stochastic { .. })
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

/// A conformal mapping of the lattice cells (IMP-09). The cell sizes keep their axes: X is
/// radial (cylinder, sphere) or across the path, Y across the path, Z along the axis or the
/// path.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum ConformalParam {
    /// Cells around the lattice Z axis through the body's centre (tilted by the rotation):
    /// `cells_around` cells around (a whole number, so the lattice closes), X cells
    /// radially from `inner_radius`, Z cells along the axis. Nearer the axis than the inner
    /// radius the lattice is empty (with an inner radius of 0, inside the radius where a cell
    /// around is half a radial cell).
    Cylindrical {
        /// Cells around (≥ 3).
        cells_around: Expr,
        /// Where the radial cells start (≥ 0).
        inner_radius: Expr,
    },
    /// Cells around the body's centre: X cells radially from `inner_radius`, `cells_around`
    /// around the lattice Z axis and half as many from pole to pole; one polar cell at each
    /// pole is left empty (the cells around shrink to nothing there).
    Spherical {
        /// Cells around (≥ 3).
        cells_around: Expr,
        /// Where the radial cells start (≥ 0).
        inner_radius: Expr,
    },
    /// Cells along path curves (edges or sketch curves, chained end to end): X and Y cells
    /// across the path (along its rotation-minimising normal and binormal), Z along it (a
    /// whole number of cells around a closed path), within `radius` of the path. The
    /// orientation fields do not apply.
    Path {
        /// The path curves.
        path: Vec<EntityRef>,
        /// How far from the path the lattice reaches (> 0, below the path's smallest radius
        /// of curvature).
        radius: Expr,
    },
}

impl ConformalParam {
    /// Cylindrical cells (`cells_around` a count expression, `inner_radius` a length).
    pub fn cylindrical(cells_around: &str, inner_radius: &str) -> Self {
        ConformalParam::Cylindrical {
            cells_around: inline(cells_around),
            inner_radius: inline(inner_radius),
        }
    }

    /// Spherical cells.
    pub fn spherical(cells_around: &str, inner_radius: &str) -> Self {
        ConformalParam::Spherical {
            cells_around: inline(cells_around),
            inner_radius: inline(inner_radius),
        }
    }

    /// Cells along `path` within `radius`.
    pub fn path(path: Vec<EntityRef>, radius: &str) -> Self {
        ConformalParam::Path {
            path,
            radius: inline(radius),
        }
    }

    fn exprs(&self) -> Vec<&Expr> {
        match self {
            ConformalParam::Cylindrical {
                cells_around,
                inner_radius,
            }
            | ConformalParam::Spherical {
                cells_around,
                inner_radius,
            } => vec![cells_around, inner_radius],
            ConformalParam::Path { radius, .. } => vec![radius],
        }
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        match self {
            ConformalParam::Cylindrical {
                cells_around,
                inner_radius,
            }
            | ConformalParam::Spherical {
                cells_around,
                inner_radius,
            } => vec![
                (cells_around, Dimension::NONE),
                (inner_radius, Dimension::LENGTH),
            ],
            ConformalParam::Path { radius, .. } => vec![(radius, Dimension::LENGTH)],
        }
    }
}

/// Evaluated conformal values (the dialog's notes and `compute`).
#[derive(Clone, Debug, PartialEq)]
pub enum ConformalValues {
    /// Around an axis.
    Cylindrical {
        /// Cells around.
        cells_around: u32,
        /// Where the radial cells start, mm.
        inner_radius: f64,
    },
    /// Around a centre.
    Spherical {
        /// Cells around.
        cells_around: u32,
        /// Where the radial cells start, mm.
        inner_radius: f64,
    },
    /// Along a path.
    Path {
        /// Reach from the path, mm.
        radius: f64,
    },
}

/// Most cells around a conformal lattice.
pub const MAX_CELLS_AROUND: u32 = 10_000;

/// Evaluates the conformal values of `f` (`None` without a mapping) with `length` and
/// `count` (dimensionless) evaluators.
///
/// # Errors
/// Expression errors; a count that is not a whole number from 3 to [`MAX_CELLS_AROUND`]
/// (`cells_around`); a negative inner radius (`inner_radius`); a path radius that is not > 0
/// (`path_radius`).
pub fn conformal_values(
    f: &LatticeFeature,
    length: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
    count: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
) -> Result<Option<ConformalValues>, FeatureError> {
    let around = |e: &Expr| -> Result<u32, FeatureError> {
        let x = count(e)?;
        let r = x.round();
        if !x.is_finite() || (x - r).abs() > 1e-9 || r < 3.0 || r > f64::from(MAX_CELLS_AROUND) {
            return Err(invalid(
                "cells_around",
                format!(
                    "the cells around must be a whole number from 3 to {MAX_CELLS_AROUND}, not {x}"
                ),
            ));
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "checked integral, 3 ≤ r ≤ MAX_CELLS_AROUND"
        )]
        Ok(r as u32)
    };
    let inner = |e: &Expr| -> Result<f64, FeatureError> {
        let r = finite("inner_radius", length(e)?)?;
        if r < 0.0 {
            return Err(invalid(
                "inner_radius",
                "the inner radius must not be negative",
            ));
        }
        Ok(r)
    };
    Ok(match &f.conformal {
        None => None,
        Some(ConformalParam::Cylindrical {
            cells_around,
            inner_radius,
        }) => Some(ConformalValues::Cylindrical {
            cells_around: around(cells_around)?,
            inner_radius: inner(inner_radius)?,
        }),
        Some(ConformalParam::Spherical {
            cells_around,
            inner_radius,
        }) => Some(ConformalValues::Spherical {
            cells_around: around(cells_around)?,
            inner_radius: inner(inner_radius)?,
        }),
        Some(ConformalParam::Path { radius, .. }) => Some(ConformalValues::Path {
            radius: positive("path_radius", length(radius)?, "the path radius")?,
        }),
    })
}

/// The radial domain `[inner, outer]` of a cylindrical or spherical mapping of `bounds` (the
/// body's box in the lattice frame, `rmax` its farthest corner): from the inner radius (or,
/// with 0, where a cell around is half a radial cell) to the farthest corner.
pub fn conformal_radii(
    cells_around: u32,
    cell_radial: f64,
    inner_radius: f64,
    rmax: f64,
) -> [f64; 2] {
    let lo = if inner_radius > 0.0 {
        inner_radius
    } else {
        f64::from(cells_around) * cell_radial / (4.0 * std::f64::consts::PI)
    };
    [lo, rmax * (1.0 + 1e-9) + 1e-6]
}

/// Renames the map constructors' fields to the dialog's.
fn rename_map(e: ImplicitError, path: bool) -> FeatureError {
    match e {
        ImplicitError::InvalidValue { field, msg } => {
            let field = match field {
                "cells_around" | "cells_polar" => "cells_around",
                "radius" if path => "path_radius",
                "radius" => "inner_radius",
                "cell" => "cell_size",
                other => other,
            };
            FeatureError::InvalidValue { field, msg }
        }
        other => ImplicitFeatureError::from(other).into(),
    }
}

/// Points along a path chain, about every `spacing` mm (at most 20 000), and whether it is
/// closed.
fn path_points(
    ctx: &RecomputeCtx<'_>,
    refs: &[EntityRef],
    spacing: f64,
) -> Result<(Vec<Point3>, bool), FeatureError> {
    if refs.is_empty() {
        return Err(invalid("path", "select the path curves"));
    }
    let chain = crate::solid::pattern::path::resolve_path(ctx, refs)?;
    let len = chain.length();
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "clamped to 4 ..= 20 000"
    )]
    let n = (len / spacing).ceil().clamp(4.0, 20_000.0) as usize;
    let closed = chain.is_closed();
    let last = if closed { n - 1 } else { n };
    let pts = (0..=last)
        .map(|i| chain.point_at(len * i as f64 / n as f64))
        .collect();
    Ok((pts, closed))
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
    /// IMP-09: a conformal mapping of the cells; `None` = a box grid in the lattice frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub conformal: Option<ConformalParam>,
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
            conformal: None,
        }
    }

    /// With a conformal mapping (IMP-09).
    #[must_use]
    pub fn with_conformal(mut self, c: ConformalParam) -> Self {
        self.conformal = Some(c);
        self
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
    if f.cell.is_stochastic() && hi - lo > 1e-9 * hi {
        return Err(invalid(
            "cell_size",
            "a Voronoi foam has one cell size (its mean strut length), not one per axis",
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
        ImplicitFeatureError::Implicit(ImplicitError::InvalidValue { field, msg }) => {
            let field = match field {
                "cell" => "cell_size",
                "open_groups" => "open_faces",
                "solid_regions" => "solid_faces",
                "mean_cell" => "cell_size",
                "skin" => "skin_thickness",
                other => other,
            };
            FeatureError::InvalidValue { field, msg }
        }
        other => other.into(),
    }
}

impl LatticeFeature {
    /// The conformal map of `cv` for a body with `bounds` and the frame it applies in (the
    /// lattice frame; the world for a path).
    fn conformal_map(
        &self,
        ctx: &RecomputeCtx<'_>,
        cv: &ConformalValues,
        v: &LatticeValues,
        frame: Transform,
        bounds: Aabb3,
    ) -> Result<(ConformalMap, Transform), FeatureError> {
        let inv = frame.inverse();
        let corners = (0..8).map(|i| {
            inv.transform_point3(Point3::new(
                if i & 1 == 0 {
                    bounds.min.x
                } else {
                    bounds.max.x
                },
                if i & 2 == 0 {
                    bounds.min.y
                } else {
                    bounds.max.y
                },
                if i & 4 == 0 {
                    bounds.min.z
                } else {
                    bounds.max.z
                },
            ))
        });
        let c = v.cell;
        Ok(match cv {
            ConformalValues::Cylindrical {
                cells_around,
                inner_radius,
            } => {
                let rmax = corners.map(|p| p.x.hypot(p.y)).fold(0.0, f64::max);
                let r = conformal_radii(*cells_around, c.x, *inner_radius, rmax);
                if r[0] >= r[1] {
                    return Err(invalid(
                        "inner_radius",
                        format!(
                            "the inner radius ({:.4} mm) is beyond the body ({rmax:.4} mm)",
                            r[0]
                        ),
                    ));
                }
                let m = CylindricalMap::new(*cells_around, c.x, c.z, *inner_radius, r)
                    .map_err(|e| rename_map(e, false))?;
                (m.into(), frame)
            }
            ConformalValues::Spherical {
                cells_around,
                inner_radius,
            } => {
                let rmax = corners.map(Vec3::length).fold(0.0, f64::max);
                let r = conformal_radii(*cells_around, c.x, *inner_radius, rmax);
                if r[0] >= r[1] {
                    return Err(invalid(
                        "inner_radius",
                        format!(
                            "the inner radius ({:.4} mm) is beyond the body ({rmax:.4} mm)",
                            r[0]
                        ),
                    ));
                }
                let polar = (cells_around / 2).max(3);
                let m = SphericalMap::new(*cells_around, polar, c.x, *inner_radius, r)
                    .map_err(|e| rename_map(e, false))?;
                (m.into(), frame)
            }
            ConformalValues::Path { radius } => {
                let Some(ConformalParam::Path { path, .. }) = &self.conformal else {
                    return Err(invalid("path", "select the path curves"));
                };
                let (pts, closed) = path_points(ctx, path, 0.25 * c.min_element())?;
                let m = SweepMap::new(&pts, closed, c.to_array(), *radius)
                    .map_err(|e| rename_map(e, true))?;
                (m.into(), Transform::IDENTITY)
            }
        })
    }

    /// The lattice node of a conformal mapping: a TPMS through the map, or the strut cell
    /// instanced through it into a beam graph clipped to the body (in the recompute job).
    #[allow(clippy::too_many_arguments, reason = "the evaluated parts of compute")]
    fn conformal_node(
        &self,
        ctx: &RecomputeCtx<'_>,
        map: ConformalMap,
        frame: Transform,
        thickness: Scalar,
        body: &Arc<SdfGraph>,
        bounds: Aabb3,
        domain: Aabb3,
    ) -> Result<LatticeNode, FeatureError> {
        let unit = match &self.cell {
            LatticeCellParam::Tpms { kind, mode } => {
                return Ok(LatticeNode::tpms(*kind, *mode, 1.0, thickness)
                    .with_frame(frame)
                    .with_map(map));
            }
            LatticeCellParam::Strut(c) => UnitCell::builtin(*c),
            LatticeCellParam::Custom(u) => u.clone(),
            LatticeCellParam::Stochastic { .. } => {
                return Err(invalid(
                    "mapping",
                    "a Voronoi foam has no mapping; choose the box grid",
                ));
            }
        };
        let diameter = match &thickness {
            Scalar::Const(t) => *t,
            // Graded: per-node radii below; any positive placeholder while instancing.
            Scalar::Field { ramp, .. } => ramp.output_range().hi,
        };
        ctx.progress(0.9, "instance conformal struts");
        let detached = amg_jobs::JobCtx::detached();
        let sub = ctx.job().map(|j| j.sub(0.9, 0.98));
        let job = sub.as_ref().unwrap_or(&detached);
        let mut g = BeamGraph::from_conformal(&unit, &map, &frame, diameter, &**body, bounds, job)
            .map_err(|e| rename(e.into()))?;
        if g.is_empty() {
            return Err(invalid(
                "cell_size",
                "no strut of the conformal lattice lies in the body; check the mapping and the \
                 cell size",
            ));
        }
        self.grade(ctx, &mut g, &thickness, domain, job)?;
        Ok(LatticeNode::beams(Arc::new(g)))
    }

    /// Per-node strut radii of a beam graph for a graded thickness (IMP-16 `BeamGraph::graded`);
    /// nothing for a uniform one.
    fn grade(
        &self,
        ctx: &RecomputeCtx<'_>,
        g: &mut BeamGraph,
        thickness: &Scalar,
        domain: Aabb3,
        job: &amg_jobs::JobCtx,
    ) -> Result<(), FeatureError> {
        if matches!(thickness, Scalar::Field { .. }) {
            let mut fb = GraphBuilder::new();
            if let Scalar::Field { field, ramp } =
                self.thickness.scalar(ctx, &mut fb, "thickness", domain)?
            {
                let fg = fb.finish_field(field).map_err(ImplicitFeatureError::from)?;
                g.graded(&fg, &ramp, job).map_err(|e| rename(e.into()))?;
            }
        }
        Ok(())
    }

    /// The lattice node of a Voronoi foam (IMP-14): `BeamGraph::stochastic` of the body with
    /// mean strut length `mean_cell`, clipped to the body, in the recompute job (progress,
    /// cancel); a graded thickness gives per-node radii.
    #[allow(clippy::too_many_arguments, reason = "the evaluated parts of compute")]
    fn stochastic_node(
        &self,
        ctx: &RecomputeCtx<'_>,
        seed: u32,
        mean_cell: f64,
        thickness: Scalar,
        body: &Arc<SdfGraph>,
        bounds: Aabb3,
        domain: Aabb3,
    ) -> Result<LatticeNode, FeatureError> {
        let diameter = match &thickness {
            Scalar::Const(t) => *t,
            // Graded: per-node radii below; any positive placeholder while building.
            Scalar::Field { ramp, .. } => ramp.output_range().hi,
        };
        ctx.progress(0.9, "build Voronoi foam");
        let detached = amg_jobs::JobCtx::detached();
        let sub = ctx.job().map(|j| j.sub(0.9, 0.98));
        let job = sub.as_ref().unwrap_or(&detached);
        let mut g = BeamGraph::stochastic(
            &**body,
            bounds,
            mean_cell,
            0.5 * diameter,
            u64::from(seed),
            job,
        )
        .map_err(|e| rename(e.into()))?;
        if g.is_empty() {
            return Err(invalid(
                "cell_size",
                "no strut of the foam lies in the body; use a smaller cell size",
            ));
        }
        self.grade(ctx, &mut g, &thickness, domain, job)?;
        Ok(LatticeNode::beams(Arc::new(g)))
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
        if let Some(ConformalParam::Path { path, .. }) = &self.conformal {
            for r in path {
                let dep = Dependency::Entity(r.clone());
                if !d.contains(&dep) {
                    d.push(dep);
                }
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
        if let Some(c) = &self.conformal {
            v.extend(c.exprs());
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
        if let Some(c) = &mut self.conformal {
            v.extend(c.exprs_mut());
        }
        v
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select the body to fill")?;
        let mut out = FeatureOutput::default();
        let (v, conformal) = {
            let c: &RecomputeCtx<'_> = ctx;
            (
                lattice_values(self, &|e| c.eval_length(e), &|e| c.eval_angle(e))?,
                conformal_values(self, &|e| c.eval_length(e), &|e| c.eval_scalar(e))?,
            )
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
        let node = match (conformal, &self.cell) {
            (None, LatticeCellParam::Stochastic { seed }) => {
                self.stochastic_node(ctx, *seed, v.cell.x, thickness, &body_graph, bounds, domain)?
            }
            (None, LatticeCellParam::Tpms { kind, mode }) => {
                LatticeNode::tpms(*kind, *mode, 1.0, thickness)
                    .with_cell(v.cell)
                    .with_frame(frame)
            }
            (None, LatticeCellParam::Strut(c)) => {
                LatticeNode::strut(Arc::new(UnitCell::builtin(*c)), 1.0, thickness)
                    .with_cell(v.cell)
                    .with_frame(frame)
            }
            (None, LatticeCellParam::Custom(u)) => {
                LatticeNode::strut(Arc::new(u.clone()), 1.0, thickness)
                    .with_cell(v.cell)
                    .with_frame(frame)
            }
            (Some(cv), _) => {
                let (map, frame) = self.conformal_map(ctx, &cv, &v, frame, bounds)?;
                self.conformal_node(ctx, map, frame, thickness, &body_graph, bounds, domain)?
            }
        };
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
