//! `mesh.convert`: a mesh body to a B-rep body (MESH-13 faceted, MESH-25 prismatic).

use amg_core::Dimension;
use amg_doc::naming::{OperandNaming, Role};
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Expr, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, TopoKind,
};
use serde::{Deserialize, Serialize};

use super::base::{check_range, input_mesh, positive_length, warning, with_job};
use super::to_brep::{ConvertMethod, ConvertOpts, convert, convert_prismatic};
use crate::solid::common::{finish_naming, op_kernel};

/// Role tag of a converted face (`MeshFacet#<face index>`, faces in region order).
pub const FACET_ROLE: &str = "MeshFacet";

/// The default planar tolerance literal of a new conversion.
pub const DEFAULT_TOLERANCE_EXPR: &str = "0.001 mm";
/// The default coplanar angle literal of a new conversion.
pub const DEFAULT_ANGLE_EXPR: &str = "0.5 deg";

/// A solid's volume differing from the mesh volume by more than this (relative) is a warning.
pub const VOLUME_WARN_REL: f64 = 1e-6;

/// Role tag of a prismatic face (`MeshFace#<face index>`, faces in region order).
pub const PRISMATIC_ROLE: &str = "MeshFace";
/// A prismatic solid's volume differing from the mesh volume by more than this (relative) is
/// a warning: the fitted surfaces bulge past the triangles of a curved part by up to the
/// tessellation's chord error, so a small difference is expected.
pub const PRISMATIC_VOLUME_WARN_REL: f64 = 0.01;

fn default_tolerance() -> Expr {
    Expr::Inline(DEFAULT_TOLERANCE_EXPR.into())
}

fn default_angle() -> Expr {
    Expr::Inline(DEFAULT_ANGLE_EXPR.into())
}

/// Converts a mesh body into a new B-rep body (slot 0); the mesh body stays (the UI hides it,
/// like Fusion). Faceted: one planar face per coplanar region, sewn into a solid when the mesh
/// is closed; an open mesh gives an open surface body with a warning. Non-manifold input fails
/// (run Repair first).
///
/// Face names: `MeshFacet#i` for the `i`-th planar face (regions in descending seed area),
/// so they survive recomputes of an unchanged mesh.
///
/// Prismatic (MESH-25): one fitted plane, cylinder, cone, sphere or torus per face, bounded by
/// the intersections of its neighbours ([`super::to_brep::prismatic`]); curved areas no
/// surface fits stay planar facets (warning). Faces are named `MeshFace#i`. The tolerance is
/// also the fitting tolerance (corners within it of their surface).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeshConvertFeature {
    /// The mesh body.
    pub body: BodyId,
    /// Faceted or prismatic (MESH-25).
    pub method: ConvertMethod,
    /// Planar tolerance (a length, > 0).
    #[serde(default = "default_tolerance")]
    pub tolerance: Expr,
    /// Largest normal deviation inside one planar face (an angle in (0, 90°)).
    #[serde(default = "default_angle")]
    pub angle: Expr,
}

impl MeshConvertFeature {
    /// A faceted conversion of `body` with the default tolerances.
    pub fn new(body: BodyId) -> MeshConvertFeature {
        MeshConvertFeature {
            body,
            method: ConvertMethod::Faceted,
            tolerance: default_tolerance(),
            angle: default_angle(),
        }
    }
}

impl Feature for MeshConvertFeature {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.body)]
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.tolerance, &self.angle]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        vec![
            (&mut self.tolerance, Dimension::LENGTH),
            (&mut self.angle, Dimension::ANGLE),
        ]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tol = positive_length(ctx, &self.tolerance, "tolerance")?;
        let angle = check_range(
            "angle",
            ctx.eval_angle(&self.angle)?,
            0.0,
            false,
            std::f64::consts::FRAC_PI_2,
            false,
        )?;
        let input = input_mesh(ctx, self.body)?;
        let opts = ConvertOpts {
            method: self.method,
            coplanar_angle: angle,
            fit_tolerance: tol,
        };
        let k = op_kernel(ctx);
        ctx.progress(0.0, "converting mesh to B-rep");
        if self.method == ConvertMethod::Prismatic {
            return Self::compute_prismatic(ctx, k, &input, &opts);
        }
        let c = with_job(ctx, |job| convert(k, &input, &opts, job))?;
        let mut out = FeatureOutput::default();
        if !c.faces.is_closed() {
            out.warnings.push(warning(format!(
                "the mesh is open ({} open edges): the result is an open surface body, not a \
                 solid; run Repair to close the mesh",
                c.faces.open_edges
            )));
        } else if let Ok(mp) = k.mass_props(&c.result.shape) {
            let mv = input.signed_volume();
            let rel = (mp.volume - mv).abs() / mv.abs().max(f64::MIN_POSITIVE);
            if rel > VOLUME_WARN_REL {
                out.warnings.push(warning(format!(
                    "the solid's volume ({:.6} mm³) differs from the mesh volume ({mv:.6} mm³) \
                     by {:.2e} (relative)",
                    mp.volume, rel
                )));
            }
        }
        if c.faces.faces.len() > c.faces.regions {
            out.warnings.push(warning(format!(
                "{} planar region(s) touch themselves and were split into several faces",
                c.faces.faces.len() - c.faces.regions
            )));
        }
        // Names: one fixed role per planar face (history operand = face index).
        let operands: Vec<(u16, OperandNaming<'_>)> = (0..c.faces.faces.len())
            .map(|i| {
                (
                    u16::try_from(i).unwrap_or(u16::MAX),
                    OperandNaming::Anonymous,
                )
            })
            .collect();
        let mut b = ctx.naming_builder();
        b.from_history(&operands, &c.result.history);
        for (f, &i) in c.face_source.iter().enumerate() {
            if i != u32::MAX {
                let f = u32::try_from(f).unwrap_or(u32::MAX);
                b.generated(TopoKind::Face, f, Role::new(FACET_ROLE, i), None);
            }
        }
        let naming = finish_naming(b, k, &c.result.shape, &mut out)?;
        out.bodies.push(BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created {
                geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(c.result.shape)),
                naming: Some(naming),
            },
        });
        Ok(out)
    }
}

impl MeshConvertFeature {
    /// The prismatic branch of `compute`.
    fn compute_prismatic(
        ctx: &mut RecomputeCtx<'_>,
        k: &dyn amg_brep::BrepKernel,
        input: &amg_mesh::IndexedMesh,
        opts: &ConvertOpts,
    ) -> Result<FeatureOutput, FeatureError> {
        let c = with_job(ctx, |job| convert_prismatic(k, input, opts, job))?;
        let mut out = FeatureOutput::default();
        if !c.faces.is_closed() {
            out.warnings.push(warning(format!(
                "the mesh is open ({} open edges): the result is an open surface body, not a                  solid; run Repair to close the mesh",
                c.faces.open_edges
            )));
        } else if let Ok(mp) = k.mass_props(&c.result.shape) {
            let mv = input.signed_volume();
            let rel = (mp.volume - mv).abs() / mv.abs().max(f64::MIN_POSITIVE);
            if rel > PRISMATIC_VOLUME_WARN_REL {
                out.warnings.push(warning(format!(
                    "the solid's volume ({:.6} mm³) differs from the mesh volume ({mv:.6} mm³)                      by {:.2e} (relative)",
                    mp.volume, rel
                )));
            }
        }
        let facets = c.faces.facet_faces();
        if facets > 0 {
            out.warnings.push(warning(format!(
                "{facets} planar facet(s) remain in curved areas no plane, cylinder, cone,                  sphere or torus fits"
            )));
        }
        let operands: Vec<(u16, OperandNaming<'_>)> = (0..c.faces.faces.len())
            .map(|i| {
                (
                    u16::try_from(i).unwrap_or(u16::MAX),
                    OperandNaming::Anonymous,
                )
            })
            .collect();
        let mut b = ctx.naming_builder();
        b.from_history(&operands, &c.result.history);
        for (f, &i) in c.face_source.iter().enumerate() {
            if i != u32::MAX {
                let f = u32::try_from(f).unwrap_or(u32::MAX);
                b.generated(TopoKind::Face, f, Role::new(PRISMATIC_ROLE, i), None);
            }
        }
        let naming = finish_naming(b, k, &c.result.shape, &mut out)?;
        out.bodies.push(BodyChange {
            id: ctx.new_body_id(0),
            change: BodyChangeKind::Created {
                geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(c.result.shape)),
                naming: Some(naming),
            },
        });
        Ok(out)
    }
}

amg_doc::register_feature!(MeshConvertFeature, "mesh.convert", version = 1);
