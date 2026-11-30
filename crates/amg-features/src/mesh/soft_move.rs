//! `mesh.soft_move` (MESH-15): direct edit of a mesh body: move / rotate face groups with the
//! surrounding surface following through a radial or geodesic falloff (`amg_mesh::soft_transform`).

use amg_core::math::glam::EulerRot;
use amg_core::{Dimension, Mat3, Point3, Transform, Vec3};
use amg_doc::{BodyId, Dependency, Expr, Feature, FeatureError, FeatureOutput, RecomputeCtx};
use amg_mesh::{Falloff, soft_pivot, soft_transform};
use serde::{Deserialize, Serialize};

use super::base::{emit, group_faces, input_mesh, positive_length, same_or_new, warning, with_job};
use super::{MeshEntityRef, MeshFeatureError, OutputMode};

/// Falloff profile of [`MeshSoftMoveFeature`] (the radius is [`SoftMoveParams::radius`]).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum FalloffKind {
    /// Only the groups move; the faces around them stretch.
    None,
    /// Weight falls linearly with the straight-line distance.
    Linear,
    /// Smooth (C¹) profile on the straight-line distance (default).
    #[default]
    Smooth,
    /// Smooth profile on the distance along the surface.
    Geodesic,
}

impl FalloffKind {
    /// Every kind, in dialog order.
    pub const ALL: [FalloffKind; 4] = [
        FalloffKind::Smooth,
        FalloffKind::Geodesic,
        FalloffKind::Linear,
        FalloffKind::None,
    ];

    /// The kernel falloff with `radius` (mm).
    pub fn with_radius(self, radius: f64) -> Falloff {
        match self {
            FalloffKind::None => Falloff::None,
            FalloffKind::Linear => Falloff::Linear { radius },
            FalloffKind::Smooth => Falloff::Smooth { radius },
            FalloffKind::Geodesic => Falloff::Geodesic { radius },
        }
    }

    /// Dialog label.
    pub fn label(self) -> &'static str {
        match self {
            FalloffKind::None => "None",
            FalloffKind::Linear => "Linear",
            FalloffKind::Smooth => "Smooth",
            FalloffKind::Geodesic => "Geodesic (along surface)",
        }
    }
}

/// The move of [`MeshSoftMoveFeature`]: a translation and a rotation about the groups'
/// area-weighted centroid (the pivot), as in the UI-06 triad / Move tool fields.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SoftMoveParams {
    /// Translation X, Y, Z (lengths).
    pub translate: [Expr; 3],
    /// Rotation about X, Y, Z through the pivot (angles), applied Z then Y then X
    /// (`EulerRot::ZYX`, like the assembly Move tool).
    pub rotate: [Expr; 3],
    /// Falloff profile.
    pub falloff: FalloffKind,
    /// Falloff radius (length > 0; unused with [`FalloffKind::None`]).
    pub radius: Expr,
}

impl Default for SoftMoveParams {
    /// No move, smooth falloff of 10 mm.
    fn default() -> Self {
        let mm = || Expr::Inline("0 mm".into());
        let deg = || Expr::Inline("0 deg".into());
        SoftMoveParams {
            translate: [mm(), mm(), mm()],
            rotate: [deg(), deg(), deg()],
            falloff: FalloffKind::Smooth,
            radius: Expr::Inline("10 mm".into()),
        }
    }
}

/// The rigid move of the groups: `T(pivot + t) · R(z, y, x) · T(-pivot)`; `values` are
/// `[tx, ty, tz, rx, ry, rz]` in mm and radians.
pub fn soft_move_transform(pivot: Point3, values: [f64; 6]) -> Transform {
    let r = Transform::from_mat3(Mat3::from_euler(
        EulerRot::ZYX,
        values[5],
        values[4],
        values[3],
    ));
    Transform::from_translation(pivot + Vec3::new(values[0], values[1], values[2]))
        * r
        * Transform::from_translation(-pivot)
}

/// Moves face groups of a mesh body; the surface around them follows with a falloff.
/// Topology, attributes and face groups are unchanged; only vertex positions move.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeshSoftMoveFeature {
    /// The mesh body.
    pub body: BodyId,
    /// The face groups that move with the full transform.
    pub groups: Vec<MeshEntityRef>,
    /// Move and falloff.
    pub params: SoftMoveParams,
    /// Replace the body or create a new one.
    pub output: OutputMode,
}

impl MeshSoftMoveFeature {
    /// A zero move of `groups` of `body` (smooth falloff, 10 mm), replacing the body.
    pub fn new(body: BodyId, groups: Vec<MeshEntityRef>) -> MeshSoftMoveFeature {
        MeshSoftMoveFeature {
            body,
            groups,
            params: SoftMoveParams::default(),
            output: OutputMode::Replace,
        }
    }
}

impl Feature for MeshSoftMoveFeature {
    fn inputs(&self) -> Vec<Dependency> {
        vec![Dependency::Body(self.body)]
    }

    fn exprs(&self) -> Vec<&Expr> {
        let p = &self.params;
        p.translate
            .iter()
            .chain(&p.rotate)
            .chain(std::iter::once(&p.radius))
            .collect()
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let p = &mut self.params;
        p.translate
            .iter_mut()
            .map(|e| (e, Dimension::LENGTH))
            .chain(p.rotate.iter_mut().map(|e| (e, Dimension::ANGLE)))
            .chain(std::iter::once((&mut p.radius, Dimension::LENGTH)))
            .collect()
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.groups.is_empty() {
            return Err(FeatureError::InvalidValue {
                field: "groups",
                msg: "select at least one face group to move".to_owned(),
            });
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let p = &self.params;
        let mut values = [0.0; 6];
        for (v, e) in values.iter_mut().zip(&p.translate) {
            *v = ctx.eval_length(e)?;
        }
        for (v, e) in values[3..].iter_mut().zip(&p.rotate) {
            *v = ctx.eval_angle(e)?;
        }
        if let Some(bad) = values.iter().find(|v| !v.is_finite()) {
            return Err(FeatureError::InvalidValue {
                field: "params.translate",
                msg: format!("must be finite, got {bad}"),
            });
        }
        let falloff = match p.falloff {
            FalloffKind::None => Falloff::None,
            k => k.with_radius(positive_length(ctx, &p.radius, "params.radius")?),
        };
        let input = input_mesh(ctx, self.body)?;
        let mut out = FeatureOutput::default();
        let faces = group_faces(ctx, &input, &self.groups, &mut out)?;
        let Some(pivot) = soft_pivot(&input, &faces) else {
            return Err(MeshFeatureError::UnresolvedGroup(self.groups[0].group).into());
        };
        let t = soft_move_transform(pivot, values);
        let r = falloff.radius();
        let shift = (t.transform_point3(pivot) - pivot).length();
        if r > 0.0 && shift > 0.5 * r {
            out.warnings.push(warning(format!(
                "the groups move {shift:.3} mm, more than half the falloff radius ({r:.3} mm); \
                 the surface around them may fold"
            )));
        }
        ctx.progress(0.0, "moving mesh faces");
        let mesh = with_job(ctx, |job| soft_transform(&input, &faces, &t, falloff, job))
            .map_err(MeshFeatureError::from)?;
        emit(
            ctx,
            self.body,
            self.output,
            same_or_new(&input, mesh),
            &mut out,
        );
        Ok(out)
    }
}

amg_doc::register_feature!(MeshSoftMoveFeature, "mesh.soft_move", version = 1);
