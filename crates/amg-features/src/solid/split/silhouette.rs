//! `solid.silhouette_split` (S04 SOL-22, R-S04-4): the faces of a body split along their
//! silhouette seen along a view direction (Fusion's Silhouette Split), optionally the body cut in
//! two along it.
//!
//! - The view direction is a plane's normal (origin or construction plane, planar face) or an
//!   axis, straight edge or sketch line.
//! - Faces: every face of the body, or only the picked ones. `BrepKernel::silhouette_split`
//!   imprints the curves where the face normal is perpendicular to the view (exact on spheres and
//!   cylinders, traced on other surfaces); a closed face's old seam does not add a third piece.
//!   The body stays one solid, named as a split face (note §5.2 "Split face": split faces are
//!   `name + Split { self, i, n }`, picked faces registered as selections).
//! - `split_body`: the body is cut in two along the silhouette. Silhouettes of spheres,
//!   cylinders, cones and other quadrics seen in parallel projection are plane curves; the
//!   silhouette's plane (fitted to samples of `BrepKernel::silhouette_curves`, within 1e-6 of the
//!   body size) becomes a square tool over the body and the body is split as by
//!   `solid.split_body` (piece 0, nearest the viewer, keeps the `BodyId`). A silhouette that is
//!   not planar is refused (`split_body` field) rather than guessed.

use amg_brep::{BrepKernel, FaceId, KernelError, SubKind};
use amg_core::{Dir3, Plane, Point3, Vec3};
use amg_doc::naming::OperandNaming;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyId, Dependency, EntityRef, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, SetPolicy, TopoRef, register_feature,
};
use serde::{Deserialize, Serialize};

use super::body::split_participant;
use super::{SplitTool, invalid};
use crate::construct::math::{axis_of, line_of};
use crate::construct::resolve::resolve_input;
use crate::construct::{OriginEntity, RefGeom, RefInput};
use crate::solid::common::{
    Participant, finish_naming, live_body, op_kernel, resolve_subs, solid_geom, with_job,
};
use crate::solid::error::{SolidError, kernel_failure, with_hint};
use crate::solid::extrude::sides::plane_face;

/// Points of a silhouette within this fraction of the body's size from their fitted plane make
/// it planar (`split_body`).
const PLANAR: f64 = 1e-6;

/// `solid.silhouette_split`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SilhouetteSplit {
    /// The body (`None` until picked; with face picks it is their body).
    #[serde(default)]
    pub body: Option<BodyId>,
    /// The faces to split; empty = every face of the body.
    #[serde(default)]
    pub faces: Vec<TopoRef>,
    /// The view direction: a plane (its normal) or an axis, straight edge or sketch line.
    pub view: RefInput,
    /// Also cut the body in two along the silhouette (a planar silhouette).
    #[serde(default)]
    pub split_body: bool,
}

impl SilhouetteSplit {
    /// Every face of `body` split along its silhouette seen along `view`.
    pub fn new(body: BodyId, view: RefInput) -> SilhouetteSplit {
        SilhouetteSplit {
            body: Some(body),
            faces: Vec::new(),
            view,
            split_body: false,
        }
    }
}

impl Default for SilhouetteSplit {
    /// No body yet, seen from the top (along the XY plane's normal).
    fn default() -> SilhouetteSplit {
        SilhouetteSplit {
            body: None,
            faces: Vec::new(),
            view: RefInput::Origin(OriginEntity::XYPlane),
            split_body: false,
        }
    }
}

/// The view direction of `r`: a plane's normal, or the direction of an axis or straight curve.
///
/// # Errors
/// Resolution errors; [`SolidError::Invalid`] (`view`) for a point, curve or curved face.
pub(crate) fn view_dir(ctx: &RecomputeCtx<'_>, r: &RefInput) -> Result<Dir3, FeatureError> {
    let g = resolve_input(ctx, r)?.geom;
    if let RefGeom::Plane(p) = &g {
        return Ok(p.normal);
    }
    line_of(&g, ctx.tolerance())
        .or_else(|_| axis_of(&g))
        .map(|l| l.dir)
        .map_err(|_| {
            ctx.highlight(r.entity().cloned());
            invalid(
                "view",
                format!(
                    "the view direction must be a plane or an axis, not a {}",
                    g.kind_name()
                ),
            )
        })
}

/// The best-fit plane of `pts` and the largest distance from it: the eigenvector of the
/// smallest eigenvalue of the scatter matrix (Jacobi), or, for collinear points, the plane
/// through their line normal to `view`'s component across it. `None` for fewer than two
/// distinct points.
pub(crate) fn fit_plane(pts: &[Point3], view: Dir3) -> Option<(Plane, f64)> {
    let n = pts.len();
    if n < 2 {
        return None;
    }
    #[allow(clippy::cast_precision_loss, reason = "sample counts")]
    let c = pts.iter().fold(Vec3::ZERO, |a, p| a + *p) / n as f64;
    let mut m = [[0.0f64; 3]; 3];
    for p in pts {
        let d = (*p - c).to_array();
        for (i, row) in m.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x += d[i] * d[j];
            }
        }
    }
    let (vals, vecs) = jacobi(m);
    let mut order = [0usize, 1, 2];
    order.sort_by(|a, b| vals[*a].total_cmp(&vals[*b]));
    let largest = vals[order[2]];
    if largest.is_nan() || largest <= 0.0 {
        return None;
    }
    let col = |k: usize| Vec3::new(vecs[0][k], vecs[1][k], vecs[2][k]);
    let normal = if vals[order[1]] <= 1e-18 * largest {
        // Collinear: the plane through the line whose normal is `view` without its component
        // along the line.
        let t = col(order[2]).normalize();
        let v = view.get();
        let across = v - t * v.dot(t);
        if across.length() < 1e-9 {
            return None;
        }
        across.normalize()
    } else {
        col(order[0]).normalize()
    };
    let normal = if normal.dot(view.get()) < 0.0 {
        -normal
    } else {
        normal
    };
    let dir = Dir3::new_unchecked(normal);
    let off = pts
        .iter()
        .map(|p| (*p - c).dot(normal).abs())
        .fold(0.0, f64::max);
    Some((Plane::from_normal(c, dir), off))
}

/// Eigenvalues and eigenvectors (columns) of a symmetric 3×3 matrix, cyclic Jacobi.
fn jacobi(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..64 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off <= 1e-30 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs() + 1e-300) {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let cs = 1.0 / (t * t + 1.0).sqrt();
            let sn = t * cs;
            for row in &mut a {
                let akp = row[p];
                let akq = row[q];
                row[p] = cs * akp - sn * akq;
                row[q] = sn * akp + cs * akq;
            }
            let (rp, rq) = (a[p], a[q]);
            for k in 0..3 {
                a[p][k] = cs * rp[k] - sn * rq[k];
                a[q][k] = sn * rp[k] + cs * rq[k];
            }
            for row in &mut v {
                let vkp = row[p];
                let vkq = row[q];
                row[p] = cs * vkp - sn * vkq;
                row[q] = sn * vkp + cs * vkq;
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

/// The body, the faces to split and their selection keys (none for "every face").
type Targets<'a> = (Participant<'a>, Vec<FaceId>, Vec<(amg_brep::SubShape, u32)>);

impl SilhouetteSplit {
    /// [`SolidError::NoSilhouette`], the view highlighted.
    fn no_silhouette(&self, ctx: &RecomputeCtx<'_>) -> FeatureError {
        ctx.highlight(self.view.entity().cloned());
        with_hint(&SolidError::NoSilhouette)
    }

    /// The body and the faces to split (with their selection keys; none for "every face").
    fn targets<'a>(
        &self,
        ctx: &RecomputeCtx<'a>,
        out: &mut FeatureOutput,
    ) -> Result<Targets<'a>, FeatureError> {
        let picks = if self.faces.is_empty() {
            Vec::new()
        } else {
            resolve_subs(ctx, &self.faces, SetPolicy::DropMissing)?
        };
        let body_ref = match (self.body, picks.first()) {
            (Some(b), _) => b,
            (None, Some((b, _))) => *b,
            (None, None) if self.faces.is_empty() => {
                return Err(invalid("body", "select the body to split"));
            }
            (None, None) => return Err(invalid("faces", "none of the faces exists any more")),
        };
        let Some(p) = live_body(ctx, body_ref, out)? else {
            ctx.highlight([EntityRef::Body(body_ref)]);
            return Err(invalid("body", "the body no longer exists"));
        };
        if self.faces.is_empty() {
            let all = p.shape.faces().collect();
            return Ok((p, all, Vec::new()));
        }
        let mut faces = Vec::new();
        let mut keyed = Vec::new();
        for (b, subs) in picks {
            if b != p.id {
                ctx.highlight(self.faces.iter().cloned().map(EntityRef::Topo));
                return Err(invalid("faces", "pick faces of the selected body"));
            }
            for (s, key) in subs {
                if s.kind != SubKind::Face {
                    return Err(invalid("faces", "pick faces, not edges or vertices"));
                }
                faces.push(FaceId(s.index));
                keyed.push((s, key));
            }
        }
        if faces.is_empty() {
            return Err(invalid("faces", "none of the faces exists any more"));
        }
        Ok((p, faces, keyed))
    }
}

impl Feature for SilhouetteSplit {
    fn inputs(&self) -> Vec<Dependency> {
        self.body
            .map(Dependency::Body)
            .into_iter()
            .chain(
                self.faces
                    .iter()
                    .cloned()
                    .map(|t| Dependency::Entity(EntityRef::Topo(t))),
            )
            .chain(crate::solid::pattern::ref_dependency(&self.view))
            .collect()
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        crate::solid::fillet::lineage_optional(dep)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let dir = view_dir(ctx, &self.view)?;
        let (p, faces, keyed) = self.targets(ctx, &mut out)?;
        let k = op_kernel(ctx);
        ctx.check_cancelled()?;
        if self.split_body {
            return self.split_whole_body(ctx, k, &p, &faces, dir, out);
        }
        let r = with_job(ctx, |job| k.silhouette_split(p.shape, &faces, dir, job)).map_err(
            |e| match e {
                KernelError::InvalidInput { what: "faces", .. } => self.no_silhouette(ctx),
                e => kernel_failure(ctx, Some(p.id), e, &mut out),
            },
        )?;
        let mut b = ctx.naming_builder();
        b.from_history(&[(0, OperandNaming::Named(p.naming))], &r.history);
        for (s, key) in keyed {
            b.selection(0, s, key);
        }
        let naming = finish_naming(b, k, &r.shape, &mut out)?;
        out.bodies.push(BodyChange {
            id: p.id,
            change: BodyChangeKind::Modified {
                geom: solid_geom(r.shape),
                naming: Some(naming),
            },
        });
        Ok(out)
    }
}

impl SilhouetteSplit {
    /// The `split_body` path: the body split by the silhouette's plane (module docs).
    fn split_whole_body(
        &self,
        ctx: &RecomputeCtx<'_>,
        k: &dyn BrepKernel,
        p: &Participant<'_>,
        faces: &[FaceId],
        dir: Dir3,
        mut out: FeatureOutput,
    ) -> Result<FeatureOutput, FeatureError> {
        let curves = k
            .silhouette_curves(p.shape, faces, dir)
            .map_err(|e| kernel_failure(ctx, Some(p.id), e, &mut out))?;
        let mut pts = Vec::new();
        for c in &curves {
            for i in 0..=32 {
                let t = c.t0 + (c.t1 - c.t0) * f64::from(i) / 32.0;
                if let Some(q) = c.curve.point_at(t) {
                    pts.push(q);
                }
            }
        }
        let Some((plane, off)) = fit_plane(&pts, dir) else {
            return Err(self.no_silhouette(ctx));
        };
        let size = p.shape.bbox().diagonal().max(1.0);
        if off > PLANAR * size {
            return Err(invalid(
                "split_body",
                format!(
                    "the silhouette is not planar ({off:.3e} mm off its best plane), so the body \
                     can't be cut along it; turn off Split body to split the faces only"
                ),
            ));
        }
        let w = p.shape.bbox().expanded(1.0);
        let tool = SplitTool {
            shape: plane_face(k, &plane, &w, ctx.tolerance().linear)?,
            plane: Some(plane),
            naming: None,
            source: None,
        };
        ctx.check_cancelled()?;
        split_participant(ctx, k, p, &tool, |c| self.no_silhouette(c), &mut out)?;
        Ok(out)
    }
}

register_feature!(SilhouetteSplit, "solid.silhouette_split", version = 1);

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::FeatureId;

    fn body(origin: u64) -> BodyId {
        BodyId {
            origin: FeatureId(origin),
            slot: 0,
        }
    }

    #[test]
    fn inputs_list_the_body_faces_and_a_picked_view() {
        let s = SilhouetteSplit::new(body(1), RefInput::Origin(OriginEntity::ZAxis));
        assert_eq!(s.inputs(), vec![Dependency::Body(body(1))]);
        let edge = EntityRef::Body(body(2));
        let s = SilhouetteSplit {
            view: RefInput::Ref(edge.clone()),
            ..SilhouetteSplit::new(body(1), RefInput::Origin(OriginEntity::ZAxis))
        };
        assert_eq!(
            s.inputs(),
            vec![Dependency::Body(body(1)), Dependency::Entity(edge)]
        );
    }

    #[test]
    fn json_defaults_faces_and_split_body() {
        let s: SilhouetteSplit =
            serde_json::from_str(r#"{"body":{"origin":1,"slot":0},"view":{"Origin":"XYPlane"}}"#)
                .unwrap();
        assert_eq!(
            s,
            SilhouetteSplit::new(body(1), RefInput::Origin(OriginEntity::XYPlane))
        );
        let back: SilhouetteSplit =
            serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        assert_eq!(back, s);
    }

    #[test]
    fn planes_are_fitted_to_circles_and_parallel_lines() {
        let view = Dir3::Z;
        let circle: Vec<Point3> = (0..40)
            .map(|i| {
                let a = f64::from(i) * 0.157;
                Point3::new(10.0 * a.cos(), 10.0 * a.sin(), 3.0)
            })
            .collect();
        let (p, off) = fit_plane(&circle, view).unwrap();
        assert!(off < 1e-12);
        assert!((p.normal.get() - Vec3::Z).length() < 1e-12);
        assert!((p.origin.z - 3.0).abs() < 1e-12);
        // Two rulings of a cylinder seen along +Y: the plane y = 0, normal +Y (towards the view).
        let lines: Vec<Point3> = [-10.0, 10.0]
            .iter()
            .flat_map(|x| (0..5).map(move |z| Point3::new(*x, 0.0, f64::from(z) * 5.0)))
            .collect();
        let (p, off) = fit_plane(&lines, Dir3::Y).unwrap();
        assert!(off < 1e-12);
        assert!((p.normal.get() - Vec3::Y).length() < 1e-12);
        // One line: the plane through it facing the view.
        let line: Vec<Point3> = (0..5)
            .map(|z| Point3::new(10.0, 0.0, f64::from(z)))
            .collect();
        let (p, _) = fit_plane(&line, Dir3::new_unchecked(Vec3::new(0.6, 0.0, 0.8))).unwrap();
        assert!((p.normal.get() - Vec3::X).length() < 1e-12);
        // A saddle-shaped curve is not planar.
        let saddle: Vec<Point3> = (0..40)
            .map(|i| {
                let a = f64::from(i) * 0.157;
                Point3::new(10.0 * a.cos(), 10.0 * a.sin(), (2.0 * a).cos())
            })
            .collect();
        let (_, off) = fit_plane(&saddle, view).unwrap();
        assert!(off > 0.5);
        assert!(fit_plane(&[Point3::ZERO], view).is_none());
    }
}
