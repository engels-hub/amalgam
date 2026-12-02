//! `solid.coil` (S04 SOL-19, Fusion's Coil): a section swept along a helix or a flat spiral
//! placed on a [`PrimitiveFrame`], applied with an [`OpTarget`].
//!
//! - **Size.** Revolutions and height, revolutions and pitch, height and pitch (a helix along
//!   the frame normal), or a flat spiral (revolutions and the radial pitch per revolution, in
//!   the frame plane). The diameter is the coil's at its start.
//! - **Taper.** `angle` turns the helix onto a cone: the radius grows by `tan(angle)` per mm of
//!   height (negative angles narrow it), as `amg_brep::HelixSpec`. A spiral ignores it.
//! - **Rotation.** Right-handed (counter-clockwise about the normal, seen from above) unless
//!   `left_handed`.
//! - **Section** ([`CoilSection`]): circle, square or triangle of `section_size`, in the plane
//!   normal to the path at its start, its "out" axis pointing away from the coil axis.
//!   [`SectionPosition`] puts the section inside the diameter (its outer side on it), centred on
//!   it, or outside it (its inner side on it).
//! - **Kernel.** One `pipe` of the section along the spine in `PipeMode::Binormal(normal)`: the
//!   trihedron of a helix with a constant binormal is a screw motion, so the section stays
//!   normal to the helix (BREP-11). The spiral's spine is a cubic B-spline interpolating the
//!   Archimedean spiral (64 points per turn, exact end tangents), swept in corrected Frenet
//!   mode (planar, so the same frame; OCCT's binormal law along a B-spline came out 1e-4 low in
//!   volume). Swept at 1e-6 mm (`amg_brep::thread::THREAD_SWEEP_TOL`).
//! - **Self-intersection.** Turns that would overlap or touch (the section and its copy one
//!   turn on, both in the section plane), and sections that reach the coil axis, fail with
//!   [`SolidError::CoilSelfIntersects`] before any kernel call, so no invalid body is made.
//! - **Naming** (naming note §5.2: the sweep rules with a generated path, `from: None`):
//!   `Lateral#(4·k + i)` from section edge `i` (see [`section`]) on turn `k` (the helix has one
//!   edge per whole turn, counted from the start; a spiral is one edge, `k = 0`), `StartCap#0`
//!   and `EndCap#0`. A size edit keeps every name while the number of turns is unchanged; more
//!   or fewer turns add or drop the last turns' names.

pub(crate) mod dialog;
pub mod section;

use std::f64::consts::TAU;

use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg, Tag};
use amg_brep::{BrepKernel, HelixSpec, OpResult, OpRole, PipeMode, PipeOpts, Shape, SubKind};
use amg_core::{Plane, Point3, Vec3};
use amg_doc::naming::Role;
use amg_doc::{
    BodyNaming, Dependency, Dim, Expr, ExprSrc, Feature, FeatureError, FeatureOutput, RecomputeCtx,
    register_feature,
};
use amg_nurbs::fit::{EndDerivs, InterpOpts, interpolate};
use serde::{Deserialize, Serialize};

pub use section::{CoilSection, SectionPosition};

use super::common::{OpTarget, SolidTool, ToolBody, apply_body_op, op_kernel, with_job};
use super::error::{SolidError, kerr};
use super::primitive::PrimitiveFrame;
use super::sweep::{FaceName, generated_faces, named, sweep_error, tagged, wire_tags};
use section::SectionFrame;

/// Most revolutions of a helix.
pub const MAX_REVOLUTIONS: f64 = 1000.0;
/// Most revolutions of a flat spiral (its spine has 64 poles per turn).
pub const MAX_SPIRAL_REVOLUTIONS: f64 = 200.0;
/// Interpolation points per turn of a spiral spine.
const SPIRAL_POINTS_PER_TURN: f64 = 64.0;
/// Largest taper angle, rad (89°).
const MAX_TAPER: f64 = 1.553_343_034_274_953_6;

/// How a coil's size is given.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CoilSize {
    /// Revolutions and total height (pitch = height / revolutions).
    RevolutionsHeight {
        /// Number of turns (may be fractional).
        revolutions: Expr,
        /// Height along the frame normal, mm.
        height: Expr,
    },
    /// Revolutions and pitch (height = revolutions × pitch).
    RevolutionsPitch {
        /// Number of turns.
        revolutions: Expr,
        /// Rise per turn, mm.
        pitch: Expr,
    },
    /// Height and pitch (revolutions = height / pitch).
    HeightPitch {
        /// Height along the frame normal, mm.
        height: Expr,
        /// Rise per turn, mm.
        pitch: Expr,
    },
    /// A flat spiral in the frame plane.
    Spiral {
        /// Number of turns.
        revolutions: Expr,
        /// Growth of the radius per turn, mm.
        pitch: Expr,
    },
}

impl CoilSize {
    /// The two expressions in field order.
    fn exprs(&self) -> [&Expr; 2] {
        match self {
            CoilSize::RevolutionsHeight {
                revolutions: a,
                height: b,
            }
            | CoilSize::RevolutionsPitch {
                revolutions: a,
                pitch: b,
            }
            | CoilSize::HeightPitch {
                height: a,
                pitch: b,
            }
            | CoilSize::Spiral {
                revolutions: a,
                pitch: b,
            } => [a, b],
        }
    }

    fn exprs_mut(&mut self) -> [(&mut Expr, Dim); 2] {
        match self {
            CoilSize::RevolutionsHeight {
                revolutions: a,
                height: b,
            }
            | CoilSize::RevolutionsPitch {
                revolutions: a,
                pitch: b,
            }
            | CoilSize::Spiral {
                revolutions: a,
                pitch: b,
            } => [(a, Dim::NONE), (b, Dim::LENGTH)],
            CoilSize::HeightPitch {
                height: a,
                pitch: b,
            } => [(a, Dim::LENGTH), (b, Dim::LENGTH)],
        }
    }
}

/// `solid.coil`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Coil {
    /// Placement: the coil axis is the frame normal through the frame origin; the helix starts
    /// on the frame's x axis.
    pub frame: PrimitiveFrame,
    /// Coil diameter at the start, mm.
    pub diameter: Expr,
    /// Size mode and its values.
    pub size: CoilSize,
    /// Taper angle, rad (positive widens the coil towards its top).
    pub angle: Expr,
    /// Clockwise (seen from above) instead of counter-clockwise.
    #[serde(default)]
    pub left_handed: bool,
    /// Section shape.
    #[serde(default)]
    pub section: CoilSection,
    /// Section size (circle diameter, square or triangle side), mm.
    pub section_size: Expr,
    /// Section position relative to the diameter.
    #[serde(default)]
    pub position: SectionPosition,
    /// Body operation.
    #[serde(default)]
    pub target: OpTarget,
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

pub(crate) fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// A length larger than the linear tolerance.
pub(crate) fn positive(
    ctx: &RecomputeCtx<'_>,
    field: &'static str,
    e: &Expr,
) -> Result<f64, FeatureError> {
    let v = ctx.eval_length(e)?;
    if !v.is_finite() {
        return Err(invalid(field, "must be a finite number"));
    }
    if v <= ctx.tolerance().linear {
        return Err(invalid(field, "must be greater than zero"));
    }
    Ok(v)
}

/// The self-intersection failure, with its hint.
fn self_intersects() -> FeatureError {
    let e = SolidError::CoilSelfIntersects;
    match amg_core::Diagnostic::hint(&e) {
        Some(h) => FeatureError::Kernel(format!("{e}. {h}")),
        None => e.into(),
    }
}

/// A coil with its values evaluated.
#[derive(Clone, Debug)]
pub(crate) struct CoilGeom {
    pub(crate) frame: Plane,
    pub(crate) revolutions: f64,
    /// Rise (helix) or radial growth (spiral) per turn, mm.
    pub(crate) pitch: f64,
    /// Height, mm (0 for a spiral).
    pub(crate) height: f64,
    pub(crate) taper: f64,
    pub(crate) left_handed: bool,
    pub(crate) spiral: bool,
    pub(crate) section: CoilSection,
    pub(crate) size: f64,
    /// Distance of the section's centre from the axis at the start, mm.
    pub(crate) radius: f64,
}

impl CoilGeom {
    fn hand(&self) -> f64 {
        if self.left_handed { -1.0 } else { 1.0 }
    }

    /// The section frame at the start of the spine.
    pub(crate) fn start_frame(&self) -> Option<SectionFrame> {
        let (x, y, n) = (
            self.frame.x.get(),
            self.frame.y.get(),
            self.frame.normal.get(),
        );
        let c = self.pitch / TAU;
        let tangent = if self.spiral {
            x * c + y * (self.hand() * self.radius)
        } else {
            x * (c * self.taper.tan()) + y * (self.hand() * self.radius) + n * c
        };
        SectionFrame::new(self.frame.origin + x * self.radius, tangent, x)
    }

    /// Whether neighbouring turns overlap or touch: the section against its copy one turn on,
    /// both in the start section plane (box test for polygons, centre distance for circles).
    fn turns_meet(&self, f: &SectionFrame, tol: f64) -> bool {
        let (x, n) = (self.frame.x.get(), self.frame.normal.get());
        let shift = if self.spiral {
            x * self.pitch
        } else {
            n * self.pitch + x * (self.pitch * self.taper.tan())
        };
        let s = shift - f.normal * shift.dot(f.normal);
        let (da, db) = (s.dot(f.out).abs(), s.dot(f.up).abs());
        match self.section {
            CoilSection::Circular => da.hypot(db) <= self.size + tol,
            sec => {
                da <= sec.radial_extent(self.size) + tol && db <= sec.axial_extent(self.size) + tol
            }
        }
    }

    /// The spine: a helix, or the spiral as one B-spline edge.
    fn spine(&self, k: &dyn BrepKernel, ctx: &RecomputeCtx<'_>) -> Result<OpResult, FeatureError> {
        if !self.spiral {
            return k
                .helix(&HelixSpec {
                    axis: self.frame,
                    radius: self.radius,
                    pitch: self.pitch,
                    height: self.height,
                    taper: self.taper,
                    left_handed: self.left_handed,
                })
                .map_err(sweep_error);
        }
        let seg = self.spiral_seg()?;
        k.make_wire(&[seg], ctx.tolerance()).map_err(sweep_error)
    }

    /// The Archimedean spiral `r = radius + pitch·θ/2π` as an interpolating cubic B-spline
    /// with exact end tangents.
    pub(crate) fn spiral_seg(&self) -> Result<CurveSeg, FeatureError> {
        let theta = TAU * self.revolutions;
        let c = self.pitch / TAU;
        let (x, y) = (self.frame.x.get(), self.frame.y.get() * self.hand());
        let at = |t: f64| -> (Point3, Vec3) {
            let r = self.radius + c * t;
            let (sin, cos) = t.sin_cos();
            let radial = x * cos + y * sin;
            (
                self.frame.origin + radial * r,
                radial * c + (y * cos - x * sin) * r,
            )
        };
        // At most MAX_SPIRAL_REVOLUTIONS × 64 points.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = (SPIRAL_POINTS_PER_TURN * self.revolutions).ceil().max(8.0) as usize;
        let params: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
        let pts: Vec<Point3> = params.iter().map(|u| at(u * theta).0).collect();
        let opts = InterpOpts {
            degree: 3,
            params: Some(params),
            ends: EndDerivs {
                start: Some(at(0.0).1 * theta),
                end: Some(at(theta).1 * theta),
                ..EndDerivs::default()
            },
            ..InterpOpts::default()
        };
        let curve = interpolate(&pts, &opts)
            .map_err(|e| FeatureError::Kernel(format!("the spiral can't be built: {e}")))?;
        let (t0, t1) = curve.domain();
        Ok(CurveSeg {
            curve: Curve3::BSpline(BSplineCurveData::from(&curve)),
            t0,
            t1,
            tag: Tag(0),
        })
    }
}

impl Coil {
    /// A right-handed, untapered coil with a circular section centred on the diameter.
    pub fn new(
        frame: PrimitiveFrame,
        diameter: &str,
        size: CoilSize,
        section_size: &str,
        target: OpTarget,
    ) -> Coil {
        Coil {
            frame,
            diameter: inline(diameter),
            size,
            angle: inline("0 deg"),
            left_handed: false,
            section: CoilSection::Circular,
            section_size: inline(section_size),
            position: SectionPosition::OnCenter,
            target,
        }
    }

    /// The evaluated coil.
    ///
    /// # Errors
    /// Expression errors and invalid values (naming the field); `CoilSelfIntersects` when the
    /// section reaches the axis or neighbouring turns meet.
    pub(crate) fn geom(&self, ctx: &RecomputeCtx<'_>) -> Result<CoilGeom, FeatureError> {
        let frame = self.frame.resolve(ctx)?;
        let diameter = positive(ctx, "diameter", &self.diameter)?;
        let size = positive(ctx, "section_size", &self.section_size)?;
        let spiral = matches!(self.size, CoilSize::Spiral { .. });
        let max = if spiral {
            MAX_SPIRAL_REVOLUTIONS
        } else {
            MAX_REVOLUTIONS
        };
        let revolutions = |n: f64| -> Result<f64, FeatureError> {
            if !(n.is_finite() && n > 1e-6) {
                return Err(invalid("revolutions", "must be greater than zero"));
            }
            if n > max {
                return Err(invalid(
                    "revolutions",
                    format!("a coil has at most {max} revolutions, not {n}"),
                ));
            }
            Ok(n)
        };
        let (revolutions, pitch, height) = match &self.size {
            CoilSize::RevolutionsHeight {
                revolutions: n,
                height,
            } => {
                let n = revolutions(ctx.eval_scalar(n)?)?;
                let h = positive(ctx, "height", height)?;
                (n, h / n, h)
            }
            CoilSize::RevolutionsPitch {
                revolutions: n,
                pitch,
            } => {
                let n = revolutions(ctx.eval_scalar(n)?)?;
                let p = positive(ctx, "pitch", pitch)?;
                (n, p, n * p)
            }
            CoilSize::HeightPitch { height, pitch } => {
                let h = positive(ctx, "height", height)?;
                let p = positive(ctx, "pitch", pitch)?;
                (revolutions(h / p)?, p, h)
            }
            CoilSize::Spiral {
                revolutions: n,
                pitch,
            } => {
                let n = revolutions(ctx.eval_scalar(n)?)?;
                (n, positive(ctx, "pitch", pitch)?, 0.0)
            }
        };
        let taper = if spiral {
            0.0
        } else {
            let a = ctx.eval_angle(&self.angle)?;
            if !(a.is_finite() && a.abs() < MAX_TAPER) {
                return Err(invalid(
                    "angle",
                    "the taper angle must be between −89° and 89°",
                ));
            }
            a
        };
        let e = self.section.radial_extent(size);
        let shift = match self.position {
            SectionPosition::Inside => -e / 2.0,
            SectionPosition::OnCenter => 0.0,
            SectionPosition::Outside => e / 2.0,
        };
        let g = CoilGeom {
            frame,
            revolutions,
            pitch,
            height,
            taper,
            left_handed: self.left_handed,
            spiral,
            section: self.section,
            size,
            radius: diameter / 2.0 + shift,
        };
        let tol = ctx.tolerance().linear;
        // The section must stay clear of the axis, at both ends of a tapered coil.
        let inner = g.radius - e / 2.0;
        let end_inner = inner + height * taper.tan();
        if inner.min(end_inner) <= tol {
            return Err(self_intersects());
        }
        let f = g
            .start_frame()
            .ok_or_else(|| invalid("diameter", "the coil has no direction"))?;
        if g.turns_meet(&f, tol) {
            return Err(self_intersects());
        }
        Ok(g)
    }
}

/// Section edges per turn in the lateral role index (`4·turn + side`).
const SIDES: u32 = 4;

/// The turn of every spine edge (`(edge index, turn)`): the helix has one edge per whole turn,
/// ranked by height along the axis; the spiral is one edge.
fn turn_of_edges(
    k: &dyn BrepKernel,
    spine: &Shape,
    g: &CoilGeom,
) -> Result<Vec<(u32, u32)>, FeatureError> {
    let n = g.frame.normal.get();
    let mut at: Vec<(f64, u32)> = Vec::new();
    for e in 0..spine.count(SubKind::Edge) {
        let sub = amg_brep::SubShape {
            kind: SubKind::Edge,
            index: e,
        };
        let c = k.sub_geom(spine, sub).map_err(kerr)?.centroid;
        at.push(((c - g.frame.origin).dot(n), e));
    }
    at.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok((0..).zip(at).map(|(t, (_, e))| (e, t)).collect())
}

/// The swept coil solid and its names.
fn coil_solid(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    g: &CoilGeom,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let f = g
        .start_frame()
        .ok_or_else(|| invalid("diameter", "the coil has no direction"))?;
    let segs = g
        .section
        .segs(g.size, &f)
        .map_err(|m| invalid("section_size", m))?;
    let profile = k.make_wire(&segs, ctx.tolerance()).map_err(kerr)?;
    let profile_tags = wire_tags(&profile);
    ctx.check_cancelled()?;
    let spine = g.spine(k, ctx)?;
    let opts = PipeOpts {
        mode: if g.spiral {
            PipeMode::CorrectedFrenet
        } else {
            PipeMode::Binormal(g.frame.normal)
        },
        tol: Some(amg_brep::thread::THREAD_SWEEP_TOL),
        ..PipeOpts::default()
    };
    let r = with_job(ctx, |job| {
        k.pipe(&[profile.shape.clone(), spine.shape.clone()], 1, &opts, job)
    })
    .map_err(sweep_error)?;
    if r.shape.count(SubKind::Face) == 0 {
        return Err(self_intersects());
    }
    let turns = turn_of_edges(k, &spine.shape, g)?;
    let mut turn_of_face: Vec<(u32, u32)> = Vec::new();
    for (edge, face) in generated_faces(&r, 1) {
        if let Some(&(_, t)) = turns.iter().find(|(e, _)| *e == edge) {
            turn_of_face.push((face, t));
        }
    }
    let mut names: Vec<FaceName> = Vec::new();
    for (edge, face) in generated_faces(&r, 0) {
        let side = tagged(&profile_tags, edge)
            .and_then(|t| u32::try_from(t).ok())
            .unwrap_or(0);
        let turn = turn_of_face
            .iter()
            .find(|(f, _)| *f == face)
            .map_or(0, |(_, t)| *t);
        names.push((face, Role::new("Lateral", turn * SIDES + side), None));
    }
    for (sub, role) in &r.history.roles {
        let name = match role {
            OpRole::StartCap => "StartCap",
            OpRole::EndCap => "EndCap",
            _ => continue,
        };
        if sub.kind == SubKind::Face {
            names.push((sub.index, Role::new(name, 0), None));
        }
    }
    let naming = named(ctx, k, &r.shape, names, out)?;
    Ok((r.shape, naming))
}

impl SolidTool for Coil {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let g = self.geom(ctx)?;
        let k = op_kernel(ctx);
        // Naming warnings of the tool are not feature warnings (as in the sweep).
        let mut scratch = FeatureOutput::default();
        let (shape, naming) = coil_solid(ctx, k, &g, &mut scratch)?;
        Ok(ToolBody {
            shape,
            naming,
            target: self.target.clone(),
        })
    }
}

impl Feature for Coil {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        d.extend(super::pattern::ref_dependency(&self.frame.plane));
        d.extend(self.target.inputs());
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        // The fields of `exprs_mut`, in the same order.
        let mut v: Vec<&Expr> = self.frame.exprs().to_vec();
        v.push(&self.diameter);
        v.extend(self.size.exprs());
        v.push(&self.angle);
        v.push(&self.section_size);
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut v: Vec<(&mut Expr, Dim)> = self.frame.exprs_mut().into();
        v.push((&mut self.diameter, Dim::LENGTH));
        v.extend(self.size.exprs_mut());
        v.push((&mut self.angle, Dim::ANGLE));
        v.push((&mut self.section_size, Dim::LENGTH));
        v
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tool = self.tool(ctx)?;
        let mut out = FeatureOutput::default();
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}

register_feature!(Coil, "solid.coil", version = 1);
crate::register_tool!(Coil, "solid.coil");

#[cfg(test)]
mod tests {
    use super::*;

    fn geom(section: CoilSection, size: f64, pitch: f64, spiral: bool) -> CoilGeom {
        CoilGeom {
            frame: Plane::XY,
            revolutions: 5.0,
            pitch,
            height: if spiral { 0.0 } else { 5.0 * pitch },
            taper: 0.0,
            left_handed: false,
            spiral,
            section,
            size,
            radius: 10.0,
        }
    }

    #[test]
    fn the_section_is_normal_to_the_helix_and_points_away_from_the_axis() {
        for left in [false, true] {
            let mut g = geom(CoilSection::Square, 2.0, 4.0, false);
            g.left_handed = left;
            let f = g.start_frame().unwrap();
            // The helix tangent at the start (counter-clockwise about +Z unless left-handed).
            let hand = if left { -1.0 } else { 1.0 };
            let t = Vec3::new(0.0, hand * 10.0, 4.0 / TAU).normalize();
            assert!((f.normal - t).length() < 1e-12);
            assert!((f.out - Vec3::X).length() < 1e-12);
            assert!((f.centre - Point3::new(10.0, 0.0, 0.0)).length() < 1e-12);
        }
    }

    #[test]
    fn turns_meet_when_the_pitch_is_below_the_section() {
        let tol = 1e-7;
        for sec in [
            CoilSection::Circular,
            CoilSection::Square,
            CoilSection::TriangleExternal,
            CoilSection::TriangleInternal,
        ] {
            let ok = geom(sec, 2.0, 4.0, false);
            assert!(!ok.turns_meet(&ok.start_frame().unwrap(), tol), "{sec:?}");
            let bad = geom(sec, 2.0, 1.5, false);
            assert!(bad.turns_meet(&bad.start_frame().unwrap(), tol), "{sec:?}");
            // Exactly touching turns are refused too: one turn on, the copy sits p·cos β away.
            let touch = geom(sec, 2.0, 2.0, false);
            let f = touch.start_frame().unwrap();
            let gap = 2.0 * f.up.dot(Vec3::Z).abs();
            let g = geom(sec, gap, 2.0, false);
            assert!(g.turns_meet(&g.start_frame().unwrap(), tol), "{sec:?}");
            let spiral = geom(sec, 2.0, 1.5, true);
            assert!(
                spiral.turns_meet(&spiral.start_frame().unwrap(), tol),
                "{sec:?}"
            );
        }
    }

    #[test]
    fn the_spiral_spine_follows_the_archimedean_spiral() {
        let g = geom(CoilSection::Circular, 1.0, 3.0, true);
        let seg = g.spiral_seg().unwrap();
        let Curve3::BSpline(b) = &seg.curve else {
            panic!("a B-spline")
        };
        let n = amg_nurbs::NurbsCurve3::try_from(b).unwrap();
        let mut worst: f64 = 0.0;
        for i in 0..=2000 {
            let u = seg.t0 + (seg.t1 - seg.t0) * f64::from(i) / 2000.0;
            let p = n.eval(u);
            let r = p.truncate().length();
            let mut theta = p.y.atan2(p.x);
            if theta < 0.0 {
                theta += TAU;
            }
            // r = 10 + 3θ/2π for one of the turns through this direction.
            let k = ((r - 10.0 - 3.0 * theta / TAU) / 3.0).round();
            let want = 10.0 + 3.0 * (theta / TAU + k);
            worst = worst.max((r - want).abs());
            assert!(p.z.abs() < 1e-12);
        }
        assert!(worst < 1e-5, "{worst}");
        // Its length matches the spiral's (Simpson on both).
        let c = 3.0 / TAU;
        let (n_int, theta) = (20000, 5.0 * TAU);
        let simpson = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| {
            let h = (b - a) / f64::from(n_int);
            let mut s = f(a) + f(b);
            for i in 1..n_int {
                s += if i % 2 == 1 { 4.0 } else { 2.0 } * f(a + h * f64::from(i));
            }
            s * h / 3.0
        };
        let exact = simpson(&|t| (10.0 + c * t).hypot(c), 0.0, theta);
        let spline = simpson(&|u| n.derivs(u, 1)[1].length(), seg.t0, seg.t1);
        println!("spiral length {exact}, spline {spline}");
        assert!((spline / exact - 1.0).abs() < 1e-6, "{spline} vs {exact}");
    }
}
