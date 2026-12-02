//! `solid.pipe` (S04 SOL-19, Fusion's Pipe): a circle, square or triangle swept along a path of
//! sketch curves or body edges, solid or hollow, over a fraction of the path.
//!
//! - **Path.** As the sweep's ([`crate::solid::sweep`]): sketch curves and edges in any pick
//!   order forming one chain or loop, grown by chain selection. It starts at the free end next
//!   to the start of the first picked curve.
//! - **Section** ([`CoilSection`]): centred on the path's start, in the plane normal to it. Its
//!   "up" axis is the normal of the path's plane (for a straight path, the world axis most
//!   normal to it), so a square stands upright on a planar path. Triangles point along the
//!   section's "out" axis (`up × tangent`); the internal triangle the other way.
//! - **Hollow.** The same shape offset inwards by the wall thickness (see
//!   [`CoilSection::inset`]) is swept too and cut from the outer sweep.
//! - **Distance.** The first `distance` (0, 1] of the path's arc length.
//! - **Kernel.** `make_wire` + `pipe` (corrected Frenet, round corners where the path is not
//!   tangent-continuous); the bore by `boolean(Cut)`. The solid is checked for self-intersection
//!   (tessellated, as the sweep; not in preview).
//! - **Naming** (naming note §5.2, sweep rules with a generated section, `from: None`): outer
//!   walls `Lateral#(4·k + i)`, bore walls `Inner#(4·k + i)`, with `i` the section edge
//!   ([`crate::solid::coil::section`]) and `k` the path curve's place in the path's sketch-id
//!   order (as the sweep's lateral index); `StartCap#0` / `EndCap#0`. Round-corner faces use
//!   the role-only rule.

pub(crate) mod dialog;

use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, OpRole, PipeMode, PipeOpts, Shape, SubKind, Transition,
};
use amg_core::{Dir3, Plane, Tolerance, Vec3};
use amg_doc::naming::Role;
use amg_doc::{
    BodyNaming, ComputeMode, Dependency, Dim, EntityRef, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::coil::section::SectionFrame;
use super::coil::{CoilSection, positive};
use super::common::{OpTarget, SolidTool, ToolBody, apply_body_op, op_kernel, with_job};
use super::error::kerr;
use super::sweep::path::{Anchor, Chain, Seg, invalid, resolve_curves};
use super::sweep::{
    FaceName, check_self_intersection, combined, generated_faces, named, ranks, self_intersects,
    sweep_error, tagged, wire_tags,
};

/// Section edges per path curve in the lateral role index (`4·k + i`).
const SIDES: u32 = 4;
/// Samples along the path when looking for its plane.
const PLANE_SAMPLES: u32 = 32;

/// `solid.pipe`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pipe {
    /// Sketch curves or body edges (empty until picked: compute then fails).
    pub path: Vec<EntityRef>,
    /// Chain selection: grow the path over connected sketch curves or tangent edges.
    #[serde(default)]
    pub chain: bool,
    /// Section shape.
    #[serde(default)]
    pub section: CoilSection,
    /// Section size (circle diameter, square or triangle side), mm.
    pub size: Expr,
    /// `Some(wall thickness)` for a hollow pipe, mm.
    #[serde(default)]
    pub hollow: Option<Expr>,
    /// Fraction of the path, in (0, 1].
    pub distance: Expr,
    /// Body operation.
    #[serde(default)]
    pub target: OpTarget,
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

impl Pipe {
    /// A solid pipe of `section` and `size` (an expression) along the whole `path` (chain
    /// selection on).
    pub fn along(path: Vec<EntityRef>, section: CoilSection, size: &str, target: OpTarget) -> Pipe {
        Pipe {
            path,
            chain: true,
            section,
            size: inline(size),
            hollow: None,
            distance: inline("1"),
            target,
        }
    }

    /// The path in travel order (cut to `distance`) and its curves' naming indices.
    fn resolve_path(&self, ctx: &RecomputeCtx<'_>) -> Result<(Chain, Vec<u32>), FeatureError> {
        let distance = ctx.eval_scalar(&self.distance)?;
        if !(distance.is_finite() && distance > 0.0 && distance <= 1.0) {
            return Err(invalid(
                "distance",
                format!("the distance is a fraction of the path in (0, 1], not {distance}"),
            ));
        }
        if self.path.is_empty() {
            return Err(invalid("path", "select a path"));
        }
        let picks = resolve_curves(ctx, &self.path, self.chain, "path")?;
        let first = picks
            .first()
            .ok_or_else(|| invalid("path", "select a path"))?;
        let start = first.seg.start();
        let tangent = Dir3::new(first.seg.tangent(0.0), &Tolerance::DEFAULT)
            .ok_or_else(|| invalid("path", "a curve has no direction"))?;
        let plane = Plane::from_normal_x(
            start,
            tangent,
            tangent.get().any_orthonormal_vector(),
            &Tolerance::DEFAULT,
        )
        .map_err(|e| invalid("path", e.to_string()))?;
        let anchor = Anchor {
            plane,
            centre: start,
        };
        let segs: Vec<Seg> = picks.iter().map(|p| p.seg.clone()).collect();
        let whole = Chain::order(&segs, &anchor, "path")
            .inspect_err(|_| ctx.highlight(self.path.iter().cloned()))?;
        let all = ranks(&picks, &whole);
        let path = if distance < 1.0 {
            whole.head(distance * whole.length(), "path")?
        } else {
            whole
        };
        let ranks = all[..path.segs.len()].to_vec();
        Ok((path, ranks))
    }
}

/// The section frame at the start of `path`: up = the normal of the path's plane.
fn start_frame(path: &Chain) -> Result<SectionFrame, FeatureError> {
    let first = path
        .segs
        .first()
        .ok_or_else(|| invalid("path", "select a path"))?;
    let (p0, t0) = (first.start(), first.tangent(0.0));
    let length = path.length();
    let mut best = Vec3::ZERO;
    for i in 1..=PLANE_SAMPLES {
        let n = t0.cross(path.point(length * f64::from(i) / f64::from(PLANE_SAMPLES)) - p0);
        if n.length() > best.length() {
            best = n;
        }
    }
    let up = if best.length() > 1e-9 * length.max(1.0) {
        best.normalize()
    } else {
        // A straight path: the world axis most normal to it.
        let axes = [Vec3::Z, Vec3::Y, Vec3::X];
        let axis = axes
            .iter()
            .copied()
            .min_by(|a, b| a.dot(t0).abs().total_cmp(&b.dot(t0).abs()))
            .unwrap_or(Vec3::Z);
        axis - t0 * axis.dot(t0)
    };
    SectionFrame::new(p0, t0, up.cross(t0))
        .ok_or_else(|| invalid("path", "the path has no direction at its start"))
}

/// One swept loop: the solid and its names.
#[allow(clippy::too_many_arguments, reason = "one loop of the pipe")]
fn swept(
    ctx: &RecomputeCtx<'_>,
    k: &dyn BrepKernel,
    section: CoilSection,
    size: f64,
    frame: &SectionFrame,
    path: &Chain,
    ranks: &[u32],
    inner: bool,
    out: &mut FeatureOutput,
) -> Result<(Shape, BodyNaming), FeatureError> {
    let tol = ctx.tolerance();
    let segs = section.segs(size, frame).map_err(|m| invalid("size", m))?;
    let profile = k.make_wire(&segs, tol).map_err(kerr)?;
    let profile_tags = wire_tags(&profile);
    let spine = k.make_wire(&path.kernel_segs(), tol).map_err(sweep_error)?;
    let spine_tags = wire_tags(&spine);
    let opts = PipeOpts {
        mode: PipeMode::CorrectedFrenet,
        transition: Transition::RoundCorner,
        ..PipeOpts::default()
    };
    let r = with_job(ctx, |job| {
        k.pipe(&[profile.shape.clone(), spine.shape], 1, &opts, job)
    })
    .map_err(sweep_error)?;
    let mut along: Vec<(u32, u32)> = Vec::new();
    for (edge, face) in generated_faces(&r, 1) {
        if let Some(pos) = tagged(&spine_tags, edge)
            && let Some(&rank) = usize::try_from(pos).ok().and_then(|p| ranks.get(p))
        {
            along.push((face, rank));
        }
    }
    let wall = if inner { "Inner" } else { "Lateral" };
    let mut names: Vec<FaceName> = Vec::new();
    for (edge, face) in generated_faces(&r, 0) {
        let side = tagged(&profile_tags, edge)
            .and_then(|t| u32::try_from(t).ok())
            .unwrap_or(0);
        let rank = along
            .iter()
            .find(|(g, _)| *g == face)
            .map_or(0, |(_, r)| *r);
        names.push((face, Role::new(wall, rank * SIDES + side), None));
    }
    for (sub, role) in &r.history.roles {
        let name = match role {
            OpRole::StartCap => "StartCap",
            OpRole::EndCap => "EndCap",
            _ => continue,
        };
        if sub.kind == SubKind::Face {
            names.push((sub.index, Role::new(name, u32::from(inner)), None));
        }
    }
    let naming = named(ctx, k, &r.shape, names, out)?;
    Ok((r.shape, naming))
}

impl SolidTool for Pipe {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let size = positive(ctx, "size", &self.size)?;
        let bore = match &self.hollow {
            None => None,
            Some(t) => {
                let t = positive(ctx, "thickness", t)?;
                let inner = self.section.inset(size, t);
                if inner <= ctx.tolerance().linear {
                    return Err(invalid(
                        "thickness",
                        "the wall is as thick as the section; reduce it or turn hollow off",
                    ));
                }
                Some(inner)
            }
        };
        let (path, ranks) = self.resolve_path(ctx)?;
        let frame = start_frame(&path)?;
        let k = op_kernel(ctx);
        // Naming warnings of the tool are not feature warnings (as in the sweep).
        let mut scratch = FeatureOutput::default();
        let outer = swept(
            ctx,
            k,
            self.section,
            size,
            &frame,
            &path,
            &ranks,
            false,
            &mut scratch,
        )?;
        let (shape, naming) = match bore {
            None => outer,
            Some(inner_size) => {
                ctx.check_cancelled()?;
                let inner = swept(
                    ctx,
                    k,
                    self.section,
                    inner_size,
                    &frame,
                    &path,
                    &ranks,
                    true,
                    &mut scratch,
                )?;
                let r = with_job(ctx, |job| {
                    k.boolean(
                        BoolOp::Cut,
                        std::slice::from_ref(&outer.0),
                        std::slice::from_ref(&inner.0),
                        &BoolOpts::default(),
                        job,
                    )
                })
                .map_err(sweep_error)?;
                combined(ctx, k, &r, &[outer, inner], &mut scratch)?
            }
        };
        if shape.count(SubKind::Face) == 0 {
            return Err(self_intersects());
        }
        if ctx.mode() != ComputeMode::Preview {
            check_self_intersection(ctx, k, &shape)?;
        }
        Ok(ToolBody {
            shape,
            naming,
            target: self.target.clone(),
        })
    }
}

impl Feature for Pipe {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        for r in &self.path {
            d.push(Dependency::Entity(r.clone()));
            if let EntityRef::SketchCurve { sketch, .. } = r {
                let s = Dependency::Sketch(*sketch);
                if !d.contains(&s) {
                    d.push(s);
                }
            }
        }
        d.extend(self.target.inputs());
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        // The fields of `exprs_mut`, in the same order.
        let mut v = vec![&self.size, &self.distance];
        v.extend(self.hollow.as_ref());
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut v = vec![
            (&mut self.size, Dim::LENGTH),
            (&mut self.distance, Dim::NONE),
        ];
        if let Some(t) = self.hollow.as_mut() {
            v.push((t, Dim::LENGTH));
        }
        v
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let tool = self.tool(ctx)?;
        let mut out = FeatureOutput::default();
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}

register_feature!(Pipe, "solid.pipe", version = 1);
crate::register_tool!(Pipe, "solid.pipe");
