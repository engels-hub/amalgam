//! `solid.loft` (S04, SOL-11): a solid through two or more sections (profiles, faces, sketch
//! curve or edge chains, an apex point first or last), optionally guided by rails or a
//! centerline, with end conditions on the first and last section (free, direction, tangent,
//! smooth, point tangent), closed (back to the first section), ruled, tangent-edge merging and
//! user point mapping; operation new body, join, cut or intersect.
//!
//! - **Kernel.** S20's loft builder `amg_brep::robust::loft::build` (own skin builder →
//!   `ThruSections` → `MakePipeShell`, Gordon patches for rails; KH-08 / KH-18), never raw
//!   `ThruSections`. A full compute uses `RetryPolicy::recompute()`, a preview
//!   `RetryPolicy::interactive()` without BRepCheck ([`loft_policy`]).
//! - **Diagnostics.** The builder's `LoftWarning`s (`HighTwist`, `CrossingCorrespondence`,
//!   `Approximated`, `NonPlanarCap`) become feature warnings naming the sections involved; a
//!   fallback engine adds a warning; a failure highlights the offending section (or rail) and
//!   says why. [`Loft::correspondence`] runs only S20's `prepare` (a few ms) for the dialog's
//!   live correspondence lines and twist read-out.
//! - **End conditions** apply to the first and last section only. `Direction` takes an angle to
//!   the section normal; `Tangent` / `Smooth` continue the one body face bordering the section
//!   (a section on a body: its face or edges); `PointTangent` closes an apex point section with
//!   a dome, tangent to the plane normal to the loft axis.
//! - **Naming** ([`naming`] module docs): `Lateral#k` from section 0's curve, `LoftCap#0/1`.
//! - **Open sections** give a surface body (new body only).

pub(crate) mod dialog;
pub mod harness;
mod naming;
mod section;

use amg_brep::ShapeKind;
use amg_brep::capture::FailureClass;
use amg_brep::robust::loft::{
    EndSpec, Guide, LoftDiagnostics, LoftEngine, LoftError, LoftOutput, LoftSpec, LoftWarning,
    MapPoint, build, prepare,
};
use amg_brep::robust::{RetryPolicy, RobustCtx};
use amg_core::{Dir3, Point3, Tolerance};
use amg_doc::{
    BodyChange, BodyChangeKind, ComputeMode, Dependency, Diagnostic, Dim, EntityRef, Expr, ExprSrc,
    Feature, FeatureError, FeatureOutput, RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{
    OpTarget, SolidTool, ToolBody, apply_body_op, op_kernel, solid_geom, with_job,
};
use super::error::SolidError;
use super::sweep::path::invalid;
use section::{Resolved, SECTIONS};

/// Intermediate sections per gap on the centerline's rotation-minimising frames (S20 KH-18;
/// the value the loft corpus was measured with).
pub const CENTERLINE_PER_GAP: u8 = 1;

/// The condition at an end section.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum LoftEnd {
    /// No condition.
    #[default]
    Free,
    /// Leave the section at `angle` to its normal (0 = along the normal, towards the loft).
    Direction {
        /// Angle to the section normal.
        angle: Expr,
        /// Take-off weight (> 0).
        weight: Expr,
    },
    /// G1 to the body face bordering the section.
    Tangent {
        /// Weight (> 0).
        weight: Expr,
    },
    /// G2 to the body face bordering the section.
    Smooth {
        /// Weight (> 0).
        weight: Expr,
    },
    /// A dome at an apex point section.
    PointTangent {
        /// Weight (> 0).
        weight: Expr,
    },
}

/// One section of a loft.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoftSection {
    /// A profile, a face, the head of a sketch curve or edge chain, or a sketch point / vertex.
    pub entity: EntityRef,
    /// Further curves of a chain section that chain selection does not reach (additive to the
    /// Interfaces; empty for every other section).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub more: Vec<EntityRef>,
    /// The end condition (first and last section only).
    #[serde(default)]
    pub end: LoftEnd,
}

impl LoftSection {
    /// A section of `entity` with a free end.
    pub fn of(entity: EntityRef) -> LoftSection {
        LoftSection {
            entity,
            more: Vec::new(),
            end: LoftEnd::Free,
        }
    }
}

/// Rails or a centerline.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum LoftGuide {
    /// Neither.
    #[default]
    None,
    /// Rails: each one connected curve (sketch curves or edges) touching every section.
    Rails(Vec<Vec<EntityRef>>),
    /// A centerline the sections are oriented along.
    Centerline {
        /// Sketch curves or edges forming one connected curve.
        path: Vec<EntityRef>,
    },
}

/// A user correspondence: arc-length fraction `s_this` on section `section` ↔ `s_next` on
/// section `section + 1` (S20 `MapPoint`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoftMapPoint {
    /// The first section of the gap.
    pub section: u32,
    /// Fraction on `section`, measured from its start in its own direction.
    pub s_this: f64,
    /// Fraction on `section + 1`.
    pub s_next: f64,
}

/// `solid.loft`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Loft {
    /// The sections in order.
    pub sections: Vec<LoftSection>,
    /// Rails or centerline.
    #[serde(default)]
    pub guide: LoftGuide,
    /// Loop back from the last section to the first.
    #[serde(default)]
    pub closed: bool,
    /// Straight between neighbouring sections.
    #[serde(default)]
    pub ruled: bool,
    /// Merge tangent edge chains of a section into one face column.
    #[serde(default = "yes")]
    pub merge_tangent_edges: bool,
    /// User point mapping.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mapping: Vec<LoftMapPoint>,
    /// Body operation.
    #[serde(default)]
    pub target: OpTarget,
}

fn yes() -> bool {
    true
}

pub(crate) fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// The retry policy of a loft compute: `recompute()` for [`ComputeMode::Full`];
/// `interactive()` with BRepCheck off for [`ComputeMode::Preview`] (S04 §6).
pub fn loft_policy(mode: ComputeMode) -> RetryPolicy {
    match mode {
        ComputeMode::Preview => {
            let mut p = RetryPolicy::interactive();
            p.validation.brepcheck = false;
            p
        }
        ComputeMode::Full => RetryPolicy::recompute(),
    }
}

/// The user-facing text of a loft warning (sections numbered from 1).
pub fn warning_message(w: &LoftWarning) -> String {
    match w {
        LoftWarning::HighTwist { gap, deg } => format!(
            "Sections {} and {} twist by {deg:.0}° against each other (more than {:.0}°); the \
             loft may pinch. Add mapping points or rotate a section.",
            gap + 1,
            gap + 2,
            amg_brep::robust::loft::HIGH_TWIST_DEG
        ),
        LoftWarning::CrossingCorrespondence { gap } => format!(
            "Correspondence lines between sections {} and {} cross; the loft may fold. Check \
             the sections' start points and directions.",
            gap + 1,
            gap + 2
        ),
        LoftWarning::Approximated { max_error } => {
            format!("The sections were approximated (largest deviation {max_error:.1e} mm).")
        }
        LoftWarning::NonPlanarCap { section } => {
            format!("The cap of section {} is not planar.", section + 1)
        }
    }
}

/// Everything a loft compute needs.
struct Plan {
    spec: LoftSpec,
    sections: Vec<Resolved>,
}

impl Loft {
    /// A smooth loft through `entities` (one section each, free ends, no guide).
    pub fn through(entities: Vec<EntityRef>, target: OpTarget) -> Loft {
        Loft {
            sections: entities.into_iter().map(LoftSection::of).collect(),
            guide: LoftGuide::None,
            closed: false,
            ruled: false,
            merge_tangent_edges: true,
            mapping: Vec::new(),
            target,
        }
    }

    /// The section references of gap `gap` (for warnings and highlights).
    fn gap_refs(&self, gap: usize) -> Vec<EntityRef> {
        let n = self.sections.len();
        [gap, (gap + 1) % n.max(1)]
            .into_iter()
            .filter_map(|i| self.sections.get(i).map(|s| s.entity.clone()))
            .collect()
    }

    fn section_ref(&self, i: usize) -> Vec<EntityRef> {
        self.sections
            .get(i)
            .map(|s| vec![s.entity.clone()])
            .unwrap_or_default()
    }

    /// The end condition of section `i` (`at_start`: the first section) as S20's `EndSpec`.
    fn end_spec(
        &self,
        ctx: &RecomputeCtx<'_>,
        sections: &[Resolved],
        i: usize,
    ) -> Result<EndSpec, FeatureError> {
        let s = &sections[i];
        let weight = |e: &Expr| -> Result<f64, FeatureError> {
            let w = ctx.eval_scalar(e)?;
            if w.is_finite() && w > 0.0 {
                Ok(w)
            } else {
                Err(invalid(
                    "weight",
                    format!("an end weight must be positive, not {w}"),
                ))
            }
        };
        let neighbour = if i == 0 {
            sections.get(1)
        } else {
            sections.get(i.wrapping_sub(1))
        };
        let tangent_face = || {
            s.tangent_face().map_err(|m| {
                ctx.highlight(self.section_ref(i));
                invalid("end", m)
            })
        };
        Ok(match &self.sections[i].end {
            LoftEnd::Free => EndSpec::Free,
            LoftEnd::Direction { angle, weight: w } => {
                if s.is_point() {
                    return Err(invalid("end", "a point section has no direction condition"));
                }
                let a = ctx.eval_angle(angle)?;
                if !(a.is_finite() && a.abs() < std::f64::consts::FRAC_PI_2) {
                    return Err(invalid("angle", "the direction angle must be below 90°"));
                }
                EndSpec::Direction {
                    angle: a,
                    weight: weight(w)?,
                }
            }
            LoftEnd::Tangent { weight: w } => EndSpec::Tangent {
                face: tangent_face()?,
                weight: weight(w)?,
            },
            LoftEnd::Smooth { weight: w } => EndSpec::Smooth {
                face: tangent_face()?,
                weight: weight(w)?,
            },
            LoftEnd::PointTangent { weight: w } => {
                if !s.is_point() {
                    return Err(invalid(
                        "end",
                        "point tangent is the condition of a point section",
                    ));
                }
                let away: Point3 = neighbour.map_or(Point3::ZERO, |n| n.centre);
                let normal = Dir3::new(s.centre - away, &Tolerance::DEFAULT)
                    .ok_or_else(|| invalid("end", "the point lies on its neighbour section"))?;
                EndSpec::PointTangent {
                    normal,
                    weight: weight(w)?,
                }
            }
        })
    }

    /// Resolves the sections and guides into S20's spec.
    fn plan(&self, ctx: &RecomputeCtx<'_>) -> Result<Plan, FeatureError> {
        self.validate()?;
        // One section is valid data while the dialog waits for the second.
        if self.sections.len() < 2 {
            return Err(invalid(SECTIONS, "select at least two sections"));
        }
        let k = op_kernel(ctx);
        let mut sections = Vec::with_capacity(self.sections.len());
        for (i, s) in self.sections.iter().enumerate() {
            ctx.check_cancelled()?;
            sections.push(section::resolve(k, ctx, &s.entity, &s.more, i)?);
        }
        let n = sections.len();
        let mut spec = LoftSpec::new(sections.iter().map(|s| s.input.clone()).collect());
        spec.closed = self.closed;
        spec.ruled = self.ruled;
        spec.merge_tangent_edges = self.merge_tangent_edges;
        spec.mapping = self
            .mapping
            .iter()
            .map(|m| MapPoint {
                section: m.section as usize,
                s_this: m.s_this,
                s_next: m.s_next,
            })
            .collect();
        if !self.closed {
            spec.start = self.end_spec(ctx, &sections, 0)?;
            spec.end = self.end_spec(ctx, &sections, n - 1)?;
        }
        spec.guide = match &self.guide {
            LoftGuide::None => Guide::None,
            LoftGuide::Rails(rails) => {
                let mut shapes = Vec::with_capacity(rails.len());
                for r in rails {
                    let w = section::guide_wire(k, ctx, r, "rails")
                        .inspect_err(|_| ctx.highlight(r.iter().cloned()))?;
                    shapes.push(w);
                }
                Guide::Rails(shapes)
            }
            LoftGuide::Centerline { path } => Guide::Centerline {
                path: section::guide_wire(k, ctx, path, "centerline")
                    .inspect_err(|_| ctx.highlight(path.iter().cloned()))?,
                per_gap: CENTERLINE_PER_GAP,
            },
        };
        Ok(Plan { spec, sections })
    }

    /// The dialog's live correspondence: S20's `prepare` on the resolved sections (no build).
    ///
    /// # Errors
    /// Resolution errors; a section problem as `InvalidValue { field: "sections" }`.
    pub fn correspondence(&self, ctx: &RecomputeCtx<'_>) -> Result<LoftDiagnostics, FeatureError> {
        let plan = self.plan(ctx)?;
        prepare(op_kernel(ctx), &plan.spec, ctx.tolerance())
            .map(|(_, d)| d)
            .map_err(|e| self.loft_error(ctx, e))
    }

    /// A builder failure as a feature error, the culprit highlighted.
    fn loft_error(&self, ctx: &RecomputeCtx<'_>, e: LoftError) -> FeatureError {
        let hint = amg_core::Diagnostic::hint(&e).unwrap_or_default();
        match &e {
            LoftError::Cancelled(_) => FeatureError::Cancelled,
            LoftError::Section { section, reason } => {
                ctx.highlight(self.section_ref(*section));
                let what = if *section >= self.sections.len() {
                    reason.to_string()
                } else {
                    format!("section {}: {reason}", section + 1)
                };
                invalid(SECTIONS, format!("{what}. {hint}"))
            }
            LoftError::Input { section, error } => {
                ctx.highlight(self.section_ref(*section));
                invalid(
                    SECTIONS,
                    format!("section {} can't be read: {error}. {hint}", section + 1),
                )
            }
            LoftError::RailMiss {
                rail,
                section,
                distance,
            } => {
                if let LoftGuide::Rails(r) = &self.guide
                    && let Some(r) = r.get(*rail)
                {
                    ctx.highlight(r.iter().cloned());
                }
                ctx.highlight(self.section_ref(*section));
                invalid(
                    "rails",
                    format!(
                        "rail {} misses section {} by {distance:.3} mm. {hint}",
                        rail + 1,
                        section + 1
                    ),
                )
            }
            LoftError::Guide { index, error } => {
                let field = match &self.guide {
                    LoftGuide::Rails(r) => {
                        if let Some(r) = r.get(*index) {
                            ctx.highlight(r.iter().cloned());
                        }
                        "rails"
                    }
                    _ => "centerline",
                };
                invalid(field, format!("{error}. {hint}"))
            }
            LoftError::AllEnginesFailed { diagnostics, .. } => {
                if let Some(s) = diagnostics.offending_section {
                    ctx.highlight(self.section_ref(s));
                }
                let mut msg = "The loft failed".to_owned();
                if !diagnostics.self_interference.is_empty() {
                    msg.push_str(" (the result would intersect itself)");
                }
                for w in &diagnostics.warnings {
                    msg.push_str("; ");
                    msg.push_str(&warning_message(w));
                }
                FeatureError::Kernel(format!("{msg}. {hint}"))
            }
            _ => FeatureError::Kernel(format!("The loft failed: {e}. {hint}")),
        }
    }

    /// The builder's warnings as feature warnings.
    fn warnings(&self, o: &LoftOutput) -> Vec<Diagnostic> {
        let mut out: Vec<Diagnostic> = o
            .diagnostics
            .warnings
            .iter()
            .map(|w| {
                let entities = match w {
                    LoftWarning::HighTwist { gap, .. }
                    | LoftWarning::CrossingCorrespondence { gap } => self.gap_refs(*gap),
                    LoftWarning::NonPlanarCap { section } => self.section_ref(*section),
                    LoftWarning::Approximated { .. } => Vec::new(),
                };
                Diagnostic {
                    message: warning_message(w),
                    cause: None,
                    entities,
                }
            })
            .collect();
        if o.engine != LoftEngine::Own {
            out.push(Diagnostic {
                message: format!(
                    "The loft was built by the fallback engine {:?}; end conditions and \
                     tangency may differ.",
                    o.engine
                ),
                cause: None,
                entities: Vec::new(),
            });
        }
        out
    }

    /// The loft solid (or surface) with its names, and its warnings.
    fn build_tool(
        &self,
        ctx: &RecomputeCtx<'_>,
        class: &mut Option<FailureClass>,
    ) -> Result<(ToolBody, LoftOutput, Vec<Diagnostic>), FeatureError> {
        let plan = self.plan(ctx)?;
        let k = op_kernel(ctx);
        let policy = loft_policy(ctx.mode());
        let built = with_job(ctx, |job| {
            let cx = RobustCtx {
                job,
                recorder: None,
                tol: *ctx.tolerance(),
            };
            build(k, &plan.spec, &policy, &cx)
        });
        let o = match built {
            Ok(o) => o,
            Err(e) => {
                *class = Some(e.class());
                if ctx.job().is_some_and(amg_jobs::JobCtx::is_cancelled) {
                    return Err(FeatureError::Cancelled);
                }
                return Err(self.loft_error(ctx, e));
            }
        };
        // The guide-free correspondence names the faces (naming module docs).
        let (prepared, _) =
            prepare(k, &plan.spec, ctx.tolerance()).map_err(|e| self.loft_error(ctx, e))?;
        let namer = naming::Namer {
            prepared: &prepared,
            sections: &plan.sections,
        };
        // Naming warnings of the tool are not feature warnings (as in the extrude).
        let mut scratch = FeatureOutput::default();
        let naming = namer.name(
            ctx,
            k,
            &o.result.shape,
            &o.result.history.roles,
            &mut scratch,
        )?;
        let warnings = self.warnings(&o);
        Ok((
            ToolBody {
                shape: o.result.shape.clone(),
                naming,
                target: self.target.clone(),
            },
            o,
            warnings,
        ))
    }
}

impl SolidTool for Loft {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let (tool, _, warnings) = self.build_tool(ctx, &mut None)?;
        for w in warnings {
            ctx.warn(w);
        }
        Ok(tool)
    }
}

impl Feature for Loft {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        let rails: Vec<&EntityRef> = match &self.guide {
            LoftGuide::None => Vec::new(),
            LoftGuide::Rails(r) => r.iter().flatten().collect(),
            LoftGuide::Centerline { path } => path.iter().collect(),
        };
        let all = self
            .sections
            .iter()
            .flat_map(|s| std::iter::once(&s.entity).chain(&s.more))
            .chain(rails);
        for r in all {
            let e = Dependency::Entity(r.clone());
            if !d.contains(&e) {
                d.push(e);
            }
            if let EntityRef::Profile { sketch, .. }
            | EntityRef::SketchCurve { sketch, .. }
            | EntityRef::SketchPoint { sketch, .. } = r
            {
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
        let mut out = Vec::new();
        for s in &self.sections {
            match &s.end {
                LoftEnd::Free => {}
                LoftEnd::Direction { angle, weight } => {
                    out.push(angle);
                    out.push(weight);
                }
                LoftEnd::Tangent { weight }
                | LoftEnd::Smooth { weight }
                | LoftEnd::PointTangent { weight } => out.push(weight),
            }
        }
        out
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut out = Vec::new();
        for s in &mut self.sections {
            match &mut s.end {
                LoftEnd::Free => {}
                LoftEnd::Direction { angle, weight } => {
                    out.push((angle, Dim::ANGLE));
                    out.push((weight, Dim::NONE));
                }
                LoftEnd::Tangent { weight }
                | LoftEnd::Smooth { weight }
                | LoftEnd::PointTangent { weight } => out.push((weight, Dim::NONE)),
            }
        }
        out
    }

    fn validate(&self) -> Result<(), FeatureError> {
        let n = self.sections.len();
        if n == 0 {
            return Err(invalid(SECTIONS, "select at least two sections"));
        }
        for (i, s) in self.sections.iter().enumerate() {
            let end = i == 0 || i + 1 == n;
            if s.end != LoftEnd::Free && (!end || self.closed) {
                return Err(invalid(
                    "end",
                    "only the first and last section of an open loft take an end condition",
                ));
            }
        }
        match &self.guide {
            LoftGuide::Rails(r) if r.is_empty() || r.iter().any(Vec::is_empty) => {
                return Err(invalid("rails", "select the rails"));
            }
            LoftGuide::Centerline { path } if path.is_empty() => {
                return Err(invalid("centerline", "select the centerline"));
            }
            _ => {}
        }
        for m in &self.mapping {
            let ok = (m.section as usize) + 1 < n
                && (0.0..=1.0).contains(&m.s_this)
                && (0.0..=1.0).contains(&m.s_next);
            if !ok {
                return Err(invalid("mapping", "a mapping point is out of range"));
            }
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        self.compute_classified(ctx, &mut None).map(|(out, _)| out)
    }
}

impl Loft {
    /// [`Feature::compute`], plus the engine that built the loft; on failure `class` holds the
    /// builder's failure class (when the builder failed).
    ///
    /// # Errors
    /// As `compute`.
    pub fn compute_classified(
        &self,
        ctx: &mut RecomputeCtx<'_>,
        class: &mut Option<FailureClass>,
    ) -> Result<(FeatureOutput, LoftEngine), FeatureError> {
        let (tool, built, warnings) = self.build_tool(ctx, class)?;
        let mut out = FeatureOutput::default();
        out.warnings.extend(warnings);
        if tool.shape.kind() == ShapeKind::Solid || !tool.shape.solids().is_empty() {
            apply_body_op(ctx, tool, &mut out)?;
        } else if tool.target.op == super::BodyOp::NewBody {
            // Open sections: a surface body.
            out.bodies.push(BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: solid_geom(tool.shape),
                    naming: Some(tool.naming),
                },
            });
        } else {
            return Err(SolidError::Invalid {
                field: "operation",
                msg: "a loft of open sections is a surface: use New body".into(),
            }
            .into());
        }
        Ok((out, built.engine))
    }
}

register_feature!(Loft, "solid.loft", version = 1);
crate::register_tool!(Loft, "solid.loft");
