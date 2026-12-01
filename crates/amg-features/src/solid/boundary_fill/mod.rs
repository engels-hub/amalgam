//! `solid.boundary_fill` (S04, SOL-14): Fusion's Boundary Fill. The tools (bodies, faces,
//! origin and construction planes) cut space into closed **cells**; the checked cells are
//! filled and the fill goes through the body operation like any tool (new body, join, cut,
//! intersect).
//!
//! - **Cells** ([`cells::enumerate`]): a box around the bodies and faces, split by all tools
//!   at once; the pieces that don't reach the box's boundary are the cells.
//! - **Cell selection** ([`CellRef`]): a cell is stored by its fingerprint (volume, centroid,
//!   bbox) and the tools that bound it, and found again after edits among the cells of the
//!   same tools by the naming note's §6.3 metric and thresholds ([`cells::match_cells`]): a
//!   match above the thresholds warns; no cell of those tools (the region is gone) or two
//!   equally near ones is an error on field `cells`.
//! - **Fill**: one checked cell is the tool as is; several are fused (adjacent cells become one
//!   solid without their shared faces). The tool goes through [`apply_body_op`].
//! - **Remove tools**: the tool *bodies* are deleted after the fill (face and plane tools are
//!   left alone; a tool body the operation changed is kept).
//! - **Naming**: faces from a tool body keep that body's names (through the split and fuse
//!   history); faces from a plane or face tool are `Gen { self, FillFace#i, Sel(key) |
//!   Construction(id) }`, `i` the tool's index. Edits that keep the tools' topology keep the
//!   names.

pub mod cells;
pub(crate) mod dialog;

use amg_brep::{BoolOp, BoolOpts};
use amg_doc::naming::OperandNaming;
use amg_doc::{
    BodyChange, BodyChangeKind, Dependency, Diagnostic, EntityRef, Feature, FeatureError,
    FeatureOutput, GeomFingerprint, RecomputeCtx, register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{
    OpTarget, SolidTool, ToolBody, apply_body_op, finish_naming, follow, op_kernel, simplify,
    with_job,
};
use super::error::kernel_failure;
use crate::construct::RefInput;

pub use cells::{Cell, CellMatch, CellMiss};

/// One selected cell of a boundary fill: its fingerprint and bounding tools when it was
/// checked ([`cells::match_cells`] finds it again).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellRef {
    /// Volume (`measure`, mm³), centroid and bbox of the cell; class `Other`.
    pub fingerprint: GeomFingerprint,
    /// Indices into [`BoundaryFill::tools`] of the tools whose faces bound the cell, ascending
    /// (empty: match by fingerprint alone).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tools: Vec<u32>,
}

/// `solid.boundary_fill`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoundaryFill {
    /// The bodies, faces and planes that bound the cells.
    #[serde(default)]
    pub tools: Vec<RefInput>,
    /// The cells to fill.
    #[serde(default)]
    pub cells: Vec<CellRef>,
    /// The body operation of the fill.
    #[serde(default)]
    pub target: OpTarget,
    /// Delete the tool bodies after the fill.
    #[serde(default)]
    pub remove_tools: bool,
}

impl BoundaryFill {
    /// A fill of `cells` bounded by `tools`, keeping the tools.
    pub fn new(tools: Vec<RefInput>, cells: Vec<CellRef>, target: OpTarget) -> BoundaryFill {
        BoundaryFill {
            tools,
            cells,
            target,
            remove_tools: false,
        }
    }

    /// The cells of the tools as they are just before this feature (the dialog's list).
    ///
    /// # Errors
    /// As [`cells::enumerate`].
    pub fn cells(&self, ctx: &RecomputeCtx<'_>) -> Result<Vec<Cell>, FeatureError> {
        cells::enumerate(ctx, &self.tools)
    }

    /// The fill tool and the match warnings.
    fn fill(&self, ctx: &RecomputeCtx<'_>) -> Result<(ToolBody, Vec<Diagnostic>), FeatureError> {
        let all = self.cells(ctx)?;
        let current: Vec<CellRef> = all.iter().map(Cell::cell_ref).collect();
        let (picked, warnings) = cells::match_cells(&self.cells, &current, ctx.tolerance())?;
        ctx.check_cancelled()?;
        let k = op_kernel(ctx);
        let first = &all[picked[0]];
        if picked.len() == 1 {
            return Ok((
                ToolBody {
                    shape: first.shape.clone(),
                    naming: first.naming.clone(),
                    target: self.target.clone(),
                },
                warnings,
            ));
        }
        let rest: Vec<amg_brep::Shape> =
            picked[1..].iter().map(|&i| all[i].shape.clone()).collect();
        let mut scratch = FeatureOutput::default();
        let r = with_job(ctx, |job| {
            k.boolean(
                BoolOp::Fuse,
                std::slice::from_ref(&first.shape),
                &rest,
                &BoolOpts::default(),
                job,
            )
        })
        .and_then(|r| simplify(k, r))
        .map_err(|e| kernel_failure(ctx, None, e, &mut scratch))?;
        let operands: Vec<(u16, OperandNaming<'_>)> = (0u16..)
            .zip(&picked)
            .map(|(o, &i)| (o, OperandNaming::Named(&all[i].naming)))
            .collect();
        let mut b = ctx.naming_builder();
        b.from_history(&operands, &r.history);
        let naming = finish_naming(b, k, &r.shape, &mut scratch)?;
        Ok((
            ToolBody {
                shape: r.shape,
                naming,
                target: self.target.clone(),
            },
            warnings,
        ))
    }
}

impl SolidTool for BoundaryFill {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        self.fill(ctx).map(|(t, _)| t)
    }
}

impl Feature for BoundaryFill {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        for r in &self.tools {
            if let Some(dep) = crate::solid::split::tool_dependency(r)
                && !d.contains(&dep)
            {
                d.push(dep);
            }
        }
        for dep in self.target.inputs() {
            if !d.contains(&dep) {
                d.push(dep);
            }
        }
        d
    }

    fn input_is_optional(&self, dep: &Dependency) -> bool {
        crate::solid::fillet::lineage_optional(dep)
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let (tool, warnings) = self.fill(ctx)?;
        out.warnings.extend(warnings);
        apply_body_op(ctx, tool, &mut out)?;
        if self.remove_tools {
            for r in &self.tools {
                let RefInput::Ref(EntityRef::Body(b)) = r else {
                    continue;
                };
                let Some(live) = follow(ctx, *b) else {
                    continue;
                };
                if out.bodies.iter().any(|c| c.id == live) {
                    continue;
                }
                let here = ctx
                    .before()
                    .body(live)
                    .is_some_and(|body| body.component == ctx.context());
                if here {
                    out.bodies.push(BodyChange {
                        id: live,
                        change: BodyChangeKind::Deleted,
                    });
                } else {
                    out.warnings.push(Diagnostic {
                        message: format!(
                            "Tool body {live:?} is in another component; it was not removed."
                        ),
                        cause: None,
                        entities: vec![EntityRef::Body(live)],
                    });
                }
            }
        }
        Ok(out)
    }
}

register_feature!(BoundaryFill, "solid.boundary_fill", version = 1);
crate::register_tool!(BoundaryFill, "solid.boundary_fill");

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::OriginEntity;
    use crate::solid::BodyOp;
    use amg_core::{Aabb3, Point3};
    use amg_doc::{BodyId, FeatureId, GeomClass};

    fn body(origin: u64) -> BodyId {
        BodyId {
            origin: FeatureId(origin),
            slot: 0,
        }
    }

    fn fp(volume: f64, c: [f64; 3], half: f64) -> GeomFingerprint {
        let c = Point3::new(c[0], c[1], c[2]);
        GeomFingerprint {
            class: GeomClass::Other,
            measure: volume,
            centroid: c,
            axis: None,
            radius: None,
            bbox: Aabb3::new(
                c - amg_core::Vec3::splat(half),
                c + amg_core::Vec3::splat(half),
            ),
        }
    }

    #[test]
    fn inputs_list_body_tools_construction_and_participants_once() {
        let f = BoundaryFill::new(
            vec![
                RefInput::Ref(EntityRef::Body(body(1))),
                RefInput::Ref(EntityRef::Body(body(2))),
                RefInput::Origin(OriginEntity::XYPlane),
            ],
            Vec::new(),
            OpTarget {
                op: BodyOp::Join,
                participants: vec![body(2), body(3)],
            },
        );
        assert_eq!(
            f.inputs(),
            vec![
                Dependency::Body(body(1)),
                Dependency::Body(body(2)),
                Dependency::Body(body(3)),
            ]
        );
        assert!(f.validate().is_ok());
        assert!(BoundaryFill::default().validate().is_ok());
    }

    #[test]
    fn json_round_trips_and_defaults_missing_fields() {
        let f = BoundaryFill {
            remove_tools: true,
            ..BoundaryFill::new(
                vec![RefInput::Ref(EntityRef::Body(body(1)))],
                vec![CellRef {
                    fingerprint: fp(8.0, [1.0, 2.0, 3.0], 1.0),
                    tools: vec![0],
                }],
                OpTarget::default(),
            )
        };
        let s = serde_json::to_string(&f).unwrap();
        let back: BoundaryFill = serde_json::from_str(&s).unwrap();
        assert_eq!(back, f);
        let empty: BoundaryFill = serde_json::from_str("{}").unwrap();
        assert_eq!(empty, BoundaryFill::default());
    }
}
