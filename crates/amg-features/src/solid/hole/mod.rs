//! `solid.hole` (S04 SOL-12): Fusion's Hole command.
//!
//! - **Placement.** Every point of a sketch ([`HolePlacement::SketchPoints`], drilled against
//!   the sketch normal), one hole on a planar face at two distances from two straight edges
//!   ([`HolePlacement::OnFace`], drilled against the face normal), or one hole at a point
//!   ([`HolePlacement::AtPoint`]: a vertex, sketch point or construction point, drilled along a
//!   direction or against the sketch normal). `flip` drills the other way.
//! - **Shape.** A revolved tool per hole: entry (simple, counterbore, countersink), the bore and
//!   the drill point (flat or an included angle, 118° by default). The bore diameter comes from
//!   the tap type: a diameter (simple), an ISO 273 clearance hole (clearance), the internal minor
//!   diameter D1 (tapped), or D1 at the entry narrowing 1:16 on the diameter (taper tapped). The
//!   radial print `clearance` is added to the bore radius (QUESTIONS #53).
//! - **Depth.** [`Extent::Distance`] is the depth of the full-diameter bore (the drill point
//!   comes on top, as in Fusion); [`Extent::ToObject`] ends the bore where the axis meets a
//!   plane, face, body or point (plus the offset); [`Extent::All`] goes through every body of
//!   the context component (no drill point).
//! - **Threads.** A tapped hole carries an ISO metric thread: cosmetic by default (listed by
//!   [`cosmetic_threads`], no geometry), or `modeled` with the BREP-11 helper
//!   ([`amg_brep::thread`]: the internal groove is fused into the hole tool, so the hole is
//!   still one cut and patterns still use one tool). The thread starts below a counterbore or
//!   countersink and runs the full bore or `thread_depth` from there. Taper-tapped holes are
//!   cosmetic only.
//! - **Bodies.** The holes are cut from `participants`, or from every solid body of the context
//!   component when the list is empty.
//! - **Naming** (naming note §5.2): per hole, `HoleTop#0` (the entry disc, only left when the
//!   hole starts inside material), `CBore#0`, `CBoreFloor#0`, `CSink#0`, `Bore#0`, `Tip#0` (the
//!   drill point or flat bottom) and `Thread#k` (k = groove profile edge; the turns are split
//!   copies), all from the hole's point: `SketchPoint(sketch, point)`, or `Selection(key)` of the
//!   placement face or point. Adding or removing a sketch point never renames other holes; a
//!   deleted point drops its hole with a warning.

mod build;
pub(crate) mod dialog;

use amg_brep::FaceId;
use amg_doc::stub::SketchEntityKey;
use amg_doc::{
    BodyGeom, BodyId, ContextBodies, Dependency, Design, Dim, EntityRef, Evaluated, Expr, ExprSrc,
    Feature, FeatureError, FeatureId, FeatureOutput, RecomputeCtx, SketchId, TopoKind, TopoRef,
    register_feature,
};
use serde::{Deserialize, Serialize};

use super::common::{SolidTool, ToolBody, apply_body_op};
use super::error::SolidError;
use super::extent::Extent;
use super::standards::{self, ThreadSize};
use crate::construct::RefInput;

/// Where the holes go.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[allow(
    clippy::large_enum_variant,
    reason = "the Interfaces' layout; one per hole feature"
)]
pub enum HolePlacement {
    /// One hole per sketch point, against the sketch normal.
    SketchPoints {
        /// The sketch.
        sketch: SketchId,
        /// Its points (sketch point entities, line end points, circle centres).
        points: Vec<SketchEntityKey>,
    },
    /// One hole on a planar face, at a distance from each of two straight edges (towards the
    /// face's middle), against the face normal.
    OnFace {
        /// The face.
        face: TopoRef,
        /// Two straight, non-parallel edges and the distances from them (mm).
        refs: [(TopoRef, Expr); 2],
    },
    /// One hole at a point.
    AtPoint {
        /// A vertex, sketch point or construction point.
        point: RefInput,
        /// The drilling direction (an axis, a straight edge: along it; a plane or planar face:
        /// against its normal). `None` = against the sketch normal (sketch points only).
        dir: Option<RefInput>,
    },
}

/// The hole's entry.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum HoleType {
    /// A plain bore.
    #[default]
    Simple,
    /// A wider cylinder at the entry.
    Counterbore {
        /// Diameter (mm).
        diameter: Expr,
        /// Depth (mm).
        depth: Expr,
    },
    /// A cone at the entry.
    Countersink {
        /// Diameter at the entry (mm).
        diameter: Expr,
        /// Included angle (rad).
        angle: Expr,
    },
}

/// ISO 273 clearance hole series.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Fit {
    /// Fine series.
    Close,
    /// Medium series.
    #[default]
    Normal,
    /// Coarse series.
    Loose,
}

impl Fit {
    /// The column of [`standards::ThreadRow::clearance`].
    #[must_use]
    pub fn column(self) -> usize {
        match self {
            Fit::Close => 0,
            Fit::Normal => 1,
            Fit::Loose => 2,
        }
    }
}

/// How the bore's diameter is chosen.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum TapType {
    /// A typed diameter (mm).
    Simple {
        /// Bore diameter (mm).
        diameter: Expr,
    },
    /// The ISO 273 clearance hole of a screw size.
    Clearance {
        /// The screw.
        size: ThreadSize,
        /// The series.
        fit: Fit,
    },
    /// An ISO metric internal thread: the bore at D1.
    Tapped {
        /// The thread.
        size: ThreadSize,
        /// Model the thread (BREP-11) instead of a cosmetic thread.
        modeled: bool,
        /// Thread length from the start of the bore (below a counterbore or countersink; mm);
        /// `None` = the whole bore.
        thread_depth: Option<Expr>,
    },
    /// A tapered (1:16) internal thread, cosmetic.
    TaperTapped {
        /// The thread.
        size: ThreadSize,
    },
}

impl TapType {
    /// The thread size, if the tap type has one.
    #[must_use]
    pub fn size(&self) -> Option<&ThreadSize> {
        match self {
            TapType::Simple { .. } => None,
            TapType::Clearance { size, .. }
            | TapType::Tapped { size, .. }
            | TapType::TaperTapped { size } => Some(size),
        }
    }
}

/// The bottom of a blind hole.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum DrillPoint {
    /// Flat bottom.
    Flat,
    /// A cone of this included angle (rad; 118° by default).
    Angle(Expr),
}

impl Default for DrillPoint {
    fn default() -> Self {
        DrillPoint::Angle(ex("118 deg"))
    }
}

/// `solid.hole`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hole {
    /// Where.
    pub placement: HolePlacement,
    /// Entry type.
    #[serde(default)]
    pub hole: HoleType,
    /// Diameter source.
    pub tap: TapType,
    /// Bottom.
    #[serde(default)]
    pub drill_point: DrillPoint,
    /// Radial print allowance (mm) added to the bore radius and the thread (QUESTIONS #53).
    #[serde(default = "zero_mm")]
    pub clearance: Expr,
    /// Depth: `Distance`, `ToObject` or `All`.
    pub extent: Extent,
    /// Drill the other way.
    #[serde(default)]
    pub flip: bool,
    /// The bodies to cut; empty = every solid body of the context component.
    #[serde(default)]
    pub participants: Vec<BodyId>,
}

fn ex(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

fn zero_mm() -> Expr {
    ex("0 mm")
}

impl Hole {
    /// A simple `diameter` hole at sketch points, `depth` deep with a 118° drill point, cut
    /// from every body.
    #[must_use]
    pub fn simple(
        sketch: SketchId,
        points: Vec<SketchEntityKey>,
        diameter: &str,
        depth: &str,
    ) -> Hole {
        Hole {
            placement: HolePlacement::SketchPoints { sketch, points },
            hole: HoleType::Simple,
            tap: TapType::Simple {
                diameter: ex(diameter),
            },
            drill_point: DrillPoint::default(),
            clearance: zero_mm(),
            extent: Extent::Distance(ex(depth)),
            flip: false,
            participants: Vec::new(),
        }
    }

    fn placement_refs(&self) -> Vec<EntityRef> {
        let mut v = Vec::new();
        match &self.placement {
            HolePlacement::SketchPoints { sketch, points } => {
                v.extend(points.iter().map(|p| EntityRef::SketchPoint {
                    sketch: *sketch,
                    point: *p,
                }));
            }
            HolePlacement::OnFace { face, refs } => {
                v.push(EntityRef::Topo(face.clone()));
                v.extend(refs.iter().map(|(r, _)| EntityRef::Topo(r.clone())));
            }
            HolePlacement::AtPoint { point, dir } => {
                v.extend(point.entity().cloned());
                v.extend(dir.as_ref().and_then(RefInput::entity).cloned());
            }
        }
        if let Extent::ToObject { target, .. } = &self.extent {
            v.push(target.clone());
        }
        v
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

impl SolidTool for Hole {
    fn tool(&self, ctx: &RecomputeCtx<'_>) -> Result<ToolBody, FeatureError> {
        let mut scratch = FeatureOutput::default();
        build::tool(ctx, self, &mut scratch)
    }
}

impl Feature for Hole {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        if let HolePlacement::SketchPoints { sketch, .. } = &self.placement {
            d.push(Dependency::Sketch(*sketch));
        }
        if let HolePlacement::AtPoint {
            point: RefInput::Ref(EntityRef::SketchPoint { sketch, .. }),
            ..
        } = &self.placement
        {
            d.push(Dependency::Sketch(*sketch));
        }
        for r in self.placement_refs() {
            // Sketch points are read through their sketch (a deleted point drops its hole).
            if !matches!(r, EntityRef::SketchPoint { .. }) {
                d.push(Dependency::Entity(r));
            }
        }
        d.extend(self.participants.iter().map(|b| Dependency::Body(*b)));
        d
    }

    fn context_reads(&self) -> Option<ContextBodies> {
        (self.participants.is_empty() || self.extent == Extent::All)
            .then_some(ContextBodies::Context)
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut v = Vec::new();
        if let HolePlacement::OnFace { refs, .. } = &self.placement {
            v.extend(refs.iter().map(|(_, e)| e));
        }
        match &self.hole {
            HoleType::Simple => {}
            HoleType::Counterbore { diameter, depth } => v.extend([diameter, depth]),
            HoleType::Countersink { diameter, angle } => v.extend([diameter, angle]),
        }
        match &self.tap {
            TapType::Simple { diameter } => v.push(diameter),
            TapType::Tapped {
                thread_depth: Some(t),
                ..
            } => v.push(t),
            _ => {}
        }
        if let DrillPoint::Angle(a) = &self.drill_point {
            v.push(a);
        }
        v.push(&self.clearance);
        match &self.extent {
            Extent::Distance(e) => v.push(e),
            Extent::ToObject { offset, .. } => v.push(offset),
            Extent::All | Extent::Full => {}
        }
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dim)> {
        let mut v = Vec::new();
        if let HolePlacement::OnFace { refs, .. } = &mut self.placement {
            v.extend(refs.iter_mut().map(|(_, e)| (e, Dim::LENGTH)));
        }
        match &mut self.hole {
            HoleType::Simple => {}
            HoleType::Counterbore { diameter, depth } => {
                v.push((diameter, Dim::LENGTH));
                v.push((depth, Dim::LENGTH));
            }
            HoleType::Countersink { diameter, angle } => {
                v.push((diameter, Dim::LENGTH));
                v.push((angle, Dim::ANGLE));
            }
        }
        match &mut self.tap {
            TapType::Simple { diameter } => v.push((diameter, Dim::LENGTH)),
            TapType::Tapped {
                thread_depth: Some(t),
                ..
            } => v.push((t, Dim::LENGTH)),
            _ => {}
        }
        if let DrillPoint::Angle(a) = &mut self.drill_point {
            v.push((a, Dim::ANGLE));
        }
        v.push((&mut self.clearance, Dim::LENGTH));
        match &mut self.extent {
            Extent::Distance(e) => v.push((e, Dim::LENGTH)),
            Extent::ToObject { offset, .. } => v.push((offset, Dim::LENGTH)),
            Extent::All | Extent::Full => {}
        }
        v
    }

    /// An empty point list is valid data (a dialog's defaults before the first pick) and fails
    /// in compute.
    fn validate(&self) -> Result<(), FeatureError> {
        if self.extent == Extent::Full {
            return Err(invalid("extent", "a hole has no full-turn extent"));
        }
        if let Some(size) = self.tap.size()
            && standards::lookup(size).is_none()
        {
            return Err(SolidError::UnknownThread(size.designation.clone()).into());
        }
        if let HolePlacement::OnFace { face, refs } = &self.placement {
            if face.kind != TopoKind::Face {
                return Err(invalid("face", "select a planar face"));
            }
            if refs.iter().any(|(r, _)| r.kind != TopoKind::Edge) {
                return Err(invalid("refs", "select two straight edges"));
            }
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let mut out = FeatureOutput::default();
        let tool = build::tool(ctx, self, &mut out)?;
        apply_body_op(ctx, tool, &mut out)?;
        Ok(out)
    }
}

register_feature!(Hole, "solid.hole", version = 1);
crate::register_tool!(Hole, "solid.hole");

// ---- cosmetic threads ------------------------------------------------------------------------

/// A cosmetic thread of the evaluated design (display S10/S11, export S12).
#[derive(Clone, Debug, PartialEq)]
pub struct CosmeticThread {
    /// The body.
    pub body: BodyId,
    /// The threaded face (the hole's bore, or a `solid.thread` face).
    pub face: FaceId,
    /// The thread.
    pub size: ThreadSize,
    /// Threaded length along the axis (mm).
    pub length: f64,
    /// The hole or thread feature.
    pub feature: FeatureId,
}

/// The cosmetic threads of `eval`: every bore face of a tapped (not modeled) or taper-tapped
/// hole that is still in a body (the length is the bore face's extent along its axis, or the
/// hole's thread depth when that is shorter), then every face of a cosmetic `solid.thread`
/// (SOL-25) that still resolves (its size, inferred from the face when not set, and its
/// threaded length).
#[must_use]
pub fn cosmetic_threads(design: &Design, eval: &Evaluated) -> Vec<CosmeticThread> {
    let mut holes: Vec<(FeatureId, &Hole)> = Vec::new();
    for node in design.timeline().nodes() {
        if let Some(h) = node.feature.downcast_ref::<Hole>() {
            holes.push((node.id, h));
        }
    }
    let mut out = Vec::new();
    for (fid, h) in holes {
        let (size, depth) = match &h.tap {
            TapType::Tapped {
                size,
                modeled: false,
                thread_depth,
            } => (size, thread_depth.as_ref()),
            TapType::TaperTapped { size } => (size, None),
            _ => continue,
        };
        let limit = depth.and_then(|e| {
            design
                .params()
                .resolve(e, amg_core::Dimension::LENGTH, &design.meta().default_units)
                .ok()
                .map(|r| r.value)
        });
        for (bid, b) in eval.bodies() {
            let (BodyGeom::Solid(s), Some(naming)) = (&b.geom, b.naming.as_ref()) else {
                continue;
            };
            let Some(shape) = s.brep() else { continue };
            for f in shape.faces() {
                let Some(name) = naming.name_of(TopoKind::Face, f.0) else {
                    continue;
                };
                let is_bore = matches!(
                    name.origin(),
                    Some(amg_doc::naming::NameSeg::Gen { feature, role, .. })
                        if *feature == fid && role.tag == "Bore"
                );
                if !is_bore {
                    continue;
                }
                let extent = build::axial_extent(shape, f);
                out.push(CosmeticThread {
                    body: bid,
                    face: f,
                    size: size.clone(),
                    length: limit.map_or(extent, |l| l.min(extent)),
                    feature: fid,
                });
            }
        }
    }
    crate::solid::thread::cosmetic(design, eval, &mut out);
    out
}
