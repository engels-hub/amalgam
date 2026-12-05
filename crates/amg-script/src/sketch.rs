//! Sketch scripting (S18 SCR-10): create sketches and edit them in blocks.
//!
//! A [`SketchEditor`] holds a working copy of one `sketch.sketch` feature. Every call
//! (`point`, `line`, `rectangle`, `constraint`, `dimension`, ...) edits the copy at once
//! through lane B's [`SketchFeature::apply`] / [`SketchFeature::edit_sketch`], so the caller
//! gets the new entity and constraint ids immediately and a refused call changes nothing.
//! [`SketchEditor::commit`] then solves the copy (dimension expressions evaluated against the
//! document's parameters) and, if it solves, issues **one** `Command::EditFeature`: one block,
//! one undo entry. An edit that breaks a sketch that solved before is refused with the
//! solver's diagnosis ([`ScriptError::SketchSolve`]) and nothing is applied.
//!
//! Python-free; `py::sketch` wraps it as `doc.sketches`, `sketch.edit()`.

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Dimension as Dim, Point2, Vec2};
use amg_doc::{
    Command, ComponentId, Design, EntityRef, Expr, ExprSrc, Feature, FeatureBox, FeatureId,
    SketchId,
};
use amg_sketch::build::{self, Built};
use amg_sketch::solve::{
    DependencyGroup, GroupKind, NativeSolver, Residual as _, SolveOptions, SolveReport,
    SolveStatus, SolverBackend, characteristic_length, constraint_residual,
};
use amg_sketch::{
    AngleBranch, ConstraintId, ConstraintKind, Dimension, DimensionKind, EditResult, End, EntityId,
    EntityKind, HvTarget, ParamFlags, Quantity, Side, Sketch, SketchError, TangentKind,
};

pub use amg_features::sketch::{PlaneInput, SketchEdit, SketchFeature};

use crate::ScriptError;
use crate::host::ScriptDoc;

/// The `AddFeature` command of a new, empty sketch on `plane` in component `context`.
pub fn new_command(plane: PlaneInput, context: ComponentId, name: Option<String>) -> Command {
    Command::AddFeature {
        at: None,
        feature: FeatureBox::new(SketchFeature::new(plane)),
        context,
        name,
    }
}

/// The sketch feature `id` of `design` and its shared definition.
///
/// # Errors
/// [`ScriptError::NotFound`] if there is no such feature or it is not a sketch.
pub fn sketch_feature(
    design: &Design,
    id: FeatureId,
) -> Result<(&SketchFeature, &Arc<dyn Feature>), ScriptError> {
    let not_found = || ScriptError::NotFound {
        what: "sketch",
        name: format!("#{}", id.0),
    };
    let (_, node) = design.timeline().node(id).ok_or_else(not_found)?;
    let f = node
        .feature
        .downcast_ref::<SketchFeature>()
        .ok_or_else(not_found)?;
    Ok((f, &node.feature.0))
}

/// A point argument: a new point at a position, or an existing point entity.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum PointArg {
    /// A new point, mm.
    At(Point2),
    /// An existing point entity.
    Entity(EntityId),
}

/// Why a sketch edit does not solve: the solver's report, readable.
#[derive(Clone, Debug)]
pub struct SketchDiagnosis {
    /// `Inconsistent`, `DidNotConverge` or `ConvergedRedundant`.
    pub status: SolveStatus,
    /// One line naming the status, the dependency groups and the unsatisfied constraints.
    pub message: String,
    /// Constraints whose residual is above the tolerance.
    pub unsatisfied: Vec<ConstraintId>,
    /// Dependency groups (conflicting or redundant constraint sets).
    pub groups: Vec<DependencyGroup>,
    /// Largest residual, mm.
    pub max_residual: f64,
}

impl SketchDiagnosis {
    fn new(sketch: &Sketch, report: &SolveReport) -> SketchDiagnosis {
        let name = |c: &ConstraintId| match sketch.constraint(*c) {
            Some(k) => format!("c{} ({})", c.0, k.kind.name()),
            None => format!("c{}", c.0),
        };
        let list = |cs: &[ConstraintId]| cs.iter().map(name).collect::<Vec<_>>().join(", ");
        let groups = report
            .diagnosis
            .as_ref()
            .map(|d| d.groups.clone())
            .unwrap_or_default();
        let mut message = match report.status {
            SolveStatus::ConvergedRedundant => {
                "the edit over-constrains the sketch (redundant constraints)".to_owned()
            }
            SolveStatus::Inconsistent => "the edit makes the sketch's constraints contradict \
                                          each other"
                .to_owned(),
            _ => "the sketch does not solve after the edit".to_owned(),
        };
        for g in &groups {
            let kind = match g.kind {
                GroupKind::Conflicting => "conflicting",
                GroupKind::Redundant => "redundant",
                GroupKind::DegenerateConfiguration => "degenerate at this configuration",
            };
            message.push_str(&format!("; {kind}: {}", list(&g.constraints)));
        }
        if !report.unsatisfied.is_empty() {
            message.push_str(&format!(
                "; unsatisfied: {} (residual {:.3e} mm)",
                list(&report.unsatisfied),
                report.max_residual
            ));
        }
        message.push_str("; the sketch is unchanged");
        SketchDiagnosis {
            status: report.status,
            message,
            unsatisfied: report.unsatisfied.clone(),
            groups,
            max_residual: report.max_residual,
        }
    }
}

/// What [`SketchEditor::commit`] did.
#[derive(Clone, Debug)]
pub struct CommitReport {
    /// False if the block made no change (no command, no undo entry).
    pub committed: bool,
    /// Status of the solve of the edited sketch.
    pub status: Option<SolveStatus>,
    /// Time spent solving (the check, and the previous state's solve after a failure), ms.
    pub solve_ms: f64,
    /// Time of the whole commit, solve included, ms.
    pub commit_ms: f64,
    /// Calls that changed the working copy.
    pub edits: usize,
    /// Entities and constraints of the committed sketch.
    pub entities: usize,
    /// See `entities`.
    pub constraints: usize,
}

/// One edit block on a sketch feature (see the module docs).
#[derive(Debug)]
pub struct SketchEditor {
    id: FeatureId,
    /// The definition the block started from (identity check at commit).
    base: Arc<dyn Feature>,
    work: SketchFeature,
    edits: usize,
}

impl SketchEditor {
    /// Opens a block on sketch `id` of `design`.
    ///
    /// # Errors
    /// [`ScriptError::NotFound`] if `id` is not a sketch.
    pub fn open(design: &Design, id: FeatureId) -> Result<SketchEditor, ScriptError> {
        let (f, base) = sketch_feature(design, id)?;
        Ok(SketchEditor {
            id,
            base: Arc::clone(base),
            work: f.clone(),
            edits: 0,
        })
    }

    /// The sketch feature being edited.
    pub fn feature_id(&self) -> FeatureId {
        self.id
    }

    /// The working copy.
    pub fn feature(&self) -> &SketchFeature {
        &self.work
    }

    /// The working copy's sketch.
    pub fn sketch(&self) -> &Sketch {
        &self.work.sketch
    }

    /// Calls that changed the working copy so far.
    pub fn edits(&self) -> usize {
        self.edits
    }

    /// Applies one lane-B edit to the working copy ([`SketchFeature::apply`]).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`]; the working copy is unchanged.
    pub fn apply(&mut self, edit: SketchEdit) -> Result<EditResult, ScriptError> {
        let r = self.work.apply(edit)?;
        self.edits += 1;
        Ok(r)
    }

    /// Runs an `amg_sketch` builder on the working copy ([`SketchFeature::edit_sketch`]);
    /// with `construction` its curves become construction geometry.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`]; the working copy is unchanged.
    pub fn build(
        &mut self,
        construction: bool,
        f: impl FnOnce(&mut Sketch) -> Result<Built, SketchError>,
    ) -> Result<Built, ScriptError> {
        let built = self.work.edit_sketch(|s| {
            let built = f(s)?;
            if construction {
                set_curves_construction(s, &built.entities)?;
            }
            Ok(built)
        })?;
        self.edits += 1;
        Ok(built)
    }

    /// A free point.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] for a non-finite position.
    pub fn point(&mut self, at: Point2, construction: bool) -> Result<EntityId, ScriptError> {
        let built = self.build(false, |s| {
            let p = s.add_point(at)?;
            if construction {
                s.set_construction(p, true)?;
            }
            Ok(one(p))
        })?;
        Ok(built.entities[0])
    }

    /// A line between two points (new ones or existing point entities). The new end points
    /// come first in [`Built::entities`], the line last.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`]: unknown or non-point entity, zero length, non-finite values.
    pub fn line(
        &mut self,
        a: PointArg,
        b: PointArg,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        self.build(construction, |s| {
            let mut built = Built::default();
            let id = match (a, b) {
                (PointArg::At(a), PointArg::At(b)) => {
                    let l = s.add_line(a, b)?;
                    if let Some(EntityKind::Line { start, end }) = s.entity(l).map(|e| &e.kind) {
                        built.entities.extend([*start, *end]);
                    }
                    l
                }
                _ => {
                    let pa = point_entity(s, a, &mut built)?;
                    let pb = point_entity(s, b, &mut built)?;
                    s.add_line_between(pa, pb)?
                }
            };
            built.entities.push(id);
            Ok(built)
        })
    }

    /// A circle about a centre (a new point or an existing point entity). The new centre (if
    /// any) comes first in [`Built::entities`], the circle last.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`]: radius not positive, unknown centre entity, ...
    pub fn circle(
        &mut self,
        center: PointArg,
        radius: f64,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        self.build(construction, |s| {
            let mut built = Built::default();
            let id = match center {
                PointArg::At(c) => {
                    let id = s.add_circle(c, radius)?;
                    if let Some(EntityKind::Circle { center, .. }) = s.entity(id).map(|e| &e.kind) {
                        built.entities.push(*center);
                    }
                    id
                }
                PointArg::Entity(c) => {
                    expect_point(s, c)?;
                    if !(radius.is_finite() && radius > 0.0) {
                        return Err(SketchError::InvalidValue {
                            what: "circle radius",
                            value: radius,
                        });
                    }
                    let r = s.alloc_param(radius, ParamFlags::default())?;
                    s.add_entity(
                        EntityKind::Circle {
                            center: c,
                            radius: r,
                        },
                        false,
                        amg_sketch::EntityOrigin::User,
                    )?
                }
            };
            built.entities.push(id);
            Ok(built)
        })
    }

    /// Arc from `a` through `through` to `b` (SK-21 `arc_3pt`: centre, start, end, arc).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] if the points are collinear or coincide.
    pub fn arc_3pt(
        &mut self,
        a: Point2,
        through: Point2,
        b: Point2,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        self.build(construction, |s| build::arc_3pt(s, a, through, b))
    }

    /// Axis-aligned rectangle from two opposite corners (SK-21 `rectangle_2pt`: 4 points,
    /// 4 lines `a → (b.x, a.y) → b → (a.x, b.y)`, H/V constraints).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] for a zero width or height.
    pub fn rectangle(
        &mut self,
        a: Point2,
        b: Point2,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        self.build(construction, |s| build::rectangle_2pt(s, a, b))
    }

    /// Axis-aligned rectangle of `width` × `height` about `center` (SK-21
    /// `rectangle_center`: corners, lines, H/V, a construction diagonal and the centre point,
    /// the last entity, at its midpoint).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] for a zero width or height.
    pub fn center_rectangle(
        &mut self,
        center: Point2,
        width: f64,
        height: f64,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        let corner = center + Vec2::new(width / 2.0, height / 2.0);
        self.build(construction, |s| build::rectangle_center(s, center, corner))
    }

    /// Regular polygon with `sides` sides about `center`, the first vertex (inscribed) or
    /// first side midpoint (circumscribed) at `center + (radius, 0)` (SK-21 `polygon`).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] for fewer than 3 sides or a zero radius.
    pub fn polygon(
        &mut self,
        center: Point2,
        radius: f64,
        sides: u32,
        inscribed: bool,
        construction: bool,
    ) -> Result<Built, ScriptError> {
        let vertex = center + Vec2::new(radius, 0.0);
        self.build(construction, |s| {
            build::polygon(s, center, vertex, sides, inscribed)
        })
    }

    /// Adds a geometric constraint (not a dimension: see [`SketchEditor::dimension`]).
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] if the constraint does not apply to its entities.
    pub fn constraint(&mut self, kind: ConstraintKind) -> Result<ConstraintId, ScriptError> {
        if matches!(kind, ConstraintKind::Dimension(_)) {
            return Err(ScriptError::Field {
                field: "kind".to_owned(),
                msg: "use dimension() for dimensions".to_owned(),
            });
        }
        let r = self.apply(SketchEdit::AddConstraint { kind, expr: None })?;
        first_constraint(&r)
    }

    /// Adds a driving dimension whose value is `expr` (or the current measured value when
    /// `None`). A signed kind (distances, angles) is oriented so the current value is
    /// positive, as the dimension tool does.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] if the kind does not apply to its entities.
    pub fn dimension(
        &mut self,
        kind: DimensionKind,
        expr: Option<Expr>,
    ) -> Result<ConstraintId, ScriptError> {
        let s = &self.work.sketch;
        let (kind, value) = oriented(s, kind)?;
        let expr = expr.unwrap_or_else(|| literal(value, kind.quantity()));
        let r = self.apply(SketchEdit::AddConstraint {
            kind: ConstraintKind::Dimension(Dimension {
                kind,
                value,
                driving: true,
                label_pos: Point2::new(0.0, 0.0),
            }),
            expr: Some(expr),
        })?;
        first_constraint(&r)
    }

    /// Replaces the value expression of a driving dimension.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] if `id` is not a dimension.
    pub fn set_dimension(&mut self, id: ConstraintId, expr: Expr) -> Result<(), ScriptError> {
        self.apply(SketchEdit::SetDimension { id, expr })?;
        Ok(())
    }

    /// Marks an entity as construction geometry, or not.
    ///
    /// # Errors
    /// [`ScriptError::Sketch`] for an unknown entity.
    pub fn set_construction(&mut self, id: EntityId, on: bool) -> Result<(), ScriptError> {
        self.apply(SketchEdit::SetConstruction { id, on })?;
        Ok(())
    }

    /// Solves the working copy with its dimension expressions evaluated against `design`'s
    /// parameters (as the feature's recompute does; projections keep their stored geometry).
    ///
    /// # Errors
    /// [`ScriptError::Field`] for a dimension expression that does not evaluate.
    pub fn solve(&self, design: &Design) -> Result<(Sketch, SolveReport), ScriptError> {
        solve_feature(design, &self.work)
    }

    /// Ends the block: solves the working copy and, if it changed and solves, applies it as
    /// one `EditFeature` labelled `label` (one undo entry, or part of an open undo group).
    ///
    /// The working copy is refused if it does not solve cleanly (`Converged`) while the sketch
    /// solved cleanly before the block; a sketch that was already broken may be edited. The
    /// solved values become the stored geometry (the next recompute's warm start).
    ///
    /// # Errors
    /// [`ScriptError::SketchSolve`] with the solver's diagnosis, [`ScriptError::Field`] if the
    /// sketch was changed by another command since the block opened or a dimension expression
    /// does not evaluate, [`ScriptError::Command`]. On error nothing is applied.
    pub fn commit(mut self, doc: &mut ScriptDoc, label: &str) -> Result<CommitReport, ScriptError> {
        let t0 = Instant::now();
        let mut report = CommitReport {
            committed: false,
            status: None,
            solve_ms: 0.0,
            commit_ms: 0.0,
            edits: self.edits,
            entities: self.work.sketch.entities().count(),
            constraints: self.work.sketch.constraints().count(),
        };
        if self.edits == 0 {
            report.commit_ms = ms(t0);
            return Ok(report);
        }
        let design = doc.document().design();
        let (_, now) = sketch_feature(design, self.id)?;
        if !Arc::ptr_eq(now, &self.base) {
            return Err(ScriptError::Field {
                field: "sketch".to_owned(),
                msg: "the sketch was changed by another command while the edit block was open"
                    .to_owned(),
            });
        }
        let ts = Instant::now();
        let (solved, rep) = self.solve(design)?;
        report.status = Some(rep.status);
        if rep.status != SolveStatus::Converged {
            let before = self
                .base
                .as_any()
                .downcast_ref::<SketchFeature>()
                .map(|f| solve_feature(design, f));
            let was_clean = match before {
                Some(Ok((_, b))) => b.status == SolveStatus::Converged,
                _ => true,
            };
            report.solve_ms = ms(ts);
            if was_clean {
                return Err(ScriptError::SketchSolve(Box::new(SketchDiagnosis::new(
                    &solved, &rep,
                ))));
            }
        } else {
            report.solve_ms = ms(ts);
            self.work.sketch = solved;
        }
        doc.apply(
            label,
            vec![Command::EditFeature {
                id: self.id,
                feature: FeatureBox::new(self.work),
            }],
        )?;
        report.committed = true;
        report.commit_ms = ms(t0);
        Ok(report)
    }
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn one(id: EntityId) -> Built {
    Built {
        entities: vec![id],
        constraints: Vec::new(),
    }
}

fn first_constraint(r: &EditResult) -> Result<ConstraintId, ScriptError> {
    r.constraints_added
        .first()
        .copied()
        .ok_or(ScriptError::Sketch(SketchError::NotApplicable(
            "the constraint was not added",
        )))
}

fn set_curves_construction(s: &mut Sketch, ids: &[EntityId]) -> Result<(), SketchError> {
    for &id in ids {
        if s.entity(id)
            .is_some_and(|e| !matches!(e.kind, EntityKind::Point { .. }))
        {
            s.set_construction(id, true)?;
        }
    }
    Ok(())
}

fn expect_point(s: &Sketch, id: EntityId) -> Result<(), SketchError> {
    match s.entity(id).map(|e| &e.kind) {
        Some(EntityKind::Point { .. }) => Ok(()),
        Some(k) => Err(SketchError::WrongEntityKind {
            entity: id,
            expected: "point",
            found: k.name(),
        }),
        None => Err(SketchError::UnknownEntity(id)),
    }
}

fn point_entity(s: &mut Sketch, p: PointArg, built: &mut Built) -> Result<EntityId, SketchError> {
    match p {
        PointArg::At(at) => {
            let id = s.add_point(at)?;
            built.entities.push(id);
            Ok(id)
        }
        PointArg::Entity(id) => {
            expect_point(s, id)?;
            Ok(id)
        }
    }
}

/// Solves `f`'s sketch with its dimension expressions evaluated against `design`.
fn solve_feature(design: &Design, f: &SketchFeature) -> Result<(Sketch, SolveReport), ScriptError> {
    let mut s = f.sketch.clone();
    let units = &design.meta().default_units;
    for (id, expr) in &f.dims {
        let Some(q) = s
            .constraint(*id)
            .and_then(|c| c.kind.as_dimension())
            .map(|d| d.kind.quantity())
        else {
            continue;
        };
        let dim = quantity_dim(q);
        let v = design
            .params()
            .resolve(expr, dim, units)
            .map_err(|e| ScriptError::Field {
                field: format!("dimension c{}", id.0),
                msg: e.to_string(),
            })?
            .value;
        s.set_dimension_value(*id, v)?;
    }
    let report = NativeSolver::new().solve(&mut s, &SolveOptions::default(), &|| false);
    if report.status.is_converged() {
        for (id, v) in &report.driven {
            // A measured value outside the dimension's input domain is only displayed.
            let _ = s.set_dimension_value(*id, *v);
        }
    }
    Ok((s, report))
}

/// The S01 dimension of a sketch quantity.
pub fn quantity_dim(q: Quantity) -> Dim {
    match q {
        Quantity::Length => Dim::LENGTH,
        Quantity::Angle => Dim::ANGLE,
    }
}

/// A literal expression of `value` in the internal unit (mm or rad), exact (`f64` display
/// round-trips).
pub fn literal(value: f64, q: Quantity) -> Expr {
    let unit = match q {
        Quantity::Length => "mm",
        Quantity::Angle => "rad",
    };
    Expr::Inline(ExprSrc(format!("{value} {unit}")))
}

/// The DOF of `sketch` at its current values (SK-04 total DOF; 0: fully constrained).
pub fn dof(sketch: &Sketch) -> Option<u32> {
    let mut s = sketch.clone();
    let opts = SolveOptions {
        dof: amg_sketch::solve::DofAnalysis::Total,
        ..SolveOptions::default()
    };
    NativeSolver::new()
        .solve(&mut s, &opts, &|| false)
        .dof
        .map(|d| d.dof)
}

/// The persistent reference of sketch entity `e` (`SketchPoint` or `SketchCurve`).
pub fn entity_ref(sketch_feature: FeatureId, sketch: &Sketch, e: EntityId) -> EntityRef {
    let key = amg_doc::stub::SketchEntityKey(u64::from(e.0));
    let sketch_id = SketchId(sketch_feature);
    match sketch.entity(e).map(|e| &e.kind) {
        Some(EntityKind::Point { .. }) => EntityRef::SketchPoint {
            sketch: sketch_id,
            point: key,
        },
        _ => EntityRef::SketchCurve {
            sketch: sketch_id,
            curve: key,
        },
    }
}

/// The persistent reference of profile `p` of sketch `sketch_feature` (with its geometric
/// fallback, as the profile picker makes it).
pub fn profile_ref(sketch_feature: FeatureId, p: &amg_sketch::Profile) -> EntityRef {
    EntityRef::Profile {
        sketch: SketchId(sketch_feature),
        profile: amg_doc::stub::ProfileKey(p.id.0),
        fingerprint: Some(amg_doc::naming::ProfileFp(p.fingerprint.clone())),
    }
}

// ---- Names to constraint and dimension kinds (used by Python) ------------------------------

fn bad(field: &str, msg: impl Into<String>) -> ScriptError {
    ScriptError::Field {
        field: field.to_owned(),
        msg: msg.into(),
    }
}

fn kind_of(s: &Sketch, id: EntityId) -> Result<&EntityKind, ScriptError> {
    s.entity(id)
        .map(|e| &e.kind)
        .ok_or(ScriptError::Sketch(SketchError::UnknownEntity(id)))
}

fn is_point(s: &Sketch, id: EntityId) -> bool {
    matches!(
        s.entity(id).map(|e| &e.kind),
        Some(EntityKind::Point { .. })
    )
}

/// The constraint names [`constraint_kind`] takes.
pub const CONSTRAINT_KINDS: &[&str] = &[
    "coincident",
    "point_on",
    "midpoint",
    "horizontal",
    "vertical",
    "parallel",
    "perpendicular",
    "collinear",
    "tangent",
    "concentric",
    "equal",
    "symmetric",
    "fix",
];

/// The constraint `name` (one of [`CONSTRAINT_KINDS`]; case, spaces and dashes ignored;
/// `"point_on_curve"` and `"on"` also mean `"point_on"`) on `ents`, with the variant details
/// (horizontal of a line or of two points, which tangency) taken from the current geometry.
///
/// # Errors
/// [`ScriptError::Field`] for an unknown name or a wrong number or kind of entities.
pub fn constraint_kind(
    s: &Sketch,
    name: &str,
    ents: &[EntityId],
) -> Result<ConstraintKind, ScriptError> {
    let n = name.trim().to_ascii_lowercase().replace([' ', '-'], "_");
    let count = |want: usize| -> Result<(), ScriptError> {
        if ents.len() == want {
            Ok(())
        } else {
            Err(bad(
                "entities",
                format!("`{n}` takes {want} entities, got {}", ents.len()),
            ))
        }
    };
    for &e in ents {
        kind_of(s, e)?;
    }
    let pair =
        |f: fn(EntityId, EntityId) -> ConstraintKind| -> Result<ConstraintKind, ScriptError> {
            count(2)?;
            Ok(f(ents[0], ents[1]))
        };
    Ok(match n.as_str() {
        "coincident" => pair(|a, b| ConstraintKind::Coincident { a, b })?,
        "point_on" | "point_on_curve" | "on" => {
            count(2)?;
            let (point, curve) = if is_point(s, ents[0]) {
                (ents[0], ents[1])
            } else {
                (ents[1], ents[0])
            };
            ConstraintKind::PointOnCurve { point, curve }
        }
        "midpoint" => {
            count(2)?;
            let (point, line) = if is_point(s, ents[0]) {
                (ents[0], ents[1])
            } else {
                (ents[1], ents[0])
            };
            ConstraintKind::Midpoint { point, line }
        }
        "horizontal" | "vertical" => {
            let target = match ents {
                [l] => HvTarget::Line(*l),
                [a, b] => HvTarget::Points(*a, *b),
                _ => {
                    return Err(bad("entities", format!("`{n}` takes a line or two points")));
                }
            };
            if n == "horizontal" {
                ConstraintKind::Horizontal(target)
            } else {
                ConstraintKind::Vertical(target)
            }
        }
        "parallel" => pair(|a, b| ConstraintKind::Parallel { a, b })?,
        "perpendicular" => pair(|a, b| ConstraintKind::Perpendicular { a, b })?,
        "collinear" => pair(|a, b| ConstraintKind::Collinear { a, b })?,
        "concentric" => pair(|a, b| ConstraintKind::Concentric { a, b })?,
        "equal" => pair(|a, b| ConstraintKind::Equal { a, b })?,
        "tangent" => {
            count(2)?;
            ConstraintKind::Tangent {
                a: ents[0],
                b: ents[1],
                kind: tangency(s, ents[0], ents[1])?,
            }
        }
        "symmetric" => {
            count(3)?;
            ConstraintKind::Symmetric {
                a: ents[0],
                b: ents[1],
                axis: ents[2],
            }
        }
        "fix" => {
            count(1)?;
            ConstraintKind::Fix { entity: ents[0] }
        }
        _ => {
            return Err(bad(
                "kind",
                format!(
                    "`{name}` is not a constraint; use one of {}",
                    CONSTRAINT_KINDS.join(", ")
                ),
            ));
        }
    })
}

/// Shared end of two curves with end points, if they use the same point entity.
fn shared_end(s: &Sketch, a: EntityId, b: EntityId) -> Option<(End, End, EntityId)> {
    let ka = s.entity(a)?;
    let kb = s.entity(b)?;
    for ea in [End::Start, End::End] {
        for eb in [End::Start, End::End] {
            let (Some(pa), Some(pb)) = (ka.kind.endpoint(ea), kb.kind.endpoint(eb)) else {
                continue;
            };
            if pa == pb {
                return Some((ea, eb, pa));
            }
        }
    }
    None
}

/// Direction of travel of a line or arc at point entity `at` (one of its ends).
fn travel(s: &Sketch, id: EntityId, at: Point2) -> Option<Vec2> {
    match s.entity(id)?.kind {
        EntityKind::Line { start, end } => Some(s.point(end)? - s.point(start)?),
        EntityKind::Arc { center, .. } => {
            let r = at - s.point(center)?;
            Some(Vec2::new(-r.y, r.x))
        }
        _ => None,
    }
}

/// Centre and radius of a circle or arc.
fn round(s: &Sketch, id: EntityId) -> Option<(Point2, f64)> {
    match s.entity(id)?.kind {
        EntityKind::Circle { center, radius } => Some((s.point(center)?, s.params().get(radius))),
        EntityKind::Arc { center, start, .. } => {
            let c = s.point(center)?;
            Some((c, c.distance(s.point(start)?)))
        }
        _ => None,
    }
}

/// Which tangency of `a` and `b` the current geometry is closest to.
fn tangency(s: &Sketch, a: EntityId, b: EntityId) -> Result<TangentKind, ScriptError> {
    let line = |id| matches!(s.entity(id).map(|e| &e.kind), Some(EntityKind::Line { .. }));
    if !(line(a) && line(b))
        && let Some((a_end, b_end, p)) = shared_end(s, a, b)
    {
        let at = s.point(p).unwrap_or(Point2::new(0.0, 0.0));
        let reversed = match (travel(s, a, at), travel(s, b, at)) {
            (Some(ta), Some(tb)) => {
                // Arriving at the end of `a` and leaving from the start of `b` keeps the
                // direction; the residual compares the curves' own directions of travel.
                ta.dot(tb) < 0.0
            }
            _ => false,
        };
        return Ok(TangentKind::AtEndpoint {
            a_end,
            b_end,
            reversed,
        });
    }
    let line_round = |l: EntityId, c: EntityId| -> Option<TangentKind> {
        let EntityKind::Line { start, end } = s.entity(l)?.kind else {
            return None;
        };
        let (p0, p1) = (s.point(start)?, s.point(end)?);
        let (center, _) = round(s, c)?;
        let d = p1 - p0;
        let side = d.perp_dot(center - p0);
        Some(if side >= 0.0 {
            TangentKind::External
        } else {
            TangentKind::Internal
        })
    };
    if line(a)
        && let Some(k) = line_round(a, b)
    {
        return Ok(k);
    }
    if line(b)
        && let Some(k) = line_round(b, a)
    {
        return Ok(k);
    }
    if let (Some((c1, r1)), Some((c2, r2))) = (round(s, a), round(s, b)) {
        let d = c1.distance(c2);
        return Ok(if (d - (r1 + r2)).abs() <= (d - (r1 - r2).abs()).abs() {
            TangentKind::External
        } else {
            TangentKind::Internal
        });
    }
    Err(bad(
        "entities",
        "tangent takes a line and a circle or arc, two circles or arcs, or two curves sharing an \
         end point",
    ))
}

/// The dimension names [`dimension_kind`] takes.
pub const DIMENSION_KINDS: &[&str] = &[
    "distance",
    "horizontal",
    "vertical",
    "length",
    "angle",
    "radius",
    "diameter",
    "arc_length",
    "major",
    "minor",
];

/// The dimension of entity `a` (with `b`, for distances and angles): `kind` names it (one of
/// [`DIMENSION_KINDS`]), or it is chosen like the dimension tool does: a line's length, a
/// circle's diameter, an arc's radius, an ellipse's major radius; for two entities the
/// distance (to the centre of a circle or arc), or the angle of two non-parallel lines.
///
/// # Errors
/// [`ScriptError::Field`] for an unknown kind or entities it does not apply to.
pub fn dimension_kind(
    s: &Sketch,
    kind: Option<&str>,
    a: EntityId,
    b: Option<EntityId>,
) -> Result<DimensionKind, ScriptError> {
    let ka = kind_of(s, a)?.clone();
    let kb = b.map(|b| kind_of(s, b).cloned()).transpose()?;
    let side = Side::Positive;
    let k = kind.map(|k| k.trim().to_ascii_lowercase().replace([' ', '-'], "_"));
    let center_of = |id: EntityId, k: &EntityKind| match k {
        EntityKind::Circle { center, .. } | EntityKind::Arc { center, .. } => *center,
        _ => id,
    };
    match (k.as_deref(), b, kb) {
        (None, None, None) => match ka {
            EntityKind::Line { .. } => Ok(DimensionKind::Length { line: a }),
            EntityKind::Circle { .. } => Ok(DimensionKind::Diameter { curve: a }),
            EntityKind::Arc { .. } => Ok(DimensionKind::Radius { curve: a }),
            EntityKind::Ellipse { .. } | EntityKind::EllipticArc { .. } => {
                Ok(DimensionKind::EllipseMajor { ellipse: a })
            }
            ref other => Err(bad(
                "entity",
                format!(
                    "a {} alone can't be dimensioned; give `to` (a second entity)",
                    other.name()
                ),
            )),
        },
        (Some("length"), None, _) => Ok(DimensionKind::Length { line: a }),
        (Some("radius"), None, _) => Ok(DimensionKind::Radius { curve: a }),
        (Some("diameter"), None, _) => Ok(DimensionKind::Diameter { curve: a }),
        (Some("arc_length"), None, _) => Ok(DimensionKind::ArcLength { arc: a }),
        (Some("major"), None, _) => Ok(DimensionKind::EllipseMajor { ellipse: a }),
        (Some("minor"), None, _) => Ok(DimensionKind::EllipseMinor { ellipse: a }),
        (Some(h @ ("horizontal" | "vertical")), None, _) => {
            // A line's horizontal or vertical extent.
            let EntityKind::Line { start, end } = ka else {
                return Err(bad(
                    "to",
                    format!("a `{h}` distance needs two points or a line"),
                ));
            };
            Ok(if h == "horizontal" {
                DimensionKind::HorizontalDistance {
                    a: start,
                    b: end,
                    side,
                }
            } else {
                DimensionKind::VerticalDistance {
                    a: start,
                    b: end,
                    side,
                }
            })
        }
        (Some(h @ ("horizontal" | "vertical")), Some(b), Some(kb)) => {
            let (pa, pb) = (center_of(a, &ka), center_of(b, &kb));
            Ok(if h == "horizontal" {
                DimensionKind::HorizontalDistance { a: pa, b: pb, side }
            } else {
                DimensionKind::VerticalDistance { a: pa, b: pb, side }
            })
        }
        (Some("angle"), Some(b), _) => Ok(DimensionKind::Angle {
            a,
            b,
            branch: AngleBranch {
                reverse_a: false,
                reverse_b: false,
            },
        }),
        (None | Some("distance"), Some(b), Some(kb)) => {
            let line = |k: &EntityKind| matches!(k, EntityKind::Line { .. });
            if k.is_none() && line(&ka) && line(&kb) && !parallel(s, a, b) {
                return Ok(DimensionKind::Angle {
                    a,
                    b,
                    branch: AngleBranch {
                        reverse_a: false,
                        reverse_b: false,
                    },
                });
            }
            let (pa, pb) = (center_of(a, &ka), center_of(b, &kb));
            Ok(DimensionKind::Distance { a: pa, b: pb, side })
        }
        (Some(other), _, _) if !DIMENSION_KINDS.contains(&other) => Err(bad(
            "kind",
            format!(
                "`{other}` is not a dimension kind; use one of {}",
                DIMENSION_KINDS.join(", ")
            ),
        )),
        (Some(other), None, _) => Err(bad(
            "to",
            format!("a `{other}` dimension needs a second entity (`to`)"),
        )),
        (Some(other), Some(_), _) => {
            Err(bad("to", format!("a `{other}` dimension takes one entity")))
        }
        (None, _, _) => Err(bad("to", "unknown second entity")),
    }
}

fn parallel(s: &Sketch, a: EntityId, b: EntityId) -> bool {
    let dir = |l: EntityId| match s.entity(l).map(|e| &e.kind) {
        Some(EntityKind::Line { start, end }) => Some(s.point(*end)? - s.point(*start)?),
        _ => None,
    };
    match (dir(a), dir(b)) {
        (Some(u), Some(w)) => u.perp_dot(w).abs() <= 1e-9 * u.length() * w.length(),
        _ => false,
    }
}

/// The current value of `kind` on `s` (mm or rad, signed as the SK-02 residual measures it).
fn measure(s: &Sketch, kind: &DimensionKind) -> Result<f64, ScriptError> {
    let k = ConstraintKind::Dimension(Dimension {
        kind: kind.clone(),
        value: 0.0,
        driving: true,
        label_pos: Point2::new(0.0, 0.0),
    });
    let lc = characteristic_length(s);
    let r = constraint_residual(s, &k, lc)?.ok_or(ScriptError::Sketch(
        SketchError::NotApplicable("the dimension has no equation"),
    ))?;
    let mut v = vec![0.0; r.rows()];
    r.eval(s.params().as_slice(), &mut v);
    let m = v.first().copied().unwrap_or(0.0);
    Ok(match kind.quantity() {
        Quantity::Angle => m / lc,
        Quantity::Length => m,
    })
}

fn flip(side: Side) -> Side {
    match side {
        Side::Positive => Side::Negative,
        Side::Negative => Side::Positive,
    }
}

/// `kind` with the side (distances) or line order (angles) that gives a positive value, and
/// that value.
fn oriented(s: &Sketch, kind: DimensionKind) -> Result<(DimensionKind, f64), ScriptError> {
    let v = measure(s, &kind)?;
    if v >= 0.0 {
        return Ok((kind, v));
    }
    let other = match kind {
        DimensionKind::Distance { a, b, side } => DimensionKind::Distance {
            a,
            b,
            side: flip(side),
        },
        DimensionKind::HorizontalDistance { a, b, side } => DimensionKind::HorizontalDistance {
            a,
            b,
            side: flip(side),
        },
        DimensionKind::VerticalDistance { a, b, side } => DimensionKind::VerticalDistance {
            a,
            b,
            side: flip(side),
        },
        DimensionKind::Angle { a, b, branch } => DimensionKind::Angle {
            a: b,
            b: a,
            branch: AngleBranch {
                reverse_a: branch.reverse_b,
                reverse_b: branch.reverse_a,
            },
        },
        k => return Ok((k, v)),
    };
    let w = measure(s, &other)?;
    Ok((other, w))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sketch() -> Sketch {
        Sketch::new(amg_core::Plane::XY)
    }

    #[test]
    fn constraint_names_and_entity_counts() {
        let mut s = sketch();
        let l = s
            .add_line(Point2::new(0.0, 0.0), Point2::new(10.0, 1.0))
            .unwrap();
        let p = s.add_point(Point2::new(3.0, 3.0)).unwrap();
        assert!(matches!(
            constraint_kind(&s, "Horizontal", &[l]).unwrap(),
            ConstraintKind::Horizontal(HvTarget::Line(_))
        ));
        assert!(matches!(
            constraint_kind(&s, "point-on", &[l, p]).unwrap(),
            ConstraintKind::PointOnCurve { point, curve } if point == p && curve == l
        ));
        let e = constraint_kind(&s, "parallel", &[l]).unwrap_err();
        assert!(e.to_string().contains("takes 2 entities"), "{e}");
        let e = constraint_kind(&s, "glue", &[l]).unwrap_err();
        assert!(e.to_string().contains("coincident"), "{e}");
    }

    #[test]
    fn tangency_follows_the_geometry() {
        let mut s = sketch();
        let l = s
            .add_line(Point2::new(0.0, 0.0), Point2::new(10.0, 0.0))
            .unwrap();
        let above = s.add_circle(Point2::new(5.0, 2.0), 2.0).unwrap();
        let below = s.add_circle(Point2::new(5.0, -2.0), 2.0).unwrap();
        assert_eq!(tangency(&s, l, above).unwrap(), TangentKind::External);
        assert_eq!(tangency(&s, below, l).unwrap(), TangentKind::Internal);
        let inner = s.add_circle(Point2::new(5.0, 2.5), 0.5).unwrap();
        assert_eq!(tangency(&s, above, inner).unwrap(), TangentKind::Internal);
    }

    #[test]
    fn dimensions_default_like_the_tool_and_orient_positive() {
        let mut s = sketch();
        let l = s
            .add_line(Point2::new(0.0, 0.0), Point2::new(10.0, 0.0))
            .unwrap();
        let c = s.add_circle(Point2::new(5.0, 5.0), 2.0).unwrap();
        assert!(matches!(
            dimension_kind(&s, None, l, None).unwrap(),
            DimensionKind::Length { .. }
        ));
        assert!(matches!(
            dimension_kind(&s, None, c, None).unwrap(),
            DimensionKind::Diameter { .. }
        ));
        let EntityKind::Line { start: a, end: b } = s.entity(l).unwrap().kind else {
            panic!("line");
        };
        let k = dimension_kind(&s, Some("horizontal"), b, Some(a)).unwrap();
        let (_, v) = oriented(&s, k).unwrap();
        assert!((v - 10.0).abs() < 1e-12, "{v}");
        let (_, d) = oriented(&s, DimensionKind::Diameter { curve: c }).unwrap();
        assert!((d - 4.0).abs() < 1e-12);
        assert!(dimension_kind(&s, Some("bogus"), l, None).is_err());
        assert!(dimension_kind(&s, Some("angle"), l, None).is_err());
    }

    #[test]
    fn literals_round_trip() {
        let Expr::Inline(src) = literal(0.1 + 0.2, Quantity::Length) else {
            panic!("inline");
        };
        assert_eq!(src.0, "0.30000000000000004 mm");
        let v = amg_doc::ParamTable::default()
            .try_eval(
                src.as_str(),
                Some(Dim::LENGTH),
                &amg_doc::UnitPrefs::default(),
            )
            .unwrap()
            .value;
        assert_eq!(v.to_bits(), (0.1f64 + 0.2).to_bits());
    }
}
