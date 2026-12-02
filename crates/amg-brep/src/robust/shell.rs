//! Shell hardening (S20 KH-22): the shell strategy chain for parts OCCT's `MakeThickSolid`
//! cannot hollow, such as fully filleted boxes (enclosures, housings).
//!
//! OCCT fails such shells in three ways (KH-22 log in S20):
//! 1. **Collapse.** A wall at least as thick as a blend's radius, grown towards its centre of
//!    curvature (a convex blend and an inward wall, a concave blend and an outward one), offsets
//!    the blend to or past that centre. The kernel's collapse check refuses those faces
//!    (`LocalOpFailed { op: "shell" }`, "reaches its centre of curvature"). `filleted_box.step`
//!    (r 1 mm) shelled 1 mm inward is this case: "shell failed on 20 sub-shape(s)" names its 12
//!    edge blends and 8 corner balls.
//! 2. **Tangent opening.** A removed face tangent to blends that stay (the top of a box whose top
//!    edges are filleted): the offset blends never meet the removed face's surface, so OCCT
//!    cannot trim them there. It returns the body unchanged (inward, intersection join) or an
//!    invalid shape (inward with arc join; every outward wall).
//! 3. **Closed offset as a shell.** `MakeOffsetShape` returns the offset of a solid whose edges
//!    are all tangent as a closed shell without a solid; the offset shim now makes it a solid
//!    (`occt_offset.cpp`, `solid_of_closed_offset`), which the cavity below relies on.
//!
//! [`shell`] runs, in this fixed order:
//! 1. [`StrategyId::Direct`]: the kernel's own shell. A result without walls (no
//!    [`OpRole::ShellInner`] face: OCCT gave the body back) is a failed attempt.
//! 2. [`StrategyId::ShellCavity`] ([`cavity`]), walls of one thickness (no per-face thickness):
//!    - the faces whose offset collapses are removed first (`defeature`, the neighbours
//!      extended). For a rolling-ball blend that is exact: the offset of a blend of radius
//!      `r ≤ d` towards its centre is the offset of the sharp corner it rounds (the erosion of a
//!      rounded convex body by `d ≥ r` is the erosion of the sharp one); inward only: an
//!      outward wall thicker than a concave blend still fails with the blend named (S04 SOL-06
//!      Done-when 3);
//!    - the **core** is the closed offset of that body (inward: the cavity's core; outward: the
//!      grown body);
//!    - each removed face's image on the core is swept back along the face's normal (a prism of
//!      a planar face, a thickened slab of a curved one): inward out through the face and past
//!      the part, outward exactly down to the face. The rim at the opening is the image's
//!      outline swept to the face, which is OCCT's own rim wherever the walls meet the removed
//!      face at a right angle;
//!    - inward the result is `part − (core ∪ sweeps)`, outward `core − (part ∪ sweeps)`
//!      (General Fuse booleans, exact and then the policy's fuzzy ladder), with its history
//!      rewritten as a shell's (below).
//!
//! History of a cavity result (operand 0 = the part), as [`BrepKernel::shell`] documents it:
//! the part's faces that stay are `Modified` (or `Kept`); a removed face has no `Modified`
//! relation, and whatever is left of it (a flat rim when `d > r`) and the swept rim faces are
//! `Generated` from it with [`OpRole::Lateral`]; the walls (offset skin) are `Generated` from
//! the face (or the edge, for arc joins) they offset, with [`OpRole::ShellInner`]. A collapsed
//! blend has no wall of its own (its neighbours' walls meet at a sharp edge).

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt::Write as _;

use amg_jobs::JobCtx;

use super::chain::{Chain, Strategy, record_failure};
use super::{RetryPolicy, RobustCtx, RobustError, RobustOutput, StrategyId, Validation};
use crate::capture::{InputRef, KernelOp};
use crate::error::{KResult, KernelError};
use crate::geom::GeomClass;
use crate::history::{InputSub, OpResult, OpRole, Relation, ShapeHistory};
use crate::kernel::BrepKernel;
use crate::opts::{BoolOp, BoolOpts, OffsetJoin, PrismExtent, PrismOpts, ShellOpts, UnifyOpts};
use crate::shape::{FaceId, Shape, SubKind, SubShape};

/// The kernel's collapse-check message (`occt_offset.cpp`): a face whose offset reaches its
/// centre of curvature.
const COLLAPSE: &str = "reaches its centre of curvature";

/// Rounds of "defeature the collapsing faces, offset again" before the cavity gives up (a
/// defeatured body can have new collapsing faces where extended blends meet).
pub const COLLAPSE_ROUNDS: usize = 3;

/// The upper volume bound of an inward shell relative to the part: a result that keeps
/// (almost) the whole volume made no walls.
const MAX_VOLUME_FRACTION: f64 = 1.0 - 1e-9;

/// An inward opening sweep reaches past the part by this fraction of the part's diagonal (at
/// least the wall thickness).
pub const OPENING_MARGIN: f64 = 1e-2;

/// The message of the direct attempt's `OpFailed` when `MakeThickSolid` returned the body
/// unchanged (no `ShellInner` face): the error a failed chain reports when the cavity cannot help
/// either, which callers may match to explain a removed face tangent to faces that stay.
pub const NO_WALLS: &str = "the kernel returned the body unchanged (no walls)";

/// The shell strategy chain (module docs): the direct shell, then [`cavity`] for walls of one
/// thickness. The validation gate requires one closed solid (smaller than `s` for an inward
/// shell); `p.validation` otherwise.
///
/// # Errors
/// The chain's error ([`Chain::fail`]): when every strategy failed, the direct attempt's class,
/// message and kernel error (for a collapse, `LocalOpFailed` naming the collapsing faces);
/// argument errors, cancellation and deadline expiry abort at once. Final failures are dumped
/// through `cx.recorder`.
pub fn shell(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    opts: &ShellOpts,
    p: &RetryPolicy,
    cx: &RobustCtx<'_>,
) -> Result<RobustOutput, RobustError> {
    let ids: Vec<StrategyId> = [StrategyId::Direct, StrategyId::ShellCavity]
        .into_iter()
        .filter(|id| *id == StrategyId::Direct || in_cavity_scope(opts))
        .collect();
    shell_with(k, s, remove, opts, &ids, p, cx)
        .inspect_err(|e| record_failure(cx, &dump_op(remove, opts), &[s], e))
}

/// [`shell`] restricted to `strategies`, in that order (tests and the corpus measurements);
/// nothing is dumped.
///
/// # Errors
/// As [`shell`]; a strategy outside the shell chain is a failed attempt.
pub fn shell_with(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    opts: &ShellOpts,
    strategies: &[StrategyId],
    p: &RetryPolicy,
    cx: &RobustCtx<'_>,
) -> Result<RobustOutput, RobustError> {
    let validation = gate(s, opts, p);
    let chain = Chain::new(k, "shell", p, cx);
    chain.run(
        strategies
            .iter()
            .map(|id| strategy(k, s, remove, opts, p, &validation, *id)),
    )
}

/// Whether [`cavity`] applies to `opts`: walls of one thickness (no per-face thickness).
pub fn in_cavity_scope(opts: &ShellOpts) -> bool {
    opts.thickness != 0.0 && opts.thickness.is_finite() && opts.per_face.is_empty()
}

fn gate(s: &Shape, opts: &ShellOpts, p: &RetryPolicy) -> Validation {
    let mut v = p.validation.clone();
    v.require_solid = true;
    if opts.thickness < 0.0
        && let Ok(vol) = s.volume()
        && vol > 0.0
    {
        v.volume_bounds = Some((0.0, vol * MAX_VOLUME_FRACTION));
    }
    v
}

fn dump_op(remove: &[FaceId], opts: &ShellOpts) -> KernelOp {
    KernelOp::Shell {
        shape: InputRef(0),
        remove: remove.to_vec(),
        opts: opts.clone(),
    }
}

fn strategy<'s>(
    k: &'s dyn BrepKernel,
    s: &'s Shape,
    remove: &'s [FaceId],
    opts: &'s ShellOpts,
    p: &'s RetryPolicy,
    validation: &Validation,
    id: StrategyId,
) -> Strategy<'s> {
    match id {
        StrategyId::Direct => {
            Strategy::new(id, validation.clone(), "the kernel's shell", move |ctx| {
                let r = k.shell(s, remove, opts, ctx)?;
                if has_walls(&r) {
                    Ok(r)
                } else {
                    Err(KernelError::OpFailed {
                        op: "shell",
                        message: NO_WALLS.to_owned(),
                        offending: Vec::new(),
                    })
                }
            })
        }
        StrategyId::ShellCavity => Strategy::new(
            id,
            validation.clone(),
            "a cavity cut (collapsed blends defeatured, closed offset, opening sweeps)",
            move |ctx| cavity(k, s, remove, opts, &ladder(p), ctx),
        ),
        other => Strategy::new(id, validation.clone(), "not a shell strategy", move |_| {
            Err(KernelError::OpFailed {
                op: "shell",
                message: format!("{other} is not a shell strategy"),
                offending: Vec::new(),
            })
        }),
    }
}

/// Exact, then the policy's fuzzy rungs (capped by `tol_cap`).
fn ladder(p: &RetryPolicy) -> Vec<f64> {
    std::iter::once(0.0)
        .chain(p.fuzzy_ladder.iter().copied().filter(|f| *f <= p.tol_cap))
        .collect()
}

/// Whether a shell result has walls (an [`OpRole::ShellInner`] face).
pub fn has_walls(r: &OpResult) -> bool {
    r.history
        .roles
        .iter()
        .any(|(sub, role)| sub.kind == SubKind::Face && *role == OpRole::ShellInner)
}

fn failed(message: impl Into<String>) -> KernelError {
    KernelError::OpFailed {
        op: "shell",
        message: format!("cavity: {}", message.into()),
        offending: Vec::new(),
    }
}

/// The faces a collapse error names, `None` for any other error.
fn collapsing(e: &KernelError) -> Option<Vec<FaceId>> {
    match e {
        KernelError::LocalOpFailed {
            message, offending, ..
        } if message.contains(COLLAPSE) => Some(
            offending
                .iter()
                .filter(|o| o.kind == SubKind::Face)
                .map(|o| FaceId(o.index))
                .collect(),
        ),
        _ => None,
    }
}

/// The cavity strategy alone (module docs): `s` (one solid) with walls `|opts.thickness|`
/// thick, inward for a negative thickness and outward for a positive one, open at `remove`.
/// Each rung of `ladder` (fuzzy values, mm; `0` exact) reruns the booleans until one gives one
/// solid with every removed face opened.
///
/// # Errors
/// `OpFailed { op: "shell" }` ("cavity: …") for per-face thicknesses, a part that is not one
/// solid, a removed face that collapses or has no single image on the core, faces that still
/// collapse after [`COLLAPSE_ROUNDS`] defeature rounds, or booleans that give no single solid
/// or leave a removed face closed; the kernel's errors of the offset, defeature, sweeps and
/// booleans otherwise (`Cancelled` included).
pub fn cavity(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    opts: &ShellOpts,
    ladder: &[f64],
    ctx: &JobCtx,
) -> KResult<OpResult> {
    if !in_cavity_scope(opts) {
        return Err(failed("only walls of one thickness"));
    }
    if s.solids().len() != 1 {
        return Err(failed("the part is not one solid"));
    }
    let inward = opts.thickness < 0.0;
    let core = build_core(k, s, remove, opts, ctx)?;
    // The opening sweeps, one per removed face: inward out through the face and past the
    // part, outward back down to the face.
    let d = opts.thickness.abs();
    let length = if inward {
        d + (OPENING_MARGIN * s.bbox().diagonal()).max(d)
    } else {
        d
    };
    let mut sweeps: Vec<(FaceId, Shape)> = Vec::with_capacity(remove.len());
    for &f in remove {
        ctx.checkpoint()?;
        let image = core.image(f)?;
        let swept = sweep(k, s, f, &core.result.shape, image, length, inward, ctx)?;
        sweeps.push((f, swept));
    }
    let mut last = failed("no fuzzy rung was tried");
    for &fuzzy in ladder {
        ctx.checkpoint()?;
        match cut(k, s, remove, &core, &sweeps, inward, fuzzy, ctx) {
            Ok(r) => return Ok(r),
            Err(e @ (KernelError::Cancelled | KernelError::BackendUnavailable)) => return Err(e),
            Err(e) => last = e,
        }
    }
    Err(last)
}

/// The closed offset of `s` with its collapsing faces defeatured, and the history from `s` to
/// it.
struct Core {
    result: OpResult,
    /// `s` → the defeatured body → the offset, composed.
    history: ShapeHistory,
}

impl Core {
    /// The one face of the core that is the offset of `s`'s face `f`.
    fn image(&self, f: FaceId) -> KResult<FaceId> {
        let input = InputSub {
            operand: 0,
            sub: face_sub(f),
        };
        let images: BTreeSet<u32> = self
            .history
            .of_input(input)
            .filter(|r| matches!(r, Relation::Modified(_) | Relation::Kept(_)))
            .flat_map(outputs)
            .filter(|o| o.kind == SubKind::Face)
            .map(|o| o.index)
            .collect();
        let mut it = images.iter();
        match (it.next(), it.next()) {
            (Some(&one), None) => Ok(FaceId(one)),
            (None, _) => Err(failed(format!("removed face {} has no wall image", f.0))),
            _ => Err(failed(format!(
                "removed face {} has {} wall images",
                f.0,
                images.len()
            ))),
        }
    }
}

fn build_core(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    opts: &ShellOpts,
    ctx: &JobCtx,
) -> KResult<Core> {
    let mut body = s.clone();
    let mut history = super::identity_history(s);
    for _ in 0..COLLAPSE_ROUNDS {
        ctx.checkpoint()?;
        match closed_offset(k, &body, opts, ctx) {
            Ok(r) => {
                let history = history.compose(&r.history);
                return Ok(Core { result: r, history });
            }
            Err(e) => {
                let Some(faces) = collapsing(&e) else {
                    return Err(e);
                };
                // Outward, the collapsing faces are concave blends thinner than the wall: S04 SOL-06
                // (Done-when 3) has that fail with them highlighted, so only inward collapses
                // (convex blends, the erosion argument above) are defeatured.
                if opts.thickness > 0.0 {
                    return Err(e);
                }
                // The collapsing faces in `s`'s index, for the removed-face test.
                let back: BTreeSet<u32> = history
                    .entries
                    .iter()
                    .filter(|(input, rel)| {
                        input.sub.kind == SubKind::Face
                            && outputs(rel).iter().any(|o| {
                                o.kind == SubKind::Face && faces.contains(&FaceId(o.index))
                            })
                    })
                    .map(|(input, _)| input.sub.index)
                    .collect();
                if let Some(f) = remove.iter().find(|f| back.contains(&f.0)) {
                    return Err(failed(format!(
                        "removed face {} collapses at this thickness",
                        f.0
                    )));
                }
                let defeatured = k.defeature(&body, &faces, ctx)?;
                history = history.compose(&defeatured.history);
                body = defeatured.shape;
            }
        }
    }
    Err(failed(format!(
        "faces still collapse after {COLLAPSE_ROUNDS} defeature rounds"
    )))
}

/// The closed offset of `body` by `opts.thickness` with `opts.join`. When that fails for any
/// reason but a collapse, the other join is tried, and its result is taken only when it adds no
/// join face (as many faces as `body`): then no gap opened at an edge, the join was never used
/// and both joins give the same geometry. (OCCT's intersection join gives an empty offset of a
/// box whose top edges are rounded and whose vertical edges are sharp, where the arc join, with
/// nothing to round, succeeds.)
fn closed_offset(
    k: &dyn BrepKernel,
    body: &Shape,
    opts: &ShellOpts,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let first = k.offset(body, opts.thickness, opts.join, opts.tol, ctx);
    let e = match first {
        Ok(r) => return Ok(r),
        Err(e) => e,
    };
    if collapsing(&e).is_some()
        || matches!(e, KernelError::Cancelled | KernelError::BackendUnavailable)
    {
        return Err(e);
    }
    let other = match opts.join {
        OffsetJoin::Intersection => OffsetJoin::Arc,
        OffsetJoin::Arc => OffsetJoin::Intersection,
    };
    match k.offset(body, opts.thickness, other, opts.tol, ctx) {
        Ok(r) if r.shape.count(SubKind::Face) == body.count(SubKind::Face) => Ok(r),
        Err(KernelError::Cancelled) => Err(KernelError::Cancelled),
        _ => Err(e),
    }
}

/// The opening sweep of removed face `f` of `s`: its image `image` on `core` swept `length`
/// along the face's outward normal (`out`) or against it: a prism of a planar face, else a slab
/// thickened along the image's own outward normal.
#[allow(
    clippy::too_many_arguments,
    reason = "one call site, all inputs of one sweep"
)]
fn sweep(
    k: &dyn BrepKernel,
    s: &Shape,
    f: FaceId,
    core: &Shape,
    image: FaceId,
    length: f64,
    out: bool,
    ctx: &JobCtx,
) -> KResult<Shape> {
    let face = core.sub_shape(face_sub(image))?;
    let signed = if out { length } else { -length };
    let normal = k.sub_geom(s, face_sub(f))?.axis;
    let solid = match (s.surface(f).class(), normal) {
        (GeomClass::Plane, Some(n)) => {
            k.prism(
                &face,
                &PrismExtent::Vector(n * signed),
                &PrismOpts {
                    taper: 0.0,
                    merge_coplanar: false,
                },
                ctx,
            )?
            .shape
        }
        _ => {
            k.thicken(&face, signed, OffsetJoin::Intersection, ctx)?
                .shape
        }
    };
    if solid.solids().len() != 1 || solid.volume().map_or(true, |v| v <= 0.0) {
        return Err(failed(format!(
            "the opening sweep of face {} is not a solid",
            f.0
        )));
    }
    Ok(solid)
}

/// One fuzzy rung: inward `s − (core ∪ sweeps)`, outward `core − (s ∪ sweeps)`, with the shell
/// history.
#[allow(clippy::too_many_arguments, reason = "one call site per rung")]
fn cut(
    k: &dyn BrepKernel,
    s: &Shape,
    remove: &[FaceId],
    core: &Core,
    sweeps: &[(FaceId, Shape)],
    inward: bool,
    fuzzy: f64,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let bool_opts = BoolOpts {
        fuzzy,
        ..BoolOpts::default()
    };
    // What is taken away: inward the core, outward the part, fused with the sweeps. Inward,
    // coplanar pieces (a sweep's side on the core's wall) are merged; outward nothing is, so the
    // part's own faces stay as they are.
    let (kept, base) = if inward {
        (s, &core.result.shape)
    } else {
        (&core.result.shape, s)
    };
    let taken = if sweeps.is_empty() {
        OpResult {
            history: super::identity_history(base),
            shape: base.clone(),
            warnings: Vec::new(),
        }
    } else {
        let tools: Vec<Shape> = sweeps.iter().map(|(_, t)| t.clone()).collect();
        let fused = k.boolean(
            BoolOp::Fuse,
            std::slice::from_ref(base),
            &tools,
            &bool_opts,
            ctx,
        )?;
        if inward {
            let unified = k.unify_same_domain(&fused.shape, &UnifyOpts::default())?;
            OpResult {
                history: fused.history.compose(&unified.history),
                shape: unified.shape,
                warnings: fused.warnings.into_iter().chain(unified.warnings).collect(),
            }
        } else {
            fused
        }
    };
    if taken.shape.solids().len() != 1 {
        return Err(failed("the cavity is not one solid"));
    }
    ctx.checkpoint()?;
    let mut out = k.boolean(
        BoolOp::Cut,
        std::slice::from_ref(kept),
        std::slice::from_ref(&taken.shape),
        &bool_opts,
        ctx,
    )?;
    let solids = out.shape.solids().len();
    if solids != 1 {
        return Err(failed(format!("the cut gave {solids} solids")));
    }
    let trace = Trace {
        cut: inverse(&out.history),
        taken: inverse(&taken.history),
        core: inverse(&core.history),
        sweeps: sweeps.iter().map(|(f, _)| *f).collect(),
        inward,
    };
    out.history = shell_history(&trace, &out.shape, s, remove);
    opened(k, s, remove, &out)?;
    if let Err(e) = out.history.order_splits(&out.shape) {
        tracing::debug!("shell cavity: split order not applied: {e}");
    }
    Ok(out)
}

/// Every removed face must be opened: gone, or only a smaller piece of it left (a flat rim).
fn opened(k: &dyn BrepKernel, s: &Shape, remove: &[FaceId], out: &OpResult) -> KResult<()> {
    for &f in remove {
        let area = k.sub_geom(s, face_sub(f))?.measure;
        let input = InputSub {
            operand: 0,
            sub: face_sub(f),
        };
        let mut left = 0.0;
        for o in out.history.of_input(input).flat_map(outputs) {
            if o.kind == SubKind::Face {
                left += k.sub_geom(&out.shape, *o)?.measure;
            }
        }
        if left > area * (1.0 - 1e-9) {
            return Err(failed(format!("removed face {} was not opened", f.0)));
        }
    }
    Ok(())
}

fn face_sub(f: FaceId) -> SubShape {
    SubShape {
        kind: SubKind::Face,
        index: f.0,
    }
}

fn outputs(r: &Relation) -> &[SubShape] {
    match r {
        Relation::Modified(o) | Relation::Generated(o) => o,
        Relation::Kept(o) => std::slice::from_ref(o),
        Relation::Deleted => &[],
    }
}

/// How an input became an output: ordered so that the weaker of two chained steps is the
/// larger (`Kept` then `Modified` is `Modified`; anything with `Generated` is `Generated`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Step {
    Kept,
    Modified,
    Generated,
}

fn step(r: &Relation) -> Step {
    match r {
        Relation::Kept(_) => Step::Kept,
        Relation::Modified(_) | Relation::Deleted => Step::Modified,
        Relation::Generated(_) => Step::Generated,
    }
}

type Inverse = HashMap<SubShape, Vec<(InputSub, Step)>>;

/// Output → its inputs, with the step.
fn inverse(h: &ShapeHistory) -> Inverse {
    let mut map: Inverse = HashMap::new();
    for (input, rel) in &h.entries {
        for o in outputs(rel) {
            map.entry(*o).or_default().push((*input, step(rel)));
        }
    }
    map
}

/// The cavity result's histories, inverted, and which side is which.
struct Trace {
    /// The cut: operand 0 the kept body (inward the part, outward the core), operand 1 what
    /// is taken away.
    cut: Inverse,
    /// What is taken away: operand 0 the base (inward the core, outward the part), operands
    /// 1.. the sweeps.
    taken: Inverse,
    /// The part → the core.
    core: Inverse,
    /// The removed face of each sweep.
    sweeps: Vec<FaceId>,
    inward: bool,
}

/// Where an output comes from, in the part's terms.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Origin {
    /// The part's own sub-shape, by this step.
    Part(SubShape, Step),
    /// A wall: the offset of (or generated from) this sub-shape of the part.
    Wall(SubShape),
    /// A swept rim of this removed face.
    Rim(FaceId),
}

impl Trace {
    fn of<'a>(inv: &'a Inverse, o: &SubShape) -> &'a [(InputSub, Step)] {
        inv.get(o).map_or(&[], Vec::as_slice)
    }

    fn walls(&self, core_sub: &SubShape, out: &mut Vec<Origin>) {
        for (j, _) in Self::of(&self.core, core_sub) {
            out.push(Origin::Wall(j.sub));
        }
    }

    /// The origins of output `o` of the cut.
    fn origins(&self, o: &SubShape) -> Vec<Origin> {
        let mut out = Vec::new();
        for (i, s1) in Self::of(&self.cut, o) {
            if i.operand == 0 {
                if self.inward {
                    out.push(Origin::Part(i.sub, *s1));
                } else {
                    self.walls(&i.sub, &mut out);
                }
                continue;
            }
            for (j, s2) in Self::of(&self.taken, &i.sub) {
                if j.operand == 0 {
                    if self.inward {
                        self.walls(&j.sub, &mut out);
                    } else {
                        out.push(Origin::Part(j.sub, (*s1).max(*s2)));
                    }
                } else if let Some(f) = self.sweeps.get(usize::from(j.operand) - 1) {
                    out.push(Origin::Rim(*f));
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// The cavity result's history as a shell's (module docs): operand 0 = the part.
fn shell_history(t: &Trace, result: &Shape, s: &Shape, remove: &[FaceId]) -> ShapeHistory {
    let removed: BTreeSet<u32> = remove.iter().map(|f| f.0).collect();
    // Per input: outputs by step class (Kept/Modified together, Generated apart).
    let mut same: BTreeMap<SubShape, (BTreeSet<SubShape>, bool)> = BTreeMap::new();
    let mut generated: BTreeMap<SubShape, BTreeSet<SubShape>> = BTreeMap::new();
    let mut roles: Vec<(SubShape, OpRole)> = Vec::new();
    for kind in [SubKind::Face, SubKind::Edge, SubKind::Vertex] {
        for index in 0..result.count(kind) {
            let o = SubShape { kind, index };
            let origins = t.origins(&o);
            let part: Vec<(SubShape, Step)> = origins
                .iter()
                .filter_map(|x| match x {
                    Origin::Part(sub, st) => Some((*sub, *st)),
                    _ => None,
                })
                .collect();
            if !part.is_empty() {
                // The part's own sub-shape (or one generated from it); what is left of a
                // removed face is rim.
                for (sub, st) in part {
                    if sub.kind == SubKind::Face && removed.contains(&sub.index) {
                        generated.entry(sub).or_default().insert(o);
                        if kind == SubKind::Face {
                            roles.push((o, OpRole::Lateral));
                        }
                    } else if st == Step::Generated {
                        generated.entry(sub).or_default().insert(o);
                    } else {
                        let e = same.entry(sub).or_default();
                        e.0.insert(o);
                        e.1 |= st == Step::Modified;
                    }
                }
                continue;
            }
            // A wall wins over a rim (a sweep's side merged with the core's wall), a face over
            // an edge or vertex.
            let wall = origins
                .iter()
                .filter_map(|x| match x {
                    Origin::Wall(w) => Some(*w),
                    _ => None,
                })
                .min_by_key(|w| (w.kind != SubKind::Face, *w));
            if let Some(w) = wall {
                generated.entry(w).or_default().insert(o);
                if kind == SubKind::Face {
                    roles.push((o, OpRole::ShellInner));
                }
            } else if let Some(f) = origins.iter().find_map(|x| match x {
                Origin::Rim(f) => Some(*f),
                _ => None,
            }) {
                generated.entry(face_sub(f)).or_default().insert(o);
                if kind == SubKind::Face {
                    roles.push((o, OpRole::Lateral));
                }
            }
        }
    }
    let mut entries: Vec<(InputSub, Relation)> = Vec::new();
    for kind in [SubKind::Face, SubKind::Edge, SubKind::Vertex] {
        for index in 0..s.count(kind) {
            let sub = SubShape { kind, index };
            let input = InputSub { operand: 0, sub };
            let before = entries.len();
            if let Some((outs, modified)) = same.remove(&sub) {
                let relation = match (outs.len(), modified) {
                    (1, false) => Relation::Kept(outs.into_iter().next().unwrap_or(sub)),
                    _ => Relation::Modified(outs.into_iter().collect()),
                };
                entries.push((input, relation));
            }
            if let Some(outs) = generated.remove(&sub) {
                entries.push((input, Relation::Generated(outs.into_iter().collect())));
            }
            if entries.len() == before {
                entries.push((input, Relation::Deleted));
            }
        }
    }
    entries.sort_by_key(|(i, _)| *i);
    roles.sort_by_key(|(o, _)| *o);
    roles.dedup_by_key(|(o, _)| *o);
    ShapeHistory {
        entries,
        roles,
        tags: Vec::new(),
        operand_counts: vec![[
            s.count(SubKind::Face),
            s.count(SubKind::Edge),
            s.count(SubKind::Vertex),
        ]],
    }
}

/// A one-line summary of a report's attempts (`direct: failed (NotDone); shell_cavity:
/// accepted`), for logs and the corpus notes.
pub fn attempts_line(report: &super::RobustReport) -> String {
    let mut line = String::new();
    for (i, a) in report.attempts.iter().enumerate() {
        if i > 0 {
            line.push_str("; ");
        }
        let _ = write!(line, "{}: ", a.strategy);
        match &a.outcome {
            super::AttemptOutcome::Accepted => line.push_str("accepted"),
            super::AttemptOutcome::Failed(info) => {
                let _ = write!(line, "failed ({:?})", info.class);
            }
            super::AttemptOutcome::Rejected(r) => {
                let _ = write!(line, "rejected ({r})");
            }
        }
    }
    line
}
