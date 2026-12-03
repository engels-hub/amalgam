//! `solid.fillet` on S20's robust chain (S04 SOL-20, §6–§7).
//!
//! Every body's fillet runs through [`amg_brep::robust::fillet::fillet`]:
//! - **Policy** ([`fillet_policy`]): `RetryPolicy::recompute()` for a full compute;
//!   `RetryPolicy::interactive()` without BRepCheck for a preview (§6: no BRepCheck in preview).
//! - **Preview deadline** ([`preview_deadline`]): the interactive attempt deadline also bounds
//!   the **whole** preview of the feature (every body, every strategy, the isolation probes). A
//!   watchdog cancels a child of the compute's cancellation when it passes, and the preview
//!   fails with a "took too long" error highlighting the planned edges.
//! - **Failures** ([`failure_message`]): a [`FilletFailure`] becomes
//!   [`FeatureError::Kernel`] with the failing edges highlighted (`topo_ref_at` on the input
//!   body, as `kernel_failure` does) and, when the chain computed one, the largest workable
//!   radius in the message. A cancelled compute stays [`FeatureError::Cancelled`].
//! - **Max radius as a background job** ([`MaxRadiusJob`], [`super::Fillet::max_radius_job`]):
//!   the interactive policy computes no max radius (it would cost 14 fillets per edge), so the
//!   dialog spawns this `amg-jobs` job for the highlighted edges of a failed preview.
//!
//! The chain is given the compute's kernel as it is (`op_kernel`). A kernel that is itself a
//! `HardenedKernel` would run the chain twice; `amg-features` is not given one today (S20
//! KH-03 log).

use std::borrow::Cow;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::time::Duration;

use amg_brep::capture::FailureClass;
use amg_brep::robust::fillet::FilletFailure;
use amg_brep::robust::{RetryPolicy, RobustCtx, RobustReport, StrategyId};
use amg_brep::{BrepKernel, EdgeId, FilletSpec, Shape};
use amg_core::Tolerance;
use amg_doc::naming::topo_ref_at;
use amg_doc::{
    BodyId, ComputeMode, Diagnostic, EntityRef, FeatureError, FeatureOutput, RecomputeCtx,
    TopoKind, TopoRef,
};
use amg_jobs::{CancelToken, Cancelled, Job, JobCtx};

use super::BodyEdges;

/// The retry policy of a fillet compute: `recompute()` for [`ComputeMode::Full`],
/// `interactive()` with BRepCheck off for [`ComputeMode::Preview`] (§6).
pub fn fillet_policy(mode: ComputeMode) -> RetryPolicy {
    match mode {
        ComputeMode::Preview => {
            let mut p = RetryPolicy::interactive();
            p.validation.brepcheck = false;
            p
        }
        ComputeMode::Full => RetryPolicy::recompute(),
    }
}

/// The wall-time bound of a whole fillet preview: the interactive policy's attempt deadline.
pub fn preview_deadline() -> Duration {
    RetryPolicy::interactive().attempt_deadline
}

/// The robust context of a fillet compute.
pub(super) fn robust_ctx(job: &JobCtx) -> RobustCtx<'_> {
    RobustCtx {
        job,
        recorder: None,
        tol: Tolerance::DEFAULT,
    }
}

// ---- preview deadline -----------------------------------------------------------------------

/// Cancels a child of the compute's cancellation when the preview deadline passes. Dropping it
/// stops its thread.
pub(super) struct Deadline {
    token: CancelToken,
    fired: Arc<AtomicBool>,
    stop: Option<mpsc::Sender<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Deadline {
    /// Arms a deadline `after` from now under `parent`'s cancellation (a fresh token without a
    /// parent job).
    pub(super) fn arm(parent: Option<&JobCtx>, after: Duration) -> Deadline {
        let token = parent.map_or_else(CancelToken::new, |j| j.cancel_token().child());
        let fired = Arc::new(AtomicBool::new(false));
        let (stop, wait) = mpsc::channel::<()>();
        let thread = {
            let token = token.clone();
            let fired = Arc::clone(&fired);
            std::thread::Builder::new()
                .name("amg-fillet-preview-deadline".into())
                .spawn(move || {
                    if let Err(mpsc::RecvTimeoutError::Timeout) = wait.recv_timeout(after) {
                        fired.store(true, Ordering::Release);
                        token.cancel();
                    }
                })
                .ok()
        };
        Deadline {
            token,
            fired,
            stop: Some(stop),
            thread,
        }
    }

    /// A job context cancelled at the deadline (or with the parent).
    pub(super) fn job(&self) -> JobCtx {
        JobCtx::with_token(self.token.clone())
    }

    /// Whether the deadline has passed.
    pub(super) fn fired(&self) -> bool {
        self.fired.load(Ordering::Acquire)
    }
}

impl Drop for Deadline {
    fn drop(&mut self) {
        drop(self.stop.take());
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

// ---- failures -------------------------------------------------------------------------------

fn class_text(class: FailureClass) -> &'static str {
    match class {
        FailureClass::RadiusTooLarge => "the radius is too large",
        FailureClass::VertexBlend => "the corner where the edges meet can't be blended",
        FailureClass::WalkingFailed => "the blend surface could not be computed",
        FailureClass::InvalidInput => "the edges or values are not valid",
        FailureClass::Timeout => "it took too long",
        FailureClass::InvalidResult | FailureClass::NotSolid | FailureClass::ToleranceTooLarge => {
            "every result was invalid"
        }
        FailureClass::SelfInterference => "the blends intersect each other",
        _ => "the kernel could not blend them",
    }
}

fn class_hint(class: FailureClass, has_radius: bool) -> &'static str {
    match class {
        FailureClass::RadiusTooLarge if has_radius => {
            "Use at most that radius on the highlighted edges."
        }
        FailureClass::RadiusTooLarge => "Reduce the radius on the highlighted edges.",
        FailureClass::VertexBlend => {
            "Fillet the highlighted edges in separate features, or change one radius."
        }
        FailureClass::InvalidInput => "Check the highlighted edges and their values.",
        FailureClass::Timeout => "Select fewer edges.",
        _ => "Reduce the radius, or leave out the highlighted edges.",
    }
}

fn edges_text(n: usize) -> String {
    if n == 1 {
        "1 edge".to_owned()
    } else {
        format!("{n} edges")
    }
}

/// The user message of a failed fillet: the failing edge count, why, the largest workable radius
/// when the chain computed one (`FilletFailure::smallest_max_radius`, "about" when approximate)
/// and a hint. `timed_out` = the preview deadline passed.
pub fn failure_message(f: &FilletFailure, timed_out: bool) -> String {
    if timed_out {
        return format!(
            "the fillet preview took longer than {:.1} s. Select fewer edges, or press OK to \
             compute the full result.",
            preview_deadline().as_secs_f64()
        );
    }
    let failing = &f.diagnosis.failing;
    let n = failing.len().max(1);
    let radius = f.smallest_max_radius().map(|r| {
        let approximate = failing
            .iter()
            .any(|e| e.max_radius == Some(r) && e.approximate);
        format!(
            "; the largest workable radius is {}{r:.3} mm",
            if approximate { "about " } else { "" }
        )
    });
    let has_radius = radius.is_some();
    format!(
        "fillet failed on {}: {}{}. {}",
        edges_text(n),
        class_text(f.class),
        radius.unwrap_or_default(),
        class_hint(f.class, has_radius)
    )
}

/// `f` as a feature error: the failing edges of `p.body` (all planned edges when the chain
/// named none or the preview timed out) are highlighted and listed in a diagnostic pushed to
/// `out`; [`FeatureError::Cancelled`] when the compute was cancelled.
pub(super) fn failure(
    ctx: &RecomputeCtx<'_>,
    p: &BodyEdges,
    f: &FilletFailure,
    timed_out: bool,
    out: &mut FeatureOutput,
) -> FeatureError {
    let parent_cancelled = ctx.job().is_some_and(JobCtx::is_cancelled);
    if parent_cancelled || (f.class == FailureClass::Cancelled && !timed_out) {
        return FeatureError::Cancelled;
    }
    let mut edges: Vec<EdgeId> = if timed_out {
        Vec::new()
    } else {
        f.diagnosis.failing.iter().map(|e| e.edge).collect()
    };
    if edges.is_empty() {
        edges = p.edge_ids();
    }
    let entities: Vec<EntityRef> = edges
        .iter()
        .filter_map(|e| topo_ref_at(ctx.before(), ctx.kernel(), p.body, TopoKind::Edge, e.0))
        .map(EntityRef::Topo)
        .collect();
    let message = failure_message(f, timed_out);
    ctx.highlight(entities.iter().cloned());
    out.warnings.push(Diagnostic {
        message: message.clone(),
        cause: None,
        entities,
    });
    FeatureError::Kernel(message)
}

/// A warning per report line when the chain accepted a strategy other than the direct fillet
/// (S20 rule: every non-direct acceptance adds a warning).
pub(super) fn strategy_warnings(report: &RobustReport, out: &mut FeatureOutput) {
    if let Some(id) = report.accepted.filter(|id| *id != StrategyId::Direct) {
        for detail in &report.warnings {
            out.warnings.push(Diagnostic {
                message: format!("fillet used the `{}` strategy: {detail}", id.name()),
                cause: None,
                entities: Vec::new(),
            });
        }
    }
}

/// The warnings of a setback fillet (SOL-21): a corner-patch result has none of its own (it is
/// the requested shape); a rolling-ball fallback says which corners are rolling-ball blends and
/// why, also when the direct fillet made them; other strategies warn as [`strategy_warnings`].
pub(super) fn setback_warnings(report: &RobustReport, out: &mut FeatureOutput) {
    match report.accepted {
        Some(StrategyId::Direct) | None => {
            for detail in &report.warnings {
                out.warnings.push(Diagnostic {
                    message: format!("fillet: {detail}"),
                    cause: None,
                    entities: Vec::new(),
                });
            }
        }
        Some(_) => strategy_warnings(report, out),
    }
}

// ---- max radius job -------------------------------------------------------------------------

/// The largest workable radius of one highlighted edge.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeMaxRadius {
    /// The edge as it was passed to [`super::Fillet::max_radius_job`].
    pub pick: TopoRef,
    /// Its body.
    pub body: BodyId,
    /// The edge of the body's input shape.
    pub edge: EdgeId,
    /// The upper bound searched: the set's constant radius, the largest radius of a variable
    /// law, or the chord length of a chord set.
    pub requested: f64,
    /// The largest constant radius that fillets the edge alone (`requested` when that works);
    /// `None` when no radius works or the kernel failed.
    pub max_radius: Option<f64>,
    /// `max_radius` did not pass S20's `r̂` / `1.02·r̂` check.
    pub approximate: bool,
}

/// One edge to search.
#[derive(Clone, Debug)]
pub(super) struct MaxRadiusItem {
    pub pick: TopoRef,
    pub body: BodyId,
    pub shape: Shape,
    pub edge: EdgeId,
    pub requested: f64,
}

/// Why a [`MaxRadiusJob`] stopped.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum MaxRadiusError {
    /// The job was cancelled.
    #[error("cancelled")]
    Cancelled,
}

impl From<Cancelled> for MaxRadiusError {
    fn from(_: Cancelled) -> MaxRadiusError {
        MaxRadiusError::Cancelled
    }
}

/// S20's `robust::fillet::max_radius` for the highlighted edges of a failed fillet, as an
/// `amg-jobs` background job (spawn it with `Priority::Background`). Each edge is searched
/// alone (12 bisection steps plus the consistency check); progress per edge; cancellation
/// reaches every kernel call.
pub struct MaxRadiusJob {
    pub(super) kernel: Arc<dyn BrepKernel>,
    pub(super) items: Vec<MaxRadiusItem>,
}

impl std::fmt::Debug for MaxRadiusJob {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MaxRadiusJob")
            .field("edges", &self.items.len())
            .finish_non_exhaustive()
    }
}

impl MaxRadiusJob {
    /// The number of edges the job searches.
    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// Whether the job has no edge to search.
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }
}

impl Job for MaxRadiusJob {
    type Output = Vec<EdgeMaxRadius>;
    type Error = MaxRadiusError;

    fn label(&self) -> Cow<'static, str> {
        Cow::Borrowed("Fillet: largest workable radius")
    }

    fn run(self, ctx: &JobCtx) -> Result<Vec<EdgeMaxRadius>, MaxRadiusError> {
        let n = self.items.len().max(1);
        let mut out = Vec::with_capacity(self.items.len());
        for (i, it) in self.items.into_iter().enumerate() {
            ctx.checkpoint()?;
            #[allow(clippy::cast_precision_loss, reason = "a progress fraction")]
            ctx.progress(i as f32 / n as f32);
            let found = amg_brep::robust::fillet::max_radius(
                self.kernel.as_ref(),
                &it.shape,
                it.edge,
                it.requested,
                &robust_ctx(ctx),
            );
            let (max_radius, approximate) = match found {
                Ok((r, a)) => (Some(r), a),
                Err(e) if e.class == FailureClass::Cancelled || ctx.is_cancelled() => {
                    return Err(MaxRadiusError::Cancelled);
                }
                Err(_) => (None, false),
            };
            out.push(EdgeMaxRadius {
                pick: it.pick,
                body: it.body,
                edge: it.edge,
                requested: it.requested,
                max_radius,
                approximate,
            });
        }
        ctx.progress(1.0);
        Ok(out)
    }
}

/// The upper bound of a radius search for `spec` (see [`EdgeMaxRadius::requested`]).
pub(super) fn requested_radius(spec: &FilletSpec) -> f64 {
    match spec {
        FilletSpec::Constant(r) | FilletSpec::Chord(r) => *r,
        FilletSpec::Variable(law) => law.iter().map(|(_, r)| *r).fold(0.0, f64::max),
    }
}

/// The line the dialog shows from a finished [`MaxRadiusJob`]: the smallest max radius below
/// its request, or `None` when every edge works at its radius or none was found.
pub fn max_radius_message(found: &[EdgeMaxRadius]) -> Option<String> {
    let best = found
        .iter()
        .filter_map(|e| {
            e.max_radius
                .filter(|r| *r < e.requested)
                .map(|r| (r, e.approximate))
        })
        .reduce(|a, b| if b.0 < a.0 { b } else { a })?;
    Some(format!(
        "The largest workable radius is {}{:.3} mm.",
        if best.1 { "about " } else { "" },
        best.0
    ))
}
