//! Interference between bodies (S05 §5, INS-04): which pairs of placed mesh and solid bodies
//! touch or overlap, and the volume they share.
//!
//! Pairwise over the given bodies, in world space:
//! 1. **Broad phase:** world AABBs (each body's own box moved by its placement, grown by the
//!    contact tolerance). Pairs whose boxes miss are disjoint.
//! 2. **Mesh–mesh** ([`mesh`]): the triangles of each body inside the common box are found
//!    through the body's BVH (INS-01's cached `MeshSpatial`), moved to world space and tested
//!    pairwise through a BVH over the other body's candidates with the exact triangle–triangle
//!    distance (note §2.2, [`crate::inspect::measure::prims::tri_tri`]). A distance within the
//!    tolerance is a *contact*. Without contact, a closed body inside another closed body is
//!    found by the winding number of one of its vertices. The shared volume is MESH-05's
//!    Manifold intersection when both meshes are closed and oriented.
//! 3. **Solid–solid** ([`solid`]): S02 `BrepKernel::interference` (`boolean(Common)`) and the
//!    common solid's `mass_props` volume; no common solid but a kernel distance within the
//!    tolerance is a touch.
//! 4. **Mixed, or a surface body:** the solid is tessellated with the BREP-08 fine preset
//!    (as INS-07 does) and goes through the mesh path; the result is marked
//!    [`Exactness::Tessellated`].
//!
//! **Touching or interfering.** A contact whose shared volume is at most
//! [`InterferenceOpts::touch_volume`] (1e-6 mm³) is [`Contact::Touching`]: coincident faces,
//! edges or points. Touching pairs are reported only with
//! [`InterferenceOpts::include_coincident`] (Fusion's "Include coincident faces"). When no
//! volume can be computed (an open mesh, `compute_volume` off, or a build without the Manifold
//! backend), the decision is geometric: an edge of one body crossing the inside of a face of
//! the other (both ends farther than the tolerance from its plane, the crossing farther than
//! the tolerance from its edges), or a point just inside a touching face of one closed body
//! lying inside the other closed body, makes the pair interfering.
//!
//! **Determinism.** Pairs are checked in parallel and collected in `(a, b)` order; inside a
//! pair, the witness is the contact of the lowest candidate pair, so results do not depend on
//! the thread count.

mod mesh;
mod solid;
#[cfg(test)]
mod tests;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};

use amg_brep::Shape;
use amg_core::{Aabb3, Point3, Tolerance, Transform, Volume};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, MeshBody};
use rayon::prelude::*;

use super::InspectError;
use super::measure::Exactness;
use mesh::{MeshSide, PairOutcome};

/// One placed body.
#[derive(Clone, Debug)]
pub enum InterferenceBody {
    /// A mesh body and its body-to-world transform (any affine map; a mirror is allowed).
    Mesh(MeshBody, Transform),
    /// A B-rep body (solid or surface) and its body-to-world transform (rigid).
    Brep(Shape, Transform),
}

impl InterferenceBody {
    /// The body's bounds in world space (conservative), without any tolerance.
    pub fn world_bounds(&self) -> Aabb3 {
        match self {
            InterferenceBody::Mesh(m, t) => {
                Aabb3::from_points(m.mesh().positions.iter().copied()).transformed(t)
            }
            InterferenceBody::Brep(s, t) => s.bbox().transformed(t),
        }
    }
}

/// Options of [`interference`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InterferenceOpts {
    /// Report touching pairs ([`Contact::Touching`]) too (Fusion: "Include coincident faces").
    pub include_coincident: bool,
    /// A contact sharing at most this volume is touching, mm³ (default 1e-6).
    pub touch_volume: f64,
    /// Compute the shared volume of interfering pairs (needs closed bodies).
    pub compute_volume: bool,
    /// Surfaces closer than this are in contact, mm (default `Tolerance::DEFAULT.linear`,
    /// 1e-6; additive to the S05 interface).
    pub tolerance: f64,
    /// Keep the shared volume of each interfering pair as a world-space mesh
    /// ([`InterferencePair::region`]) for highlighting (additive; default on).
    pub keep_regions: bool,
}

impl Default for InterferenceOpts {
    fn default() -> Self {
        InterferenceOpts {
            include_coincident: false,
            touch_volume: 1e-6,
            compute_volume: true,
            tolerance: Tolerance::DEFAULT.linear,
            keep_regions: true,
        }
    }
}

/// How two bodies meet.
#[derive(Clone, Debug, PartialEq)]
pub enum Contact {
    /// They meet in faces, edges or points but share no volume (≤ `touch_volume`).
    Touching,
    /// Their insides overlap.
    Interfering {
        /// The shared volume; `None` when it could not be computed (see
        /// [`InterferencePair::no_volume`]).
        volume: Option<Volume>,
        /// Exact for meshes and solids, `Tessellated` when a solid was tessellated (a mixed
        /// pair, a surface body).
        exactness: Exactness,
    },
}

impl Contact {
    /// True for [`Contact::Interfering`].
    pub fn is_interfering(&self) -> bool {
        matches!(self, Contact::Interfering { .. })
    }

    /// The shared volume, mm³, if known.
    pub fn volume(&self) -> Option<f64> {
        match self {
            Contact::Interfering {
                volume: Some(v), ..
            } => Some(v.get()),
            _ => None,
        }
    }
}

/// One pair of bodies in contact.
#[derive(Clone, Debug, PartialEq)]
pub struct InterferencePair {
    /// Index of the first body (`a < b`).
    pub a: usize,
    /// Index of the second body.
    pub b: usize,
    /// How they meet.
    pub contact: Contact,
    /// A world point where they meet: on the touching surfaces, or the centre of the shared
    /// volume's bounds (additive).
    pub at: Option<Point3>,
    /// The shared volume as a world-space mesh, when it was computed and
    /// [`InterferenceOpts::keep_regions`] is on (additive).
    pub region: Option<Arc<IndexedMesh>>,
    /// Why an interfering pair has no volume (an open mesh, no Manifold backend; additive).
    pub no_volume: Option<String>,
}

/// A pair that could not be checked.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FailedPair {
    /// Index of the first body.
    pub a: usize,
    /// Index of the second body.
    pub b: usize,
    /// Why.
    pub error: String,
}

/// Everything one run found (additive to the S05 interface; the UI shows failures next to
/// the results).
#[derive(Clone, Debug, PartialEq, Default)]
pub struct InterferenceReport {
    /// The pairs in contact, sorted by `(a, b)` (touching ones only with
    /// `include_coincident`).
    pub pairs: Vec<InterferencePair>,
    /// The pairs that could not be checked, sorted by `(a, b)`.
    pub failed: Vec<FailedPair>,
    /// Pairs whose world boxes met (checked in the narrow phase).
    pub candidates: usize,
    /// All pairs, `n·(n − 1)/2`.
    pub total_pairs: usize,
}

/// The pairs of `bodies` in contact, sorted by `(a, b)`. Pairs with no contact are omitted;
/// touching pairs are omitted unless `opts.include_coincident`.
///
/// # Errors
/// The first pair that could not be checked (for example a solid in a build without the B-rep
/// kernel: [`InspectError::BackendUnavailable`]), or [`InspectError::Cancelled`]. Use
/// [`interference_report`] to get the other pairs as well.
pub fn interference(
    bodies: &[InterferenceBody],
    opts: &InterferenceOpts,
    ctx: &JobCtx,
) -> Result<Vec<InterferencePair>, InspectError> {
    let mut errors = Vec::new();
    let report = run(bodies, opts, ctx, &mut errors)?;
    if let Some((_, e)) = errors.into_iter().next() {
        return Err(e);
    }
    Ok(report.pairs)
}

/// [`interference`], with the pairs that could not be checked listed instead of failing.
///
/// # Errors
/// [`InspectError::Cancelled`] only.
pub fn interference_report(
    bodies: &[InterferenceBody],
    opts: &InterferenceOpts,
    ctx: &JobCtx,
) -> Result<InterferenceReport, InspectError> {
    let mut errors = Vec::new();
    run(bodies, opts, ctx, &mut errors)
}

/// The candidate pairs: `(a, b)` with `a < b` whose world boxes (grown by `tol`) meet.
pub fn broad_phase(boxes: &[Aabb3], tol: f64) -> Vec<(usize, usize)> {
    let t = Tolerance {
        linear: tol,
        ..Tolerance::DEFAULT
    };
    // Sweep along x: sorted by min.x, each box meets only the following boxes that start
    // before it ends.
    let mut order: Vec<usize> = (0..boxes.len()).filter(|&i| !boxes[i].is_empty()).collect();
    order.sort_by(|&i, &j| boxes[i].min.x.total_cmp(&boxes[j].min.x).then(i.cmp(&j)));
    let mut out = Vec::new();
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if boxes[j].min.x > boxes[i].max.x + tol {
                break;
            }
            if boxes[i].intersects(&boxes[j], &t) {
                out.push((i.min(j), i.max(j)));
            }
        }
    }
    out.sort_unstable();
    out
}

/// A body prepared for the narrow phase.
struct Prepared<'a> {
    body: &'a InterferenceBody,
    bounds: Aabb3,
    /// The mesh side: the mesh itself, or (lazily) the tessellation of a solid.
    mesh: OnceLock<Result<Arc<MeshSide>, String>>,
}

impl Prepared<'_> {
    /// The body as a mesh (a solid is tessellated once, on first use).
    fn mesh_side(&self, ctx: &JobCtx) -> Result<Arc<MeshSide>, InspectError> {
        if let Some(r) = self.mesh.get() {
            return r.clone().map_err(InspectError::Brep);
        }
        let built = match self.body {
            InterferenceBody::Mesh(m, t) => MeshSide::new(m.clone(), *t, None, ctx),
            InterferenceBody::Brep(s, t) => {
                let (m, deflection) = solid::tessellate(s, ctx)?;
                MeshSide::new(m, *t, Some(deflection), ctx)
            }
        };
        match built {
            Ok(side) => Ok(Arc::clone(
                self.mesh
                    .get_or_init(|| Ok(Arc::new(side)))
                    .as_ref()
                    .map_err(|e| InspectError::Brep(e.clone()))?,
            )),
            // Cancellation is not remembered (a later run may finish it).
            Err(e) if e_is_cancel(&e) => Err(e),
            Err(e) => {
                let msg = e.to_string();
                let _ = self.mesh.set(Err(msg));
                Err(e)
            }
        }
    }
}

fn e_is_cancel(e: &InspectError) -> bool {
    use amg_core::Diagnostic;
    e.is_cancelled()
}

fn run(
    bodies: &[InterferenceBody],
    opts: &InterferenceOpts,
    ctx: &JobCtx,
    errors: &mut Vec<((usize, usize), InspectError)>,
) -> Result<InterferenceReport, InspectError> {
    if !(opts.tolerance >= 0.0 && opts.tolerance.is_finite()) {
        return Err(InspectError::Degenerate(
            "negative or non-finite contact tolerance",
        ));
    }
    ctx.checkpoint()?;
    let n = bodies.len();
    let prepared: Vec<Prepared<'_>> = bodies
        .par_iter()
        .map(|b| Prepared {
            body: b,
            bounds: b.world_bounds(),
            mesh: OnceLock::new(),
        })
        .collect();
    let boxes: Vec<Aabb3> = prepared.iter().map(|p| p.bounds).collect();
    let candidates = broad_phase(&boxes, opts.tolerance);
    ctx.progress(0.02);
    ctx.checkpoint()?;
    // Meshes get their BVH and closed flag up front, in parallel (cached per mesh).
    let needs_mesh: Vec<usize> = {
        let mut v: Vec<usize> = candidates
            .iter()
            .flat_map(|&(a, b)| [a, b])
            .filter(|&i| matches!(bodies[i], InterferenceBody::Mesh(..)))
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    };
    needs_mesh
        .par_iter()
        .try_for_each(|&i| prepared[i].mesh_side(ctx).map(|_| ()))
        .or_else(|e| if e_is_cancel(&e) { Err(e) } else { Ok(()) })?;
    ctx.progress(0.1);
    let done = AtomicUsize::new(0);
    let total = candidates.len().max(1);
    let results: Vec<Result<Option<InterferencePair>, InspectError>> = candidates
        .par_iter()
        .map(|&(a, b)| {
            ctx.checkpoint()?;
            let r = check_pair(&prepared[a], &prepared[b], opts, ctx).map(|o| {
                o.map(|out| InterferencePair {
                    a,
                    b,
                    contact: out.contact,
                    at: out.at,
                    region: out.region,
                    no_volume: out.no_volume,
                })
            });
            let k = done.fetch_add(1, Ordering::Relaxed) + 1;
            #[allow(clippy::cast_precision_loss)]
            ctx.progress(0.1 + 0.9 * k as f32 / total as f32);
            r
        })
        .collect();
    ctx.checkpoint()?;
    let mut report = InterferenceReport {
        candidates: candidates.len(),
        total_pairs: n * n.saturating_sub(1) / 2,
        ..InterferenceReport::default()
    };
    for (&(a, b), r) in candidates.iter().zip(results) {
        match r {
            Ok(Some(p)) => {
                if p.contact.is_interfering() || opts.include_coincident {
                    report.pairs.push(p);
                }
            }
            Ok(None) => {}
            Err(e) if e_is_cancel(&e) => return Err(InspectError::Cancelled),
            Err(e) => {
                report.failed.push(FailedPair {
                    a,
                    b,
                    error: e.to_string(),
                });
                errors.push(((a, b), e));
            }
        }
    }
    Ok(report)
}

/// One pair, dispatched by kind.
fn check_pair(
    a: &Prepared<'_>,
    b: &Prepared<'_>,
    opts: &InterferenceOpts,
    ctx: &JobCtx,
) -> Result<Option<PairOutcome>, InspectError> {
    if let (InterferenceBody::Brep(sa, ta), InterferenceBody::Brep(sb, tb)) = (a.body, b.body)
        && !sa.solids().is_empty()
        && !sb.solids().is_empty()
    {
        return solid::pair(sa, ta, sb, tb, opts, ctx);
    }
    let ma = a.mesh_side(ctx)?;
    let mb = b.mesh_side(ctx)?;
    mesh::pair(&ma, &mb, opts, ctx)
}
