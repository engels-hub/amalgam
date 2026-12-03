//! Three-edge corner patches of the analytic fillet (S20 KH-19, design §4, Open question 2).
//!
//! Where exactly three filleted straight edges meet at a vertex of three planes, the analytic
//! fast path ([`super::analytic`]) stops each blend's tool at a **setback** plane normal to its
//! edge, far enough from the vertex that no two contact strips overlap. The booleans then leave
//! the sharp vertex with a planar *step* at the end of each blend. [`finish`] turns that into
//! the filleted corner:
//!
//! 1. **Imprint**: each of the three faces is split along the patch boundary on it, the
//!    quadratic Bézier from one blend's contact point at its setback, through the point `K`
//!    where the two contact lines cross, to the other's
//!    ([`crate::BrepKernel::split_faces`]). It leaves each contact point along the contact line,
//!    square to the blend's end arc, so the hole's corners are twist-compatible; on a face
//!    whose angle at the vertex is above π (a mixed convex/concave corner) `K` lies outside the
//!    sector's parallelogram, and the same curve applies.
//! 2. **Cut out** the corner: the three face pieces around the vertex and the three steps. The
//!    hole has 6 sides: the blends' end arcs and the face paths.
//! 3. **Fill** the hole with a patch G1 to the faces around it ([`PatchKind`]): OCCT's
//!    `GeomPlate` (one face) or our own N-sided patch ([`own`]: N Coons–Gregory quads around a
//!    centre point, each interpolated by a bicubic B-spline).
//! 4. **Sew** the kept faces and the patch into one solid
//!    ([`crate::BrepKernel::sew`]), then check the patch: G0 ≤ [`MAX_G0`] and the normal
//!    angle ≤ [`MAX_G1_DEG`] at [`CHECK_SAMPLES`] points along every patch edge
//!    ([`continuity`]).
//!
//! History: the analytic fast path's history (input → boolean result) composed with the split
//! and the sewing; the corner vertex is `Generated` into the patch faces, which carry
//! [`OpRole::CornerPatch`].
//!
//! Open question 2 (own patch or `GeomPlate`) is decided by the corpus measurements in
//! `docs/notes/kernel-metrics.md` (KH-19 section); [`DEFAULT_PATCH`] is the winner.

pub(crate) mod own;

use std::collections::{BTreeMap, BTreeSet};

use amg_core::{Point3, Tolerance, Vec2, Vec3};
use amg_jobs::JobCtx;
use amg_nurbs::NurbsSurface3;

use crate::error::{KResult, KernelError};
use crate::geom::{BSplineCurveData, Curve3, CurveSeg, Tag};
use crate::history::{InputSub, OpResult, OpRole, Relation, ShapeHistory};
use crate::kernel::BrepKernel;
use crate::opts::{Continuity, SewOpts};
use crate::shape::{EdgeId, FaceId, Shape, SubKind, SubShape, VertexId};

/// Which surface fills a corner hole (Open question 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum PatchKind {
    /// OCCT `GeomPlate` (`BRepOffsetAPI_MakeFilling`) G1 to the faces around the hole: one
    /// face.
    Plate,
    /// Our own N-sided patch: N Coons–Gregory quads around a centre point, G1 to the faces
    /// around the hole and to each other, each interpolated by a bicubic B-spline: N faces.
    Own,
}

impl PatchKind {
    /// Both candidates, in the order the metrics list them.
    pub const ALL: [PatchKind; 2] = [PatchKind::Plate, PatchKind::Own];

    /// A short name for reports.
    pub fn name(self) -> &'static str {
        match self {
            PatchKind::Plate => "plate",
            PatchKind::Own => "own",
        }
    }
}

/// The patch the fillet uses (Open question 2, decided on the `corner3` corpus in KH-19: the own
/// patch meets G1 on every corner, `GeomPlate` at its defaults on none).
pub const DEFAULT_PATCH: PatchKind = PatchKind::Own;

/// Largest normal angle between a patch and its neighbour along their edge, degrees (KH-19
/// Done-when 2).
pub const MAX_G1_DEG: f64 = 0.5;
/// Largest gap between a patch and its neighbour along their edge, mm (KH-19 Done-when 2).
pub const MAX_G0: f64 = 1e-5;
/// Sewing tolerance, mm: generous enough to join any patch the checks then accept.
const SEW_TOL: f64 = 1e-4;
/// Samples per patch edge in the check inside the fillet (S20 KH-19 Done-when 2).
pub const CHECK_SAMPLES: usize = 50;

/// S04 SOL-21: how far the blends stop short of the three-edge corners they meet at (the
/// setback corner type). A distance applies to all three blends of a corner, measured along
/// each edge from the vertex; it may not be below the corner's automatic setback (KH-19's rule,
/// [`CornerLimits::min`]).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Setbacks {
    /// The setback of every corner, mm; `None`: each corner's automatic setback.
    pub all: Option<f64>,
    /// Per-corner setbacks, mm, over `all` (a vertex of the fillet's input).
    pub at: Vec<(VertexId, f64)>,
}

impl Setbacks {
    /// The setback asked for at `v`: its own, else `all`; `None` = automatic.
    pub fn of(&self, v: VertexId) -> Option<f64> {
        self.at
            .iter()
            .find(|(x, _)| *x == v)
            .map(|(_, d)| *d)
            .or(self.all)
    }
}

/// S04 SOL-21: a three-edge corner the analytic fast path patches, with the setbacks that fit
/// there ([`super::fillet::setback_corners`]).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CornerLimits {
    /// The corner vertex (input index space).
    pub vertex: VertexId,
    /// Its position.
    pub point: Point3,
    /// The three filleted edges meeting there.
    pub edges: [EdgeId; 3],
    /// Each edge's automatic setback (KH-19's rule: the farthest the contact strips overlap
    /// near the vertex plus 25 %, at least half the radius), mm.
    pub auto: [f64; 3],
    /// The largest setback that leaves every blend's tool some length (other corners at their
    /// automatic setbacks), mm. A setback up to it may still fail when the corner region would
    /// reach another edge of a face.
    pub max: f64,
}

impl CornerLimits {
    /// The smallest setback allowed at this corner: the largest automatic one, mm.
    pub fn min(&self) -> f64 {
        self.auto.iter().copied().fold(0.0, f64::max)
    }
}

/// One blend at a corner, at its setback.
#[derive(Clone, Debug)]
pub(crate) struct CornerBlend {
    pub r: f64,
    /// Distance from the vertex to the tool's end plane along the edge, mm.
    pub setback: f64,
    /// The edge point at the setback.
    pub end: Point3,
}

/// One face at a corner.
#[derive(Clone, Debug)]
pub(crate) struct CornerFace {
    pub face: FaceId,
    /// Outward unit normal.
    pub normal: Vec3,
    /// The patch boundary on the face: the quadratic Bézier from one contact point through the
    /// contact lines' crossing (control point) to the other.
    pub ctrl: [Point3; 3],
    /// The face region the patch replaces: vertex, setback point, path, setback point.
    pub polygon: Vec<Point3>,
}

/// A three-edge corner of the analytic plan (input indices).
#[derive(Clone, Debug)]
pub(crate) struct CornerSpec {
    pub vertex: VertexId,
    pub point: Point3,
    pub blends: [CornerBlend; 3],
    pub faces: [CornerFace; 3],
    /// The largest radius or contact distance, mm.
    pub scale: f64,
}

impl CornerSpec {
    /// Distance within which a point of the boolean result is the planned one, mm.
    fn tol(&self) -> f64 {
        1e-6 * (1.0 + self.scale)
    }

    /// Hole sides: one arc per blend, one path per face.
    fn sides(&self) -> usize {
        6
    }
}

/// Whether `q` lies inside the closed polygon `poly` or within `eps` of its boundary.
pub(crate) fn in_polygon(poly: &[Vec2], q: Vec2, eps: f64) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let ab = b - a;
        let t = ((q - a).dot(ab) / ab.length_squared().max(1e-300)).clamp(0.0, 1.0);
        if (a + ab * t - q).length() <= eps {
            return true;
        }
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * ab.x {
            inside = !inside;
        }
    }
    inside
}

fn failed(message: impl Into<String>) -> KernelError {
    KernelError::OpFailed {
        op: "fillet",
        message: format!("corner patch: {}", message.into()),
        offending: Vec::new(),
    }
}

fn sub(kind: SubKind, index: u32) -> SubShape {
    SubShape { kind, index }
}

fn counts(s: &Shape) -> [u32; 3] {
    [
        s.count(SubKind::Face),
        s.count(SubKind::Edge),
        s.count(SubKind::Vertex),
    ]
}

/// The vertex of `s` at `p` (within `tol`), the nearest when several are.
fn find_vertex(s: &Shape, p: Point3, tol: f64) -> Option<VertexId> {
    s.vertices()
        .map(|v| (v, (s.vertex_point(v) - p).length()))
        .filter(|(_, d)| *d <= tol)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(v, _)| v)
}

/// The faces around vertex `v`.
fn faces_at(s: &Shape, v: VertexId) -> BTreeSet<FaceId> {
    s.vertex_edges(v)
        .iter()
        .flat_map(|e| s.edge_faces(*e).iter().copied())
        .collect()
}

/// Whether face `f` of `s` is planar with unit normal ±`n` through `p`.
fn on_plane(s: &Shape, f: FaceId, p: Point3, n: Vec3, tol: f64) -> bool {
    match s.surface(f) {
        crate::geom::Surface::Plane(plane) => {
            let m = plane.normal.get();
            1.0 - m.dot(n).abs() <= 1e-9 && (p - plane.origin).dot(m).abs() <= tol
        }
        _ => false,
    }
}

/// `n + 1` points of the quadratic Bézier `ctrl`, evenly in its parameter.
pub(crate) fn bezier_points(ctrl: &[Point3; 3], n: usize) -> Vec<Point3> {
    (0..=n)
        .map(|i| {
            #[allow(clippy::cast_precision_loss, reason = "a few samples")]
            let t = i as f64 / n as f64;
            ctrl[0] * ((1.0 - t) * (1.0 - t)) + ctrl[1] * (2.0 * t * (1.0 - t)) + ctrl[2] * (t * t)
        })
        .collect()
}

/// The quadratic Bézier `ctrl` as a curve segment.
fn bezier_seg(ctrl: &[Point3; 3]) -> CurveSeg {
    CurveSeg {
        curve: Curve3::BSpline(BSplineCurveData {
            degree: 2,
            knots: vec![0.0, 1.0],
            mults: vec![3, 3],
            poles: ctrl.to_vec(),
            weights: None,
            periodic: false,
        }),
        t0: 0.0,
        t1: 1.0,
        tag: Tag(0),
    }
}

/// One side of a hole: a boundary edge, the kept face across it, and its ends in loop order.
#[derive(Clone, Debug)]
pub(crate) struct Side {
    pub edge: EdgeId,
    pub support: FaceId,
    pub from: VertexId,
    pub to: VertexId,
}

/// The sides of the hole that removing `removed` from `s` leaves, chained into one loop.
fn hole_of(s: &Shape, removed: &BTreeSet<FaceId>) -> KResult<Vec<Side>> {
    let mut sides: Vec<(EdgeId, FaceId)> = Vec::new();
    for &f in removed {
        for &e in s.face_edges(f) {
            let fs = s.edge_faces(e);
            let out: Vec<FaceId> = fs
                .iter()
                .copied()
                .filter(|g| !removed.contains(g))
                .collect();
            if fs.len() == 2 && out.len() == 1 && !sides.iter().any(|(x, _)| *x == e) {
                sides.push((e, out[0]));
            }
        }
    }
    let Some(&(e0, f0)) = sides.first() else {
        return Err(failed("the corner has no boundary"));
    };
    let [a, b] = s.edge_vertices(e0);
    let mut chain = vec![Side {
        edge: e0,
        support: f0,
        from: a,
        to: b,
    }];
    let mut used = vec![false; sides.len()];
    used[0] = true;
    while chain.len() < sides.len() {
        let at = chain.last().map_or(a, |x| x.to);
        let next = sides
            .iter()
            .enumerate()
            .find(|(i, (e, _))| !used[*i] && s.edge_vertices(*e).contains(&at));
        let Some((i, &(e, f))) = next else {
            return Err(failed("the corner boundary is not one loop"));
        };
        used[i] = true;
        let [p, q] = s.edge_vertices(e);
        let (from, to) = if p == at { (p, q) } else { (q, p) };
        chain.push(Side {
            edge: e,
            support: f,
            from,
            to,
        });
    }
    if chain.last().map(|x| x.to) != Some(a) {
        return Err(failed("the corner boundary does not close"));
    }
    Ok(chain)
}

/// What [`continuity`] measured over a patch's edges.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PatchContinuity {
    /// Largest gap between the patch and a neighbour that is not part of the patch, mm.
    pub g0: f64,
    /// Largest normal angle there, degrees.
    pub g1_deg: f64,
    /// The same between faces of one patch (own patch: its quads), mm and degrees.
    pub inner_g0: f64,
    /// See `inner_g0`.
    pub inner_g1_deg: f64,
    /// Boundary edges measured.
    pub edges: usize,
    /// Samples taken.
    pub samples: usize,
}

/// G0 and G1 along every edge of the faces `patch` of `s` (KH-19 Done-when 2): at `samples`
/// points per edge (at the middles of equal parameter intervals), the distance between the two
/// faces' closest points and the angle between their normals.
///
/// # Errors
/// Kernel query failures (`Occt`, `InvalidInput`).
pub fn continuity(
    k: &dyn BrepKernel,
    s: &Shape,
    patch: &[FaceId],
    samples: usize,
) -> KResult<PatchContinuity> {
    let mut out = PatchContinuity::default();
    let mut seen = BTreeSet::new();
    let mut evals: BTreeMap<FaceId, FaceEval> = BTreeMap::new();
    for &f in patch {
        for &e in s.face_edges(f) {
            if !seen.insert(e) {
                continue;
            }
            let fs = s.edge_faces(e);
            let &[f1, f2] = fs else {
                continue;
            };
            if f1 == f2 {
                continue;
            }
            let inner = patch.contains(&f1) && patch.contains(&f2);
            let curve = crate::nurbs_conv::edge_to_nurbs(s, e)?;
            let (t0, t1) = curve.domain();
            let probe = curve.eval(0.5 * (t0 + t1));
            for g in [f1, f2] {
                if let std::collections::btree_map::Entry::Vacant(slot) = evals.entry(g) {
                    slot.insert(FaceEval::new(k, s, g, probe)?);
                }
            }
            let (mut g0, mut g1) = (0.0_f64, 0.0_f64);
            let mut seeds = [None, None];
            for i in 0..samples {
                #[allow(clippy::cast_precision_loss, reason = "a few samples")]
                let t = t0 + (t1 - t0) * ((i as f64) + 0.5) / (samples as f64);
                let p = curve.eval(t);
                // The edge's point on each face's surface (the foot of the edge point), so a
                // gap the edge tolerance hides still counts.
                let (q1, n1) = evals[&f1].at(k, s, f1, p, &mut seeds[0])?;
                let (q2, n2) = evals[&f2].at(k, s, f2, p, &mut seeds[1])?;
                g0 = g0.max((q1 - q2).length());
                g1 = g1.max(n1.dot(n2).clamp(-1.0, 1.0).acos().to_degrees());
                out.samples += 1;
            }
            if inner {
                out.inner_g0 = out.inner_g0.max(g0);
                out.inner_g1_deg = out.inner_g1_deg.max(g1);
            } else {
                out.g0 = out.g0.max(g0);
                out.g1_deg = out.g1_deg.max(g1);
                out.edges += 1;
            }
        }
    }
    Ok(out)
}

/// A face's surface for [`continuity`]: its NURBS form over the face's parameter box (queried
/// in Rust; the sign turns its parametric normal outward), or the kernel's projection where
/// there is no NURBS form.
enum FaceEval {
    Nurbs { surf: NurbsSurface3, sign: f64 },
    Kernel,
}

impl FaceEval {
    fn new(k: &dyn BrepKernel, s: &Shape, f: FaceId, probe: Point3) -> KResult<FaceEval> {
        let [u0, u1, v0, v1] = s.face_uv_bounds(f);
        let Ok(surf) = crate::nurbs_conv::surface_to_nurbs(&s.surface(f), [(u0, u1), (v0, v1)])
        else {
            return Ok(FaceEval::Kernel);
        };
        // The outward normal's side, from the kernel at one point.
        let (uv, _) = k.project_point_on_face(s, f, probe)?;
        let at = k.eval_surface(s, f, uv)?;
        let outward = at.normal.get();
        let foot = surf.closest_point(probe, None, &Tolerance::DEFAULT);
        let Some(n) = surf.normal(foot.u, foot.v, &Tolerance::DEFAULT) else {
            return Ok(FaceEval::Kernel);
        };
        // The NURBS form must agree with the kernel's surface there.
        if (foot.point - at.point).length() > 1e-9 * (1.0 + probe.length())
            || n.get().dot(outward).abs() < 1.0 - 1e-9
        {
            tracing::debug!(
                "continuity: face {f:?} ({:?}) falls back to the kernel ({:.2e} mm apart)",
                std::mem::discriminant(&s.surface(f)),
                (foot.point - at.point).length()
            );
            return Ok(FaceEval::Kernel);
        }
        let sign = if n.get().dot(outward) < 0.0 {
            -1.0
        } else {
            1.0
        };
        Ok(FaceEval::Nurbs { surf, sign })
    }

    /// The foot of `p` on the face's surface and the outward normal there.
    fn at(
        &self,
        k: &dyn BrepKernel,
        s: &Shape,
        f: FaceId,
        p: Point3,
        seed: &mut Option<(f64, f64)>,
    ) -> KResult<(Point3, Vec3)> {
        match self {
            FaceEval::Nurbs { surf, sign } => {
                // Gauss–Newton from the previous sample's foot (the edge points lie on the
                // surface within the edge tolerance); the global search when that fails.
                let local = seed.and_then(|uv| newton_foot(surf, p, uv));
                let (u, v) = match local {
                    Some(uv) => uv,
                    None => {
                        let foot = surf.closest_point(p, *seed, &Tolerance::DEFAULT);
                        (foot.u, foot.v)
                    }
                };
                *seed = Some((u, v));
                let n = surf
                    .normal(u, v, &Tolerance::DEFAULT)
                    .ok_or_else(|| failed("a patch face has no normal"))?;
                Ok((surf.eval(u, v), n.get() * *sign))
            }
            FaceEval::Kernel => {
                let (uv, _) = k.project_point_on_face(s, f, p)?;
                let e = k.eval_surface(s, f, uv)?;
                Ok((e.point, e.normal.get()))
            }
        }
    }
}

/// The foot of `p` on `surf` by Gauss–Newton from `uv`, when it converges within the domain to
/// a point at most [`NEWTON_REACH`] from `p`.
fn newton_foot(surf: &NurbsSurface3, p: Point3, uv: (f64, f64)) -> Option<(f64, f64)> {
    let [(u0, u1), (v0, v1)] = surf.domain();
    let (mut u, mut v) = uv;
    for _ in 0..30 {
        let d = surf.derivs(u, v, 1);
        let (q, su, sv) = (d.d[0][0], d.d[1][0], d.d[0][1]);
        let r = q - p;
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = a * c - b * b;
        if det.abs() <= f64::MIN_POSITIVE {
            return None;
        }
        let (gu, gv) = (-r.dot(su), -r.dot(sv));
        let du = (c * gu - b * gv) / det;
        let dv = (a * gv - b * gu) / det;
        u = (u + du).clamp(u0, u1);
        v = (v + dv).clamp(v0, v1);
        if (su * du + sv * dv).length() <= 1e-12 {
            break;
        }
    }
    ((surf.eval(u, v) - p).length() <= NEWTON_REACH).then_some((u, v))
}

/// The farthest a sampled edge point may lie from a face for the local foot search, mm.
const NEWTON_REACH: f64 = 1e-4;

/// The faces of `s` that a fillet's history marks as corner patches, per corner vertex of the
/// input (KH-19).
pub fn patch_faces(h: &ShapeHistory) -> Vec<(VertexId, Vec<FaceId>)> {
    let mut out = Vec::new();
    for (input, rel) in &h.entries {
        if input.operand != 0 || input.sub.kind != SubKind::Vertex {
            continue;
        }
        if let Relation::Generated(outs) = rel {
            let faces: Vec<FaceId> = outs
                .iter()
                .filter(|o| {
                    o.kind == SubKind::Face && matches!(h.role_of(**o), Some(OpRole::CornerPatch))
                })
                .map(|o| FaceId(o.index))
                .collect();
            if !faces.is_empty() {
                out.push((VertexId(input.sub.index), faces));
            }
        }
    }
    out
}

/// The corner pass (module docs, steps 1–4) on the booleans' result `s1` (history from the
/// fillet's input).
///
/// # Errors
/// `OpFailed` (op `fillet`, message `corner patch: …`) when a planned point is missing from the
/// boolean result, the hole is not the planned loop, the patch or the sewing fails, or the patch
/// misses [`MAX_G0`] / [`MAX_G1_DEG`]; kernel errors of the steps; `Cancelled`.
#[allow(
    clippy::too_many_lines,
    reason = "the four steps and the history in one pass"
)]
pub(crate) fn finish(
    k: &dyn BrepKernel,
    s1: &OpResult,
    specs: &[CornerSpec],
    patch: PatchKind,
    check: bool,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let shape1 = &s1.shape;
    let clock = std::time::Instant::now();
    let lap = |what: &str| {
        tracing::debug!(
            "corner patch: {what} after {:.1} ms",
            clock.elapsed().as_secs_f64() * 1e3
        );
    };
    // 1. Imprint the face paths.
    let mut to_split = BTreeSet::new();
    let mut wires = Vec::new();
    for c in specs {
        let v = find_vertex(shape1, c.point, c.tol())
            .ok_or_else(|| failed("the corner vertex is gone after the booleans"))?;
        let around = faces_at(shape1, v);
        for cf in &c.faces {
            let f = around
                .iter()
                .copied()
                .find(|&f| on_plane(shape1, f, c.point, cf.normal, c.tol()))
                .ok_or_else(|| failed("a corner face is gone after the booleans"))?;
            to_split.insert(f);
            wires.push(
                k.make_wire(&[bezier_seg(&cf.ctrl)], &Tolerance::DEFAULT)?
                    .shape,
            );
        }
    }
    ctx.checkpoint()?;
    let tool = k.make_compound(&wires)?;
    let faces: Vec<FaceId> = to_split.into_iter().collect();
    let split = k.split_faces(shape1, &faces, &tool, ctx)?;
    let s2 = &split.shape;
    lap("split");

    // 2. Cut out each corner.
    let mut removed_all: BTreeSet<FaceId> = BTreeSet::new();
    let mut holes: Vec<(&CornerSpec, Vec<Side>)> = Vec::new();
    for c in specs {
        let mut removed = BTreeSet::new();
        let v = find_vertex(s2, c.point, c.tol())
            .ok_or_else(|| failed("the corner vertex is gone after the split"))?;
        removed.extend(faces_at(s2, v));
        for b in &c.blends {
            let e = find_vertex(s2, b.end, c.tol())
                .ok_or_else(|| failed("a setback point is missing after the booleans"))?;
            removed.extend(faces_at(s2, e));
        }
        if removed.len() != 6 || removed.iter().any(|f| removed_all.contains(f)) {
            return Err(failed(format!(
                "the corner region has {} faces, not 3 pieces and 3 steps",
                removed.len()
            )));
        }
        let sides = hole_of(s2, &removed)?;
        if sides.len() != c.sides() {
            return Err(failed(format!(
                "the hole has {} sides, not {}",
                sides.len(),
                c.sides()
            )));
        }
        removed_all.extend(removed);
        holes.push((c, sides));
    }

    // 3. Fill.
    let mut patches: Vec<Vec<Shape>> = Vec::with_capacity(holes.len());
    let mut warnings = Vec::new();
    for (c, sides) in &holes {
        ctx.checkpoint()?;
        let faces = match patch {
            PatchKind::Plate => {
                let boundary = sides
                    .iter()
                    .map(|x| s2.sub_shape(sub(SubKind::Edge, x.edge.0)))
                    .collect::<KResult<Vec<_>>>()?;
                let support: Vec<(Shape, FaceId)> =
                    sides.iter().map(|x| (s2.clone(), x.support)).collect();
                let filled = k.fill_patch(&boundary, &support, Continuity::G1, ctx)?;
                warnings.extend(filled.warnings);
                vec![filled.shape]
            }
            PatchKind::Own => own::patch(k, s2, sides, c, ctx)?,
        };
        patches.push(faces);
    }

    lap("patches");
    // 4. Sew.
    let kept: Vec<FaceId> = s2.faces().filter(|f| !removed_all.contains(f)).collect();
    let mut operands = kept
        .iter()
        .map(|f| s2.sub_shape(sub(SubKind::Face, f.0)))
        .collect::<KResult<Vec<_>>>()?;
    let n_kept = operands.len();
    for p in &patches {
        operands.extend(p.iter().cloned());
    }
    let sewn = k.sew(
        &operands,
        &SewOpts {
            tol: SEW_TOL,
            non_manifold: false,
            make_solid: true,
        },
        ctx,
    )?;
    if sewn.shape.solids().len() != 1 {
        return Err(failed("the sewn corner is not one solid"));
    }
    warnings.extend(sewn.warnings.iter().cloned());
    lap("sewn");

    // The patch faces of each corner in the result.
    let mut generated: Vec<(VertexId, Vec<SubShape>)> = Vec::new();
    let mut operand = n_kept;
    for ((c, _), p) in holes.iter().zip(&patches) {
        let mut outs = BTreeSet::new();
        for _ in p {
            let o = u16::try_from(operand).map_err(|_| failed("too many faces to sew"))?;
            for r in sewn.history.of_input(InputSub {
                operand: o,
                sub: sub(SubKind::Face, 0),
            }) {
                if let Relation::Modified(x) | Relation::Generated(x) = r {
                    outs.extend(x.iter().copied());
                } else if let Relation::Kept(x) = r {
                    outs.insert(*x);
                }
            }
            operand += 1;
        }
        let faces: Vec<FaceId> = outs.iter().map(|o| FaceId(o.index)).collect();
        // S04 SOL-21: previews (BRepCheck off) skip the check, as they skip BRepCheck.
        let measured = if check {
            continuity(k, &sewn.shape, &faces, CHECK_SAMPLES)?
        } else {
            PatchContinuity::default()
        };
        if !(measured.g0 <= MAX_G0 && measured.g1_deg <= MAX_G1_DEG)
            || !(measured.inner_g0 <= MAX_G0 && measured.inner_g1_deg <= MAX_G1_DEG)
        {
            return Err(failed(format!(
                "the {} patch misses G1: gap {:.2e} mm, angle {:.3}° (between its faces {:.2e} mm, {:.3}°)",
                patch.name(),
                measured.g0,
                measured.g1_deg,
                measured.inner_g0,
                measured.inner_g1_deg
            )));
        }
        generated.push((c.vertex, outs.into_iter().collect()));
    }

    lap("checked");
    // History: input → booleans → split → sewn.
    let sew_h = sew_history(s2, &kept, &sewn)?;
    let mut history = s1.history.compose(&split.history).compose(&sew_h);
    for (v, outs) in &generated {
        let input = InputSub {
            operand: 0,
            sub: sub(SubKind::Vertex, v.0),
        };
        history.entries.retain(|(i, _)| *i != input);
        history
            .entries
            .push((input, Relation::Generated(outs.iter().copied().collect())));
        for o in outs {
            history.roles.retain(|(x, _)| x != o);
            history.roles.push((*o, OpRole::CornerPatch));
        }
    }
    history.entries.sort_by_key(|(i, _)| *i);
    history.roles.sort_by_key(|(o, _)| *o);
    if let Err(e) = history.order_splits(&sewn.shape) {
        tracing::debug!("corner patch: split order not applied: {e}");
    }
    lap("history");
    let mut all_warnings = s1.warnings.clone();
    all_warnings.extend(split.warnings);
    all_warnings.extend(warnings);
    Ok(OpResult {
        shape: sewn.shape,
        history,
        warnings: all_warnings,
    })
}

/// The sewing's history as one from `s2` (operand 0): the operands are the faces `kept` of
/// `s2` (then the patches, which have no `s2` source). Sub-shapes of removed faces are
/// `Deleted`.
fn sew_history(s2: &Shape, kept: &[FaceId], sewn: &OpResult) -> KResult<ShapeHistory> {
    // Per s2 sub-shape: its images and whether every relation kept it.
    let mut images: BTreeMap<SubShape, (BTreeSet<SubShape>, bool)> = BTreeMap::new();
    for (j, &f) in kept.iter().enumerate() {
        let operand = u16::try_from(j).map_err(|_| failed("too many faces to sew"))?;
        let face = s2.sub_shape(sub(SubKind::Face, f.0))?;
        let mut pairs = vec![(sub(SubKind::Face, 0), sub(SubKind::Face, f.0))];
        let gedges: Vec<(EdgeId, Shape)> = s2
            .face_edges(f)
            .iter()
            .map(|e| Ok((*e, s2.sub_shape(sub(SubKind::Edge, e.0))?)))
            .collect::<KResult<_>>()?;
        for l in face.edges() {
            let ls = face.sub_shape(sub(SubKind::Edge, l.0))?;
            if let Some((g, _)) = gedges.iter().find(|(_, gs)| gs.is_same(&ls)) {
                pairs.push((sub(SubKind::Edge, l.0), sub(SubKind::Edge, g.0)));
            }
        }
        let gverts: Vec<(VertexId, Shape)> = gedges
            .iter()
            .flat_map(|(e, _)| s2.edge_vertices(*e))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|v| Ok((v, s2.sub_shape(sub(SubKind::Vertex, v.0))?)))
            .collect::<KResult<_>>()?;
        for l in face.vertices() {
            let ls = face.sub_shape(sub(SubKind::Vertex, l.0))?;
            if let Some((g, _)) = gverts.iter().find(|(_, gs)| gs.is_same(&ls)) {
                pairs.push((sub(SubKind::Vertex, l.0), sub(SubKind::Vertex, g.0)));
            }
        }
        for (local, global) in pairs {
            let entry = images
                .entry(global)
                .or_insert_with(|| (BTreeSet::new(), true));
            for r in sewn.history.of_input(InputSub {
                operand,
                sub: local,
            }) {
                match r {
                    Relation::Kept(o) => {
                        entry.0.insert(*o);
                    }
                    Relation::Modified(o) | Relation::Generated(o) => {
                        entry.0.extend(o.iter().filter(|x| x.kind == global.kind));
                        entry.1 = false;
                    }
                    Relation::Deleted => {}
                }
            }
        }
    }
    let mut entries = Vec::new();
    for kind in [SubKind::Face, SubKind::Edge, SubKind::Vertex] {
        for i in 0..s2.count(kind) {
            let x = sub(kind, i);
            let input = InputSub { operand: 0, sub: x };
            let rel = match images.get(&x) {
                Some((outs, true)) if outs.len() == 1 => {
                    Relation::Kept(*outs.iter().next().unwrap_or(&x))
                }
                Some((outs, _)) if !outs.is_empty() => {
                    Relation::Modified(outs.iter().copied().collect())
                }
                _ => Relation::Deleted,
            };
            entries.push((input, rel));
        }
    }
    entries.sort_by_key(|(i, _)| *i);
    Ok(ShapeHistory {
        entries,
        roles: Vec::new(),
        tags: Vec::new(),
        operand_counts: vec![counts(s2)],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_test_counts_the_boundary_as_inside() {
        let l = [
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(1.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        assert!(in_polygon(&l, Vec2::new(0.5, 0.5), 1e-9));
        assert!(in_polygon(&l, Vec2::new(0.5, 1.5), 1e-9));
        assert!(!in_polygon(&l, Vec2::new(1.5, 1.5), 1e-9), "the notch");
        assert!(in_polygon(&l, Vec2::new(1.5, 1.0), 1e-9), "on an edge");
        assert!(!in_polygon(&l, Vec2::new(2.5, 0.5), 1e-9));
    }
}
